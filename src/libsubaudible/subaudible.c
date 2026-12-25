/* Subaudible signalling for land mobile FM: CTCSS and DCS (subaudible.h, ANSI/TIA-603-E) */

#include <string.h>
#include <stddef.h>
#include <math.h>
#include <errno.h>
#include "subaudible.h"

static void biquad_lp(subaud_biquad_t *f, double fc, double fs, double q);
static double biquad(subaud_biquad_t *f, double x);

/* Table 2 */
const double subaud_ctcss[SUBAUD_CTCSS_NUM] = {
	67.0, 69.3, 71.9, 74.4, 77.0, 79.7, 82.5, 85.4, 88.5, 91.5,
	94.8, 97.4, 100.0, 103.5, 107.2, 110.9, 114.8, 118.8, 123.0, 127.3,
	131.8, 136.5, 141.3, 146.2, 151.4, 156.7, 162.2, 167.9, 173.8, 179.9,
	186.2, 192.8, 203.5, 210.7, 218.1, 225.7, 233.6, 241.8, 250.3,
};

/* Table 4 (octal) */
const int subaud_dcs[SUBAUD_DCS_NUM] = {
	0023, 0025, 0026, 0031, 0032, 0043, 0047, 0051, 0054, 0065, 0071, 0072, 0073, 0074, 0114,
	0115, 0116, 0125, 0131, 0132, 0134, 0143, 0152, 0155, 0156, 0162, 0165, 0172, 0174, 0205,
	0223, 0226, 0243, 0244, 0245, 0251, 0261, 0263, 0265, 0271, 0306, 0311, 0315, 0331, 0343,
	0346, 0351, 0364, 0365, 0371, 0411, 0412, 0413, 0423, 0431, 0432, 0445, 0464, 0465, 0466,
	0503, 0506, 0516, 0532, 0546, 0565, 0606, 0612, 0624, 0627, 0631, 0632, 0654, 0662, 0664,
	0703, 0712, 0723, 0731, 0732, 0734, 0743, 0754,
};

int subaud_ctcss_index(double hz)
{
	for (int i = 0; i < SUBAUD_CTCSS_NUM; i++)
		if (fabs(subaud_ctcss[i] - hz) < 0.05)
			return i;
	return -1;
}

int subaud_dcs_index(int code)
{
	for (int i = 0; i < SUBAUD_DCS_NUM; i++)
		if (subaud_dcs[i] == code)
			return i;
	return -1;
}

/* Golay (23,12), generator x^11 + x^10 + x^6 + x^5 + x^4 + x^2 + 1 (0xc75), systematic: the
 * data in the low 12 bits ("100" and the code), the check bits above them (Table 4: all 83
 * patterns, test_subaudible) */
uint32_t subaud_dcs_word(int code)
{
	uint32_t data = (4u << 9) | ((uint32_t)code & 0x1ff), r = data << 11;

	for (int i = 22; i >= 11; i--)
		if (r & (1u << i))
			r ^= 0xc75u << (i - 11);
	return ((r & 0x7ff) << 12) | data;
}

double subaud_std_level(double rated_hz, double *min_hz, double *max_hz)
{
	double std = (rated_hz <= 2500.0) ? 350.0 : (rated_hz <= 4000.0) ? 400.0 : 500.0;

	if (min_hz)
		*min_hz = std;
	if (max_hz)
		*max_hz = 2.0 * std - ((std == 350.0) ? 100.0 : 0.0);	/* 600 / 800 / 1000 */
	return std;
}

/*
 * The encoder's settings
 */

static const char *const enc_modes[] = { "off", "ctcss", "dcs", NULL };
static const char *const bursts[] = { "off", "120", "180", NULL };
static const char *const enc_senses[] = { "a", "b", NULL };

static int valid_tone(double v)
{
	return subaud_ctcss_index(v) >= 0;
}

static int valid_code(double v)
{
	return subaud_dcs_index((int)v) >= 0;
}

const setting_t subaud_enc_settings[] = {
	{ "mode", SETTING_ENUM, offsetof(subaud_enc_cfg_t, mode), SUBAUD_OFF, 0, 0, enc_modes, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "subaudible signalling sent: off, a CTCSS tone or a DCS code", NULL, NULL },
	{ "ctcss", SETTING_DOUBLE, offsetof(subaud_enc_cfg_t, ctcss_hz), 67.0, SUBAUD_TONE_MIN, SUBAUD_TONE_MAX, NULL, valid_tone,
	  SETTING_WARN, SETTING_LIVE, " Hz", "the CTCSS tone (TIA-603-E Table 2: 39 tones 67.0 .. 250.3 Hz; others with a notice)", NULL, NULL },
	{ "burst", SETTING_ENUM, offsetof(subaud_enc_cfg_t, burst), SUBAUD_BURST_180, 0, 0, bursts, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "CTCSS reverse burst at the end: off, 120 (degrees, 180 ms) or 180 (degrees, 150 ms)", NULL, NULL },
	{ "dcs", SETTING_OCTAL, offsetof(subaud_enc_cfg_t, dcs_code), 0023, 0, 0777, NULL, valid_code,
	  SETTING_WARN, SETTING_LIVE, NULL, "the DCS code, octal (Table 4: 83 codes; others with a notice: they alias)", NULL, NULL },
	{ "dcs_sense", SETTING_ENUM, offsetof(subaud_enc_cfg_t, dcs_sense), SUBAUD_SENSE_A, 0, 0, enc_senses, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "DCS sense: a (normal) or b (inverted, \"i\")", NULL, "dcs-sense" },
	{ "level", SETTING_DOUBLE, offsetof(subaud_enc_cfg_t, level_hz), 500.0, 0.0, 2500.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " Hz", "the tone / code deviation (standard 350 / 400 / 500 Hz for 2.5 / 4 / 5 kHz)", NULL, NULL },
	{ NULL },
};

/*
 * The encoder
 */

static void enc_bump(subaud_enc_t *e)
{
	e->st.seq++;
}

void subaud_enc_cfg_defaults(subaud_enc_cfg_t *c, double rated_hz)
{
	settings_defaults(subaud_enc_settings, c);
	c->level_hz = subaud_std_level(rated_hz, NULL, NULL);
}

int subaud_enc_cfg_check(const subaud_enc_cfg_t *c, const char **bad)
{
	const char *b = NULL;

	if (c->mode != SUBAUD_OFF && c->mode != SUBAUD_CTCSS && c->mode != SUBAUD_DCS)
		b = "mode";
	else if (c->ctcss_hz < SUBAUD_TONE_MIN || c->ctcss_hz > SUBAUD_TONE_MAX)
		b = "ctcss";
	else if (c->burst < SUBAUD_BURST_OFF || c->burst > SUBAUD_BURST_180)
		b = "burst";
	else if (c->dcs_code < 0 || c->dcs_code > 0777)
		b = "dcs";
	else if (c->dcs_sense != SUBAUD_SENSE_A && c->dcs_sense != SUBAUD_SENSE_B)
		b = "dcs_sense";
	else if (!(c->level_hz >= 0.0 && c->level_hz <= 2500.0))
		b = "level";
	if (bad)
		*bad = b;
	return b ? -EINVAL : 0;
}

static void enc_level_status(subaud_enc_t *e)
{
	double lo, hi;

	subaud_std_level(e->rated_hz, &lo, &hi);
	e->st.level_standard = (e->cfg.level_hz >= lo - 1e-6 && e->cfg.level_hz <= hi + 1e-6);
}

static void enc_start_word(subaud_enc_t *e, int code, int sense)
{
	e->code = code;
	e->sense = sense;
	e->word = subaud_dcs_word(code);
	e->bitpos = 0.0;
	e->st.pending = 0;
	e->st.dcs_code = code;
	e->st.dcs_sense = sense;
}

void subaud_enc_init(subaud_enc_t *e, double rate, double rated_hz)
{
	memset(e, 0, sizeof(*e));
	e->rate = rate;
	e->rated_hz = rated_hz;
	/* 6th order Butterworth */
	biquad_lp(&e->lp[0], SUBAUD_DCS_LP_HZ, rate, 0.5176);
	biquad_lp(&e->lp[1], SUBAUD_DCS_LP_HZ, rate, 0.7071);
	biquad_lp(&e->lp[2], SUBAUD_DCS_LP_HZ, rate, 1.9319);
	subaud_enc_cfg_defaults(&e->cfg, rated_hz);
	enc_level_status(e);
}

int subaud_enc_apply(subaud_enc_t *e, const subaud_enc_cfg_t *c)
{
	subaud_enc_cfg_t old = e->cfg;
	int rc = subaud_enc_cfg_check(c, NULL);

	if (rc < 0)
		return rc;
	e->cfg = *c;
	enc_level_status(e);
	/* a tail running or done: this is a new transmission */
	if (e->st.tail) {
		e->st.tail = 0;
		e->tail_left = 0.0;
	}
	if (c->mode != old.mode || e->st.mode != c->mode) {
		/* another mode: at once (a tone keeps its phase) */
		if (c->mode == SUBAUD_DCS)
			enc_start_word(e, c->dcs_code, c->dcs_sense);
		e->st.mode = c->mode;
	} else if (c->mode == SUBAUD_DCS && (c->dcs_code != e->code || c->dcs_sense != e->sense)) {
		/* the word being sent ends first */
		e->next_code = c->dcs_code;
		e->next_sense = c->dcs_sense;
		e->st.pending = 1;
	} else if (c->mode == SUBAUD_DCS)
		e->st.pending = 0;	/* back to what is being sent */
	enc_bump(e);
	return 0;
}

void subaud_enc_get_cfg(const subaud_enc_t *e, subaud_enc_cfg_t *c)
{
	*c = e->cfg;
}

void subaud_enc_get_status(const subaud_enc_t *e, subaud_enc_status_t *s)
{
	*s = e->st;
}

void subaud_enc_reset(subaud_enc_t *e)
{
	/* the working state from its start; the settings as they are */
	e->phase = 0.0;
	e->tail_left = 0.0;
	e->st.tail = 0;
	e->st.mode = e->cfg.mode;
	if (e->cfg.mode == SUBAUD_DCS)
		enc_start_word(e, e->cfg.dcs_code, e->cfg.dcs_sense);
	else
		e->st.pending = 0;
	enc_bump(e);
}

void subaud_enc_reset_counters(subaud_enc_t *e)
{
	e->st.tails = 0;
	enc_bump(e);
}

double subaud_enc_tail(subaud_enc_t *e)
{
	if (e->st.tail)
		return 0.0;
	if (e->st.mode == SUBAUD_CTCSS && e->cfg.burst != SUBAUD_BURST_OFF) {
		e->phase += (e->cfg.burst == SUBAUD_BURST_180) ? 0.5 : 1.0 / 3.0;
		e->tail_left = (e->cfg.burst == SUBAUD_BURST_180) ? 0.150 : 0.180;
	} else if (e->st.mode == SUBAUD_DCS) {
		e->phase = 0.0;
		e->tail_left = SUBAUD_TURNOFF_S;
	} else {
		e->st.tail = 2;
		enc_bump(e);
		return 0.0;
	}
	e->st.tail = 1;
	e->st.tails++;
	enc_bump(e);
	return e->tail_left;
}

static double bit_level(const subaud_enc_t *e, int k)
{
	double v = ((e->word >> k) & 1) ? 1.0 : -1.0;

	return (e->sense == SUBAUD_SENSE_B) ? -v : v;
}

void subaud_enc_add(subaud_enc_t *e, double *buf, int n)
{
	double dt = 1.0 / e->rate, amp = e->cfg.level_hz / e->rated_hz;

	for (int i = 0; i < n; i++) {
		double v = 0.0;

		if (e->st.tail == 2 || e->st.mode == SUBAUD_OFF)
			continue;
		if (e->st.tail == 1) {
			e->tail_left -= dt;
			if (e->tail_left < 0.0) {
				e->st.tail = 2;
				enc_bump(e);
				continue;
			}
		}
		if (e->st.mode == SUBAUD_CTCSS || (e->st.mode == SUBAUD_DCS && e->st.tail == 1)) {
			double f = (e->st.mode == SUBAUD_CTCSS) ? e->cfg.ctcss_hz : SUBAUD_TURNOFF_HZ;

			v = sin(2.0 * M_PI * e->phase);
			e->phase += f * dt;
			if (e->phase >= 1.0)
				e->phase -= floor(e->phase);
		} else {
			/* NRZ through the low-pass (DC passes: no droop) */
			v = biquad(&e->lp[2], biquad(&e->lp[1], biquad(&e->lp[0], bit_level(e, (int)e->bitpos))));
			e->bitpos += SUBAUD_DCS_RATE * dt;
			if (e->bitpos >= SUBAUD_DCS_BITS) {
				e->bitpos -= SUBAUD_DCS_BITS;
				if (e->st.pending) {
					double keep = e->bitpos;

					enc_start_word(e, e->next_code, e->next_sense);
					e->bitpos = keep;
					enc_bump(e);
				}
			}
		}
		buf[i] += amp * v;
	}
}

/*
 * The decoder's settings
 */

static const char *const dec_modes[] = { "off", "ctcss", "dcs", "any", NULL };
static const char *const dec_senses[] = { "a", "b", "either", NULL };

const setting_t subaud_dec_settings[] = {
	{ "mode", SETTING_ENUM, offsetof(subaud_dec_cfg_t, mode), SUBAUD_OFF, 0, 0, dec_modes, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "subaudible squelch: off, a CTCSS tone, a DCS code, or any (report what is heard)", NULL, NULL },
	{ "ctcss", SETTING_DOUBLE, offsetof(subaud_dec_cfg_t, ctcss_hz), 67.0, SUBAUD_TONE_MIN, SUBAUD_TONE_MAX, NULL, valid_tone,
	  SETTING_WARN, SETTING_LIVE, " Hz", "the CTCSS tone (TIA-603-E Table 2; others with a notice)", NULL, NULL },
	{ "dcs", SETTING_OCTAL, offsetof(subaud_dec_cfg_t, dcs_code), 0023, 0, 0777, NULL, valid_code,
	  SETTING_WARN, SETTING_LIVE, NULL, "the DCS code, octal (Table 4; others with a notice)", NULL, NULL },
	{ "dcs_sense", SETTING_ENUM, offsetof(subaud_dec_cfg_t, dcs_sense), SUBAUD_SENSE_A, 0, 0, dec_senses, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "DCS sense accepted: a (normal), b (inverted) or either", NULL, "dcs-sense" },
	{ NULL },
};

/*
 * The decoder
 */

#define DEC_OPEN_RATIO		0.30	/* the tone's share of the power below 300 Hz to open */
#define DEC_HOLD_RATIO		0.10	/* ... to stay open */
#define DEC_TOL			0.015	/* the tone's offset accepted (relative) */
#define DEC_LOST_BLOCKS		3	/* blocks without the tone: closed */
#define DEC_BURST_RAD		(M_PI / 2.0)	/* a phase jump beyond: the reverse burst */
#define DEC_BURST_HOLD_S	0.40	/* after a burst / a turn-off code: not again before */
#define DEC_DCS_ERRORS		2	/* bits wrong in a word that keeps it open */
#define DEC_DCS_LOST_BITS	26	/* bits without a word: closed (a word and 3) */
#define DEC_TURNOFF_RATIO	0.50

static void biquad_lp(subaud_biquad_t *f, double fc, double fs, double q)
{
	double w = 2.0 * M_PI * fc / fs, al = sin(w) / (2.0 * q), c = cos(w), a0 = 1.0 + al;

	f->b0 = (1.0 - c) / 2.0 / a0;
	f->b1 = (1.0 - c) / a0;
	f->b2 = f->b0;
	f->a1 = -2.0 * c / a0;
	f->a2 = (1.0 - al) / a0;
	f->z1 = f->z2 = 0.0;
}

static double biquad(subaud_biquad_t *f, double x)
{
	double y = f->b0 * x + f->z1;

	f->z1 = f->b1 * x - f->a1 * y + f->z2;
	f->z2 = f->b2 * x - f->a2 * y;
	return y;
}

static void biquad_hp(subaud_biquad_t *f, double fc, double fs, double q)
{
	double w = 2.0 * M_PI * fc / fs, al = sin(w) / (2.0 * q), c = cos(w), a0 = 1.0 + al;

	f->b0 = (1.0 + c) / 2.0 / a0;
	f->b1 = -(1.0 + c) / a0;
	f->b2 = f->b0;
	f->a1 = -2.0 * c / a0;
	f->a2 = (1.0 - al) / a0;
	f->z1 = f->z2 = 0.0;
}

void subaud_hp_init(subaud_hp_t *h, double rate)
{
	static const double q[4] = { 0.5098, 0.6013, 0.9000, 2.5629 };	/* 8th order Butterworth */

	for (int k = 0; k < 4; k++)
		biquad_hp(&h->f[k], 300.0, rate, q[k]);
}

void subaud_hp_process(subaud_hp_t *h, double *x, int n)
{
	for (int i = 0; i < n; i++)
		x[i] = biquad(&h->f[3], biquad(&h->f[2], biquad(&h->f[1], biquad(&h->f[0], x[i]))));
}

static void dec_bump(subaud_dec_t *d)
{
	d->st.seq++;
}

void subaud_dec_cfg_defaults(subaud_dec_cfg_t *c)
{
	settings_defaults(subaud_dec_settings, c);
}

int subaud_dec_cfg_check(const subaud_dec_cfg_t *c, const char **bad)
{
	const char *b = NULL;

	if (c->mode < SUBAUD_OFF || c->mode > SUBAUD_ANY)
		b = "mode";
	else if (c->ctcss_hz < SUBAUD_TONE_MIN || c->ctcss_hz > SUBAUD_TONE_MAX)
		b = "ctcss";
	else if (c->dcs_code < 0 || c->dcs_code > 0777)
		b = "dcs";
	else if (c->dcs_sense < SUBAUD_SENSE_A || c->dcs_sense > SUBAUD_SENSE_EITHER)
		b = "dcs_sense";
	if (bad)
		*bad = b;
	return b ? -EINVAL : 0;
}

/* the tones watched and the window for the mode (the working state starts again) */
static void dec_setup(subaud_dec_t *d)
{
	double lim_ms;

	d->ntones = 0;
	d->turnoff_idx = -1;
	if (d->cfg.mode == SUBAUD_CTCSS)
		d->tone_hz[d->ntones++] = d->cfg.ctcss_hz;
	else if (d->cfg.mode == SUBAUD_ANY)
		for (int i = 0; i < SUBAUD_CTCSS_NUM; i++)
			d->tone_hz[d->ntones++] = subaud_ctcss[i];
	if (d->cfg.mode == SUBAUD_DCS || d->cfg.mode == SUBAUD_ANY) {
		d->turnoff_idx = d->ntones;
		d->tone_hz[d->ntones++] = SUBAUD_TURNOFF_HZ;
	}
	/* the attack time allowed (3.4.2): the window and the confirmation inside it */
	lim_ms = (d->cfg.mode == SUBAUD_CTCSS && d->cfg.ctcss_hz < 100.0) ? 25000.0 / d->cfg.ctcss_hz : 250.0;
	d->win = (int)(0.55 * lim_ms / 10.0);
	d->confirm = (int)(0.25 * lim_ms / 10.0);
	if (d->win > SUBAUD_DEC_HIST)
		d->win = SUBAUD_DEC_HIST;
	if (d->confirm < 3)
		d->confirm = 3;
}

void subaud_dec_reset(subaud_dec_t *d)
{
	subaud_dec_status_t keep = d->st;

	for (int k = 0; k < 2; k++) {
		d->lp[k].z1 = d->lp[k].z2 = 0.0;
		d->dlp[k].z1 = d->dlp[k].z2 = 0.0;
	}
	d->dec_n = 0;
	d->blk_n = 0;
	d->blk_pow = 0.0;
	memset(d->tone_ph, 0, sizeof(d->tone_ph));
	memset(d->tone_re, 0, sizeof(d->tone_re));
	memset(d->tone_im, 0, sizeof(d->tone_im));
	d->hist_pos = d->hist_n = 0;
	d->good = d->lost = 0;
	d->hold = 0.0;
	d->have_ph = 0;
	d->env_hi = d->env_lo = d->last_y = 0.0;
	d->env_set = 0;
	d->bit_ph = 0.0;
	d->reg = 0;
	d->since_word = 0;
	d->nbits = 0;
	d->any_code = -1;
	d->any_at = 0;
	memset(d->any_last, 0, sizeof(d->any_last));
	d->primed = 0;
	dec_setup(d);
	/* the counters stay; the rest of the status starts again */
	memset(&d->st, 0, sizeof(d->st));
	d->st.seq = keep.seq + 1;
	d->st.opens = keep.opens;
	d->st.bursts = keep.bursts;
	d->st.turnoffs = keep.turnoffs;
	d->st.heard_code = -1;
	d->st.open = (d->cfg.mode == SUBAUD_OFF || d->cfg.mode == SUBAUD_ANY);
}

void subaud_dec_reset_counters(subaud_dec_t *d)
{
	d->st.opens = d->st.bursts = d->st.turnoffs = 0;
	dec_bump(d);
}

void subaud_dec_init(subaud_dec_t *d, double rate, double rated_hz)
{
	memset(d, 0, sizeof(*d));
	d->rate = rate;
	d->rated_hz = rated_hz;
	d->dec = (int)floor(rate / 1000.0 + 0.5);
	if (d->dec < 1)
		d->dec = 1;
	d->fs = rate / d->dec;
	d->blk_len = (int)floor(d->fs * SUBAUD_DEC_BLOCK_S + 0.5);
	if (d->blk_len < 1)
		d->blk_len = 1;
	/* 4th order Butterworth at 300 Hz */
	biquad_lp(&d->lp[0], 300.0, rate, 0.5412);
	biquad_lp(&d->lp[1], 300.0, rate, 1.3066);
	biquad_lp(&d->dlp[0], 200.0, d->fs, 0.5412);
	biquad_lp(&d->dlp[1], 200.0, d->fs, 1.3066);
	/* both sides decay toward each other alike (the middle stays): 120 ms follows a carrier
	 * offset within the attack time, a run of six equal bits (45 ms) still slices right */
	d->env_k = 1.0 / (d->fs * 0.120);
	subaud_dec_cfg_defaults(&d->cfg);
	subaud_dec_reset(d);
}

int subaud_dec_apply(subaud_dec_t *d, const subaud_dec_cfg_t *c)
{
	subaud_dec_cfg_t old = d->cfg;
	int rc = subaud_dec_cfg_check(c, NULL);

	if (rc < 0)
		return rc;
	d->cfg = *c;
	/* what is watched changed: from the start (closed until it is heard) */
	if (c->mode != old.mode || (c->mode == SUBAUD_CTCSS && c->ctcss_hz != old.ctcss_hz)
	 || (c->mode == SUBAUD_DCS && (c->dcs_code != old.dcs_code || c->dcs_sense != old.dcs_sense)))
		subaud_dec_reset(d);
	dec_bump(d);
	return 0;
}

void subaud_dec_get_cfg(const subaud_dec_t *d, subaud_dec_cfg_t *c)
{
	*c = d->cfg;
}

void subaud_dec_get_status(const subaud_dec_t *d, subaud_dec_status_t *s)
{
	*s = d->st;
}

static void dec_set_open(subaud_dec_t *d, int open)
{
	if (d->st.open == open)
		return;
	d->st.open = open;
	if (open)
		d->st.opens++;
	dec_bump(d);
}

/* tone t over the last w blocks: its share of the power, its offset (relative), its amplitude,
 * the phase of the newest 3 blocks against the 6 before (derotated) */
static void tone_eval(const subaud_dec_t *d, int t, int w, double *ratio, double *rel, double *amp, double *jump)
{
	double z_re[SUBAUD_DEC_HIST], z_im[SUBAUD_DEC_HIST], p = 0.0;
	double r1 = 0, i1 = 0, r2 = 0, i2 = 0, df, zr = 0, zi = 0;
	/* the offset from the blocks before the newest 2 (a reverse burst there does not bend it):
	 * the phase of their second half against their first (sums: the mixer's 2f image averages
	 * out, which it does not block to block at low tones) */
	int b, fw = (w >= 9) ? w - 2 : w, h = fw / 2;

	for (b = 0; b < w; b++) {
		int k = (d->hist_pos - w + b + SUBAUD_DEC_HIST) % SUBAUD_DEC_HIST;

		z_re[b] = d->hre[t][k] / d->blk_len;
		z_im[b] = d->him[t][k] / d->blk_len;
		p += d->hpow[k];
		if (b < h) {
			r1 += z_re[b];
			i1 += z_im[b];
		} else if (b < 2 * h) {
			r2 += z_re[b];
			i2 += z_im[b];
		}
	}
	p /= w;
	df = atan2(i2 * r1 - r2 * i1, r2 * r1 + i2 * i1) / (2.0 * M_PI * h * SUBAUD_DEC_BLOCK_S);
	for (b = 0; b < w; b++) {
		double a = -2.0 * M_PI * df * b * SUBAUD_DEC_BLOCK_S, c = cos(a), s = sin(a);

		zr += z_re[b] * c - z_im[b] * s;
		zi += z_re[b] * s + z_im[b] * c;
	}
	*amp = 2.0 * sqrt(zr * zr + zi * zi) / w;
	*ratio = (p > 0.0) ? (*amp * *amp / 2.0) / p : 0.0;
	*rel = df / d->tone_hz[t];
	/* the reverse burst: the newest 2 blocks against the 6 before them, both derotated */
	*jump = 0.0;
	if (w >= 9) {
		double nr = 0, ni = 0, orr = 0, oi = 0;

		for (b = 0; b < w; b++) {
			int k = (d->hist_pos - w + b + SUBAUD_DEC_HIST) % SUBAUD_DEC_HIST;
			double a = -2.0 * M_PI * df * b * SUBAUD_DEC_BLOCK_S, c = cos(a), s = sin(a);
			double xr = d->hre[t][k] * c - d->him[t][k] * s, xi = d->hre[t][k] * s + d->him[t][k] * c;

			if (b >= w - 2) {
				nr += xr;
				ni += xi;
			} else if (b >= w - 8) {
				orr += xr;
				oi += xi;
			}
		}
		*jump = fabs(atan2(ni * orr - nr * oi, nr * orr + ni * oi));
	}
}

static void dec_block(subaud_dec_t *d)
{
	int t, w;

	for (t = 0; t < d->ntones; t++) {
		d->hre[t][d->hist_pos] = d->tone_re[t];
		d->him[t][d->hist_pos] = d->tone_im[t];
		d->tone_re[t] = d->tone_im[t] = 0.0;
	}
	d->hpow[d->hist_pos] = d->blk_pow / d->blk_len;
	d->blk_pow = 0.0;
	d->hist_pos = (d->hist_pos + 1) % SUBAUD_DEC_HIST;
	if (d->hist_n < SUBAUD_DEC_HIST)
		d->hist_n++;
	if (d->hold > 0.0)
		d->hold -= SUBAUD_DEC_BLOCK_S;
	w = (d->hist_n < d->win) ? d->hist_n : d->win;
	if (w < 4)
		return;

	if (d->cfg.mode == SUBAUD_CTCSS) {
		double ratio, rel, amp, jump;

		tone_eval(d, 0, w, &ratio, &rel, &amp, &jump);
		if (!d->st.open) {
			int good = (w == d->win && ratio > DEC_OPEN_RATIO && fabs(rel) < DEC_TOL && d->hold <= 0.0);

			d->good = good ? d->good + 1 : 0;
			if (d->good >= d->confirm) {
				dec_set_open(d, 1);
				d->lost = 0;
				d->st.heard_hz = d->cfg.ctcss_hz;
			}
		} else {
			if (jump > DEC_BURST_RAD && ratio > DEC_HOLD_RATIO) {
				/* the reverse burst: closed at once, not again while it lasts */
				d->st.bursts++;
				d->hold = DEC_BURST_HOLD_S;
				d->good = 0;
				d->st.heard_hz = 0.0;
				dec_set_open(d, 0);
			} else if (ratio > DEC_HOLD_RATIO && fabs(rel) < DEC_TOL) {
				d->lost = 0;
			} else if (++d->lost >= DEC_LOST_BLOCKS) {
				d->good = 0;
				d->st.heard_hz = 0.0;
				dec_set_open(d, 0);
			}
		}
		d->st.level_hz = d->st.open ? amp * d->rated_hz : 0.0;
		d->st.freq_err = d->st.open ? rel : 0.0;
	} else if (d->cfg.mode == SUBAUD_ANY) {
		/* the strongest tone within tolerance, confirmed */
		double best = 0.0, bamp = 0.0, brel = 0.0, ratio, rel, amp, jump;
		int bt = -1;

		if (w == d->win) {
			for (t = 0; t < d->ntones; t++) {
				if (t == d->turnoff_idx)
					continue;
				tone_eval(d, t, w, &ratio, &rel, &amp, &jump);
				if (ratio > DEC_OPEN_RATIO && fabs(rel) < DEC_TOL && ratio > best) {
					best = ratio;
					bt = t;
					bamp = amp;
					brel = rel;
				}
			}
		}
		if (bt >= 0 && d->tone_hz[bt] == d->st.heard_hz) {
			d->lost = 0;
			d->st.level_hz = bamp * d->rated_hz;
			d->st.freq_err = brel;
		} else if (bt >= 0 && ++d->good >= d->confirm) {
			d->st.heard_hz = d->tone_hz[bt];
			d->st.level_hz = bamp * d->rated_hz;
			d->st.freq_err = brel;
			d->good = 0;
			dec_bump(d);
		} else if (bt < 0 && d->st.heard_hz != 0.0 && ++d->lost >= DEC_LOST_BLOCKS) {
			d->st.heard_hz = 0.0;
			d->st.level_hz = 0.0;
			d->good = 0;
			dec_bump(d);
		}
	}
	/* DCS: the turn-off code (134.4 Hz) over the newest blocks closes */
	if (d->turnoff_idx >= 0 && d->st.heard_code >= 0) {
		double ratio, rel, amp, jump;
		int tw = (d->hist_n < 2) ? d->hist_n : 2;

		tone_eval(d, d->turnoff_idx, tw, &ratio, &rel, &amp, &jump);
		if (ratio > DEC_TURNOFF_RATIO && fabs(rel) < 0.05) {
			d->st.turnoffs++;
			d->hold = DEC_BURST_HOLD_S;
			d->st.heard_code = -1;
			d->st.level_hz = 0.0;
			if (d->cfg.mode == SUBAUD_DCS)
				dec_set_open(d, 0);
			else
				dec_bump(d);
		}
	}
}

static int popcount23(uint32_t v)
{
	return __builtin_popcount(v & 0x7fffff);
}

static void dec_bit(subaud_dec_t *d, int bit)
{
	d->reg = (d->reg >> 1) | ((uint32_t)(bit & 1) << 22);
	d->nbits++;
	d->since_word++;
	if (d->nbits < SUBAUD_DCS_BITS)
		return;
	if (d->cfg.mode == SUBAUD_DCS) {
		uint32_t w = subaud_dcs_word(d->cfg.dcs_code), wb = ~w & 0x7fffff;
		int ea = popcount23(d->reg ^ w), eb = popcount23(d->reg ^ wb);
		int a_ok = (d->cfg.dcs_sense != SUBAUD_SENSE_B), b_ok = (d->cfg.dcs_sense != SUBAUD_SENSE_A);
		int e = 99, sense = SUBAUD_SENSE_A;

		if (a_ok)
			e = ea;
		if (b_ok && eb < e) {
			e = eb;
			sense = SUBAUD_SENSE_B;
		}
		if (!d->st.open) {
			if (e == 0 && d->hold <= 0.0) {
				d->since_word = 0;
				d->st.heard_code = d->cfg.dcs_code;
				d->st.heard_sense = sense;
				dec_set_open(d, 1);
			}
		} else if (e <= DEC_DCS_ERRORS && d->since_word >= SUBAUD_DCS_BITS - 3) {
			d->since_word = 0;
		} else if (d->since_word > DEC_DCS_LOST_BITS) {
			d->st.heard_code = -1;
			d->st.level_hz = 0.0;
			dec_set_open(d, 0);
		}
	} else if (d->cfg.mode == SUBAUD_ANY) {
		uint32_t inv = ~d->reg & 0x7fffff;

		/* a word seen again exactly a word later (its aliases - the word shifted - show at
		 * other bits: each is remembered on its own) */
		for (int i = 0; i < SUBAUD_DCS_NUM; i++) {
			uint32_t w = subaud_dcs_word(subaud_dcs[i]);
			int sense = (d->reg == w) ? SUBAUD_SENSE_A : (inv == w) ? SUBAUD_SENSE_B : -1;

			if (sense < 0)
				continue;
			if (d->any_last[i][sense] && d->nbits - d->any_last[i][sense] == SUBAUD_DCS_BITS) {
				if (d->st.heard_code != subaud_dcs[i] || d->st.heard_sense != sense) {
					d->st.heard_code = subaud_dcs[i];
					d->st.heard_sense = sense;
					dec_bump(d);
				}
				d->since_word = 0;
			}
			d->any_last[i][sense] = d->nbits;
		}
		if (d->st.heard_code >= 0 && d->since_word > DEC_DCS_LOST_BITS) {
			d->st.heard_code = -1;
			dec_bump(d);
		}
	}
}

void subaud_dec_process(subaud_dec_t *d, const double *x, int n)
{
	int dcs = (d->cfg.mode == SUBAUD_DCS || d->cfg.mode == SUBAUD_ANY);
	double step = SUBAUD_DCS_RATE / d->fs;

	if (d->cfg.mode == SUBAUD_OFF)
		return;
	for (int i = 0; i < n; i++) {
		double y;

		/* the filters in their steady state for the first sample (a carrier offset is a
		 * constant: no step through them) */
		if (!d->primed) {
			subaud_biquad_t *f[4] = { &d->lp[0], &d->lp[1], &d->dlp[0], &d->dlp[1] };

			for (int k = 0; k < 4; k++) {
				f[k]->z2 = x[i] * (f[k]->b2 - f[k]->a2);
				f[k]->z1 = x[i] * (1.0 - f[k]->b0);
			}
			d->primed = 1;
		}
		y = biquad(&d->lp[1], biquad(&d->lp[0], x[i]));

		if (++d->dec_n < d->dec)
			continue;
		d->dec_n = 0;
		/* the band's power and the mixers */
		d->blk_pow += y * y;
		for (int t = 0; t < d->ntones; t++) {
			d->tone_re[t] += y * cos(d->tone_ph[t]);
			d->tone_im[t] -= y * sin(d->tone_ph[t]);
			d->tone_ph[t] += 2.0 * M_PI * d->tone_hz[t] / d->fs;
			if (d->tone_ph[t] >= 2.0 * M_PI)
				d->tone_ph[t] -= 2.0 * M_PI;
		}
		if (dcs) {
			double thr, s, prev;

			y = biquad(&d->dlp[1], biquad(&d->dlp[0], y));
			/* the envelope: its middle is the slicer's threshold (from the first sample: a
			 * carrier offset is there at once) */
			if (!d->env_set) {
				d->env_hi = d->env_lo = y;
				d->env_set = 1;
			}
			if (y > d->env_hi)
				d->env_hi = y;
			else
				d->env_hi -= (d->env_hi - d->env_lo) * d->env_k;
			if (y < d->env_lo)
				d->env_lo = y;
			else
				d->env_lo += (d->env_hi - d->env_lo) * d->env_k;
			thr = 0.5 * (d->env_hi + d->env_lo);
			s = y - thr;
			/* the bit clock: an edge belongs at phase 0 */
			if ((s > 0.0) != (d->last_y > 0.0)) {
				double e = (d->bit_ph < 0.5) ? d->bit_ph : d->bit_ph - 1.0;

				/* closed: acquiring, every crossing pulls hard; open (locked): only a
				 * crossing near the edge expected moves the clock (one in mid-bit is noise) */
				if (!d->st.open || d->cfg.mode == SUBAUD_ANY)
					d->bit_ph -= 0.5 * e;
				else if (fabs(e) < 0.3)
					d->bit_ph -= 0.15 * e;
				if (d->bit_ph < 0.0)
					d->bit_ph += 1.0;
			}
			d->last_y = s;
			/* the bit: sampled in its middle */
			prev = d->bit_ph;
			d->bit_ph += step;
			if (prev < 0.5 && d->bit_ph >= 0.5)
				dec_bit(d, s > 0.0);
			if (d->bit_ph >= 1.0)
				d->bit_ph -= 1.0;
			if (d->st.heard_code >= 0)
				d->st.level_hz = 0.5 * (d->env_hi - d->env_lo) * d->rated_hz;
		}
		if (++d->blk_n >= d->blk_len) {
			d->blk_n = 0;
			dec_block(d);
		}
	}
}
