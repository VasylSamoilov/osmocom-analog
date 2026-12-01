/* Subaudible signalling for land mobile FM: CTCSS and DCS (subaudible.h, ANSI/TIA-603-E) */

#include <string.h>
#include <stddef.h>
#include <math.h>
#include <errno.h>
#include "subaudible.h"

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
	  SETTING_REFUSE, SETTING_LIVE, NULL, "subaudible signalling sent: off, a CTCSS tone or a DCS code" },
	{ "ctcss", SETTING_DOUBLE, offsetof(subaud_enc_cfg_t, ctcss_hz), 67.0, SUBAUD_TONE_MIN, SUBAUD_TONE_MAX, NULL, valid_tone,
	  SETTING_WARN, SETTING_LIVE, " Hz", "the CTCSS tone (TIA-603-E Table 2: 39 tones 67.0 .. 250.3 Hz; others with a notice)" },
	{ "burst", SETTING_ENUM, offsetof(subaud_enc_cfg_t, burst), SUBAUD_BURST_180, 0, 0, bursts, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "CTCSS reverse burst at the end: off, 120 (degrees, 180 ms) or 180 (degrees, 150 ms)" },
	{ "dcs", SETTING_OCTAL, offsetof(subaud_enc_cfg_t, dcs_code), 0023, 0, 0777, NULL, valid_code,
	  SETTING_WARN, SETTING_LIVE, NULL, "the DCS code, octal (Table 4: 83 codes; others with a notice: they alias)" },
	{ "dcs-sense", SETTING_ENUM, offsetof(subaud_enc_cfg_t, dcs_sense), SUBAUD_SENSE_A, 0, 0, enc_senses, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "DCS sense: a (normal) or b (inverted, \"i\")" },
	{ "level", SETTING_DOUBLE, offsetof(subaud_enc_cfg_t, level_hz), 500.0, 0.0, 2500.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " Hz", "the tone / code deviation (standard 350 / 400 / 500 Hz for 2.5 / 4 / 5 kHz)" },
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
		b = "dcs-sense";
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
	e->last_level = 0.0;
	e->st.pending = 0;
	e->st.dcs_code = code;
	e->st.dcs_sense = sense;
}

void subaud_enc_init(subaud_enc_t *e, double rate, double rated_hz)
{
	memset(e, 0, sizeof(*e));
	e->rate = rate;
	e->rated_hz = rated_hz;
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
			int k = (int)e->bitpos;
			double frac = e->bitpos - k, now = bit_level(e, k);
			double before = k ? bit_level(e, k - 1) : e->last_level;

			v = now;
			if (frac < SUBAUD_DCS_EDGE && before != now)
				v = before + (now - before) * (0.5 - 0.5 * cos(M_PI * frac / SUBAUD_DCS_EDGE));
			e->bitpos += SUBAUD_DCS_RATE * dt;
			if (e->bitpos >= SUBAUD_DCS_BITS) {
				e->bitpos -= SUBAUD_DCS_BITS;
				e->last_level = bit_level(e, SUBAUD_DCS_BITS - 1);
				if (e->st.pending) {
					double keep = e->bitpos, last = e->last_level;

					enc_start_word(e, e->next_code, e->next_sense);
					e->bitpos = keep;
					e->last_level = last;
					enc_bump(e);
				}
			}
		}
		buf[i] += amp * v;
	}
}
