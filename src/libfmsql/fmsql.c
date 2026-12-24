/* FM noise squelch for two-way radio (fmsql.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <stddef.h>
#include "fmsql.h"

#define FMSQL_ITER	4		/* the band's high-pass and low-pass: 8th order each */
#define FMSQL_MIN_BAND	500.0		/* Hz between them at least */
#define FMSQL_AUDIO_LO	300.0		/* the audio band of the SINAD: 300 Hz .. -B */
#define FMSQL_REF	0.6		/* the standard test modulation: 60 % of the rated deviation */
#define FMSQL_ATTACK_S	0.030		/* above open_db this long: open (with the 20 ms window: ~50 ms) */
#define FMSQL_CLOSE_S	0.060		/* below close_db this long: closed */
#define FMSQL_NO_INPUT	1e-12		/* I/Q power below this: no input */

static const char *const modes[] = { "off", "noise", NULL };

const setting_t fmsql_settings[] = {
	{ "mode", SETTING_ENUM, offsetof(fmsql_cfg_t, mode), FMSQL_OFF, 0, 0, modes, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "carrier squelch: off, or noise (the discriminator's noise above the audio band)", NULL },
	{ "open", SETTING_DOUBLE, offsetof(fmsql_cfg_t, open_db), 10.0, 0.0, 40.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " dB", "opens at this SINAD (TIA-603-E 3.1.13: threshold below 8, preset below 12, tight above 15)", NULL },
	{ "close", SETTING_DOUBLE, offsetof(fmsql_cfg_t, close_db), 7.0, 0.0, 40.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " dB", "closes below this SINAD (at most open: the hysteresis)", NULL },
	{ NULL, 0, 0, 0, 0, 0, NULL, NULL, 0, 0, NULL, NULL, NULL },
};

void fmsql_cfg_defaults(fmsql_cfg_t *c)
{
	memset(c, 0, sizeof(*c));
	settings_defaults(fmsql_settings, c);
}

int fmsql_cfg_check(const fmsql_cfg_t *c, const char **bad)
{
	const char *b = NULL;

	if (c->mode != FMSQL_OFF && c->mode != FMSQL_NOISE)
		b = "mode";
	else if (!(c->open_db >= 0.0 && c->open_db <= 40.0))
		b = "open";
	else if (!(c->close_db >= 0.0 && c->close_db <= c->open_db))
		b = "close";
	if (bad)
		*bad = b;
	return b ? -EINVAL : 0;
}

static void bump(fmsql_t *s)
{
	s->st.seq++;
}

/* |H(f)|^2 of an iir_filter_t (iter equal biquads) */
static double iir_h2(const iir_filter_t *f, double hz, double fs)
{
	double w = 2.0 * M_PI * hz / fs, nr, ni, dr, di, h2;

	nr = f->a0 + f->a1 * cos(w) + f->a2 * cos(2.0 * w);
	ni = -f->a1 * sin(w) - f->a2 * sin(2.0 * w);
	dr = 1.0 + f->b1 * cos(w) + f->b2 * cos(2.0 * w);
	di = -f->b1 * sin(w) - f->b2 * sin(2.0 * w);
	h2 = (nr * nr + ni * ni) / (dr * dr + di * di);
	return pow(h2, f->iter);
}

void fmsql_set_deemphasis(fmsql_t *s, double tau_us)
{
	double f, num = 0.0, den = 0.0, df = 10.0;
	double wt = 2.0 * M_PI * tau_us * 1e-6, d1k = 1.0 + (wt * 1000.0) * (wt * 1000.0);

	/* the FM noise (density ~ f^2): in the audio band (after the de-emphasis, 1 at 1 kHz) per
	 * what the band filters pass (measured against the received SINAD: within 0.3 dB from 30
	 * down to 8 dB without emphasis) */
	for (f = df / 2.0; f < s->fs / 2.0; f += df) {
		den += f * f * iir_h2(&s->hp, f, s->fs) * iir_h2(&s->lp, f, s->fs);
		if (f >= FMSQL_AUDIO_LO && f < s->audio_bw)
			num += f * f * d1k / (1.0 + (wt * f) * (wt * f));
	}
	s->k_audio = num / den;
}

int fmsql_init(fmsql_t *s, double fs, double audio_bw, double chan_flat, double tau_us)
{
	double lo = audio_bw + 800.0, hi = chan_flat;

	memset(s, 0, sizeof(*s));
	s->fs = fs;
	fmsql_cfg_defaults(&s->cfg);
	if (hi > 0.45 * fs)
		hi = 0.45 * fs;
	if (hi - lo < FMSQL_MIN_BAND || audio_bw <= FMSQL_AUDIO_LO)
		return -EINVAL;
	iir_highpass_init(&s->hp, lo, (int)fs, FMSQL_ITER);
	iir_lowpass_init(&s->lp, hi, (int)fs, FMSQL_ITER);
	s->st.band_lo = lo;
	s->st.band_hi = hi;
	s->audio_bw = audio_bw;
	fmsql_set_deemphasis(s, tau_us);
	s->s_ref = FMSQL_REF * FMSQL_REF / 2.0;
	s->blk_len = (int)(FMSQL_BLOCK_S * fs);
	if (s->blk_len < 1)
		s->blk_len = 1;
	s->st.sinad_db = 0.0;
	return 0;
}

void fmsql_exit(fmsql_t *s)
{
	free(s->buf);
	s->buf = NULL;
	s->buf_size = 0;
}

int fmsql_apply(fmsql_t *s, const fmsql_cfg_t *c)
{
	int rc = fmsql_cfg_check(c, NULL);

	if (rc < 0)
		return rc;
	if (c->mode == FMSQL_OFF && s->st.open) {
		s->st.open = 0;
		s->above_s = s->below_s = 0.0;
	}
	s->cfg = *c;
	bump(s);
	return 0;
}

void fmsql_get_cfg(const fmsql_t *s, fmsql_cfg_t *c)
{
	*c = s->cfg;
}

void fmsql_get_status(const fmsql_t *s, fmsql_status_t *st)
{
	*st = s->st;
}

void fmsql_reset(fmsql_t *s)
{
	memset(s->hp.z1, 0, sizeof(s->hp.z1));
	memset(s->hp.z2, 0, sizeof(s->hp.z2));
	memset(s->lp.z1, 0, sizeof(s->lp.z1));
	memset(s->lp.z2, 0, sizeof(s->lp.z2));
	s->blk_n = 0;
	s->blk_sum = s->blk_iq = 0.0;
	s->win_pos = s->win_n = 0;
	s->above_s = s->below_s = 0.0;
	s->st.open = 0;
	s->st.sinad_db = 0.0;
	bump(s);
}

void fmsql_reset_counters(fmsql_t *s)
{
	s->st.opens = 0;
	bump(s);
}

/* a 5 ms block done: the window's estimate, the decision */
static void block(fmsql_t *s)
{
	double p = 0.0, n_audio, sinad, dt = (double)s->blk_len / s->fs;
	int i, no_input = (s->blk_iq / s->blk_len < FMSQL_NO_INPUT);

	s->win[s->win_pos] = s->blk_sum / s->blk_len;
	s->win_pos = (s->win_pos + 1) % FMSQL_WINDOW;
	if (s->win_n < FMSQL_WINDOW)
		s->win_n++;
	for (i = 0; i < s->win_n; i++)
		p += s->win[i];
	p /= s->win_n;
	n_audio = p * s->k_audio;
	sinad = (n_audio > 0.0) ? 10.0 * log10((s->s_ref + n_audio) / n_audio) : 99.0;
	if (no_input || s->win_n < FMSQL_WINDOW)
		sinad = 0.0;	/* no signal (or the window not full yet) */
	s->st.sinad_db = sinad;
	if (s->cfg.mode == FMSQL_OFF)
		return;
	if (!s->st.open) {
		s->above_s = (sinad >= s->cfg.open_db) ? s->above_s + dt : 0.0;
		if (s->above_s >= FMSQL_ATTACK_S) {
			s->st.open = 1;
			s->st.opens++;
			s->below_s = 0.0;
			bump(s);
		}
	} else {
		/* no input closes at once */
		s->below_s = (sinad < s->cfg.close_db) ? s->below_s + dt : 0.0;
		if (no_input || s->below_s >= FMSQL_CLOSE_S) {
			s->st.open = 0;
			s->above_s = 0.0;
			bump(s);
		}
	}
}

void fmsql_process(fmsql_t *s, const sample_t *disc, const float *iq, int n)
{
	int i;

	if (s->cfg.mode == FMSQL_OFF)
		return;
	if (n > s->buf_size) {
		sample_t *b = realloc(s->buf, sizeof(*b) * n);

		if (!b)
			return;
		s->buf = b;
		s->buf_size = n;
	}
	memcpy(s->buf, disc, sizeof(*disc) * n);
	iir_process(&s->hp, s->buf, n);
	iir_process(&s->lp, s->buf, n);
	for (i = 0; i < n; i++) {
		s->blk_sum += s->buf[i] * s->buf[i];
		s->blk_iq += (double)iq[2 * i] * iq[2 * i] + (double)iq[2 * i + 1] * iq[2 * i + 1];
		if (++s->blk_n == s->blk_len) {
			block(s);
			s->blk_n = 0;
			s->blk_sum = s->blk_iq = 0.0;
		}
	}
}
