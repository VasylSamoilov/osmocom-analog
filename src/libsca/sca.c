/* SCA: FM subcarriers in the FM broadcast multiplex (sca.h)
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <strings.h>
#include "sca.h"

#ifndef SCA_PASS_GUARD
#define SCA_PASS_GUARD	3000.0		/* the TX shaping filter: flat to deviation + this */
#endif
#ifndef SCA_STOP_GUARD
#define SCA_STOP_GUARD	5000.0		/* stopped from deviation + this (Hz each side) */
#endif
#ifndef SCA_RX_PASS_GUARD
#define SCA_RX_PASS_GUARD 3000.0	/* the RX channel filter: flat to deviation + this */
#endif
#ifndef SCA_RX_STOP_GUARD
#define SCA_RX_STOP_GUARD 4000.0	/* stopped from deviation + this (below 75 kHz: RDS beside it) */
#endif
#ifndef SCA_RX_STOP_GUARD_HI
#define SCA_RX_STOP_GUARD_HI 5000.0	/* above 75 kHz (92k: nothing to keep out, 4 kHz costs 2 dB) */
#endif
/* (test_sca sweep, 1 kHz at full deviation, 67k +-6 kHz: TX / RX guards 2 / 2 kHz SINAD 39.6 dB,
 * 3 / 3 kHz 52.3 dB; the 67k transmitter puts -49 dB re 100 % onto RDS's band either way.
 * osmoradio's multiplex (busy stereo test signal, RDS 6.7 %), RX pass / stop guards against the
 * 67k SINAD, +-6 kHz with RDS / without, +-4 kHz with / without: 3 / 5 kHz 16.5 / 49.2, 36.8 /
 * 49.1; 3 / 4 kHz 17.0 / 47.2, 47.0 / 47.1; 1.5 / 3 kHz 31.8 / 34.0, 33.9 / 33.9. RDS's upper
 * half is in the +-6 kHz channel: no filter helps it, so +-4 kHz beside RDS (SCA_DEV_RDS)) */
#define SCA_FILT_ATTEN	80.0		/* dB */
#define SCA_AUDIO_STOP	1.3		/* the audio low-pass: stopped from audio_bw x this */
#define SCA_LIM_AHEAD_S	0.005		/* the scaler: look-ahead */
#define SCA_LIM_REL_S	1.5		/* release */
#define SCA_LIM_TARGET	0.98		/* of the rated deviation (the samples at the audio rate) */
#define SCA_EMPH_POLE	20000.0		/* the pre-emphasis' upper pole (Hz) */
#define SCA_MEAS_S	1.0		/* the RX measurements over this */

static const char *const modes[] = { "off", "on", NULL };
static const char *const sqls[] = { "off", "noise", NULL };
static const char *const chans[] = { "mono", "left", "right", NULL };

const setting_t sca_settings[] = {
	{ "mode", SETTING_ENUM, offsetof(sca_cfg_t, mode), SCA_ON, 0, 0, modes, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "the subcarrier: off or on", NULL },
	{ "freq", SETTING_DOUBLE, offsetof(sca_cfg_t, freq), 67000.0, 20000.0, 99000.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_REINIT, " Hz", "subcarrier frequency (67k, 92k, or Hz)", NULL },
	{ "dev", SETTING_DOUBLE, offsetof(sca_cfg_t, deviation), 6000.0, 1000.0, 15000.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_REINIT, " Hz", "rated deviation of the subcarrier: 0 dBFS (practice +-6 kHz at 67k, +-4 kHz for less crosstalk; 92k: +-5 kHz)", NULL },
	{ "inj", SETTING_DOUBLE, offsetof(sca_cfg_t, injection), 10.0, 0.5, 30.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " %", "injection: the subcarrier's modulation of the carrier, % of 75 kHz (practice 10)", NULL },
	{ "bw", SETTING_DOUBLE, offsetof(sca_cfg_t, audio_bw), 5000.0, 1000.0, 10000.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_REINIT, " Hz", "audio bandwidth (practice 5 kHz)", NULL },
	{ "emph", SETTING_DOUBLE, offsetof(sca_cfg_t, emph_us), 0.0, 0.0, 300.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_REINIT, " us", "pre- / de-emphasis time constant, 0 flat (no standard: stations measured flat .. ~150 us)", NULL },
	{ "sql", SETTING_ENUM, offsetof(sca_cfg_t, sql), FMSQL_NOISE, 0, 0, sqls, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "RX squelch: off, or noise (mutes when the subcarrier is missing or weak)", NULL },
	{ "open", SETTING_DOUBLE, offsetof(sca_cfg_t, sql_open), 12.0, 0.0, 40.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " dB", "the squelch opens at this SINAD", NULL },
	{ "close", SETTING_DOUBLE, offsetof(sca_cfg_t, sql_close), 8.0, 0.0, 40.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " dB", "the squelch closes below this SINAD (at most open)", NULL },
	{ "tx-dev", SETTING_STRING, offsetof(sca_cfg_t, tx_dev), 0, 0, SCA_NAME_MAX, NULL, NULL,
	  SETTING_REFUSE, SETTING_RESTART, NULL, "TX audio from this sound card", NULL },
	{ "tx-ch", SETTING_ENUM, offsetof(sca_cfg_t, tx_ch), SCA_CH_MONO, 0, 0, chans, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "its channel: left, right, or mono (both mixed)", NULL },
	{ "tx-file", SETTING_STRING, offsetof(sca_cfg_t, tx_file), 0, 0, SCA_NAME_MAX, NULL, NULL,
	  SETTING_REFUSE, SETTING_RESTART, NULL, "TX audio from this WAV file, in a loop", NULL },
	{ "tone", SETTING_DOUBLE, offsetof(sca_cfg_t, tone), 0.0, 0.0, 10000.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " Hz", "TX a test tone instead of the audio (0: none)", NULL },
	{ "tone-db", SETTING_DOUBLE, offsetof(sca_cfg_t, tone_db), -6.0, -60.0, 0.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " dBFS", "the test tone's level (0 dBFS = the rated deviation)", NULL },
	{ "rx-dev", SETTING_STRING, offsetof(sca_cfg_t, rx_dev), 0, 0, SCA_NAME_MAX, NULL, NULL,
	  SETTING_REFUSE, SETTING_RESTART, NULL, "RX audio to this sound card", NULL },
	{ "rx-ch", SETTING_ENUM, offsetof(sca_cfg_t, rx_ch), SCA_CH_MONO, 0, 0, chans, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "its channel: left, right, or mono (to both)", NULL },
	{ "rx-file", SETTING_STRING, offsetof(sca_cfg_t, rx_file), 0, 0, SCA_NAME_MAX, NULL, NULL,
	  SETTING_REFUSE, SETTING_RESTART, NULL, "RX audio to this WAV file", NULL },
	{ NULL, 0, 0, 0, 0, 0, NULL, NULL, 0, 0, NULL, NULL, NULL },
};

void sca_cfg_defaults(sca_cfg_t *c, double freq)
{
	memset(c, 0, sizeof(*c));
	settings_defaults(sca_settings, c);
	if (freq > 0.0)
		c->freq = freq;
	if (c->freq > 75000.0)
		c->deviation = 5000.0;
}

int sca_rds_too_close(const sca_cfg_t *c)
{
	return c->freq < 75000.0 && c->deviation > SCA_DEV_RDS;
}

int sca_beside_rds(sca_cfg_t *c)
{
	if (!sca_rds_too_close(c))
		return 0;
	c->deviation = SCA_DEV_RDS;
	return 1;
}

int sca_cfg_check(const sca_cfg_t *c, const char **bad)
{
	const char *b = NULL;

	if (c->mode != SCA_OFF && c->mode != SCA_ON)
		b = "mode";
	else if (!(c->freq >= 20000.0 && c->freq <= 99000.0))
		b = "freq";
	else if (!(c->deviation >= 1000.0 && c->deviation <= 15000.0))
		b = "dev";
	else if (!(c->injection >= 0.5 && c->injection <= 30.0))
		b = "inj";
	else if (!(c->audio_bw >= 1000.0 && c->audio_bw <= 10000.0))
		b = "bw";
	else if (!(c->emph_us >= 0.0 && c->emph_us <= 300.0))
		b = "emph";
	else if (c->sql != FMSQL_OFF && c->sql != FMSQL_NOISE)
		b = "sql";
	else if (!(c->sql_open >= 0.0 && c->sql_open <= 40.0))
		b = "open";
	else if (!(c->sql_close >= 0.0 && c->sql_close <= c->sql_open))
		b = "close";
	else if (c->tx_ch < SCA_CH_MONO || c->tx_ch > SCA_CH_RIGHT)
		b = "tx-ch";
	else if (c->rx_ch < SCA_CH_MONO || c->rx_ch > SCA_CH_RIGHT)
		b = "rx-ch";
	else if (!(c->tone >= 0.0 && c->tone <= 10000.0))
		b = "tone";
	else if (!(c->tone_db >= -60.0 && c->tone_db <= 0.0))
		b = "tone-db";
	if (bad)
		*bad = b;
	return b ? -EINVAL : 0;
}

int sca_parse_freq(const char *text, double *hz)
{
	char *end;
	double v;

	if (!strcasecmp(text, "67k")) {
		*hz = 67000.0;
		return 0;
	}
	if (!strcasecmp(text, "92k")) {
		*hz = 92000.0;
		return 0;
	}
	v = strtod(text, &end);
	if (end == text)
		return -EINVAL;
	if (*end == 'k' || *end == 'K') {
		v *= 1000.0;
		end++;
	}
	if (*end || !(v >= 20000.0 && v <= 99000.0))
		return -EINVAL;
	*hz = v;
	return 0;
}

void sca_tx_band(const sca_cfg_t *c, double *lo, double *hi)
{
	*lo = c->freq - c->deviation - SCA_PASS_GUARD;
	*hi = c->freq + c->deviation + SCA_PASS_GUARD;
}

void sca_inst_band(const sca_cfg_t *c, double *lo, double *hi)
{
	*lo = c->freq - c->deviation;
	*hi = c->freq + c->deviation;
}

double sca_extent(const sca_cfg_t *c)
{
	double tx = SCA_STOP_GUARD, rx = (c->freq > 75000.0) ? SCA_RX_STOP_GUARD_HI : SCA_RX_STOP_GUARD;

	return c->freq + c->deviation + ((tx > rx) ? tx : rx);
}

int sca_budget_check(int std, int stereo, double other_pct, double other_lo, double other_hi, double above75_pct,
		     const sca_cfg_t *c, int n, char *err, size_t len)
{
	double sum = other_pct, above = above75_pct, lo, hi, lo2, hi2;
	int i, j;

	if (err && len)
		err[0] = '\0';
	for (i = 0; i < n; i++) {
		if (c[i].mode != SCA_ON)
			continue;
		/* both rules on the instantaneous frequency: BS.450 says so, the FCC's 1983 order
		 * (FCC 83-154 para 35) permits "instantaneous sidebands up to 99 kHz" */
		sca_inst_band(&c[i], &lo, &hi);
		if (std == SCA_STD_ITU) {
			if (lo < 53000.0 || hi > 76000.0) {
				snprintf(err, len, "SCA %.0f Hz +-%.0f: ITU-R BS.450 keeps a supplementary programme within 53 .. 76 kHz", c[i].freq, c[i].deviation);
				return -ERANGE;
			}
		} else {
			double floor = stereo ? 53000.0 : 20000.0;

			if (lo < floor || hi > 99000.0) {
				snprintf(err, len, "SCA %.0f Hz +-%.0f reaches %.0f .. %.0f Hz: 47 CFR 73.319 allows %.0f .. 99000 Hz%s", c[i].freq, c[i].deviation, lo, hi, floor, stereo ? " with stereo" : "");
				return -ERANGE;
			}
		}
		/* overlaps: the instantaneous frequency too (RDS at 57 kHz lives beside 67 kHz) */
		if (other_hi > other_lo && lo < other_hi && hi > other_lo) {
			snprintf(err, len, "SCA %.0f Hz (%.0f .. %.0f Hz) overlaps another subcarrier at %.0f .. %.0f Hz", c[i].freq, lo, hi, other_lo, other_hi);
			return -ERANGE;
		}
		for (j = 0; j < i; j++) {
			if (c[j].mode != SCA_ON)
				continue;
			sca_inst_band(&c[j], &lo2, &hi2);
			if (lo < hi2 && hi > lo2) {
				snprintf(err, len, "SCA %.0f Hz and %.0f Hz overlap", c[j].freq, c[i].freq);
				return -ERANGE;
			}
		}
		sum += c[i].injection;
		if (c[i].freq > 75000.0)
			above += c[i].injection;
	}
	if (std == SCA_STD_ITU) {
		if (sum > 10.0 + 1e-9) {
			snprintf(err, len, "the supplementary signals add up to %.1f %%: ITU-R BS.450 allows 10 %%", sum);
			return -ERANGE;
		}
	} else {
		double max = stereo ? 20.0 : 30.0;

		if (sum > max + 1e-9) {
			snprintf(err, len, "the subcarriers add up to %.1f %%: 47 CFR 73.319 allows %.0f %% (%s)", sum, max, stereo ? "stereo" : "mono");
			return -ERANGE;
		}
		if (above > 10.0 + 1e-9) {
			snprintf(err, len, "the subcarriers above 75 kHz add up to %.1f %%: 47 CFR 73.319 allows 10 %%", above);
			return -ERANGE;
		}
	}
	return 0;
}

/* the look-ahead scaler (as osmoradio's, on samples: the audio is far below half the rate) */
static void lim_init(sca_lim_t *l, double fs)
{
	int i;

	memset(l, 0, sizeof(*l));
	l->d = (int)(fs * SCA_LIM_AHEAD_S);
	if (l->d < 1)
		l->d = 1;
	if (l->d > SCA_LIM_MAX)
		l->d = SCA_LIM_MAX;
	l->target = SCA_LIM_TARGET;
	l->rel_alpha = 1.0 - exp(-1.0 / (SCA_LIM_REL_S * fs));
	l->g = l->g_min = 1.0;
	l->box = l->d;
	for (i = 0; i < l->d; i++)
		l->hist[i] = 1.0;
}

static sample_t lim_process(sca_lim_t *l, sample_t x)
{
	const int d = l->d, q = SCA_LIM_MAX + 2;
	double a = fabs(x), r = (a > l->target) ? l->target / a : 1.0, m, gb;
	sample_t o;
	int k;

	/* the least gain over the last d + 1 samples (monotonic deque) */
	while (l->dq_tail != l->dq_head && l->dq_val[(l->dq_tail + q - 1) % q] >= r)
		l->dq_tail = (l->dq_tail + q - 1) % q;
	l->dq_val[l->dq_tail] = r;
	l->dq_idx[l->dq_tail] = l->n;
	l->dq_tail = (l->dq_tail + 1) % q;
	while (l->dq_idx[l->dq_head] <= l->n - (d + 1))
		l->dq_head = (l->dq_head + 1) % q;
	m = l->dq_val[l->dq_head];
	/* averaged over d: down when the sample needing it leaves the delay line */
	l->box += m - l->hist[l->pos];
	l->hist[l->pos] = m;
	if (++l->pos == d)
		l->pos = 0;
	if ((l->n & 0xfffff) == 0) {
		l->box = 0.0;
		for (k = 0; k < d; k++)
			l->box += l->hist[k];
	}
	gb = l->box / d;
	if (gb < l->g)
		l->g = gb;
	else
		l->g += (gb - l->g) * l->rel_alpha;
	if (l->g < l->g_min)
		l->g_min = l->g;
	if (l->g < 0.9999)
		l->limited++;
	o = l->dl[l->dl_pos];
	l->dl[l->dl_pos] = x;
	if (++l->dl_pos == d)
		l->dl_pos = 0;
	l->n++;
	return o * l->g;
}

/* bilinear first order: pre (1 + s tau) / (1 + s tau2), de 1 / (1 + s tau); gain 1 at DC */
static void emph_init(sca_emph_t *e, double fs, double tau_us, int pre)
{
	double tau = tau_us * 1e-6, tau2, k = 2.0 * fs, a0, a1, b0, b1;
	double pole = SCA_EMPH_POLE;

	memset(e, 0, sizeof(*e));
	if (tau <= 0.0)
		return;
	e->on = 1;
	if (pole > 0.4 * fs)
		pole = 0.4 * fs;
	tau2 = 1.0 / (2.0 * M_PI * pole);
	if (pre) {
		/* (1 + s tau) / (1 + s tau2) */
		b0 = 1.0 + tau * k;
		b1 = 1.0 - tau * k;
		a0 = 1.0 + tau2 * k;
		a1 = 1.0 - tau2 * k;
	} else {
		/* 1 / (1 + s tau) */
		b0 = 1.0;
		b1 = 1.0;
		a0 = 1.0 + tau * k;
		a1 = 1.0 - tau * k;
	}
	e->b0 = b0 / a0;
	e->b1 = b1 / a0;
	e->a1 = a1 / a0;
}

static inline double emph_process(sca_emph_t *e, double x)
{
	double y;

	if (!e->on)
		return x;
	y = e->b0 * x + e->b1 * e->x1 - e->a1 * e->y1;
	e->x1 = x;
	e->y1 = y;
	return y;
}

/* the subcarrier: a rotator, renormalised now and then */
static void nco_init(double *re, double *im, double *rre, double *rim, unsigned long *n, double f, double fs)
{
	*re = 1.0;
	*im = 0.0;
	*rre = cos(2.0 * M_PI * f / fs);
	*rim = sin(2.0 * M_PI * f / fs);
	*n = 0;
}

static inline void nco_step(double *re, double *im, double rre, double rim, unsigned long *n)
{
	double a = *re * rre - *im * rim, b = *re * rim + *im * rre;

	if ((++*n & 1023) == 0) {
		double g = 1.5 - 0.5 * (a * a + b * b);

		a *= g;
		b *= g;
	}
	*re = a;
	*im = b;
}

/* ---------------------------------------------------------------- TX */

int sca_tx_init(sca_tx_t *t, double fa, double fs, const sca_cfg_t *c)
{
	const char *bad;
	double pass, stop;

	memset(t, 0, sizeof(*t));
	if (sca_cfg_check(c, &bad) < 0)
		return -EINVAL;
	t->fa = fa;
	t->fs = fs;
	t->cfg = *c;
	if (c->freq + c->deviation + SCA_STOP_GUARD >= fs / 2.0)
		return -EINVAL;
	if (resamp_init_filter(&t->alp, (int)lround(fa), c->audio_bw, c->audio_bw * SCA_AUDIO_STOP, SCA_FILT_ATTEN) < 0)
		return -EINVAL;
	emph_init(&t->emph, fa, c->emph_us, 1);
	lim_init(&t->lim, fa);
	pass = c->deviation + SCA_PASS_GUARD;
	stop = c->deviation + SCA_STOP_GUARD;
	if (stop >= fa / 2.0 || resamp_init_band(&t->up, (int)lround(fa), (int)lround(fs), pass, stop, SCA_FILT_ATTEN) < 0
	 || resamp_max_out(&t->up) > SCA_CARRY / 2) {
		resamp_exit(&t->alp);
		return -EINVAL;
	}
	nco_init(&t->nco_re, &t->nco_im, &t->rot_re, &t->rot_im, &t->nco_n, c->freq, fs);
	t->inj = c->injection / 100.0;
	t->st.gain_min = 1.0;
	return 0;
}

void sca_tx_exit(sca_tx_t *t)
{
	resamp_exit(&t->alp);
	resamp_exit(&t->up);
}

int sca_tx_apply(sca_tx_t *t, const sca_cfg_t *c)
{
	const char *bad;
	sca_cfg_t old = t->cfg;
	int rc;

	if (sca_cfg_check(c, &bad) < 0)
		return -EINVAL;
	if (c->freq != old.freq || c->deviation != old.deviation || c->audio_bw != old.audio_bw || c->emph_us != old.emph_us) {
		sca_tx_t n;

		rc = sca_tx_init(&n, t->fa, t->fs, c);
		if (rc < 0)
			return rc;
		n.st = t->st;
		sca_tx_exit(t);
		*t = n;
	} else {
		t->cfg = *c;
		t->inj = c->injection / 100.0;
	}
	t->st.seq++;
	return 0;
}

void sca_tx_get_status(const sca_tx_t *t, sca_tx_status_t *st)
{
	*st = t->st;
	st->gain_min = t->lim.g_min;
	st->limited = t->lim.limited;
}

void sca_tx_reset_counters(sca_tx_t *t)
{
	t->lim.g_min = t->lim.g;
	t->lim.limited = 0;
	t->st.peak = 0.0;
	t->st.seq++;
}

int sca_tx_need(const sca_tx_t *t, int n)
{
	int m = n - t->carry;

	if (m <= 0)
		return 0;
	return resamp_need(&t->up, m);
}

static inline void tx_emit(sca_tx_t *t, sample_t zi, sample_t zq, sample_t *mpx)
{
	*mpx += t->inj * (zi * t->nco_re - zq * t->nco_im);
	nco_step(&t->nco_re, &t->nco_im, t->rot_re, t->rot_im, &t->nco_n);
}

void sca_tx_process(sca_tx_t *t, const sample_t *audio, int na, sample_t *mpx, int n)
{
	sample_t oi[SCA_CARRY], oq[SCA_CARRY], y, dummy;
	double tone_amp = pow(10.0, t->cfg.tone_db / 20.0), w = 2.0 * M_PI * t->cfg.tone / t->fa;
	double k = 2.0 * M_PI * t->cfg.deviation / t->fa;
	int i, j = 0, m, c = 0;

	/* what the last call made beyond its n */
	while (j < n && c < t->carry) {
		tx_emit(t, t->carry_i[c], t->carry_q[c], &mpx[j]);
		c++;
		j++;
	}
	if (c) {
		memmove(t->carry_i, t->carry_i + c, (t->carry - c) * sizeof(sample_t));
		memmove(t->carry_q, t->carry_q + c, (t->carry - c) * sizeof(sample_t));
		t->carry -= c;
	}
	for (i = 0; i < na; i++) {
		double x;

		if (t->cfg.tone > 0.0) {
			x = tone_amp * sin(t->tone_ph);
			t->tone_ph += w;
			if (t->tone_ph >= 2.0 * M_PI)
				t->tone_ph -= 2.0 * M_PI;
		} else
			x = audio ? audio[i] : 0.0;
		x = emph_process(&t->emph, x);
		resamp_process(&t->alp, x, 0.0, &y, &dummy);
		y = lim_process(&t->lim, y);
		if (fabs(y) > t->st.peak)
			t->st.peak = fabs(y);
		t->phi += k * y;
		if (t->phi > M_PI)
			t->phi -= 2.0 * M_PI;
		else if (t->phi < -M_PI)
			t->phi += 2.0 * M_PI;
		m = resamp_process(&t->up, cos(t->phi), sin(t->phi), oi, oq);
		for (c = 0; c < m; c++) {
			if (j < n) {
				tx_emit(t, oi[c], oq[c], &mpx[j]);
				j++;
			} else if (t->carry < SCA_CARRY) {
				t->carry_i[t->carry] = oi[c];
				t->carry_q[t->carry] = oq[c];
				t->carry++;
			}
		}
	}
}

/* ---------------------------------------------------------------- RX */

int sca_rx_init(sca_rx_t *r, double fs, double fa, const sca_cfg_t *c)
{
	const char *bad;
	fmsql_cfg_t q;
	double pass, stop;

	memset(r, 0, sizeof(*r));
	if (sca_cfg_check(c, &bad) < 0)
		return -EINVAL;
	r->fs = fs;
	r->fa = fa;
	r->cfg = *c;
	pass = c->deviation + SCA_RX_PASS_GUARD;
	stop = c->deviation + ((c->freq > 75000.0) ? SCA_RX_STOP_GUARD_HI : SCA_RX_STOP_GUARD);
	if (c->freq + stop >= fs / 2.0 || stop >= fa / 2.0)
		return -EINVAL;
	nco_init(&r->nco_re, &r->nco_im, &r->rot_re, &r->rot_im, &r->nco_n, c->freq, fs);
	if (resamp_init_band(&r->down, (int)lround(fs), (int)lround(fa), pass, stop, SCA_FILT_ATTEN) < 0)
		return -EINVAL;
	if (resamp_init_filter(&r->alp, (int)lround(fa), c->audio_bw, c->audio_bw * SCA_AUDIO_STOP, SCA_FILT_ATTEN) < 0) {
		resamp_exit(&r->down);
		return -EINVAL;
	}
	emph_init(&r->emph, fa, c->emph_us, 0);
	r->last_re = 1.0;
	r->sql_ok = (fmsql_init(&r->sql, fa, c->audio_bw, pass, c->emph_us) == 0);
	if (r->sql_ok) {
		fmsql_cfg_defaults(&q);
		q.mode = c->sql;
		q.open_db = c->sql_open;
		q.close_db = c->sql_close;
		fmsql_apply(&r->sql, &q);
	}
	r->m_len = (long)(fa * SCA_MEAS_S);
	r->st.open = !(r->sql_ok && c->sql == FMSQL_NOISE);
	return 0;
}

void sca_rx_exit(sca_rx_t *r)
{
	resamp_exit(&r->down);
	resamp_exit(&r->alp);
	if (r->sql_ok)
		fmsql_exit(&r->sql);
	free(r->disc);
	free(r->iq);
	r->disc = NULL;
	r->iq = NULL;
}

int sca_rx_apply(sca_rx_t *r, const sca_cfg_t *c)
{
	const char *bad;
	sca_cfg_t old = r->cfg;

	if (sca_cfg_check(c, &bad) < 0)
		return -EINVAL;
	if (c->freq != old.freq || c->deviation != old.deviation || c->audio_bw != old.audio_bw || c->emph_us != old.emph_us) {
		sca_rx_t n;
		int rc = sca_rx_init(&n, r->fs, r->fa, c);

		if (rc < 0)
			return rc;
		sca_rx_exit(r);
		*r = n;
	} else {
		r->cfg = *c;
		if (r->sql_ok) {
			fmsql_cfg_t q;

			fmsql_get_cfg(&r->sql, &q);
			q.mode = c->sql;
			q.open_db = c->sql_open;
			q.close_db = c->sql_close;
			fmsql_apply(&r->sql, &q);
		}
	}
	r->st.seq++;
	return 0;
}

void sca_rx_get_status(const sca_rx_t *r, sca_rx_status_t *st)
{
	*st = r->st;
}

void sca_rx_reset(sca_rx_t *r)
{
	if (r->sql_ok)
		fmsql_reset(&r->sql);
	r->m_sum = r->m_sum2 = r->m_peak = r->m_mag = 0.0;
	r->m_n = 0;
	r->st.seq++;
}

int sca_rx_max_out(const sca_rx_t *r, int n)
{
	return resamp_gives(&r->down, n) + resamp_max_out(&r->down);
}

static void rx_measure(sca_rx_t *r, double d, double mag)
{
	r->m_sum += d;
	r->m_sum2 += d * d;
	if (fabs(d) > r->m_peak)
		r->m_peak = fabs(d);
	r->m_mag += mag;
	if (++r->m_n >= r->m_len) {
		double mean = r->m_sum / r->m_n, var = r->m_sum2 / r->m_n - mean * mean;

		r->st.offset_hz = mean * r->cfg.deviation;
		r->st.dev_rms = sqrt(var > 0.0 ? var : 0.0) * r->cfg.deviation;
		r->st.dev_peak = r->m_peak * r->cfg.deviation;
		r->st.injection = 100.0 * r->m_mag / r->m_n;
		r->m_sum = r->m_sum2 = r->m_peak = r->m_mag = 0.0;
		r->m_n = 0;
		r->st.seq++;
	}
}

int sca_rx_process(sca_rx_t *r, const sample_t *mpx, int n, sample_t *audio)
{
	sample_t oi[SCA_CARRY], oq[SCA_CARRY], y, dummy;
	double k = r->fa / (2.0 * M_PI * r->cfg.deviation);
	int max = sca_rx_max_out(r, n), i, c, m, na = 0;
	fmsql_status_t q;

	if (max > r->buf_size) {
		sample_t *d = realloc(r->disc, max * sizeof(*d));
		float *iq;

		if (!d)
			return 0;
		r->disc = d;
		iq = realloc(r->iq, 2 * max * sizeof(*iq));
		if (!iq)
			return 0;
		r->iq = iq;
		r->buf_size = max;
	}
	for (i = 0; i < n; i++) {
		double s = 2.0 * mpx[i];

		m = resamp_process(&r->down, s * r->nco_re, -s * r->nco_im, oi, oq);
		nco_step(&r->nco_re, &r->nco_im, r->rot_re, r->rot_im, &r->nco_n);
		for (c = 0; c < m && na < max; c++) {
			double re = oi[c] * r->last_re + oq[c] * r->last_im;
			double im = oq[c] * r->last_re - oi[c] * r->last_im;
			double d = (re == 0.0 && im == 0.0) ? 0.0 : atan2(im, re) * k;

			r->last_re = oi[c];
			r->last_im = oq[c];
			r->disc[na] = d;
			r->iq[2 * na] = oi[c];
			r->iq[2 * na + 1] = oq[c];
			rx_measure(r, d, sqrt(oi[c] * oi[c] + oq[c] * oq[c]));
			na++;
		}
	}
	if (r->sql_ok && r->cfg.sql == FMSQL_NOISE) {
		fmsql_process(&r->sql, r->disc, r->iq, na);
		fmsql_get_status(&r->sql, &q);
		if (q.open != r->st.open)
			r->st.seq++;
		r->st.open = q.open;
		r->st.sinad_db = q.sinad_db;
	} else
		r->st.open = 1;
	for (i = 0; i < na; i++) {
		double x = emph_process(&r->emph, r->disc[i]);

		resamp_process(&r->alp, x, 0.0, &y, &dummy);
		audio[i] = r->st.open ? y * SCA_RX_LEVEL : 0.0;
	}
	return na;
}
