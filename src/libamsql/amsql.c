/* AM carrier squelch (amsql.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <stddef.h>
#include "amsql.h"

#define AMSQL_CAR_HZ	100.0	/* the carrier: I/Q low-passed to this */
#define AMSQL_NB_HZ	500.0	/* a noise band: +-500 Hz around its centre */
#define AMSQL_ITER	2
#define AMSQL_ATTACK_S	0.030
#define AMSQL_CLOSE_S	0.060
#define AMSQL_NO_INPUT	1e-12
#define AMSQL_BLOCK_S	0.005
#define AMSQL_NOISE_TC_S 0.200	/* the noise bands' averaging (and the open carrier's reference) */
#define AMSQL_DROP	0.01	/* the carrier 20 dB below its level while open: closed at once */

static const char *const modes[] = { "off", "carrier", NULL };

const setting_t amsql_settings[] = {
	{ "mode", SETTING_ENUM, offsetof(amsql_cfg_t, mode), AMSQL_OFF, 0, 0, modes, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "AM squelch: off, or carrier (its power against the noise beside the channel)", NULL },
	{ "open", SETTING_DOUBLE, offsetof(amsql_cfg_t, open_db), 10.0, 0.0, 60.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " dB", "opens at this carrier-to-noise in the channel (2 x -B)", NULL },
	{ "close", SETTING_DOUBLE, offsetof(amsql_cfg_t, close_db), 7.0, 0.0, 60.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " dB", "closes below this (at most open: the hysteresis)", NULL },
	{ NULL, 0, 0, 0, 0, 0, NULL, NULL, 0, 0, NULL, NULL, NULL },
};

void amsql_cfg_defaults(amsql_cfg_t *c)
{
	memset(c, 0, sizeof(*c));
	settings_defaults(amsql_settings, c);
}

int amsql_cfg_check(const amsql_cfg_t *c, const char **bad)
{
	const char *b = NULL;

	if (c->mode != AMSQL_OFF && c->mode != AMSQL_CARRIER)
		b = "mode";
	else if (!(c->open_db >= 0.0 && c->open_db <= 60.0))
		b = "open";
	else if (!(c->close_db >= 0.0 && c->close_db <= c->open_db))
		b = "close";
	if (bad)
		*bad = b;
	return b ? -EINVAL : 0;
}

static void bump(amsql_t *s)
{
	s->st.seq++;
}

static double enbw(const iir_filter_t *f, double fs);

int amsql_init(amsql_t *s, double fs, double audio_bw)
{
	const double off[AMSQL_BANDS] = { 1000.0, -1000.0, 3000.0, -3000.0 };
	int i;

	memset(s, 0, sizeof(*s));
	s->fs = fs;
	s->bw = audio_bw;
	amsql_cfg_defaults(&s->cfg);
	iir_lowpass_init(&s->car_i, AMSQL_CAR_HZ, (int)fs, AMSQL_ITER);
	iir_lowpass_init(&s->car_q, AMSQL_CAR_HZ, (int)fs, AMSQL_ITER);
	for (i = 0; i < AMSQL_BANDS; i++) {
		double f = (off[i] > 0.0) ? audio_bw + off[i] : -audio_bw + off[i];

		if (fabs(f) + AMSQL_NB_HZ >= 0.45 * fs)
			continue;
		s->nb_f[s->st.bands] = f;
		iir_lowpass_init(&s->nb_i[s->st.bands], AMSQL_NB_HZ, (int)fs, AMSQL_ITER);
		iir_lowpass_init(&s->nb_q[s->st.bands], AMSQL_NB_HZ, (int)fs, AMSQL_ITER);
		s->st.bands++;
	}
	if (!s->st.bands)
		return -EINVAL;
	s->nb_enbw = enbw(&s->nb_i[0], fs);
	s->blk_len = (int)(AMSQL_BLOCK_S * fs);
	if (s->blk_len < 1)
		s->blk_len = 1;
	return 0;
}

void amsql_exit(amsql_t *s)
{
	free(s->buf);
	s->buf = NULL;
	s->buf_size = 0;
}

int amsql_apply(amsql_t *s, const amsql_cfg_t *c)
{
	int rc = amsql_cfg_check(c, NULL);

	if (rc < 0)
		return rc;
	if (c->mode == AMSQL_OFF && s->st.open) {
		s->st.open = 0;
		s->above_s = s->below_s = 0.0;
	}
	s->cfg = *c;
	bump(s);
	return 0;
}

void amsql_get_cfg(const amsql_t *s, amsql_cfg_t *c)
{
	*c = s->cfg;
}

void amsql_get_status(const amsql_t *s, amsql_status_t *st)
{
	*st = s->st;
}

void amsql_reset(amsql_t *s)
{
	s->blk_n = 0;
	s->win_pos = s->win_n = 0;
	s->above_s = s->below_s = 0.0;
	memset(s->nb_avg, 0, sizeof(s->nb_avg));
	s->car_ref = 0.0;
	s->st.open = 0;
	s->st.cnr_db = 0.0;
	bump(s);
}

void amsql_reset_counters(amsql_t *s)
{
	s->st.opens = 0;
	bump(s);
}

/* the equivalent noise bandwidth of a complex low-pass of iter biquads (Hz, both sides) */
static double enbw(const iir_filter_t *f, double fs)
{
	double sum = 0.0, df = 5.0, hz;

	for (hz = df / 2.0; hz < fs / 2.0; hz += df) {
		double w = 2.0 * M_PI * hz / fs, nr, ni, dr, di;

		nr = f->a0 + f->a1 * cos(w) + f->a2 * cos(2.0 * w);
		ni = -f->a1 * sin(w) - f->a2 * sin(2.0 * w);
		dr = 1.0 + f->b1 * cos(w) + f->b2 * cos(2.0 * w);
		di = -f->b1 * sin(w) - f->b2 * sin(2.0 * w);
		sum += pow((nr * nr + ni * ni) / (dr * dr + di * di), f->iter) * df;
	}
	return 2.0 * sum;
}

static void block(amsql_t *s)
{
	double car = 0.0, nmin = -1.0, cnr, dt = (double)s->blk_len / s->fs;
	int i, k, no_input = (s->blk_iq / s->blk_len < AMSQL_NO_INPUT);

	/* the carrier over the window (20 ms) */
	s->win_car[s->win_pos] = s->blk_car / s->blk_len;
	s->win_pos = (s->win_pos + 1) % AMSQL_WINDOW;
	if (s->win_n < AMSQL_WINDOW)
		s->win_n++;
	for (i = 0; i < s->win_n; i++)
		car += s->win_car[i];
	/* each band's power over 200 ms (the floor changes slowly; the minimum of short, noisy
	 * estimates read 1 dB low), the quietest of them */
	for (k = 0; k < s->st.bands; k++) {
		double a = dt / AMSQL_NOISE_TC_S, p = s->blk_nb[k] / s->blk_len;

		s->nb_avg[k] = (s->nb_avg[k] > 0.0) ? s->nb_avg[k] + (p - s->nb_avg[k]) * a : p;
		if (nmin < 0.0 || s->nb_avg[k] < nmin)
			nmin = s->nb_avg[k];
	}
	/* the noise density from the quietest band, over the channel (2 x B) */
	{
		double n0 = nmin / s->nb_enbw;

		cnr = (n0 > 0.0) ? 10.0 * log10((car / s->win_n) / (n0 * 2.0 * s->bw) + 1e-30) : 99.0;
	}
	if (no_input || s->win_n < AMSQL_WINDOW)
		cnr = -99.0;
	s->st.cnr_db = cnr;
	if (s->cfg.mode == AMSQL_OFF)
		return;
	if (!s->st.open) {
		s->above_s = (cnr >= s->cfg.open_db) ? s->above_s + dt : 0.0;
		if (s->above_s >= AMSQL_ATTACK_S) {
			s->st.open = 1;
			s->st.opens++;
			s->below_s = 0.0;
			bump(s);
		}
	} else {
		/* the carrier gone at once (a transmitter unkeyed: the envelope demodulator, which
		 * divides by it, blows the noise up to full scale before a slow closing): the newest
		 * block 20 dB below the carrier while open closes now; the slow closing is for fades */
		double newest = s->blk_car / s->blk_len;
		int dropped = (s->car_ref > 0.0 && newest < s->car_ref * AMSQL_DROP);

		s->car_ref = (s->car_ref > 0.0) ? s->car_ref + (newest - s->car_ref) * (dt / AMSQL_NOISE_TC_S) : newest;
		s->below_s = (cnr < s->cfg.close_db) ? s->below_s + dt : 0.0;
		if (no_input || dropped || s->below_s >= AMSQL_CLOSE_S) {
			s->car_ref = 0.0;
			s->st.open = 0;
			s->above_s = 0.0;
			bump(s);
		}
	}
}

void amsql_process(amsql_t *s, const float *iq, int n)
{
	sample_t *ci, *cq, *bq, *pw[AMSQL_BANDS];
	int i, k, nbuf = (3 + AMSQL_BANDS) * n;

	if (s->cfg.mode == AMSQL_OFF)
		return;
	if (nbuf > s->buf_size) {
		sample_t *b = realloc(s->buf, sizeof(*b) * nbuf);

		if (!b)
			return;
		s->buf = b;
		s->buf_size = nbuf;
	}
	/* buffers: the carrier's I and Q, a band's Q, each band's power per sample */
	ci = s->buf;
	cq = s->buf + n;
	bq = s->buf + 2 * n;
	for (k = 0; k < AMSQL_BANDS; k++)
		pw[k] = s->buf + (3 + k) * n;
	for (i = 0; i < n; i++) {
		ci[i] = iq[2 * i];
		cq[i] = iq[2 * i + 1];
	}
	iir_process(&s->car_i, ci, n);
	iir_process(&s->car_q, cq, n);
	/* the noise bands: each mixed to 0 Hz, low-passed, its power per sample */
	for (k = 0; k < s->st.bands; k++) {
		double ph = s->nb_ph[k], step = -2.0 * M_PI * s->nb_f[k] / s->fs;

		for (i = 0; i < n; i++) {
			double c = cos(ph), sn = sin(ph);

			pw[k][i] = iq[2 * i] * c - iq[2 * i + 1] * sn;
			bq[i] = iq[2 * i] * sn + iq[2 * i + 1] * c;
			ph += step;
		}
		s->nb_ph[k] = fmod(ph, 2.0 * M_PI);
		iir_process(&s->nb_i[k], pw[k], n);
		iir_process(&s->nb_q[k], bq, n);
		for (i = 0; i < n; i++)
			pw[k][i] = pw[k][i] * pw[k][i] + bq[i] * bq[i];
	}
	/* the carrier, the bands and the blocks */
	for (i = 0; i < n; i++) {
		s->blk_car += ci[i] * ci[i] + cq[i] * cq[i];
		s->blk_iq += (double)iq[2 * i] * iq[2 * i] + (double)iq[2 * i + 1] * iq[2 * i + 1];
		for (k = 0; k < s->st.bands; k++)
			s->blk_nb[k] += pw[k][i];
		if (++s->blk_n == s->blk_len) {
			block(s);
			s->blk_n = 0;
			s->blk_car = s->blk_iq = 0.0;
			for (k = 0; k < s->st.bands; k++)
				s->blk_nb[k] = 0.0;
		}
	}
}
