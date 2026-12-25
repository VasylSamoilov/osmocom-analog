/* libsca: the round trip TX -> multiplex -> RX on synthetic signals: level, response, distortion,
 * injection, crosstalk both ways (quality targets, no rule today: 60 dB into the main channel as
 * 47 CFR 73.319 asked before 1983; McMartin: ~55 dB from it), the occupied band, two subcarriers,
 * the scaler, no squelch, the rules (73.319, ITU-R BS.450-4).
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
#include "../libsca/sca.h"

#define FA	48000.0
#define BLK	4800		/* multiplex samples per call */
#define SCA_LIM_TARGET_TEST 0.981	/* the scaler's target (0.98) */

static int fails, checks;

static void check(int ok, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#include <stdarg.h>
static void check(int ok, const char *fmt, ...)
{
	va_list ap;

	checks++;
	if (!ok)
		fails++;
	printf("%s  ", ok ? "ok  " : "FAIL");
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	printf("\n");
}

static unsigned long rng = 4711;

static double gauss(void)
{
	double u1, u2;

	rng = rng * 6364136223846793005UL + 1442695040888963407UL;
	u1 = ((rng >> 11) + 0.5) / 9007199254740992.0;
	rng = rng * 6364136223846793005UL + 1442695040888963407UL;
	u2 = ((rng >> 11) + 0.5) / 9007199254740992.0;
	return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

/* in-place radix 2 FFT (n a power of 2) */
static void fft(double *re, double *im, int n)
{
	int i, j, k, m;

	for (i = 1, j = 0; i < n; i++) {
		int bit = n >> 1;

		for (; j & bit; bit >>= 1)
			j ^= bit;
		j ^= bit;
		if (i < j) {
			double t = re[i];

			re[i] = re[j];
			re[j] = t;
			t = im[i];
			im[i] = im[j];
			im[j] = t;
		}
	}
	for (m = 2; m <= n; m <<= 1) {
		double a = -2.0 * M_PI / m;

		for (i = 0; i < n; i += m) {
			for (k = 0; k < m / 2; k++) {
				double wr = cos(a * k), wi = sin(a * k);
				double xr = re[i + k + m / 2] * wr - im[i + k + m / 2] * wi;
				double xi = re[i + k + m / 2] * wi + im[i + k + m / 2] * wr;

				re[i + k + m / 2] = re[i + k] - xr;
				im[i + k + m / 2] = im[i + k] - xi;
				re[i + k] += xr;
				im[i + k] += xi;
			}
		}
	}
}

/* power (re a full scale sine, dB) of x in lo .. hi Hz, Blackman-Harris window */
static double *spec_re, *spec_im;
static int spec_n;
static double spec_fs;

static void spectrum(const sample_t *x, int n, double fs)
{
	int i;

	for (spec_n = 1; spec_n * 2 <= n; spec_n <<= 1)
		;
	free(spec_re);
	free(spec_im);
	spec_re = calloc(spec_n, sizeof(double));
	spec_im = calloc(spec_n, sizeof(double));
	for (i = 0; i < spec_n; i++) {
		double w = 2.0 * M_PI * i / (spec_n - 1);
		double win = 0.35875 - 0.48829 * cos(w) + 0.14128 * cos(2 * w) - 0.01168 * cos(3 * w);

		spec_re[i] = x[n - spec_n + i] * win;
	}
	fft(spec_re, spec_im, spec_n);
	spec_fs = fs;
}

static double band_db(double lo, double hi)
{
	/* Parseval: a sine of amplitude 1 puts n^2 S2 / 4 into the positive frequencies, S2 the
	 * window's mean square (Blackman-Harris 4 term: 0.25796) */
	double p = 0.0, ref = (double)spec_n * spec_n * 0.25796 / 4.0;
	int k;

	for (k = (int)(lo * spec_n / spec_fs); k <= (int)(hi * spec_n / spec_fs) && k < spec_n / 2; k++)
		if (k > 0)
			p += spec_re[k] * spec_re[k] + spec_im[k] * spec_im[k];
	return 10.0 * log10((p + 1e-300) / ref);
}

/* the amplitude of a tone at hz in x (least squares) and the rest (rms) */
static void tone_fit(const sample_t *x, int n, double fs, double hz, double *amp, double *rest)
{
	double s = 0, c = 0, ss = 0, cc = 0, sc = 0, a, b, r = 0;
	int i;

	for (i = 0; i < n; i++) {
		double si = sin(2.0 * M_PI * hz * i / fs), co = cos(2.0 * M_PI * hz * i / fs);

		s += x[i] * si;
		c += x[i] * co;
		ss += si * si;
		cc += co * co;
		sc += si * co;
	}
	b = (s * cc - c * sc) / (ss * cc - sc * sc);
	a = (c * ss - s * sc) / (ss * cc - sc * sc);
	for (i = 0; i < n; i++) {
		double e = x[i] - b * sin(2.0 * M_PI * hz * i / fs) - a * cos(2.0 * M_PI * hz * i / fs);

		r += e * e;
	}
	*amp = sqrt(a * a + b * b);
	*rest = sqrt(r / n);
}

/* a multiplex of seconds: SCA tx[] with tones (tone_hz[i], amp[i] dBFS; 0 Hz: silence) plus extra()
 * per sample; mpx out (caller frees) */
typedef double (*extra_fn)(double t);

static sample_t *make_mpx(double fs, double seconds, sca_tx_t *tx, int ntx, const double *hz, const double *amp, extra_fn extra, int *len)
{
	int n = (int)(seconds * fs), j = 0, i, k, need;
	sample_t *mpx = calloc(n, sizeof(*mpx)), *au = malloc(BLK * 4 * sizeof(*au));
	double ph[SCA_MAX] = { 0 };

	while (j < n) {
		int m = (n - j < BLK) ? n - j : BLK;

		for (i = 0; i < m; i++)
			mpx[j + i] = extra ? extra((double)(j + i) / fs) : 0.0;
		for (k = 0; k < ntx; k++) {
			need = sca_tx_need(&tx[k], m);
			for (i = 0; i < need; i++) {
				au[i] = (hz[k] > 0.0) ? pow(10.0, amp[k] / 20.0) * sin(ph[k]) : 0.0;
				ph[k] += 2.0 * M_PI * hz[k] / FA;
			}
			sca_tx_process(&tx[k], au, need, mpx + j, m);
		}
		j += m;
	}
	free(au);
	*len = n;
	return mpx;
}

/* the receiver over the multiplex: audio out (caller frees) */
static sample_t *receive(sca_rx_t *rx, const sample_t *mpx, int n, int *na)
{
	sample_t *out = malloc((sca_rx_max_out(rx, n) + 16) * sizeof(*out));
	int j = 0, m = 0;

	while (j < n) {
		int b = (n - j < BLK) ? n - j : BLK;

		m += sca_rx_process(rx, mpx + j, b, out + m);
		j += b;
	}
	*na = m;
	return out;
}

/* one tone through: amplitude (dB re the input) and SINAD of the received tone (skip the first 0.3 s) */
static void round_trip(double fs, sca_cfg_t *c, double hz, double db, double *gain_db, double *sinad_db, sca_rx_status_t *rst)
{
	sca_tx_t tx;
	sca_rx_t rx;
	sample_t *mpx, *au;
	int n, na, skip = (int)(0.3 * FA);
	double amp, rest;

	if (sca_tx_init(&tx, FA, fs, c) < 0 || sca_rx_init(&rx, fs, FA, c) < 0) {
		*gain_db = *sinad_db = -999.0;
		return;
	}
	/* 2.3 s: the measurements (over a second) on the second second, past the start */
	mpx = make_mpx(fs, 2.3, &tx, 1, &hz, &db, NULL, &n);
	au = receive(&rx, mpx, n, &na);
	tone_fit(au + skip, na - skip, FA, hz, &amp, &rest);
	*gain_db = 20.0 * log10(amp / (pow(10.0, db / 20.0) * SCA_RX_LEVEL));
	*sinad_db = 20.0 * log10(amp / sqrt(2.0) / rest);
	if (rst)
		sca_rx_get_status(&rx, rst);
	free(mpx);
	free(au);
	sca_tx_exit(&tx);
	sca_rx_exit(&rx);
}

/* a busy main programme: mono tones, the pilot, L-R tones on 38 kHz (stereo at 90 %) */
static double main_busy(double t)
{
	double l = 0.15 * sin(2 * M_PI * 400 * t) + 0.12 * sin(2 * M_PI * 3100 * t) + 0.08 * sin(2 * M_PI * 9700 * t) + 0.05 * sin(2 * M_PI * 14900 * t);
	double d = 0.12 * sin(2 * M_PI * 1100 * t) + 0.1 * sin(2 * M_PI * 7300 * t) + 0.08 * sin(2 * M_PI * 14800 * t);

	return l + 0.10 * sin(2 * M_PI * 19000 * t) + d * sin(2 * M_PI * 38000 * t);
}

/* RDS-like: 57 kHz DSB of 1187.5 bit/s biphase, band-limited to +-2.4 kHz as the standard's
 * shaping (made at 48 kHz, band-limited while brought up to the signal rate), rds_amp (osmoradio
 * sends 6.7 %: +-5 kHz) */
static double rds_amp = 5000.0 / 75000.0;
static resamp_t rds_up;
static double rds_buf_i[SCA_CARRY];
static int rds_avail, rds_pos;
static long rds_n48;
static int rds_bit = 1;

static void rds_like_init(double fs)
{
	resamp_exit(&rds_up);
	resamp_init_band(&rds_up, (int)FA, (int)fs, 2400.0, 3000.0, 80.0);
	rds_avail = rds_pos = 0;
	rds_n48 = 0;
}

static double rds_like(double t)
{
	while (rds_pos >= rds_avail) {
		/* biphase: +b for the first half of a bit, -b for the second */
		double sym = rds_n48 * 1187.5 / FA, frac = sym - floor(sym);
		sample_t oi[SCA_CARRY], oq[SCA_CARRY];
		int k, m;

		if ((long)floor(sym) != (long)floor((rds_n48 - 1) * 1187.5 / FA))
			rds_bit = (gauss() > 0.0) ? 1 : -1;
		m = resamp_process(&rds_up, (frac < 0.5) ? rds_bit : -rds_bit, 0.0, oi, oq);
		for (k = 0; k < m; k++)
			rds_buf_i[k] = oi[k];
		rds_avail = m;
		rds_pos = 0;
		rds_n48++;
	}
	return rds_amp * rds_buf_i[rds_pos++] * sin(2 * M_PI * 57000 * t);
}

static double noise_sigma;
static double white(double t)
{
	(void)t;
	return noise_sigma * gauss();
}

int main(void)
{
	sca_cfg_t c, c92, cs[3];
	sca_tx_t tx[2];
	sca_rx_t rx;
	sca_rx_status_t rst;
	sca_tx_status_t tst;
	sample_t *mpx, *au;
	double g, s, g1, amp, rest, hzs[2], dbs[2];
	const double rates[] = { 480000.0, 500000.0 };
	const double resp[] = { 100, 300, 1000, 2000, 3000, 4000, 4500 };
	const double emphs[] = { 0.0, 75.0, 150.0 };
	char err[256];
	const char *bad;
	int n, na, i, e, r;

	/* settings */
	sca_cfg_defaults(&c, 67000.0);
	check(sca_cfg_check(&c, &bad) == 0 && c.deviation == 6000.0 && c.injection == 10.0 && c.audio_bw == 5000.0 && c.emph_us == 0.0,
	      "defaults 67k: +-6 kHz, 10 %%, 5 kHz, flat");
	sca_cfg_defaults(&c92, 92000.0);
	check(c92.deviation == 5000.0, "defaults 92k: +-5 kHz");
	check(settings_parse_list(sca_settings, &c, "dev=4000,inj=8,emph=75,tx-dev=hw:1,tx-ch=left,rx-ch=right", NULL) == 0
	      && c.deviation == 4000.0 && c.injection == 8.0 && c.emph_us == 75.0 && !strcmp(c.tx_dev, "hw:1") && c.tx_ch == SCA_CH_LEFT && c.rx_ch == SCA_CH_RIGHT,
	      "parse dev, inj, emph, tx-dev, tx-ch, rx-ch");
	check(setting_find(sca_settings, "tx_ch") && !setting_find(sca_settings, "tx-ch") && setting_find_key(sca_settings, "tx-ch") == setting_find(sca_settings, "tx_ch")
	      && settings_parse_list(sca_settings, &c, "tx_ch=left", NULL) == -EINVAL, "the setting is tx_ch, its word in a list of the command line stays tx-ch");
	check(settings_parse_list(sca_settings, &c, "freq=120000", NULL) == -ERANGE, "freq 120 kHz refused");
	check(settings_parse_list(sca_settings, &c, "tone=1000", NULL) < 0 && settings_parse_list(sca_settings, &c, "tone-db=-6", NULL) < 0,
	      "no built-in test tone (tone, tone-db unknown)");
	sca_cfg_defaults(&c, 67000.0);
	check(settings_parse_list(sca_settings, &c, "tx-dev=hw:Loopback,1,0,tx-ch=right,rx-dev=plughw:2,0,inj=7,", NULL) == 0
	      && !strcmp(c.tx_dev, "hw:Loopback,1,0") && c.tx_ch == SCA_CH_RIGHT && !strcmp(c.rx_dev, "plughw:2,0") && c.injection == 7.0,
	      "a card name with commas: tx-dev '%s', rx-dev '%s'", c.tx_dev, c.rx_dev);
	check(settings_parse_list(sca_settings, &c, "4000,dev=5000", NULL) == -EINVAL && settings_parse_list(sca_settings, &c, "dev=5000,,inj=8", NULL) == 0
	      && c.deviation == 5000.0 && c.injection == 8.0, "a leading piece without '=' refused, an empty one skipped");
	sca_cfg_defaults(&c, 67000.0);
	{
		double hz;

		check(sca_parse_freq("67k", &hz) == 0 && hz == 67000.0 && sca_parse_freq("92k", &hz) == 0 && hz == 92000.0
		      && sca_parse_freq("76.5k", &hz) == 0 && hz == 76500.0 && sca_parse_freq("5k", &hz) < 0, "frequency names");
	}

	/* rules */
	sca_cfg_defaults(&cs[0], 67000.0);
	sca_cfg_defaults(&cs[1], 92000.0);
	check(sca_budget_check(SCA_STD_FCC, 1, 3.0, 54600, 59400, 0.0, cs, 1, err, sizeof(err)) == 0, "FCC stereo: 67k 10 %% + RDS 3 %%: allowed");
	r = sca_budget_check(SCA_STD_FCC, 1, 3.0, 54600, 59400, 0.0, cs, 2, err, sizeof(err));
	check(r == -ERANGE, "FCC stereo: 67k + 92k + RDS = 23 %% refused (%s)", err);
	check(sca_budget_check(SCA_STD_FCC, 0, 3.0, 54600, 59400, 0.0, cs, 2, err, sizeof(err)) == 0, "FCC mono: 23 %% allowed (30 %%)");
	cs[1].injection = 11.0;
	check(sca_budget_check(SCA_STD_FCC, 0, 0.0, 0, 0, 0.0, cs, 2, err, sizeof(err)) == -ERANGE, "FCC: 92k 11 %% above 75 kHz refused (%s)", err);
	cs[1].injection = 10.0;
	cs[1].deviation = 7000.0;
	check(sca_budget_check(SCA_STD_FCC, 0, 0.0, 0, 0, 0.0, cs + 1, 1, err, sizeof(err)) == 0, "FCC: 92k +-7 kHz up to 99 kHz allowed");
	cs[1].deviation = 8000.0;
	check(sca_budget_check(SCA_STD_FCC, 0, 0.0, 0, 0, 0.0, cs + 1, 1, err, sizeof(err)) == -ERANGE, "FCC: 92k +-8 kHz past 99 kHz refused (%s)", err);
	cs[1].deviation = 5000.0;
	check(sca_budget_check(SCA_STD_ITU, 1, 0.0, 0, 0, 0.0, cs + 1, 1, err, sizeof(err)) == -ERANGE, "ITU: 92k refused (%s)", err);
	check(sca_budget_check(SCA_STD_ITU, 1, 3.0, 54600, 59400, 0.0, cs, 1, err, sizeof(err)) == -ERANGE, "ITU: 67k 10 %% + RDS 3 %% refused (%s)", err);
	cs[0].injection = 7.0;
	check(sca_budget_check(SCA_STD_ITU, 1, 3.0, 54600, 59400, 0.0, cs, 1, err, sizeof(err)) == 0, "ITU: 67k 7 %% + RDS 3 %% allowed");
	cs[0].injection = 10.0;
	check(sca_budget_check(SCA_STD_FCC, 1, 4.0, 66000, 77000, 0.0, cs, 1, err, sizeof(err)) == -ERANGE, "RDS2-like subcarriers at 66 .. 77 kHz overlap 67k (%s)", err);
	cs[2] = cs[0];
	cs[2].freq = 72000.0;
	check(sca_budget_check(SCA_STD_FCC, 0, 0.0, 0, 0, 0.0, cs, 3, err, sizeof(err)) == -ERANGE, "67k and 72k overlap (%s)", err);

	for (r = 0; r < 2; r++) {
		double fs = rates[r];

		printf("-- signal rate %.0f\n", fs);
		/* level and SINAD at 1 kHz, -6 dBFS */
		sca_cfg_defaults(&c, 67000.0);
		round_trip(fs, &c, 1000.0, -6.0, &g, &s, &rst);
		check(fabs(g) < 0.1, "67k 1 kHz -6 dBFS: back at the rated level -6 dB (%+.3f dB)", g);
		check(s > 50.0, "  SINAD %.1f dB (> 50)", s);
		check(fabs(rst.chan_level - 10.0) < 0.3, "  level in the channel %.2f %% (injection 10, no noise)", rst.chan_level);
		check(fabs(rst.disc_mean_hz) < 2.0, "  discriminator mean %.2f Hz", rst.disc_mean_hz);
		check(fabs(rst.disc_rms_hz - 6000.0 * 0.5 / sqrt(2.0)) < 30.0, "  discriminator rms %.0f Hz (%.0f)", rst.disc_rms_hz, 6000.0 * 0.5 / sqrt(2.0));
		/* full deviation: the scaler holds 0.98 */
		round_trip(fs, &c, 1000.0, -0.5, &g, &s, NULL);
		check(s > 45.0, "67k 1 kHz -0.5 dBFS SINAD %.1f dB (> 45)", s);
		round_trip(fs, &c, 4500.0, -1.0, &g, &s, NULL);
		check(s > 30.0, "67k 4.5 kHz -1 dBFS SINAD %.1f dB (> 30, the shaping filter on the 2nd sidebands)", s);
		/* response, flat and with emphasis */
		for (e = 0; e < 3; e++) {
			double worst = 0.0;

			c.emph_us = emphs[e];
			round_trip(fs, &c, 1000.0, -20.0, &g1, &s, NULL);
			for (i = 0; i < 7; i++) {
				round_trip(fs, &c, resp[i], -20.0, &g, &s, NULL);
				if (fabs(g - g1) > fabs(worst))
					worst = g - g1;
			}
			check(fabs(worst) < 0.5 && fabs(g1) < 0.2, "response 100 .. 4500 Hz, emph %.0f us: within %.2f dB of 1 kHz (1 kHz %+.2f dB)", emphs[e], worst, g1);
		}
		c.emph_us = 0.0;
		/* 92k */
		round_trip(fs, &c92, 1000.0, -6.0, &g, &s, &rst);
		check(fabs(g) < 0.1 && s > 50.0, "92k 1 kHz: %+.3f dB, SINAD %.1f dB", g, s);

		/* the occupied band and crosstalk into the main channel: 67k at full deviation, 1 kHz */
		sca_tx_init(&tx[0], FA, fs, &c);
		hzs[0] = 1000.0;
		dbs[0] = 0.0;
		mpx = make_mpx(fs, 1.2, tx, 1, hzs, dbs, NULL, &n);
		spectrum(mpx, n, fs);
		g = band_db(50.0, 15000.0);
		check(g < -60.0, "67k into the main channel 50 Hz .. 15 kHz: %.1f dB re 100 %% (< -60)", g);
		g = band_db(23000.0, 53000.0);
		check(g < -60.0, "67k into the stereo channel 23 .. 53 kHz: %.1f dB re 100 %% (< -60)", g);
		g = band_db(53000.0, 56000.0);
		s = band_db(78000.0, fs / 2.0);
		check(g < -80.0 && s < -80.0, "67k outside 56 .. 78 kHz: %.1f / %.1f dB re 100 %% (< -80)", g, s);
		/* its own FM sidebands at full deviation, 1 kHz; RDS (2 .. 4 %) sits at -34 .. -28 dB:
		 * 11 dB under it at 2 %, 17 dB at 4 % (practice runs 67k beside RDS; the RDS decoder
		 * itself is checked in osmoradio) */
		g = band_db(54600.0, 59400.0);
		check(g < -45.0, "67k on RDS 54.6 .. 59.4 kHz: %.1f dB re 100 %% (< -45)", g);
		g = band_db(61000.0, 73000.0);
		check(fabs(g - 20.0 * log10(0.10)) < 0.5, "67k power %.2f dB (injection 10 %%: -20)", g);
		free(mpx);
		sca_tx_get_status(&tx[0], &tst);
		sca_tx_exit(&tx[0]);

		/* the scaler: +6 dBFS in, never past the rated deviation */
		sca_tx_init(&tx[0], FA, fs, &c);
		sca_rx_init(&rx, fs, FA, &c);
		hzs[0] = 1000.0;
		dbs[0] = 6.0;
		mpx = make_mpx(fs, 2.5, tx, 1, hzs, dbs, NULL, &n);
		au = receive(&rx, mpx, n, &na);
		sca_tx_get_status(&tx[0], &tst);
		sca_rx_get_status(&rx, &rst);
		check(tst.peak <= SCA_LIM_TARGET_TEST && rst.disc_peak_hz < 6000.0 * 1.01, "scaler +6 dBFS: sent peak %.3f, received %.0f Hz (<= 6000)", tst.peak, rst.disc_peak_hz);
		{
			int clipped = 0;

			for (i = (int)(0.3 * FA); i < na; i++)
				if (fabs(au[i]) >= SCA_RX_LEVEL)
					clipped++;
			tone_fit(au + (int)(1.5 * FA), na - (int)(1.5 * FA), FA, 1000.0, &amp, &rest);
			check(clipped == 0 && 20.0 * log10(amp / sqrt(2.0) / rest) > 45.0, "  received: %d at or over -6 dBFS, SINAD %.1f dB (a gain, not a clipper)", clipped, 20.0 * log10(amp / sqrt(2.0) / rest));
		}
		free(mpx);
		free(au);
		sca_tx_exit(&tx[0]);
		sca_rx_exit(&rx);

		/* crosstalk from a busy stereo programme (and RDS) into the silent subcarrier */
		sca_tx_init(&tx[0], FA, fs, &c);
		sca_rx_init(&rx, fs, FA, &c);
		hzs[0] = 0.0;
		dbs[0] = 0.0;
		mpx = make_mpx(fs, 1.3, tx, 1, hzs, dbs, main_busy, &n);
		au = receive(&rx, mpx, n, &na);
		{
			double p = 0.0;

			for (i = (int)(0.3 * FA); i < na; i++)
				p += au[i] * au[i];
			p = 10.0 * log10(p / (na - (int)(0.3 * FA)) / (SCA_RX_LEVEL * SCA_RX_LEVEL / 2.0));
			check(p < -55.0, "busy stereo programme into 67k: %.1f dB re the rated level (< -55)", p);
		}
		free(mpx);
		free(au);
		sca_tx_exit(&tx[0]);
		sca_rx_exit(&rx);
		/* RDS beside a live 67k (1 kHz at full deviation, the worst case): at +-6 kHz RDS's
		 * upper half is in its channel (osmoradio's multiplex: 17 dB), at +-4 kHz (the default
		 * beside RDS, sca_beside_rds) it is not (47 dB) */
		{
			sca_cfg_t c4 = c;
			double s6, s4;
			int changed = sca_beside_rds(&c4);

			check(sca_rds_too_close(&c) && changed && c4.deviation == SCA_DEV_RDS && !sca_rds_too_close(&c4)
			      && !sca_rds_too_close(&c92), "beside RDS: 67k +-6 kHz too close, set to +-%.0f Hz; 92k left", c4.deviation);
			for (int pass = 0; pass < 2; pass++) {
				const sca_cfg_t *cc = pass ? &c4 : &c;

				sca_tx_init(&tx[0], FA, fs, cc);
				sca_rx_init(&rx, fs, FA, cc);
				rds_like_init(fs);
				hzs[0] = 1000.0;
				dbs[0] = 0.0;
				mpx = make_mpx(fs, 2.3, tx, 1, hzs, dbs, rds_like, &n);
				au = receive(&rx, mpx, n, &na);
				tone_fit(au + (int)(1.0 * FA), na - (int)(1.0 * FA), FA, 1000.0, &amp, &rest);
				if (pass)
					s4 = 20.0 * log10(amp / sqrt(2.0) / rest);
				else
					s6 = 20.0 * log10(amp / sqrt(2.0) / rest);
				if (!pass)
					spectrum(mpx, n, fs);
				free(mpx);
				free(au);
				sca_tx_exit(&tx[0]);
				sca_rx_exit(&rx);
			}
			check(s4 > 40.0 && s4 > s6 + 10.0, "RDS 6.7 %% beside 67k at full deviation: +-6 kHz SINAD %.1f dB, +-4 kHz %.1f dB (> 40, 10 dB better)", s6, s4);
		}
		hzs[0] = 0.0;

		/* both subcarriers: each receiver hears only its own */
		sca_tx_init(&tx[0], FA, fs, &c);
		sca_tx_init(&tx[1], FA, fs, &c92);
		hzs[0] = 1000.0;
		hzs[1] = 1500.0;
		dbs[0] = dbs[1] = 0.0;
		mpx = make_mpx(fs, 1.3, tx, 2, hzs, dbs, NULL, &n);
		for (i = 0; i < 2; i++) {
			double own, other, d;

			sca_rx_init(&rx, fs, FA, i ? &c92 : &c);
			au = receive(&rx, mpx, n, &na);
			tone_fit(au + (int)(0.3 * FA), na - (int)(0.3 * FA), FA, hzs[i], &own, &rest);
			tone_fit(au + (int)(0.3 * FA), na - (int)(0.3 * FA), FA, hzs[1 - i], &other, &amp);
			d = 20.0 * log10(other / own + 1e-12);
			/* full deviation: the sidebands at the filter edges, under 1 % */
			check(d < -60.0 && 20.0 * log10(own / sqrt(2.0) / rest) > 40.0, "67k + 92k at full deviation: %s hears the other at %.1f dB (< -60), SINAD %.1f dB (> 40)", i ? "92k" : "67k", d, 20.0 * log10(own / sqrt(2.0) / rest));
			free(au);
			sca_rx_exit(&rx);
		}
		free(mpx);
		sca_tx_exit(&tx[0]);
		sca_tx_exit(&tx[1]);
	}

	/* no squelch (none in 73.319 or BS.450): with no subcarrier the receiver plays what its
	 * channel gives (noise), never muted */
	sca_cfg_defaults(&c, 67000.0);
	noise_sigma = 0.01;
	sca_rx_init(&rx, 480000.0, FA, &c);
	hzs[0] = 0.0;
	mpx = make_mpx(480000.0, 3.0, tx, 0, hzs, dbs, white, &n);
	au = receive(&rx, mpx, n, &na);
	{
		int silent = 0;

		for (i = (int)(0.3 * FA); i < na; i++)
			if (au[i] == 0.0)
				silent++;
		check(na > (int)(2.5 * FA) && silent == 0, "noise alone (no subcarrier): played, %d of %d samples muted", silent, na - (int)(0.3 * FA));
	}
	free(mpx);
	free(au);
	sca_rx_exit(&rx);

	printf("%d checks, %d failed\n", checks, fails);
	return fails ? 1 : 0;
}
