/* libamsql: the carrier-to-noise estimate against a known one, noise alone, attack, closing,
 * no input, settings - on synthetic AM I/Q (a carrier, 1 kHz at 60 %, white noise) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "../libamsql/amsql.h"

#define FS	48000.0
#define BW	3000.0
#define STEP	240

static int fails, checks;

static void check(int ok, const char *what)
{
	checks++;
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static unsigned long rng = 777;

static double gauss(void)
{
	double u1, u2;

	rng = rng * 6364136223846793005UL + 1442695040888963407UL;
	u1 = ((rng >> 11) + 0.5) / 9007199254740992.0;
	rng = rng * 6364136223846793005UL + 1442695040888963407UL;
	u2 = ((rng >> 11) + 0.5) / 9007199254740992.0;
	return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

static double t_now;

/* a carrier of amplitude a (0: none), 60 % AM at 1 kHz, complex white noise at cnr_db in the
 * channel (2 x BW) for a carrier of amplitude 1 (or of sigma_abs if no carrier); the first time
 * the squelch is want */
static double run(amsql_t *s, double seconds, double a, double noise_sigma, int want)
{
	float iq[2 * STEP];
	double changed = -1.0;
	int n = (int)(seconds * FS / STEP), i, k;
	amsql_status_t st;

	for (k = 0; k < n; k++) {
		for (i = 0; i < STEP; i++) {
			double t = t_now + (double)i / FS, env = a * (1.0 + 0.6 * sin(2.0 * M_PI * 1000.0 * t));

			iq[2 * i] = (float)(env + noise_sigma * gauss() / M_SQRT2);
			iq[2 * i + 1] = (float)(noise_sigma * gauss() / M_SQRT2);
		}
		amsql_process(s, iq, STEP);
		t_now += (double)STEP / FS;
		amsql_get_status(s, &st);
		if (changed < 0.0 && want >= 0 && st.open == want)
			changed = t_now;
	}
	return changed;
}

/* the noise sigma (complex, total over FS) for a CNR in the channel for a carrier of 1 */
static double sigma_for(double cnr_db)
{
	double n0 = 1.0 / (pow(10.0, cnr_db / 10.0) * 2.0 * BW);

	return sqrt(n0 * FS);
}

int main(void)
{
	amsql_t s;
	amsql_cfg_t c;
	amsql_status_t st;
	double t0, t, cnr;
	char line[160];

	check(amsql_init(&s, FS, BW) == 0 && s.st.bands == 4, "init 48 kHz, B 3 kHz: 4 noise bands");
	amsql_get_cfg(&s, &c);
	check(c.mode == AMSQL_OFF && c.open_db == 10.0 && c.close_db == 7.0, "defaults: off, open 10 dB, close 7 dB");
	c.mode = AMSQL_CARRIER;
	amsql_apply(&s, &c);
	/* the estimate against the known CNR */
	for (cnr = 30.0; cnr >= 0.0; cnr -= 10.0) {
		double sum = 0.0;
		int k;

		run(&s, 0.2, 1.0, sigma_for(cnr), -1);
		for (k = 0; k < 20; k++) {
			run(&s, 0.05, 1.0, sigma_for(cnr), -1);
			amsql_get_status(&s, &st);
			sum += st.cnr_db;
		}
		snprintf(line, sizeof(line), "CNR %.0f dB in the channel: estimate %.1f dB", cnr, sum / 20.0);
		check(fabs(sum / 20.0 - cnr) <= 1.0, line);
	}
	/* noise alone: closed */
	amsql_reset(&s);
	amsql_reset_counters(&s);
	run(&s, 10.0, 0.0, sigma_for(20.0), -1);
	amsql_get_status(&s, &st);
	snprintf(line, sizeof(line), "noise alone 10 s: closed, %lu openings (CNR %.1f dB)", st.opens, st.cnr_db);
	check(!st.open && st.opens == 0, line);
	/* attack and closing (CNR 20) */
	t0 = t_now;
	t = run(&s, 1.0, 1.0, sigma_for(20.0), 1);
	snprintf(line, sizeof(line), "attack %.0f ms", (t - t0) * 1000.0);
	check(t > 0.0 && t - t0 <= 0.150, line);
	t0 = t_now;
	t = run(&s, 1.0, 0.0, sigma_for(20.0), 0);
	/* at the drop: the carrier's 100 Hz low-pass falls 20 dB in about 10 ms, a 5 ms block */
	snprintf(line, sizeof(line), "closing (the carrier gone at once) %.0f ms (at the drop: <= 20)", (t - t0) * 1000.0);
	check(t > 0.0 && t - t0 <= 0.020, line);
	/* a fade of 30 dB over 1 s: the slow closing (not at once) */
	{
		int k;
		double tc = -1.0;
		amsql_status_t st2;

		run(&s, 1.0, 1.0, sigma_for(20.0), -1);
		t0 = t_now;
		for (k = 0; k < 100 && tc < 0.0; k++) {
			run(&s, 0.01, pow(10.0, -1.5 * k / 100.0), sigma_for(20.0), -1);
			amsql_get_status(&s, &st2);
			if (!st2.open)
				tc = t_now - t0;
		}
		snprintf(line, sizeof(line), "a 30 dB/s fade: closed after %.0f ms (CNR down to 7 dB at 433 ms, + 60 ms)", tc * 1000.0);
		check(tc > 0.4 && tc < 0.6, line);
	}
	/* no input */
	run(&s, 0.5, 1.0, sigma_for(20.0), -1);
	t0 = t_now;
	t = run(&s, 0.5, 0.0, 0.0, 0);
	snprintf(line, sizeof(line), "I/Q of zeros while open: closed after %.0f ms", (t - t0) * 1000.0);
	check(t > 0.0 && t - t0 <= 0.010, line);
	/* settings */
	amsql_cfg_defaults(&c);
	check(settings_parse_list(amsql_settings, &c, "mode=carrier,open=15,close=12", NULL) == 0 && c.open_db == 15, "parse");
	c.close_db = 20;
	check(amsql_apply(&s, &c) == -EINVAL, "close above open: refused");
	amsql_exit(&s);
	printf("%d of %d checks failed\n", fails, checks);
	return fails ? 1 : 0;
}
