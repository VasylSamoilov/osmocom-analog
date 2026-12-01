/* libfmsql: off, noise alone, attack (<= 150 ms) and closing (<= 250 ms), no input, hysteresis,
 * blocking at the rated deviation (TIA-603-E 3.1.13 - 3.1.16), on synthetic discriminator input */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "../libfmsql/fmsql.h"

#define FS	48000.0
#define BW	3000.0
#define FLAT	4950.0
#define STEP	240	/* 5 ms per call */
#define NO_CARRIER 5.0	/* the discriminator without a carrier: phase steps over +-24 kHz, ~5 x 2.5 kHz */

static int fails, checks;

static void check(int ok, const char *what)
{
	checks++;
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static unsigned long rng = 12345;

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

/* seconds of: a tone (amp at hz, deviation units) plus white noise sigma; iq_on: input present;
 * returns the time the squelch first changed to want (-1: never) */
static double run(fmsql_t *s, double seconds, double hz, double amp, double sigma, int iq_on, int want)
{
	sample_t d[STEP];
	float iq[2 * STEP];
	double changed = -1.0;
	int n = (int)(seconds * FS / STEP), i, k;
	fmsql_status_t st;

	for (k = 0; k < n; k++) {
		for (i = 0; i < STEP; i++) {
			double t = t_now + (double)i / FS;

			d[i] = amp * sin(2.0 * M_PI * hz * t) + sigma * gauss();
			iq[2 * i] = iq_on ? 0.5f : 0.0f;
			iq[2 * i + 1] = 0.0f;
		}
		fmsql_process(s, d, iq, STEP);
		t_now += (double)STEP / FS;
		fmsql_get_status(s, &st);
		if (changed < 0.0 && want >= 0 && st.open == want)
			changed = t_now;
	}
	return changed;
}

static double sinad_of(fmsql_t *s, double sigma)
{
	fmsql_status_t st;

	run(s, 0.1, 1000.0, 0.6, sigma, 1, -1);
	fmsql_get_status(s, &st);
	return st.sinad_db;
}

int main(void)
{
	fmsql_t s;
	fmsql_cfg_t c;
	fmsql_status_t st;
	double t0, t, lo, hi, mid, sig_mid;
	char line[160];
	int i;

	check(fmsql_init(&s, FS, BW, 3500.0, 0.0) == -EINVAL, "no room for a noise band (3.8 .. 3.5 kHz): -EINVAL");
	check(fmsql_init(&s, FS, BW, FLAT, 0.0) == 0, "init 2.5 / 3 kHz: band 3.8 .. 4.95 kHz");
	fmsql_get_status(&s, &st);
	fmsql_get_cfg(&s, &c);
	check(c.mode == FMSQL_OFF && c.open_db == 10.0 && c.close_db == 7.0, "defaults: off, open 10 dB, close 7 dB SINAD");

	/* off: never opens */
	run(&s, 1.0, 1000.0, 0.6, 0.0001, 1, -1);
	fmsql_get_status(&s, &st);
	check(!st.open, "off: closed");

	c.mode = FMSQL_NOISE;
	check(fmsql_apply(&s, &c) == 0, "apply mode noise");
	/* the SINAD estimate against the noise (white here: only its order matters) */
	{
		double a = sinad_of(&s, 0.001), b = sinad_of(&s, 0.01), d = sinad_of(&s, 0.1);

		snprintf(line, sizeof(line), "estimate falls with the noise: %.1f > %.1f > %.1f dB", a, b, d);
		check(a > b && b > d, line);
	}
	/* noise alone (a large discriminator noise): 10 s closed */
	fmsql_reset(&s);
	fmsql_reset_counters(&s);
	run(&s, 10.0, 0.0, 0.0, NO_CARRIER, 1, -1);
	fmsql_get_status(&s, &st);
	snprintf(line, sizeof(line), "noise alone 10 s: closed, %lu openings (SINAD %.1f dB)", st.opens, st.sinad_db);
	check(!st.open && st.opens == 0, line);
	/* attack: the signal comes */
	t0 = t_now;
	t = run(&s, 1.0, 1000.0, 0.6, 0.0005, 1, 1);
	snprintf(line, sizeof(line), "attack %.0f ms (<= 150, TIA-603-E 3.1.15)", (t - t0) * 1000.0);
	check(t > 0.0 && t - t0 <= 0.150, line);
	/* closing: the signal goes (noise only) */
	t0 = t_now;
	t = run(&s, 1.0, 0.0, 0.0, NO_CARRIER, 1, 0);
	snprintf(line, sizeof(line), "closing %.0f ms (<= 250, 3.1.16)", (t - t0) * 1000.0);
	check(t > 0.0 && t - t0 <= 0.250, line);
	/* no input: closed even though the discriminator is quiet */
	fmsql_reset(&s);
	run(&s, 1.0, 0.0, 0.0, 0.0, 0, -1);
	fmsql_get_status(&s, &st);
	check(!st.open, "I/Q of zeros, discriminator silent: closed");
	/* open, then the input stops: closed at once */
	run(&s, 0.5, 1000.0, 0.6, 0.0005, 1, -1);
	t0 = t_now;
	t = run(&s, 0.5, 0.0, 0.0, 0.0, 0, 0);
	snprintf(line, sizeof(line), "input stops while open: closed after %.0f ms", (t - t0) * 1000.0);
	check(t > 0.0 && t - t0 <= 0.010, line);

	/* hysteresis: a noise between close (7) and open (10 dB): stays as it was */
	lo = 0.0005;
	hi = NO_CARRIER;
	for (i = 0; i < 30; i++) {
		mid = sqrt(lo * hi);
		if (sinad_of(&s, mid) > 8.5)
			lo = mid;
		else
			hi = mid;
	}
	sig_mid = sqrt(lo * hi);
	fmsql_reset(&s);
	fmsql_reset_counters(&s);
	run(&s, 0.5, 1000.0, 0.6, 0.0005, 1, -1);	/* open */
	run(&s, 10.0, 1000.0, 0.6, sig_mid, 1, -1);	/* 8.5 dB: stays open */
	fmsql_get_status(&s, &st);
	snprintf(line, sizeof(line), "at %.1f dB after opening: open for 10 s, %lu opening", st.sinad_db, st.opens);
	check(st.open && st.opens == 1, line);
	run(&s, 0.5, 0.0, 0.0, NO_CARRIER, 1, -1);	/* closed */
	run(&s, 10.0, 1000.0, 0.6, sig_mid, 1, -1);	/* 8.5 dB: stays closed */
	fmsql_get_status(&s, &st);
	check(!st.open && st.opens == 1, "at 8.5 dB after closing: closed for 10 s");

	/* blocking (3.1.14): the rated deviation at 300 .. 3000 Hz, little noise: stays open */
	{
		int ok = 1;
		double hz;

		fmsql_reset(&s);
		run(&s, 0.5, 1000.0, 0.6, 0.0005, 1, -1);
		for (hz = 300.0; hz <= 3000.0; hz += 100.0) {
			run(&s, 0.2, hz, 1.0, 0.0005, 1, -1);
			fmsql_get_status(&s, &st);
			if (!st.open) {
				printf("     closed at %.0f Hz (SINAD %.1f)\n", hz, st.sinad_db);
				ok = 0;
			}
		}
		check(ok, "rated deviation 300 .. 3000 Hz: never closed (squelch blocking)");
	}

	/* settings */
	fmsql_cfg_defaults(&c);
	check(settings_parse_list(fmsql_settings, &c, "mode=noise,open=12,close=9", NULL) == 0 && c.open_db == 12 && c.close_db == 9,
	      "parse mode=noise,open=12,close=9");
	c.close_db = 13;
	check(fmsql_apply(&s, &c) == -EINVAL, "close above open: refused");
	fmsql_exit(&s);
	printf("%d of %d checks failed\n", fails, checks);
	return fails ? 1 : 0;
}
