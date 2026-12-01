/* test of the subaudible signalling decoder (libsubaudible) against ANSI/TIA-603-E's receiver
 * limits: CTCSS decoder bandwidth (Table 64), attack time (3.4.2), closing time (3.4.3), reverse
 * burst closing (3.4.9), false responses (3.4.7: one in 30 minutes); DCS: all codes and senses,
 * the bit rate tolerance (1.3.5.5), the turn-off code; and the control API (apply, status,
 * reset, reset_counters). Signals in Hz of deviation (rated 1 Hz), with speech-like tones above
 * 300 Hz and noise. */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../libsubaudible/subaudible.h"

#define RATE	8000.0
#define STEP	8	/* 1 ms per call: the times to 1 ms */
#define T0	0.5	/* the receiver runs on speech and noise this long before a signal starts */

static int failures;

static void check(int ok, const char *what)
{
	printf("  %-96s %s\n", what, ok ? "ok" : "FAILED");
	if (!ok)
		failures++;
}

static uint32_t rng = 12345;

static double noise(void)
{
	/* uniform, then a sum of 4: near Gaussian, unit variance */
	double s = 0.0;

	for (int i = 0; i < 4; i++) {
		rng = rng * 1664525u + 1013904223u;
		s += (rng >> 8) / 16777216.0 - 0.5;
	}
	return s * sqrt(3.0);
}

/* speech-like: tones 400 .. 2800 Hz changing every 100 ms, 1.5 kHz deviation */
static double speech(long i)
{
	static const double f[] = { 400, 700, 1100, 1600, 2200, 2800 };
	long seg = i / 800;
	double a = 0.0;

	for (int k = 0; k < 3; k++)
		a += 500.0 * sin(2.0 * M_PI * f[(seg + k * 2) % 6] * i / RATE);
	return a;
}

typedef struct run {
	double	t_open, t_close;	/* s, -1 never */
	int	opens;
} run_t;

/* the decoder fed: an encoder from t_on to t_off (then its tail if tail), speech and noise; the
 * first open and the first close after it */
static run_t feed(subaud_dec_t *d, subaud_enc_t *e, double secs, double t_on, double t_off, int tail, double noise_hz, double offset_hz)
{
	run_t r = { -1.0, -1.0, 0 };
	long n = (long)(secs * RATE), i;
	double buf[STEP];
	subaud_dec_status_t s;
	int was = 0, tail_done = 0;

	subaud_dec_get_status(d, &s);
	was = s.open;
	for (i = 0; i < n; i += STEP) {
		double t = i / RATE;
		int k;

		memset(buf, 0, sizeof(buf));
		if (e && t >= t_on && (t < t_off || (tail && tail_done)))
			subaud_enc_add(e, buf, STEP);
		if (e && tail && !tail_done && t >= t_off) {
			subaud_enc_tail(e);
			tail_done = 1;
			subaud_enc_add(e, buf, STEP);
		}
		for (k = 0; k < STEP; k++)
			buf[k] += speech(i + k) + noise_hz * noise() + offset_hz;
		subaud_dec_process(d, buf, STEP);
		subaud_dec_get_status(d, &s);
		if (s.open && !was) {
			r.opens++;
			if (r.t_open < 0.0)
				r.t_open = t + STEP / RATE;
		}
		if (!s.open && was && r.t_open >= 0.0 && r.t_close < 0.0)
			r.t_close = t + STEP / RATE;
		was = s.open;
	}
	return r;
}

static void dec_ctcss(subaud_dec_t *d, double hz)
{
	subaud_dec_cfg_t c;

	subaud_dec_init(d, RATE, 1.0);
	subaud_dec_cfg_defaults(&c);
	c.mode = SUBAUD_CTCSS;
	c.ctcss_hz = hz;
	subaud_dec_apply(d, &c);
}

static void dec_dcs(subaud_dec_t *d, int code, int sense)
{
	subaud_dec_cfg_t c;

	subaud_dec_init(d, RATE, 1.0);
	subaud_dec_cfg_defaults(&c);
	c.mode = SUBAUD_DCS;
	c.dcs_code = code;
	c.dcs_sense = sense;
	subaud_dec_apply(d, &c);
}

/* an encoder at rate (the bit rate scales with RATE / rate) sending a tone or a code at 350 Hz */
static void enc(subaud_enc_t *e, double rate, int mode, double hz, int burst, int code, int sense)
{
	subaud_enc_cfg_t c;

	subaud_enc_init(e, rate, 1.0);
	subaud_enc_cfg_defaults(&c, 2500.0);
	c.mode = mode;
	c.ctcss_hz = hz;
	c.burst = burst;
	c.dcs_code = code;
	c.dcs_sense = sense;
	c.level_hz = 350.0;
	subaud_enc_apply(e, &c);
}

int main(void)
{
	char what[200];
	subaud_dec_t d;
	subaud_enc_t e;
	int i;

	printf("CTCSS decoder bandwidth (Table 64) and attack time (3.4.2), with speech and noise:\n");
	{
		int ok = 1;
		double worst = 0.0;
		const char *bad = NULL;
		char badw[64] = "";

		for (i = 0; i < SUBAUD_CTCSS_NUM && ok; i++) {
			double f = subaud_ctcss[i], lim = (f >= 100.0) ? 0.250 : 25.0 / f;

			for (int sgn = -1; sgn <= 1; sgn += 2) {
				double t_on = T0 + (i % 8) * 0.001;
				run_t r;

				dec_ctcss(&d, f);
				enc(&e, RATE * (1.0 - sgn * 0.005), SUBAUD_CTCSS, f, SUBAUD_BURST_OFF, 0023, 0);
				r = feed(&d, &e, t_on + 1.0, t_on, 99.0, 0, 200.0, 0.0);
				if (r.t_open < 0.0 || r.t_open - t_on > lim) {
					ok = 0;
					bad = "late or never";
					snprintf(badw, sizeof(badw), "%.1f Hz %+.1f %%: %.0f ms", f, sgn * 0.5, (r.t_open - t_on) * 1000.0);
				}
				worst = fmax(worst, (r.t_open - t_on) / lim);
			}
		}
		snprintf(what, sizeof(what), "all 39 tones at +-0.5 %%: open within the attack time (worst %.0f %% of it)%s%s %s", worst * 100.0,
			 bad ? ": " : "", bad ? bad : "", badw);
		check(ok, what);
	}
	{
		int ok = 1;
		char badw[96] = "";

		for (i = 0; i < SUBAUD_CTCSS_NUM; i++) {
			double f = subaud_ctcss[i];

			for (int nb = -1; nb <= 1; nb += 2) {
				int j = i + nb;
				run_t r;

				if (j < 0 || j >= SUBAUD_CTCSS_NUM)
					continue;
				/* the neighbour at the edge of its tolerance toward the wanted one */
				dec_ctcss(&d, f);
				enc(&e, RATE * (1.0 + nb * 0.005), SUBAUD_CTCSS, subaud_ctcss[j], SUBAUD_BURST_OFF, 0023, 0);
				r = feed(&d, &e, 2.0, 0.0, 10.0, 0, 200.0, 0.0);
				if (r.opens) {
					ok = 0;
					snprintf(badw, sizeof(badw), ": %.1f opened by %.1f", f, subaud_ctcss[j]);
				}
			}
		}
		snprintf(what, sizeof(what), "no tone opened by a neighbour within its +-0.5 %% (2 s each)%s", badw);
		check(ok, what);
	}

	printf("CTCSS closing (3.4.3: 250 ms) and reverse burst (3.4.9: 50 ms):\n");
	{
		double worst = 0.0, worst_b = 0.0, worst_b120 = 0.0;
		int ok = 1;

		for (i = 0; i < SUBAUD_CTCSS_NUM; i++) {
			double t_on = T0 + (i % 8) * 0.001, t_off = t_on + 1.0;
			run_t r;

			dec_ctcss(&d, subaud_ctcss[i]);
			enc(&e, RATE, SUBAUD_CTCSS, subaud_ctcss[i], SUBAUD_BURST_OFF, 0023, 0);
			r = feed(&d, &e, t_off + 0.5, t_on, t_off, 0, 200.0, 0.0);
			if (r.t_close < 0.0)
				ok = 0;
			worst = fmax(worst, r.t_close - t_off);
			dec_ctcss(&d, subaud_ctcss[i]);
			enc(&e, RATE, SUBAUD_CTCSS, subaud_ctcss[i], SUBAUD_BURST_180, 0023, 0);
			r = feed(&d, &e, t_off + 0.5, t_on, t_off, 1, 200.0, 0.0);
			worst_b = fmax(worst_b, (r.t_close < 0.0) ? 9.9 : r.t_close - t_off);
			dec_ctcss(&d, subaud_ctcss[i]);
			enc(&e, RATE, SUBAUD_CTCSS, subaud_ctcss[i], SUBAUD_BURST_120, 0023, 0);
			r = feed(&d, &e, t_off + 0.5, t_on, t_off, 1, 200.0, 0.0);
			worst_b120 = fmax(worst_b120, (r.t_close < 0.0) ? 9.9 : r.t_close - t_off);
		}
		snprintf(what, sizeof(what), "the tone gone: closed within %.0f ms (all 39)", worst * 1000.0);
		check(ok && worst <= 0.250, what);
		snprintf(what, sizeof(what), "reverse burst 180 degrees: closed within %.0f ms (all 39)", worst_b * 1000.0);
		check(worst_b <= 0.050, what);
		snprintf(what, sizeof(what), "reverse burst 120 degrees: closed within %.0f ms (all 39)", worst_b120 * 1000.0);
		check(worst_b120 <= 0.050, what);
	}

	printf("DCS: all 83 codes, both senses (attack 350 ms, 3.4.2), the turn-off code, the loss:\n");
	{
		int ok = 1, ok_inv = 1, ok_off = 1, ok_loss = 1;
		double worst = 0.0, worst_off = 0.0, worst_loss = 0.0;
		char badw[64] = "";

		for (i = 0; i < SUBAUD_DCS_NUM; i++) {
			int code = subaud_dcs[i];
			run_t r;

			for (int sense = SUBAUD_SENSE_A; sense <= SUBAUD_SENSE_B; sense++) {
				/* the signal starts at a different part of a bit each time */
				double t_on = T0 + ((i * 2 + sense) % 8) * 0.001, t_off = t_on + 1.0;

				dec_dcs(&d, code, sense);
				enc(&e, RATE, SUBAUD_DCS, 67.0, 0, code, sense);
				r = feed(&d, &e, t_off + 0.5, t_on, t_off, 1, 200.0, 0.0);
				if (r.t_open < 0.0 || r.t_open - t_on > 0.350) {
					ok = 0;
					snprintf(badw, sizeof(badw), ": %03o%s %.0f ms", code, sense ? "i" : "", (r.t_open - t_on) * 1000.0);
				}
				worst = fmax(worst, r.t_open - t_on);
				if (r.t_close < 0.0 || r.t_close - t_off > 0.050)
					ok_off = 0;
				worst_off = fmax(worst_off, (r.t_close < 0.0) ? 9.9 : r.t_close - t_off);
			}
			/* sense a wanted, b sent: never */
			dec_dcs(&d, code, SUBAUD_SENSE_A);
			enc(&e, RATE, SUBAUD_DCS, 67.0, 0, code, SUBAUD_SENSE_B);
			r = feed(&d, &e, T0 + 1.0, T0, 99.0, 0, 200.0, 0.0);
			if (r.opens)
				ok_inv = 0;
			/* the code just stops (no turn-off code) */
			{
				double t_on = T0 + (i % 8) * 0.001, t_off = t_on + 1.0;

				dec_dcs(&d, code, SUBAUD_SENSE_A);
				enc(&e, RATE, SUBAUD_DCS, 67.0, 0, code, SUBAUD_SENSE_A);
				r = feed(&d, &e, t_off + 0.5, t_on, t_off, 0, 200.0, 0.0);
				if (r.t_close < 0.0 || r.t_close - t_off > 0.250)
					ok_loss = 0;
				worst_loss = fmax(worst_loss, (r.t_close < 0.0) ? 9.9 : r.t_close - t_off);
			}
		}
		snprintf(what, sizeof(what), "all 83 codes, sense a and b: open within %.0f ms%s", worst * 1000.0, badw);
		check(ok, what);
		check(ok_inv, "sense a wanted, the inverted code sent: never opens");
		snprintf(what, sizeof(what), "the turn-off code: closed within %.0f ms (50 ms)", worst_off * 1000.0);
		check(ok_off, what);
		snprintf(what, sizeof(what), "the code stops: closed within %.0f ms (250 ms)", worst_loss * 1000.0);
		check(ok_loss, what);
	}
	{
		int ok = 1;
		run_t r;

		for (int k = -1; k <= 1; k += 2) {
			/* 134.4 +- 0.4 bit/s: the encoder's rate scaled */
			dec_dcs(&d, 0754, SUBAUD_SENSE_A);
			enc(&e, RATE * 134.4 / (134.4 + k * 0.4), SUBAUD_DCS, 67.0, 0, 0754, SUBAUD_SENSE_A);
			r = feed(&d, &e, T0 + 3.0, T0, 99.0, 0, 200.0, 0.0);
			if (r.t_open < 0.0 || r.t_open - T0 > 0.350 || r.opens != 1)
				ok = 0;
		}
		check(ok, "134.0 and 134.8 bit/s: open in time and stay open (3 s)");
		dec_dcs(&d, 0754, SUBAUD_SENSE_A);
		enc(&e, RATE, SUBAUD_DCS, 67.0, 0, 0754, SUBAUD_SENSE_A);
		r = feed(&d, &e, T0 + 3.0, T0, 99.0, 0, 200.0, 1500.0);
		snprintf(what, sizeof(what), "a carrier 1.5 kHz off (DC in the audio): opens in %.0f ms, stays open", (r.t_open - T0) * 1000.0);
		check(r.t_open >= 0.0 && r.t_open - T0 <= 0.350 && r.opens == 1, what);
	}

	printf("False responses (3.4.7: at most one in 30 minutes), speech and noise, no signalling:\n");
	{
		run_t r;
		long ctcss = 0, dcs = 0;

		for (i = 0; i < 5; i++) {
			dec_ctcss(&d, subaud_ctcss[i * 9]);
			r = feed(&d, NULL, 360.0, 0.0, 0.0, 0, 300.0, 0.0);
			ctcss += r.opens;
			dec_dcs(&d, subaud_dcs[i * 17], SUBAUD_SENSE_EITHER);
			r = feed(&d, NULL, 360.0, 0.0, 0.0, 0, 300.0, 0.0);
			dcs += r.opens;
		}
		snprintf(what, sizeof(what), "CTCSS: %ld false openings in 30 minutes (5 tones, 6 min each)", ctcss);
		check(ctcss <= 1, what);
		snprintf(what, sizeof(what), "DCS (either sense): %ld false openings in 30 minutes (5 codes, 6 min each)", dcs);
		check(dcs <= 1, what);
	}

	printf("Any: what is heard; the control API:\n");
	{
		subaud_dec_cfg_t c;
		subaud_dec_status_t s;
		unsigned long seq;

		subaud_dec_init(&d, RATE, 1.0);
		subaud_dec_cfg_defaults(&c);
		c.mode = SUBAUD_ANY;
		subaud_dec_apply(&d, &c);
		enc(&e, RATE, SUBAUD_CTCSS, 131.8, SUBAUD_BURST_OFF, 0023, 0);
		feed(&d, &e, 1.0, 0.0, 10.0, 0, 200.0, 0.0);
		subaud_dec_get_status(&d, &s);
		snprintf(what, sizeof(what), "any: 131.8 Hz sent, %.1f Hz heard at %.0f Hz, the audio not held", s.heard_hz, s.level_hz);
		check(s.heard_hz == 131.8 && fabs(s.level_hz - 350.0) < 35.0 && s.open, what);
		subaud_dec_reset(&d);
		enc(&e, RATE, SUBAUD_DCS, 67.0, 0, 0245, SUBAUD_SENSE_B);
		feed(&d, &e, 1.5, 0.0, 10.0, 0, 200.0, 0.0);
		subaud_dec_get_status(&d, &s);
		snprintf(what, sizeof(what), "any: 245 inverted sent, %03o%s heard (or an alias)", s.heard_code < 0 ? 0 : s.heard_code,
			 s.heard_sense ? "i" : "");
		check(s.heard_code >= 0, what);

		dec_ctcss(&d, 100.0);
		enc(&e, RATE, SUBAUD_CTCSS, 100.0, SUBAUD_BURST_OFF, 0023, 0);
		feed(&d, &e, 0.6, 0.0, 10.0, 0, 200.0, 0.0);
		subaud_dec_get_status(&d, &s);
		seq = s.seq;
		snprintf(what, sizeof(what), "CTCSS 100: open, counted, its offset %+.3f %% (sent exact)", s.freq_err * 100.0);
		check(s.open && s.opens == 1 && fabs(s.freq_err) < 0.005, what);
		subaud_dec_get_cfg(&d, &c);
		c.ctcss_hz = 103.5;
		subaud_dec_apply(&d, &c);
		subaud_dec_get_status(&d, &s);
		check(!s.open && s.opens == 1 && s.seq > seq, "apply 103.5 while 100 is heard: closed (from the start), counter kept");
		feed(&d, &e, 0.6, 0.0, 10.0, 0, 200.0, 0.0);
		subaud_dec_get_status(&d, &s);
		check(!s.open, "... 100 sent: stays closed");
		c.ctcss_hz = 100.0;
		subaud_dec_apply(&d, &c);
		feed(&d, &e, 0.6, 0.0, 10.0, 0, 200.0, 0.0);
		subaud_dec_reset(&d);
		subaud_dec_get_status(&d, &s);
		subaud_dec_get_cfg(&d, &c);
		check(!s.open && s.opens == 2 && c.ctcss_hz == 100.0, "reset: closed again, the settings and counters kept");
		subaud_dec_reset_counters(&d);
		subaud_dec_get_status(&d, &s);
		check(s.opens == 0 && c.mode == SUBAUD_CTCSS, "reset_counters: the counters 0, nothing else");
		c.mode = SUBAUD_OFF;
		subaud_dec_apply(&d, &c);
		subaud_dec_get_status(&d, &s);
		check(s.open, "mode off: the audio not held");
		c.mode = 9;
		check(subaud_dec_apply(&d, &c) < 0, "a wrong mode: refused");
	}

	printf("%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
	return failures ? 1 : 0;
}
