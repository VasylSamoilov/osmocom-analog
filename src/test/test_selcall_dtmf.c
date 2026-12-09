/* selcall: the short digits' DTMF detector (--dtmf-min): fast encoders, limits, noise
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../selcall/dtmfrx.h"

static const char keys[] = "123A456B789C*0#D";
static const double low[4] = { 697.0, 770.0, 852.0, 941.0 };
static const double high[4] = { 1209.0, 1336.0, 1477.0, 1633.0 };

static char got[256];
static int num_got;

static void digit(void *priv, char d)
{
	(void)priv;
	if (num_got < 255)
		got[num_got++] = d;
	got[num_got] = '\0';
}

static unsigned long rng = 1;
static double gauss(void)
{
	double u1, u2;

	rng = rng * 6364136223846793005UL + 1442695040888963407UL;
	u1 = ((rng >> 11) + 0.5) / 9007199254740992.0;
	rng = rng * 6364136223846793005UL + 1442695040888963407UL;
	u2 = ((rng >> 11) + 0.5) / 9007199254740992.0;
	return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

/* the keys as digits of on_ms, off_ms apart; the tones scaled by fscale,
 * the high one twist_db against the low one (0.3 amplitude), at snr_db
 * (0..4 kHz); read with min_ms */
static const char *run(const char *k, double on_ms, double off_ms, double fscale, double twist_db, double snr_db, double min_ms)
{
	static float spl[DTMFRX_RATE * 20];
	dtmfrx_t *d = calloc(1, sizeof(*d));
	double ph1 = 0.0, ph2 = 0.0, a = 0.3, sigma = sqrt((a * a / 2.0) * (1.0 + pow(10.0, twist_db / 10.0)) / pow(10.0, snr_db / 10.0));
	int n = DTMFRX_RATE / 4, i;

	memset(spl, 0, sizeof(spl));
	for (; *k; k++) {
		int x = strchr(keys, *k) - keys;

		for (i = 0; i < (int)(on_ms * DTMFRX_RATE / 1000.0); i++) {
			spl[n++] = a * sin(ph1) + a * pow(10.0, twist_db / 20.0) * sin(ph2);
			ph1 += 2.0 * M_PI * low[x / 4] * fscale / DTMFRX_RATE;
			ph2 += 2.0 * M_PI * high[x % 4] * fscale / DTMFRX_RATE;
		}
		n += (int)(off_ms * DTMFRX_RATE / 1000.0);
	}
	n += DTMFRX_RATE / 4;
	for (i = 0; i < n; i++)
		spl[i] += sigma * gauss();
	num_got = 0;
	got[0] = '\0';
	dtmfrx_init(d, min_ms, 10.0, -30.0, 6.0, 3.0, digit, NULL);
	dtmfrx_process(d, spl, n);
	free(d);
	return got;
}

static int failed;

static void expect(const char *what, const char *result, const char *want)
{
	int ok = !strcmp(result, want);

	printf("%-62s '%s'%s\n", what, result, ok ? "" : "  FAILED");
	if (!ok)
		failed = 1;
}

int main(void)
{
	char t[128];
	int s, ok;

	/* fast encoders (real clips: Genave 20 ms digits 5 or 20 ms apart, the
	 * high tone 4..8 dB under; Whelen 45 ms, 9 dB under; 1.2 % low) */
	expect("20 ms digits, 5 ms apart, -9 dB twist, -1.2 %, 20 dB, min 12", run(keys, 20.0, 5.0, 0.988, -9.0, 20.0, 12.0), keys);
	expect("20 ms digits, 20 ms apart, -9 dB twist, -1.2 %, 20 dB, min 12", run(keys, 20.0, 20.0, 0.988, -9.0, 20.0, 12.0), keys);
	expect("45 ms digits, 20 ms apart, -9 dB twist, -1.2 %, 20 dB, min 18", run(keys, 45.0, 20.0, 0.988, -9.0, 20.0, 18.0), keys);
	expect("45 ms digits, 20 ms apart, +9 dB twist, +1.2 %, 20 dB, min 18", run(keys, 45.0, 20.0, 1.012, 9.0, 20.0, 18.0), keys);
	/* a key again after a gap: two digits */
	expect("'5' 45 ms twice, 20 ms apart, min 18", run("55", 45.0, 20.0, 1.0, 0.0, 20.0, 18.0), "55");
	/* MaxTrac's timing (101.4 ms, 50.7 ms) */
	expect("101.4 ms digits, 50.7 ms apart, min 25", run(keys, 101.4, 50.7, 1.0, 0.0, 20.0, 25.0), keys);
	/* a held key: one digit */
	expect("'5' held 1 s, min 10", run("5", 1000.0, 0.0, 1.0, 0.0, 20.0, 10.0), "5");
	/* limits: shorter than min, beyond the margin, the twist */
	expect("20 ms digits, min 25: none", run("123", 20.0, 20.0, 1.0, 0.0, 20.0, 25.0), "");
	expect("45 ms digits 4 % low (margin 3 %): none", run("123", 45.0, 20.0, 0.96, 0.0, 30.0, 18.0), "");
	expect("45 ms digits, twist -12 dB (10 dB): none", run("123", 45.0, 20.0, 1.0, -12.0, 30.0, 18.0), "");
	/* in noise: 10 seeds of 16 fast digits at 10 dB */
	for (s = 0, ok = 0; s < 10; s++)
		ok += !strcmp(run(keys, 20.0, 20.0, 0.988, -6.0, 10.0, 12.0), keys);
	printf("20 ms digits, -6 dB twist, 10 dB SNR, min 12: %d of 10 calls whole\n", ok);
	for (s = 0, ok = 0; s < 10; s++)
		ok += !strcmp(run(keys, 45.0, 20.0, 0.988, -6.0, 10.0, 18.0), keys);
	printf("45 ms digits, -6 dB twist, 10 dB SNR, min 18: %d of 10 calls whole\n", ok);
	/* noise only: 120 s at min 10 */
	{
		static float noise[DTMFRX_RATE];
		dtmfrx_t *d = calloc(1, sizeof(*d));
		int k, i;

		num_got = 0;
		dtmfrx_init(d, 10.0, 10.0, -30.0, 6.0, 3.0, digit, NULL);
		for (k = 0; k < 120; k++) {
			for (i = 0; i < DTMFRX_RATE; i++)
				noise[i] = 0.25 * gauss();
			dtmfrx_process(d, noise, DTMFRX_RATE);
		}
		free(d);
		snprintf(t, sizeof(t), "%d", num_got);
		expect("noise only, 120 s, min 10: digits", t, "0");
	}

	printf("%s\n", failed ? "FAILED" : "all passed");
	return failed;
}
