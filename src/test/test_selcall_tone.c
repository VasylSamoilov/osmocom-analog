/* selcall tone sets: every set encoded and decoded, in noise; no calls from noise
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
#include "../selcall/tone.h"

#define MAX_SAMPLES	(TONE_RATE * 20)

static char got[16][TONE_MAX_DIGITS + 1];
static int num_got;

static void report(void *priv, const struct tone_system *sys, const char *code, double freq_err)
{
	(void)priv;
	(void)sys;
	(void)freq_err;
	if (num_got < 16)
		strcpy(got[num_got++], code);
}

/* deterministic gaussian noise */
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

/* calls of a set at an SNR (0..4 kHz band) and a frequency error; returns how many were read */
static int run(const struct tone_system *sys, const char *codes[], int num, double snr_db, double ferr)
{
	static float spl[MAX_SAMPLES];
	tone_detector_t det;
	int symbols[TONE_MAX_DIGITS];
	int c, i, k, n = 0, ok = 0;
	double ph = 0.0, sigma = sqrt(0.125 / pow(10.0, snr_db / 10.0));

	n += TONE_RATE / 2;	/* silence */
	for (c = 0; c < num; c++) {
		int m = tone_encode(sys, codes[c], symbols, TONE_MAX_DIGITS);

		for (k = 0; k < m; k++) {
			double ms = (k == 0 && sys->first_ms > 0.0) ? sys->first_ms : sys->tone_ms;
			int len = (int)(ms * TONE_RATE / 1000.0 + 0.5);
			double f = sys->freq[symbols[k]] * (1.0 + ferr);

			for (i = 0; i < len; i++) {
				spl[n++] = 0.5 * sin(ph);
				ph += 2.0 * M_PI * f / TONE_RATE;
			}
		}
		n += (int)((sys->pause_ms > 300.0 ? sys->pause_ms : 300.0) * TONE_RATE / 1000.0);
	}
	n += TONE_RATE / 2;
	for (i = 0; i < n; i++)
		spl[i] += sigma * gauss();

	num_got = 0;
	tone_detector_init(&det, sys, report, NULL);
	tone_detector_process(&det, spl, n);
	tone_detector_exit(&det);
	memset(spl, 0, n * sizeof(*spl));

	for (c = 0; c < num; c++) {
		for (i = 0; i < num_got; i++) {
			if (!strcasecmp(got[i], codes[c])) {
				ok++;
				break;
			}
		}
	}
	return ok;
}

int main(void)
{
	static float noise[TONE_RATE];
	int s, i, k, failed = 0, calls;

	for (s = 0; s < tone_num_systems; s++) {
		const struct tone_system *sys = &tone_systems[s];
		static char c1[17], c2[17], c3[17], c4[17];
		const char *codes[4] = { c1, c2, c3, c4 };
		int n = sys->digits, num = 3, ok20, ok6;

		if (tone_system_check(sys)) {
			printf("%-14s FAILED: two tones fall into the same RX window\n", sys->name);
			failed = 1;
			continue;
		}
		/* all digits, all equal (repeats), pairs, the special tones */
		snprintf(c1, sizeof(c1), "%.*s", n, "1234567890123456");
		for (i = 0; i < n; i++)
			c2[i] = '1';
		c2[n] = '\0';
		snprintf(c3, sizeof(c3), "%.*s", n, "1223344556677889");
		k = 0;
		c4[k++] = '1';
		for (i = 10; i < TONE_SYMBOLS; i++) {
			if (i != TONE_REPEAT && sys->freq[i] > 0.0)
				c4[k++] = 'A' + i - 10;
		}
		while (k < n) {
			c4[k] = '0' + k % 10;
			k++;
		}
		c4[k] = '\0';
		if (k > 1)
			num = 4;
		ok20 = run(sys, codes, num, 20.0, 0.005);
		ok6 = run(sys, codes, num, 6.0, 0.005);
		printf("%-14s %3.0f ms: %d calls, read at 20 dB %d, at 6 dB %d\n", sys->name, sys->tone_ms, num, ok20, ok6);
		if (ok20 != num) {
			printf("    FAILED: not every call read at 20 dB\n");
			failed = 1;
		}
	}

	/* a long tone of one of the set's tones (a whistle; CCIR D is 991 Hz,
	 * a 1 kHz test tone is within its 1 %) before a call: the call is read */
	{
		const struct tone_system *sys = tone_system_find("ccir1");
		static float spl[TONE_RATE * 4];
		tone_detector_t det;
		int symbols[5], m, n = 0;
		double ph = 0.0;

		for (i = 0; i < 2 * TONE_RATE; i++)
			spl[n++] = 0.4 * sin(2.0 * M_PI * 1000.0 * i / TONE_RATE);
		n += TONE_RATE / 2;
		m = tone_encode(sys, "12345", symbols, 5);
		for (k = 0; k < m; k++) {
			for (i = 0; i < (int)(sys->tone_ms * TONE_RATE / 1000.0); i++) {
				spl[n++] = 0.4 * sin(ph);
				ph += 2.0 * M_PI * sys->freq[symbols[k]] / TONE_RATE;
			}
		}
		n += TONE_RATE / 2;
		num_got = 0;
		tone_detector_init(&det, sys, report, NULL);
		tone_detector_process(&det, spl, n);
		tone_detector_exit(&det);
		printf("a 2 s tone at 1000 Hz before a call: %s\n", (num_got == 1 && !strcmp(got[0], "12345")) ? "call read" : "call LOST");
		if (num_got != 1 || strcmp(got[0], "12345"))
			failed = 1;
	}

	/* no call from what real recordings showed: a steady tone at the edge
	 * of a set's window, cut into pieces by the measurement crossing the
	 * edge (a 707 Hz alert tone, NATEL's digit 2 697 Hz +1.5 % = 707.5 Hz,
	 * read as '22222') */
	{
		static float spl[TONE_RATE * 4];
		const struct tone_system *sys = tone_system_find("natel");
		tone_detector_t det;
		double ph;
		int t, n;

		num_got = 0;
		/* ten times 2.6 s at 15 dB SNR */
		for (t = 0; t < 10; t++) {
			memset(spl, 0, sizeof(spl));
			n = TONE_RATE / 2;
			ph = 0.0;
			for (i = 0; i < (int)(2.6 * TONE_RATE); i++) {
				spl[n++] = 0.5 * sin(ph) + sqrt(0.125 / pow(10.0, 1.5)) * gauss();
				ph += 2.0 * M_PI * 707.2 / TONE_RATE;
			}
			n += TONE_RATE / 2;
			tone_detector_init(&det, sys, report, NULL);
			tone_detector_process(&det, spl, n);
			tone_detector_exit(&det);
		}
		printf("a steady 707.2 Hz tone at 15 dB, 2.6 s, 10 times, through natel: %s\n", num_got ? "READ" : "no call");
		if (num_got) {
			printf("    FAILED: read %d times, as '%s'\n", num_got, got[0]);
			failed = 1;
		}
	}

	/* no call from a slide through the set's tones (a real DTMF jamming
	 * tape: 1230 to 915 Hz in 0.25 s, read as EEA '21ADB'; the same slide
	 * upward, and one through ZVEI-1's digits in 1 s, read as 'BDA12' and
	 * '23456' without the glide rule) */
	{
		static float spl[TONE_RATE * 2];
		static const struct { const char *set; double f0, f1, sec; } slide[3] = {
			{ "eea", 1230.0, 915.0, 0.25 },
			{ "eea", 915.0, 1230.0, 0.25 },
			{ "zvei1", 1050.0, 2250.0, 1.0 },
		};
		tone_detector_t det;
		int t;

		for (t = 0; t < 3; t++) {
			double ph = 0.0;
			int n = TONE_RATE / 4;

			memset(spl, 0, sizeof(spl));
			for (i = 0; i < (int)(slide[t].sec * TONE_RATE); i++) {
				spl[n++] = 0.5 * sin(ph);
				ph += 2.0 * M_PI * (slide[t].f0 + (slide[t].f1 - slide[t].f0) * i / (slide[t].sec * TONE_RATE)) / TONE_RATE;
			}
			n += TONE_RATE / 4;
			num_got = 0;
			tone_detector_init(&det, tone_system_find(slide[t].set), report, NULL);
			tone_detector_process(&det, spl, n);
			tone_detector_exit(&det);
			printf("a slide %.0f..%.0f Hz in %.2f s through %s: %s\n", slide[t].f0, slide[t].f1, slide[t].sec, slide[t].set, num_got ? "READ" : "no call");
			if (num_got) {
				printf("    FAILED: read as '%s'\n", got[0]);
				failed = 1;
			}
		}
	}

	/* 5/6-tone paging: with and without the preamble digit and the X
	 * tone, at 20 and 6 dB; the address has a repeat (R2001D's 2-19756
	 * with 19956) */
	for (s = 0; s < tone_num_pagings; s++) {
		const struct tone_paging *pg = &tone_pagings[s];
		const struct tone_system *sys = tone_system_find(pg->set);
		static float spl[TONE_RATE * 4];
		int pre, x, db, symbols[5];

		for (pre = 0; pre < 2; pre++) {
			for (x = 0; x < 2; x++) {
				for (db = 20; db >= 6; db -= 14) {
					char want[8];
					tone_detector_t det;
					double ph = 0.0, sigma = sqrt(0.125 / pow(10.0, db / 10.0));
					int n = TONE_RATE / 2, m, len;

					memset(spl, 0, sizeof(spl));
					snprintf(want, sizeof(want), "%s19956%s", pre ? "2" : "", x ? "2" : "");
					if (pre) {
						for (i = 0; i < (int)(pg->preamble_ms * TONE_RATE / 1000.0); i++) {
							spl[n++] = 0.5 * sin(ph);
							ph += 2.0 * M_PI * sys->freq[2] / TONE_RATE;
						}
						n += (int)(pg->gap_ms * TONE_RATE / 1000.0);
					}
					m = tone_encode(sys, "19956", symbols, 5);
					for (k = 0; k <= m; k++) {
						double f = (k < m) ? sys->freq[symbols[k]] : pg->x_freq;

						if (k == m && !x)
							break;
						len = (int)(((k < m) ? sys->tone_ms : pg->x_ms) * TONE_RATE / 1000.0);
						for (i = 0; i < len; i++) {
							spl[n++] = 0.5 * sin(ph);
							ph += 2.0 * M_PI * f / TONE_RATE;
						}
					}
					n += TONE_RATE / 2;
					for (i = 0; i < n; i++)
						spl[i] += sigma * gauss();
					num_got = 0;
					tone_detector_init(&det, sys, report, NULL);
					tone_detector_set_paging(&det, pg);
					tone_detector_process(&det, spl, n);
					tone_detector_exit(&det);
					if (num_got != 1 || strcmp(got[0], want)) {
						printf("%-14s FAILED: '%s' at %d dB read as %s'%s'\n", pg->name, want, db, num_got ? "" : "nothing ", num_got ? got[0] : "");
						if (db == 20)
							failed = 1;
					}
				}
			}
		}
		printf("%-14s preamble and X, with and without: tested\n", pg->name);
	}

	/* PTT-ID (leading ANI): the call, the 0.3 s lead-in, the caller's ID:
	 * two calls read, at 20 and 10 dB */
	{
		static const char *set_ani[][3] = {
			{ "zvei1", "12345", "67890" }, { "ccir1", "12345", "67890" }, { "modat", "1234567", "6988103" }, { "eia", "12345", "67890" },
		};
		int bad = 0, db;

		for (k = 0; k < (int)(sizeof(set_ani) / sizeof(set_ani[0])); k++) {
			for (db = 20; db >= 10; db -= 10) {
				const char *codes[2] = { set_ani[k][1], set_ani[k][2] };

				if (run(tone_system_find(set_ani[k][0]), codes, 2, db, 0.0) != 2) {
					printf("%-14s call and ANI at %d dB: FAILED (%d calls)\n", set_ani[k][0], db, num_got);
					bad++;
				}
			}
		}
		printf("call, 0.3 s, ANI: %s\n", bad ? "FAILED" : "both read");
		if (bad)
			failed = 1;
	}

	/* Zetron's dual addressing (Z15P p.7-5): even numbers single address,
	 * odd ones the even address and the X tone */
	{
		static const struct {
			const char *number, *page;
			int pre;
		} dual[] = {
			{ "12344", "12344", 0 }, { "12345", "123442", 0 }, { "19759", "197582", 0 },
			{ "19750", "19750", 0 }, { "219757", "2197562", 1 }, { "219756", "219756", 1 },
		};
		char page[16], number[16];
		int bad = 0;

		for (k = 0; k < (int)(sizeof(dual) / sizeof(dual[0])); k++) {
			if (tone_paging_dual_encode(dual[k].number, dual[k].pre, page) < 0 || strcmp(page, dual[k].page))
				bad++;
			tone_paging_dual_decode(dual[k].page, dual[k].pre, number);
			if (strcmp(number, dual[k].number))
				bad++;
		}
		/* not of dual addressing: an odd address with X stays as read; a
		 * number of the wrong length is no page */
		tone_paging_dual_decode("123452", 0, number);
		if (strcmp(number, "123452") || tone_paging_dual_encode("1234", 0, page) >= 0 || tone_paging_dual_encode("123456", 0, page) >= 0)
			bad++;
		/* an odd address without X is no dual number (not 12345 = 12344
		 * and X): read in the extra digit form, first address */
		if (tone_paging_dual_decode("12345", 0, number) >= 0 || strcmp(number, "123451"))
			bad++;
		printf("dual addressing: %s\n", bad ? "FAILED" : "numbers and pages map");
		if (bad)
			failed = 1;
	}

	/* noise only, 120 s, every set: no call */
	calls = 0;
	for (s = 0; s < tone_num_systems; s++) {
		tone_detector_t det;

		num_got = 0;
		tone_detector_init(&det, &tone_systems[s], report, NULL);
		for (k = 0; k < 120; k++) {
			for (i = 0; i < TONE_RATE; i++)
				noise[i] = 0.25 * gauss();
			tone_detector_process(&det, noise, TONE_RATE);
		}
		tone_detector_exit(&det);
		calls += num_got;
	}
	printf("noise only, 120 s through every set: %d calls\n", calls);
	if (calls) {
		printf("    FAILED: calls from noise\n");
		failed = 1;
	}

	printf("%s\n", failed ? "FAILED" : "all passed");
	return failed;
}
