/* selcall two-tone paging: every format sent and received, in noise; no pages from noise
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
#include "../selcall/twotone.h"

#define MAX_SAMPLES	(TONE_RATE * 40)

static double got[4];
static int num_got, got_n, got_pairs;

static double got_len;

static void report(void *priv, const char *text, int pairs, const double *tone, int num, const double *len)
{
	(void)priv;
	if (num_got == 0)
		got_len = len[0];
	if (getenv("VERBOSE"))
		printf("    %s\n", text);
	if (num_got++ == 0) {
		memcpy(got, tone, num * sizeof(double));
		got_n = num;
		got_pairs = pairs;
	}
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

/* deterministic uniform 0..1 */
static double uniform(void)
{
	rng = rng * 6364136223846793005UL + 1442695040888963407UL;
	return ((rng >> 11) + 0.5) / 9007199254740992.0;
}

static int add(float *spl, int n, double f1, double f2, double sec, double ferr)
{
	static double ph1, ph2;
	int i, len = (int)(sec * TONE_RATE + 0.5);

	for (i = 0; i < len; i++) {
		spl[n + i] = (f1 > 0.0 ? 0.5 * sin(ph1) : 0.0) + (f2 > 0.0 ? 0.5 * sin(ph2) : 0.0);
		ph1 += 2.0 * M_PI * f1 * (1.0 + ferr) / TONE_RATE;
		ph2 += 2.0 * M_PI * f2 * (1.0 + ferr) / TONE_RATE;
	}
	return n + len;
}

/* one page at an SNR (0..4 kHz band, against one tone at 0.5) and a
 * frequency error; returns 1 when it is read with its tones */
static int follow;	/* a 1 kHz tone straight after the page (speech, an alert) */
static double follow_f = 1000.0, follow_sec = 2.0;	/* that tone */
static int diagonal = TWOTONE_DIAGONAL_PLAN;	/* the same tone twice */
static double voice = 1.0;	/* subaudible: the voice over the page (0 = none) */

static int run(const struct twotone_format *fmt, const char *plan, const char *call, int strict, double snr_db, double ferr)
{
	static float spl[MAX_SAMPLES];
	static twotone_rx_t rx;
	double t[4], sigma = sqrt(0.125 / pow(10.0, snr_db / 10.0));
	int num, i, n = 0, ok;

	num = twotone_tones(fmt, plan, call, diagonal, t);
	if (num < 0) {
		printf("  %s %s %s: no call\n", fmt->name, plan, call);
		return 0;
	}
	memset(spl, 0, sizeof(spl));
	n = TONE_RATE;
	if (fmt->pairs && num == 4) {
		n = add(spl, n, t[0], t[1], fmt->first, ferr);
		n = add(spl, n, 0.0, 0.0, fmt->gap, ferr);
		n = add(spl, n, t[2], t[3], fmt->second, ferr);
	} else if (fmt->pairs) {
		n = add(spl, n, t[0], t[1], fmt->group, ferr);
	} else if (num == 2) {
		n = add(spl, n, t[0], 0.0, fmt->first, ferr);
		n = add(spl, n, 0.0, 0.0, fmt->gap, ferr);
		n = add(spl, n, t[1], 0.0, fmt->second, ferr);
	} else
		n = add(spl, n, t[0], 0.0, fmt->group, ferr);
	if (follow)
		n = add(spl, n, follow_f, 0.0, follow_sec, 0.0);
	n += TONE_RATE;
	/* subaudible: the tones at +-1 kHz deviation under voice at +-4 kHz
	 * (TLE-79 Fig. 2): the tones at a quarter, the voice 300..3000 Hz (200
	 * sines of random frequency and phase) of peaks about 4 times the tone
	 * through the whole page; the noise against the tone */
	if (twotone_format_subaudible(fmt)) {
		static double vf[200], vp[200];
		int v;

		for (v = 0; v < 200; v++) {
			vf[v] = 300.0 + 2700.0 * uniform();
			vp[v] = 2.0 * M_PI * uniform();
		}
		for (i = 0; i < n; i++) {
			double s = 0.0;

			for (v = 0; v < 200; v++)
				s += sin(2.0 * M_PI * vf[v] * i / TONE_RATE + vp[v]);
			spl[i] = 0.25 * spl[i] + voice * 0.167 * s / 10.0;
		}
		sigma *= 0.25;
	}
	for (i = 0; i < n; i++)
		spl[i] += sigma * gauss();

	num_got = 0;
	twotone_rx_init(&rx, strict, report, NULL);
	if (twotone_format_subaudible(fmt))
		twotone_rx_set_subaudible(&rx);
	twotone_rx_process(&rx, spl, n);
	/* the page is the (first) report; with a tone after it, that tone can
	 * be reported too (a long tone) */
	ok = ((follow ? num_got >= 1 : num_got == 1) && got_n == num && got_pairs == fmt->pairs);
	for (i = 0; ok && i < num; i++) {
		/* a pair's tones come lowest first */
		double want = t[i];

		if (fmt->pairs && (i & 1) == 0 && t[i] > t[i + 1])
			want = t[i + 1];
		if (fmt->pairs && (i & 1) == 1 && t[i] < t[i - 1])
			want = t[i - 1];
		ok = twotone_match(got[i], want);
	}
	return ok;
}

int main(void)
{
	static const double snrs[] = { 20.0, 10.0, 6.0, 3.0 };
	static const struct {
		const char *fmt, *plan, *call;
	} cases[] = {
		{ "qc2", "B", "542" }, { "qc2", "B", "111" }, { "qc2-tone", "B", "098" }, { "qc2-bs", "C", "265" },
		{ "ge99", "GE", "123" }, { "nec-a", "M", "077" }, { "nec-b", "W", "999" }, { "nec-c", "T", "350" },
		{ "nec-m", "Y", "419" }, { "nec-l", "MT", "605" }, { "nec-d", "B", "731" },
		{ "reach-fast", "REACH", "542" }, { "reach-slow", "REACH", "917" }, { "reach-slow", "REACH", "033" },
		{ "plectron-fast", "PLECTRON", "3456" }, { "plectron-slow", "PLECTRON", "1023" },
		{ "qc2", "GENERAL", "A27" }, { "qc2", "MODGEN", "635" }, { "qc2", "GENALT", "355" },
		{ "qc2", "METRO", "1645" }, { "qc2-tone", "MET", "0579" },
		{ "qc2", "B-ALT", "355" }, { "qc2-tone", "W-ALT", "699" }, { "qc2", "MP-DU", "0579" }, { "qc2", "MP-DU", "6425" },
		{ "qc1", "A", "1234" }, { "qc1", "Z", "90AB" }, { "qc1", "B", "1212" },
	};
	int c, s, strict, failed = 0;

	for (c = 0; c < (int)(sizeof(cases) / sizeof(cases[0])); c++) {
		const struct twotone_format *fmt = twotone_format_find(cases[c].fmt);

		for (strict = 0; strict < 2; strict++) {
			for (s = 0; s < (int)(sizeof(snrs) / sizeof(snrs[0])); s++) {
				double ferr = (s & 1) ? 0.001 : -0.001;

				/* beside the other sets (strict) a short page needs both
				 * tones of 0.2 s: Reach fast's 0.2 s tones read shorter at
				 * 3 dB (a limit of that rule) */
				if (strict && snrs[s] < 6.0 && fmt->first < 0.25 && fmt->second < 0.25)
					continue;
				if (!run(fmt, cases[c].plan, cases[c].call, strict, snrs[s], ferr)) {
					printf("FAIL %s %s %s %s at %.0f dB (%d reports)\n", cases[c].fmt, cases[c].plan, cases[c].call, strict ? "strict" : "any", snrs[s], num_got);
					failed++;
				}
			}
		}
	}

	/* a 1 kHz tone straight after B (the voice of a tone and voice page):
	 * the page is still the page (not B and that tone) */
	follow = 1;
	for (c = 0; c < (int)(sizeof(cases) / sizeof(cases[0])); c++) {
		const struct twotone_format *fmt = twotone_format_find(cases[c].fmt);
		double t[4];

		if (twotone_tones(fmt, cases[c].plan, cases[c].call, diagonal, t) != (fmt->pairs ? 4 : 2))
			continue;	/* group calls: one long tone, nothing to keep apart */
		for (strict = 0; strict < 2; strict++) {
			if (!run(fmt, cases[c].plan, cases[c].call, strict, 20.0, 0.0)) {
				printf("FAIL %s %s %s %s, a tone straight after it (%d reports)\n", cases[c].fmt, cases[c].plan, cases[c].call, strict ? "strict" : "any", num_got);
				failed++;
			}
		}
	}

	/* speech straight after a group call's tone (read as 0.16 s of 350 Hz
	 * through IQ): the group call alone, not a page of the long tone and
	 * that blip */
	follow_f = 350.0;
	follow_sec = 0.16;
	{
		static const struct {
			const char *fmt, *plan, *call;
		} gt[] = {
			{ "reach-slow", "REACH", "044" }, { "qc2", "METRO", "1244" }, { "qc2", "GENERAL", "277" },
		};

		for (c = 0; c < (int)(sizeof(gt) / sizeof(gt[0])); c++) {
			for (strict = 0; strict < 2; strict++) {
				if (!run(twotone_format_find(gt[c].fmt), gt[c].plan, gt[c].call, strict, 20.0, 0.0)) {
					printf("FAIL %s %s %s %s, 0.16 s of speech after the group call (%d reports)\n", gt[c].fmt, gt[c].plan, gt[c].call, strict ? "strict" : "any", num_got);
					failed++;
				}
			}
		}
	}
	follow_f = 1000.0;
	follow_sec = 2.0;
	follow = 0;

	/* the same tone twice: the group call (one long tone B) or the
	 * diagonal; the documents' examples: TLE-79 p.9 B465/255 (B = filter 5
	 * of group 2, 746.8 Hz), C111 (group 1 tone 1), Metro-Page 1244
	 * (group 2 tone 4, 707.3 Hz, 8 s); LBI-38653 p.6 Motorola group calls
	 * 07 (832.5 Hz) and 98 (496.8 Hz): GENERAL 277 and 488 */
	{
		static const struct {
			const char *fmt, *plan, *call;
			int diagonal, num;
			double a, b;
		} gc[] = {
			{ "qc2", "METRO", "1244", TWOTONE_DIAGONAL_PLAN, 1, 707.3, 0.0 },
			{ "qc2", "GENERAL", "277", TWOTONE_DIAGONAL_PLAN, 1, 832.5, 0.0 },
			{ "qc2", "GENERAL", "488", TWOTONE_DIAGONAL_PLAN, 1, 496.8, 0.0 },
			{ "qc2", "MET", "0111", TWOTONE_DIAGONAL_PLAN, 1, 1513.5, 0.0 },
			{ "qc2", "B", "255", TWOTONE_DIAGONAL_OFF, 1, 746.8, 0.0 },
			{ "nec-c", "C", "111", TWOTONE_DIAGONAL_OFF, 1, 349.0, 0.0 },
			{ "reach-slow", "REACH", "044", TWOTONE_DIAGONAL_PLAN, 1, 2437.0, 0.0 },
			/* the diagonal: Zetron's (first tone) */
			{ "qc2", "B", "111", TWOTONE_DIAGONAL_PLAN, 2, 569.1, 349.0 },
			{ "qc2", "METRO", "1244", TWOTONE_DIAGONAL_ON, 2, 979.9, 707.3 },
			{ "ge99", "GE", "055", TWOTONE_DIAGONAL_PLAN, 2, 742.5, 892.5 },
			/* other blocks: no group call (B465 is a page) */
			{ "qc2", "B", "465", TWOTONE_DIAGONAL_OFF, 2, 457.9, 746.8 },
		};
		static const struct {
			const char *fmt, *plan, *call;
		} none[] = {
			/* groups 10 and 11 have no diagonal */
			{ "qc2", "MET", "0111" }, { "qc2", "MET", "0177" },
		};

		for (c = 0; c < (int)(sizeof(gc) / sizeof(gc[0])); c++) {
			const struct twotone_format *fmt = twotone_format_find(gc[c].fmt);
			double t[4];
			int num;

			diagonal = gc[c].diagonal;
			num = twotone_tones(fmt, gc[c].plan, gc[c].call, diagonal, t);
			if (num != gc[c].num || fabs(t[0] - gc[c].a) > 0.05 || (num == 2 && fabs(t[1] - gc[c].b) > 0.05)) {
				printf("FAIL %s %s %s diagonal %d: %d tones %.1f %.1f (want %d, %.1f %.1f)\n", gc[c].fmt, gc[c].plan, gc[c].call, diagonal, num, t[0], t[1], gc[c].num, gc[c].a, gc[c].b);
				failed++;
				continue;
			}
			for (strict = 0; strict < 2; strict++) {
				for (s = 0; s < (int)(sizeof(snrs) / sizeof(snrs[0])); s++) {
					if (!run(fmt, gc[c].plan, gc[c].call, strict, snrs[s], (s & 1) ? 0.001 : -0.001)
					 || (num == 1 && !twotone_group_fits(fmt, got_len))) {
						printf("FAIL %s %s %s diagonal %d %s at %.0f dB (%d reports, %.2f s)\n", gc[c].fmt, gc[c].plan, gc[c].call, diagonal, strict ? "strict" : "any", snrs[s], num_got, got_len);
						failed++;
					}
				}
			}
		}
		/* with the diagonal on, group 10 has none: no such call */
		diagonal = TWOTONE_DIAGONAL_ON;
		for (c = 0; c < (int)(sizeof(none) / sizeof(none[0])); c++) {
			double t[4];

			if (twotone_tones(twotone_format_find("qc2"), none[c].plan, none[c].call, diagonal, t) >= 0) {
				printf("FAIL %s %s with the diagonal: a call\n", none[c].plan, none[c].call);
				failed++;
			}
		}
		diagonal = TWOTONE_DIAGONAL_PLAN;
		/* a group call is not taken for its tone alone at another length
		 * (3 s: a page's B whose A was cut off) */
		if (twotone_group_fits(twotone_format_find("qc2"), 3.0) || !twotone_group_fits(twotone_format_find("qc2"), 8.0)) {
			printf("FAIL group call length window\n");
			failed++;
		}
	}

	/* free tones: "A+B" or 5 digits per tone in 0.1 Hz; 280..3500 Hz, two
	 * at least 1.55 % apart; not in the subaudible format */
	{
		static const struct {
			const char *call;
			int num;
			double a, b;
		} ft[] = {
			{ "1006.5+1199", 2, 1006.5, 1199.0 }, { "1006511990", 2, 1006.5, 1199.0 },
			{ "349.0", 1, 349.0, 0.0 }, { "03490", 1, 349.0, 0.0 },
			{ "280+3500", 2, 280.0, 3500.0 },
			{ "1006.5+1010", -1, 0, 0 },	/* 0.35 % apart */
			{ "0250012000", -1, 0, 0 },	/* 250 Hz */
			{ "1006536000", -1, 0, 0 },	/* 3600 Hz */
			{ "1006.5+", -1, 0, 0 }, { "1006.5+1199+1300", -1, 0, 0 }, { "1006.5x", -1, 0, 0 },
		};
		double t[4];

		for (c = 0; c < (int)(sizeof(ft) / sizeof(ft[0])); c++) {
			int num = twotone_tones(twotone_format_find("qc2"), "B", ft[c].call, diagonal, t);

			if (num != ft[c].num || (num > 0 && fabs(t[0] - ft[c].a) > 0.01) || (num == 2 && fabs(t[1] - ft[c].b) > 0.01)) {
				printf("FAIL free tones '%s': %d tones (want %d)\n", ft[c].call, num, ft[c].num);
				failed++;
			}
		}
		if (twotone_tones(twotone_format_find("subaudible"), "Z", "1006.5+1199", diagonal, t) >= 0) {
			printf("FAIL free tones in the subaudible format\n");
			failed++;
		}
	}

	/* TLE-79's examples: Tbl 9 alternate pager B355 (p.10: 1500 Hz, filter
	 * 160 953.7 Hz); Fig. 4 (p.12), plans D/U: 0579, 0632, 1528, 1957, GE
	 * 6425; 0533 "a group call ... 8 seconds of tone 3 from tone group 5" */
	{
		static const struct {
			const char *plan, *call;
			int num;
			double a, b;
		} ex[] = {
			{ "B-ALT", "355", 2, 1500.0, 953.7 },
			{ "MP-DU", "0579", 2, 810.2, 903.2 }, { "MP-DU", "0632", 2, 669.9, 368.5 },
			{ "MP-DU", "1528", 2, 296.5, 1395.0 }, { "MP-DU", "1957", 2, 1285.8, 470.5 },
			{ "MP-DU", "6425", 2, 772.5, 907.5 }, { "MP-DU", "0533", 1, 651.9, 651.9 },
			{ "B-ALT", "356", -1, 0.0, 0.0 },
		};

		for (c = 0; c < (int)(sizeof(ex) / sizeof(ex[0])); c++) {
			double a = 0.0, b = 0.0;
			int num = twotone_call_tones(twotone_plan_find(ex[c].plan), ex[c].call, TWOTONE_DIAGONAL_PLAN, &a, &b);

			if (num != ex[c].num || (num > 0 && (fabs(a - ex[c].a) > 0.05 || fabs(b - ex[c].b) > 0.05))) {
				printf("FAIL %s %s: %d %.1f %.1f (want %d %.1f %.1f)\n", ex[c].plan, ex[c].call, num, a, b, ex[c].num, ex[c].a, ex[c].b);
				failed++;
			}
		}
	}

	/* the two documents agree: Tbl 9's tone B groups are those of the code
	 * type plans (Zetron 15P Tbls 7-4..7-6, = TLE-79 Tbl 4), Tbl 14's
	 * prefixes 0x and 1x the paired plans' blocks */
	{
		static const char *pairs[][3] = {
			{ "MP-BW", "B", "W" }, { "MP-CV", "C", "V" }, { "MP-DU", "D", "U" }, { "MP-ET", "E", "T" }, { "MP-FS", "F", "S" },
			{ "MP-GR", "G", "R" }, { "MP-HQ", "H", "Q" }, { "MP-JP", "J", "P" }, { "MP-KN", "K", "N" }, { "MP-LM", "L", "M" },
		};
		int p, h, x, y, bad = 0;

		for (p = 0; p < (int)(sizeof(pairs) / sizeof(pairs[0])); p++) {
			for (h = 0; h < 20; h++) {
				for (x = 0; x < 10; x++) {
					for (y = 0; y < 10; y++) {
						char mp[16], pl[16], alt[16], name[16];
						double a1 = 0, b1 = 0, a2 = 0, b2 = 0;
						int n1, n2;

						snprintf(mp, sizeof(mp), "%02d%d%d", h, x, y);
						snprintf(pl, sizeof(pl), "%d%d%d", h % 10, x, y);
						n1 = twotone_call_tones(twotone_plan_find(pairs[p][0]), mp, TWOTONE_DIAGONAL_ON, &a1, &b1);
						n2 = twotone_call_tones(twotone_plan_find(pairs[p][1 + h / 10]), pl, TWOTONE_DIAGONAL_ON, &a2, &b2);
						if (n1 != n2 || a1 != a2 || b1 != b2)
							bad++;
						/* the alternate plans (first plan of each pair and
						 * the second: all 20 columns) */
						if (h >= 10 || x != y || h == 0)
							continue;
						snprintf(name, sizeof(name), "%s-ALT", pairs[p][1 + (x & 1)]);
						snprintf(alt, sizeof(alt), "%d%d%d", h, y, y);
						snprintf(pl, sizeof(pl), "%d%d%d", h, (y + 1) % 10, y);
						n1 = twotone_call_tones(twotone_plan_find(name), alt, TWOTONE_DIAGONAL_ON, &a1, &b1);
						n2 = twotone_call_tones(twotone_plan_find(pairs[p][1 + (x & 1)]), pl, TWOTONE_DIAGONAL_ON, &a2, &b2);
						if (n1 != 2 || n2 != 2 || b1 != b2)
							bad++;
					}
				}
			}
		}
		if (bad) {
			printf("FAIL TLE-79 Tbls 9, 14 and the code type plans differ in %d calls\n", bad);
			failed++;
		}
	}

	/* subaudible (TLE-79 Tbls 6, 7; Metro-Page prefixes 71-79): pages under
	 * voice, with -Y only (not strict: beside the other sets every CTCSS
	 * tone would be a long tone); AZ 404 and MP-BW 7404 are 67.0 + 69.3 Hz,
	 * the closest tones (2.3 Hz apart) */
	{
		static const struct {
			const char *plan, *call;
			double a, b;
		} sc[] = {
			{ "AZ", "404", 67.0, 69.3 }, { "Z", "290", 151.4, 67.0 }, { "Z", "123", 192.8, 131.8 },
			{ "AZ", "617", 100.0, 114.8 }, { "MP-BW", "7404", 67.0, 69.3 }, { "MP-DU", "7613", 100.0, 131.8 },
		};
		const struct twotone_format *fmt = twotone_format_find("subaudible");
		int bad = 0;

		for (c = 0; c < (int)(sizeof(sc) / sizeof(sc[0])); c++) {
			double t[4];

			if (twotone_tones(fmt, sc[c].plan, sc[c].call, TWOTONE_DIAGONAL_PLAN, t) != 2 || fabs(t[0] - sc[c].a) > 0.05 || fabs(t[1] - sc[c].b) > 0.05) {
				printf("FAIL subaudible %s %s: tones %.1f %.1f\n", sc[c].plan, sc[c].call, t[0], t[1]);
				bad++;
				continue;
			}
			for (s = 0; s < (int)(sizeof(snrs) / sizeof(snrs[0])); s++) {
				if (!run(fmt, sc[c].plan, sc[c].call, 0, snrs[s], (s & 1) ? 0.001 : -0.001)) {
					printf("FAIL subaudible %s %s under voice at %.0f dB (%d reports)\n", sc[c].plan, sc[c].call, snrs[s], num_got);
					bad++;
				}
			}
		}
		/* the subaudible format sends subaudible calls only, the others
		 * none */
		{
			static const char *mix[][3] = {
				{ "qc2", "Z", "123" }, { "qc2", "MP-DU", "7613" }, { "qc2-tone", "AZ", "404" },
				{ "subaudible", "B", "542" }, { "subaudible", "MP-DU", "0579" }, { "subaudible", "REACH", "044" },
			};
			double t[4];

			for (c = 0; c < (int)(sizeof(mix) / sizeof(mix[0])); c++) {
				if (twotone_tones(twotone_format_find(mix[c][0]), mix[c][1], mix[c][2], TWOTONE_DIAGONAL_PLAN, t) >= 0) {
					printf("FAIL %s %s %s: a call of the other band\n", mix[c][0], mix[c][1], mix[c][2]);
					bad++;
				}
			}
		}
		/* voice and noise alone, 3 x 40 s: no page */
		{
			static float spl[MAX_SAMPLES];
			static twotone_rx_t rx;
			static double vf[200], vp[200];
			int k, i, v;

			num_got = 0;
			twotone_rx_init(&rx, 0, report, NULL);
			twotone_rx_set_subaudible(&rx);
			for (k = 0; k < 3; k++) {
				for (v = 0; v < 200; v++) {
					vf[v] = 300.0 + 2700.0 * uniform();
					vp[v] = 2.0 * M_PI * uniform();
				}
				for (i = 0; i < MAX_SAMPLES; i++) {
					double x = 0.0;

					for (v = 0; v < 200; v++)
						x += sin(2.0 * M_PI * vf[v] * i / TONE_RATE + vp[v]);
					spl[i] = 0.167 * x / 10.0 + 0.05 * gauss();
				}
				twotone_rx_process(&rx, spl, MAX_SAMPLES);
			}
			if (num_got) {
				printf("FAIL subaudible: %d reports from 120 s of voice and noise\n", num_got);
				bad++;
			}
		}
		failed += bad;
	}

	/* noise only (120 s): no page */
	for (strict = 0; strict < 2; strict++) {
		static float spl[MAX_SAMPLES];
		static twotone_rx_t rx;
		int k, i;

		num_got = 0;
		twotone_rx_init(&rx, strict, report, NULL);
		for (k = 0; k < 3; k++) {
			for (i = 0; i < MAX_SAMPLES; i++)
				spl[i] = 0.3 * gauss();
			twotone_rx_process(&rx, spl, MAX_SAMPLES);
		}
		if (num_got) {
			printf("FAIL %d pages from 120 s of noise (%s)\n", num_got, strict ? "strict" : "any");
			failed++;
		}
	}

	if (failed) {
		printf("%d failed\n", failed);
		return 1;
	}
	printf("all passed\n");
	return 0;
}
