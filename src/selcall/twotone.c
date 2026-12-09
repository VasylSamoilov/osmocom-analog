/* Selective calling: two-tone sequential paging (Quick Call II, GE Type 99,
 * NEC, Reach, Plectron), Quick Call I (2+2) and single tones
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

/* A two-tone page is tone A, then tone B; the pager opens when it hears
 * its A followed by its B. A 1000-call code plan maps the hundreds digit of
 * a 3-digit pager number to a first and a second tone group; the tens digit
 * picks tone A in the first group, the units digit tone B in the second.
 * Sources:
 *   Zetron Model 15P manual (Z15P): Tables 7-1, 7-2 (tone groups), 7-3
 *     (timing), 7-4..7-6 (code plans), 7-10..7-13 (Reach)
 *   Zetron Model 25 manual (Z25) p. 8-4 (Reach), 8-6 (Quick Call I)
 *   GE LBI-38653 Tables 3, 4 and p. 5 (Type 99 groups, plan, timing)
 *   Midian "Tone signaling charts" pp. 1-6 (cross-check; Plectron: the only
 *     source, secondary)
 * No source gives a decoder's frequency window: tones of a page last
 * 0.2..3 s, their frequency is measured to a fraction of a Hz, and the
 * closest tones of the tables are 0.7 % apart (Motorola 1/1 349.0 Hz and
 * series Z 346.7 Hz): TWOTONE_ACCEPT is used (program's choice). */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <math.h>
#include "../libfft/fft.h"
#include "tone.h"
#include "twotone.h"

#define TWOTONE_ACCEPT		0.003	/* a measured tone matches a table tone within +-0.3 % */
#define TWOTONE_LOW_BIN		(250 * TWOTONE_RX_WINDOW / TONE_RATE)
#define TWOTONE_HIGH_BIN	(3800 * TWOTONE_RX_WINDOW / TONE_RATE)

const struct twotone_format twotone_formats[] = {
	{ "qc2", "Motorola Quick Call II / GE standard, tone and voice", 1.0, 0.0, 3.0, 8.0, 0, "Z15P Tbl 7-3; LBI-38653 p.5 (A 1.0 s, B 3.0 s)" },
	{ "qc2-tone", "Motorola Quick Call II, tone only", 0.4, 0.0, 0.8, 8.0, 0, "Z15P Tbl 7-3" },
	{ "qc2-bs", "Motorola Quick Call II, tone only, battery save", 2.7, 0.0, 0.8, 0.0, 0, "Midian p.6 (secondary)" },
	{ "ge99", "GE Type 99", 1.0, 0.0, 3.0, 8.0, 0, "LBI-38653 p.5 (1.0 s +-20 %, 3.0 s); group call Z15P Tbl 7-3" },
	{ "nec-a", "NEC A", 1.0, 0.3, 3.0, 6.0, 0, "Z15P Tbl 7-3 (Midian: gap 0.25 s)" },
	{ "nec-b", "NEC B", 1.0, 0.0, 3.0, 6.0, 0, "Z15P Tbl 7-3" },
	{ "nec-c", "NEC C", 1.0, 0.0, 1.0, 4.0, 0, "Z15P Tbl 7-3" },
	{ "nec-m", "NEC M", 0.4, 0.0, 0.8, 4.0, 0, "Z15P Tbl 7-3" },
	{ "nec-l", "NEC L", 0.5, 0.0, 0.5, 3.0, 0, "Z15P Tbl 7-3" },
	{ "nec-d", "NEC D", 0.4, 0.0, 0.4, 3.0, 0, "Z15P Tbl 7-3" },
	{ "reach-fast", "Reach fast", 0.2, 0.0, 0.2, 1.4, 0, "Z15P Tbl 7-13 (Midian: 150 ms, gap 25 ms)" },
	{ "reach-slow", "Reach slow", 2.0, 0.0, 0.7, 4.5, 0, "Z15P Tbl 7-13" },
	{ "plectron-fast", "Plectron fast duotone", 0.75, 0.0, 0.25, 3.0, 0, "Midian p.6 (secondary; single tone 3 s)" },
	{ "plectron-slow", "Plectron slow duotone", 3.0, 0.0, 0.25, 3.0, 0, "Midian p.6 (secondary)" },
	{ "qc1", "Motorola Quick Call I (2+2, two tones at once)", 1.25, 0.0, 1.0, 5.0, 1, "Z25 p.8-6 (typical; Midian: 1 s, 200 ms, 1 s)" },
};
const int twotone_num_formats = sizeof(twotone_formats) / sizeof(twotone_formats[0]);

/* Z15P Tables 7-1, 7-2; GE groups as LBI-38653 Table 4; Quick Call I
 * series Z25 p.8-6 (tones 0-9, A, B; Midian: Z tone 7 716.7) */
const struct twotone_group twotone_groups[] = {
	{ "1", { 330.5, 349.0, 368.5, 389.0, 410.8, 433.7, 457.9, 483.5, 510.5, 539.0 }, 569.1 },
	{ "2", { 569.1, 600.9, 634.5, 669.9, 707.3, 746.8, 788.5, 832.5, 879.0, 928.1 }, 979.9 },
	{ "3", { 1092.4, 288.5, 296.5, 304.7, 313.0, 953.7, 979.9, 1006.9, 1034.7, 1063.2 }, 569.1 },
	{ "4", { 321.7, 339.6, 358.6, 378.6, 399.8, 422.1, 445.7, 470.5, 496.8, 524.6 }, 569.1 },
	{ "5", { 553.9, 584.8, 617.4, 651.9, 688.3, 726.8, 767.4, 810.2, 855.5, 903.2 }, 979.9 },
	{ "6", { 1122.5, 1153.4, 1185.2, 1217.8, 1251.4, 1285.8, 1321.2, 1357.6, 1395.0, 1433.4 }, 979.9 },
	{ "10", { 1472.9, 1513.5, 1555.2, 1598.0, 1642.0, 1687.2, 1733.7, 1781.5, 1830.5, 1881.0 }, 0.0 },
	{ "11", { 1930.2, 1989.0, 2043.8, 2094.5, 2155.6, 2212.2, 2271.7, 2334.6, 2401.0, 2468.2 }, 0.0 },
	{ "A", { 358.9, 398.1, 441.6, 489.8, 543.3, 602.6, 668.3, 741.3, 822.2, 912.0, 1011.6, 1122.1 }, 979.9 },
	{ "B", { 371.5, 412.1, 457.1, 507.0, 562.3, 623.7, 691.8, 767.4, 851.1, 944.1, 1047.1, 1161.4 }, 979.9 },
	{ "Z", { 346.7, 384.6, 426.6, 473.2, 524.8, 582.1, 645.7, 716.1, 794.3, 881.0, 977.2, 1084.0 }, 979.9 },
	{ "GA", { 682.5, 592.5, 757.5, 802.5, 847.5, 892.5, 937.5, 547.5, 727.5, 637.5 }, 742.5 },
	{ "GB", { 652.5, 607.5, 787.5, 832.5, 877.5, 922.5, 967.5, 517.5, 562.5, 697.5 }, 742.5 },
	{ "GC", { 667.5, 712.5, 772.5, 817.5, 862.5, 907.5, 952.5, 532.5, 577.5, 622.5 }, 742.5 },
	/* Zetron's Reach groups Z1-Z5 (Z15P Tbl 7-11) */
	{ "R1", { 1980.0, 2704.0, 2612.0, 2523.0, 2437.0, 2354.0, 2274.0, 2196.0, 2121.0, 2049.0 }, 0.0 },
	{ "R2", { 1177.0, 1608.0, 1553.0, 1500.0, 1449.0, 1400.0, 1352.0, 1306.0, 1261.0, 1219.0 }, 0.0 },
	{ "R3", { 1400.0, 1912.0, 1847.0, 1784.0, 1723.0, 1664.0, 1608.0, 1553.0, 1500.0, 1449.0 }, 0.0 },
	{ "R4", { 832.0, 1137.0, 1098.0, 1061.0, 1025.0, 990.0, 956.0, 923.0, 892.0, 862.0 }, 0.0 },
	{ "R5", { 588.0, 804.0, 776.0, 750.0, 725.0, 700.0, 676.0, 653.0, 631.0, 609.0 }, 0.0 },
};
const int twotone_num_groups = sizeof(twotone_groups) / sizeof(twotone_groups[0]);

#define P(a, b)	{ a, b }
#define NA	{ NULL, NULL }
/* Z15P Tables 7-4..7-6 (Motorola 1000-call plans B..W, Y, MT), LBI-38653
 * Table 3 (GE Type 99), Z15P Table 7-12 (Reach) */
const struct twotone_plan twotone_plans[] = {
	{ "B", { P("2","4"), P("1","1"), P("2","2"), P("3","3"), P("1","2"), P("1","3"), P("2","1"), P("3","1"), P("2","3"), P("3","2") }, "Z15P Tbl 7-4" },
	{ "C", { NA, P("1","1"), P("2","2"), P("1","2"), P("4","4"), P("1","4"), P("2","1"), P("4","1"), P("2","4"), P("4","2") }, "Z15P Tbl 7-4" },
	{ "D", { NA, P("1","1"), P("2","2"), P("1","2"), P("1","5"), P("5","5"), P("2","1"), P("5","1"), P("2","5"), P("5","2") }, "Z15P Tbl 7-4" },
	{ "E", { NA, P("1","1"), P("2","2"), P("1","2"), P("2","1"), P("1","6"), P("6","6"), P("6","1"), P("2","6"), P("6","2") }, "Z15P Tbl 7-4" },
	{ "F", { NA, P("1","1"), P("1","3"), P("3","3"), P("4","4"), P("3","1"), P("1","4"), P("4","1"), P("3","4"), P("4","3") }, "Z15P Tbl 7-4" },
	{ "G", { NA, P("1","1"), P("1","3"), P("3","3"), P("3","1"), P("5","5"), P("1","5"), P("5","1"), P("3","5"), P("5","3") }, "Z15P Tbl 7-4" },
	{ "H", { NA, P("1","1"), P("1","3"), P("3","3"), P("3","1"), P("1","6"), P("6","6"), P("6","1"), P("3","6"), P("6","3") }, "Z15P Tbl 7-4" },
	{ "J", { NA, P("1","1"), P("1","4"), P("4","1"), P("4","4"), P("5","5"), P("1","5"), P("4","5"), P("5","4"), P("5","1") }, "Z15P Tbl 7-5" },
	{ "K", { NA, P("1","1"), P("1","4"), P("4","1"), P("4","4"), P("1","6"), P("6","6"), P("6","1"), P("4","6"), P("6","4") }, "Z15P Tbl 7-5" },
	{ "L", { NA, P("1","1"), P("1","5"), P("5","1"), P("1","6"), P("5","5"), P("6","6"), P("6","1"), P("5","6"), P("6","5") }, "Z15P Tbl 7-5" },
	{ "M", { P("4","2"), P("2","3"), P("2","2"), P("3","3"), P("4","4"), P("3","2"), P("2","4"), P("4","2"), P("3","4"), P("4","3") }, "Z15P Tbl 7-5" },
	{ "N", { P("4","2"), P("2","3"), P("2","2"), P("3","3"), P("3","2"), P("5","5"), P("2","5"), P("5","2"), P("3","5"), P("5","3") }, "Z15P Tbl 7-5" },
	{ "P", { P("4","2"), P("2","3"), P("2","2"), P("3","3"), P("3","2"), P("2","6"), P("6","6"), P("6","2"), P("3","6"), P("6","3") }, "Z15P Tbl 7-5" },
	{ "Q", { P("4","2"), P("2","4"), P("2","2"), P("4","2"), P("4","4"), P("5","5"), P("2","5"), P("4","5"), P("5","4"), P("5","2") }, "Z15P Tbl 7-6" },
	{ "R", { P("4","2"), P("2","4"), P("2","2"), P("4","2"), P("4","4"), P("2","6"), P("6","6"), P("6","2"), P("4","6"), P("6","4") }, "Z15P Tbl 7-6" },
	{ "S", { P("4","2"), P("2","5"), P("2","2"), P("5","2"), P("2","6"), P("5","5"), P("6","6"), P("6","2"), P("5","6"), P("6","5") }, "Z15P Tbl 7-6" },
	{ "T", { P("4","2"), P("3","4"), P("4","3"), P("3","3"), P("4","4"), P("5","5"), P("3","5"), P("4","5"), P("5","4"), P("5","3") }, "Z15P Tbl 7-6" },
	{ "U", { P("4","2"), P("3","4"), P("4","3"), P("3","3"), P("4","4"), P("3","6"), P("6","6"), P("6","3"), P("4","6"), P("6","4") }, "Z15P Tbl 7-6" },
	{ "V", { P("4","2"), P("3","5"), P("5","3"), P("3","3"), P("3","6"), P("5","5"), P("6","6"), P("6","3"), P("5","6"), P("6","5") }, "Z15P Tbl 7-6" },
	{ "W", { P("4","2"), P("4","6"), P("6","4"), P("5","6"), P("4","4"), P("5","5"), P("6","6"), P("4","5"), P("5","4"), P("6","5") }, "Z15P Tbl 7-6" },
	{ "Y", { NA, P("A","A"), P("B","B"), P("Z","Z"), P("A","B"), P("A","Z"), P("B","A"), P("Z","A"), P("B","Z"), P("Z","B") }, "Z15P Tbl 7-6" },
	{ "MT", { P("4","2"), P("1","1"), P("2","2"), P("1","2"), P("4","4"), P("5","5"), P("2","1"), P("4","5"), P("5","4"), P("2","4") }, "Z15P Tbl 7-6" },
	{ "GE", { P("GA","GA"), P("GB","GA"), P("GB","GB"), P("GA","GB"), P("GC","GC"), P("GC","GA"), P("GC","GB"), P("GA","GC"), P("GB","GC"), NA }, "LBI-38653 Tbl 3" },
	{ "REACH", { P("R5","R3"), P("R1","R2"), P("R2","R1"), P("R3","R4"), P("R4","R3"), P("R1","R4"), P("R4","R1"), P("R1","R5"), P("R5","R1"), P("R3","R5") }, "Z15P Tbl 7-12 (x and y swap in every second block, Z25 p.8-4)" },
};
const int twotone_num_plans = sizeof(twotone_plans) / sizeof(twotone_plans[0]);

static const struct twotone_group *group_find(const char *name)
{
	int i;

	for (i = 0; i < twotone_num_groups; i++) {
		if (!strcmp(twotone_groups[i].name, name))
			return &twotone_groups[i];
	}
	return NULL;
}

const struct twotone_format *twotone_format_find(const char *name)
{
	int i;

	for (i = 0; i < twotone_num_formats; i++) {
		if (!strcasecmp(twotone_formats[i].name, name))
			return &twotone_formats[i];
	}
	return NULL;
}

const struct twotone_plan *twotone_plan_find(const char *name)
{
	int i;

	for (i = 0; i < twotone_num_plans; i++) {
		if (!strcasecmp(twotone_plans[i].name, name))
			return &twotone_plans[i];
	}
	return NULL;
}

void twotone_list(void)
{
	int i, k;

	printf("Two-tone formats (-Y):\n");
	for (i = 0; i < twotone_num_formats; i++) {
		const struct twotone_format *f = &twotone_formats[i];

		printf("  %-14s %s: %.2f s, gap %.2f s, %.2f s; group call %.1f s. Source: %s\n", f->name, f->title, f->first, f->gap, f->second, f->group, f->source);
	}
	printf("Code plans (--code-plan; a call is 3 digits: plan B 542 = groups of block 5, A tone 4, B tone 2):\n  ");
	for (i = 0; i < twotone_num_plans; i++)
		printf("%s ", twotone_plans[i].name);
	printf("\nTone groups:\n");
	for (i = 0; i < twotone_num_groups; i++) {
		printf("  %-3s", twotone_groups[i].name);
		for (k = 0; k < 12 && twotone_groups[i].tone[k] > 0.0; k++)
			printf(" %.1f", twotone_groups[i].tone[k]);
		if (twotone_groups[i].diagonal > 0.0)
			printf("  diagonal %.1f", twotone_groups[i].diagonal);
		printf("\n");
	}
}

int twotone_call_tones(const struct twotone_plan *plan, const char *call, double *a, double *b)
{
	const struct twotone_group *g1, *g2;
	int h, x, y;

	if (strlen(call) != 3 || strspn(call, "0123456789") != 3)
		return -1;
	h = call[0] - '0';
	x = call[1] - '0';
	y = call[2] - '0';
	if (!plan->block[h][0])
		return -1;
	/* Reach: x and y swap in every second block (2yx, 4yx ...) */
	if (!strcmp(plan->name, "REACH") && !(h & 1)) {
		int t = x;

		x = y;
		y = t;
	}
	g1 = group_find(plan->block[h][0]);
	g2 = group_find(plan->block[h][1]);
	if (!g1 || !g2)
		return -1;
	*a = g1->tone[x];
	*b = g2->tone[y];
	/* the same tone twice: the first group's diagonal first (program's
	 * choice of Z15P's "first or second tone" placement) */
	if (fabs(*a - *b) < 0.05) {
		if (g1->diagonal <= 0.0)
			return -1;
		*a = g1->diagonal;
	}
	return 0;
}

int twotone_tones(const struct twotone_format *fmt, const char *plan_name, const char *call, double *tone)
{
	static const char digits[] = "0123456789AB";

	if (fmt->pairs) {
		/* Quick Call I: 4 tones of a series (0-9, A, B; Z25 p.3-5 "bnnnn"),
		 * two at once; the same pair twice is the group call: one long
		 * pair (Z25 p.8-6) */
		const struct twotone_group *s = group_find(plan_name);
		int i;

		if (!s || s->tone[11] <= 0.0 || strlen(call) != 4)
			return -1;
		for (i = 0; i < 4; i++) {
			const char *p = strchr(digits, toupper((unsigned char)call[i]));

			if (!call[i] || !p)
				return -1;
			tone[i] = s->tone[p - digits];
		}
		if (tone[0] == tone[1] || tone[2] == tone[3])
			return -1;
		if (tone[0] == tone[2] && tone[1] == tone[3])
			return 2;
		return 4;
	} else {
		const struct twotone_plan *plan = twotone_plan_find(plan_name);

		if (!plan)
			return -1;
		/* Reach: 000, 011 .. 099 are the group calls, one long tone of
		 * group Z1 (Z15P p.7-13) */
		if (!strcmp(plan->name, "REACH") && strlen(call) == 3 && call[0] == '0' && call[1] == call[2] && isdigit((unsigned char)call[1])) {
			tone[0] = group_find("R1")->tone[call[1] - '0'];
			return 1;
		}
		if (twotone_call_tones(plan, call, &tone[0], &tone[1]) < 0)
			return -1;
		return 2;
	}
}

int twotone_match(double measured, double table)
{
	return fabs(measured / table - 1.0) <= TWOTONE_ACCEPT;
}

/* ---- RX ---- */

/* Any tone is measured (one FFT per step, the frequency from the phase
 * advance of its bin), then looked up in the tables: Plectron and custom
 * pages (tones of no plan) are reported by their frequencies. */
int twotone_rx_init(twotone_rx_t *rx, int strict, void (*report)(void *priv, const char *text, int pairs, const double *tone, int num), void *priv)
{
	int i;

	memset(rx, 0, sizeof(*rx));
	rx->strict = strict;
	rx->report = report;
	rx->priv = priv;
	for (i = 0; i < TWOTONE_RX_WINDOW; i++)
		rx->win[i] = 0.5 - 0.5 * cos(2.0 * M_PI * (i + 0.5) / TWOTONE_RX_WINDOW);
	return 0;
}

/* what a measured tone is in the tables: "group 1 tone 4", and the plans'
 * calls of a pair; text appended */
static int tone_index(const struct twotone_group *g, double f)
{
	int k;

	for (k = 0; k < 12 && g->tone[k] > 0.0; k++) {
		if (fabs(f / g->tone[k] - 1.0) <= TWOTONE_ACCEPT)
			return k;
	}
	return -1;
}

static int plans_of(double a, double b, char *text, size_t size)
{
	int p, h, n = 0, more = 0;
	size_t len = strlen(text);

	for (p = 0; p < twotone_num_plans; p++) {
		const struct twotone_plan *plan = &twotone_plans[p];

		for (h = 0; h < 10; h++) {
			const struct twotone_group *g1, *g2;
			int x, y, d;

			if (!plan->block[h][0])
				continue;
			g1 = group_find(plan->block[h][0]);
			g2 = group_find(plan->block[h][1]);
			y = tone_index(g2, b);
			if (y < 0 || y > 9)
				continue;
			x = tone_index(g1, a);
			/* the diagonal stands for the same tone twice: only where
			 * both tones are of the same group */
			d = (g1 == g2 && g1->diagonal > 0.0 && fabs(a / g1->diagonal - 1.0) <= TWOTONE_ACCEPT);
			if (d)
				x = y;
			else if (x < 0 || x > 9 || (g1 == g2 && x == y))
				continue;
			if (n == 6) {
				more++;
				continue;
			}
			if (!strcmp(plan->name, "REACH") && !(h & 1))
				len += snprintf(text + len, size - len, "%s %s%d%d%d", n ? "," : "", plan->name, h, y, x);
			else
				len += snprintf(text + len, size - len, "%s %s%d%d%d", n ? "," : "", plan->name, h, x, y);
			n++;
		}
	}
	if (more)
		snprintf(text + len, size - len, " and %d more", more);
	if (!n)
		snprintf(text + len, size - len, " no plan's call");
	return n + more;
}

/* Plectron's tones (Midian p. 4, secondary: "Plectron does not employ code
 * groups - random selection only"); many US fire pages use them */
static const double plectron_tones[] = { 282.2, 294.7, 307.8, 321.4, 335.6, 350.5, 366.0, 382.3, 399.2, 416.9, 435.3, 454.6, 474.8, 495.8, 517.8, 540.7, 564.7, 589.7, 615.8, 643.0, 672.0, 701.0, 732.0, 765.0, 799.0, 834.0, 871.0, 910.0, 950.0, 992.0, 1036.0, 1082.0, 1130.0, 1180.0, 1232.0, 1287.0, 1344.0, 1403.0, 1465.0, 1530.0, 1598.0, 1669.0, 1743.0, 1820.0, 1901.0, 1985.0, 2073.0, 2164.0, 2260.0, 2361.0, 2465.0, 2575.0, 2688.0, 2807.0, 2932.0, 3062.0, 3197.0, 3339.0, 3487.0 };

static int plectron_tone(double f)
{
	int i;

	for (i = 0; i < (int)(sizeof(plectron_tones) / sizeof(plectron_tones[0])); i++) {
		if (twotone_match(f, plectron_tones[i]))
			return 1;
	}
	return 0;
}

/* a tone of the tables (any group, a diagonal, Plectron's) */
static int table_tone(double f)
{
	int i;

	if (plectron_tone(f))
		return 1;
	for (i = 0; i < twotone_num_groups; i++) {
		if (tone_index(&twotone_groups[i], f) >= 0)
			return 1;
		if (twotone_groups[i].diagonal > 0.0 && twotone_match(f, twotone_groups[i].diagonal))
			return 1;
	}
	return 0;
}

/* the timing formats a page fits (within 25 %: GE gives +-20 % for tone A) */
static int formats_of(double l1, double l2, int pairs, char *text, size_t size)
{
	int i, n = 0;
	size_t len = strlen(text);

	for (i = 0; i < twotone_num_formats; i++) {
		const struct twotone_format *f = &twotone_formats[i];

		if (f->pairs != pairs)
			continue;
		if (fabs(l1 / f->first - 1.0) > 0.25 || fabs(l2 / f->second - 1.0) > 0.25)
			continue;
		len += snprintf(text + len, size - len, "%s%s", n ? ", " : " (", f->name);
		n++;
	}
	if (n)
		snprintf(text + len, size - len, ")");
	return n;
}

/* A page ended. Strict (no two-tone format chosen, beside the other sets):
 * only a call of a plan in a format's timing, a long tone of the tables, a
 * Quick Call I call; else every page by its tones (Plectron, custom). */
static void page_end(twotone_rx_t *rx)
{
	char text[512];
	double tone[4];

	if (rx->pg_n == 2 && rx->pg_f2[0] == 0.0 && rx->pg_f2[1] == 0.0) {
		int nf, np;

		snprintf(text, sizeof(text), "two-tone page %.1f Hz %.2f s + %.1f Hz %.2f s", rx->pg_f1[0], rx->pg_len[0], rx->pg_f1[1], rx->pg_len[1]);
		nf = formats_of(rx->pg_len[0], rx->pg_len[1], 0, text, sizeof(text));
		strncat(text, ":", sizeof(text) - strlen(text) - 1);
		np = plans_of(rx->pg_f1[0], rx->pg_f1[1], text, sizeof(text));
		if (plectron_tone(rx->pg_f1[0]) && plectron_tone(rx->pg_f1[1])) {
			strncat(text, "; Plectron tones", sizeof(text) - strlen(text) - 1);
			np++;
		}
		/* beside the other sets: two long tones (real pages use tones of
		 * no table read and other lengths, e.g. B 2 s), or short ones that
		 * are a table's call in a format's timing (alert beeps after a
		 * page are short tone pairs too) */
		/* (and on real recordings siren steps, each pair with a 0.16 s
		 * tone, drifting tones with B 1.0 and 1.26 s; real pages' B
		 * 2..3 s; the shortest formats' tones 0.2 and 0.25 s read 0.22..0.28 s,
		 * less when another tone follows at once) */
		if (!rx->strict || (rx->pg_len[0] >= 0.75 && rx->pg_len[1] >= 1.5) || (nf && np && rx->pg_len[0] >= 0.18 && rx->pg_len[1] >= 0.18))
			rx->report(rx->priv, text, 0, rx->pg_f1, 2);
	} else if (rx->pg_n == 2 && rx->pg_f2[0] > 0.0 && rx->pg_f2[1] > 0.0) {
		const struct twotone_group *s;
		int i, nf, ns = 0;

		snprintf(text, sizeof(text), "Quick Call I page %.1f+%.1f Hz %.2f s, %.1f+%.1f Hz %.2f s", rx->pg_f1[0], rx->pg_f2[0], rx->pg_len[0], rx->pg_f1[1], rx->pg_f2[1], rx->pg_len[1]);
		nf = formats_of(rx->pg_len[0], rx->pg_len[1], 1, text, sizeof(text));
		/* the series whose tones all four are */
		for (i = 0; i < twotone_num_groups; i++) {
			int a, b, c, d;
			static const char digits[] = "0123456789AB";

			s = &twotone_groups[i];
			if (strcmp(s->name, "A") && strcmp(s->name, "B") && strcmp(s->name, "Z"))
				continue;
			a = tone_index(s, rx->pg_f1[0]);
			b = tone_index(s, rx->pg_f2[0]);
			c = tone_index(s, rx->pg_f1[1]);
			d = tone_index(s, rx->pg_f2[1]);
			if (a >= 0 && b >= 0 && c >= 0 && d >= 0) {
				size_t len = strlen(text);

				/* a pair's two tones sound at once: their order is
				 * not heard (call 90AB and 09AB are the same) */
				snprintf(text + len, sizeof(text) - len, ": series %s, tones %c+%c, %c+%c", s->name, digits[a], digits[b], digits[c], digits[d]);
				ns++;
			}
		}
		tone[0] = rx->pg_f1[0];
		tone[1] = rx->pg_f2[0];
		tone[2] = rx->pg_f1[1];
		tone[3] = rx->pg_f2[1];
		if (!rx->strict || (nf && ns))
			rx->report(rx->priv, text, 1, tone, 4);
	} else if (rx->pg_n == 1 && rx->pg_f2[0] == 0.0 && fabs(rx->pg_f1[0] - 1750.0) <= 25.0) {
		/* the repeater access tone (IARU Region 1 VHF Managers Handbook
		 * FM.24; +-25 Hz: ENOTES, secondary), of any length (real
		 * recordings: 0.35..1.9 s, one 0.8 % low) */
		snprintf(text, sizeof(text), "tone burst %.1f Hz %.2f s (1750 Hz repeater access)", rx->pg_f1[0], rx->pg_len[0]);
		rx->report(rx->priv, text, 0, rx->pg_f1, 1);
	} else if (rx->pg_n == 1 && rx->pg_len[0] >= 1.2) {
		/* group calls (Z15P Tbl 7-3: one long tone), single-tone pages;
		 * beside the other sets 2.5 s at least (real group calls 3..8 s;
		 * Morse and courtesy tones of 1.4..2.1 s are often within 0.3 %
		 * of one of the ~200 table tones) */
		tone[0] = rx->pg_f1[0];
		tone[1] = rx->pg_f2[0];
		if (rx->pg_f2[0] > 0.0) {
			int i, ns = 0;

			for (i = 0; i < twotone_num_groups; i++) {
				const struct twotone_group *s = &twotone_groups[i];

				if (s->tone[11] > 0.0 && tone_index(s, tone[0]) >= 0 && tone_index(s, tone[1]) >= 0)
					ns++;
			}
			snprintf(text, sizeof(text), "long tone pair %.1f+%.1f Hz %.2f s", rx->pg_f1[0], rx->pg_f2[0], rx->pg_len[0]);
			if (!rx->strict || ns)
				rx->report(rx->priv, text, 1, tone, 2);
		} else {
			snprintf(text, sizeof(text), "long tone %.1f Hz %.2f s", rx->pg_f1[0], rx->pg_len[0]);
			if (!rx->strict || (rx->pg_len[0] >= 2.5 && table_tone(tone[0])))
				rx->report(rx->priv, text, 0, tone, 1);
		}
	}
	rx->pg_n = 0;
}

/* Two tones held and a third comes: when the two fit no format's timing
 * and the first is far shorter than the second (under 0.35 of it), it was
 * a blip before the page (real tape: 0.24 s, then A 1 s, B 3 s); the
 * second is the page's A. Two that fit a format are the page, whatever
 * follows (A 1 s, B 3 s, then speech: 0.33). */
static int drop_blip(twotone_rx_t *rx)
{
	int i;

	if (rx->pg_len[0] >= 0.35 * rx->pg_len[1])
		return 0;
	for (i = 0; i < twotone_num_formats; i++) {
		const struct twotone_format *f = &twotone_formats[i];

		if (f->pairs == (rx->pg_f2[0] > 0.0) && fabs(rx->pg_len[0] / f->first - 1.0) <= 0.25 && fabs(rx->pg_len[1] / f->second - 1.0) <= 0.25)
			return 0;
	}
	rx->pg_f1[0] = rx->pg_f1[1];
	rx->pg_f2[0] = rx->pg_f2[1];
	rx->pg_len[0] = rx->pg_len[1];
	rx->pg_n = 1;
	return 1;
}

/* a run of one tone (or two at once) ended */
static void run_end(twotone_rx_t *rx)
{
	/* a tone holds over half the window's weight while the window's centre
	 * is inside it: its steps are its length */
	double len = (double)rx->run_steps * TWOTONE_RX_HOP / TONE_RATE;

	if (rx->run_n == 0)
		return;
	/* the tone(s) of the run before, after a short break: one run */
	if (len >= 0.15 && rx->pg_n
	 && fabs(rx->run_sum1 / rx->run_n / rx->pg_f1[rx->pg_n - 1] - 1.0) < 0.01
	 && ((rx->run_f2 == 0.0 && rx->pg_f2[rx->pg_n - 1] == 0.0) || (rx->run_f2 > 0.0 && rx->pg_f2[rx->pg_n - 1] > 0.0 && fabs(rx->run_sum2 / rx->run_n / rx->pg_f2[rx->pg_n - 1] - 1.0) < 0.01))) {
		rx->pg_len[rx->pg_n - 1] += len;
		rx->gap_steps = 0;
		len = 0.0;
	}
	if (len >= 0.15) {
		/* a third tone: the page before is over (unless its first tone
		 * was a blip before the page) */
		if (rx->pg_n == 2 && !drop_blip(rx))
			page_end(rx);
		rx->pg_f1[rx->pg_n] = rx->run_sum1 / rx->run_n;
		rx->pg_f2[rx->pg_n] = (rx->run_f2 > 0.0) ? rx->run_sum2 / rx->run_n : 0.0;
		rx->pg_len[rx->pg_n] = len;
		rx->pg_n++;
		rx->gap_steps = 0;
	}
	rx->run_n = 0;
	rx->run_steps = 0;
	rx->run_f1 = rx->run_f2 = 0.0;
}

static void step(twotone_rx_t *rx)
{
	double x[TWOTONE_RX_WINDOW], y[TWOTONE_RX_WINDOW], p[TWOTONE_RX_WINDOW / 2], ph[TWOTONE_RX_WINDOW / 2];
	int k, i, a = -1, b = -1, n = TWOTONE_RX_WINDOW, valid = rx->last_valid;
	double total = 0.0, la = 0.0, lb = 0.0, f1 = 0.0, f2 = 0.0, fa, fb;

	for (i = 0; i < n; i++) {
		x[i] = rx->buf[(rx->pos + i) % n] * rx->win[i];
		y[i] = 0.0;
	}
	fft_process(1, TWOTONE_RX_M, x, y);
	p[0] = ph[0] = 0.0;
	for (k = 1; k < n / 2; k++) {
		p[k] = x[k] * x[k] + y[k] * y[k];
		ph[k] = atan2(y[k], x[k]);
		total += p[k];
	}
	/* the frequency of a bin's tone from its phase advance over one step */
#define BIN_FREQ(k) ({ \
	double d = ph[k] - rx->last_phase[k] - 2.0 * M_PI * (k) * TWOTONE_RX_HOP / n; \
	d -= 2.0 * M_PI * floor((d + M_PI) / (2.0 * M_PI)); \
	((k) + d * n / (2.0 * M_PI * TWOTONE_RX_HOP)) * TONE_RATE / n; })
	/* the strongest tone between 250 and 3800 Hz, its main lobe's part of
	 * the energy (a pure tone 1.0), then the strongest outside that lobe */
	for (k = TWOTONE_LOW_BIN; k <= TWOTONE_HIGH_BIN; k++) {
		if (a < 0 || p[k] > p[a])
			a = k;
	}
	for (k = TWOTONE_LOW_BIN; k <= TWOTONE_HIGH_BIN; k++) {
		if (abs(k - a) < 5)
			continue;
		if (b < 0 || p[k] > p[b])
			b = k;
	}
	if (total > 0.0) {
		for (k = a - 2; k <= a + 2; k++)
			la += p[k];
		for (k = b - 2; k <= b + 2; k++)
			lb += p[k];
		la /= total;
		lb /= total;
	}
	if (valid && la >= 0.25 && lb >= 0.25 && la + lb >= 0.7) {
		fa = BIN_FREQ(a);
		fb = BIN_FREQ(b);
		f1 = (fa < fb) ? fa : fb;
		f2 = (fa < fb) ? fb : fa;
	} else if (valid && la >= 0.5)
		f1 = BIN_FREQ(a);
#undef BIN_FREQ
	memcpy(rx->last_phase, ph, sizeof(ph));
	rx->last_valid = 1;

	/* the same tone(s) as the run in progress (1 %) */
	if (f1 > 0.0 && rx->run_n
	 && fabs(f1 / (rx->run_sum1 / rx->run_n) - 1.0) < 0.01
	 && ((f2 == 0.0 && rx->run_f2 == 0.0) || (f2 > 0.0 && rx->run_f2 > 0.0 && fabs(f2 / (rx->run_sum2 / rx->run_n) - 1.0) < 0.01))) {
		rx->run_sum1 += f1;
		rx->run_sum2 += f2;
		rx->run_n++;
		rx->run_steps++;
		/* a third tone (not the second one again): the page is over now,
		 * not when that tone ends (speech or an alert tone follows) */
		if (rx->pg_n == 2 && rx->run_steps == (int)ceil(0.15 * TONE_RATE / TWOTONE_RX_HOP)
		 && !(fabs(rx->run_sum1 / rx->run_n / rx->pg_f1[1] - 1.0) < 0.01 && (rx->run_f2 > 0.0) == (rx->pg_f2[1] > 0.0))
		 && !drop_blip(rx))
			page_end(rx);
	} else {
		run_end(rx);
		if (f1 > 0.0) {
			rx->run_f1 = f1;
			rx->run_f2 = f2;
			rx->run_sum1 = f1;
			rx->run_sum2 = f2;
			rx->run_n = 1;
			rx->run_steps = 1;
		}
	}
	/* 0.6 s without a tone of a page end the page: twice NEC A's gap
	 * (0.3 s), whose edges in noise come up to 0.1 s later and earlier;
	 * short tones as of speech do not count */
	if (rx->pg_n && rx->run_steps * (double)TWOTONE_RX_HOP / TONE_RATE < 0.15) {
		if (++rx->gap_steps * (double)TWOTONE_RX_HOP / TONE_RATE > 0.6)
			page_end(rx);
	} else
		rx->gap_steps = 0;
}

void twotone_rx_process(twotone_rx_t *rx, const float *samples, int length)
{
	int i;

	for (i = 0; i < length; i++) {
		rx->buf[rx->pos] = samples[i];
		rx->pos = (rx->pos + 1) % TWOTONE_RX_WINDOW;
		if (rx->fill < TWOTONE_RX_WINDOW)
			rx->fill++;
		if (++rx->hop_count == TWOTONE_RX_HOP) {
			rx->hop_count = 0;
			if (rx->fill == TWOTONE_RX_WINDOW)
				step(rx);
		}
	}
}
