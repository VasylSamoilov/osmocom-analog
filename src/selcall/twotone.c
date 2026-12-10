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
 *   Motorola TLE-79 "Paging Products Code Plan Guide" (1979) Tables 2-14
 *   Midian "Tone signaling charts" pp. 1-6 (cross-check; Plectron: the only
 *     source, secondary)
 * No source gives a decoder's frequency window: tones of a page last
 * 0.2..3 s, their frequency is measured to a fraction of a Hz, and the
 * closest tones of Motorola's groups are 0.7 % apart (1/1 349.0 Hz and
 * series Z 346.7 Hz): TWOTONE_ACCEPT is used (program's choice). Across
 * plans some are closer (TLE-79's 1600 Hz, group 10's 1598.0 Hz): such a
 * tone names the calls of both. */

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
	{ "qc2", "Motorola Quick Call II / GE standard, tone and voice", 1.0, 0.0, 3.0, 8.0, 0, "Motorola TLE-79 Fig. 2, p.7 (A 1.0 s, B 3.0 s, group call 8 s of B); Z15P Tbl 7-3; LBI-38653 p.5" },
	{ "qc2-tone", "Motorola Quick Call II, tone only", 0.4, 0.0, 0.8, 8.0, 0, "Motorola TLE-79 Fig. 2, p.7; Z15P Tbl 7-3 (R-2001D's fixed TONE sequence: B 0.2 s)" },
	{ "qc2-bs", "Motorola Quick Call II, tone only, battery save", 2.7, 0.0, 0.8, 0.0, 0, "Motorola TLE-79 Fig. 2, p.7; Midian p.6" },
	{ "ge99", "GE Type 99", 1.0, 0.0, 3.0, 8.0, 0, "LBI-38653 p.5 (1.0 s +-20 %, 3.0 s); group call Z15P Tbl 7-3" },
	{ "nec-a", "NEC A", 1.0, 0.3, 3.0, 6.0, 0, "Z15P Tbl 7-3 (Midian: gap 0.25 s)" },
	{ "nec-b", "NEC B", 1.0, 0.0, 3.0, 6.0, 0, "Z15P Tbl 7-3" },
	{ "nec-c", "NEC C", 1.0, 0.0, 1.0, 4.0, 0, "Z15P Tbl 7-3" },
	{ "nec-m", "NEC M", 0.4, 0.0, 0.8, 4.0, 0, "Z15P Tbl 7-3" },
	{ "nec-l", "NEC L", 0.5, 0.0, 0.5, 3.0, 0, "Z15P Tbl 7-3" },
	{ "nec-d", "NEC D", 0.4, 0.0, 0.4, 3.0, 0, "Z15P Tbl 7-3" },
	{ "reach-fast", "Reach fast", 0.2, 0.0, 0.2, 1.4, 0, "Z15P Tbl 7-13 (Midian: 150 ms, gap 25 ms)" },
	{ "reach-slow", "Reach slow", 2.0, 0.0, 0.7, 4.5, 0, "Z15P Tbl 7-13" },
	{ "plectron-fast", "Plectron fast duotone", 0.75, 0.0, 0.25, 3.0, 0, "Midian p.6, Genave (0.75 + 0.25 s, single tone 3 s); Plectron R-19 Chief manual p.ii: receivers need A at least 600 ms, B at least 250 ms, at most 10 ms between, a single tone 3 s" },
	{ "plectron-slow", "Plectron slow duotone", 3.0, 0.0, 0.25, 3.0, 0, "Midian p.6, Genave text (B 0.25 s; one Genave example and another encoder: 0.75 s); Plectron's manual names no slow duotone" },
	{ "qc1", "Motorola Quick Call I (2+2, two tones at once)", 1.25, 0.0, 1.0, 5.0, 1, "Z25 p.8-6 (typical; Midian: 1 s, 200 ms, 1 s)" },
	{ "subaudible", "Motorola subaudible two-tone (67-203 Hz, under the voice)", 1.0, 0.0, 3.0, 8.0, 0, "Motorola TLE-79 Fig. 2 p.2 (A 1.0 s, B 3.0 s at +-1 kHz deviation, the channel's voice at +-4 kHz), p.7 table (subaudible 1.0 s, 3.0 s, interpage gap 3.0 s; group call 8 s)" },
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
	/* Plectron tone groups of GAI-Tronics' Plectron plan (IPE2500A manual
	 * pp. 29-30, an encoder maker's mapping: Plectron itself has none);
	 * P1-P4 = Plectron's R-19 Chief manual sec. 8; P5 tone 5 350.5 as
	 * Midian and Genave (GAI prints 330.5, off the tones' 4.4 % series) */
	{ "P1", { 643.0, 672.0, 701.0, 732.0, 765.0, 799.0, 834.0, 871.0, 910.0, 950.0 }, 0.0 },
	{ "P2", { 992.0, 1036.0, 1082.0, 1130.0, 1180.0, 1232.0, 1287.0, 1344.0, 1403.0, 1465.0 }, 0.0 },
	{ "P3", { 1530.0, 1598.0, 1669.0, 1743.0, 1820.0, 1901.0, 1985.0, 2073.0, 2164.0, 2260.0 }, 0.0 },
	{ "P4", { 2361.0, 2465.0, 2575.0, 2688.0, 2807.0, 2932.0, 3062.0, 3197.0, 3339.0, 3487.0 }, 0.0 },
	{ "P5", { 282.2, 294.7, 307.8, 321.4, 335.6, 350.5, 366.0, 382.3, 399.2, 416.9 }, 0.0 },
	{ "P6", { 435.3, 454.6, 474.8, 495.8, 517.8, 540.7, 564.7, 589.7, 615.8, 742.5 }, 0.0 },
	/* Motorola General Alternate plan's fixed tone A (TLE-79 Tbl 8: reeds
	 * 160 and 130, group 3 tones 5 and 6): any tone number */
	{ "S953", { 953.7, 953.7, 953.7, 953.7, 953.7, 953.7, 953.7, 953.7, 953.7, 953.7 }, 0.0 },
	{ "S979", { 979.9, 979.9, 979.9, 979.9, 979.9, 979.9, 979.9, 979.9, 979.9, 979.9 }, 0.0 },
	/* High Capacity Alternate plan's fixed tone A (TLE-79 Tbl 9 legend:
	 * "S20 = 1500 Hz, CQ = 1550 Hz, S22 = 1600 Hz (tone freq.)") */
	{ "S20", { 1500.0, 1500.0, 1500.0, 1500.0, 1500.0, 1500.0, 1500.0, 1500.0, 1500.0, 1500.0 }, 0.0 },
	{ "CQ", { 1550.0, 1550.0, 1550.0, 1550.0, 1550.0, 1550.0, 1550.0, 1550.0, 1550.0, 1550.0 }, 0.0 },
	{ "S22", { 1600.0, 1600.0, 1600.0, 1600.0, 1600.0, 1600.0, 1600.0, 1600.0, 1600.0, 1600.0 }, 0.0 },
	/* subaudible groups, TLE-79 Tbl 7 (printed p.14): "tone groups 17, 18,
	 * 19 replaced tone groups 7, 8 & 9 because tone 6B & 2B were too close
	 * to harmonics of 60 Hz"; group 18 tone 0 (reed 1A) is printed 103.3,
	 * reed 1A is 103.5 in group 8: 103.5 taken; 19 = 9 in value */
	{ "7", { 146.2, 202.7, 192.8, 186.2, 179.9, 173.8, 167.9, 162.2, 156.7, 151.4 }, 0.0 },
	{ "8", { 103.5, 141.3, 136.5, 131.8, 127.3, 123.0, 118.8, 114.8, 110.9, 107.2 }, 0.0 },
	{ "9", { 67.0, 100.0, 79.7, 94.8, 91.5, 88.5, 85.4, 82.5, 77.0, 71.9 }, 0.0 },
	{ "17", { 146.2, 202.7, 192.8, 186.2, 69.3, 173.8, 167.9, 162.2, 156.7, 151.4 }, 0.0 },
	{ "18", { 103.5, 141.3, 136.5, 131.8, 127.3, 123.0, 74.4, 114.8, 110.9, 107.2 }, 0.0 },
	{ "19", { 67.0, 100.0, 79.7, 94.8, 91.5, 88.5, 85.4, 82.5, 77.0, 71.9 }, 0.0 },
};
const int twotone_num_groups = sizeof(twotone_groups) / sizeof(twotone_groups[0]);

#define P(a, b)	{ a, b }
#define NA	{ NULL, NULL }

/* Motorola TLE-79 "Paging Products Code Plan Guide" (1979), read from the
 * page images: General Encoding Plan Table 2 has an 'A' block too */
static const struct twotone_block general_ext[] = {
	{ "A", "3", "3" },
	{ NULL, NULL, NULL }
};

/* TLE-79 Table 5 "Metro-Page" coding plan: 4 digits, the first two pick
 * the groups (group call: the same group and tone twice, 8 s of B) */
static const struct twotone_block metro_ext[] = {
	{ "10", "4", "2" }, { "11", "1", "1" }, { "12", "2", "2" }, { "13", "1", "2" }, { "14", "4", "4" },
	{ "15", "5", "5" }, { "16", "2", "1" }, { "17", "4", "5" }, { "18", "5", "4" }, { "19", "2", "4" },
	{ "20", "6", "6" }, { "21", "1", "5" }, { "22", "5", "1" }, { "23", "1", "4" }, { "24", "4", "1" },
	{ "25", "2", "5" }, { "26", "5", "2" }, { "31", "1", "3" }, { "32", "3", "1" }, { "33", "2", "3" },
	{ "34", "3", "2" }, { "35", "3", "4" }, { "36", "4", "3" }, { "37", "3", "5" }, { "38", "5", "3" },
	{ "39", "3", "3" }, { "40", "6", "1" }, { "41", "6", "2" }, { "42", "6", "3" }, { "43", "6", "4" },
	{ "44", "6", "5" }, { "45", "1", "6" }, { "46", "2", "6" }, { "47", "3", "6" }, { "48", "4", "6" },
	{ "49", "5", "6" },
	{ NULL, NULL, NULL }
};

/* TLE-79 Table 14 (printed p.16) "Prefix-Tone Group Relationship", the
 * Metro-Page 1, 2 & S terminals: a call is 4 digits, the prefix (2) picks
 * the groups. Prefixes 00-09 are the pair's first plan (B, C, ...), 10-19
 * its second (W, V, ...); 20-79 the same in every pair ("All code plan ROMs
 * contain the same information for prefixes 20 through 79, except the MET
 * code plan"): 20-49, GE codes 60-68 (G1-G3: GE groups A-C, Table 12; 60-68
 * are then GE's blocks 0-8), 50-59 and 70 unused, 71-79 subaudible (groups
 * 17-19: sent and read with -Y subaudible). MET has no 27-30. */
#define MP_20_26 \
	{ "20", "6", "6" }, { "21", "1", "5" }, { "22", "5", "1" }, { "23", "1", "4" }, { "24", "4", "1" }, \
	{ "25", "2", "5" }, { "26", "5", "2" }
#define MP_27_30 \
	{ "27", "4", "5" }, { "28", "5", "4" }, { "29", "1", "2" }, { "30", "2", "1" }
#define MP_31_79 \
	{ "31", "1", "3" }, { "32", "3", "1" }, { "33", "2", "3" }, { "34", "3", "2" }, { "35", "3", "4" }, \
	{ "36", "4", "3" }, { "37", "3", "5" }, { "38", "5", "3" }, { "39", "3", "3" }, { "40", "6", "1" }, \
	{ "41", "6", "2" }, { "42", "6", "3" }, { "43", "6", "4" }, { "44", "6", "5" }, { "45", "1", "6" }, \
	{ "46", "2", "6" }, { "47", "3", "6" }, { "48", "4", "6" }, { "49", "5", "6" }, \
	{ "60", "GA", "GA" }, { "61", "GB", "GA" }, { "62", "GB", "GB" }, { "63", "GA", "GB" }, { "64", "GC", "GC" }, \
	{ "65", "GC", "GA" }, { "66", "GC", "GB" }, { "67", "GA", "GC" }, { "68", "GB", "GC" }, \
	{ "71", "17", "18" }, { "72", "17", "19" }, { "73", "18", "17" }, { "74", "19", "17" }, { "75", "18", "19" }, \
	{ "76", "19", "18" }, { "77", "17", "17" }, { "78", "18", "18" }, { "79", "19", "19" }

/* column MET: prefixes 01-09 pair group 10 with itself or groups 3-6,
 * 10-19 as Metro-Page */
static const struct twotone_block met_ext[] = {
	{ "01", "10", "10" }, { "02", "3", "10" }, { "03", "10", "3" }, { "04", "4", "10" }, { "05", "10", "4" },
	{ "06", "5", "10" }, { "07", "10", "5" }, { "08", "6", "10" }, { "09", "10", "6" },
	{ "10", "4", "2" }, { "11", "1", "1" }, { "12", "2", "2" }, { "13", "1", "2" }, { "14", "4", "4" },
	{ "15", "5", "5" }, { "16", "2", "1" }, { "17", "4", "5" }, { "18", "5", "4" }, { "19", "2", "4" },
	MP_20_26, MP_31_79,
	{ NULL, NULL, NULL }
};

/* the paired plans' columns, prefixes 00-19 */
static const struct twotone_block mp_bw_ext[] = {
	{ "00", "2", "4" }, { "01", "1", "1" }, { "02", "2", "2" }, { "03", "3", "3" }, { "04", "1", "2" },
	{ "05", "1", "3" }, { "06", "2", "1" }, { "07", "3", "1" }, { "08", "2", "3" }, { "09", "3", "2" },
	{ "10", "4", "2" }, { "11", "4", "6" }, { "12", "6", "4" }, { "13", "5", "6" }, { "14", "4", "4" },
	{ "15", "5", "5" }, { "16", "6", "6" }, { "17", "4", "5" }, { "18", "5", "4" }, { "19", "6", "5" },
	MP_20_26, MP_27_30, MP_31_79,
	{ NULL, NULL, NULL }
};
static const struct twotone_block mp_cv_ext[] = {
	{ "01", "1", "1" }, { "02", "2", "2" }, { "03", "1", "2" }, { "04", "4", "4" },
	{ "05", "1", "4" }, { "06", "2", "1" }, { "07", "4", "1" }, { "08", "2", "4" }, { "09", "4", "2" },
	{ "10", "4", "2" }, { "11", "3", "5" }, { "12", "5", "3" }, { "13", "3", "3" }, { "14", "3", "6" },
	{ "15", "5", "5" }, { "16", "6", "6" }, { "17", "6", "3" }, { "18", "5", "6" }, { "19", "6", "5" },
	MP_20_26, MP_27_30, MP_31_79,
	{ NULL, NULL, NULL }
};
static const struct twotone_block mp_du_ext[] = {
	{ "01", "1", "1" }, { "02", "2", "2" }, { "03", "1", "2" }, { "04", "1", "5" },
	{ "05", "5", "5" }, { "06", "2", "1" }, { "07", "5", "1" }, { "08", "2", "5" }, { "09", "5", "2" },
	{ "10", "4", "2" }, { "11", "3", "4" }, { "12", "4", "3" }, { "13", "3", "3" }, { "14", "4", "4" },
	{ "15", "3", "6" }, { "16", "6", "6" }, { "17", "6", "3" }, { "18", "4", "6" }, { "19", "6", "4" },
	MP_20_26, MP_27_30, MP_31_79,
	{ NULL, NULL, NULL }
};
static const struct twotone_block mp_et_ext[] = {
	{ "01", "1", "1" }, { "02", "2", "2" }, { "03", "1", "2" }, { "04", "2", "1" },
	{ "05", "1", "6" }, { "06", "6", "6" }, { "07", "6", "1" }, { "08", "2", "6" }, { "09", "6", "2" },
	{ "10", "4", "2" }, { "11", "3", "4" }, { "12", "4", "3" }, { "13", "3", "3" }, { "14", "4", "4" },
	{ "15", "5", "5" }, { "16", "3", "5" }, { "17", "4", "5" }, { "18", "5", "4" }, { "19", "5", "3" },
	MP_20_26, MP_27_30, MP_31_79,
	{ NULL, NULL, NULL }
};
static const struct twotone_block mp_fs_ext[] = {
	{ "01", "1", "1" }, { "02", "1", "3" }, { "03", "3", "3" }, { "04", "4", "4" },
	{ "05", "3", "1" }, { "06", "1", "4" }, { "07", "4", "1" }, { "08", "3", "4" }, { "09", "4", "3" },
	{ "10", "4", "2" }, { "11", "2", "5" }, { "12", "2", "2" }, { "13", "5", "2" }, { "14", "2", "6" },
	{ "15", "5", "5" }, { "16", "6", "6" }, { "17", "6", "2" }, { "18", "5", "6" }, { "19", "6", "5" },
	MP_20_26, MP_27_30, MP_31_79,
	{ NULL, NULL, NULL }
};
static const struct twotone_block mp_gr_ext[] = {
	{ "01", "1", "1" }, { "02", "1", "3" }, { "03", "3", "3" }, { "04", "3", "1" },
	{ "05", "5", "5" }, { "06", "1", "5" }, { "07", "5", "1" }, { "08", "3", "5" }, { "09", "5", "3" },
	{ "10", "4", "2" }, { "11", "2", "4" }, { "12", "2", "2" }, { "13", "4", "2" }, { "14", "4", "4" },
	{ "15", "2", "6" }, { "16", "6", "6" }, { "17", "6", "2" }, { "18", "4", "6" }, { "19", "6", "4" },
	MP_20_26, MP_27_30, MP_31_79,
	{ NULL, NULL, NULL }
};
static const struct twotone_block mp_hq_ext[] = {
	{ "01", "1", "1" }, { "02", "1", "3" }, { "03", "3", "3" }, { "04", "3", "1" },
	{ "05", "1", "6" }, { "06", "6", "6" }, { "07", "6", "1" }, { "08", "3", "6" }, { "09", "6", "3" },
	{ "10", "4", "2" }, { "11", "2", "4" }, { "12", "2", "2" }, { "13", "4", "2" }, { "14", "4", "4" },
	{ "15", "5", "5" }, { "16", "2", "5" }, { "17", "4", "5" }, { "18", "5", "4" }, { "19", "5", "2" },
	MP_20_26, MP_27_30, MP_31_79,
	{ NULL, NULL, NULL }
};
static const struct twotone_block mp_jp_ext[] = {
	{ "01", "1", "1" }, { "02", "1", "4" }, { "03", "4", "1" }, { "04", "4", "4" },
	{ "05", "5", "5" }, { "06", "1", "5" }, { "07", "4", "5" }, { "08", "5", "4" }, { "09", "5", "1" },
	{ "10", "4", "2" }, { "11", "2", "3" }, { "12", "2", "2" }, { "13", "3", "3" }, { "14", "3", "2" },
	{ "15", "2", "6" }, { "16", "6", "6" }, { "17", "6", "2" }, { "18", "3", "6" }, { "19", "6", "3" },
	MP_20_26, MP_27_30, MP_31_79,
	{ NULL, NULL, NULL }
};
static const struct twotone_block mp_kn_ext[] = {
	{ "01", "1", "1" }, { "02", "1", "4" }, { "03", "4", "1" }, { "04", "4", "4" },
	{ "05", "1", "6" }, { "06", "6", "6" }, { "07", "6", "1" }, { "08", "4", "6" }, { "09", "6", "4" },
	{ "10", "4", "2" }, { "11", "2", "3" }, { "12", "2", "2" }, { "13", "3", "3" }, { "14", "3", "2" },
	{ "15", "5", "5" }, { "16", "2", "5" }, { "17", "5", "2" }, { "18", "3", "5" }, { "19", "5", "3" },
	MP_20_26, MP_27_30, MP_31_79,
	{ NULL, NULL, NULL }
};
static const struct twotone_block mp_lm_ext[] = {
	{ "01", "1", "1" }, { "02", "1", "5" }, { "03", "5", "1" }, { "04", "1", "6" },
	{ "05", "5", "5" }, { "06", "6", "6" }, { "07", "6", "1" }, { "08", "5", "6" }, { "09", "6", "5" },
	{ "10", "4", "2" }, { "11", "2", "3" }, { "12", "2", "2" }, { "13", "3", "3" }, { "14", "4", "4" },
	{ "15", "3", "2" }, { "16", "2", "4" }, { "17", "4", "2" }, { "18", "3", "4" }, { "19", "4", "3" },
	MP_20_26, MP_27_30, MP_31_79,
	{ NULL, NULL, NULL }
};

/* GAI-Tronics IPE2500A manual pp. 29-30: Plectron, 4 digits, the first
 * two pick the groups P1-P6 */
static const struct twotone_block plectron_ext[] = {
	{ "00", "P1", "P1" }, { "01", "P2", "P2" }, { "02", "P1", "P2" }, { "03", "P2", "P1" }, { "04", "P3", "P3" },
	{ "05", "P1", "P3" }, { "06", "P3", "P1" }, { "07", "P2", "P3" }, { "08", "P3", "P2" }, { "09", "P4", "P4" },
	{ "10", "P1", "P4" }, { "11", "P4", "P1" }, { "12", "P2", "P4" }, { "13", "P4", "P2" }, { "14", "P3", "P4" },
	{ "15", "P4", "P3" }, { "16", "P5", "P5" }, { "17", "P1", "P5" }, { "18", "P5", "P1" }, { "19", "P2", "P5" },
	{ "20", "P5", "P2" }, { "21", "P3", "P5" }, { "22", "P5", "P3" }, { "23", "P4", "P5" }, { "24", "P5", "P4" },
	{ "25", "P6", "P6" }, { "26", "P1", "P6" }, { "27", "P6", "P1" }, { "28", "P2", "P6" }, { "29", "P6", "P2" },
	{ "30", "P3", "P6" }, { "31", "P6", "P3" }, { "32", "P4", "P6" }, { "33", "P6", "P4" }, { "34", "P5", "P6" },
	{ "35", "P6", "P5" },
	{ NULL, NULL, NULL }
};
/* Z15P Tables 7-4..7-6 (Motorola 1000-call plans B..W, Y, MT), LBI-38653
 * Table 3 (GE Type 99), Z15P Table 7-12 (Reach) */
const struct twotone_plan twotone_plans[] = {
	{ "B", { P("2","4"), P("1","1"), P("2","2"), P("3","3"), P("1","2"), P("1","3"), P("2","1"), P("3","1"), P("2","3"), P("3","2") }, "Z15P Tbl 7-4", NULL, 0, 0 },
	{ "C", { NA, P("1","1"), P("2","2"), P("1","2"), P("4","4"), P("1","4"), P("2","1"), P("4","1"), P("2","4"), P("4","2") }, "Z15P Tbl 7-4", NULL, 0, 0 },
	{ "D", { NA, P("1","1"), P("2","2"), P("1","2"), P("1","5"), P("5","5"), P("2","1"), P("5","1"), P("2","5"), P("5","2") }, "Z15P Tbl 7-4", NULL, 0, 0 },
	{ "E", { NA, P("1","1"), P("2","2"), P("1","2"), P("2","1"), P("1","6"), P("6","6"), P("6","1"), P("2","6"), P("6","2") }, "Z15P Tbl 7-4", NULL, 0, 0 },
	{ "F", { NA, P("1","1"), P("1","3"), P("3","3"), P("4","4"), P("3","1"), P("1","4"), P("4","1"), P("3","4"), P("4","3") }, "Z15P Tbl 7-4", NULL, 0, 0 },
	{ "G", { NA, P("1","1"), P("1","3"), P("3","3"), P("3","1"), P("5","5"), P("1","5"), P("5","1"), P("3","5"), P("5","3") }, "Z15P Tbl 7-4", NULL, 0, 0 },
	{ "H", { NA, P("1","1"), P("1","3"), P("3","3"), P("3","1"), P("1","6"), P("6","6"), P("6","1"), P("3","6"), P("6","3") }, "Z15P Tbl 7-4", NULL, 0, 0 },
	{ "J", { NA, P("1","1"), P("1","4"), P("4","1"), P("4","4"), P("5","5"), P("1","5"), P("4","5"), P("5","4"), P("5","1") }, "Z15P Tbl 7-5", NULL, 0, 0 },
	{ "K", { NA, P("1","1"), P("1","4"), P("4","1"), P("4","4"), P("1","6"), P("6","6"), P("6","1"), P("4","6"), P("6","4") }, "Z15P Tbl 7-5", NULL, 0, 0 },
	{ "L", { NA, P("1","1"), P("1","5"), P("5","1"), P("1","6"), P("5","5"), P("6","6"), P("6","1"), P("5","6"), P("6","5") }, "Z15P Tbl 7-5", NULL, 0, 0 },
	{ "M", { P("4","2"), P("2","3"), P("2","2"), P("3","3"), P("4","4"), P("3","2"), P("2","4"), P("4","2"), P("3","4"), P("4","3") }, "Z15P Tbl 7-5", NULL, 0, 0 },
	{ "N", { P("4","2"), P("2","3"), P("2","2"), P("3","3"), P("3","2"), P("5","5"), P("2","5"), P("5","2"), P("3","5"), P("5","3") }, "Z15P Tbl 7-5", NULL, 0, 0 },
	{ "P", { P("4","2"), P("2","3"), P("2","2"), P("3","3"), P("3","2"), P("2","6"), P("6","6"), P("6","2"), P("3","6"), P("6","3") }, "Z15P Tbl 7-5", NULL, 0, 0 },
	{ "Q", { P("4","2"), P("2","4"), P("2","2"), P("4","2"), P("4","4"), P("5","5"), P("2","5"), P("4","5"), P("5","4"), P("5","2") }, "Z15P Tbl 7-6", NULL, 0, 0 },
	{ "R", { P("4","2"), P("2","4"), P("2","2"), P("4","2"), P("4","4"), P("2","6"), P("6","6"), P("6","2"), P("4","6"), P("6","4") }, "Z15P Tbl 7-6", NULL, 0, 0 },
	{ "S", { P("4","2"), P("2","5"), P("2","2"), P("5","2"), P("2","6"), P("5","5"), P("6","6"), P("6","2"), P("5","6"), P("6","5") }, "Z15P Tbl 7-6", NULL, 0, 0 },
	{ "T", { P("4","2"), P("3","4"), P("4","3"), P("3","3"), P("4","4"), P("5","5"), P("3","5"), P("4","5"), P("5","4"), P("5","3") }, "Z15P Tbl 7-6", NULL, 0, 0 },
	{ "U", { P("4","2"), P("3","4"), P("4","3"), P("3","3"), P("4","4"), P("3","6"), P("6","6"), P("6","3"), P("4","6"), P("6","4") }, "Z15P Tbl 7-6", NULL, 0, 0 },
	{ "V", { P("4","2"), P("3","5"), P("5","3"), P("3","3"), P("3","6"), P("5","5"), P("6","6"), P("6","3"), P("5","6"), P("6","5") }, "Z15P Tbl 7-6", NULL, 0, 0 },
	{ "W", { P("4","2"), P("4","6"), P("6","4"), P("5","6"), P("4","4"), P("5","5"), P("6","6"), P("4","5"), P("5","4"), P("6","5") }, "Z15P Tbl 7-6", NULL, 0, 0 },
	{ "Y", { NA, P("A","A"), P("B","B"), P("Z","Z"), P("A","B"), P("A","Z"), P("B","A"), P("Z","A"), P("B","Z"), P("Z","B") }, "Z15P Tbl 7-6", NULL, 0, 0 },
	{ "MT", { P("4","2"), P("1","1"), P("2","2"), P("1","2"), P("4","4"), P("5","5"), P("2","1"), P("4","5"), P("5","4"), P("2","4") }, "Z15P Tbl 7-6", NULL, 0, 0 },
	{ "GE", { P("GA","GA"), P("GB","GA"), P("GB","GB"), P("GA","GB"), P("GC","GC"), P("GC","GA"), P("GC","GB"), P("GA","GC"), P("GB","GC"), NA }, "LBI-38653 Tbl 3", NULL, 0, 0 },
	{ "REACH", { P("R5","R3"), P("R1","R2"), P("R2","R1"), P("R3","R4"), P("R4","R3"), P("R1","R4"), P("R4","R1"), P("R1","R5"), P("R5","R1"), P("R3","R5") }, "Z15P Tbl 7-12 (x and y swap in every second block, Z25 p.8-4); Reach 1098, 1608 Hz also in Midian's encoder (US 4,471,352; Midian's chart: 1093, 1606)", NULL, 0, 0 },
	{ "GENERAL", { P("4","2"), P("1","1"), P("2","2"), P("1","2"), P("4","4"), P("5","5"), P("2","1"), P("4","5"), P("5","4"), P("2","4") }, "Motorola TLE-79 Tbl 2 (General Encoding Plan; block A = 3/3)", general_ext, 0, 1 },
	{ "MODGEN", { NA, P("1","1"), P("2","2"), P("3","3"), P("4","4"), P("5","5"), P("6","6"), NA, NA, NA }, "Motorola TLE-79 Tbl 2A (Modified General: encoders under 100 calls)", NULL, 0, 1 },
	{ "GENALT", { NA, P("S953","1"), P("S953","2"), P("S979","2"), P("S953","4"), P("S953","5"), P("S979","1"), P("S979","5"), P("S979","4"), NA }, "Motorola TLE-79 Tbl 8 (General Alternate: tone A 953.7 or 979.9 Hz, 2nd digit = 3rd)", NULL, 0, 0 },
	/* TLE-79 Tbl 9 (printed p.15) High Capacity Alternate Pager Code Type
	 * Plan: an alternate pager of code type X ("B355"), tone A fixed per
	 * first digit (S20, CQ, S22), tone B the third digit in the group of
	 * plan X's block, the 2nd digit = 3rd */
#define HCA "Motorola TLE-79 Tbl 9 (High Capacity Alternate of the code type: tone A 1500, 1550 or 1600 Hz, 2nd digit = 3rd)"
	{ "B-ALT", { NA, P("S20","1"), P("S20","2"), P("S20","3"), P("CQ","2"), P("CQ","3"), P("CQ","1"), P("S22","1"), P("S22","3"), P("S22","2") }, HCA, NULL, 0, 0 },
	{ "C-ALT", { NA, P("S20","1"), P("S20","2"), P("CQ","2"), P("S20","4"), P("CQ","4"), P("CQ","1"), P("S22","1"), P("S22","4"), P("S22","2") }, HCA, NULL, 0, 0 },
	{ "D-ALT", { NA, P("S20","1"), P("S20","2"), P("CQ","2"), P("S20","5"), P("CQ","5"), P("CQ","1"), P("S22","1"), P("S22","5"), P("S22","2") }, HCA, NULL, 0, 0 },
	{ "E-ALT", { NA, P("S20","1"), P("S20","2"), P("CQ","2"), P("CQ","1"), P("S20","6"), P("CQ","6"), P("S22","1"), P("S22","6"), P("S22","2") }, HCA, NULL, 0, 0 },
	{ "F-ALT", { NA, P("S20","1"), P("S20","3"), P("CQ","3"), P("S20","4"), P("CQ","1"), P("CQ","4"), P("S22","1"), P("S22","4"), P("S22","3") }, HCA, NULL, 0, 0 },
	{ "G-ALT", { NA, P("S20","1"), P("S20","3"), P("CQ","3"), P("CQ","1"), P("S20","5"), P("CQ","5"), P("S22","1"), P("S22","5"), P("S22","3") }, HCA, NULL, 0, 0 },
	{ "H-ALT", { NA, P("S20","1"), P("S20","3"), P("CQ","3"), P("CQ","1"), P("S20","6"), P("CQ","6"), P("S22","1"), P("S22","6"), P("S22","3") }, HCA, NULL, 0, 0 },
	{ "J-ALT", { NA, P("S20","1"), P("S20","4"), P("CQ","1"), P("CQ","4"), P("S20","5"), P("CQ","5"), P("S22","5"), P("S22","4"), P("S22","1") }, HCA, NULL, 0, 0 },
	{ "K-ALT", { NA, P("S20","1"), P("S20","4"), P("CQ","1"), P("CQ","4"), P("S20","6"), P("CQ","6"), P("S22","1"), P("S22","6"), P("S22","4") }, HCA, NULL, 0, 0 },
	{ "L-ALT", { NA, P("S20","1"), P("S20","5"), P("CQ","1"), P("S20","6"), P("CQ","5"), P("CQ","6"), P("S22","1"), P("S22","6"), P("S22","5") }, HCA, NULL, 0, 0 },
	{ "M-ALT", { NA, P("S20","3"), P("S20","2"), P("CQ","3"), P("S20","4"), P("CQ","2"), P("CQ","4"), P("S22","2"), P("S22","4"), P("S22","3") }, HCA, NULL, 0, 0 },
	{ "N-ALT", { NA, P("S20","3"), P("S20","2"), P("CQ","3"), P("CQ","2"), P("S20","5"), P("CQ","5"), P("S22","2"), P("S22","5"), P("S22","3") }, HCA, NULL, 0, 0 },
	{ "P-ALT", { NA, P("S20","3"), P("S20","2"), P("CQ","3"), P("CQ","2"), P("S20","6"), P("CQ","6"), P("S22","2"), P("S22","6"), P("S22","3") }, HCA, NULL, 0, 0 },
	{ "Q-ALT", { NA, P("S20","4"), P("S20","2"), P("CQ","2"), P("CQ","4"), P("S20","5"), P("CQ","5"), P("S22","5"), P("S22","4"), P("S22","2") }, HCA, NULL, 0, 0 },
	{ "R-ALT", { NA, P("S20","4"), P("S20","2"), P("CQ","2"), P("CQ","4"), P("S20","6"), P("CQ","6"), P("S22","2"), P("S22","6"), P("S22","4") }, HCA, NULL, 0, 0 },
	{ "S-ALT", { NA, P("S20","5"), P("S20","2"), P("CQ","2"), P("S20","6"), P("CQ","5"), P("CQ","6"), P("S22","2"), P("S22","6"), P("S22","5") }, HCA, NULL, 0, 0 },
	{ "T-ALT", { NA, P("S20","4"), P("S20","3"), P("CQ","3"), P("CQ","4"), P("S20","5"), P("CQ","5"), P("S22","5"), P("S22","4"), P("S22","3") }, HCA, NULL, 0, 0 },
	{ "U-ALT", { NA, P("S20","4"), P("S20","3"), P("CQ","3"), P("CQ","4"), P("S20","6"), P("CQ","6"), P("S22","3"), P("S22","6"), P("S22","4") }, HCA, NULL, 0, 0 },
	{ "V-ALT", { NA, P("S20","5"), P("S20","3"), P("CQ","3"), P("S20","6"), P("CQ","5"), P("CQ","6"), P("S22","3"), P("S22","6"), P("S22","5") }, HCA, NULL, 0, 0 },
	{ "W-ALT", { NA, P("S20","6"), P("S20","4"), P("CQ","6"), P("CQ","4"), P("S20","5"), P("S22","6"), P("CQ","5"), P("S22","4"), P("S22","5") }, HCA, NULL, 0, 0 },
#undef HCA
	{ "METRO", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, "Motorola TLE-79 Tbl 5 (Metro-Page, 4 digits)", metro_ext, 4, 1 },
	{ "MET", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, "Motorola TLE-79 Tbl 14 column MET (Metro-Page 1, 2 & S; 4 digits; group 10)", met_ext, 4, 1 },
#define MP(x) "Motorola TLE-79 Tbl 14 column " x " (Metro-Page 1, 2 & S; 4 digits: prefixes 0x and 1x the two plans, 20-49, GE 60-68, subaudible 71-79)"
	{ "MP-BW", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, MP("B/W"), mp_bw_ext, 4, 1 },
	{ "MP-CV", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, MP("C/V"), mp_cv_ext, 4, 1 },
	{ "MP-DU", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, MP("D/U"), mp_du_ext, 4, 1 },
	{ "MP-ET", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, MP("E/T"), mp_et_ext, 4, 1 },
	{ "MP-FS", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, MP("F/S"), mp_fs_ext, 4, 1 },
	{ "MP-GR", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, MP("G/R"), mp_gr_ext, 4, 1 },
	{ "MP-HQ", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, MP("H/Q"), mp_hq_ext, 4, 1 },
	{ "MP-JP", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, MP("J/P"), mp_jp_ext, 4, 1 },
	{ "MP-KN", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, MP("K/N"), mp_kn_ext, 4, 1 },
	{ "MP-LM", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, MP("L/M"), mp_lm_ext, 4, 1 },
#undef MP
	/* TLE-79 Tbl 6 (printed p.14) Subaudible Code Type Plan: Z groups 7,
	 * 8, 9; AZ groups 17, 18, 9 */
	{ "Z", { NA, P("7","8"), P("7","9"), P("8","7"), P("9","7"), P("8","9"), P("9","8"), P("7","7"), P("8","8"), P("9","9") }, "Motorola TLE-79 Tbl 6 (subaudible code type Z: groups 7, 8, 9)", NULL, 0, 1 },
	{ "AZ", { NA, P("17","18"), P("17","9"), P("18","17"), P("9","17"), P("18","9"), P("9","18"), P("17","17"), P("18","18"), P("9","9") }, "Motorola TLE-79 Tbl 6 (subaudible code type AZ: groups 17, 18, 9)", NULL, 0, 1 },
	{ "PLECTRON", { NA, NA, NA, NA, NA, NA, NA, NA, NA, NA }, "GAI-Tronics IPE2500A pp. 29-30 (4 digits; an encoder's mapping, Plectron has no plan)", plectron_ext, 4, 0 },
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

/* a group of one tone (an alternate plan's fixed tone A) */
static int group_fixed(const struct twotone_group *g)
{
	return g->tone[0] > 0.0 && g->tone[0] == g->tone[9];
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
	printf("Code plans (--code-plan; a call is the block, tone A's number, tone B's: plan B 542 = groups of block 5, A tone 4, B tone 2):\n");
	for (i = 0; i < twotone_num_plans; i++)
		printf("  %-9s %d digits. Source: %s\n", twotone_plans[i].name, twotone_plan_digits(&twotone_plans[i]), twotone_plans[i].source);
	printf("Tone groups:\n");
	for (i = 0; i < twotone_num_groups; i++) {
		printf("  %-3s", twotone_groups[i].name);
		for (k = 0; k < 12 && twotone_groups[i].tone[k] > 0.0; k++)
			printf(" %.1f", twotone_groups[i].tone[k]);
		if (twotone_groups[i].diagonal > 0.0)
			printf("  diagonal %.1f", twotone_groups[i].diagonal);
		printf("\n");
	}
}

/* the groups of a plan's block (prefix of the call) */
static int plan_block(const struct twotone_plan *plan, const char *prefix, size_t len, const char **ga, const char **gb)
{
	int i;

	if (len == 1 && prefix[0] >= '0' && prefix[0] <= '9' && plan->block[prefix[0] - '0'][0]) {
		*ga = plan->block[prefix[0] - '0'][0];
		*gb = plan->block[prefix[0] - '0'][1];
		return 0;
	}
	for (i = 0; plan->ext && plan->ext[i].prefix; i++) {
		if (strlen(plan->ext[i].prefix) == len && !strncasecmp(plan->ext[i].prefix, prefix, len)) {
			*ga = plan->ext[i].a;
			*gb = plan->ext[i].b;
			return 0;
		}
	}
	return -1;
}

int twotone_plan_digits(const struct twotone_plan *plan)
{
	return plan->digits ? plan->digits : 3;
}

int twotone_call_tones(const struct twotone_plan *plan, const char *call, int diagonal, double *a, double *b)
{
	const struct twotone_group *g1, *g2;
	const char *ga, *gb;
	int digits = twotone_plan_digits(plan), x, y;
	size_t plen = digits - 2;

	if ((int)strlen(call) != digits || strspn(call + plen, "0123456789") != 2)
		return -1;
	if (plan_block(plan, call, plen, &ga, &gb) < 0)
		return -1;
	x = call[plen] - '0';
	y = call[plen + 1] - '0';
	/* Reach: x and y swap in every second block (2yx, 4yx ...) */
	if (!strcmp(plan->name, "REACH") && !((call[0] - '0') & 1)) {
		int t = x;

		x = y;
		y = t;
	}
	g1 = group_find(ga);
	g2 = group_find(gb);
	if (!g1 || !g2)
		return -1;
	/* the alternate plans: tone A fixed, the 2nd digit equals the 3rd
	 * (TLE-79 Tbls 8, 9) */
	if (group_fixed(g1) && x != y)
		return -1;
	*a = g1->tone[x];
	*b = g2->tone[y];
	if (fabs(*a - *b) < 0.05) {
		/* the same tone twice: the group call, one long tone B (TLE-79
		 * p.9: "the same tone is to be generated for Tone A and Tone B
		 * making it a group call and extended the duration of this tone
		 * to 8 seconds"; Z15P p.5-9: diagonal disabled, "any 100 call
		 * block ... that uses the same tone group for both tones, group
		 * call paging will be supported") */
		if (diagonal == TWOTONE_DIAGONAL_OFF || (diagonal == TWOTONE_DIAGONAL_PLAN && plan->group_call)) {
			*a = *b;
			return 1;
		}
		/* or the first group's diagonal first (program's choice of
		 * Z15P's "first or second tone" placement) */
		if (g1->diagonal <= 0.0)
			return -1;
		*a = g1->diagonal;
	}
	return 2;
}

int twotone_group_fits(const struct twotone_format *fmt, double len)
{
	return fmt->group > 0.0 && fabs(len / fmt->group - 1.0) <= 0.25;
}

/* Free tones (radios' user tones: Unication G1 280..3500 Hz, Motorola
 * Minitor 280..3400 Hz; two tones at least 1.55 % apart: the Minitor
 * programming help's spacing 2 * (bandwidth * 0.2 % + 0.1 %) + 0.15 % at its
 * default bandwidth 3, the G1's 1.55 %): "1006.5+1199" (or one tone, the
 * long tone), or dialed as 5 digits per tone in 0.1 Hz ("1006511990",
 * "03490"). Returns the tones (1 or 2), 0 when the call is no free tone,
 * -1 when it is one out of these limits. */
static int free_tones(const char *call, double *tone)
{
	int n = 0, i;

	if (strchr(call, '+') || strchr(call, '.')) {
		const char *p = call;
		char *end;

		while (n < 2) {
			tone[n++] = strtod(p, &end);
			if (end == p)
				return -1;
			if (!*end)
				break;
			if (*end != '+')
				return -1;
			p = end + 1;
		}
		if (*end)
			return -1;
	} else if ((strlen(call) == 5 || strlen(call) == 10) && strspn(call, "0123456789") == strlen(call)) {
		for (i = 0; call[i]; i += 5) {
			char f[6];

			memcpy(f, call + i, 5);
			f[5] = '\0';
			tone[n++] = atoi(f) / 10.0;
		}
	} else
		return 0;
	for (i = 0; i < n; i++) {
		if (tone[i] < TWOTONE_FREE_MIN || tone[i] > TWOTONE_FREE_MAX)
			return -1;
	}
	if (n == 2 && fabs(tone[0] / tone[1] - 1.0) < TWOTONE_FREE_SPACING)
		return -1;
	return n;
}

int twotone_tones(const struct twotone_format *fmt, const char *plan_name, const char *call, int diagonal, double *tone)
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
		int n, i;

		/* free tones: with any plan, not in the subaudible format (its
		 * tones are under 280 Hz) */
		n = free_tones(call, tone);
		if (n < 0 || (n > 0 && twotone_format_subaudible(fmt)))
			return -1;
		if (n > 0)
			return n;
		if (!plan)
			return -1;
		/* Reach: 000, 011 .. 099 are the group calls, one long tone of
		 * group Z1 (Z15P p.7-13) */
		if (!strcmp(plan->name, "REACH") && strlen(call) == 3 && call[0] == '0' && call[1] == call[2] && isdigit((unsigned char)call[1])) {
			tone[0] = group_find("R1")->tone[call[1] - '0'];
			n = 1;
		} else
			n = twotone_call_tones(plan, call, diagonal, &tone[0], &tone[1]);
		/* the subaudible format sends subaudible tones only, the others
		 * none (the plans mix them: Metro-Page 71-79) */
		for (i = 0; i < n; i++) {
			if ((tone[i] <= TWOTONE_SUB_HIGH) != twotone_format_subaudible(fmt))
				return -1;
		}
		return n;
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
int twotone_rx_init(twotone_rx_t *rx, int strict, void (*report)(void *priv, const char *text, int pairs, const double *tone, int num, const double *len), void *priv)
{
	int i;

	memset(rx, 0, sizeof(*rx));
	rx->strict = strict;
	rx->report = report;
	rx->priv = priv;
	for (i = 0; i < TWOTONE_RX_WINDOW; i++)
		rx->win[i] = 0.5 - 0.5 * cos(2.0 * M_PI * (i + 0.5) / TWOTONE_RX_WINDOW);
	rx->low_bin = TWOTONE_LOW_BIN;
	rx->high_bin = TWOTONE_HIGH_BIN;
	return 0;
}

int twotone_format_subaudible(const struct twotone_format *fmt)
{
	return !strcmp(fmt->name, "subaudible");
}

/* Subaudible paging runs under the voice (TLE-79 Fig. 2: the tones at
 * +-1 kHz deviation, the voice at +-4 kHz): the tone holds its part of the
 * band's energy, not of the whole audio; the measurement as above (128 ms,
 * the phase advance: the closest tones, 67.0 and 69.3 Hz, are 2.3 Hz
 * apart) */
void twotone_rx_set_subaudible(twotone_rx_t *rx)
{
	rx->sub = 1;
	rx->low_bin = (int)(TWOTONE_SUB_LOW * TWOTONE_RX_WINDOW / TONE_RATE);
	rx->high_bin = (int)(TWOTONE_SUB_HIGH * TWOTONE_RX_WINDOW / TONE_RATE);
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

/* the families of plans and timings: Motorola, GE and NEC; Reach; Plectron
 * (a short page needs its plan and its timing of one family) */
#define FAMILY_MOT	0
#define FAMILY_REACH	1
#define FAMILY_PLECTRON	2

static int family_of(const char *name)
{
	if (!strncasecmp(name, "reach", 5))
		return FAMILY_REACH;
	if (!strncasecmp(name, "plectron", 8))
		return FAMILY_PLECTRON;
	return FAMILY_MOT;
}

static int plans_of(double a, double b, char *text, size_t size, int *fam)
{
	int p, h, n = 0, more = 0;

	fam[0] = fam[1] = fam[2] = 0;
	size_t len = strlen(text);

	for (p = 0; p < twotone_num_plans; p++) {
		const struct twotone_plan *plan = &twotone_plans[p];

		/* the blocks 0-9, then the plan's other blocks (prefixes) */
		for (h = 0; h < 10 || (plan->ext && plan->ext[h - 10].prefix); h++) {
			const struct twotone_group *g1, *g2;
			const char *ga, *gb;
			char prefix[4];
			int x, y, d;

			if (h < 10) {
				if (!plan->block[h][0])
					continue;
				ga = plan->block[h][0];
				gb = plan->block[h][1];
				snprintf(prefix, sizeof(prefix), "%d", h);
			} else {
				ga = plan->ext[h - 10].a;
				gb = plan->ext[h - 10].b;
				snprintf(prefix, sizeof(prefix), "%s", plan->ext[h - 10].prefix);
			}
			g1 = group_find(ga);
			g2 = group_find(gb);
			y = tone_index(g2, b);
			if (y < 0 || y > 9)
				continue;
			x = tone_index(g1, a);
			/* the diagonal stands for the same tone twice: only where
			 * both tones are of the same group */
			d = (g1 == g2 && g1->diagonal > 0.0 && fabs(a / g1->diagonal - 1.0) <= TWOTONE_ACCEPT);
			if (d || (x >= 0 && group_fixed(g1)))
				x = y;	/* (the alternate plans: tone A fixed, 2nd digit = 3rd) */
			else if (x < 0 || x > 9 || (g1 == g2 && x == y))
				continue;
			fam[family_of(plan->name)]++;
			if (n == 6) {
				more++;
				continue;
			}
			if (!strcmp(plan->name, "REACH") && h < 10 && !(h & 1))
				len += snprintf(text + len, size - len, "%s %s%s%d%d", n ? "," : "", plan->name, prefix, y, x);
			else
				len += snprintf(text + len, size - len, "%s %s%s%d%d", n ? "," : "", plan->name, prefix, x, y);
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

/* Federal Signal's tones F1..F20: Motorola Minitor II product manual App. A
 * cross-reference (Federal column; F2 is printed 692.9 in the 692.0 row,
 * 0.13 % apart, inside the match), the MT2000/MCS2000 Quik-Call 'Federal'
 * code set (defaults F1 643.0, F10 1299.0, F16 2084.0, F20 2856.0) */
static const double federal_tones[20] = { 643.0, 692.9, 749.0, 810.0, 877.0, 949.0, 1026.0, 1110.0, 1201.0, 1299.0, 1405.0, 1520.0, 1695.0, 1780.0, 1926.0, 2084.0, 2255.0, 2440.0, 2640.0, 2856.0 };

/* the Federal tone number (1..20), 0 = none */
static int federal_tone(double f)
{
	int i;

	for (i = 0; i < 20; i++) {
		if (twotone_match(f, federal_tones[i]))
			return i + 1;
	}
	return 0;
}

/* a tone of the tables (any group, a diagonal, Plectron's, Federal's) */
static int table_tone(double f)
{
	int i;

	if (plectron_tone(f) || federal_tone(f))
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
/* the kind of a format: 0 one tone per step, 1 pairs (Quick Call I), 2
 * subaudible (its own receiver) */
static int format_kind(const struct twotone_format *f)
{
	return twotone_format_subaudible(f) ? 2 : f->pairs;
}

static int formats_of(double l1, double l2, int kind, char *text, size_t size, int *fam)
{
	int i, n = 0;
	size_t len = strlen(text);

	if (fam)
		fam[0] = fam[1] = fam[2] = 0;
	for (i = 0; i < twotone_num_formats; i++) {
		const struct twotone_format *f = &twotone_formats[i];

		if (format_kind(f) != kind)
			continue;
		if (fabs(l1 / f->first - 1.0) > 0.25 || fabs(l2 / f->second - 1.0) > 0.25)
			continue;
		if (fam)
			fam[family_of(f->name)]++;
		len += snprintf(text + len, size - len, "%s%s", n ? ", " : " (", f->name);
		n++;
	}
	if (n)
		snprintf(text + len, size - len, ")");
	return n;
}

/* a long tone: the formats whose group call it fits (within 25 %, as the
 * pages), and the plans' group calls of its tone: a block of one group,
 * tens = units (TLE-79 p.9; with the diagonal off in the plans that have
 * one), Reach's 0yy (Z15P p.7-13); text appended */
static void group_calls_of(double f, double len, int kind, char *text, size_t size)
{
	size_t l = strlen(text);
	int i, p, h, n = 0, more = 0;

	for (i = 0; i < twotone_num_formats; i++) {
		if (format_kind(&twotone_formats[i]) != kind || !twotone_group_fits(&twotone_formats[i], len))
			continue;
		l += snprintf(text + l, size - l, "%s%s", n ? ", " : " (group call: ", twotone_formats[i].name);
		n++;
	}
	if (!n)
		return;
	l += snprintf(text + l, size - l, ")");
	n = 0;
	for (p = 0; p < twotone_num_plans; p++) {
		const struct twotone_plan *plan = &twotone_plans[p];

		for (h = 0; h < 10 || (plan->ext && plan->ext[h - 10].prefix); h++) {
			const char *ga, *gb;
			char prefix[4];
			int y;

			if (h < 10) {
				if (!plan->block[h][0])
					continue;
				ga = plan->block[h][0];
				gb = plan->block[h][1];
				snprintf(prefix, sizeof(prefix), "%d", h);
			} else {
				ga = plan->ext[h - 10].a;
				gb = plan->ext[h - 10].b;
				snprintf(prefix, sizeof(prefix), "%s", plan->ext[h - 10].prefix);
			}
			if (!strcmp(plan->name, "REACH")) {
				/* 000, 011 .. 099: tone y of group Z1 */
				if (h)
					continue;
				ga = gb = "R1";
			} else if (strcmp(ga, gb))
				continue;
			y = tone_index(group_find(gb), f);
			if (y < 0 || y > 9)
				continue;
			if (n == 6) {
				more++;
				continue;
			}
			l += snprintf(text + l, size - l, "%s %s%s%d%d", n ? "," : ":", plan->name, prefix, y, y);
			n++;
		}
	}
	if (more)
		snprintf(text + l, size - l, " and %d more", more);
}

/* the two tones held fit a format's timing (each within +-25 %) */
static int fits_format(twotone_rx_t *rx)
{
	int i;

	for (i = 0; i < twotone_num_formats; i++) {
		const struct twotone_format *f = &twotone_formats[i];

		if (format_kind(f) == (rx->sub ? 2 : (rx->pg_f2[0] > 0.0)) && fabs(rx->pg_len[0] / f->first - 1.0) <= 0.25 && fabs(rx->pg_len[1] / f->second - 1.0) <= 0.25)
			return 1;
	}
	return 0;
}

/* Two tones that fit no format's timing, a long tone (1.2 s or more) and
 * one shorter than any format's B (Reach fast's 0.2 s, read 0.22..0.28 s
 * on real tapes): the second is speech right after a group call's tone
 * (IQ: a 3.08 s group call, then audio read as 0.16 s of 350 Hz), the
 * long tone is reported alone. */
static void drop_tail(twotone_rx_t *rx)
{
	if (rx->pg_len[0] < 1.2 || rx->pg_len[1] >= 0.2 || fits_format(rx))
		return;
	rx->pg_n = 1;
}

/* A page ended. Strict (no two-tone format chosen, beside the other sets):
 * only a call of a plan in a format's timing, a long tone of the tables, a
 * Quick Call I call; else every page by its tones (Plectron, custom). */
static void page_end(twotone_rx_t *rx)
{
	char text[512];
	double tone[4];

	if (rx->pg_n == 2)
		drop_tail(rx);
	if (rx->pg_n == 2 && rx->pg_f2[0] == 0.0 && rx->pg_f2[1] == 0.0) {
		int nf_fam[3], np_fam[3], family;

		snprintf(text, sizeof(text), "two-tone page %.1f Hz %.2f s + %.1f Hz %.2f s", rx->pg_f1[0], rx->pg_len[0], rx->pg_f1[1], rx->pg_len[1]);
		formats_of(rx->pg_len[0], rx->pg_len[1], rx->sub ? 2 : 0, text, sizeof(text), nf_fam);
		strncat(text, ":", sizeof(text) - strlen(text) - 1);
		plans_of(rx->pg_f1[0], rx->pg_f1[1], text, sizeof(text), np_fam);
		if (plectron_tone(rx->pg_f1[0]) && plectron_tone(rx->pg_f1[1])) {
			strncat(text, "; Plectron tones", sizeof(text) - strlen(text) - 1);
			np_fam[FAMILY_PLECTRON]++;
		}
		if (federal_tone(rx->pg_f1[0]) && federal_tone(rx->pg_f1[1])) {
			size_t l = strlen(text);

			snprintf(text + l, sizeof(text) - l, "; Federal F%d+F%d", federal_tone(rx->pg_f1[0]), federal_tone(rx->pg_f1[1]));
		}
		/* beside the other sets: two long tones (real pages use tones of
		 * no table read and other lengths, e.g. B 2 s), or short ones that
		 * are a table's call in a format's timing (alert beeps after a
		 * page are short tone pairs too) */
		/* (and on real recordings siren steps, each pair with a 0.16 s
		 * tone, drifting tones with B 1.0 and 1.26 s; real pages' B
		 * 2..3 s; the shortest formats' tones 0.2 and 0.25 s read 0.22..0.28 s,
		 * less when another tone follows at once) */
		/* a short page's plan and timing of one family: Reach's timing
		 * with the Reach plan, Plectron's with Plectron's tones, the others
		 * with the Motorola and GE plans (a beacon's 0.2 s tone pairs fit
		 * Reach fast's timing and Motorola's MET plan; an HF tape's 0.32 s
		 * pair NEC D's timing and Plectron's tones). And no A over 4 s: the
		 * longest of the formats is 3 s (an HF tape: 9.9 s) */
		family = (nf_fam[0] && np_fam[0]) || (nf_fam[1] && np_fam[1]) || (nf_fam[2] && np_fam[2]);
		if (!rx->strict || (rx->pg_len[0] <= 4.0 && ((rx->pg_len[0] >= 0.75 && rx->pg_len[1] >= 1.5) || (family && rx->pg_len[0] >= 0.18 && rx->pg_len[1] >= 0.18))))
			rx->report(rx->priv, text, 0, rx->pg_f1, 2, rx->pg_len);
	} else if (rx->pg_n == 2 && rx->pg_f2[0] > 0.0 && rx->pg_f2[1] > 0.0) {
		const struct twotone_group *s;
		int i, nf, ns = 0;

		snprintf(text, sizeof(text), "Quick Call I page %.1f+%.1f Hz %.2f s, %.1f+%.1f Hz %.2f s", rx->pg_f1[0], rx->pg_f2[0], rx->pg_len[0], rx->pg_f1[1], rx->pg_f2[1], rx->pg_len[1]);
		nf = formats_of(rx->pg_len[0], rx->pg_len[1], 1, text, sizeof(text), NULL);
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
			rx->report(rx->priv, text, 1, tone, 4, rx->pg_len);
	} else if (rx->pg_n == 1 && rx->pg_f2[0] == 0.0 && fabs(rx->pg_f1[0] - 1750.0) <= 25.0) {
		/* the repeater access tone (IARU Region 1 VHF Managers Handbook
		 * FM.24; +-25 Hz: ENOTES, secondary), of any length (real
		 * recordings: 0.35..1.9 s, one 0.8 % low) */
		snprintf(text, sizeof(text), "tone burst %.1f Hz %.2f s (1750 Hz repeater access)", rx->pg_f1[0], rx->pg_len[0]);
		rx->report(rx->priv, text, 0, rx->pg_f1, 1, rx->pg_len);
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
				rx->report(rx->priv, text, 1, tone, 2, rx->pg_len);
		} else {
			snprintf(text, sizeof(text), "long tone %.1f Hz %.2f s", rx->pg_f1[0], rx->pg_len[0]);
			group_calls_of(tone[0], rx->pg_len[0], rx->sub ? 2 : 0, text, sizeof(text));
			if (federal_tone(tone[0])) {
				size_t l = strlen(text);

				snprintf(text + l, sizeof(text) - l, "; Federal F%d", federal_tone(tone[0]));
			}
			if (!rx->strict || (rx->pg_len[0] >= 2.5 && table_tone(tone[0])))
				rx->report(rx->priv, text, 0, tone, 1, rx->pg_len);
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
	if (rx->pg_len[0] >= 0.35 * rx->pg_len[1] || fits_format(rx))
		return 0;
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
		/* subaudible: the band's energy (and its edges' main lobes) */
		if (!rx->sub || (k >= rx->low_bin - 2 && k <= rx->high_bin + 2))
			total += p[k];
	}
	/* the frequency of a bin's tone from its phase advance over one step */
#define BIN_FREQ(k) ({ \
	double d = ph[k] - rx->last_phase[k] - 2.0 * M_PI * (k) * TWOTONE_RX_HOP / n; \
	d -= 2.0 * M_PI * floor((d + M_PI) / (2.0 * M_PI)); \
	((k) + d * n / (2.0 * M_PI * TWOTONE_RX_HOP)) * TONE_RATE / n; })
	/* the strongest tone between 250 and 3800 Hz (subaudible: 55..230 Hz),
	 * its main lobe's part of the energy (a pure tone 1.0), then the
	 * strongest outside that lobe */
	for (k = rx->low_bin; k <= rx->high_bin; k++) {
		if (a < 0 || p[k] > p[a])
			a = k;
	}
	for (k = rx->low_bin; k <= rx->high_bin; k++) {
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
	if (valid && !rx->sub && la >= 0.25 && lb >= 0.25 && la + lb >= 0.7) {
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
