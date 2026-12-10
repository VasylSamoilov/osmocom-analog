/* Selective calling: tone sets and the sequential tone detector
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

/* The tone sets of sequential single-tone selective calling: one tone per
 * digit, the second of two equal digits sent as the repeat tone (E). Every
 * value is from a document; where documents differ, each version is its own
 * set, named by its source. Sources (full list: docs/SELCALL.md):
 *   ITU-R M.257-3 (10/95) Annex 1, Table 1: CCIR digits, repeat, timing
 *   TR BOS "Geraete fuer die Funkalarmierung" (03/2000), A 3..A 6, B 5:
 *     ZVEI-1 digits, repeat, 70 ms, decoder tolerances
 *   CML CMX7141 datasheet (2013) Tables 10, 11; MX-COM CMX813 (2000) sec. 6.2;
 *     CML FX203 (1998) Table 1: CCIR, EEA, ZVEI, EIA sets with A-F
 *   Tait T2000 Programming Application User's Manual (2002) Table 2 p.36
 *   Midian "Tone signaling charts" p.4: timing and tolerances per set
 *   Connect Systems Programming Manual (2003) Tables 10-19: paging encoder
 *   Motorola R2001D maintenance manual 68P81060E20 Table 1-2, Fig. 1-2
 *
 * The detector does not depend on the signal level: a step of 5 ms looks at
 * the last window of samples and takes a tone when it holds most of the
 * window's energy (a part TONE_DOMINANCE) and stands out from the other
 * tones of the set; its frequency is measured from the phase advance between
 * two steps and must be within the set's tolerance. Runs of one tone are
 * measured in steps and taken as a digit when their length fits the set's
 * tone period. */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>
#include "tone.h"

/* RX: the part of the window's energy in one tone to take it (1.0 = a pure
 * tone); measured 2026-12-09: a real off-air ZVEI call 0.77..0.87, the
 * tone changes and noise below */
#define TONE_DOMINANCE		0.5
/* RX: the tone's energy against the next strongest of the set */
#define TONE_SEPARATION		4.0
/* RX: a run of one tone is measured in steps; to the encoder's tolerance of
 * the tone period this much is added for the measurement (no source gives a
 * decoder window for most sets: TR BOS B 5.1 does for ZVEI-1, 50..90 ms) */
#define TONE_MEASURE_MS		10.0
/* RX: a tone whose frequency moved by this part of the tolerance over its
 * run glides; a sequence of only gliding tones (all the same way) is no
 * call. Measured 2026-12-09 on the 591 readings of every set on the real
 * recordings: a tone's move at most 0.36, all tones of a reading the same
 * way at most 0.04 (0.13 with the frequency averaged over a window's
 * length of steps); a slide through EEA's tones 0.88..1.72 in each (before
 * the averaging; with it a slide up through EEA and one through ZVEI-1's
 * digits are still read without this rule: test_selcall_tone) */
#define TONE_GLIDE		0.5
/* RX: no tone for this long (or more) ends a sequence */
#define TONE_END_MS(sys)	((sys)->tone_ms > 30.0 ? (sys)->tone_ms : 30.0)

#define ZVEI_DIGITS	2400.0, 1060.0, 1160.0, 1270.0, 1400.0, 1530.0, 1670.0, 1830.0, 2000.0, 2200.0
#define DZVEI_DIGITS	2200.0, 970.0, 1060.0, 1160.0, 1270.0, 1400.0, 1530.0, 1670.0, 1830.0, 2000.0
#define CCIR_DIGITS	1981.0, 1124.0, 1197.0, 1275.0, 1358.0, 1446.0, 1540.0, 1640.0, 1747.0, 1860.0

/*                                                    A       B       C       D       E (repeat) F */
const struct tone_system tone_systems[] = {
	{ "zvei1", NULL, "ZVEI-1 (5-tone, Germany; BOS alerting)",
	  "digits, repeat: TR BOS 03/2000 A 3; 70 ms: A 4.1; decoder +-2 %, not under 50 or over 90 ms: B 5.1; A-F: CMX7141 Tbl 11, CMX813, Tait T2000 Tbl 2",
	  { ZVEI_DIGITS, 2800.0, 810.0, 970.0, 885.0, 2600.0, 680.0 }, 70.0, 10.0, 140.0, 5, 0.020, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "zvei2", NULL, "ZVEI-2 (CML, Midian table)",
	  "CMX7141 Tbl 11 'ZVEI 2', CMX813, Midian p.4 (Tait T2000: B 825); 70 +-15 ms, +-1.5 %: Midian p.4",
	  { ZVEI_DIGITS, 885.0, 810.0, 740.0, 680.0, 970.0, 2600.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "zvei2-tait", NULL, "ZVEI-2 (Tait table: B 825 Hz)",
	  "Tait T2000 Programming Application Tbl 2 'ZVEI-II'; timing as zvei2",
	  { ZVEI_DIGITS, 885.0, 825.0, 740.0, 680.0, 970.0, 2600.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "zvei2-wavecom", NULL, "ZVEI-2 (Wavecom table: lowered digits)",
	  "Wavecom decoder help zvei2.htm (secondary: a monitoring decoder's description); timing as zvei2",
	  { DZVEI_DIGITS, 2600.0, 2800.0, 810.0, 886.0, 2400.0, 0.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "zvei3-tait", NULL, "ZVEI-3 (Tait table: ZVEI-1 digits, repeat 970 Hz)",
	  "Tait T2000 Programming Application Tbl 2 'ZVEI-III'; timing as zvei1",
	  { ZVEI_DIGITS, 885.0, 810.0, 2800.0, 680.0, 970.0, 2600.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "pzvei", NULL, "PZVEI",
	  "CMX813, Tait T2000 Tbl 2, Midian p.4; 70 +-15 ms, +-1.5 %: Midian p.4",
	  { ZVEI_DIGITS, 970.0, 810.0, 2800.0, 885.0, 2600.0, 680.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "zvei3", NULL, "ZVEI-3 (Midian table: DZVEI digits, A 885 Hz)",
	  "Midian p.4 'ZVEI3' column (A 885, E 2400; no B, C, D, F), the same in Unication G1 PPS and BTECH/Wouxun CPS 'ZVEI3'; timing as dzvei (CML's ZVEI3 is dzvei, Tait's ZVEI-III zvei3-tait)",
	  { DZVEI_DIGITS, 885.0, 0.0, 0.0, 0.0, 2400.0, 0.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "dzvei", NULL, "DZVEI, depressed ZVEI (= ZVEI-3 of CML)",
	  "CMX813 p.14 'ZVEI3/DZVEI', Tait T2000 Tbl 2, Midian p.4 DZVEI (A 825, some 885; Midian's own ZVEI3 column: A 885); 70 +-15 ms, +-1.5 %: Midian p.4 (Motorola's 'Modified ZVEI': same digits, other special tones: modified-zvei)",
	  { DZVEI_DIGITS, 825.0, 740.0, 2600.0, 885.0, 2400.0, 680.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "modified-zvei", NULL, "Motorola 'ZVEI MOD' (Modified ZVEI)",
	  "Motorola R-2600 operator manual Tbl B-6 'Select V Frequencies' (G 885 = A, B 810, C 2600, D 2800, F 930, R 2400; 70 ms; digits also R2001D Tbl 1-2); tolerance as dzvei",
	  { DZVEI_DIGITS, 885.0, 810.0, 2600.0, 2800.0, 2400.0, 930.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "zvei-french", NULL, "Motorola 'ZVEI FRENCH'",
	  "Motorola R-2600 operator manual Tbl B-6 (ZVEI-1 digits; G 885 = A, B 810, C 2600, D 2800, F 930, R 970; 70 ms; the GM300 sales guide names 'French ZVEI'); tolerance as zvei2",
	  { ZVEI_DIGITS, 885.0, 810.0, 2600.0, 2800.0, 970.0, 930.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "ap369", NULL, "AP-369 (Kenwood: Denmark, Sweden)",
	  "Kenwood KPG-28D/32D programming manual App. C p.108 (A 770, B 740, repeat 2960; no C, D, F), regions p.46; 70 ms; tolerance: none given, ZVEI's +-1.5 % used",
	  { 980.0, 1190.0, 1380.0, 1600.0, 1800.0, 2010.0, 2220.0, 2410.0, 2590.0, 2820.0, 770.0, 740.0, 0.0, 0.0, 2960.0, 0.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "pdzvei", NULL, "PDZVEI",
		  "Midian p.4, Wavecom pdzvei.htm (A 825, B 886, C 2600, D 856, E 2400; F 680: Wavecom only); digits as dzvei (also Connect p.25); timing as dzvei",
	  { DZVEI_DIGITS, 825.0, 886.0, 2600.0, 856.0, 2400.0, 680.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "ccir1", "ccir", "CCIR-1 (100 ms)",
	  "digits, repeat: ITU-R M.257-3 Tbl 1; A-F: CMX7141 Tbl 11, CMX813, Tait T2000 Tbl 2; 100 +-10 ms: Midian p.4; decode +-1 %: Midian p.4, FX203 p.7",
	  { CCIR_DIGITS, 2400.0, 930.0, 2247.0, 991.0, 2110.0, 1055.0 }, 100.0, 10.0, 290.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "ccir2", NULL, "CCIR-2 (70 ms)",
	  "table as ccir1; 70 +-15 ms: Midian p.4, Connect p.27, Motorola R2001D 'CCIR (70 ms)'",
	  { CCIR_DIGITS, 2400.0, 930.0, 2247.0, 991.0, 2110.0, 1055.0 }, 70.0, 15.0, 290.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "ccirh", NULL, "CCIRH, CCIR at 20 ms (IFR)",
	  "IFR COM-120C manual p.6-11, FM/AM-1200S p.5-15a: CCIR digits, repeat 2110, group 2400 (= A), 20 ms; tolerance as ccir1, the period's +-10 % (program's choice)",
	  { CCIR_DIGITS, 2400.0, 0.0, 0.0, 0.0, 2110.0, 0.0 }, 20.0, 2.0, 100.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "ccirh4", NULL, "CCIRH4, CCIR at 40 ms (IFR)",
	  "IFR COM-120C manual p.6-11: CCIR digits, repeat 2110, group 2400 (= A), 40 ms; tolerance as eea",
	  { CCIR_DIGITS, 2400.0, 0.0, 0.0, 0.0, 2110.0, 0.0 }, 40.0, 4.0, 100.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "pccir", NULL, "PCCIR (100 ms; A 1050, C 2400 Hz)",
	  "Midian p.4, Wavecom pccir.htm (A 1050, B 930, C 2400, D 991, E 2110; no F); digits as ccir1 (also Connect p.26); 100 +-10 ms, decode +-1 %: Midian p.4",
	  { CCIR_DIGITS, 1050.0, 930.0, 2400.0, 991.0, 2110.0, 0.0 }, 100.0, 10.0, 290.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "ericsson-c700", NULL, "CCIR, Ericsson C700 (100 ms, first tone 700 ms)",
	  "Ericsson 'Kodningsbeskrivning' C700 ETOSS R3A (1997) sec. 15.1.1 (100 ms; first tone 700 ms; sync after 300 ms; a tone at most 3 s), 15.1.2 (CCIR; Q 2400, T 930, D 2247, S 991, R 2110 = A-E); tolerance as ccir1",
	  { CCIR_DIGITS, 2400.0, 930.0, 2247.0, 991.0, 2110.0, 0.0 }, 100.0, 10.0, 290.0, 5, 0.010, 0.0, 700.0, 300.0, 3000.0, 0 },
	{ "eea", NULL, "EEA (40 ms; CML table)",
	  "digits as CCIR; A-F: CMX7141 Tbls 10, 11, CMX813 (C 2247, F 2400; Midian, Tait: eea-tait); 40 +-4 ms: Midian p.4; decode +-1 %: Midian p.4, FX203 p.7",
	  { CCIR_DIGITS, 1055.0, 930.0, 2247.0, 991.0, 2110.0, 2400.0 }, 40.0, 4.0, 100.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "eea-tait", NULL, "EEA (Tait, Midian table: C 2400, F 2247)",
	  "Tait T2000 Tbl 2, Midian p.4; timing as eea",
	  { CCIR_DIGITS, 1055.0, 930.0, 2400.0, 991.0, 2110.0, 2247.0 }, 40.0, 4.0, 100.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "eia", NULL, "EIA (US 5/6-tone, Motorola 5/6 Tone)",
	  "CMX7141 Tbl 11, CMX813 pp.13-15 (Midian p.4, Tait Tbl 2: B 2433, D 2292, F 1091), Motorola R2001D Tbl 1-2 (digits, R 459, X 2010); 33 ms: Midian p.4, R2001D Fig. 1-2; decode +-16 Hz: Midian p.4",
	  { 600.0, 741.0, 882.0, 1023.0, 1164.0, 1305.0, 1446.0, 1587.0, 1728.0, 1869.0, 2151.0, 2435.0, 2010.0, 2295.0, 459.0, 0.0 }, 33.0, 0.5, 100.0, 5, 0.0, 16.0, 0.0, 0.0, 0.0, 0 },
	{ "eia-tait", NULL, "EIA (Tait, Midian table: B 2433, D 2292, F 1091)",
	  "Tait T2000 Tbl 2, Midian p.4 (also en.wikipedia 'Selcall'); timing and tolerance as eia",
	  { 600.0, 741.0, 882.0, 1023.0, 1164.0, 1305.0, 1446.0, 1587.0, 1728.0, 1869.0, 2151.0, 2433.0, 2010.0, 2292.0, 459.0, 1091.0 }, 33.0, 0.5, 100.0, 5, 0.0, 16.0, 0.0, 0.0, 0.0, 0 },
	{ "natel", NULL, "NATEL",
	  "Tait T2000 Tbl 2, Midian p.4 (A-F; Wavecom natel.htm differs), Connect p.30 (digits, repeat 1805); 70 ms: Midian, Connect (tolerance: none given, ZVEI's +-1.5 % used)",
	  { 1633.0, 631.0, 697.0, 770.0, 852.0, 941.0, 1040.0, 1209.0, 1336.0, 1477.0, 1995.0, 571.0, 2205.0, 2437.0, 1805.0, 2694.0 }, 70.0, 15.0, 300.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "modat", NULL, "MODAT (Motorola 7-tone ANI/status)",
	  "Connect p.32, Midian p.4 (9 = 1987.5; Wavecom 1937.5); 40 +-5 ms: Midian (frequency tolerance: none given, 1 % used)",
	  { 637.5, 787.5, 937.5, 1087.5, 1237.5, 1387.5, 1537.5, 1687.5, 1837.5, 1987.5, 0.0, 0.0, 0.0, 0.0, 487.5, 0.0 }, 40.0, 5.0, 300.0, 7, 0.010, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "euro", NULL, "EURO (the Eurosignal tone set; the network itself: program eurosignal)",
	  "Connect p.29, Midian p.4 (digits, repeat); 100 ms (frequency tolerance: none given, 1 % used)",
	  { 979.8, 903.1, 832.5, 767.4, 707.4, 652.0, 601.0, 554.0, 510.7, 470.8, 0.0, 0.0, 0.0, 0.0, 1062.9, 0.0 }, 100.0, 10.0, 300.0, 6, 0.010, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "ccitt", NULL, "CCITT 5-tone (one secondary source only)",
	  "Wavecom ccitt.htm only (no CCITT/ITU-T document defines it; it prints digit 7 twice, no F); 100 ms (frequency tolerance: none given, 1 % used)",
	  { 400.0, 697.0, 770.0, 852.0, 941.0, 1209.0, 1335.0, 1477.0, 1633.0, 1800.0, 1900.0, 2000.0, 2100.0, 2200.0, 2300.0, 0.0 }, 100.0, 10.0, 300.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "vdew", NULL, "VDEW 5-tone (one secondary source only)",
	  "Wavecom vdew.htm only (not ZVEI-VDEW, a 1200 Bd FFSK system); digits and repeat only: its D 2300 Hz is 0.9 % from digit 0 2280 Hz (A-C 2000, 2100, 2200 not taken either); 100 ms (frequency tolerance: none given, 1 % used)",
	  { 2280.0, 370.0, 450.0, 550.0, 675.0, 825.0, 1010.0, 1240.0, 1520.0, 1860.0, 0.0, 0.0, 0.0, 0.0, 2400.0, 0.0 }, 100.0, 10.0, 300.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 0 },
	/* Kenwood KPG-28D/32D programming manual App. C p.108, its tone set
	 * table (A group, C remote close, E repeat; no F): only where its
	 * special tones differ from the sets above by more than a decoder's
	 * tolerance; no timing tolerance given: the base set's */
	{ "dzvei-kenwood", NULL, "DZVEI (Kenwood table: A 2600, B 2800, C 886, D 810 Hz)",
	  "Kenwood KPG-28D/32D App. C p.108 'DZVEI' (as Wavecom's zvei2 with C and D swapped); timing as dzvei",
	  { DZVEI_DIGITS, 2600.0, 2800.0, 886.0, 810.0, 2400.0, 0.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "pdzvei-kenwood", NULL, "PDZVEI (Kenwood table: D 2800 Hz)",
	  "Kenwood KPG-28D/32D App. C p.108 'PDZVEI' (A 825, B 886, C 2600, D 2800, E 2400; Midian, Wavecom: D 856); timing as dzvei",
	  { DZVEI_DIGITS, 825.0, 886.0, 2600.0, 2800.0, 2400.0, 0.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "zvei2-kenwood", NULL, "ZVEI-2 (Kenwood table: C 2600, D 2800 Hz)",
	  "Kenwood KPG-28D/32D App. C p.108 'ZVEI2' (A 886, B 810, C 2600, D 2800, E 970; CML, Tait, Midian: C 740, D 680); timing as zvei2",
	  { ZVEI_DIGITS, 886.0, 810.0, 2600.0, 2800.0, 970.0, 0.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	{ "kenwood", NULL, "Kenwood's own tone set (the default of its programmable set)",
	  "Kenwood KPG-28D/32D App. C p.108 'Kenw' (digits 815..1657, A 1939, B 2270, C 2098, D 2457, E 1792), sec. 6.7.5 (programmable); 70 ms; tolerance: none given, ZVEI's +-1.5 % used",
	  { 815.0, 882.0, 954.0, 1032.0, 1117.0, 1209.0, 1308.0, 1415.0, 1531.0, 1657.0, 1939.0, 2270.0, 2098.0, 2457.0, 1792.0, 0.0 }, 70.0, 15.0, 140.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 0 },
	/* vendors' other special tones (A-F) of a set whose digits and repeat
	 * are the same: with -Y only (without -Y the base set reads their
	 * calls); timing and tolerance of the base set */
	{ "zvei1-motorola", NULL, "ZVEI-1 (Motorola table: F 930 Hz)",
	  "Motorola R-2600 operator manual Tbl B-6 'ZVEI STD' (G 2800 = A, B 810, C 970, D 885, F 930, R 2600; zvei1: F 680); Storno CQP8000 p.63 the same G, R; timing as zvei1",
	  { ZVEI_DIGITS, 2800.0, 810.0, 970.0, 885.0, 2600.0, 930.0 }, 70.0, 10.0, 140.0, 5, 0.020, 0.0, 0.0, 0.0, 0.0, 1 },
	{ "ccir1-motorola", NULL, "CCIR-1 (Motorola table: F 873 Hz)",
	  "Motorola R-2600 Tbl B-6 'CCIR STD' (G 2400 = A, B 930, C 2247, D 991, F 873, R 2110; ccir1: F 1055); timing as ccir1",
	  { CCIR_DIGITS, 2400.0, 930.0, 2247.0, 991.0, 2110.0, 873.0 }, 100.0, 10.0, 290.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 1 },
	{ "ccir2-motorola", NULL, "CCIR-2, 70 ms (Motorola table: F 873 Hz)",
	  "Motorola R-2600 Tbl B-6 'CCIR 70MS' (as CCIR STD at 70 ms); timing as ccir2",
	  { CCIR_DIGITS, 2400.0, 930.0, 2247.0, 991.0, 2110.0, 873.0 }, 70.0, 15.0, 290.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 1 },
	{ "eea-motorola", NULL, "EEA (Motorola table: F 873 Hz)",
	  "Motorola R-2600 Tbl B-6 'EEAA' (G 1055 = A, B 930, C 2247, D 991, F 873, R 2110; eea: F 2400); timing as eea",
	  { CCIR_DIGITS, 1055.0, 930.0, 2247.0, 991.0, 2110.0, 873.0 }, 40.0, 4.0, 100.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 1 },
	{ "pccir-kenwood", NULL, "PCCIR (Kenwood table: A 1055 Hz)",
	  "Kenwood KPG-28D/32D App. C p.108 'PCCIR' (A 1055, B 930, C 2400, D 991, E 2110; Midian, Wavecom: A 1050; Simoco SRP8000 Tbl 1.3 ST-500 CCIR: A 1055, C 2400, E 2110); timing as pccir",
	  { CCIR_DIGITS, 1055.0, 930.0, 2400.0, 991.0, 2110.0, 0.0 }, 100.0, 10.0, 290.0, 5, 0.010, 0.0, 0.0, 0.0, 0.0, 1 },
	{ "natel-kenwood", NULL, "NATEL (Kenwood table: B 600, C 1995, D 2205 Hz)",
	  "Kenwood KPG-28D/32D App. C p.108 'Natel' (A 1633, B 600, C 1995, D 2205, E 1805; = Wavecom natel.htm's specials; Tait, Midian: natel); its A 1633 is digit 0's tone: left out; timing as natel",
	  { 1633.0, 631.0, 697.0, 770.0, 852.0, 941.0, 1040.0, 1209.0, 1336.0, 1477.0, 0.0, 600.0, 1995.0, 2205.0, 1805.0, 0.0 }, 70.0, 15.0, 300.0, 5, 0.015, 0.0, 0.0, 0.0, 0.0, 1 },
};

const int tone_num_systems = sizeof(tone_systems) / sizeof(tone_systems[0]);

/* Zetron Model 15P operator's manual, Table 7-7 "Five-Tone Groups and
 * Timings" and "5/6-Tone Format" (p. 7-5): capcode [p] xxxxx [e], p the
 * preamble digit (690 ms, then the gap), e 1 = first address, 2 = second
 * address (the X tone after the 5 tones). Motorola R2001D Fig. 1-2 (EIA
 * '5/6 Tone': 690 ms preamble, intercall space 64 +-10 ms, 'Tone X slot'
 * 64 +-10 ms) and Midian p.4 (EIA: 690 ms preamble plus 45 ms gap, for
 * battery save) agree. */
const struct tone_paging tone_pagings[] = {
	{ "eia-paging", "Motorola 5/6-tone paging (EIA tones)", "Zetron 15P Tbl 7-7; Motorola R2001D Fig. 1-2; Midian p.4", "eia", 690.0, 65.0, 2010.0, 65.0 },
	{ "eia-paging-motorola", "Motorola Decimal Digital 5/6-tone paging (Metro-Page; Motorola's timing)", "Motorola TLE-79 Fig. 3 p.3 (preamble 690 ms, 45 ms gap, five 33 ms tones, X 2010 Hz 52 ms; Zetron: gap and X 65 ms); KeyNote '5/6 Tone Decimal Digital'", "eia", 690.0, 45.0, 2010.0, 52.0 },
	{ "ccir-paging", "5/6-tone paging, CCIR tones", "Zetron 15P Tbl 7-7", "ccir1", 690.0, 65.0, 2247.0, 100.0 },
	{ "zvei-paging", "5/6-tone paging, ZVEI tones", "Zetron 15P Tbl 7-7 (X 2796 Hz)", "zvei1", 690.0, 65.0, 2796.0, 70.0 },
	{ "eea-paging", "5/6-tone paging, EEA tones", "Zetron 15P Tbl 7-7", "eea", 690.0, 100.0, 1055.0, 40.0 },
};
const int tone_num_pagings = sizeof(tone_pagings) / sizeof(tone_pagings[0]);

/* Zetron 15P p.7-5, "Dual addressing sends single address tones for even
 * numbered pager entries and sends the extra dual address tone for odd
 * numbered pager entries. The actual address sent is always even": an odd
 * number is the second address of the even pager below it */
int tone_paging_dual_encode(const char *number, int pre, char *code)
{
	size_t len = strlen(number);

	if (len != (size_t)(5 + pre) || strspn(number, "0123456789") != len)
		return -1;
	strcpy(code, number);
	if ((number[len - 1] - '0') & 1) {
		code[len - 1]--;
		code[len] = '2';
		code[len + 1] = '\0';
	}
	return 0;
}

int tone_paging_dual_decode(const char *reading, int pre, char *number)
{
	size_t len = strlen(reading);

	strcpy(number, reading);
	/* an even address and the X tone: the odd number above it */
	if (len == (size_t)(6 + pre) && reading[len - 1] == '2' && !((reading[len - 2] - '0') & 1)) {
		number[len - 2]++;
		number[len - 1] = '\0';
		return 0;
	}
	/* an odd address without the X tone is no number of dual addressing:
	 * written as Zetron's extra digit form, first address ('1'), so it is
	 * not the odd number (the even address and X) */
	if (len == (size_t)(5 + pre) && ((reading[len - 1] - '0') & 1)) {
		number[len] = '1';
		number[len + 1] = '\0';
		return -1;
	}
	return 0;
}

const struct tone_paging *tone_paging_find(const char *name)
{
	int i;

	for (i = 0; i < tone_num_pagings; i++) {
		if (!strcasecmp(tone_pagings[i].name, name))
			return &tone_pagings[i];
	}
	return NULL;
}

static int name_in_list(const char *name, const char *list)
{
	size_t len = strlen(name);
	const char *p = list;

	while (p && *p) {
		const char *end = strchr(p, ',');
		size_t n = end ? (size_t)(end - p) : strlen(p);

		if (n == len && !strncasecmp(p, name, n))
			return 1;
		p = end ? end + 1 : NULL;
	}
	return 0;
}

const struct tone_system *tone_system_find(const char *name)
{
	int i;

	for (i = 0; i < tone_num_systems; i++) {
		if (!strcasecmp(tone_systems[i].name, name) || name_in_list(name, tone_systems[i].aliases))
			return &tone_systems[i];
	}
	return NULL;
}

void tone_system_list(void)
{
	static const char names[] = "0123456789ABCDEF";
	int i, k;

	for (i = 0; i < tone_num_systems; i++) {
		const struct tone_system *sys = &tone_systems[i];

		printf("%s%s%s: %s\n", sys->name, sys->aliases ? " (also " : "", sys->aliases ? sys->aliases : "", sys->title);
		if (sys->aliases)
			printf("    (the names after 'also' are the same table)\n");
		printf("    ");
		for (k = 0; k < TONE_SYMBOLS; k++) {
			if (sys->freq[k] > 0.0)
				printf("%c=%.1f%s ", names[k], sys->freq[k], k == TONE_REPEAT ? "(repeat)" : "");
		}
		if (sys->accept_hz > 0.0)
			printf("\n    %.0f ms, %d digits, RX +-%.0f Hz\n", sys->tone_ms, sys->digits, sys->accept_hz);
		else
			printf("\n    %.0f ms, %d digits, RX +-%.1f %%\n", sys->tone_ms, sys->digits, sys->accept * 100.0);
		printf("    Source: %s\n", sys->source);
	}
	printf("5/6-tone paging (a call is [p]xxxxx[e]: p the preamble digit with --preamble, e 1 = first address, 2 = second: the X tone):\n");
	for (i = 0; i < tone_num_pagings; i++) {
		const struct tone_paging *pg = &tone_pagings[i];

		printf("%s: %s: set %s, preamble %.0f ms, gap %.0f ms, X %.0f Hz %.0f ms. Source: %s\n", pg->name, pg->title, pg->set, pg->preamble_ms, pg->gap_ms, pg->x_freq, pg->x_ms, pg->source);
	}
}

/* the RX windows of a set must not overlap (a tone matches one symbol) */
int tone_system_check(const struct tone_system *sys)
{
	int a, b;

	if (sys->freq[TONE_REPEAT] <= 0.0)
		return -1;
	for (a = 0; a < TONE_SYMBOLS; a++) {
		if (sys->freq[a] <= 0.0)
			continue;
		for (b = a + 1; b < TONE_SYMBOLS; b++) {
			if (sys->freq[b] <= 0.0)
				continue;
			if (fabs(sys->freq[a] - sys->freq[b]) <= TONE_ACCEPT_HZ(sys, sys->freq[a]) + TONE_ACCEPT_HZ(sys, sys->freq[b]))
				return -1;
		}
	}
	return 0;
}

static int symbol_of(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	return -1;
}

int tone_encode(const struct tone_system *sys, const char *code, int *symbols, int max)
{
	int n = 0, s;

	for (; *code; code++) {
		s = symbol_of(*code);
		if (s < 0 || sys->freq[s] <= 0.0 || n == max)
			return -1;
		/* the second of two equal digits: the repeat tone */
		if (n > 0 && symbols[n - 1] == s && s != TONE_REPEAT)
			s = TONE_REPEAT;
		symbols[n++] = s;
	}
	return n;
}

int tone_detector_init(tone_detector_t *det, const struct tone_system *sys, void (*report)(void *priv, const struct tone_system *sys, const char *code, double freq_err), void *priv)
{
	double spacing = 1e9, win_ms;
	int a, b, n;

	memset(det, 0, sizeof(*det));
	det->sys = sys;
	det->report = report;
	det->priv = priv;
	for (a = 0; a < TONE_SYMBOLS; a++) {
		for (b = a + 1; b < TONE_SYMBOLS; b++) {
			if (sys->freq[a] > 0.0 && sys->freq[b] > 0.0 && fabs(sys->freq[a] - sys->freq[b]) < spacing)
				spacing = fabs(sys->freq[a] - sys->freq[b]);
		}
	}
	/* long enough to tell the closest tones apart (1.5 bins of the
	 * window), short against the tone */
	win_ms = 1500.0 / spacing;
	if (win_ms > 0.6 * sys->tone_ms) {
		win_ms = 0.6 * sys->tone_ms;
		/* too short to tell the closest tones apart by their energy
		 * (they are closer than 1500 / window): by the frequency */
		if (1000.0 / win_ms > spacing)
			det->short_win = 1;
	}
	/* steps of at most a twelfth of the tone (5 ms at most): a tone's
	 * length is measured in steps */
	det->hop = (int)(sys->tone_ms * TONE_RATE / 1000.0 / 12.0);
	if (det->hop > TONE_HOP)
		det->hop = TONE_HOP;
	if (det->hop < 8)
		det->hop = 8;
	n = (int)(win_ms * TONE_RATE / 1000.0);
	if (n > TONE_MAX_WINDOW)
		n = TONE_MAX_WINDOW;
	if (n < 2 * det->hop)
		n = 2 * det->hop;
	det->window = n;
	/* the frequency is the mean of the steps' phase advances over a
	 * window's length (the phase of windows that do not overlap: their
	 * noise is independent) */
	det->lag = (n + det->hop - 1) / det->hop;
	if (det->lag > TONE_LAG_MAX)
		det->lag = TONE_LAG_MAX;
	det->win = calloc(n, sizeof(*det->win));
	if (!det->win)
		return -1;
	for (a = 0; a < n; a++)
		det->win[a] = 0.5 - 0.5 * cos(2.0 * M_PI * (a + 0.5) / n);
	for (a = 0; a < TONE_SYMBOLS; a++) {
		det->cosw[a] = cos(2.0 * M_PI * sys->freq[a] / TONE_RATE);
		det->sinw[a] = sin(2.0 * M_PI * sys->freq[a] / TONE_RATE);
	}
	/* each tone's rotation at each sample of the window: the recursion
	 * the step ran per window, once (the same values in the same order) */
	for (a = 0; a < TONE_SYMBOLS; a++) {
		if (sys->freq[a] > 0.0)
			det->sym_of[det->ns++] = a;
	}
	/* [sample][TONE_SYMBOLS]: the set's tones first, the rest zero */
	det->rot_c = calloc(n * TONE_SYMBOLS, sizeof(*det->rot_c));
	det->rot_s = calloc(n * TONE_SYMBOLS, sizeof(*det->rot_s));
	if (!det->rot_c || !det->rot_s)
		return -1;
	for (b = 0; b < det->ns; b++) {
		double c = 1.0, s = 0.0, t;
		int k = det->sym_of[b];

		for (a = 0; a < n; a++) {
			det->rot_c[a * TONE_SYMBOLS + b] = c;
			det->rot_s[a * TONE_SYMBOLS + b] = s;
			t = c * det->cosw[k] - s * det->sinw[k];
			s = s * det->cosw[k] + c * det->sinw[k];
			c = t;
		}
	}
	det->run_sym = -1;
	return 0;
}

int tone_detector_set_paging(tone_detector_t *det, const struct tone_paging *pg)
{
	int k;

	det->pg = pg;
	det->pre_sym = -1;
	det->x_sym = -1;
	for (k = 0; k < TONE_SYMBOLS; k++) {
		if (det->sys->freq[k] > 0.0 && fabs(pg->x_freq - det->sys->freq[k]) <= TONE_ACCEPT_HZ(det->sys, det->sys->freq[k]))
			det->x_sym = k;
	}
	return (det->x_sym < 0) ? -1 : 0;
}

void tone_detector_exit(tone_detector_t *det)
{
	free(det->win);
	det->win = NULL;
	free(det->rot_c);
	free(det->rot_s);
	det->rot_c = det->rot_s = NULL;
}

static void sequence_end(tone_detector_t *det)
{
	static const char names[] = "0123456789ABCDEF";
	char code[TONE_MAX_DIGITS + 1];
	int i, s, prev = -1;

	/* every tone moved the same way (TONE_GLIDE): a slide through the
	 * set's tones (a whistle, a voice), no call (a DTMF jamming tape: EEA
	 * '21ADB', a slide from 1230 to 915 Hz in 0.25 s) */
	if (det->seq_len && (det->seq_glide_up == det->seq_len || det->seq_glide_down == det->seq_len))
		det->seq_bad = 1;
	det->seq_glide_up = det->seq_glide_down = 0;

	/* 5/6-tone paging: exactly the 5 address tones */
	if (det->pg) {
		if (!det->seq_bad && det->seq_len == 5) {
			int n = 0;

			if (det->pre_sym >= 0)
				code[n++] = names[det->pre_sym];
			for (i = 0; i < 5; i++) {
				s = det->seq[i];
				if (s == TONE_REPEAT) {
					if (prev < 0)
						break;
					s = prev;
				}
				if (s > 9)
					break;
				code[n++] = names[s];
				prev = s;
			}
			if (det->x_seen)
				code[n++] = '2';
			code[n] = '\0';
			if (i == 5)
				det->report(det->priv, det->sys, code, det->seq_freq_err);
		}
		det->pre_sym = -1;
		det->x_seen = 0;
		det->seq_len = 0;
		det->seq_bad = 0;
		det->seq_freq_err = 0.0;
		return;
	}
	if (!det->seq_bad && det->seq_len >= det->sys->digits) {
		for (i = 0; i < det->seq_len; i++) {
			s = det->seq[i];
			if (s == TONE_REPEAT) {
				/* the repeat tone repeats the digit before it */
				if (prev < 0)
					break;
				s = prev;
			}
			code[i] = names[s];
			prev = s;
		}
		code[i] = '\0';
		if (i == det->seq_len)
			det->report(det->priv, det->sys, code, det->seq_freq_err);
	}
	det->seq_len = 0;
	det->seq_bad = 0;
	det->seq_freq_err = 0.0;
}

/* a run of one tone ended (or of no tone, sym < 0) */
static void run_end(tone_detector_t *det)
{
	const struct tone_system *sys = det->sys;
	/* the tone holds most of the window for its length less about half
	 * the window: that half is added (measured on the test tones) */
	double ms = (det->run_steps * det->hop + det->window / 2.0) * 1000.0 / TONE_RATE;
	double min = sys->tone_ms - sys->tone_tol_ms - TONE_MEASURE_MS;
	double max = sys->tone_ms + sys->tone_tol_ms + TONE_MEASURE_MS;

	if (det->run_sym < 0)
		return;
	if (det->pg) {
		/* the preamble digit (690 +-24 ms: R2001D Fig. 1-2), before the
		 * address */
		if (!det->seq_len && det->run_sym <= 9 && fabs(ms - det->pg->preamble_ms) <= 24.0 + TONE_MEASURE_MS) {
			det->pre_sym = det->run_sym;
			det->pre_gap_steps = 0;
			det->seq_bad = 0;
			det->gap_steps = 0;
			return;
		}
		/* the X tone after the 5 address tones, its own length (the
		 * set's tolerance; R2001D: the X slot 64 +-10 ms) */
		if (det->seq_len == 5 && !det->x_seen && det->run_sym == det->x_sym && fabs(ms - det->pg->x_ms) <= sys->tone_tol_ms + TONE_MEASURE_MS) {
			det->x_seen = 1;
			det->gap_steps = 0;
			return;
		}
	}
	/* a short run: a tone change or noise, not a tone of the set */
	if (ms < min) {
		/* in a sequence it counts as no tone */
		det->gap_steps += det->run_steps;
		return;
	}
	/* a set with a long first tone: taken as the first digit */
	if (!det->seq_len && sys->first_max_ms > 0.0 && ms >= sys->first_min_ms && ms <= sys->first_max_ms)
		max = sys->first_max_ms;
	if (ms > max || det->seq_len == TONE_MAX_DIGITS) {
		/* too long for the set: no sequence of this set */
		det->seq_bad = 1;
	} else if (det->seq_len && det->seq[det->seq_len - 1] == det->run_sym) {
		/* the same tone twice in a row: no encoder sends it (the second
		 * of two equal digits is the repeat tone); a steady tone at the
		 * edge of the window, cut into pieces by the measurement crossing
		 * the edge (a real alert tone of 707.3 Hz read as NATEL '22222':
		 * digit 2 697 Hz, +1.45 %) */
		det->seq_bad = 1;
	} else {
		double err = fabs(det->run_freq_sum / det->run_freq_n / sys->freq[det->run_sym] - 1.0);
		int n = det->run_freq_n;

		/* how far the tone's frequency moved over its run (the slope of
		 * a line through the steps' frequencies): an encoder's tone is
		 * steady, a slide through the set's tones moves by about one to
		 * two tolerances in each */
		if (n >= 3) {
			double slope = (det->run_kf_sum - (n - 1) / 2.0 * det->run_freq_sum) / (n * ((double)n * n - 1.0) / 12.0);
			double move = slope * (n - 1) / TONE_ACCEPT_HZ(sys, sys->freq[det->run_sym]);

			if (move >= TONE_GLIDE)
				det->seq_glide_up++;
			else if (move <= -TONE_GLIDE)
				det->seq_glide_down++;
		}
		det->seq[det->seq_len++] = det->run_sym;
		if (err > det->seq_freq_err)
			det->seq_freq_err = err;
	}
	det->gap_steps = 0;
}

/* a step without a tone: a gap this long ends the sequence; with none in
 * progress it clears the mark of a tone too long for the set (a whistle, a
 * tone in speech), so the next call is read */
static void gap(tone_detector_t *det)
{
	/* a preamble digit not followed by the address within twice the
	 * gap: forgotten */
	if (det->pg && det->pre_sym >= 0 && !det->seq_len
	 && ++det->pre_gap_steps * 1000.0 * det->hop / TONE_RATE > 2.0 * det->pg->gap_ms + TONE_MEASURE_MS)
		det->pre_sym = -1;
	det->gap_steps++;
	if (det->gap_steps * 1000.0 * det->hop / TONE_RATE < TONE_END_MS(det->sys))
		return;
	if (det->seq_len)
		sequence_end(det);
	else
		det->seq_bad = 0;
}

static void step(tone_detector_t *det)
{
	const struct tone_system *sys = det->sys;
	double re[TONE_SYMBOLS], im[TONE_SYMBOLS], energy = 0.0, best_e = 0.0, second_e = 0.0;
	int k, i, n = det->window, best = -1, sym = -1;
	double freq = 0.0;

	double x[TONE_MAX_WINDOW], rr[TONE_SYMBOLS], ri[TONE_SYMBOLS];
	int ns = det->ns, j, p;

	for (k = 0; k < TONE_SYMBOLS; k++)
		re[k] = im[k] = 0.0;
	/* the window, oldest sample first (the same float product as ever) */
	for (i = 0, p = det->pos; i < n; i++) {
		x[i] = det->buf[p] * det->win[i];
		if (++p == n)
			p = 0;
	}
	/* the phase of each tone from the window's start (the frequency is
	 * measured from its advance); per tone the sum runs over the samples
	 * in the same order as ever, the tones inside: one pass */
	/* all TONE_SYMBOLS slots (the unused ones rotate by zero and are not
	 * read): a constant count, so the compiler makes it vector code */
	for (j = 0; j < TONE_SYMBOLS; j++)
		rr[j] = ri[j] = 0.0;
	for (i = 0; i < n; i++) {
		const double v = x[i], *c = det->rot_c + i * TONE_SYMBOLS, *s = det->rot_s + i * TONE_SYMBOLS;

		for (j = 0; j < TONE_SYMBOLS; j++) {
			rr[j] += v * c[j];
			ri[j] -= v * s[j];
		}
	}
	for (j = 0; j < ns; j++) {
		re[det->sym_of[j]] = rr[j];
		im[det->sym_of[j]] = ri[j];
	}
	for (i = 0; i < n; i++)
		energy += x[i] * x[i];
	for (k = 0; k < TONE_SYMBOLS; k++) {
		double e;

		if (sys->freq[k] <= 0.0)
			continue;
		e = re[k] * re[k] + im[k] * im[k];
		if (e > best_e) {
			second_e = best_e;
			best_e = e;
			best = k;
		} else if (e > second_e)
			second_e = e;
	}
	/* tones too short for a window that tells the set's closest tones
	 * apart (CCIR at 20 ms): the strongest bin's phase advance measures
	 * the tone's frequency (that of the tone that rules the window, not
	 * the bin's), the nearest tone of the set within its tolerance is the
	 * symbol */
	if (det->short_win) {
		if (best >= 0 && energy > 0.0 && best_e >= TONE_DOMINANCE * energy * n / 3.0 && det->last_valid) {
			double d = atan2(im[best], re[best]) - det->last_phase[best] - 2.0 * M_PI * sys->freq[best] * det->hop / TONE_RATE;
			double err = 1e9;

			d = d - 2.0 * M_PI * floor((d + M_PI) / (2.0 * M_PI));
			freq = sys->freq[best] + d * TONE_RATE / (2.0 * M_PI * det->hop);
			for (k = 0; k < TONE_SYMBOLS; k++) {
				if (sys->freq[k] > 0.0 && fabs(freq - sys->freq[k]) <= TONE_ACCEPT_HZ(sys, sys->freq[k]) && fabs(freq - sys->freq[k]) < err) {
					err = fabs(freq - sys->freq[k]);
					sym = k;
				}
			}
		}
		for (k = 0; k < TONE_SYMBOLS; k++)
			det->last_phase[k] = atan2(im[k], re[k]);
		det->last_valid = 1;
	} else
	/* a pure tone: |X|^2 = energy * n / 3 (Hann window) */
	if (best >= 0 && energy > 0.0 && best_e >= TONE_DOMINANCE * energy * n / 3.0 && best_e >= TONE_SEPARATION * second_e) {
		/* the window moved by one step: against the reference that
		 * restarts at each window a tone at the set's frequency
		 * advances by 2 pi f hop / rate */
		double ph = atan2(im[best], re[best]);

		if (det->last_valid == best + 1) {
			double d = ph - det->last_phase[best] - 2.0 * M_PI * sys->freq[best] * det->hop / TONE_RATE;
			int k, m;

			d = d - 2.0 * M_PI * floor((d + M_PI) / (2.0 * M_PI));
			/* a tone off by df turns by 2 pi df hop / rate more */
			det->f_hist[det->f_pos] = sys->freq[best] + d * TONE_RATE / (2.0 * M_PI * det->hop);
			det->f_pos = (det->f_pos + 1) % det->lag;
			if (det->f_n < det->lag)
				det->f_n++;
			/* the mean over the last window's length (fewer at the
			 * tone's start): one step's advance alone spreads by more
			 * than the tolerance of the low tones in noise (VDEW 370 Hz
			 * +-3.7 Hz) */
			freq = 0.0;
			for (k = 0, m = det->f_pos; k < det->f_n; k++) {
				m = (m + det->lag - 1) % det->lag;
				freq += det->f_hist[m];
			}
			freq /= det->f_n;
			if (fabs(freq - sys->freq[best]) <= TONE_ACCEPT_HZ(sys, sys->freq[best]))
				sym = best;
		} else
			det->f_n = 0;
		det->last_phase[best] = ph;
		det->last_valid = best + 1;
	} else {
		det->last_valid = 0;
		det->f_n = 0;
	}

	if (sym == det->run_sym && sym >= 0) {
		det->run_steps++;
		det->run_kf_sum += det->run_freq_n * freq;
		det->run_freq_sum += freq;
		det->run_freq_n++;
		return;
	}
	if (sym == det->run_sym) {
		/* no tone goes on */
		gap(det);
		return;
	}
	run_end(det);
	det->run_sym = sym;
	det->run_steps = 1;
	det->run_freq_sum = freq;
	det->run_freq_n = 1;
	det->run_kf_sum = 0.0;
	if (sym < 0)
		gap(det);
}

void tone_detector_process(tone_detector_t *det, const float *samples, int length)
{
	int i;

	for (i = 0; i < length; i++) {
		det->buf[det->pos] = samples[i];
		det->pos = (det->pos + 1) % det->window;
		if (det->fill < det->window)
			det->fill++;
		if (++det->hop_count == det->hop) {
			det->hop_count = 0;
			if (det->fill == det->window)
				step(det);
		}
	}
}
