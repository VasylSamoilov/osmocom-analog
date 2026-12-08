/* ERMES air interface: coding layer (L3 BCH, L2 interleaving, fixed words, timing numbers)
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
 *
 * References are to ETS 300 133-4 ed.2 (November 1997), PDF page = printed page.
 */

#ifndef ERMES_CODE_H
#define ERMES_CODE_H

#include <stdint.h>

/* §8.3.2 Table 18 p.26 */
#define ERMES_BIT_RATE		6250
#define ERMES_SYMBOL_RATE	3125

/* §4.1 p.10, §4.5 p.14 */
#define ERMES_CW_BITS		30
#define ERMES_INFO_BITS		18
#define ERMES_CHECK_BITS	12
#define ERMES_BATCHES		16	/* A..P */
#define ERMES_SUBSEQUENCES	5	/* per cycle (minute) */
#define ERMES_CYCLES		60	/* per sequence (hour) */
#define ERMES_BATCH_CW		154	/* batches A..O */
#define ERMES_BATCH_CW_LAST	190	/* batch P */
#define ERMES_SUBSEQUENCE_CW	2500	/* 12 s */
#define ERMES_CODEBLOCK_CW	9	/* §7 p.25 interleaving depth */
#define ERMES_MAX_IA		139	/* Table 1 p.13 */
#define ERMES_SUBSEQUENCE_S	12	/* seconds, §4.5 p.14 */

/* Table 17 p.26: frequency offset of the outer symbols (10 and 00); the inner ones are 1/3 */
#define ERMES_DEVIATION_HZ	4687.5

/* Field widths (bits) */
#define ERMES_ZONE_BITS		3	/* §5.3.1.1 p.16 */
#define ERMES_COUNTRY_BITS	7
#define ERMES_OPERATOR_BITS	3
#define ERMES_OPID_BITS		(ERMES_ZONE_BITS + ERMES_COUNTRY_BITS + ERMES_OPERATOR_BITS) /* 13, §3.1 */
#define ERMES_PA_BITS		6
#define ERMES_FSI_BITS		5	/* Fig.5 p.15 */
#define ERMES_CYCLE_BITS	6
#define ERMES_SSN_BITS		3
#define ERMES_BATCH_BITS	4
#define ERMES_SSIT_BITS		4	/* Fig.6 p.16 */
#define ERMES_SSIF_BITS		14
#define ERMES_HOUR_BITS		5	/* Fig.7 p.17 */
#define ERMES_DATE_BITS		5
#define ERMES_WEEKDAY_BITS	3	/* Fig.8 p.17 */
#define ERMES_MONTH_BITS	4
#define ERMES_YEAR_BITS		7
#define ERMES_YEAR_BASE		1990
#define ERMES_VERSION_BITS	7	/* MVR1, SVR1, Fig.9 p.17 */
#define ERMES_LA_BITS		22	/* local address, §3.1 p.8 */
#define ERMES_IA_BITS		18	/* initial address = 18 MSBs of the local address */
#define ERMES_MSG_NUMBER_BITS	5	/* Fig.10 p.18 */
#define ERMES_MSG_NUMBER_MAX	31	/* 1..31, 0 = no number (ETS 300 133-2 §4.3.1.3 p.18) */
#define ERMES_CATEGORY_BITS	2	/* Fig.11 p.19 */
#define ERMES_ALERT_BITS	3
#define ERMES_NUMERIC_BITS	4	/* ETS 300 133-2 B.1 p.45 */
#define ERMES_NUMERIC_CODES	16	/* Table B.1: the 16 characters of numeric paging */
#define ERMES_ALPHA_BITS	7	/* ETS 300 133-2 B.2 p.46 */
#define ERMES_FSI_ALL		30	/* single channel network: every FSN (§9.2 p.29) */
#define ERMES_CHANNELS		16	/* §8.2 p.25: n = 1..16 */
#define ERMES_CHANNEL_BASE_HZ	169400000.0
#define ERMES_CHANNEL_STEP_HZ	25000.0

/* End Of Message character of alphanumeric messages: DC1 = 0010001 (§5.5.4 p.23) */
#define ERMES_EOM		0x11

/* Local address -> initial address (18 MSBs) and batch type (4 LSBs), §3.1 p.8, Fig.1 */
static inline uint32_t ermes_initial_address(uint32_t local_address)
{
	return (local_address >> ERMES_BATCH_BITS) & ((1u << ERMES_IA_BITS) - 1);
}

static inline int ermes_address_batch(uint32_t local_address)
{
	return local_address & ((1u << ERMES_BATCH_BITS) - 1);
}

/* Common temporary addresses of group calls (§10.3 p.32, Table 16 p.22): the group initial
 * address, eighteen ones, and the 4-bit pointer (CTAP 0..15) in place of the batch type. Not the
 * address of a receiver. */
#define ERMES_CTA_IA		((1u << ERMES_IA_BITS) - 1)
#define ERMES_AIT_BITS		3	/* §5.5.1.2 Fig.12 p.19: VIF with AII = 1 = AIT + AIN */
#define ERMES_AIN_BITS		4
#define ERMES_AIT_CTAP		0x7	/* Table 10: 111 common temporary address pointers */
#define ERMES_AIT_MISC		0x4	/* Table 10: 100 miscellaneous (Table 15) */
#define ERMES_AIN_LAST_NUMBER	0x1	/* Table 15: 0001 retransmission of latest message number */
#define ERMES_AIN_CHARSET	0x2	/* Table 15: 0010 character set for associated message */
#define ERMES_AIT_LONG_FIRST	0x0	/* Table 10 p.20: long message, first submessage */
#define ERMES_AIT_LONG_OTHER	0x1	/* ... other submessage */
#define ERMES_AIT_LONG_CS_OTHER	0x5	/* ... with additional character set, other submessages */
#define ERMES_AIT_LONG_CS_FIRST	0x6	/* ... with additional character set, first submessage */
/* Remote programming of pager parameters (§5.5.1.2.2 p.21, §10.7 p.34): AIT 010, AIN = the item
 * (Table 12), the AIF = F 2 bits (Table 13) and the item's fields (Table 14) */
#define ERMES_AIT_REMOTE	0x2
#define ERMES_AIN_REMOTE_IA	0x1	/* an initial address: F + zone, country, operator + IA 18 */
#define ERMES_AIN_REMOTE_PA	0x2	/* a paging area: F + zone, country, operator + PA 6 */
#define ERMES_AIN_REMOTE_OPID	0x4	/* an associated operator: F + zone, country, operator */
#define ERMES_AIN_REMOTE_HOME	0x8	/* subsequence set in the home network: F + SM 5 + HNL 3 */
#define ERMES_AIN_REMOTE_AWAY	0x7	/* ... outside the home network: F + SM 5 + ENL 3 */
#define ERMES_REMOTE_F_BITS	2	/* Table 13: 00 add (replace for the sets), 01 remove, 10
					 * restore defaults (ed.1: remove all additional data), 11
					 * reserved */
#define ERMES_REMOTE_F_ADD	0
#define ERMES_REMOTE_F_REMOVE	1
#define ERMES_REMOTE_F_DEFAULT	2
#define ERMES_SM_BITS		5	/* §11.3 p.35: subsequence mask, MSB = subsequence 4 */
#define ERMES_SM_DEFAULT	0x1F	/* "The default value of SM stored in the pager shall be 11111" */
#define ERMES_NL_BITS		3	/* HNL, ENL (§11.4 Table 19 p.36) */
#define ERMES_LINK_COUNTER_BITS	16	/* §10.4 p.33: bits of the message still to be sent */
#define ERMES_CSI_BITS		5	/* Fig.13 p.22: character set indicator, 00000 = Table B.3 */
#define ERMES_AIF_CHARSET_BITS	11	/* Fig.13 p.22: UMI 1, ALERT 3, CSI 5, category 2 */
#define ERMES_CTAP_COUNT	16
static inline int ermes_is_cta(uint32_t local_address)
{
	return ermes_initial_address(local_address) == ERMES_CTA_IA;
}

static inline uint32_t ermes_cta(int ctap)
{
	return (ERMES_CTA_IA << ERMES_BATCH_BITS) | (ctap & ((1u << ERMES_BATCH_BITS) - 1));
}

/* SSI types (Table 4 p.16) */
#define ERMES_SSIT_ZONE_HOUR_DATE	0x0
#define ERMES_SSIT_DAY_MONTH_YEAR	0x1
#define ERMES_SSIT_IVR1			0x2
#define ERMES_SSIT_ALLOWED		13	/* 0000..1100 are cycled (ed.2 §5.3.2.1 p.16) */

/* I1 version of edition 2 (§4.1 p.10: "version 02.01"), Table 7 p.17 */
#define ERMES_IVR1_MAIN		2
#define ERMES_IVR1_SUB		1

/* NEC ERMES pagers show and program the local address in "Tokyo hex" = local address * 4
 * (ERM1BV2 ROM map: ADDRESS1 default 318E40 = C63900 TOKYO HEX) */
#define ERMES_NEC_SHIFT		2

/* Fixed 30-bit words, not BCH codewords: match them as patterns. */
#define ERMES_PREAMBLE		0x08888888	/* §5.2 p.15 */
#define ERMES_SW1		0x2288282A	/* §5.2 p.15 */
#define ERMES_APT		0x24E188E4	/* §5.4 p.18 */
#define ERMES_MD		0x3579FBBB	/* §5.5.5 p.23 */

/* §6 p.24: g(x) = x^12+x^11+x^9+x^7+x^6+x^3+x^2+1 = 15315 octal */
#define ERMES_BCH_POLY		015315

/* Encode 18 information bits (bit 17 = MSB = first on air) into a 30-bit codeword:
 * information c29..c12, check c11..c0. */
uint32_t ermes_bch_encode(uint32_t info);

/* Correct up to two errors in a 30-bit codeword (in place).
 * Returns the number of corrected bits (0, 1, 2) or -1 if uncorrectable. */
int ermes_bch_decode(uint32_t *cw);

/* Hamming distance between two 30-bit words */
int ermes_distance(uint32_t a, uint32_t b);

/* §7 p.25: 9 codewords are the rows of a 9 x 30 matrix, sent column by column,
 * bit 29 of codewords 1..9 first. bits[] holds 270 bits, one per byte, air order. */
void ermes_interleave(const uint32_t cw[ERMES_CODEBLOCK_CW], uint8_t bits[ERMES_CODEBLOCK_CW * ERMES_CW_BITS]);
void ermes_deinterleave(const uint8_t bits[ERMES_CODEBLOCK_CW * ERMES_CW_BITS], uint32_t cw[ERMES_CODEBLOCK_CW]);

/* Length in codewords of the batch in time slot 0..15 of a subsequence (slot 15 = 190) */
int ermes_batch_length(int slot);

/* Codeword offset of time slot 0..15 from the start of its subsequence */
int ermes_batch_offset(int slot);

/* Time slots counted on without wrapping (ermes->batch_abs: from slot 0 of cycle 0 of the hour the
 * transmission started in) against time, in codewords (30 bits at 6250 bit/s = 4.8 ms): where a
 * time slot starts (2500 codewords a subsequence; the last slot of each, 190 codewords, is longer
 * than the others, -4 Table 1 p.13), and the time slot a codeword is in. The one conversion between
 * time slots and time: the scheduler's network time and the seconds-based rules (lastnum interval,
 * at=, retransmission) go through it (scheduler.h ermes_batch_time). */
uint64_t ermes_batch_cw(uint64_t batch_abs);
uint64_t ermes_cw_batch(uint64_t cw);

/* Time slots counted: the index of a time slot in the hour (sequence), 0..4799, and the slots from
 * one to another, forward, across the hour (a sequence of 60 cycles of 5 subsequences of 16) */
#define ERMES_SEQUENCE_BATCHES	(ERMES_CYCLES * ERMES_SUBSEQUENCES * ERMES_BATCHES)
static inline int ermes_batch_index(int cycle, int ssn, int slot)
{
	return (cycle * ERMES_SUBSEQUENCES + ssn) * ERMES_BATCHES + slot;
}
static inline int ermes_batches_between(int from, int to)
{
	return ((to - from) % ERMES_SEQUENCE_BATCHES + ERMES_SEQUENCE_BATCHES) % ERMES_SEQUENCE_BATCHES;
}

/* Group calls (§10.8.2 p.35): a member searches 12 s from the start of the batch with its initial
 * address, counted in batches: 12 s = a subsequence = 16 batches. A message for it (stage 2, the
 * group text) must begin in one of the 15 batches after that batch (+1..+15; +16 begins at 12 s,
 * too late), the group text within 15 batches of the first member's; a CTAP is free again from the
 * 16th batch after the last member's initial address. */
#define ERMES_GROUP_SEARCH_BATCHES	16
static inline int ermes_group_searching(long long batches_since_ia)
{
#ifdef TEST_SEED_TEXT16
	/* seeded bug of the scheduler verification (a build of its own, never the program): +16 taken
	 * as still searching */
	return batches_since_ia >= 1 && batches_since_ia <= ERMES_GROUP_SEARCH_BATCHES;
#endif
	return batches_since_ia >= 1 && batches_since_ia < ERMES_GROUP_SEARCH_BATCHES;
}
static inline int ermes_ctap_reusable(long long batches_since_last_ia)
{
	return batches_since_last_ia >= ERMES_GROUP_SEARCH_BATCHES;
}

/* Table 1 note 1 p.13: number of APTs after I initial addresses */
int ermes_apt_count(int num_ia);

/* Table 1 note 2 p.13: maximum number of message codeblocks after I initial addresses */
int ermes_max_codeblocks(int slot, int num_ia);

/* Fig.3 p.11: batch type sent first in a subsequence on channel 1..16.
 * Channel 01 starts with A, 03 with P, 05 with O ... 16 with I, 14 with H ... 02 with B. */
int ermes_channel_first_batch(int channel);

/* Batch type sent in slot 0..15 of a subsequence on a channel */
int ermes_channel_batch(int channel, int slot);

/* §8.2 p.25: nominal frequency of channel 1..16 in Hz */
double ermes_channel_frequency(int channel);

/* §9.2 Fig.18 p.30: frequency subsets. A receiver has an FSN 0..15; a channel sends an FSI
 * 0..30, the subset of FSNs whose messages it carries: 0..15 one FSN, 16..23 two, 24..27 four,
 * 28..29 eight, 30 all. E.g. FSI 27 carries FSN 12..15; FSN 12 listens to FSI 12, 22, 27, 29, 30. */
#define ERMES_FSN_COUNT		16
#define ERMES_FSI_MAX		30
/* the first FSN of an FSI subset and how many; -1 if the FSI is not 0..30 */
int ermes_fsi_subset(int fsi, int *count);
/* 1 if the channel's FSI carries messages for the FSN */
int ermes_fsi_has_fsn(int fsi, int fsn);
/* 1 if two FSIs have an FSN in common (a page could go on both channels) */
int ermes_fsi_overlap(int fsi_a, int fsi_b);

/* Base station test signals (ETS 300 133-6 §6 p.9-10): the transmitter modulated with a repetitive
 * data stream instead of batches. Bits in air order, two a symbol (Table 17 p.26 of -4: 10 the
 * highest frequency ... 00 the lowest). */
#define ERMES_TEST_PRBS_BITS	20	/* §6.2.2 p.9: "pseudo random sequence of length 2^20 - 1" */
typedef struct ermes_test_signal {
	const char	*name;		/* as given to --test-signal */
	const char	*pattern;	/* the repeated bits, NULL = the PRBS */
	const char	*what;		/* the -6 clause it is for */
} ermes_test_signal_t;
/* the signals, ended by one with name NULL */
extern const ermes_test_signal_t ermes_test_signals[];
/* the signal of a name, NULL if none */
const ermes_test_signal_t *ermes_test_signal_find(const char *name);
/* the next n bits of a signal; *state: the position in the pattern or the PRBS register (start
 * with 0) */
void ermes_test_signal_bits(const ermes_test_signal_t *sig, uint32_t *state, uint8_t *bits, int n);

#endif /* ERMES_CODE_H */
