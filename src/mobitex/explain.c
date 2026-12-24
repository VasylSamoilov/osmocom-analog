/* Mobitex: every received frame explained field by field (--explain)
 *
 * For each frame: its time, the header, the link control, the fields of its type with their units
 * and meaning, the bytes no field takes, and each block in hex and as text. Field positions are
 * those of mobitex.h. Fields whose meaning is not known are shown as such, with their value.
 */

#include <ctype.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <osmocom/core/bit16gen.h>
#include <osmocom/core/bit32gen.h>
#include <osmocom/core/utils.h>
#include "../libsample/sample.h"
#include "mobitex.h"
#include "frame.h"
#include "explain.h"

/* Explain every received frame (--explain) */
int mobitex_explain = 0;

/* The indent of the lines after a frame's first line */
#define EXPLAIN_INDENT		"          "
/* Room for the text of one line */
#define EXPLAIN_TEXT_BYTES	256
/* The ADDRESSED word of a sweep and the bitmap of a repeat request are 4 bytes long */
#define EXPLAIN_WORD_BYTES	4
/* Units of the sweep fields: RSSI_PERIOD in 20 ms, SCAN_TIME in 100 ms */
#define EXPLAIN_RSSI_PERIOD_MS	20
#define EXPLAIN_SCAN_TIME_MS	100
#define EXPLAIN_MS_PER_S	1000.0
/* In a frame for every mobile, link control byte 4: the priority in bits 7-5, the mask length in
 * bits 4-0 */
#define EXPLAIN_PRIO_SHIFT	5
#define EXPLAIN_MASK_LENGTH	0x1F

/* The bytes of a received frame: every block, 18 bytes each, bad ones included */
struct explain_frame {
	uint8_t data[MOBITEX_FRAME_DATA_BYTES];
	int len;		/* bytes in data: 18 per received block */
	int blocks;		/* blocks received */
	uint32_t bad;		/* bit n: block n failed its CRC or FEC */
};

static void explain_byte(const struct explain_frame *fr, int pos, const char *text)
{
	if (pos < fr->len)
		printf(EXPLAIN_INDENT "byte %2d = %02X  %s\n", pos, fr->data[pos], text);
}

/* A field of two bytes, most significant first; -1 when the frame is shorter */
static int explain_load16(const struct explain_frame *fr, int pos)
{
	return pos + 1 < fr->len ? osmo_load16be(fr->data + pos) : -1;
}

static uint32_t explain_man(const struct explain_frame *fr, int pos)
{
	return pos + MOBITEX_MAN_BYTES <= fr->len ? osmo_load32be_ext_2(fr->data + pos, MOBITEX_MAN_BYTES) : 0;
}

/* Bytes from..to (inclusive) that no field takes */
static void explain_rest(const struct explain_frame *fr, int from, int to, const char *what)
{
	int i;

	if (to >= fr->len)
		to = fr->len - 1;
	if (from > to)
		return;
	printf(EXPLAIN_INDENT "bytes %d-%d =", from, to);
	for (i = from; i <= to; i++)
		printf(" %02X", fr->data[i]);
	printf("  %s\n", what);
}

/* Bytes as text: the printable ones, a dot for the others */
static void explain_text(const uint8_t *bytes, int len)
{
	int i;

	putchar('|');
	for (i = 0; i < len; i++)
		putchar(isprint(bytes[i]) ? bytes[i] : '.');
	putchar('|');
}

/* The ADDRESSED word of an SVP5 or SVP6: the bits set, each for listed MANs modulo 31 */
static void explain_addressed(const struct explain_frame *fr)
{
	uint32_t word;
	int bit;

	if (MOBITEX_SVP_ADDRESSED + EXPLAIN_WORD_BYTES > fr->len)
		return;
	word = osmo_load32be(fr->data + MOBITEX_SVP_ADDRESSED);
	printf(EXPLAIN_INDENT "bytes %d-%d = %08X  ADDRESSED: bits set for (MAN modulo %d) of the listed MANs:",
	       MOBITEX_SVP_ADDRESSED, MOBITEX_SVP_ADDRESSED + EXPLAIN_WORD_BYTES - 1, word, MOBITEX_SVP_ADDRESSED_MOD);
	if (!word)
		printf(" none");
	for (bit = 0; bit < MOBITEX_SVP_ADDRESSED_MOD; bit++) {
		if (word & (1U << bit))
			printf(" %d", bit);
	}
	if (word & MOBITEX_SVP6_G7)
		printf(" G7 (traffic for the All Terminals group)");
	printf("\n");
}

/* A list of MANs from the second block on, count entries */
static void explain_man_list(const struct explain_frame *fr, int count, const char *what)
{
	int i;

	for (i = 0; i < count; i++) {
		int pos = MOBITEX_DATA_BYTES + i * MOBITEX_MAN_BYTES;

		if (pos + MOBITEX_MAN_BYTES > fr->len)
			break;
		printf(EXPLAIN_INDENT "bytes %d-%d = %06X  %s %d\n", pos, pos + MOBITEX_MAN_BYTES - 1,
		       explain_man(fr, pos), what, i + 1);
	}
}

/* ---- The link control ---- */

/* A frame for every mobile: byte 4 holds a priority and a mask length instead of a sequence number */
static int explain_is_broadcast(uint32_t man, uint8_t type)
{
	return !man && (type == MOBITEX_FT_SVP || type == MOBITEX_FT_FRI || type == MOBITEX_FT_TST);
}

static void explain_link_control(const mobitex_t *mobitex, const struct explain_frame *fr, const char *name)
{
	const mobitex_link_control_t *lc = &mobitex->link_control;
	uint8_t type_byte = fr->data[MOBITEX_LC_TYPE], seq_byte = fr->data[MOBITEX_LC_SEQ];
	char text[EXPLAIN_TEXT_BYTES];

	printf(EXPLAIN_INDENT "bytes 0-2 = %06X  MAN: %s\n", lc->man,
	       lc->man ? "the addressee (downlink) or the sender (uplink)" : "every mobile");
	snprintf(text, sizeof(text), "frame type %02X %s (bits 4-0); bit 5 = %d: high bit of the bytes in the last "
		 "block; bit 6 = %d: meaning not known (set in every FRI); bit 7 = %d: %s",
		 type_byte & MOBITEX_LC_TYPE_MASK, name, !!(type_byte & MOBITEX_LC_BYTES_LAST_HIGH),
		 !!(type_byte & MOBITEX_LC_FRI_FLAG), !!(type_byte & MOBITEX_LC_RESPONSE_REQUIRED),
		 (type_byte & MOBITEX_LC_RESPONSE_REQUIRED) ? "RE, the receiver answers ACK, NACK or REB"
							     : "no answer wanted");
	explain_byte(fr, MOBITEX_LC_TYPE, text);
	if (explain_is_broadcast(lc->man, lc->frame_id))
		snprintf(text, sizeof(text), "priority %d (bits 7-5), mask length %d (bits 4-0)%s",
			 seq_byte >> EXPLAIN_PRIO_SHIFT, seq_byte & EXPLAIN_MASK_LENGTH,
			 seq_byte == MOBITEX_LC_MASK_ALL ? ": every mobile" : "");
	else if (lc->frame_id == MOBITEX_FT_ABD || lc->frame_id == MOBITEX_FT_ABL)
		snprintf(text, sizeof(text), "blocks the mobile wants to send: %d", seq_byte);
	else
		snprintf(text, sizeof(text), "sequence number %d (bits 3-0); bytes in the last block %d "
			 "(bits 7-4, with byte 3 bit 5)", seq_byte & MOBITEX_LC_NIBBLE_MASK, lc->bytes_last);
	explain_byte(fr, MOBITEX_LC_SEQ, text);
	snprintf(text, sizeof(text), "blocks in the frame (%d received)", fr->blocks);
	explain_byte(fr, MOBITEX_LC_BLOCKS, text);
}

/* ---- Frame types ---- */

static void explain_revision_info(const struct explain_frame *fr, int pos)
{
	explain_byte(fr, pos, pos < fr->len && fr->data[pos]
		     ? "REVISION INFO: extended battery saving protocol (short ACKs, LOWPOWER)"
		     : "REVISION INFO: 0, the basic protocol");
}

static void explain_fri(const struct explain_frame *fr)
{
	const uint8_t *bytes = fr->data;
	char text[EXPLAIN_TEXT_BYTES];

	snprintf(text, sizeof(text), "RAND_SLOTS: a mobile draws its slot from the first %d",
		 bytes[MOBITEX_FRI_RAND_SLOTS]);
	explain_byte(fr, MOBITEX_FRI_RAND_SLOTS, text);
	snprintf(text, sizeof(text), "FREE_SLOTS: the free cycle has %d slots", bytes[MOBITEX_FRI_FREE_SLOTS]);
	explain_byte(fr, MOBITEX_FRI_FREE_SLOTS, text);
	snprintf(text, sizeof(text), "MAX_ACCESS: an MRM of up to %d blocks goes without an access request",
		 bytes[MOBITEX_FRI_MAX_ACCESS]);
	explain_byte(fr, MOBITEX_FRI_MAX_ACCESS, text);
	snprintf(text, sizeof(text), "SLOT_LENGTH: %d x %.0f ms = %.0f ms", bytes[MOBITEX_FRI_SLOT_LENGTH],
		 MOBITEX_SLOT_UNIT_MS, bytes[MOBITEX_FRI_SLOT_LENGTH] * MOBITEX_SLOT_UNIT_MS);
	explain_byte(fr, MOBITEX_FRI_SLOT_LENGTH, text);
	explain_byte(fr, MOBITEX_FRI_MAX_SPEECH, "MAX_SPEECH: blocks of a line connection request sent without an "
		     "access request");
	snprintf(text, sizeof(text), "TIMEOUT: access timeout %d s", bytes[MOBITEX_FRI_TIMEOUT]);
	explain_byte(fr, MOBITEX_FRI_TIMEOUT, text);
	explain_byte(fr, MOBITEX_FRI_PRIO, "PRIO: the priority group of this free cycle");
	explain_rest(fr, MOBITEX_FRI_PRIO + 1, MOBITEX_FRI_REVISION_INFO - 1, "not used");
	explain_revision_info(fr, MOBITEX_FRI_REVISION_INFO);
}

/* The channel list of an SVP1 or SVP3, from the second block on; the downlink frequency with the
 * band of --fbi */
static void explain_svp_channel_list(const mobitex_t *mobitex, const struct explain_frame *fr)
{
	int base = MOBITEX_DATA_BYTES, count, i, end;
	char text[EXPLAIN_TEXT_BYTES];

	if (fr->len <= base)
		return;
	count = fr->data[base + MOBITEX_SVP3_LIST_COUNT];
	snprintf(text, sizeof(text), "channel list: %d entries", count);
	explain_byte(fr, base + MOBITEX_SVP3_LIST_COUNT, text);
	explain_rest(fr, base + MOBITEX_SVP3_LIST_COUNT + 1, base + MOBITEX_SVP3_LIST_ENTRIES - 1,
		     "meaning not known");
	for (i = 0; i < count && i < MOBITEX_SVP3_LIST_MAX; i++) {
		int pos = base + MOBITEX_SVP3_LIST_ENTRIES + i * MOBITEX_SVP3_ENTRY_BYTES;
		int up = explain_load16(fr, pos), down = explain_load16(fr, pos + MOBITEX_SVP3_ENTRY_DOWN);
		double freq;

		if (down < 0)
			break;
		freq = mobitex_fbi_to_freq(mobitex->tx_fbi, down);
		printf(EXPLAIN_INDENT "bytes %d-%d = %04X %04X  entry %d: uplink channel %d, downlink channel %d",
		       pos, pos + MOBITEX_SVP3_ENTRY_BYTES - 1, up, down, i, up, down);
		if (freq > 0)
			printf(" (%.4f MHz in the band of --fbi %d)", freq, mobitex->tx_fbi);
		printf("%s\n", i ? "" : ", the current channel");
	}
	end = base + MOBITEX_SVP3_LIST_ENTRIES + i * MOBITEX_SVP3_ENTRY_BYTES;
	explain_rest(fr, end, fr->len - 1, "after the list: meaning not known");
}

/* SVP1 and SVP3: the link and roaming parameters */
static void explain_svp_link_params(const mobitex_t *mobitex, const struct explain_frame *fr)
{
	const uint8_t *bytes = fr->data;
	char text[EXPLAIN_TEXT_BYTES];

	snprintf(text, sizeof(text), "TXPOW: the mobile's transmitter power reduced by %d dB",
		 bytes[MOBITEX_SVP_TXPOW]);
	explain_byte(fr, MOBITEX_SVP_TXPOW, text);
	explain_byte(fr, MOBITEX_SVP_RSSI_PROC, bytes[MOBITEX_SVP_RSSI_PROC] ? "RSSI_PROC: signal measured continuously"
		     : "RSSI_PROC: signal measured per frame");
	snprintf(text, sizeof(text), "RSSI_PERIOD: %d x %d ms = %d ms, the period of the roaming algorithm",
		 bytes[MOBITEX_SVP_RSSI_PERIOD], EXPLAIN_RSSI_PERIOD_MS,
		 bytes[MOBITEX_SVP_RSSI_PERIOD] * EXPLAIN_RSSI_PERIOD_MS);
	explain_byte(fr, MOBITEX_SVP_RSSI_PERIOD, text);
	explain_byte(fr, MOBITEX_SVP_TIME_TO_NEXT, "TIME_TO_NEXT: time to the next sweep (unit not specified)");
	snprintf(text, sizeof(text), "MAX_REP: a mobile sends an MRM or an access request at most %d times",
		 bytes[MOBITEX_SVP_MAX_REP]);
	explain_byte(fr, MOBITEX_SVP_MAX_REP, text);
	explain_byte(fr, MOBITEX_SVP_BASEST, "BASEST: meaning not known");
	snprintf(text, sizeof(text), "SCAN_TIME: %d x %d ms = %d ms for the scan of the other channels",
		 bytes[MOBITEX_SVP_SCAN_TIME], EXPLAIN_SCAN_TIME_MS, bytes[MOBITEX_SVP_SCAN_TIME] * EXPLAIN_SCAN_TIME_MS);
	explain_byte(fr, MOBITEX_SVP_SCAN_TIME, text);
	snprintf(text, sizeof(text), "BAD_BASE: %d dBuV, the lowest usable signal of this base",
		 bytes[MOBITEX_SVP_BAD_BASE]);
	explain_byte(fr, MOBITEX_SVP_BAD_BASE, text);
	snprintf(text, sizeof(text), "GOOD_BASE: %d dBuV, a signal good enough to stay", bytes[MOBITEX_SVP_GOOD_BASE]);
	explain_byte(fr, MOBITEX_SVP_GOOD_BASE, text);
	snprintf(text, sizeof(text), "BETTER_BASE: another base must be %d dB stronger to roam to it",
		 bytes[MOBITEX_SVP_BETTER_BASE]);
	explain_byte(fr, MOBITEX_SVP_BETTER_BASE, text);
	explain_revision_info(fr, MOBITEX_SVP_REVISION_INFO);
	if (fr->blocks > 1)
		explain_svp_channel_list(mobitex, fr);
}

static void explain_svp_channel_order(const struct explain_frame *fr)
{
	static const char *const orders[] = {
		[MOBITEX_SVP_ORDER_GO] = "go to the channel",
		[MOBITEX_SVP_ORDER_BACK] = "back to the normal channel",
		[MOBITEX_SVP_ORDER_SET] = "set the access channel",
		[MOBITEX_SVP_ORDER_CLEAR] = "clear the access channel",
	};
	uint8_t order = fr->data[MOBITEX_SVP_ORDER];
	char text[EXPLAIN_TEXT_BYTES];

	snprintf(text, sizeof(text), "channel order: %s",
		 order < ARRAY_SIZE(orders) && orders[order] ? orders[order] : "not known");
	explain_byte(fr, MOBITEX_SVP_ORDER, text);
	printf(EXPLAIN_INDENT "bytes %d-%d = %04X  UPFREQ: uplink channel %d\n", MOBITEX_SVP_UPFREQ,
	       MOBITEX_SVP_UPFREQ + 1, explain_load16(fr, MOBITEX_SVP_UPFREQ), explain_load16(fr, MOBITEX_SVP_UPFREQ));
	printf(EXPLAIN_INDENT "bytes %d-%d = %04X  DOFREQ: downlink channel %d\n", MOBITEX_SVP_DOFREQ,
	       MOBITEX_SVP_DOFREQ + 1, explain_load16(fr, MOBITEX_SVP_DOFREQ), explain_load16(fr, MOBITEX_SVP_DOFREQ));
	explain_rest(fr, MOBITEX_SVP_DOFREQ + 2, MOBITEX_DATA_BYTES - 1, "not used");
}

static void explain_svp5(const struct explain_frame *fr)
{
	int count = fr->data[MOBITEX_SVP5_LIST];

	explain_byte(fr, MOBITEX_SVP5_LIST, count == 1 ? "poll of mobiles the network made inactive: one MAN"
		     : "poll of mobiles the network made inactive: the number of list blocks");
	explain_rest(fr, MOBITEX_SVP5_LIST + 1, MOBITEX_SVP_ADDRESSED - 1, "not used");
	explain_addressed(fr);
	explain_man_list(fr, count == 1 ? 1 : count * MOBITEX_SVP_LIST_MANS, "polled (answers ACTIVE): MAN");
}

static void explain_svp6(const struct explain_frame *fr)
{
	const uint8_t *bytes = fr->data;
	uint8_t num = bytes[MOBITEX_SVP6_NUM];
	char text[EXPLAIN_TEXT_BYTES];

	snprintf(text, sizeof(text), "CYCLE_TIME: %d x 250 ms = %.2f s between two SVP6",
		 bytes[MOBITEX_SVP6_CYCLE_TIME], bytes[MOBITEX_SVP6_CYCLE_TIME] * MOBITEX_SVP6_TIME_UNIT_S);
	explain_byte(fr, MOBITEX_SVP6_CYCLE_TIME, text);
	snprintf(text, sizeof(text), "TIME_TO_NEXT: %d x 250 ms = %.2f s from this SVP6 to the next wake-up",
		 bytes[MOBITEX_SVP6_TIME_TO_NEXT], bytes[MOBITEX_SVP6_TIME_TO_NEXT] * MOBITEX_SVP6_TIME_UNIT_S);
	explain_byte(fr, MOBITEX_SVP6_TIME_TO_NEXT, text);
	snprintf(text, sizeof(text), "TRANSACTION_TIME: %d x 250 ms = %.2f s awake after a transaction",
		 bytes[MOBITEX_SVP6_TRANSACTION_TIME], bytes[MOBITEX_SVP6_TRANSACTION_TIME] * MOBITEX_SVP6_TIME_UNIT_S);
	explain_byte(fr, MOBITEX_SVP6_TRANSACTION_TIME, text);
	snprintf(text, sizeof(text), "EVALUATE_CURRENT: %d s, evaluation of the current channel",
		 bytes[MOBITEX_SVP6_EVAL_CURRENT]);
	explain_byte(fr, MOBITEX_SVP6_EVAL_CURRENT, text);
	snprintf(text, sizeof(text), "EVALUATE_OTHERS: %d RSSI periods, evaluation of the other channels",
		 bytes[MOBITEX_SVP6_EVAL_OTHERS]);
	explain_byte(fr, MOBITEX_SVP6_EVAL_OTHERS, text);
	snprintf(text, sizeof(text), "traffic list length: %d (in list blocks, or in MANs: terminals differ)",
		 bytes[MOBITEX_SVP6_LIST_LENGTH]);
	explain_byte(fr, MOBITEX_SVP6_LIST_LENGTH, text);
	snprintf(text, sizeof(text), "DEEP SLEEP INHIBIT %d (bits 7-4, extended protocol); SVP6NUM %d (bits 3-0), "
		 "counts the SVP6", num >> MOBITEX_SVP6_INHIBIT_SHIFT, num & MOBITEX_SVP6_NUM_MASK);
	explain_byte(fr, MOBITEX_SVP6_NUM, text);
	explain_addressed(fr);
	explain_man_list(fr, (fr->blocks - 1) * MOBITEX_SVP_LIST_MANS, "traffic waiting: list entry");
}

static void explain_svp(const mobitex_t *mobitex, const struct explain_frame *fr)
{
	uint8_t type = fr->data[MOBITEX_SVP_TYPE];
	char text[EXPLAIN_TEXT_BYTES];

	snprintf(text, sizeof(text), "sweep type SVP%d", type);
	explain_byte(fr, MOBITEX_SVP_TYPE, text);
	switch (type) {
	case MOBITEX_SVP1:
	case MOBITEX_SVP3:
		explain_svp_link_params(mobitex, fr);
		break;
	case MOBITEX_SVP2:
	case MOBITEX_SVP4:
		explain_svp_channel_order(fr);
		break;
	case MOBITEX_SVP5:
		explain_svp5(fr);
		break;
	case MOBITEX_SVP6:
		explain_svp6(fr);
		break;
	default:
		explain_rest(fr, MOBITEX_SVP_TYPE + 1, fr->len - 1, "sweep type not known");
	}
}

static void explain_access_request(const struct explain_frame *fr)
{
	char text[EXPLAIN_TEXT_BYTES];

	snprintf(text, sizeof(text), "attempt %d (counted from 0)", fr->data[MOBITEX_ABD_ATTEMPT]);
	explain_byte(fr, MOBITEX_ABD_ATTEMPT, text);
	explain_rest(fr, MOBITEX_ABD_ATTEMPT + 1, MOBITEX_DATA_BYTES - 1, "not used");
}

static void explain_reb(const struct explain_frame *fr)
{
	uint32_t bitmap;
	int i;

	if (MOBITEX_REB_BITMAP + EXPLAIN_WORD_BYTES > fr->len)
		return;
	bitmap = osmo_load32be(fr->data + MOBITEX_REB_BITMAP);
	printf(EXPLAIN_INDENT "bytes %d-%d = %08X  blocks to send again:", MOBITEX_REB_BITMAP,
	       MOBITEX_REB_BITMAP + EXPLAIN_WORD_BYTES - 1, bitmap);
	for (i = 0; i < MOBITEX_MAX_BLOCKS; i++) {
		if (bitmap & (MOBITEX_REB_BLOCK0 >> i))
			printf(" %d", i);
	}
	printf("\n");
	explain_rest(fr, MOBITEX_REB_BITMAP + EXPLAIN_WORD_BYTES, MOBITEX_DATA_BYTES - 1, "not used");
}

static void explain_bkd(const struct explain_frame *fr)
{
	int flags = explain_load16(fr, MOBITEX_BKD_FLAGS);
	char text[EXPLAIN_TEXT_BYTES];

	printf(EXPLAIN_INDENT "bytes %d-%d = %04X  flags:%s%s\n", MOBITEX_BKD_FLAGS, MOBITEX_BKD_FLAGS + 1, flags,
	       (flags & MOBITEX_BKD_FLAG_UPLINK) ? " uplink channel given" : "",
	       (flags & MOBITEX_BKD_FLAG_DOWNLINK) ? " downlink channel given" : "");
	printf(EXPLAIN_INDENT "bytes %d-%d = %04X  uplink channel %d\n", MOBITEX_BKD_UPLINK, MOBITEX_BKD_UPLINK + 1,
	       explain_load16(fr, MOBITEX_BKD_UPLINK), explain_load16(fr, MOBITEX_BKD_UPLINK));
	printf(EXPLAIN_INDENT "bytes %d-%d = %04X  downlink channel %d\n", MOBITEX_BKD_DOWNLINK,
	       MOBITEX_BKD_DOWNLINK + 1, explain_load16(fr, MOBITEX_BKD_DOWNLINK),
	       explain_load16(fr, MOBITEX_BKD_DOWNLINK));
	snprintf(text, sizeof(text), "stay on the channel %d x 100 ticks", fr->data[MOBITEX_BKD_DURATION]);
	explain_byte(fr, MOBITEX_BKD_DURATION, text);
	explain_rest(fr, MOBITEX_BKD_DURATION + 1, MOBITEX_DATA_BYTES - 1, "meaning not known");
}

static const char *const explain_classes[] = {
	[MPAK_CLASS_PSUBCOM] = "PSUBCOM, between subscribers",
	[MPAK_CLASS_1] = "1",
	[MPAK_CLASS_2] = "2",
	[MPAK_CLASS_DTESERV] = "DTESERV, between terminal and network",
};

/* The payload of an MPAK, from pos to the end of the stream, in hex and as text */
static void explain_payload(const mobitex_t *mobitex, int pos, const char *what)
{
	const uint8_t *stream = mobitex->rx_stream;
	int i, len = mobitex->rx_stream_len;

	if (pos >= len)
		return;
	printf(EXPLAIN_INDENT "bytes %d-%d  %s, %d bytes:", pos, len - 1, what, len - pos);
	for (i = pos; i < len; i++)
		printf(" %02X", stream[i]);
	printf("  ");
	explain_text(stream + pos, len - pos);
	printf("\n");
}

/* The address list of an MPAK, at byte pos of the received data */
static void explain_sendlist(const uint8_t *stream, int pos)
{
	int count = stream[pos + MPAK_SENDLIST_COUNT];
	int i;

	printf(EXPLAIN_INDENT "byte %2d = %02X  SENDLIST: %d addressees\n", pos, count, count);
	for (i = 0; i < MPAK_SENDLIST_MAX_ADDRESSEES; i++) {
		int at = pos + MPAK_SENDLIST_MANS + i * MOBITEX_MAN_BYTES;

		printf(EXPLAIN_INDENT "bytes %d-%d = %02X%02X%02X  addressee %d%s\n", at, at + MOBITEX_MAN_BYTES - 1,
		       stream[at], stream[at + 1], stream[at + 2], i + 1, i < count ? "" : " (not used)");
	}
}

/* The PSUBCOM part of an MPAK after its header: time stamp, status code or HPID, then the text or data */
static void explain_psubcom(const mobitex_t *mobitex, uint8_t type, int external)
{
	const uint8_t *stream = mobitex->rx_stream;
	int pos = MOBITEX_LC_BYTES + MPAK_HEADER_BYTES;

	if (!external && (stream[MOBITEX_MPAK_FLAGS] & MPAK_FLAG_SENDLIST)
	 && pos + MPAK_SENDLIST_BYTES <= mobitex->rx_stream_len) {
		explain_sendlist(stream, pos);
		pos += MPAK_SENDLIST_BYTES;
	}
	if (pos + MPAK_TIME_BYTES <= mobitex->rx_stream_len) {
		char date[MOBITEX_TIME_TEXT_BYTES];

		mobitex_time_text(stream + pos, date, sizeof(date));
		printf(EXPLAIN_INDENT "bytes %d-%d = %02X%02X%02X  time stamp %s\n",
		       pos, pos + MPAK_TIME_BYTES - 1, stream[pos], stream[pos + 1], stream[pos + 2], date);
	}
	pos += MPAK_TIME_BYTES;
	if (!external && (type == MPAK_PSUB_HPDATA || type == MPAK_PSUB_STATUS) && pos < mobitex->rx_stream_len) {
		if (type == MPAK_PSUB_HPDATA)
			printf(EXPLAIN_INDENT "byte %2d = %02X  HPID, the higher protocol: %d %s\n", pos, stream[pos],
			       stream[pos], mobitex_hpid_name(stream[pos]));
		else
			printf(EXPLAIN_INDENT "byte %2d = %02X  status code %d\n", pos, stream[pos], stream[pos]);
		pos++;
	}
	explain_payload(mobitex, pos, type == MPAK_PSUB_TEXT && !external ? "text" : "data");
}

/* The DTESERV part of an MPAK after its header: the payload, then its fields as the log shows them. A LOWPOWER
 * MPAK's payload is that of the type its flags byte stands for, when that type is defined. */
static void explain_dteserv(const mobitex_t *mobitex, uint8_t type, uint8_t flags)
{
	int pos = MOBITEX_LC_BYTES + MPAK_HEADER_BYTES;
	int len = mobitex->rx_stream_len - pos;
	char text[MOBITEX_DTESERV_TEXT_BYTES];

	if (type == MPAK_DTE_LOWPOWER && mobitex_lowpower_subtype_defined(flags & MPAK_LOWPOWER_TYPE_MASK))
		type = flags & MPAK_LOWPOWER_TYPE_MASK;
	explain_payload(mobitex, pos, "payload");
	mobitex_dteserv_text(type, mobitex->rx_stream + pos, len, text, sizeof(text));
	if (text[0])
		printf(EXPLAIN_INDENT "%s fields: %s\n", mobitex_dteserv_name(type), text);
}

/* An MRM: the MPAK header and its payload. Positions are those of the stream (all blocks, the
 * last one as long as the link control says). */
static void explain_mrm(const mobitex_t *mobitex, const struct explain_frame *fr)
{
	const uint8_t *stream = mobitex->rx_stream;
	uint8_t flags, class_type, class, type, traffic_state;
	const char *type_name = "";
	char text[EXPLAIN_TEXT_BYTES];

	if (mobitex->rx_stream_len < MOBITEX_LC_BYTES + MPAK_HEADER_BYTES) {
		explain_rest(fr, MOBITEX_LC_BYTES, fr->len - 1, "too short for an MPAK header");
		return;
	}
	flags = stream[MOBITEX_MPAK_FLAGS];
	class_type = stream[MOBITEX_MPAK_CLASS_TYPE];
	class = (class_type >> MPAK_CLASS_SHIFT) & MPAK_CLASS_MASK;
	type = class_type & MPAK_TYPE_MASK;
	traffic_state = (flags >> MPAK_TRAFFIC_STATE_SHIFT) & MPAK_TRAFFIC_STATE_MASK;
	if (class == MPAK_CLASS_PSUBCOM)
		type_name = mobitex_psubcom_name(type, !!(class_type & MPAK_FLAG_EXTERN));
	else if (class == MPAK_CLASS_DTESERV)
		type_name = mobitex_dteserv_name(type);
	printf(EXPLAIN_INDENT "bytes %d-%d = %06X  MPAK sender\n", MOBITEX_MPAK_SENDER,
	       MOBITEX_MPAK_SENDER + MOBITEX_MAN_BYTES - 1, explain_man(fr, MOBITEX_MPAK_SENDER));
	printf(EXPLAIN_INDENT "bytes %d-%d = %06X  MPAK addressee\n", MOBITEX_MPAK_ADDRESSEE,
	       MOBITEX_MPAK_ADDRESSEE + MOBITEX_MAN_BYTES - 1, explain_man(fr, MOBITEX_MPAK_ADDRESSEE));
	if (class == MPAK_CLASS_DTESERV && type == MPAK_DTE_LOWPOWER) {
		char lowpower[MOBITEX_LOWPOWER_TEXT_BYTES];

		mobitex_lowpower_text(flags, lowpower, sizeof(lowpower));
		snprintf(text, sizeof(text), "LOWPOWER: %s (SSS bits 7-5, subtype bits 4-0)", lowpower);
	} else {
		snprintf(text, sizeof(text), "traffic state %d %s (bits 7-5); reserved %d, UNKNOWN_F %d, "
			 "SENDLIST_F %d, POSACK_F %d, MAILBOX_F %d (bits 4-0)",
			 traffic_state, mobitex_traffic_state_name(traffic_state), !!(flags & MPAK_FLAG_RESERVE),
			 !!(flags & MPAK_FLAG_UNKNOWN), !!(flags & MPAK_FLAG_SENDLIST), !!(flags & MPAK_FLAG_POSACK),
			 !!(flags & MPAK_FLAG_MAILBOX));
	}
	explain_byte(fr, MOBITEX_MPAK_FLAGS, text);
	snprintf(text, sizeof(text), "class %d %s (bits 7-6); EXTERN_F %d (bit 5); type %d %s (bits 4-0)", class,
		 explain_classes[class], !!(class_type & MPAK_FLAG_EXTERN), type, type_name);
	explain_byte(fr, MOBITEX_MPAK_CLASS_TYPE, text);
	if (class == MPAK_CLASS_PSUBCOM)
		explain_psubcom(mobitex, type, !!(class_type & MPAK_FLAG_EXTERN));
	else if (class == MPAK_CLASS_DTESERV)
		explain_dteserv(mobitex, type, flags);
	else
		explain_payload(mobitex, MOBITEX_LC_BYTES + MPAK_HEADER_BYTES, "payload");
}

/* ---- Blocks and the frame ---- */

static void explain_blocks(const struct explain_frame *fr)
{
	int blk, i;

	for (blk = 0; blk < fr->blocks; blk++) {
		const uint8_t *bytes = fr->data + (size_t)blk * MOBITEX_DATA_BYTES;

		printf(EXPLAIN_INDENT "block %2d:", blk);
		for (i = 0; i < MOBITEX_DATA_BYTES; i++)
			printf(" %02X", bytes[i]);
		printf("  ");
		explain_text(bytes, MOBITEX_DATA_BYTES);
		printf("%s\n", (fr->bad & (1U << blk)) ? "  BAD (CRC or FEC)" : "");
	}
}

static const char *explain_cflags(uint8_t cflags)
{
	if (cflags & MOBITEX_CFLAGS_FREE_CYCLE)
		return "bit 2: opens the free cycle";
	if (cflags & MOBITEX_CFLAGS_HEADER_ONLY)
		return "bit 1: header only, no blocks";
	if (cflags & MOBITEX_CFLAGS_SHORT_BLOCK)
		return "bit 0: a short block, or header only";
	return "data blocks follow";
}

/* The first line of a frame: its start (the first bit of its bit sync), its length on air with
 * that many bits of blocks after the header, the gap since the end of the frame before, its frame
 * sync and header */
static void explain_header_line(mobitex_t *mobitex, const char *what, int block_bits)
{
	const mobitex_frame_header_t *header = &mobitex->frame_header;
	int index = mobitex->rx_frsync_index;
	double length = (double)(MOBITEX_BITSYNC_BITS + MOBITEX_FRSYNC_BITS + MOBITEX_HEADER_BITS + block_bits)
			/ MOBITEX_BAUD;

	printf("%9.3f s  %s, %.1f ms", mobitex->rx_frame_s, what, length * EXPLAIN_MS_PER_S);
	if (mobitex->rx_explain_end > 0.0)
		printf(", %.1f ms after the frame before",
		       (mobitex->rx_frame_s - mobitex->rx_explain_end) * EXPLAIN_MS_PER_S);
	printf(": frame sync %04X (network %d), base ID %d, area ID %d (shown as %02X%02X), CFlags %X (%s)\n",
	       index >= 0 && index < MOBITEX_FRSYNC_COUNT ? mobitex_frsyncs[index] : 0, index, header->base_id,
	       header->area_id, header->area_id, header->base_id, header->cflags, explain_cflags(header->cflags));
	mobitex->rx_explain_end = mobitex->rx_frame_s + length;
}

void mobitex_explain_header_only(mobitex_t *mobitex, const char *what)
{
	if (mobitex_explain)
		explain_header_line(mobitex, what, 0);
}

void mobitex_explain_short_block(mobitex_t *mobitex, const uint8_t data[MOBITEX_SHORT_DATA_BYTES], int fec_errors)
{
	uint8_t tag_seq = data[MOBITEX_SBF_ACK_SEQ];
	int i;

	if (!mobitex_explain)
		return;
	explain_header_line(mobitex, "short block", MOBITEX_SHORT_BITS);
	printf(EXPLAIN_INDENT "bytes %d-%d = %06X  MAN: the sender\n", MOBITEX_SBF_ACK_MAN,
	       MOBITEX_SBF_ACK_MAN + MOBITEX_MAN_BYTES - 1,
	       osmo_load32be_ext_2(data + MOBITEX_SBF_ACK_MAN, MOBITEX_MAN_BYTES));
	if ((tag_seq & MOBITEX_SBF_ACK_TAG_MASK) == MOBITEX_SBF_ACK_TAG)
		printf(EXPLAIN_INDENT "byte %2d = %02X  SBF_ACK tag %d (bits 7-4), sequence number %d (bits 3-0) "
		       "of the acknowledged MRM\n", MOBITEX_SBF_ACK_SEQ, tag_seq,
		       tag_seq >> MOBITEX_LC_NIBBLE_BITS, tag_seq & MOBITEX_LC_NIBBLE_MASK);
	else
		printf(EXPLAIN_INDENT "byte %2d = %02X  tag %d (bits 7-4): not an SBF_ACK, the block is dropped\n",
		       MOBITEX_SBF_ACK_SEQ, tag_seq, tag_seq >> MOBITEX_LC_NIBBLE_BITS);
	printf(EXPLAIN_INDENT "short block:");
	for (i = 0; i < MOBITEX_SHORT_DATA_BYTES; i++)
		printf(" %02X", data[i]);
	printf("  ");
	explain_text(data, MOBITEX_SHORT_DATA_BYTES);
	printf("\n");
	if (fec_errors)
		printf(EXPLAIN_INDENT "FEC corrected %d bit errors\n", fec_errors);
}

void mobitex_explain_frame(mobitex_t *mobitex, const char *name)
{
	struct explain_frame fr;
	int blk, k;

	if (!mobitex_explain)
		return;
	memset(&fr, 0, sizeof(fr));
	fr.blocks = mobitex->rx_block_number;
	if (fr.blocks > MOBITEX_MAX_BLOCKS)
		fr.blocks = MOBITEX_MAX_BLOCKS;
	for (blk = 0; blk < fr.blocks; blk++) {
		for (k = 0; k < MOBITEX_DATA_BYTES; k++)
			fr.data[blk * MOBITEX_DATA_BYTES + k] = (uint8_t)mobitex->rx_data_blocks[blk][k];
	}
	fr.len = fr.blocks * MOBITEX_DATA_BYTES;
	fr.bad = mobitex->rx_bad_blocks;

	explain_header_line(mobitex, name, fr.blocks * MOBITEX_BLOCK_BITS);
	explain_link_control(mobitex, &fr, name);
	switch (mobitex->link_control.frame_id) {
	case MOBITEX_FT_FRI:
		explain_fri(&fr);
		break;
	case MOBITEX_FT_SVP:
		explain_svp(mobitex, &fr);
		break;
	case MOBITEX_FT_MRM:
		explain_mrm(mobitex, &fr);
		break;
	case MOBITEX_FT_REB:
		explain_reb(&fr);
		break;
	case MOBITEX_FT_ABD:
	case MOBITEX_FT_ABL:
		explain_access_request(&fr);
		break;
	case MOBITEX_FT_BKD:
		explain_bkd(&fr);
		break;
	case MOBITEX_FT_ACK:
	case MOBITEX_FT_NACK:
	case MOBITEX_FT_ATD:
	case MOBITEX_FT_ATL:
	case MOBITEX_FT_AKT:
		explain_rest(&fr, MOBITEX_LC_BYTES, MOBITEX_DATA_BYTES - 1, "not used");
		break;
	default:
		explain_rest(&fr, MOBITEX_LC_BYTES, fr.len - 1, "frame type not decoded");
	}
	explain_blocks(&fr);
	if (mobitex->rx_fec_errors_total)
		printf(EXPLAIN_INDENT "FEC corrected %d bit errors\n", mobitex->rx_fec_errors_total);
}
