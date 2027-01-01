/* Mobitex protocol engine: the frames and MPAKs received, the frames sent and when they are sent,
 * and the messages to and from the gateway. */

#define CHAN mobitex->sender.kanal

#include <stddef.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>
#include <errno.h>
#include <osmocom/core/bit16gen.h>
#include <osmocom/core/bit32gen.h>
#include <osmocom/core/bit64gen.h>
#include <osmocom/core/logging.h>
#include <osmocom/core/utils.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/cause.h"
#include "../libcontrol/control.h"
#include "mobitex.h"
#include "gateway.h"
#include "frame.h"
#include "dsp.h"
#include "explain.h"
#include "psub.h"

/* ---- The base's own timings and limits ---- */

/* The bit sync is sent once before each frame, after the carrier too, as base stations on air
 * send it. */
#define MOBITEX_TX_PREAMBLE_REPS	1
/* The bits before the first block of a frame: bit sync, frame sync and the frame header */
#define MOBITEX_TX_HEAD_BITS	(MOBITEX_TX_PREAMBLE_REPS * MOBITEX_BITSYNC_BITS + MOBITEX_FRSYNC_BITS \
				 + MOBITEX_HEADER_BITS)
/* SVP1 and SVP3 byte 10, TIME_TO_NEXT, as base stations on air send it */
#define MOBITEX_SVP1_TIME_TO_NEXT	9
/* Timings of the sweep (s) */
#define MOBITEX_SWEEP_FIRST_S		1.0	/* from the start to the first sweep, at least */
#define MOBITEX_SWEEP_MARGIN_S		0.01	/* free time before a sweep */
#define MOBITEX_SWEEP_LATE_S		0.05	/* a sweep later than this is logged */
#define MOBITEX_US_PER_S		1000000.0
/* From FRI to FRI while nothing else is to be sent, as base stations on air send it (s) */
#define MOBITEX_FRI_IDLE_S		0.4
/* Blocks of an SVP5 (one MAN) */
#define MOBITEX_SVP5_BLOCKS		2
/* The roam signal: at most this long between two (s), MIS 1551-CNH160 014 Typical Network
 * Parameter Values; a terminal's channel scan lasts SCAN_TIME × 100 ms less 100 ms and may want two
 * of them in it: three periods fit into the scan, so a frame in progress that delays one still
 * leaves two in any scan */
#define MOBITEX_ROAM_INTERVAL_S		0.5
#define MOBITEX_SCAN_TIME_UNIT_S	0.1
#define MOBITEX_SCAN_DWELL_LESS_S	0.1
#define MOBITEX_SCAN_ROAM_PERIODS	3.0
/* Some terminals start slot 0 of the free cycle this long after the FRI head (s) */
#define MOBITEX_FREE_CYCLE_LEAD_S	0.038
/* With channel orders on, an SVP2 goes into every 4th sweep */
#define MOBITEX_SVP2_EVERY	4
/* Mobile mode: the wait after an access request before it is repeated, at least this, plus up to
 * the spread */
#define MOBITEX_ACCESS_BACKOFF_MIN_S		0.1
#define MOBITEX_ACCESS_BACKOFF_SPREAD_MS	900
/* A second short ACK with the same MAN and sequence number within this time is a copy (s) */
#define MOBITEX_SBF_ACK_COPY_S		0.5
/* Room for the text shown for a received frame, and for a payload of up to 562 bytes shown as hex
 * (3 characters a byte) or as text */
#define MOBITEX_RX_TEXT_BYTES		4096
#define MOBITEX_RX_PAYLOAD_TEXT_BYTES	2048
/* Room for the flags of an MPAK header as logged */
#define MOBITEX_RX_FLAGS_BYTES		64
/* Room for the name of a higher protocol ID as logged, in brackets after a space */
#define MOBITEX_RX_HPID_BYTES		64
/* The base ID shown for a received frame: area and base ID as 4 hex digits */
#define MOBITEX_RX_BASE_ID_BYTES	5
/* A byte shown in hex takes 2 digits and a space; with the end of the string, 4 bytes of room */
#define MOBITEX_HEX_BYTE_ROOM		4
/* A MAN shown in a list takes up to 12 characters (" MAN=" and 6 hex digits), with the end of
 * the string */
#define MOBITEX_LIST_MAN_ROOM		12

static void mobitex_msg_receive(const char *channel, const char *base_id, uint8_t frame_type, uint32_t dest_man,
				uint32_t sender_man, const char *message);
static void mobitex_tx_frame(mobitex_t *mobitex, const mobitex_msg_t *msg);
static void mobitex_tx_sub_man(mobitex_t *mobitex, uint32_t mobile_man, uint8_t mpak_type, uint32_t sub_man);
static void mobitex_tx_flexlist(mobitex_t *mobitex, uint32_t mobile_man);
static void mobitex_tx_live(mobitex_t *mobitex, uint32_t mobile_man);
static void mobitex_tx_grouplist(mobitex_t *mobitex, uint32_t mobile_man);
static void mobitex_time_tick(mobitex_t *mobitex);
static void mobitex_tx_time_registered(mobitex_t *mobitex, uint32_t mobile_man);

/* Send SVP2 channel orders (set by main when --upfreq/--dofreq is given) */
int mobitex_svp2_orders = 0;
/* neighbour channels for the SVP3 channel list (--svp3-channel), after our own */
struct mobitex_svp3_chan mobitex_svp3_list[MOBITEX_SVP3_NEIGHBOURS];
int mobitex_svp3_list_n = 0;
/* SVP1/SVP3 and FRI byte 17, REVISION INFO (--revision-info) */
int mobitex_revision_info = 0;
/* SVP6 byte 12: the traffic list's length (--svp6-count) */
enum mobitex_svp6_count mobitex_svp6_count = MOBITEX_SVP6_COUNT_BOTH;
enum mobitex_idle_fill mobitex_idle_fill = MOBITEX_IDLE_FILL_ALTERNATE;

/* ---- Instances ---- */

/* The transceiver and the signal processing of a new instance. */
static int mobitex_init_transceiver(mobitex_t *mobitex, const char *kanal, double rx_frequency,
				    double tx_frequency, const char *device, int use_sdr, int samplerate,
				    double rx_gain, double tx_gain, double deviation, double polarity,
				    const char *write_rx_wave, const char *write_tx_wave,
				    const char *read_rx_wave, const char *read_tx_wave, int loopback)
{
	int rc;

	LOGP(DDSP, LOGL_DEBUG, "Mobitex-8000 mode selected (8000 baud, GMSK).\n");
	LOGP(DDSP, LOGL_DEBUG, "Creating 'Mobitex' instance for 'Kanal' = %s (sample rate %d).\n", kanal, samplerate);
	/* the transmit and the receive frequency of a channel pair differ */
	rc = sender_create(&mobitex->sender, kanal, tx_frequency, rx_frequency, device, use_sdr, samplerate, rx_gain,
			   tx_gain, 0, 0, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback,
			   PAGING_SIGNAL_NONE);
	if (rc < 0) {
		LOGP(DDSP, LOGL_ERROR, "Failed to init transceiver process!\n");
		return rc;
	}
	rc = dsp_init_sender(mobitex, samplerate, deviation, polarity);
	if (rc < 0)
		LOGP(DDSP, LOGL_ERROR, "Failed to init audio processing!\n");
	return rc;
}

/* The parameters the base sends in its sweeps: SVP1 and SVP3 (roaming and link), SVP2 and SVP4
 * (the channel pair), SVP6 (battery saving). */
static void mobitex_set_sweep_params(mobitex_t *mobitex, uint8_t txpow, uint8_t rssi_proc, uint8_t rssi_period,
				     uint8_t scan_time, uint8_t bad_base, uint8_t good_base, uint8_t better_base,
				     uint16_t upfreq, uint16_t dofreq, uint8_t cycle_time, uint8_t time_to_next,
				     uint8_t transaction_time, uint8_t eval_current, uint8_t eval_others,
				     uint8_t deep_sleep_inhibit)
{
	mobitex->tx_txpow = txpow;
	mobitex->tx_rssi_proc = rssi_proc;
	mobitex->tx_rssi_period = rssi_period;
	mobitex->tx_scan_time = scan_time;
	mobitex->tx_bad_base = bad_base;
	mobitex->tx_good_base = good_base;
	mobitex->tx_better_base = better_base;
	mobitex->tx_upfreq = upfreq;
	mobitex->tx_dofreq = dofreq;
	mobitex->tx_cycle_time = cycle_time;
	mobitex->tx_time_to_next = time_to_next;
	mobitex->tx_transaction_time = transaction_time;
	mobitex->tx_eval_current = eval_current;
	mobitex->tx_eval_others = eval_others;
	mobitex->tx_deep_sleep_inhibit = deep_sleep_inhibit;
}

/* The parameters of the free cycle the base sends in its FRI, and the access state. */
static void mobitex_set_fri_params(mobitex_t *mobitex, uint8_t slot_length, uint8_t free_slots, uint8_t rand_slots,
				   uint8_t max_rep, uint8_t max_access, uint8_t timeout, double fri_interval)
{
	mobitex->tx_slot_length = slot_length;
	mobitex->tx_free_slots = free_slots;
	mobitex->tx_rand_slots = rand_slots;
	mobitex->tx_max_rep = max_rep;
	mobitex->tx_max_access = max_access;
	mobitex->tx_max_speech = 0;
	mobitex->tx_timeout = timeout;
	mobitex->tx_fri_prio = 0;
	mobitex->tx_revision_info = mobitex_revision_info;
	mobitex->tx_fri_interval = fri_interval;
	mobitex->tx_access_retries = 0;
	mobitex->tx_access_max_retries = MOBITEX_ACCESS_MAX_RETRIES;
	mobitex->tx_access_backoff = 0.0;
}

int mobitex_create(const char *kanal, double rx_frequency, double tx_frequency,
                   const char *device, int use_sdr, int samplerate,
                   double rx_gain, double tx_gain,
                   int tx, int rx,
                   double deviation, double polarity,
                   int scrambling, int ramnet,
                   uint16_t bitsync, int frsync_index,
                   int base_id, int area_id, uint32_t base_man,
                   double svp_interval, int fbi,
                   uint8_t txpow, uint8_t rssi_proc, uint8_t rssi_period,
                   uint8_t scan_time, uint8_t bad_base, uint8_t good_base,
                   uint8_t better_base, uint16_t upfreq, uint16_t dofreq,
                   uint8_t cycle_time, uint8_t time_to_next,
                   uint8_t transaction_time, uint8_t eval_current,
                   uint8_t eval_others, uint8_t deep_sleep_inhibit,
                   uint8_t slot_length, uint8_t free_slots, uint8_t rand_slots,
                   uint8_t max_rep, uint8_t max_access, uint8_t timeout,
                   double fri_interval,
                   const char *write_rx_wave, const char *write_tx_wave,
                   const char *read_rx_wave, const char *read_tx_wave,
                   int loopback)
{
	mobitex_t *mobitex;
	int rc;

	mobitex = calloc(1, sizeof(*mobitex));
	if (!mobitex) {
		LOGP(DDSP, LOGL_ERROR, "No memory!\n");
		return -ENOMEM;
	}
	rc = mobitex_init_transceiver(mobitex, kanal, rx_frequency, tx_frequency, device, use_sdr, samplerate,
				      rx_gain, tx_gain, deviation, polarity, write_rx_wave, write_tx_wave,
				      read_rx_wave, read_tx_wave, loopback);
	if (rc < 0) {
		mobitex_destroy(&mobitex->sender);
		return rc;
	}

	mobitex->tx = tx;
	mobitex->rx = rx;
	mobitex->scrambling = scrambling;
	mobitex->ramnet = ramnet;
	mobitex->bitsync = bitsync;
	mobitex->frsync_index = frsync_index;
	mobitex->tx_base_id = base_id;
	mobitex->tx_area_id = area_id;
	mobitex->tx_base_man = base_man;
	mobitex->tx_svp_interval = svp_interval;
	mobitex->tx_fbi = fbi;
	mobitex->tx_svp_auto = (tx ? 1 : 0);
	mobitex_set_sweep_params(mobitex, txpow, rssi_proc, rssi_period, scan_time, bad_base, good_base, better_base,
				 upfreq, dofreq, cycle_time, time_to_next, transaction_time, eval_current, eval_others,
				 deep_sleep_inhibit);
	mobitex_set_fri_params(mobitex, slot_length, free_slots, rand_slots, max_rep, max_access, timeout,
			       fri_interval);
	mobitex->link = mobitex_link_defaults;
	mobitex->link_shift = mobitex->link.ul_delay;
	mobitex->link_dev = mobitex->link.ul_slack / MOBITEX_LINK_SLACK_PER_DEV;

	LOGP(DDSP, LOGL_NOTICE, "Created 'Kanal' %s\n", kanal);
	return 0;
}

void mobitex_destroy(sender_t *sender)
{
	mobitex_t *mobitex = (mobitex_t *)sender;
	mobitex_msg_t *msg;

	LOGP_CHAN(DDSP, LOGL_DEBUG, "Destroying 'Mobitex' instance for 'Kanal' = %s.\n", sender->kanal);

	link_destroy(mobitex);

	/* free TX message queue */
	while (mobitex->msg_list) {
		msg = mobitex->msg_list;
		mobitex->msg_list = msg->next;
		free(msg);
	}

	dsp_cleanup_sender(mobitex);
	sender_destroy(&mobitex->sender);
	free(mobitex);
}

/* ---- Received MPAKs: names and payload ---- */

/* The type-dependent data of a received MPAK: from the byte after the MPAK header, or after its
 * address list, to the end of the frame. The decoders read the fixed fields of a type at their
 * positions whether the MPAK is that long or not; data points into rx_stream, so every such
 * position lies inside it. sendlist points to the address list of a PSUBCOM MPAK with SENDLIST_F,
 * or else is NULL. */
struct mobitex_rx_payload {
	const uint8_t *data;
	int len;
	const uint8_t *sendlist;
};

/* Traffic states (MPAK flags byte, bits 7-5) */
static const char *const mobitex_traffic_state_names[MPAK_TRAFFIC_STATE_MASK + 1] = {
	[MPAK_TS_OK] = "OK",
	[MPAK_TS_FROM_MAIL] = "FROM_MAIL",
	[MPAK_TS_IN_MAIL] = "IN_MAIL",
	[MPAK_TS_NO_TRANSFER] = "NO_TRANSFER",
	[MPAK_TS_ILLEGAL] = "ILLEGAL",
	[MPAK_TS_CONGEST] = "CONGEST",
	[MPAK_TS_ERROR] = "ERROR",
	[MPAK_TS_BUSY] = "BUSY",
};

const char *mobitex_traffic_state_name(int traffic_state)
{
	return mobitex_traffic_state_names[traffic_state & MPAK_TRAFFIC_STATE_MASK];
}

/* PSUBCOM packet types (class 0) */
static const char *const mobitex_psubcom_names[] = {
	[MPAK_PSUB_TEXT] = "TEXT",
	[MPAK_PSUB_DATA] = "DATA",
	[MPAK_PSUB_STATUS] = "STATUS",
	[MPAK_PSUB_HPDATA] = "HPDATA",
};

const char *mobitex_psubcom_name(uint8_t mpak_type, uint8_t extern_f)
{
	if (extern_f)
		return (mpak_type == MPAK_PSUB_EXTPAK) ? "EXTPAK" : "EXT_UNKNOWN";
	if (mpak_type < ARRAY_SIZE(mobitex_psubcom_names) && mobitex_psubcom_names[mpak_type])
		return mobitex_psubcom_names[mpak_type];
	return "UNKNOWN";
}

/* Higher protocol IDs of an HPDATA MPAK, as the MIS lists them: 0 is no protocol, 1 to 127 are
 * assigned by the MOA, 128 to 199 and 221 to 255 are free for user applications, and 200 to 220
 * are assigned by network operators. */
enum mobitex_hpid {
	MPAK_HPID_NONE			= 0,
	MPAK_HPID_GATEWAY		= 1,
	MPAK_HPID_OVLS			= 2,
	MPAK_HPID_MTP1			= 3,	/* Mobitex Transport Protocol */
	MPAK_HPID_TWO_WAY_MESSAGING	= 4,
	MPAK_HPID_TCPIP_PACKET_DRIVER	= 5,
	MPAK_HPID_IPP			= 10,	/* Interactive Paging Protocol */
	MPAK_HPID_WAP_WDP		= 11,	/* Wireless Datagram Protocol */
	MPAK_HPID_WAP_WCMP		= 12,	/* Wireless Control Message Protocol */
	MPAK_HPID_X25_TRANSPORT		= 97,
	MPAK_HPID_RELIABLE_MESSAGING	= 98,
	MPAK_HPID_RNMP			= 127,	/* Radio Network Management Protocol */
	MPAK_HPID_SATELLITE_MAN_QUERY	= 220,
};
#define MPAK_HPID_MOA_LAST		127
#define MPAK_HPID_OPERATOR_FIRST	200
#define MPAK_HPID_OPERATOR_LAST		220

static const char *const mobitex_hpid_names[] = {
	[MPAK_HPID_NONE] = "none",
	[MPAK_HPID_GATEWAY] = "Gateway",
	[MPAK_HPID_OVLS] = "OVLS",
	[MPAK_HPID_MTP1] = "MTP/1",
	[MPAK_HPID_TWO_WAY_MESSAGING] = "Two-Way Messaging",
	[MPAK_HPID_TCPIP_PACKET_DRIVER] = "TCP/IP Packet Driver",
	[MPAK_HPID_IPP] = "IPP",
	[MPAK_HPID_WAP_WDP] = "WAP/WDP",
	[MPAK_HPID_WAP_WCMP] = "WAP/WCMP",
	[MPAK_HPID_X25_TRANSPORT] = "X.25 Interface Transport",
	[MPAK_HPID_RELIABLE_MESSAGING] = "Reliable Messaging",
	[MPAK_HPID_RNMP] = "RNMP",
	[MPAK_HPID_SATELLITE_MAN_QUERY] = "Satellite Mobile MAN Query",
};

/* The protocol of a higher protocol ID, or else the range it lies in */
const char *mobitex_hpid_name(uint8_t hpid)
{
	if (hpid < ARRAY_SIZE(mobitex_hpid_names) && mobitex_hpid_names[hpid])
		return mobitex_hpid_names[hpid];
	if (hpid <= MPAK_HPID_MOA_LAST)
		return "MOA range";
	if (hpid >= MPAK_HPID_OPERATOR_FIRST && hpid <= MPAK_HPID_OPERATOR_LAST)
		return "operator range";
	return "user range";
}

/* Copy the received blocks into rx_stream, and set its length from the link control: 18 bytes for
 * each block before the last, and the bytes used in the last block (1 to 18; any other value
 * counts as 18). */
static void mobitex_rx_build_stream(mobitex_t *mobitex)
{
	int blocks = mobitex->link_control.block_length;
	int bytes_last = mobitex->link_control.bytes_last;
	int blk, k;

	if (blocks < 1)
		blocks = 1;
	if (blocks > mobitex->rx_block_number)
		blocks = mobitex->rx_block_number;
	if (blocks > MOBITEX_MAX_BLOCKS)
		blocks = MOBITEX_MAX_BLOCKS;
	if (bytes_last < 1 || bytes_last > MOBITEX_DATA_BYTES)
		bytes_last = MOBITEX_DATA_BYTES;
	for (blk = 0; blk < blocks; blk++)
		for (k = 0; k < MOBITEX_DATA_BYTES; k++)
			mobitex->rx_stream[blk * MOBITEX_DATA_BYTES + k] = (uint8_t)mobitex->rx_data_blocks[blk][k];
	mobitex->rx_stream_len = (blocks > 0) ? MOBITEX_DATA_BYTES * (blocks - 1) + bytes_last : 0;
}

/* The payload of the MPAK in rx_stream. */
static struct mobitex_rx_payload mobitex_rx_payload(const mobitex_t *mobitex)
{
	struct mobitex_rx_payload payload;
	int header = MOBITEX_LC_BYTES + MPAK_HEADER_BYTES;

	payload.data = mobitex->rx_stream + header;
	payload.len = mobitex->rx_stream_len > header ? mobitex->rx_stream_len - header : 0;
	payload.sendlist = NULL;
	return payload;
}

/* The MAN at this position of the payload */
static uint32_t mobitex_payload_man(const struct mobitex_rx_payload *payload, int offset)
{
	return osmo_load32be_ext_2(payload->data + offset, MOBITEX_MAN_BYTES);
}

/* A 9-bit value rotated right by count bits */
static uint32_t mobitex_esn_rotate(uint32_t value, int count)
{
	count %= MOBITEX_ESN_HALF_BITS;
	return ((value >> count) | (value << (MOBITEX_ESN_HALF_BITS - count))) & MOBITEX_ESN_HALF_MASK;
}

/* The ESN from its coded form, as a terminal sends it (layout in mobitex.h). */
static uint32_t mobitex_esn_decode(uint32_t coded)
{
	uint32_t halves = (coded ^ MOBITEX_ESN_CODED_XOR) & MOBITEX_ESN_CODED_MASK;
	int high_rotate = (int)((coded >> MOBITEX_ESN_HIGH_ROTATE_SHIFT) & MOBITEX_ESN_ROTATE_MASK)
			  + MOBITEX_ESN_HIGH_ROTATE_BASE;
	int low_rotate = (int)((coded >> MOBITEX_ESN_LOW_ROTATE_SHIFT) & MOBITEX_ESN_ROTATE_MASK)
			 + MOBITEX_ESN_LOW_ROTATE_BASE;
	uint32_t high = mobitex_esn_rotate(halves >> MOBITEX_ESN_HALF_BITS, high_rotate);
	uint32_t low = mobitex_esn_rotate(halves & MOBITEX_ESN_HALF_MASK, low_rotate);

	return (coded & ~(uint32_t)MOBITEX_ESN_CODED_MASK) | (high << MOBITEX_ESN_HALF_BITS) | low;
}

/* The coded ESN at this position of the payload, shown decoded, as the three numbers a terminal
 * shows, and as received. */
static void mobitex_fmt_esn(const struct mobitex_rx_payload *payload, int offset, char *buf, int bufsize)
{
	uint32_t coded, esn;

	if (payload->len < offset + MOBITEX_ESN_BYTES) {
		snprintf(buf, bufsize, "(no ESN: %d payload bytes)", payload->len);
		return;
	}
	coded = osmo_load32be(payload->data + offset);
	esn = mobitex_esn_decode(coded);
	snprintf(buf, bufsize, "ESN=%08X (MSN %u/%u/%u, on air %08X)", esn, esn >> MOBITEX_ESN_FIRST_SHIFT,
		 (esn >> MOBITEX_ESN_SECOND_SHIFT) & MOBITEX_ESN_SECOND_MASK, esn & MOBITEX_ESN_CODED_MASK, coded);
}

/* The payload from this position to its end as hex bytes, "(empty)" for none. */
static void mobitex_fmt_hex(const struct mobitex_rx_payload *payload, int from, char *buf, int bufsize)
{
	int i, pos = 0;

	buf[0] = '\0';
	for (i = from; i < payload->len && pos + MOBITEX_HEX_BYTE_ROOM < bufsize; i++)
		pos += snprintf(buf + pos, bufsize - pos, "%02X%s", payload->data[i],
				(i + 1 < payload->len) ? " " : "");
	if (from >= payload->len)
		snprintf(buf, bufsize, "(empty)");
}

/* ---- Received DTESERV MPAKs (class 3, MIS chapter 8) ----
 * The sender of a DTESERV MPAK from a mobile is the mobile, its addressee MAN 1. Each decoder
 * writes the payload as shown into buf. */

typedef void mobitex_payload_decoder(const struct mobitex_rx_payload *payload, char *buf, int bufsize);

static int mobitex_is_printable(uint8_t byte)
{
	return byte >= ' ' && byte <= '~';
}

/* BORN, ROAM, ESNINFO: the coded ESN */
static void mobitex_decode_dteserv_esn(const struct mobitex_rx_payload *payload, char *buf, int bufsize)
{
	mobitex_fmt_esn(payload, MPAK_DTE_AT_ESN, buf, bufsize);
}

/* ACTIVE: the coded ESN; it carries no mode */
static void mobitex_decode_dteserv_active(const struct mobitex_rx_payload *payload, char *buf, int bufsize)
{
	if (payload->len >= MOBITEX_ESN_BYTES)
		mobitex_fmt_esn(payload, MPAK_DTE_AT_ESN, buf, bufsize);
	else
		snprintf(buf, bufsize, "(%d bytes, no ESN)", payload->len);
}

/* LOGINREQ: the subscription MAN and the password; a password character that is not printable,
 * or missing, is shown as a space. */
static void mobitex_decode_dteserv_loginreq(const struct mobitex_rx_payload *payload, char *buf, int bufsize)
{
	char password[MPAK_DTE_PASSWORD_BYTES + 1];
	int i;

	for (i = 0; i < MPAK_DTE_PASSWORD_BYTES; i++) {
		int pos = MPAK_DTE_AT_PASSWORD + i;

		password[i] = ' ';
		if (pos < payload->len && mobitex_is_printable(payload->data[pos]))
			password[i] = (char)payload->data[pos];
	}
	password[MPAK_DTE_PASSWORD_BYTES] = '\0';
	snprintf(buf, bufsize, "SubMAN=%06X Password=\"%s\"", mobitex_payload_man(payload, MPAK_DTE_AT_SUB_MAN),
		 password);
}

/* LOGINGRA, LOGINREF, LOGOUT, LOGOUTORD: the subscription MAN */
static void mobitex_decode_dteserv_sub_man(const struct mobitex_rx_payload *payload, char *buf, int bufsize)
{
	snprintf(buf, bufsize, "SubMAN=%06X", mobitex_payload_man(payload, MPAK_DTE_AT_SUB_MAN));
}

/* A 3-byte time stamp as the date and time it gives, "YYYY-MM-DD HH:MM", or "not set" when it is 0
 * as a sender leaves it. The stamp counts local wall-clock minutes, so it is converted without a
 * time zone. */
void mobitex_time_text(const uint8_t *stamp, char *buf, int bufsize)
{
	uint32_t minutes = osmo_load32be_ext_2(stamp, MPAK_TIME_BYTES);
	time_t seconds = MOBITEX_TIME_EPOCH_S + (time_t)minutes * MOBITEX_S_PER_MINUTE;
	struct tm date;

	if (!minutes || !gmtime_r(&seconds, &date)) {
		snprintf(buf, bufsize, "not set");
		return;
	}
	strftime(buf, (size_t)bufsize, "%Y-%m-%d %H:%M", &date);
}

/* TIME: the 3 time bytes as hex, and the date they give */
static void mobitex_decode_dteserv_time(const struct mobitex_rx_payload *payload, char *buf, int bufsize)
{
	const uint8_t *stamp = payload->data + MPAK_DTE_AT_TIME;
	char date[MOBITEX_TIME_TEXT_BYTES];

	mobitex_time_text(stamp, date, sizeof(date));
	snprintf(buf, bufsize, "Time=%02X%02X%02X (%s)", stamp[0], stamp[1], stamp[2], date);
}

/* GROUPLIST, FLEXLIST: the count, and the MANs the payload holds of them */
static void mobitex_decode_man_list(const struct mobitex_rx_payload *payload, const char *what, char *buf,
				    int bufsize)
{
	int count = payload->data[MPAK_DTE_AT_LIST_COUNT], i, pos;

	pos = snprintf(buf, bufsize, "%s=%d", what, count);
	for (i = 0; i < count; i++) {
		int offset = MPAK_DTE_AT_LIST_MANS + MOBITEX_MAN_BYTES * i;

		if (offset + MOBITEX_MAN_BYTES > payload->len || pos + MOBITEX_LIST_MAN_ROOM >= bufsize)
			break;
		pos += snprintf(buf + pos, bufsize - pos, " MAN=%06X", mobitex_payload_man(payload, offset));
	}
}

static void mobitex_decode_dteserv_grouplist(const struct mobitex_rx_payload *payload, char *buf, int bufsize)
{
	mobitex_decode_man_list(payload, "Groups", buf, bufsize);
}

static void mobitex_decode_dteserv_flexlist(const struct mobitex_rx_payload *payload, char *buf, int bufsize)
{
	mobitex_decode_man_list(payload, "Subscriptions", buf, bufsize);
}

/* ESNREQ, ROAMORD, FLEXREQ, INFOREQ: no payload */
static void mobitex_decode_dteserv_esnreq(const struct mobitex_rx_payload *payload __attribute__((unused)), char *buf,
					  int bufsize)
{
	snprintf(buf, bufsize, "(ESN requested)");
}

static void mobitex_decode_dteserv_roamord(const struct mobitex_rx_payload *payload __attribute__((unused)), char *buf,
					   int bufsize)
{
	snprintf(buf, bufsize, "(roaming order)");
}

static void mobitex_decode_dteserv_flexreq(const struct mobitex_rx_payload *payload __attribute__((unused)), char *buf,
					   int bufsize)
{
	snprintf(buf, bufsize, "(flex list requested)");
}

static void mobitex_decode_dteserv_inforeq(const struct mobitex_rx_payload *payload __attribute__((unused)), char *buf,
					   int bufsize)
{
	snprintf(buf, bufsize, "(info requested)");
}

/* MODE: 0 normal, otherwise battery saving */
static void mobitex_decode_dteserv_mode(const struct mobitex_rx_payload *payload, char *buf, int bufsize)
{
	uint8_t mode = payload->data[MPAK_DTE_AT_MODE];

	snprintf(buf, bufsize, "Mode=%d (%s)", mode,
		 mode == MPAK_MODE_NORMAL ? "normal" : mode == MPAK_MODE_BATTERY ? "battery saving" : "reserved");
}

static const char *mobitex_info_working_name(uint8_t method)
{
	if (method == MPAK_INFO_WORKING_DUPLEX)
		return "duplex";
	if (method == MPAK_INFO_WORKING_SIMPLEX)
		return "two-frequency simplex";
	return "not defined";
}

static const char *mobitex_info_class_name(uint8_t channel_class)
{
	if (channel_class == MPAK_INFO_CLASS_INDEPENDENT)
		return "independent receive and transmit channels";
	if (channel_class == MPAK_INFO_CLASS_DUPLEX)
		return "fixed duplex spacing";
	return "not defined";
}

/* The INFO payload of this length as text: the personal subscription MANs the count says, the
 * technical information by name, the duplex spacing for channel class 5, and any bytes after the
 * known fields as hex. A payload shorter than the fixed part is shown by its length only. */
static void mobitex_info_text(const uint8_t *data, int len, char *buf, int bufsize)
{
	static const struct {
		int offset;
		const char *name;
	} yes_no[] = {
		{ MPAK_DTE_AT_INFO_GENERATE, "GenerateConn" },
		{ MPAK_DTE_AT_INFO_RECEIVE, "ReceiveConn" },
		{ MPAK_DTE_AT_INFO_TEXT, "PresentText" },
	};
	struct mobitex_rx_payload payload = { data, len, NULL };
	int count, extra_from = MPAK_DTE_INFO_BYTES, pos, i;
	uint8_t channel_class, method;

	if (len < MPAK_DTE_INFO_BYTES) {
		snprintf(buf, bufsize, "(%d payload bytes, %d needed)", len, MPAK_DTE_INFO_BYTES);
		return;
	}
	count = data[MPAK_DTE_AT_INFO_MAN_COUNT];
	pos = snprintf(buf, bufsize, "MANs=%d", count);
	for (i = 0; i < count && i < MPAK_INFO_MAN_SLOTS && pos < bufsize; i++)
		pos += snprintf(buf + pos, bufsize - pos, " MAN=%06X",
				mobitex_payload_man(&payload, MPAK_DTE_AT_INFO_MANS + MOBITEX_MAN_BYTES * i));
	for (i = 0; i < (int)ARRAY_SIZE(yes_no) && pos < bufsize; i++) {
		uint8_t value = data[yes_no[i].offset];

		if (value <= 1)
			pos += snprintf(buf + pos, bufsize - pos, " %s=%s", yes_no[i].name, value ? "yes" : "no");
		else
			pos += snprintf(buf + pos, bufsize - pos, " %s=%d", yes_no[i].name, value);
	}
	/* The MIS gives only 0 = no for these two; the meaning of other values is in a note it leaves out */
	if (pos < bufsize)
		pos += snprintf(buf + pos, bufsize - pos, " PartlyActive=%d SupervLoop=%d",
				data[MPAK_DTE_AT_INFO_PARTIAL], data[MPAK_DTE_AT_INFO_SUPERVISION]);
	channel_class = data[MPAK_DTE_AT_INFO_CHANNEL_CLASS];
	method = data[MPAK_DTE_AT_INFO_WORKING];
	if (pos < bufsize)
		pos += snprintf(buf + pos, bufsize - pos, " TTI=%d WorkingMethod=%d (%s) Power=%d W SwitchTime=%d ms "
				"FBI=%d Priority=%d ChannelClass=%d (%s)", data[MPAK_DTE_AT_INFO_TTI],
				method, mobitex_info_working_name(method),
				data[MPAK_DTE_AT_INFO_POWER], data[MPAK_DTE_AT_INFO_SWITCH_TIME],
				data[MPAK_DTE_AT_INFO_FBI], data[MPAK_DTE_AT_INFO_PRIORITY], channel_class,
				mobitex_info_class_name(channel_class));
	if ((data[MPAK_DTE_AT_INFO_SPARE] || data[MPAK_DTE_AT_INFO_SPARE + 1]) && pos < bufsize)
		pos += snprintf(buf + pos, bufsize - pos, " Spare=%02X%02X", data[MPAK_DTE_AT_INFO_SPARE],
				data[MPAK_DTE_AT_INFO_SPARE + 1]);
	if (channel_class == MPAK_INFO_CLASS_DUPLEX && pos < bufsize) {
		if (len < MPAK_DTE_AT_INFO_DUPLEX_SPACING + MPAK_INFO_DUPLEX_SPACING_BYTES) {
			pos += snprintf(buf + pos, bufsize - pos, " DuplexSpacing=(missing)");
		} else {
			pos += snprintf(buf + pos, bufsize - pos, " DuplexSpacing=%d channels",
					osmo_load16be(data + MPAK_DTE_AT_INFO_DUPLEX_SPACING));
			extra_from = MPAK_DTE_AT_INFO_DUPLEX_SPACING + MPAK_INFO_DUPLEX_SPACING_BYTES;
		}
	}
	if (extra_from < len && pos < bufsize) {
		pos += snprintf(buf + pos, bufsize - pos, " Extra=");
		if (pos < bufsize)
			mobitex_fmt_hex(&payload, extra_from, buf + pos, bufsize - pos);
	}
}

/* INFO: the terminal information by field */
static void mobitex_decode_dteserv_info(const struct mobitex_rx_payload *payload, char *buf, int bufsize)
{
	mobitex_info_text(payload->data, payload->len, buf, bufsize);
}

/* AREALIST: the bitmap of valid areas, bit n for area ID n, and the command for the areas not
 * valid. A bitmap and a command both 0 bar the terminal from every area. */
static void mobitex_decode_dteserv_arealist(const struct mobitex_rx_payload *payload, char *buf, int bufsize)
{
	uint64_t bitmap = osmo_load64be(payload->data + MPAK_DTE_AT_AREA_BITMAP);
	uint8_t command = payload->data[MPAK_DTE_AT_AREA_COMMAND];
	const char *meaning = "not defined";

	if (command == MPAK_AREALIST_CMD_NOT_USED)
		meaning = bitmap ? "areas not valid must not be used" : "no area may be used";
	else if (command == MPAK_AREALIST_CMD_OTHER_FEE)
		meaning = "areas not valid may be used at a different fee";
	snprintf(buf, bufsize, "Areas=%016llX Command=%d (%s)", (unsigned long long)bitmap, command, meaning);
}

/* The APPLICATION OPTIONS payload of this length as text: the option byte, what bit 0 asks for,
 * and the reserved bits when any is set. */
static void mobitex_appopts_text(const uint8_t *data, int len, char *buf, int bufsize)
{
	uint8_t options, reserved;
	int pos;

	if (len < MPAK_DTE_APPOPTS_BYTES) {
		snprintf(buf, bufsize, "(%d payload bytes, %d needed)", len, MPAK_DTE_APPOPTS_BYTES);
		return;
	}
	options = data[MPAK_DTE_AT_APPOPTS];
	reserved = options & MPAK_APPOPTS_RESERVED_MASK;
	pos = snprintf(buf, bufsize, "Options=%02X (%s in the time stamp field)", options,
		       (options & MPAK_APPOPTS_LOCATION_CODE) ? "mobile location code" : "time");
	if (reserved && pos < bufsize)
		snprintf(buf + pos, bufsize - pos, " Reserved=%02X", reserved);
}

/* APPLICATION OPTIONS: the option byte by its bits */
static void mobitex_decode_dteserv_appopts(const struct mobitex_rx_payload *payload, char *buf, int bufsize)
{
	mobitex_appopts_text(payload->data, payload->len, buf, bufsize);
}

/* INACTIVE, DIE, LIVE, LOWPOWER: nothing shown */
static void mobitex_decode_dteserv_none(const struct mobitex_rx_payload *payload __attribute__((unused)), char *buf,
					int bufsize __attribute__((unused)))
{
	buf[0] = '\0';
}

/* ---- Received PSUBCOM MPAKs (class 0) ---- */

/* The address list of a PSUBCOM MPAK with SENDLIST_F as shown, followed by a space: the number of
 * addressees, then the MANs of the valid ones. A number above 7 is shown with the 7 MANs the list
 * holds. Returns the length written. */
static int mobitex_fmt_sendlist(const uint8_t *list, char *buf, int bufsize)
{
	int count = list[MPAK_SENDLIST_COUNT], valid = count, i, pos;

	pos = snprintf(buf, bufsize, "Addressees=%d", count);
	if (valid > MPAK_SENDLIST_MAX_ADDRESSEES) {
		valid = MPAK_SENDLIST_MAX_ADDRESSEES;
		pos += snprintf(buf + pos, bufsize - pos, " (%d listed)", valid);
	}
	for (i = 0; i < valid && pos + MOBITEX_LIST_MAN_ROOM < bufsize; i++) {
		const uint8_t *man = list + MPAK_SENDLIST_MANS + (size_t)i * MOBITEX_MAN_BYTES;

		pos += snprintf(buf + pos, bufsize - pos, " MAN=%06X", osmo_load32be_ext_2(man, MOBITEX_MAN_BYTES));
	}
	pos += snprintf(buf + pos, bufsize - pos, " ");
	return pos;
}

/* TEXT: the text after the time stamp; a character that is not printable is shown as a dot. */
static void mobitex_fmt_text(const struct mobitex_rx_payload *payload, char *text, int size)
{
	int i, len = 0;

	for (i = MPAK_TIME_BYTES; i < payload->len && len < size - 1; i++) {
		text[len] = '.';
		if (mobitex_is_printable(payload->data[i]))
			text[len] = (char)payload->data[i];
		len++;
	}
	text[len] = '\0';
}

/* The payload of a PSUBCOM MPAK as shown: the address list if it has one, the time stamp, then by
 * type the status code, the higher protocol ID and the data as hex, the text, or else the data as
 * hex. */
static void mobitex_decode_psubcom(const struct mobitex_rx_payload *payload, uint8_t mpak_type, uint8_t extern_f,
				   char *buf, int bufsize)
{
	char data[MOBITEX_RX_PAYLOAD_TEXT_BYTES], date[MOBITEX_TIME_TEXT_BYTES];
	int pos = 0, hp_len;

	if (payload->sendlist)
		pos = mobitex_fmt_sendlist(payload->sendlist, buf, bufsize);
	mobitex_time_text(payload->data, date, sizeof(date));
	pos += snprintf(buf + pos, bufsize - pos, "Time=%02X%02X%02X (%s) ", payload->data[0], payload->data[1],
			payload->data[2], date);
	if (extern_f)
		mpak_type = MPAK_PSUB_DATA;
	switch (mpak_type) {
	case MPAK_PSUB_STATUS:
		snprintf(buf + pos, bufsize - pos, "StatusCode=%d", payload->data[MPAK_PSUB_STATUS_CODE]);
		break;
	case MPAK_PSUB_HPDATA:
		mobitex_fmt_hex(payload, MPAK_PSUB_HPDATA, data, sizeof(data));
		hp_len = payload->len > MPAK_PSUB_HPDATA ? payload->len - MPAK_PSUB_HPDATA : 0;
		snprintf(buf + pos, bufsize - pos, "HPID=%d (%s) Data(%d)=%s", payload->data[MPAK_PSUB_HPID],
			 mobitex_hpid_name(payload->data[MPAK_PSUB_HPID]), hp_len, data);
		break;
	case MPAK_PSUB_TEXT:
		mobitex_fmt_text(payload, data, MOBITEX_TEXT_MAX_BYTES + 1);
		snprintf(buf + pos, bufsize - pos, "Text=\"%s\"", data);
		break;
	default:
		mobitex_fmt_hex(payload, MPAK_TIME_BYTES, data, sizeof(data));
		snprintf(buf + pos, bufsize - pos, "Data=%s", data);
		break;
	}
}

/* ---- What the base does on a received DTESERV MPAK ---- */

/* decoded is the payload as shown */
typedef void mobitex_dteserv_answer(mobitex_t *mobitex, const struct mobitex_rx_payload *payload,
				    const char *decoded);

/* The payload bytes of a LOGINREQ: the subscription MAN and the password (MIS 8:32, 19 octets in all) */
#define MPAK_DTE_LOGINREQ_BYTES		(MPAK_DTE_AT_PASSWORD + MPAK_DTE_PASSWORD_BYTES)

static const char *mobitex_login_refusal(enum psub_login_result result)
{
	switch (result) {
	case PSUB_LOGIN_UNKNOWN:
		return "no such subscription";
	case PSUB_LOGIN_PASSWORD:
		return "wrong password";
	case PSUB_LOGIN_FULL:
		return "the terminal has the most subscriptions a FLEXLIST holds";
	case PSUB_LOGIN_NO_TERMINAL:
		return "the sender has MAN 0";
	default:
		return "granted";
	}
}

/* A login of subscription man at the terminal refused with LOGINREF, for the reason why. The MIS returns a
 * LOGINREQ for an unknown subscription with traffic state ILLEGAL (dialogue 9:20); the base sends LOGINREF instead,
 * as a terminal may take ILLEGAL for an order to deactivate it. */
static void mobitex_tx_loginref(mobitex_t *mobitex, uint32_t terminal, uint32_t man, const char *why)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "LOGINREQ from MAN=%06X for MAN=%06X: %s -- sending LOGINREF.\n", terminal, man,
		  why);
	mobitex_tx_sub_man(mobitex, terminal, MPAK_DTE_LOGINREF, man);
}

/* Subscription man, which has logged in at another terminal, is logged out at old_terminal with LOGOUTORD, and that
 * terminal gets its list with FLEXLIST */
static void mobitex_tx_logoutord(mobitex_t *mobitex, uint32_t old_terminal, uint32_t man)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "Subscription MAN=%06X was logged in at MAN=%06X -- sending LOGOUTORD there.\n",
		  man, old_terminal);
	mobitex_tx_sub_man(mobitex, old_terminal, MPAK_DTE_LOGOUTORD, man);
	mobitex_tx_flexlist(mobitex, old_terminal);
}

static void mobitex_log_from_mail(mobitex_t *mobitex, uint32_t man, int count)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "Subscription MAN=%06X logged in: %d MPAKs from the mailbox go out.\n", man,
		  count);
}

/* A login of subscription man at the terminal granted: the terminal it was logged in at before, if any, gets a
 * LOGOUTORD first (MIS dialogue 9:22); the terminal gets LOGINGRA, then its list with FLEXLIST, then the MPAKs the
 * mailbox kept for the subscription. */
static void mobitex_tx_login_granted(mobitex_t *mobitex, uint32_t terminal, uint32_t man, uint32_t old_terminal)
{
	int from_mail;

	if (old_terminal)
		mobitex_tx_logoutord(mobitex, old_terminal, man);
	LOGP_CHAN(DDSP, LOGL_NOTICE, "LOGINREQ from MAN=%06X for MAN=%06X -- sending LOGINGRA.\n", terminal, man);
	mobitex_tx_sub_man(mobitex, terminal, MPAK_DTE_LOGINGRA, man);
	mobitex_tx_flexlist(mobitex, terminal);
	from_mail = link_psub_login(mobitex, man, terminal);
	if (from_mail)
		mobitex_log_from_mail(mobitex, man, from_mail);
}

/* A LOGINREQ too short to hold the subscription MAN is not answered */
static void mobitex_rx_loginreq_no_man(mobitex_t *mobitex, uint32_t terminal)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "LOGINREQ from MAN=%06X without a subscription MAN, not answered.\n", terminal);
}

/* LOGINREQ with subscriptions defined (MIS dialogues 9:19 and 9:22): a known subscription MAN with its password is
 * granted and logged in at the sending terminal. Any other request is refused with LOGINREF. */
static void mobitex_rx_loginreq_psub(mobitex_t *mobitex, const struct mobitex_rx_payload *payload)
{
	uint32_t terminal = mobitex->mpak_header.sender_man, man, old_terminal;
	enum psub_login_result result;

	if (payload->len < MPAK_DTE_AT_SUB_MAN + MOBITEX_MAN_BYTES) {
		mobitex_rx_loginreq_no_man(mobitex, terminal);
		return;
	}
	man = mobitex_payload_man(payload, MPAK_DTE_AT_SUB_MAN);
	if (payload->len < MPAK_DTE_LOGINREQ_BYTES) {
		mobitex_tx_loginref(mobitex, terminal, man, "password cut short");
		return;
	}
	result = psub_login(terminal, man, payload->data + MPAK_DTE_AT_PASSWORD, &old_terminal);
	if (result == PSUB_LOGIN_GRANTED)
		mobitex_tx_login_granted(mobitex, terminal, man, old_terminal);
	else
		mobitex_tx_loginref(mobitex, terminal, man, mobitex_login_refusal(result));
}

/* LOGINREQ: without subscriptions defined every login is granted, with the terminal's own MAN in the LOGINGRA. */
static void mobitex_rx_loginreq(mobitex_t *mobitex, const struct mobitex_rx_payload *payload,
				const char *decoded __attribute__((unused)))
{
	uint32_t sender = mobitex->mpak_header.sender_man;

	if (!mobitex->tx)
		return;
	if (psub_count()) {
		if (!mobitex_is_mobile_mode(mobitex))
			mobitex_rx_loginreq_psub(mobitex, payload);
		return;
	}
	LOGP_CHAN(DDSP, LOGL_NOTICE, "LOGINREQ from MAN=%06X -- sending LOGINGRA.\n", sender);
	mobitex_tx_sub_man(mobitex, sender, MPAK_DTE_LOGINGRA, sender);
}

/* LOGOUT (MIS 8:38): the MPAK's sender is the subscription and its payload the terminal it logs out from. A
 * LOGOUT with the two the other way round is taken as well. The terminal then gets its list with FLEXLIST. */
static void mobitex_rx_logout(mobitex_t *mobitex, const struct mobitex_rx_payload *payload,
			      const char *decoded __attribute__((unused)))
{
	uint32_t sender = mobitex->mpak_header.sender_man;
	uint32_t named = mobitex_payload_man(payload, MPAK_DTE_AT_TERMINAL_MAN);
	uint32_t terminal = 0;
	const char *what = "no such login, ignored";

	if (mobitex_is_mobile_mode(mobitex))
		return;
	if (!psub_count()) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "LOGOUT from MAN=%06X naming MAN=%06X: no subscriptions defined, ignored.\n",
			  sender, named);
		return;
	}
	if (psub_logout(named, sender)) {
		what = "the sender logged out from the terminal named";
		terminal = named;
	} else if (psub_logout(sender, named)) {
		what = "the subscription named logged out from the sender";
		terminal = sender;
	}
	LOGP_CHAN(DDSP, LOGL_NOTICE, "LOGOUT from MAN=%06X naming MAN=%06X: %s.\n", sender, named, what);
	if (terminal && mobitex->tx)
		mobitex_tx_flexlist(mobitex, terminal);
}

/* FLEXREQ: the MIS has only the network send it (8:58). A terminal that sends it is answered with a FLEXLIST of the
 * subscriptions logged in at it. */
static void mobitex_rx_flexreq(mobitex_t *mobitex, const struct mobitex_rx_payload *payload __attribute__((unused)),
			       const char *decoded __attribute__((unused)))
{
	uint32_t sender = mobitex->mpak_header.sender_man;

	if (!psub_count() || !mobitex->tx || mobitex_is_mobile_mode(mobitex))
		return;
	LOGP_CHAN(DDSP, LOGL_NOTICE, "FLEXREQ from MAN=%06X -- sending FLEXLIST.\n", sender);
	mobitex_tx_flexlist(mobitex, sender);
}

/* Every subscription logged in at the terminal is logged out; returns how many were */
static int mobitex_logout_terminal(mobitex_t *mobitex, uint32_t terminal)
{
	int logged_out = psub_logout_terminal(terminal);

	if (logged_out)
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MAN=%06X: %d subscription(s) logged in at it logged out.\n", terminal,
			  logged_out);
	return logged_out;
}

/* BORN, which a terminal never activated sends instead of ACTIVE: every ESN is accepted with a
 * LIVE, which lets the terminal send, then a GROUPLIST (MIS dialogue 16.2), then the network time. A terminal that
 * sends BORN has cleared its FLEXLIST, so the subscriptions logged in at it are logged out (MIS L15826-15837); when
 * there were any, a FLEXLIST follows the GROUPLIST. */
static void mobitex_rx_born(mobitex_t *mobitex, const struct mobitex_rx_payload *payload __attribute__((unused)),
			    const char *decoded)
{
	uint32_t sender = mobitex->mpak_header.sender_man;
	int logged_out;

	if (!mobitex->tx)
		return;
	logged_out = mobitex_logout_terminal(mobitex, sender);
	link_registered(mobitex, sender);
	LOGP_CHAN(DDSP, LOGL_NOTICE, "BORN from MAN=%06X (%s) -- sending LIVE then GROUPLIST.\n", sender, decoded);
	mobitex_tx_live(mobitex, sender);
	mobitex_tx_grouplist(mobitex, sender);
	if (logged_out)
		mobitex_tx_flexlist(mobitex, sender);
	mobitex_tx_time_registered(mobitex, sender);
}

/* ACTIVE: the mobile is present, also as its answer to an SVP5 (MIS dialogue 7.1). A registration
 * gets the network time, an answer to a poll does not. */
static void mobitex_rx_active(mobitex_t *mobitex, const struct mobitex_rx_payload *payload __attribute__((unused)),
			      const char *decoded __attribute__((unused)))
{
	uint32_t sender = mobitex->mpak_header.sender_man;

	LOGP_CHAN(DDSP, LOGL_NOTICE, "ACTIVE from MAN=%06X -- mobile is present.\n", sender);
	if (!mobitex_is_mobile_mode(mobitex) && link_registered(mobitex, sender))
		mobitex_tx_time_registered(mobitex, sender);
}

/* MODE: from now on the link layer sends a battery saving mobile its traffic after an SVP6 that
 * lists it. */
static void mobitex_rx_mode(mobitex_t *mobitex, const struct mobitex_rx_payload *payload,
			    const char *decoded __attribute__((unused)))
{
	uint8_t mode = payload->data[MPAK_DTE_AT_MODE];

	if (mobitex_is_mobile_mode(mobitex))
		return;
	if (mode > MPAK_MODE_BATTERY)
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MODE from MAN=%06X: reserved value %d, its mode is kept.\n",
			  mobitex->mpak_header.sender_man, mode);
	else
		link_mode(mobitex, mobitex->mpak_header.sender_man, mode == MPAK_MODE_BATTERY);
	link_registered(mobitex, mobitex->mpak_header.sender_man);
}

/* INACTIVE: the mobile powers off (MIS dialogue 8.1). Until it is heard again its traffic waits in
 * the mailbox or goes back to the sender, and it is not polled with SVP5. */
static void mobitex_rx_inactive(mobitex_t *mobitex, const struct mobitex_rx_payload *payload __attribute__((unused)),
				const char *decoded __attribute__((unused)))
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "INACTIVE from MAN=%06X -- mobile going offline.\n",
		  mobitex->mpak_header.sender_man);
	link_inactive(mobitex, mobitex->mpak_header.sender_man);
}

/* ROAM: the mobile registers at this base and gets the network time */
static void mobitex_rx_roam(mobitex_t *mobitex, const struct mobitex_rx_payload *payload __attribute__((unused)),
			    const char *decoded __attribute__((unused)))
{
	uint32_t sender = mobitex->mpak_header.sender_man;

	LOGP_CHAN(DDSP, LOGL_NOTICE, "ROAM from MAN=%06X -- mobile roaming.\n", sender);
	if (!mobitex_is_mobile_mode(mobitex) && link_registered(mobitex, sender))
		mobitex_tx_time_registered(mobitex, sender);
}

/* ESNINFO, the answer to an ESNREQ: the ESN is shown. */
static void mobitex_rx_esninfo(mobitex_t *mobitex, const struct mobitex_rx_payload *payload __attribute__((unused)),
			       const char *decoded)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "ESNINFO from MAN=%06X: %s\n", mobitex->mpak_header.sender_man, decoded);
}

/* The payload bytes the fixed fields of a DTESERV type take */
#define MPAK_DTE_SUB_MAN_BYTES		(MPAK_DTE_AT_SUB_MAN + MOBITEX_MAN_BYTES)
#define MPAK_DTE_TIME_BYTES		(MPAK_DTE_AT_TIME + MPAK_TIME_BYTES)
#define MPAK_DTE_LIST_BYTES		(MPAK_DTE_AT_LIST_COUNT + 1)
#define MPAK_DTE_MODE_BYTES		(MPAK_DTE_AT_MODE + 1)
#define MPAK_DTE_AREALIST_BYTES		(MPAK_DTE_AT_AREA_COMMAND + 1)

/* The DTESERV types: the name, how the payload is shown (none: a reserved type, shown by its
 * number), what the base does on it, and the payload bytes its fixed fields take (a shorter
 * payload is neither shown nor answered; 0: the decoder checks the length itself). */
static const struct mobitex_dteserv_info {
	const char *name;
	mobitex_payload_decoder *decode;
	mobitex_dteserv_answer *answer;
	int min_len;
} mobitex_dteserv_types[MPAK_TYPE_COUNT] = {
	[MPAK_DTE_LOGINREQ] = { "LOGINREQ", mobitex_decode_dteserv_loginreq, mobitex_rx_loginreq, 0 },
	[MPAK_DTE_LOGINGRA] = { "LOGINGRA", mobitex_decode_dteserv_sub_man, NULL, MPAK_DTE_SUB_MAN_BYTES },
	[MPAK_DTE_LOGINREF] = { "LOGINREF", mobitex_decode_dteserv_sub_man, NULL, MPAK_DTE_SUB_MAN_BYTES },
	[MPAK_DTE_LOGOUT] = { "LOGOUT", mobitex_decode_dteserv_sub_man, mobitex_rx_logout, MPAK_DTE_SUB_MAN_BYTES },
	[MPAK_DTE_LOGOUTORD] = { "LOGOUTORD", mobitex_decode_dteserv_sub_man, NULL, MPAK_DTE_SUB_MAN_BYTES },
	[MPAK_DTE_BORN] = { "BORN", mobitex_decode_dteserv_esn, mobitex_rx_born },
	[MPAK_DTE_ACTIVE] = { "ACTIVE", mobitex_decode_dteserv_active, mobitex_rx_active },
	[MPAK_DTE_INACTIVE] = { "INACTIVE", mobitex_decode_dteserv_none, mobitex_rx_inactive },
	[MPAK_DTE_DIE] = { "DIE", mobitex_decode_dteserv_none, NULL },
	[MPAK_DTE_LIVE] = { "LIVE", mobitex_decode_dteserv_none, NULL },
	[MPAK_DTE_ROAMORD] = { "ROAMORD", mobitex_decode_dteserv_roamord, NULL },
	[MPAK_DTE_ROAM] = { "ROAM", mobitex_decode_dteserv_esn, mobitex_rx_roam },
	[MPAK_DTE_GROUPLIST] = { "GROUPLIST", mobitex_decode_dteserv_grouplist, NULL, MPAK_DTE_LIST_BYTES },
	[MPAK_DTE_FLEXREQ] = { "FLEXREQ", mobitex_decode_dteserv_flexreq, mobitex_rx_flexreq },
	[MPAK_DTE_FLEXLIST] = { "FLEXLIST", mobitex_decode_dteserv_flexlist, NULL, MPAK_DTE_LIST_BYTES },
	[MPAK_DTE_INFOREQ] = { "INFOREQ", mobitex_decode_dteserv_inforeq, NULL },
	[MPAK_DTE_INFO] = { "INFO", mobitex_decode_dteserv_info, NULL, MPAK_DTE_INFO_BYTES },
	[MPAK_DTE_TIME] = { "TIME", mobitex_decode_dteserv_time, NULL, MPAK_DTE_TIME_BYTES },
	[MPAK_DTE_AREALIST] = { "AREALIST", mobitex_decode_dteserv_arealist, NULL, MPAK_DTE_AREALIST_BYTES },
	[MPAK_DTE_ESNREQ] = { "ESNREQ", mobitex_decode_dteserv_esnreq, NULL },
	[MPAK_DTE_ESNINFO] = { "ESNINFO", mobitex_decode_dteserv_esn, mobitex_rx_esninfo },
	[MPAK_DTE_MODE] = { "MODE", mobitex_decode_dteserv_mode, mobitex_rx_mode, MPAK_DTE_MODE_BYTES },
	[MPAK_DTE_APPOPTS] = { "APPLICATION OPTIONS", mobitex_decode_dteserv_appopts, NULL, MPAK_DTE_APPOPTS_BYTES },
	[MPAK_DTE_LOWPOWER] = { "LOWPOWER", mobitex_decode_dteserv_none, NULL },
};

const char *mobitex_dteserv_name(uint8_t mpak_type)
{
	if (mpak_type < MPAK_TYPE_COUNT && mobitex_dteserv_types[mpak_type].name)
		return mobitex_dteserv_types[mpak_type].name;
	return "reserved";
}

/* A DTESERV payload of this type as shown into buf: its fields, or else the bytes it lacks when it is shorter
 * than the type's fixed fields. Returns 0 when it is that short, otherwise 1. The decoders read the fixed fields
 * at their positions, so data points into a buffer that holds them. */
int mobitex_dteserv_text(uint8_t mpak_type, const uint8_t *data, int len, char *buf, int bufsize)
{
	uint8_t type = mpak_type & MPAK_TYPE_MASK;
	const struct mobitex_dteserv_info *dteserv = &mobitex_dteserv_types[type];
	struct mobitex_rx_payload payload = { data, len, NULL };

	if (len < dteserv->min_len) {
		snprintf(buf, bufsize, "(%d payload bytes, %d needed)", len, dteserv->min_len);
		return 0;
	}
	if (dteserv->decode)
		dteserv->decode(&payload, buf, bufsize);
	else
		snprintf(buf, bufsize, "(type %d)", type);
	return 1;
}

/* The MPAKs a LOWPOWER MPAK may stand for (MIS 8:81); every other subtype is undefined */
int mobitex_lowpower_subtype_defined(int subtype)
{
	switch (subtype) {
	case MPAK_DTE_ACTIVE:
	case MPAK_DTE_BORN:
	case MPAK_DTE_ESNINFO:
	case MPAK_DTE_INFO:
	case MPAK_DTE_MODE:
	case MPAK_DTE_ROAM:
		return 1;
	default:
		return 0;
	}
}

/* A LOWPOWER MPAK's flags byte as text: the subtype, and the mode with SKIPNUM from SSS */
void mobitex_lowpower_text(uint8_t flags, char *buf, int bufsize)
{
	int subtype = flags & MPAK_LOWPOWER_TYPE_MASK;
	int sss = flags >> MPAK_LOWPOWER_MODE_SHIFT;
	const char *name = mobitex_lowpower_subtype_defined(subtype) ? mobitex_dteserv_name(subtype) : "undefined";

	if (sss <= MPAK_LOWPOWER_SSS_BATTERY_MAX)
		snprintf(buf, bufsize, "subtype %d %s, SSS %d battery saving with SKIPNUM %d", subtype, name, sss,
			 1 << sss);
	else
		snprintf(buf, bufsize, "subtype %d %s, SSS %d %s", subtype, name, sss,
			 sss == MPAK_LOWPOWER_SSS_NORMAL ? "normal" : "spare");
}

/* ---- Received MRMs ---- */

/* The text shown for a received frame's base: area and base ID, 2 hex digits each */
static void mobitex_rx_base_id(const mobitex_t *mobitex, char base_id[MOBITEX_RX_BASE_ID_BYTES])
{
	snprintf(base_id, MOBITEX_RX_BASE_ID_BYTES, "%02X%02X", mobitex->frame_header.area_id,
		 mobitex->frame_header.base_id);
}

/* A LOWPOWER MPAK is taken as the type it stands for, with no traffic state and no flags: its
 * flags byte holds that type instead, and the mobile's mode, which is taken as a MODE MPAK's. An
 * undefined subtype stays LOWPOWER, which nothing answers. */
static void mobitex_rx_lowpower(mobitex_t *mobitex, mobitex_mpak_header_t *header)
{
	uint8_t flags = mobitex->rx_stream[MOBITEX_MPAK_FLAGS];
	int sss = flags >> MPAK_LOWPOWER_MODE_SHIFT;
	char text[MOBITEX_LOWPOWER_TEXT_BYTES];

	mobitex_lowpower_text(flags, text, sizeof(text));
	LOGP_CHAN(DDSP, LOGL_INFO, "DTESERV LOWPOWER (0xDF): %s.\n", text);
	if (!mobitex_is_mobile_mode(mobitex)
	    && (sss <= MPAK_LOWPOWER_SSS_BATTERY_MAX || sss == MPAK_LOWPOWER_SSS_NORMAL))
		link_mode(mobitex, header->sender_man, sss != MPAK_LOWPOWER_SSS_NORMAL);
	header->traffic_state = MPAK_TS_OK;
	header->reserve_f = header->unknown_f = 0;
	header->sendlist_f = header->posack_f = header->mailbox_f = 0;
	if (!mobitex_lowpower_subtype_defined(flags & MPAK_LOWPOWER_TYPE_MASK)) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "LOWPOWER from MAN=%06X: undefined subtype %d, not handled.\n",
			  header->sender_man, flags & MPAK_LOWPOWER_TYPE_MASK);
		return;
	}
	header->mpak_type = flags & MPAK_LOWPOWER_TYPE_MASK;
}

/* The flags of an MPAK header as logged: MAILBOX, POSACK, SENDLIST, UNKNOWN and EXTERN, each
 * followed by a space. */
static void mobitex_fmt_mpak_log_flags(const mobitex_mpak_header_t *header, char *buf, int bufsize)
{
	snprintf(buf, bufsize, "%s%s%s%s%s", header->mailbox_f ? "MAILBOX " : "", header->posack_f ? "POSACK " : "",
		 header->sendlist_f ? "SENDLIST " : "", header->unknown_f ? "UNKNOWN " : "",
		 header->extern_f ? "EXTERN " : "");
}

/* The MPAK header of the received MRM into mpak_header, and logged. */
static void mobitex_rx_mpak_header(mobitex_t *mobitex)
{
	mobitex_mpak_header_t *header = &mobitex->mpak_header;
	char flags[MOBITEX_RX_FLAGS_BYTES], hpid[MOBITEX_RX_HPID_BYTES] = "";

	mobitex_parse_mpak_header(mobitex->rx_stream, header);
	if (header->mpak_class == MPAK_CLASS_DTESERV && header->mpak_type == MPAK_DTE_LOWPOWER)
		mobitex_rx_lowpower(mobitex, header);
	/* The higher protocol ID of an HPDATA with an address list follows the list. */
	if (header->mpak_class == MPAK_CLASS_PSUBCOM && !header->extern_f && header->sendlist_f)
		header->hpid = mobitex->rx_stream[MOBITEX_MPAK_HPID + MPAK_SENDLIST_BYTES];
	mobitex_fmt_mpak_log_flags(header, flags, sizeof(flags));
	if (header->mpak_class == MPAK_CLASS_PSUBCOM && header->mpak_type == MPAK_PSUB_HPDATA && !header->extern_f)
		snprintf(hpid, sizeof(hpid), " (%s)", mobitex_hpid_name(header->hpid));
	LOGP_CHAN(DDSP, LOGL_INFO, "MRM: SenderMAN=%06X DestMAN=%06X Class=%d Type=%d TrafficState=%s(%d) Flags=[%s] "
		  "HPID=%d%s\n", header->sender_man, header->dest_man, header->mpak_class, header->mpak_type,
		  mobitex_traffic_state_name(header->traffic_state), header->traffic_state, flags, header->hpid, hpid);
}

/* A received DTESERV MPAK: its payload as shown into decoded, and the base's answer. */
static void mobitex_rx_dteserv(mobitex_t *mobitex, const struct mobitex_rx_payload *payload, char *decoded,
			       int size)
{
	uint8_t type = mobitex->mpak_header.mpak_type & MPAK_TYPE_MASK;
	const struct mobitex_dteserv_info *dteserv = &mobitex_dteserv_types[type];

	LOGP_CHAN(DDSP, LOGL_INFO, "DTESERV: %s (type %d)\n", mobitex_dteserv_name(type), type);
	if (!mobitex_dteserv_text(type, payload->data, payload->len, decoded, size)) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "DTESERV %s from MAN=%06X: %d payload bytes, too short for its fields.\n",
			  mobitex_dteserv_name(type), mobitex->mpak_header.sender_man, payload->len);
		return;
	}
	if (dteserv->answer)
		dteserv->answer(mobitex, payload, decoded);
}

/* Where a received PSUBCOM MPAK goes. An HPDATA to a gateway MAN (the web proxy, the IP gateway,
 * the activation MAN) goes to the local server; raw IP other than CTP goes to the host's TUN
 * device when it is open. Any PSUBCOM MPAK to a terminal gateway MAN goes to the terminal
 * gateway's server. In base mode anything else goes to link_switch_mpak(): to the addressee,
 * an HPDATA to a MAN that is none to the TUN device as IP, or else back to the sender. An MPAK
 * the mobile returned with UNKNOWN_F goes to link_switch_mpak() whatever its addressee, which
 * sends it back to its sender. */
static void mobitex_rx_psubcom_route(mobitex_t *mobitex, const struct mobitex_rx_payload *payload)
{
	const mobitex_mpak_header_t *header = &mobitex->mpak_header;
	uint32_t sender = header->sender_man, dest = header->dest_man;
	int hpdata = header->mpak_type == MPAK_PSUB_HPDATA && !header->extern_f;
	int mpak_len = mobitex->rx_stream_len - MOBITEX_LC_BYTES;

	if (header->unknown_f) {
		if (!mobitex_is_mobile_mode(mobitex) && mpak_len >= MPAK_HEADER_BYTES)
			link_switch_mpak(mobitex, mobitex->rx_stream + MOBITEX_LC_BYTES, mpak_len);
	} else if (hpdata && dest == mobitex_gw_man()) {
		mobitex_gw_uplink(sender, payload->data, payload->len);
	} else if (hpdata && dest == mobitex_gw_ip_man()) {
		if (!mobitex_gw_tun_raw(sender, payload->data, payload->len))
			mobitex_gw_uplink_ip(sender, payload->data, payload->len);
	} else if (hpdata && dest == mobitex_gw_act_man()) {
		mobitex_gw_uplink_hpdata(sender, dest, payload->data, payload->len);
	} else if (mobitex_gw_is_term_man(dest) && !header->extern_f) {
		mobitex_gw_term_uplink(sender, dest, mobitex->rx_stream[MOBITEX_MPAK_CLASS_TYPE], payload->data,
				       payload->len);
	} else if (!mobitex_is_mobile_mode(mobitex) && mpak_len >= MPAK_HEADER_BYTES) {
		link_switch_mpak(mobitex, mobitex->rx_stream + MOBITEX_LC_BYTES, mpak_len);
	}
}

/* A received PSUBCOM MPAK: its payload as shown into decoded, and passed on as received. The address
 * list of an MPAK with SENDLIST_F and EXTERN_F 0 is shown apart from the type-dependent part that
 * follows it. */
static void mobitex_rx_psubcom(mobitex_t *mobitex, const struct mobitex_rx_payload *payload, char *decoded,
			       int size)
{
	const mobitex_mpak_header_t *header = &mobitex->mpak_header;
	struct mobitex_rx_payload typed = *payload;
	int sendlist = header->sendlist_f && !header->extern_f;

	LOGP_CHAN(DDSP, LOGL_INFO, "PSUBCOM: %s (type %d)\n", mobitex_psubcom_name(header->mpak_type, header->extern_f),
		  header->mpak_type);
	if (sendlist && payload->len < MPAK_SENDLIST_BYTES) {
		snprintf(decoded, size, "(address list cut short: %d of %d bytes)", payload->len, MPAK_SENDLIST_BYTES);
	} else {
		if (sendlist) {
			typed.sendlist = payload->data;
			typed.data += MPAK_SENDLIST_BYTES;
			typed.len -= MPAK_SENDLIST_BYTES;
		}
		mobitex_decode_psubcom(&typed, header->mpak_type, header->extern_f, decoded, size);
	}
	mobitex_rx_psubcom_route(mobitex, payload);
}

/* The flags of an MPAK header as shown: the traffic state unless it is OK, then POSACK, MAILBOX,
 * UNKNOWN and EXTERN. Returns the length written. */
static int mobitex_fmt_mpak_flags(const mobitex_mpak_header_t *header, char *buf, int bufsize)
{
	int pos = 0;

	buf[0] = '\0';
	if (header->traffic_state != MPAK_TS_OK)
		pos += snprintf(buf + pos, bufsize - pos, " [%s]", mobitex_traffic_state_name(header->traffic_state));
	if (header->posack_f)
		pos += snprintf(buf + pos, bufsize - pos, " [POSACK]");
	if (header->mailbox_f)
		pos += snprintf(buf + pos, bufsize - pos, " [MAILBOX]");
	if (header->unknown_f)
		pos += snprintf(buf + pos, bufsize - pos, " [UNKNOWN]");
	if (header->extern_f)
		pos += snprintf(buf + pos, bufsize - pos, " [EXTERN]");
	return pos;
}

/* Show a received MRM: the type of its MPAK, the flags, the payload as decoded and the number of
 * bit errors the FEC corrected. */
static void mobitex_rx_mrm_show(mobitex_t *mobitex, const char *decoded)
{
	const mobitex_mpak_header_t *header = &mobitex->mpak_header;
	char text[MOBITEX_RX_TEXT_BYTES], base_id[MOBITEX_RX_BASE_ID_BYTES];
	const char *name = "UNKNOWN";
	int pos;

	if (header->mpak_class == MPAK_CLASS_DTESERV)
		name = mobitex_dteserv_name(header->mpak_type);
	else if (header->mpak_class == MPAK_CLASS_PSUBCOM)
		name = mobitex_psubcom_name(header->mpak_type, header->extern_f);
	pos = snprintf(text, sizeof(text), "%s", name);
	pos += mobitex_fmt_mpak_flags(header, text + pos, (int)sizeof(text) - pos);
	if (decoded[0])
		pos += snprintf(text + pos, sizeof(text) - pos, ": %s", decoded);
	if (mobitex->rx_fec_errors_total > 0)
		snprintf(text + pos, sizeof(text) - pos, " [FEC:%d]", mobitex->rx_fec_errors_total);
	mobitex_rx_base_id(mobitex, base_id);
	mobitex_msg_receive(CHAN, base_id, mobitex->link_control.frame_id, header->dest_man, header->sender_man, text);
}

/* A received MRM, complete and new: its MPAK decoded, answered or passed on, and shown. Class 1
 * and 2 MPAKs are shown as hex. */
static void mobitex_rx_process_mrm(mobitex_t *mobitex)
{
	const mobitex_mpak_header_t *header = &mobitex->mpak_header;
	struct mobitex_rx_payload payload = mobitex_rx_payload(mobitex);
	char decoded[MOBITEX_RX_TEXT_BYTES] = "";

	mobitex_rx_mpak_header(mobitex);
	if (header->mpak_class == MPAK_CLASS_DTESERV)
		mobitex_rx_dteserv(mobitex, &payload, decoded, sizeof(decoded));
	else if (header->mpak_class == MPAK_CLASS_PSUBCOM)
		mobitex_rx_psubcom(mobitex, &payload, decoded, sizeof(decoded));
	else
		mobitex_fmt_hex(&payload, 0, decoded, sizeof(decoded));
	mobitex_rx_mrm_show(mobitex, decoded);
}

/* ---- Received sweeps (SVP) ----
 * Each decoder takes the parameters of its sweep type from the first block into mobitex->sweep,
 * logs them and writes them as shown into buf; it returns the length written. Byte positions are
 * in mobitex.h (MOBITEX_SVP_*, MOBITEX_SVP6_*). */

typedef int mobitex_svp_decoder(mobitex_t *mobitex, uint8_t type, char *buf, int bufsize);

/* SVP1 and SVP3: the link and roaming parameters. TIME_TO_NEXT, BASEST and REVISION INFO are
 * shown, not kept. */
static int mobitex_rx_svp_link_params(mobitex_t *mobitex, uint8_t type, char *buf, int bufsize)
{
	const uint8_t *block = mobitex->rx_stream;
	mobitex_sweep_t *sweep = &mobitex->sweep;
	int len;

	sweep->txpow = block[MOBITEX_SVP_TXPOW];
	sweep->rssi_proc = block[MOBITEX_SVP_RSSI_PROC];
	sweep->rssi_period = block[MOBITEX_SVP_RSSI_PERIOD];
	sweep->max_rep = block[MOBITEX_SVP_MAX_REP];
	sweep->scan_time = block[MOBITEX_SVP_SCAN_TIME];
	sweep->bad_base = block[MOBITEX_SVP_BAD_BASE];
	sweep->good_base = block[MOBITEX_SVP_GOOD_BASE];
	sweep->better_base = block[MOBITEX_SVP_BETTER_BASE];
	len = snprintf(buf, bufsize, " TxPow=%d RssiProc=%d RssiPeriod=%d TimeToNext=%d MaxRep=%d BaseSt=%d "
		       "ScanTime=%d BadBase=%d GoodBase=%d BetterBase=%d ShortAck=%d",
		       sweep->txpow, sweep->rssi_proc, sweep->rssi_period, block[MOBITEX_SVP_TIME_TO_NEXT],
		       sweep->max_rep, block[MOBITEX_SVP_BASEST], sweep->scan_time, sweep->bad_base,
		       sweep->good_base, sweep->better_base, block[MOBITEX_SVP_REVISION_INFO]);
	LOGP_CHAN(DDSP, LOGL_INFO, "SVP%d:%s\n", type, buf);
	return len;
}

/* SVP2 and SVP4: a channel order, with the frequency of the downlink channel in the band of
 * --fbi, which no frame carries. */
static int mobitex_rx_svp_channel_order(mobitex_t *mobitex, uint8_t type, char *buf, int bufsize)
{
	const uint8_t *block = mobitex->rx_stream;
	uint8_t command = block[MOBITEX_SVP_ORDER];
	uint16_t up = osmo_load16be(block + MOBITEX_SVP_UPFREQ);
	uint16_t down = osmo_load16be(block + MOBITEX_SVP_DOFREQ);
	double freq = mobitex_fbi_to_freq(mobitex->tx_fbi, down);

	mobitex->sweep.upfreq = up;
	mobitex->sweep.dofreq = down;
	LOGP_CHAN(DDSP, LOGL_INFO, "SVP%d: Command=%d UPFREQ=%d DOFREQ=%d (%.4f MHz)\n", type, command, up, down,
		  freq);
	return snprintf(buf, bufsize, " Command=%d UPFREQ=%d DOFREQ=%d (%.4fMHz)", command, up, down, freq);
}

/* SVP5: the poll of inactive mobiles; its MAN list is not decoded. */
static int mobitex_rx_svp5(mobitex_t *mobitex, uint8_t type __attribute__((unused)), char *buf,
			   int bufsize __attribute__((unused)))
{
	LOGP_CHAN(DDSP, LOGL_INFO, "SVP5: (re-activation poll)\n");
	buf[0] = '\0';
	return 0;
}

/* SVP6: the battery saving parameters; the traffic list is not decoded. */
static int mobitex_rx_svp6(mobitex_t *mobitex, uint8_t type, char *buf, int bufsize)
{
	const uint8_t *block = mobitex->rx_stream;
	mobitex_sweep_t *sweep = &mobitex->sweep;
	int len;

	sweep->cycle_time = block[MOBITEX_SVP6_CYCLE_TIME];
	sweep->time_to_next = block[MOBITEX_SVP6_TIME_TO_NEXT];
	sweep->transaction_time = block[MOBITEX_SVP6_TRANSACTION_TIME];
	sweep->eval_current = block[MOBITEX_SVP6_EVAL_CURRENT];
	sweep->eval_others = block[MOBITEX_SVP6_EVAL_OTHERS];
	sweep->deep_sleep_inhibit = block[MOBITEX_SVP6_NUM] >> MOBITEX_SVP6_INHIBIT_SHIFT;
	len = snprintf(buf, bufsize, " CycleTime=%d TimeToNext=%d TransactionTime=%d EvalCurrent=%d EvalOthers=%d "
		       "DeepSleepInhibit=%d", sweep->cycle_time, sweep->time_to_next, sweep->transaction_time,
		       sweep->eval_current, sweep->eval_others, sweep->deep_sleep_inhibit);
	LOGP_CHAN(DDSP, LOGL_INFO, "SVP%d:%s\n", type, buf);
	return len;
}

static mobitex_svp_decoder *const mobitex_svp_decoders[] = {
	[MOBITEX_SVP1] = mobitex_rx_svp_link_params,
	[MOBITEX_SVP2] = mobitex_rx_svp_channel_order,
	[MOBITEX_SVP3] = mobitex_rx_svp_link_params,
	[MOBITEX_SVP4] = mobitex_rx_svp_channel_order,
	[MOBITEX_SVP5] = mobitex_rx_svp5,
	[MOBITEX_SVP6] = mobitex_rx_svp6,
};

/* The channel list of an SVP1 or SVP3 (layout at MOBITEX_SVP3_LIST_*) as shown: the number of
 * entries, at most MOBITEX_SVP3_LIST_MAX, and the downlink channel of each entry the frame holds,
 * with its frequency in the band of --fbi; entry 0 is the current channel. The length of a sweep
 * is all of its blocks: its link control byte 4 holds no last-block length. The number of entries
 * is kept in mobitex->sweep. Returns the length written. */
static int mobitex_rx_svp_channel_list(mobitex_t *mobitex, char *buf, int bufsize)
{
	const uint8_t *list = mobitex->rx_stream + MOBITEX_DATA_BYTES;
	int count = list[MOBITEX_SVP3_LIST_COUNT], len = MOBITEX_DATA_BYTES * mobitex->link_control.block_length;
	int pos, i;

	if (count > MOBITEX_SVP3_LIST_MAX)
		count = MOBITEX_SVP3_LIST_MAX;
	mobitex->sweep.channels = (uint8_t)count;
	pos = snprintf(buf, bufsize, " Channels=%d", count);
	for (i = 0; i < count && pos < bufsize - 1; i++) {
		int offset = MOBITEX_SVP3_LIST_ENTRIES + MOBITEX_SVP3_ENTRY_BYTES * i + MOBITEX_SVP3_ENTRY_DOWN;
		int channel;
		double freq;

		if (MOBITEX_DATA_BYTES + offset + 1 >= len)
			break;
		channel = osmo_load16be(list + offset);
		freq = mobitex_fbi_to_freq(mobitex->tx_fbi, channel);
		if (freq > 0)
			pos += snprintf(buf + pos, bufsize - pos, " %sCh%d=%.4fMHz", i ? "" : "current ", channel,
					freq);
		else
			pos += snprintf(buf + pos, bufsize - pos, " %sCh%d=FBI?%d", i ? "" : "current ", channel,
					mobitex->tx_fbi);
	}
	return pos;
}

/* A received sweep: its parameters into mobitex->sweep, and shown. A mobile reads the channel list
 * only when the sweep has more than one block and every block is good. */
static void mobitex_rx_process_svp(mobitex_t *mobitex)
{
	char text[MOBITEX_RX_TEXT_BYTES], base_id[MOBITEX_RX_BASE_ID_BYTES];
	uint8_t type = mobitex->rx_stream[MOBITEX_SVP_TYPE];
	int pos;

	mobitex->sweep.type = type;
	mobitex->sweep.has_channel_list = mobitex->link_control.block_length > 1 && !mobitex->rx_bad_blocks;
	pos = snprintf(text, sizeof(text), "SweepType=%d", type);
	if (type < ARRAY_SIZE(mobitex_svp_decoders) && mobitex_svp_decoders[type])
		pos += mobitex_svp_decoders[type](mobitex, type, text + pos, (int)sizeof(text) - pos);
	else
		LOGP_CHAN(DDSP, LOGL_INFO, "SVP: SweepType=%d (unknown)\n", type);
	if (mobitex->sweep.has_channel_list && (type == MOBITEX_SVP1 || type == MOBITEX_SVP3))
		mobitex_rx_svp_channel_list(mobitex, text + pos, (int)sizeof(text) - pos);
	mobitex_rx_base_id(mobitex, base_id);
	/* a sweep is sent to every mobile: the MAN is the addressee, 000000 */
	mobitex_msg_receive(CHAN, base_id, mobitex->link_control.frame_id, mobitex->link_control.man, 0, text);
}

/* ---- Received frames ---- */

/* Whether this instance is a mobile: it sends the mobiles' bit sync */
int mobitex_is_mobile_mode(const mobitex_t *mobitex)
{
	return (mobitex->bitsync == MOBITEX_BITSYNC_MOBILE) ? 1 : 0;
}

/* Whether this instance is a base that transmits, and so answers the mobiles */
static int mobitex_is_base_tx(const mobitex_t *mobitex)
{
	return mobitex->tx && !mobitex_is_mobile_mode(mobitex);
}

/* A received frame as its handler gets it: the type, its name, and the base ID as shown */
struct mobitex_rx_frame {
	uint8_t type;
	const char *name;
	char base_id[MOBITEX_RX_BASE_ID_BYTES];
};

typedef void mobitex_frame_handler(mobitex_t *mobitex, const struct mobitex_rx_frame *frame);

/* Show a frame other than an MRM, with its link control MAN: on the uplink (base mode) the
 * sender's own MAN, on the downlink (mobile mode) the addressee. */
static void mobitex_rx_show(const mobitex_t *mobitex, const struct mobitex_rx_frame *frame)
{
	mobitex_msg_receive(CHAN, frame->base_id, frame->type, mobitex->link_control.man,
			    !mobitex_is_mobile_mode(mobitex), "");
}

/* A complete, good MRM: delivered unless it repeats the last one from that mobile, and in base
 * mode acknowledged to the mobile's own MAN with the MRM's sequence number, also when it repeats. */
static void mobitex_rx_mrm_complete(mobitex_t *mobitex)
{
	const mobitex_link_control_t *lc = &mobitex->link_control;

	if (link_rx_seq_new(mobitex, lc->man, lc->seq_num, mobitex->rx_stream, mobitex->rx_stream_len))
		mobitex_rx_process_mrm(mobitex);
	else
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MRM from MAN=%06X seq=%d again: ACKed again, not delivered twice.\n",
			  lc->man, lc->seq_num);
	if (mobitex_is_base_tx(mobitex))
		link_ack(mobitex, lc->man, lc->seq_num);
}

/* MRM. One with bad blocks is not acknowledged: an ACK would make the mobile drop a message the
 * base does not have. A base holds it and asks for the bad blocks again (REB). */
static void mobitex_rx_mrm(mobitex_t *mobitex, const struct mobitex_rx_frame *frame __attribute__((unused)))
{
	const mobitex_link_control_t *lc = &mobitex->link_control;

	if (!mobitex_is_mobile_mode(mobitex))
		link_rx_mrm(mobitex, lc->man, !mobitex->rx_bad_blocks);
	if (!mobitex->rx_bad_blocks) {
		mobitex_rx_mrm_complete(mobitex);
		return;
	}
	LOGP_CHAN(DDSP, LOGL_NOTICE, "MRM from MAN=%06X seq=%d: bad blocks 0x%08X, held for repair.\n", lc->man,
		  lc->seq_num, mobitex->rx_bad_blocks);
	if (mobitex_is_base_tx(mobitex))
		link_rx_mrm_bad(mobitex, lc->man, lc->seq_num, lc->block_length, lc->bytes_last,
				(const int (*)[MOBITEX_BLOCK_BYTES])mobitex->rx_data_blocks, mobitex->rx_bad_blocks);
}

/* RES: the blocks of a held MRM that a REB asked for. When the link layer has repaired the MRM
 * with them, it is taken as a complete MRM. */
static void mobitex_rx_res(mobitex_t *mobitex, const struct mobitex_rx_frame *frame __attribute__((unused)))
{
	static int merged[MOBITEX_MAX_BLOCKS][MOBITEX_BLOCK_BYTES];
	mobitex_link_control_t *lc = &mobitex->link_control;
	uint8_t seq;
	int blocks, bytes_last;

	if (!mobitex_is_base_tx(mobitex))
		return;
	link_rx_mrm(mobitex, lc->man, 0);
	if (!link_rx_res(mobitex, lc->man, lc->block_length,
			 (const int (*)[MOBITEX_BLOCK_BYTES])mobitex->rx_data_blocks, mobitex->rx_bad_blocks, &seq,
			 &blocks, &bytes_last, merged))
		return;
	memcpy(mobitex->rx_data_blocks, merged, sizeof(merged));
	mobitex->rx_block_number = blocks;
	lc->frame_id = MOBITEX_FT_MRM;
	lc->seq_num = seq;
	lc->block_length = (uint8_t)blocks;
	lc->bytes_last = (uint8_t)bytes_last;
	mobitex_rx_build_stream(mobitex);
	mobitex_rx_mrm_complete(mobitex);
}

/* SVP: a sweep */
static void mobitex_rx_svp(mobitex_t *mobitex, const struct mobitex_rx_frame *frame __attribute__((unused)))
{
	mobitex_rx_process_svp(mobitex);
}

/* ABD, ABL: an access request. A base grants the uplink to one mobile at a time, with an ATD to
 * an ABD and an ATL to an ABL. */
static void mobitex_rx_access_request(mobitex_t *mobitex, const struct mobitex_rx_frame *frame)
{
	uint32_t man = mobitex->link_control.man;
	uint8_t blocks = mobitex->rx_stream[MOBITEX_ABD_BLOCKS];

	LOGP_CHAN(DDSP, LOGL_INFO, "Access request %s (0x%02X): from MAN=%06X, %d blocks requested, attempt %d\n",
		  frame->name, frame->type, man, blocks, mobitex->rx_stream[MOBITEX_ABD_ATTEMPT]);
	mobitex_rx_show(mobitex, frame);
	if (mobitex_is_base_tx(mobitex))
		link_rx_access_request(mobitex, man, blocks,
				       frame->type == MOBITEX_FT_ABD ? MOBITEX_FT_ATD : MOBITEX_FT_ATL);
}

/* FRI, TST, AKT, and the voice frames NAT and BBT: shown only */
static void mobitex_rx_other(mobitex_t *mobitex, const struct mobitex_rx_frame *frame)
{
	LOGP_CHAN(DDSP, LOGL_INFO, "Frame type %s (0x%02X): MAN=%06X\n", frame->name, frame->type,
		  mobitex->link_control.man);
	mobitex_rx_show(mobitex, frame);
}

/* ACK, NACK, REB: a mobile's answer to one of the base's MRMs, with the sequence number of that
 * MRM; a REB also has the bad-block bitmap. */
static void mobitex_rx_answer(mobitex_t *mobitex, const struct mobitex_rx_frame *frame)
{
	if (mobitex_is_base_tx(mobitex))
		link_rx_answer(mobitex, frame->type, mobitex->link_control.man, mobitex->link_control.seq_num,
			       osmo_load32be(mobitex->rx_stream + MOBITEX_REB_BITMAP));
	mobitex_rx_other(mobitex, frame);
}

/* An access grant in mobile mode: the first queued message is sent. */
static void mobitex_rx_access_grant(mobitex_t *mobitex)
{
	mobitex_msg_t *msg = mobitex->msg_list;

	mobitex->tx_access_retries = 0;
	mobitex->tx_access_backoff = 0.0;
	if (!msg) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Access grant received but no pending message.\n");
		return;
	}
	LOGP_CHAN(DDSP, LOGL_INFO, "Access granted, transmitting queued message (DestMAN=%06X).\n", msg->dest_man);
	mobitex_tx_frame(mobitex, msg);
	mobitex->msg_list = msg->next;
	free(msg);
}

/* ATD, ATL: an access grant */
static void mobitex_rx_grant(mobitex_t *mobitex, const struct mobitex_rx_frame *frame)
{
	LOGP_CHAN(DDSP, LOGL_INFO, "Access grant %s (0x%02X): MAN=%06X\n", frame->name, frame->type,
		  mobitex->link_control.man);
	mobitex_rx_show(mobitex, frame);
	if (mobitex_is_mobile_mode(mobitex))
		mobitex_rx_access_grant(mobitex);
}

/* ABT, ATT, BKT: voice and line connections, whose layouts and procedure no source gives; shown,
 * never answered. This base announces MAX_SPEECH 0. */
static void mobitex_rx_voice(mobitex_t *mobitex, const struct mobitex_rx_frame *frame)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "Frame type %s (0x%02X): MAN=%06X: voice / line connection, not supported, "
		  "not answered.\n", frame->name, frame->type, mobitex->link_control.man);
	mobitex_rx_show(mobitex, frame);
}

/* The uplink and downlink channel a channel change order names, the one from the other with the
 * duplex spacing; both left as they are when its flags name neither */
static void mobitex_bkd_channels(const uint8_t *block, uint16_t flags, int *up, int *down)
{
	if (flags & MOBITEX_BKD_FLAG_UPLINK) {
		*up = osmo_load16be(block + MOBITEX_BKD_UPLINK);
		*down = *up + MOBITEX_DUPLEX_CHANNELS;
	} else if (flags & MOBITEX_BKD_FLAG_DOWNLINK) {
		*down = osmo_load16be(block + MOBITEX_BKD_DOWNLINK);
		*up = *down - MOBITEX_DUPLEX_CHANNELS;
	}
}

/* The channel pair of a channel change order (layout in mobitex.h), shown with the frequencies in
 * the band of --fbi, which no frame carries. The base does not change its channel. */
static void mobitex_rx_channel_order(const mobitex_t *mobitex)
{
	const uint8_t *block = mobitex->rx_stream;
	uint16_t flags = osmo_load16be(block + MOBITEX_BKD_FLAGS);
	int up = -1, down = -1, fbi = mobitex->tx_fbi;

	mobitex_bkd_channels(block, flags, &up, &down);
	if (down < 0) {
		LOGP_CHAN(DDSP, LOGL_INFO, "Channel change order: flags 0x%04X name no channel.\n", flags);
		return;
	}
	LOGP_CHAN(DDSP, LOGL_INFO, "Channel change order: uplink ch %d (%.4f MHz), downlink ch %d (%.4f MHz), "
		  "for %d x 100 ticks (flags 0x%04X, FBI %d)\n", up, mobitex_fbi_to_freq(fbi, up), down,
		  mobitex_fbi_to_freq(fbi, down), block[MOBITEX_BKD_DURATION], flags, fbi);
}

/* BKD: a channel change order */
static void mobitex_rx_channel_change(mobitex_t *mobitex, const struct mobitex_rx_frame *frame)
{
	LOGP_CHAN(DDSP, LOGL_INFO, "Channel change %s (0x%02X): MAN=%06X\n", frame->name, frame->type,
		  mobitex->link_control.man);
	mobitex_rx_show(mobitex, frame);
	mobitex_rx_channel_order(mobitex);
}

/* An FRI: the parameters of its free cycle into mobitex->sweep, and shown. PRIO and REVISION INFO
 * are shown, not kept. */
static void mobitex_rx_fri(mobitex_t *mobitex, const struct mobitex_rx_frame *frame)
{
	char text[MOBITEX_RX_TEXT_BYTES];
	const uint8_t *block = mobitex->rx_stream;
	mobitex_sweep_t *sweep = &mobitex->sweep;

	sweep->rand_slots = block[MOBITEX_FRI_RAND_SLOTS];
	sweep->free_slots = block[MOBITEX_FRI_FREE_SLOTS];
	sweep->max_access = block[MOBITEX_FRI_MAX_ACCESS];
	sweep->slot_length = block[MOBITEX_FRI_SLOT_LENGTH];
	sweep->max_speech = block[MOBITEX_FRI_MAX_SPEECH];
	sweep->timeout = block[MOBITEX_FRI_TIMEOUT];
	snprintf(text, sizeof(text), "RandSlots=%d FreeSlots=%d MaxAccess=%d SlotLen=%d MaxSpeech=%d Timeout=%d "
		 "Prio=%d RevisionInfo=%d", sweep->rand_slots, sweep->free_slots, sweep->max_access, sweep->slot_length,
		 sweep->max_speech, sweep->timeout, block[MOBITEX_FRI_PRIO], block[MOBITEX_FRI_REVISION_INFO]);
	LOGP_CHAN(DDSP, LOGL_INFO, "FRI: %s\n", text);
	mobitex_msg_receive(CHAN, frame->base_id, frame->type, mobitex->link_control.man,
			    !mobitex_is_mobile_mode(mobitex), text);
}

/* A frame of a type this base does not know */
static void mobitex_rx_unknown(mobitex_t *mobitex, const struct mobitex_rx_frame *frame)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "Unknown frame type 0x%02X\n", frame->type);
}

/* The frame types: the name, and the handler of a received frame */
static const struct mobitex_frametype_info {
	const char *name;
	mobitex_frame_handler *rx;
} mobitex_frametypes[] = {
	[0] = { "Unknown", mobitex_rx_unknown },
	[MOBITEX_FT_MRM] = { "MRM", mobitex_rx_mrm },
	[MOBITEX_FT_ACK] = { "ACK", mobitex_rx_answer },
	[MOBITEX_FT_NACK] = { "NACK", mobitex_rx_answer },
	[MOBITEX_FT_REB] = { "REB", mobitex_rx_answer },
	[MOBITEX_FT_RES] = { "RES", mobitex_rx_res },
	[MOBITEX_FT_ABD] = { "ABD", mobitex_rx_access_request },
	[MOBITEX_FT_ABT] = { "ABT", mobitex_rx_voice },
	[MOBITEX_FT_ABL] = { "ABL", mobitex_rx_access_request },
	[MOBITEX_FT_ATD] = { "ATD", mobitex_rx_grant },
	[MOBITEX_FT_ATT] = { "ATT", mobitex_rx_voice },
	[MOBITEX_FT_ATL] = { "ATL", mobitex_rx_grant },
	[MOBITEX_FT_BKD] = { "BKD", mobitex_rx_channel_change },
	[MOBITEX_FT_BKT] = { "BKT", mobitex_rx_voice },
	[MOBITEX_FT_FRI] = { "FRI", mobitex_rx_fri },
	[MOBITEX_FT_SVP] = { "SVP", mobitex_rx_svp },
	[MOBITEX_FT_TST] = { "TST", mobitex_rx_other },
	[MOBITEX_FT_AKT] = { "AKT", mobitex_rx_other },
	[MOBITEX_FT_NAT] = { "NAT", mobitex_rx_other },
	[MOBITEX_FT_BBT] = { "BBT", mobitex_rx_other },
};

static const char *mobitex_frametype_name(uint8_t frame_type)
{
	if (frame_type < ARRAY_SIZE(mobitex_frametypes) && mobitex_frametypes[frame_type].name)
		return mobitex_frametypes[frame_type].name;
	return "Unknown";
}

/* Is the short block an SBF_ACK, and not the second copy of the last one? A block that is not is
 * logged. */
static int mobitex_sbf_ack_new(const mobitex_t *mobitex, uint32_t man, uint8_t tag_seq)
{
	uint8_t seq = tag_seq & MOBITEX_LC_NIBBLE_MASK;

	if ((tag_seq & MOBITEX_SBF_ACK_TAG_MASK) != MOBITEX_SBF_ACK_TAG) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Short uplink block from MAN=%06X, byte 3 0x%02X: not an SBF_ACK, "
			  "dropped.\n", man, tag_seq);
		return 0;
	}
	if (man == mobitex->sbf_man && seq == mobitex->sbf_seq
	 && mobitex->link_now - mobitex->sbf_time < MOBITEX_SBF_ACK_COPY_S) {
		LOGP_CHAN(DDSP, LOGL_INFO, "SBF_ACK(seq=%d) from MAN=%06X again (second copy).\n", seq, man);
		return 0;
	}
	return 1;
}

/* A short ACK (SBF_ACK) of the extended battery saving protocol (layout in mobitex.h). A mobile
 * sends it only while the base sends a REVISION INFO other than 0; it is taken from a mobile that
 * sends one anyway. A mobile may send it twice; the second copy is dropped (MASC 7.2.6). */
void mobitex_rx_sbf_ack(mobitex_t *mobitex, const uint8_t data[MOBITEX_SHORT_DATA_BYTES])
{
	uint32_t man = osmo_load32be_ext_2(data + MOBITEX_SBF_ACK_MAN, MOBITEX_MAN_BYTES);
	uint8_t tag_seq = data[MOBITEX_SBF_ACK_SEQ], seq = tag_seq & MOBITEX_LC_NIBBLE_MASK;

	if (!mobitex_sbf_ack_new(mobitex, man, tag_seq))
		return;
	mobitex->sbf_man = man;
	mobitex->sbf_seq = seq;
	mobitex->sbf_time = mobitex->link_now;
	LOGP_CHAN(DDSP, LOGL_NOTICE, "SBF_ACK(seq=%d) from MAN=%06X (short ACK, extended battery saving).\n", seq,
		  man);
	if (!man)
		return;
	link_heard(mobitex, man);
	if (mobitex->tx)
		link_rx_answer(mobitex, MOBITEX_FT_ACK, man, seq, 0);
}

/* A transmitting base, at the first block of a frame: whether it is an MRM longer than the access request of
 * its mobile asked for. Such a frame is logged and not received further, so it is neither acknowledged nor
 * delivered; the grant runs on as for an MRM that did not come. */
int mobitex_rx_first_block_refused(mobitex_t *mobitex)
{
	const mobitex_link_control_t *lc = &mobitex->link_control;
	int requested;

	if (!mobitex_is_base_tx(mobitex) || lc->frame_id != MOBITEX_FT_MRM)
		return 0;
	requested = link_mrm_too_long(mobitex, lc->man, lc->block_length);
	if (!requested)
		return 0;
	LOGP_CHAN(DDSP, LOGL_NOTICE, "MRM from MAN=%06X seq=%d: %d blocks, its access request asked for %d, dropped, "
		  "not acknowledged.\n", lc->man, lc->seq_num, lc->block_length, requested);
	return 1;
}

/* A received frame, all its blocks in; the receiver (dsp.c) passes on only frames whose first
 * block is good. In base mode, the mobile that sent it has been heard. */
void mobitex_rx_frame_complete(mobitex_t *mobitex)
{
	const mobitex_link_control_t *lc = &mobitex->link_control;
	mobitex_frame_handler *handler = mobitex_rx_unknown;
	struct mobitex_rx_frame frame;

	frame.type = lc->frame_id;
	frame.name = mobitex_frametype_name(frame.type);
	mobitex_rx_build_stream(mobitex);
	mobitex_rx_base_id(mobitex, frame.base_id);
	LOGP_CHAN(DDSP, LOGL_INFO, "RX Frame: %s (0x%02X) BaseID=%s NetID=%d CFlags=%d BlkLen=%d BytesLast=%d FEC=%d\n",
		  frame.name, frame.type, frame.base_id, mobitex->rx_frsync_index, mobitex->frame_header.cflags,
		  lc->block_length, lc->bytes_last, mobitex->rx_fec_errors_total);
	mobitex_explain_frame(mobitex, frame.name);
	if (!mobitex_is_mobile_mode(mobitex) && lc->man)
		link_heard(mobitex, lc->man);
	if (frame.type < ARRAY_SIZE(mobitex_frametypes) && mobitex_frametypes[frame.type].rx)
		handler = mobitex_frametypes[frame.type].rx;
	handler(mobitex, &frame);
}

/* ---- Transmitter: frames ---- */

/* Write a value into the bit buffer, one bit per byte, most significant bit first.
 * Returns the number of bits written. */
static int mobitex_put_bits(uint8_t *bits, uint32_t value, int count)
{
	int i;

	for (i = 0; i < count; i++)
		bits[i] = (value >> (count - 1 - i)) & 1;
	return count;
}

/* The frame sync word to send: the configured network's. When the receiver takes any word
 * (index -1), the default network's word is sent. */
static uint16_t mobitex_tx_frsync(const mobitex_t *mobitex)
{
	int index = mobitex->frsync_index;

	if (index < 0 || index >= MOBITEX_FRSYNC_COUNT)
		index = MOBITEX_FRSYNC_DEFAULT;
	return mobitex_frsyncs[index];
}

/* Write the head of a frame: bit sync, frame sync and the frame header with these control flags.
 * Returns the number of bits written. */
static int mobitex_tx_head(const mobitex_t *mobitex, uint8_t *bits, uint8_t cflags)
{
	mobitex_frame_header_t hdr;
	int pos = 0, rep;

	for (rep = 0; rep < MOBITEX_TX_PREAMBLE_REPS; rep++)
		pos += mobitex_put_bits(bits + pos, mobitex->bitsync, MOBITEX_BITSYNC_BITS);
	pos += mobitex_put_bits(bits + pos, mobitex_tx_frsync(mobitex), MOBITEX_FRSYNC_BITS);
	memset(&hdr, 0, sizeof(hdr));
	hdr.base_id = mobitex->tx_base_id;
	hdr.area_id = mobitex->tx_area_id;
	hdr.cflags = cflags;
	mobitex_encode_header(&hdr, bits + pos);
	return pos + MOBITEX_HEADER_BITS;
}

/* Send a frame into the empty TX buffer: the head with these control flags, then the blocks of
 * the stream, 18 data bytes each, the scrambler running on through all blocks of the frame.
 * Returns the number of bits sent. */
static int mobitex_tx_send(mobitex_t *mobitex, uint8_t cflags, const uint8_t *stream, int blocks)
{
	static uint8_t bits[MOBITEX_TX_HEAD_BITS + MOBITEX_MAX_BLOCKS * MOBITEX_BLOCK_BITS];
	int pos, block;

	pos = mobitex_tx_head(mobitex, bits, cflags);
	mobitex_scrambler_reset(&mobitex->scrambler_tx_sr);
	for (block = 0; block < blocks; block++) {
		mobitex_encode_block(mobitex, stream + (size_t)block * MOBITEX_DATA_BYTES, bits + pos);
		pos += MOBITEX_BLOCK_BITS;
	}
	mobitex->fsk_tx_buffer_length = fsk_encode_bits(mobitex, bits, pos);
	mobitex->fsk_tx_buffer_pos = 0;
	return pos;
}

/* Send the roam signal, a frame of the header only (control flag bit 1), when it is due. The
 * network sends it at least twice per second (MIS 1551-CNH160 014, Typical Network Parameter
 * Values). A terminal scanning for a channel may want two of them within its scan time (SCAN_TIME
 * of the SVP1) less 100 ms before it takes the channel, so they also come at least three times
 * within that time. Bit 0 stays clear: on the downlink it withdraws the free cycle. It is sent the
 * length of a header-only frame early: the next chance to send it comes that much later. */
void mobitex_tx_roam_signal(mobitex_t *mobitex)
{
	double interval = MOBITEX_ROAM_INTERVAL_S;
	double dwell = (double)mobitex->tx_scan_time * MOBITEX_SCAN_TIME_UNIT_S - MOBITEX_SCAN_DWELL_LESS_S;

	if (dwell > 0.0 && dwell / MOBITEX_SCAN_ROAM_PERIODS < interval)
		interval = dwell / MOBITEX_SCAN_ROAM_PERIODS;
	interval -= mobitex_frame_seconds(mobitex, 0);
	if ((double)(mobitex->tx_clock - mobitex->tx_roam_clock) < interval * (double)mobitex->samplerate
	 || !link_fits(mobitex, mobitex_frame_seconds(mobitex, 0)))
		return;
	mobitex->tx_roam_clock = mobitex->tx_clock;
	mobitex_tx_send(mobitex, MOBITEX_CFLAGS_HEADER_ONLY, NULL, 0);
}

/* Write the link control of a frame for every mobile: MAN 000000, the frame type, priority 0 with
 * the mask length that addresses every mobile, and the number of blocks. */
static void mobitex_tx_broadcast_lc(uint8_t *block, uint8_t frame_type, int blocks)
{
	osmo_store32be_ext(0, block + MOBITEX_LC_MAN, MOBITEX_MAN_BYTES);
	block[MOBITEX_LC_TYPE] = frame_type;
	block[MOBITEX_LC_SEQ] = MOBITEX_LC_MASK_ALL;
	block[MOBITEX_LC_BLOCKS] = (uint8_t)blocks;
}

/* ---- Transmitter: sweeps and FRI ---- */

/* SVP1 and SVP3: the link and roaming parameters. */
static void mobitex_svp_link_params(const mobitex_t *mobitex, uint8_t *block)
{
	block[MOBITEX_SVP_TXPOW] = mobitex->tx_txpow;
	block[MOBITEX_SVP_RSSI_PROC] = mobitex->tx_rssi_proc ? 1 : 0;
	block[MOBITEX_SVP_RSSI_PERIOD] = mobitex->tx_rssi_period;
	block[MOBITEX_SVP_TIME_TO_NEXT] = MOBITEX_SVP1_TIME_TO_NEXT;
	block[MOBITEX_SVP_MAX_REP] = mobitex->tx_max_rep;
	block[MOBITEX_SVP_BASEST] = 0;
	block[MOBITEX_SVP_SCAN_TIME] = mobitex->tx_scan_time;
	block[MOBITEX_SVP_BAD_BASE] = mobitex->tx_bad_base;
	block[MOBITEX_SVP_GOOD_BASE] = mobitex->tx_good_base;
	block[MOBITEX_SVP_BETTER_BASE] = mobitex->tx_better_base;
	block[MOBITEX_SVP_REVISION_INFO] = mobitex->tx_revision_info;
}

/* SVP2 and SVP4: the order to go to the channel pair --upfreq, --dofreq. */
static void mobitex_svp_channel_order(const mobitex_t *mobitex, uint8_t *block)
{
	block[MOBITEX_SVP_ORDER] = MOBITEX_SVP_ORDER_GO;
	osmo_store16be(mobitex->tx_upfreq, block + MOBITEX_SVP_UPFREQ);
	osmo_store16be(mobitex->tx_dofreq, block + MOBITEX_SVP_DOFREQ);
}

/* The blocks an SVP3 channel list of this many entries takes */
static int mobitex_svp3_list_blocks(int entries)
{
	return (MOBITEX_SVP3_LIST_ENTRIES + entries * MOBITEX_SVP3_ENTRY_BYTES + MOBITEX_DATA_BYTES - 1)
	       / MOBITEX_DATA_BYTES;
}

/* SVP3: the channel list in the blocks after the first, this base's channel pair first, then the
 * neighbours of --svp3-channel. Returns the number of blocks, 0 when this base has no channel
 * numbers set. */
static int mobitex_svp3_channel_list(const mobitex_t *mobitex, uint8_t *list)
{
	int entries = 1 + mobitex_svp3_list_n, i;
	uint8_t *entry = list + MOBITEX_SVP3_LIST_ENTRIES;

	if (!mobitex->tx_dofreq && !mobitex->tx_upfreq)
		return 0;
	list[MOBITEX_SVP3_LIST_COUNT] = (uint8_t)entries;
	osmo_store16be(mobitex->tx_upfreq, entry);
	osmo_store16be(mobitex->tx_dofreq, entry + sizeof(uint16_t));
	for (i = 0; i < mobitex_svp3_list_n; i++) {
		entry += MOBITEX_SVP3_ENTRY_BYTES;
		osmo_store16be(mobitex_svp3_list[i].up, entry);
		osmo_store16be(mobitex_svp3_list[i].down, entry + sizeof(uint16_t));
	}
	return mobitex_svp3_list_blocks(entries);
}

/* SVP5: the poll of one MAN, tx_svp5_man, which is in the block after the first. Returns the
 * number of blocks after the first. */
static int mobitex_svp5_poll(const mobitex_t *mobitex, uint8_t *block, uint8_t *list)
{
	block[MOBITEX_SVP5_LIST] = 1;
	osmo_store32be(1U << (mobitex->tx_svp5_man % MOBITEX_SVP_ADDRESSED_MOD), block + MOBITEX_SVP_ADDRESSED);
	osmo_store32be_ext(mobitex->tx_svp5_man, list, MOBITEX_MAN_BYTES);
	LOGP_CHAN(DDSP, LOGL_INFO, "SVP5: polling MAN=%06X for ACTIVE.\n", mobitex->tx_svp5_man);
	return 1;
}

/* SVP6: the battery saving parameters, and the SVP6 counter SVP6NUM. */
static void mobitex_svp6_params(const mobitex_t *mobitex, uint8_t *block)
{
	block[MOBITEX_SVP6_CYCLE_TIME] = mobitex->tx_cycle_time;
	block[MOBITEX_SVP6_TIME_TO_NEXT] = mobitex->tx_time_to_next;
	block[MOBITEX_SVP6_TRANSACTION_TIME] = mobitex->tx_transaction_time;
	block[MOBITEX_SVP6_EVAL_CURRENT] = mobitex->tx_eval_current;
	block[MOBITEX_SVP6_EVAL_OTHERS] = mobitex->tx_eval_others;
	block[MOBITEX_SVP6_LIST_LENGTH] = 0;
	block[MOBITEX_SVP6_NUM] = (uint8_t)((mobitex->tx_deep_sleep_inhibit & MOBITEX_SVP6_NUM_MASK)
					    << MOBITEX_SVP6_INHIBIT_SHIFT
					    | (mobitex->tx_svp6_num & MOBITEX_SVP6_NUM_MASK));
}

/* SVP6: the traffic list in the blocks after the first, 6 MANs a block in descending order; the
 * rest of the list blocks is filled with the last MAN, because an empty entry 000000 would match
 * a group. With --svp6-count both there are as many list blocks as MANs, so that a terminal
 * reading the length in blocks and one reading it in MANs both read every listed MAN. Sets the
 * list length and the ADDRESSED bits in the first block. Returns the number of list blocks. */
static int mobitex_svp6_traffic_list(const mobitex_t *mobitex, uint8_t *block, uint8_t *list)
{
	int count = mobitex->tx_svp6_n, blocks, i;
	uint32_t addressed = 0;

	if (!count)
		return 0;
	blocks = (count + MOBITEX_SVP_LIST_MANS - 1) / MOBITEX_SVP_LIST_MANS;
	if (mobitex_svp6_count == MOBITEX_SVP6_COUNT_BOTH)
		blocks = count;
	for (i = 0; i < blocks * MOBITEX_SVP_LIST_MANS; i++) {
		uint32_t man = mobitex->tx_svp6_list[i < count ? i : count - 1];

		osmo_store32be_ext(man, list + (size_t)i * MOBITEX_MAN_BYTES, MOBITEX_MAN_BYTES);
		addressed |= 1U << (man % MOBITEX_SVP_ADDRESSED_MOD);
	}
	if (mobitex->tx_svp6_g7)
		addressed |= MOBITEX_SVP6_G7;
	/* some terminals read the length in blocks, others in MANs (--svp6-count) */
	block[MOBITEX_SVP6_LIST_LENGTH] = (uint8_t)(mobitex_svp6_count == MOBITEX_SVP6_COUNT_BLOCKS ? blocks : count);
	osmo_store32be(addressed, block + MOBITEX_SVP_ADDRESSED);
	return blocks;
}

/* Send a sweep of this type. */
static void mobitex_tx_svp(mobitex_t *mobitex, enum mobitex_sweep_type type)
{
	uint8_t stream[MOBITEX_SVP_MAX_BLOCKS * MOBITEX_DATA_BYTES] = { 0 };
	uint8_t *list = stream + MOBITEX_DATA_BYTES;
	int list_blocks = 0, bits;

	stream[MOBITEX_SVP_TYPE] = (uint8_t)type;
	switch (type) {
	case MOBITEX_SVP1:
		mobitex_svp_link_params(mobitex, stream);
		break;
	case MOBITEX_SVP3:
		mobitex_svp_link_params(mobitex, stream);
		list_blocks = mobitex_svp3_channel_list(mobitex, list);
		break;
	case MOBITEX_SVP2:
	case MOBITEX_SVP4:
		mobitex_svp_channel_order(mobitex, stream);
		break;
	case MOBITEX_SVP5:
		list_blocks = mobitex_svp5_poll(mobitex, stream, list);
		break;
	case MOBITEX_SVP6:
		mobitex_svp6_params(mobitex, stream);
		list_blocks = mobitex_svp6_traffic_list(mobitex, stream, list);
		break;
	}
	mobitex_tx_broadcast_lc(stream, MOBITEX_FT_SVP, 1 + list_blocks);
	bits = mobitex_tx_send(mobitex, 0, stream, 1 + list_blocks);
	LOGP_CHAN(DDSP, LOGL_INFO, "TX SVP: type=%d, %d bits, %d samples.\n", type, bits,
		  mobitex->fsk_tx_buffer_length);
}

/* Send an FRI, which opens the free cycle (control flag bit 2). The access timeout is sent as 0,
 * as on air. */
static void mobitex_tx_fri(mobitex_t *mobitex)
{
	uint8_t block[MOBITEX_BLOCK_BYTES] = { 0 };
	int bits;

	mobitex_tx_broadcast_lc(block, MOBITEX_FT_FRI, 1);
	block[MOBITEX_LC_TYPE] |= MOBITEX_LC_BYTES_LAST_HIGH | MOBITEX_LC_FRI_FLAG;
	block[MOBITEX_FRI_RAND_SLOTS] = mobitex->tx_rand_slots;
	block[MOBITEX_FRI_FREE_SLOTS] = mobitex->tx_free_slots;
	block[MOBITEX_FRI_MAX_ACCESS] = mobitex->tx_max_access;
	block[MOBITEX_FRI_SLOT_LENGTH] = mobitex->tx_slot_length;
	block[MOBITEX_FRI_MAX_SPEECH] = mobitex->tx_max_speech;
	block[MOBITEX_FRI_TIMEOUT] = 0;
	block[MOBITEX_FRI_PRIO] = mobitex->tx_fri_prio;
	block[MOBITEX_FRI_REVISION_INFO] = mobitex->tx_revision_info;
	bits = mobitex_tx_send(mobitex, MOBITEX_CFLAGS_FREE_CYCLE, block, 1);
	LOGP_CHAN(DDSP, LOGL_INFO, "TX FRI: SlotLen=%d FreeSlots=%d RandSlots=%d MaxAccess=%d, %d bits.\n",
		  mobitex->tx_slot_length, mobitex->tx_free_slots,
		  mobitex->tx_rand_slots, mobitex->tx_max_access, bits);
}

/* ---- Transmitter: answers and MPAKs ---- */

/* Send a frame of one block, an answer to a mobile (ACK, ATD, AKT), into the empty TX buffer. */
void mobitex_tx_response_now(mobitex_t *mobitex, uint8_t frame_type,
			     uint32_t dest_man, uint8_t seq_num)
{
	uint8_t block[MOBITEX_BLOCK_BYTES] = { 0 };
	mobitex_link_control_t lc;

	memset(&lc, 0, sizeof(lc));
	lc.man = dest_man;
	lc.frame_id = frame_type;
	lc.seq_num = seq_num & MOBITEX_LC_NIBBLE_MASK;
	lc.block_length = 1;
	lc.bytes_last = 1;
	mobitex_build_link_control(&lc, block);
	mobitex_tx_blocks(mobitex, block, 1);

	LOGP_CHAN(DDSP, LOGL_INFO, "TX %s(seq=%d): DestMAN=%06X.\n",
		  mobitex_frametype_name(frame_type), seq_num, dest_man);
}

/* The class and type byte of an MPAK header. */
static uint8_t mpak_class_type(int mpak_class, int mpak_type)
{
	return (uint8_t)((mpak_class & MPAK_CLASS_MASK) << MPAK_CLASS_SHIFT | (mpak_type & MPAK_TYPE_MASK));
}

/* Write an MPAK, header and payload, into out (out_size bytes). Returns its length. */
static int mobitex_mpak_build(uint8_t *out, int out_size, uint32_t sender, uint32_t addressee,
			      uint8_t flags, uint8_t class_type, const uint8_t *payload, int payload_len)
{
	if (payload_len < 0)
		payload_len = 0;
	if (MPAK_HEADER_BYTES + payload_len > out_size) {
		LOGP(DDSP, LOGL_NOTICE, "MPAK from MAN=%06X to MAN=%06X: %d payload bytes cut to %d.\n",
		     sender, addressee, payload_len, out_size - MPAK_HEADER_BYTES);
		payload_len = out_size - MPAK_HEADER_BYTES;
	}
	osmo_store32be_ext(sender, out + MPAK_SENDER, MOBITEX_MAN_BYTES);
	osmo_store32be_ext(addressee, out + MPAK_ADDRESSEE, MOBITEX_MAN_BYTES);
	out[MPAK_FLAGS] = flags;
	out[MPAK_CLASS_TYPE] = class_type;
	if (payload_len)
		memcpy(out + MPAK_HEADER_BYTES, payload, payload_len);
	return MPAK_HEADER_BYTES + payload_len;
}

/* The flags the network raises on a DTESERV MPAK it sends: MAILBOX_F on LIVE, GROUPLIST and AREALIST
 * (their "Raised flags", MIS L16209-16282, L16426-16528, L17003-17141), none on the others */
static uint8_t mobitex_dteserv_flags(uint8_t mpak_type)
{
	switch (mpak_type) {
	case MPAK_DTE_LIVE:
	case MPAK_DTE_GROUPLIST:
	case MPAK_DTE_AREALIST:
		return MPAK_FLAG_MAILBOX;
	default:
		return 0;
	}
}

/* Queue a DTESERV MPAK from the network's MAN to a mobile; it is sent as a downlink MRM and
 * repeated until the mobile acknowledges it. The payload is the type's own data, which follows
 * the header; NULL and 0 for none. */
static void mobitex_tx_dteserv_mpak(mobitex_t *mobitex, uint32_t mobile_man,
				    uint8_t mpak_type,
				    const uint8_t *payload, int payload_len)
{
	uint8_t mpak[MOBITEX_MPAK_MAX_BYTES];
	int len;

	len = mobitex_mpak_build(mpak, sizeof(mpak), mobitex->tx_base_man, mobile_man,
				 mobitex_dteserv_flags(mpak_type), mpak_class_type(MPAK_CLASS_DTESERV, mpak_type),
				 payload, payload_len);
	link_mpak_queue(mobitex, mobile_man, mpak, len);
	LOGP_CHAN(DDSP, LOGL_INFO, "DTESERV %s(type=%d) to MAN=%06X queued, %d payload bytes.\n",
		  mobitex_dteserv_name(mpak_type), mpak_type, mobile_man, payload_len);
}

/* Queue a LOGINGRA, LOGINREF or LOGOUTORD (MIS 8:34-8:41) to a mobile: its payload is the subscription MAN. */
static void mobitex_tx_sub_man(mobitex_t *mobitex, uint32_t mobile_man, uint8_t mpak_type, uint32_t sub_man)
{
	uint8_t payload[MOBITEX_MAN_BYTES];

	osmo_store32be_ext(sub_man, payload, MOBITEX_MAN_BYTES);
	mobitex_tx_dteserv_mpak(mobitex, mobile_man, mpak_type, payload, sizeof(payload));
}

/* Queue a FLEXLIST (MIS 8:60) to a mobile: the number of subscriptions logged in at it, then their MANs; the unused
 * of the 7 MAN fields are 0. */
static void mobitex_tx_flexlist(mobitex_t *mobitex, uint32_t mobile_man)
{
	uint8_t payload[MPAK_DTE_AT_LIST_MANS + MPAK_FLEXLIST_SLOTS * MOBITEX_MAN_BYTES] = { 0 };
	uint8_t *slot = payload + MPAK_DTE_AT_LIST_MANS;
	uint32_t mans[MPAK_FLEXLIST_SLOTS];
	int count = psub_list(mobile_man, mans, MPAK_FLEXLIST_SLOTS), i;

	payload[MPAK_DTE_AT_LIST_COUNT] = (uint8_t)count;
	for (i = 0; i < count; i++, slot += MOBITEX_MAN_BYTES)
		osmo_store32be_ext(mans[i], slot, MOBITEX_MAN_BYTES);
	mobitex_tx_dteserv_mpak(mobitex, mobile_man, MPAK_DTE_FLEXLIST, payload, sizeof(payload));
}

/* Queue a LIVE (MIS dialogue 9.2) to a mobile: it may send user traffic again. */
static void mobitex_tx_live(mobitex_t *mobitex, uint32_t mobile_man)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "TX LIVE -> MAN=%06X\n", mobile_man);
	mobitex_tx_dteserv_mpak(mobitex, mobile_man, MPAK_DTE_LIVE, NULL, 0);
}

/* Queue a GROUPLIST (MIS dialogue 11.1) to a mobile: the group MANs it listens for, the number of
 * groups in the first byte, then the MANs, all MOBITEX_GROUPLIST_SLOTS of them, the unused ones 0.
 * The All Terminals group comes first, then the groups from --group the mobile is a member of. */
static void mobitex_tx_grouplist(mobitex_t *mobitex, uint32_t mobile_man)
{
	uint8_t payload[MPAK_DTE_AT_LIST_MANS + MOBITEX_GROUPLIST_SLOTS * MOBITEX_MAN_BYTES] = { 0 };
	uint32_t groups[MOBITEX_GROUPLIST_SLOTS];
	int n, i;

	groups[0] = MOBITEX_ALL_TERMINALS_GROUP;
	n = 1 + link_groups_of(mobile_man, groups + 1, MOBITEX_GROUPLIST_SLOTS - 1);
	payload[MPAK_DTE_AT_LIST_COUNT] = (uint8_t)n;
	for (i = 0; i < n; i++)
		osmo_store32be_ext(groups[i], payload + MPAK_DTE_AT_LIST_MANS + (size_t)i * MOBITEX_MAN_BYTES,
				   MOBITEX_MAN_BYTES);
	LOGP_CHAN(DDSP, LOGL_NOTICE, "TX GROUPLIST -> MAN=%06X (All-Terminals Group=7 and %d more)\n", mobile_man,
		  n - 1);
	mobitex_tx_dteserv_mpak(mobitex, mobile_man, MPAK_DTE_GROUPLIST,
				payload, sizeof(payload));
}

/* ---- Transmitter: scheduling ---- */

/* Whether the next sweep is a slot for polling the mobiles the network made inactive (every
 * --svp5-period-th) */
static int mobitex_svp5_slot(const mobitex_t *mobitex)
{
	return (mobitex->sweep_count + 1) % mobitex->link.svp5_period == 0;
}

/* Set the grid of the sweeps: they start at the multiples of CYCLE_TIME since the epoch, by the
 * PC's clock, and are numbered from there. After a restart they come at the same moments with the
 * same numbers, and a sleeping mobile wakes for them as before. */
static void mobitex_sweep_start(mobitex_t *mobitex, double now)
{
	double cycle = mobitex->tx_cycle_time * MOBITEX_SVP6_TIME_UNIT_S, utc, number;
	struct timeval tv;

	gettimeofday(&tv, NULL);
	utc = (double)tv.tv_sec + (double)tv.tv_usec / MOBITEX_US_PER_S;
	number = ceil((utc + MOBITEX_SWEEP_FIRST_S) / cycle);
	mobitex->sweep_next = now + number * cycle - utc;
	mobitex->sweep_count = (int)number - 1;
	mobitex->sweep_svp1_next = now;
}

/* Send the SVP6 with the battery saving mobiles that have traffic waiting, and set the start of
 * the next sweep. */
static void mobitex_tx_svp6(mobitex_t *mobitex, double now)
{
	double cycle = mobitex->tx_cycle_time * MOBITEX_SVP6_TIME_UNIT_S;

	mobitex->tx_svp6_n = link_svp6_list(mobitex, mobitex->tx_svp6_list,
					    mobitex_svp6_count == MOBITEX_SVP6_COUNT_BOTH ? MOBITEX_SVP6_LIST_BLOCKS
											  : MOBITEX_SVP6_LIST_MANS,
					    &mobitex->tx_svp6_g7);
	mobitex->tx_svp6_num = mobitex->sweep_count & MOBITEX_SVP6_NUM_MASK;
	mobitex_tx_svp(mobitex, MOBITEX_SVP6);
	if (mobitex->tx_svp6_n)
		LOGP_CHAN(DDSP, LOGL_INFO, "SVP6 lists %d mobile(s) with traffic waiting, first MAN=%06X%s.\n",
			  mobitex->tx_svp6_n, mobitex->tx_svp6_list[0], mobitex->tx_svp6_g7 ? " (G7)" : "");
	link_svp6_sent(mobitex, mobitex->tx_svp6_list, mobitex->tx_svp6_n);
	do {
		mobitex->sweep_count++;
		mobitex->sweep_next += cycle;
	} while (mobitex->sweep_next <= now);
}

/* The sweep: every CYCLE_TIME, on a fixed grid of the TX clock, a group of SVPs without other
 * frames between them: an SVP3 with the link parameters of the battery saving mobiles (every
 * --svp3-period-th sweep), an SVP5 polling a mobile the network has made inactive (every
 * --svp5-period-th), the SVP6, an SVP1 with the link parameters of the mobiles in normal mode and,
 * with channel orders on, an SVP2 (every MOBITEX_SVP2_EVERY-th). An FRI follows.
 *
 * A battery saving mobile may time its sleep by the first SVP it hears after 2 s without one, so
 * the group starts on the grid, never early, and no SVP is sent between two groups. Returns 1 if
 * it sent a frame. */
static int mobitex_tx_sweep(mobitex_t *mobitex)
{
	double now = mobitex->link_now;

	if (!mobitex->sweep_next)
		mobitex_sweep_start(mobitex, now);
	if (mobitex->sweep_state == MOBITEX_SWEEP_BETWEEN) {
		mobitex->link_tx_until = mobitex->sweep_next - MOBITEX_SWEEP_MARGIN_S;
		if (now < mobitex->sweep_next)
			return 0;
		if (now - mobitex->sweep_next > MOBITEX_SWEEP_LATE_S)
			LOGP_CHAN(DDSP, LOGL_NOTICE, "Sweep %.0f ms late.\n",
				  (now - mobitex->sweep_next) * MOBITEX_MS_PER_S);
		mobitex->sweep_svp3 = ((mobitex->sweep_count + 1) % mobitex->link.svp3_period == 0);
		mobitex->sweep_svp5 = link_svp5_target(mobitex, mobitex_svp5_slot(mobitex)) != 0;
		mobitex->sweep_state = MOBITEX_SWEEP_SVP6;
	}
	mobitex->link_tx_until = now;
	if (mobitex->sweep_state == MOBITEX_SWEEP_SVP1) {
		mobitex_tx_svp(mobitex, MOBITEX_SVP1);
		mobitex->sweep_svp1_next = now + mobitex->tx_svp_interval;
		mobitex->sweep_state = MOBITEX_SWEEP_SVP2;
		return 1;
	}
	if (mobitex->sweep_state == MOBITEX_SWEEP_SVP2) {
		mobitex->sweep_state = MOBITEX_SWEEP_BETWEEN;
		mobitex->link_tx_until = mobitex->sweep_next - MOBITEX_SWEEP_MARGIN_S;
		mobitex->tx_fri_pending = 1;
		if (!mobitex_svp2_orders || mobitex->sweep_count % MOBITEX_SVP2_EVERY)
			return 0;
		mobitex_tx_svp(mobitex, MOBITEX_SVP2);
		return 1;
	}
	if (mobitex->sweep_svp3) {
		mobitex->sweep_svp3 = 0;
		mobitex_tx_svp(mobitex, MOBITEX_SVP3);
		return 1;
	}
	if (mobitex->sweep_svp5) {
		mobitex->sweep_svp5 = 0;
		mobitex->tx_svp5_man = link_svp5_target(mobitex, mobitex_svp5_slot(mobitex));
		if (mobitex->tx_svp5_man) {
			mobitex_tx_svp(mobitex, MOBITEX_SVP5);
			link_svp5_sent(mobitex, mobitex->tx_svp5_man,
				       mobitex_frame_seconds(mobitex, MOBITEX_SVP5_BLOCKS));
			return 1;
		}
	}
	mobitex_tx_svp6(mobitex, now);
	mobitex->sweep_state = MOBITEX_SWEEP_SVP1;
	return 1;
}

/* The slots of the free cycle: the larger of the random and the free slots; a terminal may count
 * either. */
static int mobitex_free_cycle_slots(const mobitex_t *mobitex)
{
	return mobitex->tx_free_slots > mobitex->tx_rand_slots ? mobitex->tx_free_slots : mobitex->tx_rand_slots;
}

/* The FRI due after a sweep. It opens the uplink to every mobile, so it is sent only when the free
 * cycle of the last FRI has been received, no answer, granted MRM or repair is due on the uplink
 * during the free cycle and no access request waits for its grant; while a downlink frame waits, at
 * most every --fri-interval. Then the free-cycle window opens, in which no SVP1 starts. */
static void mobitex_tx_fri_due(mobitex_t *mobitex)
{
	double frame_s = mobitex_frame_seconds(mobitex, 1);
	double cycle_s = (double)mobitex_free_cycle_slots(mobitex) * mobitex->tx_slot_length
			 * MOBITEX_SLOT_UNIT_MS / MOBITEX_MS_PER_S;
	double slot_s;

	if (!link_free_cycle_heard(mobitex) || !link_fits(mobitex, frame_s) || !link_fri_heard_after_ack(mobitex)
	 || !link_uplink_free(mobitex, NULL, frame_s, cycle_s) || link_grant_pending(mobitex))
		return;
	if (link_downlink_waiting(mobitex) && mobitex->link_now - mobitex->link_last_fri < mobitex->tx_fri_interval)
		return;
	mobitex->tx_fri_pending = 0;
	mobitex->link_last_fri = mobitex->link_now;
	mobitex_tx_fri(mobitex);
	link_reserve(mobitex, frame_s, cycle_s);
	slot_s = (double)mobitex->tx_slot_length * MOBITEX_SLOT_UNIT_MS / MOBITEX_MS_PER_S;
	mobitex->tx_silence_timer = (double)mobitex_free_cycle_slots(mobitex) * slot_s + MOBITEX_FREE_CYCLE_LEAD_S;
	mobitex->tx_silence_pending = 1;
	LOGP_CHAN(DDSP, LOGL_DEBUG, "Free-cycle window open: %.0fms (%d slots × %dms)\n",
		  mobitex->tx_silence_timer * MOBITEX_MS_PER_S, mobitex_free_cycle_slots(mobitex),
		  (int)(slot_s * MOBITEX_MS_PER_S));
}

/* In the free-cycle window: returns 1 while it lasts. */
static int mobitex_tx_free_cycle(mobitex_t *mobitex, double elapsed)
{
	mobitex->tx_silence_timer -= elapsed;
	if (mobitex->tx_silence_timer <= 0) {
		mobitex->tx_silence_pending = 0;
		LOGP_CHAN(DDSP, LOGL_DEBUG, "Free-cycle window closed.\n");
		return 0;
	}
	return 1;
}

/* Between two sweeps: with --svp-interval, a further SVP1 that often, when it ends before the next
 * sweep; an FRI follows. Else an FRI alone, one free cycle after the other. */
static void mobitex_tx_between_sweeps(mobitex_t *mobitex)
{
	if (mobitex->tx_svp_interval > 0.0 && mobitex->link_now >= mobitex->sweep_svp1_next) {
		if (!link_fits(mobitex, mobitex_frame_seconds(mobitex, 1)))
			return;
		mobitex_tx_svp(mobitex, MOBITEX_SVP1);
		mobitex->sweep_svp1_next = mobitex->link_now + mobitex->tx_svp_interval;
		mobitex->tx_fri_pending = 1;
		return;
	}
	if (mobitex->link_now - mobitex->link_last_fri >= MOBITEX_FRI_IDLE_S)
		mobitex->tx_fri_pending = 1;
}

/* ---- Transmitter: mobile mode ---- */

/* Send an access request (ABD, or ABL for alarm traffic) for the first queued message: its own
 * MAN, the blocks it wants to send and the attempt, counted from 0. */
static void mobitex_tx_access_request(mobitex_t *mobitex, uint8_t frame_type)
{
	uint8_t block[MOBITEX_BLOCK_BYTES] = { 0 };
	mobitex_link_control_t lc;
	uint32_t man = 0;
	int blocks = 1, bits;

	if (mobitex->msg_list) {
		man = mobitex->msg_list->sender_man;
		blocks = (MOBITEX_LC_BYTES + MPAK_HEADER_BYTES + mobitex->msg_list->data_length
			  + MOBITEX_DATA_BYTES - 1) / MOBITEX_DATA_BYTES;
	}
	memset(&lc, 0, sizeof(lc));
	lc.man = man;
	lc.frame_id = frame_type;
	lc.block_length = 1;
	mobitex_build_link_control(&lc, block);
	block[MOBITEX_ABD_BLOCKS] = (uint8_t)blocks;
	block[MOBITEX_ABD_ATTEMPT] = (uint8_t)mobitex->tx_access_retries;
	bits = mobitex_tx_send(mobitex, 0, block, 1);
	LOGP_CHAN(DDSP, LOGL_INFO, "TX Access Request: %s (0x%02X) MAN=%06X %d blocks attempt %d, %d bits, %d "
		  "samples.\n", mobitex_frametype_name(frame_type), frame_type, man, blocks, mobitex->tx_access_retries,
		  bits, mobitex->fsk_tx_buffer_length);
}

/* One attempt at an access request, and a random wait before the next. */
static void mobitex_tx_access_attempt(mobitex_t *mobitex)
{
	uint8_t frame_type = mobitex->msg_list->frame_type == MOBITEX_FT_ABL ? MOBITEX_FT_ABL : MOBITEX_FT_ABD;

	mobitex_tx_access_request(mobitex, frame_type);
	mobitex->tx_access_retries++;
	mobitex->tx_access_backoff = MOBITEX_ACCESS_BACKOFF_MIN_S
				   + ((double)(rand() % MOBITEX_ACCESS_BACKOFF_SPREAD_MS)) / MOBITEX_MS_PER_S;
}

/* Mobile mode with a message queued: an access request, repeated after a random wait until the
 * grant comes (mobitex_rx_access_grant()); after the last attempt the message is dropped. */
static void mobitex_tx_access_tick(mobitex_t *mobitex, double elapsed)
{
	mobitex_msg_t *msg;

	if (mobitex->tx_access_backoff <= 0) {
		if (mobitex->tx_access_retries == 0)
			mobitex_tx_access_attempt(mobitex);
		return;
	}
	mobitex->tx_access_backoff -= elapsed;
	if (mobitex->tx_access_backoff > 0)
		return;
	mobitex->tx_access_backoff = 0;
	if (mobitex->tx_access_retries < mobitex->tx_access_max_retries) {
		LOGP_CHAN(DDSP, LOGL_INFO, "Access request retry %d/%d.\n",
			  mobitex->tx_access_retries + 1, mobitex->tx_access_max_retries);
		mobitex_tx_access_attempt(mobitex);
		return;
	}
	LOGP_CHAN(DDSP, LOGL_NOTICE, "Access request max retries (%d) reached, dropping message.\n",
		  mobitex->tx_access_max_retries);
	msg = mobitex->msg_list;
	mobitex->msg_list = msg->next;
	free(msg);
	mobitex->tx_access_retries = 0;
}

/* Choose the next frame; called from sender_send() whenever the TX buffer is empty. The time
 * elapsed is that of the samples sent since the last call. */
void mobitex_tx_idle_tick(mobitex_t *mobitex)
{
	double elapsed;

	if (mobitex->fsk_tx_buffer_length)
		return;

	elapsed = (double)(mobitex->tx_clock - mobitex->tx_clock_tick) / (double)mobitex->samplerate;
	mobitex->tx_clock_tick = mobitex->tx_clock;

	if (mobitex_is_mobile_mode(mobitex)) {
		if (mobitex->msg_list)
			mobitex_tx_access_tick(mobitex, elapsed);
		return;
	}

	/* The link layer's timers first, and the hourly network time into the queue. Then the sweep,
	 * whose SVPs keep their time; then the link layer's frames (answers, grants, repairs,
	 * MRMs), each only when the answer it asks for meets no other uplink transmission. With an FRI
	 * due, the link layer starts nothing that keeps the uplink busy. */
	link_timers(mobitex, elapsed);
	mobitex_gw_drain();
	mobitex_time_tick(mobitex);
	if (mobitex->tx_svp_auto && mobitex_tx_sweep(mobitex))
		return;
	if (link_tx(mobitex, mobitex->tx_fri_pending))
		return;
	if (!mobitex->tx_svp_auto)
		return;
	if (mobitex->tx_fri_pending) {
		mobitex_tx_fri_due(mobitex);
		return;
	}
	if (mobitex->tx_silence_pending && mobitex_tx_free_cycle(mobitex, elapsed))
		return;
	mobitex_tx_between_sweeps(mobitex);
}

/* ---- Transmitter: MRM frames ---- */

/* Write an MRM's data into the stream: the link control, then the MPAK, running on across the
 * blocks. With re set, the receiver is asked to answer. Returns the number of blocks, 0 if the
 * MPAK does not fit into one frame; *bytes_last_out, if not NULL, is set to the number of bytes
 * used in the last block. */
int mobitex_mrm_stream(uint8_t *stream, uint32_t lc_man, uint8_t seq, const uint8_t *mpak, int mpak_len,
		       int *bytes_last_out, int re)
{
	mobitex_link_control_t lc;
	int len = MOBITEX_LC_BYTES + mpak_len, blocks;

	if (len > MOBITEX_FRAME_DATA_BYTES)
		return 0;
	blocks = (len + MOBITEX_DATA_BYTES - 1) / MOBITEX_DATA_BYTES;
	memset(&lc, 0, sizeof(lc));
	lc.man = lc_man;
	lc.frame_id = MOBITEX_FT_MRM;
	lc.seq_num = seq;
	lc.block_length = (uint8_t)blocks;
	lc.bytes_last = (uint8_t)(len - MOBITEX_DATA_BYTES * (blocks - 1));

	memset(stream, 0, (size_t)blocks * MOBITEX_DATA_BYTES);
	mobitex_build_link_control(&lc, stream);
	if (re)
		stream[MOBITEX_LC_TYPE] |= MOBITEX_LC_RESPONSE_REQUIRED;
	memcpy(stream + MOBITEX_LC_BYTES, mpak, mpak_len);
	if (bytes_last_out)
		*bytes_last_out = lc.bytes_last;
	return blocks;
}

/* Send a frame of data blocks into the empty TX buffer: blocks of 18 bytes from the stream. */
void mobitex_tx_blocks(mobitex_t *mobitex, const uint8_t *stream, int blocks)
{
	mobitex_tx_send(mobitex, 0, stream, blocks);
}

/* Air time of a frame of that many blocks (s) */
double mobitex_frame_seconds(const mobitex_t __attribute__((unused)) *mobitex, int blocks)
{
	return (double)(MOBITEX_TX_HEAD_BITS + blocks * MOBITEX_BLOCK_BITS) / (double)MOBITEX_BAUD;
}

/* Send an MRM frame with this MPAK into the empty TX buffer. */
void mobitex_tx_mrm_frame(mobitex_t *mobitex, uint32_t lc_man, uint8_t seq,
			  const uint8_t *mpak, int mpak_len, int re)
{
	uint8_t stream[MOBITEX_FRAME_DATA_BYTES];
	int blocks, bytes_last;

	blocks = mobitex_mrm_stream(stream, lc_man, seq, mpak, mpak_len, &bytes_last, re);
	if (!blocks) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "MRM of %d bytes is too long, not sent.\n", mpak_len);
		return;
	}
	mobitex_tx_blocks(mobitex, stream, blocks);
	LOGP_CHAN(DDSP, LOGL_INFO, "TX MRM: MAN=%06X seq=%d %d blocks (last %d bytes).\n",
		  lc_man, seq & MOBITEX_LC_NIBBLE_MASK, blocks, bytes_last);
}

/* Mobile mode: send the queued message as an MRM, after the access grant. On the uplink the link
 * control carries the sender's own MAN. */
static void mobitex_tx_frame(mobitex_t *mobitex, const mobitex_msg_t *msg)
{
	uint8_t mpak[MOBITEX_MPAK_MAX_BYTES];
	int len;

	len = mobitex_mpak_build(mpak, sizeof(mpak), msg->sender_man, msg->dest_man, 0,
				 mpak_class_type(msg->mpak_class, msg->mpak_type),
				 (const uint8_t *)msg->data, msg->data_length);
	mobitex->tx_mrm_seq = mobitex->tx_mrm_seq % MOBITEX_LC_SEQ_MAX + 1;
	mobitex_tx_mrm_frame(mobitex, msg->sender_man, mobitex->tx_mrm_seq, mpak, len, 1);
}

/* ---- Downlink MPAKs from the gateway ---- */

/* The first instance that transmits; with base_only, the first in base mode. NULL if none. */
static mobitex_t *mobitex_tx_instance(int base_only)
{
	sender_t *sender;

	for (sender = sender_head; sender; sender = sender->next) {
		mobitex_t *mobitex = (mobitex_t *)sender;

		if (mobitex->tx && (!base_only || !mobitex_is_mobile_mode(mobitex)))
			return mobitex;
	}
	return NULL;
}

/* Whether the base has room to queue another MPAK to the mobile; 1 without a base. */
int mobitex_hpdata_room(uint32_t dest_man)
{
	mobitex_t *mobitex = mobitex_tx_instance(1);

	return mobitex ? link_mpak_room(mobitex, dest_man) : 1;
}

/* Whether an MPAK to the mobile for which same() is true is queued at the base or being sent; 0 without a base. */
int mobitex_mpak_waiting(uint32_t dest_man, int (*same)(const uint8_t *mpak, int len, const void *arg),
			 const void *arg)
{
	mobitex_t *mobitex = mobitex_tx_instance(1);

	return mobitex ? link_mpak_waiting(mobitex, dest_man, same, arg) : 0;
}

/* Queue an MPAK of this class and type to a mobile, as a downlink MRM kept until the mobile
 * acknowledges it. The payload follows the MPAK header. */
void mobitex_mpak_send(uint32_t sender_man, uint32_t dest_man, uint8_t class_type, const uint8_t *payload, int len)
{
	mobitex_t *mobitex = mobitex_tx_instance(1);
	uint8_t mpak[MOBITEX_MPAK_MAX_BYTES];
	int n;

	if (!mobitex || !dest_man)
		return;
	if (MPAK_HEADER_BYTES + len > (int)sizeof(mpak)) {
		LOGP(DDSP, LOGL_ERROR, "MPAK of %d bytes for MAN=%06X is too long for one MRM, dropped.\n", len,
		     dest_man);
		return;
	}
	n = mobitex_mpak_build(mpak, sizeof(mpak), sender_man, dest_man, 0, class_type, payload, len);
	link_mpak_queue(mobitex, dest_man, mpak, n);
}

/* Return an MPAK to the mobile that sent it, as the network does with one it could not deliver:
 * sender and addressee as the mobile sent it, the traffic state saying why (MASC, MPAK traffic
 * handling). */
void mobitex_hpdata_return(uint32_t sender_man, uint32_t addressee_man, int ts, const uint8_t *payload, int len)
{
	mobitex_mpak_return(sender_man, addressee_man, mpak_class_type(MPAK_CLASS_PSUBCOM, MPAK_PSUB_HPDATA), ts,
			    payload, len);
}

void mobitex_mpak_return(uint32_t sender_man, uint32_t addressee_man, uint8_t class_type, int ts,
			 const uint8_t *payload, int len)
{
	mobitex_t *mobitex = mobitex_tx_instance(1);
	uint8_t mpak[MOBITEX_MPAK_MAX_BYTES];
	int n;

	if (!mobitex || !sender_man || MPAK_HEADER_BYTES + len > (int)sizeof(mpak))
		return;
	n = mobitex_mpak_build(mpak, sizeof(mpak), sender_man, addressee_man,
			       (uint8_t)((ts & MPAK_TRAFFIC_STATE_MASK) << MPAK_TRAFFIC_STATE_SHIFT), class_type,
			       payload, len);
	LOGP(DDSP, LOGL_NOTICE, "MPAK from MAN=%06X to MAN=%06X returned to its sender, traffic state %d.\n",
	     sender_man, addressee_man, ts & MPAK_TRAFFIC_STATE_MASK);
	link_return_queue(mobitex, sender_man, mpak, n);
}

/* Base mode: queue a text MPAK as a downlink MRM, until the mobile acknowledges it. The mailbox
 * flag is set, which MASC allows by default. */
static void mobitex_text_queue(mobitex_t *mobitex, uint32_t dest_man, const char *text, int length)
{
	uint8_t payload[MOBITEX_FRAME_DATA_BYTES];
	uint8_t mpak[MOBITEX_MPAK_MAX_BYTES];
	int len;

	memset(payload, 0, MPAK_TIME_BYTES);
	memcpy(payload + MPAK_TIME_BYTES, text, length);
	len = mobitex_mpak_build(mpak, sizeof(mpak), mobitex->tx_base_man, dest_man, MPAK_FLAG_MAILBOX,
				 mpak_class_type(MPAK_CLASS_PSUBCOM, MPAK_PSUB_TEXT), payload,
				 MPAK_TIME_BYTES + length);
	link_mpak_queue(mobitex, dest_man, mpak, len);
}

/* Mobile mode: queue a text message for an access request; mobitex_tx_idle_tick() sends it. */
static void mobitex_text_queue_mobile(mobitex_t *mobitex, uint32_t dest_man, const char *text, int length)
{
	mobitex_msg_t *msg, **tailp;

	msg = calloc(1, sizeof(*msg));
	if (!msg) {
		LOGP(DDSP, LOGL_ERROR, "No memory for TX message!\n");
		return;
	}
	msg->mobitex = mobitex;
	msg->frame_type = MOBITEX_FT_MRM;
	msg->mpak_class = MPAK_CLASS_PSUBCOM;
	msg->mpak_type = MPAK_PSUB_TEXT;
	msg->dest_man = dest_man;
	msg->sender_man = mobitex->tx_base_man;
	memset(msg->data, 0, MPAK_TIME_BYTES);
	memcpy(msg->data + MPAK_TIME_BYTES, text, length);
	msg->data_length = MPAK_TIME_BYTES + length;
	for (tailp = &mobitex->msg_list; *tailp; tailp = &(*tailp)->next)
		;
	*tailp = msg;
}

/* The length of a text that fits one MRM: longer ones are cut, with a log line */
static int mobitex_text_length(uint32_t dest_man, int length)
{
	if (length <= MOBITEX_TEXT_MAX_BYTES)
		return length;
	LOGP(DDSP, LOGL_NOTICE, "Text to MAN=%06X: %d bytes cut to %d (one MRM).\n", dest_man, length,
	     MOBITEX_TEXT_MAX_BYTES);
	return MOBITEX_TEXT_MAX_BYTES;
}

/* Send a text message (PSUBCOM TEXT: a time stamp, then the text) to a mobile's MAN; longer texts
 * are cut to one MRM. Some terminals hand only HPDATA on to their applications. */
void mobitex_msg_send(uint32_t dest_man, const char *text, int length)
{
	mobitex_t *mobitex = mobitex_tx_instance(0);

	if (!mobitex) {
		LOGP(DDSP, LOGL_ERROR, "No TX-enabled Mobitex instance!\n");
		return;
	}
	if (!dest_man) {
		LOGP(DDSP, LOGL_ERROR, "No MAN to send to (MAN 0 is no broadcast for the Palm).\n");
		return;
	}
	length = mobitex_text_length(dest_man, length);
	if (mobitex_is_mobile_mode(mobitex))
		mobitex_text_queue_mobile(mobitex, dest_man, text, length);
	else
		mobitex_text_queue(mobitex, dest_man, text, length);
}

/* Whether the MIS lets the network send this DTESERV type to a group MAN as well as to a terminal
 * (TIME, MIS L16938; ROAMORD, MIS L16291) */
static int mobitex_dteserv_group_allowed(uint8_t mpak_type)
{
	return mpak_type == MPAK_DTE_TIME || mpak_type == MPAK_DTE_ROAMORD;
}

/* Does the DTESERV type exist, and may it go to this MAN (a group MAN takes only some types)? A
 * refusal is logged. */
static int mobitex_dteserv_type_allowed(const mobitex_t *mobitex, uint32_t dest_man, uint8_t mpak_type,
					const char *name)
{
	if (mpak_type >= MPAK_TYPE_COUNT) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "DTESERV type %d does not exist.\n", mpak_type);
		return 0;
	}
	if (link_is_group(dest_man) && !mobitex_dteserv_group_allowed(mpak_type)) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "%s goes to a terminal, not to the group MAN=%06X.\n", name, dest_man);
		return 0;
	}
	return 1;
}

/* Is the AREALIST payload one with no valid area and command 0, which disables a mobile for good?
 * Such a one is logged. */
static int mobitex_arealist_disables(const mobitex_t *mobitex, uint32_t dest_man, const uint8_t *payload)
{
	if (osmo_load64be(payload + MPAK_DTE_AT_AREA_BITMAP)
	 || payload[MPAK_DTE_AT_AREA_COMMAND] != MPAK_AREALIST_CMD_NOT_USED)
		return 0;
	LOGP_CHAN(DDSP, LOGL_ERROR, "AREALIST to MAN=%06X with no valid area and command 0 not sent: it "
		  "disables the mobile for good.\n", dest_man);
	return 1;
}

/* Send a DTESERV MPAK from the network to a mobile or a group: the payload follows
 * the header (NULL and 0 for none). A TIME gets the network's current time as its payload. Only a
 * base sends them. Refused: a payload shorter than the type's fixed fields, a type that goes to
 * terminals only addressed to a group MAN, and an AREALIST with no valid area and
 * command 0, which disables a mobile for good (MIS L9258-9266). The MPAK sent is logged at
 * log_level. */
static void mobitex_dteserv_order(mobitex_t *mobitex, uint32_t dest_man, uint8_t mpak_type, const uint8_t *payload,
				  int payload_len, int log_level)
{
	const char *name = mobitex_dteserv_name(mpak_type);
	uint8_t stamp[MPAK_DTE_TIME_BYTES];
	char decoded[MOBITEX_DTESERV_TEXT_BYTES];

	if (!mobitex_dteserv_type_allowed(mobitex, dest_man, mpak_type, name))
		return;
	if (mpak_type == MPAK_DTE_TIME) {
		link_time_stamp(mobitex, stamp + MPAK_DTE_AT_TIME);
		payload = stamp;
		payload_len = sizeof(stamp);
	}
	if (!mobitex_dteserv_text(mpak_type, payload, payload_len, decoded, sizeof(decoded))) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "%s to MAN=%06X not sent: %s.\n", name, dest_man, decoded);
		return;
	}
	if (mpak_type == MPAK_DTE_AREALIST && mobitex_arealist_disables(mobitex, dest_man, payload))
		return;
	LOGP_CHAN(DDSP, log_level, "TX %s -> MAN=%06X%s%s\n", name, dest_man, decoded[0] ? ": " : "", decoded);
	mobitex_tx_dteserv_mpak(mobitex, dest_man, mpak_type, payload, payload_len);
}

/* A DTESERV MPAK on the operator's order (the FIFO), as mobitex_dteserv_order() */
void mobitex_dteserv_send(uint32_t dest_man, uint8_t mpak_type, const uint8_t *payload, int payload_len)
{
	mobitex_t *mobitex = mobitex_tx_instance(1);

	if (!mobitex) {
		LOGP(DDSP, LOGL_ERROR, "%s to MAN=%06X: no transmitting Mobitex base.\n",
		     mobitex_dteserv_name(mpak_type), dest_man);
		return;
	}
	mobitex_dteserv_order(mobitex, dest_man, mpak_type, payload, payload_len, LOGL_NOTICE);
}

/* The network time to the All Terminals group at each full hour of the local wall clock, which the
 * time stamps also use (MIS L16930-17002). The MIS sends it when the traffic load permits, so a
 * TIME that falls due while other MPAKs wait at the base waits until they are gone, at most
 * MOBITEX_TIME_WAIT_MAX_S. None is queued while the last one is still being repeated. The hour
 * the base starts in is only noted. */
static void mobitex_time_tick(mobitex_t *mobitex)
{
	time_t now;
	struct tm local;

	if (!mobitex->link.time_hourly || !mobitex->tx)
		return;
	now = time(NULL);
	if (now != mobitex->time_checked) {
		localtime_r(&now, &local);
		if (mobitex->time_checked && local.tm_hour != mobitex->time_hour)
			mobitex->time_due = mobitex->link_now;
		mobitex->time_checked = now;
		mobitex->time_hour = local.tm_hour;
	}
	if (!mobitex->time_due || link_mpak_queued(mobitex, MOBITEX_ALL_TERMINALS_GROUP)
	 || (mobitex->link_pending && mobitex->link_now - mobitex->time_due < MOBITEX_TIME_WAIT_MAX_S))
		return;
	if (mobitex->link_pending)
		LOGP_CHAN(DDSP, LOGL_INFO, "Hourly TIME goes with %d MPAKs waiting, due %.0f s ago.\n",
			  mobitex->link_pending, mobitex->link_now - mobitex->time_due);
	mobitex->time_due = 0.0;
	mobitex_dteserv_order(mobitex, MOBITEX_ALL_TERMINALS_GROUP, MPAK_DTE_TIME, NULL, 0, LOGL_INFO);
}

/* The network time to a terminal that registered, acknowledged as any MPAK to it */
static void mobitex_tx_time_registered(mobitex_t *mobitex, uint32_t mobile_man)
{
	if (mobitex->link.time_on_register && mobitex->tx)
		mobitex_dteserv_order(mobitex, mobile_man, MPAK_DTE_TIME, NULL, 0, LOGL_INFO);
}

/* A received frame on the control socket */
typedef struct received_frame {
	const char	*channel, *base_id, *type, *text;
	int		from, to;
} received_frame_t;

#define FIELD(member, field_type, field_help) \
	{ .name = #member, .type = (field_type), .offset = offsetof(received_frame_t, member), .help = (field_help) }

static const control_field_t frame_fields[] = {
	FIELD(channel, CONTROL_TEXT, NULL),
	FIELD(base_id, CONTROL_TEXT, "area and base, hexadecimal"),
	FIELD(type, CONTROL_TEXT, "of the frame"),
	FIELD(from, CONTROL_INT, "MAN of the sender, -1: not in the frame"),
	FIELD(to, CONTROL_INT, "MAN of the addressee, 0: all, -1: not in the frame"),
	FIELD(text, CONTROL_TEXT, "the contents as in the log"),
	{ .name = NULL }
};

static const control_event_t control_events[] = {
	{ .name = "received", .help = "a frame", .fields = frame_fields },
	{ .name = NULL }
};

static const control_component_t control_component = { .path = "mobitex", .help = "the network", .events = control_events };

int mobitex_control_add(void)
{
	return control_add(&control_component);
}

void mobitex_control_remove(void)
{
	control_remove(&control_component);
}

/* Show a received frame: the channel, the base ID, the frame type and the MANs, then the message,
 * if any. For an MRM dest_man and sender_man are its MPAK's addressee and sender; for any other
 * frame dest_man is the link control MAN, and sender_man not 0 says that it is the sender's own
 * (uplink, base mode), 0 that it is the addressee (downlink, mobile mode). */
static void mobitex_msg_receive(const char *channel, const char *base_id, uint8_t frame_type, uint32_t dest_man,
				uint32_t sender_man, const char *message)
{
	char text[MOBITEX_RX_TEXT_BYTES];
	const char *name = mobitex_frametype_name(frame_type);
	received_frame_t frame = { .channel = channel, .base_id = base_id, .type = name, .text = message, .from = -1, .to = -1 };
	int pos;

	if (frame_type == MOBITEX_FT_MRM)
		pos = snprintf(text, sizeof(text), "@%s BaseID=%s %s DestMAN=%06X SenderMAN=%06X", channel, base_id,
			       name, dest_man, sender_man);
	else
		pos = snprintf(text, sizeof(text), "@%s BaseID=%s %s MAN=%06X (%s)", channel, base_id, name, dest_man,
			       sender_man ? "sender" : "addressee");
	if (message && message[0])
		snprintf(text + pos, sizeof(text) - pos, ": %s", message);
	msg_receive(text);
	if (frame_type == MOBITEX_FT_MRM) {
		frame.from = (int)sender_man;
		frame.to = (int)dest_man;
	} else if (sender_man)
		frame.from = (int)dest_man;
	else
		frame.to = (int)dest_man;
	control_event(&control_component, "received", &frame);
}

/* ---- The framework's callbacks: this network has no calls ---- */

void dump_info(void) {}

void call_down_clock(void) {}

int call_down_setup(int __attribute__((unused)) callref, const char __attribute__((unused)) *caller_id,
		    enum number_type __attribute__((unused)) caller_type, const char __attribute__((unused)) *dialing)
{
	return -CAUSE_NORMAL;
}

struct timeval;

void call_down_answer(int __attribute__((unused)) callref, struct timeval __attribute__((unused)) *tv_meter) {}

void call_down_proceeding(int __attribute__((unused)) callref) {}

void call_down_disconnect(int callref, int cause)
{
	call_up_release(callref, cause);
}

void call_down_release(int __attribute__((unused)) callref, int __attribute__((unused)) cause) {}

void call_down_audio(void __attribute__((unused)) *decoder, void __attribute__((unused)) *decoder_priv,
		     int __attribute__((unused)) callref, uint16_t __attribute__((unused)) sequence,
		     uint8_t __attribute__((unused)) marker, uint32_t __attribute__((unused)) timestamp,
		     uint32_t __attribute__((unused)) ssrc, uint8_t __attribute__((unused)) *payload,
		     int __attribute__((unused)) payload_len) {}

void dump_scheduler_hotkey(void) {}
