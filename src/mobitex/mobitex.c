/* Mobitex protocol engine
 *
 * Protocol state machine, frame sequencing, link control parsing,
 * MPAK assembly/disassembly, and message dispatch.
 */

#define CHAN mobitex->sender.kanal

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/cause.h"
#include <osmocom/cc/message.h>
#include "mobitex.h"
#include "gateway.h"
#include "frame.h"
#include "dsp.h"

/* Forward declarations for static functions */
static void mobitex_tx_frame(mobitex_t *mobitex, mobitex_msg_t *msg);
static void mobitex_rx_build_stream(mobitex_t *mobitex);
static int mobitex_mpak_build(uint8_t *out, int out_size, uint32_t sender, uint32_t addressee, uint8_t flags, uint8_t class_type, const uint8_t *payload, int payload_len);

/* Send SVP2 channel orders (set by main when --upfreq/--dofreq is given) */
int mobitex_svp2_orders = 0;
/* neighbour channels for the SVP3 channel list (--svp3-channel), after our own */
struct mobitex_svp3_chan mobitex_svp3_list[30];
int mobitex_svp3_list_n = 0;
static int mobitex_emit_preamble(mobitex_t *mobitex, uint8_t *bits);
static void mobitex_assemble_message(mobitex_t *mobitex);
static void mobitex_tx_logingra(mobitex_t *mobitex, uint32_t mobile_man);
static void mobitex_tx_silence(mobitex_t *mobitex);
static void mobitex_tx_dteserv_mpak(mobitex_t *mobitex, uint32_t mobile_man, uint8_t mpak_type, const uint8_t *payload, int payload_len);
static void mobitex_tx_live(mobitex_t *mobitex, uint32_t mobile_man);
static void mobitex_tx_grouplist(mobitex_t *mobitex, uint32_t mobile_man);

/* SVP1/SVP3 and FRI byte 17, REVISION INFO (--revision-info) */
int mobitex_revision_info = 0;
/* SVP6 byte 12: the traffic list's length in MANs instead of blocks (--svp6-count) */
int mobitex_svp6_count_mans = 0;

int mobitex_create(const char *kanal, double rx_frequency, double tx_frequency,
                   const char *device, int use_sdr, int samplerate,
                   double rx_gain, double tx_gain,
                   int tx, int rx, int baudrate,
                   double deviation, double polarity,
                   int scrambling, int ramnet,
                   uint16_t bitsync, int frsync_index,
                   int base_id, int area_id, uint32_t base_man,
                   double svp_interval, int svp_type, int fbi,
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

	if (baudrate == 1200) {
		LOGP(DDSP, LOGL_NOTICE, "Mobitex-1200 mode selected (1200 baud, FFSK, 6-byte blocks, 21-bit CRC).\n");
		LOGP(DDSP, LOGL_NOTICE, "Mobitex-1200: 8-bit bitsync (0x%02X), %d-bit framesync, %d-bit baseID.\n",
		     (bitsync == MOBITEX_1200_BITSYNC_MOBILE) ? MOBITEX_1200_BITSYNC_MOBILE : MOBITEX_1200_BITSYNC_BASE,
		     MOBITEX_1200_FRSYNC_BITS, MOBITEX_1200_BASEID_BITS);
		/* TODO: Full Mobitex-1200 protocol support.
		 * The upper protocol layers (MPAK, DTESERV, Link_Control) are shared
		 * between both modes. The frame-level processing (block size, CRC,
		 * sync patterns) needs mode-specific paths in frame.c and dsp.c. */
	} else {
		LOGP(DDSP, LOGL_DEBUG, "Mobitex-8000 mode selected (8000 baud, GMSK).\n");
	}

	LOGP(DDSP, LOGL_DEBUG, "Creating 'Mobitex' instance for 'Kanal' = %s (sample rate %d).\n", kanal, samplerate);

	/* init general part of transceiver — FDD: separate TX and RX frequencies */
	rc = sender_create(&mobitex->sender, kanal, tx_frequency, rx_frequency, device, use_sdr, samplerate, rx_gain, tx_gain, 0, 0, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback, PAGING_SIGNAL_NONE);
	if (rc < 0) {
		LOGP(DDSP, LOGL_ERROR, "Failed to init transceiver process!\n");
		goto error;
	}

	/* init audio processing */
	rc = dsp_init_sender(mobitex, samplerate, baudrate, deviation, polarity);
	if (rc < 0) {
		LOGP(DDSP, LOGL_ERROR, "Failed to init audio processing!\n");
		goto error;
	}

	/* set configuration fields */
	mobitex->tx = tx;
	mobitex->rx = rx;
	mobitex->scrambling = scrambling;
	mobitex->ramnet = ramnet;
	mobitex->baudrate = baudrate;
	mobitex->bitsync = bitsync;
	mobitex->frsync_index = frsync_index;
	mobitex->tx_base_id = base_id;
	mobitex->tx_area_id = area_id;
	mobitex->tx_base_man = base_man;
	mobitex->tx_svp_interval = svp_interval;
	mobitex->tx_svp_type = svp_type;
	mobitex->tx_fbi = fbi;
	mobitex->tx_svp_timer = svp_interval;
	mobitex->tx_svp_auto = (tx ? 1 : 0);
	mobitex->tx_svp_seq = 0;

	/* SVP1/SVP3 parameters for base station TX (roaming + link) */
	mobitex->tx_txpow = txpow;
	mobitex->tx_rssi_proc = rssi_proc;
	mobitex->tx_rssi_period = rssi_period;
	mobitex->tx_scan_time = scan_time;
	mobitex->tx_bad_base = bad_base;
	mobitex->tx_good_base = good_base;
	mobitex->tx_better_base = better_base;
	mobitex->tx_upfreq = upfreq;
	mobitex->tx_dofreq = dofreq;

	/* SVP6 parameters for base station TX */
	mobitex->tx_cycle_time = cycle_time;
	mobitex->tx_time_to_next = time_to_next;
	mobitex->tx_transaction_time = transaction_time;
	mobitex->tx_eval_current = eval_current;
	mobitex->tx_eval_others = eval_others;
	mobitex->tx_deep_sleep_inhibit = deep_sleep_inhibit;

	/* FRI parameters for base station TX */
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
	mobitex->tx_fri_timer = fri_interval;
	mobitex->state = MOBITEX_IDLE;
	mobitex->tx_state = MOBITEX_IDLE;
	mobitex->tx_access_retries = 0;
	mobitex->tx_access_max_retries = 3;
	mobitex->tx_access_backoff = 0.0;
	mobitex->link = mobitex_link_defaults;
	mobitex->link_shift = mobitex->link.ul_delay;
	mobitex->link_dev = mobitex->link.ul_slack / 3.0;

	LOGP(DDSP, LOGL_NOTICE, "Created 'Kanal' %s\n", kanal);

	return 0;

error:
	mobitex_destroy(&mobitex->sender);

	return rc;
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

/* ---- Frame type name lookup (BH Table 1 numbering, see mobitex.h) ---- */
static const char *frametype_names[] = {
	[0x00] = "Unknown",
	[0x01] = "MRM",    [0x02] = "ACK",    [0x03] = "NACK",
	[0x04] = "REB",    [0x05] = "RES",    [0x06] = "ABD",
	[0x07] = "ABT",    [0x08] = "ABL",    [0x09] = "ATD",
	[0x0A] = "ATT",    [0x0B] = "ATL",
	[0x0C] = "BKD",    [0x0D] = "BKT",    [0x0E] = "FRI",
	[0x0F] = "SVP",    [0x10] = "TST",    [0x11] = "AKT",
	[0x12] = "NAT",    [0x13] = "BBT",
};
#define FRAMETYPE_NAMES_COUNT (sizeof(frametype_names) / sizeof(frametype_names[0]))

/* ---- DTE service message type lookup (32 entries, MPAK class 3) ---- */
static const char *dteserv_names[32] = {
	[0]  = "UNKNOWN",
	[1]  = "LOGIN REQUEST",
	[2]  = "LOGIN GRANTED",
	[3]  = "LOGIN REFUSED",
	[4]  = "LOGOUT",
	[5]  = "LOGOUT ORDER",
	[6]  = "BORN",
	[7]  = "ACTIVE",
	[8]  = "INACTIVE",
	[9]  = "DIE",
	[10] = "LIVE",
	[11] = "ROAMING ORDER",
	[12] = "ROAMING MESSAGE",
	/* 13-14: Reserved */
	[15] = "GROUPLIST",
	[16] = "FLEXREQ",
	[17] = "FLEXLIST",
	[18] = "INFOREQ",
	[19] = "INFO",
	[20] = "TIME",
	[21] = "AREALIST",
	[22] = "ESN REQUEST",
	[23] = "ESN INFO",
	[24] = "MODE",
	/* 25-29: Reserved */
	[30] = "APPLICATION OPTIONS",
	[31] = "LOWPOWER",
};

static const char *mobitex_frametype_name(uint8_t frame_id)
{
	if (frame_id < FRAMETYPE_NAMES_COUNT && frametype_names[frame_id])
		return frametype_names[frame_id];
	return "Unknown";
}

static const char *mobitex_dteserv_name(uint8_t mpak_type)
{
	if (mpak_type < 32 && dteserv_names[mpak_type])
		return dteserv_names[mpak_type];
	return "Reserved";
}

/* ---- Traffic state name lookup (MIS octet 7, bits 5-7) ---- */
static const char *traffic_state_names[] = {
	[0] = "OK",
	[1] = "FROM_MAIL",
	[2] = "IN_MAIL",
	[3] = "NO_TRANSFER",
	[4] = "ILLEGAL",
	[5] = "CONGEST",
	[6] = "ERROR",
};

static const char *mobitex_traffic_state_name(uint8_t ts)
{
	if (ts <= 6)
		return traffic_state_names[ts];
	return "Unknown";
}

/* ---- PSUBCOM type name lookup (MIS octet 8, bits 0-4, class=0) ---- */
static const char *mobitex_psubcom_name(uint8_t mpak_type, uint8_t extern_f)
{
	if (extern_f)
		return (mpak_type == 1) ? "EXTPAK" : "EXT_UNKNOWN";
	switch (mpak_type) {
	case 1: return "TEXT";
	case 2: return "DATA";
	case 3: return "STATUS";
	case 4: return "HPDATA";
	default: return "UNKNOWN";
	}
}

/* ---- DTESERV packet decoders ----
 * The frame data is one stream (rx_stream): bytes 0-5 link control, 6-13
 * the MPAK common component (MPAK octets 1-8), and from byte 14 the
 * type-dependent component (MPAK octet 9 on), running on across blocks.
 * PL(i) is payload byte i (MPAK octet 9 + i), PLEN the number of them.
 * For DTESERV the MPAK sender is the terminal and the addressee MAN 1.
 */
#define PL(i)	(mobitex->rx_stream[14 + (i)])
#define PLEN	(mobitex->rx_stream_len > 14 ? mobitex->rx_stream_len - 14 : 0)

/* Copy the received blocks into rx_stream: 18 * (blocks - 1) + bytes in the
 * last block (1..18; link control byte 3 bit 5 is its bit 4). */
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

static uint32_t mobitex_rx_man(mobitex_t *mobitex, int i)
{
	return ((uint32_t)PL(i) << 16) | ((uint32_t)PL(i + 1) << 8) | PL(i + 2);
}

/* rotate a 9-bit value right */
static uint32_t rotr9(uint32_t v, int n)
{
	n %= 9;
	return ((v >> n) | (v << (9 - n))) & 0x1FF;
}

/* The ESN as the terminal sends it is coded (as the Palm VII sends it):
 * bits 31-18 plain; the low 18 bits = two 9-bit halves rotated left by
 * ((esn >> 24) & 3) + 3 and ((esn >> 18) & 3) + 4, XOR 0x2AAAA. Decoded
 * here. Checked: the real Palm VII ESN 0x0B09C861 (Diagnostics MSN
 * 11/2/116833) goes on air as 0x0B0892E6; a VIIx's 0x0B1EAE5E is MSN
 * 0x0B1C21D1 (11/7/8657). */
static uint32_t mobitex_esn_decode(uint32_t x)
{
	uint32_t y = (x ^ 0x2AAAA) & 0x3FFFF;
	uint32_t hi = rotr9(y >> 9, ((x >> 24) & 3) + 3);
	uint32_t lo = rotr9(y & 0x1FF, ((x >> 18) & 3) + 4);

	return (x & 0xFFFC0000) | (hi << 9) | lo;
}

/* ESN from payload bytes off..off+3, shown as the MSN Diagnostics shows */
static void mobitex_fmt_esn(mobitex_t *mobitex, int off, char *buf, int bufsize)
{
	uint32_t x, esn;

	if (PLEN < off + 4) {
		snprintf(buf, bufsize, "(no ESN: %d payload bytes)", PLEN);
		return;
	}
	x = ((uint32_t)PL(off) << 24) | ((uint32_t)PL(off + 1) << 16) | ((uint32_t)PL(off + 2) << 8) | PL(off + 3);
	esn = mobitex_esn_decode(x);
	snprintf(buf, bufsize, "ESN=%08X (MSN %u/%u/%u, on air %08X)",
		 esn, esn >> 24, (esn >> 18) & 0x3F, esn & 0x3FFFF, x);
}

/* payload bytes from..end as hex */
static void mobitex_fmt_hex(mobitex_t *mobitex, int from, char *buf, int bufsize)
{
	int i, pos = 0;

	buf[0] = '\0';
	for (i = from; i < PLEN && pos < bufsize - 4; i++)
		pos += snprintf(buf + pos, bufsize - pos, "%02X%s", PL(i), (i + 1 < PLEN) ? " " : "");
	if (from >= PLEN)
		snprintf(buf, bufsize, "(empty)");
}

/* BORN (0xC6), MIS 8:42: the coded ESN, 4 bytes (Palm: MPAK length 12) */
static void mobitex_decode_dteserv_born(mobitex_t *mobitex, char *buf, int bufsize)
{
	mobitex_fmt_esn(mobitex, 0, buf, bufsize);
}

/* ACTIVE (0xC7), MIS 8:45: the coded ESN, 4 bytes (Palm: always MPAK
 * length 12; it carries no mode, 08 section 11.11) */
static void mobitex_decode_dteserv_active(mobitex_t *mobitex, char *buf, int bufsize)
{
	if (PLEN >= 4)
		mobitex_fmt_esn(mobitex, 0, buf, bufsize);
	else
		snprintf(buf, bufsize, "(%d bytes, no ESN)", PLEN);
}

/* ROAM (0xCC), MIS 8:54: the coded ESN */
static void mobitex_decode_dteserv_roam(mobitex_t *mobitex, char *buf, int bufsize)
{
	mobitex_fmt_esn(mobitex, 0, buf, bufsize);
}

/* LOGINREQ, MIS 8:31: octets 9-11 subscription MAN, 12-19 password */
static void mobitex_decode_dteserv_loginreq(mobitex_t *mobitex, char *buf, int bufsize)
{
	char password[9];
	int i;

	for (i = 0; i < 8; i++)
		password[i] = (3 + i < PLEN && PL(3 + i) >= 0x20 && PL(3 + i) < 0x7F) ? (char)PL(3 + i) : ' ';
	password[8] = '\0';
	snprintf(buf, bufsize, "SubMAN=%06X Password=\"%s\"", mobitex_rx_man(mobitex, 0), password);
}

/* LOGINGRA, MIS 8:34: octets 9-11 subscription MAN */
static void mobitex_decode_dteserv_logingra(mobitex_t *mobitex, char *buf, int bufsize)
{
	snprintf(buf, bufsize, "SubMAN=%06X", mobitex_rx_man(mobitex, 0));
}

/* LOGINREF, MIS 8:36: octets 9-11 subscription MAN, 12 cause */
static void mobitex_decode_dteserv_loginref(mobitex_t *mobitex, char *buf, int bufsize)
{
	snprintf(buf, bufsize, "SubMAN=%06X Cause=%d", mobitex_rx_man(mobitex, 0), PL(3));
}

/* LOGOUT, MIS 8:38: octets 9-11 subscription MAN */
static void mobitex_decode_dteserv_logout(mobitex_t *mobitex, char *buf, int bufsize)
{
	snprintf(buf, bufsize, "SubMAN=%06X", mobitex_rx_man(mobitex, 0));
}

/* LOGOUTORD, MIS 8:40: octets 9-11 subscription MAN */
static void mobitex_decode_dteserv_logoutord(mobitex_t *mobitex, char *buf, int bufsize)
{
	snprintf(buf, bufsize, "SubMAN=%06X", mobitex_rx_man(mobitex, 0));
}

/* TIME, MIS 8:67: octets 9-11 time */
static void mobitex_decode_dteserv_time(mobitex_t *mobitex, char *buf, int bufsize)
{
	snprintf(buf, bufsize, "Time=%02X:%02X:%02X", PL(0), PL(1), PL(2));
}

/* MAN list: octet 9 count, then 3-byte MANs (GROUPLIST MIS 8:56: the Palm
 * takes up to 15; FLEXLIST MIS 8:60) */
static void mobitex_decode_man_list(mobitex_t *mobitex, const char *what, char *buf, int bufsize)
{
	int count = PL(0), i, pos;

	pos = snprintf(buf, bufsize, "%s=%d", what, count);
	for (i = 0; i < count && 1 + 3 * i + 3 <= PLEN && pos < bufsize - 12; i++)
		pos += snprintf(buf + pos, bufsize - pos, " MAN=%06X", mobitex_rx_man(mobitex, 1 + 3 * i));
}

static void mobitex_decode_dteserv_grouplist(mobitex_t *mobitex, char *buf, int bufsize)
{
	mobitex_decode_man_list(mobitex, "Groups", buf, bufsize);
}

/* ESNREQ, MIS 8:72: no type-dependent data */
static void mobitex_decode_dteserv_esnreq(mobitex_t *mobitex __attribute__((unused)), char *buf, int bufsize)
{
	snprintf(buf, bufsize, "(ESN requested)");
}

/* ESN INFO (0xD7), MIS 8:73: the coded ESN */
static void mobitex_decode_dteserv_esninfo(mobitex_t *mobitex, char *buf, int bufsize)
{
	mobitex_fmt_esn(mobitex, 0, buf, bufsize);
}

/* MODE (0xD8), MIS 8:75: octet 9 = mode (Palm: 0 normal, 1 battery saving) */
static void mobitex_decode_dteserv_mode(mobitex_t *mobitex, char *buf, int bufsize)
{
	snprintf(buf, bufsize, "Mode=%d (%s)", PL(0), PL(0) ? "battery saving" : "normal");
}

/* ROAMORD, MIS 8:53: no type-dependent data */
static void mobitex_decode_dteserv_roamord(mobitex_t *mobitex __attribute__((unused)), char *buf, int bufsize)
{
	snprintf(buf, bufsize, "(roaming order)");
}

/* FLEXREQ, MIS 8:58: no type-dependent data */
static void mobitex_decode_dteserv_flexreq(mobitex_t *mobitex __attribute__((unused)), char *buf, int bufsize)
{
	snprintf(buf, bufsize, "(flex list requested)");
}

static void mobitex_decode_dteserv_flexlist(mobitex_t *mobitex, char *buf, int bufsize)
{
	mobitex_decode_man_list(mobitex, "Subscriptions", buf, bufsize);
}

/* INFOREQ, MIS 8:62: no type-dependent data */
static void mobitex_decode_dteserv_inforeq(mobitex_t *mobitex __attribute__((unused)), char *buf, int bufsize)
{
	snprintf(buf, bufsize, "(info requested)");
}

/* INFO (0xD3), MIS 8:63: terminal information, as hex (the Palm's has MPAK
 * length 0x2C; fixed bytes) */
static void mobitex_decode_dteserv_info(mobitex_t *mobitex, char *buf, int bufsize)
{
	mobitex_fmt_hex(mobitex, 0, buf, bufsize);
}

/* AREALIST (0xD5), MIS 8:69. The Palm reads octets 9-12 and 13-16 as two
 * allowed-area bitmaps and octet 17 != 0 as "all areas allowed". */
static void mobitex_decode_dteserv_arealist(mobitex_t *mobitex, char *buf, int bufsize)
{
	snprintf(buf, bufsize, "Areas=%02X%02X%02X%02X/%02X%02X%02X%02X All=%d",
		 PL(0), PL(1), PL(2), PL(3), PL(4), PL(5), PL(6), PL(7), PL(8));
}

/* Dispatch DTESERV type-dependent decoding. Returns decoded text in buf. */
static void mobitex_decode_dteserv(mobitex_t *mobitex, uint8_t mpak_type, char *buf, int bufsize)
{
	switch (mpak_type) {
	case MPAK_DTE_BORN:       mobitex_decode_dteserv_born(mobitex, buf, bufsize); break;
	case MPAK_DTE_ACTIVE:     mobitex_decode_dteserv_active(mobitex, buf, bufsize); break;
	case MPAK_DTE_ROAM:       mobitex_decode_dteserv_roam(mobitex, buf, bufsize); break;
	case MPAK_DTE_LOGINREQ:   mobitex_decode_dteserv_loginreq(mobitex, buf, bufsize); break;
	case MPAK_DTE_LOGINGRA:   mobitex_decode_dteserv_logingra(mobitex, buf, bufsize); break;
	case MPAK_DTE_LOGINREF:   mobitex_decode_dteserv_loginref(mobitex, buf, bufsize); break;
	case MPAK_DTE_LOGOUT:     mobitex_decode_dteserv_logout(mobitex, buf, bufsize); break;
	case MPAK_DTE_LOGOUTORD:  mobitex_decode_dteserv_logoutord(mobitex, buf, bufsize); break;
	case MPAK_DTE_TIME:       mobitex_decode_dteserv_time(mobitex, buf, bufsize); break;
	case MPAK_DTE_GROUPLIST:  mobitex_decode_dteserv_grouplist(mobitex, buf, bufsize); break;
	case MPAK_DTE_ESNREQ:     mobitex_decode_dteserv_esnreq(mobitex, buf, bufsize); break;
	case MPAK_DTE_ESNINFO:    mobitex_decode_dteserv_esninfo(mobitex, buf, bufsize); break;
	case MPAK_DTE_MODE:       mobitex_decode_dteserv_mode(mobitex, buf, bufsize); break;
	case MPAK_DTE_ROAMORD:    mobitex_decode_dteserv_roamord(mobitex, buf, bufsize); break;
	case MPAK_DTE_FLEXREQ:    mobitex_decode_dteserv_flexreq(mobitex, buf, bufsize); break;
	case MPAK_DTE_FLEXLIST:   mobitex_decode_dteserv_flexlist(mobitex, buf, bufsize); break;
	case MPAK_DTE_INFOREQ:    mobitex_decode_dteserv_inforeq(mobitex, buf, bufsize); break;
	case MPAK_DTE_INFO:       mobitex_decode_dteserv_info(mobitex, buf, bufsize); break;
	case MPAK_DTE_AREALIST:   mobitex_decode_dteserv_arealist(mobitex, buf, bufsize); break;
	case MPAK_DTE_INACTIVE:
	case MPAK_DTE_DIE:
	case MPAK_DTE_LIVE:
	case MPAK_DTE_APPOPTS:
	case MPAK_DTE_LOWPOWER:
		/* These have no type-dependent data or are handled generically */
		buf[0] = '\0';
		break;
	default:
		snprintf(buf, bufsize, "(type %d)", mpak_type);
		break;
	}
}

/* Decode PSUBCOM (class 0) type-dependent component, MIS:
 * TEXT/DATA: octets 9-11 time, 12.. text/data; STATUS: 9-11 time, 12 code;
 * HPDATA: 9-11 time, 12 higher protocol id, 13.. data. A Palm VII sends its
 * IP as HPDATA to the gateway MAN 0x018AA0: time 0, HPID 5, then 08 00
 * (IPv4) and the datagram. Binary as hex. */
static void mobitex_decode_psubcom(mobitex_t *mobitex, uint8_t mpak_type, uint8_t extern_f, char *buf, int bufsize)
{
	char data[4096];
	int pos;

	pos = snprintf(buf, bufsize, "Time=%02X%02X%02X ", PL(0), PL(1), PL(2));
	if (extern_f) {
		mobitex_fmt_hex(mobitex, 3, data, sizeof(data));
		snprintf(buf + pos, bufsize - pos, "Data=%s", data);
		return;
	}
	switch (mpak_type) {
	case MPAK_PSUB_STATUS:
		snprintf(buf + pos, bufsize - pos, "StatusCode=%d", PL(3));
		break;
	case MPAK_PSUB_HPDATA:
		mobitex_fmt_hex(mobitex, 4, data, sizeof(data));
		snprintf(buf + pos, bufsize - pos, "HPID=%d Data(%d)=%s", PL(3), PLEN > 4 ? PLEN - 4 : 0, data);
		break;
	case MPAK_PSUB_TEXT:
		mobitex_assemble_message(mobitex);
		snprintf(buf + pos, bufsize - pos, "Text=\"%s\"", mobitex->rx_msg_buf);
		break;
	case MPAK_PSUB_DATA:
	default:
		mobitex_fmt_hex(mobitex, 3, data, sizeof(data));
		snprintf(buf + pos, bufsize - pos, "Data=%s", data);
		break;
	}
}

/* TEXT payload (from MPAK octet 12) into rx_msg_buf, non-printable as '.' */
static void mobitex_assemble_message(mobitex_t *mobitex)
{
	int i;

	mobitex->rx_msg_len = 0;
	for (i = 3; i < PLEN && mobitex->rx_msg_len < (int)sizeof(mobitex->rx_msg_buf) - 1; i++)
		mobitex->rx_msg_buf[mobitex->rx_msg_len++] = (PL(i) >= 0x20 && PL(i) < 0x7F) ? (char)PL(i) : '.';
	mobitex->rx_msg_buf[mobitex->rx_msg_len] = '\0';
}

/* Process MRM frame: parse MPAK header, decode type-dependent data, dispatch */
static void mobitex_rx_process_mrm(mobitex_t *mobitex)
{
	uint8_t block20[20];
	char base_id_str[5];
	char decoded_text[6000];
	char flags_str[64];
	char fec_note[32];
	int flags_pos;
	int k;

	/* Reconstruct 20-byte block from primary block data for MPAK parsing */
	for (k = 0; k < MOBITEX_DATA_BYTES; k++)
		block20[k] = (uint8_t)mobitex->rx_data_blocks[0][k];
	block20[18] = 0;
	block20[19] = 0;

	mobitex_parse_mpak_header(block20, &mobitex->mpak_header);

	/* LOWPOWER (MASC 5.3.24, extended battery saving protocol): byte 7 = 0xDF
	 * (class 3, type 31), byte 6 = SSS (bits 7-5: MODE/SKIPNUM, 111 = normal
	 * mobile mode) | TTTTT (bits 4-0: the subtype, the DTESERV type it stands
	 * for). The Palm sends it when FRI byte 0x11 or SVP1/SVP3 byte 17 is set.
	 * Decoded as that type. */
	if (mobitex->mpak_header.mpak_class == MPAK_CLASS_DTESERV && mobitex->mpak_header.mpak_type == 31) {
		uint8_t b6 = mobitex->rx_stream[12];
		LOGP_CHAN(DDSP, LOGL_INFO, "DTESERV LOWPOWER (0xDF): subtype %d, SSS (mode/SKIPNUM) %d.\n", b6 & 0x1F, b6 >> 5);
		mobitex->mpak_header.mpak_type = b6 & 0x1F;
		mobitex->mpak_header.traffic_state = 0;
		mobitex->mpak_header.reserve_f = mobitex->mpak_header.unknown_f = 0;
		mobitex->mpak_header.sendlist_f = mobitex->mpak_header.posack_f = mobitex->mpak_header.mailbox_f = 0;
	}

	/* Log MPAK common component with all MIS fields */
	LOGP_CHAN(DDSP, LOGL_INFO, "MRM: SenderMAN=%06X DestMAN=%06X Class=%d Type=%d "
		  "TrafficState=%s(%d) Flags=[%s%s%s%s%s] HPID=%d\n",
		  mobitex->mpak_header.sender_man,
		  mobitex->mpak_header.dest_man,
		  mobitex->mpak_header.mpak_class,
		  mobitex->mpak_header.mpak_type,
		  mobitex_traffic_state_name(mobitex->mpak_header.traffic_state),
		  mobitex->mpak_header.traffic_state,
		  mobitex->mpak_header.mailbox_f ? "MAILBOX " : "",
		  mobitex->mpak_header.posack_f ? "POSACK " : "",
		  mobitex->mpak_header.sendlist_f ? "SENDLIST " : "",
		  mobitex->mpak_header.unknown_f ? "UNKNOWN " : "",
		  mobitex->mpak_header.extern_f ? "EXTERN " : "",
		  mobitex->mpak_header.hpid);

	/* Build flags string for output */
	flags_pos = 0;
	flags_str[0] = '\0';
	if (mobitex->mpak_header.traffic_state != MPAK_TS_OK)
		flags_pos += snprintf(flags_str + flags_pos, sizeof(flags_str) - flags_pos,
				      " [%s]", mobitex_traffic_state_name(mobitex->mpak_header.traffic_state));
	if (mobitex->mpak_header.posack_f)
		flags_pos += snprintf(flags_str + flags_pos, sizeof(flags_str) - flags_pos, " [POSACK]");
	if (mobitex->mpak_header.mailbox_f)
		flags_pos += snprintf(flags_str + flags_pos, sizeof(flags_str) - flags_pos, " [MAILBOX]");
	if (mobitex->mpak_header.unknown_f)
		flags_pos += snprintf(flags_str + flags_pos, sizeof(flags_str) - flags_pos, " [UNKNOWN]");
	if (mobitex->mpak_header.extern_f)
		flags_pos += snprintf(flags_str + flags_pos, sizeof(flags_str) - flags_pos, " [EXTERN]");

	/* Decode type-dependent component based on packet class */
	decoded_text[0] = '\0';
	if (mobitex->mpak_header.mpak_class == MPAK_CLASS_DTESERV) {
		LOGP_CHAN(DDSP, LOGL_INFO, "DTESERV: %s (type %d)\n",
			  mobitex_dteserv_name(mobitex->mpak_header.mpak_type),
			  mobitex->mpak_header.mpak_type);
		mobitex_decode_dteserv(mobitex, mobitex->mpak_header.mpak_type,
				       decoded_text, sizeof(decoded_text));

		/* Base station response: grant every LOGINREQ unconditionally.
		 * Real networks check the password/HG; we accept all for now.
		 * The mobile sender_man is in mpak_header.sender_man (set by
		 * mobitex_parse_mpak_header above). */
		if (mobitex->tx && mobitex->mpak_header.mpak_type == MPAK_DTE_LOGINREQ) {
			LOGP_CHAN(DDSP, LOGL_NOTICE, "LOGINREQ from MAN=%06X -- sending LOGINGRA.\n",
				  mobitex->mpak_header.sender_man);
			mobitex_tx_logingra(mobitex, mobitex->mpak_header.sender_man);
		}
		/* MIS Dialogue 16.2: BORN -> LIVE + GROUPLIST.
		 * An unborn terminal sends BORN in lieu of ACTIVE.  The network
		 * must respond with LIVE then GROUPLIST so the modem enables its
		 * transmitter and begins normal operation.  ESN is in the BORN
		 * payload (decoded_text); we accept all ESNs unconditionally.
		 * ESNREQ (Dialogue 16.1) is a separate probe for already-active
		 * terminals and is NOT part of the BORN flow. */
		if (mobitex->tx && mobitex->mpak_header.mpak_type == MPAK_DTE_BORN) {
			LOGP_CHAN(DDSP, LOGL_NOTICE,
				  "BORN from MAN=%06X (%s) -- sending LIVE then GROUPLIST.\n",
				  mobitex->mpak_header.sender_man, decoded_text);
			mobitex_tx_live(mobitex, mobitex->mpak_header.sender_man);
			mobitex_tx_grouplist(mobitex, mobitex->mpak_header.sender_man);
		}
		/* MIS Dialogue 7.1: ACTIVE -- terminal announces presence (also
		 * its answer to an SVP5 poll). Like any frame from it, it made the
		 * mobile active again (link_heard: the mailbox goes out). */
		if (mobitex->mpak_header.mpak_type == MPAK_DTE_ACTIVE) {
			LOGP_CHAN(DDSP, LOGL_NOTICE,
				  "ACTIVE from MAN=%06X -- mobile is present.\n",
				  mobitex->mpak_header.sender_man);
		}
		/* MODE (MIS 8:75): octet 9 = 1 battery-saving, 0 normal; a
		 * battery-saving mobile sleeps between SVP6s and gets its
		 * traffic after an SVP6 that lists it (link.c) */
		if (mobitex->mpak_header.mpak_type == MPAK_DTE_MODE && !mobitex_is_mobile_mode(mobitex))
			link_mode(mobitex, mobitex->mpak_header.sender_man, PL(0));
		/* MIS Dialogue 8.1: INACTIVE -- terminal powering off.
		 * No response required; its traffic goes to the mailbox or back
		 * to the sender until it is heard again, and it is not polled
		 * with SVP5 (link.c). */
		if (mobitex->mpak_header.mpak_type == MPAK_DTE_INACTIVE) {
			LOGP_CHAN(DDSP, LOGL_NOTICE,
				  "INACTIVE from MAN=%06X -- mobile going offline.\n",
				  mobitex->mpak_header.sender_man);
			link_inactive(mobitex, mobitex->mpak_header.sender_man);
		}
		/* ROAM -- terminal roamed; update routing in real network.
		 * We log only. */
		if (mobitex->mpak_header.mpak_type == MPAK_DTE_ROAM) {
			LOGP_CHAN(DDSP, LOGL_NOTICE,
				  "ROAM from MAN=%06X -- mobile roaming.\n",
				  mobitex->mpak_header.sender_man);
		}
		/* ESNINFO -- response to a prior ESNREQ; log the ESN. */
		if (mobitex->mpak_header.mpak_type == MPAK_DTE_ESNINFO) {
			LOGP_CHAN(DDSP, LOGL_NOTICE,
				  "ESNINFO from MAN=%06X: %s\n",
				  mobitex->mpak_header.sender_man, decoded_text);
		}
	} else if (mobitex->mpak_header.mpak_class == MPAK_CLASS_PSUBCOM) {
		LOGP_CHAN(DDSP, LOGL_INFO, "PSUBCOM: %s (type %d)\n",
			  mobitex_psubcom_name(mobitex->mpak_header.mpak_type,
					       mobitex->mpak_header.extern_f),
			  mobitex->mpak_header.mpak_type);
		mobitex_decode_psubcom(mobitex, mobitex->mpak_header.mpak_type,
				       mobitex->mpak_header.extern_f,
				       decoded_text, sizeof(decoded_text));
		/* HPDATA to a gateway MAN (the Palm.Net proxy, the IP gateway, the
		 * activation MAN): to the local server (raw IP other than CTP: to the
		 * host's TUN device with --gateway-tun). Any PSUBCOM MPAK to a
		 * terminal gateway MAN (a BlackBerry's DATA): to the terminal
		 * gateway's server. Anything else (TEXT, DATA,
		 * STATUS, HPDATA to another MAN): switched to that subscriber; HPDATA
		 * to a MAN that is none: to the TUN device as IP; else returned to the
		 * sender (link_switch_mpak). */
		uint32_t dest = mobitex->mpak_header.dest_man;
		int hp = mobitex->mpak_header.mpak_type == MPAK_PSUB_HPDATA && !mobitex->mpak_header.extern_f;

		if (hp && dest == mobitex_gw_man())
			mobitex_gw_uplink(mobitex->mpak_header.sender_man, &PL(0), PLEN);
		else if (hp && dest == mobitex_gw_ip_man()) {
			if (!mobitex_gw_tun_raw(mobitex->mpak_header.sender_man, &PL(0), PLEN))
				mobitex_gw_uplink_ip(mobitex->mpak_header.sender_man, &PL(0), PLEN);
		}
		else if (hp && dest == mobitex_gw_act_man())
			mobitex_gw_uplink_hpdata(mobitex->mpak_header.sender_man, dest, &PL(0), PLEN);
		else if (mobitex_gw_is_term_man(dest) && !mobitex->mpak_header.extern_f)
			mobitex_gw_term_uplink(mobitex->mpak_header.sender_man, dest, mobitex->rx_stream[13],
					       &PL(0), PLEN);
		else if (!mobitex_is_mobile_mode(mobitex) && mobitex->rx_stream_len >= 6 + 8)
			link_switch_mpak(mobitex, mobitex->rx_stream + 6, mobitex->rx_stream_len - 6);
	} else {
		/* Class 1/2: the Palm drops these; show the payload */
		mobitex_fmt_hex(mobitex, 0, decoded_text, sizeof(decoded_text));
	}

	/* Append FEC correction note if errors were corrected */
	fec_note[0] = '\0';
	if (mobitex->rx_fec_errors_total > 0)
		snprintf(fec_note, sizeof(fec_note), " [FEC:%d]",
			 mobitex->rx_fec_errors_total);

	/* Build final message: class/type name + flags + decoded data + FEC note */
	{
		char final_msg[8192];
		const char *class_type_name;
		int pos = 0;

		if (mobitex->mpak_header.mpak_class == MPAK_CLASS_DTESERV)
			class_type_name = mobitex_dteserv_name(mobitex->mpak_header.mpak_type);
		else if (mobitex->mpak_header.mpak_class == MPAK_CLASS_PSUBCOM)
			class_type_name = mobitex_psubcom_name(mobitex->mpak_header.mpak_type,
							       mobitex->mpak_header.extern_f);
		else
			class_type_name = "UNKNOWN";

		pos = snprintf(final_msg, sizeof(final_msg), "%s", class_type_name);
		if (flags_str[0])
			pos += snprintf(final_msg + pos, sizeof(final_msg) - pos, "%s", flags_str);
		if (decoded_text[0])
			pos += snprintf(final_msg + pos, sizeof(final_msg) - pos, ": %s", decoded_text);
		if (fec_note[0])
			pos += snprintf(final_msg + pos, sizeof(final_msg) - pos, "%s", fec_note);

		/* Format Base ID as 4-char hex string (AreaID + BaseID) */
		snprintf(base_id_str, sizeof(base_id_str), "%02X%02X",
			 mobitex->frame_header.area_id, mobitex->frame_header.base_id);

		/* Dispatch to message receive handler */
		mobitex_msg_receive(CHAN, base_id_str,
				    mobitex->link_control.frame_id,
				    mobitex->mpak_header.dest_man,
				    mobitex->mpak_header.sender_man,
				    final_msg);
	}
}

/* Process SVP frame: parse sweep type and type-specific parameters.
 *
 * Byte layout as the Palm VII reads it, checked against the MIS and the
 * PA01 parameter specification.
 *
 * Primary block layout (all sweep types):
 *   bytes 0-5:  Link Control (MAN, FrameID=0x0F, SeqNum, BlkLen, BytesLast)
 *   byte 6:     Sweep type (0-6)
 *
 * SVP1/SVP3 (bytes 7-17, names after MobyMon):
 *   byte 7:  TXPOW           byte 13: SCAN_TIME (x100 ms)
 *   byte 8:  RSSI_PROC       byte 14: BAD_BASE
 *   byte 9:  RSSI_PERIOD     byte 15: GOOD_BASE (dBuV threshold)
 *   byte 10: TIME_TO_NEXT    byte 16: BETTER_BASE
 *   byte 11: MAX_REP         byte 17: != 0: short ACKs / 0xDF MPAKs
 *   byte 12: BASEST
 *   Block 2 (frame byte 0x12): channel list count, entries of 4 bytes from
 *   frame byte 0x16, channel = first 2 bytes (read only when every block
 *   is good, catalog 07 8.4).
 *
 * SVP2/SVP4 (channel order, acted on only by an activated Palm):
 *   byte 7: command, bytes 8-9: UPFREQ, bytes 10-11: DOFREQ
 *
 * SVP5 (re-activation poll, catalog 07 section 8): byte 7 = 1 one MAN at
 *   frame byte 0x12, else the number of list blocks (6 MANs each); bytes
 *   0xE-0x11 ADDRESSED (bit MAN mod 31). A listed mobile answers ACTIVE.
 *
 * SVP6 (battery-saving mode only):
 *   byte 7:  (osmocom: CYCLE_TIME)
 *   byte 8:  the cycle (osmocom: TIME_TO_NEXT)
 *   byte 9:  TRANSACTION_TIME x 250 ms
 *   byte 10, 11, 13 bits 7-4: (osmocom: EVAL_CURRENT, EVAL_OTHERS,
 *            DEEP_SLEEP_INHIBIT; meaning not known)
 *   byte 12: traffic-list blocks; bytes 0xE-0x11 ADDRESSED; list from 0x12
 */
static void mobitex_rx_process_svp(mobitex_t *mobitex)
{
	char base_id_str[5];
	char svp_text[1024];
	int pos;
	int blk, k, ch_num;
	double freq;
	uint8_t stype;

	/* Primary block byte 6 = sweep type */
	stype = (uint8_t)mobitex->rx_data_blocks[0][6];
	mobitex->sweep.type = stype;
	/* as the Palm reads it: more than one block and every block good
	 * (the bad-block bitmap; catalog 07 section 5) */
	mobitex->sweep.has_channel_list = (mobitex->link_control.block_length > 1 && !mobitex->rx_bad_blocks) ? 1 : 0;

	/* Format Base ID as 4-char hex string (AreaID + BaseID) */
	snprintf(base_id_str, sizeof(base_id_str), "%02X%02X",
		 mobitex->frame_header.area_id, mobitex->frame_header.base_id);

	pos = snprintf(svp_text, sizeof(svp_text), "SweepType=%d", stype);

	switch (stype) {
	case 1:
	case 3: {
		/* SVP1/SVP3: bytes 7-17 as the Palm VII takes them, names after
		 * MobyMon; the real
		 * RAM SVP1 is 00 01 05 09 03 00 05 09 09 05 00. */
		uint8_t time_to_next, basest, short_ack;
		mobitex->sweep.txpow        = (uint8_t)mobitex->rx_data_blocks[0][7];
		mobitex->sweep.rssi_proc    = (uint8_t)mobitex->rx_data_blocks[0][8];
		mobitex->sweep.rssi_period  = (uint8_t)mobitex->rx_data_blocks[0][9];
		time_to_next                = (uint8_t)mobitex->rx_data_blocks[0][10];
		mobitex->sweep.max_rep      = (uint8_t)mobitex->rx_data_blocks[0][11];
		basest                      = (uint8_t)mobitex->rx_data_blocks[0][12];
		mobitex->sweep.scan_time    = (uint8_t)mobitex->rx_data_blocks[0][13];
		mobitex->sweep.bad_base     = (uint8_t)mobitex->rx_data_blocks[0][14];
		mobitex->sweep.good_base    = (uint8_t)mobitex->rx_data_blocks[0][15];
		mobitex->sweep.better_base  = (uint8_t)mobitex->rx_data_blocks[0][16];
		short_ack                   = (uint8_t)mobitex->rx_data_blocks[0][17];

		LOGP_CHAN(DDSP, LOGL_INFO, "SVP%d: TxPow=%d RssiProc=%d RssiPeriod=%d TimeToNext=%d "
			  "MaxRep=%d BaseSt=%d ScanTime=%d BadBase=%d GoodBase=%d BetterBase=%d ShortAck=%d\n",
			  stype, mobitex->sweep.txpow, mobitex->sweep.rssi_proc, mobitex->sweep.rssi_period,
			  time_to_next, mobitex->sweep.max_rep, basest, mobitex->sweep.scan_time,
			  mobitex->sweep.bad_base, mobitex->sweep.good_base, mobitex->sweep.better_base,
			  short_ack);

		pos += snprintf(svp_text + pos, sizeof(svp_text) - pos,
				" TxPow=%d RssiProc=%d RssiPeriod=%d TimeToNext=%d MaxRep=%d BaseSt=%d "
				"ScanTime=%d BadBase=%d GoodBase=%d BetterBase=%d ShortAck=%d",
				mobitex->sweep.txpow, mobitex->sweep.rssi_proc, mobitex->sweep.rssi_period,
				time_to_next, mobitex->sweep.max_rep, basest, mobitex->sweep.scan_time,
				mobitex->sweep.bad_base, mobitex->sweep.good_base, mobitex->sweep.better_base,
				short_ack);
		break;
	}

	case 2:
	case 4: {
		/* SVP2/SVP4: channel order. Byte 7 command (Palm VII: 1 go to the
		 * channel, 3 back to the normal channel, 4 set, 5 clear), bytes
		 * 8-9 UPFREQ (not read by the Palm), bytes 10-11 DOFREQ. */
		uint8_t command = (uint8_t)mobitex->rx_data_blocks[0][7];
		uint16_t up = ((uint8_t)mobitex->rx_data_blocks[0][8] << 8)
			    | (uint8_t)mobitex->rx_data_blocks[0][9];
		uint16_t channel = ((uint8_t)mobitex->rx_data_blocks[0][10] << 8)
				 | (uint8_t)mobitex->rx_data_blocks[0][11];

		mobitex->sweep.upfreq = up;
		mobitex->sweep.dofreq = channel;
		freq = mobitex_fbi_to_freq(mobitex->tx_fbi, channel);
		LOGP_CHAN(DDSP, LOGL_INFO, "SVP%d: Command=%d UPFREQ=%d DOFREQ=%d (%.4f MHz)\n",
			  stype, command, up, channel, freq);
		pos += snprintf(svp_text + pos, sizeof(svp_text) - pos,
				" Command=%d UPFREQ=%d DOFREQ=%d (%.4fMHz)", command, up, channel, freq);
		break;
	}

	case 6:
		/* SVP6: battery-saving parameters (PA07 command) */
		mobitex->sweep.cycle_time        = (uint8_t)mobitex->rx_data_blocks[0][7];
		mobitex->sweep.time_to_next      = (uint8_t)mobitex->rx_data_blocks[0][8];
		mobitex->sweep.transaction_time  = (uint8_t)mobitex->rx_data_blocks[0][9];
		mobitex->sweep.eval_current      = (uint8_t)mobitex->rx_data_blocks[0][10];
		mobitex->sweep.eval_others       = (uint8_t)mobitex->rx_data_blocks[0][11];
		mobitex->sweep.deep_sleep_inhibit = ((uint8_t)mobitex->rx_data_blocks[0][13]) >> 4;

		LOGP_CHAN(DDSP, LOGL_INFO, "SVP6: CycleTime=%d TimeToNext=%d TransactionTime=%d "
			  "EvalCurrent=%d EvalOthers=%d DeepSleepInhibit=%d\n",
			  mobitex->sweep.cycle_time, mobitex->sweep.time_to_next,
			  mobitex->sweep.transaction_time, mobitex->sweep.eval_current,
			  mobitex->sweep.eval_others, mobitex->sweep.deep_sleep_inhibit);

		pos += snprintf(svp_text + pos, sizeof(svp_text) - pos,
				" CycleTime=%d TimeToNext=%d TransactionTime=%d "
				"EvalCurrent=%d EvalOthers=%d DeepSleepInhibit=%d",
				mobitex->sweep.cycle_time, mobitex->sweep.time_to_next,
				mobitex->sweep.transaction_time, mobitex->sweep.eval_current,
				mobitex->sweep.eval_others, mobitex->sweep.deep_sleep_inhibit);
		break;

	case 5:
		/* SVP5: re-activation poll (MAN list not decoded) */
		LOGP_CHAN(DDSP, LOGL_INFO, "SVP5: (re-activation poll)\n");
		break;

	default:
		LOGP_CHAN(DDSP, LOGL_INFO, "SVP: SweepType=%d (unknown)\n", stype);
		break;
	}

	/* The channel list, as the Palm reads it (catalog 07 section 5):
	 * count at stream byte 0x12 (block 1 byte 0, at most
	 * 0x1F), entries of 4 bytes from stream byte 0x16, the channel in the
	 * first 2 (big endian); entry 0 is the current channel. The other two
	 * bytes of an entry, and stream bytes 0x13-0x15, are not read. */
	if (mobitex->sweep.has_channel_list && (stype == 1 || stype == 3)) {
		int count = mobitex->rx_stream[0x12] & 0xFF, i;

		if (count > 0x1F)
			count = 0x1F;
		pos += snprintf(svp_text + pos, sizeof(svp_text) - pos, " Channels=%d", count);
		/* an SVP's byte 4 is priority/mask, not bytes-in-last-block:
		 * its length is its blocks (rx_stream holds them all) */
		int len = MOBITEX_DATA_BYTES * mobitex->link_control.block_length;

		for (i = 0; i < count && 0x16 + 4 * i + 1 < len; i++) {
			ch_num = (mobitex->rx_stream[0x16 + 4 * i] << 8) | mobitex->rx_stream[0x17 + 4 * i];
			freq = mobitex_fbi_to_freq(mobitex->tx_fbi, ch_num);
			if (freq > 0)
				pos += snprintf(svp_text + pos, sizeof(svp_text) - pos,
						" %sCh%d=%.4fMHz", i ? "" : "current ", ch_num, freq);
			else
				pos += snprintf(svp_text + pos, sizeof(svp_text) - pos,
						" %sCh%d=FBI?%d", i ? "" : "current ", ch_num, mobitex->tx_fbi);
			if (pos >= (int)sizeof(svp_text) - 1)
				break;
		}
	}
	(void)blk;
	(void)k;

	mobitex_msg_receive(CHAN, base_id_str,
			    mobitex->link_control.frame_id,
			    mobitex->link_control.man,
			    0, svp_text);           /* downlink sweep: the MAN is the addressee (000000) */
}

/* ---- Channel Access (Slotted Aloha) ---- */

/* Return 1 if this instance is configured as a mobile (bitsync == 0x3333) */
int mobitex_is_mobile_mode(mobitex_t *mobitex)
{
	return (mobitex->bitsync == MOBITEX_BITSYNC_MOBILE) ? 1 : 0;
}

/* Build and transmit an access request frame (ABD or ABL).
 * Mobile-originated: uses MOBITEX_BITSYNC_MOBILE (0x3333) for bitsync.
 * frame_type must be MOBITEX_FT_ABD (0x06) or MOBITEX_FT_ABL (0x08). */
static void mobitex_tx_access_request(mobitex_t *mobitex, uint8_t frame_type)
{
	uint8_t bits[500]; /* preamble(128) + framesync(16) + header(24) + block(240) */
	uint8_t block_bits[MOBITEX_BLOCK_BITS];
	uint8_t block20[20];
	uint8_t data18[MOBITEX_DATA_BYTES];
	mobitex_frame_header_t hdr;
	mobitex_link_control_t lc;
	int pos, i, nsamples;
	uint16_t sync_word;
	int frsync_idx;
	uint32_t dest_man = 0;

	/* As a Palm VII sends it: bytes 0-2 its own
	 * MAN, byte 4 the number of blocks it wants to send, byte 6 the attempt
	 * counter (0 = first try). */
	int blocks = 1;
	if (mobitex->msg_list) {
		dest_man = mobitex->msg_list->sender_man;
		blocks = (6 + 8 + mobitex->msg_list->data_length + MOBITEX_DATA_BYTES - 1) / MOBITEX_DATA_BYTES;
	}

	/* Bitsync preamble (MOBITEX_TX_PREAMBLE_REPS) */
	pos = mobitex_emit_preamble(mobitex, bits);

	/* Framesync */
	frsync_idx = mobitex->frsync_index;
	if (frsync_idx < 0 || frsync_idx >= 18)
		frsync_idx = 1; /* default: index 1 = 0xB433 (US RAM Mobile Data) */
	sync_word = mobitex_frsyncs[frsync_idx];
	for (i = 15; i >= 0; i--)
		bits[pos++] = (sync_word >> i) & 1;

	/* Frame header */
	memset(&hdr, 0, sizeof(hdr));
	hdr.base_id = mobitex->tx_base_id;
	hdr.area_id = mobitex->tx_area_id;
	hdr.cflags = 0; /* data block follows */
	mobitex_encode_header(&hdr, bits + pos);
	pos += MOBITEX_HEADER_BITS;

	/* Primary data block with Link Control */
	memset(block20, 0, sizeof(block20));
	memset(&lc, 0, sizeof(lc));
	lc.man = dest_man;
	lc.frame_id = frame_type;
	lc.block_length = 1;
	mobitex_build_link_control(&lc, block20);
	block20[4] = blocks;
	block20[6] = mobitex->tx_access_retries;

	memcpy(data18, block20, MOBITEX_DATA_BYTES);
	mobitex_scrambler_reset(&mobitex->scrambler_tx_sr);
	mobitex_encode_block(mobitex, data18, block_bits);
	memcpy(bits + pos, block_bits, MOBITEX_BLOCK_BITS);
	pos += MOBITEX_BLOCK_BITS;

	/* Modulate and push to TX buffer */
	nsamples = fsk_encode_bits(mobitex, bits, pos);
	mobitex->fsk_tx_buffer_length = nsamples;
	mobitex->fsk_tx_buffer_pos = 0;

	LOGP_CHAN(DDSP, LOGL_INFO, "TX Access Request: %s (0x%02X) MAN=%06X %d blocks attempt %d, %d bits, %d samples.\n",
		  mobitex_frametype_name(frame_type), frame_type, dest_man, blocks, mobitex->tx_access_retries, pos, nsamples);
}

/* Handle received access grant (ATD/ATL): dequeue pending message and transmit it. */
static void mobitex_rx_access_grant(mobitex_t *mobitex)
{
	mobitex_msg_t *msg;

	/* Clear retry state — access was granted */
	mobitex->tx_access_retries = 0;
	mobitex->tx_access_backoff = 0.0;

	/* Dequeue the first pending message */
	msg = mobitex->msg_list;
	if (!msg) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Access grant received but no pending message.\n");
		return;
	}

	LOGP_CHAN(DDSP, LOGL_INFO, "Access granted, transmitting queued message (DestMAN=%06X).\n",
		  msg->dest_man);

	/* Transmit the message frame */
	mobitex_tx_frame(mobitex, msg);

	/* Remove from queue and free */
	mobitex->msg_list = msg->next;
	free(msg);
}

/* Handle received channel change (BKD/BKT): extract target TX/RX frequency pair. */
static void mobitex_rx_channel_change(mobitex_t *mobitex)
{
	/* BKD as the Palm VII reads it (catalog 07 section 3): bytes 6-7 a
	 * flags word; bit 3: the uplink channel in bytes 8-9, the downlink 3120
	 * channels above; bit 4: the downlink channel in bytes 0xA-0xB, the
	 * uplink 3120 below; byte 0xC how long to stay (x 100 ticks). The Palm
	 * goes to that channel ("go to this access channel" [inf]). */
	const int *b = mobitex->rx_data_blocks[0];
	uint16_t flags = ((uint8_t)b[6] << 8) | (uint8_t)b[7];
	int up = -1, down = -1, fbi = mobitex->tx_fbi;  /* the band of --fbi: no frame carries it */

	if (flags & 0x0008) {
		up = ((uint8_t)b[8] << 8) | (uint8_t)b[9];
		down = up + 3120;
	} else if (flags & 0x0010) {
		down = ((uint8_t)b[10] << 8) | (uint8_t)b[11];
		up = down - 3120;
	}
	if (down < 0) {
		LOGP_CHAN(DDSP, LOGL_INFO, "Channel change order: flags 0x%04X name no channel.\n", flags);
		return;
	}
	LOGP_CHAN(DDSP, LOGL_INFO, "Channel change order: uplink ch %d (%.4f MHz), downlink ch %d (%.4f MHz), "
		  "for %d x 100 ticks (flags 0x%04X, FBI %d)\n", up, mobitex_fbi_to_freq(fbi, up), down,
		  mobitex_fbi_to_freq(fbi, down), (uint8_t)b[12], flags, fbi);
	/* osmocom does not retune: the order is shown, not followed */
}

/* A complete, good MRM: deliver it unless it is a repeat, and ACK it. */
static void mobitex_rx_mrm_complete(mobitex_t *mobitex)
{
	if (link_rx_seq_new(mobitex, mobitex->link_control.man, mobitex->link_control.seq_num,
			    mobitex->rx_stream, mobitex->rx_stream_len))
		mobitex_rx_process_mrm(mobitex);
	else
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MRM from MAN=%06X seq=%d again: ACKed again, not delivered twice.\n",
			  mobitex->link_control.man, mobitex->link_control.seq_num);
	/* Base station mode: ACK the received MRM using its seq_num.
	 * The Palm VII accepts an ACK only with the seq of its MRM;
	 * its uplink link control carries
	 * its own MAN in bytes 0-2, which is where the ACK goes. */
	if (mobitex->tx && !mobitex_is_mobile_mode(mobitex))
		link_ack(mobitex, mobitex->link_control.man, mobitex->link_control.seq_num);
}

/* Process a complete received frame. Called from dsp.c when all blocks are received. */
/* An <SBF_ACK>, the short ACK of the extended battery saving protocol
 * (MASC 7.2.7; layout 14 A.4, for the Palm inferred):
 * MAN, 0x20 | seq. A mobile sends it only while REVISION INFO is not 0,
 * which this base never sends; decoded so a mobile that sends one anyway
 * is seen. Sent once or twice: a second copy is dropped (MASC 7.2.6). */
void mobitex_rx_sbf_ack(mobitex_t *mobitex, const uint8_t data[4])
{
	uint32_t man = (uint32_t)data[0] << 16 | data[1] << 8 | data[2];
	uint8_t seq = data[3] & 0x0F;

	if ((data[3] & 0xF0) != 0x20) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Short uplink block from MAN=%06X, byte 3 0x%02X: not an SBF_ACK, dropped.\n",
			  man, data[3]);
		return;
	}
	if (man == mobitex->sbf_man && seq == mobitex->sbf_seq && mobitex->link_now - mobitex->sbf_time < 0.5) {
		LOGP_CHAN(DDSP, LOGL_INFO, "SBF_ACK(seq=%d) from MAN=%06X again (second copy).\n", seq, man);
		return;
	}
	mobitex->sbf_man = man;
	mobitex->sbf_seq = seq;
	mobitex->sbf_time = mobitex->link_now;
	LOGP_CHAN(DDSP, LOGL_NOTICE, "SBF_ACK(seq=%d) from MAN=%06X (short ACK, extended battery saving).\n", seq, man);
	if (!man)
		return;
	link_heard(mobitex, man);
	if (mobitex->tx)
		link_rx_answer(mobitex, MOBITEX_FT_ACK, man, seq, 0);
}

void mobitex_rx_frame_complete(mobitex_t *mobitex)
{
	uint8_t frame_id = mobitex->link_control.frame_id;
	const char *ftname = mobitex_frametype_name(frame_id);
	char base_id_str[5];

	mobitex_rx_build_stream(mobitex);

	/* Format Base ID as 4-char hex string (AreaID + BaseID) */
	snprintf(base_id_str, sizeof(base_id_str), "%02X%02X",
		 mobitex->frame_header.area_id, mobitex->frame_header.base_id);

	LOGP_CHAN(DDSP, LOGL_INFO, "RX Frame: %s (0x%02X) BaseID=%s NetID=%d CFlags=%d BlkLen=%d BytesLast=%d FEC=%d\n",
		  ftname, frame_id,
		  base_id_str,
		  mobitex->rx_frsync_index,
		  mobitex->frame_header.cflags,
		  mobitex->link_control.block_length,
		  mobitex->link_control.bytes_last,
		  mobitex->rx_fec_errors_total);

	/* Without its primary block a frame says nothing: not whose, not what
	 * (the Palm drops such frames too). */
	if (mobitex->rx_bad_blocks & 1) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Frame with a bad primary block, dropped.\n");
		return;
	}

	/* uplink: the link control carries the sending mobile's MAN */
	if (!mobitex_is_mobile_mode(mobitex) && mobitex->link_control.man)
		link_heard(mobitex, mobitex->link_control.man);

	switch (frame_id) {
	case MOBITEX_FT_MRM:
		if (!mobitex_is_mobile_mode(mobitex))
			link_rx_mrm(mobitex, mobitex->link_control.man, !mobitex->rx_bad_blocks);
		/* Blocks failed: in base mode hold the MRM and ask for them
		 * (REB, selective ARQ); an ACK would have the Palm drop a message
		 * we never got. */
		if (mobitex->rx_bad_blocks) {
			LOGP_CHAN(DDSP, LOGL_NOTICE, "MRM from MAN=%06X seq=%d: bad blocks 0x%08X, held for repair.\n",
				  mobitex->link_control.man, mobitex->link_control.seq_num,
				  mobitex->rx_bad_blocks);
			if (mobitex->tx && !mobitex_is_mobile_mode(mobitex))
				link_rx_mrm_bad(mobitex, mobitex->link_control.man, mobitex->link_control.seq_num,
						mobitex->link_control.block_length, mobitex->link_control.bytes_last,
						(const int (*)[20])mobitex->rx_data_blocks, mobitex->rx_bad_blocks);
			break;
		}
		mobitex_rx_mrm_complete(mobitex);
		break;
	case MOBITEX_FT_RES:
		/* the repeated blocks of an MRM we sent a REB for */
		if (mobitex->tx && !mobitex_is_mobile_mode(mobitex)) {
			uint8_t seq;
			int blocks, bytes_last;
			static int merged[MOBITEX_MAX_BLOCKS][20];

			link_rx_mrm(mobitex, mobitex->link_control.man, 0);
			if (link_rx_res(mobitex, mobitex->link_control.man, mobitex->link_control.block_length,
					(const int (*)[20])mobitex->rx_data_blocks, mobitex->rx_bad_blocks,
					&seq, &blocks, &bytes_last, merged)) {
				memcpy(mobitex->rx_data_blocks, merged, sizeof(merged));
				mobitex->rx_block_number = blocks;
				mobitex->link_control.frame_id = MOBITEX_FT_MRM;
				mobitex->link_control.seq_num = seq;
				mobitex->link_control.block_length = blocks;
				mobitex->link_control.bytes_last = bytes_last;
				mobitex_rx_build_stream(mobitex);
				mobitex_rx_mrm_complete(mobitex);
			}
		}
		break;
	case MOBITEX_FT_SVP:
		mobitex_rx_process_svp(mobitex);
		break;
	case MOBITEX_FT_ABD:
	case MOBITEX_FT_ABL:
		/* Palm ABD: bytes 0-2 its own MAN, byte 4
		 * the number of blocks it wants to send (<= 32), byte 6 its
		 * attempt counter (0 = first try). */
		LOGP_CHAN(DDSP, LOGL_INFO, "Access request %s (0x%02X): from MAN=%06X, %d blocks requested, attempt %d\n",
			  ftname, frame_id, mobitex->link_control.man,
			  mobitex->rx_stream[4], mobitex->rx_stream[6]);
		mobitex_msg_receive(CHAN, base_id_str, frame_id,
				    mobitex->link_control.man, !mobitex_is_mobile_mode(mobitex), "");
		/* Base station mode: the request waits for its turn on the
		 * uplink (link.c: one grant at a time); ABL (the alarm access
		 * request) gets an ATL, its byte 4 taken as the blocks as for
		 * ABD [inf] */
		if (mobitex->tx && !mobitex_is_mobile_mode(mobitex))
			link_rx_access_request(mobitex, mobitex->link_control.man, mobitex->rx_stream[4],
					       frame_id == MOBITEX_FT_ABD ? MOBITEX_FT_ATD : MOBITEX_FT_ATL);
		break;
	case MOBITEX_FT_ACK:
	case MOBITEX_FT_NACK:
	case MOBITEX_FT_REB:
		/* a mobile's answer to one of our MRMs: bytes 0-2 its MAN, byte 4
		 * the seq of our MRM */
		if (mobitex->tx && !mobitex_is_mobile_mode(mobitex))
			link_rx_answer(mobitex, frame_id, mobitex->link_control.man,
				       mobitex->link_control.seq_num,
				       (uint32_t)mobitex->rx_stream[6] << 24 | mobitex->rx_stream[7] << 16
				       | mobitex->rx_stream[8] << 8 | mobitex->rx_stream[9]);
		/* fall through */
	case MOBITEX_FT_FRI:
	case MOBITEX_FT_TST:
	case MOBITEX_FT_AKT:
	case MOBITEX_FT_NAT:    /* voice frames (14 part B): shown only */
	case MOBITEX_FT_BBT:
		LOGP_CHAN(DDSP, LOGL_INFO, "Frame type %s (0x%02X): MAN=%06X\n",
			  ftname, frame_id, mobitex->link_control.man);
		mobitex_msg_receive(CHAN, base_id_str, frame_id,
				    mobitex->link_control.man, !mobitex_is_mobile_mode(mobitex), "");
		break;
	case MOBITEX_FT_ATD:
	case MOBITEX_FT_ATL:
		LOGP_CHAN(DDSP, LOGL_INFO, "Access grant %s (0x%02X): MAN=%06X\n",
			  ftname, frame_id, mobitex->link_control.man);
		mobitex_msg_receive(CHAN, base_id_str, frame_id,
				    mobitex->link_control.man, !mobitex_is_mobile_mode(mobitex), "");
		if (mobitex_is_mobile_mode(mobitex))
			mobitex_rx_access_grant(mobitex);
		break;
	case MOBITEX_FT_ABT:
	case MOBITEX_FT_ATT:
	case MOBITEX_FT_BKT:
		/* voice / line connection (original 1200 baud Mobitex, deprecated;
		 * no source gives their layouts or procedure, 14 part B): shown,
		 * never answered; this base announces MAX_SPEECH 0 */
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Frame type %s (0x%02X): MAN=%06X: voice / line connection, not supported, "
			  "not answered.\n", ftname, frame_id, mobitex->link_control.man);
		mobitex_msg_receive(CHAN, base_id_str, frame_id,
				    mobitex->link_control.man, !mobitex_is_mobile_mode(mobitex), "");
		break;
	case MOBITEX_FT_BKD:
		LOGP_CHAN(DDSP, LOGL_INFO, "Channel change %s (0x%02X): MAN=%06X\n",
			  ftname, frame_id, mobitex->link_control.man);
		mobitex_msg_receive(CHAN, base_id_str, frame_id,
				    mobitex->link_control.man, !mobitex_is_mobile_mode(mobitex), "");
		mobitex_rx_channel_change(mobitex);
		break;
	default:
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Unknown frame type 0x%02X\n", frame_id);
		break;
	}
}

/* Number of bitsync repetitions for TX preamble.
 * The Mobitex frame header is 56 bits total: 16 bitsync + 16 framesync + 24 control.
 * Real base stations transmit ROSI frames continuously back-to-back, so the
 * receiver's bit clock is always locked from the preceding frame's data.
 * We use 1 repetition (16 bits) which matches the spec exactly — the continuous
 * stream of filler frames keeps the clock locked between data-carrying frames. */
#define MOBITEX_TX_PREAMBLE_REPS  1

/* Emit bitsync preamble into bit buffer. Returns number of bits written. */
static int mobitex_emit_preamble(mobitex_t *mobitex, uint8_t *bits)
{
	int pos = 0, rep, i;
	uint16_t sync_word = mobitex->bitsync;

	for (rep = 0; rep < MOBITEX_TX_PREAMBLE_REPS; rep++) {
		for (i = 15; i >= 0; i--)
			bits[pos++] = (sync_word >> i) & 1;
	}
	return pos;
}

/* Build and transmit a Silence signal frame (CFlags=2).
 * Sent during the free-cycle window after FRI. CFlags=2 keeps mobile
 * clock locked and signals the uplink access window is open.
 * Real captures (MOBITEX_II_868828_48k.wav) show cflags=2 frames
 * repeating every frame duration (~400ms window) between FRI pairs. */
static void mobitex_tx_silence(mobitex_t *mobitex)
{
	uint8_t bits[64];
	mobitex_frame_header_t hdr;
	int pos, i, nsamples;
	uint16_t sync_word;
	int frsync_idx;

	pos = mobitex_emit_preamble(mobitex, bits);

	frsync_idx = mobitex->frsync_index;
	if (frsync_idx < 0 || frsync_idx >= 18)
		frsync_idx = 1;
	sync_word = mobitex_frsyncs[frsync_idx];
	for (i = 15; i >= 0; i--)
		bits[pos++] = (sync_word >> i) & 1;

	memset(&hdr, 0, sizeof(hdr));
	hdr.base_id = mobitex->tx_base_id;
	hdr.area_id = mobitex->tx_area_id;
	hdr.cflags  = 2;
	mobitex_encode_header(&hdr, bits + pos);
	pos += MOBITEX_HEADER_BITS;

	nsamples = fsk_encode_bits(mobitex, bits, pos);
	mobitex->fsk_tx_buffer_length = nsamples;
	mobitex->fsk_tx_buffer_pos    = 0;
}

/* Generate a header-only ROSI filler frame into the TX buffer.
 * Real Mobitex base stations transmit continuously — between data-carrying
 * SVP/FRI/MRM frames, they send header-only frames (CFlags != 0) to keep
 * the mobile's bit clock locked via the bitsync pattern.
 * Without these fillers, the modem sees unmodulated carrier (no transitions)
 * and loses clock sync, causing "No Coverage" on the mobile. */
void mobitex_tx_filler(mobitex_t *mobitex)
{
	uint8_t bits[64]; /* bitsync(16) + framesync(16) + header(24) = 56 bits */
	mobitex_frame_header_t hdr;
	int pos, i, nsamples;
	uint16_t sync_word;
	int frsync_idx;

	/* Bitsync preamble */
	pos = mobitex_emit_preamble(mobitex, bits);

	/* Framesync */
	frsync_idx = mobitex->frsync_index;
	if (frsync_idx < 0 || frsync_idx >= 18)
		frsync_idx = 1; /* default: index 1 = 0xB433 (US RAM Mobile Data) */
	sync_word = mobitex_frsyncs[frsync_idx];
	for (i = 15; i >= 0; i--)
		bits[pos++] = (sync_word >> i) & 1;

	/* Header with CFlags != 0 — signals no data blocks follow.
	 * CFlags = 2, as the real base sends (MOBITEX_II_868828_48k.wav):
	 * bit 1 is the roam flag the Palm counts before it accepts a channel
	 * (a Palm VII needs >= 2 of them).
	 * Bit 0 must stay clear: on the Palm VII and VIIx a header with CFlags
	 * bit 0 cancels the free cycle, so the mobile never gets its uplink
	 * slot. The old 0x0F fillers
	 * kept the Palm from ever transmitting. */
	memset(&hdr, 0, sizeof(hdr));
	hdr.base_id = mobitex->tx_base_id;
	hdr.area_id = mobitex->tx_area_id;
	hdr.cflags = 2;
	mobitex_encode_header(&hdr, bits + pos);
	pos += MOBITEX_HEADER_BITS;

	/* Modulate — preserve phase continuity from previous frame */
	nsamples = fsk_encode_bits(mobitex, bits, pos);
	mobitex->fsk_tx_buffer_length = nsamples;
	mobitex->fsk_tx_buffer_pos = 0;
}

/* Build and transmit an SVP (sweep) frame.
 * svp_type == 0: header-only SVP (CFlags != 0, no data blocks)
 * svp_type 1/3: link + roaming parameters (+ channel list block on SVP3)
 * svp_type 2/4: channel order (UPFREQ/DOFREQ)
 * svp_type 5:   re-activation poll of one MAN (tx_svp5_man)
 * svp_type 6:   battery-saving parameters (PA07 command), no traffic list
 *
 * Byte layout as the Palm reads it (mobitex.h). */
static void mobitex_tx_svp(mobitex_t *mobitex)
{
	static uint8_t bits[200 + (1 + MOBITEX_SVP6_LIST_BLOCKS) * MOBITEX_BLOCK_BITS]; /* preamble + framesync + header + blocks */
	uint8_t block_bits[MOBITEX_BLOCK_BITS];
	mobitex_frame_header_t hdr;
	int pos, i, nsamples;
	uint16_t sync_word;
	int frsync_idx;

	/* Bitsync preamble (MOBITEX_TX_PREAMBLE_REPS) */
	pos = mobitex_emit_preamble(mobitex, bits);

	/* Framesync: 16 bits MSB first */
	frsync_idx = mobitex->frsync_index;
	if (frsync_idx < 0 || frsync_idx >= 18)
		frsync_idx = 1; /* default: index 1 = 0xB433 (US RAM Mobile Data) */
	sync_word = mobitex_frsyncs[frsync_idx];
	for (i = 15; i >= 0; i--)
		bits[pos++] = (sync_word >> i) & 1;

	/* Frame header: 24 bits */
	memset(&hdr, 0, sizeof(hdr));
	hdr.base_id = mobitex->tx_base_id;
	hdr.area_id = mobitex->tx_area_id;

	if (mobitex->tx_svp_type == 0) {
		/* Header-only SVP: CFlags != 0 means no data blocks follow.
		 * 2 (roam flag), not 0x0F: bit 0 would cancel the free cycle
		 * (see mobitex_tx_filler). */
		hdr.cflags = 2;
		mobitex_encode_header(&hdr, bits + pos);
		pos += MOBITEX_HEADER_BITS;
	} else {
		/* Full SVP with data block: CFlags == 0 means data blocks follow */
		uint8_t block20[20];
		uint8_t data18[MOBITEX_DATA_BYTES];
		mobitex_link_control_t lc;

		hdr.cflags = 0;
		mobitex_encode_header(&hdr, bits + pos);
		pos += MOBITEX_HEADER_BITS;

		/* Build primary data block */
		memset(block20, 0, sizeof(block20));

		/* Link Control: MAN 000000, byte 3 = 0x0F (SVP; bit 5 clear),
		 * byte 4 = 0x18 as in real base station captures: for an SVP byte
		 * 4 is priority (bits 7-5, 0) / mask (bits 4-0, 24 = all mobiles),
		 * which every SVP must pass. Coded through the
		 * helper as seq 8 | bytes_last 1 << 4; any other bytes_last would
		 * change the mask and the Palm would drop the SVP. */
		memset(&lc, 0, sizeof(lc));
		lc.man = 0; /* SVP is broadcast — real RAM captures show MAN=000000 */
		lc.frame_id = MOBITEX_FT_SVP;
		lc.seq_num = 8;
		lc.block_length = 1;
		lc.bytes_last = 1;
		mobitex_build_link_control(&lc, block20);

		/* Byte 6: sweep type */
		block20[6] = mobitex->tx_svp_type;

		/* Fill type-specific parameters */
		switch (mobitex->tx_svp_type) {
		case 1:
		case 3:
			/* SVP1/SVP3: roaming + link parameters.
			 * Byte order verified against MobyMon live-capture decoder
			 * (mobymon.cpp moby::svp(), bit offsets 84-199) and the Palm
			 * VII:
			 *   byte 7:  TXPOW        (dB, TX power reduction)
			 *   byte 8:  RSSI_PROC    (1 = Continuous, 0 = Frame; real 1)
			 *   byte 9:  RSSI_PERIOD  (× 20 ms)
			 *   byte 10: TIME_TO_NEXT (also set by SVP6 byte 8)
			 *   byte 11: MAX_REP      (the mobile's MRM/ABD attempts)
			 *   byte 12: BASEST       (meaning not identified)
			 *   byte 13: SCAN_TIME    (× 100 ms)
			 *   byte 14: BAD_BASE     (dBµV minimum usable)
			 *   byte 15: GOOD_BASE    (dBµV acceptable threshold)
			 *   byte 16: BETTER_BASE  (dB roaming margin)
			 *   byte 17: REVISION INFO, != 0 asks for short ACKs (<SBF_ACK>) and
			 *            0xDF (LOWPOWER) MPAKs (--revision-info, default 0) */
			block20[7]  = mobitex->tx_txpow;
			block20[8]  = mobitex->tx_rssi_proc ? 0x01 : 0x00; /* bit0 = RSSI_PROC, per real RAM captures byte8=0x01 */
			block20[9]  = mobitex->tx_rssi_period;
			block20[10] = 9; /* TIME_TO_NEXT=9, matching real RAM captures */
			block20[11] = mobitex->tx_max_rep;
			block20[12] = 0; /* BASEST: 0 = no quality threshold */
			block20[13] = mobitex->tx_scan_time;
			block20[14] = mobitex->tx_bad_base;
			block20[15] = mobitex->tx_good_base;
			block20[16] = mobitex->tx_better_base;
			block20[17] = mobitex->tx_revision_info;
			break;

		case 2:
		case 4:
			/* SVP2/SVP4: channel order.
			 * MobyMon SVP2 decoder (blk[0][84-115]) and the Palm VII
			 * (only when activated):
			 *   byte 7: command (Palm: 1 go to the channel, 3 back to
			 *           the normal channel, 4 set, 5 clear the access
			 *           channel; MobyMon: 1 local system channel opened)
			 *   bytes 8-9: UPFREQ (16-bit BE, not read by the Palm)
			 *   bytes 10-11: DOFREQ (16-bit BE)
			 * The mobile retunes its receiver to DOFREQ and derives
			 * the uplink channel via the duplex offset. */
			block20[7]  = 1; /* command 1: go to the channel (DOFREQ) */
			block20[8]  = (mobitex->tx_upfreq >> 8) & 0xFF;
			block20[9]  = mobitex->tx_upfreq & 0xFF;
			block20[10] = (mobitex->tx_dofreq >> 8) & 0xFF;
			block20[11] = mobitex->tx_dofreq & 0xFF;
			break;

		case 6:
			/* SVP6: battery-saving parameters (PA07 command) */
			/* Palm VII: 8 the cycle (sync timer 8 x 0.75 s + 5 s),
			 * 9 TRANSACTION_TIME x 250 ms */
			block20[7]  = mobitex->tx_cycle_time;
			block20[8]  = mobitex->tx_time_to_next;
			block20[9]  = mobitex->tx_transaction_time;
			block20[10] = mobitex->tx_eval_current;
			block20[11] = mobitex->tx_eval_others;
			block20[12] = 0; /* traffic-list blocks: none (no ADDRESSED, no list) */
			/* byte 13: high nibble DEEP SLEEP INHIBIT / SKIP_TRANS, low
			 * nibble SVP6NUM, counting the SVP6s 0..15 (MASC 7.2) */
			block20[13] = ((mobitex->tx_deep_sleep_inhibit & 0x0F) << 4) | (mobitex->tx_svp6_num & 0x0F);
			break;

		case 5:
			/* SVP5: the base polls a mobile it inactivated after failed
			 * deliveries; the mobile answers with ACTIVE (MIS table 4.6,
			 * MASC 7.2.10; Palm 07 section 8). Byte 7 = 1: one MAN, at
			 * stream bytes 0x12-0x14 (block 1); bytes 0xE-0x11 ADDRESSED,
			 * big-endian, bit n set for MAN mod 31 = n (the Palm drops the
			 * SVP5 when none of its own or group MANs' bits is set). */
			{
				uint32_t addressed = 1u << (mobitex->tx_svp5_man % 31);

				block20[7]  = 1;
				block20[14] = addressed >> 24;
				block20[15] = addressed >> 16;
				block20[16] = addressed >> 8;
				block20[17] = addressed;
			}
			break;

		default:
			break;
		}

		/* The blocks after the primary one: SVP3's channel list, SVP5's
		 * MAN, SVP6's traffic list. Byte 5 counts all blocks; byte 4
		 * stays 0x18 (bytes_last 1, seq 8): for an SVP it is the
		 * priority/mask field every SVP must pass. */
		{
			static uint8_t more[8][MOBITEX_DATA_BYTES];	/* SVP3 list: up to 7 blocks */
			int nmore = 0, b, k;

			if (mobitex->tx_svp_type == 3 && (mobitex->tx_dofreq != 0 || mobitex->tx_upfreq != 0)) {
				/* SVP3 channel list (MIS/MobyMon block 1): byte 0 count,
				 * then UPFREQ/DOFREQ pairs (16 bit BE) from byte 2; our
				 * own pair, the mobile keeps it as CURRENT_LIST */
				/* (UPFREQ, DOFREQ) pairs from byte 2, our own first, then
				 * the neighbours of --svp3-channel. The Palm reads the
				 * DOFREQ of each pair (4 bytes from byte 4) into its
				 * current channel list and scans those channels first. */
				uint8_t lst[8 * MOBITEX_DATA_BYTES];
				int n = 1 + mobitex_svp3_list_n, i, len;

				memset(lst, 0, sizeof(lst));
				lst[0] = n;
				lst[2] = (mobitex->tx_upfreq >> 8) & 0xFF;
				lst[3] = mobitex->tx_upfreq & 0xFF;
				lst[4] = (mobitex->tx_dofreq >> 8) & 0xFF;
				lst[5] = mobitex->tx_dofreq & 0xFF;
				for (i = 0; i < mobitex_svp3_list_n; i++) {
					lst[6 + 4 * i] = mobitex_svp3_list[i].up >> 8;
					lst[7 + 4 * i] = mobitex_svp3_list[i].up;
					lst[8 + 4 * i] = mobitex_svp3_list[i].down >> 8;
					lst[9 + 4 * i] = mobitex_svp3_list[i].down;
				}
				len = 2 + 4 * n;
				nmore = (len + MOBITEX_DATA_BYTES - 1) / MOBITEX_DATA_BYTES;
				for (i = 0; i < nmore; i++)
					memcpy(more[i], lst + i * MOBITEX_DATA_BYTES, MOBITEX_DATA_BYTES);
			}
			if (mobitex->tx_svp_type == 5) {
				/* SVP5: the MAN at stream bytes 0x12-0x14 (block 1) */
				memset(more[0], 0, MOBITEX_DATA_BYTES);
				more[0][0] = mobitex->tx_svp5_man >> 16;
				more[0][1] = mobitex->tx_svp5_man >> 8;
				more[0][2] = mobitex->tx_svp5_man;
				nmore = 1;
				LOGP_CHAN(DDSP, LOGL_INFO, "SVP5: polling MAN=%06X (inactivated) for ACTIVE.\n",
					  mobitex->tx_svp5_man);
			}
			if (mobitex->tx_svp_type == 6 && mobitex->tx_svp6_n) {
				/* SVP6 traffic list (08 §11.6):
				 * byte 0xC = list blocks, 6 MANs x 3 bytes a block, sorted
				 * descending, the rest of the last block padded with the
				 * last MAN (not 000000: an empty group slot would match);
				 * bytes 0xE-0x11 ADDRESSED (bit n: a MAN mod 31 = n), byte
				 * 0xE bit 7 G7 (All Terminals group traffic) */
				uint32_t addressed = 0;
				int i;

				nmore = (mobitex->tx_svp6_n + 5) / 6;
				for (i = 0; i < nmore * 6; i++) {
					uint32_t man = mobitex->tx_svp6_list[i < mobitex->tx_svp6_n ? i : mobitex->tx_svp6_n - 1];

					more[i / 6][(i % 6) * 3] = man >> 16;
					more[i / 6][(i % 6) * 3 + 1] = man >> 8;
					more[i / 6][(i % 6) * 3 + 2] = man;
					addressed |= 1u << (man % 31);
				}
				if (mobitex->tx_svp6_g7)
					addressed |= 0x80000000u;
				/* the list's length: in blocks (the Palm VII reads
				 * blocks) or in MANs (a BlackBerry 950 reads MANs;
				 * --svp6-count) */
				block20[12] = mobitex_svp6_count_mans ? mobitex->tx_svp6_n : nmore;
				block20[14] = addressed >> 24;
				block20[15] = addressed >> 16;
				block20[16] = addressed >> 8;
				block20[17] = addressed;
			}
			block20[5] = 1 + nmore;
			memcpy(data18, block20, MOBITEX_DATA_BYTES);
			mobitex_scrambler_reset(&mobitex->scrambler_tx_sr);
			mobitex_encode_block(mobitex, data18, block_bits);
			memcpy(bits + pos, block_bits, MOBITEX_BLOCK_BITS);
			pos += MOBITEX_BLOCK_BITS;
			for (b = 0; b < nmore; b++) {
				for (k = 0; k < MOBITEX_DATA_BYTES; k++)
					data18[k] = more[b][k];
				mobitex_encode_block(mobitex, data18, block_bits);
				memcpy(bits + pos, block_bits, MOBITEX_BLOCK_BITS);
				pos += MOBITEX_BLOCK_BITS;
			}
		}
	}

	/* Modulate and push to DSP TX buffer */
	nsamples = fsk_encode_bits(mobitex, bits, pos);
	mobitex->fsk_tx_buffer_length = nsamples;
	mobitex->fsk_tx_buffer_pos = 0;

	LOGP_CHAN(DDSP, LOGL_INFO, "TX SVP: type=%d, %d bits, %d samples.\n",
		  mobitex->tx_svp_type, pos, nsamples);
}

/* Build and transmit a FRI (free) frame.
 * FRI starts a free cycle, telling mobiles when they can transmit.
 * Primary block carries FRI parameters in bytes 6-12 and 17 (below). */
static void mobitex_tx_fri(mobitex_t *mobitex)
{
	uint8_t bits[500];
	uint8_t block_bits[MOBITEX_BLOCK_BITS];
	uint8_t block20[20];
	uint8_t data18[MOBITEX_DATA_BYTES];
	mobitex_frame_header_t hdr;
	mobitex_link_control_t lc;
	int pos, i, nsamples;
	uint16_t sync_word;
	int frsync_idx;

	pos = mobitex_emit_preamble(mobitex, bits);

	frsync_idx = mobitex->frsync_index;
	if (frsync_idx < 0 || frsync_idx >= 18)
		frsync_idx = 1; /* default: index 1 = 0xB433 (US RAM Mobile Data) */
	sync_word = mobitex_frsyncs[frsync_idx];
	for (i = 15; i >= 0; i--)
		bits[pos++] = (sync_word >> i) & 1;

	memset(&hdr, 0, sizeof(hdr));
	hdr.base_id = mobitex->tx_base_id;
	hdr.area_id = mobitex->tx_area_id;
	/* CFlags 4 as the real network's FRIs: bit 2 opens the free cycle; a
	 * BlackBerry 950 starts its access slot count on it and never sends
	 * without it. The data block follows (header only is bit 0 or 1). */
	hdr.cflags = 4;
	mobitex_encode_header(&hdr, bits + pos);
	pos += MOBITEX_HEADER_BITS;

	memset(block20, 0, sizeof(block20));
	memset(&lc, 0, sizeof(lc));
	lc.man = 0; /* FRI is always broadcast — all mobiles must receive it */
	lc.frame_id = MOBITEX_FT_FRI;
	/* byte 4 = 0x18 as the real RAM FRI: priority 0 (bits 7-5) / mask 24 =
	 * all mobiles (bits 4-0), coded through the helper as seq 8 and
	 * bytes_last 17, whose bit 4 also sets byte 3 bit 5: without it the
	 * Palm takes the FRI as header only, no slot */
	lc.seq_num = 8;
	lc.block_length = 1;
	lc.bytes_last = 17;
	mobitex_build_link_control(&lc, block20);

	/* FRI parameters.
	 * Byte order verified against MobyMon live-capture decoder
	 * (mobymon.cpp moby::fri(), bit offsets 72-127):
	 *   byte 6:  RAND_SLOTS   (random access slots)
	 *   byte 7:  FREE_SLOTS   (total free slots)
	 *   byte 8:  MAX_ACCESS   (max blocks per access without re-request)
	 *   byte 9:  SLOT_LENGTH  (slot duration, 32/bitrate units)
	 *   byte 10: MAX_SPEECH   (blocks a line connection request may carry
	 *            without an access request, MASC L4027; 0 as the real network:
	 *            no voice / line connection, 14 part B)
	 *   byte 11: TIMEOUT      (access timeout, 0 in real RAM captures)
	 *   byte 12: PRIO         (priority group)
	 *   byte 17: != 0 asks for short ACKs / 0xDF MPAKs (below)
	 * The Palm VII reads 6 (the slots its random slot is drawn from and
	 * counted to), 7, 8 (MAX_ACCESS), 9 (slot x 4 ms) and 17. */
	block20[6]  = mobitex->tx_rand_slots;
	block20[7]  = mobitex->tx_free_slots;
	block20[8]  = mobitex->tx_max_access;
	block20[9]  = mobitex->tx_slot_length;
	block20[10] = mobitex->tx_max_speech;
	block20[11] = 0; /* TIMEOUT: real RAM captures show 0 */
	block20[12] = mobitex->tx_fri_prio;
	/* Byte 0x11: real RAM FRIs carry 1. Nonzero makes a Palm VII and a
	 * BlackBerry answer with short ACKs (<SBF_ACK>: CFlags bit 0, one short
	 * block MAN + 0x20 | seq, sent twice) and send their status MPAKs in the
	 * 0xDF (LOWPOWER) form. --revision-info, default 0: normal ACKs. */
	block20[17] = mobitex->tx_revision_info;

	/* Byte 3 = 0x6E as the real RAM FRI: bits 4-0 the frame type 0x0E, bit 5
	 * from bytes_last 17, bit 6 set here. The Palm keeps bits 7-5 and needs
	 * bit 5; the meaning of bit 6 is not established (the
	 * FFG traffic-type flags [inf]). MobyMon's moby::fri() reads bits 1-2 as
	 * FFG, but those are bits of the type 0x0E, already set by it; the 0x06
	 * in the mask below changes nothing. */
	block20[3] |= 0x46;

	memcpy(data18, block20, MOBITEX_DATA_BYTES);
	mobitex_scrambler_reset(&mobitex->scrambler_tx_sr);
	mobitex_encode_block(mobitex, data18, block_bits);
	memcpy(bits + pos, block_bits, MOBITEX_BLOCK_BITS);
	pos += MOBITEX_BLOCK_BITS;

	nsamples = fsk_encode_bits(mobitex, bits, pos);
	mobitex->fsk_tx_buffer_length = nsamples;
	mobitex->fsk_tx_buffer_pos = 0;

	LOGP_CHAN(DDSP, LOGL_INFO, "TX FRI: SlotLen=%d FreeSlots=%d RandSlots=%d MaxAccess=%d, %d bits.\n",
		  mobitex->tx_slot_length, mobitex->tx_free_slots,
		  mobitex->tx_rand_slots, mobitex->tx_max_access, pos);
}

/* Queue a LOGINGRA (Login Granted) MPAK to a mobile.
 * Called after receiving a LOGINREQ. Sends MPAK class=3 (DTESERV),
 * type=2 (LOGINGRA), addressed to the mobile's MAN. */
static void mobitex_tx_logingra(mobitex_t *mobitex, uint32_t mobile_man)
{
	/* LOGINGRA (MIS 8:34): type-dependent octets 9-11 = the subscription MAN */
	uint8_t payload[3];

	payload[0] = (mobile_man >> 16) & 0xFF;
	payload[1] = (mobile_man >> 8) & 0xFF;
	payload[2] = mobile_man & 0xFF;
	mobitex_tx_dteserv_mpak(mobitex, mobile_man, MPAK_DTE_LOGINGRA, payload, sizeof(payload));
}

/* Build and transmit a single-block base station response frame with an
 * explicit seq_num into the (empty) TX buffer. */
void mobitex_tx_response_now(mobitex_t *mobitex, uint8_t frame_type,
			     uint32_t dest_man, uint8_t seq_num)
{
	uint8_t block20[20];
	mobitex_link_control_t lc;

	memset(block20, 0, sizeof(block20));
	memset(&lc, 0, sizeof(lc));
	lc.man = dest_man;
	lc.frame_id = frame_type;
	lc.seq_num = seq_num & 0x0F;
	lc.block_length = 1;
	lc.bytes_last = 1;
	mobitex_build_link_control(&lc, block20);
	mobitex_tx_blocks(mobitex, block20, 1);

	LOGP_CHAN(DDSP, LOGL_INFO, "TX %s(seq=%d): DestMAN=%06X.\n",
		  mobitex_frametype_name(frame_type), seq_num, dest_man);
}

/* Queue a DTESERV MPAK to a mobile (link.c sends it as a downlink MRM).
 * Used for LIVE, GROUPLIST, ESNREQ, LOGOUTORD, TIME, etc.
 * payload/payload_len carry the type-dependent bytes (MPAK byte 8 on, in
 * the stream right after the header). Queued; resent until the mobile ACKs.
 * For packets with no type-dependent data pass payload=NULL, payload_len=0. */
static void mobitex_tx_dteserv_mpak(mobitex_t *mobitex, uint32_t mobile_man,
				    uint8_t mpak_type,
				    const uint8_t *payload, int payload_len)
{
	uint8_t mpak[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES];
	int len;

	/* DTESERV: sender MAN 1 (the network; the Palm takes DTESERV from no
	 * other), addressee the mobile, byte 7 = 0xC0 | type. */
	len = mobitex_mpak_build(mpak, sizeof(mpak) - 6, mobitex->tx_base_man, mobile_man, 0,
				 (MPAK_CLASS_DTESERV << 6) | (mpak_type & 0x1F), payload, payload_len);
	link_mpak_queue(mobitex, mobile_man, mpak, len);
	LOGP_CHAN(DDSP, LOGL_INFO, "DTESERV %s(type=%d) to MAN=%06X queued, %d payload bytes.\n",
		  mobitex_dteserv_name(mpak_type), mpak_type, mobile_man, payload_len);
}

/* MIS Dialogue 9.2: send LIVE to a mobile.
 * LIVE has no type-dependent payload; it is the signal that the terminal
 * may resume sending user traffic after a DIE or initial BORN exchange. */
static void mobitex_tx_live(mobitex_t *mobitex, uint32_t mobile_man)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "TX LIVE -> MAN=%06X\n", mobile_man);
	mobitex_tx_dteserv_mpak(mobitex, mobile_man, MPAK_DTE_LIVE, NULL, 0);
}

/* MIS Dialogue 11.1: send GROUPLIST to a mobile.
 * GROUPLIST carries the group MANs the terminal should listen for.
 * Payload byte 0 = group count; then 3-byte MANs follow.
 * We send a minimal list with one entry: the All-Terminals Group MAN=7
 * (mandated by MIS spec, section 5 of the 400-network chapter). */
static void mobitex_tx_grouplist(mobitex_t *mobitex, uint32_t mobile_man)
{
	/* Payload: count(1) + All-Terminals Group MAN=7 (3 bytes) */
	uint8_t payload[4];
	payload[0] = 1;          /* one group */
	payload[1] = 0x00;
	payload[2] = 0x00;
	payload[3] = 0x07;       /* MAN = 7 = All-Terminals Group */
	LOGP_CHAN(DDSP, LOGL_NOTICE,
		  "TX GROUPLIST -> MAN=%06X (All-Terminals Group=7)\n", mobile_man);
	mobitex_tx_dteserv_mpak(mobitex, mobile_man, MPAK_DTE_GROUPLIST,
				payload, sizeof(payload));
}

/* Check SVP idle timer and transmit SVP frame when it expires.
 * Also handles mobile access request retries with random backoff.
 * Called from sender_send() when TX is enabled and the buffer is empty.
 * The time elapsed is what was sent since the last call (tx_clock, counted
 * in sender_send()). It used to be the samples left in the current callback,
 * which with back-to-back fillers (~7 ms each) advanced the timers by a
 * fraction of the real time: one SVP/FRI in 8 s instead of every 0.5 s. */
/* The sweep for battery-saving mobiles (MASC 7.2, PA07; 08 §11.4): an
 * SVP6 frame head every CYCLE_TIME x 250 ms on a fixed grid of the TX
 * clock, never early (a Palm wakes TIME_TO_NEXT x 250 ms - 1.5 s after
 * the SVP6 it processed and listens until the next). Right before it, in
 * the sleepers' wake window, a burst: SVP5 (a mobile to re-activate,
 * every --svp5-period-th SVP6) and SVP3 (their link parameters, every
 * --svp3-period-th); the SVP6 lists the battery-saving mobiles with
 * traffic waiting, which then listen TRANSACTION_TIME; an FRI follows.
 * Sets link_tx_until so that nothing else runs into the burst. Returns 1
 * if it sent a frame. */
static int mobitex_tx_sweep(mobitex_t *mobitex)
{
	double now = mobitex->link_now, cycle = mobitex->tx_cycle_time * 0.25, burst;
	int g7, n;

	if (!mobitex->sweep_next) {
		mobitex->sweep_next = now + 1.0;
		mobitex->sweep_svp1_next = now;
	}
	if (mobitex->sweep_state == 0) {
		uint32_t list[6 * MOBITEX_SVP6_LIST_BLOCKS];

		/* the burst to come: SVP5 (2 blocks), SVP3 (1 or 2), the SVP6
		 * with its list */
		mobitex->sweep_svp5 = ((mobitex->sweep_count + 1) % mobitex->link.svp5_period == 0)
				      && link_svp5_target(mobitex);
		mobitex->sweep_svp3 = ((mobitex->sweep_count + 1) % mobitex->link.svp3_period == 0);
		n = link_svp6_list(mobitex, list, 6 * MOBITEX_SVP6_LIST_BLOCKS, &g7);
		burst = (mobitex->sweep_svp5 ? mobitex_frame_seconds(mobitex, 2) : 0.0)
		      + (mobitex->sweep_svp3 ? mobitex_frame_seconds(mobitex,
				(mobitex->tx_dofreq || mobitex->tx_upfreq) ? 2 : 1) : 0.0);
		mobitex->link_tx_until = mobitex->sweep_next - burst - 0.01;
		(void)n;
		if (now < mobitex->link_tx_until)
			return 0;
		mobitex->sweep_state = 1;
	}
	/* in the burst: nothing else may start */
	mobitex->link_tx_until = now;
	if (mobitex->sweep_svp5) {
		mobitex->sweep_svp5 = 0;
		mobitex->tx_svp5_man = link_svp5_target(mobitex);
		if (mobitex->tx_svp5_man) {
			mobitex->tx_svp_type = 5;
			mobitex_tx_svp(mobitex);
			link_svp5_sent(mobitex, mobitex->tx_svp5_man, mobitex_frame_seconds(mobitex, 2));
			return 1;
		}
	}
	if (mobitex->sweep_svp3) {
		mobitex->sweep_svp3 = 0;
		mobitex->tx_svp_type = 3;
		mobitex_tx_svp(mobitex);
		return 1;
	}
	if (now < mobitex->sweep_next)
		return 0;       /* fillers until the grid point: never early */
	mobitex->tx_svp6_n = link_svp6_list(mobitex, mobitex->tx_svp6_list, 6 * MOBITEX_SVP6_LIST_BLOCKS,
					    &mobitex->tx_svp6_g7);
	mobitex->tx_svp6_num = mobitex->sweep_count & 0x0F;
	mobitex->tx_svp_type = 6;
	mobitex_tx_svp(mobitex);
	if (mobitex->tx_svp6_n) {
		LOGP_CHAN(DDSP, LOGL_INFO, "SVP6 lists %d mobile(s) with traffic waiting, first MAN=%06X%s.\n",
			  mobitex->tx_svp6_n, mobitex->tx_svp6_list[0], mobitex->tx_svp6_g7 ? " (G7)" : "");
		link_svp6_sent(mobitex, mobitex->tx_svp6_list, mobitex->tx_svp6_n);
	}
	if (now - mobitex->sweep_next > 0.05)
		LOGP_CHAN(DDSP, LOGL_NOTICE, "SVP6 %.0f ms late.\n", (now - mobitex->sweep_next) * 1000.0);
	mobitex->sweep_count++;
	mobitex->sweep_next += cycle;
	while (mobitex->sweep_next <= now)
		mobitex->sweep_next += cycle;
	mobitex->sweep_state = 0;
	mobitex->link_tx_until = 0.0;
	mobitex->tx_fri_pending = 1;    /* <SVP6><FRI> */
	return 1;
}

void mobitex_tx_idle_tick(mobitex_t *mobitex)
{
	double elapsed;

	/* TX buffer still has data — don't interfere */
	if (mobitex->fsk_tx_buffer_length)
		return;

	elapsed = (double)(mobitex->tx_clock - mobitex->tx_clock_tick) / (double)mobitex->samplerate;
	mobitex->tx_clock_tick = mobitex->tx_clock;

	/* Link layer next (link.c): answer timers, then a repair answer, an
	 * access grant or a downlink MRM, each only when the answer it makes a
	 * mobile send cannot meet another uplink transmission. With an FRI
	 * due nothing new keeps the uplink, so the free cycle comes. */
	if (!mobitex_is_mobile_mode(mobitex)) {
		link_timers(mobitex, elapsed);
		mobitex_gw_drain();
		/* the sweep first: its burst and SVP6 keep their time, and
		 * nothing else may start that would run into them */
		if (mobitex->tx_svp_auto && mobitex_tx_sweep(mobitex))
			return;
		if (link_tx(mobitex, mobitex->tx_fri_pending))
			return;
	}

	/* Mobile mode: handle access request retries with random backoff */
	if (mobitex_is_mobile_mode(mobitex) && mobitex->msg_list) {
		/* Backoff timer active — count it down */
		if (mobitex->tx_access_backoff > 0) {
			mobitex->tx_access_backoff -= elapsed;
			if (mobitex->tx_access_backoff <= 0) {
				mobitex->tx_access_backoff = 0;
				/* Retry limit check */
				if (mobitex->tx_access_retries >= mobitex->tx_access_max_retries) {
					LOGP_CHAN(DDSP, LOGL_NOTICE, "Access request max retries (%d) reached, dropping message.\n",
						  mobitex->tx_access_max_retries);
					/* Drop the message */
					mobitex_msg_t *msg = mobitex->msg_list;
					mobitex->msg_list = msg->next;
					free(msg);
					mobitex->tx_access_retries = 0;
				} else {
					/* Retry the access request */
					uint8_t ft = MOBITEX_FT_ABD;
					if (mobitex->msg_list->frame_type == MOBITEX_FT_ABL)
						ft = MOBITEX_FT_ABL;
					LOGP_CHAN(DDSP, LOGL_INFO, "Access request retry %d/%d.\n",
						  mobitex->tx_access_retries + 1,
						  mobitex->tx_access_max_retries);
					mobitex_tx_access_request(mobitex, ft);
					mobitex->tx_access_retries++;
					/* Set backoff for next potential retry: random 0.1–1.0 seconds */
					mobitex->tx_access_backoff = 0.1 + ((double)(rand() % 900)) / 1000.0;
				}
			}
			return;
		}

		/* No backoff active and message queued — send initial access request */
		if (mobitex->tx_access_retries == 0) {
			uint8_t ft = MOBITEX_FT_ABD;
			if (mobitex->msg_list->frame_type == MOBITEX_FT_ABL)
				ft = MOBITEX_FT_ABL;
			mobitex_tx_access_request(mobitex, ft);
			mobitex->tx_access_retries++;
			/* Set backoff timer for ACK timeout / retry */
			mobitex->tx_access_backoff = 0.1 + ((double)(rand() % 900)) / 1000.0;
		}
		return;
	}

	/* Only auto-transmit SVP when enabled */
	if (!mobitex->tx_svp_auto)
		return;

	/* Idle cadence (MIS): every SVP is followed by an FRI, which opens the
	 * free cycle; during it the base sends CFlags-2 silence frames. The
	 * SVP6 and its burst come from mobitex_tx_sweep(), SVP1s below. */

	/* After SVP was sent, the next frame must be FRI (completing the pair) */
	if (!mobitex_is_mobile_mode(mobitex) && mobitex->tx_fri_pending) {
		double cycle_s = (double)(mobitex->tx_free_slots > mobitex->tx_rand_slots
					  ? mobitex->tx_free_slots : mobitex->tx_rand_slots)
				 * mobitex->tx_slot_length * 4.0 / 1000.0;

		/* the free cycle opens the uplink to all mobiles: only when no
		 * answer, granted MRM or repair is due on it, and no access
		 * request is still waiting for its grant */
		if (!link_fits(mobitex, mobitex_frame_seconds(mobitex, 1))
		 || !link_uplink_free(mobitex, NULL, mobitex_frame_seconds(mobitex, 1), cycle_s) || link_grant_pending(mobitex))
			return;
		/* the downlink first while a frame waits for the uplink, at most
		 * --fri-interval since the last free cycle */
		if (link_downlink_waiting(mobitex)
		 && mobitex->link_now - mobitex->link_last_fri < mobitex->tx_fri_interval)
			return;
		mobitex->tx_fri_pending  = 0;
		mobitex->link_last_fri = mobitex->link_now;
		mobitex_tx_fri(mobitex);
		link_reserve(mobitex, mobitex_frame_seconds(mobitex, 1), cycle_s);
		/* Start free-cycle window: rand_slots × slot_length × 4ms; the Palm
		 * draws its slot from and counts FRI byte 6 (rand_slots) slots, a
		 * BlackBerry 950 byte 7 (free_slots, the same here);
		 * slot_length units are 32/bitrate seconds = 32/8000 = 4ms each.
		 * A 950's slot 0 starts 38 ms after the FRI head: the window is
		 * that much longer. */
		double slot_ms = (double)mobitex->tx_slot_length * 4.0 / 1000.0;
		mobitex->tx_silence_timer   = (double)(mobitex->tx_rand_slots > mobitex->tx_free_slots
						       ? mobitex->tx_rand_slots : mobitex->tx_free_slots) * slot_ms + 0.038;
		mobitex->tx_silence_pending = 1;
		LOGP_CHAN(DDSP, LOGL_DEBUG, "Free-cycle window open: %.0fms (%d slots × %dms)\n",
			  mobitex->tx_silence_timer * 1000.0,
			  mobitex->tx_rand_slots,
			  (int)(slot_ms * 1000));
		return;
	}

	/* Free-cycle window: send Silence frames until timer expires */
	if (!mobitex_is_mobile_mode(mobitex) && mobitex->tx_silence_pending) {
		mobitex->tx_silence_timer -= elapsed;
		if (mobitex->tx_silence_timer <= 0) {
			mobitex->tx_silence_pending = 0;
			LOGP_CHAN(DDSP, LOGL_DEBUG, "Free-cycle window closed.\n");
			/* Fall through to SVP timer */
		} else {
			mobitex_tx_silence(mobitex);
			return;
		}
	}

	/* Between the SVP6s: SVP1 (SVP2 every 4th with a channel order) and
	 * an FRI every --svp-interval, for mobiles in normal mode; only when
	 * it ends before the sweep's burst. Base mode only: link_now runs
	 * there. */
	if (mobitex_is_mobile_mode(mobitex))
		return;
	if (mobitex->link_now >= mobitex->sweep_svp1_next && link_fits(mobitex, mobitex_frame_seconds(mobitex, 1))) {
		mobitex->tx_svp_type = (mobitex_svp2_orders && ++mobitex->tx_svp_seq % 4 == 0) ? 2 : 1;
		mobitex_tx_svp(mobitex);
		mobitex->sweep_svp1_next = mobitex->link_now + mobitex->tx_svp_interval;
		mobitex->tx_fri_pending = 1; /* FRI follows on next tick */
	}
}

/* Build an MRM frame into the (empty) TX buffer from its MPAK (header +
 * payload). The frame data is one stream, as the Palm VII builds and reads
 * it:
 *   bytes 0-2  MAN (downlink: addressee; uplink: the sender's own MAN)
 *   byte 3     bit 7 RE (response required: the receiver ACKs with the
 *              seq), bit 5 = bytes-in-last-block bit 4, bits 4-0 id 1
 *   byte 4     bytes-in-last-block bits 3-0 << 4 | seq
 *   byte 5     number of blocks
 *   bytes 6..  MPAK header (8) and payload, on across the blocks.
 * blocks = ceil((6 + mpak_len) / 18), bytes-in-last-block = the rest (1..18).
 * The old builders started the payload in a block of its own and left
 * bytes 14-17 empty, so the Palm read wrong lengths and fields. */
int mobitex_mrm_stream(uint8_t *stream, uint32_t lc_man, uint8_t seq, const uint8_t *mpak, int mpak_len,
		       int *bytes_last_out, int re)
{
	int len, blocks, bytes_last;

	len = 6 + mpak_len;
	if (len > MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES)
		return 0;
	blocks = (len + MOBITEX_DATA_BYTES - 1) / MOBITEX_DATA_BYTES;
	bytes_last = len - MOBITEX_DATA_BYTES * (blocks - 1);

	memset(stream, 0, blocks * MOBITEX_DATA_BYTES);
	stream[0] = (lc_man >> 16) & 0xFF;
	stream[1] = (lc_man >> 8) & 0xFF;
	stream[2] = lc_man & 0xFF;
	stream[3] = (re ? 0x80 : 0) | (((bytes_last >> 4) & 0x01) << 5) | MOBITEX_FT_MRM;
	stream[4] = ((bytes_last & 0x0F) << 4) | (seq & 0x0F);
	stream[5] = blocks;
	memcpy(stream + 6, mpak, mpak_len);
	if (bytes_last_out)
		*bytes_last_out = bytes_last;
	return blocks;
}

/* One downlink frame into the (empty) TX buffer: preamble, frame sync,
 * header, then the blocks (18 data bytes each), the scrambler running on
 * through all blocks of the frame. */
void mobitex_tx_blocks(mobitex_t *mobitex, const uint8_t *stream, int blocks)
{
	static uint8_t bits[200 + MOBITEX_MAX_BLOCKS * MOBITEX_BLOCK_BITS]; /* preamble + framesync + header + blocks */
	uint8_t block_bits[MOBITEX_BLOCK_BITS];
	mobitex_frame_header_t hdr;
	int pos, i, blk, nsamples;
	uint16_t sync_word;
	int frsync_idx;

	pos = mobitex_emit_preamble(mobitex, bits);
	frsync_idx = mobitex->frsync_index;
	if (frsync_idx < 0 || frsync_idx >= 18)
		frsync_idx = 1; /* default: index 1 = 0xB433 (US RAM Mobile Data) */
	sync_word = mobitex_frsyncs[frsync_idx];
	for (i = 15; i >= 0; i--)
		bits[pos++] = (sync_word >> i) & 1;

	memset(&hdr, 0, sizeof(hdr));
	hdr.base_id = mobitex->tx_base_id;
	hdr.area_id = mobitex->tx_area_id;
	hdr.cflags = 0; /* data blocks follow */
	mobitex_encode_header(&hdr, bits + pos);
	pos += MOBITEX_HEADER_BITS;

	mobitex_scrambler_reset(&mobitex->scrambler_tx_sr);
	for (blk = 0; blk < blocks; blk++) {
		mobitex_encode_block(mobitex, stream + blk * MOBITEX_DATA_BYTES, block_bits);
		memcpy(bits + pos, block_bits, MOBITEX_BLOCK_BITS);
		pos += MOBITEX_BLOCK_BITS;
	}

	nsamples = fsk_encode_bits(mobitex, bits, pos);
	mobitex->fsk_tx_buffer_length = nsamples;
	mobitex->fsk_tx_buffer_pos = 0;
}

/* Air time of a frame of that many blocks */
double mobitex_frame_seconds(mobitex_t *mobitex, int blocks)
{
	uint8_t bits[200];
	int pre = mobitex_emit_preamble(mobitex, bits);

	return (double)(pre + 16 + MOBITEX_HEADER_BITS + blocks * MOBITEX_BLOCK_BITS) / (double)mobitex->baudrate;
}

void mobitex_tx_mrm_frame(mobitex_t *mobitex, uint32_t lc_man, uint8_t seq,
			  const uint8_t *mpak, int mpak_len, int re)
{
	uint8_t stream[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES];
	int blocks, bytes_last;

	blocks = mobitex_mrm_stream(stream, lc_man, seq, mpak, mpak_len, &bytes_last, re);
	if (!blocks) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "MRM of %d bytes is too long, not sent.\n", mpak_len);
		return;
	}
	mobitex_tx_blocks(mobitex, stream, blocks);
	LOGP_CHAN(DDSP, LOGL_INFO, "TX MRM: MAN=%06X seq=%d %d blocks (last %d bytes).\n",
		  lc_man, seq & 0x0F, blocks, bytes_last);
}

/* MPAK header (8 bytes) + payload into out; returns the MPAK length.
 * Byte 6: traffic state (bits 7-5) and flags, byte 7: class (bits 7-6) |
 * type. The Palm takes class 0 (data) and 3 (DTESERV) only, DTESERV only
 * from MAN 1. */
static int mobitex_mpak_build(uint8_t *out, int out_size, uint32_t sender, uint32_t addressee,
			      uint8_t flags, uint8_t class_type, const uint8_t *payload, int payload_len)
{
	if (payload_len < 0)
		payload_len = 0;
	if (8 + payload_len > out_size)
		payload_len = out_size - 8;
	out[0] = (sender >> 16) & 0xFF;
	out[1] = (sender >> 8) & 0xFF;
	out[2] = sender & 0xFF;
	out[3] = (addressee >> 16) & 0xFF;
	out[4] = (addressee >> 8) & 0xFF;
	out[5] = addressee & 0xFF;
	out[6] = flags;
	out[7] = class_type;
	if (payload_len)
		memcpy(out + 8, payload, payload_len);
	return 8 + payload_len;
}

/* Mobile mode: send a queued message as an MRM (after the access grant). */
static void mobitex_tx_frame(mobitex_t *mobitex, mobitex_msg_t *msg)
{
	uint8_t mpak[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES];
	int len;

	len = mobitex_mpak_build(mpak, sizeof(mpak) - 6, msg->sender_man, msg->dest_man, 0,
				 ((msg->mpak_class & 0x03) << 6) | (msg->mpak_type & 0x1F),
				 (const uint8_t *)msg->data, msg->data_length);
	mobitex->tx_mrm_seq = mobitex->tx_mrm_seq % 14 + 1;
	/* uplink: the link control carries the sender's own MAN (Palm practice) */
	mobitex_tx_mrm_frame(mobitex, msg->sender_man, mobitex->tx_mrm_seq, mpak, len, 1);
}

/* Queue an HPDATA MPAK (PSUBCOM type 4; payload from its time octets) from
 * 'sender_man' to a mobile: a downlink MRM, kept until the mobile ACKs. */
int mobitex_hpdata_room(uint32_t dest_man)
{
	sender_t *sender;

	for (sender = sender_head; sender; sender = sender->next) {
		mobitex_t *mobitex = (mobitex_t *)sender;

		if (mobitex->tx && !mobitex_is_mobile_mode(mobitex))
			return link_mpak_room(mobitex, dest_man);
	}
	return 1;
}

void mobitex_hpdata_send(uint32_t sender_man, uint32_t dest_man, const uint8_t *payload, int len)
{
	mobitex_mpak_send(sender_man, dest_man, (MPAK_CLASS_PSUBCOM << 6) | MPAK_PSUB_HPDATA, payload, len);
}

/* Queue an MPAK of any class/type (octet 8) to a mobile, payload from its time octets. */
void mobitex_mpak_send(uint32_t sender_man, uint32_t dest_man, uint8_t class_type, const uint8_t *payload, int len)
{
	sender_t *sender;
	mobitex_t *mobitex = NULL;
	uint8_t mpak[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES];
	int n;

	for (sender = sender_head; sender; sender = sender->next) {
		mobitex = (mobitex_t *)sender;
		if (mobitex->tx && !mobitex_is_mobile_mode(mobitex))
			break;
	}
	if (!sender || !dest_man)
		return;
	if (8 + len > (int)sizeof(mpak) - 6) {
		LOGP(DDSP, LOGL_ERROR, "MPAK of %d bytes for MAN=%06X is too long for one MRM, dropped.\n", len, dest_man);
		return;
	}
	n = mobitex_mpak_build(mpak, sizeof(mpak) - 6, sender_man, dest_man, 0, class_type, payload, len);
	link_mpak_queue(mobitex, dest_man, mpak, n);
}

/* Return an MPAK to the mobile that sent it, as the network does with one it
 * could not deliver (MASC/MPAK: the traffic state, bits 7-5 of the flags octet,
 * says why): sender and addressee as the mobile sent it, sent to the sender. */
void mobitex_hpdata_return(uint32_t sender_man, uint32_t addressee_man, int ts, const uint8_t *payload, int len)
{
	mobitex_mpak_return(sender_man, addressee_man, (MPAK_CLASS_PSUBCOM << 6) | MPAK_PSUB_HPDATA, ts, payload, len);
}

void mobitex_mpak_return(uint32_t sender_man, uint32_t addressee_man, uint8_t class_type, int ts,
			 const uint8_t *payload, int len)
{
	sender_t *sender;
	mobitex_t *mobitex = NULL;
	uint8_t mpak[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES];
	int n;

	for (sender = sender_head; sender; sender = sender->next) {
		mobitex = (mobitex_t *)sender;
		if (mobitex->tx && !mobitex_is_mobile_mode(mobitex))
			break;
	}
	if (!sender || !sender_man || 8 + len > (int)sizeof(mpak) - 6)
		return;
	n = mobitex_mpak_build(mpak, sizeof(mpak) - 6, sender_man, addressee_man, (ts & 7) << 5,
			       class_type, payload, len);
	LOGP(DDSP, LOGL_NOTICE, "MPAK from MAN=%06X to MAN=%06X returned to its sender, traffic state %d.\n",
	     sender_man, addressee_man, ts & 7);
	link_mpak_queue(mobitex, sender_man, mpak, n);
}

/* Send a text message (PSUBCOM TEXT: time 3 bytes, then the text) to a
 * mobile's MAN. Base mode: a downlink MRM, queued until the mobile ACKs.
 * Mobile mode: queued for an access request. A Palm VII hands only HPDATA
 * on to its applications; TEXT is for tests and other terminals. */
void mobitex_msg_send(uint32_t dest_man, const char *text, int length)
{
	sender_t *sender;
	mobitex_t *mobitex = NULL;
	mobitex_msg_t *msg, **tailp;
	uint8_t payload[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES];
	uint8_t mpak[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES];
	int len;

	for (sender = sender_head; sender; sender = sender->next) {
		mobitex = (mobitex_t *)sender;
		if (mobitex->tx)
			break;
	}
	if (!sender) {
		LOGP(DDSP, LOGL_ERROR, "No TX-enabled Mobitex instance!\n");
		return;
	}
	if (!dest_man) {
		LOGP(DDSP, LOGL_ERROR, "No MAN to send to (MAN 0 is no broadcast for the Palm).\n");
		return;
	}
	if (length > (int)sizeof(payload) - 3 - 8 - 6)
		length = (int)sizeof(payload) - 3 - 8 - 6;

	if (!mobitex_is_mobile_mode(mobitex)) {
		memset(payload, 0, 3); /* time */
		memcpy(payload + 3, text, length);
		/* MAILBOX_F: "may also be raised by default" (MASC/MPAK, Flags) */
		len = mobitex_mpak_build(mpak, sizeof(mpak) - 6, mobitex->tx_base_man, dest_man, 0x01,
					 (MPAK_CLASS_PSUBCOM << 6) | MPAK_PSUB_TEXT, payload, 3 + length);
		link_mpak_queue(mobitex, dest_man, mpak, len);
		return;
	}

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
	memset(msg->data, 0, 3);
	memcpy(msg->data + 3, text, length);
	msg->data_length = 3 + length;
	for (tailp = &mobitex->msg_list; *tailp; tailp = &(*tailp)->next)
		;
	*tailp = msg;
	/* sent by mobitex_tx_idle_tick(): access request, then the MRM on the grant */
}

void mobitex_msg_receive(const char *channel, const char *base_id,
                         uint8_t frame_type, uint32_t dest_man,
                         uint32_t sender_man, const char *message)
{
	char text[6000];
	int pos;
	const char *ftname;

	/* Look up frame type name */
	if (frame_type < FRAMETYPE_NAMES_COUNT && frametype_names[frame_type])
		ftname = frametype_names[frame_type];
	else
		ftname = "Unknown";

	/* Format: channel, base_id, frame type, MANs, message. An MRM shows
	 * its MPAK's addressee and sender; any other frame the link-control
	 * MAN, which is the sender's own MAN on the uplink (base mode) and
	 * the addressee on the downlink (mobile mode) */
	if (frame_type == MOBITEX_FT_MRM)
		pos = snprintf(text, sizeof(text), "@%s BaseID=%s %s DestMAN=%06X SenderMAN=%06X",
			       channel, base_id, ftname, dest_man, sender_man);
	else
		pos = snprintf(text, sizeof(text), "@%s BaseID=%s %s MAN=%06X (%s)",
			       channel, base_id, ftname, dest_man, sender_man ? "sender" : "addressee");

	/* Append message content if present */
	if (message && message[0]) {
		pos += snprintf(text + pos, sizeof(text) - pos, ": %s", message);
	}

	msg_receive(text);
}

/* ---- Required callbacks for libmobile ---- */

void dump_info(void) {}

void call_down_clock(void) {}

int call_down_setup(int __attribute__((unused)) callref, const char __attribute__((unused)) *caller_id, enum number_type __attribute__((unused)) caller_type, const char __attribute__((unused)) *dialing)
{
	return -CAUSE_NORMAL;
}

void call_down_answer(int __attribute__((unused)) callref, struct timeval __attribute__((unused)) *tv_meter) {}

void call_down_proceeding(int __attribute__((unused)) callref) {}

void call_down_disconnect(int callref, int cause)
{
	call_up_release(callref, cause);
}

void call_down_release(int __attribute__((unused)) callref, int __attribute__((unused)) cause) {}

void call_down_audio(void __attribute__((unused)) *decoder, void __attribute__((unused)) *decoder_priv, int __attribute__((unused)) callref, uint16_t __attribute__((unused)) sequence, uint8_t __attribute__((unused)) marker, uint32_t __attribute__((unused)) timestamp, uint32_t __attribute__((unused)) ssrc, uint8_t __attribute__((unused)) *payload, int __attribute__((unused)) payload_len) {}
void dump_scheduler_hotkey(void) {}
