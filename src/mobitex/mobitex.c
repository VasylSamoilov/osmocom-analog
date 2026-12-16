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
#include <osmocom/core/bit16gen.h>
#include <osmocom/core/bit32gen.h>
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
static void mobitex_tx_frame(mobitex_t *mobitex, const mobitex_msg_t *msg);
static void mobitex_rx_build_stream(mobitex_t *mobitex);

/* Send SVP2 channel orders (set by main when --upfreq/--dofreq is given) */
int mobitex_svp2_orders = 0;
/* neighbour channels for the SVP3 channel list (--svp3-channel), after our own */
struct mobitex_svp3_chan mobitex_svp3_list[MOBITEX_SVP3_NEIGHBOURS];
int mobitex_svp3_list_n = 0;
static void mobitex_assemble_message(mobitex_t *mobitex);
static void mobitex_tx_logingra(mobitex_t *mobitex, uint32_t mobile_man);
static void mobitex_tx_live(mobitex_t *mobitex, uint32_t mobile_man);
static void mobitex_tx_grouplist(mobitex_t *mobitex, uint32_t mobile_man);

/* SVP1/SVP3 and FRI byte 17, REVISION INFO (--revision-info) */
int mobitex_revision_info = 0;
/* SVP6 byte 12: the traffic list's length in MANs instead of blocks (--svp6-count) */
int mobitex_svp6_count_mans = 0;

int mobitex_create(const char *kanal, double rx_frequency, double tx_frequency,
                   const char *device, int use_sdr, int samplerate,
                   double rx_gain, double tx_gain,
                   int tx, int rx,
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

	LOGP(DDSP, LOGL_DEBUG, "Mobitex-8000 mode selected (8000 baud, GMSK).\n");

	LOGP(DDSP, LOGL_DEBUG, "Creating 'Mobitex' instance for 'Kanal' = %s (sample rate %d).\n", kanal, samplerate);

	/* init general part of transceiver — FDD: separate TX and RX frequencies */
	rc = sender_create(&mobitex->sender, kanal, tx_frequency, rx_frequency, device, use_sdr, samplerate, rx_gain, tx_gain, 0, 0, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback, PAGING_SIGNAL_NONE);
	if (rc < 0) {
		LOGP(DDSP, LOGL_ERROR, "Failed to init transceiver process!\n");
		goto error;
	}

	/* init audio processing */
	rc = dsp_init_sender(mobitex, samplerate, deviation, polarity);
	if (rc < 0) {
		LOGP(DDSP, LOGL_ERROR, "Failed to init audio processing!\n");
		goto error;
	}

	/* set configuration fields */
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
	mobitex->tx_svp_type = svp_type;
	mobitex->tx_fbi = fbi;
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
	mobitex->tx_access_retries = 0;
	mobitex->tx_access_max_retries = MOBITEX_ACCESS_MAX_RETRIES;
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

/* ---- Transmitter: frames ---- */

#define MOBITEX_MS_PER_S	1000.0

/* The bit sync is sent once before each frame: the base sends its frames without a gap, so a
 * receiver's bit clock stays locked from the frame before. */
#define MOBITEX_TX_PREAMBLE_REPS	1
/* The bits before the first block of a frame: bit sync, frame sync and the frame header */
#define MOBITEX_TX_HEAD_BITS	(MOBITEX_TX_PREAMBLE_REPS * MOBITEX_BITSYNC_BITS + MOBITEX_FRSYNC_BITS \
				 + MOBITEX_HEADER_BITS)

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

/* Send a frame of the header only (control flag bit 1). The base sends it whenever it has nothing
 * else to send, in the free cycle too, so that the mobiles' bit clock stays locked. Bit 0 stays
 * clear: on the downlink it withdraws the free cycle. */
void mobitex_tx_filler(mobitex_t *mobitex)
{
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

/* SVP1 and SVP3 byte 10, TIME_TO_NEXT, as base stations on air send it */
#define MOBITEX_SVP1_TIME_TO_NEXT	9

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
	return (MOBITEX_SVP3_LIST_ENTRIES + entries * MOBITEX_SVP3_ENTRY_BYTES + MOBITEX_DATA_BYTES - 1)
	       / MOBITEX_DATA_BYTES;
}

/* SVP5: the poll of one MAN, tx_svp5_man, which is in the block after the first. Returns the
 * number of blocks after the first. */
static int mobitex_svp5_poll(const mobitex_t *mobitex, uint8_t *block, uint8_t *list)
{
	block[MOBITEX_SVP5_LIST] = 1;
	osmo_store32be(1U << (mobitex->tx_svp5_man % MOBITEX_SVP_ADDRESSED_MOD), block + MOBITEX_SVP_ADDRESSED);
	osmo_store32be_ext(mobitex->tx_svp5_man, list, MOBITEX_MAN_BYTES);
	LOGP_CHAN(DDSP, LOGL_INFO, "SVP5: polling MAN=%06X (inactivated) for ACTIVE.\n", mobitex->tx_svp5_man);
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
	block[MOBITEX_SVP6_NUM] = (uint8_t)((mobitex->tx_deep_sleep_inhibit & MOBITEX_SVP6_NUM_MASK) << MOBITEX_SVP6_INHIBIT_SHIFT
					    | (mobitex->tx_svp6_num & MOBITEX_SVP6_NUM_MASK));
}

/* SVP6: the traffic list in the blocks after the first, 6 MANs a block in descending order; the
 * rest of the last block is filled with the last MAN, because an empty entry 000000 would match
 * a group. Sets the list length and the ADDRESSED bits in the first block. Returns the number of
 * list blocks. */
static int mobitex_svp6_traffic_list(const mobitex_t *mobitex, uint8_t *block, uint8_t *list)
{
	int count = mobitex->tx_svp6_n, blocks, i;
	uint32_t addressed = 0;

	if (!count)
		return 0;
	blocks = (count + MOBITEX_SVP_LIST_MANS - 1) / MOBITEX_SVP_LIST_MANS;
	for (i = 0; i < blocks * MOBITEX_SVP_LIST_MANS; i++) {
		uint32_t man = mobitex->tx_svp6_list[i < count ? i : count - 1];

		osmo_store32be_ext(man, list + (size_t)i * MOBITEX_MAN_BYTES, MOBITEX_MAN_BYTES);
		addressed |= 1U << (man % MOBITEX_SVP_ADDRESSED_MOD);
	}
	if (mobitex->tx_svp6_g7)
		addressed |= MOBITEX_SVP6_G7;
	/* some terminals read the length in blocks, others in MANs (--svp6-count) */
	block[MOBITEX_SVP6_LIST_LENGTH] = (uint8_t)(mobitex_svp6_count_mans ? count : blocks);
	osmo_store32be(addressed, block + MOBITEX_SVP_ADDRESSED);
	return blocks;
}

/* Send a sweep of the type tx_svp_type; type 0 is a frame of the header only. */
static void mobitex_tx_svp(mobitex_t *mobitex)
{
	uint8_t stream[MOBITEX_SVP_MAX_BLOCKS * MOBITEX_DATA_BYTES] = { 0 };
	uint8_t *list = stream + MOBITEX_DATA_BYTES;
	int type = mobitex->tx_svp_type, list_blocks = 0, bits;

	if (!type) {
		bits = mobitex_tx_send(mobitex, MOBITEX_CFLAGS_HEADER_ONLY, NULL, 0);
		LOGP_CHAN(DDSP, LOGL_INFO, "TX SVP: type=%d, %d bits, %d samples.\n", type, bits,
			  mobitex->fsk_tx_buffer_length);
		return;
	}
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
	default:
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
	if (MPAK_HEADER_BYTES + payload_len > out_size)
		payload_len = out_size - MPAK_HEADER_BYTES;
	osmo_store32be_ext(sender, out + MPAK_SENDER, MOBITEX_MAN_BYTES);
	osmo_store32be_ext(addressee, out + MPAK_ADDRESSEE, MOBITEX_MAN_BYTES);
	out[MPAK_FLAGS] = flags;
	out[MPAK_CLASS_TYPE] = class_type;
	if (payload_len)
		memcpy(out + MPAK_HEADER_BYTES, payload, payload_len);
	return MPAK_HEADER_BYTES + payload_len;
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

	len = mobitex_mpak_build(mpak, sizeof(mpak), mobitex->tx_base_man, mobile_man, 0,
				 mpak_class_type(MPAK_CLASS_DTESERV, mpak_type), payload, payload_len);
	link_mpak_queue(mobitex, mobile_man, mpak, len);
	LOGP_CHAN(DDSP, LOGL_INFO, "DTESERV %s(type=%d) to MAN=%06X queued, %d payload bytes.\n",
		  mobitex_dteserv_name(mpak_type), mpak_type, mobile_man, payload_len);
}

/* Queue a LOGINGRA (login granted, MIS 8:34) to a mobile: its payload is the subscription MAN. */
static void mobitex_tx_logingra(mobitex_t *mobitex, uint32_t mobile_man)
{
	uint8_t payload[MOBITEX_MAN_BYTES];

	osmo_store32be_ext(mobile_man, payload, MOBITEX_MAN_BYTES);
	mobitex_tx_dteserv_mpak(mobitex, mobile_man, MPAK_DTE_LOGINGRA, payload, sizeof(payload));
}

/* Queue a LIVE (MIS dialogue 9.2) to a mobile: it may send user traffic again. */
static void mobitex_tx_live(mobitex_t *mobitex, uint32_t mobile_man)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "TX LIVE -> MAN=%06X\n", mobile_man);
	mobitex_tx_dteserv_mpak(mobitex, mobile_man, MPAK_DTE_LIVE, NULL, 0);
}

/* Queue a GROUPLIST (MIS dialogue 11.1) to a mobile: the group MANs it listens for, the number of
 * groups in the first byte, then the MANs. The list holds the All Terminals group only. */
static void mobitex_tx_grouplist(mobitex_t *mobitex, uint32_t mobile_man)
{
	uint8_t payload[1 + MOBITEX_MAN_BYTES];

	payload[0] = 1;
	osmo_store32be_ext(MOBITEX_ALL_TERMINALS_GROUP, payload + 1, MOBITEX_MAN_BYTES);
	LOGP_CHAN(DDSP, LOGL_NOTICE,
		  "TX GROUPLIST -> MAN=%06X (All-Terminals Group=7)\n", mobile_man);
	mobitex_tx_dteserv_mpak(mobitex, mobile_man, MPAK_DTE_GROUPLIST,
				payload, sizeof(payload));
}

/* ---- Transmitter: scheduling ---- */

/* Timings of the sweep (s) */
#define MOBITEX_SVP6_TIME_UNIT_S	0.25	/* the unit of CYCLE_TIME, TIME_TO_NEXT, TRANSACTION_TIME */
#define MOBITEX_SWEEP_FIRST_S		1.0	/* from the start to the first SVP6 */
#define MOBITEX_SWEEP_MARGIN_S		0.01	/* free time before the burst */
#define MOBITEX_SWEEP_LATE_S		0.05	/* an SVP6 later than this is logged */
/* Blocks of an SVP5 (one MAN), and of an SVP3 as the burst is planned: with a channel list of
 * one block or without one. */
#define MOBITEX_SVP5_BLOCKS		2
#define MOBITEX_SVP3_BLOCKS_LIST	2
#define MOBITEX_SVP3_BLOCKS_PLAIN	1

/* Plan the burst before the next SVP6: whether an SVP5 and an SVP3 go into it, and from when no
 * other frame may start, so that none runs into it (link_tx_until). Returns 1 when the burst
 * starts now. */
static int mobitex_sweep_plan(mobitex_t *mobitex, double now)
{
	double burst;
	int svp3_blocks = (mobitex->tx_dofreq || mobitex->tx_upfreq) ? MOBITEX_SVP3_BLOCKS_LIST
								      : MOBITEX_SVP3_BLOCKS_PLAIN;

	mobitex->sweep_svp5 = ((mobitex->sweep_count + 1) % mobitex->link.svp5_period == 0)
			      && link_svp5_target(mobitex);
	mobitex->sweep_svp3 = ((mobitex->sweep_count + 1) % mobitex->link.svp3_period == 0);
	burst = (mobitex->sweep_svp5 ? mobitex_frame_seconds(mobitex, MOBITEX_SVP5_BLOCKS) : 0.0)
	      + (mobitex->sweep_svp3 ? mobitex_frame_seconds(mobitex, svp3_blocks) : 0.0);
	mobitex->link_tx_until = mobitex->sweep_next - burst - MOBITEX_SWEEP_MARGIN_S;
	return now >= mobitex->link_tx_until;
}

/* Send the SVP6 with the battery saving mobiles that have traffic waiting, and set the time of
 * the next one; an FRI follows. */
static void mobitex_tx_svp6(mobitex_t *mobitex, double now)
{
	double cycle = mobitex->tx_cycle_time * MOBITEX_SVP6_TIME_UNIT_S;

	mobitex->tx_svp6_n = link_svp6_list(mobitex, mobitex->tx_svp6_list, MOBITEX_SVP6_LIST_MANS,
					    &mobitex->tx_svp6_g7);
	mobitex->tx_svp6_num = mobitex->sweep_count & MOBITEX_SVP6_NUM_MASK;
	mobitex->tx_svp_type = MOBITEX_SVP6;
	mobitex_tx_svp(mobitex);
	if (mobitex->tx_svp6_n) {
		LOGP_CHAN(DDSP, LOGL_INFO, "SVP6 lists %d mobile(s) with traffic waiting, first MAN=%06X%s.\n",
			  mobitex->tx_svp6_n, mobitex->tx_svp6_list[0], mobitex->tx_svp6_g7 ? " (G7)" : "");
		link_svp6_sent(mobitex, mobitex->tx_svp6_list, mobitex->tx_svp6_n);
	}
	if (now - mobitex->sweep_next > MOBITEX_SWEEP_LATE_S)
		LOGP_CHAN(DDSP, LOGL_NOTICE, "SVP6 %.0f ms late.\n", (now - mobitex->sweep_next) * MOBITEX_MS_PER_S);
	mobitex->sweep_count++;
	mobitex->sweep_next += cycle;
	while (mobitex->sweep_next <= now)
		mobitex->sweep_next += cycle;
	mobitex->sweep_state = MOBITEX_SWEEP_BETWEEN;
	mobitex->link_tx_until = 0.0;
	mobitex->tx_fri_pending = 1;
}

/* The sweep for battery saving mobiles (MASC 7.2): an SVP6 every CYCLE_TIME on a fixed grid of
 * the TX clock, never early, because a sleeping mobile wakes for it. Right before it, while the
 * sleeping mobiles are awake, a burst: an SVP5 polling a mobile the network has made inactive
 * (every --svp5-period-th SVP6) and an SVP3 with their link parameters (every
 * --svp3-period-th). Returns 1 if it sent a frame. */
static int mobitex_tx_sweep(mobitex_t *mobitex)
{
	double now = mobitex->link_now;

	if (!mobitex->sweep_next) {
		mobitex->sweep_next = now + MOBITEX_SWEEP_FIRST_S;
		mobitex->sweep_svp1_next = now;
	}
	if (mobitex->sweep_state == MOBITEX_SWEEP_BETWEEN) {
		if (!mobitex_sweep_plan(mobitex, now))
			return 0;
		mobitex->sweep_state = MOBITEX_SWEEP_BURST;
	}
	mobitex->link_tx_until = now;
	if (mobitex->sweep_svp5) {
		mobitex->sweep_svp5 = 0;
		mobitex->tx_svp5_man = link_svp5_target(mobitex);
		if (mobitex->tx_svp5_man) {
			mobitex->tx_svp_type = MOBITEX_SVP5;
			mobitex_tx_svp(mobitex);
			link_svp5_sent(mobitex, mobitex->tx_svp5_man, mobitex_frame_seconds(mobitex, MOBITEX_SVP5_BLOCKS));
			return 1;
		}
	}
	if (mobitex->sweep_svp3) {
		mobitex->sweep_svp3 = 0;
		mobitex->tx_svp_type = MOBITEX_SVP3;
		mobitex_tx_svp(mobitex);
		return 1;
	}
	if (now < mobitex->sweep_next)
		return 0;
	mobitex_tx_svp6(mobitex, now);
	return 1;
}

/* The free cycle (s): from the FRI head, the larger of the random and the free slots; a terminal
 * may count either. */
#define MOBITEX_FREE_CYCLE_LEAD_S	0.038	/* some terminals' slot 0 starts this long after the FRI head */

static int mobitex_free_cycle_slots(const mobitex_t *mobitex)
{
	return mobitex->tx_free_slots > mobitex->tx_rand_slots ? mobitex->tx_free_slots : mobitex->tx_rand_slots;
}

/* The FRI due after a sweep. It opens the uplink to every mobile, so it is sent only when no
 * answer, granted MRM or repair is due on the uplink during the free cycle and no access request
 * waits for its grant; while a downlink frame waits, at most every --fri-interval. Then the
 * free-cycle window opens, in which the base sends fillers. */
static void mobitex_tx_fri_due(mobitex_t *mobitex)
{
	double frame_s = mobitex_frame_seconds(mobitex, 1);
	double cycle_s = (double)mobitex_free_cycle_slots(mobitex) * mobitex->tx_slot_length
			 * MOBITEX_SLOT_UNIT_MS / MOBITEX_MS_PER_S;
	double slot_s;

	if (!link_fits(mobitex, frame_s) || !link_uplink_free(mobitex, NULL, frame_s, cycle_s)
	 || link_grant_pending(mobitex))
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
		  mobitex->tx_silence_timer * MOBITEX_MS_PER_S, mobitex->tx_rand_slots, (int)(slot_s * MOBITEX_MS_PER_S));
}

/* In the free-cycle window: a filler while it lasts. Returns 1 if it sent one. */
static int mobitex_tx_free_cycle(mobitex_t *mobitex, double elapsed)
{
	mobitex->tx_silence_timer -= elapsed;
	if (mobitex->tx_silence_timer <= 0) {
		mobitex->tx_silence_pending = 0;
		LOGP_CHAN(DDSP, LOGL_DEBUG, "Free-cycle window closed.\n");
		return 0;
	}
	mobitex_tx_filler(mobitex);
	return 1;
}

/* With channel orders on, every 4th sweep between the SVP6 is an SVP2 */
#define MOBITEX_SVP2_EVERY	4

/* Between the SVP6: an SVP1 every --svp-interval for the mobiles in normal mode, when it ends
 * before the sweep's burst; an FRI follows. */
static void mobitex_tx_svp1_due(mobitex_t *mobitex)
{
	if (mobitex->link_now < mobitex->sweep_svp1_next || !link_fits(mobitex, mobitex_frame_seconds(mobitex, 1)))
		return;
	mobitex->tx_svp_type = (mobitex_svp2_orders && ++mobitex->tx_svp_seq % MOBITEX_SVP2_EVERY == 0)
			       ? MOBITEX_SVP2 : MOBITEX_SVP1;
	mobitex_tx_svp(mobitex);
	mobitex->sweep_svp1_next = mobitex->link_now + mobitex->tx_svp_interval;
	mobitex->tx_fri_pending = 1;
}

/* ---- Transmitter: mobile mode ---- */

/* The wait after an access request before it is repeated: at least this, plus up to the spread */
#define MOBITEX_ACCESS_BACKOFF_MIN_S		0.1
#define MOBITEX_ACCESS_BACKOFF_SPREAD_MS	900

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
		blocks = (MOBITEX_LC_BYTES + MPAK_HEADER_BYTES + mobitex->msg_list->data_length + MOBITEX_DATA_BYTES - 1)
			 / MOBITEX_DATA_BYTES;
	}
	memset(&lc, 0, sizeof(lc));
	lc.man = man;
	lc.frame_id = frame_type;
	lc.block_length = 1;
	mobitex_build_link_control(&lc, block);
	block[MOBITEX_ABD_BLOCKS] = (uint8_t)blocks;
	block[MOBITEX_ABD_ATTEMPT] = (uint8_t)mobitex->tx_access_retries;
	bits = mobitex_tx_send(mobitex, 0, block, 1);
	LOGP_CHAN(DDSP, LOGL_INFO, "TX Access Request: %s (0x%02X) MAN=%06X %d blocks attempt %d, %d bits, %d samples.\n",
		  mobitex_frametype_name(frame_type), frame_type, man, blocks, mobitex->tx_access_retries, bits,
		  mobitex->fsk_tx_buffer_length);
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

	/* The link layer's timers first. Then the sweep, whose burst and SVP6 keep their time; then
	 * the link layer's frames (answers, grants, repairs, MRMs), each only when the answer it asks
	 * for meets no other uplink transmission. With an FRI due, the link layer starts nothing that
	 * keeps the uplink busy. */
	link_timers(mobitex, elapsed);
	mobitex_gw_drain();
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
	mobitex_tx_svp1_due(mobitex);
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
		LOGP(DDSP, LOGL_ERROR, "MPAK of %d bytes for MAN=%06X is too long for one MRM, dropped.\n", len, dest_man);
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
			       (uint8_t)((ts & MPAK_TRAFFIC_STATE_MASK) << MPAK_TRAFFIC_STATE_SHIFT), class_type, payload, len);
	LOGP(DDSP, LOGL_NOTICE, "MPAK from MAN=%06X to MAN=%06X returned to its sender, traffic state %d.\n",
	     sender_man, addressee_man, ts & MPAK_TRAFFIC_STATE_MASK);
	link_mpak_queue(mobitex, sender_man, mpak, n);
}

/* The longest text of a text MPAK that fits into one MRM */
#define MOBITEX_TEXT_MAX_BYTES	(MOBITEX_MPAK_MAX_BYTES - MPAK_HEADER_BYTES - MPAK_TIME_BYTES)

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
	if (length > MOBITEX_TEXT_MAX_BYTES)
		length = MOBITEX_TEXT_MAX_BYTES;
	if (mobitex_is_mobile_mode(mobitex))
		mobitex_text_queue_mobile(mobitex, dest_man, text, length);
	else
		mobitex_text_queue(mobitex, dest_man, text, length);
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
