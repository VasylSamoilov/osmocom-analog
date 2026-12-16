/* Mobitex main
 *
 * CLI option handling and transceiver lifecycle.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/main_mobile.h"
#include "../liboptions/options.h"
#include "../libfm/fm.h"
#include "mobitex.h"
#include "dsp.h"
#include "frame.h"
#include "gateway.h"
#include "../libmobile/msg_fifo.h"

static int tx = 0;
static int rx = 1;
static double rx_frequency = 0.0;
static double tx_frequency = 0.0;
static int fbi = 4;
static int rx_channel = -1;
static int tx_channel = -1;
static double deviation = 2000.0;
static double polarity = 1.0;
static int scrambling = 1;
static int ramnet = 1;
static const char *direction = "base";
static int baudrate = 8000;
static int frsync_index = 1;  /* Default: index 1 = 0xB433 (US RAM Mobile Data / BellSouth) */
static int base_id = 0;
static int area_id = 0;
static uint32_t base_man = 1;
static double svp_interval = 0.5;
static int svp_type = 1;

/* SVP1/SVP3 parameters (roaming + link, base station broadcasts to mobiles) */
static int txpow = 0;
static int rssi_proc = 1;
static int rssi_period = 5;
static int scan_time = 5;   /* real RAM: 5 (×100ms = 500ms) */
static int bad_base = 9;    /* real RAM: 9 dBuV */
static int good_base = 9;   /* real RAM: 9 dBuV */
static int better_base = 5; /* real RAM: 5 dBuV */
static int upfreq_ch = 0;
static int dofreq_ch = 0;

/* SVP6 parameters (battery-saving mode only), as the Palm VII uses them:
 *   byte 7  (cycle_time)         (meaning not known)
 *   byte 8  (time_to_next)       the cycle: sync timer
 *            8 x 0.75 s + 5 s, leave-current timer; 0 means 39
 *   byte 9  (transaction_time)   TRANSACTION_TIME x 250 ms; 0 means 40
 *   byte 10 (eval_current)       (meaning not known)
 *   byte 11 (eval_others)        (meaning not known)
 *   byte 13 bits 7-4 (deep_sleep_inhibit) (meaning not known)
 * The real network's values were not captured; these are the old defaults. */
static int cycle_time = 40;
static int time_to_next = 39;
static int transaction_time = 48;
static int eval_current = 60;
static int eval_others = 3;
static int deep_sleep_inhibit = 5;

/* FRI parameters (base station free cycle); max_rep goes in SVP1/SVP3 */
static int slot_length = 17;
static int free_slots = 5;
static int rand_slots = 5;
static int max_rep = 3;
static int max_access = 1;
static int timeout_sec = 10;
static double fri_interval = 2.0;
static const char *gateway = NULL;
static const char *msg_fifo_path = NULL;
static const char *msg_fifo_file = NULL;
static msg_fifo_t msg_fifo;
static const char *gateway_bind = NULL;
static uint32_t gateway_man = MOBITEX_GW_MAN_DEFAULT;
static uint32_t gateway_ip_man = MOBITEX_GW_IP_MAN_DEFAULT;
static uint32_t gateway_act_man = MOBITEX_GW_ACT_MAN_DEFAULT;
static const char *gateway_tun = NULL;
static const char *gateway_term = NULL;
static uint32_t gateway_term_man[8];
static int gateway_term_mans = 0;

void print_help(const char *arg0)
{
	main_mobile_print_help(arg0, "--rx-freq <MHz> | --rx-channel <num> --fbi <code>");
	printf("\nFrequency options (Mobitex is FDD — TX and RX use separate frequencies):\n");
	printf(" -T --tx\n");
	printf("        Enable transmitter.\n");
	printf(" -R --rx\n");
	printf("        Enable receiver. (default)\n");
	printf("    --rx-freq <MHz>\n");
	printf("        Receive frequency in MHz (what this instance listens on).\n");
	printf("    --tx-freq <MHz>\n");
	printf("        Transmit frequency in MHz (what this instance transmits on).\n");
	printf("    --fbi <code>\n");
	printf("        Frequency Band Identification for channel number lookup (default %d).\n", fbi);
	printf("        0=800MHz (819+ch*6.25kHz), 3=400MHz (380+ch*12.5kHz),\n");
	printf("        4=900MHz (890+ch*12.5kHz), 5=400MHz (380+ch*12.5kHz).\n");
	printf("    --rx-channel <number>\n");
	printf("        RX channel number (0-8191). Computes RX frequency from FBI.\n");
	printf("    --tx-channel <number>\n");
	printf("        TX channel number (0-8191). Computes TX frequency from FBI.\n");
	printf("\n");
	printf("    Channel number examples (FBI 4, 900 MHz, BellSouth/RAM):\n");
	printf("        ch 3661 = 935.7625 MHz (downlink, base station transmits)\n");
	printf("        ch  541 = 896.7625 MHz (uplink, base station receives)\n");
	printf("        Duplex offset: 3120 channels = 39 MHz\n");
	printf("    To monitor a base station downlink (RX-only, default):\n");
	printf("        mobitex --rx-channel 3661 --fbi 4\n");
	printf("    To operate as base station (TX on downlink, RX on uplink):\n");
	printf("        mobitex -T -R --tx-channel 3661 --rx-channel 541 --fbi 4\n");
	printf("\nModulation options:\n");
	printf(" -D --deviation <Hz>\n");
	printf("        FSK deviation in Hz (default %.0f).\n", deviation);
	printf(" -P --polarity -1 | negative | 1 | positive\n");
	printf("        FSK polarity (default positive).\n");
	printf("\nProtocol options:\n");
	printf("    --scrambling 0 | 1\n");
	printf("        Enable/disable bit scrambling (default %d).\n", scrambling);
	printf("    --ramnet 0 | 1\n");
	printf("        Enable/disable RAMnet CFlags checking (default %d).\n", ramnet);
	printf("    --direction base | mobile\n");
	printf("        Expected transmission direction (default %s).\n", direction);
	printf("    --baud 8000 | 1200\n");
	printf("        Baud rate (default %d).\n", baudrate);
	printf("    --frsync <index>\n");
	printf("        Frame sync index 0-17, -1=any (default %d = 0xB433 US RAM).\n", frsync_index);
	printf("\nTX options (base station mode):\n");
	printf("    --base-id <id>\n");
	printf("        6-bit Base ID for TX headers 0-63 (default %d).\n", base_id);
	printf("    --area-id <id>\n");
	printf("        6-bit Area ID for TX headers 0-63 (default %d).\n", area_id);
	printf("    --base-man <hex>\n");
	printf("        24-bit MAN of the network: sender of DTESERV and text MPAKs; the Palm takes\n");
	printf("        DTESERV only from MAN 1 (default %06X).\n", base_man);
	printf("    --svp-interval <seconds>\n");
	printf("        Seconds between SVP frames when idle (default %.1f).\n", svp_interval);
	printf("    --svp-type <type>\n");
	printf("        Initial sweep type 0-6 (default %d). Then the rotation SVP1, SVP6, SVP3,\n", svp_type);
	printf("        SVP2 (SVP1 without --upfreq/--dofreq), and an SVP5 before an SVP6 when a\n");
	printf("        mobile is polled.\n");
	printf("    --txpow <dB>\n");
	printf("        TX power reduction for mobiles, 0-255 dB (default %d).\n", txpow);
	printf("    --rssi-proc <0|1>\n");
	printf("        RSSI measurement method: 0=FRAME, 1=Continuous (default %d, SVP1/SVP3).\n", rssi_proc);
	printf("    --rssi-period <n>\n");
	printf("        Roaming algorithm time, n×20ms (default %d, SVP1/SVP3).\n", rssi_period);
	printf("    --scan-time <n>\n");
	printf("        Scan time for surrounding channels, n×100ms (default %d, SVP1/SVP3).\n", scan_time);
	printf("    --bad-base <n>\n");
	printf("        Lowest usable signal threshold dBµV (default %d, SVP1/SVP3).\n", bad_base);
	printf("    --good-base <n>\n");
	printf("        Acceptable signal threshold dBµV (default %d, SVP1/SVP3).\n", good_base);
	printf("    --better-base <n>\n");
	printf("        Signal improvement threshold for roaming dB (default %d, SVP1/SVP3).\n", better_base);
	printf("    --upfreq <channel>\n");
	printf("        Uplink channel number for SVP2/4 (default %d).\n", upfreq_ch);
	printf("    --svp3-channel <downlink channel>[,<uplink channel>]\n");
	printf("        A neighbour base's channel for the SVP3 channel list, after our own (up to 30,\n");
	printf("        repeat the option). Palms keep the list and scan these channels first.\n");
	printf("        The uplink (default: downlink - 3120) is ignored by the Palm VII/VIIx.\n");
	printf("    --dofreq <channel>\n");
	printf("        Downlink channel number for SVP2/4 (default %d).\n", dofreq_ch);
	printf("    --cycle-time <n>\n");
	printf("        SVP6 byte 7, PA07 CYCLE_TIME (meaning not known; default %d).\n", cycle_time);
	printf("    --time-to-next <n>\n");
	printf("        SVP6 byte 8 (Palm: its battery-saving cycle, sync timer n×0.75s + 5s;\n"
	       "        0 means 39; default %d).\n", time_to_next);
	printf("    --transaction-time <n>\n");
	printf("        SVP6 byte 9, TRANSACTION_TIME: awake after a transaction, n×250ms\n"
	       "        (0 means 40; default %d).\n", transaction_time);
	printf("    --eval-current <n>\n");
	printf("        SVP6 byte 10 (meaning not known; default %d).\n", eval_current);
	printf("    --eval-others <n>\n");
	printf("        SVP6 byte 11 (meaning not known; default %d).\n", eval_others);
	printf("    --deep-sleep-inhibit <n>\n");
	printf("        SVP6 byte 13 bits 7-4, 0-15 (meaning not known; default %d).\n", deep_sleep_inhibit);
	printf("    --slot-length <n>\n");
	printf("        FRI slot length in units of 32/bitrate (default %d).\n", slot_length);
	printf("    --free-slots <n>\n");
	printf("        FRI byte 7 FREE_SLOTS, not used by the Palm (default %d).\n", free_slots);
	printf("    --rand-slots <n>\n");
	printf("        FRI byte 6: slots a mobile draws its random slot from; also the length\n");
	printf("        of the free cycle (default %d).\n", rand_slots);
	printf("    --max-rep <n>\n");
	printf("        MAX_REP (MOB), SVP1/SVP3 byte 11: how often a mobile tries an MRM or ABD\n");
	printf("        before it gives up (default %d).\n", max_rep);
	printf("    --base-max-rep <n>\n");
	printf("        MAX_REP BAS: repetitions of a downlink MPAK without answer before it has\n");
	printf("        failed and goes back to its sender or to the mailbox (default %d).\n", mobitex_link_defaults.base_max_rep);
	printf("    --ack-timeout <seconds>\n");
	printf("        Wait for a mobile's answer after the end of a frame before repeating\n");
	printf("        (implementation choice: the Palm counts in FRIs, not time; default %.1f).\n", mobitex_link_defaults.ack_timeout);
	printf("    --pending-queue <n>\n");
	printf("        BASE STATION PENDING QUEUE: MPAKs waiting at the base in all; more go back\n");
	printf("        to the sender with traffic state CONGEST (default %d, MIS: 1-10000).\n", mobitex_link_defaults.pending_queue);
	printf("    --mobile-queue <n>\n");
	printf("        BASE STATION INDIVIDUAL MOBILE QUEUE: MPAKs waiting for one mobile\n");
	printf("        (default %d, MIS: 1-100). A web page takes one per 512-byte datagram.\n", mobitex_link_defaults.mobile_queue);
	printf("    --akt-threshold <n>\n");
	printf("        <AKT> SUBSTITUTION THRESHOLD: failed MPAKs in a row from which the base tests\n");
	printf("        the mobile with an AKT before the next MPAK, 0 = off (default %d).\n", mobitex_link_defaults.akt_threshold);
	printf("    --inactivation-threshold <n>\n");
	printf("        INACTIVATION THRESHOLD: failed MPAKs in a row that make a mobile inactive\n");
	printf("        (default %d).\n", mobitex_link_defaults.inactivation);
	printf("    --max-atd-rep <n>\n");
	printf("        MAXIMUM ATD/REB REPETITIONS: ATDs, REBs and RESs sent again (default %d).\n", mobitex_link_defaults.max_atd_rep);
	printf("    --mailbox\n");
	printf("        The mobiles subscribe to the network mailbox: an MPAK with MAILBOX_F that\n");
	printf("        cannot be delivered is kept until the mobile is active again.\n");
	printf("    --mailbox-time <minutes>\n");
	printf("        How long the mailbox keeps an MPAK (default %.0f).\n", mobitex_link_defaults.mailbox_time / 60.0);
	printf("    --mailbox-size <n>\n");
	printf("        MPAKs the mailbox keeps per mobile (default %d).\n", mobitex_link_defaults.mailbox_size);
	printf("    --ul-delay <ms>\n");
	printf("        Start value of the shift from the end of a frame to the mobile's answer on the\n");
	printf("        uplink: radio, SDR and processing latency both ways plus the mobile's\n");
	printf("        turnaround. Then measured from the answers (default %.0f).\n", mobitex_link_defaults.ul_delay * 1000.0);
	printf("    --ul-slack <ms>\n");
	printf("        Start value of the margin around that shift; then three mean deviations of\n");
	printf("        the measured shift, at least 50 ms (default %.0f).\n", mobitex_link_defaults.ul_slack * 1000.0);
	printf("    --max-access <n>\n");
	printf("        Max blocks in MRM without access request (default %d).\n", max_access);
	printf("    --timeout <seconds>\n");
	printf("        Access timeout in seconds (default %d). Not sent: FRI byte 11 stays 0,\n", timeout_sec);
	printf("        as on the real network.\n");
	printf("    --fri-interval <seconds>\n");
	printf("        An FRI (free cycle) follows every SVP, but waits while downlink frames wait\n");
	printf("        for the uplink, at most this long since the last one (s, 0.5..30, default %.1f).\n", fri_interval);
	printf("    --fifo <path>\n");
	printf("        Make a FIFO for text messages to the mobiles: write \"<MAN>,<text>\" lines\n");
	printf("        (MAN in hex, e.g. 01ABCD; 7 = the All Terminals Group). Sent as TEXT MPAKs\n");
	printf("        from the base MAN with MAILBOX_F (kept for an inactive mobile with --mailbox).\n");
	printf("    --fifo-file <file>\n");
	printf("        Read those lines from a file instead (no FIFO is made).\n");
	printf("    --svp5-period <n>\n");
	printf("        <SVP5> PERIOD: an SVP5 polling a mobile the network inactivated goes before\n");
	printf("        every n-th SVP6 (odd, 1..15, default %d).\n", mobitex_link_defaults.svp5_period);
	printf("    --svp3-period <n>\n");
	printf("        <SVP3> PERIOD: an SVP3 (the battery-saving mobiles' link parameters) goes\n");
	printf("        before every n-th SVP6 (odd, 1..15, default %d).\n", mobitex_link_defaults.svp3_period);
	printf("    --svp5-timeout <minutes>\n");
	printf("        <SVP5> TIMEOUT: how long such a mobile is polled (default %.0f).\n", mobitex_link_defaults.svp5_timeout / 60.0);
	printf("    --group-reps <n>\n");
	printf("        Transmissions of a message to a group MAN, which is not acknowledged\n");
	printf("        (default %d).\n", mobitex_link_defaults.group_reps);
	printf("    --gateway <host:port>\n");
	printf("        Pass the Palm's CUDP packets (HPDATA to the gateway MAN) to a UDP server and\n");
	printf("        its datagrams back, and tell it which of its datagrams the network returned\n");
	printf("        (see gateway.c for the datagram layouts). Default: off.\n");
	printf("    --gateway-bind <host:port>\n");
	printf("        Local address of the gateway socket (default: any).\n");
	printf("    --gateway-man <MAN>\n");
	printf("        MAN the gateway answers for (default 0x%06X, the Palm.Net proxy 10.1.134.165).\n", MOBITEX_GW_MAN_DEFAULT);
	printf("    --gateway-ip-man <MAN>\n");
	printf("        MAN of the raw IP gateway (HPDATA HPID 5, Palm VII; default 0x%06X).\n", MOBITEX_GW_IP_MAN_DEFAULT);
	printf("    --gateway-act-man <MAN>\n");
	printf("        MAN whose HPDATA goes to the server as it is: where a Palm VII/VIIx without a MAN\n");
	printf("        of its own sends its activation request (default 0x%06X, 0 = none).\n", MOBITEX_GW_ACT_MAN_DEFAULT);
	printf("    --svp6-count blocks|mans\n");
	printf("        SVP6 byte 12, the traffic list's length: in list blocks (default; a Palm VII\n");
	printf("        reads blocks) or in MANs (a BlackBerry 950 reads MANs and with blocks checks\n");
	printf("        only the first few listed mobiles; a Palm reading MANs only stays awake more).\n");
	printf("    --revision-info <n>\n");
	printf("        REVISION INFO in SVP1/SVP3 and FRI byte 17 (default 0). Nonzero turns on the\n");
	printf("        extended battery saving protocol: mobiles answer with short ACKs (<SBF_ACK>)\n");
	printf("        and send LOWPOWER MPAKs; a BlackBerry 950 does. The Palm VII's short ACK is\n");
	printf("        assumed to be the same form (not tested on a real Palm).\n");
	printf("    --gateway-term <host:port>\n");
	printf("        Pass every MPAK addressed to the terminal gateway MAN to this UDP server and\n");
	printf("        send its answers (a BlackBerry's mail gateway: tools/mobitex/bramble). Default: off.\n");
	printf("    --gateway-term-man <MAN>\n");
	printf("        A MAN of the terminal gateway (repeat for more, up to 8; default 0x%06X, the\n", MOBITEX_GW_TERM_MAN_DEFAULT);
	printf("        BlackBerry mail gateway, and 0x%06X, where a BlackBerry registers).\n", MOBITEX_GW_TERM_REG_MAN_DEFAULT);
	printf("    --gateway-tun <device>\n");
	printf("        Route the Palm's IP (TCP, UDP, ICMP; all but the proxy's CTP) through this TUN\n");
	printf("        device of the host; the Palms are 10.<MAN>. Create it first, e.g.:\n");
	printf("          sudo ip tuntap add dev mbx0 mode tun user $USER\n");
	printf("          sudo ip addr add 10.255.255.254 peer 10.0.0.0/8 dev mbx0\n");
	printf("          sudo ip link set mbx0 mtu 512 up\n");
	main_mobile_print_station_id();
	main_mobile_print_hotkeys();
}

#define OPT_RX_FREQ     256
#define OPT_TX_FREQ     257
#define OPT_SCRAMBLING  258
#define OPT_RAMNET      259
#define OPT_DIRECTION   260
#define OPT_BAUD        261
#define OPT_FRSYNC      262
#define OPT_BASE_ID     263
#define OPT_AREA_ID     264
#define OPT_BASE_MAN    270
#define OPT_SVP_INT     265
#define OPT_SVP_TYPE    266
#define OPT_FBI         267
#define OPT_RX_CHANNEL  268
#define OPT_TX_CHANNEL  269
#define OPT_TXPOW       271
#define OPT_RSSI_PROC   272
#define OPT_RSSI_PERIOD 273
#define OPT_SCAN_TIME   274
#define OPT_BAD_BASE    275
#define OPT_GOOD_BASE   276
#define OPT_BETTER_BASE 277
#define OPT_UPFREQ      278
#define OPT_DOFREQ      279
#define OPT_SLOT_LEN    280
#define OPT_FREE_SLOTS  281
#define OPT_RAND_SLOTS  282
#define OPT_MAX_REP     283
#define OPT_MAX_ACCESS  284
#define OPT_TIMEOUT     285
#define OPT_FRI_INT     286
#define OPT_CYCLE_TIME  287
#define OPT_TIME_TO_NEXT 288
#define OPT_TRANS_TIME  289
#define OPT_EVAL_CUR    290
#define OPT_EVAL_OTH    291
#define OPT_DEEP_SLEEP  292
#define OPT_GATEWAY     293
#define OPT_GATEWAY_BIND 294
#define OPT_GATEWAY_MAN 295
#define OPT_GATEWAY_IP_MAN 296
#define OPT_BASE_MAX_REP 303
#define OPT_ACK_TIMEOUT 304
#define OPT_PENDING_Q   305
#define OPT_MOBILE_Q    306
#define OPT_AKT_THRESH  307
#define OPT_INACT_THRESH 308
#define OPT_MAX_ATD_REP 309
#define OPT_MAILBOX     310
#define OPT_MAILBOX_TIME 311
#define OPT_MAILBOX_SIZE 312
#define OPT_UL_GUARD    313
#define OPT_FIFO        314
#define OPT_FIFO_FILE   315
#define OPT_GROUP_REPS  316
#define OPT_UL_SLACK    317
#define OPT_SVP5_PERIOD 318
#define OPT_SVP5_TIMEOUT 319
#define OPT_SVP3_PERIOD 320
#define OPT_GATEWAY_ACT_MAN 321
#define OPT_GATEWAY_TUN 323
#define OPT_GATEWAY_TERM 324
#define OPT_GATEWAY_TERM_MAN 325
#define OPT_REVISION_INFO 326
#define OPT_SVP6_COUNT 327
#define OPT_SVP3_CHANNEL 322

static void add_options(void)
{
	main_mobile_add_options();
	option_add('T', "tx", 0);
	option_add('R', "rx", 0);
	option_add(OPT_RX_FREQ, "rx-freq", 1);
	option_add(OPT_TX_FREQ, "tx-freq", 1);
	option_add('D', "deviation", 1);
	option_add('P', "polarity", 1);
	option_add(OPT_SCRAMBLING, "scrambling", 1);
	option_add(OPT_RAMNET, "ramnet", 1);
	option_add(OPT_DIRECTION, "direction", 1);
	option_add(OPT_BAUD, "baud", 1);
	option_add(OPT_FRSYNC, "frsync", 1);
	option_add(OPT_BASE_ID, "base-id", 1);
	option_add(OPT_AREA_ID, "area-id", 1);
	option_add(OPT_BASE_MAN, "base-man", 1);
	option_add(OPT_SVP_INT, "svp-interval", 1);
	option_add(OPT_SVP_TYPE, "svp-type", 1);
	option_add(OPT_FBI, "fbi", 1);
	option_add(OPT_RX_CHANNEL, "rx-channel", 1);
	option_add(OPT_TX_CHANNEL, "tx-channel", 1);
	option_add(OPT_TXPOW, "txpow", 1);
	option_add(OPT_RSSI_PROC, "rssi-proc", 1);
	option_add(OPT_RSSI_PERIOD, "rssi-period", 1);
	option_add(OPT_SCAN_TIME, "scan-time", 1);
	option_add(OPT_BAD_BASE, "bad-base", 1);
	option_add(OPT_GOOD_BASE, "good-base", 1);
	option_add(OPT_BETTER_BASE, "better-base", 1);
	option_add(OPT_UPFREQ, "upfreq", 1);
	option_add(OPT_DOFREQ, "dofreq", 1);
	option_add(OPT_SVP3_CHANNEL, "svp3-channel", 1);
	option_add(OPT_SLOT_LEN, "slot-length", 1);
	option_add(OPT_FREE_SLOTS, "free-slots", 1);
	option_add(OPT_RAND_SLOTS, "rand-slots", 1);
	option_add(OPT_MAX_REP, "max-rep", 1);
	option_add(OPT_MAX_ACCESS, "max-access", 1);
	option_add(OPT_BASE_MAX_REP, "base-max-rep", 1);
	option_add(OPT_ACK_TIMEOUT, "ack-timeout", 1);
	option_add(OPT_PENDING_Q, "pending-queue", 1);
	option_add(OPT_MOBILE_Q, "mobile-queue", 1);
	option_add(OPT_AKT_THRESH, "akt-threshold", 1);
	option_add(OPT_INACT_THRESH, "inactivation-threshold", 1);
	option_add(OPT_MAX_ATD_REP, "max-atd-rep", 1);
	option_add(OPT_MAILBOX, "mailbox", 0);
	option_add(OPT_MAILBOX_TIME, "mailbox-time", 1);
	option_add(OPT_MAILBOX_SIZE, "mailbox-size", 1);
	option_add(OPT_UL_GUARD, "ul-delay", 1);
	option_add(OPT_UL_SLACK, "ul-slack", 1);
	option_add(OPT_TIMEOUT, "timeout", 1);
	option_add(OPT_FRI_INT, "fri-interval", 1);
	option_add(OPT_CYCLE_TIME, "cycle-time", 1);
	option_add(OPT_TIME_TO_NEXT, "time-to-next", 1);
	option_add(OPT_TRANS_TIME, "transaction-time", 1);
	option_add(OPT_EVAL_CUR, "eval-current", 1);
	option_add(OPT_EVAL_OTH, "eval-others", 1);
	option_add(OPT_DEEP_SLEEP, "deep-sleep-inhibit", 1);
	option_add(OPT_GATEWAY, "gateway", 1);
	option_add(OPT_GATEWAY_BIND, "gateway-bind", 1);
	option_add(OPT_GATEWAY_MAN, "gateway-man", 1);
	option_add(OPT_GATEWAY_IP_MAN, "gateway-ip-man", 1);
	option_add(OPT_GATEWAY_ACT_MAN, "gateway-act-man", 1);
	option_add(OPT_GATEWAY_TUN, "gateway-tun", 1);
	option_add(OPT_GATEWAY_TERM, "gateway-term", 1);
	option_add(OPT_GATEWAY_TERM_MAN, "gateway-term-man", 1);
	option_add(OPT_REVISION_INFO, "revision-info", 1);
	option_add(OPT_SVP6_COUNT, "svp6-count", 1);
	option_add(OPT_FIFO, "fifo", 1);
	option_add(OPT_FIFO_FILE, "fifo-file", 1);
	option_add(OPT_GROUP_REPS, "group-reps", 1);
	option_add(OPT_SVP5_PERIOD, "svp5-period", 1);
	option_add(OPT_SVP5_TIMEOUT, "svp5-timeout", 1);
	option_add(OPT_SVP3_PERIOD, "svp3-period", 1);
}

static int handle_options(int short_option, int argi, char **argv)
{
	switch (short_option) {
	case 'T':
		tx = 1;
		break;
	case 'R':
		rx = 1;
		break;
	case OPT_RX_FREQ:
		rx_frequency = atof(argv[argi]) * 1e6; /* MHz to Hz */
		break;
	case OPT_TX_FREQ:
		tx_frequency = atof(argv[argi]) * 1e6; /* MHz to Hz */
		break;
	case 'D':
		deviation = atof(argv[argi]);
		break;
	case 'P':
		if (argv[argi][0] == 'n' || argv[argi][0] == 'N')
			polarity = -1.0;
		else if (argv[argi][0] == 'p' || argv[argi][0] == 'P')
			polarity = 1.0;
		else if (atoi(argv[argi]) == -1)
			polarity = -1.0;
		else if (atoi(argv[argi]) == 1)
			polarity = 1.0;
		else {
			fprintf(stderr, "Given polarity is not positive nor negative, use '-h' for help.\n");
			return -EINVAL;
		}
		break;
	case OPT_SCRAMBLING:
		scrambling = atoi(argv[argi]);
		break;
	case OPT_RAMNET:
		ramnet = atoi(argv[argi]);
		break;
	case OPT_DIRECTION:
		direction = argv[argi];
		break;
	case OPT_BAUD:
		baudrate = atoi(argv[argi]);
		if (baudrate != 8000 && baudrate != 1200) {
			fprintf(stderr, "Baud rate must be 8000 or 1200.\n");
			return -EINVAL;
		}
		break;
	case OPT_FRSYNC:
		frsync_index = atoi(argv[argi]);
		break;
	case OPT_BASE_ID:
		base_id = atoi(argv[argi]);
		break;
	case OPT_AREA_ID:
		area_id = atoi(argv[argi]);
		break;
	case OPT_BASE_MAN:
		base_man = (uint32_t)strtoul(argv[argi], NULL, 16);
		break;
	case OPT_SVP_INT:
		svp_interval = atof(argv[argi]);
		break;
	case OPT_SVP_TYPE:
		svp_type = atoi(argv[argi]);
		break;
	case OPT_FBI:
		fbi = atoi(argv[argi]);
		break;
	case OPT_RX_CHANNEL:
		rx_channel = atoi(argv[argi]);
		break;
	case OPT_TX_CHANNEL:
		tx_channel = atoi(argv[argi]);
		break;
	case OPT_TXPOW:
		txpow = atoi(argv[argi]);
		break;
	case OPT_RSSI_PROC:
		rssi_proc = atoi(argv[argi]);
		break;
	case OPT_RSSI_PERIOD:
		rssi_period = atoi(argv[argi]);
		break;
	case OPT_SCAN_TIME:
		scan_time = atoi(argv[argi]);
		break;
	case OPT_BAD_BASE:
		bad_base = atoi(argv[argi]);
		break;
	case OPT_GOOD_BASE:
		good_base = atoi(argv[argi]);
		break;
	case OPT_BETTER_BASE:
		better_base = atoi(argv[argi]);
		break;
	case OPT_UPFREQ:
		upfreq_ch = atoi(argv[argi]);
		break;
	case OPT_DOFREQ:
		dofreq_ch = atoi(argv[argi]);
		break;
	case OPT_SVP3_CHANNEL:
		if (mobitex_svp3_list_n >= 30) {
			fprintf(stderr, "At most 30 --svp3-channel.\n");
			return -EINVAL;
		}
		/* DL[,UL]: the Palm reads only the downlink channel; without UL the
		 * pair's uplink field gets the duplex partner (39 MHz below) */
		{
			const char *c = strchr(argv[argi], ',');
			int dl = atoi(argv[argi]);

			mobitex_svp3_list[mobitex_svp3_list_n].down = dl;
			mobitex_svp3_list[mobitex_svp3_list_n].up = c ? atoi(c + 1) : dl - 3120;
			if (c)
				fprintf(stderr, "Warning: --svp3-channel %s: a Palm VII/VIIx ignores the uplink channel of the list "
					"(it reads only the downlink channel); it is sent for other terminals.\n", argv[argi]);
			mobitex_svp3_list_n++;
		}
		break;
	case OPT_SLOT_LEN:
		slot_length = atoi(argv[argi]);
		break;
	case OPT_FREE_SLOTS:
		free_slots = atoi(argv[argi]);
		break;
	case OPT_RAND_SLOTS:
		rand_slots = atoi(argv[argi]);
		break;
	case OPT_MAX_REP:
		max_rep = atoi(argv[argi]);
		break;
	case OPT_BASE_MAX_REP:
		mobitex_link_defaults.base_max_rep = atoi(argv[argi]);
		break;
	case OPT_ACK_TIMEOUT:
		mobitex_link_defaults.ack_timeout = atof(argv[argi]);
		break;
	case OPT_PENDING_Q:
		mobitex_link_defaults.pending_queue = atoi(argv[argi]);
		break;
	case OPT_MOBILE_Q:
		mobitex_link_defaults.mobile_queue = atoi(argv[argi]);
		break;
	case OPT_AKT_THRESH:
		mobitex_link_defaults.akt_threshold = atoi(argv[argi]);
		break;
	case OPT_INACT_THRESH:
		mobitex_link_defaults.inactivation = atoi(argv[argi]);
		break;
	case OPT_MAX_ATD_REP:
		mobitex_link_defaults.max_atd_rep = atoi(argv[argi]);
		break;
	case OPT_MAILBOX:
		mobitex_link_defaults.mailbox = 1;
		break;
	case OPT_MAILBOX_TIME:
		mobitex_link_defaults.mailbox_time = atof(argv[argi]) * 60.0;
		break;
	case OPT_MAILBOX_SIZE:
		mobitex_link_defaults.mailbox_size = atoi(argv[argi]);
		break;
	case OPT_UL_GUARD:
		mobitex_link_defaults.ul_delay = atof(argv[argi]) / 1000.0;
		break;
	case OPT_UL_SLACK:
		mobitex_link_defaults.ul_slack = atof(argv[argi]) / 1000.0;
		break;
	case OPT_MAX_ACCESS:
		max_access = atoi(argv[argi]);
		break;
	case OPT_TIMEOUT:
		timeout_sec = atoi(argv[argi]);
		break;
	case OPT_FRI_INT:
		fri_interval = atof(argv[argi]);
		break;
	case OPT_CYCLE_TIME:
		cycle_time = atoi(argv[argi]);
		break;
	case OPT_TIME_TO_NEXT:
		time_to_next = atoi(argv[argi]);
		break;
	case OPT_TRANS_TIME:
		transaction_time = atoi(argv[argi]);
		break;
	case OPT_EVAL_CUR:
		eval_current = atoi(argv[argi]);
		break;
	case OPT_EVAL_OTH:
		eval_others = atoi(argv[argi]);
		break;
	case OPT_DEEP_SLEEP:
		deep_sleep_inhibit = atoi(argv[argi]);
		break;
	case OPT_GATEWAY:
		gateway = options_strdup(argv[argi]);
		break;
	case OPT_GATEWAY_BIND:
		gateway_bind = options_strdup(argv[argi]);
		break;
	case OPT_GATEWAY_MAN:
		gateway_man = strtoul(argv[argi], NULL, 0);
		break;
	case OPT_FIFO:
		msg_fifo_path = options_strdup(argv[argi]);
		break;
	case OPT_FIFO_FILE:
		msg_fifo_file = options_strdup(argv[argi]);
		break;
	case OPT_SVP5_PERIOD:
		mobitex_link_defaults.svp5_period = atoi(argv[argi]);
		break;
	case OPT_SVP3_PERIOD:
		mobitex_link_defaults.svp3_period = atoi(argv[argi]);
		break;
	case OPT_SVP5_TIMEOUT:
		mobitex_link_defaults.svp5_timeout = atof(argv[argi]) * 60.0;
		break;
	case OPT_GROUP_REPS:
		mobitex_link_defaults.group_reps = atoi(argv[argi]);
		break;
	case OPT_GATEWAY_IP_MAN:
		gateway_ip_man = strtoul(argv[argi], NULL, 0);
		break;
	case OPT_GATEWAY_ACT_MAN:
		gateway_act_man = strtoul(argv[argi], NULL, 0);
		break;
	case OPT_GATEWAY_TUN:
		gateway_tun = options_strdup(argv[argi]);
		break;
	case OPT_GATEWAY_TERM:
		gateway_term = options_strdup(argv[argi]);
		break;
	case OPT_SVP6_COUNT:
		if (!strcmp(argv[argi], "mans"))
			mobitex_svp6_count_mans = 1;
		else if (!strcmp(argv[argi], "blocks"))
			mobitex_svp6_count_mans = 0;
		else {
			fprintf(stderr, "--svp6-count: blocks or mans.\n");
			return -EINVAL;
		}
		break;
	case OPT_REVISION_INFO:
		mobitex_revision_info = atoi(argv[argi]) & 0xFF;
		break;
	case OPT_GATEWAY_TERM_MAN:
		if (gateway_term_mans < 8)
			gateway_term_man[gateway_term_mans++] = strtoul(argv[argi], NULL, 0);
		break;
	default:
		return main_mobile_handle_options(short_option, argi, argv);
	}

	return 1;
}

/* "<MAN hex>,<text>" lines from the message FIFO */
static void myhandler(void)
{
	char *line, *comma, *end;
	unsigned long man;

	if (!msg_fifo_path && !msg_fifo_file)
		return;
	msg_fifo_read(&msg_fifo);
	while ((line = msg_fifo_line(&msg_fifo))) {
		comma = strchr(line, ',');
		man = comma ? strtoul(line, &end, 16) : 0;
		if (!comma || end != comma || !man || man > 0xFFFFFF) {
			LOGP(DDSP, LOGL_ERROR, "Message line '%s': not \"<MAN hex>,<text>\".\n", line);
			continue;
		}
		mobitex_msg_send((uint32_t)man, comma + 1, (int)strlen(comma + 1));
	}
}

int msg_receive(const char *text)
{
	printf("Received: %s\n", text);
	return 0;
}

int main(int argc, char *argv[])
{
	int rc, argi;
	uint16_t bitsync;

	/* mobitex does not use emphasis */
	uses_emphasis = 0;

	/* init mobile interface */
	main_mobile_init("0123456789", NULL, NULL, NULL, NULL);
	/* Mobitex carries data, no voice calls: no OSMO-CC socket (unless -o) */
	main_mobile_set_no_calls();

	/* handle options / config file */
	add_options();
	rc = options_config_file(argc, argv, "~/.osmocom/analog/mobitex.conf", handle_options);
	if (rc < 0)
		return 1;	/* a bad config file: nothing started */
	argi = options_command_line(argc, argv, handle_options);
	if (argi <= 0)
		return (argi < 0) ? 1 : 0;	/* a bad option: 1; the help: 0 */

	/* select bitsync based on direction and baud rate */
	if (baudrate == 1200) {
		if (direction && direction[0] == 'm')
			bitsync = MOBITEX_1200_BITSYNC_MOBILE;
		else
			bitsync = MOBITEX_1200_BITSYNC_BASE;
	} else {
		if (direction && direction[0] == 'm')
			bitsync = MOBITEX_BITSYNC_MOBILE;
		else
			bitsync = MOBITEX_BITSYNC_BASE;
	}

	/* default to RX-only */
	if (!tx && !rx)
		rx = 1;

	/* TX & RX if loopback */
	if (loopback)
		tx = rx = 1;
	/* the SDR opens what is used */
	main_mobile_set_directions(tx, rx);

	/* inits */
	fm_init(fast_math);

	/* resolve channel numbers to frequencies via FBI */
	if (rx_channel >= 0) {
		double f = mobitex_fbi_to_freq(fbi, rx_channel);
		if (f < 0) {
			fprintf(stderr, "Unknown FBI %d for --rx-channel. Use 0, 3, 4, or 5.\n", fbi);
			goto fail;
		}
		rx_frequency = f * 1e6;
		printf("RX channel %d (FBI %d) -> %.5f MHz\n", rx_channel, fbi, f);
	}
	if (tx_channel >= 0) {
		double f = mobitex_fbi_to_freq(fbi, tx_channel);
		if (f < 0) {
			fprintf(stderr, "Unknown FBI %d for --tx-channel. Use 0, 3, 4, or 5.\n", fbi);
			goto fail;
		}
		tx_frequency = f * 1e6;
		printf("TX channel %d (FBI %d) -> %.5f MHz\n", tx_channel, fbi, f);
	}

	/* SVP2 (channel order) only when a channel is given: an activated Palm
	 * obeys it (command 1: go to the channel), and with the TX
	 * channel filled in by default it was ordered to its own channel every
	 * fourth SVP. DOFREQ still defaults to the TX channel for the SVP3
	 * channel list (entry 0 = the current channel). */
	mobitex_svp2_orders = (dofreq_ch != 0 || upfreq_ch != 0);
	if (dofreq_ch == 0 && tx_channel >= 0)
		dofreq_ch = tx_channel;

	/* Mobitex is FDD — TX and RX use separate frequencies.
	 * Refuse to operate if both TX and RX are enabled but only one
	 * frequency is given, since they cannot share the same frequency.
	 * When only RX or only TX is active, the missing frequency is
	 * unused and can safely default to 0. */
	if (tx && rx && !loopback) {
		if (rx_frequency > 0.0 && tx_frequency <= 0.0) {
			fprintf(stderr, "Mobitex is FDD: TX enabled but no --tx-freq given. "
			        "Use --tx-freq or disable TX.\n");
			goto fail;
		}
		if (tx_frequency > 0.0 && rx_frequency <= 0.0) {
			fprintf(stderr, "Mobitex is FDD: RX enabled but no --rx-freq given. "
			        "Use --rx-freq or disable RX.\n");
			goto fail;
		}
		if (rx_frequency > 0.0 && tx_frequency > 0.0 &&
		    rx_frequency == tx_frequency) {
			fprintf(stderr, "Mobitex is FDD: TX and RX frequencies must differ.\n");
			goto fail;
		}
	}

	/* create transceiver instance */
	if (rx_frequency > 0.0 || tx_frequency > 0.0) {
		rc = mobitex_create("mobitex", rx_frequency, tx_frequency,
		                    num_device ? dsp_device[0] : "", use_sdr,
		                    dsp_samplerate, rx_gain, tx_gain,
		                    tx, rx, baudrate,
		                    deviation, polarity,
		                    scrambling, ramnet,
		                    bitsync, frsync_index,
		                    base_id, area_id, base_man,
		                    svp_interval, svp_type, fbi,
		                    txpow, rssi_proc, rssi_period,
		                    scan_time, bad_base, good_base,
		                    better_base, upfreq_ch, dofreq_ch,
		                    cycle_time, time_to_next,
		                    transaction_time, eval_current,
		                    eval_others, deep_sleep_inhibit,
		                    slot_length, free_slots, rand_slots,
		                    max_rep, max_access, timeout_sec,
		                    fri_interval,
		                    write_rx_wave, write_tx_wave,
		                    read_rx_wave, read_tx_wave,
		                    loopback);
		if (rc < 0) {
			fprintf(stderr, "Failed to create Mobitex transceiver. Quitting!\n");
			goto fail;
		}
	}

	/* timing values that would leave the channel unusable are refused */
	if (mobitex_link_defaults.ul_delay < 0.0 || mobitex_link_defaults.ul_delay > 1.0
	 || mobitex_link_defaults.ul_slack < 0.05 || mobitex_link_defaults.ul_slack > 0.3
	 || mobitex_link_defaults.ack_timeout < 0.5 || mobitex_link_defaults.ack_timeout > 10.0
	 || mobitex_link_defaults.base_max_rep < 0 || mobitex_link_defaults.base_max_rep > 8
	 || mobitex_link_defaults.mobile_queue < 1 || mobitex_link_defaults.mobile_queue > 100
	 || mobitex_link_defaults.pending_queue < 1 || mobitex_link_defaults.pending_queue > 10000
	 || mobitex_link_defaults.max_atd_rep < 0 || mobitex_link_defaults.max_atd_rep > 10
	 || mobitex_link_defaults.group_reps < 1 || mobitex_link_defaults.group_reps > 10
	 || mobitex_link_defaults.inactivation < 1 || mobitex_link_defaults.inactivation > 99
	 || fri_interval < 0.5 || fri_interval > 30.0
	 || mobitex_link_defaults.svp3_period < 1 || mobitex_link_defaults.svp3_period > 15
	 || !(mobitex_link_defaults.svp3_period & 1)
	 || cycle_time < 8 || cycle_time > 255 || time_to_next < 1 || time_to_next > cycle_time - 1
	 || transaction_time < 12 || transaction_time > 255
	 || mobitex_link_defaults.svp5_period < 1 || mobitex_link_defaults.svp5_period > 15
	 || !(mobitex_link_defaults.svp5_period & 1)
	 || mobitex_link_defaults.svp5_timeout < 5 * 60.0 || mobitex_link_defaults.svp5_timeout > 1440 * 60.0
	 || mobitex_link_defaults.akt_threshold < 0
	 || (mobitex_link_defaults.akt_threshold && mobitex_link_defaults.akt_threshold >= mobitex_link_defaults.inactivation)) {
		fprintf(stderr, "Link parameters out of range: --ul-delay 0..1000 ms, --ul-slack 50..300 ms,\n"
			"--ack-timeout 0.5..10 s, --base-max-rep 0..8, --mobile-queue 1..100, --pending-queue 1..10000,\n"
			"--max-atd-rep 0..10, --group-reps 1..10, --inactivation-threshold 1..99,\n"
			"--akt-threshold 0 or less than the inactivation threshold, --svp5-period odd 1..15,\n"
			"--svp5-timeout 5..1440 min, --svp3-period odd 1..15, --fri-interval 0.5..30 s, --cycle-time 8..255,\n"
			"--time-to-next 1..cycle-time - 1, --transaction-time 12..255 (MIS ranges; the lower\n"
			"bounds: a cycle must hold the SVP6 burst and the longest frame, 32 blocks, and the\n"
			"awake time of a battery-saving mobile that frame and its answer).\n");
		goto fail;
	}

	if (time_to_next < 7)
		fprintf(stderr, "Note: with --time-to-next %d a battery-saving Palm never stands by "
			"(its stand-by timer TIME_TO_NEXT x 250 ms - 1.5 s is not positive).\n", time_to_next);

	if (gateway && mobitex_gw_init(gateway, gateway_bind, gateway_man, gateway_ip_man, gateway_act_man) < 0)
		goto fail;
	if (gateway_tun && mobitex_gw_tun_init(gateway_tun, gateway_ip_man) < 0)
		goto fail;
	if (gateway_term && !gateway_term_mans) {
		gateway_term_man[gateway_term_mans++] = MOBITEX_GW_TERM_MAN_DEFAULT;
		gateway_term_man[gateway_term_mans++] = MOBITEX_GW_TERM_REG_MAN_DEFAULT;
	}
	if (gateway_term && mobitex_gw_term_init(gateway_term, gateway_term_man, gateway_term_mans) < 0)
		goto fail;

	if ((msg_fifo_path || msg_fifo_file) && msg_fifo_open(&msg_fifo, msg_fifo_path, msg_fifo_file) < 0)
		goto fail;

	main_mobile_loop("mobitex", &quit, myhandler, "");

fail:
	if (msg_fifo_path || msg_fifo_file)
		msg_fifo_close(&msg_fifo);
	mobitex_gw_term_exit();
	mobitex_gw_tun_exit();
	mobitex_gw_exit();

	/* destroy transceiver instance */
	while (sender_head)
		mobitex_destroy(sender_head);

	/* exits */
	main_mobile_exit();
	fm_exit();

	options_free();

	return 0;
}
