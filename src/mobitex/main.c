/* Mobitex base: the command line options and the configuration file, the help text, and the
 * start and end of the transceiver, its gateways and the message FIFO.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <osmocom/core/bit32gen.h>
#include <osmocom/core/bit64gen.h>
#include <osmocom/core/logging.h>
#include <osmocom/core/utils.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/main_mobile.h"
#include "../liboptions/options.h"
#include "../libfm/fm.h"
#include "mobitex.h"
#include "frame.h"
#include "gateway.h"
#include "explain.h"
#include "psub.h"
#include "../libmobile/msg_fifo.h"

#define CONFIG_FILE		"~/.osmocom/analog/mobitex.conf"

/* Units */
#define HZ_PER_MHZ		1e6
#define DECIMAL_BASE		10
#define HEX_BASE		16

/* A MAN is 24 bits, at most 6 hex digits */
#define MAN_MAX			0xFFFFFF
#define MAN_HEX_DIGITS		6

/* Option defaults */
#define DEFAULT_FBI			4	/* 900 MHz band, 12.5 kHz spacing */
#define DEFAULT_DEVIATION_HZ		2000.0
#define DEFAULT_BASE_MAN		0x000001
#define DEFAULT_SVP_INTERVAL_S		0.0	/* none besides the one after each SVP6 */
#define DEFAULT_RSSI_PERIOD		5	/* units of 20 ms */
#define DEFAULT_SCAN_TIME		5	/* units of 100 ms */
#define DEFAULT_BAD_BASE_DBUV		9
#define DEFAULT_GOOD_BASE_DBUV		9
#define DEFAULT_BETTER_BASE_DB		5
#define DEFAULT_EVAL_CURRENT		60
#define DEFAULT_EVAL_OTHERS		3
#define DEFAULT_DEEP_SLEEP_INHIBIT	0
#define DEFAULT_SLOT_LENGTH		17	/* units of 32 bit times */
#define DEFAULT_FREE_SLOTS		5
#define DEFAULT_RAND_SLOTS		5
#define DEFAULT_MAX_REP			3
#define DEFAULT_MAX_ACCESS		1	/* blocks */
#define DEFAULT_ACCESS_TIMEOUT_S	10
#define DEFAULT_FRI_INTERVAL_S		2.0

/* The most MANs of the terminal gateway */
#define GATEWAY_TERM_MANS_MAX		8

/* Accepted ranges of the link and sweep parameters (MIS ranges; the lower bounds of the cycle and
 * the transaction time: a cycle holds the SVP6 burst and the longest frame of 32 blocks, and a
 * battery-saving mobile stays awake for that frame and its answer) */
#define UL_DELAY_MIN_S			0.0
#define UL_DELAY_MAX_S			1.0
#define UL_SLACK_MIN_S			0.05
#define UL_SLACK_MAX_S			0.3
#define ACK_TIMEOUT_MIN_S		0.5
#define ACK_TIMEOUT_MAX_S		10.0
#define BASE_MAX_REP_MAX		8
#define MOBILE_QUEUE_MAX		100
#define PENDING_QUEUE_MAX		10000
#define MAX_ATD_REP_MAX			10
#define GROUP_REPS_MAX			10
#define INACTIVATION_MAX		99
#define FRI_INTERVAL_MIN_S		0.5
#define FRI_INTERVAL_MAX_S		30.0
#define SVP_PERIOD_MAX			15	/* SVP3 and SVP5 period, odd */
#define SVP5_TIMEOUT_MIN_MIN		5
#define SVP5_TIMEOUT_MAX_MIN		1440
#define SVP5_RECOVER_MIN_S		10.0
#define SVP5_RECOVER_MAX_S		3600.0
#define CYCLE_TIME_MIN			8
#define CYCLE_TIME_MAX			255
#define TRANSACTION_TIME_MIN		12
#define TRANSACTION_TIME_MAX		255
#define TURN_CYCLES_MAX			4

/* Below this time to next, a battery-saving mobile's stand-by timer, which is the time to next
 * times 250 ms minus 1.5 s, is not positive */
#define TIME_TO_NEXT_STANDBY_MIN	7

static int tx = 0;		/* the transmitter runs: a TX frequency is given, or loopback */
static double rx_frequency = 0.0;
static double tx_frequency = 0.0;
static int fbi = DEFAULT_FBI;
static int rx_channel = -1;
static int tx_channel = -1;
static double deviation = DEFAULT_DEVIATION_HZ;
static double polarity = 1.0;
static int scrambling = 1;
static int ramnet = 1;
static const char *direction = "base";
static int frsync_index = MOBITEX_FRSYNC_DEFAULT;
static int base_id = 0;
static int area_id = 0;
static uint32_t base_man = DEFAULT_BASE_MAN;
static double svp_interval = DEFAULT_SVP_INTERVAL_S;

/* SVP1 and SVP3 parameters: roaming and link parameters the base broadcasts to the mobiles */
static int txpow = 0;
static int rssi_proc = 1;
static int rssi_period = DEFAULT_RSSI_PERIOD;
static int scan_time = DEFAULT_SCAN_TIME;
static int bad_base = DEFAULT_BAD_BASE_DBUV;
static int good_base = DEFAULT_GOOD_BASE_DBUV;
static int better_base = DEFAULT_BETTER_BASE_DB;
static int upfreq_ch = 0;
static int dofreq_ch = 0;

/* SVP6 parameters, in units of 250 ms. Byte 7 (cycle time) is the time between two SVP6; a
 * mobile that sleeps on it wakes for each SVP6. Byte 8 (time to next) is the time from an SVP6 to
 * a mobile's next wake-up, less 1.5 s; with 6 or less such a mobile never stands by. Byte 9
 * (transaction time) is how long a mobile stays awake after a transaction. Bytes 10 and 11
 * (evaluate current and others) and bits 7 to 4 of byte 13 (deep sleep inhibit, extended
 * protocol only) are sent as on air. Unless given, the first three come from the preset. */
static int cycle_time = -1;
static int time_to_next = -1;
static int transaction_time = -1;
static int eval_current = DEFAULT_EVAL_CURRENT;
static int eval_others = DEFAULT_EVAL_OTHERS;
static int deep_sleep_inhibit = DEFAULT_DEEP_SLEEP_INHIBIT;

/* The battery saving presets (--battery-saving): cycle time, time to next and transaction time.
 * medium is what the terminals use until they receive an SVP6; fast keeps a mobile that sleeps
 * on the time to next awake. */
struct battery_saving_preset {
	const char *name;
	int cycle_time;
	int time_to_next;
	int transaction_time;
};
static const struct battery_saving_preset battery_saving_presets[] = {
	{ "fast", 8, 6, 40 },
	{ "light", 16, 15, 40 },
	{ "medium", 40, 39, 40 },
	{ "max", 80, 79, 40 },
};
#define BATTERY_SAVING_DEFAULT	2
static int battery_saving = BATTERY_SAVING_DEFAULT;

/* FRI parameters of the free cycle; max_rep goes in SVP1 and SVP3 */
static int slot_length = DEFAULT_SLOT_LENGTH;
static int free_slots = DEFAULT_FREE_SLOTS;
static int rand_slots = DEFAULT_RAND_SLOTS;
static int max_rep = DEFAULT_MAX_REP;
static int max_access = DEFAULT_MAX_ACCESS;
static int timeout_sec = DEFAULT_ACCESS_TIMEOUT_S;
static double fri_interval = DEFAULT_FRI_INTERVAL_S;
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
static uint32_t gateway_term_man[GATEWAY_TERM_MANS_MAX];
static int gateway_term_mans = 0;

/* ---- Help ---- */

static void print_help_frequency(void)
{
	printf("\nFrequency options (Mobitex is FDD — TX and RX use separate frequencies; the receiver always\n"
	       "runs, the transmitter when a TX frequency or channel is given):\n");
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
	printf("    To monitor a base station downlink (RX only):\n");
	printf("        mobitex --rx-channel 3661 --fbi 4\n");
	printf("    To operate as base station (TX on downlink, RX on uplink):\n");
	printf("        mobitex --tx-channel 3661 --rx-channel 541 --upfreq 541 --fbi 4\n");
}

static void print_help_protocol(void)
{
	printf("\nModulation options:\n");
	printf(" -D --deviation <Hz>\n");
	printf("        FSK deviation in Hz (default %.0f).\n", deviation);
	printf(" -P --polarity -1 | negative | 1 | positive\n");
	printf("        FSK polarity (default positive).\n");
	printf("    --idle-fill carrier | alternate\n");
	printf("        What a base sends between frames: the unmodulated carrier or the bits\n");
	printf("        1010... through the same modulator, a tone of half the bit rate (default).\n");
	printf("        Each frame still starts with its full bit sync and frame sync.\n");
	printf("\nProtocol options:\n");
	printf("    --scrambling 0 | 1\n");
	printf("        Enable/disable bit scrambling (default %d).\n", scrambling);
	printf("    --ramnet 0 | 1\n");
	printf("        Enable/disable RAMnet CFlags checking (default %d).\n", ramnet);
	printf("    --direction base | mobile\n");
	printf("        Expected transmission direction (default %s).\n", direction);
	printf("    --frsync <index>\n");
	printf("        Frame sync index 0-17, -1=any (default %d = 0xB433 US RAM).\n", frsync_index);
	printf("    --explain\n");
	printf("        Every received frame field by field, on standard output: its time, the\n");
	printf("        header, the link control, each field with its unit and meaning, the bytes\n");
	printf("        no field takes, each block in hex and as text. With --direction mobile and\n");
	printf("        --sdr-rx-file it decodes a recording of a base's downlink.\n");
}

static void print_help_roaming(void)
{
	printf("\nTX options (base station mode):\n");
	printf("    --base-id <id>\n");
	printf("        6-bit Base ID for TX headers 0-63 (default %d).\n", base_id);
	printf("    --area-id <id>\n");
	printf("        6-bit Area ID for TX headers 0-63 (default %d).\n", area_id);
	printf("    --base-man <hex>\n");
	printf("        24-bit MAN of the network: sender of DTESERV and text MPAKs; the Palm takes\n");
	printf("        DTESERV only from MAN 1 (default %06X).\n", base_man);
	printf("    --svp-interval <seconds>\n");
	printf("        An SVP1 goes after every SVP6. This many seconds apart, further ones are sent\n");
	printf("        between them, 0 = none (default %.1f). A mobile in battery saving mode that\n", svp_interval);
	printf("        hears them may lose the time of the next SVP6.\n");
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
	printf("        Uplink channel number a base announces in SVP2 and SVP3. Required to transmit:\n");
	printf("        a BlackBerry sends on this channel. A Palm VII/VIIx ignores it and sends on\n");
	printf("        downlink - %d; another value gives a warning.\n", MOBITEX_DUPLEX_CHANNELS);
	printf("    --svp3-channel <downlink channel>[,<uplink channel>]\n");
	printf("        A neighbour base's channel for the SVP3 channel list, after our own (up to 30,\n");
	printf("        repeat the option). Palms keep the list and scan these channels first.\n");
	printf("        The uplink (default: downlink - 3120) is ignored by the Palm VII/VIIx.\n");
	printf("    --dofreq <channel>\n");
	printf("        Downlink channel number a base announces in SVP2 and SVP3 (default --tx-channel).\n");
}

static void print_help_svp6_fri(void)
{
	size_t i;

	printf("    --battery-saving fast | light | medium | max\n");
	printf("        The SVP6 timing of the mobiles in battery saving mode (default %s):\n",
	       battery_saving_presets[BATTERY_SAVING_DEFAULT].name);
	for (i = 0; i < ARRAY_SIZE(battery_saving_presets); i++) {
		const struct battery_saving_preset *preset = &battery_saving_presets[i];

		printf("          %-7s cycle time %3d, time to next %3d, transaction time %d\n", preset->name,
		       preset->cycle_time, preset->time_to_next, preset->transaction_time);
	}
	printf("        medium is the terminals' own setting. fast: a Palm never stands by and a\n");
	printf("        BlackBerry sleeps at most 1.8 s; downlink frames wait least, long frames\n");
	printf("        more (the SVP6 comes every 2 s). max: the longest sleep, the longest wait\n");
	printf("        for a sleeping mobile. The three options below override the preset.\n");
	printf("    --cycle-time <n>\n");
	printf("        SVP6 byte 7: the time between two SVP6, n x 250 ms; a mobile that\n");
	printf("        sleeps on it wakes for each SVP6.\n");
	printf("    --time-to-next <n>\n");
	printf("        SVP6 byte 8: from an SVP6 to a mobile's next wake-up, n x 250 ms less\n");
	printf("        1.5 s; 6 or less: such a mobile never stands by.\n");
	printf("    --transaction-time <n>\n");
	printf("        SVP6 byte 9: how long a mobile stays awake after a transaction, n x 250 ms.\n");
	printf("    --eval-current <n>\n");
	printf("        SVP6 byte 10, EVALUATE_CURRENT (s) (default %d).\n", eval_current);
	printf("    --eval-others <n>\n");
	printf("        SVP6 byte 11, EVALUATE_OTHERS (RSSI periods) (default %d).\n", eval_others);
	printf("    --deep-sleep-inhibit <n>\n");
	printf("        SVP6 byte 13 bits 7-4, DEEP SLEEP INHIBIT, 0-15, used only with the\n");
	printf("        extended protocol (default %d).\n", deep_sleep_inhibit);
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
}

static void print_help_subscription(void)
{
	printf("    --subscription <MAN>:<password>\n");
	printf("        A personal subscription: its MAN in hex and its password of 1 to %d characters\n",
	       MPAK_DTE_PASSWORD_BYTES);
	printf("        (repeat the option, up to %d). A terminal logs it in with LOGINREQ and the\n", PSUB_MAX);
	printf("        password and from then on gets the MPAKs to it; a login at another terminal\n");
	printf("        logs it out at the first one (LOGOUTORD). At most %d are logged in at a\n",
	       MPAK_FLEXLIST_SLOTS);
	printf("        terminal. An MPAK to one logged in nowhere is kept in the mailbox with MAILBOX_F\n");
	printf("        (not with --mailbox 0) until it logs in, otherwise it goes back to its sender. Without\n");
	printf("        this option every LOGINREQ is granted.\n");
}

static void print_help_link(void)
{
	const mobitex_link_params_t *link = &mobitex_link_defaults;

	printf("    --base-max-rep <n>\n");
	printf("        MAX_REP BAS: repetitions of a downlink MPAK without answer before it has\n");
	printf("        failed and goes back to its sender or to the mailbox (default %d).\n", link->base_max_rep);
	printf("    --ack-timeout <seconds>\n");
	printf("        Wait for a mobile's answer after the end of a frame before repeating\n");
	printf("        (implementation choice: the Palm counts in FRIs, not time; default %.1f).\n",
	       link->ack_timeout);
	printf("    --pending-queue <n>\n");
	printf("        BASE STATION PENDING QUEUE: MPAKs waiting at the base in all; more go back\n");
	printf("        to the sender with traffic state CONGEST (default %d, MIS: 1-10000).\n", link->pending_queue);
	printf("    --mobile-queue <n>\n");
	printf("        BASE STATION INDIVIDUAL MOBILE QUEUE: MPAKs waiting for one mobile\n");
	printf("        (default %d, MIS: 1-100). A web page takes one per 512-byte datagram.\n", link->mobile_queue);
	printf("    --akt-threshold <n>\n");
	printf("        <AKT> SUBSTITUTION THRESHOLD: failed MPAKs in a row from which the base tests\n");
	printf("        the mobile with an AKT before the next MPAK, 0 = off (default %d).\n", link->akt_threshold);
	printf("    --inactivation-threshold <n>\n");
	printf("        INACTIVATION THRESHOLD: failed MPAKs in a row that make a mobile inactive\n");
	printf("        (default %d).\n", link->inactivation);
	printf("    --max-atd-rep <n>\n");
	printf("        MAXIMUM ATD/REB REPETITIONS: ATDs, REBs and RESs sent again (default %d).\n",
	       link->max_atd_rep);
	printf("    --mailbox <0|1>\n");
	printf("        1: the mobiles subscribe to the network mailbox: an MPAK with MAILBOX_F that\n");
	printf("        cannot be delivered is kept until the mobile is active again (default %d).\n",
	       link->mailbox);
	printf("    --mailbox-time <minutes>\n");
	printf("        How long the mailbox keeps an MPAK (default %.0f).\n",
	       link->mailbox_time / MOBITEX_S_PER_MINUTE);
	printf("    --mailbox-size <n>\n");
	printf("        MPAKs the mailbox keeps per mobile (default %d).\n", link->mailbox_size);
	printf("    --retro-time <0|1>\n");
	printf("        1: the time stamp of a downlink MPAK carries today's date in the latest year up\n");
	printf("        to 2015 with the same calendar (2026 as 2015), so that its 24-bit minutes since\n");
	printf("        1985, which ran out in November 2016, do not wrap; the terminal shows the right\n");
	printf("        day, month, weekday and time. 0: the minutes are cut to 24 bits (default %d).\n",
	       link->retro_time);
	printf("    --time-hourly <0|1>\n");
	printf("        1: send the network time (a TIME MPAK, as the time stamps) to the All Terminals\n");
	printf("        group at each full hour of the local clock; while other MPAKs wait at the base\n");
	printf("        it waits for them, at most %.0f minutes (default %d).\n",
	       MOBITEX_TIME_WAIT_MAX_S / MOBITEX_S_PER_MINUTE, link->time_hourly);
	printf("    --time-on-register <0|1>\n");
	printf("        1: send the network time to a terminal that registers with BORN (after LIVE\n");
	printf("        and GROUPLIST), ACTIVE or ROAM; not to an ACTIVE that answers an SVP5 poll\n");
	printf("        (default %d).\n", link->time_on_register);
}

static void print_help_uplink_timing(void)
{
	const mobitex_link_params_t *link = &mobitex_link_defaults;

	printf("    --ul-delay <ms>\n");
	printf("        Start value of the shift from the end of a frame to the mobile's answer on the\n");
	printf("        uplink: radio, SDR and processing latency both ways plus the mobile's\n");
	printf("        turnaround. Then measured from the answers. Default: the SDR's latency as\n");
	printf("        it knows it (UHD or SoapySDR with time stamps, rpitx with RTL-SDR) plus 13 ms;\n");
	printf("        %.0f when it does not know it (IQ files, an SDR backend, a device on the\n",
	       link->ul_delay * MOBITEX_MS_PER_S);
	printf("        network, TX without time stamps).\n");
	printf("    --ul-slack <ms>\n");
	printf("        Start value of the margin around that shift; then three mean deviations of\n");
	printf("        the measured shift, at least 50 ms. Default: 60 with the SDR's latency\n");
	printf("        known, otherwise %.0f.\n", link->ul_slack * MOBITEX_MS_PER_S);
	printf("    --max-access <n>\n");
	printf("        Max blocks in MRM without access request (default %d).\n", max_access);
	printf("    --timeout <seconds>\n");
	printf("        Access timeout in seconds (default %d). Not sent: FRI byte 11 stays 0,\n", timeout_sec);
	printf("        as on the real network.\n");
	printf("    --fri-interval <seconds>\n");
	printf("        One FRI (free cycle) follows the other, but it waits while downlink frames wait\n");
	printf("        for the uplink, at most this long since the last one (s, 0.5..30, default %.1f).\n",
	       fri_interval);
	printf("    --turn-cycles <n>\n");
	printf("        After the base's ACK of a mobile's MRM the mobile may start its next packet in\n");
	printf("        one of the next n free cycles; the base sends it no MRM, RES or AKT until the\n");
	printf("        n-th of them has been received (1..%d, default %d).\n", TURN_CYCLES_MAX,
	       link->turn_cycles);
}

static void print_help_fifo_periods(void)
{
	const mobitex_link_params_t *link = &mobitex_link_defaults;

	printf("    --fifo <path>\n");
	printf("        Make a FIFO for text messages to the mobiles: write \"<MAN>,<text>\" lines\n");
	printf("        (MAN in hex, e.g. 01ABCD; 7 = the All Terminals Group; or a --group MAN).\n");
	printf("        Sent as TEXT MPAKs from the base MAN with MAILBOX_F (kept for an inactive\n");
	printf("        mobile, not with --mailbox 0).\n");
	printf("          TEXTHEX <MAN> <hex>  such a message of any bytes, given in hex\n");
	printf("        A line may instead order a DTESERV MPAK from the network to a mobile, MANs in\n");
	printf("        hex, words separated by spaces (MIS 8:40-8:73). It goes from the base MAN;\n");
	printf("        the MIS gives the network MAN 1, so leave --base-man at 1.\n");
	printf("          TIME <MAN>           the network time, as the time stamps (--retro-time)\n");
	printf("          ROAMORD <MAN>        the mobile answers ROAM\n");
	printf("          INFOREQ <MAN>        the mobile answers INFO\n");
	printf("          ESNREQ <MAN>         the mobile answers ESNINFO\n");
	printf("          LIVE <MAN>           the mobile may send user traffic again\n");
	printf("          DIE <MAN>            the mobile must not send user traffic. Not sent, only\n");
	printf("                               logged, unless MOBITEX_ALLOW_DIE=1 is in the environment:\n");
	printf("                               a Palm VII that has received no data for a while clears\n");
	printf("                               its own MAN and must be activated again.\n");
	printf("          LOGOUTORD <MAN> <subscription MAN>\n");
	printf("          FLEXLIST <MAN> [<subscription MAN> ...]   at most %d\n", MPAK_FLEXLIST_SLOTS);
	printf("          AREALIST <MAN> <bitmap> <command>\n");
	printf("               bitmap: up to 16 hex digits, bit n set = area ID n valid; command 0: areas\n");
	printf("               not valid must not be used, 1: they may be used. A mobile leaves a\n");
	printf("               base whose --area-id is not valid; bitmap 0 with command 0 is refused.\n");
	printf("        Only TIME and ROAMORD may go to a group MAN (7 or a --group MAN). The base\n");
	printf("        sends none of these on its own but TIME, only with --time-hourly or\n");
	printf("        --time-on-register.\n");
	printf("    --fifo-file <file>\n");
	printf("        Read those lines from a file instead (no FIFO is made).\n");
	printf("    --svp5-period <n>\n");
	printf("        <SVP5> PERIOD: an SVP5 polling a mobile the network inactivated goes before\n");
	printf("        every n-th SVP6 (odd, 1..15, default %d).\n", link->svp5_period);
	printf("    --svp3-period <n>\n");
	printf("        <SVP3> PERIOD: an SVP3 (the battery-saving mobiles' link parameters) goes\n");
	printf("        before every n-th SVP6 (odd, 1..15, default %d).\n", link->svp3_period);
	printf("    --svp5-timeout <minutes>\n");
	printf("        <SVP5> TIMEOUT: how long such a mobile is polled (default %.0f).\n",
	       link->svp5_timeout / MOBITEX_S_PER_MINUTE);
	printf("    --svp5-recover <seconds>\n");
	printf("        A battery saving mobile that sent no MPAK for this long is polled with\n");
	printf("        SVP5 before the next SVP6. A Palm VII/VIIx can leave a packet unsent when\n");
	printf("        it is sent just as it stands by; its ACTIVE to the poll sends it. 0 = off;\n");
	printf("        not with --time-to-next 6 or less, where it never stands by (default %.0f).\n",
	       link->svp5_recover);
	printf("    --group-reps <n>\n");
	printf("        Transmissions of a message to a group MAN, which is not acknowledged\n");
	printf("        (default %d).\n", link->group_reps);
	printf("    --group <group MAN>:<member MAN>[,<member MAN>...]\n");
	printf("        A group besides the All Terminals Group (7), MANs in hex: a message to the\n");
	printf("        group MAN goes out once for all members, unacknowledged, --group-reps times.\n");
	printf("        A member gets the group in its GROUPLIST after BORN, after group 7; at most\n");
	printf("        %d groups a member. Repeat the option for more groups; members given again\n",
	       MOBITEX_MEMBER_GROUPS_MAX);
	printf("        for a group are added (at most %d groups, %d members each). The group MAN\n",
	       MOBITEX_GROUPS_MAX, MOBITEX_GROUP_MEMBERS_MAX);
	printf("        must not be 0, 1, 7, the base MAN, a gateway MAN, a --subscription MAN or a\n");
	printf("        member's MAN.\n");
}

static void print_help_gateway_terminals(void)
{
	printf("    --gateway <host:port>\n");
	printf("        Pass the Palm's CUDP packets (HPDATA to the gateway MAN) to a UDP server and\n");
	printf("        its datagrams back, and tell it which of its datagrams the network returned\n");
	printf("        (see gateway.c for the datagram layouts). Default: off.\n");
	printf("    --gateway-bind <host:port>\n");
	printf("        Local address of the gateway socket (default: any).\n");
	printf("    --gateway-man <MAN>\n");
	printf("        MAN the gateway answers for (default 0x%06X, the Palm.Net proxy 10.1.134.165).\n",
	       MOBITEX_GW_MAN_DEFAULT);
	printf("    --gateway-ip-man <MAN>\n");
	printf("        MAN of the raw IP gateway (HPDATA HPID 5, Palm VII; default 0x%06X).\n",
	       MOBITEX_GW_IP_MAN_DEFAULT);
	printf("    --gateway-act-man <MAN>\n");
	printf("        MAN whose HPDATA goes to the server as it is: where a Palm VII/VIIx without a MAN\n");
	printf("        of its own sends its activation request (default 0x%06X, 0 = none).\n",
	       MOBITEX_GW_ACT_MAN_DEFAULT);
	printf("    --svp6-count blocks|mans|both\n");
	printf("        SVP6 byte 12, the traffic list's length: in list blocks (a Palm VII reads\n");
	printf("        blocks), in MANs (a BlackBerry 950 reads MANs and with blocks checks only the\n");
	printf("        first few listed mobiles), or both (default): the length in MANs with as many\n");
	printf("        list blocks as MANs, read right by either; at most 4 mobiles an SVP6.\n");
	printf("    --revision-info <n>\n");
	printf("        REVISION INFO in SVP1/SVP3 and FRI byte 17 (default 0). Nonzero turns on the\n");
	printf("        extended battery saving protocol: mobiles answer with short ACKs (<SBF_ACK>)\n");
	printf("        and send LOWPOWER MPAKs; a BlackBerry 950 does. The Palm VII's short ACK is\n");
	printf("        assumed to be the same form (not tested on a real Palm).\n");
	printf("    --gateway-term <host:port>\n");
	printf("        Pass every MPAK addressed to the terminal gateway MAN to this UDP server and\n");
	printf("        send its answers (a BlackBerry's mail gateway: tools/mobitex/bramble). Default: off.\n");
	printf("    --gateway-term-man <MAN>\n");
	printf("        A MAN of the terminal gateway (repeat for more, up to 8; default 0x%06X, the\n",
	       MOBITEX_GW_TERM_MAN_DEFAULT);
	printf("        BlackBerry mail gateway, and 0x%06X, where a BlackBerry registers).\n",
	       MOBITEX_GW_TERM_REG_MAN_DEFAULT);
	printf("    --gateway-tun <device>\n");
	printf("        Route the Palm's IP (TCP, UDP, ICMP; all but the proxy's CTP) through this TUN\n");
	printf("        device of the host; the Palms are 10.<MAN>. Create it first, e.g.:\n");
	printf("          sudo ip tuntap add dev mbx0 mode tun user $USER\n");
	printf("          sudo ip addr add 10.255.255.254 peer 10.0.0.0/8 dev mbx0\n");
	printf("          sudo ip link set mbx0 mtu 512 up\n");
}

/* The defaults shown are the values the options read so far have set */
void print_help(const char *arg0)
{
	main_mobile_print_help(arg0, "--rx-freq <MHz> | --rx-channel <num> --fbi <code>");
	print_help_frequency();
	print_help_protocol();
	print_help_roaming();
	print_help_svp6_fri();
	print_help_link();
	print_help_uplink_timing();
	print_help_subscription();
	print_help_fifo_periods();
	print_help_gateway_terminals();
	main_mobile_print_station_id();
	main_mobile_print_hotkeys();
}

/* ---- Options ---- */

#define OPT_RX_FREQ		256
#define OPT_TX_FREQ		257
#define OPT_SCRAMBLING		258
#define OPT_RAMNET		259
#define OPT_DIRECTION		260
#define OPT_FRSYNC		262
#define OPT_BASE_ID		263
#define OPT_AREA_ID		264
#define OPT_SVP_INT		265
#define OPT_FBI			267
#define OPT_RX_CHANNEL		268
#define OPT_TX_CHANNEL		269
#define OPT_BASE_MAN		270
#define OPT_TXPOW		271
#define OPT_RSSI_PROC		272
#define OPT_RSSI_PERIOD		273
#define OPT_SCAN_TIME		274
#define OPT_BAD_BASE		275
#define OPT_GOOD_BASE		276
#define OPT_BETTER_BASE		277
#define OPT_UPFREQ		278
#define OPT_DOFREQ		279
#define OPT_SLOT_LEN		280
#define OPT_FREE_SLOTS		281
#define OPT_RAND_SLOTS		282
#define OPT_MAX_REP		283
#define OPT_MAX_ACCESS		284
#define OPT_TIMEOUT		285
#define OPT_FRI_INT		286
#define OPT_CYCLE_TIME		287
#define OPT_TIME_TO_NEXT	288
#define OPT_TRANS_TIME		289
#define OPT_EVAL_CUR		290
#define OPT_EVAL_OTH		291
#define OPT_DEEP_SLEEP		292
#define OPT_GATEWAY		293
#define OPT_GATEWAY_BIND	294
#define OPT_GATEWAY_MAN		295
#define OPT_GATEWAY_IP_MAN	296
#define OPT_BASE_MAX_REP	303
#define OPT_ACK_TIMEOUT		304
#define OPT_PENDING_Q		305
#define OPT_MOBILE_Q		306
#define OPT_AKT_THRESH		307
#define OPT_INACT_THRESH	308
#define OPT_MAX_ATD_REP		309
#define OPT_MAILBOX		310
#define OPT_MAILBOX_TIME	311
#define OPT_MAILBOX_SIZE	312
#define OPT_UL_DELAY		313
#define OPT_FIFO		314
#define OPT_FIFO_FILE		315
#define OPT_GROUP_REPS		316
#define OPT_UL_SLACK		317
#define OPT_SVP5_PERIOD		318
#define OPT_SVP5_TIMEOUT	319
#define OPT_SVP3_PERIOD		320
#define OPT_GATEWAY_ACT_MAN	321
#define OPT_SVP3_CHANNEL	322
#define OPT_GATEWAY_TUN		323
#define OPT_GATEWAY_TERM	324
#define OPT_GATEWAY_TERM_MAN	325
#define OPT_REVISION_INFO	326
#define OPT_SVP6_COUNT		327
#define OPT_EXPLAIN		328
#define OPT_BATTERY_SAVING	329
#define OPT_SVP5_RECOVER	330
#define OPT_RETRO_TIME		331
#define OPT_TIME_HOURLY		332
#define OPT_TIME_ON_REGISTER	333
#define OPT_SUBSCRIPTION	334
#define OPT_GROUP		335
#define OPT_IDLE_FILL		336
#define OPT_TURN_CYCLES		337

/* How an option's parameter is read into its variable */
enum option_kind {
	OPTION_FLAG,		/* no parameter: the variable is set to 1 */
	OPTION_INT,		/* a decimal integer */
	OPTION_DOUBLE,		/* a number */
	OPTION_MHZ,		/* a number in MHz, kept in Hz */
	OPTION_MINUTES,		/* a number in minutes, kept in seconds */
	OPTION_MS,		/* a number in milliseconds, kept in seconds */
	OPTION_TEXT,		/* a text, kept where the option parser holds it */
	OPTION_TEXT_COPY,	/* a text, copied */
	OPTION_MAN_HEX,		/* a MAN in hex */
	OPTION_MAN,		/* a MAN in decimal, octal with a leading 0 or hex with 0x */
	OPTION_SPECIAL,		/* read by the option's own function */
};

struct mobitex_option {
	int short_option;
	const char *long_option;
	enum option_kind kind;
	int *int_value;
	double *double_value;
	const char **text_value;
	uint32_t *man_value;
	int (*handle)(const char *text);	/* 1 on success, -EINVAL for a bad parameter */
	long max;			/* above 0: an integer or MAN must be 0..max, its protocol field */
};

#define U4_MAX		15		/* deep sleep inhibit, half of an SVP6 octet */
#define U6_MAX		63		/* base and area ID fields */
#define MAN_MAX		0xFFFFFF	/* 24-bit MAN */

/* 1 when the option has no range or the value is in it, else the error is printed */
static int option_in_range(const char *name, long value, long max)
{
	if (max <= 0 || (value >= 0 && value <= max))
		return 1;
	fprintf(stderr, "Option '--%s': %ld is outside 0..%ld.\n", name, value, max);
	return 0;
}

/* The value of a decimal integer option as atoi() reads it: leading white space and a sign are
 * taken, the digits up to the first other character are read, a text without digits gives 0 */
static int option_int(const char *text)
{
	return (int)strtol(text, NULL, DECIMAL_BASE);
}

/* The value of a number option as atof() reads it, 0 for a text that is no number */
static double option_double(const char *text)
{
	return strtod(text, NULL);
}

static int option_polarity(const char *text)
{
	if (text[0] == 'n' || text[0] == 'N' || option_int(text) == -1)
		polarity = -1.0;
	else if (text[0] == 'p' || text[0] == 'P' || option_int(text) == 1)
		polarity = 1.0;
	else {
		fprintf(stderr, "Given polarity is not positive nor negative, use '-h' for help.\n");
		return -EINVAL;
	}
	return 1;
}

/* A downlink channel, optionally followed by a comma and an uplink channel; without the uplink
 * channel, the list entry gets the duplex partner of the downlink channel */
static int option_svp3_channel(const char *text)
{
	const char *comma = strchr(text, ',');
	struct mobitex_svp3_chan *entry;
	int down, up;

	if (mobitex_svp3_list_n >= MOBITEX_SVP3_NEIGHBOURS) {
		fprintf(stderr, "At most %d --svp3-channel.\n", MOBITEX_SVP3_NEIGHBOURS);
		return -EINVAL;
	}
	entry = &mobitex_svp3_list[mobitex_svp3_list_n];
	down = option_int(text);
	up = comma ? option_int(comma + 1) : down - MOBITEX_DUPLEX_CHANNELS;
	if (!comma && up < 0) {
		fprintf(stderr, "--svp3-channel %s: no uplink channel %d below it, give it as <downlink>,<uplink>.\n",
			text, MOBITEX_DUPLEX_CHANNELS);
		return -EINVAL;
	}
	if (!option_in_range("svp3-channel", down, UINT16_MAX) || !option_in_range("svp3-channel", up, UINT16_MAX))
		return -EINVAL;
	entry->down = down;
	entry->up = up;
	if (comma)
		fprintf(stderr, "Warning: --svp3-channel %s: a Palm VII/VIIx ignores the uplink channel of the list "
			"(it reads only the downlink channel); it is sent for other terminals.\n", text);
	mobitex_svp3_list_n++;
	return 1;
}

static int option_idle_fill(const char *text)
{
	if (!strcmp(text, "carrier"))
		mobitex_idle_fill = MOBITEX_IDLE_FILL_CARRIER;
	else if (!strcmp(text, "alternate"))
		mobitex_idle_fill = MOBITEX_IDLE_FILL_ALTERNATE;
	else {
		fprintf(stderr, "--idle-fill: carrier or alternate.\n");
		return -EINVAL;
	}
	return 1;
}

static int option_svp6_count(const char *text)
{
	if (!strcmp(text, "mans"))
		mobitex_svp6_count = MOBITEX_SVP6_COUNT_MANS;
	else if (!strcmp(text, "blocks"))
		mobitex_svp6_count = MOBITEX_SVP6_COUNT_BLOCKS;
	else if (!strcmp(text, "both"))
		mobitex_svp6_count = MOBITEX_SVP6_COUNT_BOTH;
	else {
		fprintf(stderr, "--svp6-count: blocks, mans or both.\n");
		return -EINVAL;
	}
	return 1;
}

static int option_battery_saving(const char *text)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(battery_saving_presets); i++) {
		if (!strcmp(text, battery_saving_presets[i].name)) {
			battery_saving = (int)i;
			return 1;
		}
	}
	fprintf(stderr, "--battery-saving: fast, light, medium or max.\n");
	return -EINVAL;
}

/* The preset's values for those of cycle time, time to next and transaction time not given */
static void battery_saving_apply(void)
{
	const struct battery_saving_preset *preset = &battery_saving_presets[battery_saving];

	if (cycle_time < 0)
		cycle_time = preset->cycle_time;
	if (time_to_next < 0)
		time_to_next = preset->time_to_next;
	if (transaction_time < 0)
		transaction_time = preset->transaction_time;
}

/* A network's index in the frame sync table, or -1 for any network's word */
static int option_frsync(const char *text)
{
	int index = option_int(text);

	if (index < -1 || index >= MOBITEX_FRSYNC_COUNT) {
		fprintf(stderr, "Option '--frsync': %d is outside -1..%d.\n", index, MOBITEX_FRSYNC_COUNT - 1);
		return -EINVAL;
	}
	frsync_index = index;
	return 1;
}

static int option_revision_info(const char *text)
{
	if (!option_in_range("revision-info", option_int(text), UINT8_MAX))
		return -EINVAL;
	mobitex_revision_info = option_int(text);
	return 1;
}

static int option_gateway_term_man(const char *text)
{
	if (gateway_term_mans >= GATEWAY_TERM_MANS_MAX) {
		fprintf(stderr, "At most %d --gateway-term-man.\n", GATEWAY_TERM_MANS_MAX);
		return -EINVAL;
	}
	if (!option_in_range("gateway-term-man", (long)strtoul(text, NULL, 0), MAN_MAX))
		return -EINVAL;
	gateway_term_man[gateway_term_mans++] = strtoul(text, NULL, 0);
	return 1;
}

/* --group: the group MAN, this character, then the member MANs separated by GROUP_MEMBER_SEPARATOR */
#define GROUP_SEPARATOR		':'
#define GROUP_MEMBER_SEPARATOR	','
#define HEX_DIGITS		"0123456789abcdefABCDEF"

/* A MAN of 1 to MAN_HEX_DIGITS hex digits, not 0, at the start of text and followed by the end of
 * the text or by stop. 0 with the MAN and *end at the character after it, -EINVAL otherwise. */
static int option_man_hex_word(const char *text, char stop, uint32_t *man, const char **end)
{
	size_t digits = strspn(text, HEX_DIGITS);

	if (!digits || digits > MAN_HEX_DIGITS || (text[digits] && text[digits] != stop))
		return -EINVAL;
	*man = (uint32_t)strtoul(text, NULL, HEX_BASE);
	*end = text + digits;
	return *man ? 0 : -EINVAL;
}

/* The group with this MAN, a new one when there is none yet; NULL when the table is full */
static mobitex_group_t *option_group_get(uint32_t man)
{
	mobitex_group_t *group;
	int i;

	for (i = 0; i < mobitex_groups_n; i++) {
		if (mobitex_groups[i].man == man)
			return &mobitex_groups[i];
	}
	if (mobitex_groups_n >= MOBITEX_GROUPS_MAX)
		return NULL;
	group = &mobitex_groups[mobitex_groups_n++];
	group->man = man;
	group->members = 0;
	return group;
}

static int option_group(const char *text)
{
	mobitex_group_t *group;
	const char *separator;
	uint32_t man, member;

	if (option_man_hex_word(text, GROUP_SEPARATOR, &man, &separator) < 0 || *separator != GROUP_SEPARATOR) {
		fprintf(stderr, "--group %s: not \"<group MAN>:<member MAN>[,<member MAN>...]\" in hex.\n", text);
		return -EINVAL;
	}
	group = option_group_get(man);
	if (!group) {
		fprintf(stderr, "At most %d groups with --group.\n", MOBITEX_GROUPS_MAX);
		return -EINVAL;
	}
	do {
		if (option_man_hex_word(separator + 1, GROUP_MEMBER_SEPARATOR, &member, &separator) < 0) {
			fprintf(stderr, "--group %s: a member MAN is not 1 to %d hex digits other than 0.\n", text,
				MAN_HEX_DIGITS);
			return -EINVAL;
		}
		if (link_group_has_member(group, member))
			continue;
		if (group->members >= MOBITEX_GROUP_MEMBERS_MAX) {
			fprintf(stderr, "--group %s: at most %d members a group.\n", text, MOBITEX_GROUP_MEMBERS_MAX);
			return -EINVAL;
		}
		group->member[group->members++] = member;
	} while (*separator == GROUP_MEMBER_SEPARATOR);
	return 1;
}

static const struct mobitex_option mobitex_options[] = {
	{ OPT_RX_FREQ, "rx-freq", OPTION_MHZ, .double_value = &rx_frequency },
	{ OPT_TX_FREQ, "tx-freq", OPTION_MHZ, .double_value = &tx_frequency },
	{ 'D', "deviation", OPTION_DOUBLE, .double_value = &deviation },
	{ 'P', "polarity", OPTION_SPECIAL, .handle = option_polarity },
	{ OPT_IDLE_FILL, "idle-fill", OPTION_SPECIAL, .handle = option_idle_fill },
	{ OPT_SCRAMBLING, "scrambling", OPTION_INT, .int_value = &scrambling },
	{ OPT_RAMNET, "ramnet", OPTION_INT, .int_value = &ramnet },
	{ OPT_DIRECTION, "direction", OPTION_TEXT, .text_value = &direction },
	{ OPT_FRSYNC, "frsync", OPTION_SPECIAL, .handle = option_frsync },
	{ OPT_EXPLAIN, "explain", OPTION_FLAG, .int_value = &mobitex_explain },
	{ OPT_BASE_ID, "base-id", OPTION_INT, .int_value = &base_id, .max = U6_MAX },
	{ OPT_AREA_ID, "area-id", OPTION_INT, .int_value = &area_id, .max = U6_MAX },
	{ OPT_BASE_MAN, "base-man", OPTION_MAN_HEX, .man_value = &base_man, .max = MAN_MAX },
	{ OPT_SVP_INT, "svp-interval", OPTION_DOUBLE, .double_value = &svp_interval },
	{ OPT_FBI, "fbi", OPTION_INT, .int_value = &fbi },
	{ OPT_RX_CHANNEL, "rx-channel", OPTION_INT, .int_value = &rx_channel },
	{ OPT_TX_CHANNEL, "tx-channel", OPTION_INT, .int_value = &tx_channel },
	{ OPT_TXPOW, "txpow", OPTION_INT, .int_value = &txpow, .max = UINT8_MAX },
	{ OPT_RSSI_PROC, "rssi-proc", OPTION_INT, .int_value = &rssi_proc, .max = UINT8_MAX },
	{ OPT_RSSI_PERIOD, "rssi-period", OPTION_INT, .int_value = &rssi_period, .max = UINT8_MAX },
	{ OPT_SCAN_TIME, "scan-time", OPTION_INT, .int_value = &scan_time, .max = UINT8_MAX },
	{ OPT_BAD_BASE, "bad-base", OPTION_INT, .int_value = &bad_base, .max = UINT8_MAX },
	{ OPT_GOOD_BASE, "good-base", OPTION_INT, .int_value = &good_base, .max = UINT8_MAX },
	{ OPT_BETTER_BASE, "better-base", OPTION_INT, .int_value = &better_base, .max = UINT8_MAX },
	{ OPT_UPFREQ, "upfreq", OPTION_INT, .int_value = &upfreq_ch, .max = UINT16_MAX },
	{ OPT_DOFREQ, "dofreq", OPTION_INT, .int_value = &dofreq_ch, .max = UINT16_MAX },
	{ OPT_SVP3_CHANNEL, "svp3-channel", OPTION_SPECIAL, .handle = option_svp3_channel },
	{ OPT_SLOT_LEN, "slot-length", OPTION_INT, .int_value = &slot_length, .max = UINT8_MAX },
	{ OPT_FREE_SLOTS, "free-slots", OPTION_INT, .int_value = &free_slots, .max = UINT8_MAX },
	{ OPT_RAND_SLOTS, "rand-slots", OPTION_INT, .int_value = &rand_slots, .max = UINT8_MAX },
	{ OPT_MAX_REP, "max-rep", OPTION_INT, .int_value = &max_rep, .max = UINT8_MAX },
	{ OPT_MAX_ACCESS, "max-access", OPTION_INT, .int_value = &max_access, .max = UINT8_MAX },
	{ OPT_BASE_MAX_REP, "base-max-rep", OPTION_INT, .int_value = &mobitex_link_defaults.base_max_rep },
	{ OPT_ACK_TIMEOUT, "ack-timeout", OPTION_DOUBLE, .double_value = &mobitex_link_defaults.ack_timeout },
	{ OPT_PENDING_Q, "pending-queue", OPTION_INT, .int_value = &mobitex_link_defaults.pending_queue },
	{ OPT_MOBILE_Q, "mobile-queue", OPTION_INT, .int_value = &mobitex_link_defaults.mobile_queue },
	{ OPT_AKT_THRESH, "akt-threshold", OPTION_INT, .int_value = &mobitex_link_defaults.akt_threshold },
	{ OPT_INACT_THRESH, "inactivation-threshold", OPTION_INT, .int_value = &mobitex_link_defaults.inactivation },
	{ OPT_MAX_ATD_REP, "max-atd-rep", OPTION_INT, .int_value = &mobitex_link_defaults.max_atd_rep },
	{ OPT_MAILBOX, "mailbox", OPTION_INT, .int_value = &mobitex_link_defaults.mailbox, .max = 1 },
	{ OPT_MAILBOX_TIME, "mailbox-time", OPTION_MINUTES, .double_value = &mobitex_link_defaults.mailbox_time },
	{ OPT_MAILBOX_SIZE, "mailbox-size", OPTION_INT, .int_value = &mobitex_link_defaults.mailbox_size },
	{ OPT_RETRO_TIME, "retro-time", OPTION_INT, .int_value = &mobitex_link_defaults.retro_time, .max = 1 },
	{ OPT_TIME_HOURLY, "time-hourly", OPTION_INT, .int_value = &mobitex_link_defaults.time_hourly, .max = 1 },
	{ OPT_TIME_ON_REGISTER, "time-on-register", OPTION_INT, .int_value = &mobitex_link_defaults.time_on_register,
	  .max = 1 },
	{ OPT_UL_DELAY, "ul-delay", OPTION_MS, .double_value = &mobitex_link_defaults.ul_delay },
	{ OPT_UL_SLACK, "ul-slack", OPTION_MS, .double_value = &mobitex_link_defaults.ul_slack },
	{ OPT_TIMEOUT, "timeout", OPTION_INT, .int_value = &timeout_sec, .max = UINT8_MAX },
	{ OPT_FRI_INT, "fri-interval", OPTION_DOUBLE, .double_value = &fri_interval },
	{ OPT_TURN_CYCLES, "turn-cycles", OPTION_INT, .int_value = &mobitex_link_defaults.turn_cycles,
	  .max = TURN_CYCLES_MAX },
	{ OPT_CYCLE_TIME, "cycle-time", OPTION_INT, .int_value = &cycle_time, .max = UINT8_MAX },
	{ OPT_TIME_TO_NEXT, "time-to-next", OPTION_INT, .int_value = &time_to_next, .max = UINT8_MAX },
	{ OPT_TRANS_TIME, "transaction-time", OPTION_INT, .int_value = &transaction_time, .max = UINT8_MAX },
	{ OPT_EVAL_CUR, "eval-current", OPTION_INT, .int_value = &eval_current, .max = UINT8_MAX },
	{ OPT_EVAL_OTH, "eval-others", OPTION_INT, .int_value = &eval_others, .max = UINT8_MAX },
	{ OPT_DEEP_SLEEP, "deep-sleep-inhibit", OPTION_INT, .int_value = &deep_sleep_inhibit, .max = U4_MAX },
	{ OPT_GATEWAY, "gateway", OPTION_TEXT_COPY, .text_value = &gateway },
	{ OPT_GATEWAY_BIND, "gateway-bind", OPTION_TEXT_COPY, .text_value = &gateway_bind },
	{ OPT_GATEWAY_MAN, "gateway-man", OPTION_MAN, .man_value = &gateway_man, .max = MAN_MAX },
	{ OPT_GATEWAY_IP_MAN, "gateway-ip-man", OPTION_MAN, .man_value = &gateway_ip_man, .max = MAN_MAX },
	{ OPT_GATEWAY_ACT_MAN, "gateway-act-man", OPTION_MAN, .man_value = &gateway_act_man, .max = MAN_MAX },
	{ OPT_GATEWAY_TUN, "gateway-tun", OPTION_TEXT_COPY, .text_value = &gateway_tun },
	{ OPT_GATEWAY_TERM, "gateway-term", OPTION_TEXT_COPY, .text_value = &gateway_term },
	{ OPT_GATEWAY_TERM_MAN, "gateway-term-man", OPTION_SPECIAL, .handle = option_gateway_term_man },
	{ OPT_REVISION_INFO, "revision-info", OPTION_SPECIAL, .handle = option_revision_info },
	{ OPT_SVP6_COUNT, "svp6-count", OPTION_SPECIAL, .handle = option_svp6_count },
	{ OPT_BATTERY_SAVING, "battery-saving", OPTION_SPECIAL, .handle = option_battery_saving },
	{ OPT_FIFO, "fifo", OPTION_TEXT_COPY, .text_value = &msg_fifo_path },
	{ OPT_FIFO_FILE, "fifo-file", OPTION_TEXT_COPY, .text_value = &msg_fifo_file },
	{ OPT_GROUP_REPS, "group-reps", OPTION_INT, .int_value = &mobitex_link_defaults.group_reps },
	{ OPT_GROUP, "group", OPTION_SPECIAL, .handle = option_group },
	{ OPT_SVP5_PERIOD, "svp5-period", OPTION_INT, .int_value = &mobitex_link_defaults.svp5_period },
	{ OPT_SVP5_TIMEOUT, "svp5-timeout", OPTION_MINUTES, .double_value = &mobitex_link_defaults.svp5_timeout },
	{ OPT_SVP5_RECOVER, "svp5-recover", OPTION_DOUBLE, .double_value = &mobitex_link_defaults.svp5_recover },
	{ OPT_SVP3_PERIOD, "svp3-period", OPTION_INT, .int_value = &mobitex_link_defaults.svp3_period },
	{ OPT_SUBSCRIPTION, "subscription", OPTION_SPECIAL, .handle = psub_option },
};

#define MOBITEX_OPTIONS_COUNT	(sizeof(mobitex_options) / sizeof(mobitex_options[0]))

static void add_options(void)
{
	size_t i;

	main_mobile_add_options();
	for (i = 0; i < MOBITEX_OPTIONS_COUNT; i++)
		option_add(mobitex_options[i].short_option, mobitex_options[i].long_option,
			   mobitex_options[i].kind != OPTION_FLAG);
}

static const struct mobitex_option *option_find(int short_option)
{
	size_t i;

	for (i = 0; i < MOBITEX_OPTIONS_COUNT; i++) {
		if (mobitex_options[i].short_option == short_option)
			return &mobitex_options[i];
	}
	return NULL;
}

static int option_is_double(enum option_kind kind)
{
	return kind == OPTION_DOUBLE || kind == OPTION_MHZ || kind == OPTION_MINUTES || kind == OPTION_MS;
}

/* Stores the option's parameter; a flag has no parameter, so its text is not read */
static int option_set(const struct mobitex_option *option, int argi, char **argv)
{
	if (option_is_double(option->kind) && !isfinite(option_double(argv[argi]))) {
		fprintf(stderr, "Option '--%s': '%s' is not a finite number.\n", option->long_option, argv[argi]);
		return -EINVAL;
	}
	switch (option->kind) {
	case OPTION_FLAG:
		*option->int_value = 1;
		break;
	case OPTION_INT:
		if (!option_in_range(option->long_option, option_int(argv[argi]), option->max))
			return -EINVAL;
		*option->int_value = option_int(argv[argi]);
		break;
	case OPTION_DOUBLE:
		*option->double_value = option_double(argv[argi]);
		break;
	case OPTION_MHZ:
		*option->double_value = option_double(argv[argi]) * HZ_PER_MHZ;
		break;
	case OPTION_MINUTES:
		*option->double_value = option_double(argv[argi]) * MOBITEX_S_PER_MINUTE;
		break;
	case OPTION_MS:
		*option->double_value = option_double(argv[argi]) / MOBITEX_MS_PER_S;
		break;
	case OPTION_TEXT:
		*option->text_value = argv[argi];
		break;
	case OPTION_TEXT_COPY:
		*option->text_value = options_strdup(argv[argi]);
		break;
	case OPTION_MAN_HEX:
		if (!option_in_range(option->long_option, (long)strtoul(argv[argi], NULL, HEX_BASE), option->max))
			return -EINVAL;
		*option->man_value = (uint32_t)strtoul(argv[argi], NULL, HEX_BASE);
		break;
	case OPTION_MAN:
		if (!option_in_range(option->long_option, (long)strtoul(argv[argi], NULL, 0), option->max))
			return -EINVAL;
		*option->man_value = strtoul(argv[argi], NULL, 0);
		break;
	case OPTION_SPECIAL:
		return option->handle(argv[argi]);
	}
	return 1;
}

static int handle_options(int short_option, int argi, char **argv)
{
	const struct mobitex_option *option = option_find(short_option);

	if (!option)
		return main_mobile_handle_options(short_option, argi, argv);
	if (short_option == OPT_UL_DELAY)
		mobitex_link_defaults.ul_delay_given = 1;
	if (short_option == OPT_UL_SLACK)
		mobitex_link_defaults.ul_slack_given = 1;
	return option_set(option, argi, argv);
}

/* Reads the configuration file, then the command line: 1 or more to start, 0 after the help,
 * below 0 for a bad option */
static int read_options(int argc, char *argv[])
{
	int argi;

	add_options();
	if (options_config_file(argc, argv, CONFIG_FILE, handle_options) < 0)
		return -EINVAL;
	argi = options_command_line(argc, argv, handle_options);
	if (argi < 0)
		return -EINVAL;
	return argi;
}

/* ---- Text messages from the FIFO ---- */

/* A line of a MAN in hex, a comma and the text: 0 with the MAN and the text, -EINVAL for any
 * other line */
static int msg_line_parse(const char *line, uint32_t *man, const char **text)
{
	const char *comma = strchr(line, ',');
	unsigned long value;
	char *end;

	if (!comma)
		return -EINVAL;
	value = strtoul(line, &end, HEX_BASE);
	if (end != comma || !value || value > MAN_MAX)
		return -EINVAL;
	*man = (uint32_t)value;
	*text = comma + 1;
	return 0;
}

/* ---- DTESERV MPAKs from the FIFO ---- */

/* The characters between the words of a command line */
#define MSG_WORD_SPACES		" \t"
/* The most hex digits of the AREALIST bitmap and of its command */
#define AREA_BITMAP_HEX_DIGITS	16
#define AREA_COMMAND_HEX_DIGITS	1

/* What follows the addressee's MAN on a DTESERV command line */
enum dteserv_args {
	DTESERV_ARGS_NONE,	/* nothing */
	DTESERV_ARGS_SUB_MAN,	/* a subscription MAN */
	DTESERV_ARGS_MAN_LIST,	/* 0 to MPAK_FLEXLIST_SLOTS subscription MANs */
	DTESERV_ARGS_AREALIST,	/* the area bitmap and the command */
};

/* The DTESERV MPAKs the base sends from the FIFO: a line names the type (as the MIS does), the
 * addressee's MAN and the type's arguments, all in hex, separated by spaces */
static const struct dteserv_command {
	uint8_t mpak_type;
	enum dteserv_args args;
	const char *usage;
} dteserv_commands[] = {
	{ MPAK_DTE_TIME, DTESERV_ARGS_NONE, "TIME <MAN>" },
	{ MPAK_DTE_ROAMORD, DTESERV_ARGS_NONE, "ROAMORD <MAN>" },
	{ MPAK_DTE_INFOREQ, DTESERV_ARGS_NONE, "INFOREQ <MAN>" },
	{ MPAK_DTE_ESNREQ, DTESERV_ARGS_NONE, "ESNREQ <MAN>" },
	{ MPAK_DTE_DIE, DTESERV_ARGS_NONE, "DIE <MAN>" },
	{ MPAK_DTE_LIVE, DTESERV_ARGS_NONE, "LIVE <MAN>" },
	{ MPAK_DTE_LOGOUTORD, DTESERV_ARGS_SUB_MAN, "LOGOUTORD <MAN> <subscription MAN>" },
	{ MPAK_DTE_FLEXLIST, DTESERV_ARGS_MAN_LIST, "FLEXLIST <MAN> [<subscription MAN> ...]" },
	{ MPAK_DTE_AREALIST, DTESERV_ARGS_AREALIST, "AREALIST <MAN> <bitmap, up to 16 hex digits> <command 0|1>" },
};

/* Read the next word of a command line at *rest as a hex number of at most max_digits digits, and move *rest
 * past it. 0 with the value, -EINVAL if there is no such word. */
static int msg_word_hex(const char **rest, int max_digits, unsigned long long *value)
{
	const char *word = *rest + strspn(*rest, MSG_WORD_SPACES);
	size_t len = strcspn(word, MSG_WORD_SPACES);
	char *end;

	if (!len || len > (size_t)max_digits || strspn(word, "0123456789abcdefABCDEF") < len)
		return -EINVAL;
	*value = strtoull(word, &end, HEX_BASE);
	*rest = end;
	return 0;
}

/* Read the next word as a MAN other than 0 */
static int msg_word_man(const char **rest, uint32_t *man)
{
	unsigned long long value;

	if (msg_word_hex(rest, MAN_HEX_DIGITS, &value) < 0 || !value)
		return -EINVAL;
	*man = (uint32_t)value;
	return 0;
}

/* The line has another word */
static int msg_word_follows(const char *rest)
{
	return rest[strspn(rest, MSG_WORD_SPACES)] != '\0';
}

/* The arguments after the addressee's MAN as the type's payload. Returns its length, or -EINVAL. */
static int msg_dteserv_payload(const struct dteserv_command *command, const char **rest, uint8_t *payload)
{
	unsigned long long bitmap, area_command;
	uint32_t man;
	int count = 0;

	switch (command->args) {
	case DTESERV_ARGS_NONE:
		return 0;
	case DTESERV_ARGS_SUB_MAN:
		if (msg_word_man(rest, &man) < 0)
			return -EINVAL;
		osmo_store32be_ext(man, payload + MPAK_DTE_AT_SUB_MAN, MOBITEX_MAN_BYTES);
		return MPAK_DTE_AT_SUB_MAN + MOBITEX_MAN_BYTES;
	case DTESERV_ARGS_MAN_LIST:
		while (msg_word_follows(*rest)) {
			if (count == MPAK_FLEXLIST_SLOTS || msg_word_man(rest, &man) < 0)
				return -EINVAL;
			osmo_store32be_ext(man, payload + MPAK_DTE_AT_LIST_MANS + (size_t)count * MOBITEX_MAN_BYTES,
					   MOBITEX_MAN_BYTES);
			count++;
		}
		payload[MPAK_DTE_AT_LIST_COUNT] = (uint8_t)count;
		return MPAK_DTE_AT_LIST_MANS + MPAK_FLEXLIST_SLOTS * MOBITEX_MAN_BYTES;
	case DTESERV_ARGS_AREALIST:
		if (msg_word_hex(rest, AREA_BITMAP_HEX_DIGITS, &bitmap) < 0
		 || msg_word_hex(rest, AREA_COMMAND_HEX_DIGITS, &area_command) < 0
		 || area_command > MPAK_AREALIST_CMD_OTHER_FEE)
			return -EINVAL;
		osmo_store64be(bitmap, payload + MPAK_DTE_AT_AREA_BITMAP);
		payload[MPAK_DTE_AT_AREA_COMMAND] = (uint8_t)area_command;
		return MPAK_DTE_AT_AREA_COMMAND + 1;
	}
	return -EINVAL;
}

/* A line that names a DTESERV type: the MPAK is sent. 0 when it is sent or refused, -ENOENT when
 * the first word names no command. */
static int msg_dteserv_command(const char *line)
{
	uint8_t payload[MPAK_DTE_AT_LIST_MANS + MPAK_FLEXLIST_SLOTS * MOBITEX_MAN_BYTES] = { 0 };
	const struct dteserv_command *command = NULL;
	size_t word = strcspn(line, MSG_WORD_SPACES);
	const char *rest = line + word;
	uint32_t man;
	size_t i;
	int len = -EINVAL;

	for (i = 0; i < ARRAY_SIZE(dteserv_commands); i++) {
		const char *name = mobitex_dteserv_name(dteserv_commands[i].mpak_type);

		if (strlen(name) == word && !strncmp(line, name, word))
			command = &dteserv_commands[i];
	}
	if (!command)
		return -ENOENT;
	if (msg_word_man(&rest, &man) == 0)
		len = msg_dteserv_payload(command, &rest, payload);
	if (len < 0 || msg_word_follows(rest)) {
		LOGP(DDSP, LOGL_ERROR, "Message line '%s': not \"%s\".\n", line, command->usage);
		return 0;
	}
	mobitex_dteserv_send(man, command->mpak_type, len ? payload : NULL, len);
	return 0;
}

/* A line "TEXTHEX <MAN> <hex bytes>": a text message of any bytes, zero bytes included. 0 when it is
 * sent or refused, -ENOENT when the first word is another one. */
static int msg_texthex_command(const char *line)
{
	static const char name[] = "TEXTHEX";
	uint8_t text[MOBITEX_TEXT_MAX_BYTES];
	size_t word = strcspn(line, MSG_WORD_SPACES);
	const char *rest = line + word;
	uint32_t man;
	int len = -EINVAL;

	if (word != strlen(name) || strncmp(line, name, word) != 0)
		return -ENOENT;
	if (msg_word_man(&rest, &man) == 0)
		len = osmo_hexparse(rest, text, sizeof(text));
	if (len <= 0) {
		LOGP(DDSP, LOGL_ERROR, "Message line '%s': not \"TEXTHEX <MAN> <1 to %d bytes in hex>\".\n", line,
		     MOBITEX_TEXT_MAX_BYTES);
		return 0;
	}
	mobitex_msg_send(man, (const char *)text, len);
	return 0;
}

static void msg_line_send(const char *line)
{
	const char *text;
	uint32_t man;

	if (msg_dteserv_command(line) == 0 || msg_texthex_command(line) == 0)
		return;
	if (msg_line_parse(line, &man, &text) == 0) {
		mobitex_msg_send(man, text, (int)strlen(text));
		return;
	}
	LOGP(DDSP, LOGL_ERROR, "Message line '%s': not \"<MAN hex>,<text>\" nor a DTESERV command (see --help).\n",
	     line);
}

static void msg_fifo_handler(void)
{
	const char *line;

	if (!msg_fifo_path && !msg_fifo_file)
		return;
	msg_fifo_read(&msg_fifo);
	while ((line = msg_fifo_line(&msg_fifo)))
		msg_line_send(line);
}

int msg_receive(const char *text)
{
	printf("Received: %s\n", text);
	return 0;
}

/* ---- Start and end ---- */

/* The frequency of --rx-channel or --tx-channel (name "rx" or "tx") in the band of --fbi */
static int channel_frequency(const char *name, const char *name_upper, int channel, double *frequency)
{
	double mhz = mobitex_fbi_to_freq(fbi, channel);

	if (mhz < 0) {
		fprintf(stderr, "Unknown FBI %d for --%s-channel. Use 0, 3, 4, or 5.\n", fbi, name);
		return -EINVAL;
	}
	*frequency = mhz * HZ_PER_MHZ;
	printf("%s channel %d (FBI %d) -> %.5f MHz\n", name_upper, channel, fbi, mhz);
	return 0;
}

static int channels_to_frequencies(void)
{
	if (rx_channel >= 0 && channel_frequency("rx", "RX", rx_channel, &rx_frequency) < 0)
		return -EINVAL;
	if (tx_channel >= 0 && channel_frequency("tx", "TX", tx_channel, &tx_frequency) < 0)
		return -EINVAL;
	return 0;
}

/* The receiver always runs; Mobitex is FDD, so a transmit frequency must differ from it */
static int frequencies_check(void)
{
	if (loopback)
		return 0;
	if (rx_frequency <= 0.0) {
		fprintf(stderr, "No receive frequency: give --rx-freq or --rx-channel.\n");
		return -EINVAL;
	}
	if (tx_frequency > 0.0 && rx_frequency == tx_frequency) {
		fprintf(stderr, "Mobitex is FDD: TX and RX frequencies must differ.\n");
		return -EINVAL;
	}
	return 0;
}

/* A base that transmits announces its channel pair in SVP2 and SVP3. The downlink channel defaults
 * to --tx-channel, the uplink channel must be given. */
static int channel_pair_check(void)
{
	if (dofreq_ch == 0 && tx_channel >= 0)
		dofreq_ch = tx_channel;
	if (loopback || !tx)
		return 0;
	if (dofreq_ch == 0) {
		fprintf(stderr, "No downlink channel number to announce: give --tx-channel or --dofreq.\n");
		return -EINVAL;
	}
	if (upfreq_ch == 0) {
		fprintf(stderr, "No uplink channel number to announce: give --upfreq.");
		if (dofreq_ch > MOBITEX_DUPLEX_CHANNELS)
			fprintf(stderr, " For downlink channel %d a Palm VII/VIIx uses %d (downlink - %d).", dofreq_ch,
				dofreq_ch - MOBITEX_DUPLEX_CHANNELS, MOBITEX_DUPLEX_CHANNELS);
		fprintf(stderr, "\n");
		return -EINVAL;
	}
	if (upfreq_ch != dofreq_ch - MOBITEX_DUPLEX_CHANNELS)
		fprintf(stderr, "Warning: --upfreq %d is not downlink channel %d - %d: a Palm VII/VIIx ignores it and "
			"transmits on channel %d.\n", upfreq_ch, dofreq_ch, MOBITEX_DUPLEX_CHANNELS,
			dofreq_ch - MOBITEX_DUPLEX_CHANNELS);
	return 0;
}

static int transceiver_create(uint16_t bitsync)
{
	int rc;

	if (!(rx_frequency > 0.0 || tx_frequency > 0.0))
		return 0;
	rc = mobitex_create("mobitex", rx_frequency, tx_frequency,
			    num_device ? dsp_device[0] : "", use_sdr,
			    dsp_samplerate, rx_gain, tx_gain,
			    tx, 1,
			    deviation, polarity,
			    scrambling, ramnet,
			    bitsync, frsync_index,
			    base_id, area_id, base_man,
			    svp_interval, fbi,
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
		return rc;
	}
	return 0;
}

static int link_timing_out_of_range(const mobitex_link_params_t *link)
{
	return link->ul_delay < UL_DELAY_MIN_S || link->ul_delay > UL_DELAY_MAX_S
	    || link->ul_slack < UL_SLACK_MIN_S || link->ul_slack > UL_SLACK_MAX_S
	    || link->ack_timeout < ACK_TIMEOUT_MIN_S || link->ack_timeout > ACK_TIMEOUT_MAX_S;
}

static int link_counts_out_of_range(const mobitex_link_params_t *link)
{
	return link->base_max_rep < 0 || link->base_max_rep > BASE_MAX_REP_MAX
	    || link->mobile_queue < 1 || link->mobile_queue > MOBILE_QUEUE_MAX
	    || link->pending_queue < 1 || link->pending_queue > PENDING_QUEUE_MAX
	    || link->max_atd_rep < 0 || link->max_atd_rep > MAX_ATD_REP_MAX
	    || link->group_reps < 1 || link->group_reps > GROUP_REPS_MAX
	    || link->turn_cycles < 1 || link->turn_cycles > TURN_CYCLES_MAX
	    || link->inactivation < 1 || link->inactivation > INACTIVATION_MAX
	    || link->akt_threshold < 0
	    || (link->akt_threshold && link->akt_threshold >= link->inactivation);
}

static int sweep_out_of_range(const mobitex_link_params_t *link)
{
	return fri_interval < FRI_INTERVAL_MIN_S || fri_interval > FRI_INTERVAL_MAX_S || svp_interval < 0.0
	    || link->svp3_period < 1 || link->svp3_period > SVP_PERIOD_MAX || !(link->svp3_period & 1)
	    || link->svp5_period < 1 || link->svp5_period > SVP_PERIOD_MAX || !(link->svp5_period & 1)
	    || (link->svp5_recover
		&& (link->svp5_recover < SVP5_RECOVER_MIN_S || link->svp5_recover > SVP5_RECOVER_MAX_S))
	    || link->svp5_timeout < SVP5_TIMEOUT_MIN_MIN * MOBITEX_S_PER_MINUTE
	    || link->svp5_timeout > SVP5_TIMEOUT_MAX_MIN * MOBITEX_S_PER_MINUTE
	    || cycle_time < CYCLE_TIME_MIN || cycle_time > CYCLE_TIME_MAX
	    || time_to_next < 1 || time_to_next > cycle_time - 1
	    || transaction_time < TRANSACTION_TIME_MIN || transaction_time > TRANSACTION_TIME_MAX;
}

/* Timing values that would leave the channel unusable are refused */
static int link_parameters_check(void)
{
	const mobitex_link_params_t *link = &mobitex_link_defaults;

	if (link_timing_out_of_range(link) || link_counts_out_of_range(link) || sweep_out_of_range(link)) {
		fprintf(stderr, "Link parameters out of range: --ul-delay 0..1000 ms, --ul-slack 50..300 ms,\n"
			"--ack-timeout 0.5..10 s, --base-max-rep 0..8, --mobile-queue 1..100, "
			"--pending-queue 1..10000,\n"
			"--max-atd-rep 0..10, --group-reps 1..10, --inactivation-threshold 1..99,\n"
			"--akt-threshold 0 or less than the inactivation threshold, --svp5-period odd 1..15,\n"
			"--svp5-timeout 5..1440 min, --svp5-recover 0 or 10..3600 s, --svp3-period odd 1..15,\n"
			"--fri-interval 0.5..30 s, --svp-interval 0 or more, --turn-cycles 1..4, --cycle-time 8..255,\n"
			"--time-to-next 1..cycle-time - 1, --transaction-time 12..255 (MIS ranges; the lower\n"
			"bounds: a cycle must hold the SVP6 burst and the longest frame, 32 blocks, and the\n"
			"awake time of a battery-saving mobile that frame and its answer).\n");
		return -EINVAL;
	}
	if (time_to_next < TIME_TO_NEXT_STANDBY_MIN)
		fprintf(stderr, "Note: with --time-to-next %d a battery-saving Palm never stands by "
			"(its stand-by timer TIME_TO_NEXT x 250 ms - 1.5 s is not positive).\n", time_to_next);
	return 0;
}

/* 1 when man is the network's, the All Terminals Group's or a gateway's MAN */
static int man_is_reserved(uint32_t man)
{
	int i;

	if (man == DEFAULT_BASE_MAN || man == base_man || man == MOBITEX_ALL_TERMINALS_GROUP || man == gateway_man
	 || man == gateway_ip_man || man == gateway_act_man)
		return 1;
	if (!gateway_term_mans)
		return man == MOBITEX_GW_TERM_MAN_DEFAULT || man == MOBITEX_GW_TERM_REG_MAN_DEFAULT;
	for (i = 0; i < gateway_term_mans; i++) {
		if (man == gateway_term_man[i])
			return 1;
	}
	return 0;
}

/* A personal subscription must not take a MAN the network, a group or a gateway has */
static int subscriptions_check(void)
{
	int i;

	for (i = 0; i < psub_count(); i++) {
		if (man_is_reserved(psub_man(i))) {
			fprintf(stderr, "--subscription %06X: that MAN is the network's, the All Terminals Group's "
				"or a gateway's.\n", psub_man(i));
			return -EINVAL;
		}
	}
	return 0;
}

/* What else the MAN is that a group MAN must not be, or NULL */
static const char *group_man_clash(uint32_t man)
{
	int i;

	if (man_is_reserved(man))
		return "the network's, the All Terminals Group's or a gateway's MAN";
	for (i = 0; i < psub_count(); i++) {
		if (man == psub_man(i))
			return "a personal subscription's MAN";
	}
	for (i = 0; i < mobitex_groups_n; i++) {
		if (link_group_has_member(&mobitex_groups[i], man))
			return "a member's MAN";
	}
	return NULL;
}

/* A mobile must not be a member of more groups than its GROUPLIST holds */
static int group_members_check(const mobitex_group_t *group)
{
	uint32_t groups[MOBITEX_GROUPS_MAX];
	int i;

	for (i = 0; i < group->members; i++) {
		if (link_groups_of(group->member[i], groups, MOBITEX_GROUPS_MAX) > MOBITEX_MEMBER_GROUPS_MAX) {
			fprintf(stderr, "--group: MAN %06X is a member of more than %d groups.\n", group->member[i],
				MOBITEX_MEMBER_GROUPS_MAX);
			return -EINVAL;
		}
	}
	return 0;
}

/* The groups of --group are refused when a group MAN is also another MAN, or for their members */
static int groups_check(void)
{
	int i;

	for (i = 0; i < mobitex_groups_n; i++) {
		const char *clash = group_man_clash(mobitex_groups[i].man);

		if (clash) {
			fprintf(stderr, "--group: group MAN %06X is %s.\n", mobitex_groups[i].man, clash);
			return -EINVAL;
		}
		if (group_members_check(&mobitex_groups[i]) < 0)
			return -EINVAL;
	}
	return 0;
}

static int gateways_start(void)
{
	if (gateway && mobitex_gw_init(gateway, gateway_bind, gateway_man, gateway_ip_man, gateway_act_man) < 0)
		return -EINVAL;
	if (gateway_tun && mobitex_gw_tun_init(gateway_tun, gateway_ip_man) < 0)
		return -EINVAL;
	if (gateway_term && !gateway_term_mans) {
		gateway_term_man[gateway_term_mans++] = MOBITEX_GW_TERM_MAN_DEFAULT;
		gateway_term_man[gateway_term_mans++] = MOBITEX_GW_TERM_REG_MAN_DEFAULT;
	}
	if (gateway_term && mobitex_gw_term_init(gateway_term, gateway_term_man, gateway_term_mans) < 0)
		return -EINVAL;
	return 0;
}

/* Everything after the options up to the main loop; below 0 when the base cannot run */
static int base_start(uint16_t bitsync)
{
	if (channels_to_frequencies() < 0)
		return -EINVAL;
	battery_saving_apply();
	tx = loopback || tx_frequency > 0.0;
	main_mobile_set_directions(tx, 1);
	if (frequencies_check() < 0)
		return -EINVAL;
	if (channel_pair_check() < 0)
		return -EINVAL;
	if (transceiver_create(bitsync) < 0)
		return -EINVAL;
	if (link_parameters_check() < 0)
		return -EINVAL;
	if (subscriptions_check() < 0)
		return -EINVAL;
	if (groups_check() < 0)
		return -EINVAL;
	if (gateways_start() < 0)
		return -EINVAL;
	if ((msg_fifo_path || msg_fifo_file) && msg_fifo_open(&msg_fifo, msg_fifo_path, NULL, msg_fifo_file) < 0)
		return -EINVAL;
	return 0;
}

static void base_stop(void)
{
	if (msg_fifo_path || msg_fifo_file)
		msg_fifo_close(&msg_fifo);
	mobitex_gw_term_exit();
	mobitex_gw_tun_exit();
	mobitex_gw_exit();
	while (sender_head)
		mobitex_destroy(sender_head);
	main_mobile_exit();
	fm_exit();
	options_free();
}

/* Exit code 1 for a bad option or when the base could not start, 0 otherwise */
int main(int argc, char *argv[])
{
	uint16_t bitsync;
	int rc;
	int started;

	uses_emphasis = 0;
	main_mobile_init("0123456789", NULL, NULL, NULL, NULL);
	/* data only: no call socket unless -o asks for one */
	main_mobile_set_no_calls();

	rc = read_options(argc, argv);
	if (rc < 0)
		return EXIT_FAILURE;
	if (rc == 0)
		return EXIT_SUCCESS;

	/* the bit sync of the direction this end sends in */
	bitsync = (direction && direction[0] == 'm') ? MOBITEX_BITSYNC_MOBILE : MOBITEX_BITSYNC_BASE;
	fm_init(fast_math);

	started = (base_start(bitsync) == 0);
	if (started) {
		mobitex_control_add();
		main_mobile_loop("mobitex", &quit, msg_fifo_handler, "");
		mobitex_control_remove();
	}
	base_stop();
	return started ? EXIT_SUCCESS : EXIT_FAILURE;
}
