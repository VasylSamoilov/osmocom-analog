/* ERMES (European Radio Message System) main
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

#define _GNU_SOURCE	/* strptime */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <time.h>
#include <sys/time.h>
#include <sys/stat.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/main_mobile.h"
#include "../liboptions/options.h"
#include "../libfm/fm.h"
#include "../libmobile/msg_fifo.h"
#include "ermes.h"

/* exit codes (--help, docs/HEADLESS.md); 3: the SDR's TX broke while running (main_mobile_exit()) */
#define EXIT_USAGE	1	/* a bad option or a combination that can't work: nothing started */

#define MSG_SEND_NAME "ermes_msg_send"
#define MSG_SEND_DEFAULT CONTROL_PRIVATE_DIR "/" MSG_SEND_NAME
#define MAX_START_PAGES 16

static const char *book_file = NULL;

static const char *msg_send_path = NULL;	/* --fifo, NULL: MSG_SEND_DEFAULT */
static const char *msg_send_file = NULL;
static msg_fifo_t msg_fifo;

static int tx = 0;		/* we transmit */
static int rx = 0;		/* we receive */

/* per channel, in the order of -k: polarity (-P) and frequency subset indicator (--fsi) */
static double polarity[MAX_SENDER];
static int num_polarity = 0;
static int fsi[MAX_SENDER];
static int num_fsi = 0;
/* Default network: the factory setting of NEC ERMES pagers (ERM1BV2 ROM map: zone 2, country 1,
 * operator 2, paging area 0), so a pager as delivered answers without options. */
#define DEFAULT_ZONE		2
#define DEFAULT_COUNTRY		1
#define DEFAULT_OPERATOR	2
#define DEFAULT_PA		0
static ermes_network_t net = { .zone = DEFAULT_ZONE, .country = DEFAULT_COUNTRY, .operator = DEFAULT_OPERATOR,
			       .pa = DEFAULT_PA, .bai = 0, .fsi = ERMES_FSI_ALL };
static const char *start_pages[MAX_START_PAGES];
static int num_start_pages = 0;
static double page_delay = 30.0;
static double start_time;

#define OPT_ZONE	256
#define OPT_COUNTRY	257
#define OPT_OPERATOR	258
#define OPT_PA		259
#define OPT_FSI		260
#define OPT_FIFO	261
#define OPT_FIFO_FILE	262
#define OPT_PAGE	263
#define OPT_PAGE_DELAY	264
#define OPT_BOOK	265
#define OPT_CHARSET	266
#define OPT_CHARSET_PRINT 267
#define OPT_SSI		268
#define OPT_CLOCK	269
#define OPT_SSI_HOLD	270
#define OPT_URGENT	271
#define OPT_ALERT	272
#define OPT_TX_LATENCY	273
#define OPT_YEAR_FROM	274
#define OPT_PRIORITY	275
#define OPT_RETRANSMIT	276
#define OPT_RETRANSMIT_WINDOW 277
#define OPT_GROUP_FIG16	279
#define OPT_UTC_RELOCK	280
#define OPT_SUBMESSAGE	281
#define OPT_LASTNUM_INTERVAL 282
#define OPT_TEST_SIGNAL	283
#define OPT_BOOK_SAVE	284
#define OPT_BAI		285
#define OPT_LASTNUM_TTL	286
#define OPT_LONG_EXCLUSIVE 287
#define OPT_NETWORK_VERSION 288
#define OPT_SSI_FIELD	289
#define OPT_ETI_ALWAYS	290
#define OPT_MAX_ALPHA	291
#define OPT_MAX_NUMERIC	292
#define OPT_MAX_TRANSPARENT 293

void print_help(const char *arg0)
{
	main_mobile_print_help(arg0, "-k 1..16 | -k list ");
	/*      -                                                                             - */
	printf(" -k --kanal 1..%d\n", ERMES_CHANNELS);
	printf("        ERMES channel n: %.3f + n * %.3f MHz (ETS 300 133-4 ed.2 8.2).\n",
	       ERMES_CHANNEL_BASE_HZ / 1e6, ERMES_CHANNEL_STEP_HZ / 1e6);
	printf("        Edition 1 (1992) and early pagers count from 0 at %.3f MHz: their\n",
	       (ERMES_CHANNEL_BASE_HZ + ERMES_CHANNEL_STEP_HZ) / 1e6);
	printf("        channel 8 is -k 9 here (a NEC PA3E6-1A home channel 8 = 169.625 MHz).\n");
	printf("        Several -k: one network on several channels, one clock, one queue; each\n");
	printf("        channel carries the pages of the receivers of its frequency subset (--fsi).\n");
	printf(" -T --tx\n");
	printf("        Transmit the ERMES network on the given channels. (default)\n");
	printf(" -R --rx\n");
	printf("        Receive ERMES on the given channels (decode another network or our own).\n");
	printf("        If none of the options -T nor -R is given, only transmitter is enabled;\n");
	printf("        -R alone takes no pages. Loopback: both.\n");
	printf(" -P --polarity normal | inverted\n");
	printf("        Normal: dibit 10 = +%.1f Hz (ETS 300 133-4 Table 17). Once per -k, in\n", ERMES_DEVIATION_HZ);
	printf("        the same order (one: all channels). The standard has normal only; inverted\n");
	printf("        is for a radio path that inverts. (default normal)\n");
	printf("    --zone 0..%d --country 0..%d --operator 0..%d\n",
	       (1 << ERMES_ZONE_BITS) - 1, (1 << ERMES_COUNTRY_BITS) - 1, (1 << ERMES_OPERATOR_BITS) - 1);
	printf("        The network, sent in the system information: the receivers' home\n");
	printf("        network. (default zone %d, country %d, operator %d: the factory\n", net.zone, net.country, net.operator);
	printf("        setting of NEC ERMES pagers)\n");
	printf("    --pa 0..%d\n", (1 << ERMES_PA_BITS) - 1);
	printf("        Paging area. (default %d)\n", net.pa);
	printf("    --bai 0..1\n");
	printf("        Border area indicator of the system information (ETS 300 133-4 Table 3,\n");
	printf("        9.3): 1 = this paging area is a border area. (default %d)\n", net.bai);
	printf("    --fsi 0..%d\n", ERMES_FSI_MAX);
	printf("        Frequency subset indicator of a channel (ETS 300 133-4 9.2 Fig.18): the\n");
	printf("        receivers' frequency subset numbers (FSN, fsn= in the book) it carries:\n");
	printf("        0..15 one FSN, 16..23 two, 24..27 four, 28..29 eight, %d all. Once per -k,\n", ERMES_FSI_ALL);
	printf("        in the same order; the channels' subsets must not overlap. (default: one\n");
	printf("        channel %d, two channels 29 and 28 as the standard says; more: give them)\n", ERMES_FSI_ALL);
	printf("    --ssi hold | <test mode>\n");
	printf("        Supplementary system information (time and date).\n");
	printf("        hold (default): the network schedule. The hour starts with zone/hour/date\n");
	printf("        in every batch of its first subsequence, day/month/year in the next, and\n");
	printf("        so on by turns; continuous over hours and restarts. This is what the Swiss\n");
	printf("        (1997) and Dutch (2014) networks sent.\n");
	printf("        Test modes, to study receivers (not for a network):\n");
	printf("          alternate       zone/hour/date and day/month/year by turns every batch\n");
	printf("          strict, pairs   0000 0001 ... / 0000 0000 0001 0001 ... every batch\n");
	printf("          cycle           (ed.2) the 13 types of edition 2 5.3.2.1, one a batch\n");
	printf("                          (network version 02.01 or --network-version, reserved\n");
	printf("                          ones zero): edition 1 pagers cannot use it\n");
	printf("          zone-hour-date, day-month-year   only that type in every batch\n");
	printf("          list:<type>,<type>,...   these types (0..15) in turn, one a batch\n");
	printf("    --ssi-field <type>=<field>\n");
	printf("        Test: a fixed 14 bit field (0..0x3FFF) for this SSI type (0..15)\n");
	printf("        instead of its value (the time, the version, zero for a reserved\n");
	printf("        type). More than once for several types.\n");
	printf("    --eti-always\n");
	printf("        Test: ETI = 1 in every batch, not only in those with a visiting\n");
	printf("        receiver's initial address (9.4).\n");
	printf("    --network-version MM.SS\n");
	printf("        (ed.2) The network's I1 version, 02.01 or later (ETS 300 133-4 ed.2\n");
	printf("        4.6 p.14; 02.00 was never published), sent in the SSI as type 0010 in\n");
	printf("        the cycle of the 13 SSI types, one a batch (5.3.2.1 p.16: the schedule\n");
	printf("        of such a network; replaces --ssi hold). Needed for the types alpha2\n");
	printf("        and numeric2, refused without it. Edition 1 pagers see SSI types they\n");
	printf("        do not know: the NEC PA3E6-1A got no time and date from the cycle.\n");
	printf("        (default: not set, an I1 01.00 network, no version sent)\n");
	printf("    --ssi-hold <subsequences>\n");
	printf("        With --ssi hold: subsequences each type is held. (default 1, as the real\n");
	printf("        networks; %d = one minute, for tests)\n", ERMES_SUBSEQUENCES);
	printf("    --year-from <year>\n");
	printf("        Send the year (SSI day/month/year) moved by whole 28-year steps into\n");
	printf("        <year> .. <year>+27, for pagers whose calendar ends early: the weekday\n");
	printf("        and the date stay right. <year>: %d..%d (the SSI's 7 bit year). E.g.\n",
	       ERMES_YEAR_BASE, ERMES_YEAR_BASE + (1 << ERMES_YEAR_BITS) - 28);
	printf("        1995: 2026 is sent as 1998.\n");
	printf("        (default: the real year)\n");
	printf("    --tx-latency <ms>\n");
	printf("        Time from making a sample to sending it, so the batches are locked to\n");
	printf("        UTC on the air. (default: the DSP buffer, -b)\n");
	printf("    --utc-relock off | dry | on\n");
	printf("        Keep the cycles on UTC (ETS 300 133-4 §12.4: within ±2 ms) while the\n");
	printf("        device's clock drifts: before each batch the timing moves by at most\n");
	printf("        30 µs (a tenth of a symbol), never inside a batch. The drift is the\n");
	printf("        device's rate from --sdr-ppm (calibrated: recalibrate) plus what the\n");
	printf("        clock monitor finds certain against NTP. dry: only logs what it would\n");
	printf("        do. SDR only. (default off)\n");
	printf("    --clock \"YYYY-MM-DD HH:MM:SS\"\n");
	printf("        Run the network clock from this local time at start instead of the\n");
	printf("        system clock: the minute (cycle), subsequences and the time, date and\n");
	printf("        year in the SSI follow it. (default: the system clock)\n");
	printf(" -y --type tone | numeric | alpha | transparent | numeric2 | alpha2 (ed.2)\n");
	printf("        Type of pages without a type (see the FIFO types). (default %s)\n",
	       ermes_type_name(ermes_default_opts.category, ermes_default_opts.ed2));
	printf("    --urgent\n");
	printf("        Pages are urgent (UMI, Table 9) unless their line says urgent=0.\n");
	printf("    --alert 0..%d\n", (1 << ERMES_ALERT_BITS) - 1);
	printf("        Alert type of pages whose line gives none (alert=). (default %d)\n", ermes_default_opts.alert);
	printf("    --priority %d..%d\n", ERMES_PRIORITY_HIGH, ERMES_PRIORITY_LOW);
	printf("        Priority of pages without one (ETS 300 133-2 4.3.2): %d goes before the\n", ERMES_PRIORITY_HIGH);
	printf("        others, %d is normal, %d after them (a batch takes them in this order).\n", ERMES_PRIORITY_NORMAL, ERMES_PRIORITY_LOW);
	printf("        Only the queue order, nothing on the air. (default %d)\n", ermes_default_opts.priority);
	printf("    --retransmit 0..%d\n", ERMES_RETRANSMIT_MAX);
	printf("        Times a page without one is sent again after the first, with the same\n");
	printf("        message number (ETS 300 133-2 4.3.1.3.1). (default %d)\n", ermes_default_opts.retransmit);
	printf("    --retransmit-window 1..%d\n", ERMES_RETRANSMIT_WINDOW_MAX_S);
	printf("        Seconds from the first to the last transmission; the repeats are spread\n");
	printf("        evenly over it (ETS 300 133-2 4.3.1.3.1). (default %d)\n", ermes_default_opts.retransmit_window);
	printf("    --max-alpha %d..%d\n", ERMES_MIN_ALPHA_CHARS, ERMES_MAX_ALPHA_CHARS);
	printf("    --max-numeric %d..%d\n", ERMES_MIN_NUMERIC_CHARS, ERMES_MAX_NUMERIC_CHARS);
	printf("    --max-transparent 1..%d\n", ERMES_MAX_DATA_BITS);
	printf("        The network's maximum message length: alphanumeric characters, numeric\n");
	printf("        characters, bits of transparent data (ETS 300 133-2 4.2.2-4.2.4: the\n");
	printf("        operator's choice within these ranges). A longer message is refused; a\n");
	printf("        receiver's own limit is book maxlen=. (default the system maximum,\n");
	printf("        %d, %d, %d)\n", ERMES_MAX_ALPHA_CHARS, ERMES_MAX_NUMERIC_CHARS, ERMES_MAX_DATA_BITS);
	printf("    --submessage 0..%d\n", ERMES_SUBMESSAGE_MAX);
	printf("        Pages without submessage= to receivers with long=1 in the book that are\n");
	printf("        longer than this many characters (numeric: digits, in steps of %d)\n", ERMES_SUBMESSAGE_DIGITS);
	printf("        are sent as long messages (ETS 300 133-4 10.4): in submessages of at\n");
	printf("        most this many, one in each batch of the receiver, all with one\n");
	printf("        message number and the link counter. Types alpha, numeric: the form of\n");
	printf("        edition 1, AIT 001 in all (ed.1 11.4); alpha2, numeric2: that of\n");
	printf("        edition 2, AIT 000 (110) first. Handling long messages is optional in\n");
	printf("        a receiver (ETS 300 133-5 6.5.1): to the others (long=0, the default)\n");
	printf("        the text goes as one message, run on over the batches, and submessage=\n");
	printf("        is refused. Tested: the NEC PA3E6-1A does not handle long messages, it\n");
	printf("        shows each part as a message of its own, in both forms: long=0 for it.\n");
	printf("        Not for group calls. 0 = off. (default %d)\n", ermes_default_opts.submessage);
	printf("    --lastnum-interval %.0f..%.0f\n", ERMES_LASTNUM_INTERVAL_MIN_S, ERMES_LASTNUM_INTERVAL_MAX_S);
	printf("        A receiver with lastnum=1 in the book gets its latest message number\n");
	printf("        again by itself (ETS 300 133-2 4.3.1.3.3) this many seconds after its\n");
	printf("        last page: as filler, in a batch of its type while it listens, only in\n");
	printf("        room the pages left (its initial address must not cost a codeblock).\n");
	printf("        A page to it waiting cancels it. (default %.0f)\n", ermes_lastnum_interval);
	printf("    --lastnum-ttl %.0f..%.0f\n", ERMES_LASTNUM_TTL_MIN_S, ERMES_LASTNUM_TTL_MAX_S);
	printf("        Seconds a due automatic lastnum waits for room from its first chance;\n");
	printf("        then it is dropped (logged) until the next interval. (default %.0f)\n", ermes_lastnum_ttl);
	printf("    --test-signal <name> | list\n");
	printf("        Send a test data stream of ETS 300 133-6 6 (base station conformance:\n");
	printf("        signalling frequencies, symbol shaping, centre frequency, symbol rate,\n");
	printf("        PRBS 2^20-1 for the RF spectrum) instead of batches. No pages; a pager\n");
	printf("        can't synchronise to it.\n");
	printf("    --group-fig16\n");
	printf("        A group call's pointer goes with the member's initial address in its own\n");
	printf("        batch (ETS 300 133-5 7.8 Fig.16), not alone in the batch after.\n");
	printf("    --long-exclusive\n");
	printf("        While a long message (submessage=) is under way, its receiver gets\n");
	printf("        nothing else until the last submessage (no page, no group call entry).\n");
	printf("        Off: other messages go between the submessages with their own numbers\n");
	printf("        (ETS 300 133-4 10.4 sets only their order and their one number); a\n");
	printf("        fallback if a pager can't take that. (default off)\n");
	printf(" -M --message \"...\"\n");
	printf("        Text of pages without a text (console, FIFO lines without text).\n");
	printf("    --charset <vendor-model-charset> | list\n");
	printf("        Codepage of alphanumeric messages without charset=: the standard's basic\n");
	printf("        set or a pager codepage (no indication: alpha and alpha2), or one of the\n");
	printf("        standard's optional sets (ed.2, with its 11 bit indication: alpha2 only;\n");
	printf("        alpha then sends the basic set). See 'list'. (default %s-%s-%s)\n",
	       ermes_charset->vendor, ermes_charset->model, ermes_charset->charset);
	printf("    --charset-print <vendor-model-charset>\n");
	printf("        Show the table of a codepage.\n");
	printf("    --page <address>,<type>,<options>,<message>\n");
	printf("        Queue this page --page-delay seconds after start (may be repeated).\n");
	printf("        The address is the %d-bit local address, decimal or 0x hex, or\n", ERMES_LA_BITS);
	printf("        nec-<code> as NEC shows it (\"Tokyo hex\", the local address * %d).\n", 1 << ERMES_NEC_SHIFT);
	printf("    --page-delay <seconds>\n");
	printf("        Let the receiver find the channel first. (default %.0f)\n", page_delay);
	printf("    --book <file>\n");
	printf("        Subscriber book: one receiver per line, <local address> key=value ...\n");
	printf("        number=1..31: the last message number, kept across runs (a receiver\n");
	printf("        reports missing messages when the numbers start again); fsn=0..15: the\n");
	printf("        receiver's frequency subset number (see --fsi; with several channels a\n");
	printf("        receiver without it is refused); hnl/enl=0..5; sm/esm=10101 (its\n");
	printf("        subsequences, 4 first; default 11111); lastnum=1;\n");
	printf("        the profile: type=tone|numeric|alpha|transparent maxlen= alert= priority=\n");
	printf("        priorities= umi= charsets= edition=1|2 (the edition of ETS 300 133-4 the\n");
	printf("        receiver is built to: alpha2/numeric2 only to edition=2; default 1, also\n");
	printf("        for a receiver not in the book); (ed.2) numbering=0 (its numbering\n");
	printf("        deactivated: every message carries 00000, no lastnum; only with\n");
	printf("        --network-version and edition=2, else its pages are refused);\n");
	printf("        long=0|1 (it handles long messages:\n");
	printf("        default 0, also for a receiver not in the book); maxlen= (default: the\n");
	printf("        network's, --max-alpha / --max-numeric) (see ERMES.md). The program\n");
	printf("        rewrites it.\n");
	printf("        Without it, the numbers of an earlier ermes_numbers file are taken over.\n");
	printf("        (default ~/.osmocom/analog/ermes_book)\n");
	printf("    --book-save delayed | exit | off\n");
	printf("        When the book is written (a new file renamed over it): delayed = at\n");
	printf("        most every %.0f s when it changed, and at exit; exit = only at exit;\n", ERMES_BOOK_SAVE_DELAY_S);
	printf("        off = never (the numbers are lost at exit). (default delayed)\n");
	printf("    --fifo <path>\n");
	printf("        Named pipe for pages, one per line as --page. (default %s)\n", MSG_SEND_DEFAULT);
	printf("    FIFO protocol (as flex and pocsag):\n");
	printf("        Format: address,type,options,message\n");
	printf("          address  local address (decimal or 0x hex) or nec-<label code>;\n");
	printf("                   tempgroup:<address> <address> ... : a group call, the\n");
	printf("                   message sent once through a common temporary address\n");
	printf("          type     tone|numeric|alpha: edition 1 payloads, for every pager\n");
	printf("                   (the basic character set, long messages with AIT 001 in\n");
	printf("                   all); numeric2|alpha2 (ed.2): edition 2 payloads (ETS\n");
	printf("                   300 133-4 1997: optional sets with their indication, long\n");
	printf("                   messages with AIT 000/110 first), only with\n");
	printf("                   --network-version and to receivers with edition=2 in the\n");
	printf("                   book; transparent: the message is bits (0110...) or hex\n");
	printf("                   (0x6A...), sent as one message (no long message);\n");
	printf("                   lastnum; remote: remote programming, the message is\n");
	printf("                   \"<item> <function> [values]\": ia|pa add|remove <value>\n");
	printf("                   [zone-country-operator], opid add|remove <z-c-o>,\n");
	printf("                   home|away replace|remove <SM 10101> <HNL|ENL>, <item>\n");
	printf("                   default (see ERMES.md); empty: -y. The decoder reads\n");
	printf("                   the payloads of both editions always.\n");
	printf("          options  space-separated key=value pairs:\n");
	printf("                   priority=1-3  urgent=0|1  alert=0-7\n");
	printf("                   charset=<vendor-model-charset> (alpha, alpha2 only; an\n");
	printf("                   optional set of the standard: alpha2 only)\n");
	printf("                   retransmit=0-%d  retransmit_window=1-%d (seconds)\n",
	       ERMES_RETRANSMIT_MAX, ERMES_RETRANSMIT_WINDOW_MAX_S);
	printf("                   submessage=0-%d (characters, long message, both forms;\n", ERMES_SUBMESSAGE_MAX);
	printf("                   only to receivers with long=1 in the book)\n");
	printf("                   cycle=0-59  ssn=0-4  last=0|1  at=HH:MM[:SS]\n");
	printf("                   (a long message with cycle= is refused unless the receiver\n");
	printf("                   listens in one cycle an hour: its parts would be an hour apart)\n");
	printf("                   opid=Z-C-O (0..7-0..127-0..7): a visiting receiver of that home\n");
	printf("                   operator (sent with EB 1 and the OPID)\n");
	printf("          message  the rest of the line, commas included\n");
	printf("        Example: nec-C63900,alpha,priority=1 urgent=1 alert=3,Call home, now\n");
	printf("        A page gets its message number when it is sent, so the numbers of an\n");
	printf("        address go up on the air whatever the priorities.\n");
	printf("    --fifo-file <file>\n");
	printf("        Read the page lines from this file instead, then end when all are sent.\n");
	printf("Exit codes: 0 a normal end (also after -h or a list); %d a bad option or a\n", EXIT_USAGE);
	printf("    combination that can't work, nothing started; %d the start failed (FIFO,\n", EXIT_START);
	printf("    channel, audio or SDR; the log says why); 3 the SDR's transmit path broke\n");
	printf("    while running (stopped, the device left for investigation).\n");
	main_mobile_print_station_id();
	main_mobile_print_hotkeys();
}

static void add_options(void)
{
	main_mobile_add_options();
	option_add('T', "tx", 0);
	option_add('R', "rx", 0);
	option_add('P', "polarity", 1);
	option_add(OPT_ZONE, "zone", 1);
	option_add(OPT_COUNTRY, "country", 1);
	option_add(OPT_OPERATOR, "operator", 1);
	option_add(OPT_PA, "pa", 1);
	option_add(OPT_BAI, "bai", 1);
	option_add(OPT_FSI, "fsi", 1);
	option_add('y', "type", 1);
	option_add(OPT_URGENT, "urgent", 0);
	option_add(OPT_ALERT, "alert", 1);
	option_add(OPT_PRIORITY, "priority", 1);
	option_add(OPT_RETRANSMIT, "retransmit", 1);
	option_add(OPT_RETRANSMIT_WINDOW, "retransmit-window", 1);
	option_add(OPT_GROUP_FIG16, "group-fig16", 0);
	option_add(OPT_LONG_EXCLUSIVE, "long-exclusive", 0);
	option_add(OPT_NETWORK_VERSION, "network-version", 1);
	option_add(OPT_TX_LATENCY, "tx-latency", 1);
	option_add(OPT_UTC_RELOCK, "utc-relock", 1);
	option_add(OPT_SUBMESSAGE, "submessage", 1);
	option_add(OPT_LASTNUM_INTERVAL, "lastnum-interval", 1);
	option_add(OPT_LASTNUM_TTL, "lastnum-ttl", 1);
	option_add(OPT_TEST_SIGNAL, "test-signal", 1);
	option_add(OPT_BOOK_SAVE, "book-save", 1);
	option_add(OPT_YEAR_FROM, "year-from", 1);
	option_add('M', "message", 1);
	option_add(OPT_PAGE, "page", 1);
	option_add(OPT_PAGE_DELAY, "page-delay", 1);
	option_add(OPT_BOOK, "book", 1);
	option_add(OPT_CHARSET, "charset", 1);
	option_add(OPT_CHARSET_PRINT, "charset-print", 1);
	option_add(OPT_SSI, "ssi", 1);
	option_add(OPT_CLOCK, "clock", 1);
	option_add(OPT_SSI_HOLD, "ssi-hold", 1);
	option_add(OPT_SSI_FIELD, "ssi-field", 1);
	option_add(OPT_ETI_ALWAYS, "eti-always", 0);
	option_add(OPT_MAX_ALPHA, "max-alpha", 1);
	option_add(OPT_MAX_NUMERIC, "max-numeric", 1);
	option_add(OPT_MAX_TRANSPARENT, "max-transparent", 1);
	option_add(OPT_FIFO, "fifo", 1);
	option_add(OPT_FIFO_FILE, "fifo-file", 1);
}

/* a field value of the given width: 0 .. 2^bits - 1 */
static int field_option(const char *name, const char *arg, int bits, int *value)
{
	char *end;
	long v = strtol(arg, &end, 0);
	long max = (1L << bits) - 1;

	if (end == arg || *end || v < 0 || v > max) {
		fprintf(stderr, "Given %s '%s' is not 0..%ld.\n", name, arg, max);
		return -EINVAL;
	}
	*value = v;
	return 1;
}

#define PROTOCOL	"ermes"

static int handle_options(int short_option, int argi, char **argv)
{
	switch (short_option) {
	case 'T':
		tx = 1;
		break;
	case 'R':
		rx = 1;
		break;
	case 'P':
		if (num_polarity == MAX_SENDER) {
			fprintf(stderr, "More than %d -P given.\n", MAX_SENDER);
			return -EINVAL;
		}
		if (argv[argi][0] == 'n' || argv[argi][0] == 'N')
			polarity[num_polarity++] = 1.0;
		else if (argv[argi][0] == 'i' || argv[argi][0] == 'I')
			polarity[num_polarity++] = -1.0;
		else {
			fprintf(stderr, "Given polarity is not 'normal' or 'inverted'.\n");
			return -EINVAL;
		}
		break;
	case OPT_ZONE:
		return field_option("zone", argv[argi], ERMES_ZONE_BITS, &net.zone);
	case OPT_COUNTRY:
		return field_option("country", argv[argi], ERMES_COUNTRY_BITS, &net.country);
	case OPT_OPERATOR:
		return field_option("operator", argv[argi], ERMES_OPERATOR_BITS, &net.operator);
	case OPT_PA:
		return field_option("PA", argv[argi], ERMES_PA_BITS, &net.pa);
	case OPT_BAI:
		return field_option("BAI", argv[argi], 1, &net.bai);
	case OPT_FSI:
	{
		int count;

		if (num_fsi == MAX_SENDER) {
			fprintf(stderr, "More than %d --fsi given.\n", MAX_SENDER);
			return -EINVAL;
		}
		if (field_option("FSI", argv[argi], ERMES_FSI_BITS, &fsi[num_fsi]) < 0
		 || ermes_fsi_subset(fsi[num_fsi], &count) < 0) {
			fprintf(stderr, "Given FSI '%s' is not 0..%d.\n", argv[argi], ERMES_FSI_MAX);
			return -EINVAL;
		}
		num_fsi++;
		break;
	}
	case 'y':
		if (ermes_type_from_name(argv[argi], &ermes_default_opts.category, &ermes_default_opts.ed2) < 0) {
			fprintf(stderr, "Given type is not tone, numeric, alpha, transparent, numeric2 or alpha2.\n");
			return -EINVAL;
		}
		break;
	case OPT_YEAR_FROM:
		ermes_year_from = atoi(argv[argi]);
		if (ermes_year_from < ERMES_YEAR_BASE || ermes_year_from + 27 > ERMES_YEAR_BASE + (1 << ERMES_YEAR_BITS) - 1) {
			fprintf(stderr, "Given year-from is not %d..%d.\n", ERMES_YEAR_BASE, ERMES_YEAR_BASE + (1 << ERMES_YEAR_BITS) - 28);
			return -EINVAL;
		}
		break;
	case OPT_TX_LATENCY:
		ermes_tx_latency = atof(argv[argi]) / 1000.0;
		break;
	case OPT_URGENT:
		ermes_default_opts.urgent = 1;
		break;
	case OPT_ALERT:
		return field_option("alert", argv[argi], ERMES_ALERT_BITS, &ermes_default_opts.alert);
	case OPT_PRIORITY:
	case OPT_RETRANSMIT:
	case OPT_RETRANSMIT_WINDOW:
	case OPT_SUBMESSAGE:
	{
		const char *key = (short_option == OPT_PRIORITY) ? "priority"
				: (short_option == OPT_RETRANSMIT) ? "retransmit"
				: (short_option == OPT_SUBMESSAGE) ? "submessage" : "retransmit_window";
		char opt[64];

		/* the same check as the FIFO option */
		snprintf(opt, sizeof(opt), "%s=%s", key, argv[argi]);
		if (ermes_parse_page_opts(opt, &ermes_default_opts) < 0)
			return -EINVAL;
		/* a default, not a line's own: the receiver's priority (book) goes first */
		ermes_default_opts.priority_given = 0;
		ermes_default_opts.submessage_given = 0;
		break;
	}
	case OPT_GROUP_FIG16:
		ermes_group_fig16 = 1;
		break;
	case OPT_NETWORK_VERSION:
		ermes_network_version = ermes_parse_version(argv[argi]);
		if (ermes_network_version < 0) {
			fprintf(stderr, "Given network version '%s' is not MM.SS (each 0..127).\n", argv[argi]);
			return -EINVAL;
		}
		/* §4.6.2 p.14: a network of 01.01 or lower sends no version; Table 2 note: 02.00 was
		 * never published */
		if (ermes_network_version < ERMES_VERSION_ED2) {
			fprintf(stderr, "Given network version '%s': only 02.01 or later is sent (ETS 300 133-4 ed.2 4.6 p.14: 01.01 and lower are not transmitted, 02.00 was never published).\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_LONG_EXCLUSIVE:
		ermes_long_exclusive = 1;
		break;
	case OPT_UTC_RELOCK:
		if (!strcasecmp(argv[argi], "off"))
			ermes_utc_relock = 0;
		else if (!strcasecmp(argv[argi], "dry"))
			ermes_utc_relock = 1;
		else if (!strcasecmp(argv[argi], "on"))
			ermes_utc_relock = 2;
		else {
			fprintf(stderr, "--utc-relock: off, dry or on\n");
			return -EINVAL;
		}
		break;
	case OPT_BOOK_SAVE:
		if (!strcasecmp(argv[argi], "delayed"))
			ermes_book_save_mode = ERMES_BOOK_SAVE_DELAYED;
		else if (!strcasecmp(argv[argi], "exit"))
			ermes_book_save_mode = ERMES_BOOK_SAVE_EXIT;
		else if (!strcasecmp(argv[argi], "off"))
			ermes_book_save_mode = ERMES_BOOK_SAVE_OFF;
		else {
			fprintf(stderr, "--book-save: delayed, exit or off\n");
			return -EINVAL;
		}
		break;
	case OPT_TEST_SIGNAL:
	{
		int i;

		if (!strcmp(argv[argi], "list")) {
			printf("Test signals of ETS 300 133-6 (base station conformance), --test-signal <name>:\n");
			for (i = 0; ermes_test_signals[i].name; i++)
				printf("  %-8s %s%s%s\n", ermes_test_signals[i].name, ermes_test_signals[i].what,
				       ermes_test_signals[i].pattern ? ", bits repeated: " : "",
				       ermes_test_signals[i].pattern ? ermes_test_signals[i].pattern : "");
			return 0;
		}
		ermes_test_signal = ermes_test_signal_find(argv[argi]);
		if (!ermes_test_signal) {
			fprintf(stderr, "--test-signal: '%s' is not one, see '--test-signal list'.\n", argv[argi]);
			return -EINVAL;
		}
		break;
	}
	case OPT_LASTNUM_INTERVAL:
	{
		char *end;
		double v = strtod(argv[argi], &end);

		if (end == argv[argi] || *end || v < ERMES_LASTNUM_INTERVAL_MIN_S || v > ERMES_LASTNUM_INTERVAL_MAX_S) {
			fprintf(stderr, "--lastnum-interval: %.0f..%.0f seconds\n", ERMES_LASTNUM_INTERVAL_MIN_S, ERMES_LASTNUM_INTERVAL_MAX_S);
			return -EINVAL;
		}
		ermes_lastnum_interval = v;
		break;
	}
	case OPT_LASTNUM_TTL:
	{
		char *end;
		double v = strtod(argv[argi], &end);

		if (end == argv[argi] || *end || v < ERMES_LASTNUM_TTL_MIN_S || v > ERMES_LASTNUM_TTL_MAX_S) {
			fprintf(stderr, "--lastnum-ttl: %.0f..%.0f seconds\n", ERMES_LASTNUM_TTL_MIN_S, ERMES_LASTNUM_TTL_MAX_S);
			return -EINVAL;
		}
		ermes_lastnum_ttl = v;
		break;
	}
	case OPT_SSI_HOLD:
		ermes_ssi_hold = atoi(argv[argi]);
		if (ermes_ssi_hold < 1) {
			fprintf(stderr, "Given SSI hold is not 1 or more subsequences.\n");
			return -EINVAL;
		}
		break;
	case OPT_CLOCK:
		{
			struct tm tm;
			const char *end;
			time_t t;

			memset(&tm, 0, sizeof(tm));
			end = strptime(argv[argi], "%Y-%m-%d %H:%M:%S", &tm);
			if (!end || *end) {
				fprintf(stderr, "Given clock '%s' is not \"YYYY-MM-DD HH:MM:SS\".\n", argv[argi]);
				return -EINVAL;
			}
			tm.tm_isdst = -1;
			t = mktime(&tm);
			ermes_clock_offset = (double)t - (double)(time_t)ermes_system_time();
		}
		break;
	case OPT_SSI:
		if (!strcasecmp(argv[argi], "alternate"))
			ermes_ssi_mode = ERMES_SSI_ALTERNATE;
		else if (!strcasecmp(argv[argi], "cycle"))
			ermes_ssi_mode = ERMES_SSI_CYCLE;
		else if (!strcasecmp(argv[argi], "hold"))
			ermes_ssi_mode = ERMES_SSI_HOLD;
		else if (!strcasecmp(argv[argi], "strict"))
			ermes_ssi_mode = ERMES_SSI_STRICT;
		else if (!strcasecmp(argv[argi], "pairs"))
			ermes_ssi_mode = ERMES_SSI_PAIRS;
		else if (!strcasecmp(argv[argi], "zone-hour-date"))
			ermes_ssi_mode = ERMES_SSIT_ZONE_HOUR_DATE;
		else if (!strcasecmp(argv[argi], "day-month-year"))
			ermes_ssi_mode = ERMES_SSIT_DAY_MONTH_YEAR;
		else if (!strncasecmp(argv[argi], "list:", 5) && !ermes_parse_ssi_list(argv[argi]))
			ermes_ssi_mode = ERMES_SSI_LIST;
		else {
			fprintf(stderr, "Given SSI is not hold, or a test mode: alternate, cycle, strict, pairs, zone-hour-date, day-month-year, list:<type>,<type>,... (0..15).\n");
			return -EINVAL;
		}
		break;
	case OPT_SSI_FIELD:
		if (ermes_parse_ssi_field(argv[argi]) < 0) {
			fprintf(stderr, "Given SSI field '%s' is not <type 0..15>=<field 0..0x3FFF>.\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_ETI_ALWAYS:
		ermes_eti_always = 1;
		break;
	case OPT_MAX_ALPHA:
	case OPT_MAX_NUMERIC:
	case OPT_MAX_TRANSPARENT:
	{
		int lo = (short_option == OPT_MAX_ALPHA) ? ERMES_MIN_ALPHA_CHARS : (short_option == OPT_MAX_NUMERIC) ? ERMES_MIN_NUMERIC_CHARS : 1;
		int hi = (short_option == OPT_MAX_ALPHA) ? ERMES_MAX_ALPHA_CHARS : (short_option == OPT_MAX_NUMERIC) ? ERMES_MAX_NUMERIC_CHARS : ERMES_MAX_DATA_BITS;
		char *end;
		long v = strtol(argv[argi], &end, 10);

		if (end == argv[argi] || *end || v < lo || v > hi) {
			fprintf(stderr, "Given maximum '%s' is not %d..%d (ETS 300 133-2 4.2).\n", argv[argi], lo, hi);
			return -EINVAL;
		}
		if (short_option == OPT_MAX_ALPHA)
			ermes_max_alpha = v;
		else if (short_option == OPT_MAX_NUMERIC)
			ermes_max_numeric = v;
		else
			ermes_max_transparent = v;
		break;
	}
	case OPT_CHARSET:
		if (!strcasecmp(argv[argi], "list")) {
			const struct pager_charset *cs;
			int i, csi;

			/* two kinds: the standard's sets by their indicator (-4 Table 15 AIN 0010):
			 * 00000 the basic set of both editions (-2 B.3), sent without an indication,
			 * the others optional, ed.2, with it; and pager codepages (a pager's own glyphs
			 * for the 7 bit codes, as in POCSAG and FLEX), no indication */
			printf("ERMES codepages (alphanumeric only; numeric has its own fixed set):\n");
			for (i = 0; (cs = pager_charset_protocol_entry(PROTOCOL, i)); i++) {
				csi = ermes_charset_indicator(cs);
				if (!csi)
					printf("  %s-%s-%s  the standard's basic set 00000 (editions 1 and 2):\n"
					       "        alpha and alpha2, no indication sent\n", cs->vendor, cs->model, cs->charset);
				else if (csi > 0)
					printf("  %s-%s-%s  (ed.2) the standard's optional set %d%d%d%d%d:\n"
					       "        alpha2 only, sent with the 11 bit indication\n",
					       cs->vendor, cs->model, cs->charset, (csi >> 4) & 1, (csi >> 3) & 1,
					       (csi >> 2) & 1, (csi >> 1) & 1, csi & 1);
				else
					printf("  %s-%s-%s  pager codepage (the pager's own glyphs for the 7 bit\n"
					       "        codes): alpha and alpha2, no indication sent\n", cs->vendor, cs->model, cs->charset);
			}
			return 0;
		}
		ermes_charset = pager_charset_lookup(PROTOCOL, argv[argi]);
		if (!ermes_charset) {
			fprintf(stderr, "'%s' is not an ERMES codepage, use '--charset list'.\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_CHARSET_PRINT:
		{
			const struct pager_charset *cs = pager_charset_lookup(PROTOCOL, argv[argi]);

			if (!cs) {
				fprintf(stderr, "'%s' is not an ERMES codepage, use '--charset list'.\n", argv[argi]);
				return -EINVAL;
			}
			pager_charset_print(cs);
			return 0;
		}
	case 'M':
		ermes_default_text = options_strdup(argv[argi]);
		break;
	case OPT_PAGE:
		if (num_start_pages == MAX_START_PAGES) {
			fprintf(stderr, "Too many --page.\n");
			return -EINVAL;
		}
		start_pages[num_start_pages++] = options_strdup(argv[argi]);
		break;
	case OPT_PAGE_DELAY:
		page_delay = atof(argv[argi]);
		break;
	case OPT_BOOK:
		book_file = options_strdup(argv[argi]);
		break;
	case OPT_FIFO:
		msg_send_path = options_strdup(argv[argi]);
		break;
	case OPT_FIFO_FILE:
		msg_send_file = options_strdup(argv[argi]);
		break;
	default:
		return main_mobile_handle_options(short_option, argi, argv);
	}

	return 1;
}

static double now_s(void)
{
	return ermes_system_time();
}

static void myhandler(void)
{
	char *line;
	int i;

	if (num_start_pages && now_s() - start_time >= page_delay) {
		for (i = 0; i < num_start_pages; i++)
			ermes_msg_send(start_pages[i]);
		num_start_pages = 0;
	}

	msg_fifo_read(&msg_fifo);
	while ((line = msg_fifo_line(&msg_fifo)))
		ermes_msg_send(line);
	/* wall clock: a wave run is not paced */
	ermes_book_tick(now_s());

	if (msg_fifo_batch_end(&msg_fifo, ermes_idle() && !num_start_pages, 2.0))
		quit = 1;
}

static const struct number_lengths number_lengths[] = {
	{ 7, "local address (decimal, 22 bits)" },
	{ 0, NULL }
};

int main(int argc, char *argv[])
{
	int rc, argi, i, j, channel[MAX_SENDER], chan_fsi[MAX_SENDER];
	double chan_polarity[MAX_SENDER];
	const char *station_id = "";
	char *end;

	/* no emphasis on a data channel */
	uses_emphasis = 0;

	main_mobile_init("0123456789", number_lengths, NULL, ermes_number_valid, "german");
	main_mobile_set_no_calls();

	add_options();
	rc = options_config_file(argc, argv, "~/.osmocom/analog/ermes.conf", handle_options);
	if (rc < 0)
		return EXIT_USAGE;
	/* 0: done (help, a list), < 0: a bad option */
	argi = options_command_line(argc, argv, handle_options);
	if (argi <= 0)
		return (argi < 0) ? EXIT_USAGE : 0;

	if (argi < argc) {
		station_id = argv[argi];
		rc = main_mobile_number_ask(station_id, "station ID (local address)");
		if (rc)
			return EXIT_USAGE;
	}

	/* the version goes out in the cycle of the 13 SSI types (§5.3.2.1 p.16); the other
	 * schedules do not send it */
	if (ermes_network_version) {
		if (ermes_ssi_mode == ERMES_SSI_HOLD)
			ermes_ssi_mode = ERMES_SSI_CYCLE;
		else if (ermes_ssi_mode != ERMES_SSI_CYCLE) {
			fprintf(stderr, "--network-version is sent in the cycle of the 13 SSI types (ETS 300 133-4 ed.2 5.3.2.1): not with this --ssi test mode.\n");
			return EXIT_USAGE;
		}
	}

	/* TX is default, both in loopback */
	if (!tx && !rx)
		tx = 1;
	if (loopback)
		tx = rx = 1;
	ermes_tx = tx;
	/* the SDR opens what is used */
	main_mobile_set_directions(tx, rx);
	if (!tx && (ermes_test_signal || num_start_pages)) {
		fprintf(stderr, "--test-signal and --page need the transmitter (-T).\n");
		return EXIT_USAGE;
	}

	if (!num_kanal) {
		printf("Give a channel (-k 1..%d), use '-k list' to list them.\n\n", ERMES_CHANNELS);
		print_help(argv[0]);
		return EXIT_USAGE;
	}
	for (i = 0; i < num_kanal; i++) {
		if (!strcasecmp(kanal[i], "list")) {
			printf("Channel  Frequency\n");
			for (j = 1; j <= ERMES_CHANNELS; j++)
				printf("%4d     %.4f MHz\n", j, ermes_channel_frequency(j) / 1e6);
			return 0;
		}
		channel[i] = strtol(kanal[i], &end, 10);
		if (*end || channel[i] < 1 || channel[i] > ERMES_CHANNELS) {
			fprintf(stderr, "Invalid channel '%s', use 1..%d.\n", kanal[i], ERMES_CHANNELS);
			return EXIT_USAGE;
		}
	}
	/* per channel: one value for all, or one per -k */
	if (num_polarity > 1 && num_polarity != num_kanal) {
		fprintf(stderr, "Give -P once, or once per channel (%d).\n", num_kanal);
		return EXIT_USAGE;
	}
	for (i = 0; i < num_kanal; i++)
		chan_polarity[i] = num_polarity ? polarity[(num_polarity == 1) ? 0 : i] : 1.0;
	if (num_fsi) {
		if (num_fsi != num_kanal) {
			fprintf(stderr, "Give --fsi once per channel (%d).\n", num_kanal);
			return EXIT_USAGE;
		}
		memcpy(chan_fsi, fsi, num_kanal * sizeof(int));
	} else if (num_kanal == 1)
		chan_fsi[0] = ERMES_FSI_ALL;
	else if (num_kanal == 2) {
		/* §9.2 p.29: "In two channel networks the transmitted FSI shall be set to 28 and 29",
		 * used in descending order */
		chan_fsi[0] = ERMES_FSI_ALL - 1;
		chan_fsi[1] = ERMES_FSI_ALL - 2;
	} else {
		fprintf(stderr, "With %d channels give --fsi for each: the standard says 30 for one, 28 and 29 for two.\n", num_kanal);
		return EXIT_USAGE;
	}
	for (i = 0; i < num_kanal; i++) {
		for (j = i + 1; j < num_kanal; j++) {
			/* one transmitter cannot send two signals on one frequency */
			if (channel[i] == channel[j]) {
				fprintf(stderr, "Channel %d given twice: two signals on one frequency collide on the air.\n", channel[i]);
				return EXIT_USAGE;
			}
			/* a page could go on both */
			if (ermes_fsi_overlap(chan_fsi[i], chan_fsi[j])) {
				fprintf(stderr, "Channels %d (FSI %d) and %d (FSI %d) have receivers (FSN) in common: give FSIs that do not overlap.\n",
					channel[i], chan_fsi[i], channel[j], chan_fsi[j]);
				return EXIT_USAGE;
			}
		}
	}
	if (use_sdr) {
		for (i = 0; i < num_kanal; i++)
			dsp_device[i] = "sdr";
		num_device = num_kanal;
	}
	if (num_kanal == 1 && num_device == 0)
		num_device = 1;
	if (num_kanal != num_device) {
		fprintf(stderr, "You need to specify as many sound devices as you have channels.\n");
		return EXIT_USAGE;
	}

	if (msg_fifo_open(&msg_fifo, msg_send_path, MSG_SEND_NAME, msg_send_file) < 0)
		goto fail;

	if (book_file)
		ermes_book_file = book_file;
	else if (getenv("HOME")) {
		static char path[512], old[512];

		snprintf(path, sizeof(path), "%s/.osmocom", getenv("HOME"));
		mkdir(path, 0755);
		snprintf(path, sizeof(path), "%s/.osmocom/analog", getenv("HOME"));
		mkdir(path, 0755);
		snprintf(path, sizeof(path), "%s/.osmocom/analog/ermes_book", getenv("HOME"));
		ermes_book_file = path;
		/* the message numbers file of earlier versions, taken over when there is no book yet */
		snprintf(old, sizeof(old), "%s/.osmocom/analog/ermes_numbers", getenv("HOME"));
		ermes_book_old_numbers = old;
	}

	fm_init(fast_math);
	pages_open("ermes", &ermes_pages);

	for (i = 0; i < num_kanal; i++) {
		ermes_network_t chan_net = net;

		chan_net.fsi = chan_fsi[i];
		rc = ermes_create(kanal[i], channel[i], dsp_device[i], use_sdr, dsp_samplerate, rx_gain, tx_gain, tx, rx, chan_polarity[i], &chan_net, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback);
		if (rc < 0) {
			fprintf(stderr, "Failed to create \"Sender\" instance. Quitting!\n");
			goto fail;
		}
		printf("Base station ready on channel %d, %.4f MHz, FSI %d, polarity %s\n", channel[i],
		       ermes_channel_frequency(channel[i]) / 1e6, chan_fsi[i], (chan_polarity[i] > 0) ? "normal" : "inverted");
	}

	start_time = now_s();
	main_mobile_loop("ermes", &quit, myhandler, station_id);

fail:
	/* the book's last save (--book-save delayed or exit) */
	ermes_book_exit();
	msg_fifo_close(&msg_fifo);
	while (sender_head)
		ermes_destroy(sender_head);
	pages_close();
	/* (a broken SDR TX ends the program here with its own code, 3) */
	main_mobile_exit();
	fm_exit();
	options_free();

	return main_mobile_started() ? 0 : EXIT_START;
}
