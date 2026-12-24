/* FLEX pager transmitter main (stub)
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

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>
#include <inttypes.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/main_mobile.h"
#include "../liboptions/options.h"
#include "../libfm/fm.h"
#include "../libtime/get_time.h"
#include "../libmobile/msg_fifo.h"
#include "flex.h"
#include "frame.h"
#include "dsp.h"
#include "scheduler.h"
#include "../libpagercharset/pager_charset.h"
#ifdef HAVE_SDR
#include "../libsdr/sdr.h"
#endif

#define MSG_SEND_DEFAULT "/tmp/flex_msg_send"
static const char *msg_send_path = MSG_SEND_DEFAULT;
/* The FIFO's command lines read from a file instead (batch runs) */
static const char *msg_send_file = NULL;
static msg_fifo_t msg_fifo;

static int tx = 0;
static int rx = 0;		/* we receive */
static double deviation = 4800;
static double polarity = FLEX_DEFAULT_POLARITY;
static enum flex_msg_type msg_type = FLEX_MSG_TYPE_AUTO;
static int msg_type_given = 0;
static const char *message = "1234";
static uint64_t scan_from = 0;
static uint64_t scan_to = 0;

/* STD-43A compliance options */
static int network_mode = 0;
static int collapse = 0;
static int fixed_speed = -1;		/* -1 = not fixed */
static int fixed_mod_type = FLEX_MOD_2FSK;	/* default 2FSK */
static double fixed_polarity = 0.0;	/* 0.0 = not fixed */
static int lpf_enabled = 1;
static int ers_cycles_override = -1;
static const char *pocsag_mix = NULL;
static const char *temp_addr = NULL;
static int no_ers = 0;
static int default_phase = -1;		/* -1=auto (scheduler), 0=A, 1=B, 2=C, 3=D */
static int default_blocking_length = 1;	/* HEX/Binary B field: 1-15 bits/char, 0=16.
					 * Default 1 (raw bits). */

/* New BIW options */
static int biw_datetime_enabled = 0;	/* --biw-datetime */
static time_t biw_time_offset = 0;	/* offset from wall clock for --biw-datetime */
static int biw_retro_time = 0;		/* --retro-time */
static int biw_sysinfo_enabled = 0;	/* --biw-sysinfo */
static int biw_tz_code = -1;		/* timezone zone code (0-31) */
static int biw_dst = 1;		/* DST flag: 0=DST active, 1=standard (default standard) */
static int biw_ext_sec = 0;		/* ext_sec: 0-7, clock/frame-grid offset in 0.9375s steps */
static int biw_time_mode = 0;		/* 0=standard (frame0), 1=direct (curframe) */
static int biw_sysinfo_auto = 0;	/* 1=auto-detect tz/dst */
static int biw_ssid1_enabled = 0;	/* --biw-ssid1 */
static uint32_t ssid1_local_id = 0;
static uint32_t ssid1_coverage_id = 0;
static int biw_ssid2_enabled = 0;	/* --biw-ssid2 */
static uint32_t ssid2_country_code = 0;
static uint32_t ssid2_tmf = 0;
static int wav_test = 0;		/* --wav-test: exit after TX completes */
static int num_transmissions = 1;	/* --num-transmissions: 1/2/3/4 */
static int td_collapse = -1;		/* --td-collapse: -1=system, 5/6/7 */
static int chan_setup_enabled = 0;	/* --chan-setup: enable BIW channel setup */
const struct pager_charset *flex_charset = &pager_charset_flex_generic_generic_ascii;	/* --charset */
int flex_kanji = 0;			/* --charset generic-generic-kanji */

/* The key of the Japanese Text Service (STD-43A 1.3.1): HEX/binary messages
 * of Shift JIS characters, not a codepage of the 7-bit characters */
static int flex_kanji_key(const char *key)
{
	return !strcasecmp(key, "generic-generic-kanji");
}
static int default_retransmit = 0;		/* --retransmit: 0-15, default 0 (no retransmission) */
static int default_retransmit_interval = 128;	/* --retransmit-interval: 1-1920 frames, default 128 (~4 min) */
static int default_send_delay = 0;		/* --send-delay: 0-1920 frames, default 0 (immediate) */
static int hack_nonstandard_decoders = 0;	/* --hack-for-non-standard-decoders: block-boundary fixup */
static int no_message_numbering = 0;		/* --no-message-numbering: the network does not number the messages, R=0 */
static int max_message_number = 63;		/* --max-message-number: largest message number of the network */
static int roaming_enabled = 0;			/* --roaming: FIW n=1, default 0 */
static int oneshot = 0;				/* --oneshot: enqueue + ERS + TX + exit */
static double oneshot_freq_start = 0.0;		/* --oneshot sweep: start freq Hz */
static double oneshot_freq_stop = 0.0;		/* --oneshot sweep: stop freq Hz */
static double oneshot_freq_step = 0.0;		/* --oneshot sweep: step Hz */
static double oneshot_freq_current = 0.0;	/* current sweep frequency */
static const char *oneshot_station_id = "";	/* saved capcode for sweep re-enqueue */

/* Long-only option IDs (3000+ range to avoid conflicts with main_mobile) */
#define OPT_NETWORK		3000
#define OPT_COLLAPSE		3001
#define OPT_SPEED		3002
#define OPT_FIXED_POLARITY	3003
#define OPT_LPF		3004
#define OPT_NO_LPF		3005
#define OPT_BIW_DATETIME	3006
#define OPT_NO_BIW_DATETIME	3007
#define OPT_ERS_CYCLES		3008
#define OPT_CHARSET		3009
#define OPT_POCSAG_MIX		3012
#define OPT_TEMP_ADDR		3013
#define OPT_NO_ERS		3014
#define OPT_PHASE		3015
#define OPT_WAV_TEST		3016
#define OPT_BLOCKING		3017
#define OPT_BIW_SYSINFO		3020
#define OPT_NUM_TX		3021
#define OPT_TD_COLLAPSE		3022
#define OPT_CHAN_SETUP		3023
#define OPT_CHARSET_PRINT	3024
#define OPT_RETRANSMIT		3025
#define OPT_RETRANSMIT_INTERVAL	3026
#define OPT_SEND_DELAY		3027
#define OPT_HACK_NONSTANDARD	3028
#define OPT_FIFO		3029
#define OPT_ROAMING		3030
#define OPT_BIW_SSID1		3031
#define OPT_BIW_SSID2		3032
#define OPT_RETRO_TIME		3033
#define OPT_ONESHOT		3034
#define OPT_ONESHOT_FREQ	3035
#define OPT_NO_MSG_NUMBERING	3036
#define OPT_BIW_TIME_MODE	3037
#define OPT_MAX_MSG_NUMBER	3038
#define OPT_FIFO_FILE		3039
#define OPT_AFC_RANGE		3040
#define OPT_RX_TONE_ONLY	3041

void print_help(const char *arg0)
{
	main_mobile_print_help(arg0, "-k <frequency>");
	printf(" -T --tx\n");
	printf("        Transmit FLEX signal on given channel. (default)\n");
	printf(" -R --rx\n");
	printf("        Receive FLEX signal on given channel, so we are the receiver.\n");
	printf("        If none of the options -T nor -R is given, only transmitter is enabled.\n");
	printf(" -D --deviation <KHz>\n");
	printf("        Choose deviation of FSK signal (default %.0f Hz).\n", deviation);
	printf(" -P --polarity normal | inverted | positive | negative | 1 | -1\n");
	printf("        Choose polarity of FSK signal. (default %s).\n", (polarity < 0) ? "inverted" : "normal");
	printf("        normal=+4800Hz for '1' (spec-compliant), inverted=-4800Hz for '1'.\n");
	printf(" -y --type auto | tone | numeric | alpha | hex | instruction | short | secure | special | snum | nnumeric | nnum | nspecial | nsnum\n");
	printf("        Set message type. (default auto)\n");
	printf("        Message types (V2V1V0 vector type field):\n");
	printf("          tone        — V=010: alert only, no message body\n");
	printf("          numeric     — V=011: 4-bit BCD digits, 5 chars/word\n");
	printf("          alpha       — V=101: 7-bit alphanumeric (3 chars/word)\n");
	printf("          hex         — V=110: raw hex/binary data\n");
	printf("          instruction — V=001: 14-bit short instruction word\n");
	printf("          short       — V=010: short message index (0-127)\n");
	printf("          secure      — V=000: operator-controlled secure message (alpha or binary body)\n");
	printf("          special     — V=100: special format numeric (BCD, ID-ROM display) [alias: snum]\n");
	printf("          nnumeric    — V=111 S=0: like numeric, with duplicate detection/sequencing [alias: nnum]\n");
	printf("          nspecial    — V=111 S=1: like special, with duplicate detection/sequencing [alias: nsnum]\n");
	printf("          auto        — detect from message content\n");
	printf("        RX output tags: ALN=alpha, SEC=secure(V=000),\n");
	printf("          NUM=standard numeric, SNUM=special format,\n");
	printf("          NNUM=numbered numeric, NSNUM=numbered special,\n");
	printf("          HEX=hex/binary, TON=tone, INS=instruction\n");
	printf(" -M --message \"...\"\n");
	printf("        Default message text. (default \"%s\").\n", message);
	printf(" -S --scan <from> <to>\n");
	printf("        Scan through given capcode range. Default type is 'short' (short\n");
	printf("        numeric message in vector word only — no body overhead). Short\n");
	printf("        addresses carry 3 BCD digits, long addresses carry 6 digits.\n");
	printf("        Use -y to override: numeric, alpha, tone, short.\n");
	printf("    --network\n");
	printf("        Enable network mode (continuous operation).\n");
	printf("    --collapse <0-7>\n");
	printf("        Set collapse cycle value (default %d, network mode only).\n", collapse);
	printf("    --speed <1600|3200|3200-4fsk|6400>\n");
	printf("        Lock transmitter to fixed baud rate (fixed-mode).\n");
	printf("    --fixed-polarity <normal|inverted|pos|neg>\n");
	printf("        Lock transmitter to fixed FSK polarity (fixed-mode).\n");
	printf("    --lpf\n");
	printf("        Enable baseband low-pass filter (default).\n");
	printf("    --no-lpf\n");
	printf("        Disable baseband low-pass filter.\n");
	printf("    --biw-datetime <auto|yyyy-mm-dd|yyyy-mm-dd hh:mm:ss>\n");
	printf("        Enable BIW Date (001) + Time (010) broadcast.\n");
	printf("        auto                  - use current system clock.\n");
	printf("        yyyy-mm-dd            - override date, keep current time.\n");
	printf("        yyyy-mm-dd hh:mm:ss   - fixed start time (offset calculated).\n");
	printf("        Time is calculated from frame position, not wall clock.\n");
	printf("        Transmitted at F0C0 (mandatory) and every ~30s.\n");
	printf("    --no-biw-datetime\n");
	printf("        Disable BIW date/time broadcast.\n");
	printf("    --biw-time-mode <standard|direct>\n");
	printf("        BIW TIME encoding convention (default: standard).\n");
	printf("        standard - encode time at Frame 0 of the cycle (S3.7.2:\n");
	printf("          \"Present Local Time at the leading edge of the first bit\n");
	printf("          of Bit Sync 1 of Frame 0 for the current Cycle\").\n");
	printf("          Pager adds frame*1.875s internally. Requires --biw-sysinfo.\n");
	printf("        direct   - encode current frame's time directly.\n");
	printf("          Pager uses value as-is without adding frame offset.\n");
	printf("          Does not require --biw-sysinfo.\n");
	printf("    --biw-sysinfo <auto[,extsec]|tz_offset,dst[,extsec]>\n");
	printf("        Enable BIW SysInfo (101, A=0101) timezone/DST broadcast.\n");
	printf("        auto          - detect timezone and DST from system clock.\n");
	printf("        auto,N        - same, with ext_sec=N (0-7, default 0).\n");
	printf("        tz_offset,dst - e.g. +2,on or -5,off or +5:30,off\n");
	printf("        tz_offset,dst,N - same, with ext_sec=N.\n");
	printf("        ext_sec: sub-second time trim in 0.9375s steps (0-7).\n");
	printf("          Adds N*0.9375s to the pager's reconstructed time.\n");
	printf("          Use 0 (default) when frame grid is clock-synchronized.\n");
	printf("          Use non-zero to compensate for clock/frame-grid offset\n");
	printf("          (e.g. GPS startup delay, simulcast alignment).\n");
	printf("    --biw-ssid1 <LID>,<CZ>\n");
	printf("        Enable SSID1 (BIW000): Local channel ID and Coverage Zone.\n");
	printf("        LID: 0-511 (9 bits). CZ: 0-31 (5 bits).\n");
	printf("        Transmitted in every frame when enabled.\n");
	printf("        Example: --biw-ssid1 10,1\n");
	printf("    --biw-ssid2 <CC>,<TMF>\n");
	printf("        Enable SSID2 (BIW111): Country Code and Traffic Management Flag.\n");
	printf("        CC: 0-1023 (10 bits, ITU-T E.212). TMF: 0-15 (4 bits).\n");
	printf("        Transmitted in frames 0-3 when enabled.\n");
	printf("        Example: --biw-ssid2 440,1\n");
	printf("    --roaming\n");
	printf("        Set FIW roaming flag n=1. Default n=0.\n");
	printf("        Requires --biw-ssid1 and --biw-ssid2 for spec compliance.\n");
	printf("    --retro-time\n");
	printf("        Map year to calendar-equivalent in 1994-2025 range.\n");
	printf("        For old pagers that assume era 0. Only with --biw-datetime.\n");
	printf("    --no-ers\n");
	printf("        Skip ERS burst in single-shot mode (workaround for decoders\n");
	printf("        that choke on ERS sync patterns, e.g. PDW).\n");
	printf("    --oneshot\n");
	printf("        Fully automatic single message TX: enqueue message from CLI\n");
	printf("        args (capcode, -y type, -M message), send ERS, transmit\n");
	printf("        4 frames (R=1/R=0 x both polarities), then exit.\n");
	printf("        Implies -T. No interactive console needed.\n");
	printf("    --oneshot-freq <start>,<stop>,<step>\n");
	printf("        Frequency sweep with --oneshot. Frequencies in MHz, step in kHz.\n");
	printf("        Transmits one-shot on each frequency from start to stop.\n");
	printf("        Example: --oneshot-freq 940.0125,941.0125,25\n");
	printf("    --ers-cycles <N>\n");
	printf("        Override ERS cycle count (default auto).\n");
	printf("    --charset <vendor-model-charset> | list\n");
	printf("        Codepage of alphanumeric messages: the UTF-8 text is sent as its\n");
	printf("        7-bit codes and the codes received are shown as UTF-8. A\n");
	printf("        character without a code refuses the message; a code without a\n");
	printf("        glyph is shown as <0xNN>. 'list' shows the codepages of FLEX.\n");
	printf("        generic-generic-kanji is the Japanese Text Service (STD-43A):\n");
	printf("        an alphanumeric message is sent as a HEX/binary message of\n");
	printf("        16-bit Shift JIS characters, and HEX/binary messages of 16 or\n");
	printf("        8-bit characters received are also shown as text.\n");
	printf("        (default generic-generic-ascii)\n");
	printf("    --charset-print <vendor-model-charset>\n");
	printf("        Show the table of a codepage: each code, its glyph and the other\n");
	printf("        characters accepted for it on TX.\n");
	printf("    --pocsag-mix <frames>\n");
	printf("        Enable POCSAG frame slot allocation.\n");
	printf("    --temp-addr <cap:temp>\n");
	printf("        Assign temporary address (format capcode:temp_addr).\n");
	printf("    --phase <A|B|C|D|auto>\n");
	printf("        Force message onto a specific phase (channel). (default auto)\n");
	printf("        In FLEX, a 'phase' is an independent data channel within a frame.\n");
	printf("        Multi-phase modes transmit several channels simultaneously:\n");
	printf("          1600/2FSK: 1 phase  (A only, --phase ignored)\n");
	printf("          3200/2FSK: 2 phases (A, C)\n");
	printf("          3200/4FSK: 2 phases (A, C)\n");
	printf("          6400/4FSK: 4 phases (A, B, C, D)\n");
	printf("        With 'auto', the scheduler assigns phase from capcode.\n");
	printf("        FIFO option: phase=A|B|C|D|auto\n");
	printf("    --wav-test\n");
	printf("        Exit after TX completes (use with --write-tx-wave).\n");
	printf("    --blocking <0-16>\n");
	printf("        HEX/Binary blocking length: bits per character.\n");
	printf("        1-15 = that many bits/char, 0 or 16 = 16 bits/char.\n");
	printf("        Default 1 (raw bits). Stored as B field in header word 2.\n");
	printf("    --num-transmissions <1-4>\n");
	printf("        Multiple transmission count (subframe repeat).\n");
	printf("        1=single (default), 2/3/4=subframe repeat.\n");
	printf("        Subframe words: 2x=44, 3x=29, 4x=22. Requires --network.\n");
	printf("    --td-collapse <5|6|7>\n");
	printf("        TD Collapse cycle override for multiple transmission.\n");
	printf("        Overrides system --collapse for repeat interval calculation.\n");
	printf("    --chan-setup\n");
	printf("        Enable BIW Channel Setup instruction (A-type 0x06) emission.\n");
	printf("        Emits frame offset, carry-on, NID, and system message bits.\n");
	printf("    --retransmit <0-15>\n");
	printf("        Default retransmission count after initial TX (default 0 = none).\n");
	printf("        Each retransmission re-sends the message with R=0 and same N.\n");
	printf("        Only applies to message types with R/N flags (alpha, hex, secure,\n");
	printf("        numbered numeric, numbered special). Requires --network.\n");
	printf("    --retransmit-interval <1-1920>\n");
	printf("        Default frames between retransmissions (default 128 = ~4 minutes).\n");
	printf("        1 frame = 1.875 seconds. Range: 1.875s to 1 hour.\n");
	printf("    --send-delay <0-1920>\n");
	printf("        Default frames to defer initial TX (default 0 = immediate).\n");
	printf("        Delays first transmission by N frames after enqueue.\n");
	printf("    --hack-for-non-standard-decoders\n");
	printf("        Enable block-boundary fixup for non-standard decoders.\n");
	printf("        PDW and multimon-ng use idle-word detection (not in the\n");
	printf("        standard) that causes early frame termination when a\n");
	printf("        legitimate data word is all-zeros or all-ones at a block\n");
	printf("        boundary (word 7, 15, 23, ...).  This flag flips bit 0\n");
	printf("        of such words; BCH(31,21) corrects the 1-bit error on RX.\n");
	printf("        Default OFF (standard-compliant behavior).\n");
	printf("    --no-message-numbering\n");
	printf("        The network does not number the messages (STD-43A 8.4, an optional\n");
	printf("        service): R=0 and N=0, a message in fragments takes a number apart\n");
	printf("        from the other messages of the address in progress. Default OFF:\n");
	printf("        the alphanumeric, HEX, numbered numeric and numbered short messages\n");
	printf("        of each capcode are numbered 0, 1, ... with R=1 on initial TX.\n");
	printf("    --afc-range <Hz>\n");
	printf("        RX: how far the receiver follows the carrier offset (AFC): at each\n");
	printf("        sync 1 the offset is measured and the channel's demodulator moved\n");
	printf("        onto the signal. 0 = off. Correct larger offsets of the SDR with\n");
	printf("        --sdr-ppm. (default = %.0f)\n", flex_afc_range);
	printf("    --rx-tone-only\n");
	printf("        RX: print tone-only pages (addresses after the last vector, as the\n");
	printf("        standard allows). Off: logged at debug level only, because a\n");
	printf("        vector word lost to errors makes the addresses after it look like\n");
	printf("        tone-only pages: false pages, not seen on real networks.\n");
	printf("    --max-message-number <0-63>\n");
	printf("        Largest message number of the network (the pagers are set to it):\n");
	printf("        after it the numbers of a capcode start from 0 again. Default 63.\n");
	printf("    --fifo <path>\n");
	printf("        Path for the message send FIFO (default %s).\n", MSG_SEND_DEFAULT);
	printf("    --fifo-file <file>\n");
	printf("        Read the command lines of the FIFO from a file instead (no FIFO is\n");
	printf("        made): for batch runs with IQ files, where time follows the samples.\n");
	printf("        The lines are taken as the FIFO takes them, in order.\n");
	printf("\n");
	printf("    FIFO protocol (write to %s):\n", msg_send_path);
	printf("        Format: capcode,type,options,message\n");
	printf("\n");
	printf("        Capcode field (ARIB STD-43A Appendix A Extended CAPCODE):\n");
	printf("          Plain numeric:  1234567 (short) or 007005031 (long)\n");
	printf("          Extended form:  [R][fff][b]<alpha><digits>\n");
	printf("            R     = roaming prefix: P(none) Q(TMF) R(FrameOfs) S(both)\n");
	printf("            fff   = explicit frame 0-127 (optional)\n");
	printf("            b     = collapse cycle 0-7 (optional, wake every 2^b frames)\n");
	printf("            alpha = pager type prefix (required for extended form):\n");
	printf("              Standard rule (frame/phase derived from address digits):\n");
	printf("                A-D = Single Phase (subtract 0-3 for multi-addr pagers)\n");
	printf("                E-H = Any Phase    (subtract 0-3)\n");
	printf("                I-L = All Phase    (subtract 0-3)\n");
	printf("              Non-standard (explicit phase, not derived from address):\n");
	printf("                U=Phase A  V=Phase B  W=Phase C  X=Phase D\n");
	printf("                Y=Any Phase  Z=All Phase\n");
	printf("            digits = 7-digit short or 9-digit long address\n");
	printf("          Examples:\n");
	printf("            3E007005031  → collapse=3, Any Phase, addr=007005031 (Long)\n");
	printf("            A1234567     → Single Phase, subtract 0, addr=1234567 (Short)\n");
	printf("            5U0000100    → collapse=5, Single Phase A, addr=0000100\n");
	printf("            R3E007005031 → roaming=R(FrameOfs), collapse=3, Any Phase\n");
	printf("          Phase/frame from standard rule (A-L):\n");
	printf("            phase = (address / 4) mod 4    → 0=A 1=B 2=C 3=D\n");
	printf("            frame = (address / 16) mod 128 → 0-127\n");
	printf("          Non-standard U/V/W/X set phase= automatically (if not overridden).\n");
	printf("\n");
	printf("        Types:  auto|tone|numeric|alpha|hex|instruction|short|secure|special|nnumeric|nspecial (or 0-10)\n");
	printf("        Options: space-separated key=value pairs:\n");
	printf("          speed=1600|3200|3200-4fsk|6400  polarity=normal|inverted\n");
	printf("          priority=0|1  charset=<vendor-model-charset>\n");
	printf("          tempgroup=0|1  source=<id>\n");
	printf("          phase=A|B|C|D|auto\n");
	printf("          blocking=0-16  (hex bits/char: 0 or 16=16bit, 1=raw, default 1)\n");
	printf("          display=ltr|rtl  (hex display direction: ltr=left-to-right (default), rtl=right-to-left)\n");
	printf("          header=0|1  (hex header message flag: 1=displayable header, default 0)\n");
	printf("          statusinfo=0|1  (hex status info: 1=first 8 data bits = encoding method, default 0)\n");
	printf("          maildrop=0|1  (alpha/hex: separate handling from ordinary msgs)\n");
	printf("          stype=numeric|source|numbered  (short msg sub-type)\n");
	printf("            numeric: message = up to 3 BCD digits (short addr)\n");
	printf("                     or 8 BCD digits (long addr). Default.\n");
	printf("            source:  message = source code (0-7)\n");
	printf("            numbered: message = message number N (0-63), empty for the\n");
	printf("                      next number of the capcode;\n");
	printf("                      ssource=0-7 and sr=0|1 in options\n");
	printf("          ssource=0-7  (short msg source code S, for stype=source/numbered)\n");
	printf("          sr=0|1  (short msg retrieval flag R, for stype=numbered)\n");
	printf("          itype=tempaddr|sysevent  (instruction sub-type)\n");
	printf("            tempaddr: islot=0-15 iframe=0-127 (message field ignored)\n");
	printf("            sysevent: message = space-separated flag names:\n");
	printf("              SSID_TMF NID_TMF CHAN_SETUP NID_FREQ SSID_FREQ\n");
	printf("            (omit itype for raw decimal instruction data in message)\n");
	printf("          islot=0-15  (temp address slot, for itype=tempaddr)\n");
	printf("          iframe=0-127  (target frame, for itype=tempaddr)\n");
	printf("          sectype=alpha|binary|regack  (secure: wire encoding, default alpha)\n");
	printf("            regack: Registration Acknowledgment (opcode '=' in 2nd word)\n");
	printf("          sectag=0|1|2|3  (secure: pager type tag, 0=alpha 1=vendor 2=binary 3=rsvd, default=sectype)\n");
	printf("          msgnum=0-63  (alpha/hex/nnumeric/nspecial: message sequence number N, default auto)\n");
	printf("          r=0|1  (alpha/hex/nnumeric/nspecial: retrieval flag R, default auto: 1=new, 0=retransmit)\n");
	printf("          chan_setup=0|1  (enable/disable BIW channel setup emission)\n");
	printf("          retransmit=0-15  (retransmissions after initial TX, overrides --retransmit)\n");
	printf("          retransmit_interval=1-1920  (frames between retransmissions, overrides --retransmit-interval)\n");
	printf("          send_delay=0-1920  (frames to defer initial TX, overrides --send-delay)\n");
	printf("        Special: ers,0,,  — trigger ERS re-sync burst\n");
	printf("        Special: status,0,,  — dump system config + temp group assignments\n");
	printf("        Special: timezone,0,,  — dump timezone table (32 entries)\n");
	printf("        Special: timezone,<code>,,  — show offset for zone code 0-31\n");
	printf("        Special: sysmsg,<type>,lsb=<target> method=<m>,<message>  — send system message via\n");
	printf("          Operator Messaging Address.\n");
	printf("          type: alpha, numeric, special, hex, tone (not secure)\n");
	printf("          lsb= target audience (name or 0-15, default all):\n");
	printf("            all(0) home(1) roaming(2) ssid(3) time(4)\n");
	printf("            ssidchange(14) sysevent(15)\n");
	printf("          method= transmission method (default b):\n");
	printf("            a = BIW101 only (implicit address, vector at end of VF, no operator addr)\n");
	printf("            b = BIW101 + Operator Messaging Address (both, default)\n");
	printf("            c = Operator Messaging Address only (no BIW101)\n");
	printf("        Examples:\n");
	printf("          1234567,alpha,,Hello World\n");
	printf("          1234567,alpha,speed=3200 priority=1,Hello World\n");
	printf("          1234567,numeric,,31415926\n");
	printf("          1234567,hex,blocking=8,DEADBEEF\n");
	printf("          1234567,tone,,\n");
	printf("          1234567,instruction,,42\n");
	printf("          1234567,instruction,itype=tempaddr islot=5 iframe=42,\n");
	printf("          1234567,instruction,itype=sysevent,SSID_TMF NID_FREQ\n");
	printf("          1234567,short,,123              (t=00 numeric: 3 BCD digits)\n");
	printf("          1234567,short,stype=source,3    (t=01 source code 3)\n");
	printf("          1234567,short,stype=numbered ssource=2 sr=1,7  (t=10 S=2 N=7 R=1)\n");
	printf("          1234567,secure,,Secure alpha message\n");
	printf("          1234567,secure,sectype=binary sectag=2,DEADBEEF\n");
	printf("          1234567,secure,sectype=regack,  (Registration Acknowledgment)\n");
	printf("          1234567,special,,31415926\n");
	printf("          1234567,nnumeric,msgnum=7,31415926\n");
	printf("          1234567,nspecial,,31415926\n");
	printf("          1234567,alpha,tempgroup=1,Temp group msg\n");
	printf("          tempgroup:1234567 2345678 3456789,alpha,,Hello everyone\n");
	printf("          3E007005031,alpha,,Extended CAPCODE (Long, Any Phase, collapse=3)\n");
	printf("          A1234567,numeric,,Standard rule Short CAPCODE\n");
	printf("          5U0000100,tone,,Non-standard, collapse=5, Phase A\n");
	printf("          sysmsg,alpha,,System maintenance at 03:00 UTC\n");
	printf("          sysmsg,alpha,lsb=home,Home area update\n");
	printf("          sysmsg,numeric,,31415926\n");
	printf("          sysmsg,tone,lsb=ssidchange,\n");
	printf("          sysmsg,tone,,\n");
	printf("\n");
	printf("    Valid capcode ranges:\n");
	printf("        Short:  %" PRIu64 "–%" PRIu64 " (1 address word, 21-bit d0-d20)\n",
	       (uint64_t)FLEX_SHORT_ADDR_MIN, (uint64_t)FLEX_SHORT_ADDR_MAX);
	printf("        Long:   %" PRIu64 "–%" PRIu64 " (2 address words, d0-d20 + e0-e20)\n",
	       (uint64_t)FLEX_LONG_ADDR_MIN, (uint64_t)FLEX_LONG_ADDR_MAX);
	printf("          Set 1-2: %" PRIu64 "–%" PRIu64 "     (LA1+LA2)\n",
	       (uint64_t)FLEX_LONG_SET12_MIN, (uint64_t)FLEX_LONG_SET12_MAX);
	printf("          Set 1-3/1-4: %" PRIu64 "–%" PRIu64 " (LA1+LA3 or LA1+LA4)\n",
	       (uint64_t)FLEX_LONG_SET34_MIN, (uint64_t)FLEX_LONG_SET34_MAX);
	printf("          Set 2-3: %" PRIu64 "–%" PRIu64 " (LA2+LA3)\n",
	       (uint64_t)FLEX_LONG_SET23_MIN, (uint64_t)FLEX_LONG_SET23_MAX);
	printf("        Special addresses (gap %" PRIu64 "–%" PRIu64 "):\n",
	       (uint64_t)FLEX_SHORT_ADDR_MAX + 1, (uint64_t)FLEX_LONG_ADDR_MIN - 1);
	printf("          Network:  NID system info (4096 addrs, area_id/zones/traffic)\n");
	printf("          Temporary: 16 group slots (assigned via short instruction)\n");
	printf("          Operator:  system messages (all/home/roaming/ssid/time),\n");
	printf("                     SSID change (TMF split, new coverage frequencies),\n");
	printf("                     system event pre-alert (change within 4 cycles)\n");
	printf("          Info Svc:  reserved (under investigation)\n");
	printf("        Special addresses are allowed but will log a warning.\n");
	main_mobile_print_hotkeys();
}

static void add_options(void)
{
	main_mobile_add_options();
	option_add('T', "tx", 0);
	option_add('R', "rx", 0);
	option_add('D', "deviation", 1);
	option_add('P', "polarity", 1);
	option_add('y', "type", 1);
	option_add('M', "message", 1);
	option_add('S', "scan", 2);
	option_add(OPT_NETWORK, "network", 0);
	option_add(OPT_COLLAPSE, "collapse", 1);
	option_add(OPT_SPEED, "speed", 1);
	option_add(OPT_FIXED_POLARITY, "fixed-polarity", 1);
	option_add(OPT_LPF, "lpf", 0);
	option_add(OPT_NO_LPF, "no-lpf", 0);
	option_add(OPT_BIW_DATETIME, "biw-datetime", 1);
	option_add(OPT_NO_BIW_DATETIME, "no-biw-datetime", 0);
	option_add(OPT_ERS_CYCLES, "ers-cycles", 1);
	option_add(OPT_CHARSET, "charset", 1);
	option_add(OPT_BIW_SSID1, "biw-ssid1", 1);
	option_add(OPT_BIW_SSID2, "biw-ssid2", 1);
	option_add(OPT_ROAMING, "roaming", 0);
	option_add(OPT_BIW_SYSINFO, "biw-sysinfo", 1);
	option_add(OPT_BIW_TIME_MODE, "biw-time-mode", 1);
	option_add(OPT_RETRO_TIME, "retro-time", 0);
	option_add(OPT_POCSAG_MIX, "pocsag-mix", 1);
	option_add(OPT_TEMP_ADDR, "temp-addr", 1);
	option_add(OPT_NO_ERS, "no-ers", 0);
	option_add(OPT_ONESHOT, "oneshot", 0);
	option_add(OPT_ONESHOT_FREQ, "oneshot-freq", 1);
	option_add(OPT_PHASE, "phase", 1);
	option_add(OPT_WAV_TEST, "wav-test", 0);
	option_add(OPT_BLOCKING, "blocking", 1);
	option_add(OPT_NUM_TX, "num-transmissions", 1);
	option_add(OPT_TD_COLLAPSE, "td-collapse", 1);
	option_add(OPT_CHAN_SETUP, "chan-setup", 0);
	option_add(OPT_CHARSET_PRINT, "charset-print", 1);
	option_add(OPT_RETRANSMIT, "retransmit", 1);
	option_add(OPT_RETRANSMIT_INTERVAL, "retransmit-interval", 1);
	option_add(OPT_SEND_DELAY, "send-delay", 1);
	option_add(OPT_HACK_NONSTANDARD, "hack-for-non-standard-decoders", 0);
	option_add(OPT_NO_MSG_NUMBERING, "no-message-numbering", 0);
	option_add(OPT_MAX_MSG_NUMBER, "max-message-number", 1);
	option_add(OPT_AFC_RANGE, "afc-range", 1);
	option_add(OPT_RX_TONE_ONLY, "rx-tone-only", 0);
	option_add(OPT_FIFO, "fifo", 1);
	option_add(OPT_FIFO_FILE, "fifo-file", 1);
}

/* The speed and modulation of a speed name; returns 0 for an unknown name */
static int parse_speed(const char *name, int *speed, int *modulation_type)
{
	static const struct { const char *name; int speed, modulation_type; } speeds[] = {
		{ "1600", 1600, FLEX_MOD_2FSK },
		{ "3200", 3200, FLEX_MOD_2FSK },
		{ "3200-4fsk", 3200, FLEX_MOD_4FSK },
		{ "6400", 6400, FLEX_MOD_4FSK },
	};
	size_t i;

	for (i = 0; i < sizeof(speeds) / sizeof(speeds[0]); i++) {
		if (!strcmp(name, speeds[i].name)) {
			*speed = speeds[i].speed;
			*modulation_type = speeds[i].modulation_type;
			return 1;
		}
	}
	return 0;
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
	case 'D':
		deviation = atof(argv[argi]) * 1000.0;
		break;
	case 'P':
		if (!strcasecmp(argv[argi], "normal") || !strcasecmp(argv[argi], "positive") ||
		    !strcasecmp(argv[argi], "pos") || !strcmp(argv[argi], "1"))
			polarity = 1.0;
		else if (!strcasecmp(argv[argi], "inverted") || !strcasecmp(argv[argi], "negative") ||
			 !strcasecmp(argv[argi], "neg") || !strcmp(argv[argi], "-1"))
			polarity = -1.0;
		else {
			fprintf(stderr, "Invalid polarity '%s'. Use normal|inverted (or positive|negative|1|-1).\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case 'y':
		if (!strcasecmp(argv[argi], "auto") || !strcmp(argv[argi], "0"))
			msg_type = FLEX_MSG_TYPE_AUTO;
		else if (!strcasecmp(argv[argi], "tone") || !strcmp(argv[argi], "1"))
			msg_type = FLEX_MSG_TYPE_TONE;
		else if (!strcasecmp(argv[argi], "numeric") || !strcasecmp(argv[argi], "num") || !strcmp(argv[argi], "2"))
			msg_type = FLEX_MSG_TYPE_NUMERIC;
		else if (!strcasecmp(argv[argi], "alpha") || !strcasecmp(argv[argi], "alphanumeric") || !strcmp(argv[argi], "3"))
			msg_type = FLEX_MSG_TYPE_ALPHA;
		else if (!strcasecmp(argv[argi], "hex") || !strcmp(argv[argi], "4"))
			msg_type = FLEX_MSG_TYPE_HEX;
		else if (!strcasecmp(argv[argi], "instruction") || !strcmp(argv[argi], "5"))
			msg_type = FLEX_MSG_TYPE_INSTRUCTION;
		else if (!strcasecmp(argv[argi], "short") || !strcmp(argv[argi], "6"))
			msg_type = FLEX_MSG_TYPE_SHORT;
		else if (!strcasecmp(argv[argi], "secure") || !strcmp(argv[argi], "7"))
			msg_type = FLEX_MSG_TYPE_SECURE;
		else if (!strcasecmp(argv[argi], "special") || !strcasecmp(argv[argi], "snum") || !strcmp(argv[argi], "8"))
			msg_type = FLEX_MSG_TYPE_SPECIAL_NUM;
		else if (!strcasecmp(argv[argi], "nnumeric") || !strcasecmp(argv[argi], "nnum") || !strcmp(argv[argi], "9"))
			msg_type = FLEX_MSG_TYPE_NUMBERED_NUM;
		else if (!strcasecmp(argv[argi], "nspecial") || !strcasecmp(argv[argi], "nsnum") || !strcmp(argv[argi], "10"))
			msg_type = FLEX_MSG_TYPE_NUMBERED_SPECIAL;
		else {
			fprintf(stderr, "Given type is invalid. Use auto/tone/numeric/alpha/hex/instruction/short/secure/special/nnumeric/nspecial.\n");
			return -EINVAL;
		}
		msg_type_given = 1;
		break;
	case 'M':
		message = options_strdup(argv[argi]);
		break;
	case 'S':
		scan_from = atoll(argv[argi++]);
		scan_to = atoll(argv[argi++]) + 1;
		break;
	case OPT_NETWORK:
		network_mode = 1;
		break;
	case OPT_COLLAPSE:
		collapse = atoi(argv[argi]);
		if (collapse < 0 || collapse > 7) {
			fprintf(stderr, "Collapse value must be 0-7, use '-h' for help.\n");
			return -EINVAL;
		}
		break;
	case OPT_SPEED:
		if (!parse_speed(argv[argi], &fixed_speed, &fixed_mod_type)) {
			fprintf(stderr, "Speed must be 1600, 3200, 3200-4fsk, or 6400, use '-h' for help.\n");
			return -EINVAL;
		}
		break;
	case OPT_FIXED_POLARITY:
		if (!strcasecmp(argv[argi], "normal") || !strcasecmp(argv[argi], "positive") ||
		    !strcasecmp(argv[argi], "pos"))
			fixed_polarity = 1.0;
		else if (!strcasecmp(argv[argi], "inverted") || !strcasecmp(argv[argi], "negative") ||
			 !strcasecmp(argv[argi], "neg"))
			fixed_polarity = -1.0;
		else {
			fprintf(stderr, "Invalid polarity '%s'. Use normal|inverted (or pos|neg).\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_LPF:
		lpf_enabled = 1;
		break;
	case OPT_NO_LPF:
		lpf_enabled = 0;
		break;
	case OPT_BIW_DATETIME:
		biw_datetime_enabled = 1;
		if (!strcasecmp(argv[argi], "auto")) {
			/* auto = use current system clock, offset = 0 */
			biw_time_offset = 0;
		} else {
			struct tm parsed;
			memset(&parsed, 0, sizeof(parsed));
			/* Try full format: yyyy-mm-dd hh:mm:ss */
			if (sscanf(argv[argi], "%d-%d-%d %d:%d:%d",
				   &parsed.tm_year, &parsed.tm_mon, &parsed.tm_mday,
				   &parsed.tm_hour, &parsed.tm_min, &parsed.tm_sec) == 6) {
				/* Full datetime */
				parsed.tm_year -= 1900;
				parsed.tm_mon -= 1;
				parsed.tm_isdst = -1;
			} else if (sscanf(argv[argi], "%d-%d-%d",
					  &parsed.tm_year, &parsed.tm_mon, &parsed.tm_mday) == 3) {
				/* Date only: use current time-of-day */
				time_t now = time(NULL);
				struct tm now_tm;
				localtime_r(&now, &now_tm);
				parsed.tm_year -= 1900;
				parsed.tm_mon -= 1;
				parsed.tm_hour = now_tm.tm_hour;
				parsed.tm_min = now_tm.tm_min;
				parsed.tm_sec = now_tm.tm_sec;
				parsed.tm_isdst = -1;
			} else {
				fprintf(stderr, "Invalid --biw-datetime format '%s'.\n", argv[argi]);
				fprintf(stderr, "Use 'auto', 'yyyy-mm-dd', or 'yyyy-mm-dd hh:mm:ss'.\n");
				return -EINVAL;
			}
			time_t target = mktime(&parsed);
			if (target == (time_t)-1) {
				fprintf(stderr, "Invalid date/time in --biw-datetime '%s'.\n", argv[argi]);
				return -EINVAL;
			}
			biw_time_offset = target - time(NULL);
			fprintf(stderr, "BIW datetime: offset = %ld seconds\n", (long)biw_time_offset);
		}
		break;
	case OPT_NO_BIW_DATETIME:
		biw_datetime_enabled = 0;
		break;
	case OPT_ERS_CYCLES:
		ers_cycles_override = atoi(argv[argi]);
		if (ers_cycles_override < 1) {
			fprintf(stderr, "ERS cycles must be >= 1, use '-h' for help.\n");
			return -EINVAL;
		}
		break;
	case OPT_CHARSET:
		if (!strcasecmp(argv[argi], "list")) {
			printf("FLEX codepages:\n");
			pager_charset_list_protocol("flex");
			printf("  generic-generic-kanji\n");
			return 0;
		}
		if (flex_kanji_key(argv[argi])) {
			flex_charset = &pager_charset_flex_generic_generic_ascii;
			flex_kanji = 1;
			break;
		}
		flex_charset = pager_charset_lookup("flex", argv[argi]);
		flex_kanji = 0;
		if (!flex_charset) {
			fprintf(stderr, "'%s' is not a FLEX codepage, use '--charset list'.\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_BIW_SSID1: {
		/* --biw-ssid1 LID,CZ */
		char *comma = strchr(argv[argi], ',');
		if (!comma) {
			fprintf(stderr, "--biw-ssid1 requires LID,CZ (e.g. --biw-ssid1 10,1)\n");
			return -EINVAL;
		}
		ssid1_local_id = (uint32_t)strtoul(argv[argi], NULL, 10);
		ssid1_coverage_id = (uint32_t)strtoul(comma + 1, NULL, 10);
		if (ssid1_local_id > 511) {
			fprintf(stderr, "SSID1 LID must be 0-511.\n");
			return -EINVAL;
		}
		if (ssid1_coverage_id > 31) {
			fprintf(stderr, "SSID1 CZ must be 0-31.\n");
			return -EINVAL;
		}
		biw_ssid1_enabled = 1;
		break;
	}
	case OPT_BIW_SSID2: {
		/* --biw-ssid2 CC,TMF */
		char *comma = strchr(argv[argi], ',');
		if (!comma) {
			fprintf(stderr, "--biw-ssid2 requires CC,TMF (e.g. --biw-ssid2 440,1)\n");
			return -EINVAL;
		}
		ssid2_country_code = (uint32_t)strtoul(argv[argi], NULL, 10);
		ssid2_tmf = (uint32_t)strtoul(comma + 1, NULL, 10);
		if (ssid2_country_code > 1023) {
			fprintf(stderr, "SSID2 CC must be 0-1023.\n");
			return -EINVAL;
		}
		if (ssid2_tmf > 15) {
			fprintf(stderr, "SSID2 TMF must be 0-15.\n");
			return -EINVAL;
		}
		biw_ssid2_enabled = 1;
		break;
	}
	case OPT_ROAMING:
		roaming_enabled = 1;
		break;
	case OPT_BIW_SYSINFO:
		/* --biw-sysinfo: auto[,extsec] or tz_offset,dst[,extsec] */
		biw_sysinfo_enabled = 1;
		if (!strncasecmp(argv[argi], "auto", 4) &&
		    (argv[argi][4] == '\0' || argv[argi][4] == ',')) {
			biw_sysinfo_auto = 1;
			biw_tz_code = flex_tz_auto_detect();
			if (biw_tz_code < 0) {
				fprintf(stderr, "Warning: --biw-sysinfo auto: could not map system timezone to FLEX zone code.\n");
				biw_tz_code = 0; /* fallback to GMT */
			} else {
				char tzbuf[20];
				int tz_min = flex_tz_to_minutes((uint32_t)biw_tz_code);
				fprintf(stderr, "BIW sysinfo: auto-detected timezone zone=%d (%s)\n",
					biw_tz_code,
					flex_tz_format(tz_min, tzbuf, sizeof(tzbuf)));
			}
			/* Auto-detect DST from system */
			{
				time_t now = time(NULL);
				struct tm lt;
				localtime_r(&now, &lt);
				biw_dst = (lt.tm_isdst > 0) ? 0 : 1; /* L0=0 means DST active */
			}
			/* Optional ext_sec after "auto," */
			if (argv[argi][4] == ',') {
				int es = atoi(&argv[argi][5]);
				if (es < 0 || es > 7) {
					fprintf(stderr, "ext_sec must be 0-7 (got %d).\n", es);
					return -EINVAL;
				}
				biw_ext_sec = es;
			}
			fprintf(stderr, "BIW sysinfo: DST=%s ext_sec=%d\n",
				biw_dst ? "off" : "on", biw_ext_sec);
		} else {
			/* Parse tz_offset,dst[,extsec] (e.g. +2,on or -5,off,3) */
			char *comma = strchr(argv[argi], ',');
			if (!comma) {
				fprintf(stderr, "--biw-sysinfo requires 'auto[,extsec]' or 'tz_offset,dst[,extsec]'.\n");
				return -EINVAL;
			}
			/* Parse timezone offset */
			char tz_buf[32];
			int tz_len = (int)(comma - argv[argi]);
			if (tz_len >= (int)sizeof(tz_buf)) tz_len = (int)sizeof(tz_buf) - 1;
			memcpy(tz_buf, argv[argi], tz_len);
			tz_buf[tz_len] = '\0';
			int offset_min = flex_tz_parse_offset(tz_buf);
			if (offset_min == INT_MIN) {
				fprintf(stderr, "Invalid timezone offset '%s' in --biw-sysinfo.\n", tz_buf);
				return -EINVAL;
			}
			uint32_t code = flex_tz_from_minutes(offset_min);
			if (code == FLEX_TZ_RESERVED) {
				char tzbuf[20];
				fprintf(stderr, "UTC offset '%s' (%s) does not match any FLEX timezone zone code.\n",
					tz_buf, flex_tz_format(offset_min, tzbuf, sizeof(tzbuf)));
				return -EINVAL;
			}
			biw_tz_code = (int)code;
			/* Parse DST flag (and optional ext_sec after second comma) */
			const char *dst_str = comma + 1;
			char *comma2 = strchr(dst_str, ',');
			char dst_buf[8];
			if (comma2) {
				int dst_len = (int)(comma2 - dst_str);
				if (dst_len >= (int)sizeof(dst_buf)) dst_len = (int)sizeof(dst_buf) - 1;
				memcpy(dst_buf, dst_str, dst_len);
				dst_buf[dst_len] = '\0';
				dst_str = dst_buf;
				/* Parse ext_sec */
				int es = atoi(comma2 + 1);
				if (es < 0 || es > 7) {
					fprintf(stderr, "ext_sec must be 0-7 (got %d).\n", es);
					return -EINVAL;
				}
				biw_ext_sec = es;
			}
			if (!strcasecmp(dst_str, "on"))
				biw_dst = 0; /* L0=0 means DST active */
			else if (!strcasecmp(dst_str, "off"))
				biw_dst = 1; /* L0=1 means standard time */
			else {
				fprintf(stderr, "Invalid DST flag '%s'. Use 'on' or 'off'.\n", dst_str);
				return -EINVAL;
			}
			{
				char tzbuf[20];
				int tz_min = flex_tz_to_minutes((uint32_t)biw_tz_code);
				fprintf(stderr, "BIW sysinfo: timezone zone=%d (%s) DST=%s ext_sec=%d\n",
					biw_tz_code,
					flex_tz_format(tz_min, tzbuf, sizeof(tzbuf)),
					biw_dst ? "off" : "on",
					biw_ext_sec);
			}
		}
		break;
	case OPT_RETRO_TIME:
		biw_retro_time = 1;
		break;
	case OPT_BIW_TIME_MODE:
		if (!strcasecmp(argv[argi], "standard"))
			biw_time_mode = 0;
		else if (!strcasecmp(argv[argi], "direct"))
			biw_time_mode = 1;
		else {
			fprintf(stderr, "Invalid --biw-time-mode '%s'. Use 'standard' or 'direct'.\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_POCSAG_MIX:
		pocsag_mix = options_strdup(argv[argi]);
		break;
	case OPT_TEMP_ADDR:
		temp_addr = options_strdup(argv[argi]);
		break;
	case OPT_NO_ERS:
		no_ers = 1;
		break;
	case OPT_ONESHOT:
		oneshot = 1;
		tx = 1;
		break;
	case OPT_ONESHOT_FREQ:
		oneshot = 1;
		tx = 1;
		{
			double f1 = 0, f2 = 0, step_khz = 0;
			if (sscanf(argv[argi], "%lf,%lf,%lf", &f1, &f2, &step_khz) != 3 ||
			    f1 <= 0 || f2 <= 0 || step_khz <= 0 || f2 < f1) {
				fprintf(stderr, "--oneshot-freq requires start,stop,step (MHz,MHz,kHz). Example: 940.0125,941.0125,25\n");
				return -EINVAL;
			}
			oneshot_freq_start = f1 * 1e6;
			oneshot_freq_stop = f2 * 1e6;
			oneshot_freq_step = step_khz * 1e3;
		}
		break;
	case OPT_PHASE:
		if (!strcasecmp(argv[argi], "auto") || !strcmp(argv[argi], "-1"))
			default_phase = -1;
		else if (!strcasecmp(argv[argi], "a") || !strcmp(argv[argi], "0"))
			default_phase = 0;
		else if (!strcasecmp(argv[argi], "b") || !strcmp(argv[argi], "1"))
			default_phase = 1;
		else if (!strcasecmp(argv[argi], "c") || !strcmp(argv[argi], "2"))
			default_phase = 2;
		else if (!strcasecmp(argv[argi], "d") || !strcmp(argv[argi], "3"))
			default_phase = 3;
		else {
			fprintf(stderr, "Phase must be A, B, C, D, or auto, use '-h' for help.\n");
			return -EINVAL;
		}
		break;
	case OPT_WAV_TEST:
		wav_test = 1;
		break;
	case OPT_BLOCKING:
		default_blocking_length = atoi(argv[argi]);
		if (default_blocking_length < 0 || default_blocking_length > 16) {
			fprintf(stderr, "Blocking length must be 0-16 (0 and 16 both mean 16 bits/char), use '-h' for help.\n");
			return -EINVAL;
		}
		/* Normalize: 16 maps to B=0000 (stored as 0 internally) */
		if (default_blocking_length == 16)
			default_blocking_length = 0;
		break;
	case OPT_NUM_TX:
		num_transmissions = atoi(argv[argi]);
		if (num_transmissions < 1 || num_transmissions > 4) {
			fprintf(stderr, "Number of transmissions must be 1-4, use '-h' for help.\n");
			return -EINVAL;
		}
		break;
	case OPT_TD_COLLAPSE:
		td_collapse = atoi(argv[argi]);
		if (td_collapse != 5 && td_collapse != 6 && td_collapse != 7) {
			fprintf(stderr, "TD collapse must be 5, 6, or 7, use '-h' for help.\n");
			return -EINVAL;
		}
		break;
	case OPT_CHAN_SETUP:
		chan_setup_enabled = 1;
		break;
	case OPT_CHARSET_PRINT:
		if (flex_kanji_key(argv[argi])) {
			printf("flex generic-generic-kanji (STD-43A Japanese Text Service)\n");
			printf("An alphanumeric message is sent as a HEX/binary message of 16-bit\n");
			printf("Shift JIS characters (B = 0000), the hex digits of a character the\n");
			printf("lowest first; HEX/binary messages of 16 or 8-bit characters received\n");
			printf("are shown as text. The alphanumeric messages received keep\n");
			printf("generic-generic-ascii.\n");
			return 0;
		}
		{
			const struct pager_charset *cs = pager_charset_lookup("flex", argv[argi]);

			if (!cs) {
				fprintf(stderr, "'%s' is not a FLEX codepage, use '--charset list'.\n", argv[argi]);
				return -EINVAL;
			}
			pager_charset_print(cs);
		}
		return 0;
	case OPT_RETRANSMIT:
		default_retransmit = atoi(argv[argi]);
		if (default_retransmit < 0 || default_retransmit > 15) {
			fprintf(stderr, "Retransmit count must be 0-15, use '-h' for help.\n");
			return -EINVAL;
		}
		break;
	case OPT_RETRANSMIT_INTERVAL:
		default_retransmit_interval = atoi(argv[argi]);
		if (default_retransmit_interval < 1 || default_retransmit_interval > 1920) {
			fprintf(stderr, "Retransmit interval must be 1-1920 frames, use '-h' for help.\n");
			return -EINVAL;
		}
		break;
	case OPT_SEND_DELAY:
		default_send_delay = atoi(argv[argi]);
		if (default_send_delay < 0 || default_send_delay > 1920) {
			fprintf(stderr, "Send delay must be 0-1920 frames, use '-h' for help.\n");
			return -EINVAL;
		}
		break;
	case OPT_HACK_NONSTANDARD:
		hack_nonstandard_decoders = 1;
		break;
	case OPT_NO_MSG_NUMBERING:
		no_message_numbering = 1;
		break;
	case OPT_AFC_RANGE:
		flex_afc_range = atof(argv[argi]);
		if (flex_afc_range < 0.0) {
			fprintf(stderr, "--afc-range must be 0 (off) or more Hz.\n");
			return -EINVAL;
		}
		break;
	case OPT_RX_TONE_ONLY:
		flex_rx_tone_only = 1;
		break;
	case OPT_MAX_MSG_NUMBER:
		max_message_number = atoi(argv[argi]);
		if (max_message_number < 0 || max_message_number > 63) {
			fprintf(stderr, "Largest message number must be 0-63, use '-h' for help.\n");
			return -EINVAL;
		}
		break;
	case OPT_FIFO:
		msg_send_path = options_strdup(argv[argi++]);
		break;
	case OPT_FIFO_FILE:
		msg_send_file = options_strdup(argv[argi]);
		break;
	default:
		return main_mobile_handle_options(short_option, argi, argv);
	}

	return 1;
}


/* The options of a message that are not given: those of the program */
static void flex_page_defaults(flex_page_opts_t *o)
{
	/* defaults — use fixed speed/modulation if set, else 1600/2FSK */
	o->speed = (fixed_speed > 0) ? fixed_speed : 1600;
	o->modulation_type = (fixed_speed > 0) ? fixed_mod_type : FLEX_MOD_2FSK;
	o->polarity = (polarity != 0.0) ? polarity : FLEX_DEFAULT_POLARITY;
	o->priority = 0;
	o->charset = flex_charset;
	o->kanji = flex_kanji;
	o->is_temp_group = 0;
	o->source_id[0] = '\0';
	o->phase = -1;
	o->blocking_length = default_blocking_length;
	o->hex_display_rtl = 0;
	o->hex_header_msg = 0;
	o->hex_status_info = 0;
	o->mail_drop = 0;
	o->secure_encoding = 0;	/* wire encoding: 0=7-bit alpha, 1=raw binary */
	o->secure_subtype = -1;	/* pager-side type tag; -1 = derive from encoding */
	o->numbered_msgnum = -1;	/* sequence number for dedup; -1 = auto from counter */
	o->numbered_r = -1;	/* R flag; -1 = auto (1 on first TX, 0 on retransmit) */
	o->chan_setup = -1;	/* -1 = not set (use global default) */
	o->retransmit = default_retransmit;
	o->retransmit_interval = default_retransmit_interval;
	o->send_delay = default_send_delay;
	o->short_msg_type = FLEX_SMSG_TYPE_NUMERIC;
	o->short_msg_source = 0;
	o->short_msg_number = 0;
	o->short_msg_r = -1;	/* -1: not given */
	o->instr_type = -1;	/* -1 = not set (raw decimal in message field) */
	o->instr_slot = 0;
	o->instr_frame = 0;
}

/* Parse FIFO options field: space-separated key=value pairs.
 * Sets per-message parameters from parsed values; unset keys keep defaults. */
static void parse_fifo_options(const char *opts, int opts_len, flex_page_opts_t *o)
{
	char buf[256];
	char *p, *key, *val;
	int len;

	flex_page_defaults(o);

	/* No options: the pager-side type follows the (alpha) encoding */
	if (opts_len <= 0) {
		o->secure_subtype = 0;
		return;
	}

	len = opts_len;
	if (len >= (int)sizeof(buf))
		len = sizeof(buf) - 1;
	memcpy(buf, opts, len);
	buf[len] = '\0';

	p = buf;
	while (*p) {
		/* skip spaces */
		while (*p == ' ')
			p++;
		if (!*p)
			break;

		key = p;
		val = NULL;
		while (*p && *p != '=' && *p != ' ')
			p++;
		if (*p == '=') {
			*p++ = '\0';
			val = p;
			while (*p && *p != ' ')
				p++;
			if (*p)
				*p++ = '\0';
		} else {
			if (*p)
				*p++ = '\0';
		}

		if (!val)
			continue;

		if (!strcmp(key, "speed")) {
			/* 0 refuses the message */
			if (!parse_speed(val, &o->speed, &o->modulation_type)) {
				LOGP(DFLEX, LOGL_NOTICE, "FIFO: invalid speed '%s', use 1600, 3200, 3200-4fsk or 6400.\n", val);
				o->speed = 0;
			}
		}
		else if (!strcmp(key, "polarity")) {
			if (!strcasecmp(val, "normal") || !strcasecmp(val, "positive") ||
			    !strcasecmp(val, "pos"))
				o->polarity = 1.0;
			else if (!strcasecmp(val, "inverted") || !strcasecmp(val, "negative") ||
				 !strcasecmp(val, "neg"))
				o->polarity = -1.0;
		}
		else if (!strcmp(key, "priority"))
			o->priority = atoi(val);
		else if (!strcmp(key, "charset")) {
			/* A codepage of FLEX, NULL refuses the message */
			if (flex_kanji_key(val)) {
				o->charset = &pager_charset_flex_generic_generic_ascii;
				o->kanji = 1;
			} else {
				o->charset = pager_charset_lookup("flex", val);
				o->kanji = 0;
				if (!o->charset)
					LOGP(DFLEX, LOGL_NOTICE, "FIFO: '%s' is not a FLEX codepage, see '--charset list'.\n", val);
			}
		}
		else if (!strcmp(key, "tempgroup"))
			o->is_temp_group = atoi(val);
		else if (!strcmp(key, "source")) {
			strncpy(o->source_id, val, 63);
			o->source_id[63] = '\0';
		}
		else if (!strcmp(key, "phase")) {
			if (!strcasecmp(val, "auto") || !strcmp(val, "-1"))
				o->phase = -1;
			else if (!strcasecmp(val, "a") || !strcmp(val, "0"))
				o->phase = 0;
			else if (!strcasecmp(val, "b") || !strcmp(val, "1"))
				o->phase = 1;
			else if (!strcasecmp(val, "c") || !strcmp(val, "2"))
				o->phase = 2;
			else if (!strcasecmp(val, "d") || !strcmp(val, "3"))
				o->phase = 3;
		}
		else if (!strcmp(key, "blocking")) {
			int bv = atoi(val);
			if (bv == 16) bv = 0; /* normalize: 16 → B=0000 */
			if (bv >= 0 && bv <= 15)
				o->blocking_length = bv;
		}
		else if (!strcmp(key, "maildrop"))
			o->mail_drop = atoi(val) ? 1 : 0;
		else if (!strcmp(key, "display")) {
			/* D: Display direction per Section 3.10.1.2.
			 * 0=left-to-right (default), 1=right-to-left.
			 * Only meaningful when blocking length != 1. */
			if (!strcasecmp(val, "ltr") || !strcmp(val, "0"))
				o->hex_display_rtl = 0;
			else if (!strcasecmp(val, "rtl") || !strcmp(val, "1"))
				o->hex_display_rtl = 1;
			else
				LOGP(DFLEX, LOGL_NOTICE,
				     "FIFO: invalid display '%s' — use ltr or rtl.\n", val);
		}
		else if (!strcmp(key, "header")) {
			/* H: Header message flag per Section 3.10.1.2.
			 * 1=displayable header, transparent data with same N follows. */
			o->hex_header_msg = atoi(val) ? 1 : 0;
		}
		else if (!strcmp(key, "statusinfo")) {
			/* I: Status info field enabler per Section 3.10.1.2.
			 * 0=standard HEX data, 1=first 8 data bits indicate
			 * encoding method (reserved). */
			o->hex_status_info = atoi(val) ? 1 : 0;
		}
		else if (!strcmp(key, "sectype")) {
			if (!strcasecmp(val, "alpha"))
				o->secure_encoding = FLEX_SEC_ENC_ALPHA;
			else if (!strcasecmp(val, "binary"))
				o->secure_encoding = FLEX_SEC_ENC_BINARY;
			else if (!strcasecmp(val, "regack"))
				o->secure_encoding = FLEX_SEC_ENC_REGACK;
			else {
				LOGP(DFLEX, LOGL_NOTICE, "FIFO: invalid sectype '%s', must be alpha, binary, or regack.\n", val);
				o->secure_encoding = -1; /* signal error */
			}
		}
		else if (!strcmp(key, "sectag")) {
			int st = atoi(val);
			if (st >= 0 && st <= 3)
				o->secure_subtype = st;
			else
				LOGP(DFLEX, LOGL_NOTICE, "FIFO: sectag %d out of range (0-3), using default.\n", st);
		}
		else if (!strcmp(key, "msgnum")) {
			int mn = atoi(val);
			if (mn >= 0 && mn <= 63)
				o->numbered_msgnum = mn;
			else
				LOGP(DFLEX, LOGL_NOTICE, "FIFO: msgnum %d out of range (0-63), using auto-assign.\n", mn);
		}
		else if (!strcmp(key, "r")) {
			o->numbered_r = atoi(val) ? 1 : 0;
		}
		else if (!strcmp(key, "chan_setup"))
			o->chan_setup = atoi(val) ? 1 : 0;
		else if (!strcmp(key, "retransmit")) {
			int rv = atoi(val);
			if (rv < 0) rv = 0;
			if (rv > 15) rv = 15;
			o->retransmit = rv;
		}
		else if (!strcmp(key, "retransmit_interval")) {
			int ri = atoi(val);
			if (ri < 1) {
				LOGP(DFLEX, LOGL_NOTICE, "FIFO: retransmit_interval %d clamped to 1.\n", ri);
				ri = 1;
			}
			if (ri > 1920) {
				LOGP(DFLEX, LOGL_NOTICE, "FIFO: retransmit_interval %d clamped to 1920.\n", ri);
				ri = 1920;
			}
			o->retransmit_interval = ri;
		}
		else if (!strcmp(key, "send_delay")) {
			int sd = atoi(val);
			if (sd < 0) sd = 0;
			if (sd > 1920) sd = 1920;
			o->send_delay = sd;
		}
		else if (!strcmp(key, "stype")) {
			/* Short message sub-type (§3.9.2 Table 3.9.2-1):
			 *   numeric (0): 3-digit BCD (short) / 8-digit (long)
			 *   source  (1): source codes S (0-7)
			 *   numbered(2): source + message number N + R flag
			 * Default: numeric */
			if (!strcasecmp(val, "numeric") || !strcmp(val, "0"))
				o->short_msg_type = FLEX_SMSG_TYPE_NUMERIC;
			else if (!strcasecmp(val, "source") || !strcmp(val, "1"))
				o->short_msg_type = FLEX_SMSG_TYPE_SOURCE;
			else if (!strcasecmp(val, "numbered") || !strcmp(val, "2"))
				o->short_msg_type = FLEX_SMSG_TYPE_NUMBERED;
			else
				LOGP(DFLEX, LOGL_NOTICE,
				     "FIFO: invalid stype '%s' — use numeric, source, or numbered.\n", val);
		}
		else if (!strcmp(key, "ssource")) {
			int sv = atoi(val);
			if (sv >= 0 && sv <= 7)
				o->short_msg_source = sv;
			else
				LOGP(DFLEX, LOGL_NOTICE,
				     "FIFO: ssource %d out of range (0-7).\n", sv);
		}
		else if (!strcmp(key, "sr")) {
			o->short_msg_r = atoi(val) ? 1 : 0;
		}
		else if (!strcmp(key, "itype")) {
			/* Short instruction sub-type (§3.9.6 Table 3.9.6-1):
			 *   tempaddr (0): temp address assignment (slot + frame)
			 *   sysevent (1): system event notification (event flags)
			 * When set, the message field is interpreted per type
			 * instead of as a raw decimal integer. */
			if (!strcasecmp(val, "tempaddr") || !strcmp(val, "0"))
				o->instr_type = FLEX_INSTR_TYPE_TEMP_ADDR;
			else if (!strcasecmp(val, "sysevent") || !strcmp(val, "1"))
				o->instr_type = FLEX_INSTR_TYPE_SYS_EVENT;
			else
				LOGP(DFLEX, LOGL_NOTICE,
				     "FIFO: invalid itype '%s' — use tempaddr or sysevent.\n", val);
		}
		else if (!strcmp(key, "islot")) {
			int sv = atoi(val);
			if (sv >= 0 && sv <= 15)
				o->instr_slot = sv;
			else
				LOGP(DFLEX, LOGL_NOTICE,
				     "FIFO: islot %d out of range (0-15).\n", sv);
		}
		else if (!strcmp(key, "iframe")) {
			int fv = atoi(val);
			if (fv >= 0 && fv <= 127)
				o->instr_frame = fv;
			else
				LOGP(DFLEX, LOGL_NOTICE,
				     "FIFO: iframe %d out of range (0-127).\n", fv);
		}
	}

	/* Derive sectag from sectype when operator didn't set it explicitly:
	 * sectype=alpha → sectag=0 (t1t0=00), sectype=binary → sectag=2 (t1t0=10) */
	if (o->secure_subtype == -1) {
		if (o->secure_encoding == 1)
			o->secure_subtype = 2; /* binary default: t1t0=10 */
		else
			o->secure_subtype = 0; /* alpha default: t1t0=00 */
	}
}

/* Process a single FIFO line: capcode,type,options,message */
static void fifo_process_line(const char *text, int text_length)
{
	char capcode_string[text_length + 1];
	char type_string[text_length + 1];
	char msg_buf[text_length * 4 + 1];	/* Kanji: 4 hex digits a byte at most */
	char why[256];
	flex_page_opts_t opts;
	int message_length = 0, rc;
	int j;
	int comma_count = 0;
	int comma1 = -1, comma2 = -1, comma3 = -1;

	if (!tx) {
		LOGP(DFLEX, LOGL_ERROR, "Failed to send message, transmitter is not enabled!\n");
		return;
	}

	/* Count commas and record positions */
	for (j = 0; j < text_length; j++) {
		if (text[j] == ',') {
			comma_count++;
			if (comma_count == 1)
				comma1 = j;
			else if (comma_count == 2)
				comma2 = j;
			else if (comma_count == 3) {
				comma3 = j;
				break; /* stop at third comma */
			}
		}
	}

	if (comma_count < 3) {
		LOGP(DFLEX, LOGL_NOTICE, "Given message MUST be in the format: capcode,type,options,message\n");
		return;
	}

	/* Extract capcode field (before first comma) */
	memcpy(capcode_string, text, comma1);
	capcode_string[comma1] = '\0';

	/* === ERS command: "ers,0,," ===
	 * Triggers an Emergency Re-Synchronization burst.
	 * Format: ers,0,,
	 * Duration is calculated from collapse value (ERS cycles).
	 *
	 * Polarity is irrelevant for ERS: each cycle is BS+Ar+BS_inv+Ar_inv,
	 * so inverting all bits (= flipping polarity) just shifts the
	 * continuous stream by half a cycle.  Pagers of either polarity
	 * will detect the re-sync pattern. */
	if (!strcasecmp(capcode_string, "ers")) {
		flex_t *flex = (flex_t *)sender_head;

		if (!flex) {
			LOGP(DFLEX, LOGL_ERROR, "No transmitter instance for ERS command.\n");
			return;
		}

		LOGP(DFLEX, LOGL_INFO, "FIFO: ERS command.\n");
		flex_trigger_ers(flex);
		return;
	}

	/* === Status command: "status,0,," ===
	 * Dumps current temporary group assignments (persistent across frames).
	 * Assignments persist until group message delivery completes or
	 * 128-frame timeout (~2 minutes).
	 * 16 group slots, each can have multiple members. */
	if (!strcasecmp(capcode_string, "status")) {
		flex_t *flex = (flex_t *)sender_head;
		int pol, s, m, any = 0;

		if (!flex) {
			LOGP(DFLEX, LOGL_ERROR, "No instance for status command.\n");
			return;
		}

		/* System config summary */
		{
			flex_msg_t *qm;
			int q_total = 0;
			for (qm = flex->msg_list; qm; qm = qm->next)
				q_total++;
			LOGP(DFLEX, LOGL_NOTICE,
			     "FIFO: System status: collapse=%d num_tx=%d td_collapse=%s queue=%d last=C%u/F%u\n",
			     flex->collapse,
			     flex->num_transmissions,
			     flex->td_collapse >= 0 ?
			       (flex->td_collapse == 5 ? "5" :
			        flex->td_collapse == 6 ? "6" : "7") :
			       "system",
			     q_total,
			     flex->sched_last_cycle, flex->sched_last_frame);
		}

		LOGP(DFLEX, LOGL_NOTICE, "FIFO: Temp group assignments (16 slots):\n");
		for (pol = 0; pol < FLEX_RX_POLARITIES; pol++) {
			for (s = 0; s < FLEX_TEMP_ADDR_SLOTS; s++) {
				if (!flex->rx.temp_addr_map[pol][s].active)
					continue;
				int cnt = flex->rx.temp_addr_map[pol][s].count;
				if (cnt > 0) {
					LOGP(DFLEX, LOGL_NOTICE,
					     "  group=%d members=%d target_frame=%u setup=C%u/F%u:",
					     s, cnt,
					     flex->rx.temp_addr_map[pol][s].target_frame,
					     flex->rx.temp_addr_map[pol][s].setup_cycle,
					     flex->rx.temp_addr_map[pol][s].setup_frame);
					for (m = 0; m < cnt; m++)
						LOGP(DFLEX, LOGL_NOTICE,
						     " %" PRIu64,
						     flex->rx.temp_addr_map[pol][s].capcodes[m]);
					LOGP(DFLEX, LOGL_NOTICE, "\n");
					any = 1;
				}
			}
		}
		if (!any)
			LOGP(DFLEX, LOGL_NOTICE, "  (no active RX assignments)\n");

		/* TX temp group slots */
		any = 0;
		LOGP(DFLEX, LOGL_NOTICE, "FIFO: TX temp group slots (16 slots of each polarity):\n");
		for (pol = 0; pol < FLEX_TX_POLARITIES; pol++) {
			for (s = 0; s < FLEX_TEMP_ADDR_SLOTS; s++) {
				const char *state = "SETUP";

				if (flex->tx_pol[pol].tx_temp[s].state == FLEX_TG_FREE)
					continue;
				if (flex->tx_pol[pol].tx_temp[s].state != FLEX_TG_SETUP)
					state = "DELIVERY";
				LOGP(DFLEX, LOGL_NOTICE,
				     "  slot=%d polarity=%s state=%s frame=%u members=%d:",
				     s, (pol == FLEX_POL_INVERTED) ? "inverted" : "normal", state,
				     flex->tx_pol[pol].tx_temp[s].target_frame,
				     flex->tx_pol[pol].tx_temp[s].count);
				for (m = 0; m < flex->tx_pol[pol].tx_temp[s].count; m++)
					LOGP(DFLEX, LOGL_NOTICE,
					     " %" PRIu64, flex->tx_pol[pol].tx_temp[s].capcodes[m]);
				LOGP(DFLEX, LOGL_NOTICE, "\n");
				any = 1;
			}
		}
		if (!any)
			LOGP(DFLEX, LOGL_NOTICE, "  (no active TX slots)\n");
		return;
	}

	/* === Timezone command: "timezone,0,," or "timezone,<code>,," ===
	 * Dumps the 32-entry timezone conversion table, or shows
	 * the offset for a specific 5-bit zone code (0-31). */
	if (!strcasecmp(capcode_string, "timezone")) {
		int tlen = comma2 - comma1 - 1;
		char tbuf[16];
		memcpy(tbuf, text + comma1 + 1, tlen < (int)sizeof(tbuf) - 1 ? tlen : (int)sizeof(tbuf) - 1);
		tbuf[tlen < (int)sizeof(tbuf) - 1 ? tlen : (int)sizeof(tbuf) - 1] = '\0';

		if (tbuf[0] == '\0' || !strcmp(tbuf, "0") || !strcasecmp(tbuf, "list")) {
			/* Dump full table */
			char fmtbuf[20];
			uint32_t i;
			LOGP(DFLEX, LOGL_NOTICE, "FIFO: Timezone conversion table (32 entries, 5-bit Z4..Z0):\n");
			for (i = 0; i < FLEX_TZ_ENTRIES; i++) {
				if (i == FLEX_TZ_RESERVED) {
					LOGP(DFLEX, LOGL_NOTICE, "  zone=%2u (reserved)\n", i);
				} else {
					LOGP(DFLEX, LOGL_NOTICE, "  zone=%2u %s\n",
					     i, flex_tz_format(flex_tz_table[i], fmtbuf, sizeof(fmtbuf)));
				}
			}
		} else {
			/* Show specific zone code */
			int code = atoi(tbuf);
			if (code < 0 || code >= (int)FLEX_TZ_ENTRIES) {
				LOGP(DFLEX, LOGL_ERROR, "FIFO: timezone code %d out of range (0-31).\n", code);
			} else if (code == (int)FLEX_TZ_RESERVED) {
				LOGP(DFLEX, LOGL_NOTICE, "FIFO: timezone zone=%d (reserved).\n", code);
			} else {
				char fmtbuf[20];
				LOGP(DFLEX, LOGL_NOTICE, "FIFO: timezone zone=%d %s (%+d min)\n",
				     code,
				     flex_tz_format(flex_tz_table[code], fmtbuf, sizeof(fmtbuf)),
				     flex_tz_table[code]);
			}
		}
		return;
	}

	/* === System Message command: "sysmsg,<type>,lsb=<N> method=<m>,<message>" ===
	 * Sends a system message via Operator Messaging Address
	 * (capcode derived from FLEX_ADDR_OPER_MSG_MIN + LSB).
	 *
	 * Follows standard FIFO convention: capcode,type,options,message.
	 * "sysmsg" replaces the capcode field; the type field selects the
	 * message encoding (alpha, numeric, hex, etc.); lsb= in options
	 * selects the operator address sub-type (0-15); method= selects
	 * the transmission method per §3.9.2 Fig. 3.7.2-2.
	 *
	 * LSB values (§3.8.2.4 Table 3.8.2.4-1):
	 *   0 = all pagers    1 = home area    2 = roaming    3 = SSID
	 *   4 = time related  5-13 = reserved  14 = SSIDChange  15 = SysEvent
	 *
	 * Method (§3.9.2, Fig. 3.7.2-2):
	 *   a = BIW101 only — no operator address, vector at end of VF
	 *   b = BIW101 + Operator Messaging Address (default)
	 *   c = Operator Messaging Address only — no BIW101
	 *
	 * Secure (V=000) is rejected per §3.9.2: "all Vector types are
	 * valid except the Secure Vector."
	 *
	 * Examples:
	 *   sysmsg,alpha,,System maintenance at 03:00 UTC
	 *   sysmsg,alpha,lsb=home,Home area update
	 *   sysmsg,alpha,lsb=all method=c,Legacy mode test
	 *   sysmsg,numeric,,31415926
	 *   sysmsg,tone,lsb=ssidchange,
	 *
	 * Note: Tone-Only Addresses cannot be transmitted in frames
	 * used for transmitting System Messages. */
	if (!strcasecmp(capcode_string, "sysmsg")) {
		flex_t *flex = (flex_t *)sender_head;
		int lsb = 0; /* default: all pagers */
		char method = 'b'; /* default: BIW101 + Operator Messaging Address */
		enum flex_msg_type smtype;

		if (!flex) {
			LOGP(DFLEX, LOGL_ERROR, "No transmitter instance for sysmsg command.\n");
			return;
		}

		/* Parse type from the type field (between 1st and 2nd comma) */
		{
			int tlen = comma2 - comma1 - 1;
			char tbuf[32];
			if (tlen <= 0 || tlen >= (int)sizeof(tbuf)) {
				LOGP(DFLEX, LOGL_NOTICE,
				     "FIFO: sysmsg requires type. Format: sysmsg,<type>,lsb=<target>,<message>\n"
				     "  Types: alpha, numeric, special, hex, tone\n"
				     "  lsb: all(0) home(1) roaming(2) ssid(3) time(4) ssidchange(14) sysevent(15)\n");
				return;
			}
			memcpy(tbuf, text + comma1 + 1, tlen);
			tbuf[tlen] = '\0';

			if (!strcasecmp(tbuf, "alpha"))
				smtype = FLEX_MSG_TYPE_ALPHA;
			else if (!strcasecmp(tbuf, "numeric"))
				smtype = FLEX_MSG_TYPE_NUMERIC;
			else if (!strcasecmp(tbuf, "special"))
				smtype = FLEX_MSG_TYPE_SPECIAL_NUM;
			else if (!strcasecmp(tbuf, "hex"))
				smtype = FLEX_MSG_TYPE_HEX;
			else if (!strcasecmp(tbuf, "tone"))
				smtype = FLEX_MSG_TYPE_TONE;
			else if (!strcasecmp(tbuf, "secure")) {
				LOGP(DFLEX, LOGL_NOTICE,
				     "FIFO: sysmsg type=secure rejected — "
				     "Secure vectors not allowed for system messages (§3.9.2).\n");
				return;
			} else {
				LOGP(DFLEX, LOGL_NOTICE,
				     "FIFO: sysmsg invalid type '%s' — "
				     "use alpha, numeric, special, hex, or tone.\n", tbuf);
				return;
			}
		}

		/* Parse lsb= from options field (between 2nd and 3rd comma).
		 * Accepts numeric (0-15) or human-readable names:
		 *   all, home, roaming, ssid, time, ssidchange, sysevent */
		{
			int olen = comma3 - comma2 - 1;
			if (olen > 0) {
				char obuf[64];
				int ol = olen < (int)sizeof(obuf) - 1 ? olen : (int)sizeof(obuf) - 1;
				memcpy(obuf, text + comma2 + 1, ol);
				obuf[ol] = '\0';
				char *lp = strstr(obuf, "lsb=");
				if (lp) {
					char *lv = lp + 4;
					char *le = lv;
					while (*le && *le != ' ') le++;
					char saved = *le;
					*le = '\0';
					if (!strcasecmp(lv, "all"))
						lsb = FLEX_OPER_MSG_ALL_PAGERS;
					else if (!strcasecmp(lv, "home"))
						lsb = FLEX_OPER_MSG_HOME;
					else if (!strcasecmp(lv, "roaming"))
						lsb = FLEX_OPER_MSG_ROAMING;
					else if (!strcasecmp(lv, "ssid"))
						lsb = FLEX_OPER_MSG_SSID;
					else if (!strcasecmp(lv, "time"))
						lsb = FLEX_OPER_MSG_TIME;
					else if (!strcasecmp(lv, "ssidchange"))
						lsb = FLEX_OPER_MSG_SSID_CHANGE;
					else if (!strcasecmp(lv, "sysevent"))
						lsb = FLEX_OPER_MSG_SYS_EVENT;
					else
						lsb = atoi(lv);
					*le = saved;
				}
				/* method= transmission method (a/b/c) */
				char *mp = strstr(obuf, "method=");
				if (mp) {
					char mv = mp[7];
					if (mv == 'a' || mv == 'A')
						method = 'a';
					else if (mv == 'b' || mv == 'B')
						method = 'b';
					else if (mv == 'c' || mv == 'C')
						method = 'c';
					else {
						LOGP(DFLEX, LOGL_NOTICE,
						     "FIFO: sysmsg invalid method='%c'"
						     " — use a, b, or c.\n", mv);
						return;
					}
				}
			}
		}

		if (lsb < 0 || lsb > 15) {
			LOGP(DFLEX, LOGL_NOTICE, "FIFO: sysmsg lsb=%d out of range (0-15).\n", lsb);
			return;
		}

		if (method == 'a' && lsb > 3) {
			LOGP(DFLEX, LOGL_NOTICE,
			     "FIFO: sysmsg method=a only valid for"
			     " lsb=0-3 (audience types), not %d."
			     " Using method=b instead.\n", lsb);
			method = 'b';
		}

		/* Extract message payload (after third comma) */
		if (comma3 + 1 < text_length) {
			message_length = flex_scan_message(text + comma3 + 1,
							   text_length - comma3 - 1,
							   msg_buf, sizeof(msg_buf));
		}

		/* Compute capcode: aw = OPER_MSG_MIN + LSB, cap = aw - OFFSET */
		{
			uint64_t oper_capcode = (uint64_t)(FLEX_ADDR_OPER_MSG_MIN
						- FLEX_SHORT_ADDR_OFFSET
						+ (uint32_t)lsb);
			flex_msg_t *msg;

			msg = flex_msg_create(flex, oper_capcode, smtype,
					      msg_buf, message_length);
			if (msg) {
				msg->speed = 1600;
				msg->modulation_type = FLEX_MOD_2FSK;
				msg->priority = 1;
				msg->numbered_r = 0; /* R=0 per §3.9.2 */
				msg->sysmsg_method = method;
				LOGP(DFLEX, LOGL_INFO,
				     "FIFO: sysmsg enqueued LSB=%d (%s) type=%s method=%c capcode=%" PRIu64 " len=%d R=0\n",
				     lsb, flex_oper_msg_subtype_name((uint32_t)(FLEX_ADDR_OPER_MSG_MIN + lsb)),
				     flex_msg_type_name(smtype),
				     method,
				     oper_capcode, message_length);
			}
		}
		return;
	}

	/* type, options and message */
	memcpy(type_string, text + comma1 + 1, comma2 - comma1 - 1);
	type_string[comma2 - comma1 - 1] = '\0';
	parse_fifo_options(text + comma2 + 1, comma3 - comma2 - 1, &opts);
	if (comma3 + 1 < text_length)
		message_length = flex_scan_message(text + comma3 + 1, text_length - comma3 - 1, msg_buf, sizeof(msg_buf));

	/* "tempgroup:<capcode> <capcode> ..." */
	if (!strncmp(capcode_string, "tempgroup:", 10))
		rc = flex_page_group(capcode_string + 10, type_string, &opts, msg_buf, message_length, why, sizeof(why));
	else
		rc = flex_page(capcode_string, type_string, &opts, msg_buf, message_length, why, sizeof(why));
	if (rc < 0)
		LOGP(DFLEX, LOGL_NOTICE, "FIFO: %s.\n", why);
}

/* Delayed quit: after one-shot TX completes, keep running for
 * a short time so the RX path can finish decoding the last frame
 * (loopback or off-air).  0 = not pending, >0 = quit time. */
double quit_after_time = 0;
#define QUIT_DELAY_SEC	0.25

/* SIGUSR1: dump scheduler queue and next-decision state to stderr.
 * Usage: kill -USR1 $(pidof flex)   or   kill -USR1 <pid> */
static volatile sig_atomic_t dump_scheduler_requested = 0;

static void sigusr1_handler(int sig)
{
	(void)sig;
	dump_scheduler_requested = 1;
}

static void myhandler(void)
{
	flex_t *flex = (flex_t *)sender_head;
	char *line;

	/* SIGUSR1: dump scheduler state on request */
	if (dump_scheduler_requested) {
		dump_scheduler_requested = 0;
		flex_dump_scheduler(flex);
	}

	/* Don't process FIFO lines while ERS is running.
	 * Buffer incoming data but defer processing until ERS completes.
	 * This ensures abs_frame at enqueue time reflects the actual
	 * scheduler position, not a time during ERS when no frames are sent.
	 * Network mode: until the ERS burst is done; otherwise while the
	 * transmitter is in the ERS state. */
	int ers_active = flex && (flex->network_mode ? !flex->sched_ers_done
						     : flex->state == FLEX_STATE_ERS);

	/* Read whatever is available from the FIFO (or the command file) */
	msg_fifo_read(&msg_fifo);

	/* Defer line processing while ERS is active */
	if (ers_active)
		return;

	/* Process up to a batch of complete lines per call.
	 * This prevents bulk FIFO writes from starving TX/RX processing. */
	{
		int lines_processed = 0;

		while (lines_processed < 64 && (line = msg_fifo_line(&msg_fifo))) {
			fifo_process_line(line, (int)strlen(line));
			lines_processed++;
		}
	}

	/* Batch with a command file: once every line was taken and nothing is
	 * left to send, end after two more frames (the frame on the air and one
	 * for a receiver of the same run to finish). */
	{
		sender_t *s;
		int idle = 1;

		for (s = sender_head; s; s = s->next) {
			flex_t *f = (flex_t *)s;

			if (f->tx && (f->msg_list || (!f->network_mode && f->state != FLEX_STATE_IDLE)))
				idle = 0;
		}
		if (msg_fifo_batch_end(&msg_fifo, idle, 2.0 * 1.875))
			quit = 1;
	}

	/* Delayed quit: wait for RX to finish processing */
	if (quit_after_time > 0) {
		double now = get_time();
		if (now >= quit_after_time) {
			quit_after_time = 0;

			/* Frequency sweep: retune and re-enqueue instead of quitting */
			if (oneshot && oneshot_freq_step > 0 &&
			    oneshot_freq_current + oneshot_freq_step <= oneshot_freq_stop + 0.5) {
				flex_t *flex = (flex_t *)sender_head;
				oneshot_freq_current += oneshot_freq_step;
				LOGP(DFLEX, LOGL_NOTICE,
				     "One-shot sweep: retuning to %.4f MHz\n",
				     oneshot_freq_current / 1e6);
#ifdef HAVE_SDR
				if (use_sdr) {
					sdr_set_tx_frequency(oneshot_freq_current);
					sdr_set_rx_frequency(oneshot_freq_current);
				}
#endif
				/* Re-enqueue the message */
				{
					char fifo_line[4096];
					int len;
					const char *type_name = "auto";
					if (msg_type_given)
						type_name = flex_msg_type_name(msg_type);
					len = snprintf(fifo_line, sizeof(fifo_line),
						       "%s,%s,,%s",
						       oneshot_station_id, type_name, message);
					if (len > 0 && len < (int)sizeof(fifo_line))
						fifo_process_line(fifo_line, len);
					if (flex && flex->msg_list && fixed_speed > 0) {
						flex->msg_list->speed = fixed_speed;
						flex->msg_list->modulation_type = fixed_mod_type;
					}
				}
			} else {
				quit = 1;
			}
		}
	}
}


int main(int argc, char *argv[])
{
	int rc, argi;
	const char *station_id = "";
	int i;

	/* FLEX does not use emphasis */
	uses_emphasis = 0;

	/* init mobile interface */
	static char short_desc[64], long_desc[64];
	snprintf(short_desc, sizeof(short_desc),
		 "short capcode (%" PRIu64 "-%" PRIu64 ")",
		 (uint64_t)FLEX_SHORT_ADDR_MIN, (uint64_t)FLEX_SHORT_ADDR_MAX);
	snprintf(long_desc, sizeof(long_desc),
		 "long capcode (%" PRIu64 "-%" PRIu64 ")",
		 (uint64_t)FLEX_LONG_ADDR_MIN, (uint64_t)FLEX_LONG_ADDR_MAX);
	const struct number_lengths number_lengths[] = {
		{ 7, short_desc },
		{ 10, long_desc },
		{ 0, NULL }
	};
	main_mobile_init("0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz", number_lengths, NULL, flex_number_valid, NULL);
	main_mobile_set_no_calls();

	/* handle options / config file */
	add_options();
	rc = options_config_file(argc, argv, "~/.osmocom/analog/flex.conf", handle_options);
	if (rc < 0)
		return 1;	/* a bad config file: nothing started */
	argi = options_command_line(argc, argv, handle_options);
	if (argi <= 0)
		return (argi < 0) ? 1 : 0;	/* a bad option: 1; the help: 0 */

	if (argi < argc)
		station_id = argv[argi];

	if (!num_kanal) {
		printf("No channel is specified, use '-k <frequency>'.\n\n");
		print_help(argv[0]);
		return 0;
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
		goto fail;
	}

	/* TX is default */
	if (!tx && !rx)
		tx = 1;

	/* TX & RX if loopback */
	if (loopback)
		tx = rx = 1;
	/* the SDR opens what is used */
	main_mobile_set_directions(tx, rx);

	/* no TX, no scanning */
	if (!tx && scan_to > scan_from) {
		fprintf(stderr, "You need to enable TX, in order to scan.\n");
		goto fail;
	}

	/* --oneshot conflicts with --network and scan */
	if (oneshot && network_mode) {
		fprintf(stderr, "--oneshot and --network are mutually exclusive.\n");
		goto fail;
	}
	if (oneshot && scan_to > scan_from) {
		fprintf(stderr, "--oneshot and --scan are mutually exclusive.\n");
		goto fail;
	}

	/* scan mode: default to short numeric if user didn't specify -y */
	if (scan_to > scan_from && !msg_type_given)
		msg_type = FLEX_MSG_TYPE_SHORT;

	/* scan mode: imply --network for continuous operation */
	if (scan_to > scan_from)
		network_mode = 1;

	/* STD-43A option validation */
	if (collapse > 0 && !network_mode) {
		fprintf(stderr, "Warning: --collapse is only meaningful in network mode, setting collapse=0.\n");
		collapse = 0;
	}
	if (num_transmissions > 1 && !network_mode) {
		fprintf(stderr, "Warning: --num-transmissions > 1 requires --network, setting to 1.\n");
		num_transmissions = 1;
	}
	if (num_transmissions > 1 && collapse <= 0) {
		fprintf(stderr, "Warning: --num-transmissions > 1 requires --collapse > 0, setting to 1.\n");
		num_transmissions = 1;
	}
	if (td_collapse >= 0 && (td_collapse < 5 || td_collapse > 7)) {
		fprintf(stderr, "Error: --td-collapse must be 5, 6, or 7.\n");
		return -EINVAL;
	}
	if (td_collapse >= 0 && td_collapse <= collapse) {
		fprintf(stderr, "Error: --td-collapse (%d) must be > --collapse (%d).\n",
			td_collapse, collapse);
		return -EINVAL;
	}
	if (roaming_enabled && !biw_ssid1_enabled && !biw_ssid2_enabled) {
		fprintf(stderr, "Warning: --roaming requires --biw-ssid1 and --biw-ssid2 to be useful.\n");
	}
	if (roaming_enabled && !biw_ssid1_enabled) {
		fprintf(stderr, "Warning: --roaming without --biw-ssid1 — SSID1 will not be transmitted.\n");
	}
	if (roaming_enabled && !biw_ssid2_enabled) {
		fprintf(stderr, "Warning: --roaming without --biw-ssid2 — SSID2 will not be transmitted.\n");
	}
	if (biw_datetime_enabled && !biw_sysinfo_enabled && biw_time_mode == 0) {
		fprintf(stderr, "Error: --biw-datetime in standard mode requires --biw-sysinfo (pager needs timezone to set clock).\n");
		return -EINVAL;
	}

	/* the pipe for message send, or the command lines from a file */
	if (msg_fifo_open(&msg_fifo, msg_send_path, msg_send_file) < 0)
		goto fail;

	/* inits */
	fm_init(fast_math);

	/* create transceiver instance */
	for (i = 0; i < num_kanal; i++) {
		double frequency = atof(kanal[i]) * 1e6;
		rc = flex_create(kanal[i], frequency, dsp_device[i], use_sdr, dsp_samplerate, rx_gain, tx_gain, tx, rx, deviation, polarity, msg_type, (scan_to > scan_from) ? "" : message, scan_from, scan_to, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback);
		if (rc < 0) {
			fprintf(stderr, "Failed to create \"Sender\" instance. Quitting!\n");
			goto fail;
		}
		/* Set STD-43A compliance config on the just-created instance.
		 * sender_create() appends to the list, so walk to the tail. */
		{
			sender_t *s;
			flex_t *f;
			for (s = sender_head; s->next; s = s->next)
				;
			f = (flex_t *)s;
			f->network_mode = network_mode;
			f->collapse = collapse;
			f->fixed_speed = fixed_speed;
			f->fixed_mod_type = fixed_mod_type;
			f->fixed_polarity = fixed_polarity;
			f->lpf_enabled = lpf_enabled;
			f->ers_cycles_override = ers_cycles_override;
			f->no_ers = no_ers;
			f->default_polarity = polarity;
			f->default_phase = default_phase;
			f->default_blocking_length = default_blocking_length;
			if (wav_test)
				f->wav_test_mode = 1;
			f->quit_after_tx = oneshot || wav_test;
			f->roaming_active = roaming_enabled;
			f->biw_datetime_enabled = biw_datetime_enabled;
			f->biw_time_offset = biw_time_offset;
			f->biw_retro_time = biw_retro_time;
			f->biw_sysinfo_enabled = biw_sysinfo_enabled;
			f->biw_tz_code = biw_tz_code;
			f->biw_dst = biw_dst;
			f->biw_ext_sec = biw_ext_sec;
			f->biw_time_mode = biw_time_mode;
			f->biw_sysinfo_auto = biw_sysinfo_auto;
			f->biw_ssid1_enabled = biw_ssid1_enabled;
			f->ssid1_local_id = ssid1_local_id;
			f->ssid1_coverage_id = ssid1_coverage_id;
			f->biw_ssid2_enabled = biw_ssid2_enabled;
			f->ssid2_country_code = ssid2_country_code;
			f->ssid2_tmf = ssid2_tmf;
			f->num_transmissions = num_transmissions;
			f->td_collapse = td_collapse;
			f->chan_setup_enabled = chan_setup_enabled;
			f->hack_nonstandard_decoders = hack_nonstandard_decoders;
			f->no_message_numbering = no_message_numbering;
			f->max_message_number = max_message_number;

			/* Parse POCSAG mixing frame slots if specified */
			if (pocsag_mix) {
				rc = flex_scheduler_parse_pocsag_slots(f, pocsag_mix);
				if (rc < 0) {
					fprintf(stderr, "Failed to parse --pocsag-mix '%s'.\n", pocsag_mix);
					goto fail;
				}
			}
		}
		printf("Base station ready, please tune transmitter to %.4f MHz\n", frequency / 1e6);
	}

	/* Start scanning/loopback after all config is applied */
	{
		sender_t *s;
		for (s = sender_head; s; s = s->next)
			flex_scan_or_loopback((flex_t *)s);
	}

	/* One-shot auto-enqueue: if station_id is provided in
	 * "capcode,type,,message" format and we're not in network mode,
	 * parse it as a FIFO line to enqueue the message and trigger
	 * transmission immediately (no interactive console needed). */
	if (station_id[0] && !network_mode && !oneshot) {
		fifo_process_line(station_id, (int)strlen(station_id));
		{
			sender_t *s;
			for (s = sender_head; s; s = s->next) {
				flex_t *f = (flex_t *)s;
				if (f->tx && f->msg_list) {
					flex_trigger_ers(f);
					LOGP(DFLEX, LOGL_INFO,
					     "One-shot: auto-enqueued from CLI, TX triggered.\n");
				}
			}
		}
	}

	/* --oneshot: build message from CLI args and fire immediately */
	if (oneshot) {
		flex_t *flex = (flex_t *)sender_head;
		if (!flex || !flex->tx) {
			fprintf(stderr, "--oneshot requires a transmitter instance.\n");
			goto fail;
		}
		if (!station_id[0]) {
			fprintf(stderr, "--oneshot requires a capcode as positional argument.\n");
			goto fail;
		}
		oneshot_station_id = station_id;
		/* Init sweep frequency from -k if --oneshot-freq not given */
		if (oneshot_freq_start == 0.0)
			oneshot_freq_current = atof(kanal[0]) * 1e6;
		else
			oneshot_freq_current = oneshot_freq_start;
		{
			char fifo_line[4096];
			int len;
			const char *type_name = "auto";
			if (msg_type_given)
				type_name = flex_msg_type_name(msg_type);
			len = snprintf(fifo_line, sizeof(fifo_line),
				       "%s,%s,,%s",
				       station_id, type_name, message);
			if (len > 0 && len < (int)sizeof(fifo_line))
				fifo_process_line(fifo_line, len);
			if (!flex->msg_list) {
				fprintf(stderr, "--oneshot: failed to enqueue message.\n");
				goto fail;
			}
			/* Apply --speed if given */
			if (fixed_speed > 0) {
				flex->msg_list->speed = fixed_speed;
				flex->msg_list->modulation_type = fixed_mod_type;
			}
			LOGP(DFLEX, LOGL_INFO,
			     "One-shot: capcode=%s type=%s speed=%d message=\"%s\"\n",
			     station_id, type_name,
			     flex->msg_list->speed, message);
			if (oneshot_freq_step > 0)
				LOGP(DFLEX, LOGL_INFO,
				     "One-shot sweep: %.4f -> %.4f MHz, step %.0f kHz\n",
				     oneshot_freq_start / 1e6,
				     oneshot_freq_stop / 1e6,
				     oneshot_freq_step / 1e3);
		}
	}

	/* Install SIGUSR1 handler for scheduler dump (persistent, not one-shot).
	 * Usage: kill -USR1 $(pidof flex)  or  kill -USR1 <pid> */
	{
		struct sigaction sa;
		memset(&sa, 0, sizeof(sa));
		sa.sa_handler = sigusr1_handler;
		sigemptyset(&sa.sa_mask);
		sa.sa_flags = SA_RESTART; /* don't interrupt syscalls */
		sigaction(SIGUSR1, &sa, NULL);
	}

	main_mobile_loop("flex", &quit, myhandler, station_id);

fail:
	/* pipe cleanup */
	msg_fifo_close(&msg_fifo);

	/* destroy transceiver instance */
	while (sender_head)
		flex_destroy(sender_head);

	/* exits */
	main_mobile_exit();
	fm_exit();

	options_free();

	return 0;
}
