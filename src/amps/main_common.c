/* AMPS main
 *
 * (C) 2016 by Andreas Eversberg <jolly@eversberg.eu>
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
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <math.h>
#include <sys/types.h>
#include <sys/stat.h>
#include "../libsample/sample.h"
#include "../libmobile/main_mobile.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../liboptions/options.h"
#include "../libfm/fm.h"
#ifdef HAVE_SDR
#include "../libsdr/sdr_config.h"
#endif
#include "amps.h"
#include "dsp.h"
#include "frame.h"
#include "stations.h"
#include "main.h"
#include "control_fifo.h"

/* ============================================================
 * AMPS Control FIFO - Runtime Command Interface
 * ============================================================
 * Named pipe, path set by --control-fifo (default /tmp/amps_control).
 * One command per line, one line per write (the rest of a read is
 * dropped), at most 255 characters. Fields are comma-separated, no
 * spaces; the command name is case-insensitive; extra fields are
 * ignored. <number> is the 10-digit MIN (NPA-NXX-XXXX), digits only.
 * Numbers go through atoi(): a typo reads as 0.
 * Orders: TIA/EIA-553-A Table 3.7.1-1 (PDF p.108-109). Pages below are
 * PDF pages of docs/amps-index (printed page = PDF page - 16).
 * Channel: FVC = forward voice channel (phone on its voice channel),
 * FOCC = forward control channel (phone idle or in call set-up).
 *
 * STANDARD ORDERS (553-A Table 3.7.1-1):
 *   alert,<number>          Alert, Order 1 ORDQ 0, FVC, in a call or
 *                           Waiting for Order: rings; ST = confirmation
 *   abbalert,<number>       Abbreviated Alert, Order 1 ORDQ 1, FVC, in
 *                           a call. 553-A defines it for the idle phone
 *                           on the FOCC only (2.6.2.3 p.59); in a call
 *                           the phone ignores it (2.6.4.4 p.77), the
 *                           base then waits for ST and after the alert
 *                           timeout sends a full Alert
 *   release,<number>        Release, Order 3, FVC, ringing/in a call
 *   reorder,<number>        Reorder, Order 4, FOCC, only in MO set-up
 *                           before the voice channel (2.6.3.8 p.67)
 *   mwi,<number>,<count>[,<type>]
 *                           Message Waiting, Order 5, MSG_TYPE=count
 *                           0-31 (0 = none), ORDQ=type (default 0);
 *                           FOCC when idle, FVC ringing/in a call.
 *                           553-A has ORDQ 0 only: type 1 (SMS) and
 *                           2 (fax) are reserved codes there
 *   stopalert,<number>      Stop Alert, Order 6, FVC, while ringing
 *   audit,<number>          Audit, Order 7, FOCC when idle, FVC
 *                           ringing/in a call; reply = confirmation
 *   digits,<number>         Send Called-Address, Order 8, FVC, in a
 *                           call; answered only within 10 s of a
 *                           flash (2.6.4.4 p.76)
 *   intercept,<number>      Intercept, Order 9, FOCC, only in MO set-up
 *   maintenance,<number>    Maintenance, Order 10, FVC, in a call; the
 *                           phone turns ST on, enters Waiting for Answer
 *   power,<number>,<level>  Change Power, Order 11, ORDQ=level 0-7
 *                           (clamped), FVC, ringing/in a call
 *   retry,<number>,<pos>[,<pos>...][,last]
 *                           Directed Retry, Order 12, ORDQ 0 (1 with
 *                           'last'), FOCC, only in set-up; 1-6 CHANPOS
 *                           1-127 (2.6.3.8 p.66-67)
 *   paramupdate,<number>    Parameter Update, Order 15 ORDQ 0, FVC, in
 *                           a call; COUNTs-p (auth) not tracked here
 *   esn,<number>            Serial Number Request, Order 15 ORDQ 1,
 *                           FVC, in a call; reply carries the ESN
 *   flash,<number>,<text>[,<pi>,<si>]
 *                           Flash With Info, Order 18 ORDQ 0, FVC,
 *                           ringing/in a call; text <= 33 chars, no
 *                           comma; pi 0-2 (else 0), si 0-3 (else 3)
 *   pci,<number>            Protocol Capability Indicator, Order 26
 *                           ORDQ 4, FOCC when idle, FVC in a call
 *   local,<number>,<code>   Local Control, Order 30, MSG_TYPE=code
 *                           0-31, FVC, in a call; vendor-defined
 *
 * EXTENDED FEATURES (built on the orders above):
 *   handoff,<number>[,<channel>]
 *                           Handoff (control message with CHAN, not an
 *                           order code), FVC, in a call; no channel:
 *                           a free voice channel of the same system
 *   rescan,<number>         Directed Retry with CHANPOS worked out from
 *                           the channels in use; same states as retry
 *   silentpage,<number>     Idle phone: page, voice channel,
 *                           Maintenance, Release; logs SUCCESS/FAILED
 *
 * OVERHEAD / SYSTEM PARAMETERS (every control channel, next train):
 *   olc,<mask>              Overload Control (ACT 1000, p.113), 16-bit
 *                           mask, bit i = class i allowed; 0x.. hex,
 *                           leading 0 octal
 *   accattempt,<maxbusy>,<maxsztr>
 *                           Access Attempt (ACT 1010, p.114), 0-15
 *                           each (masked, not clamped)
 *   newacc,<channel>        New Access Channel Set (ACT 0110, p.113),
 *                           0-2047 (clamped)
 *   sdcc,<sdcc1>,<sdcc2>    Supplementary DCC in the control-filler
 *                           (p.117-118), 0-3 each (masked); 0,0 = off
 *   bscap,<0-7>             BSCAP, Access Type Parameters (ACT 1001,
 *                           p.113), masked
 *   bspc,<0-15>             BSPC, same message, masked
 *
 * EXPERIMENTAL (not in 553-A, data from the original code, unverified):
 *   flashcri,<number>,<E1>[,<E2>...]   up to 8 elements of 4 digits
 *   flashtci,<number>,<R1>[,<R2>...]   up to 4 rows of 4 digits
 *   alertcri,<number>,<E1>[,<E2>...]
 *   alerttci,<number>,<R1>[,<R2>...]
 *   Meant as Flash With Info (18) / Alert With Info (17) ORDQ 1 (CRI)
 *   and 2 (TCI). NOTE: the FVC order code sets ORDQ 0 again
 *   (TRANS_CALL_FLASH_INFO, TRANS_CALL_MT_ALERT in amps.c), so today
 *   flashcri/flashtci send a plain Flash With Info (last flash text)
 *   and alertcri/alerttci a plain Alert.
 *
 * TEST ONLY:
 *   flashtest,<s|off>[,<s|off>...]
 *                           --flash-test: delays (0-60 s) of Send
 *                           Called-Address after each next flash, at
 *                           most 32; switches the flash test on
 *   orderburst,<number>,<seconds>
 *                           --flash-test, in a call: audit orders back
 *                           to back, 0 < seconds <= 4: no SAT during
 *                           data (3.4.1.2, PDF p.93), the phone turns
 *                           off after 5 s without SAT (2.6.4.1, PDF
 *                           p.70)
 *   disabledtmf,<number>    Disable DTMF, Order 22 (10110), FVC, in a
 *                           call. 553-A lists it under Subscriber
 *                           Authentication (Table 3.7.1-1 p.109; 2.3.12.2
 *                           p.49); the phone confirms and mutes DTMF up
 *                           to its next called address (2.6.4.4 p.76).
 *                           This base has no authentication; on air a
 *                           Motorola without it ignored the order.
 *
 * Examples:
 *   echo "alert,5551234567" > /tmp/amps_control
 *   echo "power,5551234567,3" > /tmp/amps_control
 *   echo "flash,5551234567,Hello World,0,3" > /tmp/amps_control
 * ============================================================ */
static const char *control_fifo = AMPS_CONTROL_FIFO_DEFAULT;	/* --control-fifo, NULL: none */
static struct stat control_fifo_stat;
static int control_fd = -1;

/* settings */
int num_chan_type = 0;
enum amps_chan_type chan_type[MAX_SENDER] = { CHAN_TYPE_CC_PC_VC };
const char *flip_polarity = "";
int ms_power = 4;
int dtx = 0;
int send_callerid = 0;

/* System parameters broadcast in overhead messages (per TIA/EIA-553-A):
 * dcc      - Digital Color Code (0-3): Identifies control channel, prevents interference from adjacent cells
 * scc      - SAT Color Code (0-2): Supervisory Audio Tone frequency on voice channels (5970/6000/6030 Hz)
 * sid      - System ID (15-bit): Unique identifier for cellular system, phone uses to detect home vs roaming
 * regh     - Registration Home: If 1, home phones must register
 * regr     - Registration Roaming: If 1, roaming phones must register
 * pureg    - Power-Up Registration: If 1, phones send registration immediately after power-on
 * pdreg    - Power-Down Registration: If 1, phones send registration just before power-off
 * locaid   - Location Area ID (0-4095, -1=disabled): Phone re-registers when entering new location area
 * regincr  - Registration Increment (seconds): Timer-based registration interval
 * bis      - Busy/Idle Status: If 1, phone checks B/I bit before TX. Set to 0 (osmocom can't respond fast enough)
 */
int dcc = 0, scc = 0, sid = 0, regh = 1, regr = 1, pureg = 1, pdreg = 1, locaid = -1, regincr = 300, bis = 0;
/* Overhead system-parameter capacity for System Parameter Overhead Word 2
 * (TIA/EIA-553-A 3.7.1.2). N-1 = (paging channels) - 1; CMAX-1 = (access
 * channels) - 1; both 5-bit (0..31). Value -1 means AUTO: count the channels
 * the base was actually started with. An explicit -S n1=/cmax1= overrides. */
int n1 = -1, cmax1 = -1;
/* Remaining System Parameter Overhead global-action words, previously
 * hardcoded in init_sysinfo() to their "no-op" defaults so the encoders never
 * fired. -1 = keep the default (word not broadcast); any other value makes the
 * base broadcast the word. TIA/EIA-553-A 3.7.1.2 Global Action messages. */
int olc_mask = -1;	/* Overload Control: 16-bit allow-mask, bit i = access overload class i permitted (ACT=1000) */
int acc_maxbusy = -1;	/* Access Attempt: max reverse-CC-busy retries, 0..15, applied to PGR+OTHER (ACT=1010) */
int acc_maxsztr = -1;	/* Access Attempt: max seizure-rejection retries, 0..15, applied to PGR+OTHER */
int newacc = -1;	/* New Access Channel Set: new access channel number 0..2047, -1 = not sent (ACT=0110) */

/* Supplementary Digital Color Code (SDCC1/SDCC2), broadcast in the
 * control-filler message. The base advertises the SDCC combination; a mobile
 * that echoes a non-zero combination is SDCC-capable (TIA/EIA-553-A 3.6.3.1,
 * p.80). -1 = keep init_sysinfo default of 0 (feature off); 0..3 each sets the
 * 2-bit field. A non-zero combination enables the SDCC feature. */
int sdcc1 = -1, sdcc2 = -1;

/* Base station air-interface version advertised in the Access Type Parameters
 * global action overhead message (TIA/EIA-553-A, p.19): BSCAP = core analog
 * protocol version (3-bit field), BSPC = advanced protocol capability version
 * (4-bit field). -1 = keep the init_sysinfo defaults (bscap=1, bspc=0);
 * 0..7 sets BSCAP, 0..15 sets BSPC. */
int bscap = -1, bspc = -1;

/* Authentication (TIA/EIA-553-A 2.3.12) is NOT supported by this base (no CAVE
 * engine). AUTH is permanently 0 in the overhead -- see sysinfo.c -- which tells
 * every mobile not to use authentication. There is intentionally no operator
 * switch to turn it on: the decode path in amps.c debug-logs any auth word a
 * mobile sends anyway (see auth.c), but the base never advertises support. */

int tolerant = 0;
int vmac_enable = 0;
double vmac_level_low = 0.95;
double vmac_level_high = 1.01;
int network_timeout = 4;  /* seconds to wait for network PROCEEDING (1-5 per standard) */

static void print_location_area_note(void)
{
	/*      -                                                                             - */
	printf("	Warning: Older phones may not like this and show 'No Service'!\n");
	printf("	Note: This feature was added 1995 to the standard, it might not work.\n");
}

void print_help(const char *arg0)
{
	if (!tacs)
		main_mobile_print_help(arg0, "-p -d -F yes | no [-S sid=<sid>] ");
	else
		main_mobile_print_help(arg0, "-p -d -F yes | no [-S aid=<aid>] ");
	/*      -                                                                             - */
	printf(" -T --channel-type <channel type> | list\n");
	printf("        Give channel type, use 'list' to get a list. (default = '%s')\n", chan_type_short_name(chan_type[0]));
	printf(" -F --flip-polarity no | yes\n");
	printf("        Flip polarity of transmitted FSK signal. If yes, the sound card\n");
	printf("        generates a negative signal rather than a positive one. Be sure that\n");
	printf("        a positive signal causes a positive deviation on your transmitter.\n");
	printf("        If the phone shows 'NoSrv', try the other way.\n");
	printf(" -P --ms-power <power level>\n");
	printf("        Give maximum power level of the mobile station 0..7. (default = '%d')\n", ms_power);
   if (!tacs) {
	printf("        0 = 4 W;     1 = 1.6 W;   2 = 630 mW;  3 = 250 mW;\n");
	printf("	4 = 100 mW;  5 = 40 mW;   6 = 16 mW;   7 = 6.3 mW\n");
	printf("        (Setting this limits the maximum power, but allows further attenuation with VMAC option)\n");
   } else {
	/* tacs, not jtacs: https://www.academia.edu/8265916/Total_Access_Communication_System?email_work_card=view-paper */
	printf("        0 = 2.28 W;  1 = 1.12 W;  2 = 447 mW;  3 = 178 mW;\n");
	printf("	4 = 70.8 mW; 5 = 28.2 mW; 6 = 11.2 mW; 7 = 4.5 mW\n");
   }
	printf(" -V --vmac-levels <low,high> | default\n");
	printf("        Enable Dynamic Power Control (disabled by default).\n");
	printf("        Specify low,high quality levels (e.g. 95,101) or use 'default'.\n");
	printf(" -D --dtx <parameter>\n");
	printf("        Give DTX parameter for Discontinuous Transmission. (default = '%d')\n", dtx);
	printf("        0 = disable DTX;                     1 = reserved;\n");
	printf("	2 = 8 dB attenuation in low state;   3 = transmitter off\n");
	printf(" -I --caller-id 1 | 0\n");
	printf("        If set, the caller ID is sent while ringing the phone. (default = '%d')\n", send_callerid);
	printf("        Note that this does not work as documented in the specs. If the phone\n");
	printf("        does not support caller ID, it will abort connection on receiving\n");
	printf("        caller ID for some unknown reason. Therefore use caller ID only with\n");
	printf("        phones that support it.\n");
    if (!tacs) {
	printf(" -S --sysinfo sid=<System ID> | sid=list\n");
	printf("        Give system ID of cell broadcast\n");
	printf("        If it changes, phone re-registers. Use 'sid=list' to get a full list.\n");
    } else {
	printf(" -S --sysinfo aid=<System ID> | aid=list\n");
	printf("        Give area ID of cell broadcast (default = '%d')\n", sid);
	printf("        If it changes, phone re-registers. Use 'aid=list' to get a full list.\n");
    }
	printf(" -S --sysinfo dcc=<digital color code>\n");
	printf("        Give digital color code 0..3 (default = '%d')\n", dcc);
	printf(" -S --sysinfo scc=<SAT color code>\n");
	printf("        Give supervisor tone color code 0..2 (default = '%d')\n", scc);
	printf(" -S --sysinfo regincr\n");
	printf("        Amount to add to REGID after successful registration (default = '%d')\n", regincr);
	printf("        Since REGID is incremented every second, this value define after how\n");
	printf("        many second the phone waits before it re-registers.\n");
	printf(" -S --sysinfo pureg=0 | pureg=1\n");
	printf("        If 1, phone registers on every power on (default = '%d')\n", pureg);
	print_location_area_note();
	printf(" -S --sysinfo pdreg=0 | pdreg=1\n");
	printf("        If 1, phone de-registers on every power down (default = '%d')\n", pdreg);
	print_location_area_note();
	printf(" -S --sysinfo locaid=<location area ID > | locaid=-1 to disable\n");
	printf("        (default = '%d')\n", locaid);
	printf("        If it changes, phone re-registers.\n");
	print_location_area_note();
	printf(" -S --sysinfo regh=0 | regh=1\n");
	printf("        If 1, phone registers only if System ID matches (default = '%d')\n", regh);
	printf(" -S --sysinfo regr=0 | regr=1\n");
	printf("        If 1, phone registers only if System ID is different (default = '%d')\n", regr);
	printf(" -S --sysinfo bis=0 | bis=1\n");
	printf("        If 0, phone ignores BUSY/IDLE bit on FOCC (default = '%d')\n", bis);
	printf("        If 1, be sure to have a round-trip delay (latency) not more than 5 ms\n");
	printf(" -S --sysinfo n1=<N minus 1>\n");
	printf("        The phone takes the first N dedicated control channels, from 334\n");
	printf("        upward (system B) or 333 downward (system A), as paging channels and\n");
	printf("        scans only those (TIA/EIA-553-A 2.6.1.1.2). So N must reach your\n");
	printf("        control channel: n1=0 means only 334/333. Range 0..31.\n");
	printf("        DEFAULT: 20, all 21 dedicated control channels (as upstream).\n");
	printf(" -S --sysinfo cmax1=<CMAX minus 1>\n");
	printf("        The same for the ACCESS channels the phone originates calls and\n");
	printf("        answers pages on: the first CMAX dedicated control channels.\n");
	printf("        Range 0..31. DEFAULT: 20, all 21 dedicated control channels.\n");
	printf(" -S --sysinfo olc=<16-bit mask>\n");
	printf("        Overload Control (access overload classes): bit i = class i permitted.\n");
	printf("        Default: not broadcast (all classes implicitly allowed). Also settable at\n");
	printf("        runtime via the control FIFO: echo \"olc,0xFF00\" > /tmp/amps_control\n");
	printf(" -S --sysinfo maxbusy=<0-15> | maxsztr=<0-15>\n");
	printf("        Access Attempt retry limits (reverse-CC busy / seizure rejection).\n");
	printf("        Default: not broadcast. Runtime: accattempt,<maxbusy>,<maxsztr> via FIFO.\n");
	printf(" -S --sysinfo newacc=<channel 0-2047>\n");
	printf("        New Access Channel Set: redirect mobiles to a new access channel.\n");
	printf("        Default: not broadcast. Runtime: newacc,<channel> via FIFO.\n");
	printf(" -S --sysinfo sdcc1=<0-3>  sdcc2=<0-3>\n");
	printf("        Supplementary Digital Color Code. A non-zero SDCC1/SDCC2 combination\n");
	printf("        enables the SDCC feature (extends 4 color codes to 64); the mobile\n");
	printf("        echoes it to indicate SDCC capability. Default 0,0 = feature off.\n");
	printf("        Runtime: sdcc,<sdcc1>,<sdcc2> via FIFO.\n");
	printf(" -S --sysinfo bscap=<0-7>  bspc=<0-15>\n");
	printf("        Air-interface version advertised in the access-type overhead\n");
	printf("        (TIA/EIA-553-A p.19): BSCAP = core analog protocol version,\n");
	printf("        BSPC = advanced protocol capability version. Default 1,0.\n");
	printf(" -O --tolerant\n");
	printf("        Be more tolerant when hunting for sync sequence\n");
	printf("    --network-timeout <seconds>\n");
	printf("        Timeout waiting for network PROCEEDING before sending Reorder.\n");
	printf("        Valid range: 1-5 seconds (default = %d). Per TIA/EIA-553-A max is 5s.\n", network_timeout);
	printf("    --flash-test <seconds|off>[,<seconds|off>...]\n");
	printf("        TEST ONLY, kept for testing how future phones take Send\n");
	printf("        Called-Address after a flash (on air). Send Called-Address after the\n");
	printf("        n-th flash the n-th time after its end, or none ('off', and after\n");
	printf("        the list); without it: 1 s after every flash. Events logged with\n");
	printf("        'FLASHTEST'. FIFO: flashtest,<list> (a new list),\n");
	printf("        orderburst,<number>,<seconds> (audit orders back to back).\n");
	printf("    --control-fifo <path> | none\n");
	printf("        The control FIFO (commands below), default '%s'.\n", AMPS_CONTROL_FIFO_DEFAULT);
	printf("        One another running amps reads is left to it: this one runs\n");
	printf("        without a FIFO then. 'none': no FIFO (replays, tests).\n");
	printf("\nDialing Prefixes:\n");
	printf("        You can configure alerting parameters per call by prefixing the number:\n");
	printf("        +%s[PI][SI][Pitch][Cadence]xxxxxxxxxx  (or %s...)\n", mobile_amps_param_prefix, mobile_amps_param_prefix);
	printf("        PI: 0=Allowed(Default), 1=Restricted, 2=NotAvail, 3=Reserved\n");
	printf("        SI: 0=Unscreened, 1=Passed, 2=Failed, 3=Network(Default)\n");
	printf("        Pitch: 0=Medium(Default), 1=High, 2=Low, 3=Reserved\n");
	printf("        Cadence: 00=NoTone, 01=Long(Default), 02=ShortShort, 03=ShortShortLong,\n");
	printf("                 04-06=OtherPatterns, 07-11=PBXPatterns\n");
	printf("    --amps-prefix <prefix>\n");
	printf("        Give prefix for alerting parameters. (default = '%s')\n", mobile_amps_param_prefix);
	/*      -                                                                             - */
	printf("\nAMPS Control FIFO (path: --control-fifo, default %s):\n", AMPS_CONTROL_FIFO_DEFAULT);
	printf("    echo \"<command>,<args>\" > %s   (one command per write)\n", AMPS_CONTROL_FIFO_DEFAULT);
	printf("    Fields comma-separated, no spaces. <number>: the 10-digit MIN.\n");
	printf("    Numbers are read with atoi(): a typo reads as 0. Extra fields ignored.\n");
	printf("    FVC: on the voice channel (ringing / in a call); FOCC: control channel.\n");
	printf("    Order numbers: TIA/EIA-553-A Table 3.7.1-1.\n");
	printf("  Standard orders:\n");
	printf("    alert,<number>        Alert (1): ring again, in a call (FVC)\n");
	printf("    abbalert,<number>     Abbreviated Alert (1, ORDQ 1), in a call. 553-A has\n");
	printf("                          it for idle phones only: phones ignore it in a call,\n");
	printf("                          then the base sends a full Alert (rings)\n");
	printf("    release,<number>      Release (3): end the call, ringing or in a call\n");
	printf("    reorder,<number>      Reorder (4): fast busy, FOCC, MO set-up only\n");
	printf("    intercept,<number>    Intercept (9): intercept tone, FOCC, MO set-up only\n");
	printf("    mwi,<number>,<count>[,<type>]\n");
	printf("                          Message Waiting (5): count 0-31 (0 = none), FOCC\n");
	printf("                          when idle, FVC ringing/in a call. type = ORDQ:\n");
	printf("                          0 voice (default); 1 SMS, 2 fax are not in 553-A\n");
	printf("    stopalert,<number>    Stop Alert (6): stop ringing, keep the channel\n");
	printf("    audit,<number>        Audit (7): phone confirms; FOCC idle, FVC in call\n");
	printf("    digits,<number>       Send Called-Address (8), in a call: the phone sends\n");
	printf("                          the digits only within 10 s after a flash\n");
	printf("    maintenance,<number>  Maintenance (10), in a call: phone turns ST on and\n");
	printf("                          waits for answer as if alerted, no ring\n");
	printf("    power,<number>,<level>\n");
	printf("                          Change Power (11): level 0 (max) - 7 (min),\n");
	printf("                          clamped, FVC ringing/in a call\n");
	printf("    retry,<number>,<pos>[,<pos>...][,last]\n");
	printf("                          Directed Retry (12), FOCC, during set-up: 1-6\n");
	printf("                          CHANPOS 1-127; 'last' = last try (ORDQ 1)\n");
	printf("    paramupdate,<number>  Parameter Update (15, ORDQ 0), in a call; COUNTs-p\n");
	printf("                          is an auth parameter, not tracked by this base\n");
	printf("    esn,<number>          Serial Number Request (15, ORDQ 1), in a call: the\n");
	printf("                          phone answers with its ESN (logged)\n");
	printf("    flash,<number>,<text>[,<pi>,<si>]\n");
	printf("                          Flash With Info (18): text up to 33 characters,\n");
	printf("                          no comma; ringing/in a call. PI 0 Allowed\n");
	printf("                          (default), 1 Restricted, 2 NotAvail; SI 0\n");
	printf("                          Unscreened, 1 Passed, 2 Failed, 3 Network (dflt)\n");
	printf("    pci,<number>          Protocol Capability Indicator (26, ORDQ 4): FOCC\n");
	printf("                          when idle, FVC in a call; reply MSPC/MSCAP logged.\n");
	printf("                          Most phones tested do not reply\n");
	printf("    local,<number>,<code> Local Control (30): code 0-31, vendor-defined,\n");
	printf("                          in a call\n");
	printf("  Extended features:\n");
	printf("    handoff,<number>[,<channel>]\n");
	printf("                          Hand the call to another voice channel of this\n");
	printf("                          base (none given: a free one of the same system)\n");
	printf("    rescan,<number>       Directed Retry with CHANPOS from the channels in\n");
	printf("                          use, during set-up (as retry)\n");
	printf("    silentpage,<number>   Idle phone: page, voice channel, Maintenance,\n");
	printf("                          Release, no ring; logs SUCCESS or FAILED\n");
	printf("  Overhead system parameters (all control channels, next overhead train):\n");
	printf("    olc,<mask>            Overload Control: bit i = access class i allowed,\n");
	printf("                          16 bits; 0x.. hex, leading 0 octal. olc,0xFFFF:\n");
	printf("                          all; olc,0x00FF: bar classes 8-15\n");
	printf("    accattempt,<maxbusy>,<maxsztr>\n");
	printf("                          Access Attempt retry limits, 0-15 each\n");
	printf("    newacc,<channel>      New Access Channel Set: access channel 0-2047\n");
	printf("    sdcc,<sdcc1>,<sdcc2>  Supplementary DCC, 0-3 each (0,0 = SDCC off)\n");
	printf("    bscap,<0-7>           BSCAP (core analog protocol version)\n");
	printf("    bspc,<0-15>           BSPC (advanced protocol capability version)\n");
	printf("                          (accattempt, sdcc, bscap, bspc: higher values wrap)\n");
	/* CRI/TCI commands are experimental - value mapping is unknown.
	 * Data structures were provided by Andreas Eversberg but no documentation
	 * reference is available to verify how mobile stations interpret the BCD values.
	 *
	 * TESTING NOTE: Phones tested confirm the order (send Order Confirmation)
	 * but do not display anything. Some show a generic "Call Waiting" message
	 * as if it were a normal Flash With Info with no actual data displayed.
	 * (By the code: the FVC order states set ORDQ 0 again, so these send a
	 * plain Flash With Info / Alert; see the header comment of this file.)
	 */
	printf("  Experimental (not in TIA/EIA-553-A, value mapping unknown):\n");
	printf("    flashcri,<number>,<E1>[,<E2>...]   up to 8 elements of 4 digits\n");
	printf("    flashtci,<number>,<R1>[,<R2>...]   up to 4 rows of 4 digits\n");
	printf("    alertcri,<number>,<E1>[,<E2>...]\n");
	printf("    alerttci,<number>,<R1>[,<R2>...]\n");
	printf("                          Meant as Flash/Alert With Info, ORDQ 1 (CRI) or 2\n");
	printf("                          (TCI); they go out as a plain Flash With Info /\n");
	printf("                          Alert today (ORDQ set to 0 on sending)\n");
	printf("  TEST ONLY (for testing phones, not for service):\n");
	printf("    flashtest,<s|off>[,<s|off>...]\n");
	printf("                          --flash-test: a new list of Send Called-Address\n");
	printf("                          delays (0-60 s) after the next flashes, at most\n");
	printf("                          32; also switches the flash test on\n");
	printf("    orderburst,<number>,<seconds>\n");
	printf("                          --flash-test, in a call: audit orders back to back\n");
	printf("                          for 0 < seconds <= 4 (no SAT during data, the\n");
	printf("                          phone turns off after 5 s without SAT); sent\n");
	printf("                          also while the phone's ST is on (a flash)\n");
	printf("    disabledtmf,<number>  Disable DTMF (22), in a call. 553-A puts it with\n");
	printf("                          subscriber authentication, which this base lacks;\n");
	printf("                          on air a phone without it ignored the order\n");
	main_mobile_print_station_id();
	main_mobile_print_hotkeys();
}

/* Named overrides for a runtime overhead change. Each field <0 is left
 * unchanged; a value >=0 is applied (and masked to its field width). Build one
 * with OVERHEAD_OVERRIDE_NONE and set only the field(s) you are changing, so a
 * new field never has to be threaded through a long positional argument list. */
struct overhead_override {
	int olc16;	/* 16-bit overload-class mask */
	int maxbusy;	/* access-attempt max busy */
	int maxsztr;	/* access-attempt max seize-tries */
	int newacc;	/* new access channel set */
	int sdcc1;	/* supplementary digital color code 1 (0-3) */
	int sdcc2;	/* supplementary digital color code 2 (0-3) */
	int bscap;	/* base station core analog protocol version (0-7) */
	int bspc;	/* base station advanced protocol capability version (0-15) */
};
#define OVERHEAD_OVERRIDE_NONE { -1, -1, -1, -1, -1, -1, -1, -1 }

/* Apply an overhead system-parameter change to EVERY control channel at
 * runtime. The overhead train is rebuilt from each channel's si on every pass
 * (prepare_sysinfo is called per-train in frame.c), so updating si here makes
 * the change take effect on the next overhead train automatically. 'which'
 * selects the word for the log line; each override field <0 is left unchanged.
 * Returns channels updated. */
static int apply_overhead_runtime(const char *which, const struct overhead_override *ov)
{
	sender_t *sender;
	int updated = 0;

	for (sender = sender_head; sender; sender = sender->next) {
		amps_t *a = (amps_t *)sender;
		/* only channels that carry the control/overhead function */
		if (a->chan_type != CHAN_TYPE_CC
		 && a->chan_type != CHAN_TYPE_CC_PC
		 && a->chan_type != CHAN_TYPE_CC_PC_VC)
			continue;
		if (ov->olc16 >= 0) {
			int b;
			for (b = 0; b < 16; b++)
				a->si.overload.olc[b] = (ov->olc16 >> b) & 1;
		}
		if (ov->maxbusy >= 0) {
			a->si.acc_attempt.maxbusy_pgr = ov->maxbusy;
			a->si.acc_attempt.maxbusy_other = ov->maxbusy;
		}
		if (ov->maxsztr >= 0) {
			a->si.acc_attempt.maxsztr_pgr = ov->maxsztr;
			a->si.acc_attempt.maxsztr_other = ov->maxsztr;
		}
		if (ov->newacc >= 0)
			a->si.new_acc.newacc = ov->newacc;
		if (ov->sdcc1 >= 0)
			a->si.filler.sdcc1 = ov->sdcc1 & 3;
		if (ov->sdcc2 >= 0)
			a->si.filler.sdcc2 = ov->sdcc2 & 3;
		if (ov->bscap >= 0)
			a->si.acc_type.bscap = ov->bscap & 7;
		if (ov->bspc >= 0)
			a->si.acc_type.bspc = ov->bspc & 15;
		updated++;
	}
	LOGP(DAMPS, LOGL_NOTICE, "Overhead runtime update (%s) applied to %d control channel(s); takes effect next overhead train\n",
		which, updated);
	return updated;
}

static void amps_myhandler(void)
{
	static char buffer[256];
	static int pos = 0;
	int rc, i, space;
	char *p, *cmd, *number, *message, *pi_str, *si_str;
	int pi = 0, si = 3;  /* defaults: Allowed, Network-provided */

	if (control_fd < 0)
		return;

	space = sizeof(buffer) - pos;
	rc = read(control_fd, buffer + pos, space);
	if (rc > 0) {
		pos += rc;
		if (pos == space) {
			fprintf(stderr, "Control buffer overflow!\n");
			pos = 0;
		}
		/* check for end of line */
		for (i = 0; i < pos; i++) {
			if (buffer[i] == '\r' || buffer[i] == '\n')
				break;
		}
		/* process command */
		if (i < pos) {
			buffer[i] = '\0';
			pos = 0;

			p = buffer;
			cmd = strsep(&p, ",");
			if (!cmd) {
				fprintf(stderr, "Empty command\n");
				return;
			}

			if (strcasecmp(cmd, "flash") == 0) {
				/* Parse: flash,number,message[,pi,si] */
				number = strsep(&p, ",");
				message = strsep(&p, ",");
				if (!number || !message) {
					fprintf(stderr, "Usage: flash,<number>,<message>[,<pi>,<si>]\n");
					return;
				}
				/* optional PI and SI */
				pi_str = strsep(&p, ",");
				si_str = strsep(&p, ",");
				if (pi_str && pi_str[0])
					pi = atoi(pi_str);
				if (si_str && si_str[0])
					si = atoi(si_str);
				/* clamp values */
				if (pi < 0 || pi > 2) pi = 0;
				if (si < 0 || si > 3) si = 3;

				rc = amps_flash_with_info(number, message, pi, si);
				if (rc < 0)
					fprintf(stderr, "Flash With Info failed: %d\n", rc);
			} else if (strcasecmp(cmd, "pci") == 0) {
				/* Parse: pci,number */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: pci,<number>\n");
					return;
				}
				rc = amps_pci_query(number);
				if (rc < 0)
					fprintf(stderr, "PCI query failed: %d\n", rc);
			} else if (strcasecmp(cmd, "audit") == 0) {
				/* Parse: audit,number */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: audit,<number>\n");
					return;
				}
				rc = amps_audit_order(number);
				if (rc < 0)
					fprintf(stderr, "Audit order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "paramupdate") == 0) {
				/* Parse: paramupdate,number
				 * Send Parameter Update Order (Order 15, ORDQ=0) on the FVC.
				 * Mobile increments COUNTs-p (auth parameter); decode/log
				 * scaffold only -- this base does not track or compare it. */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: paramupdate,<number>\n");
					return;
				}
				rc = amps_param_update(number);
				if (rc < 0)
					fprintf(stderr, "Parameter Update order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "alert") == 0) {
				/* Parse: alert,number
				 * Send Alert Order (Order 1, ORDQ=0) to ring the mobile station
				 * Requirements: 3.1, 3.2, 3.4, 3.6
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: alert,<number>\n");
					return;
				}
				rc = amps_alert_order(number);
				if (rc < 0)
					fprintf(stderr, "Alert order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "release") == 0) {
				/* Parse: release,number
				 * Send Release Order (Order 3) to terminate the call
				 * Requirements: 4.3, 4.5
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: release,<number>\n");
					return;
				}
				rc = amps_release_order(number);
				if (rc < 0)
					fprintf(stderr, "Release order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "power") == 0) {
				/* Parse: power,number,level
				 * Send Change Power Order (Order 11) to adjust mobile TX power
				 * level: 0-7 (0=max power, 7=min power)
				 * Requirements: 12.3, 12.4, 12.5
				 */
				char *level_str;
				int level;
				number = strsep(&p, ",");
				level_str = strsep(&p, ",");
				if (!number || !level_str) {
					fprintf(stderr, "Usage: power,<number>,<level>\n");
					fprintf(stderr, "  level: 0-7 (0=max power, 7=min power)\n");
					return;
				}
				level = atoi(level_str);
				/* Clamp to valid range (Requirement 12.4) */
				if (level < 0) level = 0;
				if (level > 7) level = 7;
				rc = amps_change_power_order(number, level);
				if (rc < 0)
					fprintf(stderr, "Change Power order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "abbalert") == 0) {
				/* Parse: abbalert,number
				 * Send Abbreviated Alert Order (Order 1, ORDQ=1) for feature reminder tones
				 * Requirements: 3.5
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: abbalert,<number>\n");
					return;
				}
				rc = amps_abbreviated_alert(number);
				if (rc < 0)
					fprintf(stderr, "Abbreviated Alert order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "reorder") == 0) {
				/* Parse: reorder,number
				 * Send Reorder Order (Order 4, ORDQ=0) - fast busy tone
				 * Requirements: 5.1, 5.2, 5.3
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: reorder,<number>\n");
					return;
				}
				rc = amps_reorder(number);
				if (rc < 0)
					fprintf(stderr, "Reorder order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "mwi") == 0) {
				/* Parse: mwi,number,count[,type]
				 * Send Message Waiting Order (Order 5) - voicemail indicator
				 * count: 0-31 (31 = unknown count)
				 * type: 0=voice (default), 1=SMS, 2=fax
				 * Requirements: 6.1, 6.2, 6.3, 6.4, 6.5
				 */
				char *count_str, *type_str;
				int count, type = 0;
				number = strsep(&p, ",");
				count_str = strsep(&p, ",");
				type_str = strsep(&p, ",");
				if (!number || !count_str) {
					fprintf(stderr, "Usage: mwi,<number>,<count>[,<type>]\n");
					fprintf(stderr, "  count: 0-31 (31 = unknown count)\n");
					fprintf(stderr, "  type: 0=voice (default), 1=SMS, 2=fax\n");
					return;
				}
				count = atoi(count_str);
				if (type_str && type_str[0])
					type = atoi(type_str);
				rc = amps_mwi(number, count, type);
				if (rc < 0)
					fprintf(stderr, "Message Waiting order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "stopalert") == 0) {
				/* Parse: stopalert,number
				 * Send Stop Alert Order (Order 6, ORDQ=0) - stop ringing
				 * Requirements: 7.1, 7.2, 7.3, 7.4, 7.5
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: stopalert,<number>\n");
					return;
				}
				rc = amps_stopalert(number);
				if (rc < 0)
					fprintf(stderr, "Stop Alert order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "intercept") == 0) {
				/* Parse: intercept,number
				 * Send Intercept Order (Order 9, ORDQ=0) - number cannot be completed
				 * Mobile plays intercept tone (alternating high-low)
				 * This is a MANDATORY order - all AMPS phones must support it
				 * Requirements: 10.1, 10.2, 10.3
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: intercept,<number>\n");
					return;
				}
				rc = amps_intercept(number);
				if (rc < 0)
					fprintf(stderr, "Intercept order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "flashtest") == 0) {
				/* TEST ONLY: flashtest,<list> - a new --flash-test list */
				if (!p || !p[0] || amps_flash_test_set(p) < 0)
					fprintf(stderr, "Usage: flashtest,<seconds|off>[,<seconds|off>...]\n");
			} else if (strcasecmp(cmd, "orderburst") == 0) {
				/* TEST ONLY: orderburst,<number>,<seconds> - audit orders back to back */
				number = strsep(&p, ",");
				if (!number || !p || amps_flash_test_burst(number, atof(p)) < 0)
					fprintf(stderr, "Usage: orderburst,<number>,<seconds> (with --flash-test, in a call)\n");
			} else if (strcasecmp(cmd, "digits") == 0) {
				/* Parse: digits,number
				 * Send Called-Address Request (Order 8, ORDQ=0)
				 * Requests mobile to send dialed digits
				 * Requirements: 9.1, 9.2, 9.3
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: digits,<number>\n");
					return;
				}
				rc = amps_send_called_address(number);
				if (rc < 0)
					fprintf(stderr, "Send Called-Address order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "maintenance") == 0) {
				/* Parse: maintenance,number
				 * Send Maintenance Order (Order 10, ORDQ=0)
				 * Silent test - mobile confirms with ST but doesn't ring
				 * Requirements: 11.1, 11.2, 11.3, 11.4
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: maintenance,<number>\n");
					return;
				}
				rc = amps_maintenance(number);
				if (rc < 0)
					fprintf(stderr, "Maintenance order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "silentpage") == 0) {
				/* Parse: silentpage,number
				 * Silent Page - page mobile and send Maintenance instead of Alert
				 * This tests the mobile's RF path without ringing the phone.
				 * Flow: Page -> Assign Channel -> Maintenance -> Release
				 * Per TIA/EIA-553-A: Maintenance can only be sent on FVC,
				 * so we must establish a call first.
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: silentpage,<number>\n");
					return;
				}
				rc = amps_silent_page(number);
				if (rc < 0)
					fprintf(stderr, "Silent Page failed: %d\n", rc);
			} else if (strcasecmp(cmd, "flashcri") == 0) {
				/* Parse: flashcri,number,cri_data
				 * Send Flash With CRI (Order 18, ORDQ=1) - Charging Rate Indication
				 * cri_data: "E1,E2,E3,..." (up to 8 elements, 4 digits each)
				 * Example: flashcri,0570000000,0025,0100
				 *
				 * WARNING: EXPERIMENTAL - CRI is NOT defined in TIA/EIA-553-A.
				 * Data structures from Andreas Eversberg, value mapping unknown.
				 */
				char *cri_data;
				number = strsep(&p, ",");
				cri_data = p;  /* Rest of string is CRI data */
				if (!number || !cri_data || !cri_data[0]) {
					fprintf(stderr, "Usage: flashcri,<number>,<cri_data>\n");
					fprintf(stderr, "  cri_data: E1,E2,E3,... (up to 8 elements, 4 digits each)\n");
					fprintf(stderr, "  Example: flashcri,0570000000,0025,0100\n");
					return;
				}
				rc = amps_flash_with_cri(number, cri_data);
				if (rc < 0)
					fprintf(stderr, "Flash With CRI failed: %d\n", rc);
			} else if (strcasecmp(cmd, "flashtci") == 0) {
				/* Parse: flashtci,number,tci_data
				 * Send Flash With TCI (Order 18, ORDQ=2) - Total Charging Information
				 * tci_data: "R1,R2,R3,R4" (up to 4 rows, 4 digits each)
				 * Example: flashtci,0570000000,0123,4567
				 *
				 * WARNING: EXPERIMENTAL - TCI is NOT defined in TIA/EIA-553-A.
				 * Data structures from Andreas Eversberg, value mapping unknown.
				 */
				char *tci_data;
				number = strsep(&p, ",");
				tci_data = p;  /* Rest of string is TCI data */
				if (!number || !tci_data || !tci_data[0]) {
					fprintf(stderr, "Usage: flashtci,<number>,<tci_data>\n");
					fprintf(stderr, "  tci_data: R1,R2,R3,R4 (up to 4 rows, 4 digits each)\n");
					fprintf(stderr, "  Example: flashtci,0570000000,0123,4567\n");
					return;
				}
				rc = amps_flash_with_tci(number, tci_data);
				if (rc < 0)
					fprintf(stderr, "Flash With TCI failed: %d\n", rc);
			} else if (strcasecmp(cmd, "alertcri") == 0) {
				/* Parse: alertcri,number,cri_data
				 * Send Alert With CRI (Order 17, ORDQ=1) - Alert with Charging Rate
				 * cri_data: "E1,E2,E3,..." (up to 8 elements, 4 digits each)
				 * Example: alertcri,0570000000,0025,0100
				 *
				 * WARNING: EXPERIMENTAL - CRI is NOT defined in TIA/EIA-553-A.
				 * Data structures from Andreas Eversberg, value mapping unknown.
				 */
				char *cri_data;
				number = strsep(&p, ",");
				cri_data = p;  /* Rest of string is CRI data */
				if (!number || !cri_data || !cri_data[0]) {
					fprintf(stderr, "Usage: alertcri,<number>,<cri_data>\n");
					fprintf(stderr, "  cri_data: E1,E2,E3,... (up to 8 elements, 4 digits each)\n");
					fprintf(stderr, "  Example: alertcri,0570000000,0025,0100\n");
					return;
				}
				rc = amps_alert_with_cri(number, cri_data);
				if (rc < 0)
					fprintf(stderr, "Alert With CRI failed: %d\n", rc);
			} else if (strcasecmp(cmd, "alerttci") == 0) {
				/* Parse: alerttci,number,tci_data
				 * Send Alert With TCI (Order 17, ORDQ=2) - Alert with Total Charges
				 * tci_data: "R1,R2,R3,R4" (up to 4 rows, 4 digits each)
				 * Example: alerttci,0570000000,0123,4567
				 *
				 * WARNING: EXPERIMENTAL - TCI is NOT defined in TIA/EIA-553-A.
				 * Data structures from Andreas Eversberg, value mapping unknown.
				 */
				char *tci_data;
				number = strsep(&p, ",");
				tci_data = p;  /* Rest of string is TCI data */
				if (!number || !tci_data || !tci_data[0]) {
					fprintf(stderr, "Usage: alerttci,<number>,<tci_data>\n");
					fprintf(stderr, "  tci_data: R1,R2,R3,R4 (up to 4 rows, 4 digits each)\n");
					fprintf(stderr, "  Example: alerttci,0570000000,0123,4567\n");
					return;
				}
				rc = amps_alert_with_tci(number, tci_data);
				if (rc < 0)
					fprintf(stderr, "Alert With TCI failed: %d\n", rc);
			} else if (strcasecmp(cmd, "esn") == 0) {
				/* Parse: esn,number
				 * Send Serial Number Request (Order 15, ORDQ=0)
				 * Requests mobile to send its ESN for verification
				 * Requirements: 15.1, 15.2, 15.3, 15.4
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: esn,<number>\n");
					return;
				}
				rc = amps_serial_number_request(number);
				if (rc < 0)
					fprintf(stderr, "Serial Number Request failed: %d\n", rc);
			} else if (strcasecmp(cmd, "disabledtmf") == 0) {
				/* Parse: disabledtmf,number
				 * Send Disable DTMF Order (Order 22, ORDQ=0)
				 * Mutes mobile's DTMF tone generator until Called-Address sent
				 *
				 * Per TIA/EIA-553-A Section 2.6.4.4:
				 * - Mobile confirms with digital Order Confirmation
				 * - DTMF stays disabled until Called-Address Message transmitted
				 * - No explicit "Enable DTMF" order - re-enable is automatic
				 *
				 * Typical workflow:
				 * 1. Send disabledtmf -> Mobile mutes DTMF
				 * 2. User dials digits (no tones heard by far-end)
				 * 3. Send digits (Order 8) -> Mobile sends Called-Address
				 * 4. DTMF auto-enables after Called-Address transmission
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: disabledtmf,<number>\n");
					return;
				}
				rc = amps_disable_dtmf(number);
				if (rc < 0)
					fprintf(stderr, "Disable DTMF order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "local") == 0) {
				/* Parse: local,number,code
				 * Send Local Control Order (Order 30, ORDQ=0)
				 * Vendor-specific local control action
				 * code: 0-31 (manufacturer-defined)
				 * Requirements: 19.1, 19.2, 19.3, 19.4
				 *
				 * WARNING: This is highly vendor-specific. The meaning of each
				 * code depends on the mobile station manufacturer.
				 */
				char *code_str;
				int code;
				number = strsep(&p, ",");
				code_str = strsep(&p, ",");
				if (!number || !code_str) {
					fprintf(stderr, "Usage: local,<number>,<code>\n");
					fprintf(stderr, "  code: 0-31 (vendor-specific)\n");
					return;
				}
				code = atoi(code_str);
				rc = amps_local_control(number, code);
				if (rc < 0)
					fprintf(stderr, "Local Control order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "handoff") == 0) {
				/* Parse: handoff,number[,channel]
				 * Send Handoff message on FVC
				 * Transfers active call to different voice channel
				 *
				 * Per TIA/EIA-553-A Section 2.6.4.4:
				 * - Mobile sends 50ms ST to confirm
				 * - Mobile tunes to new channel
				 * - Call continues on new channel
				 *
				 * If channel is omitted, auto-selects a free VC in same system
				 *
				 * Example: handoff,5203495579        (auto-select)
				 * Example: handoff,5203495579,335   (specific channel)
				 */
				char *chan_str;
				int channel = 0;  /* 0 = auto-select */
				
				number = strsep(&p, ",");
				chan_str = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: handoff,<number>[,<channel>]\n");
					fprintf(stderr, "  channel: Target voice channel (optional, auto-selects if omitted)\n");
					return;
				}
				if (chan_str && chan_str[0])
					channel = atoi(chan_str);
				rc = amps_handoff(number, channel);
				if (rc < 0)
					fprintf(stderr, "Handoff failed: %d\n", rc);
			} else if (strcasecmp(cmd, "retry") == 0) {
				/* Parse: retry,number,chan1[,chan2,chan3,chan4,chan5,chan6][,last]
				 * Send Directed Retry Order (Order 12) on FOCC
				 * Redirects mobile to try access on different control channels
				 * chan1-chan6: Channel positions (1-127, up to 6 channels)
				 * last: Optional "last" keyword to indicate last try (ORDQ=1)
				 *
				 * Per TIA/EIA-553-A Section 3.7.1.1:
				 * - ORDQ=0: Not last try (mobile should try again if this fails)
				 * - ORDQ=1: Last try (mobile should give up if this fails)
				 *
				 * Example: retry,5203495579,10,20,30
				 * Example: retry,5203495579,10,20,30,last
				 */
				char *chan_str;
				int channels[6];
				int num_channels = 0;
				int last_try = 0;
				
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: retry,<number>,<chan1>[,<chan2>,...][,last]\n");
					fprintf(stderr, "  chan1-chan6: Channel positions (1-127)\n");
					fprintf(stderr, "  last: Optional - indicates last try (ORDQ=1)\n");
					return;
				}
				
				/* Parse channel positions */
				while ((chan_str = strsep(&p, ",")) != NULL && num_channels < 6) {
					if (strcasecmp(chan_str, "last") == 0) {
						last_try = 1;
						break;
					}
					int chan = atoi(chan_str);
					if (chan < 1 || chan > 127) {
						fprintf(stderr, "Invalid channel position %d (must be 1-127)\n", chan);
						return;
					}
					channels[num_channels++] = chan;
				}
				
				/* Check for "last" keyword after channels */
				if (chan_str && strcasecmp(chan_str, "last") == 0) {
					last_try = 1;
				}
				
				if (num_channels < 1) {
					fprintf(stderr, "Usage: retry,<number>,<chan1>[,<chan2>,...][,last]\n");
					fprintf(stderr, "  At least one channel position required\n");
					return;
				}
				
				rc = amps_directed_retry(number, channels, num_channels, last_try);
				if (rc < 0)
					fprintf(stderr, "Directed Retry order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "rescan") == 0) {
				/* Parse: rescan,number
				 * Send Directed Retry with automatic CHANPOS calculation
				 * Determines current system (A/B), calculates valid control
				 * channel positions, and sends Directed Retry.
				 *
				 * This is a convenience command that handles the CHANPOS
				 * calculation automatically based on the current control
				 * channel and serving-system status.
				 */
				number = strsep(&p, ",");
				if (!number) {
					fprintf(stderr, "Usage: rescan,<number>\n");
					return;
				}
				rc = amps_rescan(number);
				if (rc < 0)
					fprintf(stderr, "Rescan order failed: %d\n", rc);
			} else if (strcasecmp(cmd, "olc") == 0) {
				/* Overload Control: olc,<16-bit allow-mask>
				 * bit i = access overload class i permitted (1) or barred (0).
				 * e.g. olc,0xFFFF = all classes allowed; olc,0x00FF = bar classes 8..15.
				 * Takes effect on the next overhead train on every control channel. */
				char *mask_str = strsep(&p, ",");
				if (!mask_str) {
					fprintf(stderr, "Usage: olc,<16-bit mask>  (e.g. olc,0xFF00 to bar classes 0-7)\n");
					return;
				}
				int mask = (int)strtol(mask_str, NULL, 0) & 0xffff;
				struct overhead_override ov = OVERHEAD_OVERRIDE_NONE;
				ov.olc16 = mask;
				apply_overhead_runtime("overload control", &ov);
				fprintf(stderr, "Overload Control set to 0x%04x\n", mask);
			} else if (strcasecmp(cmd, "accattempt") == 0) {
				/* Access Attempt params: accattempt,<maxbusy>,<maxsztr>  (each 0..15) */
				char *mb = strsep(&p, ",");
				char *ms = strsep(&p, ",");
				if (!mb || !ms) {
					fprintf(stderr, "Usage: accattempt,<maxbusy 0-15>,<maxsztr 0-15>\n");
					return;
				}
				int mbv = atoi(mb) & 0xf, msv = atoi(ms) & 0xf;
				struct overhead_override ov = OVERHEAD_OVERRIDE_NONE;
				ov.maxbusy = mbv;
				ov.maxsztr = msv;
				apply_overhead_runtime("access attempt", &ov);
				fprintf(stderr, "Access Attempt set: MAXBUSY=%d MAXSZTR=%d\n", mbv, msv);
			} else if (strcasecmp(cmd, "newacc") == 0) {
				/* New Access Channel Set: newacc,<channel 0..2047> */
				char *ch = strsep(&p, ",");
				if (!ch) {
					fprintf(stderr, "Usage: newacc,<access channel 0-2047>\n");
					return;
				}
				int nv = atoi(ch);
				if (nv < 0) nv = 0;
				if (nv > 2047) nv = 2047;
				struct overhead_override ov = OVERHEAD_OVERRIDE_NONE;
				ov.newacc = nv;
				apply_overhead_runtime("new access channel set", &ov);
				fprintf(stderr, "New Access Channel Set to %d\n", nv);
			} else if (strcasecmp(cmd, "sdcc") == 0) {
				/* Supplementary Digital Color Code: sdcc,<sdcc1 0..3>,<sdcc2 0..3>
				 * A non-zero combination enables the SDCC feature; 0,0 disables it.
				 * The base advertises it in the control-filler message and the
				 * mobile echoes it to indicate SDCC capability (p.80). */
				char *s1 = strsep(&p, ",");
				char *s2 = strsep(&p, ",");
				if (!s1 || !s2) {
					fprintf(stderr, "Usage: sdcc,<sdcc1 0-3>,<sdcc2 0-3>  (0,0 disables SDCC)\n");
					return;
				}
				int s1v = atoi(s1) & 3, s2v = atoi(s2) & 3;
				struct overhead_override ov = OVERHEAD_OVERRIDE_NONE;
				ov.sdcc1 = s1v;
				ov.sdcc2 = s2v;
				apply_overhead_runtime("supplementary digital color code", &ov);
				fprintf(stderr, "SDCC set: SDCC1=%d SDCC2=%d (%s)\n", s1v, s2v,
					(s1v || s2v) ? "feature enabled" : "feature disabled");
			} else if (strcasecmp(cmd, "bscap") == 0 || strcasecmp(cmd, "bspc") == 0) {
				/* Air-interface version advertised in the access-type overhead
				 * (TIA/EIA-553-A p.19). bscap,<0-7> sets the core analog
				 * protocol version; bspc,<0-15> the advanced capability version. */
				int is_bscap = (strcasecmp(cmd, "bscap") == 0);
				char *v = strsep(&p, ",");
				if (!v) {
					fprintf(stderr, "Usage: %s,<%s>\n", cmd, is_bscap ? "0-7" : "0-15");
					return;
				}
				int val = atoi(v) & (is_bscap ? 7 : 15);
				struct overhead_override ov = OVERHEAD_OVERRIDE_NONE;
				if (is_bscap)
					ov.bscap = val;
				else
					ov.bspc = val;
				apply_overhead_runtime(is_bscap ? "BSCAP" : "BSPC", &ov);
				fprintf(stderr, "%s set to %d\n", is_bscap ? "BSCAP" : "BSPC", val);
			} else {
				fprintf(stderr, "Unknown command '%s', use 'flash', 'pci', 'audit', 'paramupdate', 'alert', 'abbalert', 'release', 'reorder', 'mwi', 'stopalert', 'intercept', 'power', 'esn', 'local', 'handoff', 'retry', 'rescan', 'olc', 'accattempt', 'newacc', 'sdcc', 'bscap', 'bspc', 'digits', 'maintenance', 'silentpage', 'disabledtmf', 'flashcri', 'flashtci', 'alertcri', 'alerttci', 'flashtest' or 'orderburst' (see -h)\n", cmd);
			}
		}
	}
}

#define OPT_PREFIX 256
#define OPT_NETWORK_TIMEOUT 257
#define OPT_FLASH_TEST 258
#define OPT_CONTROL_FIFO 259

static void add_options(void)
{
	main_mobile_add_options();
	option_add('T', "channel-type", 1);
	option_add('F', "flip-polarity", 1);
	option_add('P', "ms-power", 1);
	option_add('D', "dtx", 1);
	option_add('I', "caller-id", 1);
	option_add('S', "sysinfo", 1);
	option_add('O', "tolerant", 0);
	option_add(OPT_PREFIX, "amps-prefix", 1);
	option_add(OPT_NETWORK_TIMEOUT, "network-timeout", 1);
	option_add(OPT_FLASH_TEST, "flash-test", 1);
	option_add(OPT_CONTROL_FIFO, "control-fifo", 1);
}

static int handle_options(int short_option, int argi, char **argv)
{
	const char *p;
	int rc;

	switch (short_option) {
	case 'T':
		if (!strcmp(argv[argi], "list")) {
			amps_channel_list();
			return 0;
		}
		rc = amps_channel_by_short_name(argv[argi]);
		if (rc < 0) {
			fprintf(stderr, "Error, channel type '%s' unknown. Please use '-t list' to get a list. I suggest to use the default.\n", argv[argi]);
			return -EINVAL;
		}
		OPT_ARRAY(num_chan_type, chan_type, rc)
		break;
	case 'F':
		if (!strcasecmp(argv[argi], "no"))
			flip_polarity = "no";
		else if (!strcasecmp(argv[argi], "yes"))
			flip_polarity = "yes";
		else {
			fprintf(stderr, "Given polarity '%s' is illegal, use '-h' for help!\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case 'P':
		ms_power = atoi(argv[argi]);
		if (ms_power > 7)
			ms_power = 7;
		if (ms_power < 0)
			ms_power = 0;
		break;
	case 'D':
		dtx = atoi(argv[argi]);
		if (dtx > 3)
			dtx = 3;
		if (dtx < 0)
			dtx = 0;
		break;
	case 'I':
		send_callerid = atoi(argv[argi]);
		break;
	case 'S':
		p = strchr(argv[argi], '=');
		if (!p) {
			fprintf(stderr, "Given sysinfo parameter '%s' requires '=' character to set value, use '-h' for help!\n", argv[argi]);
			return -EINVAL;
		}
		p++;
		if (!strncasecmp(argv[argi], "sid=", p - argv[argi])
		 || !strncasecmp(argv[argi], "aid=", p - argv[argi])) {
			if (!strcasecmp(p, "list")) {
				list_stations();
				return 0;
			}
			sid = atoi(p);
			if (sid > 32767)
				sid = 32767;
			if (sid < 0)
				sid = 0;
		} else
		if (!strncasecmp(argv[argi], "dcc=", p - argv[argi])) {
			dcc = atoi(p);
			if (dcc > 3)
				dcc = 3;
			if (dcc < 0)
				dcc = 0;
		} else
		if (!strncasecmp(argv[argi], "scc=", p - argv[argi])) {
			scc = atoi(p);
			if (scc > 2)
				scc = 2;
			if (scc < 0)
				scc = 0;
		} else
		if (!strncasecmp(argv[argi], "regincr=", p - argv[argi])) {
			regincr = atoi(p);
		} else
		if (!strncasecmp(argv[argi], "pureg=", p - argv[argi])) {
			pureg = atoi(p) & 1;
		} else
		if (!strncasecmp(argv[argi], "pdreg=", p - argv[argi])) {
			pdreg = atoi(p) & 1;
		} else
		if (!strncasecmp(argv[argi], "locaid=", p - argv[argi])) {
			locaid = atoi(p);
			if (locaid > 4095)
				locaid = 4095;
		} else
		if (!strncasecmp(argv[argi], "regh=", p - argv[argi])) {
			regh = atoi(p) & 1;
		} else
		if (!strncasecmp(argv[argi], "regr=", p - argv[argi])) {
			regr = atoi(p) & 1;
		} else
		if (!strncasecmp(argv[argi], "bis=", p - argv[argi])) {
			bis = atoi(p) & 1;
		} else
		if (!strncasecmp(argv[argi], "n1=", p - argv[argi])) {
			n1 = atoi(p);
			if (n1 > 31) n1 = 31;
			if (n1 < 0) n1 = 0;
		} else
		if (!strncasecmp(argv[argi], "cmax1=", p - argv[argi])) {
			cmax1 = atoi(p);
			if (cmax1 > 31) cmax1 = 31;
			if (cmax1 < 0) cmax1 = 0;
		} else
		if (!strncasecmp(argv[argi], "olc=", p - argv[argi])) {
			/* 16-bit allow-mask; accept 0x.... hex or decimal */
			olc_mask = (int)strtol(p, NULL, 0) & 0xffff;
		} else
		if (!strncasecmp(argv[argi], "maxbusy=", p - argv[argi])) {
			acc_maxbusy = atoi(p);
			if (acc_maxbusy > 15) acc_maxbusy = 15;
			if (acc_maxbusy < 0) acc_maxbusy = 0;
		} else
		if (!strncasecmp(argv[argi], "maxsztr=", p - argv[argi])) {
			acc_maxsztr = atoi(p);
			if (acc_maxsztr > 15) acc_maxsztr = 15;
			if (acc_maxsztr < 0) acc_maxsztr = 0;
		} else
		if (!strncasecmp(argv[argi], "newacc=", p - argv[argi])) {
			newacc = atoi(p);
			if (newacc > 2047) newacc = 2047;
			if (newacc < 0) newacc = 0;
		} else
		if (!strncasecmp(argv[argi], "sdcc1=", p - argv[argi])) {
			sdcc1 = atoi(p) & 3;
		} else
		if (!strncasecmp(argv[argi], "sdcc2=", p - argv[argi])) {
			sdcc2 = atoi(p) & 3;
		} else
		if (!strncasecmp(argv[argi], "bscap=", p - argv[argi])) {
			bscap = atoi(p) & 7;   /* 3-bit field */
		} else
		if (!strncasecmp(argv[argi], "bspc=", p - argv[argi])) {
			bspc = atoi(p) & 15;   /* 4-bit field */
		} else {
			fprintf(stderr, "Given sysinfo parameter '%s' unknown, use '-h' for help!\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case 'O':
		tolerant = 1;
		break;
	case 'V':
		vmac_enable = 1;
		if (!strcasecmp(argv[argi], "default")) {
			vmac_level_low = 0.95;
			vmac_level_high = 1.01;
		} else {
			if (sscanf(argv[argi], "%lf,%lf", &vmac_level_low, &vmac_level_high) != 2) {
				fprintf(stderr, "Error parsing VMAC levels '%s'. Format: low,high (e.g. 95,101)\n", argv[argi]);
				return -EINVAL;
			}
			/* Convert integer percentages to ratio if needed */
			if (vmac_level_low > 2.0) vmac_level_low /= 100.0;
			if (vmac_level_high > 2.0) vmac_level_high /= 100.0;
		}
		break;
	case OPT_PREFIX:
		mobile_amps_param_prefix = argv[argi];
		break;
	case OPT_NETWORK_TIMEOUT:
		network_timeout = atoi(argv[argi]);
		if (network_timeout < 1) network_timeout = 1;
		if (network_timeout > 5) network_timeout = 5;
		break;
	case OPT_FLASH_TEST:
		if (amps_flash_test_set(argv[argi]) < 0) {
			fprintf(stderr, "--flash-test: give seconds (0..60) or 'off', separated by ',' (at most 32)\n");
			return -EINVAL;
		}
		break;
	case OPT_CONTROL_FIFO:
		control_fifo = (!strcmp(argv[argi], "none")) ? NULL : argv[argi];
		break;
	default:
		return main_mobile_handle_options(short_option, argi, argv);
	}

	return 1;
}

extern const struct number_lengths number_lengths[];

#ifdef HAVE_SDR
/**
 * Calculate required SDR bandwidth for given channels.
 * 
 * This replicates the range calculation from sdr.c to ensure rate selection
 * picks a sample rate that will actually work. The calculation accounts for:
 * 1. DC avoidance - center frequency is moved between channels
 * 2. Asymmetric spectrum - max(low_side, high_side) * 2
 * 
 * @param kanal       Array of channel number strings
 * @param num_kanal   Number of channels
 * @param channel_bw  Per-channel bandwidth (2 * (deviation + modulation))
 * @return Required bandwidth in Hz, or 0 on error
 */
static double amps_calculate_sdr_bandwidth(const char **kanal, int num_kanal, double channel_bw)
{
	double *frequencies;
	double low_freq = 0, high_freq = 0, center_freq;
	double low_side, high_side, range;
	int i;

	if (num_kanal <= 0)
		return channel_bw;

	/* Get frequencies for all channels */
	frequencies = calloc(num_kanal, sizeof(double));
	if (!frequencies)
		return 0;

	for (i = 0; i < num_kanal; i++) {
		frequencies[i] = amps_channel2freq(atoi(kanal[i]), 1); /* RX freq */
		if (frequencies[i] <= 0) {
			free(frequencies);
			return 0;
		}
		if (i == 0 || frequencies[i] < low_freq)
			low_freq = frequencies[i];
		if (i == 0 || frequencies[i] > high_freq)
			high_freq = frequencies[i];
	}

	/* Initial center = midpoint */
	center_freq = (high_freq + low_freq) / 2.0;

	/* DC avoidance: move center between two closest channels */
	if (num_kanal == 1) {
		/* Single channel: shift center down by bandwidth to avoid DC */
		center_freq -= channel_bw;
		/* low_freq stays at original, so low_side becomes 0 */
	} else {
		/* Find two channels closest to center, one on each side */
		double low_dist = 0, high_dist = 0, dist;
		int low_c = -1, high_c = -1;
		
		for (i = 0; i < num_kanal; i++) {
			dist = fabs(center_freq - frequencies[i]);
			if (round(frequencies[i]) >= round(center_freq)) {
				if (high_c < 0 || dist < high_dist) {
					high_dist = dist;
					high_c = i;
				}
			} else {
				if (low_c < 0 || dist < low_dist) {
					low_dist = dist;
					low_c = i;
				}
			}
		}
		
		/* New center = midpoint of the two channels aside old center */
		if (low_c >= 0 && high_c >= 0) {
			center_freq = (frequencies[low_c] + frequencies[high_c]) / 2.0;
		}
	}

	/* Calculate range: max(low_side, high_side) * 2 */
	low_side = (center_freq - low_freq) + channel_bw / 2.0;
	high_side = (high_freq - center_freq) + channel_bw / 2.0;
	range = ((low_side > high_side) ? low_side : high_side) * 2.0;

	free(frequencies);
	return range;
}
#endif

int main_amps_tacs(const char *name, int argc, char *argv[], const char *toneset)
{
	int rc, argi;
	const char *station_id = "";
	int polarity;
	int i;

	/* jtacs has only system A, so there are only odd AIDs */
	if (jtacs)
		sid = 1;

	/* override default: 48 kHz holds the channel (2 * (8 + 10) kHz, TACS 2 * (9.5 + 9.5) kHz),
	 * the bit windows lie between the samples (dsp.c) */
	dsp_samplerate = 48000;

	main_mobile_init("0123456789", number_lengths, number_prefixes, NULL, toneset);

	/* handle options / config file */
	add_options();
    if (!tacs) {
	rc = options_config_file(argc, argv, "~/.osmocom/analog/amps.conf", handle_options);
    } else if (!jtacs) {
	rc = options_config_file(argc, argv, "~/.osmocom/analog/tacs.conf", handle_options);
    } else {
	rc = options_config_file(argc, argv, "~/.osmocom/analog/jtacs.conf", handle_options);
    }
	if (rc < 0)
		return 1;	/* a bad config file: nothing started */
	argi = options_command_line(argc, argv, handle_options);
	if (argi <= 0)
		return (argi < 0) ? 1 : 0;	/* a bad option: 1; the help: 0 */


	if (argi < argc) {
		station_id = argv[argi];
		rc = main_mobile_number_ask(station_id, "station ID");
		if (rc)
			return rc;
	}

	if (!num_kanal) {
		printf("No channel (\"Kanal\") is specified, I suggest channel %d.\n\n", (!tacs) ? 333 : ((!jtacs) ? 323 : 418));
		print_help(argv[0]);
		return 0;
	}
	if (use_sdr) {
		/* set device */
		for (i = 0; i < num_kanal; i++)
			dsp_device[i] = "sdr";
		num_device = num_kanal;
		/* set channel types for more than 1 channel */
		if (num_kanal > 1 && num_chan_type == 0) {
			chan_type[0] = CHAN_TYPE_CC_PC;
			for (i = 1; i < num_kanal; i++)
				chan_type[i] = CHAN_TYPE_VC;
			num_chan_type = num_kanal;
		}
	}
	if (num_kanal == 1 && num_device == 0)
		num_device = 1; /* use default */
	if (num_kanal != num_device) {
		fprintf(stderr, "You need to specify as many sound devices as you have channels.\n");
		exit(0);
	}
	if (num_kanal == 1 && num_chan_type == 0)
		num_chan_type = 1; /* use default */
	if (num_kanal != num_chan_type) {
		fprintf(stderr, "You need to specify as many channel types as you have channels.\n");
		exit(0);
	}

	/* check for mandatory CC */
	for (i = 0; i < num_kanal; i++) {
		if (chan_type[i] == CHAN_TYPE_CC || chan_type[i] == CHAN_TYPE_CC_PC || chan_type[i] == CHAN_TYPE_CC_PC_VC)
			break;
	}
	if (i == num_kanal) {
		fprintf(stderr, "You must define at least one CC (control) or combined channel type. Quitting!\n");
		goto fail;
	}
	// NOTE: Variable 'i' from above is used here:
	/* default SID/AID, depending on system */
	if (!sid) {
		if (amps_channel2band(atoi(kanal[i]))[0] == 'A') {
			if (!tacs)
				sid = 1; /* Chicago */
			else
				sid = 2051; /* UK Vodafone */
		} else {
			if (!tacs)
				sid = 40; /* Frisco */
			else
				sid = 3600; /* UK Cellnet */
		}

	}

	if (bis && dsp_buffer > 5) {
		fprintf(stderr, "If you use BUSY/IDLE bit, you need to lower the round-trip delay to 5 ms (--buffer 5).\n");
		exit(0);
	}

	sid_stations(sid);

	/* inits */
	fm_init(fast_math);
	dsp_init();
	init_frame();

	/* check for mandatory PC */
	for (i = 0; i < num_kanal; i++) {
		if (chan_type[i] == CHAN_TYPE_CC_PC || chan_type[i] == CHAN_TYPE_CC_PC_VC)
			break;
	}
	if (i == num_kanal) {
		fprintf(stderr, "You must define at least one PC (paging) or combined channel type. Quitting!\n");
		goto fail;
	}

	/* check for mandatory VC */
	for (i = 0; i < num_kanal; i++) {
		if (chan_type[i] == CHAN_TYPE_VC || chan_type[i] == CHAN_TYPE_CC_PC_VC)
			break;
	}
	if (i == num_kanal)
		fprintf(stderr, "You did not define any VC (voice) channel. You will not be able to make any call.\n");

	/* SDR always requires emphasis */
	if (use_sdr) {
		do_pre_emphasis = 1;
		do_de_emphasis = 1;
	}

	if (!do_pre_emphasis || !do_de_emphasis) {
		fprintf(stderr, "*******************************************************************************\n");
		fprintf(stderr, "I strongly suggest to let me do pre- and de-emphasis (options -p -d)!\n");
		fprintf(stderr, "Use a transmitter/receiver without emphasis and let me do that!\n");
		fprintf(stderr, "Because carrier FSK signaling does not use emphasis, I like to control\n");
		fprintf(stderr, "emphasis by myself for best results.\n");
		fprintf(stderr, "*******************************************************************************\n");
	}

	if (!strcmp(flip_polarity, "no"))
		polarity = 1; /* positive */
	else if (!strcmp(flip_polarity, "yes"))
		polarity = -1; /* negative */
	else if (use_sdr)
		polarity = 1; /* SDR is always positive */
	else {
		fprintf(stderr, "You must define, if the the TX deviation polarity has to be flipped. (-F yes | no) use '-h' for help.\n");
		exit(0);
	}

#ifdef HAVE_SDR
	/* Early SDR rate selection - BEFORE creating senders */
	if (use_sdr) {
		double max_dev, max_mod, channel_bw, required_bw;

		/* Get protocol-specific bandwidth parameters */
		amps_get_bandwidth(tacs, &max_dev, &max_mod);
		channel_bw = 2.0 * (max_dev + max_mod);

		/* Calculate actual required bandwidth using same algorithm as sdr.c */
		required_bw = amps_calculate_sdr_bandwidth((const char **)kanal, num_kanal, channel_bw);
		if (required_bw <= 0) {
			fprintf(stderr, "Failed to calculate SDR bandwidth!\n");
			goto fail;
		}

		/* Select optimal SDR rate (may update dsp_samplerate) */
		rc = sdr_select_rate(required_bw, &dsp_samplerate);
		if (rc < 0)
			goto fail;
	}
#endif

	/* create transceiver instance */
	/* Resolve N-1 / CMAX-1 (System Parameter Overhead Word 2, TIA/EIA-553-A
	 * 3.7.1.2). When left at AUTO (-1), count the control-channel group the
	 * base was actually started with: N = channels carrying the paging
	 * function, CMAX = channels carrying the access function. In this type
	 * model control/paging/access are combined on CC_PC / CC_PC_VC (and PC is
	 * paging-only), and there is no access-only type, so the access count is
	 * the control-channel group. The fields hold count-1 and are 5-bit, so
	 * clamp to 0..31. An explicit -S n1=/cmax1= wins over the auto value. */
	{
		int paging_ch = 0, access_ch = 0;
		int n1_auto, cmax1_auto;
		for (i = 0; i < num_kanal; i++) {
			if (chan_type[i] == CHAN_TYPE_PC
			 || chan_type[i] == CHAN_TYPE_CC_PC
			 || chan_type[i] == CHAN_TYPE_CC_PC_VC)
				paging_ch++;
			if (chan_type[i] == CHAN_TYPE_CC
			 || chan_type[i] == CHAN_TYPE_CC_PC
			 || chan_type[i] == CHAN_TYPE_CC_PC_VC)
				access_ch++;
		}
		if (paging_ch < 1) paging_ch = 1;   /* always at least one control channel */
		if (access_ch < 1) access_ch = 1;
		n1_auto = (n1 < 0);
		cmax1_auto = (cmax1 < 0);
		/* N and CMAX are not the number of channels this base runs: the
		 * mobile takes the first N (CMAX) dedicated control channels,
		 * counted from 334 upward (system B) or 333 downward (system A),
		 * as the paging (access) channels and scans only those
		 * (TIA/EIA-553-A 2.6.1.1.2: FIRSTCHP, LASTCHP = FIRSTCHP + N - 1).
		 * Counting the started channels gave N = 1 for one control channel:
		 * then only 334/333 is a paging channel, and a control channel on
		 * any other number is never found ("No Service"). Default as
		 * upstream: N-1 = CMAX-1 = 20, all 21 dedicated control channels. */
		if (n1_auto) {
			n1 = 20;
			LOGP(DAMPS, LOGL_INFO, "N-1=%d (all 21 dedicated control channels can be paging channels; %d started)\n",
				n1, paging_ch);
		} else
			LOGP(DAMPS, LOGL_INFO, "N-1=%d set explicitly (%d paging channels detected)\n", n1, paging_ch);
		if (cmax1_auto) {
			cmax1 = 20;
			LOGP(DAMPS, LOGL_INFO, "CMAX-1=%d (all 21 dedicated control channels can be access channels; %d started)\n",
				cmax1, access_ch);
		} else
			LOGP(DAMPS, LOGL_INFO, "CMAX-1=%d set explicitly (%d access channels detected)\n", cmax1, access_ch);

		/* One-line summary of how the capacity parameters were derived. */
		LOGP(DAMPS, LOGL_INFO,
			"Overhead Word 2 capacity: N=%d paging ch (N-1=%d, %s), CMAX=%d access ch (CMAX-1=%d, %s); broadcast on all %d channel(s)\n",
			n1 + 1, n1, n1_auto ? "auto" : "override",
			cmax1 + 1, cmax1, cmax1_auto ? "auto" : "override",
			num_kanal);
	}

	for (i = 0; i < num_kanal; i++) {
		amps_si si;

		init_sysinfo(&si, ms_power, ms_power, dtx, dcc, sid >> 1, regh, regr, pureg, pdreg, locaid, regincr, bis);
		/* Apply resolved N-1 / CMAX-1 (auto-counted above, or -S override). */
		si.word2.n_1 = n1;
		si.word2.cmax_1 = cmax1;
		/* Remaining overhead global-action words: apply only when the
		 * operator set them (otherwise leave init_sysinfo's defaults, which
		 * prepare_sysinfo recognises as "do not broadcast"). */
		if (olc_mask >= 0) {
			int b;
			for (b = 0; b < 16; b++)
				si.overload.olc[b] = (olc_mask >> b) & 1;
		}
		if (acc_maxbusy >= 0) {
			si.acc_attempt.maxbusy_pgr = acc_maxbusy;
			si.acc_attempt.maxbusy_other = acc_maxbusy;
		}
		if (acc_maxsztr >= 0) {
			si.acc_attempt.maxsztr_pgr = acc_maxsztr;
			si.acc_attempt.maxsztr_other = acc_maxsztr;
		}
		if (newacc >= 0)
			si.new_acc.newacc = newacc;
		/* SDCC: apply only when the operator set it (default stays 0 =
		 * feature off, as init_sysinfo leaves it). A non-zero combination
		 * enables the SDCC feature (TIA/EIA-553-A 3.6.3.1, p.80). */
		if (sdcc1 >= 0)
			si.filler.sdcc1 = sdcc1;
		if (sdcc2 >= 0)
			si.filler.sdcc2 = sdcc2;
		if (si.filler.sdcc1 || si.filler.sdcc2)
			LOGP(DAMPS, LOGL_INFO, "SDCC feature enabled on channel %s: SDCC1=%d, SDCC2=%d (mobiles echo a non-zero combination to indicate SDCC capability)\n", kanal[i], si.filler.sdcc1, si.filler.sdcc2);
		/* BSCAP/BSPC: advertise air-interface versions in the access-type
		 * overhead (TIA/EIA-553-A p.19). Apply only when the operator set
		 * them; otherwise keep the init_sysinfo defaults (bscap=1, bspc=0). */
		if (bscap >= 0)
			si.acc_type.bscap = bscap & 7;
		if (bspc >= 0)
			si.acc_type.bspc = bspc & 15;
		if (bscap >= 0 || bspc >= 0)
			LOGP(DAMPS, LOGL_INFO, "Access-type air-interface version on channel %s: BSCAP=%d, BSPC=%d\n", kanal[i], si.acc_type.bscap, si.acc_type.bspc);
		/* Authentication stays OFF: init_sysinfo sets word1.auth=0 and there is
		 * no switch to enable it (no CAVE engine). Mobiles are told auth is not
		 * supported; any auth word they send is decode-logged in amps.c. */
		rc = amps_create(kanal[i], chan_type[i], dsp_device[i], use_sdr, dsp_samplerate, rx_gain, tx_gain, do_pre_emphasis, do_de_emphasis, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, &si, sid, scc, polarity, send_callerid, tolerant, loopback);
		if (rc < 0) {
			fprintf(stderr, "Failed to create \"Sender\" instance. Quitting!\n");
			goto fail;
		}
		if (!tacs)
			printf("Base station on channel %s ready (%s), please tune transmitter to %.3f MHz and receiver to %.3f MHz. (%.3f MHz offset)\n", kanal[i], chan_type_long_name(chan_type[i]), amps_channel2freq(atoi(kanal[i]), 0) / 1e6, amps_channel2freq(atoi(kanal[i]), 1) / 1e6, amps_channel2freq(atoi(kanal[i]), 2) / 1e6);
		else
			printf("Base station on channel %s ready (%s), please tune transmitter to %.4f MHz and receiver to %.4f MHz. (%.3f MHz offset)\n", kanal[i], chan_type_long_name(chan_type[i]), amps_channel2freq(atoi(kanal[i]), 0) / 1e6, amps_channel2freq(atoi(kanal[i]), 1) / 1e6, amps_channel2freq(atoi(kanal[i]), 2) / 1e6);
	}

	/* Create AMPS Control FIFO (not one another live amps reads: it runs without one then) */
	if (control_fifo) {
		rc = control_fifo_open(control_fifo, &control_fifo_stat);
		if (rc == -EBUSY) {
			fprintf(stderr, "Control FIFO '%s' is in use by another amps: this one runs without a FIFO (give --control-fifo <path>).\n", control_fifo);
		} else if (rc < 0) {
			fprintf(stderr, "Failed to create Control FIFO '%s': %s!\n", control_fifo, strerror(-rc));
			goto fail;
		} else
			control_fd = rc;
	}

	main_mobile_loop(name, &quit, amps_myhandler, station_id);

fail:
	/* FIFO cleanup: the path only if it is still ours */
	if (control_fd >= 0)
		control_fifo_close(control_fd, control_fifo, &control_fifo_stat);
	control_fd = -1;

	/* destroy transceiver instance */
	while (sender_head)
		amps_destroy(sender_head);

	/* exits */
	main_mobile_exit();
	fm_exit();

	options_free();

	return 0;
}


#ifdef HAVE_SDR
/* Full-duplex application: reject TX-only or RX-only modes, but allow split devices */
int sdr_check_separate_device_support(int tx_only, int rx_only, int split_mode)
{
	(void)split_mode; /* split mode is fine - we just need both TX and RX */
	if (tx_only || rx_only)
		return -1;
	return 0;
}
#endif
