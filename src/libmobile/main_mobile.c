/* Common part for main.c of each base station type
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

#define _GNU_SOURCE	/* program_invocation_short_name */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <sched.h>
#include <unistd.h>
#include <math.h>
#include <termios.h>
#include <errno.h>
#include "../libsample/sample.h"
#include "../libsample/sample_fpu.h"
#include "../liblogging/logging.h"
#include "sender.h"
#include "iq_wave.h"
#include <osmocom/core/timer.h>
#include <osmocom/core/select.h>
#include <osmocom/cc/endpoint.h>
#include "call.h"
#include "../libtones/tones.h"
#include <osmocom/cc/g711.h>
#include "console.h"
#include "../libtime/get_time.h"
#include "clock_monitor.h"
#include "clock_ntp.h"
#include "radio_priority.h"
#include "channels_control.h"
#include "calls_control.h"
#include "subscribers.h"
#ifdef HAVE_SDR
#include "../libsdr/sdr.h"
#include "../libsdr/sdr_config.h"
#include "../libsdr/sdr_control.h"
#endif
#include "../libcontrol/control.h"
#include "../liboptions/options.h"
#include "../libecho/suppressor.h"
#include "../libfm/fm.h"
#include "../libaaimage/aaimage.h"

/* External configuration */
extern echo_suppressor_config_t echo_suppressor_config;


static int got_init = 0;

/* common mobile settings */
int num_kanal = 0;
const char *kanal[MAX_SENDER];
int num_device = 0;
const char *dsp_device[MAX_SENDER] = { "hw:0,0" };
int allow_sdr = 1;
int use_sdr = 0;

static int start_time_given;	/* --start-time */
/* not 0: the program ends with it (main_mobile_exit), e.g. a broken SDR */
static int main_mobile_exit_code = 0;
/* the loop got as far as running (its checks passed, audio or SDR open and started) */
static int main_mobile_ran = 0;
static int main_mobile_loop_entered = 0;	/* main_mobile_loop() called (its start may fail) */
int dsp_samplerate = 48000;
double dsp_interval = 1.0;
int dsp_buffer = 50;
static const char *call_device = "";
static int call_samplerate = 48000;
static int call_buffer = 50;
int uses_emphasis = 1;
int do_pre_emphasis = 0;
int do_de_emphasis = 0;
double rx_gain = 1.0;
double tx_gain = 1.0;
static int echo_test = 0;
static int echo_analysis = 0;
static int echo_analysis_duration = 10;
static int use_osmocc_cross = 0;
static int use_osmocc_sock = 0;
static int keep_subscribers = 0;	/* the phones of the network identify themselves */
static const char *subscribers_file;	/* --subscribers, NULL: the default */
static const char *control_where_asked;	/* --control, NULL: the default */
static int headless = 0;	/* no terminal: no keyboard, no banner, no displays */
static int no_calls = 0;	/* pagers: messages come from a FIFO, not from calls */
#define MAX_CC_ARGS 1024
static int cc_argc = 0;
static const char *cc_argv[MAX_CC_ARGS];
int no_l16 = 0;
static const char *call_toneset = NULL;

/* the radio system may choose its tone set from its options (e.g. NMT by country) */
void main_mobile_set_toneset(const char *toneset)
{
	call_toneset = toneset;
}

/* the tone set of the program (its own tones towards the phone, e.g. call waiting) */
const char *main_mobile_toneset(void)
{
	return call_toneset;
}
int send_patterns = 1;
static int release_on_disconnect = 1;
int loopback = 0;
int rt_prio = 0;
int fast_math = 0;
const char *write_tx_wave = NULL;
const char *write_rx_wave = NULL;
const char *read_tx_wave = NULL;
const char *read_rx_wave = NULL;
static char **read_tx_wave_source, **read_rx_wave_source;	/* where they are from (config file, command line) */

static const char *number_digits;
static const struct number_lengths *number_lengths;
static const char **number_prefixes;

int mobile_amps_param_present = -1;
int mobile_amps_param_screen = -1;
int mobile_amps_param_pitch = -1;
int mobile_amps_param_cadence = -1;

char *mobile_amps_param_prefix = "0000";

static const char *amps_pi[] = {
	"Presentation Allowed",
	"Presentation Restricted",
	"Number Not Available",
	"Reserved",
};

static const char *mobile_amps_pi(int value)
{
	if (value < 0 || value > 3) return "Unknown";
	return amps_pi[value];
}

static const char *amps_si[] = {
	"User-provided, not screened",
	"User-provided, verified and passed",
	"User-provided, verified and failed",
	"Network-provided",
};

static const char *mobile_amps_si(int value)
{
	if (value < 0 || value > 3) return "Unknown";
	return amps_si[value];
}

static const char *amps_pitch[] = {
	"Medium pitch",
	"High pitch",
	"Low pitch",
	"Reserved",
};

static const char *mobile_amps_pitch(int value)
{
	if (value < 0 || value > 3) return "Unknown";
	return amps_pitch[value];
}

static const char *amps_cadence[] = {
	"No Tone",
	"Long",
	"Short-Short",
	"Short-Short-Long",
	"Short-Short-2",
	"Short-Long-Short",
	"Short-Short-Short-Short",
	"PBX Long",
	"PBX Short-Short",
	"PBX Short-Short-Long",
	"PBX Short-Long-Short",
	"PBX Short-Short-Short-Short",
};

static const char *mobile_amps_cadence(int value)
{
	if (value < 0) return "Unknown";
	if (value < 12) return amps_cadence[value];
	return "Other/Reserved";
}


const char *mobile_number_remove_prefix(const char *number)
{
	size_t len;
	int i, j;
	const char *dialing_parsed = number;
	char *prefix = mobile_amps_param_prefix;
	size_t prefix_len = strlen(prefix);
	size_t number_len = strlen(number);

	/* Reset Parameters */
	mobile_amps_param_present = -1;
	mobile_amps_param_screen = -1;
	mobile_amps_param_pitch = -1;
	mobile_amps_param_cadence = -1;

	/* check for parameter prefix */
	int prefix_match = 0;
	size_t expected_total_len = 0;

	/* Case 1: Prefix matches exactly */
	if (!strncmp(number, prefix, prefix_len)) {
		expected_total_len = prefix_len + 5 + 10;
		if (number_len == expected_total_len) {
			dialing_parsed = number + prefix_len;
			prefix_match = 1;
		}
	}
	/* Case 2: Number has + and then Prefix */
	if (!prefix_match && number[0] == '+' && !strncmp(number + 1, prefix, prefix_len)) {
		expected_total_len = 1 + prefix_len + 5 + 10;
		if (number_len == expected_total_len) {
			dialing_parsed = number + 1 + prefix_len;
			prefix_match = 1;
		}
	}

	if (prefix_match && dialing_parsed) {
		if (dialing_parsed[0] >= '0' && dialing_parsed[0] <= '3' &&
		    dialing_parsed[1] >= '0' && dialing_parsed[1] <= '3' &&
		    dialing_parsed[2] >= '0' && dialing_parsed[2] <= '3' &&
		    dialing_parsed[3] >= '0' && dialing_parsed[3] <= '9' &&
		    dialing_parsed[4] >= '0' && dialing_parsed[4] <= '9') {
			
			mobile_amps_param_present = dialing_parsed[0] - '0';
			mobile_amps_param_screen = dialing_parsed[1] - '0';
			mobile_amps_param_pitch = dialing_parsed[2] - '0';
			mobile_amps_param_cadence = (dialing_parsed[3] - '0') * 10 + (dialing_parsed[4] - '0');

			/* Found valid prefix, return striped number */
			printf("Found prefix: PI=%d (%s) SI=%d (%s) Pitch=%d (%s) Cadence=%d (%s) Number=%s\n",
				mobile_amps_param_present, mobile_amps_pi(mobile_amps_param_present),
				mobile_amps_param_screen, mobile_amps_si(mobile_amps_param_screen),
				mobile_amps_param_pitch, mobile_amps_pitch(mobile_amps_param_pitch),
				mobile_amps_param_cadence, mobile_amps_cadence(mobile_amps_param_cadence),
				dialing_parsed + 5);
			return dialing_parsed + 5;
		}
	}

	if (!number_prefixes)
		return number;

	len = strlen(number);
	for (i = 0; number_prefixes[i]; i++) {
		/* skip different lengths */
		if (len != strlen(number_prefixes[i]))
			continue;
		/* match prefix, stop at 'x' */
		for (j = 0; number_prefixes[i][j]; j++) {
			if (number_prefixes[i][j] == 'x')
				break;
			if (number_prefixes[i][j] != number[j])
				break;
		}
		/* if prefix matches, return suffix */ 
		if (number_prefixes[i][j] == 'x')
			return number + j;
	}

	/* return number, if there is no prefix matching */
	return number;
}

const char *mobile_number_check_length(const char *number)
{
	size_t len;
	int i;
	static char invalid[256];

	if (!number_lengths)
		return NULL;

	len = strlen(number);
	for (i = 0; number_lengths[i].usage; i++) {
		if ((int)len == number_lengths[i].digits)
			break;
	}
	if (!number_lengths[i].usage) {
		sprintf(invalid, "Number does not have");
		for (i = 0; number_lengths[i].usage; i++) {
			sprintf(strchr(invalid, '\0'), " %d", number_lengths[i].digits);
			if (number_lengths[i + 1].usage) {
				if (number_lengths[i + 2].usage)
					strcat(invalid, ",");
				else
					strcat(invalid, " or");
			}
		}
		sprintf(strchr(invalid, '\0'), " digits.");
		return invalid;
	}

	return NULL;
}

const char *mobile_number_check_digits(const char *number)
{
	int i;
	static char invalid[256];

	for (i = 0; number[i]; i++) {
		if (!strchr(number_digits, number[i])) {
			sprintf(invalid, "Digit #%d of number has digit '%c' which is not in the set of allowed digits. ('%s')\n", i + 1, number[i], number_digits);
			return invalid;
		}
	}

	return NULL;
}

const char *(*mobile_number_check_valid)(const char *);

void main_mobile_init(const char *digits, const struct number_lengths lengths[], const char *prefixes[], const char *(*check_valid)(const char *), const char *toneset)
{
	logging_init();

	cc_argv[cc_argc++] = options_strdup("remote auto");

	number_digits = digits;
	number_lengths = lengths;
	number_prefixes = prefixes;
	mobile_number_check_valid = check_valid;
	call_toneset = toneset;

	got_init = 1;
#ifdef HAVE_SDR
	sdr_config_init();
#endif
}

int main_mobile_started(void)
{
	return main_mobile_ran;
}

void main_mobile_exit(void)
{
	if (got_init) {
		enable_limit_scroll(false);
		printf("\n\n");
	}
	/* the loop ended because the SDR cannot go on (the program's own
	 * cleanup, the channels and the device, is done before this call) */
	if (main_mobile_exit_code)
		exit(main_mobile_exit_code);
	/* the start failed (a transceiver, the SDR, the audio, a recording that exists ...): exit 1 */
	if (sender_start_failed || (main_mobile_loop_entered && !main_mobile_ran))
		exit(1);
}

void main_mobile_set_number_check_valid(const char *(*check_valid)(const char *))
{
	mobile_number_check_valid = check_valid;
}

/* The network has no calls (pagers): --headless does not imply the OSMO-CC
 * socket, only -o or -x open it. */
void main_mobile_set_no_calls(void)
{
	no_calls = 1;
}

/* The phones of the network tell their numbers: keep a list of them */
void main_mobile_set_subscribers(void)
{
	keep_subscribers = 1;
}

static int directions_tx = 1, directions_rx = 1;

/* the program's -T / -R: the SDR opens only the directions used
 * (sdr_config_directions()); after the options, before the loop */
void main_mobile_set_directions(int tx, int rx)
{
	directions_tx = tx;
	directions_rx = rx;
#ifdef HAVE_SDR
	sdr_config_directions(tx, rx);
#endif
}

/* ask if number is connect */
int main_mobile_number_ask(const char *number, const char *what)
{
	const char *invalid;

	if (!got_init) {
		fprintf(stderr, "main_mobile_init was not called, please fix!\n");
		abort();
	}

	number = mobile_number_remove_prefix(number);

	invalid = mobile_number_check_length(number);
	if (invalid) {
		printf("Given %s '%s' has invalid length: %s\n", what, number, invalid);
		return -EINVAL;
	}

	invalid = mobile_number_check_digits(number);
	if (invalid) {
		printf("Given %s '%s' has invalid digit: %s\n", what, number, invalid);
		return -EINVAL;
	}

	if (mobile_number_check_valid) {
		invalid = mobile_number_check_valid(number);
		if (invalid) {
			printf("Given %s '%s' is invalid for this network: %s\n", what, number, invalid);
			return -EINVAL;
		}
	}

	return 0;
}

/* Help text of the sound card options */
static void print_help_sound(void)
{
	printf(" -a --audio-device hw:<card>,<device>[/hw:<card>,<rec-device>]\n");
	printf("        Sound card and device number (default = '%s')\n", dsp_device[0]);
	printf("        You may specify a different recording device by using '/'.\n");
	printf("        'none': no sound card, the audio wave files are the only input and\n");
	printf("        output (--read-rx-wave, --write-tx-wave, ...); the run is a batch,\n");
	printf("        time follows the samples (as with the IQ wave files), it ends after\n");
	printf("        the RX wave file and 2 s of silence (or as the program ends it).\n");
	printf("        Don't set it for SDR!\n");
	printf(" -s --samplerate <rate>\n");
	printf("        Sample rate of sound device (default = '%d')\n", dsp_samplerate);
	printf(" -i --interval 0.1..25\n");
	printf("        Interval of processing loop in ms (default = '%.1f' ms)\n", dsp_interval);
	printf("        Use 10 to drastically reduce CPU usage. In case of buffer underrun,\n");
	printf("        increase buffer accordingly.\n");
	printf(" -b --buffer <ms>\n");
	printf("        How many milliseconds are processed in advance (default = '%d')\n", dsp_buffer);
	printf("        A buffer below 10 ms requires low interval like 0.1 ms.\n");
    if (uses_emphasis) {
	printf(" -p --pre-emphasis\n");
	printf("        Enable pre-emphasis, if you directly connect to the oscillator of the\n");
	printf("        transmitter. (No pre-emphasis done by the transmitter.)\n");
	printf(" -d --de-emphasis\n");
	printf("        Enable de-emphasis, if you directly connect to the discriminator of\n");
	printf("        the receiver. (No de-emphasis done by the receiver.)\n");
    }
	printf("    --rx-gain <dB>\n");
	printf("        Raise/lower receiver's RX level by given gain in dB.\n");
	printf("        (Works with sound card only.)\n");
	printf("    --tx-gain <dB>\n");
	printf("        Raise/lower transmitters's RX level by given gain in dB.\n");
	printf("        (Works with sound card only.)\n");
}

/* Help text of the call, console and control options */
static void print_help_calls(void)
{
	printf(" -e --echo-test\n");
	printf("        Use echo test, to send back audio from mobile phone's microphone to\n");
	printf("        the speaker. (German: 'Blasprobe').\n");
	printf("    --echo-analysis\n");
	printf("        Enable echo delay analysis mode. Generates multi-frequency test tones,\n");
	printf("        measures echo delay, level, and frequency response. Runs for 10 seconds\n");
	printf("        by default. Cannot be used with --echo-test.\n");
	printf("    --echo-analysis-duration <seconds>\n");
	printf("        Set duration for echo analysis test (default = 10 seconds).\n");
	printf(" -c --call-device hw:<card>,<device>[/hw:<card>.<rec-device>]\n");
	printf("        Sound card and device number for headset (default = '%s')\n", call_device);
	printf("        You may specify a different recording device by using '/'.\n");
	printf("    --call-samplerate <rate>\n");
	printf("        Sample rate of sound device for headset (default = '%d')\n", call_samplerate);
	printf("    --call-buffer <ms>\n");
	printf("        How many milliseconds are processed in advance (default = '%d')\n", call_buffer);
	printf(" -x --osmocc-cross\n");
	printf("        Enable built-in call forwarding between mobiles. Be sure to have\n");
	printf("        at least one control channel and two voice channels. Alternatively\n");
	printf("        use one combined control+voice channel and one voice channels.\n");
	printf(" -o --osmocc-sock\n");
	printf("        Disable built-in call control and offer socket\n");
	control_print_help();
	if (keep_subscribers)
		subscribers_print_help();
	printf("    --headless\n");
	printf("        Run without terminal: no keyboard, no banner, no displays, the\n");
	printf("        terminal is left as it is (for services, scripts, 'timeout').\n");
	if (no_calls)
		printf("        No calls on this network: no OSMO-CC socket unless '-o' is given.\n");
	else
		printf("        Implies '-o': calls go through the OSMO-CC socket.\n");
	printf("    --cc \"<osmo-cc arg>\" [--cc ...]\n");
	printf("        Pass arguments to Osmo-CC endpoint. Use '-cc help' for description.\n");
	printf("    --no-l16\n");
	printf("        Disable L16 (linear 16 bit) codec.\n");
	printf(" -t --tones 0 | 1\n");
	printf("        Connect call on setup/release to provide classic tones towards fixed\n");
	printf("        network (default = '%d')\n", send_patterns);
	printf(" -l --loopback <type>\n");
	printf("        Loopback test: 1 = internal | 2 = external | 3 = echo\n");
	printf(" -r --realtime <prio>\n");
	printf("        Set prio: 0 to disable, 99 for maximum (default = %d)\n", rt_prio);
}

/* Help text of the echo suppressor options */
static void print_help_echo_suppressor(void)
{
	printf("    --echo-suppressor | --no-echo-suppressor\n");
	printf("        Enable (default) or disable the echo suppressor: while the far end talks, the audio of the\n");
	printf("        phone is attenuated, unless it is louder than an echo can be (the near end breaks in).\n");
	printf("    --echo-threshold <dB>\n");
	printf("        Set threshold for direction detection (default: %.1f dB).\n", echo_suppressor_config.threshold_db);
	printf("    --echo-attenuation <dB>\n");
	printf("        Set attenuation depth when suppressing (default: %.1f dB).\n", echo_suppressor_config.attenuation_db);
	printf("    --echo-hangover <ms>\n");
	printf("        Set hangover time to prevent rapid switching (default: %d ms).\n", echo_suppressor_config.hangover_ms);
	printf("    --echo-double-talk <dB>\n");
	printf("        The phone's side is speech, no echo, from so far below the other side; 0: never\n");
	printf("        (default: %.1f dB).\n", echo_suppressor_config.doubletalk_threshold_db);
	printf("    --echo-delay <ms>\n");
	printf("        Set SDR roundtrip delay for echo detection (default: 160, max: %d).\n", ECHO_DELAY_MAX_MS);
	printf("        Use this in SDR environments where echo arrives delayed.\n");
	printf("        Typical values: 100-200ms for PlutoSDR, 50-100ms for LimeSDR.\n");
	printf("        Without this option, the delay is measured during the call and used.\n");
	printf("    --echo-stats\n");
	printf("        Enable statistics logging for echo suppressor (debugging).\n");
}

void main_mobile_print_help(const char *arg0, const char *ext_usage)
{
	printf("Usage: %s -k <kanal/channel> %s[options] [station_id]\n", arg0, ext_usage);
	printf("\nGlobal options:\n");
	/*      -                                                                             - */
	printf(" -h --help\n");
	printf("        This help\n");
	printf(" --config [~/]<path to config file>\n");
	printf("        Give a config file to use. If it starts with '~/', path is at home dir.\n");
	printf("        Each line in config file is one option, '-' or '--' must not be given!\n");
	printf("        Default: '%s'\n", selected_config_file);
	printf(" --no-config\n");
	printf("        Even if a config file exists, don't use it.\n");
	logging_print_help();
	printf(" -k --kanal <channel>|list\n");
	printf(" -k --channel <channel>|list\n");
	printf("        Channel (German = Kanal) number of \"Sender\" (German = Transceiver)\n");
	printf("        Use 'list' to show all channels. (Not supported by all applications.)\n");
	print_help_sound();
	print_help_calls();
	printf("    --fast-math\n");
	printf("        Use fast math approximation for slow CPU / ARM based systems.\n");
	printf("    --write-rx-wave <file>\n");
	printf("        Write received audio to given wave file.\n");
	printf("    --write-tx-wave <file>\n");
	printf("        Write transmitted audio to given wave file.\n");
	printf("    --read-rx-wave <file>\n");
	printf("        Replace received audio by given wave file.\n");
	printf("    --read-tx-wave <file>\n");
	printf("        Replace transmitted audio by given wave file.\n");
	printf("    --start-time <seconds>\n");
	printf("        Batch runs (all samples from and to IQ files): the time of the first\n");
	printf("        sample, in seconds since 1970 UTC (default: now). The same time gives\n");
	printf("        the same output on every run (frame numbers, date and time sent).\n");
	wave_rec_print_help();
	printf("    --mobile-tones 0 | 1\n");
	printf("        Tones towards the mobile phone (the mirror of --tones): ringback tone while the\n");
	printf("        network alerts without audio, and the tone of the cause (busy, congestion, ...)\n");
	printf("        when the network refuses or ends a call of the phone without tones, if the radio\n");
	printf("        system can keep the call then (default = '%d').\n", mobile_tones);
	printf("    --tone-repeats <n>\n");
	printf("        Busy, congestion and other tones or announcements that we play when a call fails\n");
	printf("        are played this many times, then the call is cleared (default: %d).\n", call_tone_repeats);
	printf("    --tone-timeout <seconds>\n");
	printf("        But at most this long; tones sent by the network are waited for this long\n");
	printf("        (default: %.0f).\n", call_tone_timeout);
	print_help_echo_suppressor();
#ifdef HAVE_SDR
    if (allow_sdr) {
	printf("    --limesdr\n");
	printf("        Auto-select several required options for LimeSDR\n");
	printf("    --limesdr-mini\n");
	printf("        Auto-select several required options for LimeSDR Mini\n");
	sdr_config_print_help();
    }
#endif
	printf("\nNetwork specific options:\n");
}

void main_mobile_print_station_id(void)
{
	int i;

	if (!number_lengths)
		return;

	printf("\nstation_id: Give");
	for (i = 0; number_lengths[i].usage; i++) {
		printf(" %d", number_lengths[i].digits);
		if (number_lengths[i + 1].usage) {
			if (number_lengths[i + 2].usage)
				printf(",");
			else
				printf(" or");
		}
	}
	printf(" digits of station ID,\n");
	printf("        so you don't need to enter it for every start of this application.\n");
	for (i = 0; number_lengths[i].usage; i++)
		printf("        Give %d digits for %s.\n", number_lengths[i].digits, number_lengths[i].usage);
	if (number_prefixes) {
		for (i = 0; number_prefixes[i]; i++)
			printf("        You may use '%s' as prefix.\n", number_prefixes[i]);
	}
}

void main_mobile_print_hotkeys(void)
{
	printf("\n");
	printf("Press digits '0'..'9' and then 'd' key to dial towards mobile station.\n");
	printf("Press 'h' key to hangup.\n");
	printf("Press 'w' key to toggle display of RX wave form.\n");
	printf("Press 'c' key to toggle display of channel status.\n");
	printf("Press 'm' key to toggle display of measurement value.\n");
	printf("Press 'z' key to dump scheduler queue and next-decision state.\n");
#ifdef HAVE_SDR
    if (allow_sdr) {
	sdr_config_print_hotkeys();
    }
#endif
}

#define	OPT_CHANNEL		1000
#define	OPT_RX_GAIN		1001
#define	OPT_TX_GAIN		1002
#define	OPT_OSMO_CC		1003
#define	OPT_WRITE_RX_WAVE	1004
#define	OPT_WRITE_TX_WAVE	1005
#define	OPT_READ_RX_WAVE	1006
#define	OPT_READ_TX_WAVE	1007
#define	OPT_CALL_SAMPLERATE	1008
#define	OPT_CALL_BUFFER		1009
#define	OPT_FAST_MATH		1010
#define	OPT_NO_L16		1011
#define	OPT_START_TIME		1020
#define	OPT_REC_SPLIT_TIME	1021
#define	OPT_REC_SPLIT_SIZE	1022
#define	OPT_REC_SPLIT_ALIGN	1023
#define	OPT_NO_SPACE_CHECK	1024
#define	OPT_READ_SKIP_BAD	1025
#define	OPT_OVERWRITE		1026
#define	OPT_READ_CHANNELS	1027
#define	OPT_WRITE_CHANNELS	1028
#define	OPT_LIMESDR		1100
#define	OPT_LIMESDR_MINI	1101
#define	OPT_ECHO_SUPPRESSOR	2000
#define	OPT_ECHO_THRESHOLD	2001
#define	OPT_ECHO_ATTENUATION	2002
#define	OPT_ECHO_HANGOVER	2003
#define	OPT_ECHO_STATS		2004
#define	OPT_NO_ECHO_SUPPRESSOR	2009
#define	OPT_ECHO_DOUBLE_TALK	2039
#define	OPT_ECHO_DELAY		2005
#define	OPT_ECHO_ANALYSIS	2006
#define	OPT_ECHO_ANALYSIS_DURATION	2007
#define	OPT_HEADLESS		2008
#define	OPT_CONTROL		2013
#define	OPT_SUBSCRIBERS		2014
#define	OPT_TONE_REPEATS	2010
#define	OPT_TONE_TIMEOUT	2011
#define	OPT_MOBILE_TONES	2012

void main_mobile_add_options(void)
{
	option_add('h', "help", 0);
	option_add('v', "verbose", 1);
	option_add('k', "kanal", 1);
	option_add(OPT_CHANNEL, "channel", 1);
	option_add('a', "audio-device", 1);
	option_add('s', "samplerate", 1);
	option_add('i', "interval", 1);
	option_add('b', "buffer", 1);
	option_add('p', "pre-emphasis", 0);
	option_add('d', "de-emphasis", 0);
	option_add(OPT_RX_GAIN, "rx-gain", 1);
	option_add(OPT_TX_GAIN, "tx-gain", 1);
	option_add('e', "echo-test", 0);
	option_add('x', "osmocc-cross", 0);
	option_add('o', "osmocc-sock", 0);
	option_add(OPT_HEADLESS, "headless", 0);
	option_add(OPT_CONTROL, "control", 1);
	if (keep_subscribers)
		option_add(OPT_SUBSCRIBERS, "subscribers", 1);
	option_add(OPT_TONE_REPEATS, "tone-repeats", 1);
	option_add(OPT_TONE_TIMEOUT, "tone-timeout", 1);
	option_add(OPT_MOBILE_TONES, "mobile-tones", 1);
	option_add(OPT_OSMO_CC, "cc", 1);
	option_add(OPT_NO_L16, "no-l16", 0);
	option_add('c', "call-device", 1);
	option_add(OPT_CALL_SAMPLERATE, "call-samplerate", 1);
	option_add(OPT_CALL_BUFFER, "call-buffer", 1);
	option_add('t', "tones", 1);
	option_add('l', "loopback", 1);
	option_add('r', "realtime", 1);
	option_add(OPT_FAST_MATH, "fast-math", 0);
	option_add(OPT_WRITE_RX_WAVE, "write-rx-wave", 1);
	option_add(OPT_WRITE_TX_WAVE, "write-tx-wave", 1);
	option_add(OPT_READ_RX_WAVE, "read-rx-wave", 1);
	option_add(OPT_READ_TX_WAVE, "read-tx-wave", 1);
	option_add(OPT_START_TIME, "start-time", 1);
	option_add(OPT_REC_SPLIT_TIME, "rec-split-time", 1);
	option_add(OPT_REC_SPLIT_SIZE, "rec-split-size", 1);
	option_add(OPT_REC_SPLIT_ALIGN, "rec-split-align", 0);
	option_add(OPT_NO_SPACE_CHECK, "no-space-check", 0);
	option_add(OPT_READ_SKIP_BAD, "read-skip-bad", 0);
	option_add(OPT_OVERWRITE, "overwrite", 0);
	option_add(OPT_READ_CHANNELS, "read-channels", 1);
	option_add(OPT_WRITE_CHANNELS, "write-channels", 1);
	option_add(OPT_ECHO_SUPPRESSOR, "echo-suppressor", 0);
	option_add(OPT_ECHO_THRESHOLD, "echo-threshold", 1);
	option_add(OPT_ECHO_ATTENUATION, "echo-attenuation", 1);
	option_add(OPT_ECHO_HANGOVER, "echo-hangover", 1);
	option_add(OPT_ECHO_DOUBLE_TALK, "echo-double-talk", 1);
	option_add(OPT_ECHO_DELAY, "echo-delay", 1);
	option_add(OPT_ECHO_STATS, "echo-stats", 0);
	option_add(OPT_NO_ECHO_SUPPRESSOR, "no-echo-suppressor", 0);
	option_add(OPT_ECHO_ANALYSIS, "echo-analysis", 0);
	option_add(OPT_ECHO_ANALYSIS_DURATION, "echo-analysis-duration", 1);
#ifdef HAVE_SDR
	option_add(OPT_LIMESDR, "limesdr", 0);
	option_add(OPT_LIMESDR_MINI, "limesdr-mini", 0);
	sdr_config_add_options();
#endif
};

/* What an option group returns for an option that is not one of its own */
#define OPTION_NOT_HERE	2

/* An option of the sound card and its audio path; OPTION_NOT_HERE for an option of another group */
static int main_mobile_sound_option(int short_option, int argi, char **argv)
{
	double gain_db;

	switch (short_option) {
	case 'a':
		OPT_ARRAY(num_device, dsp_device, options_strdup(argv[argi]))
		break;
	case 's':
		dsp_samplerate = atoi(argv[argi]);
#ifdef HAVE_SDR
		sdr_config->samplerate_given = 1;
#endif
		break;
	case 'i':
		dsp_interval = atof(argv[argi]);
		if (dsp_interval < 0.1)
			dsp_interval = 0.1;
		if (dsp_interval > 10)
			dsp_interval = 10;
		break;
	case 'b':
		dsp_buffer = atoi(argv[argi]);
		break;
	case 'p':
		if (!uses_emphasis) {
			no_emph:
			fprintf(stderr, "This network does not use emphasis, please do not enable pre- or de-emphasis! Disable emphasis on transceiver, if possible.\n");
			return -EINVAL;
		}
		do_pre_emphasis = 1;
		break;
	case 'd':
		if (!uses_emphasis)
			goto no_emph;
		do_de_emphasis = 1;
		break;
	case OPT_RX_GAIN:
		gain_db = atof(argv[argi]);
		rx_gain = pow(10, gain_db / 20.0);
		break;
	case OPT_TX_GAIN:
		gain_db = atof(argv[argi]);
		tx_gain = pow(10, gain_db / 20.0);
		break;
	default:
		return OPTION_NOT_HERE;
	}

	return 1;
}

/* An option of the calls, the console and the control socket; OPTION_NOT_HERE for an option of another group */
static int main_mobile_call_option(int short_option, int argi, char **argv)
{
	switch (short_option) {
	case 'e':
		echo_test = 1;
		break;
	case 'x':
		use_osmocc_cross = 1;
		break;
	case 'o':
		use_osmocc_sock = 1;
		break;
	case OPT_SUBSCRIBERS:
		subscribers_file = options_strdup(argv[argi]);
		break;
	case OPT_CONTROL:
		control_where_asked = options_strdup(argv[argi]);
		break;
	case OPT_HEADLESS:
		headless = 1;
		break;
	case OPT_OSMO_CC:
		if (!strcasecmp(argv[argi], "help")) {
			osmo_cc_help();
			return 0;
		}
		if (cc_argc == MAX_CC_ARGS) {
			fprintf(stderr, "Too many osmo-cc args!\n");
			break;
		}
		cc_argv[cc_argc++] = options_strdup(argv[argi]);
		break;
	case OPT_NO_L16:
		no_l16 = 1;
		break;
	case 'c':
		call_device = options_strdup(argv[argi]);
		break;
	case OPT_CALL_SAMPLERATE:
		call_samplerate = atoi(argv[argi]);
		break;
	case OPT_CALL_BUFFER:
		call_buffer = atoi(argv[argi]);
		break;
	case 't':
		if (!strcmp(argv[argi], "list")) {
			g711_init();
			tones_print_set(call_toneset);
			printf("\nTowards the network (-t 1): ringback while the phone rings, the tone of the cause when the\n"
			       "phone does not answer or a call to it fails, until the caller hangs up.\n");
			printf("Towards the phone (--mobile-tones 1): ringback while the network alerts without audio, the\n"
			       "tone of the cause when the network refuses or ends a call of the phone without tones,\n"
			       "%d times (--tone-repeats), at most %.0f s (--tone-timeout).\n", call_tone_repeats, call_tone_timeout);
			printf("This system: %s\n", call_mobile_tone_note ? call_mobile_tone_note() : "not described");
			return 0;
		}
		send_patterns = atoi(argv[argi]);
		break;
	case OPT_MOBILE_TONES:
		mobile_tones = atoi(argv[argi]);
		break;
	case OPT_TONE_REPEATS:
		call_tone_repeats = atoi(argv[argi]);
		if (call_tone_repeats < 1)
			call_tone_repeats = 1;
		break;
	case OPT_TONE_TIMEOUT:
		call_tone_timeout = atof(argv[argi]);
		if (call_tone_timeout < 1.0)
			call_tone_timeout = 1.0;
		break;
	default:
		return OPTION_NOT_HERE;
	}

	return 1;
}

/* An option of the wave files or the start time of a batch; OPTION_NOT_HERE for an option of another group */
static int main_mobile_wave_option(int short_option, int argi, char **argv)
{
	switch (short_option) {
	case OPT_WRITE_RX_WAVE:
		write_rx_wave = options_strdup(argv[argi]);
		break;
	case OPT_WRITE_TX_WAVE:
		write_tx_wave = options_strdup(argv[argi]);
		break;
	case OPT_READ_RX_WAVE:
		/* more than once: a list; the command line replaces the config file's */
		read_rx_wave = wave_name_option(read_rx_wave, argv, argi, &read_rx_wave_source);
		break;
	case OPT_READ_TX_WAVE:
		read_tx_wave = wave_name_option(read_tx_wave, argv, argi, &read_tx_wave_source);
		break;
	case OPT_START_TIME:
		sample_clock_set_start(atof(argv[argi]));
		start_time_given = 1;
		break;
	case OPT_REC_SPLIT_TIME:
		if (wave_rec_option(WAVE_REC_OPT_SPLIT_TIME, argv[argi]) < 0)
			return -EINVAL;
		break;
	case OPT_REC_SPLIT_SIZE:
		if (wave_rec_option(WAVE_REC_OPT_SPLIT_SIZE, argv[argi]) < 0)
			return -EINVAL;
		break;
	case OPT_REC_SPLIT_ALIGN:
		wave_rec_option(WAVE_REC_OPT_SPLIT_ALIGN, NULL);
		break;
	case OPT_NO_SPACE_CHECK:
		wave_rec_option(WAVE_REC_OPT_NO_SPACE_CHECK, NULL);
		break;
	case OPT_READ_CHANNELS:
		if (wave_rec_option(WAVE_REC_OPT_READ_CHANNELS, argv[argi]) < 0)
			return -EINVAL;
		break;
	case OPT_WRITE_CHANNELS:
		if (wave_rec_option(WAVE_REC_OPT_WRITE_CHANNELS, argv[argi]) < 0)
			return -EINVAL;
		break;
	case OPT_OVERWRITE:
		wave_rec_option(WAVE_REC_OPT_OVERWRITE, NULL);
		break;
	case OPT_READ_SKIP_BAD:
		wave_rec_option(WAVE_REC_OPT_READ_SKIP_BAD, NULL);
		break;
	default:
		return OPTION_NOT_HERE;
	}

	return 1;
}

/* An option of the echo suppressor and the echo analysis; OPTION_NOT_HERE for an option of another group */
static int main_mobile_echo_option(int short_option, int argi, char **argv)
{
	switch (short_option) {
	case OPT_ECHO_SUPPRESSOR:
		echo_suppressor_config.enabled = 1;
		break;
	case OPT_NO_ECHO_SUPPRESSOR:
		echo_suppressor_config.enabled = 0;
		break;
	case OPT_ECHO_THRESHOLD:
		echo_suppressor_config.threshold_db = atof(argv[argi]);
		fprintf(stderr, "Echo suppressor threshold set to %.1f dB\n", echo_suppressor_config.threshold_db);
		break;
	case OPT_ECHO_ATTENUATION:
		echo_suppressor_config.attenuation_db = atof(argv[argi]);
		fprintf(stderr, "Echo suppressor attenuation set to %.1f dB\n", echo_suppressor_config.attenuation_db);
		break;
	case OPT_ECHO_HANGOVER:
		echo_suppressor_config.hangover_ms = atoi(argv[argi]);
		fprintf(stderr, "Echo suppressor hangover set to %d ms\n", echo_suppressor_config.hangover_ms);
		break;
	case OPT_ECHO_DOUBLE_TALK:
	{
		char *end;
		double db = strtod(argv[argi], &end);

		if (end == argv[argi] || *end || !(db >= 0.0 && db <= 80.0)) {
			fprintf(stderr, "--echo-double-talk: 0 .. 80 dB, not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		echo_suppressor_config.doubletalk_threshold_db = db;
		break;
	}
	case OPT_ECHO_DELAY:
		echo_suppressor_config.echo_delay_ms = atoi(argv[argi]);
		echo_suppressor_config.echo_delay_given = 1;
		if (echo_suppressor_config.echo_delay_ms < 0)
			echo_suppressor_config.echo_delay_ms = 0;
		if (echo_suppressor_config.echo_delay_ms > ECHO_DELAY_MAX_MS)
			echo_suppressor_config.echo_delay_ms = ECHO_DELAY_MAX_MS;
		fprintf(stderr, "Echo suppressor SDR delay set to %d ms\n", echo_suppressor_config.echo_delay_ms);
		break;
	case OPT_ECHO_STATS:
		echo_suppressor_config.stats_enabled = 1;
		break;
	case OPT_ECHO_ANALYSIS:
		echo_analysis = 1;
		break;
	case OPT_ECHO_ANALYSIS_DURATION:
		echo_analysis_duration = atoi(argv[argi]);
		if (echo_analysis_duration < 1)
			echo_analysis_duration = 1;
		break;
	default:
		return OPTION_NOT_HERE;
	}

	return 1;
}

int main_mobile_handle_options(int short_option, int argi, char **argv)
{
	int rc;

	switch (short_option) {
	case 'h':
		print_help(argv[0]);
		return 0;
	case 'v':
		rc = parse_logging_opt(argv[argi]);
		if (rc > 0)
			return 0;
		if (rc < 0) {
			fprintf(stderr, "Failed to parse logging option, please use -h for help.\n");
			return rc;
		}
		break;
	case 'k':
	case OPT_CHANNEL:
		OPT_ARRAY(num_kanal, kanal, argv[argi])
		break;
	case 'l':
		loopback = atoi(argv[argi]);
		break;
	case 'r':
		rt_prio = atoi(argv[argi]);
		break;
	case OPT_FAST_MATH:
		fast_math = 1;
		break;
#ifdef HAVE_SDR
	case OPT_LIMESDR:
		if (allow_sdr) {
			char *argv_lime[] = { argv[0],
				"--sdr-soapy",
				"--sdr-device-args", "driver=lime",
				"--sdr-rx-antenna", "LNAL",
				"--sdr-rx-gain", "30",
				"--sdr-tx-gain", "30",
				"--sdr-samplerate", "5000000",
				"--sdr-bandwidth", "15000000",
				"-s", "200000",
			};
			int argc_lime = sizeof(argv_lime) / sizeof (*argv_lime);
			return options_command_line(argc_lime, argv_lime, main_mobile_handle_options);
		}
		break;
	case OPT_LIMESDR_MINI:
		if (allow_sdr) {
			char *argv_lime[] = { argv[0],
				"--sdr-soapy",
				"--sdr-device-args", "driver=lime",
				"--sdr-rx-antenna", "LNAW",
				"--sdr-tx-antenna", "BAND2",
				"--sdr-rx-gain", "25",
				"--sdr-tx-gain", "30",
				"--sdr-samplerate", "5000000",
				"--sdr-bandwidth", "15000000",
				"-s", "200000",
			};
			int argc_lime = sizeof(argv_lime) / sizeof (*argv_lime);
			return options_command_line(argc_lime, argv_lime, main_mobile_handle_options);
		}
		break;
#endif
	default:
		rc = main_mobile_sound_option(short_option, argi, argv);
		if (rc == OPTION_NOT_HERE)
			rc = main_mobile_call_option(short_option, argi, argv);
		if (rc == OPTION_NOT_HERE)
			rc = main_mobile_wave_option(short_option, argi, argv);
		if (rc == OPTION_NOT_HERE)
			rc = main_mobile_echo_option(short_option, argi, argv);
		if (rc != OPTION_NOT_HERE)
			return rc;
#ifdef HAVE_SDR
		if (allow_sdr)
			return sdr_config_handle_options(short_option, argi, argv);
#endif
		return -EINVAL;
	}

	return 1;
}

/* global variable to quit main loop */
int quit = 0;

/* SIGUSR1: the clock status (main loop) */
static volatile sig_atomic_t clock_report_asked;

void sighandler(int sigset)
{
	/* SIGHUP: every recording goes on in a new file (log rotation) */
	if (sigset == SIGHUP) {
		wave_rec_rotate_all();
		return;
	}
	if (sigset == SIGPIPE)
		return;
	if (sigset == SIGUSR1) {
		clock_report_asked = 1;
		return;
	}

	printf("Signal received: %d\n", sigset);

	quit = 1;
}

static int get_char()
{
	struct timeval tv = {0, 0};
	fd_set fds;
	char c = 0;
	int __attribute__((__unused__)) rc;

	FD_ZERO(&fds);
	FD_SET(0, &fds);
	select(0+1, &fds, NULL, NULL, &tv);
	if (FD_ISSET(0, &fds)) {
		rc = read(0, &c, 1);
		return c;
	} else
		return -1;
}

/* a recording failed (disk full, write error): the loop ends, the exit status is 1 */
static int *wave_quit;
static void wave_fatal(int __attribute__((unused)) error)
{
	if (wave_quit)
		*wave_quit = 1;
}

/* Options that cannot be used together. Returns -1 when the program cannot start with them */
static int main_mobile_check_modes(void)
{
	/* check OSMO-CC support */
	if (use_osmocc_cross && num_kanal == 1) {
		fprintf(stderr, "You selected built-in call forwarding, but only channel is used. Does this makes sense?\n");
		return -1;
	}
	if (use_osmocc_sock && use_osmocc_cross) {
		fprintf(stderr, "You selected OSMO-CC socket interface and built-in call forwarding, but only one can be selected.\n");
		return -1;
	}
	if (echo_test && call_device[0]) {
		fprintf(stderr, "You selected call device (headset) and echo test, but only one can be selected.\n");
		return -1;
	}
	if (echo_test && echo_analysis) {
		fprintf(stderr, "You selected echo test and echo analysis, but only one can be selected.\n");
		return -1;
	}
	if (echo_analysis && call_device[0]) {
		fprintf(stderr, "You selected call device (headset) and echo analysis, but only one can be selected.\n");
		return -1;
	}
	if (use_osmocc_sock && call_device[0]) {
		fprintf(stderr, "You selected OSMO-CC socket interface, but it cannot be used with call device (headset).\n");
		return -1;
	}
	if (use_osmocc_cross && call_device[0]) {
		fprintf(stderr, "You selected built-in call forwarding, but it cannot be used with call device (headset).\n");
		return -1;
	}
	if (use_osmocc_sock && echo_test) {
		fprintf(stderr, "You selected OSMO-CC socket interface, but it cannot be used with echo test.\n");
		return -1;
	}
	if (use_osmocc_sock && echo_analysis) {
		fprintf(stderr, "You selected OSMO-CC socket interface, but it cannot be used with echo analysis.\n");
		return -1;
	}
	if (use_osmocc_cross && echo_test) {
		fprintf(stderr, "You selected built-in call forwarding, but it cannot be used with echo test.\n");
		return -1;
	}
	if (use_osmocc_cross && echo_analysis) {
		fprintf(stderr, "You selected built-in call forwarding, but it cannot be used with echo analysis.\n");
		return -1;
	}

	return 0;
}

/* Whether the run is a batch (time follows the samples); the clock and the wave files are set for it */
static int main_mobile_batch(void)
{
	int batch;

	/* Batch: every sample from and to files (the IQ wave device, or no audio
	 * device - -a none: the audio wave files only -, no SDR, no call socket).
	 * Time is the sample count and the loop runs as fast as the CPU allows;
	 * nothing is interactive (no keyboard, no displays, no sound card on the
	 * call side). */
	/* (headless stays real time, as with the socket it had before) */
	batch = (iq_wave_is_active() || sender_audio_none()) && !use_sdr && !use_osmocc_sock && !headless;
#ifdef HAVE_SDR
	/* an IQ file device read as fast as the channels take it: the same, its samples advance the
	 * clock (from the file's start time, unless --start-time) */
	if (use_sdr && sdr_file_fast()) {
		batch = 1;
		if (sdr_file_rx_start_time() > 0.0 && !start_time_given)
			sample_clock_set_start(sdr_file_rx_start_time());
		sdr_file_set_clock(sample_clock_advance);
	}
#endif
	/* the WAV files (IQ and audio) wait instead of dropping samples */
	if (batch)
		wave_set_blocking(1);

	return batch;
}

/* The objects of the control socket (SDR, channels, calls, subscribers, settings) and its start */
static void main_mobile_control_start(const char *name)
{
#ifdef HAVE_SDR
	sender_t *sender;

	/* the senders on an SDR are channels of one instance */
	for (sender = use_sdr ? sender_head : NULL; sender; sender = sender->next) {
		if (!sender->master && sender->audio && sender->audio_open == sdr_open) {
			sdr_control_add(sender->audio);
			break;
		}
	}
#endif
	if (name)
		channels_control_add(name, directions_tx, directions_rx);
	if (name && !no_calls)
		calls_control_add(name);
	if (name && keep_subscribers)
		subscribers_open(name, (sample_clock_active() && !subscribers_file) ? "none" : subscribers_file);
	/* the program runs without the socket, too */
	config_control_add();
	control_start(program_invocation_short_name, PACKAGE_VERSION, control_where_asked);
}

#ifdef HAVE_SDR
/* The SDR in a pass of the main loop: a failed or ended device, the device's clock. Returns 1 when the loop ends */
static int main_mobile_sdr_poll(int *quit)
{
	/* the SDR cannot go on (a hard failure): stop the normal way (the
	 * channels and the device closed), the exit code tells why */
	if (use_sdr && !main_mobile_exit_code && (main_mobile_exit_code = sdr_fatal())) {
		LOGP(DSENDER, LOGL_ERROR, "The SDR cannot go on, quitting with exit code %d.\n", main_mobile_exit_code);
		sdr_control_fatal(main_mobile_exit_code);
		*quit = 1;
		return 1;
	}
	/* an IQ file device played out: the normal end (exit 0) */
	if (use_sdr && sdr_finished()) {
		LOGP(DSENDER, LOGL_NOTICE, "The IQ file device has ended (read, or the time written), quitting.\n");
		*quit = 1;
		return 1;
	}
	/* the device's clock: a copy of what libsdr's control thread read (once a second,
	 * lock changes logged), the monitor */
	if (use_sdr) {
		sdr_clock_poll();
		clock_monitor_poll();
		if (clock_report_asked) {
			clock_report_asked = 0;
			clock_monitor_report();
		}
	}

	return 0;
}
#endif

/* A key of the main loop: quit, the displays, the dumps. Returns 1 when the key was one of them */
static int main_mobile_hotkey(int c, int *quit)
{
	switch (c) {
	case 3:
		/* quit */
		printf("CTRL+c received, quitting!\n");
		*quit = 1;
		return 1;
	case 'w':
		/* toggle wave display */
		display_status_on(0);
		display_measurements_on(0);
#ifdef HAVE_SDR
		display_iq_on(0);
		display_spectrum_on(0);
#endif
		display_wave_on(-1);
		return 1;
	case 'c':
		/* toggle call state display */
		display_wave_on(0);
		display_measurements_on(0);
#ifdef HAVE_SDR
		display_iq_on(0);
		display_spectrum_on(0);
#endif
		display_status_on(-1);
		return 1;
	case 'm':
		/* toggle measurements display */
		display_wave_on(0);
		display_status_on(0);
#ifdef HAVE_SDR
		display_iq_on(0);
		display_spectrum_on(0);
#endif
		display_measurements_on(-1);
		return 1;
#ifdef HAVE_SDR
	case 'q':
		/* toggle IQ display */
		if (!use_sdr)
			return 1;
		display_wave_on(0);
		display_status_on(0);
		display_measurements_on(0);
		display_spectrum_on(0);
		display_iq_on(-1);
		return 1;
	case 's':
		/* toggle spectrum display */
		if (!use_sdr)
			return 1;
		display_wave_on(0);
		display_status_on(0);
		display_measurements_on(0);
		display_iq_on(0);
		display_spectrum_on(-1);
		return 1;
#endif
	case 'i':
		/* dump info */
		dump_info();
		return 1;
	case 'z':
		/* dump scheduler / decoder state (system-specific) */
		dump_scheduler_hotkey();
		return 1;
#ifdef HAVE_SDR
	case 'b':
		calibrate_bias();
		return 1;
#endif
	}

	return 0;
}

#ifdef HAVE_SDR
/* The SDR configured; without an SDR the names of the IQ wave files. Returns -1 when the program cannot start */
static int main_mobile_sdr_configure(void)
{
	int rc;

	rc = sdr_configure(dsp_samplerate);
	if (rc < 0)
		return -1;
	/* IQ recordings without an SDR: the IQ wave virtual device (reading a file: --sdr-rx-file,
	 * the IQ file device) */
	if (!use_sdr && sdr_config) {
		if (sdr_config->write_iq_rx_wave)
			iq_write_rx_wave = sdr_config->write_iq_rx_wave;
		if (sdr_config->write_iq_tx_wave)
			iq_write_tx_wave = sdr_config->write_iq_tx_wave;
	}

	return 0;
}
#endif

/* The console (without the call socket) and the call control instance. Returns -1 when the program cannot start */
static int main_mobile_call_start(const char *name, const char *station_id, int batch)
{
	int rc;

	/* init OSMO-CC */
	if (!use_osmocc_sock && headless)
		console_set_no_tty();
	if (!use_osmocc_sock)
		console_init((batch || headless) ? "" : call_device, call_samplerate, call_buffer, loopback, echo_test, echo_analysis, echo_analysis_duration, number_digits, number_lengths, station_id);

	/* init call control instance */
	rc = call_init(name, (use_osmocc_sock) ? send_patterns : 0, release_on_disconnect, use_osmocc_sock, cc_argc, cc_argv, no_l16, call_toneset);
	if (rc < 0) {
		fprintf(stderr, "Failed to create call control instance. Quitting!\n");
		return -1;
	}

	return 0;
}

/* The sound devices of the radio and of the console opened. Returns -1 when the program cannot start */
static int main_mobile_audio_open(int buffer_size, int batch)
{
	/* the sound card to the radio: the TX feed's priority, checked at the start (one log line;
	 * an SDR does it in sdr_open(), docs/SDR-BACKEND.md "Real-time priority") */
	if (!use_sdr && !batch && !sender_audio_none() && !iq_wave_is_active()) {
		int mode = RADIO_PRIORITY_RT;
#ifdef HAVE_SDR
		if (sdr_config)
			mode = sdr_config->realtime;
#endif
		radio_priority_start(DSENDER, "sound card", mode, 1);
	}

	/* open audio */
	if (sender_open_audio(buffer_size, dsp_interval))
		return -1;
	if (console_open_audio(buffer_size, dsp_interval))
		return -1;

	return 0;
}

/* The real-time priority of the process (--realtime). Returns -1 when the program cannot start */
static int main_mobile_realtime(void)
{
	/* real time priority */
	if (rt_prio > 0) {
		struct sched_param schedp;
		int rc;

		memset(&schedp, 0, sizeof(schedp));
		schedp.sched_priority = rt_prio;
		rc = sched_setscheduler(0, SCHED_RR, &schedp);
		if (rc) {
			fprintf(stderr, "Error setting SCHED_RR with prio %d\n", rt_prio);
			return -1;
		}
	}

	return 0;
}

/* The events of a pass of the main loop: call control, sockets and timers, the console (key c), the control socket */
static void main_mobile_events(int c, void (*myhandler)(void), int no_tty)
{
	int work;

	/* handle all handlers until no more events */
	do {
		work = 0;
		work |= osmo_cc_handle();
		work |= osmo_select_main(1);
	} while (work);

	if (!use_osmocc_sock)
		process_console(c);

	if (myhandler)
		myhandler();

	calls_control_poll();
	subscribers_poll();
	channels_control_poll(control_time());
	control_poll(control_time());

	if (!no_tty)
		display_measurements(dsp_interval / 1000.0);
}

/* Loop through all transceiver instances of one network. */
void main_mobile_loop(const char *name, int *quit, void (*myhandler)(void), const char *station_id)
{
	int buffer_size;
	sender_t *sender;
	double last_time_call = 0, begin_time, now, sleep;
	double loop_start = 0.0, loop_longest = 0.0;
	unsigned long loop_passes = 0, loop_over_1ms = 0, loop_over_2ms = 0, loop_over_5ms = 0;
	struct termios term, term_orig;
	int num_chan, i;
	int c;
	int batch, no_tty;

	main_mobile_loop_entered = 1;

	if (!got_init) {
		fprintf(stderr, "main_mobile_init was not called, please fix!\n");
		abort();
	}

	/* the DSP runs in this thread (and the ones created from it): denormals off, a filter decaying into
	 * silence is many times slower with them */
	sample_fpu_denormals_off();

	/* a failed recording ends the program */
	wave_quit = quit;
	wave_set_fatal_handler(wave_fatal);

	/* station id preset */
	if (station_id)
		station_id = mobile_number_remove_prefix(station_id);

	/* size of dsp buffer in samples */
	buffer_size = dsp_samplerate * dsp_buffer / 1000;

	/* headless: no console, calls go through the socket (or the built-in
	 * forwarding between mobiles); a network without calls (pagers) keeps
	 * the internal console without its terminal and opens no socket */
	if (headless && !use_osmocc_cross && !no_calls)
		use_osmocc_sock = 1;

	if (main_mobile_check_modes() < 0)
		return;

	/* OSMO-CC crossover */
	if (use_osmocc_cross) {
		use_osmocc_sock = 1;
		call_cross = 1;
		cc_argc = 0;
		cc_argv[cc_argc++] = options_strdup("local 127.0.0.1:4200");
		cc_argv[cc_argc++] = options_strdup("remote 127.0.0.1:4200");
	}

#ifdef HAVE_SDR
	if (main_mobile_sdr_configure() < 0)
		return;
#endif

	batch = main_mobile_batch();
	/* no terminal use (keyboard, banner, displays) */
	no_tty = batch || headless;

	if (main_mobile_call_start(name, station_id, batch) < 0)
		return;

	if (main_mobile_audio_open(buffer_size, batch) < 0)
		return;

	/* alloc memory for audio processing */
	for (num_chan = 0, sender = sender_head; sender; num_chan++, sender = sender->next);
	sample_t *samples[num_chan];
	uint8_t *powers[num_chan];
	for (i = 0; i < num_chan; i++) {
		samples[i] = calloc(buffer_size, sizeof(**samples));
		powers[i] = calloc(buffer_size, sizeof(**powers));
	}

	if (main_mobile_realtime() < 0)
		return;

	if (!loopback && !no_tty)
		print_aaimage();

	/* prepare terminal (not in batch or headless: no keyboard) */
	if (!no_tty) {
		tcgetattr(0, &term_orig);
		term = term_orig;
		term.c_lflag &= ~(ISIG|ICANON|ECHO);
		term.c_cc[VMIN]=1;
		term.c_cc[VTIME]=2;
		tcsetattr(0, TCSANOW, &term);
	}

	/* catch signals */
	signal(SIGINT, sighandler);
	signal(SIGHUP, sighandler);
	signal(SIGTERM, sighandler);
	signal(SIGPIPE, sighandler);
	signal(SIGUSR1, sighandler);

	if (batch) {
		sample_clock_start();
		LOGP(DSENDER, LOGL_NOTICE, "Batch: all samples from and to files, time follows the samples, not the wall clock.\n");
	}

	main_mobile_control_start(name);

	/* start streaming */
	if (sender_start_audio())
		*quit = 1;
	if (console_start_audio())
		*quit = 1;
	main_mobile_ran = !*quit;

#ifdef HAVE_SDR
	/* the device's clock against the PC's: what the protocol needs */
	if (use_sdr)
		clock_monitor_start(name, sender_head ? sender_head->sendefrequenz : 0.0);
#endif

	while(!(*quit)) {
		begin_time = get_time();

#ifdef HAVE_SDR
		if (main_mobile_sdr_poll(quit))
			break;
#endif

		/* process sound of all transceivers */
		for (sender = sender_head; sender; sender = sender->next) {
			/* do not process audio for an audio slave, since it is done by audio master */
			if (sender->master) /* if master is set, we are an audio slave */
				continue;
			process_sender_audio(sender, quit, samples, powers, buffer_size);
		}

		/* process audio for call instances */
		now = get_time();
		if (now - last_time_call >= 0.1)
			last_time_call = now;
		if (now - last_time_call >= 0.020) {
			last_time_call += 0.020;
			/* call clock every 20ms */
			call_clock();
		}

next_char:
		c = (no_tty) ? -1 : get_char();
		if (main_mobile_hotkey(c, quit))
			goto next_char;

		main_mobile_events(c, myhandler, no_tty);

		now = get_time();

		/* how long a pass took (what blocks the loop delays the TX feed): the longest after
		 * the first 5 s (the start), at the end */
		if (!loop_start)
			loop_start = begin_time;
		if (begin_time - loop_start >= 5.0) {
			loop_passes++;
			if (now - begin_time > loop_longest)
				loop_longest = now - begin_time;
			if (now - begin_time > 0.001)
				loop_over_1ms++;
			if (now - begin_time > 0.002)
				loop_over_2ms++;
			if (now - begin_time > 0.005)
				loop_over_5ms++;
		}

		/* sleep interval:
		 * When using SDR, the write thread's send() is the real pacemaker.
		 * Use a short yield (100us) instead of the full dsp_interval to keep
		 * the TX ring buffer fed and prevent deficit accumulation from
		 * usleep overshoot.  For sound card mode, keep the original interval
		 * since there is no write thread pacemaker. */
		if (batch) {
			/* files only: no pacing, the CPU is the limit */
			sleep = 0.0;
		} else if (use_sdr) {
			sleep = 0.0001 - (now - begin_time);
		} else {
			sleep = (dsp_interval / 1000.0) - (now - begin_time);
		}
		if (sleep > 0) {
			usleep(sleep * 1000000.0);
		}

//		now = get_time();
//		printf("duration =%.6f\n", now - begin_time);
	}

	if (loop_passes)
		LOGP(DSENDER, LOGL_INFO, "Main loop: %lu passes after the first 5 s, the longest %.2f ms; over 1 ms %lu, over 2 ms %lu, over 5 ms %lu.\n",
		     loop_passes, loop_longest * 1e3, loop_over_1ms, loop_over_2ms, loop_over_5ms);
	if (!main_mobile_exit_code && (sender_start_failed || !main_mobile_ran || wave_fatal_error()))
		control_exit_code(1);
	control_stop();
	channels_control_remove();
	calls_control_remove();
	subscribers_close();
#ifdef HAVE_SDR
	sdr_control_remove();
	clock_monitor_stop();
#endif
	/* the NTP helper (the clock monitor's, or a protocol's own check): 1 s at most */
	clock_ntp_stop();

	/* reset signals */
	signal(SIGINT, SIG_DFL);
	signal(SIGHUP, SIG_DFL);
	signal(SIGUSR1, SIG_DFL);
	signal(SIGTERM, SIG_DFL);
	signal(SIGPIPE, SIG_DFL);

	for (i = 0; i < num_chan; i++) {
		free(samples[i]);
		free(powers[i]);
	}

	/* reset terminal */
	if (!no_tty)
		tcsetattr(0, TCSANOW, &term_orig);

	/* reset real time prio */
	if (rt_prio > 0) {
		struct sched_param schedp;

		memset(&schedp, 0, sizeof(schedp));
		schedp.sched_priority = 0;
		sched_setscheduler(0, SCHED_OTHER, &schedp);
	}

	//* cleanup call control */
	call_exit();

	/* cleanup console */
	if (!use_osmocc_sock)
		console_cleanup();
}

