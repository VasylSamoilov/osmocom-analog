/* selcall main (selective calling; today German BOS 5-Ton-Folge)
 *
 * (C) 2021 by Andreas Eversberg <jolly@eversberg.eu>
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
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/main_mobile.h"
#include "../libfm/fm.h"
#include "../liboptions/options.h"
#include "selcall.h"
#include "dsp.h"

static int tx = 0;		/* we transmit */
static int rx = 0;		/* we receive */
static double max_deviation = 4000;
static double signal_deviation = 2400;
static const char *funktion_arg = "feuer";	/* -F, resolved after the options (the plan) */
static enum selcall_funktion funktion;
static double siren_f1, siren_f2;
static enum bos_plan plan = BOS_PLAN_DE;
static uint32_t scan_from = 0;
static uint32_t scan_to = 0;
static int scan_single = 0;
static struct selcall_squelch squelch = { .open_time = 30.0 };
static const struct tone_system *tone_sys = NULL;	/* -Y: one tone set for TX and RX */
static const struct twotone_format *tt_fmt = NULL;	/* -Y: or a two-tone format */
static const char *tt_plan = NULL;			/* --code-plan */
static int tt_diagonal = TWOTONE_DIAGONAL_PLAN;		/* --diagonal */
static const char *ani = NULL;				/* --ani (trailing) */
static int dtmf = 0;					/* -Y dtmf */
static const struct tone_paging *paging = NULL;		/* -Y: or a 5/6-tone paging framing */
static int paging_preamble = 0;				/* --preamble */
static int paging_dual = 0;				/* --dual-address */
static int m257 = 0;					/* -Y m257 */
static int call_digits = 0;				/* --digits: another call length */
static double tone_period = 0.0;			/* --tone-period: another tone period (ms) */
static double dtmf_min_ms = 0.0;			/* --dtmf-min: shortest DTMF digit (0 = SELCALL_DTMF_MIN_MS) */

void print_help(const char *arg0)
{
	main_mobile_print_help(arg0, "-k <kanal> | -k list");
	/*      -                                                                             - */
	printf(" -T --tx\n");
	printf("        Transmit 5-tones on given channel, to page a receiver. (default)\n");
	printf(" -R --rx\n");
	printf("        Receive 5-tones on given channel, so we are the receiver.\n");
	printf("        If none of the options -T nor -R is given, only transmitter is enabled.\n");
	printf(" -D --deviation <KHz>\n");
	printf("        Choose deviation of FM signal (default %.0f KHz).\n", signal_deviation / 1000.0);
	printf(" -F --funktion ruf | feuer | probe | warnung | entwarnung | alarm | <f1>+<f2> | list\n");
	printf("        What follows a BOS call when 5 digits only are dialed: 'ruf' sends the\n");
	printf("        channel-busy tone and the caller speaks; the others a siren tone of the\n");
	printf("        plan (--plan), or any two tones (e.g. 675+1240). A 6th dialed digit\n");
	printf("        chooses it per call: 0 = ruf, 1..5 = the plan's siren tones. 'list'\n");
	printf("        shows the siren tones with their sources. (default %s)\n", funktion_arg);
	printf("    --plan de | at\n");
	printf("        Siren tones of the German (TR BOS) or the Austrian plan (default de).\n");
	printf(" -Y --system <tone set> | list\n");
	printf("        Sequential tone set to send and receive (e.g. zvei1, ccir1, eea, eia;\n");
	printf("        'list' shows every set with its tones and sources). A call is the\n");
	printf("        digits (and the set's special tones A-D, F) dialed; the second of two\n");
	printf("        equal digits is sent as the repeat tone. Without this option the\n");
	printf("        German BOS 5-Ton-Folge with its functions (-F) is sent, and the\n");
	printf("        receiver listens to every set at once (and to the siren tone or the\n");
	printf("        channel-busy tone after a ZVEI-1 call), to two-tone pages, long tones\n");
	printf("        and 1750 Hz bursts.\n");
	printf("        Or a two-tone paging format (qc2, ge99, nec-a, reach-fast, qc1 ...):\n");
	printf("        a call is the pager's number in the code plan (--code-plan), 3 digits\n");
	printf("        (Quick Call I: 4 tones 0-9, A, B of the series).\n");
	printf("        Or m257, maritime selective calling (ITU-R M.257-3): a call is the\n");
	printf("        ship's code (5 figures, sent twice), the code and 4 figures (the\n");
	printf("        coast station, or 00 and the VHF channel to reply on), or '*' (the\n");
	printf("        all ships call).\n");
	printf("        Or 5/6-tone paging (eia-paging, eia-paging-motorola, ccir-paging,\n");
	printf("        zvei-paging, eea-paging):\n");
	printf("        a call is the 5-digit address, then 1 or 2 (first or second address,\n");
	printf("        the X tone) if wanted.\n");
	printf("    --dtmf-min <ms>\n");
	printf("        With -Y dtmf: the shortest DTMF digit read (10..40 ms; default 30;\n");
	printf("        ITU-T Q.24 asks 40). Fast radio encoders send 20..30 ms digits: use\n");
	printf("        25 or less for them (20 ms digits: 12); speech is read as digits more\n");
	printf("        often when it is short.\n");
	printf("    --digits <n>\n");
	printf("        With a tone set (-Y): calls of n digits (2..%d) instead of the set's\n", TONE_MAX_DIGITS);
	printf("        length (e.g. Swissphone pagers: 0..6 tones): dialed, and the shortest\n");
	printf("        sequence the receiver reports.\n");
	printf("    --tone-period <ms>\n");
	printf("        With a tone set (-Y): its tones this long (20..100 ms) instead of the\n");
	printf("        set's period, sent and read (Orca, Kenwood: any set at 20, 33, 40, 50,\n");
	printf("        60, 70 or 100 ms); the timing tolerance scales with it.\n");
	printf("    --preamble\n");
	printf("        5/6-tone paging: a call begins with the preamble digit (690 ms; the\n");
	printf("        pagers' battery save).\n");
	printf("    --dual-address\n");
	printf("        5/6-tone paging: Zetron's 'dual addressing': a call is the 5-digit\n");
	printf("        number only; an even number is sent as it is (first address), an odd\n");
	printf("        one as the even address below it and the X tone (second address).\n");
	printf("        The receiver reports such a page by the odd number.\n");
	printf("    --code-plan <plan>\n");
	printf("        The code plan of a two-tone format (Motorola B..W, Y, MT, GE, REACH,\n");
	printf("        Motorola's GENERAL, METRO, B-ALT..W-ALT, MP-BW..MP-LM ...; '-Y list'),\n");
	printf("        or the series of Quick Call I (A, B, Z). Default: GE for ge99,\n");
	printf("        REACH for reach-*, A for qc1, Z for subaudible, else B.\n");
	printf("    --ani <ID>\n");
	printf("        PTT-ID (ANI): the caller's own ID, sent when the caller hangs up,\n");
	printf("        before the transmitter goes off (trailing ANI: Tait T2000, MaxTrac\n");
	printf("        'end of a transmission'). With a tone set (-Y) its tones, as many as\n");
	printf("        a call's (Tait 'ANI Sequence'); with -Y dtmf 1 to 16 DTMF digits\n");
	printf("        (MaxTrac 'PTT-ID' 8, Kenwood TK-8180 16). No leading ID: every\n");
	printf("        transmission here begins with a call, a separate message (after it\n");
	printf("        the ID would join it).\n");
	printf("    --diagonal on | off\n");
	printf("        Two-tone: a call whose block uses one tone group for both tones and\n");
	printf("        whose last two digits are equal (the same tone twice) is sent with\n");
	printf("        the group's diagonal tone as tone A (on), or is the group call: the\n");
	printf("        tone alone, as long as the format's group call (off; Zetron 15P\n");
	printf("        'diAG'). Default: off in Motorola's own plans GENERAL, MODGEN, METRO,\n");
	printf("        MET, MP-* (TLE-79 p.9: B255, Metro-Page 1244 = 8 s of tone B), on in\n");
	printf("        the others.\n");
	printf(" -S --scan <from> <to>\n");
	printf("        Scan through given IDs once (no repetition). This can be useful to find\n");
	printf("        the call sign of a vintage receiver. Note that scanning all BOS call\n");
	printf("        signs from 00000 through 99999 would take about 8.7 days.\n");
	printf("    --address <code>\n");
	printf("        Receive as the called radio (with -R): a call to this code opens the\n");
	printf("        squelch, the received audio goes to the listener (the console or the\n");
	printf("        call interface) as an incoming call, listen only. More than once for\n");
	printf("        more codes. The code is read in the set of -Y, without -Y as ZVEI-1\n");
	printf("        (BOS). It closes on a --close call, after --open-time, or when the\n");
	printf("        listener hangs up (Motorola 'Start/Stop Auto-Reset', Tait 'Radio\n");
	printf("        Monitor Reset').\n");
	printf("    --close <code>\n");
	printf("        A call to this code closes the squelch (more than once for more codes).\n");
	printf("    --open-time <seconds>\n");
	printf("        The squelch closes this long after the call (the radios' auto reset\n");
	printf("        timer, programmable there; default %.0f s, TR BOS's speaker time).\n", squelch.open_time);
	printf("    --scan-single\n");
	printf("        A test tool, in no standard: the scan sends each BOS call once, with\n");
	printf("        nothing after it (no repetition, no siren tone): a full scan takes\n");
	printf("        about 26.4 hours then.\n");
	main_mobile_print_station_id();
	main_mobile_print_hotkeys();
}

static void add_options(void)
{
	main_mobile_add_options();
	option_add('T', "tx", 0);
	option_add('R', "rx", 0);
	option_add('D', "deviation", 1);
	option_add('F', "funktion", 1);
	option_add('S', "scan", 2);
	option_add('Y', "system", 1);
	option_add(0x100, "plan", 1);
	option_add(0x101, "scan-single", 0);
	option_add(0x102, "address", 1);
	option_add(0x103, "close", 1);
	option_add(0x104, "open-time", 1);
	option_add(0x105, "code-plan", 1);
	option_add(0x106, "preamble", 0);
	option_add(0x107, "digits", 1);
	option_add(0x108, "dtmf-min", 1);
	option_add(0x109, "diagonal", 1);
	option_add(0x10a, "ani", 1);
	option_add(0x10c, "dual-address", 0);
	option_add(0x10d, "tone-period", 1);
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
		signal_deviation = atof(argv[argi]) * 1000.0;
		if (signal_deviation < 1000.0) {
			fprintf(stderr, "Given deviation is too low, use higher deviation.\n");
			return -EINVAL;
		}
		if (signal_deviation > max_deviation)
			max_deviation = signal_deviation;
		break;
	case 'F':
		if (!strcasecmp(argv[argi], "list")) {
			bos_pair_list();
			return 0;
		}
		funktion_arg = options_strdup(argv[argi]);
		break;
	case 0x100:
		if (!strcasecmp(argv[argi], "de"))
			plan = BOS_PLAN_DE;
		else if (!strcasecmp(argv[argi], "at"))
			plan = BOS_PLAN_AT;
		else {
			fprintf(stderr, "Plan '%s' unknown: de or at.\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case 0x101:
		scan_single = 1;
		break;
	case 0x102:
		if (squelch.num_address == SELCALL_MAX_ADDRESS) {
			fprintf(stderr, "At most %d addresses.\n", SELCALL_MAX_ADDRESS);
			return -EINVAL;
		}
		squelch.address[squelch.num_address++] = options_strdup(argv[argi]);
		break;
	case 0x103:
		if (squelch.num_close == SELCALL_MAX_ADDRESS) {
			fprintf(stderr, "At most %d close codes.\n", SELCALL_MAX_ADDRESS);
			return -EINVAL;
		}
		squelch.close[squelch.num_close++] = options_strdup(argv[argi]);
		break;
	case 0x104:
		squelch.open_time = atof(argv[argi]);
		if (squelch.open_time < 1.0) {
			fprintf(stderr, "--open-time: at least 1 s.\n");
			return -EINVAL;
		}
		break;
	case 'Y':
		if (!strcasecmp(argv[argi], "list")) {
			tone_system_list();
			twotone_list();
			printf("DTMF (-Y dtmf): ITU-T Q.23 tones; 101.4 ms tones, 50.7 ms interval, 0.5 s pretime (Motorola MaxTrac defaults).\n");
			return 0;
		}
		dtmf = !strcasecmp(argv[argi], "dtmf");
		m257 = !strcasecmp(argv[argi], "m257");
		paging = tone_paging_find(argv[argi]);
		tone_sys = dtmf ? NULL : m257 ? tone_system_find("ccir1") : paging ? tone_system_find(paging->set) : tone_system_find(argv[argi]);
		tt_fmt = (tone_sys || dtmf) ? NULL : twotone_format_find(argv[argi]);
		if (!tone_sys && !tt_fmt && !dtmf) {
			fprintf(stderr, "Tone set '%s' unknown, use '-Y list' to get the list.\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case 0x105:
		tt_plan = options_strdup(argv[argi]);
		break;
	case 0x106:
		paging_preamble = 1;
		break;
	case 0x108:
		dtmf_min_ms = atof(argv[argi]);
		if (dtmf_min_ms < 10.0 || dtmf_min_ms > 40.0) {
			fprintf(stderr, "--dtmf-min: 10 to 40 ms.\n");
			return -EINVAL;
		}
		break;
	case 0x109:
		if (!strcasecmp(argv[argi], "on"))
			tt_diagonal = TWOTONE_DIAGONAL_ON;
		else if (!strcasecmp(argv[argi], "off"))
			tt_diagonal = TWOTONE_DIAGONAL_OFF;
		else {
			fprintf(stderr, "--diagonal: on or off.\n");
			return -EINVAL;
		}
		break;
	case 0x10a:
		ani = options_strdup(argv[argi]);
		break;
	case 0x10c:
		paging_dual = 1;
		break;
	case 0x10d:
		tone_period = atof(argv[argi]);
		if (tone_period < 20.0 || tone_period > 100.0) {
			fprintf(stderr, "--tone-period: 20 to 100 ms.\n");
			return -EINVAL;
		}
		break;
	case 0x107:
		call_digits = atoi(argv[argi]);
		if (call_digits < 2 || call_digits > TONE_MAX_DIGITS) {
			fprintf(stderr, "--digits: 2 to %d.\n", TONE_MAX_DIGITS);
			return -EINVAL;
		}
		break;
	case 'S':
		scan_from = atoi(argv[argi++]);
		if (scan_from > 99999) {
			fprintf(stderr, "Given call sign to scan from is out of range!\n");
			return -EINVAL;
		}
		scan_to = atoi(argv[argi++]) + 1;
		if (scan_to > 99999) {
			fprintf(stderr, "Given call sign to scan to is out of range!\n");
			return -EINVAL;
		}
		break;
	default:
		return main_mobile_handle_options(short_option, argi, argv);
	}

	return 1;
}

/* what can be dialed: BOS, or a tone set's call (set after the options) */
static struct number_lengths number_lengths[TONE_MAX_DIGITS + 1] = {
	{ 5, "5-Ton-Folge" },
	{ 6, "5-Ton-Folge mit Ruf (0) oder Sirenenalarm (1..6)" },
	{ 0, NULL }
};
static char number_digits[TONE_SYMBOLS + 1] = "0123456789";

/* a tone set's call: its digits and special tones only */
static const char *tone_number_valid(const char *number)
{
	int symbols[TONE_MAX_DIGITS];

	if (tone_encode(tone_sys, number, symbols, TONE_MAX_DIGITS) < 0)
		return "A digit or special tone the tone set does not have";
	return NULL;
}

/* maritime: '*' alone, or figures only */
static const char *m257_number_valid(const char *number)
{
	if (!strcmp(number, "*"))
		return NULL;
	if (strchr(number, '*'))
		return "'*' alone is the all ships call; a code has figures only";
	return NULL;
}

/* a two-tone page: a call of the code plan (series) */
static const char *twotone_number_valid(const char *number)
{
	double t[4];

	int n = twotone_tones(tt_fmt, tt_plan, number, tt_diagonal, t);

	if (n < 0)
		return "No call of the code plan (block not used, or the same tone twice without a diagonal), nor free tones (280..3500 Hz, two at least 1.55 % apart)";
	if ((n == 1 || (tt_fmt->pairs && n == 2)) && tt_fmt->group <= 0.0)
		return "A group call, and the format has none";
	return NULL;
}

int main(int argc, char *argv[])
{
	int rc, argi;
	const char *station_id = "";
	int i;
	const char *k;
	double f;

	/* BOS does not use emphasis, so disable it */
	uses_emphasis = 0;

	/* init mobile interface */
	main_mobile_init(number_digits, number_lengths, NULL, bos_number_valid, "german");

	/* handle options / config file */
	add_options();
	rc = options_config_file(argc, argv, "~/.osmocom/analog/selcall.conf", handle_options);
	if (rc < 0)
		return 1;	/* a bad config file: nothing started */
	argi = options_command_line(argc, argv, handle_options);
	if (argi <= 0)
		return (argi < 0) ? 1 : 0;	/* a bad option: 1; the help: 0 */

	/* what follows a BOS call */
	if (!strcasecmp(funktion_arg, "ruf") || !strcmp(funktion_arg, "0"))
		funktion = SELCALL_FUNKTION_RUF;
	else if (!bos_pair_parse(plan, funktion_arg, &siren_f1, &siren_f2))
		funktion = SELCALL_FUNKTION_SIRENE;
	else {
		fprintf(stderr, "Function '%s' is not one of the %s plan, use '-F list'.\n", funktion_arg, (plan == BOS_PLAN_AT) ? "Austrian" : "German");
		return 1;
	}

	/* another call length or tone period: a copy of the set */
	if (call_digits || tone_period > 0.0) {
		static struct tone_system custom;

		if (!tone_sys || paging || m257) {
			fprintf(stderr, "--%s needs a tone set (-Y zvei1, ccir1 ...).\n", call_digits ? "digits" : "tone-period");
			return 1;
		}
		custom = *tone_sys;
		if (call_digits)
			custom.digits = call_digits;
		if (tone_period > 0.0) {
			/* the encoder's tolerance the same part of the period */
			custom.tone_tol_ms = tone_sys->tone_tol_ms * tone_period / tone_sys->tone_ms;
			custom.tone_ms = tone_period;
		}
		tone_sys = &custom;
	}

	/* a tone set: its call is dialed (its length; digits and special tones) */
	if (tone_sys) {
		static char title[128];
		int k, d = 10;

		snprintf(title, sizeof(title), "Call (%s)", tone_sys->title);
		number_lengths[0].digits = tone_sys->digits;
		number_lengths[0].usage = title;
		number_lengths[1].digits = 0;
		number_lengths[1].usage = NULL;
		for (k = 10; k < TONE_SYMBOLS; k++) {
			if (k != TONE_REPEAT && tone_sys->freq[k] > 0.0)
				number_digits[d++] = 'A' + k - 10;
		}
		number_digits[d] = '\0';
		mobile_number_check_valid = tone_number_valid;
	}

	/* maritime: '*' (all ships), the code (5), code and information (9) */
	if (m257) {
		number_lengths[0].digits = 1;
		number_lengths[0].usage = "'*': the all ships call";
		number_lengths[1].digits = 5;
		number_lengths[1].usage = "The ship's code (sent twice)";
		number_lengths[2].digits = 9;
		number_lengths[2].usage = "The ship's code, then the coast station (4 figures) or 00 and the VHF channel to reply on";
		number_lengths[3].digits = 0;
		number_lengths[3].usage = NULL;
		strcpy(number_digits, "0123456789*");
		mobile_number_check_valid = m257_number_valid;
	}

	/* 5/6-tone paging: [p]xxxxx[e] */
	if (paging_preamble && !paging) {
		fprintf(stderr, "--preamble needs a 5/6-tone paging format (-Y eia-paging ...).\n");
		return 1;
	}
	if (paging) {
		static char t1[128], t2[128];

		if (scan_from < scan_to && paging_preamble) {
			fprintf(stderr, "A scan sends addresses without the preamble digit: no --preamble with -S.\n");
			return 1;
		}
		snprintf(t1, sizeof(t1), "Page (%s)%s", paging->title, paging_preamble ? ": preamble digit, address" : ": address");
		snprintf(t2, sizeof(t2), "Page (%s)%s, then 1 or 2 (first or second address)", paging->title, paging_preamble ? ": preamble digit, address" : ": address");
		number_lengths[0].digits = 5 + paging_preamble;
		number_lengths[0].usage = t1;
		number_lengths[1].digits = 6 + paging_preamble;
		number_lengths[1].usage = t2;
		number_lengths[2].digits = 0;
		number_lengths[2].usage = NULL;
		/* dual addressing: the number only (odd = second address) */
		if (paging_dual) {
			snprintf(t1, sizeof(t1), "Page (%s, dual addressing)%s", paging->title, paging_preamble ? ": preamble digit, number (odd: 2nd address)" : ": number (odd: 2nd address)");
			number_lengths[1].digits = 0;
			number_lengths[1].usage = NULL;
		}
		strcpy(number_digits, "0123456789");
		mobile_number_check_valid = NULL;
	}
	if (paging_dual && !paging) {
		fprintf(stderr, "--dual-address needs a 5/6-tone paging format (-Y eia-paging ...).\n");
		return 1;
	}

	/* two-tone paging: the pager's number in the code plan */
	if (tt_plan && !tt_fmt) {
		fprintf(stderr, "--code-plan needs a two-tone format (-Y).\n");
		return 1;
	}
	if (tt_diagonal != TWOTONE_DIAGONAL_PLAN && (!tt_fmt || tt_fmt->pairs)) {
		fprintf(stderr, "--diagonal needs a two-tone format with a code plan (-Y, not qc1).\n");
		return 1;
	}
	if (tt_fmt) {
		static char title[128];
		double t[4];

		if (!tt_plan)
			tt_plan = tt_fmt->pairs ? "A" : !strcmp(tt_fmt->name, "ge99") ? "GE" : !strncmp(tt_fmt->name, "reach", 5) ? "REACH" : twotone_format_subaudible(tt_fmt) ? "Z" : "B";
		/* Motorola TLE-79 p.4: subaudible paging "cannot be used in any
		 * system that uses PL": its tones are in the CTCSS band, a CTCSS
		 * tone held reads as a page or a group call (real recordings) */
		if (twotone_format_subaudible(tt_fmt))
			fprintf(stderr, "Warning: subaudible paging cannot share a channel with CTCSS (PL) tones (Motorola TLE-79 p.4): a held CTCSS tone reads as a page or a group call. Use it only on channels without CTCSS.\n");
		if (tt_fmt->pairs ? twotone_tones(tt_fmt, tt_plan, "0123", tt_diagonal, t) < 0 : !twotone_plan_find(tt_plan)) {
			fprintf(stderr, "%s '%s' unknown, use '-Y list'.\n", tt_fmt->pairs ? "Quick Call I series (A, B, Z)" : "Code plan", tt_plan);
			return 1;
		}
		snprintf(title, sizeof(title), "Page (%s, %s %s)", tt_fmt->title, tt_fmt->pairs ? "series" : "code plan", tt_plan);
		number_lengths[0].digits = tt_fmt->pairs ? 4 : twotone_plan_digits(twotone_plan_find(tt_plan));
		number_lengths[0].usage = title;
		number_lengths[1].digits = 0;
		number_lengths[1].usage = NULL;
		/* free tones (radios' user tones): 5 digits per tone in 0.1 Hz */
		if (!tt_fmt->pairs && !twotone_format_subaudible(tt_fmt)) {
			number_lengths[1].digits = 10;
			number_lengths[1].usage = "Page of free tones A and B, 0.1 Hz each (1006511990: 1006.5 + 1199.0 Hz; 280..3500 Hz, 1.55 % apart)";
			number_lengths[2].digits = 5;
			number_lengths[2].usage = "Long tone (group call) of a free tone, 0.1 Hz (03490: 349.0 Hz)";
			number_lengths[3].digits = 0;
			number_lengths[3].usage = NULL;
		}
		/* Motorola General: also the block 'A' */
		strcpy(number_digits, (tt_fmt->pairs || !strcasecmp(tt_plan, "GENERAL")) ? "0123456789AB" : "0123456789");
		mobile_number_check_valid = twotone_number_valid;
	}

	if (dtmf_min_ms > 0.0 && !dtmf) {
		fprintf(stderr, "--dtmf-min needs -Y dtmf.\n");
		return 1;
	}
	selcall_dtmf_min_ms = dtmf_min_ms;

	/* DTMF: an ID of 1 to 16 digits (Motorola MaxTrac: 8; Kenwood TK-8180
	 * PTT-ID, Baofeng DM-32UV: up to 16) */
	if (dtmf) {
		static char titles[TONE_MAX_DIGITS][32];

		for (i = 0; i < TONE_MAX_DIGITS; i++) {
			snprintf(titles[i], sizeof(titles[i]), "DTMF call of %d digit%s", i + 1, i ? "s" : "");
			number_lengths[i].digits = i + 1;
			number_lengths[i].usage = titles[i];
		}
		number_lengths[TONE_MAX_DIGITS].digits = 0;
		number_lengths[TONE_MAX_DIGITS].usage = NULL;
		strcpy(number_digits, "0123456789ABCD*#");
		mobile_number_check_valid = NULL;
	}

	/* PTT-ID (ANI): a tone set's call length (Tait: "must match the length
	 * of the R burst"), or 1 to 16 DTMF digits (as a DTMF call) */
	if (ani) {
		int symbols[TONE_MAX_DIGITS];

		if (!dtmf && (!tone_sys || paging || m257)) {
			fprintf(stderr, "--ani needs a tone set (-Y zvei1, ccir1, modat ...) or -Y dtmf.\n");
			return 1;
		}
		if (dtmf && (strlen(ani) < 1 || strlen(ani) > TONE_MAX_DIGITS || strspn(ani, "0123456789ABCDabcd*#") != strlen(ani))) {
			fprintf(stderr, "--ani with -Y dtmf: 1 to %d DTMF digits.\n", TONE_MAX_DIGITS);
			return 1;
		}
		if (!dtmf && ((int)strlen(ani) != tone_sys->digits || tone_encode(tone_sys, ani, symbols, TONE_MAX_DIGITS) < 0)) {
			fprintf(stderr, "--ani: %d digits (or special tones) of the set %s, as a call.\n", tone_sys->digits, tone_sys->name);
			return 1;
		}
	}

	if (argi < argc) {
		station_id = argv[argi];
		rc = main_mobile_number_ask(station_id, "station ID (RIC)");
		if (rc)
			return rc;
	}

	if (!num_kanal) {
		printf("No channel is specified, Use '-k list' to get a list of all channels.\n\n");
		print_help(argv[0]);
		return 0;
	}
	for (i = 0; i < num_kanal; i++) {
		if (!strcasecmp(kanal[i], "list")) {
			bos_list_channels();
			goto fail;
		}
	}
	if (use_sdr) {
		/* set device */
		for (i = 0; i < num_kanal; i++)
			dsp_device[i] = "sdr";
		num_device = num_kanal;
	}
	if (num_kanal == 1 && num_device == 0)
		num_device = 1; /* use default */
	if (num_kanal != num_device) {
		fprintf(stderr, "You need to specify as many sound devices as you have channels.\n");
		exit(EXIT_FAILURE);
	}

	/* TX is default */
	if (!tx && !rx)
		tx = 1;

	/* TX & RX if loopback */
	if (loopback)
		tx = rx = 1;
	/* the SDR opens what is used */
	main_mobile_set_directions(tx, rx);

	/* inits */
	fm_init(fast_math);
	selcall_init();

	/* create transceiver instance */
	for (i = 0; i < num_kanal; i++) {
		k = bos_freq2kanal(kanal[i]);
		f = bos_kanal2freq(k);
		if (f == 0.0) {
			printf("Invalid channel '%s', Use '-k list' to get a list of all channels.\n\n", k);
			goto fail;
		}
		rc = selcall_create(k, f, dsp_device[i], use_sdr, dsp_samplerate, rx_gain, tx_gain, tx, rx, max_deviation, signal_deviation, plan, funktion, siren_f1, siren_f2, scan_from, scan_to, scan_single, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback, tone_sys, tone_sys, paging, paging_preamble, paging_dual, tt_fmt, tt_plan, tt_diagonal, dtmf, m257, &squelch, ani);
		if (rc < 0) {
			fprintf(stderr, "Failed to create \"Sender\" instance. Quitting!\n");
			goto fail;
		}
		printf("Base station ready, please tune transmitter (or receiver) to %.4f MHz\n", f / 1e6);
	}

	main_mobile_loop("selcall", &quit, NULL, station_id);

fail:
	/* destroy transceiver instance */
	while(sender_head)
		selcall_destroy(sender_head);

	/* exits */
	main_mobile_exit();
	fm_exit();
	selcall_exit();

	options_free();

	return 0;
}

