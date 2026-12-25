/* POCSAG (Radio-Paging Code #1) main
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
#include "../liboptions/options.h"
#include "../libfm/fm.h"
#include "../libmobile/msg_fifo.h"
#include "pocsag.h"
#include "dsp.h"

#define MSG_SEND_DEFAULT "/tmp/pocsag_msg_send"
#define MSG_RECEIVED "/tmp/pocsag_msg_received"
static const char *msg_send_path = MSG_SEND_DEFAULT;
static msg_fifo_t msg_fifo;

static int tx = 0;		/* we transmit */
static int rx = 0;		/* we receive */
static int baudrate = 1200;
static int baudrate_given = 0;
static double deviation = 4500;
static int deviation_given = 0;
static double polarity = -1;
static int polarity_given = 0;
static int max_batches = 128;	/* 0 = locked to CLI speed/polarity, no switching */
/* Default function (sub-address) and message type */
static enum pocsag_function function = POCSAG_FUNCTION_A;
static enum pocsag_msg_type msg_type = POCSAG_MSG_TYPE_AUTO;
static int msg_type_given = 0;
static const char *message = "1234";
/*
 * Default padding for alphanumeric messages.
 *
 * Per POCSAG spec (AN142, CCIR Rec. 584): "Alphanumeric messages should be
 * padded with null." The spec also notes: "The last codeword is filled with
 * unprintable characters such as end of message, end of text, or null.
 * Null is the only character which can be incomplete."
 *
 * NULL (0x00) is the correct default per specification. Some legacy pagers
 * may expect EOT (0x04), which can be selected with --padding 4.
 */
static char padding = 0;
static const struct pager_charset *charset = &pager_charset_pocsag_generic_generic_ascii;
static uint32_t scan_from = 0;
static uint32_t scan_to = 0;
static double dedup_window = 60.0;	/* RX dedup window in seconds (0=disabled) */
static int network_mode = 0;		/* continuous TX: idle frames when queue empty */
static int oneshot = 0;

/* The options of one channel (-B, -D, -P, --oneshot given after its -k); given before the first -k they are for all channels */
static struct chan_opt {
	int	baudrate, baudrate_given;	/* bit/s */
	double	deviation;			/* Hz */
	int	deviation_given;
	double	polarity;			/* -1.0 = normal, +1.0 = inverted */
	int	polarity_given;
	int	oneshot;
} chan_opt[MAX_SENDER];

void print_help(const char *arg0)
{
	main_mobile_print_help(arg0, "-k 466.230 | -k list ");
	/*      -                                                                             - */
	printf(" -T --tx\n");
	printf("        Transmit POCSAG signal on given channel, to page a receiver. (default)\n");
	printf(" -R --rx\n");
	printf("        Receive POCSAG signal on given channel, so we are the receiver.\n");
	printf("        If none of the options -T nor -R is given, only transmitter is enabled.\n");
	printf("        The options -B, -D, -P and --oneshot belong to a channel: given after\n");
	printf("        a -k they are for that channel only, given before the first -k they\n");
	printf("        are for all channels. A channel without one of them takes the default\n");
	printf("        (a channel by its name: the values of that name).\n");
	printf(" -B --baud-rate 512 | 1200 | 2400\n");
	printf("        Choose baud rate of transmitter. For RX, locks auto-detection to this\n");
	printf("        rate. If not given, RX auto-detects from preamble timing.\n");
	printf(" -D --deviation wide | 4.5 | narrow | 2.5 | <other KHz>\n");
	printf("        Choose deviation of FFSK signal (default %.0f KHz).\n", deviation / 1000.0);
	printf(" -P --polarity normal | inverted | -1 | negative | 1 | positive\n");
	printf("        Choose polarity of FFSK signal. (default %s).\n", (polarity < 0) ? "normal" : "inverted");
	printf("        'normal' (CCIR Rec. 584 standard): binary 1 = negative deviation,\n");
	printf("        binary 0 = positive deviation. This is the default for all known\n");
	printf("        POCSAG networks (Scall, Quix, TeLMI, Skyper, Cityruf, DAPNET).\n");
	printf("        'inverted': opposite mapping. Rarely used.\n");
	printf("        Legacy names 'negative'/'positive' are accepted for compatibility.\n");
	printf("        For RX, locks auto-detection to this polarity. If not given, RX\n");
	printf("        auto-detects by trying both polarities during sync search.\n");
	printf(" -F --function 0..3 | A..D\n");
	printf("        Set default sub-address for 7-digit RICs. (default %s)\n", pocsag_function_name[function]);
	printf(" -y --type auto | tone | numeric | alpha\n");
	printf("        Set message encoding type. (default %s)\n", pocsag_msg_type_name(msg_type));
	printf("          auto    - Auto-detect based on message content\n");
	printf("          tone    - Tone-only (no message content)\n");
	printf("          numeric - BCD-encoded numeric message\n");
	printf("                    Valid chars: 0-9 R U <space> - [ ]\n");
	printf("                    (R=return/received, U=urgent, 5 chars per codeword)\n");
	printf("          alpha   - 7-bit ASCII alphanumeric message\n");
	printf(" -M --message \"...\"\n");
	printf("        Send this message, if no caller ID was given or of built-in console\n");
	printf("        is used. (default \"%s\").\n", message);
	printf("    --charset <vendor-model-charset> | list\n");
	printf("        Codepage of alphanumeric messages: the UTF-8 text is sent as its\n");
	printf("        codes and the codes received are shown as UTF-8. A character\n");
	printf("        without a code refuses the message; a code without a glyph is\n");
	printf("        shown as <0xNN>. 'list' shows the codepages of POCSAG.\n");
	printf("        (default %s-%s-%s)\n", charset->vendor, charset->model, charset->charset);
	printf("    --charset-print <vendor-model-charset>\n");
	printf("        Show the table of a codepage: each code, its glyph and the other\n");
	printf("        characters accepted for it on TX.\n");
	printf(" -S --scan <from> <to>\n");
	printf("        Scan through given RIC range. Messages are batch-packed (up to 8 per\n");
	printf("        POCSAG batch) by filling all frame slots, dramatically reducing scan\n");
	printf("        time. The message payload encodes the RIC so you can identify which\n");
	printf("        capcode the pager responded to.\n");
	printf("        Use -F to select sub-address and -y to select message type.\n");
	printf("        Short messages with 5 numeric or 2 alpha chars are sent without\n");
	printf("        increase in scanning time.\n");
	printf("    --padding 0 | 3 | 4 | ...\n");
	printf("        Padding character for alphanumeric messages (7-bit ASCII, 0-127).\n");
	printf("        Per POCSAG spec: 'The last codeword is filled with unprintable\n");
	printf("        characters such as end of message, end of text, or null.'\n");
	printf("        Recommended: 0 (NUL, default per spec), 3 (ETX), 4 (EOT).\n");
	printf("        Only NULL can be incomplete (partial bits filled with zeros).\n");
	printf("    --dedup <seconds>\n");
	printf("        RX deduplication window in seconds (default 60, 0 = disabled).\n");
	printf("        The receiver keeps the last 16 messages of each RIC+function\n");
	printf("        (speed and polarity apart); a message that is one of them again\n");
	printf("        within this window is suppressed. Uncorrectable codewords of the\n");
	printf("        new copy are recovered from the previous copy if possible.\n");
	printf("        Typical pager dedup windows: 15, 30, 60, 120 seconds.\n");
	printf("    --max-batches <count>\n");
	printf("        Maximum batches per transmission before switching speed/polarity\n");
	printf("        group (default %d). FIFO messages can specify speed= and polarity=\n", max_batches);
	printf("        per message. Messages are grouped by speed/polarity and transmitted\n");
	printf("        in separate transmissions (each with its own preamble).\n");
	printf("        Set to 0 to lock to CLI speed/polarity only -- FIFO messages with\n");
	printf("        different speed/polarity are discarded with a warning.\n");
	printf("    --network\n");
	printf("        Network mode: continuous transmission. Sends preamble once at start,\n");
	printf("        then transmits batches indefinitely. Idle frames fill unused slots.\n");
	printf("        Messages from the queue are inserted into the stream as they arrive.\n");
	printf("        The transmitter never powers off.\n");
	printf("    --oneshot\n");
	printf("        Automatic single message TX: enqueue message from CLI args\n");
	printf("        (capcode, -F function, -y type, -M message), transmit, then exit.\n");
	printf("        Implies -T. No interactive console needed.\n");
	printf("        With several channels the message is sent on every channel that has\n");
	printf("        --oneshot; the program exits when all of them are done.\n");
	printf("\n");
	printf("RIC (Radio Identity Code) Structure:\n");
	printf("      The RIC is a 21-bit pager address (0 to 2097151), formed as follows:\n");
	printf("        - 18 address bits are transmitted in the address codeword (bits 2-19)\n");
	printf("        - 3 frame bits are derived from the frame position within the batch\n");
	printf("        - Frame bits are the 3 LSBs (RIC & 7), address bits are upper 18 bits\n");
	printf("      This allows pagers to power-save by only listening to their frame.\n");
	printf("      Reserved/Invalid RICs:\n");
	printf("        - 2097152+     : Out of range (exceeds 21 bits)\n");
	printf("        - 2007664-2007671: Reserved (address bits match idle codeword pattern)\n");
	printf("\n");
	printf("NOTE: Function bits (0-3/A-D) are sub-addresses, NOT message types.\n");
	printf("      Message encoding (tone/numeric/alpha) is set separately with -y.\n");
	printf("\n");
	printf("    --afc-range <Hz>\n");
	printf("        RX: how far the receiver follows the carrier offset (AFC): at each\n");
	printf("        sync word the offset is measured and the channel's demodulator moved\n");
	printf("        onto the signal. 0 = off. Correct larger offsets of the SDR with\n");
	printf("        --sdr-ppm. (default = %.0f)\n", pocsag_afc_range);
	printf("    --fifo <path>\n");
	printf("        Path for the message send FIFO (default %s).\n", MSG_SEND_DEFAULT);
	printf("    --fifo-file <file>\n");
	printf("        Read the command lines of the FIFO from a file instead (no FIFO is\n");
	printf("        made): for batch runs with IQ files, where time follows the samples.\n");
	printf("File: %s\n", msg_send_path);
	printf("        Write \"<capcode>,<type>,<options>,<message>\" to send a message.\n");
	printf("        Format: capcode,type,options,message (always 4 comma-separated fields)\n");
	printf("          capcode: RIC with optional function suffix, e.g. 1234567A\n");
	printf("            RIC: 0-2097151, function: A-D suffix (default A if omitted)\n");
	printf("          type: auto|tone|numeric|alpha\n");
	printf("          options: space-separated key=value pairs (can be empty):\n");
	printf("            charset=<vendor-model-charset>  codepage of this message\n");
	printf("            repeat=N          retransmissions after initial TX (0-10, default 0)\n");
	printf("            delay=N           defer initial TX by N seconds (default 0)\n");
	printf("            interval=N        seconds between retransmissions (default 10)\n");
	printf("          message: text content\n");
	printf("        Examples:\n");
	printf("          1234567A,alpha,,Hello World\n");
	printf("          1234567,numeric,,12345\n");
	printf("          1234567B,alpha,charset=generic-generic-latin-german,<UTF-8 text>\n");
	printf("          1234567C,alpha,charset=nec-skyper-ascii-rot1,Hello\n");
	printf("          1234567,tone,,\n");
	printf("        Numeric messages: only 0-9 R U <space> - [ ] are valid.\n");
	printf("        Alphanumeric messages may contain any 7-bit character (0-127).\n");
	printf("        Use escape sequences for control characters (LF/CR terminate input):\n");
	printf("          '<NUL>' '<SOH>' '<STX>' '<ETX>' '<EOT>' '<ENQ>' '<ACK>' '<BEL>'\n");
	printf("          '<BS>'  '<HT>'  '<LF>'  '<VT>'  '<FF>'  '<CR>'  '<SO>'  '<SI>'\n");
	printf("          '<DLE>  '<DC1>' '<DC2'  '<DC3>' '<DC4>' '<NAK>' '<SYN>' '<ETB>'\n");
	printf("          '<CAN>' '<EM>'  '<SUB>' '<ESC>' '<FS>'  '<GS>'  '<RS>'  '<US>'\n");
	printf("          '<DEL>  Example: Hello,<LF><CR>World!'\n");

	printf("File: %s\n", MSG_RECEIVED);
	printf("        Read from it to see received messages.\n");
	main_mobile_print_station_id();
	main_mobile_print_hotkeys();
}

#define OPT_PADDING	256
#define OPT_DEDUP	257
#define OPT_FIFO	258
#define OPT_MAX_BATCHES	259
#define OPT_NETWORK	260
#define OPT_ONESHOT	261
#define OPT_CHARSET	262
#define OPT_CHARSET_PRINT 263
#define OPT_FIFO_FILE	264
#define OPT_AFC_RANGE	265

/* The FIFO's command lines read from a file instead (batch runs) */
static const char *msg_send_file = NULL;

static void add_options(void)
{
	main_mobile_add_options();
	option_add('T', "tx", 0);
	option_add('R', "rx", 0);
	option_add('B', "baud-rate", 1);
	option_add('D', "deviation", 1);
	option_add('F', "function", 1);
	option_add('y', "type", 1);
	option_add('P', "polarity", 1);
	option_add('M', "message", 1);
	option_add(OPT_CHARSET, "charset", 1);
	option_add(OPT_CHARSET_PRINT, "charset-print", 1);
	option_add('S', "scan", 2);
	option_add(OPT_PADDING, "padding", 1);
	option_add(OPT_DEDUP, "dedup", 1);
	option_add(OPT_MAX_BATCHES, "max-batches", 1);
	option_add(OPT_FIFO, "fifo", 1);
	option_add(OPT_FIFO_FILE, "fifo-file", 1);
	option_add(OPT_NETWORK, "network", 0);
	option_add(OPT_ONESHOT, "oneshot", 0);
	option_add(OPT_AFC_RANGE, "afc-range", 1);
}

static int handle_options(int short_option, int argi, char **argv)
{
	int rc;
	double value;

	switch (short_option) {
	case 'T':
		tx = 1;
		break;
	case 'R':
		rx = 1;
		break;
	case 'B':
		value = atoi(argv[argi]);
		if (value != 512 && value != 1200 && value != 2400) {
			fprintf(stderr, "Given baud-rate is not 512, 1200 nor 2400, use '-h' for help.\n");
			return -EINVAL;
		}
		if (num_kanal) {
			chan_opt[num_kanal - 1].baudrate = (int)value;
			chan_opt[num_kanal - 1].baudrate_given = 1;
		} else {
			baudrate = (int)value;
			baudrate_given = 1;
		}
		break;
	case 'D':
		if (argv[argi][0] == 'n' || argv[argi][0] == 'N')
			value = 2500.0;
		else if (argv[argi][0] == 'w' || argv[argi][0] == 'W')
			value = 4500.0;
		else
			value = atof(argv[argi]) * 1000.0;
		if (value < 1000.0) {
			fprintf(stderr, "Given deviation is too low, use higher deviation.\n");
			return -EINVAL;
		}
		if (value > 10000.0) {
			fprintf(stderr, "Given deviation is too high, use lower deviation.\n");
			return -EINVAL;
		}
		if (num_kanal) {
			chan_opt[num_kanal - 1].deviation = value;
			chan_opt[num_kanal - 1].deviation_given = 1;
		} else {
			deviation = value;
			deviation_given = 1;
		}
		break;
	case 'P':
		if (argv[argi][0] == 'n' || argv[argi][0] == 'N')
			value = -1.0;  /* "normal" or legacy "negative" */
		else if (argv[argi][0] == 'p' || argv[argi][0] == 'P')
			value = 1.0;   /* legacy "positive" */
		else if (argv[argi][0] == 'i' || argv[argi][0] == 'I')
			value = 1.0;   /* "inverted" */
		else if (atoi(argv[argi]) == -1)
			value = -1.0;
		else if (atoi(argv[argi]) == 1)
			value = 1.0;
		else {
			fprintf(stderr, "Given polarity is invalid, use 'normal', 'inverted', or '-h' for help.\n");
			return -EINVAL;
		}
		if (num_kanal) {
			chan_opt[num_kanal - 1].polarity = value;
			chan_opt[num_kanal - 1].polarity_given = 1;
		} else {
			polarity = value;
			polarity_given = 1;
		}
		break;
	case 'F':
		rc = pocsag_function_name2value(argv[argi]);
		if (rc < 0) {
			fprintf(stderr, "Given function is invalid. Use A/B/C/D or 0/1/2/3.\n");
			return rc;
		}
		function = rc;
		break;
	case 'y':
		rc = pocsag_msg_type_name2value(argv[argi]);
		if (rc < 0) {
			fprintf(stderr, "Given type is invalid. Use auto/tone/numeric/alpha.\n");
			return rc;
		}
		msg_type = rc;
		msg_type_given = 1;
		break;
	case 'M':
		message = options_strdup(argv[argi++]);
		break;
	case OPT_CHARSET:
		if (!strcasecmp(argv[argi], "list")) {
			printf("POCSAG codepages:\n");
			pager_charset_list_protocol("pocsag");
			return 0;
		}
		charset = pager_charset_lookup("pocsag", argv[argi]);
		if (!charset) {
			fprintf(stderr, "'%s' is not a POCSAG codepage, use '--charset list'.\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_CHARSET_PRINT:
		{
			const struct pager_charset *cs = pager_charset_lookup("pocsag", argv[argi]);

			if (!cs) {
				fprintf(stderr, "'%s' is not a POCSAG codepage, use '--charset list'.\n", argv[argi]);
				return -EINVAL;
			}
			pager_charset_print(cs);
		}
		return 0;
	case 'S':
		scan_from = atoi(argv[argi++]);
		if (scan_from > 2097151) {
			fprintf(stderr, "Given RIC to scan from is out of range!\n");
			return -EINVAL;
		}
		scan_to = atoi(argv[argi++]) + 1;
		if (scan_to > 2097151 + 1) {
			fprintf(stderr, "Given RIC to scan to is out of range!\n");
			return -EINVAL;
		}
		break;
	case OPT_PADDING:
		/*
		 * Validate padding character per POCSAG spec (AN142, CCIR Rec. 584):
		 * "The last codeword is filled with unprintable characters such as
		 * end of message, end of text, or null."
		 *
		 * Must be a 7-bit ASCII value. Recommended values are control
		 * characters: NUL (0), ETX (3), EOT (4). Printable characters
		 * (32-126) are discouraged as they may confuse pager displays.
		 */
		{
			int pad_value = atoi(argv[argi++]);
			if (pad_value < 0 || pad_value > 127) {
				fprintf(stderr, "Padding must be a 7-bit ASCII value (0-127).\n");
				return -EINVAL;
			}
			if (pad_value >= 32 && pad_value < 127) {
				fprintf(stderr, "Warning: Padding with printable character '%c' (0x%02X).\n", pad_value, pad_value);
				fprintf(stderr, "         Per POCSAG spec, padding should be unprintable (NUL, ETX, EOT, etc.).\n");
			}
			padding = (char)pad_value;
		}
		break;
	case OPT_DEDUP:
		dedup_window = atof(argv[argi++]);
		if (dedup_window < 0.0) {
			fprintf(stderr, "Dedup window must be >= 0 seconds.\n");
			return -EINVAL;
		}
		break;
	case OPT_MAX_BATCHES:
		max_batches = atoi(argv[argi++]);
		if (max_batches < 0) {
			fprintf(stderr, "Max batches must be >= 0.\n");
			return -EINVAL;
		}
		break;
	case OPT_AFC_RANGE:
		pocsag_afc_range = atof(argv[argi]);
		if (pocsag_afc_range < 0.0) {
			fprintf(stderr, "--afc-range must be 0 (off) or more Hz.\n");
			return -EINVAL;
		}
		break;
	case OPT_FIFO:
		msg_send_path = options_strdup(argv[argi++]);
		break;
	case OPT_FIFO_FILE:
		msg_send_file = options_strdup(argv[argi]);
		break;
	case OPT_NETWORK:
		network_mode = 1;
		break;
	case OPT_ONESHOT:
		if (num_kanal)
			chan_opt[num_kanal - 1].oneshot = 1;
		else
			oneshot = 1;
		tx = 1;
		break;
	default:
		return main_mobile_handle_options(short_option, argi, argv);
	}

	return 1;
}

static void myhandler(void)
{
	char *line;

	/* Process all complete lines */
	msg_fifo_read(&msg_fifo);
	while ((line = msg_fifo_line(&msg_fifo))) {
		if (tx)
			pocsag_msg_send(charset, line, (int)strlen(line));
		else
			LOGP(DPOCSAG, LOGL_ERROR, "Failed to send message, transmitter is not enabled!\n");
	}

	/* --oneshot: quit after the transmission of every channel that has it completes */
	if (oneshot) {
		sender_t *s;
		int i, done = 1;

		for (s = sender_head, i = 0; s; s = s->next, i++) {
			if (chan_opt[i].oneshot && ((pocsag_t *)s)->state != POCSAG_IDLE)
				done = 0;
		}
		if (sender_head && done)
			quit = 1;
	}

	/* Batch with a command file: once every line was taken and nothing is
	 * left to send (retransmissions wait in the queues), end a second later
	 * so a receiver of the same run can finish. */
	{
		sender_t *s;
		int idle = 1;

		for (s = sender_head; s; s = s->next) {
			pocsag_t *p = (pocsag_t *)s;
			int pol, spd, fr;

			if (p->state != POCSAG_IDLE)
				idle = 0;
			for (pol = 0; pol < POCSAG_NUM_POL; pol++)
				for (spd = 0; spd < POCSAG_NUM_SPD; spd++)
					for (fr = 0; fr < 8; fr++)
						if (p->msg_list[pol][spd][fr])
							idle = 0;
		}
		if (msg_fifo_batch_end(&msg_fifo, idle, 1.0))
			quit = 1;
	}
}

int msg_receive(const char *text)
{
	FILE *fp;

	fp = fopen(MSG_RECEIVED, "a");
	if (!fp) {
		fprintf(stderr, "Failed to open MSG receive file '%s'!\n", MSG_RECEIVED);
		return -1;
	}

	fprintf(fp, "%s\n", text);

	fclose(fp);

	return 0;
}

static const struct number_lengths number_lengths[] = {
	{ 7, "RIC with default function" },
	{ 8, "RIC with function (append 0..3 or A..D)" },
	{ 0, NULL }
};

int main(int argc, char *argv[])
{
	int rc, argi;
	const char *station_id = "";
	int i;
	double frequency;

	/* pocsag does not use emphasis, so disable it */
	uses_emphasis = 0;

	/* init mobile interface */
	main_mobile_init("0123456789ABCD", number_lengths, NULL, pocsag_number_valid, "german");
	main_mobile_set_no_calls();

	/* handle options / config file */
	add_options();
	rc = options_config_file(argc, argv, "~/.osmocom/analog/pocsag.conf", handle_options);
	if (rc < 0)
		return 1;	/* a bad config file: nothing started */
	argi = options_command_line(argc, argv, handle_options);
	if (argi <= 0)
		return (argi < 0) ? 1 : 0;	/* a bad option: 1; the help: 0 */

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
			pocsag_list_channels();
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

	/* --oneshot before the first -k: all channels; 'oneshot' from here on: a channel has it */
	for (i = 0; i < num_kanal; i++) {
		if (oneshot)
			chan_opt[i].oneshot = 1;
	}
	for (i = 0; i < num_kanal; i++) {
		if (chan_opt[i].oneshot)
			oneshot = 1;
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

	/* scan mode: default to numeric if user didn't specify -y */
	if (scan_to > scan_from && !msg_type_given)
		msg_type = POCSAG_MSG_TYPE_NUMERIC;

	/* the pipe for message send, or the command lines from a file */
	if (msg_fifo_open(&msg_fifo, msg_send_path, msg_send_file) < 0)
		goto fail;

	/* inits */
	fm_init(fast_math);
	pocsag_init();
	pages_open("pocsag", &pocsag_pages);

	/* create transceiver instance */
	for (i = 0; i < num_kanal; i++) {
		struct chan_opt *o = &chan_opt[i];
		int c_baudrate_given = o->baudrate_given || baudrate_given;
		int c_deviation_given = o->deviation_given || deviation_given;
		int c_polarity_given = o->polarity_given || polarity_given;
		int c_baudrate = o->baudrate_given ? o->baudrate : baudrate;
		double c_deviation = o->deviation_given ? o->deviation : deviation;
		double c_polarity = o->polarity_given ? o->polarity : polarity;

		frequency = pocsag_channel2freq(kanal[i], (c_deviation_given) ? NULL : &c_deviation, (c_polarity_given) ? NULL : &c_polarity, (c_baudrate_given) ? NULL : &c_baudrate);
		if (frequency == 0.0) {
			printf("Invalid channel '%s', Use '-k list' to get a list of all channels.\n\n", kanal[i]);
			goto fail;
		}
		rc = pocsag_create(kanal[i], frequency, dsp_device[i], use_sdr, dsp_samplerate, rx_gain, tx_gain, tx, rx, charset, c_baudrate, c_deviation, c_polarity, function, msg_type, message, padding, scan_from, scan_to, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback, !c_baudrate_given, !c_polarity_given, dedup_window, max_batches, network_mode);
		if (rc < 0) {
			fprintf(stderr, "Failed to create \"Sender\" instance. Quitting!\n");
			goto fail;
		}
		printf("Base station ready, please tune transmitter (or receiver) to %.4f MHz\n", frequency / 1e6);
	}

	/* --oneshot: enqueue message from CLI args and quit when TX done */
	if (oneshot) {
		if (!station_id[0]) {
			fprintf(stderr, "--oneshot requires a RIC as positional argument.\n");
			goto fail;
		}
		{
			char fifo_line[4096];
			int len;
			len = snprintf(fifo_line, sizeof(fifo_line),
				       "%s%s,%s,,%s",
				       station_id,
				       pocsag_function_name[function],
				       pocsag_msg_type_name(msg_type),
				       message);
			for (i = 0; i < num_kanal && len > 0 && len < (int)sizeof(fifo_line); i++) {
				if (chan_opt[i].oneshot)
					pocsag_msg_send_channel(kanal[i], charset, fifo_line, len);
			}
		}
	}

	main_mobile_loop("pocsag", &quit, myhandler, station_id);

fail:
	/* pipe */
	msg_fifo_close(&msg_fifo);

	/* destroy transceiver instance */
	while(sender_head)
		pocsag_destroy(sender_head);
	pages_close();

	/* exits */
	main_mobile_exit();
	fm_exit();
	pocsag_exit();

	options_free();

	return main_mobile_started() ? 0 : EXIT_START;
}

