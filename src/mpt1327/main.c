/* MPT1327 main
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
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <math.h>
#include <sys/types.h>
#include <sys/stat.h>
#include "../libsample/sample.h"
#include "../libmobile/main_mobile.h"
#include "../libmobile/msg_fifo.h"
#include "../liblogging/logging.h"
#include <osmocom/core/timer.h>
#include "../liboptions/options.h"
#include "../libsdr/sdr_config.h"
#include "mpt1327.h"
#include "dsp.h"
#include "message.h"
#include "base.h"

/* settings */
int num_freq = 0;
static int num_chan_type = 0;
static double squelch_db = -INFINITY;
static enum mpt1327_band band = BAND_REGIONET43_SUB1;
static enum mpt1327_chan_type chan_type[MAX_SENDER] = { CHAN_TYPE_CC_TC };
static int16_t sys = -1;
static int wt = 10;
static int per = 5;
static int pon = 1;
static int timeout = 30;
static int monitor = 0;
static int monitor_dir = MPT_DOWN;
#define CMD_FIFO_NAME "mpt1327_cmd"
#define CMD_FIFO_DEFAULT CONTROL_PRIVATE_DIR "/" CMD_FIFO_NAME
static const char *cmd_fifo_path = NULL;	/* --cmd-fifo, NULL: CMD_FIFO_DEFAULT */
static int pbx_offset = 1000;
static const char *pstn_prefix = "";
static const char *called_strip = "", *called_prefix = "", *caller_strip = "", *caller_prefix = "";
static msg_fifo_t cmd_fifo;

#define OPT_CALLED_STRIP	275
#define OPT_CALLED_PREFIX	276
#define OPT_CALLER_STRIP	277
#define OPT_CALLER_PREFIX	278

#define OPT_CMD_FIFO	268
#define OPT_DISPATCHER	269
#define OPT_PBX_OFFSET	270
#define OPT_PSTN_PREFIX	271
#define OPT_QUEUE	272
#define OPT_UNITS	273
#define OPT_REG_DEMAND	274

const char *aaimage[] = { NULL };

void print_help(const char *arg0)
{
	main_mobile_print_help(arg0, "-O ... | -I ... ");
	/*      -                                                                             - */
	printf(" -B --band <name> | tx=<MHz>,rx=<MHz>[,step=<kHz>][,channels=<first>-<last>] | list\n");
	printf("        Select frequency Band (default = '%s')\n", mpt1327_band_name(band));
	printf("        An own band is given by the base frequencies of the base station's\n");
	printf("        transmitter and receiver. Channel n is at base frequency + n * step.\n");
	printf("        A radio's programming has them the other way round: its RX base\n");
	printf("        frequency is 'tx' here. (default: step=12.5,channels=1-1023)\n");
	printf(" -R --role base | monitor | monitor-radios\n");
	printf("        base: be the base station (default)\n");
	printf("        monitor: receive only, show the messages the base station sends\n");
	printf("        monitor-radios: the same for the messages the radio units send\n");
	printf("        A monitor takes control and traffic channels, it needs no other options\n");
	printf("        than band and channels. Repeated broadcasts are shown once.\n");
	printf(" -T --channel-type <channel type> | list\n");
	printf("        Give channel type, use 'list' to get a list. (default = '%s')\n", chan_type_short_name(chan_type[0]));
	printf(" -O --operator <OPID> <NDD> <LAB>\n");
	printf("         -> decimal, '0x' for hex or all binary digits\n");
	printf("        Give System Identity Code of regional network (1st bit = 0)\n");
	printf("        OPID: Operator Identity (7 binary digits)\n");
	printf("	 -> Check subscription data of mobile unit\n");
	printf("	NDD: Network Dependent Data (4 binary digts)\n");
	printf("	 -> Check subscription data of mobile unit (must be '0001' or greater)\n");
	printf("	 -> Change it to force re-registering of mobile unit.\n");
	printf("	LAB: Label for multiple control channels (3 binary digits)\n");
	printf("	 -> Use '001' to allow all categories\n");
	printf(" -N --net <NET> <NDD> <LAB>\n");
	printf("         -> decimal, '0x' for hex or all binary digits\n");
	printf("        Give System Identity Code of national network (1st bit = 1)\n");
	printf("        NET: Network Identity (2 binary digits)\n");
	printf("	 -> Check subscription data of mobile unit (must be '000000001' or greater)\n");
	printf("	 -> Change it to force re-registering of mobile unit.\n");
	printf("	NDD: Network Dependent Data (9 binary digts)\n");
	printf("	LAB: Label for multiple control channels (3 binary digits)\n");
	printf("	 -> Use '001' to allow all categories\n");
	printf(" -S --sysdef wt=5 | wt=10 | wt=15\n");
	printf("        Number of slots the Radio Unit waits for response. A slot lasts about\n");
	printf("        107 ms. (default = %d)\n", wt);
	printf(" -S --sysdef per=<secs> | per=0\n");
	printf("        Interval of periodic messages from the Radio Unit while transmitting\n");
	printf("        speech. Use 1..31 to enable and 0 to disable. Also the 'timeout' value\n");
	printf("        must be greater than value given here. (default = %d)\n", per);
	printf(" -S --sysdef pon=1 | pon=0\n");
	printf("        The Radio Unit must send 'Pressel On' message to unmute the uplink.\n");
	printf("        If disabled, squelch must be enabled. (default = %d)\n", pon);
	printf(" -S --sysdef timeout=<secs> | timeout=off\n");
	printf("        The Traffic Channel is released, if no radio transmits for given amount of time.\n");
	printf("        (default = %d)\n", timeout);
	printf(" -G --groups [<prefix>/]<first ident>[-<last ident>]\n");
	printf("        These idents are groups, without a prefix they are groups of every prefix.\n");
	printf("        May be given several times. All other idents are single Radio Units: they\n");
	printf("        are asked if they are available before a channel is given to a call.\n");
	printf("        A group is not asked. (default: no groups)\n");
	printf("    --dispatcher <pppiiii>\n");
	printf("        This Radio Unit may divert the calls of other Radio Units and of groups.\n");
	printf("        May be given several times. Every Radio Unit may divert its own calls.\n");
	printf("    --pbx-offset <number>\n");
	printf("        A Radio Unit sends a short extension number as the dialled number minus\n");
	printf("        1000. This value is added before the number is given to the exchange.\n");
	printf("        Use 0 to pass the received value. (default = %d)\n", pbx_offset);
	printf("    --pstn-prefix <digits>\n");
	printf("        Digits put in front of a telephone number that a Radio Unit sends in\n");
	printf("        full. Use 0 for Radio Units that leave out the leading zero of the\n");
	printf("        dialled number. (default = none)\n");
	printf("    --called-strip <digits>\n");
	printf("    --called-prefix <digits>\n");
	printf("        A telephone number that a Radio Unit dials is given to the network\n");
	printf("        without these leading digits, if it begins with them, and with the\n");
	printf("        prefix in front. Example: --called-strip 00000 gives 558 to the network\n");
	printf("        when the Radio Unit has sent 00000558. (default = none)\n");
	printf("    --caller-strip <digits>\n");
	printf("    --caller-prefix <digits>\n");
	printf("        The same for the number 'pppiiii' of the calling Radio Unit that is\n");
	printf("        given to the network. Example: --caller-strip 00000 --caller-prefix 7\n");
	printf("        makes 705 of 0000005. (default = none)\n");
	printf("    --units [<prefix>/]<first ident>[-<last ident>]\n");
	printf("        Only these Radio Units may register, the registration of others is\n");
	printf("        denied. Calls of a Radio Unit are served whether it has registered or\n");
	printf("        not. May be given several times. (default: every Radio Unit)\n");
	printf("    --demand-registration\n");
	printf("        A Radio Unit that requests a speech call and has not sent a registration\n");
	printf("        since the start is told to register. (default: it is not told)\n");
	printf("    --queue <seconds> | 0\n");
	printf("        A call waits this long, if all Traffic Channels are in use or the called\n");
	printf("        Radio Unit is in a call. The calling Radio Unit is told that its call\n");
	printf("        waits. Use 0 to refuse such calls at once. (default = 45, maximum 600)\n");
	printf(" -Q --squelch <dB> | auto\n");
	printf("        Mute the uplink of a Traffic Channel while the RF level is below this one.\n");
	printf("        If 'Pressel On' is disabled, the squelch also detects the transmission: the\n");
	printf("        connection is released, if the RF level stays below for the given timeout.\n");
	printf("        Use 'auto' to do automatic noise floor calibration to detect loss.\n");
	printf("        Only works with SDR! (disabled by default)\n");
	printf("    --cmd-fifo <path>\n");
	printf("        Named pipe for commands to the base station (default = '%s')\n", CMD_FIFO_DEFAULT);
	printf("        status <pppiiii> <0..31>: send a status message to a Radio Unit\n");
	printf("        text <pppiiii> <text>: send a text of up to %d characters to a Radio Unit\n", SHORT_DATA_CHARS);
	printf("        or a group, ident %d is every Radio Unit\n", IDENT_ALLI);
	printf("        Example: echo \"text 0000002 Hello\" > %s\n", cmd_fifo_path ? cmd_fifo_path : CMD_FIFO_DEFAULT);
	main_mobile_print_station_id();
	main_mobile_print_hotkeys();
	printf("Press 'i' key to dump list of seen Radio Units.\n");
}

static void add_options(void)
{
	main_mobile_add_options();
	option_add('B', "band", 1);
	option_add('R', "role", 1);
	option_add('T', "channel-type", 1);
	option_add('O', "operator", 3);
	option_add('N', "net", 3);
	option_add('S', "sysdef", 1);
	option_add('G', "groups", 1);
	option_add('Q', "squelch", 1);
	option_add(OPT_CMD_FIFO, "cmd-fifo", 1);
	option_add(OPT_DISPATCHER, "dispatcher", 1);
	option_add(OPT_PBX_OFFSET, "pbx-offset", 1);
	option_add(OPT_PSTN_PREFIX, "pstn-prefix", 1);
	option_add(OPT_CALLED_STRIP, "called-strip", 1);
	option_add(OPT_CALLED_PREFIX, "called-prefix", 1);
	option_add(OPT_CALLER_STRIP, "caller-strip", 1);
	option_add(OPT_CALLER_PREFIX, "caller-prefix", 1);
	option_add(OPT_QUEUE, "queue", 1);
	option_add(OPT_UNITS, "units", 1);
	option_add(OPT_REG_DEMAND, "demand-registration", 0);
}

/* "status <pppiiii> <0..31>" or "text <pppiiii> <text>" */
static void command(const char *line)
{
	char number[8];
	int prefix, ident, status, rc;
	int len = 0;

	if (!line[0])
		return;
	if ((sscanf(line, "status %7[0-9] %n", number, &len) != 1 && sscanf(line, "text %7[0-9]%n", number, &len) != 1) || !len || strlen(number) != 7) {
		LOGP(DMPT1327, LOGL_NOTICE, "Command '%s' is not known, use '-h' for help!\n", line);
		return;
	}
	ident = atoi(number + 3);
	number[3] = '\0';
	prefix = atoi(number);

	if (prefix > 127)
		rc = -EINVAL;
	else if (line[0] == 's') {
		char end;

		rc = (sscanf(line + len, "%2d%c", &status, &end) == 1) ? mpt1327_send_status(prefix, ident, status) : -EINVAL;
	} else
		rc = (line[len] == ' ') ? mpt1327_send_text(prefix, ident, line + len + 1) : -EINVAL;
	if (rc < 0)
		LOGP(DMPT1327, LOGL_NOTICE, "Command '%s' failed: %s\n", line, (rc == -EBUSY) ? "the Radio Unit is busy or there is no control channel" : "a value is not valid");
}

static void myhandler(void)
{
	char *line;

	msg_fifo_read(&cmd_fifo);
	while ((line = msg_fifo_line(&cmd_fifo)))
		command(line);
}

static int read_sys(const char *param, const char *value, int digits)
{
	int result = 0;
	int i;

	if ((int)strlen(value) < digits) {
		result = strtoul(value, NULL, 0);
		if (result >= (1 << digits)) {
			fprintf(stderr, "Given '%s' value is out of range for %d binary digits, use '-h' for help!\n", param, digits);
			return -EINVAL;
		}
		return result;
	}

	if ((int)strlen(value) > digits) {
		fprintf(stderr, "Given '%s' value must have exactly %d binary digits, use '-h' for help!\n", param, digits);
		return -EINVAL;
	}

	for (i = 0; i < (int)strlen(value); i++) {
		if (value[i] < '0' || value[i] > '1') {
			fprintf(stderr, "Given '%s' value must only have binary digits of '0' or '1', use '-h' for help!\n", param);
			return -EINVAL;
		}
		result = (result << 1) | (value[i] - '0');
	}

	return result;
}

static int handle_options(int short_option, int argi, char **argv)
{
	int rc;
	const char *p;

	switch (short_option) {
	case 'B':
		if (!strcmp(argv[argi], "list")) {
			mpt1327_band_list();
			return 0;
		}
		rc = mpt1327_band_by_short_name(argv[argi]);
		if (rc < 0) {
			fprintf(stderr, "Given band '%s' is illegal, use '-h' for help!\n", argv[argi]);
			return -EINVAL;
		}
		band = rc;
		break;
	case 'R':
		monitor = 1;
		if (!strcasecmp(argv[argi], "base"))
			monitor = 0;
		else if (!strcasecmp(argv[argi], "monitor"))
			monitor_dir = MPT_DOWN;
		else if (!strcasecmp(argv[argi], "monitor-radios"))
			monitor_dir = MPT_UP;
		else {
			fprintf(stderr, "Given role '%s' is unknown, use '-h' for help!\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case 'T':
		if (!strcmp(argv[argi], "list")) {
			mpt1327_channel_list();
			return 0;
		}
		rc = mpt1327_channel_by_short_name(argv[argi]);
		if (rc < 0) {
			fprintf(stderr, "Error, channel type '%s' unknown. Please use '-t list' to get a list. I suggest to use the default.\n", argv[argi]);
			return -EINVAL;
		}
		OPT_ARRAY(num_chan_type, chan_type, rc)
		break;
	case 'O':
		sys = 0x0000;
		rc = read_sys("OID", argv[argi + 0], 7);
		if (rc < 0)
			return rc;
		sys = sys | (rc << 7);
		rc = read_sys("NDD", argv[argi + 1], 4);
		if (rc < 0)
			return rc;
		sys = sys | (rc << 3);
		rc = read_sys("LAB", argv[argi + 2], 3);
		if (rc < 0)
			return rc;
		sys = sys | rc;
		break;
	case 'N':
		sys = 0x4000;
		rc = read_sys("NET", argv[argi + 0], 2);
		if (rc < 0)
			return rc;
		sys = sys | (rc << 12);
		rc = read_sys("NDD", argv[argi + 1], 9);
		if (rc < 0)
			return rc;
		sys = sys | (rc << 3);
		rc = read_sys("LAB", argv[argi + 2], 3);
		if (rc < 0)
			return rc;
		sys = sys | rc;
		break;
	case 'S':
		p = strchr(argv[argi], '=');
		if (!p) {
			fprintf(stderr, "Given sysdef parameter '%s' requires '=' character to set value, use '-h' for help!\n", argv[argi]);
			return -EINVAL;
		}
		p++;
		if (!strncasecmp(argv[argi], "wt=", p - argv[argi])) {
			wt = atoi(p);
			if (wt != 5 && wt != 10 && wt != 15) {
sysdef_oor:
				fprintf(stderr, "Given sysdef parameter '%s' out of range, use '-h' for help!\n", argv[argi]);
				return -EINVAL;
			}
		} else
		if (!strncasecmp(argv[argi], "per=", p - argv[argi])) {
			per = atoi(p);
			if (per < 0 || per >31)
				goto sysdef_oor;
		} else
		if (!strncasecmp(argv[argi], "pon=", p - argv[argi])) {
			pon = atoi(p);
			if (pon != 0 && pon != 1)
				goto sysdef_oor;
		} else
		if (!strncasecmp(argv[argi], "timeout=", p - argv[argi])) {
			timeout = atoi(p);
		} else
		{
			fprintf(stderr, "Given sysdef parameter '%s' unknown, use '-h' for help!\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case 'G':
		rc = mpt1327_add_groups(argv[argi]);
		if (rc < 0) {
			if (rc == -ENOSPC)
				fprintf(stderr, "Too many group ranges, %d are possible.\n", MAX_GROUP_BLOCKS);
			else
				fprintf(stderr, "Given groups '%s' are illegal, use '-h' for help!\n", argv[argi]);
			return rc;
		}
		break;
	case 'Q':
		if (!strcasecmp(argv[argi], "auto"))
			squelch_db = 0.0;
		else
			squelch_db = atof(argv[argi]);
		break;
	case OPT_DISPATCHER:
		rc = mpt1327_add_dispatcher(argv[argi]);
		if (rc < 0) {
			if (rc == -ENOSPC)
				fprintf(stderr, "Too many dispatchers, %d are possible.\n", MAX_DISPATCHERS);
			else
				fprintf(stderr, "Given dispatcher '%s' is illegal, use '-h' for help!\n", argv[argi]);
			return rc;
		}
		break;
	case OPT_PBX_OFFSET:
		if (!argv[argi][0] || strlen(argv[argi]) > 4 || strspn(argv[argi], "0123456789") != strlen(argv[argi])) {
			fprintf(stderr, "Given PBX offset '%s' is illegal, use '-h' for help!\n", argv[argi]);
			return -EINVAL;
		}
		pbx_offset = atoi(argv[argi]);
		break;
	case OPT_UNITS:
		rc = mpt1327_add_units(argv[argi]);
		if (rc < 0) {
			if (rc == -ENOSPC)
				fprintf(stderr, "Too many ranges of Radio Units, %d are possible.\n", MAX_GROUP_BLOCKS);
			else
				fprintf(stderr, "Given Radio Units '%s' are illegal, use '-h' for help!\n", argv[argi]);
			return rc;
		}
		break;
	case OPT_REG_DEMAND:
		mpt1327_set_register_demand(1);
		break;
	case OPT_QUEUE:
		if (!argv[argi][0] || strlen(argv[argi]) > 4 || strspn(argv[argi], "0123456789") != strlen(argv[argi]) || mpt1327_set_queue(atoi(argv[argi])) < 0) {
			fprintf(stderr, "Given queue time '%s' is illegal, use '-h' for help!\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_PSTN_PREFIX:
		pstn_prefix = options_strdup(argv[argi]);
		break;
	case OPT_CALLED_STRIP:
		called_strip = options_strdup(argv[argi]);
		break;
	case OPT_CALLED_PREFIX:
		called_prefix = options_strdup(argv[argi]);
		break;
	case OPT_CALLER_STRIP:
		caller_strip = options_strdup(argv[argi]);
		break;
	case OPT_CALLER_PREFIX:
		caller_prefix = options_strdup(argv[argi]);
		break;
	case OPT_CMD_FIFO:
		cmd_fifo_path = options_strdup(argv[argi]);
		break;
	default:
		return main_mobile_handle_options(short_option, argi, argv);
	}

	return 1;
}

static const struct number_lengths number_lengths[] = {
	{ 7, "number 'pppiiii' (prefix, ident)" },
	{ 0, NULL },
};

int main(int argc, char *argv[])
{
	int rc, argi;
	const char *station_id = "";
	int mandatory = 0;
	int started = 0;
	int i;

	/* init mobile interface */
	main_mobile_init("0123456789", number_lengths, NULL, mpt1327_number_valid, "oldgerman");
	main_mobile_set_subscribers();

	/* handle options / config file */
	add_options();
	rc = options_config_file(argc, argv, "~/.osmocom/analog/mpt1327.conf", handle_options);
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

	if (monitor) {
		main_mobile_set_no_calls();
		main_mobile_set_directions(0, 1);
		if (num_chan_type)
			fprintf(stderr, "Note: a monitor receives every channel type, '-T' is not used.\n");
		for (i = 0; i < num_kanal; i++)
			chan_type[i] = CHAN_TYPE_MONITOR;
		num_chan_type = num_kanal;
		if (sys < 0)
			sys = 0;
	}

	if (!num_kanal) {
		printf("No channel (\"Kanal\") is specified, I suggest channel 1.\n\n");
		mandatory = 1;
	}
	if (use_sdr) {
		/* set device */
		for (i = 0; i < num_kanal; i++)
			dsp_device[i] = "sdr";
		num_device = num_kanal;
		/* set channel types for more than 1 channel */
		if (num_kanal > 1 && num_chan_type == 0) {
			chan_type[0] = CHAN_TYPE_CC;
			for (i = 1; i < num_kanal; i++)
				chan_type[i] = CHAN_TYPE_TC;
			num_chan_type = num_kanal;
		}

	}
	if (num_kanal == 1 && num_device == 0)
		num_device = 1; /* use default */
	if (num_kanal != num_device) {
		fprintf(stderr, "You need to specify as many sound devices as you have channels.\n");
		exit(EXIT_FAILURE);
	}
	if (num_kanal == 1 && num_chan_type == 0)
		num_chan_type = 1; /* use default */
	if (num_kanal != num_chan_type) {
		fprintf(stderr, "You need to specify as many channel types as you have channels.\n");
		exit(EXIT_FAILURE);
	}

	if (sys < 0) {
		fprintf(stderr, "No System Identity Code is specified, make them match with your radio unit.\n\n");
		mandatory = 1;
	}
	if (isinf(squelch_db) && pon == 0) {
		fprintf(stderr, "'Pressel On' message (PON) and squelch are turned off. Enable one of them.\n\n");
		mandatory = 1;
	}
	if (pon && timeout <= per) {
		fprintf(stderr, "The defined timeout value is lower than the Periodic message interval (PER). Define a greater timeout.\n\n");
		mandatory = 1;
	}
	if (pon && (timeout && !per)) {
		fprintf(stderr, "You must enable Periodic message interval (PER), if you use timeout (and have no squelch).\n\n");
		mandatory = 1;
	}
	if (!pon && !timeout) {
		fprintf(stderr, "Warning: 'Pressel On' message (PON) and timeout is both disabled. There will be no way to detect loss of Radio Unit.\n\n");
	}

	if (do_de_emphasis || do_pre_emphasis) {
		printf("Don't use pre-/de-emphasis: signaling is sent without it, and speech from and to the network always gets it.\n\n");
		mandatory = 1;
	}

	if (mandatory) {
		print_help(argv[0]);
		return 0;
	}

	/* no SDR, no squelch */
	if (!use_sdr && !isinf(squelch_db)) {
		fprintf(stderr, "Cannot use squelch without SDR! Analog receivers don't give use RSSI.\n");
		goto fail;
	}

	if (!monitor)
		printf("Using Sysdef 0x%04x:\n", sys);
	if (monitor) {
		;
	} else if (!(sys & 0x4000)) {
		printf("OID=%d NDD=%d LAB=%d\n", (sys >> 7) & 0x7f, (sys >> 3) & 0xf, sys & 0x7);
	} else {
		printf("NET=%d NDD=%d LAB=%d\n", (sys >> 12) & 0x3, (sys >> 3) & 0x1ff, sys & 0x7);
	}

	/* inits */
	fm_init(fast_math);
	dsp_init();
	init_codeword();
	if (!monitor && !mpt1327_sys_valid(sys)) {
		fprintf(stderr, "The given System Identity Code 0x%04x is not permitted: it puts the synchronisation sequence into the system codeword.\n", sys);
		goto fail;
	}
	init_sysdef(sys, wt, per, pon, timeout);
	if (mpt1327_set_number_rule(NUMBER_RULE_CALLED, called_strip, called_prefix) < 0
	 || mpt1327_set_number_rule(NUMBER_RULE_CALLER, caller_strip, caller_prefix) < 0) {
		fprintf(stderr, "Given digits to strip or prefix are illegal, use '-h' for help!\n");
		goto fail;
	}
	if (mpt1327_set_numbers(pbx_offset, pstn_prefix) < 0) {
		fprintf(stderr, "Given PBX offset or PSTN prefix is illegal, use '-h' for help!\n");
		goto fail;
	}

	/* create transceiver instance */
	for (i = 0; i < num_kanal; i++) {
		rc = mpt1327_create(band, kanal[i], chan_type[i], dsp_device[i], use_sdr, dsp_samplerate, rx_gain, tx_gain, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback, squelch_db);
		if (rc < 0) {
			fprintf(stderr, "Failed to create transceiver instance. Quitting!\n");
			goto fail;
		}
		if (monitor) {
			printf("monitor on channel %s ready, please tune receiver to %.4f MHz. (%s)\n", kanal[i], mpt1327_channel2freq(band, atoi(kanal[i]), monitor_dir == MPT_UP) / 1e6, mpt1327_band_name(band));
			continue;
		}
		printf("base station on channel %s ready, please tune transmitter to %.4f MHz and receiver to %.4f MHz. (%s %.3f MHz offset)\n", kanal[i], mpt1327_channel2freq(band, atoi(kanal[i]), 0) / 1e6, mpt1327_channel2freq(band, atoi(kanal[i]), 1) / 1e6, mpt1327_band_name(band), mpt1327_channel2freq(band, atoi(kanal[i]), 2) / 1e6);
	}

	if (monitor)
		mpt1327_monitor(monitor_dir);
	else {
		mpt1327_check_channels();
		if (msg_fifo_open(&cmd_fifo, cmd_fifo_path, CMD_FIFO_NAME, NULL) < 0)
			goto fail;
	}

	started = 1;
	main_mobile_loop("mpt1327", &quit, (monitor) ? NULL : myhandler, station_id);
	if (!monitor)
		msg_fifo_close(&cmd_fifo);

fail:
	/* destroy transceiver instance */
	flush_units();
	while (sender_head)
		mpt1327_destroy(sender_head);

	/* exits */
	main_mobile_exit();
	fm_exit();

	options_free();

	return (started) ? 0 : 1;
}


/* A base station needs both directions, a monitor receives only; split devices are allowed */
int sdr_check_separate_device_support(int tx_only, int rx_only, int split_mode)
{
	(void)split_mode; /* split mode is fine - we just need both TX and RX */
	if (monitor)
		return (tx_only) ? -1 : 0;
	if (tx_only || rx_only)
		return -1;
	return 0;
}
