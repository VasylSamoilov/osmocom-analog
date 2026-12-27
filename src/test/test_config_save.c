/* The action config.save: settings changed over the control socket in the program's config file */

#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "../liboptions/options.h"
#include "../libcontrol/control.h"

static int fails;

static void check(int ok, const char *what)
{
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
	if (!ok)
		fails++;
}

/* a radio with settings, and the options with the same values */
typedef struct radio {
	double	gain, ppm;
	int	keying;
	char	antenna[300];
	int	squelch, classes, busy;
} radio_t;

static radio_t radio;

static const setting_t settings[] = {
	{ .name = "gain", .type = SETTING_DOUBLE, .offset = offsetof(radio_t, gain) },
	{ .name = "ppm", .type = SETTING_DOUBLE, .offset = offsetof(radio_t, ppm) },
	{ .name = "keying", .type = SETTING_BOOL, .offset = offsetof(radio_t, keying) },
	{ .name = "antenna", .type = SETTING_STRING, .offset = offsetof(radio_t, antenna), .max = 300 },
	{ .name = "squelch", .type = SETTING_INT, .offset = offsetof(radio_t, squelch) },
	{ .name = "classes", .type = SETTING_INT, .offset = offsetof(radio_t, classes) },
	{ .name = "busy", .type = SETTING_INT, .offset = offsetof(radio_t, busy) },
	{ .name = NULL }
};

static const control_option_t radio_options[] = {
	{ "gain", "rx-gain", NULL, NULL, NULL },
	{ "ppm", "rx-ppm", "ppm", NULL, NULL },
	{ "keying", "keying", NULL, NULL, NULL },
	{ "antenna", "antenna", NULL, NULL, NULL },
	{ "classes", "sysinfo", NULL, "olc=", NULL },
	{ "busy", "sysinfo", NULL, "maxbusy=", NULL },
	{ NULL, NULL, NULL, NULL, NULL }
};

static void get_cfg(void *obj, void *cfg)
{
	memcpy(cfg, obj, sizeof(radio_t));
}

static int refuse;

static int apply(void *obj, const void *cfg, char *why, size_t len)
{
	if (refuse) {
		snprintf(why, len, "not now");
		return -EBUSY;
	}
	memcpy(obj, cfg, sizeof(radio_t));
	return 0;
}

static const control_component_t component = {
	.path = "radio", .help = "a radio", .obj = &radio,
	.settings = settings, .cfg_size = sizeof(radio_t), .get_cfg = get_cfg, .apply = apply, .options = radio_options,
};

/* the same settings as another program shows them */
static radio_t shown;
static const control_component_t shown_component = {
	.path = "shown", .help = "the radio of another program", .obj = &shown,
	.settings = settings, .cfg_size = sizeof(radio_t), .get_cfg = get_cfg, .apply = apply, .options = radio_options, .not_own = 1,
};

/* two of several radios of one program, each with lines of its own in the file, and a program's only one */
static radio_t unit1, unit2, single;
static const control_component_t unit1_component = {
	.path = "unit1", .help = "the first radio", .obj = &unit1, .option_scope = 1,
	.settings = settings, .cfg_size = sizeof(radio_t), .get_cfg = get_cfg, .apply = apply, .options = radio_options,
};
static const control_component_t unit2_component = {
	.path = "unit2", .help = "the second radio", .obj = &unit2, .option_scope = 2,
	.settings = settings, .cfg_size = sizeof(radio_t), .get_cfg = get_cfg, .apply = apply, .options = radio_options,
};
static const control_component_t single_component = {
	.path = "single", .help = "the only radio", .obj = &single, .option_scope = 1, .option_scope_only = 1,
	.settings = settings, .cfg_size = sizeof(radio_t), .get_cfg = get_cfg, .apply = apply, .options = radio_options,
};
static int command_scope;	/* of the option on the command line of start() */

/* settings that one option takes as a list */
typedef struct squelch {
	int	mode, open;
	char	name[64];
} squelch_t;

static squelch_t squelch;

static const setting_t squelch_settings[] = {
	{ .name = "mode", .type = SETTING_INT, .offset = offsetof(squelch_t, mode) },
	{ .name = "open_at", .type = SETTING_INT, .offset = offsetof(squelch_t, open), .key = "open" },
	{ .name = "name", .type = SETTING_STRING, .offset = offsetof(squelch_t, name), .max = 64 },
	{ .name = NULL }
};

/* a setting whose option has other words, and one with a pair of options */
typedef struct echo {
	int	automatic, delay, on;
} echo_t;

static echo_t echo;

static const setting_t echo_settings[] = {
	{ .name = "auto", .type = SETTING_BOOL, .offset = offsetof(echo_t, automatic) },
	{ .name = "delay", .type = SETTING_INT, .offset = offsetof(echo_t, delay) },
	{ .name = "on", .type = SETTING_BOOL, .offset = offsetof(echo_t, on) },
	{ .name = NULL }
};

static const char *choose_delay(const void *cfg, char *value, size_t len)
{
	const echo_t *e = cfg;

	if (e->automatic && e->delay == 99)
		return NULL;
	if (e->automatic)
		snprintf(value, len, "auto");
	else
		snprintf(value, len, "%d", e->delay);
	return "delay";
}

static const char *choose_on(const void *cfg, char *value, size_t len)
{
	(void)value; (void)len;
	return ((const echo_t *)cfg)->on ? "echo" : "no-echo";
}

static const control_option_t echo_options[] = {
	{ .setting = "auto", .choose = choose_delay },
	{ .setting = "delay", .choose = choose_delay },
	{ .setting = "on", .also = "echo no-echo", .choose = choose_on },
	{ .setting = NULL }
};

static void echo_get(void *obj, void *cfg)
{
	memcpy(cfg, obj, sizeof(echo_t));
}

static int echo_apply(void *obj, const void *cfg, char *why, size_t len)
{
	(void)why; (void)len;
	memcpy(obj, cfg, sizeof(echo_t));
	return 0;
}

static const control_component_t echo_component = {
	.path = "echo", .obj = &echo, .options = echo_options,
	.settings = echo_settings, .cfg_size = sizeof(echo_t), .get_cfg = echo_get, .apply = echo_apply,
};

static void squelch_get(void *obj, void *cfg)
{
	memcpy(cfg, obj, sizeof(squelch_t));
}

static int squelch_apply(void *obj, const void *cfg, char *why, size_t len)
{
	(void)why; (void)len;
	memcpy(obj, cfg, sizeof(squelch_t));
	return 0;
}

static const control_component_t squelch_component = {
	.path = "squelch", .obj = &squelch, .option_list = "sql", .option_list_also = "sq1 sq2",
	.settings = squelch_settings, .cfg_size = sizeof(squelch_t), .get_cfg = squelch_get, .apply = squelch_apply,
};

static int handle_options(int short_option, int argi, char *argv[])
{
	int unit = options_scope();

	/* a line without a unit is for all of them, the only radio is the first */
	if (short_option == 'G' && unit != 2)
		unit1.gain = single.gain = atof(argv[argi]);
	if (short_option == 'G' && unit != 1)
		unit2.gain = atof(argv[argi]);
	if (short_option == 'S' && unit != 1 && !strncmp(argv[argi], "olc=", 4))
		unit2.classes = strtol(argv[argi] + 4, NULL, 0);
	if (unit)
		return 1;
	switch (short_option) {
	case 'G':
		radio.gain = atof(argv[argi]);
		break;
	case 1001:
		radio.ppm = atof(argv[argi]);
		break;
	case 1002:
		radio.ppm = atof(argv[argi]);
		break;
	case 1003:
		radio.keying = atoi(argv[argi]);
		break;
	case 1004:
		snprintf(radio.antenna, sizeof(radio.antenna), "%s", argv[argi]);
		break;
	case 1005:
		return settings_parse_list(squelch_settings, &squelch, argv[argi], NULL) < 0 ? -1 : 1;
	case 1006:
		squelch.open = atoi(argv[argi]);
		break;
	case 1007:
		echo.automatic = !strcmp(argv[argi], "auto");
		if (!echo.automatic)
			echo.delay = atoi(argv[argi]);
		break;
	case 1008:
	case 1009:
		echo.on = (short_option == 1008);
		break;
	case 'S':
		if (!strncmp(argv[argi], "olc=", 4))
			radio.classes = strtol(argv[argi] + 4, NULL, 0);
		if (!strncmp(argv[argi], "maxbusy=", 8))
			radio.busy = atoi(argv[argi] + 8);
		break;
	}
	return 1;
}

static char dir[] = "test_config_save.XXXXXX", file[64], sock[64];

static void put_file(const char *text)
{
	FILE *fp = fopen(file, "w");

	fputs(text, fp);
	fclose(fp);
}

static int file_is(const char *text)
{
	static char buf[4096];
	FILE *fp = fopen(file, "r");
	size_t n = fp ? fread(buf, 1, sizeof(buf) - 1, fp) : 0;

	if (fp)
		fclose(fp);
	buf[n] = '\0';
	if (strcmp(buf, text))
		printf("file is:\n%s", buf);
	return fp && !strcmp(buf, text);
}

/* the start of a program: the file, then the command line */
static int start(const char *option, const char *value)
{
	char *argv[] = { "test", "--config", file, (char *)option, (char *)value, NULL };
	int argc = option ? 5 : 3;

	memset(&radio, 0, sizeof(radio));
	memset(&squelch, 0, sizeof(squelch));
	memset(&echo, 0, sizeof(echo));
	memset(&unit1, 0, sizeof(unit1));
	memset(&unit2, 0, sizeof(unit2));
	memset(&single, 0, sizeof(single));
	options_free();
	options_scope_word("unit");
	option_add('G', "rx-gain", 1);
	option_add(1001, "ppm", 1);
	option_add(1002, "rx-ppm", 1);
	option_add(1003, "keying", 1);
	option_add(1004, "antenna", 1);
	option_add('S', "sysinfo", 1);
	option_add(1005, "sql", 1);
	option_add(1006, "sq2", 1);
	option_add(1007, "delay", 1);
	option_add(1008, "echo", 0);
	option_add(1009, "no-echo", 0);
	if (options_config_file(argc, argv, "", handle_options) <= 0)
		return -1;
	options_command_scope(command_scope);
	argc = options_command_line(argc, argv, handle_options);
	control_remove(&unit1_component);
	control_remove(&unit2_component);
	control_remove(&single_component);
	control_add(&unit1_component);
	control_add(&unit2_component);
	control_add(&single_component);
	control_remove(&component);
	control_remove(&squelch_component);
	control_add(&component);
	control_add(&squelch_component);
	control_remove(&echo_component);
	control_add(&echo_component);
	control_add(&shown_component);
	return argc;
}


static char *ask(const char *request)
{
	static char answer[8192];
	struct sockaddr_un sa = { .sun_family = AF_UNIX };
	int fd = socket(AF_UNIX, SOCK_STREAM, 0), i;
	static double now;
	ssize_t n;

	snprintf(sa.sun_path, sizeof(sa.sun_path), "%s", sock);
	answer[0] = '\0';
	if (connect(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0 || write(fd, request, strlen(request)) < 0 || write(fd, "\n", 1) < 0) {
		perror("socket");
		exit(1);
	}
	for (i = 0; i < 4; i++)
		control_poll(now += 1.0);
	n = recv(fd, answer, sizeof(answer) - 1, MSG_DONTWAIT);
	answer[(n > 0) ? n : 0] = '\0';
	close(fd);
	control_poll(now += 1.0);
	return answer;
}

static int set(const char *name, const char *value)
{
	char request[512];

	snprintf(request, sizeof(request), "{\"op\":\"set\",\"addr\":\"radio.%s\",\"value\":%s}", name, value);
	return strstr(ask(request), "\"ok\":true") != NULL;
}

#define REVERT(addr) "{\"op\":\"do\",\"addr\":\"config.revert\",\"args\":{\"setting\":\"" addr "\"}}"
#define SAVE "{\"op\":\"do\",\"addr\":\"config.save\"}"

int main(void)
{
	struct stat st;
	char *got, text[300];
	radio_t before;
	int i;

	if (!mkdtemp(dir))
		return 1;
	snprintf(file, sizeof(file), "%s/sub/test.conf", dir);
	snprintf(sock, sizeof(sock), "%s/test.sock", dir);

	/* there is no file yet */
	check(start(NULL, NULL) > 0, "a start without a file");
	config_control_add();
	check(control_start("test", "1", sock) == 0, "the socket");
	got = ask(SAVE);
	check(strstr(got, "\"saved\":[],\"not_saved\":[]") && access(file, F_OK) < 0, "nothing changed: no file is made");
	shown.gain = 7;
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"config.changed\"}"), "\"value\":0") != NULL, "a setting of another program does not count");
	set("gain", "30.5");
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"config.changed\"}"), "\"value\":1") != NULL, "one setting is changed");
	check(strstr(ask(SAVE), "{\"setting\":\"radio.gain\",\"option\":\"rx-gain\",\"value\":\"30.5\",\"command_line_wins\":false}") != NULL, "it is saved");
	check(file_is("rx-gain 30.5\n"), "the file and its directory are made");
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"config.changed\"}"), "\"value\":0") != NULL, "and nothing is left to save");

	/* taken back */
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"config.unsaved\"}"), "\"value\":[]") != NULL, "no setting is listed as unsaved");
	set("gain", "31");
	set("antenna", "\"A\"");
	ask("{\"op\":\"set\",\"addr\":\"unit2.gain\",\"value\":9}");
	shown.gain = 8;
	got = ask("{\"op\":\"get\",\"addr\":\"config.unsaved\"}");
	check(strstr(got, "{\"setting\":\"radio.gain\",\"saved\":30.5,\"value\":31}") && strstr(got, "{\"setting\":\"radio.antenna\",\"saved\":\"\",\"value\":\"A\"}")
	   && strstr(got, "{\"setting\":\"unit2.gain\",\"saved\":0,\"value\":9}") && !strstr(got, "shown"), "the unsaved settings with both values");
	check(strstr(ask(REVERT("radio.nothing")), "ENOENT") && strstr(ask(REVERT("nowhere")), "ENOENT") && radio.gain == 31, "nothing at an address: refused");
	got = ask(REVERT("radio.gain"));
	check(strstr(got, "\"reverted\":[{\"setting\":\"radio.gain\",\"value\":30.5}],\"not_reverted\":[]") && radio.gain == 30.5 && !strcmp(radio.antenna, "A"),
	      "one setting has the saved value again");
	set("gain", "32");
	refuse = 1;
	got = ask(REVERT("radio"));
	check(strstr(got, "\"reverted\":[],\"not_reverted\":[{\"setting\":\"radio.gain\",\"why\":\"not now\"},{\"setting\":\"radio.antenna\",\"why\":\"not now\"}]")
	   && radio.gain == 32 && radio.antenna[0] == 'A', "what the program refuses is named");
	refuse = 0;
	ask(REVERT(""));
	check(radio.gain == 30.5 && !radio.antenna[0] && unit2.gain == 0 && shown.gain == 8 && file_is("rx-gain 30.5\n")
	   && strstr(ask("{\"op\":\"get\",\"addr\":\"config.changed\"}"), "\"value\":0"), "all of them, not those of another program; the file stays");

	radio.gain = 40;
	ask(SAVE);
	check(file_is("rx-gain 40\n"), "a change that did not come over the socket is saved too");
	set("gain", "41");
	set("gain", "40");
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"config.changed\"}"), "\"value\":0") != NULL, "a value taken back is no change");

	/* the other lines stay, byte by byte */
	put_file("# my radio\n\n  G  20   \n#rx-gain 5\nkeying\t1\n# the end");
	chmod(file, 0640);
	check(start(NULL, NULL) > 0 && radio.gain == 20, "a file with comments and a short name");
	set("gain", "-3.25");
	ask(SAVE);
	check(file_is("# my radio\n\nrx-gain -3.25\n#rx-gain 5\nkeying\t1\n# the end"), "the line of the option in its place, all others as they were");
	check(!stat(file, &st) && (st.st_mode & 0777) == 0640, "the rights of the file stay");
	set("ppm", "4.40012345");
	set("keying", "false");
	set("antenna", "\"RX 2 \\\"a\\\\b\\\" #\"");
	set("squelch", "7");
	got = ask(SAVE);
	check(strstr(got, "\"not_saved\":[{\"setting\":\"radio.squelch\",\"why\":\"there is no option for it\"}]") != NULL, "a setting without an option is named");
	check(file_is("# my radio\n\nrx-gain -3.25\n#rx-gain 5\nkeying 0\n# the end\nrx-ppm 4.40012345\nantenna \"RX 2 \\\"a\\\\b\\\" #\"\n"), "new lines at the end");
	before = radio;
	before.squelch = 0;
	check(start(NULL, NULL) > 0 && radio.gain == before.gain && radio.ppm == before.ppm && radio.keying == before.keying
	      && !strcmp(radio.antenna, before.antenna), "the next start reads the same values");
	check(start("--rx-gain", "11") > 0 && radio.gain == 11, "the command line wins");
	set("gain", "12");
	check(strstr(ask(SAVE), "\"command_line_wins\":true") != NULL, "and this is told");

	/* two options for one value: the last one counts */
	put_file("rx-ppm 1\nppm 2\nkeying 1\n");
	check(start(NULL, NULL) > 0 && radio.ppm == 2, "the general option after the other");
	set("ppm", "3");
	ask(SAVE);
	check(file_is("ppm 2\nkeying 1\nrx-ppm 3\n") && start(NULL, NULL) > 0 && radio.ppm == 3, "the saved line is put after it");

	/* one option with several keys: a line for each */
	put_file("S sid=5\nsysinfo 'olc=0xff00'\nsysinfo dcc=1\n");
	check(start("--sysinfo", "maxbusy=3") > 0 && radio.classes == 0xff00 && radio.busy == 3, "options with a key");
	set("classes", "255");
	set("busy", "4");
	got = ask(SAVE);
	check(strstr(got, "\"key\":\"olc=\",\"value\":\"255\",\"command_line_wins\":false") && strstr(got, "\"key\":\"maxbusy=\",\"value\":\"4\",\"command_line_wins\":true"),
	      "the command line has only one of the keys");
	check(file_is("S sid=5\nsysinfo olc=255\nsysinfo dcc=1\nsysinfo maxbusy=4\n"), "the line with the same key is replaced");
	check(start(NULL, NULL) > 0 && radio.classes == 255 && radio.busy == 4, "and read back");
	put_file("ppm 2\nkeying 1\nrx-ppm 3\n");
	start(NULL, NULL);

	/* an option that takes a list of settings */
	put_file("sql open=5\nsql mode=2,open=6,name=a,b\nsql name=x,y\n");
	check(start(NULL, NULL) > 0 && squelch.open == 6 && squelch.mode == 2 && !strcmp(squelch.name, "x,y"), "options with lists");
	ask("{\"op\":\"set\",\"addr\":\"squelch\",\"values\":{\"open_at\":7,\"name\":\"p,q r\"}}");
	ask(SAVE);
	check(file_is("sql mode=2,open=6,name=a,b\nsql \"name=p,q r\"\nsql open=7\n"), "a line with several settings stays, the new one is put after it");
	check(start(NULL, NULL) > 0 && squelch.open == 7 && squelch.mode == 2 && !strcmp(squelch.name, "p,q r"), "and read back");
	put_file("sql mode=1\nsq2 3\n");
	check(start("--sql", "mode=1,open=9") > 0, "a list on the command line");
	ask("{\"op\":\"set\",\"addr\":\"squelch\",\"values\":{\"open_at\":7,\"mode\":4,\"name\":\"p,open=2\"}}");
	got = ask(SAVE);
	check(strstr(got, "\"key\":\"open=\",\"value\":\"7\",\"command_line_wins\":true") != NULL, "has the setting among others");
	check(strstr(got, "looks like another setting") != NULL, "a value that would be read as two is refused");
	check(file_is("sq2 3\nsql mode=4\nsql open=7\n"), "after the other option of the same value");
	put_file("ppm 2\nkeying 1\nrx-ppm 3\n");
	start(NULL, NULL);

	/* options that are not the setting and its value */
	put_file("delay 20\nno-echo\nkeying 1\n");
	check(start(NULL, NULL) > 0 && echo.delay == 20 && !echo.on, "a number and a flag");
	ask("{\"op\":\"set\",\"addr\":\"echo\",\"values\":{\"auto\":true,\"on\":true}}");
	got = ask(SAVE);
	check(strstr(got, "\"option\":\"delay\",\"value\":\"auto\"") && strstr(got, "{\"setting\":\"echo.on\",\"option\":\"echo\",\"command_line_wins\":false}"),
	      "the word of the option, and a flag without a value");
	check(file_is("delay auto\nno-echo\nkeying 1\necho\n") && start(NULL, NULL) > 0 && echo.automatic && echo.on, "the flag after its opposite, read back");
	ask("{\"op\":\"set\",\"addr\":\"echo\",\"values\":{\"auto\":false,\"delay\":30,\"on\":false}}");
	ask(SAVE);
	check(file_is("delay 30\nkeying 1\necho\nno-echo\n") && start(NULL, NULL) > 0 && !echo.automatic && echo.delay == 30 && !echo.on, "two settings in one line, the flag back");
	ask("{\"op\":\"set\",\"addr\":\"echo\",\"values\":{\"auto\":true,\"delay\":99}}");
	check(strstr(ask(SAVE), "{\"setting\":\"echo.auto\",\"why\":\"there is no option for this value\"}") && file_is("delay 30\nkeying 1\necho\nno-echo\n"), "a value no option says");
	put_file("ppm 2\nkeying 1\nrx-ppm 3\n");
	start(NULL, NULL);

	/* lines for one of several radios */
	put_file("rx-gain 5\nkeying 1\n");
	check(start(NULL, NULL) > 0 && unit1.gain == 5 && unit2.gain == 5, "a line without a unit is for all");
	ask("{\"op\":\"set\",\"addr\":\"unit2.gain\",\"value\":9}");
	got = ask(SAVE);
	check(strstr(got, "{\"setting\":\"unit2.gain\",\"option\":\"rx-gain\",\"value\":\"9\",\"command_line_wins\":false}") != NULL, "a setting of the second radio is saved");
	check(file_is("rx-gain 5\nkeying 1\nunit 2 rx-gain 9\n"), "as a line of its own, the line for all stays");
	check(start(NULL, NULL) > 0 && radio.gain == 5 && unit1.gain == 5 && unit2.gain == 9, "read back by the second radio only");
	ask("{\"op\":\"set\",\"addr\":\"unit2.gain\",\"value\":10}");
	ask("{\"op\":\"set\",\"addr\":\"unit1.gain\",\"value\":3}");
	ask("{\"op\":\"set\",\"addr\":\"unit2.classes\",\"value\":7}");
	ask(SAVE);
	check(file_is("rx-gain 5\nkeying 1\nunit 2 rx-gain 10\nunit 1 rx-gain 3\nunit 2 sysinfo olc=7\n"), "its line is replaced, the first radio gets one, a key too");
	check(start(NULL, NULL) > 0 && radio.gain == 5 && unit1.gain == 3 && unit2.gain == 10 && unit2.classes == 7, "each reads its own");
	set("gain", "6");
	ask(SAVE);
	check(file_is("rx-gain 6\nkeying 1\nunit 2 rx-gain 10\nunit 1 rx-gain 3\nunit 2 sysinfo olc=7\n"), "a setting of no unit replaces the line for all");
	command_scope = 2;
	check(start("--rx-gain", "11") > 0 && unit2.gain == 11, "an option of the second radio on the command line");
	command_scope = 0;
	ask("{\"op\":\"set\",\"addr\":\"unit1.gain\",\"value\":4}");
	ask("{\"op\":\"set\",\"addr\":\"unit2.gain\",\"value\":12}");
	got = ask(SAVE);
	check(strstr(got, "{\"setting\":\"unit1.gain\",\"option\":\"rx-gain\",\"value\":\"4\",\"command_line_wins\":false}")
	   && strstr(got, "{\"setting\":\"unit2.gain\",\"option\":\"rx-gain\",\"value\":\"12\",\"command_line_wins\":true}"), "wins over its line only");
	put_file("rx-gain 5\n");
	start(NULL, NULL);
	ask("{\"op\":\"set\",\"addr\":\"single.gain\",\"value\":8}");
	ask(SAVE);
	check(file_is("rx-gain 8\n"), "the only radio of a program writes lines without a unit");
	put_file("rx-gain 5\nunit 1 rx-gain 2\n");
	check(start(NULL, NULL) > 0 && single.gain == 2, "a line of the first unit is read by the only radio");
	ask("{\"op\":\"set\",\"addr\":\"single.gain\",\"value\":8}");
	ask(SAVE);
	check(file_is("rx-gain 5\nunit 1 rx-gain 8\n") && start(NULL, NULL) > 0 && single.gain == 8, "and is the one it replaces");
	put_file("unit two rx-gain 1\n");
	check(start(NULL, NULL) < 0, "a unit that is not a number is refused");
	put_file("unit 0 rx-gain 1\n");
	check(start(NULL, NULL) < 0, "and unit 0");
	put_file("unit 2\n");
	check(start(NULL, NULL) < 0, "and a unit without an option");
	{
		char *argv[] = { "test", "--config", file, "--antenna", "--ppm", "-G", "1", NULL };

		put_file("keying 1\n");
		start(NULL, NULL);
		check(options_command_line_has(7, argv, "rx-gain") && !options_command_line_has(7, argv, "ppm") && !options_command_line_has(7, argv, "keying"),
		      "an option is found among the arguments, a value that looks like one is not");
	}
	put_file("ppm 2\nkeying 1\nrx-ppm 3\n");
	start(NULL, NULL);

	/* what the reader of the file cannot take is not written */
	for (i = 0; i < 280; i++)
		text[i] = 'x';
	text[0] = text[279] = '"';
	text[280] = '\0';
	set("antenna", text);
	got = ask(SAVE);
	check(strstr(got, "too long for the config file") && file_is("ppm 2\nkeying 1\nrx-ppm 3\n"), "a value too long for a line");
	text[241] = '"';
	text[242] = '\0';
	set("antenna", text);
	ask(SAVE);
	check(start(NULL, NULL) > 0 && strlen(radio.antenna) == 240, "a long value that fits is read back");
	set("antenna", "\"a\\nkeying 0\"");
	check(strstr(ask(SAVE), "a control character in the value") != NULL, "no second line through a value");

	/* an error leaves the file */
	put_file("keying 1\n");
	start(NULL, NULL);
	set("gain", "9");
	snprintf(text, sizeof(text), "%s/sub", dir);
	if (geteuid()) {
		chmod(text, 0500);
		check(strstr(ask(SAVE), "\"ok\":false") && file_is("keying 1\n"), "a directory without write access: refused");
		check(strstr(ask("{\"op\":\"get\",\"addr\":\"config.changed\"}"), "\"value\":0") == NULL, "the change is still to be saved");
		chmod(text, 0700);
	}
	{
		char *argv[] = { "test", "--no-config", NULL };

		options_config_file(2, argv, "", handle_options);
		check(strstr(ask(SAVE), "--no-config") != NULL && file_is("keying 1\n"), "refused with --no-config");
		check(start("--rx-gain", "13") > 0 && radio.keying == 1, "the file is read again");
		radio.keying = 0;
		{
			char *behind[] = { "test", "--rx-gain", "14", "--no-config", NULL };

			options_config_file(4, behind, "", handle_options);
			check(radio.keying == 0 && !options_file(), "--no-config behind another option");
		}
	}

	control_stop();
	options_free();
	unlink(file);
	rmdir(text);
	rmdir(dir);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
