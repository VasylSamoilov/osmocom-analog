/* liboptions: words of a config file, with quotes, escapes and UTF-8 characters */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <time.h>
#include <math.h>
#include "../liboptions/options.h"
#include "../liblogging/logging.h"

static int fails;
static char got[256];

static int handle_options(int short_option, int argi, char *argv[])
{
	(void)short_option;
	snprintf(got, sizeof(got), "%s", argv[argi]);
	return 1;
}

static void check(const char *line, int rc_expected, const char *expected)
{
	char name[] = "test_options.XXXXXX";
	char *argv[] = { "test", "--config", name, NULL };
	int fd = mkstemp(name);
	int rc, ok;
	FILE *fp;

	if (fd < 0 || !(fp = fdopen(fd, "w"))) {
		perror(name);
		exit(1);
	}
	fprintf(fp, "%s\n", line);
	fclose(fp);
	got[0] = '\0';
	rc = options_config_file(3, argv, "", handle_options);
	unlink(name);
	ok = rc == rc_expected && !strcmp(got, expected);
	if (!ok)
		fails++;
	printf("%s  [%s] -> %d [%s]\n", ok ? "ok  " : "FAIL", line, rc, got);
}

/* the time before a log line: seconds since 1970, with ms or without */
static void check_log_time(const char *option, int ms)
{
	const char *name = "test_options.log";
	char line[512] = "", *end;
	double at;
	FILE *fp;
	int ok;

	ok = parse_logging_opt(option) == 0 && freopen(name, "w", stderr) != NULL;
	LOGP(DOPTIONS, LOGL_ERROR, "a line\n");
	LOGP(DOPTIONS, LOGL_ERROR, "its ");
	LOGPC(DOPTIONS, LOGL_ERROR, "end\n");
	fflush(stderr);
	fp = fopen(name, "r");
	if (!fp || !fgets(line, sizeof(line), fp))
		ok = 0;
	at = strtod(line, &end);
	ok = ok && end > line && *end == ' ' && fabs(at - (double)time(NULL)) < 5.0 && strstr(end, "a line");
	ok = ok && ((ms) ? end - line > 4 && end[-4] == '.' : !memchr(line, '.', end - line));
	ok = ok && fp && fgets(line, sizeof(line), fp) && strtod(line, &end) > 1.0e9 && strstr(end, "its ") && strstr(end, "end");
	if (fp)
		fclose(fp);
	unlink(name);
	if (!ok)
		fails++;
	printf("%s  -v %s: a log line starts with its time, seconds since 1970%s\n", ok ? "ok  " : "FAIL", option, ms ? " to the ms" : "");
}

int main(void)
{
	option_add('n', "name", 1);

	check("name plain", 1, "plain");
	check("  name \t plain \t ", 1, "plain");
	check("name 'two words'", 1, "two words");
	check("name two\\ words", 1, "two words");
	check("name \"K\303\266ln\"", 1, "K\303\266ln");
	check("name K\303\266ln", 1, "K\303\266ln");
	check("name \303\226l", 1, "\303\226l");
	check("name Malm\303\266", 1, "Malm\303\266");
	check("name \320\232\320\270\321\227\320\262", 1, "\320\232\320\270\321\227\320\262");
	check("# \303\226l", 1, "");
	check("\303\226l 1", -22, "");
	check("name two words", -22, "");

	logging_init();
	check_log_time("time", 0);
	check_log_time("time-ms", 1);
	if (parse_logging_opt("date") != -EINVAL || parse_logging_opt("date-ms") != -EINVAL) {
		fails++;
		printf("FAIL  -v date and -v date-ms are no options\n");
	} else
		printf("ok    -v date and -v date-ms are no options\n");

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
