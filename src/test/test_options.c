/* liboptions: words of a config file, with quotes, escapes and UTF-8 characters */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../liboptions/options.h"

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

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
