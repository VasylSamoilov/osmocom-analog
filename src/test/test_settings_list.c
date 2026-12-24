/* A list of settings is taken as a whole, or refused when it is too long */

#include <stdio.h>
#include <stddef.h>
#include <string.h>
#include "../libsettings/settings.h"

typedef struct cfg {
	char	name[600];
	int	level;
} cfg_t;

static const setting_t table[] = {
	{ .name = "name", .type = SETTING_STRING, .offset = offsetof(cfg_t, name), .max = 600 },
	{ .name = "level", .type = SETTING_INT, .offset = offsetof(cfg_t, level), .def = 1, .min = 0, .max = 1000 },
	{ .name = NULL }
};

static int fails, notices;

static void notice(const char *text)
{
	notices++;
	printf("      notice: %s\n", text);
}

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* "name=aaa...,level=123" of this length */
static void make_list(char *list, int length)
{
	const char *end = ",level=123";
	int fill = length - (int)strlen("name=") - (int)strlen(end);

	strcpy(list, "name=");
	memset(list + 5, 'a', fill);
	strcpy(list + 5 + fill, end);
}

int main(void)
{
	char list[1024];
	cfg_t cfg;
	int length, rc;

	settings_defaults(table, &cfg);
	make_list(list, 511);
	rc = settings_parse_list(table, &cfg, list, notice);
	check(rc == 0 && cfg.level == 123 && strlen(cfg.name) == 496, "511 characters: every value is taken");

	for (length = 512; length <= 524; length++) {
		settings_defaults(table, &cfg);
		notices = 0;
		make_list(list, length);
		rc = settings_parse_list(table, &cfg, list, notice);
		printf("      %d characters: %d, level %d\n", length, rc, cfg.level);
		check(rc < 0 && notices == 1 && cfg.level == 1 && !cfg.name[0], "a longer list is refused, nothing is set");
	}
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
