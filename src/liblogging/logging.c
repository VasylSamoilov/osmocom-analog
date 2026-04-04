/* Logging (on segmented part of the window)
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

#include <sys/ioctl.h>
#include <math.h>
#include <errno.h>
#include <string.h>
#include <sys/time.h>
#include <osmocom/core/timer.h>
#include <osmocom/core/utils.h>
#include <osmocom/core/application.h>
#include "logging.h"
#ifdef DLCC_DEFINED
#include <osmocom/cc/misc.h>
#endif

int loglevel = LOGL_INFO;
__thread const char *logging_prefix = "";

static int scroll_window_start = 0;
static int scroll_window_end = 0;
static int scroll_window_height = 0;

void lock_logging(void)
{
	log_tgt_mutex_lock();
}

void unlock_logging(void)
{
	log_tgt_mutex_unlock();
}

void get_win_size(int *w, int *h)
{
	struct winsize win;
	int rc;

	rc = ioctl(0, TIOCGWINSZ, &win);
	if (rc) {
		/* No TTY (e.g. stdin not a terminal): fall back to a default
		 * size. Callers may pass NULL for either dimension, so honour
		 * the same NULL guards as the success path below. */
		if (w)
			*w = 80;
		if (h)
			*h = 25;
		return;
	}

	if (h)
		*h = win.ws_row;
	if (w)
		*w = win.ws_col;
}

void enable_limit_scroll(bool enable)
{
	/* Before the window is set, keep scrolling everything. */
	if (scroll_window_height == 0)
		return;

	/* If window is too small. */
	if (scroll_window_end - scroll_window_start <= 0)
		return;

	if (enable) {
		printf("\0337\033[%d;%dr\0338", scroll_window_start, scroll_window_end);
	} else
		printf("\0337\033[%d;%dr\0338", 1, scroll_window_height);
	fflush(stdout);
}

void logging_limit_scroll_top(int lines)
{
	lock_logging();

	get_win_size(NULL, &scroll_window_height);
	scroll_window_start = lines + 1;
	if (scroll_window_end == 0)
		scroll_window_end = scroll_window_height;

	enable_limit_scroll(true);

	unlock_logging();
}

void logging_limit_scroll_bottom(int lines)
{
	int i;

	lock_logging();

	get_win_size(NULL, &scroll_window_height);
	scroll_window_end = scroll_window_height - lines;
	if (scroll_window_start == 0)
		scroll_window_start = 1;

	/* Make space by adding empty lines. */
	for (i = scroll_window_end; i < scroll_window_height; i++)
		printf("\n");
	/* Go up by number of lines to be in window. */
	printf("\033[%dA", scroll_window_height - scroll_window_end);
	/* Enable window. */
	enable_limit_scroll(true);

	unlock_logging();
}

const char *debug_amplitude(double level)
{
	static char text[42];

	strcpy(text, "                    :                    ");
	if (level > 1.0)
		level = 1.0;
	if (level < -1.0)
		level = -1.0;
	text[20 + (int)(level * 20)] = '*';

	return text;
}

#define level2db(level)         (20 * log10(level))

const char *debug_db(double level_db)
{
	static char text[128];
	int l;

	strcpy(text, ":  .  :  .  :  .  :  .  :  .  :  .  :  .  :  .  |  .  :  .  :  .  :  .  :  .  :  .  :  .  :  .  :");
	if (level_db <= 0.0)
		return text;
	l = (int)round(level2db(level_db));
	if (l > 48)
		return text;
	if (l < -48)
		return text;
	text[l + 48] = '*';

	return text;
}

/* The verbose levels as syslog numbers them (RFC 5424: the higher, the more
 * output) and by name; inside, libosmocore's LOGL_* (the lower, the more).
 * libosmocore has no warning, critical, alert or emergency messages: warning
 * shows the errors, critical and above only the fatal ones. */
static const struct {
	int number;
	const char *name;
	int logl;
} log_levels[] = {
	{ 7, "debug", LOGL_DEBUG },
	{ 6, "info", LOGL_INFO },
	{ 5, "notice", LOGL_NOTICE },
	{ 4, "warning", LOGL_ERROR },
	{ 3, "error", LOGL_ERROR },
	{ 2, "critical", LOGL_FATAL },
	{ 1, "alert", LOGL_FATAL },
	{ 0, "emergency", LOGL_FATAL },
};
#define LOG_LEVELS_NUM ((int)(sizeof(log_levels) / sizeof(log_levels[0])))

/* the syslog number of a libosmocore level (the first, the one with output) */
static int log_level_number(int logl)
{
	int i;

	for (i = 0; i < LOG_LEVELS_NUM; i++) {
		if (log_levels[i].logl == logl)
			return log_levels[i].number;
	}
	return -1;
}

void logging_print_help(void)
{
	printf(" -v --verbose <level> | <level>,<category>[,<category>[,...]] | list\n");
	printf("        Use 'list' to get a list of all levels and categories.\n");
	printf("        Verbose level: a number, the higher the more output (as syslog):\n");
	printf("        7 = debug, 6 = info, 5 = notice, 3 = error, or the name\n");
	printf("        (default = '%d')\n", log_level_number(loglevel));
	printf("        Verbose level+category: level followed by one or more categories\n");
	printf("        -> If no category is specified, all categories are selected\n");
	printf(" -v --verbose time\n");
	printf("        Each line starts with its time: seconds since 1970 (UTC)\n");
	printf(" -v --verbose time-ms\n");
	printf("        The same to the millisecond (for timing analysis)\n");
}

static void (*plain_output)(struct log_target *target, unsigned int level, const char *string);
static int stamp_ms;		/* the time of a line with ms */
static int line_open;		/* the last text given had no line end */

/* A line of the log with its time before it: seconds since 1970 (UTC) */
static void stamped_output(struct log_target *target, unsigned int level, const char *string)
{
	size_t len = strlen(string);
	char text[len + 32];
	struct timeval tv;
	int n = 0;

	if (!line_open) {
		osmo_gettimeofday(&tv, NULL);
		if (stamp_ms)
			n = snprintf(text, 32, "%lld.%03d ", (long long)tv.tv_sec, (int)(tv.tv_usec / 1000));
		else
			n = snprintf(text, 32, "%lld ", (long long)tv.tv_sec);
	}
	memcpy(text + n, string, len + 1);
	line_open = len && string[len - 1] != '\n';
	plain_output(target, level, text);
}

static void stamp_lines(int ms)
{
	stamp_ms = ms;
	if (!plain_output) {
		plain_output = osmo_stderr_target->output;
		osmo_stderr_target->output = stamped_output;
	}
}

static void list_cat(void)
{
	int i;

	printf("Give number or name of debug level (the higher, the more output):\n");
	for (i = 0; i < LOG_LEVELS_NUM; i++)
		printf(" %d = %s%s\n", log_levels[i].number, log_levels[i].name,
		       (log_levels[i].number == 4) ? " (shows the errors)" :
		       (log_levels[i].number <= 2) ? " (shows fatal errors only)" : "");
	printf("\n");

	printf("Give name(s) of debug category:\n");
	for (i = 0; i < (int)log_categories_size; i++) {
		if (!log_categories[i].name)
			continue;
		printf(" ");
		if (log_categories[i].color)
			printf("%s", log_categories[i].color);
		if (log_categories[i].name)
		printf("%s\033[0;39m = %s\n", log_categories[i].name, log_categories[i].description);
	}
	printf("\n");
}

int parse_logging_opt(const char *optarg)
{
	int i;
	char *dup, *dstring, *p;

	if (!strcasecmp(optarg, "list")) {
		list_cat();
		return 1;
	}

	if (!strcasecmp(optarg, "time")) {
		stamp_lines(0);
		return 0;
	}

	if (!strcasecmp(optarg, "time-ms")) {
		stamp_lines(1);
		return 0;
	}

	dup = dstring = strdup(optarg);
	p = strsep(&dstring, ",");
	for (i = 0; i < LOG_LEVELS_NUM; i++) {
		if (!strcasecmp(p, log_levels[i].name))
			break;
		if (p[0] >= '0' && p[0] <= '9' && !p[1] && p[0] - '0' == log_levels[i].number)
			break;
	}
	if (i == LOG_LEVELS_NUM) {
		fprintf(stderr, "Logging level '%s' does not exist (7 = debug .. 0 = emergency, or the name), use '-v list' to show available levels!\n", p);
		free(dup);
		return -EINVAL;
	}
	loglevel = log_levels[i].logl;
	/* Set loglevel and enable all categories, if dstring is not set. Else set loglevel and disable all categories. */
	for (i = 0; i < (int)log_categories_size; i++)
		log_set_category_filter(osmo_stderr_target, i, (!dstring), loglevel);
	/* Enable each given category. */
	while((p = strsep(&dstring, ","))) {
		for (i = 0; i < (int)log_categories_size; i++) {
			if (!log_category_name(i))
				continue;
			if (!strcasecmp(p, log_category_name(i)))
				break;
		}
		if (i == (int)log_categories_size) {
			fprintf(stderr, "Given logging category '%s' unknown, use '-v list' to show available categories!\n", p);
			free(dup);
			return -EINVAL;
		}
		log_set_category_filter(osmo_stderr_target, i, 1, loglevel);
	}

	free(dup);
	return 0;
}

/* Call after configuation above. */
void logging_init(void)
{
	int i;

	struct log_info log_info = {
		.cat = log_categories,
		.num_cat = log_categories_size,
	};

#ifdef DLCC_DEFINED
	osmo_cc_set_log_cat(DLCC);
#endif

	osmo_init_logging2(NULL, &log_info);
	log_set_print_timestamp(osmo_stderr_target, 0);
	log_set_print_level(osmo_stderr_target, 1);
	log_set_print_category_hex(osmo_stderr_target, 0);
	log_set_print_category(osmo_stderr_target, 1);

	/* Set loglevel and enable all categories. */
	for (i = 0; i < (int)log_categories_size; i++)
		log_set_category_filter(osmo_stderr_target, i, 1, loglevel);
}

/* A text in a coloured box on stderr, wrapped at 80 characters */
void warning_box(const char *text, bool red)
{
	const char *color = (red) ? "\033[30;41m" : "\033[30;43m";
	const char *reset = "\033[0;39m";
	const char *p, *q;
	char line[85];

	fprintf(stderr, "%s!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!%s\n", color, reset);
	while (*text) {
		q = 0;
		p = text;
		while (*p) {
			while (*p) {
				if (*p == '\n' || *p == ' ')
					break;
				p++;
			}
			if (p - text > 80)
				break;
			q = p;
			if (*p == '\n') {
				p++;
				break;
			}
			if (*p)
				p++;
		}
		strcpy(line, "!                                                                                  !");
		if (q) {
			memcpy(line + 2, text, q - text);
			if (*q)
				q++;
			text = q;
		} else  {
			memcpy(line + 2, text, 80);
			text += 80;
		}
		fprintf(stderr, "%s%s%s\n", color, line, reset);
	}
	fprintf(stderr, "%s!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!%s\n", color, reset);
}
