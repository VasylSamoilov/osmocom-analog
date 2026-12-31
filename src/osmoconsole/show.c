/* Values of a program in words for people (show.h) */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "../libconsole/print.h"
#include "show.h"

#define HZ_PER_MHZ	1e6
#define UNKNOWN		"-"
#define MOMENT_MAX	1e11		/* the largest time that is shown as a date (s) */
#define DIGITS_MAX	330		/* of the largest number, with those behind the point */

void words_add(words_t *words, const char *text)
{
	const size_t len = strlen(text), room = words->size - words->len - 1;

	memcpy(words->text + words->len, text, (len < room) ? len : room);
	words->len += (len < room) ? len : room;
	words->text[words->len] = '\0';
}

void words_join(words_t *words, const char *separator, const char *text)
{
	if (words->len)
		words_add(words, separator);
	words_add(words, text);
}

/* A number with at most so many digits behind the point, without zeros at its end */
static void add_number(words_t *out, double number, int digits)
{
	char text[DIGITS_MAX];
	size_t len;

	snprintf(text, sizeof(text), "%.*f", digits, number);
	len = strlen(text);
	while (len && text[len - 1] == '0')
		len--;
	if (len && text[len - 1] == '.')
		len--;
	text[len] = '\0';
	words_add(out, text);
}

void show_mhz(words_t *out, double hz)
{
	add_number(out, hz / HZ_PER_MHZ, 6);
	words_add(out, " MHz");
}

/* 1 if a value of the type time is a date, 0 for one that is not known */
static int is_moment(double moment)
{
	return moment != 0.0 && fabs(moment) <= MOMENT_MAX;
}

/* How long ago a moment was, nothing for one that is still to come */
static void add_age(words_t *out, double moment)
{
	static const struct { double below, unit; const char *name; } units[] = {
		{ 90, 1, "s" }, { 90 * 60, 60, "min" }, { 48 * 3600, 3600, "h" }, { INFINITY, 86400, "days" }
	};
	struct timespec now;
	char text[40];
	double age;
	int i = 0;

	clock_gettime(CLOCK_REALTIME, &now);
	age = floor((double)now.tv_sec + (double)now.tv_nsec / 1e9 - moment);
	if (!(age >= 0.0))
		return;
	while (age >= units[i].below)
		i++;
	snprintf(text, sizeof(text), " (%.0f %s ago)", age / units[i].unit, units[i].name);
	words_add(out, text);
}

static void add_time(words_t *out, double moment, const char *format)
{
	const time_t seconds = is_moment(moment) ? (time_t)floor(moment) : 0;
	struct tm tm;
	char text[40];

	if (!is_moment(moment) || !localtime_r(&seconds, &tm)) {
		words_add(out, UNKNOWN);
		return;
	}
	strftime(text, sizeof(text), format, &tm);
	words_add(out, text);
}

void show_moment(words_t *out, double moment)
{
	const time_t then = is_moment(moment) ? (time_t)moment : 0, now = time(NULL);
	struct tm a, b;
	int today = localtime_r(&then, &a) && localtime_r(&now, &b) && a.tm_yday == b.tm_yday && a.tm_year == b.tm_year;

	add_time(out, moment, today ? "%H:%M:%S" : "%m-%d %H:%M");
}

static void add_scalar(words_t *out, const json_node_t *value, const char *unit)
{
	double number;

	if (value->type == JSON_NULL) {
		words_add(out, UNKNOWN);
		return;
	}
	if (value->type == JSON_BOOL) {
		words_add(out, strcmp(value->text, "true") ? "no" : "yes");
		return;
	}
	number = (value->type == JSON_NUMBER) ? strtod(value->text, NULL) : 0.0;
	if (!strcmp(unit, "Hz") && fabs(number) >= HZ_PER_MHZ) {
		show_mhz(out, number);
		return;
	}
	if (value->type == JSON_NUMBER && number != floor(number))
		add_number(out, number, 3);
	else
		words_add(out, value->text);
	if (unit[0]) {
		words_add(out, " ");
		words_add(out, unit);
	}
}

static void add_value(words_t *out, const json_node_t *value, const char *unit)
{
	const json_node_t *n;
	int first = 1;

	if (value->type != JSON_OBJECT && value->type != JSON_ARRAY) {
		add_scalar(out, value, unit);
		return;
	}
	for (n = value->child; n; n = n->next) {
		if (n->key && n->type == JSON_NULL)
			continue;
		if (!first)
			words_add(out, (n->type == JSON_OBJECT) ? "; " : ", ");
		first = 0;
		if (n->key) {
			words_add(out, n->key);
			words_add(out, " ");
		}
		add_value(out, n, unit);
	}
	if (first)
		words_add(out, UNKNOWN);
}

void show_value(words_t *out, const json_node_t *value, const json_node_t *meta)
{
	double moment;

	out->text[out->len] = '\0';
	if (!value) {
		words_add(out, UNKNOWN);
	} else if (!strcmp(text_of(meta, "type"), "time") && value->type == JSON_NUMBER) {
		moment = strtod(value->text, NULL);
		add_time(out, moment, "%Y-%m-%d %H:%M:%S");
		if (is_moment(moment))
			add_age(out, moment);
	} else {
		add_value(out, value, text_of(meta, "unit"));
	}
}

void show_plain(words_t *out, const json_node_t *value)
{
	out->text[out->len] = '\0';
	if (value && value->type != JSON_NULL && value->text)
		words_add(out, value->text);
}

/* A member of meta behind words that tell what it is */
static void add_member(words_t *out, const char *before, const json_node_t *meta, const char *key)
{
	if (!text_of(meta, key)[0])
		return;
	words_join(out, ", ", before);
	words_add(out, text_of(meta, key));
}

void show_meta(words_t *out, const json_node_t *meta)
{
	const json_node_t *choices = json_get(meta, "choices");
	const char *apply = text_of(meta, "apply");

	out->text[out->len] = '\0';
	if (json_get(meta, "required"))
		words_join(out, ", ", "required");
	add_member(out, "", meta, "type");
	add_member(out, "in ", meta, "unit");
	if (json_get(meta, "min")) {
		add_member(out, "", meta, "min");
		words_add(out, " to ");
		words_add(out, text_of(meta, "max"));
	}
	if (json_get(meta, "default"))
		add_member(out, "default ", meta, "default");
	add_member(out, "in the form ", meta, "pattern");
	if (!strcmp(apply, "restart"))
		words_join(out, ", ", "only at the start of the program");
	else if (!strcmp(apply, "reinit"))
		words_join(out, ", ", "with a short gap");
	if (!strcmp(text_of(meta, "ticks"), "true"))
		words_join(out, ", ", "read once a second");
	if (choices) {
		words_join(out, ", ", "one of: ");
		add_value(out, choices, "");
	}
}
