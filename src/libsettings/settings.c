/* Settings tables: the control API pattern (settings.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <math.h>
#include <limits.h>
#include "settings.h"

const setting_t *setting_find(const setting_t *table, const char *name)
{
	for (; table->name; table++)
		if (!strcmp(table->name, name))
			return table;
	return NULL;
}

const char *setting_key(const setting_t *s)
{
	return s->key ? s->key : s->name;
}

const setting_t *setting_find_key(const setting_t *table, const char *key)
{
	for (; table->name; table++)
		if (!strcmp(setting_key(table), key))
			return table;
	return NULL;
}

static void put(const setting_t *s, void *cfg, double v)
{
	char *p = (char *)cfg + s->offset;

	if (s->type == SETTING_DOUBLE)
		*(double *)p = v;
	else
		*(int *)p = (int)v;
}

static double take(const setting_t *s, const void *cfg)
{
	const char *p = (const char *)cfg + s->offset;

	return (s->type == SETTING_DOUBLE) ? *(const double *)p : (double)*(const int *)p;
}

static void put_text(const setting_t *s, void *cfg, const char *text)
{
	snprintf((char *)cfg + s->offset, (size_t)s->max, "%s", text ? text : "");
}

void settings_defaults(const setting_t *table, void *cfg)
{
	for (; table->name; table++) {
		if (table->type == SETTING_STRING)
			put_text(table, cfg, table->def_text);
		else
			put(table, cfg, table->def);
	}
}

static int choices_n(const setting_t *s)
{
	int n = 0;

	while (s->choices && s->choices[n])
		n++;
	return n;
}

static void fmt_value(const setting_t *s, double v, char *buf, size_t len)
{
	switch (s->type) {
	case SETTING_BOOL:
		snprintf(buf, len, "%s", v ? "on" : "off");
		break;
	case SETTING_OCTAL:
		snprintf(buf, len, "%03o", (int)v);
		break;
	case SETTING_ENUM:
		snprintf(buf, len, "%s", ((int)v >= 0 && (int)v < choices_n(s)) ? s->choices[(int)v] : "?");
		break;
	case SETTING_INT:
		snprintf(buf, len, "%d", (int)v);
		break;
	default:
		snprintf(buf, len, "%g", v);
	}
}

int setting_parse(const setting_t *s, void *cfg, const char *text, char *notice, size_t len)
{
	char *end = NULL, a[32], b[32], c[32];
	double v;
	int out;

	if (notice && len)
		notice[0] = '\0';
	if (s->type == SETTING_STRING) {
		/* the whole text fits, or nothing changes */
		if (strlen(text) >= (size_t)s->max) {
			if (notice)
				snprintf(notice, len, "%s: longer than %d characters", s->name, (int)s->max - 1);
			return -ERANGE;
		}
		put_text(s, cfg, text);
		return 0;
	}
	switch (s->type) {
	case SETTING_BOOL:
		if (!strcasecmp(text, "1") || !strcasecmp(text, "on") || !strcasecmp(text, "yes") || !strcasecmp(text, "true"))
			v = 1;
		else if (!strcasecmp(text, "0") || !strcasecmp(text, "off") || !strcasecmp(text, "no") || !strcasecmp(text, "false"))
			v = 0;
		else
			return -EINVAL;
		break;
	case SETTING_ENUM:
		for (out = 0; out < choices_n(s); out++)
			if (!strcasecmp(text, s->choices[out]))
				break;
		if (out == choices_n(s))
			return -EINVAL;
		v = out;
		break;
	case SETTING_OCTAL:
		v = (double)strtol(text, &end, 8);
		break;
	case SETTING_INT:
		v = (double)strtol(text, &end, 10);
		break;
	default:
		v = strtod(text, &end);
	}
	if (end && (end == text || *end || isnan(v)))
		return -EINVAL;
	if (s->type != SETTING_DOUBLE && (v < INT_MIN || v > INT_MAX)) {
		if (notice)
			snprintf(notice, len, "%s: %.50s is too large", s->name, text);
		return -ERANGE;
	}
	out = (s->min != s->max && (v < s->min || v > s->max)) || (s->valid && !s->valid(v));
	if (out) {
		fmt_value(s, v, a, sizeof(a));
		fmt_value(s, s->min, b, sizeof(b));
		fmt_value(s, s->max, c, sizeof(c));
		switch (s->range) {
		case SETTING_REFUSE:
			if (notice)
				snprintf(notice, len, "%s: %s%s is not allowed (%s .. %s%s)", s->name, a, s->unit ? s->unit : "", b, c,
					 s->valid ? ", from its list" : "");
			return -ERANGE;
		case SETTING_CLAMP:
			if (s->min != s->max)
				v = (v < s->min) ? s->min : (v > s->max) ? s->max : v;
			fmt_value(s, v, b, sizeof(b));
			if (notice)
				snprintf(notice, len, "%s: %s%s is out of range, %s%s taken", s->name, a, s->unit ? s->unit : "", b, s->unit ? s->unit : "");
			break;
		case SETTING_WARN:
			if (!notice)
				break;
			if (s->min != s->max && (v < s->min || v > s->max))
				snprintf(notice, len, "%s: %s%s is outside %s .. %s%s, taken as given", s->name, a, s->unit ? s->unit : "", b, c,
					 s->unit ? s->unit : "");
			else
				snprintf(notice, len, "%s: %s%s is not one of the standard values, taken as given", s->name, a, s->unit ? s->unit : "");
			break;
		}
	}
	put(s, cfg, v);
	return 0;
}

int settings_parse_list(const setting_t *table, void *cfg, const char *list, void (*notice)(const char *text))
{
	char buf[512], *tok, *end, note[256];

	if (strlen(list) >= sizeof(buf)) {
		if (notice) {
			snprintf(note, sizeof(note), "the list of settings is longer than %d characters", (int)sizeof(buf) - 1);
			notice(note);
		}
		return -ERANGE;
	}
	strcpy(buf, list);
	for (tok = buf; tok && *tok; tok = end) {
		char *eq = strchr(tok, '=');
		const setting_t *s;
		int rc;

		/* the next name=value: a piece without '=' belongs to this value (a sound card
		 * hw:Loopback,1,0) */
		for (end = strchr(tok, ','); end; end = strchr(end + 1, ',')) {
			char *next = strchr(end + 1, ','), *e2 = strchr(end + 1, '=');

			if (end[1] == '\0' || end[1] == ',' || (e2 && (!next || e2 < next)))
				break;
		}
		if (end)
			*end++ = '\0';
		if (!*tok)
			continue;
		if (!eq || (end && eq >= end)) {
			if (notice) {
				snprintf(note, sizeof(note), "'%.200s': name=value expected", tok);
				notice(note);
			}
			return -EINVAL;
		}
		*eq = '\0';
		s = setting_find_key(table, tok);
		if (!s) {
			if (notice) {
				snprintf(note, sizeof(note), "'%.200s': no such setting", tok);
				notice(note);
			}
			return -EINVAL;
		}
		rc = setting_parse(s, cfg, eq + 1, note, sizeof(note));
		if (rc == -EINVAL && notice) {
			char val[300];

			snprintf(val, sizeof(val), "%s: '%s' is not a value of it", setting_key(s), eq + 1);
			notice(val);
		} else if (note[0] && notice)
			notice(note);
		if (rc < 0)
			return rc;
	}
	return 0;
}

int setting_format(const setting_t *s, const void *cfg, char *buf, size_t len)
{
	if (s->type == SETTING_STRING) {
		snprintf(buf, len, "%s", (const char *)cfg + s->offset);
		return 0;
	}
	fmt_value(s, take(s, cfg), buf, len);
	return 0;
}

void settings_help(const setting_t *table, const char *prefix)
{
	static const char *const apply[] = { "live", "re-init", "at start" };

	for (; table->name; table++) {
		char d[32], lo[32], hi[32];

		if (table->type == SETTING_STRING)
			snprintf(d, sizeof(d), "%s", table->def_text ? table->def_text : "none");
		else
			fmt_value(table, table->def, d, sizeof(d));
		printf("    %s%s", prefix ? prefix : "", setting_key(table));
		if (table->type == SETTING_STRING) {
			printf(" <text>");
		} else if (table->type == SETTING_ENUM) {
			printf(" ");
			for (int i = 0; table->choices[i]; i++)
				printf("%s%s", i ? "|" : "", table->choices[i]);
		} else if (table->min != table->max) {
			fmt_value(table, table->min, lo, sizeof(lo));
			fmt_value(table, table->max, hi, sizeof(hi));
			printf(" %s..%s%s", lo, hi, table->unit ? table->unit : "");
		}
		printf(" (default %s; %s)\n    %s    %s\n", d, apply[table->apply], prefix ? prefix : "", table->help ? table->help : "");
	}
}
