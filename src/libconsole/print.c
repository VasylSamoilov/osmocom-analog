/* The answers and events of a program as text for people (print.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "print.h"

#define MS_PER_S	1000

/* The first element of the list or object that is a member, or NULL */
static const json_node_t *first_of(const json_node_t *object, const char *key)
{
	const json_node_t *n = json_get(object, key);

	return n ? n->child : NULL;
}

const char *text_of(const json_node_t *object, const char *key)
{
	const json_node_t *n = json_get(object, key);

	return (n && n->text) ? n->text : "";
}

int is_to_program(const json_node_t *stream)
{
	return !strcmp(text_of(stream, "direction"), "to_program");
}

const char *moment_text(const char *seconds)
{
	static char text[40];
	char *end;
	double t = strtod(seconds, &end);
	time_t s = (time_t)floor(t);
	struct tm tm;
	size_t n;

	if (end == seconds || *end || !isfinite(t) || !localtime_r(&s, &tm))
		return "-";
	n = strftime(text, sizeof(text), "%Y-%m-%d %H:%M:%S", &tm);
	snprintf(text + n, sizeof(text) - n, ".%03d", (int)((t - floor(t)) * MS_PER_S + 0.5) % MS_PER_S);
	return text;
}

/* A member of an object as text */
static void put_member(const print_t *to, const json_node_t *object, const char *key)
{
	to->text(to->out, text_of(object, key));
}

/* A member with words before it, nothing when it is empty */
static void put_behind(const print_t *to, const char *before, const json_node_t *object, const char *key)
{
	if (!text_of(object, key)[0])
		return;
	fputs(before, to->out);
	put_member(to, object, key);
}

void print_value(const print_t *to, const json_node_t *value)
{
	const json_node_t *n;

	if (value->type == JSON_NULL) {
		fputs("-", to->out);
		return;
	}
	if (value->type != JSON_OBJECT && value->type != JSON_ARRAY) {
		to->text(to->out, value->text);
		return;
	}
	for (n = value->child; n; n = n->next) {
		if (n->key) {
			to->text(to->out, n->key);
			fputs("=", to->out);
		}
		print_value(to, n);
		if (n->next)
			fputs((n->type == JSON_OBJECT) ? "; " : " ", to->out);
	}
}

/* The type, unit, range and so on of an item, in brackets */
static void print_type(const print_t *to, const json_node_t *n, int setting)
{
	const json_node_t *choices = json_get(n, "choices");

	put_behind(to, "  (", n, "type");
	put_behind(to, ", ", n, "unit");
	if (json_get(n, "min")) {
		fputs(", ", to->out);
		put_member(to, n, "min");
		fputs(" .. ", to->out);
		put_member(to, n, "max");
	}
	if (choices) {
		fputs(": ", to->out);
		print_value(to, choices);
	}
	if (json_get(n, "pattern")) {
		fputs(", ", to->out);
		put_member(to, n, "pattern");
	}
	if (json_get(n, "required")) {
		fputs(", required", to->out);
	} else if (setting && json_get(n, "default")) {
		fputs(", default = ", to->out);
		put_member(to, n, "default");
	}
	if (strcmp(text_of(n, "apply"), "live"))
		put_behind(to, ", ", n, "apply");
	if (!strcmp(text_of(n, "ticks"), "true"))
		fputs(", ticks", to->out);
	fputs(")", to->out);
}

static void print_item(const print_t *to, const char *path, const json_node_t *n, int setting)
{
	fputs("  ", to->out);
	to->text(to->out, path);
	if (path[0])
		fputs(".", to->out);
	put_member(to, n, "name");
	if (json_get(n, "type"))
		print_type(to, n, setting);
	fputs("\n", to->out);
}

static void print_help_text(const print_t *to, const json_node_t *n)
{
	if (!text_of(n, "help")[0])
		return;
	put_behind(to, "      ", n, "help");
	fputs("\n", to->out);
}

/* The parts of an action or an event: arguments, results, values */
static void print_parts(const print_t *to, const char *before, const json_node_t *item, const char *key, int setting)
{
	const json_node_t *n;

	for (n = first_of(item, key); n; n = n->next) {
		fputs(before, to->out);
		print_item(to, "", n, setting);
	}
}

static void print_stream(const print_t *to, const char *path, const json_node_t *n)
{
	fputs("  ", to->out);
	to->text(to->out, path);
	fputs(".", to->out);
	put_member(to, n, "name");
	fputs("  (", to->out);
	put_member(to, n, "channels");
	fputs(strcmp(text_of(n, "channels"), "1") ? " channels, " : " channel, ", to->out);
	put_member(to, n, "rate");
	fputs(" per second", to->out);
	put_behind(to, ", ", n, "unit");
	fputs(is_to_program(n) ? ", to the program)\n" : ")\n", to->out);
}

/* One kind of items of a component, with its title */
static void print_section(const print_t *to, const json_node_t *component, const char *kind)
{
	const char *path = text_of(component, "path");
	const json_node_t *n;

	if (json_get(component, kind))
		fprintf(to->out, " %s\n", kind);
	for (n = first_of(component, kind); n; n = n->next) {
		if (!strcmp(kind, "streams"))
			print_stream(to, path, n);
		else
			print_item(to, path, n, !strcmp(kind, "settings"));
		print_help_text(to, n);
		if (!strcmp(kind, "actions")) {
			print_parts(to, "    ", n, "args", 1);
			print_parts(to, "    result", n, "result", 0);
		} else if (!strcmp(kind, "events")) {
			print_parts(to, "    ", n, "values", 0);
		}
	}
}

static void print_list(const print_t *to, const json_node_t *answer)
{
	static const char *const kinds[] = { "settings", "status", "actions", "events", "streams", NULL };
	const json_node_t *c;
	int i;

	for (c = first_of(answer, "components"); c; c = c->next) {
		put_member(to, c, "path");
		put_behind(to, ": ", c, "help");
		fputs("\n", to->out);
		for (i = 0; kinds[i]; i++)
			print_section(to, c, kinds[i]);
	}
}

void print_happened(const print_t *to, const json_node_t *event)
{
	const json_node_t *values = json_get(event, "values");

	fprintf(to->out, "%s  ", moment_text(text_of(event, "t")));
	put_member(to, event, "addr");
	fputs("  ", to->out);
	if (values)
		print_value(to, values);
	fputs("\n", to->out);
}

static void print_hello(const print_t *to, const json_node_t *answer)
{
	const json_node_t *n;

	put_member(to, answer, "program");
	put_behind(to, " ", answer, "version");
	put_behind(to, ", protocol ", answer, "protocol");
	put_behind(to, ", process ", answer, "pid");
	fputs("\nkind ", to->out);
	put_member(to, answer, "kind");
	fputs(", root ", to->out);
	to->text(to->out, text_of(answer, "root")[0] ? text_of(answer, "root") : "none");
	fputs(", has", to->out);
	for (n = first_of(answer, "has"); n; n = n->next) {
		fputs(" ", to->out);
		to->text(to->out, n->text ? n->text : "");
	}
	fputs(first_of(answer, "has") ? "\nlimits" : " none of the shared tables\nlimits", to->out);
	for (n = first_of(answer, "limits"); n; n = n->next) {
		fputs(" ", to->out);
		to->text(to->out, n->key);
		fputs(" ", to->out);
		to->text(to->out, n->text ? n->text : "");
	}
	fputs("\n", to->out);
	for (n = first_of(answer, "components"); n; n = n->next) {
		fputs(" ", to->out);
		to->text(to->out, n->text ? n->text : "");
		fputs("\n", to->out);
	}
}

/* A member with a value of any type, on a line of its own */
static void print_member(const print_t *to, const json_node_t *answer, const char *key)
{
	const json_node_t *value = json_get(answer, key);

	if (!value)
		return;
	print_value(to, value);
	fputs("\n", to->out);
}

int print_answer(const print_t *to, const json_node_t *answer)
{
	const json_node_t *n;

	if (strcmp(text_of(answer, "ok"), "true")) {
		to->text(to->notes, text_of(answer, "error"));
		fputs(": ", to->notes);
		to->text(to->notes, text_of(answer, "reason"));
		fputs("\n", to->notes);
		return 1;
	}
	if (json_get(answer, "program"))
		print_hello(to, answer);
	else
		print_list(to, answer);
	for (n = first_of(answer, "events"); n; n = n->next)
		print_happened(to, n);
	print_member(to, answer, "value");
	for (n = first_of(answer, "values"); n; n = n->next) {
		to->text(to->out, n->key);
		fputs(" = ", to->out);
		print_value(to, n);
		fputs("\n", to->out);
	}
	print_member(to, answer, "result");
	for (n = first_of(answer, "notice"); n; n = n->next) {
		to->text(to->notes, n->text ? n->text : "");
		fputs("\n", to->notes);
	}
	if (!strcmp(text_of(answer, "applied"), "unchanged"))
		fputs("Nothing has changed.\n", to->notes);
	return 0;
}
