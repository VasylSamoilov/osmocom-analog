/* The terminal interface: harmless texts and their width, cells and what is written for a change, keys, columns, and
 * what is known of a program */

#define _GNU_SOURCE
#include <locale.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/keys.h"
#include "../libconsole/layout.h"
#include "../libconsole/screen.h"
#include "../libconsole/text.h"
#include "../osmoconsole/app.h"

static int fails;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/*
 * Texts
 */

static int is_safe(const char *text, const char *expected, int columns)
{
	char out[200];

	text_safe(out, sizeof(out), text);
	if (!strcmp(out, expected) && text_columns(text) == columns)
		return 1;
	printf("      '%s', %d columns, expected '%s', %d\n", out, text_columns(text), expected, columns);
	return 0;
}

/* Every single byte: nothing of 00-1F, 7F and 80-9F may come out as such */
static void test_bytes(void)
{
	char text[2] = "", out[20], expected[20];
	int byte, ok = 1;

	for (byte = 1; byte < 256; byte++) {
		text[0] = (char)byte;
		text_safe(out, sizeof(out), text);
		snprintf(expected, sizeof(expected), (byte < 0x20 || byte == 0x7f) ? "<0x%02X>" : "%c", byte);
		if (byte == '\n')
			strcpy(expected, "\xe2\x90\x8a");
		else if (byte == '\r')
			strcpy(expected, "\xe2\x90\x8d");
		else if (byte >= 0x80)
			strcpy(expected, "\xef\xbf\xbd");
		ok &= !strcmp(out, expected);
	}
	check(ok, "every byte 1..255 alone");
}

static void test_codes(void)
{
	char text[8], expected[20];
	uint32_t code;
	int ok = 1;

	for (code = 0x80; code < 0xa0; code++) {
		text_encode(code, text);
		snprintf(expected, sizeof(expected), "<0x%02X>", (unsigned int)code);
		ok &= is_safe(text, expected, 6);
	}
	check(ok, "every control character of U+0080..U+009F");
	for (ok = 1, code = 0x202a; code <= 0x202e; code++) {
		text_encode(code, text);
		snprintf(expected, sizeof(expected), "<U+%04X>", (unsigned int)code);
		ok &= is_safe(text, expected, 8);
	}
	check(ok && is_safe("a\xe2\x81\xa6" "b", "a<U+2066>b", 10), "characters that change the direction");
}

static void test_texts(void)
{
	char out[6];

	check(is_safe("a\033[2Jb\r\nc", "a<0x1B>[2Jb\xe2\x90\x8d\xe2\x90\x8a" "c", 14), "a control sequence and a line end");
	check(is_safe("\xd0\x9f\xd1\x80\xd0\xb8", "\xd0\x9f\xd1\x80\xd0\xb8", 3), "Cyrillic");
	check(is_safe("\xe6\xbc\xa2" "a", "\xe6\xbc\xa2" "a", 3), "a wide character");
	check(is_safe("e\xcc\x81", "e\xcc\x81", 1), "a character set over another");
	check(is_safe("a\xd0", "a\xef\xbf\xbd", 2), "a character without its second byte");
	check(is_safe("\xe6\xbc", "\xef\xbf\xbd", 1), "a character without its third byte");
	check(is_safe("\xf0\x9f\x98" "A", "\xef\xbf\xbd" "A", 2), "a character without its fourth byte, then a letter");
	check(is_safe("\xc0\xaf", "\xef\xbf\xbd\xef\xbf\xbd", 2), "a form that is longer than needed");
	check(is_safe("\xed\xa0\x80", "\xef\xbf\xbd\xef\xbf\xbd\xef\xbf\xbd", 3), "half of a pair");
	check(is_safe("\xf4\x90\x80\x80", "\xef\xbf\xbd\xef\xbf\xbd\xef\xbf\xbd\xef\xbf\xbd", 4), "a code above U+10FFFF");
	check(text_safe(out, sizeof(out), "ab\033") == 2 && !strcmp(out, "ab"), "no part of a piece when there is no room");
}

static void test_ascii(void)
{
	screen_t screen = { 0 };
	buffer_t out = { 0 };
	size_t i;
	int ok = 1;

	setlocale(LC_CTYPE, "C");
	text_setup();
	check(is_safe("\xd0\x9f\n\xe6\xbc\xa2\x80", "?<0x0A>??", 9), "a terminal with ASCII only");
	screen_resize(&screen, 2, 20);
	screen_line(&screen, 0, 0, 20, 0, LINE_DOUBLE);
	screen_put(&screen, 1, 0, 5, 0, "abc\xd0\x9f\xd0\x9f\xd0\x9f");
	screen_frame(&screen, &out);
	for (i = 0; i < out.len; i++)
		ok &= (unsigned char)out.data[i] < 0x7f;
	check(ok && memmem(out.data, out.len, "====", 4) && memmem(out.data, out.len, "abc?~", 5), "lines and shortened texts in ASCII");
	buffer_free(&out);
	screen_free(&screen);
	setlocale(LC_CTYPE, "C.UTF-8");
	text_setup();
}

/*
 * Screen
 */

/* Whether the next frame writes just this. The buffer is emptied. */
static int writes(screen_t *screen, const char *expected)
{
	buffer_t out = { 0 };
	int ok;

	screen_frame(screen, &out);
	ok = out.len == strlen(expected) && (!out.len || !memcmp(out.data, expected, out.len));
	if (!ok)
		printf("      %zu bytes, expected %zu\n", out.len, strlen(expected));
	buffer_free(&out);
	return ok;
}

static void test_screen(void)
{
	screen_t screen = { .colours = 1 };

	check(screen_resize(&screen, 3, 10) == 0 && writes(&screen, "\033[0m\033[2J\033[?25l"), "a new screen is erased");
	screen_put(&screen, 1, 2, 5, 0, "abc");
	check(writes(&screen, "\033[2;3Habc"), "a text at its place");
	check(writes(&screen, ""), "nothing for a page that is the same");
	screen_clear(&screen);
	screen_put(&screen, 1, 2, 5, 0, "aXc");
	check(writes(&screen, "\033[2;4HX"), "only the letter that differs");
	screen_clear(&screen);
	screen_put(&screen, 1, 2, 5, LOOK_BOLD | LOOK_RED, "a");
	check(writes(&screen, "\033[2;3H\033[0;1;31ma\033[0m  "), "a look, and blanks for what is gone");
	screen_clear(&screen);
	screen_put(&screen, 0, 0, 10, 0, "\xe6\xbc\xa2" "bc");
	screen_put(&screen, 1, 2, 5, LOOK_BOLD | LOOK_RED, "a");
	check(writes(&screen, "\033[1;1H\xe6\xbc\xa2\033[1;3Hbc"), "the place is told again after a wide character");
	screen_put(&screen, 0, 1, 1, 0, "x");
	check(writes(&screen, "\033[1;1H x"), "a letter over the right half of a wide character removes the left one");
	screen_put(&screen, 0, 0, 1, 0, "\xe6\xbc\xa2");
	check(screen.next[0].codes[0] == 0x2026, "a wide character in one column is left out");
	screen_put(&screen, 2, 8, 10, 0, "abcdef");
	check(screen.next[28].codes[0] == 'a' && screen.next[29].codes[0] == 0x2026, "a text at the edge is shortened");
	check(screen_put(&screen, 3, 0, 5, 0, "a") == 0 && screen_put(&screen, -1, 0, 5, 0, "a") == 0 && screen_put(&screen, 0, 10, 5, 0, "a") == 0, "nothing outside of the screen");
	screen_free(&screen);
}

static void test_no_colour(void)
{
	screen_t screen = { 0 };

	screen_resize(&screen, 1, 5);
	writes(&screen, "\033[0m\033[2J\033[?25l");
	screen_put(&screen, 0, 0, 5, LOOK_REVERSE | LOOK_GREEN, "a");
	screen_cursor(&screen, 0, 3);
	check(writes(&screen, "\033[1;1H\033[0;7ma\033[0m\033[1;4H\033[?25h"), "no colour, and a cursor");
	screen_free(&screen);
}

/*
 * Keys
 */

/* The keys of these bytes in letters, given in two parts */
static void read_parts(const char *bytes, size_t len, size_t first, char *out)
{
	static const char names[] = "-cpUDLR<>HETBnebdrqz";
	keys_t keys = { 0 };
	enum key key;
	int part;

	for (part = 0; part < 2; part++) {
		keys_add(&keys, part ? bytes + first : bytes, part ? len - first : first);
		while ((key = keys_next(&keys, 0)) != KEY_NONE) {
			*out++ = names[key];
			if (key == KEY_CHAR || key == KEY_PASTED)
				out = stpcpy(out, keys.text);
		}
	}
	while ((key = keys_next(&keys, 1)) != KEY_NONE)
		*out++ = names[key];
	*out = '\0';
}

static void test_keys(void)
{
	static const char bytes[] = "a\033[A\033OB\033[C\033[D\033[5~\033[6~\033[H\033[4~\t\033[Z\r\x7f\033[3~\x0c\xd0\x9f\033[1;5A\033[99~"
		"\033[200~x\r\ny\nz\r\033[Aq\x03\033[201~\x03\x1a\033";
	static const char expected[] = "caUDRL<>HETBnbdrc\xd0\x9fUpxp\npyp\npzp\npqqze";
	const size_t len = sizeof(bytes) - 1;
	char out[200];
	size_t i;
	int ok = 1;

	for (i = 0; i <= len && ok; i++) {
		read_parts(bytes, len, i, out);
		ok = !strcmp(out, expected);
		if (!ok)
			printf("      divided at %zu: %s\n", i, out);
	}
	check(ok, "all keys and a paste, divided at every byte");
}

static void test_waiting(void)
{
	keys_t keys = { 0 };
	int ok;

	keys_add(&keys, "\033", 1);
	ok = keys_next(&keys, 0) == KEY_NONE && keys_wait(&keys) == KEYS_ESC_MS && keys_next(&keys, 1) == KEY_ESC;
	check(ok && keys_wait(&keys) == -1, "Esc alone is a key after a short time");
	keys_add(&keys, "\xd0", 1);
	check(keys_next(&keys, 0) == KEY_NONE && keys_next(&keys, 1) == KEY_NONE && !keys.len, "half of a character is dropped");
	keys_add(&keys, "\033[200~a", 7);
	ok = keys_next(&keys, 0) == KEY_PASTED && keys_next(&keys, 0) == KEY_NONE && keys_wait(&keys) == KEYS_PASTE_MS;
	keys_next(&keys, 1);
	keys_add(&keys, "b", 1);
	check(ok && keys_next(&keys, 0) == KEY_CHAR, "a paste without an end is over after a time");
}

/*
 * Columns and pages of every size
 */

static int columns_fit(int width)
{
	column_t columns[] = { { .min = 10, .share = 1, .rank = 1 }, { .min = 8, .rank = 3 }, { .min = 12, .share = 3, .rank = 2 }, { .min = 5, .rank = 4 } };
	int i, end = 0, before = 5;

	layout_columns(columns, 4, width);
	for (i = 0; i < 4; i++) {
		if (!columns[i].width)
			continue;
		if (columns[i].at < end || columns[i].at + columns[i].width > width)
			return 0;
		end = columns[i].at + columns[i].width + LAYOUT_GAP;
	}
	/* the order in which they go */
	for (i = 0; i < 4; i++) {
		static const int by_rank[] = { 0, 2, 1, 3 };
		const int shown = columns[by_rank[i]].width > 0;

		if (shown && !before)
			return 0;
		before = shown;
	}
	return width < 1 || columns[0].width > 0;
}

static void test_layout(void)
{
	int width, ok = 1, count, rows, at, top;

	for (width = 0; width <= 200; width++)
		ok &= columns_fit(width);
	check(ok, "columns in every width from 0 to 200");
	for (ok = 1, count = 0; count < 30; count++) {
		for (rows = 1; rows < 20; rows++) {
			for (at = 0; at < count; at++) {
				top = layout_top(at, count, rows);
				ok &= top >= 0 && at >= top && at < top + rows && (top == 0 || top + rows <= count);
			}
		}
	}
	check(ok, "the selected row of a list is always shown");
}

/* A component with a setting, a status and an action, as list tells of it */
#define COMPONENT(path)	"{\"path\":\"" path "\",\"help\":\"Help\",\"settings\":[{\"name\":\"gain\",\"type\":\"double\",\"unit\":\"dB\",\"min\":0,\"max\":60}]," \
	"\"status\":[{\"name\":\"state\",\"type\":\"string\"}],\"actions\":[{\"name\":\"go\",\"args\":[{\"name\":\"to\",\"type\":\"string\"}]}]}"

static void take(model_t *model, const char *line)
{
	doc_t doc = { 0 };

	if (doc_read(&doc, strdup(line)) == 0) {
		if (json_get(doc.nodes, "components"))
			model_take_list(model, doc.nodes, 1);
		else if (json_get(doc.nodes, "events"))
			model_take_history(model, doc.nodes);
		else
			model_take_event(model, doc.nodes);
	}
	doc_free(&doc);
}

static void draw_sizes(app_t *app, const char *what)
{
	buffer_t out = { 0 };
	int rows, cols, ok = 1;

	for (rows = 1; rows <= 60; rows++) {
		for (cols = 1; cols <= 200; cols += (cols < 50) ? 1 : 7) {
			ok &= screen_resize(&app->screen, rows, cols) == 0;
			app_draw(app);
			screen_frame(&app->screen, &out);
			ok &= out.len > 0;
			buffer_free(&out);
		}
	}
	check(ok, what);
}

static void test_pages(void)
{
	static app_t app;
	link_t *link;

	app_init(&app, "/nonexistent");
	draw_sizes(&app, "overview without a program from 1x1 to 60x200");
	links_add_tcp(&app.links, "tcp:127.0.0.1:1");
	link = app.links.list[0];
	link->ready = 1;
	take(&link->model, "{\"components\":[" COMPONENT("a") "," COMPONENT("a/ch0") "," COMPONENT("b/queue") "]}");
	take(&link->model, "{\"event\":\"happened\",\"addr\":\"a.received\",\"number\":1,\"t\":1700000000,\"values\":{\"text\":\"\\u001b[2J\\r\\n\"}}");
	draw_sizes(&app, "overview with a program and an event");
	app_open(&app, link->name);
	draw_sizes(&app, "page of a program");
	app_key(&app, KEY_ENTER, "");
	app_key(&app, KEY_ENTER, "");
	check(app.dialog.kind == DIALOG_EDIT, "Enter at a setting edits it");
	draw_sizes(&app, "a setting that is edited");
	app_key(&app, KEY_ESC, "");
	app_key(&app, KEY_DOWN, "");
	app_key(&app, KEY_DOWN, "");
	app_key(&app, KEY_ENTER, "");
	check(app.dialog.kind == DIALOG_FORM && app.dialog.field_count == 1, "Enter at an action asks for its arguments");
	draw_sizes(&app, "the arguments of an action");
	app_key(&app, KEY_ESC, "");
	app_key(&app, KEY_CHAR, "?");
	draw_sizes(&app, "the help");
	app_key(&app, KEY_ESC, "");
	app_key(&app, KEY_CHAR, ":");
	draw_sizes(&app, "a request that is typed");
	app_free(&app);
}

/* Whether a value of the type time is shown as this */
static int is_moment(const char *value, const char *expected)
{
	doc_t doc = { 0 }, meta = { 0 };
	char text[200] = "";
	words_t words = { text, sizeof(text), 0 };

	doc_read(&doc, strdup(value));
	doc_read(&meta, strdup("{\"type\":\"time\"}"));
	show_value(&words, doc.nodes, meta.nodes);
	doc_free(&doc);
	doc_free(&meta);
	if (strcmp(text, expected))
		printf("      %s: '%s', expected '%s'\n", value, text, expected);
	return !strcmp(text, expected);
}

static void test_moments(void)
{
	check(is_moment("0", "-") && is_moment("null", "-"), "a moment that is not known");
	check(is_moment("1e999", "-") && is_moment("-1e999", "-") && is_moment("1e300", "-") && is_moment("-1e300", "-"), "numbers that are no moment");
}

/* The answer of one program while the page of another one is shown, then the end of the first */
static void test_two_programs(void)
{
	static app_t app;
	link_t *first, *second;
	doc_t answer = { 0 };

	app_init(&app, "/nonexistent");
	links_add_tcp(&app.links, "tcp:127.0.0.1:1");
	links_add_tcp(&app.links, "tcp:127.0.0.1:2");
	first = app.links.list[0];
	second = app.links.list[1];
	app_open(&app, first->name);
	app_asked(&app, FOR_SETTING, "a.gain", 7);
	app_open(&app, second->name);
	doc_read(&answer, strdup("{\"id\":7,\"ok\":true,\"value\":5}"));
	app_told(&app, first, 7, answer.nodes);
	doc_free(&answer);
	check(model_value(&first->model, "a", "gain") && !model_find(&second->model, "a"), "an answer belongs to the program that was asked");
	app_open(&app, first->name);
	app_asked(&app, FOR_SETTING, "a.gain", 8);
	app_open(&app, second->name);
	app_told(&app, first, 0, NULL);
	check(!app_busy(&app) && app.page == PAGE_PROGRAM, "no answer is waited for from a program that has ended");
	app_free(&app);
}

/*
 * What is known of a program
 */

/* The paths in their order */
static int has_paths(const model_t *model, const char *expected)
{
	char paths[200] = "";
	int i;

	for (i = 0; i < model->count; i++) {
		strcat(paths, model->components[i]->path);
		strcat(paths, " ");
	}
	if (strcmp(paths, expected))
		printf("      '%s'\n", paths);
	return !strcmp(paths, expected);
}

static int has_value(const model_t *model, const char *path, const char *name, const char *expected)
{
	const json_node_t *value = model_value(model, path, name);

	return expected ? value && value->text && !strcmp(value->text, expected) : !value;
}

/* The answer to get for a component: its own values are taken, others are left out */
static void test_values(void)
{
	model_t model = { 0 };
	doc_t answer = { 0 };

	take(&model, "{\"components\":[" COMPONENT("a") "," COMPONENT("a/ch0") "," COMPONENT("ab") "]}");
	doc_read(&answer, strdup("{\"id\":1,\"ok\":true,\"values\":{\"a.state\":\"on\",\"a.gain\":2.5,\"a/ch0.state\":\"below\",\"ab.state\":\"beside\"}}"));
	model_take_values(&model, "a", answer.nodes);
	check(has_value(&model, "a", "state", "on") && has_value(&model, "a", "gain", "2.5"), "the values that were asked for");
	check(has_value(&model, "a/ch0", "state", NULL) && has_value(&model, "ab", "state", NULL), "not those of other components");
	model_take_values(&model, "gone", answer.nodes);
	check(model.count == 3, "a component that is not there does not come by its values");
	doc_free(&answer);
	model_free(&model);
}

static void test_model(void)
{
	model_t model = { 0 };

	take(&model, "{\"event\":\"changed\",\"addr\":\"a/ch10.state\",\"value\":\"early\"}");
	check(has_value(&model, "a/ch10", "state", "early"), "a value before the list");
	take(&model, "{\"components\":[" COMPONENT("b") "," COMPONENT("a/ch10") "," COMPONENT("a/ch2") "," COMPONENT("a") "," COMPONENT("a-b") "]}");
	check(has_paths(&model, "a a/ch2 a/ch10 a-b b "), "components sorted, numbers by their value, parts behind their parent");
	check(has_value(&model, "a/ch10", "state", "early"), "the value stays when the list comes");
	take(&model, "{\"event\":\"removed\",\"addr\":\"a\"}");
	check(has_paths(&model, "a-b b "), "a component goes with all below it");
	take(&model, "{\"event\":\"removed\",\"addr\":\"a\"}");
	take(&model, "{\"event\":\"removed\",\"addr\":\"nothing\"}");
	check(has_paths(&model, "a-b b "), "one that is not there goes twice");
	take(&model, "{\"event\":\"added\",\"addr\":\"c/1\",\"values\":{\"state\":\"new\",\"list\":[1,2]}}");
	check(has_paths(&model, "a-b b c/1 ") && has_value(&model, "c/1", "state", "new") && !model_find(&model, "c/1")->about.nodes, "one is added with its values, without a description");
	take(&model, "{\"event\":\"added\",\"addr\":\"c/1\",\"values\":{\"state\":\"again\"}}");
	check(model.count == 3 && has_value(&model, "c/1", "state", "again"), "it is added again with another value");
	take(&model, "{\"event\":\"snapshot\",\"addr\":\"b.state\",\"value\":null}");
	check(model_value(&model, "b", "state") && model_value(&model, "b", "state")->type == JSON_NULL, "a value that is not known");
	take(&model, "{\"components\":[" COMPONENT("c/1") "]}");
	check(has_paths(&model, "c/1 "), "what is not in a new list is gone");
	take(&model, "{\"event\":\"unheard\",\"addr\":\"c/1\"}");
	take(&model, "{\"event\":\"changed\"}");
	take(&model, "[1]");
	check(has_paths(&model, "c/1 "), "messages that are not known change nothing");
	model_free(&model);
}

#define HAPPENED(number, text)	"{\"event\":\"happened\",\"addr\":\"a.received\",\"number\":" number ",\"t\":1700000000.5,\"values\":{\"text\":\"" text "\"}}"

static void test_happenings(void)
{
	model_t model = { 0 };
	char line[300];
	int i;

	take(&model, HAPPENED("5", "five"));
	take(&model, HAPPENED("7", "seven"));
	take(&model, "{\"events\":[" HAPPENED("3", "three") "," HAPPENED("5", "five") "," HAPPENED("6", "six") "]}");
	check(model.event_count == 4 && model.events[0].number == 3 && model.events[2].number == 6 && model_last_event(&model) == 7, "events of the history and new ones, each once and in order");
	take(&model, "{\"event\":\"removed\",\"addr\":\"a\"}");
	check(model.event_count == 4, "events stay when their component goes");
	for (i = 8; i < 8 + 2 * MODEL_EVENTS_MAX; i++) {
		snprintf(line, sizeof(line), HAPPENED("%d", "text"), i);
		take(&model, line);
	}
	check(model.event_count == MODEL_EVENTS_MAX && model_last_event(&model) == (unsigned long)i - 1, "only the newest events are kept");
	model_free(&model);
	check(model.event_bytes == 0, "no memory is counted afterwards");
}

int main(void)
{
	setlocale(LC_CTYPE, "C.UTF-8");
	text_setup();
	test_bytes();
	test_codes();
	test_texts();
	test_ascii();
	test_screen();
	test_no_colour();
	test_keys();
	test_waiting();
	test_layout();
	test_pages();
	test_moments();
	test_two_programs();
	test_values();
	test_model();
	test_happenings();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails ? 1 : 0;
}
