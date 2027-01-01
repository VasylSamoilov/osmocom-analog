/* The overview: every running program with its state, channels and counts, and what has happened last */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/layout.h"
#include "../libconsole/print.h"
#include "../libconsole/text.h"
#include "app.h"

#define ALL_EVERY	86400.0		/* of all of a program: events, and what comes and goes, are told at once */
#define VALUE_EVERY	1.0		/* of the values that are shown (s) */

/* What a path is of a program */
enum part { PART_OTHER, PART_CHANNEL, PART_STATION, PART_QUEUE, PART_CALL };

/* 1 if the text is digits only, one at least */
static int is_number(const char *text)
{
	return text[0] && strspn(text, "0123456789") == strlen(text);
}

/* <system>/ch<n>, sdr/rx/ch<n> or sdr/tx/ch<n>, .../queue, .../calls/<n> */
static enum part part_of(const char *path)
{
	const char *last = strrchr(path, '/');
	const size_t before = last ? (size_t)(last - path) : 0;
	static const char calls[] = "/calls";

	if (!last)
		return PART_OTHER;
	last++;
	if (!strcmp(last, "queue"))
		return PART_QUEUE;
	if (!strncmp(last, "ch", 2) && is_number(last + 2)) {
		if (!strncmp(path, "sdr/", 4))
			return (before == 6) ? PART_STATION : PART_OTHER;
		return (strchr(path, '/') == last - 1) ? PART_CHANNEL : PART_OTHER;
	}
	if (is_number(last) && before >= strlen(calls) && !strncmp(path + before - strlen(calls), calls, strlen(calls)))
		return PART_CALL;
	return PART_OTHER;
}

/* The driver, and the sample rate that a program on a running radio is given */
static void wants_add_radio(wants_t *wants, const char *path)
{
	wants_add(wants, VALUE_EVERY, path, "driver");
	wants_add(wants, VALUE_EVERY, path, "stream_rate");
}

void overview_wants(const link_t *link, wants_t *wants)
{
	const char *path;
	int i;

	wants_add(wants, ALL_EVERY, "", "");
	for (i = 0; i < link->model.count; i++) {
		path = link->model.components[i]->path;
		switch (part_of(path)) {
		case PART_CHANNEL:
			wants_add(wants, VALUE_EVERY, path, "state");
			break;
		case PART_STATION:
			wants_add(wants, VALUE_EVERY, path, "freq");
			break;
		case PART_QUEUE:
			wants_add(wants, VALUE_EVERY, path, "waiting");
			wants_add(wants, VALUE_EVERY, path, "sent_count");
			break;
		default:
			if (!strcmp(path, "sdr"))
				wants_add(wants, VALUE_EVERY, path, "state");
			else if (!strcmp(path, "sdr/rx") || !strcmp(path, "sdr/tx"))
				wants_add_radio(wants, path);
			else if (!strcmp(path, "client"))
				wants_add(wants, VALUE_EVERY, path, "socket");
			else if (!strcmp(path, "config"))
				wants_add(wants, VALUE_EVERY, path, "changed");
		}
	}
}

/*
 * The texts of a row
 */

static void add_value(words_t *out, const model_t *model, const char *path, const char *name)
{
	show_value(out, model_value(model, path, name), NULL);
}

static void add_channels(words_t *out, const model_t *model)
{
	const json_node_t *channel;
	const char *path;
	int i;

	for (i = 0; i < model->count; i++) {
		path = model->components[i]->path;
		if (part_of(path) != PART_CHANNEL)
			continue;
		channel = model_value(model, path, "channel");
		words_join(out, ", ", (channel && channel->text) ? channel->text : path);
		words_add(out, " ");
		add_value(out, model, path, "state");
	}
}

static void add_stations(words_t *out, const model_t *model)
{
	const json_node_t *freq;
	const char *path;
	int i;

	for (i = 0; i < model->count; i++) {
		path = model->components[i]->path;
		if (part_of(path) != PART_STATION)
			continue;
		words_join(out, ", ", strncmp(path, "sdr/rx", 6) ? "TX " : "RX ");
		freq = model_value(model, path, "freq");
		if (freq && freq->type == JSON_NUMBER)
			show_mhz(out, strtod(freq->text, NULL));
		else
			words_add(out, "-");
	}
}

static void add_counts(words_t *out, const model_t *model)
{
	const char *path;
	char text[40];
	int i, calls = 0;

	for (i = 0; i < model->count; i++) {
		path = model->components[i]->path;
		calls += part_of(path) == PART_CALL;
		if (part_of(path) != PART_QUEUE)
			continue;
		words_join(out, "; ", "");
		add_value(out, model, path, "waiting");
		words_add(out, " waiting, ");
		add_value(out, model, path, "sent_count");
		words_add(out, " sent");
	}
	if (!calls)
		return;
	snprintf(text, sizeof(text), "%d call%s", calls, (calls == 1) ? "" : "s");
	words_join(out, "; ", text);
}

static void add_drivers(words_t *out, const model_t *model)
{
	const json_node_t *rx = model_value(model, "sdr/rx", "driver"), *tx = model_value(model, "sdr/tx", "driver");

	if (rx && rx->text)
		words_add(out, rx->text);
	if (tx && tx->text && (!rx || !rx->text || strcmp(rx->text, tx->text)))
		words_join(out, ", ", tx->text);
}

enum { COL_PROGRAM, COL_VERSION, COL_PROCESS, COL_STARTED, COL_RADIO, COL_DRIVER, COL_CHANNELS, COL_STATIONS, COL_COUNTS, COL_UNSAVED, COLUMNS };

static const column_t table[COLUMNS] = {
	[COL_PROGRAM] = { .title = "Program", .min = 12, .share = 1, .rank = 1 },
	[COL_VERSION] = { .title = "Version", .min = 9, .share = 1, .rank = 9 },
	[COL_PROCESS] = { .title = "Process", .min = 7, .rank = 10 },
	[COL_STARTED] = { .title = "Started", .min = 11, .rank = 7 },
	[COL_RADIO] = { .title = "Radio", .min = 8, .rank = 2 },
	[COL_DRIVER] = { .title = "Driver", .min = 7, .rank = 8 },
	[COL_CHANNELS] = { .title = "Channels", .min = 14, .share = 3, .rank = 3 },
	[COL_STATIONS] = { .title = "Stations", .min = 14, .share = 3, .rank = 6 },
	[COL_COUNTS] = { .title = "Counts", .min = 18, .share = 2, .rank = 4 },
	[COL_UNSAVED] = { .title = "Unsaved", .min = 7, .rank = 5 },
};

static void add_cell(words_t *out, const link_t *link, int column)
{
	const model_t *model = &link->model;
	const json_node_t *started;

	switch (column) {
	case COL_PROGRAM: words_add(out, link->name); break;
	case COL_VERSION: words_add(out, text_of(link->hello.nodes, "version")); break;
	case COL_PROCESS: words_add(out, text_of(link->hello.nodes, "pid")); break;
	case COL_STARTED:
		started = model_value(model, "program", "started_at");
		if (started && started->type == JSON_NUMBER)
			show_moment(out, strtod(started->text, NULL));
		break;
	case COL_RADIO: add_value(out, model, "sdr", "state"); break;
	case COL_DRIVER: add_drivers(out, model); break;
	case COL_CHANNELS: add_channels(out, model); break;
	case COL_STATIONS: add_stations(out, model); break;
	case COL_COUNTS: add_counts(out, model); break;
	default: add_value(out, model, "config", "changed"); break;
	}
	if (!out->len)
		words_add(out, "-");
}

static int look_of(const link_t *link, int column)
{
	const json_node_t *value = NULL;

	if (column == COL_RADIO)
		value = model_value(&link->model, "sdr", "state");
	else if (column == COL_UNSAVED)
		value = model_value(&link->model, "config", "changed");
	if (!value || !value->text)
		return 0;
	if (column == COL_UNSAVED)
		return strcmp(value->text, "0") ? LOOK_YELLOW : 0;
	return !strcmp(value->text, "running") ? LOOK_GREEN : !strcmp(value->text, "failed") ? LOOK_RED : 0;
}

static void draw_program(app_t *app, int row, const link_t *link, const column_t *columns, int chosen)
{
	const int cols = app->screen.cols;
	char text[TEXT_MAX_BYTES];
	int i;

	if (chosen)
		screen_field(&app->screen, row, 0, cols, LOOK_REVERSE, ">");
	if (!link->ready || link->late) {
		snprintf(text, sizeof(text), "%s  %s", link->name, link->ready ? "does not answer" : link->reason[0] ? link->reason : "connecting");
		screen_put(&app->screen, row, 2, cols - 2, chosen ? LOOK_REVERSE : LOOK_RED, text);
		return;
	}
	for (i = 0; i < COLUMNS; i++) {
		words_t words = { text, sizeof(text), 0 };

		text[0] = '\0';
		add_cell(&words, link, i);
		screen_put(&app->screen, row, 2 + columns[i].at, columns[i].width, chosen ? LOOK_REVERSE : look_of(link, i), text);
	}
}

/* The programs in so many rows, the first two are the title and the names of the columns */
static void draw_programs(app_t *app, int row, int rows)
{
	column_t columns[COLUMNS];
	const char **names = calloc((size_t)app->links.count + 1, sizeof(*names));
	int i, chosen, top;

	for (i = 0; names && i < app->links.count; i++)
		names[i] = app->links.list[i]->name;
	chosen = names ? choose_place(names, app->links.count, app->program, sizeof(app->program), &app->program_at) : -1;
	free(names);
	draw_title(&app->screen, row, 0, app->screen.cols, 1, "Programs");
	memcpy(columns, table, sizeof(columns));
	layout_columns(columns, COLUMNS, app->screen.cols - 3);
	for (i = 0; i < COLUMNS; i++)
		screen_put(&app->screen, row + 1, 2 + columns[i].at, columns[i].width, LOOK_DIM, columns[i].title);
	app->page_rows = rows - 2;
	top = layout_top(chosen, app->links.count, rows - 2);
	for (i = 0; i < rows - 2 && top + i < app->links.count; i++)
		draw_program(app, row + 2 + i, app->links.list[top + i], columns, top + i == chosen);
}

/*
 * Events
 */

/* One line for an event: when, which program, what, its values */
static void draw_event(app_t *app, int row, const link_t *link, const happening_t *event)
{
	column_t columns[] = {
		{ .min = 11, .rank = 3 }, { .min = 12, .rank = 4 }, { .min = 18, .share = 1, .rank = 2 }, { .min = 14, .share = 7, .rank = 1 }
	};
	const int count = sizeof(columns) / sizeof(columns[0]);
	char when[40] = "", values[TEXT_MAX_BYTES] = "";
	words_t words = { when, sizeof(when), 0 };
	const char *texts[] = { when, link->name, event->addr, values };
	int i;

	show_moment(&words, event->time);
	words = (words_t){ values, sizeof(values), 0 };
	list_add_event(&words, &link->model, event);
	layout_columns(columns, count, app->screen.cols - 3);
	for (i = 0; i < count; i++)
		screen_put(&app->screen, row, 2 + columns[i].at, columns[i].width, 0, texts[i]);
}

/* The last events of all programs, the newest in the last row that is used: the lists are followed from their ends */
static void draw_events(app_t *app, int row, int rows)
{
	const links_t *links = &app->links;
	int *left = calloc((size_t)links->count + 1, sizeof(*left));
	int i, all = 0, newest;
	const model_t *model;

	for (i = 0; left && i < links->count; i++) {
		left[i] = links->list[i]->model.event_count;
		all += left[i];
	}
	if (all > rows)
		all = rows;
	while (all-- > 0) {
		newest = -1;
		for (i = 0; i < links->count; i++) {
			model = &links->list[i]->model;
			if (left[i] && (newest < 0 || model->events[left[i] - 1].time > links->list[newest]->model.events[left[newest] - 1].time))
				newest = i;
		}
		left[newest]--;
		draw_event(app, row + all, links->list[newest], &links->list[newest]->model.events[left[newest]]);
	}
	free(left);
}

void overview_draw(app_t *app, int row, int rows)
{
	static const char *const keys[] = { "Up/Dn", "program", "Enter", "open", "n", "start", "X", "stop", "0-9", "page", "?", "help", "q", "quit", NULL };
	const int programs = layout_limit(app->links.count + 2, 3, rows - rows / 3 - 1);
	char text[TEXT_MAX_BYTES];

	draw_programs(app, row, programs);
	if (!app->links.count) {
		snprintf(text, sizeof(text), "No program runs with a socket in %s", app->links.dir);
		screen_put(&app->screen, row + 2, 2, app->screen.cols - 2, 0, text);
	}
	draw_title(&app->screen, row + programs, 0, app->screen.cols, 0, "Events of all programs, newest last");
	draw_events(app, row + programs + 1, rows - programs - 1);
	draw_keys(&app->screen, app->screen.rows - 1, keys);
}

void overview_key(app_t *app, enum key key, const char *text)
{
	const link_t *link = app_link(app);
	int place;

	(void)text;
	if (key == KEY_ENTER && link && link->ready)
		app_open(app, link->name);
	place = choose_move(key, app->program_at, app->links.count, app->page_rows);
	if (place < 0 || !app->links.count)
		return;
	app->program_at = place;
	if (strcmp(app->program, app->links.list[place]->name)) {
		snprintf(app->program, sizeof(app->program), "%s", app->links.list[place]->name);
		app->path[0] = app->row[0] = '\0';
		app->path_at = app->row_at = 0;
		input_set(&app->filter, "");
	}
}

void overview_second(app_t *app)
{
	link_t *link;
	component_t *component;
	char path[LINK_ADDR_MAX];
	size_t len;
	int i, k;

	for (i = 0; i < app->links.count; i++) {
		link = app->links.list[i];
		for (k = link->model.event_count - 1; link->ready && k >= 0 && k >= link->model.event_count - app->screen.rows && link->question_count < ASKED_MAX; k--) {
			if (!path_split(link->model.events[k].addr, &len) || len >= sizeof(path))
				continue;
			snprintf(path, sizeof(path), "%.*s", (int)len, link->model.events[k].addr);
			component = model_find(&link->model, path);
			if (!component || component->about.nodes || component->asked)
				continue;
			component->asked = 1;
			link_ask_simple(link, ASK_DESCRIPTION, "list", path);
		}
	}
}
