/* The page of the radio of a program: both directions, its clock and its channels (app.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/print.h"
#include "app.h"

#define COLS_TWO	110		/* from this width on both directions stand side by side */
#define LIST_LEAST	3		/* rows of a list: title, names of the columns, one row */

enum { LIST_RECEIVE, LIST_SEND, LIST_CLOCK, LIST_CHANNELS, LISTS };

/* A row of the first three lists: a setting or a status with what the device makes of it */
typedef struct line {
	const char	*label;
	const char	*path, *name;
	const char	*used;		/* the value in use, NULL: there is none besides */
	const char	*low, *high;	/* the limits of the device */
} line_t;

#define DIRECTION(side) \
	{ "Driver", "sdr/" side, "driver", NULL, NULL, NULL }, \
	{ "Gain", "sdr/" side, "gain", "gain_used", "gain_min", "gain_max" }, \
	{ "Antenna", "sdr/" side, "antenna", "antenna_used", NULL, NULL }, \
	{ "Analog bandwidth", "sdr/" side, "bandwidth", "bandwidth_used", NULL, NULL }, \
	{ "Correction", "sdr/" side, "ppm", NULL, NULL, NULL }, \
	{ "Stored correction", "sdr/" side "/calibration", "ppm", "used", NULL, NULL }, \
	{ "Measured", "sdr/" side "/calibration", "measured_at", NULL, NULL, NULL }, \
	{ "Centre", "sdr/" side, "centre", NULL, NULL, NULL }, \
	{ "Sample rate", "sdr/" side, "stream_rate", NULL, NULL, NULL }, \
	{ "Peak level", "sdr/" side "/level", "peak", NULL, NULL, NULL }, \
	{ "Mean level", "sdr/" side "/level", "rms", NULL, NULL, NULL }

#define RECORD(side) \
	{ "Record to file", "sdr/" side "/record", "file", "state", NULL, NULL }, \
	{ "Recorded", "sdr/" side "/record", "seconds", NULL, NULL, NULL }

static const line_t receive_lines[] = {
	DIRECTION("rx"),
	{ "Noise", "sdr/rx/level", "noise", NULL, NULL, NULL },
	{ "Level is", "sdr/rx/level", "quality", NULL, NULL, NULL },
	{ "Overflows", "sdr/rx", "overflows", NULL, NULL, NULL },
	{ "Samples dropped", "sdr/rx", "dropped", NULL, NULL, NULL },
	RECORD("rx"),
	{ NULL, NULL, NULL, NULL, NULL, NULL }
};

static const line_t send_lines[] = {
	DIRECTION("tx"),
	{ "Underflows", "sdr/tx", "underflows", NULL, NULL, NULL },
	{ "Packets lost", "sdr/tx", "seq_errors", NULL, NULL, NULL },
	{ "Packets too late", "sdr/tx", "time_errors", NULL, NULL, NULL },
	{ "Samples missing", "sdr/tx", "missing", NULL, NULL, NULL },
	RECORD("tx"),
	{ NULL, NULL, NULL, NULL, NULL, NULL }
};

static const line_t clock_lines[] = {
	{ "Radio", "sdr", "state", NULL, NULL, NULL },
	{ "TX time stamps", "sdr", "timestamps_used", NULL, NULL, NULL },
	{ "Clock source", "sdr/clock", "clock_source", NULL, NULL, NULL },
	{ "Time source", "sdr/clock", "time_source", NULL, NULL, NULL },
	{ "Reference", "sdr/clock", "reference", NULL, NULL, NULL },
	{ "GPS", "sdr/clock", "gps", NULL, NULL, NULL },
	{ "Temperature", "sdr/clock", "temperature", NULL, NULL, NULL },
	{ "Clock against UTC", "sdr/clock/drift", "utc_ppm", NULL, NULL, NULL },
	{ "Uncertain by", "sdr/clock/drift", "utc_bound", NULL, NULL, NULL },
	{ "Clock of the PC", "sdr/clock/drift", "ntp", NULL, NULL, NULL },
	{ "Carrier trim", "sdr/clock/drift", "trim", "trim_ppm", NULL, NULL },
	{ "DC of the receiver", "sdr/bias", "calibrate", NULL, NULL, NULL },
	{ NULL, NULL, NULL, NULL, NULL, NULL }
};

static const line_t *const all_lines[LIST_CHANNELS] = { receive_lines, send_lines, clock_lines };
static const char *const titles[LISTS] = { "Receive", "Send", "Clock", "Channels" };

int radio_is(const link_t *link)
{
	return model_find(&link->model, "sdr/rx") || model_find(&link->model, "sdr/tx");
}

/* The setting, the action or the status that a row shows, *kind: which of them. NULL: this radio does not have it */
static const json_node_t *line_item(const model_t *model, const line_t *line, const char **kind)
{
	static const char *const kinds[] = { "settings", "actions", "status" };
	const component_t *component = model_find(model, line->path);
	const json_node_t *item = NULL;
	int i;

	for (i = 0; i < 3 && !item; i++) {
		item = component_item(component, kinds[i], line->name);
		*kind = kinds[i];
	}
	return item;
}

/* 1 if it can be changed while the program runs */
static int is_live(const json_node_t *item, const char *kind)
{
	return !strcmp(kind, "actions") || (!strcmp(kind, "settings") && strcmp(text_of(item, "apply"), "restart"));
}

/* The rows that this radio has: those without a value are left out, but for what can be changed.
 * The name of a row is its key. */
static void open_list(list_t *list, const model_t *model, int which, const line_t **rows, int size)
{
	const line_t *line;
	const json_node_t *item, *value;
	const char *kind;

	memset(list, 0, sizeof(*list));
	list->keys = calloc((size_t)size, sizeof(*list->keys));
	for (line = all_lines[which]; list->keys && line->label && list->count < size; line++) {
		item = line_item(model, line, &kind);
		value = model_value(model, line->path, line->name);
		if (!item || (!is_live(item, kind) && (!value || value->type == JSON_NULL)))
			continue;
		snprintf(list->keys[list->count], LIST_KEY, "%s", line->label);
		rows[list->count++] = line;
	}
}

#define LINES_MAX	(sizeof(receive_lines) / sizeof(receive_lines[0]))

/* The channels of both directions */
static void open_channels(list_t *list, const model_t *model)
{
	const char *path;
	int i;

	memset(list, 0, sizeof(*list));
	list->components = calloc((size_t)model->count + 1, sizeof(*list->components));
	list->keys = calloc((size_t)model->count + 1, sizeof(*list->keys));
	for (i = 0; list->components && list->keys && i < model->count; i++) {
		path = model->components[i]->path;
		if ((strncmp(path, "sdr/rx/ch", 9) && strncmp(path, "sdr/tx/ch", 9)) || !path[9] || strspn(path + 9, "0123456789") != strlen(path + 9))
			continue;
		snprintf(list->keys[list->count], LIST_KEY, "%s", path + 4);
		list->components[list->count++] = model->components[i];
	}
}

/*
 * Draw
 */

static void add_known(words_t *out, const model_t *model, const char *path, const char *kind, const char *name)
{
	const json_node_t *value = model_value(model, path, name);

	if (value && value->type != JSON_NULL && !(value->type == JSON_STRING && !value->text[0]))
		show_value(out, value, component_item(model_find(model, path), kind, name));
	else
		words_add(out, "-");
}

/* What stands beside a value: what the device uses, its limits */
static void add_beside(words_t *out, const model_t *model, const line_t *line, const json_node_t *item, const char *kind)
{
	const json_node_t *used = line->used ? model_value(model, line->path, line->used) : NULL;

	if (!strcmp(kind, "actions")) {
		words_add(out, text_of(item, "help"));
		return;
	}
	if (used && used->type == JSON_BOOL) {
		words_add(out, strcmp(used->text, "true") ? "not in use" : "in use");
	} else if (used && used->type != JSON_NULL) {
		words_add(out, "now ");
		add_known(out, model, line->path, "status", line->used);
	}
	if (line->low && model_value(model, line->path, line->low)) {
		words_join(out, ", ", "");
		add_known(out, model, line->path, "status", line->low);
		words_add(out, " to ");
		add_known(out, model, line->path, "status", line->high);
	}
}

/* A level that is too high, samples that are lost, a clock without its reference */
static int look_of(const line_t *line, const json_node_t *value)
{
	static const char *const counters[] = { "overflows", "dropped", "underflows", "seq_errors", "time_errors", "missing" };
	size_t i;

	if (!value || !value->text)
		return 0;
	for (i = 0; i < sizeof(counters) / sizeof(counters[0]); i++) {
		if (!strcmp(line->name, counters[i]))
			return strcmp(value->text, "0") ? LOOK_YELLOW : 0;
	}
	if (!strcmp(value->text, "clipping") || !strcmp(value->text, "saturated") || !strcmp(value->text, "unlocked") || !strcmp(value->text, "failed"))
		return LOOK_RED;
	return (!strcmp(value->text, "good") || !strcmp(value->text, "locked") || !strcmp(value->text, "running")) ? LOOK_GREEN : 0;
}

static void draw_lines(app_t *app, const model_t *model, int which, const place_t *place)
{
	column_t columns[] = { { .title = "", .min = 18, .rank = 2 }, { .title = "", .min = 14, .share = 1, .rank = 1 }, { .title = "", .min = 16, .share = 2, .rank = 3 } };
	const line_t *rows[LINES_MAX];
	const json_node_t *item;
	const char *kind;
	const int active = app->list == which;
	char value[TEXT_MAX_BYTES], beside[TEXT_MAX_BYTES];
	words_t words;
	list_t list;
	int i, at, top, room, look, row;

	open_list(&list, model, which, rows, LINES_MAX);
	at = list_choose(&list, &app->chosen[which], 0);
	draw_title(&app->screen, place->row, place->col, place->cols, active, titles[which]);
	layout_columns(columns, 3, place->cols - 3);
	room = layout_limit(place->rows - 1, 0, place->rows);
	top = layout_top(at, list.count, room);
	for (i = 0; i < room && top + i < list.count; i++) {
		item = line_item(model, rows[top + i], &kind);
		value[0] = beside[0] = '\0';
		words = (words_t){ value, sizeof(value), 0 };
		if (strcmp(kind, "actions"))
			add_known(&words, model, rows[top + i]->path, kind, rows[top + i]->name);
		else
			words_add(&words, "[ measure ]");
		words = (words_t){ beside, sizeof(beside), 0 };
		add_beside(&words, model, rows[top + i], item, kind);
		look = (top + i == at) ? (active ? LOOK_REVERSE : LOOK_BOLD) : 0;
		row = place->row + 1 + i;
		screen_field(&app->screen, row, place->col, place->cols, look, (top + i == at) ? ">" : "");
		screen_put(&app->screen, row, place->col + 2 + columns[0].at, columns[0].width, look, list.keys[top + i]);
		screen_put(&app->screen, row, place->col + 2 + columns[1].at, columns[1].width,
			look ? look : look_of(rows[top + i], model_value(model, rows[top + i]->path, rows[top + i]->name)), value);
		screen_put(&app->screen, row, place->col + 2 + columns[2].at, columns[2].width, look ? look : LOOK_DIM, beside);
	}
	if (!list.count)
		screen_put(&app->screen, place->row + 1, place->col + 2, place->cols - 2, 0, "not with this radio");
	if (active)
		app->page_rows = room;
	list_free(&list);
}

enum { COL_CHANNEL, COL_FREQ, COL_LEVEL, COL_OFFSET, COL_DEVIATION, COL_CARRIER, COLUMNS };

static void draw_channels(app_t *app, const model_t *model, const place_t *place)
{
	static const char *const names[COLUMNS] = { NULL, "freq", "level", "offset", "deviation", "on" };
	column_t columns[COLUMNS] = {
		{ .title = "Channel", .min = 8, .rank = 1 }, { .title = "Frequency", .min = 14, .share = 1, .rank = 2 }, { .title = "Level", .min = 12, .rank = 3 },
		{ .title = "Offset", .min = 10, .rank = 4 }, { .title = "Deviation", .min = 10, .rank = 6 }, { .title = "Carrier on", .min = 10, .rank = 5 }
	};
	const int active = app->list == LIST_CHANNELS;
	char cells[COLUMNS][80];
	const char *texts[COLUMNS];
	words_t words;
	list_t list;
	int i, k, at, top, rows;

	open_channels(&list, model);
	at = list_choose(&list, &app->chosen[LIST_CHANNELS], 0);
	rows = list_heads(&app->screen, place, active, titles[LIST_CHANNELS], columns, COLUMNS);
	top = layout_top(at, list.count, rows);
	for (i = 0; i < rows && top + i < list.count; i++) {
		for (k = 0; k < COLUMNS; k++) {
			cells[k][0] = '\0';
			words = (words_t){ cells[k], sizeof(cells[k]), 0 };
			if (k == COL_CHANNEL)
				words_add(&words, list.keys[top + i]);
			else if (component_item(list.components[top + i], "status", names[k]))
				add_known(&words, model, list.components[top + i]->path, "status", names[k]);
			texts[k] = cells[k];
		}
		list_row(&app->screen, place, i, columns, COLUMNS, texts, top + i == at, active);
	}
	if (!list.count)
		list_none(&app->screen, place, "none");
	if (active)
		app->page_rows = rows;
	list_free(&list);
}

static void draw_list(app_t *app, const model_t *model, int which, const place_t *place)
{
	if (which == LIST_CHANNELS)
		draw_channels(app, model, place);
	else
		draw_lines(app, model, which, place);
}

/* 1 if the radio has this direction; the clock and the channels are always shown */
static int is_shown(const model_t *model, int which)
{
	return (which == LIST_RECEIVE) ? model_find(model, "sdr/rx") != NULL : (which == LIST_SEND) ? model_find(model, "sdr/tx") != NULL : 1;
}

/* The rows that a list needs with its title */
static int rows_needed(const model_t *model, int which)
{
	const line_t *rows[LINES_MAX];
	list_t list;
	int count;

	if (which == LIST_CHANNELS)
		open_channels(&list, model);
	else
		open_list(&list, model, which, rows, LINES_MAX);
	count = list.count + 1 + (which == LIST_CHANNELS);
	list_free(&list);
	return count;
}

/* Two lists side by side */
static void draw_pair(app_t *app, const model_t *model, int left, int right, place_t place)
{
	const int cols = place.cols;

	place.cols = cols / 2;
	draw_list(app, model, left, &place);
	place.col = place.cols + 1;
	place.cols = cols - place.col;
	draw_list(app, model, right, &place);
}

void radio_draw(app_t *app, int row, int rows)
{
	static const char *const keys[] = { "Enter", "change", "Tab", "list", "r", "back", "l", "listen", "v", "all values", ":", "request", "S", "save", "Esc", "back", "?", "help", "q", "quit", NULL };
	const link_t *link = app_link(app);
	place_t place = { row, 0, rows, app->screen.cols };
	const model_t *model;
	int upper, need;

	if (!link)
		return;
	model = &link->model;
	draw_keys(&app->screen, app->screen.rows - 1, keys);
	while (!is_shown(model, app->list))
		app->list++;
	if (place.cols < COLS_TWO || !is_shown(model, LIST_RECEIVE) || !is_shown(model, LIST_SEND)) {
		/* the list with the keys, and below it the channels when there is room */
		need = rows_needed(model, LIST_CHANNELS) + 1;
		if (app->list != LIST_CHANNELS && rows >= rows_needed(model, app->list) + LIST_LEAST) {
			place.rows = layout_limit(rows - need, rows_needed(model, app->list), rows - LIST_LEAST);
			draw_list(app, model, app->list, &place);
			place.row += place.rows;
			place.rows = rows - place.rows;
			draw_list(app, model, LIST_CHANNELS, &place);
		} else {
			draw_list(app, model, app->list, &place);
		}
		return;
	}
	need = rows_needed(model, LIST_RECEIVE) > rows_needed(model, LIST_SEND) ? rows_needed(model, LIST_RECEIVE) : rows_needed(model, LIST_SEND);
	upper = layout_limit(need, LIST_LEAST, rows * 2 / 3);
	place.rows = upper;
	draw_pair(app, model, LIST_RECEIVE, LIST_SEND, place);
	place.row += upper;
	place.rows = rows - upper;
	draw_pair(app, model, LIST_CLOCK, LIST_CHANNELS, place);
}

/*
 * Keys
 */

/* Enter: change a setting, run an action */
static void use_line(app_t *app, const model_t *model, const line_t *line)
{
	const char *kind;
	const json_node_t *item = line_item(model, line, &kind);
	const json_node_t *use = component_item(model_find(model, line->path), "actions", "use");
	char addr[LINK_ADDR_MAX];

	if (!item)
		return;
	if (use && !strcmp(line->name, "ppm")) {
		/* the stored correction is taken by an action */
		snprintf(addr, sizeof(addr), "%s.use", line->path);
		dialog_action(app, addr, use);
		return;
	}
	snprintf(addr, sizeof(addr), "%s.%s", line->path, line->name);
	if (!is_live(item, kind))
		app_status(app, LOOK_YELLOW, strcmp(kind, "settings") ? "This is told by the radio and cannot be changed." : "Read only: this setting counts only at the start of the program.");
	else if (!strcmp(kind, "actions"))
		dialog_action(app, addr, item);
	else
		dialog_setting(app, addr, item, model_value(model, line->path, line->name));
}

/* The receiver of a channel has its sound, else the channel itself */
static const component_t *find_heard(const model_t *model, const component_t *channel)
{
	char path[LINK_ADDR_MAX];
	const component_t *receiver;

	snprintf(path, sizeof(path), "%.240s/receiver", channel->path);
	receiver = model_find(model, path);
	return receiver ? receiver : channel;
}

void radio_key(app_t *app, enum key key, const char *text)
{
	const link_t *link = app_link(app);
	const int which = app->list, back = key == KEY_BACK_TAB;
	const line_t *rows[LINES_MAX];
	const model_t *model;
	list_t list;
	int at;

	if (!link)
		return;
	model = &link->model;
	if (key == KEY_TAB || back) {
		do {
			app->list = (app->list + (back ? LISTS - 1 : 1)) % LISTS;
		} while (!is_shown(model, app->list));
		return;
	}
	if (which == LIST_CHANNELS)
		open_channels(&list, model);
	else
		open_list(&list, model, which, rows, LINES_MAX);
	at = list_choose(&list, &app->chosen[which], 0);
	if (key == KEY_CHAR && text[0] == 'l')
		hear_toggle(app, (which == LIST_CHANNELS && at >= 0) ? find_heard(model, list.components[at]) : NULL, 0);
	else if (key == KEY_ENTER && at >= 0 && which != LIST_CHANNELS)
		use_line(app, model, rows[at]);
	else
		list_key(&list, &app->chosen[which], key, app->page_rows);
	list_free(&list);
}

void radio_wants(wants_t *wants, double every)
{
	wants_add(wants, every, "sdr", "");
}

void radio_second(link_t *link)
{
	/* the time of a recording counts */
	if (model_find(&link->model, "sdr/rx/record"))
		link_ask_simple(link, ASK_VALUES, "get", "sdr/rx/record");
	if (model_find(&link->model, "sdr/tx/record"))
		link_ask_simple(link, ASK_VALUES, "get", "sdr/tx/record");
}
