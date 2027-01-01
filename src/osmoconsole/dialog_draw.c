/* How dialogs are drawn (app.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/layout.h"
#include "../libconsole/print.h"
#include "../libconsole/text.h"
#include "app.h"

#define BOX_COLS	100		/* the widest box */
#define BOX_ROWS	24		/* the highest box, but for texts */
#define START_NAMES	14		/* columns of the names in the start dialog */
#define WAITING		"Waiting for the answer of the program"

/* The inside of a box */
typedef struct area {
	int	row, col, rows, cols;
} area_t;

static area_t open_box(app_t *app, int rows, const char *title)
{
	screen_t *screen = &app->screen;
	const int box_rows = layout_limit(rows + 2, 3, screen->rows - 2);
	const int box_cols = layout_limit(BOX_COLS, 1, screen->cols - 2);
	const int row = 1 + (screen->rows - 2 - box_rows) / 2, col = (screen->cols - box_cols) / 2;

	draw_box(screen, row, col, box_rows, box_cols, title);
	return (area_t){ row + 1, col + 2, box_rows - 2, box_cols - 4 };
}

static void show_keys(app_t *app, const char *const *keys)
{
	screen_field(&app->screen, app->screen.rows - 1, 0, app->screen.cols, 0, "");
	draw_keys(&app->screen, app->screen.rows - 1, keys);
}

/* A text from this row of the area on. Returns the row behind it */
static int put_text(app_t *app, const area_t *area, int at, int look, const char *text)
{
	if (!text[0] || at >= area->rows)
		return at;
	return at + draw_wrapped(&app->screen, area->row + at, area->col, area->cols, area->rows - at, look, text, 0);
}

/* The error or that it is waited, then what the item is */
static void put_about(app_t *app, const area_t *area, int at, const json_node_t *meta)
{
	char text[TEXT_MAX_BYTES] = "";
	words_t words = { text, sizeof(text), 0 };

	at = put_text(app, area, at, LOOK_BOLD, app->dialog.waiting ? WAITING : "");
	at = put_text(app, area, at, LOOK_RED | LOOK_BOLD, app->dialog.error);
	at = put_text(app, area, at, 0, text_of(meta, "help"));
	show_meta(&words, meta);
	put_text(app, area, at, 0, text);
}

static void draw_edit(app_t *app)
{
	static const char *const keys[] = { "Enter", "set", "Esc", "leave", NULL };
	const dialog_t *dialog = &app->dialog;
	const area_t area = open_box(app, 9, dialog->title);

	screen_put(&app->screen, area.row, area.col, area.cols, 0, "New value:");
	input_draw(&dialog->input, &app->screen, area.row, area.col + 11, area.cols - 11, LOOK_REVERSE, !dialog->waiting);
	put_about(app, &area, (area.rows > 5) ? 2 : 1, dialog->meta.nodes);
	show_keys(app, keys);
}

static void draw_choose(app_t *app)
{
	static const char *const keys[] = { "Up/Dn", "choose", "Enter", "set", "Esc", "leave", NULL };
	dialog_t *dialog = &app->dialog;
	const area_t area = open_box(app, layout_limit(dialog->choice_count + 6, 0, BOX_ROWS), dialog->title);
	const int rows = layout_limit(dialog->choice_count, 1, area.rows - layout_limit(area.rows / 2, 1, 5));
	const int top = layout_top(dialog->choice, dialog->choice_count, rows);
	char text[TEXT_MAX_BYTES];
	int i, chosen;

	dialog->rows = rows;
	for (i = 0; i < rows && top + i < dialog->choice_count; i++) {
		chosen = top + i == dialog->choice;
		snprintf(text, sizeof(text), "%c %s", chosen ? '>' : ' ', dialog_choice_text(dialog->meta.nodes, dialog->choices[top + i]));
		screen_field(&app->screen, area.row + i, area.col, area.cols, chosen ? LOOK_REVERSE : 0, text);
	}
	put_about(app, &area, rows + (area.rows - rows > 4), dialog->meta.nodes);
	show_keys(app, keys);
}

static void draw_menu(app_t *app)
{
	static const char *const keys[] = { "Up/Dn", "choose", "Enter", "its arguments", "Esc", "leave", NULL };
	dialog_t *dialog = &app->dialog;
	const area_t area = open_box(app, layout_limit(dialog->menu_count, 1, BOX_ROWS), dialog->title);
	const int top = layout_top(dialog->choice, dialog->menu_count, area.rows);
	char text[TEXT_MAX_BYTES];
	int i, chosen;

	dialog->rows = area.rows;
	for (i = 0; i < area.rows && top + i < dialog->menu_count; i++) {
		chosen = top + i == dialog->choice;
		snprintf(text, sizeof(text), "%c %s: %.600s", chosen ? '>' : ' ', dialog->menu[top + i], text_of(dialog_find_action(app, dialog->menu[top + i]), "help"));
		screen_field(&app->screen, area.row + i, area.col, area.cols, chosen ? LOOK_REVERSE : 0, text);
	}
	show_keys(app, keys);
}

/* The width of the names of the arguments */
static int name_width(const dialog_t *dialog, int most)
{
	int i, width = 4, one;

	for (i = 0; i < dialog->field_count; i++) {
		one = text_columns(text_of(dialog->fields[i].meta, "name")) + 1;
		if (one > width)
			width = one;
	}
	return layout_limit(width, 1, most);
}

static void draw_field(app_t *app, const area_t *area, int at, int index, int names)
{
	const dialog_t *dialog = &app->dialog;
	const form_field_t *field = &dialog->fields[index];
	const int chosen = index == dialog->field, col = area->col + names + 3, width = area->cols - names - 3;
	char text[TEXT_MAX_BYTES];

	screen_put(&app->screen, area->row + at, area->col, 1, 0, chosen ? ">" : "");
	snprintf(text, sizeof(text), "%s%s", text_of(field->meta, "name"), json_get(field->meta, "required") ? "*" : "");
	screen_put(&app->screen, area->row + at, area->col + 2, names, chosen ? LOOK_BOLD : 0, text);
	if (json_get(field->meta, "choices") || !strcmp(text_of(field->meta, "type"), "bool")) {
		snprintf(text, sizeof(text), "< %s >", dialog_choice_text(field->meta, input_text(&field->input)));
		screen_field(&app->screen, area->row + at, col, width, chosen ? LOOK_REVERSE : 0, text);
	} else {
		input_draw(&field->input, &app->screen, area->row + at, col, width, chosen ? LOOK_REVERSE : 0, chosen && !dialog->waiting);
	}
}

static void draw_form(app_t *app)
{
	static const char *const keys[] = { "Enter", "next, run", "Up/Dn", "argument", "Left/Right", "choose", "Esc", "leave", NULL };
	const dialog_t *dialog = &app->dialog;
	const area_t area = open_box(app, layout_limit(dialog->field_count + 9, 0, BOX_ROWS), dialog->title);
	const int count = dialog->field_count + 1, names = name_width(dialog, area.cols / 2);
	const int rows = layout_limit(count, 1, area.rows - layout_limit(area.rows / 2, 1, 7));
	const int top = layout_top(dialog->field, count, rows), on_button = dialog->field == dialog->field_count;
	int i;

	for (i = 0; i < rows && top + i < count; i++) {
		if (top + i < dialog->field_count)
			draw_field(app, &area, i, top + i, names);
		else
			screen_put(&app->screen, area.row + i, area.col, area.cols, on_button ? LOOK_REVERSE : 0, on_button ? "> [ Run ]" : "  [ Run ]");
	}
	put_about(app, &area, rows + (area.rows - rows > 4), on_button ? dialog->meta.nodes : dialog->fields[dialog->field].meta);
	show_keys(app, keys);
}

/* Draw the lines of the text from dialog->top on, or only count the rows that they need (area->rows 0) */
static int put_lines(app_t *app, const area_t *area)
{
	const char *at = app->dialog.text, *end;
	const int top = app->dialog.top;
	int all = 0, skip, row;
	char *line;

	while (at && *at) {
		end = strchr(at, '\n');
		line = strndup(at, end ? (size_t)(end - at) : strlen(at));
		if (!line)
			break;
		skip = (all < top) ? top - all : 0;
		row = (all > top) ? all - top : 0;
		all += draw_wrapped(&app->screen, area->row + row, area->col, area->cols, layout_limit(area->rows - row, 0, area->rows), 0, line, skip);
		free(line);
		at = end ? end + 1 : NULL;
	}
	return all;
}

static void draw_text(app_t *app)
{
	static const char *const keys[] = { "Up/Dn PgUp/PgDn", "scroll", "Esc", "leave", NULL };
	dialog_t *dialog = &app->dialog;
	const area_t none = { .cols = layout_limit(BOX_COLS, 1, app->screen.cols - 2) - 4 };
	char title[LINK_ADDR_MAX + 40];
	area_t area;

	dialog->lines = put_lines(app, &none);
	dialog->rows = layout_limit(dialog->lines, 1, app->screen.rows - 4);
	dialog->top = layout_limit(dialog->top, 0, dialog->lines - dialog->rows);
	if (dialog->lines > dialog->rows)
		snprintf(title, sizeof(title), "%s (%d-%d of %d)", dialog->title, dialog->top + 1, dialog->top + dialog->rows, dialog->lines);
	else
		snprintf(title, sizeof(title), "%s", dialog->title);
	area = open_box(app, dialog->rows, title);
	put_lines(app, &area);
	show_keys(app, keys);
}

/* A line that is typed in the row of the messages; the message, if there is one, stays above it */
static void draw_line(app_t *app, const char *before, const char *const *keys)
{
	const int row = app->screen.rows - 2, col = text_columns(before) + 1;

	if (app->status[0])
		screen_field(&app->screen, row - 1, 0, app->screen.cols, app->status_look, app->status);
	screen_field(&app->screen, row, 0, app->screen.cols, LOOK_BOLD, before);
	input_draw(&app->dialog.input, &app->screen, row, col, app->screen.cols - col, 0, 1);
	show_keys(app, keys);
}

/* The name of a field of the start dialog, with a mark when it has the keys */
static void start_name(app_t *app, const area_t *area, int at, enum start_field field, const char *name)
{
	const int chosen = app->start.field == field;

	screen_put(&app->screen, area->row + at, area->col, 1, 0, chosen ? ">" : "");
	screen_put(&app->screen, area->row + at, area->col + 2, START_NAMES, chosen ? LOOK_BOLD : 0, name);
}

static void start_source(app_t *app, const area_t *area, int at, enum start_field field, const char *side, const char *key)
{
	source_t *list = calloc(SOURCES_MAX, sizeof(*list));
	char text[200];
	int count;

	if (!list)
		return;
	count = start_sources(&app->start, &app->links, side, list);
	snprintf(text, sizeof(text), "< %s >", list[start_chosen(list, count, key)].label);
	screen_field(&app->screen, area->row + at, area->col + 2 + START_NAMES, area->cols - 2 - START_NAMES, app->start.field == field ? LOOK_REVERSE : 0, text);
	free(list);
}

/* The whole command line as a shell would take it, or why there is none */
static int put_command(app_t *app, const area_t *area, int at)
{
	char text[TEXT_MAX_BYTES * 4] = "", why[TEXT_MAX_BYTES];
	words_t words = { text, sizeof(text), 0 };
	const char *quote;
	args_t args;
	int i;

	if (start_compose(&app->start, &app->links, &args, why, sizeof(why)) < 0) {
		at = put_text(app, area, at, LOOK_DIM, why);
	} else {
		for (i = 0; i < args.count; i++) {
			quote = (!args.list[i][0] || strpbrk(args.list[i], " \t\"")) ? "'" : strchr(args.list[i], '\'') ? "\"" : "";
			words_join(&words, " ", quote);
			words_add(&words, args.list[i]);
			words_add(&words, quote);
		}
		at = put_text(app, area, at, 0, text);
	}
	args_free(&args);
	return at;
}

static void draw_start(app_t *app)
{
	static const char *const keys[] = { "Enter", "start", "Up/Dn", "field", "Left/Right", "choose", "Esc", "leave", NULL };
	const start_t *start = &app->start;
	const area_t area = open_box(app, 14, app->dialog.title);
	const int on_line = start->field == START_LINE, on_button = start->field == START_BUTTON;
	char text[TEXT_MAX_BYTES];
	int at = 5;

	start_name(app, &area, 0, START_LINE, "Command");
	input_draw(&start->line, &app->screen, area.row, area.col + 2 + START_NAMES, area.cols - 2 - START_NAMES, on_line ? LOOK_REVERSE : 0, on_line);
	start_name(app, &area, 1, START_RX, "Receive with");
	start_source(app, &area, 1, START_RX, "rx", start->rx);
	start_name(app, &area, 2, START_TX, "Send with");
	start_source(app, &area, 2, START_TX, "tx", start->tx);
	screen_put(&app->screen, area.row + 3, area.col, area.cols, on_button ? LOOK_REVERSE : 0, on_button ? "> [ Start ]" : "  [ Start ]");
	at = put_text(app, &area, at, LOOK_RED | LOOK_BOLD, app->dialog.error);
	at = put_command(app, &area, at);
	if (start->radios_rc < 0) {
		snprintf(text, sizeof(text), "The radios of osmo-web are not read: %.400s: %s", start->radios_file, strerror(-start->radios_rc));
		put_text(app, &area, at + 1, LOOK_YELLOW, text);
	} else if (!radios_at(&start->radios, 0)) {
		put_text(app, &area, at + 1, LOOK_DIM, "No radio is saved: pick one on the pages of osmo-web, or type the --sdr options.");
	}
	show_keys(app, keys);
}

static void draw_stop(app_t *app)
{
	static const char *const keys[] = { "Enter", "stop it", "Esc", "leave it running", NULL };
	const area_t area = open_box(app, 3, app->dialog.title);

	put_text(app, &area, 0, 0, "Its calls, messages in the queue and transmission end.");
	show_keys(app, keys);
}

void dialog_draw(app_t *app)
{
	static const char *const line_keys[] = { "get, set, do, list, history, hello", "", "Enter", "send", "Esc", "leave", NULL };
	static const char *const filter_keys[] = { "Enter", "keep", "Esc", "show all", NULL };

	switch (app->dialog.kind) {
	case DIALOG_EDIT: draw_edit(app); break;
	case DIALOG_CHOOSE: draw_choose(app); break;
	case DIALOG_FORM: draw_form(app); break;
	case DIALOG_TEXT: draw_text(app); break;
	case DIALOG_LINE: draw_line(app, "Request:", line_keys); break;
	case DIALOG_FILTER: draw_line(app, "Filter:", filter_keys); break;
	case DIALOG_START: draw_start(app); break;
	case DIALOG_STOP: draw_stop(app); break;
	case DIALOG_MENU: draw_menu(app); break;
	case DIALOG_NONE: break;
	}
}
