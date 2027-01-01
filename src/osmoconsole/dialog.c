/* What lies over a page and has the keys: a value is edited or chosen, a line typed, a text read (app.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/layout.h"
#include "../libconsole/print.h"
#include "app.h"

void dialog_close(app_t *app)
{
	dialog_t *dialog = &app->dialog;

	form_free(dialog);
	input_free(&dialog->input);
	doc_free(&dialog->meta);
	free(dialog->choices);
	free(dialog->menu);
	free(dialog->text);
	memset(dialog, 0, sizeof(*dialog));
}

static dialog_t *open_dialog(app_t *app, enum dialog_kind kind, const char *title)
{
	dialog_close(app);
	app->dialog.kind = kind;
	snprintf(app->dialog.title, sizeof(app->dialog.title), "%s", title);
	return &app->dialog;
}

void dialog_text(app_t *app, const char *title, char *text)
{
	open_dialog(app, DIALOG_TEXT, title)->text = text;
}

void dialog_line(app_t *app)
{
	open_dialog(app, DIALOG_LINE, "");
}

void dialog_filter(app_t *app)
{
	input_set(&open_dialog(app, DIALOG_FILTER, "")->input, input_text(&app->filter));
}

void dialog_start(app_t *app)
{
	open_dialog(app, DIALOG_START, "Start a program");
}

void dialog_stop(app_t *app, const char *title, long pid)
{
	open_dialog(app, DIALOG_STOP, title)->pid = pid;
}

/*
 * Values that are chosen
 */

const char *dialog_choice_text(const json_node_t *meta, const char *choice)
{
	if (!strcmp(text_of(meta, "type"), "bool"))
		return strcmp(choice, "true") ? "no" : "yes";
	return choice[0] ? choice : "(default)";
}

int dialog_choices(dialog_t *dialog, const json_node_t *meta, const char *chosen)
{
	const json_node_t *list = json_get(meta, "choices"), *n;
	const int is_bool = !strcmp(text_of(meta, "type"), "bool");
	int count = 3, i;

	free(dialog->choices);
	dialog->choices = NULL;
	dialog->choice_count = dialog->choice = 0;
	if (!is_bool && !list)
		return 0;
	for (n = list ? list->child : NULL; n; n = n->next)
		count++;
	dialog->choices = calloc((size_t)count, sizeof(*dialog->choices));
	if (!dialog->choices)
		return 0;
	count = 0;
	if (is_bool) {
		dialog->choices[count++] = "false";
		dialog->choices[count++] = "true";
	} else if (strcmp(text_of(meta, "type"), "enum")) {
		/* a text may be empty: the program takes its own choice */
		dialog->choices[count++] = "";
	}
	for (n = list ? list->child : NULL; n && !is_bool; n = n->next) {
		if (n->text)
			dialog->choices[count++] = n->text;
	}
	dialog->choice_count = count;
	for (i = 0; i < count; i++) {
		if (!strcmp(dialog->choices[i], chosen))
			dialog->choice = i;
	}
	return count;
}

void dialog_setting(app_t *app, const char *addr, const json_node_t *meta, const json_node_t *value)
{
	dialog_t *dialog = open_dialog(app, DIALOG_EDIT, addr);
	char text[INPUT_MAX];
	words_t words = { text, sizeof(text), 0 };

	show_plain(&words, value);
	if (doc_copy(&dialog->meta, meta) < 0) {
		dialog_close(app);
		return;
	}
	input_set(&dialog->input, text);
	if (dialog_choices(dialog, dialog->meta.nodes, text))
		dialog->kind = DIALOG_CHOOSE;
}

void dialog_action(app_t *app, const char *addr, const json_node_t *meta)
{
	dialog_t *dialog = open_dialog(app, DIALOG_FORM, addr);

	if (doc_copy(&dialog->meta, meta) < 0 || form_open(dialog) < 0)
		dialog_close(app);
}

/*
 * A menu of actions
 */

void dialog_menu(app_t *app, const char *title, const char *number)
{
	snprintf(open_dialog(app, DIALOG_MENU, title)->number, sizeof(app->dialog.number), "%s", number);
}

void dialog_menu_add(app_t *app, const char *addr)
{
	dialog_t *dialog = &app->dialog;
	void *longer = realloc(dialog->menu, (size_t)(dialog->menu_count + 1) * sizeof(*dialog->menu));

	if (!longer)
		return;
	dialog->menu = longer;
	snprintf(dialog->menu[dialog->menu_count++], sizeof(dialog->menu[0]), "%s", addr);
}

const json_node_t *dialog_find_action(const app_t *app, const char *addr)
{
	const link_t *link = app_link(app);
	char path[LINK_ADDR_MAX];
	size_t len;
	const char *name = path_split(addr, &len);

	if (!link || !name)
		return NULL;
	snprintf(path, sizeof(path), "%.*s", (int)len, addr);
	return component_item(model_find(&link->model, path), "actions", name);
}

/* The values of now for the arguments of the same name, as the name and the note of a phone */
static void fill_values(app_t *app, const char *addr)
{
	const link_t *link = app_link(app);
	const component_t *component;
	const json_node_t *value;
	char path[LINK_ADDR_MAX];
	size_t len;
	int i;

	if (!link || !path_split(addr, &len))
		return;
	snprintf(path, sizeof(path), "%.*s", (int)len, addr);
	component = model_find(&link->model, path);
	for (i = 0; component && i < app->dialog.field_count; i++) {
		value = component_value(component, text_of(app->dialog.fields[i].meta, "name"));
		if (value && value->text)
			input_set(&app->dialog.fields[i].input, value->text);
	}
}

void dialog_menu_run(app_t *app)
{
	dialog_t *dialog = &app->dialog;
	char addr[LINK_ADDR_MAX], number[NAME_MAX_BYTES];
	const json_node_t *action;

	if (!dialog->menu_count) {
		dialog_close(app);
		return;
	}
	snprintf(addr, sizeof(addr), "%s", dialog->menu[dialog->choice]);
	snprintf(number, sizeof(number), "%s", dialog->number);
	action = dialog_find_action(app, addr);
	dialog_close(app);
	if (!action) {
		app_status(app, LOOK_YELLOW, "The program does not have this action now.");
		return;
	}
	dialog_action(app, addr, action);
	fill_values(app, addr);
	if (number[0])
		form_fill(&app->dialog, "to", number);
}

/*
 * Keys
 */

static void menu_key(app_t *app, enum key key)
{
	dialog_t *dialog = &app->dialog;
	const int place = choose_move(key, dialog->choice, dialog->menu_count, dialog->rows);

	if (key == KEY_ENTER)
		dialog_menu_run(app);
	else if (place >= 0)
		dialog->choice = place;
}

/* Send the new value of the setting */
static void send_value(app_t *app, const char *value)
{
	dialog_t *dialog = &app->dialog;
	link_t *link = app_link(app);
	json_out_t out = { 0 };

	if (!link || app_busy(app))
		return;
	json_open(&out, NULL, '{');
	json_string(&out, "op", "set");
	json_string(&out, "addr", dialog->title);
	json_string(&out, "value", value);
	json_close(&out, '}');
	json_newline(&out);
	dialog->error[0] = '\0';
	app_asked(app, FOR_SETTING, dialog->title, link_ask(link, ASK_USER, dialog->title, &out));
	dialog->waiting = app->asked.purpose == FOR_SETTING;
	json_free(&out);
}

static void edit_key(app_t *app, enum key key, const char *text)
{
	dialog_t *dialog = &app->dialog;

	if (key == KEY_ENTER) {
		input_trim(&dialog->input);
		send_value(app, input_text(&dialog->input));
	} else {
		input_key(&dialog->input, key, text);
	}
}

static void choose_key(app_t *app, enum key key)
{
	dialog_t *dialog = &app->dialog;
	const int place = choose_move(key, dialog->choice, dialog->choice_count, dialog->rows);

	if (key == KEY_ENTER)
		send_value(app, dialog->choices[dialog->choice]);
	else if (place >= 0)
		dialog->choice = place;
}

static void text_key(app_t *app, enum key key, const char *text)
{
	dialog_t *dialog = &app->dialog;
	const int last = dialog->lines - dialog->rows;

	if (key == KEY_ENTER || (key == KEY_CHAR && (text[0] == 'q' || text[0] == '?'))) {
		dialog_close(app);
		return;
	}
	switch (key) {
	case KEY_UP: dialog->top--; break;
	case KEY_DOWN: dialog->top++; break;
	case KEY_PAGE_UP: dialog->top -= dialog->rows; break;
	case KEY_PAGE_DOWN: dialog->top += dialog->rows; break;
	case KEY_HOME: dialog->top = 0; break;
	case KEY_END: dialog->top = last; break;
	default: break;
	}
	dialog->top = layout_limit(dialog->top, 0, last);
}

static void line_key(app_t *app, enum key key, const char *text)
{
	dialog_t *dialog = &app->dialog;

	if (key != KEY_ENTER) {
		input_key(&dialog->input, key, text);
		return;
	}
	input_trim(&dialog->input);
	/* after an error the line stays to be corrected */
	if (answer_send_line(app, dialog->input.text ? dialog->input.text : "") == 0)
		dialog_close(app);
}

static void filter_key(app_t *app, enum key key, const char *text)
{
	dialog_t *dialog = &app->dialog;

	if (key == KEY_ENTER) {
		input_trim(&dialog->input);
		input_set(&app->filter, input_text(&dialog->input));
		dialog_close(app);
		return;
	}
	/* the page follows while it is typed */
	if (input_key(&dialog->input, key, text))
		input_set(&app->filter, input_text(&dialog->input));
}

void dialog_key(app_t *app, enum key key, const char *text)
{
	dialog_t *dialog = &app->dialog;

	if (key == KEY_ESC) {
		if (dialog->kind == DIALOG_FILTER)
			input_set(&app->filter, "");
		dialog_close(app);
		return;
	}
	if (dialog->waiting)
		return;
	switch (dialog->kind) {
	case DIALOG_EDIT: edit_key(app, key, text); break;
	case DIALOG_CHOOSE: choose_key(app, key); break;
	case DIALOG_FORM: form_key(app, key, text); break;
	case DIALOG_TEXT: text_key(app, key, text); break;
	case DIALOG_LINE: line_key(app, key, text); break;
	case DIALOG_FILTER: filter_key(app, key, text); break;
	case DIALOG_START: start_key(app, key, text); break;
	case DIALOG_STOP: stop_key(app, key); break;
	case DIALOG_MENU: menu_key(app, key); break;
	case DIALOG_NONE: break;
	}
}
