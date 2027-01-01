/* The page of a pager program: the queue, and what was sent and received (app.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/print.h"
#include "app.h"

#define ASKED_ROWS	32		/* messages whose time to wait is asked for in a second */

/* The lists of the page */
enum { LIST_QUEUE, LIST_DONE, LISTS };

/* The parts of the program that the page shows, "": it does not have this one */
typedef struct pager {
	char	sends[LINK_ADDR_MAX];		/* has the action page */
	char	queue[LINK_ADDR_MAX];
	char	receives[LINK_ADDR_MAX];	/* tells the event received */
} pager_t;

/* 1 if it is a pager program */
static int find_pager(const link_t *link, pager_t *pager)
{
	const model_t *model = &link->model;
	/* a radio that was opened only to receive has no part that sends */
	const int can_send = !model_find(model, "sdr/rx") || model_find(model, "sdr/tx");
	const component_t *component;
	int i;

	memset(pager, 0, sizeof(*pager));
	for (i = 0; i < model->count; i++) {
		component = model->components[i];
		if (strchr(component->path, '/') || strlen(component->path) > sizeof(pager->queue) - 20)
			continue;
		if (!pager->receives[0] && component_item(component, "events", "received"))
			snprintf(pager->receives, sizeof(pager->receives), "%s", component->path);
		if (pager->sends[0] || !can_send || !component_item(component, "actions", "page"))
			continue;
		snprintf(pager->queue, sizeof(pager->queue), "%.200s/queue", component->path);
		if (model_find(model, pager->queue))
			snprintf(pager->sends, sizeof(pager->sends), "%s", component->path);
		else
			pager->queue[0] = '\0';
	}
	return pager->sends[0] || pager->receives[0];
}

int pager_is(const link_t *link)
{
	pager_t pager;

	return find_pager(link, &pager);
}

/* 1 if it is the event of this name of a component */
static int is_event(const happening_t *event, const char *path, const char *name)
{
	size_t len;
	const char *has = path_split(event->addr, &len);

	return has && path[0] && !strcmp(has, name) && strlen(path) == len && !strncmp(event->addr, path, len);
}

static int is_done(const happening_t *event, const void *arg)
{
	const pager_t *pager = arg;

	return is_event(event, pager->receives, "received") || is_event(event, pager->queue, "sent");
}

/* A status of a message as it is shown */
static void add_status(words_t *out, const component_t *message, const char *name)
{
	const json_node_t *value = component_value(message, name);

	if (value)
		show_value(out, value, component_item(message, "status", name));
}

/*
 * Draw
 */

/* When a message may be sent: a moment, or the time until then for a system that counts its own time */
static void add_due(words_t *out, const component_t *message)
{
	const json_node_t *due = component_value(message, "due"), *due_at = component_value(message, "due_at");

	if (due && due->text && strtod(due->text, NULL) > 0.0) {
		words_add(out, "in ");
		add_status(out, message, "due");
	} else if (due_at && due_at->type == JSON_NUMBER) {
		show_moment(out, strtod(due_at->text, NULL));
	} else {
		words_add(out, "at once");
	}
}

enum { COL_NUMBER, COL_TO, COL_TYPE, COL_TEXT, COL_STATE, COL_SENT, COL_GIVEN, COL_DUE, QUEUE_COLUMNS };

static void add_cell(words_t *out, const component_t *message, const char *number, int column)
{
	const json_node_t *given = component_value(message, "queued_at"), *repeat = component_value(message, "repeat");
	char all[40] = "";

	switch (column) {
	case COL_NUMBER: words_add(out, number); break;
	case COL_TO: add_status(out, message, "to"); break;
	case COL_TYPE: add_status(out, message, "type"); break;
	case COL_TEXT: add_status(out, message, "text"); break;
	case COL_STATE: add_status(out, message, "state"); break;
	case COL_SENT:
		/* the first transmission and the repeats */
		if (repeat && repeat->text)
			snprintf(all, sizeof(all), " of %ld", atol(repeat->text) + 1);
		add_status(out, message, "sent");
		words_add(out, all);
		break;
	case COL_GIVEN:
		if (given && given->type == JSON_NUMBER)
			show_moment(out, strtod(given->text, NULL));
		break;
	default: add_due(out, message); break;
	}
}

static void draw_queue(app_t *app, const component_t *queue, const list_t *list, const place_t *place)
{
	column_t columns[QUEUE_COLUMNS] = {
		[COL_NUMBER] = { .title = "No.", .min = 5, .rank = 3 },
		[COL_TO] = { .title = "To", .min = 10, .share = 1, .rank = 1 },
		[COL_TYPE] = { .title = "Type", .min = 7, .rank = 7 },
		[COL_TEXT] = { .title = "Text", .min = 12, .share = 8, .rank = 2 },
		[COL_STATE] = { .title = "State", .min = 8, .share = 1, .rank = 4 },
		[COL_SENT] = { .title = "Sent", .min = 7, .rank = 6 },
		[COL_GIVEN] = { .title = "Given", .min = 11, .rank = 8 },
		[COL_DUE] = { .title = "To be sent", .min = 11, .rank = 5 },
	};
	const int active = app->list == LIST_QUEUE, at = list_choose(list, &app->chosen[LIST_QUEUE], 0);
	char title[200] = "Queue: ", cells[QUEUE_COLUMNS][TEXT_MAX_BYTES];
	const char *texts[QUEUE_COLUMNS];
	words_t words = { title, sizeof(title), strlen(title) };
	int i, k, rows, top;

	add_status(&words, queue, "waiting");
	words_add(&words, " waiting, ");
	add_status(&words, queue, "sent_count");
	words_add(&words, " sent");
	rows = list_heads(&app->screen, place, active, title, columns, QUEUE_COLUMNS);
	top = layout_top(at, list->count, rows);
	for (i = 0; i < rows && top + i < list->count; i++) {
		for (k = 0; k < QUEUE_COLUMNS; k++) {
			cells[k][0] = '\0';
			words = (words_t){ cells[k], sizeof(cells[k]), 0 };
			add_cell(&words, list->components[top + i], list->keys[top + i], k);
			texts[k] = cells[k];
		}
		list_row(&app->screen, place, i, columns, QUEUE_COLUMNS, texts, top + i == at, active);
	}
	if (!list->count)
		list_none(&app->screen, place, "No message waits. m sends one.");
	if (active)
		app->page_rows = rows;
}

enum { COL_WHEN, COL_WHAT, COL_CHANNEL, COL_ADDRESS, COL_KIND, COL_MESSAGE, DONE_COLUMNS };

static void draw_done(app_t *app, const list_t *list, const place_t *place)
{
	column_t columns[DONE_COLUMNS] = {
		[COL_WHEN] = { .title = "When", .min = 11, .rank = 3 },
		[COL_WHAT] = { .title = "", .min = 8, .rank = 4 },
		[COL_CHANNEL] = { .title = "Channel", .min = 9, .rank = 6 },
		[COL_ADDRESS] = { .title = "To", .min = 10, .share = 1, .rank = 1 },
		[COL_KIND] = { .title = "Type", .min = 7, .rank = 5 },
		[COL_MESSAGE] = { .title = "Text", .min = 12, .share = 8, .rank = 2 },
	};
	const int active = app->list == LIST_DONE, at = list_choose(list, &app->chosen[LIST_DONE], 1);
	const int rows = list_heads(&app->screen, place, active, "Sent and received, newest first", columns, DONE_COLUMNS);
	const int top = layout_top(at, list->count, rows);
	const json_node_t *values;
	char when[40], text[40];
	const char *texts[DONE_COLUMNS];
	words_t words;
	int i, sent;

	for (i = 0; i < rows && top + i < list->count; i++) {
		values = list->events[top + i]->values.nodes;
		sent = json_get(values, "msg") != NULL;
		words = (words_t){ when, sizeof(when), 0 };
		when[0] = '\0';
		show_moment(&words, list->events[top + i]->time);
		snprintf(text, sizeof(text), "number %.20s", text_of(values, "msg"));
		texts[COL_WHEN] = when;
		texts[COL_WHAT] = sent ? "sent" : "received";
		texts[COL_CHANNEL] = text_of(values, "channel");
		texts[COL_ADDRESS] = text_of(values, "to");
		texts[COL_KIND] = text_of(values, "type");
		texts[COL_MESSAGE] = sent ? text : text_of(values, "text");
		list_row(&app->screen, place, i, columns, DONE_COLUMNS, texts, top + i == at, active);
	}
	if (!list->count)
		list_none(&app->screen, place, "none");
	if (active)
		app->page_rows = rows;
}

void pager_draw(app_t *app, int row, int rows)
{
	static const char *const sender[] = { "m", "send a message", "c", "cancel", "v", "all values", "r", "radio", "Enter", "all of it", "Tab", "list", "Esc", "back", "?", "help", "q", "quit", NULL };
	static const char *const receiver[] = { "v", "all values", "r", "radio", "Enter", "all of it", "Esc", "back", "?", "help", "q", "quit", NULL };
	const link_t *link = app_link(app);
	place_t place = { .row = row, .cols = app->screen.cols };
	pager_t pager;
	list_t list;

	if (!link || !find_pager(link, &pager))
		return;
	draw_keys(&app->screen, app->screen.rows - 1, pager.sends[0] ? sender : receiver);
	if (pager.sends[0]) {
		list_children(&list, &link->model, pager.queue, NULL);
		place.rows = layout_limit(list.count + 3, 3, rows / 2);
		draw_queue(app, model_find(&link->model, pager.queue), &list, &place);
		list_free(&list);
	} else {
		app->list = LIST_DONE;
	}
	place.row += place.rows;
	place.rows = rows - place.rows;
	list_events(&list, &link->model, is_done, &pager);
	draw_done(app, &list, &place);
	list_free(&list);
}

/*
 * Keys
 */

/* Enter: the whole message */
static void show_row(app_t *app, const model_t *model, const list_t *list, int at)
{
	char title[LINK_ADDR_MAX], *text = NULL;
	size_t len;
	FILE *to = open_memstream(&text, &len);

	if (!to)
		return;
	if (list->events) {
		snprintf(title, sizeof(title), "%s", json_get(list->events[at]->values.nodes, "msg") ? "Sent" : "Received");
		list_put_event(to, model, list->events[at]);
	} else {
		snprintf(title, sizeof(title), "Message %s", list->keys[at]);
		list_put_component(to, list->components[at]);
	}
	fclose(to);
	dialog_text(app, title, text);
}

static void send_message(app_t *app, const link_t *link, const pager_t *pager)
{
	const json_node_t *action = component_item(model_find(&link->model, pager->sends), "actions", "page");
	char addr[LINK_ADDR_MAX];

	if (!pager->sends[0] || !action) {
		app_status(app, LOOK_YELLOW, "This program only receives.");
		return;
	}
	snprintf(addr, sizeof(addr), "%.240s.page", pager->sends);
	dialog_action(app, addr, action);
}

static void cancel_message(app_t *app, link_t *link, const component_t *message)
{
	char addr[LINK_ADDR_MAX];

	if (app_busy(app))
		return;
	snprintf(addr, sizeof(addr), "%.240s.cancel", message->path);
	app_asked(app, FOR_ACTION, addr, link_ask_simple(link, ASK_USER, "do", addr));
}

void pager_key(app_t *app, enum key key, const char *text)
{
	link_t *link = app_link(app);
	const int which = app->list;
	pager_t pager;
	list_t list;
	int at;

	if (!link || !find_pager(link, &pager))
		return;
	if (which == LIST_DONE)
		list_events(&list, &link->model, is_done, &pager);
	else
		list_children(&list, &link->model, pager.queue, NULL);
	at = list_choose(&list, &app->chosen[which], which == LIST_DONE);
	if (key == KEY_TAB || key == KEY_BACK_TAB)
		app->list = (which + 1) % LISTS;
	else if (key == KEY_CHAR && text[0] == 'm')
		send_message(app, link, &pager);
	else if (key == KEY_CHAR && text[0] == 'c' && at >= 0 && which == LIST_QUEUE)
		cancel_message(app, link, list.components[at]);
	else if (key == KEY_ENTER && at >= 0)
		show_row(app, &link->model, &list, at);
	else
		list_key(&list, &app->chosen[which], key, app->page_rows);
	list_free(&list);
}

/*
 * What the program is asked for
 */

void pager_wants(const link_t *link, wants_t *wants, double every)
{
	pager_t pager;

	if (find_pager(link, &pager) && pager.queue[0])
		wants_add(wants, every, pager.queue, "");
}

void pager_second(app_t *app, link_t *link)
{
	pager_t pager;
	list_t list;
	int i, top;

	if (!find_pager(link, &pager))
		return;
	list_children(&list, &link->model, pager.queue, NULL);
	/* those around the chosen one are on the screen */
	top = layout_top(list_choose(&list, &app->chosen[LIST_QUEUE], 0), list.count, ASKED_ROWS);
	for (i = top; i < list.count && i < top + ASKED_ROWS; i++) {
		if (component_value(list.components[i], "due"))
			link_ask_simple(link, ASK_VALUES, "get", list.components[i]->path);
	}
	list_free(&list);
}
