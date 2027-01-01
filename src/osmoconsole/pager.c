/* The page of a pager program: the queue, and what was sent and received (app.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/layout.h"
#include "../libconsole/print.h"
#include "app.h"

#define ASKED_ROWS	32		/* messages whose time to wait is asked for in a second */

/* The parts of the program that the page shows, "": it does not have this one */
typedef struct pager {
	char	sends[LINK_ADDR_MAX];		/* has the action page */
	char	queue[LINK_ADDR_MAX];
	char	receives[LINK_ADDR_MAX];	/* tells the event received */
} pager_t;

/* The item with this name of one kind of a component, or NULL */
static const json_node_t *find_item(const component_t *component, const char *kind, const char *name)
{
	const json_node_t *n = component_items(component, kind);

	while (n && strcmp(text_of(n, "name"), name))
		n = n->next;
	return n;
}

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
		if (!pager->receives[0] && find_item(component, "events", "received"))
			snprintf(pager->receives, sizeof(pager->receives), "%s", component->path);
		if (pager->sends[0] || !can_send || !find_item(component, "actions", "page"))
			continue;
		snprintf(pager->queue, sizeof(pager->queue), "%.200s/queue", component->path);
		if (model_find(model, pager->queue))
			snprintf(pager->sends, sizeof(pager->sends), "%s", component->path);
		else
			pager->queue[0] = '\0';
	}
	return pager->sends[0] || pager->receives[0];
}

int pager_shown(const app_t *app)
{
	const link_t *link = app_link(app);
	pager_t pager;

	return app->page == PAGE_PROGRAM && !app->all_values && link && link->ready && find_pager(link, &pager);
}

int pager_is(const link_t *link)
{
	pager_t pager;

	return find_pager(link, &pager);
}

/*
 * The two lists
 */

/* The messages in the queue, or the events of sent and received ones, the newest first */
typedef struct list {
	const component_t	**messages;
	const happening_t	**events;
	char			(*keys)[24];	/* a number for each, by which it is chosen */
	int			count;
} list_t;

static void free_list(list_t *list)
{
	free(list->messages);
	free(list->events);
	free(list->keys);
}

static void list_queue(const link_t *link, const pager_t *pager, list_t *list)
{
	const model_t *model = &link->model;
	const size_t len = strlen(pager->queue);
	const char *path;
	int i;

	memset(list, 0, sizeof(*list));
	list->messages = calloc((size_t)model->count + 1, sizeof(*list->messages));
	list->keys = calloc((size_t)model->count + 1, sizeof(*list->keys));
	for (i = 0; len && list->messages && list->keys && i < model->count; i++) {
		path = model->components[i]->path;
		if (strncmp(path, pager->queue, len) || path[len] != '/' || strchr(path + len + 1, '/'))
			continue;
		snprintf(list->keys[list->count], sizeof(list->keys[0]), "%s", path + len + 1);
		list->messages[list->count++] = model->components[i];
	}
}

/* 1 if it is the event of this name of a component */
static int is_event(const happening_t *event, const char *path, const char *name)
{
	size_t len;
	const char *has = path_split(event->addr, &len);

	return has && path[0] && !strcmp(has, name) && strlen(path) == len && !strncmp(event->addr, path, len);
}

static void list_events(const link_t *link, const pager_t *pager, list_t *list)
{
	const model_t *model = &link->model;
	const happening_t *event;
	int i;

	memset(list, 0, sizeof(*list));
	list->events = calloc((size_t)model->event_count + 1, sizeof(*list->events));
	list->keys = calloc((size_t)model->event_count + 1, sizeof(*list->keys));
	for (i = model->event_count - 1; list->events && list->keys && i >= 0; i--) {
		event = &model->events[i];
		if (!is_event(event, pager->receives, "received") && !is_event(event, pager->queue, "sent"))
			continue;
		snprintf(list->keys[list->count], sizeof(list->keys[0]), "%lu", event->number);
		list->events[list->count++] = event;
	}
}

/* The place of the chosen row of a list, -1: it is empty */
static int choose_row(app_t *app, int lower, const list_t *list)
{
	const char **names = calloc((size_t)list->count + 1, sizeof(*names));
	int i, at;

	if (!names)
		return -1;
	for (i = 0; i < list->count; i++)
		names[i] = list->keys[i];
	/* at the top of the lower list the newest one stays chosen */
	if (lower && !app->pager_at[1])
		app->pager_row[1][0] = '\0';
	at = choose_place(names, list->count, app->pager_row[lower], sizeof(app->pager_row[lower]), &app->pager_at[lower]);
	free(names);
	return at;
}

/*
 * Draw
 */

static void draw_row(app_t *app, int row, const column_t *columns, int count, const char *const *texts, int chosen, int active)
{
	const int look = (chosen && active) ? LOOK_REVERSE : chosen ? LOOK_BOLD : 0;
	int i;

	screen_field(&app->screen, row, 0, app->screen.cols, look, chosen ? ">" : "");
	for (i = 0; i < count; i++)
		screen_put(&app->screen, row, 2 + columns[i].at, columns[i].width, look, texts[i]);
}

static void draw_heads(app_t *app, int row, column_t *columns, int count)
{
	int i;

	layout_columns(columns, count, app->screen.cols - 3);
	for (i = 0; i < count; i++)
		screen_put(&app->screen, row, 2 + columns[i].at, columns[i].width, LOOK_DIM, columns[i].title);
}

/* A status of a message as it is shown */
static void add_status(words_t *out, const component_t *message, const char *name)
{
	const json_node_t *value = component_value(message, name);

	if (value)
		show_value(out, value, find_item(message, "status", name));
}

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

static void draw_message(app_t *app, int row, const column_t *columns, const component_t *message, const char *number, int chosen, int active)
{
	static const char *const names[QUEUE_COLUMNS] = { [COL_TO] = "to", [COL_TYPE] = "type", [COL_TEXT] = "text", [COL_STATE] = "state" };
	char cells[QUEUE_COLUMNS][TEXT_MAX_BYTES];
	const char *texts[QUEUE_COLUMNS];
	const json_node_t *given = component_value(message, "queued_at"), *repeat = component_value(message, "repeat");
	words_t words;
	int i;

	for (i = 0; i < QUEUE_COLUMNS; i++) {
		cells[i][0] = '\0';
		texts[i] = cells[i];
		words = (words_t){ cells[i], sizeof(cells[i]), 0 };
		if (i == COL_NUMBER) {
			words_add(&words, number);
		} else if (i == COL_SENT) {
			/* the first transmission and the repeats */
			add_status(&words, message, "sent");
			words_add(&words, " of ");
			if (repeat && repeat->text)
				snprintf(cells[i] + words.len, sizeof(cells[i]) - words.len, "%ld", atol(repeat->text) + 1);
		} else if (i == COL_GIVEN) {
			if (given && given->type == JSON_NUMBER)
				show_moment(&words, strtod(given->text, NULL));
		} else if (i == COL_DUE) {
			add_due(&words, message);
		} else {
			add_status(&words, message, names[i]);
		}
	}
	draw_row(app, row, columns, QUEUE_COLUMNS, texts, chosen, active);
}

static void draw_queue(app_t *app, const link_t *link, const pager_t *pager, const list_t *list, int row, int rows)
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
	const int active = app->panel == PANEL_COMPONENTS, at = choose_row(app, 0, list), top = layout_top(at, list->count, rows - 2);
	const component_t *queue = model_find(&link->model, pager->queue);
	char title[200] = "Queue: ";
	words_t words = { title, sizeof(title), strlen(title) };
	int i;

	add_status(&words, queue, "waiting");
	words_add(&words, " waiting, ");
	add_status(&words, queue, "sent_count");
	words_add(&words, " sent");
	draw_title(&app->screen, row, 0, app->screen.cols, active, title);
	draw_heads(app, row + 1, columns, QUEUE_COLUMNS);
	for (i = 0; i < rows - 2 && top + i < list->count; i++)
		draw_message(app, row + 2 + i, columns, list->messages[top + i], list->keys[top + i], top + i == at, active);
	if (!list->count)
		screen_put(&app->screen, row + 2, 2, app->screen.cols - 2, 0, "No message waits. m sends one.");
	if (active)
		app->page_rows = rows - 2;
}

enum { COL_WHEN, COL_WHAT, COL_CHANNEL, COL_ADDRESS, COL_KIND, COL_MESSAGE, EVENT_COLUMNS };

static void draw_events(app_t *app, const list_t *list, int row, int rows)
{
	column_t columns[EVENT_COLUMNS] = {
		[COL_WHEN] = { .title = "When", .min = 11, .rank = 3 },
		[COL_WHAT] = { .title = "", .min = 8, .rank = 4 },
		[COL_CHANNEL] = { .title = "Channel", .min = 9, .rank = 6 },
		[COL_ADDRESS] = { .title = "To", .min = 10, .share = 1, .rank = 1 },
		[COL_KIND] = { .title = "Type", .min = 7, .rank = 5 },
		[COL_MESSAGE] = { .title = "Text", .min = 12, .share = 8, .rank = 2 },
	};
	const int active = app->panel == PANEL_VALUES, at = choose_row(app, 1, list), top = layout_top(at, list->count, rows - 2);
	const json_node_t *values;
	char when[40], text[40];
	const char *texts[EVENT_COLUMNS];
	words_t words;
	int i, sent;

	draw_title(&app->screen, row, 0, app->screen.cols, active, "Sent and received, newest first");
	draw_heads(app, row + 1, columns, EVENT_COLUMNS);
	for (i = 0; i < rows - 2 && top + i < list->count; i++) {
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
		draw_row(app, row + 2 + i, columns, EVENT_COLUMNS, texts, top + i == at, active);
	}
	if (!list->count)
		screen_put(&app->screen, row + 2, 2, app->screen.cols - 2, 0, "none");
	if (active)
		app->page_rows = rows - 2;
}

void pager_draw(app_t *app, int row, int rows)
{
	static const char *const sender[] = { "m", "send a message", "c", "cancel", "v", "all values", "Enter", "all of it", "Tab", "list", "Esc", "back", "?", "help", "q", "quit", NULL };
	static const char *const receiver[] = { "v", "all values", "Enter", "all of it", "Esc", "back", "?", "help", "q", "quit", NULL };
	const link_t *link = app_link(app);
	pager_t pager;
	list_t queue, events;
	int upper = 0;

	if (!link || !find_pager(link, &pager))
		return;
	draw_keys(&app->screen, app->screen.rows - 1, pager.sends[0] ? sender : receiver);
	list_queue(link, &pager, &queue);
	list_events(link, &pager, &events);
	if (pager.sends[0]) {
		upper = layout_limit(queue.count + 3, 3, rows / 2);
		draw_queue(app, link, &pager, &queue, row, upper);
	} else {
		app->panel = PANEL_VALUES;
	}
	draw_events(app, &events, row + upper, rows - upper);
	free_list(&queue);
	free_list(&events);
}

/*
 * Keys
 */

/* A line "<name>: <value>"; item tells of the value, NULL: nothing does */
static void put_value(FILE *to, const char *name, const json_node_t *value, const json_node_t *item)
{
	char text[TEXT_MAX_BYTES * 16] = "";
	words_t words = { text, sizeof(text), 0 };

	if (value)
		show_value(&words, value, item);
	answer_put(to, name);
	fputs(": ", to);
	answer_put(to, text);
	fputc('\n', to);
}

/* Enter: the whole message */
static void show_row(app_t *app, const list_t *list, int at, int lower)
{
	char title[LINK_ADDR_MAX], *text = NULL;
	const component_t *message;
	const json_node_t *n;
	size_t len;
	FILE *to = open_memstream(&text, &len);
	int i;

	if (!to)
		return;
	if (lower) {
		snprintf(title, sizeof(title), "%s", json_get(list->events[at]->values.nodes, "msg") ? "Sent" : "Received");
		for (n = list->events[at]->values.nodes ? list->events[at]->values.nodes->child : NULL; n; n = n->next)
			put_value(to, n->key, n, NULL);
	} else {
		snprintf(title, sizeof(title), "Message %s", list->keys[at]);
		message = list->messages[at];
		for (i = 0; i < message->count; i++)
			put_value(to, message->values[i].name, message->values[i].doc.nodes, find_item(message, "status", message->values[i].name));
	}
	fclose(to);
	dialog_text(app, title, text);
}

static void send_message(app_t *app, const link_t *link, const pager_t *pager)
{
	const json_node_t *action = find_item(model_find(&link->model, pager->sends), "actions", "page");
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
	const int lower = app->panel == PANEL_VALUES;
	pager_t pager;
	list_t list;
	int at, place;

	if (!link || !find_pager(link, &pager))
		return;
	if (key == KEY_ESC)
		app->page = PAGE_OVERVIEW;
	else if (key == KEY_TAB || key == KEY_BACK_TAB)
		app->panel = lower ? PANEL_COMPONENTS : PANEL_VALUES;
	else if (key == KEY_CHAR && text[0] == 'm')
		send_message(app, link, &pager);
	else if (key == KEY_CHAR && text[0] == ':')
		dialog_line(app);
	if (lower)
		list_events(link, &pager, &list);
	else
		list_queue(link, &pager, &list);
	at = choose_row(app, lower, &list);
	place = choose_move(key, app->pager_at[lower], list.count, app->page_rows);
	if (at >= 0 && key == KEY_ENTER) {
		show_row(app, &list, at, lower);
	} else if (at >= 0 && !lower && key == KEY_CHAR && text[0] == 'c') {
		cancel_message(app, link, list.messages[at]);
	} else if (at >= 0 && place >= 0) {
		app->pager_at[lower] = place;
		snprintf(app->pager_row[lower], sizeof(app->pager_row[lower]), "%s", list.keys[place]);
	}
	free_list(&list);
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

void pager_second(app_t *app)
{
	link_t *link = app_link(app);
	pager_t pager;
	list_t list;
	int i, at;

	if (!link || !find_pager(link, &pager))
		return;
	list_queue(link, &pager, &list);
	/* those around the chosen one are on the screen */
	at = choose_row(app, 0, &list);
	for (i = layout_top(at, list.count, ASKED_ROWS); i < list.count && i < layout_top(at, list.count, ASKED_ROWS) + ASKED_ROWS; i++) {
		if (component_value(list.messages[i], "due"))
			link_ask_simple(link, ASK_VALUES, "get", list.messages[i]->path);
	}
	free_list(&list);
}
