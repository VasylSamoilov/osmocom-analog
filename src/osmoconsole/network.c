/* The page of a phone network: channels, phones, calls, short messages that wait, and what has happened (app.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "../libconsole/print.h"
#include "app.h"

#define COLS_TWO	130		/* from this width on the lists stand in two columns */
#define LIST_LEAST	3		/* rows of a list: title, names of the columns, one row */
#define CELLS_MAX	8		/* columns of a list */

enum { LIST_CHANNELS, LIST_PHONES, LIST_CALLS, LIST_MESSAGES, LIST_ACTIVITY, LISTS };

typedef struct network {
	const link_t	*link;
	char		name[100];
	list_t		lists[LISTS];
} network_t;

/* The component that has the calls below it. The telephone of the operator is no network. */
static int find_network(const link_t *link, char *name, size_t size)
{
	const model_t *model = &link->model;
	const char *path, *part;
	int i;

	for (i = 0; i < model->count; i++) {
		path = model->components[i]->path;
		part = strchr(path, '/');
		if (!part || strcmp(part, "/calls") || !strcmp(path, "phone/calls") || (size_t)(part - path) >= size)
			continue;
		snprintf(name, size, "%.*s", (int)(part - path), path);
		return 1;
	}
	return 0;
}

int network_is(const link_t *link)
{
	char name[100];

	return find_network(link, name, sizeof(name));
}

/*
 * The lists
 */

static int is_channel(const char *name)
{
	return !strncmp(name, "ch", 2) && name[2] && strspn(name + 2, "0123456789") == strlen(name + 2);
}

static int is_number(const char *name)
{
	return name[0] && strspn(name, "0123456789") == strlen(name);
}

/* 1 if the event is of the network itself or of a part of it */
static int is_of_network(const happening_t *event, const void *arg)
{
	const char *name = arg;
	const size_t len = strlen(name);

	return !strncmp(event->addr, name, len) && (event->addr[len] == '/' || event->addr[len] == '.');
}

static int open_network(network_t *net, const link_t *link)
{
	const model_t *model = &link->model;
	char path[sizeof(net->name) + 20];

	memset(net, 0, sizeof(*net));
	net->link = link;
	if (!find_network(link, net->name, sizeof(net->name)))
		return 0;
	list_children(&net->lists[LIST_CHANNELS], model, net->name, is_channel);
	snprintf(path, sizeof(path), "%s/subscribers", net->name);
	list_children(&net->lists[LIST_PHONES], model, path, NULL);
	snprintf(path, sizeof(path), "%s/calls", net->name);
	list_children(&net->lists[LIST_CALLS], model, path, is_number);
	snprintf(path, sizeof(path), "%s/sms/queue", net->name);
	list_children(&net->lists[LIST_MESSAGES], model, path, NULL);
	list_events(&net->lists[LIST_ACTIVITY], model, is_of_network, net->name);
	return 1;
}

static void close_network(network_t *net)
{
	int i;

	for (i = 0; i < LISTS; i++)
		list_free(&net->lists[i]);
}

/* A list of phones only where the network keeps one, one of messages only while some wait */
static int is_shown(const network_t *net, int which)
{
	char path[sizeof(net->name) + 20];

	snprintf(path, sizeof(path), "%s/subscribers", net->name);
	return (which == LIST_PHONES) ? model_find(&net->link->model, path) != NULL : (which == LIST_MESSAGES) ? net->lists[which].count > 0 : 1;
}

/*
 * Texts
 */

/* The phone with this number, or NULL */
static const component_t *find_phone(const network_t *net, const char *number)
{
	const list_t *phones = &net->lists[LIST_PHONES];
	const json_node_t *has;
	int i;

	for (i = 0; number[0] && i < phones->count; i++) {
		has = component_value(phones->components[i], "number");
		if (has && has->text && !strcmp(has->text, number))
			return phones->components[i];
	}
	return NULL;
}

static const char *value_text(const component_t *component, const char *name)
{
	const json_node_t *value = component_value(component, name);

	return (value && value->text) ? value->text : "";
}

/* A number with the name that its phone was given */
static void add_number(words_t *out, const network_t *net, const char *number)
{
	const component_t *phone = find_phone(net, number);
	const char *name = phone ? value_text(phone, "name") : "";

	words_add(out, number[0] ? number : "-");
	if (!name[0])
		return;
	words_add(out, " (");
	words_add(out, name);
	words_add(out, ")");
}

static void add_status(words_t *out, const component_t *component, const char *name)
{
	const json_node_t *value = component ? component_value(component, name) : NULL;

	if (value && value->type != JSON_NULL && !(value->type == JSON_STRING && !value->text[0]))
		show_value(out, value, component_item(component, "status", name));
	else
		words_add(out, "-");
}

static void add_moment(words_t *out, const component_t *component, const char *name, const char *none)
{
	const json_node_t *value = component_value(component, name);

	if (value && value->type == JSON_NUMBER)
		show_moment(out, strtod(value->text, NULL));
	else
		words_add(out, none);
}

/* The time since then, as minutes and seconds */
static void add_since(words_t *out, const component_t *component, const char *name)
{
	const json_node_t *value = component_value(component, name);
	char text[40] = "-";
	long seconds;

	if (value && value->type == JSON_NUMBER) {
		seconds = (long)difftime(link_second(), (time_t)strtod(value->text, NULL));
		if (seconds < 0)
			seconds = 0;
		snprintf(text, sizeof(text), "%ld:%02ld", seconds / 60, seconds % 60);
	}
	words_add(out, text);
}

static void add_parties(words_t *out, const network_t *net, const char *caller, const char *called)
{
	add_number(out, net, caller);
	words_add(out, " to ");
	add_number(out, net, called);
}

/* The time of a call, or that it was not answered */
static void add_answered(words_t *out, const json_node_t *values)
{
	const json_node_t *duration = json_get(values, "duration");
	char text[40] = ", not answered";

	if (duration && duration->type == JSON_NUMBER)
		snprintf(text, sizeof(text), ", %.0f s", strtod(duration->text, NULL));
	words_add(out, text);
}

/* 1 if a value with this name is the number of a phone */
static int is_phone(const char *name)
{
	static const char *const names[] = { "to", "from", "caller", "called", "number" };
	size_t i;

	for (i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		if (!strcmp(names[i], name))
			return 1;
	}
	return 0;
}

/* What an event tells, in one line */
static void add_event(words_t *out, const network_t *net, const happening_t *event)
{
	const json_node_t *values = event->values.nodes, *n;
	const char *what = event->addr + strlen(net->name) + 1;

	if (!strcmp(what, "calls.ended")) {
		words_add(out, "call over: ");
		add_parties(out, net, text_of(values, "caller"), text_of(values, "called"));
		add_answered(out, values);
		words_add(out, ", cause ");
		words_add(out, text_of(values, "cause"));
		return;
	}
	if (!strcmp(what, "subscribers.gone")) {
		add_number(out, net, text_of(values, "number"));
		words_add(out, ": no longer answers");
		return;
	}
	if (!strcmp(what, "subscribers.heard")) {
		add_number(out, net, text_of(values, "number"));
		words_add(out, ": ");
		words_add(out, text_of(values, "how"));
		if (text_of(values, "channel")[0]) {
			words_add(out, ", channel ");
			words_add(out, text_of(values, "channel"));
		}
		if (strcmp(text_of(values, "state"), "registered")) {
			words_add(out, ", ");
			words_add(out, text_of(values, "state"));
		}
		return;
	}
	words_add(out, what);
	for (n = values ? values->child : NULL; n; n = n->next) {
		if (n->type == JSON_NULL || (n->type == JSON_STRING && !n->text[0]))
			continue;
		words_add(out, (n == values->child) ? ": " : ", ");
		words_add(out, n->key);
		words_add(out, " ");
		if (is_phone(n->key))
			add_number(out, net, n->text);
		else
			show_value(out, n, NULL);
	}
}

/* The phones of a channel with what they do there */
static void add_phones(words_t *out, const network_t *net, const component_t *channel)
{
	const json_node_t *list = component_value(channel, "subscribers"), *n;

	for (n = list ? list->child : NULL; n; n = n->next) {
		words_join(out, ", ", "");
		add_number(out, net, text_of(n, "number"));
		words_add(out, " ");
		words_add(out, text_of(n, "state"));
	}
	if (!out->len)
		words_add(out, "-");
}

/*
 * The cells of each list
 */

typedef struct kind {
	const char	*title;
	const char	*none;		/* said when it is empty */
	int		follow;		/* the newest row is the first one */
	int		count;
	column_t	columns[CELLS_MAX];
	void		(*add)(words_t *out, const network_t *net, int row, int column);
} kind_t;

static void add_channel_cell(words_t *out, const network_t *net, int row, int column)
{
	const component_t *channel = net->lists[LIST_CHANNELS].components[row];
	/* its receiver in the radio measures the level and the offset */
	const component_t *receiver = model_find(&net->link->model, value_text(channel, "iq_rx"));

	switch (column) {
	case 0: add_status(out, channel, "channel"); break;
	case 1: add_status(out, channel, "type"); break;
	case 2: add_status(out, channel, "state"); break;
	case 3: add_phones(out, net, channel); break;
	case 4: add_status(out, channel, "tx_freq"); break;
	case 5: add_status(out, channel, "rx_freq"); break;
	case 6: add_status(out, receiver, "level"); break;
	default: add_status(out, receiver, "offset"); break;
	}
}

static void add_phone_cell(words_t *out, const network_t *net, int row, int column)
{
	const component_t *phone = net->lists[LIST_PHONES].components[row];
	const char *call = value_text(phone, "call");

	switch (column) {
	case 0: add_status(out, phone, "number"); break;
	case 1: add_status(out, phone, "name"); break;
	case 2:
		if (call[0] && strcmp(call, "0")) {
			words_add(out, "in call ");
			words_add(out, call);
		} else {
			add_status(out, phone, "state");
		}
		break;
	case 3: add_status(out, phone, "channel"); break;
	default: add_moment(out, phone, "last_at", "-"); break;
	}
}

static void add_call_cell(words_t *out, const network_t *net, int row, int column)
{
	const component_t *call = net->lists[LIST_CALLS].components[row];

	switch (column) {
	case 0: words_add(out, net->lists[LIST_CALLS].keys[row]); break;
	case 1:
		add_status(out, call, "state");
		if (!strcmp(value_text(call, "held"), "true"))
			words_add(out, ", held");
		break;
	case 2: add_parties(out, net, value_text(call, "caller"), value_text(call, "called")); break;
	case 3: add_status(out, call, "channel"); break;
	default: add_since(out, call, "started_at"); break;
	}
}

static void add_message_cell(words_t *out, const network_t *net, int row, int column)
{
	const component_t *message = net->lists[LIST_MESSAGES].components[row];

	switch (column) {
	case 0: words_add(out, net->lists[LIST_MESSAGES].keys[row]); break;
	case 1: add_number(out, net, value_text(message, "to")); break;
	case 2: add_status(out, message, "text"); break;
	case 3: add_status(out, message, "state"); break;
	default: add_moment(out, message, "due_at", "at once"); break;
	}
}

static void add_activity_cell(words_t *out, const network_t *net, int row, int column)
{
	const happening_t *event = net->lists[LIST_ACTIVITY].events[row];

	if (column == 0)
		show_moment(out, event->time);
	else
		add_event(out, net, event);
}

static const kind_t kinds[LISTS] = {
	[LIST_CHANNELS] = { "Channels", "none", 0, 8, {
		{ .title = "Channel", .min = 7, .rank = 1 }, { .title = "Type", .min = 8, .share = 1, .rank = 5 },
		{ .title = "State", .min = 10, .share = 1, .rank = 2 }, { .title = "Phones", .min = 14, .share = 5, .rank = 3 },
		{ .title = "Sent on", .min = 13, .rank = 7 }, { .title = "Received on", .min = 13, .rank = 8 },
		{ .title = "Level", .min = 11, .rank = 4 }, { .title = "Offset", .min = 9, .rank = 6 } }, add_channel_cell },
	[LIST_PHONES] = { "Phones", "No phone has been heard yet.", 0, 5, {
		{ .title = "Number", .min = 12, .rank = 1 }, { .title = "Name", .min = 10, .share = 1, .rank = 3 },
		{ .title = "State", .min = 12, .rank = 2 }, { .title = "Channel", .min = 7, .rank = 5 },
		{ .title = "Heard last", .min = 11, .rank = 4 } }, add_phone_cell },
	[LIST_CALLS] = { "Calls", "No call now.", 0, 5, {
		{ .title = "Call", .min = 4, .rank = 4 }, { .title = "State", .min = 12, .rank = 2 },
		{ .title = "Caller to called", .min = 20, .share = 1, .rank = 1 }, { .title = "Channel", .min = 7, .rank = 5 },
		{ .title = "Time", .min = 7, .rank = 3 } }, add_call_cell },
	[LIST_MESSAGES] = { "Short messages that wait", "none", 0, 5, {
		{ .title = "No.", .min = 4, .rank = 4 }, { .title = "To", .min = 12, .share = 1, .rank = 1 },
		{ .title = "Text", .min = 12, .share = 3, .rank = 2 }, { .title = "State", .min = 9, .rank = 3 },
		{ .title = "Next try", .min = 11, .rank = 5 } }, add_message_cell },
	[LIST_ACTIVITY] = { "Activity, newest first", "Nothing has happened yet.", 1, 2, {
		{ .title = "When", .min = 11, .rank = 2 }, { .title = "What", .min = 20, .share = 1, .rank = 1 } }, add_activity_cell },
};

/*
 * Draw
 */

static void draw_list(app_t *app, const network_t *net, int which, const place_t *place)
{
	const kind_t *kind = &kinds[which];
	const list_t *list = &net->lists[which];
	const int active = app->list == which, at = list_choose(list, &app->chosen[which], kind->follow);
	char title[100], cells[CELLS_MAX][TEXT_MAX_BYTES];
	const char *texts[CELLS_MAX];
	column_t columns[CELLS_MAX];
	words_t words;
	int i, k, rows, top;

	memcpy(columns, kind->columns, sizeof(columns));
	snprintf(title, sizeof(title), (which == LIST_PHONES || which == LIST_MESSAGES) ? "%s: %d" : "%s", kind->title, list->count);
	rows = list_heads(&app->screen, place, active, title, columns, kind->count);
	top = layout_top(at, list->count, rows);
	for (i = 0; i < rows && top + i < list->count; i++) {
		for (k = 0; k < kind->count; k++) {
			cells[k][0] = '\0';
			words = (words_t){ cells[k], sizeof(cells[k]), 0 };
			if (columns[k].width)
				kind->add(&words, net, top + i, k);
			texts[k] = cells[k];
		}
		list_row(&app->screen, place, i, columns, kind->count, texts, top + i == at, active);
	}
	if (!list->count)
		list_none(&app->screen, place, kind->none);
	if (active)
		app->page_rows = rows;
}

/* Draw those of first..last that are shown one below the other. Each gets what it needs as far as there is room,
 * the last one what is left. When not even the smallest fit, only the one with the keys is drawn. */
static void draw_column(app_t *app, const network_t *net, int first, int last, place_t place)
{
	const int end = place.row + place.rows;
	int rows[LISTS] = { 0 }, left = place.rows, i, more, lowest = first;

	for (i = first; i <= last; i++) {
		if (!is_shown(net, i))
			continue;
		rows[i] = LIST_LEAST;
		left -= LIST_LEAST;
		lowest = i;
	}
	if (left < 0) {
		i = (app->list >= first && app->list <= last) ? app->list : first;
		draw_list(app, net, i, &place);
		return;
	}
	for (i = first; i <= last; i++) {
		more = rows[i] ? layout_limit(net->lists[i].count + 2 - rows[i], 0, left) : 0;
		/* a long list leaves room for those below it */
		if (i != lowest)
			more = layout_limit(more, 0, place.rows / 2);
		rows[i] += more;
		left -= more;
	}
	rows[lowest] += left;
	for (i = first; i <= last && place.row < end; i++) {
		if (!rows[i])
			continue;
		place.rows = rows[i];
		draw_list(app, net, i, &place);
		place.row += rows[i];
	}
}

void network_draw(app_t *app, int row, int rows)
{
	static const char *const keys[] = { "a", "actions", "Enter", "all of it", "Tab", "list", "v", "all values", "r", "radio", "s", "short message", "Esc", "back", "?", "help", "q", "quit", NULL };
	static const char *const without[] = { "a", "actions", "Enter", "all of it", "Tab", "list", "v", "all values", "r", "radio", "Esc", "back", "?", "help", "q", "quit", NULL };
	const link_t *link = app_link(app);
	place_t place = { row, 0, rows, app->screen.cols };
	char path[sizeof(((network_t *)0)->name) + 20];
	network_t net;

	if (!link || !open_network(&net, link))
		return;
	if (!is_shown(&net, app->list))
		app->list = LIST_CHANNELS;
	snprintf(path, sizeof(path), "%s/sms", net.name);
	draw_keys(&app->screen, app->screen.rows - 1, component_item(model_find(&link->model, path), "actions", "send") ? keys : without);
	if (place.cols >= COLS_TWO) {
		place.cols = app->screen.cols / 2;
		draw_column(app, &net, LIST_CHANNELS, LIST_PHONES, place);
		place.col = place.cols + 1;
		place.cols = app->screen.cols - place.col;
		draw_column(app, &net, LIST_CALLS, LIST_ACTIVITY, place);
	} else {
		draw_column(app, &net, LIST_CHANNELS, LIST_ACTIVITY, place);
	}
	close_network(&net);
}

/*
 * Keys
 */

/* 1 if one of the values of an event is this number */
static int tells_of(const happening_t *event, const char *number)
{
	const json_node_t *n;

	for (n = event->values.nodes ? event->values.nodes->child : NULL; n; n = n->next) {
		if (is_phone(n->key) && n->text && !strcmp(n->text, number))
			return 1;
	}
	return 0;
}

/* What has happened with a phone, the newest first */
static void put_history(FILE *to, const network_t *net, const char *number)
{
	const list_t *events = &net->lists[LIST_ACTIVITY];
	char text[TEXT_MAX_BYTES];
	words_t words;
	int i;

	fputs("\nWhat has happened, newest first\n", to);
	for (i = 0; number[0] && i < events->count; i++) {
		if (!tells_of(events->events[i], number))
			continue;
		text[0] = '\0';
		words = (words_t){ text, sizeof(text), 0 };
		show_moment(&words, events->events[i]->time);
		words_add(&words, "  ");
		add_event(&words, net, events->events[i]);
		answer_put(to, text);
		fputc('\n', to);
	}
}

/* Enter: everything about the row */
static void show_row(app_t *app, const network_t *net, int which, int at)
{
	static const char *const titles[LISTS] = { "Channel", "Phone", "Call", "Short message", "Event" };
	const list_t *list = &net->lists[which];
	const component_t *signal;
	char title[LINK_ADDR_MAX], path[LINK_ADDR_MAX], *text = NULL;
	size_t len;
	FILE *to = open_memstream(&text, &len);

	if (!to)
		return;
	if (which == LIST_ACTIVITY) {
		snprintf(title, sizeof(title), "%.250s", list->events[at]->addr);
		list_put_event(to, list->events[at]);
	} else {
		snprintf(title, sizeof(title), "%s %s", titles[which], list->keys[at]);
		list_put_component(to, list->components[at]);
	}
	if (which == LIST_PHONES)
		put_history(to, net, value_text(list->components[at], "number"));
	if (which == LIST_CHANNELS) {
		snprintf(path, sizeof(path), "%.240s/signal", list->components[at]->path);
		signal = model_find(&net->link->model, path);
		if (signal)
			list_put_component(to, signal);
	}
	fclose(to);
	dialog_text(app, title, text);
}

/* Add the actions of a component to the menu; with_to: only those that are for one phone */
static void add_actions(app_t *app, const component_t *component, int with_to)
{
	const json_node_t *n, *args, *arg;
	char addr[LINK_ADDR_MAX];

	for (n = component_items(component, "actions"); n; n = n->next) {
		args = json_get(n, "args");
		for (arg = args ? args->child : NULL; arg && strcmp(text_of(arg, "name"), "to"); arg = arg->next)
			;
		if (with_to && !arg)
			continue;
		if ((size_t)snprintf(addr, sizeof(addr), "%s.%s", component->path, text_of(n, "name")) < sizeof(addr))
			dialog_menu_add(app, addr);
	}
}

/* What can be done with the row: its own actions, and for a phone also those of the network that are for one phone */
static void open_actions(app_t *app, const network_t *net, int which, int at)
{
	const model_t *model = &net->link->model;
	const component_t *component;
	char title[LINK_ADDR_MAX];
	const char *number = "";
	int i;

	if (at < 0 || which == LIST_ACTIVITY) {
		app_status(app, LOOK_YELLOW, "Choose a channel, a phone, a call or a short message.");
		return;
	}
	component = net->lists[which].components[at];
	if (which == LIST_PHONES)
		number = value_text(component, "number");
	snprintf(title, sizeof(title), "%.250s", component->path);
	dialog_menu(app, title, number);
	add_actions(app, component, 0);
	for (i = 0; which == LIST_PHONES && i < model->count; i++) {
		component = model->components[i];
		if (path_below(component->path, net->name) && strspn(component->path + strlen(net->name), "/abcdefghijklmnopqrstuvwxyz_") == strlen(component->path + strlen(net->name)))
			add_actions(app, component, 1);
	}
	if (!app->dialog.menu_count) {
		dialog_close(app);
		app_status(app, LOOK_YELLOW, "Nothing can be done with it.");
	}
}

/* A short message, to the phone that is chosen */
static void send_message(app_t *app, const network_t *net, int which, int at)
{
	char addr[LINK_ADDR_MAX];

	snprintf(addr, sizeof(addr), "%s/sms.send", net->name);
	dialog_menu(app, addr, (which == LIST_PHONES && at >= 0) ? value_text(net->lists[which].components[at], "number") : "");
	dialog_menu_add(app, addr);
	dialog_menu_run(app);
}

void network_key(app_t *app, enum key key, const char *text)
{
	const link_t *link = app_link(app);
	const int which = app->list, back = key == KEY_BACK_TAB;
	network_t net;
	int at;

	if (!link || !open_network(&net, link))
		return;
	at = list_choose(&net.lists[which], &app->chosen[which], kinds[which].follow);
	if (key == KEY_TAB || back) {
		do {
			app->list = (app->list + (back ? LISTS - 1 : 1)) % LISTS;
		} while (!is_shown(&net, app->list));
	} else if (key == KEY_CHAR && text[0] == 'a') {
		open_actions(app, &net, which, at);
	} else if (key == KEY_CHAR && text[0] == 's') {
		send_message(app, &net, which, at);
	} else if (key == KEY_ENTER && at >= 0) {
		show_row(app, &net, which, at);
	} else {
		list_key(&net.lists[which], &app->chosen[which], key, app->page_rows);
	}
	close_network(&net);
}

void network_wants(const link_t *link, wants_t *wants, double every)
{
	const model_t *model = &link->model;
	char name[100];
	int i;

	if (!find_network(link, name, sizeof(name)))
		return;
	wants_add(wants, every, name, "");
	for (i = 0; i < model->count; i++) {
		if (strncmp(model->components[i]->path, "sdr/rx/", 7) || !is_channel(model->components[i]->path + 7))
			continue;
		wants_add(wants, every, model->components[i]->path, "level");
		wants_add(wants, every, model->components[i]->path, "offset");
	}
}
