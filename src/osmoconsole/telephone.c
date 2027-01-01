/* The page of the operator's telephone: dial, answer, hang up, and the calls that are over (app.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/print.h"
#include "app.h"

#define CALLS		"phone/calls"
#define REJECTED	21		/* cause of ITU-T Q.850: call rejected */

enum { LIST_CALLS, LIST_ENDED, LISTS };

int telephone_is(const link_t *link)
{
	return component_item(model_find(&link->model, "phone"), "actions", "call") && model_find(&link->model, CALLS);
}

static const char *value_text(const component_t *component, const char *name)
{
	const json_node_t *value = component_value(component, name);

	return (value && value->text) ? value->text : "";
}

/* A call from a phone that nobody has answered yet */
static int rings_here(const component_t *call)
{
	const char *state = value_text(call, "state");

	return !strcmp(value_text(call, "direction"), "from_phone") && (!strcmp(state, "setup") || !strcmp(state, "alerting"));
}

static int is_ended(const happening_t *event, const void __attribute__((unused)) *arg)
{
	return !strcmp(event->addr, CALLS ".ended");
}

const char *telephone_rings(const link_t *link)
{
	const char *caller = NULL;
	list_t list;
	int i;

	list_children(&list, &link->model, CALLS, NULL);
	for (i = 0; i < list.count && !caller; i++) {
		if (rings_here(list.components[i]))
			caller = value_text(list.components[i], "caller");
	}
	list_free(&list);
	return (caller && !caller[0]) ? "unknown number" : caller;
}

/*
 * Draw
 */

enum { COL_CALL, COL_STATE, COL_CALLER, COL_CALLED, COL_TIME, COL_SOUND, CALL_COLUMNS };

static void add_state(words_t *out, const component_t *call)
{
	static const char *const states[][2] = { { "setup", "dialled" }, { "alerting", "rings at the phone" }, { "active", "answered" }, { "disconnect", "over, tone" } };
	const char *state = value_text(call, "state");
	size_t i;

	if (rings_here(call)) {
		words_add(out, "rings here");
		return;
	}
	for (i = 0; i < sizeof(states) / sizeof(states[0]); i++) {
		if (!strcmp(state, states[i][0]))
			state = states[i][1];
	}
	words_add(out, state);
}

static void draw_calls(app_t *app, const list_t *list, const place_t *place)
{
	column_t columns[CALL_COLUMNS] = {
		[COL_CALL] = { .title = "Call", .min = 5, .rank = 4 },
		[COL_STATE] = { .title = "State", .min = 18, .rank = 1 },
		[COL_CALLER] = { .title = "Caller", .min = 10, .share = 1, .rank = 2 },
		[COL_CALLED] = { .title = "Called", .min = 10, .share = 1, .rank = 3 },
		[COL_TIME] = { .title = "Time", .min = 7, .rank = 5 },
		[COL_SOUND] = { .title = "Sound", .min = 16, .rank = 6 },
	};
	const int active = app->list == LIST_CALLS, at = list_choose(list, &app->chosen[LIST_CALLS], 0);
	const int rows = list_heads(&app->screen, place, active, "Calls", columns, CALL_COLUMNS), top = layout_top(at, list->count, rows);
	const component_t *call;
	const json_node_t *answered;
	char cells[CALL_COLUMNS][TEXT_MAX_BYTES];
	const char *texts[CALL_COLUMNS];
	words_t words[CALL_COLUMNS];
	int i, k;

	for (i = 0; i < rows && top + i < list->count; i++) {
		call = list->components[top + i];
		for (k = 0; k < CALL_COLUMNS; k++) {
			cells[k][0] = '\0';
			words[k] = (words_t){ cells[k], sizeof(cells[k]), 0 };
			texts[k] = cells[k];
		}
		words_add(&words[COL_CALL], list->keys[top + i]);
		add_state(&words[COL_STATE], call);
		list_add_status(&words[COL_CALLER], call, "caller");
		list_add_status(&words[COL_CALLED], call, "called");
		/* since the answer, before it since the call was set up */
		answered = component_value(call, "answered_at");
		list_add_since(&words[COL_TIME], call, (answered && answered->type == JSON_NUMBER) ? "answered_at" : "started_at");
		hear_add_state(&words[COL_SOUND], app, call);
		list_row(&app->screen, place, i, columns, CALL_COLUMNS, texts, top + i == at, active);
	}
	if (!list->count)
		list_none(&app->screen, place, "No call now. d dials.");
	if (active)
		app->page_rows = rows;
}

enum { COL_WHEN, COL_DIRECTION, COL_FROM, COL_TO, COL_ANSWERED, COL_CAUSE, ENDED_COLUMNS };

static void draw_ended(app_t *app, const list_t *list, const place_t *place)
{
	column_t columns[ENDED_COLUMNS] = {
		[COL_WHEN] = { .title = "Ended", .min = 11, .rank = 3 },
		[COL_DIRECTION] = { .title = "Direction", .min = 12, .rank = 5 },
		[COL_FROM] = { .title = "Caller", .min = 10, .share = 1, .rank = 1 },
		[COL_TO] = { .title = "Called", .min = 10, .share = 1, .rank = 2 },
		[COL_ANSWERED] = { .title = "Answered for", .min = 12, .rank = 4 },
		[COL_CAUSE] = { .title = "Cause (Q.850)", .min = 13, .rank = 6 },
	};
	const int active = app->list == LIST_ENDED, at = list_choose(list, &app->chosen[LIST_ENDED], 1);
	const int rows = list_heads(&app->screen, place, active, "Calls before, newest first", columns, ENDED_COLUMNS), top = layout_top(at, list->count, rows);
	const json_node_t *values, *duration;
	char when[40], answered[40];
	const char *texts[ENDED_COLUMNS];
	words_t words;
	int i;

	for (i = 0; i < rows && top + i < list->count; i++) {
		values = list->events[top + i]->values.nodes;
		duration = json_get(values, "duration");
		when[0] = '\0';
		words = (words_t){ when, sizeof(when), 0 };
		show_moment(&words, list->events[top + i]->time);
		if (duration && duration->type == JSON_NUMBER)
			snprintf(answered, sizeof(answered), "%.0f s", strtod(duration->text, NULL));
		else
			snprintf(answered, sizeof(answered), "not answered");
		texts[COL_WHEN] = when;
		texts[COL_DIRECTION] = strcmp(text_of(values, "direction"), "from_phone") ? "to a phone" : "from a phone";
		texts[COL_FROM] = text_of(values, "caller")[0] ? text_of(values, "caller") : "-";
		texts[COL_TO] = text_of(values, "called")[0] ? text_of(values, "called") : "-";
		texts[COL_ANSWERED] = answered;
		texts[COL_CAUSE] = text_of(values, "cause");
		list_row(&app->screen, place, i, columns, ENDED_COLUMNS, texts, top + i == at, active);
	}
	if (!list->count)
		list_none(&app->screen, place, "none");
	if (active)
		app->page_rows = rows;
}

void telephone_draw(app_t *app, int row, int rows)
{
	static const char *const keys[] = { "d", "dial", "a", "answer", "h", "hang up", "l", "listen", "m", "speak", "Enter", "all of it", "Tab", "list", "v", "all values", "Esc", "back", "?", "help", "q", "quit", NULL };
	const link_t *link = app_link(app);
	place_t place = { .row = row, .cols = app->screen.cols };
	list_t list;

	if (!link)
		return;
	draw_keys(&app->screen, app->screen.rows - 1, keys);
	list_children(&list, &link->model, CALLS, NULL);
	place.rows = layout_limit(list.count + 3, 3, rows / 2);
	draw_calls(app, &list, &place);
	list_free(&list);
	place.row += place.rows;
	place.rows = rows - place.rows;
	list_events(&list, &link->model, is_ended, NULL);
	draw_ended(app, &list, &place);
	list_free(&list);
}

/*
 * Keys
 */

/* Answer the call at this place of the list, or the first one that rings */
static void answer(app_t *app, link_t *link, int at)
{
	const component_t *call = NULL;
	char addr[LINK_ADDR_MAX];
	list_t list;
	int i;

	list_children(&list, &link->model, CALLS, NULL);
	if (at >= 0 && at < list.count && rings_here(list.components[at]))
		call = list.components[at];
	for (i = 0; i < list.count && !call; i++) {
		if (rings_here(list.components[i]))
			call = list.components[i];
	}
	list_free(&list);
	if (!call) {
		app_status(app, LOOK_YELLOW, "No call rings here.");
		return;
	}
	if (app_busy(app))
		return;
	snprintf(addr, sizeof(addr), "%.240s.answer", call->path);
	app_asked(app, FOR_ACTION, addr, link_ask_simple(link, ASK_USER, "do", addr));
}

/* End a call; one that rings here is refused */
static void hang_up(app_t *app, link_t *link, const component_t *call)
{
	char addr[LINK_ADDR_MAX];
	json_out_t out = { 0 };

	if (app_busy(app))
		return;
	snprintf(addr, sizeof(addr), "%.240s.release", call->path);
	if (!rings_here(call)) {
		app_asked(app, FOR_ACTION, addr, link_ask_simple(link, ASK_USER, "do", addr));
		return;
	}
	json_open(&out, NULL, '{');
	json_string(&out, "op", "do");
	json_string(&out, "addr", addr);
	json_open(&out, "args", '{');
	json_integer(&out, "cause", REJECTED);
	json_close(&out, '}');
	json_close(&out, '}');
	json_newline(&out);
	app_asked(app, FOR_ACTION, addr, link_ask(link, ASK_USER, addr, &out));
	json_free(&out);
}

/* Enter: everything about the call */
static void show_row(app_t *app, const model_t *model, const list_t *list, int at)
{
	char title[LINK_ADDR_MAX], *text = NULL;
	size_t len;
	FILE *to = open_memstream(&text, &len);

	if (!to)
		return;
	if (list->events) {
		snprintf(title, sizeof(title), "Call that is over");
		list_put_event(to, model, list->events[at]);
	} else {
		snprintf(title, sizeof(title), "Call %s", list->keys[at]);
		list_put_component(to, list->components[at]);
	}
	fclose(to);
	dialog_text(app, title, text);
}

void telephone_key(app_t *app, enum key key, const char *text)
{
	link_t *link = app_link(app);
	const int which = app->list;
	list_t list;
	int at;

	if (!link)
		return;
	if (which == LIST_ENDED)
		list_events(&list, &link->model, is_ended, NULL);
	else
		list_children(&list, &link->model, CALLS, NULL);
	at = list_choose(&list, &app->chosen[which], which == LIST_ENDED);
	if (key == KEY_TAB || key == KEY_BACK_TAB)
		app->list = (which + 1) % LISTS;
	else if (key == KEY_CHAR && text[0] == 'd')
		dialog_action(app, "phone.call", component_item(model_find(&link->model, "phone"), "actions", "call"));
	else if (key == KEY_CHAR && text[0] == 'a')
		answer(app, link, (which == LIST_CALLS) ? at : -1);
	else if (key == KEY_CHAR && (text[0] == 'l' || text[0] == 'm'))
		hear_toggle(app, (which == LIST_CALLS && at >= 0) ? list.components[at] : NULL, text[0] == 'm');
	else if (key == KEY_CHAR && text[0] == 'h' && (at < 0 || which != LIST_CALLS))
		app_status(app, LOOK_YELLOW, "Choose a call in the upper list.");
	else if (key == KEY_CHAR && text[0] == 'h')
		hang_up(app, link, list.components[at]);
	else if (key == KEY_ENTER && at >= 0)
		show_row(app, &link->model, &list, at);
	else
		list_key(&list, &app->chosen[which], key, app->page_rows);
	list_free(&list);
}

void telephone_wants(const link_t *link, wants_t *wants, double every)
{
	if (model_find(&link->model, CALLS))
		wants_add(wants, every, CALLS, "");
}
