/* What a component has, as rows of a list (items.h) */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/print.h"
#include "items.h"

#define HAPPENED_MAX	100		/* rows with what has happened */

static const struct {
	const char	*list;		/* its name in the answer to list */
	const char	*title;
} kinds[] = {
	[ITEM_SETTING] = { "settings", "Setting" },
	[ITEM_STATUS] = { "status", "Status" },
	[ITEM_ACTION] = { "actions", "Action" },
	[ITEM_STREAM] = { "streams", "Stream" },
	[ITEM_EVENT] = { "events", "Event" },
	[ITEM_HAPPENED] = { NULL, "Last" },
};

int items_match(const char *text, const char *filter)
{
	return strcasestr(text, filter) != NULL;
}

int items_component_matches(const component_t *component, const char *filter)
{
	const json_node_t *n;
	int kind;

	if (items_match(component->path, filter))
		return 1;
	for (kind = 0; kind < ITEM_HAPPENED; kind++) {
		for (n = component_items(component, kinds[kind].list); n; n = n->next) {
			if (items_match(text_of(n, "name"), filter))
				return 1;
		}
	}
	return 0;
}

/* 1 if the address of an event is that of this component, without those below it */
static int is_event_of(const char *addr, const char *path)
{
	size_t len;

	return path_split(addr, &len) && strlen(path) == len && !strncmp(addr, path, len);
}

/* The number of rows a component can have at most */
static int count_items(const component_t *component)
{
	const json_node_t *n;
	int kind, count = HAPPENED_MAX;

	for (kind = 0; kind < ITEM_HAPPENED; kind++) {
		for (n = component_items(component, kinds[kind].list); n; n = n->next)
			count++;
	}
	return count;
}

/* What has happened, the newest first */
static int add_happened(const model_t *model, const char *path, const char *filter, item_t *items)
{
	const happening_t *event;
	int i, count = 0;
	size_t len;

	for (i = model->event_count - 1; i >= 0 && count < HAPPENED_MAX; i--) {
		event = &model->events[i];
		if (!is_event_of(event->addr, path) || !items_match(event->addr, filter))
			continue;
		items[count] = (item_t){ .kind = ITEM_HAPPENED, .name = path_split(event->addr, &len), .event = event };
		snprintf(items[count].key, sizeof(items[count].key), "%d%lu", ITEM_HAPPENED, event->number);
		count++;
	}
	return count;
}

int items_list(const model_t *model, const component_t *component, const char *filter, item_t **list)
{
	const json_node_t *n;
	item_t *items = calloc((size_t)count_items(component), sizeof(*items));
	int kind, count = 0;

	*list = items;
	if (!items)
		return 0;
	if (items_match(component->path, filter))
		filter = "";
	for (kind = 0; kind < ITEM_HAPPENED; kind++) {
		for (n = component_items(component, kinds[kind].list); n; n = n->next) {
			if (!items_match(text_of(n, "name"), filter))
				continue;
			items[count] = (item_t){ .kind = (enum item_kind)kind, .meta = n, .name = text_of(n, "name") };
			snprintf(items[count].key, sizeof(items[count].key), "%d%s", kind, items[count].name);
			count++;
		}
	}
	return count + add_happened(model, component->path, filter, items + count);
}

const char *items_kind_name(enum item_kind kind)
{
	return kinds[kind].title;
}

int items_read_only(const item_t *item)
{
	return item->kind == ITEM_SETTING && !strcmp(text_of(item->meta, "apply"), "restart");
}

/* The names of the parts of an action or an event */
static void add_names(words_t *out, const json_node_t *meta, const char *key)
{
	const json_node_t *list = json_get(meta, key), *n;
	int first = 1;

	for (n = list ? list->child : NULL; n; n = n->next) {
		words_add(out, first ? "" : ", ");
		words_add(out, text_of(n, "name"));
		first = 0;
	}
}

static void add_stream(words_t *out, const json_node_t *meta)
{
	words_add(out, text_of(meta, "channels"));
	words_add(out, " x ");
	words_add(out, text_of(meta, "rate"));
	words_add(out, "/s");
	if (text_of(meta, "unit")[0]) {
		words_add(out, ", ");
		words_add(out, text_of(meta, "unit"));
	}
	words_add(out, is_to_program(meta) ? ", to the program" : "");
}

void items_value(words_t *out, const component_t *component, const item_t *item)
{
	out->text[out->len] = '\0';
	switch (item->kind) {
	case ITEM_SETTING:
	case ITEM_STATUS:
		show_value(out, component_value(component, item->name), item->meta);
		break;
	case ITEM_ACTION:
		words_add(out, "(");
		add_names(out, item->meta, "args");
		words_add(out, ")");
		break;
	case ITEM_STREAM:
		add_stream(out, item->meta);
		break;
	case ITEM_EVENT:
		add_names(out, item->meta, "values");
		break;
	case ITEM_HAPPENED:
		show_moment(out, item->event->time);
		words_add(out, "  ");
		show_value(out, item->event->values.nodes, NULL);
		break;
	}
}

void items_about(words_t *out, const item_t *item)
{
	out->text[out->len] = '\0';
	if (items_read_only(item))
		words_add(out, "[at start] ");
	words_add(out, text_of(item->meta, "help"));
}

void items_details(words_t *out, const item_t *item)
{
	out->text[out->len] = '\0';
	if (item->kind == ITEM_SETTING || item->kind == ITEM_STATUS)
		show_meta(out, item->meta);
}
