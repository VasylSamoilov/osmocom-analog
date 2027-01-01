/* What is known of a program (model.h) */

#include <stdlib.h>
#include <string.h>
#include "../libconsole/print.h"
#include "model.h"

/* A list with room for one more element, or NULL: no memory, the list stays */
static void *grown(void *list, int count, int *size, size_t bytes)
{
	const int more = *size ? *size * 2 : 8;
	void *longer;

	if (count < *size)
		return list;
	longer = realloc(list, (size_t)more * bytes);
	if (longer)
		*size = more;
	return longer;
}

/*
 * Components
 */

/* The place of a path among the components, or the one where it belongs with *found 0 */
static int find_place(const model_t *model, const char *path, int *found)
{
	int low = 0, high = model->count, mid, rc;

	*found = 0;
	while (low < high) {
		mid = (low + high) / 2;
		rc = path_compare(path, model->components[mid]->path);
		if (rc == 0) {
			*found = 1;
			return mid;
		}
		if (rc < 0)
			high = mid;
		else
			low = mid + 1;
	}
	return low;
}

component_t *model_find(const model_t *model, const char *path)
{
	int found, at = find_place(model, path, &found);

	return found ? model->components[at] : NULL;
}

/* The component at the path of an address, made if it is not there. NULL: no memory */
static component_t *component_at(model_t *model, const char *addr, size_t path_len)
{
	char *path = strndup(addr, path_len);
	component_t *component = NULL, **longer;
	int found, at;

	if (!path)
		return NULL;
	at = find_place(model, path, &found);
	longer = found ? NULL : grown(model->components, model->count, &model->size, sizeof(*longer));
	if (longer) {
		model->components = longer;
		component = calloc(1, sizeof(*component));
	}
	if (!component) {
		free(path);
		return found ? model->components[at] : NULL;
	}
	component->path = path;
	memmove(model->components + at + 1, model->components + at, (size_t)(model->count - at) * sizeof(*model->components));
	model->components[at] = component;
	model->count++;
	model->shape++;
	return component;
}

static void free_component(component_t *component)
{
	int i;

	for (i = 0; i < component->count; i++) {
		free(component->values[i].name);
		doc_free(&component->values[i].doc);
	}
	free(component->values);
	doc_free(&component->about);
	free(component->path);
	free(component);
}

/* Take away the components that a test names */
static int remove_components(model_t *model, int (*is_gone)(const component_t *component, const char *path), const char *path)
{
	int i, kept = 0, before = model->count;

	for (i = 0; i < model->count; i++) {
		if (is_gone(model->components[i], path))
			free_component(model->components[i]);
		else
			model->components[kept++] = model->components[i];
	}
	model->count = kept;
	if (kept != before)
		model->shape++;
	return kept != before;
}

static int is_below(const component_t *component, const char *path)
{
	return path_below(component->path, path);
}

static int is_not_listed(const component_t *component, const char *path)
{
	(void)path;
	return !component->listed;
}

static value_t *find_value(const component_t *component, const char *name)
{
	int i;

	for (i = 0; i < component->count; i++) {
		if (!strcmp(component->values[i].name, name))
			return &component->values[i];
	}
	return NULL;
}

static void set_value(component_t *component, const char *name, const json_node_t *value)
{
	value_t *v = find_value(component, name), *longer;

	if (!v) {
		longer = grown(component->values, component->count, &component->size, sizeof(*longer));
		if (!longer)
			return;
		component->values = longer;
		v = &component->values[component->count];
		memset(v, 0, sizeof(*v));
		v->name = strdup(name);
		if (!v->name)
			return;
		component->count++;
	}
	doc_copy(&v->doc, value);
}

void model_take_value(model_t *model, const char *addr, const json_node_t *value)
{
	size_t len;
	const char *name = path_split(addr, &len);
	component_t *component = (name && value) ? component_at(model, addr, len) : NULL;

	if (component)
		set_value(component, name, value);
}

const json_node_t *component_value(const component_t *component, const char *name)
{
	const value_t *v = component ? find_value(component, name) : NULL;

	return v ? v->doc.nodes : NULL;
}

const json_node_t *model_value(const model_t *model, const char *path, const char *name)
{
	return component_value(model_find(model, path), name);
}

const json_node_t *component_items(const component_t *component, const char *kind)
{
	const json_node_t *list = component ? json_get(component->about.nodes, kind) : NULL;

	return list ? list->child : NULL;
}

const json_node_t *component_item(const component_t *component, const char *kind, const char *name)
{
	const json_node_t *n = component_items(component, kind), *has;

	for (; n; n = n->next) {
		has = json_get(n, "name");
		if (has && has->text && !strcmp(has->text, name))
			break;
	}
	return n;
}

void model_take_list(model_t *model, const json_node_t *answer, int whole)
{
	const json_node_t *list = json_get(answer, "components"), *n;
	component_t *component;
	const char *path;
	int i;

	if (!list)
		return;
	for (i = 0; i < model->count; i++)
		model->components[i]->listed = 0;
	for (n = list->child; n; n = n->next) {
		path = text_of(n, "path");
		component = component_at(model, path, strlen(path));
		if (!component)
			continue;
		component->listed = 1;
		doc_copy(&component->about, n);
	}
	if (whole)
		remove_components(model, is_not_listed, "");
	model->shape++;
}

void model_take_values(model_t *model, const char *path, const json_node_t *answer)
{
	const json_node_t *values = json_get(answer, "values"), *n;
	component_t *component;
	const char *name;
	size_t len;

	for (n = values ? values->child : NULL; n; n = n->next) {
		name = path_split(n->key, &len);
		if (!name || strlen(path) != len || strncmp(n->key, path, len))
			continue;
		/* a component that has gone meanwhile does not come back by its values */
		component = model_find(model, path);
		if (component)
			set_value(component, name, n);
	}
}

/*
 * What has happened
 */

unsigned long model_last_event(const model_t *model)
{
	return model->event_count ? model->events[model->event_count - 1].number : 0;
}

static void free_happening(model_t *model, int at)
{
	happening_t *event = &model->events[at];

	model->event_bytes -= event->values.bytes;
	free(event->addr);
	doc_free(&event->values);
	model->event_count--;
	memmove(event, event + 1, (size_t)(model->event_count - at) * sizeof(*event));
}

/* Keep an event at its place by its number, once. 1 if it is new */
static int take_happened(model_t *model, const json_node_t *message)
{
	const json_node_t *values = json_get(message, "values");
	const unsigned long number = strtoul(text_of(message, "number"), NULL, 10);
	int at = model->event_count;
	happening_t event = { .number = number, .time = strtod(text_of(message, "t"), NULL) }, *longer;

	while (at > 0 && model->events[at - 1].number > number)
		at--;
	if (!number || (at > 0 && model->events[at - 1].number == number))
		return 0;
	longer = grown(model->events, model->event_count, &model->event_size, sizeof(*longer));
	if (!longer)
		return 0;
	model->events = longer;
	event.addr = strdup(text_of(message, "addr"));
	if (!event.addr || (values && doc_copy(&event.values, values) < 0)) {
		free(event.addr);
		return 0;
	}
	memmove(model->events + at + 1, model->events + at, (size_t)(model->event_count - at) * sizeof(*model->events));
	model->events[at] = event;
	model->event_count++;
	model->event_bytes += event.values.bytes;
	while (model->event_count > MODEL_EVENTS_MAX || (model->event_count > 1 && model->event_bytes > MODEL_EVENT_BYTES))
		free_happening(model, 0);
	return 1;
}

void model_take_history(model_t *model, const json_node_t *answer)
{
	const json_node_t *list = json_get(answer, "events"), *n;

	for (n = list ? list->child : NULL; n; n = n->next)
		take_happened(model, n);
}

/*
 * All of it
 */

int model_take_event(model_t *model, const json_node_t *message)
{
	const char *event = text_of(message, "event"), *addr = text_of(message, "addr");
	const json_node_t *values = json_get(message, "values"), *n;
	component_t *component;

	if (!strcmp(event, "snapshot") || !strcmp(event, "changed")) {
		model_take_value(model, addr, json_get(message, "value"));
		return 1;
	}
	if (!strcmp(event, "added")) {
		component = component_at(model, addr, strlen(addr));
		for (n = (component && values) ? values->child : NULL; n; n = n->next)
			set_value(component, n->key, n);
		return 1;
	}
	if (!strcmp(event, "removed"))
		return addr[0] ? remove_components(model, is_below, addr) : 0;
	return strcmp(event, "happened") ? 0 : take_happened(model, message);
}

void model_free(model_t *model)
{
	int i;

	for (i = 0; i < model->count; i++)
		free_component(model->components[i]);
	free(model->components);
	while (model->event_count)
		free_happening(model, model->event_count - 1);
	free(model->events);
	memset(model, 0, sizeof(*model));
}
