/* Lists of components and events (lists.h) */

#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "../libconsole/print.h"
#include "app.h"

void list_children(list_t *list, const model_t *model, const char *parent, int (*take)(const char *name))
{
	const size_t len = strlen(parent);
	const char *path, *name;
	int i;

	memset(list, 0, sizeof(*list));
	list->components = calloc((size_t)model->count + 1, sizeof(*list->components));
	list->keys = calloc((size_t)model->count + 1, sizeof(*list->keys));
	for (i = 0; len && list->components && list->keys && i < model->count; i++) {
		path = model->components[i]->path;
		name = path + len + 1;
		if (strncmp(path, parent, len) || path[len] != '/' || strchr(name, '/') || (take && !take(name)))
			continue;
		snprintf(list->keys[list->count], LIST_KEY, "%s", name);
		list->components[list->count++] = model->components[i];
	}
}

void list_events(list_t *list, const model_t *model, int (*take)(const happening_t *event, const void *arg), const void *arg)
{
	int i;

	memset(list, 0, sizeof(*list));
	list->events = calloc((size_t)model->event_count + 1, sizeof(*list->events));
	list->keys = calloc((size_t)model->event_count + 1, sizeof(*list->keys));
	for (i = model->event_count - 1; list->events && list->keys && i >= 0; i--) {
		if (!take(&model->events[i], arg))
			continue;
		snprintf(list->keys[list->count], LIST_KEY, "%lu", model->events[i].number);
		list->events[list->count++] = &model->events[i];
	}
}

void list_free(list_t *list)
{
	free(list->components);
	free(list->events);
	free(list->keys);
	memset(list, 0, sizeof(*list));
}

int list_choose(const list_t *list, chosen_t *chosen, int follow)
{
	int i = list->count;

	if (!follow || chosen->at) {
		for (i = 0; i < list->count && strcmp(list->keys[i], chosen->key); i++)
			;
	}
	if (i == list->count)
		i = layout_limit(chosen->at, 0, list->count - 1);
	chosen->at = i;
	if (!list->count)
		return -1;
	memcpy(chosen->key, list->keys[i], LIST_KEY);
	return i;
}

int list_key(const list_t *list, chosen_t *chosen, enum key key, int page_rows)
{
	const int place = choose_move(key, chosen->at, list->count, page_rows);

	if (place < 0 || !list->count)
		return 0;
	chosen->at = place;
	memcpy(chosen->key, list->keys[place], LIST_KEY);
	return 1;
}

/*
 * Draw
 */

int list_heads(screen_t *screen, const place_t *place, int active, const char *title, column_t *columns, int count)
{
	int i;

	draw_title(screen, place->row, place->col, place->cols, active, title);
	layout_columns(columns, count, place->cols - 3);
	for (i = 0; i < count && place->rows > 1; i++)
		screen_put(screen, place->row + 1, place->col + 2 + columns[i].at, columns[i].width, LOOK_DIM, columns[i].title);
	return layout_limit(place->rows - 2, 0, place->rows);
}

void list_row(screen_t *screen, const place_t *place, int index, const column_t *columns, int count, const char *const *texts, int chosen, int active)
{
	const int look = (chosen && active) ? LOOK_REVERSE : chosen ? LOOK_BOLD : 0, row = place->row + 2 + index;
	int i;

	screen_field(screen, row, place->col, place->cols, look, chosen ? ">" : "");
	for (i = 0; i < count; i++)
		screen_put(screen, row, place->col + 2 + columns[i].at, columns[i].width, look, texts[i]);
}

void list_none(screen_t *screen, const place_t *place, const char *text)
{
	if (place->rows > 2)
		screen_put(screen, place->row + 2, place->col + 2, place->cols - 2, 0, text);
}

/*
 * Texts of cells
 */

void list_add_status(words_t *out, const component_t *component, const char *name)
{
	const json_node_t *value = component ? component_value(component, name) : NULL;

	if (value && value->type != JSON_NULL && !(value->type == JSON_STRING && !value->text[0]))
		show_value(out, value, component_item(component, "status", name));
	else
		words_add(out, "-");
}

void list_add_moment(words_t *out, const component_t *component, const char *name, const char *none)
{
	const json_node_t *value = component_value(component, name);

	if (value && value->type == JSON_NUMBER)
		show_moment(out, strtod(value->text, NULL));
	else
		words_add(out, none);
}

void list_add_since(words_t *out, const component_t *component, const char *name)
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

/*
 * All values of a row
 */

void list_put_value(FILE *to, const char *name, const json_node_t *value, const json_node_t *item)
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

void list_put_component(FILE *to, const component_t *component)
{
	int i;

	for (i = 0; i < component->count; i++)
		list_put_value(to, component->values[i].name, component->values[i].doc.nodes, component_item(component, "status", component->values[i].name));
}

const json_node_t *list_event_item(const model_t *model, const happening_t *event, const char *name)
{
	const json_node_t *values, *n;
	char path[200];
	size_t len;
	const char *what = path_split(event->addr, &len);

	if (!what || len >= sizeof(path))
		return NULL;
	memcpy(path, event->addr, len);
	path[len] = '\0';
	values = json_get(component_item(model_find(model, path), "events", what), "values");
	for (n = values ? values->child : NULL; n && strcmp(text_of(n, "name"), name); n = n->next)
		;
	return n;
}

void list_add_event(words_t *out, const model_t *model, const happening_t *event)
{
	const json_node_t *n, *item;
	int count = 0;

	for (n = event->values.nodes ? event->values.nodes->child : NULL; n; n = n->next) {
		if (n->type == JSON_NULL || (n->type == JSON_STRING && !n->text[0]))
			continue;
		item = list_event_item(model, event, n->key);
		words_add(out, count++ ? ", " : "");
		words_add(out, n->key);
		words_add(out, " ");
		if (n->type == JSON_NUMBER && !strcmp(text_of(item, "type"), "time"))
			show_moment(out, strtod(n->text, NULL));
		else
			show_value(out, n, item);
	}
	if (!count)
		words_add(out, "-");
}

void list_put_event(FILE *to, const model_t *model, const happening_t *event)
{
	const json_node_t *n;

	for (n = event->values.nodes ? event->values.nodes->child : NULL; n; n = n->next)
		list_put_value(to, n->key, n, list_event_item(model, event, n->key));
}
