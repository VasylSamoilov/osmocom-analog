/* The page of a program: its components, and all that the selected one has (app.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/layout.h"
#include "../libconsole/print.h"
#include "app.h"
#include "items.h"

#define ALL_EVERY	86400.0		/* of all of a program: events, and what comes and goes, are told at once */
#define SHOWN_EVERY	0.5		/* of the values that are shown (s) */
#define UNSAVED_EVERY	1.0		/* of the number of unsaved settings (s) */
#define COLS_WIDE	100		/* from this width on the components are at the left, else above */

/* The panels of the page: first row or column and size */
typedef struct places {
	int	tree_rows, tree_cols;
	int	row, col, rows, cols;	/* of the values */
	int	detail_rows;		/* below them, 0: there is no room */
} places_t;

/*
 * The components
 */

/* The components that the filter leaves. Their number; the list is freed by the caller */
static int list_components(const app_t *app, const link_t *link, component_t ***list)
{
	const model_t *model = &link->model;
	const char *filter = input_text(&app->filter);
	component_t **shown = calloc((size_t)model->count + 1, sizeof(*shown));
	int i, count = 0;

	*list = shown;
	for (i = 0; shown && i < model->count; i++) {
		if (items_component_matches(model->components[i], filter))
			shown[count++] = model->components[i];
	}
	return count;
}

/* The selected component, NULL: there is none */
static component_t *select_component(app_t *app, component_t **shown, int count)
{
	const char **names = calloc((size_t)count + 1, sizeof(*names));
	int i, at;

	if (!names)
		return NULL;
	for (i = 0; i < count; i++)
		names[i] = shown[i]->path;
	at = choose_place(names, count, app->path, sizeof(app->path), &app->path_at);
	free(names);
	if (!count)
		app->path[0] = '\0';
	return (at < 0) ? NULL : shown[at];
}

/* How a component is written below the others: shifted for each one that it is part of, which is not written again */
static const char *tree_name(component_t *const *shown, int at, int *depth)
{
	const char *path = shown[at]->path, *name = path, *parent;
	int i;

	*depth = 0;
	/* a parent stands before all of its parts */
	for (i = 0; i < at; i++) {
		parent = shown[i]->path;
		if (!parent[0] || !path_below(path, parent) || strlen(parent) < (size_t)(name - path))
			continue;
		name = path + strlen(parent) + 1;
		(*depth)++;
	}
	return name;
}

static void draw_tree(app_t *app, int row, const places_t *places, component_t **shown, int count)
{
	const int rows = places->tree_rows - 1, active = app->panel == PANEL_COMPONENTS;
	const int top = layout_top(app->path_at, count, rows);
	char title[LINK_ADDR_MAX];
	const char *name;
	int i, depth, chosen;

	snprintf(title, sizeof(title), input_text(&app->filter)[0] ? "Components with '%.150s'" : "Components%s", input_text(&app->filter));
	draw_title(&app->screen, row, 0, places->tree_cols, active, title);
	for (i = 0; i < rows && top + i < count; i++) {
		chosen = top + i == app->path_at;
		name = tree_name(shown, top + i, &depth);
		screen_field(&app->screen, row + 1 + i, 0, places->tree_cols, (chosen && active) ? LOOK_REVERSE : 0, chosen ? ">" : "");
		screen_put(&app->screen, row + 1 + i, 2 + 2 * depth, places->tree_cols - 2 - 2 * depth, (chosen && active) ? LOOK_REVERSE : chosen ? LOOK_BOLD : 0, name);
	}
	if (!count)
		screen_put(&app->screen, row + 1, 2, places->tree_cols - 2, 0, "none");
}

/*
 * What the selected component has
 */

/* The selected row, NULL: there is none */
static const item_t *select_item(app_t *app, const item_t *items, int count)
{
	const char **names = calloc((size_t)count + 1, sizeof(*names));
	int i, at;

	if (!names)
		return NULL;
	for (i = 0; i < count; i++)
		names[i] = items[i].key;
	at = choose_place(names, count, app->row, sizeof(app->row), &app->row_at);
	free(names);
	return (at < 0) ? NULL : &items[at];
}

enum { COL_KIND, COL_NAME, COL_VALUE, COL_ABOUT, COLUMNS };

static void draw_item(app_t *app, int row, const places_t *places, const column_t *columns, const component_t *component, const item_t *item, const char *kind)
{
	const int chosen = !strcmp(item->key, app->row), active = app->panel == PANEL_VALUES;
	const int look = (chosen && active) ? LOOK_REVERSE : chosen ? LOOK_BOLD : 0;
	char value[TEXT_MAX_BYTES], about[TEXT_MAX_BYTES];
	const char *texts[COLUMNS] = { kind, item->name, value, about };
	words_t words = { value, sizeof(value), 0 };
	int i;

	items_value(&words, component, item);
	words = (words_t){ about, sizeof(about), 0 };
	items_about(&words, item);
	screen_field(&app->screen, row, places->col, places->cols, look, chosen ? ">" : "");
	for (i = 0; i < COLUMNS; i++)
		screen_put(&app->screen, row, places->col + 2 + columns[i].at, columns[i].width, look ? look : (i == COL_KIND || i == COL_ABOUT) ? LOOK_DIM : 0, texts[i]);
}

static void draw_items(app_t *app, const places_t *places, const component_t *component, const item_t *items, int count)
{
	column_t columns[COLUMNS] = {
		[COL_KIND] = { .min = 7, .rank = 4 },
		[COL_NAME] = { .min = 16, .share = 1, .rank = 1 },
		[COL_VALUE] = { .min = 14, .share = 6, .rank = 2 },
		[COL_ABOUT] = { .min = 14, .share = 5, .rank = 3 },
	};
	const int rows = places->rows - 1, top = layout_top(app->row_at, count, rows);
	char title[LINK_ADDR_MAX + 200];
	const char *help = text_of(component->about.nodes, "help");
	int i, at;

	snprintf(title, sizeof(title), "%s%s%s", component->path, help[0] ? ": " : "", help);
	draw_title(&app->screen, places->row, places->col, places->cols, app->panel == PANEL_VALUES, title);
	layout_columns(columns, COLUMNS, places->cols - 3);
	for (i = 0; i < rows && top + i < count; i++) {
		at = top + i;
		draw_item(app, places->row + 1 + i, places, columns, component, &items[at], (i == 0 || items[at].kind != items[at - 1].kind) ? items_kind_name(items[at].kind) : "");
	}
	if (!count)
		screen_put(&app->screen, places->row + 1, places->col + 2, places->cols - 2, 0, component->about.nodes ? "nothing" : "not described yet");
}

/* The selected row with its whole value */
static void draw_detail(app_t *app, const places_t *places, const component_t *component, const item_t *item)
{
	int row = places->row + places->rows, i;
	const int end = row + places->detail_rows, width = places->cols - 3;
	char title[LINK_ADDR_MAX], text[3][TEXT_MAX_BYTES * 4];
	words_t words;

	if (!places->detail_rows)
		return;
	snprintf(title, sizeof(title), "%s%s%s", component->path, item ? "." : "", item ? item->name : "");
	draw_title(&app->screen, row++, places->col, places->cols, 0, title);
	if (!item)
		return;
	words = (words_t){ text[0], sizeof(text[0]), 0 };
	items_value(&words, component, item);
	words = (words_t){ text[1], sizeof(text[1]), 0 };
	items_about(&words, item);
	words = (words_t){ text[2], sizeof(text[2]), 0 };
	items_details(&words, item);
	for (i = 0; i < 3 && row < end; i++) {
		if (text[i][0])
			row += draw_wrapped(&app->screen, row, places->col + 2, width, end - row, i ? 0 : LOOK_BOLD, text[i], 0);
	}
}

/*
 * The page
 */

static places_t place_panels(const screen_t *screen, int row, int rows)
{
	places_t p = { .tree_rows = rows, .tree_cols = screen->cols, .row = row, .cols = screen->cols, .rows = rows };

	if (screen->cols >= COLS_WIDE) {
		p.tree_cols = layout_limit(screen->cols / 4, 28, 44);
		p.col = p.tree_cols + 1;
		p.cols = screen->cols - p.col;
	} else {
		p.tree_rows = layout_limit(rows / 3, 3, rows);
		p.row = row + p.tree_rows;
		p.rows = rows - p.tree_rows;
	}
	p.detail_rows = (rows >= 14) ? layout_limit(rows / 4, 4, 10) : 0;
	p.rows -= p.detail_rows;
	return p;
}

static void draw_components(app_t *app, int row, int rows)
{
	static const char *const with_own[] = { "v", "own page", "r", "radio", "Enter", "edit", "Tab", "panel", "/", "filter", ":", "request", "S", "save", "Esc", "back", "?", "help", "q", "quit", NULL };
	const char *const *keys = with_own + 4;
	const link_t *link = app_link(app);
	const places_t places = place_panels(&app->screen, row, rows);
	component_t **shown, *component;
	const item_t *item;
	item_t *items;
	int count;

	if (link && link->ready && app_own_view(link) != VIEW_COMPONENTS)
		keys = with_own;
	else if (link && link->ready && radio_is(link))
		keys = with_own + 2;
	draw_keys(&app->screen, app->screen.rows - 1, keys);
	if (!link || !link->ready) {
		screen_put(&app->screen, row + 1, 2, app->screen.cols - 2, 0, !link ? "This program does not run." : link->reason[0] ? link->reason : "Connecting");
		return;
	}
	count = list_components(app, link, &shown);
	component = select_component(app, shown, count);
	draw_tree(app, row, &places, shown, count);
	free(shown);
	app->page_rows = ((app->panel == PANEL_VALUES) ? places.rows : places.tree_rows) - 1;
	if (!component)
		return;
	count = items_list(&link->model, component, input_text(&app->filter), &items);
	item = select_item(app, items, count);
	draw_items(app, &places, component, items, count);
	draw_detail(app, &places, component, item);
	free(items);
}

void program_draw(app_t *app, int row, int rows)
{
	switch (app_view(app)) {
	case VIEW_PAGER: pager_draw(app, row, rows); break;
	case VIEW_NETWORK: network_draw(app, row, rows); break;
	case VIEW_TELEPHONE: telephone_draw(app, row, rows); break;
	case VIEW_RADIO: radio_draw(app, row, rows); break;
	default: draw_components(app, row, rows); break;
	}
}

/* 1 if a question of this kind has no answer yet */
static int is_asked(const link_t *link, enum ask ask)
{
	int i;

	for (i = 0; i < link->question_count && link->questions[i].ask != ask; i++)
		;
	return i < link->question_count;
}

void program_describe(link_t *link)
{
	component_t *component;
	int i;

	/* the list describes them all */
	if (is_asked(link, ASK_LIST))
		return;
	for (i = 0; i < link->model.count && link->question_count < ASKED_MAX; i++) {
		component = link->model.components[i];
		if (component->about.nodes || component->asked)
			continue;
		component->asked = 1;
		link_ask_simple(link, ASK_DESCRIPTION, "list", component->path);
	}
}

void program_wants(const app_t *app, wants_t *wants)
{
	wants_add(wants, ALL_EVERY, "", "");
	wants_add(wants, UNSAVED_EVERY, "config", "changed");
	switch (app_view(app)) {
	case VIEW_PAGER: pager_wants(app_link(app), wants, SHOWN_EVERY); break;
	case VIEW_NETWORK: network_wants(app_link(app), wants, SHOWN_EVERY); break;
	case VIEW_RADIO: radio_wants(wants, SHOWN_EVERY); break;
	default:
		if (app->path[0])
			wants_add(wants, SHOWN_EVERY, app->path, "");
	}
}

/* 1 if the component has values that the program does not tell by itself, because they count time */
static int has_ticks(const component_t *component)
{
	const char *const lists[] = { "settings", "status" };
	const json_node_t *n;
	int i;

	for (i = 0; i < 2; i++) {
		for (n = component_items(component, lists[i]); n; n = n->next) {
			if (!strcmp(text_of(n, "ticks"), "true"))
				return 1;
		}
	}
	return 0;
}

void program_second(app_t *app)
{
	link_t *link = app_link(app);
	const component_t *component = link ? model_find(&link->model, app->path) : NULL;

	if (!link || !link->ready)
		return;
	program_describe(link);
	if (app_view(app) != VIEW_COMPONENTS) {
		if (is_asked(link, ASK_VALUES))
			return;
		if (app_view(app) == VIEW_PAGER)
			pager_second(app, link);
		else if (app_view(app) == VIEW_RADIO)
			radio_second(link);
		return;
	}
	if (component && has_ticks(component) && !is_asked(link, ASK_VALUES))
		link_ask_simple(link, ASK_VALUES, "get", component->path);
}

/*
 * Keys
 */

/* Enter on a row */
static void use_item(app_t *app, const component_t *component, const item_t *item)
{
	char addr[LINK_ADDR_MAX], value[TEXT_MAX_BYTES * 16], *text = NULL;
	words_t words = { value, sizeof(value), 0 };
	size_t len;
	FILE *to;

	snprintf(addr, sizeof(addr), "%s.%s", component->path, item->name);
	if (items_read_only(item)) {
		app_status(app, LOOK_YELLOW, "Read only: this setting counts only at the start of the program.");
	} else if (item->kind == ITEM_SETTING) {
		dialog_setting(app, addr, item->meta, component_value(component, item->name));
	} else if (item->kind == ITEM_ACTION) {
		dialog_action(app, addr, item->meta);
	} else {
		items_value(&words, component, item);
		to = open_memstream(&text, &len);
		if (!to)
			return;
		answer_put(to, value);
		fclose(to);
		dialog_text(app, addr, text);
	}
}

/* A key for the panel that has the keys: another row or Enter */
static void panel_key(app_t *app, enum key key, component_t **shown, int count, const link_t *link)
{
	const component_t *component = select_component(app, shown, count);
	const item_t *item;
	item_t *items;
	int place;

	if (!component)
		return;
	if (app->panel == PANEL_COMPONENTS) {
		if (key == KEY_ENTER)
			app->panel = PANEL_VALUES;
		place = choose_move(key, app->path_at, count, app->page_rows);
		if (place < 0)
			return;
		app->path_at = place;
		snprintf(app->path, sizeof(app->path), "%s", shown[place]->path);
		return;
	}
	count = items_list(&link->model, component, input_text(&app->filter), &items);
	item = select_item(app, items, count);
	if (item && key == KEY_ENTER)
		use_item(app, component, item);
	place = choose_move(key, app->row_at, count, app->page_rows);
	if (item && place >= 0) {
		app->row_at = place;
		snprintf(app->row, sizeof(app->row), "%s", items[place].key);
	}
	free(items);
}

static void go_back(app_t *app)
{
	if (app->panel == PANEL_VALUES)
		app->panel = PANEL_COMPONENTS;
	else if (input_text(&app->filter)[0])
		input_set(&app->filter, "");
	else
		app->page = PAGE_OVERVIEW;
}

static void save(app_t *app, link_t *link)
{
	if (!app_busy(app))
		app_asked(app, FOR_SAVE, "config.save", link_ask_simple(link, ASK_USER, "do", "config.save"));
}

/* Show this of the program, or again the page of its kind when that is shown already */
static void change_view(app_t *app, enum view view)
{
	app->view = (app->view == view) ? VIEW_OWN : view;
	app->panel = PANEL_COMPONENTS;
	app->list = 0;
	memset(app->chosen, 0, sizeof(app->chosen));
}

void program_key(app_t *app, enum key key, const char *text)
{
	link_t *link = app_link(app);
	const enum view view = app_view(app);
	component_t **shown;
	int count;

	if (key == KEY_ESC) {
		if (view == VIEW_COMPONENTS)
			go_back(app);
		else if (app->view == VIEW_RADIO)
			change_view(app, VIEW_RADIO);
		else
			app->page = PAGE_OVERVIEW;
		return;
	}
	if (!link || !link->ready)
		return;
	if (key == KEY_CHAR && text[0] == ':') {
		dialog_line(app);
		return;
	}
	if (view != VIEW_COMPONENTS && !(key == KEY_CHAR && (text[0] == 'v' || text[0] == 'r' || text[0] == 'S'))) {
		if (view == VIEW_PAGER)
			pager_key(app, key, text);
		else if (view == VIEW_NETWORK)
			network_key(app, key, text);
		else if (view == VIEW_TELEPHONE)
			telephone_key(app, key, text);
		else
			radio_key(app, key, text);
		return;
	}
	if (key == KEY_TAB || key == KEY_BACK_TAB)
		app->panel = (app->panel == PANEL_VALUES) ? PANEL_COMPONENTS : PANEL_VALUES;
	else if (key == KEY_CHAR && text[0] == '/')
		dialog_filter(app);
	else if (key == KEY_CHAR && text[0] == 'S')
		save(app, link);
	else if (key == KEY_CHAR && text[0] == 'l')
		hear_toggle(app, model_find(&link->model, app->path), 0);
	else if (key == KEY_CHAR && text[0] == 'r' && radio_is(link))
		change_view(app, VIEW_RADIO);
	else if (key == KEY_CHAR && text[0] == 'v' && app_own_view(link) != VIEW_COMPONENTS)
		change_view(app, VIEW_COMPONENTS);
	if (key == KEY_CHAR)
		return;
	count = list_components(app, link, &shown);
	panel_key(app, key, shown, count, link);
	free(shown);
}
