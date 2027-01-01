/* What all pages of the console share (app.h) */

#include <stdio.h>
#include <string.h>
#include <time.h>
#include "../libconsole/print.h"
#include "../libconsole/socket.h"
#include "../libconsole/text.h"
#include "app.h"

#define FRAME_ROWS	4		/* header, tabs, status and keys */
#define HASH_FACTOR	1000003UL	/* a prime above all values of a byte */
#define CLOCK_COLS	8		/* "HH:MM:SS" */
#define CALLS_EVERY	0.5		/* of the calls of a telephone (s) */

void app_init(app_t *app, const char *dir)
{
	memset(app, 0, sizeof(*app));
	links_init(&app->links, dir);
}

void app_free(app_t *app)
{
	dialog_close(app);
	input_free(&app->filter);
	start_free(&app->start);
	links_free(&app->links);
	screen_free(&app->screen);
}

link_t *app_link(const app_t *app)
{
	return links_find(&app->links, app->program);
}

enum view app_own_view(const link_t *link)
{
	if (network_is(link))
		return VIEW_NETWORK;
	if (pager_is(link))
		return VIEW_PAGER;
	if (telephone_is(link))
		return VIEW_TELEPHONE;
	/* a program that is only there for the radio */
	return (!strcmp(text_of(link->hello.nodes, "kind"), "backend") && radio_is(link)) ? VIEW_RADIO : VIEW_COMPONENTS;
}

enum view app_view(const app_t *app)
{
	const link_t *link = app_link(app);

	if (app->page != PAGE_PROGRAM || !link || !link->ready)
		return VIEW_COMPONENTS;
	if (app->view == VIEW_RADIO && !radio_is(link))
		return app_own_view(link);
	return (app->view == VIEW_OWN) ? app_own_view(link) : app->view;
}

void app_status(app_t *app, int look, const char *text)
{
	snprintf(app->status, sizeof(app->status), "%s", text);
	app->status_look = look;
}

void app_open(app_t *app, const char *name)
{
	if (!strcmp(app->program, name) && app->page == PAGE_PROGRAM)
		return;
	if (strcmp(app->program, name)) {
		app->path[0] = app->row[0] = '\0';
		app->path_at = app->row_at = 0;
		app->view = VIEW_OWN;
		app->list = 0;
		memset(app->chosen, 0, sizeof(app->chosen));
		input_set(&app->filter, "");
	}
	snprintf(app->program, sizeof(app->program), "%s", name);
	app->page = PAGE_PROGRAM;
	app->panel = PANEL_COMPONENTS;
}

/*
 * The frame around the pages
 */

static int count_running(const links_t *links)
{
	int i, count = 0;

	for (i = 0; i < links->count; i++)
		count += links->list[i]->ready;
	return count;
}

/* The program of the page, its version, process and unsaved settings */
static void add_program(words_t *out, const app_t *app)
{
	const link_t *link = app_link(app);
	const char *changed;

	words_add(out, app->program);
	if (!link || !link->ready)
		return;
	if (link->late)
		words_add(out, " does not answer,");
	words_add(out, " ");
	words_add(out, text_of(link->hello.nodes, "version"));
	words_add(out, ", process ");
	words_add(out, text_of(link->hello.nodes, "pid"));
	changed = model_value(&link->model, "config", "changed") ? model_value(&link->model, "config", "changed")->text : NULL;
	if (changed && strcmp(changed, "0")) {
		words_add(out, ", ");
		words_add(out, changed);
		words_add(out, " not saved");
	}
}

static void draw_header(app_t *app)
{
	const int cols = app->screen.cols;
	words_t sounds;
	const time_t now = link_second();
	char left[TEXT_MAX_BYTES] = "", right[120] = "";
	words_t words = { left, sizeof(left), 0 };
	struct tm tm;
	int width;

	words_add(&words, " osmocom console");
	if (app->page == PAGE_PROGRAM) {
		words_add(&words, "  ");
		add_program(&words, app);
	}
	sounds = (words_t){ right, sizeof(right) / 2, 0 };
	hear_add_count(&sounds, app);
	snprintf(right + strlen(right), sizeof(right) - strlen(right), "%d running  ", count_running(&app->links));
	if (localtime_r(&now, &tm))
		strftime(right + strlen(right), sizeof(right) - strlen(right), "%H:%M:%S ", &tm);
	width = cols - text_columns(right) - 1;
	/* the clock stays longer than the number of programs */
	if (text_columns(left) > width) {
		memmove(right, right + strlen(right) - CLOCK_COLS - 1, CLOCK_COLS + 2);
		width = cols - CLOCK_COLS - 2;
	}
	screen_field(&app->screen, 0, 0, cols, LOOK_REVERSE | LOOK_BOLD, "");
	screen_put(&app->screen, 0, 0, width, LOOK_REVERSE | LOOK_BOLD, left);
	screen_put(&app->screen, 0, cols - text_columns(right), text_columns(right), LOOK_REVERSE | LOOK_BOLD, right);
}

/* A tab and the place behind it */
static int draw_tab(app_t *app, int col, int number, const char *name, int current)
{
	char text[NAME_MAX_BYTES + 20];

	if (number <= 9)
		snprintf(text, sizeof(text), "%s%d %s%s", current ? "[" : " ", number, name, current ? "]" : " ");
	else
		snprintf(text, sizeof(text), "%s%s%s", current ? "[" : " ", name, current ? "]" : " ");
	return col + screen_put(&app->screen, 1, col, app->screen.cols - col, current ? LOOK_BOLD : 0, text) + 1;
}

/* The pages: the first tab that is shown is chosen so that the current one is seen */
static void draw_tabs(app_t *app)
{
	int i, col, first = 0, current = -1, need = 0;

	for (i = 0; app->page == PAGE_PROGRAM && i < app->links.count; i++) {
		if (!strcmp(app->links.list[i]->name, app->program))
			current = i;
	}
	for (i = current; i >= 0; i--) {
		need += text_columns(app->links.list[i]->name) + 5;
		if (need > app->screen.cols - 15 && i < current) {
			first = i + 1;
			break;
		}
	}
	col = draw_tab(app, 0, 0, "Overview", app->page == PAGE_OVERVIEW);
	for (i = first; i < app->links.count && col < app->screen.cols; i++)
		col = draw_tab(app, col, i + 1, app->links.list[i]->name, i == current);
}

/* The line above the keys: what has just been said, and a call that rings */
static void draw_status(app_t *app)
{
	screen_t *screen = &app->screen;
	char text[TEXT_MAX_BYTES];
	const char *caller;
	int i, width;

	screen_put(screen, screen->rows - 2, 1, screen->cols - 2, app->status_look, app->status);
	for (i = 0; i < app->links.count; i++) {
		caller = app->links.list[i]->ready ? telephone_rings(app->links.list[i]) : NULL;
		if (!caller)
			continue;
		if (i < 9)
			snprintf(text, sizeof(text), " Call from %.40s: key %d ", caller, i + 1);
		else
			snprintf(text, sizeof(text), " Call from %.40s ", caller);
		width = layout_limit(text_columns(text), 0, screen->cols / 2);
		screen_put(screen, screen->rows - 2, screen->cols - width, width, LOOK_YELLOW | LOOK_BOLD, text);
		return;
	}
}

void app_draw(app_t *app)
{
	screen_t *screen = &app->screen;

	screen_clear(screen);
	if (screen->rows < ROWS_LEAST || screen->cols < COLS_LEAST) {
		screen_put(screen, 0, 0, screen->cols, 0, "too small");
		return;
	}
	draw_header(app);
	draw_tabs(app);
	if (app->page == PAGE_PROGRAM)
		program_draw(app, 2, screen->rows - FRAME_ROWS);
	else
		overview_draw(app, 2, screen->rows - FRAME_ROWS);
	draw_status(app);
	dialog_draw(app);
}

/*
 * The programs
 */

/* A number for what is wanted of a program, so that it is chosen anew only when it can be another */
static unsigned long wanted_for(const app_t *app, const link_t *link)
{
	const char *p;
	unsigned long hash = link->model.shape * 4UL + 1 + (unsigned long)app->page;

	if (app->page == PAGE_PROGRAM) {
		hash = hash * HASH_FACTOR + !strcmp(link->name, app->program);
		hash = hash * HASH_FACTOR + (unsigned long)app_view(app);
		for (p = app->path; *p; p++)
			hash = hash * HASH_FACTOR + (unsigned char)*p;
	}
	return hash ? hash : 1;
}

void app_subscribe(app_t *app)
{
	unsigned long key;
	wants_t wants;
	link_t *link;
	int i;

	hear_serve(app);
	for (i = 0; i < app->links.count; i++) {
		link = app->links.list[i];
		key = wanted_for(app, link);
		if (!link->ready || link->held_for == key)
			continue;
		memset(&wants, 0, sizeof(wants));
		/* a call that rings is told on every page */
		telephone_wants(link, &wants, CALLS_EVERY);
		hear_wants(link, &wants, CALLS_EVERY);
		if (app->page == PAGE_OVERVIEW)
			overview_wants(link, &wants);
		else if (!strcmp(link->name, app->program)) {
			program_wants(app, &wants);
			program_describe(link);
		}
		link_want(link, &wants);
		link->held_for = key;
		wants_free(&wants);
	}
}

int app_busy(app_t *app)
{
	if (app->asked.purpose == FOR_NOTHING || app->asked.late)
		return 0;
	app_status(app, LOOK_YELLOW, "The program has not answered the last request yet.");
	return 1;
}

void app_asked(app_t *app, enum purpose purpose, const char *title, long id)
{
	asked_t *asked = &app->asked;

	asked->purpose = FOR_NOTHING;
	if (id < 0) {
		app_status(app, LOOK_RED, "The program does not take requests.");
		return;
	}
	asked->purpose = purpose;
	asked->id = id;
	asked->since = link_time();
	asked->late = 0;
	snprintf(asked->program, sizeof(asked->program), "%s", app->program);
	snprintf(asked->title, sizeof(asked->title), "%s", title);
}

/* A connection has ended: no answer comes any more, and its page is left */
static void take_end(app_t *app, const link_t *link)
{
	char text[TEXT_MAX_BYTES];

	if (!strcmp(link->name, app->asked.program))
		app->asked.purpose = FOR_NOTHING;
	if (strcmp(link->name, app->program) || app->page != PAGE_PROGRAM)
		return;
	if (app->dialog.kind != DIALOG_TEXT)
		dialog_close(app);
	app->page = PAGE_OVERVIEW;
	snprintf(text, sizeof(text), "%s: %s", link->name, link->reason);
	app_status(app, LOOK_RED, text);
}

void app_told(void *arg, link_t *link, long id, const json_node_t *answer)
{
	app_t *app = arg;

	if (!answer)
		take_end(app, link);
	else if (app->asked.purpose != FOR_NOTHING && app->asked.id == id && !strcmp(app->asked.program, link->name))
		answer_take(app, answer);
}

int app_second(app_t *app)
{
	if (app->page == PAGE_PROGRAM)
		program_second(app);
	else
		overview_second(app);
	if (app->asked.purpose == FOR_NOTHING || app->asked.late || link_time() - app->asked.since < LINK_LATE)
		return 0;
	app->asked.late = 1;
	app_status(app, LOOK_RED, "No answer of the program yet.");
	return 1;
}

/*
 * Keys
 */

/* The keys that mean the same on every page. 1: it was one of them */
static int common_key(app_t *app, enum key key, const char *text)
{
	if (key != KEY_CHAR)
		return 0;
	if (text[0] == 'q')
		app->quit = 1;
	else if (text[0] == '?')
		help_show(app);
	else if (text[0] == 'n')
		start_open(app);
	else if (text[0] == 'X')
		stop_open(app);
	else if (text[0] == '0')
		app->page = PAGE_OVERVIEW;
	else if (text[0] >= '1' && text[0] <= '9' && text[0] - '1' < app->links.count)
		app_open(app, app->links.list[text[0] - '1']->name);
	else
		return 0;
	return 1;
}

void app_key(app_t *app, enum key key, const char *text)
{
	if (app->dialog.kind != DIALOG_NONE) {
		dialog_key(app, key, text);
		return;
	}
	/* a paste belongs into a line that is typed */
	if (key == KEY_PASTED)
		return;
	app->status[0] = '\0';
	if (common_key(app, key, text))
		return;
	if (app->page == PAGE_PROGRAM)
		program_key(app, key, text);
	else
		overview_key(app, key, text);
}
