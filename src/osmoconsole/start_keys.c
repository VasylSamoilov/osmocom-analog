/* The dialogs that start and stop a program (app.h) */

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/print.h"
#include "app.h"

#define TAIL_BYTES	4000		/* of the output of a program that has failed */
#define STOP_S		3.0		/* after this time a program that does not end may be killed */

void start_open(app_t *app)
{
	app->start.radios_rc = radios_load(&app->start.radios, app->start.radios_file);
	app->start.field = START_LINE;
	dialog_start(app);
}

/* Take the next or the previous radio for a direction */
static void step_source(app_t *app, const char *side, char *key, size_t size, int step)
{
	source_t *list = calloc(SOURCES_MAX, sizeof(*list));
	int count;

	if (!list)
		return;
	count = start_sources(&app->start, &app->links, side, list);
	snprintf(key, size, "%s", list[(start_chosen(list, count, key) + step + count) % count].key);
	free(list);
}

static void run(app_t *app)
{
	char why[TEXT_MAX_BYTES], text[TEXT_MAX_BYTES];
	const started_t *started = NULL;
	args_t args;

	if (!start_compose(&app->start, &app->links, &args, why, sizeof(why)))
		started = start_run(&app->start, &args, why, sizeof(why));
	args_free(&args);
	if (!started) {
		snprintf(app->dialog.error, sizeof(app->dialog.error), "%s", why);
		return;
	}
	snprintf(text, sizeof(text), "%s is started, process %d.", started->program, (int)started->keeper.pid);
	dialog_close(app);
	app_status(app, LOOK_GREEN, text);
}

void start_key(app_t *app, enum key key, const char *text)
{
	start_t *start = &app->start;
	const int back = key == KEY_LEFT, on = key == KEY_RIGHT || (key == KEY_CHAR && text[0] == ' ');

	app->dialog.error[0] = '\0';
	if (key == KEY_ENTER) {
		input_trim(&start->line);
		run(app);
	} else if (key == KEY_DOWN || key == KEY_TAB) {
		start->field = (start->field == START_BUTTON) ? (key == KEY_TAB ? START_LINE : START_BUTTON) : start->field + 1;
	} else if (key == KEY_UP || key == KEY_BACK_TAB) {
		start->field = (start->field == START_LINE) ? START_LINE : start->field - 1;
	} else if (start->field == START_LINE) {
		input_key(&start->line, key, text);
	} else if (start->field == START_RX && (back || on)) {
		step_source(app, "rx", start->rx, sizeof(start->rx), back ? -1 : 1);
	} else if (start->field == START_TX && (back || on)) {
		step_source(app, "tx", start->tx, sizeof(start->tx), back ? -1 : 1);
	}
}

/*
 * Stop
 */

/* The program that is chosen, if this console has started it */
static started_t *chosen(app_t *app)
{
	const link_t *link = app_link(app);

	return (link && link->ready && !link->tcp) ? start_find(&app->start, atol(text_of(link->hello.nodes, "pid"))) : NULL;
}

void stop_open(app_t *app)
{
	const started_t *started = chosen(app);
	char title[LINK_ADDR_MAX];

	if (!started) {
		app_status(app, LOOK_YELLOW, "Only a program that was started in this console, since it was opened, is stopped here.");
		return;
	}
	snprintf(title, sizeof(title), "%s %s, process %d", (started->stop_at > 0.0 && link_time() - started->stop_at >= STOP_S) ? "Kill" : "Stop",
		started->program, (int)started->keeper.pid);
	dialog_stop(app, title, started->keeper.pid);
}

void stop_key(app_t *app, enum key key)
{
	started_t *started = start_find(&app->start, app->dialog.pid);
	char text[TEXT_MAX_BYTES];
	int late;

	if (key != KEY_ENTER)
		return;
	dialog_close(app);
	if (!started)
		return;
	late = started->stop_at > 0.0 && link_time() - started->stop_at >= STOP_S;
	kill(started->keeper.pid, late ? SIGKILL : SIGTERM);
	if (started->stop_at <= 0.0)
		started->stop_at = link_time();
	snprintf(text, sizeof(text), "%s is asked to end.", started->program);
	app_status(app, LOOK_YELLOW, text);
}

/* Take the colours out of a line of output: ESC [ <numbers> m */
static void strip_colours(char *line)
{
	char *to = line;
	size_t len;

	while (*line) {
		len = (line[0] == '\033' && line[1] == '[') ? 2 + strspn(line + 2, "0123456789;") : 0;
		if (len && line[len] == 'm')
			line += len + 1;
		else
			*to++ = *line++;
	}
	*to = '\0';
}

/* The output of a program that has failed, each line made harmless */
static void show_failure(app_t *app, const started_t *started, const char *title)
{
	char *tail = keeper_tail(&started->keeper, TAIL_BYTES), *text = NULL, *line, *rest = NULL;
	size_t len;
	FILE *to = open_memstream(&text, &len);

	if (!to) {
		free(tail);
		return;
	}
	for (line = tail ? strtok_r(tail, "\n", &rest) : NULL; line; line = strtok_r(NULL, "\n", &rest)) {
		strip_colours(line);
		answer_put(to, line);
		fputc('\n', to);
	}
	fprintf(to, "\nIts output is in %s\n", started->keeper.log);
	fclose(to);
	free(tail);
	dialog_text(app, title, text);
	app->dialog.top = app->dialog.lines = TAIL_BYTES;
}

int start_serve(app_t *app, const struct pollfd *fds, int count)
{
	started_t *started;
	char text[TEXT_MAX_BYTES];
	int changed = 0, wanted;

	while ((started = start_ended(&app->start, fds, count))) {
		changed = 1;
		wanted = !started->keeper.code || started->stop_at > 0.0;
		if (wanted)
			snprintf(text, sizeof(text), "%s has ended.", started->program);
		else if (started->keeper.code < 0)
			snprintf(text, sizeof(text), "%s was ended by signal %d", started->program, -started->keeper.code);
		else
			snprintf(text, sizeof(text), "%s has failed, exit status %d", started->program, started->keeper.code);
		app_status(app, wanted ? LOOK_GREEN : LOOK_RED, text);
		/* what the user types or reads now is not covered */
		if (!wanted && app->dialog.kind == DIALOG_NONE)
			show_failure(app, started, text);
		start_forget(started);
	}
	return changed;
}
