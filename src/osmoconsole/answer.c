/* What the user has asked a program for, and its answer (app.h) */

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/print.h"
#include "../libconsole/request.h"
#include "../libconsole/text.h"
#include "app.h"

void answer_put(FILE *to, const char *text)
{
	char piece[TEXT_PIECE_MAX];
	int used, columns;

	while ((used = text_next(text, piece, &columns)) > 0) {
		fputs(piece, to);
		text += used;
	}
}

/* Show the answer as osmo-ctl prints it. empty: what is said when there is nothing in it.
 * short_line: one line that fits is shown above the keys, no window is opened for it */
static void show_answer(app_t *app, const json_node_t *answer, const char *empty, int short_line)
{
	char *text = NULL, line[TEXT_MAX_BYTES];
	size_t len;
	FILE *to = open_memstream(&text, &len);
	const print_t print = { .out = to, .notes = to, .text = answer_put };

	if (!to)
		return;
	print_answer(&print, answer);
	fclose(to);
	if (short_line && text && text[0] && strchr(text, '\n') == text + strlen(text) - 1 && text_columns(text) < app->screen.cols - 10) {
		text[strlen(text) - 1] = '\0';
		snprintf(line, sizeof(line), "Done: %.600s", text);
		free(text);
		app_status(app, LOOK_GREEN, line);
		return;
	}
	if (text && text[0]) {
		dialog_text(app, app->asked.title, text);
		return;
	}
	free(text);
	app_status(app, LOOK_GREEN, empty);
}

/* The notices of an answer behind a text */
static void add_notices(words_t *out, const json_node_t *answer)
{
	const json_node_t *notice = json_get(answer, "notice"), *n;

	if (notice && notice->text)
		words_join(out, "; ", notice->text);
	for (n = notice ? notice->child : NULL; n; n = n->next)
		words_join(out, "; ", n->text ? n->text : "");
}

/* Settings that were left out, with the reason */
static void add_settings(words_t *out, const json_node_t *list, const char *title)
{
	const json_node_t *n;

	for (n = list ? list->child : NULL; n; n = n->next) {
		words_join(out, (n == list->child) ? "; " : ", ", (n == list->child) ? title : "");
		words_add(out, text_of(n, "setting"));
		words_add(out, " (");
		words_add(out, text_of(n, "why"));
		words_add(out, ")");
	}
}

/* What config.save has done */
static void show_saved(app_t *app, const json_node_t *answer)
{
	const json_node_t *result = json_get(answer, "result"), *saved = json_get(result, "saved"), *n;
	char text[TEXT_MAX_BYTES] = "";
	words_t words = { text, sizeof(text), 0 };
	int count = 0, wins = 0;

	for (n = saved ? saved->child : NULL; n; n = n->next) {
		count++;
		wins += !strcmp(text_of(n, "command_line_wins"), "true");
	}
	snprintf(text, sizeof(text), "%d saved in %.400s", count, text_of(result, "file"));
	words.len = strlen(text);
	add_settings(&words, json_get(result, "not_saved"), "not saved: ");
	if (wins)
		words_join(&words, "; ", "the command line has other values for the next start");
	n = json_get(result, "not_saved");
	app_status(app, (n && n->child) ? LOOK_YELLOW : LOOK_GREEN, text);
}

static void show_set(app_t *app, const json_node_t *answer)
{
	const json_node_t *value = json_get(answer, "value");
	char text[TEXT_MAX_BYTES] = "";
	words_t words = { text, sizeof(text), 0 };
	link_t *link = links_find(&app->links, app->asked.program);

	if (link && value)
		model_take_value(&link->model, app->asked.title, value);
	words_add(&words, app->asked.title);
	if (value) {
		words_add(&words, " = ");
		show_value(&words, value, app->dialog.waiting ? app->dialog.meta.nodes : NULL);
	}
	if (!strcmp(text_of(answer, "applied"), "unchanged"))
		words_join(&words, "; ", "nothing has changed");
	add_notices(&words, answer);
	if (app->dialog.waiting)
		dialog_close(app);
	app_status(app, LOOK_GREEN, text);
}

/* The program does not do it: the reason is shown where the value was typed, or in the status line */
static void show_refusal(app_t *app, const json_node_t *answer)
{
	char text[TEXT_MAX_BYTES];

	snprintf(text, sizeof(text), "Refused: %s", text_of(answer, "reason")[0] ? text_of(answer, "reason") : text_of(answer, "error"));
	if (app->dialog.waiting) {
		app->dialog.waiting = 0;
		snprintf(app->dialog.error, sizeof(app->dialog.error), "%s", text);
	} else {
		app_status(app, LOOK_RED, text);
	}
}

void answer_take(app_t *app, const json_node_t *answer)
{
	const enum purpose purpose = app->asked.purpose;

	app->asked.purpose = FOR_NOTHING;
	app->status[0] = '\0';
	if (purpose == FOR_LINE && app->dialog.kind == DIALOG_NONE) {
		show_answer(app, answer, "Done.", 0);
	} else if (strcmp(text_of(answer, "ok"), "true")) {
		show_refusal(app, answer);
	} else if (purpose == FOR_SETTING) {
		show_set(app, answer);
	} else if (purpose == FOR_SAVE) {
		show_saved(app, answer);
	} else if (app->dialog.waiting) {
		dialog_close(app);
		show_answer(app, answer, "Done.", 1);
	} else {
		app_status(app, LOOK_GREEN, "Done.");
	}
}

int line_divide(char *line, char **words)
{
	char *to = line, quote;
	int count = 0;

	while (1) {
		while (isspace((unsigned char)*line))
			line++;
		if (!*line)
			return count;
		if (count == LINE_WORDS_MAX)
			return -1;
		words[count++] = to;
		for (quote = '\0'; *line && (quote || !isspace((unsigned char)*line)); line++) {
			if (*line == quote)
				quote = '\0';
			else if (!quote && (*line == '"' || *line == '\''))
				quote = *line;
			else
				*to++ = *line;
		}
		if (quote)
			return -1;
		if (*line)
			line++;
		*to++ = '\0';
	}
}

int answer_send_line(app_t *app, char *line)
{
	char *words[LINE_WORDS_MAX], *copy = strdup(line), text[TEXT_MAX_BYTES];
	const char *no_pair = NULL;
	link_t *link = app_link(app);
	json_out_t out = { 0 };
	int count = copy ? line_divide(copy, words) : -1, rc = -1;

	if (count < 0) {
		app_status(app, LOOK_RED, "A quote has no end, or the line has too many words.");
	} else if (count > 0 && link && !app_busy(app)) {
		rc = request_words(&out, words, count, &no_pair);
		if (rc == -ENOTSUP)
			snprintf(text, sizeof(text), "'%.100s' is not a request here.", words[0]);
		else if (no_pair)
			snprintf(text, sizeof(text), "'%.100s' is not <name>=<value>.", no_pair);
		else
			snprintf(text, sizeof(text), "%.100s: words are missing or too many.", words[0]);
		if (rc < 0)
			app_status(app, LOOK_RED, text);
		else
			app_asked(app, FOR_LINE, line, link_ask(link, ASK_USER, "", &out));
	}
	json_free(&out);
	free(copy);
	return (count == 0) ? 0 : rc;
}
