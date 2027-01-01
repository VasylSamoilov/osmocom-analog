/* The arguments of an action, typed or chosen in a form (app.h) */

#include <stdlib.h>
#include <string.h>
#include "../libconsole/layout.h"
#include "../libconsole/print.h"
#include "app.h"

int form_open(dialog_t *dialog)
{
	const json_node_t *args = json_get(dialog->meta.nodes, "args"), *n;
	int count = 0;

	for (n = args ? args->child : NULL; n; n = n->next)
		count++;
	dialog->fields = calloc((size_t)count + 1, sizeof(*dialog->fields));
	if (!dialog->fields)
		return -1;
	for (n = args ? args->child : NULL; n; n = n->next) {
		dialog->fields[dialog->field_count].meta = n;
		input_set(&dialog->fields[dialog->field_count++].input, text_of(n, "default"));
	}
	return 0;
}

void form_free(dialog_t *dialog)
{
	int i;

	for (i = 0; i < dialog->field_count; i++)
		input_free(&dialog->fields[i].input);
	free(dialog->fields);
	dialog->fields = NULL;
	dialog->field_count = 0;
}

void form_fill(dialog_t *dialog, const char *name, const char *value)
{
	int i;

	for (i = 0; i < dialog->field_count; i++) {
		if (!strcmp(text_of(dialog->fields[i].meta, "name"), name))
			input_set(&dialog->fields[i].input, value);
	}
}

/* 1 if the argument is sent: it differs from what the program takes without it. An empty one is a value only for a text */
static int is_given(const form_field_t *field)
{
	const char *value = input_text(&field->input);

	if (!value[0] && strcmp(text_of(field->meta, "type"), "string"))
		return 0;
	return strcmp(value, text_of(field->meta, "default")) != 0;
}

static void run(app_t *app)
{
	dialog_t *dialog = &app->dialog;
	link_t *link = app_link(app);
	json_out_t out = { 0 };
	int i;

	if (!link || app_busy(app))
		return;
	json_open(&out, NULL, '{');
	json_string(&out, "op", "do");
	json_string(&out, "addr", dialog->title);
	json_open(&out, "args", '{');
	for (i = 0; i < dialog->field_count; i++) {
		if (is_given(&dialog->fields[i]))
			json_string(&out, text_of(dialog->fields[i].meta, "name"), input_text(&dialog->fields[i].input));
	}
	json_close(&out, '}');
	json_close(&out, '}');
	json_newline(&out);
	dialog->error[0] = '\0';
	app_asked(app, FOR_ACTION, dialog->title, link_ask(link, ASK_USER, dialog->title, &out));
	dialog->waiting = app->asked.purpose == FOR_ACTION;
	json_free(&out);
}

/* Take the next or the previous choice of a field. 1: it has choices */
static int step_choice(dialog_t *dialog, form_field_t *field, int step)
{
	const int count = dialog_choices(dialog, field->meta, input_text(&field->input));

	if (count)
		input_set(&field->input, dialog->choices[(dialog->choice + step + count) % count]);
	return count > 0;
}

/* A key for the field with the cursor */
static void field_key(dialog_t *dialog, form_field_t *field, enum key key, const char *text)
{
	const int chosen = json_get(field->meta, "choices") || !strcmp(text_of(field->meta, "type"), "bool");

	if (!chosen)
		input_key(&field->input, key, text);
	else if (key == KEY_RIGHT || (key == KEY_CHAR && text[0] == ' '))
		step_choice(dialog, field, 1);
	else if (key == KEY_LEFT)
		step_choice(dialog, field, -1);
}

void form_key(app_t *app, enum key key, const char *text)
{
	dialog_t *dialog = &app->dialog;
	const int on_button = dialog->field == dialog->field_count;

	if (key == KEY_ENTER && on_button)
		run(app);
	else if (key == KEY_DOWN || key == KEY_TAB || key == KEY_ENTER)
		dialog->field = (key == KEY_TAB && on_button) ? 0 : layout_limit(dialog->field + 1, 0, dialog->field_count);
	else if (key == KEY_UP || key == KEY_BACK_TAB)
		dialog->field = layout_limit(dialog->field - 1, 0, dialog->field_count);
	else if (!on_button)
		field_key(dialog, &dialog->fields[dialog->field], key, text);
}
