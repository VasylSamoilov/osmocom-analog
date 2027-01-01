/* Sound: streams of the programs are heard, and a microphone is sent to them, by osmo-sound (app.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../libconsole/print.h"
#include "app.h"

#define SOUND		"osmo-sound"
#define START_TIME	5.0		/* until osmo-sound must run after it was started (s) */

static link_t *sound_link(const app_t *app)
{
	link_t *link = links_find(&app->links, SOUND);

	return (link && link->ready) ? link : NULL;
}

static const char *value_text(const component_t *component, const char *name)
{
	const json_node_t *value = component_value(component, name);

	return (value && value->text) ? value->text : "";
}

/* 1 if this component of osmo-sound plays, or sends to, a stream of the component at path of a program */
static int sound_of(const component_t *c, const char *program, const char *path, int sends)
{
	const char *stream = value_text(c, "stream");
	const size_t len = strlen(path);

	return !strncmp(c->path, sends ? "sound/sends/" : "sound/plays/", 12) && !strcmp(value_text(c, "program"), program)
		&& !strncmp(stream, path, len) && stream[len] == '.';
}

static int is_used(const app_t *app, const char *path, int sends)
{
	const link_t *sound = sound_link(app);
	int i, used = 0;

	for (i = 0; sound && i < sound->model.count; i++)
		used |= sound_of(sound->model.components[i], app->program, path, sends);
	return used;
}

void hear_add_state(words_t *out, const app_t *app, const component_t *component)
{
	if (is_used(app, component->path, 0))
		words_join(out, ", ", "heard");
	if (is_used(app, component->path, 1))
		words_join(out, ", ", "you speak");
}

void hear_add_count(words_t *out, const app_t *app)
{
	const link_t *sound = sound_link(app);
	const json_node_t *plays = sound ? model_value(&sound->model, "sound", "plays") : NULL;
	const json_node_t *sends = sound ? model_value(&sound->model, "sound", "sends") : NULL;

	if (plays && plays->text && strcmp(plays->text, "0")) {
		words_add(out, plays->text);
		words_add(out, " heard  ");
	}
	if (sends && sends->text && strcmp(sends->text, "0"))
		words_add(out, "microphone on  ");
}

/*
 * Asking osmo-sound
 */

static void asked_sound(app_t *app, const char *addr, long id)
{
	app_asked(app, FOR_ACTION, addr, id);
	snprintf(app->asked.program, sizeof(app->asked.program), "%s", SOUND);
}

/* Ask for the streams that wait */
static void ask_streams(app_t *app, link_t *sound)
{
	hear_t *hear = &app->hear;
	const char *addr = hear->sends ? "sound.send" : "sound.play";
	json_out_t out = { 0 };
	int i;

	for (i = 0; i < hear->count; i++) {
		json_reset(&out);
		json_open(&out, NULL, '{');
		json_string(&out, "op", "do");
		json_string(&out, "addr", addr);
		json_open(&out, "args", '{');
		json_string(&out, "program", hear->program);
		json_string(&out, "stream", hear->streams[i]);
		json_close(&out, '}');
		json_close(&out, '}');
		json_newline(&out);
		asked_sound(app, addr, link_ask(sound, ASK_USER, addr, &out));
	}
	json_free(&out);
	hear->program[0] = '\0';
}

static void start_sound(app_t *app)
{
	char why[TEXT_MAX_BYTES];
	args_t args;

	memset(&args, 0, sizeof(args));
	args_add(&args, SOUND);
	if (start_run(&app->start, &args, why, sizeof(why))) {
		app_status(app, LOOK_YELLOW, SOUND " is started for the sound.");
	} else {
		app->hear.program[0] = '\0';
		app_status(app, LOOK_RED, why);
	}
	args_free(&args);
}

/* Stop all sounds of this component. 0: there were none */
static int stop_sounds(app_t *app, const char *path, int sends)
{
	link_t *sound = sound_link(app);
	char addr[LINK_ADDR_MAX];
	int i, count = 0;

	for (i = 0; sound && i < sound->model.count; i++) {
		if (!sound_of(sound->model.components[i], app->program, path, sends))
			continue;
		snprintf(addr, sizeof(addr), "%.240s.stop", sound->model.components[i]->path);
		asked_sound(app, addr, link_ask_simple(sound, ASK_USER, "do", addr));
		count++;
	}
	return count;
}

static void add_stream(hear_t *hear, const component_t *component, const json_node_t *stream)
{
	if (hear->count < HEAR_STREAMS)
		snprintf(hear->streams[hear->count++], sizeof(hear->streams[0]), "%.150s.%.100s", component->path, text_of(stream, "name"));
}

/* A stream with a unit is a measurement, and iq are the samples of a radio */
static int is_sound(const json_node_t *stream, int sends)
{
	return is_to_program(stream) == sends && !text_of(stream, "unit")[0] && strcmp(text_of(stream, "name"), "iq");
}

/* Both sides of a call, of other components the first sound */
static void choose_streams(hear_t *hear, const component_t *component, int sends)
{
	const json_node_t *from = component_item(component, "streams", "from_phone"), *to = component_item(component, "streams", "to_phone"), *n;

	hear->count = 0;
	hear->sends = sends;
	if (!sends && from && to) {
		add_stream(hear, component, from);
		add_stream(hear, component, to);
		return;
	}
	for (n = component_items(component, "streams"); n && !hear->count; n = n->next) {
		if (is_sound(n, sends))
			add_stream(hear, component, n);
	}
}

void hear_toggle(app_t *app, const component_t *component, int sends)
{
	const link_t *link = app_link(app);
	hear_t *hear = &app->hear;

	if (!link || app_busy(app))
		return;
	if (component && stop_sounds(app, component->path, sends))
		return;
	hear->count = 0;
	if (component)
		choose_streams(hear, component, sends);
	if (!hear->count) {
		app_status(app, LOOK_YELLOW, sends ? "Choose a call to speak into." : "There is no sound here: choose a call or a receiver.");
		return;
	}
	if (link->tcp) {
		app_status(app, LOOK_YELLOW, "Only programs of this computer are heard here.");
		return;
	}
	snprintf(hear->program, sizeof(hear->program), "%s", link->name);
	hear->since = link_time();
	if (!sound_link(app))
		start_sound(app);
}

/*
 * What osmo-sound tells
 */

/* Tell why a sound has ended, unless it was stopped or its call is over */
static void tell_ends(app_t *app, const link_t *sound)
{
	const model_t *model = &sound->model;
	const happening_t *event;
	char text[TEXT_MAX_BYTES];
	const char *why;
	int i;

	for (i = 0; i < model->event_count; i++) {
		event = &model->events[i];
		if (event->number <= app->hear.last_event || strcmp(event->addr, "sound.ended"))
			continue;
		app->hear.last_event = event->number;
		why = text_of(event->values.nodes, "why");
		if (!strcmp(why, "stopped") || !strcmp(why, "the stream has ended") || !strcmp(why, "the program has ended"))
			continue;
		snprintf(text, sizeof(text), "No sound of %.200s: %.300s", text_of(event->values.nodes, "stream"), why);
		app_status(app, LOOK_RED, text);
	}
}

/* Tell of a device that is needed and has failed, once */
static void tell_devices(app_t *app, const link_t *sound)
{
	const component_t *c;
	char text[sizeof(app->hear.told)] = "";
	int i;

	for (i = 0; i < sound->model.count && !text[0]; i++) {
		c = sound->model.components[i];
		if ((!strncmp(c->path, "sound/out/", 10) || !strncmp(c->path, "sound/in/", 9)) && !strcmp(value_text(c, "state"), "failed"))
			snprintf(text, sizeof(text), "No sound, %.80s: %.100s", c->path, value_text(c, "why"));
	}
	if (text[0] && strcmp(text, app->hear.told))
		app_status(app, LOOK_RED, text);
	memcpy(app->hear.told, text, sizeof(text));
}

void hear_serve(app_t *app)
{
	hear_t *hear = &app->hear;
	link_t *sound = sound_link(app);
	const long pid = sound ? atol(text_of(sound->hello.nodes, "pid")) : 0;

	if (pid != hear->pid) {
		hear->pid = pid;
		hear->last_event = sound ? model_last_event(&sound->model) : 0;
		hear->told[0] = '\0';
	}
	if (sound) {
		tell_ends(app, sound);
		tell_devices(app, sound);
		if (hear->program[0])
			ask_streams(app, sound);
	} else if (hear->program[0] && link_time() - hear->since > START_TIME) {
		hear->program[0] = '\0';
		app_status(app, LOOK_RED, SOUND " does not run.");
	}
}

void hear_wants(const link_t *link, wants_t *wants, double every)
{
	if (!strcmp(link->name, SOUND))
		wants_add(wants, every, "sound", "");
}
