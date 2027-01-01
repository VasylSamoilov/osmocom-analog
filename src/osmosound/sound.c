/* The outputs and what is played there (sound.h)
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <errno.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../libcontrol/control.h"
#include "../liblogging/logging.h"
#include "card.h"
#include "sound.h"
#include "source.h"
#include "voice.h"

#define UNUSED		__attribute__((unused))
#define OUTS_MAX	32
#define PLAYS_MAX	16
#define ADDED_MAX	8		/* devices and settings of the command line */
#define READ_MAX	2048		/* floats at once */
#define CLOSE_AFTER	0.3		/* an output without a sound is closed (s) */
#define ANSWER_TIME	5.0		/* of a device that is opened (s) */
#define RETRY_AFTER	1.0		/* one that has failed is opened again (s) */
#define STOP_USEC	5000
#define STOP_STEPS	200		/* 1 s */
#define METER_TIME	0.5		/* of a peak level (s) */
#define ADDR_SIZE	200

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(struct_name, member), .unit = field_unit, .help = field_help }

/* The highest value of the last period, 1 is full scale */
typedef struct meter {
	double	now, last, since;
} meter_t;

typedef struct out_cfg {
	double	level;
	int	mute, rate;
} out_cfg_t;

enum out_state { OUT_CLOSED, OUT_OPENS, OUT_RUNS, OUT_FAILED };
static const char *const out_states[] = { "closed", "opening", "running", "failed", NULL };

typedef struct out {
	card_info_t		info;
	char			path[CARD_NAME + 20];
	control_component_t	c;
	control_option_t	options[4];
	char			key[CARD_NAME + 2];	/* "<id>=" in the options */
	out_cfg_t		cfg;
	enum out_state		state;
	char			why[160];
	card_t			*card;			/* NULL: closed */
	double			used_at, opened_at, failed_at;
	meter_t			meter;
	unsigned long		clipped, underruns;	/* underruns: of the time before the device was opened last */
	int			found;			/* by the last scan */
} out_t;

typedef struct play_cfg {
	double	level;
	int	mute;
} play_cfg_t;

typedef struct play {
	int			number;		/* 0: free */
	char			path[40];
	char			program[ADDR_SIZE], stream[ADDR_SIZE];
	control_component_t	c;
	play_cfg_t		cfg;
	out_t			*out;
	source_t		source;
	voice_t			voice;		/* not open until the rates of both sides are known */
	meter_t			meter;
	unsigned long		gaps, lost;	/* of the time before the voice was opened last */
} play_t;

static out_t *outs[OUTS_MAX];
static int out_count;
static play_t plays[PLAYS_MAX];
static int last_number;
static double time_now;

static char output[CARD_NAME] = "default";
static char added[ADDED_MAX][CARD_NAME];
static int added_count;
static struct { char setting[16], id[CARD_NAME], value[40]; } given[ADDED_MAX];
static int given_count;

static const control_component_t sound_component;

static double to_gain(double level)
{
	return pow(10.0, level / 20.0);
}

static double to_db(double value)
{
	return (value > 0.0) ? 20.0 * log10(value) : NAN;
}

static void meter_take(meter_t *meter, double peak)
{
	if (time_now - meter->since >= METER_TIME) {
		meter->last = meter->now;
		meter->now = 0.0;
		meter->since = time_now;
	}
	if (peak > meter->now)
		meter->now = peak;
}

static double meter_db(const meter_t *meter)
{
	return to_db((meter->now > meter->last) ? meter->now : meter->last);
}

/*
 * sound/out/<id>
 */

static const setting_t out_settings[] = {
	{ .name = "level", .type = SETTING_DOUBLE, .offset = offsetof(out_cfg_t, level), .def = 0.0, .min = -80.0, .max = 20.0, .range = SETTING_REFUSE, .unit = "dB", .help = "of all that is played here" },
	{ .name = "mute", .type = SETTING_BOOL, .offset = offsetof(out_cfg_t, mute), .def = 0.0, .help = "no sound, what is played goes on" },
	{ .name = "rate", .type = SETTING_INT, .offset = offsetof(out_cfg_t, rate), .def = 0.0, .min = 0.0, .max = 192000.0, .range = SETTING_REFUSE, .apply = SETTING_REINIT, .unit = "S/s",
	  .help = "sample rate asked of the device, 0: 48000; it takes the nearest one it has" },
	{ .name = NULL }
};

typedef struct out_status {
	char		name[120], device[CARD_NAME], why[160];
	int		state, sounds, rate_used, channels, own_clock;
	double		peak;
	unsigned long	clipped, underruns;
} out_status_t;

static const control_field_t out_fields[] = {
	FIELD(out_status_t, name, CONTROL_STRING, NULL, NULL),
	FIELD(out_status_t, device, CONTROL_STRING, NULL, "its name for ALSA"),
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(out_status_t, state), .choices = out_states,
	  .help = "closed: nothing is played, other programs can have it; opening: the device has not answered yet; failed: see why, it is tried again" },
	FIELD(out_status_t, why, CONTROL_STRING, NULL, "why it has failed"),
	FIELD(out_status_t, sounds, CONTROL_INT, NULL, "that are played here at the same time"),
	FIELD(out_status_t, rate_used, CONTROL_INT, "S/s", "sample rate of the device, unknown while it is closed"),
	FIELD(out_status_t, channels, CONTROL_INT, NULL, "of the device"),
	FIELD(out_status_t, own_clock, CONTROL_BOOL, NULL, "the device gives the pace; no: it has no clock and the one of the computer is used"),
	FIELD(out_status_t, peak, CONTROL_DOUBLE, "dBFS", "highest level of the last second, before it is cut off at 0"),
	FIELD(out_status_t, clipped, CONTROL_ULONG, "samples", "cut off, they were above full scale"),
	FIELD(out_status_t, underruns, CONTROL_ULONG, NULL, "times that the device had nothing to play"),
	{ .name = NULL }
};

static int count_sounds(const out_t *out)
{
	int i, count = 0;

	for (i = 0; i < PLAYS_MAX; i++)
		count += plays[i].number && plays[i].out == out;
	return count;
}

static void out_get_status(void *obj, void *status)
{
	const out_t *out = obj;
	out_status_t *s = status;
	const int runs = out->state == OUT_RUNS;

	snprintf(s->name, sizeof(s->name), "%s", out->info.name);
	snprintf(s->device, sizeof(s->device), "%s", out->info.device);
	snprintf(s->why, sizeof(s->why), "%s", (out->state == OUT_FAILED) ? out->why : "");
	s->state = out->state;
	s->sounds = count_sounds(out);
	s->rate_used = runs ? out->card->rate : 0;
	s->channels = runs ? out->card->channels : 0;
	s->own_clock = runs ? !out->card->unpaced : -1;
	s->peak = runs ? meter_db(&out->meter) : NAN;
	s->clipped = out->clipped;
	s->underruns = out->underruns + (out->card ? out->card->underruns : 0);
}

static void out_get_cfg(void *obj, void *cfg)
{
	*(out_cfg_t *)cfg = ((const out_t *)obj)->cfg;
}

static void voice_end(play_t *play)
{
	play->gaps += play->voice.gaps;
	voice_close(&play->voice);
}

static void out_state(out_t *out, enum out_state state)
{
	if (out->state == state)
		return;
	out->state = state;
	if (state == OUT_FAILED)
		LOGP(DSOUND, LOGL_NOTICE, "Output %s has failed: %s.\n", out->info.id, out->why);
	else if (state == OUT_RUNS)
		LOGP(DSOUND, LOGL_INFO, "Output %s is open with %d samples per second and %d channels.\n", out->info.id, out->card->rate, out->card->channels);
	else
		LOGP(DSOUND, LOGL_INFO, "Output %s is %s.\n", out->info.id, out_states[state]);
	control_changed_later(&out->c);
}

/* The sounds find the device again when it is open, maybe with another rate */
static void out_end_voices(const out_t *out)
{
	int i;

	for (i = 0; i < PLAYS_MAX; i++) {
		if (plays[i].number && plays[i].out == out)
			voice_end(&plays[i]);
	}
}

/* Ask the device to end; it is gone when its thread has ended */
static void out_close(out_t *out)
{
	if (!out->card || out->card->quit)
		return;
	out->card->quit = 1;
	out_end_voices(out);
	out_state(out, OUT_CLOSED);
}

static int out_apply(void *obj, const void *cfg, char UNUSED *why, size_t UNUSED len)
{
	out_t *out = obj;
	const out_cfg_t *c = cfg;
	const int reopen = c->rate != out->cfg.rate;

	out->cfg = *c;
	if (reopen)
		out_close(out);
	return 0;
}

/* All sounds added up; called by the thread of the device */
static void out_fill(void *arg, sample_t *const *samples, long count)
{
	out_t *out = arg;
	const double gain = out->cfg.mute ? 0.0 : to_gain(out->cfg.level), now = control_time();
	double peak = 0.0, value;
	play_t *play;
	long i;
	int k;

	for (k = 0; k < PLAYS_MAX; k++) {
		play = &plays[k];
		if (!play->number || play->out != out || !play->voice.size)
			continue;
		voice_mix(&play->voice, samples, (int)count, play->cfg.mute ? 0.0 : gain * to_gain(play->cfg.level), now);
		meter_take(&play->meter, play->voice.peak);
		play->voice.peak = 0.0;
	}
	for (i = 0; i < count; i++) {
		value = fmax(fabs(samples[0][i]), fabs(samples[1][i]));
		peak = fmax(peak, value);
		out->clipped += value > 1.0;
	}
	meter_take(&out->meter, peak);
}

static void out_open(out_t *out)
{
	out->card = card_start(out->info.device, out->cfg.rate, out_fill, out);
	out->opened_at = time_now;
	if (out->card) {
		if (out->state != OUT_FAILED)
			out_state(out, OUT_OPENS);
		return;
	}
	snprintf(out->why, sizeof(out->why), "no memory");
	out->failed_at = time_now;
	out_state(out, OUT_FAILED);
}

/* The thread of the device has ended */
static void out_ended(out_t *out)
{
	out_end_voices(out);
	out->underruns += out->card->underruns;
	if (!out->card->quit) {
		memcpy(out->why, out->card->why, sizeof(out->why));
		out->failed_at = time_now;
		out_state(out, OUT_FAILED);
	}
	card_free(out->card);
	out->card = NULL;
}

static void out_poll(out_t *out)
{
	if (count_sounds(out))
		out->used_at = time_now;
	if (out->card && out->card->state == CARD_ENDED)
		out_ended(out);
	if (!out->card) {
		if (out->used_at < time_now)
			out_state(out, OUT_CLOSED);
		else if (out->state != OUT_FAILED || time_now - out->failed_at > RETRY_AFTER)
			out_open(out);
	} else if (time_now - out->used_at > CLOSE_AFTER) {
		out_close(out);
		out_state(out, OUT_CLOSED);
	} else if (out->card->state == CARD_RUNS) {
		if (!out->card->quit)
			out_state(out, OUT_RUNS);
	} else if (time_now - out->opened_at > ANSWER_TIME) {
		snprintf(out->why, sizeof(out->why), "the device does not answer");
		out_state(out, OUT_FAILED);
	}
}

static out_t *out_find(const char *id)
{
	int i;

	for (i = 0; i < out_count; i++) {
		if (!strcmp(outs[i]->info.id, id))
			return outs[i];
	}
	return NULL;
}

/* The settings of the command line for this output */
static void out_take_given(out_t *out)
{
	char notice[200];
	int i;

	for (i = 0; i < given_count; i++) {
		if (!strcmp(given[i].id, out->info.id))
			setting_parse(setting_find(out_settings, given[i].setting), &out->cfg, given[i].value, notice, sizeof(notice));
	}
}

static void out_add(void UNUSED *arg, const card_info_t *info)
{
	out_t *out = out_find(info->id);

	if (out) {
		out->found = 1;
		return;
	}
	if (!info->plays || out_count == OUTS_MAX)
		return;
	out = calloc(1, sizeof(*out));
	if (!out)
		return;
	out->info = *info;
	out->found = 1;
	settings_defaults(out_settings, &out->cfg);
	out_take_given(out);
	snprintf(out->path, sizeof(out->path), "sound/out/%s", info->id);
	snprintf(out->key, sizeof(out->key), "%s=", info->id);
	out->options[0] = (control_option_t){ .setting = "level", .option = "output-level", .key = out->key };
	out->options[1] = (control_option_t){ .setting = "mute", .option = "output-mute", .key = out->key };
	out->options[2] = (control_option_t){ .setting = "rate", .option = "output-rate", .key = out->key };
	out->c = (control_component_t){
		.path = out->path, .help = "an output", .kind = "output", .obj = out,
		.settings = out_settings, .cfg_size = sizeof(out_cfg_t), .get_cfg = out_get_cfg, .apply = out_apply, .options = out->options,
		.status = out_fields, .status_size = sizeof(out_status_t), .get_status = out_get_status,
	};
	if (control_add(&out->c) < 0) {
		free(out);
		return;
	}
	outs[out_count++] = out;
}

/* Look for the devices of now. Those that are gone stay while something is played there. */
static void scan(void)
{
	card_info_t info;
	int i, k;

	for (i = 0; i < out_count; i++)
		outs[i]->found = 0;
	card_list(out_add, NULL);
	for (i = 0; i < added_count; i++) {
		memset(&info, 0, sizeof(info));
		info.plays = 1;
		memcpy(info.device, added[i], sizeof(info.device));
		memcpy(info.name, added[i], sizeof(added[i]));
		card_make_id(info.id, sizeof(info.id), added[i]);
		out_add(NULL, &info);
	}
	for (i = k = 0; i < out_count; i++) {
		if (outs[i]->found || count_sounds(outs[i]) || outs[i]->card) {
			outs[k++] = outs[i];
			continue;
		}
		control_remove(&outs[i]->c);
		free(outs[i]);
	}
	out_count = k;
}

/*
 * sound/plays/<n>
 */

static const setting_t play_settings[] = {
	{ .name = "level", .type = SETTING_DOUBLE, .offset = offsetof(play_cfg_t, level), .def = 0.0, .min = -80.0, .max = 20.0, .range = SETTING_REFUSE, .unit = "dB", .help = "of this sound among the others" },
	{ .name = "mute", .type = SETTING_BOOL, .offset = offsetof(play_cfg_t, mute), .def = 0.0, .help = "not heard" },
	{ .name = NULL }
};

typedef struct play_status {
	char		program[ADDR_SIZE], stream[ADDR_SIZE], output[CARD_NAME];
	int		state, rate, channels;
	double		peak, clock_ppm, delay;
	unsigned long	gaps, cut, lost;
} play_status_t;

enum play_state { PLAY_ASKED, PLAY_WAITS, PLAY_RUNS };
static const char *const play_states[] = { "asked", "waits", "plays", NULL };

static const control_field_t play_fields[] = {
	FIELD(play_status_t, program, CONTROL_STRING, NULL, "whose sound it is"),
	FIELD(play_status_t, stream, CONTROL_STRING, NULL, NULL),
	FIELD(play_status_t, output, CONTROL_STRING, NULL, NULL),
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(play_status_t, state), .choices = play_states,
	  .help = "asked: the program has not answered yet; waits: no sound comes, or the output is not open" },
	FIELD(play_status_t, rate, CONTROL_INT, "S/s", "of the sound as it comes"),
	FIELD(play_status_t, channels, CONTROL_INT, NULL, "of the sound"),
	FIELD(play_status_t, peak, CONTROL_DOUBLE, "dBFS", "highest level of the last second, as it is played"),
	FIELD(play_status_t, delay, CONTROL_DOUBLE, "ms", "of the buffer between the program and the device"),
	FIELD(play_status_t, clock_ppm, CONTROL_DOUBLE, "ppm", "the clock of the device against that of the program, it is evened out"),
	FIELD(play_status_t, gaps, CONTROL_ULONG, NULL, "times that no sound came"),
	FIELD(play_status_t, cut, CONTROL_ULONG, "samples", "left out, more came than the device takes"),
	FIELD(play_status_t, lost, CONTROL_ULONG, "samples", "lost on the way from the program"),
	{ .name = NULL }
};

static void play_get_status(void *obj, void *status)
{
	const play_t *play = obj;
	play_status_t *s = status;
	const int open = play->voice.size > 0;

	memcpy(s->program, play->program, sizeof(s->program));
	memcpy(s->stream, play->stream, sizeof(s->stream));
	snprintf(s->output, sizeof(s->output), "%s", play->out->info.id);
	s->state = (play->source.state == SOURCE_ASKED) ? PLAY_ASKED : (open && play->voice.flowing) ? PLAY_RUNS : PLAY_WAITS;
	s->rate = play->source.reader.rate;
	s->channels = play->source.reader.channels;
	s->peak = open ? meter_db(&play->meter) : NAN;
	s->delay = open ? 1000.0 * play->voice.fill / play->voice.out_rate : NAN;
	s->clock_ppm = (open && play->voice.flowing) ? voice_ppm(&play->voice) : NAN;
	s->gaps = play->gaps + play->voice.gaps;
	s->cut = play->voice.cut;
	s->lost = play->lost + (unsigned long)play->source.reader.lost;
}

static void play_get_cfg(void *obj, void *cfg)
{
	*(play_cfg_t *)cfg = ((const play_t *)obj)->cfg;
}

static int play_apply(void *obj, const void *cfg, char UNUSED *why, size_t UNUSED len)
{
	((play_t *)obj)->cfg = *(const play_cfg_t *)cfg;
	return 0;
}

typedef struct ended {
	int		sound;
	const char	*program, *stream, *why;
} ended_t;

static void play_end(play_t *play, const char *why)
{
	const ended_t ended = { play->number, play->program, play->stream, why };

	LOGP(DSOUND, LOGL_INFO, "Sound %d, %s %s: %s.\n", play->number, play->program, play->stream, why);
	control_event(&sound_component, "ended", &ended);
	control_remove(&play->c);
	voice_close(&play->voice);
	source_close(&play->source);
	play->number = 0;
	control_changed_later(&play->out->c);
}

static int run_stop(void *obj, const void UNUSED *args, json_out_t UNUSED *result, char UNUSED *why, size_t UNUSED len)
{
	play_end(obj, "stopped");
	return 0;
}

static const control_action_t play_actions[] = {
	{ .name = "stop", .help = "end it", .run = run_stop },
	{ .name = NULL }
};

static void play_poll(play_t *play)
{
	static float frames[READ_MAX];
	stream_reader_t *reader = &play->source.reader;
	const enum source_state before = play->source.state;
	size_t n;

	source_poll(&play->source, time_now);
	if (play->source.state != before)
		control_changed_later(&play->c);
	if (play->source.state == SOURCE_ENDED) {
		play_end(play, play->source.why);
		return;
	}
	if (play->source.state != SOURCE_RUNS || reader->channels < 1 || reader->channels > READ_MAX)
		return;
	if (!play->voice.size && play->out->state == OUT_RUNS && voice_open(&play->voice, reader->rate, reader->channels, play->out->card->rate) < 0) {
		play_end(play, "its sample rate cannot be converted");
		return;
	}
	while ((n = stream_read(reader, frames, (size_t)(READ_MAX / reader->channels))) > 0) {
		/* what comes while the output is closed is not heard later */
		if (play->voice.size)
			voice_give(&play->voice, frames, (int)n);
	}
}

/*
 * sound
 */

typedef struct sound_cfg {
	char	output[CARD_NAME];
} sound_cfg_t;

static const setting_t sound_settings[] = {
	{ .name = "output", .type = SETTING_STRING, .offset = offsetof(sound_cfg_t, output), .max = CARD_NAME, .range = SETTING_REFUSE, .def_text = "default", .help = "where a sound is played that names no output" },
	{ .name = NULL }
};

static const control_option_t sound_options[] = {
	{ .setting = "output", .option = "output" },
	{ .setting = NULL }
};

static void sound_get_cfg(void UNUSED *obj, void *cfg)
{
	memcpy(((sound_cfg_t *)cfg)->output, output, sizeof(output));
}

static int sound_apply(void UNUSED *obj, const void *cfg, char *why, size_t len)
{
	const sound_cfg_t *c = cfg;

	if (strcmp(c->output, output) && !out_find(c->output)) {
		snprintf(why, len, "there is no output '%s'", c->output);
		return -ENOENT;
	}
	memcpy(output, c->output, sizeof(output));
	return 0;
}

/* The outputs of this computer */
static void sound_limits(void UNUSED *obj, const setting_t UNUSED *s, control_limits_t *limits)
{
	json_out_t item = { 0 };
	int i;

	for (i = 0; i < out_count; i++) {
		json_reset(&item);
		json_string(&item, NULL, outs[i]->info.id);
		json_list_add(limits->choices, sizeof(limits->choices), &item);
	}
	json_free(&item);
}

typedef struct sound_status {
	int	outputs, sounds;
} sound_status_t;

static const control_field_t sound_fields[] = {
	FIELD(sound_status_t, outputs, CONTROL_INT, NULL, "of this computer"),
	FIELD(sound_status_t, sounds, CONTROL_INT, NULL, "that are played now"),
	{ .name = NULL }
};

static void sound_get_status(void UNUSED *obj, void *status)
{
	sound_status_t *s = status;
	int i;

	s->outputs = out_count;
	s->sounds = 0;
	for (i = 0; i < PLAYS_MAX; i++)
		s->sounds += plays[i].number != 0;
}

typedef struct play_args {
	char	program[ADDR_SIZE], stream[ADDR_SIZE], output[CARD_NAME];
	double	level;
} play_args_t;

static const setting_t play_args[] = {
	{ .name = "program", .type = SETTING_STRING, .offset = offsetof(play_args_t, program), .max = ADDR_SIZE, .range = SETTING_REFUSE, .help = "name of its control socket, as for osmo-ctl" },
	{ .name = "stream", .type = SETTING_STRING, .offset = offsetof(play_args_t, stream), .max = ADDR_SIZE, .range = SETTING_REFUSE, .help = "its address, <component>.<stream>" },
	{ .name = "output", .type = SETTING_STRING, .offset = offsetof(play_args_t, output), .max = CARD_NAME, .range = SETTING_REFUSE, .help = "one of sound/out, empty: that of the setting" },
	{ .name = "level", .type = SETTING_DOUBLE, .offset = offsetof(play_args_t, level), .min = -80.0, .max = 20.0, .range = SETTING_REFUSE, .unit = "dB", .help = "of this sound among the others" },
	{ .name = NULL }
};

static const control_required_t play_required[] = { { "program", NULL }, { "stream", NULL }, { NULL, NULL } };

static const control_field_t play_result[] = {
	{ .name = "sound", .type = CONTROL_INT, .help = "its number below sound/plays" },
	{ .name = NULL }
};

static void play_offer(play_t *play)
{
	snprintf(play->path, sizeof(play->path), "sound/plays/%d", play->number);
	play->c = (control_component_t){
		.path = play->path, .help = "a sound that is played", .kind = "sound", .obj = play, .not_own = 1,
		.settings = play_settings, .cfg_size = sizeof(play_cfg_t), .get_cfg = play_get_cfg, .apply = play_apply,
		.status = play_fields, .status_size = sizeof(play_status_t), .get_status = play_get_status, .actions = play_actions,
	};
	control_add(&play->c);
}

static int run_play(void UNUSED *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	const play_args_t *a = args;
	const char *id = a->output[0] ? a->output : output;
	out_t *out = out_find(id);
	play_t *play;
	int i, rc;

	if (!out) {
		snprintf(why, len, "there is no output '%s'", id);
		return -ENOENT;
	}
	for (i = 0; i < PLAYS_MAX && plays[i].number; i++)
		;
	if (i == PLAYS_MAX) {
		snprintf(why, len, "%d sounds are played, no more at the same time", PLAYS_MAX);
		return -EBUSY;
	}
	play = &plays[i];
	memset(play, 0, sizeof(*play));
	rc = source_open(&play->source, a->program, a->stream, control_time());
	if (rc < 0) {
		snprintf(why, len, "%s", play->source.why);
		return rc;
	}
	play->number = ++last_number;
	play->out = out;
	play->cfg.level = a->level;
	memcpy(play->program, a->program, sizeof(play->program));
	memcpy(play->stream, a->stream, sizeof(play->stream));
	play_offer(play);
	control_changed_later(&out->c);
	LOGP(DSOUND, LOGL_INFO, "Sound %d, %s %s on output %s.\n", play->number, play->program, play->stream, id);
	json_integer(result, "sound", play->number);
	return 0;
}

static int run_scan(void UNUSED *obj, const void UNUSED *args, json_out_t UNUSED *result, char UNUSED *why, size_t UNUSED len)
{
	scan();
	return 0;
}

static const control_action_t sound_actions[] = {
	{ .name = "play", .help = "play a stream of a program until it ends", .args = play_args, .args_size = sizeof(play_args_t), .required = play_required, .result = play_result, .run = run_play },
	{ .name = "scan", .help = "look for the devices again, after one was plugged in or out", .run = run_scan },
	{ .name = NULL }
};

static const control_field_t ended_fields[] = {
	FIELD(ended_t, sound, CONTROL_INT, NULL, "its number"),
	FIELD(ended_t, program, CONTROL_TEXT, NULL, NULL),
	FIELD(ended_t, stream, CONTROL_TEXT, NULL, NULL),
	FIELD(ended_t, why, CONTROL_TEXT, NULL, NULL),
	{ .name = NULL }
};

static const control_event_t sound_events[] = {
	{ .name = "ended", .help = "a sound is over", .fields = ended_fields },
	{ .name = NULL }
};

static const control_component_t sound_component = {
	.path = "sound", .help = "the sound devices of this computer",
	.settings = sound_settings, .cfg_size = sizeof(sound_cfg_t), .get_cfg = sound_get_cfg, .apply = sound_apply, .limits = sound_limits, .options = sound_options,
	.status = sound_fields, .status_size = sizeof(sound_status_t), .get_status = sound_get_status, .actions = sound_actions, .events = sound_events,
};

/*
 * coming and going
 */

int sound_set_output(const char *id)
{
	snprintf(output, sizeof(output), "%s", id);
	return 0;
}

int sound_add_device(const char *device)
{
	if (added_count == ADDED_MAX || strlen(device) >= CARD_NAME) {
		fprintf(stderr, "Too many devices, or the name of one is too long!\n");
		return -EINVAL;
	}
	snprintf(added[added_count++], CARD_NAME, "%s", device);
	return 0;
}

int sound_set_out(const char *setting, const char *text)
{
	const char *value = strrchr(text, '=');
	char notice[200] = "";
	out_cfg_t cfg;

	if (!value || value == text || value - text >= CARD_NAME || given_count == ADDED_MAX) {
		fprintf(stderr, "'%s': <output>=<%s> expected, %d at most!\n", text, setting, ADDED_MAX);
		return -EINVAL;
	}
	if (setting_parse(setting_find(out_settings, setting), &cfg, value + 1, notice, sizeof(notice)) < 0) {
		fprintf(stderr, "'%s': %s\n", text, notice);
		return -EINVAL;
	}
	snprintf(given[given_count].setting, sizeof(given[0].setting), "%s", setting);
	snprintf(given[given_count].id, sizeof(given[0].id), "%.*s", (int)(value - text), text);
	snprintf(given[given_count++].value, sizeof(given[0].value), "%s", value + 1);
	return 0;
}

void sound_start(void)
{
	scan();
	control_add(&sound_component);
	control_limit("sounds", PLAYS_MAX);
	if (!out_find(output))
		LOGP(DSOUND, LOGL_NOTICE, "There is no output '%s' now.\n", output);
}

int sound_poll(double now)
{
	int i, active = 0;

	time_now = now;
	for (i = 0; i < PLAYS_MAX; i++) {
		if (plays[i].number) {
			play_poll(&plays[i]);
			active = 1;
		}
	}
	for (i = 0; i < out_count; i++) {
		out_poll(outs[i]);
		active |= outs[i]->card != NULL;
	}
	return active;
}

void sound_stop(void)
{
	int i, k, open = 1;

	for (i = 0; i < PLAYS_MAX; i++) {
		if (plays[i].number)
			play_end(&plays[i], "osmo-sound ends");
	}
	/* a device that does not answer is not waited for */
	for (k = 0; open && k < STOP_STEPS; k++) {
		for (i = open = 0; i < out_count; i++) {
			out_close(outs[i]);
			open |= outs[i]->card && outs[i]->card->state != CARD_ENDED;
		}
		card_unlock();
		usleep(STOP_USEC);
		card_lock();
	}
	for (i = 0; i < out_count; i++) {
		if (outs[i]->card && outs[i]->card->state == CARD_ENDED)
			card_free(outs[i]->card);
		control_remove(&outs[i]->c);
		free(outs[i]);
	}
	out_count = 0;
	control_remove(&sound_component);
}
