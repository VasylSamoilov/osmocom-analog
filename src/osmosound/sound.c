/* The outputs and inputs, what is played and what is sent to other programs (sound.h)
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
#define DEVICES_MAX	32
#define LINKS_MAX	16
#define ADDED_MAX	8		/* devices and settings of the command line */
#define READ_MAX	2048		/* floats at once */
#define CLOSE_AFTER	0.3		/* a device without a sound is closed (s) */
#define ANSWER_TIME	5.0		/* of a device that is opened (s) */
#define RETRY_AFTER	1.0		/* one that has failed is opened again (s) */
#define PLAY_BUFFER	0.060		/* parts of 20 ms of a program may be late by two of them (s) */
#define SEND_BUFFER	0.030		/* the parts of a device are short (s) */
#define SEND_MAX	0.050		/* written at once to a program, more was lost by a stop of this one (s) */
#define STOP_USEC	5000
#define STOP_STEPS	200		/* 1 s */
#define CHANNELS_MAX	32		/* of a stream */
#define FULL_SCALE	0.9999		/* of an input with 16 bits */
#define METER_TIME	0.5		/* of a peak level (s) */
#define ADDR_SIZE	200

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(struct_name, member), .unit = field_unit, .help = field_help }

/* The highest value of the last period, 1 is full scale */
typedef struct meter {
	double	now, last, since;
} meter_t;

typedef struct device_cfg {
	double	level;
	int	mute, rate;
} device_cfg_t;

enum device_state { DEVICE_CLOSED, DEVICE_OPENS, DEVICE_RUNS, DEVICE_FAILED };
static const char *const device_states[] = { "closed", "opening", "running", "failed", NULL };

typedef struct device {
	card_info_t		info;
	int			records;		/* an input */
	char			path[CARD_NAME + 20];
	control_component_t	c;
	control_option_t	options[4];
	char			key[CARD_NAME + 2];	/* "<id>=" in the options */
	device_cfg_t		cfg;
	enum device_state	state;
	char			why[160];
	card_t			*card;			/* NULL: closed */
	double			used_at, opened_at, failed_at;
	meter_t			meter;
	unsigned long		clipped, late;		/* late: of the time before the device was opened last */
	int			found;			/* by the last scan */
} device_t;

typedef struct link_cfg {
	double	level;
	int	mute;
} link_cfg_t;

typedef struct link {
	int			number;		/* 0: free */
	char			path[40];
	char			program[ADDR_SIZE], stream[ADDR_SIZE];
	control_component_t	c;
	link_cfg_t		cfg;
	device_t		*device;
	source_t		source;
	voice_t			voice;		/* not open until the rates of both sides are known */
	meter_t			meter;
	unsigned long		gaps;		/* of the time before the voice was opened last */
	double			begun, written;	/* to a program: the time of its first frame (s), frames since then */
} link_t;

static device_t *devices[DEVICES_MAX];
static int device_count;
static link_t links[LINKS_MAX];
static int last_number;
static double time_now;

/* Where a sound is played and taken from that names none: [1]: the input */
static char standard[2][CARD_NAME] = { "default", "default" };
static char added[ADDED_MAX][CARD_NAME];
static int added_count;
static struct { int records; char setting[16], id[CARD_NAME], value[40]; } given[ADDED_MAX];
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
 * sound/out/<id>, sound/in/<id>
 */

static const setting_t device_settings[] = {
	{ .name = "level", .type = SETTING_DOUBLE, .offset = offsetof(device_cfg_t, level), .def = 0.0, .min = -80.0, .max = 20.0, .range = SETTING_REFUSE, .unit = "dB", .help = "of all sounds here" },
	{ .name = "mute", .type = SETTING_BOOL, .offset = offsetof(device_cfg_t, mute), .def = 0.0, .help = "silence, the sounds go on" },
	{ .name = "rate", .type = SETTING_INT, .offset = offsetof(device_cfg_t, rate), .def = 0.0, .min = 0.0, .max = 192000.0, .range = SETTING_REFUSE, .apply = SETTING_REINIT, .unit = "S/s",
	  .help = "sample rate asked of the device, 0: 48000; it takes the nearest one it has" },
	{ .name = NULL }
};

typedef struct device_status {
	char		name[120], device[CARD_NAME], why[160];
	int		state, sounds, rate_used, channels, own_clock;
	double		peak;
	unsigned long	clipped, late;
} device_status_t;

static const control_field_t device_fields[] = {
	FIELD(device_status_t, name, CONTROL_STRING, NULL, NULL),
	FIELD(device_status_t, device, CONTROL_STRING, NULL, "its name for ALSA"),
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(device_status_t, state), .choices = device_states,
	  .help = "closed: nothing uses it, other programs can have it; opening: the device has not answered yet; failed: see why, it is tried again" },
	FIELD(device_status_t, why, CONTROL_STRING, NULL, "why it has failed"),
	FIELD(device_status_t, sounds, CONTROL_INT, NULL, "that are played or taken here at the same time"),
	FIELD(device_status_t, rate_used, CONTROL_INT, "S/s", "sample rate of the device, unknown while it is closed"),
	FIELD(device_status_t, channels, CONTROL_INT, NULL, "of the device"),
	FIELD(device_status_t, own_clock, CONTROL_BOOL, NULL, "the device gives the pace; no: it has no clock and the one of the computer is used"),
	FIELD(device_status_t, peak, CONTROL_DOUBLE, "dBFS", "highest level of the last second; an output is cut off at 0"),
	FIELD(device_status_t, clipped, CONTROL_ULONG, "samples", "above full scale of an output and cut off, or at full scale of an input"),
	FIELD(device_status_t, late, CONTROL_ULONG, NULL, "times that the device had nothing to play, or that it was not read in time"),
	{ .name = NULL }
};

static int count_sounds(const device_t *device)
{
	int i, count = 0;

	for (i = 0; i < LINKS_MAX; i++)
		count += links[i].number && links[i].device == device;
	return count;
}

static void device_get_status(void *obj, void *status)
{
	const device_t *device = obj;
	device_status_t *s = status;
	const int runs = device->state == DEVICE_RUNS;

	snprintf(s->name, sizeof(s->name), "%s", device->info.name);
	snprintf(s->device, sizeof(s->device), "%s", device->info.device);
	snprintf(s->why, sizeof(s->why), "%s", (device->state == DEVICE_FAILED) ? device->why : "");
	s->state = device->state;
	s->sounds = count_sounds(device);
	s->rate_used = runs ? device->card->rate : 0;
	s->channels = runs ? device->card->channels : 0;
	s->own_clock = runs ? !device->card->unpaced : -1;
	s->peak = runs ? meter_db(&device->meter) : NAN;
	s->clipped = device->clipped;
	s->late = device->late + (device->card ? device->card->underruns : 0);
}

static void device_get_cfg(void *obj, void *cfg)
{
	*(device_cfg_t *)cfg = ((const device_t *)obj)->cfg;
}

static void voice_end(link_t *link)
{
	link->gaps += link->voice.gaps;
	voice_close(&link->voice);
}

static void device_state(device_t *device, enum device_state state)
{
	if (device->state == state)
		return;
	device->state = state;
	if (state == DEVICE_FAILED)
		LOGP(DSOUND, LOGL_NOTICE, "%s %s has failed: %s.\n", device->records ? "Input" : "Output", device->info.id, device->why);
	else if (state == DEVICE_RUNS)
		LOGP(DSOUND, LOGL_INFO, "%s %s is open with %d samples per second and %d channels.\n", device->records ? "Input" : "Output", device->info.id, device->card->rate, device->card->channels);
	else
		LOGP(DSOUND, LOGL_INFO, "%s %s is %s.\n", device->records ? "Input" : "Output", device->info.id, device_states[state]);
	control_changed_later(&device->c);
}

/* The sounds find the device again when it is open, maybe with another rate */
static void device_end_voices(const device_t *device)
{
	int i;

	for (i = 0; i < LINKS_MAX; i++) {
		if (links[i].number && links[i].device == device)
			voice_end(&links[i]);
	}
}

/* Ask the device to end; it is gone when its thread has ended */
static void device_close(device_t *device)
{
	if (!device->card || device->card->quit)
		return;
	device->card->quit = 1;
	device_end_voices(device);
	device_state(device, DEVICE_CLOSED);
}

static int device_apply(void *obj, const void *cfg, char UNUSED *why, size_t UNUSED len)
{
	device_t *device = obj;
	const device_cfg_t *c = cfg;
	const int reopen = c->rate != device->cfg.rate;

	device->cfg = *c;
	if (reopen)
		device_close(device);
	return 0;
}

/* All sounds added up; called by the thread of the device */
static void out_fill(void *arg, sample_t *const *samples, long count)
{
	device_t *device = arg;
	const double gain = device->cfg.mute ? 0.0 : to_gain(device->cfg.level), now = control_time();
	double peak = 0.0, value;
	link_t *link;
	long i;
	int k;

	for (k = 0; k < LINKS_MAX; k++) {
		link = &links[k];
		if (!link->number || link->device != device || !link->voice.size)
			continue;
		voice_mix(&link->voice, samples, (int)count, link->cfg.mute ? 0.0 : gain * to_gain(link->cfg.level), now);
		meter_take(&link->meter, link->voice.peak);
		link->voice.peak = 0.0;
	}
	for (i = 0; i < count; i++) {
		value = fmax(fabs(samples[0][i]), fabs(samples[1][i]));
		peak = fmax(peak, value);
		device->clipped += value > 1.0;
	}
	meter_take(&device->meter, peak);
}

/* What an input has, for each sound that is sent; called by the thread of the device */
static void in_take(void *arg, const float *frames, int channels, long count)
{
	device_t *device = arg;
	const double gain = device->cfg.mute ? 0.0 : to_gain(device->cfg.level);
	double peak = 0.0, value;
	link_t *link;
	long i;
	int k;

	for (k = 0; k < LINKS_MAX; k++) {
		link = &links[k];
		if (link->number && link->device == device && link->voice.size)
			voice_give(&link->voice, frames, (int)count);
	}
	for (i = 0; i < count * channels; i++) {
		value = fabs(frames[i]);
		peak = fmax(peak, value);
		device->clipped += value >= FULL_SCALE;
	}
	meter_take(&device->meter, gain * peak);
}

static void device_open(device_t *device)
{
	const card_user_t user = { .fill = device->records ? NULL : out_fill, .take = device->records ? in_take : NULL, .arg = device };

	device->card = card_start(device->info.device, device->cfg.rate, &user);
	device->opened_at = time_now;
	if (device->card) {
		if (device->state != DEVICE_FAILED)
			device_state(device, DEVICE_OPENS);
		return;
	}
	snprintf(device->why, sizeof(device->why), "no memory");
	device->failed_at = time_now;
	device_state(device, DEVICE_FAILED);
}

/* The thread of the device has ended */
static void device_ended(device_t *device)
{
	device_end_voices(device);
	device->late += device->card->underruns;
	if (!device->card->quit) {
		memcpy(device->why, device->card->why, sizeof(device->why));
		device->failed_at = time_now;
		device_state(device, DEVICE_FAILED);
	}
	card_free(device->card);
	device->card = NULL;
}

static void device_poll(device_t *device)
{
	if (count_sounds(device))
		device->used_at = time_now;
	if (device->card && device->card->state == CARD_ENDED)
		device_ended(device);
	if (!device->card) {
		if (device->used_at < time_now)
			device_state(device, DEVICE_CLOSED);
		else if (device->state != DEVICE_FAILED || time_now - device->failed_at > RETRY_AFTER)
			device_open(device);
	} else if (time_now - device->used_at > CLOSE_AFTER) {
		device_close(device);
		device_state(device, DEVICE_CLOSED);
	} else if (device->card->state == CARD_RUNS) {
		if (!device->card->quit)
			device_state(device, DEVICE_RUNS);
	} else if (time_now - device->opened_at > ANSWER_TIME) {
		snprintf(device->why, sizeof(device->why), "the device does not answer");
		device_state(device, DEVICE_FAILED);
	}
}

static device_t *device_find(int records, const char *id)
{
	int i;

	for (i = 0; i < device_count; i++) {
		if (devices[i]->records == records && !strcmp(devices[i]->info.id, id))
			return devices[i];
	}
	return NULL;
}

/* The settings of the command line for this device */
static void device_take_given(device_t *device)
{
	char notice[200];
	int i;

	for (i = 0; i < given_count; i++) {
		if (given[i].records == device->records && !strcmp(given[i].id, device->info.id))
			setting_parse(setting_find(device_settings, given[i].setting), &device->cfg, given[i].value, notice, sizeof(notice));
	}
}

static void device_add(const card_info_t *info, int records)
{
	static const char *const options[2][3] = { { "output-level", "output-mute", "output-rate" }, { "input-level", "input-mute", "input-rate" } };
	device_t *device = device_find(records, info->id);

	if (device) {
		device->found = 1;
		return;
	}
	if (device_count == DEVICES_MAX)
		return;
	device = calloc(1, sizeof(*device));
	if (!device)
		return;
	device->info = *info;
	device->records = records;
	device->found = 1;
	settings_defaults(device_settings, &device->cfg);
	device_take_given(device);
	snprintf(device->path, sizeof(device->path), "sound/%s/%s", records ? "in" : "out", info->id);
	snprintf(device->key, sizeof(device->key), "%s=", info->id);
	device->options[0] = (control_option_t){ .setting = "level", .option = options[records][0], .key = device->key };
	device->options[1] = (control_option_t){ .setting = "mute", .option = options[records][1], .key = device->key };
	device->options[2] = (control_option_t){ .setting = "rate", .option = options[records][2], .key = device->key };
	device->c = (control_component_t){
		.path = device->path, .help = records ? "an input" : "an output", .kind = records ? "input" : "output", .obj = device,
		.settings = device_settings, .cfg_size = sizeof(device_cfg_t), .get_cfg = device_get_cfg, .apply = device_apply, .options = device->options,
		.status = device_fields, .status_size = sizeof(device_status_t), .get_status = device_get_status,
	};
	if (control_add(&device->c) < 0) {
		free(device);
		return;
	}
	devices[device_count++] = device;
}

static void device_add_both(void UNUSED *arg, const card_info_t *info)
{
	if (info->plays)
		device_add(info, 0);
	if (info->records)
		device_add(info, 1);
}

/* Look for the devices of now. Those that are gone stay while something uses them. */
static void scan(void)
{
	card_info_t info;
	int i, k;

	for (i = 0; i < device_count; i++)
		devices[i]->found = 0;
	card_list(device_add_both, NULL);
	for (i = 0; i < added_count; i++) {
		memset(&info, 0, sizeof(info));
		info.plays = info.records = 1;
		memcpy(info.device, added[i], sizeof(info.device));
		memcpy(info.name, added[i], sizeof(added[i]));
		card_make_id(info.id, sizeof(info.id), added[i]);
		device_add_both(NULL, &info);
	}
	for (i = k = 0; i < device_count; i++) {
		if (devices[i]->found || count_sounds(devices[i]) || devices[i]->card) {
			devices[k++] = devices[i];
			continue;
		}
		control_remove(&devices[i]->c);
		free(devices[i]);
	}
	device_count = k;
}

/*
 * sound/plays/<n>, sound/sends/<n>
 */

static const setting_t link_settings[] = {
	{ .name = "level", .type = SETTING_DOUBLE, .offset = offsetof(link_cfg_t, level), .def = 0.0, .min = -80.0, .max = 20.0, .range = SETTING_REFUSE, .unit = "dB", .help = "of this sound among the others" },
	{ .name = "mute", .type = SETTING_BOOL, .offset = offsetof(link_cfg_t, mute), .def = 0.0, .help = "not heard" },
	{ .name = NULL }
};

typedef struct link_status {
	char		program[ADDR_SIZE], stream[ADDR_SIZE], device[CARD_NAME];
	int		state, rate, channels;
	double		peak, clock_ppm, delay;
	unsigned long	gaps, cut, lost;
} link_status_t;

enum link_state { LINK_ASKED, LINK_WAITS, LINK_RUNS };
static const char *const link_states[] = { "asked", "waits", "runs", NULL };

static const control_field_t link_fields[] = {
	FIELD(link_status_t, program, CONTROL_STRING, NULL, "that gives or takes the sound"),
	FIELD(link_status_t, stream, CONTROL_STRING, NULL, NULL),
	FIELD(link_status_t, device, CONTROL_STRING, NULL, "the output or input"),
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(link_status_t, state), .choices = link_states,
	  .help = "asked: the program has not answered yet; waits: no sound comes, or the device is not open" },
	FIELD(link_status_t, rate, CONTROL_INT, "S/s", "of the sound in the program"),
	FIELD(link_status_t, channels, CONTROL_INT, NULL, "of the sound"),
	FIELD(link_status_t, peak, CONTROL_DOUBLE, "dBFS", "highest level of the last second, with both levels"),
	FIELD(link_status_t, delay, CONTROL_DOUBLE, "ms", "of the buffer between the program and the device"),
	FIELD(link_status_t, clock_ppm, CONTROL_DOUBLE, "ppm", "the clock of the device against that of the program, it is evened out"),
	FIELD(link_status_t, gaps, CONTROL_ULONG, NULL, "times that no sound came"),
	FIELD(link_status_t, cut, CONTROL_ULONG, "samples", "left out, more came than was taken"),
	FIELD(link_status_t, lost, CONTROL_ULONG, "samples", "lost on the way from the program"),
	{ .name = NULL }
};

static void link_get_status(void *obj, void *status)
{
	const link_t *link = obj;
	link_status_t *s = status;
	const int open = link->voice.size > 0;

	memcpy(s->program, link->program, sizeof(s->program));
	memcpy(s->stream, link->stream, sizeof(s->stream));
	snprintf(s->device, sizeof(s->device), "%s", link->device->info.id);
	s->state = (link->source.state == SOURCE_ASKED) ? LINK_ASKED : (open && link->voice.flowing) ? LINK_RUNS : LINK_WAITS;
	s->rate = link->source.rate;
	s->channels = link->source.channels;
	s->peak = open ? meter_db(&link->meter) : NAN;
	s->delay = open ? 1000.0 * link->voice.fill / link->voice.out_rate : NAN;
	s->clock_ppm = (open && link->voice.flowing) ? voice_ppm(&link->voice) : NAN;
	s->gaps = link->gaps + link->voice.gaps;
	s->cut = link->voice.cut;
	s->lost = (unsigned long)link->source.reader.lost;
}

static void link_get_cfg(void *obj, void *cfg)
{
	*(link_cfg_t *)cfg = ((const link_t *)obj)->cfg;
}

static int link_apply(void *obj, const void *cfg, char UNUSED *why, size_t UNUSED len)
{
	((link_t *)obj)->cfg = *(const link_cfg_t *)cfg;
	return 0;
}

typedef struct ended {
	int		sound;
	const char	*program, *stream, *why;
} ended_t;

static void link_end(link_t *link, const char *why)
{
	const ended_t ended = { link->number, link->program, link->stream, why };

	LOGP(DSOUND, LOGL_INFO, "Sound %d, %s %s: %s.\n", link->number, link->program, link->stream, why);
	control_event(&sound_component, "ended", &ended);
	control_remove(&link->c);
	voice_close(&link->voice);
	source_close(&link->source);
	link->number = 0;
	control_changed_later(&link->device->c);
}

static int run_stop(void *obj, const void UNUSED *args, json_out_t UNUSED *result, char UNUSED *why, size_t UNUSED len)
{
	link_end(obj, "stopped");
	return 0;
}

static const control_action_t link_actions[] = {
	{ .name = "stop", .help = "end it", .run = run_stop },
	{ .name = NULL }
};

static void link_open_voice(link_t *link)
{
	const source_t *source = &link->source;
	const card_t *card = link->device->card;
	int rc;

	if (source->to_program)
		rc = voice_open(&link->voice, card->rate, card->channels, source->rate, SEND_BUFFER);
	else
		rc = voice_open(&link->voice, source->rate, source->channels, card->rate, PLAY_BUFFER);
	if (rc < 0)
		link_end(link, "its sample rate cannot be converted");
}

/* The sound of a program for the output */
static void link_read(link_t *link)
{
	static float frames[READ_MAX];
	stream_reader_t *reader = &link->source.reader;
	size_t n;

	while ((n = stream_read(reader, frames, (size_t)(READ_MAX / reader->channels))) > 0) {
		/* what comes while the output is closed is not heard later */
		if (link->voice.size)
			voice_give(&link->voice, frames, (int)n);
	}
}

/* The sound of the input for a program, at the pace of the computer's clock; silence while there is none */
static void link_write(link_t *link)
{
	static sample_t left[READ_MAX], right[READ_MAX];
	static float frames[READ_MAX];
	sample_t *const both[VOICE_CHANNELS] = { left, right };
	const device_cfg_t *cfg = &link->device->cfg;
	const int channels = link->source.channels, rate = link->source.rate;
	const double gain = (cfg->mute || link->cfg.mute) ? 0.0 : to_gain(cfg->level) * to_gain(link->cfg.level);
	long count = (long)((time_now - link->begun) * rate - link->written), i;
	int c;

	if (count > SEND_MAX * rate) {
		count = (long)(SEND_MAX * rate);
		link->begun = time_now;
		link->written = -(double)count;
	}
	if (count > READ_MAX / channels)
		count = READ_MAX / channels;
	if (count <= 0)
		return;
	memset(left, 0, sizeof(left));
	memset(right, 0, sizeof(right));
	if (link->voice.size) {
		voice_mix(&link->voice, both, (int)count, gain, time_now);
		meter_take(&link->meter, link->voice.peak);
		link->voice.peak = 0.0;
	}
	for (i = 0; i < count; i++) {
		for (c = 0; c < channels; c++)
			frames[i * channels + c] = (float)((channels == 1) ? (left[i] + right[i]) / 2.0 : (c < VOICE_CHANNELS) ? both[c][i] : 0.0);
	}
	stream_write(&link->source.writer, frames, (size_t)count);
	link->written += count;
}

static void link_poll(link_t *link)
{
	const enum source_state before = link->source.state;

	source_poll(&link->source, time_now);
	if (link->source.state != before)
		control_changed_later(&link->c);
	if (link->source.state == SOURCE_ENDED) {
		link_end(link, link->source.why);
		return;
	}
	if (link->source.state != SOURCE_RUNS)
		return;
	if (link->source.channels < 1 || link->source.channels > CHANNELS_MAX) {
		link_end(link, "it has too many channels");
		return;
	}
	if (!link->voice.size && link->device->state == DEVICE_RUNS)
		link_open_voice(link);
	if (!link->number)
		return;
	if (link->source.to_program)
		link_write(link);
	else
		link_read(link);
}

/*
 * sound
 */

typedef struct sound_cfg {
	char	output[CARD_NAME], input[CARD_NAME];
} sound_cfg_t;

static const setting_t sound_settings[] = {
	{ .name = "output", .type = SETTING_STRING, .offset = offsetof(sound_cfg_t, output), .max = CARD_NAME, .range = SETTING_REFUSE, .def_text = "default", .help = "where a sound is played that names no output" },
	{ .name = "input", .type = SETTING_STRING, .offset = offsetof(sound_cfg_t, input), .max = CARD_NAME, .range = SETTING_REFUSE, .def_text = "default", .help = "where a sound is taken from that names no input" },
	{ .name = NULL }
};

static const control_option_t sound_options[] = {
	{ .setting = "output", .option = "output" },
	{ .setting = "input", .option = "input" },
	{ .setting = NULL }
};

static void sound_get_cfg(void UNUSED *obj, void *cfg)
{
	sound_cfg_t *c = cfg;

	memcpy(c->output, standard[0], sizeof(c->output));
	memcpy(c->input, standard[1], sizeof(c->input));
}

static int sound_apply(void UNUSED *obj, const void *cfg, char *why, size_t len)
{
	const sound_cfg_t *c = cfg;

	if (strcmp(c->output, standard[0]) && !device_find(0, c->output)) {
		snprintf(why, len, "there is no output '%s'", c->output);
		return -ENOENT;
	}
	if (strcmp(c->input, standard[1]) && !device_find(1, c->input)) {
		snprintf(why, len, "there is no input '%s'", c->input);
		return -ENOENT;
	}
	memcpy(standard[0], c->output, sizeof(standard[0]));
	memcpy(standard[1], c->input, sizeof(standard[1]));
	return 0;
}

/* The outputs or inputs of this computer */
static void sound_limits(void UNUSED *obj, const setting_t *s, control_limits_t *limits)
{
	const int records = !strcmp(s->name, "input");
	json_out_t item = { 0 };
	int i;

	for (i = 0; i < device_count; i++) {
		if (devices[i]->records != records)
			continue;
		json_reset(&item);
		json_string(&item, NULL, devices[i]->info.id);
		json_list_add(limits->choices, sizeof(limits->choices), &item);
	}
	json_free(&item);
}

typedef struct sound_status {
	int	outputs, inputs, plays, sends;
} sound_status_t;

static const control_field_t sound_fields[] = {
	FIELD(sound_status_t, outputs, CONTROL_INT, NULL, "of this computer"),
	FIELD(sound_status_t, inputs, CONTROL_INT, NULL, "of this computer"),
	FIELD(sound_status_t, plays, CONTROL_INT, NULL, "sounds that are played now"),
	FIELD(sound_status_t, sends, CONTROL_INT, NULL, "sounds that are sent to programs now"),
	{ .name = NULL }
};

static void sound_get_status(void UNUSED *obj, void *status)
{
	sound_status_t *s = status;
	int i;

	memset(s, 0, sizeof(*s));
	for (i = 0; i < device_count; i++)
		*(devices[i]->records ? &s->inputs : &s->outputs) += 1;
	for (i = 0; i < LINKS_MAX; i++) {
		if (links[i].number)
			*(links[i].source.to_program ? &s->sends : &s->plays) += 1;
	}
}

typedef struct link_args {
	char	program[ADDR_SIZE], stream[ADDR_SIZE], device[CARD_NAME];
	double	level;
} link_args_t;

static const setting_t play_args[] = {
	{ .name = "program", .type = SETTING_STRING, .offset = offsetof(link_args_t, program), .max = ADDR_SIZE, .range = SETTING_REFUSE, .help = "name of its control socket, as for osmo-ctl" },
	{ .name = "stream", .type = SETTING_STRING, .offset = offsetof(link_args_t, stream), .max = ADDR_SIZE, .range = SETTING_REFUSE, .help = "its address, <component>.<stream>" },
	{ .name = "output", .type = SETTING_STRING, .offset = offsetof(link_args_t, device), .max = CARD_NAME, .range = SETTING_REFUSE, .help = "one of sound/out, empty: that of the setting" },
	{ .name = "level", .type = SETTING_DOUBLE, .offset = offsetof(link_args_t, level), .min = -80.0, .max = 20.0, .range = SETTING_REFUSE, .unit = "dB", .help = "of this sound among the others" },
	{ .name = NULL }
};

static const setting_t send_args[] = {
	{ .name = "program", .type = SETTING_STRING, .offset = offsetof(link_args_t, program), .max = ADDR_SIZE, .range = SETTING_REFUSE, .help = "name of its control socket, as for osmo-ctl" },
	{ .name = "stream", .type = SETTING_STRING, .offset = offsetof(link_args_t, stream), .max = ADDR_SIZE, .range = SETTING_REFUSE, .help = "its address, <component>.<stream>, one that goes to the program" },
	{ .name = "input", .type = SETTING_STRING, .offset = offsetof(link_args_t, device), .max = CARD_NAME, .range = SETTING_REFUSE, .help = "one of sound/in, empty: that of the setting" },
	{ .name = "level", .type = SETTING_DOUBLE, .offset = offsetof(link_args_t, level), .min = -80.0, .max = 20.0, .range = SETTING_REFUSE, .unit = "dB", .help = "of this sound" },
	{ .name = NULL }
};

static const control_required_t link_required[] = { { "program", NULL }, { "stream", NULL }, { NULL, NULL } };

static const control_field_t link_result[] = {
	{ .name = "sound", .type = CONTROL_INT, .help = "its number below sound/plays or sound/sends" },
	{ .name = NULL }
};

static void link_offer(link_t *link)
{
	snprintf(link->path, sizeof(link->path), "sound/%s/%d", link->source.to_program ? "sends" : "plays", link->number);
	link->c = (control_component_t){
		.path = link->path, .help = link->source.to_program ? "a sound that is sent to a program" : "a sound that is played", .kind = "sound", .obj = link, .not_own = 1,
		.settings = link_settings, .cfg_size = sizeof(link_cfg_t), .get_cfg = link_get_cfg, .apply = link_apply,
		.status = link_fields, .status_size = sizeof(link_status_t), .get_status = link_get_status, .actions = link_actions,
	};
	control_add(&link->c);
}

static int link_start(const link_args_t *a, int records, json_out_t *result, char *why, size_t len)
{
	const char *id = a->device[0] ? a->device : standard[records];
	device_t *device = device_find(records, id);
	link_t *link;
	int i, rc;

	if (!device) {
		snprintf(why, len, "there is no %s '%s'", records ? "input" : "output", id);
		return -ENOENT;
	}
	for (i = 0; i < LINKS_MAX && links[i].number; i++)
		;
	if (i == LINKS_MAX) {
		snprintf(why, len, "%d sounds are played or sent, no more at the same time", LINKS_MAX);
		return -EBUSY;
	}
	link = &links[i];
	memset(link, 0, sizeof(*link));
	rc = source_open(&link->source, a->program, a->stream, records, control_time());
	if (rc < 0) {
		snprintf(why, len, "%s", link->source.why);
		return rc;
	}
	link->number = ++last_number;
	link->device = device;
	link->cfg.level = a->level;
	memcpy(link->program, a->program, sizeof(link->program));
	memcpy(link->stream, a->stream, sizeof(link->stream));
	link_offer(link);
	control_changed_later(&device->c);
	LOGP(DSOUND, LOGL_INFO, "Sound %d, %s %s %s %s.\n", link->number, link->program, link->stream, records ? "from input" : "on output", id);
	json_integer(result, "sound", link->number);
	return 0;
}

static int run_play(void UNUSED *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	return link_start(args, 0, result, why, len);
}

static int run_send(void UNUSED *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	return link_start(args, 1, result, why, len);
}

static int run_scan(void UNUSED *obj, const void UNUSED *args, json_out_t UNUSED *result, char UNUSED *why, size_t UNUSED len)
{
	scan();
	return 0;
}

static const control_action_t sound_actions[] = {
	{ .name = "play", .help = "play a stream of a program until it ends", .args = play_args, .args_size = sizeof(link_args_t), .required = link_required, .result = link_result, .run = run_play },
	{ .name = "send", .help = "send the sound of an input to a program until its stream ends", .args = send_args, .args_size = sizeof(link_args_t), .required = link_required, .result = link_result, .run = run_send },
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

int sound_set_standard(int records, const char *id)
{
	if (strlen(id) >= CARD_NAME) {
		fprintf(stderr, "'%s': the name is too long!\n", id);
		return -EINVAL;
	}
	snprintf(standard[records], sizeof(standard[records]), "%s", id);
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

int sound_set_device(int records, const char *setting, const char *text)
{
	const char *value = strrchr(text, '=');
	char notice[200] = "";
	device_cfg_t cfg;

	if (!value || value == text || value - text >= CARD_NAME || given_count == ADDED_MAX) {
		fprintf(stderr, "'%s': <device>=<%s> expected, %d at most!\n", text, setting, ADDED_MAX);
		return -EINVAL;
	}
	if (setting_parse(setting_find(device_settings, setting), &cfg, value + 1, notice, sizeof(notice)) < 0) {
		fprintf(stderr, "'%s': %s\n", text, notice);
		return -EINVAL;
	}
	given[given_count].records = records;
	snprintf(given[given_count].setting, sizeof(given[0].setting), "%s", setting);
	snprintf(given[given_count].id, sizeof(given[0].id), "%.*s", (int)(value - text), text);
	snprintf(given[given_count++].value, sizeof(given[0].value), "%s", value + 1);
	return 0;
}

void sound_start(void)
{
	scan();
	control_add(&sound_component);
	control_limit("sounds", LINKS_MAX);
	if (!device_find(0, standard[0]))
		LOGP(DSOUND, LOGL_NOTICE, "There is no output '%s' now.\n", standard[0]);
	if (!device_find(1, standard[1]))
		LOGP(DSOUND, LOGL_NOTICE, "There is no input '%s' now.\n", standard[1]);
}

int sound_poll(double now)
{
	int i, active = 0;

	time_now = now;
	for (i = 0; i < LINKS_MAX; i++) {
		if (links[i].number) {
			link_poll(&links[i]);
			active = 1;
		}
	}
	for (i = 0; i < device_count; i++) {
		device_poll(devices[i]);
		active |= devices[i]->card != NULL;
	}
	return active;
}

void sound_stop(void)
{
	int i, k, open = 1;

	for (i = 0; i < LINKS_MAX; i++) {
		if (links[i].number)
			link_end(&links[i], "osmo-sound ends");
	}
	/* a device that does not answer is not waited for */
	for (k = 0; open && k < STOP_STEPS; k++) {
		for (i = open = 0; i < device_count; i++) {
			device_close(devices[i]);
			open |= devices[i]->card && devices[i]->card->state != CARD_ENDED;
		}
		card_unlock();
		usleep(STOP_USEC);
		card_lock();
	}
	for (i = 0; i < device_count; i++) {
		if (devices[i]->card && devices[i]->card->state == CARD_ENDED)
			card_free(devices[i]->card);
		control_remove(&devices[i]->c);
		free(devices[i]);
	}
	device_count = 0;
	control_remove(&sound_component);
}
