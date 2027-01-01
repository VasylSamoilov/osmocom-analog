/* The sound devices of the computer (card.h)
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <alsa/asoundlib.h>
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "../liblogging/logging.h"
#include "card.h"

#define RATE_DEFAULT	48000
#define QUEUED		0.050		/* sound in the device (s) */
#define BUFFER_US	200000U		/* asked for: longer than QUEUED, so nothing waits */
#define PERIOD_US	10000U
#define RAW_FRAMES	4096		/* converted at once */
#define RAW_BYTES	4		/* of the longest sample */
#define STEP_USEC	5000

/*
 * The list
 */

void card_make_id(char *id, size_t len, const char *device)
{
	size_t i;

	for (i = 0; device[i] && i < len - 1; i++)
		id[i] = (isalnum((unsigned char)device[i]) || device[i] == '-') ? device[i] : '_';
	id[i] = '\0';
}

/* 1 if the device has this direction; its name is written to info */
static int has_direction(snd_ctl_t *ctl, int number, snd_pcm_stream_t stream, card_info_t *info, const char *card)
{
	snd_pcm_info_t *pcm;

	snd_pcm_info_alloca(&pcm);
	snd_pcm_info_set_device(pcm, (unsigned int)number);
	snd_pcm_info_set_subdevice(pcm, 0);
	snd_pcm_info_set_stream(pcm, stream);
	if (snd_ctl_pcm_info(ctl, pcm) < 0)
		return 0;
	snprintf(info->name, sizeof(info->name), "%.60s, %.50s", card, snd_pcm_info_get_name(pcm));
	return 1;
}

static void list_card(int number, void (*give)(void *arg, const card_info_t *info), void *arg)
{
	snd_ctl_card_info_t *card;
	snd_ctl_t *ctl;
	card_info_t info;
	char name[32];
	int device = -1;

	snprintf(name, sizeof(name), "hw:%d", number);
	if (snd_ctl_open(&ctl, name, SND_CTL_NONBLOCK) < 0)
		return;
	snd_ctl_card_info_alloca(&card);
	if (snd_ctl_card_info(ctl, card) < 0) {
		snd_ctl_close(ctl);
		return;
	}
	while (snd_ctl_pcm_next_device(ctl, &device) >= 0 && device >= 0) {
		memset(&info, 0, sizeof(info));
		info.plays = has_direction(ctl, device, SND_PCM_STREAM_PLAYBACK, &info, snd_ctl_card_info_get_name(card));
		info.records = has_direction(ctl, device, SND_PCM_STREAM_CAPTURE, &info, snd_ctl_card_info_get_name(card));
		snprintf(info.device, sizeof(info.device), "hw:CARD=%.30s,DEV=%d", snd_ctl_card_info_get_id(card), device);
		snprintf(name, sizeof(name), "%.20s-%d", snd_ctl_card_info_get_id(card), device);
		card_make_id(info.id, sizeof(info.id), name);
		if (info.plays || info.records)
			give(arg, &info);
	}
	snd_ctl_close(ctl);
}

/* The log is for the thread of the program only */
static _Thread_local int is_worker;

/* What ALSA says itself goes to the log */
static void log_alsa(const char __attribute__((unused)) *file, int __attribute__((unused)) line, const char *function, int __attribute__((unused)) err, const char *format, ...)
{
	char text[300];
	va_list args;

	if (is_worker)
		return;
	va_start(args, format);
	vsnprintf(text, sizeof(text), format, args);
	va_end(args);
	LOGP(DSOUND, LOGL_DEBUG, "ALSA, %s: %s\n", function, text);
}

void card_list(void (*give)(void *arg, const card_info_t *info), void *arg)
{
	static const card_info_t standard = { "default", "default", "the sound of this computer", 1, 1 };
	int number = -1;

	snd_lib_error_set_handler(log_alsa);
	/* read the configuration again, a card may be new */
	snd_config_update_free_global();
	give(arg, &standard);
	while (snd_card_next(&number) >= 0 && number >= 0)
		list_card(number, give, arg);
}

/*
 * A device that is open
 */

/* What only its thread uses */
typedef struct worker {
	card_t		*card;
	int		records;
	snd_pcm_t	*pcm;
	int		rate, channels, format;
	long		buffer;		/* frames */
	int		unpaced;
	double		begun;		/* of the clock of the computer, for one that is unpaced (s) */
	double		moved;		/* frames written or read since then */
	unsigned long	underruns;
	void		*raw;		/* frames in the format of the device */
	float		*frames;	/* of an input */
} worker_t;

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

void card_lock(void)
{
	pthread_mutex_lock(&lock);
}

void card_unlock(void)
{
	pthread_mutex_unlock(&lock);
}

static double seconds(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

/* The first format, and the number of channels nearest to two, that the device has */
static int choose_format(worker_t *w, snd_pcm_hw_params_t *params)
{
	static const snd_pcm_format_t formats[] = { SND_PCM_FORMAT_FLOAT, SND_PCM_FORMAT_S32, SND_PCM_FORMAT_S16 };
	unsigned int channels = CARD_CHANNELS, i;
	int rc = -EINVAL;

	for (i = 0; i < sizeof(formats) / sizeof(formats[0]) && rc < 0; i++) {
		rc = snd_pcm_hw_params_set_format(w->pcm, params, formats[i]);
		w->format = formats[i];
	}
	if (rc >= 0)
		rc = snd_pcm_hw_params_set_channels_near(w->pcm, params, &channels);
	w->channels = (int)channels;
	return rc;
}

static int set_params(worker_t *w, int rate)
{
	unsigned int hz = rate ? (unsigned int)rate : RATE_DEFAULT, buffer = BUFFER_US, period = PERIOD_US;
	snd_pcm_hw_params_t *params;
	snd_pcm_sw_params_t *more;
	snd_pcm_uframes_t frames = 0;
	int rc;

	snd_pcm_hw_params_alloca(&params);
	snd_pcm_sw_params_alloca(&more);
	rc = snd_pcm_hw_params_any(w->pcm, params);
	if (rc >= 0)
		rc = snd_pcm_hw_params_set_access(w->pcm, params, SND_PCM_ACCESS_RW_INTERLEAVED);
	if (rc >= 0)
		rc = choose_format(w, params);
	if (rc >= 0)
		rc = snd_pcm_hw_params_set_rate_near(w->pcm, params, &hz, NULL);
	if (rc >= 0)
		snd_pcm_hw_params_set_period_time_near(w->pcm, params, &period, NULL);
	if (rc >= 0)
		rc = snd_pcm_hw_params_set_buffer_time_near(w->pcm, params, &buffer, NULL);
	if (rc >= 0)
		rc = snd_pcm_hw_params(w->pcm, params);
	if (rc >= 0)
		rc = snd_pcm_hw_params_get_buffer_size(params, &frames);
	w->rate = (int)hz;
	w->buffer = (long)frames;
	/* it begins with the first frames that it gets */
	if (rc >= 0)
		rc = snd_pcm_sw_params_current(w->pcm, more);
	if (rc >= 0)
		rc = snd_pcm_sw_params_set_start_threshold(w->pcm, more, 1);
	if (rc >= 0)
		rc = snd_pcm_sw_params(w->pcm, more);
	return rc;
}

static int open_device(worker_t *w)
{
	int rc;

	rc = snd_pcm_open(&w->pcm, w->card->device, w->records ? SND_PCM_STREAM_CAPTURE : SND_PCM_STREAM_PLAYBACK, SND_PCM_NONBLOCK);
	if (rc < 0) {
		w->pcm = NULL;
		return rc;
	}
	rc = set_params(w, w->card->rate_asked);
	if (rc < 0)
		return rc;
	w->raw = malloc((size_t)RAW_FRAMES * (size_t)w->channels * RAW_BYTES);
	w->frames = w->records ? malloc((size_t)RAW_FRAMES * (size_t)w->channels * sizeof(float)) : NULL;
	if (!w->raw || (w->records && !w->frames))
		return -ENOMEM;
	return w->records ? snd_pcm_start(w->pcm) : 0;
}

/* After an error: 0, it goes on, or -errno: it is gone */
static int recover(worker_t *w, int rc)
{
	if (rc == -EPIPE)
		w->underruns++;
	rc = snd_pcm_recover(w->pcm, rc, 1);
	if (rc >= 0 && w->records)
		rc = snd_pcm_start(w->pcm);
	return (rc < 0) ? rc : 0;
}

/* Frames that an output needs now for a steady sound, or that an input has; 0: none yet; or -errno: it is gone */
static long count_wanted(worker_t *w, double now)
{
	snd_pcm_sframes_t room = snd_pcm_avail(w->pcm);
	const long queued = (long)(QUEUED * w->rate);
	long count;
	int rc;

	if (room < 0) {
		rc = recover(w, (int)room);
		if (rc < 0)
			return rc;
		room = snd_pcm_avail(w->pcm);
		if (room < 0)
			return room;
	}
	if (w->unpaced)
		count = (long)((now - w->begun) * w->rate - w->moved);
	else
		count = w->records ? room : queued - (w->buffer - room);
	/* after a stop of the whole program the lost time is not caught up */
	if (w->unpaced && count > queued) {
		w->begun = now;
		w->moved = 0.0;
		count = queued;
	}
	if (count > room)
		count = room;
	if (count > RAW_FRAMES)
		count = RAW_FRAMES;
	return (count > 0) ? count : 0;
}

static void convert(worker_t *w, sample_t *const *samples, long count)
{
	float *f = w->raw;
	int32_t *l = w->raw;
	int16_t *s = w->raw;
	sample_t value;
	long i;
	int c;

	for (i = 0; i < count; i++) {
		for (c = 0; c < w->channels; c++) {
			/* one channel has both sides, those after the second nothing */
			value = (w->channels == 1) ? (samples[0][i] + samples[1][i]) / 2.0 : (c < CARD_CHANNELS) ? samples[c][i] : 0.0;
			value = fmax(-1.0, fmin(1.0, value));
			if (w->format == SND_PCM_FORMAT_FLOAT)
				*f++ = (float)value;
			else if (w->format == SND_PCM_FORMAT_S32)
				*l++ = (int32_t)(value * INT32_MAX);
			else
				*s++ = (int16_t)lrint(value * INT16_MAX);
		}
	}
}

/* Frames were written or read: those written must still be there and no new ones to read, else the device has no pace */
static void check_pace(worker_t *w, long count)
{
	const snd_pcm_sframes_t room = snd_pcm_avail(w->pcm);
	const long changed = w->records ? room : w->buffer - room;

	w->moved += count;
	if (w->unpaced || count < (long)(QUEUED * w->rate) / 2 || room < 0)
		return;
	if (w->records ? changed < count / 2 : changed >= count / 2)
		return;
	w->unpaced = 1;
	w->moved = 0.0;
	w->begun = -1e9;
}

/* Give it so many frames, more than full scale is cut off. 0 or -errno */
static int write_frames(worker_t *w, sample_t *const *samples, long count)
{
	snd_pcm_sframes_t rc;

	convert(w, samples, count);
	rc = snd_pcm_writei(w->pcm, w->raw, (snd_pcm_uframes_t)count);
	if (rc < 0)
		return (rc == -EAGAIN) ? 0 : recover(w, (int)rc);
	check_pace(w, rc);
	return 0;
}

/* Frames read or -errno */
static long read_frames(worker_t *w, long count)
{
	const int32_t *l = w->raw;
	const int16_t *s = w->raw;
	const float *f = w->raw;
	long n = snd_pcm_readi(w->pcm, w->raw, (snd_pcm_uframes_t)count), i;

	if (n < 0)
		return (n == -EAGAIN) ? 0 : recover(w, (int)n);
	check_pace(w, n);
	for (i = 0; i < n * w->channels; i++) {
		if (w->format == SND_PCM_FORMAT_FLOAT)
			w->frames[i] = f[i];
		else if (w->format == SND_PCM_FORMAT_S32)
			w->frames[i] = (float)(l[i] / 2147483648.0);
		else
			w->frames[i] = (float)(s[i] / 32768.0);
	}
	return n;
}

/* Show the state to the program; 1: it asks to end */
static int report(const worker_t *w)
{
	w->card->unpaced = w->unpaced;
	w->card->underruns = w->underruns;
	return w->card->quit;
}

/* Until it is asked to end: 0, or the device fails: -errno */
static int play(worker_t *w)
{
	static _Thread_local sample_t left[RAW_FRAMES], right[RAW_FRAMES];
	sample_t *const both[CARD_CHANNELS] = { left, right };
	const card_user_t *user = &w->card->user;
	long count;
	int rc = 0, quit = 0;

	while (rc == 0) {
		count = count_wanted(w, seconds());
		if (count < 0)
			return (int)count;
		memset(left, 0, (size_t)count * sizeof(*left));
		memset(right, 0, (size_t)count * sizeof(*right));
		card_lock();
		quit = report(w);
		if (!quit && count > 0)
			user->fill(user->arg, both, count);
		card_unlock();
		if (quit)
			return 0;
		if (count > 0)
			rc = write_frames(w, both, count);
		usleep(STEP_USEC);
	}
	return rc;
}

static int record(worker_t *w)
{
	const card_user_t *user = &w->card->user;
	long count;
	int quit = 0;

	while (!quit) {
		count = count_wanted(w, seconds());
		if (count > 0)
			count = read_frames(w, count);
		if (count < 0)
			return (int)count;
		card_lock();
		quit = report(w);
		if (!quit && count > 0)
			user->take(user->arg, w->frames, w->channels, count);
		card_unlock();
		usleep(STEP_USEC);
	}
	return 0;
}

static void *run(void *arg)
{
	card_t *card = arg;
	worker_t w = { .card = card, .records = card->user.take != NULL };
	int rc;

	is_worker = 1;
	rc = open_device(&w);
	if (rc >= 0) {
		card_lock();
		card->rate = w.rate;
		card->channels = w.channels;
		card->state = CARD_RUNS;
		card_unlock();
		rc = w.records ? record(&w) : play(&w);
	}
	if (w.pcm) {
		snd_pcm_drop(w.pcm);
		snd_pcm_close(w.pcm);
	}
	free(w.raw);
	free(w.frames);
	card_lock();
	if (rc < 0)
		snprintf(card->why, sizeof(card->why), "%s", (rc == -EBUSY) ? "another program uses this device" : snd_strerror(rc));
	card->underruns = w.underruns;
	card->state = CARD_ENDED;
	card_unlock();
	return NULL;
}

card_t *card_start(const char *device, int rate, const card_user_t *user)
{
	card_t *card = calloc(1, sizeof(*card));
	pthread_attr_t attr;
	pthread_t thread;
	int rc;

	if (!card)
		return NULL;
	snprintf(card->device, sizeof(card->device), "%s", device);
	card->rate_asked = rate;
	card->user = *user;
	/* nothing can wait for one that hangs */
	pthread_attr_init(&attr);
	pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
	rc = pthread_create(&thread, &attr, run, card);
	pthread_attr_destroy(&attr);
	if (rc) {
		free(card);
		return NULL;
	}
	return card;
}

void card_free(card_t *card)
{
	free(card);
}
