/* One sound on its way to an output (voice.h)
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
#include <stdlib.h>
#include <string.h>
#include "voice.h"

#define PART	256		/* frames that are converted at once */
#define RATE_MIN 4000
#define RATE_MAX 384000

static int get_memory(voice_t *voice)
{
	int c;

	for (c = 0; c < VOICE_CHANNELS; c++) {
		voice->part[c] = calloc((size_t)voice->part_max, sizeof(sample_t));
		voice->paced[c] = calloc((size_t)voice->paced_max, sizeof(sample_t));
		voice->ring[c] = calloc((size_t)voice->size, sizeof(sample_t));
		if (!voice->part[c] || !voice->paced[c] || !voice->ring[c])
			return -ENOMEM;
	}
	return 0;
}

int voice_open(voice_t *voice, int rate, int channels, int out_rate, double target)
{
	int rc;

	memset(voice, 0, sizeof(*voice));
	if (rate < RATE_MIN || rate > RATE_MAX || out_rate < RATE_MIN || out_rate > RATE_MAX || channels < 1)
		return -EINVAL;
	voice->rate = rate;
	voice->channels = channels;
	voice->out_rate = out_rate;
	voice->target = (int)(target * out_rate);
	voice->max = (int)(VOICE_MAX * out_rate);
	voice->part_max = PART;
	if (rate != out_rate) {
		rc = resamp_init(&voice->resamp, rate, out_rate);
		if (rc < 0)
			return rc;
		voice->has_resamp = 1;
		voice->part_max = PART * resamp_max_out(&voice->resamp);
	}
	rc = asrc_init(&voice->asrc, VOICE_CHANNELS, out_rate, voice->target, 0.0, 0.0);
	if (rc < 0) {
		if (voice->has_resamp)
			resamp_exit(&voice->resamp);
		voice->has_resamp = 0;
		return rc;
	}
	/* the drift changes the number by far less than this */
	voice->paced_max = voice->part_max * 2 + 16;
	voice->size = voice->max + voice->paced_max;
	rc = get_memory(voice);
	if (rc < 0)
		voice_close(voice);
	return rc;
}

void voice_close(voice_t *voice)
{
	int c;

	if (!voice->size)
		return;
	if (voice->has_resamp)
		resamp_exit(&voice->resamp);
	asrc_exit(&voice->asrc);
	for (c = 0; c < VOICE_CHANNELS; c++) {
		free(voice->part[c]);
		free(voice->paced[c]);
		free(voice->ring[c]);
	}
	memset(voice, 0, sizeof(*voice));
}

/* Take the mean length of the buffer anew; meanwhile the clock is followed as measured before */
static void settle(voice_t *voice, double now)
{
	voice->since = now;
	voice->sum = 0.0;
	voice->counted = 0;
}

/* Leave the oldest samples out until only so many are left */
static void cut_to(voice_t *voice, int length)
{
	const int surplus = voice->fill - length;

	if (surplus <= 0)
		return;
	voice->cut += (unsigned long)surplus;
	voice->at = (voice->at + surplus) % voice->size;
	voice->fill = length;
	/* the sound fades in again */
	voice->gain = 0.0;
	settle(voice, voice->mixed);
}

static void put_ring(voice_t *voice, int count)
{
	int i, c, to;

	for (i = 0; i < count; i++) {
		to = (voice->at + voice->fill) % voice->size;
		for (c = 0; c < VOICE_CHANNELS; c++)
			voice->ring[c][to] = voice->paced[c][i];
		voice->fill++;
	}
	if (voice->fill > voice->max)
		cut_to(voice, voice->target);
}

static void give_part(voice_t *voice, const float *frames, int count)
{
	const int right = (voice->channels > 1) ? 1 : 0;
	int i, n = 0;

	for (i = 0; i < count; i++, frames += voice->channels) {
		if (voice->has_resamp) {
			n += resamp_process(&voice->resamp, frames[0], frames[right], voice->part[0] + n, voice->part[1] + n);
		} else {
			voice->part[0][n] = frames[0];
			voice->part[1][n++] = frames[right];
		}
	}
	n = asrc_process(&voice->asrc, voice->part, n, voice->paced, voice->paced_max);
	if (n > 0)
		put_ring(voice, n);
}

void voice_give(voice_t *voice, const float *frames, int count)
{
	int n;

	for (; count > 0; count -= n, frames += n * voice->channels) {
		n = (count < PART) ? count : PART;
		give_part(voice, frames, n);
	}
}

/* Parts of any length may come, so the mean length of the buffer is known only after some of them */
static void follow_clock(voice_t *voice, double now)
{
	if (voice->counted < 0) {
		asrc_update(&voice->asrc, voice->fill, now);
		return;
	}
	voice->sum += voice->fill;
	voice->counted++;
	if (now - voice->since < VOICE_SETTLE)
		return;
	asrc_start(&voice->asrc, voice->sum / voice->counted, now);
	voice->counted = -1;
}

void voice_mix(voice_t *voice, sample_t *const *out, int count, double gain, double now)
{
	const double pause = now - voice->mixed;
	double step;
	sample_t value;
	int i, c, n;

	voice->mixed = now;
	/* the target is what stays in the buffer */
	if (!voice->flowing && voice->fill < voice->target + count)
		return;
	/* the output has stood still, or the source gives at once what was late: that would stay as a delay */
	if (!voice->flowing || pause - (double)count / voice->out_rate > VOICE_PAUSE) {
		if (voice->fill - count > voice->target + (int)(VOICE_PART * voice->out_rate))
			cut_to(voice, voice->target + count);
		voice->flowing = 1;
		settle(voice, now);
	}
	step = (count > 0) ? (gain - voice->gain) / count : 0.0;
	n = (voice->fill < count) ? voice->fill : count;
	for (i = 0; i < n; i++) {
		voice->gain += step;
		for (c = 0; c < VOICE_CHANNELS; c++) {
			value = voice->ring[c][voice->at] * voice->gain;
			out[c][i] += value;
			if (fabs(value) > voice->peak)
				voice->peak = fabs(value);
		}
		voice->at = (voice->at + 1) % voice->size;
	}
	voice->fill -= n;
	if (n < count) {
		/* the next sound fades in again */
		voice->flowing = 0;
		voice->gain = 0.0;
		voice->gaps++;
		return;
	}
	follow_clock(voice, now);
}

double voice_ppm(const voice_t *voice)
{
	return voice->size ? asrc_ppm(&voice->asrc) : NAN;
}
