/* A stream's sample count against the host clock, see sdr_timeline.h
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <string.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include "sdr_timeline.h"

/* fewer points: the nominal rate (the fit's slope is not good yet) */
#define SDR_TL_FIT_MIN	8

double sdr_tl_raw_now(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

void sdr_tl_init(sdr_tl_t *tl, double nominal, int late_only, double window, double jump, double settle)
{
	unsigned long resets = tl->line.resets;
	int had_lock = (tl->nominal != 0.0);

	if (!had_lock)
		pthread_mutex_init(&tl->lock, NULL);
	pthread_mutex_lock(&tl->lock);
	tl->late_only = late_only;
	tl->nominal = nominal;
	tl->window = window;
	tl->jump = jump;
	tl->settle = settle;
	tl->t_start = 0.0;
	tl->w_start = 0.0;
	tl->w_count = 0;
	tl->np = 0;
	tl->head = 0;
	tl->have_last = 0;
	memset(&tl->line, 0, sizeof(tl->line));
	tl->line.resets = resets;
	pthread_mutex_unlock(&tl->lock);
}

/* the line through the points (locked) */
static void fit(sdr_tl_t *tl)
{
	double mn = 0.0, mr = 0.0, sxy = 0.0, sxx = 0.0, rate = tl->nominal;
	int i, last = (tl->head + SDR_TL_POINTS - 1) % SDR_TL_POINTS;

	for (i = 0; i < tl->np; i++) {
		mn += tl->pn[i];
		mr += tl->praw[i];
	}
	mn /= tl->np;
	mr /= tl->np;
	if (tl->np >= SDR_TL_FIT_MIN) {
		for (i = 0; i < tl->np; i++) {
			sxy += (tl->pn[i] - mn) * (tl->praw[i] - mr);
			sxx += (tl->pn[i] - mn) * (tl->pn[i] - mn);
		}
		/* a slope more than 500 ppm off is not a crystal: keep the nominal rate */
		if (sxx > 0.0 && sxy > 0.0 && fabs(sxx / sxy / tl->nominal - 1.0) < 500e-6)
			rate = sxx / sxy;
	}
	/* the line through the mean point at that rate, given at the newest point */
	tl->line.n0 = tl->pn[last];
	tl->line.raw0 = mr + (tl->pn[last] - mn) / rate;
	tl->line.rate = rate;
	tl->line.points = tl->np;
	tl->line.valid = 1;
}

void sdr_tl_feed(sdr_tl_t *tl, double n, double raw)
{
	double d, pn, praw, pd;

	if (tl->t_start == 0.0)
		tl->t_start = raw;
	if (raw - tl->t_start < tl->settle)
		return;
	/* the delay against the nominal rate (any constant does, only its
	 * changes and its least value count) */
	d = raw - n / tl->nominal;
	if (tl->w_count == 0)
		tl->w_start = raw;
	if (tl->late_only) {
		if (tl->w_count == 0 || d < tl->w_best_d) {
			tl->w_best_d = d;
			tl->w_best_n = n;
			tl->w_best_raw = raw;
		}
	} else {
		if (tl->w_count == 0) {
			tl->w_sum_n = 0.0;
			tl->w_sum_raw = 0.0;
			tl->w_best_n = n;	/* the sums are kept relative to it (precision) */
			tl->w_best_raw = raw;
		}
		tl->w_sum_n += n - tl->w_best_n;
		tl->w_sum_raw += raw - tl->w_best_raw;
	}
	tl->w_count++;
	if (raw - tl->w_start < tl->window)
		return;

	/* the window's point */
	if (tl->late_only) {
		pn = tl->w_best_n;
		praw = tl->w_best_raw;
	} else {
		pn = tl->w_best_n + tl->w_sum_n / tl->w_count;
		praw = tl->w_best_raw + tl->w_sum_raw / tl->w_count;
	}
	pd = praw - pn / tl->nominal;
	tl->w_count = 0;

	pthread_mutex_lock(&tl->lock);
	/* a step: start again (the nominal rate's own drift between two
	 * windows is far below the jump) */
	if (tl->have_last && fabs(pd - tl->last_d) > tl->jump) {
		tl->np = 0;
		tl->head = 0;
		tl->line.resets++;
	}
	tl->last_d = pd;
	tl->have_last = 1;
	tl->pn[tl->head] = pn;
	tl->praw[tl->head] = praw;
	tl->head = (tl->head + 1) % SDR_TL_POINTS;
	if (tl->np < SDR_TL_POINTS)
		tl->np++;
	fit(tl);
	pthread_mutex_unlock(&tl->lock);
}

int sdr_tl_get(sdr_tl_t *tl, sdr_tl_line_t *line)
{
	if (tl->nominal == 0.0)
		return -EAGAIN;
	pthread_mutex_lock(&tl->lock);
	*line = tl->line;
	pthread_mutex_unlock(&tl->lock);
	return line->valid ? 0 : -EAGAIN;
}
