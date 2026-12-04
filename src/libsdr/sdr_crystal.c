/* The host's crystal, measured against NTP's time, see sdr_crystal.h
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <sys/timex.h>
#include "sdr_crystal.h"

#define MIN_POINTS	6

void sdr_crystal_init(sdr_crystal_t *c)
{
	memset(c, 0, sizeof(*c));
}

/* the newest point's index i back (0 = newest) */
static int idx(const sdr_crystal_t *c, int back)
{
	return (c->head - 1 - back + 2 * SDR_CRYSTAL_POINTS) % SDR_CRYSTAL_POINTS;
}

/* one slope through the segments' points no older than 'window' before the
 * newest, each segment its own level */
static int fit(const sdr_crystal_t *c, double window, int one_level, sdr_crystal_fit_t *f)
{
	struct { int n, first, last; double sx, sy, sxx, sxy, mx, my; } sg[SDR_CRYSTAL_SEGMENTS];
	double t0, newest, sxx = 0, sxy = 0, slope, rss = 0, se, eps_term = 0, oldest;
	int i, j, ns = 0, n = 0, left_out = 0, cur = -2;

	if (c->n < MIN_POINTS)
		return -1;
	newest = c->raw[idx(c, 0)];
	t0 = newest;
	oldest = newest;
	for (i = 0; i < c->n; i++) {
		int k = idx(c, i);
		double x;

		if (newest - c->raw[k] > window)
			break;
		if (c->seg[k] < 0) {
			oldest = c->raw[k];
			left_out++;
			continue;
		}
		if (ns == 0 || (!one_level && c->seg[k] != cur)) {
			if (ns == SDR_CRYSTAL_SEGMENTS)
				break;
			cur = c->seg[k];
			memset(&sg[ns], 0, sizeof(sg[ns]));
			sg[ns].first = i;
			ns++;
		}
		oldest = c->raw[k];
		x = c->raw[k] - t0;
		sg[ns - 1].n++;
		sg[ns - 1].last = i;
		sg[ns - 1].sx += x;
		sg[ns - 1].sy += c->d[k];
		n++;
	}
	if (n < MIN_POINTS)
		return -1;
	/* about each segment's own mean */
	for (j = 0; j < ns; j++) {
		sg[j].mx = sg[j].sx / sg[j].n;
		sg[j].my = sg[j].sy / sg[j].n;
		for (i = sg[j].first; i <= sg[j].last; i++) {
			int k = idx(c, i);
			double x, y;

			if (c->seg[k] < 0)
				continue;
			x = c->raw[k] - t0 - sg[j].mx;
			y = c->d[k] - sg[j].my;
			sg[j].sxx += x * x;
			sg[j].sxy += x * y;
		}
		sxx += sg[j].sxx;
		sxy += sg[j].sxy;
	}
	if (sxx <= 0.0 || n - ns - 1 < 1)
		return -1;
	slope = sxy / sxx;
	for (j = 0; j < ns; j++) {
		for (i = sg[j].first; i <= sg[j].last; i++) {
			int k = idx(c, i);
			double r;

			if (c->seg[k] < 0)
				continue;
			r = c->d[k] - sg[j].my - slope * (c->raw[k] - t0 - sg[j].mx);
			rss += r * r;
		}
		/* NTP's error at the segment's ends tilts its slope by up to
		 * (eps + eps) / span; the slope is the segments' by their weight */
		if (sg[j].sxx > 0.0) {
			double span = c->raw[idx(c, sg[j].first)] - c->raw[idx(c, sg[j].last)];

			eps_term += sg[j].sxx / sxx * (c->eps[idx(c, sg[j].first)] + c->eps[idx(c, sg[j].last)]) / span;
		}
	}
	se = sqrt(rss / (n - ns - 1) / sxx);
	f->n = n;
	f->segments = ns;
	f->left_out = left_out;
	f->span = newest - oldest;
	f->ppm = slope * 1e6;
	f->noise = 3.0 * se * 1e6;
	f->bound = f->noise + eps_term * 1e6;
	return 0;
}

/* the fit over a window: by segments; but NTP that runs the time at a wrong
 * frequency and slews what that adds up to out at each poll (a sawtooth:
 * timesyncd started again) makes a segment of each tooth, and their slope is
 * that wrong frequency. Over the long run NTP keeps the time on UTC, so with
 * a few segments the line through all of them at one level must agree; if it
 * does not, the time was slewed back to it again and again: that line. */
static int fit_window(const sdr_crystal_t *c, double window, sdr_crystal_fit_t *f)
{
	sdr_crystal_fit_t one;

	if (fit(c, window, 0, f) < 0)
		return -1;
	f->one_level = 0;
	if (f->segments >= 3 && fit(c, window, 1, &one) == 0 && fabs(f->ppm - one.ppm) > one.bound) {
		*f = one;
		f->one_level = 1;
	}
	return 0;
}

int sdr_crystal_get(const sdr_crystal_t *c, sdr_crystal_fit_t *f)
{
	static const double longer[] = { SDR_CRYSTAL_WINDOW_MID, SDR_CRYSTAL_WINDOW_MAX };
	sdr_crystal_fit_t w;
	unsigned i;

	if (fit_window(c, SDR_CRYSTAL_WINDOW, f) < 0)
		return -1;
	/* not certain enough: a longer span, if there is one */
	for (i = 0; i < sizeof(longer) / sizeof(longer[0]); i++) {
		if (fit_window(c, longer[i], &w) == 0 && w.span > f->span + SDR_CRYSTAL_INTERVAL && w.bound < f->bound)
			*f = w;
	}
	return 0;
}

/* the rate (ppm) between the point at (raw, d) and the one SDR_CRYSTAL_RATE_SPAN
 * before it, against the slope; 'back': that point's index (0: a new one) */
static double rate_dev(const sdr_crystal_t *c, double raw, double d, int back, double slope)
{
	int i, k;

	for (i = back; i < c->n && raw - c->raw[idx(c, i)] < SDR_CRYSTAL_RATE_SPAN; i++)
		;
	if (i >= c->n)
		return NAN;
	k = idx(c, i);
	if (raw - c->raw[k] > 2.0 * SDR_CRYSTAL_RATE_SPAN)
		return NAN;
	return ((d - c->d[k]) / (raw - c->raw[k]) - slope) * 1e6;
}

static int cmp_double(const void *a, const void *b)
{
	double x = *(const double *)a, y = *(const double *)b;

	return (x > y) - (x < y);
}

/* the rate a point may be off the line before NTP counts as slewing: five times
 * the usual scatter of the rates over the last SDR_CRYSTAL_WINDOW (robust: the
 * median), SDR_CRYSTAL_SLEWING at least */
static double slewing_limit(const sdr_crystal_t *c, double slope)
{
	double dev[SDR_CRYSTAL_POINTS];
	double newest = c->raw[idx(c, 0)], v, sigma;
	int i, m = 0;

	for (i = 0; i < c->n && newest - c->raw[idx(c, i)] <= SDR_CRYSTAL_WINDOW; i++) {
		int k = idx(c, i);

		v = rate_dev(c, c->raw[k], c->d[k], i + 1, slope);
		if (isfinite(v))
			dev[m++] = fabs(v);
	}
	if (m < 10)
		return INFINITY;
	qsort(dev, m, sizeof(double), cmp_double);
	sigma = 1.4826 * dev[m / 2];
	return (5.0 * sigma > SDR_CRYSTAL_SLEWING) ? 5.0 * sigma : SDR_CRYSTAL_SLEWING;
}

static void restart(sdr_crystal_t *c, double raw, double realtime)
{
	c->n = c->head = 0;
	c->d0 = realtime - raw;
	c->seg_now = 0;
	c->slewing_since = 0.0;
	c->restarts++;
}

int sdr_crystal_add(sdr_crystal_t *c, double raw, double realtime, int synced, double eps)
{
	double d;
	int restarted = 0, seg;

	if (!isfinite(raw) || !isfinite(realtime))
		return 0;
	c->synced = synced;
	if (eps <= 0.0 || !isfinite(eps))
		eps = SDR_CRYSTAL_EPS_SNTP;
	if (!synced) {
		if (c->n > 0) {
			restart(c, raw, realtime);
			return 1;
		}
		return 0;
	}
	if (c->n == 0) {
		c->d0 = realtime - raw;
		c->seg_now = 0;
		c->slewing_since = 0.0;
	}
	d = realtime - raw - c->d0;
	seg = c->seg_now;
	if (c->n > 0) {
		int k = idx(c, 0);
		double dt = raw - c->raw[k];
		sdr_crystal_fit_t f;
		int have = (fit_window(c, SDR_CRYSTAL_WINDOW, &f) == 0);
		double slope = have ? f.ppm * 1e-6 : 0.0;

		/* a step of the time (or of raw: a suspend) against the line so far */
		if (dt <= 0.0 || fabs(d - c->d[k] - slope * dt) > SDR_CRYSTAL_STEP + 500e-6 * dt) {
			restart(c, raw, realtime);
			d = 0.0;
			seg = 0;
			restarted = 1;
		} else if (have) {
			/* NTP slewing: the rate over SDR_CRYSTAL_RATE_SPAN against the
			 * line (once its slope is known that well; NTP's error at its
			 * ends, a bias of the whole line, does not tell slewing), more
			 * than its usual scatter does */
			double dev = rate_dev(c, raw, d, 0, slope), lim = slewing_limit(c, slope);

			if (f.span >= 600.0 && f.noise < 0.5 * SDR_CRYSTAL_SLEWING && isfinite(dev) && fabs(dev) > lim) {
				if (c->slewing_since == 0.0) {
					c->slewing_since = raw;
					c->slews++;
				}
				seg = -1;
			} else if (c->slewing_since != 0.0) {
				c->slewing_since = 0.0;
				seg = ++c->seg_now;
			}
			if (c->slewing_since != 0.0 && raw - c->slewing_since > SDR_CRYSTAL_SLEWING_MAX) {
				/* not NTP: the crystal moved */
				restart(c, raw, realtime);
				d = 0.0;
				seg = 0;
				restarted = 1;
			}
		}
	}
	c->raw[c->head] = raw;
	c->d[c->head] = d;
	c->eps[c->head] = eps;
	c->seg[c->head] = seg;
	c->head = (c->head + 1) % SDR_CRYSTAL_POINTS;
	if (c->n < SDR_CRYSTAL_POINTS)
		c->n++;
	return restarted;
}

void sdr_crystal_poll(sdr_crystal_t *c)
{
	struct timespec r1, u, r2;
	struct timex tx;
	double raw, eps;
	int state, synced;

	clock_gettime(CLOCK_MONOTONIC_RAW, &r1);
	if (c->t_last != 0.0 && (double)r1.tv_sec + r1.tv_nsec / 1e9 - c->t_last < SDR_CRYSTAL_INTERVAL)
		return;
	/* the time between two raw readings: both clocks at one moment */
	clock_gettime(CLOCK_REALTIME, &u);
	clock_gettime(CLOCK_MONOTONIC_RAW, &r2);
	raw = 0.5 * ((double)r1.tv_sec + r1.tv_nsec / 1e9 + (double)r2.tv_sec + r2.tv_nsec / 1e9);
	c->t_last = raw;
	memset(&tx, 0, sizeof(tx));
	state = ntp_adjtime(&tx);
	synced = (state >= 0 && state != TIME_ERROR && !(tx.status & STA_UNSYNC));
	c->kernel_ppm = (double)tx.freq / 65536.0;
	/* the kernel's estimated error (us): chrony and ntpd keep it; timesyncd does not */
	eps = (tx.esterror > 0 && tx.esterror < 100000) ? tx.esterror * 1e-6 : 0.0;
	c->eps_now = eps;
	sdr_crystal_add(c, raw, (double)u.tv_sec + u.tv_nsec / 1e9, synced, eps);
}
