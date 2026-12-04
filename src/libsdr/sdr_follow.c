/* A crystal correction that follows its estimate slowly, see sdr_follow.h
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <math.h>
#include "sdr_follow.h"

void sdr_follow_init(sdr_follow_t *f, double start_ppm, double slew_ppm_s, double max_ppm)
{
	f->slew = slew_ppm_s;
	f->max = max_ppm;
	f->start = f->target = f->now = start_ppm;
	f->t_last = 0.0;
	f->have_t = 0;
	f->have_target = 0;
	f->ignored = 0;
}

double sdr_follow_estimate(sdr_follow_t *f, double ppm, int valid)
{
	double d;

	if (!valid)
		return 0.0;
	if (!isfinite(ppm) || fabs(ppm) > f->max) {
		f->ignored++;
		return 0.0;
	}
	d = ppm - f->target;
	f->target = ppm;
	f->have_target = 1;
	return d;
}

double sdr_follow_step(sdr_follow_t *f, double t)
{
	double dt, step;

	if (!isfinite(t))
		return f->now;
	if (!f->have_t) {
		f->have_t = 1;
		f->t_last = t;
		return f->now;
	}
	dt = t - f->t_last;
	if (dt <= 0.0)
		return f->now;
	f->t_last = t;
	step = f->slew * dt;
	if (f->target > f->now + step)
		f->now += step;
	else if (f->target < f->now - step)
		f->now -= step;
	else
		f->now = f->target;
	return f->now;
}

int sdr_follow_error(const sdr_follow_t *f, double *ppm)
{
	if (!f->have_target)
		return -1;
	*ppm = f->now - f->target;
	return 0;
}
