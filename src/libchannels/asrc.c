/* Asynchronous sample rate converter, see asrc.h
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * The loop: the fill moves as fill' = rate (u - d), u = ratio - 1, d the
 * consumer's clock off the producer's. u = -(kp e + integral of ki e) gives
 * s^2 + rate kp s + rate ki = 0: rate ki = w^2, rate kp = 2 zeta w. The
 * integrator holds d in the steady state. The prefilter's pole (1 / tau) is
 * kept well above w.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "asrc.h"

#define ZETA	0.707

/* the gains for a natural frequency of bw Hz; the prefilter four times
 * faster than the loop */
static void set_bandwidth(asrc_t *a, double bw)
{
	double w = 2.0 * M_PI * bw;

	a->bw = bw;
	a->kp = 2.0 * ZETA * w / a->rate;
	a->ki = w * w / a->rate;
	a->tau = 1.0 / (4.0 * w);
}

int asrc_init(asrc_t *a, int channels, int rate, double target_fill, double bandwidth_hz, double recentre)
{
	int rc;

	memset(a, 0, sizeof(*a));
	if (rate <= 0 || target_fill < 0.0)
		return -EINVAL;
	if (bandwidth_hz <= 0.0)
		bandwidth_hz = ASRC_BANDWIDTH_HZ;
	rc = resamp_var_init(&a->rv, channels, 0, 0.0);
	if (rc < 0)
		return rc;
	a->rate = rate;
	a->target = a->target_init = target_fill;
	a->recentre = (recentre > 0.0) ? recentre : 4.0 * target_fill;
	a->bw_final = bandwidth_hz;
	a->bw_start = (ASRC_BANDWIDTH_START_HZ > bandwidth_hz) ? ASRC_BANDWIDTH_START_HZ : bandwidth_hz;
	set_bandwidth(a, a->bw_start);
	a->ratio = 1.0;
	return 0;
}

void asrc_exit(asrc_t *a)
{
	resamp_var_exit(&a->rv);
	memset(a, 0, sizeof(*a));
}

int asrc_process(asrc_t *a, sample_t **in, int n, sample_t **out, int max)
{
	return resamp_var_process(&a->rv, in, n, out, max);
}

int asrc_max_out(const asrc_t *a, int n)
{
	/* at the most the loop can set */
	return (int)ceil(n * (1.0 + ASRC_MAX_PPM * 1e-6)) + resamp_var_max_out(&a->rv, 0) + 1;
}

void asrc_start(asrc_t *a, double target_fill, double time)
{
	a->target = target_fill;
	a->err = 0.0;
	a->pending = 0;
	a->started = 1;
	a->t_last = a->t_start = time;
	set_bandwidth(a, a->bw_final);
}

void asrc_update(asrc_t *a, double fill, double time)
{
	double e, dt, u, lim = ASRC_MAX_PPM * 1e-6;

	a->fill = fill;
	e = fill - a->target;
	if (!a->started) {
		a->started = 1;
		a->t_last = a->t_start = time;
		a->err = e;
		return;
	}
	dt = time - a->t_last;
	if (dt <= 0.0)
		return;
	a->t_last = time;
	/* fast to lock, then slow: from bw_start to bw_final (the fill's
	 * measurement has beats of the two periods, a slow loop leaves them) */
	if (a->bw > a->bw_final)
		set_bandwidth(a, a->bw_final + (a->bw_start - a->bw_final) * exp(-(time - a->t_start) / ASRC_NARROW_S));
	/* a jump (a stall, an underrun): the target re-centred on the fill's
	 * mean over ASRC_RECENTRE_S (one report is off by a block and a period),
	 * meanwhile the ratio at the drift estimate (which stays) */
	if (!a->pending && fabs(e) > a->recentre) {
		a->pending = 1;
		a->pend_start = time;
		a->pend_sum = 0.0;
		a->pend_n = 0;
		a->recentres++;
	}
	if (a->pending) {
		a->pend_sum += fill;
		a->pend_n++;
		if (time - a->pend_start < ASRC_RECENTRE_S) {
			a->ratio = 1.0 + a->integ;
			resamp_var_set_ratio(&a->rv, a->ratio);
			return;
		}
		a->target = a->pend_sum / a->pend_n;
		a->err = 0.0;
		a->pending = 0;
		e = fill - a->target;
	}
	/* the measurement's jitter out (first order) */
	a->err += (e - a->err) * ((dt < a->tau) ? dt / a->tau : 1.0);
	/* PI; the integrator kept within the clamp (no windup) */
	a->integ -= a->ki * a->err * dt;
	if (a->integ > lim)
		a->integ = lim;
	if (a->integ < -lim)
		a->integ = -lim;
	u = a->integ - a->kp * a->err;
	if (u > lim)
		u = lim;
	if (u < -lim)
		u = -lim;
	a->ratio = 1.0 + u;
	resamp_var_set_ratio(&a->rv, a->ratio);
}

double asrc_ratio(const asrc_t *a)
{
	return a->ratio;
}

double asrc_ppm(const asrc_t *a)
{
	return (a->ratio - 1.0) * 1e6;
}

double asrc_delay(const asrc_t *a)
{
	return resamp_var_delay(&a->rv);
}
