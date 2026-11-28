/* The device clock's drift against the PC's clocks: history, fits, the carrier trim decision
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <string.h>
#include <math.h>
#include "clock_drift.h"

/* Between two points the PC's UTC may move against the raw clock by the PC crystal's error plus
 * NTP's slew (the kernel slews at most 500 ppm): more is a step of the clock. The device against
 * the raw clock: its error plus the PC crystal's, some 100 ppm at most; more is a jump of the
 * device time. Each plus 1 ms of read jitter. */
#define UTC_STEP_PPM	600e-6
#define DEVICE_JUMP_PPM	200e-6
#define READ_JITTER_S	1e-3

void clock_eps_init(clock_eps_t *w)
{
	memset(w, 0, sizeof(*w));
}

static int eps_idx(const clock_eps_t *w, int back)	/* back 0: the newest */
{
	return (w->head - 1 - back + 2 * CLOCK_EPS_VALUES) % CLOCK_EPS_VALUES;
}

void clock_eps_add(clock_eps_t *w, double t, double eps, long long id)
{
	int k;

	if (w->n) {
		k = eps_idx(w, 0);
		if (w->id[k] == id) {
			/* the same exchange read again */
			if (eps > w->eps[k])
				w->eps[k] = eps;
			return;
		}
	}
	w->t[w->head] = t;
	w->eps[w->head] = eps;
	w->id[w->head] = id;
	w->head = (w->head + 1) % CLOCK_EPS_VALUES;
	if (w->n < CLOCK_EPS_VALUES)
		w->n++;
}

double clock_eps_bound(const clock_eps_t *w, double t)
{
	double bound = 0.0, until = INFINITY;
	int i, k, kept = 0;

	/* newest first; 'until' = when the next (newer) value came, the end of this one's time in
	 * force */
	for (i = 0; i < w->n; i++) {
		k = eps_idx(w, i);
		if (w->t[k] > t) {
			until = w->t[k];
			continue;	/* not yet in force at t */
		}
		if (kept >= 2 && until <= t - CLOCK_EPS_WINDOW_S)
			break;	/* this one and all older ones ended before the period */
		kept++;
		if (w->eps[k] > bound)
			bound = w->eps[k];
		until = w->t[k];
	}
	return bound;
}

void clock_drift_init(clock_drift_t *cd)
{
	memset(cd, 0, sizeof(*cd));
}

static int idx(const clock_drift_t *cd, int back)	/* back 0: the newest */
{
	return (cd->head - 1 - back + 2 * CLOCK_DRIFT_POINTS) % CLOCK_DRIFT_POINTS;
}

int clock_drift_add(clock_drift_t *cd, double raw, double device, double utc, int ntp, double eps)
{
	int rc = 0, last;

	if (cd->n) {
		double dt;

		last = idx(cd, 0);
		dt = raw - cd->t[last];
		if (dt <= 0.0)
			return 0;
		if (fabs((device - raw) - cd->d_raw[last]) > DEVICE_JUMP_PPM * dt + READ_JITTER_S) {
			cd->n = cd->head = cd->utc_n = 0;
			cd->device_restarts++;
			rc = 2;
		} else if (cd->utc_n && fabs((device - utc) - cd->d_utc[last] - ((device - raw) - cd->d_raw[last])) > UTC_STEP_PPM * dt + READ_JITTER_S) {
			cd->utc_n = 0;
			cd->utc_restarts++;
			rc = 1;
		}
	}
	if (!ntp && cd->utc_n) {
		cd->utc_n = 0;
		cd->utc_restarts++;
		rc = rc ? rc : 1;
	}
	cd->t[cd->head] = raw;
	cd->d_raw[cd->head] = device - raw;
	cd->d_utc[cd->head] = device - utc;
	cd->eps[cd->head] = eps;
	cd->head = (cd->head + 1) % CLOCK_DRIFT_POINTS;
	if (cd->n < CLOCK_DRIFT_POINTS)
		cd->n++;
	if (ntp && cd->utc_n < cd->n)
		cd->utc_n++;
	return rc;
}

/* least squares through the newest n points */
static int fit(const clock_drift_t *cd, const double *d, int n, clock_fit_t *f)
{
	double t0, d0, mx = 0.0, my = 0.0, sxx = 0.0, sxy = 0.0, res = 0.0, x, y;
	int i, k;

	memset(f, 0, sizeof(*f));
	if (n < 3)
		return -1;
	k = idx(cd, n - 1);
	t0 = cd->t[k];
	d0 = d[k];
	for (i = 0; i < n; i++) {
		k = idx(cd, i);
		mx += cd->t[k] - t0;
		my += d[k] - d0;
	}
	mx /= n;
	my /= n;
	for (i = 0; i < n; i++) {
		k = idx(cd, i);
		x = cd->t[k] - t0 - mx;
		y = d[k] - d0 - my;
		sxx += x * x;
		sxy += x * y;
	}
	if (sxx <= 0.0)
		return -1;
	f->slope = sxy / sxx;
	for (i = 0; i < n; i++) {
		k = idx(cd, i);
		x = cd->t[k] - t0 - mx;
		y = d[k] - d0 - my;
		res += (y - f->slope * x) * (y - f->slope * x);
	}
	f->n = n;
	f->span = cd->t[idx(cd, 0)] - t0;
	f->scatter = sqrt(res / (n - 2));
	f->se = f->scatter / sqrt(sxx);
	return 0;
}

int clock_drift_fit_raw(const clock_drift_t *cd, clock_fit_t *f)
{
	return fit(cd, cd->d_raw, cd->n, f);
}

int clock_drift_fit_utc(const clock_drift_t *cd, clock_fit_t *f)
{
	if (fit(cd, cd->d_utc, cd->utc_n, f) < 0)
		return -1;
	/* NTP's error at each end as it was then */
	f->eps_first = cd->eps[idx(cd, cd->utc_n - 1)];
	f->eps_last = cd->eps[idx(cd, 0)];
	return 0;
}

double clock_drift_utc_walk(const clock_drift_t *cd)
{
	if (cd->utc_n < 2)
		return 0.0;
	return cd->d_utc[idx(cd, 0)] - cd->d_utc[idx(cd, cd->utc_n - 1)];
}

double clock_fit_utc_bound(const clock_fit_t *f)
{
	if (f->n < 3 || f->span <= 0.0)
		return INFINITY;
	return (3.0 * f->se + (f->eps_first + f->eps_last) / f->span) * 1e6;
}

void clock_trim_init(clock_trim_t *tr)
{
	memset(tr, 0, sizeof(*tr));
	tr->min_span = 1800.0;
	tr->max_step = 0.1;
	tr->min_interval = 600.0;
}

double clock_trim_decide(clock_trim_t *tr, const clock_fit_t *utc, double static_ppm, double now)
{
	double r, bound, step;
	int sign;

	if (utc->n < 3 || utc->span < tr->min_span)
		return 0.0;
	r = utc->slope * 1e6 + static_ppm + tr->applied;
	bound = clock_fit_utc_bound(utc);
	tr->residual = r;
	tr->bound = bound;
	if (tr->steps && now - tr->last_t < tr->min_interval)
		return 0.0;
	step = -r;
	if (step > tr->max_step)
		step = tr->max_step;
	if (step < -tr->max_step)
		step = -tr->max_step;
	/* certain to help: the true error is more than half a step on r's side */
	if (fabs(r) - bound <= fabs(step) / 2.0)
		return 0.0;
	sign = (step > 0.0) ? 1 : -1;
	if (tr->last_sign && sign != tr->last_sign) {
		if (fabs(r) - 2.0 * bound <= fabs(step))
			return 0.0;
		tr->reversals++;
	}
	tr->applied += step;
	tr->last_t = now;
	tr->last_sign = sign;
	tr->steps++;
	return step;
}

void clock_grid_init(clock_grid_t *g, double prior_rate)
{
	memset(g, 0, sizeof(*g));
	g->min_span = 600.0;
	g->max_slew = 40e-6;
	g->min_step = 0.5e-6;
	g->rate = prior_rate;
	g->rate_bound = INFINITY;
}

double clock_grid_decide(clock_grid_t *g, const clock_fit_t *utc, double prior_rate, double elapsed, double interval)
{
	double bound, d, diff, max;

	if (utc && utc->n >= 3 && utc->span >= g->min_span) {
		bound = clock_fit_utc_bound(utc);
		/* only a better estimate replaces the one in use */
		if (bound < g->rate_bound) {
			g->rate_bound = bound;
			d = utc->slope - prior_rate;
			g->rate = prior_rate;
			if (fabs(d) > bound * 1e-6)
				g->rate += copysign(fabs(d) - bound * 1e-6, d);
		}
	}
	/* a slow device (rate < 0) sends the grid late: it is moved earlier */
	g->target = -g->rate * elapsed;
	diff = g->target - g->applied;
	if (fabs(diff) < g->min_step)
		return 0.0;
	max = g->max_slew * interval;
	if (diff > max)
		diff = max;
	if (diff < -max)
		diff = -max;
	g->applied += diff;
	g->steps++;
	return diff;
}
