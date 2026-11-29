/* Variable ratio resampler (clock drift between two clocks of one rate)
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * The bank is resamp_init_band() upsampling by P (= phases): row ph (oldest
 * first) over a window of len inputs ending at x[m] gives the signal at
 * m + ph / P - delay. An output at m + t (0 <= t < 1) takes rows ph =
 * floor(t P) and ph + 1, weighted by the fraction a; ph + 1 = P is row 0 over
 * the window ending at x[m + 1]. The taps of one output are made once over
 * a window of len + 1 inputs (x[m - len + 1] .. x[m + 1]) and used for every
 * channel.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "resamp_var.h"

#define DESIGN_RATE	1000	/* the bank's design: input rate 1000, output 1000 P (only the ratio counts) */

int resamp_var_init(resamp_var_t *r, int channels, int phases, double atten_db)
{
	int c, rc;

	memset(r, 0, sizeof(*r));
	if (channels < 1 || phases < 0 || phases > 4096)
		return -EINVAL;
	if (!phases)
		phases = RESAMP_VAR_PHASES;
	if (atten_db <= 0.0)
		atten_db = RESAMP_VAR_ATTEN_DB;
	rc = resamp_init_band(&r->bank, DESIGN_RATE, DESIGN_RATE * phases, RESAMP_VAR_PASS * DESIGN_RATE, RESAMP_VAR_STOP * DESIGN_RATE, atten_db);
	if (rc < 0)
		return rc;
	r->channels = channels;
	r->phases = r->bank.p;
	r->len = r->bank.len;
	r->coef = calloc(r->len + 1, sizeof(*r->coef));
	r->buf = calloc(channels, sizeof(*r->buf));
	if (!r->coef || !r->buf) {
		resamp_var_exit(r);
		return -ENOMEM;
	}
	for (c = 0; c < channels; c++) {
		r->buf[c] = calloc(2 * (r->len + 1), sizeof(**r->buf));
		if (!r->buf[c]) {
			resamp_var_exit(r);
			return -ENOMEM;
		}
	}
	r->ratio = 1.0;
	r->step = 1.0;
	return 0;
}

void resamp_var_exit(resamp_var_t *r)
{
	int c;

	if (r->buf) {
		for (c = 0; c < r->channels; c++)
			free(r->buf[c]);
		free(r->buf);
	}
	free(r->coef);
	if (r->bank.h)
		resamp_exit(&r->bank);
	memset(r, 0, sizeof(*r));
}

int resamp_var_set_ratio(resamp_var_t *r, double ratio)
{
	if (!(ratio >= RESAMP_VAR_MIN && ratio <= RESAMP_VAR_MAX))
		return -EINVAL;
	r->ratio = ratio;
	r->step = 1.0 / ratio;
	return 0;
}

/* outputs at t + k step < n */
int resamp_var_max_out(const resamp_var_t *r, int n)
{
	double span = n - r->t;

	if (span <= 0.0)
		return 1;
	return (int)ceil(span / r->step) + 1;
}

/* the taps of an output at t: rows ph and ph + 1 over the window */
static void make_coef(resamp_var_t *r, double t)
{
	const int len = r->len, p = r->phases;
	const double *h = r->bank.h;
	double f = t * p, a, *c = r->coef;
	int ph = (int)f, k;
	const double *r0, *r1;

	if (ph >= p)
		ph = p - 1;
	a = f - ph;
	r0 = h + ph * len;
	if (ph + 1 < p) {
		r1 = r0 + len;
		for (k = 0; k < len; k++)
			c[k] = r0[k] + a * (r1[k] - r0[k]);
		c[len] = 0.0;
	} else {
		/* row 0 over the window one input newer */
		r1 = h;
		c[0] = (1.0 - a) * r0[0];
		for (k = 1; k < len; k++)
			c[k] = (1.0 - a) * r0[k] + a * r1[k - 1];
		c[len] = a * r1[len - 1];
	}
}

int resamp_var_process(resamp_var_t *r, sample_t **in, int n, sample_t **out, int max)
{
	const int w = r->len + 1, ch = r->channels;
	int i, c, k, count = 0;

	if (max < resamp_var_max_out(r, n))
		return -EINVAL;
	for (i = 0; i < n; i++) {
		/* the window: oldest first, the newest at w - 1 */
		for (c = 0; c < ch; c++)
			r->buf[c][r->ptr] = r->buf[c][r->ptr + w] = in[c][i];
		if (++r->ptr == w)
			r->ptr = 0;
		while (r->t < 1.0) {
			make_coef(r, r->t);
			for (c = 0; c < ch; c++) {
				const double *x = r->buf[c] + r->ptr, *cf = r->coef;
				double acc = 0.0;

				for (k = 0; k < w; k++)
					acc += cf[k] * x[k];
				out[c][count] = acc;
			}
			count++;
			r->t += r->step;
		}
		r->t -= 1.0;
	}
	return count;
}

/* the window's second newest sample is the output's time base: one input,
 * and the bank's centre (taps - 1) / 2 of 1/P input samples */
double resamp_var_delay(const resamp_var_t *r)
{
	return 1.0 + resamp_delay(&r->bank);
}
