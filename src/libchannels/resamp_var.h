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
 * Output rate = input rate * ratio, ratio near 1 (two clocks of one nominal
 * rate, e.g. an SDR's and a sound card's), changed at any time in small
 * steps by a control loop. A polyphase bank of the resampler's Kaiser
 * low-pass (resamp_init_band(), phases rows of len taps), linear phase, flat
 * to RESAMP_VAR_PASS, stopped from RESAMP_VAR_STOP of the input rate; an
 * output between two phases is the linear interpolation of their taps. All
 * channels share one position (stereo, IQ: the same phase on all).
 */

#ifndef _RESAMP_VAR_H
#define _RESAMP_VAR_H

#include "resamp.h"

#define RESAMP_VAR_PASS		0.4	/* fraction of the input rate */
#define RESAMP_VAR_STOP		0.49	/* fraction of the input rate: alias free for a ratio down to 0.98 */
#define RESAMP_VAR_PHASES	256
#define RESAMP_VAR_ATTEN_DB	100.0
#define RESAMP_VAR_MIN		0.5	/* ratio range accepted */
#define RESAMP_VAR_MAX		2.0

typedef struct resamp_var {
	resamp_t	bank;		/* the filter: bank.p phases, bank.len taps each */
	int		channels;
	int		len;		/* taps per phase */
	int		phases;
	double		*coef;		/* one output's taps (len + 1, over the window and the newest sample) */
	double		**buf;		/* per channel: window of len + 1 inputs, stored twice */
	int		ptr;
	double		t;		/* next output, in input samples after the window's second newest */
	double		step;		/* input samples per output (1 / ratio) */
	double		ratio;
} resamp_var_t;

/* phases: 0 = RESAMP_VAR_PHASES; atten_db: 0 = RESAMP_VAR_ATTEN_DB. 0 or <0. */
int resamp_var_init(resamp_var_t *r, int channels, int phases, double atten_db);
void resamp_var_exit(resamp_var_t *r);
/* output samples per input sample (out rate / in rate); from the next output
 * on, its position continuous (no step in the signal): 0, or -EINVAL out of
 * RESAMP_VAR_MIN .. RESAMP_VAR_MAX */
int resamp_var_set_ratio(resamp_var_t *r, double ratio);
/* the most outputs n inputs give at the ratio now */
int resamp_var_max_out(const resamp_var_t *r, int n);
/* n inputs per channel (in[c][0 .. n-1]) to out[c][], at most max (at least
 * resamp_var_max_out(n), else -EINVAL and nothing done); returns the outputs */
int resamp_var_process(resamp_var_t *r, sample_t **in, int n, sample_t **out, int max);
/* output k (from 0) is the input at time k / ratio - delay (input samples;
 * at a constant ratio from the start) */
double resamp_var_delay(const resamp_var_t *r);

#endif /* _RESAMP_VAR_H */
