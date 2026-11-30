/* Rational polyphase resampler P/Q (complex)
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Output rate = input rate * P / Q (P, Q coprime, either direction).
 * Linear phase lowpass, Kaiser window, designed at the upsampled rate P * fin:
 * passband 0 .. RESAMP_PASS, stopband from RESAMP_STOP of the lower of the
 * two rates, attenuation RESAMP_ATTEN_DB (as the order 64 halfband).
 */

#ifndef _RESAMP_H
#define _RESAMP_H

#include "../libsample/sample.h"

#define RESAMP_ATTEN_DB	100.0
#define RESAMP_PASS	0.4	/* passband edge, fraction of the lower rate */
#define RESAMP_STOP	0.5	/* stopband edge, fraction of the lower rate: nothing folds into its band */

typedef struct resamp {
	int		p, q;		/* up, down */
	int		len;		/* taps per phase = input samples in the window */
	double		*h;		/* p rows of len taps, row 'phase' in window order (oldest first) */
	int		ptr;		/* ring position */
	double		*buf_i, *buf_q;	/* ring of len input samples, stored twice */
	int		phase;		/* output position within the current input, in 1/p input samples */
	int		taps;		/* of the filter designed (odd; its centre is the delay) */
} resamp_t;

int resamp_init(resamp_t *r, int in_rate, int out_rate);
/* the same with own band edges (Hz): flat to pass_hz, atten from stop_hz on
 * (what folds or images onto 0 .. pass_hz must lie beyond stop_hz) */
int resamp_init_band(resamp_t *r, int in_rate, int out_rate, double pass_hz, double stop_hz, double atten);
/* no rate change (P = Q = 1): a linear phase low-pass of the same design at
 * rate, flat to pass_hz, atten from stop_hz on; one output per input
 * (resamp_process() returns 1), delay resamp_delay() */
int resamp_init_filter(resamp_t *r, int rate, double pass_hz, double stop_hz, double atten);
/* the same, at least taps long (odd; the filter centred, zeros each side):
 * the delay (taps - 1) / 2 whatever the band, for a filter whose band
 * changes (resamp_filter_change()) */
int resamp_init_filter_taps(resamp_t *r, int rate, double pass_hz, double stop_hz, double atten, int taps);
/* new band edges for such a filter: the same length, its window (the
 * samples in it) kept, no step in the signal, the delay unchanged. 0, or
 * -EINVAL and nothing changed if the band needs more taps than it has. */
int resamp_filter_change(resamp_t *r, int rate, double pass_hz, double stop_hz, double atten);
void resamp_exit(resamp_t *r);

/* One input sample; writes 0 or more output samples (at most
 * resamp_max_out()) and returns their number. */
int resamp_process(resamp_t *r, sample_t in_i, sample_t in_q, sample_t *out_i, sample_t *out_q);
int resamp_max_out(const resamp_t *r);
/* input samples needed for m (> 0) more output samples */
int resamp_need(const resamp_t *r, int m);
/* output samples that n more input samples give */
int resamp_gives(const resamp_t *r, int n);

/* Delay and alignment. The filter is linear phase: output k (from 0) is the
 * input signal at time (k q - delay p) / p input samples, delay in input
 * samples (the filter's centre, (taps - 1) / 2 of 1/p input samples). */
double resamp_delay(const resamp_t *r);
/* the outputs that follow taken units / p input samples later (units >= 0):
 * the delay less by that */
void resamp_shift(resamp_t *r, int units);
/* before the first input: the delay taken out, output k is the input at
 * time k q / p (exactly; the first outputs come once their centre is in) */
void resamp_align(resamp_t *r);

#endif /* _RESAMP_H */
