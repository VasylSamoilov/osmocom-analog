/* Asynchronous sample rate converter: two clocks of one nominal rate
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * As zita-ajbridge or JACK's alsa_in: the producer's samples (one clock)
 * through the variable ratio resampler (resamp_var.h) into a buffer the
 * consumer (the other clock, e.g. a sound card) empties. The consumer side
 * reports the buffer's fill now and then (asrc_update()); a delay-locked
 * loop on it gives the ratio: second order (PI, damping 0.707), slow (a
 * bandwidth well below 0.1 Hz: ASRC_BANDWIDTH_START_HZ to lock, narrowed
 * to the bandwidth given, since the fill sampled at the consumer's periods
 * beats with the producer's blocks at a few 0.01 Hz), the fill error
 * low-passed first (the fill moves by whole blocks and periods between the
 * reports), the ratio clamped to ASRC_MAX_PPM. A jump of the fill (a stall, an underrun: more than the
 * re-centre threshold off) re-centres the target on the fill once instead
 * of slewing for minutes: the ratio held at the drift estimate (kept) for
 * ASRC_RECENTRE_S, the target the fill's mean over that time.
 */

#ifndef _ASRC_H
#define _ASRC_H

#include "resamp_var.h"

#define ASRC_MAX_PPM		1000.0
#define ASRC_BANDWIDTH_START_HZ	0.05	/* the loop's natural frequency at the start (to lock) */
#define ASRC_BANDWIDTH_HZ	0.005	/* ... and after the narrowing (to hold) */
#define ASRC_NARROW_S		20.0	/* the narrowing's time constant */
#define ASRC_RECENTRE_S		1.0	/* after a jump: the fill's mean over this, the new target */

typedef struct asrc {
	resamp_var_t	rv;
	int		rate;
	double		target;		/* fill target (samples), re-centred after a jump */
	double		target_init;
	double		recentre;	/* threshold (samples off the target) */
	double		bw, bw_start, bw_final;	/* the loop's natural frequency now, at the start, at the end (Hz) */
	double		kp, ki;		/* per sample of error: ratio, ratio per second */
	double		tau;		/* prefilter (1 / (4 w)) */
	double		t_start;
	double		err;		/* low-passed fill error */
	double		integ;		/* the integrator: the drift estimate (ratio - 1) */
	double		ratio;
	double		t_last;
	int		started;
	int		recentres;	/* how many */
	int		pending;	/* re-centring: the fill's mean being taken */
	double		pend_start, pend_sum;
	int		pend_n;
	double		fill;		/* the last one reported */
} asrc_t;

/* rate: nominal (Hz); target_fill: the buffer's fill to hold (samples);
 * bandwidth_hz 0: ASRC_BANDWIDTH_HZ (the final one); recentre 0: 4 x target_fill.
 * phases 0, atten 0: resamp_var's defaults. 0 or <0. */
int asrc_init(asrc_t *a, int channels, int rate, double target_fill, double bandwidth_hz, double recentre);
void asrc_exit(asrc_t *a);
/* the producer's samples at the ratio now (see resamp_var_process()) */
int asrc_process(asrc_t *a, sample_t **in, int n, sample_t **out, int max);
int asrc_max_out(const asrc_t *a, int n);
/* the consumer side: the buffer's fill (samples) at time (seconds, a
 * monotonic clock), e.g. once per period; the ratio follows */
void asrc_update(asrc_t *a, double fill, double time);
/* begin with a target that is known, the mean of the buffer's fill at this time:
 * with the final bandwidth from the start, the drift estimate stays */
void asrc_start(asrc_t *a, double target_fill, double time);
double asrc_ratio(const asrc_t *a);
/* (ratio - 1) in ppm: the producer's clock against the consumer's */
double asrc_ppm(const asrc_t *a);
/* the samples of the resampler's delay (resamp_var_delay()) */
double asrc_delay(const asrc_t *a);

#endif /* _ASRC_H */
