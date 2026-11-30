/* The received carriers' offset: adapt the RX side, detect, advise
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

/*
 * Each data burst a decoder receives (an NMT frame, an AMPS RECC message)
 * gives the offset of its carrier (libsdr: the demodulated frequency's mean
 * over the burst, the data has no DC). The offsets of an SDR's channels, in
 * ppm of their frequencies, give its estimate: the median of the last
 * RX_OFFSET_WINDOW bursts (from RX_OFFSET_MIN on), its uncertainty 1.86 MAD /
 * sqrt(n) (the median's standard error, MAD scaled to a deviation), at least
 * 50 Hz. A burst further from the estimate (from 0 before there is one) than
 * the phone's tolerance + 5 ppm (an uncalibrated SDR) + 1 ppm is refused.
 *
 * Adapt, the RX side only: the channels that follow it (sender's
 * rx_offset_follow: NMT and AMPS channels) are trimmed onto it (ahead of the
 * channel filter), and the data channels' filters narrowed to the phone's
 * tolerance + the estimate's uncertainty (sdr_set_rx_uncertainty()). Nothing
 * else: no TX frequency, no --sdr-ppm, nothing kept - many phones take their
 * frequency from our TX, a correction fed back through them would chase
 * itself.
 *
 * Detect and advise: the estimate is logged with how it moves. It is what
 * arrives, not our crystal's error: a phone that follows our TX carries our
 * own error back (on an SDR whose TX and RX share a reference it largely
 * cancels), the others add their own. --sdr-ppm (recalibrate) measures the
 * crystal and applies it from the start.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libtime/get_time.h"
#include "sender.h"
#include "rx_offset.h"
#if defined(HAVE_SDR) && !defined(RX_OFFSET_TEST)
#include "../libsdr/sdr.h"
#endif

#define RX_OFFSET_FLOOR_HZ	50.0	/* the uncertainty at least */
#define RX_OFFSET_OWN_PPM	5.0	/* an uncalibrated SDR's error (the gate) */
#define RX_OFFSET_MARGIN_PPM	1.0
#define RX_OFFSET_LOG_PPM	0.2	/* a move logged */

void rx_offset_est_init(rx_offset_est_t *e)
{
	memset(e, 0, sizeof(*e));
}

static int cmp_double(const void *a, const void *b)
{
	double x = *(const double *)a, y = *(const double *)b;

	return (x > y) - (x < y);
}

static double median(double *v, int n)
{
	qsort(v, n, sizeof(*v), cmp_double);
	return (n & 1) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

int rx_offset_est_add(rx_offset_est_t *e, double ppm, double gate_ppm, double floor_ppm)
{
	double v[RX_OFFSET_WINDOW], med, mad;
	int i;

	if (!isfinite(ppm) || fabs(ppm - ((e->valid) ? e->est_ppm : 0.0)) > gate_ppm) {
		e->gated++;
		return -1;
	}
	e->ppm[e->pos] = ppm;
	e->pos = (e->pos + 1) % RX_OFFSET_WINDOW;
	if (e->n < RX_OFFSET_WINDOW)
		e->n++;
	if (e->n < RX_OFFSET_MIN)
		return 0;
	memcpy(v, e->ppm, e->n * sizeof(*v));
	med = median(v, e->n);
	for (i = 0; i < e->n; i++)
		v[i] = fabs(e->ppm[i] - med);
	mad = median(v, e->n);
	e->est_ppm = med;
	e->unc_ppm = 1.4826 * 1.2533 * mad / sqrt((double)e->n);
	if (e->unc_ppm < floor_ppm)
		e->unc_ppm = floor_ppm;
	e->valid = 1;
	return 0;
}

#if defined(HAVE_SDR) && !defined(RX_OFFSET_TEST)
/* one estimate per SDR (the master sender's device) */
#define RX_OFFSET_SDRS	4
static struct rx_offset_sdr {
	void		*audio;
	rx_offset_est_t	est;
	double		applied_ppm, applied_unc;	/* what the channels have */
	int		applied;
	double		logged_ppm, logged_time;
	double		first_ppm, first_time;
} sdrs[RX_OFFSET_SDRS];

static struct rx_offset_sdr *sdr_of(void *audio)
{
	int i;

	for (i = 0; i < RX_OFFSET_SDRS; i++) {
		if (sdrs[i].audio == audio)
			return &sdrs[i];
		if (!sdrs[i].audio) {
			sdrs[i].audio = audio;
			rx_offset_est_init(&sdrs[i].est);
			return &sdrs[i];
		}
	}
	return NULL;
}

void rx_offset_burst(sender_t *sender, double duration_s, double tol_ppm)
{
	rx_offset_burst_mod(sender, duration_s, tol_ppm, 0.0, 0.0);
}

void rx_offset_burst_mod(sender_t *sender, double duration_s, double tol_ppm, double mod_mean_hz, double lag_s)
{
	sender_t *master = sender->master ? sender->master : sender, *inst;
	struct rx_offset_sdr *s;
	int channel = sender_channel(sender);
	double hz, f = sender->empfangsfrequenz, floor_ppm, now, residual;

	/* an SDR only (its demodulator), not a wave file's samples */
	if (!master->audio || master->audio_open != sdr_open || master->wave_rx_play.fp || channel < 0 || f <= 0.0)
		return;
	if (sdr_rx_burst_offset_at(master->audio, channel, duration_s, lag_s, &hz) < 0)
		return;
	/* the modulation's own mean over the window (NRZ data is not balanced): not the carrier's */
	hz -= mod_mean_hz;
	s = sdr_of(master->audio);
	if (!s)
		return;
	floor_ppm = RX_OFFSET_FLOOR_HZ / f * 1e6;
	if (rx_offset_est_add(&s->est, hz / f * 1e6, tol_ppm + RX_OFFSET_OWN_PPM + RX_OFFSET_MARGIN_PPM, floor_ppm) < 0) {
		LOGP(DSENDER, LOGL_INFO, "RX offset: a burst %+.0f Hz (%+.2f ppm) off, too far from the others: not used\n", hz, hz / f * 1e6);
		return;
	}
	LOGP(DSENDER, LOGL_DEBUG, "RX offset: a burst %+.0f Hz (%+.2f ppm) off\n", hz, hz / f * 1e6);
	if (!s->est.valid)
		return;
	/* adapt: when the estimate moved by more than its uncertainty */
	if (s->applied && fabs(s->est.est_ppm - s->applied_ppm) <= s->est.unc_ppm
	 && fabs(s->est.unc_ppm - s->applied_unc) <= 0.5 * s->applied_unc)
		return;
	/* the trim is limited (the channel stays in the DSP band): what is
	 * left of the offset stays in the data filters' width */
	residual = 0.0;
	for (inst = master; inst; inst = inst->slave) {
		double want, got;

		if (!inst->rx_offset_follow)
			continue;
		want = s->est.est_ppm * 1e-6 * inst->empfangsfrequenz;
		got = sender_set_rx_trim(inst, want);
		if (fabs(want - got) / inst->empfangsfrequenz * 1e6 > residual)
			residual = fabs(want - got) / inst->empfangsfrequenz * 1e6;
	}
	if (residual > 0.0 && !s->applied)
		LOGP(DSENDER, LOGL_NOTICE, "RX offset: the channels can be moved only part of the way (the DSP rate's band), "
		     "%.2f ppm stay in the filters' width\n", residual);
	sdr_set_rx_uncertainty(master->audio, s->est.unc_ppm + residual);
	s->applied_ppm = s->est.est_ppm;
	s->applied_unc = s->est.unc_ppm;
	/* detect and advise */
	now = get_time();
	if (!s->applied) {
		s->first_ppm = s->est.est_ppm;
		s->first_time = now;
	}
	if (!s->applied || fabs(s->est.est_ppm - s->logged_ppm) >= RX_OFFSET_LOG_PPM) {
		LOGP(DSENDER, LOGL_NOTICE, "RX offset: the received carriers arrive %+.2f ppm (+-%.2f) off (%+.0f Hz at %.3f MHz), "
		     "the median of %d bursts%s; the RX channels are centred on it. This is what arrives, not our crystal's error "
		     "(phones that follow our TX carry our own error back), nothing else is changed: --sdr-ppm (from recalibrate) "
		     "measures the crystal and applies it from the start.\n",
		     s->est.est_ppm, s->est.unc_ppm, s->est.est_ppm * 1e-6 * f, f / 1e6, s->est.n,
		     (s->applied) ? "" : " (first estimate)");
		if (s->applied)
			LOGP(DSENDER, LOGL_NOTICE, "RX offset: moved %+.2f ppm since the first estimate, %.0f min ago\n",
			     s->est.est_ppm - s->first_ppm, (now - s->first_time) / 60.0);
		s->logged_ppm = s->est.est_ppm;
		s->logged_time = now;
	}
	s->applied = 1;
}
#else
void rx_offset_burst(sender_t __attribute__((unused)) *sender, double __attribute__((unused)) duration_s, double __attribute__((unused)) tol_ppm)
{
}

void rx_offset_burst_mod(sender_t __attribute__((unused)) *sender, double __attribute__((unused)) duration_s,
			 double __attribute__((unused)) tol_ppm, double __attribute__((unused)) mod_mean_hz,
			 double __attribute__((unused)) lag_s)
{
}
#endif
