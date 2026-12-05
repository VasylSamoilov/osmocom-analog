/* A stream's sample count against the host clock (CLOCK_MONOTONIC_RAW)
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * A stream counts its samples; now and then it says which sample was at the
 * antenna at a moment of the host clock (a reading). The timeline is the line
 * through the readings:
 *
 *     raw(n) = raw0 + (n - n0) / rate
 *
 * Two kinds of readings:
 * - late only (RX): a read returns after its last sample was received, by the
 *   USB and scheduling delay, which only adds. Of each window the reading
 *   with the least delay is a point.
 * - late only (TX, a device paced by a blocking send()): a send returns once
 *   the device took the samples, so the samples it still holds (at most its
 *   buffer, a constant) are on the air no earlier than then. The count sent
 *   is a late reading too, with the device's buffer in its fixed delay.
 * - around the truth (TX): the device says how many samples it still holds
 *   (a DMA position, a FIFO fill), read next to the clock. Of each window the
 *   mean is a point.
 * The line is fitted through the points of the last SDR_TL_POINTS windows
 * (one rate, least squares); with a few points only, at the nominal rate.
 * Late only: through the half of the points least late against it (the
 * lower edge; a run of late windows does not tilt it).
 * A point that steps by more than 'jump' against the one before (samples lost
 * unseen, a device that started again) starts the line again. A smaller step
 * that a program announces (sdr_tl_continue(): an RX retune) is a change of
 * the delivery, not of the stream: the line continues through it.
 *
 * The line has the device's fixed delays in it (the RX tuner and ADC, the TX
 * DAC or pin): constant, so a program measures them once (a loop back) and
 * adds them.
 */

#ifndef SDR_TIMELINE_H
#define SDR_TIMELINE_H

#include <pthread.h>

#define SDR_TL_POINTS	150

typedef struct sdr_tl_line {
	int		valid;
	double		n0;		/* a sample number (the stream's count) */
	double		raw0;		/* when it was at the antenna, CLOCK_MONOTONIC_RAW s */
	double		rate;		/* samples per raw second */
	int		points;		/* in the fit */
	unsigned long	resets;		/* times the line started again */
} sdr_tl_line_t;

typedef struct sdr_tl {
	pthread_mutex_t	lock;
	int		late_only;
	double		nominal;	/* samples / s */
	double		window;		/* s */
	double		jump;		/* s */
	double		settle;		/* s, the first readings left out */
	double		t_start;
	/* the window */
	double		w_start;
	int		w_count;
	double		w_best_d, w_best_n, w_best_raw;
	double		w_sum_n, w_sum_raw;
	/* the points */
	int		np, head;
	double		pn[SDR_TL_POINTS], praw[SDR_TL_POINTS];
	double		last_d;
	int		have_last;
	sdr_tl_line_t	line;
	/* sdr_tl_continue(): the line before, kept until the new points fit; the
	 * shift that puts the new readings on it (s, added to every reading) */
	int		cont_pending;
	sdr_tl_line_t	cont_line;
	double		cont_shift;
} sdr_tl_t;

double sdr_tl_raw_now(void);
/* late_only: 1 RX, 0 TX; window, jump, settle: s */
void sdr_tl_init(sdr_tl_t *tl, double nominal, int late_only, double window, double jump, double settle);
/* the sample n was at the antenna at raw (late_only: at raw or before) */
void sdr_tl_feed(sdr_tl_t *tl, double n, double raw);
/* start again: the stream lost or held samples unseen (a TX underflow);
 * the line stays until the next point */
void sdr_tl_restart(sdr_tl_t *tl);
/* the stream goes on, its delivery changes (an RX retune: measured on an
 * RTL-SDR, no sample lost, the USB transfers 50 us earlier or later against the
 * count from then on): the line continues. The readings from now on are put on
 * it once there are enough of them for their own fit; until then the line
 * before is given (extrapolated). The line's fixed delay absorbs the change. */
void sdr_tl_continue(sdr_tl_t *tl);
/* the line now: 0, or -EAGAIN (no point yet) */
int sdr_tl_get(sdr_tl_t *tl, sdr_tl_line_t *line);

#endif /* SDR_TIMELINE_H */
