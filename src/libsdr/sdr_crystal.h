/* The host's crystal, measured against NTP's time
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * CLOCK_MONOTONIC_RAW runs on the crystal alone; CLOCK_REALTIME is kept on
 * UTC by NTP. The rate of one against the other over a long span is the
 * crystal's error as NTP corrects it - whatever NTP's own frequency estimate
 * says at the moment: a daemon that starts again (systemd-timesyncd: its
 * frequency jumped from -10.4 to -3.8 ppm on a Pi whose crystal had not
 * moved) or converges slowly still keeps the time, and the time is what is
 * measured. The convention is the kernel's frequency (ntp_adjtime's freq):
 * + = the clock is sped up, the crystal is slow.
 *
 * A point every SDR_CRYSTAL_INTERVAL while NTP is synchronized; a lost
 * synchronization or a step of the time starts again.
 *
 * NTP slews an offset in now and then: chrony at a long poll, after a bad
 * sample, ran the clock 10 ppm fast for two minutes and less for some more
 * (a Pi, the kernel's frequency -9.25, +0.78, -6.16, -8.00, -9.35 ppm): the
 * time moved ~1.7 ms against the line and stayed there. Least squares through
 * such a level shift tilts the line (0.4 ppm for hours over a 4 h window).
 * So: while the time's rate over SDR_CRYSTAL_RATE_SPAN is more than
 * SDR_CRYSTAL_SLEWING off the line (a crystal does not move that fast), the
 * points are left out, and the points after them are a new segment: one slope
 * through all segments, each its own level. Slewing longer than
 * SDR_CRYSTAL_SLEWING_MAX: the crystal moved after all, start again.
 *
 * The fit is that slope through the points of the last SDR_CRYSTAL_WINDOW,
 * or of a longer span (up to SDR_CRYSTAL_WINDOW_MAX) when that is more
 * certain, with a bound: 3 standard errors plus what NTP's own error at the
 * ends of each segment can do to it (the kernel's estimated error, chrony and
 * ntpd give it; else SDR_CRYSTAL_EPS_SNTP). chrony's grows with its poll
 * (8 ms at 1024 s: 1.1 ppm over 4 h, 0.56 over 8 h).
 */

#ifndef SDR_CRYSTAL_H
#define SDR_CRYSTAL_H

#define SDR_CRYSTAL_INTERVAL	10.0	/* s */
#define SDR_CRYSTAL_WINDOW	3600.0	/* s */
#define SDR_CRYSTAL_WINDOW_MID	14400.0	/* s */
#define SDR_CRYSTAL_WINDOW_MAX	28800.0	/* s */
#define SDR_CRYSTAL_POINTS	2881	/* SDR_CRYSTAL_WINDOW_MAX / SDR_CRYSTAL_INTERVAL + 1 */
#define SDR_CRYSTAL_RATE_SPAN	60.0	/* s */
#define SDR_CRYSTAL_SLEWING	1.0	/* ppm */
#define SDR_CRYSTAL_SLEWING_MAX	1800.0	/* s */
#define SDR_CRYSTAL_SEGMENTS	64	/* in one fit at most (the newest) */
#define SDR_CRYSTAL_STEP	0.05	/* s: a jump of the time against the line: a step */
#define SDR_CRYSTAL_EPS_SNTP	0.001	/* s: NTP's error, when the kernel does not say it */

typedef struct sdr_crystal {
	int		n, head;
	double		raw[SDR_CRYSTAL_POINTS];	/* CLOCK_MONOTONIC_RAW, s */
	double		d[SDR_CRYSTAL_POINTS];		/* CLOCK_REALTIME - raw, s (relative to d0) */
	double		eps[SDR_CRYSTAL_POINTS];	/* NTP's error at the point, s */
	int		seg[SDR_CRYSTAL_POINTS];	/* its segment, -1: left out (NTP slewing) */
	int		seg_now;	/* the segment of new points */
	double		slewing_since;	/* raw s, 0: not slewing */
	double		d0;
	double		t_last;		/* raw s of the last poll */
	int		synced;		/* NTP at the last poll */
	double		kernel_ppm;	/* the kernel's frequency at the last poll */
	double		eps_now;	/* NTP's estimated error at the last poll, s (0: it does not say) */
	unsigned long	restarts;	/* lost synchronization, steps, slewing too long */
	unsigned long	slews;		/* NTP slewing seen (points left out) */
} sdr_crystal_t;

typedef struct sdr_crystal_fit {
	int		n;		/* points in it */
	int		segments;
	int		left_out;	/* points in the span left out (slewing) */
	int		one_level;	/* the segments disagreed (a sawtooth): one level through them */
	double		span;		/* s, the newest point to the oldest */
	double		ppm;		/* the crystal's error (kernel convention) */
	double		bound;		/* ppm */
	double		noise;		/* ppm, the part of it from the points' scatter (3 standard errors) */
} sdr_crystal_fit_t;

void sdr_crystal_init(sdr_crystal_t *c);
/* now and then (a point when SDR_CRYSTAL_INTERVAL passed) */
void sdr_crystal_poll(sdr_crystal_t *c);
/* a point from given readings (the poll's, and a test's): raw, realtime (s), NTP synchronized,
 * its error (s, <= 0: not known); returns 1 when the measurement started again */
int sdr_crystal_add(sdr_crystal_t *c, double raw, double realtime, int synced, double eps);
/* the fit now: 0, -1 too few points */
int sdr_crystal_get(const sdr_crystal_t *c, sdr_crystal_fit_t *f);

#endif /* SDR_CRYSTAL_H */
