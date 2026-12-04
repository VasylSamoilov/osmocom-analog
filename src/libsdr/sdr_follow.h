/* A crystal correction that follows its estimate slowly
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * A device's crystal error is estimated again and again (NTP for the Pi's
 * crystal, which rpitx transmits from). The correction applied follows the
 * newest estimate at a limited rate (ppm/s), so a new estimate never makes
 * the carrier or the sample clock jump: receivers locked to it (GSM phones,
 * pagers) hold their lock.
 *
 * An estimate more than 'max' ppm off is not a crystal's error: ignored.
 * While there is no valid estimate the correction stays where it is.
 */

#ifndef SDR_FOLLOW_H
#define SDR_FOLLOW_H

typedef struct sdr_follow {
	double		slew;		/* ppm/s */
	double		max;		/* |ppm| of an estimate taken */
	double		start;		/* the correction at the start (in the device already) */
	double		target;		/* the newest valid estimate */
	double		now;		/* the correction now */
	double		t_last;		/* s, the last step */
	int		have_t;
	int		have_target;	/* a valid estimate came */
	unsigned long	ignored;	/* estimates out of range */
} sdr_follow_t;

void sdr_follow_init(sdr_follow_t *f, double start_ppm, double slew_ppm_s, double max_ppm);
/* a new estimate (valid: synchronized); returns how far (ppm) the target moved, 0 if not taken */
double sdr_follow_estimate(sdr_follow_t *f, double ppm, int valid);
/* the correction at time t (s, monotonic); a step back in time does not move it */
double sdr_follow_step(sdr_follow_t *f, double t);
/* the error left (ppm, the correction now minus the newest estimate: what is
 * locked to the device sees it off by as much); -1 before a valid estimate */
int sdr_follow_error(const sdr_follow_t *f, double *ppm);

#endif /* SDR_FOLLOW_H */
