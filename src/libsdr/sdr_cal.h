/* Calibration store: the measured crystal error of each SDR, with its history
 *
 * (C) 2026 by Vasyl Samoilov
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * One plain text file per device, ~/.config/osmocom/calibration/<driver>-<id>
 * (under sudo the invoking user's home; $OSMOCOM_CALIBRATION_DIR overrides
 * the directory), one line per measurement, appended, newest last:
 *
 *   1796113800 ppm=4.412 clock=internal method=gsm-carrier freq=950200000 uncert=0.050 temp=38.5 by=recalibrate
 *
 * The first word is the time of the measurement, seconds since 1970 (UTC).
 *
 * ppm is absolute (what --sdr-ppm takes: positive = a slow crystal), so a
 * new measurement does not add onto the last. It is the error of the clock
 * that the device ran on (clock): on another clock source it is not used. A
 * line without a clock counts as internal. Unknown keys are kept for
 * later readers and skipped here. At start the newest line is the default
 * --sdr-ppm of that device (sdr_cal_device()): the tuning only, never a
 * filter or tolerance (SDR-CLOCK-CALIBRATION.md F).
 */

#ifndef _SDR_CAL_H
#define _SDR_CAL_H

#include <stddef.h>
#include <time.h>

#define SDR_CAL_OLD_DAYS	30	/* older: still used, with a warning */
#define SDR_CAL_KEEP		100	/* entries kept per device, the oldest dropped */

typedef struct sdr_cal_entry {
	time_t		time;		/* seconds since 1970 (UTC) */
	double		ppm;		/* absolute, the sign of --sdr-ppm */
	char		method[32];	/* gsm-carrier, lte-timing, tx-loop, ... ("" unknown) */
	double		freq_hz;	/* where it was measured (0: unknown) */
	double		uncert_ppm;	/* < 0: unknown */
	double		temp_c;		/* NAN: unknown */
	char		clock[32];	/* clock source of the device then ("": its own, internal) */
	char		by[32];		/* the program that measured it */
} sdr_cal_entry_t;

/* an entry with nothing known but the time (now) */
void sdr_cal_entry_init(sdr_cal_entry_t *e);
/* one line (no newline) / parsed from one: 0 an entry, 1 a comment or
 * empty line, -EINVAL not an entry */
int sdr_cal_format(const sdr_cal_entry_t *e, char *line, size_t size);
int sdr_cal_parse(const char *line, sdr_cal_entry_t *e);

/* the directory / the device's file; 0 or -errno */
int sdr_cal_dir(char *buf, size_t size);
int sdr_cal_path(const char *driver, const char *id, char *buf, size_t size);
/* append an entry (creates the directory and the file); 0 or -errno */
int sdr_cal_append(const char *driver, const char *id, const sdr_cal_entry_t *e);
/* the newest entry of the device measured on this clock source ("" is internal, NULL any):
 * 0, -ENOENT (none), or -errno */
int sdr_cal_latest(const char *driver, const char *id, const char *clock, sdr_cal_entry_t *e);

/* a serial that does not tell devices apart (empty, 00000001, ...) */
int sdr_cal_serial_generic(const char *serial);
/* the Raspberry Pi's board serial; 0 or -ENOENT */
int sdr_cal_board_serial(char *buf, size_t size);
/* a USB device's port path (e.g. 3-2.1) by vendor:product, when exactly one
 * device of them has this serial; 0, -ENOENT (none), -EEXIST (several) */
int sdr_cal_usb_port(unsigned vendor, const unsigned *products, int n_products, const char *serial, char *buf, size_t size);
/* the same for an RTL2832U stick (the common vendor:product ids) */
int sdr_cal_rtl_port(const char *serial, char *buf, size_t size);

#define SDR_CAL_CLOCK_UNKNOWN	"unknown"

/* A driver opened a device, before it tunes: its identity (serial, else the
 * port path; --sdr-calibration-id wins) for the directions it serves; the
 * newest entry becomes their ppm unless given (--sdr-ppm, --sdr-tx-ppm,
 * --sdr-rx-ppm) or --sdr-no-calibration. port may be NULL. clock is the clock
 * source it runs on, NULL or "" for a device with its own crystal only,
 * SDR_CAL_CLOCK_UNKNOWN when the device did not tell it: no stored correction
 * belongs to that one. */
void sdr_cal_device(const char *driver, const char *serial, const char *port, const char *clock, int tx, int rx);
/* the TX or RX device's identity as found (recalibrate stores under the one of RX); 0 or -ENOENT */
int sdr_cal_found(int tx, char *driver, size_t dsize, char *id, size_t isize);
/* the clock source that the TX or RX device was opened with ("internal" if it has no other, or no
 * device is open), also of a device without an identity */
const char *sdr_cal_clock(int tx);
/* forget what was found (a new sdr_open) */
void sdr_cal_reset(void);

#endif /* _SDR_CAL_H */
