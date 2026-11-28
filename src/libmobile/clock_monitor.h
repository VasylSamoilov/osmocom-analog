#ifndef CLOCK_MONITOR_H
#define CLOCK_MONITOR_H

/* (the NTP state of the system clock: clock_ntp.h) */

/* The SDR device's clock against the PC's raw clock and NTP's UTC, for all programs: one status
 * line at the start, a warning only when a need the protocol declares can't be met (with what to
 * do), the rest on demand (SIGUSR1) and at the end. protocol: main_mobile_loop()'s name, which
 * picks the needs; carrier: the TX frequency (Hz, 0: none). */
void clock_monitor_start(const char *protocol, double carrier);
/* from the main loop (returns at once unless a second passed) */
void clock_monitor_poll(void);
/* the status line now (on demand) */
void clock_monitor_report(void);
void clock_monitor_stop(void);

/* For a protocol's own steering (ERMES's cycle re-lock): the device against UTC now (n 0: no fit
 * yet; NTP's error at its ends is in it, as clock_fit_utc_bound() takes it) and the device rate
 * --sdr-ppm stands for (-ppm). -1: no monitor (no SDR, or a run of wave files). */
struct clock_fit;
int clock_monitor_utc(struct clock_fit *utc, double *prior_rate);

#endif
