#ifndef CLOCK_NTP_H
#define CLOCK_NTP_H

#include <stddef.h>
#include "clock_ntp_parse.h"

/* The NTP state of the system clock, for all programs: one helper thread of its own (low
 * priority, all signals blocked, nothing shared with the SDR path) reads it at the start and
 * then every 10 minutes, and hands a copy over. The kernel (ntp_adjtime: chrony, ntpd) gives an
 * error estimate; systemd-timesyncd (SNTP) gives the kernel none, so for it the helper runs
 * `timedatectl show-timesync` and `timedatectl timesync-status` (posix_spawn, a fixed argv,
 * 2 s at most, killed with its process group if it hangs or floods) and takes the bound of its
 * last exchange. No usable value: not synchronised. Auxiliary: no NTP state, or an old one, is
 * fine; a disturbed transmission is not, so a reader never waits (a busy lock: the previous
 * copy) and a helper stuck past its deadline is given up for the run ("NTP helper disabled"). */

enum {
	CLOCK_NTP_UNKNOWN = -1,	/* not read yet, or no helper */
	CLOCK_NTP_UNSYNC = 0,	/* not synchronised, or no usable error bound */
	CLOCK_NTP_SYNC = 1,	/* synchronised, eps is its error bound */
};

enum {
	CLOCK_NTP_SRC_NONE = 0,
	CLOCK_NTP_SRC_KERNEL,		/* chrony, ntpd: ntp_adjtime's esterror */
	CLOCK_NTP_SRC_TIMESYNCD,	/* timedatectl's last exchange */
};

typedef struct clock_ntp {
	int		state;		/* CLOCK_NTP_* */
	int		source;		/* CLOCK_NTP_SRC_* */
	double		eps;		/* s, the error bound (state SYNC), else -1 */
	double		esterror, maxerror;	/* s, the kernel's (-1: none) */
	int		have_ts;	/* ts holds timesyncd's values */
	ntp_timesync_t	ts;
	char		why[160];	/* why not synchronised or not known, "" else */
	char		note[96];	/* e.g. the last timedatectl failure ("" none) */
	double		read_at;	/* CLOCK_MONOTONIC s of the read */
	unsigned long	seq;		/* publications, 0: none yet */
} clock_ntp_t;

/* the helper thread (once per process; again after a stop, never after it was disabled) */
void clock_ntp_start(void);
/* stop it: joined within 1 s, or left (detached) */
void clock_ntp_stop(void);
/* the newest copy into *n without waiting: 1 a newer one, 0 none newer (or the lock busy, *n
 * kept), -1 no helper (not started, stopped, disabled: *n says unknown, why). Also the
 * watchdog: a helper busy past its deadline is disabled here (a line said once). */
int clock_ntp_get(clock_ntp_t *n);
/* one text: "systemd-timesyncd 2.debian.pool.ntp.org (194.146.251.100), error bound 13.9 ms
 * (offset 3.2, delay 19.3, root 1.0), poll 34 min", "NTP (kernel), estimated error 0.52 ms
 * (max 12.0)", "NOT synchronised (why)" */
void clock_ntp_describe(const clock_ntp_t *n, char *buf, size_t size);

/* the kernel's state (ntp_adjtime; systemd-timesyncd marks a synchronised clock with a file but
 * sets no error estimate): 1 synchronised, 0 not, -1 unknown. *esterror: the kernel's estimate
 * (s), or -1 when there is none (timesyncd); how: "NTP", "systemd-timesyncd". The helper's own
 * read: call clock_ntp_get() instead (this one calls into the kernel). */
int clock_ntp_state(double *esterror, const char **how);

#endif
