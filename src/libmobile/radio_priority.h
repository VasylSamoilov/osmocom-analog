/* Scheduling priority of the threads on the live radio path: checked and raised at the start,
 * one log line with what was got and how to allow more (docs/SDR-BACKEND.md, "Real-time
 * priority": why). Header only (static): libsdr (sdr_open(), every SDR driver) and libmobile
 * (the sound card path) use it, and libsdr is linked after libmobile.
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * Best effort, not a real-time system: the calling thread (the main thread, before the device
 * is opened) gets SCHED_FIFO at a modest priority when the process may (CAP_SYS_NICE or an
 * rtprio limit), else a negative nice when it may (a nice limit), else it stays normal. The
 * threads it creates afterwards inherit it (the device driver's, libsdr's TX and RX threads);
 * auxiliary ones lower themselves (radio_priority_normal()). All of them block or sleep
 * between their work: none spins.
 */

#ifndef RADIO_PRIORITY_H
#define RADIO_PRIORITY_H

#include <stdio.h>
#include <unistd.h>
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include "../liblogging/logging.h"

/* what is asked for (--sdr-realtime) */
enum radio_priority_mode {
	RADIO_PRIORITY_RT = 0,	/* SCHED_FIFO, else nice, else normal (the default) */
	RADIO_PRIORITY_NICE,	/* nice only */
	RADIO_PRIORITY_OFF,	/* normal priority */
};

/* modest: above every normal thread, below the kernel's interrupt threads (50) and audio
 * servers (PipeWire ~88) */
#define RADIO_RT_PRIORITY	10
#define RADIO_NICE_WANTED	-10

static inline pid_t radio_priority_tid(void)
{
	return (pid_t)syscall(SYS_gettid);
}

/* SCHED_FIFO for the calling thread: the priority, 0 if not allowed */
static inline int radio_priority_try_rt(void)
{
	struct sched_param sp = { .sched_priority = RADIO_RT_PRIORITY };
	struct rlimit rl;

	if (!pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp))
		return RADIO_RT_PRIORITY;
	/* without CAP_SYS_NICE: up to the rtprio limit */
	if (getrlimit(RLIMIT_RTPRIO, &rl) || rl.rlim_cur < 1)
		return 0;
	sp.sched_priority = (rl.rlim_cur < RADIO_RT_PRIORITY) ? (int)rl.rlim_cur : RADIO_RT_PRIORITY;
	if (!pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp))
		return sp.sched_priority;
	return 0;
}

/* a negative nice for the calling thread: the nice, 0 if not allowed */
static inline int radio_priority_try_nice(void)
{
	struct rlimit rl;
	int n;

	if (!setpriority(PRIO_PROCESS, (id_t)radio_priority_tid(), RADIO_NICE_WANTED))
		return RADIO_NICE_WANTED;
	/* without CAP_SYS_NICE: down to 20 - the nice limit */
	if (getrlimit(RLIMIT_NICE, &rl) || rl.rlim_cur <= 20)
		return 0;
	n = 20 - (int)rl.rlim_cur;
	if (n < RADIO_NICE_WANTED)
		n = RADIO_NICE_WANTED;
	if (!setpriority(PRIO_PROCESS, (id_t)radio_priority_tid(), n))
		return n;
	return 0;
}

/* how to allow real-time priority: the group first, then the capability */
static inline const char *radio_priority_advice(void)
{
	static char text[1024];
	char exe[512];
	ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
	int uhd = (access("/etc/security/limits.d/uhd.conf", F_OK) == 0);

	if (n <= 0)
		snprintf(exe, sizeof(exe), "<program>");
	else
		exe[n] = '\0';
	snprintf(text, sizeof(text),
		 "To allow real-time priority: sudo groupadd usrp; sudo usermod -aG usrp $USER; log in again (%s); "
		 "or sudo setcap cap_sys_nice+ep %s (again after each build; the program then ignores LD_LIBRARY_PATH). "
		 "Why: docs/SDR-BACKEND.md, Real-time priority.",
		 uhd ? "UHD's /etc/security/limits.d/uhd.conf grants @usrp rtprio 99"
		     : "and the line '@usrp - rtprio 20' in /etc/security/limits.d/osmocom-analog.conf",
		 exe);
	return text;
}

/* The start's check, the calling thread (the main thread, before the device is opened), one
 * log line: tx = the run transmits (a TX feed that must not run dry; RX only stays normal);
 * what = the path, for the log ("SDR", "sound card") */
static inline void radio_priority_start(int subsys, const char *what, int mode, int tx)
{
	int rt = 0, nice = 0;

	if (!tx) {
		LOGP(subsys, LOGL_NOTICE, "Radio priority (%s): normal - RX only: decoding may lag, the RX buffer holds the samples meanwhile; only a run that transmits is raised (its TX feed must not run dry).\n", what);
		return;
	}
	if (mode == RADIO_PRIORITY_RT)
		rt = radio_priority_try_rt();
	if (!rt && mode != RADIO_PRIORITY_OFF)
		nice = radio_priority_try_nice();
	if (rt)
		LOGP(subsys, LOGL_NOTICE, "Radio priority (%s): real-time SCHED_FIFO %d for the threads on the radio path (the main loop making the TX samples, TX/RX streaming, the device driver's).\n", what, rt);
	else if (mode == RADIO_PRIORITY_OFF)
		LOGP(subsys, LOGL_NOTICE, "Radio priority (%s): normal (--sdr-realtime off): other load on the PC can delay the TX feed.\n", what);
	else if (nice)
		LOGP(subsys, LOGL_NOTICE, "Radio priority (%s): nice %d%s - less than real-time: a busy PC can still delay the TX feed. %s\n",
		     what, nice, (mode == RADIO_PRIORITY_RT) ? " (real-time not allowed)" : " (--sdr-realtime nice)",
		     (mode == RADIO_PRIORITY_RT) ? radio_priority_advice() : "");
	else
		LOGP(subsys, LOGL_NOTICE, "Radio priority (%s): normal - the process may not raise it (no CAP_SYS_NICE, no rtprio or nice limit): other load on the PC can delay the TX feed (a TX underrun). %s\n",
		     what, radio_priority_advice());
}

/* the calling thread is auxiliary (control, clock, saving files): back to normal priority */
static inline void radio_priority_normal(void)
{
	struct sched_param sp = { .sched_priority = 0 };
	pid_t tid = radio_priority_tid();
	int policy;

	if (!pthread_getschedparam(pthread_self(), &policy, &sp) && (policy == SCHED_FIFO || policy == SCHED_RR)) {
		sp.sched_priority = 0;
		pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
	}
	if (getpriority(PRIO_PROCESS, (id_t)tid) < 0)
		setpriority(PRIO_PROCESS, (id_t)tid, 0);
}

/* The calling thread streams samples (the device driver's reader, libsdr's RX and TX
 * threads): two above the base, over the main loop and the DSP, so that when a sample is
 * delivered or taken does not depend on their load (equals under SCHED_FIFO do not preempt
 * each other: a DSP thread that computes for 100 ms holds the core that long). The line
 * fitted to the deliveries (sdr_timeline.h) places a TX by them. */
static inline void radio_priority_streaming(void)
{
	struct sched_param sp;
	int policy, max;

	if (pthread_getschedparam(pthread_self(), &policy, &sp) || (policy != SCHED_FIFO && policy != SCHED_RR))
		return;
	max = sched_get_priority_max(policy);
	sp.sched_priority = (sp.sched_priority + 2 <= max) ? sp.sched_priority + 2 : max;
	pthread_setschedparam(pthread_self(), policy, &sp);
}

#endif
