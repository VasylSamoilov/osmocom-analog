/* Scheduling priority of the threads on the live radio path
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
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 * Best effort, not a real-time system: the main loop that makes the TX samples, libsdr's TX and
 * RX threads and the device driver's streaming threads (UHD's, SoapySDR's, librtlsdr's reader:
 * they inherit it, created after sdr_open() raised the main thread) get SCHED_FIFO at a modest
 * priority when the process may (CAP_SYS_NICE or an rtprio limit), else a negative nice when
 * it may (a nice limit), else they stay normal. Auxiliary threads lower themselves again
 * (sdr_priority_normal()). All of them block or sleep between their work: none spins.
 * docs/SDR-BACKEND.md has the map.
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include "../liblogging/logging.h"
#include "sdr_config.h"
#include "sdr_priority.h"

/* modest: above every normal thread, below the kernel's interrupt threads (50) and audio
 * servers (PipeWire ~88) */
#define RT_PRIORITY	10
#define NICE_WANTED	-10

static int said;

static pid_t tid(void)
{
	return (pid_t)syscall(SYS_gettid);
}

static const char *program(void)
{
	static char path[512];
	ssize_t n = readlink("/proc/self/exe", path, sizeof(path) - 1);

	if (n <= 0)
		return "<program>";
	path[n] = '\0';
	return path;
}

/* SCHED_FIFO for the calling thread: the priority, 0 if not allowed */
static int try_rt(void)
{
	struct sched_param sp = { .sched_priority = RT_PRIORITY };
	struct rlimit rl;

	if (!pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp))
		return RT_PRIORITY;
	/* without CAP_SYS_NICE: up to the rtprio limit */
	if (getrlimit(RLIMIT_RTPRIO, &rl) || rl.rlim_cur < 1)
		return 0;
	sp.sched_priority = (rl.rlim_cur < RT_PRIORITY) ? (int)rl.rlim_cur : RT_PRIORITY;
	if (!pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp))
		return sp.sched_priority;
	return 0;
}

/* a negative nice for the calling thread: the nice, 0 if not allowed */
static int try_nice(void)
{
	struct rlimit rl;
	int n;

	if (!setpriority(PRIO_PROCESS, tid(), NICE_WANTED))
		return NICE_WANTED;
	/* without CAP_SYS_NICE: down to 20 - the nice limit */
	if (getrlimit(RLIMIT_NICE, &rl) || rl.rlim_cur <= 20)
		return 0;
	n = 20 - (int)rl.rlim_cur;
	if (n < NICE_WANTED)
		n = NICE_WANTED;
	if (!setpriority(PRIO_PROCESS, tid(), n))
		return n;
	return 0;
}

void sdr_priority_radio(void)
{
	int mode = sdr_config ? sdr_config->realtime : SDR_PRIORITY_RT;
	int rt = 0, nice = 0;

	if (mode == SDR_PRIORITY_RT)
		rt = try_rt();
	if (!rt && mode != SDR_PRIORITY_OFF)
		nice = try_nice();
	if (said++)
		return;
	if (rt)
		LOGP(DSDR, LOGL_NOTICE, "Radio path threads (the main loop making the samples, TX/RX streaming, the device driver's): real-time SCHED_FIFO priority %d.\n", rt);
	else if (mode == SDR_PRIORITY_OFF)
		LOGP(DSDR, LOGL_NOTICE, "Radio path threads: normal priority (--sdr-realtime off).\n");
	else if (nice)
		LOGP(DSDR, LOGL_NOTICE, "Radio path threads: nice %d%s. For real-time priority: sudo setcap cap_sys_nice+ep %s, or an rtprio limit in /etc/security/limits.conf (UHD's: @usrp - rtprio 99, the user in the group usrp).\n",
		     nice, (mode == SDR_PRIORITY_RT) ? " (real-time not allowed)" : "", program());
	else
		LOGP(DSDR, LOGL_NOTICE, "Radio path threads: normal priority, the process may not raise it (no CAP_SYS_NICE, no rtprio or nice limit): other load on the PC can delay the TX feed. To allow it: sudo setcap cap_sys_nice+ep %s, or rtprio / nice limits in /etc/security/limits.conf (UHD's: @usrp - rtprio 99, the user in the group usrp; log in again).\n",
		     program());
}
