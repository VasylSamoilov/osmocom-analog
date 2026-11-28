/* The NTP state of the system clock: a helper thread of its own, the readers never wait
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
 */

/*
 * The thread: nice 10 and SCHED_IDLE (if allowed), all signals blocked, no logging, no stdio,
 * no allocation (fixed buffers), no lock the SDR path uses. Its only lock is the one around the
 * copy it publishes; a reader only tries it. It works at the start and then every 10 minutes
 * (timesyncd itself polls every 34 min here; the bound changes only at its polls):
 * ntp_adjtime(), and for systemd-timesyncd two runs of timedatectl. A child: posix_spawn() with
 * a fixed argv and environment (LC_ALL=C TZ=UTC, no shell), its own process group, stdin and
 * stderr /dev/null, no other descriptor (closefrom 3), signals at their defaults and unblocked;
 * its stdout through a pipe into 8 KiB, 2 s at most. A timeout, too much output or a read
 * error: SIGKILL to its group, then reaped (bounded; a zombie checked without reaping first,
 * so a pid is never killed after it can be reused). The readers' side keeps a watchdog: busy
 * past 15 s, the helper is given up for the run (its child's group killed), said once.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <sys/timex.h>
#include <sys/wait.h>
#include <sys/resource.h>
#include "../liblogging/logging.h"
#include "clock_ntp.h"

#define NTP_PERIOD_S		600.0	/* a read at the start, then every 10 min */
#define NTP_CHILD_S		2.0	/* a timedatectl run at most */
#define NTP_REAP_S		1.0	/* a child's exit after its output (then killed) */
#define NTP_DEADLINE_S		15.0	/* a read at most (2 runs of 2 s + reaping): then given up */
#define NTP_JOIN_S		1.0	/* the stop waits so long, then leaves the thread */
#define NTP_OUT_MAX		8192
#define TIMESYNCD_MARK		"/run/systemd/timesync/synchronized"

static const char *timedatectl_path = "/usr/bin/timedatectl";
static double period_s = NTP_PERIOD_S;
static char *const argv_show[] = { "timedatectl", "--no-pager", "show-timesync", NULL };
static char *const argv_status[] = { "timedatectl", "--no-pager", "timesync-status", NULL };
static char *const child_env[] = { "LC_ALL=C", "TZ=UTC", "SYSTEMD_COLORS=0", "PATH=/usr/bin:/bin", NULL };

static struct {
	/* the readers' (main thread's) side */
	int		running;	/* a thread was started and not yet stopped */
	int		left;		/* a stop left a thread (detached): none again */
	int		said_disabled;
	int		said_unavailable;
	pthread_t	thread;
	int		wake[2];
	/* shared, lock free */
	atomic_int	stop;
	atomic_int	disabled;
	atomic_int	unavailable;	/* the first read found no NTP state to read: off for the run */
	char		unavailable_why[128];	/* written before unavailable is set */
	atomic_int	busy;
	atomic_llong	busy_since_ms;
	atomic_int	child_pg;
	/* the published copy */
	pthread_mutex_t	lock;
	clock_ntp_t	pub;
#ifdef TEST_NTP_HOOKS
	double		test_stall_s;
	int		test_force_timesyncd;
#endif
} h = { .lock = PTHREAD_MUTEX_INITIALIZER, .wake = { -1, -1 } };

static double mono_s(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static double utc_s(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_REALTIME, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void nap_ms(int ms)
{
	struct timespec ts = { ms / 1000, (ms % 1000) * 1000000L };

	nanosleep(&ts, NULL);
}

/* 1 the kernel's clock is synchronised (chrony, ntpd), 0 not, -1 unknown */
static int kernel_read(double *esterror, double *maxerror)
{
	struct timex tx;
	int state;

	*esterror = *maxerror = -1.0;
	memset(&tx, 0, sizeof(tx));
	state = ntp_adjtime(&tx);
	if (state < 0)
		return -1;
	if (state == TIME_ERROR || (tx.status & STA_UNSYNC))
		return 0;
	*esterror = tx.esterror / 1e6;
	*maxerror = tx.maxerror / 1e6;
	return 1;
}

/* the child's end: reaped, killed (its group) if it doesn't end in time. The exit status, or
 * -1 not known */
static int reap(pid_t pid, int killed)
{
	double until = mono_s() + NTP_REAP_S;
	siginfo_t si;
	int st;

	for (;;) {
		memset(&si, 0, sizeof(si));
		if (waitid(P_PID, pid, &si, WEXITED | WNOHANG | WNOWAIT) < 0) {
			if (errno == EINTR)
				continue;
			/* ECHILD: reaped already (SIGCHLD ignored) */
			atomic_store(&h.child_pg, 0);
			return -1;
		}
		if (si.si_pid == pid) {
			/* a zombie: its pid stays ours until reaped; nobody kills it after this */
			atomic_store(&h.child_pg, 0);
			while (waitpid(pid, &st, 0) < 0 && errno == EINTR)
				;
			return (WIFEXITED(st)) ? WEXITSTATUS(st) : 256;
		}
		if (mono_s() > until) {
			if (killed) {
				/* not gone after SIGKILL (stuck in the kernel): left */
				atomic_store(&h.child_pg, 0);
				return -1;
			}
			kill(-pid, SIGKILL);
			killed = 1;
			until = mono_s() + NTP_REAP_S;
		}
		nap_ms(10);
	}
}

/* timedatectl with argv; its stdout into buf (NUL ended). 0, or -1 with *err */
static int run_capture(char *const argv[], char *buf, size_t cap, const char **err)
{
	posix_spawn_file_actions_t fa;
	posix_spawnattr_t at;
	sigset_t none, all;
	struct pollfd pfd[2];
	double deadline, left;
	const char *bad = NULL;
	size_t len = 0;
	ssize_t n;
	pid_t pid;
	int fds[2], rc, st;

	buf[0] = '\0';
	if (pipe2(fds, O_CLOEXEC) < 0) {
		*err = "no pipe";
		return -1;
	}
	posix_spawn_file_actions_init(&fa);
	posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
	posix_spawn_file_actions_adddup2(&fa, fds[1], 1);
	posix_spawn_file_actions_addopen(&fa, 2, "/dev/null", O_WRONLY, 0);
#if defined(__GLIBC__) && (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 34))
	/* none of the program's descriptors (the SDR's) in the child */
	posix_spawn_file_actions_addclosefrom_np(&fa, 3);
#endif
	posix_spawnattr_init(&at);
	posix_spawnattr_setflags(&at, POSIX_SPAWN_SETPGROUP | POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF);
	posix_spawnattr_setpgroup(&at, 0);
	sigemptyset(&none);
	posix_spawnattr_setsigmask(&at, &none);
	sigfillset(&all);
	posix_spawnattr_setsigdefault(&at, &all);
	rc = posix_spawn(&pid, timedatectl_path, &fa, &at, argv, child_env);
	posix_spawnattr_destroy(&at);
	posix_spawn_file_actions_destroy(&fa);
	close(fds[1]);
	if (rc) {
		close(fds[0]);
		*err = "can't be started";
		return -1;
	}
	atomic_store(&h.child_pg, pid);
	deadline = mono_s() + NTP_CHILD_S;
	for (;;) {
		if (atomic_load(&h.stop) || atomic_load(&h.disabled)) {
			bad = "stopped";
			break;
		}
		left = deadline - mono_s();
		if (left <= 0.0) {
			bad = "timed out";
			break;
		}
		pfd[0].fd = fds[0];
		pfd[0].events = POLLIN;
		pfd[0].revents = 0;
		pfd[1].fd = h.wake[0];
		pfd[1].events = POLLIN;
		pfd[1].revents = 0;
		rc = poll(pfd, 2, (left > 0.1) ? 100 : (int)(left * 1000.0) + 1);
		if (rc < 0) {
			if (errno == EINTR)
				continue;
			bad = "poll failed";
			break;
		}
		if (!(pfd[0].revents & (POLLIN | POLLHUP | POLLERR)))
			continue;
		n = read(fds[0], buf + len, cap - 1 - len);
		if (n < 0) {
			if (errno == EINTR || errno == EAGAIN)
				continue;
			bad = "read failed";
			break;
		}
		if (n == 0)
			break;
		len += n;
		if (len >= cap - 1) {
			bad = "too much output";
			break;
		}
	}
	close(fds[0]);
	buf[len] = '\0';
	if (bad)
		kill(-pid, SIGKILL);
	st = reap(pid, bad != NULL);
	if (bad) {
		*err = bad;
		buf[0] = '\0';
		return -1;
	}
	if (st != 0) {
		*err = (st < 0) ? "exit not known" : (st == 256) ? "killed" : "failed";
		buf[0] = '\0';
		return -1;
	}
	return 0;
}

/* timesyncd's values: the newest good ones kept for a failed run */
static ntp_timesync_t last_good;
static int have_last_good;
static char out_show[NTP_OUT_MAX], out_status[NTP_OUT_MAX];
/* the last timesyncd_read() got both outputs (timedatectl there, ran, exit 0, in time) */
static int timesyncd_ran;

static void timesyncd_read(clock_ntp_t *s)
{
	ntp_timesync_t ts;
	const char *err = NULL, *why = NULL;
	double eps;

	s->source = CLOCK_NTP_SRC_TIMESYNCD;
	timesyncd_ran = 0;
	if (access(timedatectl_path, X_OK) < 0)
		err = "timedatectl not found";
	else if (run_capture(argv_show, out_show, sizeof(out_show), &err) == 0
	      && run_capture(argv_status, out_status, sizeof(out_status), &err) == 0) {
		timesyncd_ran = 1;
		memset(&ts, 0, sizeof(ts));
		ntp_parse_show(out_show, &ts);
		ntp_parse_status(out_status, &ts);
		if (ntp_timesync_eps(&ts, utc_s(), &eps, &why) == 0) {
			last_good = ts;
			have_last_good = 1;
			s->state = CLOCK_NTP_SYNC;
			s->eps = eps;
			s->ts = ts;
			s->have_ts = 1;
			return;
		}
		err = why;
		/* what it gave, for the text */
		s->ts = ts;
		s->have_ts = 1;
	} else
		snprintf(s->note, sizeof(s->note), "timedatectl %s", err);
	if (err && !s->note[0])
		snprintf(s->note, sizeof(s->note), "%s", err);
	/* the last good exchange while it is not too old */
	if (have_last_good && ntp_timesync_eps(&last_good, utc_s(), &eps, &why) == 0) {
		s->state = CLOCK_NTP_SYNC;
		s->eps = eps;
		s->ts = last_good;
		s->have_ts = 1;
		return;
	}
	s->state = CLOCK_NTP_UNSYNC;
	snprintf(s->why, sizeof(s->why), "systemd-timesyncd gives no usable error bound: %s", s->note);
}

static void read_all(clock_ntp_t *s)
{
	int k;

	memset(s, 0, sizeof(*s));
	s->state = CLOCK_NTP_UNKNOWN;
	s->eps = -1.0;
	k = kernel_read(&s->esterror, &s->maxerror);
#ifdef TEST_NTP_HOOKS
	if (h.test_force_timesyncd) {
		timesyncd_read(s);
		s->read_at = mono_s();
		return;
	}
#endif
	if (k < 0) {
		snprintf(s->why, sizeof(s->why), "ntp_adjtime failed");
	} else if (k == 1) {
		s->source = CLOCK_NTP_SRC_KERNEL;
		s->state = CLOCK_NTP_SYNC;
		s->eps = s->esterror;
	} else if (access(TIMESYNCD_MARK, F_OK) == 0) {
		timesyncd_read(s);
	} else {
		s->state = CLOCK_NTP_UNSYNC;
		snprintf(s->why, sizeof(s->why), "no NTP synchronises the clock");
	}
	s->read_at = mono_s();
}

/* The first read is a capability check: can the NTP state of this machine be read at all? Yes:
 * the kernel's clock is synchronised (chrony, ntpd: ntp_adjtime), or systemd-timesyncd answers
 * (timedatectl there, both its commands run and exit 0 in time - its values may still be
 * unusable, e.g. not synchronised yet: read again later). No: ntp_adjtime fails, or the kernel's
 * clock is not synchronised and timedatectl is missing, fails or hangs (no timesyncd, no
 * permission). Then the NTP functions are off for the run: no more reads or spawns, the state
 * unknown, said once by the readers. 1 or 0 with why */
static int capable(const clock_ntp_t *s, char *why, size_t size)
{
	const char *err = NULL;

	if (s->source == CLOCK_NTP_SRC_KERNEL && s->state == CLOCK_NTP_SYNC)
		return 1;
	if (s->source == CLOCK_NTP_SRC_NONE && s->state == CLOCK_NTP_UNKNOWN) {
		snprintf(why, size, "ntp_adjtime() failed: the kernel's clock state can't be read");
		return 0;
	}
	if (s->source == CLOCK_NTP_SRC_TIMESYNCD) {
		if (timesyncd_ran)
			return 1;
		snprintf(why, size, "systemd-timesyncd's state can't be read: %.80s", s->note);
		return 0;
	}
	/* the kernel's clock not synchronised, timesyncd not (yet) synchronised either: is it there? */
	if (access(timedatectl_path, X_OK) < 0)
		err = "timedatectl not found";
	else if (run_capture(argv_show, out_show, sizeof(out_show), &err) == 0)
		return 1;
	snprintf(why, size, "the kernel's clock is not synchronised (no chrony or ntpd) and systemd-timesyncd can't be asked: %s", err);
	return 0;
}

static void *helper(void *arg)
{
	struct sched_param sp = { 0 };
	struct pollfd pfd;
	clock_ntp_t s;
	double next;
	int first = 1;

	(void)arg;
	pthread_setname_np(pthread_self(), "ntp-helper");
	setpriority(PRIO_PROCESS, gettid(), 10);
	pthread_setschedparam(pthread_self(), SCHED_IDLE, &sp);
	while (!atomic_load(&h.stop) && !atomic_load(&h.disabled)) {
		atomic_store(&h.busy_since_ms, (long long)(mono_s() * 1000.0));
		atomic_store(&h.busy, 1);
#ifdef TEST_NTP_HOOKS
		if (h.test_stall_s > 0.0) {
			/* a stuck thread: it sleeps through everything */
			struct timespec ts = { (time_t)h.test_stall_s, 0 };

			h.test_stall_s = 0.0;
			nanosleep(&ts, NULL);
		}
#endif
		read_all(&s);
		if (first) {
			first = 0;
			if (!capable(&s, h.unavailable_why, sizeof(h.unavailable_why))) {
				atomic_store(&h.unavailable, 1);
				atomic_store(&h.busy, 0);
				break;
			}
		}
		atomic_store(&h.busy, 0);
		if (atomic_load(&h.stop) || atomic_load(&h.disabled))
			break;
		pthread_mutex_lock(&h.lock);
		s.seq = h.pub.seq + 1;
		h.pub = s;
		pthread_mutex_unlock(&h.lock);
		next = mono_s() + period_s;
		while (!atomic_load(&h.stop) && mono_s() < next) {
			pfd.fd = h.wake[0];
			pfd.events = POLLIN;
			pfd.revents = 0;
			poll(&pfd, 1, 1000);
		}
	}
	return NULL;
}

void clock_ntp_start(void)
{
	sigset_t all, old;
	int rc;

	if (h.running || h.left || atomic_load(&h.disabled) || atomic_load(&h.unavailable))
		return;
#ifdef TEST_NTP_HOOKS
	/* test builds: TEST_NTP_OFF (no helper), TEST_NTP_TIMEDATECTL (another program, a fake),
	 * TEST_NTP_STALL_S (the thread stuck in its first read), TEST_NTP_FORCE_TIMESYNCD (the
	 * timesyncd path whatever the kernel says), TEST_NTP_PERIOD_S (a read so often) */
	if (getenv("TEST_NTP_OFF"))
		return;
	if (getenv("TEST_NTP_PERIOD_S") && atof(getenv("TEST_NTP_PERIOD_S")) >= 1.0)
		period_s = atof(getenv("TEST_NTP_PERIOD_S"));
	h.test_force_timesyncd = (getenv("TEST_NTP_FORCE_TIMESYNCD") != NULL);
	if (getenv("TEST_NTP_TIMEDATECTL"))
		timedatectl_path = getenv("TEST_NTP_TIMEDATECTL");
	if (getenv("TEST_NTP_STALL_S"))
		h.test_stall_s = atof(getenv("TEST_NTP_STALL_S"));
#endif
	if (pipe2(h.wake, O_CLOEXEC | O_NONBLOCK) < 0)
		return;
	atomic_store(&h.stop, 0);
	atomic_store(&h.busy, 0);
	memset(&h.pub, 0, sizeof(h.pub));
	sigfillset(&all);
	pthread_sigmask(SIG_BLOCK, &all, &old);
	rc = pthread_create(&h.thread, NULL, helper, NULL);
	pthread_sigmask(SIG_SETMASK, &old, NULL);
	if (rc) {
		close(h.wake[0]);
		close(h.wake[1]);
		LOGP(DSDR, LOGL_NOTICE, "NTP helper not started; the NTP state is unknown.\n");
		return;
	}
	h.running = 1;
}

void clock_ntp_stop(void)
{
	struct timespec until;
	int rc;

	if (!h.running)
		return;
	atomic_store(&h.stop, 1);
	rc = write(h.wake[1], "x", 1);
	(void)rc;
	clock_gettime(CLOCK_REALTIME, &until);
	until.tv_sec += (time_t)NTP_JOIN_S;
	if (pthread_timedjoin_np(h.thread, NULL, &until)) {
		/* stuck: left behind (its child's group killed), the exit goes on */
		int pg = atomic_exchange(&h.child_pg, 0);

		if (pg > 0)
			kill(-pg, SIGKILL);
		pthread_detach(h.thread);
		h.left = 1;
	} else {
		close(h.wake[0]);
		close(h.wake[1]);
	}
	h.running = 0;
}

static void unknown(clock_ntp_t *n, const char *why)
{
	n->state = CLOCK_NTP_UNKNOWN;
	n->eps = -1.0;
	snprintf(n->why, sizeof(n->why), "%s", why);
}

int clock_ntp_get(clock_ntp_t *n)
{
	if (atomic_load(&h.unavailable)) {
		char why[sizeof(n->why)];

		snprintf(why, sizeof(why), "NTP unavailable: %s", h.unavailable_why);
		if (!h.said_unavailable) {
			h.said_unavailable = 1;
			LOGP(DSDR, LOGL_NOTICE, "WARNING: %s. Off for this run (not asked again): no NTP state, no drift of the device against UTC, no carrier trim, no UTC re-lock.\n", why);
		}
		unknown(n, why);
		return -1;
	}
	if (atomic_load(&h.disabled)) {
		unknown(n, "NTP helper disabled");
		return -1;
	}
	if (!h.running) {
		unknown(n, "no NTP helper");
		return -1;
	}
	if (atomic_load(&h.busy) && mono_s() * 1000.0 - (double)atomic_load(&h.busy_since_ms) > NTP_DEADLINE_S * 1000.0) {
		int pg;

		atomic_store(&h.disabled, 1);
		pg = atomic_exchange(&h.child_pg, 0);
		if (pg > 0)
			kill(-pg, SIGKILL);
		if (!h.said_disabled) {
			h.said_disabled = 1;
			LOGP(DSDR, LOGL_NOTICE, "NTP helper disabled: a read took over %.0f s; the NTP state is unknown for the rest of the run.\n", NTP_DEADLINE_S);
		}
		unknown(n, "NTP helper disabled");
		return -1;
	}
	if (pthread_mutex_trylock(&h.lock))
		return 0;
	if (!h.pub.seq || h.pub.seq == n->seq) {
		pthread_mutex_unlock(&h.lock);
		if (!n->seq)
			unknown(n, "not read yet");
		return 0;
	}
	*n = h.pub;
	pthread_mutex_unlock(&h.lock);
	return 1;
}

void clock_ntp_describe(const clock_ntp_t *n, char *buf, size_t size)
{
	const ntp_timesync_t *t = &n->ts;
	char server[160] = "", extra[160] = "";
	double root;
	int len;

	if (n->state == CLOCK_NTP_UNKNOWN) {
		snprintf(buf, size, "unknown (%s)", n->why[0] ? n->why : "not read");
		return;
	}
	if (n->state != CLOCK_NTP_SYNC) {
		snprintf(buf, size, "NOT synchronised (%s)", n->why[0] ? n->why : "no NTP");
		return;
	}
	if (n->source == CLOCK_NTP_SRC_KERNEL) {
		snprintf(buf, size, "NTP (kernel), estimated error %.2f ms (max %.0f ms)", n->eps * 1e3, n->maxerror * 1e3);
		return;
	}
	if ((t->have & NTP_HAVE_SERVER_NAME) && (t->have & NTP_HAVE_SERVER_ADDR) && strcmp(t->server_name, t->server_address))
		snprintf(server, sizeof(server), " %s (%s)", t->server_name, t->server_address);
	else if (t->have & NTP_HAVE_SERVER_NAME)
		snprintf(server, sizeof(server), " %s", t->server_name);
	else if (t->have & NTP_HAVE_SERVER_ADDR)
		snprintf(server, sizeof(server), " %s", t->server_address);
	root = ((t->have & NTP_HAVE_ROOT_DELAY) && (t->have & NTP_HAVE_ROOT_DISP)) ? t->root_delay / 2.0 + t->root_dispersion : t->root_distance;
	len = 0;
	if (t->have & NTP_HAVE_POLL)
		len += snprintf(extra + len, sizeof(extra) - len, ", poll %.0f min", t->poll_interval / 60.0);
	if (t->have & NTP_HAVE_JITTER)
		len += snprintf(extra + len, sizeof(extra) - len, ", jitter %.1f ms", t->jitter * 1e3);
	if (n->note[0])
		snprintf(extra + len, sizeof(extra) - len, "; %s, the last good exchange used", n->note);
	snprintf(buf, size, "systemd-timesyncd%s, error bound %.1f ms (offset %.1f, delay %.1f, root %.1f)%s",
		 server, n->eps * 1e3, fabs(t->offset) * 1e3, t->delay * 1e3, root * 1e3, extra);
}
