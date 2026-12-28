/* SDR backend: the control thread that registers the programs' channels
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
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
#include <pthread.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/mman.h>
#include "../liblogging/logging.h"
#include "sdr_backend.h"
#include "sdr_priority.h"

#define MAX_PROGRAMS	SDR_ENGINE_MAX_GROUPS
#define MAX_AIR		SDR_BACKEND_MAX_AIR
#define WAKE_STOP	0
#define WAKE_AIR	1
#define AIR_TICK_S	0.02	/* activity and grant lengths looked at */
#define AIR_QUIET_S	0.1	/* silent this long: stopped sending */

/* air time of one TX channel of a program (the control thread only) */
typedef struct air_chan {
	int		sending;	/* seen within AIR_QUIET_S */
	double		last;		/* last seen (monotonic s) */
	int		unclaimed;	/* sending without the grant: logged */
	double		unclaimed_s;	/* of this stretch */
} air_chan_t;

typedef struct program {
	int		sock;		/* -1: free */
	sdr_group_t	*group;		/* NULL: not registered (yet) */
	int		memfd;
	void		*mem;
	size_t		size;
	char		name[32];
	char		label[48];	/* name/slot, for the log and the status */
	unsigned long	number;		/* of the registration */
	pid_t		pid;		/* of its process, 0: not known */
	sdr_front_msg_t	front;		/* a request for the front end */
	int		front_waits, front_taken;
	int		front_sent[2];	/* has the state of RX, TX */
	sdr_backend_req_t req;		/* a registration that waits for the device */
	int		req_waits;
	air_chan_t	air[SDR_ENGINE_MAX_CHAN];
} program_t;

/* air time of one frequency (the control thread only) */
typedef struct air_freq {
	int		used;
	double		freq;
	int		holder;		/* program slot, -1: free */
	int		hold_ms;	/* 0: until released */
	double		hold_t0;	/* monotonic s */
	double		hold_utc;
	int		queue[MAX_PROGRAMS], queue_ms[MAX_PROGRAMS], nq;
	int		tx_programs;	/* registered programs with a TX channel on it */
	int		sending;	/* of them now */
	int		seen;		/* of them with a block seen in this tick */
	int		overlapping;
	double		overlap_t0, overlap_last;
	int64_t		grants, ended, forced;
	double		unclaimed_s, overlap_s;
} air_freq_t;

struct sdr_backend {
	sdr_engine_t	*e;
	double		rx_centre, tx_centre;
	int		listen_sock;
	int		wake[2];	/* a byte: stop, or look at the air time again */
	pthread_t	thread;
	program_t	prog[MAX_PROGRAMS];
	volatile int	n_groups;
	air_freq_t	air[MAX_AIR];
	int		air_tick;	/* something to watch or a grant length running */
	double		air_last;	/* last tick (monotonic s) */
	sdr_front_msg_t	front[2];	/* state of RX, TX; magic 0: not known */
	unsigned long	registrations;	/* counted, numbers the programs */
	pthread_mutex_t	lock;		/* held while the control thread works, not while it waits */
};

static char error_text[256];

const char *sdr_backend_error(void)
{
	return error_text;
}

/*
 * air time (cooperative: nothing here changes what is sent)
 */

static double mono(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}

static double utc(void)
{
	struct timespec t;

	clock_gettime(CLOCK_REALTIME, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}

/* Who is on the device has changed: every program is told the state again */
static void front_again(sdr_backend_t *b)
{
	int i;

	for (i = 0; i < MAX_PROGRAMS; i++)
		b->prog[i].front_sent[0] = b->prog[i].front_sent[1] = 0;
}

static const char *label_of(sdr_backend_t *b, int slot)
{
	return (slot >= 0) ? b->prog[slot].label : "";
}

static air_freq_t *air_find(sdr_backend_t *b, double freq, int create)
{
	int i, free_i = -1;

	for (i = 0; i < MAX_AIR; i++) {
		if (b->air[i].used && fabs(b->air[i].freq - freq) <= SDR_AIR_TOL_HZ)
			return &b->air[i];
		if (!b->air[i].used && free_i < 0)
			free_i = i;
	}
	if (!create || free_i < 0)
		return NULL;
	memset(&b->air[free_i], 0, sizeof(b->air[free_i]));
	b->air[free_i].used = 1;
	b->air[free_i].freq = freq;
	b->air[free_i].holder = -1;
	return &b->air[free_i];
}

static void air_msg(sdr_air_msg_t *m, int type, double freq)
{
	memset(m, 0, sizeof(*m));
	m->magic = SDR_AIR_MAGIC;
	m->proto = SDR_BACKEND_PROTO;
	m->type = type;
	m->freq = freq;
}

static void air_send(sdr_backend_t *b, int slot, sdr_air_msg_t *m)
{
	if (slot < 0 || b->prog[slot].sock < 0)
		return;
	if (send(b->prog[slot].sock, m, sizeof(*m), MSG_NOSIGNAL | MSG_DONTWAIT) != sizeof(*m))
		LOGP(DSDR, LOGL_ERROR, "SDR backend: air time message to '%s' not sent: %s\n", b->prog[slot].label, strerror(errno));
}

static void air_refuse(sdr_backend_t *b, int slot, double freq, const char *why)
{
	sdr_air_msg_t m;

	air_msg(&m, SDR_AIR_REFUSED, freq);
	snprintf(m.text, sizeof(m.text), "%s", why);
	air_send(b, slot, &m);
}

/* the first one queued gets the grant */
static void air_grant_next(sdr_backend_t *b, air_freq_t *a)
{
	sdr_air_msg_t m;

	if (a->holder >= 0 || a->nq == 0)
		return;
	a->holder = a->queue[0];
	a->hold_ms = a->queue_ms[0];
	memmove(a->queue, a->queue + 1, (a->nq - 1) * sizeof(int));
	memmove(a->queue_ms, a->queue_ms + 1, (a->nq - 1) * sizeof(int));
	a->nq--;
	a->hold_t0 = mono();
	a->hold_utc = utc();
	a->grants++;
	air_msg(&m, SDR_AIR_GRANTED, a->freq);
	m.ms = a->hold_ms;
	m.t = a->hold_utc;
	air_send(b, a->holder, &m);
	if (a->hold_ms)
		LOGP(DSDR, LOGL_NOTICE, "SDR backend: air time on %.4f MHz granted to '%s' for %d ms\n", a->freq / 1e6, label_of(b, a->holder), a->hold_ms);
	else
		LOGP(DSDR, LOGL_NOTICE, "SDR backend: air time on %.4f MHz granted to '%s' until released\n", a->freq / 1e6, label_of(b, a->holder));
}

/* the holder's grant ends (type: RELEASED, ENDED, REVOKED, or 0: the holder is gone), the next one gets it */
static void air_end_hold(sdr_backend_t *b, air_freq_t *a, int type, const char *by)
{
	sdr_air_msg_t m;
	const char *how = (type == SDR_AIR_RELEASED) ? "released" : (type == SDR_AIR_ENDED) ? "ran out" : (type == SDR_AIR_REVOKED) ? "force released" : "freed (the holder left)";

	if (a->holder < 0)
		return;
	if (type) {
		air_msg(&m, type, a->freq);
		if (by)
			snprintf(m.name, sizeof(m.name), "%s", by);
		air_send(b, a->holder, &m);
	}
	LOGP(DSDR, LOGL_NOTICE, "SDR backend: air time on %.4f MHz of '%s' %s%s%s after %.3f s\n", a->freq / 1e6, label_of(b, a->holder), how,
		by ? " by " : "", by ? by : "", mono() - a->hold_t0);
	if (type == SDR_AIR_ENDED)
		a->ended++;
	if (type == SDR_AIR_REVOKED)
		a->forced++;
	a->holder = -1;
	air_grant_next(b, a);
}

static int air_queued(const air_freq_t *a, int slot)
{
	int i;

	for (i = 0; i < a->nq; i++)
		if (a->queue[i] == slot)
			return i;
	return -1;
}

static void air_unqueue(air_freq_t *a, int i)
{
	memmove(a->queue + i, a->queue + i + 1, (a->nq - i - 1) * sizeof(int));
	memmove(a->queue_ms + i, a->queue_ms + i + 1, (a->nq - i - 1) * sizeof(int));
	a->nq--;
}

/* which TX channels are watched: on a frequency with two or more programs
 * sending, or with a grant or a claim; whether the control thread ticks */
static void air_update(sdr_backend_t *b)
{
	int i, j, k, tick = 0;

	for (i = 0; i < MAX_AIR; i++)
		b->air[i].tx_programs = 0;
	for (i = 0; i < MAX_PROGRAMS; i++) {
		sdr_group_t *g = b->prog[i].group;

		if (!g)
			continue;
		for (k = 0; k < g->n_tx; k++) {
			double f = b->tx_centre + g->tx_offset[k];
			air_freq_t *a = air_find(b, f, 0);
			int seen_before = 0;

			/* one program with two channels on one frequency counts once */
			for (j = 0; j < k; j++)
				if (fabs(b->tx_centre + g->tx_offset[j] - f) <= SDR_AIR_TOL_HZ)
					seen_before = 1;
			if (seen_before)
				continue;
			if (!a) {
				/* another program on it? */
				int other = 0, i2, k2;

				for (i2 = 0; i2 < MAX_PROGRAMS && !other; i2++) {
					sdr_group_t *g2 = b->prog[i2].group;

					if (!g2 || i2 == i)
						continue;
					for (k2 = 0; k2 < g2->n_tx; k2++)
						if (fabs(b->tx_centre + g2->tx_offset[k2] - f) <= SDR_AIR_TOL_HZ)
							other = 1;
				}
				if (!other)
					continue;
				a = air_find(b, f, 1);
				if (!a) {
					LOGP(DSDR, LOGL_NOTICE, "SDR backend: more than %d frequencies with air time, %.4f MHz not watched\n", MAX_AIR, f / 1e6);
					continue;
				}
			}
			a->tx_programs++;
		}
	}
	for (i = 0; i < MAX_PROGRAMS; i++) {
		program_t *p = &b->prog[i];
		sdr_group_t *g = p->group;

		if (!g)
			continue;
		for (k = 0; k < g->n_tx; k++) {
			air_freq_t *a = air_find(b, b->tx_centre + g->tx_offset[k], 0);
			int watch = a && (a->tx_programs >= 2 || a->holder >= 0 || a->nq > 0);

			if (!watch && g->tx_watch[k]) {
				if (p->air[k].unclaimed)
					LOGP(DSDR, LOGL_NOTICE, "SDR backend: '%s' on %.4f MHz: no longer watched (%.3f s without air time)\n", p->label,
						(b->tx_centre + g->tx_offset[k]) / 1e6, p->air[k].unclaimed_s);
				memset(&p->air[k], 0, sizeof(p->air[k]));
			}
			g->tx_watch[k] = watch;
			if (watch)
				tick = 1;
		}
	}
	/* frequencies nobody uses any more are forgotten (their counters with them) */
	for (i = 0; i < MAX_AIR; i++) {
		air_freq_t *a = &b->air[i];

		if (!a->used)
			continue;
		if (a->tx_programs < 2 && a->holder < 0 && a->nq == 0) {
			/* no longer watched: no tick counts it any more */
			if (a->overlapping)
				LOGP(DSDR, LOGL_NOTICE, "SDR backend: sending at once on %.4f MHz ended after %.3f s (a program left)\n", a->freq / 1e6,
					a->overlap_last - a->overlap_t0 + AIR_TICK_S);
			a->overlapping = 0;
			a->sending = 0;
			a->seen = 0;
		}
		if (a->tx_programs == 0 && a->holder < 0 && a->nq == 0)
			a->used = 0;
		else if (a->holder >= 0 && a->hold_ms)
			tick = 1;
	}
	if (tick && !b->air_tick)
		b->air_last = mono();
	b->air_tick = tick;
}

static void air_tick(sdr_backend_t *b)
{
	double now = mono(), dt = now - b->air_last, delta = 0.0;
	int i, k, seen, changed = 0;

	if (dt > 0.1)
		dt = 0.1;	/* the control thread was held up: not counted as sending */
	b->air_last = now;
	for (i = 0; i < MAX_AIR; i++) {
		air_freq_t *a = &b->air[i];

		if (a->used && a->holder >= 0 && a->hold_ms && now - a->hold_t0 >= a->hold_ms / 1000.0) {
			air_end_hold(b, a, SDR_AIR_ENDED, NULL);
			changed = 1;
		}
		a->sending = 0;
	}
	if (changed)
		air_update(b);
	for (i = 0; i < MAX_PROGRAMS; i++) {
		program_t *p = &b->prog[i];
		sdr_group_t *g = p->group;

		if (!g)
			continue;
		for (k = 0; k < g->n_tx; k++) {
			air_chan_t *c = &p->air[k];
			double f = b->tx_centre + g->tx_offset[k];
			air_freq_t *a;

			if (!g->tx_watch[k])
				continue;
			a = air_find(b, f, 0);
			/* decided and counted only on what the TX thread saw since the last tick (a block
			 * not silent): the time since the last such block (a device block may be longer
			 * than a tick), or one tick at a start. 'sending' only holds the state for the
			 * status and the stop line, AIR_QUIET_S after the last block. */
			seen = __atomic_exchange_n(&g->tx_seen[k], 0, __ATOMIC_RELAXED);
			if (seen) {
				delta = (c->sending && now - c->last < AIR_QUIET_S) ? now - c->last : dt;
				c->last = now;
				c->sending = 1;
			} else if (c->sending && now - c->last > AIR_QUIET_S)
				c->sending = 0;
			if (seen && a && a->holder != i) {
				if (!c->unclaimed)
					LOGP(DSDR, LOGL_NOTICE, "SDR backend: '%s' sends on %.4f MHz without air time (holder: %s)\n", p->label, f / 1e6,
						(a->holder >= 0) ? label_of(b, a->holder) : "none");
				c->unclaimed = 1;
				c->unclaimed_s += delta;
				a->unclaimed_s += delta;
			} else if (c->unclaimed && (seen || !c->sending)) {
				LOGP(DSDR, LOGL_NOTICE, "SDR backend: '%s' on %.4f MHz: %.3f s without air time, %s\n", p->label, f / 1e6, c->unclaimed_s,
					seen ? "now granted" : "stopped");
				c->unclaimed = 0;
				c->unclaimed_s = 0.0;
			}
			if (a) {
				if (c->sending)
					a->sending++;
				if (seen)
					a->seen++;
			}
		}
	}
	for (i = 0; i < MAX_AIR; i++) {
		air_freq_t *a = &b->air[i];

		if (!a->used)
			continue;
		if (a->seen >= 2) {
			if (!a->overlapping) {
				LOGP(DSDR, LOGL_NOTICE, "SDR backend: %d programs send at once on %.4f MHz\n", a->seen, a->freq / 1e6);
				a->overlapping = 1;
				a->overlap_t0 = now;
				a->overlap_s += dt;
			} else
				a->overlap_s += (now - a->overlap_last < AIR_QUIET_S) ? now - a->overlap_last : dt;
			a->overlap_last = now;
		} else if (a->overlapping && a->sending < 2) {
			LOGP(DSDR, LOGL_NOTICE, "SDR backend: sending at once on %.4f MHz ended after %.3f s\n", a->freq / 1e6, a->overlap_last - a->overlap_t0 + dt);
			a->overlapping = 0;
		}
		a->seen = 0;
	}
}

/* the state of one frequency; 0 if there is none at this index */
static int air_entry(sdr_backend_t *b, int i, sdr_air_msg_t *m)
{
	air_freq_t *a = &b->air[i];
	int j, k, len = 0;

	if (!a->used)
		return 0;
	air_msg(m, SDR_AIR_ENTRY, a->freq);
	if (a->holder >= 0) {
		snprintf(m->holder, sizeof(m->holder), "%s", label_of(b, a->holder));
		m->ms = a->hold_ms;
		m->t = a->hold_utc;
		m->held_s = mono() - a->hold_t0;
	}
	m->waiting = a->nq;
	m->tx_programs = a->tx_programs;
	m->sending = a->sending;
	m->grants = a->grants;
	m->ended = a->ended;
	m->forced = a->forced;
	m->unclaimed_s = a->unclaimed_s;
	m->overlap_s = a->overlap_s;
	/* "queue: a, b; sending: c, d" */
	for (j = 0; j < a->nq && len < (int)sizeof(m->text); j++)
		len += snprintf(m->text + len, sizeof(m->text) - len, "%s%s", j ? ", " : "queue: ", label_of(b, a->queue[j]));
	for (j = 0, k = 0; j < MAX_PROGRAMS && len < (int)sizeof(m->text); j++) {
		sdr_group_t *g = b->prog[j].group;
		int c, on = 0;

		if (!g)
			continue;
		for (c = 0; c < g->n_tx; c++)
			if (b->prog[j].air[c].sending && fabs(b->tx_centre + g->tx_offset[c] - a->freq) <= SDR_AIR_TOL_HZ)
				on = 1;
		if (on)
			len += snprintf(m->text + len, sizeof(m->text) - len, "%s%s", k++ ? ", " : (a->nq ? "; sending: " : "sending: "), b->prog[j].label);
	}
	return 1;
}

static void air_status(sdr_backend_t *b, int slot)
{
	sdr_air_msg_t m;
	int i;

	for (i = 0; i < MAX_AIR; i++) {
		if (air_entry(b, i, &m))
			air_send(b, slot, &m);
	}
	air_msg(&m, SDR_AIR_END, 0.0);
	air_send(b, slot, &m);
}

static void air_request(sdr_backend_t *b, int slot, sdr_air_msg_t *req)
{
	program_t *p = &b->prog[slot];
	sdr_air_msg_t m;
	air_freq_t *a;
	int q;

	if (req->proto != SDR_BACKEND_PROTO) {
		air_refuse(b, slot, req->freq, "air time: another protocol version");
		return;
	}
	/* a tool (not registered) names itself */
	if (!p->group) {
		req->name[sizeof(req->name) - 1] = '\0';
		snprintf(p->name, sizeof(p->name), "%s", req->name[0] ? req->name : "tool");
		snprintf(p->label, sizeof(p->label), "%s/%d", req->name[0] ? req->name : "tool", slot);
	}
	switch (req->type) {
	case SDR_AIR_CLAIM:
		if (req->ms < 0 || !(req->freq > 0.0)) {
			air_refuse(b, slot, req->freq, "claim: frequency or length out of range");
			return;
		}
		a = air_find(b, req->freq, 1);
		if (!a) {
			air_refuse(b, slot, req->freq, "claim: too many frequencies with air time");
			return;
		}
		if (a->holder == slot || air_queued(a, slot) >= 0) {
			air_refuse(b, slot, req->freq, "claim: already holding or queued on this frequency");
			return;
		}
		a->queue[a->nq] = slot;
		a->queue_ms[a->nq] = req->ms;
		a->nq++;
		if (a->holder < 0)
			air_grant_next(b, a);
		else {
			air_msg(&m, SDR_AIR_QUEUED, a->freq);
			m.position = a->nq;
			m.waiting = a->nq;
			snprintf(m.holder, sizeof(m.holder), "%s", label_of(b, a->holder));
			air_send(b, slot, &m);
			LOGP(DSDR, LOGL_NOTICE, "SDR backend: air time on %.4f MHz: '%s' waits (%d in the queue, holder '%s')\n", a->freq / 1e6, p->label,
				a->nq, label_of(b, a->holder));
		}
		break;
	case SDR_AIR_RELEASE:
		a = air_find(b, req->freq, 0);
		if (a && a->holder == slot)
			air_end_hold(b, a, SDR_AIR_RELEASED, NULL);
		else if (a && (q = air_queued(a, slot)) >= 0) {
			air_unqueue(a, q);
			air_msg(&m, SDR_AIR_RELEASED, a->freq);
			air_send(b, slot, &m);
			LOGP(DSDR, LOGL_NOTICE, "SDR backend: air time on %.4f MHz: '%s' no longer waits\n", a->freq / 1e6, p->label);
		} else {
			air_refuse(b, slot, req->freq, "release: nothing held or queued on this frequency");
			return;
		}
		break;
	case SDR_AIR_FORCE:
		a = air_find(b, req->freq, 0);
		if (!a || a->holder < 0) {
			air_refuse(b, slot, req->freq, "force release: nobody holds this frequency");
			return;
		}
		air_end_hold(b, a, SDR_AIR_REVOKED, p->label);
		air_msg(&m, SDR_AIR_DONE, a->freq);
		air_send(b, slot, &m);
		break;
	case SDR_AIR_STATUS:
		air_status(b, slot);
		return;
	default:
		air_refuse(b, slot, req->freq, "air time: unknown request");
		return;
	}
	air_update(b);
}

/* a program gone: its grants and claims with it */
static void air_drop(sdr_backend_t *b, int slot)
{
	program_t *p = &b->prog[slot];
	int i, k, q;

	for (k = 0; p->group && k < p->group->n_tx; k++)
		if (p->air[k].unclaimed)
			LOGP(DSDR, LOGL_NOTICE, "SDR backend: '%s' on %.4f MHz: left while sending without air time (%.3f s)\n", p->label,
				(b->tx_centre + p->group->tx_offset[k]) / 1e6, p->air[k].unclaimed_s);

	for (i = 0; i < MAX_AIR; i++) {
		air_freq_t *a = &b->air[i];

		if (!a->used)
			continue;
		if ((q = air_queued(a, slot)) >= 0)
			air_unqueue(a, q);
		if (a->holder == slot)
			air_end_hold(b, a, 0, NULL);
	}
}

static void program_drop(sdr_backend_t *b, program_t *p)
{
	air_drop(b, (int)(p - b->prog));
	if (p->group) {
		sdr_engine_group_remove(b->e, p->group);
		p->group = NULL;
		b->n_groups--;
		front_again(b);
		LOGP(DSDR, LOGL_NOTICE, "SDR backend: '%s' left, its channels removed\n", p->label);
	}
	if (p->mem)
		munmap(p->mem, p->size);
	if (p->memfd >= 0)
		close(p->memfd);
	if (p->sock >= 0)
		close(p->sock);
	memset(p, 0, sizeof(*p));
	p->sock = -1;
	p->memfd = -1;
	air_update(b);
}

static void answer(int sock, sdr_backend_ans_t *ans, int fd)
{
	struct msghdr m;
	struct iovec iov = { ans, sizeof(*ans) };
	char cbuf[CMSG_SPACE(sizeof(int))];

	ans->magic = SDR_BACKEND_MAGIC;
	ans->proto = SDR_BACKEND_PROTO;
	memset(&m, 0, sizeof(m));
	m.msg_iov = &iov;
	m.msg_iovlen = 1;
	if (fd >= 0) {
		struct cmsghdr *c;

		memset(cbuf, 0, sizeof(cbuf));
		m.msg_control = cbuf;
		m.msg_controllen = sizeof(cbuf);
		c = CMSG_FIRSTHDR(&m);
		c->cmsg_level = SOL_SOCKET;
		c->cmsg_type = SCM_RIGHTS;
		c->cmsg_len = CMSG_LEN(sizeof(int));
		memcpy(CMSG_DATA(c), &fd, sizeof(int));
	}
	if (sendmsg(sock, &m, MSG_NOSIGNAL) < 0)
		LOGP(DSDR, LOGL_ERROR, "SDR backend: answer not sent: %s\n", strerror(errno));
}

/*
 * front end
 */

static pid_t peer_pid(int sock)
{
	struct ucred who;
	socklen_t len = sizeof(who);

	return getsockopt(sock, SOL_SOCKET, SO_PEERCRED, &who, &len) ? 0 : who.pid;
}

static int front_send(program_t *p, const sdr_front_msg_t *m)
{
	return send(p->sock, m, sizeof(*m), MSG_NOSIGNAL | MSG_DONTWAIT) == sizeof(*m);
}

static void front_answer(program_t *p, const sdr_front_msg_t *request, int rc, const char *text)
{
	sdr_front_msg_t m = { .magic = SDR_FRONT_MAGIC, .proto = SDR_BACKEND_PROTO, .type = SDR_FRONT_ANSWER, .tx = request->tx, .id = request->id, .rc = rc, .row = request->row };

	snprintf(m.text, sizeof(m.text), "%s", text);
	if (!front_send(p, &m))
		LOGP(DSDR, LOGL_ERROR, "SDR backend: answer to '%s' not sent: %s\n", p->label, strerror(errno));
}

/* a request waits for sdr_backend_take_front() */
static void front_request(sdr_backend_t *b, program_t *p, sdr_front_msg_t *m)
{
	(void)b;
	m->antenna[sizeof(m->antenna) - 1] = '\0';
	if (m->proto != SDR_BACKEND_PROTO || m->type != SDR_FRONT_SET || (m->tx != 0 && m->tx != 1))
		front_answer(p, m, -EINVAL, "not a front end request of this protocol");
	else if (!p->group)
		front_answer(p, m, -EPERM, "only for a program with channels on the backend");
	else if (p->front_waits || p->front_taken)
		front_answer(p, m, -EALREADY, "the request before is not done yet");
	else {
		p->front = *m;
		p->front_waits = 1;
	}
}

/* the programs of other processes; their number, the names in text */
static int others(sdr_backend_t *b, const program_t *p, char *text, size_t size)
{
	size_t len = 0;
	int i, n = 0;

	for (i = 0; i < MAX_PROGRAMS; i++) {
		const program_t *o = &b->prog[i];

		if (o == p || !o->group || (p->pid && o->pid == p->pid))
			continue;
		if (len < size)
			len += snprintf(text + len, size - len, "%s%s", n ? ", " : "", o->label);
		n++;
	}
	return n;
}

int sdr_backend_take_front(sdr_backend_t *b, sdr_front_msg_t *request)
{
	char names[120], text[200];
	int i, slot = -1;

	pthread_mutex_lock(&b->lock);
	for (i = 0; i < MAX_PROGRAMS && slot < 0; i++) {
		program_t *p = &b->prog[i];

		if (!p->front_waits)
			continue;
		p->front_waits = 0;
		if (!(p->front.what & SDR_FRONT_FREQ) && others(b, p, names, sizeof(names))) {
			snprintf(text, sizeof(text), "the SDR is shared with %s; change it on the backend's socket", names);
			LOGP(DSDR, LOGL_NOTICE, "SDR backend: '%s' may not change the front end, shared with %s\n", p->label, names);
			front_answer(p, &p->front, -EBUSY, text);
			continue;
		}
		p->front_taken = 1;
		*request = p->front;
		slot = i;
	}
	pthread_mutex_unlock(&b->lock);
	return slot;
}

void sdr_backend_answer_front(sdr_backend_t *b, int slot, const sdr_front_msg_t *request, int rc, const char *text)
{
	program_t *p = &b->prog[slot];

	pthread_mutex_lock(&b->lock);
	/* not to another program that has come to this slot meanwhile */
	if (p->front_taken) {
		p->front_taken = 0;
		if (request->what & SDR_FRONT_FREQ)
			LOGP(DSDR, LOGL_INFO, "SDR backend: '%s' asks for %.6f MHz: %s\n", p->label, request->freq / 1e6, rc ? text : "done");
		else
			LOGP(DSDR, LOGL_NOTICE, "SDR backend: '%s' changes the %s front end: %s\n", p->label, request->tx ? "TX" : "RX", rc ? text : "done");
		front_answer(p, request, rc, text);
	}
	pthread_mutex_unlock(&b->lock);
}

#define TUNE_SETTLE_US	5000	/* until the samples of a device that was tuned are from the new frequency */

/* A transmit channel of a program has left a frequency: its grant and its claim there end */
static void air_left(sdr_backend_t *b, int slot, int channel, double freq)
{
	program_t *p = &b->prog[slot];
	air_freq_t *a = air_find(b, freq, 0);
	int c, q;

	if (p->air[channel].unclaimed)
		LOGP(DSDR, LOGL_NOTICE, "SDR backend: '%s' on %.4f MHz: %.3f s without air time, left\n", p->label, freq / 1e6, p->air[channel].unclaimed_s);
	memset(&p->air[channel], 0, sizeof(p->air[channel]));
	for (c = 0; c < p->group->n_tx; c++)
		if (fabs(b->tx_centre + p->group->tx_offset[c] - freq) <= SDR_AIR_TOL_HZ)
			a = NULL;
	if (a && (q = air_queued(a, slot)) >= 0)
		air_unqueue(a, q);
	if (a && a->holder == slot)
		air_end_hold(b, a, SDR_AIR_RELEASED, NULL);
	air_update(b);
}

/* What moves the device: the channels of a program that registers, or another frequency of a channel of p */
typedef struct tune_wish {
	int		tx;
	const double	*add;		/* frequencies of the channels that register (Hz) */
	int		n_add, add_rate;	/* their number, their DSP rate */
	program_t	*p;		/* NULL: no channel changes */
	int		channel;
	double		freq;
	int		row;		/* RX: the first row of the ring of p from there */
} tune_wish_t;

/* The frequency that a channel of a registered program has with the wish done */
static double wished_freq(sdr_backend_t *b, const tune_wish_t *w, int slot, int c, double centre)
{
	const sdr_group_t *g = b->prog[slot].group;

	if (&b->prog[slot] == w->p && c == w->channel)
		return w->freq;
	return centre + (w->tx ? g->tx_offset : g->rx_offset)[c];
}

/* How far the nearest channel is from a centre with the wish done, 1.0: the edge of what it uses is at the centre */
static double clearance(sdr_backend_t *b, const tune_wish_t *w, double before, double centre)
{
	double least = INFINITY;
	int i, c;

	for (c = 0; c < w->n_add; c++)
		least = fmin(least, fabs(w->add[c] - centre) / (CHANNELIZER_PASS * w->add_rate));
	for (i = 0; i < MAX_PROGRAMS; i++) {
		sdr_group_t *g = b->prog[i].group;

		for (c = 0; g && c < (w->tx ? g->n_tx : g->n_rx); c++)
			least = fmin(least, fabs(wished_freq(b, w, i, c, before) - centre) / (CHANNELIZER_PASS * g->dsp_rate));
	}
	return least;
}

#define CLEAR		1.5	/* clearance() wanted */
#define CLEAR_STEPS	8	/* centres tried for each half of what a channel uses */

/* The centre for channels from low to high, near their middle with none of them on it: there is the DC of the receiver
 * or the carrier leakage of the transmitter. The clearest one if none is clear within the band */
static double choose_centre(sdr_backend_t *b, const tune_wish_t *w, double before, double low, double high, double pass, double usable)
{
	const double middle = (low + high) / 2.0, slack = (usable - (high - low)) / 2.0 - pass, step = pass / CLEAR_STEPS;
	double best = middle, most = clearance(b, w, before, middle), try, clear;
	int i;

	for (i = 1; most < CLEAR - 1e-6 && i * step <= slack + 1e-3; i++) {
		for (try = middle - i * step; ; try = middle + i * step) {
			clear = clearance(b, w, before, try);
			if (clear > most + 1e-6) {
				most = clear;
				best = try;
			}
			if (try > middle || most >= CLEAR - 1e-6)
				break;
		}
	}
	return best;
}

/* The device to a centre for the wish, and the channels that are there with it. All of them are of one process */
static int tune_device(sdr_backend_t *b, tune_wish_t *w, double usable, int (*move)(int tx, double centre), const char *label, char *why, size_t len)
{
	const int tx = w->tx;
	double *now = tx ? &b->tx_centre : &b->rx_centre;
	const double before = *now, first = w->p ? w->freq : w->add[0];
	double low = first, high = first, pass = CHANNELIZER_PASS * w->add_rate, centre;
	double off[SDR_ENGINE_MAX_CHAN];
	int i, c, row, rc;

	for (c = 0; c < w->n_add; c++) {
		low = fmin(low, w->add[c]);
		high = fmax(high, w->add[c]);
	}
	for (i = 0; i < MAX_PROGRAMS; i++) {
		sdr_group_t *g = b->prog[i].group;

		for (c = 0; g && c < (tx ? g->n_tx : g->n_rx); c++) {
			double f = wished_freq(b, w, i, c, before);

			low = fmin(low, f);
			high = fmax(high, f);
			pass = fmax(pass, CHANNELIZER_PASS * g->dsp_rate);
		}
	}
	if (high - low + 2.0 * pass > usable) {
		snprintf(why, len, "%.6f MHz: the channels from %.6f to %.6f MHz are too far apart for the band of the SDR (%.3f MHz)", first / 1e6,
			low / 1e6, high / 1e6, usable / 1e6);
		return -ERANGE;
	}
	centre = choose_centre(b, w, before, low, high, pass, usable);
	rc = move(tx, centre);
	if (rc < 0) {
		snprintf(why, len, "%.6f MHz: the SDR cannot be tuned there", first / 1e6);
		return rc;
	}
	if (!tx)
		usleep(TUNE_SETTLE_US);
	*now = centre;
	for (i = 0; i < MAX_PROGRAMS; i++) {
		sdr_group_t *g = b->prog[i].group;

		if (!g || !(tx ? g->n_tx : g->n_rx))
			continue;
		for (c = 0; c < (tx ? g->n_tx : g->n_rx); c++)
			off[c] = wished_freq(b, w, i, c, before) - centre;
		rc = sdr_engine_group_tune(b->e, g, tx, off, &row);
		if (rc < 0) {
			snprintf(why, len, "%s", sdr_engine_error());
			/* one group is the usual case: it is still where it was */
			if (move(tx, before) == 0)
				*now = before;
			return rc;
		}
		if (!tx && &b->prog[i] == w->p)
			w->row = row;
	}
	LOGP(DSDR, LOGL_INFO, "SDR backend: the %s is tuned to %.6f MHz for '%s'\n", tx ? "transmitter" : "receiver", centre / 1e6, label);
	return 0;
}

/* May the device leave its band for p, for a channel at freq: 0, or -errno with the reason */
static int may_move(sdr_backend_t *b, const program_t *p, double freq, const sdr_front_msg_t *state, double room, char *why, size_t len)
{
	const double centre = state->tx ? b->tx_centre : b->rx_centre;
	char names[120];

	if (!state->may_tune) {
		snprintf(why, len, "%.6f MHz: outside of the band of the SDR, %.6f to %.6f MHz, and programs may not tune it (its setting client.tune)", freq / 1e6,
			(centre - room) / 1e6, (centre + room) / 1e6);
		return -EPERM;
	}
	if (!state->live) {
		snprintf(why, len, "%.6f MHz: outside of the band of the SDR, %.6f to %.6f MHz", freq / 1e6, (centre - room) / 1e6, (centre + room) / 1e6);
		return -ERANGE;
	}
	if (others(b, p, names, sizeof(names))) {
		snprintf(why, len, "%.6f MHz: outside of the band of the SDR, which stays for %s", freq / 1e6, names);
		return -EBUSY;
	}
	return 0;
}

int sdr_backend_tune(sdr_backend_t *b, int slot, sdr_front_msg_t *request, const sdr_front_msg_t *state, int (*move)(int tx, double centre), char *why, size_t len)
{
	program_t *p = &b->prog[slot];
	const int tx = request->tx;
	const char wake = WAKE_AIR;
	double off[SDR_ENGINE_MAX_CHAN], room, centre, left;
	int rc = -EINVAL, n;

	pthread_mutex_lock(&b->lock);
	n = p->group ? (tx ? p->group->n_tx : p->group->n_rx) : 0;
	if (!p->front_taken || !p->group)
		snprintf(why, len, "the program is gone");
	else if (request->what != SDR_FRONT_FREQ || request->channel < 0 || request->channel >= n || !isfinite(request->freq))
		snprintf(why, len, "no such channel or frequency");
	else if (!state->may_tune) {
		snprintf(why, len, "the SDR backend does not let programs tune (its setting client.tune)");
		rc = -EPERM;
	} else {
		centre = tx ? b->tx_centre : b->rx_centre;
		memcpy(off, tx ? p->group->tx_offset : p->group->rx_offset, n * sizeof(*off));
		left = centre + off[request->channel];
		room = state->usable / 2.0 - CHANNELIZER_PASS * p->group->dsp_rate;
		if (fabs(request->freq - centre) <= room) {
			off[request->channel] = request->freq - centre;
			rc = sdr_engine_group_tune(b->e, p->group, tx, off, &request->row);
			if (rc < 0)
				snprintf(why, len, "%s", sdr_engine_error());
		} else {
			tune_wish_t wish = { .tx = tx, .p = p, .channel = request->channel, .freq = request->freq, .row = request->row };

			rc = may_move(b, p, request->freq, state, room, why, len);
			if (rc == 0)
				rc = tune_device(b, &wish, state->usable, move, p->label, why, len);
			request->row = wish.row;
		}
		if (tx && rc == 0) {
			air_left(b, slot, request->channel, left);
			if (write(b->wake[1], &wake, 1) != 1)
				LOGP(DSDR, LOGL_ERROR, "SDR backend: control thread not woken\n");
		}
	}
	pthread_mutex_unlock(&b->lock);
	return rc;
}

void sdr_backend_front_state(sdr_backend_t *b, const sdr_front_msg_t *state)
{
	sdr_front_msg_t *now = &b->front[!!state->tx];
	int i;

	pthread_mutex_lock(&b->lock);
	if (memcmp(now, state, sizeof(*now))) {
		*now = *state;
		for (i = 0; i < MAX_PROGRAMS; i++)
			b->prog[i].front_sent[!!state->tx] = 0;
	}
	for (i = 0; i < MAX_PROGRAMS; i++) {
		program_t *p = &b->prog[i];
		sdr_front_msg_t m;

		/* one that does not read them gets it when there is room again */
		if (!p->group || p->front_sent[!!state->tx])
			continue;
		m = *now;
		m.shared = others(b, p, NULL, 0) > 0;
		p->front_sent[!!state->tx] = front_send(p, &m);
	}
	pthread_mutex_unlock(&b->lock);
}

/* The first channel of a registration outside of the band for channels in a direction, -1: none, or the band is not known */
static int outside(sdr_backend_t *b, const sdr_backend_req_t *req, const sdr_front_msg_t *state, double *room)
{
	const double centre = state->tx ? b->tx_centre : b->rx_centre;
	const double *freq = state->tx ? req->tx_freq : req->rx_freq;
	int c;

	*room = state->usable / 2.0 - CHANNELIZER_PASS * req->dsp_rate;
	if (!state->magic || !(state->tx ? b->e->tx_rate : b->e->rx_rate))
		return -1;
	for (c = 0; c < (state->tx ? req->n_tx : req->n_rx); c++)
		if (isfinite(freq[c]) && fabs(freq[c] - centre) > *room)
			return c;
	return -1;
}

/* The channels of a program onto the engine, and the answer. why: the reason when the band is not for them */
static void program_register(sdr_backend_t *b, program_t *p, const sdr_backend_req_t *request, const char *why)
{
	const sdr_backend_req_t req = *request;
	sdr_backend_ans_t ans;
	double rx_off[SDR_ENGINE_MAX_CHAN], tx_off[SDR_ENGINE_MAX_CHAN];
	int c, rows;

	memset(&ans, 0, sizeof(ans));
	for (c = 0; c < req.n_rx; c++)
		rx_off[c] = req.rx_freq[c] - b->rx_centre;
	for (c = 0; c < req.n_tx; c++)
		tx_off[c] = req.tx_freq[c] - b->tx_centre;
	/* the view in sealed shared memory */
	rows = sdr_engine_rows(req.dsp_rate, req.ring_ms);
	p->size = sdr_view_size(req.n_rx, req.n_tx, rows);
	p->memfd = memfd_create("sdr-backend-view", MFD_CLOEXEC | MFD_ALLOW_SEALING);
	if (p->memfd < 0 || ftruncate(p->memfd, (off_t)p->size) < 0
	 || fcntl(p->memfd, F_ADD_SEALS, F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL) < 0) {
		snprintf(ans.error, sizeof(ans.error), "shared memory: %s", strerror(errno));
		goto refuse;
	}
	p->mem = mmap(NULL, p->size, PROT_READ | PROT_WRITE, MAP_SHARED, p->memfd, 0);
	if (p->mem == MAP_FAILED) {
		p->mem = NULL;
		snprintf(ans.error, sizeof(ans.error), "shared memory: %s", strerror(errno));
		goto refuse;
	}
	p->group = sdr_engine_group_add_mem(b->e, req.dsp_rate, req.n_rx, rx_off, req.n_tx, tx_off, req.ring_ms, req.tx_target, p->mem, p->size);
	if (!p->group) {
		snprintf(ans.error, sizeof(ans.error), "%s", why[0] ? why : sdr_engine_error());
		goto refuse;
	}
	b->n_groups++;
	front_again(b);
	p->number = ++b->registrations;
	memcpy(p->name, req.name, sizeof(p->name));
	snprintf(p->label, sizeof(p->label), "%s/%d", req.name, (int)(p - b->prog));
	memset(p->air, 0, sizeof(p->air));
	air_update(b);
	LOGP(DSDR, LOGL_NOTICE, "SDR backend: '%s' registered %d RX / %d TX channels at DSP rate %d%s\n", p->label, req.n_rx, req.n_tx, req.dsp_rate,
		p->group->chain ? " (above the filter banks' rate: per-channel chain)" : "");
	ans.ok = 1;
	ans.view_size = p->size;
	ans.tx_scale = sdr_engine_tx_scale(b->e);
	ans.rx_centre = b->rx_centre;
	ans.tx_centre = b->tx_centre;
	answer(p->sock, &ans, p->memfd);
	return;

refuse:
	LOGP(DSDR, LOGL_NOTICE, "SDR backend: request refused: %s\n", ans.error);
	answer(p->sock, &ans, -1);
	/* the connection stays: the program may close it or ask again */
	if (p->mem)
		munmap(p->mem, p->size);
	if (p->memfd >= 0)
		close(p->memfd);
	p->mem = NULL;
	p->memfd = -1;
}

int sdr_backend_register(sdr_backend_t *b, const sdr_front_msg_t state[2], int (*move)(int tx, double centre))
{
	int i, tx, c, rc, n = 0;

	pthread_mutex_lock(&b->lock);
	for (i = 0; i < MAX_PROGRAMS; i++) {
		program_t *p = &b->prog[i];
		char why[200] = "";

		if (!p->req_waits)
			continue;
		p->req_waits = 0;
		for (tx = 0, rc = 0; tx < 2 && rc == 0; tx++) {
			tune_wish_t wish = { .tx = tx, .add = tx ? p->req.tx_freq : p->req.rx_freq, .n_add = tx ? p->req.n_tx : p->req.n_rx, .add_rate = p->req.dsp_rate };
			double room;

			c = outside(b, &p->req, &state[tx], &room);
			if (c < 0)
				continue;
			rc = may_move(b, p, wish.add[c], &state[tx], room, why, sizeof(why));
			if (rc == 0)
				rc = tune_device(b, &wish, state[tx].usable, move, p->req.name, why, sizeof(why));
		}
		program_register(b, p, &p->req, why);
		n++;
	}
	pthread_mutex_unlock(&b->lock);
	return n;
}

/* one request of a program */
static void program_request(sdr_backend_t *b, program_t *p)
{
	union {
		sdr_backend_req_t req;
		sdr_air_msg_t air;
		sdr_front_msg_t front;
	} u;
	sdr_backend_req_t req;
	sdr_backend_ans_t ans;
	ssize_t n;
	int tx;

	n = recv(p->sock, &u, sizeof(u), 0);
	if (n <= 0) {
		/* closed (or an error): the program is gone */
		program_drop(b, p);
		return;
	}
	if (n == sizeof(u.air) && u.air.magic == SDR_AIR_MAGIC) {
		air_request(b, (int)(p - b->prog), &u.air);
		return;
	}
	if (n == sizeof(u.front) && u.front.magic == SDR_FRONT_MAGIC) {
		front_request(b, p, &u.front);
		return;
	}
	memset(&req, 0, sizeof(req));
	memcpy(&req, &u.req, ((size_t)n < sizeof(req)) ? (size_t)n : sizeof(req));
	memset(&ans, 0, sizeof(ans));
	if (n != sizeof(req) || req.magic != SDR_BACKEND_MAGIC || req.proto != SDR_BACKEND_PROTO) {
		snprintf(ans.error, sizeof(ans.error), "not a request of protocol %d", SDR_BACKEND_PROTO);
		goto refuse;
	}
	if (p->group || p->req_waits) {
		snprintf(ans.error, sizeof(ans.error), "already registered (one registration per connection)");
		goto refuse;
	}
	req.name[sizeof(req.name) - 1] = '\0';
	if (req.n_rx < 0 || req.n_rx > SDR_ENGINE_MAX_CHAN || req.n_tx < 0 || req.n_tx > SDR_ENGINE_MAX_CHAN || req.n_rx + req.n_tx == 0
	 || req.dsp_rate <= 0 || req.ring_ms <= 0 || req.ring_ms > SDR_BACKEND_MAX_RING_MS || req.tx_target < 0) {
		snprintf(ans.error, sizeof(ans.error), "request out of range (channels 1..%d each, ring 1..%d ms)", SDR_ENGINE_MAX_CHAN, SDR_BACKEND_MAX_RING_MS);
		goto refuse;
	}
	for (tx = 0; tx < 2; tx++) {
		double room;

		if (outside(b, &req, &b->front[tx], &room) >= 0) {
			p->req = req;
			p->req_waits = 1;
			return;
		}
	}
	program_register(b, p, &req, "");
	return;

refuse:
	LOGP(DSDR, LOGL_NOTICE, "SDR backend: request refused: %s\n", ans.error);
	answer(p->sock, &ans, -1);
}

static void *control_thread(void *arg)
{
	sdr_backend_t *b = arg;
	struct pollfd pfd[MAX_PROGRAMS + 2];
	int idx[MAX_PROGRAMS + 2];

	/* the programs' requests (register, retune): auxiliary, the samples go through the shared
	 * rings, not here */
	sdr_priority_normal();
	for (;;) {
		int n = 0, i;

		pfd[n].fd = b->wake[0];
		pfd[n].events = POLLIN;
		idx[n++] = -1;
		pfd[n].fd = b->listen_sock;
		pfd[n].events = POLLIN;
		idx[n++] = -2;
		for (i = 0; i < MAX_PROGRAMS; i++) {
			if (b->prog[i].sock < 0)
				continue;
			pfd[n].fd = b->prog[i].sock;
			pfd[n].events = POLLIN;
			idx[n++] = i;
		}
		/* air time: woken every tick only while something is watched or a grant's length runs */
		if (poll(pfd, n, b->air_tick ? (int)(AIR_TICK_S * 1000) : -1) < 0) {
			if (errno == EINTR)
				continue;
			break;
		}
		if (pfd[0].revents) {
			char why = WAKE_STOP;

			if (read(b->wake[0], &why, 1) != 1 || why == WAKE_STOP)
				break;
		}
		pthread_mutex_lock(&b->lock);
		if (b->air_tick && mono() - b->air_last >= AIR_TICK_S)
			air_tick(b);
		for (i = 2; i < n; i++)
			if (pfd[i].revents)
				program_request(b, &b->prog[idx[i]]);
		if (pfd[1].revents & POLLIN) {
			int s = accept4(b->listen_sock, NULL, NULL, SOCK_CLOEXEC);

			if (s >= 0) {
				for (i = 0; i < MAX_PROGRAMS; i++)
					if (b->prog[i].sock < 0)
						break;
				if (i == MAX_PROGRAMS) {
					LOGP(DSDR, LOGL_ERROR, "SDR backend: %d programs, no more\n", MAX_PROGRAMS);
					close(s);
				} else {
					b->prog[i].sock = s;
					b->prog[i].pid = peer_pid(s);
				}
			}
		}
		pthread_mutex_unlock(&b->lock);
	}
	return NULL;
}

sdr_backend_t *sdr_backend_start(sdr_engine_t *e, const char *socket_name, double rx_centre, double tx_centre)
{
	sdr_backend_t *b;
	struct sockaddr_un a;
	socklen_t len;
	int i;

	error_text[0] = '\0';
	b = calloc(1, sizeof(*b));
	if (!b) {
		snprintf(error_text, sizeof(error_text), "no memory");
		return NULL;
	}
	pthread_mutex_init(&b->lock, NULL);
	b->e = e;
	b->rx_centre = rx_centre;
	b->tx_centre = tx_centre;
	b->listen_sock = -1;
	b->wake[0] = b->wake[1] = -1;
	for (i = 0; i < MAX_PROGRAMS; i++) {
		b->prog[i].sock = -1;
		b->prog[i].memfd = -1;
	}
	if (sdr_backend_addr(socket_name, &a, &len) < 0) {
		snprintf(error_text, sizeof(error_text), "socket name '%s' empty or too long", socket_name);
		goto fail;
	}
	b->listen_sock = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
	if (b->listen_sock < 0 || bind(b->listen_sock, (struct sockaddr *)&a, len) < 0 || listen(b->listen_sock, 8) < 0) {
		snprintf(error_text, sizeof(error_text), "socket '%s': %s", socket_name, strerror(errno));
		goto fail;
	}
	if (pipe2(b->wake, O_CLOEXEC) < 0) {
		snprintf(error_text, sizeof(error_text), "pipe: %s", strerror(errno));
		goto fail;
	}
	if (pthread_create(&b->thread, NULL, control_thread, b)) {
		snprintf(error_text, sizeof(error_text), "control thread not started");
		goto fail;
	}
	return b;

fail:
	if (b->listen_sock >= 0)
		close(b->listen_sock);
	if (b->wake[0] >= 0) {
		close(b->wake[0]);
		close(b->wake[1]);
	}
	free(b);
	return NULL;
}

void sdr_backend_stop(sdr_backend_t *b)
{
	const char why = WAKE_STOP;
	int i;

	if (!b)
		return;
	if (write(b->wake[1], &why, 1) != 1)
		LOGP(DSDR, LOGL_ERROR, "SDR backend: control thread not woken\n");
	pthread_join(b->thread, NULL);
	for (i = 0; i < MAX_PROGRAMS; i++)
		if (b->prog[i].sock >= 0)
			program_drop(b, &b->prog[i]);
	close(b->listen_sock);
	close(b->wake[0]);
	close(b->wake[1]);
	pthread_mutex_destroy(&b->lock);
	free(b);
}

int sdr_backend_groups(sdr_backend_t *b)
{
	return b->n_groups;
}

int sdr_backend_get_client(sdr_backend_t *b, int slot, sdr_backend_client_t *client)
{
	program_t *p = &b->prog[slot];
	int c, rc = -ENOENT;

	memset(client, 0, sizeof(*client));
	pthread_mutex_lock(&b->lock);
	if (p->group) {
		client->number = p->number;
		memcpy(client->label, p->label, sizeof(client->label));
		client->dsp_rate = p->group->dsp_rate;
		client->n_rx = p->group->n_rx;
		client->n_tx = p->group->n_tx;
		for (c = 0; c < client->n_rx; c++)
			client->rx_freq[c] = b->rx_centre + p->group->rx_offset[c];
		for (c = 0; c < client->n_tx; c++)
			client->tx_freq[c] = b->tx_centre + p->group->tx_offset[c];
		client->rx_dropped = p->group->view->rx_dropped;
		client->tx_missing = p->group->view->tx_missing;
		rc = 0;
	}
	pthread_mutex_unlock(&b->lock);
	return rc;
}

int sdr_backend_get_air(sdr_backend_t *b, int index, sdr_air_msg_t *entry)
{
	int rc;

	pthread_mutex_lock(&b->lock);
	rc = air_entry(b, index, entry) ? 0 : -ENOENT;
	pthread_mutex_unlock(&b->lock);
	return rc;
}

int sdr_backend_force_release(sdr_backend_t *b, double freq, const char *by)
{
	const char why = WAKE_AIR;
	air_freq_t *a;
	int rc = -ENOENT;

	pthread_mutex_lock(&b->lock);
	a = air_find(b, freq, 0);
	if (a && a->holder >= 0) {
		air_end_hold(b, a, SDR_AIR_REVOKED, by);
		air_update(b);
		/* the next grant may have a length, the control thread waits without one */
		if (write(b->wake[1], &why, 1) == 1)
			rc = 0;
		else
			rc = -errno;
	}
	pthread_mutex_unlock(&b->lock);
	return rc;
}
