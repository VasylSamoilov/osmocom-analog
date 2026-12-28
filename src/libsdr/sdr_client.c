/* SDR backend: the program side (register, map the view)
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
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <unistd.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include "sdr_backend.h"

int sdr_backend_addr(const char *name, struct sockaddr_un *a, unsigned int *len)
{
	size_t n = strlen(name);

	memset(a, 0, sizeof(*a));
	a->sun_family = AF_UNIX;
	if (n == 0 || n >= sizeof(a->sun_path))
		return -EINVAL;
	memcpy(a->sun_path, name, n);
	if (name[0] == '@')
		a->sun_path[0] = '\0';
	*len = (unsigned int)(offsetof(struct sockaddr_un, sun_path) + n);
	return 0;
}

int sdr_client_open(sdr_client_t *c, const char *socket_name, const char *name, int dsp_rate,
		    int n_rx, const double *rx_freq, int n_tx, const double *tx_freq,
		    int ring_ms, int tx_target, char *error, int error_len)
{
	sdr_backend_req_t req;
	sdr_backend_ans_t ans;
	struct sockaddr_un a;
	socklen_t len;
	struct msghdr m;
	struct iovec iov = { &ans, sizeof(ans) };
	char cbuf[CMSG_SPACE(sizeof(int))];
	struct cmsghdr *cm;
	struct stat st;
	int fd = -1, i;
	ssize_t n;

	memset(c, 0, sizeof(*c));
	c->sock = -1;
	if (n_rx < 0 || n_rx > SDR_ENGINE_MAX_CHAN || n_tx < 0 || n_tx > SDR_ENGINE_MAX_CHAN) {
		snprintf(error, error_len, "%d RX / %d TX channels, at most %d each", n_rx, n_tx, SDR_ENGINE_MAX_CHAN);
		return -EINVAL;
	}
	if (sdr_backend_addr(socket_name, &a, &len) < 0) {
		snprintf(error, error_len, "socket name '%s' empty or too long", socket_name);
		return -EINVAL;
	}
	c->sock = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
	if (c->sock < 0 || connect(c->sock, (struct sockaddr *)&a, len) < 0) {
		snprintf(error, error_len, "SDR backend '%s': %s", socket_name, strerror(errno));
		goto fail;
	}
	memset(&req, 0, sizeof(req));
	req.magic = SDR_BACKEND_MAGIC;
	req.proto = SDR_BACKEND_PROTO;
	snprintf(req.name, sizeof(req.name), "%s", name);
	req.dsp_rate = dsp_rate;
	req.n_rx = n_rx;
	req.n_tx = n_tx;
	req.ring_ms = ring_ms;
	req.tx_target = tx_target;
	for (i = 0; i < n_rx; i++)
		req.rx_freq[i] = rx_freq[i];
	for (i = 0; i < n_tx; i++)
		req.tx_freq[i] = tx_freq[i];
	if (send(c->sock, &req, sizeof(req), MSG_NOSIGNAL) != sizeof(req)) {
		snprintf(error, error_len, "SDR backend: request not sent: %s", strerror(errno));
		goto fail;
	}
	memset(&m, 0, sizeof(m));
	m.msg_iov = &iov;
	m.msg_iovlen = 1;
	m.msg_control = cbuf;
	m.msg_controllen = sizeof(cbuf);
	n = recvmsg(c->sock, &m, MSG_CMSG_CLOEXEC);
	if (n != sizeof(ans) || ans.magic != SDR_BACKEND_MAGIC || ans.proto != SDR_BACKEND_PROTO) {
		snprintf(error, error_len, "SDR backend: no valid answer (protocol %d)", SDR_BACKEND_PROTO);
		goto fail;
	}
	for (cm = CMSG_FIRSTHDR(&m); cm; cm = CMSG_NXTHDR(&m, cm))
		if (cm->cmsg_level == SOL_SOCKET && cm->cmsg_type == SCM_RIGHTS)
			memcpy(&fd, CMSG_DATA(cm), sizeof(int));
	ans.error[sizeof(ans.error) - 1] = '\0';
	if (!ans.ok) {
		snprintf(error, error_len, "SDR backend refused: %s", ans.error);
		goto fail;
	}
	/* the view: its size from the memory itself, not from the answer only */
	if (fd < 0 || fstat(fd, &st) < 0 || (uint64_t)st.st_size < ans.view_size || ans.view_size < sizeof(sdr_view_t)) {
		snprintf(error, error_len, "SDR backend: no valid shared memory");
		goto fail;
	}
	c->size = ans.view_size;
	c->mem = mmap(NULL, c->size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	close(fd);
	fd = -1;
	if (c->mem == MAP_FAILED) {
		c->mem = NULL;
		snprintf(error, error_len, "SDR backend: shared memory: %s", strerror(errno));
		goto fail;
	}
	if (sdr_port_attach(&c->port, c->mem, c->size) < 0 || c->port.n_rx != n_rx || c->port.n_tx != n_tx) {
		snprintf(error, error_len, "SDR backend: the shared view does not match the request");
		goto fail;
	}
	c->tx_scale = ans.tx_scale;
	c->rx_centre = ans.rx_centre;
	c->tx_centre = ans.tx_centre;
	return 0;

fail:
	if (fd >= 0)
		close(fd);
	sdr_client_close(c);
	return -EIO;
}

void sdr_client_close(sdr_client_t *c)
{
	if (c->mem)
		munmap(c->mem, c->size);
	if (c->sock >= 0)
		close(c->sock);
	memset(c, 0, sizeof(*c));
	c->sock = -1;
}

int sdr_client_alive(sdr_client_t *c)
{
	struct pollfd p = { c->sock, POLLIN, 0 };
	char b;

	if (c->sock < 0)
		return 0;
	if (poll(&p, 1, 0) <= 0)
		return 1;
	/* readable: closed (0), an error, or an air time message (left for sdr_air_recv()) */
	if (p.revents & (POLLHUP | POLLERR))
		return 0;
	return recv(c->sock, &b, 1, MSG_PEEK | MSG_DONTWAIT) != 0;
}

/*
 * front end
 */

/* One message that is there: 1, the answer to a request goes to answer (may be NULL); 0 none; -EPIPE */
static int front_recv(sdr_client_t *c, sdr_front_msg_t *answer)
{
	union {
		sdr_front_msg_t front;
		sdr_air_msg_t air;
	} u;
	ssize_t n = recv(c->sock, &u, sizeof(u), MSG_DONTWAIT);

	if (n < 0)
		return (errno == EAGAIN || errno == EINTR) ? 0 : -EPIPE;
	if (n == 0)
		return -EPIPE;
	if (n != sizeof(u.front) || u.front.magic != SDR_FRONT_MAGIC || u.front.proto != SDR_BACKEND_PROTO)
		return 1;
	u.front.antenna[sizeof(u.front.antenna) - 1] = '\0';
	u.front.antenna_used[sizeof(u.front.antenna_used) - 1] = '\0';
	u.front.antennas[sizeof(u.front.antennas) - 1] = '\0';
	u.front.text[sizeof(u.front.text) - 1] = '\0';
	if (u.front.type == SDR_FRONT_STATE) {
		c->front[!!u.front.tx] = u.front;
		*(u.front.tx ? &c->tx_centre : &c->rx_centre) = u.front.centre;
	} else if (u.front.type == SDR_FRONT_ANSWER && answer)
		*answer = u.front;
	return 1;
}

int sdr_client_front(sdr_client_t *c, int tx, sdr_front_msg_t *state)
{
	int rc;

	while ((rc = front_recv(c, NULL)) > 0)
		;
	*state = c->front[!!tx];
	return rc;
}

/* A request and its answer; 0 or -errno with the reason in why */
static int front_ask(sdr_client_t *c, const sdr_front_msg_t *request, sdr_front_msg_t *answer, int timeout_ms, char *why, size_t len)
{
	sdr_front_msg_t m = *request;
	struct pollfd p = { c->sock, POLLIN, 0 };
	struct timespec t0, t;
	int rc, left;

	m.magic = SDR_FRONT_MAGIC;
	m.proto = SDR_BACKEND_PROTO;
	m.type = SDR_FRONT_SET;
	m.id = ++c->front_id;
	if (send(c->sock, &m, sizeof(m), MSG_NOSIGNAL | MSG_DONTWAIT) != sizeof(m)) {
		rc = -errno;
		snprintf(why, len, "SDR backend: request not sent: %s", strerror(-rc));
		return rc;
	}
	clock_gettime(CLOCK_MONOTONIC, &t0);
	for (;;) {
		clock_gettime(CLOCK_MONOTONIC, &t);
		left = timeout_ms - (int)((t.tv_sec - t0.tv_sec) * 1000 + (t.tv_nsec - t0.tv_nsec) / 1000000);
		if (left <= 0) {
			snprintf(why, len, "no answer of the SDR backend in %d ms, the change may still come", timeout_ms);
			return -ETIMEDOUT;
		}
		if (poll(&p, 1, left) < 0 && errno != EINTR)
			return -errno;
		while ((rc = front_recv(c, answer)) > 0) {
			if (answer->type == SDR_FRONT_ANSWER && answer->id == m.id) {
				snprintf(why, len, "%s", answer->text);
				return answer->rc;
			}
		}
		if (rc < 0) {
			snprintf(why, len, "the SDR backend is gone");
			return rc;
		}
	}
}

int sdr_client_set_front(sdr_client_t *c, const sdr_front_msg_t *request, int timeout_ms, char *why, size_t len)
{
	sdr_front_msg_t answer = { 0 };

	return front_ask(c, request, &answer, timeout_ms, why, len);
}

int sdr_client_tune(sdr_client_t *c, int tx, int channel, double freq, int timeout_ms, char *why, size_t len)
{
	const sdr_front_msg_t request = { .tx = tx, .what = SDR_FRONT_FREQ, .channel = channel, .freq = freq };
	sdr_front_msg_t answer = { 0 };
	int rc = front_ask(c, &request, &answer, timeout_ms, why, len);

	/* the rows before are from the old frequency */
	if (rc == 0 && !tx && answer.row >= 0 && answer.row < c->port.rx.rows)
		__atomic_store_n(&c->port.rx.ctl->out, answer.row, __ATOMIC_RELEASE);
	return rc;
}

/*
 * air time
 */

int sdr_air_connect(const char *socket_name, char *error, int error_len)
{
	struct sockaddr_un a;
	socklen_t len;
	int s;

	if (sdr_backend_addr(socket_name, &a, &len) < 0) {
		snprintf(error, error_len, "socket name '%s' empty or too long", socket_name);
		return -EINVAL;
	}
	s = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
	if (s < 0 || connect(s, (struct sockaddr *)&a, len) < 0) {
		snprintf(error, error_len, "SDR backend '%s': %s", socket_name, strerror(errno));
		if (s >= 0)
			close(s);
		return -EIO;
	}
	return s;
}

int sdr_air_send(int sock, int type, double freq, int ms, const char *name)
{
	sdr_air_msg_t m;

	memset(&m, 0, sizeof(m));
	m.magic = SDR_AIR_MAGIC;
	m.proto = SDR_BACKEND_PROTO;
	m.type = type;
	m.freq = freq;
	m.ms = ms;
	if (name)
		snprintf(m.name, sizeof(m.name), "%s", name);
	if (send(sock, &m, sizeof(m), MSG_NOSIGNAL) != sizeof(m))
		return -errno;
	return 0;
}

int sdr_air_recv(int sock, sdr_air_msg_t *m, int timeout_ms)
{
	struct pollfd p = { sock, POLLIN, 0 };
	ssize_t n;

	for (;;) {
		int rc = poll(&p, 1, timeout_ms);

		if (rc < 0 && errno == EINTR)
			continue;
		if (rc <= 0)
			return rc;
		n = recv(sock, m, sizeof(*m), MSG_DONTWAIT);
		if (n == 0)
			return -EPIPE;
		if (n < 0)
			return (errno == EAGAIN) ? 0 : -errno;
		/* only well formed air time messages; anything else is skipped */
		if (n == sizeof(*m) && m->magic == SDR_AIR_MAGIC && m->proto == SDR_BACKEND_PROTO) {
			m->name[sizeof(m->name) - 1] = '\0';
			m->holder[sizeof(m->holder) - 1] = '\0';
			m->text[sizeof(m->text) - 1] = '\0';
			return 1;
		}
	}
}

const char *sdr_air_type_name(int type)
{
	switch (type) {
	case SDR_AIR_CLAIM: return "claim";
	case SDR_AIR_RELEASE: return "release";
	case SDR_AIR_FORCE: return "force release";
	case SDR_AIR_STATUS: return "status";
	case SDR_AIR_QUEUED: return "queued";
	case SDR_AIR_GRANTED: return "granted";
	case SDR_AIR_RELEASED: return "released";
	case SDR_AIR_ENDED: return "ended";
	case SDR_AIR_REVOKED: return "revoked";
	case SDR_AIR_DONE: return "done";
	case SDR_AIR_REFUSED: return "refused";
	case SDR_AIR_ENTRY: return "entry";
	case SDR_AIR_END: return "end";
	}
	return "?";
}
