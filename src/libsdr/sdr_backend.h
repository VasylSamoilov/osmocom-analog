/* SDR backend: programs register their channels on one SDR engine
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * docs/SDR-BACKEND.md, transport: local only. The backend listens on a Unix
 * socket (SOCK_SEQPACKET; a name starting with '@' is in the abstract
 * namespace). A program connects and sends one request (its channels, DSP
 * rate, ring length); the answer carries the result and, if accepted, a
 * memfd with the group's view (sdr_view_t: rings and counters), sealed
 * against resizing, which both map. The connection is the registration:
 * closed (the program ended or crashed), the backend removes the group.
 */

#ifndef _SDR_BACKEND_H
#define _SDR_BACKEND_H

#include <stdint.h>
#include "sdr_engine.h"

#define SDR_BACKEND_MAGIC	0x4b424453	/* "SDBK" */
#define SDR_BACKEND_PROTO	4		/* 2: air time messages, 3: front end messages, 4: a channel can be tuned */
#define SDR_BACKEND_MAX_RING_MS	2000

/* program -> backend */
typedef struct sdr_backend_req {
	uint32_t	magic, proto;
	char		name[32];
	int32_t		dsp_rate;
	int32_t		n_rx, n_tx;
	int32_t		ring_ms;	/* ring length (ms of DSP samples) */
	int32_t		tx_target;	/* rows the program keeps in the TX ring */
	double		rx_freq[SDR_ENGINE_MAX_CHAN];	/* Hz */
	double		tx_freq[SDR_ENGINE_MAX_CHAN];
} sdr_backend_req_t;

/* backend -> program (with the memfd if ok) */
typedef struct sdr_backend_ans {
	uint32_t	magic, proto;
	int32_t		ok;
	char		error[200];
	uint64_t	view_size;
	double		tx_scale;	/* TX amplitude of every channel */
	double		rx_centre, tx_centre;	/* the SDR's frequencies (Hz) */
} sdr_backend_ans_t;

/*
 * Air time (docs/SDR-BACKEND.md, "Air time"): who may send on a TX frequency,
 * cooperative. The backend mixes and sends everything as before; it only
 * keeps the claims and grants and logs and counts who sends without a grant
 * and who sends at the same time as another. Messages go both ways on the
 * same connection, after the registration or without one (a tool: status,
 * claims, force release). One holder per frequency, the others queued, first
 * come first served. Frequencies within SDR_AIR_TOL_HZ are the same.
 */
#define SDR_AIR_MAGIC		0x52494153	/* "SAIR" */
#define SDR_AIR_TOL_HZ		100.0

enum sdr_air_type {
	/* program -> backend */
	SDR_AIR_CLAIM = 1,	/* freq, ms (0: until released), name if not registered */
	SDR_AIR_RELEASE,	/* freq: the grant or the queued claim given back */
	SDR_AIR_FORCE,		/* freq: the holder's grant taken away (operator) */
	SDR_AIR_STATUS,		/* every frequency known: one ENTRY each, then END */
	/* backend -> program */
	SDR_AIR_QUEUED = 16,	/* freq, position (1 = next), holder */
	SDR_AIR_GRANTED,	/* freq, ms, t (UTC of the grant) */
	SDR_AIR_RELEASED,	/* freq: the release done */
	SDR_AIR_ENDED,		/* freq: a grant's length ran out */
	SDR_AIR_REVOKED,	/* freq: force released, by name */
	SDR_AIR_DONE,		/* freq: a force release done */
	SDR_AIR_REFUSED,	/* text: why */
	SDR_AIR_ENTRY,		/* status of one frequency */
	SDR_AIR_END,		/* end of the status */
};

typedef struct sdr_air_msg {
	uint32_t	magic, proto;
	int32_t		type;
	int32_t		ms;		/* grant length, 0: until released */
	double		freq;		/* Hz */
	double		t;		/* UTC (s) of a grant */
	char		name[32];	/* requester (a tool), or who forced */
	/* status (ENTRY), QUEUED */
	char		holder[32];	/* "" = free */
	int32_t		position, waiting;	/* queue position / length */
	int32_t		tx_programs;	/* registered programs with a TX channel on it */
	int32_t		sending;	/* of them sending now */
	int64_t		grants, ended, forced;
	double		held_s;		/* the holder's grant so far */
	double		unclaimed_s;	/* sent without the grant, all programs */
	double		overlap_s;	/* two or more sending at once */
	char		text[160];	/* REFUSED: the reason; ENTRY: the queue and the senders */
} sdr_air_msg_t;

/*
 * Front end: gain, bandwidth, antenna and ppm of the device, on the connection of a registered
 * program. The backend sends the STATE of each direction after the registration and whenever it
 * has changed. A program may ask for a change (SET); the backend grants it only if no other
 * process has channels on it, and sends an ANSWER, after the new STATE.
 * SDR_FRONT_FREQ asks for another frequency of one channel of the program. Whether that is granted is a
 * setting of the backend. Within the band of the device only this channel moves. Beyond it the device is tuned, if
 * it can be and no other process has channels on it. A registration with channels beyond the band is such a request, too.
 */
#define SDR_FRONT_MAGIC		0x54524653	/* "SFRT" */

enum sdr_front_type {
	SDR_FRONT_SET = 1,	/* program -> backend: id, tx, what, and these values */
	SDR_FRONT_STATE = 16,	/* backend -> program: all but id, what, rc and text */
	SDR_FRONT_ANSWER,	/* backend -> program: id, rc, text */
};

/* bits of what */
#define SDR_FRONT_GAIN		1
#define SDR_FRONT_BANDWIDTH	2
#define SDR_FRONT_ANTENNA	4
#define SDR_FRONT_PPM		8
#define SDR_FRONT_FREQ		16	/* on its own */

typedef struct sdr_front_msg {
	uint32_t	magic, proto;
	int32_t		type;
	int32_t		tx;		/* 0: RX, 1: TX */
	uint32_t	id;		/* of the request, repeated in the answer */
	uint32_t	what;
	int32_t		rc;		/* 0 or -errno, the reason in text */
	int32_t		live;		/* the device can be changed while it runs */
	double		gain, bandwidth, ppm;	/* as set: dB, Hz, ppm */
	double		gain_used, gain_min, gain_max, bandwidth_used;	/* not finite: not known */
	char		antenna[64], antenna_used[64], antennas[256];
	/* SET with SDR_FRONT_FREQ: the channel and its new frequency (Hz); ANSWER for RX: the first row of the
	 * program's ring from there */
	int32_t		channel, row;
	double		freq;
	/* STATE: middle of the band and the part of it for channels (Hz), whether the backend lets the programs tune,
	 * and whether another process has channels, so that the device stays */
	double		centre, usable;
	int32_t		may_tune, shared;
	char		text[200];
} sdr_front_msg_t;

/* the socket address of a name ('@name': abstract namespace) */
struct sockaddr_un;
int sdr_backend_addr(const char *name, struct sockaddr_un *a, unsigned int *len);

/* backend side: a control thread accepts programs for the engine e, whose
 * device threads the caller runs; centre frequencies to make the offsets */
typedef struct sdr_backend sdr_backend_t;
sdr_backend_t *sdr_backend_start(sdr_engine_t *e, const char *socket_name, double rx_centre, double tx_centre);
void sdr_backend_stop(sdr_backend_t *b);
const char *sdr_backend_error(void);
int sdr_backend_groups(sdr_backend_t *b);	/* programs registered */

/* For the operator, from any thread. A program registered at a slot (0 ..
 * SDR_ENGINE_MAX_GROUPS - 1) and a frequency with air time (0 ..
 * SDR_BACKEND_MAX_AIR - 1); 0, or -ENOENT if there is none */
#define SDR_BACKEND_MAX_AIR	64
typedef struct sdr_backend_client {
	unsigned long	number;		/* of the registration: another program at this slot has another */
	char		label[48];	/* name/slot */
	int		dsp_rate, n_rx, n_tx;
	double		rx_freq[SDR_ENGINE_MAX_CHAN], tx_freq[SDR_ENGINE_MAX_CHAN];	/* Hz */
	long		rx_dropped, tx_missing;	/* samples the program did not take / give in time */
} sdr_backend_client_t;
int sdr_backend_get_client(sdr_backend_t *b, int slot, sdr_backend_client_t *client);
int sdr_backend_get_air(sdr_backend_t *b, int index, sdr_air_msg_t *entry);
/* the grant on a frequency taken away; 0, or -ENOENT if nobody holds it */
int sdr_backend_force_release(sdr_backend_t *b, double freq, const char *by);

/* Front end requests, for the thread that may set the device: takes the next one that is granted
 * (the others are answered here) and returns its slot, or -1. The answer has to follow. */
int sdr_backend_take_front(sdr_backend_t *b, sdr_front_msg_t *request);
void sdr_backend_answer_front(sdr_backend_t *b, int slot, const sdr_front_msg_t *request, int rc, const char *text);
/* A request with SDR_FRONT_FREQ that sdr_backend_take_front() has given: done with the state of the direction and move(),
 * which tunes a direction of the device to a centre (Hz), 0 or -errno. 0, or -errno with the reason in why. The answer has to follow. */
int sdr_backend_tune(sdr_backend_t *b, int slot, sdr_front_msg_t *request, const sdr_front_msg_t *state, int (*move)(int tx, double centre), char *why, size_t len);
/* The programs that register with channels outside of the band wait for this, for the thread that may set the device: it
 * is tuned to them as for a request with SDR_FRONT_FREQ, or they are refused. state: of RX and TX, move() as there.
 * The number of programs answered */
int sdr_backend_register(sdr_backend_t *b, const sdr_front_msg_t state[2], int (*move)(int tx, double centre));
/* the state of a direction as it is now, sent to the programs that do not have it yet */
void sdr_backend_front_state(sdr_backend_t *b, const sdr_front_msg_t *state);

/* program side */
typedef struct sdr_client {
	int		sock;
	void		*mem;
	size_t		size;
	sdr_port_t	port;
	double		tx_scale;
	double		rx_centre, tx_centre;
	sdr_front_msg_t	front[2];	/* state of RX, TX */
	uint32_t	front_id;	/* of the last request */
} sdr_client_t;

/* register; returns 0, or < 0 with the reason in error */
int sdr_client_open(sdr_client_t *c, const char *socket_name, const char *name, int dsp_rate,
		    int n_rx, const double *rx_freq, int n_tx, const double *tx_freq,
		    int ring_ms, int tx_target, char *error, int error_len);
void sdr_client_close(sdr_client_t *c);
/* the front end as the backend has told it last (magic 0: not yet), never waits; 0, or -EPIPE: the
 * backend is gone */
int sdr_client_front(sdr_client_t *c, int tx, sdr_front_msg_t *state);
/* ask the backend for a change (tx, what, values) and wait for its answer, at most timeout_ms;
 * 0 or -errno with the reason in why */
int sdr_client_set_front(sdr_client_t *c, const sdr_front_msg_t *request, int timeout_ms, char *why, size_t len);
/* ask for another frequency (Hz) of a channel, as sdr_client_set_front(); then what is read is from there */
int sdr_client_tune(sdr_client_t *c, int tx, int channel, double freq, int timeout_ms, char *why, size_t len);
/* 0 if the backend is gone (the connection closed) */
int sdr_client_alive(sdr_client_t *c);

/* air time, on a registered client's socket (c->sock) or on one of its own
 * (sdr_air_connect(), a tool): send a request; receive a message within
 * timeout_ms (0: only what is there, -1: wait): 1 got one, 0 none, < 0 the
 * connection closed */
int sdr_air_connect(const char *socket_name, char *error, int error_len);
int sdr_air_send(int sock, int type, double freq, int ms, const char *name);
int sdr_air_recv(int sock, sdr_air_msg_t *m, int timeout_ms);
const char *sdr_air_type_name(int type);

#endif /* _SDR_BACKEND_H */
