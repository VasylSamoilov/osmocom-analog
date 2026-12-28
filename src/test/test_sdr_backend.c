/* test of the SDR backend: programs (processes) register channels on one
 * engine over the socket and shared memory; null device, TX looped to RX,
 * in real time */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <errno.h>
#include <unistd.h>
#include <signal.h>
#include <time.h>
#include <pthread.h>
#include <sys/wait.h>
#include "../liblogging/logging.h"
#include "../libsample/sample.h"
#include "../libsdr/sdr_engine.h"
#include "../libsdr/sdr_backend.h"
#include <complex.h>

#define FS	1920000
#define DSP	48000
#define NMAX	8
#define BLOCK	1920	/* 1 ms */

static char sock_name[64];
static int failures;
static int prog_dsp = DSP;	/* the DSP rate of the next program forked */

static void check(int ok, const char *what, double value, const char *unit)
{
	printf("  %-66s %10.3f %-3s %s\n", what, value, unit, ok ? "ok" : "FAILED");
	if (!ok)
		failures++;
}

static double now(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}

/* level (dB) of the tone at f (cycles per sample) in y */
static double level(const double complex *y, int n, double f)
{
	double complex a = 0;
	int i;

	for (i = 0; i < n; i++)
		a += y[i] * cexp(-2 * M_PI * I * f * i);
	return 20 * log10(cabs(a) / n + 1e-300);
}

/*
 * a program: one RX and one TX channel at freq, sends a tone of tone_hz,
 * receives its channel for ms; exit status: 0 ok, 1 failed. mode:
 * 0 normal, 1 sleeps (to be killed), 2 writes a bad ring index once,
 * 3 waits until the backend is gone, 4 asks for a channel outside the band
 */
static int program(const char *name, double freq, double tone_hz, double other_hz, int ms, int mode)
{
	sdr_client_t c;
	char err[256];
	double complex *y = NULL;
	sample_t ti[1][2000], tq[1][2000], ri[1][2000], rq[1][2000];
	sample_t *tip[1] = { ti[0] }, *tqp[1] = { tq[0] }, *rip[1] = { ri[0] }, *rqp[1] = { rq[0] };
	int dsp = prog_dsp, cap = dsp * ms / 1000, n = 0, s, rc, tries, wrote_bad = 0;
	long t = 0;
	double start;

	usleep(200000);	/* the backend starts */
	for (tries = 0; tries < 20; tries++) {
		rc = sdr_client_open(&c, sock_name, name, dsp, 1, &freq, 1, &freq, 200, dsp / 50, err, sizeof(err));
		if (rc == 0 || mode == 4 || !strstr(err, "Connection refused"))
			break;
		usleep(50000);
	}
	if (mode == 4) {
		printf("  [%s] refused as it should: %s\n", name, (rc < 0) ? err : "(accepted!)");
		return (rc < 0) ? 0 : 1;
	}
	if (rc < 0) {
		printf("  [%s] %s\n", name, err);
		return 1;
	}
	if (mode == 3) {
		for (start = now(); now() - start < 5.0; usleep(10000))
			if (!sdr_client_alive(&c)) {
				printf("  [%s] noticed the backend is gone\n", name);
				sdr_client_close(&c);
				return 0;
			}
		printf("  [%s] backend still there after 5 s\n", name);
		return 1;
	}
	y = calloc(cap + 1, sizeof(*y));
	if (!y)
		return 1;
	start = now();
	while (n < cap && now() - start < ms / 1000.0 * 3) {
		int k = sdr_port_tosend(&c.port), got;

		if (k > 2000)
			k = 2000;
		for (s = 0; s < k; s++, t++) {
			double complex z = c.tx_scale * cexp(2 * M_PI * I * tone_hz / dsp * t);

			ti[0][s] = creal(z);
			tq[0][s] = cimag(z);
		}
		sdr_port_write(&c.port, tip, tqp, k);
		if (mode == 2 && n > cap / 4) {
			/* garbage in all four indices, every pass (in and out
			 * of range): the device threads must neither write nor
			 * read outside the rings, nobody else be affected */
			int rows = c.port.view->rows;

			c.port.view->rx_ctl.in = rand() % (4 * rows) - 2 * rows;
			c.port.view->rx_ctl.out = rand() % (4 * rows) - 2 * rows;
			c.port.view->tx_ctl.in = rand() % (4 * rows) - 2 * rows;
			c.port.view->tx_ctl.out = rand() % (4 * rows) - 2 * rows;
			wrote_bad = 1;
		}
		got = sdr_port_read(&c.port, rip, rqp, 2000);
		for (s = 0; s < got && n < cap; s++, n++)
			y[n] = (ri[0][s] + I * rq[0][s]) / c.tx_scale;
		if (mode == 1 && n > cap / 4)
			pause();	/* killed here */
		usleep(2000);
	}
	{
		int skip = n / 2, len = n - skip;
		double own = level(y + skip, len, tone_hz / dsp), other = level(y + skip, len, other_hz / dsp);
		long bad = (long)c.port.view->bad_index, missing = (long)c.port.view->tx_missing, dropped = (long)c.port.view->rx_dropped;
		/* a program that wrote a bad index loses its TX (its writes are
		 * refused too): only the counting is checked */
		int ok = wrote_bad ? (bad > 0) : ((n == cap) && fabs(own) < 0.05 && other < -100.0);

		printf("  [%s] %d rows, own tone %.3f dB, the other's %.1f dB, missing %ld, dropped %ld, bad index %ld: %s\n",
		       name, n, own, other, missing, dropped, bad, ok ? "ok" : "FAILED");
		free(y);
		sdr_client_close(&c);
		return ok ? 0 : 1;
	}
}

/* the device: TX looped to RX, 1 ms blocks in real time */
static volatile int device_run = 1;
static sdr_engine_t engine;

static double block_max;	/* longest block (TX + RX), s */

static void *device(void __attribute__((unused)) *arg)
{
	float *iq = malloc(sizeof(float) * 2 * BLOCK);
	double next = now();

	while (device_run) {
		double t0 = now(), d;

		sdr_engine_tx_produce(&engine, iq, BLOCK);
		sdr_engine_rx_feed(&engine, iq, BLOCK);
		d = now() - t0;
		if (d > block_max)
			block_max = d;
		next += (double)BLOCK / FS;
		while (now() < next)
			usleep(200);
	}
	free(iq);
	return NULL;
}

/*
 * air time
 */

#define AIR_F	100000.0	/* the shared TX frequency (offset from the centre 0) */

/* the next air time message on sock is of this type (within ms) */
static int expect(int sock, int type, int ms, sdr_air_msg_t *m)
{
	sdr_air_msg_t own;

	if (!m)
		m = &own;
	if (sdr_air_recv(sock, m, ms) <= 0) {
		printf("    (expected '%s', got nothing)\n", sdr_air_type_name(type));
		return 0;
	}
	if (m->type != type) {
		printf("    (expected '%s', got '%s' %s)\n", sdr_air_type_name(type), sdr_air_type_name(m->type), m->text);
		return 0;
	}
	return 1;
}

/* the status entry of AIR_F (0: none) */
static int air_entry(int sock, sdr_air_msg_t *e)
{
	sdr_air_msg_t m;
	int found = 0;

	sdr_air_send(sock, SDR_AIR_STATUS, 0.0, 0, "T");
	while (sdr_air_recv(sock, &m, 1000) > 0 && m.type == SDR_AIR_ENTRY)
		if (fabs(m.freq - AIR_F) < 1.0) {
			*e = m;
			found = 1;
		}
	return found;
}

/* the clients send a tone each (on[i]: or silence) for ms, their RX drained;
 * returns the level (dB) of tone[n - 1] (the last client's) received by client 0 over the last half */
static double pump(sdr_client_t **c, int n, const int *on, const double *tone, int dsp, int ms)
{
	static sample_t ti[2000], tq[2000], ri[2000], rq[2000];
	sample_t *tip[1] = { ti }, *tqp[1] = { tq }, *rip[1] = { ri }, *rqp[1] = { rq };
	int cap = dsp * ms / 1000, got0 = 0, i, s;
	double complex *y = calloc(cap + 2000, sizeof(*y));
	static long t[8];
	double start = now(), lv;

	while (now() - start < ms / 1000.0) {
		for (i = 0; i < n; i++) {
			int k = sdr_port_tosend(&c[i]->port), got;

			if (k > 2000)
				k = 2000;
			for (s = 0; s < k; s++, t[i]++) {
				double complex z = on[i] ? c[i]->tx_scale * cexp(2 * M_PI * I * tone[i] / dsp * t[i]) : 0;

				ti[s] = creal(z);
				tq[s] = cimag(z);
			}
			sdr_port_write(&c[i]->port, tip, tqp, k);
			got = sdr_port_read(&c[i]->port, rip, rqp, 2000);
			if (i == 0)
				for (s = 0; s < got && got0 < cap; s++)
					y[got0++] = (ri[s] + I * rq[s]) / c[0]->tx_scale;
		}
		usleep(2000);
	}
	lv = (got0 > 100) ? level(y + got0 / 2, got0 - got0 / 2, tone[n - 1] / dsp) : -999.0;
	free(y);
	return lv;
}

static void air_tests(void)
{
	sdr_client_t ca, cb, *cs[2] = { &ca, &cb };
	sdr_air_msg_t m, e;
	char err[256];
	double f = AIR_F, t0, lv;
	double tones[2] = { 1000.0, -2000.0 };
	int on_both[2] = { 1, 1 }, on_b[2] = { 0, 1 };
	int ts, ok;

	printf("Air time: two programs with TX on %.0f kHz, a tool:\n", AIR_F / 1e3);
	if (sdr_client_open(&ca, sock_name, "A", DSP, 1, &f, 1, &f, 200, DSP / 50, err, sizeof(err)) < 0
	 || sdr_client_open(&cb, sock_name, "B", DSP, 1, &f, 1, &f, 200, DSP / 50, err, sizeof(err)) < 0
	 || (ts = sdr_air_connect(sock_name, err, sizeof(err))) < 0) {
		printf("  %s\n", err);
		failures++;
		return;
	}
	/* claims, queue, release, force release */
	sdr_air_send(ca.sock, SDR_AIR_CLAIM, AIR_F, 0, NULL);
	check(expect(ca.sock, SDR_AIR_GRANTED, 1000, &m) && m.ms == 0, "A claims a free frequency: granted until released", 0, "");
	sdr_air_send(cb.sock, SDR_AIR_CLAIM, AIR_F + 50.0, 0, NULL);
	ok = expect(cb.sock, SDR_AIR_QUEUED, 1000, &m);
	check(ok && m.position == 1 && !strncmp(m.holder, "A/", 2), "B claims it (50 Hz off: the same): queued, position 1, holder A", m.position, "");
	sdr_air_send(ca.sock, SDR_AIR_CLAIM, AIR_F, 0, NULL);
	check(expect(ca.sock, SDR_AIR_REFUSED, 1000, NULL), "A claims again: refused", 0, "");
	ok = air_entry(ts, &e);
	check(ok && !strncmp(e.holder, "A/", 2) && e.waiting == 1 && e.tx_programs == 2, "status: holder A, 1 waiting, 2 programs with TX on it",
	      e.tx_programs, "");
	sdr_air_send(ca.sock, SDR_AIR_RELEASE, AIR_F, 0, NULL);
	check(expect(ca.sock, SDR_AIR_RELEASED, 1000, NULL), "A releases: released", 0, "");
	check(expect(cb.sock, SDR_AIR_GRANTED, 1000, NULL), "B: granted next", 0, "");
	sdr_air_send(ts, SDR_AIR_FORCE, AIR_F, 0, "T");
	check(expect(ts, SDR_AIR_DONE, 1000, NULL), "the tool force releases: done", 0, "");
	ok = expect(cb.sock, SDR_AIR_REVOKED, 1000, &m);
	check(ok && !strncmp(m.name, "T/", 2), "B: revoked, by the tool", 0, "");
	sdr_air_send(ts, SDR_AIR_FORCE, AIR_F, 0, "T");
	check(expect(ts, SDR_AIR_REFUSED, 1000, NULL), "force release of a free frequency: refused", 0, "");
	sdr_air_send(ts, SDR_AIR_RELEASE, AIR_F, 0, "T");
	check(expect(ts, SDR_AIR_REFUSED, 1000, NULL), "release of what is not held: refused", 0, "");
	sdr_air_send(ca.sock, SDR_AIR_CLAIM, AIR_F, 150, NULL);
	t0 = now();
	ok = expect(ca.sock, SDR_AIR_GRANTED, 1000, &m) && m.ms == 150;
	ok = ok && expect(ca.sock, SDR_AIR_ENDED, 1000, NULL);
	check(ok && now() - t0 >= 0.150 && now() - t0 < 0.200, "A claims 150 ms: granted, ran out after (s)", now() - t0, "s");

	/* taking turns as they should: A sends, its ring drains, releases; B is granted and sends;
	 * nothing may be counted or logged as sending without the grant or at once */
	{
		double u0, o0;

		air_entry(ts, &e);
		u0 = e.unclaimed_s;
		o0 = e.overlap_s;
		sdr_air_send(ca.sock, SDR_AIR_CLAIM, AIR_F, 0, NULL);
		ok = expect(ca.sock, SDR_AIR_GRANTED, 1000, NULL);
		sdr_air_send(cb.sock, SDR_AIR_CLAIM, AIR_F, 0, NULL);
		ok = ok && expect(cb.sock, SDR_AIR_QUEUED, 1000, NULL);
		pump(cs, 2, (int [2]){ 1, 0 }, tones, DSP, 300);
		pump(cs, 2, (int [2]){ 0, 0 }, tones, DSP, 50);	/* the ring (20 ms) drained, then at once the release */
		sdr_air_send(ca.sock, SDR_AIR_RELEASE, AIR_F, 0, NULL);
		ok = ok && expect(ca.sock, SDR_AIR_RELEASED, 1000, NULL) && expect(cb.sock, SDR_AIR_GRANTED, 1000, NULL);
		pump(cs, 2, (int [2]){ 0, 1 }, tones, DSP, 300);
		pump(cs, 2, (int [2]){ 0, 0 }, tones, DSP, 200);
		sdr_air_send(cb.sock, SDR_AIR_RELEASE, AIR_F, 0, NULL);
		ok = ok && expect(cb.sock, SDR_AIR_RELEASED, 1000, NULL);
		air_entry(ts, &e);
		check(ok && e.unclaimed_s == u0 && e.overlap_s == o0, "A then B, each in its grant: nothing counted (s)", e.unclaimed_s - u0, "s");
	}

	/* log only: A holds, both send; the mixer sends both */
	sdr_air_send(ca.sock, SDR_AIR_CLAIM, AIR_F, 0, NULL);
	expect(ca.sock, SDR_AIR_GRANTED, 1000, NULL);
	pump(cs, 2, on_b, tones, DSP, 300);	/* rings filled */
	lv = pump(cs, 2, on_both, tones, DSP, 600);	/* A listens for B's tone */
	air_entry(ts, &e);
	check(e.sending == 2, "both send while A holds: 2 sending", e.sending, "");
	check(e.unclaimed_s > 0.4 && e.unclaimed_s < 0.95, "sent without the grant (B, s), counted", e.unclaimed_s, "s");
	check(e.overlap_s > 0.4 && e.overlap_s < 0.95, "sent at once (s), counted", e.overlap_s, "s");
	check(fabs(lv) < 0.1, "B's tone (no grant) received by A in full: nothing muted (dB)", lv, "dB");
	pump(cs, 2, (int [2]){ 0, 0 }, tones, DSP, 400);
	air_entry(ts, &e);
	check(e.sending == 0, "both silent: 0 sending", e.sending, "");

	/* the holder goes: the next queued gets it */
	sdr_air_send(cb.sock, SDR_AIR_CLAIM, AIR_F, 0, NULL);
	expect(cb.sock, SDR_AIR_QUEUED, 1000, NULL);
	sdr_client_close(&ca);
	check(expect(cb.sock, SDR_AIR_GRANTED, 1000, NULL), "A (holder) leaves: B granted", 0, "");
	sdr_air_send(cb.sock, SDR_AIR_RELEASE, AIR_F, 0, NULL);
	expect(cb.sock, SDR_AIR_RELEASED, 1000, NULL);
	/* B alone, nothing claimed: not watched, nothing counted */
	air_entry(ts, &e);
	{
		double before = e.unclaimed_s;
		int i, watched = 0;

		pump(&cs[1], 1, (int [1]){ 1 }, tones, DSP, 300);
		air_entry(ts, &e);
		for (i = 0; i < SDR_ENGINE_MAX_GROUPS; i++)
			if (engine.groups[i] && engine.groups[i]->n_tx && engine.groups[i]->tx_watch[0])
				watched++;
		check(watched == 0 && e.unclaimed_s == before && e.sending == 0, "B alone, no claim: not watched, nothing counted", watched, "");
	}
	sdr_client_close(&cb);
	close(ts);
}

/* what the backend's own control socket shows and does */
static void operator_tests(sdr_backend_t *b)
{
	sdr_backend_client_t client;
	sdr_client_t c;
	sdr_air_msg_t m;
	char err[256];
	double f = AIR_F, other = 2.0 * AIR_F;
	unsigned long first = 0;
	int t1, t2, i, n, ok = 0;

	printf("The operator:\n");
	for (i = 0; i < 300 && sdr_backend_groups(b); i++)
		usleep(10000);
	if (sdr_client_open(&c, sock_name, "A", DSP, 0, NULL, 1, &f, 200, DSP / 50, err, sizeof(err)) < 0
	 || (t1 = sdr_air_connect(sock_name, err, sizeof(err))) < 0 || (t2 = sdr_air_connect(sock_name, err, sizeof(err))) < 0) {
		printf("  %s\n", err);
		failures++;
		return;
	}
	for (i = n = 0; i < SDR_ENGINE_MAX_GROUPS; i++) {
		if (sdr_backend_get_client(b, i, &client) == 0) {
			first = client.number;
			ok = !strncmp(client.label, "A/", 2) && client.dsp_rate == DSP && !client.n_rx && client.n_tx == 1 && client.tx_freq[0] == f;
			n++;
		}
	}
	check(n == 1 && ok, "one program, with its rate and frequency", n, "");
	check(sdr_backend_force_release(b, f, "O") < 0, "force release of a free frequency: refused", 0, "");
	/* a frequency without a program: the control thread waits without a time limit */
	sdr_air_send(t1, SDR_AIR_CLAIM, other, 0, "T1");
	ok = expect(t1, SDR_AIR_GRANTED, 1000, NULL);
	sdr_air_send(t2, SDR_AIR_CLAIM, other, 100, "T2");
	ok = ok && expect(t2, SDR_AIR_QUEUED, 1000, NULL);
	for (i = n = 0; i < SDR_BACKEND_MAX_AIR; i++) {
		if (sdr_backend_get_air(b, i, &m) == 0 && m.freq == other && !strncmp(m.holder, "T1/", 3) && m.waiting == 1)
			n++;
	}
	check(ok && n == 1, "a frequency with its holder and one waiting", n, "");
	ok = sdr_backend_force_release(b, other, "O") == 0;
	check(ok && expect(t1, SDR_AIR_REVOKED, 1000, &m) && !strcmp(m.name, "O"), "force released: the holder is told by whom", 0, "");
	check(expect(t2, SDR_AIR_GRANTED, 1000, NULL) && expect(t2, SDR_AIR_ENDED, 300, NULL), "the next one gets its 100 ms, and they run out", 0, "");
	sdr_client_close(&c);
	for (i = 0; i < 300 && sdr_backend_groups(b); i++)
		usleep(10000);
	if (sdr_client_open(&c, sock_name, "A", DSP, 0, NULL, 1, &f, 200, DSP / 50, err, sizeof(err)) == 0) {
		for (i = n = 0; i < SDR_ENGINE_MAX_GROUPS; i++)
			n += sdr_backend_get_client(b, i, &client) == 0 && client.number > first;
		check(n == 1, "registered again: another number", n, "");
		sdr_client_close(&c);
	}
	close(t1);
	close(t2);
}

/* the thread that may set the device: here it has a gain up to 50 dB */
static sdr_front_msg_t front_now;
static volatile int front_run;
static int front_sets;

static double moved_to;	/* where the device was tuned */
static int moved_tx;	/* and which direction */

static int fake_move(int tx, double centre)
{
	moved_tx = tx;
	moved_to = front_now.centre = centre;
	return 0;
}

static void *front_loop(void *arg)
{
	char why[200];
	sdr_backend_t *b = arg;
	sdr_front_msg_t request;
	int slot, rc;

	while (front_run) {
		sdr_front_msg_t state[2] = { front_now, front_now };

		sdr_backend_front_state(b, &front_now);
		state[1].tx = 1;
		state[1].centre = 0.0;
		sdr_backend_front_state(b, &state[1]);
		sdr_backend_register(b, state, fake_move);
		while ((slot = sdr_backend_take_front(b, &request)) >= 0) {
			if (request.what == SDR_FRONT_FREQ) {
				why[0] = '\0';
				rc = sdr_backend_tune(b, slot, &request, &front_now, fake_move, why, sizeof(why));
				sdr_backend_front_state(b, &front_now);
				sdr_backend_answer_front(b, slot, &request, rc, why);
				continue;
			}
			rc = (request.what == SDR_FRONT_GAIN && request.gain <= 50.0) ? 0 : -ERANGE;
			if (rc == 0) {
				front_now.gain = request.gain;
				front_sets++;
			}
			sdr_backend_front_state(b, &front_now);
			sdr_backend_answer_front(b, slot, &request, rc, rc ? "0 to 50 dB" : "");
		}
		usleep(5000);
	}
	return NULL;
}

static void front_start(sdr_backend_t *b, pthread_t *tid)
{
	memset(&front_now, 0, sizeof(front_now));
	front_now.magic = SDR_FRONT_MAGIC;
	front_now.proto = SDR_BACKEND_PROTO;
	front_now.type = SDR_FRONT_STATE;
	front_now.gain = 10.0;
	front_now.live = 1;
	front_now.usable = 0.8 * FS;
	front_now.may_tune = 1;
	front_sets = 0;
	front_run = 1;
	pthread_create(tid, NULL, front_loop, b);
}

static void front_stop(pthread_t tid)
{
	front_run = 0;
	pthread_join(tid, NULL);
}

/* the front end: two registrations of one process, the only one on the backend */
static void front_tests(sdr_backend_t *b)
{
	sdr_front_msg_t m = { .what = SDR_FRONT_GAIN, .gain = 20.0 }, state;
	sdr_client_t c1, c2;
	char err[256], why[200];
	double f = AIR_F;
	pthread_t tid;
	int rc;

	printf("Front end requests of a program:\n");
	if (sdr_client_open(&c1, sock_name, "A", DSP, 0, NULL, 1, &f, 200, DSP / 50, err, sizeof(err)) < 0
	 || sdr_client_open(&c2, sock_name, "A", DSP, 0, NULL, 1, &f, 200, DSP / 50, err, sizeof(err)) < 0) {
		printf("  %s\n", err);
		failures++;
		return;
	}
	check(sdr_client_front(&c1, 0, &state) == 0 && !state.magic, "nothing known before the backend has told it", 0, "");
	rc = sdr_client_set_front(&c1, &m, 100, why, sizeof(why));
	check(rc == -ETIMEDOUT, "a backend that does not answer: an error in time", rc, "");
	front_start(b, &tid);
	usleep(100000);
	check(sdr_client_front(&c1, 0, &state) == 0 && state.gain == 20.0 && front_sets == 1, "that request is done later, the state tells it", 0, "");
	m.gain = 30.0;
	rc = sdr_client_set_front(&c1, &m, 1000, why, sizeof(why));
	check(rc == 0 && sdr_client_front(&c1, 0, &state) == 0 && state.gain == 30.0, "the only process: granted, the new state is there", 0, "");
	usleep(20000);
	check(sdr_client_front(&c2, 0, &state) == 0 && state.gain == 30.0, "its other registration is told, too", 0, "");
	m.gain = 60.0;
	rc = sdr_client_set_front(&c2, &m, 1000, why, sizeof(why));
	check(rc == -ERANGE && !strcmp(why, "0 to 50 dB"), "refused by the device: the reason comes back", rc, "");
	front_stop(tid);
	sdr_client_close(&c1);
	sdr_client_close(&c2);
}

/* a receive channel gets another frequency: A receives its own carrier, then the one of B */
static void tune_tests(sdr_backend_t *b, int dsp)
{
	const double own = 0.6 * dsp, other = -200000.0, tone[2] = { 1000.0, 3000.0 };
	const int on[2] = { 1, 1 }, only_a[2] = { 1, 0 };
	static sample_t ri[4000], rq[4000];
	sample_t *rip[1] = { ri }, *rqp[1] = { rq };
	sdr_client_t a, c, *both[2] = { &a, &c };
	sdr_backend_client_t seen;
	char err[256], why[200] = "";
	pthread_t tid;
	double lv, t0;
	int rc, n, s, i;

	printf("A receive channel is tuned (DSP %d, %s):\n", dsp, (dsp > DSP) ? "per-channel chain" : "filter bank");
	if (sdr_client_open(&a, sock_name, "A", dsp, 1, &own, 1, &own, 200, dsp / 20, err, sizeof(err)) < 0
	 || sdr_client_open(&c, sock_name, "B", dsp, 0, NULL, 1, &other, 200, dsp / 20, err, sizeof(err)) < 0) {
		printf("  %s\n", err);
		failures++;
		return;
	}
	front_start(b, &tid);
	front_now.live = 0;
	lv = pump(both, 2, on, tone, dsp, 300);
	check(lv < -80.0, "before: nothing of B", lv, "dB");
	/* B is silent: what is received then can only be from before */
	pump(both, 2, only_a, tone, dsp, 200);
	usleep(20000);
	t0 = now();
	rc = sdr_client_tune(&a, 0, 0, other, 1000, why, sizeof(why));
	check(rc == 0, "tuned to the frequency of B", 1000.0 * (now() - t0), "ms");
	usleep(10000);
	n = sdr_port_read(&a.port, rip, rqp, 4000);
	/* the filters begin with the first 0.5 ms */
	for (s = dsp / 2000, lv = 0.0; s < n; s++)
		lv = fmax(lv, hypot(ri[s], rq[s]) / a.tx_scale);
	lv = 20.0 * log10(lv + 1e-15);
	check(n > dsp / 200 && lv < -80.0, "the strongest sample that is read then: nothing from before", lv, "dB");
	lv = pump(both, 2, on, tone, dsp, 300);
	check(fabs(lv) < 0.05, "B is received", lv, "dB");
	rc = sdr_client_tune(&a, 0, 0, 5e6, 1000, why, sizeof(why));
	check(rc == -ERANGE && strstr(why, "outside"), "outside of the band of a device that stays: refused", rc, "");
	rc = sdr_client_tune(&a, 0, 1, own, 1000, why, sizeof(why));
	check(rc == -EINVAL, "a channel that it does not have: refused", rc, "");
	front_now.may_tune = 0;
	rc = sdr_client_tune(&a, 0, 0, own, 1000, why, sizeof(why));
	check(rc == -EPERM, "the backend does not let programs tune: refused", rc, "");
	lv = pump(both, 2, on, tone, dsp, 300);
	check(fabs(lv) < 0.05, "after the refusals B is still received", lv, "dB");
	front_now.may_tune = front_now.live = 1;
	rc = sdr_client_tune(&a, 0, 0, 5e6, 1000, why, sizeof(why));
	for (i = 0; i < 2; i++)
		if (sdr_backend_get_client(b, i, &seen) == 0 && seen.n_rx)
			break;
	check(rc == 0 && moved_to < 5e6 && moved_to > 5e6 - 0.4 * FS && a.rx_centre == moved_to && seen.rx_freq[0] == 5e6,
	      "the only process: the device is tuned, beside the channel", moved_to / 1e6, "MHz");
	rc = sdr_client_tune(&a, 0, 0, own, 1000, why, sizeof(why));
	check(rc == 0 && fabs(moved_to) < 1.0, "and back", moved_to / 1e6, "MHz");
	front_stop(tid);
	sdr_client_close(&a);
	sdr_client_close(&c);
}

/* seconds in which two programs were seen sending at once on freq */
static double overlap_on(sdr_backend_t *b, double freq)
{
	sdr_air_msg_t m;
	int i;

	for (i = 0; i < SDR_BACKEND_MAX_AIR; i++)
		if (sdr_backend_get_air(b, i, &m) == 0 && fabs(m.freq - freq) < 1.0)
			return m.overlap_s;
	return 0.0;
}

/* a transmit channel gets another frequency: B sends beside A, then where A receives */
static void tune_tx_tests(sdr_backend_t *b, int dsp)
{
	const double own = 0.6 * dsp, other = 300000.0, tone[2] = { 1000.0, 3000.0 };
	const int on[2] = { 1, 1 };
	sdr_client_t a, c, *both[2] = { &a, &c };
	sdr_backend_client_t seen;
	char err[256], why[200] = "";
	pthread_t tid;
	double lv, t0, counted;
	int rc, i, tool;

	printf("A transmit channel is tuned (DSP %d, %s):\n", dsp, (dsp > DSP) ? "per-channel chain" : "filter bank");
	if (sdr_client_open(&a, sock_name, "A", dsp, 1, &own, 1, &own, 200, dsp / 20, err, sizeof(err)) < 0
	 || sdr_client_open(&c, sock_name, "B", dsp, 0, NULL, 1, &other, 200, dsp / 20, err, sizeof(err)) < 0) {
		printf("  %s\n", err);
		failures++;
		return;
	}
	sdr_air_send(c.sock, SDR_AIR_CLAIM, other, 0, NULL);
	check(expect(c.sock, SDR_AIR_GRANTED, 1000, NULL), "B has the air time of its frequency", 0, "");
	tool = sdr_air_connect(sock_name, err, sizeof(err));
	sdr_air_send(tool, SDR_AIR_CLAIM, other, 100, "T");
	check(expect(tool, SDR_AIR_QUEUED, 1000, NULL), "a tool waits for 100 ms of it", 0, "");
	front_start(b, &tid);
	front_now.live = 0;
	lv = pump(both, 2, on, tone, dsp, 300);
	check(lv < -80.0, "before: A receives nothing of B", lv, "dB");
	front_now.may_tune = 0;
	rc = sdr_client_tune(&c, 1, 0, own, 1000, why, sizeof(why));
	check(rc == -EPERM, "the backend does not let programs tune: refused", rc, "");
	front_now.may_tune = 1;
	rc = sdr_client_tune(&c, 1, 0, 5e6, 1000, why, sizeof(why));
	check(rc == -ERANGE && strstr(why, "outside"), "outside of the band of a device that stays: refused", rc, "");
	rc = sdr_client_tune(&c, 1, 1, own, 1000, why, sizeof(why));
	check(rc == -EINVAL, "a channel that it does not have: refused", rc, "");
	lv = pump(both, 2, on, tone, dsp, 300);
	check(lv < -80.0, "after the refusals A still receives nothing of B", lv, "dB");
	t0 = now();
	rc = sdr_client_tune(&c, 1, 0, own, 1000, why, sizeof(why));
	check(rc == 0, "B tuned to the frequency of A", 1000.0 * (now() - t0), "ms");
	lv = pump(both, 2, on, tone, dsp, 300);
	check(fabs(lv) < 0.05, "A receives B", lv, "dB");
	check(expect(tool, SDR_AIR_GRANTED, 100, NULL) && expect(tool, SDR_AIR_ENDED, 100, NULL), "the tool got its 100 ms when B left, and they ran out", 0, "");
	close(tool);
	rc = sdr_client_tune(&c, 1, 0, other, 1000, why, sizeof(why));
	lv = pump(both, 2, on, tone, dsp, 300);
	check(rc == 0 && lv < -80.0, "B tuned back: nothing of B again", lv, "dB");
	/* no frequency has air time now, the control thread waits without a time limit */
	counted = overlap_on(b, own);
	rc = sdr_client_tune(&c, 1, 0, own, 1000, why, sizeof(why));
	pump(both, 2, on, tone, dsp, 300);
	lv = overlap_on(b, own) - counted;
	check(rc == 0 && lv > 0.2 && lv < 0.35, "both send on one frequency for 0.3 s, counted", lv, "s");
	sdr_client_tune(&c, 1, 0, other, 1000, why, sizeof(why));
	sdr_client_close(&a);
	for (i = 0; i < 300 && sdr_backend_groups(b) > 1; i++)
		usleep(10000);
	front_now.live = 1;
	moved_tx = 0;
	rc = sdr_client_tune(&c, 1, 0, 5e6, 1000, why, sizeof(why));
	for (i = 0; i < SDR_ENGINE_MAX_GROUPS; i++)
		if (sdr_backend_get_client(b, i, &seen) == 0)
			break;
	check(rc == 0 && moved_tx && moved_to < 5e6 && moved_to > 5e6 - 0.4 * FS && i < SDR_ENGINE_MAX_GROUPS && seen.tx_freq[0] == 5e6,
	      "the only process: the transmitter is tuned, beside the channel", moved_to / 1e6, "MHz");
	rc = sdr_client_tune(&c, 1, 0, own, 1000, why, sizeof(why));
	check(rc == 0 && fabs(moved_to) < 1.0, "and back", moved_to / 1e6, "MHz");
	front_stop(tid);
	sdr_client_close(&c);
}

/* a program comes with channels beyond the band of the device */
static void register_tests(sdr_backend_t *b)
{
	const double near = 100000.0, far = 5e6, wide[2] = { 5e6, 7e6 }, three[3] = { 9e6, 9.1e6, 9.2e6 };
	sdr_backend_client_t seen;
	sdr_client_t a, c;
	char err[256] = "";
	pthread_t tid;
	int rc, i;

	printf("A program registers beyond the band:\n");
	front_start(b, &tid);
	usleep(50000);
	front_now.may_tune = 0;
	rc = sdr_client_open(&a, sock_name, "A", DSP, 1, &far, 0, NULL, 200, 0, err, sizeof(err));
	check(rc < 0 && strstr(err, "client.tune"), "the backend does not let programs tune: refused, the reason comes back", rc, "");
	front_now.may_tune = 1;
	front_now.live = 0;
	rc = sdr_client_open(&a, sock_name, "A", DSP, 1, &far, 0, NULL, 200, 0, err, sizeof(err));
	check(rc < 0 && strstr(err, "outside"), "a device that stays: refused", rc, "");
	front_now.live = 1;
	rc = sdr_client_open(&a, sock_name, "A", DSP, 2, wide, 0, NULL, 200, 0, err, sizeof(err));
	check(rc < 0 && strstr(err, "apart") && moved_to != 6e6, "two channels wider than the band: refused", rc, "");
	moved_to = 0.0;
	rc = sdr_client_open(&a, sock_name, "A", DSP, 1, &near, 0, NULL, 200, 0, err, sizeof(err));
	check(rc == 0 && moved_to == 0.0, "within the band: the device stays", rc, "");
	moved_tx = 0;
	rc = sdr_client_open(&c, sock_name, "A", DSP, 0, NULL, 1, &far, 200, DSP / 50, err, sizeof(err));
	check(rc == 0 && moved_tx && c.tx_centre == moved_to && fabs(far - moved_to) < 0.4 * FS, "a transmit channel beyond it: the transmitter is tuned", moved_to / 1e6, "MHz");
	sdr_client_close(&c);
	sdr_client_close(&a);
	for (i = 0; i < 300 && sdr_backend_groups(b); i++)
		usleep(10000);
	rc = sdr_client_open(&a, sock_name, "A", DSP, 1, &far, 0, NULL, 200, 0, err, sizeof(err));
	for (i = 0; i < SDR_ENGINE_MAX_GROUPS; i++)
		if (sdr_backend_get_client(b, i, &seen) == 0)
			break;
	check(rc == 0 && !moved_tx && a.rx_centre == moved_to && i < SDR_ENGINE_MAX_GROUPS && seen.rx_freq[0] == far, "a receive channel beyond it: the receiver is tuned",
	      moved_to / 1e6, "MHz");
	sdr_client_close(&a);
	for (i = 0; i < 300 && sdr_backend_groups(b); i++)
		usleep(10000);
	rc = sdr_client_open(&a, sock_name, "A", DSP, 3, three, 0, NULL, 200, 0, err, sizeof(err));
	/* a channel uses 0.4 of its rate on each side */
	check(rc == 0 && fabs(moved_to - three[1]) >= 1.49 * 0.4 * DSP && fabs(moved_to - three[1]) < 0.4 * FS, "three channels: the middle of the band is not on the second one",
	      (moved_to - three[1]) / 1e3, "kHz");
	sdr_client_close(&a);
	front_stop(tid);
}

/* another process has channels, too */
static void front_shared(sdr_backend_t *b)
{
	sdr_front_msg_t m = { .what = SDR_FRONT_GAIN, .gain = 20.0 };
	char err[256], why[200] = "";
	double f = AIR_F;
	sdr_client_t c;
	pthread_t tid;
	int rc = 0;

	front_start(b, &tid);
	if (sdr_client_open(&c, sock_name, "A", DSP, 0, NULL, 1, &f, 200, DSP / 50, err, sizeof(err)) == 0) {
		rc = sdr_client_set_front(&c, &m, 1000, why, sizeof(why));
		sdr_client_close(&c);
	}
	check(rc == -EBUSY && strstr(why, "G/") && !front_sets, "a front end request while G is there: refused, G is named", rc, "");
	rc = 0;
	why[0] = '\0';
	if (sdr_client_open(&c, sock_name, "A", DSP, 1, &f, 0, NULL, 200, 0, err, sizeof(err)) == 0) {
		moved_to = 0.0;
		rc = sdr_client_tune(&c, 0, 0, 5e6, 1000, why, sizeof(why));
		check(rc == -EBUSY && strstr(why, "G/") && moved_to == 0.0, "beyond the band while G is there: refused, G is named", rc, "");
		rc = sdr_client_tune(&c, 0, 0, -f, 1000, why, sizeof(why));
		check(rc == 0, "within the band: granted", rc, "");
		sdr_client_close(&c);
	}
	f = 5e6;
	rc = sdr_client_open(&c, sock_name, "A", DSP, 1, &f, 0, NULL, 200, 0, err, sizeof(err));
	check(rc < 0 && strstr(err, "G/") && moved_to == 0.0, "a program registers beyond the band while G is there: refused, G is named", rc, "");
	front_stop(tid);
}

/* the check is read only: the same samples out with channels watched or not */
static void air_identical(void)
{
	sdr_engine_t e1, e2;
	sdr_group_t *g1, *g2;
	double off[2] = { -200000.0, 300000.0 };
	sample_t ti[2][4000], tq[2][4000];
	sample_t *tip[2] = { ti[0], ti[1] }, *tqp[2] = { tq[0], tq[1] };
	float *o1 = malloc(sizeof(float) * 2 * BLOCK), *o2 = malloc(sizeof(float) * 2 * BLOCK);
	int blk, s, k, same = 1, loud = 0, seen = 0, quiet = 0;
	long t = 0;

	printf("Air time check is read only:\n");
	if (sdr_engine_init(&e1, 0, FS, DSP, NMAX, BLOCK) < 0 || sdr_engine_init(&e2, 0, FS, DSP, NMAX, BLOCK) < 0) {
		printf("  %s\n", sdr_engine_error());
		failures++;
		return;
	}
	g1 = sdr_engine_group_add(&e1, DSP, 0, NULL, 2, off, 200, DSP / 50);
	g2 = sdr_engine_group_add(&e2, DSP, 0, NULL, 2, off, 200, DSP / 50);
	g2->tx_watch[0] = g2->tx_watch[1] = 1;
	for (blk = 0; blk < 200; blk++) {
		int n = sdr_engine_group_tosend(g1);

		if (n > 4000)
			n = 4000;
		for (s = 0; s < n; s++, t++)
			for (k = 0; k < 2; k++) {
				/* a burst with silence between: the check sees both */
				double a = ((t / 4800) % 2) ? 0.0 : 0.1;

				ti[k][s] = a * cos(2 * M_PI * (700.0 + 500 * k) / DSP * t);
				tq[k][s] = a * sin(2 * M_PI * (700.0 + 500 * k) / DSP * t);
			}
		sdr_engine_group_write(g1, tip, tqp, n);
		sdr_engine_group_write(g2, tip, tqp, n);
		sdr_engine_tx_produce(&e1, o1, BLOCK);
		sdr_engine_tx_produce(&e2, o2, BLOCK);
		if (memcmp(o1, o2, sizeof(float) * 2 * BLOCK))
			same = 0;
		for (s = 0; s < 2 * BLOCK; s++)
			if (o1[s] != 0.0f) {
				loud++;
				break;
			}
		if (g2->tx_seen[0])
			seen++;
		else
			quiet++;
		g2->tx_seen[0] = g2->tx_seen[1] = 0;
	}
	check(same && loud > 50, "200 blocks, two channels watched vs not: bit identical (blocks not silent)", loud, "");
	check(seen > 50 && quiet > 50, "the check saw the bursts and the silences (blocks seen)", seen, "");
	sdr_engine_exit(&e1);
	sdr_engine_exit(&e2);
	free(o1);
	free(o2);
}

static pid_t spawn(const char *name, double freq, double tone, double other, int ms, int mode)
{
	pid_t p = fork();

	if (p == 0) {
		int rc = program(name, freq, tone, other, ms, mode);

		fflush(stdout);
		_exit(rc);
	}
	return p;
}

static int status_of(pid_t p)
{
	int st = 0;

	waitpid(p, &st, 0);
	return WIFEXITED(st) ? WEXITSTATUS(st) : -1;
}

int main(void)
{
	sdr_backend_t *b;
	pthread_t tid;
	pid_t pa, pb, pk, pbad, pref, phalf, pgone;
	int i;

	/* nothing buffered when the programs fork */
	setvbuf(stdout, NULL, _IONBF, 0);
	logging_init();
	printf("=== SDR backend tests ===\n\n");
	snprintf(sock_name, sizeof(sock_name), "@test_sdr_backend_%d", (int)getpid());

	/* the programs fork before any thread runs */
	printf("Two programs at -300 / +250 kHz, one killed, one writing a bad index, one refused (%d S/s, DSP %d):\n", FS, DSP);
	pa = spawn("A", -300000.0, 1000.0, -2000.0, 600, 0);
	pb = spawn("B", 250000.0, -2000.0, 1000.0, 600, 0);
	pk = spawn("K", 25000.0, 3000.0, 1000.0, 600, 1);
	pbad = spawn("X", -100000.0, 500.0, 1000.0, 600, 2);
	pref = spawn("R", 5e6, 0.0, 0.0, 100, 4);
	/* a program at half the DSP rate on the same engine */
	prog_dsp = DSP / 2;
	phalf = spawn("H", 500000.0, 700.0, -2000.0, 600, 0);
	prog_dsp = DSP;

	if (sdr_engine_init(&engine, FS, FS, DSP, NMAX, BLOCK) < 0) {
		printf("  %s\n", sdr_engine_error());
		return 1;
	}
	b = sdr_backend_start(&engine, sock_name, 0.0, 0.0);
	if (!b) {
		printf("  %s\n", sdr_backend_error());
		return 1;
	}
	pthread_create(&tid, NULL, device, NULL);

	/* K is killed while A and B run */
	usleep(500000);
	kill(pk, SIGKILL);
	check(status_of(pa) == 0, "A: own channel back, nothing of the others (see above)", 0, "");
	check(status_of(pb) == 0, "B: the same", 0, "");
	check(status_of(pk) == -1, "K: killed", 0, "");
	check(status_of(pbad) == 0, "X: wrote a bad index, counted by the device threads", 0, "");
	check(status_of(pref) == 0, "R: outside the band, refused with the reason", 0, "");
	check(status_of(phalf) == 0, "H: at half the DSP rate on the same engine, own channel back", 0, "");
	for (i = 0; i < 300 && sdr_backend_groups(b); i++)
		usleep(10000);
	check(sdr_backend_groups(b) == 0, "groups left after all programs ended (K removed)", sdr_backend_groups(b), "");
	check(engine.tx_used == 0, "TX channels in use after all ended", engine.tx_used, "");
	/* programs join and leave while the device runs: no block may take
	 * long (the device would fall behind, UHD time stamps late) */
	check(block_max < 0.002, "longest device block (1 ms of samples) while programs joined and left", block_max * 1e3, "ms");

	air_tests();
	operator_tests(b);
	front_tests(b);
	for (i = 0; i < 300 && sdr_backend_groups(b); i++)
		usleep(10000);
	tune_tests(b, DSP);
	for (i = 0; i < 300 && sdr_backend_groups(b); i++)
		usleep(10000);
	tune_tests(b, 5 * DSP);
	for (i = 0; i < 300 && sdr_backend_groups(b); i++)
		usleep(10000);
	tune_tx_tests(b, DSP);
	for (i = 0; i < 300 && sdr_backend_groups(b); i++)
		usleep(10000);
	tune_tx_tests(b, 5 * DSP);
	for (i = 0; i < 300 && sdr_backend_groups(b); i++)
		usleep(10000);

	register_tests(b);
	for (i = 0; i < 300 && sdr_backend_groups(b); i++)
		usleep(10000);

	/* the backend goes while a program is registered */
	printf("Backend stops while a program is registered:\n");
	device_run = 0;
	pthread_join(tid, NULL);
	sdr_backend_stop(b);
	sdr_engine_exit(&engine);
	/* a fresh backend, before threads: fork first again */
	pgone = spawn("G", 0.0, 0.0, 0.0, 0, 3);
	if (sdr_engine_init(&engine, FS, FS, DSP, NMAX, BLOCK) < 0)
		return 1;
	b = sdr_backend_start(&engine, sock_name, 0.0, 0.0);
	device_run = 1;
	pthread_create(&tid, NULL, device, NULL);
	for (i = 0; i < 300 && !sdr_backend_groups(b); i++)
		usleep(10000);
	front_shared(b);
	sdr_backend_stop(b);
	check(status_of(pgone) == 0, "G: noticed the backend is gone", 0, "");
	device_run = 0;
	pthread_join(tid, NULL);
	sdr_engine_exit(&engine);

	air_identical();

	printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
	return failures ? 1 : 0;
}
