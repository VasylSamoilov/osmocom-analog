/* A station on the control socket: two radios, the transmitted signal of one received by the other,
 * read and changed by a client */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../radio/radio.h"
#include "../radio/rds_page.h"
#include "../radio/signal_meter.h"
#include "../radio/station_search.h"
#include "../radio/radio_control.h"

#define BLOCK_S	0.02

/* no call control here */
void osmo_cc_set_log_cat(int cc_log_cat);
void osmo_cc_set_log_cat(int cc_log_cat) { (void)cc_log_cat; }

sender_t *sender_head = NULL;
int use_sdr = 0;
int num_kanal = 1;
int rt_prio = 0;
int fast_math = 0;
int quit = 0;
sender_t *get_sender_by_empfangsfrequenz(double freq) { (void)freq; return NULL; }

static radio_t tx, rx;
static int rate, paging, fails, fd = -1;
static char path[64];

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static double now;

/* The answer to a request */
static const char *ask(const char *request)
{
	static char text[65536];
	ssize_t n;
	int i;

	if (send(fd, request, strlen(request), MSG_NOSIGNAL) < 0 || send(fd, "\n", 1, MSG_NOSIGNAL) < 0)
		return "";
	for (i = 0; i < 3; i++)
		control_poll(now += 1.0);
	n = recv(fd, text, sizeof(text) - 1, MSG_DONTWAIT);
	text[(n > 0) ? n : 0] = '\0';
	return text;
}

/* Hold a stream and map it, 0: done */
static int open_stream(const char *addr, stream_reader_t *r)
{
	char request[100], text[1000], control[CMSG_SPACE(sizeof(int))];
	struct iovec part = { text, sizeof(text) };
	struct msghdr m = { .msg_iov = &part, .msg_iovlen = 1, .msg_control = control, .msg_controllen = sizeof(control) };
	struct cmsghdr *c;
	int i, memory, rc;

	snprintf(request, sizeof(request), "{\"op\":\"stream\",\"addr\":\"%s\"}\n", addr);
	if (send(fd, request, strlen(request), 0) < 0)
		return -1;
	for (i = 0; i < 4; i++) {
		control_poll(now += 1.0);
	}
	if (recvmsg(fd, &m, MSG_DONTWAIT) <= 0 || !(c = CMSG_FIRSTHDR(&m)))
		return -1;
	memcpy(&memory, CMSG_DATA(c), sizeof(int));
	rc = stream_reader_open(r, memory);
	close(memory);
	return rc;
}

static const char *set(const char *addr, const char *value)
{
	char request[256];

	snprintf(request, sizeof(request), "{\"op\":\"set\",\"addr\":\"sdr/%s\",\"value\":%s}", addr, value);
	return ask(request);
}

static const char *run(const char *addr, const char *args)
{
	char request[400];

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"sdr/%s\",\"args\":{%s}}", addr, args);
	return ask(request);
}

/* The value of an address as JSON */
static const char *get(const char *addr)
{
	static char value[6100];
	char request[256];
	const char *answer, *p;
	size_t len;

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"sdr/%s\"}", addr);
	answer = ask(request);
	p = strstr(answer, "\"value\":");
	if (!p)
		return "";
	if (p[8] == '[' || p[8] == '{')
		len = strcspn(p + 8, "\n") - 1;	/* up to the end of the answer */
	else
		len = (p[8] == '"') ? strcspn(p + 9, "\"\n") + 2 : strcspn(p + 8, ",}\n");
	snprintf(value, sizeof(value), "%.*s", (int)len, p + 8);
	return value;
}

static int ok(const char *answer)
{
	return strstr(answer, "\"ok\":true") != NULL;
}

static int refused(const char *answer, const char *error)
{
	return strstr(answer, "\"ok\":false") && strstr(answer, error);
}

static double carrier_error;	/* Hz, of the received carrier */

/* Send and receive for so long, with some noise */
static void on_air(double seconds, double noise)
{
	static float iq[2 * 48000];
	static double phase;
	int num = rate * BLOCK_S, i, k, n;

	for (i = 0; i < seconds / BLOCK_S; i++) {
		n = radio_tx(&tx, iq, num);
		if (n < 0) {
			check(0, "radio_tx()");
			return;
		}
		for (k = 0; k < n && carrier_error != 0.0; k++) {
			double re = iq[2 * k], im = iq[2 * k + 1];

			phase = fmod(phase + 2.0 * M_PI * carrier_error / rate, 2.0 * M_PI);
			iq[2 * k] = re * cos(phase) - im * sin(phase);
			iq[2 * k + 1] = re * sin(phase) + im * cos(phase);
		}
		for (k = 0; k < 2 * n; k++)
			iq[k] += noise * (2.0 * rand() / RAND_MAX - 1.0);
		if (n > 0 && radio_rx(&rx, iq, n) < 0) {
			check(0, "radio_rx()");
			return;
		}
	}
}

static int start(int samplerate, double bandwidth, double deviation, int stereo)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX };
	radio_opts_t opts;

	rate = samplerate;
	radio_opts_init(&opts);
	opts.tx = 1;
	opts.rx = 0;
	opts.tx_ctl.always = 1;
	if (radio_init(&tx, rate * BLOCK_S, rate, 100e6, NULL, NULL, NULL, NULL, MODULATION_FM, bandwidth, deviation, 1.0, stereo ? 50.0 : 0.0, 1.0,
		       stereo, stereo, 0, 0, 0, 0, 0, 0, &opts) < 0)
		return -1;
	opts.tx = 0;
	opts.rx = 1;
	if (radio_init(&rx, rate * BLOCK_S, rate, 100e6, NULL, "/dev/null", NULL, NULL, MODULATION_FM, bandwidth, deviation, 1.0, stereo ? 50.0 : 0.0, 1.0,
		       stereo, stereo, 0, 0, 0, 0, 0, 0, &opts) < 0)
		return -1;
	if (paging)
		rds_enc_paging_set_enabled(&tx.rds_enc, 1);
	if (radio_control_add(0, &tx, NULL, 0, 1) < 0 || radio_control_add(0, &rx, NULL, 1, 0) < 0)
		return -1;
	if (control_start("test", "1.0", path) < 0)
		return -1;
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	strcpy(a.sun_path, path);
	return connect(fd, (struct sockaddr *)&a, sizeof(a));
}

static void stop(void)
{
	close(fd);
	control_stop();
	radio_control_remove();
	radio_exit(&tx);
	radio_exit(&rx);
}

static double tuned;

/* a device up to 1 GHz */
static int tune(radio_t *radio, double freq, char *why, size_t len)
{
	if (freq > 1e9) {
		snprintf(why, len, "too high");
		return -ERANGE;
	}
	radio->frequency = freq;
	tuned = freq;
	return 0;
}

/* the CTCSS tone is all that is sent */
static void two_way_streams(void)
{
	static float mpx[24000], audio[24000], iq[2 * 24000];
	stream_reader_t m, a, q;
	size_t n, n_audio, i;
	double c = 0.0, s = 0.0, amplitude;

	if (open_stream("sdr/rx/ch0/receiver.mpx", &m) < 0 || open_stream("sdr/rx/ch0/receiver.audio", &a) < 0) {
		check(0, "the streams of the receiver");
		return;
	}
	if (open_stream("sdr/rx/ch0.iq", &q) < 0) {
		check(0, "the stream of the channel");
		return;
	}
	on_air(0.5, 0.0);
	n = stream_read(&m, mpx, 24000);
	n_audio = stream_read(&a, audio, 24000);
	check(m.rate == 48000 && n == 24000 && a.rate == 48000 && n_audio > 23000, "multiplex and audio of the receiver as streams");
	for (i = 0; i < n; i++) {
		c += mpx[i] * cos(2.0 * M_PI * 100.0 * i / 48000.0);
		s += mpx[i] * sin(2.0 * M_PI * 100.0 * i / 48000.0);
	}
	amplitude = 2.0 * sqrt(c * c + s * s) / n;
	printf("      deviation of the tone %.1f Hz\n", amplitude);
	check(fabs(amplitude - atof(get("tx/ch0/subaudible.level"))) < 0.03 * amplitude, "the multiplex is in Hz");
	n = stream_read(&q, iq, 24000);
	c = s = 0.0;
	for (i = 1; i < n; i++) {
		double re = iq[2 * i] * iq[2 * i - 2] + iq[2 * i + 1] * iq[2 * i - 1];
		double im = iq[2 * i + 1] * iq[2 * i - 2] - iq[2 * i] * iq[2 * i - 1];
		double hz = atan2(im, re) / 2.0 / M_PI * 48000.0;

		c += hz * cos(2.0 * M_PI * 100.0 * i / 48000.0);
		s += hz * sin(2.0 * M_PI * 100.0 * i / 48000.0);
	}
	check(q.rate == 48000 && q.channels == 2 && n == 24000 && fabs(2.0 * sqrt(c * c + s * s) / n - amplitude) < 0.01 * amplitude, "I and Q of the channel");
	stream_reader_close(&q);
	ask("{\"op\":\"unstream\",\"addr\":\"sdr/rx/ch0.iq\"}");
	stream_reader_close(&m);
	stream_reader_close(&a);
	ask("{\"op\":\"unstream\",\"addr\":\"sdr/rx/ch0/receiver.mpx\"}");
	ask("{\"op\":\"unstream\",\"addr\":\"sdr/rx/ch0/receiver.audio\"}");
}

/* The channels that a search tries, and what it takes for a station */
static void test_search_channels(void)
{
	static const struct { double seconds, cnr, offset; int found; const char *what; } cases[] = {
		{ 0.09, NAN, 0.0, 0, "too early to tell" },
		{ 0.1, NAN, 0.0, -1, "no signal at all" },
		{ 0.1, 9.9, 0.0, -1, "clearly empty" },
		{ 0.1, 12.0, 0.0, 0, "perhaps a station" },
		{ 0.1, 55.0, 100001.0, -1, "clearly the next channel but one" },
		{ 0.35, 20.0, -49000.0, 1, "a station" },
		{ 0.35, 19.9, 0.0, -1, "too weak" },
		{ 0.35, 55.0, 51000.0, -1, "the station of the next channel" },
	};
	station_search_t s = { .low = 87.5e6, .high = 108e6, .step = 100e3, .min_cnr = 20.0 };
	char why[100] = "";
	unsigned int i;
	int n;

	printf("Station search:\n");
	for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
		check(station_search_judge(&s, cases[i].seconds, cases[i].cnr, cases[i].offset) == cases[i].found, cases[i].what);
	check(station_search_start(&s, 107.9e6, 0.0, INFINITY, why, sizeof(why)) == 0 && s.channels == 206 && station_search_next(&s) && fabs(s.freq - 108e6) < 1.0
	   && station_search_next(&s) && fabs(s.freq - 87.5e6) < 1.0, "up, over the end of the band");
	for (n = 2; station_search_next(&s); n++)
		;
	check(n == 206 && fabs(s.freq - 107.9e6) < 1.0, "each channel once, the first one at last");
	s.down = 1;
	check(station_search_start(&s, 98.54e6, 0.0, INFINITY, why, sizeof(why)) == 0 && station_search_next(&s) && fabs(s.freq - 98.5e6) < 1.0
	   && station_search_next(&s) && fabs(s.freq - 98.4e6) < 1.0, "down from between two channels");
	check(station_search_start(&s, 87.5e6, 0.0, INFINITY, why, sizeof(why)) == 0 && station_search_next(&s) && fabs(s.freq - 108e6) < 1.0, "down over the end");
	check(station_search_start(&s, 145e6, 0.0, INFINITY, why, sizeof(why)) == 0 && station_search_next(&s) && fabs(s.freq - 108e6) < 1.0, "from above the band to its end");
	s.down = 0;
	check(station_search_start(&s, 145e6, 0.0, INFINITY, why, sizeof(why)) == 0 && station_search_next(&s) && fabs(s.freq - 87.5e6) < 1.0, "up from above the band to its start");
	check(station_search_start(&s, 50e6, 0.0, INFINITY, why, sizeof(why)) == 0 && station_search_next(&s) && fabs(s.freq - 87.5e6) < 1.0, "from below the band to its start");
	check(station_search_start(&s, 98.5e6, 98.33e6, 98.66e6, why, sizeof(why)) == 0 && s.channels == 3 && station_search_next(&s) && fabs(s.freq - 98.6e6) < 1.0
	   && station_search_next(&s) && fabs(s.freq - 98.4e6) < 1.0, "only what the receiver can be tuned to, on the same channels");
	check(station_search_start(&s, 98.5e6, 110e6, 120e6, why, sizeof(why)) == -EINVAL && why[0], "nothing of the band can be received");
}

static station_search_t searched;
static int searching;

static int fake_search(radio_t *radio, const station_search_t *search, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	searched = *search;
	searching = 1;
	radio_probe_start(radio, 0.05);
	return 0;
}

static int fake_stop(radio_t *radio)
{
	int was = searching;

	searching = 0;
	radio_probe_stop(radio);
	return was ? 0 : -ENOENT;
}

/* The action, and the measurement of a channel with a carrier 1200 Hz off */
static void test_search(void)
{
	double cnr, offset, seconds;
	const char *event;

	printf("The search of a station:\n");
	check(refused(run("rx/ch0.search", ""), "ENOTSUP"), "no search without something that tunes");
	radio_control_set_search(fake_search, fake_stop);
	check(refused(run("rx/ch0.search_stop", ""), "ENOENT"), "nothing to stop");
	check(refused(run("rx/ch0.search", "\"min_cnr\":1"), "ERANGE"), "a limit in the noise");
	check(!strcmp(get("rx/ch0.searching"), "false") && ok(run("rx/ch0.search", "\"direction\":\"down\",\"step\":50000")) && searched.down
	   && searched.step == 50e3 && searched.low == 87.5e6 && searched.high == 108e6 && searched.min_cnr == 20.0 && !strcmp(get("rx/ch0.searching"), "true"), "it begins");
	carrier_error = 1200.0;
	on_air(0.6, 0.02);
	carrier_error = 0.0;
	seconds = radio_probe_get(&rx, &cnr, &offset);
	printf("      %.2f s, CNR %.1f dB, offset %.0f Hz\n", seconds, cnr, offset);
	check(seconds > 0.5 && seconds < 0.6 && fabs(offset - 1200.0) < 60.0 && fabs(cnr - rx.rx_cnr.cnr_db) < 1.0, "the measurement of the channel");
	check(atof(get("rx/ch0/receiver.mute_gain")) < -50.0, "the audio is muted");
	check(ok(run("rx/ch0.search_stop", "")) && !strcmp(get("rx/ch0.searching"), "false"), "stopped");
	on_air(0.1, 0.0);
	check(atof(get("rx/ch0/receiver.mute_gain")) > -20.0, "the audio is back");
	ask("{\"op\":\"subscribe\",\"addr\":\"sdr/rx/ch0\"}");
	radio_control_search_done(&rx, 1, 98.5e6, 31.5);
	event = ask("{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx/ch0\"}");
	check(strstr(event, "sdr/rx/ch0.search_done") && strstr(event, "\"found\":true") && strstr(event, "98500000") && strstr(event, "31.5"), "the event of its end");
	radio_control_set_search(NULL, NULL);
}

static void test_two_way(void)
{
	double before;

	printf("Two-way radio:\n");
	if (start(48000, 3000.0, 2500.0, 0) < 0) {
		check(0, "start");
		return;
	}
	check(refused(set("rx/ch0.freq", "101000000"), "ENOTSUP"), "no other frequency without something that tunes");
	radio_control_set_tune(tune);
	check(ok(set("rx/ch0.freq", "101000000")) && tuned == 101e6 && rx.frequency == 101e6 && tx.frequency == 100e6, "the receiver tuned");
	check(refused(set("tx/ch0.freq", "2000000000"), "too high") && tx.frequency == 100e6, "refused with the reason");
	check(ok(set("tx/ch0.freq", "102000000")) && tx.frequency == 102e6, "the transmitter tuned");
	radio_control_set_tune(NULL);
	check(ok(set("rx/ch0/receiver.deemphasis", "750")) && !strcmp(get("rx/ch0/receiver.deemphasis"), "750") && rx.emphasis && rx.rx_time_constant_us == 750.0
	   && ok(set("rx/ch0/receiver.deemphasis", "0")) && !rx.emphasis, "de-emphasis 750 us, and none");
	check(refused(set("rx/ch0/receiver.deemphasis", "-1"), "ERANGE"), "no negative one");
	check(!strcmp(get("tx/ch0/test.signal"), "\"tone\"") && refused(set("tx/ch0/test.signal", "\"off\""), "no other audio"), "a station without audio sends the tone");
	check(ok(set("tx/ch0/test.signal", "\"cycle\"")) && tx.tx_test_signal == RADIO_TEST_CYCLE, "the test cycle");
	check(refused(set("tx/ch0/keying.always", "false"), "another test.signal first"), "the transmitter stays on for it");
	check(ok(set("tx/ch0/test.signal", "\"tone\"")) && ok(set("tx/ch0/keying.always", "false")) && refused(set("tx/ch0/test.signal", "\"cycle\""), "always on")
	   && ok(set("tx/ch0/keying.always", "true")), "no cycle when the transmitter is not always on");
	check(refused(set("rx/ch0/record.on", "true"), "EINVAL"), "no recording without a squelch");
	check(refused(set("rx/ch0/receiver.stereo", "\"mono\""), "EINVAL"), "no stereo mode without stereo");
	check(ok(set("tx/ch0/subaudible.ctcss", "100")) && ok(set("tx/ch0/subaudible.mode", "\"ctcss\""))
	   && ok(set("rx/ch0/subaudible.ctcss", "100")) && ok(set("rx/ch0/subaudible.mode", "\"ctcss\"")), "CTCSS 100 Hz on both sides");
	on_air(1.0, 0.0);
	check(ok(set("tx/ch0/subaudible.dcs_sense", "\"b\"")) && !strcmp(get("tx/ch0/subaudible.dcs_sense"), "\"b\"") && ok(set("tx/ch0/subaudible.dcs_sense", "\"a\""))
	   && !ok(set("tx/ch0/subaudible.dcs-sense", "\"b\"")), "the sense of the code is dcs_sense");
	check(!strcmp(get("tx/ch0/subaudible.sending"), "\"ctcss\"") && !strcmp(get("rx/ch0/subaudible.open_now"), "true"), "sent, and the receiver opens");
	check(fabs(atof(get("rx/ch0/subaudible.heard_tone")) - 100.0) < 0.5, "the tone that is heard");
	two_way_streams();
	check(ok(set("rx/ch0/subaudible.ctcss", "123")), "the receiver waits for 123 Hz");
	on_air(1.0, 0.0);
	check(!strcmp(get("rx/ch0/subaudible.open_now"), "false"), "it stays closed");
	check(atoi(get("rx/ch0/subaudible.opens")) > 0 && ok(run("rx/ch0/subaudible.reset_counters", "")) && !strcmp(get("rx/ch0/subaudible.opens"), "0"),
	      "the counter, and its reset");
	check(ok(set("rx/ch0/subaudible.mode", "\"off\"")) && ok(set("rx/ch0/squelch.mode", "\"noise\"")), "noise squelch instead");
	on_air(1.0, 0.0);
	check(!strcmp(get("rx/ch0/squelch.open_now"), "true") && atof(get("rx/ch0/squelch.sinad")) > 15.0, "open with a signal");
	check(refused(set("rx/ch0/squelch.close", "20"), "EINVAL") && !strcmp(get("rx/ch0/squelch.close"), "7"), "close above open is refused, nothing changed");
	check(ok(run("tx/ch0/keying.unkey", "")), "transmitter off");
	on_air(1.0, 0.1);
	check(!strcmp(get("tx/ch0/keying.carrier"), "false") && !strcmp(get("rx/ch0/squelch.open_now"), "false"), "no carrier, the squelch closes");
	check(ok(run("tx/ch0/keying.key", "")), "transmitter on");
	on_air(1.0, 0.0);
	check(!strcmp(get("tx/ch0/keying.state"), "\"on\"") && !strcmp(get("rx/ch0/squelch.open_now"), "true"), "a batch, the squelch opens");
	check(refused(run("tx/ch0/keying.play", ""), "EINVAL"), "play without a file is refused");
	check(refused(run("tx/ch0/keying.play", "\"file\":\"/nonexistent.wav\""), "nonexistent.wav"), "play with a missing file is refused, with its name");
	check(refused(run("tx/ch0/keying.schedule", "\"when\":\"soon\",\"seconds\":5"), "EINVAL"), "a time that is none is refused");
	check(ok(run("tx/ch0/keying.schedule", "\"when\":\"+60\",\"seconds\":5")) && !strcmp(get("tx/ch0/keying.queued"), "1")
	   && fabs(atof(get("tx/ch0/keying.next")) - 60.0) < 0.5, "live audio in 60 s waits");
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"sdr/tx/ch0/keying\"}"), "{\"name\":\"next\",\"type\":\"double\",\"unit\":\"s\",\"ticks\":true") != NULL, "they are marked");
	check(ok(run("tx/ch0/keying.clear", "")) && !strcmp(get("tx/ch0/keying.queued"), "0"), "and is forgotten");
	check(ok(set("rx/ch0/receiver.afc", "true")) && ok(set("rx/ch0/receiver.afc_time", "0.5")), "AFC on");
	on_air(0.5, 0.0);
	check(!strcmp(get("rx/ch0/receiver.afc"), "true") && strcmp(get("rx/ch0/receiver.afc_error"), "null"), "it measures");
	carrier_error = 460.0;
	on_air(2.0, 0.0);
	before = atof(get("rx/ch0/receiver.afc_correction"));
	check(fabs(before - 460.0) <= 50.0, "a carrier 460 Hz off is corrected");
	carrier_error = before + 30.0;
	on_air(2.0, 0.0);
	check(atof(get("rx/ch0/receiver.afc_correction")) == before, "30 Hz more leave the correction alone");
	carrier_error = before + 200.0;
	on_air(2.0, 0.0);
	check(fabs(atof(get("rx/ch0/receiver.afc_correction")) - before - 200.0) <= 50.0, "200 Hz more are followed");
	carrier_error = 0.0;
	stop();
}

/* the pilot, 10 % of 75 kHz, in the multiplex that is sent */
static void broadcast_stream(void)
{
	static float mpx[240000];
	stream_reader_t r;
	double c = 0.0, s = 0.0;
	size_t n, i;

	if (open_stream("sdr/tx/ch0/modulation.mpx", &r) < 0) {
		check(0, "the multiplex that is sent as a stream");
		return;
	}
	on_air(0.5, 0.0);
	n = stream_read(&r, mpx, 240000);
	for (i = 0; i < n; i++) {
		c += mpx[i] * cos(2.0 * M_PI * 19000.0 * i / rate);
		s += mpx[i] * sin(2.0 * M_PI * 19000.0 * i / rate);
	}
	check(n == 240000 && fabs(2.0 * sqrt(c * c + s * s) / n - 7500.0) < 75.0, "the multiplex that is sent as a stream, its pilot at 7.5 kHz");
	stream_reader_close(&r);
	ask("{\"op\":\"unstream\",\"addr\":\"sdr/tx/ch0/modulation.mpx\"}");
	check(tx.tx_lim->limited > 0 && atol(get("tx/ch0/modulation.limited")) == tx.tx_lim->limited
	   && fabs(atof(get("tx/ch0/modulation.gain_min")) - 20.0 * log10(tx.tx_lim->g_min)) < 1e-6, "the limiter at work on the test tones");
	tx.tx_mpx_clipped += 5;
	check(!strcmp(get("tx/ch0/modulation.multiplex_clipped"), "5"), "samples that were cut");
}

/* a group of which all blocks are received */
static void received_group(uint16_t b, uint16_t c, uint16_t d)
{
	uint16_t blocks[4] = { rx.rds_dec.station_pi, b, c, d };
	uint8_t status[4] = { RDS_STATUS_VALID, RDS_STATUS_VALID, RDS_STATUS_VALID, RDS_STATUS_VALID };

	rds_decoder_feed_group(&rx.rds_dec, blocks, status);
}

static void test_traffic(void)
{
	const rds_tmc_msg_t msg = { .dp = 2, .diversion = 1, .direction = 1, .extent = 3, .event = 1234, .location = 4321 };
	const char *events, *first;

	check(!strcmp(get("rx/ch0/rds.traffic_table"), "null") && !strcmp(get("rx/ch0/rds.traffic_encrypted"), "null") && !strcmp(get("rx/ch0/rds.traffic_service"), "null")
	   && !strcmp(get("rx/ch0/rds.traffic_all_frequencies"), "null") && !strcmp(get("rx/ch0/rds.traffic_scope"), "[]"), "no traffic messages: nothing is known of them");
	ask("{\"op\":\"subscribe\",\"addr\":\"sdr/rx/ch0/rds\",\"every\":1000}");
	rds_enc_oda_add(&tx.rds_enc, RDS_GROUP_8A, RDS_ODA_AID_TMC_ALERT, (5 << 6) | 0x20 | 0x6);
	check(rds_enc_tmc_set_msg(&tx.rds_enc, &msg) == 0, "a traffic message is sent");
	rds_enc_scheduler_update(&tx.rds_enc);
	on_air(15.0, 0.0);
	rds_enc_tmc_clear(&tx.rds_enc);
	rds_enc_oda_remove(&tx.rds_enc, RDS_ODA_AID_TMC_ALERT);
	on_air(5.0, 0.0);
	events = ask("{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx/ch0/rds\"}");
	first = strstr(events, "rds.traffic_received\"");
	check(first && !strstr(first + 1, "rds.traffic_received\"") && strstr(first, "\"values\":{\"event\":1234,\"location\":4321,\"table\":5,\"country\":null,\"direction\":\"negative\","
	      "\"extent\":3,\"diversion\":true,\"duration\":2,\"contents\":[],\"encrypted\":false,\"complete\":true}"), "it arrives as one event");
	check(!strcmp(get("rx/ch0/rds.traffic_table"), "5") && !strcmp(get("rx/ch0/rds.traffic_encrypted"), "false") && !strcmp(get("rx/ch0/rds.traffic_all_frequencies"), "true")
	   && !strcmp(get("rx/ch0/rds.traffic_scope"), "[\"national\",\"regional\"]"), "table and scope of the service");

	received_group(0x3010, 0x4000 | (1 << 12) | (9 << 6) | 0xD, 0xCD46);
	received_group(0x3010, 0x8000 | 0xE2, 0xCD46);
	ask("{\"op\":\"subscribe\",\"addr\":\"sdr/rx/ch0/rds\",\"every\":1000}");
	/* label 1 code 5 (diversion), label 9 event 1541, label 8 stop time 153: 34 bits */
	received_group(0x8001, 0x8000 | 701, 5555);
	received_group(0x8001, 0x5000 | 0x1B3, 0x8162);
	received_group(0x8001, 0x0640, 0x0000);
	received_group(0x8002, 0x8000 | 702, 5556);
	received_group(0x8003, 0x8000 | 703, 5557);
	events = ask("{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx/ch0/rds\"}");
	check(strstr(events, "\"values\":{\"event\":701,\"location\":5555,\"table\":5,\"country\":13,\"direction\":\"positive\",\"extent\":0,\"diversion\":true,\"duration\":null,"
	      "\"contents\":[{\"type\":\"control\",\"code\":5,\"text\":\"diversion\"},{\"type\":\"event\",\"code\":1541,\"text\":null},{\"type\":\"stop_time\",\"code\":153,\"text\":null}],"
	      "\"encrypted\":false,\"complete\":true}") != NULL, "a message of several groups with its contents");
	check(strstr(events, "\"event\":702,") && strstr(events, "\"contents\":[],\"encrypted\":false,\"complete\":false}"), "one without its last groups");
	check(!strcmp(get("rx/ch0/rds.traffic_service"), "9") && !strcmp(get("rx/ch0/rds.traffic_gap"), "5") && !strcmp(get("rx/ch0/rds.traffic_country"), "13")
	   && !strcmp(get("rx/ch0/rds.traffic_extended_country"), "226"), "service, gap and countries");

	received_group(0x3010, 0, 0xCD46);
	received_group(0x3010, 0, 0xCD46);
	received_group(0x8000, (3 << 11) | (12 << 5) | 19, 33 << 10);
	received_group(0x8000, (3 << 11) | (12 << 5) | 19, 33 << 10);
	check(!strcmp(get("rx/ch0/rds.traffic_encrypted"), "true") && !strcmp(get("rx/ch0/rds.traffic_table"), "33") && !strcmp(get("rx/ch0/rds.traffic_encryption_identifier"), "19"), "an encrypted service");
	ask("{\"op\":\"subscribe\",\"addr\":\"sdr/rx/ch0/rds\",\"every\":1000}");
	received_group(0x8008, 704, 5558);
	events = ask("{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx/ch0/rds\"}");
	check(strstr(events, "\"event\":704,\"location\":5558,\"table\":33,") && strstr(events, "\"duration\":0,\"contents\":[],\"encrypted\":true,\"complete\":true}"), "its messages are marked");
}

static void test_broadcast(void)
{
	int flag;

	printf("Broadcast:\n");
	if (start(480000, 15000.0, 75000.0, 1) < 0) {
		check(0, "start");
		return;
	}
	test_search();
	on_air(3.0, 0.0);
	check(!strcmp(get("rx/ch0/receiver.pilot"), "true") && atof(get("rx/ch0/receiver.blend_low")) == 100.0, "pilot found, full stereo");
	check(fabs(atof(get("rx/ch0/receiver.pilot_level")) - 10.0) < 0.5, "pilot level");
	check(!strcmp(get("rx/ch0/rds.sync"), "true") && strlen(get("rx/ch0/rds.pi")) == 6, "RDS received");
	broadcast_stream();
	check(ok(set("rx/ch0/receiver.mono", "true")), "forced to mono");
	on_air(0.1, 0.0);
	check(atof(get("rx/ch0/receiver.blend_low")) == 0.0 && !strcmp(get("rx/ch0/receiver.pilot"), "true"), "mono with a pilot");
	check(refused(set("rx/ch0/receiver.deemphasis", "0"), "50 or 75 us") && ok(set("rx/ch0/receiver.deemphasis", "75")) && ok(set("rx/ch0/receiver.deemphasis", "50")), "stereo has 50 or 75 us");
	check(refused(set("rx/ch0/receiver.blend_mono", "79"), "EINVAL"), "blend levels in the wrong order are refused");
	check(ok(ask("{\"op\":\"set\",\"addr\":\"sdr/rx/ch0/receiver\",\"values\":{\"blend_mono\":30,\"blend_hf_mono\":35,\"blend_stereo\":40}}"))
	   && !strcmp(get("rx/ch0/receiver.blend_hf_mono"), "35"), "all three in one change");
	check(!strcmp(get("rx/ch0/receiver.soft_mute"), "20") && ok(set("rx/ch0/receiver.soft_mute", "0")) && !rx.rx_mute_on
	   && ok(set("rx/ch0/receiver.soft_mute", "12")) && rx.rx_mute_on && rx.opts.rx_soft_mute_db == 12.0, "soft mute off, and on with 12 dB");
	check(!strcmp(get("rx/ch0/rds.pi"), get("tx/ch0/rds.pi")) && !strcmp(get("rx/ch0/rds.ps"), get("tx/ch0/rds.ps")), "RDS received as it is sent");
	check(ok(ask("{\"op\":\"set\",\"addr\":\"sdr/tx/ch0/rds\",\"values\":{\"pi\":\"d3c2\",\"ps\":\"R\u00e4dio 7\",\"text\":\"Now: a song\",\"pty\":10,\"tp\":true,\"ta\":true}}"))
	   && !strcmp(get("tx/ch0/rds.pi"), "\"D3C2\""), "another programme is sent");
	flag = atoi(get("tx/ch0/rds.text_flag"));
	on_air(8.0, 0.0);
	check(!strcmp(get("rx/ch0/rds.pi"), "\"D3C2\"") && !strcmp(get("rx/ch0/rds.pty"), "10") && !strcmp(get("rx/ch0/rds.ta"), "true"), "its PI, type and announcement arrive");
	check(!strncmp(get("rx/ch0/rds.ps"), "\"R\303\244dio 7", 9) && !strcmp(get("rx/ch0/rds.text"), "\"Now: a song\""), "its name and text arrive");
	check(ok(set("tx/ch0/rds.pty", "11")) && atoi(get("tx/ch0/rds.text_flag")) == flag, "a text that stays is not sent as a new one");
	{
		int i, missing = 0;

		for (i = 0; i < 40; i++) {
			on_air(0.05, 0.0);
			missing += strncmp(get("rx/ch0/rds.ps"), "\"R\303\244dio 7", 9) != 0;
		}
		check(missing == 0, "the name is there all the time");
	}
	check(refused(set("tx/ch0/rds.pi", "\"12\""), "EINVAL") && refused(set("tx/ch0/rds.ps", "\"nine char\""), "EINVAL")
	   && refused(set("tx/ch0/rds.ps", "\"\343\203\251\""), "EINVAL") && refused(set("tx/ch0/rds.pty", "32"), "ERANGE")
	   && refused(set("tx/ch0/rds.clock_offset", "1.25"), "EINVAL"), "values that cannot be sent are refused");
	check(!strcmp(get("tx/ch0/rds.pi"), "\"D3C2\"") && !strcmp(get("tx/ch0/rds.pty"), "11"), "and change nothing");

	/* frequencies and item as the receiver decodes them */
	check(!strcmp(get("tx/ch0/rds.af"), "\"\"") || ok(set("tx/ch0/rds.af", "\"\"")), "no frequencies");
	check(ok(set("tx/ch0/rds.af", "\"98.5, 101.2 LF225\"")) && !strcmp(get("tx/ch0/rds.af"), "\"98.5,101.2,LF225\""), "alternative frequencies");
	check(ok(set("tx/ch0/rds.item", "\"24 18:30\"")) && !strcmp(get("tx/ch0/rds.item"), "\"24 18:30\""), "the programme item");
	on_air(12.0, 0.0);
	{
		uint16_t f[3] = { 0 };
		uint8_t type[3] = { 0 };
		int i;

		for (i = 0; i < 3; i++)
			rds_dec_get_af_a_freq(&rx.rds_dec, i, &f[i], &type[i]);
		check(rds_dec_get_af_a_count(&rx.rds_dec) == 3 && f[0] == 985 && f[1] == 1012 && f[2] == 225 && type[2] == RDS_AF_FREQ_LF, "the frequencies arrive");
	}
	check(rx.rds_dec.pin_day == 24 && rx.rds_dec.pin_hour == 18 && rx.rds_dec.pin_minute == 30, "the item arrives");
	check(ok(set("tx/ch0/rds.af", "\"T98.5,101.2,R103.4;T101.2,98.5\"")) && !strcmp(get("tx/ch0/rds.af"), "\"T98.5,101.2,R103.4;T101.2,98.5\""), "lists of frequencies");
	on_air(12.0, 0.0);
	{
		const rds_af_method_b_dec_t *b = &rx.rds_dec.af_method_b_dec;
		int i, lists = 0;

		for (i = 0; i < b->history_count; i++) {
			const rds_af_method_b_history_t *h = &b->history[i];

			if (h->tuning_freq == 985 && h->received_count == 2 && h->af_freq[0] == 1012 && !h->af_is_regional[0] && h->af_freq[1] == 1034 && h->af_is_regional[1])
				lists |= 1;
			if (h->tuning_freq == 1012 && h->received_count == 1 && h->af_freq[0] == 985 && !h->af_is_regional[0])
				lists |= 2;
		}
		check(lists == 3, "both lists arrive");
	}
	check(refused(set("tx/ch0/rds.af", "\"98.5,120\""), "EINVAL") && refused(set("tx/ch0/rds.af", "\"nan\""), "EINVAL") && refused(set("tx/ch0/rds.af", "\"LF154\""), "EINVAL")
	   && refused(set("tx/ch0/rds.af", "\"T98.5\""), "EINVAL") && refused(set("tx/ch0/rds.af", "\"98.5;101.2\""), "EINVAL")
	   && !strcmp(get("tx/ch0/rds.af"), "\"T98.5,101.2,R103.4;T101.2,98.5\""), "frequencies that cannot be sent are refused, the others stay");
	check(refused(set("tx/ch0/rds.item", "\"32 10:00\""), "EINVAL") && refused(set("tx/ch0/rds.item", "\"1 10:0x\""), "EINVAL"), "no such day or time");
	check(ok(set("tx/ch0/rds.af", "\"\"")) && !strcmp(get("tx/ch0/rds.af"), "\"\"") && ok(set("tx/ch0/rds.item", "\"\"")) && !strcmp(get("tx/ch0/rds.item"), "\"\""), "none again");

	/* marks in the text */
	rds_enc_rtplus_set_tags(&tx.rds_enc, 0, 0, 0, 0, 0, 0);
	flag = atoi(get("tx/ch0/rds.item_toggle"));
	check(ok(run("tx/ch0/rds.marked_text", "\"text\":\"Now: Caf\u00e9 by The Band\",\"part1\":\"Caf\u00e9\",\"part2\":\"The Band\""))
	   && !strcmp(get("tx/ch0/rds.tags"), "[{\"type\":\"item.title\",\"text\":\"Caf\303\251\"},{\"type\":\"item.artist\",\"text\":\"The Band\"}]") && atoi(get("tx/ch0/rds.item_toggle")) != flag, "a text with title and artist");
	on_air(12.0, 0.0);
	{
		const rds_rtplus_decoder_t *d = &rx.rds_dec.rtplus;

		check(d->registered && d->tag_count == 2 && d->tags[0].content_type == 1 && d->tags[0].start == 5 && d->tags[0].length == 4
		   && d->tags[1].content_type == 4 && d->tags[1].start == 13 && d->tags[1].length == 8 && d->item_running && d->toggle != flag, "the marks arrive");
		check(!strcmp(get("rx/ch0/rds.tags"), "[{\"type\":\"item.title\",\"text\":\"Caf\303\251\"},{\"type\":\"item.artist\",\"text\":\"The Band\"}]"), "and are in the receiver's status");
	}
	{
		int i, wrong = 0, arrived = 0;
		const char *t;

		check(ok(run("tx/ch0/rds.marked_text", "\"text\":\"On air: Second Tune by Beta\",\"part1\":\"Second Tune\",\"part2\":\"Beta\"")), "the next title");
		for (i = 0; i < 160; i++) {
			on_air(0.05, 0.0);
			t = get("rx/ch0/rds.tags");
			arrived = !strcmp(t, "[{\"type\":\"item.title\",\"text\":\"Second Tune\"},{\"type\":\"item.artist\",\"text\":\"Beta\"}]");
			wrong += !arrived && strcmp(t, "[]") && strcmp(t, "[{\"type\":\"item.title\",\"text\":\"Second Tune\"}]") && strcmp(t, "[{\"type\":\"item.artist\",\"text\":\"Beta\"}]")
			      && strcmp(t, "[{\"type\":\"item.title\",\"text\":\"Caf\303\251\"},{\"type\":\"item.artist\",\"text\":\"The Band\"}]");
		}
		check(arrived && !wrong, "a part of one text is never shown with the marks of another");
		check(ok(run("tx/ch0/rds.marked_text", "\"text\":\"Now: Caf\u00e9 by The Band\",\"part1\":\"Caf\u00e9\",\"part2\":\"The Band\"")), "and back");
		on_air(8.0, 0.0);
	}
	flag = !atoi(get("tx/ch0/rds.item_toggle"));
	check(refused(run("tx/ch0/rds.marked_text", "\"text\":\"Now: a song\",\"part1\":\"other\""), "EINVAL")
	   && refused(run("tx/ch0/rds.marked_text", "\"text\":\"one\",\"part1\":\"one\",\"part2\":\"one\""), "EINVAL")
	   && !strcmp(get("tx/ch0/rds.text"), "\"Now: Caf\303\251 by The Band\""), "a part that is not there or marked twice is refused");
	check(ok(set("tx/ch0/rds.text", "\"News\"")) && !strcmp(get("tx/ch0/rds.tags"), "[]") && !strcmp(get("tx/ch0/rds.item_running"), "true"), "another text has no marks");
	on_air(12.0, 0.0);
	check(rx.rds_dec.rtplus.item_running && rx.rds_dec.rtplus.toggle != flag, "the title still runs, without marks");
	check(ok(run("tx/ch0/rds.marked_text", "\"text\":\"abc 0123456789 0123456789 0123456789 xyz\",\"part1\":\"abc\",\"part2\":\"0123456789 0123456789 0123456789 x\",\"new_item\":false"))
	   && tx.rds_enc.rtplus.tags[0].length == 34 && tx.rds_enc.rtplus.tags[0].start == 4 && tx.rds_enc.rtplus.tags[0].content_type == 4 && tx.rds_enc.rtplus.tags[1].start == 0
	   && atoi(get("tx/ch0/rds.item_toggle")) != flag, "a long part takes the first tag");

	/* enhanced radio text */
	check(ok(set("tx/ch0/rds.ert", "\"\u041f\u0456\u0441\u043d\u044f \u20ac7\"")) && !strcmp(get("tx/ch0/rds.ert"), "\"\320\237\321\226\321\201\320\275\321\217 \342\202\2547\""), "enhanced radio text");
	on_air(20.0, 0.0);
	{
		uint8_t text[RDS_ERT_LENGTH + 1];
		size_t len = 0;

		/* 15 bytes and the end mark; then 13 bytes, the rest of the segment is filled with it */
		rds_dec_get_ert(&rx.rds_dec, text, &len, sizeof(text));
		check(len >= 15 && !memcmp(text, "\320\237\321\226\321\201\320\275\321\217 \342\202\2547", 15), "it arrives");
		check(ok(set("tx/ch0/rds.ert", "\"0123456789abc\"")), "another one");
		on_air(20.0, 0.0);
		check(!memcmp(rx.rds_dec.ert_dec.ert, "0123456789abc\r\r\r", 16), "its last segment is filled with the end mark");
	}
	/* marks in the enhanced text, counted in characters */
	flag = atoi(get("tx/ch0/rds.ert_item_toggle"));
	check(ok(run("tx/ch0/rds.marked_text", "\"enhanced\":true,\"text\":\"\u041f\u0456\u0441\u043d\u044f: \u20ac7 \u0413\u0443\u0440\u0442\",\"part1\":\"\u20ac7\",\"part2\":\"\u0413\u0443\u0440\u0442\""))
	   && !strcmp(get("tx/ch0/rds.ert_tags"), "[{\"type\":\"item.title\",\"text\":\"\342\202\2547\"},{\"type\":\"item.artist\",\"text\":\"\320\223\321\203\321\200\321\202\"}]") && atoi(get("tx/ch0/rds.ert_item_toggle")) != flag, "enhanced text with title and artist");
	on_air(20.0, 0.0);
	{
		const rds_rtplus_decoder_t *d = &rx.rds_dec.ert_plus;

		check(d->registered && d->tag_count == 2 && d->tags[0].content_type == 1 && d->tags[0].start == 7 && d->tags[0].length == 2
		   && d->tags[1].content_type == 4 && d->tags[1].start == 10 && d->tags[1].length == 4 && d->item_running && d->toggle != flag, "its marks arrive");
		check(!strcmp(get("rx/ch0/rds.ert"), "\"\320\237\321\226\321\201\320\275\321\217: \342\202\2547 \320\223\321\203\321\200\321\202\"")
		   && !strcmp(get("rx/ch0/rds.ert_tags"), "[{\"type\":\"item.title\",\"text\":\"\342\202\2547\"},{\"type\":\"item.artist\",\"text\":\"\320\223\321\203\321\200\321\202\"}]"), "and are in the receiver's status");
		check(!memcmp(rx.rds_dec.ert_dec.ert, "\320\237\321\226\321\201\320\275\321\217: \342\202\2547 \320\223", 18), "with the text");
	}
	check(refused(run("tx/ch0/rds.marked_text", "\"enhanced\":true,\"text\":\"0123456789012345678901234567890123456789012345678901234567890123x\",\"part1\":\"x\""), "EINVAL")
	   && refused(run("tx/ch0/rds.marked_text", "\"enhanced\":true,\"text\":\"abc\",\"part1\":\"d\""), "EINVAL"), "more than 64 characters or a part that is not there");
	/* enhanced paging takes the third group type */
	{
		int count;

		rds_enc_oda_remove(&tx.rds_enc, RDS_ODA_AID_ERT_PLUS);
		rds_enc_oda_remove(&tx.rds_enc, RDS_ODA_AID_ERT);
		rds_enc_paging_set_13a_notify(&tx.rds_enc, 1);
		count = tx.rds_enc.oda_count;
		check(refused(run("tx/ch0/rds.marked_text", "\"enhanced\":true,\"text\":\"abc\",\"part1\":\"a\""), "EBUSY") && tx.rds_enc.oda_count == count, "no group type free: nothing changes");
		rds_enc_paging_set_13a_notify(&tx.rds_enc, 0);
		rds_enc_paging_set_enabled(&tx.rds_enc, 1);
		rds_enc_paging_set_opc(&tx.rds_enc, 5);
		check(refused(run("tx/ch0/rds.marked_text", "\"enhanced\":true,\"text\":\"abc\",\"part1\":\"a\""), "EBUSY") && tx.rds_enc.oda_count == count, "with an operator code neither");
		rds_enc_paging_set_opc(&tx.rds_enc, 0);
		rds_enc_paging_set_enabled(&tx.rds_enc, 0);
		check(ok(run("tx/ch0/rds.marked_text", "\"enhanced\":true,\"text\":\"abc\",\"part1\":\"a\"")), "free again");
	}
	check(ok(set("tx/ch0/rds.ert", "\"0123456789abc\"")) && !strcmp(get("tx/ch0/rds.ert_tags"), "[]"), "a new enhanced text has no marks");
	on_air(20.0, 0.0);
	check(!memcmp(rx.rds_dec.ert_dec.ert, "0123456789abc\r", 14) && !rx.rds_dec.ert_plus.tags[0].content_type && !rx.rds_dec.ert_plus.tags[1].content_type, "the receiver is told so");
	check(!strcmp(get("rx/ch0/rds.ert"), "\"0123456789abc\"") && !strcmp(get("rx/ch0/rds.ert_tags"), "[]"), "its status has the new text without marks");
	check(refused(set("tx/ch0/rds.ert", "\"a\\tb\""), "EINVAL") && !strcmp(get("tx/ch0/rds.ert"), "\"0123456789abc\""), "a control character is refused");
	check(ok(set("tx/ch0/rds.ert", "\"\"")) && !strcmp(get("tx/ch0/rds.ert"), "\"\"") && tx.rds_enc.ert.length == 1, "an empty text clears it at the receivers");

	/* another network; the preset has two */
	check(ok(run("tx/ch0/rds.network_remove", "\"pi\":\"6B01\"")) && ok(run("tx/ch0/rds.network_remove", "\"pi\":\"6C02\"")), "no other network");
	check(ok(run("tx/ch0/rds.network", "\"pi\":\"5678\",\"name\":\"N\u00e4chst\",\"pty\":3,\"tp\":true,\"af\":\"98.5,LF225,101.2\",\"link\":291"))
	   && ok(run("tx/ch0/rds.network", "\"pi\":\"5679\",\"name\":\"TWO\",\"af\":\"99.5>100.0,99.5>101.0,99.5>76.4,99.5>MF1008\"")), "two other networks");
	check(!strcmp(get("tx/ch0/rds.networks"), "[{\"pi\":\"5678\",\"name\":\"N\303\244chst\",\"pty\":3,\"tp\":true,\"ta\":false,\"af\":[\"98.5\",\"LF225\",\"101.2\"]},"
		"{\"pi\":\"5679\",\"name\":\"TWO\",\"pty\":0,\"tp\":false,\"ta\":false,\"af\":[\"99.5>100.0\",\"99.5>101.0\",\"99.5>76.4\",\"99.5>MF1008\"]}]"), "told in the status");
	on_air(30.0, 0.0);
	{
		const rds_eon_entry_t *eon = rds_dec_get_eon_by_pi(&rx.rds_dec, 0x5678), *two = rds_dec_get_eon_by_pi(&rx.rds_dec, 0x5679);

		check(eon && eon->tp && !eon->ta && eon->pty == 3 && eon->af_count == 3 && eon->af[0] == 985 && eon->af[1] == 1012 && eon->af[2] == 225
		   && eon->linkage_lsn == 291 && !memcmp(eon->ps, "N\x91" "chst  ", 8), "the first one arrives");
		check(two && two->mapped_af_count == 4 && !two->af_count, "and the second");
		printf("      %s\n", get("rx/ch0/rds.networks"));
		check(strstr(get("rx/ch0/rds.networks"), "{\"pi\":\"5678\",\"name\":\"N\303\244chst\",\"pty\":3,\"tp\":true,\"ta\":false,\"af\":[\"98.5\",\"101.2\",\"LF225\"]}")
		   && strstr(get("rx/ch0/rds.networks"), "{\"pi\":\"5679\",\"name\":\"TWO\",\"pty\":0,\"tp\":false,\"ta\":false,\"af\":[\"99.5>"), "both in the receiver's status");
		check(ok(run("tx/ch0/rds.network_ta", "\"pi\":\"5678\"")), "an announcement");
		on_air(1.5, 0.0);
		check(eon && eon->ta && strstr(get("rx/ch0/rds.networks"), "\"tp\":true,\"ta\":true"), "arrives at once");
		check(ok(run("tx/ch0/rds.network_ta", "\"pi\":\"5678\",\"ta\":false")), "its end");
		on_air(3.0, 0.0);
		check(eon && !eon->ta, "arrives too");
	}
	check(refused(run("tx/ch0/rds.network_ta", "\"pi\":\"5679\""), "EINVAL") && refused(run("tx/ch0/rds.network_ta", "\"pi\":\"1111\""), "ENOENT"), "no announcement where there is none");
	check(refused(run("tx/ch0/rds.network", "\"pi\":\"5680\",\"af\":\"98.5,99.5>100.0\""), "EINVAL") && refused(run("tx/ch0/rds.network", "\"pi\":\"5680\",\"af\":\"LF154\""), "EINVAL")
	   && refused(run("tx/ch0/rds.network", "\"pi\":\"5680\",\"af\":\"76.4\""), "EINVAL") && refused(run("tx/ch0/rds.network", "\"pi\":\"0\""), "EINVAL")
	   && refused(run("tx/ch0/rds.network", "\"pi\":\"5680\",\"af\":\"99.5>88,99.5>89,99.5>90,99.5>91,99.5>92\""), "EINVAL"), "frequencies that cannot be sent");
	{
		char args[200];
		int n, n_oda;

		for (n = 0; n < 62; n++) {
			snprintf(args, sizeof(args), "\"pi\":\"%04X\",\"name\":\"N%d\",\"af\":\"88,89,90,91,92,93,94,95,96,97,98,99,100,101\"", 0x6000 + n, n);
			if (!ok(run("tx/ch0/rds.network", args)))
				break;
		}
		printf("      %d more networks, a round of %s s\n", n, get("tx/ch0/rds.networks_round"));
		check(n > 10 && n < 62 && refused(run("tx/ch0/rds.network", args), "ENOSPC") && atof(get("tx/ch0/rds.networks_round")) <= 120.0, "not more than fit into two minutes");
		n_oda = tx.rds_enc.oda_count;
		check(refused(set("tx/ch0/rds.ert", "\"abc\""), "ENOSPC") && refused(run("tx/ch0/rds.marked_text", "\"enhanced\":true,\"text\":\"abc\",\"part1\":\"a\""), "ENOSPC")
		   && !strcmp(get("tx/ch0/rds.ert"), "\"\"") && tx.rds_enc.oda_count == n_oda && atof(get("tx/ch0/rds.networks_round")) <= 120.0, "nor an enhanced text beside them");
		while (n--) {
			snprintf(args, sizeof(args), "\"pi\":\"%04X\"", 0x6000 + n);
			run("tx/ch0/rds.network_remove", args);
		}
	}
	check(ok(run("tx/ch0/rds.network_remove", "\"pi\":\"5678\"")) && ok(run("tx/ch0/rds.network_remove", "\"pi\":\"5679\"")) && !strcmp(get("tx/ch0/rds.networks"), "[]"), "none any more");
	check(ok(set("tx/ch0/rds.ert", "\"abc\"")) && ok(set("tx/ch0/rds.ert", "\"\"")), "now it is taken");

	/* another station on the same frequency */
	{
		char clock[40];
		int i, wrong = 0, name;

		/* all that belongs to a station */
		check(ok(ask("{\"op\":\"set\",\"addr\":\"sdr/tx/ch0/rds\",\"values\":{\"text\":\"OLD TEXT\",\"ptyn\":\"Caf\u00e9\",\"ecc\":\"E4\",\"language\":9,\"item\":\"24 18:30\",\"music\":false,\"compressed\":true,\"stereo\":true}}")), "a station with all of it");
		on_air(25.0, 0.0);
		check(!strcmp(get("rx/ch0/rds.text"), "\"OLD TEXT\"") && !strcmp(get("rx/ch0/rds.ptyn"), "\"Caf\303\251\"") && !strcmp(get("rx/ch0/rds.ecc"), "\"E4\"") && !strcmp(get("rx/ch0/rds.language"), "9")
		   && !strcmp(get("rx/ch0/rds.item"), "\"24 18:30\"") && !strcmp(get("rx/ch0/rds.music"), "false") && !strcmp(get("rx/ch0/rds.compressed"), "true") && !strcmp(get("rx/ch0/rds.stereo"), "true"), "received");
		rx.rds_dec.ct_valid = 1;
		snprintf(clock, sizeof(clock), "%s", get("rx/ch0/rds.clock"));
		check(strcmp(clock, "null"), "with its clock");
		check(ok(set("tx/ch0/rds.text", "\"\"")) && ok(run("tx/ch0/rds.network", "\"pi\":\"5678\",\"name\":\"NEW ONE\"")), "a network");

		check(ok(ask("{\"op\":\"set\",\"addr\":\"sdr/tx/ch0/rds\",\"values\":{\"pi\":\"D3C3\",\"ps\":\"OTHER 99\"}}")), "PI and name change");
		for (i = 0; i < 80; i++) {
			on_air(0.05, 0.0);
			name = !strcmp(get("rx/ch0/rds.ps"), "\"OTHER 99\"");
			wrong += !strcmp(get("rx/ch0/rds.pi"), "\"D3C3\"") && (strstr(get("rx/ch0/rds.networks"), "6B01") || strstr(get("rx/ch0/rds.text"), "OLD") || !strcmp(get("rx/ch0/rds.clock"), clock));
			wrong += !strcmp(get("rx/ch0/rds.pi"), "\"D3C3\"") && !name && strcmp(get("rx/ch0/rds.ps"), "\"\"");
		}
		check(!wrong && name, "the new PI is never shown with the old name or a mixed one, nor the old networks, text and clock");
		on_air(15.0, 0.0);
		check(!strncmp(get("rx/ch0/rds.networks"), "[{\"pi\":\"5678\",\"name\":\"NEW ONE\"", 30) && !strstr(get("rx/ch0/rds.networks"), "},{"), "only its own network");
		run("tx/ch0/rds.network_remove", "\"pi\":\"5678\"");
		check(ok(ask("{\"op\":\"set\",\"addr\":\"sdr/tx/ch0/rds\",\"values\":{\"pi\":\"D3C2\",\"ps\":\"R\u00e4dio 7\"}}")), "and back");
		on_air(4.0, 0.0);
	}

	/* 2018-04-24 01:33 UTC in a zone seven hours behind, and one ahead */
	rx.rds_dec.ct_valid = 1;
	rx.rds_dec.ct_utc_timestamp = 1524533580;
	rx.rds_dec.ct_offset = -14;
	check(!strcmp(get("rx/ch0/rds.clock"), "1524533580") && !strcmp(get("rx/ch0/rds.clock_offset"), "-7"), "date and time of the station");
	rx.rds_dec.ct_offset = 11;
	check(!strcmp(get("rx/ch0/rds.clock"), "1524533580") && !strcmp(get("rx/ch0/rds.clock_offset"), "5.5"), "with half an hour");

	/* a running name */
	check(refused(set("tx/ch0/rds.run_text", "\"SHORT\""), "EINVAL"), "a text that fits is refused as a running one");
	check(ok(ask("{\"op\":\"set\",\"addr\":\"sdr/tx/ch0/rds\",\"values\":{\"run_text\":\"HOT HITS|R\u00e4dio 7|98.5\",\"run_mode\":\"page\",\"run_repeat\":3}}"))
	   && !strcmp(get("tx/ch0/rds.dynamic_ps"), "true") && !strcmp(get("tx/ch0/rds.ps_now"), "\"HOT HITS\""), "pages in the service name");
	check(!strncmp(get("tx/ch0/rds.ps"), "\"R\303\244dio 7", 9), "the name itself is still known");
	{
		int i, seen = 0;

		for (i = 0; i < 60; i++) {
			on_air(0.25, 0.0);
			seen |= !strncmp(get("rx/ch0/rds.ps"), "\"HOT HITS", 9) ? 1 : !strncmp(get("rx/ch0/rds.ps"), "\"98.5", 5) ? 2 : 0;
		}
		check(seen == 3, "the pages arrive");
	}
	check(refused(set("tx/ch0/rds.run_text", "\"HOT HITS|too long a page\""), "EINVAL") && !strcmp(get("tx/ch0/rds.dynamic_ps"), "true"), "a page that does not fit");
	/* as a preset sets it */
	rds_enc_set_dynamic_ps(&tx.rds_enc, "||||||||\nOSMO FM\n||||||||", RDS_DPS_PAGE, 1, '\n');
	check(ok(set("tx/ch0/rds.run_repeat", "4")) && tx.rds_enc.ps_dyn_page_count == 3 && !memcmp(tx.rds_enc.ps_dyn_pages[1], "OSMO FM ", 8)
	   && tx.rds_enc.ps_dyn_repeat == 4, "pages separated by line feeds stay when the repeat changes");
	check(ok(set("tx/ch0/rds.pty", "12")) && !strcmp(get("tx/ch0/rds.dynamic_ps"), "true"), "another setting leaves it running");
	check(ok(set("tx/ch0/rds.run_text", "\"\"")) && !strcmp(get("tx/ch0/rds.dynamic_ps"), "false") && !strncmp(get("tx/ch0/rds.ps_now"), "\"R\303\244dio 7", 9), "ended, the name is back");
	check(ok(ask("{\"op\":\"set\",\"addr\":\"sdr/tx/ch0/rds\",\"values\":{\"run_text\":\"NOW PLAYING\",\"run_mode\":\"scroll\"}}")) && ok(set("tx/ch0/rds.ps", "\"RADIO 8\""))
	   && !strcmp(get("tx/ch0/rds.dynamic_ps"), "false") && !strcmp(get("tx/ch0/rds.run_text"), "\"\""), "another name ends it too");
	test_traffic();
	stop();
}

/* the group 7A calls that the receiver has got */
static struct { uint32_t address; char text[100]; } calls[20];
static int calls_n;

/* what the station itself does with a received call */
static void (*station_received)(const rds_paging_rx_msg_t *msg, void *arg);
static void *station_arg;

static void received(const rds_paging_rx_msg_t *msg, void __attribute__((unused)) *arg)
{
	station_received(msg, station_arg);
	if (calls_n == 20)
		return;
	calls[calls_n].address = msg->address;
	snprintf(calls[calls_n++].text, sizeof(calls[0].text), "%.*s", msg->len, msg->text);
}

static int call(uint32_t address, const char *text)
{
	int i, n = 0;

	for (i = 0; i < calls_n; i++)
		n += calls[i].address == address && !strcmp(calls[i].text, text);
	return n;
}

static const char *page(const char *args)
{
	return run("tx/ch0/rds.page", args);
}

static void test_paging(void)
{
	static radio_t second;
	radio_opts_t opts;
	char many[100];
	int i, n;

	printf("RDS paging:\n");
	if (start(480000, 15000.0, 75000.0, 1) < 0) {
		check(0, "start");
		return;
	}
	check(refused(page("\"to\":\"200078\""), "ENODEV") && !get("tx/ch0/rds/queue.waiting")[0], "refused while paging is off");
	stop();

	paging = 1;
	radio_opts_init(&opts);
	opts.tx = 1;
	opts.rx = 0;
	if (start(480000, 15000.0, 75000.0, 1) < 0
	 || radio_init(&second, rate * BLOCK_S, rate, 101e6, NULL, NULL, NULL, NULL, MODULATION_FM, 15000.0, 75000.0, 1.0, 50.0, 1.0, 1, 1, 0, 0, 0, 0, 0, 0, &opts) < 0) {
		check(0, "start");
		return;
	}
	rds_enc_paging_set_enabled(&second.rds_enc, 1);
	check(radio_control_add(1, &second, NULL, 0, 1) == 0, "a second station");
	rds_decoder_set_paging(&rx.rds_dec, RDS_RX_PAGING_ON);
	station_received = rx.rds_app.paging_callback;
	station_arg = rx.rds_app.paging_callback_arg;
	rds_rx_app_set_paging_callback(&rx.rds_app, received, NULL);
	on_air(2.0, 0.0);
	check(strstr(page("\"to\":\"200078\",\"text\":\"R\303\244dio $1 <0x41>\",\"repeat\":1,\"interval\":2.5"), "\"result\":{\"msg\":1}") != NULL, "a text is taken");
	check(!strcmp(get("tx/ch0/rds/queue/1.text"), "\"R\303\244dio $1 <0x41>\""), "its text as it was given");
	check(!strcmp(get("tx/ch0/rds/queue/1.to"), "\"200078\"") && !strcmp(get("tx/ch0/rds/queue/1.type"), "\"ALPHA\"")
	   && !strcmp(get("tx/ch0/rds/queue/1.state"), "\"sending\"") && !strcmp(get("tx/ch0/rds/queue/1.repeat"), "1"), "and is sent at once");
	check(refused(run("tx/ch0/rds/queue/1.cancel", ""), "EBUSY"), "while it is sent it cannot be cancelled");
	check(strstr(page("\"to\":\"5\",\"text\":\"0123456789\""), "\"msg\":2") && !strcmp(get("tx/ch0/rds/queue/2.type"), "\"NUM10\"")
	   && !strcmp(get("tx/ch0/rds/queue/2.state"), "\"waiting\""), "digits are a numeric message, it waits");
	check(ok(page("\"to\":\"6\",\"text\":\"never\"")) && ok(run("tx/ch0/rds/queue/3.cancel", "")) && !strcmp(get("tx/ch0/rds/queue.waiting"), "2")
	   && !strcmp(get("tx/ch0/rds/queue.cancelled"), "1"), "one that waits is cancelled");
	check(strstr(run("tx/ch1/rds.page", "\"to\":\"7\",\"type\":\"tone\""), "\"msg\":1}") && !strcmp(get("tx/ch1/rds/queue.waiting"), "1")
	   && !strcmp(get("tx/ch0/rds/queue.taken"), "3"), "the second station has a queue of its own");
	ask("{\"op\":\"subscribe\",\"addr\":\"sdr/rx/ch0/rds\",\"every\":1000}");
	on_air(11.0, 0.0);
	{
		const char *events = ask("{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx/ch0/rds\"}");

		check(strstr(events, "\"addr\":\"sdr/rx/ch0/rds.received\"") && strstr(events, "\"values\":{\"to\":\"200078\",\"type\":\"ALPHA\",\"text\":\"R\303\244dio $1 A\"")
		   && strstr(events, "{\"to\":\"000005\",\"type\":\"NUM10\",\"text\":\"0123456789\""), "events for the calls, the text in UTF-8");
	}
	check(call(200078, "R\221dio \2531 A") >= 1, "the text arrives in the code of the pager");
	check(call(5, "0123456789") == 1 && !call(6, "never"), "the digits arrive, the cancelled one does not");

	check(refused(page("\"to\":\"1000000\""), "ERANGE"), "an address out of range is refused");
	check(refused(page("\"to\":\"20-78\""), "EINVAL") && refused(page("\"to\":\"1\",\"type\":\"numeric\",\"text\":\"12x\""), "invalid character")
	   && refused(page("\"to\":\"1\",\"text\":\"\343\203\251\""), "no code") && refused(page("\"to\":\"1\",\"type\":\"tone\",\"text\":\"x\""), "EINVAL")
	   && refused(page("\"to\":\"1\",\"type\":\"intl15\",\"text\":\"12\""), "cc=NNN") && refused(page("\"to\":\"1\",\"text\":\"x\",\"repeat\":15"), "ERANGE"),
	      "calls that cannot be sent are refused, with the reason");
	{
		const rds_paging_msg_t *m;

		check(refused(page("\"to\":\"1\",\"priority\":\"urgent\""), "EINVAL"), "a priority that does not exist is refused");
		/* the repeat of the first call, then an empty queue: the next call is sent at once */
		run("tx/ch0/rds/queue/1.cancel", "");
		for (i = 0; i < 200 && (tx.rds_tx_app.paging_queue.queue_head || tx.rds_enc.paging.tx_msg); i++)
			on_air(0.1, 0.0);
		page("\"to\":\"10\",\"text\":\"sent\"");
		page("\"to\":\"11\",\"text\":\"normal\"");
		page("\"to\":\"12\",\"text\":\"high\",\"priority\":\"high\",\"repeat\":1,\"interval\":600");
		snprintf(many, sizeof(many), "13,alpha,priority=high,second");
		rds_page_line(&tx.rds_tx_app, many);
		snprintf(many, sizeof(many), "14,alpha,priority=normal,last");
		rds_page_line(&tx.rds_tx_app, many);
		m = tx.rds_tx_app.paging_queue.queue_head;
		check(m && m->address == 12 && m->next && m->next->address == 13 && m->next->next && m->next->next->address == 11
		   && m->next->next->next && m->next->next->next->address == 14 && tx.rds_tx_app.paging_queue.queue_tail == m->next->next->next,
		   "calls with priority go to the top in their order, behind the one that is sent");
		for (i = 0; i < 100 && (m = tx.rds_tx_app.paging_queue.queue_head) && m->address != 11; i++)
			on_air(0.1, 0.0);
		m = tx.rds_tx_app.paging_queue.queue_tail;
		check(m && tx.rds_tx_app.paging_queue.queue_head->address == 11 && m->address == 12 && m->is_repeat, "the repeat of one waits at the end");
		on_air(12.0, 0.0);
		check(!strcmp(get("tx/ch0/rds/queue.waiting"), "1") && call(12, "high") == 1 && call(13, "second") == 1 && call(11, "normal") == 1,
		      "the others are sent before it");
		check(m && rds_pages.cancel((void *)m, many, sizeof(many)) == 0, "it is cancelled");
	}
	n = tx.rds_tx_app.paging_queue.queue_count;
	for (i = n; i < RDS_PAGING_QUEUE_MAX + 1; i++) {
		snprintf(many, sizeof(many), "\"to\":\"%d\",\"text\":\"wait\"", i);
		if (!ok(page(many)))
			break;
	}
	check(refused(page("\"to\":\"1\",\"text\":\"x\""), "ENOSPC"), "a full queue refuses");
	/* the repeat of the first call holds the others back */
	run("tx/ch0/rds/queue/1.cancel", "");
	for (i = 0; i < 100 && !tx.rds_enc.paging.tx_msg; i++)
		on_air(0.1, 0.0);
	check(tx.rds_enc.paging.tx_msg != NULL, "one is on the air");
	stop();
	check(!tx.rds_tx_app.pages.waiting && !tx.rds_tx_app.pages.offered, "the end of the station takes all of them from the control socket");
	radio_exit(&second);
	paging = 0;
}

/*
 * What is changed while the program runs gives the same samples as a station that was started so
 */

typedef struct tapped {
	sample_t	audio[2][48000];
	int		n;
} tapped_t;

static void tap(void *arg, int audio, sample_t **samples, int num)
{
	tapped_t *t = arg;

	if (!audio || t->n + num > 48000)
		return;
	memcpy(t->audio[0] + t->n, samples[0], num * sizeof(sample_t));
	memcpy(t->audio[1] + t->n, samples[1] ? samples[1] : samples[0], num * sizeof(sample_t));
	t->n += num;
}

static int station(radio_t *radio, int send, int stereo, double emphasis, int cycle)
{
	radio_opts_t opts;
	int samplerate = stereo ? 480000 : 48000;

	radio_opts_init(&opts);
	opts.tx = send;
	opts.rx = !send;
	opts.tx_ctl.always = 1;
	opts.tx_test_signal = cycle;
	return radio_init(radio, samplerate * BLOCK_S, samplerate, 100e6, NULL, send ? NULL : "/dev/null", NULL, NULL, MODULATION_FM,
			  stereo ? 15000.0 : 3000.0, stereo ? 75000.0 : 2500.0, 1.0, emphasis, 1.0, stereo, 0, 0, 0, 0, 0, 0, 0, &opts);
}

/* a receiver started with one time constant and switched to another, and one started with that */
static void compare_deemphasis(int stereo, double from, double to, double at)
{
	static radio_t sender, switched, started;
	static tapped_t a, b;
	static float iq[2 * 48000];
	int num = (stereo ? 480000 : 48000) * BLOCK_S, i, n;
	double most = 0.0, peak = 0.0;
	char what[100];

	if (station(&sender, 1, stereo, 50.0, 0) < 0 || station(&switched, 0, stereo, from, 0) < 0 || station(&started, 0, stereo, to, 0) < 0) {
		check(0, "stations");
		return;
	}
	a.n = b.n = 0;
	switched.rx_tap = started.rx_tap = tap;
	switched.rx_tap_arg = &a;
	started.rx_tap_arg = &b;
	for (i = 0; i < 0.8 / BLOCK_S; i++) {
		static float copy[2 * 48000];

		if (i == (int)lrint(at / BLOCK_S))
			radio_set_deemphasis(&switched, to);
		n = radio_tx(&sender, iq, num);
		memcpy(copy, iq, sizeof(float) * 2 * n);
		radio_rx(&switched, iq, n);
		radio_rx(&started, copy, n);
	}
	/* later than at the start: the same but for a rest of what was before */
	for (i = (at > 0.0) ? a.n * 3 / 4 : 0; i < a.n; i++) {
		most = fmax(most, fmax(fabs(a.audio[0][i] - b.audio[0][i]), fabs(a.audio[1][i] - b.audio[1][i])));
		peak = fmax(peak, fabs(b.audio[0][i]));
	}
	snprintf(what, sizeof(what), "%s: de-emphasis %.0f us changed to %.0f us after %.1f s", stereo ? "stereo" : "two-way", from, to, at);
	if (at > 0.0)
		printf("      difference %.1e of %.2f\n", most, peak);
	check(a.n > 30000 && a.n == b.n && peak > 0.05 && most <= (at > 0.0 ? 1e-4 * peak : 0.0) && switched.rx_level_gain == started.rx_level_gain
	   && switched.rx_sql.k_audio == started.rx_sql.k_audio, what);
	radio_exit(&sender);
	radio_exit(&switched);
	radio_exit(&started);
}

/* 7 s: silence and the first seconds of 1 kHz in the cycle */
static void compare_test_signal(int cycle)
{
	static radio_t switched, started;
	static float a[2 * 48000], b[2 * 48000];
	int num = 48000 * BLOCK_S, i, n, same = 1;
	double sum = 0.0;

	if (station(&switched, 1, 0, 50.0, !cycle) < 0 || station(&started, 1, 0, 50.0, cycle) < 0) {
		check(0, "stations");
		return;
	}
	radio_set_test_signal(&switched, cycle ? RADIO_TEST_CYCLE : RADIO_TEST_TONE);
	for (i = 0; i < 7.0 / BLOCK_S; i++) {
		n = radio_tx(&switched, a, num);
		if (radio_tx(&started, b, num) != n || memcmp(a, b, sizeof(float) * 2 * n))
			same = 0;
		sum += fabs(a[2 * n - 1]);
	}
	check(same && sum > 1.0, cycle ? "the cycle instead of the tone" : "the tone instead of the cycle");
	radio_exit(&switched);
	radio_exit(&started);
}

static void test_changes(void)
{
	printf("Changed while running or started so:\n");
	compare_deemphasis(0, 50.0, 750.0, 0.0);
	compare_deemphasis(0, 50.0, 0.0, 0.0);
	compare_deemphasis(0, 0.0, 50.0, 0.0);
	compare_deemphasis(0, 50.0, 750.0, 0.3);
	compare_deemphasis(1, 50.0, 75.0, 0.0);
	compare_deemphasis(1, 50.0, 75.0, 0.3);
	compare_deemphasis(1, 75.0, 50.0, 0.3);
	compare_test_signal(0);
	compare_test_signal(1);
}

int main(void)
{
	logging_init();
	fm_init(0);
	am_init(0);
	snprintf(path, sizeof(path), "./test_radio_control_%d.sock", (int)getpid());
	test_search_channels();
	test_two_way();
	test_broadcast();
	test_paging();
	test_changes();
	fm_exit();
	am_exit();
	printf("\n%s\n", fails ? "FAILED" : "all passed");
	return fails ? 1 : 0;
}
