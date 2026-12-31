/* The operator's telephone (osmo-phone) against another Osmo-CC endpoint in this process, over their sockets:
 * calls in both directions, their ends, the control side, and the sound */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <osmocom/core/timer.h>
#include <osmocom/core/select.h>
#include <osmocom/cc/endpoint.h>
#include <osmocom/cc/g711.h>
#include <osmocom/cc/helper.h>
#include <osmocom/cc/message.h>
#include <osmocom/cc/rtp.h>
#include <osmocom/cc/session.h>
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../libcontrol/stream.h"
#include "../osmophone/phone.h"

static int fails, fd;
static osmo_cc_endpoint_t phone_ep, net_ep;

/* the last message to the network and what it had */
static uint32_t net_callref;
static int net_msg, net_msgs, net_cause;
static char net_caller[33], net_called[33];
static osmo_cc_session_t *net_session;
static osmo_cc_session_codec_t *net_codec;
/* the packets that came */
static int net_packets, net_loud;
static int16_t net_samples[16000];
static int net_num;

static double now = 1000.0;	/* the clock of the telephone (s) */

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static void swap_l16(uint8_t *src_data, int src_len, uint8_t **dst_data, int *dst_len, void *priv)
{
	uint16_t *dst = malloc(src_len);
	int i;

	(void)priv;
	if (!dst)
		return;
	for (i = 0; i < src_len / 2; i++)
		dst[i] = htons(((const uint16_t *)src_data)[i]);
	*dst_data = (uint8_t *)dst;
	*dst_len = src_len;
}

static struct osmo_cc_helper_audio_codecs codec_l16[] = {
	{ "L16", NULL, 8000, 1, swap_l16, swap_l16, NULL, NULL },
	{ NULL, NULL, 0, 0, NULL, NULL, NULL, NULL },
};
static struct osmo_cc_helper_audio_codecs codec_alaw[] = {
	{ "PCMA", NULL, 8000, 1, g711_encode_alaw, g711_decode_alaw, NULL, NULL },
	{ NULL, NULL, 0, 0, NULL, NULL, NULL, NULL },
};
static struct osmo_cc_helper_audio_codecs codec_other[] = {
	{ "GSM", NULL, 8000, 1, NULL, NULL, NULL, NULL },
	{ NULL, NULL, 0, 0, NULL, NULL, NULL, NULL },
};
static struct osmo_cc_helper_audio_codecs codec_ulaw_second[] = {
	{ "GSM", NULL, 8000, 1, NULL, NULL, NULL, NULL },
	{ "PCMU", NULL, 8000, 1, g711_encode_ulaw, g711_decode_ulaw, NULL, NULL },
	{ NULL, NULL, 0, 0, NULL, NULL, NULL, NULL },
};

/*
 * the network
 */

static void net_audio(struct osmo_cc_session_codec *codec, uint8_t marker, uint16_t sequence, uint32_t timestamp, uint32_t ssrc, uint8_t *payload, int payload_len)
{
	uint8_t *data = NULL;
	int len = 0, i;

	(void)marker; (void)sequence; (void)timestamp; (void)ssrc;
	codec->decoder(payload, payload_len, &data, &len, NULL);
	net_packets++;
	/* the least step of A-law is 8 */
	for (i = 0; i < len / 2; i++)
		net_loud += abs(((const int16_t *)data)[i]) > 8;
	net_loud += len != 320;
	if (net_num + len / 2 <= (int)(sizeof(net_samples) / sizeof(net_samples[0]))) {
		memcpy(net_samples + net_num, data, (size_t)len);
		net_num += len / 2;
	}
	free(data);
}

static void net_cc_msg(osmo_cc_endpoint_t *ep, uint32_t callref, osmo_cc_msg_t *msg)
{
	uint8_t type, plan, present, screen, location, isdn_cause, socket_cause;
	uint16_t sip_cause;

	(void)ep;
	net_callref = callref;
	net_msg = msg->type;
	net_msgs++;
	if (osmo_cc_get_ie_cause(msg, 0, &location, &isdn_cause, &sip_cause, &socket_cause) >= 0)
		net_cause = isdn_cause;
	if (msg->type == OSMO_CC_MSG_SETUP_REQ) {
		if (osmo_cc_get_ie_calling(msg, 0, &type, &plan, &present, &screen, net_caller, sizeof(net_caller)) < 0)
			net_caller[0] = '\0';
		if (osmo_cc_get_ie_called(msg, 0, &type, &plan, net_called, sizeof(net_called)) < 0)
			net_called[0] = '\0';
		net_codec = NULL;
		net_session = NULL;
		osmo_cc_helper_audio_accept(&net_ep.session_config, NULL, codec_l16, net_audio, msg, &net_session, &net_codec, 0);
	} else if (net_session) {
		osmo_cc_helper_audio_negotiate(msg, &net_session, &net_codec);
	}
	osmo_cc_free_msg(msg);
}

/* All messages between the two get through: each pass of select() takes one packet of a socket */
static void work(void)
{
	int i, busy;

	for (i = 0; i < 30; i++) {
		do {
			busy = osmo_cc_handle();
			busy |= osmo_select_main(1);
		} while (busy);
		phone_poll(now);
		control_poll(now += 0.006);
		usleep(300);
	}
}

static void net_send(uint32_t callref, osmo_cc_msg_t *msg)
{
	osmo_cc_ll_msg(&net_ep, callref, msg);
	work();
}

static void net_end(uint32_t callref, uint8_t type, int cause, int tone)
{
	osmo_cc_msg_t *msg = osmo_cc_new_msg(type);

	osmo_cc_add_ie_cause(msg, OSMO_CC_LOCATION_USER, cause, 0, 0);
	if (tone)
		osmo_cc_add_ie_progress(msg, OSMO_CC_CODING_ITU_T, OSMO_CC_LOCATION_USER, OSMO_CC_PROGRESS_INBAND_INFO_AVAILABLE);
	net_send(callref, msg);
}

/* A phone calls; the session of an earlier call is no longer used */
static uint32_t net_setup(const char *from, int present, struct osmo_cc_helper_audio_codecs *codecs)
{
	osmo_cc_msg_t *msg = osmo_cc_new_msg(OSMO_CC_MSG_SETUP_IND);
	uint32_t callref = osmo_cc_call_new(&net_ep)->callref;

	osmo_cc_add_ie_calling(msg, OSMO_CC_TYPE_SUBSCRIBER, OSMO_CC_PLAN_TELEPHONY, present, OSMO_CC_SCREEN_NETWORK, from);
	osmo_cc_add_ie_called(msg, OSMO_CC_TYPE_UNKNOWN, OSMO_CC_PLAN_TELEPHONY, "0123");
	osmo_cc_add_ie_bearer(msg, OSMO_CC_CODING_ITU_T, OSMO_CC_CAPABILITY_AUDIO, OSMO_CC_MODE_CIRCUIT);
	net_codec = NULL;
	net_session = osmo_cc_helper_audio_offer(&net_ep.session_config, NULL, codecs, net_audio, msg, 1);
	net_send(callref, msg);
	return callref;
}

static void net_forget_session(void)
{
	if (net_session)
		osmo_cc_free_session(net_session);
	net_session = NULL;
	net_codec = NULL;
}

/* An answer to the setup of the telephone, with the codec */
static void net_accept(uint32_t callref, uint8_t type)
{
	osmo_cc_msg_t *msg = osmo_cc_new_msg(type);

	osmo_cc_add_ie_sdp(msg, osmo_cc_session_send_answer(net_session));
	net_send(callref, msg);
}

/* Packets of a sine, 20 ms each, from sample number n on */
static void net_tone(double amplitude, double freq, int n, int packets)
{
	int16_t spl[160];
	uint8_t *payload;
	int i, len;

	for (; packets; packets--) {
		for (i = 0; i < 160; i++)
			spl[i] = lrint(amplitude * 32768.0 * sin(2.0 * M_PI * freq * (n + i) / 8000.0));
		net_codec->encoder((uint8_t *)spl, sizeof(spl), &payload, &len, NULL);
		osmo_cc_rtp_send_ts(net_codec, payload, len, 0, n / 160, n);
		free(payload);
		n += 160;
		osmo_select_main(1);
	}
	work();
}

/*
 * the control socket
 */

static const char *ask(const char *request)
{
	static char text[65536];
	ssize_t n;

	if (send(fd, request, strlen(request), 0) < 0 || send(fd, "\n", 1, 0) < 0)
		return "";
	work();
	n = recv(fd, text, sizeof(text) - 1, MSG_DONTWAIT);
	text[(n > 0) ? n : 0] = '\0';
	return text;
}

/* What was told without a question */
static const char *told(void)
{
	return ask("{\"op\":\"hello\"}");
}

static int is(const char *addr, const char *value)
{
	char request[100], expected[100];

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"phone/calls%s\"}", addr);
	snprintf(expected, sizeof(expected), "\"value\":%s}", value);
	return strstr(ask(request), expected) != NULL;
}

static int call_is(int call, const char *field, const char *value)
{
	char addr[60];

	snprintf(addr, sizeof(addr), "/%d.%s", call, field);
	return is(addr, value);
}

/* a number in a line, -1e9: not there or not known */
static double member(const char *line, const char *name)
{
	char key[40];
	const char *value;

	snprintf(key, sizeof(key), "\"%s\":", name);
	value = line ? strstr(line, key) : NULL;
	return (value && strncmp(value + strlen(key), "null", 4)) ? atof(value + strlen(key)) : -1e9;
}

static double call_value(int call, const char *field)
{
	char request[100];

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"phone/calls/%d.%s\"}", call, field);
	return member(ask(request), "value");
}

static double call_moment(int call, const char *field)
{
	return call_value(call, field) - (double)time(NULL);
}

static const char *act(int call, const char *action, const char *args)
{
	char request[120];

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"phone/calls/%d.%s\"%s}", call, action, args);
	return ask(request);
}

/* The number of the call, 0: refused */
static int dial(const char *args)
{
	char request[160];
	double call;

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"phone.call\",\"args\":{%s}}", args);
	call = member(ask(request), "call");
	return (call > 0.0) ? (int)call : 0;
}

/* Hold a stream of a call: its descriptor, -1: refused */
static int hold_stream(int call, const char *name)
{
	char request[100], text[1000], control[CMSG_SPACE(sizeof(int))];
	struct iovec part = { text, sizeof(text) };
	struct msghdr m = { .msg_iov = &part, .msg_iovlen = 1, .msg_control = control, .msg_controllen = sizeof(control) };
	const struct cmsghdr *c;
	int memory;

	snprintf(request, sizeof(request), "{\"op\":\"stream\",\"addr\":\"phone/calls/%d.%s\"}\n", call, name);
	if (send(fd, request, strlen(request), 0) < 0)
		return -1;
	work();
	if (recvmsg(fd, &m, MSG_DONTWAIT) <= 0 || !(c = CMSG_FIRSTHDR(&m)))
		return -1;
	memcpy(&memory, CMSG_DATA(c), sizeof(int));
	return memory;
}

/* Hold the received sound of a call and map it, 0: done */
static int open_stream(int call, stream_reader_t *r)
{
	int memory = hold_stream(call, "received"), rc;

	if (memory < 0)
		return -1;
	rc = stream_reader_open(r, memory);
	close(memory);
	return rc;
}

/* The same for the microphone */
static int open_microphone(int call, stream_writer_t *w)
{
	int memory = hold_stream(call, "microphone"), rate = 0, rc;

	if (memory < 0)
		return -1;
	rc = stream_writer_attach(w, memory, &rate);
	close(memory);
	return (rc == 0 && rate == 8000 && w->channels == 1) ? 0 : -1;
}

static void close_microphone(int call, stream_writer_t *w)
{
	char request[100];

	snprintf(request, sizeof(request), "{\"op\":\"unstream\",\"addr\":\"phone/calls/%d.microphone\"}", call);
	ask(request);
	stream_writer_close(w);
}

/*
 * the tests
 */

/* The number of samples that differ from what the codec makes of the sine, sample 0 is number n of it */
static int differing(const float *samples, int num, double amplitude, double freq, int n)
{
	int16_t spl;
	uint8_t *payload, *data;
	int i, len, wrong = 0;

	for (i = 0; i < num; i++) {
		spl = lrint(amplitude * 32768.0 * sin(2.0 * M_PI * freq * (n + i) / 8000.0));
		net_codec->encoder((uint8_t *)&spl, sizeof(spl), &payload, &len, NULL);
		net_codec->decoder(payload, len, &data, &len, NULL);
		memcpy(&spl, data, sizeof(spl));
		wrong += samples[i] != spl / 32768.0F;
		free(payload);
		free(data);
	}
	return wrong;
}

/* The amplitude of a frequency in the samples */
static double level(const float *samples, int num, double freq)
{
	double re = 0.0, im = 0.0;
	int i;

	for (i = 0; i < num; i++) {
		re += samples[i] * cos(2.0 * M_PI * freq * i / 8000.0);
		im += samples[i] * sin(2.0 * M_PI * freq * i / 8000.0);
	}
	return 2.0 * hypot(re, im) / num;
}

static void test_sound(int call, const char *what)
{
	static float samples[8000];
	stream_reader_t r;
	int wrong;
	size_t n;

	net_tone(0.1, 1000.0, 0, 5);
	if (open_stream(call, &r) < 0) {
		check(0, what);
		return;
	}
	check(r.rate == 8000 && r.channels == 1 && stream_read(&r, samples, 8000) == 0, "the stream, 8000 Hz mono, starts empty");
	net_tone(0.1, 1000.0, 1600, 20);
	n = stream_read(&r, samples, 8000);
	wrong = differing(samples, n, 0.1, 1000.0, 1600);
	printf("      %zu samples of a tone of 1000 Hz, 0.1 of full scale: level %.6f, %d differ from the codec's\n", n, level(samples, n, 1000.0), wrong);
	check(n == 3200 && wrong == 0, what);

	/* two packets are lost, then one comes twice */
	net_tone(0.1, 1000.0, 1600 + 22 * 160, 1);
	net_tone(0.1, 1000.0, 1600 + 22 * 160, 1);
	n = stream_read(&r, samples, 8000);
	check(n == 480 && samples[0] == 0.0 && samples[319] == 0.0 && differing(samples + 320, 160, 0.1, 1000.0, 1600 + 22 * 160) == 0,
	      "silence for lost packets, a late one is left out");
	stream_reader_close(&r);
}

/* The telephone dials, the phone rings, answers and hangs up */
static void test_dial(void)
{
	const char *got;
	uint32_t callref;
	int call, packets;

	check(strstr(ask("{\"op\":\"do\",\"addr\":\"phone.call\"}"), "EINVAL") && strstr(ask("{\"op\":\"do\",\"addr\":\"phone.call\",\"args\":{\"to\":\"5 5\"}}"), "EINVAL"),
	      "no call without a number");
	ask("{\"op\":\"subscribe\",\"addr\":\"phone/calls\",\"every\":1000}");
	call = dial("\"to\":\"5550101\",\"from\":\"100\"");
	callref = net_callref;
	check(call == 1 && net_msg == OSMO_CC_MSG_SETUP_REQ && !strcmp(net_called, "5550101") && !strcmp(net_caller, "100"), "a call to a phone: the network gets the numbers");
	check(call_is(call, "state", "\"setup\"") && call_is(call, "direction", "\"to_phone\"") && call_is(call, "caller", "\"100\"") && call_is(call, "called", "\"5550101\""),
	      "the call is shown");
	check(fabs(call_moment(call, "started_at")) < 5.0 && call_is(call, "answered_at", "null"), "its moments");
	check(strstr(act(call, "answer", ""), "EINVAL") != NULL, "it cannot be answered here");
	net_send(callref, osmo_cc_new_msg(OSMO_CC_MSG_ALERT_IND));
	check(strstr(told(), "\"phone/calls/1.state\"") && call_is(call, "state", "\"alerting\"") && net_packets == 0, "the phone rings: told at once, no sound yet");
	net_accept(callref, OSMO_CC_MSG_SETUP_CNF);
	check(call_is(call, "state", "\"active\"") && fabs(call_moment(call, "answered_at")) < 5.0 && net_msg == OSMO_CC_MSG_SETUP_COMP_REQ, "the phone answers, and is told that this has come");

	packets = net_packets;
	/* each work() is 30 passes of 6 ms */
	work(); work(); work(); work(); work();
	packets = net_packets - packets;
	printf("      %d packets in 0.9 s\n", packets);
	check(packets >= 44 && packets <= 46 && net_loud == 0, "silence is sent, 50 packets a second");
	now += 60.0;
	packets = net_packets;
	work();
	check(net_packets - packets <= 10, "after a stop of the program no burst follows");
	test_sound(call, "the tone arrives as it was sent (L16)");

	net_end(callref, OSMO_CC_MSG_REL_IND, 16, 0);
	got = strstr(told(), "\"phone/calls.ended\"");
	check(got && strstr(got, "\"call\":1,\"direction\":\"to_phone\",\"caller\":\"100\",\"called\":\"5550101\"") && member(got, "cause") == 16.0
	   && member(got, "duration") >= 0.0 && member(got, "duration") < 10.0 && strstr(got, "\"removed\",\"addr\":\"phone/calls/1\""),
	      "the phone hangs up: the end is told, the call is gone");
	check(!strstr(ask("{\"op\":\"list\"}"), "phone/calls/1\"") && is(".now", "0") && is(".last_cause", "16"), "no call is left");
	packets = net_packets;
	work();
	check(net_packets == packets, "no more sound is sent");
	net_forget_session();
}

/* How a dialled call can fail */
static void test_dial_failure(void)
{
	const char *got;
	uint32_t callref;
	int call, i;

	/* refused at once */
	call = dial("\"to\":\"5550102\"");
	check(call == 2 && net_caller[0] == '\0', "a call without a number of the caller");
	net_end(net_callref, OSMO_CC_MSG_REJ_IND, 1, 0);
	got = strstr(told(), "\"phone/calls.ended\"");
	check(got && member(got, "cause") == 1.0 && strstr(got, "\"answered_at\":null,\"duration\":null"), "refused at once, with its cause; never answered");
	net_forget_session();

	/* busy, with a tone that can be heard until the network ends it */
	call = dial("\"to\":\"5550103\"");
	callref = net_callref;
	net_accept(callref, OSMO_CC_MSG_PROC_IND);
	check(call_is(call, "state", "\"setup\""), "the network goes on with the call");
	test_sound(call, "a tone of the network before the answer is heard");
	net_end(callref, OSMO_CC_MSG_DISC_IND, 17, 1);
	check(call_is(call, "state", "\"disconnect\"") && !strstr(told(), "ended"), "busy with a tone: the call stays");
	for (i = 0; i < 20; i++)
		net_tone(0.1, 1000.0, (50 + i) * 160, 1);
	check(call_is(call, "state", "\"disconnect\""), "it stays as long as the tone comes, 3.6 s here");
	net_end(callref, OSMO_CC_MSG_REL_IND, 16, 0);
	/* 2.7 s without a packet */
	for (i = 0; i < 15; i++)
		work();
	got = strstr(told(), "\"phone/calls.ended\"");
	check(got && member(got, "cause") == 17.0, "its end has the cause of the tone");
	net_forget_session();

	/* the same, ended by the operator */
	call = dial("\"to\":\"5550103\"");
	callref = net_callref;
	net_end(callref, OSMO_CC_MSG_DISC_IND, 17, 1);
	net_msg = 0;
	check(member(strstr(act(call, "release", ""), "\"phone/calls.ended\""), "cause") == 17.0 && net_msg == OSMO_CC_MSG_REL_REQ, "the operator ends the tone");
	net_forget_session();

	/* a disconnect without a tone */
	dial("\"to\":\"5550104\"");
	callref = net_callref;
	net_msg = 0;
	net_end(callref, OSMO_CC_MSG_DISC_IND, 27, 0);
	got = strstr(told(), "\"phone/calls.ended\"");
	check(got && member(got, "cause") == 27.0 && net_msg == OSMO_CC_MSG_REL_REQ && net_callref == callref, "disconnected without a tone: released");
	net_forget_session();

	/* given up while the phone rings */
	call = dial("\"to\":\"5550105\"");
	callref = net_callref;
	net_send(callref, osmo_cc_new_msg(OSMO_CC_MSG_ALERT_IND));
	check(strstr(act(call, "release", ",\"args\":{\"cause\":31}"), "\"ok\":true") && net_callref == callref && net_msg == OSMO_CC_MSG_DISC_REQ && net_cause == 31,
	      "given up while it rings: the network is told");
	net_end(callref, OSMO_CC_MSG_REL_IND, 31, 0);
	net_forget_session();
	check(is(".now", "0"), "none is left");
}

/* A phone calls */
static void test_ring(void)
{
	const char *got;
	uint32_t callref;
	int call = 7, packets, i;

	net_msg = net_packets = 0;
	callref = net_setup("5550001", OSMO_CC_PRESENT_ALLOWED, codec_alaw);
	got = told();
	check(strstr(got, "\"added\",\"addr\":\"phone/calls/7\"") && strstr(got, "\"values\":{\"state\":\"alerting\",\"direction\":\"from_phone\",\"caller\":\"5550001\",\"called\":\"0123\""),
	      "a phone calls: told at once");
	check(net_msg == OSMO_CC_MSG_ALERT_REQ && net_callref == callref, "the phone gets alerting");
	for (i = 0; i < 20; i++)
		work();
	check(call_is(call, "state", "\"alerting\"") && call_is(call, "answered_at", "null") && net_packets == 0, "it rings on, nothing answers it");
	net_msg = 0;
	check(strstr(act(call, "answer", ""), "\"ok\":true") && net_msg == OSMO_CC_MSG_SETUP_RSP && net_codec, "answered: the phone gets the answer with the codec");
	net_send(callref, osmo_cc_new_msg(OSMO_CC_MSG_SETUP_COMP_IND));
	check(call_is(call, "state", "\"active\"") && strstr(act(call, "answer", ""), "EINVAL"), "active, it cannot be answered again");
	packets = net_packets;
	work(); work(); work(); work(); work();
	check(net_packets - packets >= 44 && net_packets - packets <= 46 && net_loud == 0, "silence is sent (PCMA)");
	test_sound(call, "the tone arrives as it was sent (PCMA)");
	check(strstr(act(call, "release", ",\"args\":{\"cause\":200}"), "\"error\"") && call_is(call, "state", "\"active\""), "a cause that does not exist is refused");
	net_msg = net_cause = 0;
	got = strstr(act(call, "release", ""), "\"phone/calls.ended\"");
	check(got && member(got, "cause") == 16.0 && net_msg == OSMO_CC_MSG_DISC_REQ && net_cause == 16, "released: the phone is told");
	net_end(callref, OSMO_CC_MSG_REL_IND, 16, 0);
	net_forget_session();

	/* refused */
	callref = net_setup("5550002", OSMO_CC_PRESENT_RESTRICTED, codec_l16);
	call = 8;
	check(call_is(call, "caller", "\"\""), "a caller who hides the number");
	act(call, "release", ",\"args\":{\"cause\":17}");
	check(net_msg == OSMO_CC_MSG_DISC_REQ && net_cause == 17 && is(".last_cause", "17"), "refused as busy while it rings");
	net_end(callref, OSMO_CC_MSG_REL_IND, 17, 0);
	net_forget_session();

	/* the caller gives up */
	callref = net_setup("5550003", OSMO_CC_PRESENT_ALLOWED, codec_l16);
	net_end(callref, OSMO_CC_MSG_REL_IND, 16, 0);
	got = strstr(told(), "\"phone/calls.ended\"");
	check(got && member(got, "call") == 9.0 && strstr(got, "\"answered_at\":null") && is(".now", "0"), "the caller gives up");
	net_forget_session();

	/* a codec that is not known here */
	net_msg = 0;
	net_setup("5550004", OSMO_CC_PRESENT_ALLOWED, codec_other);
	check(net_msg == OSMO_CC_MSG_REJ_REQ && net_cause == 47 && is(".now", "0"), "a call with another codec is refused");
	net_forget_session();

	/* PCMU behind a codec that is not known here */
	callref = net_setup("5550005", OSMO_CC_PRESENT_ALLOWED, codec_ulaw_second);
	/* the refused one was number 10 */
	call = 11;
	act(call, "answer", "");
	net_send(callref, osmo_cc_new_msg(OSMO_CC_MSG_SETUP_COMP_IND));
	check(net_codec && !strcmp(net_codec->payload_name, "PCMU"), "of two codecs the known one is taken");
	if (net_codec)
		test_sound(call, "the tone arrives as it was sent (PCMU)");
	net_end(callref, OSMO_CC_MSG_REL_IND, 16, 0);
	net_forget_session();
	check(is(".now", "0"), "none is left");
}

/* Samples of a sine into the microphone, from number n on */
static void speak(stream_writer_t *w, double amplitude, double freq, int n, int num)
{
	float samples[160];
	int i;

	for (i = 0; i < num; i++)
		samples[i] = (float)(amplitude * sin(2.0 * M_PI * freq * (n + i) / 8000.0));
	stream_write(w, samples, (size_t)num);
}

/* Some time of the telephone without waiting, its packets are taken */
static void pass(double seconds)
{
	now += seconds;
	phone_poll(now);
	while (osmo_select_main(1))
		;
}

/* What the phone got: num samples of the sine from number 1 on, silence before and after them */
static int heard_sine(int num)
{
	static float samples[16000];
	int i, begin, loud = 0;

	/* the least step of A-law is 8 */
	for (begin = 0; begin < net_num && abs(net_samples[begin]) <= 8; begin++)
		;
	if (begin + num > net_num)
		return 0;
	for (i = 0; i < num; i++)
		samples[i] = (float)net_samples[begin + i] / 32768.0F;
	for (i = begin + num; i < net_num; i++)
		loud += abs(net_samples[i]) > 8;
	return !loud && differing(samples, num, 0.1, 1000.0, 1) == 0;
}

/*
 * The clock of the client is not the one of the telephone. Each sample is its number, so its age is known when the
 * phone gets it.
 */
static void test_clock(int call, double speed, int block, int late, const char *what)
{
	const double length = 40.0;
	double begun;
	uint64_t written = 0, due, number, last = 0;
	double age, longest = 0.0, shortest = 1.0;
	double dropped, filled;
	int k, gaps = 0, back = 0, missing = 0;
	stream_writer_t w;
	float samples[400];

	if (open_microphone(call, &w) < 0) {
		check(0, what);
		return;
	}
	dropped = call_value(call, "microphone_dropped");
	filled = call_value(call, "microphone_filled");
	net_num = 0;
	begun = now;
	while (now - begun < length) {
		/* late: each block comes up to so many samples after its time */
		due = (uint64_t)((now - begun) * 8000.0 * speed);
		while (written + (uint64_t)block + (late ? (uint64_t)(written / (uint64_t)block * 7919 % (uint64_t)late) : 0) <= due) {
			for (k = 0; k < block; k++)
				samples[k] = (float)((written + (uint64_t)k) % 32767 + 1) / 32768.0F;
			stream_write(&w, samples, (size_t)block);
			written += (uint64_t)block;
		}
		pass(0.005);
		for (k = 0; k < net_num; k++) {
			if (!net_samples[k]) {
				gaps += last > 0;
				continue;
			}
			number = written - 1 - (written - 1 + 32767 - (uint64_t)(net_samples[k] - 1)) % 32767;
			/* from its own time to the one when its packet is sent (s) */
			age = now - begun - (double)number / (8000.0 * speed);
			longest = (age > longest) ? age : longest;
			shortest = (age < shortest) ? age : shortest;
			back += last && number + 1 <= last;
			missing += last ? (int)(number - last) : 0;
			last = number + 1;
		}
		net_num = 0;
	}
	/* released first: what is asked for takes time, in which nothing comes */
	close_microphone(call, &w);
	dropped = call_value(call, "microphone_dropped") - dropped;
	filled = call_value(call, "microphone_filled") - filled;
	printf("      speed %.2f, parts of %d ms%s, %.0f s: age of a sample %.0f to %.0f ms, %.0f dropped, %.0f filled; the phone misses %d, has %d of silence\n",
	       speed, block / 8, late ? " that come late" : "", length, shortest * 1e3, longest * 1e3, dropped, filled, missing, gaps);
	/* the buffer of 120 ms, a part and a packet */
	check(longest <= 0.120 + block / 8000.0 + late / 8000.0 + 0.005 && !back && missing == (int)dropped && gaps == (int)filled
	   && ((speed > 1.0) ? dropped > 0 : dropped == 0) && ((speed < 1.0) ? filled > 0 : filled == 0), what);
	net_num = 0;
}

/* The sound of a client to the phone */
static void test_microphone(struct osmo_cc_helper_audio_codecs *codecs, int call)
{
	const char *got;
	stream_writer_t w;
	uint32_t callref;
	int i, n = 1;

	printf("      %s\n", codecs->payload_name);
	callref = net_setup("5550001", OSMO_CC_PRESENT_ALLOWED, codecs);
	net_packets = net_num = net_loud = 0;
	check(open_microphone(call, &w) == 0, "the microphone of a call that rings");
	for (i = 0; i < 100; i++) {
		speak(&w, 0.1, 1000.0, n, 160);
		pass(0.020);
	}
	check(net_packets == 0, "nothing is sent before the answer");
	act(call, "answer", "");
	net_send(callref, osmo_cc_new_msg(OSMO_CC_MSG_SETUP_COMP_IND));
	check(net_packets > 0 && net_loud == 0 && call_is(call, "microphone_dropped", "0") && call_is(call, "microphone_filled", "0"), "and nothing of it after the answer");

	net_num = 0;
	for (i = 0; i < 50; i++, n += 160) {
		speak(&w, 0.1, 1000.0, n, 160);
		pass(0.020);
	}
	close_microphone(call, &w);
	work();
	check(heard_sine(50 * 160), "a second of a tone: each sample as the codec makes it, all to the last one, then silence");
	check(call_is(call, "microphone_dropped", "0") && call_is(call, "microphone_filled", "0"), "none dropped, none filled");

	net_num = 0;
	check(open_microphone(call, &w) == 0, "held again");
	speak(&w, 0.1, 1000.0, 1, 160);
	work();
	check(!heard_sine(160), "less than the target waits");
	close_microphone(call, &w);
	check(heard_sine(160), "until the client goes, then it is sent");

	if (codecs == codec_l16) {
		test_clock(call, 1.00, 80, 0, "the same clock");
		test_clock(call, 1.00, 160, 160, "the same clock, parts of 20 ms up to 20 ms late");
		test_clock(call, 1.01, 80, 0, "a client that is 1 percent fast");
		test_clock(call, 0.99, 80, 0, "a client that is 1 percent slow");
	}

	check(open_microphone(call, &w) == 0, "held at the end of the call");
	got = act(call, "release", "");
	check(strstr(got, "\"event\":\"stream_ended\"") && strstr(got, ".microphone\""), "the client is told");
	stream_writer_close(&w);
	net_end(callref, OSMO_CC_MSG_REL_IND, 16, 0);
	net_forget_session();
}

/* More calls than there is room for */
static void test_limit(void)
{
	osmo_cc_session_t *sessions[PHONE_CALLS_MAX];
	const char *got;
	int i, n = 0;

	for (i = 0; i < PHONE_CALLS_MAX; i++) {
		net_setup("5550001", OSMO_CC_PRESENT_ALLOWED, codec_l16);
		sessions[i] = net_session;
		n += net_msg == OSMO_CC_MSG_ALERT_REQ;
	}
	check(n == PHONE_CALLS_MAX && is(".now", "8"), "eight calls at the same time");
	net_msg = 0;
	net_setup("5550009", OSMO_CC_PRESENT_ALLOWED, codec_l16);
	check(net_msg == OSMO_CC_MSG_REJ_REQ && net_cause == 17, "the ninth is busy");
	net_forget_session();
	got = ask("{\"op\":\"do\",\"addr\":\"phone.call\",\"args\":{\"to\":\"5550101\"}}");
	check(strstr(got, "EBUSY") && is(".now", "8"), "and none can be dialled");
	check(strstr(told(), "\"calls\":8") != NULL, "hello tells the limit");

	net_msgs = 0;
	phone_release_all();
	work();
	check(net_msgs == PHONE_CALLS_MAX && net_msg == OSMO_CC_MSG_DISC_REQ && is(".now", "0"), "the end of the program ends all");
	for (i = 0; i < PHONE_CALLS_MAX; i++)
		osmo_cc_free_session(sessions[i]);
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_phone.sock" };
	char local[40], remote[40];
	const char *phone_args[2] = { local, remote }, *net_args[1] = { remote };
	int port = 34000 + 2 * (getpid() % 5000);

	logging_init();
	g711_init();
	/* the network is there first, the telephone attaches to it */
	snprintf(remote, sizeof(remote), "local 127.0.0.1:%d", port);
	if (osmo_cc_new(&net_ep, OSMO_CC_VERSION, "net", OSMO_CC_LOCATION_USER, net_cc_msg, NULL, NULL, 1, net_args) != 0)
		return 1;
	snprintf(remote, sizeof(remote), "remote 127.0.0.1:%d", port);
	snprintf(local, sizeof(local), "local 127.0.0.1:%d", port + 1);
	if (osmo_cc_new(&phone_ep, OSMO_CC_VERSION, "phone", OSMO_CC_LOCATION_USER, phone_cc_msg, NULL, NULL, 2, phone_args) != 0)
		return 1;
	phone_start(&phone_ep);
	check(control_start("test", "1", "./test_phone.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (fd < 0 || connect(fd,(struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;
	work();
	check(is(".now", "0") && is(".last_cause", "0"), "no calls");

	test_dial();
	test_dial_failure();
	test_ring();
	test_microphone(codec_l16, 12);
	test_microphone(codec_alaw, 13);
	test_limit();

	phone_stop();
	check(strstr(told(), "\"components\":[\"program\"]") != NULL, "nothing is left at the end");
	control_stop();
	close(fd);
	osmo_cc_delete(&phone_ep);
	osmo_cc_delete(&net_ep);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
