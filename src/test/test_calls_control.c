/* The calls of a network on the control socket, made through the call control with a fixed network and phones
 * that only note what they are told */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <osmocom/core/timer.h>
#include <osmocom/core/select.h>
#include <osmocom/cc/endpoint.h>
#include <osmocom/cc/helper.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../libmobile/call.h"
#include "../libmobile/console.h"
#include "../libmobile/sender.h"
#include "../libmobile/calls_control.h"
#include "../libecho/suppressor.h"
#include "../libfm/fm.h"

extern osmo_cc_endpoint_t *ep;

static int fails, fd;
static int net_callref, net_msg, net_cause;		/* the last message to the fixed network, which libosmo-cc gives a disconnect before a release */
static int phone_callref, phone_released, phone_cause;	/* the last call to a phone, the last release */

/* the radio channel that is receiving */
sender_t *sender_receiving;

/* every number is a phone's, no echo suppressor */
echo_suppressor_config_t echo_suppressor_config;
const char *(*mobile_number_check_valid)(const char *);
const char *mobile_number_remove_prefix(const char *number) { return number; }
const char *mobile_number_check_length(const char *number) { (void)number; return NULL; }
const char *mobile_number_check_digits(const char *number) { (void)number; return NULL; }

/* the phones */
int call_down_setup(int callref, const char *caller_id, enum number_type caller_type, const char *dialing)
{
	(void)caller_id; (void)caller_type; (void)dialing;
	phone_callref = callref;
	return 0;
}
void call_down_answer(int callref, struct timeval *tv_meter) { (void)callref; (void)tv_meter; }
void call_down_disconnect(int callref, int cause) { (void)callref; (void)cause; }
void call_down_release(int callref, int cause) { phone_released = callref; phone_cause = cause; }
void call_down_proceeding(int callref) { (void)callref; }
void call_down_audio(void *decoder, void *decoder_priv, int callref, uint16_t sequence, uint8_t marker, uint32_t timestamp, uint32_t ssrc, uint8_t *payload, int payload_len)
{
	(void)decoder; (void)decoder_priv; (void)callref; (void)sequence; (void)marker; (void)timestamp; (void)ssrc; (void)payload; (void)payload_len;
}
void call_down_clock(void) { }

/* the fixed network */
void console_msg(osmo_cc_call_t *call, osmo_cc_msg_t *msg)
{
	uint8_t location, isdn_cause, socket_cause;
	uint16_t sip_cause;

	net_callref = call->callref;
	net_msg = msg->type;
	if (osmo_cc_get_ie_cause(msg, 0, &location, &isdn_cause, &sip_cause, &socket_cause) >= 0)
		net_cause = isdn_cause;
	osmo_cc_free_msg(msg);
}

static struct osmo_cc_helper_audio_codecs codecs[] = {
	{ "PCMA", NULL, 8000, 1, NULL, NULL, NULL, NULL },
	{ NULL, NULL, 0, 0, NULL, NULL, NULL, NULL },
};

static void net_audio(struct osmo_cc_session_codec *codec, uint8_t marker, uint16_t sequence, uint32_t timestamp, uint32_t ssrc, uint8_t *payload, int payload_len)
{
	(void)codec; (void)marker; (void)sequence; (void)timestamp; (void)ssrc; (void)payload; (void)payload_len;
}

static void work(void)
{
	static double now;
	int i;

	for (i = 0; i < 5; i++) {
		while (call_handle())
			;
		calls_control_poll();
		control_poll(now += 1.0);
	}
}

static void net_send(int callref, uint8_t type, int cause)
{
	osmo_cc_msg_t *msg = osmo_cc_new_msg(type);

	if (cause)
		osmo_cc_add_ie_cause(msg, OSMO_CC_LOCATION_USER, cause, 0, 0);
	osmo_cc_ul_msg(ep, callref, msg);
	work();
}

static int net_setup(const char *from, int present, const char *to)
{
	osmo_cc_call_t *call = osmo_cc_call_new(ep);
	osmo_cc_msg_t *msg = osmo_cc_new_msg(OSMO_CC_MSG_SETUP_REQ);

	osmo_cc_add_ie_calling(msg, OSMO_CC_TYPE_SUBSCRIBER, OSMO_CC_PLAN_TELEPHONY, present, OSMO_CC_SCREEN_NETWORK, from);
	osmo_cc_add_ie_called(msg, OSMO_CC_TYPE_UNKNOWN, OSMO_CC_PLAN_TELEPHONY, to);
	osmo_cc_add_ie_bearer(msg, OSMO_CC_CODING_ITU_T, OSMO_CC_CAPABILITY_AUDIO, OSMO_CC_MODE_CIRCUIT);
	osmo_cc_helper_audio_offer(&ep->session_config, NULL, codecs, net_audio, msg, 1);
	osmo_cc_ul_msg(ep, call->callref, msg);
	work();
	return call->callref;
}

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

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

/* Hold a stream and map it, 0: done */
static int open_stream(int callref, const char *name, stream_reader_t *r)
{
	char request[100], text[1000], control[CMSG_SPACE(sizeof(int))];
	struct iovec part = { text, sizeof(text) };
	struct msghdr m = { .msg_iov = &part, .msg_iovlen = 1, .msg_control = control, .msg_controllen = sizeof(control) };
	struct cmsghdr *c;
	int memory, rc;

	snprintf(request, sizeof(request), "{\"op\":\"stream\",\"addr\":\"net/calls/%d.%s\"}\n", callref, name);
	if (send(fd, request, strlen(request), 0) < 0)
		return -1;
	work();
	if (recvmsg(fd, &m, MSG_DONTWAIT) <= 0 || !(c = CMSG_FIRSTHDR(&m)))
		return -1;
	memcpy(&memory, CMSG_DATA(c), sizeof(int));
	rc = stream_reader_open(r, memory);
	close(memory);
	return rc;
}

/* both sides of a call, another call beside it */
static void test_audio(int callref, int other)
{
	stream_reader_t from, to;
	sample_t samples[160];
	int16_t spl[160], quiet[160] = { 0 };
	float a[400], b[400];
	int i, wrong = 0;
	size_t n, m;

	if (open_stream(callref, "from_phone", &from) < 0 || open_stream(callref, "to_phone", &to) < 0) {
		check(0, "the audio of a call as streams");
		return;
	}
	for (i = 0; i < 160; i++)
		spl[i] = 100 * i;
	int16_to_samples_speech(samples, spl, 160);
	for (i = 0; i < 160; i++)
		spl[i] = -200 * i;
	call_up_audio(callref, samples, 160);
	call_to_phone(callref, spl, 160);
	call_to_phone(callref, spl, 100);
	call_to_phone(other, quiet, 160);
	call_to_phone(0, quiet, 160);
	n = stream_read(&from, a, 400);
	m = stream_read(&to, b, 400);
	for (i = 0; i < 160; i++)
		wrong += fabs(a[i] * 32768.0 - 100 * i) > 1.0 || b[i] * 32768.0 != -200 * i;
	check(from.rate == 8000 && from.channels == 1 && n == 160 && m == 260 && !wrong && b[160] == 0.0 && b[259] * 32768.0 == -200 * 99, "the audio of a call as streams, only its own");
	stream_reader_close(&from);
	stream_reader_close(&to);
}

static int is(const char *addr, const char *value)
{
	char request[100], expected[100];

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"net/%s\"}", addr);
	snprintf(expected, sizeof(expected), "\"value\":%s}", value);
	return strstr(ask(request), expected) != NULL;
}

static int call_is(int callref, const char *field, const char *value)
{
	char addr[60];

	snprintf(addr, sizeof(addr), "calls/%d.%s", callref, field);
	return is(addr, value);
}

/* a moment of a call: seconds from now as it is read, -1e9: not known */
static double call_moment(int callref, const char *field)
{
	char request[100];
	const char *value;

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"net/calls/%d.%s\"}", callref, field);
	value = strstr(ask(request), "\"value\":");
	return (value && strncmp(value + 8, "null", 4)) ? atof(value + 8) - (double)time(NULL) : -1e9;
}

/* a number in an event line, -1e9: not there or not known */
static double member(const char *line, const char *name)
{
	char key[40];
	const char *value;

	snprintf(key, sizeof(key), "\"%s\":", name);
	value = line ? strstr(line, key) : NULL;
	return (value && strncmp(value + strlen(key), "null", 4)) ? atof(value + strlen(key)) : -1e9;
}

static const char *release(int callref, const char *args)
{
	char request[120];

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"net/calls/%d.release\"%s}", callref, args);
	return ask(request);
}

static int echo_is(int callref, const char *field, const char *value)
{
	char addr[60];

	snprintf(addr, sizeof(addr), "calls/%d/echo.%s", callref, field);
	return is(addr, value);
}

static const char *set_echo(const char *where, const char *values)
{
	char request[200];

	snprintf(request, sizeof(request), "{\"op\":\"set\",\"addr\":\"net/calls/%s\",\"values\":{%s}}", where, values);
	return ask(request);
}

/* The other side talks (noise), the phone returns it 30 dB lower and 100 ms later; how much of that is left (dB) */
static double echo_left(int callref, double seconds)
{
	static double line[800];
	static int pos;
	sample_t far[160], near[160];
	double in = 0.0, out = 0.0;
	int block, blocks = lrint(seconds * 50.0), i;

	for (block = 0; block < blocks; block++) {
		/* syllables of 200 ms, and pauses */
		double level = ((block / 10) % 3 == 2) ? 0.0 : 0.5;

		for (i = 0; i < 160; i++) {
			far[i] = level * (2.0 * rand() / RAND_MAX - 1.0);
			near[i] = line[pos] * 0.0316;
			line[pos] = far[i];
			pos = (pos + 1) % 800;
			in += near[i] * near[i];
		}
		call_echo_suppressor_tx(callref, far, 160);
		call_echo_suppressor_rx(callref, near, 160);
		for (i = 0; i < 160; i++)
			out += near[i] * near[i];
	}
	return 10.0 * log10(out / in);
}

static void test_echo(void)
{
	char echo[40], number[8];
	double before, after;
	int call, delay;

	check(is("calls/echo.on", "false"), "no echo suppressor for new calls");
	call = call_up_setup("5550001", "0123", OSMO_CC_NETWORK_UNDEFINED, "");
	work();
	check(strstr(set_echo("echo", "\"on\":true,\"threshold\":-50,\"attenuation\":20,\"hangover\":60,\"double_talk\":20,\"auto_delay\":true"), "\"ok\":true") != NULL, "one for new calls");
	snprintf(echo, sizeof(echo), "%d/echo", call);
	check(echo_is(call, "on", "false"), "not for the call that was there");
	net_send(call, OSMO_CC_MSG_SETUP_RSP, 0);
	check(echo_is(call, "running", "false") && fabs(echo_left(call, 0.5)) < 0.1, "it runs without");
	set_echo(echo, "\"on\":true,\"threshold\":-50,\"attenuation\":20,\"hangover\":60,\"double_talk\":20,\"auto_delay\":true");
	check(echo_is(call, "running", "true"), "switched on during the call");
	echo_left(call, 6.0);
	/* in steps of 4 ms */
	for (delay = 96; delay <= 104; delay += 4) {
		snprintf(number, sizeof(number), "%d", delay);
		if (echo_is(call, "measured_delay", number))
			break;
	}
	check(delay <= 104, "the delay is measured");
	before = echo_left(call, 3.0);
	check(strstr(set_echo(echo, "\"attenuation\":40"), "\"ok\":true") && echo_is(call, "measured_delay", number), "more attenuation, the measured delay stays");
	after = echo_left(call, 3.0);
	printf("      echo %.1f dB, then %.1f dB\n", before, after);
	check(before < -10.0 && after < before - 5.0, "less of the echo is left");
	check(is("calls/echo.attenuation", "20") && strstr(set_echo(echo, "\"attenuation\":100"), "ERANGE"), "only of this call, and only in range");
	set_echo(echo, "\"on\":false");
	check(fabs(echo_left(call, 0.5)) < 0.1 && echo_is(call, "running", "false"), "off again");
	release(call, "");
	net_send(call, OSMO_CC_MSG_REL_REQ, 16);

	call = call_up_setup("5550001", "0123", OSMO_CC_NETWORK_UNDEFINED, "");
	work();
	check(echo_is(call, "on", "true") && echo_is(call, "running", "false"), "the next call has it");
	net_send(call, OSMO_CC_MSG_SETUP_RSP, 0);
	check(echo_is(call, "running", "true"), "from its answer on");
	release(call, "");
	net_send(call, OSMO_CC_MSG_REL_REQ, 16);
}

/* The place of the first line of this kind about an address in what was received, NULL: none */
static const char *line_of(const char *got, const char *event, const char *addr)
{
	char start[120];

	snprintf(start, sizeof(start), "{\"event\":\"%s\",\"addr\":\"net/%s\",", event, addr);
	return strstr(got, start);
}

/* What a subscriber is told about calls, with an interval that never comes */
static void test_rows(void)
{
	const char *got, *added, *ended, *removed, *changed;
	char path[40], state[48];
	int call;

	ask("{\"op\":\"subscribe\",\"addr\":\"net/calls\",\"every\":1000}");

	/* a call that ends before the socket is looked at again */
	call = call_up_setup("5550009", "0123", OSMO_CC_NETWORK_UNDEFINED, "");
	call_up_release(call, 16);
	snprintf(path, sizeof(path), "calls/%d", call);
	snprintf(state, sizeof(state), "calls/%d.state", call);
	got = ask("{\"op\":\"hello\"}");
	added = line_of(got, "added", path);
	ended = line_of(got, "happened", "calls.ended");
	removed = line_of(got, "removed", path);
	check(added && ended > added && removed > ended, "a call that ends at once: added, ended, removed");
	check(added && strstr(added, "\"kind\":\"call\",\"values\"") && strstr(added, "\"kind\":\"call\",\"values\"") < ended, "added has its kind");
	check(added && strstr(added, "\"values\":{\"state\":\"setup\",\"direction\":\"from_phone\",\"caller\":\"5550009\",\"called\":\"0123\",") < ended,
	      "added has the values of the call");
	check(strstr(ask("{\"op\":\"hello\"}"), "\"calls\":64") != NULL, "hello tells how many are shown");

	/* a call that goes through its states */
	call = call_up_setup("5550009", "0123", OSMO_CC_NETWORK_UNDEFINED, "");
	snprintf(path, sizeof(path), "calls/%d", call);
	snprintf(state, sizeof(state), "calls/%d.state", call);
	got = ask("{\"op\":\"hello\"}");
	added = line_of(got, "added", path);
	check(added && !line_of(added + 1, "added", path) && !line_of(got, "changed", state), "a call that is set up: added once, at once");
	net_send(call, OSMO_CC_MSG_ALERT_REQ, 0);
	got = ask("{\"op\":\"hello\"}");
	changed = line_of(got, "changed", state);
	check(changed && strstr(changed, "\"value\":\"alerting\"}") && !line_of(changed + 1, "changed", state), "it rings: the state is told at once");
	net_send(call, OSMO_CC_MSG_SETUP_RSP, 0);
	got = ask("{\"op\":\"hello\"}");
	changed = line_of(got, "changed", state);
	check(changed && strstr(changed, "\"value\":\"active\"}"), "answered: at once");
	usleep(50000);
	got = release(call, "");
	ended = line_of(got, "happened", "calls.ended");
	check(fabs(member(ended, "started_at") - (double)time(NULL)) < 5.0 && member(ended, "answered_at") >= member(ended, "started_at")
	   && member(ended, "duration") >= 0.05 && member(ended, "duration") < 5.0 && ended && !strstr(ended, "\"active\""),
	      "the end tells when it was set up and answered, and how long it was");
	removed = line_of(got, "removed", path);
	check(!strncmp(got, "{\"ok\":true}\n", 12) && ended && removed > ended && !line_of(got, "added", path), "released: the answer, ended, removed");
	net_send(call, OSMO_CC_MSG_REL_REQ, 16);

	/* the network refuses a call, the phone hears the tone */
	call = call_up_setup("5550009", "0123", OSMO_CC_NETWORK_UNDEFINED, "");
	snprintf(state, sizeof(state), "calls/%d.state", call);
	ask("{\"op\":\"hello\"}");
	net_send(call, OSMO_CC_MSG_REJ_REQ, 34);
	got = ask("{\"op\":\"hello\"}");
	changed = line_of(got, "changed", state);
	check(changed && strstr(changed, "\"value\":\"disconnect\"}"), "refused, the tone is played: the state is told at once");
	release(call, "");
	ask("{\"op\":\"unsubscribe\",\"addr\":\"net/calls\"}");
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_calls_control.sock" };
	const char *argv[1] = { NULL };
	const char *answered;
	int first, second;

	logging_init();
	fm_init(0);
	if (call_init("test", 0, 0, 0, 0, argv, 0, "german") < 0)
		return 1;
	call_echo_suppressor_used();
	check(calls_control_add("net") == 0 && control_start("test", "1", "./test_calls_control.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;
	check(is("calls.now", "0") && is("calls.last_cause", "0"), "no calls");

	/* a phone calls, the network answers, the operator ends it */
	first = call_up_setup("5550001", "0123", OSMO_CC_NETWORK_UNDEFINED, "");
	work();
	check(call_is(first, "state", "\"setup\"") && call_is(first, "direction", "\"from_phone\""), "a call from a phone");
	check(call_is(first, "caller", "\"5550001\"") && call_is(first, "called", "\"0123\"") && call_is(first, "answered_at", "null"), "its numbers");
	check(fabs(call_moment(first, "started_at")) < 5.0, "the moment of its setup");
	net_send(first, OSMO_CC_MSG_ALERT_REQ, 0);
	check(call_is(first, "state", "\"alerting\""), "it alerts");
	net_send(first, OSMO_CC_MSG_SETUP_RSP, 0);
	check(call_is(first, "state", "\"active\"") && fabs(call_moment(first, "answered_at")) < 5.0 && is("calls.answered", "1"), "answered");
	{
		char request[80], before[4000];

		snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"net/calls/%d\"}", first);
		snprintf(before, sizeof(before), "%s", ask(request));
		usleep(30000);
		check(before[0] && !strcmp(before, ask(request)), "a call that goes on reads the same later");
	}
	{
		sender_t radio = { .kanal = "17" };
		sample_t samples[160] = { 0 };

		check(call_is(first, "channel", "\"\""), "not heard yet: no channel");
		sender_receiving = &radio;
		call_up_audio(first, samples, 160);
		check(call_is(first, "channel", "\"17\""), "the channel it is heard on");
		radio.kanal = "19";
		call_up_audio(first, samples, 160);
		sender_receiving = NULL;
		call_up_audio(first, samples, 160);
		check(call_is(first, "channel", "\"19\""), "after a handoff");
		check(call_is(first, "channel_path", "\"\""), "a channel that is not shown has no component");
		display_status_start();
		display_status_channel("17", "TC", "IDLE");
		display_status_channel("19", "TC", "BUSY");
		display_status_end();
		check(call_is(first, "channel_path", "\"net/ch1\""), "the component of its channel");
	}
	{
		sample_t tone[2400];
		const char *got;
		int i;

		/* DTMF 5 for 200 ms, then 100 ms of silence */
		for (i = 0; i < 2400; i++)
			tone[i] = (i < 1600) ? 0.4 * sin(2.0 * M_PI * 770.0 * i / 8000.0) + 0.4 * sin(2.0 * M_PI * 1336.0 * i / 8000.0) : 0.0;
		ask("{\"op\":\"subscribe\",\"addr\":\"net/calls\",\"every\":1000}");
		for (i = 0; i < 2400; i += 160)
			call_dtmf_rx(first, tone + i, 160);
		got = strstr(ask("{\"op\":\"unsubscribe\",\"addr\":\"net/calls\"}"), "\"net/calls.digit\"");
		check(got && strstr(got, "\"digit\":\"5\"}}") && !strstr(got + 1, "\"net/calls.digit\""), "a digit of the phone is told once");
	}
	call_up_hold(first, 1);
	check(call_is(first, "held", "true"), "on hold");

	/* the network calls a phone meanwhile, without its number */
	second = net_setup("0777", OSMO_CC_PRESENT_RESTRICTED, "5550002");
	check(phone_callref == second && is("calls.now", "2"), "a second call, to a phone");
	check(call_is(second, "direction", "\"to_phone\"") && call_is(second, "caller", "\"\"") && call_is(second, "called", "\"5550002\""), "a caller who hides the number");
	check(call_is(second, "codec", "\"PCMA\""), "the codec");
	call_up_alerting(second);
	check(call_is(second, "state", "\"alerting\""), "the phone rings");

	test_audio(first, second);

	check(strstr(release(first, ",\"args\":{\"cause\":200}"), "\"error\"") && is("calls.now", "2"), "a cause that does not exist is refused");
	phone_released = net_callref = net_msg = 0;
	check(strstr(release(first, ",\"args\":{\"cause\":31}"), "\"ok\":true") != NULL, "released");
	check(phone_released == first && phone_cause == 31, "the phone is told");
	check(net_callref == first && net_msg == OSMO_CC_MSG_DISC_IND && net_cause == 31, "the network is told");
	check(is("calls.now", "1") && is("calls.last_cause", "31") && strstr(release(first, ""), "\"error\""), "the call is gone, the other one stays");

	net_send(first, OSMO_CC_MSG_REL_REQ, 31);

	/* the phone answers and hangs up */
	call_up_answer(second, "5550002");
	check(call_is(second, "state", "\"active\""), "the phone answers");
	ask("{\"op\":\"subscribe\",\"addr\":\"net/calls\",\"every\":1000}");
	call_up_release(second, 16);
	{
		const char *got = strstr(ask("{\"op\":\"hello\"}"), "\"net/calls.ended\"");

		check(got && strstr(got, "\"direction\":\"to_phone\",\"caller\":\"\",\"called\":\"5550002\"") && strstr(got, "\"cause\":16}}"), "the event of its end");
	}
	check(is("calls.now", "0") && is("calls.last_cause", "16"), "and hangs up");

	/* the phone is busy, the caller still hears the tone when the operator ends the call */
	second = net_setup("0777", OSMO_CC_PRESENT_ALLOWED, "5550003");
	check(call_is(second, "caller", "\"0777\""), "a caller with a number");
	call_up_release(second, 17);
	check(call_is(second, "state", "\"disconnect\""), "busy: the tone is still played");
	phone_released = net_callref = 0;
	answered = release(second, "");
	check(strstr(answered, "\"net/calls.ended\"") && strstr(answered, "\"cause\":17}}"), "it ends with the cause of the tone");
	check(strstr(answered, "\"answered_at\":null,\"duration\":null,") != NULL, "never answered: no moment, no duration");
	check(!strncmp(answered, "{\"ok\":true}\n{\"event\":", 20) && strstr(answered, "\"cause\":17}}\n"), "the event is a line of its own after the answer");
	check(strstr(answered, "\"ok\":true") && net_callref == second && net_msg == OSMO_CC_MSG_DISC_IND && phone_released == 0, "released towards the network only");

	/* the network refuses: the phone still hears the tone of the cause */
	first = call_up_setup(NULL, "0123", OSMO_CC_NETWORK_UNDEFINED, "");
	work();
	check(call_is(first, "caller", "\"\""), "a phone without a number");
	net_send(first, OSMO_CC_MSG_REJ_REQ, 34);
	check(call_is(first, "state", "\"disconnect\"") && is("calls.last_cause", "34"), "refused by the network: the tone is still played");
	phone_released = net_callref = 0;
	check(strstr(release(first, ""), "\"ok\":true") && phone_released == first && net_callref == 0 && is("calls.now", "0"), "released towards the phone only");
	check(is("calls.from_phones", "2") && is("calls.to_phones", "2") && is("calls.answered", "2"), "counted");
	ask("{\"op\":\"unsubscribe\",\"addr\":\"net/calls\"}");

	test_rows();
	test_echo();
	calls_control_remove();
	check(strstr(ask("{\"op\":\"hello\"}"), "\"components\":[\"program\"]") != NULL, "nothing is left at the end");
	control_stop();
	close(fd);
	call_exit();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
