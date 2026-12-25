/* NMT base station: short messages, message waiting indicators and orders to a MS, from the FIFO lines and
 * the control socket. The MS's frames go through nmt_receive_frame(), the base station's are taken by
 * nmt_get_frame(). */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <math.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libtime/get_time.h"
#include "../libmobile/cause.h"
#include "../libcontrol/control.h"
#include "../nmt/nmt.h"
#include "../nmt/nmt_control.h"
#include "../nmt/sms_queue.h"
#include "../libmobile/main_mobile.h"
#include "../nmt/frame.h"
#include "../nmt/transaction.h"
#include "../nmt/dsp.h"
#include "../libfm/fm.h"
#include <osmocom/core/timer.h>

/* of the program (nmt/main.c) */
double network_rx_gain_db = 0.0;
int submit_sms(const char __attribute__((unused)) *sms) { return 0; }
void print_help(const char __attribute__((unused)) *arg0) { }

static int failures;

#define CHECK(cond, msg) do { \
	if (cond) \
		printf("  OK   %s\n", msg); \
	else { \
		printf("  FAIL %s\n", msg); \
		failures++; \
	} \
} while (0)

#define MS_NUMBER	"5123456"	/* country digit 5, number 123456 */

static nmt_t *tc, *cc;
static int fd;

static void advance(double seconds)
{
	sample_clock_advance((int)(seconds * 48000.0 + 0.5), 48000);
	osmo_timers_prepare();
	osmo_timers_update();
}

static void ms_frame(nmt_t *nmt, enum nmt_mt mt, uint32_t line_signal)
{
	frame_t frame;

	memset(&frame, 0, sizeof(frame));
	frame.mt = mt;
	frame.channel_no = nmt_encode_channel(450, atoi(nmt->sender.kanal), nmt->sysinfo.ms_power);
	frame.ms_country = nmt_digits2value("5", 1);
	frame.ms_number = nmt_digits2value("123456", 6);
	frame.line_signal = line_signal;
	nmt_receive_frame(nmt, encode_frame(450, &frame, 0) + 26, 1.0, 1.0, 1);
}

static const char *ask(const char *request)
{
	static char text[65536];
	static double now;
	ssize_t n;
	int i;

	if (send(fd, request, strlen(request), 0) < 0 || send(fd, "\n", 1, 0) < 0)
		return "";
	for (i = 0; i < 3; i++)
		control_poll(now += 1.0);
	n = recv(fd, text, sizeof(text) - 1, MSG_DONTWAIT);
	text[(n > 0) ? n : 0] = '\0';
	return text;
}

static const char *run(const char *action, const char *args)
{
	char request[1000];

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"%s\",\"args\":{%s}}", action, args);
	return ask(request);
}

/* whether an event has come since the last question */
static int happened(const char *event, const char *values)
{
	const char *got = strstr(ask("{\"op\":\"hello\"}"), event);

	return got && strstr(got, values);
}

static int is(const char *addr, const char *value)
{
	char request[120], expected[120];

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"%s\"}", addr);
	snprintf(expected, sizeof(expected), "\"value\":%s}", value);
	return strstr(ask(request), expected) != NULL;
}

static double number(const char *addr)
{
	char request[120];
	const char *value;

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"%s\"}", addr);
	value = strstr(ask(request), "\"value\":");
	return value ? atof(value + 8) : -1e9;
}

static int ok(const char *answer)
{
	return strstr(answer, "\"ok\":true") != NULL;
}

/* one frame of both channels */
static void frame_time(void)
{
	nmt_get_frame(cc);
	if (tc->dsp_mode == DSP_MODE_FRAME)
		nmt_get_frame(tc);
	advance(0.14);
}

/* the MS answers the page, goes to the traffic channel and is connected without ringing; 0: it is not paged */
static int ms_answers(void)
{
	int i;

	ms_frame(cc, NMT_MESSAGE_10a, 0);
	for (i = 0; i < 20 && tc->state != STATE_MT_IDENT; i++)
		frame_time();
	if (tc->state != STATE_MT_IDENT)
		return 0;
	frame_time();
	ms_frame(tc, NMT_MESSAGE_10b, 0);
	for (i = 0; i < 20 && tc->state != STATE_MT_AUTOANSWER; i++)
		frame_time();
	for (i = 0; i < 20 && tc->wait_autoanswer; i++)
		frame_time();
	frame_time();
	ms_frame(tc, NMT_MESSAGE_13a, 0xccccc);
	for (i = 0; i < 20 && tc->state != STATE_ACTIVE; i++)
		frame_time();
	return tc->state == STATE_ACTIVE;
}

/* the MS acknowledges the clearing */
static void ms_clears(void)
{
	int i;

	for (i = 0; i < 20 && tc->state != STATE_MT_RELEASE; i++)
		frame_time();
	frame_time();
	ms_frame(tc, NMT_MESSAGE_13a, 0x11111);
	for (i = 0; i < 40 && tc->state != STATE_IDLE; i++)
		frame_time();
}

/* the MS in a conversation */
static transaction_t *conversation(void)
{
	nmt_subscriber_t subscr;
	transaction_t *trans;

	memset(&subscr, 0, sizeof(subscr));
	subscr.country = '5';
	strcpy(subscr.number, "123456");
	trans = create_transaction(&subscr);
	trans->nmt = tc;
	tc->trans = trans;
	tc->state = STATE_ACTIVE;
	tc->active_state = ACTIVE_STATE_VOICE;
	nmt_set_dsp_mode(tc, DSP_MODE_AUDIO);
	return trans;
}

static void test_indicators(void)
{
	transaction_t *trans;
	int i;

	printf("Message waiting indicators\n");
	CHECK(strstr(run("nmt/mwi.set", "\"to\":\"5123456\""), "EINVAL"), "none given: refused, they cannot be reset");
	CHECK(strstr(run("nmt/mwi.set", "\"voice\":true"), "to is missing") != NULL, "a phone is required");
	CHECK(strstr(run("nmt/mwi.set", "\"to\":\"512345\",\"voice\":true"), "EINVAL")
	   && strstr(run("nmt/mwi.set", "\"to\":\"51x3456\",\"voice\":true"), "EINVAL"), "not a number of 7 digits: refused");
	CHECK(ok(run("nmt/mwi.set", "\"to\":\"5123456\",\"voice\":true,\"data\":true")), "voice mail and data");
	trans = get_transaction_list();
	CHECK(trans && trans->mwi_call && trans->mwi_flags == 0x12, "the MS is paged for them");
	CHECK(strstr(run("nmt/mwi.set", "\"to\":\"5123456\",\"sms\":true"), "EBUSY"), "another one meanwhile: busy");
	CHECK(ms_answers(), "the MS answers");
	ms_clears();
	CHECK(!get_transaction_list() && is("nmt/mwi.confirmed_count", "1") && is("nmt/mwi.failed_count", "0"), "sent and confirmed");
	ask("{\"op\":\"subscribe\",\"addr\":\"nmt/mwi\",\"every\":1000}");
	CHECK(ok(run("nmt/mwi.set", "\"to\":\"5123456\",\"voice\":true")), "once more, and the MS is off");
	for (i = 0; i < 400 && get_transaction_list(); i++)
		frame_time();
	CHECK(!get_transaction_list() && happened("nmt/mwi.failed", "\"values\":{\"to\":\"5123456\"}"), "the event");
	CHECK(is("nmt/mwi.confirmed_count", "1") && is("nmt/mwi.failed_count", "1"), "it has failed");
	trans = conversation();
	CHECK(ok(run("nmt/mwi.set", "\"to\":\"5123456\",\"fax\":true")) && trans->mwi_flags == 0x04 && tc->active_state == ACTIVE_STATE_MWI, "in a call: sent in it");
	destroy_transaction(trans);
}

static void test_orders(void)
{
	transaction_t *trans;

	printf("Power and move\n");
	CHECK(strstr(run("nmt.power", "\"to\":\"5123456\",\"level\":2"), "ENOENT"), "power: no call");
	CHECK(strstr(run("nmt.move", "\"to\":\"5123456\""), "ENOENT"), "move: no call");
	trans = conversation();
	CHECK(strstr(run("nmt.power", "\"to\":\"5123456\",\"level\":4"), "ERANGE"), "a level that is none");
	CHECK(strstr(run("nmt.move", "\"to\":\"5123456\""), "EAGAIN"), "move: no other traffic channel");
	CHECK(strstr(run("nmt.move", "\"to\":\"5123456\",\"channel\":202"), "EINVAL"), "move: the same channel");
	CHECK(ok(run("nmt.power", "\"to\":\"5123456\",\"level\":2")) && trans->pending_power == 2 && tc->active_state == ACTIVE_STATE_POWER_CHANGE, "power 2 is ordered");
	CHECK(strstr(run("nmt.power", "\"to\":\"5123456\",\"level\":3"), "EBUSY"), "another order meanwhile: busy");
	destroy_transaction(trans);
	trans = conversation();
	deliver_power_change("5123456,3");
	CHECK(trans->pending_power == 3, "the same from the FIFO");
	destroy_transaction(trans);
}

/* the first letter of a message is the code 0 of the GSM alphabet */
static void test_first_letter(void)
{
	transaction_t *trans;

	printf("A message that begins with '@'\n");
	deliver_sms("767,5123456,@home");
	trans = get_transaction_list();
	CHECK(trans && trans->sms && trans->sms->len == 5 && trans->sms->text[0] == 0, "the MS is paged");
	ms_frame(cc, NMT_MESSAGE_10a, 0);
	CHECK(trans && trans->dms_call, "the MS answers: a message, not a call");
	deliver_sms("767,5123456,second");
	CHECK(get_transaction_list() == trans && !trans->next, "another one from the FIFO meanwhile is refused");
	while (get_transaction_list())
		destroy_transaction(get_transaction_list());
}

static const char *send_sms(const char *args)
{
	return run("nmt/sms.send", args);
}

/* the frames until no transaction is left */
static void link_ends(void)
{
	int i;

	for (i = 0; i < 400 && get_transaction_list(); i++)
		frame_time();
}

/* seconds without frames: the time of the queue */
static void queue_time(int seconds)
{
	while (seconds-- && !get_transaction_list())
		advance(1.0);
}

static void test_queue(void)
{
	transaction_t *trans;
	char text[400];
	int i;

	printf("The queue of messages\n");
	CHECK(is("nmt/sms.confirmed_count", "0") && is("nmt/sms.expired_count", "1") && is("nmt/sms/queue.waiting", "0"), "one from the FIFO is tried once");
	CHECK(strstr(send_sms("\"to\":\"512\",\"text\":\"x\""), "EINVAL"), "a wrong number is refused");
	CHECK(strstr(send_sms("\"to\":\"5123456\",\"text\":\"\343\203\251\""), "no code in codepage"), "a character without a code is refused");
	i = snprintf(text, sizeof(text), "\"to\":\"5123456\",\"text\":\"");
	memset(text + i, 'a', 161);
	strcpy(text + i + 161, "\"");
	CHECK(strstr(send_sms(text), "161 characters"), "a text that is too long is refused");

	CHECK(strstr(send_sms("\"to\":\"5123456\",\"from\":\"767\",\"text\":\"one [1]\",\"interval\":60"), "\"msg\":2"), "a message is taken");
	CHECK(strstr(send_sms("\"to\":\"5123456\",\"text\":\"two\""), "\"msg\":3") && is("nmt/sms/queue.waiting", "2")
	   && is("nmt/sms/queue/2.text", "\"one [1]\"") && is("nmt/sms/queue/2.state", "\"sending\"") && is("nmt/sms/queue/3.state", "\"waiting\""), "a second one waits for the first");
	CHECK(strstr(ask("{\"op\":\"do\",\"addr\":\"nmt/sms/queue/2.cancel\"}"), "EBUSY"), "while the MS is paged it cannot be cancelled");
	trans = get_transaction_list();
	CHECK(trans && trans->sms && trans->sms->len == 9 && !memcmp(trans->sms->text, "one \x1b<1\x1b>", 9), "its codes");
	link_ends();
	CHECK(is("nmt/sms/queue/2.state", "\"waiting\"") && is("nmt/sms/queue/2.sent", "1") && !is("nmt/sms/queue/2.due_at", "null"), "the MS is off: it waits for the next try");
	CHECK(fabs(number("nmt/sms/queue/2.due_at") - get_time()) < 7200.0 && fabs(number("nmt/sms/queue/2.queued_at") - get_time()) < 60.0,
	      "the moments are in the time of the program");
	for (i = 0; i < 61 && !get_transaction_list(); i++)
		advance(1.0);
	CHECK(i > 50 && get_transaction_list() && get_transaction_list()->sms->page.id == 2, "after a minute it is tried again");
	CHECK(ms_answers() && get_transaction_list()->dms_call, "the MS answers");
	sms_deliver_report(tc, 0, 1, 22);
	sms_release(tc);
	ms_clears();
	ask("{\"op\":\"subscribe\",\"addr\":\"nmt\",\"every\":1000}");
	CHECK(is("nmt/sms.last_cause", "22") && is("nmt/sms.failed_count", "0") && is("nmt/sms/queue.waiting", "2"), "its memory is full: the message stays");
	nmt_sms_heard("5123456", 1);
	queue_time(3);
	CHECK(ms_answers(), "it has memory again: paged at once");
	sms_deliver_report(tc, 0, 0, 0);
	sms_release(tc);
	ms_clears();
	CHECK(happened("nmt/sms.confirmed", "\"values\":{\"msg\":2,\"to\":\"5123456\",\"tries\":3,\"cause\":0}"), "the event");
	CHECK(is("nmt/sms.confirmed_count", "1") && is("nmt/sms/queue.waiting", "1") && is("nmt/sms/queue.sent_count", "1"), "delivered");
	queue_time(3);
	CHECK(get_transaction_list() && get_transaction_list()->sms->page.id == 3 && ms_answers(), "then the second one");
	sms_deliver_report(tc, 0, 1, 21);
	sms_release(tc);
	ms_clears();
	CHECK(happened("nmt/sms.failed", "\"msg\":3,"), "the event");
	nmt_sms_received("5123456", "555", "Hello");
	CHECK(happened("nmt/sms.received", "\"values\":{\"from\":\"5123456\",\"to\":\"555\",\"text\":\"Hello\"}"), "a message from the MS");
	CHECK(is("nmt/sms.failed_count", "1") && is("nmt/sms/queue.waiting", "0"), "the MS refuses it: gone");

	trans = conversation();
	CHECK(strstr(send_sms("\"to\":\"5123456\",\"text\":\"x\",\"keep\":0"), "EBUSY"), "one try, and the MS is in a call: refused");
	CHECK(strstr(send_sms("\"to\":\"5123456\",\"text\":\"x\""), "\"msg\":4"), "else it waits");
	strcpy(trans->subscriber.password, "123");
	destroy_transaction(trans);
	queue_time(2);
	CHECK(get_transaction_list() && get_transaction_list()->sms, "the call is over: paged");
	link_ends();
	CHECK(strstr(ask("{\"op\":\"do\",\"addr\":\"nmt/sms/queue/4.cancel\"}"), "\"ok\":true") && is("nmt/sms/queue.waiting", "0"), "one that waits is cancelled");

	send_sms("\"to\":\"5123456\",\"text\":\"x\",\"keep\":90,\"interval\":30");
	for (i = 0; i < 300 && is("nmt/sms/queue.waiting", "1"); i++) {
		link_ends();
		advance(1.0);
	}
	CHECK(i < 300 && is("nmt/sms.expired_count", "2"), "given up after its time");
	send_sms("\"to\":\"5123456\",\"text\":\"x\"");
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_nmt_sms.sock" };

	loglevel = LOGL_ERROR;
	if (init_frame() < 0)
		return 1;
	fm_init(0);
	dsp_init();
	main_mobile_set_toneset("sweden");
	sample_clock_set_start(1000.0);
	sample_clock_start();
	if (nmt_create(450, "SE", "202", CHAN_TYPE_TC, "none", 0, 48000, 0.0, 0.0, 0, 0, NULL, NULL, NULL, NULL,
		1, 0, 0, 1, 0, "767", 0, 0, 0, 8, 0, -1, 0, 0, 0, 0, 0) < 0) {
		printf("nmt_create failed\n");
		return 1;
	}
	tc = (nmt_t *)sender_head;
	if (nmt_create(450, "SE", "201", CHAN_TYPE_CC, "none", 0, 48000, 0.0, 0.0, 0, 0, NULL, NULL, NULL, NULL,
		1, 0, 0, 1, 0, "767", 0, 0, 0, 8, 0, -1, 0, 0, 0, 0, 0) < 0) {
		printf("nmt_create failed\n");
		return 1;
	}
	cc = (nmt_t *)sender_head->next;
	advance(0.0);

	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (nmt_control_add() < 0 || nmt_sms_control_add() < 0 || control_start("test", "1", "./test_nmt_sms.sock") < 0 || connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;

	test_first_letter();
	test_queue();
	while (get_transaction_list())
		destroy_transaction(get_transaction_list());
	test_indicators();
	test_orders();

	close(fd);
	control_stop();
	nmt_control_remove();
	nmt_sms_close();

	if (failures) {
		printf("%d check(s) failed\n", failures);
		return 1;
	}
	printf("all checks passed\n");
	return 0;
}
