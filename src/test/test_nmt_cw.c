/* NMT base station: call waiting (the user's decision, as the SDRangel Cellular NMT network). A call
 * to a MS in a conversation waits (its caller alerting, the call waiting tone to the MS); the MS
 * answers by the register recall (NMT Doc 450-1 4.4.1.10): R2 or R alone hold and take / swap, R1
 * end the call talked in and take the other, R0 refuse; not taken within 30 s: cause #19 to its caller.
 * The MS's frames go through nmt_receive_frame(), the base station's are taken by nmt_get_frame(),
 * call control is linked with --wrap.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libtime/get_time.h"
#include "../libmobile/cause.h"
#include "../nmt/nmt.h"
#include "../libmobile/main_mobile.h"
#include "../nmt/frame.h"
#include "../nmt/transaction.h"
#include "../nmt/dsp.h"
#include "../libfm/fm.h"
#include "../libdtmf/dtmf_decode.h"
#include <osmocom/cc/message.h>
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

/* call control (linked with --wrap): what the base station tells the network */
#define MAX_REF 64
static int alerting_ref, waiting_ref, answer_ref, hold_state[MAX_REF], release_count[MAX_REF], release_cause[MAX_REF];

void __wrap_call_up_alerting(int callref);
void __wrap_call_up_alerting(int callref)
{
	alerting_ref = callref;
}

void __wrap_call_up_call_waiting(int callref);
void __wrap_call_up_call_waiting(int callref)
{
	waiting_ref = callref;
}

void __wrap_call_up_answer(int callref, const char *connect_id);
void __wrap_call_up_answer(int callref, const char __attribute__((unused)) *connect_id)
{
	answer_ref = callref;
}

void __wrap_call_up_hold(int callref, int held);
void __wrap_call_up_hold(int callref, int held)
{
	if (callref > 0 && callref < MAX_REF)
		hold_state[callref] = held;
}

void __wrap_call_up_release(int callref, int cause);
void __wrap_call_up_release(int callref, int cause)
{
	if (callref > 0 && callref < MAX_REF) {
		release_count[callref]++;
		release_cause[callref] = cause;
	}
}

void __wrap_call_up_audio(int callref, sample_t *samples, int count);
void __wrap_call_up_audio(int __attribute__((unused)) callref, sample_t __attribute__((unused)) *samples, int __attribute__((unused)) count)
{
}

#define MS_NUMBER	"5123456"	/* country digit 5, number 123456 */

static nmt_t *tc;
static transaction_t *trans;

static void advance(double seconds)
{
	sample_clock_advance((int)(seconds * 48000.0 + 0.5), 48000);
	osmo_timers_prepare();
	osmo_timers_update();
}

static void ms_frame(enum nmt_mt mt, uint32_t line_signal, uint32_t digit)
{
	frame_t frame;

	memset(&frame, 0, sizeof(frame));
	frame.mt = mt;
	frame.channel_no = nmt_encode_channel(450, atoi(tc->sender.kanal), tc->sysinfo.ms_power);
	frame.ms_country = nmt_digits2value("5", 1);
	frame.ms_number = nmt_digits2value("123456", 6);
	frame.line_signal = line_signal;
	frame.digit = digit;
	nmt_receive_frame(tc, encode_frame(450, &frame, 0) + 26, 1.0, 1.0, 1);
}

/* the base station's frames until it is back in the conversation (at most n) */
static void send_frames(int n)
{
	while (n-- && tc->dsp_mode == DSP_MODE_FRAME)
		nmt_get_frame(tc);
}

/* the register recall: L(5), the proceed (L(3)), the digit (0: none, R alone: the timeout) */
static void recall(char digit)
{
	ms_frame(NMT_MESSAGE_13a, 0x55555, 0);
	while (tc->active_state == ACTIVE_STATE_RECALL_PROCEED)
		nmt_get_frame(tc);
	if (digit) {
		uint32_t d = nmt_digits2value(&digit, 1);

		ms_frame(NMT_MESSAGE_14a, 0, (d << 8) | (d << 4) | d);
	} else
		advance(31.0);
	send_frames(20);
}

/* the MS in a conversation with callref 1 ("555") */
static void conversation(void)
{
	nmt_subscriber_t subscr;

	while (get_transaction_list())
		destroy_transaction(get_transaction_list());
	memset(&subscr, 0, sizeof(subscr));
	subscr.country = '5';
	strcpy(subscr.number, "123456");
	trans = create_transaction(&subscr);
	trans->callref = 1;
	strcpy(trans->caller_id, "555");
	trans->nmt = tc;
	tc->trans = trans;
	tc->state = STATE_ACTIVE;
	tc->active_state = ACTIVE_STATE_VOICE;
	nmt_set_dsp_mode(tc, DSP_MODE_AUDIO);
	alerting_ref = waiting_ref = answer_ref = 0;
	memset(hold_state, 0, sizeof(hold_state));
	memset(release_count, 0, sizeof(release_count));
}

/* the base station's frames and the time until the traffic channel's link has ended */
static void link_cleared(void)
{
	int i;

	for (i = 0; i < 200 && tc->state != STATE_IDLE; i++) {
		if (tc->dsp_mode == DSP_MODE_FRAME)
			nmt_get_frame(tc);
		advance(0.1);
	}
}

/* the transaction paging the MS for callref, NULL if none */
static transaction_t *paged_for(int callref)
{
	transaction_t *t;

	for (t = get_transaction_list(); t; t = t->next)
		if (t->callref == callref && t->cc_phase == CC_PHASE_PAGE)
			return t;
	return NULL;
}

static int cw_tone_heard(void)
{
	sample_t out[8000];
	int i, n = 0;

	memset(out, 0, sizeof(out));
	legs_cw_tone(trans->leg, &trans->cw_tone, out, 8000);
	for (i = 0; i < 8000; i++)
		if (out[i] != 0.0)
			n++;
	return n > 100;
}

static void test_waiting(void)
{
	printf("A call to the MS in a conversation\n");
	conversation();
	CHECK(call_down_setup(2, "777", TYPE_SUBSCRIBER, MS_NUMBER) == 0, "taken (not busy)");
	CHECK(trans->leg[1].callref == 2 && trans->leg[1].state == LEG_ALERTING && waiting_ref == 2 && alerting_ref == 0,
		"it waits, its caller is told it alerts as a waiting call");
	CHECK(cw_tone_heard(), "the call waiting tone towards the MS");
	CHECK(call_down_setup(3, "888", TYPE_SUBSCRIBER, MS_NUMBER) == -CAUSE_BUSY, "a third call: busy");
	advance(31.0);
	CHECK(trans->leg[1].callref == 0 && release_count[2] == 1 && release_cause[2] == CAUSE_NOANSWER, "not taken within 30 s: no answer (#19) to its caller");
	CHECK(trans->callref == 1 && release_count[1] == 0, "the conversation goes on");
}

static void test_r2(void)
{
	transaction_t *t;

	printf("R2: hold and take, then swap\n");
	conversation();
	call_down_setup(2, "777", TYPE_SUBSCRIBER, MS_NUMBER);
	recall('2');
	CHECK(answer_ref == 2 && trans->leg[1].state == LEG_ACTIVE && trans->leg[0].state == LEG_HELD && hold_state[1] == 1,
		"R2: the waiting call answered, the first held");
	CHECK(!cw_tone_heard(), "no call waiting tone after it");
	CHECK(tc->active_state == ACTIVE_STATE_VOICE && tc->dsp_mode == DSP_MODE_AUDIO, "back in the conversation");
	recall('2');
	CHECK(trans->leg[0].state == LEG_ACTIVE && trans->leg[1].state == LEG_HELD && hold_state[1] == 0 && hold_state[2] == 1,
		"R2 again: back to the first, the second held");
	recall(0);
	CHECK(trans->leg[0].state == LEG_HELD && trans->leg[1].state == LEG_ACTIVE && hold_state[1] == 1 && hold_state[2] == 0,
		"R alone (no digit): swapped");
	call_down_release(2, CAUSE_NORMAL);
	CHECK(release_count[1] == 0 && tc->state != STATE_ACTIVE, "the call talked in ends, the other held: the link ends, the held call stays");
	link_cleared();
	advance(3.5);
	t = paged_for(1);
	CHECK(t && t->resume_held && !strcmp(t->caller_id, "555"), "3 s later the MS is paged for its held call (555)");
	if (t) {
		/* the MS rings on the traffic channel and answers (L(14)) */
		t->cc_phase = CC_PHASE_NONE;
		t->nmt = tc;
		tc->trans = t;
		tc->state = STATE_MT_RINGING;
		answer_ref = 0;
		ms_frame(NMT_MESSAGE_13a, 0xeeeee, 0);
		CHECK(hold_state[1] == 0 && answer_ref == 0 && !t->resume_held, "the MS answers: the held call resumed (not answered again)");
	}
	call_down_release(1, CAUSE_NORMAL);
	CHECK(!paged_for(1), "its far end hangs up: gone");
}

static void test_r1(void)
{
	printf("R1: end the call talked in, take the other\n");
	conversation();
	call_down_setup(2, "777", TYPE_SUBSCRIBER, MS_NUMBER);
	recall('1');
	CHECK(release_count[1] == 1 && answer_ref == 2 && trans->callref == 2 && trans->leg[1].callref == 0
	 && trans->leg[0].state == LEG_ACTIVE, "R1 with a waiting call: the first ended, the waiting one answered");
	call_down_setup(3, "888", TYPE_SUBSCRIBER, MS_NUMBER);
	recall('2');
	recall('1');
	CHECK(release_count[3] == 1 && trans->callref == 2 && trans->leg[1].callref == 0 && trans->leg[0].state == LEG_ACTIVE
	 && hold_state[2] == 0, "R1 talking in the second: it ended, back to the first");
}

static void test_r0(void)
{
	printf("R0: refuse the waiting call\n");
	conversation();
	call_down_setup(2, "777", TYPE_SUBSCRIBER, MS_NUMBER);
	recall('0');
	CHECK(release_count[2] == 1 && release_cause[2] == CAUSE_REJECTED && trans->leg[1].callref == 0 && trans->callref == 1,
		"R0: call rejected (#21) to its caller, the conversation goes on");
	recall('0');
	CHECK(trans->callref == 1 && release_count[1] == 0, "R0 with nothing waiting: the recall as before");
}

static void test_caller_gives_up(void)
{
	transaction_t *t;

	printf("The waiting caller gives up; the MS hangs up\n");
	conversation();
	call_down_setup(2, "777", TYPE_SUBSCRIBER, MS_NUMBER);
	call_down_release(2, CAUSE_NORMAL);
	CHECK(trans->leg[1].callref == 0 && trans->callref == 1 && release_count[2] == 0, "the caller gives up: gone, the call goes on");
	call_down_setup(3, "888", TYPE_SUBSCRIBER, MS_NUMBER);
	ms_frame(NMT_MESSAGE_13a, 0x11111, 0);
	CHECK(release_count[1] == 1 && release_count[3] == 0, "the MS hangs up: its call released, the waiting one stays");
	link_cleared();
	advance(3.5);
	t = paged_for(3);
	CHECK(t && !t->resume_held && !strcmp(t->caller_id, "888"), "3 s later the MS is paged for the waiting call (888)");
	call_down_release(3, CAUSE_NORMAL);

	printf("The held call's far end hangs up before the MS is called again\n");
	conversation();
	call_down_setup(2, "777", TYPE_SUBSCRIBER, MS_NUMBER);
	recall('2');
	ms_frame(NMT_MESSAGE_13a, 0x11111, 0);
	CHECK(release_count[2] == 1 && release_count[1] == 0, "the MS hangs up talking in the second: it ends, the held one stays");
	link_cleared();
	call_down_release(1, CAUSE_NORMAL);
	advance(3.5);
	CHECK(!paged_for(1), "the held call's far end hung up meanwhile: no page");
}

/* the supervisory signal (450-1 4.5) is there; frames of other stations arrive (an idle frame, a
 * frame of another MS): they do not start the alarm of this call */
static void test_supervisory_foreign_frames(void)
{
	frame_t frame;

	printf("Supervisory alarm: frames of other stations\n");
	conversation();
	tc->supervisory = 1;
	nmt_rx_super(tc, 1, 1.0);
	ms_frame(NMT_MESSAGE_15, 0, 0);
	memset(&frame, 0, sizeof(frame));
	frame.mt = NMT_MESSAGE_13a;
	frame.channel_no = nmt_encode_channel(450, atoi(tc->sender.kanal), tc->sysinfo.ms_power);
	frame.ms_country = nmt_digits2value("5", 1);
	frame.ms_number = nmt_digits2value("654321", 6);
	frame.line_signal = 0x00000;
	nmt_receive_frame(tc, encode_frame(450, &frame, 0) + 26, 1.0, 1.0, 1);
	advance(21.0);
	CHECK(release_count[1] == 0 && tc->state == STATE_ACTIVE, "the signal stays, frames of others came: the call goes on after 20 s");
	tc->supervisory = 0;
	while (get_transaction_list())
		destroy_transaction(get_transaction_list());
	tc->trans = NULL;
	tc->state = STATE_IDLE;
}

static char heard[16];
static double heard_low, heard_high;

static void hear_digit(void __attribute__((unused)) *priv, char digit, dtmf_meas_t *meas)
{
	size_t n = strlen(heard);

	if (n < sizeof(heard) - 1)
		heard[n] = digit;
	heard_low = meas->amplitude_low;
	heard_high = meas->amplitude_high;
}

/* the digits in what the base station transmits within this time */
static const char *hear(double seconds)
{
	sample_t samples[960];
	uint8_t power[960];
	dtmf_dec_t dec;
	int n;

	memset(heard, 0, sizeof(heard));
	if (dtmf_decode_init(&dec, NULL, hear_digit, 48000, 10.0, 0.05, DTMF_FREQ_MARGIN_PERCENT_DEFAULT) < 0)
		return "error";
	for (n = 0; n < (int)(seconds * 50.0); n++) {
		sender_send(&tc->sender, samples, power, 960);
		dtmf_decode(&dec, samples, 960);
	}
	dtmf_decode_exit(&dec);
	return heard;
}

static int told[2][2];	/* a call and how many samples of its audio */

static void audio_tap(int callref, int to_phone, const int16_t __attribute__((unused)) *spl, int num)
{
	int i = told[0][0] && told[0][0] != callref;

	if (!to_phone)
		return;
	told[i][0] = callref;
	told[i][1] += num;
}

void __real_call_up_answer(int callref, const char *connect_id);

/* digits from the network (RFC 4733, SIP INFO) are tones to the MS, each in the call it belongs to */
static void test_dtmf(void)
{
	int first, second;

	printf("DTMF digits from the network\n");
	first = call_up_setup("5123456", "555", OSMO_CC_NETWORK_UNDEFINED, "");
	second = call_up_setup("5123456", "777", OSMO_CC_NETWORK_UNDEFINED, "");
	__real_call_up_answer(first, "555");
	__real_call_up_answer(second, "777");
	conversation();
	trans->callref = first;
	call_dtmf_queue(first, "159D");
	CHECK(!strcmp(hear(2.5), "159D"), "the MS hears them");
	printf("       amplitude of the tones %.2f and %.2f (speech 1.0)\n", heard_low, heard_high);
	tc->compandor = !tc->compandor;
	call_dtmf_queue(first, "0#");
	CHECK(!strcmp(hear(1.5), "0#"), "also with the compandor switched over");
	tc->compandor = !tc->compandor;

	call_down_setup(second, "777", TYPE_SUBSCRIBER, MS_NUMBER);
	recall('2');
	CHECK(trans->leg[0].state == LEG_HELD && trans->leg[1].state == LEG_ACTIVE && tc->dsp_mode == DSP_MODE_AUDIO, "the second call is talked in");
	memset(told, 0, sizeof(told));
	call_set_audio_tap(audio_tap);
	hear(1.0);
	call_set_audio_tap(NULL);
	CHECK(told[0][0] == first && told[1][0] == second && told[0][1] == 8000 && told[1][1] == 8000, "a second of audio of both calls is told");
	call_dtmf_queue(second, "7");
	CHECK(!strcmp(hear(1.0), "7"), "a digit of the second call");
	call_dtmf_queue(first, "3");
	CHECK(!strcmp(hear(1.0), ""), "a digit of the held call is not heard");
	recall('2');
	CHECK(trans->leg[0].state == LEG_ACTIVE && !strcmp(hear(1.0), ""), "nor later, when it is taken back");
}

int main(void)
{
	const char *argv[1] = { NULL };

	loglevel = LOGL_ERROR;
	if (call_init("test", 0, 0, 0, 0, argv, 0, "sweden") < 0)
		return 1;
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
	/* a calling channel: the MS is paged there when it is called again */
	if (nmt_create(450, "SE", "201", CHAN_TYPE_CC, "none", 0, 48000, 0.0, 0.0, 0, 0, NULL, NULL, NULL, NULL,
		1, 0, 0, 1, 0, "767", 0, 0, 0, 8, 0, -1, 0, 0, 0, 0, 0) < 0) {
		printf("nmt_create failed\n");
		return 1;
	}

	test_waiting();
	test_r2();
	test_r1();
	test_r0();
	test_caller_gives_up();
	test_supervisory_foreign_frames();
	test_dtmf();

	if (failures) {
		printf("%d check(s) failed\n", failures);
		return 1;
	}
	printf("all checks passed\n");
	return 0;
}
