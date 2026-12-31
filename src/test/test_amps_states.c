/* AMPS base station: the orders on the forward voice channel (audit, change power, flash with info,
 * message waiting) in the tasks TIA/EIA-553-A lets the mobile station take them: Waiting for Order
 * (2.6.4.3.1, the alert not confirmed yet), Waiting for Answer (2.6.4.3.2, ringing), Conversation
 * (2.6.4.4). The mobile's signaling tone and the timers keep the meaning of its task while an
 * order is sent (the answer is not lost), and after the order the task goes on.
 *
 * The transaction is set up in its state directly, the frames are taken from the FVC encoder,
 * the signaling tone is given to amps_rx_signaling_tone(), a timer to transaction_timeout().
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/cause.h"
#include "../libmobile/main_mobile.h"
#include "../libmobile/subscribers.h"
#include "../amps/amps.h"
#include "../amps/frame.h"
#include "../amps/dsp.h"
#include "../libtime/get_time.h"
#include "../libcontrol/control_fifo.h"
#include "../amps/amps_control.h"
#include "../libcontrol/control.h"
#include <osmocom/cc/g711.h>
#include <errno.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/socket.h>
#include <sys/un.h>

/* what amps_main.c gives the AMPS library */
const int tacs = 0;
const int jtacs = 0;
const struct number_lengths number_lengths[] = {
	{ 10, "AMPS number (NPA-XXX-XXXX)" },
	{ 0, NULL }
};
const char *number_prefixes[] = {
	"1xxxxxxxxxx",
	"+1xxxxxxxxxx",
	NULL
};

static int failures;

#define CHECK(cond, msg) do { \
	if (cond) { \
		printf("  OK   %s\n", msg); \
	} else { \
		printf("  FAIL %s\n", msg); \
		failures++; \
	} \
} while (0)

#define NUMBER "2162177526"

/* the audio of the mobile towards the network: per callref the last frame's first sample (link with
 * --wrap=call_up_audio) */
#define MAX_REF 64
static double up_audio[MAX_REF];
static int up_audio_count[MAX_REF];

/* call control (linked with --wrap): what the base station tells the network */
static int setup_count, next_callref = 2, hold_state[MAX_REF], flash_count, release_count[MAX_REF];
static char setup_dialing[33];

int __wrap_call_up_setup(const char *callerid, const char *dialing, uint8_t network, const char *network_id);
int __wrap_call_up_setup(const char *callerid, const char *dialing, uint8_t network, const char *network_id)
{
	(void)callerid; (void)network; (void)network_id;
	setup_count++;
	snprintf(setup_dialing, sizeof(setup_dialing), "%s", dialing);
	return next_callref++;
}

void __wrap_call_up_hold(int callref, int held);
void __wrap_call_up_hold(int callref, int held)
{
	if (callref > 0 && callref < MAX_REF)
		hold_state[callref] = held;
}

static int alerting_ref, waiting_ref, answer_ref;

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
void __wrap_call_up_answer(int callref, const char *connect_id)
{
	(void)connect_id;
	answer_ref = callref;
}

void __wrap_call_up_flash(int callref);
void __wrap_call_up_flash(int callref)
{
	(void)callref;
	flash_count++;
}

void __wrap_call_up_release(int callref, int cause);
void __wrap_call_up_release(int callref, int cause)
{
	(void)cause;
	if (callref > 0 && callref < MAX_REF)
		release_count[callref]++;
}

void __wrap_call_up_audio(int callref, sample_t *samples, int count);
void __wrap_call_up_audio(int callref, sample_t *samples, int count)
{
	(void)count;
	if (callref > 0 && callref < MAX_REF) {
		up_audio[callref] = samples[0];
		up_audio_count[callref]++;
	}
}

/* a voice channel with the phone's transaction in a state */
static amps_t *vc;
static transaction_t *trans;

static void channel_free(amps_t *amps)
{
	display_measurements_exit(&amps->sender.dispmeas);
	free(amps);
}

static void setup(enum amps_trans_state state)
{
	uint32_t min1;
	uint16_t min2;

	if (vc) {
		while (vc->trans_list)
			destroy_transaction(vc->trans_list);
	} else {
		vc = calloc(1, sizeof(*vc));
		vc->sender.samplerate = 96000;
		vc->sender.kanal = "356";
		display_measurements_init(&vc->sender.dispmeas, 96000, vc->sender.kanal);
		vc->chan_type = CHAN_TYPE_VC;
		vc->sat = 0;
		vc->si.vmac = 4;
		sender_head = &vc->sender;
	}
	amps_number2min(NUMBER, &min1, &min2);
	trans = create_transaction(vc, state, min1, min2, 0, 0, 0, 0, 356);
	trans->sat_detected = 1;
	vc->dsp_mode = DSP_MODE_AUDIO_RX_AUDIO_TX;
}

/* the FVC frames until the order is out (at most a few); the states it went through are noted */
static int went_through[TRANS_SILENT_PAGE_MAINTENANCE_SEND + 1];

static void send_frames(void)
{
	char bits[2000];
	int i;

	memset(went_through, 0, sizeof(went_through));
	for (i = 0; i < 10 && vc->dsp_mode == DSP_MODE_AUDIO_RX_FRAME_TX; i++) {
		amps_encode_frame_fvc(vc, bits);
		went_through[trans->state] = 1;
	}
}

static void test_ringing_answer_during_order(void)
{
	printf("Message waiting while ringing, the phone answers while it is sent\n");
	setup(TRANS_CALL_MT_ANSWER_WAIT);
	CHECK(amps_mwi(NUMBER, 3) == 0, "message waiting taken while ringing");
	CHECK(trans->state == TRANS_CALL_MWI, "the order goes on the FVC");
	amps_rx_signaling_tone(vc, 0, 1.0);	/* ST off with SAT: answered */
	CHECK(trans->state == TRANS_CALL_MWI && trans->order_return_state == TRANS_CALL,
		"the answer during the order is taken: the call, the order goes again in it");
	send_frames();
	CHECK(trans->state == TRANS_CALL && vc->dsp_mode == DSP_MODE_AUDIO_RX_AUDIO_TX, "then the call with audio");
}

static void test_busy(void)
{
	int n = 0;
	transaction_t *t;

	printf("Message waiting to a phone in another procedure\n");
	setup(TRANS_CALL_MT_ASSIGN_CONFIRM);
	CHECK(amps_mwi(NUMBER, 1) == -CAUSE_BUSY, "busy");
	for (t = vc->trans_list; t; t = t->next)
		n++;
	CHECK(n == 1, "no second transaction for the same phone");
}

static void test_ringing_order_back(void)
{
	printf("Audit, change power and flash with info while ringing: back to ringing\n");
	setup(TRANS_CALL_MT_ANSWER_WAIT);
	CHECK(amps_audit_order(NUMBER) == 0, "audit taken while ringing");
	CHECK(trans->state == TRANS_CALL_AUDIT, "on the FVC, not the FOCC");
	send_frames();
	CHECK(trans->state == TRANS_CALL_MT_ANSWER_WAIT, "back to ringing after the audit");
	CHECK(vc->dsp_mode == DSP_MODE_AUDIO_RX_AUDIO_TX, "ringing: audio as before");
	CHECK(amps_change_power_order(NUMBER, 3) == 0, "change power taken while ringing");
	send_frames();
	CHECK(trans->state == TRANS_CALL_MT_ANSWER_WAIT, "back to ringing after change power");
	CHECK(amps_flash_with_info(NUMBER, "Hi", 0, 3) == 0, "flash with info taken while ringing");
	send_frames();
	CHECK(trans->state == TRANS_CALL_MT_ANSWER_WAIT, "back to ringing after flash with info");
}

/* The FIFO test commands flashcri / flashtci / alertcri / alerttci send Flash / Alert With Info with
 * ORDQ 1 (CRI) / 2 (TCI) - not in 553-A (Table 3.7.1-1, PDF p.108 [92]: ORDQ 000 only, the rest
 * reserved), a test tool. They were reset to ORDQ 0 by the order's state (alertcri even sent a
 * plain Alert). A Flash With Info after them is characters again (ORDQ 0). */
static void test_cri_tci(void)
{
	printf("Flash / Alert With Info with CRI / TCI (test commands, ORDQ 1 / 2)\n");
	setup(TRANS_CALL);
	CHECK(amps_flash_with_cri(NUMBER, "1234,5678") == 0, "flashcri taken in the call");
	send_frames();
	CHECK(vc->tx_fvc_order == 18 && vc->tx_fvc_ordq == 1, "Flash With Info sent with ORDQ 1 (CRI)");
	CHECK(amps_flash_with_tci(NUMBER, "1111,2222") == 0, "flashtci taken in the call");
	send_frames();
	CHECK(vc->tx_fvc_order == 18 && vc->tx_fvc_ordq == 2, "Flash With Info sent with ORDQ 2 (TCI)");
	CHECK(amps_flash_with_info(NUMBER, "Hi", 0, 3) == 0, "flash with info taken in the call");
	send_frames();
	CHECK(vc->tx_fvc_order == 18 && vc->tx_fvc_ordq == 0, "then a Flash With Info with characters: ORDQ 0");
	setup(TRANS_CALL);
	CHECK(amps_alert_with_cri(NUMBER, "1234") == 0, "alertcri taken in the call");
	send_frames();
	CHECK(vc->tx_fvc_order == 17 && vc->tx_fvc_ordq == 1, "Alert With Info sent with ORDQ 1 (CRI), not a plain Alert");
	setup(TRANS_CALL);
	CHECK(amps_alert_with_tci(NUMBER, "1111") == 0, "alerttci taken in the call");
	send_frames();
	CHECK(vc->tx_fvc_order == 17 && vc->tx_fvc_ordq == 2, "Alert With Info sent with ORDQ 2 (TCI)");
	amps_rx_signaling_tone(vc, 1, 1.0);	/* the phone confirms: it rings */
	CHECK(trans->info_ordq == 0, "confirmed: the next alert is an ordinary one");
}

static void test_alert_wait(void)
{
	printf("The alert not confirmed yet (Waiting for Order)\n");
	setup(TRANS_CALL_MT_ALERT_CONFIRM);
	vc->dsp_mode = DSP_MODE_AUDIO_RX_SILENCE_TX;
	CHECK(amps_flash_with_info(NUMBER, "Hi", 0, 3) < 0, "flash with info is not taken before it rings");
	CHECK(amps_change_power_order(NUMBER, 2) == 0, "change power taken");
	send_frames();
	CHECK(trans->state == TRANS_CALL_MT_ALERT_CONFIRM, "back to the alert wait");
	CHECK(vc->dsp_mode == DSP_MODE_AUDIO_RX_SILENCE_TX, "alert wait: silence as before");
	/* the phone confirms the alert while an order is sent: it rings */
	CHECK(amps_audit_order(NUMBER) == 0, "audit taken");
	amps_rx_signaling_tone(vc, 1, 1.0);
	CHECK(trans->state == TRANS_CALL_AUDIT && trans->order_return_state == TRANS_CALL_MT_ANSWER_WAIT,
		"the alert confirmation during the order: ringing, the order goes again in it");
	send_frames();
	CHECK(trans->state == TRANS_CALL_MT_ANSWER_WAIT && vc->dsp_mode == DSP_MODE_AUDIO_RX_AUDIO_TX,
		"then ringing with audio");
	/* the alert timer runs out while an order is sent: the alert again, then the order */
	setup(TRANS_CALL_MT_ALERT_CONFIRM);
	trans->alert_retry = 1;
	CHECK(amps_mwi(NUMBER, 1) == 0, "message waiting taken");
	transaction_timeout(trans);
	CHECK(trans->state == TRANS_CALL_MT_ALERT, "the alert timeout during the order: the alert again");
	send_frames();
	CHECK(went_through[TRANS_CALL_MT_ALERT_SEND] && went_through[TRANS_CALL_MWI_SEND],
		"the alert, then the order is sent");
	CHECK(trans->state == TRANS_CALL_MT_ALERT_CONFIRM && vc->dsp_mode == DSP_MODE_AUDIO_RX_SILENCE_TX
		&& trans->pending_order == TRANS_NULL, "then the alert wait");
}

static void test_call(void)
{
	printf("In the conversation\n");
	setup(TRANS_CALL);
	CHECK(amps_audit_order(NUMBER) == 0, "audit taken");
	CHECK(amps_audit_order(NUMBER) < 0, "a second audit while the first is sent: busy (not on the FOCC)");
	CHECK(trans->state == TRANS_CALL_AUDIT, "the first stays on the FVC");
	send_frames();
	CHECK(trans->state == TRANS_CALL && vc->dsp_mode == DSP_MODE_AUDIO_RX_AUDIO_TX, "back to the call with audio");
	/* the phone's release (its tone of 1.8 s) during an order */
	CHECK(amps_change_power_order(NUMBER, 5) == 0, "change power taken");
	amps_rx_signaling_tone(vc, 1, 1.0);
	CHECK(trans->st_start_time != 0.0, "the tone during the order is timed as in the call");
}

/* TIA/EIA-553-A 2.6.4.4 (PDF p.75 [printed 59]): an order received while the phone sends a flash ends the flash, the
 * flash is then not valid (on air: audits back to back, the user's flash never came). In the call an
 * order waits while the phone's signaling tone is on, and goes at its end. One whose message has
 * started is sent to its end. On the sample clock (the flash timed as 400 ms). */
static void test_flash_order_wait(void)
{
	printf("Orders in the conversation while the phone sends its signaling tone\n");
	sample_clock_set_start(1000.0);
	sample_clock_start();
	setup(TRANS_CALL);
	amps_rx_signaling_tone(vc, 1, 1.0);	/* the flash starts */
	CHECK(amps_audit_order(NUMBER) == 0, "audit taken during the flash");
	send_frames();
	CHECK(trans->state == TRANS_CALL_AUDIT && !went_through[TRANS_CALL_AUDIT_SEND] && vc->dsp_mode == DSP_MODE_AUDIO_RX_AUDIO_TX,
		"it waits: not sent, voice on the FVC");
	sample_clock_advance(38400, 96000);	/* 400 ms */
	amps_rx_signaling_tone(vc, 0, 1.0);	/* the flash ends */
	CHECK(vc->dsp_mode == DSP_MODE_AUDIO_RX_FRAME_TX, "at the end of the flash it goes");
	send_frames();
	CHECK(went_through[TRANS_CALL_AUDIT_SEND] && trans->state == TRANS_CALL && vc->dsp_mode == DSP_MODE_AUDIO_RX_AUDIO_TX,
		"sent, back to the call");

	/* Send Called-Address the same way */
	amps_rx_signaling_tone(vc, 1, 1.0);
	CHECK(amps_send_called_address(NUMBER) == 0, "send called-address taken during the tone");
	send_frames();
	CHECK(!went_through[TRANS_CALL_DIGITS_REQUEST_SEND], "Order 8 waits for the end of the tone");
	sample_clock_advance(38400, 96000);
	amps_rx_signaling_tone(vc, 0, 1.0);
	send_frames();
	CHECK(went_through[TRANS_CALL_DIGITS_REQUEST_SEND] && trans->state == TRANS_CALL, "then it is sent");

	/* an order whose message has started goes to its end */
	CHECK(amps_audit_order(NUMBER) == 0, "audit taken");
	{
		char bits[2000];

		amps_encode_frame_fvc(vc, bits);
	}
	CHECK(trans->state == TRANS_CALL_AUDIT_SEND, "its message started");
	amps_rx_signaling_tone(vc, 1, 1.0);
	send_frames();
	CHECK(trans->state == TRANS_CALL, "the tone came on while it was sent: sent to its end");
	sample_clock_advance(38400, 96000);
	amps_rx_signaling_tone(vc, 0, 1.0);

	/* the fast detector's gate (amps_rx_st_gate()): an order waits while it is open; a gate the
	 * slow detector never confirms (a blip) lets it go when it closes, no flash */
	trans->flash_pending = 0;
	amps_rx_st_gate(vc, 1);
	CHECK(amps_audit_order(NUMBER) == 0, "audit taken while the gate is open");
	send_frames();
	CHECK(trans->state == TRANS_CALL_AUDIT && !went_through[TRANS_CALL_AUDIT_SEND] && vc->dsp_mode == DSP_MODE_AUDIO_RX_AUDIO_TX,
		"it waits for the gate");
	sample_clock_advance(7680, 96000);	/* 80 ms */
	amps_rx_st_gate(vc, 0);
	CHECK(vc->dsp_mode == DSP_MODE_AUDIO_RX_FRAME_TX, "the gate closes, the slow detector never saw the tone: it goes");
	send_frames();
	CHECK(went_through[TRANS_CALL_AUDIT_SEND] && trans->state == TRANS_CALL && !trans->flash_pending, "sent, no flash");

	/* both: it goes when both are off */
	amps_rx_st_gate(vc, 1);
	CHECK(amps_audit_order(NUMBER) == 0, "audit taken while the gate is open");
	send_frames();
	amps_rx_signaling_tone(vc, 1, 1.0);
	amps_rx_st_gate(vc, 0);
	CHECK(trans->state == TRANS_CALL_AUDIT && vc->dsp_mode == DSP_MODE_AUDIO_RX_AUDIO_TX,
		"the gate closes, the slow detector still shows the tone: it waits");
	sample_clock_advance(38400, 96000);
	amps_rx_signaling_tone(vc, 0, 1.0);
	CHECK(vc->dsp_mode == DSP_MODE_AUDIO_RX_FRAME_TX, "the slow detector's tone off: it goes");
	send_frames();
	CHECK(went_through[TRANS_CALL_AUDIT_SEND] && trans->state == TRANS_CALL, "sent, back to the call");

	/* a gate without SAT is not taken (553-A 3.6.4) */
	trans->sat_detected = 0;
	amps_rx_st_gate(vc, 1);
	CHECK(!trans->st_gate, "no gate without SAT");
	trans->sat_detected = 1;
}

/* The phone takes the first repeat of the voice channel designation it decodes and comes over; the
 * transaction moves to the voice channel when the designation is out. The phone's SAT there before
 * that (the detector reports it once) is kept and confirms the channel when the transaction comes
 * (it was dropped: "SAT signal without transaction", then no SAT for 5 s, the call released). */
/* Two calls of one mobile (call 1 = leg 0, call 2 = leg 1): the mobile hears the calls it talks to,
 * a held one is not heard and gets nothing, a waiting one is not heard yet; in the conference each
 * call gets the mobile and the other call. */
static void test_legs_audio(void)
{
	sample_t a[160], b[160], out[160], mob[160];
	int i;
	uint8_t payload[320];
	jitter_frame_t *jf;

	printf("Two calls of a mobile: the audio\n");
	setup(TRANS_CALL);
	trans->callref = 1;
	for (i = 0; i < 160; i++) {
		a[i] = 1.0;
		b[i] = 2.0;
		mob[i] = 0.5;
	}
	amps_legs_mix_down(trans, a, b, out, 160);
	CHECK(out[0] == 1.0, "one call: it is heard");
	memset(up_audio_count, 0, sizeof(up_audio_count));
	amps_legs_up_audio(trans, mob);
	CHECK(up_audio_count[1] == 1 && up_audio[1] == 0.5, "one call: it gets the mobile");

	CHECK(amps_leg_add(trans, 2, LEG_DIALED, LEG_SETUP, "2345") == 0, "a second call made");
	CHECK(amps_leg_add(trans, 3, LEG_WAITING, LEG_ALERTING, "3456") < 0, "a third one: refused");
	amps_leg_set(trans, 0, LEG_HELD);
	amps_legs_mix_down(trans, a, b, out, 160);
	CHECK(out[0] == 2.0, "the first held, the second made: only the second heard (its ringback)");
	memset(up_audio_count, 0, sizeof(up_audio_count));
	amps_legs_up_audio(trans, mob);
	CHECK(up_audio_count[1] == 0 && up_audio_count[2] == 1, "the mobile talks to the second only");

	amps_leg_set(trans, 0, LEG_NONE);
	amps_leg_set(trans, 1, LEG_ALERTING);
	amps_legs_mix_down(trans, a, b, out, 160);
	CHECK(out[0] == 1.0, "a waiting call: not heard");

	amps_leg_set(trans, 0, LEG_CONF);
	amps_leg_set(trans, 1, LEG_CONF);
	amps_legs_mix_down(trans, a, b, out, 160);
	CHECK(out[0] == 3.0, "the conference: both heard");
	memset(up_audio_count, 0, sizeof(up_audio_count));
	amps_legs_up_audio(trans, mob);
	CHECK(up_audio[1] == 2.5 && up_audio[2] == 1.5, "the conference: each call gets the mobile and the other call");

	/* the network's audio of the second call goes to its own buffer (unlocked by a first load) */
	memset(payload, 0, sizeof(payload));
	jitter_load_samples(&trans->leg[1].dejitter, payload, 160, 2, jitter_conceal_s16, NULL);
	call_down_audio(NULL, NULL, 2, 1, 1, 160, 1234, payload, sizeof(payload));
	jf = trans->leg[1].dejitter.frame_list;
	CHECK(jf != NULL, "the network's audio of the second call: to its buffer");
	amps_leg_clear(trans, 1, 0);
	CHECK(trans->leg[1].callref == 0, "the second call cleared");
}

static void advance(double seconds);
static void flash(void);
static void called_address(const char *digits);

/* a mobile in a call on its voice channel, call 1 to 555 (callref 1), on the sample clock */
static void call_to_555(void)
{
	setup(TRANS_CALL);
	vc->state = STATE_BUSY;
	trans->callref = 1;
	strcpy(trans->dialing, "555");
	memset(hold_state, 0, sizeof(hold_state));
	memset(release_count, 0, sizeof(release_count));
	setup_count = flash_count = 0;
}

/* a flash, Order 8 one second later, its answer 0.13 s after it (digits NULL: none) */
static void flash_with(const char *digits)
{
	flash();
	advance(1.0);
	send_frames();
	advance(0.13);
	if (digits)
		called_address(digits);
	else
		advance(1.0);
}

/* The flash of a mobile with one call, by its called address: new digits make a second call (the
 * first held), none or the number of its call is the flash to the network as before. No answer to
 * Send Called-Address: the phone did not take the flash (553-A 2.6.4.4, PDF p.75-76 [59-60]),
 * nothing is done. */
static void test_flash_new_call(void)
{
	int ref;

	printf("A flash with one call\n");
	sample_clock_set_start(3000.0);
	sample_clock_start();
	call_to_555();
	flash_with(NULL);
	CHECK(flash_count == 0 && setup_count == 0 && !trans->flash_pending && trans->leg[0].state != LEG_HELD,
		"no called address: the flash not confirmed by the phone, nothing done");
	flash_with("");
	CHECK(flash_count == 1 && setup_count == 0, "SEND alone (no digits): the flash to the network");
	flash_with("555");
	CHECK(flash_count == 2 && setup_count == 0, "the number of its call: the flash to the network");

	flash_with("2345");
	ref = trans->leg[1].callref;
	CHECK(setup_count == 1 && !strcmp(setup_dialing, "2345") && ref > 0, "new digits: a second call to them");
	CHECK(trans->leg[1].state == LEG_SETUP && trans->leg[0].state == LEG_HELD && hold_state[1] == 1,
		"the first call held (the network told), the second one heard");
	CHECK(flash_count == 2, "no flash to the network");
	call_down_answer(ref, NULL);
	CHECK(trans->leg[1].state == LEG_ACTIVE, "the second call answered");
	call_down_release(ref, CAUSE_NORMAL);
	CHECK(trans->leg[1].callref == 0 && trans->recall && trans->state == TRANS_CALL_MT_ALERT,
		"the second call ends: the mobile is rung for the first (held)");
	send_frames();
	amps_rx_signaling_tone(vc, 1, 1.0);	/* it rings */
	advance(2.0);
	amps_rx_signaling_tone(vc, 0, 1.0);	/* answered */
	CHECK(trans->state == TRANS_CALL && trans->leg[0].state == LEG_ACTIVE && hold_state[1] == 0 && !trans->recall,
		"answered: back to the first (resumed)");

	/* the first one ends while the second is there: the mobile goes on with the second */
	flash_with("3456");
	ref = trans->leg[1].callref;
	call_down_answer(ref, NULL);
	call_down_release(1, CAUSE_NORMAL);
	CHECK(trans->callref == ref && trans->leg[1].callref == 0 && trans->state == TRANS_CALL,
		"the first call ends: the second goes on as the call");
	vc->state = STATE_IDLE;
}

/* A flash with two calls: a second call the mobile made: the conference, then dropping the last one
 * added; not answered yet: given up. A waiting call (answered): from the one to the other. New digits
 * with two calls: not acted on. */
static void test_flash_two_calls(void)
{
	int ref;

	printf("A flash with two calls\n");
	sample_clock_set_start(4000.0);
	sample_clock_start();
	call_to_555();
	flash_with("2345");
	ref = trans->leg[1].callref;
	flash_with("");
	CHECK(trans->leg[1].callref == 0 && trans->leg[0].state == LEG_ACTIVE && release_count[ref] == 1 && hold_state[1] == 0,
		"the second call not answered yet: given up, back to the first");

	flash_with("2345");
	ref = trans->leg[1].callref;
	call_down_answer(ref, NULL);
	flash_with("4567");
	CHECK(setup_count == 2 && trans->leg[1].callref == ref, "new digits with two calls: not acted on");
	flash_with("");
	CHECK(trans->leg[0].state == LEG_CONF && trans->leg[1].state == LEG_CONF && hold_state[1] == 0 && hold_state[ref] == 0,
		"answered: the conference of both (the first resumed)");
	flash_with("555");
	CHECK(trans->leg[1].callref == 0 && release_count[ref] == 1 && trans->leg[0].state == LEG_ACTIVE,
		"a flash in the conference: the last one added dropped");
	CHECK(flash_count == 0, "no flash to the network");

	/* a waiting call, answered: from the one to the other */
	CHECK(amps_leg_add(trans, 7, LEG_WAITING, LEG_ACTIVE, "6789") == 0, "a waiting call, answered");
	amps_leg_set(trans, 0, LEG_HELD);
	flash_with(NULL);
	CHECK(trans->leg[0].state == LEG_HELD && trans->leg[1].state == LEG_ACTIVE,
		"a flash the phone does not confirm (no called address): the lines stay");
	flash_with("");
	CHECK(trans->leg[0].state == LEG_ACTIVE && trans->leg[1].state == LEG_HELD && hold_state[1] == 0 && hold_state[7] == 1,
		"a flash: back to the first, the second held");
	flash_with("6789");
	CHECK(trans->leg[0].state == LEG_HELD && trans->leg[1].state == LEG_ACTIVE && hold_state[1] == 1 && hold_state[7] == 0,
		"a flash (the number of the second): to the second, the first held");
	amps_leg_clear(trans, 1, 0);
	vc->state = STATE_IDLE;
}

/* Call waiting: a call to the mobile in a call waits (the network told it alerts, the tone, Flash
 * With Info with the caller's number), a flash answers it (the first held), a third one is busy; not
 * answered in time: no answer; the caller gives up: gone. */
static void test_call_waiting(void)
{
	sample_t out[2400];
	int i, tone = 0;

	printf("Call waiting\n");
	sample_clock_set_start(5000.0);
	sample_clock_start();
	call_to_555();
	alerting_ref = waiting_ref = answer_ref = 0;
	CHECK(call_down_setup(40, "6789", TYPE_SUBSCRIBER, NUMBER) == 0, "a call to the mobile in a call: taken (not busy)");
	CHECK(trans->leg[1].callref == 40 && trans->leg[1].origin == LEG_WAITING && trans->leg[1].state == LEG_ALERTING && waiting_ref == 40
	 && alerting_ref == 0, "it waits, the network is told it alerts as a waiting call");
	CHECK(trans->state == TRANS_CALL_FLASH_INFO && !strcmp(vc->tx_fvc_flashinfo, "6789"), "Flash With Info with the caller's number");
	send_frames();
	memset(out, 0, sizeof(out));
	amps_legs_cw_tone(trans, out, 2400);
	for (i = 0; i < 2400; i++)
		if (out[i] != 0.0)
			tone++;
	CHECK(tone > 1000, "the call waiting tone towards the mobile");
	CHECK(call_down_setup(41, "1111", TYPE_SUBSCRIBER, NUMBER) == -CAUSE_BUSY, "a third call: busy");
	flash_with(NULL);
	CHECK(answer_ref == 0 && trans->leg[1].state == LEG_ALERTING && trans->leg[0].state != LEG_HELD,
		"a flash the phone does not confirm: the waiting call not answered");
	flash_with("");
	CHECK(answer_ref == 40 && trans->leg[1].state == LEG_ACTIVE && trans->leg[0].state == LEG_HELD && hold_state[1] == 1,
		"a flash answers it, the first held");
	memset(out, 0, sizeof(out));
	amps_legs_cw_tone(trans, out, 2400);
	CHECK(out[100] == 0.0 && out[1000] == 0.0, "no tone after the answer");
	amps_leg_clear(trans, 1, 0);

	/* not answered in time */
	call_to_555();
	call_down_setup(42, "6789", TYPE_SUBSCRIBER, NUMBER);
	send_frames();
	advance(61.0);
	CHECK(trans->leg[1].callref == 0 && release_count[42] == 1, "not answered within 60 s: released (no answer)");
	/* the caller gives up */
	call_down_setup(43, "6789", TYPE_SUBSCRIBER, NUMBER);
	send_frames();
	call_down_release(43, CAUSE_NORMAL);
	CHECK(trans->leg[1].callref == 0 && trans->leg[0].state == LEG_ACTIVE && hold_state[1] == 0, "the caller gives up: gone, the call goes on");
	vc->state = STATE_IDLE;
}

/* Recall of a held call: the call the mobile talks to ends: the mobile is rung on its voice channel
 * (Alert With Info, the held party's number), the answer resumes the held call, not answered: it is
 * released; END with a held call: the other one released, the mobile paged for the held one. */
static void test_recall(void)
{
	amps_t *cc = calloc(1, sizeof(*cc));
	transaction_t *t;
	int ref;

	printf("Recall of a held call\n");
	sample_clock_set_start(6000.0);
	sample_clock_start();
	call_to_555();
	flash_with("2345");
	ref = trans->leg[1].callref;
	call_down_answer(ref, NULL);
	answer_ref = 0;
	call_down_release(ref, CAUSE_NORMAL);
	CHECK(trans->recall && trans->state == TRANS_CALL_MT_ALERT && !strcmp(trans->caller_id, "555"),
		"the active call ends, the other held: the mobile is rung for it");
	send_frames();
	CHECK(trans->order == 17, "Alert With Info (the held party's number)");
	amps_rx_signaling_tone(vc, 1, 1.0);
	advance(3.0);
	amps_rx_signaling_tone(vc, 0, 1.0);
	CHECK(trans->state == TRANS_CALL && hold_state[1] == 0 && answer_ref == 0, "answered: the held call resumed (no new answer)");

	/* not answered */
	flash_with("3456");
	ref = trans->leg[1].callref;
	call_down_answer(ref, NULL);
	call_down_release(ref, CAUSE_NORMAL);
	send_frames();
	amps_rx_signaling_tone(vc, 1, 1.0);
	advance(61.0);
	CHECK(release_count[1] == 1, "not answered: the held call released");

	/* END with a held call: paged */
	call_to_555();
	cc->sender.samplerate = 96000;
	cc->sender.kanal = "353";
	cc->chan_type = CHAN_TYPE_CC_PC;
	cc->state = STATE_IDLE;
	cc->sender.next = &vc->sender;
	sender_head = &cc->sender;
	flash_with("4567");
	ref = trans->leg[1].callref;
	call_down_answer(ref, NULL);
	amps_rx_signaling_tone(vc, 1, 1.0);	/* END: the release tone */
	advance(1.9);
	amps_rx_signaling_tone(vc, 0, 1.0);
	t = cc->trans_list;
	CHECK(release_count[ref] == 1 && release_count[1] == 0, "END: the other call released, the held one kept");
	CHECK(t && t->state == TRANS_PAGE && t->callref == 1 && t->recall && !strcmp(t->caller_id, "555"),
		"the mobile is paged for the held call (its number)");
	if (t)
		destroy_transaction(t);
	sender_head = &vc->sender;
	vc->sender.next = NULL;
	vc->state = STATE_IDLE;
	channel_free(cc);
	trans = NULL;
}

/* Abbreviated Alert (order 1, ORDQ 1): 553-A has it for an idle phone on the FOCC (2.6.2.3, PDF
 * p.59 [43]); in the conversation the phone ignores it (2.6.4.4, p.77 [61]). It was sent on the FVC
 * in a call, and a full Alert after its timeout rang the phone. */
static void test_abb_alert(void)
{
	amps_t *cc = calloc(1, sizeof(*cc));
	transaction_t *t;

	printf("Abbreviated Alert: an idle phone's order on the FOCC\n");
	cc->sender.samplerate = 96000;
	cc->sender.kanal = "353";
	cc->chan_type = CHAN_TYPE_CC_PC;
	cc->state = STATE_IDLE;
	cc->sender.next = &vc->sender;
	sender_head = &cc->sender;
	setup(TRANS_CALL);
	CHECK(amps_abbreviated_alert(NUMBER) == -CAUSE_BUSY && trans->state == TRANS_CALL && !cc->trans_list,
		"in a call: refused, nothing sent");
	destroy_transaction(trans);
	trans = NULL;
	CHECK(amps_abbreviated_alert(NUMBER) == 0, "idle: taken");
	t = cc->trans_list;
	CHECK(t && t->state == TRANS_ABB_ALERT && t->order == 1 && t->ordq == 1 && !vc->trans_list,
		"on the control channel: order 1, ORDQ 1");
	CHECK(amps_tx_frame_focc(cc) == t && t->state == TRANS_ABB_ALERT_SEND, "the FOCC sends it");
	amps_tx_frame_focc(cc);
	CHECK(!cc->trans_list, "sent once, done (the phone confirms on the RECC)");
	{
		uint32_t min1;
		uint16_t min2;

		/* the idle phone's confirmations (Abbreviated Alert, Message Waiting) and the PCI answer:
		 * logged by name ("confirmed by"; the log shows them), no transaction */
		amps_number2min(NUMBER, &min1, &min2);
		amps_rx_recc(cc, 1, 0, 0, 0x12345678, min1, min2, 0, 1, 1, NULL, 0, 0, 0, 0);
		amps_rx_recc(cc, 1, 0, 0, 0x12345678, min1, min2, 3, 0, 5, NULL, 0, 0, 0, 0);
		amps_rx_recc(cc, 1, 0, 1, 0x12345678, min1, min2, 0, 4, 26, NULL, 0, 0, 0, 0);
		CHECK(!cc->trans_list && !vc->trans_list, "the confirmations: logged, no transaction");
	}
	/* pci to an idle phone: on the paging channel, not the first channel of the list (a VC here) */
	vc->sender.next = &cc->sender;
	cc->sender.next = NULL;
	sender_head = &vc->sender;
	CHECK(amps_pci_query(NUMBER) == 0 && cc->trans_list && cc->trans_list->state == TRANS_PCI && !vc->trans_list,
		"pci to an idle phone: on the control channel, also with a voice channel first");
	CHECK(amps_pci_query(NUMBER) == -CAUSE_BUSY && !vc->trans_list, "a second pci while the first is pending: busy");
	while (cc->trans_list)
		destroy_transaction(cc->trans_list);
	sender_head = &vc->sender;
	vc->sender.next = NULL;
	channel_free(cc);
}

/* Maintenance in the call (553-A 2.6.4.4, PDF p.76 [60]): the phone turns on its signaling tone and
 * waits for its user's answer (Waiting for Answer, 2.6.4.3.2, p.73 [57]); the answer (tone off) is
 * the call again, without a new answer to the network. Without a confirmation the call goes on.
 * Before: back to the call at the tone's start (then its long tone timed as a release), and without
 * a confirmation the state stayed (silence on the FVC). */
static void test_maintenance(void)
{
	printf("Maintenance order in the call\n");
	sample_clock_set_start(7000.0);
	sample_clock_start();
	setup(TRANS_CALL);
	vc->state = STATE_BUSY;
	trans->callref = 1;
	answer_ref = 0;
	CHECK(amps_maintenance(NUMBER) == 0, "maintenance taken in the call");
	send_frames();
	CHECK(trans->state == TRANS_CALL_MAINTENANCE_SEND, "sent, waiting for the tone");
	amps_rx_signaling_tone(vc, 1, 1.0);
	CHECK(trans->state == TRANS_CALL_MT_ANSWER_WAIT && trans->maintenance, "the tone: the phone waits for its user");
	advance(5.0);
	CHECK(trans->state == TRANS_CALL_MT_ANSWER_WAIT, "still waiting after 5 s (no release from the long tone)");
	amps_rx_signaling_tone(vc, 0, 1.0);	/* answered: tone off, SAT on */
	CHECK(trans->state == TRANS_CALL && !trans->maintenance && answer_ref == 0, "answered: the call again, no new answer");

	CHECK(amps_maintenance(NUMBER) == 0, "maintenance again");
	send_frames();
	advance(1.0);	/* no tone within the alert timeout */
	CHECK(trans->state == TRANS_CALL && vc->dsp_mode == DSP_MODE_AUDIO_RX_AUDIO_TX,
		"not confirmed: back to the call with audio");
	while (vc->trans_list)
		destroy_transaction(vc->trans_list);
	vc->state = STATE_IDLE;
	trans = NULL;
}

/* rescan (a Directed Retry): CHANPOS by the system (553-A PDF p.67 [51]: serving-system status
 * enabled = System A: channel = FIRSTCHA + 1 - CHANPOS; disabled = B: FIRSTCHA - 1 + CHANPOS;
 * FIRSTCHA A 333 / B 334 with CPA = 1, p.55 [39]). It took the direction from the serial number
 * bit S: with S against the system the second channel came out at CHANPOS 0 (dropped). */
static void rescan_on(const char *kanal, int s, int want_first_chan, int want_second_chan)
{
	amps_t *cc = calloc(1, sizeof(*cc));
	transaction_t *t;
	uint32_t min1;
	uint16_t min2;
	char text[160];
	int first = 0, second = 0;

	cc->sender.samplerate = 96000;
	cc->sender.kanal = (char *)kanal;
	cc->chan_type = CHAN_TYPE_CC_PC;
	cc->si.word2.cpa = 1;
	cc->si.word2.n_1 = 0;
	cc->si.word2.s = s;
	sender_head = &cc->sender;
	amps_number2min(NUMBER, &min1, &min2);
	t = create_transaction(cc, TRANS_PAGE_REPLY, min1, min2, 0, 0, 0, 0, 0);
	if (amps_rescan(NUMBER) == 0 && t->retry_num_channels >= 2) {
		int a = (kanal[0] == '3' && atoi(kanal) <= 333);	/* System A */

		first = a ? 333 + 1 - t->retry_channels[0] : 334 - 1 + t->retry_channels[0];
		second = a ? 333 + 1 - t->retry_channels[1] : 334 - 1 + t->retry_channels[1];
	}
	snprintf(text, sizeof(text), "rescan from channel %s (S=%d): the phone's channels %d, %d (want %d, %d)",
		kanal, s, first, second, want_first_chan, want_second_chan);
	CHECK(first == want_first_chan && second == want_second_chan, text);
	destroy_transaction(t);
	sender_head = &vc->sender;
	channel_free(cc);
}

static void test_rescan(void)
{
	printf("rescan: the Directed Retry's channel positions by the system\n");
	rescan_on("353", 1, 334, 335);	/* System B, S against it */
	rescan_on("320", 0, 313, 314);	/* System A, S against it (313-333 upwards; before: negative) */
}

static void test_sat_before_assignment(void)
{
	amps_t *cc = calloc(1, sizeof(*cc));
	transaction_t *t;
	uint32_t min1;
	uint16_t min2;

	printf("SAT on the voice channel before the assignment is out\n");
	while (vc->trans_list)
		destroy_transaction(vc->trans_list);
	vc->state = STATE_IDLE;
	cc->sender.samplerate = 96000;
	cc->sender.kanal = "353";
	display_measurements_init(&cc->sender.dispmeas, 96000, cc->sender.kanal);
	cc->chan_type = CHAN_TYPE_CC_PC;
	cc->state = STATE_IDLE;
	cc->sender.next = &vc->sender;
	sender_head = &cc->sender;
	amps_number2min(NUMBER, &min1, &min2);
	t = create_transaction(cc, TRANS_CALL_MO_ASSIGN, min1, min2, 0, 0, 0, 0, 356);
	t->callref = 1;
	CHECK(amps_tx_frame_focc(cc) == t && t->prekey_vc == vc, "the designation is sent, the voice channel keyed");
	amps_rx_sat(vc, 1, 0.9);	/* the phone is there already */
	CHECK(vc->trans_list == NULL && vc->sat_before_assignment > 0.0, "its SAT before the transaction: kept");
	amps_tx_frame_focc(cc);	/* the designation is out */
	CHECK(vc->trans_list == t && t->state == TRANS_CALL, "the transaction comes: the SAT confirms the channel, the call");
	destroy_transaction(t);
	sender_head = &vc->sender;
	vc->sender.next = NULL;
	vc->state = STATE_IDLE;
	channel_free(cc);
}

/* A voice channel is held from its designation on: a call designated to channel 356 (the
 * designation still to go out, the channel idle) and a page response of another phone: it gets the
 * other free channel (359), not 356 again */
static void test_vc_held_from_designation(void)
{
	amps_t *cc = calloc(1, sizeof(*cc)), *vc2 = calloc(1, sizeof(*vc2));
	transaction_t *first, *paged;
	uint32_t min1, min2_32;
	uint16_t min2;

	printf("A voice channel is held from its designation on\n");
	while (vc->trans_list)
		destroy_transaction(vc->trans_list);
	vc->state = STATE_IDLE;
	vc2->sender.samplerate = 96000;
	vc2->sender.kanal = "359";
	display_measurements_init(&vc2->sender.dispmeas, 96000, vc2->sender.kanal);
	vc2->chan_type = CHAN_TYPE_VC;
	vc2->state = STATE_IDLE;
	cc->sender.samplerate = 96000;
	cc->sender.kanal = "353";
	display_measurements_init(&cc->sender.dispmeas, 96000, cc->sender.kanal);
	cc->chan_type = CHAN_TYPE_CC_PC;
	cc->state = STATE_IDLE;
	cc->sender.next = &vc->sender;
	vc->sender.next = &vc2->sender;
	sender_head = &cc->sender;
	amps_number2min(NUMBER, &min1, &min2);
	first = create_transaction(cc, TRANS_CALL_MO_ASSIGN, min1, min2, 0, 0, 0, 0, 356);
	first->callref = 1;
	amps_number2min("2162170000", &min1, &min2);
	min2_32 = min2;
	paged = create_transaction(cc, TRANS_PAGE_REPLY, min1, min2_32, 0, 0, 0, 0, 0);
	paged->callref = 2;
	amps_rx_recc(cc, 0, 0, 0, 0, min1, min2, 0, 0, 0, NULL, 0, 0, 0, 0);
	CHECK(paged->chan == 359, "the page response gets 359, not the designated 356");
	destroy_transaction(paged);
	destroy_transaction(first);
	sender_head = &vc->sender;
	vc->sender.next = NULL;
	channel_free(cc);
	channel_free(vc2);
}

/* The FOCC is not blocked by a page waiting for its response: a registration acknowledgement behind
 * it goes out, the page keeps its place */
static void test_focc_behind_page(void)
{
	amps_t *cc = calloc(1, sizeof(*cc));
	transaction_t *page, *reg;
	uint32_t min1;
	uint16_t min2;

	printf("The FOCC is not blocked by a page waiting for its response\n");
	cc->sender.samplerate = 96000;
	cc->sender.kanal = "353";
	display_measurements_init(&cc->sender.dispmeas, 96000, cc->sender.kanal);
	cc->chan_type = CHAN_TYPE_CC_PC;
	cc->state = STATE_IDLE;
	cc->sender.next = &vc->sender;
	sender_head = &cc->sender;
	amps_number2min(NUMBER, &min1, &min2);
	page = create_transaction(cc, TRANS_PAGE_REPLY, min1, min2, 0, 0, 0, 0, 0);
	amps_number2min("2162170000", &min1, &min2);
	reg = create_transaction(cc, TRANS_REGISTER_ACK, min1, min2, 0, 0, 0, 0, 0);
	CHECK(cc->trans_list == page && amps_tx_frame_focc(cc) == reg, "the registration acknowledgement behind the page goes out");
	CHECK(reg->state == TRANS_REGISTER_ACK_SEND && amps_tx_frame_focc(cc) == NULL && cc->trans_list == page && !page->next,
		"then it is done, the page waits on");
	destroy_transaction(page);
	sender_head = &vc->sender;
	vc->sender.next = NULL;
	channel_free(cc);
}

/* A combined control/paging/voice channel taken for a call: the page that waited there fails with
 * no channel towards the network (it was destroyed silently, its caller waited on) */
static void test_combined_taken_page_fails(void)
{
	amps_t *ccv = calloc(1, sizeof(*ccv));
	transaction_t *call, *page;
	uint32_t min1;
	uint16_t min2;

	printf("A combined channel taken for a call: the waiting page fails\n");
	ccv->sender.samplerate = 96000;
	ccv->sender.kanal = "353";
	display_measurements_init(&ccv->sender.dispmeas, 96000, ccv->sender.kanal);
	ccv->chan_type = CHAN_TYPE_CC_PC_VC;
	ccv->state = STATE_IDLE;
	amps_number2min("2162170000", &min1, &min2);
	page = create_transaction(ccv, TRANS_PAGE_REPLY, min1, min2, 0, 0, 0, 0, 0);
	page->callref = 5;
	amps_number2min(NUMBER, &min1, &min2);
	call = create_transaction(ccv, TRANS_CALL_MO_ASSIGN_SEND, min1, min2, 0, 0, 0, 0, 353);
	release_count[5] = 0;
	amps_flush_other_transactions(ccv, call);
	CHECK(ccv->trans_list == call && !call->next && release_count[5] == 1, "the page is gone, its call released (no channel)");
	destroy_transaction(call);
	channel_free(ccv);
}

/* A paged phone registers (553-A 2.6.3.9: after the confirmation it is Idle; 2.6.2.2: a page takes
 * it to a page response): the call is kept, the phone paged again after the confirmation; a power
 * down ends the call; the network ending the call meanwhile: no new page */
static void test_registration_while_paged(void)
{
	amps_t *cc = calloc(1, sizeof(*cc));
	transaction_t *page, *reg, *sent;
	uint32_t min1;
	uint16_t min2;

	printf("A paged phone registers\n");
	cc->sender.samplerate = 96000;
	cc->sender.kanal = "353";
	display_measurements_init(&cc->sender.dispmeas, 96000, cc->sender.kanal);
	cc->chan_type = CHAN_TYPE_CC_PC;
	cc->state = STATE_IDLE;
	cc->sender.next = &vc->sender;
	sender_head = &cc->sender;
	amps_number2min(NUMBER, &min1, &min2);

	page = create_transaction(cc, TRANS_PAGE_REPLY, min1, min2, 0, 0, 0, 0, 0);
	page->callref = 7;
	strcpy(page->caller_id, "555");
	release_count[7] = 0;
	reg = create_transaction(cc, TRANS_REGISTER_ACK, min1, min2, 0, 0, 3, 13, 0);
	CHECK(release_count[7] == 0, "the call is kept (not released)");
	sent = amps_tx_frame_focc(cc);
	CHECK(sent == reg && reg->state == TRANS_REGISTER_ACK_SEND, "the registration is confirmed first");
	sent = amps_tx_frame_focc(cc);
	CHECK(sent == reg && reg->state == TRANS_PAGE_SEND && reg->callref == 7 && !strcmp(reg->caller_id, "555"),
		"then the phone is paged again for its call (555)");

	/* power down while paged */
	release_count[7] = 0;
	reg->state = TRANS_PAGE_REPLY;
	reg = create_transaction(cc, TRANS_REGISTER_ACK, min1, min2, 0, 1, 3, 13, 0);
	CHECK(release_count[7] == 1, "a power down while paged: the call is released");
	destroy_transaction(reg);

	/* the network ends the call before the new page */
	page = create_transaction(cc, TRANS_PAGE_REPLY, min1, min2, 0, 0, 0, 0, 0);
	page->callref = 8;
	release_count[8] = 0;
	reg = create_transaction(cc, TRANS_REGISTER_ACK, min1, min2, 0, 0, 3, 13, 0);
	call_down_release(8, CAUSE_NORMAL);
	amps_tx_frame_focc(cc);
	amps_tx_frame_focc(cc);
	CHECK(cc->trans_list == NULL && release_count[8] == 0, "the network ended the call meanwhile: no new page");

	while (cc->trans_list)
		destroy_transaction(cc->trans_list);
	sender_head = &vc->sender;
	vc->sender.next = NULL;
	channel_free(cc);
}

/* every state has a short name (the status display, the logs): audit, change power, flash with info,
 * PCI were "<invalid transaction state>" */
static void test_state_names(void)
{
	int s, bad = 0;

	for (s = 0; s <= TRANS_SILENT_PAGE_MAINTENANCE_SEND; s++)
		if (!strcmp(trans_short_state_name(s), "<invalid transaction state>")) {
			printf("  state %d has no short name\n", s);
			bad++;
		}
	CHECK(bad == 0, "every transaction state has a short name");
}

/* The control FIFO: one another process reads is not taken (a replay broke a live run's FIFO), a
 * leftover is replaced, at the end only our own is removed. In a directory of the test. */
static void test_control_fifo(void)
{
	char dir[] = "./test_amps_fifo_XXXXXX", path[64];
	struct stat st1, st2;
	int fd1, fd2;

	printf("The control FIFO\n");
	if (!mkdtemp(dir)) {
		CHECK(0, "a directory for the test");
		return;
	}
	snprintf(path, sizeof(path), "%s/control", dir);
	fd1 = control_fifo_open(path, 0666, &st1);
	CHECK(fd1 >= 0, "the first amps opens it");
	fd2 = control_fifo_open(path, 0666, &st2);
	CHECK(fd2 == -EBUSY, "a second one finds it in use and leaves it");
	control_fifo_close(-1, path, &st2);
	CHECK(access(path, F_OK) == 0, "the first one's FIFO is still there");
	/* the first one gone without cleanup (a crash): a leftover without a reader */
	close(fd1);
	fd2 = control_fifo_open(path, 0666, &st2);
	CHECK(fd2 >= 0, "a leftover is replaced");
	/* the path taken by another one meanwhile: not removed at our end */
	unlink(path);
	fd1 = control_fifo_open(path, 0666, &st1);
	control_fifo_close(fd2, path, &st2);
	CHECK(access(path, F_OK) == 0, "at the end another one's FIFO stays");
	control_fifo_close(fd1, path, &st1);
	CHECK(access(path, F_OK) != 0, "our own is removed");
	rmdir(dir);
}

/* the sample clock and the timers on by this */
static void advance(double seconds)
{
	sample_clock_advance((int)(seconds * 96000.0 + 0.5), 96000);
	osmo_timers_prepare();
	osmo_timers_update();
}

/* a flash of 400 ms of the phone in the call */
static void flash(void)
{
	amps_rx_signaling_tone(vc, 1, 1.0);
	advance(0.4);
	amps_rx_signaling_tone(vc, 0, 1.0);
}

/* the phone's called address on the RVC */
static void called_address(const char *digits)
{
	amps_rx_recc(vc, 0, 0, 0, 0, 0, 0, 0, 0, 0, digits, 0, 0, 0, 0);
}

/* TIA/EIA-553-A 2.6.4.4 (PDF p.76 [printed 60]): the phone answers Send Called-Address only within 10 s of the end of
 * its last valid flash. A called address is the flash's digits only as the answer to that order,
 * within the time an answer takes (the SDR's TX and RX latency, the phone's 100 ms, 4 words on
 * air); else it is logged, not acted on. */
static void test_flash_called_address(void)
{
	int n;

	printf("The called address of a flash\n");
	sample_clock_set_start(2000.0);
	sample_clock_start();
	setup(TRANS_CALL);
	vc->state = STATE_BUSY;
	flash();
	advance(1.0);	/* Order 8 one second after the flash */
	CHECK(trans->state == TRANS_CALL_DIGITS_REQUEST, "Send Called-Address after the flash");
	send_frames();
	n = trans->flash_digits_count;
	advance(0.13);	/* as on air */
	called_address("2345");
	CHECK(trans->flash_digits_count == n + 1 && !strcmp(trans->flash_digits, "2345"), "its answer: the digits of the flash");
	advance(0.5);
	called_address("2345");
	CHECK(trans->flash_digits_count == n + 1, "a second one: not acted on");

	/* the answer later than an answer takes */
	flash();
	advance(1.0);
	send_frames();
	advance(0.7);
	called_address("3456");
	CHECK(trans->flash_digits_count == n + 1, "an answer 0.7 s after the order: not acted on");

	/* Send Called-Address 12 s after the flash: the phone ignores it, an answer is not taken */
	flash();
	advance(1.0);	/* the timer's Order 8 after 1 s, answered by nothing */
	send_frames();
	advance(11.0);
	CHECK(amps_send_called_address(NUMBER) == 0, "Send Called-Address 12 s after the flash");
	send_frames();
	advance(0.13);
	called_address("4567");
	CHECK(trans->flash_digits_count == n + 1, "its answer: not acted on (the phone would not send it)");

	/* without a flash */
	setup(TRANS_CALL);
	vc->state = STATE_BUSY;
	CHECK(amps_send_called_address(NUMBER) == 0, "Send Called-Address without a flash");
	send_frames();
	advance(0.13);
	called_address("5678");
	CHECK(trans->flash_digits_count == 0, "an answer: not acted on");
	/* none asked for at all */
	called_address("6789");
	CHECK(trans->flash_digits_count == 0, "a called address not asked for: not acted on");
	vc->state = STATE_IDLE;
}

/*
 * The phone's flash through the DSP of a voice channel: SAT (5970 Hz) always, the signaling tone
 * (10 kHz) for 400 ms (553-A 2.6.4.4, PDF p.75 [printed 59]), a little noise; the samples go to
 * sender_receive() in blocks of 1 ms on the sample clock. The FVC is the frame encoder, a frame
 * (1032 bits, 103.2 ms) taken when the one before is out. An order "reaches the phone" when its
 * first word does: on air FLASH_TX_LATENCY later (the SDR's TX buffer, -b 50 ms), plus the dotting,
 * sync and the word (152 bits). If that is while the phone sends its signaling tone, the phone ends
 * the flash at once (the tone off) and the flash is not valid ("killed").
 */
#define FLASH_RATE		96000
#define FLASH_BLOCK		96		/* 1 ms */
#define FLASH_TX_LATENCY	0.050
#define FLASH_WORD1_START	(112.0 / 10000.0)	/* dotting 101 + sync 11 */
#define FLASH_WORD1_END		(152.0 / 10000.0)	/* + the word, 40 bits */
#define FLASH_ST_LENGTH		0.400

struct flash_run {
	int killed;		/* an order's first word reached the phone during its tone */
	int valid;		/* the base station took a flash (the slow detector, flash_pending) */
	int orders;		/* orders started */
	int orders_in_gate;	/* orders started while the fast detector showed the tone */
	double first_order;	/* the first order's start, after the tone's start */
	double slow_onset;	/* the slow detector's tone on, after the tone's start (-1: never) */
	double gate_onset;	/* the fast detector's (amps->fast_st_detected), after the tone's start */
};

static double flash_gauss(void)
{
	double u1 = (random() + 1.0) / 2147483649.0, u2 = random() / 2147483648.0;

	return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

/* the level of the tone (of the 8 kHz deviation) */
static double flash_st_level = 1.0;

/* a voice channel with a call, its DSP, SAT received; the tone [st_on, st_on + st_len) (the phone
 * ends it at a kill), orders: audits at audit_first + k * audit_period (period 0: one) until end */
static void flash_run(double st_on, double st_len, double audit_first, double audit_period, double end, struct flash_run *r)
{
	const double sat_amp = 2000.0 / 2900.0, st_amp = flash_st_level * 8000.0 / 2900.0, noise = 0.05 * 8000.0 / 2900.0;
	amps_t *d = calloc(1, sizeof(*d));
	transaction_t *t;
	sample_t spl[FLASH_BLOCK];
	char bits[2000];
	uint32_t min1;
	uint16_t min2;
	sender_t *head_saved = sender_head;
	double t0, now, st_off = st_on + st_len, next_audit = audit_first, tx_free = 0.0;
	double sat_phase = random() / 2147483648.0 * 2.0 * M_PI, st_phase = random() / 2147483648.0 * 2.0 * M_PI;
	int i, msg_active = 0;

	memset(r, 0, sizeof(*r));
	r->slow_onset = r->gate_onset = -1.0;
	d->sender.samplerate = FLASH_RATE;
	d->sender.kanal = "357";
	/* the display shows the voice channel of setup() only */
	d->sender.dispmeas.kanal = d->sender.kanal;
	d->chan_type = CHAN_TYPE_VC;
	d->sat = 0;
	d->si.vmac = 4;
	init_samplerate(&d->sender.srstate, 8000.0, (double)FLASH_RATE, 3400.0);
	init_emphasis(&d->estate, FLASH_RATE, CUT_OFF_EMPHASIS_DEFAULT, AMPS_RX_DC_CUT_OFF, CUT_OFF_LOWPASS_DEFAULT);
	init_emphasis(&d->estate_rx, 8000, CUT_OFF_EMPHASIS_DEFAULT, CUT_OFF_HIGHPASS_DEFAULT, CUT_OFF_LOWPASS_DEFAULT);
	iir_notch_init(&d->rx_notch_filter, 6000.0, FLASH_RATE, 2, 10.0);
	iir_highpass_init(&d->rx_hpf, 300.0, FLASH_RATE, 1);
	iir_highpass_init(&d->rx_voice_hpf, 300.0, 8000, 2);
	iir_lowpass_init(&d->rx_voice_lpf, 3400.0, 8000, 2);
	if (dsp_init_sender(d, 0) < 0) {
		printf("dsp_init_sender failed\n");
		exit(1);
	}
	sender_head = &d->sender;
	amps_number2min(NUMBER, &min1, &min2);
	t = create_transaction(d, TRANS_CALL, min1, min2, 0, 0, 0, 0, 357);
	t->sat_detected = 1;
	amps_set_dsp_mode(d, DSP_MODE_AUDIO_RX_AUDIO_TX, 0);

	t0 = get_time();
	for (now = 0.0; now < end; now = get_time() - t0) {
		/* the network's orders */
		if (next_audit >= 0.0 && now >= next_audit) {
			amps_audit_order(NUMBER);
			next_audit = (audit_period > 0.0) ? next_audit + audit_period : -1.0;
		}
		/* the FVC: the next frame when the one before is out */
		if (d->dsp_mode == DSP_MODE_AUDIO_RX_FRAME_TX && now >= tx_free) {
			if (amps_encode_frame_fvc(d, bits) == 0) {
				tx_free = now + strlen(bits) / 10000.0;
				if (!msg_active) {
					double w0 = now + FLASH_TX_LATENCY + FLASH_WORD1_START, w1 = now + FLASH_TX_LATENCY + FLASH_WORD1_END;

					if (!r->orders)
						r->first_order = now - st_on;
					r->orders++;
					if (d->fast_st_detected)
						r->orders_in_gate++;
					if (w0 < st_off && w1 > st_on) {
						r->killed = 1;
						/* the phone ends the flash, it processes the order */
						if (w1 < st_off)
							st_off = (w1 > st_on) ? w1 : st_on;
					}
				}
				msg_active = 1;
			} else
				msg_active = 0;
		} else if (d->dsp_mode != DSP_MODE_AUDIO_RX_FRAME_TX)
			msg_active = 0;
		/* the phone */
		for (i = 0; i < FLASH_BLOCK; i++) {
			double ts = now + (double)i / FLASH_RATE;

			spl[i] = sat_amp * sin(sat_phase) + noise * flash_gauss();
			sat_phase += 2.0 * M_PI * 5970.0 / FLASH_RATE;
			if (ts >= st_on && ts < st_off)
				spl[i] += st_amp * sin(st_phase);
			st_phase += 2.0 * M_PI * 10000.0 / FLASH_RATE;
		}
		sample_clock_advance(FLASH_BLOCK, FLASH_RATE);
		sender_receive(&d->sender, spl, FLASH_BLOCK, NAN);
		osmo_timers_prepare();
		osmo_timers_update();
		if (d->trans_list != t)
			break;	/* released */
		if (r->slow_onset < 0.0 && t->st_start_time != 0.0)
			r->slow_onset = t->st_start_time - t0 - st_on;
		if (r->gate_onset < 0.0 && d->fast_st_detected)
			r->gate_onset = get_time() - t0 - st_on;
		if (t->flash_pending)
			r->valid = 1;
	}

	while (d->trans_list)
		destroy_transaction(d->trans_list);
	dsp_cleanup_sender(d);
	free(d);
	sender_head = head_saved;
}

/*
 * Only the channel's own SAT confirms the voice channel: a phone of another base station (or the
 * IQ image of another network's channel) transponds another SAT. Through the DSP of a voice
 * channel with SCC scc waiting for the confirmation of an origination: the SAT f1 for 1 s, then f2
 * for 1 s; the transaction's state after each (-1: released).
 */
static void sat_run(int scc, double f1, double f2, int *state1, int *state2)
{
	const double sat_amp = 2000.0 / 2900.0, noise = 0.05 * 8000.0 / 2900.0;
	amps_t *d = calloc(1, sizeof(*d));
	transaction_t *t;
	sample_t spl[FLASH_BLOCK];
	uint32_t min1;
	uint16_t min2;
	sender_t *head_saved = sender_head;
	double t0, now, f, phase = 0.0;
	int i;

	*state1 = *state2 = -1;
	d->sender.samplerate = FLASH_RATE;
	d->sender.kanal = "357";
	d->sender.dispmeas.kanal = d->sender.kanal;
	d->chan_type = CHAN_TYPE_VC;
	d->sat = scc;
	d->si.vmac = 4;
	init_samplerate(&d->sender.srstate, 8000.0, (double)FLASH_RATE, 3400.0);
	init_emphasis(&d->estate, FLASH_RATE, CUT_OFF_EMPHASIS_DEFAULT, AMPS_RX_DC_CUT_OFF, CUT_OFF_LOWPASS_DEFAULT);
	init_emphasis(&d->estate_rx, 8000, CUT_OFF_EMPHASIS_DEFAULT, CUT_OFF_HIGHPASS_DEFAULT, CUT_OFF_LOWPASS_DEFAULT);
	iir_notch_init(&d->rx_notch_filter, 6000.0, FLASH_RATE, 2, 10.0);
	iir_highpass_init(&d->rx_hpf, 300.0, FLASH_RATE, 1);
	iir_highpass_init(&d->rx_voice_hpf, 300.0, 8000, 2);
	iir_lowpass_init(&d->rx_voice_lpf, 3400.0, 8000, 2);
	if (dsp_init_sender(d, 0) < 0) {
		printf("dsp_init_sender failed\n");
		exit(1);
	}
	sender_head = &d->sender;
	amps_number2min(NUMBER, &min1, &min2);
	t = create_transaction(d, TRANS_CALL_MO_ASSIGN_CONFIRM, min1, min2, 0, 0, 0, 0, 357);
	amps_set_dsp_mode(d, DSP_MODE_AUDIO_RX_FRAME_TX, 0);

	t0 = get_time();
	for (now = 0.0; now < 2.0; now = get_time() - t0) {
		if (*state1 < 0 && now >= 1.0)
			*state1 = t->state;
		f = (now < 1.0) ? f1 : f2;
		for (i = 0; i < FLASH_BLOCK; i++) {
			spl[i] = sat_amp * sin(phase) + noise * flash_gauss();
			phase += 2.0 * M_PI * f / FLASH_RATE;
		}
		sample_clock_advance(FLASH_BLOCK, FLASH_RATE);
		sender_receive(&d->sender, spl, FLASH_BLOCK, NAN);
		osmo_timers_prepare();
		osmo_timers_update();
		if (d->trans_list != t)
			break;	/* released */
	}
	if (d->trans_list == t)
		*state2 = t->state;

	while (d->trans_list)
		destroy_transaction(d->trans_list);
	dsp_cleanup_sender(d);
	free(d);
	sender_head = head_saved;
}

static void test_sat_own_only(void)
{
	int s1, s2;

	printf("Only the channel's own SAT confirms the voice channel\n");
	sat_run(0, 6000.0, 5970.0, &s1, &s2);
	CHECK(s1 == TRANS_CALL_MO_ASSIGN_CONFIRM, "SCC 0: SAT 6000 Hz (SCC 1) does not confirm");
	CHECK(s2 == TRANS_CALL, "SCC 0: then 5970 Hz confirms");
	sat_run(1, 5970.0, 6000.0, &s1, &s2);
	CHECK(s1 == TRANS_CALL_MO_ASSIGN_CONFIRM, "SCC 1: SAT 5970 Hz (SCC 0) does not confirm");
	CHECK(s2 == TRANS_CALL, "SCC 1: then 6000 Hz confirms");
	sat_run(2, 6030.0, 6030.0, &s1, &s2);
	CHECK(s1 == TRANS_CALL && s2 == TRANS_CALL, "SCC 2: 6030 Hz confirms at once");
}

/* Audits every 150 ms (as on air 2026-11-30) and a flash at a random time: how many flashes an
 * order kills, how many the base station takes; then one audit at a random time around a flash
 * (normal traffic: an audit every 5 s, the kill probability is that fraction times 1.9 s / 5 s);
 * a blip of the tone (80 ms, the fast detector sees it, the slow one does not): the order waits
 * and goes when it ends, no flash. */
static void test_flash_dsp(void)
{
	struct flash_run r;
	int n, k, killed, valid, orders_in_gate, gate_n, slow_n;
	double gate_sum, gate_max, slow_sum, slow_min, slow_max;
	const int trials = 200;
	int saved_loglevel = loglevel;

	printf("A flash through the DSP while the network sends orders\n");
	sample_clock_set_start(3000.0);
	sample_clock_start();
	loglevel = LOGL_ERROR;
	srandom(21);

	killed = valid = orders_in_gate = gate_n = slow_n = 0;
	gate_sum = gate_max = slow_sum = slow_max = 0.0;
	slow_min = 99.0;
	for (n = 0; n < trials; n++) {
		double on = 0.8 + random() / 2147483648.0 * 0.15;

		flash_run(on, FLASH_ST_LENGTH, 0.5 + random() / 2147483648.0 * 0.15, 0.150, on + 1.0, &r);
		killed += r.killed;
		valid += r.valid;
		orders_in_gate += r.orders_in_gate;
		if (r.gate_onset >= 0.0) {
			gate_n++;
			gate_sum += r.gate_onset;
			if (r.gate_onset > gate_max)
				gate_max = r.gate_onset;
		}
		if (r.slow_onset >= 0.0) {
			slow_n++;
			slow_sum += r.slow_onset;
			if (r.slow_onset > slow_max)
				slow_max = r.slow_onset;
			if (r.slow_onset < slow_min)
				slow_min = r.slow_onset;
		}
	}
	printf("  FLASHSTAT audits every 150 ms: %d of %d flashes killed, %d taken by the base station; tone seen by the fast detector in %d (mean %.0f ms, max %.0f ms), by the slow one in %d (%.0f..%.0f ms, mean %.0f ms); orders started in the gate %d\n",
		killed, trials, valid, gate_n, gate_n ? gate_sum / gate_n * 1000.0 : 0.0, gate_max * 1000.0,
		slow_n, slow_n ? slow_min * 1000.0 : 0.0, slow_max * 1000.0, slow_n ? slow_sum / slow_n * 1000.0 : 0.0, orders_in_gate);
	CHECK(orders_in_gate == 0, "no order starts while the fast detector shows the tone");
	CHECK(killed <= trials * 85 / 100, "audits every 150 ms: at most 85 % of flashes killed");
	CHECK(valid >= trials / 5, "audits every 150 ms: at least 20 % of flashes taken");

	/* one audit from 0.2 s before to 0.5 s after the start of the tone (an order outside cannot
	 * reach the phone during it) */
	killed = valid = slow_n = gate_n = 0;
	slow_sum = slow_max = gate_sum = gate_max = 0.0;
	slow_min = 99.0;
	for (n = 0; n < 2 * trials; n++) {
		double on = 0.8 + random() / 2147483648.0 * 0.15;

		flash_run(on, FLASH_ST_LENGTH, on - 0.2 + random() / 2147483648.0 * 0.7, 0.0, on + 1.0, &r);
		killed += r.killed;
		valid += r.valid;
		if (!r.killed && r.slow_onset >= 0.0) {
			slow_n++;
			slow_sum += r.slow_onset;
			if (r.slow_onset > slow_max)
				slow_max = r.slow_onset;
			if (r.slow_onset < slow_min)
				slow_min = r.slow_onset;
		}
		if (!r.killed && r.gate_onset >= 0.0) {
			gate_n++;
			gate_sum += r.gate_onset;
			if (r.gate_onset > gate_max)
				gate_max = r.gate_onset;
		}
	}
	printf("  FLASHSTAT one audit within 0.7 s of a flash: %d of %d killed, %d taken; an audit every 5 s: %.1f %% of flashes killed\n",
		killed, 2 * trials, valid, (double)killed / (2 * trials) * 0.7 / 5.0 * 100.0);
	printf("  FLASHSTAT the whole tone (not killed): the slow detector sees it in %d, %.0f..%.0f ms (mean %.0f ms), the fast one in %d (mean %.0f ms, max %.0f ms)\n",
		slow_n, slow_n ? slow_min * 1000.0 : 0.0, slow_max * 1000.0, slow_n ? slow_sum / slow_n * 1000.0 : 0.0,
		gate_n, gate_n ? gate_sum / gate_n * 1000.0 : 0.0, gate_max * 1000.0);
	CHECK((double)killed / (2 * trials) * 0.7 / 5.0 < 0.04, "an audit every 5 s: fewer than 4 % of flashes killed");

	/* a blip: the audit 70 ms into it (the fast detector has seen it) */
	k = 0;
	for (n = 0; n < 20; n++) {
		double on = 0.8 + random() / 2147483648.0 * 0.15;

		flash_run(on, 0.080, on + 0.070, 0.0, on + 1.0, &r);
		if (!r.killed && r.orders == 1 && r.first_order >= 0.080 && r.first_order < 0.200 && !r.valid && r.slow_onset < 0.0)
			k++;
	}
	printf("  FLASHSTAT an 80 ms blip, the audit 70 ms into it: %d of 20 held to its end and sent, no flash\n", k);
	CHECK(k == 20, "a blip: the order waits for its end, then goes; no flash");

	/* a steady weak 10 kHz tone (level 0.17: the fast detector's threshold is 0.15, the slow one's
	 * 0.20), the audit 100 ms into it: it waits 0.5 s from the gate, then goes; no flash */
	k = 0;
	flash_st_level = 0.17;
	for (n = 0; n < 20; n++) {
		double on = 0.8 + random() / 2147483648.0 * 0.15;

		flash_run(on, 10.0, on + 0.100, 0.0, on + 1.5, &r);
		if (n == 0)
			printf("  FLASHSTAT a steady weak tone: the gate at %.0f ms, the slow detector %s, the order at %.0f ms\n",
				r.gate_onset * 1000.0, (r.slow_onset < 0.0) ? "never" : "sees it", r.orders ? r.first_order * 1000.0 : -1.0);
		if (r.gate_onset >= 0.0 && r.slow_onset < 0.0 && r.orders == 1 && !r.valid
		 && r.first_order >= r.gate_onset + 0.495 && r.first_order < r.gate_onset + 0.530)
			k++;
	}
	flash_st_level = 1.0;
	printf("  FLASHSTAT a steady weak tone, only the fast detector sees it: %d of 20 orders sent 0.5 s after the gate, no flash\n", k);
	CHECK(k == 20, "a tone only the fast detector sees: the order goes 0.5 s after the gate; no flash");

	/* flashes of 400 ms and a little off it, no orders, the tone at full level and at 0.3 (just above
	 * the slow detector's 0.20): all taken. With 6 blocks to detect (before): 400 ms at 0.3 40 of 50,
	 * 367 ms at full level 42 of 50, 333 ms 20 of 50; 550 ms at full level 22 of 50 (the length
	 * read 2 blocks short, the window then 0.45 s) */
	{
		static const double lens[] = { 0.333, 0.367, 0.400, 0.467, 0.550 };
		static const double lvls[] = { 1.0, 0.3 };
		int li, lv, all = 1;

		for (lv = 0; lv < 2; lv++) {
			flash_st_level = lvls[lv];
			for (li = 0; li < (int)(sizeof(lens) / sizeof(lens[0])); li++) {
				k = 0;
				for (n = 0; n < 20; n++) {
					double on = 0.8 + random() / 2147483648.0 * 0.15;

					flash_run(on, lens[li], -1.0, 0.0, on + 1.2, &r);
					k += r.valid;
				}
				printf("  FLASHSTAT the tone at level %.1f, %.0f ms: %d of 20 flashes taken\n", lvls[lv], lens[li] * 1000.0, k);
				if (k < 20)
					all = 0;
			}
		}
		flash_st_level = 1.0;
		CHECK(all, "flashes of 333-550 ms, the tone at full level and at 0.3: all taken");
	}

	loglevel = saved_loglevel;
}

/* the phone's tone of the given length in the conversation, SAT at its end or not */
static void st_of(double seconds, int sat_at_end)
{
	setup(TRANS_CALL);
	vc->state = STATE_BUSY;
	amps_rx_signaling_tone(vc, 1, 1.0);
	advance(seconds);
	trans->sat_detected = sat_at_end;
	amps_rx_signaling_tone(vc, 0, 1.0);
}

/* The ST lengths (the tone's, to +-1 block of 66.7 ms): a flash (400 ms) 0.25-0.65 s, a release
 * (1.8 s) from 1.5 s, between neither; a flash with SAT at its start and its end only. */
static void test_flash_window(void)
{
	printf("The signaling tone's length in the conversation\n");
	sample_clock_set_start(6000.0);
	sample_clock_start();
	st_of(0.3333, 1);
	CHECK(trans->flash_pending, "a 400 ms flash a block short (0.333 s): a flash");
	st_of(0.4667, 1);
	CHECK(trans->flash_pending, "a 400 ms flash a block long (0.467 s): a flash");
	st_of(0.2, 1);
	CHECK(!trans->flash_pending && vc->trans_list == trans && trans->state == TRANS_CALL, "0.2 s: nothing");
	st_of(0.8, 1);
	CHECK(!trans->flash_pending && vc->trans_list == trans && trans->state == TRANS_CALL, "0.8 s: neither a flash nor a release");
	st_of(1.3, 1);
	CHECK(!trans->flash_pending && vc->trans_list == trans && trans->state == TRANS_CALL, "1.3 s: neither a flash nor a release");
	st_of(0.4, 0);
	CHECK(!trans->flash_pending && vc->trans_list == trans && trans->state == TRANS_CALL, "a flash's length without SAT at its end: not a flash");
	st_of(1.7333, 1);
	CHECK(vc->trans_list == NULL || vc->trans_list->state != TRANS_CALL, "a 1.8 s release a block short (1.733 s): the release");
	while (vc->trans_list)
		destroy_transaction(vc->trans_list);
	vc->state = STATE_IDLE;
}

/* does the stored list of phones have this text? */
static int listed(const char *name, const char *text)
{
	char line[1024];
	int found = 0;
	FILE *fp = fopen(name, "r");

	while (fp && fgets(line, sizeof(line), fp))
		found |= (strstr(line, text) != NULL);
	if (fp)
		fclose(fp);
	return found;
}

static void register_phone(amps_t *cc, uint8_t msg_type)
{
	uint32_t min1;
	uint16_t min2;

	amps_number2min(NUMBER, &min1, &min2);
	unlink("test_amps_states.list");
	subscribers_open("amps", "./test_amps_states.list");
	amps_rx_recc(cc, 1, 8, 0, 0x89abcdef, min1, min2, msg_type, 3, 13, NULL, 0, 0, 0, 0);
	subscribers_close();
	while (cc->trans_list)
		destroy_transaction(cc->trans_list);
}

static void test_registration_listed(void)
{
	amps_t *cc = calloc(1, sizeof(*cc));

	printf("The list of phones\n");
	cc->sender.samplerate = 96000;
	cc->sender.kanal = "353";
	display_measurements_init(&cc->sender.dispmeas, 96000, cc->sender.kanal);
	cc->chan_type = CHAN_TYPE_CC_PC;
	cc->state = STATE_IDLE;
	sender_head = &cc->sender;
	register_phone(cc, 0);
	CHECK(listed("test_amps_states.list", "\"number\":\"" NUMBER "\",\"state\":\"registered\",\"how\":\"autonomous\"") &&
		listed("test_amps_states.list", "scm=8 mpci=0\",\"channel\":\"353\""), "a registration");
	register_phone(cc, 1);
	CHECK(listed("test_amps_states.list", "\"state\":\"deregistered\",\"how\":\"power down\""), "power down");
	unlink("test_amps_states.list");
	unlink("test_amps_states.list.lock");
	sender_head = &vc->sender;
	channel_free(cc);
}

/* the control socket */
static int control_fd = -1;

static const char *ask(const char *request)
{
	static char text[65536];
	static double now;
	ssize_t n;
	int i;

	if (send(control_fd, request, strlen(request), 0) < 0 || send(control_fd, "\n", 1, 0) < 0)
		return "";
	for (i = 0; i < 3; i++)
		control_poll(now += 1.0);
	n = recv(control_fd, text, sizeof(text) - 1, MSG_DONTWAIT);
	text[(n > 0) ? n : 0] = '\0';
	return text;
}

/* an order to the phone, args: more arguments, each with a comma before it */
static const char *order(const char *action, const char *args)
{
	char request[400];

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"amps%s\",\"args\":{\"to\":\"" NUMBER "\"%s}}", action, args);
	return ask(request);
}

#define TAKEN(answer)		(strstr(answer, "\"ok\":true") != NULL)
#define REFUSED(answer, name)	(strstr(answer, name) != NULL)

static void test_control_socket(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_amps_states.sock" };
	amps_t *cc = calloc(1, sizeof(*cc));
	static const struct {
		const char *action, *args;
		enum amps_trans_state state;
	} in_call[] = {
		{ ".alert", "", TRANS_CALL_MT_ALERT },
		{ ".audit", "", TRANS_CALL_AUDIT },
		{ ".power", ",\"level\":3", TRANS_CALL_CHANGE_POWER },
		{ ".flash", ",\"text\":\"5551234\"", TRANS_CALL_FLASH_INFO },
		{ ".maintenance", "", TRANS_CALL_MAINTENANCE },
		{ ".serial_number", "", TRANS_CALL_ESN_REQUEST },
		{ ".local", ",\"code\":5", TRANS_CALL_LOCAL_CONTROL },
		{ "/mwi.set", ",\"count\":4", TRANS_CALL_MWI },
	};
	unsigned int i;

	printf("The control socket\n");
	cc->sender.samplerate = 96000;
	cc->sender.kanal = "353";
	cc->chan_type = CHAN_TYPE_CC_PC;
	cc->state = STATE_IDLE;
	init_sysinfo(&cc->si, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0);
	setup(TRANS_CALL);
	cc->sender.next = &vc->sender;
	sender_head = &cc->sender;

	control_fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (amps_control_add("amps") < 0 || control_start("test", "1", "./test_amps_states.sock") < 0
	 || connect(control_fd, (struct sockaddr *)&a, sizeof(a)) < 0) {
		CHECK(0, "the socket is open");
		return;
	}

	for (i = 0; i < sizeof(in_call) / sizeof(in_call[0]); i++) {
		setup(TRANS_CALL);
		CHECK(TAKEN(order(in_call[i].action, in_call[i].args)) && trans->state == in_call[i].state, in_call[i].action);
	}
	setup(TRANS_CALL);
	order(".flash", ",\"text\":\"5551234\",\"presentation\":\"restricted\",\"screening\":\"passed\"");
	CHECK(!strcmp(vc->tx_fvc_flashinfo, "5551234") && vc->tx_fvc_flashinfo_pi == 1 && vc->tx_fvc_flashinfo_si == 1, "the text of a flash, presentation, screening");
	setup(TRANS_CALL);
	CHECK(REFUSED(order(".flash", ",\"text\":\"\""), "EINVAL") && REFUSED(order(".flash", ",\"text\":\"1234567890123456789012345678901234\""), "\"ok\":false")
	   && REFUSED(order(".power", ",\"level\":8"), "ERANGE") && REFUSED(order(".retry", ",\"positions\":\"1,128\""), "EINVAL")
	   && REFUSED(order("/test.flash_total", ",\"digits\":\"1,2,3,4,5\""), "EINVAL")
	   && REFUSED(ask("{\"op\":\"do\",\"addr\":\"amps.alert\",\"args\":{\"to\":\"123\"}}"), "to: '123' is not the phone, 10 digits") && trans->state == TRANS_CALL,
		"wrong arguments: refused, nothing sent");
	CHECK(REFUSED(order(".abbreviated_alert", ""), "when idle") && REFUSED(order(".reorder", ""), "EBUSY")
	   && REFUSED(order(".handoff", ",\"channel\":356"), "EINVAL") && REFUSED(order(".handoff", ",\"channel\":999"), "EBUSY")
	   && REFUSED(order(".handoff", ""), "EAGAIN") && REFUSED(order("/test.order_burst", ""), "EBUSY") && trans->state == TRANS_CALL,
		"not in a call, or no such channel: refused");
	destroy_transaction(trans);
	trans = NULL;
	CHECK(REFUSED(order(".power", ""), "ENOENT") && REFUSED(order(".release", ""), "ENOENT") && !cc->trans_list, "no call: refused");
	CHECK(TAKEN(order("/mwi.set", ",\"count\":2")) && cc->trans_list && cc->trans_list->order == 5 && cc->trans_list->msg_type == 2, "message waiting to an idle phone");
	while (cc->trans_list)
		destroy_transaction(cc->trans_list);

	CHECK(strstr(ask("{\"op\":\"get\",\"addr\":\"amps/overhead.overload_classes\"}"), "65535"), "overhead: all classes may call");
	CHECK(TAKEN(ask("{\"op\":\"set\",\"addr\":\"amps/overhead.overload_classes\",\"value\":65280}"))
	   && TAKEN(ask("{\"op\":\"set\",\"addr\":\"amps/overhead.max_busy\",\"value\":3}"))
	   && !cc->si.overload.olc[7] && cc->si.overload.olc[8] && cc->si.acc_attempt.maxbusy_pgr == 3 && cc->si.acc_attempt.maxbusy_other == 3
	   && cc->si.acc_attempt.maxsztr_pgr == 10 && cc->si.acc_type.bscap == 1, "changed, the others stay");
	CHECK(REFUSED(ask("{\"op\":\"set\",\"addr\":\"amps/overhead.sdcc1\",\"value\":4}"), "ERANGE") && cc->si.filler.sdcc1 == 0, "out of range: refused");

	/* the answers of phones */
	ask("{\"op\":\"subscribe\",\"addr\":\"amps\",\"every\":1000}");
	{
		uint32_t min1;
		uint16_t min2;
		const char *got;

		amps_number2min(NUMBER, &min1, &min2);
		amps_rx_recc(cc, 1, 0, 0, 0x12345678, min1, min2, 3, 0, 5, NULL, 0, 0, 0, 0);
		CHECK(strstr(ask("{\"op\":\"hello\"}"), "\"values\":{\"to\":\"" NUMBER "\",\"order\":\"mwi\",\"value\":\"3\"}"), "an idle phone confirms message waiting");
		setup(TRANS_CALL_MAINTENANCE_SEND);
		transaction_timeout(trans);
		got = ask("{\"op\":\"hello\"}");
		CHECK(strstr(got, "\"amps.failed\"") && strstr(got, "\"order\":\"maintenance\""), "no answer to maintenance");
	}

	close(control_fd);
	amps_control_remove();
	control_stop();
	sender_head = &vc->sender;
	channel_free(cc);
}

int main(void)
{
	dsp_init();
	init_frame();
	g711_init();	/* the tones (call waiting), as call control does */

	printf("AMPS orders on the voice channel in the tasks of the mobile station\n");
	test_ringing_answer_during_order();
	test_ringing_order_back();
	test_cri_tci();
	test_alert_wait();
	test_call();
	test_busy();
	test_flash_order_wait();
	test_flash_called_address();
	test_flash_dsp();
	test_flash_window();
	test_state_names();
	test_control_fifo();
	test_sat_before_assignment();
	test_sat_own_only();
	test_vc_held_from_designation();
	test_focc_behind_page();
	test_combined_taken_page_fails();
	test_registration_while_paged();
	test_registration_listed();
	test_legs_audio();
	test_flash_new_call();
	test_flash_two_calls();
	test_call_waiting();
	test_recall();
	test_abb_alert();
	test_maintenance();
	test_rescan();
	test_control_socket();

	if (failures) {
		printf("%d check(s) failed\n", failures);
		return 1;
	}
	printf("all checks passed\n");
	return 0;
}
