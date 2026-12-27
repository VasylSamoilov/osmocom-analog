/* RTMS base station against a simulated phone. Both exchange samples: the phone decodes what the paging
 * and the conversation channel send, and sends its tones into the receiver of the conversation channel. */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/cause.h"
#include "../libmobile/main_mobile.h"
#include "../liboptions/options.h"
#include <osmocom/core/timer.h>
#include <osmocom/core/select.h>
#include <osmocom/cc/message.h>
#include "../rtms/rtms.h"
#include "../rtms/areas.h"

#define RATE		48000
#define STEP		48	/* samples of 1 ms */
#define REFERENCE	2000.0	/* deviation of sample value 1.0 (Hz) */
#define AREA		33	/* paging channel C, sub tone 3 */
#define SUB_LOW		(400.0 / REFERENCE)
#define SUB_HIGH	(1260.0 / REFERENCE)
#define SUB_HZ		104.0	/* interval III */
#define SCRAMBLER_HZ	3719.0

static int checks, failed;

/* asked for by the options of the program */
void print_help(const char *arg0)
{
	(void)arg0;
}

static void check(int ok, const char *what)
{
	checks++;
	if (ok)
		return;
	printf("FAILED: %s\n", what);
	failed++;
}

/* what the base station tells the network (linked with --wrap) */
static int setups, alertings, answers, releases, last_cause, last_release, next_callref;
static char last_caller[33], last_dialing[65];
static double up_power;		/* sum of squares of the audio from the phone */
static double up_zero;		/* zero crossings of it */
static sample_t up_last;
static double up_i, up_q;	/* the sub tone in it */
static int up_samples;

int __wrap_call_up_setup(const char *callerid, const char *dialing, uint8_t network, const char *network_id);
int __wrap_call_up_setup(const char *callerid, const char *dialing, uint8_t network, const char *network_id)
{
	(void)network; (void)network_id;
	setups++;
	snprintf(last_caller, sizeof(last_caller), "%s", callerid);
	snprintf(last_dialing, sizeof(last_dialing), "%s", dialing);
	return ++next_callref;
}

void __wrap_call_up_alerting(int callref);
void __wrap_call_up_alerting(int callref)
{
	(void)callref;
	alertings++;
}

void __wrap_call_up_answer(int callref, const char *connect_id);
void __wrap_call_up_answer(int callref, const char *connect_id)
{
	(void)callref; (void)connect_id;
	answers++;
}

void __wrap_call_up_release(int callref, int cause);
void __wrap_call_up_release(int callref, int cause)
{
	releases++;
	last_release = callref;
	last_cause = cause;
}

void __wrap_call_up_audio(int callref, sample_t *samples, int count);
void __wrap_call_up_audio(int callref, sample_t *samples, int count)
{
	int i;

	(void)callref;
	for (i = 0; i < count; i++) {
		up_power += samples[i] * samples[i];
		up_i += samples[i] * cos(2.0 * M_PI * SUB_HZ * (up_samples + i) / 8000.0);
		up_q += samples[i] * sin(2.0 * M_PI * SUB_HZ * (up_samples + i) / 8000.0);
		if ((samples[i] < 0) != (up_last < 0))
			up_zero++;
		up_last = samples[i];
	}
	up_samples += count;
}

/* the codes with their two tones on the conversation channel (Hz), the paging channel has the half */
static const struct code {
	const char *name;
	double f1, f2;
} codes[] = {
	{ "1", 1124, 1446 }, { "2", 1124, 1640 }, { "3", 1124, 1860 }, { "4", 1124, 2110 }, { "5", 1124, 2390 },
	{ "6", 1275, 1446 }, { "7", 1275, 1640 }, { "8", 1275, 1860 }, { "9", 1275, 2110 }, { "0", 1275, 2390 },
	{ "R", 1124, 1275 }, { "II", 1446, 1640 }, { "FIO", 1446, 1860 }, { "FIR", 1640, 1860 },
	{ "IMS", 1446, 2110 }, { "FMS", 1640, 2110 }, { "H", 1860, 2110 }, { "K", 1446, 2390 }, { "C", 1640, 2390 },
	{ NULL, 0, 0 }
};
static const double tones[7] = { 1124, 1275, 1446, 1640, 1860, 2110, 2390 };

/* receiver of the phone: the level of each tone over 20 ms, a code is taken when it is there twice */
struct receiver {
	double scale;			/* 0.5 on the paging channel */
	double i[7], q[7];
	int count, blocks;
	uint64_t position;
	const char *seen, *code;	/* last block, code that is received now */
	char log[4096];			/* all codes received, each followed by a space */
};
static struct receiver rx_conv = { .scale = 1.0 }, rx_paging = { .scale = 0.5 };

static void receiver_reset(struct receiver *r)
{
	r->log[0] = '\0';
	r->code = r->seen = NULL;
}

static void receive(struct receiver *r, const sample_t *samples, int length)
{
	const char *code;
	double level, phase;
	int s, t, n, f[2];

	for (s = 0; s < length; s++, r->position++) {
		for (t = 0; t < 7; t++) {
			phase = 2.0 * M_PI * fmod(tones[t] * r->scale * (double)r->position / RATE, 1.0);
			r->i[t] += samples[s] * cos(phase);
			r->q[t] += samples[s] * sin(phase);
		}
		if (++r->count < RATE / 50)
			continue;
		n = 0;
		for (t = 0; t < 7; t++) {
			level = 2.0 * sqrt(r->i[t] * r->i[t] + r->q[t] * r->q[t]) / r->count;
			if (level > 0.6 && n < 2)
				f[n++] = t;
			r->i[t] = r->q[t] = 0;
		}
		r->count = 0;
		code = NULL;
		for (t = 0; n == 2 && codes[t].name; t++) {
			if (codes[t].f1 == tones[f[0]] && codes[t].f2 == tones[f[1]])
				code = codes[t].name;
		}
		if (code != r->code && code == r->seen) {
			r->code = code;
			if (code && strlen(r->log) + strlen(code) + 2 < sizeof(r->log)) {
				strcat(r->log, code);
				strcat(r->log, " ");
			}
		}
		r->seen = code;
	}
}

/* transmitter of the phone */
static const struct code *tx_code;	/* NULL: no code */
static double tx_sub;			/* level of the sub tone, 0: off */
static double tx_audio_hz, tx_audio_level;
static uint64_t tx_position;
static double sub_power;		/* of the last 100 ms the base station has sent, below 250 Hz */
static double sub_i, sub_q;
static int sub_count;
static double page_i, page_q, page_sub;	/* the same of the paging channel */
static double down_i, down_q;		/* tone that the base station sends to the phone */
static double down_hz, down_level;

static rtms_t *conv, *paging;

static double wave(double hz)
{
	return sin(2.0 * M_PI * fmod(hz * (double)tx_position / RATE, 1.0));
}

static void run(int ms)
{
	sample_t down[STEP], up[STEP], page[STEP];
	uint8_t power[STEP];
	double phase;
	int i;

	for (; ms; ms--) {
		if (paging) {
			sender_send(&paging->sender, page, power, STEP);
			receive(&rx_paging, page, STEP);
			for (i = 0; i < STEP; i++) {
				phase = 2.0 * M_PI * fmod(SUB_HZ * (double)(tx_position + i) / RATE, 1.0);
				page_i += page[i] * cos(phase);
				page_q += page[i] * sin(phase);
			}
			memset(up, 0, sizeof(up));
			sender_receive(&paging->sender, up, STEP, 0.0);
		}
		sender_send(&conv->sender, down, power, STEP);
		receive(&rx_conv, down, STEP);
		for (i = 0; i < STEP; i++, tx_position++) {
			phase = 2.0 * M_PI * fmod(SUB_HZ * (double)tx_position / RATE, 1.0);
			sub_i += down[i] * cos(phase);
			sub_q += down[i] * sin(phase);
			phase = 2.0 * M_PI * fmod(down_hz * (double)tx_position / RATE, 1.0);
			down_i += down[i] * cos(phase);
			down_q += down[i] * sin(phase);
			up[i] = tx_sub * wave(SUB_HZ) + tx_audio_level * wave(tx_audio_hz);
			if (tx_code)
				up[i] += wave(tx_code->f1) + wave(tx_code->f2);
		}
		if (++sub_count == 100) {
			sub_power = 2.0 * sqrt(sub_i * sub_i + sub_q * sub_q) / (100 * STEP);
			down_level = 2.0 * sqrt(down_i * down_i + down_q * down_q) / (100 * STEP);
			page_sub = 2.0 * sqrt(page_i * page_i + page_q * page_q) / (100 * STEP);
			sub_i = sub_q = down_i = down_q = page_i = page_q = 0;
			sub_count = 0;
		}
		sender_receive(&conv->sender, up, STEP, 0.0);
		osmo_gettimeofday_override_add(0, 1000);
		osmo_timers_update();
	}
}

static void phone_code(const char *name)
{
	int i;

	tx_code = NULL;
	for (i = 0; name && codes[i].name; i++) {
		if (!strcmp(codes[i].name, name))
			tx_code = &codes[i];
	}
}

/* a digit equal to the one before is sent as repeat code */
static void phone_digits(const char *digits)
{
	char code[2] = "", last = 0;

	for (; *digits; digits++) {
		code[0] = (*digits == last) ? 'R' : *digits;
		last = code[0];
		phone_code(code);
		run(70);
	}
	phone_code(NULL);
}

/* run until the phone receives this code, NULL: until none is received; 1 = it came in time */
static int wait_code(struct receiver *r, const char *name, int ms)
{
	for (; ms; ms--) {
		if (name ? (r->code && !strcmp(r->code, name)) : !r->code)
			return 1;
		run(1);
	}
	return 0;
}

/* seize the conversation channel and identify; end: FIO (call from the phone) or FIR (to the phone) */
static void phone_identify(const char *ident, const char *end)
{
	check(wait_code(&rx_conv, "8", 500), "the idle channel sends the area with reduced power");
	phone_code("II");
	tx_sub = SUB_LOW;
	check(wait_code(&rx_conv, "II", 300), "the seizure is acknowledged");
	phone_digits(ident);
	phone_code(end);
	receiver_reset(&rx_conv);
	run(150);
	phone_code(NULL);
	check(wait_code(&rx_conv, end, 200), "the end of the identity is acknowledged");
	receiver_reset(&rx_conv);
	run(620);
}

static void phone_dial(const char *number)
{
	phone_code("IMS");
	run(70);
	phone_digits(number);
	phone_code("FMS");
	run(150);
	phone_code(NULL);
	run(150);
}

static void phone_hangup(void)
{
	receiver_reset(&rx_conv);
	phone_code("C");
	check(wait_code(&rx_conv, "C", 300), "the clearing is answered");
	phone_code(NULL);
	tx_sub = 0;
	run(200);
	check(conv->state == RTMS_STATE_CONV_IDLE && !conv->callref, "the channel is idle after the call");
}

static void test_booking_in(void)
{
	receiver_reset(&rx_conv);
	phone_identify("712345", "FIO");
	check(!strcmp(rx_conv.log, "FIO 7 1 2 3 4 5 ") || !strcmp(rx_conv.log, "7 1 2 3 4 5 "), "the identity comes back");
	phone_dial("9999");
	check(wait_code(&rx_conv, "H", 200), "booking-in is acknowledged");
	check(!setups, "booking-in is no call");
	phone_hangup();
}

/* audio at speech level from the network for this time */
static double network_hz = 1000.0;	/* a multiple of 50 */
static void network_audio(int callref, int ms)
{
	static uint16_t sequence;
	static uint32_t timestamp;
	int16_t spl[160];
	int i;

	for (; ms > 0; ms -= 20) {
		for (i = 0; i < 160; i++)
			spl[i] = 3277.0 * sin(2.0 * M_PI * network_hz * i / 8000.0);
		call_down_audio(NULL, NULL, callref, sequence++, 0, timestamp, 1, (uint8_t *)spl, sizeof(spl));
		timestamp += 160;
		run(20);
	}
}

static void up_reset(void)
{
	up_power = up_zero = up_i = up_q = 0;
	up_samples = 0;
}

static double up_hz(void)
{
	return up_zero * 8000.0 / 2.0 / up_samples;
}

/* level of a phone with 6 dB per octave above 90 Hz, relative to its level at 1 kHz (dB) */
static double phone_emphasis(double hz)
{
	return 10.0 * log10((hz * hz + 90.0 * 90.0) / (1000.0 * 1000.0 + 90.0 * 90.0));
}

/* level of speech at 400 Hz relative to 1 kHz (dB), from the phone and to the phone */
static void speech_response(int callref, bool emphasis, double *up, double *down)
{
	double level[2], hz[2] = { 1000.0, 400.0 };
	int i;

	conv->dsp.pre_emphasis = conv->dsp.de_emphasis = emphasis;
	for (i = 0; i < 2; i++) {
		tx_audio_hz = hz[i];
		tx_audio_level = 0.5 * ((emphasis) ? pow(10.0, phone_emphasis(hz[i]) / 20.0) : 1.0);
		run(300);
		up_reset();
		run(500);
		level[i] = 10.0 * log10(up_power / up_samples);
	}
	*up = level[1] - level[0];
	tx_audio_level = 0;
	for (i = 0; i < 2; i++) {
		network_hz = down_hz = hz[i];
		network_audio(callref, 500);
		level[i] = 20.0 * log10(down_level) - ((emphasis) ? phone_emphasis(hz[i]) : 0.0);
	}
	*down = level[1] - level[0];
	network_hz = 1000.0;
}

/* the emphasis of the base station and of the phone cancel: the response is the same as without any */
static void test_emphasis(int callref)
{
	double up_flat, down_flat, up, down;

	speech_response(callref, false, &up_flat, &down_flat);
	speech_response(callref, true, &up, &down);
	printf("emphasis from the phone %.2f dB, to the phone %.2f dB\n", up - up_flat, down - down_flat);
	check(fabs(up - up_flat) < 0.7, "emphasis from the phone");
	check(fabs(down - down_flat) < 0.7, "emphasis to the phone");

	/* the sub tone of the phone does not reach the network, 40 dB below speech */
	tx_audio_hz = 1000.0;
	tx_audio_level = 0.5;
	run(300);
	up_reset();
	run(500);
	up = 10.0 * log10((up_i * up_i + up_q * up_q) * 2.0 / up_samples / up_power);
	printf("sub tone in the speech to the network %.1f dB\n", up);
	check(up < -40.0, "the sub tone is filtered away");
	tx_audio_level = 0;
	conv->dsp.pre_emphasis = conv->dsp.de_emphasis = 0;
}

static void test_call_from_phone(void)
{
	struct timeval no_metering = { 0, 0 };
	int callref, pulses = 0, high = 0, i;

	setups = releases = 0;
	receiver_reset(&rx_conv);
	phone_identify("711334", "FIO");
	check(!!strstr(rx_conv.log, "7 1 R 3 R 4 "), "equal digits come back as repeat code");
	phone_dial("0334112233445566");
	check(setups == 1 && !strcmp(last_caller, "711334"), "the call has the number of the phone");
	check(!strcmp(last_dialing, "0334112233445566"), "a number of 16 digits is complete");
	callref = conv->callref;
	check(callref && conv->state == RTMS_STATE_CONVERSATION, "the call is up");

	/* speech from the phone, clear and scrambled */
	tx_audio_hz = 1000.0;
	tx_audio_level = 1.0;
	run(300);
	up_reset();
	run(500);
	check(up_samples > 3000 && fabs(up_hz() - 1000.0) < 5.0, "clear speech of the phone at its frequency");
	check(sqrt(up_power / up_samples) > 0.2, "clear speech of the phone at speech level");
	tx_sub = SUB_HIGH;
	tx_audio_hz = SCRAMBLER_HZ - 1000.0;
	run(500);
	up_reset();
	run(500);
	check(fabs(up_hz() - 1000.0) < 5.0, "scrambled speech of the phone comes out clear");

	/* and towards the phone */
	down_hz = SCRAMBLER_HZ - 1000.0;
	network_audio(callref, 500);
	check(down_level > 0.3, "speech to the phone is scrambled too");
	tx_sub = SUB_LOW;
	tx_audio_level = 0;
	run(300);
	down_hz = 1000.0;
	network_audio(callref, 500);
	check(down_level > 0.3, "speech to the phone is clear again");
	check(fabs(sub_power - SUB_LOW) < 0.03, "the sub tone has its low level");
	test_emphasis(callref);

	/* metering: a pulse each 2 seconds (option) */
	call_down_answer(callref, &no_metering);
	for (i = 0; i < 70; i++) {
		run(100);
		if (sub_power > (SUB_LOW + SUB_HIGH) / 2 && !high)
			pulses++;
		high = sub_power > (SUB_LOW + SUB_HIGH) / 2;
	}
	check(pulses == 3 || pulses == 4, "metering pulses each 2 seconds");
	phone_hangup();
	check(releases == 1 && last_release == callref && last_cause == OSMO_CC_ISDN_CAUSE_NORM_CALL_CLEAR, "the network hears of the end");
}

/* more digits than a number can have must not reach beyond it */
static void test_endless_number(void)
{
	char number[101];
	int i;

	for (i = 0; i < 100; i++)
		number[i] = '0' + i % 10;
	number[100] = '\0';
	setups = 0;
	phone_identify("711334", "FIO");
	phone_code("IMS");
	run(70);
	receiver_reset(&rx_conv);
	phone_digits(number);
	check(!setups && !!strstr(rx_conv.log, "C "), "a number without end is released");
	tx_sub = 0;
	run(1000);
	check(conv->state == RTMS_STATE_CONV_IDLE, "then the channel is idle");
}

/* other tones while the identity goes back */
static void test_stray_code(void)
{
	check(wait_code(&rx_conv, "8", 500), "the channel is idle");
	phone_code("II");
	tx_sub = SUB_LOW;
	wait_code(&rx_conv, "II", 300);
	phone_digits("712345");
	phone_code("FIO");
	run(150);
	phone_code(NULL);
	run(100);
	phone_code("5");
	run(100);
	phone_code(NULL);
	run(200);
	check(conv->state == RTMS_STATE_TX_IDENT, "a stray code does not end the identity");
	/* the phone is gone */
	tx_sub = 0;
	run(3000);
	check(conv->state == RTMS_STATE_CONV_IDLE, "without a start of the number the channel becomes idle again");
}

static void phone_answers_paging(const char *ident)
{
	phone_identify(ident, "FIR");
	phone_code("H");
	run(100);
	check(wait_code(&rx_conv, "H", 300), "the call is held");
	phone_code(NULL);
}

static void test_calls_to_phone(void)
{
	alertings = answers = releases = 0;
	receiver_reset(&rx_paging);
	run(1100);
	check(fabs(page_sub - SUB_LOW) < 0.03, "the idle paging channel sends the sub tone");
	receiver_reset(&rx_paging);
	check(!call_down_setup(101, "", TYPE_NOTAVAIL, "712345"), "first call to a phone");
	check(!call_down_setup(102, "", TYPE_NOTAVAIL, "700011"), "second call while the first is paged");
	check(!call_down_setup(103, "", TYPE_NOTAVAIL, "799999"), "third call");
	check(call_down_setup(104, "", TYPE_NOTAVAIL, "712345") == -CAUSE_BUSY, "a phone that is paged is busy");
	check(call_down_setup(105, "", TYPE_NOTAVAIL, "812345") < 0, "no paging channel for the other prefix");
	run(200);
	check(paging->state == RTMS_STATE_PAGING && fabs(page_sub - SUB_LOW) < 0.03, "the sub tone goes on while a phone is paged");
	run(150);
	/* the first digit is the network's, equal ones are repeat codes */
	check(!strncmp(rx_paging.log, "0 1 2 3 4 5 ", 12), "the first is paged");
	run(1400);
	/* between them the interval code III, half the tones of FIR */
	check(!!strstr(rx_paging.log, " FIR 0 R 0 R 1 R "), "then the second");
	/* one that is in the middle of the list goes */
	call_down_release(102, OSMO_CC_ISDN_CAUSE_NORM_CALL_CLEAR);
	check(!releases, "a release of the network is not answered");
	phone_answers_paging("712345");
	check(alertings == 1 && conv->callref == 101, "the phone rings");
	run(2000);
	phone_code("K");
	run(150);
	phone_code(NULL);
	run(300);
	check(answers == 1 && conv->state == RTMS_STATE_CONVERSATION, "the phone has answered");

	receiver_reset(&rx_conv);
	call_down_release(101, OSMO_CC_ISDN_CAUSE_NORM_CALL_CLEAR);
	check(wait_code(&rx_conv, "C", 200), "the network clears the call");
	phone_code("C");
	run(150);
	phone_code(NULL);
	tx_sub = 0;
	run(200);
	check(conv->state == RTMS_STATE_CONV_IDLE, "then the channel is idle");

	/* the third does not answer */
	run(15000);
	check(releases == 1 && last_release == 103 && last_cause == OSMO_CC_ISDN_CAUSE_DEST_OOO, "a phone that does not answer is out of order");
	check(!paging->paging_list, "nobody is paged any more");
}

static void test_no_answer(void)
{
	alertings = releases = 0;
	check(!call_down_setup(201, "", TYPE_NOTAVAIL, "712345"), "call to the phone");
	run(1500);
	phone_answers_paging("712345");
	check(alertings == 1, "the phone rings");
	run(36000);
	check(releases == 1 && last_release == 201 && last_cause == OSMO_CC_ISDN_CAUSE_USER_ALERTING_NA, "nobody answers");
	tx_sub = 0;
	run(1000);
	check(conv->state == RTMS_STATE_CONV_IDLE && !conv->callref, "the channel is idle");
}

/* negative metering: also for calls to the phone */
static void test_forced_metering(void)
{
	int i, high = 0;

	conv->metering = -2;
	check(!call_down_setup(301, "", TYPE_NOTAVAIL, "712345"), "call to the phone");
	run(1500);
	phone_answers_paging("712345");
	phone_code("K");
	run(150);
	phone_code(NULL);
	run(300);
	for (i = 0; i < 30; i++) {
		run(100);
		if (sub_power > (SUB_LOW + SUB_HIGH) / 2)
			high++;
	}
	check(high, "metering pulses in a call to the phone");
	phone_hangup();
	conv->metering = 2;
}

/* a phone finds its area by the booking-in code: the code must lead back to the same area */
static void test_areas(void)
{
	uint8_t area, booking_in, found;
	const char *name, *found_name;

	for (area = 1; area <= 10; area++) {
		check(area_info(area, &booking_in, &name) == 0, "the area exists");
		check(booking_in_info(booking_in, &found, &found_name) == 0 && found == area, "the booking-in code belongs to one area");
	}
	check(booking_in_by_name("Napoli") == 42, "booking-in code of Napoli");
}

static void test_create_fails(void)
{
	check(rtms_create("1", "none", 0, 4000, 1.0, 1.0, AREA, 0, false, 0, 0, NULL, NULL, NULL, NULL, 0, 2, false) < 0, "a sample rate that is too low is refused");
	check(rtms_create("197", "none", 0, RATE, 1.0, 1.0, AREA, 0, false, 0, 0, NULL, NULL, NULL, NULL, 0, 2, false) < 0, "a paging channel of another area is refused");
}

/* all of it with one kind of sine */
static void test_all(int fast_math)
{
	printf("%s sine\n", (fast_math) ? "fast" : "exact");
	check(mf_init(fast_math) == 0, "tones");
	test_areas();
	test_create_fails();
	check(rtms_create("199", "none", 0, RATE, 1.0, 1.0, AREA, 0, false, 0, 0, NULL, NULL, NULL, NULL, 0, 2, false) == 0
	   && rtms_create("192", "none", 0, RATE, 1.0, 1.0, AREA, 0, false, 0, 0, NULL, NULL, NULL, NULL, 0, 2, false) == 0, "channels");
	paging = (rtms_t *)sender_head;
	conv = (rtms_t *)sender_head->next;

	test_booking_in();
	test_call_from_phone();
	test_endless_number();
	test_stray_code();
	test_calls_to_phone();
	test_no_answer();
	test_forced_metering();

	while (sender_head)
		rtms_destroy(sender_head);
	mf_exit();
}

int main(void)
{
	loglevel = LOGL_ERROR;
	logging_init();
	alarm(60);	/* an endless loop ends the test */
	osmo_gettimeofday_override = true;
	osmo_gettimeofday_override_time.tv_sec = 1000;
	dsp_init();
	test_all(0);
	test_all(1);
	options_free();
	printf("%d checks, %d failed\n", checks, failed);

	return !!failed;
}
