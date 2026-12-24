/* AMPS receiver of the base station: bursts of a phone into the DSP of a control channel.
 *
 * A registration (words A, B and C) as a phone sends it on the RECC is made here (dotting, sync,
 * coded DCC, each word 5 times, Manchester with the ramp of dsp.c) and given to sender_receive()
 * of a control channel at 96 kHz (the same again at 48 kHz). The program's time is the sample clock. What the frame layer decoded is read from the channel
 * (rx_recc_min1, ...); amps_rx_recc(), the call processing, is replaced by a counter (link with
 * --wrap=amps_rx_recc).
 *
 * (C) 2026 - osmocom-analog AMPS receiver tests.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/main_mobile.h"
#include "../amps/amps.h"
#include "../amps/frame.h"
#include "../amps/dsp.h"
#include "../libtime/get_time.h"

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

/* the call processing: counted, the message kept */
static int recc_count;
static uint32_t recc_min1, recc_esn;
static uint16_t recc_min2;
static uint8_t recc_order, recc_ordq;
static char recc_dialing[64];

void __wrap_amps_rx_recc(amps_t *amps, uint8_t t, uint8_t scm, uint8_t mpci, uint32_t esn, uint32_t min1, uint16_t min2, uint8_t msg_type, uint8_t ordq, uint8_t order, const char *dialing, uint8_t mspc, uint8_t mscap, uint8_t sdcc1, uint8_t sdcc2);
void __wrap_amps_rx_recc(amps_t *amps, uint8_t t, uint8_t scm, uint8_t mpci, uint32_t esn, uint32_t min1, uint16_t min2, uint8_t msg_type, uint8_t ordq, uint8_t order, const char *dialing, uint8_t mspc, uint8_t mscap, uint8_t sdcc1, uint8_t sdcc2)
{
	(void)amps; (void)t; (void)scm; (void)mpci; (void)msg_type; (void)mspc; (void)mscap; (void)sdcc1; (void)sdcc2;
	recc_count++;
	recc_min1 = min1;
	recc_min2 = min2;
	recc_esn = esn;
	recc_order = order;
	recc_ordq = ordq;
	snprintf(recc_dialing, sizeof(recc_dialing), "%s", dialing ? dialing : "");
}

/* a release order of the phone on the voice channel */
static int release_count;

/* the events of confirmed orders */
static int confirmed_count;
static char confirmed_order[32], confirmed_value[80];

void __wrap_amps_control_confirmed(uint32_t min1, uint16_t min2, const char *order, const char *format, ...);
void __wrap_amps_control_confirmed(uint32_t min1, uint16_t min2, const char *order, const char *format, ...)
{
	va_list args;

	(void)min1; (void)min2;
	confirmed_count++;
	snprintf(confirmed_order, sizeof(confirmed_order), "%s", order);
	va_start(args, format);
	vsnprintf(confirmed_value, sizeof(confirmed_value), format, args);
	va_end(args);
}

void __wrap_amps_rx_release_order(amps_t *amps, uint8_t ordq);
void __wrap_amps_rx_release_order(amps_t *amps, uint8_t ordq)
{
	(void)amps; (void)ordq;
	release_count++;
}

/* the bits of each RECC frame before the vote against the ones sent (link with
 * --wrap=amps_decode_frame): the first frame (DCC and word A) after the 30 dotting and the 11 sync
 * bits, the next words after it */
static const char *sent_bits;
static int frame_next;
static long bit_errors, bits_seen;

int __real_amps_decode_frame(amps_t *amps, const char *bits, int count, double level, double quality, int negative);
int __wrap_amps_decode_frame(amps_t *amps, const char *bits, int count, double level, double quality, int negative);
int __wrap_amps_decode_frame(amps_t *amps, const char *bits, int count, double level, double quality, int negative)
{
	int i;

	if (count == 247)
		frame_next = 41;
	if (sent_bits && frame_next + count <= 41 + 247 + 2 * 240) {
		for (i = 0; i < count; i++)
			bit_errors += ((bits[i] & 1) != sent_bits[frame_next + i]);
		bits_seen += count;
	}
	frame_next += count;
	return __real_amps_decode_frame(amps, bits, count, level, quality, negative);
}

/* BCH (48,36) / (40,28) parity, as frame.c */
static uint16_t bch(uint64_t value, int length)
{
	static const char gp[12] = { 0, 1, 0, 1, 0, 0, 1, 1, 1, 0, 0, 1 };
	char redun[12] = { 0 };
	int i, j, feedback;
	uint16_t p = 0;

	for (i = 0; i < length; i++) {
		feedback = ((value >> (length - 1 - i)) & 1) ^ redun[0];
		for (j = 0; j < 11; j++)
			redun[j] = redun[j + 1] ^ (feedback && gp[j]);
		redun[11] = feedback && gp[11];
	}
	for (i = 0; i < 12; i++)
		p = (p << 1) | redun[i];
	return p;
}

static uint64_t reverse_word(uint64_t message)
{
	return (message << 12) | bch(message, 36);
}

/* a registration of MIN 0x654321/0x155, ESN 0x89abcdef: word A, B, C */
#define TEST_MIN1	0x654321
#define TEST_MIN2	0x155
#define TEST_ESN	0x89abcdef
static void registration(uint64_t *w)
{
	/* A: F=1 NAWC=2 T=1 S=1 E=1 ER=0 SCM=0xa MIN1 */
	w[0] = reverse_word((1ull << 35) | (2ull << 32) | (1ull << 31) | (1ull << 30) | (1ull << 29) | (0xaull << 24) | TEST_MIN1);
	/* B: F=0 NAWC=1 MSG_TYPE=0 ORDQ=3 ORDER=13 (autonomous registration) LT EP SCM MPCI SDCC1 SDCC2 = 0, MIN2 */
	w[1] = reverse_word((1ull << 32) | (3ull << 24) | (13ull << 19) | TEST_MIN2);
	/* C: F=0 NAWC=0 ESN */
	w[2] = reverse_word(TEST_ESN);
}

/* the bits of a RECC message: 30 dotting, sync, coded DCC 0, each word 5 times */
static int recc_bits(char *bits, const uint64_t *w, int words)
{
	int n = 0, i, r, b;

	for (i = 0; i < 30; i++)
		bits[n++] = (i & 1) ? 0 : 1;
	for (i = 10; i >= 0; i--)
		bits[n++] = (0x712 >> i) & 1;
	for (i = 0; i < 7; i++)
		bits[n++] = 0;		/* coded DCC of DCC 0 */
	for (i = 0; i < words; i++)
		for (r = 0; r < 5; r++)
			for (b = 47; b >= 0; b--)
				bits[n++] = (w[i] >> b) & 1;
	return n;
}

/* Manchester as dsp.c fsk_encode (a 1 low to high, a 0 high to low, a half cosine per change),
 * the bit clock of the phone off by ppm, in units of the speech deviation */
static int modulate(sample_t *out, const char *bits, int count, double samplerate, double ppm)
{
	const double deviation = 8000.0 / 2900.0;
	const double half = samplerate / 10000.0 / 2.0 / (1.0 + ppm * 1e-6);	/* samples per half bit */
	int n, k;

	for (n = 0; ; n++) {
		double t = (double)n / half, from, to, u;

		k = (int)t;
		if (k >= 2 * count)
			break;
		u = t - k;
		/* the frequency at the end of half bit k: the second half of a 1 is high */
		to = ((bits[k / 2] != 0) == (k & 1)) ? deviation : -deviation;
		if (k == 0)
			from = -deviation;	/* as after a 0 */
		else
			from = ((bits[(k - 1) / 2] != 0) == ((k - 1) & 1)) ? deviation : -deviation;
		out[n] = (from + to) / 2.0 + (from - to) / 2.0 * cos(M_PI * u);
	}
	return n;
}

/* the DSP rate of the channels (96 kHz, the default of the program) */
static int rate = 96000;
/* the phone's carrier off by this (Hz) */
static double offset_hz = 0.0;
/* the DC filter ahead of the FSK, as amps_create() sets it */
static double dc_cut_off = AMPS_RX_DC_CUT_OFF;

static amps_t *control_channel(void)
{
	amps_t *amps = calloc(1, sizeof(*amps));

	amps->sender.samplerate = rate;
	amps->sender.kanal = "334";
	display_measurements_init(&amps->sender.dispmeas, rate, amps->sender.kanal);
	amps->chan_type = CHAN_TYPE_CC_PC;
	amps->si.word2.s = 1;
	/* the audio path of a voice channel, as amps_create() */
	init_samplerate(&amps->sender.srstate, 8000.0, (double)rate, 3400.0);
	init_emphasis(&amps->estate, rate, CUT_OFF_EMPHASIS_DEFAULT, dc_cut_off, CUT_OFF_LOWPASS_DEFAULT);
	init_emphasis(&amps->estate_rx, 8000, CUT_OFF_EMPHASIS_DEFAULT, CUT_OFF_HIGHPASS_DEFAULT, CUT_OFF_LOWPASS_DEFAULT);
	iir_notch_init(&amps->rx_notch_filter, 6000.0, rate, 2, 10.0);
	iir_highpass_init(&amps->rx_hpf, 300.0, rate, 1);
	iir_highpass_init(&amps->rx_voice_hpf, 300.0, 8000, 2);
	iir_lowpass_init(&amps->rx_voice_lpf, 3400.0, 8000, 2);
	if (dsp_init_sender(amps, 0) < 0) {
		printf("dsp_init_sender failed\n");
		exit(1);
	}
	amps_set_dsp_mode(amps, DSP_MODE_FRAME_RX_FRAME_TX, 247);
	return amps;
}

/* the samples through the DSP in blocks of 10 ms, the program's time (the sample clock) with them */
static void rx(amps_t *amps, sample_t *samples, int n)
{
	int i, block = rate / 100, len;

	for (i = 0; i < n; i += len) {
		len = (n - i < block) ? n - i : block;
		sample_clock_advance(len, rate);
		sender_receive(&amps->sender, samples + i, len, NAN);
	}
}

/* gaussian noise */
static double gauss(void)
{
	double u1 = (random() + 1.0) / 2147483649.0, u2 = random() / 2147483648.0;

	return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

/* the bits through the DSP of a new control channel, with silence before and after, noise of
 * the given rms (relative to the FSK deviation, at 96 kHz: the same noise density at every rate)
 * on all */
static void receive_noise(const char *bits, int count, double ppm, double noise)
{
	static sample_t samples[96000];
	amps_t *amps = control_channel();
	int n = 0, i, block = rate / 100;

	for (i = 0; i < block + (int)(random() % 97); i++)
		samples[n++] = 0;
	sent_bits = bits;
	n += modulate(samples + n, bits, count, (double)rate, ppm);
	for (i = 0; i < block; i++)
		samples[n++] = 0;
	for (i = 0; i < n && noise > 0.0; i++)
		samples[i] += noise * sqrt(rate / 96000.0) * 8000.0 / 2900.0 * gauss();
	/* the phone off frequency: a constant in the demodulated signal */
	for (i = 0; i < n && offset_hz != 0.0; i++)
		samples[i] += offset_hz / 2900.0;
	recc_count = 0;
	recc_min1 = recc_min2 = recc_esn = 0;
	frame_next = 41;
	rx(amps, samples, n);
	dsp_cleanup_sender(amps);
	free(amps);
}

static void receive(const char *bits, int count, double ppm)
{
	receive_noise(bits, count, ppm, 0.0);
}

static int registration_received(void)
{
	return recc_count == 1 && recc_min1 == TEST_MIN1 && recc_min2 == TEST_MIN2 && recc_esn == TEST_ESN
	    && recc_order == 13 && recc_ordq == 3;
}

static void test_clean(void)
{
	uint64_t w[3];
	char bits[1024];
	int n;

	registration(w);
	n = recc_bits(bits, w, 3);
	receive(bits, n, 0.0);
	CHECK(registration_received(), "a registration (words A, B, C) is received");
}

/* Every repeat of every word with one bit wrong, each repeat another bit: no repeat has a right
 * parity, the vote of the repeats is right. */
static void test_vote(void)
{
	uint64_t w[3];
	char bits[1024];
	int n, i, r;

	registration(w);
	n = recc_bits(bits, w, 3);
	for (i = 0; i < 3; i++)
		for (r = 0; r < 5; r++)
			bits[48 + i * 240 + r * 48 + 5 + 7 * r] ^= 1;
	receive(bits, n, 0.0);
	CHECK(registration_received(), "every repeat with another bit wrong: the vote is received");

	/* three repeats of word A wrong in the same bit: the vote is wrong too, its parity tells */
	n = recc_bits(bits, w, 3);
	for (r = 0; r < 3; r++)
		bits[48 + r * 48 + 20] ^= 1;
	receive(bits, n, 0.0);
	CHECK(recc_count == 0, "three repeats wrong in the same bit: nothing received");
}

/* The phone's bit clock 1000 ppm off: 0.7 bit over the 727 bits of the message */
static void test_clock(void)
{
	uint64_t w[3];
	char bits[1024];
	int n;

	registration(w);
	n = recc_bits(bits, w, 3);
	receive(bits, n, 1000.0);
	CHECK(registration_received(), "the phone's clock 1000 ppm fast: received");
	receive(bits, n, -1000.0);
	CHECK(registration_received(), "the phone's clock 1000 ppm slow: received");
}

/* The RVC: a release order (F=1 NAWC=0 T=1 ORDER=3), each repeat after its own dotting and sync
 * (101 bits of dotting before the first, 37 before the others), as many repeats as given; a bit
 * of the repeats in wrong_mask wrong, another in each. */
/* the message, without F and T */
static uint64_t rvc_message = 3ull << 19;

static void receive_rvc_messages(int repeats, int wrong_mask, int messages)
{
	static sample_t samples[192000];
	static char bits[1100];
	const uint64_t word = reverse_word((1ull << 35) | (1ull << 32) | rvc_message);
	amps_t *amps = control_channel();
	transaction_t trans;
	int n = 0, i, r, b, s;

	for (r = 0; r < repeats; r++) {
		for (i = 0; i < ((r == 0) ? 101 : 37); i++)
			bits[n++] = (i & 1) ? 0 : 1;
		for (i = 10; i >= 0; i--)
			bits[n++] = (0x712 >> i) & 1;
		for (b = 47; b >= 0; b--)
			bits[n++] = (word >> b) & 1;
		if (wrong_mask & (1 << r))
			bits[n - 48 + 3 + 9 * r] ^= 1;
	}

	/* a voice channel in a call */
	memset(&trans, 0, sizeof(trans));
	trans.callref = 1;
	trans.state = TRANS_CALL;
	amps->trans_list = &trans;
	amps_set_dsp_mode(amps, DSP_MODE_AUDIO_RX_FRAME_TX, 0);

	s = 0;
	for (r = 0; r < messages; r++) {
		for (i = 0; i < rate / 100; i++)
			samples[s++] = 0;
		s += modulate(samples + s, bits, n, (double)rate, 0.0);
		for (i = 0; i < rate / 10; i++)
			samples[s++] = 0;
	}
	release_count = 0;
	sent_bits = NULL;
	rx(amps, samples, s);
	amps->trans_list = NULL;
	dsp_cleanup_sender(amps);
	free(amps);
}

static void receive_rvc(int repeats, int wrong_mask)
{
	receive_rvc_messages(repeats, wrong_mask, 1);
}

/* An order confirmation is told once, with this name and value */
static int rvc_confirms(uint64_t msg_type, uint64_t ordq, uint64_t order, const char *name, const char *value)
{
	confirmed_count = 0;
	rvc_message = (msg_type << 27) | (ordq << 24) | (order << 19);
	receive_rvc(5, 0);
	rvc_message = 3ull << 19;
	return confirmed_count == 1 && !strcmp(confirmed_order, name) && !strcmp(confirmed_value, value);
}

static void test_rvc(void)
{
	/* two messages in the same call: the second is read as the first (240 bits after the sync,
	 * not 247 as the first word on the RECC) */
	confirmed_count = 0;
	receive_rvc_messages(5, 0, 2);
	CHECK(release_count == 2, "RVC: two messages in a call are received");
	receive_rvc(5, 0);
	CHECK(release_count == 1, "RVC: a release order is received");
	/* the first, third and fifth repeat wrong, another bit each: only the vote of all 5 is right */
	receive_rvc(5, 0x15);
	CHECK(release_count == 1, "RVC: each repeat after its own sync, the vote of all 5");
	/* three repeats only, one of them wrong: the vote of the 3 */
	receive_rvc(3, 0x02);
	CHECK(release_count == 1, "RVC: a message of 3 repeats");
	CHECK(!confirmed_count, "RVC: a release order confirms nothing");

	/* the confirmations of orders, bits 31-27 message type, 26-24 qualifier, 23-19 order */
	CHECK(rvc_confirms(0, 0, 7, "audit", ""), "RVC: the answer to an audit");
	CHECK(rvc_confirms(0, 5, 11, "power", "5"), "RVC: the answer to a power level");
	CHECK(rvc_confirms(3, 0, 5, "mwi", "3"), "RVC: the answer to message waiting");
	CHECK(rvc_confirms(0, 0, 18, "flash", ""), "RVC: the answer to a flash");
	CHECK(rvc_confirms(0, 0, 15, "parameter_update", ""), "RVC: the answer to a parameter update");
	CHECK(rvc_confirms(0, 0, 22, "disable_dtmf", ""), "RVC: the answer to DTMF off");
	CHECK(rvc_confirms(0, 0, 26, "capability", "MSPC 0 MSCAP 0"), "RVC: the answer to the capability question");
}

/* an RVC called-address word: F NAWC(2) T=0 and 8 digits (0 is 10, 0000 no digit) */
static uint64_t rvc_digits_word(int f, int nawc, const char *d)
{
	uint64_t m = ((uint64_t)f << 35) | ((uint64_t)nawc << 33);
	int i, len = strlen(d);

	for (i = 0; i < 8; i++)
		m |= (uint64_t)((i < len) ? ((d[i] == '0') ? 10 : d[i] - '0') : 0) << (28 - 4 * i);
	return reverse_word(m);
}

/* an RVC message of the given words, each 5 repeats after its own dotting and sync (101 bits of
 * dotting before the very first), sent 'messages' times 1 s apart on the same channel; the repeats
 * in kill_mask[message] (bit 5 * word + repeat) with the same bit wrong (3 of a word: its vote
 * fails) */
static void receive_rvc_words_n(const uint64_t *w, int words, const uint32_t *kill_mask, int messages)
{
	static sample_t samples[400000];
	static char bits[3000];
	amps_t *amps = control_channel();
	transaction_t trans;
	int n, i, r, b, s = 0, k, m;

	memset(&trans, 0, sizeof(trans));
	trans.callref = 1;
	trans.state = TRANS_CALL;
	amps->trans_list = &trans;
	amps_set_dsp_mode(amps, DSP_MODE_AUDIO_RX_FRAME_TX, 0);
	for (m = 0; m < messages; m++) {
		n = 0;
		for (k = 0; k < words; k++) {
			for (r = 0; r < 5; r++) {
				for (i = 0; i < ((k == 0 && r == 0) ? 101 : 37); i++)
					bits[n++] = (i & 1) ? 0 : 1;
				for (i = 10; i >= 0; i--)
					bits[n++] = (0x712 >> i) & 1;
				for (b = 47; b >= 0; b--)
					bits[n++] = (w[k] >> b) & 1;
				if (kill_mask[m] & (1u << (k * 5 + r)))
					bits[n - 48 + 20] ^= 1;
			}
		}
		for (i = 0; i < ((m == 0) ? rate / 100 : rate); i++)
			samples[s++] = 0;
		s += modulate(samples + s, bits, n, (double)rate, 0.0);
	}
	for (i = 0; i < rate / 10; i++)
		samples[s++] = 0;
	recc_count = 0;
	recc_dialing[0] = '\0';
	sent_bits = NULL;
	rx(amps, samples, s);
	amps->trans_list = NULL;
	dsp_cleanup_sender(amps);
	free(amps);
}

static void receive_rvc_words(const uint64_t *w, int words, uint32_t kill_mask)
{
	receive_rvc_words_n(w, words, &kill_mask, 1);
}

/* The words of a message after the first: F=0 and NAWC one less than the word before (TIA/EIA-553-A
 * 2.7.1.1, 2.7.2.1), else the message is dropped, not taken with a word missing. */
static void test_nawc(void)
{
	uint64_t w[3];
	char bits[1024];
	int n;
	const uint32_t splice[2] = { 0x7 << 5, 0x7 };

	printf("Messages of more than one word\n");
	w[0] = rvc_digits_word(1, 1, "12345678");
	w[1] = rvc_digits_word(0, 0, "9012");
	receive_rvc_words(w, 2, 0);
	CHECK(recc_count == 1 && !strcmp(recc_dialing, "123456789012"), "RVC: a called address of two words");
	receive_rvc_words(w, 2, 0x7);
	CHECK(recc_count == 0, "RVC: its first word lost: nothing (was taken as '9012')");
	receive_rvc_words(w, 2, 0x7 << 5);
	CHECK(recc_count == 0, "RVC: its second word lost: nothing");
	/* on one channel: the second word of a message lost, a second later the first word of the next
	 * one: the first word of the one and the second of the other are no message */
	receive_rvc_words_n(w, 2, splice, 2);
	CHECK(recc_count == 0, "RVC: word 1 of one message and word 2 of the next a second later: nothing");
	w[1] = rvc_digits_word(0, 1, "9012");
	w[2] = rvc_digits_word(0, 0, "34");
	receive_rvc_words(w, 3, 0);
	CHECK(recc_count == 0, "RVC: the second word with the NAWC of the first: dropped");

	/* RECC: registration, word B with NAWC 2 (1 due), word C with F=1 */
	registration(w);
	w[1] = reverse_word((2ull << 32) | (3ull << 24) | (13ull << 19) | TEST_MIN2);
	n = recc_bits(bits, w, 3);
	receive(bits, n, 0.0);
	CHECK(recc_count == 0, "RECC: a word with the wrong NAWC: dropped");
	registration(w);
	w[2] = reverse_word((1ull << 35) | TEST_ESN);
	n = recc_bits(bits, w, 3);
	receive(bits, n, 0.0);
	CHECK(recc_count == 0, "RECC: a word after the first with F=1: dropped");
	registration(w);
	n = recc_bits(bits, w, 3);
	receive(bits, n, 0.0);
	CHECK(registration_received(), "RECC: the right words still received");
}

/* The bit windows between the samples (the zero crossings of the dotting and the moment of each
 * decision placed between two samples, the quarter bits means of 8 points): fewer bit errors in
 * noise at 96 kHz. 200 registrations, noise 0.3 of the deviation: 0.42 % of the bits wrong with the
 * windows of whole samples, 0.33 % between them. The windows alone: the DC filter ahead set to 1 Hz
 * (this white noise model, without the channel filter of the SDR path, counts any high pass
 * against the bits, see test_dc_offset()). */
static void test_bit_errors(void)
{
	uint64_t w[3];
	char bits[1024];
	int n, k;
	double cut_off = dc_cut_off;

	registration(w);
	n = recc_bits(bits, w, 3);
	srandom(1);
	bit_errors = bits_seen = 0;
	dc_cut_off = 1.0;
	for (k = 0; k < 200; k++)
		receive_noise(bits, n, 30.0, 0.3);
	dc_cut_off = cut_off;
	printf("  bit errors in noise: %.5f of %ld bits\n", (double)bit_errors / bits_seen, bits_seen);
	CHECK(bits_seen > 100000 && (double)bit_errors / bits_seen < 0.0038, "noise 0.3 of the deviation: less than 0.38 % of the bits wrong");
}

/* The phone 2.09 kHz off frequency (553-A 2.1.1.2: +-2.5 ppm at 835 MHz), no de-emphasis (a sound
 * card): a constant in the demodulated signal. The DC filter (always, 100 Hz) takes it out: as many
 * registrations received in noise as on frequency. Without it (only with de-emphasis): 156 of 200
 * against 179. */
static void test_dc_offset(void)
{
	uint64_t w[3];
	char bits[1024];
	int n, k, on = 0, off = 0;

	registration(w);
	n = recc_bits(bits, w, 3);
	srandom(1);
	for (k = 0; k < 200; k++) {
		receive_noise(bits, n, 30.0, 0.3);
		on += registration_received();
	}
	srandom(1);
	offset_hz = 2090.0;
	for (k = 0; k < 200; k++) {
		receive_noise(bits, n, 30.0, 0.3);
		off += registration_received();
	}
	offset_hz = 0.0;
	printf("  on frequency %d, 2.09 kHz off %d of 200 received\n", on, off);
	CHECK(off >= on - 4, "the phone 2.09 kHz off: as many received as on frequency");
}

/* The phase of the dotting: 8 zero crossings one bit apart, each late by e[k] bits (the newest e[7]),
 * placed between two samples. The bit clock is set at the newest crossing to how late it is
 * against the grid that fits all 8 best: e[7] - mean(e), plus half a bit (the decision comes half
 * a bit after the crossing in the middle of a bit). Divided by 7 instead of 8, e[7] - the mean of
 * the other 7, it is off by (e[7] - mean(e)) / 7. */
static void test_dotting_phase(void)
{
	static const double e[8] = { 0.0, 0.10, -0.05, 0.20, 0.0, -0.10, 0.05, 0.30 };
	static sample_t samples[2000];
	amps_t *amps = control_channel();
	double bit = (double)rate / 10000.0, t = 0.0, mean = 0.0, f = 0.0, expect;
	int k, n = 0, i, s;

	for (k = 0; k < 8; k++)
		mean += e[k] / 8.0;
	for (i = 0; i < 2000; i++)
		samples[i] = 0.0;
	/* crossing k at sample t = 3.3 + (k + e[k]) bits: the sample before it -f, the one after 1 - f,
	 * so the line between them crosses at t; between the crossings +-1 */
	for (k = 0; k < 8; k++) {
		int sign = (k & 1) ? -1 : 1;	/* the first crossing from - to + */

		t = 3.3 * bit + (k + e[k]) * bit;
		s = (int)t;
		f = t - s;
		for (; n < s; n++)
			samples[n] = -sign;
		samples[n++] = -sign * f;
		samples[n++] = sign * (1.0 - f);
	}
	for (i = 0; i < n; i++) {
		sample_clock_advance(1, rate);
		sender_receive(&amps->sender, samples + i, 1, NAN);
	}
	/* this sample is 1 - f after the newest crossing */
	expect = 0.5 + (e[7] - mean) + (1.0 - f) / bit;
	printf("  bit count %.6f, expected %.6f\n", amps->fsk_rx_bitcount, expect);
	/* the DC filter ahead moves the crossings a little (< 0.01 bit); by 7: 0.035 bit off */
	CHECK(amps->fsk_rx_sync == FSK_SYNC_DOTTING && fabs(amps->fsk_rx_bitcount - expect) < 0.01,
		"the dotting sets the clock to the newest crossing against the grid of all 8");
	dsp_cleanup_sender(amps);
	free(amps);
}

/* 48 kHz, 4.8 samples per bit (with whole samples a fifth of the bits was wrong without noise) */
static void test_rate_48k(void)
{
	printf("The same at 48 kHz\n");
	rate = 48000;
	test_clean();
	test_vote();
	test_clock();
	test_rvc();
	rate = 96000;
}

/* test_amps_rx measure [<rate>]: registrations received out of 200 in noise and with clock
 * offsets, the bit errors of the frames before the vote */
static void measure(void)
{
	static const double noises[] = { 0.3, 0.4, 0.5, 0.6 };
	static const double ppms[] = { 30.0, 500.0, 1000.0 };
	uint64_t w[3];
	char bits[1024];
	int n, i, j, k, ok;

	registration(w);
	n = recc_bits(bits, w, 3);
	srandom(1);
	for (j = 0; j < 3; j++) {
		for (i = 0; i < 4; i++) {
			ok = 0;
			bit_errors = bits_seen = 0;
			for (k = 0; k < 200; k++) {
				receive_noise(bits, n, ppms[j], noises[i]);
				ok += registration_received();
			}
			printf("MEASURE %d Hz ppm %5.0f noise %.1f of the deviation: %3d of 200 received, bit errors %.5f\n",
				rate, ppms[j], noises[i], ok, bits_seen ? (double)bit_errors / bits_seen : 0.0);
		}
	}
}

int main(int argc, char *argv[])
{
	dsp_init();
	init_frame();
	/* the program's time follows the samples (as in a replay of a file) */
	sample_clock_set_start(1000.0);
	sample_clock_start();

	if (argc > 1 && !strcmp(argv[1], "measure")) {
		if (argc > 2)
			rate = atoi(argv[2]);
		if (argc > 3)
			offset_hz = atof(argv[3]);
		measure();
		return 0;
	}

	printf("AMPS base station receiver (RECC through the DSP at 96 kHz)\n");
	test_clean();
	test_vote();
	test_clock();
	test_rvc();
	test_bit_errors();
	test_dc_offset();
	test_dotting_phase();
	test_nawc();
	test_rate_48k();

	if (failures) {
		printf("%d check(s) failed\n", failures);
		return 1;
	}
	printf("all checks passed\n");
	return 0;
}
