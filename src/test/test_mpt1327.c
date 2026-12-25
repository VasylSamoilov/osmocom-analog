/* MPT 1327 base station: bands, registration and calls, tested codeword by codeword against a simulated clock */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include <osmocom/core/timer.h>
#include "../libmobile/call.h"
#include "../libmobile/cause.h"
#include "../libmobile/console.h"
#include "../libmobile/subscribers.h"
#include "../libmobile/rx_offset.h"
#include "../mpt1327/mpt1327.h"
#include "../mpt1327/dsp.h"
#include "../mpt1327/message.h"
#include "../mpt1327/base.h"

#define UNUSED __attribute__((unused))
#define CODEWORD_US 53333 /* duration of 64 bits at 1200 bit/s (us) */

sender_t *sender_head = NULL;
static int releases, answers, alerts, setups, last_cause, next_callref = 1;
static char last_dialing[64];
static int checks, failed;

int sender_create(sender_t *sender, const char *kanal, double tx, double rx, const char UNUSED *device, int UNUSED use_sdr, int samplerate, double UNUSED rx_gain, double UNUSED tx_gain, int UNUSED pre, int UNUSED de, const char UNUSED *wrx, const char UNUSED *wtx, const char UNUSED *rrx, const char UNUSED *rtx, int UNUSED loopback, enum paging_signal UNUSED paging)
{
	sender_t **p;

	sender->kanal = kanal;
	sender->sendefrequenz = tx;
	sender->empfangsfrequenz = rx;
	sender->samplerate = samplerate;
	for (p = &sender_head; *p; p = &(*p)->next)
		;
	*p = sender;
	return 0;
}

void sender_destroy(sender_t *sender)
{
	sender_t **p;

	for (p = &sender_head; *p && *p != sender; p = &(*p)->next)
		;
	if (*p)
		*p = sender->next;
}

void sender_set_rx_shape(sender_t UNUSED *sender, int UNUSED shape, double UNUSED data_hz, double UNUSED audio_hz, double UNUSED tol_hz) {}
int dsp_init_sender(mpt1327_t UNUSED *mpt1327, double UNUSED squelch_db) { return 0; }
void dsp_cleanup_sender(mpt1327_t UNUSED *mpt1327) {}
void mpt1327_set_dsp_mode(mpt1327_t *mpt1327, enum dsp_mode mode, int UNUSED repeater) { mpt1327->dsp_mode = mode; }
void mpt1327_reset_sync(mpt1327_t UNUSED *mpt1327) {}
void display_status_start(void) {}
void display_status_channel(const char UNUSED *channel, const char UNUSED *type, const char UNUSED *state) {}
void display_status_subscriber(const char UNUSED *subscriber, const char UNUSED *state) {}
void display_status_end(void) {}
int console_inscription(const char UNUSED *station_id) { return 0; }
void subscriber_heard(const char UNUSED *number, enum subscriber_state UNUSED state, const char UNUSED *how, const char UNUSED *ids, const char UNUSED *channel) {}
void rx_offset_burst(struct sender UNUSED *sender, double UNUSED seconds, double UNUSED tolerance) {}
void call_up_alerting(int UNUSED callref) { alerts++; }
void call_up_answer(int UNUSED callref, const char UNUSED *connected) { answers++; }
void call_up_release(int UNUSED callref, int cause) { releases++; last_cause = cause; }
void osmo_cc_set_log_cat(int UNUSED cat);
void osmo_cc_set_log_cat(int UNUSED cat) {}

int call_up_setup(const char UNUSED *caller, const char *dialing, uint8_t UNUSED network, const char UNUSED *id)
{
	setups++;
	snprintf(last_dialing, sizeof(last_dialing), "%s", dialing);
	return next_callref++;
}

static void check(int ok, const char *what)
{
	checks++;
	if (ok)
		return;
	printf("FAILED: %s\n", what);
	failed++;
}

static mpt1327_t *cc, *tc1, *tc2;

/* what the channels have sent since begin(), without Aloha, system and synchronisation codewords */
static struct sent {
	mpt1327_t *channel;
	mpt1327_codeword_t codeword;
	int slot;		/* time slot, counted from begin() */
	int tc_on;		/* the first traffic channel was on when it was sent */
	uint64_t data[4];	/* bits 2 to 48 of the data codewords after it */
	int data_num;
} sent[256];
static struct sent *with_data;	/* the message that still gets data codewords */
static int with_data_num;
static struct sent *on_traffic;	/* the last message of a traffic channel */
static int sent_num;
static int codewords;		/* codewords since begin() */
static int frame_left;		/* slots left of the random access frame that was announced last */
static int lost_slots;		/* Aloha messages that announce no frame when none is left */
static int transmits[3];	/* the channel has sent a codeword before */
static int was_sending[3];	/* the same, one codeword earlier */
static int ends;		/* transmissions on traffic channels that have ended */

static void count_frame(mpt1327_codeword_t *codeword)
{
	static const int gtc_frame[4] = { 0, 1, 3, 6 }; /* slots by the Aloha number in GTC */
	int n = codeword->params[MPT_N];

	if (codeword->type == MPT_GTC)
		n = gtc_frame[n];
	if (n)
		frame_left = n;
	else if (codeword->type == MPT_ALH && !frame_left)
		lost_slots++;
	if (frame_left)
		frame_left--;
}

/* run all channels for this number of codewords */
static void run(int num)
{
	mpt1327_t *channels[3] = { cc, tc1, tc2 };
	mpt1327_codeword_t codeword;
	uint64_t bits;
	int i, length;

	for (; num; num--) {
		for (i = 0; i < 3; i++) {
			length = mpt1327_send_codeword(channels[i], &bits);
			/* a transmission on a traffic channel ends with one more bit (3.1.4) */
			if (i && transmits[i] && length != 64) {
				check(length == 1, "a bit follows the last codeword");
				ends++;
			}
			was_sending[i] = transmits[i];
			/* link establishment time, 16 bit reversals and SYNT start a transmission (3.3.1) */
			if (length > 32 && length < 64 && (channels[i] != cc || cc->dsp_mode == DSP_MODE_TRAFFIC)) {
				check(!was_sending[i] && bits == (0xaaaaULL << 16 | SYNT) << (64 - length), "a transmission on a traffic channel starts with link establishment time");
				check(length - 32 >= 6 && length - 32 <= 12, "the link establishment time is 6 to 12 bits (6.1.2.2)");
				transmits[i] = 1;
				continue;
			}
			transmits[i] = (length == 64);
			if (length != 64)
				continue;
			if ((channels[i] != cc || cc->dsp_mode == DSP_MODE_TRAFFIC) && bits == (0xaaaaaaaaaaaaULL << 16 | SYNT)) {
				check(was_sending[i], "only bit reversals precede a message that follows another one (3.3.2)");
				continue;
			}
			if (channels[i] != cc && !(bits >> 63)) {
				check(on_traffic && on_traffic->data_num < 4, "a data codeword follows its message");
				if (on_traffic && on_traffic->data_num < 4)
					on_traffic->data[on_traffic->data_num++] = (bits >> 16) & 0x7fffffffffffULL;
				continue;
			}
			if (channels[i] == cc && with_data) {
				check(!(bits >> 63) && !mpt1327_is_ccsc(bits), "a data codeword follows its message");
				with_data->data[with_data->data_num++] = (bits >> 16) & 0x7fffffffffffULL;
				if ((with_data->data_num & 1) && frame_left)
					frame_left--;
				/* a diversion number of three codewords */
				if (with_data->data_num == 1 && with_data->codeword.type == MPT_ACKT && with_data->codeword.params[MPT_IDENT1] == IDENT_PSTNGI && (with_data->data[0] >> 44 & 3) == 2)
					with_data_num = 4;
				if (with_data->data_num == with_data_num)
					with_data = NULL;
				continue;
			}
			if (mpt1327_decode_codeword(&codeword, -1, MPT_DOWN, bits) < 0)
				continue;
			if (codeword.type == MPT_CCSC)
				continue;
			if (channels[i] == cc)
				count_frame(&codeword);
			if (codeword.type == MPT_ALH || codeword.type == MPT_BCAST2)
				continue;
			if (sent_num == 256) {
				check(0, "record is full");
				return;
			}
			sent[sent_num].channel = channels[i];
			sent[sent_num].codeword = codeword;
			sent[sent_num].slot = codewords / 2;
			sent[sent_num].data_num = 0;
			sent[sent_num].tc_on = (tc1->dsp_mode == DSP_MODE_TRAFFIC);
			if (channels[i] != cc) {
				on_traffic = &sent[sent_num++];
				continue;
			}
			with_data_num = 0;
			if (codeword.type == MPT_AHY && codeword.params[MPT_AD])
				with_data_num = 2;
			if (codeword.type == MPT_HEAD)
				with_data_num = (codeword.params[MPT_LEN] < 2) ? 2 : 4;
			if (codeword.type == MPT_AHYQ && codeword.params[MPT_IDENT2] == IDENT_IPFIXI)
				with_data_num = 2;
			if (codeword.type == MPT_ACKT && (codeword.params[MPT_IDENT1] == IDENT_IPFIXI || codeword.params[MPT_IDENT1] == IDENT_PABXI || codeword.params[MPT_IDENT1] == IDENT_PSTNGI))
				with_data_num = 2;
			if (with_data_num)
				with_data = &sent[sent_num];
			sent_num++;
		}
		codewords++;
		osmo_gettimeofday_override_add(0, CODEWORD_US);
		osmo_timers_update();
	}
}

static int count(mpt1327_t *channel, enum mpt1327_codeword_type type)
{
	int i, num = 0;

	for (i = 0; i < sent_num; i++) {
		if (sent[i].channel == channel && sent[i].codeword.type == type)
			num++;
	}
	return num;
}

/* the first codeword a channel has sent with this type and these addresses */
static struct sent *find_on(mpt1327_t *channel, enum mpt1327_codeword_type type, int prefix, int ident1, int ident2)
{
	int i;

	for (i = 0; i < sent_num; i++) {
		if (sent[i].channel == channel && sent[i].codeword.type == type
		 && (int)sent[i].codeword.params[MPT_PFIX] == prefix
		 && (int)sent[i].codeword.params[MPT_IDENT1] == ident1
		 && (int)sent[i].codeword.params[MPT_IDENT2] == ident2)
			return &sent[i];
	}
	return NULL;
}

/* the same on the control channel */
static struct sent *find(enum mpt1327_codeword_type type, int prefix, int ident1, int ident2)
{
	return find_on(cc, type, prefix, ident1, ident2);
}

/* an acknowledgement on the first traffic channel */
static int found_ack(enum mpt1327_codeword_type type, int qual, int prefix, int ident1, int ident2)
{
	struct sent *s = find_on(tc1, type, prefix, ident1, ident2);

	return s && (int)s->codeword.params[MPT_QUAL] == qual;
}

/* the same, with a value of one more parameter */
static int found(enum mpt1327_codeword_type type, int prefix, int ident1, int ident2, enum mpt1327_parameters param, uint64_t value)
{
	struct sent *s = find(type, prefix, ident1, ident2);

	return s && s->codeword.params[param] == value;
}

static void receive(mpt1327_t *channel, mpt1327_codeword_t codeword)
{
	mpt1327_receive_codeword(channel, mpt1327_encode_codeword(&codeword), 1.0, 1.0);
}

static mpt1327_codeword_t message(enum mpt1327_codeword_type type, int prefix, int ident1, int ident2)
{
	mpt1327_codeword_t codeword;

	memset(&codeword, 0, sizeof(codeword));
	codeword.type = type;
	codeword.params[MPT_PFIX] = prefix;
	codeword.params[MPT_IDENT1] = ident1;
	codeword.params[MPT_IDENT2] = ident2;
	return codeword;
}

/* a radio unit sends a message on the control channel, with one more parameter */
static void radio(enum mpt1327_codeword_type type, int prefix, int ident1, int ident2, enum mpt1327_parameters param, uint64_t value)
{
	mpt1327_codeword_t codeword = message(type, prefix, ident1, ident2);

	codeword.params[param] = value;
	receive(cc, codeword);
}

static void maintenance(mpt1327_t *channel, int prefix, int ident, int oper)
{
	mpt1327_codeword_t codeword = message(MPT_MAINT, prefix, ident, 0);

	codeword.params[MPT_CHAN] = atoi(channel->sender.kanal);
	codeword.params[MPT_OPER] = oper;
	receive(channel, codeword);
}

static void begin(const char *what)
{
	printf("%s\n", what);
	flush_units();
	mpt1327_flush_queue(cc);
	mpt1327_go_idle(cc);
	mpt1327_go_idle(tc1);
	mpt1327_go_idle(tc2);
	memset(&cc->rx_sched, 0, sizeof(cc->rx_sched));
	releases = answers = alerts = setups = last_cause = 0;
	last_dialing[0] = '\0';
	sent_num = codewords = frame_left = lost_slots = 0;
	with_data = on_traffic = NULL;
	memset(transmits, 0, sizeof(transmits));
}

static int idle(void)
{
	return tc1->state == STATE_IDLE && tc1->dsp_mode == DSP_MODE_OFF && tc2->state == STATE_IDLE && tc2->dsp_mode == DSP_MODE_OFF;
}

static int near(double a, double b)
{
	return fabs(a - b) < 0.5;
}

static void test_bands(void)
{
	static const char *wrong[] = { "", "custom", "=", "tx=358", "rx=348", "tx=358,rx=358", "tx=358,rx=0", "tx=-358,rx=348",
		"tx=358x,rx=348", "tx=inf,rx=348", "tx=358,rx=348,step=0", "tx=358,rx=348,channels=0-5", "tx=358,rx=348,channels=1-1024",
		"tx=358,rx=348,channels=9-8", "tx=358,rx=348,channels=1-5x", "tx=358,rx=348,foo=1", "tx=358,,rx=348" };
	unsigned int i;
	int band;

	printf("bands\n");
	/* MPT 1347 4.1.1, 4.1.2, 5.1.2: frequencies and CHAN fields of channel 58 and 560 */
	band = mpt1327_band_by_short_name("MPT1343/1");
	check(near(mpt1327_channel2freq(band, 58, 0), 177212500.0) && near(mpt1327_channel2freq(band, 58, 1), 185212500.0), "sub-band 1, channel 58");
	check(near(mpt1327_channel2freq(band, 560, 0), 183487500.0) && near(mpt1327_channel2freq(band, 560, 1), 191487500.0), "sub-band 1, channel 560");
	check(mpt1327_channel2chan(band, 58) == 0x201 && mpt1327_channel2chan(band, 560) == 0x3f7, "sub-band 1, CHAN field");
	check(mpt1327_channel2freq(band, 57, 0) == 0.0 && mpt1327_channel2freq(band, 561, 0) == 0.0, "sub-band 1, channels outside");
	band = mpt1327_band_by_short_name("MPT1343/2");
	check(near(mpt1327_channel2freq(band, 58, 0), 201212500.0) && near(mpt1327_channel2freq(band, 58, 1), 193212500.0), "sub-band 2, channel 58");
	check(near(mpt1327_channel2freq(band, 560, 0), 207487500.0) && near(mpt1327_channel2freq(band, 560, 1), 199487500.0), "sub-band 2, channel 560");
	check(mpt1327_channel2chan(band, 58) == 0x001 && mpt1327_channel2chan(band, 560) == 0x1f7, "sub-band 2, CHAN field");
	band = mpt1327_band_by_short_name("regionet43/1");
	check(near(mpt1327_channel2freq(band, 1, 0), 420012500.0) && near(mpt1327_channel2freq(band, 799, 1), 419987500.0), "Regionet43/1");
	check(near(mpt1327_channel2freq(band, 1, 2), -10e6) && mpt1327_channel2chan(band, 799) == 799, "Regionet43/1, duplex distance and CHAN field");

	band = mpt1327_band_by_short_name("tx=358,rx=348");
	check(band == BAND_CUSTOM, "own band");
	check(near(mpt1327_channel2freq(band, 58, 0), 358725000.0) && near(mpt1327_channel2freq(band, 58, 1), 348725000.0), "own band, channel 58");
	check(mpt1327_channel2freq(band, 1023, 0) > 0.0 && mpt1327_channel2chan(band, 1023) == 1023, "own band, last channel");
	for (i = 0; i < sizeof(wrong) / sizeof(wrong[0]); i++)
		check(mpt1327_band_by_short_name(wrong[i]) == -1, wrong[i]);
	check(near(mpt1327_channel2freq(band, 58, 0), 358725000.0), "own band, kept when wrong values are given");
	band = mpt1327_band_by_short_name("tx=460,rx=450,step=25,channels=10-20");
	check(near(mpt1327_channel2freq(band, 10, 0), 460250000.0) && mpt1327_channel2freq(band, 9, 0) == 0.0 && mpt1327_channel2freq(band, 21, 0) == 0.0, "own band, 25 kHz and range");
	check(mpt1327_max_deviation(band) == 5000.0 && mpt1327_max_deviation(BAND_REGIONET43_SUB1) == 2500.0, "maximum deviation for 25 kHz and 12.5 kHz channels");
	band = mpt1327_band_by_short_name("tx=460,rx=450,step=20");
	check(mpt1327_max_deviation(band) == 4000.0, "maximum deviation for 20 kHz channels");
}

static void test_system_codes(void)
{
	static const uint16_t forbidden[12] = { 0x152e, 0x17c4, 0x189a, 0x1a71, 0x22d8, 0x3135, 0x4e26, 0x55eb, 0x5bc1, 0x626b, 0x6a57, 0x7c4d };
	int sys, i, num = 0, listed = 0;

	begin("system identity codes");
	for (sys = 0; sys < 0x8000; sys++)
		num += !mpt1327_sys_valid(sys);
	for (i = 0; i < 12; i++)
		listed += !mpt1327_sys_valid(forbidden[i]);
	check(num == 12 && listed == 12, "the 12 codes with the synchronisation sequence in the system codeword are refused (5.1.1)");
}

static void test_registration(void)
{
	struct sent *s;

	begin("registration");
	radio(MPT_RQR, 5, 100, 0, MPT_INFO, 0);
	run(10);
	check(count(cc, MPT_ACK) == 1 && found(MPT_ACK, 5, IDENT_REGI, 100, MPT_QUAL, 0), "registration is acknowledged");

	begin("registration of a radio that may not register");
	check(mpt1327_add_units("5/100-199") == 0, "the radios that may register are given");
	radio(MPT_RQR, 5, 250, 0, MPT_INFO, 0);
	radio(MPT_RQR, 5, 150, 0, MPT_INFO, 0);
	run(10);
	check(found(MPT_ACKX, 5, IDENT_REGI, 250, MPT_QUAL, 0) && !find(MPT_ACK, 5, IDENT_REGI, 250), "the registration is denied (8.2.1.2)");
	check(found(MPT_ACK, 5, IDENT_REGI, 150, MPT_QUAL, 0), "a radio of the given range is accepted");
	mpt1327_add_units(NULL);

	begin("a radio that has not registered requests a call");
	mpt1327_set_register_demand(1);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	s = find(MPT_ALHR, 5, 100, 0);
	check(s && s->codeword.params[MPT_M] == 20 && s->codeword.params[MPT_N] == 1, "it is told to register, M = 20, N = 1 (8.3.1)");
	check(found(MPT_AHY, 5, 200, 100, MPT_POINT, 0), "its call goes on");
	check(!lost_slots, "every slot is in a frame");
	radio(MPT_RQR, 5, 100, 0, MPT_INFO, 0);
	run(8);
	check(found(MPT_ACK, 5, IDENT_REGI, 100, MPT_QUAL, 0), "the registration is accepted");
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(12);
	check(find(MPT_GTC, 5, 200, 100) && tc1->dsp_mode == DSP_MODE_TRAFFIC, "the call is not ended by the registration it was told to make");
	mpt1327_go_idle(tc1);
	sent_num = 0;
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	check(!count(cc, MPT_ALHR), "a radio that has registered is not told again");

	begin("a radio that cannot register requests a call");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	check(count(cc, MPT_ALHR) == 1, "it is told once while its reply may come");
	radio(MPT_ACKX, 5, IDENT_TSCI, 100, MPT_QUAL, 0);
	run(4);
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(12);
	check(find(MPT_GTC, 5, 200, 100) && tc1->dsp_mode == DSP_MODE_TRAFFIC, "its call is not ended by its reply (8.3.2.1 c)");
	mpt1327_go_idle(tc1);
	run(120);
	sent_num = 0;
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	check(!count(cc, MPT_ALHR), "it is not told again");

	begin("a radio that did not reply requests a call again");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	radio(MPT_RQX, 5, 200, 100, MPT_RSVD, 0);
	run(120);
	sent_num = 0;
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	check(count(cc, MPT_ALHR) == 1, "it is told again");

	begin("a radio that has not registered calls an extension");
	radio(MPT_RQS, 5, 42, 100, MPT_EXT, 1);
	run(6);
	check(find(MPT_ALHR, 5, 100, 0) != NULL, "it is told to register");

	begin("a radio whose registration was denied requests a call");
	mpt1327_add_units("5/100-199");
	radio(MPT_RQS, 5, 200, 250, MPT_LEVEL, 1);
	run(6);
	check(find(MPT_ALHR, 5, 250, 0) != NULL, "it is told to register");
	radio(MPT_RQR, 5, 250, 0, MPT_INFO, 0);
	run(8);
	check(found(MPT_ACKX, 5, IDENT_REGI, 250, MPT_QUAL, 0), "the registration is denied (8.3.1)");
	radio(MPT_ACK, 5, 200, 250, MPT_QUAL, 0);
	run(12);
	check(find(MPT_GTC, 5, 200, 250) != NULL, "its call is served");
	mpt1327_go_idle(tc1);
	run(120);
	sent_num = 0;
	radio(MPT_RQS, 5, 200, 250, MPT_LEVEL, 1);
	run(6);
	check(!count(cc, MPT_ALHR), "it is not told again");
	mpt1327_add_units(NULL);
	mpt1327_set_register_demand(0);
	begin("a radio that has not registered requests a call, the option is off");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	check(!count(cc, MPT_ALHR), "it is not told to register");
}

static void test_radio_to_radio(void)
{
	struct sent *s;

	begin("radio 5/100 calls radio 5/200, which hangs up");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	check(found(MPT_AHY, 5, 200, 100, MPT_POINT, 0), "the called radio is checked (9.1.1.5)");
	check(!count(cc, MPT_GTC), "no channel is given before the called radio answers (9.1.1.5)");
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(20);
	s = find(MPT_GTC, 5, 200, 100);
	check(s && s->codeword.params[MPT_D] == 0, "both radios are sent to the channel");
	check(s && s->tc_on, "the channel is on when the radios are sent there");
	check(tc1->state == STATE_BUSY && tc1->dsp_mode == DSP_MODE_TRAFFIC, "the channel is in use");
	maintenance(tc1, 5, 100, OPER_PRESSEL_ON);
	check(tc1->pressel_on, "the caller is heard");
	maintenance(tc1, 5, 100, OPER_PRESSEL_OFF);
	check(!tc1->pressel_on, "the caller stops");
	maintenance(tc1, 5, 200, OPER_PRESSEL_ON);
	check(tc1->pressel_on, "the called radio is heard");
	maintenance(tc1, 5, 200, OPER_PRESSEL_OFF);
	maintenance(tc1, 5, 200, OPER_DISCONNECT);
	run(20);
	check(count(tc1, MPT_CLEAR) >= 2, "the called radio hangs up: CLEAR twice (9.1.2.6)");
	check(idle(), "the called radio hangs up: the channel is free");

	begin("radio 5/100 calls radio 5/200 and hangs up");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(20);
	maintenance(tc1, 5, 100, OPER_DISCONNECT);
	run(20);
	check(count(tc1, MPT_CLEAR) >= 2, "the caller hangs up: CLEAR twice (9.1.2.6)");
	check(idle(), "the caller hangs up: the channel is free");

	begin("radio 5/100 calls radio 5/200, which is not there");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(100);
	check(found(MPT_ACKV, 5, 200, 100, MPT_QUAL, 0), "the caller is told that the radio is not there (9.1.1.5)");
	check(!count(cc, MPT_GTC) && idle(), "no channel is given");

	begin("radio 5/100 calls radio 5/200, which refuses");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	radio(MPT_ACKV, 5, 200, 100, MPT_QUAL, 1);
	run(20);
	check(found(MPT_ACKV, 5, 200, 100, MPT_QUAL, 1), "the caller is told that the radio refuses (9.1.1.5)");
	check(!count(cc, MPT_GTC) && idle(), "no channel is given");

	begin("no free channel");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(6);
	radio(MPT_RQS, 5, 201, 101, MPT_LEVEL, 1);
	run(6);
	radio(MPT_ACK, 5, 201, 101, MPT_QUAL, 0);
	run(6);
	radio(MPT_RQS, 5, 202, 102, MPT_LEVEL, 1);
	run(6);
	check(found(MPT_ACKX, 5, 202, 102, MPT_QUAL, 1), "the third call is refused");

	begin("radio 5/100 calls the base station's own ident");
	radio(MPT_RQS, 5, IDENT_TSCI, 100, MPT_LEVEL, 1);
	run(20);
	check(found(MPT_ACKX, 5, IDENT_TSCI, 100, MPT_QUAL, 0) && !count(cc, MPT_GTC), "a call to a reserved ident is refused");

	begin("data call from radio 5/100 to radio 5/200");
	radio(MPT_RQS, 5, 200, 100, MPT_DT, 1);
	run(6);
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(20);
	check(found(MPT_GTC, 5, 200, 100, MPT_D, 1), "it is announced as data (9.1.1.12)");
}

static void test_other_prefix(void)
{
	struct sent *called, *calling;

	begin("radio 5/100 calls radio 7/300");
	radio(MPT_RQS, 5, IDENT_IPFIXI, 100, MPT_LEVEL, 1);
	run(4);
	check(found(MPT_AHYC, 5, IDENT_IPFIXI, 100, MPT_SLOTS, 1), "the called number is asked for");
	radio(MPT_SAMIS, 0, 0, 0, MPT_PARAMETERS1, (7 << 13) | 300);
	run(6);
	check(found(MPT_AHY, 7, 300, IDENT_IPFIXI, MPT_POINT, 0), "the called radio is checked (9.1.1.5)");
	radio(MPT_ACK, 7, 300, IDENT_IPFIXI, MPT_QUAL, 0);
	run(20);
	called = find(MPT_GTC, 7, 300, IDENT_IPFIXI);
	calling = find(MPT_GTC, 5, IDENT_IPFIXI, 100);
	check(called != NULL, "the called radio is sent to the channel (5.4)");
	check(calling != NULL, "the caller is sent to the channel for its call (5.4)");
	check(called && calling && calling->slot == called->slot + 1, "the caller follows in the next slot (9.2.2.5)");
}

static void test_exchange(void)
{
	begin("radio 5/100 calls extension 1042 and cancels");
	radio(MPT_RQS, 5, 42, 100, MPT_EXT, 1);
	check(setups == 1 && !strcmp(last_dialing, "1042"), "the call is given to the network with the dialled number (MPT 1347 8.2)");
	radio(MPT_RQX, 5, IDENT_PABXI, 100, MPT_RSVD, 0);
	run(20);
	check(found(MPT_ACK, 5, IDENT_PABXI, 100, MPT_QUAL, 1), "the cancel is acknowledged (9.1.1.8)");
	check(releases == 1, "the call is released towards the network");
	check(idle(), "the channel is free");

	begin("radio 5/100 calls extension 42 and hangs up");
	radio(MPT_RQS, 5, 42, 100, MPT_EXT, 1);
	run(20);
	check(find(MPT_GTC, 5, IDENT_PABXI, 100) != NULL, "the caller is sent to the channel for its call (5.4)");
	maintenance(tc1, 5, 100, OPER_DISCONNECT);
	run(20);
	check(releases == 1 && idle(), "the call ends");

	begin("extension 42, no free channel");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 42, 100, MPT_EXT, 1);
	run(10);
	check(found(MPT_ACKX, 5, IDENT_PABXI, 100, MPT_QUAL, 1), "the call is refused with the gateway's ident (5.5.2.1)");

	begin("extension number above 7999");
	radio(MPT_RQS, 5, 8000, 100, MPT_EXT, 1);
	run(10);
	check(setups == 0 && found(MPT_ACKX, 5, IDENT_PABXI, 100, MPT_QUAL, 0), "the call is refused (MPT 1347 8.2)");

	begin("a cancel without a call");
	radio(MPT_RQX, 5, 200, 100, MPT_RSVD, 0);
	run(10);
	check(found(MPT_ACK, 5, 200, 100, MPT_QUAL, 1), "it is acknowledged (9.1.1.8)");

	begin("radio 5/100 calls a long number, 1234567891234");
	{
		mpt1327_codeword_t codeword;

		radio(MPT_RQS, 5, IDENT_PSTNGI, 100, MPT_FLAG1, 1);
		run(4);
		check(found(MPT_AHYC, 5, IDENT_PSTNGI, 100, MPT_SLOTS, 2), "two slots are asked for");
		codeword = message(MPT_SAMIS, 0, 0, 0);
		codeword.params[MPT_DESC] = 1;
		codeword.params[MPT_PARAMETERS1] = 0x12345;
		codeword.params[MPT_PARAMETERS2] = (1 << 16) | 0x6789;
		receive(cc, codeword);
		codeword = message(MPT_SAMIS_DT, 0, 0, 0);
		codeword.params[MPT_BCD11] = 0x1234fffffffULL;
		receive(cc, codeword);
		run(20);
		check(setups == 1, "the call is given to the network");
		check(!strcmp(last_dialing, "1234567891234"), "the number is given as dialled (5.6.1.2.2)");
		check(find(MPT_GTC, 5, IDENT_PSTNGI, 100) != NULL, "the caller is sent to the channel for its call (5.4)");

		begin("the numbers for the network are set by options");
		check(mpt1327_set_numbers(0, "0") == 0 && mpt1327_set_numbers(10000, "") < 0 && mpt1327_set_numbers(0, "0a") < 0, "wrong values are refused");
		radio(MPT_RQS, 5, 42, 101, MPT_EXT, 1);
		check(setups == 1 && !strcmp(last_dialing, "42"), "offset 0: the extension number is given as received");
		begin("a number sent in full, with a prefix set");
		radio(MPT_RQS, 5, IDENT_PSTNGI, 102, MPT_FLAG1, 0);
		run(4);
		codeword = message(MPT_SAMIS, 0, 0, 0);
		codeword.params[MPT_DESC] = 1;
		codeword.params[MPT_PARAMETERS1] = 0x12345;
		codeword.params[MPT_PARAMETERS2] = 0xffff;
		receive(cc, codeword);
		run(20);
		check(setups == 1 && !strcmp(last_dialing, "012345"), "the prefix is put in front of a number sent in full");
		mpt1327_set_numbers(1000, "");

		begin("a corrupt codeword within a long number");
		radio(MPT_RQS, 5, IDENT_PSTNGI, 100, MPT_FLAG1, 1);
		run(4);
		codeword = message(MPT_SAMIS, 0, 0, 0);
		codeword.params[MPT_DESC] = 1;
		codeword.params[MPT_PARAMETERS2] = 1 << 16;
		receive(cc, codeword);
		mpt1327_receive_corrupt(cc);
		radio(MPT_RQR, 6, 300, 0, MPT_INFO, 0);
		check(setups == 0, "another radio's codeword is not taken as digits");
		run(10);
		check(find(MPT_ACK, 6, IDENT_REGI, 300) != NULL, "the other radio's registration is acknowledged");
		run(40);
		check(count(cc, MPT_AHYC) == 2, "the number is asked for again (9.1.1.3)");
		run(80);
		check(found(MPT_ACKV, 5, IDENT_PSTNGI, 100, MPT_QUAL, 0) && idle(), "without a number the call is given up (9.1.1.3)");
	}
}

static void test_emergency(void)
{
	struct sent *ack, *ask;

	begin("emergency call from radio 5/100 to radio 7/300");
	radio(MPT_RQE, 5, IDENT_IPFIXI, 100, MPT_D, 0);
	run(8);
	ack = find(MPT_ACKE, 5, IDENT_IPFIXI, 100);
	ask = find(MPT_AHYC, 5, IDENT_IPFIXI, 100);
	check(ack && ask && ack->slot < ask->slot, "it is acknowledged before the number is asked for (10.1.2)");

	begin("emergency call from radio 5/100 to the busy radio 5/200");
	check(call_down_setup(1, "", 0, "0050200") == 0, "radio 5/200 gets a call");
	radio(MPT_RQE, 5, 200, 100, MPT_D, 0);
	run(8);
	ack = find(MPT_ACKE, 5, 200, 100);
	ask = find(MPT_ACKV, 5, 200, 100);
	check(ack && ask && ack->slot < ask->slot, "it is acknowledged before the result (10.1.1)");

	begin("emergency call while the radio's other call is set up");
	radio(MPT_RQS, 5, 201, 100, MPT_LEVEL, 1);
	run(2);
	radio(MPT_RQE, 5, 202, 100, MPT_D, 0);
	run(12);
	check(!find(MPT_ACKV, 5, 201, 100) && !find(MPT_ACKX, 5, 201, 100), "no more messages for the previous call (10.1.3)");
	check(find(MPT_GTC, 5, 202, 100) != NULL, "the emergency call gets its channel");
}

static void test_requests(void)
{
	begin("status message to the base station");
	radio(MPT_RQQ, 5, IDENT_TSCI, 100, MPT_STATUS, 5);
	run(10);
	check(found(MPT_ACK, 5, IDENT_TSCI, 100, MPT_QUAL, 0), "it is acknowledged (13.1.1.1)");

	begin("standard data request");
	receive(cc, message(MPT_RQD, 5, 200, 100));
	run(10);
	check(find(MPT_ACKX, 5, 200, 100) != NULL, "it is refused");
}

static void test_status(void)
{
	struct sent *s;

	begin("status message from radio 5/100 to 5/200");
	radio(MPT_RQQ, 5, 200, 100, MPT_STATUS, 7);
	run(4);
	check(found(MPT_AHYQ, 5, 200, 100, MPT_STATUS, 7), "the called unit gets it");
	check(count(cc, MPT_ACK) == 0, "no result before the called unit has responded");
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(10);
	check(found(MPT_ACK, 5, 200, 100, MPT_QUAL, 0), "the calling unit gets the result");
	check(count(cc, MPT_AHYQ) == 1 && idle(), "it is sent once, no traffic channel is used");
	run(60);
	check(count(cc, MPT_ACK) == 2 && count(cc, MPT_ACKV) == 0 && count(cc, MPT_AHYQ) == 1, "nothing follows");

	begin("the called unit refuses the status message");
	radio(MPT_RQQ, 5, 200, 100, MPT_STATUS, 7);
	run(4);
	radio(MPT_ACKX, 5, 200, 100, MPT_QUAL, 1);
	run(10);
	check(found(MPT_ACKX, 5, 200, 100, MPT_QUAL, 1), "the calling unit gets the reason");

	begin("status message without response");
	radio(MPT_RQQ, 5, 200, 100, MPT_STATUS, 7);
	run(10);
	radio(MPT_RQQ, 5, 200, 100, MPT_STATUS, 7);
	run(80);
	check(count(cc, MPT_AHYQ) == 2, "it is sent twice");
	check(found(MPT_ACKI, 5, 200, 100, MPT_QUAL, 1), "a repeated request is told to wait");
	check(found(MPT_ACKV, 5, 200, 100, MPT_QUAL, 0), "the calling unit is told that there is no contact");

	begin("status message to a group and to itself");
	radio(MPT_RQQ, 5, IDENT_ALLI, 100, MPT_STATUS, 7);
	radio(MPT_RQQ, 5, 100, 100, MPT_STATUS, 7);
	run(20);
	check(found(MPT_ACKX, 5, IDENT_ALLI, 100, MPT_QUAL, 0) && found(MPT_ACKX, 5, 100, 100, MPT_QUAL, 0) && count(cc, MPT_AHYQ) == 0, "both are refused");

	begin("status message to a unit in a call");
	radio(MPT_RQS, 5, 200, 300, MPT_LEVEL, 1);
	run(4);
	radio(MPT_ACK, 5, 200, 300, MPT_QUAL, 0);
	run(10);
	radio(MPT_RQQ, 5, 200, 100, MPT_STATUS, 7);
	run(10);
	check(found(MPT_ACKV, 5, 200, 100, MPT_QUAL, 1) && count(cc, MPT_AHYQ) == 0, "the calling unit is told that it is engaged");

	begin("status message from radio 5/100 to 9/200");
	radio(MPT_RQQ, 5, IDENT_IPFIXI, 100, MPT_STATUS, 7);
	run(4);
	check(found(MPT_AHYC, 5, IDENT_IPFIXI, 100, MPT_SLOTS, 1), "the called number is requested");
	{
		mpt1327_codeword_t number = message(MPT_SAMIS, 0, 0, 0);

		number.params[MPT_PARAMETERS1] = 9 << 13 | 200;
		receive(cc, number);
	}
	run(8);
	s = find(MPT_AHYQ, 9, 200, IDENT_IPFIXI);
	check(s && s->codeword.params[MPT_STATUS] == 7 && s->data_num == 2, "the called unit gets it with a data codeword and a filler");
	check(s && s->data[0] == (5 << 13 | 100) && !(s->data[1] >> 46), "with the calling number, the next slot is reserved");
	radio(MPT_ACKB, 9, 200, IDENT_IPFIXI, MPT_QUAL, 1);
	run(8);
	check(count(cc, MPT_AHYQ) == 2, "it is repeated on request");
	radio(MPT_ACK, 9, 200, IDENT_IPFIXI, MPT_QUAL, 0);
	run(10);
	check(found(MPT_ACK, 5, IDENT_IPFIXI, 100, MPT_QUAL, 0), "the calling unit gets the result");

	begin("the calling unit cancels its status message");
	radio(MPT_RQQ, 5, 200, 100, MPT_STATUS, 7);
	radio(MPT_RQX, 5, 200, 100, MPT_QUAL, 0);
	run(40);
	check(count(cc, MPT_AHYQ) == 0 && found(MPT_ACK, 5, 200, 100, MPT_QUAL, 1), "it is not sent any more");

	begin("status message of the base station");
	check(mpt1327_send_status(5, 200, 12) == 0, "it is taken");
	check(mpt1327_send_status(5, 200, 13) < 0, "a second one has to wait");
	run(6);
	check(found(MPT_AHYQ, 5, 200, IDENT_TSCI, MPT_STATUS, 12), "it is sent");
	radio(MPT_ACK, 5, 200, IDENT_TSCI, MPT_QUAL, 0);
	run(40);
	check(count(cc, MPT_AHYQ) == 1 && count(cc, MPT_ACK) == 0, "the response ends it");
	check(mpt1327_send_status(5, 200, 32) < 0 && mpt1327_send_status(5, IDENT_ALLI, 1) < 0, "wrong values are refused");
}

/* a radio unit sends the short data message */
static void short_data(int prefix, int ident1, int prefix2, int ident2, const uint64_t *data, int num)
{
	mpt1327_codeword_t codeword = message(MPT_HEAD, prefix, ident1, ident2);
	int i;

	codeword.params[MPT_PREFIX2] = prefix2;
	codeword.params[MPT_LEN] = num - 1;
	receive(cc, codeword);
	for (i = 0; i < num; i++) {
		codeword = message(MPT_HEAD_DT, 0, 0, 0);
		codeword.params[MPT_RSA] = data[i] >> 46;
		codeword.params[MPT_PARAMETERS] = data[i] & 0x3fffffffffffULL;
		receive(cc, codeword);
	}
}

static void test_short_data(void)
{
	static const uint64_t data[4] = { 0x512345678abcULL, 0x0fedcba98765ULL, 0x4aaaaaaaaaaaULL, 0x155555555555ULL };
	uint64_t text_data[4], access_data[4];
	char text[SHORT_DATA_TEXT];
	struct sent *s;
	int num, i;

	begin("short data message from radio 5/100 to 5/200, three slots");
	radio(MPT_RQC, 5, 200, 100, MPT_SLOTS, 3);
	run(8);
	s = find(MPT_AHYC, 5, IDENT_SDMI, 100);
	check(s && s->codeword.params[MPT_SLOTS] == 3 && s->codeword.params[MPT_DESC] == 0, "it is requested");
	check(count(cc, MPT_AHY) == 2 && s && s[1].codeword.type == MPT_AHY && s[1].slot == s->slot + 1 && s[2].slot == s->slot + 2, "its slots are reserved");
	short_data(5, 200, 5, 100, data, 4);
	run(8);
	s = find(MPT_HEAD, 5, 200, 100);
	check(s && s->codeword.params[MPT_PREFIX2] == 5 && s->codeword.params[MPT_LEN] == 3 && s->data_num == 4, "the called unit gets it");
	check(s && !memcmp(s->data, data, sizeof(data)), "the data are the same");
	run(4);
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(40);
	check(count(cc, MPT_HEAD) == 1 && found(MPT_ACK, 5, 200, 100, MPT_QUAL, 0) && idle(), "the calling unit gets the result, no traffic channel is used");
	check(lost_slots == 0, "no slot is left without a frame");

	for (num = 1; num <= 4; num++) {
		begin("short data message with 1 to 4 data codewords to 9/200");
		radio(MPT_RQC, 5, IDENT_IPFIXI, 100, MPT_SLOTS, (num + 1) / 2 + 1);
		run(4);
		check(found(MPT_AHYC, 5, IDENT_SDMI, 100, MPT_SLOTS, (num + 1) / 2 + 1), "it is requested");
		short_data(9, 200, 5, 100, data, num);
		run(20);
		s = find(MPT_HEAD, 9, 200, 100);
		check(s && s->codeword.params[MPT_PREFIX2] == 5 && (int)s->codeword.params[MPT_LEN] == num - 1, "the called unit gets it");
		check(s && !memcmp(s->data, data, num * sizeof(data[0])), "the data are the same");
		check(s && s->data_num == ((num + 1) & ~1) && !(s->data[s->data_num - 1] >> 46), "the slot after it is reserved");
		run(20);
		check(count(cc, MPT_HEAD) == 2, "it is repeated without response");
		run(30);
		check(found(MPT_ACKV, 5, IDENT_IPFIXI, 100, MPT_QUAL, 0) && lost_slots == 0, "the calling unit is told that there is no contact");
	}

	begin("short data message is not received");
	radio(MPT_RQC, 5, 200, 100, MPT_SLOTS, 2);
	run(4);
	{
		mpt1327_codeword_t head = message(MPT_HEAD, 5, 200, 100);

		head.params[MPT_PREFIX2] = 5;
		head.params[MPT_LEN] = 1;
		receive(cc, head);
		mpt1327_receive_corrupt(cc);
	}
	run(24);
	check(count(cc, MPT_AHYC) == 2 && count(cc, MPT_HEAD) == 0, "it is requested again");
	short_data(5, 200, 5, 100, data, 2);
	run(10);
	s = find(MPT_HEAD, 5, 200, 100);
	check(s && s->data_num == 2 && !memcmp(s->data, data, 2 * sizeof(data[0])), "the called unit gets it complete");

	begin("short data message that is never sent");
	radio(MPT_RQC, 5, 200, 100, MPT_SLOTS, 2);
	run(80);
	check(count(cc, MPT_AHYC) == 2 && found(MPT_ACKV, 5, 200, 100, MPT_QUAL, 0), "the request is given up");
	short_data(5, 200, 5, 100, data, 2);
	run(20);
	check(count(cc, MPT_HEAD) == 0, "a message without request is ignored");

	begin("short data message longer than requested");
	radio(MPT_RQC, 5, 200, 100, MPT_SLOTS, 2);
	run(4);
	short_data(5, 200, 5, 100, data, 4);
	run(10);
	check(count(cc, MPT_HEAD) == 0, "it is ignored");

	begin("short data message to another prefix than requested");
	radio(MPT_RQC, 5, 200, 100, MPT_SLOTS, 2);
	run(4);
	short_data(9, 200, 5, 100, data, 2);
	run(10);
	check(count(cc, MPT_HEAD) == 0, "it is ignored");

	/* bit 2 set in every codeword */
	for (i = 0; i < 4; i++)
		access_data[i] = data[i] | 1ULL << 46;
	begin("short data message with the access flag set");
	radio(MPT_RQC, 5, 200, 100, MPT_SLOTS, 3);
	run(8);
	short_data(5, 200, 5, 100, access_data, 4);
	run(8);
	s = find(MPT_HEAD, 5, 200, 100);
	check(s && (s->data[0] >> 46) && !(s->data[1] >> 46) && (s->data[2] >> 46) && !(s->data[3] >> 46), "it is cleared in the second and fourth codeword only");

	begin("short data message of four codewords to all radio units");
	radio(MPT_RQC, 5, IDENT_ALLI, 100, MPT_SLOTS, 3);
	run(8);
	short_data(5, IDENT_ALLI, 5, 100, data, 4);
	run(20);
	s = find(MPT_HEAD, 5, IDENT_ALLI, 100);
	check(s && s->data[0] == data[0] && (s->data[1] >> 46) && s->data[2] == data[2] && (s->data[3] >> 46), "the flag is set in the second and fourth codeword");

	begin("call and message with the same calling ident to a unit");
	radio(MPT_RQC, 5, IDENT_IPFIXI, 100, MPT_SLOTS, 2);
	run(4);
	short_data(9, 200, 5, 100, data, 1);
	run(6);
	radio(MPT_RQS, 9, 200, 100, MPT_LEVEL, 1);
	run(6);
	check(found(MPT_ACKV, 5, IDENT_IPFIXI, 100, MPT_QUAL, 1) && find(MPT_AHY, 9, 200, 100) != NULL, "the call replaces the message");
	radio(MPT_ACK, 9, 200, 100, MPT_QUAL, 0);
	run(10);
	check(count(cc, MPT_GTC) > 0 && !found(MPT_ACK, 5, IDENT_IPFIXI, 100, MPT_QUAL, 0), "the response belongs to the call");

	begin("short data message to all radio units");
	radio(MPT_RQC, 5, IDENT_ALLI, 100, MPT_SLOTS, 2);
	run(4);
	short_data(5, IDENT_ALLI, 5, 100, data, 2);
	run(40);
	s = find(MPT_HEAD, 5, IDENT_ALLI, 100);
	check(count(cc, MPT_HEAD) == 2 && s && (s->data[1] >> 46), "it is sent twice, the slot after it is free");
	check(found(MPT_ACK, 5, IDENT_ALLI, 100, MPT_QUAL, 0) && find(MPT_ACK, 5, IDENT_ALLI, 100) > s, "the calling unit is told after it");

	begin("short data message to the base station");
	radio(MPT_RQC, 5, IDENT_TSCI, 100, MPT_SLOTS, 2);
	run(4);
	short_data(5, IDENT_TSCI, 5, 100, data, 1);
	run(10);
	check(count(cc, MPT_HEAD) == 0 && found(MPT_ACK, 5, IDENT_TSCI, 100, MPT_QUAL, 0), "it is acknowledged");

	begin("short data messages that are not possible");
	radio(MPT_RQC, 5, 200, 100, MPT_SLOTS, 1);
	radio(MPT_RQC, 5, IDENT_PSTNGI, 101, MPT_SLOTS, 2);
	run(20);
	check(found(MPT_ACKX, 5, 200, 100, MPT_QUAL, 0) && found(MPT_ACKX, 5, IDENT_PSTNGI, 101, MPT_QUAL, 0) && count(cc, MPT_AHYC) == 0, "they are refused");

	begin("a call after a request that got no response");
	radio(MPT_RQC, 5, 200, 100, MPT_SLOTS, 2);
	run(4);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(40);
	check(count(cc, MPT_AHYC) == 1 && find(MPT_AHY, 5, 200, 100) != NULL, "the call replaces the message");

	begin("text of the base station");
	check(mpt1327_send_text(5, 200, "Hello") == 0, "it is taken");
	run(10);
	s = find(MPT_HEAD, 5, 200, IDENT_TSCI);
	/* 1, format 011, first segment 1, spare 0, then 7 bits for each of the five characters and 6 bits left */
	check(s && s->codeword.params[MPT_LEN] == 0 && s->data[0] == (0x17ULL << 42 | (0x48ULL << 28 | 0x65ULL << 21 | 0x6c << 14 | 0x6c << 7 | 0x6f) << 6), "it is coded as in MPT 1343 14.2.2.3");
	radio(MPT_ACK, 5, 200, IDENT_TSCI, MPT_QUAL, 0);
	run(40);
	check(count(cc, MPT_HEAD) == 1 && count(cc, MPT_ACK) == 0, "the response ends it");

	for (i = 1; i <= SHORT_DATA_CHARS; i++) {
		num = mpt1327_text_to_data("The quick brown fox jumps" + SHORT_DATA_CHARS - i, text_data);
		check(num == ((i <= 5) ? 1 : (i <= 12) ? 2 : (i <= 18) ? 3 : 4), "number of data codewords");
		mpt1327_data_to_text(text_data, num, text);
		check(!strcmp(text, "The quick brown fox jumps" + SHORT_DATA_CHARS - i), "the text is read back");
	}
	check(mpt1327_text_to_data("The quick brown fox jumps!", text_data) < 0 && mpt1327_text_to_data("", text_data) < 0 && mpt1327_text_to_data("a\nb", text_data) < 0, "other texts are refused");
	/* 1, format 001, first segment 1, digits 1 to 0, then half of the digit 9 */
	text_data[0] = 0x4ULL << 44 | 3ULL << 42 | 0x1234567890ULL << 2 | 2;
	text_data[1] = 1ULL << 44 | 0xfffffffffffULL;
	mpt1327_data_to_text(text_data, 2, text);
	check(!strcmp(text, "12345678909"), "digits are read");
	mpt1327_data_to_text(data + 1, 2, text);
	check(!strcmp(text, "0x0fedcba98765 4aaaaaaaaaaa"), "another format is shown as numbers");
}

/* request to divert calls or to cancel diversions */
static void divert(int prefix, int ident1, int ident2, int types, int cancel, int flag1, int flag2)
{
	mpt1327_codeword_t codeword = message(MPT_RQT, prefix, ident1, ident2);

	codeword.params[MPT_SD] = types;
	codeword.params[MPT_DIV] = cancel;
	codeword.params[MPT_FLAG1] = flag1;
	codeword.params[MPT_FLAG2] = flag2;
	receive(cc, codeword);
}

/* a radio unit on the traffic channel sends a request or a response */
static void on_tc(enum mpt1327_codeword_type type, int prefix, int ident1, int ident2)
{
	mpt1327_codeword_t codeword = message(type, prefix, ident1, ident2);

	if (type == MPT_RQS)
		codeword.params[MPT_LEVEL] = 1;
	receive(tc1, codeword);
}

/* 5/100 and 5/200 are on the first traffic channel, nothing else is in the record */
static void begin_with_call(const char *text)
{
	begin(text);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(12);
	check(tc1->dsp_mode == DSP_MODE_TRAFFIC, "two radios are in a call");
	sent_num = 0;
	ends = 0;
}

/* a radio unit sends an address or a number on this channel */
static void address_on(mpt1327_t *channel, int desc, uint64_t parameters1, uint64_t parameters2)
{
	mpt1327_codeword_t codeword = message(MPT_SAMIS, 0, 0, 0);

	codeword.params[MPT_DESC] = desc;
	codeword.params[MPT_PARAMETERS1] = parameters1;
	codeword.params[MPT_PARAMETERS2] = parameters2;
	receive(channel, codeword);
}

static void address(int desc, uint64_t parameters1, uint64_t parameters2)
{
	address_on(cc, desc, parameters1, parameters2);
}

static void test_diversion(void)
{
	mpt1327_codeword_t digits = message(MPT_SAMIS_DT, 0, 0, 0);
	struct sent *s;

	check(mpt1327_add_dispatcher("0050900") == 0, "dispatcher");
	check(mpt1327_add_dispatcher("1280001") < 0 && mpt1327_add_dispatcher("0050000") < 0 && mpt1327_add_dispatcher("0058101") < 0 && mpt1327_add_dispatcher("50900") < 0 && mpt1327_add_dispatcher("00509000") < 0 && mpt1327_add_dispatcher("0050 90") < 0, "wrong dispatchers");

	begin("radio 5/200 diverts its speech calls to 5/300");
	divert(5, 300, 200, 1, 0, 0, 0);
	run(8);
	check(found(MPT_ACK, 5, 300, 200, MPT_QUAL, 0), "it is accepted");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(8);
	check(found(MPT_ACKT, 5, 300, 100, MPT_QUAL, 0) && find(MPT_ACKT, 5, 300, 100)->data_num == 0, "the calling unit is told the destination");
	check(count(cc, MPT_AHY) == 0 && idle(), "the unit is not called");
	radio(MPT_RQS, 5, 200, 100, MPT_DT, 1);
	run(4);
	check(find(MPT_AHY, 5, 200, 100) != NULL, "data calls are not diverted");
	radio(MPT_RQX, 5, 200, 100, MPT_QUAL, 0);
	run(20);
	sent_num = 0;
	radio(MPT_RQQ, 5, 200, 100, MPT_STATUS, 0);
	run(6);
	check(find(MPT_ACKT, 5, 300, 100) != NULL && count(cc, MPT_AHYQ) == 0, "the request to call back is diverted");
	sent_num = 0;
	radio(MPT_RQQ, 5, 200, 100, MPT_STATUS, 5);
	run(6);
	check(count(cc, MPT_ACKT) == 0 && count(cc, MPT_AHYQ) == 1, "other status messages are data");
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(10);
	sent_num = 0;
	radio(MPT_RQS, 5, 200, 300, MPT_LEVEL, 1);
	run(4);
	check(find(MPT_AHY, 5, 200, 300) != NULL, "the destination can call the unit");
	radio(MPT_RQX, 5, 200, 300, MPT_QUAL, 0);
	run(20);
	sent_num = 0;
	check(call_down_setup(7, "", 0, "0050200") == 0, "call from the network");
	run(4);
	check(find(MPT_AHY, 5, 300, IDENT_PABXI) != NULL && find(MPT_AHY, 5, 200, IDENT_PABXI) == NULL, "it goes to the destination");
	call_down_release(7, 16);
	run(20);
	sent_num = 0;
	divert(5, 200, 300, 0, 0, 0, 0);
	run(8);
	check(found(MPT_ACKX, 5, 200, 300, MPT_QUAL, 0), "a circle is refused");
	divert(5, 200, 200, 0, 1, 0, 0);
	run(8);
	check(found(MPT_ACK, 5, 200, 200, MPT_QUAL, 0), "it is cancelled");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(4);
	check(find(MPT_AHY, 5, 200, 100) != NULL && count(cc, MPT_ACKT) == 0, "the unit is called again");

	begin("diversion to another prefix");
	divert(5, IDENT_IPFIXI, 200, 0, 0, 0, 0);
	run(4);
	s = find(MPT_AHYC, 5, IDENT_IPFIXI, 200);
	check(s && s->codeword.params[MPT_DESC] == 0 && s->codeword.params[MPT_SLOTS] == 1, "the destination is requested");
	address(0, 9 << 13 | 300, 0);
	run(8);
	check(found(MPT_ACK, 5, IDENT_IPFIXI, 200, MPT_QUAL, 0), "it is accepted");
	radio(MPT_RQC, 5, 200, 100, MPT_SLOTS, 2);
	run(10);
	s = find(MPT_ACKT, 5, IDENT_IPFIXI, 100);
	check(s && s->data_num == 2 && s->data[0] == (9 << 13 | 300) && s->data[1] == 1ULL << 46, "short data message: the address is in a data codeword, the next slot is free");
	check(count(cc, MPT_ACKT) == 2 && lost_slots == 0, "it is sent twice");
	radio(MPT_RQS, 9, IDENT_IPFIXI, 100, MPT_LEVEL, 1);
	run(4);
	address(0, 5 << 13 | 200, 0);
	run(8);
	check(found(MPT_ACKT, 9, 300, 100, MPT_QUAL, 0) && idle(), "a unit with the prefix of the destination gets the ident only");
	radio(MPT_RQE, 5, 200, 101, MPT_D, 0);
	run(8);
	s = find(MPT_ACKE, 5, 200, 101);
	check(s && find(MPT_ACKT, 5, IDENT_IPFIXI, 101) && s->slot < find(MPT_ACKT, 5, IDENT_IPFIXI, 101)->slot && idle(), "emergency call: acknowledged first (10.1.1)");
	divert(9, IDENT_DIVERTI, 300, 0, 1, 0, 0);
	run(8);
	check(found(MPT_ACK, 9, IDENT_DIVERTI, 300, MPT_QUAL, 0), "the destination cancels every diversion to it");
	sent_num = 0;
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(4);
	check(find(MPT_AHY, 5, 200, 100) != NULL && count(cc, MPT_ACKT) == 0, "the unit is called again");

	begin("diversion to a telephone number of 24 digits");
	divert(5, IDENT_PSTNGI, 200, 0, 0, 1, 0);
	run(6);
	s = find(MPT_AHYC, 5, IDENT_PSTNGI, 200);
	check(s && s->codeword.params[MPT_DESC] == 1 && s->codeword.params[MPT_SLOTS] == 2, "the number is requested");
	address(1, 0x12345, 2 << 16 | 0x6789);
	digits.params[MPT_BCD11] = 0x01234567890ULL;
	receive(cc, digits);
	digits.params[MPT_BCD11] = 0x9876fffffffULL;
	receive(cc, digits);
	run(8);
	check(found(MPT_ACK, 5, IDENT_PSTNGI, 200, MPT_QUAL, 0), "it is accepted");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(16);
	s = find(MPT_ACKT, 5, IDENT_PSTNGI, 100);
	check(s && s->data_num == 4 && s->data[0] == (2ULL << 44 | 0x12345678901ULL), "first codeword, two follow");
	check(s && s->data[1] == (1ULL << 46 | 1ULL << 44 | 0x23456789098ULL) && s->data[2] == 0x76fffffffffULL && s->data[3] == 1ULL << 46, "the other digits and the filler");
	check(lost_slots == 0, "no slot is left without a frame");
	check(call_down_setup(8, "", 0, "0050200") < 0, "a call from the network is not sent back");

	begin("diversion to telephone and extension numbers");
	divert(5, IDENT_PSTNSI1 + 3, 200, 0, 0, 0, 0);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(10);
	check(found(MPT_ACKT, 5, IDENT_PSTNSI1 + 3, 100, MPT_QUAL, 0), "prearranged number");
	divert(5, IDENT_PABXI, 201, 0, 0, 0, 0);
	run(6);
	check(found(MPT_AHYC, 5, IDENT_PABXI, 201, MPT_DESC, 2), "the extension is requested");
	address(2, 2 << 13 | 3456, 1 << 17);
	radio(MPT_RQS, 5, 201, 100, MPT_LEVEL, 1);
	run(10);
	s = find(MPT_ACKT, 5, IDENT_PABXI, 100);
	check(s && s->data[0] == (1ULL << 36 | 2 << 13 | 3456), "short extension number");
	divert(5, IDENT_PABXI, 202, 0, 0, 0, 0);
	run(6);
	address(2, 0x12345, 0x67ff);
	radio(MPT_RQS, 5, 202, 101, MPT_LEVEL, 1);
	run(10);
	s = find(MPT_ACKT, 5, IDENT_PABXI, 101);
	check(s && s->data[0] == 0x1234567ffULL, "long extension number");

	begin("diversion of the calls of others");
	divert(5, 300, 100, 0, 0, 0, 1);
	divert(5, 200, 100, 0, 1, 0, 0);
	run(10);
	check(found(MPT_ACKX, 5, 300, 100, MPT_QUAL, 0) && found(MPT_ACKX, 5, 200, 100, MPT_QUAL, 0) && count(cc, MPT_AHYC) == 0, "not everybody may do it");
	divert(5, 300, 900, 0, 0, 0, 1);
	run(4);
	s = find(MPT_AHYC, 5, IDENT_DIVERTI, 900);
	check(s && s->codeword.params[MPT_DESC] == 0 && s->codeword.params[MPT_SLOTS] == 1, "the dispatcher is asked for the party");
	address(0, 5 << 13 | 200, 0);
	run(8);
	check(found(MPT_ACK, 5, 300, 900, MPT_QUAL, 0), "it is accepted");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(8);
	check(found(MPT_ACKT, 5, 300, 100, MPT_QUAL, 0), "the calls are diverted");
	sent_num = 0;
	divert(5, IDENT_IPFIXI, 900, 0, 0, 0, 1);
	run(4);
	address(0, 9 << 13 | 301, 0);
	run(4);
	address(0, 5 << 13 | 200, 0);
	run(8);
	check(find(MPT_AHYC, 5, IDENT_IPFIXI, 900) && find(MPT_AHYC, 5, IDENT_DIVERTI, 900) && found(MPT_ACK, 5, IDENT_IPFIXI, 900, MPT_QUAL, 0), "two addresses are requested");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(8);
	s = find(MPT_ACKT, 5, IDENT_IPFIXI, 100);
	check(s && s->data[0] == (9 << 13 | 301), "the new destination replaces the old one");
	divert(5, 200, 900, 0, 1, 0, 0);
	run(8);
	check(found(MPT_ACK, 5, 200, 900, MPT_QUAL, 0), "the dispatcher cancels it");

	begin("diversion requests that fail");
	divert(5, 300, 200, 3, 0, 0, 0);
	divert(5, 201, 201, 0, 0, 0, 0);
	divert(5, IDENT_ALLI, 202, 0, 0, 0, 0);
	run(16);
	check(found(MPT_ACKX, 5, 300, 200, MPT_QUAL, 0) && found(MPT_ACKX, 5, 201, 201, MPT_QUAL, 0) && found(MPT_ACKX, 5, IDENT_ALLI, 202, MPT_QUAL, 0), "wrong values are refused");
	divert(5, IDENT_IPFIXI, 200, 0, 0, 0, 0);
	run(80);
	check(count(cc, MPT_AHYC) == 2 && found(MPT_ACKV, 5, IDENT_IPFIXI, 200, MPT_QUAL, 0), "no address is received");
	divert(5, IDENT_IPFIXI, 200, 0, 0, 0, 0);
	radio(MPT_RQX, 5, IDENT_IPFIXI, 200, MPT_QUAL, 0);
	run(80);
	check(count(cc, MPT_AHYC) == 2 && found(MPT_ACK, 5, IDENT_IPFIXI, 200, MPT_QUAL, 1), "the request is cancelled");
}

static void test_include(void)
{
	mpt1327_codeword_t digits = message(MPT_SAMIS_DT, 0, 0, 0);
	mpt1327_codeword_t request;
	struct sent *s;
	int i;

	begin_with_call("radio 5/300 joins the call of 5/100 and 5/200");
	on_tc(MPT_RQS, 5, 300, 100);
	run(4);
	check(found_ack(MPT_ACKI, 1, 5, 300, 100), "the request is answered at once");
	s = find(MPT_AHY, 5, 300, IDENT_INCI);
	check(s && s->codeword.params[MPT_AD] == 1 && s->codeword.params[MPT_CHECK] == 0 && s->codeword.params[MPT_D] == 0, "the unit is asked on the control channel (11.1.5)");
	check(s && s->data_num == 2 && s->data[0] == (5 << 13 | 100) && s->data[1] == 0, "it is told who asks, the next slot is for its response");
	radio(MPT_RQS, 5, 300, 400, MPT_LEVEL, 1);
	run(4);
	check(found(MPT_ACKV, 5, 300, 400, MPT_QUAL, 1), "it is busy for others");
	radio(MPT_ACK, 5, 300, IDENT_INCI, MPT_QUAL, 0);
	run(12);
	check(found_ack(MPT_ACK, 0, 5, 300, 100), "the request is accepted");
	s = find(MPT_GTC, 5, 300, IDENT_INCI);
	check(s && s->codeword.params[MPT_CHAN] == mpt1327_channel2chan(tc1->band, atoi(tc1->sender.kanal)), "the unit is sent to the channel");
	check(ends == 2 && lost_slots == 0, "two transmissions on the traffic channel, no slot is left without a frame");
	run(60);
	check(tc1->state == STATE_BUSY && count(tc1, MPT_ACKV) == 0, "the call goes on");
	maintenance(tc1, 5, 300, OPER_PRESSEL_ON);
	check(tc1->pressel_on, "the third unit is heard");
	maintenance(tc1, 5, 300, OPER_PRESSEL_OFF);
	sent_num = 0;
	on_tc(MPT_RQS, 5, 300, 100);
	run(12);
	check(found_ack(MPT_ACK, 0, 5, 300, 100) && count(cc, MPT_GTC) == 2 && count(cc, MPT_AHY) == 0, "repeat call: only the channel is told again");
	maintenance(tc1, 5, 100, OPER_DISCONNECT);
	run(12);
	check(count(tc1, MPT_CLEAR) == 0 && tc1->dsp_mode == DSP_MODE_TRAFFIC, "the calling unit leaves, the others stay (11.1.9)");
	radio(MPT_RQS, 5, 400, 100, MPT_LEVEL, 1);
	run(4);
	check(find(MPT_AHY, 5, 400, 100) != NULL && tc1->dsp_mode == DSP_MODE_TRAFFIC, "it can make another call");
	radio(MPT_RQX, 5, 400, 100, MPT_QUAL, 0);
	maintenance(tc1, 5, 200, OPER_DISCONNECT);
	run(20);
	check(count(tc1, MPT_CLEAR) >= 2 && idle(), "one unit is left: the call ends");

	begin_with_call("a unit of three is seen on the control channel");
	on_tc(MPT_RQS, 5, 300, 100);
	run(4);
	radio(MPT_ACK, 5, 300, IDENT_INCI, MPT_QUAL, 0);
	run(12);
	radio(MPT_RQS, 5, 400, 300, MPT_LEVEL, 1);
	run(4);
	check(find(MPT_AHY, 5, 400, 300) != NULL && tc1->dsp_mode == DSP_MODE_TRAFFIC && count(tc1, MPT_CLEAR) == 0, "it has left, the others stay");
	maintenance(tc1, 5, 200, OPER_DISCONNECT);
	run(12);
	check(count(tc1, MPT_CLEAR) >= 2, "one unit is left: the call ends");

	begin_with_call("the unit does not join");
	on_tc(MPT_RQS, 5, 300, 100);
	run(60);
	check(count(cc, MPT_AHY) == 2 && found_ack(MPT_ACKV, 0, 5, 300, 100) && find(MPT_AHYX, 5, 300, IDENT_INCI) != NULL, "it does not respond");
	s = find_on(tc1, MPT_ACKV, 5, 300, 100);
	check(s && s->slot * 2 * CODEWORD_US < 2000000 + 18 * CODEWORD_US, "this is told before the radio gives up (TI)");
	on_tc(MPT_RQS, 5, 301, 100);
	run(4);
	radio(MPT_ACKV, 5, 301, IDENT_INCI, MPT_QUAL, 1);
	run(6);
	check(found_ack(MPT_ACKV, 1, 5, 301, 100), "it refuses");
	on_tc(MPT_RQS, 5, 302, 100);
	run(4);
	radio(MPT_ACKX, 5, 302, IDENT_INCI, MPT_QUAL, 0);
	run(6);
	check(found_ack(MPT_ACKX, 0, 5, 302, 100), "it cannot do this");
	on_tc(MPT_RQS, 5, 100, 100);
	run(6);
	check(found_ack(MPT_ACKX, 0, 5, 100, 100), "a unit cannot ask for itself");
	on_tc(MPT_RQS, 5, 303, 100);
	run(4);
	on_tc(MPT_RQS, 5, 304, 200);
	on_tc(MPT_RQS, 5, 304, 999);
	run(4);
	check(found_ack(MPT_ACKX, 1, 5, 304, 200) && !find_on(tc1, MPT_ACKX, 5, 304, 999), "one request at a time, and only from this call");
	on_tc(MPT_RQX, 5, 303, 100);
	run(12);
	check(found_ack(MPT_ACK, 1, 5, 303, 100) && find(MPT_AHYX, 5, 303, IDENT_INCI) != NULL, "the request is cancelled");
	i = count(cc, MPT_AHY);
	run(60);
	check(count(cc, MPT_AHY) == i && tc1->state == STATE_BUSY, "nothing more is sent for it");

	begin_with_call("the call ends while a unit is asked");
	on_tc(MPT_RQS, 5, 300, 100);
	run(4);
	maintenance(tc1, 5, 200, OPER_DISCONNECT);
	run(60);
	check(find(MPT_AHYX, 5, 300, IDENT_INCI) != NULL && count(tc1, MPT_CLEAR) >= 2 && idle(), "it is told, the channel is free");
	radio(MPT_ACK, 5, 300, IDENT_INCI, MPT_QUAL, 0);
	run(6);
	check(count(cc, MPT_GTC) == 0 && idle(), "a late response has no effect");

	begin_with_call("radio 9/300 joins, a busy one does not");
	on_tc(MPT_RQS, 5, IDENT_IPFIXI, 200);
	run(4);
	s = find_on(tc1, MPT_AHYC, 5, IDENT_IPFIXI, 200);
	check(s && s->codeword.params[MPT_DESC] == 0 && s->codeword.params[MPT_SLOTS] == 1, "the address is requested on the traffic channel");
	address_on(tc1, 0, 9 << 13 | 300, 0);
	run(4);
	s = find(MPT_AHY, 9, 300, IDENT_INCI);
	check(s && s->data[0] == (5 << 13 | 200) && found_ack(MPT_ACKI, 1, 5, IDENT_IPFIXI, 200), "the unit is asked");
	radio(MPT_ACK, 9, 300, IDENT_INCI, MPT_QUAL, 0);
	run(12);
	check(find(MPT_GTC, 9, 300, IDENT_INCI) && found_ack(MPT_ACK, 0, 5, IDENT_IPFIXI, 200), "it is sent to the channel");
	radio(MPT_RQS, 5, 501, 500, MPT_LEVEL, 1);
	run(6);
	radio(MPT_ACK, 5, 501, 500, MPT_QUAL, 0);
	run(12);
	on_tc(MPT_RQS, 5, 500, 100);
	run(6);
	check(found_ack(MPT_ACKV, 1, 5, 500, 100), "a unit in another call is busy");
	sent_num = 0;
	on_tc(MPT_RQS, 5, IDENT_IPFIXI, 100);
	run(60);
	check(count(tc1, MPT_AHYC) == 2 && found_ack(MPT_ACKV, 0, 5, IDENT_IPFIXI, 100), "no address is received");

	begin_with_call("a group joins");
	on_tc(MPT_RQS, 5, 6001, 100);
	run(12);
	check(count(cc, MPT_AHY) == 0 && find(MPT_GTC, 5, 6001, IDENT_INCI) && found_ack(MPT_ACK, 0, 5, 6001, 100), "it is sent to the channel, not asked");
	maintenance(tc1, 5, 200, OPER_DISCONNECT);
	run(12);
	check(count(tc1, MPT_CLEAR) == 0 && tc1->dsp_mode == DSP_MODE_TRAFFIC, "one unit and the group are left (11.1.9)");
	maintenance(tc1, 5, 100, OPER_DISCONNECT);
	run(20);
	check(count(tc1, MPT_CLEAR) >= 2 && idle(), "nobody tells the end any more: the call ends");

	begin_with_call("a telephone of 20 digits joins");
	i = setups;
	request = message(MPT_RQS, 5, IDENT_PSTNGI, 100);
	request.params[MPT_LEVEL] = 1;
	request.params[MPT_FLAG1] = 1;
	receive(tc1, request);
	run(4);
	s = find_on(tc1, MPT_AHYC, 5, IDENT_PSTNGI, 100);
	check(s && s->codeword.params[MPT_DESC] == 1 && s->codeword.params[MPT_SLOTS] == 2, "the number is requested");
	address_on(tc1, 1, 0x12345, 1 << 16 | 0x6789);
	digits.params[MPT_BCD11] = 0x01234567890ULL;
	receive(tc1, digits);
	run(6);
	check(setups == i + 1 && !strcmp(last_dialing, "12345678901234567890"), "it is called");
	check(found_ack(MPT_ACK, 0, 5, IDENT_PSTNGI, 100) && tc1->call->callref, "the request is accepted");
	on_tc(MPT_RQS, 5, IDENT_PSTNSI1, 100);
	run(6);
	check(found_ack(MPT_ACKX, 0, 5, IDENT_PSTNSI1, 100) && setups == i + 1, "a second telephone cannot join");
	i = releases;
	call_down_disconnect(tc1->call->callref, 17);
	run(12);
	check(releases == i + 1 && !tc1->call->callref && count(tc1, MPT_CLEAR) == 0, "the telephone leaves, the radios stay");
	on_tc(MPT_RQS, 5, IDENT_PSTNSI1, 100);
	run(6);
	check(tc1->call->callref != 0, "another telephone can join");
	maintenance(tc1, 5, 200, OPER_DISCONNECT);
	run(12);
	check(count(tc1, MPT_CLEAR) == 0 && releases == i + 1, "one radio and the telephone are left");
	call_down_release(tc1->call->callref, 16);
	run(20);
	check(count(tc1, MPT_CLEAR) >= 2 && idle(), "the telephone leaves: the call ends");

	begin_with_call("the calls of the unit are diverted");
	divert(5, IDENT_IPFIXI, 300, 0, 0, 0, 0);
	run(4);
	address(0, 9 << 13 | 301, 0);
	run(8);
	on_tc(MPT_RQS, 5, 300, 100);
	run(12);
	s = find_on(tc1, MPT_ACKT, 5, IDENT_IPFIXI, 100);
	check(s && s->data_num == 1 && s->data[0] == (9 << 13 | 301) && count(tc1, MPT_ACKT) == 2, "the destination is told on the traffic channel");
	check(find(MPT_AHY, 5, 300, IDENT_INCI) == NULL, "the unit is not asked");

	begin("a unit diverts its data calls to a group");
	divert(5, 6001, 200, 2, 0, 0, 0);
	run(8);
	radio(MPT_RQS, 5, 200, 100, MPT_DT, 1);
	run(10);
	s = find(MPT_ACKT, 5, IDENT_IPFIXI, 100);
	check(s && s->data[0] == (1 << 20 | 5 << 13 | 6001), "the destination is marked as a group");
	radio(MPT_RQS, 5, 200, 101, MPT_LEVEL, 1);
	run(4);
	check(find(MPT_AHY, 5, 200, 101) != NULL && count(cc, MPT_ACKT) == 2, "speech calls are not diverted");
	radio(MPT_RQX, 5, 200, 101, MPT_QUAL, 0);
	run(20);
	sent_num = 0;
	divert(5, IDENT_IPFIXI, 900, 0, 1, 0, 0);
	run(4);
	check(find(MPT_AHYC, 5, IDENT_IPFIXI, 900) != NULL, "to cancel it, a dispatcher is asked for the party");
	address(0, 5 << 13 | 200, 0);
	run(8);
	check(found(MPT_ACK, 5, IDENT_IPFIXI, 900, MPT_QUAL, 0), "it is cancelled");
	radio(MPT_RQS, 5, 200, 100, MPT_DT, 1);
	run(4);
	check(find(MPT_AHY, 5, 200, 100) != NULL && count(cc, MPT_ACKT) == 0, "the unit is called again");
}

static void test_network_call(void)
{
	begin("the network calls radio 5/200, it answers");
	check(call_down_setup(1, "", 0, "0050200") == 0, "the call is accepted");
	run(4);
	check(found(MPT_AHY, 5, 200, IDENT_PABXI, MPT_CHECK, 1), "the radio is called");
	radio(MPT_ACK, 5, 200, IDENT_PABXI, MPT_QUAL, 0);
	run(20);
	check(answers == 1 && count(cc, MPT_GTC) >= 1, "the radio is sent to the channel");
	check(find(MPT_GTC, 5, 200, IDENT_PABXI) != NULL, "it is sent there for this call (5.4)");
	maintenance(tc1, 5, 200, OPER_PRESSEL_ON);
	check(tc1->pressel_on, "the radio is heard");
	call_down_release(1, CAUSE_NORMAL);
	run(20);
	check(count(tc1, MPT_CLEAR) >= 2 && idle(), "the network releases: CLEAR twice");

	begin("the network calls radio 5/200, it rings and answers");
	call_down_setup(1, "", 0, "0050200");
	run(4);
	radio(MPT_ACKI, 5, 200, IDENT_PABXI, MPT_QUAL, 0);
	check(alerts == 1, "the network is told");
	run(20);
	radio(MPT_RQQ, 5, IDENT_TSCI, 200, MPT_STATUS, 0);
	run(20);
	check(answers == 1, "it answers");
	check(find(MPT_GTC, 5, 200, IDENT_PABXI) != NULL, "the answer is acknowledged with the call's channel (13.1.1.1)");

	begin("the network calls radio 5/200, it rings only");
	call_down_setup(1, "", 0, "0050200");
	run(4);
	radio(MPT_ACKI, 5, 200, IDENT_PABXI, MPT_QUAL, 0);
	run(2000);
	check(releases == 1 && idle(), "the time of ringing is limited (9.2.2.4)");

	begin("the network calls radio 5/200, it is not there");
	call_down_setup(1, "", 0, "0050200");
	run(150);
	check(releases == 1 && idle(), "the call ends");
	check(last_cause == CAUSE_OUTOFORDER, "the network is told the reason");

	begin("the network calls radio 5/200, it refuses");
	call_down_setup(1, "", 0, "0050200");
	run(4);
	radio(MPT_ACKV, 5, 200, IDENT_PABXI, MPT_QUAL, 1);
	run(20);
	check(releases == 1 && last_cause == CAUSE_BUSY, "the network is told that it is busy (9.1.1.5)");

	begin("the network calls two radios");
	call_down_setup(1, "", 0, "0050200");
	call_down_setup(3, "", 0, "0050201");
	run(4);
	call_down_release(1, CAUSE_NORMAL);
	run(20);
	radio(MPT_ACK, 5, 201, IDENT_PABXI, MPT_QUAL, 0);
	run(20);
	check(find(MPT_AHYX, 5, 200, IDENT_PABXI) && !find(MPT_AHYX, 5, 201, IDENT_PABXI), "the right call is released");
	call_down_release(3, CAUSE_NORMAL);
	run(20);
	check(count(tc1, MPT_CLEAR) + count(tc2, MPT_CLEAR) >= 2 && idle(), "the second call is released");
}

static void test_frames(void)
{
	int i;

	begin("random access while radios are called");
	for (i = 0; i < 20; i++) {
		call_down_setup(1, "", 0, "0050200");
		run(3 + i % 5);
		call_down_release(1, CAUSE_NORMAL);
		run(20);
	}
	check(!lost_slots, "no slot is lost for random access (7.2.5)");
}

static void test_groups(void)
{
	static const char *wrong[] = { "", "x", "0", "8101", "200-100", "128/1", "-1/5", "5/", "/5", "5/100x", "5/100-200x", "5/100-" };
	unsigned int i;

	printf("ranges of groups\n");
	for (i = 0; i < sizeof(wrong) / sizeof(wrong[0]); i++)
		check(mpt1327_add_groups(wrong[i]) < 0, wrong[i]);
	check(mpt1327_add_groups("5/6000-6100") == 0 && mpt1327_add_groups("7000") == 0, "ranges are accepted");

	begin("radio 5/100 calls group 5/6001");
	radio(MPT_RQS, 5, 6001, 100, MPT_LEVEL, 1);
	run(10);
	check(!count(cc, MPT_AHY) && find(MPT_GTC, 5, 6001, 100), "a group is not checked");
	maintenance(tc1, 5, 201, OPER_PRESSEL_ON);
	check(tc1->pressel_on, "a member is heard with its own address (9.2.2.6)");
	maintenance(tc1, 5, 6001, OPER_DISCONNECT);
	run(20);
	check(!count(tc1, MPT_CLEAR) && tc1->state == STATE_BUSY, "a member leaves, the call goes on (9.1.2.6)");
	maintenance(tc1, 5, 100, OPER_DISCONNECT);
	run(20);
	check(count(tc1, MPT_CLEAR) >= 2 && idle(), "the caller hangs up: CLEAR twice (9.1.2.6)");

	begin("radio 6/100 calls ident 6001, which is a group of prefix 5 only");
	radio(MPT_RQS, 6, 6001, 100, MPT_LEVEL, 1);
	run(6);
	check(find(MPT_AHY, 6, 6001, 100) && !count(cc, MPT_GTC), "it is checked as a radio");

	begin("radio 6/100 calls ident 7000, a group of every prefix");
	radio(MPT_RQS, 6, 7000, 100, MPT_LEVEL, 1);
	run(6);
	check(!count(cc, MPT_AHY) && find(MPT_GTC, 6, 7000, 100), "a group is not checked");

	begin("the network calls group 5/6001");
	check(call_down_setup(1, "", 0, "0056001") == 0, "the call is accepted");
	run(10);
	check(answers == 1 && find(MPT_GTC, 5, 6001, IDENT_PABXI), "the group is sent to the channel");

	begin("system wide call from radio 5/100");
	radio(MPT_RQS, 5, IDENT_ALLI, 100, MPT_LEVEL, 1);
	run(6);
	check(!count(cc, MPT_AHY) && find(MPT_GTC, 5, IDENT_ALLI, 100), "all radios are sent to the channel");
}

static void test_disturbances(void)
{
	int i;

	begin("two radios call long numbers at the same time");
	radio(MPT_RQS, 5, IDENT_IPFIXI, 100, MPT_LEVEL, 1);
	radio(MPT_RQS, 5, IDENT_IPFIXI, 101, MPT_LEVEL, 1);
	run(6);
	check(count(cc, MPT_AHYC) == 1, "only one is asked at a time");
	radio(MPT_SAMIS, 0, 0, 0, MPT_PARAMETERS1, (7 << 13) | 300);
	run(6);
	check(count(cc, MPT_AHYC) == 2, "then the other");
	radio(MPT_SAMIS, 0, 0, 0, MPT_PARAMETERS1, (7 << 13) | 301);
	run(6);
	check(find(MPT_AHY, 7, 300, IDENT_IPFIXI) && find(MPT_AHY, 7, 301, IDENT_IPFIXI), "both numbers are called");

	begin("a radio repeats its request");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(4);
	check(count(cc, MPT_AHY) == 1 && tc2->state == STATE_IDLE, "there is one call");
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(10);
	i = count(cc, MPT_GTC);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(10);
	check(count(cc, MPT_GTC) > i && tc2->state == STATE_IDLE, "the channel is told again, because the caller was not heard there");

	begin("another radio on the channel");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(4);
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(10);
	maintenance(tc1, 5, 300, OPER_PRESSEL_ON);
	check(!tc1->pressel_on, "it is not heard");
	maintenance(tc1, 5, 300, OPER_DISCONNECT);
	run(10);
	check(!count(tc1, MPT_CLEAR), "it cannot end the call");
	radio(MPT_RQS, 5, 200, 300, MPT_LEVEL, 1);
	run(6);
	check(found(MPT_ACKV, 5, 200, 300, MPT_QUAL, 1), "a radio in a call is busy (9.1.1.5)");
	check(call_down_setup(1, "", 0, "0050200") == -CAUSE_BUSY, "also for the network");
	run(700);
	check(count(tc1, MPT_CLEAR) >= 2 && idle(), "nobody transmits: the call ends");

	begin("redial at once");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(4);
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(10);
	maintenance(tc1, 5, 100, OPER_DISCONNECT);
	run(2);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(4);
	check(!count(cc, MPT_ACKV) && count(cc, MPT_AHY) == 2, "the called radio is not busy any more");

	begin("a radio registers during its call");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(4);
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(10);
	radio(MPT_RQR, 5, 200, 0, MPT_INFO, 0);
	run(20);
	check(count(tc1, MPT_CLEAR) >= 2 && idle(), "the call ends");

	begin("emergency call from radio 5/100 to radio 5/200");
	radio(MPT_RQE, 5, 200, 100, MPT_D, 0);
	run(6);
	check(!count(cc, MPT_AHY) && find(MPT_GTC, 5, 200, 100), "it is not delayed by a check (10.1.6)");
}

static void test_queue(void)
{
	struct sent *wait, *go;

	mpt1327_set_queue(50);
	check(mpt1327_set_queue(601) < 0 && mpt1327_set_queue(-1) < 0, "wrong waiting times are refused");

	begin("a call waits for a traffic channel");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(10);
	check(found(MPT_ACKQ, 5, 200, 100, MPT_QUAL, 0) && !find(MPT_ACKX, 5, 200, 100), "the caller is told that its call waits (9.1.1.4)");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(10);
	check(count(cc, MPT_ACKQ) == 2 && !find(MPT_AHY, 5, 200, 100), "a repeated request is acknowledged again");
	mpt1327_go_idle(tc1);
	run(10);
	wait = find(MPT_ACKQ, 5, 200, 100);
	go = find(MPT_AHY, 5, 200, 100);
	check(wait && go && wait->slot < go->slot, "the call goes on when a channel is free");
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(12);
	check(find(MPT_GTC, 5, 200, 100) != NULL, "the radios are sent to the channel");

	begin("a call waits too long");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 42, 100, MPT_EXT, 1);
	run(10);
	check(found(MPT_ACKQ, 5, IDENT_PABXI, 100, MPT_QUAL, 0), "a call to an extension waits with the gateway's ident");
	run(730);
	check(!find(MPT_AHY, 5, IDENT_PABXI, 100), "the caller is not asked within 39 seconds");
	run(30);
	check(found(MPT_AHY, 5, IDENT_PABXI, 100, MPT_POINT, 1), "then it is asked whether it still waits, which restarts its timer (9.1.1.7)");
	radio(MPT_ACK, 5, IDENT_PABXI, 100, MPT_QUAL, 0);
	run(140);
	check(!find(MPT_ACKV, 5, IDENT_PABXI, 100) && count(cc, MPT_AHY) == 1, "it still waits after 48 seconds, it is not asked again");
	run(80);
	check(found(MPT_ACKV, 5, IDENT_PABXI, 100, MPT_QUAL, 0) && setups == 0, "it is given up after the time that is set");
	mpt1327_go_idle(tc1);
	run(10);
	check(setups == 0, "it is not set up later");

	mpt1327_set_queue(600);
	begin("the caller of a waiting call does not respond");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(940);
	check(count(cc, MPT_AHY) == 3, "it is asked three times");
	mpt1327_go_idle(tc1);
	run(200);
	check(count(cc, MPT_AHY) == 3 && !find(MPT_ACKV, 5, 200, 100), "nothing more is sent for the call after 50 seconds (9.1.1.10)");

	begin("the caller of a waiting call has given up");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(770);
	radio(MPT_ACKX, 5, 200, 100, MPT_QUAL, 0);
	mpt1327_go_idle(tc1);
	run(100);
	check(count(cc, MPT_AHY) == 1, "the call is dropped, the called radio is not asked");

	begin("a call waits for two minutes");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(770);
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(770);
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(770);
	check(count(cc, MPT_AHY) == 3, "the caller is asked every 40 seconds");
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	sent_num = 0;
	mpt1327_go_idle(tc1);
	run(10);
	check(found(MPT_AHY, 5, 200, 100, MPT_POINT, 0), "the call goes on when a channel is free");
	radio(MPT_ACKI, 5, 200, 100, MPT_QUAL, 0);
	sent_num = 0;
	run(760);
	check(found(MPT_AHY, 5, 200, 100, MPT_POINT, 1), "the caller is asked again while the called radio rings");
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(20);
	check(tc1->dsp_mode != DSP_MODE_TRAFFIC, "its response is not taken for the answer of the called radio");
	mpt1327_set_queue(50);

	begin("the called radio answers while the caller is asked");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	radio(MPT_ACKI, 5, 200, 100, MPT_QUAL, 0);
	run(755);
	check(found(MPT_AHY, 5, 200, 100, MPT_POINT, 0) && count(cc, MPT_AHY) == 2, "the caller is asked");
	radio(MPT_RQQ, 5, IDENT_TSCI, 200, MPT_STATUS, STATUS_OFF_HOOK);
	run(12);
	check(find(MPT_GTC, 5, 200, 100) != NULL, "the answer is not taken for the caller's response");

	begin("a channel becomes free while the caller of a waiting call is asked");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(755);
	mpt1327_go_idle(tc1);
	run(6);
	check(count(cc, MPT_AHY) == 1, "the call is not set up before the caller has responded");
	radio(MPT_ACK, 5, 200, 100, MPT_QUAL, 0);
	run(6);
	check(count(cc, MPT_AHY) == 2 && tc1->state == STATE_BUSY, "then it is set up");

	begin("a radio with a waiting call sends a status message");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(4);
	radio(MPT_RQQ, 5, 300, 100, MPT_STATUS, 7);
	mpt1327_go_idle(tc1);
	run(10);
	check(!find(MPT_AHY, 5, 200, 100), "its call is not set up");

	begin("the caller does not respond while the called radio rings");
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	radio(MPT_ACKI, 5, 200, 100, MPT_QUAL, 0);
	run(1000);
	check(!find(MPT_ACKV, 5, 200, 100) && find(MPT_AHYX, 5, 200, 100) && idle(), "the call is given up, only the called radio is told (9.1.1.10)");

	begin("a radio with a waiting call registers");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(4);
	radio(MPT_RQR, 5, 100, 0, MPT_INFO, 0);
	mpt1327_go_idle(tc1);
	run(10);
	check(find(MPT_ACK, 5, IDENT_REGI, 100) && !find(MPT_AHY, 5, 200, 100), "its call is not set up");

	begin_with_call("the caller of a waiting call is asked to join a call and refuses");
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 300, 101, MPT_LEVEL, 1);
	run(6);
	check(found(MPT_ACKQ, 5, 300, 101, MPT_QUAL, 0), "radio 5/101 waits for a channel");
	on_tc(MPT_RQS, 5, 101, 100);
	run(4);
	check(find(MPT_AHY, 5, 101, IDENT_INCI) != NULL, "radio 5/101 is asked");
	mpt1327_go_idle(tc2);
	run(4);
	check(!find(MPT_AHY, 5, 300, 101), "its call still waits");
	radio(MPT_ACKV, 5, 101, IDENT_INCI, MPT_QUAL, 1);
	run(20);
	check(find(MPT_AHY, 5, 300, 101) != NULL, "its waiting call is set up afterwards");

	begin("a waiting call is cancelled");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(4);
	radio(MPT_RQX, 5, 200, 100, MPT_RSVD, 0);
	mpt1327_go_idle(tc1);
	run(10);
	check(found(MPT_ACK, 5, 200, 100, MPT_QUAL, 1) && !find(MPT_AHY, 5, 200, 100), "it is acknowledged and not set up (9.1.1.8)");

	begin_with_call("a call waits for the called radio");
	radio(MPT_RQS, 5, 200, 101, MPT_LEVEL, 1);
	run(10);
	check(found(MPT_ACKQ, 5, 200, 101, MPT_QUAL, 1) && !find(MPT_ACKV, 5, 200, 101), "the caller is told that the called radio is in a call (9.1.1.4)");
	radio(MPT_RQS, 5, 201, 102, MPT_LEVEL, 1);
	run(10);
	check(find(MPT_AHY, 5, 201, 102) != NULL, "another call does not wait behind it");
	maintenance(tc1, 5, 100, OPER_DISCONNECT);
	run(30);
	check(find(MPT_AHY, 5, 200, 101) != NULL, "the call goes on when the called radio is free");

	begin_with_call("the caller of a waiting call gets another call");
	radio(MPT_RQS, 5, 200, 101, MPT_LEVEL, 1);
	run(10);
	check(found(MPT_ACKQ, 5, 200, 101, MPT_QUAL, 1), "radio 5/101 waits for 5/200");
	radio(MPT_RQS, 5, 101, 102, MPT_LEVEL, 1);
	run(6);
	radio(MPT_ACK, 5, 101, 102, MPT_QUAL, 0);
	run(12);
	check(tc2->dsp_mode == DSP_MODE_TRAFFIC, "radio 5/102 and 5/101 are in a call");
	maintenance(tc1, 5, 100, OPER_DISCONNECT);
	run(40);
	check(tc2->dsp_mode == DSP_MODE_TRAFFIC && !count(tc2, MPT_CLEAR) && !find(MPT_AHY, 5, 200, 101), "that call goes on, the waiting call is dropped");

	begin_with_call("an extension number above 7999 is asked to join");
	{
		mpt1327_codeword_t request = message(MPT_RQS, 5, 8000, 100);

		request.params[MPT_EXT] = 1;
		receive(tc1, request);
		run(12);
		check(setups == 0 && found_ack(MPT_ACKX, 0, 5, IDENT_PABXI, 100), "the request is refused (MPT 1347 8.2)");
	}

	begin("a new request when a channel becomes free for a waiting call");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	run(6);
	mpt1327_go_idle(tc1);
	radio(MPT_RQS, 5, 300, 101, MPT_LEVEL, 1);
	run(10);
	check(find(MPT_AHY, 5, 200, 100) && found(MPT_ACKQ, 5, 300, 101, MPT_QUAL, 0) && !find(MPT_AHY, 5, 300, 101), "the call that waits gets the channel, the new one waits");

	begin("emergency call right after a request that waits");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 200, 100, MPT_LEVEL, 1);
	radio(MPT_RQE, 5, 202, 100, MPT_D, 0);
	run(10);
	check(!find(MPT_ACKQ, 5, 200, 100) && find(MPT_ACKE, 5, 202, 100), "the acknowledgement of the previous request is not sent (10.1.3)");

	begin("an emergency call does not wait");
	mpt1327_new_state(tc1, STATE_BUSY, NULL);
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQE, 5, 200, 100, MPT_D, 0);
	run(10);
	check(!find(MPT_ACKQ, 5, 200, 100) && found(MPT_ACKX, 5, 200, 100, MPT_QUAL, 1), "it is refused (no channel is taken from another call)");
	mpt1327_set_queue(0);
}

/* cc is a control and traffic channel here */
static void test_combined(void)
{
	begin("a call on the combined channel, while another call is set up");
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	check(call_down_setup(1, "", 0, "0050200") == 0 && tc1->state == STATE_BUSY, "the first call takes the traffic channel");
	check(call_down_setup(2, "", 0, "0050201") == 0 && cc->state == STATE_BUSY, "the second call takes the combined channel");
	run(8);
	radio(MPT_ACK, 5, 201, IDENT_PABXI, MPT_QUAL, 0);
	run(10);
	check(count(cc, MPT_GTC) == 2 && cc->dsp_mode == DSP_MODE_TRAFFIC, "the channel is changed after the last message");
	check(releases == 1 && tc1->state == STATE_IDLE, "the other call is given up");
	check(call_down_setup(3, "", 0, "0050202") == -CAUSE_NOCHANNEL, "no call without a control channel");
	call_down_release(2, CAUSE_NORMAL);
	run(20);
	check(count(cc, MPT_CLEAR) >= 2 && cc->state == STATE_IDLE && cc->dsp_mode == DSP_MODE_CONTROL, "it becomes control channel again");
	radio(MPT_RQR, 5, 100, 0, MPT_INFO, 0);
	run(10);
	check(find(MPT_ACK, 5, IDENT_REGI, 100) != NULL, "a registration is acknowledged");

	begin_with_call("the combined channel is lost while a unit is asked to join");
	mpt1327_new_state(tc2, STATE_BUSY, NULL);
	radio(MPT_RQS, 5, 501, 500, MPT_LEVEL, 1);
	run(4);
	on_tc(MPT_RQS, 5, 300, 100);
	run(4);
	check(find(MPT_AHY, 5, 300, IDENT_INCI) != NULL, "it is asked");
	radio(MPT_ACK, 5, 501, 500, MPT_QUAL, 0);
	run(8);
	check(cc->dsp_mode == DSP_MODE_TRAFFIC && found_ack(MPT_ACKX, 1, 5, 300, 100), "the request is refused");
	sent_num = 0;
	run(80);
	check(count(cc, MPT_AHY) == 0 && count(cc, MPT_AHYX) == 0 && tc1->dsp_mode == DSP_MODE_TRAFFIC, "nothing about it is sent in the other call");
	on_tc(MPT_RQS, 5, 301, 100);
	run(6);
	check(found_ack(MPT_ACKX, 1, 5, 301, 100), "another request is refused too");
}

int main(void)
{
	init_codeword();
	osmo_gettimeofday_override = true;
	osmo_gettimeofday_override_time.tv_sec = 1000;
	mpt1327_set_queue(0);
	test_bands();
	init_sysdef(0x0088, 10, 5, 1, 30);
	check(mpt1327_create(BAND_REGIONET43_SUB1, "1", CHAN_TYPE_CC, "", 1, 48000, 1, 1, NULL, NULL, NULL, NULL, 0, -INFINITY) == 0
	   && mpt1327_create(BAND_REGIONET43_SUB1, "2", CHAN_TYPE_TC, "", 1, 48000, 1, 1, NULL, NULL, NULL, NULL, 0, -INFINITY) == 0
	   && mpt1327_create(BAND_REGIONET43_SUB1, "3", CHAN_TYPE_TC, "", 1, 48000, 1, 1, NULL, NULL, NULL, NULL, 0, -INFINITY) == 0, "channels");
	if (failed)
		return 1;
	cc = (mpt1327_t *)sender_head;
	tc1 = (mpt1327_t *)sender_head->next;
	tc2 = (mpt1327_t *)sender_head->next->next;

	test_system_codes();
	test_registration();
	test_radio_to_radio();
	test_other_prefix();
	test_exchange();
	test_emergency();
	test_requests();
	test_status();
	test_short_data();
	test_diversion();
	test_network_call();
	test_frames();
	test_groups();
	test_include();
	test_disturbances();
	test_queue();

	flush_units();
	while (sender_head)
		mpt1327_destroy(sender_head);

	check(mpt1327_create(BAND_REGIONET43_SUB1, "1", CHAN_TYPE_CC_TC, "", 1, 48000, 1, 1, NULL, NULL, NULL, NULL, 0, -INFINITY) == 0
	   && mpt1327_create(BAND_REGIONET43_SUB1, "2", CHAN_TYPE_TC, "", 1, 48000, 1, 1, NULL, NULL, NULL, NULL, 0, -INFINITY) == 0
	   && mpt1327_create(BAND_REGIONET43_SUB1, "3", CHAN_TYPE_TC, "", 1, 48000, 1, 1, NULL, NULL, NULL, NULL, 0, -INFINITY) == 0, "channels, one combined");
	if (failed)
		return 1;
	cc = (mpt1327_t *)sender_head;
	tc1 = (mpt1327_t *)sender_head->next;
	tc2 = (mpt1327_t *)sender_head->next->next;
	test_combined();

	flush_units();
	while (sender_head)
		mpt1327_destroy(sender_head);
	printf("%d checks, %d failed\n", checks, failed);
	return failed ? 1 : 0;
}
