/* NMT base station: the area information a mobile station sends back (NMT Doc 450-1, 1997, 4.3.3.10):
 * TY2 in frames 10b, 10c, 11a and 12; in the shortened frames 10a and 11b only T, and in 11b on the
 * calling channel t1t2 = 00, so only t3t4 (the 2 last bits of Y1) tell the area there. An MS approved
 * to earlier specifications sends TY2 = 00. The frames go through nmt_receive_frame() as received.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../nmt/nmt.h"
#include "../libmobile/main_mobile.h"
#include "../libmobile/subscribers.h"
#include "../nmt/frame.h"
#include "../nmt/transaction.h"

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

/* the base station: area no 2, Y1 = 6 (t3t4 = 10 binary), Y2 = 3 */
#define AREA_NO		2
#define Y1		6
#define Y2		3

static nmt_t *channel(enum nmt_chan_type type, const char *kanal)
{
	nmt_t *nmt = calloc(1, sizeof(*nmt));

	nmt->sender.kanal = kanal;
	nmt->sysinfo.system = 450;
	nmt->sysinfo.chan_type = type;
	nmt->sysinfo.ms_power = 1;
	nmt->sysinfo.area_no = AREA_NO;
	nmt->sysinfo.traffic_area = (Y1 << 4) | Y2;
	nmt->state = STATE_IDLE;
	return nmt;
}

static void ms_frame(nmt_t *nmt, enum nmt_mt mt, uint8_t t, uint8_t y)
{
	frame_t frame;

	memset(&frame, 0, sizeof(frame));
	frame.mt = mt;
	frame.channel_no = nmt_encode_channel(450, atoi(nmt->sender.kanal), nmt->sysinfo.ms_power);
	frame.ms_country = nmt_digits2value("5", 1);
	frame.ms_number = nmt_digits2value("123456", 6);
	if (mt == NMT_MESSAGE_11a)
		frame.ms_password = nmt_digits2value("102", 3);
	frame.area_info = t;
	frame.traffic_area = y;
	nmt_receive_frame(nmt, encode_frame(450, &frame, 0) + 26, 1.0, 1.0, 1);
}

static void clear(void)
{
	while (get_transaction_list())
		destroy_transaction(get_transaction_list());
}

/* a priority MS calls out with 11b on the calling channel: taken? */
static int pms_call(uint8_t t)
{
	nmt_t *cc = channel(CHAN_TYPE_CC, "201");
	int taken;

	sender_head = &cc->sender;
	ms_frame(cc, NMT_MESSAGE_11b, t, 0);
	taken = (get_transaction_list() != NULL);
	clear();
	sender_head = NULL;
	free(cc);
	return taken;
}

/* a called MS seizes a traffic channel with 10c: bound to its call? */
static int called_seizure(uint8_t t, uint8_t y)
{
	nmt_t *tc = channel(CHAN_TYPE_TC, "202");
	nmt_subscriber_t subscr;
	transaction_t *trans;
	int taken;

	sender_head = &tc->sender;
	memset(&subscr, 0, sizeof(subscr));
	subscr.country = '5';
	strcpy(subscr.number, "123456");
	trans = create_transaction(&subscr);
	trans->cc_phase = CC_PHASE_PAGE;
	ms_frame(tc, NMT_MESSAGE_10c, t, y);
	taken = (trans->nmt == tc);
	clear();
	sender_head = NULL;
	free(tc);
	return taken;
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

/* a MS updates its roaming with 11a on a traffic channel: is it in the list of phones? */
static int roaming_update(uint8_t t, uint8_t y)
{
	nmt_t *tc = channel(CHAN_TYPE_TC, "202");
	int i, taken;

	sender_head = &tc->sender;
	unlink("test_nmt_area.list");
	subscribers_open("nmt", "./test_nmt_area.list");
	for (i = 0; i < 4; i++)
		ms_frame(tc, NMT_MESSAGE_11a, t, y);
	subscribers_close();
	taken = listed("test_nmt_area.list", "\"number\":\"5123456\",\"state\":\"registered\",\"how\":\"roaming update\",\"ids\":\"password=102\",\"channel\":\"202\"");
	unlink("test_nmt_area.list");
	unlink("test_nmt_area.list.lock");
	clear();
	sender_head = NULL;
	free(tc);
	return taken;
}

int main(void)
{
	const uint8_t t_own = (0 << 2) | (Y1 & 3), t_other = (0 << 2) | ((Y1 + 1) & 3);
	const uint8_t ty_own = (AREA_NO << 2) | (Y1 & 3);

	loglevel = LOGL_ERROR;
	if (init_frame() < 0)
		return 1;

	printf("Frame 11b on the calling channel (only T, t1t2 = 00)\n");
	CHECK(pms_call(t_own), "t3t4 = Y1's last bits, t1t2 = 00 (area no 2, Y2 3): taken");
	CHECK(!pms_call(t_other), "t3t4 of another Y1: not taken");
	CHECK(pms_call(0), "T = 0 (MS of earlier specifications): taken");

	printf("Frame 10c on the traffic channel (TY2)\n");
	CHECK(called_seizure(ty_own, Y2), "own area no, Y1 and Y2: taken");
	CHECK(!called_seizure((1 << 2) | (Y1 & 3), Y2), "area no 1: not taken");
	CHECK(!called_seizure(ty_own, Y2 + 1), "another Y2: not taken");
	CHECK(called_seizure(0, 0), "TY2 = 00 (MS of earlier specifications): taken");

	printf("Frame 11a on the traffic channel (roaming update)\n");
	CHECK(roaming_update(ty_own, Y2), "own area: the phone is in the list");
	CHECK(!roaming_update((1 << 2) | (Y1 & 3), Y2), "area no 1: it is not");

	if (failures) {
		printf("%d check(s) failed\n", failures);
		return 1;
	}
	printf("all checks passed\n");
	return 0;
}
