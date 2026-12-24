/* NMT base station: a short message to a MS. The MS's frames go through nmt_receive_frame(), the base
 * station's are taken by nmt_get_frame(). */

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

/* the first letter of a message is the code 0 of the GSM alphabet */
static void test_first_letter(void)
{
	transaction_t *trans;

	printf("A message that begins with '@'\n");
	deliver_sms("767,5123456,@home");
	trans = get_transaction_list();
	CHECK(trans && trans->sms_len == 5 && trans->sms_string[0] == 0, "the MS is paged");
	ms_frame(cc, NMT_MESSAGE_10a, 0);
	CHECK(trans && trans->dms_call, "the MS answers: a message, not a call");
	while (get_transaction_list())
		destroy_transaction(get_transaction_list());
}

int main(void)
{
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

	test_first_letter();

	if (failures) {
		printf("%d check(s) failed\n", failures);
		return 1;
	}
	printf("all checks passed\n");
	return 0;
}
