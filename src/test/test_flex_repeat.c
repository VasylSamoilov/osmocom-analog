/* FLEX network mode: a message is sent as often as it is asked for, also one that takes several frames */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libtime/get_time.h"
#include "../libpagercharset/pager_charset.h"
#include "../libmobile/main_mobile.h"
#include "../flex/flex.h"
#include "../flex/scheduler.h"

/* the parts of the program that are not used */
void print_help(const char __attribute__((unused)) *arg0) {}
double quit_after_time = 0;
const struct pager_charset *flex_charset = &pager_charset_flex_generic_generic_ascii;
int flex_kanji = 0;

static flex_t flex;
static int fails;

static void check(const char *what, int length, int retransmit, int interval, int expected_frames)
{
	char text[4001];
	flex_msg_t *msg;
	int frames = 0;

	memset(text, 'A', length);
	msg = flex_msg_create(&flex, 1234567, FLEX_MSG_TYPE_HEX, text, length);
	msg->retransmit_max = retransmit;
	msg->retransmit_interval = interval;
	while (flex.msg_list && frames < 4000) {
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
		frames++;
	}
	if (frames != expected_frames)
		fails++;
	printf("%s  %s: %d frames, expected %d\n", (frames == expected_frames) ? "ok  " : "FAIL", what, frames, expected_frames);
}

static void check_sent(const char *what, int length)
{
	char text[4001];
	int frames = 0;

	memset(text, 'A', length);
	flex_msg_create(&flex, 1234567, FLEX_MSG_TYPE_HEX, text, length);
	while (flex.msg_list && frames < 1000) {
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
		frames++;
	}
	if (flex.msg_list)
		fails++;
	printf("%s  %s, %d times: %d frames\n", flex.msg_list ? "FAIL" : "ok  ", what, flex.num_transmissions, frames);
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);
}

/* On to a frame of the hour, 0-1919 */
static void go_to(uint32_t frame)
{
	flex_frame_time_t ft;

	do {
		sample_clock_advance(15, 8);
		flex_scheduler_get_time(&flex, &ft);
	} while (ft.cycle * 128 + ft.frame != frame);
}

int main(void)
{
	logging_init();
	sample_clock_set_start(1700000000.0);
	sample_clock_start();
	if (flex_scheduler_init(&flex) < 0)
		return 1;
	flex.sender.kanal = "1";
	flex.tx = 1;
	flex.network_mode = 1;
	flex.sched_ers_done = 1;
	flex.state = FLEX_STATE_NET_FRAME;
	flex.fixed_speed = -1;
	flex.td_collapse = -1;
	flex.num_transmissions = 1;
	flex.max_message_number = 63;
	flex.default_blocking_length = 1;
	sender_head = &flex.sender;

	check("one frame, once", 40, 0, 10, 1);
	check("one frame, twice more", 40, 2, 10, 21);
	check("two frames, once", 800, 0, 10, 2);
	/* the second time 10 frames after the end of the first */
	check("two frames, once more", 800, 1, 10, 13);
	check("two frames, twice more", 800, 2, 10, 24);

	go_to(1915);
	check("over the end of the hour", 40, 2, 10, 21);
	go_to(1915);
	check("two frames over the end of the hour", 800, 1, 10, 13);
	check("half an hour and more", 40, 1, 1500, 1501);
	check("an hour", 40, 1, 1920, 1921);

	/* a subframe of 44, 29 or 22 words for a message */
	flex.collapse = 1;
	for (flex.num_transmissions = 2; flex.num_transmissions <= 4; flex.num_transmissions++) {
		check_sent("multiple transmission, 40 digits", 40);
		check_sent("multiple transmission, 800 digits", 800);
		check_sent("multiple transmission, 4000 digits", 4000);
	}

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
