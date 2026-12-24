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
#include "../flex/frame.h"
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

static flex_msg_t *add(uint64_t capcode, int speed, double polarity)
{
	flex_msg_t *msg = flex_msg_create(&flex, capcode, FLEX_MSG_TYPE_ALPHA, "x", 1);

	msg->speed = speed;
	msg->modulation_type = (speed == 6400) ? FLEX_MOD_4FSK : FLEX_MOD_2FSK;
	flex_msg_set_polarity(msg, polarity);
	return msg;
}

/* Frames until the queue has no more than some messages */
static int frames_until(int left)
{
	int frames = 0;

	while (flex.tx_pol[0].msg_count + flex.tx_pol[1].msg_count > left && frames < 1000) {
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
		frames++;
	}
	return frames;
}

/* Which polarity and speed a frame gets */
static void check_choice(void)
{
	uint64_t members[2] = { 1234567, 1234569 };
	flex_msg_t *msg, *group;
	char why[256];
	int i, frames, ok;

	/* pagers that listen in the same frame of 4 */
	flex.collapse = 2;
	for (i = 0; i < 3; i++)
		add(1234567, 1600, 1.0);
	add(1234567, 6400, -1.0);
	frames = frames_until(0);
	ok = frames <= 16;
	fails += !ok;
	printf("%s  two polarities and speeds, collapse 2: %d frames\n", ok ? "ok  " : "FAIL", frames);
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);

	flex.collapse = 0;
	for (i = 0; i < 3; i++) {
		msg = add(1234567 + i, 6400, 1.0);
		msg->retransmit_max = 1;
		msg->retransmit_interval = 500;
	}
	frames_until(3);
	for (i = 0; i < 3; i++) {
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
	}
	add(1234567, 1600, 1.0);
	frames = frames_until(3);
	ok = frames == 1;
	fails += !ok;
	printf("%s  one that is due and three that wait at another speed: %d frames\n", ok ? "ok  " : "FAIL", frames);
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);

	/* the group listens in one frame only, whatever else there is to send */
	flex_tempgroup_enqueue(&flex, members, NULL, 2, FLEX_MSG_TYPE_ALPHA, "x", 1, 6400, FLEX_MOD_4FSK, -1.0, 0, -1, 0, why, sizeof(why));
	for (group = flex.msg_list; group->next; group = group->next)
		;
	for (i = 0; i < 100; i++)
		add(1234600 + i / 2, 1600, 1.0);
	frames = group->next_send_frame;
	for (i = 0; i < 300; i++) {
		for (msg = flex.msg_list; msg && msg != group; msg = msg->next)
			;
		if (!msg)
			break;
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
	}
	ok = flex.sched_last_number == (uint32_t)frames;
	fails += !ok;
	printf("%s  a group among others of another speed and polarity: %d frames late\n", ok ? "ok  " : "FAIL", (int)(flex.sched_last_number - frames));
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);
}

/* Each message leaves the queue, once */
static void check_leaves(const char *what, enum flex_msg_type type, int group, uint64_t capcode, int within)
{
	uint64_t members[2] = { 1234567, 7005031 };
	flex_msg_t *msg;
	char why[256];
	int frames, ok;

	if (group) {
		flex_tempgroup_enqueue(&flex, members, NULL, 2, type, NULL, 0, 1600, FLEX_MOD_2FSK, 1.0, 0, -1, 0, why, sizeof(why));
	} else {
		msg = flex_msg_create(&flex, capcode, type, "1", (type == FLEX_MSG_TYPE_TONE) ? 0 : 1);
		msg->sysmsg_method = 'b';
	}
	frames = frames_until(0);
	ok = frames > 0 && frames <= within && !flex.msg_list;
	fails += !ok;
	printf("%s  %s: %d frames\n", ok ? "ok  " : "FAIL", what, frames);
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);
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

	flex.num_transmissions = 1;
	check_choice();
	go_to(1);
	check_leaves("a tone message to a group", FLEX_MSG_TYPE_TONE, 1, 0, 10);
	/* nothing to send */
	fails += !flex_msg_validate(FLEX_MSG_TYPE_ALPHA, "", 0, 0) + !flex_msg_validate(FLEX_MSG_TYPE_NUMERIC, "", 0, 0) + !!flex_msg_validate(FLEX_MSG_TYPE_ALPHA, "a", 1, 0);
	printf("%s  an empty text is refused\n", (flex_msg_validate(FLEX_MSG_TYPE_ALPHA, "", 0, 0) && flex_msg_validate(FLEX_MSG_TYPE_NUMERIC, "", 0, 0)) ? "ok  " : "FAIL");

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
