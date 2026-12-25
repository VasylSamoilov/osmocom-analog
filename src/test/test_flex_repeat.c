/* FLEX network mode: a message is sent as often as it is asked for, also one that takes several frames */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <errno.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libtime/get_time.h"
#include "../libpagercharset/pager_charset.h"
#include "../flex/flex.h"
#include "../flex/frame.h"
#include "../flex/scheduler.h"
#include "../libcontrol/pages.h"

static void message_received(const page_received_t *page);
#define pages_received message_received
#include "../flex/dsp.c"
#undef pages_received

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

/* Word of phase A in the frame just made at 1600 bps: 5 bytes of C and inverted C, then blocks of 8 words, column by column */
static uint32_t frame_word(int index)
{
	const uint8_t *block = (const uint8_t *)flex.frame_buffer + 5 + index / 8 * 32;
	uint32_t word = 0;
	int bit;

	for (bit = 0; bit < 32; bit++)
		word = (word << 1) | ((block[bit] >> (7 - index % 8)) & 1);
	return word;
}

/* A system message starts in frame 0, with BIW 101 as the second word */
static void check_system(const char *what, char method, int length, int expect_biw, int expect_parts)
{
	static char text[2001];
	flex_frame_time_t ft;
	char why[256];
	int frames, first = -1, parts = 0, ok = 1;
	flex_msg_t *msg;

	go_to(100);
	memset(text, 'A', length);
	text[length] = '\0';
	ok &= flex_page_system(1, FLEX_MSG_TYPE_ALPHA, method, text, length, why, sizeof(why)) >= 0;
	for (frames = 0; flex.msg_list && frames < 300; frames++) {
		int before = 0, after = 0, biw;

		flex_scheduler_get_time(&flex, &ft);
		if (frames)
			for (msg = flex.msg_list; msg; msg = msg->next)
				before += !msg->fragment_sent;
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
		for (msg = flex.msg_list; msg; msg = msg->next)
			after += !msg->fragment_sent;
		biw = frame_word(1) == flex_create_biw_sysinfo(1, 0);
		if (frames && after < before) {
			parts++;
			if (first < 0)
				first = ft.frame;
			ok &= biw == expect_biw;
		} else
			ok &= !biw;
	}
	ok &= !flex.msg_list && first == 0 && parts == expect_parts;
	fails += !ok;
	printf("%s  %s: from frame %d, %d parts\n", ok ? "ok  " : "FAIL", what, first, parts);
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);
}

/* Messages with this first character that are still to be sent */
static int left(char c)
{
	const flex_msg_t *msg;
	int count = 0;

	for (msg = flex.msg_list; msg; msg = msg->next)
		count += (msg->data[0] == c && !msg->fragment_sent);
	return count;
}

/* An address is in a frame twice at most, priority messages included */
static void check_address_twice(void)
{
	int i, frames, most = 0;

	for (i = 0; i < 6; i++)
		flex_msg_create(&flex, 1234567, FLEX_MSG_TYPE_NUMERIC, "1", 1)->priority = i & 1;
	for (frames = 0; flex.msg_list && frames < 100; frames++) {
		int before = left('1');

		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
		if (before - left('1') > most)
			most = before - left('1');
	}
	fails += (most != 2 || frames != 3);
	printf("%s  six messages to one address: %d frames, %d in a frame at most\n", (most == 2 && frames == 3) ? "ok  " : "FAIL", frames, most);
}

/* Two long messages to one address go one after the other, in frames without a gap; meanwhile a short one a frame */
static void check_two_long(int collapse)
{
	static char text[701];
	int frames, last = -1, ok = 1, parts[2] = { 0, 0 }, i;

	flex.collapse = collapse;
	for (i = 0; i < 2; i++) {
		memset(text, 'A' + i, 700);
		flex_msg_create(&flex, 1234567, FLEX_MSG_TYPE_ALPHA, text, 700);
	}
	for (frames = 0; flex.msg_list && frames < 200; frames++) {
		int before[2], shorts, sent = -1;

		/* the first frame splits the messages */
		for (i = 0; i < 2; i++)
			before[i] = frames ? left('A' + i) : 3;
		shorts = left('1');
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
		for (i = 0; i < 2; i++) {
			if (left('A' + i) == before[i])
				continue;
			ok &= (sent < 0 && before[i] - left('A' + i) == 1);
			sent = i;
			parts[i]++;
		}
		/* under way: the next part, and one short message at most */
		if (last >= 0 && parts[last] < 3 + (sent == last))
			ok &= (sent == last && shorts - left('1') <= 1);
		if (sent >= 0) {
			last = sent;
			if (parts[sent] == 1)
				for (i = 0; i < 3; i++)
					flex_msg_create(&flex, 1234567, FLEX_MSG_TYPE_NUMERIC, "1", 1);
		}
	}
	ok &= !flex.msg_list && parts[0] == 3 && parts[1] == 3;
	fails += !ok;
	printf("%s  two long messages to one address, collapse %d: %d frames\n", ok ? "ok  " : "FAIL", collapse, frames);
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);
	flex.collapse = 0;
}

/* Without network mode, binary secure data is not sent as text */
static void check_single_secure(void)
{
	static uint8_t text[sizeof(flex.frame_buffer)];
	int encoding, ok = 0;

	flex.network_mode = 0;
	for (encoding = 0; encoding <= 1; encoding++) {
		flex.state = FLEX_STATE_MESSAGE;
		flex.idle_count = 0;
		flex_msg_create(&flex, 1234567, FLEX_MSG_TYPE_SECURE, "DEADBEEF", 8)->secure_encoding = encoding;
		ok = flex_get_next_frame(&flex) == 1 && !!memcmp(text, flex.frame_buffer, flex.frame_buffer_length);
		memcpy(text, flex.frame_buffer, sizeof(text));
		while (flex.msg_list)
			flex_msg_destroy(flex.msg_list);
	}
	flex.network_mode = 1;
	flex.state = FLEX_STATE_NET_FRAME;
	fails += !ok;
	printf("%s  binary secure data in a single frame\n", ok ? "ok  " : "FAIL");
}

/* A numeric message of one word to a long address: its vector (word 3) points to the second vector word (word 4) */
static void check_one_word(const char *what, int type)
{
	uint8_t frame[FLEX_BUFFER_SIZE];
	flex_frame_params_t params;
	flex_frame_msg_t msg[1];
	int packed = 0, error = 0, start = 0, i;
	uint32_t vector;

	flex_frame_params_default(&params);
	params.bitrate = 1600;
	params.modulation_type = FLEX_MOD_2FSK;
	memset(msg, 0, sizeof(msg));
	msg[0].capcode = 7005031;
	msg[0].msg_type = type;
	msg[0].message = "1";
	msg[0].message_length = 1;
	msg[0].speed = 1600;
	msg[0].temp_delivery_slot = -1;
	flex_encode_frame_multi(msg, 1, &params, frame, sizeof(frame), &packed, &error);
	/* sync 2 (5 bytes) and the words */
	memcpy(flex.frame_buffer, frame + 14 + 4, sizeof(frame) - 14 - 4);
	vector = frame_word(3);
	/* 4 bits of checksum, 3 bits of the type, 7 bits of the start, the lowest first */
	for (i = 0; i < 7; i++)
		start |= ((vector >> (31 - 7 - i)) & 1) << i;
	fails += (packed != 1 || error || start != 4);
	printf("%s  %s of one word to a long address: starts at word %d\n", (packed == 1 && !error && start == 4) ? "ok  " : "FAIL", what, start);
}

/* The last part of a long text with full words has no fill, so a numeric message of 2 words fits behind it in the 88 words of the frame */
static void check_full_last_part(void)
{
	uint8_t frame[FLEX_BUFFER_SIZE];
	flex_frame_params_t params;
	flex_frame_msg_t msg[2];
	int packed = 0, error = 0, start = 0, i, ok;
	uint32_t vector;
	char text[241];

	memset(text, 'x', 240);
	text[240] = '\0';
	flex_frame_params_default(&params);
	params.bitrate = 1600;
	params.modulation_type = FLEX_MOD_2FSK;
	memset(msg, 0, sizeof(msg));
	msg[0].capcode = 1234567;
	msg[0].msg_type = FLEX_FRAME_MSG_TYPE_ALPHA;
	msg[0].message = text;
	msg[0].message_length = 240;
	msg[0].fragment_index = 1;
	msg[0].total_fragments = 2;
	msg[0].speed = 1600;
	msg[0].temp_delivery_slot = -1;
	msg[1] = msg[0];
	msg[1].capcode = 1234568;
	msg[1].msg_type = FLEX_FRAME_MSG_TYPE_NUMERIC;
	msg[1].message = "123456";
	msg[1].message_length = 6;
	msg[1].fragment_index = msg[1].total_fragments = 0;
	flex_encode_frame_multi(msg, 2, &params, frame, sizeof(frame), &packed, &error);
	memcpy(flex.frame_buffer, frame + 14 + 4, sizeof(frame) - 14 - 4);
	/* word 0 is BIW1, then two addresses and two vectors */
	vector = frame_word(4);
	for (i = 0; i < 7; i++)
		start |= ((vector >> (31 - 7 - i)) & 1) << i;
	ok = (packed == 2 && !error && start == 86);
	fails += !ok;
	printf("%s  the last part of a text and 2 words behind it: %d packed, they start at word %d of 88\n", ok ? "ok  " : "FAIL", packed, start);
}

/* A group call that does not fit in the queue is refused as a whole: the members get no setup without the message */
static void check_group_refused(int room, int expect_refused)
{
	uint64_t members[2] = { 1234567, 1234568 };
	char why[256] = "";
	int rc, added = 0, ok, *count = &flex.tx_pol[FLEX_POL_NORMAL].msg_count, real_count = *count;

	*count = flex_queue_size - room;
	rc = flex_tempgroup_enqueue(&flex, members, NULL, 2, FLEX_MSG_TYPE_ALPHA, "Hello", 5, 1600, FLEX_MOD_2FSK, 1.0, 0, -1, 0, why, sizeof(why));
	while (flex.msg_list) {
		flex_msg_destroy(flex.msg_list);
		added++;
	}
	*count = real_count;
	ok = expect_refused ? (rc < 0 && added == 0) : (rc >= 0 && added == 3);
	fails += !ok;
	printf("%s  a group call of 3 messages with room for %d: %d were added\n", ok ? "ok  " : "FAIL", room, added);
}

/* The parts of a long numeric message are messages to the pager: each one in a frame of its collapse cycle */
static void check_long_numeric(void)
{
	static char digits[91];
	flex_capcode_sched_t sched;
	flex_frame_time_t ft;
	int frames, parts = 0, ok = 1;

	memset(digits, '1', 90);
	flex.collapse = 3;
	flex_scheduler_capcode_info(1234567, &sched);
	flex_msg_create(&flex, 1234567, FLEX_MSG_TYPE_NUMERIC, digits, 90);
	for (frames = 0; flex.msg_list && frames < 100; frames++) {
		int before = frames ? left('1') : 3;

		flex_scheduler_get_time(&flex, &ft);
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
		if (left('1') == before)
			continue;
		parts++;
		ok &= ft.frame % 8 == sched.assigned_frame % 8;
	}
	ok &= !flex.msg_list && parts == 3;
	fails += !ok;
	printf("%s  the parts of a long numeric message are in the frames of the pager: %d parts\n", ok ? "ok  " : "FAIL", parts);
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);
	flex.collapse = 0;
}

/* BIW1 counts up to 15 words of priority addresses: 15 priority messages and one more, of the given type, take this many frames */
static void check_priority_words(const char *what, enum flex_msg_type type, int pinned, int expected_frames)
{
	flex_msg_t *msg;
	int i, frames;

	for (i = 0; i < 15; i++)
		flex_msg_create(&flex, 1234001 + i, FLEX_MSG_TYPE_NUMERIC, "1", 1)->priority = 1;
	msg = flex_msg_create(&flex, 1234000, type, "1", type == FLEX_MSG_TYPE_TONE ? 0 : 1);
	msg->priority = 1;
	msg->pinned = pinned;
	for (frames = 0; flex.msg_list && frames < 100; frames++) {
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
	}
	fails += frames != expected_frames;
	printf("%s  15 priority messages and %s: %d frames, expected %d\n", (frames == expected_frames) ? "ok  " : "FAIL", what, frames, expected_frames);
}

/* The words of phase A of the frame in the buffer at 1600 bps, without the interleaving */
static void sent_words(uint32_t *words)
{
	const uint8_t *data = flex.frame_buffer + 5;	/* sync 2 is before the words */
	int w, bit;

	memset(words, 0, FLEX_WORDS_PER_FRAME * sizeof(*words));
	for (w = 0; w < FLEX_WORDS_PER_FRAME; w++) {
		for (bit = 0; bit < 32; bit++) {
			if (data[w / 8 * 32 + bit] & (0x80 >> (w % 8)))
				words[w] |= 0x80000000U >> bit;
		}
	}
}

/* Address words that the block information word of a subframe announces */
static int address_words(const uint32_t *subframe)
{
	uint32_t biw = reverse_bits32(subframe[0]) & 0x1fffff;

	return (int)((biw >> FLEX_BIW1_VSTART_SHIFT) & FLEX_BIW1_VSTART_MASK) - (int)((biw >> FLEX_BIW1_ASTART_SHIFT) & FLEX_BIW1_ASTART_MASK) - 1;
}

/* STD-43A Fig. 4.2.2-1: a message in two parts, sent three times with a collapse cycle of 2 frames.  Subframe 1 of a frame is
 * new, subframe 2 is subframe 1 of 2 frames before and subframe 3 that of 4 frames before. */
static void check_repeats(int times, int parts)
{
	uint32_t sent[16][FLEX_WORDS_PER_FRAME];
	int words = flex_subframe_words(times), frame, sub, bad = 0, first = -1, with_message = 0, pending_until = -1;
	char text[401];

	flex.num_transmissions = times;
	memset(flex.tx_subframes, 0, FLEX_TX_SUBFRAMES * sizeof(*flex.tx_subframes));
	memset(text, 'A', sizeof(text));
	for (frame = 0; frame < 300; frame++)
		text[frame] = 'A' + frame % 26;
	flex_msg_create(&flex, 1234567, FLEX_MSG_TYPE_ALPHA, text, (parts == 1) ? 10 : words * 3);
	for (frame = 0; frame < 16; frame++) {
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
		sent_words(sent[frame]);
		if (flex_repeats_pending(&flex))
			pending_until = frame;
		if (address_words(sent[frame]) > 0) {
			if (first < 0)
				first = frame;
			with_message++;
			bad += frame != first + 2 * (with_message - 1);
		}
		for (sub = 1; sub < times; sub++) {
			const uint32_t *copy = sent[frame] + sub * words;

			if (frame >= 2 * sub)
				bad += !!memcmp(copy, sent[frame - 2 * sub], words * sizeof(*copy));
			else
				bad += address_words(copy) != 0;
		}
	}
	bad += with_message != parts || flex.msg_list != NULL;
	bad += parts == 2 && !memcmp(sent[first], sent[first + 2], words * sizeof(sent[0][0]));
	/* the last repeat is in the frame after the last one that has something to follow */
	bad += pending_until + 1 != first + 2 * (parts - 1) + 2 * (times - 1);
	fails += !!bad;
	printf("%s  a message in %d parts sent %d times: %d faults in the subframes\n", bad ? "FAIL" : "ok  ", parts, times, bad);
	flex.num_transmissions = 1;
}

/* A re-sync burst that is requested between the copies of a message is sent after the last one */
static void check_repeats_resync(void)
{
	int frame, after = 0, copies = 0, ok;

	flex.num_transmissions = 3;
	flex_msg_create(&flex, 1234567, FLEX_MSG_TYPE_NUMERIC, "1", 1);
	for (frame = 0; frame < 4 && flex.msg_list; frame++) {
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
	}
	flex_trigger_ers(&flex);
	flex_msg_create(&flex, 1234567, FLEX_MSG_TYPE_NUMERIC, "2", 1);
	while (after < 20) {
		flex_get_next_frame(&flex);
		if (!flex.sync_buffer_length)
			break;
		sample_clock_advance(15, 8);
		after++;
	}
	/* the copies are 2 and 4 frames after the first transmission */
	copies = after / 2;
	ok = after == 4 && flex.msg_list;
	fails += !ok;
	printf("%s  re-sync burst after %d repeats\n", ok ? "ok  " : "FAIL", copies);
	while (!flex.sched_ers_done)
		flex_get_next_frame(&flex);
	for (frame = 0; frame < 8; frame++) {
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
	}
	ok = !flex.msg_list;
	fails += !ok;
	printf("%s  next message after the re-sync burst\n", ok ? "ok  " : "FAIL");
	flex.num_transmissions = 1;
}

/* POCSAG slots with a repeat interval of 32 frames */
static void check_pocsag_slots(const char *slots, int expected)
{
	int collapse = flex.collapse, ok;

	flex.collapse = 5;
	flex_scheduler_parse_pocsag_slots(&flex, slots);
	ok = flex_scheduler_pocsag_slots_repeat(&flex, flex.collapse, flex.td_collapse) == expected;
	fails += !ok;
	printf("%s  POCSAG slots %s: %s\n", ok ? "ok  " : "FAIL", slots, expected ? "accepted" : "refused");
	memset(flex.pocsag_frame_slots, 0, sizeof(flex.pocsag_frame_slots));
	flex.pocsag_mix_enabled = 0;
	flex.collapse = collapse;
}

/* With multiple transmission a pager listens once in the TD collapse cycle, whatever the cycles of the system and the pager are */
static void check_td_collapse(int times, int td_collapse, int cycle)
{
	uint64_t members[2] = { 1234567, 1234590 };
	int collapses[2] = { 2, 4 }, frames, sent_in = -1, assigned, i, rc, ok;
	flex_capcode_sched_t sched;
	flex_frame_time_t ft;
	char why[256] = "";
	flex_msg_t *msg;

	flex.collapse = 1;
	flex.num_transmissions = times;
	flex.td_collapse = td_collapse;
	flex_scheduler_capcode_info(members[0], &sched);
	assigned = sched.assigned_frame;
	/* begin in the frame after the one of the pager */
	flex_scheduler_get_time(&flex, &ft);
	while ((int)(ft.frame % cycle) != (assigned + 1) % cycle) {
		sample_clock_advance(15, 8);
		flex_scheduler_get_time(&flex, &ft);
	}
	flex_msg_create(&flex, members[0], FLEX_MSG_TYPE_NUMERIC, "1", 1);
	for (frames = 0; frames < 130 && sent_in < 0; frames++) {
		flex_scheduler_get_time(&flex, &ft);
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
		if (!flex.msg_list)
			sent_in = ft.frame;
	}
	ok = sent_in >= 0 && (sent_in + 128 - assigned) % cycle == 0;
	fails += !ok;
	printf("%s  message sent %dx, TD collapse %d: frame %d, the pager listens in %d of %d\n", ok ? "ok  " : "FAIL", times, td_collapse, sent_in, assigned % cycle, cycle);

	/* the re-sync burst is as long as a cycle of the pager: 1.875 s for a frame, 96 bits for a pattern at 1600 bps */
	flex_trigger_ers(&flex);
	ok = flex.ers_total_cycles >= cycle * 1.875 * 1600 / 96 && flex.ers_total_cycles <= cycle * 1.875 * 1600 / 96 + 1;
	fails += !ok;
	printf("%s  re-sync burst sent %dx, TD collapse %d: %d patterns\n", ok ? "ok  " : "FAIL", times, td_collapse, flex.ers_total_cycles);
	flex.ers_total_cycles = 0;
	flex.sched_ers_done = 1;
	flex.state = FLEX_STATE_NET_FRAME;

	rc = flex_tempgroup_enqueue(&flex, members, collapses, 2, FLEX_MSG_TYPE_ALPHA, "x", 1, 1600, FLEX_MOD_2FSK, 1.0, 0, -1, 0, why, sizeof(why));
	ok = rc >= 0;
	for (i = 0, msg = flex.msg_list; i < 2 && msg; i++, msg = msg->next) {
		flex_scheduler_capcode_info(members[i], &sched);
		if (times > 1 && (msg->next_send_frame + 128 - sched.assigned_frame) % cycle)
			ok = 0;
		if (times == 1 && (msg->next_send_frame + 128 - sched.assigned_frame) % (1U << collapses[i]))
			ok = 0;
	}
	fails += !ok;
	printf("%s  group setups sent %dx, TD collapse %d %s\n", ok ? "ok  " : "FAIL", times, td_collapse, why);
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);
	flex.num_transmissions = 1;
	flex.td_collapse = -1;
}

static char received[256];	/* the texts, in the order in which they were received, each with the number of the frame */
static int receive_frame;

/* What a frame in the buffers tells of the network: the number of transmissions of the frame information word and the collapse
 * value of the first block information word */
static void sent_network(const uint32_t *words, int *times, int *collapse)
{
	const uint8_t *b = flex.sync_buffer + 14;
	uint32_t fiw = reverse_bits32(((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3]) & 0x1fffff;

	*times = ((fiw >> FLEX_FIW_REPEAT_SHIFT) & 1) ? 1 + (int)((fiw >> FLEX_FIW_TRAFFIC_SHIFT) & 3) : 1;
	*collapse = (int)((reverse_bits32(words[0]) & 0x1fffff) >> FLEX_BIW1_COLLAPSE_SHIFT) & FLEX_BIW1_COLLAPSE_MASK;
}

#define CHANGE_FRAMES	1200

/* Messages that are not begun: the short ones, and the fragments of the one given during the change */
static int not_begun(void)
{
	const flex_msg_t *msg;
	int n = 0;

	for (msg = flex.msg_list; msg; msg = msg->next)
		n += msg->capcode < 1234600;
	return n;
}

/* Change the collapse value and the number of transmissions at a certain frame, with messages waiting or not (STD-43A 3.4.2).
 * Checked in the frames sent: the values of each frame, the frames without messages before the new values, every repeat of
 * the subframes before them, none after them, and the number of messages sent.  Returns the number of faults. */
static int change_network(int collapse, int times, int to_collapse, int to_times, int load, int request_at)
{
	static uint32_t sent[CHANGE_FRAMES][FLEX_WORDS_PER_FRAME];
	static int on_air_times[CHANGE_FRAMES], on_air_collapse[CHANGE_FRAMES];
	flex_network_params_t to = { .collapse = to_collapse, .num_transmissions = to_times, .td_collapse = -1, .speed = 1600 };
	int unit = times << collapse, frame, frames = 0, first_new = -1, last_old = -1, bad = 0, addresses = 0, expected = 0, sub, i, waiting;
	char text[1201], why[128];
	flex_msg_t *msg;

	flex.collapse = collapse;
	flex.num_transmissions = times;
	flex.fixed_speed = 1600;
	flex.fixed_mod_type = FLEX_MOD_2FSK;
	if (flex.tx_subframes)
		memset(flex.tx_subframes, 0, FLEX_TX_SUBFRAMES * sizeof(*flex.tx_subframes));
	flex.tx_repeat_until = 0;
	for (i = 0; i < 1200; i++)
		text[i] = 'A' + i % 26;
	if (load) {
		/* short ones, a long one in fragments and one that is sent again later */
		for (i = 0; i < 6; i++)
			flex_msg_create(&flex, 1234567 + 3 * i, FLEX_MSG_TYPE_ALPHA, text, 10);
		flex_msg_create(&flex, 1234999, FLEX_MSG_TYPE_ALPHA, text, 1200);
		msg = flex_msg_create(&flex, 1234777, FLEX_MSG_TYPE_ALPHA, text, 600);
		msg->retransmit_max = 1;
		msg->retransmit_interval = 3;
	}
	for (frame = 0; frame < CHANGE_FRAMES; frame++) {
		if (frame == request_at)
			bad += flex_scheduler_change_request(&flex, &to, why, sizeof(why)) < 0;
		/* a message given while the change is under way waits */
		if (load && frame == request_at + 1)
			flex_msg_create(&flex, 1234568, FLEX_MSG_TYPE_ALPHA, text, 400);
		if (frame > request_at && !flex.msg_list && !flex.param_change_state && !flex_repeats_pending(&flex))
			break;
		waiting = not_begun();
		flex_get_next_frame(&flex);
		/* no message begins while the change is under way */
		bad += flex.param_change_state && not_begun() < waiting;
		sample_clock_advance(15, 8);
		sent_words(sent[frame]);
		sent_network(sent[frame], &on_air_times[frame], &on_air_collapse[frame]);
		frames++;
	}
	bad += frame == CHANGE_FRAMES;

	for (frame = 0; frame < frames; frame++) {
		int now_times = on_air_times[frame], now_collapse = on_air_collapse[frame], words = flex_subframe_words(now_times);
		int is_new = (first_new >= 0);

		if (!is_new && now_times == to_times && now_collapse == to_collapse && frame >= request_at) {
			first_new = frame;
			is_new = 1;
		}
		/* the values of the frame are those before or those after, never a mix */
		bad += is_new ? (now_times != to_times || now_collapse != to_collapse) : (now_times != times || now_collapse != collapse);
		addresses += address_words(sent[frame]);
		for (sub = 1; sub < now_times; sub++) {
			const uint32_t *copy = sent[frame] + sub * words;
			int from = frame - (sub << now_collapse);

			/* a subframe is repeated from a frame with the same values only */
			if (from >= 0 && (!is_new || from >= first_new))
				bad += !!memcmp(copy, sent[from], words * sizeof(*copy));
			else if (from >= 0 || frame >= request_at)
				bad += address_words(copy) != 0;
			if (!is_new && address_words(copy) > 0)
				last_old = frame;
		}
		if (!is_new && address_words(sent[frame]) > 0)
			last_old = frame;
	}
	/* one repeat unit without messages after the last frame that has some, or after the request */
	if (last_old < request_at - 1)
		last_old = request_at - 1;
	bad += first_new != last_old + 1 + unit;
	/* With subframes of the same size before and after, the number of fragments is known: 6 short messages, and the long ones
	 * of 1200, 600 (sent twice) and 400 characters.  A fragment has a header word and 3 characters a word, the first one a
	 * signature too. */
	if (load && times == to_times) {
		int w = flex_subframe_words(times) - 3, each = 3 * (w - 1);

		expected = 6 + (1200 + each) / each + 2 * ((600 + each) / each) + (400 + each) / each;
		bad += addresses != expected;
	}
	bad += flex.msg_list != NULL;
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);
	if (bad)
		printf("      collapse %d %dx -> collapse %d %dx, %s, request at frame %d: %d faults, new values from frame %d, %d frames, "
		       "%d address words\n", collapse, times, to_collapse, to_times, load ? "messages" : "no messages", request_at, bad,
		       first_new, frames, addresses);
	return bad;
}

static void check_network_change(void)
{
	static const int cases[][4] = {
		{ 0, 1, 3, 1 }, { 3, 1, 0, 1 }, { 2, 1, 2, 2 }, { 1, 2, 1, 1 }, { 1, 1, 2, 3 }, { 2, 3, 1, 1 }, { 1, 1, 1, 4 },
		{ 1, 4, 3, 1 }, { 1, 2, 2, 4 }, { 2, 4, 1, 2 }, { 7, 1, 0, 1 }, { 0, 1, 7, 1 }, { 4, 1, 5, 1 }, { 5, 1, 6, 2 },
		{ 6, 2, 4, 1 },
	};
	flex_network_params_t now, to;
	char why[128];
	int bad, i, at, load, rc, ok;
	flex_msg_t *msg;

	for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); i++) {
		bad = 0;
		for (load = 0; load < 2; load++) {
			for (at = 0; at < 14; at++)
				bad += change_network(cases[i][0], cases[i][1], cases[i][2], cases[i][3], load, at);
		}
		fails += !!bad;
		printf("%s  network change, collapse %d %dx -> collapse %d %dx, at 14 frames, with and without messages: %d faults\n",
		       bad ? "FAIL" : "ok  ", cases[i][0], cases[i][1], cases[i][2], cases[i][3], bad);
	}
	/* over the end of the hour */
	go_to(1915);
	bad = change_network(1, 2, 3, 1, 1, 2);
	go_to(1917);
	bad += change_network(3, 1, 1, 3, 1, 1);
	fails += !!bad;
	printf("%s  network change over the end of the hour: %d faults\n", bad ? "FAIL" : "ok  ", bad);

	/* what is refused, and that nothing changes then */
	flex.collapse = 2;
	flex.num_transmissions = 1;
	flex.fixed_speed = -1;
	flex_scheduler_network_params(&flex, &now);
	ok = flex_scheduler_change_request(&flex, &now, why, sizeof(why)) == -EINVAL;
	to = now;
	to.num_transmissions = 2;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == -EINVAL;	/* needs one speed */
	to.speed = 1600;
	to.collapse = 0;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == -EINVAL;	/* needs a collapse cycle */
	to.collapse = 5;
	to.td_collapse = 5;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == -EINVAL;
	to.td_collapse = 4;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == -EINVAL;
	to.td_collapse = -1;
	to.num_transmissions = 5;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == -EINVAL;
	to.num_transmissions = 1;
	to.collapse = 8;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == -EINVAL;
	to.collapse = 3;
	to.speed = 2400;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == -EINVAL;
	to.speed = 1600;
	flex_scheduler_parse_pocsag_slots(&flex, "4-7,64-71");
	to.num_transmissions = 2;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == -EINVAL;	/* POCSAG frames do not repeat */
	memset(flex.pocsag_frame_slots, 0, sizeof(flex.pocsag_frame_slots));
	flex.pocsag_mix_enabled = 0;
	flex.network_mode = 0;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == -ENOTSUP;
	flex.network_mode = 1;
	ok &= flex.param_change_state == FLEX_CHANGE_NONE && flex.collapse == 2 && flex.num_transmissions == 1 && flex.fixed_speed == -1;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == 0;
	to.collapse = 4;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == -EBUSY;	/* one at a time */
	{
		uint64_t members[2] = { 1234567, 1234569 };

		rc = flex_tempgroup_enqueue(&flex, members, NULL, 2, FLEX_MSG_TYPE_ALPHA, "x", 1, 1600, FLEX_MOD_2FSK, 1.0, 0, -1, 0, why, sizeof(why));
		ok &= rc == -EBUSY && !flex.msg_list;
	}
	/* messages of another speed and polarity get those of the network with multiple transmission */
	msg = add(1234567, 6400, -1.0);
	for (i = 0; i < 40 && flex.param_change_state; i++) {
		ok &= msg->speed == 6400;
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
	}
	ok &= i == 4 + 1 && flex.collapse == 3 && flex.num_transmissions == 2 && flex.fixed_speed == 1600 && flex.fixed_polarity == 1.0;
	ok &= flex.msg_list == msg && msg->speed == 1600 && msg->polarity == 1.0 && flex.tx_pol[0].msg_count == 1 && !flex.tx_pol[1].msg_count;
	for (i = 0; i < 40 && (flex.msg_list || flex_repeats_pending(&flex)); i++) {
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
	}
	ok &= !flex.msg_list;
	/* back to one transmission and any speed: the polarity is free again */
	flex_scheduler_network_params(&flex, &to);
	to.num_transmissions = 1;
	to.speed = -1;
	ok &= flex_scheduler_change_request(&flex, &to, why, sizeof(why)) == 0;
	for (i = 0; i < 40 && flex.param_change_state; i++) {
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
	}
	ok &= i == 16 + 1 && flex.fixed_speed == -1 && flex.fixed_polarity == 0.0 && flex.num_transmissions == 1;
	fails += !ok;
	printf("%s  network change: requests that are refused, one at a time, speed and polarity of waiting messages\n", ok ? "ok  " : "FAIL");
	flex.collapse = 0;
}

static void message_received(const page_received_t *page)
{
	size_t len = strlen(received);

	snprintf(received + len, sizeof(received) - len, "%d:%s ", receive_frame, page->text ? page->text : "");
}

/* The words of a subframe with a text, as the receiver has them after the error correction */
static void make_subframe(const char *text, int number, uint32_t *words)
{
	static uint8_t buffer[FLEX_BUFFER_SIZE];
	uint32_t subframe[FLEX_SUBFRAME_WORDS_2X] = { 0 };
	flex_frame_params_t params;
	flex_frame_msg_t frame_msg;
	int packed, error, w;

	flex_frame_params_default(&params);
	params.collapse = 1;
	params.num_transmissions = 3;
	params.single_phase = 1;
	params.first_subframe = subframe;
	memset(&frame_msg, 0, sizeof(frame_msg));
	frame_msg.capcode = 1234567;
	frame_msg.msg_type = FLEX_FRAME_MSG_TYPE_ALPHA;
	frame_msg.message = text;
	frame_msg.message_length = strlen(text);
	frame_msg.temp_delivery_slot = -1;
	frame_msg.phase = -1;
	frame_msg.sequence_num = number;
	flex_encode_frame_multi(&frame_msg, 1, &params, buffer, sizeof(buffer), &packed, &error);
	for (w = 0; w < FLEX_SUBFRAME_WORDS_3X; w++)
		words[w] = reverse_bits32(subframe[w]) & 0x1fffff;
}

static void receive_reset(void)
{
	free(flex.rx.subframes);
	flex.rx.subframes = NULL;
	flex.rx.polarity = FLEX_POL_NORMAL;
	flex.rx.fiw_td_collapse = -1;
	flex.rx.sync_baud = 1600;
	flex.rx.sync_levels = 2;
	memset(flex.rx.msg_history, 0, sizeof(flex.rx.msg_history));
	memset(flex.rx.msg_sequence, 0, sizeof(flex.rx.msg_sequence));
}

/* Receive the texts "first" and "second", sent three times with a collapse cycle of 2 frames: the first one in the frames 10, 12
 * and 14, the second one in 12, 14 and 16 (STD-43A Fig. 4.2.2-1).  lost: words of the first text that are not received, a bit
 * for each word and one number for each transmission.  lost_frame: a frame that is not received. */
static void check_receive(const char *what, uint32_t lost1, uint32_t lost2, uint32_t lost3, int lost_frame, const char *expected)
{
	const uint32_t lost[3] = { lost1, lost2, lost3 };
	uint32_t text[2][FLEX_SUBFRAME_WORDS_3X];
	flex_phase_data_t ph;
	int sub, sent, w, ok;

	make_subframe("first", 1, text[0]);
	make_subframe("second", 2, text[1]);
	received[0] = '\0';
	flex.rx.fiw_num_transmissions = 3;
	for (receive_frame = 10; receive_frame <= 24; receive_frame += 2) {
		if (receive_frame == lost_frame)
			continue;
		memset(&ph, 0, sizeof(ph));
		for (sub = 0; sub < 3; sub++) {
			sent = (receive_frame - 10) / 2 - sub;
			for (w = 0; w < FLEX_SUBFRAME_WORDS_3X; w++) {
				/* the others are empty: addresses and vectors begin at word 1 */
				uint32_t empty = (w == 0) ? reverse_bits32(flex_create_biw1(0, 0, 1, 0, 1)) & 0x1fffff : 0;
				int bad = sent == 0 && ((lost[sub] >> w) & 1);

				ph.words[sub * FLEX_SUBFRAME_WORDS_3X + w] = bad ? 0x12345 : (sent == 0 || sent == 1) ? text[sent][w] : empty;
				ph.status[sub * FLEX_SUBFRAME_WORDS_3X + w] = bad ? FLEX_WORD_UNCORRECTABLE : FLEX_WORD_CLEAN;
			}
		}
		flex.rx.fiw_cycle = 0;
		flex.rx.fiw_frame = receive_frame;
		flex_rx_next_frame(&flex);
		flex_rx_decode_subframes(&flex, &ph, 'A');
	}
	ok = !strcmp(received, expected);
	fails += !ok;
	printf("%s  receive, %s: %s\n", ok ? "ok  " : "FAIL", what, received);
	receive_reset();
}

/* Receive a frame with a text in the first of three subframes.  lost: words that are not received. */
static void receive_frame_with(int frame, int polarity, const char *text, uint32_t lost)
{
	uint32_t words[FLEX_SUBFRAME_WORDS_3X];
	flex_phase_data_t ph;
	int w;

	make_subframe(text, 1, words);
	memset(&ph, 0, sizeof(ph));
	for (w = 0; w < FLEX_SUBFRAME_WORDS_3X; w++) {
		ph.words[w] = words[w];
		ph.status[w] = ((lost >> w) & 1) ? FLEX_WORD_UNCORRECTABLE : FLEX_WORD_CLEAN;
	}
	for (w = FLEX_SUBFRAME_WORDS_3X; w < FLEX_WORDS_PER_FRAME; w++)
		ph.status[w] = FLEX_WORD_UNCORRECTABLE;
	receive_frame = frame;
	flex.rx.fiw_num_transmissions = 3;
	flex.rx.polarity = polarity;
	flex.rx.fiw_cycle = frame / 128;
	flex.rx.fiw_frame = frame % 128;
	flex_rx_next_frame(&flex);
	flex_rx_decode_subframes(&flex, &ph, 'A');
}

static void check_receive_change(void)
{
	int ok;

	receive_reset();
	/* a damaged text waits for its repeats, but the network goes on with the other polarity */
	received[0] = '\0';
	receive_frame_with(10, FLEX_POL_NORMAL, "first", 0x10);
	for (receive_frame = 11; receive_frame < 18; receive_frame++)
		receive_frame_with(receive_frame, FLEX_POL_INVERTED, "", 0x1);
	ok = !strcmp(received, "15:??rst ");
	fails += !ok;
	printf("%s  receive, then another polarity: %s\n", ok ? "ok  " : "FAIL", received);
	receive_reset();

	/* one frame has a wrong number: the text still waits, and is complete with the repeat */
	received[0] = '\0';
	receive_frame_with(9, FLEX_POL_NORMAL, "", 0x1);
	receive_frame_with(10, FLEX_POL_NORMAL, "first", 0x10);
	receive_frame_with(700, FLEX_POL_NORMAL, "", 0x1);
	ok = !received[0] && flex.rx.subframes[10].used && !flex.rx.subframes[10].decoded;
	fails += !ok;
	printf("%s  receive, then a wrong frame number: %s\n", ok ? "ok  " : "FAIL", ok ? "waits" : received);

	/* the end of the reception */
	flex_rx_release_all_subframes(&flex, -FLEX_RX_SUBFRAMES);
	ok = !strcmp(received, "700:??rst ");
	fails += !ok;
	printf("%s  receive, then the end: %s\n", ok ? "ok  " : "FAIL", received);
	receive_reset();
}

/* Receive a frame information word with bit errors: how many transmissions the frame is decoded with */
static void check_receive_fiw(const char *what, int repeat, uint32_t traffic, uint32_t errors, int expected)
{
	int ok;

	ok = flex_rx_decode_fiw(&flex, reverse_bits32(flex_create_fiw(3, 10, 0, repeat, traffic)) ^ errors) == 0 &&
	     flex.rx.fiw_num_transmissions == expected;
	fails += !ok;
	printf("%s  receive, %s: %dx\n", ok ? "ok  " : "FAIL", what, flex.rx.fiw_num_transmissions);
}

int main(void)
{
	int times;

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

	for (times = 2; times <= 4; times++) {
		check_repeats(times, 1);
		check_repeats(times, 2);
	}
	check_receive_fiw("3x with a bit error, not known before", 1, 2, 0x20, 1);
	check_receive_fiw("3x without errors", 1, 2, 0, 3);
	check_receive_fiw("3x with a bit error, known", 1, 2, 0x20, 3);
	check_receive_fiw("4x with a bit error, 3x known", 1, 3, 0x20, 1);
	check_receive_fiw("3x of a TD collapse cycle without errors", 1, 14, 0, 3);
	check_receive_fiw("3x with a bit error, known beside the TD collapse cycle", 1, 2, 0x20, 3);
	check_receive_fiw("3x of the TD collapse cycle with a bit error, known", 1, 14, 0x20, 3);
	check_receive_fiw("3x of another TD collapse cycle with a bit error", 1, 6, 0x20, 1);
	check_receive_fiw("2x without errors", 1, 1, 0, 2);
	check_receive_fiw("3x with a bit error, now 2x known", 1, 2, 0x20, 1);
	check_receive_fiw("1x without errors", 0, 0, 0, 1);
	check_receive_fiw("3x with a bit error, 1x known", 1, 2, 0x20, 1);
	check_receive_change();
	check_repeats_resync();
	check_network_change();
	check_td_collapse(2, 5, 32);
	check_td_collapse(2, -1, 2);
	check_td_collapse(1, 5, 2);
	check_pocsag_slots("4-7,64-71", 0);
	check_pocsag_slots("4-31,36-63,68-95,100-127", 1);
	check_receive("all without errors", 0, 0, 0, 0, "10:first 12:second ");
	check_receive("other words lost in each copy", 0x18, 0x21, 0, 0, "12:first 12:second ");
	check_receive("the first copy without its first word", 0x1, 0, 0, 0, "12:first 12:second ");
	check_receive("the first frame lost", 0, 0, 0, 10, "12:first 12:second ");
	check_receive("a word lost, then the next frame", 0x10, 0, 0, 12, "14:first 14:second ");
	check_receive("a word lost, then the last copy", 0x10, 0x10, 0, 14, "16:??rst 16:second ");
	flex.num_transmissions = 1;
	check_choice();
	check_address_twice();
	check_priority_words("one more", FLEX_MSG_TYPE_NUMERIC, 0, 2);
	check_priority_words("one for a certain frame", FLEX_MSG_TYPE_NUMERIC, 1, 2);
	check_priority_words("a tone-only one", FLEX_MSG_TYPE_TONE, 0, 1);
	check_full_last_part();
	check_group_refused(2, 1);
	check_group_refused(3, 0);
	flex_queue_size = FLEX_MSG_QUEUE_LOWEST;
	check_group_refused(2, 1);
	check_group_refused(3, 0);
	flex_queue_size = FLEX_MSG_QUEUE_DEFAULT;
	check_two_long(0);
	check_two_long(3);
	check_long_numeric();
	go_to(1);
	check_leaves("a tone message to a group", FLEX_MSG_TYPE_TONE, 1, 0, 10);
	check_system("a system message by block information and address", 'b', 20, 1, 1);
	check_system("a system message by block information", 'a', 20, 1, 1);
	check_system("a system message by address", 'c', 20, 0, 1);
	check_system("a long system message", 'b', 700, 1, 3);
	check_single_secure();
	check_one_word("a numeric message", FLEX_FRAME_MSG_TYPE_NUMERIC);
	check_one_word("a special numeric message", FLEX_FRAME_MSG_TYPE_SPECIAL_NUM);
	check_one_word("a numbered numeric message", FLEX_FRAME_MSG_TYPE_NUMBERED_NUM);
	/* nothing to send */
	fails += !flex_msg_validate(FLEX_MSG_TYPE_ALPHA, "", 0, 0) + !flex_msg_validate(FLEX_MSG_TYPE_NUMERIC, "", 0, 0) + !!flex_msg_validate(FLEX_MSG_TYPE_ALPHA, "a", 1, 0);
	printf("%s  an empty text is refused\n", (flex_msg_validate(FLEX_MSG_TYPE_ALPHA, "", 0, 0) && flex_msg_validate(FLEX_MSG_TYPE_NUMERIC, "", 0, 0)) ? "ok  " : "FAIL");

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
