/* FLEX protocol frame scheduler
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * Wall-clock timing, capcode-to-frame/phase mapping, and ERS duration
 * computation per ARIB STD-43A.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <errno.h>
#include <inttypes.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libtime/get_time.h"
#include "scheduler.h"
#include "flex.h"
#include "frame.h"
#include "n_counter.h"
#include "biw_carousel.h"
#include "../libcontrol/pages.h"

/* Initialize scheduler state.
 * Called once at flex_create time. */
int flex_scheduler_init(struct flex *flex)
{
	int pol, ph;

	flex->sched_fallback_cycle = 0;
	flex->sched_fallback_frame = 0;
	flex->sched_ers_done = 0;
	flex->sched_last_cycle = 0;
	flex->sched_last_frame = 0;
	flex->sched_last_number = 0;
	flex->last_tx_polarity = FLEX_POL_NORMAL;

	/* Initialize per-polarity TX state */
	for (pol = 0; pol < FLEX_TX_POLARITIES; pol++) {
		flex->tx_pol[pol].msg_list = NULL;
		flex->tx_pol[pol].msg_count = 0;
		flex->tx_pol[pol].frag_retrieval_seq = 0;
		flex->tx_pol[pol].last_abs_frame = 0;
		memset(flex->tx_pol[pol].tx_temp, 0,
		       sizeof(flex->tx_pol[pol].tx_temp));

		/* N_Counter hash table */
		if (flex_n_counter_init(&flex->tx_pol[pol]) < 0)
			return -1;

		/* BIW carousel per phase */
		for (ph = 0; ph < FLEX_MAX_PHASES; ph++)
			flex_biw_carousel_init(&flex->tx_pol[pol].biw_carousel[ph]);
	}

	return 0;
}

/* Compute current cycle/frame from wall clock.
 *
 * FLEX time-division structure (ARIB STD-43A Section 3.2.1):
 *   - 15 cycles per hour, each 4 minutes (240 seconds)
 *   - 128 frames per cycle, each 1.875 seconds
 *
 * cycle = (minute_of_hour % 60) / 4, range 0-14
 * frame = floor(seconds_in_cycle / 1.875), range 0-127
 *
 * Returns 0 on success, -1 if clock unavailable (uses fallback). */
int flex_scheduler_get_time(struct flex *flex, flex_frame_time_t *ft)
{
	struct timespec ts;
	struct tm tm;
	int sec_in_cycle;
	double total_sec;

	(void)flex;

	/* the wall clock, or the sample clock when reading/writing files only */
	get_realtime(&ts);

	gmtime_r(&ts.tv_sec, &tm);

	/* cycle = (minute_of_hour % 60) / 4, range 0-14 */
	ft->cycle = (tm.tm_min % 60) / 4;

	/* seconds within the 4-minute cycle */
	sec_in_cycle = (tm.tm_min % 4) * 60 + tm.tm_sec;
	total_sec = sec_in_cycle + ts.tv_nsec / 1e9;

	/* frame = floor(total_sec / 1.875), range 0-127 */
	ft->frame = (uint32_t)(total_sec / 1.875);
	if (ft->frame > 127)
		ft->frame = 127;

	/* 1920 frames an hour */
	ft->number = (uint32_t)(ts.tv_sec / 3600) * 1920 + ft->cycle * 128 + ft->frame;

	ft->frame_offset = (total_sec - ft->frame * 1.875) / 1.875;
	return 0;
}

/* Compute assigned frame and phase for a capcode.
 * Per ARIB STD-43A Appendix A Section 3:
 *   assigned_frame = (capcode / 16) mod 128
 *   assigned_phase = (capcode / 4) mod 4
 *
 * The phase assignment determines which data channel (A/B/C/D) a pager
 * listens on.  Pagers only decode their assigned phase to save battery.
 * Phase mapping for each mode:
 *   1600/2FSK (A1): 1 phase  — all capcodes on phase A
 *   3200/2FSK (A2): 2 phases — phase 0→A, phase 1→C  (mod 2)
 *   3200/4FSK (A3): 2 phases — phase 0→A, phase 1→C  (mod 2)
 *   6400/4FSK (A4): 4 phases — phase 0→A, 1→B, 2→C, 3→D
 *
 * Examples:
 *   capcode 1000: (1000/4) mod 4 = 250 mod 4 = 2 → phase C
 *   capcode 1001: (1001/4) mod 4 = 250 mod 4 = 2 → phase C
 *   capcode 1004: (1004/4) mod 4 = 251 mod 4 = 3 → phase D
 *   capcode 1008: (1008/4) mod 4 = 252 mod 4 = 0 → phase A */
void flex_scheduler_capcode_info(uint64_t capcode, flex_capcode_sched_t *info)
{
	info->assigned_frame = (uint32_t)((capcode / 16) % 128);
	info->assigned_phase = (uint32_t)((capcode / 4) % 4);
}

/* Find the next valid frame number for a capcode given collapse value m.
 *
 * With m=0, any frame is valid — return current_frame.
 * With m>0, find next frame where:
 *   frame_number mod 2^m == assigned_frame mod 2^m */
uint32_t flex_scheduler_next_frame(uint32_t current_frame,
				   uint32_t assigned_frame,
				   int collapse)
{
	uint32_t period, target, remainder;

	if (collapse <= 0)
		return current_frame;

	period = 1U << collapse;		/* 2^m */
	target = assigned_frame % period;
	remainder = current_frame % period;

	if (remainder <= target)
		return current_frame + (target - remainder);
	else
		return current_frame + (period - remainder + target);
}

/* Compute ERS cycle count for a given collapse value and baud rate.
 *
 * Minimum ERS duration = 2^m frame periods, each 1.875 sec.
 * Each ERS cycle = 96 bits (BS + Ar + BS_inv + Ar_inv = 4 × 24 bits).
 * Minimum 35 cycles (the current default, ~2.1 sec at 1600 baud). */
int flex_scheduler_ers_cycles(int collapse, int bitrate)
{
	double min_duration;
	int cycles;

	min_duration = (1 << collapse) * 1.875;
	cycles = (int)ceil(min_duration * bitrate / 96.0);

	if (cycles < FLEX_ERS_CYCLES)
		cycles = FLEX_ERS_CYCLES;

	return cycles;
}

/* A message to one of the Operator Messaging Addresses: all pagers look for it from frame 0 on, whatever their own frame */
int flex_scheduler_is_system(const flex_msg_t *msg)
{
	return msg->temp_delivery_slot < 0 && flex_capcode_special_type(msg->capcode) == FLEX_ADDR_OPER_MSG;
}

/* First frame of a system message: frame 0 of the next cycle, or the first one after it with room (STD-43A 3.9.2).
 * After the first cycle of an hour a message without a delay is sent at once.
 * A System Event Notification is sent in any frame (STD-43A 3.8.2.4). */
void flex_scheduler_system_frame(flex_msg_t *msg)
{
	uint32_t lsb = (uint32_t)(msg->capcode + FLEX_SHORT_ADDR_OFFSET) & FLEX_OPER_MSG_LSB_MASK;
	flex_frame_time_t ft;
	uint32_t first;

	if (!msg->flex->network_mode || !flex_scheduler_is_system(msg) || lsb == FLEX_OPER_MSG_SYS_EVENT)
		return;
	flex_scheduler_get_time(msg->flex, &ft);
	if (!msg->next_send_frame && ft.cycle)
		return;
	first = (msg->next_send_frame > ft.number + 1) ? msg->next_send_frame : ft.number + 1;
	msg->next_send_frame = (first + 127) / 128 * 128;
}

/* Whether a message is a fragment after the first one, for which the pager stays awake.  The parts of a long numeric message
 * are messages of their own to the pager. */
int flex_scheduler_is_continuation(const flex_msg_t *msg)
{
	return msg->total_fragments > 1 && msg->fragment_index > 0 && msg->msg_type != FLEX_MSG_TYPE_NUMERIC;
}

/* Select baud rate for the next frame based on queued messages.
 *
 * Walks the message list and counts messages per (speed, modulation_type) group.
 * A3 messages (speed=3200, mod=4FSK) are counted separately from A2 (speed=3200, mod=2FSK).
 * Returns the speed with the most pending messages, and sets *modulation_type_out.
 * Defaults to 1600/2FSK if the queue is empty.
 * On a tie, prefers higher speed (more throughput). */
enum flex_fit flex_scheduler_fit(const flex_msg_t *msg, const flex_frame_time_t *ft)
{
	const flex_t *flex = msg->flex;
	const flex_msg_t *m;
	flex_capcode_sched_t sched;
	uint32_t late;

	if (msg->next_send_frame > ft->number || flex_scheduler_change_holds(msg))
		return FLEX_FIT_NONE;
	if (msg->pinned || msg->temp_delivery_slot >= 0)
		return FLEX_FIT_FRAME;
	if (msg->total_fragments > 1) {
		if (msg->fragment_sent)
			return FLEX_FIT_NONE;
		for (m = flex->msg_list; m; m = m->next) {
			if (m->total_fragments == msg->total_fragments && m->retrieval_num == msg->retrieval_num &&
			    m->capcode == msg->capcode && (m->polarity < 0) == (msg->polarity < 0) &&
			    m->fragment_index == msg->fragment_index - 1 && !m->fragment_sent)
				return FLEX_FIT_NONE;
		}
	}
	if (flex->collapse > 0 && !flex_scheduler_is_system(msg)) {
		flex_scheduler_capcode_info(msg->capcode, &sched);
		/* frames since the one of the pager; it stays for all fragments of a message */
		late = (ft->frame - sched.assigned_frame) % (1U << flex_scheduler_pager_collapse(flex));
		if (late && (!flex_scheduler_is_continuation(msg) || flex->num_transmissions > 1))
			return FLEX_FIT_NONE;
	}
	return (msg->fragment_index > 0) ? FLEX_FIT_NEXT : FLEX_FIT_FREE;
}

int flex_scheduler_select_speed(struct flex *flex, const flex_frame_time_t *ft, int *modulation_type_out)
{
	flex_msg_t *m;
	enum flex_fit best = FLEX_FIT_NONE;
	int c1600 = 0, c3200_2fsk = 0, c3200_4fsk = 0, c6400 = 0;
	int default_speed = 1600;
	int default_mod = FLEX_MOD_2FSK;

	/* When --speed is set, use it as the default for idle frames too */
	if (flex->fixed_speed > 0) {
		default_speed = flex->fixed_speed;
		default_mod = flex->fixed_mod_type;
	}

	for (m = flex->msg_list; m; m = m->next) {
		if (((m->polarity < 0) ? FLEX_POL_INVERTED : FLEX_POL_NORMAL) == flex->last_tx_polarity && flex_scheduler_fit(m, ft) > best)
			best = flex_scheduler_fit(m, ft);
	}
	for (m = flex->msg_list; m; m = m->next) {
		if (best && (((m->polarity < 0) ? FLEX_POL_INVERTED : FLEX_POL_NORMAL) != flex->last_tx_polarity || flex_scheduler_fit(m, ft) != best))
			continue;
		switch (m->speed) {
		case 3200:
			if (m->modulation_type == FLEX_MOD_4FSK)
				c3200_4fsk++;
			else
				c3200_2fsk++;
			break;
		case 6400: c6400++; break;
		default:   c1600++; break;
		}
	}

	LOGP(DFLEX, LOGL_DEBUG,
	     "Speed grouping: 1600=%d 3200/2fsk=%d 3200/4fsk=%d 6400=%d msgs\n",
	     c1600, c3200_2fsk, c3200_4fsk, c6400);

	if (c6400 > 0 && c6400 >= c3200_2fsk && c6400 >= c3200_4fsk && c6400 >= c1600) {
		*modulation_type_out = FLEX_MOD_4FSK;
		return 6400;
	}
	if (c3200_4fsk > 0 && c3200_4fsk >= c3200_2fsk && c3200_4fsk >= c1600) {
		*modulation_type_out = FLEX_MOD_4FSK;
		return 3200;
	}
	if (c3200_2fsk > 0 && c3200_2fsk >= c1600) {
		*modulation_type_out = FLEX_MOD_2FSK;
		return 3200;
	}
	*modulation_type_out = default_mod;
	return default_speed;
}

/* Parse --pocsag-mix frame slot specification.
 * Format: comma-separated frame numbers or ranges.
 * Examples: "0,1,2", "0-7", "0-7,64-71,120"
 * Sets pocsag_frame_slots[N]=1 for each designated frame and
 * pocsag_mix_enabled=1 if any slots were set.
 * Returns 0 on success, -1 on parse error. */
int flex_scheduler_parse_pocsag_slots(struct flex *flex, const char *spec)
{
	char buf[512];
	char *token, *saveptr, *dash;
	unsigned long start, end, i;
	int count = 0;

	if (!spec || !spec[0])
		return -1;

	memset(flex->pocsag_frame_slots, 0, sizeof(flex->pocsag_frame_slots));
	flex->pocsag_mix_enabled = 0;

	/* Work on a copy since strtok_r modifies the string */
	strncpy(buf, spec, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';

	for (token = strtok_r(buf, ",", &saveptr);
	     token;
	     token = strtok_r(NULL, ",", &saveptr)) {
		/* Skip leading whitespace */
		while (*token == ' ' || *token == '\t')
			token++;

		dash = strchr(token, '-');
		if (dash) {
			/* Range: "start-end" */
			*dash = '\0';
			start = strtoul(token, NULL, 10);
			end = strtoul(dash + 1, NULL, 10);
			if (start > 127 || end > 127 || start > end) {
				LOGP(DFLEX, LOGL_ERROR,
				     "POCSAG mix: invalid range %lu-%lu (must be 0-127).\n",
				     start, end);
				return -1;
			}
			for (i = start; i <= end; i++) {
				flex->pocsag_frame_slots[i] = 1;
				count++;
			}
		} else {
			/* Single frame number */
			start = strtoul(token, NULL, 10);
			if (start > 127) {
				LOGP(DFLEX, LOGL_ERROR,
				     "POCSAG mix: invalid frame %lu (must be 0-127).\n",
				     start);
				return -1;
			}
			flex->pocsag_frame_slots[start] = 1;
			count++;
		}
	}

	if (count > 0) {
		/* Validate: frames 0-3 must not be POCSAG slots (Req 8.7).
		 * These frames are reserved for SSID2 and mandatory BIW words. */
		for (i = 0; i <= 3; i++) {
			if (flex->pocsag_frame_slots[i]) {
				LOGP(DFLEX, LOGL_ERROR,
				     "POCSAG mix: frame %lu is reserved for FLEX (frames 0-3 protected).\n", i);
				memset(flex->pocsag_frame_slots, 0, sizeof(flex->pocsag_frame_slots));
				return -1;
			}
		}
		flex->pocsag_mix_enabled = 1;
		LOGP(DFLEX, LOGL_INFO,
		     "POCSAG mix: %d frame slot(s) designated for POCSAG.\n", count);
	}

	return 0;
}

/* Check if a frame number is designated as a POCSAG slot.
 * Returns 1 if POCSAG, 0 if FLEX. */
int flex_scheduler_is_pocsag_slot(struct flex *flex, uint32_t frame)
{
	if (!flex->pocsag_mix_enabled || frame > 127)
		return 0;
	return flex->pocsag_frame_slots[frame];
}

/* Compute repeat interval for multiple transmission (Spec Section 3.4.2).
 *
 * The repeat interval is the number of frames between successive
 * transmissions of the same subframe content.  It equals 2^m where
 * m is the effective collapse value:
 *   - td_collapse (5/6/7) if set (takes priority per spec)
 *   - system collapse otherwise
 *
 * Example: collapse=3, td_collapse=-1 → interval = 2^3 = 8 frames. */
uint32_t flex_scheduler_repeat_interval(int collapse, int td_collapse)
{
	int m = (td_collapse >= 0) ? td_collapse : collapse;
	if (m < 0) m = 0;
	if (m > 7) m = 7;
	return 1U << m;
}

int flex_scheduler_pager_collapse(const struct flex *flex)
{
	return (flex->num_transmissions > 1 && flex->td_collapse >= 0) ? flex->td_collapse : flex->collapse;
}

/* Whether each POCSAG slot is also one a repeat interval later, so that no frame with repeats is left out (STD-43A 7.1.2) */
int flex_scheduler_pocsag_slots_repeat(const struct flex *flex, int collapse, int td_collapse)
{
	int interval = flex_scheduler_repeat_interval(collapse, td_collapse), i;

	for (i = 0; i < 128; i++) {
		if (flex->pocsag_frame_slots[i] != flex->pocsag_frame_slots[(i + interval) % 128])
			return 0;
	}
	return 1;
}

/* Frames of one repeat unit: the number of transmissions times the repeat interval (STD-43A Fig. 3.4.2-3), with a single
 * transmission one collapse cycle */
uint32_t flex_scheduler_repeat_unit(const struct flex *flex)
{
	return (uint32_t)flex->num_transmissions << flex_scheduler_pager_collapse(flex);
}

void flex_scheduler_network_params(const struct flex *flex, flex_network_params_t *params)
{
	params->collapse = flex->collapse;
	params->num_transmissions = flex->num_transmissions;
	params->td_collapse = flex->td_collapse;
	params->speed = (flex->fixed_speed > 0) ? flex->fixed_speed : -1;
	params->mod_type = (flex->fixed_speed > 0) ? flex->fixed_mod_type : FLEX_MOD_2FSK;
}

int flex_scheduler_check_network(const struct flex *flex, const flex_network_params_t *params, char *why, size_t len)
{
	if (params->collapse < 0 || params->collapse > 7)
		snprintf(why, len, "the collapse value must be 0 to 7");
	else if (params->num_transmissions < 1 || params->num_transmissions > 4)
		snprintf(why, len, "the number of transmissions must be 1 to 4");
	else if (params->td_collapse != -1 && (params->td_collapse < 5 || params->td_collapse > 7))
		snprintf(why, len, "the TD collapse value must be 5, 6 or 7");
	/* STD-43A 3.1.3 */
	else if (params->td_collapse >= 0 && params->td_collapse <= params->collapse)
		snprintf(why, len, "the TD collapse value (%d) must be greater than the collapse value (%d)", params->td_collapse,
			 params->collapse);
	/* STD-43A 3.7.1 */
	else if (params->num_transmissions > 1 && params->collapse == 0)
		snprintf(why, len, "multiple transmission needs a collapse value of 1 or more");
	else if (params->num_transmissions > 1 && params->speed < 0)
		snprintf(why, len, "multiple transmission needs one speed for all messages");
	else if (params->speed >= 0 && !((params->speed == 1600 && params->mod_type == FLEX_MOD_2FSK) || params->speed == 3200 ||
					 (params->speed == 6400 && params->mod_type == FLEX_MOD_4FSK)))
		snprintf(why, len, "the speed must be 1600, 3200, 3200 with 4 levels or 6400");
	else if (flex && flex->pocsag_mix_enabled && params->num_transmissions > 1 &&
		 !flex_scheduler_pocsag_slots_repeat(flex, params->collapse, params->td_collapse))
		snprintf(why, len, "with multiple transmission the frames of POCSAG must be the same in each collapse cycle");
	else
		return 0;
	return -EINVAL;
}

static void print_network(const flex_network_params_t *params, char *text, size_t len)
{
	char td[16] = "system", speed[24] = "any";

	if (params->td_collapse >= 0)
		snprintf(td, sizeof(td), "%d", params->td_collapse);
	if (params->speed > 0)
		snprintf(speed, sizeof(speed), "%d/%s", params->speed, flex_mod_name(params->mod_type));
	snprintf(text, len, "collapse=%d transmissions=%d td_collapse=%s speed=%s", params->collapse, params->num_transmissions, td,
		 speed);
}

int flex_scheduler_change_request(struct flex *flex, const flex_network_params_t *params, char *why, size_t len)
{
	flex_network_params_t now;
	char from[96], to[96];

	if (!flex->tx || !flex->network_mode) {
		snprintf(why, len, "the network parameters change only while a network is sent (--network)");
		return -ENOTSUP;
	}
	if (flex->param_change_state != FLEX_CHANGE_NONE) {
		snprintf(why, len, "a change of the network parameters is under way");
		return -EBUSY;
	}
	if (flex_scheduler_check_network(flex, params, why, len) < 0)
		return -EINVAL;
	flex_scheduler_network_params(flex, &now);
	if (params->speed < 0)
		now.mod_type = params->mod_type;
	if (!memcmp(&now, params, sizeof(now))) {
		snprintf(why, len, "the network has these parameters");
		return -EINVAL;
	}
	flex->param_change_to = *params;
	flex->param_change_state = FLEX_CHANGE_HOLD;
	print_network(&now, from, sizeof(from));
	print_network(params, to, sizeof(to));
	LOGP(DFLEX, LOGL_NOTICE, "Network change requested: %s -> %s. New messages wait until it is done.\n", from, to);
	return 0;
}

static int same_split_message(const flex_msg_t *a, const flex_msg_t *b)
{
	return a->total_fragments == b->total_fragments && a->retrieval_num == b->retrieval_num && a->capcode == b->capcode &&
	       (a->polarity < 0) == (b->polarity < 0);
}

/* Whether a fragment belongs to a message of which a part is sent and another part is not.  before: the message before it in
 * the queue. */
static int split_under_way(const flex_t *flex, const flex_msg_t *before, const flex_msg_t *msg)
{
	const flex_msg_t *m;

	if (msg->total_fragments <= 1)
		return 0;
	if (msg->fragment_sent)
		return 1;
	if (msg->fragment_index == 0)
		return 0;
	/* the fragments of a message follow each other in the queue */
	if (before && same_split_message(before, msg) && before->fragment_index == msg->fragment_index - 1)
		return 0;
	for (m = flex->msg_list; m; m = m->next) {
		if (same_split_message(m, msg) && m->fragment_index == msg->fragment_index - 1)
			return 0;
	}
	return 1;
}

/* Mark the messages that are completed before the change: the fragments of a message under way and the messages of a group
 * that is set up.  Returns whether there are any. */
static int mark_under_way(flex_t *flex)
{
	flex_msg_t *msg, *m, *before = NULL;
	int any = 0;

	for (msg = flex->msg_list; msg; msg = msg->next)
		msg->change_pass = msg->pinned || msg->temp_delivery_slot >= 0;
	for (msg = flex->msg_list; msg; before = msg, msg = msg->next) {
		any |= msg->change_pass;
		if (msg->change_pass || !split_under_way(flex, before, msg))
			continue;
		for (m = flex->msg_list; m; m = m->next) {
			if (same_split_message(m, msg))
				m->change_pass = 1;
		}
		any = 1;
	}
	return any;
}

/* Make one message of the fragments again, in the first one.  Returns 1, or 0 if a fragment is missing. */
static int join_fragments(flex_t *flex, flex_msg_t *first)
{
	flex_msg_t *part[FLEX_MAX_FRAGMENTS], *m;
	int count = first->total_fragments, length = first->data_length, i;

	if (count > FLEX_MAX_FRAGMENTS)
		return 0;
	memset(part, 0, sizeof(part));
	for (m = flex->msg_list; m; m = m->next) {
		if (m != first && same_split_message(m, first) && m->fragment_index > 0 && m->fragment_index < count)
			part[m->fragment_index] = m;
	}
	for (i = 1; i < count; i++) {
		if (!part[i])
			return 0;
		length += part[i]->data_length;
	}
	if ((size_t)length > sizeof(first->data))
		return 0;
	for (i = 1; i < count; i++) {
		memcpy(first->data + first->data_length, part[i]->data, part[i]->data_length);
		first->data_length += part[i]->data_length;
	}
	if ((size_t)length < sizeof(first->data))
		first->data[length] = '\0';
	pages_move(&first->page, &part[count - 1]->page, first);
	for (i = 1; i < count; i++)
		flex_msg_destroy(part[i]);
	first->total_fragments = 0;
	first->retrieval_num = 0;
	first->fragment_tx_phase = -1;
	first->split_waits = 0;
	return 1;
}

/* The waiting messages for the new values: a message that was split for the size of a subframe is whole again and is split
 * anew, and all messages have the speed and polarity that the network is fixed to.  Returns the number of messages. */
static int requeue_messages(flex_t *flex, int join)
{
	flex_msg_t *msg, *next;
	int count = 0;

	for (msg = flex->msg_list; join && msg; msg = msg->next) {
		if (msg->total_fragments > 1 && msg->fragment_index == 0 && !join_fragments(flex, msg))
			LOGP(DFLEX, LOGL_ERROR, "The message for capcode %" PRIu64 " keeps its fragments, one is missing.\n",
			     msg->capcode);
	}
	for (msg = flex->msg_list; msg; msg = next) {
		next = msg->next;
		msg->change_pass = 0;
		if (flex->fixed_speed > 0) {
			msg->speed = flex->fixed_speed;
			msg->modulation_type = flex->fixed_mod_type;
		}
		if (flex->fixed_polarity != 0.0 && (msg->polarity < 0) != (flex->fixed_polarity < 0))
			flex_msg_set_polarity(msg, flex->fixed_polarity);
		count++;
	}
	return count;
}

static void change_apply(flex_t *flex, const flex_frame_time_t *ft)
{
	const flex_network_params_t *to = &flex->param_change_to;
	int join = to->num_transmissions != flex->num_transmissions, waiting;
	char text[96];

	flex->collapse = to->collapse;
	flex->num_transmissions = to->num_transmissions;
	flex->td_collapse = to->td_collapse;
	flex->fixed_speed = (to->speed > 0) ? to->speed : -1;
	flex->fixed_mod_type = to->mod_type;
	/* all copies of a message have the same polarity */
	if (flex->num_transmissions > 1 && flex->fixed_polarity == 0.0) {
		flex->fixed_polarity = (flex->default_polarity != 0.0) ? flex->default_polarity : FLEX_DEFAULT_POLARITY;
		flex->fixed_polarity_auto = 1;
	} else if (flex->num_transmissions <= 1 && flex->fixed_polarity_auto) {
		flex->fixed_polarity = 0.0;
		flex->fixed_polarity_auto = 0;
	}
	/* the subframes kept for their repeats have the size before the change */
	if (flex->tx_subframes)
		memset(flex->tx_subframes, 0, FLEX_TX_SUBFRAMES * sizeof(*flex->tx_subframes));
	waiting = requeue_messages(flex, join);
	flex->param_change_state = FLEX_CHANGE_NONE;

	print_network(to, text, sizeof(text));
	LOGP(DFLEX, LOGL_NOTICE, "Network change applied from frame C%u/F%u on: %s, %d messages waiting.\n", ft->cycle, ft->frame,
	     text, waiting);
	pages_event("network_changed", to);
}

void flex_scheduler_change_tick(struct flex *flex, const flex_frame_time_t *ft)
{
	uint32_t unit;

	if (flex->param_change_state == FLEX_CHANGE_HOLD) {
		if (mark_under_way(flex) || flex_repeats_pending(flex))
			return;
		unit = flex_scheduler_repeat_unit(flex);
		flex->param_change_until = ft->number + unit;
		flex->param_change_state = FLEX_CHANGE_IDLE;
		LOGP(DFLEX, LOGL_NOTICE,
		     "Network change: %u frames without messages from C%u/F%u on, with the values before the change.\n", unit,
		     ft->cycle, ft->frame);
	}
	if (flex->param_change_state == FLEX_CHANGE_IDLE && (int32_t)(ft->number - flex->param_change_until) >= 0)
		change_apply(flex, ft);
}

int flex_scheduler_change_holds(const flex_msg_t *msg)
{
	switch (msg->flex->param_change_state) {
	case FLEX_CHANGE_NONE:
		return 0;
	case FLEX_CHANGE_HOLD:
		return !msg->change_pass;
	default:
		return 1;
	}
}
