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

#ifndef FLEX_SCHEDULER_H
#define FLEX_SCHEDULER_H

#include <stdint.h>
#include <time.h>

/* Forward declaration */
struct flex;
struct flex_msg;

/* Computed frame timing from wall clock */
typedef struct flex_frame_time {
	uint32_t	cycle;		/* 0-14 */
	uint32_t	frame;		/* 0-127 */
	uint32_t	number;		/* frames since 1970, does not start again with the hour; modulo 1920: cycle * 128 + frame */
	double		frame_offset;	/* fractional position within frame (0.0-1.0) */
} flex_frame_time_t;

/* Capcode scheduling info */
typedef struct flex_capcode_sched {
	uint32_t	assigned_frame;	/* (capcode / 16) mod 128 */
	uint32_t	assigned_phase;	/* (capcode / 4) mod 4 */
} flex_capcode_sched_t;

/* Initialize scheduler (called once at flex_create time) */
int flex_scheduler_init(struct flex *flex);

/* Compute current cycle/frame from wall clock.
 * Returns 0 on success, -1 if clock unavailable (sets fallback). */
int flex_scheduler_get_time(struct flex *flex, flex_frame_time_t *ft);

/* Compute assigned frame and phase for a capcode.
 * Per ARIB STD-43A Appendix A Section 3:
 *   frame = (capcode / 16) mod 128
 *   phase = (capcode / 4) mod 4 */
void flex_scheduler_capcode_info(uint64_t capcode, flex_capcode_sched_t *info);

/* Find the next valid frame number for a capcode given collapse value m.
 * With m=0, returns current_frame (any frame valid).
 * With m>0, returns next frame where frame mod 2^m == assigned_frame mod 2^m. */
uint32_t flex_scheduler_next_frame(uint32_t current_frame,
				   uint32_t assigned_frame,
				   int collapse);

/* Compute ERS cycle count for a given collapse value and bit rate (bps).
 * ERS duration must cover 2^m frame periods (each 1.875 sec).
 * Each ERS cycle = 96 bits. */
int flex_scheduler_ers_cycles(int collapse, int bitrate);

/* Select bit rate for the next frame based on queued messages.
 * Returns the speed (bps) that has the most messages that can go in this frame,
 * or the most pending messages if none can, defaulting to 1600 if the queue is empty.
 * Also sets *modulation_type_out to the modulation type of the winning group. */
int flex_scheduler_select_speed(struct flex *flex, const flex_frame_time_t *ft, int *modulation_type_out);

/* How a message fits into this frame, higher goes first */
enum flex_fit {
	FLEX_FIT_NONE,		/* not due, not the frame of the pager, or an earlier fragment is not sent yet */
	FLEX_FIT_FREE,		/* this frame or a later one */
	FLEX_FIT_NEXT,		/* the next fragment of a message that is under way */
	FLEX_FIT_FRAME,		/* only this frame: a temporary group */
};
int flex_scheduler_is_system(const struct flex_msg *msg);
int flex_scheduler_is_continuation(const struct flex_msg *msg);
void flex_scheduler_system_frame(struct flex_msg *msg);
enum flex_fit flex_scheduler_fit(const struct flex_msg *msg, const flex_frame_time_t *ft);

/* Parse --pocsag-mix frame slot specification into pocsag_frame_slots[].
 * Format: comma-separated frame numbers or ranges, e.g. "0,1,2" or "0-7,64-71".
 * Returns 0 on success, -1 on parse error. */
int flex_scheduler_parse_pocsag_slots(struct flex *flex, const char *spec);

/* Check if a frame number is designated as a POCSAG slot.
 * Returns 1 if POCSAG, 0 if FLEX. */
int flex_scheduler_is_pocsag_slot(struct flex *flex, uint32_t frame);
int flex_scheduler_pocsag_slots_repeat(const struct flex *flex, int collapse, int td_collapse);

/* Compute repeat interval for multiple transmission (Spec Section 3.4.2).
 * repeat_interval = 2^m frames, where m = td_collapse if set, else system collapse. */
uint32_t flex_scheduler_repeat_interval(int collapse, int td_collapse);

/* Collapse cycle value of the pagers in this network: with multiple transmission the TD collapse cycle has priority over the
 * system collapse cycle (STD-43A 3.1.3) */
int flex_scheduler_pager_collapse(const struct flex *flex);

/* Frames of one repeat unit with the values of the network (STD-43A 3.4.2) */
uint32_t flex_scheduler_repeat_unit(const struct flex *flex);

/* Change of the network parameters while sending (STD-43A 3.4.2) */
struct flex_network_params;
/* the values of the network at present */
void flex_scheduler_network_params(const struct flex *flex, struct flex_network_params *params);
/* Whether a network may have these values; flex: NULL before there is a transmitter.  0, or -EINVAL with the reason in why */
int flex_scheduler_check_network(const struct flex *flex, const struct flex_network_params *params, char *why, size_t len);
/* Ask for other values.  0, or -errno with the reason in why: nothing changes then */
int flex_scheduler_change_request(struct flex *flex, const struct flex_network_params *params, char *why, size_t len);
/* Called for each frame before its messages are selected */
void flex_scheduler_change_tick(struct flex *flex, const flex_frame_time_t *ft);
/* Whether a message waits for the change */
int flex_scheduler_change_holds(const struct flex_msg *msg);

#endif /* FLEX_SCHEDULER_H */
