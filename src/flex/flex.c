/* FLEX pager transmitter processing
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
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

#define CHAN flex->sender.kanal

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/cause.h"
#include "../libmobile/main_mobile.h"
#include <osmocom/cc/message.h>
#include "../libtime/get_time.h"
#include "flex.h"
#include "frame.h"
#include "dsp.h"
#include "scheduler.h"
#include "n_counter.h"
#include "biw_carousel.h"

#define FLEX_MAX_QUEUE_DEPTH 256

/* Map polarity double (+1.0/-1.0) to index (0=normal, 1=inverted). */
static inline int pol_index(double polarity)
{
	return (polarity < 0) ? FLEX_POL_INVERTED : FLEX_POL_NORMAL;
}

/* Build ",G=N" tag for temp group delivery messages, "" otherwise.
 * Uses a static buffer — not reentrant, fine for log formatting. */
static const char *flex_grp_tag(int temp_delivery_slot)
{
	static char buf[16];
	if (temp_delivery_slot >= 0)
		snprintf(buf, sizeof(buf), ",G=%d", temp_delivery_slot);
	else
		buf[0] = '\0';
	return buf;
}

static const char *flex_state_name[] = {
	"IDLE",
	"ERS",
	"MESSAGE",
	"NET_ERS",
	"NET_FRAME",
};

static const char *flex_msg_type_names[] = {
	"auto",
	"tone",
	"numeric",
	"alpha",
	"hex",
	"instruction",
	"short",
	"secure",
	"special_num",
	"numbered_num",
	"numbered_special",
};

const char *flex_msg_type_name(enum flex_msg_type type)
{
	if (type >= 0 && type < 11)
		return flex_msg_type_names[type];
	return "unknown";
}

static const char *print_capcode(flex_msg_t *msg)
{
	static char text[32];

	sprintf(text, "%" PRIu64, msg->capcode);

	return text;
}

static void flex_display_status(void)
{
	sender_t *sender;
	flex_t *flex;
	flex_msg_t *msg;

	display_status_start();
	for (sender = sender_head; sender; sender = sender->next) {
		flex = (flex_t *) sender;
		display_status_channel(flex->sender.kanal, NULL, flex_state_name[flex->state]);
		for (msg = flex->msg_list; msg; msg = msg->next)
			display_status_subscriber(print_capcode(msg), NULL);
	}
	display_status_end();
}

static void flex_new_state(flex_t *flex, enum flex_state new_state)
{
	if (flex->state == new_state)
		return;
	LOGP(DFLEX, LOGL_DEBUG, "State change: %s -> %s\n", flex_state_name[flex->state], flex_state_name[new_state]);
	flex->state = new_state;
	flex_display_status();
}

/*
 * Trigger an ERS (Emergency Re-Synchronization) burst.
 *
 * Called from FIFO command handler or at startup.  Sets up ERS parameters
 * and transitions the state machine to the ERS state.
 *
 * Polarity is irrelevant for ERS: the cycle structure is
 * BS + Ar + BS_inv + Ar_inv, so inverting all bits just shifts the
 * continuous stream by half a cycle.  Both Ar and Ar_inv appear in
 * every cycle, so pagers of either polarity detect the re-sync.
 *
 * Duration is calculated from the collapse value using
 * flex_scheduler_ers_cycles(), per Section 3.2.1:
 *   "The Re-synchronization pattern must be transmitted for a continuous
 *    period which is equivalent to the battery saving cycle for a pager
 *    having the maximum Collapse cycle value."
 */
void flex_trigger_ers(flex_t *flex)
{
	int ers_cycles;

	/* Calculate ERS duration from collapse value */
	if (flex->ers_cycles_override > 0)
		ers_cycles = flex->ers_cycles_override;
	else
		ers_cycles = flex_scheduler_ers_cycles(flex->collapse, 1600);

	/* Reset streaming counters (used by network mode) */
	flex->ers_total_cycles = ers_cycles;
	flex->ers_sent_cycles = 0;

	LOGP(DFLEX, LOGL_INFO,
	     "ERS triggered: %d cycles (%.1f sec at 1600 baud).\n",
	     ers_cycles, (double)ers_cycles * 96.0 / 1600.0);

	/* Transition to ERS state */
	if (flex->network_mode) {
		flex->sched_ers_done = 0;
		flex_new_state(flex, FLEX_STATE_NET_ERS);
	} else {
		flex_new_state(flex, FLEX_STATE_ERS);
	}
}

/* Compute alpha message signature from raw text.
 * 1's complement of binary sum of all 7-bit character values,
 * excluding ETX (0x03) padding.
 * Returns the 7-bit signature value (0x00-0x7F). */
static uint32_t flex_compute_alpha_signature(const char *data, int len)
{
	uint32_t sum = 0;
	int i;
	for (i = 0; i < len; i++) {
		unsigned char ch = (unsigned char)data[i] & 0x7F;
		if (ch != 0x03)
			sum += ch;
	}
	return (~sum) & 0x7F;
}

/* Compute hex/binary message signature from raw hex nibble string.
 * 1's complement of binary sum of all data taken 8 bits at a time.
 * Input is hex nibble characters (0-9,A-F).
 * Returns the 8-bit signature value (0x00-0xFF). */
static uint32_t flex_compute_hex_signature(const char *data, int len)
{
	uint32_t sum = 0;
	int bit_pos = 0;
	uint8_t accum = 0;
	int accum_bits = 0;
	int i;
	for (i = 0; i < len; i++) {
		uint8_t nibble;
		char c = data[i];
		if (c >= '0' && c <= '9') nibble = c - '0';
		else if (c >= 'A' && c <= 'F') nibble = c - 'A' + 10;
		else if (c >= 'a' && c <= 'f') nibble = c - 'a' + 10;
		else continue;
		int b;
		for (b = 0; b < 4; b++) {
			accum |= (uint8_t)(((nibble >> b) & 1) << accum_bits);
			accum_bits++;
			bit_pos++;
			if (accum_bits == 8) {
				sum += accum;
				accum = 0;
				accum_bits = 0;
			}
		}
	}
	if (accum_bits > 0)
		sum += accum;
	return (~sum) & 0xFF;
}

/*
 * Create msg instance.
 */
flex_msg_t *flex_msg_create(flex_t *flex, uint64_t capcode,
			    enum flex_msg_type msg_type,
			    const char *data, int data_length)
{
	flex_msg_t *msg;

	{
		const char *type_name = flex_capcode_type_name(capcode);
		if (flex_capcode_special_type(capcode) == FLEX_ADDR_TEMPORARY) {
			uint32_t aw = (uint32_t)(capcode + FLEX_SHORT_ADDR_OFFSET);
			LOGP(DFLEX, LOGL_INFO, "Creating msg instance to page capcode '%" PRIu64 "' (%s G=%u) / type '%s'.\n",
			     capcode, type_name, flex_temp_addr_slot(aw), flex_msg_type_name(msg_type));
		} else {
			LOGP(DFLEX, LOGL_INFO, "Creating msg instance to page capcode '%" PRIu64 "' (%s) / type '%s'.\n",
			     capcode, type_name, flex_msg_type_name(msg_type));
		}
	}

	/* Warn if capcode falls in a special protocol address range.
	 * These are not user-assignable per Table 3.8.1-1 but we allow
	 * them through for testing and protocol experimentation. */
	if (flex_capcode_is_special(capcode)) {
		enum flex_addr_type stype = flex_capcode_special_type(capcode);
		uint32_t aw = (uint32_t)(capcode + FLEX_SHORT_ADDR_OFFSET);
		if (stype == FLEX_ADDR_OPER_MSG)
			LOGP(DFLEX, LOGL_NOTICE,
			     "Warning: capcode %" PRIu64 " is special address %s/%s (aw=0x%05X) — not a user-assignable capcode.\n",
			     capcode, flex_addr_type_name(stype),
			     flex_oper_msg_subtype_name(aw), aw);
		else if (stype == FLEX_ADDR_TEMPORARY)
			LOGP(DFLEX, LOGL_NOTICE,
			     "Warning: capcode %" PRIu64 " is Temporary group slot %u (aw=0x%05X).\n",
			     capcode, flex_temp_addr_slot(aw), aw);
		else
			LOGP(DFLEX, LOGL_NOTICE,
			     "Warning: capcode %" PRIu64 " is special address %s (aw=0x%05X) — %s.\n",
			     capcode, flex_addr_type_name(stype), aw,
			     flex_special_addr_detail(aw) ? flex_special_addr_detail(aw) : "not a user-assignable capcode");
	}

	/* Queue overflow protection: check per-polarity depth limit.
	 * Use the per-polarity msg_count for O(1) check.
	 * At this point the message's polarity isn't set yet — use
	 * the default polarity.  The actual polarity may be overridden
	 * later by FIFO options, but the default is the best estimate. */
	{
		int pi = pol_index(flex->default_polarity ? flex->default_polarity : FLEX_DEFAULT_POLARITY);
		if (flex->tx_pol[pi].msg_count >= FLEX_MSG_QUEUE_MAX) {
			LOGP(DFLEX, LOGL_NOTICE,
			     "Queue overflow: polarity=%s depth=%d, rejecting capcode=%" PRIu64 "\n",
			     (pi == FLEX_POL_INVERTED) ? "inverted" : "normal",
			     flex->tx_pol[pi].msg_count, capcode);
			return NULL;
		}
	}

	/* create */
	msg = calloc(1, sizeof(*msg));
	if (!msg) {
		LOGP(DFLEX, LOGL_ERROR, "No mem!\n");
		abort();
	}

	/* Validate payload before enqueuing — reject messages that would
	 * cause encoding errors at frame time and block the entire queue.
	 * Note: secure_encoding is not yet known here (set by caller after
	 * create), so secure binary validation must happen at the call site. */
	{
		int verr = flex_msg_validate(msg_type, data, data_length, 0);
		if (verr) {
			LOGP(DFLEX, LOGL_NOTICE,
			     "Rejecting capcode %" PRIu64 " type=%s: invalid payload (len=%d).\n",
			     capcode, flex_msg_type_name(msg_type), data_length);
			free(msg);
			return NULL;
		}
	}

	if ((size_t)data_length > sizeof(msg->data)) {
		LOGP(DFLEX, LOGL_ERROR, "Text too long!\n");
		data_length = sizeof(msg->data);
	}

	/* init */
	msg->capcode = capcode;
	msg->msg_type = msg_type;
	if (data && data_length > 0)
		memcpy(msg->data, data, data_length);
	msg->data_length = data_length;

	/* per-message parameter defaults (use flex->default_polarity from CLI -P) */
	msg->speed = 1600;
	msg->modulation_type = FLEX_MOD_2FSK;
	msg->polarity = flex->default_polarity ? flex->default_polarity : FLEX_DEFAULT_POLARITY;

	/* Apply fixed-mode polarity if set (CLI --fixed-polarity).
	 * This overrides the default and any per-message setting. */
	if (flex->fixed_polarity != 0.0)
		msg->polarity = flex->fixed_polarity;
	msg->priority = 0;
	msg->is_temp_group = 0;
	msg->temp_delivery_slot = -1;
	msg->source_id[0] = '\0';
	msg->short_msg_type = FLEX_SMSG_TYPE_NUMERIC;
	msg->short_msg_source = 0;
	msg->short_msg_number = 0;
	msg->short_msg_r = 0;
	msg->blocking_length = flex->default_blocking_length;
	msg->hex_display_rtl = 0;
	msg->hex_header_msg = 0;
	msg->hex_status_info = 0;
	msg->mail_drop = 0;
	msg->phase = -1;

	/* secure / numbered numeric defaults */
	msg->secure_subtype = 0;
	msg->secure_encoding = 0;
	msg->numbered_r = 1;	/* retransmission scheduler sets R=0
				 * on retransmissions with same N */
	/* S flag derived from message type:
	 *   NUMBERED_NUM     (nnumeric) → S=0: standard digit display
	 *   NUMBERED_SPECIAL (nspecial) → S=1: ID-ROM display (like special/V=100)
	 * Both use V=111 on the wire; S is the only difference. */
	msg->numbered_s = (msg_type == FLEX_MSG_TYPE_NUMBERED_SPECIAL) ? 1 : 0;
	msg->numbered_msgnum = -1;

	/* fragmentation state defaults */
	msg->fragment_index = 0;
	msg->total_fragments = 0;
	msg->retrieval_num = 0;
	msg->fragment_tx_phase = -1; /* not yet transmitted */

	/* Pre-compute message signature from raw text.
	 * This covers the entire message before any fragmentation.
	 * For alpha: 7-bit sig excluding ETX.
	 * For hex: 8-bit sig over data bytes.
	 * Secure messages are computed later (encoding not known yet). */
	if (msg_type == FLEX_MSG_TYPE_ALPHA)
		msg->precomputed_sig = flex_compute_alpha_signature(msg->data, msg->data_length);
	else if (msg_type == FLEX_MSG_TYPE_HEX)
		msg->precomputed_sig = flex_compute_hex_signature(msg->data, msg->data_length);
	else
		msg->precomputed_sig = 0xFFFFFFFF; /* not applicable or computed later */

	/* retransmission scheduling defaults */
	msg->retransmit_max = 0;
	msg->retransmit_count = 0;
	msg->retransmit_interval = 128;
	msg->send_delay = 0;
	msg->next_send_frame = 0;
	msg->assigned_n = -1;
	msg->assigned_r = 0;

	/* link to tail of list (legacy global queue) — O(1) via tail pointer */
	msg->flex = flex;
	if (flex->msg_list_tail) {
		flex->msg_list_tail->next = msg;
	} else {
		flex->msg_list = msg;
	}
	flex->msg_list_tail = msg;

	/* Also link to per-polarity queue (new scheduler path).
	 * Both lists share the same flex_msg_t nodes — the per-polarity
	 * list uses a separate linkage via the same ->next pointer,
	 * so for now we just track the count.  Full migration to
	 * per-polarity-only lists happens in task 6+. */
	{
		int pi = pol_index(msg->polarity);
		flex->tx_pol[pi].msg_count++;
	}

	/* Type-specific enqueue logging */
	switch (msg_type) {
	case FLEX_MSG_TYPE_SECURE:
		LOGP(DFLEX, LOGL_INFO,
		     "Enqueue: capcode=%" PRIu64 " type=secure subtype=%s len=%d\n",
		     capcode,
		     (msg->secure_encoding == 0) ? "alpha" : "binary",
		     data_length);
		break;
	case FLEX_MSG_TYPE_SPECIAL_NUM:
		LOGP(DFLEX, LOGL_INFO,
		     "Enqueue: capcode=%" PRIu64 " type=special_num len=%d\n",
		     capcode, data_length);
		break;
	case FLEX_MSG_TYPE_NUMBERED_NUM:
	case FLEX_MSG_TYPE_NUMBERED_SPECIAL:
		LOGP(DFLEX, LOGL_INFO,
		     "Enqueue: capcode=%" PRIu64 " type=%s msgnum=%d len=%d\n",
		     capcode, flex_msg_type_name(msg->msg_type),
		     msg->numbered_msgnum,
		     data_length);
		break;
	default:
		break;
	}

	/* Log polarity assignment at DEBUG level (Req 11.3) */
	LOGP(DFLEX, LOGL_DEBUG,
	     "Enqueue: capcode=%" PRIu64 " polarity=%s queue_depth=%d\n",
	     capcode,
	     (msg->polarity < 0) ? "inverted" : "normal",
	     flex->tx_pol[pol_index(msg->polarity)].msg_count);

	/* kick transmitter */
	if (flex->state == FLEX_STATE_IDLE) {
		if (flex->network_mode) {
			if (flex->sched_ers_done)
				flex_new_state(flex, FLEX_STATE_NET_FRAME);
			else
				flex_trigger_ers(flex);
		} else {
			if (flex->no_ers)
				flex_new_state(flex, FLEX_STATE_MESSAGE);
			else
				flex_trigger_ers(flex);
		}
	} else
		flex_display_status();

	return msg;
}

/* Set the polarity of a queued message. flex_msg_create() counted it under the default polarity: the count moves
 * with it, or a message of the other polarity is never selected (the frames take the polarity that has messages) */
void flex_msg_set_polarity(flex_msg_t *msg, double polarity)
{
	int old_pi = pol_index(msg->polarity);
	int new_pi = pol_index(polarity);

	if (old_pi != new_pi) {
		if (msg->flex->tx_pol[old_pi].msg_count > 0)
			msg->flex->tx_pol[old_pi].msg_count--;
		msg->flex->tx_pol[new_pi].msg_count++;
	}
	msg->polarity = polarity;
}

/* Destroy msg instance */
void flex_msg_destroy(flex_msg_t *msg)
{
	flex_msg_t **msgp;
	int pi;

	/* decrement per-polarity count */
	pi = pol_index(msg->polarity);
	if (msg->flex->tx_pol[pi].msg_count > 0)
		msg->flex->tx_pol[pi].msg_count--;

	/* update tail pointer if removing the tail */
	if (msg == msg->flex->msg_list_tail)
		msg->flex->msg_list_tail = NULL;

	/* unlink from global list */
	msgp = &msg->flex->msg_list;
	while ((*msgp) != msg)
		msgp = &(*msgp)->next;
	(*msgp) = msg->next;

	/* fix tail pointer: if list is non-empty and tail was reset,
	 * walk to find new tail.  This only happens when removing the
	 * last element (rare) — normal removal from head/middle is O(1). */
	if (msg->flex->msg_list && !msg->flex->msg_list_tail) {
		flex_msg_t *t = msg->flex->msg_list;
		while (t->next)
			t = t->next;
		msg->flex->msg_list_tail = t;
	}

	/* destroy */
	pages_remove(&msg->page);
	free(msg);

	/* update display */
	flex_display_status();
}

/* Number of idle frames to send after all messages before returning to IDLE */
#define FLEX_IDLE_BATCHES	2

/* ===== TX Temporary Group Scheduling ===== */

/* Frames of lead time before first SETUP.
 * Must account for ERS burst if one will be triggered.
 * ERS duration = ers_cycles * 96 bits / bitrate / 1.875 sec per frame.
 * If the system is idle (no ERS done yet), an ERS will be triggered
 * when the first message is enqueued, so we must skip past it. */
#define FLEX_TG_QUEUE_LEAD	2

/* Allocate a free temp slot for a given polarity using round-robin.
 * Starts from the slot after the last allocated one, wrapping around.
 * First allocation starts at slot 0 (last_tg_slot initialized to -1).
 * Returns 0-15, or -1 if all occupied. */
static int flex_tg_alloc_slot(flex_t *flex, int pol)
{
	int i, idx;
	int last = flex->tx_pol[pol].last_tg_slot;
	int start = (last + 1) % FLEX_TEMP_ADDR_SLOTS;

	for (i = 0; i < FLEX_TEMP_ADDR_SLOTS; i++) {
		idx = (start + i) % FLEX_TEMP_ADDR_SLOTS;
		if (flex->tx_pol[pol].tx_temp[idx].state == FLEX_TG_FREE) {
			flex->tx_pol[pol].last_tg_slot = idx;
			return idx;
		}
	}
	return -1;
}

/* Free a temp slot after delivery completes. */
static void flex_tg_free_slot(flex_t *flex, int pol, int slot)
{
	LOGP(DFLEX, LOGL_INFO,
	     "TX: TEARDOWN temp slot=%d pol=%s — delivery complete.\n",
	     slot, (pol == FLEX_POL_INVERTED) ? "inverted" : "normal");
	memset(&flex->tx_pol[pol].tx_temp[slot], 0, sizeof(flex->tx_pol[pol].tx_temp[slot]));
}

/*
 * Enqueue a temporary group message.
 *
 * Pre-computes the exact frame for every SETUP and the DELIVERY,
 * then pins each message to its frame via next_send_frame.
 *
 * Schedule:
 *   - Each SETUP is pinned to the next collapse-aligned frame for
 *     that pager's capcode (deterministic from capcode + collapse).
 *   - Frame N (DELIVERY) = last SETUP frame + margin, mod 128.
 *   - N must be ≤128 frames from the first SETUP.
 *   - DELIVERY is pinned to the absolute frame corresponding to N.
 *
 * The scheduler honours next_send_frame: messages aren't eligible
 * until that frame.  With priority=1 on SETUPs, they'll go out
 * immediately when their frame arrives.
 *
 * Returns 0 on success, -errno on failure with the reason in why.
 */
int flex_tempgroup_enqueue(flex_t *flex, const uint64_t *capcodes,
			   const int *collapses, int count,
			   enum flex_msg_type msg_type, const char *data,
			   int data_length, int speed, int modulation_type,
			   double polarity, int priority, int phase,
			   int mail_drop, char *why, size_t why_len)
{
	int slot, i, pol;
	uint32_t target_frame;
	flex_frame_time_t ft;
	uint32_t abs_frame;
	/* Per-pager: absolute frame when SETUP should be sent */
	uint32_t setup_abs[FLEX_TEMP_GROUP_MAX_MEMBERS];
	uint32_t first_setup_abs, last_setup_abs, delivery_abs;
	int sys_collapse = flex->collapse;

	pol = pol_index(polarity);

	if (count <= 0 || count > FLEX_TEMP_GROUP_MAX_MEMBERS) {
		snprintf(why, why_len,
		     "tempgroup requires 1-%d capcodes, got %d",
		     FLEX_TEMP_GROUP_MAX_MEMBERS, count);
		return -EINVAL;
	}

	for (i = 0; i < count; i++) {
		if (!flex_capcode_valid(capcodes[i])) {
			snprintf(why, why_len,
			     "tempgroup capcode %" PRIu64 " invalid",
			     capcodes[i]);
			return -EINVAL;
		}
	}

	slot = flex_tg_alloc_slot(flex, pol);
	if (slot < 0) {
		snprintf(why, why_len,
		     "tempgroup: no free slot (all 16 occupied on %s polarity), rejecting",
		     (pol == FLEX_POL_INVERTED) ? "inverted" : "normal");
		return -EINVAL;
	}

	if (flex_scheduler_get_time(flex, &ft) < 0) {
		abs_frame = 0;
	} else {
		abs_frame = ft.number;
	}

	/* --- Compute exact absolute frame for each SETUP ---
	 *
	 * Each SETUP must land on a collapse-aligned frame for its capcode.
	 * We find the first such frame at or after (abs_frame + lead).
	 * All arithmetic is in absolute frame space to avoid wrap issues. */
	{
		uint32_t earliest_abs = abs_frame + FLEX_TG_QUEUE_LEAD;

		first_setup_abs = UINT32_MAX;
		last_setup_abs = 0;

		for (i = 0; i < count; i++) {
			flex_capcode_sched_t sched;
			int m;
			uint32_t period, target, frame_mod;

			flex_scheduler_capcode_info(capcodes[i], &sched);
			m = (collapses && collapses[i] >= 0) ? collapses[i] : sys_collapse;

			if (m <= 0) {
				/* collapse=0: any frame is valid */
				setup_abs[i] = earliest_abs;
			} else {
				/* Find first frame >= earliest_abs where
				 * (frame % 128) % period == assigned_frame % period */
				period = 1U << m;
				target = sched.assigned_frame % period;
				frame_mod = (earliest_abs % 128) % period;

				if (frame_mod <= target)
					setup_abs[i] = earliest_abs + (target - frame_mod);
				else
					setup_abs[i] = earliest_abs + (period - frame_mod + target);
			}

			if (setup_abs[i] < first_setup_abs)
				first_setup_abs = setup_abs[i];
			if (setup_abs[i] > last_setup_abs)
				last_setup_abs = setup_abs[i];

			LOGP(DFLEX, LOGL_INFO,
			     "TX: tempgroup SETUP[%d] cap=%" PRIu64 " collapse=%d "
			     "assigned_frame=%u pinned_frame=%u (abs=%u)\n",
			     i, capcodes[i], m, sched.assigned_frame,
			     setup_abs[i] % 128, setup_abs[i]);
		}
	}

	/* --- Compute frame N (DELIVERY) ---
	 *
	 * The delivery frame must be AFTER the last actual transmission
	 * of ALL SETUPs.  With num_transmissions > 1, each SETUP is
	 * retransmitted on successive collapse-aligned frames:
	 *   last_tx_for_member_i = setup_abs[i] + (num_tx - 1) * 2^collapse_i
	 *
	 * Per §5.2.1: "The Frame in which the Temporary Address is
	 * transmitted is any Frame except the first subsequent Frame
	 * after the multiple transmission for the page including the
	 * Short Instruction Vector is completed."
	 *
	 * Algorithm:
	 *   1. Compute actual_last_setup = max over all members of
	 *      setup_abs[i] + (num_tx - 1) * 2^collapse_i
	 *   2. Delivery = actual_last_setup + 2 (skip one frame per §5.2.1) */
	{
		uint32_t actual_last_setup_abs = 0;

		for (i = 0; i < count; i++) {
			int m = (collapses && collapses[i] >= 0) ? collapses[i] : sys_collapse;
			uint32_t period = (m > 0) ? (1U << m) : 1;
			uint32_t last_tx = setup_abs[i]
					 + (uint32_t)(flex->num_transmissions - 1) * period;
			if (last_tx > actual_last_setup_abs)
				actual_last_setup_abs = last_tx;
		}

		delivery_abs = actual_last_setup_abs + 2;
	}
	target_frame = delivery_abs % 128;

	/* First DELIVERY must start within 128 frames of first SETUP */
	if (delivery_abs - first_setup_abs > 127) {
		snprintf(why, why_len,
		     "tempgroup DELIVERY frame %u exceeds 128-frame limit "
		     "from first SETUP (span=%u)",
		     target_frame, delivery_abs - first_setup_abs);
		flex_tg_free_slot(flex, pol, slot);
		return -EINVAL;
	}

	LOGP(DFLEX, LOGL_INFO,
	     "TX: tempgroup schedule: first_setup=%u last_setup=%u "
	     "delivery(N)=%u (abs=%u) slot=%d\n",
	     first_setup_abs % 128, last_setup_abs % 128,
	     target_frame, delivery_abs, slot);

	/* --- Populate slot --- */
	flex->tx_pol[pol].tx_temp[slot].state = FLEX_TG_SETUP;
	flex->tx_pol[pol].tx_temp[slot].count = count;
	flex->tx_pol[pol].tx_temp[slot].setups_sent = 0;
	flex->tx_pol[pol].tx_temp[slot].target_frame = target_frame;
	flex->tx_pol[pol].tx_temp[slot].setup_abs = abs_frame;
	for (i = 0; i < count; i++)
		flex->tx_pol[pol].tx_temp[slot].capcodes[i] = capcodes[i];

	/* --- Create SETUP messages, each pinned to its frame --- */
	for (i = 0; i < count; i++) {
		uint32_t idata = 0;
		char ibuf[16];
		flex_msg_t *msg;

		idata = (FLEX_INSTR_TYPE_TEMP_ADDR & FLEX_INSTR_TYPE_MASK);
		idata |= ((uint32_t)target_frame & FLEX_INSTR_FRAME_MASK)
			 << FLEX_INSTR_FRAME_SHIFT;
		idata |= ((uint32_t)slot & FLEX_INSTR_SLOT_MASK)
			 << FLEX_INSTR_SLOT_SHIFT;

		snprintf(ibuf, sizeof(ibuf), "%u", idata);
		msg = flex_msg_create(flex, capcodes[i],
				      FLEX_MSG_TYPE_INSTRUCTION,
				      ibuf, (int)strlen(ibuf));
		if (!msg) {
			snprintf(why, why_len,
			     "tempgroup SETUP failed for cap=%" PRIu64,
			     capcodes[i]);
			flex_tg_free_slot(flex, pol, slot);
			return -EINVAL;
		}
		msg->speed = speed;
		msg->modulation_type = modulation_type;
		flex_msg_set_polarity(msg, polarity);
		msg->pinned = 1;
		if (phase >= 0)
			msg->phase = phase;

		/* Pin to exact frame */
		msg->next_send_frame = setup_abs[i];

		LOGP(DFLEX, LOGL_INFO,
		     "TX: SETUP slot=%d N=%u cap=%" PRIu64 " (%d/%d) "
		     "idata=0x%04X pinned_abs=%u\n",
		     slot, target_frame, capcodes[i], i + 1, count,
		     idata, setup_abs[i]);
	}

	/* --- Create single DELIVERY message, pinned to frame N --- */
	{
		flex_msg_t *msg;
		uint64_t delivery_capcode = (uint64_t)(FLEX_ADDR_TEMPORARY_MIN
					    + (uint32_t)slot)
					    - FLEX_SHORT_ADDR_OFFSET;

		msg = flex_msg_create(flex, delivery_capcode, msg_type, data, data_length);
		if (!msg) {
			snprintf(why, why_len,
			     "tempgroup DELIVERY creation failed for slot=%d", slot);
			flex_tg_free_slot(flex, pol, slot);
			return -EINVAL;
		}
		msg->speed = speed;
		msg->modulation_type = modulation_type;
		flex_msg_set_polarity(msg, polarity);
		msg->priority = priority;
		msg->temp_delivery_slot = slot;
		msg->pinned = 1;
		msg->mail_drop = mail_drop;
		if (phase >= 0)
			msg->phase = phase;

		/* Pin to frame N */
		msg->next_send_frame = delivery_abs;
		msg->send_delay = (int)(delivery_abs - abs_frame);

		flex->tx_pol[pol].tx_temp[slot].delivery_msg = msg;

		LOGP(DFLEX, LOGL_INFO,
		     "TX: DELIVERY queued slot=%d N=%u type=%s members=%d "
		     "len=%d pinned_abs=%u\n",
		     slot, target_frame, flex_msg_type_name(msg_type),
		     count, data_length, delivery_abs);
		return pages_add(&msg->page, msg);
	}
}

/*
 * Tick the temp group scheduler — called each frame.
 * Checks for completed deliveries and frees slots.
 */
void flex_tempgroup_tick(flex_t *flex, uint32_t abs_frame)
{
	int pol, i;

	for (pol = 0; pol < FLEX_TX_POLARITIES; pol++) {
		for (i = 0; i < FLEX_TEMP_ADDR_SLOTS; i++) {
			if (flex->tx_pol[pol].tx_temp[i].state == FLEX_TG_FREE)
				continue;

			/* Check if delivery message has been consumed (removed from queue) */
			if (flex->tx_pol[pol].tx_temp[i].delivery_msg) {
				flex_msg_t *m;
				int found = 0;
				for (m = flex->msg_list; m; m = m->next) {
					if (m == flex->tx_pol[pol].tx_temp[i].delivery_msg) {
						found = 1;
						break;
					}
				}
				if (!found) {
					/* Delivery consumed — teardown */
					flex_tg_free_slot(flex, pol, i);
					continue;
				}
			}

			/* 128-frame timeout from SETUP */
			{
				uint32_t elapsed = abs_frame - flex->tx_pol[pol].tx_temp[i].setup_abs;
				if (elapsed > 256) /* handle wraparound conservatively */
					elapsed = 256;
				if (elapsed >= 128) {
					LOGP(DFLEX, LOGL_NOTICE,
					     "TX: temp slot=%d pol=%s TIMEOUT — %u frames since SETUP, clearing.\n",
					     i, (pol == FLEX_POL_INVERTED) ? "inverted" : "normal", elapsed);
					/* Remove delivery msg from queue if still there */
					if (flex->tx_pol[pol].tx_temp[i].delivery_msg) {
						flex_msg_t *m;
						for (m = flex->msg_list; m; m = m->next) {
							if (m == flex->tx_pol[pol].tx_temp[i].delivery_msg) {
								flex_msg_destroy(m);
								break;
							}
						}
					}
					memset(&flex->tx_pol[pol].tx_temp[i], 0, sizeof(flex->tx_pol[pol].tx_temp[i]));
				}
			}
		}
	}
}

/*
 * Check if a message needs fragmentation and split it if so.
 *
 * When the full length of a message cannot be contained in one
 * Frame, it must be broken down into fragments transmitted over
 * several Frames.
 *
 * Walks the message queue and splits any message that exceeds the
 * single-frame capacity for its type.  The original message is replaced
 * with fragment messages, each carrying the same retrieval number (N).
 *
 * Fragment scheduling constraints:
 *   ① Once an address is used to begin transmitting a fragmented message,
 *     that same address must not be used to start a new fragmented
 *     transmission until the first fragmented transmission has been
 *     completed.  (Enforced by frag_excluded() at scheduling time.)
 *   ② For the duration that an address is being used to send a fragmented
 *     message, that same address must not appear more than once in any
 *     Frame to send an unfragmented message.  (Enforced by frag_excluded().)
 *   ③ Numeric Messages (V=011, V=100, V=111) cannot be fragmented.
 *   ④ The transmission interval between each fragment of the same message
 *     must be 32 Frames or less (FLEX_FRAG_INTERVAL_SINGLE).  When the
 *     channel is shared with another system or uses multiple transmission /
 *     Multi-area/Roaming, the interval can be 128 Frames
 *     (FLEX_FRAG_INTERVAL_SHARED).  (Enforced by frag_excluded().)
 *
 * Each fragment carries:
 *   F: 2-bit Fragment Number — modulo 3 sequence (11, 00, 01, 10, 00, ...).
 *      "11" is skipped after the first fragment.
 *   C: Message Continued Flag — 1 = more fragments follow; the last
 *      fragment resets C to 0.
 *   N: 6-bit Message Number (0-63) — same across all fragments.
 *
 * The first fragment (index 0) is immediately eligible for transmission;
 * subsequent fragments are held ineligible until the preceding fragment's
 * post-transmit handler releases them.  The last fragment triggers
 * retransmission cycling or stream destruction.
 *
 * Carry-on: when fragments span multiple frames, the scheduler sets the
 * BIW1 carry-on field (0-3) to indicate how many additional frames the
 * pager should continue decoding beyond its assigned collapse frame.
 * Carry-on is not allowed for multiple transmission (num_transmissions > 1).
 *
 * Polarity: retrieval numbers (N) are assigned per-polarity via
 * frag_retrieval_seq to avoid N collisions across polarities.
 *
 * Phase: fragments inherit the phase assignment from the original message
 * (capcode-based or explicit override).  The scheduler's phase assignment
 * ensures all fragments of a message appear on the same phase.
 *
 * Collapse: the first fragment respects the collapse schedule — it is
 * only eligible on frames matching the capcode's assigned collapse frame.
 * Continuation fragments (index > 0) also respect the collapse schedule
 * by default, but when carry-on is set, they are allowed on frames within
 * the carry-on window beyond the collapse frame.  This ensures the pager
 * (which is told to keep decoding via BIW1 carry-on) can receive the
 * continuation fragments without waiting for the next collapse-aligned frame.
 */
/* Data bits of a fragment of binary data that is not the last
 * (STD-43A 3.10.1.2 p.61-62, 3.10.1.4 p.70).  Such a fragment is packed
 * full: it ends on a character (blocking bits) and on a hex digit (4 bits)
 * boundary, it has no padding word, and fewer than blocking bits are left
 * in its last word.  words = data words available.  If no size fits the
 * words, fewer words are used until one does. */
static int flex_binary_fragment_bits(int words, int blocking)
{
	int a = blocking, b = 4, t, unit, w;

	while (b) {
		t = a % b;
		a = b;
		b = t;
	}
	unit = blocking * 4 / a;	/* lcm of blocking and 4 */
	for (w = words; w >= 1; w--) {
		int cap = w * FLEX_BCH_DATA_BITS;
		int bits = (cap / unit) * unit;

		if (bits > 0 && cap - bits < blocking)
			return bits;
	}
	return unit;
}

/* Split binary data (hex digits) into fragments: all but the last are
 * packed full (flex_binary_fragment_bits).  The last one takes the rest,
 * with a word to spare for the padding word.  Returns the number of
 * fragments (strings to free), 0 on error. */
static int flex_fragment_binary(const char *data, int blocking, int words_first,
				int words_next, char **fragments, int max_fragments)
{
	int len = (int)strlen(data), pos = 0, count = 0;

	while (pos < len && count < max_fragments) {
		int words = count ? words_next : words_first;
		int rest_bits = (len - pos) * 4;
		int digits;

		if (words < 2)
			words = 2;
		if (rest_bits <= (words - 1) * FLEX_BCH_DATA_BITS) {
			digits = len - pos;
		} else {
			/* Not the last: it leaves data for the last fragment (the
			 * rest does not fit with its termination, it may without) */
			int w = words;

			do {
				digits = flex_binary_fragment_bits(w, blocking) / 4;
			} while (digits >= len - pos && --w >= 1);
			if (digits >= len - pos || digits <= 0) {
				while (count > 0)
					free(fragments[--count]);
				return 0;
			}
		}
		LOGP(DFLEX, LOGL_DEBUG, "Binary fragment %d: digits %d..%d of %d\n",
		     count, pos, pos + digits, len);
		fragments[count] = malloc(digits + 1);
		if (!fragments[count]) {
			while (count > 0)
				free(fragments[--count]);
			return 0;
		}
		memcpy(fragments[count], data + pos, digits);
		fragments[count][digits] = '\0';
		pos += digits;
		count++;
	}
	if (pos < len) {
		while (count > 0)
			free(fragments[--count]);
		return 0;
	}
	return count;
}

/* Whether BIW 101 announces a message: a system message to the first four audiences, unless sent by its address only */
static int flex_is_announced(const flex_msg_t *msg)
{
	return flex_scheduler_is_system(msg) && msg->sysmsg_method != 'c' &&
	       ((msg->capcode + FLEX_SHORT_ADDR_OFFSET) & FLEX_OPER_MSG_LSB_MASK) <= FLEX_BIW_SYSINFO_A_MSG_SSID;
}

/* 4095 characters in subframes of 22 words, with 4 words of block information and a long address */
#define FLEX_MAX_FRAGMENTS	128

static void flex_fragment_queue(flex_t *flex)
{
	flex_msg_t *msg, *next;
	int max_chars, frag_count, i;
	char *fragments[FLEX_MAX_FRAGMENTS];
	/* with multiple transmission a message has one subframe */
	int frame_words = flex_subframe_words(flex->num_transmissions);

	/* Compute actual BIW count for this instance.
	 * This determines how many frame words are consumed by BIW,
	 * which reduces the space available for message data. */
	int biw_count = 1; /* BIW1 always present */
	if (flex->biw_ssid1_enabled)
		biw_count++;
	if (flex->biw_ssid2_enabled)
		biw_count++;
	if (flex->biw_datetime_enabled)
		biw_count += 2; /* Date + Time */
	if (flex->biw_sysinfo_enabled)
		biw_count++;
	if (biw_count > 4)
		biw_count = 4; /* max e_biw=3 → 4 total */

	for (msg = flex->msg_list; msg; msg = next) {
		next = msg->next;

		/* words of the frame that are not of the message; with BIW 101 also that word and its vector */
		int other_words = biw_count;
		if (flex_is_announced(msg))
			other_words = ((biw_count < 4) ? biw_count + 1 : 4) + 1;

		/* Only fragment alpha, hex, and secure messages.
		 * Numeric Messages (V=011, V=100, V=111) cannot be fragmented. */
		switch (msg->msg_type) {
		case FLEX_MSG_TYPE_ALPHA: {
			/* Available message words = 88 - biw - addr - vector.
			 * Short addr = 1 word, long = 2.  Vector = 1 word.
			 * Alpha: chars = (msg_words - 1) * 3 - 2
			 *   (1 header word, signature eats 1 char slot,
			 *    ETX padding eats 1 more).
			 * For a Short Address with 1 BIW: 88-1-1-1 = 85 msg words,
			 * 84 data words × 3 chars - 1 = 251 chars max. */
			int addr_words = (msg->capcode >= FLEX_LONG_ADDR_MIN) ? 2 : 1;
			int msg_words_avail = frame_words - other_words
					      - addr_words - 1; /* 1 vector */
			max_chars = (msg_words_avail - 1) * 3 - 2;
			if (max_chars > FLEX_MAX_CHARS_ALPHA)
				max_chars = FLEX_MAX_CHARS_ALPHA;
			if (max_chars < 1)
				max_chars = 1;
			break;
		}
		case FLEX_MSG_TYPE_NUMERIC:
			max_chars = FLEX_MAX_CHARS_NUMERIC;
			break;
		case FLEX_MSG_TYPE_HEX: {
			/* Available message words = 88 - biw - addr - vector.
			 * HEX: initial fragment has 2 header words (hdr1+hdr2),
			 * continuation has 1 (hdr1 only).
			 * Data words hold 5 hex nibbles each.
			 * Use initial fragment sizing (worst case = 2 headers). */
			int addr_words = (msg->capcode >= FLEX_LONG_ADDR_MIN) ? 2 : 1;
			int msg_words_avail = frame_words - other_words
					      - addr_words - 1; /* 1 vector */
			int data_words = msg_words_avail - 2; /* 2 header words */
			max_chars = data_words * 5;
			if (max_chars > FLEX_MAX_CHARS_HEX_SINGLE)
				max_chars = FLEX_MAX_CHARS_HEX_SINGLE;
			if (max_chars < 1)
				max_chars = 1;
			break;
		}
		case FLEX_MSG_TYPE_SECURE: {
			/* Secure messages use the same fragmentation as alpha
			 * (for alpha encoding) or hex (for binary encoding).
			 * The encoding mode is determined by secure_encoding. */
			int addr_words = (msg->capcode >= FLEX_LONG_ADDR_MIN) ? 2 : 1;
			int msg_words_avail = frame_words - other_words
					      - addr_words - 1; /* 1 vector */
			if (msg->secure_encoding == 0) {
				/* Alpha encoding: same sizing as alpha */
				max_chars = (msg_words_avail - 1) * 3 - 2;
				if (max_chars > FLEX_MAX_CHARS_ALPHA)
					max_chars = FLEX_MAX_CHARS_ALPHA;
			} else {
				/* Binary encoding: same sizing as hex */
				int data_words = msg_words_avail - 2;
				max_chars = data_words * 5;
				if (max_chars > FLEX_MAX_CHARS_HEX_SINGLE)
					max_chars = FLEX_MAX_CHARS_HEX_SINGLE;
			}
			if (max_chars < 1)
				max_chars = 1;
			break;
		}
		default:
			/* Numeric Messages (vector type 011, 100, 111) cannot
			 * be fragmented.  Standard numeric, special format,
			 * and numbered numeric are single-frame only. */
			continue;
		}

		/* Already fragmented? Skip. */
		if (msg->total_fragments > 0)
			continue;

		/* Compute secure message signature if not yet set.
		 * secure_encoding isn't known at flex_msg_create() time,
		 * so we compute it here for all secure messages (fragmented
		 * or not). */
		if (msg->precomputed_sig == 0xFFFFFFFF &&
		    msg->msg_type == FLEX_MSG_TYPE_SECURE) {
			if (msg->secure_encoding == 0)
				msg->precomputed_sig = flex_compute_alpha_signature(msg->data, msg->data_length);
			else if (msg->secure_encoding == 1)
				msg->precomputed_sig = flex_compute_hex_signature(msg->data, msg->data_length);
		}

		/* Fits in one frame? Skip. */
		if (msg->data_length <= max_chars)
			continue;

		/* Split the message.  Binary data (HEX, secure binary) is split
		 * so that no fragment but the last has fill or padding. */
		if (msg->msg_type == FLEX_MSG_TYPE_HEX ||
		    (msg->msg_type == FLEX_MSG_TYPE_SECURE && msg->secure_encoding == 1)) {
			int addr_words = (msg->capcode >= FLEX_LONG_ADDR_MIN) ? 2 : 1;
			int avail = frame_words - other_words - addr_words - 1; /* 1 vector */

			if (avail > FLEX_MAX_MSG_WORDS_HEX)
				avail = FLEX_MAX_MSG_WORDS_HEX;
			int is_hex = (msg->msg_type == FLEX_MSG_TYPE_HEX);
			int blocking = is_hex ? (msg->blocking_length ? msg->blocking_length : 16) : 1;

			/* HEX: 2 header words in the first fragment, 1 after; secure: 1 */
			frag_count = flex_fragment_binary(msg->data, blocking,
							  is_hex ? avail - 2 : avail - 1,
							  avail - 1, fragments, FLEX_MAX_FRAGMENTS);
		} else {
			frag_count = flex_fragment_message(msg->data, (int)msg->msg_type,
							   max_chars, fragments, FLEX_MAX_FRAGMENTS);
		}
		if (frag_count <= 1) {
			/* Fragmentation not needed or failed */
			if (frag_count == 1)
				free(fragments[0]);
			continue;
		}

		/* Identify the fragments of this message in the queue (the message
		 * number N is assigned at the first transmission, flex_assign_number).
		 * Use the per-polarity counter to keep the polarities apart
		 * (normal vs inverted). */
		int frag_pol = pol_index(msg->polarity);
		uint32_t ret_num = flex->tx_pol[frag_pol].frag_retrieval_seq++;
		flex->tx_pol[frag_pol].frag_retrieval_seq &= 0x3F; /* 6-bit counter: N is 0-63 per spec */

		LOGP(DFLEX, LOGL_INFO,
		     "Fragmenting message for capcode %" PRIu64 " into %d fragments (retrieval=%u).\n",
		     msg->capcode, frag_count, ret_num);

		/* precomputed_sig was already computed above for all types
		 * (alpha/hex at creation, secure earlier in this function). */

		/* Create fragment messages and insert them in place of the original.
		 * We insert after the original, then destroy the original.
		 *
		 * Each fragment inherits the original message's polarity, phase,
		 * speed, and modulation type — ensuring all fragments of a
		 * message are transmitted on the same polarity/phase/speed. */
		for (i = 0; i < frag_count; i++) {
			flex_msg_t *frag;
			int flen = (int)strlen(fragments[i]);

			frag = flex_msg_create(flex, msg->capcode, msg->msg_type,
					       fragments[i], flen);
			free(fragments[i]);

			if (!frag)
				continue;

			/* Copy per-message parameters from original */
			frag->speed = msg->speed;
			frag->modulation_type = msg->modulation_type;
			flex_msg_set_polarity(frag, msg->polarity);
			frag->priority = msg->priority;
			frag->is_temp_group = msg->is_temp_group;
			frag->temp_delivery_slot = msg->temp_delivery_slot;
			memcpy(frag->source_id, msg->source_id, sizeof(frag->source_id));
			frag->short_msg_type = msg->short_msg_type;
			frag->short_msg_source = msg->short_msg_source;
			frag->short_msg_number = msg->short_msg_number;
			frag->short_msg_r = msg->short_msg_r;
			frag->blocking_length = msg->blocking_length;
			frag->hex_display_rtl = msg->hex_display_rtl;
			frag->hex_header_msg = msg->hex_header_msg;
			frag->hex_status_info = msg->hex_status_info;
			frag->mail_drop = msg->mail_drop;
			frag->phase = msg->phase;
			frag->fragment_tx_phase = msg->fragment_tx_phase; /* -1 until initial is sent */
			frag->secure_subtype = msg->secure_subtype;
			frag->sysmsg_method = msg->sysmsg_method;
			frag->numbered_r = msg->numbered_r;
			frag->secure_encoding = msg->secure_encoding;

			/* Copy retransmission parameters from original.
			 * retransmit_count/retransmit_max are authoritative
			 * on the first fragment (index 0); other fragments
			 * inherit the values for reference but the scheduler
			 * only checks/updates the first fragment. */
			frag->retransmit_max = msg->retransmit_max;
			frag->retransmit_interval = msg->retransmit_interval;
			frag->send_delay = msg->send_delay;
			frag->next_send_frame = msg->next_send_frame;

			/* Set fragmentation state */
			frag->fragment_index = i;
			frag->total_fragments = frag_count;
			frag->retrieval_num = ret_num;
			/* Store whole-message signature on initial fragment */
			if (i == 0)
				frag->precomputed_sig = msg->precomputed_sig;
			if (i == frag_count - 1)
				pages_move(&frag->page, &msg->page, frag);
		}

		/* Destroy the original (now replaced by fragments) */
		flex_msg_destroy(msg);
	}
}

/* Forward declaration — defined after flex_setup_frame_buffers */
static int flex_get_phase_count(int bitrate, int modulation_type);

/*
 * Set up the split sync/data buffers for a frame.
 *
 * Per ARIB STD-43A Section 3.2, the S1 sync (BS1 + A + B + A_inv) and FIW
 * are ALWAYS transmitted at 1600 baud / 2-FSK, regardless of the frame's
 * data speed.  The DSP consumes sync_buffer first at 1600/2FSK, then
 * switches to the target speed for frame_buffer (S2 + DATA).
 *
 * For 1600 baud frames, the target speed is still 1600/2FSK (no actual
 * speed change, but the split is maintained for consistency).
 */
static void flex_setup_frame_buffers(flex_t *flex,
				     const flex_frame_params_t *params,
				     const flex_frame_msg_t *msgs, int msg_count,
				     int *msgs_packed, int *error)
{
	size_t sync_len, data_len;

	/* Sync portion: S1 + FIW → sync_buffer (always 18 bytes at 1600/2FSK) */
	sync_len = flex_encode_sync(params, flex->sync_buffer,
				    sizeof(flex->sync_buffer));
	flex->sync_buffer_length = (int)sync_len;
	flex->sync_buffer_pos = 0;

	/* Hard check: sync must be exactly 18 bytes */
	if (sync_len != 18) {
		LOGP_CHAN(DFLEX, LOGL_ERROR,
			  "FATAL: sync size mismatch! got=%zu expected=18 — SYNC LOSS\n",
			  sync_len);
	}

	/* Data portion: S2 + interleaved phase data → frame_buffer */
	data_len = flex_encode_data(msgs, msg_count, params,
				    flex->frame_buffer,
				    sizeof(flex->frame_buffer),
				    msgs_packed, error);
	flex->frame_buffer_length = (int)data_len;
	flex->frame_buffer_pos = 0;

	/* Hard frame size check.
	 * A FLEX frame is a fixed number of bits per speed/modulation.
	 * If the data portion size is wrong, the pager loses sync.
	 * Expected: S2 + DATA (88 words × 4 bytes × num_phases)
	 * S2 size: (2*bs2_bits + 32 + 7) / 8
	 *   bs2_bits: 4 (1600), 24 (3200), 64 (6400) */
	{
		int nph = flex_get_phase_count(params->bitrate, params->modulation_type);
		int bs2_bits = (params->bitrate == 6400) ? 64
			     : (params->bitrate == 3200) ? 24 : 4;
		size_t s2_expect = (size_t)(2 * bs2_bits + 32 + 7) / 8;
		size_t data_expect = s2_expect + (size_t)(FLEX_WORDS_PER_FRAME * nph * 4);
		if (data_len != data_expect) {
			LOGP_CHAN(DFLEX, LOGL_ERROR,
				  "FATAL: data size mismatch! got=%zu expected=%zu "
				  "(speed=%d mod=%d phases=%d) — SYNC LOSS\n",
				  data_len, data_expect,
				  params->bitrate, params->modulation_type, nph);
		}
	}

	/* Target speed for the data portion */
	flex->frame_target_speed = params->bitrate;
	flex->frame_target_mod_type = params->modulation_type;

	/* Start DSP at 1600/2FSK for the sync portion */
	dsp_set_speed(flex, 1600, FLEX_MOD_2FSK);

	LOGP_CHAN(DDSP, LOGL_DEBUG,
		  "Frame buffers: sync=%d bytes (1600/2fsk), data=%d bytes (%d/%s).\n",
		  (int)sync_len, (int)data_len,
		  params->bitrate,
		  (params->modulation_type == FLEX_MOD_4FSK) ? "4fsk" : "2fsk");
}

/* Map (bitrate, modulation_type) → phase count per ARIB STD-43A:
 *   A1 (1600bps, 2FSK) → 1 phase
 *   A2 (3200bps, 2FSK) → 2 phases (A, C)
 *   A3 (3200bps, 4FSK) → 2 phases (A, C) — 1600 baud × 4 levels
 *   A4 (6400bps, 4FSK) → 4 phases (A, B, C, D) — 3200 baud × 4 levels */
static int flex_get_phase_count(int bitrate, int modulation_type)
{
	if (bitrate >= 6400 && modulation_type == FLEX_MOD_4FSK)
		return 4;  /* A4 */
	if (bitrate >= 3200 && modulation_type == FLEX_MOD_4FSK)
		return 2;  /* A3: phases A+C packed into 4-level symbols */
	if (bitrate >= 3200)
		return 2;  /* A2 */
	return 1;  /* A1 */
}

/* Map user-facing phase letter to internal phase index.
 *
 * User phase values: A=0, B=1, C=2, D=3 (matching the standard names).
 * Internal phase indices are 0..num_phases-1.
 *
 * At 6400/4FSK (4 phases): A=0, B=1, C=2, D=3 — direct mapping.
 * At 3200 (2 phases): phases are A and C (not A and B).
 *   So user A=0 → index 0, user C=2 → index 1.
 *   User B=1 or D=3 are invalid for 2-phase modes → clamp to 0.
 *
 * Returns internal phase index (0..num_phases-1). */
static int flex_map_phase(int user_phase, int num_phases)
{
	if (user_phase < 0)
		return 0;
	if (num_phases >= 4)
		return user_phase % 4;
	if (num_phases == 2) {
		/* 3200 bps: phases A(0) and C(2) */
		if (user_phase == 2 || user_phase == 3)
			return 1;  /* C or D → internal index 1 (=phase C) */
		return 0;          /* A or B → internal index 0 (=phase A) */
	}
	return 0;  /* single phase */
}

/* Returns 1 if next_send_frame is at or before current_frame (both counted since 1970). */
static inline int frame_is_eligible(uint32_t next_send_frame, uint32_t current_frame)
{
	return next_send_frame <= current_frame;
}

/* Check whether a message type carries R/N flags and thus supports
 * message-level retransmission.
 *
 * Types with R/N: alpha (V=101), hex/binary (V=110), secure (V=000),
 *                 numbered numeric (V=111), numbered special (V=111 S=1).
 * Types without:  tone, standard numeric, special format numeric,
 *                 short instruction, short message. */
static int flex_msg_supports_retransmit(enum flex_msg_type type)
{
	switch (type) {
	case FLEX_MSG_TYPE_ALPHA:
	case FLEX_MSG_TYPE_HEX:
	case FLEX_MSG_TYPE_SECURE:
	case FLEX_MSG_TYPE_NUMBERED_NUM:
	case FLEX_MSG_TYPE_NUMBERED_SPECIAL:
		return 1;
	default:
		return 0;
	}
}

/* The message types of the Message Numbering service (STD-43A 8.4 (2) (a)): the
 * numbered short message (t=10), numbered numeric, HEX/binary and alphanumeric
 * messages.  Secure messages are not numbered (8.4 (2) (c)). */
static int flex_msg_numbered(const flex_msg_t *m)
{
	switch (m->msg_type) {
	case FLEX_MSG_TYPE_ALPHA:
	case FLEX_MSG_TYPE_HEX:
	case FLEX_MSG_TYPE_NUMBERED_NUM:
	case FLEX_MSG_TYPE_NUMBERED_SPECIAL:
		return 1;
	case FLEX_MSG_TYPE_SHORT:
		return m->short_msg_type == FLEX_SMSG_TYPE_NUMBERED;
	default:
		return 0;
	}
}

/* The lowest number that no message of the address in progress on the polarity
 * has (numbered and still queued: fragments to go, retransmissions, messages of
 * the frame being built), apart from avoid (-1: none). */
static int flex_free_number(flex_t *flex, const flex_msg_t *msg, int avoid)
{
	int used[64] = {0};
	flex_msg_t *m;
	int n;

	if (avoid >= 0 && avoid < 64)
		used[avoid] = 1;

	for (m = flex->msg_list; m; m = m->next) {
		if (m != msg && m->capcode == msg->capcode &&
		    pol_index(m->polarity) == pol_index(msg->polarity) &&
		    m->assigned_n >= 0)
			used[m->assigned_n & 0x3F] = 1;
	}

	for (n = 0; n < 64; n++) {
		if (!used[n])
			return n;
	}

	return 0;
}

/* Message number N and retrieval flag R of a message at its first transmission
 * (STD-43A 8.4, 3.10.1.1 to 3.10.1.4 N and R).  Message numbering is a service
 * of the network:
 *   - numbering: the numbered types of an address take one sequence of numbers,
 *     from 0 up to the largest number of the network, then 0 again, with R=1
 *     (R=0 only on retransmission, 4.3.7.6, and when asked for with r=0);
 *   - no numbering (--no-message-numbering): R=0;
 *   - a message the network does not number (no numbering, a secure message, a
 *     group message of a temporary address) takes the lowest number no message
 *     of the address in progress has, and with numbering not the next number of
 *     the sequence either, so that its fragments are told apart (3.10.1.2 to
 *     3.10.1.4 N, last sentence): 0 when the address has none in progress;
 *   - a HEX/binary header message (H=1) and the data message after it share the
 *     number (3.10.1.2 H);
 *   - msgnum= gives the number, the sequence goes on from it.
 * Tone, numeric, short numeric and source messages have no number and leave the
 * sequence alone.  The other fragments of the message take the number.
 * Returns R. */
static int flex_assign_number(flex_t *flex, flex_msg_t *msg, uint32_t abs_frame)
{
	flex_tx_polarity_t *pol = &flex->tx_pol[pol_index(msg->polarity)];
	int numbering = !flex->no_message_numbering;
	int numbered = flex_msg_numbered(msg) && !msg->is_temp_group;
	int header_slot = -1;
	int n = 0, r = 0, i;
	flex_msg_t *m;

	if (msg->msg_type == FLEX_MSG_TYPE_HEX && !msg->hex_header_msg) {
		for (i = 0; i < FLEX_HEADER_N_SLOTS; i++) {
			if (pol->header_n[i].active && pol->header_n[i].capcode == msg->capcode) {
				header_slot = i;
				break;
			}
		}
	}

	if (msg->numbered_msgnum >= 0) {
		n = msg->numbered_msgnum;
		r = (numbering && numbered && msg->numbered_r) ? 1 : 0;
		if (numbering && numbered)
			flex_n_counter_set(pol, msg->capcode, abs_frame, (uint8_t)n);
	} else if (header_slot >= 0) {
		n = pol->header_n[header_slot].n;
		r = (numbering && msg->numbered_r) ? 1 : 0;
		pol->header_n[header_slot].active = 0;
	} else if (numbering && numbered) {
		n = flex_n_counter_get(pol, msg->capcode, abs_frame, flex->max_message_number);
		r = msg->numbered_r ? 1 : 0;
	} else if (msg->msg_type == FLEX_MSG_TYPE_SECURE || flex_msg_numbered(msg)) {
		n = flex_free_number(flex, msg, (numbering && !msg->is_temp_group)
				     ? flex_n_counter_upcoming(pol, msg->capcode, flex->max_message_number) : -1);
		r = 0;
	}

	if (msg->msg_type == FLEX_MSG_TYPE_HEX && msg->hex_header_msg) {
		int slot = -1;

		for (i = 0; i < FLEX_HEADER_N_SLOTS && slot < 0; i++) {
			if (pol->header_n[i].active && pol->header_n[i].capcode == msg->capcode)
				slot = i;
		}
		for (i = 0; i < FLEX_HEADER_N_SLOTS && slot < 0; i++) {
			if (!pol->header_n[i].active)
				slot = i;
		}
		if (slot < 0)
			slot = 0;
		pol->header_n[slot].capcode = msg->capcode;
		pol->header_n[slot].n = n;
		pol->header_n[slot].active = 1;
	}

	msg->assigned_n = n;

	if (msg->total_fragments > 1) {
		for (m = flex->msg_list; m; m = m->next) {
			if (m != msg && m->total_fragments == msg->total_fragments &&
			    m->retrieval_num == msg->retrieval_num && m->capcode == msg->capcode &&
			    pol_index(m->polarity) == pol_index(msg->polarity))
				m->assigned_n = n;
		}
	}

	return r;
}

/*
 * Fragment queue helpers for retransmission.
 *
 * Fragments of the same message share the same retrieval_num (N) and are
 * linked as consecutive flex_msg_t nodes in the queue with incrementing
 * fragment_index (0 through total_fragments-1).
 *
 * All fragments inherit the same polarity, phase, speed, and modulation
 * type from the original message, ensuring the entire fragment stream
 * is transmitted consistently on the same channel parameters.
 */

/* A fragment of the same message as ref: the same pager (capcode), polarity, retrieval number and number of
 * fragments. The retrieval number alone is not enough: each polarity counts its own from 0, and the counter
 * wraps at 64, so two fragmented messages in the queue may share it */
static int flex_same_fragmented_message(const flex_msg_t *m, const flex_msg_t *ref)
{
	return m->total_fragments == ref->total_fragments &&
	       m->retrieval_num == ref->retrieval_num &&
	       m->capcode == ref->capcode &&
	       pol_index(m->polarity) == pol_index(ref->polarity);
}

/* Find the first fragment (fragment_index == 0) of the message of ref
 * in the queue.  Returns NULL if not found. */
static flex_msg_t *flex_find_first_fragment(flex_t *flex, const flex_msg_t *ref)
{
	flex_msg_t *m;

	for (m = flex->msg_list; m; m = m->next) {
		if (flex_same_fragmented_message(m, ref) && m->fragment_index == 0)
			return m;
	}
	return NULL;
}

/* Find the next fragment (fragment_index == current + 1) of the same
 * message in the queue.  Returns NULL if not found. */
static flex_msg_t *flex_find_next_fragment(flex_t *flex, flex_msg_t *msg)
{
	flex_msg_t *m;
	int next_idx = msg->fragment_index + 1;

	if (next_idx >= msg->total_fragments)
		return NULL;

	for (m = flex->msg_list; m; m = m->next) {
		if (flex_same_fragmented_message(m, msg) && m->fragment_index == next_idx)
			return m;
	}
	return NULL;
}

/* Destroy all fragments of the message of ref (ref included). Walks the queue and removes every fragment of the
 * same message (flex_same_fragmented_message): the fields are copied first, ref itself is one of them */
static void flex_destroy_all_fragments(flex_t *flex, const flex_msg_t *ref)
{
	flex_msg_t key = *ref;
	flex_msg_t *m, *next;

	for (m = flex->msg_list; m; m = next) {
		next = m->next;
		if (flex_same_fragmented_message(m, &key))
			flex_msg_destroy(m);
	}
}

const flex_msg_t *flex_msg_state(const flex_msg_t *msg)
{
	return (msg->total_fragments > 1) ? flex_find_first_fragment(msg->flex, msg) : msg;
}

int flex_msg_under_way(const flex_msg_t *msg)
{
	const flex_msg_t *m = msg->flex->msg_list;

	if (!flex_msg_state(msg))
		return 1;
	/* the head of the queue, in one of its four passes */
	if (!msg->flex->network_mode)
		return msg->flex->state == FLEX_STATE_MESSAGE && msg->flex->idle_count > 0 &&
		       (m == msg || (msg->total_fragments > 1 && flex_same_fragmented_message(m, msg)));
	if (msg->total_fragments <= 1)
		return 0;
	for (m = msg->flex->msg_list; m; m = m->next) {
		if (flex_same_fragmented_message(m, msg) && m->fragment_sent)
			return 1;
	}
	return 0;
}

void flex_msg_cancel(flex_msg_t *msg)
{
	if (msg->total_fragments > 1)
		flex_destroy_all_fragments(msg->flex, msg);
	else
		flex_msg_destroy(msg);
}

/*
 * Post-transmission lifecycle: decide whether to retain a message for
 * retransmission or destroy it.
 *
 * For non-fragmented messages:
 * - Message types without R/N flags: always destroy immediately.
 * - retransmit_max == 0: no retransmissions configured, destroy.
 * - retransmit_count >= retransmit_max: all retransmissions done, destroy.
 * - Otherwise: increment retransmit_count, schedule next send, retain.
 *
 * For fragmented messages (total_fragments > 1):
 * - retransmit_count/retransmit_max are tracked on the first fragment
 *   (fragment_index == 0); other fragments inherit the state.
 *
 * - First fragment (index 0): special case — it is the only fragment
 *   initially eligible for transmission.  After it is sent, the next
 *   fragment (index 1) becomes immediately eligible via next_send_frame.
 *   The first fragment also holds the authoritative retransmit_count.
 *
 * - Non-last fragments (index 1..N-2): after transmission, make the
 *   next fragment eligible immediately (next_send_frame = current).
 *   If retransmission is configured, keep the fragment but mark it
 *   ineligible until the retransmission cycle restarts from fragment 0.
 *
 * - Last fragment (index N-1): special case — completing the last
 *   fragment finishes one full pass of the fragment stream.  If
 *   retransmissions remain, increment retransmit_count on the first
 *   fragment, schedule its next_send_frame for the retransmission
 *   interval, and mark all non-first fragments ineligible.  If done,
 *   destroy all fragments.
 *
 * The transmission interval between consecutive fragments must not
 * exceed 32 Frames (or 128 when channel is shared).  The
 * immediate-eligibility chaining (next_send_frame = current_abs)
 * ensures fragments go out in consecutive eligible frames, well within
 * the interval limit.
 */
static void flex_post_transmit(flex_t *flex, flex_msg_t *msg,
			       uint32_t current_abs_frame)
{
	pages_sent(&msg->page);

	/* Message types without R/N: always destroy, logged as the others (every message ends with TX_COMPLETE) */
	if (!flex_msg_supports_retransmit(msg->msg_type)) {
		LOGP(DFLEX, LOGL_INFO,
		     "TX_COMPLETE: capcode=%" PRIu64 "%s type=%s total_tx=1\n",
		     msg->capcode, flex_grp_tag(msg->temp_delivery_slot),
		     flex_msg_type_name(msg->msg_type));
		flex_msg_destroy(msg);
		return;
	}

	/* --- Non-fragmented message path --- */
	if (msg->total_fragments <= 1) {
		if (msg->retransmit_max == 0 || msg->retransmit_count >= msg->retransmit_max) {
			LOGP(DFLEX, LOGL_INFO,
			     "TX_COMPLETE: capcode=%" PRIu64 "%s type=%s N=%d total_tx=%d\n",
			     msg->capcode, flex_grp_tag(msg->temp_delivery_slot),
			     flex_msg_type_name(msg->msg_type),
			     msg->assigned_n, 1 + msg->retransmit_count);
			flex_msg_destroy(msg);
			return;
		}

		/* Retain for retransmission */
		msg->retransmit_count++;
		msg->next_send_frame = current_abs_frame + (uint32_t)msg->retransmit_interval;
		flex_scheduler_system_frame(msg);

		LOGP(DFLEX, LOGL_INFO,
		     "TX_RETRANSMIT: capcode=%" PRIu64 "%s type=%s N=%d count=%d/%d next_frame=%u\n",
		     msg->capcode, flex_grp_tag(msg->temp_delivery_slot),
		     flex_msg_type_name(msg->msg_type),
		     msg->assigned_n, msg->retransmit_count, msg->retransmit_max,
		     msg->next_send_frame % 1920);
		return;
	}

	/* --- Fragmented message path --- */

	/* Mark this fragment as transmitted */
	msg->fragment_sent = 1;

	/* Look up the first fragment to get authoritative retransmission state */
	{
		flex_msg_t *first = flex_find_first_fragment(flex, msg);

		/* Non-last fragment */
		if (msg->fragment_index < msg->total_fragments - 1) {
			flex_msg_t *next_frag = flex_find_next_fragment(flex, msg);
			if (next_frag)
				next_frag->next_send_frame = current_abs_frame;

			if (!first || first->retransmit_max == 0) {
				flex_msg_destroy(msg);
			} else {
				/* Retransmission configured — keep fragment.
				 * fragment_sent guard handles ordering on next cycle. */
			}
			return;
		}

		/* Last fragment transmitted */

		if (!first) {
			/* First fragment already destroyed (normal when
			 * retransmit_max == 0). Clean up remaining fragments. */
			LOGP(DFLEX, LOGL_INFO,
			     "TX_COMPLETE: capcode=%" PRIu64 "%s type=%s total_tx=1 (fragmented, %d frags)\n",
			     msg->capcode, flex_grp_tag(msg->temp_delivery_slot),
			     flex_msg_type_name(msg->msg_type),
			     msg->total_fragments);
			flex_destroy_all_fragments(flex, msg);
			return;
		}

		if (first->retransmit_max == 0 ||
		    first->retransmit_count >= first->retransmit_max) {
			/* All retransmissions done — destroy all fragments */
			LOGP(DFLEX, LOGL_INFO,
			     "TX_COMPLETE: capcode=%" PRIu64 "%s type=%s N=%d total_tx=%d (fragmented, %d frags)\n",
			     msg->capcode, flex_grp_tag(msg->temp_delivery_slot),
			     flex_msg_type_name(msg->msg_type),
			     first->assigned_n, 1 + first->retransmit_count,
			     msg->total_fragments);
			flex_destroy_all_fragments(flex, msg);
			return;
		}

		/* Retransmissions remain — increment count on first fragment,
		 * schedule next send on first fragment only.
		 * Reset fragment_sent flags and fragment_tx_phase so the
		 * ordering guard enforces sequential transmission again
		 * and the initial fragment re-establishes the TX phase. */
		first->retransmit_count++;
		first->fragment_sent = 0;
		first->fragment_tx_phase = -1; /* re-establish on next initial TX */
		first->next_send_frame = current_abs_frame + (uint32_t)first->retransmit_interval;
		flex_scheduler_system_frame(first);

		{
			flex_msg_t *frag;
			for (frag = flex->msg_list; frag; frag = frag->next) {
				if (flex_same_fragmented_message(frag, msg) &&
				    frag->fragment_index > 0) {
					frag->next_send_frame = first->next_send_frame;
					frag->fragment_sent = 0;
					frag->fragment_tx_phase = -1;
				}
			}
		}

		LOGP(DFLEX, LOGL_INFO,
		     "TX_RETRANSMIT: capcode=%" PRIu64 "%s type=%s N=%d count=%d/%d next_frame=%u (fragmented, %d frags)\n",
		     msg->capcode, flex_grp_tag(msg->temp_delivery_slot),
		     flex_msg_type_name(msg->msg_type),
		     first->assigned_n, first->retransmit_count, first->retransmit_max,
		     first->next_send_frame % 1920, msg->total_fragments);
	}
}

/* Compute which phase should carry SSID1 for a given frame.
 *
 * 6400bps/4-phase: SSID1 rotates A→B→C→D per frame (frame % 4).
 * 3200bps/2-phase: phases a,b → phase A; phases c,d → phase C.
 *   So frame%4 in {0,1} → phase 0 (A), frame%4 in {2,3} → phase 1 (C).
 * 1600bps/1-phase: always phase 0 (A).
 *
 * Returns the phase index (0-based) that should carry SSID1.
 * SSID2 follows the same rotation pattern. */
static int flex_ssid_phase(uint32_t frame, int num_phases)
{
	int slot = (int)(frame % 4);
	switch (num_phases) {
	case 4:  return slot;			/* A=0, B=1, C=2, D=3 */
	case 2:  return (slot < 2) ? 0 : 1;	/* A=0 for 0,1; C=1 for 2,3 */
	default: return 0;			/* single phase */
	}
}

/* Compute BIW word count from frame params.
 * Returns 1–4 (BIW1 + up to 3 extra BIW words).
 *
 * Must match the encoder's inline BIW computation in
 * flex_encode_frame_multi() for consistency between the
 * scheduler's capacity estimate and the actual encoded frame. */
static int flex_compute_biw_count(const flex_frame_params_t *params)
{
	/* When the carousel has filled biw_selected, use it directly. */
	if (params->biw_selected_n > 0)
		return 1 + params->biw_selected_n;

	/* Fallback for single-shot mode or when carousel hasn't run. */
	int extra = 0;

	if (params->biw_ssid1)
		extra++;
	if (params->biw_ssid2 && params->frame <= 3)
		extra++;
	if (params->biw_datetime)
		extra += 2; /* Date + Time */
	if (params->biw_sysinfo)
		extra++;
	if (params->sysmsg_a_type >= 0 && params->sysmsg_a_type <= 3)
		extra++;
	if (params->chan_setup_enabled && params->frame <= 3)
		extra++;
	if (extra > 3)
		extra = 3;

	return 1 + extra;
}

/* Compute available message words for a specific phase.
 *
 * Builds the exact params that the encoder will see for this phase
 * (SSID/timezone/sysmsg rotate across phases), then computes BIW count
 * via flex_compute_biw_count() — the same function the encoder uses —
 * ensuring scheduler and encoder agree exactly.
 *
 * phase_idx: 0-based phase index
 * num_phases: total phases (1, 2, or 4)
 * params: frame-level params (with all BIW fields populated)
 *
 * Returns available words for message content (addr + vec + body). */
static int flex_phase_capacity(const flex_frame_params_t *params,
			       int phase_idx, int num_phases)
{
	flex_frame_params_t pp = *params;
	int ssid_phase = flex_ssid_phase(params->frame, num_phases);
	int biw_count;
	int cap;

	/* SSID1/SSID2 only in the designated phase */
	if (phase_idx != ssid_phase) {
		pp.biw_ssid1 = 0;
		pp.biw_ssid2 = 0;
	}

	/* SysInfo BIW101 — only one per phase per spec.
	 * System message BIW101 (A=0000~0011) follows SSID rotation.
	 * SysInfo BIW101 (A=0100) also follows SSID rotation. */
	if (phase_idx != ssid_phase) {
		pp.sysmsg_a_type = -1;
		/* Remove BIW101 types from selection for non-SSID phases */
		int new_n = 0;
		for (int bi = 0; bi < pp.biw_selected_n; bi++) {
			if (pp.biw_selected[bi] == BIW_SYSINFO_TZ ||
			    pp.biw_selected[bi] == BIW_SYSINFO_MSG ||
			    pp.biw_selected[bi] == BIW_CHAN_SETUP)
				continue;
			pp.biw_selected[new_n++] = pp.biw_selected[bi];
		}
		pp.biw_selected_n = new_n;
	}

	/* Channel setup BIW only in SSID phase */
	if (phase_idx != ssid_phase)
		pp.chan_setup_enabled = 0;

	/* Date/Time BIW rotation across phases.
	 * TODO: implement proper T1/T2/T3 rotation for multi-phase.
	 * Currently all phases emit date+time — conservative (over-counts
	 * BIW, under-counts capacity) but safe. */

	biw_count = flex_compute_biw_count(&pp);
	cap = flex_subframe_words(params->num_transmissions) - biw_count;

	/* Reserve 1 word for system message vector at end of VF
	 * (method (b)) — only in the phase carrying BIW101 */
	if (phase_idx == ssid_phase &&
	    pp.sysmsg_a_type >= 0 && pp.sysmsg_a_type <= 3)
		cap--;

	return cap;
}

/* Estimate total word cost for a queued message (address + vector + body).
 * Mirrors estimate_msg_words() logic in frame.c but operates on flex_msg_t
 * directly (queue entry struct) rather than flex_frame_msg_t (encoder input).
 * Returns total words needed, or -1 if the message is invalid.
 *
 * Address/vector overhead:
 *   Short address (capcode ≤ 1,933,312): 1 addr + 1 vector word
 *   Long address  (capcode ≥ 2,101,249): 2 addr + 2 vector words
 *   Temp address delivery: 1 addr + 1 vector word
 *   Tone-only: address words only (no vector, no body)
 *
 * For long addresses, body word count is reduced by 1 because body[0]
 * is absorbed into the second vector word (Vy). */
static int flex_estimate_msg_cost(const flex_msg_t *msg)
{
	int is_long = (msg->capcode >= FLEX_LONG_ADDR_MIN
		       && msg->temp_delivery_slot < 0);
	int aw = is_long ? 2 : 1;
	int vw, bw;
	size_t len;

	if (msg->msg_type == FLEX_MSG_TYPE_TONE)
		return aw; /* address only, no vector, no body */

	vw = is_long ? 2 : 1;

	/* Estimate body words based on message type and length.
	 * Same formulas as estimate_msg_words() in frame.c. */
	len = (msg->data_length > 0) ? (size_t)msg->data_length : 0;

	switch (msg->msg_type) {
	case FLEX_MSG_TYPE_INSTRUCTION:
	case FLEX_MSG_TYPE_SHORT:
		bw = 0; /* vector word only */
		break;

	case FLEX_MSG_TYPE_ALPHA: {
		if (len == 0)
			return -1;
		{
			int is_continuation = (msg->total_fragments > 1 &&
					       msg->fragment_index > 0);
			if (is_continuation)
				bw = 1 + (int)((len + 2) / 3);
			else
				bw = 1 + (int)((len + 2 + 2) / 3);
		}
		break;
	}

	case FLEX_MSG_TYPE_NUMERIC: {
		if (len == 0)
			return -1;
		int bits_needed = (int)len * 4 + 2;
		bw = (bits_needed + 20) / 21;
		if (bw > FLEX_MAX_MSG_WORDS_NUMERIC)
			bw = FLEX_MAX_MSG_WORDS_NUMERIC;
		if (bw < 1)
			bw = 1;
		break;
	}

	case FLEX_MSG_TYPE_HEX: {
		if (len == 0)
			return -1;
		int is_continuation = (msg->total_fragments > 1 &&
				       msg->fragment_index > 0);
		int hdr_words = is_continuation ? 1 : 2;
		int is_last_frag = (msg->total_fragments <= 1 ||
				    msg->fragment_index == msg->total_fragments - 1);
		bw = hdr_words + flex_binary_data_words(msg->data, (int)len,
				msg->blocking_length ? msg->blocking_length : 16,
				is_last_frag);
		break;
	}

	case FLEX_MSG_TYPE_SECURE: {
		if (len == 0)
			return -1;
		if (msg->secure_encoding == 1) {
			/* Binary encoding: same as hex */
			/* one header word in every fragment, 1-bit characters */
			int is_last_frag = (msg->total_fragments <= 1 ||
					    msg->fragment_index == msg->total_fragments - 1);
			bw = 1 + flex_binary_data_words(msg->data, (int)len, 1,
							is_last_frag);
		} else {
			/* Alpha encoding */
			/* no signature slot in secure alphanumeric */
			bw = 1 + (int)((len + 2) / 3);
		}
		break;
	}

	case FLEX_MSG_TYPE_SPECIAL_NUM: {
		if (len == 0)
			return -1;
		int bits_needed = (int)len * 4 + 2;
		bw = (bits_needed + 20) / 21;
		if (bw > FLEX_MAX_MSG_WORDS_NUMERIC)
			bw = FLEX_MAX_MSG_WORDS_NUMERIC;
		if (bw < 1)
			bw = 1;
		break;
	}

	case FLEX_MSG_TYPE_NUMBERED_NUM:
	case FLEX_MSG_TYPE_NUMBERED_SPECIAL: {
		if (len == 0)
			return -1;
		/* ceil((len*4+10)/21) — 10-bit header (K5K4 + N + R + S) */
		int bits_needed = (int)len * 4 + FLEX_NUM_NUMBERED_SKIP_BITS;
		bw = (bits_needed + 20) / 21;
		if (bw > FLEX_MAX_MSG_WORDS_NUMERIC)
			bw = FLEX_MAX_MSG_WORDS_NUMERIC;
		if (bw < 1)
			bw = 1;
		break;
	}

	default:
		return -1;
	}

	/* Long address: body[0] absorbed into Vy */
	if (is_long && bw > 0)
		bw--;

	return aw + vw + bw;
}

/* Candidate entry for multi-message collection.
 * Built during three-pass candidate collection in the scheduler.
 * File-scope only — not exposed in headers. */
typedef struct {
	flex_msg_t      *msg;           /* pointer into msg_list */
	int              est_words;     /* estimated total word cost */
	int              addr_words;    /* 1 (short) or 2 (long) */
	int              vec_words;     /* 0 (tone), 1 (short), 2 (long) */
	int              body_words;    /* message body words */
	int              is_long;       /* 1 if capcode > 2,097,151 */
} flex_candidate_t;

/* In-flight fragment tracking entry.
 * Built by scanning the queue before candidate collection.
 * A capcode is "in-flight" if it has a fragmented message where
 * fragment_index 0 has been transmitted (assigned_n >= 0) but
 * the last fragment has not yet been transmitted.
 * Now defined in flex.h as flex_inflight_frag_t. */

/* Fragment-transmission slot: one (fragment, transmission_repeat) pair
 * to be placed in a specific subframe of a specific frame.
 * File-scope only — not exposed in headers. */
typedef struct {
	flex_msg_t      *msg;           /* pointer to the fragment in msg_list */
	int              fragment_idx;  /* 0-based fragment index */
	int              tx_repeat;     /* 1-based transmission repeat number */
	int              subframe_idx;  /* 0-based subframe index within frame */
} flex_frag_slot_t;

/* Per-frame fragment plan: which fragment-transmission pairs go into
 * this frame, and how many continuing frames have been used so far.
 * File-scope only — not exposed in headers. */
typedef struct {
	uint32_t         frame_number;          /* absolute frame number */
	int              is_collapse_aligned;   /* 1 if this is a Collapse_Aligned_Frame */
	int              is_continuing;         /* 1 if this is a Continuing_Frame (α frame) */
	int              n_frag_slots;          /* number of fragment slots placed */
	flex_frag_slot_t frag_slots[FLEX_MAX_FRAG_SLOTS]; /* max 4 subframes per frame */
	int              remaining_capacity;    /* words left after fragments for co-packing */
} flex_frame_frag_plan_t;

/* Collapse-cycle state for an in-flight fragment stream.
 * File-scope only — not exposed in headers. */
typedef struct {
	uint64_t         capcode;
	uint32_t         retrieval_num;
	int              total_fragments;
	int              next_fragment_idx;     /* next fragment to transmit */
	int              next_tx_repeat;        /* next transmission repeat (1-based) */
	int              alpha_used;            /* continuing frames used so far */
	int              alpha_max;             /* max continuing frames = 2^m - 1 */
	uint32_t         collapse_frame;        /* the Collapse_Aligned_Frame that started this burst */
} flex_collapse_frag_state_t;

/* Check if a frame is collapse-aligned for a given capcode.
 * Returns 1 if frame_number mod 2^m == assigned_frame mod 2^m.
 * When collapse <= 0, every frame is "aligned" (return 1). */
static inline int is_collapse_aligned(uint32_t frame_number,
                                      uint32_t assigned_frame,
                                      int collapse)
{
	if (collapse <= 0)
		return 1; /* no collapse — every frame is "aligned" */
	uint32_t period = 1U << collapse;
	return (frame_number % period) == (assigned_frame % period);
}

/* Scan the message queue to identify capcodes with in-flight fragmented
 * transmissions.  A capcode is "in-flight" when:
 *   - A fragment with fragment_index == 0 has been sent (assigned_n >= 0)
 *   - The last fragment (fragment_index == total_fragments - 1) has NOT
 *     been sent yet
 *
 * This is used to enforce address exclusion rules: while a fragmented
 * stream is in-flight for a capcode, no new fragmented or unfragmented
 * message for that same capcode may be transmitted (except the next
 * continuation fragment of the in-flight stream itself).
 *
 * Also tracks last_sent_abs for fragment interval checking (32/128 frames).
 *
 * Returns the number of in-flight entries written to inflight[]. */
static int flex_scan_inflight(flex_t *flex, flex_inflight_frag_t *inflight,
                              int max_inflight)
{
	int n_inflight = 0;
	flex_msg_t *m, *f;

	for (m = flex->msg_list; m && n_inflight < max_inflight; m = m->next) {
		flex_msg_t *last;
		int highest_sent_idx;
		int already_tracked;
		int k;

		/* Only interested in fragment_index==0 of multi-fragment streams */
		if (m->total_fragments <= 1)
			continue;
		if (m->fragment_index != 0)
			continue;
		/* Fragment 0 must have been transmitted at least once */
		if (m->assigned_n < 0)
			continue;

		/* Search for the last fragment and track highest sent index.
		 * Also find the most recently sent fragment to get its
		 * transmission frame for interval checking. */
		last = NULL;
		highest_sent_idx = 0;
		uint32_t latest_sent_abs = 0;
		for (f = flex->msg_list; f; f = f->next) {
			if (f->total_fragments != m->total_fragments)
				continue;
			if (f->retrieval_num != m->retrieval_num)
				continue;
			if (f->assigned_n >= 0 && f->fragment_index > highest_sent_idx) {
				highest_sent_idx = f->fragment_index;
				/* next_send_frame of a just-sent fragment is
				 * set to current_abs by post_transmit, so it
				 * approximates the frame it was sent in. */
				if (f->next_send_frame > 0)
					latest_sent_abs = f->next_send_frame;
			}
			if (f->fragment_index == m->total_fragments - 1)
				last = f;
		}

		/* If last fragment exists and has been sent, stream is complete */
		if (last && last->assigned_n >= 0)
			continue;

		/* Avoid duplicate entries for the same capcode */
		already_tracked = 0;
		for (k = 0; k < n_inflight; k++) {
			if (inflight[k].capcode == m->capcode) {
				already_tracked = 1;
				break;
			}
		}
		if (already_tracked)
			continue;

		/* Record this capcode as in-flight */
		inflight[n_inflight].capcode = m->capcode;
		inflight[n_inflight].retrieval_num = m->retrieval_num;
		inflight[n_inflight].total_fragments = m->total_fragments;
		inflight[n_inflight].last_sent_idx = highest_sent_idx;
		inflight[n_inflight].last_sent_abs = latest_sent_abs;
		inflight[n_inflight].first_sent_abs = m->next_send_frame;
		inflight[n_inflight].active = 1;
		n_inflight++;
	}

	return n_inflight;
}

/* Check if a message is excluded by fragmentation rules.
 * Returns 1 if the message should be skipped, 0 if allowed.
 *
 * Enforces the following requirements:
 *
 *  ① Once an address is used to begin transmitting a fragmented
 *     message, that same address must not be used to start a new
 *     fragmented transmission until the first has been completed.
 *
 *  ② For the duration that an address is being used to send a
 *     fragmented message, that same address must not appear more than
 *     once in any Frame to send an unfragmented message.
 *
 *  ④ The transmission interval between each fragment of the same
 *     message must be 32 Frames or less.  When the channel is shared
 *     with another system, or in the case of multiple transmission or
 *     Multi-area/Roaming channel, the interval can be 128 Frames.
 *
 *  Exception: the NEXT eligible fragment of the in-flight stream IS
 *     allowed (it must go out to maintain the fragment interval).
 *
 * interval_limit: max frames between consecutive fragments
 *   (FLEX_FRAG_INTERVAL_SINGLE=32 or FLEX_FRAG_INTERVAL_SHARED=128).
 * current_abs: current absolute frame number.
 * interval_warning: set to 1 if interval is within 4 frames of limit. */
static inline int frag_excluded(const flex_msg_t *m,
                                const flex_inflight_frag_t *inflight,
                                int n_inflight,
                                uint32_t current_abs,
                                int interval_limit,
                                int *interval_warning)
{
	int k;
	if (interval_warning)
		*interval_warning = 0;

	for (k = 0; k < n_inflight; k++) {
		if (inflight[k].capcode != m->capcode)
			continue;

		/* Same capcode has in-flight fragment stream */

		/* Is this message the next fragment of THAT stream? */
		if (m->total_fragments == inflight[k].total_fragments &&
		    m->retrieval_num == inflight[k].retrieval_num &&
		    m->fragment_index == inflight[k].last_sent_idx + 1) {
			/* Check interval: if last_sent_abs is known and
			 * the gap would exceed the limit, still allow
			 * the fragment (it MUST go out to avoid timeout)
			 * but set the warning flag. */
			if (inflight[k].last_sent_abs > 0 && current_abs > 0) {
				uint32_t gap = current_abs - inflight[k].last_sent_abs;
				if (gap > (uint32_t)interval_limit) {
					/* Interval exceeded -- fragment stream
					 * is already lost on the pager side.
					 * Still allow it so we finish the stream. */
					LOGP(DFLEX, LOGL_ERROR,
					     "Fragment interval EXCEEDED: cap=%" PRIu64
					     " ret=%u gap=%u limit=%d -- pager may have abandoned.\n",
					     m->capcode, m->retrieval_num,
					     gap, interval_limit);
				}
				if (interval_warning &&
				    gap >= (uint32_t)(interval_limit - 4))
					*interval_warning = 1;
			}
			return 0; /* allowed: this IS the continuation */
		}

		/* 4.2 (1): new fragmented message for same capcode -- blocked */
		if (m->total_fragments > 1)
			return 1;

		/* 4.2 (2): unfragmented message for same capcode -- blocked.
		 *
		 * NOTE: per 3.8.5 rule 3, the standard allows the same
		 * address to appear ONCE per frame for unfragmented messages
		 * during in-flight fragmentation.  We currently block all
		 * unfragmented messages for the same capcode, which is more
		 * restrictive than required but safe.  To relax this, the
		 * caller would need to track per-frame address usage counts
		 * and pass them here. */
		return 1;
	}
	return 0; /* capcode has no in-flight fragments -- allowed */
}

/* Leave out BIW 101 of a system message */
static void flex_drop_sysmsg(flex_frame_params_t *params)
{
	int i, n = 0;

	for (i = 0; i < params->biw_selected_n; i++) {
		if (params->biw_selected[i] != BIW_SYSINFO_MSG)
			params->biw_selected[n++] = params->biw_selected[i];
	}
	params->biw_selected_n = n;
	params->sysmsg_a_type = -1;
}

/* The system message to announce in a frame, one at most.  A later fragment has to be in the phase of the first. */
static flex_msg_t *flex_pick_sysmsg(flex_t *flex, const flex_frame_params_t *params, const flex_frame_time_t *ft,
				    flex_inflight_frag_t *inflight, int n_inflight)
{
	int num_phases = flex_get_phase_count(params->bitrate, params->modulation_type), warn;
	flex_msg_t *msg;

	for (msg = flex->msg_list; msg; msg = msg->next) {
		if (!flex_is_announced(msg) || pol_index(msg->polarity) != flex->last_tx_polarity)
			continue;
		if (msg->speed != params->bitrate || msg->modulation_type != params->modulation_type)
			continue;
		if (flex_scheduler_fit(msg, ft) == FLEX_FIT_NONE)
			continue;
		if (msg->fragment_index > 0 && msg->fragment_tx_phase >= 0 &&
		    msg->fragment_tx_phase % num_phases != flex_ssid_phase(ft->frame, num_phases))
			continue;
		if (frag_excluded(msg, inflight, n_inflight, ft->number, FLEX_FRAG_INTERVAL_SINGLE, &warn))
			continue;
		return msg;
	}
	return NULL;
}

/*
 * Network mode frame generation.
 *
 * In network mode, the transmitter runs continuously:
 * - ERS re-sync burst is emitted first as a separate event (NET_ERS → NET_FRAME)
 * - Subsequent frames are sent continuously with real-time cycle/frame
 * - Idle frames (BIW + idle fill) are sent when no messages are queued
 * - Always returns 1 (frame always available)
 */
static int flex_get_next_frame_network(flex_t *flex)
{
	flex_frame_time_t ft;
	flex_frame_params_t params;
	flex_msg_t *msg;
	int msgs_packed = 0;
	int error = 0;
	size_t len;
	flex_inflight_frag_t inflight[FLEX_MAX_INFLIGHT];
	int n_inflight = 0;

	/* === ERS streaming phase ===
	 * ERS is a standalone re-sync burst emitted before data frames.
	 * Polarity is irrelevant: each cycle contains both Ar and Ar_inv,
	 * so pagers of either polarity detect the re-sync pattern. */
	if (!flex->sched_ers_done) {
		/* First call: compute total ERS cycles */
		if (flex->ers_sent_cycles == 0 && flex->ers_total_cycles == 0) {
			if (flex->ers_cycles_override > 0)
				flex->ers_total_cycles = flex->ers_cycles_override;
			else
				flex->ers_total_cycles = flex_scheduler_ers_cycles(
					flex->collapse, 1600);
			LOGP_CHAN(DFLEX, LOGL_INFO,
				  "Network mode: starting ERS burst (%d cycles, %.1f sec at 1600 baud).\n",
				  flex->ers_total_cycles,
				  flex->ers_total_cycles * 96.0 / 1600.0);
		}

		/* Generate ERS chunk */
		if (flex->ers_sent_cycles < flex->ers_total_cycles) {
			int remaining = flex->ers_total_cycles - flex->ers_sent_cycles;
			int max_per_buf = (int)(sizeof(flex->frame_buffer) / 12);
			int chunk = remaining < max_per_buf ? remaining : max_per_buf;

			len = flex_generate_ers(flex->frame_buffer,
						sizeof(flex->frame_buffer),
						chunk);
			if (len == 0) {
				LOGP_CHAN(DFLEX, LOGL_ERROR,
					  "Network mode: failed to generate ERS chunk.\n");
				return 0;
			}

			flex->frame_buffer_length = (int)len;
			flex->frame_buffer_pos = 0;
			flex->sync_buffer_length = 0; /* ERS has no sync portion */
			flex->sync_buffer_pos = 0;
			flex->ers_sent_cycles += chunk;

			LOGP_CHAN(DFLEX, LOGL_DEBUG,
				  "Network mode: ERS chunk %d/%d cycles.\n",
				  flex->ers_sent_cycles, flex->ers_total_cycles);
			return 1;
		}

		/* ERS complete */
		LOGP_CHAN(DFLEX, LOGL_INFO,
			  "Network mode: ERS burst complete (%d cycles).\n",
			  flex->ers_total_cycles);
		flex->sched_ers_done = 1;

		/* Transition to NET_FRAME */
		if (flex->state == FLEX_STATE_NET_ERS)
			flex_new_state(flex, FLEX_STATE_NET_FRAME);
	}

	/* === Normal frame generation (ERS already sent) === */

	/* === Polarity selection (Req 1.3-1.6) ===
	 *
	 * Select which polarity to transmit this frame period.
	 * Round-robin when both have messages, single when only one,
	 * normal default when idle. */
	{
		int selected_pol;
		int normal_has = flex->tx_pol[FLEX_POL_NORMAL].msg_count > 0;
		int inverted_has = flex->tx_pol[FLEX_POL_INVERTED].msg_count > 0;
		enum flex_fit fit[FLEX_TX_POLARITIES] = { FLEX_FIT_NONE };

		/* Messages that can go in this frame, before those that cannot */
		flex_scheduler_get_time(flex, &ft);
		for (msg = flex->msg_list; msg; msg = msg->next) {
			enum flex_fit f = flex_scheduler_fit(msg, &ft);

			if (f > fit[pol_index(msg->polarity)])
				fit[pol_index(msg->polarity)] = f;
		}
		if (fit[FLEX_POL_NORMAL] || fit[FLEX_POL_INVERTED]) {
			normal_has = fit[FLEX_POL_NORMAL] && (fit[FLEX_POL_NORMAL] == FLEX_FIT_FRAME || fit[FLEX_POL_INVERTED] != FLEX_FIT_FRAME);
			inverted_has = fit[FLEX_POL_INVERTED] && (fit[FLEX_POL_INVERTED] == FLEX_FIT_FRAME || fit[FLEX_POL_NORMAL] != FLEX_FIT_FRAME);
		}

		if (flex->fixed_polarity != 0.0) {
			/* Fixed-polarity mode: always use the fixed polarity */
			selected_pol = pol_index(flex->fixed_polarity);
		} else if (normal_has && inverted_has) {
			/* Both have messages: round-robin */
			selected_pol = (flex->last_tx_polarity == FLEX_POL_NORMAL)
				? FLEX_POL_INVERTED : FLEX_POL_NORMAL;
		} else if (normal_has) {
			selected_pol = FLEX_POL_NORMAL;
		} else if (inverted_has) {
			selected_pol = FLEX_POL_INVERTED;
		} else {
			/* Neither has messages: default to normal for idle */
			selected_pol = FLEX_POL_NORMAL;
		}

		/* Apply polarity to DSP */
		dsp_set_polarity(flex, (selected_pol == FLEX_POL_INVERTED) ? -1.0 : 1.0);
		flex->last_tx_polarity = selected_pol;

		LOGP_CHAN(DFLEX, LOGL_INFO,
			  "Scheduler: polarity=%s (normal_q=%d inverted_q=%d fixed=%s)\n",
			  (selected_pol == FLEX_POL_INVERTED) ? "inverted" : "normal",
			  flex->tx_pol[FLEX_POL_NORMAL].msg_count,
			  flex->tx_pol[FLEX_POL_INVERTED].msg_count,
			  (flex->fixed_polarity != 0.0)
			  ? ((flex->fixed_polarity < 0) ? "inverted" : "normal")
			  : "none");
	}

	/* Refill scan queue if running low */
	if (flex->scan_from < flex->scan_to)
		flex_scan_or_loopback(flex);

	/* Fragment any oversized messages in the queue before selection */
	flex_fragment_queue(flex);

	/* Periodic queue stats: count pending messages by speed group */
	{
		flex_msg_t *qm;
		int q_total = 0, q1600 = 0, q3200_2 = 0, q3200_4 = 0, q6400 = 0;
		for (qm = flex->msg_list; qm; qm = qm->next) {
			q_total++;
			if (qm->speed == 6400) q6400++;
			else if (qm->speed == 3200 && qm->modulation_type == FLEX_MOD_4FSK) q3200_4++;
			else if (qm->speed == 3200) q3200_2++;
			else q1600++;
		}
		if (q_total > 0)
			LOGP_CHAN(DFLEX, LOGL_INFO,
				  "Scheduler: queue=%d (1600=%d 3200/2fsk=%d 3200/4fsk=%d 6400=%d)\n",
				  q_total, q1600, q3200_2, q3200_4, q6400);
	}

	/* Get current wall-clock cycle/frame */
	flex_scheduler_get_time(flex, &ft);

	/* Tick temp group scheduler */
	flex_tempgroup_tick(flex, ft.number);

	/* === POCSAG mixing: check if this frame slot is designated for POCSAG === */
	if (flex_scheduler_is_pocsag_slot(flex, ft.frame)) {
		/* Generate POCSAG idle batch and switch DSP to 1200 baud.
		 * POCSAG uses 512/1200/2400 baud 2-FSK. We use 1200 baud
		 * as the standard rate for mixed-mode operation. */
		len = flex_generate_pocsag_idle(flex->frame_buffer,
						sizeof(flex->frame_buffer));
		if (len == 0) {
			LOGP_CHAN(DFLEX, LOGL_ERROR,
				  "Network mode: failed to generate POCSAG idle batch.\n");
			return 0;
		}

		/* Switch DSP to POCSAG baud rate for this slot */
		dsp_set_speed(flex, 1200, FLEX_MOD_2FSK);

		flex->frame_buffer_length = (int)len;
		flex->frame_buffer_pos = 0;
		flex->sync_buffer_length = 0; /* POCSAG has no FLEX sync portion */
		flex->sync_buffer_pos = 0;
		flex->sched_last_cycle = ft.cycle;
		flex->sched_last_frame = ft.frame;
		flex->sched_last_number = ft.number;

		LOGP_CHAN(DFLEX, LOGL_DEBUG,
			  "Network mode: POCSAG idle slot C%u/F%u.\n",
			  ft.cycle, ft.frame);
		return 1;
	}

	/* Set up frame parameters — no ERS (already streamed) */
	flex_frame_params_default(&params);
	params.cycle = ft.cycle;
	params.frame = ft.frame;
	LOGP_CHAN(DFLEX, LOGL_INFO,
		  "TX: Encoding frame C%u/F%u (scheduler time)\n",
		  ft.cycle, ft.frame);
	/* FIW n flag: auto-set when ssid1 or ssid2 is configured. */
	params.roaming = flex->roaming_active ? 1 : 0;
	params.collapse = flex->collapse;
	params.chan_setup_enabled = flex->chan_setup_enabled;
	params.hack_nonstandard_decoders = flex->hack_nonstandard_decoders;
	params.bitrate = flex_scheduler_select_speed(flex, &ft, &params.modulation_type);

	/* Parameter change guard.
	 * Tick the state machine and check if we're in cooldown
	 * (force_idle = suppress message packing, send idle frames). */
	{
		uint32_t abs_frame = ft.cycle * 128 + ft.frame;
		int force_idle = 0;
		flex_scheduler_param_change_tick(flex, abs_frame, &force_idle);
		if (force_idle)
			goto send_idle;
	}

	/* Multiple transmission params (Spec Section 3.4.2) */
	params.num_transmissions = flex->num_transmissions;
	params.td_collapse = flex->td_collapse;
	if (flex->num_transmissions > 1) {
		params.subframe_index = flex_scheduler_subframe_index(
			ft.frame, flex->num_transmissions,
			flex->collapse, flex->td_collapse);
	}

	/* DSP speed is set by flex_setup_frame_buffers() or the phased
	 * encoding path — always starts at 1600/2FSK for sync_buffer,
	 * then switches to target speed for frame_buffer. */

	/* BIW SSID1/SSID2 fields */
	if (flex->biw_ssid1_enabled) {
		params.biw_ssid1 = 1;
		params.local_id = flex->ssid1_local_id;
		params.coverage_id = flex->ssid1_coverage_id;
	}
	if (flex->biw_ssid2_enabled) {
		params.biw_ssid2 = 1;
		params.country_code = flex->ssid2_country_code;
		params.tmf = flex->ssid2_tmf;
	}

	/* BIW DateTime: the carousel controls which frames get DATE/TIME.
	 * We set biw_datetime=1 so the frame encoder knows time values
	 * are available.  The carousel decides per-frame which types to emit. */
	if (flex->biw_datetime_enabled) {
		params.biw_datetime = 1;
	}

	/* BIW SysInfo: timezone/DST values for the encoder. */
	if (flex->biw_sysinfo_enabled) {
		params.biw_sysinfo = 1;
		params.biw_tz_code = flex->biw_tz_code;
		params.biw_dst = flex->biw_dst;

		/* Extended seconds (ext_sec, 3 bits, 0-7, 0.9375s steps).
		 *
		 * Standard mode: ext_sec is a configurable trim value (default 0).
		 * Direct mode: ext_sec encodes the sub-7.5s remainder of the
		 * current frame's position within the minute:
		 *   frame_in_min = (cycle*128 + frame) % 32
		 *   ext_sec = (frame_in_min % 4) * 2
		 * This gives the pager sub-second precision without needing
		 * to compute frame offsets. */
		if (flex->biw_datetime_enabled) {
			if (flex->biw_time_mode == 1) {
				/* Direct mode: compute from frame position */
				uint32_t abs_frame = ft.cycle * 128 + ft.frame;
				uint32_t frame_in_min = abs_frame % 32;
				params.biw_ext_seconds = (frame_in_min % 4) * 2;
			} else {
				/* Standard mode: use configured value */
				params.biw_ext_seconds = (uint32_t)flex->biw_ext_sec;
			}
		}
	}

	/* Scan for in-flight fragment streams */
	n_inflight = flex_scan_inflight(flex, inflight, FLEX_MAX_INFLIGHT);

	/* The system message that BIW 101 announces in this frame */
	flex_msg_t *sysmsg = flex_pick_sysmsg(flex, &params, &ft, inflight, n_inflight);
	if (sysmsg)
		params.sysmsg_a_type = (sysmsg->capcode + FLEX_SHORT_ADDR_OFFSET) & FLEX_OPER_MSG_LSB_MASK;

	/* === BIW carousel selection ===
	 * Select which BIW2/3/4 words go in this frame.
	 * The carousel tracks per-phase, per-polarity state.
	 * Output goes directly into params.biw_selected[] — the frame
	 * encoder emits exactly what the carousel chose. */
	{
		int selected_pol = flex->last_tx_polarity;
		int phase_idx = 0; /* TODO: per-phase in multi-phase mode */
		flex_biw_carousel_t *car = &flex->tx_pol[selected_pol].biw_carousel[phase_idx];
		flex_biw_config_t biw_cfg;
		int biw_types[BIW_MAX_EXTRA];
		int biw_n = 0;
		flex_biw_time_val_t biw_time_val;

		memset(&biw_cfg, 0, sizeof(biw_cfg));
		biw_cfg.ssid1_configured = flex->biw_ssid1_enabled;
		biw_cfg.ssid2_configured = flex->biw_ssid2_enabled;
		biw_cfg.biw_time_enabled = flex->biw_datetime_enabled;
		biw_cfg.timezone_configured = flex->biw_sysinfo_enabled;
		biw_cfg.chan_setup_enabled = flex->chan_setup_enabled;
		biw_cfg.roaming_active = flex->roaming_active;
		biw_cfg.has_sysmsg = (sysmsg != NULL);
		biw_cfg.time_mode = flex->biw_time_mode;

		/* queue_has_messages: only count messages that will actually
		 * be packed into THIS frame (matching speed, modulation,
		 * polarity, and frame eligibility).  If only wrong-speed
		 * messages are queued, the carousel should NOT suppress
		 * DATE/TIME — otherwise the frame has neither time nor
		 * messages, wasting airtime. */
		{
			flex_msg_t *qscan;
			int eligible_count = 0;
			for (qscan = flex->msg_list; qscan; qscan = qscan->next) {
				if (pol_index(qscan->polarity) != selected_pol)
					continue;
				if (qscan->speed != params.bitrate ||
				    qscan->modulation_type != params.modulation_type)
					continue;
				if (!frame_is_eligible(qscan->next_send_frame, ft.number))
					continue;
				eligible_count++;
				break; /* only need to know if > 0 */
			}
			biw_cfg.queue_has_messages = (eligible_count > 0) ? 1 : 0;
		}

		flex_biw_carousel_select(car, &biw_cfg,
					 ft.frame, ft.cycle,
					 ft.cycle * 128 + ft.frame,
					 biw_types, &biw_n, &biw_time_val);

		/* Copy carousel output directly into params — single source of truth. */
		params.biw_selected_n = biw_n;
		for (int bi = 0; bi < biw_n; bi++)
			params.biw_selected[bi] = biw_types[bi];
		params.carousel_biw_count = 1 + biw_n;

		/* If carousel selected any time-related BIW, fill time values. */
		if (biw_time_val.valid) {
			params.biw_hour = biw_time_val.hour;
			params.biw_minute = biw_time_val.minute;
			params.biw_second = biw_time_val.second;

			int real_year = (int)biw_time_val.year;
			if (flex->biw_retro_time)
				params.biw_year = (uint32_t)(flex_biw_equiv_year(real_year) - FLEX_BIW_DATE_YEAR_BASE);
			else
				params.biw_year = flex_biw_year_field(real_year);
			params.biw_month = biw_time_val.month;
			params.biw_day = biw_time_val.day;
		}

		/* Update carousel state after selection. */
		flex_biw_carousel_update(car, biw_types, biw_n,
					 ft.cycle * 128 + ft.frame);

		LOGP(DFLEX, LOGL_INFO,
		     "Scheduler: C%u/F%u BIW: carousel_n=%d ssid1=%d ssid2=%d capacity=%d\n",
		     ft.cycle, ft.frame, biw_n,
		     params.biw_ssid1, params.biw_ssid2,
		     FLEX_WORDS_PER_FRAME - (1 + biw_n));
	}

	/* FIW n=0 by default. Set by --roaming CLI flag. */

	/* === Multi-message candidate collection ===
	 * Collect multiple eligible messages into a candidate list,
	 * ordered by priority class and deadline.
	 *
	 * Five-pass collection:
	 *   Pass 0: Priority + pinned messages (priority=1, pinned=1)
	 *   Pass 1: Priority messages (priority=1, not pinned, non-tone)
	 *   Pass 2: Pinned-frame messages (pinned=1, not priority) — temp group
	 *           SETUP/DELIVERY with hard frame deadlines
	 *   Pass 3: Normal messages (non-tone, non-priority, non-pinned)
	 *   Pass 4: Tone-only messages (if no system message content)
	 *
	 * Within each pass, messages are insertion-sorted by composite key:
	 *   (is_fragment_continuation DESC, next_send_frame ASC)
	 */
	uint32_t current_abs = ft.number;

	/* Early carry-on computation.
	 *
	 * Must be computed BEFORE the candidate collection loop so the
	 * collapse filter can allow continuation fragments on non-collapse
	 * frames within the carry-on window.
	 *
	 * Per the spec: the 1st fragment is transmitted matching the Pager
	 * Collapse value.  The 2nd and subsequent fragments are generally
	 * sent in Frames which have continuance with the Frame in which
	 * the 1st fragment was transmitted.  The BIW1 carry-on field
	 * (0-3) tells the pager how many additional frames beyond its
	 * assigned collapse frame it should continue decoding.
	 *
	 * Per spec Rule ②: carry-on ≤ 2^m - 1 (collapse cycle - 1).
	 * Per spec: "Carry On is not allowed for multiple transmission." */
	if (flex->collapse > 0 && flex->num_transmissions <= 1 && n_inflight > 0) {
		flex_msg_t *qm;
		int max_remaining = 0;
		int sel_pol = flex->last_tx_polarity;
		for (qm = flex->msg_list; qm; qm = qm->next) {
			if (pol_index(qm->polarity) != sel_pol)
				continue;
			if (qm->speed != params.bitrate ||
			    qm->modulation_type != params.modulation_type)
				continue;
			if (qm->total_fragments > 1 &&
			    qm->fragment_index < qm->total_fragments - 1) {
				int rem = qm->total_fragments - 1 - qm->fragment_index;
				if (rem > max_remaining)
					max_remaining = rem;
			}
		}
		if (max_remaining > 0) {
			int alpha_max = (1 << flex->collapse) - 1;
			if (max_remaining > alpha_max)
				max_remaining = alpha_max;
			params.carry_on = (max_remaining > 3) ? 3 : max_remaining;
		}
	}

	/* Compute available frame capacity */

	/* Tone-only exclusion:
	 * "Tone-Only Addresses cannot be transmitted in Frames
	 * used for transmitting System Messages."  This applies
	 * when the frame contains system message content — i.e.,
	 * an Operator Messaging Address or Network Address with a
	 * message body.  Timezone-only BIW (A=0100) does NOT
	 * exclude tone-only since it carries data only in the
	 * I-field, not in MF. */
	int has_sysmsg_content = 0;
	{
		flex_msg_t *scan;
		for (scan = flex->msg_list; scan; scan = scan->next) {
			enum flex_addr_type stype;
			if (scan->speed != params.bitrate ||
			    scan->modulation_type != params.modulation_type)
				continue;
			if (!frame_is_eligible(scan->next_send_frame, current_abs))
				continue;
			stype = flex_capcode_special_type(scan->capcode);
			if (stype == FLEX_ADDR_OPER_MSG) {
				has_sysmsg_content = 1;
				break;
			}
			if (stype == FLEX_ADDR_NETWORK) {
				has_sysmsg_content = 1;
				break;
			}
		}
	}

	/* Compute phase count and per-phase capacities early — needed
	 * for candidate collection directly into per-phase lists. */
	int num_phases = flex_get_phase_count(params.bitrate, params.modulation_type);
	int pcap[FLEX_MAX_PHASES];
	flex_candidate_t phase_cands[FLEX_MAX_PHASES][FLEX_MAX_CANDIDATES];
	int phase_n_cands[FLEX_MAX_PHASES];
	int phase_est_used[FLEX_MAX_PHASES];
	{
		int p;
		for (p = 0; p < num_phases; p++) {
			pcap[p] = flex_phase_capacity(&params, p, num_phases);
			phase_n_cands[p] = 0;
			phase_est_used[p] = 0;
		}
	}

	/* Co-packing:
	 *
	 * "Other paging messages to other pagers can also exist
	 * within the same Frame that a fragmented message is being sent in."
	 *
	 * The five-pass collection inherently implements co-packing
	 * of other-capcode messages alongside fragments. Fragment
	 * continuations sort first within each priority class via
	 * the composite sort key (is_continuation DESC, deadline ASC),
	 * ensuring fragment addresses/vectors are placed before
	 * other-capcode addresses in the encoded frame. The
	 * frag_excluded() check prevents same-capcode conflicts
	 * but allows different capcodes. Remaining
	 * capacity after fragments is naturally filled with
	 * other-capcode messages as phase_est_used accumulates
	 * per phase.
	 *
	 * Per-frame independent co-packing is inherent in the
	 * frame-at-a-time architecture: each frame cycle runs the
	 * full collection fresh with phase_est_used starting at 0,
	 * and unpacked messages remain in the queue for the next
	 * frame. */

		/* Five-pass collection */
		int pass;
		for (pass = 0; pass < 5; pass++) {
			/* Build a temporary sorted list of eligible messages for this pass */
			flex_msg_t *sorted[FLEX_MAX_CANDIDATES];
			int n_sorted = 0;
			flex_msg_t *candidate;

			for (candidate = flex->msg_list; candidate; candidate = candidate->next) {
				int is_tone, m_is_cont, pos;

				/* Filter: polarity must match selected TX polarity.
				 * Each frame is transmitted on one polarity — packing
				 * a message for the wrong polarity means the target
				 * pager won't decode it. */
				if (pol_index(candidate->polarity) != flex->last_tx_polarity)
					continue;

				/* Filter: speed, modulation, eligibility */
				if (candidate->speed != params.bitrate ||
				    candidate->modulation_type != params.modulation_type)
					continue;
				if (!frame_is_eligible(candidate->next_send_frame, current_abs))
					continue;

				/* A fragment kept for its retransmission is sent again after the last one */
				if (candidate->total_fragments > 1 && candidate->fragment_sent)
					continue;

				/* Fragment ordering: skip non-first fragments whose
				 * preceding fragment hasn't been transmitted yet.
				 * This prevents both fragments from being packed
				 * into the same frame. */
				if (candidate->total_fragments > 1 && candidate->fragment_index > 0) {
					flex_msg_t *prev = NULL;
					flex_msg_t *scan;
					for (scan = flex->msg_list; scan; scan = scan->next) {
						if (flex_same_fragmented_message(scan, candidate) &&
						    scan->fragment_index == candidate->fragment_index - 1) {
							prev = scan;
							break;
						}
					}
					if (prev && !prev->fragment_sent)
						continue;
				}

				/* Debug: log fragment scheduling */
				if (candidate->total_fragments > 1) {
					LOGP(DFLEX, LOGL_INFO,
					     "Scheduler: frag candidate cap=%" PRIu64 " idx=%d/%d next_send=%u current=%u eligible=YES\n",
					     candidate->capcode, candidate->fragment_index,
					     candidate->total_fragments, candidate->next_send_frame % 1920, current_abs % 1920);
				}

				/* Temp group DELIVERY gate: don't send the delivery
				 * until all SETUPs for this slot have been transmitted
				 * (removed from queue).  This guarantees SETUP→DELIVERY
				 * ordering regardless of scheduler deferral. */
				if (candidate->temp_delivery_slot >= 0) {
					flex_msg_t *sq;
					int setups_remaining = 0;
					for (sq = flex->msg_list; sq; sq = sq->next) {
						if (sq->pinned &&
						    sq->temp_delivery_slot < 0 &&
						    sq->msg_type == FLEX_MSG_TYPE_INSTRUCTION)
							setups_remaining++;
					}
					if (setups_remaining > 0)
						continue;
				}

				/* Collapse filter.
				 *
				 * Each capcode has an assigned collapse frame; the
				 * pager only decodes frames matching its schedule.
				 *
				 * Exception 1: temp group DELIVERY uses a Temporary
				 * Address pinned to a specific frame, not by capcode.
				 *
				 * Exception 2: continuation fragments of an
				 * in-flight fragmented message are allowed on frames
				 * adjacent to the collapse frame, up to carry-on
				 * frames beyond it.  Per spec: "the 2nd and subsequent
				 * fragments are generally sent in Frames which have
				 * continuance with the Frame in which the 1st fragment
				 * was transmitted."  The BIW1 carry-on field tells the
				 * pager to keep decoding these extra frames.
				 *
				 * Without this exception, continuation fragments would
				 * be blocked until the next collapse-aligned frame,
				 * potentially exceeding the fragment interval limit
				 * (32/128 frames). */
				if (flex->collapse > 0 &&
				    candidate->temp_delivery_slot < 0 &&
				    !flex_scheduler_is_system(candidate) &&
				    !candidate->pinned) {
					flex_capcode_sched_t sched;
					uint32_t nf;
					flex_scheduler_capcode_info(candidate->capcode, &sched);
					nf = flex_scheduler_next_frame(ft.frame,
								       sched.assigned_frame,
								       flex->collapse);
					if (nf != ft.frame) {
						/* Not the assigned collapse frame.
						 * Allow if this is a continuation fragment
						 * of an in-flight stream AND we are within
						 * carry-on range of the collapse frame. */
						int is_continuation_frag = 0;
						if (candidate->total_fragments > 1 &&
						    candidate->fragment_index > 0) {
							int k;
							for (k = 0; k < n_inflight; k++) {
								if (inflight[k].capcode == candidate->capcode &&
								    candidate->total_fragments == inflight[k].total_fragments &&
								    candidate->retrieval_num == inflight[k].retrieval_num &&
								    candidate->fragment_index == inflight[k].last_sent_idx + 1) {
									is_continuation_frag = 1;
									break;
								}
							}
						}
						if (is_continuation_frag && params.carry_on > 0) {
							/* Check if we're within carry-on range
							 * of the most recent collapse frame.
							 * The carry-on value (1-3) in BIW1
							 * tells the pager to decode this many
							 * extra frames beyond its assigned
							 * collapse frame. */
							uint32_t collapse_cycle = 1U << flex->collapse;
							uint32_t target = sched.assigned_frame % collapse_cycle;
							uint32_t cur_mod = ft.frame % collapse_cycle;
							uint32_t dist;
							/* Distance from most recent collapse frame */
							if (cur_mod >= target)
								dist = cur_mod - target;
							else
								dist = collapse_cycle - target + cur_mod;
							if (dist > 0 && dist <= (uint32_t)params.carry_on) {
								LOGP(DFLEX, LOGL_DEBUG,
								     "Scheduler: allowing continuation frag cap=%" PRIu64
								     " idx=%d on non-collapse frame %u (carry-on=%d, dist=%u)\n",
								     candidate->capcode, candidate->fragment_index,
								     ft.frame, params.carry_on, dist);
							} else {
								continue; /* outside carry-on range */
							}
						} else {
							continue; /* not a continuation or no carry-on */
						}
					}
				}

				/* BIW 101 announces one system message */
				if (candidate != sysmsg && flex_is_announced(candidate))
					continue;

				/* Network address frame 0 preference.
				 *
				 * "A System Message must be initiated in Frame 0
				 * when a BIW position is open for System Messaging.
				 * If a BIW position in Frame 0 is not available,
				 * the first Frame transmitted after Frame 0 which
				 * has an available BIW position is to be used."
				 *
				 * Skip messages to Network addresses in
				 * non-frame-0 frames, unless
				 * the message has been waiting for more than one
				 * full cycle (128 frames) — safety valve to prevent
				 * starvation if frame 0 is perpetually full. */
				{
					enum flex_addr_type stype =
						flex_capcode_special_type(candidate->capcode);
					if (stype == FLEX_ADDR_NETWORK && ft.frame != 0) {
						/* a message without a delay has no frame of its own: since the hour began */
						int32_t wait = candidate->next_send_frame ?
							(int32_t)(current_abs - candidate->next_send_frame) :
							(int32_t)(current_abs % 1920);
						if (wait < 128)
							continue; /* defer to frame 0 */
						LOGP(DFLEX, LOGL_INFO,
						     "Scheduler: sysmsg capcode=%" PRIu64
						     " waited %d frames, allowing non-F0"
						     " frame %u (starvation fallback)\n",
						     candidate->capcode, wait,
						     ft.frame);
					}
				}

				/* Pass filter:
				 *   Pass 0: Priority + pinned (both flags set)
				 *   Pass 1: Priority only (priority=1, not pinned)
				 *   Pass 2: Pinned only (pinned=1, not priority)
				 *   Pass 3: Normal (not priority, not pinned, not tone)
				 *   Pass 4: Tone-only, not pinned */
				is_tone = (candidate->msg_type == FLEX_MSG_TYPE_TONE);
				{
					int is_pinned = candidate->pinned;
					int is_prio = candidate->priority;
					if (pass == 0 && !(is_prio && is_pinned))
						continue;
					if (pass == 1 && !(is_prio && !is_pinned && !is_tone))
						continue;
					if (pass == 2 && !(is_pinned && !is_prio))
						continue;
					if (pass == 3 && (is_prio || is_pinned || is_tone))
						continue;
					if (pass == 4 && (!is_tone || is_pinned))
						continue;
					if (pass == 4 && has_sysmsg_content)
						continue;
				}

				/* Fragmentation address exclusion and interval check.
				 *
				 * Same capcode can't start new fragmented TX
				 *   while one is in-flight.
				 * Same capcode can't appear for unfragmented
				 *   msg while in-flight.
				 * Fragment interval must not exceed limit
				 *   (32 frames single / 128 frames shared channel).
				 *
				 * The interval limit depends on channel sharing:
				 *   - Single system: 32 frames (1 minute equivalent)
				 *   - Shared / multiple TX / roaming: 128 frames
				 *     (4 minutes equivalent) */
				{
					int frag_interval = (flex->num_transmissions > 1 ||
							     flex->roaming_active ||
							     flex->pocsag_mix_enabled)
						? FLEX_FRAG_INTERVAL_SHARED
						: FLEX_FRAG_INTERVAL_SINGLE;
					int iw = 0;
					if (frag_excluded(candidate, inflight, n_inflight,
							  current_abs, frag_interval, &iw)) {
						LOGP(DFLEX, LOGL_DEBUG,
						     "Scheduler: skip cap=%" PRIu64 " frag_idx=%d"
						     " -- frag address exclusion\n",
						     candidate->capcode, candidate->fragment_index);
						continue;
					}
					if (iw) {
						LOGP(DFLEX, LOGL_NOTICE,
						     "Scheduler: fragment interval WARNING:"
						     " cap=%" PRIu64 " ret=%u approaching"
						     " limit (%d frames)\n",
						     candidate->capcode,
						     candidate->retrieval_num,
						     frag_interval);
					}
				}

				if (n_sorted >= FLEX_MAX_CANDIDATES)
					break;

				/* Determine if this is a fragment continuation */
				m_is_cont = 0;
				{
					int k;
					for (k = 0; k < n_inflight; k++) {
						if (inflight[k].capcode == candidate->capcode &&
						    candidate->total_fragments == inflight[k].total_fragments &&
						    candidate->retrieval_num == inflight[k].retrieval_num &&
						    candidate->fragment_index == inflight[k].last_sent_idx + 1) {
							m_is_cont = 1;
							break;
						}
					}
				}

				/* Insertion sort by (is_continuation DESC, deadline ASC) */
				pos = n_sorted;
				while (pos > 0) {
					flex_msg_t *s = sorted[pos - 1];
					int s_is_cont = 0;
					int k;
					for (k = 0; k < n_inflight; k++) {
						if (inflight[k].capcode == s->capcode &&
						    s->total_fragments == inflight[k].total_fragments &&
						    s->retrieval_num == inflight[k].retrieval_num &&
						    s->fragment_index == inflight[k].last_sent_idx + 1) {
							s_is_cont = 1;
							break;
						}
					}
					if (m_is_cont && !s_is_cont) {
						pos--;
						continue;
					}
					if (!m_is_cont && s_is_cont)
						break;
					if (candidate->next_send_frame < s->next_send_frame)
						pos--;
					else
						break;
				}
				{
					int k;
					for (k = n_sorted; k > pos; k--)
						sorted[k] = sorted[k - 1];
				}
				sorted[pos] = candidate;
				n_sorted++;
			}

			/* Add sorted candidates directly to per-phase lists.
			 * Each phase has its own capacity — no shared limit.
			 *
			 * Three additional checks applied here:
			 *
			 * (a) Address reuse limit: same capcode can
			 *     appear at most FLEX_MAX_ADDR_REUSE_PER_FRAME
			 *     times across ALL phases in one frame.
			 *
			 * (b) Soft RF phase preference: for messages with no
			 *     fixed phase assignment (m->phase < 0), when the
			 *     assigned phase is full, try to spill to an MSB
			 *     (RF-robust) phase first before LSB phases.
			 *     In 4-FSK modes, MSB phases have better noise
			 *     margin than LSB phases (see flex_phase_is_msb).
			 *
			 * (c) Per-phase AF word tracking for Low Traffic Flags:
			 *     accumulate address field words per phase so the
			 *     FIW t-field can be computed after collection. */
			{
				int i;
				/* Per-frame capcode usage counter.
				 * Tracks how many times each capcode has been
				 * packed into this frame across all phases.
				 * Simple linear scan — adequate for typical
				 * frame sizes (< 256 candidates). */
				struct { uint64_t cap; int count; } cap_usage[FLEX_MAX_CANDIDATES];
				int n_cap_usage = 0;

				/* Per-phase priority address word counter.
				 * BIW1 p field is 4 bits (0-15), so each phase can
				 * hold at most FLEX_BIW1_PRIO_MASK words of priority
				 * addresses.  A short priority address = 1 word,
				 * a long priority address = 2 words. */
				int phase_prio_words[FLEX_MAX_PHASES];
				{
					int pp;
					for (pp = 0; pp < FLEX_MAX_PHASES; pp++)
						phase_prio_words[pp] = 0;
				}

				for (i = 0; i < n_sorted; i++) {
					flex_msg_t *m = sorted[i];
					int is_long = (m->capcode >= FLEX_LONG_ADDR_MIN
						       && m->temp_delivery_slot < 0);
					int cost = flex_estimate_msg_cost(m);
					int aw, vw, bw;
					int phase_idx;
					flex_capcode_sched_t sched;

					if (cost < 0)
						continue; /* invalid message */

					/* --- address reuse check --- */
					{
						int cu;
						int usage_count = 0;
						for (cu = 0; cu < n_cap_usage; cu++) {
							if (cap_usage[cu].cap == m->capcode) {
								usage_count = cap_usage[cu].count;
								break;
							}
						}
						if (usage_count >= FLEX_MAX_ADDR_REUSE_PER_FRAME) {
							LOGP(DFLEX, LOGL_DEBUG,
							     "Scheduler: skip capcode=%" PRIu64
							     " -- address reuse limit (%d/%d per frame)\n",
							     m->capcode, usage_count,
							     FLEX_MAX_ADDR_REUSE_PER_FRAME);
							continue;
						}
					}

					/* Determine target phase */
					flex_scheduler_capcode_info(m->capcode, &sched);
					phase_idx = (int)(sched.assigned_phase % (uint32_t)num_phases);
					if (m->phase >= 0)
						phase_idx = flex_map_phase(m->phase, num_phases);

					/* Fragment phase tracking: continuation fragments
					 * must follow the phase where the initial fragment
					 * was actually transmitted.  This ensures the pager
					 * (which is listening on that phase) can reassemble
					 * the complete message.
					 *
					 * fragment_tx_phase is set by the scheduler after
					 * the initial fragment is encoded and propagated
					 * to all siblings in the same retrieval group. */
					if (m->total_fragments > 1 &&
					    m->fragment_index > 0 &&
					    m->fragment_tx_phase >= 0) {
						phase_idx = m->fragment_tx_phase % num_phases;
					}

					/* Single-phase mode: everything goes to phase 0 */
					if (num_phases == 1)
						phase_idx = 0;

					/* The message is in the phase of its BIW 101 */
					if (m == sysmsg)
						phase_idx = flex_ssid_phase(ft.frame, num_phases);

					/* Check capacity on the target phase.
					 * If full and no explicit phase override, try
					 * spillover with RF-robust phase preference.
					 *
					 * Spillover is BLOCKED for:
					 *   - Explicit phase override (m->phase >= 0):
					 *     Single Phase pager, must stay in assigned phase.
					 *   - Single-phase mode (num_phases <= 1):
					 *     nowhere to spill.
					 *   - Temp group DELIVERY (temp_delivery_slot >= 0):
					 *     pinned to specific frame, phase must match
					 *     group members' expectations.
					 *
					 * Spillover is STRONGLY DISCOURAGED for:
					 *   - Fragment continuations (total_fragments > 1,
					 *     fragment_index > 0): pager expects all
					 *     fragments on the same phase as the initial
					 *     fragment.  Only spill as last resort to
					 *     avoid starvation (fragment interval limit
					 *     fragment interval limit would be violated otherwise).
					 *   - Fragment initials (total_fragments > 1,
					 *     fragment_index == 0): sets the phase for
					 *     all subsequent fragments — should use the
					 *     capcode's assigned phase if possible. */
					if (phase_n_cands[phase_idx] >= FLEX_MAX_CANDIDATES ||
					    phase_est_used[phase_idx] + cost > pcap[phase_idx]) {
						/* Pinned messages: no spillover */
						if (m->phase >= 0 || num_phases <= 1 || m == sysmsg ||
						    m->temp_delivery_slot >= 0) {
							LOGP(DFLEX, LOGL_DEBUG,
							     "Scheduler: skip capcode=%" PRIu64
							     " est=%d words (phase %d capacity=%d"
							     " used=%d, %s)\n",
							     m->capcode, cost, phase_idx,
							     pcap[phase_idx],
							     phase_est_used[phase_idx],
							     m->temp_delivery_slot >= 0
							     ? "temp delivery pinned"
							     : m->phase >= 0
							     ? "fixed phase" : "single-phase");
							continue;
						}

						/* Fragments: must stay on the initial fragment's
						 * assigned phase.  If fragment_tx_phase is set,
						 * the phase is locked — no spillover allowed.
						 * If fragment_tx_phase is not yet set (initial
						 * fragment hasn't been sent), prefer the
						 * capcode's assigned phase — skip and retry
						 * on the next frame when the phase may have
						 * capacity. */
						if (m->total_fragments > 1) {
							LOGP(DFLEX, LOGL_DEBUG,
							     "Scheduler: skip fragment capcode=%" PRIu64
							     " idx=%d/%d -- phase %d full,"
							     " fragments locked to %s phase %d\n",
							     m->capcode, m->fragment_index,
							     m->total_fragments, phase_idx,
							     m->fragment_tx_phase >= 0
							     ? "initial TX" : "assigned",
							     phase_idx);
							continue;
						}

						/* Soft RF phase preference (empirical observation):
						 * Try MSB (RF-robust) phases first, then LSB.
						 * In 4-FSK modes, MSB phases carry the more
						 * noise-resistant bit of each dibit symbol.
						 * This is a non-enforced tie-breaker — lowest
						 * priority after all other scheduling rules. */
						int found = 0;
						int try_p;

						/* Pass 1: try MSB phases (excluding original) */
						for (try_p = 0; try_p < num_phases; try_p++) {
							if (try_p == phase_idx)
								continue;
							if (!flex_phase_is_msb(try_p, num_phases,
									       params.modulation_type))
								continue;
							if (phase_n_cands[try_p] < FLEX_MAX_CANDIDATES &&
							    phase_est_used[try_p] + cost <= pcap[try_p]) {
								phase_idx = try_p;
								found = 1;
								break;
							}
						}
						/* Pass 2: try LSB phases if no MSB available */
						if (!found) {
							for (try_p = 0; try_p < num_phases; try_p++) {
								if (try_p == phase_idx)
									continue;
								if (flex_phase_is_msb(try_p, num_phases,
										      params.modulation_type))
									continue;
								if (phase_n_cands[try_p] < FLEX_MAX_CANDIDATES &&
								    phase_est_used[try_p] + cost <= pcap[try_p]) {
									phase_idx = try_p;
									found = 1;
									break;
								}
							}
						}
						if (!found) {
							LOGP(DFLEX, LOGL_DEBUG,
							     "Scheduler: skip capcode=%" PRIu64
							     " est=%d words (all phases full)\n",
							     m->capcode, cost);
							continue;
						}
						LOGP(DFLEX, LOGL_DEBUG,
						     "Scheduler: capcode=%" PRIu64
						     " spilled to phase %d (%s)\n",
						     m->capcode, phase_idx,
						     flex_phase_is_msb(phase_idx, num_phases,
								      params.modulation_type)
						     ? "MSB/robust" : "LSB");
					}

					aw = is_long ? 2 : 1;

					/* System message method (a): no address
					 * word in AF — the BIW101 serves as the implicit
					 * address.  Override aw to 0 for accurate AF
					 * word counting (used by Low Traffic Flags). */
					if (m->sysmsg_method == 'a')
						aw = 0;

					if (m->msg_type == FLEX_MSG_TYPE_TONE) {
						vw = 0;
						bw = 0;
					} else {
						vw = is_long ? 2 : 1;
						bw = cost - aw - vw;
					}

					/* Priority address word limit.
					 * BIW1 p field is 4 bits (max 15 words per phase).
					 * If this priority message would push the
					 * per-phase priority word count over the limit,
					 * try spillover to another phase (same logic as
					 * capacity spillover — MSB phases first).
					 * Only possible when no explicit phase override
					 * and multiple phases are available.
					 * If no phase has room, skip — stays in queue. */
					if (m->priority && aw > 0 &&
					    phase_prio_words[phase_idx] + aw > (int)FLEX_BIW1_PRIO_MASK) {
						if (m->phase >= 0 || num_phases <= 1 || m == sysmsg) {
							LOGP(DFLEX, LOGL_NOTICE,
							     "Scheduler: skip priority capcode=%" PRIu64
							     " -- phase %d priority words full"
							     " (%d+%d > %d), fixed phase\n",
							     m->capcode, phase_idx,
							     phase_prio_words[phase_idx], aw,
							     (int)FLEX_BIW1_PRIO_MASK);
							continue;
						}
						/* Try other phases: MSB first, then LSB */
						int found_prio = 0;
						int try_p;
						for (try_p = 0; try_p < num_phases; try_p++) {
							if (try_p == phase_idx)
								continue;
							if (phase_prio_words[try_p] + aw > (int)FLEX_BIW1_PRIO_MASK)
								continue;
							if (phase_n_cands[try_p] >= FLEX_MAX_CANDIDATES)
								continue;
							if (phase_est_used[try_p] + cost > pcap[try_p])
								continue;
							/* Prefer MSB phases */
							if (!found_prio ||
							    flex_phase_is_msb(try_p, num_phases,
									      params.modulation_type)) {
								phase_idx = try_p;
								found_prio = 1;
								if (flex_phase_is_msb(try_p, num_phases,
										      params.modulation_type))
									break; /* MSB found, stop */
							}
						}
						if (!found_prio) {
							LOGP(DFLEX, LOGL_NOTICE,
							     "Scheduler: skip priority capcode=%" PRIu64
							     " -- all phases priority-full\n",
							     m->capcode);
							continue;
						}
						LOGP(DFLEX, LOGL_DEBUG,
						     "Scheduler: priority capcode=%" PRIu64
						     " spilled to phase %d (prio words)\n",
						     m->capcode, phase_idx);
					}

					phase_cands[phase_idx][phase_n_cands[phase_idx]].msg = m;
					phase_cands[phase_idx][phase_n_cands[phase_idx]].est_words = cost;
					phase_cands[phase_idx][phase_n_cands[phase_idx]].addr_words = aw;
					phase_cands[phase_idx][phase_n_cands[phase_idx]].vec_words = vw;
					phase_cands[phase_idx][phase_n_cands[phase_idx]].body_words = bw;
					phase_cands[phase_idx][phase_n_cands[phase_idx]].is_long = is_long;
					phase_n_cands[phase_idx]++;
					phase_est_used[phase_idx] += cost;

					/* Track priority address words per phase */
					if (m->priority && aw > 0)
						phase_prio_words[phase_idx] += aw;

					/* Update per-frame capcode usage counter */
					{
						int cu;
						int found_cap = 0;
						for (cu = 0; cu < n_cap_usage; cu++) {
							if (cap_usage[cu].cap == m->capcode) {
								cap_usage[cu].count++;
								found_cap = 1;
								break;
							}
						}
						if (!found_cap && n_cap_usage < FLEX_MAX_CANDIDATES) {
							cap_usage[n_cap_usage].cap = m->capcode;
							cap_usage[n_cap_usage].count = 1;
							n_cap_usage++;
						}
					}
				}
			}
		}

	/* No BIW 101 without its message */
	if (sysmsg) {
		int ssid_p = flex_ssid_phase(ft.frame, num_phases), found = 0, i;

		for (i = 0; i < phase_n_cands[ssid_p]; i++)
			found |= (phase_cands[ssid_p][i].msg == sysmsg);
		if (!found) {
			flex_drop_sysmsg(&params);
			params.carousel_biw_count = 1 + params.biw_selected_n;
		}
	}

	/* Log candidate collection results */
	{
		int p;
		for (p = 0; p < num_phases; p++) {
			if (phase_n_cands[p] > 0 || phase_est_used[p] > 0) {
				LOGP(DFLEX, LOGL_INFO,
				     "Scheduler: C%u/F%u phase %d: %d candidates, %d/%d words used\n",
				     ft.cycle, ft.frame, p,
				     phase_n_cands[p], phase_est_used[p], pcap[p]);
			}
		}
	}

	/* Set msg pointer: if any phase has candidates, enter encoding path */
	{
		int p;
		msg = NULL;
		for (p = 0; p < num_phases; p++) {
			if (phase_n_cands[p] > 0) {
				msg = phase_cands[p][0].msg;
				break;
			}
		}
	}

	/* === Compute Low Traffic Flags for FIW t-field ===
	 *
	 * After candidate collection, compute per-phase address field
	 * word counts.  The AF includes all address words (priority,
	 * normal, tone-only) — each short address = 1 word, each long
	 * address = 2 words.  Vectors and message body are NOT part of AF.
	 *
	 * The flags tell pagers whether the AF fits within block 0
	 * (first FLEX_WORDS_PER_BLOCK words), allowing early battery-save.
	 *
	 * Only meaningful for single transmission (r=0 in FIW).
	 * Suppressed when carry-on is active or collapse is changing. */
	if (params.num_transmissions <= 1) {
		int phase_af_words[FLEX_MAX_PHASES];
		int biw_count_for_ltf;
		int p, j;

		for (p = 0; p < FLEX_MAX_PHASES; p++)
			phase_af_words[p] = 0;

		/* Sum address words per phase from packed candidates */
		for (p = 0; p < num_phases; p++) {
			for (j = 0; j < phase_n_cands[p]; j++)
				phase_af_words[p] += phase_cands[p][j].addr_words;
		}

		/* Use the carousel BIW count if available, otherwise
		 * fall back to the static computation */
		biw_count_for_ltf = params.carousel_biw_count > 0
			? params.carousel_biw_count
			: flex_compute_biw_count(&params);

		params.low_traffic_flags = flex_compute_low_traffic_flags(
			phase_af_words, num_phases, biw_count_for_ltf,
			params.carry_on,
			flex->param_change_state != 0);

		if (params.low_traffic_flags) {
			LOGP_CHAN(DFLEX, LOGL_DEBUG,
				  "Scheduler: Low Traffic Flags: A=%u B=%u C=%u D=%u"
				  " (biw=%d, af=[%d,%d,%d,%d])\n",
				  (params.low_traffic_flags >> 0) & 1,
				  (params.low_traffic_flags >> 1) & 1,
				  (params.low_traffic_flags >> 2) & 1,
				  (params.low_traffic_flags >> 3) & 1,
				  biw_count_for_ltf,
				  phase_af_words[0], phase_af_words[1],
				  phase_af_words[2], phase_af_words[3]);
		}
	}

	/* Unified phase encoding for all modes (1, 2, or 4 phases).
	 * Single-phase (1600/2FSK) is just num_phases=1. */
	if (msg) {
		flex_phase_data_t phases[FLEX_MAX_PHASES];
		flex_frame_params_t phase_params;
		uint8_t phase_buf[FLEX_BUFFER_SIZE];
		int j, p, any_msg = 0;

		memset(phases, 0, sizeof(phases));

		/* Build per-phase params — same as frame params but force
		 * single-phase output so we can extract the 88 data words */
		phase_params = params;
		phase_params.single_phase = 1;

		/* Carry-on: propagate to phase_params.
		 *
		 * params.carry_on was already computed early (before candidate
		 * collection) so the collapse filter could use it.  Copy to
		 * phase_params for per-phase encoding. */
		phase_params.carry_on = params.carry_on;

		/* Encode each phase independently (Req 2.2, 2.3) */
		for (p = 0; p < num_phases; p++) {
			if (phase_n_cands[p] == 0) {
				/* No candidates — leave word_count=0 so the
				 * idle fill loop below generates a proper
				 * BIW + idle frame for this phase. */
				continue;
			}

			/* Per-phase SSID/BIW placement.
			 * SSID1/SSID2/SysInfo/ChanSetup rotate across phases.
			 * Must clear both the enable FLAGS and content fields
			 * for non-SSID phases — otherwise the encoder emits
			 * empty BIW words that consume capacity the scheduler
			 * didn't account for (flex_phase_capacity clears flags,
			 * encoder must match). */
			{
				int ssid_p = flex_ssid_phase(ft.frame, num_phases);
				if (p == ssid_p) {
					phase_params.biw_ssid1 = params.biw_ssid1;
					phase_params.biw_ssid2 = params.biw_ssid2;
					phase_params.local_id = params.local_id;
					phase_params.coverage_id = params.coverage_id;
					phase_params.country_code = params.country_code;
					phase_params.tmf = params.tmf;
					phase_params.biw_sysinfo = params.biw_sysinfo;
					phase_params.sysmsg_a_type = params.sysmsg_a_type;
					phase_params.chan_setup_enabled = params.chan_setup_enabled;
					/* Copy carousel selection */
					phase_params.biw_selected_n = params.biw_selected_n;
					for (int bi = 0; bi < params.biw_selected_n; bi++)
						phase_params.biw_selected[bi] = params.biw_selected[bi];
				} else {
					phase_params.biw_ssid1 = 0;
					phase_params.biw_ssid2 = 0;
					phase_params.local_id = 0;
					phase_params.coverage_id = 0;
					phase_params.country_code = 0;
					phase_params.tmf = 0;
					phase_params.biw_sysinfo = 0;
					phase_params.sysmsg_a_type = -1;
					phase_params.chan_setup_enabled = 0;
					phase_params.biw_selected_n = 0;
				}
				phase_params.phase_index = p;
			}

			/* Build flex_frame_msg_t array for this phase.
			 * Same field copying and R/N assignment as single-phase
			 * (task 4.2, Req 8.1-8.3). */
			{
				flex_frame_msg_t phase_msgs[FLEX_MAX_CANDIDATES];
				int phase_packed = 0;

				for (j = 0; j < phase_n_cands[p]; j++) {
					flex_msg_t *m = phase_cands[p][j].msg;
					flex_frame_msg_t *fm = &phase_msgs[j];
					memset(fm, 0, sizeof(*fm));

					fm->capcode = m->capcode;
					fm->msg_type = (m->msg_type == FLEX_MSG_TYPE_NUMBERED_SPECIAL)
						? FLEX_FRAME_MSG_TYPE_NUMBERED_NUM
						: (int)m->msg_type;
					fm->message = m->data;
					fm->message_length = m->data_length;
					fm->speed = m->speed;
					fm->polarity = m->polarity;
					fm->priority = m->priority;
					fm->is_temp_group = m->is_temp_group;
					fm->temp_delivery_slot = m->temp_delivery_slot;
					fm->source_id = m->source_id[0] ? m->source_id : NULL;
					fm->short_msg_type = m->short_msg_type;
					fm->short_msg_source = m->short_msg_source;
					fm->short_msg_number = m->short_msg_number;
					fm->short_msg_r = m->short_msg_r;
					fm->blocking_length = m->blocking_length;
					fm->hex_display_rtl = m->hex_display_rtl;
					fm->hex_header_msg = m->hex_header_msg;
					fm->hex_status_info = m->hex_status_info;
					fm->mail_drop = m->mail_drop;
					fm->fragment_index = m->fragment_index;
					fm->total_fragments = m->total_fragments;
					fm->precomputed_sig = m->precomputed_sig;
					fm->secure_subtype = m->secure_subtype;
					fm->secure_encoding = m->secure_encoding;
					fm->numbered_s = m->numbered_s;
					fm->sysmsg_method = m->sysmsg_method;

					/* R/N flag assignment — independent per message */
					{
						int is_retransmission = (m->assigned_n >= 0);
						if (!is_retransmission) {
							uint32_t af = ft.cycle * 128 + ft.frame;
							int r = flex_assign_number(flex, m, af);

							fm->sequence_num = m->assigned_n;
							LOGP(DFLEX, LOGL_INFO,
							     "TX: capcode=%" PRIu64 "%s N=%d R=%d M=%d type=%s frags=%d retransmit=%d/%d C%u/F%u\n",
							     m->capcode, flex_grp_tag(m->temp_delivery_slot),
							     m->assigned_n,
							     r,
							     m->mail_drop,
							     flex_msg_type_name(m->msg_type),
							     m->total_fragments,
							     m->retransmit_count, m->retransmit_max,
							     ft.cycle, ft.frame);
							fm->alpha_r_flag = r;
							fm->hex_r_flag = r;
							fm->numbered_r = r;
							if (m->retransmit_max > 0) {
								LOGP(DFLEX, LOGL_INFO,
								     "TX_INITIAL: capcode=%" PRIu64 "%s type=%s N=%d retransmit_max=%d\n",
								     m->capcode, flex_grp_tag(m->temp_delivery_slot),
								     flex_msg_type_name(m->msg_type),
								     m->assigned_n, m->retransmit_max);
							}
						} else if (m->fragment_index > 0) {
							/* A fragment after the first: the number of the message, R is
							 * only in the first fragment */
							fm->sequence_num = m->assigned_n;
							fm->alpha_r_flag = 0;
							fm->hex_r_flag = 0;
							fm->numbered_r = 0;
							LOGP(DFLEX, LOGL_INFO,
							     "TX: capcode=%" PRIu64 "%s N=%d fragment %d/%d type=%s C%u/F%u\n",
							     m->capcode, flex_grp_tag(m->temp_delivery_slot),
							     m->assigned_n, m->fragment_index + 1, m->total_fragments,
							     flex_msg_type_name(m->msg_type),
							     ft.cycle, ft.frame);
						} else {
							fm->sequence_num = m->assigned_n;
							fm->alpha_r_flag = 0;
							fm->hex_r_flag = 0;
							fm->numbered_r = 0;
							LOGP(DFLEX, LOGL_INFO,
							     "TX: capcode=%" PRIu64 "%s N=%d R=0 (retransmit %d/%d) type=%s C%u/F%u\n",
							     m->capcode, flex_grp_tag(m->temp_delivery_slot),
							     m->assigned_n,
							     m->retransmit_count, m->retransmit_max,
							     flex_msg_type_name(m->msg_type),
							     ft.cycle, ft.frame);
						}
					}

					fm->numbered_msgnum = fm->sequence_num;
				}

				/* Encode this phase */
				len = flex_encode_frame_multi(phase_msgs, phase_n_cands[p],
							     &phase_params, phase_buf,
							     sizeof(phase_buf),
							     &phase_packed, &error);

				if (error || len == 0) {
					LOGP(DFLEX, LOGL_ERROR,
					     "Scheduler: C%u/F%u phase %d encode FAILED error=%d len=%zu\n",
					     ft.cycle, ft.frame, p, error, len);
					/* Encoding failed for this phase — leave
					 * word_count=0 so the idle fill loop below
					 * generates a proper BIW + idle frame. */
					error = 0; /* reset for next phase */
					continue;
				}

				if (phase_packed < phase_n_cands[p]) {
					LOGP(DFLEX, LOGL_NOTICE,
					     "Scheduler: C%u/F%u phase %d encoder packed %d/%d (capacity overflow, %d words estimated)\n",
					     ft.cycle, ft.frame, p,
					     phase_packed, phase_n_cands[p],
					     phase_est_used[p]);
				}

				/* Extract 88 data words from encoded output.
				 * Layout: S1(14) + FIW(4) + S2(c_bytes) + data
				 * S2 is 5 bytes × (bitrate/1600) to fill 25 ms. */
				{
					int w;
					int s2_bytes = 5 * (params.bitrate / 1600);
					uint8_t *dp = phase_buf + 14 + 4 + s2_bytes;
					for (w = 0; w < FLEX_WORDS_PER_FRAME; w++) {
						phases[p].words[w] =
							((uint32_t)dp[0] << 24) |
							((uint32_t)dp[1] << 16) |
							((uint32_t)dp[2] << 8) |
							 (uint32_t)dp[3];
						dp += 4;
					}
					phases[p].word_count = FLEX_WORDS_PER_FRAME;
				}

				any_msg = 1;

				/* Record the TX phase for fragment tracking.
				 * When an initial fragment (index 0) is transmitted,
				 * record which phase it was placed on and propagate
				 * to all sibling fragments in the same retrieval
				 * group.  Continuation fragments use this to stay
				 * on the same phase as the initial. */
				for (j = 0; j < phase_packed; j++) {
					flex_msg_t *pm = phase_cands[p][j].msg;
					if (pm->total_fragments > 1 &&
					    pm->fragment_index == 0 &&
					    pm->fragment_tx_phase < 0) {
						flex_msg_t *sib;
						pm->fragment_tx_phase = p;
						/* Propagate to all siblings */
						for (sib = flex->msg_list; sib; sib = sib->next) {
							if (sib == pm)
								continue;
							if (flex_same_fragmented_message(sib, pm))
								sib->fragment_tx_phase = p;
						}
						LOGP(DFLEX, LOGL_DEBUG,
						     "Scheduler: initial fragment cap=%" PRIu64
						     " ret=%u assigned to phase %d\n",
						     pm->capcode, pm->retrieval_num, p);
					}
				}

				/* Post-transmit for packed messages in this phase (Req 2.3).
				 * Iterate by array index — safe even if flex_post_transmit()
				 * destroys/unlinks messages from msg_list. */
				for (j = 0; j < phase_packed; j++) {
					flex_post_transmit(flex, phase_cands[p][j].msg, current_abs);
				}

				LOGP_CHAN(DFLEX, LOGL_INFO,
					  "Network mode: phase %d packed %d/%d msgs.\n",
					  p, phase_packed, phase_n_cands[p]);
			}
		}

		if (any_msg) {
			/* Fill empty phases with proper idle frames.
			 * Each phase needs its own BIW1 so the receiver
			 * can decode it independently (§3.4.1).
			 * Use flex_encode_frame_multi with msg_count=0
			 * to produce BIW + idle fill + block interleaving. */
			for (p = 0; p < num_phases; p++) {
				if (phases[p].word_count == 0) {
					flex_frame_params_t idle_params = params;
					uint8_t idle_tmp[FLEX_BUFFER_SIZE + 32];
					size_t idle_len;
					int idle_err = 0;
					int s2_bytes = 5 * (params.bitrate / 1600);
					size_t sync_oh = 14 + 4 + (size_t)s2_bytes;

					idle_params.phase_index = p;
					idle_params.single_phase = 1;
					flex_drop_sysmsg(&idle_params);
					idle_len = flex_encode_frame_multi(NULL, 0,
						&idle_params, idle_tmp,
						sizeof(idle_tmp), NULL, &idle_err);
					if (idle_len > 0 && !idle_err) {
						uint8_t *dp = idle_tmp + sync_oh;
						int w;
						for (w = 0; w < FLEX_WORDS_PER_FRAME; w++) {
							phases[p].words[w] =
								((uint32_t)dp[0] << 24) |
								((uint32_t)dp[1] << 16) |
								((uint32_t)dp[2] << 8) |
								 (uint32_t)dp[3];
							dp += 4;
						}
					}
					phases[p].word_count = FLEX_WORDS_PER_FRAME;
				}
			}

			/* Encode sync → sync_buffer, data → frame_buffer.
			 * flex_encode_frame_phased produces S1+FIW+S2+DATA
			 * in one buffer, but we need the split for DSP.
			 * Use a temp buffer, then split. */
			{
				uint8_t phased_buf[FLEX_BUFFER_SIZE];
				size_t phased_len;

				phased_len = flex_encode_frame_phased(phases, num_phases,
								      &params, phased_buf,
								      sizeof(phased_buf),
								      &error);
				if (error || phased_len == 0) {
					LOGP_CHAN(DFLEX, LOGL_NOTICE,
						  "Network mode: failed to encode phased frame (error=%d), sending idle.\n", error);
					goto send_idle;
				}

				/* Hard frame size check.
				 * A FLEX frame is a fixed number of bits — if the
				 * output size is wrong, the pager loses sync.
				 * Expected: S1(14) + FIW(4) + S2 + DATA
				 *   S2: (2*bs2_bits + 32 + 7) / 8
				 *     bs2_bits: 4 (1600), 24 (3200), 64 (6400)
				 *   DATA: 88 words × 4 bytes × num_phases */
				{
					int bs2_bits = (params.bitrate == 6400) ? 64
						     : (params.bitrate == 3200) ? 24 : 4;
					size_t s2_expect = (size_t)(2 * bs2_bits + 32 + 7) / 8;
					size_t data_expect = (size_t)(FLEX_WORDS_PER_FRAME * num_phases * 4);
					size_t total_expect = 14 + 4 + s2_expect + data_expect;
					if (phased_len != total_expect) {
						LOGP_CHAN(DFLEX, LOGL_ERROR,
							  "FATAL: frame size mismatch! got=%zu expected=%zu "
							  "(speed=%d phases=%d s2=%zu data=%zu) — SYNC LOSS\n",
							  phased_len, total_expect,
							  params.bitrate, num_phases,
							  s2_expect, data_expect);
						goto send_idle;
					}
				}

				/* Split: first 18 bytes = sync, rest = data */
				memcpy(flex->sync_buffer, phased_buf, 18);
				flex->sync_buffer_length = 18;
				flex->sync_buffer_pos = 0;

				flex->frame_buffer_length = (int)(phased_len - 18);
				memcpy(flex->frame_buffer, phased_buf + 18,
				       flex->frame_buffer_length);
				flex->frame_buffer_pos = 0;
			}

			flex->sched_last_cycle = ft.cycle;
			flex->sched_last_frame = ft.frame;
			flex->sched_last_number = ft.number;

			/* Set target speed for data portion, start DSP at 1600/2FSK */
			flex->frame_target_speed = params.bitrate;
			flex->frame_target_mod_type = params.modulation_type;
			dsp_set_speed(flex, 1600, FLEX_MOD_2FSK);

			LOGP_CHAN(DFLEX, LOGL_INFO,
				  "Network mode: encoded %d-phase frame C%u/F%u speed=%d/%s polarity=%s collapse=%d roaming=%d num_tx=%d sf=%d/%d.\n",
				  num_phases, ft.cycle, ft.frame, params.bitrate,
				  (params.modulation_type == FLEX_MOD_4FSK) ? "4fsk" : "2fsk",
				  (flex->fsk_mod.polarity < 0) ? "inverted" : "normal",
				  params.collapse, params.roaming,
				  params.num_transmissions,
				  params.subframe_index, params.num_transmissions);
			return 1;
		}
		/* No eligible messages found — fall through to idle */
		goto send_idle;
	}

send_idle:
	/* No messages — send proper idle frame.
	 *
	 * Pass msg_count=0 to flex_encode_frame_multi so it produces a
	 * BIW-only frame: BIW1 with voffset==aoffset (no addresses,
	 * vectors, or messages), remaining words filled with idle pattern
	 * (alternating all-1s / all-0s codewords per Table 3.4.1-1).
	 *
	 * The collapse value in BIW1 is preserved from params so pagers
	 * can maintain their decode schedule even during idle periods. */
	flex_setup_frame_buffers(flex, &params, NULL, 0,
				&msgs_packed, &error);

	if (error || flex->frame_buffer_length == 0) {
		LOGP_CHAN(DFLEX, LOGL_ERROR, "Network mode: failed to encode idle frame (error=%d).\n", error);
		return 0;
	}

	flex->sched_last_cycle = ft.cycle;
	flex->sched_last_frame = ft.frame;
	flex->sched_last_number = ft.number;

	LOGP_CHAN(DFLEX, LOGL_DEBUG, "Network mode: idle frame C%u/F%u.\n",
		  ft.cycle, ft.frame);

	return 1;
}

/*
 * Get next frame for transmission.
 *
 * Called by DSP layer when it needs a new frame to modulate.
 * Encodes the head message into frame_buffer, destroys it after encoding,
 * and manages state transitions.
 *
 * Returns 1 if a frame is ready in frame_buffer, 0 if no frame to send.
 */
void flex_dump_scheduler(flex_t *flex)
{
	flex_msg_t *m;
	int pi, q_total = 0, q1600 = 0, q3200_2 = 0, q3200_4 = 0, q6400 = 0;
	uint32_t current_abs;

	if (!flex) {
		fprintf(stderr, "[SCHED DUMP] no flex instance\n");
		return;
	}

	current_abs = flex->sched_last_number;

	fprintf(stderr, "\n");
	fprintf(stderr, "========== FLEX SCHEDULER DUMP ==========\n");
	fprintf(stderr, "Current position: C%u/F%u (abs=%u)\n",
		flex->sched_last_cycle, flex->sched_last_frame, current_abs % 1920);
	fprintf(stderr, "Collapse: %d  ERS done: %d\n",
		flex->collapse, flex->sched_ers_done);
	fprintf(stderr, "Frame target: %dbps %s\n",
		flex->frame_target_speed,
		(flex->frame_target_mod_type == FLEX_MOD_4FSK) ? "4FSK" : "2FSK");

	/* Per-polarity state */
	for (pi = 0; pi < FLEX_TX_POLARITIES; pi++) {
		const flex_tx_polarity_t *pol = &flex->tx_pol[pi];
		fprintf(stderr, "  Polarity %s: msg_count=%d inflight=%d last_abs_frame=%u\n",
			pi == 0 ? "NORMAL" : "INVERTED",
			pol->msg_count, pol->n_inflight,
			pol->last_abs_frame);
		if (pol->n_inflight > 0) {
			int ii;
			for (ii = 0; ii < pol->n_inflight; ii++) {
				const flex_inflight_frag_t *inf = &pol->inflight[ii];
				fprintf(stderr, "    inflight[%d]: cap=%" PRIu64
					" frags=%d/%d ret=%u first_sent=%u last_sent=%u\n",
					ii, inf->capcode,
					inf->last_sent_idx + 1, inf->total_fragments,
					inf->retrieval_num,
					inf->first_sent_abs, inf->last_sent_abs);
			}
		}
	}

	/* Queue contents */
	fprintf(stderr, "--- Message Queue ---\n");
	for (m = flex->msg_list; m; m = m->next) {
		int eligible = frame_is_eligible(m->next_send_frame, current_abs);
		int frames_until;
		if (eligible)
			frames_until = 0;
		else
			frames_until = (int)(m->next_send_frame - current_abs);
		fprintf(stderr,
			"  cap=%-12" PRIu64 " type=%-10s speed=%d pol=%s "
			"frag=%d/%d next_send=%u (%s, %d frames away) "
			"retx=%d/%d sent=%d\n",
			m->capcode,
			flex_msg_type_name(m->msg_type),
			m->speed,
			(pol_index(m->polarity) == 0) ? "NRM" : "INV",
			m->total_fragments > 1 ? m->fragment_index + 1 : 1,
			m->total_fragments > 1 ? m->total_fragments : 1,
			m->next_send_frame % 1920,
			eligible ? "ELIGIBLE" : "deferred",
			frames_until,
			m->retransmit_count, m->retransmit_max,
			m->fragment_sent);
		q_total++;
		if (m->speed == 6400) q6400++;
		else if (m->speed == 3200 && m->modulation_type == FLEX_MOD_4FSK) q3200_4++;
		else if (m->speed == 3200) q3200_2++;
		else q1600++;
	}
	fprintf(stderr, "Total: %d (1600=%d 3200/2fsk=%d 3200/4fsk=%d 6400=%d)\n",
		q_total, q1600, q3200_2, q3200_4, q6400);

	/* Next-decision preview: which messages would be selected now */
	fprintf(stderr, "--- Next Decision Preview ---\n");
	fprintf(stderr, "Last TX polarity: %s\n",
		flex->last_tx_polarity == 0 ? "NORMAL" : "INVERTED");
	fprintf(stderr, "Normal queue depth: %d  Inverted queue depth: %d\n",
		flex->tx_pol[0].msg_count, flex->tx_pol[1].msg_count);
	{
		int eligible_normal = 0, eligible_inverted = 0;
		for (m = flex->msg_list; m; m = m->next) {
			if (!frame_is_eligible(m->next_send_frame, current_abs))
				continue;
			if (pol_index(m->polarity) == 0)
				eligible_normal++;
			else
				eligible_inverted++;
		}
		fprintf(stderr, "Eligible now: NORMAL=%d INVERTED=%d\n",
			eligible_normal, eligible_inverted);
	}
	fprintf(stderr, "=========================================\n\n");
}

int flex_get_next_frame(flex_t *flex)
{
	flex_msg_t *msg;
	int error = 0;
	size_t len;

	/* no frame if not transmitting */
	if (!flex->tx)
		return 0;

	/* Network mode: dispatch to continuous frame generator */
	if (flex->network_mode)
		return flex_get_next_frame_network(flex);

	switch (flex->state) {
	case FLEX_STATE_IDLE:
		return 0;

	case FLEX_STATE_ERS:
		/* Emit ERS (Emergency Re-Synchronization) burst.
		 * ERS forces pagers to re-acquire timing.  Duration is
		 * pre-computed by flex_trigger_ers() from collapse value.
		 *
		 * Polarity is irrelevant: each ERS cycle contains both
		 * Ar and Ar_inv, so pagers of either polarity will detect
		 * the re-sync pattern. */
		{
			int ers_cycles;

			/* flex_trigger_ers() pre-computes ers_total_cycles;
			 * for legacy startup paths, fall back to override
			 * or calculate from collapse. */
			if (flex->ers_total_cycles > 0)
				ers_cycles = flex->ers_total_cycles;
			else if (flex->ers_cycles_override > 0)
				ers_cycles = flex->ers_cycles_override;
			else
				ers_cycles = flex_scheduler_ers_cycles(
					flex->collapse, 1600);

			len = flex_generate_ers(flex->frame_buffer,
						FLEX_BUFFER_SIZE,
						ers_cycles);
			if (len == 0) {
				LOGP_CHAN(DFLEX, LOGL_ERROR,
					  "Failed to generate ERS burst.\n");
				flex_new_state(flex, FLEX_STATE_MESSAGE);
				return flex_get_next_frame(flex);
			}

			flex->frame_buffer_length = (int)len;
			flex->frame_buffer_pos = 0;
			flex->sync_buffer_length = 0; /* ERS has no sync portion */
			flex->sync_buffer_pos = 0;
			dsp_set_speed(flex, 1600, FLEX_MOD_2FSK);

			LOGP_CHAN(DFLEX, LOGL_INFO,
				  "ERS burst: %d cycles (%d bytes, %.1f sec at 1600 baud).\n",
				  ers_cycles, (int)len,
				  (double)ers_cycles * 96.0 / 1600.0);

			/* Reset ERS state and move to message transmission */
			flex->ers_total_cycles = 0;
			flex->ers_sent_cycles = 0;
			flex_new_state(flex, FLEX_STATE_MESSAGE);
			flex->idle_count = 0;
			return 1;
		}


	case FLEX_STATE_MESSAGE:
		/* Refill scan queue if running low */
		if (flex->scan_from < flex->scan_to)
			flex_scan_or_loopback(flex);

		/* Fragment any oversized messages before selection */
		flex_fragment_queue(flex);

		msg = flex->msg_list;
		if (msg) {
			flex_frame_msg_t frame_msg;
			flex_frame_params_t params;
			int msgs_packed = 0;
			double polarity;
			/* One-shot mode: transmit 4 frames total:
			 *   0 = default polarity, R=1 (new message)
			 *   1 = default polarity, R=0 (retransmission, same N)
			 *   2 = inverted polarity, R=1
			 *   3 = inverted polarity, R=0
			 * idle_count tracks which pass (0-3). */
			int pass = flex->idle_count;
			int is_retransmit = (pass == 1 || pass == 3);
			int is_inverted = (pass >= 2);

			if (is_inverted) {
				polarity = (msg->polarity < 0) ? 1.0 : -1.0;
			} else {
				polarity = msg->polarity;
			}
			dsp_set_polarity(flex, polarity);

			/* Build frame message descriptor */
			memset(&frame_msg, 0, sizeof(frame_msg));
			frame_msg.capcode = msg->capcode;
			frame_msg.msg_type = (msg->msg_type == FLEX_MSG_TYPE_NUMBERED_SPECIAL)
				? FLEX_FRAME_MSG_TYPE_NUMBERED_NUM
				: (int)msg->msg_type;
			frame_msg.message = msg->data;
			frame_msg.message_length = msg->data_length;
			frame_msg.speed = msg->speed;
			frame_msg.polarity = polarity;
			frame_msg.priority = msg->priority;
			frame_msg.is_temp_group = msg->is_temp_group;
			frame_msg.temp_delivery_slot = msg->temp_delivery_slot;
			/* The number of the message (and its R) at the first pass; the
			 * other passes are copies with the same number */
			if (msg->assigned_n < 0)
				msg->assigned_r = flex_assign_number(flex, msg, 0);
			frame_msg.sequence_num = msg->assigned_n;
			frame_msg.phase = msg->phase;
			frame_msg.blocking_length = msg->blocking_length;
			frame_msg.hex_display_rtl = msg->hex_display_rtl;
			frame_msg.hex_header_msg = msg->hex_header_msg;
			frame_msg.hex_status_info = msg->hex_status_info;
			frame_msg.mail_drop = msg->mail_drop;
			frame_msg.fragment_index = msg->fragment_index;
			frame_msg.total_fragments = msg->total_fragments;
			frame_msg.short_msg_type = msg->short_msg_type;
			frame_msg.short_msg_source = msg->short_msg_source;
			frame_msg.short_msg_number = msg->short_msg_number;
			frame_msg.short_msg_r = msg->short_msg_r;
			frame_msg.numbered_s = msg->numbered_s;
			frame_msg.numbered_msgnum = msg->assigned_n;
			/* R flag: R of the first transmission, R=0 for the retransmit pass */
			frame_msg.alpha_r_flag = is_retransmit ? 0 : msg->assigned_r;
			frame_msg.hex_r_flag = is_retransmit ? 0 : msg->assigned_r;
			frame_msg.numbered_r = is_retransmit ? 0 : msg->assigned_r;
			frame_msg.sysmsg_method = msg->sysmsg_method;
			frame_msg.precomputed_sig = msg->precomputed_sig;

			/* Frame params: always cycle=0, frame=0.
			 * Include BIW fields when configured. */
			flex_frame_params_default(&params);
			params.cycle = 0;
			params.frame = 0;
			params.bitrate = msg->speed;
			params.modulation_type = msg->modulation_type;
			params.chan_setup_enabled = flex->chan_setup_enabled;
			params.hack_nonstandard_decoders = flex->hack_nonstandard_decoders;
			params.collapse = flex->collapse;
			params.roaming = flex->roaming_active ? 1 : 0;
			if (flex->biw_ssid1_enabled) {
				params.biw_ssid1 = 1;
				params.local_id = flex->ssid1_local_id;
				params.coverage_id = flex->ssid1_coverage_id;
			}
			if (flex->biw_ssid2_enabled) {
				params.biw_ssid2 = 1;
				params.country_code = flex->ssid2_country_code;
				params.tmf = flex->ssid2_tmf;
			}
			if (flex->biw_datetime_enabled) {
				params.biw_datetime = 1;
				/* Use wall clock (the sample clock in batch) + offset */
				struct timespec now_ts;
				get_realtime(&now_ts);
				time_t base_time = now_ts.tv_sec + flex->biw_time_offset;
				struct tm tm_val;
				localtime_r(&base_time, &tm_val);
				int real_year = tm_val.tm_year + 1900;
				if (flex->biw_retro_time)
					params.biw_year = (uint32_t)(flex_biw_equiv_year(real_year) - FLEX_BIW_DATE_YEAR_BASE);
				else
					params.biw_year = flex_biw_year_field(real_year);
				params.biw_month = (uint32_t)(tm_val.tm_mon + 1);
				params.biw_day = (uint32_t)tm_val.tm_mday;
				params.biw_hour = (uint32_t)tm_val.tm_hour;
				params.biw_minute = (uint32_t)tm_val.tm_min;
				uint32_t sec_step = (uint32_t)(tm_val.tm_sec / 7.5);
				params.biw_second = (sec_step > 7) ? 7 : sec_step;
			}
			if (flex->biw_sysinfo_enabled) {
				params.biw_sysinfo = 1;
				params.biw_tz_code = flex->biw_tz_code;
				params.biw_dst = flex->biw_dst;
			}
			if (flex_is_announced(msg))
				params.sysmsg_a_type = (msg->capcode + FLEX_SHORT_ADDR_OFFSET) & FLEX_OPER_MSG_LSB_MASK;
			/* Single-shot: build biw_selected[] directly.
			 * Emit all configured types that fit (max 3). */
			{
				int n = 0;
				if (flex->biw_ssid1_enabled && n < BIW_MAX_EXTRA)
					params.biw_selected[n++] = BIW_SSID1;
				if (flex->biw_ssid2_enabled && params.frame <= 3 && n < BIW_MAX_EXTRA)
					params.biw_selected[n++] = BIW_SSID2;
				if (params.sysmsg_a_type >= 0 && n < BIW_MAX_EXTRA)
					params.biw_selected[n++] = BIW_SYSINFO_MSG;
				if (flex->biw_datetime_enabled && n < BIW_MAX_EXTRA)
					params.biw_selected[n++] = BIW_DATE;
				if (flex->biw_datetime_enabled && n < BIW_MAX_EXTRA)
					params.biw_selected[n++] = BIW_TIME;
				if (flex->biw_sysinfo_enabled && params.sysmsg_a_type < 0 && n < BIW_MAX_EXTRA)
					params.biw_selected[n++] = BIW_SYSINFO_TZ;
				params.biw_selected_n = n;
				params.carousel_biw_count = 1 + n;
			}

			flex_setup_frame_buffers(flex, &params, &frame_msg, 1,
						&msgs_packed, &error);

			if (error || flex->frame_buffer_length == 0) {
				LOGP_CHAN(DFLEX, LOGL_NOTICE,
					  "Failed to encode FLEX frame (error=%d).\n", error);
				flex_msg_destroy(msg);
				goto oneshot_done;
			}

			LOGP_CHAN(DFLEX, LOGL_INFO,
				  "One-shot: C0/F0 pass=%d polarity=%s R=%d capcode=%" PRIu64
				  " type=%d speed=%d len=%d.\n",
				  pass,
				  (polarity < 0) ? "inverted" : "normal",
				  is_retransmit ? 0 : 1,
				  msg->capcode, (int)msg->msg_type,
				  msg->speed, msg->data_length);

			if (pass >= 3) {
				/* All 4 passes done — destroy message */
				pages_sent(&msg->page);
				flex_msg_destroy(msg);
				flex->idle_count = 0;
			} else {
				flex->idle_count = pass + 1;
			}
			return 1;
		}

oneshot_done:
		LOGP_CHAN(DFLEX, LOGL_INFO, "One-shot: transmission complete.\n");
		flex_new_state(flex, FLEX_STATE_IDLE);
		/* Delayed quit (--oneshot, --wav-test): let RX finish decoding
		 * the last frame.  quit_after_time is checked in myhandler()
		 * every loop iteration (~1ms).  Set it to now + 250ms.
		 * Otherwise the transmitter waits for the next message. */
		if (flex->quit_after_tx) {
			extern double quit_after_time;
			extern double get_time(void);
			quit_after_time = get_time() + 0.25;
		}
		return 0;

	case FLEX_STATE_NET_ERS:
	case FLEX_STATE_NET_FRAME:
		/* Network mode states are handled by flex_get_next_frame_network()
		 * above; reaching here means network_mode is off but state is wrong. */
		LOGP_CHAN(DFLEX, LOGL_ERROR, "Network state %s in one-shot mode, resetting to IDLE.\n",
			  flex_state_name[flex->state]);
		flex_new_state(flex, FLEX_STATE_IDLE);
		return 0;
	}

	return 0;
}

int flex_create(const char *kanal, double frequency, const char *device, int use_sdr, int samplerate, double rx_gain, double tx_gain, int tx, int rx, double deviation, double polarity, enum flex_msg_type msg_type, const char *message, uint64_t scan_from, uint64_t scan_to, const char *write_rx_wave, const char *write_tx_wave, const char *read_rx_wave, const char *read_tx_wave, int loopback)
{
	flex_t *flex;
	int rc;

	flex = calloc(1, sizeof(*flex));
	if (!flex) {
		LOGP(DFLEX, LOGL_ERROR, "No memory!\n");
		return -ENOMEM;
	}

	LOGP(DFLEX, LOGL_DEBUG, "Creating 'FLEX' instance for 'Kanal' = %s (sample rate %d).\n", kanal, samplerate);

	/* init general part of transceiver */
	rc = sender_create(&flex->sender, kanal, frequency, frequency, device, use_sdr, samplerate, rx_gain, tx_gain, 0, 0, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback, PAGING_SIGNAL_NONE);
	if (rc < 0) {
		LOGP(DFLEX, LOGL_ERROR, "Failed to init transceiver process!\n");
		goto error;
	}

	/* init audio processing */
	rc = dsp_init_sender(flex, samplerate, deviation, polarity, 0);
	if (rc < 0) {
		LOGP(DFLEX, LOGL_ERROR, "Failed to init audio processing!\n");
		goto error;
	}

	flex->tx = tx;
	flex->default_msg_type = msg_type;
	flex->default_message = message;
	/* NOTE: the deviation and polarity of the modulator are set by
	 * dsp_init_sender() above. The deviation stays 1.0 (normalized): the
	 * sender framework multiplies the samples by speech_deviation to get Hz. */
	flex->scan_from = scan_from;
	flex->scan_to = scan_to;
	flex->scan_start = scan_from;
	flex->scan_last_progress = scan_from;
	{
		struct timeval tv;
		gettimeofday(&tv, NULL);
		flex->scan_start_time = (double)tv.tv_sec + tv.tv_usec / 1e6;
	}

	/* RX path with -R (and in loopback): off-air FLEX signals or our own
	 * transmission. State starts at 0 (== RX_STATE_SYNC1) from calloc. */
	flex->rx.enabled = rx;
	flex->rx.sample_freq = samplerate;
	flex->rx.baud = 1600;

	/* Init per-polarity TX scheduling state (Req 1, 7).
	 * N_Counter hash tables and BIW carousel for both polarities. */
	{
		int p;
		for (p = 0; p < FLEX_TX_POLARITIES; p++) {
			flex->tx_pol[p].last_tg_slot = -1;
			rc = flex_n_counter_init(&flex->tx_pol[p]);
			if (rc < 0) {
				LOGP(DFLEX, LOGL_ERROR,
				     "Failed to init N_Counter for polarity %d!\n", p);
				goto error;
			}
			{
				int ph;
				for (ph = 0; ph < FLEX_MAX_PHASES; ph++)
					flex_biw_carousel_init(&flex->tx_pol[p].biw_carousel[ph]);
			}
		}
	}

	flex_display_status();

	LOGP(DFLEX, LOGL_NOTICE, "Created 'Kanal' %s: samplerate=%d deviation=%.0f polarity=%s tx=%d rx=%d.\n",
	     kanal, samplerate, deviation, (polarity < 0) ? "inverted" : "normal", tx, rx);

	return 0;

error:
	flex_destroy(&flex->sender);

	return rc;
}

void flex_destroy(sender_t *sender)
{
	flex_t *flex = (flex_t *) sender;
	int p;

	LOGP(DFLEX, LOGL_DEBUG, "Destroying 'FLEX' instance for 'Kanal' = %s.\n", sender->kanal);

	/* Cleanup per-polarity TX state */
	for (p = 0; p < FLEX_TX_POLARITIES; p++)
		flex_n_counter_cleanup(&flex->tx_pol[p]);

	while (flex->msg_list)
		flex_msg_destroy(flex->msg_list);
	dsp_cleanup_sender(flex);
	sender_destroy(&flex->sender);
	free(flex);
}

/*
 * Scan or loopback: generate test messages for scanning or loopback mode.
 *
 * Scan mode: batch-fill the queue with up to FLEX_SCAN_BATCH_SIZE messages,
 * skipping reserved/special capcodes.  The scheduler packs them efficiently
 * into frames by capcode-to-frame/phase mapping.
 *
 * Called at startup and periodically when the queue runs low.
 *
 * Returns the number of messages enqueued.
 */
#define FLEX_SCAN_BATCH_SIZE	4096
#define FLEX_SCAN_REFILL_THRESHOLD 2048

int flex_scan_or_loopback(flex_t *flex)
{
	if (flex->scan_from < flex->scan_to) {
		int queued = 0;
		int pi = pol_index(flex->default_polarity ? flex->default_polarity : FLEX_DEFAULT_POLARITY);

		/* Only refill if queue is below threshold */
		if (flex->tx_pol[pi].msg_count >= FLEX_SCAN_REFILL_THRESHOLD)
			return 0;

		while (flex->scan_from < flex->scan_to && queued < FLEX_SCAN_BATCH_SIZE) {
			uint64_t cap = flex->scan_from;
			char autobuf[32];
			const char *msg_text;
			int msg_len;
			flex_msg_t *msg;

			flex->scan_from++;

			/* Skip special/reserved capcodes */
			if (flex_capcode_is_special(cap))
				continue;

			/* Validate capcode is in a usable range */
			if (!flex_capcode_valid(cap))
				continue;

			/* Generate message payload */
			if (flex->default_message && flex->default_message[0]) {
				msg_text = flex->default_message;
				msg_len = strlen(msg_text);
			} else {
				switch (flex->default_msg_type) {
				case FLEX_MSG_TYPE_SHORT:
					/* Short numeric: use every BCD slot with
					 * most significant digits of the capcode.
					 * Short addr: first 3 digits.
					 * Long addr: first 8 digits. */
					{
						char full[24];
						int max_d = (cap < FLEX_LONG_ADDR_MIN) ? 3 : 8;
						sprintf(full, "%" PRIu64, cap);
						int flen = strlen(full);
						if (flen <= max_d) {
							memcpy(autobuf, full, flen);
							autobuf[flen] = '\0';
						} else {
							memcpy(autobuf, full, max_d);
							autobuf[max_d] = '\0';
						}
					}
					break;
				case FLEX_MSG_TYPE_NUMERIC:
					sprintf(autobuf, "%" PRIu64, cap);
					break;
				case FLEX_MSG_TYPE_ALPHA:
					sprintf(autobuf, "%" PRIu64, cap);
					break;
				case FLEX_MSG_TYPE_TONE:
				case FLEX_MSG_TYPE_AUTO:
				default:
					autobuf[0] = '\0';
				}
				msg_text = autobuf;
				msg_len = strlen(autobuf);
			}

			if (flex->default_msg_type == FLEX_MSG_TYPE_HEX &&
			    flex_hex_header_validate(msg_len, flex->default_blocking_length, 0)) {
				LOGP(DFLEX, LOGL_NOTICE,
				     "Rejecting hex capcode %" PRIu64 ": %d bits, not a multiple of the blocking length.\n",
				     cap, msg_len * 4);
				continue;
			}
			msg = flex_msg_create(flex, cap, flex->default_msg_type,
					      msg_text, msg_len);
			if (msg) {
				if (flex->fixed_speed != -1) {
					msg->speed = flex->fixed_speed;
					msg->modulation_type = flex->fixed_mod_type;
				}
				if (flex->fixed_polarity != 0.0)
					msg->polarity = flex->fixed_polarity;
				if (flex->default_phase >= 0)
					msg->phase = flex->default_phase;
				pages_add(&msg->page, msg);
				queued++;
			}
		}

		if (queued > 0)
			LOGP_CHAN(DFLEX, LOGL_NOTICE, "Scan: enqueued %d messages (next=%" PRIu64 " end=%" PRIu64 " queue=%d).\n",
				  queued, flex->scan_from, flex->scan_to, flex->tx_pol[pi].msg_count);

		/* Periodic progress with ETA */
		if (flex->scan_from - flex->scan_last_progress >= 500 ||
		    flex->scan_from >= flex->scan_to) {
			uint64_t total = flex->scan_to - flex->scan_start;
			uint64_t done = flex->scan_from - flex->scan_start;
			double pct = total > 0 ? (double)done * 100.0 / (double)total : 100.0;
			struct timeval tv;
			gettimeofday(&tv, NULL);
			double now = (double)tv.tv_sec + tv.tv_usec / 1e6;
			double elapsed = now - flex->scan_start_time;
			double eta = (done > 0 && done < total)
				? elapsed * (double)(total - done) / (double)done
				: 0.0;
			int eta_d = (int)(eta / 86400);
			int eta_h = (int)((eta - eta_d * 86400) / 3600);
			int eta_m = (int)((eta - eta_d * 86400 - eta_h * 3600) / 60);

			LOGP(DFLEX, LOGL_ERROR, "SCAN PROGRESS: %" PRIu64 "/%" PRIu64 " (%.1f%%) ETA %dd %dh %dm\n",
			     done, total, pct, eta_d, eta_h, eta_m);
			flex->scan_last_progress = flex->scan_from;
		}

		return queued;
	}

	if (flex->sender.loopback) {
		LOGP(DFLEX, LOGL_INFO, "Sending message for loopback test.\n");
		flex_msg_create(flex, 1234567, FLEX_MSG_TYPE_NUMERIC, "1234", 4);
		return 1;
	}

	return 0;
}

void call_down_clock(void)
{
}

/*
 * Validate a dialed capcode string from the console.
 *
 * Accepts both plain numeric capcodes and Extended CAPCODE format
 * per ARIB STD-43A Appendix A:
 *   Plain:    1234567 (short) or 007005031 (long)
 *   Extended: [R][fff][b]<A-Z><digits>  e.g. 3E007005031, A1234567, 5U0000100
 *
 * For Extended CAPCODEs, the alpha prefix and optional frame/collapse/roaming
 * metadata are stripped — only the trailing numeric address is validated.
 *
 * Returns NULL if valid, or an error string if invalid.
 */
const char *flex_number_valid(const char *number)
{
	uint64_t capcode;
	int i;
	int has_alpha = 0;
	const char *alpha_pos = NULL;
	const char *digits;

	if (!number || !*number)
		return "Empty capcode string";

	/* Check if this is an Extended CAPCODE (contains alpha characters) */
	for (i = 0; number[i]; i++) {
		char ch = number[i];
		if ((ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z')) {
			has_alpha = 1;
			alpha_pos = &number[i];
		}
	}

	if (!has_alpha) {
		/* Plain numeric — all characters must be digits */
		for (i = 0; number[i]; i++) {
			if (number[i] < '0' || number[i] > '9')
				return "Illegal capcode digit (use 0..9 only)";
		}
		digits = number;
	} else {
		/* Extended CAPCODE — validate structure:
		 * Everything after the last alpha must be digits (the address).
		 * Everything before it must be valid prefix chars. */
		if (!alpha_pos || !*(alpha_pos + 1))
			return "Extended CAPCODE: alpha prefix must be followed by digits";

		/* Validate prefix characters before alpha */
		{
			const char *c;
			for (c = number; c < alpha_pos; c++) {
				char ch = *c;
				int is_digit = (ch >= '0' && ch <= '9');
				int is_roaming = (ch == 'P' || ch == 'p' ||
						  ch == 'Q' || ch == 'q' ||
						  ch == 'R' || ch == 'r' ||
						  ch == 'S' || ch == 's');
				if (!is_digit && !is_roaming)
					return "Extended CAPCODE: invalid prefix (expect [P|Q|R|S][frame][collapse])";
			}
		}

		/* Validate primary alpha is A-Z */
		{
			char a = *alpha_pos;
			if (a >= 'a' && a <= 'z')
				a = a - 'a' + 'A';
			if (a < 'A' || a > 'Z')
				return "Extended CAPCODE: invalid alpha prefix (expect A-Z)";
		}

		/* Validate trailing digits */
		{
			const char *d;
			for (d = alpha_pos + 1; *d; d++) {
				if (*d < '0' || *d > '9')
					return "Extended CAPCODE: address must be numeric digits after alpha prefix";
			}
		}

		digits = alpha_pos + 1;
	}

	capcode = strtoull(digits, NULL, 10);
	if (!flex_capcode_valid(capcode)) {
		static char errbuf[128];
		snprintf(errbuf, sizeof(errbuf),
			 "Invalid FLEX capcode (short: %" PRIu64 "-%" PRIu64
			 ", long: %" PRIu64 "-%" PRIu64 ")",
			 (uint64_t)FLEX_SHORT_ADDR_MIN, (uint64_t)FLEX_SHORT_ADDR_MAX,
			 (uint64_t)FLEX_LONG_ADDR_MIN, (uint64_t)FLEX_LONG_ADDR_MAX);
		return errbuf;
	}

	return NULL;
}

int call_down_setup(int callref, const char *caller_id, enum number_type __attribute__((unused)) caller_type, const char *dialing)
{
	sender_t *sender;
	flex_t *flex;
	const char *message;
	flex_msg_t *msg;

	/* find transmitter */
	for (sender = sender_head; sender; sender = sender->next) {
		flex = (flex_t *) sender;
		if (flex->tx)
			break;
	}
	if (!sender) {
		LOGP(DFLEX, LOGL_NOTICE, "Cannot page, no transmitting station available, rejecting!\n");
		return -CAUSE_NOCHANNEL;
	}

	/* get message */
	if (caller_id[0])
		message = caller_id;
	else
		message = flex->default_message;

	/* parse capcode and create message.
	 * Supports both plain numeric and Extended CAPCODE format
	 * (e.g. "3E007005031" → address=007005031). */
	{
		uint64_t capcode;
		const char *dp = dialing;
		const char *alpha_pos = NULL;
		int i;

		/* Find last alpha character — if present, digits after it
		 * are the numeric address (Extended CAPCODE format). */
		for (i = 0; dp[i]; i++) {
			char ch = dp[i];
			if ((ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z'))
				alpha_pos = &dp[i];
		}

		if (alpha_pos && *(alpha_pos + 1))
			capcode = strtoull(alpha_pos + 1, NULL, 10);
		else
			capcode = strtoull(dialing, NULL, 10);

		LOGP(DFLEX, LOGL_INFO, "Paging capcode '%" PRIu64 "' (%s) (dialed '%s') with %s message '%s'.\n",
		     capcode, flex_capcode_type_name(capcode), dialing, flex_msg_type_name(flex->default_msg_type), message);

		if (flex->default_msg_type == FLEX_MSG_TYPE_HEX &&
		    flex_hex_header_validate((int)strlen(message), flex->default_blocking_length, 0)) {
			LOGP(DFLEX, LOGL_NOTICE,
			     "Rejecting hex capcode %" PRIu64 ": %d bits, not a multiple of the blocking length.\n",
			     capcode, (int)strlen(message) * 4);
			return -CAUSE_INVALNUMBER;
		}
		msg = flex_msg_create(flex, capcode, flex->default_msg_type,
				      message, strlen(message));
		if (!msg)
			return -CAUSE_INVALNUMBER;
		pages_add(&msg->page, msg);
	}

	call_up_release(callref, CAUSE_NORMAL);

	return 0;
}

void call_down_answer(int __attribute__((unused)) callref, struct timeval __attribute__((unused)) *tv_meter)
{
}

void call_down_proceeding(int __attribute__((unused)) callref)
{
}

void call_down_disconnect(int callref, int cause)
{
	call_up_release(callref, cause);
}

void call_down_release(int __attribute__((unused)) callref, int __attribute__((unused)) cause)
{
}

void call_down_audio(void __attribute__((unused)) *decoder, void __attribute__((unused)) *decoder_priv, int __attribute__((unused)) callref, uint16_t __attribute__((unused)) sequence, uint8_t __attribute__((unused)) marker, uint32_t __attribute__((unused)) timestamp, uint32_t __attribute__((unused)) ssrc, uint8_t __attribute__((unused)) *payload, int __attribute__((unused)) payload_len)
{
}

void dump_info(void) {}

void dump_scheduler_hotkey(void)
{
	flex_t *flex = (flex_t *)sender_head;
	flex_dump_scheduler(flex);
}
