/* ERMES scheduler: batch clock and batch filling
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

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <pthread.h>
#include <time.h>
#include <sys/time.h>
#include <unistd.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/main_mobile.h"
#include "../libmobile/get_time.h"
#include "../libmobile/clock_monitor.h"
#include "../libmobile/clock_drift.h"
#include "ermes.h"
#include "ssi.h"
#include "scheduler.h"

#define CHAN ermes->sender.kanal
#define MAX_PAGES	ERMES_MAX_IA	/* pages per batch: as many as it has initial addresses (Table 1) */

double ermes_clock_offset = 0.0;
double ermes_tx_latency = -1.0;	/* < 0: dsp_buffer */
int ermes_group_fig16 = 0;
double ermes_lastnum_interval = ERMES_LASTNUM_INTERVAL_S;
double ermes_lastnum_ttl = ERMES_LASTNUM_TTL_S;
const struct ermes_test_signal *ermes_test_signal = NULL;

/* Network time (seconds since the epoch) at the start of the batch being built: the start of
 * the first batch plus the codewords sent since, so it follows the samples, not the wall clock */
static double network_time(const ermes_t *ermes)
{
	return ermes->clock_start + (double)ermes->cw_sent * ERMES_CW_BITS / ERMES_BIT_RATE;
}

/* Lock the batches to UTC (§4.1 p.10, §12): subsequences start every 12 s from the UTC minute,
 * the batches at fixed codeword offsets. Find where the first sample will be on the air in this
 * grid - the batch and the bit in it - so the transmission starts in the middle of that batch.
 * Every start then keeps the same grid, as a real network: a pager that synchronised before keeps
 * waking at the right time (with a grid shifted at every start it wakes too early or too late,
 * misses its batch and is lost until it searches again). */
/* The grid of the network: computed once, by the first channel that starts; every channel takes
 * the same, so all channels send the same time slot at the same sample (they are fed the same
 * number of samples, libmobile) */
static struct {
	int		done;
	int		cycle, ssn, slot, skip_bits;
	double		clock_start;
	/* the UTC re-lock: decided once per batch boundary (the codewords sent before it), the
	 * same step for every channel */
	uint64_t	relock_cw;
	double		relock_s;
	int		relock_init, relock_logged;
	double		relock_log_at;
	clock_grid_t	cg;
} grid;

int ermes_utc_relock = 0;

/* The system clock against UTC (NTP): the grid is set from it at the start. ETS 300 133-4 §12.4
 * wants the cycles within ±2 ms of UTC; better than NTP is not possible this way. Said once. */
static void system_clock_check(void)
{
	const char *how;
	double est;
	int state;

	if (sample_clock_active())
		return;	/* a run of wave files: the samples are the time */
	state = clock_ntp_state(&est, &how);
	if (state < 0) {
		LOGP(DERMES, LOGL_NOTICE, "System clock: its NTP state can't be read; the grid is set from it (ETS 300 133-4 §12.4: within ±2 ms of UTC).\n");
		return;
	}
	if (!state) {
		LOGP(DERMES, LOGL_NOTICE, "System clock NOT synchronised (NTP): the grid is set from it, ETS 300 133-4 §12.4 wants the cycles within ±2 ms of UTC. Run chrony or ntpd (timedatectl set-ntp true).\n");
		return;
	}
	if (est < 0.0) {
		LOGP(DERMES, LOGL_INFO, "System clock: synchronised by %s (SNTP, no error estimate, typically a few ms; chrony gives an estimate and better time).\n", how);
		return;
	}
	LOGP(DERMES, (est > 2e-3) ? LOGL_NOTICE : LOGL_INFO,
	     "System clock: NTP synchronised, estimated error %.2f ms%s\n", est * 1e3,
	     (est > 2e-3) ? " - more than the ±2 ms of ETS 300 133-4 §12.4: a better time source (local NTP server, GPS)" : "");
}

static void start_time(ermes_t *ermes)
{
	struct timeval tv;
	struct tm tm;
	double now, into_ssn, bits;
	time_t minute;
	int slot, skip;

	if (grid.done) {
		ermes->cycle = grid.cycle;
		ermes->ssn = grid.ssn;
		ermes->slot = grid.slot;
		ermes->skip_bits = grid.skip_bits;
		ermes->clock_start = grid.clock_start;
		ermes->cw_sent = 0;
		ermes->batch_abs = ermes_batch_index(ermes->cycle, ermes->ssn, ermes->slot);
		ermes->started = 1;
		return;
	}
	system_clock_check();
	gettimeofday(&tv, NULL);
	/* the first sample made now is on the air after the latency and the premodulation filter */
	now = tv.tv_sec + tv.tv_usec / 1e6 + ermes_clock_offset
	    + ((ermes_tx_latency >= 0) ? ermes_tx_latency : dsp_buffer / 1000.0) + ermes->premod_delay;
	minute = (time_t)now - ((time_t)now % 60);
	gmtime_r(&minute, &tm);
	ermes->cycle = tm.tm_min;
	into_ssn = now - minute;
	ermes->ssn = (int)(into_ssn / ERMES_SUBSEQUENCE_S);
	into_ssn -= ermes->ssn * ERMES_SUBSEQUENCE_S;
	bits = into_ssn * ERMES_BIT_RATE;
	for (slot = ERMES_BATCHES - 1; slot > 0; slot--) {
		if (bits >= (double)ermes_batch_offset(slot) * ERMES_CW_BITS)
			break;
	}
	ermes->slot = slot;
	/* whole symbols into the batch */
	skip = ((int)(bits - (double)ermes_batch_offset(slot) * ERMES_CW_BITS)) & ~1;
	if (skip >= ermes_batch_length(slot) * ERMES_CW_BITS)
		skip = ermes_batch_length(slot) * ERMES_CW_BITS - 2;
	ermes->skip_bits = skip;
	/* the network time of the first batch is its start in the grid */
	ermes->clock_start = (double)minute + ermes->ssn * ERMES_SUBSEQUENCE_S
			   + (double)ermes_batch_offset(ermes->slot) * ERMES_CW_BITS / ERMES_BIT_RATE;
	ermes->cw_sent = 0;
	ermes->batch_abs = ermes_batch_index(ermes->cycle, ermes->ssn, ermes->slot);
	ermes->started = 1;
	grid.cycle = ermes->cycle;
	grid.ssn = ermes->ssn;
	grid.slot = ermes->slot;
	grid.skip_bits = ermes->skip_bits;
	grid.clock_start = ermes->clock_start;
	grid.done = 1;
	LOGP_CHAN(DERMES, LOGL_INFO, "Transmission starts locked to %s UTC %02d:%02d:%06.3f: minute (cycle) %d, subsequence %d, time slot %d, %d bits into the batch\n",
		  ermes_clock_offset ? "network time (--clock)" : "", tm.tm_hour, tm.tm_min, now - minute,
		  ermes->cycle, ermes->ssn, ermes->slot, skip);
}

/* 1 if this channel may carry pages for the receiver: its FSI has the receiver's FSN; a receiver
 * whose FSN is not known (not in the book) goes on any channel, the first with room */
static int fsn_on_channel(const ermes_t *ermes, uint32_t local_address, int opid)
{
	const ermes_subscriber_t *s = ermes_book_find(local_address, opid, 0);

	if (!s || s->fsn < 0)
		return 1;
	return ermes_fsi_has_fsn(ermes->net.fsi, s->fsn);
}

int ermes_scheduler_reachable(uint32_t local_address, int opid)
{
	sender_t *s;

	for (s = sender_head; s; s = s->next) {
		if (fsn_on_channel((ermes_t *)s, local_address, opid))
			return 1;
	}
	return 0;
}

static void next_slot(ermes_t *ermes)
{
	ermes->batch_abs++;
	if (++ermes->slot < ERMES_BATCHES)
		return;
	ermes->slot = 0;
	if (++ermes->ssn < ERMES_SUBSEQUENCES)
		return;
	ermes->ssn = 0;
	ermes->cycle = (ermes->cycle + 1) % ERMES_CYCLES;
}

/*
 * Group calls (§10.3, §10.8.2). A channel sends one group call at a time, for the members it
 * carries, one stage per batch, one after another. Stage 1: a member's initial address alone in its
 * own batch; it then searches its local address "in subsequent batches" (§10.3 - not in the current
 * one, as for an individual call, §10.2). Stage 2: in the next batch, a header to its local
 * address with its own next number and AII 1, AIT 111, AIN = CTAP (no initial address, no data).
 * With --group-fig16 stage 2 goes with stage 1, in the member's own batch (-5 §7.8 Fig.16).
 * Stage 3: in the batch after the last member's stage 2, the message itself to the common
 * temporary address with number 00000, ended as any message (EOM, fill, delimiter). The call ends
 * there. The members search 12 s from the start of the batch with their initial address (§10.8.2
 * p.35), counted in batches (code.h ermes_group_searching: 12 s = 16 batches, a message must
 * begin in the 15 after it): a call starts at a time slot from which its members' batches, plus
 * the two batches of stage 2 and 3, are within that; the CTAP is held and free again from the
 * 16th batch after the last member's initial address ("should not be started within 12 seconds
 * of ... the beginning of the batch containing the initial address of the last member").
 *
 * Other traffic goes on during a call (-4 §10.3 Fig.21 p.33 has the stages in batches F, I, K of
 * a channel in use): in each batch the stages are placed first, then the pages to non-members by
 * priority in the room left, then the automatic lastnums in what is still spare. The stages are
 * never pushed out or delayed: a page that does not fit waits (the batch builder takes the pages
 * in the order given and stops at the first that does not fit), and while a call is on (and
 * while its text runs on) no other message runs on into the next batch (page.whole) - the rest of
 * a message comes first in a batch (§10.5) and could leave no room for a stage. For the same
 * reason a call starts only in a batch with no rest running on; that is the only wait: the first
 * batch that could hold a stage is the one after the rest ends, and that is where it starts. On
 * the air the messages are in ascending local address (frame.c): a member's stage 2 header among
 * the others by its own address, stage 3 to the CTA (eighteen ones: the highest) after all of
 * them except a last=1 page; a receiver searching stops at a higher address than the one it looks
 * for, so it reaches both. A member gets no other message (no page, no lastnum: that one is
 * dropped, the pointer carries a number) from the call's start until the batch after the one
 * where its text ends (also when it runs on); in the hold it does. Individual pages to members
 * queued before the call go first; pages to others never hold a call.
 */

const char *ermes_ctap_state_name(enum ermes_ctap_state state)
{
	switch (state) {
	case ERMES_CTAP_FREE:		return "free";
	case ERMES_CTAP_ADDRESSING:	return "addressing";
	case ERMES_CTAP_MESSAGE:	return "message";
	case ERMES_CTAP_HOLD:		return "hold";
	}
	return "?";
}

static void ctap_state(ermes_t *ermes, int c, enum ermes_ctap_state state, const char *why)
{
	ermes_ctap_slot_t *s = &ermes->ctap[c];

	LOGP_CHAN(DERMES, LOGL_INFO, "CTAP %d: %s -> %s (%s)\n", c, ermes_ctap_state_name(s->state),
		  ermes_ctap_state_name(state), why);
	s->state = state;
}

/* this batch, for group_pages and group_sent: its count (ermes->batch_abs) + 1 (0 = never) */
static uint64_t batch_id(const ermes_t *ermes)
{
	return ermes->batch_abs + 1;
}

/* each batch: a message that ran on has ended, a hold has run out */
static void ctap_update(ermes_t *ermes)
{
	int c;

	for (c = 0; c < ERMES_CTAP_COUNT; c++) {
		ermes_ctap_slot_t *s = &ermes->ctap[c];

		if (s->state == ERMES_CTAP_MESSAGE && !ermes->carry.count)
			ctap_state(ermes, c, ERMES_CTAP_HOLD, "the message is sent");
		if (s->state == ERMES_CTAP_HOLD && ermes_ctap_reusable((long long)(batch_id(ermes) - s->last_ia)))
			ctap_state(ermes, c, ERMES_CTAP_FREE, "the members' search is over (16 batches after the last initial address)");
	}
}

/* 1 if the receiver is a member of a group call whose message is not sent yet: a CTAP of some
 * channel addressing or sending it (also while the message runs on into the next batches). Until
 * then it gets no other message. Once the message is sent the CTAP holds (not reused while the
 * members may still search for it) but the members take other messages from the next batch. */
static int in_group_call(uint32_t local_address)
{
	sender_t *sd;
	int c, i;

	for (sd = sender_head; sd; sd = sd->next) {
		ermes_t *e = (ermes_t *)sd;

		for (c = 0; c < ERMES_CTAP_COUNT; c++) {
			if (e->ctap[c].state == ERMES_CTAP_FREE || e->ctap[c].state == ERMES_CTAP_HOLD)
				continue;
			for (i = 0; i < e->ctap[c].members; i++) {
				if (e->ctap[c].member[i] == local_address)
					return 1;
			}
		}
	}
	return 0;
}

/* a page held by its FIFO keys (at=, cycle=, ssn=) and not started: it does not hold group calls
 * or cancel the automatic lastnum while it waits */
static int held(const ermes_msg_t *m, const ermes_t *ermes, double net_now)
{
	if (m->sent)
		return 0;
	return m->at > net_now || (m->cycle >= 0 && m->cycle != ermes->cycle) || (m->ssn >= 0 && m->ssn != ermes->ssn);
}

/* 1 if an individual page to a member of the group call gm (one this channel would serve) came
 * before it - a higher priority, or the same and earlier in the queue - and is not sent yet (or a
 * long message to it is under way): it goes first, its number before the pointer's. A
 * retransmission waiting for its time and a page held by its FIFO keys do not hold the call; pages
 * to other receivers never do. */
static int member_page_first(const ermes_t *ermes, const ermes_msg_t *gm, double net_now)
{
	const ermes_group_t *g = gm->group;
	const ermes_msg_t *o;
	int i, before = 1;

	for (o = ermes_queue.head; o; o = o->next) {
		if (o == gm) {
			before = 0;
			continue;
		}
		if (o->group || o->page.external)
			continue;
		if (o->priority > gm->priority || (o->priority == gm->priority && !before))
			continue;
		if ((o->sent && !o->long_total) || held(o, ermes, net_now))
			continue;
		for (i = 0; i < g->num; i++) {
			if (g->member[i] == o->page.local_address && !g->channel[i] && !g->done[i]
			 && fsn_on_channel(ermes, g->member[i], -1))
				return 1;
		}
	}
	return 0;
}

/* take the next group call with members this channel carries, if a CTAP is free */
static void group_start(ermes_t *ermes)
{
	ermes_msg_t *m;
	ermes_group_t *g;
	ermes_ctap_slot_t *s;
	char why[64];
	int prio, i, k, c, count, off, lo, hi;

	for (prio = ERMES_PRIORITY_HIGH; prio <= ERMES_PRIORITY_LOW; prio++) {
		for (m = ermes_queue.head; m; m = m->next) {
			if (m->priority != prio || !m->group)
				continue;
			g = m->group;
			/* the members it would serve, and the time slots of their batches from now */
			lo = ERMES_BATCHES;
			hi = -1;
			for (count = 0, i = 0; i < g->num; i++) {
				if (g->channel[i] || g->done[i] || !fsn_on_channel(ermes, g->member[i], -1))
					continue;
				count++;
				off = (ermes_address_batch(g->member[i]) - ermes_channel_batch(ermes->channel, ermes->slot)
				       + ERMES_BATCHES) % ERMES_BATCHES;
				if (off < lo)
					lo = off;
				if (off > hi)
					hi = off;
			}
			if (!count)
				continue;
			/* in the order they came: a page to a member before it goes first */
			if (member_page_first(ermes, m, network_time(ermes))) {
				LOGP_CHAN(DERMES, LOGL_DEBUG, "Group call waits for a page to a member that came before it\n");
				return;
			}
			/* a member with a long message under way waits for its end (§10.4: no other
			 * number between its submessages) */
			for (i = 0; i < g->num; i++) {
				ermes_msg_t *o;

				for (o = ermes_queue.head; o; o = o->next) {
					if (!o->group && o->long_total && o->long_sent && !o->page.external
					 && o->page.local_address == g->member[i])
						break;
				}
				if (o) {
					LOGP_CHAN(DERMES, LOGL_DEBUG, "Group call waits for the end of a long message to a member\n");
					return;
				}
			}
			/* stage 3 two batches after the last initial address (with --group-fig16 one, the
			 * same plan), beginning within the first member's search: +1..+15 (§10.8.2, in
			 * batches) */
			if (!ermes_group_searching(hi + 2 - lo)) {
				LOGP_CHAN(DERMES, LOGL_DEBUG, "Group call waits for a time slot from which its stages fit\n");
				return;
			}
			/* all members of a group get the same CTA (-4 §10.3 p.32): the first channel takes
			 * a CTAP free on every channel, the others use the same one when it is free there */
			if (g->ctap >= 0) {
				c = g->ctap;
				k = (ermes->ctap[c].state == ERMES_CTAP_FREE) ? 0 : ERMES_CTAP_COUNT;
			} else {
				for (k = 0; k < ERMES_CTAP_COUNT; k++) {
					sender_t *sd;

					c = (ermes->ctap_next + k) % ERMES_CTAP_COUNT;
					for (sd = sender_head; sd; sd = sd->next) {
						if (((ermes_t *)sd)->ctap[c].state != ERMES_CTAP_FREE)
							break;
					}
					if (!sd)
						break;
				}
			}
			if (k == ERMES_CTAP_COUNT) {
				LOGP_CHAN(DERMES, LOGL_DEBUG, "Group call waits for a free CTAP\n");
				return;
			}
			g->ctap = c;
			s = &ermes->ctap[c];
			for (count = 0, i = 0; i < g->num; i++) {
				if (!g->channel[i] && !g->done[i] && fsn_on_channel(ermes, g->member[i], -1)) {
					g->channel[i] = ermes;
					s->member[count++] = g->member[i];
				}
			}
			g->active++;
			s->msg = m;
			s->members = s->left = s->ia_left = count;
			s->first = -1.0;
			s->first_ia = s->last_ia = 0;
			s->last_pointer_at = 0;
			ermes->group_ctap = c;
			ermes->ctap_next = (c + 1) % ERMES_CTAP_COUNT;
			snprintf(why, sizeof(why), "a group call to %d receiver(s)", count);
			ctap_state(ermes, c, ERMES_CTAP_ADDRESSING, why);
			LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call starts: %d receiver(s) on this channel, the message to %s\n",
				  count, ermes_print_address(ermes_cta(c)));
			return;
		}
	}
}

/* Long messages (-4 §10.4 p.33-34). One submessage per batch of the receiver's type (each is
 * initially addressed as a message), in order, all with the message's number. While one is under
 * way (its first submessage sent) the receiver gets nothing else: its receiver counts the bits of
 * the message with that number. */
static int same_receiver(const ermes_page_t *a, const ermes_page_t *b)
{
	return a->local_address == b->local_address && ERMES_PAGE_OPID(a) == ERMES_PAGE_OPID(b);
}

static int long_busy(const ermes_msg_t *m)
{
	const ermes_msg_t *o;

	for (o = ermes_queue.head; o; o = o->next) {
		if (o != m && !o->group && o->long_total && o->long_sent && same_receiver(&o->page, &m->page))
			return 1;
	}
	return 0;
}

/* "The maximum time between the transmission of submessages shall not exceed the time between the
 * start of an active cycle and the start of the next active cycle, defined by HNL or ENL, plus one
 * minute" (-4 §10.4 p.34, -5 §6.5.1 p.16): seconds, from the receiver's active cycles (§11.4 Table
 * 19; with HNL 5 one active cycle in 60 for some addresses) */
static double long_gap_max(const ermes_msg_t *m)
{
	int c, last = -1, gap = 0;

	for (c = 0; c < 2 * ERMES_CYCLES; c++) {
		if (!ermes_book_active_cycle(m->page.local_address, ERMES_PAGE_OPID(&m->page), c % ERMES_CYCLES))
			continue;
		if (last >= 0 && c - last > gap)
			gap = c - last;
		last = c;
	}
	return gap * 60.0 + 60.0;
}

/* Automatic retransmission of the last message number (ETS 300 133-2 §4.3.1.3.3 p.20: "assumed to
 * take place during low traffic time", optional, per subscriber, "only ... when the message number
 * is provided"; -3 §6.1.3.12 p.41: a flag in the receiver's record, "the last message number may
 * be automatically sent ... Transmission intervals shall be determined by the network operator.
 * The low traffic time shall be defined by the network operator"; -3 Table E.8 Note 6 p.247: not
 * for group calls). Ours: low traffic = the room a batch has spare. A batch is first made of the
 * real traffic as always; then, as filler, the receivers of its type that are due (lastnum=1, a
 * number given, --lastnum-interval since their last page or lastnum) and listen now get a lastnum
 * (AII 1, AIT 100, AIN 0001, AIF zero length: -4 Table 15 p.22) if it fits without costing a
 * codeblock (ermes_build_batch_fill). The longest overdue first. One that does not fit stays
 * pending; --lastnum-ttl after its first chance it is dropped and tried again an interval later.
 * A page to the receiver waiting (also a retransmission or a group call it is in) cancels it: the
 * page carries the number. Pages held by at=, cycle=, ssn= do not. */

/* 1 if a page to the receiver is waiting (not held by its FIFO keys) or a group call it is in has
 * not sent it its pointer yet */
static int lastnum_page_waiting(const ermes_subscriber_t *s, const ermes_t *ermes, double net_now)
{
	const ermes_msg_t *m;
	int i;

	if (s->opid < 0 && in_group_call(s->local_address))
		return 1;
	for (m = ermes_queue.head; m; m = m->next) {
		if (m->group) {
			if (s->opid >= 0)
				continue;
			for (i = 0; i < m->group->num; i++) {
				if (m->group->member[i] == s->local_address && !m->group->done[i])
					return 1;
			}
			continue;
		}
		if (m->page.local_address == s->local_address && ERMES_PAGE_OPID(&m->page) == s->opid
		 && !held(m, ermes, net_now))
			return 1;
	}
	return 0;
}

/* Every batch: the due lastnums, their cancels and drops; the ones that may go in this batch into
 * fill[] (longest overdue first) with their book entries in who[]. Returns how many. */
static int lastnum_fillers(ermes_t *ermes, const ermes_batch_time_t *t, double net_now,
			   ermes_page_t *fill, ermes_subscriber_t **who, int max)
{
	ermes_subscriber_t *s;
	int i, j, n = 0;

	for (i = 0; (s = ermes_book_entry(i)); i++) {
		/* a common temporary address is no receiver's: never (-3 Table E.8 Note 6 p.247) */
		if (!s->lastnum || !s->number || ermes_is_cta(s->local_address)) {
			s->lastnum_pending = 0;
			continue;
		}
		/* the interval counts from the start of the run for a receiver not paged since */
		if (!s->last_sent) {
			s->last_sent = net_now;
			continue;
		}
		if (net_now - s->last_sent < ermes_lastnum_interval)
			continue;
		if (lastnum_page_waiting(s, ermes, net_now)) {
			if (s->lastnum_pending)
				LOGP_CHAN(DERMES, LOGL_INFO, "Automatic lastnum to %s cancelled: a page to it is waiting, it carries the number.\n",
					  ermes_book_name(s->local_address, s->opid));
			s->lastnum_pending = 0;
			continue;
		}
		if (s->lastnum_pending && net_now - s->lastnum_pending >= ermes_lastnum_ttl) {
			LOGP_CHAN(DERMES, LOGL_NOTICE, "Automatic lastnum to %s dropped: no room in its batches for %.0f s (--lastnum-ttl); next try in %.0f s.\n",
				  ermes_book_name(s->local_address, s->opid), net_now - s->lastnum_pending, ermes_lastnum_interval);
			s->lastnum_pending = 0;
			s->last_sent = net_now;
			continue;
		}
		/* this batch: its type, a channel of its frequency subset, a cycle it listens in (the
		 * checks of the real pages); also with a group call's stages (a member of a call is
		 * cancelled above: its pointer carries a number) */
		if (ermes_address_batch(s->local_address) != t->batch
		 || !fsn_on_channel(ermes, s->local_address, s->opid)
		 || !ermes_book_active_cycle(s->local_address, s->opid, t->cycle))
			continue;
		if (!s->lastnum_pending)
			s->lastnum_pending = net_now;
		if (n == max)
			continue;
		/* longest overdue first: the earliest last page (the interval is the same for all) */
		for (j = n; j > 0 && who[j - 1]->last_sent > s->last_sent; j--) {
			who[j] = who[j - 1];
			fill[j] = fill[j - 1];
		}
		who[j] = s;
		memset(&fill[j], 0, sizeof(fill[j]));
		fill[j].local_address = s->local_address;
		fill[j].category = ERMES_CAT_TONE;
		fill[j].last_number = 1;
		fill[j].external = (s->opid >= 0);
		fill[j].opid = (s->opid >= 0) ? s->opid : 0;
		/* the latest number (no page to it in this batch: that cancels it) */
		fill[j].number = ermes_number_peek(s->local_address, s->opid, -1);
		n++;
	}
	return n;
}

/* the pages of the group call in this batch: stage 1 of the members of this batch type, stage 2
 * of the members whose stage 1 was in an earlier batch, stage 3 after the last stage 2. Returns
 * how many. */
static int group_pages(ermes_t *ermes, const ermes_batch_time_t *t, ermes_msg_t **msgs, ermes_page_t *pages)
{
	ermes_ctap_slot_t *s = &ermes->ctap[ermes->group_ctap];
	ermes_msg_t *m = s->msg;
	ermes_group_t *g = m->group;
	uint64_t now = batch_id(ermes);
	int i, n = 0;

	for (i = 0; i < g->num && n < MAX_PAGES - 1; i++) {
		if (g->channel[i] != ermes || g->done[i])
			continue;
		if (!g->ia_at[i]) {
			/* stage 1: the initial address alone, in its own batch; with --group-fig16 the
			 * pointer with it (stage 1 and 2 in one batch, as -5 §7.8 Fig.16 "IA APT MD
			 * MESSAGE 1") */
			if (ermes_address_batch(g->member[i]) != t->batch
			 || !ermes_book_active_cycle(g->member[i], -1, t->cycle))
				continue;
			memset(&pages[n], 0, sizeof(pages[n]));
			pages[n].local_address = g->member[i];
			if (ermes_group_fig16) {
				pages[n].number = ermes_number_peek(g->member[i], -1, 0);
				pages[n].group_pointer = ermes->group_ctap + 1;
			} else
				pages[n].ia_only = 1;
			msgs[n++] = m;
		} else if (g->ia_at[i] < now) {
			/* stage 2: the pointer, in the batch after its initial address (it must begin
			 * within the member's search, +1..+15: placed first, it does) */
			if (!ermes_group_searching((long long)(now - g->ia_at[i])))
				LOGP_CHAN(DERMES, LOGL_ERROR, "Group call: the pointer to %s %d batches after its initial address, after its search (§10.8.2: 16 batches)\n",
					  ermes_print_address(g->member[i]), (int)(now - g->ia_at[i]));
			memset(&pages[n], 0, sizeof(pages[n]));
			pages[n].local_address = g->member[i];
			pages[n].number = ermes_number_peek(g->member[i], -1, 0);
			pages[n].group_pointer = ermes->group_ctap + 1;
			pages[n].no_ia = 1;
			msgs[n++] = m;
		}
	}
	/* stage 3: in the batch after the last stage 2 */
	if (!s->left && s->last_pointer_at && s->last_pointer_at < now) {
		pages[n] = m->page;
		pages[n].local_address = ermes_cta(ermes->group_ctap);
		pages[n].number = 0;
		msgs[n++] = m;
	}
	/* a batch of stage 2 or 3 with no initial address gets a PAD in its address partition
	 * (ermes_build_batch) */
	return n;
}

/* after the batch: the pages of the group call that went out */
static void group_sent(ermes_t *ermes, const ermes_batch_time_t *t, const ermes_page_t *pages, int n, int sent,
		       double net_now)
{
	int c = ermes->group_ctap;
	ermes_ctap_slot_t *s = &ermes->ctap[c];
	ermes_msg_t *m = s->msg;
	ermes_group_t *g = m->group;
	int i, j, all;

	if (sent < n)
		LOGP_CHAN(DERMES, LOGL_ERROR, "Group call: %d of its %d message(s) did not fit in batch %c\n",
			  n - sent, n, ermes_batch_name(t->batch));
	for (i = 0; i < sent; i++) {
		if (pages[i].ia_only || (pages[i].group_pointer && !pages[i].no_ia)) {
			for (j = 0; j < g->num; j++) {
				if (g->member[j] == pages[i].local_address)
					g->ia_at[j] = batch_id(ermes);
			}
			s->ia_left--;
			if (!s->first_ia) {
				s->first_ia = batch_id(ermes);
				s->first = net_now;
			}
			s->last_ia = batch_id(ermes);
			LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call to %s: stage 1, the initial address; at minute %d, subsequence %d, time slot %d\n",
				  ermes_print_address(pages[i].local_address), t->cycle, t->ssn, t->slot);
			if (pages[i].ia_only)
				continue;
			/* Fig.16: the pointer with it, below */
		}
		if (pages[i].group_pointer) {
			if (ermes_number_next(pages[i].local_address, -1) != pages[i].number)
				LOGP_CHAN(DERMES, LOGL_ERROR, "Message number %d taken out of order\n", pages[i].number);
			for (j = 0; j < g->num; j++) {
				if (g->member[j] == pages[i].local_address)
					g->done[j] = 1;
			}
			s->left--;
			s->last_pointer_at = batch_id(ermes);
			/* the pointer carries its number: the automatic lastnum's interval starts again */
			{
				ermes_subscriber_t *b = ermes_book_find(pages[i].local_address, -1, 0);

				if (b)
					b->last_sent = net_now;
			}
			LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call to %s: stage 2, %s; at minute %d, subsequence %d, time slot %d\n",
				  ermes_print_address(pages[i].local_address), ermes_page_str(&pages[i]), t->cycle, t->ssn, t->slot);
			continue;
		}
		/* stage 3 */
		LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call message to %s (stage 3), %d batches (%.1f s) after the first member's batch: %s; at minute %d, subsequence %d, time slot %d\n",
			  ermes_print_address(pages[i].local_address), (int)(batch_id(ermes) - s->first_ia), net_now - s->first,
			  ermes_page_str(&pages[i]), t->cycle, t->ssn, t->slot);
		if (!ermes_group_searching((long long)(batch_id(ermes) - s->first_ia)))
			LOGP_CHAN(DERMES, LOGL_ERROR, "Group call message %d batches after the first member's batch: its receivers search only %d (12 s, §10.8.2)\n",
				  (int)(batch_id(ermes) - s->first_ia), ERMES_GROUP_SEARCH_BATCHES - 1);
		/* the CTAP is held until the 16th batch after the last member's initial address
		 * (ctap_update) */
		s->msg = NULL;
		ermes->group_ctap = -1;
		if (ermes->carry.count)
			ctap_state(ermes, c, ERMES_CTAP_MESSAGE, "the message runs on into the next batches");
		else
			ctap_state(ermes, c, ERMES_CTAP_HOLD, "the message is sent");
		g->active--;
		for (all = 1, j = 0; j < g->num; j++)
			all &= g->done[j];
		if (all && !g->active)
			ermes_queue_remove(&ermes_queue, m);
	}
}

/* The UTC re-lock (--utc-relock, §12.4: the start of each cycle within ±2 ms of UTC). The grid is
 * set from UTC once and then counted in samples, so it walks off UTC at the device clock's rate
 * (4.4 ppm: 2 ms in 8 min). Before each batch - never inside one - the timing moves by a small
 * step toward where the device's rate says the grid should be (clock_drift.h: --sdr-ppm's rate,
 * corrected by NTP only where that is certain; at most 30 µs a batch). Every channel takes the
 * step decided at the same boundary. Returns the step (s, +: the batch starts earlier). */
static double relock_step(ermes_t *ermes)
{
	double interval = (double)ermes_batch_length(ermes->slot) * ERMES_CW_BITS / ERMES_BIT_RATE;
	double skew = 0.0;
#ifdef HAVE_SDR
	double elapsed, prior, eps, step;
	clock_fit_t utc;
	int dry;
#endif

#ifdef TEST_RELOCK_SKEW_PPM
	/* test hook (a build of its own): the batches made late by this rate, as a device clock
	 * that slow would, and the rate added to what the re-lock takes from --sdr-ppm */
	skew = TEST_RELOCK_SKEW_PPM * 1e-6;
#endif
	if (!ermes->cw_sent)
		return 0.0;	/* the first batch: just locked */
	if (grid.relock_cw == ermes->cw_sent)
		return grid.relock_s;	/* another channel at the same boundary */
	grid.relock_cw = ermes->cw_sent;
	grid.relock_s = -skew * interval;
#ifdef HAVE_SDR
	if (!ermes_utc_relock || sample_clock_active() || clock_monitor_utc(&utc, &eps, &prior) < 0)
		return grid.relock_s;
	prior -= skew;
	if (!grid.relock_init) {
		clock_grid_init(&grid.cg, prior);
		grid.relock_init = 1;
	}
	elapsed = network_time(ermes) - grid.clock_start;
	step = clock_grid_decide(&grid.cg, utc.n ? &utc : NULL, eps, prior, elapsed, interval);
	dry = (ermes_utc_relock == 1);
	if (!dry)
		grid.relock_s += step;
	/* rare: the first step, then every 10 minutes */
	if (grid.cg.steps && (!grid.relock_logged || elapsed - grid.relock_log_at >= 600.0)) {
		char rate[96];

		if (isinf(grid.cg.rate_bound))
			snprintf(rate, sizeof(rate), "%+.3f ppm (--sdr-ppm)", grid.cg.rate * 1e6);
		else
			snprintf(rate, sizeof(rate), "%+.3f ppm (--sdr-ppm and NTP, ± %.3f)", grid.cg.rate * 1e6, grid.cg.rate_bound);
		LOGP(DERMES, LOGL_INFO, "UTC re-lock%s: the cycles %s %+.3f ms earlier so far, %.0f min after the start, for the device at %s.\n",
		     dry ? " (dry run)" : "", dry ? "would be moved" : "moved", grid.cg.applied * 1e3, elapsed / 60.0, rate);
		grid.relock_logged = 1;
		grid.relock_log_at = elapsed;
	}
#endif
	return grid.relock_s;
}

int ermes_scheduler_next_batch(ermes_t *ermes)
{
	ermes_batch_time_t t;
	ermes_ssi_t ssi;
	ermes_page_t pages[MAX_PAGES], fill[MAX_PAGES];
	ermes_msg_t *msgs[MAX_PAGES], *m;
	ermes_subscriber_t *fill_who[MAX_PAGES];
	int fill_taken[MAX_PAGES];
	struct timeval tv;
	double now, net_now;
	int n = 0, nfill = 0, sent, i, carried, prio, ahead, group, ngroup, whole;

	/* a base station test signal (ETS 300 133-6 §6): the stream only, no batches, no UTC grid */
	if (ermes_test_signal) {
		if (!ermes->started) {
			LOGP_CHAN(DERMES, LOGL_NOTICE, "Test signal \"%s\" (ETS 300 133-6 %s): no batches, a pager can't synchronise to it.\n",
				  ermes_test_signal->name, ermes_test_signal->what);
			ermes->started = 1;
		}
		n = ermes_batch_length(0) * ERMES_CW_BITS;
		ermes_test_signal_bits(ermes_test_signal, &ermes->test_state, ermes->batch_bits, n);
		ermes->relock_s = 0.0;
		return n;
	}
	if (!ermes->started)
		start_time(ermes);
	ermes->relock_s = relock_step(ermes);

	t.cycle = ermes->cycle;
	t.ssn = ermes->ssn;
	t.slot = ermes->slot;
	t.batch = ermes_channel_batch(ermes->channel, ermes->slot);
	ermes_ssi_select(&ermes->net, &t, (time_t)network_time(ermes), &ermes->ssit_next, &ssi);

	/* the pages of this batch type, highest priority first, then in the order they came (head
	 * of the line in each priority class, ETS 300 133-3 §13.5.5.2 p.174). Each gets the next
	 * number of its address in this order (several of one address follow on); the numbers are
	 * taken only for the pages that are sent. */
	/* times of transmissions are network time, from the samples: it runs at the speed of the
	 * output, faster than the wall clock when only a wave file is written. The arrival of a page
	 * is wall clock (the source does not know the network time). */
	gettimeofday(&tv, NULL);
	now = tv.tv_sec + tv.tv_usec / 1e6;
	net_now = network_time(ermes);
	ctap_update(ermes);
	/* a call starts in a batch with no rest of a message running on: the rest comes first
	 * (§10.5) and may fill the batch */
	if (ermes->group_ctap < 0 && !ermes->carry.count)
		group_start(ermes);
	group = (ermes->group_ctap >= 0);
	/* the stages first: the other pages take the room they leave */
	if (group)
		n = group_pages(ermes, &t, msgs, pages);
	ngroup = n;
	/* while a call is on or its text runs on, no other message runs on into the next batch: a
	 * rest there would come before the stages (or keep the members waiting for their text's end) */
	for (whole = group, i = 0; i < ERMES_CTAP_COUNT; i++)
		whole |= (ermes->ctap[i].state == ERMES_CTAP_MESSAGE);
	for (prio = ERMES_PRIORITY_HIGH; prio <= ERMES_PRIORITY_LOW; prio++) {
		for (m = ermes_queue.head; m && n < MAX_PAGES; m = m->next) {
			if (m->group || m->priority != prio || ermes_address_batch(m->page.local_address) != t.batch)
				continue;
			/* only on a channel whose frequency subset has the receiver's FSN (§9.2) */
			if (!fsn_on_channel(ermes, m->page.local_address, ERMES_PAGE_OPID(&m->page)))
				continue;
			/* only in a cycle the receiver listens in (-4 §11.4: HNL at home, ENL abroad) */
			if (!ermes_book_active_cycle(m->page.local_address, ERMES_PAGE_OPID(&m->page), t.cycle))
				continue;
			/* a member of a group call gets nothing else until its message is sent */
			if (!m->page.external && in_group_call(m->page.local_address))
				continue;
			/* a retransmission waits for its time */
			if (m->sent && m->next_time > net_now)
				continue;
			/* the FIFO's cycle=, ssn= and at= (deferred delivery) */
			if ((m->cycle >= 0 && t.cycle != m->cycle) || (m->ssn >= 0 && t.ssn != m->ssn) || m->at > net_now)
				continue;
			/* a receiver with a long message under way gets nothing else (§10.4), also not
			 * in the batch that has a submessage of it */
			if (long_busy(m))
				continue;
			/* ... and after a last=1 page to it nothing more to it in the batch: it would go
			 * on the air before it with a higher number (§10.2: the numbers go up) */
			for (i = 0; i < n; i++) {
				if ((msgs[i]->long_total || pages[i].last) && same_receiver(&pages[i], &m->page))
					break;
			}
			if (i < n)
				continue;
			/* any number of messages to one receiver in a batch (§10.2), as room allows; the
			 * ones before it take the numbers ahead of it */
			for (ahead = 0, i = 0; i < n; i++) {
				if (pages[i].local_address == m->page.local_address
				 && ERMES_PAGE_OPID(&pages[i]) == ERMES_PAGE_OPID(&m->page))
					ahead += (msgs[i]->page.number < 0 && !msgs[i]->page.last_number);
			}
			/* lastnum: the latest number, including new ones before it in this batch; none
			 * sent yet: nothing to repeat */
			if (m->page.last_number && !ermes_number_peek(m->page.local_address, ERMES_PAGE_OPID(&m->page), ahead - 1)) {
				LOGP_CHAN(DERMES, LOGL_ERROR, "No message was sent to %s yet: no latest message number to send.\n",
					  ermes_print_address(m->page.local_address));
				ermes_queue_remove(&ermes_queue, m);
				break;
			}
			msgs[n] = m;
			pages[n] = m->page;
			pages[n].whole = whole;
			/* a retransmission keeps the number of its first transmission */
			if (m->page.last_number)
				pages[n].number = ermes_number_peek(m->page.local_address, ERMES_PAGE_OPID(&m->page), ahead - 1);
			else if (m->page.number < 0)
				pages[n].number = ermes_number_peek(m->page.local_address, ERMES_PAGE_OPID(&m->page), ahead);
			/* the next submessage of a long message; the later ones keep the number of the
			 * first (§10.4) */
			if (m->long_total) {
				pages[n].sub_from = m->long_sent;
				pages[n].sub_bits = m->long_total - m->long_sent;
				if (pages[n].sub_bits > m->long_part)
					pages[n].sub_bits = m->long_part;
				pages[n].sub_total = m->long_total;
			}
			n++;
		}
	}

	/* the automatic lastnums due, as filler in the room the batch has spare */
	nfill = lastnum_fillers(ermes, &t, net_now, fill, fill_who, MAX_PAGES - n);

	carried = ermes->carry.count;
	sent = ermes_build_batch_fill(&ermes->net, &t, &ssi, pages, n, fill, nfill, fill_taken, &ermes->carry,
				      ermes->batch_bits);
	if (sent < 0) {
		LOGP_CHAN(DERMES, LOGL_ERROR, "Failed to build batch %c, sending it idle.\n", ermes_batch_name(t.batch));
		ermes->carry.count = 0;
		sent = ermes_build_batch(&ermes->net, &t, &ssi, NULL, 0, NULL, ermes->batch_bits);
		n = 0;
		ngroup = 0;
		nfill = 0;
	}
	for (i = 0; i < nfill; i++) {
		ermes_subscriber_t *s = fill_who[i];

		if (!fill_taken[i])
			continue;
		LOGP_CHAN(DERMES, LOGL_NOTICE, "Automatic lastnum sent to %s, %.0f s after its last page or lastnum, in spare room: %s; at minute %d, subsequence %d, time slot %d\n",
			  ermes_book_name(s->local_address, s->opid), net_now - s->last_sent, ermes_page_str(&fill[i]),
			  t.cycle, t.ssn, t.slot);
		s->last_sent = net_now;
		s->lastnum_pending = 0;
	}
	if (carried)
		LOGP_CHAN(DERMES, LOGL_INFO, "Batch %c continues a message: %d codewords%s\n", ermes_batch_name(t.batch),
			  carried - ermes->carry.count, ermes->carry.count ? ", more in the next batch" : ", its end");
	else if (ermes->carry.count)
		LOGP_CHAN(DERMES, LOGL_INFO, "The last message of batch %c runs on into the next batch (%d codewords)\n",
			  ermes_batch_name(t.batch), ermes->carry.count);

	/* the builder sends the first pages given: the stages, then the others */
	if (group)
		group_sent(ermes, &t, pages, ngroup, (sent < ngroup) ? sent : ngroup, net_now);
	for (i = ngroup; i < sent; i++) {
		char when[64];

		m = msgs[i];
		/* the batch builder sends the first pages given (on the air in ascending order of
		 * local address; several to one address keep the order of their numbers) */
		if (m->page.number < 0 && !m->page.last_number) {
			if (ermes_number_next(m->page.local_address, ERMES_PAGE_OPID(&m->page)) != pages[i].number)
				LOGP_CHAN(DERMES, LOGL_ERROR, "Message number %d taken out of order\n", pages[i].number);
			m->page.number = pages[i].number;
		}
		if (!m->sent++) {
			m->first_time = net_now;
			snprintf(when, sizeof(when), "%.1f s after it came", now - m->queued);
		} else if (m->long_total)
			snprintf(when, sizeof(when), "submessage %d, %.0f s after the first", m->sent, net_now - m->first_time);
		else
			snprintf(when, sizeof(when), "transmission %d, %.0f s after the first", m->sent, net_now - m->first_time);
		LOGP_CHAN(DERMES, LOGL_NOTICE, "Page sent to %s, %s, %s: %s; at minute %d, subsequence %d, time slot %d%s\n",
			  ermes_print_address(m->page.local_address), ermes_priority_name(m->priority),
			  when, ermes_page_str(&pages[i]), t.cycle, t.ssn, t.slot,
			  m->retransmit ? "; again later" : "");
		/* for the automatic lastnum: the time of its last page */
		{
			ermes_subscriber_t *s = ermes_book_find(m->page.local_address, ERMES_PAGE_OPID(&m->page), 0);

			if (s)
				s->last_sent = net_now;
		}
		if (m->long_total) {
			if (m->long_sent && net_now - m->long_last > long_gap_max(m))
				LOGP_CHAN(DERMES, LOGL_ERROR, "Submessage %.0f s after the one before, more than the %.0f s of ETS 300 133-4 §10.4 p.34 (active cycle period + 1 min): the receiver may take the message as lost\n",
					  net_now - m->long_last, long_gap_max(m));
			m->long_sent += pages[i].sub_bits;
			m->long_last = net_now;
			if (m->long_sent < m->long_total)
				continue;
		}
		if (m->retransmit) {
			/* again with its number, the repeats spread over the window from the first
			 * transmission (ETS 300 133-2 §4.3.1.3.1): with 2 in 300 s at +150 s, +300 s */
			m->retransmit--;
			m->next_time = m->first_time + (double)m->retransmit_window * (m->retransmit_total - m->retransmit)
				       / m->retransmit_total;
			continue;
		}
		ermes_queue_remove(&ermes_queue, m);
	}
	LOGP_CHAN(DERMES, LOGL_DEBUG, "Batch %c at minute %d, subsequence %d, time slot %d: %s; %d page(s)\n",
		  ermes_batch_name(t.batch), t.cycle, t.ssn, t.slot, ermes_ssi_str(&ssi), sent);

	ermes->cw_sent += ermes_batch_length(ermes->slot);
	n = ermes_batch_length(ermes->slot) * ERMES_CW_BITS;
	next_slot(ermes);
	return n;
}
