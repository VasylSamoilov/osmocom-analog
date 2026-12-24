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
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <limits.h>
#include <pthread.h>
#include <time.h>
#include <sys/time.h>
#include <unistd.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/main_mobile.h"
#include "../libtime/get_time.h"
#include "../libmobile/clock_monitor.h"
#include "../libmobile/clock_drift.h"
#include "../libmobile/clock_ntp.h"
#include "ermes.h"
#include "ssi.h"
#include "scheduler.h"

#define CHAN ermes->sender.kanal
#define MAX_PAGES	ERMES_MAX_IA	/* pages per batch: as many as it has initial addresses (Table 1) */

double ermes_clock_offset = 0.0;
double ermes_tx_latency = -1.0;	/* < 0: dsp_buffer */
int ermes_group_fig16 = 0;
int ermes_long_exclusive = 0;
double ermes_lastnum_interval = ERMES_LASTNUM_INTERVAL_S;
double ermes_lastnum_ttl = ERMES_LASTNUM_TTL_S;
const struct ermes_test_signal *ermes_test_signal = NULL;
int ermes_tx = 1;

void (*ermes_trace_batch)(const ermes_t *ermes, const ermes_batch_time_t *t, const ermes_page_t *pages,
			  ermes_msg_t *const *msgs, const int *slot, int n, int ngroup, const ermes_page_t *fill,
			  int nfill, const ermes_batch_layout_t *layout) = NULL;
void (*ermes_trace_event)(const ermes_t *ermes, const char *what, const ermes_msg_t *m, int ctap, uint32_t la,
			  const char *why) = NULL;
#define TRACE_EVENT(what, m, ctap, la, why) \
	do { if (ermes_trace_event) ermes_trace_event(ermes, what, m, ctap, la, why); } while (0)

double (*ermes_time_source)(void) = NULL;

double ermes_system_time(void)
{
	struct timeval tv;

	if (ermes_time_source)
		return ermes_time_source();
	gettimeofday(&tv, NULL);
	return tv.tv_sec + tv.tv_usec / 1e6;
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
	double		clock_start;		/* network time of the first time slot ... */
	uint64_t	start_abs;		/* ... counted as batch_abs */
	/* the UTC re-lock: decided once per batch boundary (the codewords sent before it), the
	 * same step for every channel */
	uint64_t	relock_cw;
	double		relock_s;
	int		relock_init, relock_logged;
	double		relock_log_at;
	clock_grid_t	cg;
} grid;

int ermes_utc_relock = 0;

/* The start of the first time slot plus the codewords from it, so network time follows the samples,
 * not the wall clock */
double ermes_batch_time(uint64_t batch_abs)
{
	return grid.clock_start + (double)(ermes_batch_cw(batch_abs) - ermes_batch_cw(grid.start_abs)) * ERMES_CW_BITS / ERMES_BIT_RATE;
}

uint64_t ermes_time_batch(double net_time)
{
	double cw = (net_time - grid.clock_start) * ERMES_BIT_RATE / ERMES_CW_BITS;
	uint64_t b;

	if (cw <= 0.0)
		return grid.start_abs;
	b = ermes_cw_batch(ermes_batch_cw(grid.start_abs) + (uint64_t)cw);
	while (b > grid.start_abs && ermes_batch_time(b - 1) >= net_time)
		b--;
	while (ermes_batch_time(b) < net_time)
		b++;
	return b;
}

/* network time at the start of the batch being built */
static double network_time(const ermes_t *ermes)
{
	return ermes_batch_time(ermes->batch_abs);
}

/* The system clock against UTC (NTP): the grid is set from it at the start. ETS 300 133-4 §12.4
 * wants the cycles within ±2 ms of UTC; better than NTP is not possible this way. Said once,
 * when the NTP helper's first result is in (a copy, never waited for: the transmission starts
 * without it; called again at each batch until then). */
static void system_clock_check(void)
{
	static clock_ntp_t n = { .state = CLOCK_NTP_UNKNOWN };
	static int said;
	char text[320];

	if (said || sample_clock_active())
		return;	/* a run of wave files: the samples are the time */
	/* the clock monitor's helper (an SDR), else one of its own */
	clock_ntp_start();
	if (clock_ntp_get(&n) == 0 && !n.seq)
		return;
	said = 1;
	clock_ntp_describe(&n, text, sizeof(text));
	if (n.state == CLOCK_NTP_UNKNOWN) {
		LOGP(DERMES, LOGL_NOTICE, "System clock: its NTP state is not known (%s); the grid is set from it (ETS 300 133-4 §12.4: within ±2 ms of UTC).\n", n.why);
		return;
	}
	if (n.state != CLOCK_NTP_SYNC) {
		LOGP(DERMES, LOGL_NOTICE, "System clock NOT synchronised (%s): the grid is set from it, ETS 300 133-4 §12.4 wants the cycles within ±2 ms of UTC. Run chrony or ntpd (timedatectl set-ntp true).\n", n.why);
		return;
	}
	LOGP(DERMES, (n.eps > 2e-3) ? LOGL_NOTICE : LOGL_INFO,
	     "System clock: NTP %s%s\n", text,
	     (n.eps > 2e-3) ? " - more than the ±2 ms of ETS 300 133-4 §12.4: a better time source (chrony to a near server, GPS)" : "");
}

static void start_time(ermes_t *ermes)
{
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
	/* the first sample made now is on the air after the latency and the premodulation filter */
	now = ermes_system_time() + ermes_clock_offset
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
	grid.start_abs = ermes->batch_abs;
	grid.done = 1;
	LOGP_CHAN(DERMES, LOGL_INFO, "Transmission starts locked to %s UTC %02d:%02d:%06.3f: minute (cycle) %d, subsequence %d, time slot %d, %d bits into the batch\n",
		  ermes_clock_offset ? "network time (--clock)" : "", tm.tm_hour, tm.tm_min, now - minute,
		  ermes->cycle, ermes->ssn, ermes->slot, skip);
}

void ermes_scheduler_start(ermes_t *ermes)
{
	if (!ermes->started && !ermes_test_signal)
		start_time(ermes);
}

int ermes_scheduler_multichannel(void)
{
	return sender_head && sender_head->next;
}

const ermes_network_t *ermes_scheduler_network(void)
{
	return &((ermes_t *)sender_head)->net;
}

/* 1 if this channel may carry pages for the receiver: its FSI has the receiver's FSN (-4 §9.2
 * p.29-30: "All receivers shall be assigned an FSN"; a receiver looks for its messages only on the
 * channels whose FSI covers it). A receiver whose FSN is not known (no fsn= in the book): on the
 * one channel of a single channel network (FSI 30), on none of a network of several (user,
 * 2026-11-28: its pages are refused, ermes_msg_send) */
static int fsn_on_channel(const ermes_t *ermes, uint32_t local_address, int opid)
{
	const ermes_subscriber_t *s = ermes_book_find(local_address, opid, 0);

	if (!s || s->fsn < 0)
		return !ermes_scheduler_multichannel();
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
 * Group calls (-4 §10.3 p.32, §10.8.2 p.35, -5 §7.8 Fig.16 p.23). The 16 CTAPs are one table for
 * the network: a call takes a free one when it starts, the same CTA for all its members on every
 * channel (§10.3: "All receivers of a group shall receive the same CTA"; "used ... only for a
 * single group call"), and gives it back from the 16th batch after the start of the batch with the
 * last member's initial address (§10.8.2: "should not be started within 12 seconds of the
 * transmission of the beginning of the batch containing the initial address of the last member";
 * 16 batches = a subsequence = 12 s; no earlier reallocation). With none free a call waits.
 *
 * Each member is bound at the start to one channel carrying it (its FSN; the first one); per
 * channel the call has a part: stage 1, the member's initial address alone in its own batch (it
 * then searches "in subsequent batches", §10.3); stage 2, in a later batch, a header to its local
 * address with its own next number and AII 1, AIT 111, AIN = CTAP (with --group-fig16 with stage 1,
 * -5 Fig.16); stage 3, once on each channel with members, after the last pointer of that channel,
 * the text to the CTA with number 00000, ended as any message. The members search 12 s from the
 * start of their initial address's batch, counted in batches (code.h ermes_group_searching: a
 * message must begin in the 15 batches after it); the text must begin within 15 batches of the
 * first initial address of its channel.
 *
 * The model (user, 2026-11-28): when a call starts (its CTAP claimed), its members take no new
 * messages; what is already running to them finishes; then they get only their group entries
 * until the text has gone out on their channel. Other receivers are not affected. A call starts
 * (ours, on top of the standard) when at least one member is free, on each of its channels its
 * free members' batches lie so that the text can begin by +15, and the stages of all running calls
 * on the channel plus its own fit in one batch even in the worst case (group_admits; a text that
 * cannot fit whole in a batch runs on and is alone on its channel). The rest of a message already
 * running on comes first in its batches (§10.5); an initial address that does not fit after it
 * waits - the window starts with the first initial address on the air. A new message never gets
 * ahead of a waiting group entry: the entries go before every new message, and a new message runs
 * on only with a rest that leaves the next batch room for them (below). A member busy at the start - the rest of a message to it running on, the entries
 * of an earlier call (one call per receiver at a time), an earlier call still waiting for it, with
 * --long-exclusive its long message - gets its entries when it is free, if its pointer and then
 * the text can still begin by +15; otherwise it is dropped from the call with one log line (user
 * decision: best effort, no other try). A long message under way goes on between the entries.
 *
 * In a batch: the rest of a message from the batch before first (§10.5; the builder), then the
 * group entries (the older call first), then the pages to other receivers by priority in the room
 * left, then the automatic lastnums; a page that does not fit waits. While a call has a part on
 * the channel a message to another receiver runs on into the next batch only with a rest that
 * leaves the next batch room for the calls' entries (group_rest_room, page.rest_max; a longer one
 * waits, that batch only); a member with open entries never runs on. On the air the order is
 * as always (frame.c): initial addresses descending, messages ascending - a pointer among the
 * others by its member's address, the texts to the CTAs (eighteen ones and the pointer: the
 * highest) last, by CTAP, before only a last=1 page; a receiver searching stops only at a higher
 * address than the one it looks for. A member gets no other message (no page; its automatic
 * lastnum is dropped, the pointer carries a number) from the call's start until the batch after
 * the one where the text has gone out on its channel (also when it runs on).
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

#define GROUP_PARTS	MAX_SENDER

enum group_text {
	TEXT_WAIT = 0,	/* not sent on this channel yet */
	TEXT_RUNNING,	/* sent, its rest runs on into the next batches */
	TEXT_SENT,	/* gone out whole */
};

/* a call's members on one channel: their stages there, and the text once on it */
typedef struct group_part {
	ermes_t		*ermes;
	int		members, ptr_left;
	uint64_t	first_ia, last_ptr;	/* batch_id of its first initial address, last pointer */
	double		first_s;		/* network time of that first initial address (log text) */
	enum group_text	text;
	int		words, over;		/* its load, group_load() */
} group_part_t;

/* a CTAP of the network and the one call using it */
typedef struct ctap_slot {
	enum ermes_ctap_state	state;
	ermes_msg_t		*msg;
	int			seq;		/* start order: the older call's entries first */
	uint64_t		last_ia;	/* batch_id of the last member's initial address */
	int			nparts;
	group_part_t		part[GROUP_PARTS];
} ctap_slot_t;

static ctap_slot_t ctap_table[ERMES_CTAP_COUNT];
static int ctap_seq, ctap_next;
static uint64_t group_start_batch;	/* the batch the start pass ran for */

/* this batch: its count (ermes->batch_abs) + 1 (0 = never); the same on every channel */
static uint64_t batch_id(const ermes_t *ermes)
{
	return ermes->batch_abs + 1;
}

static void ctap_state(ermes_t *ermes, int c, enum ermes_ctap_state state, const char *why)
{
	ctap_slot_t *s = &ctap_table[c];

	if (s->state == state)
		return;
	LOGP_CHAN(DERMES, LOGL_INFO, "CTAP %d: %s -> %s (%s); at minute %d, subsequence %d, time slot %d\n", c,
		  ermes_ctap_state_name(s->state), ermes_ctap_state_name(state), why, ermes->cycle, ermes->ssn, ermes->slot);
	if (ermes_trace_event) {
		char text[160];

		snprintf(text, sizeof(text), "%s -> %s: %s", ermes_ctap_state_name(s->state), ermes_ctap_state_name(state), why);
		TRACE_EVENT("ctap", s->msg, c, 0, text);
	}
	s->state = state;
}

static group_part_t *slot_part(ctap_slot_t *s, const ermes_t *ermes)
{
	int k;

	for (k = 0; k < s->nparts; k++) {
		if (s->part[k].ermes == ermes)
			return &s->part[k];
	}
	return NULL;
}

/* the state from its parts: a pointer or text to send - addressing; a text running on - message;
 * all texts out - hold */
static void slot_recompute(ermes_t *ermes, int c)
{
	ctap_slot_t *s = &ctap_table[c];
	int k, wait = 0, running = 0;

	if (s->state == ERMES_CTAP_FREE)
		return;
	for (k = 0; k < s->nparts; k++) {
		wait |= (s->part[k].text == TEXT_WAIT);
		running |= (s->part[k].text == TEXT_RUNNING);
	}
	if (wait)
		ctap_state(ermes, c, ERMES_CTAP_ADDRESSING, "pointers or a text to send");
	else if (running)
		ctap_state(ermes, c, ERMES_CTAP_MESSAGE, "a text runs on into the next batches");
	else
		ctap_state(ermes, c, ERMES_CTAP_HOLD, "the text is sent on every channel");
}

/* each batch: a text that ran on on this channel has ended; a hold has run out (the 16th batch
 * after the last member's initial address): the CTAP is free, the call done */
static void ctap_update(ermes_t *ermes)
{
	int c;

	for (c = 0; c < ERMES_CTAP_COUNT; c++) {
		ctap_slot_t *s = &ctap_table[c];
		group_part_t *p;

		if (s->state == ERMES_CTAP_FREE)
			continue;
		p = slot_part(s, ermes);
		/* (the rest running on now may be another message's, which began in the batch where
		 * the text's rest ended) */
		if (p && p->text == TEXT_RUNNING && (!ermes->carry.count || ermes->carry.local_address != ermes_cta(c)))
			p->text = TEXT_SENT;
		slot_recompute(ermes, c);
		if (s->state == ERMES_CTAP_HOLD && ermes_ctap_reusable((long long)(batch_id(ermes) - s->last_ia))) {
			ctap_state(ermes, c, ERMES_CTAP_FREE, "the members' search is over: 16 batches after the last initial address");
			pages_sent(&s->msg->entry);
			ermes_queue_remove(&ermes_queue, s->msg);
			s->msg = NULL;
			s->nparts = 0;
		}
	}
}

/* 1 if the receiver is a member of a running call and its group entries are not all out: its
 * pointer not sent, or the text not yet gone out on its channel (also while it runs on). Until
 * then it gets no other message; from the batch after, it does. */
static int in_group_call_before(uint32_t local_address, int before_seq)
{
	int c, i;

	for (c = 0; c < ERMES_CTAP_COUNT; c++) {
		ctap_slot_t *s = &ctap_table[c];
		const ermes_group_t *g;

		/* (only calls started before the one asking: its member waits for those) */
		if (s->state == ERMES_CTAP_FREE || !s->msg || s->seq >= before_seq)
			continue;
		g = s->msg->group;
		for (i = 0; i < g->num; i++) {
			const group_part_t *p;

			/* (done without an initial address: dropped from the call) */
			if (g->member[i] != local_address || !g->channel[i] || (g->done[i] && !g->ia_at[i]))
				continue;
			p = slot_part(s, g->channel[i]);
			if (!g->done[i] || (p && p->text != TEXT_SENT))
				return 1;
		}
	}
	return 0;
}

static int in_group_call(uint32_t local_address)
{
	return in_group_call_before(local_address, INT_MAX);
}

/* a page held by its FIFO keys (at=, cycle=, ssn=) and not started: it does not hold group calls
 * or cancel the automatic lastnum while it waits */
static int held(const ermes_msg_t *m, const ermes_t *ermes, double net_now)
{
	if (m->sent)
		return 0;
	return m->at > net_now || (m->cycle >= 0 && m->cycle != ermes->cycle) || (m->ssn >= 0 && m->ssn != ermes->ssn);
}

/* 1 if a message to the receiver (home) is in progress: the rest of one running on, on any
 * channel; with --long-exclusive also a long message with submessages still to come. The
 * receiver gets a group call's entries when free (best effort, group_pages). */
static int in_progress(uint32_t local_address)
{
	const ermes_msg_t *o;
	sender_t *sd;

	for (sd = sender_head; sd; sd = sd->next) {
		const ermes_t *e = (const ermes_t *)sd;

		if (e->carry.count && !e->carry.external && e->carry.local_address == local_address)
			return 1;
	}
	if (!ermes_long_exclusive)
		return 0;
	for (o = ermes_queue.head; o; o = o->next) {
		if (!o->group && o->long_total && o->long_sent && !o->page.external && o->page.local_address == local_address)
			return 1;
	}
	return 0;
}

/* 1 if the receiver can't take a group call's entries now: a message to it in progress, or the
 * entries of a call started before (seq lower than before_seq; INT_MAX: any) still open */
static int member_busy(uint32_t local_address, int before_seq)
{
	return in_progress(local_address) || in_group_call_before(local_address, before_seq);
}

/* A part's load on its channel in the worst batch (codewords of the message partition): its
 * stages 1 and 2 (one pointer header and delimiter each, the initial addresses apart) or its text,
 * whichever is more - the text comes after all its pointers. over: the text does not fit whole
 * in a batch (it runs on, alone on the channel) */
static void group_load(const ermes_msg_t *m, int members, int *words, int *over)
{
	ermes_page_t p = m->page, q;
	int text, pointer;

	p.local_address = ermes_cta(0);
	p.number = 0;
	memset(&q, 0, sizeof(q));
	q.local_address = m->group->member[0];
	q.number = 1;
	q.group_pointer = 1;
	q.no_ia = 1;
	text = ermes_message_words(&p);
	pointer = ermes_message_words(&q);
	*words = (members * pointer > text) ? members * pointer : text;
	/* the leading delimiter of the partition, the short batches (slot 0) */
	*over = (1 + text > ermes_max_codeblocks(0, 0) * ERMES_CODEBLOCK_CW);
}

/* 1 if a new part (members, words, over) fits on the channel with the parts of the running calls
 * that still have entries there: all their entries in one batch, the worst case, in the room of a
 * short batch with all their initial addresses; a text that does not fit whole only alone */
static int group_admits(const ermes_t *ermes, int members, int words, int over)
{
	int c, ia = members, pages = members + 1, w = 1 + words, others = 0;

	for (c = 0; c < ERMES_CTAP_COUNT; c++) {
		ctap_slot_t *s = &ctap_table[c];
		const group_part_t *p;

		if (s->state == ERMES_CTAP_FREE || !(p = slot_part(s, ermes)) || p->text == TEXT_SENT)
			continue;
		if (p->over)
			return 0;
		others++;
		ia += p->members;
		pages += p->members + 1;
		w += p->words;
	}
	if (over)
		return !others;
	return ia <= ERMES_MAX_IA && pages <= MAX_PAGES && w <= ermes_max_codeblocks(0, ia) * ERMES_CODEBLOCK_CW;
}

/* the channel a member is bound to: the first carrying its FSN (one that is not known: any) */
static ermes_t *member_channel(uint32_t local_address)
{
	sender_t *sd;

	for (sd = sender_head; sd; sd = sd->next) {
		if (fsn_on_channel((ermes_t *)sd, local_address, -1))
			return (ermes_t *)sd;
	}
	return NULL;
}

/* Try to start the call m (see the rules above). Returns 1 started, 0 waits, -1 no CTAP free. */
static int group_try_start(ermes_t *ermes, ermes_msg_t *m, const uint32_t *reserved, int nreserved)
{
	ermes_group_t *g = m->group;
	ermes_t *ch[ERMES_GROUP_MAX_MEMBERS], *e;
	int busy[ERMES_GROUP_MAX_MEMBERS];
	ctap_slot_t *s;
	group_part_t *p;
	int i, j, k, c, count, nfree, lo, hi, off, words, over, cycle;

	for (count = 0, nfree = 0, i = 0; i < g->num; i++) {
		ch[i] = NULL;
		busy[i] = 0;
		if (g->done[i])
			continue;
		ch[i] = member_channel(g->member[i]);
		if (!ch[i]) {
			LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call: no channel carries 0x%06X, left out.\n", g->member[i]);
			TRACE_EVENT("member-left-out", m, -1, g->member[i], "no channel carries its FSN");
			g->done[i] = 1;
			continue;
		}
		count++;
		/* busy: a message in progress, another call's entries, an earlier call waiting for it;
		 * it gets its entries when free if the text's deadline allows (group_pages) */
		busy[i] = member_busy(g->member[i], INT_MAX);
		for (j = 0; j < nreserved; j++)
			busy[i] |= (reserved[j] == g->member[i]);
		/* awake: its next batch on its channel (the stage 1 batch) is in a cycle it listens in
		 * (-4 §11.4); one asleep then is treated as busy (user, 2026-11-28: a call starts only
		 * with a member free and awake) */
		if (!busy[i]) {
			e = ch[i];
			off = (ermes_address_batch(g->member[i]) - ermes_channel_batch(e->channel, e->slot) + ERMES_BATCHES)
			      % ERMES_BATCHES;
			cycle = e->cycle + (e->ssn + (e->slot + off) / ERMES_BATCHES) / ERMES_SUBSEQUENCES;
			busy[i] = !ermes_book_active(g->member[i], -1, cycle % ERMES_CYCLES,
						     (e->ssn + (e->slot + off) / ERMES_BATCHES) % ERMES_SUBSEQUENCES);
		}
		nfree += !busy[i];
	}
	if (!count) {
		LOGP_CHAN(DERMES, LOGL_ERROR, "Group call dropped: no member left that a channel carries.\n");
		TRACE_EVENT("dropped", m, -1, 0, "group call: no member left that a channel carries");
		ermes_queue_remove(&ermes_queue, m);
		return 1;
	}
	if (!nfree) {
		LOGP_CHAN(DERMES, LOGL_DEBUG, "Group call waits: none of its members is free and awake\n");
		return 0;
	}
	/* per channel: the window (of the free members), the rest of a message, the room (all) */
	for (i = 0; i < g->num; i++) {
		if (!(e = ch[i]))
			continue;
		for (j = 0; j < i && ch[j] != e; j++)
			;
		if (j < i)
			continue;	/* this channel is checked */
		lo = ERMES_BATCHES;
		hi = -1;
		for (count = 0, j = i; j < g->num; j++) {
			if (ch[j] != e)
				continue;
			count++;
			if (busy[j])
				continue;
			/* (free members are awake: their stage 1 batch is in a cycle they listen in) */
			off = (ermes_address_batch(g->member[j]) - ermes_channel_batch(e->channel, e->slot) + ERMES_BATCHES)
			      % ERMES_BATCHES;
			if (off < lo)
				lo = off;
			if (off > hi)
				hi = off;
		}
		/* the text two batches after the last initial address (with --group-fig16 one, the
		 * same plan), beginning within the first member's search: +1..+15 (§10.8.2) */
		if (hi >= 0 && !ermes_group_searching(hi + 2 - lo)) {
			LOGP_CHAN(DERMES, LOGL_DEBUG, "Group call waits for a time slot from which its stages fit on channel %d\n", e->channel);
			return 0;
		}
		group_load(m, count, &words, &over);
		if (!group_admits(e, count, words, over)) {
			LOGP_CHAN(DERMES, LOGL_DEBUG, "Group call waits for room on channel %d\n", e->channel);
			return 0;
		}
		/* (the rest of a message running on here comes first in its batches, §10.5: an
		 * initial address that does not fit after it waits; the window starts with the first
		 * initial address on the air) */
	}
	/* a free CTAP of the network */
	for (k = 0; k < ERMES_CTAP_COUNT; k++) {
		c = (ctap_next + k) % ERMES_CTAP_COUNT;
		if (ctap_table[c].state == ERMES_CTAP_FREE)
			break;
	}
	if (k == ERMES_CTAP_COUNT) {
		LOGP_CHAN(DERMES, LOGL_DEBUG, "Group call waits for a free CTAP\n");
		return -1;
	}
	ctap_next = (c + 1) % ERMES_CTAP_COUNT;
	s = &ctap_table[c];
	memset(s, 0, sizeof(*s));
	s->msg = m;
	s->seq = ++ctap_seq;
	g->ctap = c;
	for (i = 0; i < g->num; i++) {
		if (!(e = ch[i]))
			continue;
		g->channel[i] = e;
		if (!(p = slot_part(s, e))) {
			p = &s->part[s->nparts++];
			p->ermes = e;
		}
		p->members++;
		p->ptr_left++;
	}
	for (k = 0; k < s->nparts; k++) {
		p = &s->part[k];
		group_load(m, p->members, &p->words, &p->over);
		LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call starts on channel %d: %d receiver(s) there, the message to %s%s; at minute %d, subsequence %d, time slot %d\n",
			  p->ermes->channel, p->members, ermes_print_address(ermes_cta(c)),
			  p->over ? " (runs on: alone on the channel)" : "", ermes->cycle, ermes->ssn, ermes->slot);
	}
	ctap_state(ermes, c, ERMES_CTAP_ADDRESSING, "a group call starts");
	return 1;
}

/* Once per batch for the network (the first channel to build it): start the waiting calls that
 * can start, highest priority first, then in the order they came. A call that waits keeps its
 * members from later calls; with no CTAP free none starts (the 17th waits). */
static void group_start_pass(ermes_t *ermes)
{
	uint32_t reserved[ERMES_CTAP_COUNT * 8 + ERMES_GROUP_MAX_MEMBERS];
	ermes_msg_t *m, *next;
	int prio, i, nreserved = 0, rc;

	if (group_start_batch == batch_id(ermes))
		return;
	group_start_batch = batch_id(ermes);
	for (prio = ERMES_PRIORITY_HIGH; prio <= ERMES_PRIORITY_LOW; prio++) {
		for (m = ermes_queue.head; m; m = next) {
			next = m->next;
			if (m->priority != prio || !m->group || m->group->ctap >= 0)
				continue;
			rc = group_try_start(ermes, m, reserved, nreserved);
			if (rc < 0)
				return;
			if (rc)
				continue;
			for (i = 0; i < m->group->num && nreserved < (int)(sizeof(reserved) / sizeof(reserved[0])); i++)
				reserved[nreserved++] = m->group->member[i];
		}
	}
}

/* Long messages (-4 §10.4 p.33-34). One submessage per batch of the receiver's type (each is
 * initially addressed as a message), in order, all with the message's number. §10.4 sets only
 * that: other messages to the receiver may go between them, with their own numbers (n, n+1, n).
 * With --long-exclusive (a fallback for a pager that can't take that) the receiver gets nothing
 * else while one is under way (its first submessage sent). */
static int same_receiver(const ermes_page_t *a, const ermes_page_t *b)
{
	return a->local_address == b->local_address && ERMES_PAGE_OPID(a) == ERMES_PAGE_OPID(b);
}

static int long_busy(const ermes_msg_t *m)
{
	const ermes_msg_t *o;

	if (!ermes_long_exclusive)
		return 0;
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
double ermes_long_gap_max(uint32_t local_address, int opid)
{
	int c, last = -1, gap = 0;

	/* by cycles only, as the clause says: the SM (§11.3) leaves at least one subsequence in every
	 * active cycle (book sm= 00000 is refused), so a next chance always falls in the next one */
	for (c = 0; c < 2 * ERMES_CYCLES; c++) {
		if (!ermes_book_active(local_address, opid, c % ERMES_CYCLES, -1))
			continue;
		if (last >= 0 && c - last > gap)
			gap = c - last;
		last = c;
	}
	return gap * 60.0 + 60.0;
}

static double long_gap_max(const ermes_msg_t *m)
{
	return ermes_long_gap_max(m->page.local_address, ERMES_PAGE_OPID(&m->page));
}

/* 1 if the next submessage of a long message under way must go in this batch: its next chance (the
 * next batch of its type in an active cycle of the receiver) would begin more than long_gap_max
 * after the submessage before (-4 §10.4 p.34). Such a submessage goes ahead of the new pages (user,
 * 2026-11-28); the group entries and a rest running on still come first. */
/* the next chance of a long message's submessage after time slot b (of its batch type): the same
 * batch type comes again 16 time slots later; the first in an active cycle and in the message's
 * cycle= / ssn= (user, 2026-11-28) */
static uint64_t long_next_chance(const ermes_msg_t *m, uint64_t b)
{
	uint64_t n;

	for (n = b + ERMES_BATCHES; n < b + ERMES_BATCHES * ERMES_SUBSEQUENCES * ERMES_CYCLES; n += ERMES_BATCHES) {
		int cycle = (n / (ERMES_BATCHES * ERMES_SUBSEQUENCES)) % ERMES_CYCLES;
		int ssn = (n / ERMES_BATCHES) % ERMES_SUBSEQUENCES;

		if (ermes_book_active(m->page.local_address, ERMES_PAGE_OPID(&m->page), cycle, ssn)
		 && (m->cycle < 0 || m->cycle == cycle) && (m->ssn < 0 || m->ssn == ssn))
			break;
	}
	return n;
}

static int long_under_way(const ermes_msg_t *m)
{
	return !m->group && m->long_total && m->long_sent && m->long_sent < m->long_total;
}

/* Due one chance early (user, 2026-11-28): the chance after the next one would be past the limit,
 * so the next chance would be its last - and a rest running on (or anything else that always goes
 * first) could take it. The last chance itself is kept free of new run-ons (long_last_chance_room). */
static int long_due(const ermes_msg_t *m, const ermes_t *ermes, double net_now)
{
	uint64_t n2;

	(void)net_now;
	if (!long_under_way(m))
		return 0;
	n2 = long_next_chance(m, long_next_chance(m, ermes->batch_abs));
	return ermes_batch_time(n2) - m->long_last > long_gap_max(m);
}

/* What should go in a batch goes there (user, 2026-11-28): before the packing, the messages DUE
 * in this batch are taken - a submessage due (long_due: its spacing limit, -4 §10.4 p.34), a
 * message at its delivery deadline (-2 §6.2.6 p.41-42: priority 1 within 1 min for less than
 * 2 800 bits, 2 within 2.5 min, 3 within 24 h, from the first batch it may go in: this is its
 * last chance before the deadline, or the deadline is past). The group entries without slack
 * (their 12 s window, §10.8.2) still come first; the ones with slack wait for the due messages
 * (group_defer_for_due). The due ones go by priority, a submessage at its spacing limit first; one
 * that does not fit even so is an overload: said once, traced ("due-pushed"). Aging (user,
 * 2026-11-29): a message left out of ERMES_AGED_STEP batches of its type it could have gone in
 * goes up one priority class (3 -> 2 -> 1), again after as many more; in a class the aged ones
 * before the fresh ones - a large one is not starved by a stream of small ones, and fresh priority
 * 1 traffic is passed only by one that has climbed to class 1. docs/ERMES.md, "Filling a batch". */
#define ERMES_AGED_STEP		4	/* 4 batches of its type: 48 s at HNL 0, less than the
					 * 150 s deadline of priority 2, and three chances to be
					 * packed with others first */
#define ERMES_DEADLINE_P1_S	60.0	/* -2 §6.2.6 p.42: priority 1 (home, < 2 800 bits) */
#define ERMES_DEADLINE_P1_BITS	2800
#define ERMES_DEADLINE_P2_S	150.0	/* priority 2, PNC-I = PNC-H = PNC-T (ours) */
#define ERMES_DEADLINE_P3_S	86400.0	/* priority 3 */

static double msg_deadline(const ermes_msg_t *m)
{
	if (m->priority == ERMES_PRIORITY_HIGH) {
		int bits = m->long_total ? m->long_total : ermes_message_bits(&m->page);

		if (!m->page.external && bits < ERMES_DEADLINE_P1_BITS)
			return m->elig_net + ERMES_DEADLINE_P1_S;
		return m->elig_net + ERMES_DEADLINE_P2_S;
	}
	if (m->priority == ERMES_PRIORITY_NORMAL)
		return m->elig_net + ERMES_DEADLINE_P2_S;
	return m->elig_net + ERMES_DEADLINE_P3_S;
}

/* 1 if the message is due in this batch (above): it may go in it (checked by the caller) */
static int msg_due(const ermes_msg_t *m, const ermes_t *ermes, double net_now)
{
	if (long_due(m, ermes, net_now))
		return 1;
	/* its first transmission (a long message: its first submessage) at the deadline: the next
	 * chance would begin after it */
	if (!m->sent && m->elig_net > 0.0 && ermes_batch_time(long_next_chance(m, ermes->batch_abs)) > msg_deadline(m))
		return 1;
	return 0;
}

/* the individual messages that may go in this batch, each with its page as it would be sent */
typedef struct cand {
	ermes_msg_t	*m;
	ermes_page_t	page;
	int		due;
	int		spacing;	/* due: a submessage at its spacing limit (an air
					 * interface limit, as the group entries' window: these
					 * go first among the due ones) */
	int		steps;		/* aging: classes it went up (ERMES_AGED_STEP each) */
	int		prio;		/* its priority class now: its priority, steps up, 1 at most */
	int		words;
	int		listed;		/* its index in the batch's list, -1 none */
} cand_t;

#define MAX_CANDS	4096
static cand_t cands[MAX_CANDS];

/* the checks of a message for this batch (not its place in it) */
static int msg_eligible(const ermes_msg_t *m, const ermes_t *ermes, const ermes_batch_time_t *t, double net_now)
{
	if (m->group || ermes_address_batch(m->page.local_address) != t->batch)
		return 0;
	/* only on a channel whose frequency subset has the receiver's FSN (§9.2) */
	if (!fsn_on_channel(ermes, m->page.local_address, ERMES_PAGE_OPID(&m->page)))
		return 0;
	/* only in a cycle and subsequence the receiver listens in (-4 §11.4: HNL at home, ENL abroad;
	 * §11.3: its SM) */
	if (!ermes_book_active(m->page.local_address, ERMES_PAGE_OPID(&m->page), t->cycle, t->ssn))
		return 0;
	/* a member of a group call gets nothing else until the text has gone out on its channel -
	 * except the next submessage of a long message under way to it (it goes on between the
	 * entries; with --long-exclusive the member is busy and gets its entries after the last
	 * one, if in time) */
	if (!m->page.external && in_group_call(m->page.local_address) && !(m->long_total && m->long_sent))
		return 0;
	/* a retransmission waits for its time */
	if (m->sent && m->next_time > net_now)
		return 0;
	/* the FIFO's cycle=, ssn= and at= (deferred delivery) */
	if ((m->cycle >= 0 && t->cycle != m->cycle) || (m->ssn >= 0 && t->ssn != m->ssn) || m->at > net_now)
		return 0;
	/* with --long-exclusive a receiver with a long message under way gets nothing else */
	if (long_busy(m))
		return 0;
	return 1;
}

/* the order the batch takes them in: the due ones first, then by priority, then as they came */
static int cand_cmp(const void *a, const void *b)
{
	const cand_t *x = a, *y = b;

	if (x->due != y->due)
		return y->due - x->due;
	if (x->spacing != y->spacing)
		return y->spacing - x->spacing;
	if (x->prio != y->prio)
		return x->prio - y->prio;
	/* (in a class the aged ones first) */
	if (x->steps != y->steps)
		return y->steps - x->steps;
	return x->m->id - y->m->id;
}

/* The candidates of this batch, due ones marked, in the order they are taken. One due makes the
 * earlier ones to its receiver due as well (its number comes after theirs). Returns how many. */
static int collect_cands(ermes_t *ermes, const ermes_batch_time_t *t, double net_now)
{
	ermes_msg_t *m;
	int n = 0, i, j;

	for (m = ermes_queue.head; m && n < MAX_CANDS; m = m->next) {
		cand_t *c;

		if (!msg_eligible(m, ermes, t, net_now))
			continue;
		c = &cands[n++];
		c->m = m;
		c->page = m->page;
		c->listed = -1;
		/* the next submessage of a long message; the later ones keep the number of the first
		 * (§10.4) */
		if (m->long_total) {
			c->page.number = 1;
			c->page.sub_from = m->long_sent;
			c->page.sub_bits = m->long_total - m->long_sent;
			if (c->page.sub_bits > m->long_part)
				c->page.sub_bits = m->long_part;
			c->page.sub_total = m->long_total;
		} else if (c->page.number < 0)
			c->page.number = 1;
		c->words = ermes_message_words(&c->page);
		c->due = msg_due(m, ermes, net_now);
		c->spacing = long_due(m, ermes, net_now);
		c->steps = m->aged / ERMES_AGED_STEP;
		c->prio = m->priority - c->steps;
		if (c->prio < ERMES_PRIORITY_HIGH)
			c->prio = ERMES_PRIORITY_HIGH;
	}
	/* (the ones before a due one are before every due one after it: one pass; 2 = pulled. Only
	 * for one whose number is given now - a later submessage or a retransmission has its own) */
	for (i = 0; i < n; i++) {
		if (cands[i].due != 1 || cands[i].m->sent)
			continue;
		for (j = 0; j < n; j++) {
			if (!cands[j].due && same_receiver(&cands[j].m->page, &cands[i].m->page)
			 && (cands[j].m->priority < cands[i].m->priority
			  || (cands[j].m->priority == cands[i].m->priority && cands[j].m->id < cands[i].m->id)))
				cands[j].due = 2;
		}
	}
	for (i = 0; i < n; i++)
		cands[i].due = !!cands[i].due;
	qsort(cands, n, sizeof(cands[0]), cand_cmp);
	return n;
}

/* Codewords (with initial addresses counted) the next time slot of this channel must keep free for
 * the submessages whose last chance it is (-4 §10.4 p.34: the spacing "shall not exceed"): a rest
 * that would run on into it may leave this much, no more. *ia gets their initial addresses. */
static int long_last_chance_words(const ermes_t *ermes, int *ia)
{
	const ermes_msg_t *m;
	uint64_t b1 = ermes->batch_abs + 1;
	int words = 0, slot1 = (ermes->slot + 1) % ERMES_BATCHES, cycle1, ssn1;

	cycle1 = (b1 / (ERMES_BATCHES * ERMES_SUBSEQUENCES)) % ERMES_CYCLES;
	ssn1 = (b1 / ERMES_BATCHES) % ERMES_SUBSEQUENCES;
	*ia = 0;
	for (m = ermes_queue.head; m; m = m->next) {
		ermes_page_t p;

		if (!long_under_way(m) || ermes_address_batch(m->page.local_address) != ermes_channel_batch(ermes->channel, slot1)
		 || !fsn_on_channel(ermes, m->page.local_address, ERMES_PAGE_OPID(&m->page))
		 || !ermes_book_active(m->page.local_address, ERMES_PAGE_OPID(&m->page), cycle1, ssn1)
		 || (m->cycle >= 0 && m->cycle != cycle1) || (m->ssn >= 0 && m->ssn != ssn1)
		 || ermes_batch_time(long_next_chance(m, b1)) - m->long_last <= long_gap_max(m))
			continue;
		p = m->page;
		p.number = 1;
		p.sub_from = m->long_sent;
		p.sub_bits = (m->long_total - m->long_sent < m->long_part) ? m->long_total - m->long_sent : m->long_part;
		p.sub_total = m->long_total;
		words += ermes_message_words(&p);
		(*ia)++;
	}
	return words;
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
		/* a common temporary address is no receiver's: never (-3 Table E.8 Note 6 p.247); with
		 * the numbering deactivated there is no number to retransmit */
		if (!s->lastnum || !s->number || ermes_is_cta(s->local_address) || ermes_book_numbering_off(s)) {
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
			if (s->lastnum_pending) {
				LOGP_CHAN(DERMES, LOGL_INFO, "Automatic lastnum to %s cancelled: a page to it is waiting, it carries the number.\n",
					  ermes_book_name(s->local_address, s->opid));
				TRACE_EVENT("lastnum-cancelled", NULL, -1, s->local_address, "a page to it is waiting, it carries the number");
			}
			s->lastnum_pending = 0;
			continue;
		}
		if (s->lastnum_pending && net_now - s->lastnum_pending >= ermes_lastnum_ttl) {
			LOGP_CHAN(DERMES, LOGL_NOTICE, "Automatic lastnum to %s dropped: no room in its batches for %.0f s (--lastnum-ttl); next try in %.0f s.\n",
				  ermes_book_name(s->local_address, s->opid), net_now - s->lastnum_pending, ermes_lastnum_interval);
			TRACE_EVENT("lastnum-dropped", NULL, -1, s->local_address, "no room in its batches for --lastnum-ttl");
			s->lastnum_pending = 0;
			s->last_sent = net_now;
			continue;
		}
		/* this batch: its type, a channel of its frequency subset, a cycle it listens in (the
		 * checks of the real pages); also with a group call's stages (a member of a call is
		 * cancelled above: its pointer carries a number) */
		if (ermes_address_batch(s->local_address) != t->batch
		 || !fsn_on_channel(ermes, s->local_address, s->opid)
		 || !ermes_book_active(s->local_address, s->opid, t->cycle, t->ssn))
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

/* The room (codewords) the next batch of this channel has for the rest of a message that would run
 * on from this one, with the group entries due in it and the submessages whose last chance it is
 * kept free; INT_MAX: nothing due there, any rest. A rest longer than this would push a due stage to
 * a later batch, possibly out of its +15 window, or a submessage past its spacing limit: such a
 * message does not run on in this batch, it waits (per batch; other messages may run on as usual). */
static int group_rest_room(const ermes_t *ermes, const ermes_page_t *pages, const int *slot, int ngroup)
{
	uint64_t b1 = ermes->batch_abs + 1;
	int slot1 = (ermes->slot + 1) % ERMES_BATCHES, type1 = ermes_channel_batch(ermes->channel, slot1);
	int cycle1 = (b1 / (ERMES_BATCHES * ERMES_SUBSEQUENCES)) % ERMES_CYCLES;
	int ssn1 = (b1 / ERMES_BATCHES) % ERMES_SUBSEQUENCES;
	int c, i, j, ia = 0, words = 0, any = 0, lc_ia, ptrs_now;

	/* only the entries due in the next batch (user, 2026-11-28), not the whole call ahead: the
	 * initial addresses of free members of its type listening then, the pointers of members whose
	 * initial address is out (or goes out now), the text when its last pointer goes out by then */
	for (c = 0; c < ERMES_CTAP_COUNT; c++) {
		ctap_slot_t *s = &ctap_table[c];
		const group_part_t *p;
		const ermes_group_t *g;
		int open = 0;

		if (s->state == ERMES_CTAP_FREE || !(p = slot_part(s, ermes)) || p->text == TEXT_SENT)
			continue;
		/* nothing of the call follows on this channel when its text goes out in this batch (one
		 * that runs on is the last message: no other runs on behind it) or its rest ends here
		 * (user, 2026-11-28) */
		for (i = 0; i < ngroup; i++) {
			if (slot[i] == c && ermes_is_cta(pages[i].local_address))
				break;
		}
		if (i < ngroup)
			continue;
		if (p->text == TEXT_RUNNING && ermes->carry.count <= ermes_max_codeblocks(ermes->slot, 0) * ERMES_CODEBLOCK_CW)
			continue;
		if (p->text == TEXT_RUNNING)
			return 0;	/* its rest goes on alone */
		g = s->msg->group;
		ptrs_now = 0;
		for (j = 0; j < ngroup; j++)
			ptrs_now += (slot[j] == c && pages[j].group_pointer);
		for (i = 0; i < g->num; i++) {
			int ptr_now = 0, ia_now = 0;

			if (g->channel[i] != ermes || g->done[i])
				continue;
			for (j = 0; j < ngroup; j++) {
				if (slot[j] != c || pages[j].local_address != g->member[i])
					continue;
				ptr_now |= (pages[j].group_pointer != 0);
				ia_now |= pages[j].ia_only;
			}
			if (ptr_now)
				continue;	/* its pointer goes out now */
			/* one whose initial address can't go in the next batch and is too late after
			 * it is dropped there (group_pages, "bad luck"): then the text may be due in
			 * the next batch (seed 1062: a rest of 226 codewords ran on into it and the text
			 * went at +16) */
			if (!g->ia_at[i] && !ia_now && p->first_ia
			 && !(ermes_address_batch(g->member[i]) == type1 && ermes_book_active(g->member[i], -1, cycle1, ssn1)
			      && !member_busy(g->member[i], s->seq))) {
				int off = (ermes_address_batch(g->member[i]) - type1 + ERMES_BATCHES) % ERMES_BATCHES;

				if (!off)
					off = ERMES_BATCHES;
				if (!ermes_group_searching((long long)(batch_id(ermes) + 1 + off + (ermes_group_fig16 ? 1 : 2) - p->first_ia)))
					continue;
			}
			open++;
			if (g->ia_at[i] || ia_now) {
				any = 1;
				words += 3;	/* its pointer: header and delimiter (ermes_message_words) */
			} else if (ermes_address_batch(g->member[i]) == type1 && ermes_book_active(g->member[i], -1, cycle1, ssn1)
				 && !member_busy(g->member[i], s->seq)) {
				any = 1;
				ia++;
				if (ermes_group_fig16)
					words += 3;
			}
		}
		if (!open && (p->last_ptr || ptrs_now)) {
			/* the text, after the last pointer */
			ermes_page_t t = s->msg->page;

			if (p->over)
				return 0;
			t.local_address = ermes_cta(c);
			t.number = 0;
			any = 1;
			words += ermes_message_words(&t);
		}
	}
	/* and the submessages whose last chance the next batch is (-4 §10.4 p.34) */
	j = long_last_chance_words(ermes, &lc_ia);
	if (j) {
		any = 1;
		words += j;
		ia += lc_ia;
	}
	if (!any)
		return INT_MAX;
	if (ia > ERMES_MAX_IA)
		ia = ERMES_MAX_IA;
	return ermes_max_codeblocks(slot1, ia) * ERMES_CODEBLOCK_CW - words;
}

/* The group entries of this batch on this channel, the older call first: stage 1 of its members
 * of this batch type, stage 2 of the ones whose stage 1 was in an earlier batch, the text after
 * the channel's last pointer (in a later batch). slot[] gets each page's CTAP. Returns how many. */
static int group_pages(ermes_t *ermes, const ermes_batch_time_t *t, ermes_msg_t **msgs, ermes_page_t *pages,
		       int *slot, int max)
{
	uint64_t now = batch_id(ermes);
	int order[ERMES_CTAP_COUNT], norder = 0, i, j, k, c, off, n = 0;

	for (c = 0; c < ERMES_CTAP_COUNT; c++) {
		group_part_t *p;

		if (ctap_table[c].state == ERMES_CTAP_FREE || !(p = slot_part(&ctap_table[c], ermes)) || p->text == TEXT_SENT)
			continue;
		for (j = norder; j > 0 && ctap_table[order[j - 1]].seq > ctap_table[c].seq; j--)
			order[j] = order[j - 1];
		order[j] = c;
		norder++;
	}
	for (k = 0; k < norder; k++) {
		ctap_slot_t *s = &ctap_table[order[k]];
		group_part_t *p = slot_part(s, ermes);
		ermes_msg_t *m = s->msg;
		ermes_group_t *g = m->group;

		c = order[k];
		for (i = 0; i < g->num && n < max - 1; i++) {
			if (g->channel[i] != ermes || g->done[i])
				continue;
			if (!g->ia_at[i]) {
				/* stage 1: the initial address alone, in its own batch; with
				 * --group-fig16 the pointer with it (-5 §7.8 Fig.16 "IA APT MD MESSAGE 1").
				 * A member busy at the start gets it when free - if its pointer and
				 * then the text can still begin by +15 after the channel's first initial
				 * address; otherwise it is dropped (best effort, no other try) */
				if (ermes_address_batch(g->member[i]) != t->batch
				 || !ermes_book_active(g->member[i], -1, t->cycle, t->ssn)
				 || member_busy(g->member[i], s->seq)) {
					off = (ermes_address_batch(g->member[i]) - t->batch + ERMES_BATCHES) % ERMES_BATCHES;
					if (!off)
						off = ERMES_BATCHES;
					if (p->first_ia && !ermes_group_searching((long long)(now + off + (ermes_group_fig16 ? 1 : 2) - p->first_ia))) {
						LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call (CTAP %d): 0x%06X dropped - bad luck: busy or not listening until too late for the text's deadline (+15 batches after the first initial address)\n",
							  c, g->member[i]);
						TRACE_EVENT("member-dropped", m, c, g->member[i], "bad luck: busy or not listening until too late for the text's deadline (+15)");
						g->done[i] = 1;
						p->ptr_left--;
					}
					continue;
				}
				memset(&pages[n], 0, sizeof(pages[n]));
				pages[n].local_address = g->member[i];
				if (ermes_group_fig16) {
					pages[n].number = ermes_number_peek(g->member[i], -1, 0);
					pages[n].group_pointer = c + 1;
					pages[n].whole = 1;
				} else
					pages[n].ia_only = 1;
			} else if (g->ia_at[i] < now) {
				/* stage 2: the pointer, in a later batch than its initial address (it must
				 * begin within the member's search, +1..+15) */
				if (!ermes_group_searching((long long)(now - g->ia_at[i])))
					LOGP_CHAN(DERMES, LOGL_ERROR, "Group call: the pointer to %s %d batches after its initial address, after its search (§10.8.2: 16 batches)\n",
						  ermes_print_address(g->member[i]), (int)(now - g->ia_at[i]));
				memset(&pages[n], 0, sizeof(pages[n]));
				pages[n].local_address = g->member[i];
				pages[n].number = ermes_number_peek(g->member[i], -1, 0);
				pages[n].group_pointer = c + 1;
				pages[n].no_ia = 1;
				pages[n].whole = 1;
			} else
				continue;
			msgs[n] = m;
			slot[n++] = c;
		}
		/* the text: after the channel's last pointer, in a later batch */
		if (!p->ptr_left && p->last_ptr && p->last_ptr < now && p->text == TEXT_WAIT && n < max) {
			pages[n] = m->page;
			pages[n].local_address = ermes_cta(c);
			pages[n].number = 0;
			pages[n].whole = !p->over;
			msgs[n] = m;
			slot[n++] = c;
		}
	}
	/* a batch with no initial address gets a PAD in its address partition (ermes_build_batch) */
	return n;
}

/* after the batch: the group entries that went out (the first sent of n) */
static void group_sent(ermes_t *ermes, const ermes_batch_time_t *t, const ermes_page_t *pages, const int *slot,
		       int n, int sent, double net_now)
{
	uint64_t now = batch_id(ermes);
	int i, j, c;

	/* an entry that did not fit (behind the rest of a message running on) waits: an initial
	 * address for its member's next batch (dropped if too late for the text, group_pages), a
	 * pointer or text for the next batch */
	for (i = sent; i < n; i++) {
		LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call (CTAP %d): %s did not fit in batch %c, it waits\n", slot[i],
			  ermes_print_address(pages[i].local_address), ermes_batch_name(t->batch));
		TRACE_EVENT("entry-waits", ctap_table[slot[i]].msg, slot[i], pages[i].local_address,
			    pages[i].ia_only ? "initial address did not fit" : ermes_is_cta(pages[i].local_address) ? "text did not fit" : "pointer did not fit");
	}
	for (i = 0; i < sent; i++) {
		ctap_slot_t *s = &ctap_table[slot[i]];
		group_part_t *p = slot_part(s, ermes);
		ermes_group_t *g = s->msg->group;

		c = slot[i];
		if (pages[i].ia_only || (pages[i].group_pointer && !pages[i].no_ia)) {
			for (j = 0; j < g->num; j++) {
				if (g->member[j] == pages[i].local_address)
					g->ia_at[j] = now;
			}
			if (!p->first_ia) {
				p->first_ia = now;
				p->first_s = net_now;
			}
			if (now > s->last_ia)
				s->last_ia = now;
			LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call (CTAP %d) to %s: stage 1, the initial address; at minute %d, subsequence %d, time slot %d\n",
				  c, ermes_print_address(pages[i].local_address), t->cycle, t->ssn, t->slot);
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
			p->ptr_left--;
			p->last_ptr = now;
			/* the pointer carries its number: the automatic lastnum's interval starts again */
			{
				ermes_subscriber_t *b = ermes_book_find(pages[i].local_address, -1, 0);

				if (b)
					b->last_sent = net_now;
			}
			LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call (CTAP %d) to %s: stage 2, %s; at minute %d, subsequence %d, time slot %d\n",
				  c, ermes_print_address(pages[i].local_address), ermes_page_str(&pages[i]), t->cycle, t->ssn, t->slot);
			continue;
		}
		/* the text */
		LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call message to %s (stage 3), %d batches (%.1f s) after the first member's batch of this channel: %s; at minute %d, subsequence %d, time slot %d\n",
			  ermes_print_address(pages[i].local_address), (int)(now - p->first_ia), net_now - p->first_s,
			  ermes_page_str(&pages[i]), t->cycle, t->ssn, t->slot);
		if (!ermes_group_searching((long long)(now - p->first_ia)))
			LOGP_CHAN(DERMES, LOGL_ERROR, "Group call message %d batches after the first member's batch: its receivers search only %d (12 s, §10.8.2)\n",
				  (int)(now - p->first_ia), ERMES_GROUP_SEARCH_BATCHES - 1);
		/* a text that runs on goes out when its rest ends (ctap_update); the CTAP is held until
		 * the 16th batch after the last member's initial address */
		p->text = (ermes->carry.count && !pages[i].whole) ? TEXT_RUNNING : TEXT_SENT;
		slot_recompute(ermes, c);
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
	double elapsed, prior, step;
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
	if (!ermes_utc_relock || sample_clock_active() || clock_monitor_utc(&utc, &prior) < 0)
		return grid.relock_s;
	prior -= skew;
	if (!grid.relock_init) {
		clock_grid_init(&grid.cg, prior);
		grid.relock_init = 1;
	}
	elapsed = network_time(ermes) - grid.clock_start;
	step = clock_grid_decide(&grid.cg, utc.n ? &utc : NULL, prior, elapsed, interval);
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

/* Earliest deadline first between the group entries of this batch and the submessages due in it
 * (long_due: their spacing limit at stake, -4 §10.4 p.34) when not all fit (user, 2026-11-28): a
 * pointer or text that can still go in the next batch within its +15 (§10.8.2 p.35) waits for it; an
 * initial address (its member's own batch) and an entry at its last chance stay ahead. Returns the
 * number of entries left in pages[] (the deferred ones taken out, logged). */
static int group_defer_for_due(ermes_t *ermes, const ermes_batch_time_t *t, ermes_msg_t **msgs, ermes_page_t *pages,
			       int *slot, int n, const cand_t *cand, int ncand)
{
	uint64_t now = batch_id(ermes);
	int i, j, nia = 0, need = 0, due = 0, room, cap0;

	/* the messages due in this batch (msg_due: a submessage at its spacing limit, a message at
	 * its delivery deadline) */
	for (i = 0; i < ncand; i++) {
		if (!cand[i].due)
			continue;
		need += cand[i].words;
		nia++;
		due++;
	}
	(void)t;
	/* a text that runs on (its rest comes first in the next batch, §10.5) waits while the next
	 * batch is a submessage's last chance and the text can still begin in a later batch */
	if (n) {
		int lc_ia;

		if (long_last_chance_words(ermes, &lc_ia)) {
			for (i = n - 1; i >= 0; i--) {
				group_part_t *gp = slot_part(&ctap_table[slot[i]], ermes);

				if (!ermes_is_cta(pages[i].local_address) || pages[i].whole || !gp || !gp->first_ia
				 || !ermes_group_searching((long long)(now + 1 - gp->first_ia)))
					continue;
				LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call (CTAP %d): its text waits a batch, the next one is a submessage's last chance (earliest deadline first)\n",
					  slot[i]);
				TRACE_EVENT("entry-deferred", msgs[i], slot[i], pages[i].local_address,
					    "a text that runs on would take a submessage's last chance; it can still go in the next batch (earliest deadline first)");
				for (j = i; j < n - 1; j++) {
					pages[j] = pages[j + 1];
					msgs[j] = msgs[j + 1];
					slot[j] = slot[j + 1];
				}
				n--;
			}
		}
	}
	if (!due || !n)
		return n;
	for (i = 0; i < n; i++) {
		if (pages[i].ia_only || (pages[i].group_pointer && !pages[i].no_ia))
			nia++;
		if (!pages[i].ia_only)
			need += ermes_message_words(&pages[i]);
	}
	cap0 = ermes_max_codeblocks(t->slot, 0) * ERMES_CODEBLOCK_CW;
	room = ermes_max_codeblocks(t->slot, nia) * ERMES_CODEBLOCK_CW
	     - (ermes->carry.count ? ((ermes->carry.count < cap0) ? ermes->carry.count : cap0) : 1);
	/* the latest entries first: texts and pointers with slack */
	for (i = n - 1; i >= 0 && need > room; i--) {
		group_part_t *gp = slot_part(&ctap_table[slot[i]], ermes);
		int slack;

		if (!gp || !gp->first_ia || pages[i].ia_only || (pages[i].group_pointer && !pages[i].no_ia))
			continue;
		if (ermes_is_cta(pages[i].local_address))
			slack = ermes_group_searching((long long)(now + 1 - gp->first_ia));
		else
			slack = ermes_group_searching((long long)(now + 2 - gp->first_ia));
		if (!slack)
			continue;
		need -= ermes_message_words(&pages[i]);
		LOGP_CHAN(DERMES, LOGL_NOTICE, "Group call (CTAP %d): %s waits a batch for a message due now (earliest deadline first)\n",
			  slot[i], ermes_print_address(pages[i].local_address));
		TRACE_EVENT("entry-deferred", msgs[i], slot[i], pages[i].local_address,
			    "a message due now (a submessage at its spacing limit, one at its delivery deadline) goes first; this entry can still go in the next batch (earliest deadline first)");
		for (j = i; j < n - 1; j++) {
			pages[j] = pages[j + 1];
			msgs[j] = msgs[j + 1];
			slot[j] = slot[j + 1];
		}
		n--;
	}
	return n;
}

/* The batch builder takes the pages in the order given and stops at the first one that does not
 * fit (ermes_build_batch_fill). A group entry that can't go whole in this batch (a text or a
 * pointer after the others took the room; it goes in a later batch) would so hold back every page
 * after it, also the ones that fit in the room it leaves: the group entries take their room
 * first, the other pages the room they leave (docs/ERMES.md, With other traffic). Such an entry
 * is left out of this batch's list - it is not sent here either way. The room as the builder
 * counts it: the rest of a message running on (or the leading delimiter), then each message,
 * with K from the initial addresses so far (-4 Table 1 p.13). A text that may run on stops the
 * scan: it is the last one the builder takes. */
static int group_drop_unfit(const ermes_t *ermes, const ermes_batch_time_t *t, ermes_msg_t **msgs, ermes_page_t *pages,
			    int *slot, int n)
{
	int i, j, ia, words, nia = 0, nmsg, cap;

	cap = ermes_max_codeblocks(t->slot, 0) * ERMES_CODEBLOCK_CW;
	if (ermes->carry.count >= cap)
		return n;	/* the batch carries only the rest */
	nmsg = ermes->carry.count ? ermes->carry.count : 1;
	for (i = 0; i < n;) {
		ia = !pages[i].no_ia && !ermes_is_cta(pages[i].local_address);
		if (ia && nia == ERMES_MAX_IA)
			break;
		words = pages[i].ia_only ? 0 : ermes_message_words(&pages[i]);
		cap = ermes_max_codeblocks(t->slot, nia + ia) * ERMES_CODEBLOCK_CW;
		if (words >= 0 && nmsg + words <= cap) {
			nmsg += words;
			nia += ia;
			i++;
			continue;
		}
		if (!pages[i].whole && !pages[i].ia_only)
			break;
		for (j = i; j < n - 1; j++) {
			pages[j] = pages[j + 1];
			msgs[j] = msgs[j + 1];
			slot[j] = slot[j + 1];
		}
		n--;
	}
	return n;
}

#ifdef TEST_SEED_PAGE_FIRST
/* the first k of the n pages to the end */
static void seed_rotate(ermes_page_t *pages, ermes_msg_t **msgs, int *slot, int n, int k)
{
	ermes_page_t p;
	ermes_msg_t *m;
	int s, i, j;

	for (j = 0; j < k; j++) {
		p = pages[0];
		m = msgs[0];
		s = slot[0];
		for (i = 1; i < n; i++) {
			pages[i - 1] = pages[i];
			msgs[i - 1] = msgs[i];
			slot[i - 1] = slot[i];
		}
		pages[n - 1] = p;
		msgs[n - 1] = m;
		slot[n - 1] = s;
	}
}
#endif

int ermes_scheduler_next_batch(ermes_t *ermes)
{
	ermes_batch_time_t t;
	ermes_ssi_t ssi;
	ermes_page_t pages[MAX_PAGES], fill[MAX_PAGES];
	ermes_msg_t *msgs[MAX_PAGES], *m;
	ermes_subscriber_t *fill_who[MAX_PAGES];
	int fill_taken[MAX_PAGES], status[MAX_PAGES];
	double now, net_now;
	int group_slot[MAX_PAGES];
	int n = 0, nfill = 0, sent, sent_group, i, c, ncand, looked, carried, ahead, ngroup, whole, rest_room;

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
	system_clock_check();
	ermes->relock_s = relock_step(ermes);

	t.cycle = ermes->cycle;
	t.ssn = ermes->ssn;
	t.slot = ermes->slot;
	t.batch = ermes_channel_batch(ermes->channel, ermes->slot);
	ermes_ssi_select(&ermes->net, &t, (time_t)network_time(ermes), &ermes->ssit_next, &ssi);

	/* the pages of this batch type: the group entries, the messages due now, then the others by
	 * priority (the order of ETS 300 133-3 §13.5.5.2 p.174's example queue: by priority class,
	 * in each as they came); one that does not fit steps aside (docs/ERMES.md, "Filling a
	 * batch"). Each gets the next number of its address in this order (several of one address
	 * follow on); the numbers are taken only for the pages that are sent. */
	/* times of transmissions are network time, from the samples: it runs at the speed of the
	 * output, faster than the wall clock when only a wave file is written. The arrival of a page
	 * is wall clock (the source does not know the network time). */
	now = ermes_system_time();
	net_now = network_time(ermes);
	ctap_update(ermes);
	group_start_pass(ermes);
	/* the delivery deadline counts from the first batch a message may go in (not held by at=) */
	for (m = ermes_queue.head; m; m = m->next) {
		if (!m->group && m->elig_net <= 0.0 && !(m->at > net_now))
			m->elig_net = net_now;
	}
	/* the group entries first (after the rest of a message running on, the builder): the other
	 * pages take the room they leave; the ones with slack wait for the messages due now */
	n = group_pages(ermes, &t, msgs, pages, group_slot, MAX_PAGES);
	ncand = collect_cands(ermes, &t, net_now);
	n = group_defer_for_due(ermes, &t, msgs, pages, group_slot, n, cands, ncand);
	n = group_drop_unfit(ermes, &t, msgs, pages, group_slot, n);
	ngroup = n;
	/* a new message runs on into the next batch only with a rest that leaves the next batch room
	 * for the running calls' entries there (a rest comes first in a batch, §10.5): it can't get
	 * ahead of a waiting group entry, nor push a due pointer or text past +15 */
	rest_room = group_rest_room(ermes, pages, group_slot, ngroup);
	whole = rest_room <= 0;
#ifdef TEST_SEED_CHANNEL_BAN
	/* seeded bug of the scheduler verification (a build of its own): the old channel-wide ban,
	 * nothing runs on while a call has entries on the channel */
	for (i = 0; i < ERMES_CTAP_COUNT; i++) {
		const group_part_t *gp;

		if (ctap_table[i].state != ERMES_CTAP_FREE && (gp = slot_part(&ctap_table[i], ermes)) && gp->text != TEXT_SENT)
			whole = 1;
	}
#endif
	/* the individual messages in the order collect_cands() gave: the due ones, then by priority,
	 * then as they came. The builder takes each that fits; one that does not steps aside (the
	 * later ones to its receiver wait with it: their numbers follow its) */
	for (c = 0; c < ncand && n < MAX_PAGES; c++) {
		m = cands[c].m;
		/* any number of messages to one receiver in a batch (§10.2), as room allows; the ones
		 * before it take the numbers ahead of it */
		for (ahead = 0, i = 0; i < n; i++) {
			if (pages[i].local_address == m->page.local_address
			 && ERMES_PAGE_OPID(&pages[i]) == ERMES_PAGE_OPID(&m->page))
				ahead += (msgs[i]->page.number < 0 && !msgs[i]->page.last_number);
		}
		/* lastnum: the latest number, including new ones before it in this batch; none sent
		 * yet: nothing to repeat */
		if (m->page.last_number && !ermes_number_peek(m->page.local_address, ERMES_PAGE_OPID(&m->page), ahead - 1)) {
			LOGP_CHAN(DERMES, LOGL_ERROR, "No message was sent to %s yet: no latest message number to send.\n",
				  ermes_print_address(m->page.local_address));
			TRACE_EVENT("dropped", m, -1, m->page.local_address, "lastnum: no message sent to it yet, no latest number");
			/* (only this item: the other pages of the batch go on, user 2026-11-28) */
			ermes_queue_remove(&ermes_queue, m);
			cands[c].m = NULL;
			continue;
		}
		msgs[n] = m;
		pages[n] = cands[c].page;
		/* a member with open group entries (its long message going on): never runs on, it
		 * would be busy past its entries */
		pages[n].whole = whole || (!m->page.external && in_group_call(m->page.local_address));
		pages[n].rest_max = (rest_room == INT_MAX) ? 0 : rest_room;
		/* with --long-exclusive nothing more to its receiver in the batch after a submessage */
		pages[n].exclusive = ermes_long_exclusive && m->long_total;
		/* a retransmission keeps the number of its first transmission; a later submessage
		 * the number of the first (§10.4) */
		pages[n].number = m->page.number;
		if (m->page.last_number)
			pages[n].number = ermes_number_peek(m->page.local_address, ERMES_PAGE_OPID(&m->page), ahead - 1);
		else if (m->page.number < 0)
			pages[n].number = ermes_number_peek(m->page.local_address, ERMES_PAGE_OPID(&m->page), ahead);
		cands[c].listed = n;
		n++;
	}

	/* the automatic lastnums due, as filler in the room the batch has spare */
	nfill = lastnum_fillers(ermes, &t, net_now, fill, fill_who, MAX_PAGES - n);

	carried = ermes->carry.count;
#ifdef TEST_SEED_PAGE_FIRST
	/* seeded bug of the scheduler verification (a build of its own): the new pages before the
	 * group entries */
	seed_rotate(pages, msgs, group_slot, n, ngroup);
#endif
	/* (the rest of a message alone fills it: nothing was looked at) */
	looked = carried <= ermes_max_codeblocks(t.slot, 0) * ERMES_CODEBLOCK_CW;
#ifdef TEST_SEED_PAGE_FIRST
	/* (the seeded build as before the packing: the first ones that fit, a prefix) */
	sent = ermes_build_batch_fill(&ermes->net, &t, &ssi, pages, n, fill, nfill, fill_taken, &ermes->carry,
				      ermes->batch_bits);
	for (i = 0; i < n; i++)
		status[i] = (sent >= 0 && i < sent) ? ERMES_PACK_TAKEN : ERMES_PACK_NONE;
#else
	sent = ermes_build_batch_pack(&ermes->net, &t, &ssi, pages, n, ngroup, fill, nfill, fill_taken, status,
				      &ermes->carry, ermes->batch_bits);
#endif
	if (sent < 0) {
		LOGP_CHAN(DERMES, LOGL_ERROR, "Failed to build batch %c, sending it idle.\n", ermes_batch_name(t.batch));
		ermes->carry.count = 0;
		sent = ermes_build_batch(&ermes->net, &t, &ssi, NULL, 0, NULL, ermes->batch_bits);
		n = 0;
		ngroup = 0;
		nfill = 0;
		looked = 0;
	}
#ifdef TEST_SEED_PAGE_FIRST
	if (ermes_trace_batch)
		ermes_trace_batch(ermes, &t, pages, msgs, group_slot, n, 0, fill, nfill, ermes_frame_layout);
	seed_rotate(pages, msgs, group_slot, n, n - ngroup);
	sent_group = (sent > n - ngroup) ? sent - (n - ngroup) : 0;
	for (i = 0; i < n; i++)
		status[i] = (i < sent_group || (i >= ngroup && i - ngroup < sent - sent_group)) ? ERMES_PACK_TAKEN : ERMES_PACK_NONE;
#else
	if (ermes_trace_batch)
		ermes_trace_batch(ermes, &t, pages, msgs, group_slot, n, ngroup, fill, nfill, ermes_frame_layout);
	/* (the group entries a prefix) */
	for (sent_group = 0; sent_group < ngroup && status[sent_group] == ERMES_PACK_TAKEN; sent_group++)
		;
#endif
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

	/* aging: a message left out of a batch it could have gone in (it did not fit) counts the batch
	 * (once per time slot over the channels); each ERMES_AGED_STEP of them take it up a priority
	 * class. One due and left out all the same: an overload, said once per message */
	for (c = 0; c < ncand; c++) {
		int st;

		m = cands[c].m;
		if (!m)
			continue;
		st = (cands[c].listed >= 0) ? status[cands[c].listed] : (looked ? ERMES_PACK_ASIDE : ERMES_PACK_NONE);
		if (st == ERMES_PACK_TAKEN) {
			m->aged = 0;
			continue;
		}
		if (st != ERMES_PACK_ASIDE)
			continue;
		if (m->aged_slot != ermes->batch_abs + 1) {
			m->aged_slot = ermes->batch_abs + 1;
			m->aged++;
		}
		if (cands[c].due) {
			if (!m->pushed_said) {
				m->pushed_said = 1;
				LOGP_CHAN(DERMES, LOGL_NOTICE, "Overload: %s (%s, due now: %s) did not fit in batch %c, it waits; the batch is full of messages that go before it (the rest of one running on, group entries without slack, due ones of a higher priority)\n",
					  ermes_print_address(m->page.local_address), ermes_priority_name(m->priority),
					  long_due(m, ermes, net_now) ? "its submessage spacing limit" : "its delivery deadline, or before one to its receiver that is",
					  ermes_batch_name(t.batch));
			}
			TRACE_EVENT("due-pushed", m, -1, m->page.local_address, "due now, did not fit: the batch is full of messages that go before it");
		}
	}
	/* the builder's choice: the stages (a prefix), then the others it took */
	if (ngroup)
		group_sent(ermes, &t, pages, group_slot, ngroup, sent_group, net_now);
	for (i = ngroup; i < n; i++) {
		char when[64];

		if (status[i] != ERMES_PACK_TAKEN)
			continue;
		m = msgs[i];
		/* the batch builder sends the first pages given (on the air in ascending order of
		 * local address; several to one address keep the order of their numbers) */
		if (m->page.number < 0 && !m->page.last_number) {
			if (ermes_number_next(m->page.local_address, ERMES_PAGE_OPID(&m->page)) != pages[i].number)
				LOGP_CHAN(DERMES, LOGL_ERROR, "Message number %d taken out of order\n", pages[i].number);
			m->page.number = pages[i].number;
		}
		pages_sent(&m->entry);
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
