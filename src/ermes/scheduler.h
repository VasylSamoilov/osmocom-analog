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

#ifndef ERMES_SCHEDULER_H
#define ERMES_SCHEDULER_H

#include <stdint.h>

struct ermes;

/* --clock: the network clock runs this many seconds from the system clock (0 = real time) */
extern double ermes_clock_offset;

/* --tx-latency: seconds from making a sample to its transmission (< 0: the DSP buffer) */
extern double ermes_tx_latency;

/* --group-fig16: a group call's pointer goes with the member's initial address in its own batch
 * (ETS 300 133-5 §7.8 Fig.16), not in the batch after */
extern int ermes_group_fig16;

/* --long-exclusive: a receiver with a long message under way gets nothing else until its last
 * submessage; off (default): other messages go between the submessages (-4 §10.4 p.33 sets only
 * their order and their one number) */
extern int ermes_long_exclusive;

/* --utc-relock: 0 off, 1 dry run, 2 on: the cycles kept on UTC as the device clock drifts */
extern int ermes_utc_relock;

/* --lastnum-interval: seconds from the last page to a receiver with lastnum=1 in the book until
 * the network sends it its latest message number by itself, in the room a batch has spare (ETS
 * 300 133-2 §4.3.1.3.3 p.20, -3 §6.1.3.12 p.41: interval and low traffic set by the operator).
 * --lastnum-ttl: seconds a due lastnum waits for room from its first chance (a batch of its
 * receiver while it listens); then it is dropped and tried again after the next interval. */
extern double ermes_lastnum_interval;
extern double ermes_lastnum_ttl;

/* --test-signal: the transmitter sends this data stream of ETS 300 133-6 §6 instead of batches
 * (NULL = normal operation); no pages */
struct ermes_test_signal;
extern const struct ermes_test_signal *ermes_test_signal;
/* 0: receiver only (-R without -T), no pages */
extern int ermes_tx;
#define ERMES_LASTNUM_INTERVAL_S	3600.0
#define ERMES_LASTNUM_INTERVAL_MIN_S	60.0
#define ERMES_LASTNUM_INTERVAL_MAX_S	86400.0
#define ERMES_LASTNUM_TTL_S		600.0
#define ERMES_LASTNUM_TTL_MIN_S		10.0
#define ERMES_LASTNUM_TTL_MAX_S		86400.0

/* The one time source of the program (s since the epoch, the system clock without --clock): where
 * the grid starts, at= and the arrival time of a page. ermes_time_source NULL: gettimeofday; a test
 * harness sets its own (scheduler verification: time given as time slots). */
extern double (*ermes_time_source)(void);
double ermes_system_time(void);

/* Lock the channel to the network's grid now if it is not yet (the first ermes_scheduler_next_batch
 * does it otherwise) */
void ermes_scheduler_start(struct ermes *ermes);

/* Network time (s since the epoch) at the start of a time slot counted as ermes->batch_abs, from the
 * grid (code.h ermes_batch_cw: the one conversion); and the first time slot that starts at or after
 * a network time. Only once the grid is set (the first channel started). */
double ermes_batch_time(uint64_t batch_abs);
uint64_t ermes_time_batch(double net_time);

/* Scheduler verification (src/test/test_ermes_sched.c, docs/ERMES-TRACE.md): NULL in the program.
 * ermes_trace_batch: after each batch is built - the pages given to the builder (the group entries
 * first, slot[] their CTAP, msgs[] the queue entries; then the fillers) and the builder's layout
 * (frame.h ermes_frame_layout, set by the harness). ermes_trace_event: a decision with its reason
 * (what: ctap, member-dropped, member-left-out, entry-waits, lastnum-cancelled, lastnum-dropped,
 * lastnum-sent, dropped); m the queue entry or NULL, ctap -1 or the CTAP, la the receiver or 0. */
struct ermes_msg;
struct ermes_page;
struct ermes_batch_time;
struct ermes_batch_layout;
extern void (*ermes_trace_batch)(const struct ermes *ermes, const struct ermes_batch_time *t,
				 const struct ermes_page *pages, struct ermes_msg *const *msgs, const int *slot, int n,
				 int ngroup, const struct ermes_page *fill, int nfill,
				 const struct ermes_batch_layout *layout);
extern void (*ermes_trace_event)(const struct ermes *ermes, const char *what, const struct ermes_msg *m, int ctap,
				 uint32_t la, const char *why);

/* Build the next batch of the channel into ermes->batch_bits: its system information, the
 * pages it carries (taken off the queue) and the continued part of a long message. The first
 * call locks the batches to UTC (ermes->skip_bits: bits of the first batch already past).
 * Returns the number of bits. (ETS 300 133-3 §13.5.4: the allocation algorithm) */
int ermes_scheduler_next_batch(struct ermes *ermes);

/* 1 if a channel carries the receiver (local address, home operator -1 = ours): its FSI has the
 * receiver's FSN (book), or the FSN is not known. A page for a receiver no channel carries could
 * never be sent. */
int ermes_scheduler_reachable(uint32_t local_address, int opid);

/* The longest time allowed between two submessages of a long message to the receiver (s): from
 * the start of an active cycle to the start of the next (its HNL/ENL) plus one minute (-4 §10.4
 * p.34, -5 §6.5.1 p.16) */
double ermes_long_gap_max(uint32_t local_address, int opid);

/* 1 if the network has several channels (then every receiver needs its FSN in the book) */
int ermes_scheduler_multichannel(void);

/* The network's identity (zone, country, operator: the same on every channel), of the first channel */
struct ermes_network;
const struct ermes_network *ermes_scheduler_network(void);

#endif /* ERMES_SCHEDULER_H */
