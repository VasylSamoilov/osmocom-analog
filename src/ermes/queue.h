/* ERMES message queue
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
 *
 * The sources (FIFO, --page, call control) put messages in; the scheduler takes them out batch
 * by batch (ETS 300 133-3 §13.5.2: input control enters the messages into queues).
 */

#ifndef ERMES_QUEUE_H
#define ERMES_QUEUE_H

#include "../libcontrol/pages.h"
#include "frame.h"

/* Message length (ETS 300 133-2 §4.2.2-4.2.3 p.12: "The maximum message length that the ERMES
 * system can support is 16 000 numeric characters" / "9 000 alphanumeric characters"; "The network
 * operators shall provide for a maximum message length between 20 and 16 000" / "between 400 and
 * 9 000"; transparent data: the link counter's 65 535 bits, -4 §10.4 p.33). The network's limits:
 * --max-numeric, --max-alpha, --max-transparent, the system maximum by default. */
#define ERMES_MAX_NUMERIC_CHARS	16000
#define ERMES_MIN_NUMERIC_CHARS	20
#define ERMES_MAX_ALPHA_CHARS	9000
#define ERMES_MIN_ALPHA_CHARS	400
#define ERMES_MAX_DATA_BITS	65535
extern int ermes_max_numeric, ermes_max_alpha, ermes_max_transparent;
/* bytes of a message text as given (UTF-8, <0xNN> codes, hex data), terminator included: room for
 * the longest message in any form */
#define ERMES_MAX_TEXT	65536

/* Priority levels (ETS 300 133-2 §4.3.2 p.21-23, §6.2.6 p.42): 1 goes on the air before lower
 * priorities (delay at most 1 min), 2 is the normal level (2.5 min), 3 is for traffic that is not
 * time sensitive and must not delay 1 and 2 (24 h). Only the network's queue order: no bit on
 * the air (the UMI, urgent, is a separate thing, -4 Table 9 p.19). */
#define ERMES_PRIORITY_HIGH	1
#define ERMES_PRIORITY_NORMAL	2
#define ERMES_PRIORITY_LOW	3

/* How a page is sent: paging category, UMI and alert type (VIF, Fig.11 / Table 9 p.19), and its
 * priority in the queue */
typedef struct ermes_page_opts {
	enum ermes_category	category;
	int			urgent;		/* UMI */
	int			alert;		/* 0..7 */
	const struct pager_charset *charset;	/* alphanumeric codepage, NULL = --charset (alpha2)
						 * or the basic set (alpha) */
	int			ed2;		/* type alpha2/numeric2: an edition 2 payload */
	int			priority;	/* ERMES_PRIORITY_* */
	int			retransmit;	/* transmissions after the first, same number */
	int			retransmit_window; /* seconds from the first to the last transmission:
						 * the repeats spread evenly over it (-2 §4.3.1.3.1:
						 * "within an operator defined time interval from the
						 * initial message transmission", default 5 min) */
	int			submessage;	/* characters of a submessage of a long message (§10.4):
						 * a longer numeric or alphanumeric message is sent as
						 * a long message in parts of this many; 0 = off */
	int			last_number;	/* type "lastnum": the latest message number again */
	struct ermes_remote	remote;		/* type "remote": remote programming (ain 0 = not) */
	/* placement and time, for a fine-tuned network operation; each checked against the standard */
	int			cycle;		/* cycle=: only in this cycle (minute) 0..59, -1 = any */
	int			ssn;		/* ssn=: only in this subsequence 0..4, -1 = any */
	int			last;		/* last=1: the last message of its batch */
	double			at;		/* at=: not before this time (s since the epoch, network
						 * clock), 0 = now (deferred delivery, -3 §6.1.2.7) */
	int			alert_given;	/* alert= / priority= on the line: not the receiver's ... */
	int			priority_given;	/* ... from the book */
	int			submessage_given; /* submessage= on the line (not --submessage): refused
						 * for a receiver without long=1 in the book */
	int			external;	/* opid=: a visiting receiver (EB = 1) ... */
	int			opid;		/* ... of this home operator (13 bits) */
} ermes_page_opts_t;

/* Repetition (ETS 300 133-2 §4.3.1.3.1 p.18): the message is sent again with its number, within
 * an interval set by the operator, 5 minutes by default */
#define ERMES_RETRANSMIT_MAX		15
#define ERMES_RETRANSMIT_WINDOW_S	300
#define ERMES_RETRANSMIT_WINDOW_MAX_S	3600

/* "priority 2 (normal)" */
const char *ermes_priority_name(int priority);

/* defaults of the sources (command line) */
extern ermes_page_opts_t ermes_default_opts;
extern const struct pager_charset *ermes_charset;

/* A page type: tone, numeric, alpha (edition 1 payloads, safe for every pager), or numeric2,
 * alpha2 (edition 2 payloads: an optional character set with its 11 bit indication, a long message
 * with AIT 000/110 first; for receivers with edition=2 in the book), transparent (bits "0110..." or
 * hex "0x6A..."). 0, or -1 if not one (also tone2, transparent2: no edition 2 form) */
int ermes_type_from_name(const char *name, enum ermes_category *category, int *ed2);
const char *ermes_type_name(enum ermes_category category, int ed2);

struct ermes;

/* A group call (§10.3): one message to several receivers through a common temporary address.
 * When it starts (scheduler.c) it takes a CTAP of the network and binds each member to one channel
 * (the first carrying its FSN): its initial address alone in its own batch (stage 1; it then
 * searches the subsequent batches), its pointer in a later batch (stage 2; with --group-fig16 with
 * stage 1), and after the last pointer on that channel, in a later batch, the message once per
 * channel to the CTA (stage 3). At most 32 members: a limit of this program, not of the standard. */
#define ERMES_GROUP_MAX_MEMBERS	32
typedef struct ermes_group {
	int			num;
	uint32_t		member[ERMES_GROUP_MAX_MEMBERS];	/* local addresses */
	struct ermes		*channel[ERMES_GROUP_MAX_MEMBERS];	/* serving it, NULL = not yet */
	uint64_t		ia_at[ERMES_GROUP_MAX_MEMBERS];		/* stage 1 sent in the batch
								 * ermes->batch_abs + 1, 0 = not */
	int			done[ERMES_GROUP_MAX_MEMBERS];		/* stage 2 sent (with ia_at 0:
								 * left out or dropped) */
	int			active;		/* (not used) */
	int			ctap;		/* its CTAP, the same on every channel (§10.3: all
						 * members the same CTA), -1 = not started */
} ermes_group_t;

/* The batch types of a group's members must leave room for its stages within the 16 batches of
 * the members' search (§10.8.2): the initial addresses within 14 batches in a row. 0, or -1 if
 * they are spread over more (logged). */
int ermes_group_fits(const uint32_t *members, int num);

typedef struct ermes_msg {
	struct ermes_msg	*next;
	int			id;		/* 1, 2, ... in the order queued (the trace of the
						 * scheduler verification harness) */
	ermes_group_t		*group;		/* a group call, NULL = an individual page */
	ermes_page_t		page;		/* number -1 until the scheduler sends it first */
	char			*text;		/* in the same allocation, after the entry (free
						 * frees both) */
	int			priority;	/* ERMES_PRIORITY_* */
	double			queued;		/* when it came (s since the epoch, system clock) */
	int			retransmit;	/* transmissions still to come after this one */
	int			retransmit_window; /* seconds */
	int			retransmit_total; /* repeats asked for (the spacing: window / total) */
	int			sent;		/* transmissions so far */
	double			first_time;	/* network time of the first transmission */
	double			next_time;	/* network time of the next retransmission */
	int			cycle, ssn;	/* only in this cycle / subsequence, -1 = any */
	double			at;		/* not before (network clock), 0 = now */
	int			long_part;	/* a long message (§10.4): data bits of a submessage ... */
	int			long_total;	/* ... of the message's bits, 0 = not a long message */
	int			long_sent;	/* bits sent in the submessages so far */
	double			long_last;	/* network time of the last submessage */
	double			elig_net;	/* network time of the first batch it was not held by
						 * at= (the delivery deadline counts from it); 0 = not yet */
	int			aged;		/* batches of its type it was left out of since it last
						 * went (or became eligible): each ERMES_AGED_STEP takes
						 * it up a priority class (scheduler.c) */
	uint64_t		aged_slot;	/* the time slot counted last (once per slot, not per
						 * channel) */
	int			pushed_said;	/* the overload of a due one said */
	page_t			entry;		/* on the control socket */
} ermes_msg_t;

/* Submessage sizes (§10.4, §5.5.4 p.23): numeric in 9 digits = 2 codewords (the first and
 * intermediate submessages take no filler, so they end on a codeword with whole digits) */
#define ERMES_SUBMESSAGE_MAX	1023
#define ERMES_SUBMESSAGE_DIGITS	9

typedef struct ermes_queue {
	ermes_msg_t		*head;		/* in the order they came */
} ermes_queue_t;

/* The network's queue: one for all channels; each channel takes the pages it may carry */
extern ermes_queue_t ermes_queue;

/* Options field of a FIFO line (as flex): "priority=1 urgent=1 alert=3 charset=... retransmit=2
 * retransmit_window=300" onto opts. 0 or -1 (logged) */
int ermes_parse_page_opts(const char *options, ermes_page_opts_t *opts);

/* Check a page and put it at the end of the queue. Its number, or -1 (not queued, logged) */
int ermes_queue_page(ermes_queue_t *queue, uint32_t local_address, const ermes_page_opts_t *opts, const char *text);

/* ", sent 2 more times 300 s apart" or "" */
const char *ermes_retransmit_str(const ermes_msg_t *msg);

/* Check a group call to several receivers (flex style "tempgroup:<address> <address> ...") and
 * put it at the end of the queue. Its number, or -1 (not queued, logged) */
int ermes_queue_group(ermes_queue_t *queue, const uint32_t *members, int num, const ermes_page_opts_t *opts,
		      const char *text);

/* Take a message off the queue and free it */
void ermes_queue_remove(ermes_queue_t *queue, ermes_msg_t *msg);

/* Free all messages */
void ermes_queue_flush(ermes_queue_t *queue);

/* The message of a FIFO line of type "remote" (-4 §5.5.1.2.2 Tables 12-14 p.21): "<item>
 * <function> [values]": ia add|remove <initial address> [zone-country-operator]; pa add|remove
 * <0..63> [zone-country-operator]; opid add|remove <zone-country-operator>; home|away
 * replace|remove <SM, 5 binary digits> <HNL|ENL 0..5>; <item> default. The operator of ia and pa:
 * ours if not given (net). 0, or -1 (logged) */
int ermes_parse_remote(const char *text, const ermes_network_t *net, struct ermes_remote *r);

/* Queue a page from a FIFO or --page line, as flex and pocsag: "address,type,options,message"
 * (the message is the rest of the line); the address decimal, 0x hex or nec-<label code>; also
 * "tempgroup:<address> ...", type "book" and "lastnum". 0 or -1 (logged). --default-text: the
 * message of a line without one. */
int ermes_msg_send(const char *line);

/* Queue a page to an address or "tempgroup:<address> ..."; type and text as in a FIFO line, NULL:
 * the default. Its number, or -1: then ermes_refused() tells why. */
int ermes_page(const char *to, const char *type, const ermes_page_opts_t *opts, const char *text);
const char *ermes_refused(void);

/* The action "page" and the queue on the control socket (page_control.c) */
extern const pages_ops_t ermes_pages;
extern const char *ermes_default_text;

#endif /* ERMES_QUEUE_H */
