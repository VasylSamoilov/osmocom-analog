/* ERMES subscriber book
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
 * What the network keeps per receiver (RIC), as the home network controller's subscriber
 * database (ETS 300 133-3 Table 63 p.154): for now the message counter. A text file, one receiver
 * per line, "<local address> key=value ...", kept across runs and rewritten when it changes.
 */

#ifndef ERMES_BOOK_H
#define ERMES_BOOK_H

#include <stdint.h>

typedef struct ermes_subscriber {
	uint32_t	local_address;	/* 22 bit */
	int		opid;		/* home operator of a visiting receiver (13 bits), -1 = ours: with the
					 * local address the key (local addresses are unique per operator) */
	int		number;		/* last message number given, 1..31, 0 = none yet */
	int		hnl, enl;	/* battery saving at sequence level (-4 §11.4 Table 19): the
					 * receiver listens only in cycles whose number ends in the
					 * last HNL (home) / ENL (abroad) bits of its initial address;
					 * -1 = the default, HNL 0 (all cycles), ENL 2 (every 4th) */
	int		sm, esm;	/* battery saving at cycle level (-4 §11.3 p.35): the
					 * subsequences it listens in, bit n = subsequence n (MSB =
					 * 4), in the home network (sm, with HNL) / outside it (esm,
					 * with ENL; Table 14 AIN 1000 / 0111); -1 = the default
					 * 11111 (all) */
	int		fsn;		/* frequency subset number 0..15 (§9.2), -1 = not known: the
					 * page goes on the first channel that has room for it */
	int		lastnum;	/* subscribed to the automatic retransmission of the last
					 * message number (-2 §4.3.1.3.3 p.20, -3 §6.1.3.12 p.41: "a
					 * flag ... in the MS's AdC records database"); 0 = no */
	double		last_sent;	/* network time of the last page or automatic lastnum sent
					 * to it (or of a lastnum dropped for lack of room): the
					 * --lastnum-interval counts from it; 0 = none yet in this
					 * run (not saved) */
	double		lastnum_pending;	/* network time of the first batch in which its due
					 * automatic lastnum could have gone (--lastnum-ttl
					 * counts from it); 0 = none pending (not saved) */
	/* the profile of the MS AdC records database (ETS 300 133-3 Table 62 p.153); -1 / 0 = not
	 * given: no restriction */
	int		type;		/* type of receiver: paging category it takes at most, 0 tone,
					 * 1 numeric, 2 alphanumeric, 3 transparent (-3 p.106 RT) */
	int		maxlen;		/* subscribed message length, characters (-2 §4.2.2-4.2.3) */
	int		alert;		/* alert function 0..7: pages without alert= */
	int		priority;	/* its priority 1..3: pages without priority= ... */
	int		priorities;	/* ... and the ones a calling party may choose: bit n = n */
	int		umi;		/* urgent message indication subscribed 0/1 */
	uint32_t	charsets;	/* additional character sets it has: bit n = indicator n */
	int		edition;	/* ETS 300 133-4 edition the receiver is built to, 1 (default)
					 * or 2: types alpha2/numeric2 (ed.2 payloads) only to 2 */
	int		long_messages;	/* 1: it handles long messages (-4 §10.4), an option of a
					 * receiver (-5 §6.5.1 p.16: "may be capable"); 0 (default):
					 * a text goes as one message (run-on), submessage= refused */
	int		numbering;	/* 1 (default): its messages are numbered 1..31; 0: the
					 * numbering is deactivated, every message carries the dummy
					 * value 00000 (ed.2 only: -4 Table 8 p.19; edition 1 keeps
					 * 00000 for group calls, -4 ed.1 §6.5.1 p.17) - with
					 * --network-version and edition=2, else its pages are
					 * refused; no lastnum (nothing to retransmit) */
} ermes_subscriber_t;

/* its numbering is deactivated and may be: book numbering=0, edition=2, an edition 2 network */
int ermes_book_numbering_off(const ermes_subscriber_t *s);

/* the i-th entry of the book, NULL past the end */
ermes_subscriber_t *ermes_book_entry(int i);

/* --book: the file (NULL = kept in memory only). ermes_book_old_numbers: a message number file of
 * an earlier version ("<address hex> <number>" per line), read when the book file does not exist
 * yet, so the numbers go on. */
extern const char *ermes_book_file;
extern const char *ermes_book_old_numbers;

/* The entry of a receiver; with create a new one (all defaults) if it has none. NULL if there is
 * none (or no memory). The book is read from the file at first use. */
/* the entry of a receiver: local address and home operator (-1 = ours) */
ermes_subscriber_t *ermes_book_find(uint32_t local_address, int opid, int create);

/* Write the book to its file, atomically (a temporary file in its directory, then renamed over
 * it). 0 or -1 (logged) */
int ermes_book_save(void);

/* --book-save: when the book is written. delayed: at most every ERMES_BOOK_SAVE_DELAY_S when it
 * changed, and at exit; exit: only at exit; off: never (kept in memory only) */
enum ermes_book_save_mode {
	ERMES_BOOK_SAVE_DELAYED,
	ERMES_BOOK_SAVE_EXIT,
	ERMES_BOOK_SAVE_OFF,
};
#define ERMES_BOOK_SAVE_DELAY_S	10.0
extern enum ermes_book_save_mode ermes_book_save_mode;
/* the book changed (a number given, a book line set) */
void ermes_book_changed(void);
/* now and then, the wall clock in s: a delayed save when due */
void ermes_book_tick(double now);
/* at exit: the last save */
void ermes_book_exit(void);

/* FIFO type "book": "number=5 fsn=8" set for one receiver, saved; empty: the entry is logged */
int ermes_book_set(uint32_t local_address, const char *settings);
/* 1 if the receiver (local address, home operator -1 = ours) may be initially addressed in this
 * cycle (its HNL/ENL, -4 §11.4) and subsequence (its SM, §11.3); cycle or ssn -1: any (that level
 * not checked) */
int ermes_book_active(uint32_t local_address, int opid, int cycle, int ssn);
/* "0x318E40" or "0x318E40 opid 2-1-3": for logs */
const char *ermes_book_name(uint32_t local_address, int opid);

#endif /* ERMES_BOOK_H */
