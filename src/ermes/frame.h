/* ERMES air interface: batch builder (L4 information format)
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
 * References are to ETS 300 133-4 ed.2 (November 1997) and ETS 300 133-2 ed.2.
 */

#ifndef ERMES_FRAME_H
#define ERMES_FRAME_H

#include <stdint.h>
#include "code.h"
#include "../libpagercharset/pager_charset.h"

/* §5.5.1.1 Table 9 p.19 */
enum ermes_category {
	ERMES_CAT_TONE		= 0,
	ERMES_CAT_NUMERIC	= 1,
	ERMES_CAT_ALPHA		= 2,
	ERMES_CAT_TRANSPARENT	= 3,
};

/* Network identity and the system information that does not change per batch (§5.3.1 p.15) */
typedef struct ermes_network {
	int	zone;		/* 3 bit, sent in SSIT 0000 */
	int	country;	/* 7 bit */
	int	operator;	/* 3 bit */
	int	pa;		/* 6 bit paging area */
	int	bai;		/* border area indicator */
	int	fsi;		/* 5 bit, 30 = single channel network (§9.2 p.29) */
} ermes_network_t;

/* Where in time a batch is (§5.3.1.2 p.16) */
typedef struct ermes_batch_time {
	int	cycle;		/* 0..59 = minute of the hour */
	int	ssn;		/* 0..4 */
	int	slot;		/* 0..15 time slot in the subsequence */
	int	batch;		/* 0..15 batch type A..P sent in this slot (channel dependent) */
} ermes_batch_time_t;

/* A message to send: an individual call without additional information (AII = 0), or a stage of
 * a group call (below) */
typedef struct ermes_page {
	uint32_t		local_address;	/* 22 bit; 4 LSBs = batch type */
	int			number;		/* message number 1..31, 0 = numbering off; -1 = not given
						 * yet (a queued page: ermes_page_str only) */
	enum ermes_category	category;
	int			urgent;		/* UMI */
	int			alert;		/* 0..7 */
	const char		*text;		/* UTF-8 */
	const struct pager_charset *charset;	/* alphanumeric codepage, NULL = ERMES standard (Table B.3) */
	int			ed2;		/* a long message in the form of edition 2 (types alpha2,
						 * numeric2): AIT 000 first (§10.4 p.33); 0: edition 1,
						 * AIT 001 in all (-4 ed.1 §11.4 p.30). Only the first
						 * submessage's header reads it (with an optional set,
						 * itself ed.2, the first is AIT 110 either way) */
	int			external;	/* a visiting receiver of another operator (-4 Table 8
						 * EB = 1, §5.5.2): the header is followed by its home
						 * operator's identity, and the batch has ETI = 1 (§9.4) */
	int			opid;		/* that OPID, 13 bits: zone 3, country 7, operator 3 */
	int			last_number;	/* retransmission of the latest message number (-2
						 * §4.3.1.3.3, -4 Table 15): AII 1, AIT 100, AIN 0001,
						 * no data; number = the latest one sent to the receiver */
	struct ermes_remote {	/* remote programming of pager parameters (§5.5.1.2.2 p.21, §10.7
				 * p.34): AII 1, AIT 010, no data; ain 0 = not one */
		int		ain;		/* the item, Table 12 (ERMES_AIN_REMOTE_*) */
		int		f;		/* the function F, Table 13 */
		int		opid;		/* IA, PA, OPID items: zone, country, operator 13 bits */
		int		value;		/* IA: the initial address 18 bits; PA: 6 bits */
		int		sm, nl;		/* the sets: SM 5 bits, HNL/ENL 3 bits */
	}			remote;
	int			group_pointer;	/* stage 2 of a group call (§10.3): 1..16 = CTAP 0..15,
						 * sent as AII 1, AIT 111, AIN = CTAP, no data; 0 = none.
						 * Without no_ia: with the initial address (stage 1
						 * and 2 together, --group-fig16) */
	int			ia_only;	/* stage 1 of a group call: only the initial address, no
						 * message in this batch */
	int			no_ia;		/* stage 2: the message only, no initial address (it
						 * was sent in an earlier batch); any batch */
	int			sub_bits;	/* a submessage of a long message (§10.4 p.33): the
						 * bits of the message's data it carries; 0 = none */
	int			sub_from;	/* the first of them (0 = the first submessage) */
	int			sub_total;	/* the data bits of the whole message (link counter
						 * = sub_total - sub_from) */
	int			last;		/* placed last in its batch (FIFO last=1), not in the
						 * ascending order of local address */
	int			whole;		/* only whole in this batch, never running on into the
						 * next; one that does not fit waits */
	int			rest_max;	/* > 0: it may run on only if its rest for the next
						 * batch is at most this many codewords (the room the
						 * next batch keeps for group call stages); 0 = any */
	int			exclusive;	/* once taken, nothing more to its receiver in this
						 * batch (a long message under --long-exclusive) */
} ermes_page_t;

/* Supplementary system information for this batch (§5.3.2 p.16-18) */
typedef struct ermes_ssi {
	int		ssit;		/* 4 bit type */
	uint32_t	ssif;		/* 14 bit field */
} ermes_ssi_t;

/* SSIF contents (Fig.7-9 p.17) */
uint32_t ermes_ssif_zone_hour_date(int zone, int hour, int date);
uint32_t ermes_ssif_day_month_year(int weekday, int month, int year);
uint32_t ermes_ssif_version(int mvr1, int svr1);

/* Information words */
uint32_t ermes_si_word1(const ermes_network_t *net, int eti);
uint32_t ermes_si_word2(const ermes_network_t *net, const ermes_batch_time_t *t);
uint32_t ermes_ssi_word(const ermes_ssi_t *ssi);

/* The character set indicator of an alphanumeric codepage (-4 Table 15 AIN 0010 p.22, -2 Annex B):
 * 0 = Table B.3, the basic set; -1 if the codepage is not one of the standard's sets */
int ermes_charset_indicator(const struct pager_charset *cs);
/* ... and the codepage of an indicator 0..31, NULL if this program has none for it */
const struct pager_charset *ermes_charset_by_indicator(int csi);

/* Message header (§5.5.1 Fig.10-11 p.18-19): two 18-bit information words */
void ermes_header_words(const ermes_page_t *page, uint32_t info[2]);

/* What follows the header before the data (§5.5.2 p.22): with EB = 1 the home operator's identity
 * (13 bits), then the AIF if any (the character set, Table 15 AIN 0010, Fig.13: UMI, alert, CSI,
 * category), binary zeros to a whole codeword. Returns the number of 18-bit words (0..2). */
int ermes_aif_words(const ermes_page_t *page, uint32_t info[3]);

/* The data bits of a numeric or alphanumeric message as the link counter counts them (§10.4 p.33:
 * the characters, no EOM, no fill); -1 if a character has no code */
int ermes_message_bits(const ermes_page_t *page);

/* Numeric paging (ETS 300 133-2 Table B.1): code 0..15 of a character ("0123456789/ U-.%", u = U),
 * -1 if it has none; and the character of a code */
int ermes_numeric_code(char c);
char ermes_numeric_char(int code);

/* Message data as 18-bit information words after the header, with termination and fill
 * (§5.5.4 p.22-23). Returns the number of words, -1 on a character that can't be coded. */
int ermes_data_words(const ermes_page_t *page, uint32_t *info, int max_words);


/* Readable names and descriptions, for the logs of the transmitter and the receiver.
 * The _str functions return a static buffer (valid until the next call of the same function). */
const char *ermes_category_name(enum ermes_category category);
int ermes_category_from_name(const char *name, enum ermes_category *category);	/* "tone", "t", ... */
char ermes_batch_name(int batch);						/* 0..15 -> 'A'..'P' */

/* Address as the user gives it: "3247680" or "0x318E40" (22-bit local address), or
 * "nec-C63900" (NEC "Tokyo hex" of the pager label = local address * 4). 0 or -1. */
int ermes_parse_address(const char *s, uint32_t *local_address);

/* operator identity "zone-country-operator" (2-1-3) <-> its 13 bits (§3.1); 0 or -1 */
int ermes_parse_opid(const char *s, int *opid);
const char *ermes_opid_str(int opid);
/* the receiver of a page: its local address and home operator, -1 = ours (EB = 0). A visiting
 * receiver is another receiver than ours with the same local address: own number, own book line */
#define ERMES_PAGE_OPID(page)	((page)->external ? (page)->opid : -1)
/* "0x318E40 (NEC C63900), batch A" */
const char *ermes_print_address(uint32_t local_address);

/* "zone 2, country 1, operator 2 (2-1-2), paging area 0, FSI 30 (single channel network)" */
const char *ermes_network_str(const ermes_network_t *net);
/* "zone 2, local time 21 h, day 26 of the month" / "Thursday, November 1990+36 = 2026" ... */
const char *ermes_ssi_str(const ermes_ssi_t *ssi);
/* "message number 3, alpha "Hello", not urgent, alert type 0" */
const char *ermes_page_str(const ermes_page_t *page);

/* Message data words of one message at most: 65 535 bits of transparent data and its closing 1 bit
 * (more than 9 000 alphanumeric characters and EOM, or 16 000 numeric ones; ETS 300 133-2 §4.2) */
#define ERMES_MAX_MSG_WORDS	((65535 + 1 + ERMES_INFO_BITS - 1) / ERMES_INFO_BITS)

/* The rest of a message that did not fit in its batch: its codewords, the closing message
 * delimiter included, sent first in the next batches of the channel, immediately after their
 * address partition and without a delimiter before (§10.5-10.6 p.34, ed.1 §11.5-11.6 p.31) */
typedef struct ermes_carry {
	uint32_t	cw[ERMES_MAX_MSG_WORDS + 3];
	int		count;
	uint32_t	local_address;	/* whose message it is (set when one runs on) ... */
	int		external;	/* ... a visitor's */
} ermes_carry_t;

/* Codewords of one whole message in the message partition: header, OPID and AIF if any, data,
 * its closing delimiter; -1 if a character can't be coded */
int ermes_message_words(const ermes_page_t *page);

/* What the last batch built carries, in air order (the scheduler verification harness: the builder
 * fills it when ermes_frame_layout is set; NULL in the program) */
typedef struct ermes_batch_layout {
	int	num_pages;		/* pages given; the indexes from here on are fillers */
	int	rest_cw;		/* codewords of a message from the batch before (its closing
					 * delimiter included when it ends here), 0 = none */
	int	rest_ends;		/* ... it ends in this batch */
	int	nia;			/* initial addresses, highest first: */
	int	ia_page[ERMES_MAX_IA];	/* ... the index of each one's page */
	uint32_t ia[ERMES_MAX_IA];	/* ... and its value */
	int	pad, apt, k;		/* PAD sent (0/1), APTs (J), codeblocks (K) */
	int	nplaced;		/* messages that commence here, in air order: */
	struct {
		int	page;		/* ... their page index */
		int	cw;		/* ... codewords here (header to the last data word and its
					 * closing delimiter; a message that runs on: up to the end of
					 * the partition, no delimiter) */
		int	runs_on;	/* ... it runs on into the next batch */
	} placed[ERMES_MAX_IA];
	int	idle_cw;		/* codewords of the partition left idle (delimiters) */
	int	eti, bai, pa, fsi;	/* the system information sent (Fig.5 p.15) ... */
	int	ssit;			/* ... and the supplementary one (Fig.6 p.16) */
	uint32_t ssif;
} ermes_batch_layout_t;
extern ermes_batch_layout_t *ermes_frame_layout;

/* --eti-always (test): ETI = 1 in every batch, not only with a visitor's initial address (§9.4) */
extern int ermes_eti_always;

/* Build one batch. pages[] must all belong to this batch type (the initial address is only
 * sent in its own batch, §4.1 p.10). The message partition starts with the carry of the batch
 * before (if any); then the messages of the pages that fit, taken in the order given, each
 * whole, and one more may run on into the next batches through the carry. On the air they go in
 * ascending order of local address, so one runs on only if it is the highest. A batch
 * with message data but no initial address gets a PAD (eighteen ones) in its address partition.
 * With carry NULL every message must fit whole. Up to ERMES_MAX_IA pages (Table 1).
 * bits[] gets ermes_batch_length(t->slot) * 30 bits, one per byte, in air order.
 * Returns the number of pages sent (the first ones given that fit), or -1 on error. */
int ermes_build_batch(const ermes_network_t *net, const ermes_batch_time_t *t, const ermes_ssi_t *ssi,
		      const ermes_page_t *pages, int num_pages, ermes_carry_t *carry, uint8_t *bits);

/* The same, then fillers (the automatic lastnum, -4 Table 15 p.22) in the room the pages left:
 * only when all pages were taken, none runs on and the rest of an earlier message ends in this
 * batch; in a batch that would get a PAD the first filler's initial address takes its place; each only if
 * its initial address does not reduce the codeblocks K (Table 1 p.13: not when J = 1) and its
 * whole message fits in the free codewords. They are tried in the order given, each whole or not
 * at all; fill_taken[i] = 1 for the ones sent. On the air they take the same order as the pages
 * (initial addresses descending, messages ascending). Individual initial addresses of this batch
 * type only. Returns the number of pages sent, as ermes_build_batch. */
int ermes_build_batch_fill(const ermes_network_t *net, const ermes_batch_time_t *t, const ermes_ssi_t *ssi,
			   const ermes_page_t *pages, int num_pages, const ermes_page_t *fill, int num_fill,
			   int *fill_taken, ermes_carry_t *carry, uint8_t *bits);

/* What became of each page given to ermes_build_batch_pack() */
enum ermes_pack_status {
	ERMES_PACK_NONE = 0,	/* not looked at (the batch carries only the rest of a message, the
				 * initial addresses are all used, or a group entry after one that
				 * did not fit) */
	ERMES_PACK_TAKEN,	/* sent (whole, or begun and running on) */
	ERMES_PACK_ASIDE,	/* it did not fit (nor could it run on): left for a later batch */
	ERMES_PACK_HELD,	/* not looked at: its receiver is held - an earlier page to it was
				 * left out (its number comes first), or one taken was last=1 or
				 * exclusive */
};

/* As ermes_build_batch_fill(), but a page that does not fit steps aside instead of ending the
 * batch: the ones after it still go if they fit (user, 2026-11-28: no head-of-line blocking).
 * The first ngroup pages (a group call's entries) are a prefix as before: the first of them that
 * does not fit ends them (the ones after it are not looked at). Per receiver the order given
 * stays: after one of its pages is left out, or one taken is last=1 or exclusive, the later ones
 * to it are held. A message that runs on is still the last one (the batch is full). status[i]
 * gets each page's ermes_pack_status. Returns the number of pages sent, or -1 on error. */
int ermes_build_batch_pack(const ermes_network_t *net, const ermes_batch_time_t *t, const ermes_ssi_t *ssi,
			   const ermes_page_t *pages, int num_pages, int ngroup, const ermes_page_t *fill,
			   int num_fill, int *fill_taken, int *status, ermes_carry_t *carry, uint8_t *bits);

#endif /* ERMES_FRAME_H */
