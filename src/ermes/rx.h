#ifndef ERMES_RX_H
#define ERMES_RX_H

/* ERMES receiver, the protocol part: dibits in, batches and messages out (ETS 300 133-4).
 *
 * A monitor, not a pager: every batch and every message is decoded, whatever its address,
 * with or without an initial address, in any order. What a pager would do differently (no
 * initial address, not in ascending order) is reported, not acted on. No samples here: the DSP
 * (dsp.c) turns samples into dibits, the unit test feeds the encoder's own bits and captures. */

#include <stdint.h>
#include "code.h"
#include "frame.h"

#define ERMES_RX_MAX_MEMBERS	32
#define ERMES_RX_TEXT		(65536 + 8)	/* bytes of a message's text: 65535 bits of transparent
						 * data as bits, 16000 digits, 9000 characters as
						 * glyphs or <0xNN> (ETS 300 133-2 §4.2) */
#define ERMES_RX_LONG_SLOTS	8	/* long messages put together at a time, by receiver and number */
#define ERMES_RX_LONG_BITS	65535	/* the link counter's 16 bits (§10.4 p.33) */
#define ERMES_RX_LONG_GAPS	16
#define ERMES_RX_MAX_WORDS	(ERMES_MAX_MSG_WORDS + 8)	/* header, OPID, AIF, data */

/* what a batch carried: system information and address partition */
typedef struct ermes_rx_batch {
	int		si_ok;		/* both SI words decoded */
	int		country, operator, pa, eti, bai, fsi;
	int		cycle, ssn, batch;	/* batch type 0..15 = A..P */
	int		ssi_ok, ssit, ssif;
	int		length;		/* codewords: 154 or 190 */
	int		ia_count;	/* initial addresses, I */
	uint32_t	ia[ERMES_MAX_IA];
	int		ia_bad;		/* initial addresses not decodable */
	int		apt, apt_expected; /* J found, J by the formula (§5.4, -5 §7) */
	int		codeblocks;	/* K */
	int		corrected;	/* bits corrected in the batch */
	int		bad;		/* codewords not decodable */
	int		sync_errors;	/* bits off in preamble and SW1 */
	int		flywheel;	/* sync not found where expected, batch taken on timing */
	int		fill;		/* codewords before the first delimiter that were fill */
	int		not_ascending;	/* messages not in ascending order of local address */
	int		unreadable;	/* runs of codewords between delimiters without a header */
	int		no_ia;		/* headers whose initial address was not sent in the 12 s before (-4
					 * §10.8.1): fill or a message nobody searches for, not shown */
	int		received;	/* codewords received: length, or fewer when the signal ended in
					 * the batch (ermes_rx_end): a partial batch, decoded up to there */
} ermes_rx_batch_t;

enum ermes_rx_kind {
	ERMES_RX_MESSAGE,	/* an individual message (AII 0, or AIT 100 AIN 0010 codepage) */
	ERMES_RX_POINTER,	/* group call stage 2: AII 1 AIT 111, AIN = CTAP (§10.3) */
	ERMES_RX_GROUP,		/* group call stage 3: message to a common temporary address */
	ERMES_RX_LAST_NUMBER,	/* AII 1 AIT 100 AIN 0001 (-2 §4.3.1.3.3) */
	ERMES_RX_SUBMESSAGE,	/* long message part: AII 1 AIT 000/001/110/101, link counter (§10.4) */
	ERMES_RX_LONG,		/* a long message put together from its submessages (§10.4) */
	ERMES_RX_REMOTE,	/* remote programming: AII 1 AIT 010 (§5.5.1.2.2, §10.7) */
	ERMES_RX_OTHER,		/* any other additional information (reserved, or cut short) */
};

typedef struct ermes_rx_msg {
	enum ermes_rx_kind kind;
	uint32_t	local_address;
	int		number;
	int		external, opid;	/* EB, and the OPID that follows the header (§5.5.2) */
	int		ait, ain;	/* with AII 1 */
	int		category, urgent, alert;
	int		link_counter;	/* submessage: bits still to come (§10.4) */
	struct {		/* remote programming (Tables 12-14 p.21), by the AIN: */
		int	f;		/* the function F (Table 13) */
		int	opid;		/* AIN 0001, 0010, 0100: zone, country, operator 13 bits */
		int	value;		/* AIN 0001: the initial address; 0010: the paging area */
		int	sm, nl;		/* AIN 1000, 0111: SM and HNL / ENL */
		int	known;		/* an AIN of Table 12 with its whole AIF received */
	} remote;
	int		data_bits;	/* submessage: the message bits it carried (no EOM, no fill) */
	int		parts;		/* long message: submessages received ... */
	int		long_bits;	/* ... its bits by the link counter of the first one received */
	const char	*long_why;	/* ... NULL = complete, else why not */
	char		text[ERMES_RX_TEXT];	/* UTF-8 */
	int		eom;		/* alpha: the end of message character was found */
	int		bad_fill;	/* after the EOM not the fill (EOM repeated, -4 §5.5.4) ... */
	char		after_eom[256];	/* ... and what was there instead, as characters */
	int		chars;		/* characters of the text, and how many of them came from */
	int		chars_corrected; /* codewords with bits corrected */
	int		chars_bad;	/* or not decodable (shown as '?') */
	uint8_t		char_state[ERMES_RX_TEXT]; /* per character: 0 ok, 1 corrected, 2 bad (as pocsag) */
	int		character_set;	/* AIF character set indicator (Table 15 AIN 0010, long), -1 none */
	int		edition;	/* long message: its form, 2 = AIT 000/110 first and 001/101 the
					 * others (-4 ed.2 §10.4 p.33), 1 = AIT 001 in all (-4 ed.1 §11.4
					 * p.30, or an ed.2 one whose first part was lost) */
	int		repeat;		/* number seen before for this receiver: 1 same text, 2 other text */
	int		missing_from, missing_to; /* numbers skipped before this one (0 = none) */
	int		no_eom;		/* alpha: no end of message found (its codeword in error, or cut) */
	int		missing_part;	/* the rest of the message was not received (lock lost while it
					 * ran on): shown as <..> where it is missing */
	int		words;		/* codewords, header included */
	int		corrected;	/* bits corrected */
	int		bad;		/* codewords not decodable */
	int		batches;	/* batches it spans (§10.5) */
	int		members;	/* group text: the pointers seen for its CTAP (12 s) */
	uint32_t	member[ERMES_RX_MAX_MEMBERS];
	int		member_number[ERMES_RX_MAX_MEMBERS];
} ermes_rx_msg_t;

typedef void (*ermes_rx_batch_cb_t)(void *priv, const ermes_rx_batch_t *batch);
typedef void (*ermes_rx_msg_cb_t)(void *priv, const ermes_rx_batch_t *batch, const ermes_rx_msg_t *msg);

typedef struct ermes_rx {
	int		channel;	/* 1..16: the long batch from the slot order; 0: found by the next sync */
	void		*priv;
	ermes_rx_batch_cb_t batch_cb;
	ermes_rx_msg_cb_t msg_cb;
	const struct pager_charset *charset;

	/* bit level */
	uint64_t	shift;		/* the last 60 bits */
	uint64_t	bit_count;
	int		locked;
	int		inverted_seen;
	uint8_t		bits[ERMES_BATCH_CW_LAST * ERMES_CW_BITS + 60];
	int		nbits;		/* bits of the batch collected, preamble and SW1 included */
	int		length;		/* codewords of the batch, 0 = not known yet */
	int		sync_errors;
	int		flywheel;
	int		lost;		/* batches in a row taken without sync */

	uint64_t	batch_start;	/* bit count where the batch being collected starts */

	/* a message running on into the next batch (§10.5) */
	int		pending;
	uint32_t	pend_info[ERMES_RX_MAX_WORDS];
	int8_t		pend_err[ERMES_RX_MAX_WORDS];
	int		pend_words;
	int		pend_batches;
	uint64_t	pend_ia_bit;	/* start of its receiver's initial address batch */
	uint64_t	cur_start;	/* start of the batch being decoded */
	ermes_rx_batch_t last_batch;	/* the last batch decoded (for a message flushed later) */
	int		open_md;	/* the batch before ended with a delimiter: a message may start
					 * right after the next address partition (-5 Fig.5, Fig.9) */

	/* the initial addresses of the last batches with where they started: a receiver searches
	 * for its message 12 s from the start of the batch with its initial address (§10.8) */
	struct {
		uint64_t	start;
		int		n;
		uint32_t	ia[ERMES_MAX_IA];
	} hist[ERMES_BATCHES + 1];
	int		hist_pos;

	/* group calls: the pointers per CTAP, with the start of the member's initial address batch */
	struct {
		int		n;
		uint32_t	la[ERMES_RX_MAX_MEMBERS];
		int		number[ERMES_RX_MAX_MEMBERS];
		uint64_t	ia_start[ERMES_RX_MAX_MEMBERS];
	} ctap[16];

	/* message numbers per receiver (local address, home operator): repeats and gaps (-5 §7.7,
	 * §8.2) */
	struct {
		uint32_t	la;
		int		opid;
		int		number;
		uint32_t	text_hash;
		uint64_t	used;
	} seen[256];
	uint64_t	seen_clock;

	/* long messages being put together (§10.4), per receiver: the message bits of their
	 * submessages, each a byte: bit 0 the value, bit 1..2 its state (0 ok, 1 corrected, 2 bad) */
	struct {
		int		used;
		uint32_t	la;
		int		opid, external, number, category, urgent, alert, character_set;
		int		first;		/* its first submessage (AIT 000/110) was received */
		int		begun_ait;	/* the AIT of the part it began with (001: ed.1 form) */
		int		total;		/* link counter of the first one received */
		int		expect;		/* link counter the next one should have */
		int		parts;
		int		gaps;		/* link counters that did not follow on */
		int		gap_at[ERMES_RX_LONG_GAPS]; /* where in bits[] */
		uint64_t	last;		/* bit count at the last submessage */
		int		nbits;
		uint8_t		bits[ERMES_RX_LONG_BITS];
	} lng[ERMES_RX_LONG_SLOTS];

	/* counts */
	int		batches, messages;
	int		complete, damaged, incomplete;	/* texts: whole, with '?', a part or the end missing */
	int		runs_on;			/* of them over several batches (§10.5) */
} ermes_rx_t;

/* channel 1..16 (0: not known), charset: the network's codepage for alphanumeric text (a pager
 * is told another only per message, Table 15) */
void ermes_rx_init(ermes_rx_t *rx, int channel, const struct pager_charset *charset, void *priv,
		   ermes_rx_batch_cb_t batch_cb, ermes_rx_msg_cb_t msg_cb);
/* one symbol: two bits, first bit high (00 01 11 10 = lowest to highest deviation) */
void ermes_rx_dibit(ermes_rx_t *rx, int dibit);

/* the signal ended (no signal, the end of the input, teardown): a batch under way is decoded as
 * far as it was received (a partial batch), a message running on is flushed, the lock drops */
void ermes_rx_end(ermes_rx_t *rx);
void ermes_rx_bit(ermes_rx_t *rx, int bit);
/* "message to 0x318E40 number 4 alpha ..." */
const char *ermes_rx_msg_str(const ermes_rx_msg_t *msg);

#endif /* ERMES_RX_H */
