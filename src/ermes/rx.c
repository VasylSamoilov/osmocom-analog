/* ERMES receiver: protocol part (batches, messages)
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
#include "../libpagercharset/pager_charset.h"
#include "rx.h"

#define SYNC_BITS	(2 * ERMES_CW_BITS)	/* preamble and SW1 (§5.2) */
#define HUNT_ERRORS	4	/* bits off in preamble + SW1 to lock: no false locks on noise */
#define TRACK_ERRORS	12	/* bits off where the next sync is expected */
#define MD_ERRORS	2	/* a delimiter with 3 bits off is "in error" (-5 §7.6 NOTE) */
#define MD_ERRORS_NO_CODEWORD 4	/* ... but still a delimiter when it is no codeword either */
#define APT_ERRORS	3
#define APT_ERRORS_NO_CODEWORD 6
#define CTAP_BITS	(12 * ERMES_BIT_RATE)	/* the members' search: 12 s (§10.8.2) */

#define INFO(cw)	((cw) >> (ERMES_CW_BITS - ERMES_INFO_BITS))

void ermes_rx_init(ermes_rx_t *rx, int channel, const struct pager_charset *charset, void *priv,
		   ermes_rx_batch_cb_t batch_cb, ermes_rx_msg_cb_t msg_cb)
{
	memset(rx, 0, sizeof(*rx));
	rx->channel = channel;
	rx->charset = charset;
	rx->priv = priv;
	rx->batch_cb = batch_cb;
	rx->msg_cb = msg_cb;
}

static uint32_t word_at(const uint8_t *bits, int pos)
{
	uint32_t w = 0;
	int i;

	for (i = 0; i < ERMES_CW_BITS; i++)
		w = (w << 1) | bits[pos + i];
	return w;
}

/* bits off from preamble + SW1, in the last 60 bits */
static int sync_distance(uint64_t shift)
{
	return ermes_distance((uint32_t)(shift >> ERMES_CW_BITS), ERMES_PREAMBLE)
	     + ermes_distance((uint32_t)shift, ERMES_SW1);
}

/* the same with the FM polarity the other way: the first bit of every dibit flips (00 <-> 10,
 * 01 <-> 11) */
static int sync_distance_inverted(uint64_t shift)
{
	uint64_t flip = 0;
	int i;

	for (i = 0; i < SYNC_BITS; i += 2)
		flip |= 1ull << (i + 1);
	return sync_distance(shift ^ flip);
}

/* the slot of a batch type on our channel; -1 if not known */
static int batch_slot(const ermes_rx_t *rx, int batch)
{
	int slot;

	if (!rx->channel)
		return -1;
	for (slot = 0; slot < ERMES_BATCHES; slot++) {
		if (ermes_channel_batch(rx->channel, slot) == batch)
			return slot;
	}
	return -1;
}

/*
 * Messages
 */

/* bits of the information fields after the header, MSB of the first word first */
static uint32_t get_bits(const uint32_t *info, int bit, int n)
{
	uint32_t v = 0;
	int i;

	for (i = 0; i < n; i++, bit++)
		v = (v << 1) | ((info[bit / ERMES_INFO_BITS] >> (ERMES_INFO_BITS - 1 - bit % ERMES_INFO_BITS)) & 1);
	return v;
}

/* the state of the bits [bit, bit + n): 0 all from correct codewords, 1 one corrected, 2 one not
 * decodable */
static int bits_state(const int8_t *err, int bit, int n)
{
	int i, s = 0;

	for (i = bit / ERMES_INFO_BITS; i <= (bit + n - 1) / ERMES_INFO_BITS; i++) {
		if (err[i] < 0)
			return 2;
		if (err[i] > 0)
			s = 1;
	}
	return s;
}

/* the start of the batch with the receiver's initial address, if it was sent in the 12 s before
 * the batch starting at 'now' (-4 §10.8.1/§10.8.2: a receiver searches 12 s from the start of that
 * batch); 0 if not */
static uint64_t ia_start(const ermes_rx_t *rx, const ermes_rx_batch_t *b, uint64_t now, uint32_t la)
{
	uint32_t ia = la >> (ERMES_LA_BITS - ERMES_IA_BITS);
	uint64_t best = 0;
	int h, i;

	for (i = 0; i < b->ia_count; i++) {
		if (b->ia[i] == ia)
			return now;
	}
	for (h = 0; h < ERMES_BATCHES + 1; h++) {
		if (!rx->hist[h].start || rx->hist[h].start >= now || now - rx->hist[h].start >= (uint64_t)CTAP_BITS)
			continue;
		for (i = 0; i < rx->hist[h].n; i++) {
			if (rx->hist[h].ia[i] == ia && rx->hist[h].start > best)
				best = rx->hist[h].start;
		}
	}
	return best;
}

static uint32_t text_hash(const char *s)
{
	uint32_t h = 2166136261u;

	while (*s)
		h = (h ^ (uint8_t)*s++) * 16777619u;
	return h;
}

static int long_find(const ermes_rx_t *rx, const ermes_rx_msg_t *m);

/* message numbers of a receiver: a repeat (-5 §7.7) or numbers skipped (-5 §8.2) */
static void numbers(ermes_rx_t *rx, ermes_rx_msg_t *m)
{
	int i, oldest = 0, expect;
	uint32_t h = text_hash(m->text);

	if (!m->number || m->kind == ERMES_RX_GROUP || m->kind == ERMES_RX_OTHER)
		return;
	/* a long message's number counts once, at its first submessage (AIT 000 or 110, -4 §10.4; in
	 * edition 1 an AIT 001 that begins one): other messages may come between its submessages
	 * with the next numbers (n, n+1, n). An AIT 101 part never begins one (edition 2 only, its
	 * first is 110, -4 Table 10 p.20): with none under way its first part was lost, and its
	 * number is not counted (the next message shows it missing, as a lost message) */
	if (m->kind == ERMES_RX_LONG || (m->kind == ERMES_RX_SUBMESSAGE && m->ait != ERMES_AIT_LONG_FIRST
	 && m->ait != ERMES_AIT_LONG_CS_FIRST && (m->ait == ERMES_AIT_LONG_CS_OTHER || long_find(rx, m) < ERMES_RX_LONG_SLOTS)))
		return;
	rx->seen_clock++;
	for (i = 0; i < 256; i++) {
		if (rx->seen[i].used && rx->seen[i].la == m->local_address && rx->seen[i].opid == m->opid)
			break;
		if (rx->seen[i].used < rx->seen[oldest].used)
			oldest = i;
	}
	if (i == 256) {
		i = oldest;
		rx->seen[i].la = m->local_address;
		rx->seen[i].opid = m->opid;
		rx->seen[i].number = m->number;
		rx->seen[i].text_hash = h;
		rx->seen[i].used = rx->seen_clock;
		return;
	}
	rx->seen[i].used = rx->seen_clock;
	if (m->kind == ERMES_RX_LAST_NUMBER) {
		/* the latest number sent: anything after the one seen was missed */
		if (m->number != rx->seen[i].number) {
			m->missing_from = rx->seen[i].number % 31 + 1;
			m->missing_to = m->number;
			rx->seen[i].number = m->number;
		}
		return;
	}
	if (m->number == rx->seen[i].number) {
		/* a following part (AIT 001/101) with no long message of its number under way: one
		 * whose earlier part was cut off (lock lost), not a repeat */
		if (m->kind == ERMES_RX_SUBMESSAGE && m->ait != ERMES_AIT_LONG_FIRST && m->ait != ERMES_AIT_LONG_CS_FIRST)
			return;
		m->repeat = (h == rx->seen[i].text_hash) ? 1 : 2;
		return;
	}
	expect = rx->seen[i].number % 31 + 1;
	if (m->number != expect) {
		m->missing_from = expect;
		m->missing_to = (m->number + 29) % 31 + 1;
	}
	rx->seen[i].number = m->number;
	rx->seen[i].text_hash = h;
}

/* the text of a message: alpha up to EOM, numeric to the end; stops where -5 §7.5/§7.6 say */
static void decode_text(ermes_rx_t *rx, ermes_rx_msg_t *m, const uint32_t *info, const int8_t *err, int n)
{
	int bit, total = n * ERMES_INFO_BITS, len = 0, i, code, state, eom_bit = -1;
	const struct pager_charset *cs = rx->charset;
	const char *s;
	char hex[8];

	/* a character set indicated in the AIF (-4 Table 15 AIN 0010, Table 10 AIT 110/101, §5.5.1.2.1 p.20): its
	 * table, 00000 = Table B.3; one this program has no table for shows every code as <0xNN> */
	if (m->character_set >= 0)
		cs = ermes_charset_by_indicator(m->character_set);
	m->text[0] = '\0';
	if (m->category == ERMES_CAT_NUMERIC) {
		/* a monitor, not a pager: digits from a codeword in error are '?' and the text goes on
		 * (a pager shows nothing after it, -5 §7.5) */
		for (bit = 0; bit + ERMES_NUMERIC_BITS <= total; bit += ERMES_NUMERIC_BITS) {
			state = bits_state(err, bit, ERMES_NUMERIC_BITS);
			if (len < ERMES_RX_TEXT - 1) {
				m->char_state[len] = state;
				m->text[len++] = (state == 2) ? '?' : ermes_numeric_char(get_bits(info, bit, ERMES_NUMERIC_BITS));
			}
		}
		/* trailing fill (spaces) */
		while (len && m->text[len - 1] == ' ')
			len--;
		m->text[len] = '\0';
		for (i = 0; i < len; i++) {
			m->chars_corrected += (m->char_state[i] == 1);
			m->chars_bad += (m->char_state[i] == 2);
		}
		m->chars = len;
		m->data_bits = total;
		return;
	}
	if (m->category != ERMES_CAT_ALPHA && m->category != ERMES_CAT_TRANSPARENT)
		return;
	if (m->category == ERMES_CAT_TRANSPARENT) {
		/* the data, then a single 1 bit and binary zeros to the end of the codeword (-4 §5.5.4
		 * p.23 Fig.14): the data ends before the last 1. Shown as the sender gives it: hex
		 * "0x6A" when the bits fill whole digits, else bits "0110"; '?' from a codeword in
		 * error. A codeword in error after the data hides where it ends: INCOMPLETE. */
		int end = -1, nbits, unit;

		for (bit = total - 1; bit >= 0; bit--) {
			if (bits_state(err, bit, 1) == 2)
				break;
			if (get_bits(info, bit, 1)) {
				end = bit;
				break;
			}
		}
		if (end >= 0) {
			nbits = end;
			m->eom = 1;
		} else {
			nbits = bit + 1;	/* up to the codeword in error (0: no end bit at all) */
			m->no_eom = 1;
		}
		unit = (nbits && !(nbits % 4) && m->eom) ? 4 : 1;
		if (unit == 4)
			len = snprintf(m->text, ERMES_RX_TEXT, "0x");
		for (bit = 0; bit + unit <= nbits && len < ERMES_RX_TEXT - 1 && m->chars < ERMES_RX_TEXT; bit += unit) {
			state = bits_state(err, bit, unit);
			code = get_bits(info, bit, unit);
			m->text[len++] = (state == 2) ? '?' : "0123456789ABCDEF"[code];
			m->char_state[m->chars++] = state;
			m->chars_corrected += (state == 1);
			m->chars_bad += (state == 2);
		}
		m->text[len] = '\0';
		m->data_bits = nbits;
		return;
	}
	/* a monitor, not a pager: characters from a codeword in error are '?' and the text goes on (a
	 * pager stops after two in a row, -5 §7.6); the 7-bit grid does not depend on them */
	for (bit = 0; bit + ERMES_ALPHA_BITS <= total; bit += ERMES_ALPHA_BITS) {
		state = bits_state(err, bit, ERMES_ALPHA_BITS);
		code = get_bits(info, bit, ERMES_ALPHA_BITS);
		if (state == 2) {
			s = "?";
		} else if (code == ERMES_EOM) {
			/* the end mark is not shown */
			m->eom = 1;
			eom_bit = bit + ERMES_ALPHA_BITS;
			break;
		} else {
			/* a code without a glyph as <0xNN>: the log line stays one line (LF, CR, ESC
			 * have their glyphs) and the code is not lost */
			s = cs ? pager_charset_decode(cs, code) : NULL;
			if (!s) {
				snprintf(hex, sizeof(hex), "<0x%02X>", code);
				s = hex;
			}
		}
		if (len + (int)strlen(s) < ERMES_RX_TEXT - 1 && m->chars < ERMES_RX_TEXT) {
			strcpy(m->text + len, s);
			len += strlen(s);
			m->char_state[m->chars++] = state;
			m->chars_corrected += (state == 1);
			m->chars_bad += (state == 2);
		}
	}
	/* the message bits, as the link counter counts them: no EOM, no fill (§10.4 p.33) */
	m->data_bits = m->eom ? eom_bit - ERMES_ALPHA_BITS : bit;
	if (!m->eom) {
		m->no_eom = 1;	/* its codeword was in error or the message was cut */
		return;
	}
	/* after the EOM: the fill, EOM repeated to the end of the codeword (-4 §5.5.4); anything else
	 * is shown apart, with a warning */
	for (bit = eom_bit; bit < total; bit++) {
		if (bits_state(err, bit, 1) == 2)
			continue;
		if (get_bits(info, bit, 1) != ((ERMES_EOM >> (ERMES_ALPHA_BITS - 1 - (bit - eom_bit) % ERMES_ALPHA_BITS)) & 1)) {
			m->bad_fill = 1;
			break;
		}
	}
	if (m->bad_fill) {
		int alen = 0;

		for (bit = eom_bit; bit + ERMES_ALPHA_BITS <= total; bit += ERMES_ALPHA_BITS) {
			code = get_bits(info, bit, ERMES_ALPHA_BITS);
			if (bits_state(err, bit, ERMES_ALPHA_BITS) == 2)
				s = "?";
			else if (!(s = cs ? pager_charset_decode(cs, code) : NULL)) {
				snprintf(hex, sizeof(hex), "<0x%02X>", code);
				s = hex;
			}
			if (alen + (int)strlen(s) < (int)sizeof(m->after_eom) - 1) {
				strcpy(m->after_eom + alen, s);
				alen += strlen(s);
			}
		}
	}
}

/*
 * Long messages (-4 §10.4 p.33-34): the submessages of a receiver, all with one number, put together
 * by their link counters. "The receiver shall count the message bits it receives. EOM and filler
 * bits shall not be counted ... If the result is zero and the AIT field of the first received
 * submessage is 000 or 110 then the complete message has been received. If [it] is 001 or 101,
 * then ... at least one part of the message is missing." A link counter that does not follow on
 * from the one before (minus the bits counted) is a submessage lost in between. Time-out: the
 * longest time between submessages, the active cycle period plus one minute (-4 p.34, -5 §6.5.1
 * p.16), is 61 min (HNL or ENL 5, an address active in one cycle of 60, Table 19 p.36); the
 * decoder does not know the receiver's HNL/ENL, so it waits that long.
 */
#define LONG_TIMEOUT_BITS	((uint64_t)61 * 60 * ERMES_BIT_RATE)
#define LONG_WORDS		(ERMES_RX_LONG_BITS / ERMES_INFO_BITS + 2)

static void text_append(ermes_rx_msg_t *m, int *len, const char *s)
{
	int l = strlen(s);

	if (*len + l >= ERMES_RX_TEXT)
		return;	/* capped: the text of the log line */
	memcpy(m->text + *len, s, l + 1);
	*len += l;
}

/* report the long message of slot s and free it; why: NULL = complete. (Its number was counted
 * at its first submessage, numbers().) */
static void long_report(ermes_rx_t *rx, ermes_rx_batch_t *b, int s, const char *why)
{
	static uint32_t w[LONG_WORDS];
	static int8_t e[LONG_WORDS];
	static ermes_rx_msg_t m, part;
	int run, from, to, k, len = 0, st, nw, nb;

	memset(&m, 0, sizeof(m));
	m.kind = ERMES_RX_LONG;
	m.local_address = rx->lng[s].la;
	m.opid = rx->lng[s].opid;
	m.external = rx->lng[s].external;
	m.number = rx->lng[s].number;
	m.category = rx->lng[s].category;
	m.urgent = rx->lng[s].urgent;
	m.alert = rx->lng[s].alert;
	m.character_set = rx->lng[s].character_set;
	m.parts = rx->lng[s].parts;
	m.long_bits = rx->lng[s].total;
	m.long_why = why;
	m.edition = (rx->lng[s].begun_ait == ERMES_AIT_LONG_OTHER) ? 1 : 2;
	m.text[0] = '\0';
	/* begun with AIT 101: an ed.2 message whose first part is missing */
	if (!rx->lng[s].first && rx->lng[s].begun_ait != ERMES_AIT_LONG_OTHER)
		text_append(&m, &len, "<..>");
	/* the runs of bits between lost submessages, each decoded as a text */
	for (run = 0; run <= rx->lng[s].gaps; run++) {
		from = run ? rx->lng[s].gap_at[run - 1] : 0;
		to = (run < rx->lng[s].gaps) ? rx->lng[s].gap_at[run] : rx->lng[s].nbits;
		if (run)
			text_append(&m, &len, "<..>");
		memset(w, 0, sizeof(w));
		memset(e, 0, sizeof(e));
		/* the run's bits into words again (nb: bits written), each word's state from its bits'
		 * (-1 bad, 1 corrected) */
		for (nb = 0, k = from; k < to; k++, nb++) {
			w[nb / ERMES_INFO_BITS] |= (uint32_t)(rx->lng[s].bits[k] & 1) << (ERMES_INFO_BITS - 1 - nb % ERMES_INFO_BITS);
			st = rx->lng[s].bits[k] >> 1;
			if (st == 2)
				e[nb / ERMES_INFO_BITS] = -1;
			else if (st == 1 && e[nb / ERMES_INFO_BITS] == 0)
				e[nb / ERMES_INFO_BITS] = 1;
		}
		/* the end as on the air: alphanumeric EOM and EOM fill, numeric space (Table B.1 code
		 * 1011) fill (-4 §5.5.4 p.23) */
		{
			int code = (m.category == ERMES_CAT_ALPHA) ? ERMES_EOM : 0xB;
			int width = (m.category == ERMES_CAT_ALPHA) ? ERMES_ALPHA_BITS : ERMES_NUMERIC_BITS;

			for (k = 0; k < width || nb % ERMES_INFO_BITS; k++, nb++)
				w[nb / ERMES_INFO_BITS] |= (uint32_t)((code >> (width - 1 - k % width)) & 1) << (ERMES_INFO_BITS - 1 - nb % ERMES_INFO_BITS);
		}
		nw = nb / ERMES_INFO_BITS;
		memset(&part, 0, sizeof(part));
		part.category = m.category;
		part.character_set = m.character_set;
		decode_text(rx, &part, w, e, nw);
		text_append(&m, &len, part.text);
		m.chars += part.chars;
		m.chars_corrected += part.chars_corrected;
		m.chars_bad += part.chars_bad;
	}
	if (why && rx->lng[s].expect > 0)
		text_append(&m, &len, "<..>");
	rx->lng[s].used = 0;
	rx->messages++;
	if (why)
		rx->incomplete++;
	else if (m.chars_bad)
		rx->damaged++;
	else
		rx->complete++;
	if (rx->msg_cb)
		rx->msg_cb(rx->priv, b, &m);
}

/* the long message under way of a submessage's receiver and number; ERMES_RX_LONG_SLOTS none */
static int long_find(const ermes_rx_t *rx, const ermes_rx_msg_t *m)
{
	int s;

	for (s = 0; s < ERMES_RX_LONG_SLOTS; s++) {
		if (rx->lng[s].used && rx->lng[s].la == m->local_address && rx->lng[s].opid == m->opid
		 && rx->lng[s].number == m->number)
			break;
	}
	return s;
}

/* a submessage: its message bits to its receiver's long message; data: the information words after
 * the header (and OPID, AIF) */
static void long_part(ermes_rx_t *rx, ermes_rx_batch_t *b, const ermes_rx_msg_t *m, const uint32_t *data, const int8_t *err)
{
	int first = (m->ait == ERMES_AIT_LONG_FIRST || m->ait == ERMES_AIT_LONG_CS_FIRST);
	int s, k, counted, oldest = 0;

	/* "all shall have the same message number" (§10.4 p.33): a long message is its receiver's
	 * submessages of one number. Several of a receiver may be under way at once (their
	 * submessages alternating, on air 2026-11-28), each with its link counter; a submessage of
	 * another number is another message and ends none of them. An AIT 001 part continues the
	 * one of its number under way (begun with AIT 000 in edition 2, with 001 in edition 1), else
	 * it begins one in the form of edition 1 (AIT 001 in all, -4 ed.1 §11.4 p.30). */
	s = long_find(rx, m);
	/* a first submessage of the same number: a new message, the one before did not end; so is a
	 * part whose link counter is more than the bits left (it only goes down) - in the edition 1
	 * form, where no AIT 000 marks the start */
	if (s < ERMES_RX_LONG_SLOTS && first) {
		long_report(rx, b, s, "a new first submessage with its number came before its end");
		s = ERMES_RX_LONG_SLOTS;
	} else if (s < ERMES_RX_LONG_SLOTS && m->link_counter > rx->lng[s].expect) {
		long_report(rx, b, s, "a new message with its number came before its end (its link counter went up)");
		s = ERMES_RX_LONG_SLOTS;
	}
	if (s == ERMES_RX_LONG_SLOTS) {
		for (s = 0; s < ERMES_RX_LONG_SLOTS && rx->lng[s].used; s++) {
			if (rx->lng[s].last < rx->lng[oldest].last)
				oldest = s;
		}
		if (s == ERMES_RX_LONG_SLOTS) {
			long_report(rx, b, oldest, "too many long messages at once for this decoder");
			s = oldest;
		}
	}
	if (!rx->lng[s].used) {
		rx->lng[s].used = 1;
		rx->lng[s].la = m->local_address;
		rx->lng[s].opid = m->opid;
		rx->lng[s].external = m->external;
		rx->lng[s].number = m->number;
		rx->lng[s].category = m->category;
		rx->lng[s].urgent = m->urgent;
		rx->lng[s].alert = m->alert;
		rx->lng[s].character_set = m->character_set;
		rx->lng[s].first = first;
		rx->lng[s].begun_ait = m->ait;
		rx->lng[s].total = m->link_counter;
		rx->lng[s].expect = m->link_counter;
		rx->lng[s].parts = 0;
		rx->lng[s].gaps = 0;
		rx->lng[s].nbits = 0;
	} else if (m->link_counter != rx->lng[s].expect && rx->lng[s].gaps < ERMES_RX_LONG_GAPS)
		rx->lng[s].gap_at[rx->lng[s].gaps++] = rx->lng[s].nbits;
	counted = (m->data_bits < m->link_counter) ? m->data_bits : m->link_counter;
	for (k = 0; k < counted && rx->lng[s].nbits < ERMES_RX_LONG_BITS; k++)
		rx->lng[s].bits[rx->lng[s].nbits++] = get_bits(data, k, 1) | (bits_state(err, k, 1) << 1);
	rx->lng[s].parts++;
	rx->lng[s].last = rx->bit_count;
	rx->lng[s].expect = m->link_counter - counted;
	if (rx->lng[s].expect > 0)
		return;
	/* begun with AIT 001: the form of edition 1, whole (an ed.2 one whose first part was lost
	 * looks the same); begun with AIT 101: ed.2 only, its first part (110) lost */
	if (!rx->lng[s].first && rx->lng[s].begun_ait != ERMES_AIT_LONG_OTHER)
		long_report(rx, b, s, "its first submessage (AIT 110) was not received");
	else if (rx->lng[s].gaps)
		long_report(rx, b, s, "a submessage was not received");
	else
		long_report(rx, b, s, NULL);
}

/* each batch: a long message whose next submessage did not come in time */
static void long_timeout(ermes_rx_t *rx, ermes_rx_batch_t *b)
{
	int s;

	for (s = 0; s < ERMES_RX_LONG_SLOTS; s++) {
		if (rx->lng[s].used && rx->bit_count - rx->lng[s].last > LONG_TIMEOUT_BITS)
			long_report(rx, b, s, "time-out: no further submessage within 61 min (-4 §10.4 p.34)");
	}
}

/* stage 3 of a group call, a message to a CTA: the members whose pointer named this CTAP and whose
 * search (12 s from the start of their initial address batch, §10.8.2) still runs when the text
 * commences - start: the batch where its header is ("group messages should commence within 12
 * seconds"; a text that runs on into the next batch is still theirs) */
static void group_members(ermes_rx_t *rx, ermes_rx_msg_t *m, uint64_t start)
{
	int c = m->local_address & 15, i;

	m->kind = ERMES_RX_GROUP;
	for (i = 0; i < rx->ctap[c].n; i++) {
		if (start - rx->ctap[c].ia_start[i] >= (uint64_t)CTAP_BITS)
			continue;
		m->member[m->members] = rx->ctap[c].la[i];
		m->member_number[m->members++] = rx->ctap[c].number[i];
	}
	rx->ctap[c].n = 0;
}

/* one message: its codewords from the header to (not including) the closing delimiter. The caller
 * has checked its header and that its receiver was initially addressed: ia_bit = the start of that
 * batch. missing: the rest was not received (lock lost while it ran on). */
static void message(ermes_rx_t *rx, ermes_rx_batch_t *b, const uint32_t *info, const int8_t *err, int n, int batches,
		    uint64_t ia_bit, int missing)
{
	static ermes_rx_msg_t m;	/* (its text is up to 64 KiB: not on the stack) */
	uint64_t h;
	int i, j, bit, aii, c, len, data_at = -1;

	memset(&m, 0, sizeof(m));
	m.words = n;
	m.batches = batches;
	m.opid = -1;
	m.character_set = -1;
	for (i = 0; i < n; i++) {
		if (err[i] < 0)
			m.bad++;
		else
			m.corrected += err[i];
	}
	/* Fig.10 p.18: local address 22, number 5, EB 1, AII 1, VIF 7 */
	h = ((uint64_t)info[0] << ERMES_INFO_BITS) | info[1];
	m.local_address = h >> 14;
	m.number = (h >> 9) & 31;
	m.external = (h >> 8) & 1;
	aii = (h >> 7) & 1;
	bit = 2 * ERMES_INFO_BITS;
	/* §5.5.2: EB = 1, the home operator's identity, 13 bits; the AIF (if any) right after it, then
	 * zeros to the end of the codeword */
	if (m.external && bit + ERMES_OPID_BITS <= n * ERMES_INFO_BITS) {
		m.opid = get_bits(info, bit, ERMES_OPID_BITS);
		bit += ERMES_OPID_BITS;
	}
	m.kind = ERMES_RX_MESSAGE;
	if (aii) {
		m.ait = (h >> 4) & 7;
		m.ain = h & 15;
		if (m.ait == ERMES_AIT_CTAP) {
			/* stage 2: kept for the text, with the start of the member's initial address batch */
			m.kind = ERMES_RX_POINTER;
			c = m.ain;
			for (i = 0, j = 0; i < rx->ctap[c].n; i++) {
				if (rx->cur_start - rx->ctap[c].ia_start[i] >= (uint64_t)CTAP_BITS)
					continue;
				rx->ctap[c].la[j] = rx->ctap[c].la[i];
				rx->ctap[c].number[j] = rx->ctap[c].number[i];
				rx->ctap[c].ia_start[j++] = rx->ctap[c].ia_start[i];
			}
			rx->ctap[c].n = j;
			if (j < ERMES_RX_MAX_MEMBERS) {
				rx->ctap[c].la[j] = m.local_address;
				rx->ctap[c].number[j] = m.number;
				rx->ctap[c].ia_start[j] = ia_bit;
				rx->ctap[c].n++;
			}
			goto report;
		}
		if (m.ait == ERMES_AIT_MISC && m.ain == ERMES_AIN_LAST_NUMBER) {
			m.kind = ERMES_RX_LAST_NUMBER;
			goto report;
		}
		if (m.ait == ERMES_AIT_REMOTE) {
			/* §5.5.1.2.2 p.21: the AIF (after the OPID with EB = 1) is F (Table 13), then
			 * by the AIN (Table 14) zone, country, operator and the initial address or the
			 * paging area, or SM and HNL/ENL. Another AIN is reserved ("to give security to
			 * the currently allocated AINs"): F only. A numbered message as any other */
			int need = ERMES_REMOTE_F_BITS;

			m.kind = ERMES_RX_REMOTE;
			switch (m.ain) {
			case ERMES_AIN_REMOTE_IA:
				need += ERMES_OPID_BITS + ERMES_IA_BITS;
				break;
			case ERMES_AIN_REMOTE_PA:
				need += ERMES_OPID_BITS + ERMES_PA_BITS;
				break;
			case ERMES_AIN_REMOTE_OPID:
				need += ERMES_OPID_BITS;
				break;
			case ERMES_AIN_REMOTE_HOME:
			case ERMES_AIN_REMOTE_AWAY:
				need += ERMES_SM_BITS + ERMES_NL_BITS;
				break;
			default:
				need = 0;
			}
			m.remote.f = -1;
			if (bit + ERMES_REMOTE_F_BITS <= n * ERMES_INFO_BITS && bits_state(err, bit, ERMES_REMOTE_F_BITS) < 2)
				m.remote.f = get_bits(info, bit, ERMES_REMOTE_F_BITS);
			if (need && bit + need <= n * ERMES_INFO_BITS && bits_state(err, bit, need) < 2) {
				int b = bit + ERMES_REMOTE_F_BITS;

				m.remote.known = 1;
				if (m.ain == ERMES_AIN_REMOTE_HOME || m.ain == ERMES_AIN_REMOTE_AWAY) {
					m.remote.sm = get_bits(info, b, ERMES_SM_BITS);
					m.remote.nl = get_bits(info, b + ERMES_SM_BITS, ERMES_NL_BITS);
				} else {
					m.remote.opid = get_bits(info, b, ERMES_OPID_BITS);
					if (m.ain == ERMES_AIN_REMOTE_IA)
						m.remote.value = get_bits(info, b + ERMES_OPID_BITS, ERMES_IA_BITS);
					else if (m.ain == ERMES_AIN_REMOTE_PA)
						m.remote.value = get_bits(info, b + ERMES_OPID_BITS, ERMES_PA_BITS);
				}
			}
			goto report;
		}
		if (m.ait == ERMES_AIT_MISC && m.ain == ERMES_AIN_CHARSET && bit + ERMES_AIF_CHARSET_BITS <= n * ERMES_INFO_BITS) {
			/* Table 15 AIN 0010, Fig.13 p.22: UMI 1, ALERT 3, character set 5, category 2.
			 * Always this form of edition 2: edition 1 has a 5 bit AIF there but no sets
			 * ("for future definition", -4 ed.1 §6.5.1.2.3 p.19), so no ed.1 network sends
			 * it meaningfully */
			uint32_t aif = get_bits(info, bit, ERMES_AIF_CHARSET_BITS);

			bit += ERMES_AIF_CHARSET_BITS;
			m.urgent = (aif >> 10) & 1;
			m.alert = (aif >> 7) & 7;
			m.character_set = (aif >> 2) & 31;
			m.category = aif & 3;
			/* a group text (stage 3) may carry it as well */
			if ((m.local_address >> (ERMES_LA_BITS - ERMES_IA_BITS)) == ERMES_CTA_IA)
				group_members(rx, &m, ia_bit);
			goto text;
		}
		if (m.ait == ERMES_AIT_LONG_FIRST || m.ait == ERMES_AIT_LONG_OTHER
		 || m.ait == ERMES_AIT_LONG_CS_OTHER || m.ait == ERMES_AIT_LONG_CS_FIRST) {
			/* §10.4, §5.5.1.2.1 Table 10/11 p.20: AIN = urgent and alert type; AIF =
			 * category 2, link counter 16 (with an additional character set, AIT 110/101:
			 * character set 5, reserved 2) */
			len = ERMES_CATEGORY_BITS + ERMES_LINK_COUNTER_BITS;
			if (m.ait == ERMES_AIT_LONG_CS_OTHER || m.ait == ERMES_AIT_LONG_CS_FIRST)
				len += ERMES_CSI_BITS + 2;
			if (bit + len > n * ERMES_INFO_BITS) {
				m.kind = ERMES_RX_OTHER;
				goto report;
			}
			m.kind = ERMES_RX_SUBMESSAGE;
			m.urgent = (m.ain >> 3) & 1;
			m.alert = m.ain & 7;
			m.category = get_bits(info, bit, ERMES_CATEGORY_BITS);
			m.link_counter = get_bits(info, bit + ERMES_CATEGORY_BITS, ERMES_LINK_COUNTER_BITS);
			if (m.ait == ERMES_AIT_LONG_CS_OTHER || m.ait == ERMES_AIT_LONG_CS_FIRST)
				m.character_set = get_bits(info, bit + ERMES_CATEGORY_BITS + ERMES_LINK_COUNTER_BITS, ERMES_CSI_BITS);
			bit += len;
			goto text;
		}
		m.kind = ERMES_RX_OTHER;
		goto report;
	}
	/* Fig.11: RSVD 1, category 2, UMI 1, alert 3 */
	m.category = (h >> 4) & 3;
	m.urgent = (h >> 3) & 1;
	m.alert = h & 7;
	/* (for a CTA, ia_bit is the start of the batch where the text commences, accept()) */
	if ((m.local_address >> (ERMES_LA_BITS - ERMES_IA_BITS)) == ERMES_CTA_IA)
		group_members(rx, &m, ia_bit);
text:
	/* the data starts with the codeword after the header (and OPID/AIF and their zeros) */
	i = (bit + ERMES_INFO_BITS - 1) / ERMES_INFO_BITS;
	if (i <= n) {
		decode_text(rx, &m, info + i, err + i, n - i);
		data_at = i;
	}
	if (missing) {
		m.missing_part = 1;
		len = strlen(m.text);
		snprintf(m.text + len, ERMES_RX_TEXT - len, "<..>");
	}
report:
	numbers(rx, &m);
	rx->messages++;
	/* the texts; a long message is counted once, put together (long_report) */
	if (m.kind == ERMES_RX_MESSAGE || m.kind == ERMES_RX_GROUP) {
		if (m.missing_part || m.no_eom)
			rx->incomplete++;
		else if (m.chars_bad)
			rx->damaged++;
		else
			rx->complete++;
	}
	rx->runs_on += (batches > 1);
	if (rx->msg_cb)
		rx->msg_cb(rx->priv, b, &m);
	/* a submessage cut off (lock lost) is not added: the next one's link counter then shows the
	 * gap */
	if (m.kind == ERMES_RX_SUBMESSAGE && data_at >= 0 && !missing)
		long_part(rx, b, &m, info + data_at, err + data_at);
}

/* a message delimiter: close to MD, or a bit further off and no codeword either (MD is not a BCH
 * codeword, so a word that decodes is data). Idle fill on a noisy channel is mostly MDs with a
 * few bits off: taken for data they would make messages out of nothing. */
static int is_md(uint32_t cw)
{
	int d = ermes_distance(cw, ERMES_MD);

	if (d <= MD_ERRORS)
		return 1;
	if (d <= MD_ERRORS_NO_CODEWORD && ermes_bch_decode(&cw) < 0)
		return 1;
	return 0;
}

/* codewords from *i up to the next delimiter or the end; *i ends there. Returns how many. */
static int read_run(const uint32_t *cw, int n, int *i, uint32_t *info, int8_t *err)
{
	uint32_t w;
	int k = 0, e;

	for (; *i < n && !is_md(cw[*i]); (*i)++, k++) {
		w = cw[*i];
		e = ermes_bch_decode(&w);
		if (k < ERMES_RX_MAX_WORDS) {
			info[k] = INFO(w);
			err[k] = e;
		}
	}
	return (k > ERMES_RX_MAX_WORDS) ? ERMES_RX_MAX_WORDS : k;
}

/* is a run of codewords a message? Its header must decode and its receiver must have been
 * initially addressed in the 12 s before (a text to a CTA needs none): else it is fill or a
 * message nobody searches for (-4 §10.8.1, -5 7.1.5). *ia_bit = the start of that batch. */
static int accept(ermes_rx_t *rx, ermes_rx_batch_t *b, const uint32_t *info, const int8_t *err, int k, uint64_t *ia_bit)
{
	uint32_t la;

	if (k < 2 || err[0] < 0 || err[1] < 0) {
		b->unreadable++;
		return 0;
	}
	la = ((((uint64_t)info[0] << ERMES_INFO_BITS) | info[1]) >> 14);
	if ((la >> (ERMES_LA_BITS - ERMES_IA_BITS)) == ERMES_CTA_IA) {
		*ia_bit = rx->cur_start;
		return 1;
	}
	*ia_bit = ia_start(rx, b, rx->cur_start, la);
	if (!*ia_bit) {
		b->no_ia++;
		return 0;
	}
	return 1;
}

static void run_on(ermes_rx_t *rx, const uint32_t *info, const int8_t *err, int k, uint64_t ia_bit)
{
	memcpy(rx->pend_info, info, k * sizeof(info[0]));
	memcpy(rx->pend_err, err, k * sizeof(err[0]));
	rx->pend_words = k;
	rx->pend_batches = 1;
	rx->pend_ia_bit = ia_bit;
	rx->pending = 1;
}

/* the message partition: codewords after de-interleaving */
static void message_partition(ermes_rx_t *rx, ermes_rx_batch_t *b, const uint32_t *cw, int n)
{
	uint32_t info[ERMES_RX_MAX_WORDS];
	int8_t err[ERMES_RX_MAX_WORDS];
	int i = 0, k, last_la = -1;
	uint64_t ia_bit;

	if (rx->pending) {
		/* the rest of a message of the batch before comes first (§10.5), up to its delimiter */
		k = read_run(cw, n, &i, info, err);
		if (rx->pend_words + k > ERMES_RX_MAX_WORDS)
			k = ERMES_RX_MAX_WORDS - rx->pend_words;
		memcpy(rx->pend_info + rx->pend_words, info, k * sizeof(info[0]));
		memcpy(rx->pend_err + rx->pend_words, err, k * sizeof(err[0]));
		rx->pend_words += k;
		rx->pend_batches++;
		if (i == n)
			goto out;	/* runs on further */
		rx->pending = 0;
		message(rx, b, rx->pend_info, rx->pend_err, rx->pend_words, rx->pend_batches, rx->pend_ia_bit, 0);
	} else if (rx->open_md) {
		/* the batch before ended with a delimiter: a message may start right here (-5 Fig.5,
		 * Fig.9); fill otherwise (Fig.4) */
		k = read_run(cw, n, &i, info, err);
		if (k && accept(rx, b, info, err, k, &ia_bit)) {
			if (i == n) {
				run_on(rx, info, err, k, ia_bit);
				goto out;
			}
			message(rx, b, info, err, k, 1, ia_bit, 0);
		} else
			b->fill += k;
	} else {
		/* anything before the first delimiter is fill (-5 §7.1.2 Fig.4) */
		for (; i < n && !is_md(cw[i]); i++)
			b->fill++;
	}
	while (i < n) {
		/* at a delimiter; more delimiters are idle fill (§5.5.6) */
		while (i < n && is_md(cw[i]))
			i++;
		if (i == n)
			break;
		k = read_run(cw, n, &i, info, err);
		if (!accept(rx, b, info, err, k, &ia_bit))
			continue;
		/* the order the pagers rely on (a5baa58): ascending local address */
		{
			uint32_t la = ((((uint64_t)info[0] << ERMES_INFO_BITS) | info[1]) >> 14);

			if ((int)la < last_la)
				b->not_ascending++;
			last_la = la;
		}
		if (i == n) {
			run_on(rx, info, err, k, ia_bit);	/* into the next batch */
			break;
		}
		message(rx, b, info, err, k, 1, ia_bit, 0);
	}
out:
	rx->open_md = (!rx->pending && n > 0 && is_md(cw[n - 1]));
}

/* a message that was running on when the lock was lost: reported with <..> for the rest */
static int batch_length(ermes_rx_t *rx);

static void flush_pending(ermes_rx_t *rx)
{
	if (!rx->pending)
		return;
	rx->pending = 0;
	message(rx, &rx->last_batch, rx->pend_info, rx->pend_err, rx->pend_words, rx->pend_batches, rx->pend_ia_bit, 1);
}

/* the lock is gone: a message running on is flushed, the hunt for a sync starts again */
static void unlock(ermes_rx_t *rx)
{
	rx->locked = 0;
	rx->nbits = 0;
	rx->length = 0;
	rx->lost = 0;
	flush_pending(rx);
}

/* a batch is in rx->bits: its first 'have' codewords (all of it, or fewer when the signal ended
 * in it: a partial batch, decoded as far as it was received) */
static void batch(ermes_rx_t *rx, int have)
{
	ermes_rx_batch_t b;
	uint32_t w, msg[ERMES_BATCH_CW_LAST];
	int e, a, m, k, len = rx->length;

	memset(&b, 0, sizeof(b));
	b.length = len;
	if (have > len)
		have = len;
	b.received = have;
	b.sync_errors = rx->sync_errors;
	b.flywheel = rx->flywheel;
	/* no system information in: nothing of the batch to tell */
	if (have < 5) {
		unlock(rx);
		return;
	}

	/* system information (§5.3, Fig.5): country 7, operator 3, PA 6, ETI 1, BAI 1 / FSI 5,
	 * cycle 6, SSN 3, batch 4; SSI (§5.3.2): SSIT 4, SSIF 14 */
	w = word_at(rx->bits, 2 * ERMES_CW_BITS);
	e = ermes_bch_decode(&w);
	if (e >= 0) {
		w = INFO(w);
		b.country = w >> 11;
		b.operator = (w >> 8) & 7;
		b.pa = (w >> 2) & 63;
		b.eti = (w >> 1) & 1;
		b.bai = w & 1;
		b.corrected += e;
	} else
		b.bad++;
	w = word_at(rx->bits, 3 * ERMES_CW_BITS);
	k = ermes_bch_decode(&w);
	if (k >= 0) {
		w = INFO(w);
		b.fsi = w >> 13;
		b.cycle = (w >> 7) & 63;
		b.ssn = (w >> 4) & 7;
		b.batch = w & 15;
		b.corrected += k;
	} else
		b.bad++;
	b.si_ok = (e >= 0 && k >= 0);
	w = word_at(rx->bits, 4 * ERMES_CW_BITS);
	e = ermes_bch_decode(&w);
	if (e >= 0) {
		w = INFO(w);
		b.ssi_ok = 1;
		b.ssit = w >> 14;
		b.ssif = w & 0x3FFF;
		b.corrected += e;
	} else
		b.bad++;
	/* no sync where the batch was expected and no system information: no batch (the signal is
	 * gone, or it was never one): not reported, the lock drops */
	if (b.flywheel && !b.si_ok) {
		unlock(rx);
		return;
	}

	/* address partition (§5.4): initial addresses, then APTs up to a codeblock boundary, so the
	 * message partition starts at codeword 10, 19, 28, ... (I + J = 5, 14, 23, ...) */
	for (a = 5; a < have; a++) {
		w = word_at(rx->bits, a * ERMES_CW_BITS);
		if (ermes_distance(w, ERMES_APT) <= APT_ERRORS)
			break;
		e = ermes_bch_decode(&w);
		/* an APT further off is still one when it is no codeword either (APT is not one) */
		if (e < 0 && ermes_distance(word_at(rx->bits, a * ERMES_CW_BITS), ERMES_APT) <= APT_ERRORS_NO_CODEWORD)
			break;
		if (e < 0) {
			b.ia_bad++;
			b.bad++;
			continue;
		}
		b.corrected += e;
		if (b.ia_count < ERMES_MAX_IA)
			b.ia[b.ia_count++] = INFO(w);
	}
	for (m = 10; m <= a; m += ERMES_CODEBLOCK_CW)
		;
	if (m > len) {
		b.bad++;
		m = len;
	}
	b.apt = m - a;
	b.apt_expected = ermes_apt_count(b.ia_count + b.ia_bad);
	if (have < len && a >= have) {
		/* ended in the address partition: its APTs not received */
		b.apt = b.apt_expected;
		m = len;
	}
	/* the codeblocks received whole (a partial batch: those before the signal ended) */
	b.codeblocks = (have > m) ? (have - m) / ERMES_CODEBLOCK_CW : 0;

	/* message partition (§7): codeblocks of 9 interleaved codewords */
	for (k = 0; k < b.codeblocks; k++)
		ermes_deinterleave(rx->bits + (m + k * ERMES_CODEBLOCK_CW) * ERMES_CW_BITS, msg + k * ERMES_CODEBLOCK_CW);
	for (k = 0; k < b.codeblocks * ERMES_CODEBLOCK_CW; k++) {
		if (is_md(msg[k]))
			continue;
		w = msg[k];
		e = ermes_bch_decode(&w);
		if (e < 0)
			b.bad++;
		else
			b.corrected += e;
	}
	rx->batches++;
	rx->cur_start = rx->batch_start;
	/* the messages, then the batch with what was counted in them */
	message_partition(rx, &b, msg, b.codeblocks * ERMES_CODEBLOCK_CW);
	long_timeout(rx, &b);
	if (rx->batch_cb)
		rx->batch_cb(rx->priv, &b);
	rx->last_batch = b;

	/* its initial addresses, for the receivers' 12 s search (§10.8) */
	rx->hist[rx->hist_pos].start = rx->cur_start;
	rx->hist[rx->hist_pos].n = b.ia_count;
	memcpy(rx->hist[rx->hist_pos].ia, b.ia, b.ia_count * sizeof(b.ia[0]));
	rx->hist_pos = (rx->hist_pos + 1) % (ERMES_BATCHES + 1);

	rx->lost = 0;
}

void ermes_rx_end(ermes_rx_t *rx)
{
	if (!rx->locked)
		return;
	/* the batch under way, as far as it came (its length from its SI, else the longest) */
	if (rx->nbits >= SYNC_BITS) {
		if (rx->length <= 0)
			rx->length = (rx->nbits >= 5 * ERMES_CW_BITS && batch_length(rx)) ? batch_length(rx) : ERMES_BATCH_CW_LAST;
		batch(rx, rx->nbits / ERMES_CW_BITS);
	}
	unlock(rx);
}

/* the length of the batch, once its SI is in */
static int batch_length(ermes_rx_t *rx)
{
	uint32_t w = word_at(rx->bits, 3 * ERMES_CW_BITS);
	int slot;

	if (ermes_bch_decode(&w) < 0)
		return 0;
	slot = batch_slot(rx, INFO(w) & 15);
	if (slot < 0)
		return 0;
	return ermes_batch_length(slot);
}

void ermes_rx_bit(ermes_rx_t *rx, int bit)
{
	int d;

	rx->bit_count++;
	rx->shift = ((rx->shift << 1) | (bit & 1)) & ((1ull << SYNC_BITS) - 1);

	if (!rx->locked) {
		d = sync_distance(rx->shift);
		if (d > HUNT_ERRORS) {
			if (!rx->inverted_seen && rx->bit_count >= SYNC_BITS && sync_distance_inverted(rx->shift) <= HUNT_ERRORS)
				rx->inverted_seen = 1;
			return;
		}
		/* lock: the batch starts with the 60 bits just seen */
		rx->locked = 1;
		rx->lost = 0;
		flush_pending(rx);
		rx->open_md = 0;
		rx->batch_start = rx->bit_count - SYNC_BITS + 1;
		rx->sync_errors = d;
		rx->flywheel = 0;
		for (d = 0; d < SYNC_BITS; d++)
			rx->bits[d] = (rx->shift >> (SYNC_BITS - 1 - d)) & 1;
		rx->nbits = SYNC_BITS;
		rx->length = 0;
		return;
	}

	if (!rx->nbits)
		rx->batch_start = rx->bit_count;
	rx->bits[rx->nbits++] = bit & 1;
	if (rx->nbits == SYNC_BITS) {
		/* where the next batch was expected: its preamble and SW1 */
		d = sync_distance(rx->shift);
		rx->sync_errors = d;
		rx->flywheel = (d > TRACK_ERRORS);
	}
	if (!rx->length && rx->nbits == 5 * ERMES_CW_BITS) {
		rx->length = batch_length(rx);
		/* channel not known: up to the long batch, then see where the next sync is */
		if (!rx->length && !rx->channel)
			rx->length = -1;
		else if (!rx->length)
			rx->length = ERMES_BATCH_CW;
	}
	if (rx->length == -1 && rx->nbits == ERMES_BATCH_CW * ERMES_CW_BITS + SYNC_BITS) {
		if (sync_distance(rx->shift) <= TRACK_ERRORS) {
			/* the next batch starts here: a short batch, and its sync is in already */
			rx->length = ERMES_BATCH_CW;
			batch(rx, rx->length);
			if (!rx->locked)
				return;
			memmove(rx->bits, rx->bits + ERMES_BATCH_CW * ERMES_CW_BITS, SYNC_BITS);
			rx->nbits = SYNC_BITS;
			rx->batch_start = rx->bit_count - SYNC_BITS + 1;
			rx->sync_errors = sync_distance(rx->shift);
			rx->flywheel = 0;
			rx->length = 0;
			return;
		}
	}
	if (rx->length == -1 && rx->nbits == ERMES_BATCH_CW_LAST * ERMES_CW_BITS)
		rx->length = ERMES_BATCH_CW_LAST;
	if (rx->length > 0 && rx->nbits == rx->length * ERMES_CW_BITS) {
		batch(rx, rx->length);
		rx->nbits = 0;
		rx->length = 0;
	}
}

void ermes_rx_dibit(ermes_rx_t *rx, int dibit)
{
	ermes_rx_bit(rx, (dibit >> 1) & 1);
	ermes_rx_bit(rx, dibit & 1);
}

/* "add initial address 0x0C639 (with operator 2-1-2 ...)" (ed.2 Tables 12-14 p.21; ed.1 §6.5.1.2.2
 * p.18-19: the same fields, F 00 "add" for all items, F 10 "remove all additional data", and the
 * zone, country and operator part of the RIC added) */
static void remote_str(const ermes_rx_msg_t *m, char *buf, size_t size)
{
	int set = (m->ain == ERMES_AIN_REMOTE_HOME || m->ain == ERMES_AIN_REMOTE_AWAY), len, i;
	const char *f;

	switch (m->remote.f) {
	case ERMES_REMOTE_F_ADD:
		/* ed.2 Table 13 note 1: "replace" for the subsequence sets; ed.1 p.19: "add" for all */
		f = set ? "replace (ed.1: add)" : "add";
		break;
	case ERMES_REMOTE_F_REMOVE:
		f = "remove";
		break;
	case ERMES_REMOTE_F_DEFAULT:
		f = "restore the default values of the";
		break;
	case 3:
		f = "F 11 (reserved)";
		break;
	default:
		f = "F not received";
	}
	switch (m->ain) {
	case ERMES_AIN_REMOTE_IA:
		len = snprintf(buf, size, "%s initial address", f);
		if (m->remote.known && m->remote.f != ERMES_REMOTE_F_DEFAULT)
			len += snprintf(buf + len, size - len, " 0x%05X", m->remote.value);
		break;
	case ERMES_AIN_REMOTE_PA:
		len = snprintf(buf, size, "%s paging area", f);
		if (m->remote.known && m->remote.f != ERMES_REMOTE_F_DEFAULT)
			len += snprintf(buf + len, size - len, " %d", m->remote.value);
		break;
	case ERMES_AIN_REMOTE_OPID:
		len = snprintf(buf, size, "%s associated operator", f);
		if (m->remote.known && m->remote.f != ERMES_REMOTE_F_DEFAULT)
			len += snprintf(buf + len, size - len, " %s", ermes_opid_str(m->remote.opid));
		break;
	case ERMES_AIN_REMOTE_HOME:
	case ERMES_AIN_REMOTE_AWAY:
		len = snprintf(buf, size, "%s subsequence set %s", f,
			       m->ain == ERMES_AIN_REMOTE_HOME ? "in the home network" : "outside the home network");
		if (m->remote.known && m->remote.f != ERMES_REMOTE_F_DEFAULT) {
			len += snprintf(buf + len, size - len, ", SM ");
			for (i = ERMES_SM_BITS - 1; i >= 0 && len < (int)size - 1; i--)
				buf[len++] = '0' + ((m->remote.sm >> i) & 1);
			len += snprintf(buf + len, size - len, " (subsequences");
			for (i = ERMES_SM_BITS - 1; i >= 0; i--) {
				if ((m->remote.sm >> i) & 1)
					len += snprintf(buf + len, size - len, " %d", i);
			}
			len += snprintf(buf + len, size - len, "%s), %s %d", m->remote.sm ? "" : " none",
					m->ain == ERMES_AIN_REMOTE_HOME ? "HNL" : "ENL", m->remote.nl);
		}
		break;
	default:
		len = snprintf(buf, size, "%s, AIN %d (reserved, Table 12)", f, m->ain);
	}
	if (m->remote.known && m->remote.f != ERMES_REMOTE_F_DEFAULT
	 && (m->ain == ERMES_AIN_REMOTE_IA || m->ain == ERMES_AIN_REMOTE_PA))
		len += snprintf(buf + len, size - len, " (with operator %s: ignored by an ed.2 receiver, Table 14 note 1; part of the RIC in ed.1, p.19)",
				ermes_opid_str(m->remote.opid));
	if (m->remote.f == ERMES_REMOTE_F_DEFAULT)
		len += snprintf(buf + len, size - len, " (F 10; in ed.1: remove all additional data, -4 ed.1 p.19)");
	if (set && m->remote.f == ERMES_REMOTE_F_REMOVE)
		len += snprintf(buf + len, size - len, " (remove is meaningless for a subsequence set: ignored by the receiver, Table 13 note 2)");
	if (!m->remote.known && m->ain >= 0 && m->remote.f >= 0
	 && (m->ain == ERMES_AIN_REMOTE_IA || m->ain == ERMES_AIN_REMOTE_PA || m->ain == ERMES_AIN_REMOTE_OPID || set))
		snprintf(buf + len, size - len, " (its fields not received)");
}

const char *ermes_rx_msg_str(const ermes_rx_msg_t *m)
{
	static char buf[ERMES_RX_TEXT + 512];
	static const char *cat[] = { "tone", "numeric", "alpha", "transparent" };
	char who[64], extra[320] = "";
	int len, i;

	if (m->kind == ERMES_RX_GROUP)
		snprintf(who, sizeof(who), "common temporary address CTAP %d", m->local_address & 15);
	else
		snprintf(who, sizeof(who), "0x%06X", m->local_address);
	if (m->external) {
		len = strlen(who);
		snprintf(who + len, sizeof(who) - len, " (visitor of %s)", m->opid >= 0 ? ermes_opid_str(m->opid) : "?");
	}
	switch (m->kind) {
	case ERMES_RX_POINTER:
		snprintf(buf, sizeof(buf), "group call pointer to %s number %d: the text follows at CTAP %d", who, m->number, m->ain);
		break;
	case ERMES_RX_LAST_NUMBER:
		snprintf(buf, sizeof(buf), "latest message number of %s: %d", who, m->number);
		break;
	case ERMES_RX_REMOTE:
		remote_str(m, extra, sizeof(extra));
		snprintf(buf, sizeof(buf), "remote programming of %s number %d: %s", who, m->number, extra);
		break;
	case ERMES_RX_OTHER:
		snprintf(buf, sizeof(buf), "message to %s number %d, additional information AIT %d AIN %d", who, m->number, m->ait, m->ain);
		break;
	default:
		if (m->kind == ERMES_RX_SUBMESSAGE)
			snprintf(extra, sizeof(extra), ", submessage AIT %d, %d bits still to come", m->ait, m->link_counter);
		if (m->kind == ERMES_RX_LONG)
			snprintf(extra, sizeof(extra), ", long message of %d submessage%s, %d bits", m->parts,
				 (m->parts == 1) ? "" : "s", m->long_bits);
		if (m->kind == ERMES_RX_GROUP) {
			len = strlen(extra);
			len += snprintf(extra + len, sizeof(extra) - len, ", group of %d:", m->members);
			for (i = 0; i < m->members && len < (int)sizeof(extra) - 24; i++)
				len += snprintf(extra + len, sizeof(extra) - len, " 0x%06X/%d", m->member[i], m->member_number[i]);
		}
		if (m->character_set >= 0) {
			len = strlen(extra);
			snprintf(extra + len, sizeof(extra) - len, ", character set %d", m->character_set);
		}
		if (m->category == ERMES_CAT_TRANSPARENT && m->kind != ERMES_RX_LONG) {
			len = strlen(extra);
			snprintf(extra + len, sizeof(extra) - len, ", %d data bits", m->data_bits);
		}
		if (m->kind == ERMES_RX_LONG && m->edition == 1) {
			len = strlen(extra);
			snprintf(extra + len, sizeof(extra) - len, ", edition 1 form (AIT 001 in all)");
		}
		snprintf(buf, sizeof(buf), "message to %s number %d, %s%s%s%s, %s, alert %d%s", who, m->number,
			 cat[m->category & 3], m->text[0] ? " \"" : "", m->text, m->text[0] ? "\"" : "",
			 m->urgent ? "urgent" : "not urgent", m->alert, extra);
	}
	len = strlen(buf);
	/* status: complete, damaged (characters '?'), incomplete (a part missing <..>, no EOM) */
	if (m->kind == ERMES_RX_MESSAGE || m->kind == ERMES_RX_GROUP || m->kind == ERMES_RX_SUBMESSAGE
	 || m->kind == ERMES_RX_LONG) {
		if (m->long_why)
			len += snprintf(buf + len, sizeof(buf) - len, "; INCOMPLETE (%s)", m->long_why);
		else if (m->missing_part || m->no_eom)
			len += snprintf(buf + len, sizeof(buf) - len, "; INCOMPLETE (%s)",
					m->missing_part ? "the rest not received" : "no end of message");
		else if (m->chars_bad)
			len += snprintf(buf + len, sizeof(buf) - len, "; DAMAGED (%d of %d characters bad)", m->chars_bad, m->chars);
		else
			len += snprintf(buf + len, sizeof(buf) - len, "; complete");
		if (m->chars_corrected)
			len += snprintf(buf + len, sizeof(buf) - len, ", %d of %d characters corrected", m->chars_corrected, m->chars);
		if (m->bad_fill)
			len += snprintf(buf + len, sizeof(buf) - len, "; WARNING after the end of message not the fill: \"%s\"", m->after_eom);
	}
	if (m->batches > 1)
		len += snprintf(buf + len, sizeof(buf) - len, "; %d words over %d batches", m->words, m->batches);
	if (m->repeat)
		len += snprintf(buf + len, sizeof(buf) - len, "; REPEAT of number %d%s", m->number, m->repeat == 2 ? " with another text" : "");
	if (m->missing_from)
		len += snprintf(buf + len, sizeof(buf) - len, "; numbers %d..%d missing", m->missing_from, m->missing_to);
	if (m->corrected || m->bad)
		snprintf(buf + len, sizeof(buf) - len, " [%d bits corrected, %d codewords in error]", m->corrected, m->bad);
	return buf;
}
