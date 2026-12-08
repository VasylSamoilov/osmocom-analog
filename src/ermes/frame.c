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

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <strings.h>
#include <ctype.h>
#include "frame.h"

#define MAX_MSG_WORDS	(ERMES_BATCH_CW_LAST)
#define FLAG_BITS	1	/* ETI, BAI, RSVD, EB, AII, UMI */
#define ERMES_MAX_TEXT_STR	1200

/* Append a field MSB first: the fields of a word are given in the order of the figure */
static void field(uint64_t *word, uint32_t value, int bits)
{
	*word = (*word << bits) | (value & ((1u << bits) - 1));
}

/* Fig.7 p.17: zone, hour, date, RSVD */
uint32_t ermes_ssif_zone_hour_date(int zone, int hour, int date)
{
	uint64_t w = 0;

	field(&w, zone, ERMES_ZONE_BITS);
	field(&w, hour, ERMES_HOUR_BITS);
	field(&w, date, ERMES_DATE_BITS);
	field(&w, 0, FLAG_BITS);
	return w;
}

/* Fig.8 p.17: day of week (1 = Monday), month (1 = January), year (0 = 1990) */
uint32_t ermes_ssif_day_month_year(int weekday, int month, int year)
{
	uint64_t w = 0;

	field(&w, weekday, ERMES_WEEKDAY_BITS);
	field(&w, month, ERMES_MONTH_BITS);
	field(&w, year - ERMES_YEAR_BASE, ERMES_YEAR_BITS);
	return w;
}

/* Fig.9 p.17: MVR1, SVR1 */
uint32_t ermes_ssif_version(int mvr1, int svr1)
{
	uint64_t w = 0;

	field(&w, mvr1, ERMES_VERSION_BITS);
	field(&w, svr1, ERMES_VERSION_BITS);
	return w;
}

/* Fig.5 p.15, first word: country, operator, PA, ETI, BAI */
uint32_t ermes_si_word1(const ermes_network_t *net, int eti)
{
	uint64_t w = 0;

	field(&w, net->country, ERMES_COUNTRY_BITS);
	field(&w, net->operator, ERMES_OPERATOR_BITS);
	field(&w, net->pa, ERMES_PA_BITS);
	field(&w, eti, FLAG_BITS);
	field(&w, net->bai, FLAG_BITS);
	return w;
}

/* Fig.5 p.15, second word: FSI, cycle, SSN, batch */
uint32_t ermes_si_word2(const ermes_network_t *net, const ermes_batch_time_t *t)
{
	uint64_t w = 0;

	field(&w, net->fsi, ERMES_FSI_BITS);
	field(&w, t->cycle, ERMES_CYCLE_BITS);
	field(&w, t->ssn, ERMES_SSN_BITS);
	field(&w, t->batch, ERMES_BATCH_BITS);
	return w;
}

/* Fig.6 p.16: SSIT, SSIF */
uint32_t ermes_ssi_word(const ermes_ssi_t *ssi)
{
	uint64_t w = 0;

	field(&w, ssi->ssit, ERMES_SSIT_BITS);
	field(&w, ssi->ssif, ERMES_SSIF_BITS);
	return w;
}

/* The character sets of ETS 300 133-2 Annex B with their indicator (-4 Table 15 AIN 0010 p.22) */
static const struct {
	const struct pager_charset	*cs;
	int				csi;
} charset_indicators[] = {
	{ &pager_charset_ermes_generic_generic_standard, 0 },	/* Table B.3 p.47 */
	{ &pager_charset_ermes_generic_generic_cyrillic, 5 },	/* Table B.13 p.62, 00101 */
};

int ermes_charset_indicator(const struct pager_charset *cs)
{
	size_t i;

	if (!cs)
		return 0;
	for (i = 0; i < sizeof(charset_indicators) / sizeof(charset_indicators[0]); i++) {
		if (charset_indicators[i].cs == cs)
			return charset_indicators[i].csi;
	}
	return -1;
}

const struct pager_charset *ermes_charset_by_indicator(int csi)
{
	size_t i;

	for (i = 0; i < sizeof(charset_indicators) / sizeof(charset_indicators[0]); i++) {
		if (charset_indicators[i].csi == csi)
			return charset_indicators[i].cs;
	}
	return NULL;
}

/* The character set indicator a page sends: an alphanumeric page in an additional set (not 00000,
 * the basic set every alphanumeric receiver has, -2 B.2 p.46); 0 = none sent */
static int page_csi(const ermes_page_t *page)
{
	int csi;

	if (page->category != ERMES_CAT_ALPHA || page->group_pointer || page->last_number || page->ia_only)
		return 0;
	csi = ermes_charset_indicator(page->charset);
	return (csi > 0) ? csi : 0;
}

/* Fig.10 p.18: local address | message number, external bit, AII, VIF; Fig.11 p.19 VIF with
 * AII = 0: RSVD, paging category, UMI, alert. 36 bits = two information words; the first is
 * the 18 MSBs of the local address = the initial address. */
void ermes_header_words(const ermes_page_t *page, uint32_t info[2])
{
	uint64_t h = 0;

	field(&h, page->local_address, ERMES_LA_BITS);
	field(&h, page->number, ERMES_MSG_NUMBER_BITS);
	field(&h, page->external, FLAG_BITS);	/* external bit: 0 home receiver, 1 visiting (Table 8) */
	if (page->group_pointer) {
		/* §10.3 Fig.20 second stage, §5.5.1.2 Table 10/16: AII 1, AIT 111, AIN = CTAP */
		field(&h, 1, FLAG_BITS);
		field(&h, ERMES_AIT_CTAP, ERMES_AIT_BITS);
		field(&h, page->group_pointer - 1, ERMES_AIN_BITS);
	} else if (page->last_number) {
		/* §5.5.1.2.3 Table 15: AII 1, AIT 100, AIN 0001, the AIF has zero length */
		field(&h, 1, FLAG_BITS);
		field(&h, ERMES_AIT_MISC, ERMES_AIT_BITS);
		field(&h, ERMES_AIN_LAST_NUMBER, ERMES_AIN_BITS);
	} else if (page->remote.ain) {
		/* §5.5.1.2.2 Table 12 p.21: AII 1, AIT 010, AIN = the item */
		field(&h, 1, FLAG_BITS);
		field(&h, ERMES_AIT_REMOTE, ERMES_AIT_BITS);
		field(&h, page->remote.ain, ERMES_AIN_BITS);
	} else if (page->sub_bits) {
		/* §10.4 p.33, §5.5.1.2.1 Table 10/11 p.20: a submessage of a long message, AII 1, AIT
		 * 000/001 (first/other) or with an additional character set 110/101; AIN = UMI and
		 * the alert type, the same for all submessages. Edition 1: AIT 001 in all, the same
		 * AIN and AIF (-4 ed.1 §6.5.1.2.1 p.18, §11.4 p.30-31) */
		field(&h, 1, FLAG_BITS);
		if (page_csi(page))
			field(&h, page->sub_from ? ERMES_AIT_LONG_CS_OTHER : ERMES_AIT_LONG_CS_FIRST, ERMES_AIT_BITS);
		else
			field(&h, (page->sub_from || !page->ed2) ? ERMES_AIT_LONG_OTHER : ERMES_AIT_LONG_FIRST, ERMES_AIT_BITS);
		field(&h, (page->urgent << ERMES_ALERT_BITS) | page->alert, ERMES_AIN_BITS);
	} else if (page_csi(page)) {
		/* §5.5.1.2.3 Table 15 p.22: AII 1, AIT 100, AIN 0010, the character set for the
		 * message; category, UMI and alert go in the AIF (Fig.13) */
		field(&h, 1, FLAG_BITS);
		field(&h, ERMES_AIT_MISC, ERMES_AIT_BITS);
		field(&h, ERMES_AIN_CHARSET, ERMES_AIN_BITS);
	} else {
		field(&h, 0, FLAG_BITS);	/* AII: no additional information */
		field(&h, 0, FLAG_BITS);	/* RSVD */
		field(&h, page->category, ERMES_CATEGORY_BITS);
		field(&h, page->urgent, FLAG_BITS);
		field(&h, page->alert, ERMES_ALERT_BITS);
	}

	info[0] = (h >> ERMES_INFO_BITS) & ((1u << ERMES_INFO_BITS) - 1);
	info[1] = h & ((1u << ERMES_INFO_BITS) - 1);
}

int ermes_aif_words(const ermes_page_t *page, uint32_t info[3])
{
	uint64_t w = 0;
	int bits = 0, csi = page_csi(page), n, i;

	if (page->external) {
		field(&w, page->opid, ERMES_OPID_BITS);
		bits += ERMES_OPID_BITS;
	}
	if (page->remote.ain) {
		/* Table 13/14 p.21 (ed.1 p.19, the same fields): F 2, then zone, country, operator 13
		 * and the initial address 18 or the paging area 6, or SM 5 and HNL/ENL 3 */
		field(&w, page->remote.f, ERMES_REMOTE_F_BITS);
		bits += ERMES_REMOTE_F_BITS;
		switch (page->remote.ain) {
		case ERMES_AIN_REMOTE_IA:
		case ERMES_AIN_REMOTE_PA:
		case ERMES_AIN_REMOTE_OPID:
			field(&w, page->remote.opid, ERMES_OPID_BITS);
			bits += ERMES_OPID_BITS;
			if (page->remote.ain == ERMES_AIN_REMOTE_IA) {
				field(&w, page->remote.value, ERMES_IA_BITS);
				bits += ERMES_IA_BITS;
			} else if (page->remote.ain == ERMES_AIN_REMOTE_PA) {
				field(&w, page->remote.value, ERMES_PA_BITS);
				bits += ERMES_PA_BITS;
			}
			break;
		default:
			field(&w, page->remote.sm, ERMES_SM_BITS);
			field(&w, page->remote.nl, ERMES_NL_BITS);
			bits += ERMES_SM_BITS + ERMES_NL_BITS;
		}
	} else if (page->sub_bits) {
		/* §5.5.1.2.1 p.20: paging category 2, the link counter 16 = the bits of the message
		 * still to be sent, this submessage's included (§10.4 p.33-34); with an additional
		 * character set 5 bits for it and 2 reserved */
		field(&w, page->category, ERMES_CATEGORY_BITS);
		field(&w, page->sub_total - page->sub_from, ERMES_LINK_COUNTER_BITS);
		bits += ERMES_CATEGORY_BITS + ERMES_LINK_COUNTER_BITS;
		if (csi) {
			field(&w, csi, ERMES_CSI_BITS);
			field(&w, 0, 2);
			bits += ERMES_CSI_BITS + 2;
		}
	} else if (csi) {
		/* Fig.13 p.22: UMI 1, ALERT 3, character set indicator 5, paging category 2 */
		field(&w, page->urgent, FLAG_BITS);
		field(&w, page->alert, ERMES_ALERT_BITS);
		field(&w, csi, ERMES_CSI_BITS);
		field(&w, page->category, ERMES_CATEGORY_BITS);
		bits += ERMES_AIF_CHARSET_BITS;
	}
	/* "Trailing binary zeros shall be added to the OPID or AIF in order to complete a codeword"
	 * (§5.5.2 p.22) */
	n = (bits + ERMES_INFO_BITS - 1) / ERMES_INFO_BITS;	/* at most 13 + 2 + 31 = 46 bits: 3 */
	w <<= n * ERMES_INFO_BITS - bits;
	for (i = 0; i < n; i++)
		info[i] = (w >> ((n - 1 - i) * ERMES_INFO_BITS)) & ((1u << ERMES_INFO_BITS) - 1);
	return n;
}

/* Numeric paging: one fixed set of 16 characters, 4 bits each, code = position
 * (ETS 300 133-2 Annex B.1 Table B.1); a message type, not a codepage */
static const char numeric_chars[ERMES_NUMERIC_CODES + 1] = "0123456789/ U-.%";
#define NUMERIC_SPACE	0xB	/* fill (§5.5.4 p.23) */

int ermes_numeric_code(char c)
{
	const char *p;

	if (c == 'u')
		c = 'U';
	p = (c) ? strchr(numeric_chars, c) : NULL;
	return p ? (int)(p - numeric_chars) : -1;
}

char ermes_numeric_char(int code)
{
	return (code >= 0 && code < ERMES_NUMERIC_CODES) ? numeric_chars[code] : '?';
}

/* The codepage of an alphanumeric page: the page's, default Table B.3 */
static const struct pager_charset *page_charset(const ermes_page_t *page)
{
	return page->charset ? page->charset : &pager_charset_ermes_generic_generic_standard;
}

/* Bit writer into 18-bit information words, MSB first (§5.5.4 p.22) */
struct bitwriter {
	uint32_t	*words;
	int		max_words;
	int		nbits;
};

static int put_bits(struct bitwriter *w, uint32_t value, int len)
{
	int i;

	for (i = len - 1; i >= 0; i--) {
		int word = w->nbits / ERMES_INFO_BITS;
		int pos = ERMES_INFO_BITS - 1 - (w->nbits % ERMES_INFO_BITS);

		if (word >= w->max_words)
			return -1;
		if (pos == ERMES_INFO_BITS - 1)
			w->words[word] = 0;
		if ((value >> i) & 1)
			w->words[word] |= 1u << pos;
		w->nbits++;
	}
	return 0;
}

/* Fill the rest of the last word with a character repeated, partial characters MSB first */
static int fill_word(struct bitwriter *w, uint32_t pattern, int len)
{
	while (w->nbits % ERMES_INFO_BITS) {
		int left = ERMES_INFO_BITS - (w->nbits % ERMES_INFO_BITS);

		if (left >= len) {
			if (put_bits(w, pattern, len) < 0)
				return -1;
		} else {
			if (put_bits(w, pattern >> (len - left), left) < 0)
				return -1;
		}
	}
	return 0;
}

/* The character codes of a numeric or alphanumeric text and their width; -1 if a character has no
 * code */
static int text_codes_encode(const ermes_page_t *page, uint8_t *codes, int size, int *width);

/* The scheduler sizes a message many times per batch (each candidate, each group call's load,
 * each room check), the batch builder codes it at each batch: a text's character codes once, not
 * at every call (the codepage's encoder walks its tables for each character: a 500 character
 * text took ms, a group call's start up to 7 ms with a full queue). The texts coded, by their
 * category, codepage and text (the content, not the pointer); one per slot of its hash. */
#define TEXT_CACHE	512	/* a power of 2 */
static struct text_cache {
	char			*text;		/* a copy; NULL = unused */
	enum ermes_category	category;
	const struct pager_charset *charset;
	int			size;		/* the codes array's size it was coded for */
	int			n, width;	/* text_codes_encode()'s result */
	uint8_t			*codes;		/* n of them */
} text_cache[TEXT_CACHE];

/* FNV-1a */
static uint32_t hash_bytes(uint32_t h, const void *data, size_t len)
{
	const uint8_t *p = data;

	while (len--)
		h = (h ^ *p++) * 16777619u;
	return h;
}

/* an entry may be in its hash's slot or the next CACHE_WAYS - 1 (two texts of one slot do not
 * push each other out); a new one replaces them in turn */
#define CACHE_WAYS	4
static int cache_victim(void)
{
	static unsigned turn;

	return turn++ % CACHE_WAYS;
}

static int text_codes(const ermes_page_t *page, uint8_t *codes, int size, int *width)
{
	const char *text = page->text ? page->text : "";
	const struct pager_charset *cs = page_charset(page);
	struct text_cache *c;
	uint32_t h;
	int i, n;

	if (page->category == ERMES_CAT_TONE)
		return -1;
	h = hash_bytes(2166136261u, text, strlen(text));
	h = hash_bytes(h, &cs, sizeof(cs));
	for (i = 0; i < CACHE_WAYS; i++) {
		c = &text_cache[(h + i) & (TEXT_CACHE - 1)];
		if (c->text && c->category == page->category && c->charset == cs && c->size == size
		 && !strcmp(c->text, text)) {
			*width = c->width;
			if (c->n > 0)
				memcpy(codes, c->codes, c->n);
			return c->n;
		}
	}
	n = text_codes_encode(page, codes, size, width);
	c = &text_cache[(h + cache_victim()) & (TEXT_CACHE - 1)];
	free(c->text);
	free(c->codes);
	c->text = strdup(text);
	c->codes = (n > 0) ? malloc(n) : NULL;
	if (!c->text || (n > 0 && !c->codes)) {
		free(c->text);
		free(c->codes);
		c->text = NULL;
		c->codes = NULL;
		return n;
	}
	if (n > 0)
		memcpy(c->codes, codes, n);
	c->category = page->category;
	c->charset = cs;
	c->size = size;
	c->n = n;
	c->width = *width;
	return n;
}

static int text_codes_encode(const ermes_page_t *page, uint8_t *codes, int size, int *width)
{
	const char *text = page->text ? page->text : "";
	int n, i, code;

	switch (page->category) {
	case ERMES_CAT_NUMERIC:
		/* Table B.1 */
		*width = ERMES_NUMERIC_BITS;
		for (n = 0; text[n]; n++) {
			code = ermes_numeric_code(text[n]);
			if (code < 0 || n == size)
				return -1;
			codes[n] = code;
		}
		return n;
	case ERMES_CAT_ALPHA:
		/* the codepage; DC1 is the end of message, only after the text (-2 Table B.3 note 1) */
		*width = ERMES_ALPHA_BITS;
		n = pager_charset_encode_text(page_charset(page), text, strlen(text), codes, size, NULL);
		for (i = 0; i < n; i++) {
			if (codes[i] == ERMES_EOM)
				return -1;
		}
		return n;
	case ERMES_CAT_TRANSPARENT:
		/* an arbitrary bit stream (-2 §4.2.4 p.13), one code per bit: given as bits "0110..." or
		 * as hex "0x6A..." (4 bits a digit, MSB first); spaces are ignored */
		*width = 1;
		n = 0;
		if (text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
			for (text += 2; *text; text++) {
				if (*text == ' ')
					continue;
				if (!isxdigit((unsigned char)*text) || n + 4 > size)
					return -1;
				code = isdigit((unsigned char)*text) ? *text - '0' : (tolower((unsigned char)*text) - 'a' + 10);
				for (i = 3; i >= 0; i--)
					codes[n++] = (code >> i) & 1;
			}
			return n;
		}
		for (; *text; text++) {
			if (*text == ' ')
				continue;
			if ((*text != '0' && *text != '1') || n == size)
				return -1;
			codes[n++] = *text - '0';
		}
		return n;
	default:
		return -1;
	}
}

#define MAX_CODES	(ERMES_MAX_MSG_WORDS * ERMES_INFO_BITS)	/* transparent: one per bit */

int ermes_message_bits(const ermes_page_t *page)
{
	uint8_t codes[MAX_CODES];
	int width, n = text_codes(page, codes, sizeof(codes), &width);

	return (n < 0) ? -1 : n * width;
}

int ermes_data_words(const ermes_page_t *page, uint32_t *info, int max_words)
{
	struct bitwriter w = { info, max_words, 0 };
	uint8_t codes[MAX_CODES];
	int n, i, width, from = 0, to;

	/* the group call pointer has no additional information field (Table 16: zero length) */
	if (page->group_pointer || page->last_number || page->category == ERMES_CAT_TONE)
		return 0;
	n = text_codes(page, codes, sizeof(codes), &width);
	if (n < 0)
		return -1;
	to = n * width;
	/* a submessage of a long message (§10.4 p.33): its part of the message's bits */
	if (page->sub_bits) {
		from = page->sub_from;
		to = from + page->sub_bits;
		if (from < 0 || to > n * width)
			return -1;
	}
	for (i = from; i < to; i++) {
		if (put_bits(&w, (codes[i / width] >> (width - 1 - i % width)) & 1, 1) < 0)
			return -1;
	}
	if (page->category == ERMES_CAT_NUMERIC) {
		/* no terminator; space and partial spaces fill the codeword (§5.5.4 p.23); in the first
		 * and intermediate submessages of a long message no filler: they end on a codeword */
		if (page->sub_bits && to < n * width)
			return (w.nbits % ERMES_INFO_BITS) ? -1 : w.nbits / ERMES_INFO_BITS;
		if (fill_word(&w, NUMERIC_SPACE, ERMES_NUMERIC_BITS) < 0)
			return -1;
		return w.nbits / ERMES_INFO_BITS;
	}
	if (page->category == ERMES_CAT_TRANSPARENT) {
		/* "a single bit set to one shall be appended", then binary zeros fill the codeword
		 * (§5.5.4 p.23 Fig.14; the same in ed.1 §6.5.3 p.20). Not sent as a long message
		 * (new_msg): where the 1 goes in a first or intermediate submessage is not said */
		if (put_bits(&w, 1, 1) < 0)
			return -1;
		if (fill_word(&w, 0, 1) < 0)
			return -1;
		return w.nbits / ERMES_INFO_BITS;
	}
	/* alphanumeric: EOM, then EOM and partial EOM fill the codeword (§5.5.4 p.23); every
	 * submessage is terminated so (§10.4 p.33) */
	if (put_bits(&w, ERMES_EOM, ERMES_ALPHA_BITS) < 0)
		return -1;
	if (fill_word(&w, ERMES_EOM, ERMES_ALPHA_BITS) < 0)
		return -1;
	return w.nbits / ERMES_INFO_BITS;
}

static void put_word(uint8_t *bits, int *n, uint32_t cw)
{
	int i;

	for (i = ERMES_CW_BITS - 1; i >= 0; i--)
		bits[(*n)++] = (cw >> i) & 1;
}

/* the order of the messages in a batch: ascending local address (below), a page with last=1 after
 * all others */
static int goes_after(const ermes_page_t *a, const ermes_page_t *b)
{
	if (a->last != b->last)
		return a->last > b->last;
	return a->local_address > b->local_address;
}

/* Initial address of a page */
static uint32_t page_ia(const ermes_page_t *page)
{
	return ermes_initial_address(page->local_address);
}

/* A whole message as codewords: header, OPID and AIF (if any), data, closing delimiter. Returns
 * the number of codewords, -1 on a character that can't be coded. */
static int message_words(const ermes_page_t *page, uint32_t *whole)
{
	uint32_t hdr[2], aif[3], data[ERMES_MAX_MSG_WORDS];
	int nd, na, j, nwhole = 0;

	nd = ermes_data_words(page, data, ERMES_MAX_MSG_WORDS);
	if (nd < 0)
		return -1;
	ermes_header_words(page, hdr);
	whole[nwhole++] = ermes_bch_encode(hdr[0]);
	whole[nwhole++] = ermes_bch_encode(hdr[1]);
	/* EB = 1: the home operator's identity first, 13 bits; the AIF (if any) right after it;
	 * trailing zeros to a codeword (§5.5.2 p.22); then the data */
	na = ermes_aif_words(page, aif);
	for (j = 0; j < na; j++)
		whole[nwhole++] = ermes_bch_encode(aif[j]);
	for (j = 0; j < nd; j++)
		whole[nwhole++] = ermes_bch_encode(data[j]);
	whole[nwhole++] = ERMES_MD;
	return nwhole;
}

/* The sizes asked: the scheduler asks the same pages' sizes at every batch (group loads, room
 * checks, due long messages). The key is the page as it is (all its bytes, the text pointer
 * apart) and its text's content: the same bytes, the same size; one per slot of its hash. */
#define SIZE_CACHE	512	/* a power of 2 */
static struct size_cache {
	ermes_page_t	key;		/* text = NULL */
	char		*text;		/* a copy; NULL = unused */
	int		words;
} size_cache[SIZE_CACHE];

int ermes_message_words(const ermes_page_t *page)
{
	uint32_t whole[ERMES_MAX_MSG_WORDS + 6];
	const char *text = page->text ? page->text : "";
	struct size_cache *c;
	ermes_page_t key;
	uint32_t h;
	int i, words;

	memcpy(&key, page, sizeof(key));
	key.text = NULL;
	h = hash_bytes(hash_bytes(2166136261u, text, strlen(text)), &key, sizeof(key));
	for (i = 0; i < CACHE_WAYS; i++) {
		c = &size_cache[(h + i) & (SIZE_CACHE - 1)];
		if (c->text && !memcmp(&c->key, &key, sizeof(key)) && !strcmp(c->text, text))
			return c->words;
	}
	words = message_words(page, whole);
	c = &size_cache[(h + cache_victim()) & (SIZE_CACHE - 1)];
	free(c->text);
	c->text = strdup(text);
	if (!c->text)
		return words;
	memcpy(&c->key, &key, sizeof(key));
	c->words = words;
	return words;
}

ermes_batch_layout_t *ermes_frame_layout = NULL;
int ermes_eti_always = 0;

int ermes_build_batch(const ermes_network_t *net, const ermes_batch_time_t *t, const ermes_ssi_t *ssi,
		      const ermes_page_t *pages, int num_pages, ermes_carry_t *carry, uint8_t *bits)
{
	return ermes_build_batch_fill(net, t, ssi, pages, num_pages, NULL, 0, NULL, carry, bits);
}

static int build(const ermes_network_t *net, const ermes_batch_time_t *t, const ermes_ssi_t *ssi,
		 const ermes_page_t *real, int num_pages, int pack, int ngroup, const ermes_page_t *fill,
		 int num_fill, int *fill_taken, int *status, ermes_carry_t *carry, uint8_t *bits);

int ermes_build_batch_fill(const ermes_network_t *net, const ermes_batch_time_t *t, const ermes_ssi_t *ssi,
			   const ermes_page_t *real, int num_pages, const ermes_page_t *fill, int num_fill,
			   int *fill_taken, ermes_carry_t *carry, uint8_t *bits)
{
	return build(net, t, ssi, real, num_pages, 0, 0, fill, num_fill, fill_taken, NULL, carry, bits);
}

int ermes_build_batch_pack(const ermes_network_t *net, const ermes_batch_time_t *t, const ermes_ssi_t *ssi,
			   const ermes_page_t *real, int num_pages, int ngroup, const ermes_page_t *fill,
			   int num_fill, int *fill_taken, int *status, ermes_carry_t *carry, uint8_t *bits)
{
	return build(net, t, ssi, real, num_pages, 1, ngroup, fill, num_fill, fill_taken, status, carry, bits);
}

/* (pack) the receivers held in this batch: a page to one of them is not looked at */
static int held_find(const ermes_page_t *held, int nheld, const ermes_page_t *p)
{
	int i;

	for (i = 0; i < nheld; i++) {
		if (held[i].local_address == p->local_address && held[i].external == p->external
		 && (!p->external || held[i].opid == p->opid))
			return 1;
	}
	return 0;
}

static int build(const ermes_network_t *net, const ermes_batch_time_t *t, const ermes_ssi_t *ssi,
		 const ermes_page_t *real, int num_pages, int pack, int ngroup, const ermes_page_t *fill,
		 int num_fill, int *fill_taken, int *status, ermes_carry_t *carry, uint8_t *bits)
{
	ermes_page_t held[ERMES_MAX_IA];	/* (pack) receivers held: their later pages wait */
	int nheld = 0;
	uint32_t msg[MAX_MSG_WORDS];	/* message partition codewords before interleaving */
	uint32_t whole[ERMES_MAX_MSG_WORDS + 6];	/* header 2, OPID and AIF 3, data, delimiter 1 */
	ermes_page_t pages[ERMES_MAX_IA];	/* the real pages, then the fillers */
	int order[ERMES_MAX_IA];	/* the pages with an initial address in this batch */
	uint32_t stage[MAX_MSG_WORDS];	/* the messages of this batch, in the order they were taken */
	struct {
		int page, off, len;
	} placed[ERMES_MAX_IA];		/* each one's page and words in stage[] */
	int nstage = 0, nplaced = 0, runs_on = -1, given = num_pages;
	int i, j, k, n = 0, nmsg, sent, nia, ia, cap, num_cb, nwhole, room, carried = 0, pad;

	if (t->slot < 0 || t->slot >= ERMES_BATCHES || t->batch < 0 || t->batch >= ERMES_BATCHES)
		return -1;
	if (num_pages > ERMES_MAX_IA)
		num_pages = ERMES_MAX_IA;
	if (num_fill > ERMES_MAX_IA - num_pages)
		num_fill = ERMES_MAX_IA - num_pages;
	if (num_fill < 0 || !fill_taken)
		num_fill = 0;
	if (num_pages)
		memcpy(pages, real, num_pages * sizeof(pages[0]));
	if (!pack || ngroup > num_pages)
		ngroup = pack ? num_pages : 0;
	if (status) {
		for (i = 0; i < given && i < ERMES_MAX_IA; i++)
			status[i] = ERMES_PACK_NONE;
	}
	for (i = 0; i < num_fill; i++) {
		pages[num_pages + i] = fill[i];
		fill_taken[i] = 0;
	}

	nmsg = 0;
	sent = 0;
	nia = 0;
	if (carry && carry->count) {
		/* the rest of a message of the batch before comes first (§10.5): as much as fits
		 * with no initial address; if it does not all fit, the batch carries only it */
		cap = ermes_max_codeblocks(t->slot, 0) * ERMES_CODEBLOCK_CW;
		nmsg = (carry->count < cap) ? carry->count : cap;
		carried = 1;
		memcpy(msg, carry->cw, nmsg * sizeof(uint32_t));
		memmove(carry->cw, carry->cw + nmsg, (carry->count - nmsg) * sizeof(uint32_t));
		carry->count -= nmsg;
		if (carry->count)
			num_pages = 0;
		/* its closing delimiter is the leading one of the next message (one delimiter separates
		 * messages, §5.5.5 p.23) */
	} else
		msg[nmsg++] = ERMES_MD;
	if (ermes_frame_layout) {
		ermes_frame_layout->rest_cw = carried ? nmsg : 0;
		ermes_frame_layout->rest_ends = carried && !carry->count;
	}

	/* the pages of this batch type: per message header + data + closing delimiter (§5.5.5); a
	 * message that does not fit whole is started and runs on through the carry, as the last one.
	 * A message to a common temporary address (stage 3 of a group call, §10.3) has no initial
	 * address: its receivers were addressed in their own batches and search for it (-5 §7.8
	 * Fig.16: "PAD ... APT ... GROUP MESSAGE"); it may go in any batch. So has a group call's
	 * stage 2 (no_ia), and stage 1 is an initial address without message (ia_only), or with the
	 * pointer (--group-fig16). The pages are taken in the order given (priority, then arrival);
	 * the order on the air is set below. */
	for (i = 0; i < num_pages; i++) {
		ia = !pages[i].no_ia && !ermes_is_cta(pages[i].local_address);
		if (ia && ermes_address_batch(pages[i].local_address) != t->batch)
			return -1;
		if (ia && nia == ERMES_MAX_IA)
			break;
		/* (pack) a receiver held: its later pages wait (their numbers follow) */
		if (pack && i >= ngroup && held_find(held, nheld, &pages[i])) {
			status[i] = ERMES_PACK_HELD;
			continue;
		}
		/* stage 1 of a group call: the initial address alone; the receiver searches the
		 * subsequent batches (§10.3) */
		if (pages[i].ia_only) {
			if (nmsg > ermes_max_codeblocks(t->slot, nia + 1) * ERMES_CODEBLOCK_CW) {
				if (!pack)
					break;
				/* the group entries a prefix, as before; another page steps aside */
				if (i < ngroup) {
					i = ngroup - 1;
					continue;
				}
				status[i] = ERMES_PACK_ASIDE;
				held[nheld++] = pages[i];
				continue;
			}
			order[nia++] = i;
			sent++;
			if (status)
				status[i] = ERMES_PACK_TAKEN;
			continue;
		}
		nwhole = message_words(&pages[i], whole);
		if (nwhole < 0)
			return -1;
		/* one more initial address takes room from the message partition */
		cap = ermes_max_codeblocks(t->slot, nia + ia) * ERMES_CODEBLOCK_CW;
		room = cap - nmsg;
		if (nwhole <= room) {
			memcpy(stage + nstage, whole, nwhole * sizeof(uint32_t));
			placed[nplaced].page = i;
			placed[nplaced].off = nstage;
			placed[nplaced++].len = nwhole;
			nstage += nwhole;
			nmsg += nwhole;
			if (ia)
				order[nia++] = i;
			sent++;
			if (status)
				status[i] = ERMES_PACK_TAKEN;
			/* (pack) nothing more to its receiver after last=1 (its number would go on the
			 * air after a higher one) or an exclusive one */
			if (pack && i >= ngroup && (pages[i].last || pages[i].exclusive))
				held[nheld++] = pages[i];
			continue;
		}
		/* runs on: the header and at least one data word here, the rest in the next batches. It
		 * is the last message of the batch, so (in ascending order, below) only when no message
		 * of a higher local address is placed; otherwise it waits for a later batch. A page
		 * marked whole never runs on, one with rest_max only with a rest that short: it waits */
		for (j = 0, k = 1; j < nplaced; j++) {
			if (goes_after(&pages[placed[j].page], &pages[i]))
				k = 0;
		}
		if (carry && room >= 3 && k && !pages[i].whole && (!pages[i].rest_max || nwhole - room <= pages[i].rest_max)) {
			memcpy(stage + nstage, whole, room * sizeof(uint32_t));
			placed[nplaced].page = i;
			placed[nplaced].off = nstage;
			placed[nplaced++].len = room;
			nstage += room;
			nmsg += room;
			memcpy(carry->cw, whole + room, (nwhole - room) * sizeof(uint32_t));
			carry->count = nwhole - room;
			carry->local_address = pages[i].local_address;
			carry->external = pages[i].external;
			if (ia)
				order[nia++] = i;
			sent++;
			runs_on = i;
			if (status)
				status[i] = ERMES_PACK_TAKEN;
			/* (nothing more to its receiver: it is the last one, their numbers follow) */
			if (pack && i >= ngroup)
				held[nheld++] = pages[i];
			break;	/* the last message: the batch is full */
		}
		if (!pack)
			break;
		/* (pack) it steps aside; the group entries stay a prefix (group_sent) */
		if (i < ngroup) {
			i = ngroup - 1;
			continue;
		}
		status[i] = ERMES_PACK_ASIDE;
		held[nheld++] = pages[i];
	}
	/* (pack) after a message that runs on the batch is full: the pages not looked at were left out
	 * there (held if their receiver is) */
	if (pack && runs_on >= 0) {
		for (i = (runs_on + 1 > ngroup) ? runs_on + 1 : ngroup; i < num_pages; i++) {
			if (held_find(held, nheld, &pages[i])) {
				status[i] = ERMES_PACK_HELD;
				continue;
			}
			status[i] = ERMES_PACK_ASIDE;
			held[nheld++] = pages[i];
		}
	}

	/* Fillers (the automatic lastnum): only in the room the real pages left, never at their cost.
	 * Not when a real page was left out or runs on into the next batch (the run-on message is the
	 * last one), and not when the batch carries on a message that does not end here. They may go
	 * with a group call's stages (2 and 3 are messages of the individual form, -4 §10.3 p.32) and
	 * in a batch that would get a PAD (no initial address of its own: stage 2 or 3, or the rest of
	 * a message): the filler's initial address then takes the PAD's place. The PAD is only there
	 * "to occupy start of address partition" (-5 §7.1.2 Fig.4 p.17: PADs next to a real initial
	 * address; §7.8 Fig.16 p.23); a real initial address occupies it as well. Each needs: an initial
	 * address that does not cost a codeblock (Table 1 p.13: K <= (149 - I - J)/9, J = 9 - MOD(4 +
	 * I, 9); one more initial address replaces an APT while J > 1, with J = 1 it starts a new set
	 * of nine and K goes down; I 0 -> 1 in place of the PAD never does), and its whole message
	 * (header, OPID if any, delimiter) in the codewords still free. The ones that do not fit are
	 * left out; a shorter one after them may still go. */
	if (num_fill && sent == num_pages && !(carry && carry->count)) {
		for (i = num_pages; i < num_pages + num_fill && nia < ERMES_MAX_IA; i++) {
			if (pages[i].no_ia || pages[i].ia_only || pages[i].group_pointer || pages[i].last
			 || ermes_is_cta(pages[i].local_address)
			 || ermes_address_batch(pages[i].local_address) != t->batch)
				continue;	/* not a filler: never sent as one */
			if (ermes_max_codeblocks(t->slot, nia + 1) != ermes_max_codeblocks(t->slot, nia))
				break;	/* J = 1: the same for every filler */
			nwhole = message_words(&pages[i], whole);
			if (nwhole < 0)
				continue;
			room = ermes_max_codeblocks(t->slot, nia + 1) * ERMES_CODEBLOCK_CW - nmsg;
			if (nwhole > room)
				continue;
			memcpy(stage + nstage, whole, nwhole * sizeof(uint32_t));
			placed[nplaced].page = i;
			placed[nplaced].off = nstage;
			placed[nplaced++].len = nwhole;
			nstage += nwhole;
			nmsg += nwhole;
			order[nia++] = i;
			fill_taken[i - num_pages] = 1;
		}
	}

	/* the messages in ascending order of local address (several of one address in the order they
	 * came, i.e. of their numbers). The standard sets no order (§5.5), but receivers stop
	 * searching at a message to a higher local address than their own: the NEC PA3E6-1A missed
	 * its message behind messages to higher addresses and found it behind lower ones (on air
	 * 2026-11-27). A message that runs on is the highest and stays last. */
	for (i = 1; i < nplaced; i++) {
		for (j = i; j > 0 && goes_after(&pages[placed[j - 1].page], &pages[placed[j].page]); j--) {
			k = placed[j].page; placed[j].page = placed[j - 1].page; placed[j - 1].page = k;
			k = placed[j].off; placed[j].off = placed[j - 1].off; placed[j - 1].off = k;
			k = placed[j].len; placed[j].len = placed[j - 1].len; placed[j - 1].len = k;
		}
	}
	for (i = 0, k = nmsg - nstage; i < nplaced; i++) {
		memcpy(msg + k, stage + placed[i].off, placed[i].len * sizeof(uint32_t));
		k += placed[i].len;
	}

	/* a batch with a message (or the rest of one) but no initial address gets a PAD: an initial
	 * address of eighteen ones (the group initial address: the highest, nobody's own), as in the
	 * receiver tests (-5 §7.1.2 Fig.4 p.17 "PAD: an initial address ... used to occupy start of
	 * address partition", §7.8 Fig.16 p.23 "4*PAD ... GROUP MESSAGE"; TBR 7 p.27). Receivers and decoders such as
	 * PDW skip the message partition of a batch with no initial address: group calls (stage 2 and
	 * 3) and continued messages (§10.5) were lost there. It costs no room: with 0 or 1 initial
	 * address the address partition is the same 9 codewords. Any other initial address (a page
	 * or a lastnum filler) makes it unnecessary. */
	pad = (nia == 0 && (nmsg > 1 || carried));

	/* synchronization partition (§5.2 p.15): fixed words */
	put_word(bits, &n, ERMES_PREAMBLE);
	put_word(bits, &n, ERMES_SW1);

	/* system information partition (§5.3): SI, SI, SSI */
	/* ETI = 1: a visiting receiver's initial address is in this batch (§9.4) */
	for (i = 0, k = ermes_eti_always; i < nia; i++)
		k |= pages[order[i]].external;
	if (ermes_frame_layout) {
		ermes_frame_layout->eti = k;
		ermes_frame_layout->bai = net->bai;
		ermes_frame_layout->pa = net->pa;
		ermes_frame_layout->fsi = net->fsi;
		ermes_frame_layout->ssit = ssi->ssit;
		ermes_frame_layout->ssif = ssi->ssif;
	}
	put_word(bits, &n, ermes_bch_encode(ermes_si_word1(net, k)));
	put_word(bits, &n, ermes_bch_encode(ermes_si_word2(net, t)));
	put_word(bits, &n, ermes_bch_encode(ermes_ssi_word(ssi)));

	/* address partition (§5.4 p.18): initial addresses, highest first, then APTs */
	for (i = 0; i < nia; i++) {
		for (j = i + 1; j < nia; j++) {
			if (page_ia(&pages[order[j]]) > page_ia(&pages[order[i]])) {
				k = order[i]; order[i] = order[j]; order[j] = k;
			}
		}
	}
	for (i = 0; i < nia; i++)
		put_word(bits, &n, ermes_bch_encode(page_ia(&pages[order[i]])));
	if (pad)
		put_word(bits, &n, ermes_bch_encode(ERMES_CTA_IA));
	for (i = 0; i < ermes_apt_count(nia + pad); i++)
		put_word(bits, &n, ERMES_APT);

	/* message partition (§5.5, §7): fill every codeblock, idle ones with delimiters (§5.5.6-7) */
	num_cb = ermes_max_codeblocks(t->slot, nia + pad);
	if (ermes_frame_layout) {
		ermes_batch_layout_t *l = ermes_frame_layout;

		l->num_pages = given;
		l->nia = nia;
		for (i = 0; i < nia; i++) {
			l->ia_page[i] = order[i];
			l->ia[i] = page_ia(&pages[order[i]]);
		}
		l->pad = pad;
		l->apt = ermes_apt_count(nia + pad);
		l->k = num_cb;
		l->nplaced = nplaced;
		for (i = 0; i < nplaced; i++) {
			l->placed[i].page = placed[i].page;
			l->placed[i].cw = placed[i].len;
			l->placed[i].runs_on = (placed[i].page == runs_on);
		}
		l->idle_cw = num_cb * ERMES_CODEBLOCK_CW - nmsg;
	}
	for (; nmsg < num_cb * ERMES_CODEBLOCK_CW; nmsg++)
		msg[nmsg] = ERMES_MD;
	for (k = 0; k < num_cb; k++) {
		ermes_interleave(&msg[k * ERMES_CODEBLOCK_CW], bits + n);
		n += ERMES_CODEBLOCK_CW * ERMES_CW_BITS;
	}

	if (n != ermes_batch_length(t->slot) * ERMES_CW_BITS)
		return -1;
	return sent;
}

/*
 * Readable names and descriptions
 */

/* Table 9 p.19 */
static const char *const category_names[] = {
	[ERMES_CAT_TONE]	= "tone",
	[ERMES_CAT_NUMERIC]	= "numeric",
	[ERMES_CAT_ALPHA]	= "alpha",
	[ERMES_CAT_TRANSPARENT]	= "transparent",
};

#define NUM_CATEGORIES	((int)(sizeof(category_names) / sizeof(category_names[0])))

const char *ermes_category_name(enum ermes_category category)
{
	if ((int)category < 0 || (int)category >= NUM_CATEGORIES)
		return "?";
	return category_names[category];
}

/* the full name, or its first letter */
int ermes_category_from_name(const char *name, enum ermes_category *category)
{
	int i;

	for (i = 0; i < NUM_CATEGORIES; i++) {
		if (!strcasecmp(name, category_names[i])
		 || (name[0] && !name[1] && tolower((unsigned char)name[0]) == category_names[i][0])) {
			*category = i;
			return 0;
		}
	}
	return -1;
}

char ermes_batch_name(int batch)
{
	if (batch < 0 || batch >= ERMES_BATCHES)
		return '?';
	return 'A' + batch;
}

#define NEC_PREFIX	"nec-"	/* no ':' - lines may have "kind:" prefixes (tempgroup:) */

int ermes_parse_address(const char *s, uint32_t *local_address)
{
	unsigned long v;
	char *end;
	int nec = !strncasecmp(s, NEC_PREFIX, strlen(NEC_PREFIX));

	if (nec)
		s += strlen(NEC_PREFIX);
	if (!*s || *s == '-' || *s == '+')
		return -1;
	/* hex only with 0x (or nec-): a decimal number with leading zeros, as the console dials 7
	 * digits ("0000083"), is decimal, not octal */
	if (nec)
		v = strtoul(s, &end, 16);
	else if (!strncasecmp(s, "0x", 2))
		v = strtoul(s + 2, &end, 16);
	else
		v = strtoul(s, &end, 10);
	if (*end)
		return -1;
	if (nec) {
		if (v & ((1u << ERMES_NEC_SHIFT) - 1))
			return -1;
		v >>= ERMES_NEC_SHIFT;
	}
	if (v >> ERMES_LA_BITS)
		return -1;
	*local_address = v;
	return 0;
}

const char *ermes_print_address(uint32_t local_address)
{
	static char buf[64];

	if (ermes_is_cta(local_address)) {
		snprintf(buf, sizeof(buf), "0x%06X (common temporary address, CTAP %d)", local_address,
			 ermes_address_batch(local_address));
		return buf;
	}
	snprintf(buf, sizeof(buf), "0x%06X (NEC %06X), batch %c", local_address,
		 local_address << ERMES_NEC_SHIFT, ermes_batch_name(ermes_address_batch(local_address)));
	return buf;
}

const char *ermes_network_str(const ermes_network_t *net)
{
	static char buf[160];

	snprintf(buf, sizeof(buf), "zone %d, country %d, operator %d (%d-%d-%d), paging area %d%s, FSI %d%s",
		 net->zone, net->country, net->operator, net->zone, net->country, net->operator,
		 net->pa, net->bai ? ", border area" : "",
		 net->fsi, (net->fsi == ERMES_FSI_ALL) ? " (single channel network)" : "");
	return buf;
}

/* Table 6 p.17: day 1 = Monday, month 1 = January */
static const char *const weekday_names[] = { "?", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday" };
static const char *const month_names[] = { "?", "January", "February", "March", "April", "May", "June", "July",
					   "August", "September", "October", "November", "December" };

#define FIELD(v, shift, bits)	(((v) >> (shift)) & ((1u << (bits)) - 1))

const char *ermes_ssi_str(const ermes_ssi_t *ssi)
{
	static char buf[128];
	uint32_t f = ssi->ssif;
	int a, b;

	switch (ssi->ssit) {
	case ERMES_SSIT_ZONE_HOUR_DATE:
		snprintf(buf, sizeof(buf), "zone %d, local time %d h, day %d of the month",
			 FIELD(f, ERMES_HOUR_BITS + ERMES_DATE_BITS + FLAG_BITS, ERMES_ZONE_BITS),
			 FIELD(f, ERMES_DATE_BITS + FLAG_BITS, ERMES_HOUR_BITS),
			 FIELD(f, FLAG_BITS, ERMES_DATE_BITS));
		break;
	case ERMES_SSIT_DAY_MONTH_YEAR:
		a = FIELD(f, ERMES_MONTH_BITS + ERMES_YEAR_BITS, ERMES_WEEKDAY_BITS);
		b = FIELD(f, ERMES_YEAR_BITS, ERMES_MONTH_BITS);
		snprintf(buf, sizeof(buf), "%s, %s %d",
			 weekday_names[a], (b < (int)(sizeof(month_names) / sizeof(month_names[0]))) ? month_names[b] : "?",
			 ERMES_YEAR_BASE + FIELD(f, 0, ERMES_YEAR_BITS));
		break;
	case ERMES_SSIT_IVR1:
		snprintf(buf, sizeof(buf), "network I1 version %02d.%02d",
			 FIELD(f, ERMES_VERSION_BITS, ERMES_VERSION_BITS), FIELD(f, 0, ERMES_VERSION_BITS));
		break;
	default:
		snprintf(buf, sizeof(buf), "type %d (reserved), field 0x%04X", ssi->ssit, f);
	}
	return buf;
}

const char *ermes_page_str(const ermes_page_t *page)
{
	static char buf[ERMES_MAX_TEXT_STR];
	const char *text = page->text ? page->text : "";

	char number[32];

	if (page->number < 0)
		snprintf(number, sizeof(number), "numbered when sent");
	else if (page->number)
		snprintf(number, sizeof(number), "message number %d", page->number);
	else
		snprintf(number, sizeof(number), "no message number");
	if (page->group_pointer) {
		snprintf(buf, sizeof(buf), "%s, group call: the message follows at the common temporary address of CTAP %d",
			 number, page->group_pointer - 1);
		return buf;
	}
	if (page->remote.ain) {
		const struct ermes_remote *r = &page->remote;
		static const char *const fn[] = { "add", "remove", "restore the default values of the", "F 11" };
		int set = (r->ain == ERMES_AIN_REMOTE_HOME || r->ain == ERMES_AIN_REMOTE_AWAY);
		int len = snprintf(buf, sizeof(buf), "%s, remote programming (AIT 010 AIN %d): %s", number, r->ain,
				   (set && r->f == ERMES_REMOTE_F_ADD) ? "replace" : fn[r->f & 3]);

		if (r->f == ERMES_REMOTE_F_DEFAULT)
			snprintf(buf + len, sizeof(buf) - len, " %s", r->ain == ERMES_AIN_REMOTE_IA ? "initial addresses"
				 : r->ain == ERMES_AIN_REMOTE_PA ? "paging areas" : r->ain == ERMES_AIN_REMOTE_OPID ? "associated operators"
				 : r->ain == ERMES_AIN_REMOTE_HOME ? "subsequence set in the home network" : "subsequence set outside the home network");
		else if (r->ain == ERMES_AIN_REMOTE_IA)
			snprintf(buf + len, sizeof(buf) - len, " initial address 0x%05X (with operator %s)", r->value, ermes_opid_str(r->opid));
		else if (r->ain == ERMES_AIN_REMOTE_PA)
			snprintf(buf + len, sizeof(buf) - len, " paging area %d (with operator %s)", r->value, ermes_opid_str(r->opid));
		else if (r->ain == ERMES_AIN_REMOTE_OPID)
			snprintf(buf + len, sizeof(buf) - len, " associated operator %s", ermes_opid_str(r->opid));
		else
			snprintf(buf + len, sizeof(buf) - len, " subsequence set %s, SM %d%d%d%d%d, %s %d",
				 r->ain == ERMES_AIN_REMOTE_HOME ? "in the home network" : "outside the home network",
				 (r->sm >> 4) & 1, (r->sm >> 3) & 1, (r->sm >> 2) & 1, (r->sm >> 1) & 1, r->sm & 1,
				 r->ain == ERMES_AIN_REMOTE_HOME ? "HNL" : "ENL", r->nl);
	} else if (page->last_number)
		snprintf(buf, sizeof(buf), "%s, retransmission of the latest message number",
			 (page->number < 0) ? "latest number taken when sent" : number);
	else
		snprintf(buf, sizeof(buf), "%s, %s%s%s%s%s, %s, alert type %d", number,
			 ermes_category_name(page->category), page->ed2 ? "2" : "",
			 text[0] ? " \"" : "", text, text[0] ? "\"" : "",
			 page->urgent ? "urgent" : "not urgent", page->alert);
	if (page->external) {
		size_t len = strlen(buf);

		snprintf(buf + len, sizeof(buf) - len, ", visiting receiver of operator %s (EB 1)", ermes_opid_str(page->opid));
	}
	if (page->sub_bits) {
		size_t len = strlen(buf);

		snprintf(buf + len, sizeof(buf) - len, ", %s submessage of a long message%s, link counter %d, its %d bits of %d",
			 page->sub_from ? "a following" : "the first", page->ed2 ? "" : " (edition 1 form, AIT 001)",
			 page->sub_total - page->sub_from, page->sub_bits, page->sub_total);
	}
	if (page_csi(page)) {
		size_t len = strlen(buf);

		snprintf(buf + len, sizeof(buf) - len, ", character set %d%s", page_csi(page),
			 page->sub_bits ? "" : " (AIT 100 AIN 0010)");
	}
	return buf;
}

int ermes_parse_opid(const char *s, int *opid)
{
	int z, c, op, len = 0;

	if (sscanf(s, "%d-%d-%d%n", &z, &c, &op, &len) != 3 || s[len]
	 || z < 0 || z >= (1 << ERMES_ZONE_BITS) || c < 0 || c >= (1 << ERMES_COUNTRY_BITS)
	 || op < 0 || op >= (1 << ERMES_OPERATOR_BITS))
		return -1;
	*opid = (z << (ERMES_COUNTRY_BITS + ERMES_OPERATOR_BITS)) | (c << ERMES_OPERATOR_BITS) | op;
	return 0;
}

const char *ermes_opid_str(int opid)
{
	static char buf[16];

	snprintf(buf, sizeof(buf), "%d-%d-%d", opid >> (ERMES_COUNTRY_BITS + ERMES_OPERATOR_BITS),
		 (opid >> ERMES_OPERATOR_BITS) & ((1 << ERMES_COUNTRY_BITS) - 1), opid & ((1 << ERMES_OPERATOR_BITS) - 1));
	return buf;
}
