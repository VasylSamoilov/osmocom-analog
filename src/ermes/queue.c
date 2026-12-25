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
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/time.h>
#include <time.h>
#include "../liblogging/logging.h"
#include "../libsample/sample.h"
#include "../libmobile/sender.h"
#include "queue.h"
#include "ssi.h"
#include "book.h"
#include "scheduler.h"

const char *ermes_priority_name(int priority)
{
	switch (priority) {
	case ERMES_PRIORITY_HIGH:
		return "priority 1 (high)";
	case ERMES_PRIORITY_NORMAL:
		return "priority 2 (normal)";
	case ERMES_PRIORITY_LOW:
		return "priority 3 (low)";
	}
	return "priority ?";
}

ermes_queue_t ermes_queue;

const char *ermes_retransmit_str(const ermes_msg_t *msg)
{
	static char buf[80];

	if (!msg->retransmit)
		return "";
	snprintf(buf, sizeof(buf), ", sent %d more time%s within %d s", msg->retransmit,
		 (msg->retransmit == 1) ? "" : "s", msg->retransmit_window);
	return buf;
}

ermes_page_opts_t ermes_default_opts = {
	.category = ERMES_CAT_TONE, .urgent = 0, .alert = 0, .priority = ERMES_PRIORITY_NORMAL,
	.retransmit = 0, .retransmit_window = ERMES_RETRANSMIT_WINDOW_S, .cycle = -1, .ssn = -1,
};

static char refused[1024];

/* Log why a page is not taken, and keep it for the one who asked */
#define REFUSE(level, fmt, arg...) \
	do { \
		snprintf(refused, sizeof(refused), fmt, ## arg); \
		LOGP(DERMES, level, "%s", refused); \
	} while (0)

const char *ermes_refused(void)
{
	refused[strcspn(refused, "\n")] = '\0';
	return refused;
}

/* at=HH:MM[:SS]: the next time the network clock (system clock + --clock) shows it, local time */
static int parse_at(const char *val, double *at)
{
	int h, m, s = 0, len = 0;
	struct tm tm;
	time_t now, t;

	if ((sscanf(val, "%d:%d:%d%n", &h, &m, &s, &len) != 3 || val[len])
	 && (s = 0, len = 0, sscanf(val, "%d:%d%n", &h, &m, &len) != 2 || val[len]))
		return -1;
	if (h < 0 || h > 23 || m < 0 || m > 59 || s < 0 || s > 59)
		return -1;
	now = (time_t)ermes_system_time() + (time_t)ermes_clock_offset;
	localtime_r(&now, &tm);
	tm.tm_hour = h;
	tm.tm_min = m;
	tm.tm_sec = s;
	tm.tm_isdst = -1;
	t = mktime(&tm);
	if (t <= now)
		t += 24 * 3600;
	*at = (double)t;
	return 0;
}

/* a whole number option value in min..max. 0 or -1 (logged) */
static int int_option(const char *key, const char *val, int min, int max, int *value)
{
	char *end;
	long v = strtol(val, &end, 10);

	if (end == val || *end || v < min || v > max) {
		REFUSE(LOGL_ERROR, "Option %s=%s is not %d..%d.\n", key, val, min, max);
		return -1;
	}
	*value = v;
	return 0;
}
const struct pager_charset *ermes_charset = &pager_charset_ermes_generic_generic_standard;
int ermes_max_numeric = ERMES_MAX_NUMERIC_CHARS;
int ermes_max_alpha = ERMES_MAX_ALPHA_CHARS;
int ermes_max_transparent = ERMES_MAX_DATA_BITS;

/* the edition 2 types: the category's name with "2" */
int ermes_type_from_name(const char *name, enum ermes_category *category, int *ed2)
{
	char base[32];
	size_t len = strlen(name);

	*ed2 = 0;
	if (len > 1 && len < sizeof(base) && name[len - 1] == '2') {
		memcpy(base, name, len - 1);
		base[len - 1] = '\0';
		/* not "tone2", "transparent2": tone has no payload, transparent data is the same in both
		 * editions (-4 ed.2 §5.5.4 p.23, ed.1 §6.5.3 p.20) */
		if (ermes_category_from_name(base, category) < 0 || *category == ERMES_CAT_TONE
		 || *category == ERMES_CAT_TRANSPARENT)
			return -1;
		*ed2 = 1;
		return 0;
	}
	return ermes_category_from_name(name, category);
}

const char *ermes_type_name(enum ermes_category category, int ed2)
{
	static char buf[32];

	snprintf(buf, sizeof(buf), "%s%s", ermes_category_name(category), (ed2 && category != ERMES_CAT_TONE) ? "2" : "");
	return buf;
}

/* The options field of a FIFO line, as flex and pocsag: space separated key=value pairs */
int ermes_parse_page_opts(const char *options, ermes_page_opts_t *opts)
{
	char buf[256], *p, *key, *val;
	ermes_page_opts_t o = *opts;
	char *end;
	long v;

	snprintf(buf, sizeof(buf), "%s", options);
	for (p = strtok(buf, " "); p; p = strtok(NULL, " ")) {
		key = p;
		val = strchr(p, '=');
		if (!val) {
			REFUSE(LOGL_ERROR, "Option \"%s\" is not key=value.\n", key);
			return -1;
		}
		*val++ = '\0';
		if (!strcasecmp(key, "urgent") || !strcasecmp(key, "alert")) {
			int max = !strcasecmp(key, "urgent") ? 1 : (1 << ERMES_ALERT_BITS) - 1;

			v = strtol(val, &end, 10);
			if (end == val || *end || v < 0 || v > max) {
				REFUSE(LOGL_ERROR, "Option %s=%s is not 0..%d.\n", key, val, max);
				return -1;
			}
			if (!strcasecmp(key, "urgent"))
				o.urgent = v;
			else {
				o.alert = v;
				o.alert_given = 1;
			}
		} else if (!strcasecmp(key, "priority")) {
			v = strtol(val, &end, 10);
			if (end == val || *end || v < ERMES_PRIORITY_HIGH || v > ERMES_PRIORITY_LOW) {
				REFUSE(LOGL_ERROR, "Option priority=%s is not %d (high), %d (normal) or %d (low).\n",
				     val, ERMES_PRIORITY_HIGH, ERMES_PRIORITY_NORMAL, ERMES_PRIORITY_LOW);
				return -1;
			}
			o.priority = v;
			o.priority_given = 1;
		} else if (!strcasecmp(key, "retransmit")) {
			if (int_option(key, val, 0, ERMES_RETRANSMIT_MAX, &o.retransmit) < 0)
				return -1;
		} else if (!strcasecmp(key, "cycle")) {
			if (int_option(key, val, 0, ERMES_CYCLES - 1, &o.cycle) < 0)
				return -1;
		} else if (!strcasecmp(key, "ssn")) {
			if (int_option(key, val, 0, ERMES_SUBSEQUENCES - 1, &o.ssn) < 0)
				return -1;
		} else if (!strcasecmp(key, "last")) {
			if (int_option(key, val, 0, 1, &o.last) < 0)
				return -1;
		} else if (!strcasecmp(key, "at")) {
			if (parse_at(val, &o.at) < 0) {
				REFUSE(LOGL_ERROR, "Option at=%s is not HH:MM or HH:MM:SS.\n", val);
				return -1;
			}
		} else if (!strcasecmp(key, "submessage")) {
			if (int_option(key, val, 0, ERMES_SUBMESSAGE_MAX, &o.submessage) < 0)
				return -1;
			o.submessage_given = 1;
		} else if (!strcasecmp(key, "retransmit_window")) {
			if (int_option(key, val, 1, ERMES_RETRANSMIT_WINDOW_MAX_S, &o.retransmit_window) < 0)
				return -1;
		} else if (!strcasecmp(key, "opid")) {
			/* home operator of a visiting receiver, as the network's: zone-country-operator */
			if (ermes_parse_opid(val, &o.opid) < 0) {
				REFUSE(LOGL_ERROR, "Option opid=%s is not zone-country-operator (0..7-0..127-0..7).\n", val);
				return -1;
			}
			o.external = 1;
		} else if (!strcasecmp(key, "charset")) {
			o.charset = pager_charset_lookup("ermes", val);
			if (!o.charset) {
				REFUSE(LOGL_ERROR, "Option charset=%s is not an ERMES codepage.\n", val);
				return -1;
			}
		} else {
			REFUSE(LOGL_ERROR, "Unknown option \"%s\" (priority, urgent, alert, charset, retransmit, retransmit_window, submessage, cycle, ssn, last, at, opid).\n", key);
			return -1;
		}
	}
	*opts = o;
	return 0;
}

/* A queue entry for the page text and options: the text checked (length, characters). NULL if it
 * can't be sent (logged). */
static ermes_msg_t *new_msg(uint32_t local_address, const ermes_page_opts_t *opts, const char *text)
{
	enum ermes_category category = opts->category;
	static uint32_t data[ERMES_MAX_MSG_WORDS];
	ermes_msg_t *m;
	int nd, chars, max;

	if (!text || category == ERMES_CAT_TONE)
		text = "";
	if (strlen(text) >= ERMES_MAX_TEXT) {
		REFUSE(LOGL_ERROR, "Message text too long: at most %d bytes as given.\n", ERMES_MAX_TEXT - 1);
		return NULL;
	}
	/* the entry and its text in one allocation */
	m = calloc(1, sizeof(*m) + strlen(text) + 1);
	if (!m)
		return NULL;
	m->text = (char *)(m + 1);
	strcpy(m->text, text);
	/* DC1 (raw or <0x11>) is the end of an alphanumeric message (-2 Table B.3 note 1): the text
	 * ends there, as on the air, and the rest is dropped */
	if (category == ERMES_CAT_ALPHA) {
		char *dc1 = strchr(m->text, 0x11), *esc;

		for (esc = m->text; *esc && strncasecmp(esc, "<0x11>", 6); esc++)
			;
		if (*esc && (!dc1 || esc < dc1))
			dc1 = esc;
		if (dc1) {
			LOGP(DERMES, LOGL_NOTICE, "Text cut at its DC1 (the end of message): \"%s\" dropped.\n",
			     dc1 + ((*dc1 == 0x11) ? 1 : 6));
			*dc1 = '\0';
		}
	}
	if (category == ERMES_CAT_NUMERIC && !opts->last_number && !m->text[0])
		LOGP(DERMES, LOGL_NOTICE, "Numeric page with no digits: sent as the header only (ETS 300 133-4 §5.5.4 has no empty numeric message).\n");
	m->page.local_address = local_address;
	m->page.category = category;
	m->page.urgent = opts->urgent;
	m->page.alert = opts->alert;
	m->page.last_number = opts->last_number;
	m->page.remote = opts->remote;
	m->page.external = opts->external;
	m->page.opid = opts->opid;
	m->page.text = m->text;
	/* Types alpha2, numeric2: a long message in the form of edition 2, AIT 000 first (§10.4
	 * p.33); alpha, numeric: edition 1, AIT 001 in all (-4 ed.1 §11.4 p.30) */
	m->page.ed2 = opts->ed2 && !opts->last_number && (category == ERMES_CAT_NUMERIC || category == ERMES_CAT_ALPHA);
	/* an edition 2 payload only in a network that says it is one: the PNC-T encodes for an ed.2
	 * pager by the network's I1 version, which a network >= 02.01 sends in the SSI (§4.6.1 p.14);
	 * without it a pager decodes as 01.01 (§4.6.2) */
	if (m->page.ed2 && ermes_network_version < ERMES_VERSION_ED2) {
		REFUSE(LOGL_ERROR, "Type %s2 is an edition 2 payload: not sent without --network-version (02.01 or later, announced in the SSI; ETS 300 133-4 ed.2 §4.6 p.14).\n",
		     ermes_category_name(category));
		free(m);
		return NULL;
	}
	/* the codepage, of alphanumeric texts only (numeric has its fixed set, -2 B.1): the basic set
	 * (-2 B.3) or a pager codepage (a pager's own glyphs for the 7 bit codes, no indication on
	 * the air) on alpha and alpha2; the standard's optional sets (-2 Annex B, e.g. Cyrillic
	 * 00101) only on alpha2: they go with the 11 bit indication of edition 2 (Table 15 AIN 0010,
	 * Fig.13 p.22; AIT 110/101), and edition 1 has a 5 bit AIF there and no sets (-4 ed.1
	 * §6.5.1.2.3 p.19) - the NEC PA3E6-1A dropped the ed.2 form and hung (on air 2026-11-28) */
	if (opts->charset && category != ERMES_CAT_ALPHA) {
		REFUSE(LOGL_ERROR, "charset= is for alphanumeric pages (alpha, alpha2) only: type %s has none (numeric: its fixed set, ETS 300 133-2 B.1).\n",
		     ermes_type_name(category, opts->ed2));
		free(m);
		return NULL;
	}
	m->page.charset = opts->charset ? opts->charset : ermes_charset;
	if (category != ERMES_CAT_ALPHA)
		m->page.charset = &pager_charset_ermes_generic_generic_standard;
	else if (ermes_charset_indicator(m->page.charset) > 0 && !opts->ed2) {
		if (opts->charset) {
			REFUSE(LOGL_ERROR, "charset=%s-%s-%s is an optional set of edition 2 (sent with its indication): send it as type alpha2 (type alpha is edition 1).\n",
			     opts->charset->vendor, opts->charset->model, opts->charset->charset);
			free(m);
			return NULL;
		}
		/* --charset gave it: for alpha2; alpha keeps to the basic set */
		m->page.charset = &pager_charset_ermes_generic_generic_standard;
	}
	/* the network's maximum message length (-2 §4.2.2-4.2.4): characters, or bits of transparent
	 * data; the whole of a long message too */
	if (category != ERMES_CAT_TONE && (chars = ermes_message_bits(&m->page)) >= 0) {
		const char *what = (category == ERMES_CAT_NUMERIC) ? "numeric characters" : (category == ERMES_CAT_ALPHA) ? "alphanumeric characters" : "bits of transparent data";
		const char *opt = (category == ERMES_CAT_NUMERIC) ? "--max-numeric" : (category == ERMES_CAT_ALPHA) ? "--max-alpha" : "--max-transparent";

		if (category == ERMES_CAT_NUMERIC) {
			chars /= ERMES_NUMERIC_BITS;
			max = ermes_max_numeric;
		} else if (category == ERMES_CAT_ALPHA) {
			chars /= ERMES_ALPHA_BITS;
			max = ermes_max_alpha;
		} else
			max = ermes_max_transparent;
		if (chars > max) {
			REFUSE(LOGL_ERROR, "Message of %d %s is longer than the network's maximum of %d (%s; ETS 300 133-2 §4.2): not queued.\n",
			     chars, what, max, opt);
			free(m);
			return NULL;
		}
	}
	nd =ermes_data_words(&m->page, data, ERMES_MAX_MSG_WORDS);
	if (nd < 0 && category == ERMES_CAT_TRANSPARENT) {
		REFUSE(LOGL_ERROR, "Transparent data \"%.40s%s\" is not bits (0 and 1) or hex (0x...), or longer than %d bits.\n",
		     text, strlen(text) > 40 ? "..." : "", ERMES_MAX_DATA_BITS);
		free(m);
		return NULL;
	}
	if (nd < 0) {
		REFUSE(LOGL_ERROR, "Message \"%s\" can't be sent as %s: a character without a code.\n",
		     text, ermes_category_name(category));
		free(m);
		return NULL;
	}
	/* a message runs on into the next batches when it does not fit in its own (§10.5-10.6) */
	if (nd > ERMES_MAX_MSG_WORDS) {
		REFUSE(LOGL_ERROR, "Message of %d data words is longer than %d.\n", nd, ERMES_MAX_MSG_WORDS);
		free(m);
		return NULL;
	}
	/* the number is given when it is sent, so the numbers of an address go up on the air even
	 * when a page of higher priority goes before one that came earlier */
	m->page.number = -1;
	m->priority = opts->priority;
	/* a visitor's page: no priority 1 outside its home network (-2 p.18, -3 p.39) */
	if (opts->external && m->priority == ERMES_PRIORITY_HIGH) {
		LOGP(DERMES, LOGL_NOTICE, "Priority 1 is not used for a visiting receiver (ETS 300 133-2 p.18): priority 2.\n");
		m->priority = ERMES_PRIORITY_NORMAL;
	}
	/* a long message (§10.4 p.33): a numeric or alphanumeric text longer than a submessage is sent
	 * in submessages, each initially addressed, all with one number */
	if (opts->submessage && !opts->last_number
	 && (category == ERMES_CAT_ALPHA || category == ERMES_CAT_NUMERIC)) {
		int total = ermes_message_bits(&m->page), part;

		if (category == ERMES_CAT_NUMERIC)
			part = (opts->submessage / ERMES_SUBMESSAGE_DIGITS) * ERMES_SUBMESSAGE_DIGITS * ERMES_NUMERIC_BITS;
		else
			part = opts->submessage * ERMES_ALPHA_BITS;
		if (!part) {
			REFUSE(LOGL_ERROR, "A numeric submessage has at least %d digits (two codewords: no filler in the first and intermediate ones, ETS 300 133-4 §5.5.4 p.23).\n",
			     ERMES_SUBMESSAGE_DIGITS);
			free(m);
			return NULL;
		}
		/* Long messages are an option of a receiver ("may be capable of handling long
		 * messages", -5 §6.5.1 p.16): only to one with long=1 in the book. The NEC PA3E6-1A
		 * does not (on air 2026-11-28: every part shown as a message of its own, in both
		 * forms). For any other receiver the text goes as one message, run on over the batches
		 * (§10.5-10.6), up to the text limit; submessage= on its line is refused. A group call
		 * is never one (its text goes once to the CTA with the dummy number 00000, §10.3, and
		 * the members search for it only 12 s, §10.8.2): --submessage leaves it whole,
		 * submessage= is refused below. */
		if (total > part && (local_address || !opts->submessage_given)) {
			const ermes_subscriber_t *s = local_address ? ermes_book_find(local_address, opts->external ? opts->opid : -1, 0) : NULL;

			if (!s || !s->long_messages) {
				if (opts->submessage_given) {
					REFUSE(LOGL_ERROR, "%s does not handle long messages (book long=1 not set; ETS 300 133-5 §6.5.1 p.16: a receiver \"may be capable\"): submessage= refused. Without it the text goes as one message, run on over the batches.\n",
					     ermes_book_name(local_address, opts->external ? opts->opid : -1));
					free(m);
					return NULL;
				}
				/* --submessage: only for receivers with long=1 */
				total = 0;
			}
		}
		if (total > part) {
			if (opts->retransmit) {
				REFUSE(LOGL_ERROR, "A long message is not retransmitted: send it again.\n");
				free(m);
				return NULL;
			}
			m->long_part = part;
			m->long_total = total;
		}
	}
	/* transparent data as a long message: §10.4 allows it (65535 bits), but not where the closing 1
	 * bit (§5.5.4) goes in a first or intermediate submessage; it goes as one message, run on */
	if (opts->submessage_given && category == ERMES_CAT_TRANSPARENT)
		LOGP(DERMES, LOGL_NOTICE, "submessage= is not used for transparent data: sent as one message, run on over the batches (ETS 300 133-4 §10.5).\n");
	m->cycle = opts->cycle;
	m->ssn = opts->ssn;
	m->at = opts->at;
	m->page.last = opts->last;
	m->retransmit = opts->retransmit;
	m->retransmit_window = opts->retransmit_window;
	m->retransmit_total = opts->retransmit;
	m->queued = ermes_system_time();
	return m;
}

/* The receiver's profile in the book (ETS 300 133-3 Table 62 p.153): what it can take and its
 * defaults. -1 = not delivered (logged, why), 0 = go on (perhaps changed, logged). Not given in the
 * book = no restriction. */
static int profile_check(ermes_msg_t *m, const ermes_page_opts_t *opts, uint32_t local_address, int opid)
{
	static const char *const types[] = { "tone", "numeric", "alpha", "transparent" };
	const ermes_subscriber_t *s = ermes_book_find(local_address, opid, 0);
	int bits, chars, csi;

	/* an edition 2 payload only to a receiver of edition 2 (book edition=2; not in the book or
	 * not given: edition 1) - an ed.1 pager takes it wrongly (the NEC PA3E6-1A hung on the ed.2
	 * character set indication, on air 2026-11-28) */
	if (m->page.ed2 && (!s || s->edition < 2)) {
		REFUSE(LOGL_ERROR, "%s is an edition 1 receiver (%s): type %s2 is an edition 2 payload, not delivered (send it as %s, or set edition=2 in its book line).\n",
		     ermes_book_name(local_address, opid), s ? "book edition=1 or not given" : "not in the book",
		     ermes_category_name(m->page.category), ermes_category_name(m->page.category));
		return -1;
	}
	/* numbering deactivated (book numbering=0): the dummy number 00000 on individual calls is
	 * edition 2 (-4 Table 8 p.19; edition 1 keeps it for group calls, -4 ed.1 §6.5.1 p.17) */
	if (s && !s->numbering && !ermes_book_numbering_off(s)) {
		REFUSE(LOGL_ERROR, "%s has numbering=0 in its book line: message number 00000 on an individual call is edition 2 (ETS 300 133-4 ed.2 Table 8 p.19), %s; not delivered.\n",
		     ermes_book_name(local_address, opid),
		     ermes_network_version < ERMES_VERSION_ED2 ? "not sent without --network-version" : "only to a receiver with edition=2");
		return -1;
	}
	if (m->page.last_number && ermes_book_numbering_off(s)) {
		REFUSE(LOGL_ERROR, "%s has its numbering deactivated (book numbering=0): no latest message number to retransmit.\n",
		     ermes_book_name(local_address, opid));
		return -1;
	}
	if (!s || m->page.last_number)
		return 0;
	/* type of receiver: numeric paging is "implemented ... in numeric and alphanumeric
	 * receivers", alphanumeric "in alphanumeric receivers" (-2 §4.2.2-4.2.3 p.12) */
	if (s->type >= 0 && (int)m->page.category > s->type) {
		REFUSE(LOGL_ERROR, "%s is a %s receiver (book type=): it takes no %s pages (ETS 300 133-2 §4.2), not delivered.\n",
		     ermes_book_name(local_address, opid), types[s->type], ermes_category_name(m->page.category));
		return -1;
	}
	/* "Messages longer than the maximum message length that a specific receiver can accept shall
	 * not be delivered. The calling party shall be informed that the message is too long" (-2
	 * §4.2.2-4.2.3 p.12): the whole message, a long one too */
	if (s->maxlen >= 0 && (m->page.category == ERMES_CAT_NUMERIC || m->page.category == ERMES_CAT_ALPHA)) {
		bits = ermes_message_bits(&m->page);
		chars = bits / ((m->page.category == ERMES_CAT_ALPHA) ? ERMES_ALPHA_BITS : ERMES_NUMERIC_BITS);
		if (chars > s->maxlen) {
			REFUSE(LOGL_ERROR, "Message of %d characters is longer than the %d %s accepts (book maxlen=): not delivered (ETS 300 133-2 §4.2.2-4.2.3).\n",
			     chars, s->maxlen, ermes_book_name(local_address, opid));
			return -1;
		}
	}
	/* additional character sets (Table 62: "list of character set codes"); the basic one every
	 * alphanumeric receiver has (-2 B.2) */
	if (s->charsets && m->page.category == ERMES_CAT_ALPHA) {
		csi = ermes_charset_indicator(m->page.charset);
		if (csi > 0 && !(s->charsets & (1u << csi))) {
			REFUSE(LOGL_ERROR, "%s has no character set %d (book charsets=): not delivered.\n",
			     ermes_book_name(local_address, opid), csi);
			return -1;
		}
	}
	/* alert function: for a page without alert= */
	if (!opts->alert_given && s->alert >= 0)
		m->page.alert = s->alert;
	/* urgent message indication, a subscribed service: without it the call is processed without
	 * the service (-3 §6.1.2.6 p.38; p.33: "the call shall be processed even if one or several of
	 * the SSs requested are not valid") */
	if (s->umi == 0 && m->page.urgent) {
		LOGP(DERMES, LOGL_NOTICE, "%s has no urgent message indication (book umi=0): sent not urgent.\n",
		     ermes_book_name(local_address, opid));
		m->page.urgent = 0;
	}
	/* priority: the receiver's for a page without priority=; one the calling party may not
	 * choose for it (-2 §4.4.3 p.35: levels 1 and 3 "available on a registration basis") is
	 * not valid: the receiver's (as above) */
	if (!opts->priority_given) {
		if (s->priority >= 0)
			m->priority = s->priority;
	} else if (s->priorities && !(s->priorities & (1 << m->priority))) {
		LOGP(DERMES, LOGL_NOTICE, "Priority %d is not one %s may be paged with (book priorities=): priority %d.\n",
		     m->priority, ermes_book_name(local_address, opid), (s->priority >= 0) ? s->priority : ERMES_PRIORITY_NORMAL);
		m->priority = (s->priority >= 0) ? s->priority : ERMES_PRIORITY_NORMAL;
	}
	/* a visitor: no priority 1 outside its home network (-2 p.18, -3 p.39) */
	if (opts->external && m->priority == ERMES_PRIORITY_HIGH)
		m->priority = ERMES_PRIORITY_NORMAL;
	return 0;
}

static void append(ermes_queue_t *queue, ermes_msg_t *m)
{
	ermes_msg_t **mp;

	m->id = pages_add(&m->entry, m);
	pages_text(&m->entry, m->text, -1);
	for (mp = &queue->head; *mp; mp = &(*mp)->next)
		;
	*mp = m;
}

int ermes_queue_page(ermes_queue_t *queue, uint32_t local_address, const ermes_page_opts_t *opts, const char *text)
{
	ermes_msg_t *m;

	if (local_address >> ERMES_LA_BITS) {
		REFUSE(LOGL_ERROR, "Local address 0x%X has more than %d bits.\n", local_address, ERMES_LA_BITS);
		return -1;
	}
	if (ermes_is_cta(local_address)) {
		REFUSE(LOGL_ERROR, "Local address 0x%X is a common temporary address of group calls (initial address all ones), not a receiver's.\n", local_address);
		return -1;
	}
	if (ermes_test_signal) {
		REFUSE(LOGL_ERROR, "Test signal mode (--test-signal): no pages.\n");
		return -1;
	}
	if (!ermes_tx) {
		REFUSE(LOGL_ERROR, "Receiver only (-R without -T): no pages.\n");
		return -1;
	}
	m = new_msg(local_address, opts, text);
	if (!m)
		return -1;
	if (profile_check(m, opts, local_address, opts->external ? opts->opid : -1) < 0) {
		free(m);
		return -1;
	}
	/* "When deferred delivery is activated, priority 1 service cannot be activated" (-2 §4.3.6.2
	 * p.32, §4.3.2.1 p.22): priority=1 with at= is refused; a priority 1 from the book becomes 2 */
	if (opts->at && m->priority == ERMES_PRIORITY_HIGH) {
		if (opts->priority_given) {
			REFUSE(LOGL_ERROR, "Priority 1 cannot be activated with deferred delivery (at=, ETS 300 133-2 §4.3.6.2 p.32): not queued.\n");
			free(m);
			return -1;
		}
		LOGP(DERMES, LOGL_NOTICE, "Deferred delivery: the receiver's priority 1 is not used with at= (ETS 300 133-2 §4.3.6.2 p.32): priority 2.\n");
		m->priority = ERMES_PRIORITY_NORMAL;
	}
	/* cycle=, ssn=: the receiver is initially addressed only in its active cycles (-4 §11.4 p.36)
	 * and subsequences (§11.3 p.35) */
	if (opts->cycle >= 0 && !ermes_book_active(local_address, opts->external ? opts->opid : -1, opts->cycle, -1)) {
		REFUSE(LOGL_ERROR, "%s does not listen in cycle %d (its HNL/ENL, ETS 300 133-4 §11.4 Table 19): not queued.\n",
		     ermes_print_address(local_address), opts->cycle);
		free(m);
		return -1;
	}
	if (opts->ssn >= 0 && !ermes_book_active(local_address, opts->external ? opts->opid : -1, -1, opts->ssn)) {
		REFUSE(LOGL_ERROR, "%s does not listen in subsequence %d (its subsequence mask, book %s=, ETS 300 133-4 §11.3): not queued.\n",
		     ermes_print_address(local_address), opts->ssn, opts->external ? "esm" : "sm");
		free(m);
		return -1;
	}
	/* cycle= holds every submessage of a long message (each goes in that cycle only): the next
	 * ones come an hour later, too late unless the receiver listens in one cycle an hour - "The
	 * maximum time between the transmission of submessages shall not exceed the time between the
	 * start of an active cycle and the start of the next active cycle ... plus one minute" (-4
	 * §10.4 p.34) */
	if (m->long_total && opts->cycle >= 0
	 && ermes_long_gap_max(local_address, opts->external ? opts->opid : -1) < ERMES_CYCLES * 60.0 + 60.0) {
		REFUSE(LOGL_ERROR, "A long message with cycle=: its submessages would be an hour apart, more than the %.0f s %s allows between them (its active cycles plus one minute, ETS 300 133-4 §10.4 p.34): not queued. Send it without cycle=, or with ssn=.\n",
		     ermes_long_gap_max(local_address, opts->external ? opts->opid : -1), ermes_print_address(local_address));
		free(m);
		return -1;
	}
	/* remote programming: what the edition of the receiver makes of it (-4 ed.1 p.19 against ed.2
	 * Table 13 p.21), and the book, which says what the network knows of the receiver: not changed
	 * here (the network can't know the receiver took it) */
	if (m->page.remote.ain) {
		const struct ermes_remote *r = &m->page.remote;
		const ermes_subscriber_t *s = ermes_book_find(local_address, opts->external ? opts->opid : -1, 0);
		int set = (r->ain == ERMES_AIN_REMOTE_HOME || r->ain == ERMES_AIN_REMOTE_AWAY);

		if ((!s || s->edition < 2) && r->f == ERMES_REMOTE_F_DEFAULT)
			LOGP(DERMES, LOGL_NOTICE, "Remote programming F 10 to an edition 1 receiver: there it means \"remove all additional data stored in pager\" (ETS 300 133-4 ed.1 p.19), in ed.2 \"restore default values\" (Table 13).\n");
		if ((!s || s->edition < 2) && set && r->f == ERMES_REMOTE_F_ADD)
			LOGP(DERMES, LOGL_NOTICE, "Remote programming F 00 of a subsequence set to an edition 1 receiver: there it means \"add\" (ETS 300 133-4 ed.1 p.19), in ed.2 \"replace\" (Table 13 note 1).\n");
		/* the added initial address takes the receiver's own batch type: "Further RICs used by
		 * this receiver shall be of the same batch type" (-4 §4.1 p.10); the AIF has only the 18
		 * bits */
		if (r->ain == ERMES_AIN_REMOTE_IA && r->f == ERMES_REMOTE_F_ADD)
			LOGP(DERMES, LOGL_NOTICE, "When the receiver has taken it, it answers also to %s: the initial address 0x%05X with its own batch type (ETS 300 133-4 §4.1 p.10: further RICs of the same batch type).\n",
			     ermes_print_address(((uint32_t)r->value << ERMES_BATCH_BITS) | (local_address & ((1 << ERMES_BATCH_BITS) - 1))),
			     r->value);
		if (set && r->f != ERMES_REMOTE_F_REMOVE)
			LOGP(DERMES, LOGL_NOTICE, "The book is not changed: when the receiver has taken it, set its book line (%s=, %s=) so its pages go in the cycles and subsequences it then listens in.\n",
			     r->ain == ERMES_AIN_REMOTE_HOME ? "sm" : "esm", r->ain == ERMES_AIN_REMOTE_HOME ? "hnl" : "enl");
	}
	/* last=1: the standard sets no order of the messages (§5.5); receivers stop searching at a
	 * message to a higher local address (the NEC PA3E6-1A did, 2026-11-27) */
	if (opts->last)
		LOGP(DERMES, LOGL_NOTICE, "last=1: the message goes last in its batch, behind messages to higher local addresses; a receiver that stops searching there misses it.\n");
	if (opts->at)
		LOGP(DERMES, LOGL_NOTICE, "Deferred delivery (ETS 300 133-3 §6.1.2.7): not before %.0f s from now; its number is given when it is sent.\n",
		     opts->at - ((time_t)ermes_system_time() + ermes_clock_offset));
	append(queue, m);
	LOGP(DERMES, LOGL_NOTICE, "Page queued for %s, %s%s: %s\n", ermes_print_address(local_address),
	     ermes_priority_name(m->priority), ermes_retransmit_str(m), ermes_page_str(&m->page));
	if (m->long_total)
		LOGP(DERMES, LOGL_NOTICE, "It is sent as a long message (ETS 300 133-4 §10.4): %d bits in %d submessages of at most %d bits, one number.\n",
		     m->long_total, (m->long_total + m->long_part - 1) / m->long_part, m->long_part);
	return m->id;
}

/* Stage 1 to 3 take the batches of the members' initial addresses and two more (stage 2 after the
 * last initial address, stage 3 after that), all within 16 batches from the first initial address.
 * The batch types follow each other in the same cyclic order on every channel (Fig.3: a channel
 * only starts elsewhere), so this depends on the batch types alone: the members' types must fit
 * in 14 consecutive ones, i.e. leave a gap of at least 2 types without members. */
#ifdef TEST_SEED_TEXT16
#define GROUP_SPAN_MAX	(ERMES_BATCHES - 1)	/* seeded bug (scheduler verification): text at +16 */
#else
#define GROUP_SPAN_MAX	(ERMES_BATCHES - 2)
#endif

int ermes_group_fits(const uint32_t *members, int num)
{
	int used[ERMES_BATCHES] = { 0 }, i, b, gap, best = 0;

	for (i = 0; i < num; i++)
		used[ermes_address_batch(members[i])] = 1;
	/* the longest run of unused batch types, cyclic */
	for (b = 0; b < ERMES_BATCHES; b++) {
		for (gap = 0; gap < ERMES_BATCHES && !used[(b + gap) % ERMES_BATCHES]; gap++)
			;
		if (gap > best)
			best = gap;
	}
	if (ERMES_BATCHES - best > GROUP_SPAN_MAX) {
		REFUSE(LOGL_ERROR, "Group call: the members' batch types cover more than %d batches in a row; its three stages would not fit in the 12 s the members search (§10.8.2). Split the group.\n",
		     GROUP_SPAN_MAX);
		return -1;
	}
	return 0;
}

int ermes_queue_group(ermes_queue_t *queue, const uint32_t *members, int num, const ermes_page_opts_t *opts,
		      const char *text)
{
	ermes_msg_t *m;
	ermes_group_t *g;
	char list[ERMES_GROUP_MAX_MEMBERS * 12];
	int i, j, len = 0;

	if (ermes_test_signal) {
		REFUSE(LOGL_ERROR, "Test signal mode (--test-signal): no pages.\n");
		return -1;
	}
	if (!ermes_tx) {
		REFUSE(LOGL_ERROR, "Receiver only (-R without -T): no pages.\n");
		return -1;
	}
	if (num < 1 || num > ERMES_GROUP_MAX_MEMBERS) {
		REFUSE(LOGL_ERROR, "A group call has 1..%d receivers, not %d.\n", ERMES_GROUP_MAX_MEMBERS, num);
		return -1;
	}
	if (opts->retransmit) {
		REFUSE(LOGL_ERROR, "Retransmission of group calls is not done: send the group call again.\n");
		return -1;
	}
	if (opts->cycle >= 0 || opts->ssn >= 0 || opts->last || opts->at) {
		REFUSE(LOGL_ERROR, "cycle=, ssn=, last= and at= are for individual pages: a group call's stages are timed by its members' batches (§10.3).\n");
		return -1;
	}
	for (i = 0; i < num; i++) {
		if ((members[i] >> ERMES_LA_BITS) || ermes_is_cta(members[i])) {
			REFUSE(LOGL_ERROR, "Group call: 0x%X is not the local address of a receiver.\n", members[i]);
			return -1;
		}
		for (j = 0; j < i; j++) {
			if (members[j] == members[i]) {
				REFUSE(LOGL_ERROR, "Group call: 0x%06X is given twice.\n", members[i]);
				return -1;
			}
		}
	}
	if (ermes_group_fits(members, num) < 0)
		return -1;
	g = calloc(1, sizeof(*g));
	if (!g)
		return -1;
	g->ctap = -1;
	/* the message itself goes to the common temporary address, with the dummy number 00000
	 * (§10.3 third stage); the address is set when the call starts */
	m = new_msg(0, opts, text);
	if (!m) {
		free(g);
		return -1;
	}
	if (m->long_total) {
		REFUSE(LOGL_ERROR, "A group call is not sent as a long message (submessage=): shorten the text or set submessage=0.\n");
		free(m);
		free(g);
		return -1;
	}
	m->page.number = 0;
	/* the members that can take it (their profiles, -3 Table 62); the rest are told apart, the call
	 * goes on for the others (-2 p.25, as for a bad member) */
	for (i = 0, j = 0; i < num; i++) {
		static ermes_msg_t probe;

		probe = *m;
		probe.page.text = probe.text;
		if (profile_check(&probe, opts, members[i], -1) < 0) {
			LOGP(DERMES, LOGL_NOTICE, "Group call: 0x%06X left out.\n", members[i]);
			continue;
		}
		g->member[j++] = members[i];
	}
	if (!j) {
		REFUSE(LOGL_ERROR, "Group call: no member can take the message.\n");
		free(m);
		free(g);
		return -1;
	}
	g->num = num = j;
	members = g->member;
	m->group = g;
	append(queue, m);
	for (i = 0; i < num && len < (int)sizeof(list) - 12; i++)
		len += snprintf(list + len, sizeof(list) - len, "%s0x%06X", i ? " " : "", members[i]);
	LOGP(DERMES, LOGL_NOTICE, "Group call queued for %d receiver(s) %s, %s: %s %s%s%s\n", num, list,
	     ermes_priority_name(m->priority), ermes_category_name(m->page.category),
	     m->text[0] ? "\"" : "", m->text, m->text[0] ? "\"" : "");
	return m->id;
}

void ermes_queue_remove(ermes_queue_t *queue, ermes_msg_t *msg)
{
	ermes_msg_t **mp;

	for (mp = &queue->head; *mp; mp = &(*mp)->next) {
		if (*mp == msg) {
			*mp = msg->next;
			break;
		}
	}
	pages_remove(&msg->entry);
	free(msg->group);
	free(msg);
}

/*
 * Sources: a FIFO or --page line (also the scheduler verification harness)
 */

int ermes_parse_remote(const char *text, const ermes_network_t *net, struct ermes_remote *r)
{
	char buf[128], *w[6] = { NULL }, *save = NULL, *end;
	int n = 0, set, args;
	long v;

	/* up to 5 words: one more than any form has, so that too many is told */
	snprintf(buf, sizeof(buf), "%s", text ? text : "");
	for (w[0] = strtok_r(buf, " ", &save); w[n] && n < 5; w[++n] = strtok_r(NULL, " ", &save))
		;
	memset(r, 0, sizeof(*r));
	if (n < 2)
		goto usage;
	if (!strcasecmp(w[0], "ia"))
		r->ain = ERMES_AIN_REMOTE_IA;
	else if (!strcasecmp(w[0], "pa"))
		r->ain = ERMES_AIN_REMOTE_PA;
	else if (!strcasecmp(w[0], "opid"))
		r->ain = ERMES_AIN_REMOTE_OPID;
	else if (!strcasecmp(w[0], "home"))
		r->ain = ERMES_AIN_REMOTE_HOME;
	else if (!strcasecmp(w[0], "away"))
		r->ain = ERMES_AIN_REMOTE_AWAY;
	else
		goto usage;
	set = (r->ain == ERMES_AIN_REMOTE_HOME || r->ain == ERMES_AIN_REMOTE_AWAY);
	/* F, Table 13: 00 add (for the subsequence sets: replace, note 1), 01 remove, 10 defaults */
	if (!strcasecmp(w[1], set ? "replace" : "add") || (set && !strcasecmp(w[1], "add")))
		r->f = ERMES_REMOTE_F_ADD;
	else if (!strcasecmp(w[1], "remove"))
		r->f = ERMES_REMOTE_F_REMOVE;
	else if (!strcasecmp(w[1], "default"))
		r->f = ERMES_REMOTE_F_DEFAULT;
	else
		goto usage;
	args = n - 2;
	if (r->f == ERMES_REMOTE_F_DEFAULT) {
		/* the fields are not acted on: zeros */
		if (args)
			goto usage;
		return 0;
	}
	if (set && r->f == ERMES_REMOTE_F_REMOVE)
		LOGP(DERMES, LOGL_NOTICE, "Remote programming: remove is meaningless for a subsequence set, the receiver ignores it (ETS 300 133-4 Table 13 note 2); sent as asked.\n");
	switch (r->ain) {
	case ERMES_AIN_REMOTE_IA:
	case ERMES_AIN_REMOTE_PA:
		if (args < 1 || args > 2)
			goto usage;
		v = strtol(w[2], &end, 0);
		if (end == w[2] || *end || v < 0
		 || v > ((r->ain == ERMES_AIN_REMOTE_IA) ? (long)ERMES_CTA_IA - 1 : (1 << ERMES_PA_BITS) - 1)) {
			REFUSE(LOGL_ERROR, "Remote programming: %s %s is not %s.\n", w[0], w[2],
			     (r->ain == ERMES_AIN_REMOTE_IA) ? "an initial address 0..0x3FFFE (18 bits; all ones is the common temporary address)" : "a paging area 0..63");
			return -1;
		}
		r->value = v;
		/* the zone, country and operator: ignored by an ed.2 receiver (Table 14 note 1), part of
		 * the RIC in ed.1 (p.19): ours unless given */
		r->opid = (net->zone << (ERMES_COUNTRY_BITS + ERMES_OPERATOR_BITS)) | (net->country << ERMES_OPERATOR_BITS) | net->operator;
		if (args == 2 && ermes_parse_opid(w[3], &r->opid) < 0) {
			REFUSE(LOGL_ERROR, "Remote programming: %s is not zone-country-operator.\n", w[3]);
			return -1;
		}
		return 0;
	case ERMES_AIN_REMOTE_OPID:
		if (args != 1)
			goto usage;
		if (ermes_parse_opid(w[2], &r->opid) < 0) {
			REFUSE(LOGL_ERROR, "Remote programming: %s is not zone-country-operator.\n", w[2]);
			return -1;
		}
		return 0;
	default:
		if (args != 2)
			goto usage;
		/* SM: subsequence 4 first (§11.3); 00000 would never be addressed */
		if (strlen(w[2]) != ERMES_SM_BITS || strspn(w[2], "01") != ERMES_SM_BITS || !(r->sm = strtol(w[2], NULL, 2))) {
			REFUSE(LOGL_ERROR, "Remote programming: SM %s is not five binary digits, subsequence 4 first, not 00000 (ETS 300 133-4 §11.3).\n", w[2]);
			return -1;
		}
		v = strtol(w[3], &end, 10);
		if (end == w[3] || *end || v < 0 || v > 5) {
			REFUSE(LOGL_ERROR, "Remote programming: %s %s is not 0..5 (Table 19).\n", set && r->ain == ERMES_AIN_REMOTE_HOME ? "HNL" : "ENL", w[3]);
			return -1;
		}
		r->nl = v;
		return 0;
	}
usage:
	REFUSE(LOGL_ERROR, "Remote programming \"%s\": ia add|remove <initial address> [zone-country-operator], pa add|remove <0..63> [zone-country-operator], opid add|remove <zone-country-operator>, home|away replace|remove <SM 5 binary digits> <HNL|ENL 0..5>, or <item> default.\n",
	     text ? text : "");
	return -1;
}

#define GROUP_PREFIX	"tempgroup:"	/* a group call, as flex */

const char *ermes_default_text = "";

/* The receivers of "<address>" or "tempgroup:<address> <address> ...". Their number, or -1 (logged) */
static int parse_receivers(const char *to, uint32_t *members, int *group)
{
	char buf[ERMES_GROUP_MAX_MEMBERS * 16], *tok, *save = NULL;
	uint32_t la;
	int num = 0;

	if (strlen(to) >= sizeof(buf)) {
		REFUSE(LOGL_ERROR, "Address of %d characters is too long.\n", (int)strlen(to));
		return -1;
	}
	snprintf(buf, sizeof(buf), "%s", to);
	*group = !strncasecmp(buf, GROUP_PREFIX, strlen(GROUP_PREFIX));
	/* strtok_r: the checks below may read the book, which tokenizes too */
	for (tok = strtok_r(buf + (*group ? strlen(GROUP_PREFIX) : 0), " ", &save); tok; tok = strtok_r(NULL, " ", &save)) {
		if (num == ERMES_GROUP_MAX_MEMBERS || (!*group && num == 1)) {
			REFUSE(LOGL_ERROR, "Too many addresses in \"%s\" (a group call: tempgroup: and at most %d).\n", to, ERMES_GROUP_MAX_MEMBERS);
			return -1;
		}
		if (ermes_parse_address(tok, &la) < 0) {
			REFUSE(LOGL_ERROR, "Bad address \"%s\": the local address (decimal or 0x hex) or nec-<label code>.\n", tok);
			return -1;
		}
		members[num++] = la;
	}
	if (!num) {
		REFUSE(LOGL_ERROR, "No address in \"%s\".\n", to);
		return -1;
	}
	return num;
}

int ermes_page(const char *to, const char *type, const ermes_page_opts_t *page_opts, const char *text)
{
	ermes_page_opts_t opts = *page_opts;
	uint32_t members[ERMES_GROUP_MAX_MEMBERS];
	int i, num, group;

	if (!sender_head) {
		REFUSE(LOGL_ERROR, "No transmitter.\n");
		return -1;
	}
	num = parse_receivers(to, members, &group);
	if (num < 0)
		return -1;
	if (type && !strcasecmp(type, "lastnum")) {
		/* the latest message number again (-2 §4.3.1.3.3): a header only */
		opts.last_number = 1;
		opts.category = ERMES_CAT_TONE;
		opts.ed2 = 0;
	} else if (type && !strcasecmp(type, "remote")) {
		/* remote programming (-4 §5.5.1.2.2, §10.7): a header and the AIF, no data; the
		 * operator of ia and pa ours (all channels have the same) unless given */
		if (group) {
			REFUSE(LOGL_ERROR, "Remote programming goes to one receiver (tempgroup: is not used for it).\n");
			return -1;
		}
		if (ermes_parse_remote(text, ermes_scheduler_network(), &opts.remote) < 0)
			return -1;
		opts.category = ERMES_CAT_TONE;
		opts.ed2 = 0;
		text = NULL;
	} else if (type && *type && ermes_type_from_name(type, &opts.category, &opts.ed2) < 0) {
		REFUSE(LOGL_ERROR, "Bad type \"%s\": tone, numeric, alpha, transparent, numeric2, alpha2 (edition 2), lastnum or remote.\n", type);
		return -1;
	}
	if (opts.remote.ain && opts.submessage_given) {
		REFUSE(LOGL_ERROR, "Remote programming has no message: submessage= is not used.\n");
		return -1;
	}
	if (opts.last_number && (group || opts.retransmit)) {
		REFUSE(LOGL_ERROR, "lastnum goes to one receiver, without retransmit.\n");
		return -1;
	}
	if (group && opts.external) {
		REFUSE(LOGL_ERROR, "A group call goes to our own receivers: no opid.\n");
		return -1;
	}
	/* a page that no channel may carry would wait for ever (a book change may fix it); a group
	 * call goes to the members that can be reached (-2 p.25) */
	for (i = 0; i < num; i++) {
		const ermes_subscriber_t *s = ermes_book_find(members[i], opts.external ? opts.opid : -1, 0);

		/* -4 §9.2 p.29-30: every receiver has an FSN, and looks only on the channels whose FSI
		 * covers it; with several channels one not in the book can't be placed (user) */
		if (ermes_scheduler_multichannel() && (!s || s->fsn < 0)) {
			REFUSE(group ? LOGL_NOTICE : LOGL_ERROR, "%s: FSN unknown in a multi-channel network: set fsn= in the book (ETS 300 133-4 §9.2)%s.\n",
			     ermes_book_name(members[i], opts.external ? opts.opid : -1), group ? ", left out of the group call" : ", not queued");
			if (!group)
				return -1;
			memmove(members + i, members + i + 1, (num - i - 1) * sizeof(members[0]));
			num--;
			i--;
			continue;
		}
		if (ermes_scheduler_reachable(members[i], opts.external ? opts.opid : -1))
			continue;
		REFUSE(group ? LOGL_NOTICE : LOGL_ERROR, "No channel carries %s: its FSN (book) is not in any channel's FSI%s.\n",
		     ermes_print_address(members[i]), group ? ", left out of the group call" : "");
		if (!group)
			return -1;
		memmove(members + i, members + i + 1, (num - i - 1) * sizeof(members[0]));
		num--;
		i--;
	}
	if (!num) {
		REFUSE(LOGL_ERROR, "No member of the group call can be reached.\n");
		return -1;
	}
	if (!text)
		text = ermes_default_text;
	if (group)
		return ermes_queue_group(&ermes_queue, members, num, &opts, text);
	return ermes_queue_page(&ermes_queue, members[0], &opts, text);
}

int ermes_msg_send(const char *line)
{
	/* as flex and pocsag: address,type,options,message - the message is the rest of the line */
	char buf[ERMES_MAX_TEXT + 512], *field[3] = { NULL, NULL, NULL }, *p;
	ermes_page_opts_t opts = ermes_default_opts;
	uint32_t members[ERMES_GROUP_MAX_MEMBERS];
	int i, group;

	if (strlen(line) >= sizeof(buf)) {
		REFUSE(LOGL_ERROR, "Line of %d bytes is too long (at most %d).\n", (int)strlen(line), (int)sizeof(buf) - 1);
		return -1;
	}
	snprintf(buf, sizeof(buf), "%s", line);
	p = buf;
	for (i = 0; i < 3 && (p = strchr(p, ',')); i++) {
		*p++ = '\0';
		field[i] = p;
	}
	/* type "book": change the receiver's book entry, "number=5 fsn=8" in the options field */
	if (field[0] && !strcasecmp(field[0], "book")) {
		if (!sender_head) {
			REFUSE(LOGL_ERROR, "No transmitter.\n");
			return -1;
		}
		if (parse_receivers(buf, members, &group) < 0)
			return -1;
		if (group) {
			REFUSE(LOGL_ERROR, "book takes one receiver.\n");
			return -1;
		}
		return ermes_book_set(members[0], field[1] ? field[1] : "");
	}
	if (field[1] && ermes_parse_page_opts(field[1], &opts) < 0)
		return -1;
	return ermes_page(buf, field[0], &opts, field[2]);
}

void ermes_queue_flush(ermes_queue_t *queue)
{
	while (queue->head)
		ermes_queue_remove(queue, queue->head);
}
