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
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <unistd.h>
#include <pthread.h>
#include <signal.h>
#include "../liblogging/logging.h"
#include "../libmobile/radio_priority.h"
#include "frame.h"
#include "ssi.h"
#include "book.h"

const char *ermes_book_file = NULL;
const char *ermes_book_old_numbers = NULL;

#define LINE_MAX_LEN	512

static ermes_subscriber_t *book;
static int book_count, book_size;
static int loaded;

/* no profile: no restriction */
static void profile_init(ermes_subscriber_t *s)
{
	s->type = -1;
	s->maxlen = -1;
	s->alert = -1;
	s->priority = -1;
	s->priorities = 0;
	s->umi = -1;
	s->charsets = 0;
	s->edition = 1;
	s->long_messages = 0;
	s->numbering = 1;
}

int ermes_book_numbering_off(const ermes_subscriber_t *s)
{
	return s && !s->numbering && s->edition >= 2 && ermes_network_version >= ERMES_VERSION_ED2;
}

static const char *const type_names[] = { "tone", "numeric", "alpha", "transparent" };

static ermes_subscriber_t *add(uint32_t local_address, int opid)
{
	if (book_count == book_size) {
		int size = book_size ? book_size * 2 : 64;
		ermes_subscriber_t *b = realloc(book, size * sizeof(*b));

		if (!b) {
			LOGP(DERMES, LOGL_ERROR, "No memory for the subscriber book.\n");
			return NULL;
		}
		book = b;
		book_size = size;
	}
	memset(&book[book_count], 0, sizeof(book[0]));
	book[book_count].local_address = local_address;
	book[book_count].opid = opid;
	book[book_count].fsn = -1;
	book[book_count].hnl = -1;
	book[book_count].enl = -1;
	book[book_count].sm = -1;
	book[book_count].esm = -1;
	profile_init(&book[book_count]);
	return &book[book_count++];
}

const char *ermes_book_name(uint32_t local_address, int opid)
{
	static char buf[48];

	if (opid < 0)
		snprintf(buf, sizeof(buf), "0x%06X", local_address);
	else
		snprintf(buf, sizeof(buf), "0x%06X opid=%s", local_address, ermes_opid_str(opid));
	return buf;
}

/* "number=5": one setting of an entry. 0 or -1 */
static int set(ermes_subscriber_t *s, const char *key, const char *val)
{
	char *end;
	long v;

	if (!strcasecmp(key, "number")) {
		v = strtol(val, &end, 10);
		if (end == val || *end || v < 0 || v > (1 << ERMES_MSG_NUMBER_BITS) - 1)
			return -1;
		s->number = v;
		return 0;
	}
	if (!strcasecmp(key, "fsn")) {
		v = strtol(val, &end, 10);
		if (end == val || *end || v < 0 || v >= ERMES_FSN_COUNT)
			return -1;
		s->fsn = v;
		return 0;
	}
	/* a visiting receiver's line: part of the key */
	if (!strcasecmp(key, "opid"))
		return ermes_parse_opid(val, &s->opid);
	/* the profile (-3 Table 62 p.153) */
	if (!strcasecmp(key, "type")) {
		for (v = 0; v < 4; v++) {
			if (!strcasecmp(val, type_names[v])) {
				s->type = v;
				return 0;
			}
		}
		return -1;
	}
	if (!strcasecmp(key, "maxlen") || !strcasecmp(key, "alert") || !strcasecmp(key, "priority")
	 || !strcasecmp(key, "umi")) {
		long max = !strcasecmp(key, "maxlen") ? 65535 : !strcasecmp(key, "alert") ? 7
			 : !strcasecmp(key, "priority") ? 3 : 1;
		long min = (!strcasecmp(key, "maxlen") || !strcasecmp(key, "priority")) ? 1 : 0;

		v = strtol(val, &end, 10);
		if (end == val || *end || v < min || v > max)
			return -1;
		if (!strcasecmp(key, "maxlen"))
			s->maxlen = v;
		else if (!strcasecmp(key, "alert"))
			s->alert = v;
		else if (!strcasecmp(key, "priority"))
			s->priority = v;
		else
			s->umi = v;
		return 0;
	}
	if (!strcasecmp(key, "priorities")) {
		/* the digits of the levels, "23" */
		int mask = 0;

		for (end = (char *)val; *end; end++) {
			if (*end < '1' || *end > '3')
				return -1;
			mask |= 1 << (*end - '0');
		}
		if (!mask)
			return -1;
		s->priorities = mask;
		return 0;
	}
	if (!strcasecmp(key, "charsets")) {
		/* indicators 1..31, "5" or "1,5" */
		uint32_t mask = 0;
		const char *p = val;

		while (*p) {
			v = strtol(p, &end, 10);
			if (end == p || v < 1 || v > 31 || (*end && *end != ','))
				return -1;
			mask |= 1u << v;
			p = *end ? end + 1 : end;
		}
		if (!mask)
			return -1;
		s->charsets = mask;
		return 0;
	}
	if (!strcasecmp(key, "long")) {
		/* it handles long messages (-5 §6.5.1 p.16: optional in a receiver) */
		v = strtol(val, &end, 10);
		if (end == val || *end || v < 0 || v > 1)
			return -1;
		s->long_messages = v;
		return 0;
	}
	if (!strcasecmp(key, "edition")) {
		/* the edition of ETS 300 133-4 it is built to: 2 takes the ed.2 payloads (alpha2,
		 * numeric2) */
		v = strtol(val, &end, 10);
		if (end == val || *end || v < 1 || v > 2)
			return -1;
		s->edition = v;
		return 0;
	}
	if (!strcasecmp(key, "numbering")) {
		/* (ed.2) 0: numbering deactivated, the dummy number 00000 (-4 Table 8 p.19) */
		v = strtol(val, &end, 10);
		if (end == val || *end || v < 0 || v > 1)
			return -1;
		s->numbering = v;
		return 0;
	}
	if (!strcasecmp(key, "lastnum")) {
		v = strtol(val, &end, 10);
		if (end == val || *end || v < 0 || v > 1)
			return -1;
		s->lastnum = v;
		return 0;
	}
	if (!strcasecmp(key, "hnl") || !strcasecmp(key, "enl")) {
		v = strtol(val, &end, 10);
		if (end == val || *end || v < 0 || v > 5)
			return -1;
		if (!strcasecmp(key, "hnl"))
			s->hnl = v;
		else
			s->enl = v;
		return 0;
	}
	if (!strcasecmp(key, "sm") || !strcasecmp(key, "esm")) {
		/* five binary digits, subsequence 4 first (§11.3: "The MSB of SM corresponds to
		 * subsequence number 4"); 00000 would never be addressed: refused */
		if (strlen(val) != ERMES_SM_BITS || strspn(val, "01") != ERMES_SM_BITS)
			return -1;
		v = strtol(val, NULL, 2);
		if (!v)
			return -1;
		if (!strcasecmp(key, "sm"))
			s->sm = v;
		else
			s->esm = v;
		return 0;
	}
	return -1;
}

int ermes_book_active(uint32_t local_address, int opid, int cycle, int ssn)
{
	ermes_subscriber_t *s = ermes_book_find(local_address, opid, 0);
	int level, mask, sm;

	/* ours: HNL, default 0, and SM; a visitor: ENL, default 2 (Table 19), and the SM outside the
	 * home network; SM default 11111 (§11.3) */
	if (opid < 0) {
		level = (s && s->hnl >= 0) ? s->hnl : 0;
		sm = (s && s->sm >= 0) ? s->sm : ERMES_SM_DEFAULT;
	} else {
		level = (s && s->enl >= 0) ? s->enl : 2;
		sm = (s && s->esm >= 0) ? s->esm : ERMES_SM_DEFAULT;
	}
	if (ssn >= 0 && !((sm >> ssn) & 1))
		return 0;
	if (cycle < 0)
		return 1;
	mask = (1 << level) - 1;
	return (cycle & mask) == (int)((local_address >> ERMES_BATCH_BITS) & mask);
}

/* "number=5 fsn=8" for one receiver while running (FIFO type "book"); none: just log the entry.
 * All or nothing; saved. 0 or -1 */
int ermes_book_set(uint32_t local_address, const char *settings)
{
	ermes_subscriber_t *s, copy;
	char buf[256], *tok, *save, *eq;

	if (strlen(settings) >= sizeof(buf)) {
		LOGP(DERMES, LOGL_ERROR, "Book settings too long.\n");
		return -1;
	}
	strcpy(buf, settings);
	/* the line is chosen by opid= (a visiting receiver) or is ours */
	memset(&copy, 0, sizeof(copy));
	copy.opid = -1;
	for (tok = strtok_r(buf, " \t\r\n", &save); tok; tok = strtok_r(NULL, " \t\r\n", &save)) {
		if (strncasecmp(tok, "opid=", 5))
			continue;
		if (ermes_parse_opid(tok + 5, &copy.opid) < 0) {
			LOGP(DERMES, LOGL_ERROR, "Bad book setting %s (zone-country-operator).\n", tok);
			return -1;
		}
	}
	strcpy(buf, settings);
	/* checked on a copy: a refused line adds or changes nothing */
	s = ermes_book_find(local_address, copy.opid, 0);
	if (s)
		copy = *s;
	else {
		copy.local_address = local_address;
		copy.fsn = -1;
		copy.hnl = copy.enl = -1;
		copy.sm = copy.esm = -1;
		profile_init(&copy);
	}
	for (tok = strtok_r(buf, " \t\r\n", &save); tok; tok = strtok_r(NULL, " \t\r\n", &save)) {
		eq = strchr(tok, '=');
		if (!eq) {
			LOGP(DERMES, LOGL_ERROR, "Book setting \"%s\" is not key=value (number, fsn, hnl, enl, sm, esm, lastnum, type, maxlen, alert, priority, priorities, umi, charsets, edition, long, numbering, opid).\n", tok);
			return -1;
		}
		*eq = '\0';
		if (set(&copy, tok, eq + 1) < 0) {
			LOGP(DERMES, LOGL_ERROR, "Bad book setting %s=%s (number 0..31, fsn 0..15, hnl/enl 0..5, sm/esm 5 binary digits not 00000, lastnum 0..1, type tone|numeric|alpha|transparent, maxlen 1..65535, alert 0..7, priority 1..3, priorities e.g. 23, umi 0..1, charsets e.g. 5 or 1,5, edition 1..2, long 0..1, numbering 0..1).\n", tok, eq + 1);
			return -1;
		}
	}
	if (!s)
		s = ermes_book_find(local_address, copy.opid, 1);
	if (!s)
		return -1;
	*s = copy;
	ermes_book_changed();
	if (s->fsn >= 0)
		LOGP(DERMES, LOGL_NOTICE, "Book: %s number=%d fsn=%d\n", ermes_book_name(s->local_address, s->opid), s->number, s->fsn);
	else
		LOGP(DERMES, LOGL_NOTICE, "Book: %s number=%d (fsn not known)\n", ermes_book_name(s->local_address, s->opid), s->number);
	return 0;
}

/* one line of the book, or of an old numbers file ("<address hex> <number>") */
static void parse_line(char *line, const char *file, int lineno)
{
	char *p, *tok, *val, *save = NULL;
	ermes_subscriber_t *s, copy;
	uint32_t la;

	p = strchr(line, '#');
	if (p)
		*p = '\0';
	tok = strtok_r(line, " \t\r\n", &save);
	if (!tok)
		return;
	if (ermes_parse_address(tok, &la) < 0) {
		LOGP(DERMES, LOGL_ERROR, "%s:%d: \"%s\" is not a local address, line ignored.\n", file, lineno, tok);
		return;
	}
	/* the whole line first: opid= is part of the key */
	memset(&copy, 0, sizeof(copy));
	copy.opid = -1;
	copy.fsn = -1;
	copy.hnl = copy.enl = -1;
	copy.sm = copy.esm = -1;
	profile_init(&copy);
	while ((tok = strtok_r(NULL, " \t\r\n", &save))) {
		val = strchr(tok, '=');
		if (!val) {
			/* old numbers file: the bare number */
			if (set(&copy, "number", tok) < 0)
				LOGP(DERMES, LOGL_ERROR, "%s:%d: \"%s\" is not key=value, ignored.\n", file, lineno, tok);
			continue;
		}
		*val++ = '\0';
		if (set(&copy, tok, val) < 0)
			LOGP(DERMES, LOGL_ERROR, "%s:%d: \"%s=%s\" is not known or out of range, ignored.\n", file, lineno, tok, val);
	}
	s = ermes_book_find(la, copy.opid, 1);
	if (!s)
		return;
	copy.local_address = la;
	*s = copy;
}

static int load_file(const char *file)
{
	char line[LINE_MAX_LEN];
	int lineno = 0;
	FILE *fp;

	fp = fopen(file, "r");
	if (!fp)
		return -1;
	while (fgets(line, sizeof(line), fp))
		parse_line(line, file, ++lineno);
	fclose(fp);
	return 0;
}

static void load(void)
{
	if (loaded)
		return;
	loaded = 1;
	if (!ermes_book_file)
		return;
	if (load_file(ermes_book_file) == 0) {
		LOGP(DERMES, LOGL_INFO, "Subscriber book '%s': %d receiver(s).\n", ermes_book_file, book_count);
		return;
	}
	/* no book yet: take the message numbers of an earlier version over */
	if (ermes_book_old_numbers && load_file(ermes_book_old_numbers) == 0) {
		LOGP(DERMES, LOGL_NOTICE, "Message numbers of %d receiver(s) taken over from '%s' into the subscriber book '%s'.\n",
		     book_count, ermes_book_old_numbers, ermes_book_file);
		ermes_book_changed();
	}
}

ermes_subscriber_t *ermes_book_find(uint32_t local_address, int opid, int create)
{
	int i;

	load();
	for (i = 0; i < book_count; i++) {
		if (book[i].local_address == local_address && book[i].opid == opid)
			return &book[i];
	}
	return create ? add(local_address, opid) : NULL;
}

ermes_subscriber_t *ermes_book_entry(int i)
{
	load();
	return (i >= 0 && i < book_count) ? &book[i] : NULL;
}

enum ermes_book_save_mode ermes_book_save_mode = ERMES_BOOK_SAVE_DELAYED;
static int dirty;
static double last_save = -1e9;

void ermes_book_changed(void)
{
	dirty = 1;
}

/* The delayed save runs in a thread of its own: the file's fsync waits for the disk (6-11 ms
 * measured in the main loop on the B210 loopback, up to 20 ms while files are written; most
 * likely the 82 ms pass seen on air during parallel builds), and the main loop that called it feeds
 * the TX buffer (~48 ms). The main loop makes the text (a copy of the book, cheap) and hands it
 * over; the thread writes it, at normal priority; its result is logged by the main loop. */
static struct {
	pthread_t	thread;
	int		running;	/* a thread to join */
	volatile int	done;		/* it has finished: rc and why are set */
	int		rc, err;
	char		*text;
	size_t		len;
} saver;

static int book_text(char **text, size_t *len);
static int book_write(const char *text, size_t len, int *err);

static void *saver_main(void *arg)
{
	(void)arg;
	/* not the radio's priority (a thread inherits its creator's); a nice the user gave the
	 * process (positive) is kept */
	radio_priority_normal();
	saver.rc = book_write(saver.text, saver.len, &saver.err);
	__sync_synchronize();
	saver.done = 1;
	return NULL;
}

static void saver_reap(int wait)
{
	if (!saver.running || (!wait && !saver.done))
		return;
	pthread_join(saver.thread, NULL);
	saver.running = 0;
	free(saver.text);
	saver.text = NULL;
	if (saver.rc < 0) {
		LOGP(DERMES, LOGL_ERROR, "Cannot write the subscriber book '%s' (%s); the old one is kept.\n",
		     ermes_book_file, strerror(saver.err));
		dirty = 1;	/* again at the next tick */
	}
}

void ermes_book_tick(double now)
{
	sigset_t all, old;
	int rc;

	saver_reap(0);
	if (!dirty || ermes_book_save_mode != ERMES_BOOK_SAVE_DELAYED || now - last_save < ERMES_BOOK_SAVE_DELAY_S)
		return;
	if (saver.running || !ermes_book_file)
		return;	/* the last save still writing: at a later tick */
	last_save = now;
	if (book_text(&saver.text, &saver.len) < 0)
		return;
	saver.done = 0;
	dirty = 0;	/* changes from now on: the next save */
	/* signals go to the main thread (its handlers set the quit flag) */
	sigfillset(&all);
	pthread_sigmask(SIG_BLOCK, &all, &old);
	rc = pthread_create(&saver.thread, NULL, saver_main, NULL);
	pthread_sigmask(SIG_SETMASK, &old, NULL);
	if (rc) {
		/* no thread: written here, as before */
		free(saver.text);
		saver.text = NULL;
		dirty = 1;
		ermes_book_save();
		return;
	}
	saver.running = 1;
}

void ermes_book_exit(void)
{
	saver_reap(1);
	if (dirty && ermes_book_save_mode != ERMES_BOOK_SAVE_OFF)
		ermes_book_save();
}

int ermes_book_save(void)
{
	char *text;
	size_t len;
	int rc, err = 0;

	if (!ermes_book_file)
		return 0;
	saver_reap(1);
	if (book_text(&text, &len) < 0)
		return -1;
	rc = book_write(text, len, &err);
	free(text);
	if (rc < 0) {
		LOGP(DERMES, LOGL_ERROR, "Cannot write the subscriber book '%s' (%s); the old one is kept.\n",
		     ermes_book_file, strerror(err));
		return -1;
	}
	dirty = 0;
	return 0;
}

/* a crash or a full disk while writing leaves the old book: the new one is written beside it
 * and renamed over it (rename is atomic in a directory). 0 or -1, *err the errno */
static int book_write(const char *text, size_t len, int *err)
{
	char tmp[1024];
	FILE *fp;
	int rc;

	snprintf(tmp, sizeof(tmp), "%s.tmp", ermes_book_file);
	fp = fopen(tmp, "w");
	if (!fp) {
		*err = errno;
		return -1;
	}
	rc = (fwrite(text, 1, len, fp) != len || fflush(fp) || fsync(fileno(fp))) ? -1 : 0;
	*err = errno;
	if (fclose(fp) && !rc) {
		rc = -1;
		*err = errno;
	}
	if (!rc && rename(tmp, ermes_book_file) < 0) {
		rc = -1;
		*err = errno;
	}
	if (rc < 0)
		unlink(tmp);
	return rc;
}

/* the book as its file says it, in memory (malloc'd). 0 or -1 (logged) */
static int book_text(char **text, size_t *len)
{
	FILE *fp;
	int i;

	*text = NULL;
	*len = 0;
	fp = open_memstream(text, len);
	if (!fp) {
		LOGP(DERMES, LOGL_ERROR, "No memory for the subscriber book's text.\n");
		return -1;
	}
	fprintf(fp, "# ERMES subscriber book: one receiver per line, <local address> key=value ...\n");
	fprintf(fp, "# number = last message number sent (1..31), fsn = frequency subset number (0..15,\n");
	fprintf(fp, "# missing: not known), opid = home operator of a visiting receiver (missing: ours).\n");
	fprintf(fp, "# Rewritten by the program.\n");
	for (i = 0; i < book_count; i++) {
		fprintf(fp, "%s number=%d", ermes_book_name(book[i].local_address, book[i].opid), book[i].number);
		if (book[i].fsn >= 0)
			fprintf(fp, " fsn=%d", book[i].fsn);
		if (book[i].hnl >= 0)
			fprintf(fp, " hnl=%d", book[i].hnl);
		if (book[i].enl >= 0)
			fprintf(fp, " enl=%d", book[i].enl);
		if (book[i].sm >= 0)
			fprintf(fp, " sm=%d%d%d%d%d", (book[i].sm >> 4) & 1, (book[i].sm >> 3) & 1,
				(book[i].sm >> 2) & 1, (book[i].sm >> 1) & 1, book[i].sm & 1);
		if (book[i].esm >= 0)
			fprintf(fp, " esm=%d%d%d%d%d", (book[i].esm >> 4) & 1, (book[i].esm >> 3) & 1,
				(book[i].esm >> 2) & 1, (book[i].esm >> 1) & 1, book[i].esm & 1);
		if (book[i].lastnum)
			fprintf(fp, " lastnum=1");
		if (book[i].type >= 0)
			fprintf(fp, " type=%s", type_names[book[i].type]);
		if (book[i].maxlen >= 0)
			fprintf(fp, " maxlen=%d", book[i].maxlen);
		if (book[i].alert >= 0)
			fprintf(fp, " alert=%d", book[i].alert);
		if (book[i].priority >= 0)
			fprintf(fp, " priority=%d", book[i].priority);
		if (book[i].priorities) {
			int p;

			fprintf(fp, " priorities=");
			for (p = 1; p <= 3; p++) {
				if (book[i].priorities & (1 << p))
					fprintf(fp, "%d", p);
			}
		}
		if (book[i].umi >= 0)
			fprintf(fp, " umi=%d", book[i].umi);
		if (book[i].charsets) {
			int c, first = 1;

			fprintf(fp, " charsets=");
			for (c = 1; c < 32; c++) {
				if (book[i].charsets & (1u << c)) {
					fprintf(fp, "%s%d", first ? "" : ",", c);
					first = 0;
				}
			}
		}
		if (book[i].edition == 2)
			fprintf(fp, " edition=2");
		if (book[i].long_messages)
			fprintf(fp, " long=1");
		if (!book[i].numbering)
			fprintf(fp, " numbering=0");
		fprintf(fp, "\n");
	}
	if (fclose(fp)) {
		free(*text);
		*text = NULL;
		LOGP(DERMES, LOGL_ERROR, "No memory for the subscriber book's text.\n");
		return -1;
	}
	return 0;
}
