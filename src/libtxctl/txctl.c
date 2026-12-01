/* Transmitter keying: batches, live keying, files played once, schedules (txctl.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <stddef.h>
#include "txctl.h"

static const char *const longs[] = { "trim", "extend", NULL };

const setting_t txctl_settings[] = {
	{ "always", SETTING_BOOL, offsetof(txctl_cfg_t, always), 0, 0, 0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "the carrier on all the time with the live audio (off: only batches)", NULL },
	{ "batch", SETTING_DOUBLE, offsetof(txctl_cfg_t, batch_s), 10.0, 1.0, 3600.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " s", "a batch's length; a key moves the end to now plus this", NULL },
	{ "gap", SETTING_DOUBLE, offsetof(txctl_cfg_t, gap_s), 0.0, 0.0, 3600.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " s", "the pause between batches (0: back to back)", NULL },
	{ "long", SETTING_ENUM, offsetof(txctl_cfg_t, longer), TXCTL_LONG_TRIM, 0, 0, longs, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "a file longer than a batch: trim (cut at the batch's end) or extend (the batch as long as the file)", NULL },
	{ NULL, 0, 0, 0, 0, 0, NULL, NULL, 0, 0, NULL, NULL, NULL },
};

void txctl_cfg_defaults(txctl_cfg_t *c)
{
	memset(c, 0, sizeof(*c));
	settings_defaults(txctl_settings, c);
}

int txctl_cfg_check(const txctl_cfg_t *c, const char **bad)
{
	const char *b = NULL;

	if (!(c->batch_s >= 1.0 && c->batch_s <= 3600.0))
		b = "batch";
	else if (!(c->gap_s >= 0.0 && c->gap_s <= 3600.0))
		b = "gap";
	else if (c->longer != TXCTL_LONG_TRIM && c->longer != TXCTL_LONG_EXTEND)
		b = "long";
	if (bad)
		*bad = b;
	return b ? -EINVAL : 0;
}

static void update_status(txctl_t *t);

/* a change: the counter, and the computed fields current */
static void bump(txctl_t *t)
{
	t->st.seq++;
	update_status(t);
}

static int64_t secs(const txctl_t *t, double s)
{
	return (int64_t)llround(s * t->rate);
}

void txctl_init(txctl_t *t, double rate)
{
	memset(t, 0, sizeof(*t));
	t->rate = rate;
	txctl_cfg_defaults(&t->cfg);
	t->st.state = TXCTL_IDLE;
	t->st.left = -1;
	t->st.next_at = -1;
}

int txctl_apply(txctl_t *t, const txctl_cfg_t *c)
{
	int rc = txctl_cfg_check(c, NULL);

	if (rc < 0)
		return rc;
	/* key on / off and the rest take effect at the next block; a running batch keeps its
	 * start, its limit follows the new length */
	if (c->batch_s != t->cfg.batch_s && t->st.state == TXCTL_ON)
		t->batch_limit = t->batch_start + secs(t, c->batch_s);
	t->cfg = *c;
	bump(t);
	return 0;
}

void txctl_get_cfg(const txctl_t *t, txctl_cfg_t *c)
{
	*c = t->cfg;
}

static void update_status(txctl_t *t)
{
	txctl_status_t *s = &t->st;
	int i;

	s->queued = t->nq;
	s->next_at = -1;
	for (i = 0; i < t->nq; i++)
		if (t->q[i].at >= 0 && (s->next_at < 0 || t->q[i].at < s->next_at))
			s->next_at = t->q[i].at;
	if (s->state == TXCTL_ON) {
		int64_t end = (t->live_until > t->batch_limit) ? t->live_until : t->batch_limit;

		if (s->src == TXCTL_SRC_FILE && t->file_until > end)
			end = t->file_until;
		s->left = end - s->now;
		if (s->left < 0)
			s->left = 0;
	} else
		s->left = -1;
}

void txctl_get_status(const txctl_t *t, txctl_status_t *s)
{
	*s = t->st;
}

void txctl_reset(txctl_t *t)
{
	if (t->st.src == TXCTL_SRC_FILE)
		t->was_file = 1;	/* closed at the next step */
	t->nq = 0;
	t->live_until = 0;
	t->file_until = 0;
	t->tail_asked = 0;
	t->gap_until = 0;
	if (t->st.keyed)
		t->st.since = t->st.now;
	t->st.state = TXCTL_IDLE;
	t->st.keyed = 0;
	t->st.src = TXCTL_SRC_NONE;
	t->st.file[0] = '\0';
	bump(t);
}

void txctl_reset_counters(txctl_t *t)
{
	t->st.batches = t->st.files = t->st.trimmed = t->st.dropped = 0;
	bump(t);
}

int txctl_key(txctl_t *t)
{
	int64_t from = t->st.now;

	if (t->cfg.always)
		return 0;	/* on all the time already */
	/* in the gap: the batch starts after it, live for a batch from there */
	if (t->st.state == TXCTL_GAP && t->gap_until > from)
		from = t->gap_until;
	/* in the tail: the next batch (after the tail and the gap) */
	if (t->st.state == TXCTL_TAIL) {
		from = (t->tail_until > from) ? t->tail_until : from;
		from += secs(t, t->cfg.gap_s);
	}
	t->live_until = from + secs(t, t->cfg.batch_s);
	bump(t);
	return 0;
}

int txctl_unkey(txctl_t *t)
{
	t->live_until = 0;
	if (t->st.state == TXCTL_ON) {
		/* the batch ends at the next step: no file goes on, none starts */
		t->batch_limit = t->st.now;
		if (t->st.src == TXCTL_SRC_FILE)
			t->file_until = t->st.now;
	}
	bump(t);
	return 0;
}

static int enqueue(txctl_t *t, int file, const char *name, int64_t at, int64_t len, double gain)
{
	txctl_item_t *it;

	if (len <= 0 || !(gain >= 0.0))
		return -EINVAL;
	if (file && (!name || !*name || strlen(name) >= TXCTL_NAME_MAX))
		return -EINVAL;
	if (t->nq >= TXCTL_QUEUE_MAX)
		return -ENOSPC;
	it = &t->q[t->nq++];
	memset(it, 0, sizeof(*it));
	it->file = file;
	if (file)
		snprintf(it->name, sizeof(it->name), "%s", name);
	it->at = at;
	it->len = len;
	it->gain = gain;
	it->id = ++t->next_id;
	bump(t);
	return 0;
}

int txctl_play(txctl_t *t, const char *name, int64_t len, double gain)
{
	return enqueue(t, 1, name, -1, len, gain);
}

int txctl_schedule(txctl_t *t, int64_t at, int64_t len, const char *name, int64_t file_len, double gain)
{
	if (at < 0)
		return -EINVAL;
	if (name) {
		if (file_len <= 0)
			return -EINVAL;
		if (len <= 0 || len > file_len)
			len = file_len;
		return enqueue(t, 1, name, at, len, gain);
	}
	return enqueue(t, 0, NULL, at, len, 1.0);
}

int txctl_clear(txctl_t *t)
{
	t->nq = 0;
	bump(t);
	return 0;
}

static void dequeue(txctl_t *t, int i)
{
	memmove(&t->q[i], &t->q[i + 1], (t->nq - i - 1) * sizeof(t->q[0]));
	t->nq--;
}

/* the first item that may start now (FIFO; a scheduled one from its time), -1 none */
static int eligible(const txctl_t *t)
{
	int i;

	for (i = 0; i < t->nq; i++)
		if (t->q[i].at < 0 || t->q[i].at <= t->st.now)
			return i;
	return -1;
}

static void carrier(txctl_t *t, int on, txctl_out_t *o)
{
	if (on && !t->st.keyed)
		o->keyup = 1;
	if (on != t->st.keyed) {
		t->st.keyed = on;
		t->st.since = t->st.now;
		bump(t);
	}
}

static void set_src(txctl_t *t, int src)
{
	if (t->st.src != src) {
		t->st.src = src;
		bump(t);
	}
}

/* a file ends (played out, cut or failed) */
static void file_end(txctl_t *t, txctl_out_t *o)
{
	if (t->st.src == TXCTL_SRC_FILE || t->was_file) {
		o->close = 1;
		t->was_file = 0;
		t->st.file[0] = '\0';
		set_src(t, TXCTL_SRC_NONE);
	}
}

/* within a batch (or key=on): start the next item if it may; 1 started a file */
static int next_item(txctl_t *t, txctl_out_t *o, int first)
{
	int i = eligible(t);
	txctl_item_t *it;
	int64_t now = t->st.now, limit, len;

	if (i < 0)
		return 0;
	it = &t->q[i];
	if (!it->file) {
		/* live audio for its length (from now) */
		if (now + it->len > t->live_until)
			t->live_until = now + it->len;
		dequeue(t, i);
		bump(t);
		return 0;
	}
	len = it->len;
	if (t->st.state == TXCTL_ON) {
		limit = (t->live_until > t->batch_limit) ? t->live_until : t->batch_limit;
		if (now + len > limit) {
			/* longer than a whole batch: only as the batch's first item */
			if (!first || len <= limit - t->batch_start)
				return 0;	/* waits for the next batch */
			if (t->cfg.longer == TXCTL_LONG_TRIM) {
				len = limit - now;
				t->st.trimmed++;
			}
		}
	}
	snprintf(t->st.file, sizeof(t->st.file), "%s", it->name);
	o->open = 1;
	o->name = t->st.file;
	o->file_len = len;
	o->file_gain = it->gain;
	t->file_until = now + len;
	t->st.files++;
	dequeue(t, i);
	set_src(t, TXCTL_SRC_FILE);
	return 1;
}

static void start_tail(txctl_t *t, txctl_out_t *o)
{
	file_end(t, o);
	t->st.state = TXCTL_TAIL;
	t->tail_asked = 1;
	t->tail_until = t->st.now;
	o->tail = 1;
	set_src(t, TXCTL_SRC_NONE);
	bump(t);
}

void txctl_step(txctl_t *t, int n, txctl_out_t *o)
{
	int64_t now = t->st.now;
	int pass;

	memset(o, 0, sizeof(*o));
	t->blk = now;
	if (t->was_file && t->st.src != TXCTL_SRC_FILE)
		file_end(t, o);
	/* a file played out (or cut) */
	if (t->st.src == TXCTL_SRC_FILE && now >= t->file_until)
		file_end(t, o);

	for (pass = 0; pass < 4; pass++) {
		switch (t->st.state) {
		case TXCTL_GAP:
			if (now < t->gap_until)
				goto done;
			t->st.state = TXCTL_IDLE;
			bump(t);
			/* fall through */
		case TXCTL_IDLE:
			if (t->cfg.always) {
				t->st.state = TXCTL_CONT;
				bump(t);
				continue;
			}
			if (t->live_until > now || eligible(t) >= 0) {
				t->st.state = TXCTL_ON;
				t->batch_start = now;
				t->batch_limit = now + secs(t, t->cfg.batch_s);
				t->st.batches++;
				bump(t);
				carrier(t, 1, o);
				/* live items move live_until; then a file as the batch's first item (it
				 * always starts: trimmed or not) */
				while (eligible(t) >= 0 && !t->q[eligible(t)].file)
					next_item(t, o, 1);
				if (!next_item(t, o, 1)) {
					if (now < t->live_until)
						set_src(t, TXCTL_SRC_LIVE);
					else
						start_tail(t, o);
				}
				goto done;
			}
			carrier(t, 0, o);
			set_src(t, TXCTL_SRC_NONE);
			goto done;
		case TXCTL_CONT:
			if (!t->cfg.always) {
				/* back to batches: this one ends */
				t->st.state = TXCTL_ON;
				t->batch_start = t->batch_limit = now;
				continue;
			}
			carrier(t, 1, o);
			if (t->st.src != TXCTL_SRC_FILE) {
				while (eligible(t) >= 0 && !t->q[eligible(t)].file)
					next_item(t, o, 0);	/* live items: live is on anyway */
				if (!next_item(t, o, 0))
					set_src(t, TXCTL_SRC_LIVE);
			}
			goto done;
		case TXCTL_ON:
			if (t->st.src == TXCTL_SRC_FILE)
				goto done;	/* plays on */
			/* the next items in turn (a live item only moves live_until) */
			{
				int k;

				for (k = 0; k < 4 && eligible(t) >= 0 && !t->q[eligible(t)].file; k++)
					next_item(t, o, 0);
			}
			if (now < ((t->live_until > t->batch_limit) ? t->live_until : t->batch_limit) && next_item(t, o, 0))
				goto done;
			if (now < t->live_until) {
				set_src(t, TXCTL_SRC_LIVE);
				goto done;
			}
			start_tail(t, o);
			goto done;
		case TXCTL_TAIL:
			if (t->tail_asked) {
				/* txctl_tail() was not called: no tail */
				t->tail_asked = 0;
				t->tail_until = now;
			}
			if (now < t->tail_until)
				goto done;
			t->st.state = TXCTL_GAP;
			t->gap_until = now + secs(t, t->cfg.gap_s);
			carrier(t, 0, o);
			bump(t);
			/* the carrier off for this block at least: a new batch starts with the next */
			goto done;
		}
	}
done:
	o->carrier = t->st.keyed;
	o->src = t->st.src;
	t->st.now = now + n;
	update_status(t);
}

int txctl_tail(txctl_t *t, int64_t len)
{
	if (t->st.state != TXCTL_TAIL || !t->tail_asked)
		return t->st.keyed;
	t->tail_asked = 0;
	if (len <= 0) {
		/* no tail: the carrier off with this block */
		t->st.state = TXCTL_GAP;
		t->gap_until = t->blk + secs(t, t->cfg.gap_s);
		t->st.keyed = 0;
		t->st.since = t->blk;
		bump(t);
		return 0;
	}
	t->tail_until = t->blk + len;
	bump(t);
	return 1;
}

void txctl_file_failed(txctl_t *t)
{
	if (t->st.src != TXCTL_SRC_FILE)
		return;
	t->st.dropped++;
	t->file_until = t->st.now;	/* ends at the next step */
	bump(t);
}

int txctl_parse_when(const char *text, double now_unix, double *in_s)
{
	char *end;
	double v;
	struct tm tm;
	time_t now_t = (time_t)floor(now_unix), at;
	int h, m, s = 0, y, mo, d, n;

	if (!text || !*text)
		return -EINVAL;
	if (text[0] == '+') {
		v = strtod(text + 1, &end);
		if (end == text + 1 || *end || !(v >= 0.0))
			return -EINVAL;
		*in_s = v;
		return 0;
	}
	if (text[0] == '@') {
		v = strtod(text + 1, &end);
		if (end == text + 1 || *end || isnan(v))
			return -EINVAL;
		if (v < now_unix)
			return -ERANGE;
		*in_s = v - now_unix;
		return 0;
	}
	localtime_r(&now_t, &tm);
	if (sscanf(text, "%d-%d-%dT%d:%d%n", &y, &mo, &d, &h, &m, &n) == 5) {
		if (text[n] == ':' && sscanf(text + n + 1, "%d", &s) != 1)
			return -EINVAL;
		tm.tm_year = y - 1900;
		tm.tm_mon = mo - 1;
		tm.tm_mday = d;
	} else if (sscanf(text, "%d:%d%n", &h, &m, &n) == 2) {
		if (text[n] == ':' && sscanf(text + n + 1, "%d", &s) != 1)
			return -EINVAL;
	} else
		return -EINVAL;
	if (h < 0 || h > 23 || m < 0 || m > 59 || s < 0 || s > 60)
		return -EINVAL;
	tm.tm_hour = h;
	tm.tm_min = m;
	tm.tm_sec = s;
	tm.tm_isdst = -1;
	at = mktime(&tm);
	if (at == (time_t)-1)
		return -EINVAL;
	if ((double)at < now_unix) {
		if (strchr(text, 'T'))
			return -ERANGE;
		/* a time of day passed today: tomorrow's */
		tm.tm_mday++;
		tm.tm_isdst = -1;
		at = mktime(&tm);
	}
	*in_s = (double)at - now_unix;
	if (*in_s < 0.0)
		*in_s = 0.0;
	return 0;
}
