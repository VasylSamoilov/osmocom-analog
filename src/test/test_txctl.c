/* libtxctl: batches, live keying, files once, trim / extend, gap, tail, schedule, key=on */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "../libtxctl/txctl.h"

#define RATE	1000.0	/* samples per second: 1 sample = 1 ms */
#define BLK	10	/* a block: 10 ms */
#define TAIL	150	/* the tail the caller gives (ms) */

static int fails, checks;

static void check(int ok, const char *what)
{
	checks++;
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* what happened, in ms (-1: not) */
typedef struct ev {
	long on[8], off[8], tail[8], open[8], close[8];
	int non, noff, ntail, nopen, nclose;
	long live_ms, file_ms, carrier_ms;	/* time in each */
} ev_t;

static void run(txctl_t *t, long until_ms, ev_t *e, int give_tail)
{
	while (t->st.now < until_ms) {
		txctl_out_t o;
		long now = (long)t->st.now;

		txctl_step(t, BLK, &o);
		if (o.close && e->nclose < 8)
			e->close[e->nclose++] = now;
		if (o.open && e->nopen < 8)
			e->open[e->nopen++] = now;
		if (o.keyup && e->non < 8)
			e->on[e->non++] = now;
		if (o.tail) {
			if (e->ntail < 8)
				e->tail[e->ntail++] = now;
			txctl_tail(t, give_tail ? TAIL : 0);
		}
		if (o.carrier || t->st.keyed)
			e->carrier_ms += BLK;
		if (t->st.src == TXCTL_SRC_LIVE)
			e->live_ms += BLK;
		if (t->st.src == TXCTL_SRC_FILE)
			e->file_ms += BLK;
		if (!t->st.keyed && e->non > e->noff && e->noff < 8)
			e->off[e->noff++] = now;
	}
}

static int play(txctl_t *t, const char *name, int64_t len)
{
	return txctl_play(t, name, len, 1.0);
}

static int sched(txctl_t *t, int64_t at, int64_t len, const char *name, int64_t file_len)
{
	return txctl_schedule(t, at, len, name, file_len, 1.0);
}

static void fresh(txctl_t *t, ev_t *e, double batch, double gap, int longer, int key)
{
	txctl_cfg_t c;

	txctl_init(t, RATE);
	txctl_cfg_defaults(&c);
	c.batch_s = batch;
	c.gap_s = gap;
	c.longer = longer;
	c.always = key;
	txctl_apply(t, &c);
	memset(e, 0, sizeof(*e));
}

int main(void)
{
	txctl_t t;
	ev_t e;
	txctl_cfg_t c;
	char line[160];
	double in;

	/* defaults: off until keyed */
	fresh(&t, &e, 10, 0, TXCTL_LONG_TRIM, 0);
	run(&t, 2000, &e, 1);
	check(e.non == 0 && e.carrier_ms == 0, "idle: the carrier stays off");

	/* key: live for a batch; a second key before the close moves the end to it plus a batch */
	fresh(&t, &e, 5, 0, TXCTL_LONG_TRIM, 0);
	txctl_key(&t);
	run(&t, 3000, &e, 1);
	txctl_key(&t);
	run(&t, 12000, &e, 1);
	snprintf(line, sizeof(line), "key at 0 and 3 s, batch 5 s: on at %ld, tail at %ld, off at %ld ms (8000, 8150)", e.on[0], e.tail[0], e.off[0]);
	check(e.non == 1 && e.on[0] == 0 && e.tail[0] == 8000 && e.off[0] == 8150 && e.ntail == 1, line);
	check(e.live_ms == 8000, "live audio for the whole batch, none in the tail");

	/* without a tail given: the carrier off at the batch's end */
	fresh(&t, &e, 5, 0, TXCTL_LONG_TRIM, 0);
	txctl_key(&t);
	run(&t, 8000, &e, 0);
	snprintf(line, sizeof(line), "no tail (no CTCSS / DCS): off at %ld ms (5000)", e.off[0]);
	check(e.off[0] == 5000, line);

	/* a file: played once, then the tail and off */
	fresh(&t, &e, 5, 0, TXCTL_LONG_TRIM, 0);
	play(&t,"a.wav", 3000);
	run(&t, 6000, &e, 1);
	snprintf(line, sizeof(line), "play 3 s: open at %ld, close at %ld, tail at %ld, off at %ld ms", e.open[0], e.close[0], e.tail[0], e.off[0]);
	check(e.open[0] == 0 && e.close[0] == 3000 && e.tail[0] == 3000 && e.off[0] == 3150 && e.file_ms == 3000 && e.live_ms == 0, line);

	/* two files 3 s + 3 s in batches of 5 s: the second does not fit, waits for the next batch
	 * (back to back: the carrier off for one block) */
	fresh(&t, &e, 5, 0, TXCTL_LONG_TRIM, 0);
	play(&t,"a.wav", 3000);
	play(&t,"b.wav", 3000);
	run(&t, 9000, &e, 1);
	snprintf(line, sizeof(line), "3 s + 3 s, batch 5 s: batches at %ld and %ld ms, off at %ld and %ld", e.on[0], e.on[1], e.off[0], e.off[1]);
	check(e.non == 2 && e.on[1] == 3160 && e.off[0] == 3150 && e.off[1] == 6310 && t.st.batches == 2, line);

	/* two files 2 s + 2 s in a batch of 5 s: one batch */
	fresh(&t, &e, 5, 0, TXCTL_LONG_TRIM, 0);
	play(&t,"a.wav", 2000);
	play(&t,"b.wav", 2000);
	run(&t, 6000, &e, 1);
	snprintf(line, sizeof(line), "2 s + 2 s, batch 5 s: one batch, opens at %ld, %ld, tail at %ld", e.open[0], e.open[1], e.tail[0]);
	check(e.non == 1 && e.open[1] == 2000 && e.tail[0] == 4000 && e.nclose == 2, line);

	/* the gap between batches */
	fresh(&t, &e, 5, 2, TXCTL_LONG_TRIM, 0);
	play(&t,"a.wav", 3000);
	play(&t,"b.wav", 3000);
	run(&t, 12000, &e, 1);
	snprintf(line, sizeof(line), "gap 2 s: second batch at %ld ms (3150 + 2000)", e.on[1]);
	check(e.on[1] == 5150, line);

	/* longer than a batch: trim / extend */
	fresh(&t, &e, 5, 0, TXCTL_LONG_TRIM, 0);
	play(&t,"long.wav", 8000);
	run(&t, 10000, &e, 1);
	snprintf(line, sizeof(line), "8 s file, batch 5 s, trim: cut at %ld ms, trimmed %lu", e.close[0], t.st.trimmed);
	check(e.close[0] == 5000 && e.tail[0] == 5000 && t.st.trimmed == 1, line);
	fresh(&t, &e, 5, 0, TXCTL_LONG_EXTEND, 0);
	play(&t,"long.wav", 8000);
	run(&t, 10000, &e, 1);
	snprintf(line, sizeof(line), "8 s file, batch 5 s, extend: ends at %ld ms", e.close[0]);
	check(e.close[0] == 8000 && e.tail[0] == 8000 && t.st.trimmed == 0, line);

	/* a long file behind a short one: waits for the next batch, then trimmed */
	fresh(&t, &e, 5, 0, TXCTL_LONG_TRIM, 0);
	play(&t,"a.wav", 1000);
	play(&t,"long.wav", 8000);
	run(&t, 10000, &e, 1);
	snprintf(line, sizeof(line), "1 s then 8 s: batches at %ld and %ld, the long one cut at %ld", e.on[0], e.on[1], e.close[1]);
	check(e.non == 2 && e.on[1] == 1160 && e.close[1] == 6160, line);

	/* schedule: live at +2 s for 4 s, a file at +7 s */
	fresh(&t, &e, 10, 0, TXCTL_LONG_TRIM, 0);
	sched(&t,2000, 4000, NULL, 0);
	sched(&t,7000, 0, "c.wav", 1500);
	run(&t, 10000, &e, 1);
	snprintf(line, sizeof(line), "schedule live 2 s + 4 s, file at 7 s: on %ld, tail %ld; on %ld, close %ld", e.on[0], e.tail[0], e.on[1], e.close[0]);
	check(e.on[0] == 2000 && e.tail[0] == 6000 && e.on[1] == 7000 && e.close[0] == 8500, line);
	/* a schedule's duration shorter than the file */
	fresh(&t, &e, 10, 0, TXCTL_LONG_TRIM, 0);
	sched(&t,1000, 500, "c.wav", 1500);
	run(&t, 3000, &e, 1);
	check(e.open[0] == 1000 && e.close[0] == 1500, "schedule a file for 0.5 s: cut at 1500 ms");

	/* unkey: a file cut, the tail */
	fresh(&t, &e, 10, 0, TXCTL_LONG_TRIM, 0);
	play(&t,"a.wav", 5000);
	run(&t, 2000, &e, 1);
	txctl_unkey(&t);
	run(&t, 4000, &e, 1);
	snprintf(line, sizeof(line), "unkey at 2 s during a file: closed %ld, tail %ld, off %ld", e.close[0], e.tail[0], e.off[0]);
	check(e.close[0] == 2000 && e.tail[0] == 2000 && e.off[0] == 2150, line);

	/* a key in the gap: the batch after it */
	fresh(&t, &e, 2, 3, TXCTL_LONG_TRIM, 0);
	txctl_key(&t);
	run(&t, 2500, &e, 1);
	txctl_key(&t);
	run(&t, 10000, &e, 1);
	snprintf(line, sizeof(line), "key in the gap (ends 5150): second batch at %ld, its tail at %ld", e.on[1], e.tail[1]);
	check(e.on[1] == 5150 && e.tail[1] == 7150, line);

	/* key=on: the carrier all the time, a file in turn, no tail; then off: the tail */
	fresh(&t, &e, 5, 0, TXCTL_LONG_TRIM, 1);
	run(&t, 1000, &e, 1);
	play(&t,"a.wav", 2000);
	run(&t, 20000, &e, 1);
	check(e.non == 1 && e.ntail == 0 && e.carrier_ms == 20000 && e.open[0] == 1000 && e.close[0] == 3000, "key=on: 20 s carrier, the file 1 .. 3 s, no tail");
	txctl_get_cfg(&t, &c);
	c.always = 0;
	txctl_apply(&t, &c);
	run(&t, 21000, &e, 1);
	snprintf(line, sizeof(line), "key=off: tail at %ld, off at %ld", e.tail[0], e.off[0]);
	check(e.tail[0] == 20000 && e.off[0] == 20150, line);

	/* reset: off at once, queue empty, counters kept */
	fresh(&t, &e, 10, 0, TXCTL_LONG_TRIM, 0);
	play(&t,"a.wav", 5000);
	play(&t,"b.wav", 5000);
	run(&t, 1000, &e, 1);
	txctl_reset(&t);
	run(&t, 2000, &e, 1);
	check(!t.st.keyed && t.st.queued == 0 && e.nclose == 1 && e.close[0] == 1000 && t.st.files == 1, "reset: carrier off, the file closed, queue empty, counters kept");

	/* a failed file */
	fresh(&t, &e, 10, 0, TXCTL_LONG_TRIM, 0);
	play(&t,"gone.wav", 5000);
	run(&t, 100, &e, 1);
	txctl_file_failed(&t);
	run(&t, 1000, &e, 1);
	check(e.close[0] == 100 && e.tail[0] == 100 && t.st.dropped == 1, "a failed file: closed, the tail");

	/* a file's gain reaches the caller with its open */
	{
		txctl_out_t o;

		fresh(&t, &e, 10, 0, TXCTL_LONG_TRIM, 0);
		txctl_play(&t, "q.wav", 1000, 0.25);
		txctl_step(&t, BLK, &o);
		check(o.open && o.file_gain == 0.25, "a file's gain (0.25) given with its open");
		check(txctl_play(&t, "q.wav", 1000, -1.0) == -EINVAL, "a negative gain: -EINVAL");
	}

	/* the queue's limit, bad items */
	fresh(&t, &e, 10, 0, TXCTL_LONG_TRIM, 0);
	for (int i = 0; i < TXCTL_QUEUE_MAX; i++)
		play(&t,"a.wav", 1000);
	check(play(&t,"a.wav", 1000) == -ENOSPC, "queue full: -ENOSPC");
	check(play(&t,"", 1000) == -EINVAL && play(&t,"a", 0) == -EINVAL, "bad item: -EINVAL");

	/* settings */
	txctl_cfg_defaults(&c);
	check(c.always == 0 && c.batch_s == 10.0 && c.gap_s == 0.0 && c.longer == TXCTL_LONG_TRIM, "defaults: always off, batch 10 s, gap 0, trim");
	check(settings_parse_list(txctl_settings, &c, "batch=60,gap=2,long=extend,always=on", NULL) == 0 && c.batch_s == 60 && c.gap_s == 2 &&
	      c.longer == TXCTL_LONG_EXTEND && c.always == 1, "parse batch=60,gap=2,long=extend,always=on");
	check(settings_parse_list(txctl_settings, &c, "batch=0.5", NULL) == -ERANGE, "batch 0.5 s refused");

	/* times */
	check(txctl_parse_when("+90", 1e9, &in) == 0 && in == 90.0, "+90: 90 s");
	check(txctl_parse_when("@1000000100", 1e9, &in) == 0 && in == 100.0, "@unix");
	check(txctl_parse_when("@999999999", 1e9, &in) == -ERANGE, "@past: -ERANGE");
	check(txctl_parse_when("12:00", 1e9, &in) == 0 && in >= 0.0 && in < 86400.0 + 3600.0, "12:00: the next one, within a day");
	check(txctl_parse_when("2001-01-01T00:00", 1e9, &in) == -ERANGE, "a date in the past: -ERANGE");
	check(txctl_parse_when("soon", 1e9, &in) == -EINVAL, "soon: -EINVAL");

	printf("%d of %d checks failed\n", fails, checks);
	return fails ? 1 : 0;
}
