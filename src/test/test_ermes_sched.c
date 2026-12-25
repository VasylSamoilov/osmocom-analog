/* ERMES scheduler verification harness: the real scheduler and batch builder on a scenario, time
 * given as time slots, a trace out (docs/ERMES-TRACE.md)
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
 * No DSP, no SDR, no wall clock: the scheduler's one time source (ermes_time_source) gives the
 * network time of the time slot being built; the UTC re-lock and the clock trim are off.
 *
 * Scenario (one item per line, '#' starts a comment):
 *
 *   start HH:MM:SS            the first time slot: the one running at this UTC time of
 *                             2026-11-28 (default 12:00:02)
 *   start-slot C S T          ... or cycle (minute) C, subsequence S, time slot T
 *   channel N [fsi=F]         a channel 1..16 with its FSI (default 30, every FSN); in this
 *                             order the channels are built (several lines: several channels)
 *   opt key=value ...         lastnum-interval=s lastnum-ttl=s group-fig16=0/1
 *                             long-exclusive=0/1 bai=0/1 pa=n network-version=MM.SS
 *                             submessage=n (as the program's options)
 *   book <address> key=value  a book line (number= fsn= hnl= enl= lastnum= opid= type= ...)
 *   run N                     time slots to run (default 200)
 *   @N <FIFO line>            queue the line before time slot N of the run (0 = the first),
 *                             as the FIFO does: "address,type,options,message",
 *                             "tempgroup:<address> ...,type,options,message", "address,lastnum"
 *   @N! <FIFO line>           ... a line the program must refuse (the checker: REFUSED)
 *   @N*R <FIFO line>          ... queued R times
 *   # Rules: R1 R2 ...        (a comment for the checker run: these rules must examine something)
 *   # expect: R1 ...          (the rules this scenario is known to break)
 *
 * In a FIFO line: atb=N among the options is at= as a time slot of the run (converted with the
 * one time conversion, ermes_batch_time, to at=HH:MM:SS, the first whole second at or after the
 * start of that time slot, UTC); <<N>> in the message is N characters (digits for a
 * numeric message, letters otherwise).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <math.h>
#include <time.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libtime/get_time.h"
#include "../libmobile/clock_monitor.h"
#include "../libmobile/clock_ntp.h"
#include "../ermes/ermes.h"

/* what the program has elsewhere (libmobile, main.c): the harness has its own */
sender_t *sender_head = NULL;
int dsp_buffer = 0;
int sample_clock_active(void) { return 1; }
double get_time(void) { return (double)time(NULL); }
void clock_ntp_start(void) { }
int clock_ntp_get(clock_ntp_t *n) { n->state = CLOCK_NTP_UNKNOWN; return -1; }
void clock_ntp_describe(const clock_ntp_t *n, char *buf, size_t size) { (void)n; snprintf(buf, size, "unknown"); }

#define MAX_LINES	50000
#define MAX_CHANNELS	16

static struct event {
	int		rel;
	int		line;
	int		repeat;
	char		*text;
} events[MAX_LINES];
static int num_events;

static ermes_t *channels[MAX_CHANNELS];
static int num_channels;
static uint64_t first_b;	/* the first time slot of the run */
static int run_slots = 200;
static double now_s;		/* the time source's value */

/* each batch's scheduler call: CPU time, the longest (ERMES_SCHED_BUDGET_MS: its limit, exit 3) */
static double cpu_max, cpu_sum;
static int cpu_max_rel, cpu_max_ch, over_budget;

static double thread_cpu_s(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static int event_cmp(const void *a, const void *b)
{
	const struct event *x = a, *y = b;

	if (x->rel != y->rel)
		return (x->rel < y->rel) ? -1 : 1;
	return (x->line > y->line) - (x->line < y->line);
}

static double harness_time(void)
{
	return now_s;
}

/* the program's last error log line: the reason of a refused line */
static char last_error[512];

static void capture_output(struct log_target *target, unsigned int level, const char *string)
{
	size_t n;

	(void)target;
	if (level < LOGL_ERROR)
		return;
	/* (the line has the source file and line in front: keep the text after the last ".c:NNN ") */
	{
		const char *p = strstr(string, ".c:");

		if (p && (p = strchr(p, ' ')))
			string = p + 1;
		/* (and the category "<0012> ") */
		if (string[0] == '<' && (p = strstr(string, "> ")))
			string = p + 2;
	}
	snprintf(last_error, sizeof(last_error), "%s", string);
	n = strlen(last_error);
	while (n && (last_error[n - 1] == '\n' || last_error[n - 1] == '\r'))
		last_error[--n] = '\0';
}

static void capture_init(void)
{
	struct log_target *t = log_target_create();
	int i;

	if (!t)
		return;
	t->output = capture_output;
	log_set_print_filename2(t, LOG_FILENAME_NONE);
	log_set_print_category(t, 0);
	log_set_print_level(t, 0);
	log_set_use_color(t, 0);
	for (i = 0; i < (int)log_categories_size; i++)
		log_set_category_filter(t, i, 1, LOGL_ERROR);
	log_add_target(t);
}

/* the one conversion time slot <-> time, both ways, over two hours (every slot, slot 15 too): 0 or -1 */
static int selftest(void)
{
	uint64_t b, b0 = channels[0]->batch_abs;
	int bad = 0;

	for (b = b0; b < b0 + 2 * ERMES_SEQUENCE_BATCHES; b++) {
		double t = ermes_batch_time(b), len = (double)ermes_batch_length(b % ERMES_BATCHES) * ERMES_CW_BITS / ERMES_BIT_RATE;

		if (ermes_time_batch(t) != b || ermes_time_batch(t + 1e-3) != b + 1 || ermes_time_batch(t - 1e-3) != b
		 || fabs(ermes_batch_time(b + 1) - t - len) > 1e-6 || ermes_cw_batch(ermes_batch_cw(b)) != b
		 || (b % ERMES_BATCHES == 0 && fabs(t - ermes_batch_time(b0 - b0 % ERMES_BATCHES) - (double)(b - (b0 - b0 % ERMES_BATCHES)) / ERMES_BATCHES * ERMES_SUBSEQUENCE_S) > 1e-6)) {
			if (bad++ < 5)
				fprintf(stderr, "time slot %llu: conversion wrong\n", (unsigned long long)b);
		}
	}
	printf("selftest: %s\n", bad ? "FAIL" : "ok");
	return bad ? -1 : 0;
}

/* a JSON string */
static void json_str(const char *s)
{
	putchar('"');
	for (; *s; s++) {
		unsigned char c = *s;

		if (c == '"' || c == '\\')
			printf("\\%c", c);
		else if (c < 0x20)
			printf("\\u%04x", c);
		else
			putchar(c);
	}
	putchar('"');
}

static const char *hex(uint32_t v)
{
	static char buf[4][16];
	static int i;

	i = (i + 1) % 4;
	snprintf(buf[i], sizeof(buf[i]), "0x%06X", v);
	return buf[i];
}

/* The run's channel by its ermes_t; the queue entry running on, per channel, for "rest" */
static struct {
	int		id;
	uint32_t	la;
} carry_of[MAX_CHANNELS];

static int channel_index(const ermes_t *e)
{
	int i;

	for (i = 0; i < num_channels; i++) {
		if (channels[i] == e)
			return i;
	}
	return 0;
}

static ermes_batch_layout_t layout;

static const char *page_kind(const ermes_page_t *p, int filler)
{
	if (p->ia_only)
		return "stage1";
	if (p->group_pointer)
		return p->no_ia ? "pointer" : "fig16";
	if (ermes_is_cta(p->local_address))
		return "text";
	if (p->last_number)
		return filler ? "filler" : "lastnum";
	if (p->sub_bits)
		return "long";
	return "page";
}

static void trace_batch(const ermes_t *ermes, const ermes_batch_time_t *t, const ermes_page_t *pages,
			ermes_msg_t *const *msgs, const int *slot, int n, int ngroup, const ermes_page_t *fill,
			int nfill, const ermes_batch_layout_t *l)
{
	int ci = channel_index(ermes), i, idx;

	(void)nfill;
	(void)n;
	printf("{\"type\":\"batch\",\"b\":%llu,\"rel\":%llu,\"ch\":%d,\"cycle\":%d,\"ssn\":%d,\"slot\":%d,\"bt\":\"%c\",\"len\":%d,"
	       "\"eti\":%d,\"bai\":%d,\"pa\":%d,\"fsi\":%d,\"ssit\":%d,\"ssif\":%u,\"ia\":[",
	       (unsigned long long)ermes->batch_abs, (unsigned long long)(ermes->batch_abs - first_b), ermes->channel,
	       t->cycle, t->ssn, t->slot, ermes_batch_name(t->batch), ermes_batch_length(t->slot),
	       l->eti, l->bai, l->pa, l->fsi, l->ssit, l->ssif);
	for (i = 0; i < l->nia; i++) {
		const ermes_page_t *p;
		int filler;

		idx = l->ia_page[i];
		filler = (idx >= l->num_pages);
		p = filler ? &fill[idx - l->num_pages] : &pages[idx];
		printf("%s{\"ia\":\"0x%05X\",\"la\":\"%s\",\"for\":\"%s\",\"id\":%d", i ? "," : "", l->ia[i], hex(p->local_address),
		       page_kind(p, filler), filler ? 0 : msgs[idx]->id);
		if (!filler && idx < ngroup)
			printf(",\"ctap\":%d", slot[idx]);
		if (p->external)
			printf(",\"ext\":1");
		printf("}");
	}
	printf("],\"pad\":%d,\"apt\":%d,\"k\":%d,\"idle\":%d,\"msgs\":[", l->pad, l->apt, l->k, l->idle_cw);
	i = 0;
	if (l->rest_cw) {
		printf("{\"kind\":\"rest\",\"id\":%d,\"la\":\"%s\",\"cw\":%d,\"ends\":%d}", carry_of[ci].id, hex(carry_of[ci].la),
		       l->rest_cw, l->rest_ends);
		i = 1;
	}
	for (int j = 0; j < l->nplaced; j++, i++) {
		const ermes_page_t *p;
		int filler, id;
		const char *kind;

		idx = l->placed[j].page;
		filler = (idx >= l->num_pages);
		p = filler ? &fill[idx - l->num_pages] : &pages[idx];
		id = filler ? 0 : msgs[idx]->id;
		kind = page_kind(p, filler);
		if (!strcmp(kind, "filler"))
			kind = "lastnum";
		else if (!strcmp(kind, "fig16"))
			kind = "pointer";
		else if (!strcmp(kind, "long"))
			kind = "sub";
		printf("%s{\"kind\":\"%s\",\"id\":%d,\"la\":\"%s\",\"num\":%d,\"cw\":%d,\"runs_on\":%d", i ? "," : "", kind, id,
		       hex(p->local_address), p->number, l->placed[j].cw, l->placed[j].runs_on);
		if (p->group_pointer)
			printf(",\"ctap\":%d", p->group_pointer - 1);
		else if (ermes_is_cta(p->local_address))
			printf(",\"ctap\":%d", (int)(p->local_address & 0xf));
		if (p->sub_bits) {
			uint32_t h[2];

			/* the AIT on the air: the form of edition 1 (AIT 001 in all, types alpha and
			 * numeric) or 2 (000/110 first, alpha2 and numeric2) */
			ermes_header_words(p, h);
			printf(",\"first\":%d,\"link\":%d,\"bits\":%d,\"ed2\":%d,\"ait\":%d", !p->sub_from,
			       p->sub_total - p->sub_from, p->sub_bits, p->ed2, (int)((h[1] >> 4) & 7));
		}
		if (p->last_number)
			printf(",\"auto\":%d", filler);
		if (!p->last_number && !p->group_pointer && !strcmp(kind, "page"))
			printf(",\"cat\":\"%s\"", ermes_category_name(p->category));
		if (!filler)
			printf(",\"prio\":%d", msgs[idx]->priority);
		if (p->external)
			printf(",\"ext\":1");
		if (p->last)
			printf(",\"last\":1");
		printf("}");
		if (l->placed[j].runs_on) {
			carry_of[ci].id = id;
			carry_of[ci].la = p->local_address;
		}
	}
	printf("]}\n");
}

static void trace_event(const ermes_t *ermes, const char *what, const ermes_msg_t *m, int ctap, uint32_t la,
			const char *why)
{
	printf("{\"type\":\"event\",\"b\":%llu,\"rel\":%llu,\"ch\":%d,\"what\":\"%s\",\"id\":%d,\"ctap\":%d,\"la\":\"%s\",\"why\":",
	       (unsigned long long)ermes->batch_abs, (unsigned long long)(ermes->batch_abs - first_b), ermes->channel, what,
	       m ? m->id : 0, ctap, hex(la));
	json_str(why);
	printf("}\n");
}

/* <<N>> in the message: N characters */
static void expand(const char *in, char *out, size_t size)
{
	size_t o = 0;
	int numeric = 0, commas = 0, n, k;
	const char *p;

	/* the type field: the first after the address */
	p = strchr(in, ',');
	if (p && !strncasecmp(p + 1, "numeric", 7))
		numeric = 1;
	if (p && !strncasecmp(p + 1, "n,", 2))
		numeric = 1;
	for (; *in && o + 1 < size; in++) {
		if (*in == ',')
			commas++;
		if (commas >= 3 && in[0] == '<' && in[1] == '<' && sscanf(in + 2, "%d", &n) == 1 && strstr(in, ">>")) {
			for (k = 0; k < n && o + 1 < size; k++)
				out[o++] = numeric ? '0' + k % 10 : 'a' + k % 26;
			in = strstr(in, ">>") + 1;
			continue;
		}
		out[o++] = *in;
	}
	out[o] = '\0';
}

/* atb=N among the options: replaced by at=HH:MM:SS, the first whole second at or after the start of
 * time slot N of the run (the one conversion, ermes_batch_time; the harness runs in UTC), so the line
 * goes the program's way (parse_at). N returned, -1 none. */
static int take_atb(char *line, size_t size)
{
	char *p = strstr(line, "atb="), *e, at[32];
	time_t t;
	struct tm tm;
	int n;

	if (!p)
		return -1;
	n = strtol(p + 4, &e, 10);
	t = (time_t)ceil(ermes_batch_time(first_b + n));
	gmtime_r(&t, &tm);
	snprintf(at, sizeof(at), "at=%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
	if (strlen(line) - (e - p) + strlen(at) >= size)
		return -1;
	memmove(p + strlen(at), e, strlen(e) + 1);
	memcpy(p, at, strlen(at));
	return n;
}

static ermes_msg_t *queue_tail(void)
{
	ermes_msg_t *m = ermes_queue.head;

	while (m && m->next)
		m = m->next;
	return m;
}

static int long_first_cw(const ermes_msg_t *m)
{
	ermes_page_t p = m->page;

	p.number = 1;
	if (m->long_total) {
		p.sub_from = 0;
		p.sub_bits = (m->long_total < m->long_part) ? m->long_total : m->long_part;
		p.sub_total = m->long_total;
	}
	return ermes_message_words(&p);
}

static void queue_line(int rel, int lineno, const char *text)
{
	char buf[ERMES_MAX_TEXT + 1024];
	ermes_msg_t *before = queue_tail(), *m;
	int atb, i;

	expand(text, buf, sizeof(buf));
	atb = take_atb(buf, sizeof(buf));
	last_error[0] = '\0';
	if (ermes_msg_send(buf) < 0 || (m = queue_tail()) == before || !m) {
		/* (a book line returns 0 without queuing: no line out) */
		if ((m = queue_tail()) == before && strstr(buf, ",book,"))
			return;
		printf("{\"type\":\"refused\",\"rel\":%d,\"b\":%llu,\"line\":%d,\"text\":", rel,
		       (unsigned long long)(first_b + rel), lineno);
		json_str(buf);
		printf(",\"why\":");
		json_str(last_error[0] ? last_error : "?");
		printf("}\n");
		return;
	}
	(void)atb;
	printf("{\"type\":\"queued\",\"rel\":%d,\"b\":%llu,\"id\":%d,\"line\":%d,\"kind\":\"%s\",\"la\":\"%s\",\"members\":[",
	       rel, (unsigned long long)(first_b + rel), m->id, lineno,
	       m->group ? "group" : m->page.last_number ? "lastnum" : m->long_total ? "long" : "page",
	       hex(m->group ? m->group->member[0] : m->page.local_address));
	if (m->group) {
		for (i = 0; i < m->group->num; i++)
			printf("%s\"%s\"", i ? "," : "", hex(m->group->member[i]));
	}
	{
		ermes_page_t p = m->page, q;
		int cw, ptr = 0;

		if (m->group) {
			p.local_address = ermes_cta(0);
			p.number = 0;
			cw = ermes_message_words(&p);
			memset(&q, 0, sizeof(q));
			q.local_address = m->group->member[0];
			q.number = 1;
			q.group_pointer = 1;
			q.no_ia = 1;
			ptr = ermes_message_words(&q);
		} else
			cw = long_first_cw(m);
		/* (bits: the message's, for its delivery deadline, -2 §6.2.6 p.42) */
		printf("],\"cat\":\"%s\",\"cw\":%d,\"bits\":%d,\"ptr_cw\":%d,\"subs\":%d,\"prio\":%d,\"at_b\":%lld,\"cycle\":%d,\"ssn\":%d,\"last\":%d,\"retransmit\":%d,\"rt_window\":%d,\"ext\":%d}\n",
		       ermes_category_name(m->page.category), cw,
		       m->group ? 0 : m->long_total ? m->long_total : ermes_message_bits(&m->page), ptr,
		       m->long_total ? (m->long_total + m->long_part - 1) / m->long_part : 0, m->priority,
		       m->at ? (long long)ermes_time_batch(m->at) : -1LL, m->cycle, m->ssn, m->page.last,
		       m->retransmit, m->retransmit_window, m->page.external);
	}
}

static ermes_t *add_channel(int channel, int fsi, const ermes_network_t *net)
{
	ermes_t *e = calloc(1, sizeof(*e));
	char *kanal = malloc(8);
	sender_t **sp;

	snprintf(kanal, 8, "%d", channel);
	e->sender.kanal = kanal;
	e->channel = channel;
	e->net = *net;
	e->net.fsi = fsi;
	e->polarity = 1.0;
	for (sp = &sender_head; *sp; sp = &(*sp)->next)
		;
	*sp = &e->sender;
	channels[num_channels++] = e;
	return e;
}

static char *trim(char *s)
{
	char *e;

	while (isspace((unsigned char)*s))
		s++;
	e = s + strlen(s);
	while (e > s && isspace((unsigned char)e[-1]))
		*--e = '\0';
	return s;
}

static int usage(const char *argv0)
{
	fprintf(stderr, "usage: %s <scenario>      (trace on stdout, docs/ERMES-TRACE.md)\n"
			"       %s --size \"<FIFO line>\"  (codewords of the message)\n", argv0, argv0);
	return 2;
}

int main(int argc, char *argv[])
{
	ermes_network_t net = { .zone = 2, .country = 1, .operator = 2, .pa = 0, .bai = 0, .fsi = ERMES_FSI_ALL };
	char line[ERMES_MAX_TEXT + 1024], *s;
	struct tm tm;
	time_t day;
	int hh = 12, mm = 0, ss = 2, start_cycle = -1, start_ssn = 0, start_slot = 0, lineno = 0, i, rel;
	FILE *f;
	uint64_t b;

	/* at= is local time of the network clock: the harness runs in UTC */
	setenv("TZ", "UTC0", 1);
	tzset();
	loglevel = LOGL_ERROR;
	if (getenv("ERMES_SCHED_LOG"))
		loglevel = atoi(getenv("ERMES_SCHED_LOG"));
	logging_init();
	capture_init();
	ermes_book_save_mode = ERMES_BOOK_SAVE_OFF;
	ermes_tx_latency = 0.0;
	ermes_clock_offset = 0.0;
	ermes_utc_relock = 0;
	ermes_time_source = harness_time;
	ermes_trace_batch = trace_batch;
	ermes_trace_event = trace_event;
	ermes_frame_layout = &layout;

	memset(&tm, 0, sizeof(tm));
	tm.tm_year = 2026 - 1900;
	tm.tm_mon = 10;
	tm.tm_mday = 28;
	day = timegm(&tm);

	if (argc == 2 && !strcmp(argv[1], "--selftest")) {
		add_channel(1, ERMES_FSI_ALL, &net);
		now_s = (double)day + 12 * 3600 + 59 * 60 + 0.01;
		ermes_scheduler_start(channels[0]);
		return selftest() ? 1 : 0;
	}
	if (argc == 3 && !strcmp(argv[1], "--size")) {
		ermes_msg_t *m;

		add_channel(1, ERMES_FSI_ALL, &net);
		now_s = (double)day;
		if (ermes_msg_send(argv[2]) < 0 || !(m = queue_tail()))
			return 1;
		if (m->group) {
			ermes_page_t p = m->page;

			p.local_address = ermes_cta(0);
			p.number = 0;
			printf("text %d\n", ermes_message_words(&p));
		} else if (m->long_total) {
			ermes_page_t p = m->page;
			int from;

			p.number = 1;
			for (from = 0; from < m->long_total; from += m->long_part) {
				p.sub_from = from;
				p.sub_bits = (m->long_total - from < m->long_part) ? m->long_total - from : m->long_part;
				p.sub_total = m->long_total;
				printf("submessage %d %d\n", from / m->long_part + 1, ermes_message_words(&p));
			}
		} else {
			ermes_page_t p = m->page;

			if (p.number < 0)
				p.number = 1;
			printf("message %d\n", ermes_message_words(&p));
		}
		return 0;
	}
	if (argc != 2)
		return usage(argv[0]);
	f = fopen(argv[1], "r");
	if (!f) {
		perror(argv[1]);
		return 2;
	}
	while (fgets(line, sizeof(line), f)) {
		lineno++;
		s = line;
		if (*s == '#' || !*trim(s))
			continue;
		s = trim(s);
		if (s[0] == '@') {
			char *sp = strchr(s, ' ');

			char *star = strchr(s, '*');

			if (!sp || num_events == MAX_LINES)
				goto bad;
			events[num_events].rel = atoi(s + 1);
			events[num_events].line = lineno;
			events[num_events].repeat = (star && star < sp) ? atoi(star + 1) : 1;
			events[num_events++].text = strdup(trim(sp + 1));
		} else if (!strncmp(s, "start-slot ", 11)) {
			if (sscanf(s + 11, "%d %d %d", &start_cycle, &start_ssn, &start_slot) != 3)
				goto bad;
		} else if (!strncmp(s, "start ", 6)) {
			if (sscanf(s + 6, "%d:%d:%d", &hh, &mm, &ss) != 3)
				goto bad;
		} else if (!strncmp(s, "channel ", 8)) {
			int ch = atoi(s + 8), fsi = ERMES_FSI_ALL;
			char *p = strstr(s, "fsi=");

			if (p)
				fsi = atoi(p + 4);
			if (ch < 1 || ch > ERMES_CHANNELS || num_channels == MAX_CHANNELS)
				goto bad;
			add_channel(ch, fsi, &net);
		} else if (!strncmp(s, "opt ", 4)) {
			char *tok, *save = NULL;

			for (tok = strtok_r(s + 4, " ", &save); tok; tok = strtok_r(NULL, " ", &save)) {
				char *eq = strchr(tok, '=');

				if (!eq)
					goto bad;
				*eq++ = '\0';
				if (!strcmp(tok, "lastnum-interval"))
					ermes_lastnum_interval = atof(eq);
				else if (!strcmp(tok, "lastnum-ttl"))
					ermes_lastnum_ttl = atof(eq);
				else if (!strcmp(tok, "group-fig16"))
					ermes_group_fig16 = atoi(eq);
				else if (!strcmp(tok, "long-exclusive"))
					ermes_long_exclusive = atoi(eq);
				else if (!strcmp(tok, "submessage")) {
					/* --submessage: the default of lines without submessage= */
					ermes_default_opts.submessage = atoi(eq);
					ermes_default_opts.submessage_given = 0;
				} else if (!strcmp(tok, "network-version")) {
					/* as the program: >= 02.01, sent in the 13-type SSI cycle */
					ermes_network_version = ermes_parse_version(eq);
					if (ermes_network_version < ERMES_VERSION_ED2)
						goto bad;
					ermes_ssi_mode = ERMES_SSI_CYCLE;
				}
				else if (!strcmp(tok, "bai")) {
					net.bai = atoi(eq);
					for (i = 0; i < num_channels; i++)
						channels[i]->net.bai = net.bai;
				} else if (!strcmp(tok, "pa")) {
					net.pa = atoi(eq);
					for (i = 0; i < num_channels; i++)
						channels[i]->net.pa = net.pa;
				} else
					goto bad;
			}
		} else if (!strncmp(s, "book ", 5)) {
			char *addr = trim(s + 5), *sp = strchr(addr, ' ');
			uint32_t la;

			if (sp)
				*sp++ = '\0';
			if (ermes_parse_address(addr, &la) < 0 || ermes_book_set(la, sp ? sp : "") < 0)
				goto bad;
		} else if (!strncmp(s, "run ", 4)) {
			run_slots = atoi(s + 4);
		} else
			goto bad;
	}
	fclose(f);
	if (!num_channels)
		add_channel(1, ERMES_FSI_ALL, &net);

	/* the first time slot: lock the grid 10 ms into it */
	if (start_cycle >= 0)
		now_s = (double)day + 12 * 3600 + start_cycle * 60
		      + (double)ermes_batch_cw(ermes_batch_index(0, start_ssn, start_slot)) * ERMES_CW_BITS / ERMES_BIT_RATE + 0.01;
	else {
		double t = (double)day + hh * 3600 + mm * 60 + ss;
		double hour = (double)day + hh * 3600;
		uint64_t cw = (uint64_t)((t - hour) * ERMES_BIT_RATE / ERMES_CW_BITS);

		now_s = hour + (double)ermes_batch_cw(ermes_cw_batch(cw)) * ERMES_CW_BITS / ERMES_BIT_RATE + 0.01;
	}
	for (i = 0; i < num_channels; i++)
		ermes_scheduler_start(channels[i]);
	first_b = channels[0]->batch_abs;
	printf("{\"type\":\"start\",\"b\":%llu,\"cycle\":%d,\"ssn\":%d,\"slot\":%d,\"channels\":[", (unsigned long long)first_b,
	       channels[0]->cycle, channels[0]->ssn, channels[0]->slot);
	for (i = 0; i < num_channels; i++)
		printf("%s{\"ch\":%d,\"fsi\":%d,\"first\":\"%c\"}", i ? "," : "", channels[i]->channel, channels[i]->net.fsi,
		       ermes_batch_name(ermes_channel_batch(channels[i]->channel, 0)));
	printf("]}\n");

	/* the lines in the order of their time slot, file order within one */
	qsort(events, num_events, sizeof(events[0]), event_cmp);
	for (rel = 0, i = 0; rel < run_slots; rel++) {
		int r;

		b = first_b + rel;
		now_s = ermes_batch_time(b) + 0.001;
		for (; i < num_events && events[i].rel <= rel; i++) {
			if (events[i].rel < rel)
				continue;
			for (r = 0; r < events[i].repeat; r++)
				queue_line(rel, events[i].line, events[i].text);
		}
		for (r = 0; r < num_channels; r++) {
			double c0 = thread_cpu_s(), c;

			ermes_scheduler_next_batch(channels[r]);
			c = thread_cpu_s() - c0;
			cpu_sum += c;
			if (c > cpu_max) {
				cpu_max = c;
				cpu_max_rel = rel;
				cpu_max_ch = channels[r]->channel;
			}
		}
	}
	fflush(stdout);

	/* the time a batch takes (the scheduler and the batch build, in the program one main loop
	 * pass: the TX buffer is ~48 ms): CPU time of this thread, not the wall clock (a loaded PC) */
	fprintf(stderr, "batch time: %d batch(es), CPU max %.3f ms (time slot %d of the run, channel %d), mean %.3f ms\n",
		run_slots * num_channels, cpu_max * 1e3, cpu_max_rel, cpu_max_ch,
		(run_slots > 0) ? cpu_sum * 1e3 / (run_slots * num_channels) : 0.0);
	if (getenv("ERMES_SCHED_BUDGET_MS") && cpu_max * 1e3 > atof(getenv("ERMES_SCHED_BUDGET_MS"))) {
		fprintf(stderr, "batch time over the budget of %s ms\n", getenv("ERMES_SCHED_BUDGET_MS"));
		over_budget = 1;
	}

	{
		const ermes_msg_t *m;

		printf("{\"type\":\"end\",\"b\":%llu,\"rel\":%d,\"queue\":[", (unsigned long long)(first_b + run_slots), run_slots);
		for (i = 0, m = ermes_queue.head; m; m = m->next, i++)
			printf("%s%d", i ? "," : "", m->id);
		printf("]}\n");
	}
	return over_budget ? 3 : 0;

bad:
	fprintf(stderr, "%s:%d: can't read \"%s\"\n", argv[1], lineno, trim(line));
	return 2;
}
