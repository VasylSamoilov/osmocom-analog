/* libmsgrec: a message's WAV + JSON, hidden while open, too short deleted, parts at max, keep
 * (test_msgrec [dir], default ./test_msgrec.d, emptied first) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <dirent.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/resource.h>
#include <signal.h>
#include "../libmsgrec/msgrec.h"

#define RATE	8000

static int fails, checks;

static void check(int ok, const char *what)
{
	checks++;
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* files in dir: all, hidden, .wav, .json */
static void count(const char *dir, int *all, int *hidden, int *wav, int *json)
{
	DIR *d = opendir(dir);
	struct dirent *e;

	*all = *hidden = *wav = *json = 0;
	if (!d)
		return;
	while ((e = readdir(d))) {
		size_t l = strlen(e->d_name);

		if (!strcmp(e->d_name, ".") || !strcmp(e->d_name, ".."))
			continue;
		(*all)++;
		if (e->d_name[0] == '.')
			(*hidden)++;
		else if (l > 4 && !strcmp(e->d_name + l - 4, ".wav"))
			(*wav)++;
		else if (l > 5 && !strcmp(e->d_name + l - 5, ".json"))
			(*json)++;
	}
	closedir(d);
}

static void empty(const char *dir)
{
	DIR *d = opendir(dir);
	struct dirent *e;
	char p[512];

	if (!d)
		return;
	while ((e = readdir(d)))
		if (strcmp(e->d_name, ".") && strcmp(e->d_name, "..")) {
			snprintf(p, sizeof(p), "%s/%s", dir, e->d_name);
			unlink(p);
		}
	closedir(d);
}

static void feed(msgrec_t *m, double seconds)
{
	double buf[160], *ch[1] = { buf };
	int n = (int)llround(seconds * RATE), i;
	static long ph;

	while (n > 0) {
		int k = (n > 160) ? 160 : n;

		for (i = 0; i < k; i++)
			buf[i] = 0.5 * sin(2.0 * M_PI * 1000.0 * (ph++) / RATE);
		msgrec_write(m, ch, k);
		n -= k;
	}
}

static long file_size(const char *path)
{
	struct stat s;

	return (stat(path, &s) == 0) ? (long)s.st_size : -1;
}

/* a disk that takes no more: the largest file of this process is limited, so a write fails */
static void test_errors(const char *dir)
{
	msgrec_t m;
	msgrec_cfg_t c;
	msgrec_status_t s;
	struct rlimit old, small;
	int all, hidden, wav, json;

	empty(dir);
	msgrec_init(&m, RATE, 1, "test");
	msgrec_get_cfg(&m, &c);
	c.on = 1;
	c.max_s = 2.0;
	snprintf(c.dir, sizeof(c.dir), "%s", dir);
	msgrec_apply(&m, &c);

	check(msgrec_open(&m, 1000000100.0) == 0, "a message opens");
	feed(&m, 1.0);
	check(msgrec_close(&m, NULL) == 1, "close tells that it is kept");

	signal(SIGXFSZ, SIG_IGN);
	getrlimit(RLIMIT_FSIZE, &old);
	small = old;
	small.rlim_cur = 70000;
	msgrec_open(&m, 1000000200.0);
	setrlimit(RLIMIT_FSIZE, &small);
	m.cfg.max_s = 20.0;
	feed(&m, 10.0);
	check(msgrec_close(&m, NULL) < 0, "a write that fails is told at the end");
	setrlimit(RLIMIT_FSIZE, &old);
	msgrec_get_status(&m, &s);
	count(dir, &all, &hidden, &wav, &json);
	check(s.errors == 1 && s.messages == 1 && !s.recording, "it is counted as an error, not as a message");
	check(hidden == 0 && wav == 1 && json == 1, "and leaves no file");

	/* the next part cannot be opened */
	m.cfg.max_s = 2.0;
	msgrec_open(&m, 1000000300.0);
	feed(&m, 1.0);
	snprintf(m.cfg.dir, sizeof(m.cfg.dir), "/dev/null/messages");
	feed(&m, 2.0);
	msgrec_get_status(&m, &s);
	check(!s.recording && s.errors == 2 && s.messages == 2, "no next part: the first is kept, nothing is recorded any more");
	check(msgrec_close(&m, NULL) == 0, "nothing to close");
	msgrec_exit(&m);
	empty(dir);
}

int main(int argc, char **argv)
{
	const char *dir = (argc > 1) ? argv[1] : "./test_msgrec.d";
	msgrec_t m;
	msgrec_cfg_t c;
	msgrec_status_t s;
	int all, hidden, wav, json;
	char path[600], line[200], buf[2048];
	FILE *fp;
	size_t got;

	empty(dir);
	msgrec_init(&m, RATE, 1, "test");
	msgrec_get_cfg(&m, &c);
	check(!c.on && c.keep == 100 && c.min_s == 0.0 && c.max_s == 600.0, "defaults: off, keep 100, min 0, max 600 s");
	/* off: nothing */
	msgrec_open(&m, 1e9);
	feed(&m, 1.0);
	msgrec_close(&m, NULL);
	count(dir, &all, &hidden, &wav, &json);
	check(all == 0, "off: no files");

	check(settings_parse_list(msgrec_settings, &c, "on=on,keep=3,min=0.5,max=2", NULL) == 0, "parse on,keep=3,min=0.5,max=2");
	snprintf(c.dir, sizeof(c.dir), "%s", dir);
	check(msgrec_apply(&m, &c) == 0, "apply");

	/* one message: hidden while open, then wav + json */
	msgrec_open(&m, 1000000000.25);
	feed(&m, 1.5);
	count(dir, &all, &hidden, &wav, &json);
	check(hidden == 1 && wav == 0 && json == 0, "while open: one hidden file only");
	msgrec_close(&m, "\"frequency_hz\": 446000000, \"ctcss_hz\": 88.5");
	count(dir, &all, &hidden, &wav, &json);
	check(hidden == 0 && wav == 1 && json == 1, "closed: one .wav, one .json");
	msgrec_get_status(&m, &s);
	snprintf(path, sizeof(path), "%s/%s.wav", dir, s.name);
	snprintf(line, sizeof(line), "%s.wav: %ld bytes (44 + 1.5 s x 8000 x 2 = 24044)", s.name, file_size(path));
	check(file_size(path) == 24044 && !strcmp(s.name, "1000000000.250-000001"), line);
	snprintf(path, sizeof(path), "%s/%s.json", dir, s.name);
	fp = fopen(path, "r");
	got = fp ? fread(buf, 1, sizeof(buf) - 1, fp) : 0;
	buf[got] = '\0';
	if (fp)
		fclose(fp);
	printf("%s", buf);
	check(strstr(buf, "\"start\": 1000000000.250,") && strstr(buf, "\"end\": 1000000001.750,") && !strstr(buf, "start_unix")
	      && !strstr(buf, "Z\",") && strstr(buf, "\"duration_s\": 1.500") &&
	      strstr(buf, "\"ctcss_hz\": 88.5") && strstr(buf, "\"audio\": \"1000000000.250-000001.wav\""), "JSON: start, duration, the caller's fields, audio");

	/* too short: deleted */
	msgrec_open(&m, 1000000010.0);
	feed(&m, 0.3);
	msgrec_close(&m, NULL);
	count(dir, &all, &hidden, &wav, &json);
	msgrec_get_status(&m, &s);
	check(all == 2 && s.short_dropped == 1, "0.3 s (min 0.5): deleted");

	/* longer than max: parts of 2 s */
	msgrec_open(&m, 1000000020.0);
	msgrec_set_fields(&m, "\"x\": 1");
	feed(&m, 4.5);
	msgrec_close(&m, "\"x\": 2");
	count(dir, &all, &hidden, &wav, &json);
	msgrec_get_status(&m, &s);
	snprintf(line, sizeof(line), "4.5 s (max 2): 3 parts, the last %s; %d .json kept (keep 3), %lu deleted", s.name, json, s.deleted);
	check(json == 3 && wav == 3 && !strcmp(s.name, "1000000024.000-000003") && s.deleted == 1, line);

	/* reset closes, counters */
	msgrec_open(&m, 1000000030.0);
	feed(&m, 1.0);
	msgrec_reset(&m);
	msgrec_get_status(&m, &s);
	check(!s.recording && s.messages == 5, "reset: the open one closed and kept");
	msgrec_reset_counters(&m);
	msgrec_get_status(&m, &s);
	check(s.messages == 0 && s.deleted == 0, "reset_counters");

	/* on -> off closes */
	msgrec_open(&m, 1000000040.0);
	feed(&m, 1.0);
	c.on = 0;
	msgrec_apply(&m, &c);
	msgrec_get_status(&m, &s);
	count(dir, &all, &hidden, &wav, &json);
	check(!s.recording && hidden == 0, "off while recording: closed");

	/* a time with fewer digits is older than those with more */
	c.on = 1;
	msgrec_apply(&m, &c);
	msgrec_open(&m, 999999000.0);
	feed(&m, 1.0);
	msgrec_close(&m, NULL);
	msgrec_get_status(&m, &s);
	count(dir, &all, &hidden, &wav, &json);
	snprintf(path, sizeof(path), "%s/%s.json", dir, s.name);
	snprintf(line, sizeof(line), "%s: older than the %d kept, deleted at once", s.name, json);
	check(json == 3 && !strncmp(s.name, "999999000.000-", 14) && file_size(path) < 0, line);
	c.on = 0;
	msgrec_apply(&m, &c);

	/* settings */
	check(settings_parse_list(msgrec_settings, &c, "max=0.5", NULL) == -ERANGE, "max 0.5 s refused");
	c.min_s = 5;
	c.max_s = 2;
	check(msgrec_apply(&m, &c) == -EINVAL, "max <= min: refused");

	msgrec_exit(&m);
	test_errors(dir);
	rmdir(dir);
	printf("%d of %d checks failed\n", fails, checks);
	return fails ? 1 : 0;
}
