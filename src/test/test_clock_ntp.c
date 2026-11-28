/* test_clock_ntp: timedatectl's output parsed (captures of a real PC and synthetic cases), and
 * the NTP helper thread against fake timedatectl programs (good, hanging, flooding, garbage,
 * failing, a stuck thread): the readers never wait, the children are killed and reaped, the
 * stop never blocks.
 *
 *   test_clock_ntp <samples dir>                  the parser
 *   test_clock_ntp --helper <case> <work dir>     one helper case (a build with TEST_NTP_HOOKS):
 *        good, hang, flood, garbage, fail, missing, stall
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <signal.h>
#include <sys/stat.h>
#include "../libmobile/clock_ntp_parse.h"
#include "../libmobile/clock_ntp.h"

static int fails;

#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define NEAR(a, b) (fabs((a) - (b)) < 1e-9)

static char *slurp(const char *dir, const char *name)
{
	static char bufs[8][16384];
	static int k;
	char path[1024];
	FILE *f;
	size_t n;
	char *b = bufs[k++ % 8];

	snprintf(path, sizeof(path), "%s/%s", dir, name);
	f = fopen(path, "r");
	if (!f) {
		printf("FAIL: %s can't be read\n", path);
		fails++;
		b[0] = '\0';
		return b;
	}
	n = fread(b, 1, 16383, f);
	b[n] = '\0';
	fclose(f);
	return b;
}

static void test_timespan(void)
{
	static const struct {
		const char *s;
		int ok;
		double v;
	} c[] = {
		{ "34min 8s", 0, 2048.0 },
		{ "1.037ms", 0, 1.037e-3 },
		{ "+3.196ms", 0, 3.196e-3 },
		{ "-250us", 0, -250e-6 },
		{ "0", 0, 0.0 },
		{ "5s", 0, 5.0 },
		{ "32s", 0, 32.0 },
		{ "1h 2min 3s", 0, 3723.0 },
		{ "19.322ms", 0, 19.322e-3 },
		{ "1.2s", 0, 1.2 },
		{ "4us", 0, 4e-6 },
		{ "n/a", -1, 0.0 },
		{ "", -1, 0.0 },
		{ "abc", -1, 0.0 },
		{ "12", -1, 0.0 },
		{ "3xs", -1, 0.0 },
		{ "0x10", -1, 0.0 },
		{ "99999999h", -1, 0.0 },
		{ NULL, 0, 0.0 }
	};
	const char *e;
	double v;
	int i, rc;

	for (i = 0; c[i].s; i++) {
		v = -12345.0;
		rc = ntp_parse_timespan(c[i].s, &e, &v);
		CHECK(rc == c[i].ok, "timespan '%s': rc %d, want %d", c[i].s, rc, c[i].ok);
		if (!rc && !c[i].ok)
			CHECK(fabs(v - c[i].v) < 1e-12, "timespan '%s': %.9g, want %.9g", c[i].s, v, c[i].v);
	}
	/* the end: "1.037ms (max: 5s)" stops before the bracket */
	rc = ntp_parse_timespan("1.037ms (max: 5s)", &e, &v);
	CHECK(rc == 0 && !strcmp(e, " (max: 5s)"), "timespan with a tail: rc %d, end '%s'", rc, e);
}

/* the real captures of this PC (systemd 257, timesyncd to a stratum 1 pool server) */
static void test_real(const char *dir)
{
	ntp_timesync_t t;
	const char *why = "";
	double eps;
	int rc;

	memset(&t, 0, sizeof(t));
	ntp_parse_show(slurp(dir, "real_show_1.txt"), &t);
	ntp_parse_status(slurp(dir, "real_status_1.txt"), &t);
	CHECK(t.leap == 0 && t.stratum == 1 && t.precision == -18, "real 1: leap %d stratum %d precision %d", t.leap, t.stratum, t.precision);
	CHECK(NEAR(t.root_delay, 0.0) && NEAR(t.root_dispersion, 1.037e-3), "real 1: root %g %g", t.root_delay, t.root_dispersion);
	CHECK(NEAR(t.root_distance, 1.037e-3), "real 1: root distance %g", t.root_distance);
	CHECK(NEAR(t.offset, 3.196e-3) && NEAR(t.delay, 19.322e-3), "real 1: offset %g delay %g", t.offset, t.delay);
	CHECK(NEAR(t.jitter, 29.096e-3), "real 1: jitter %g", t.jitter);
	CHECK(NEAR(t.poll_interval, 2048.0), "real 1: poll %g", t.poll_interval);
	CHECK(t.packets == 10 && t.packets_status == 10, "real 1: packets %ld %ld", t.packets, t.packets_status);
	CHECK(fabs(t.frequency_ppm - 44.098) < 0.001, "real 1: frequency %g", t.frequency_ppm);
	CHECK(!strcmp(t.server_name, "2.debian.pool.ntp.org") && !strcmp(t.server_address, "194.146.251.100"), "real 1: server %s %s", t.server_name, t.server_address);
	CHECK(t.ignored == 0 && (t.have & NTP_HAVE_IGNORED), "real 1: ignored");
	/* Sat 2026-11-28 17:45:54 UTC */
	CHECK(t.dest_utc == 1795887954LL, "real 1: destination %lld", t.dest_utc);
	/* a minute after the exchange: 3.196 + 19.322/2 + 0/2 + 1.037 = 13.894 ms */
	rc = ntp_timesync_eps(&t, (double)t.dest_utc + 60.0, &eps, &why);
	CHECK(rc == 0 && fabs(eps - 13.894e-3) < 1e-9, "real 1: eps rc %d %.6f ms (%s)", rc, eps * 1e3, why);
	printf("real 1: eps %.3f ms (offset %.3f, delay %.3f, root %.3f ms)\n", eps * 1e3, t.offset * 1e3, t.delay * 1e3, t.root_delay / 2 * 1e3 + t.root_dispersion * 1e3);
	/* 3 polls + 2 min later: too old */
	rc = ntp_timesync_eps(&t, (double)t.dest_utc + 3 * 2048.0 + 121.0, &eps, &why);
	CHECK(rc < 0 && strstr(why, "too old"), "real 1 old: rc %d (%s)", rc, why);

	/* the same in the local zone (the helper runs it with TZ=UTC): no time of the exchange */
	memset(&t, 0, sizeof(t));
	ntp_parse_show(slurp(dir, "real_show_1_localzone.txt"), &t);
	ntp_parse_status(slurp(dir, "real_status_1.txt"), &t);
	rc = ntp_timesync_eps(&t, 1795887954.0 + 60.0, &eps, &why);
	CHECK(rc < 0 && !(t.have & NTP_HAVE_DEST) && strstr(why, "no time"), "real 1 local zone: rc %d (%s)", rc, why);

	/* the capture after the next poll */
	memset(&t, 0, sizeof(t));
	ntp_parse_show(slurp(dir, "real_show_2.txt"), &t);
	ntp_parse_status(slurp(dir, "real_status_2.txt"), &t);
	rc = ntp_timesync_eps(&t, (double)t.dest_utc + 60.0, &eps, &why);
	CHECK(rc == 0 && t.packets == 11 && t.packets_status == 11, "real 2: rc %d (%s), packets %ld", rc, why, t.packets);
	printf("real 2: eps %.3f ms (offset %.3f, delay %.3f, root %.3f ms), jitter %.3f ms\n", eps * 1e3,
	       t.offset * 1e3, t.delay * 1e3, t.root_delay / 2 * 1e3 + t.root_dispersion * 1e3, t.jitter * 1e3);
}

/* synthetic (made by hand from the real format): missing fields, garbage, bad servers */
static const char show_ok[] =
	"ServerName=ntp.example\nServerAddress=192.0.2.1\nPollIntervalUSec=8min 32s\n"
	"NTPMessage={ Leap=0, Version=4, Mode=4, Stratum=2, Precision=-23, RootDelay=10.5ms, RootDispersion=500us, Reference=C0000201, "
	"OriginateTimestamp=Sat 2026-11-28 17:45:54 UTC, ReceiveTimestamp=Sat 2026-11-28 17:45:54 UTC, TransmitTimestamp=Sat 2026-11-28 17:45:54 UTC, "
	"DestinationTimestamp=Sat 2026-11-28 17:45:54 UTC, Ignored=no, PacketCount=3, Jitter=1.5ms }\nFrequency=-131072\n";
static const char status_ok[] =
	"       Server: 192.0.2.1 (ntp.example)\nPoll interval: 8min 32s (min: 32s; max 34min 8s)\n         Leap: normal\n"
	"Root distance: 5.75ms (max: 5s)\n       Offset: -250us\n        Delay: 2ms\n       Jitter: 1.5ms\n Packet count: 3\n";

static void synth_eps(const char *name, const char *show, const char *status, int want_rc, double want_eps, const char *want_why)
{
	ntp_timesync_t t;
	const char *why = "";
	double eps;
	int rc;

	memset(&t, 0, sizeof(t));
	if (show)
		ntp_parse_show(show, &t);
	if (status)
		ntp_parse_status(status, &t);
	rc = ntp_timesync_eps(&t, 1795887954.0 + 60.0, &eps, &why);
	CHECK(rc == want_rc, "%s: rc %d, want %d (%s)", name, rc, want_rc, why);
	if (!rc && !want_rc)
		CHECK(fabs(eps - want_eps) < 1e-9, "%s: eps %.6f ms, want %.6f", name, eps * 1e3, want_eps * 1e3);
	if (rc < 0 && want_why)
		CHECK(strstr(why, want_why) != NULL, "%s: why '%s', want '%s'", name, why, want_why);
}

static char *replace(const char *s, const char *from, const char *to)
{
	static char bufs[4][4096];
	static int k;
	char *b = bufs[k++ % 4];
	const char *p = strstr(s, from);

	if (!p) {
		snprintf(b, 4096, "%s", s);
		return b;
	}
	snprintf(b, 4096, "%.*s%s%s", (int)(p - s), s, to, p + strlen(from));
	return b;
}

static void test_synthetic(void)
{
	ntp_timesync_t t;
	char big[20000];
	unsigned i;

	/* 0.25 + 2/2 + 10.5/2 + 0.5 = 7.0 ms */
	synth_eps("ok", show_ok, status_ok, 0, 7.0e-3, NULL);
	memset(&t, 0, sizeof(t));
	ntp_parse_show(show_ok, &t);
	CHECK(fabs(t.frequency_ppm + 2.0) < 1e-12 && NEAR(t.poll_interval, 512.0) && t.stratum == 2, "ok: freq %g poll %g", t.frequency_ppm, t.poll_interval);
	/* no status: no offset and delay (the timestamps are to the second only) */
	synth_eps("no status", show_ok, NULL, -1, 0.0, "no offset");
	/* status only: the root distance from it, no time of the exchange */
	synth_eps("status only", NULL, status_ok, -1, 0.0, "no time");
	/* no root delay and dispersion in the message, the status' root distance: 0.25 + 1 + 5.75 */
	synth_eps("root distance", replace(replace(show_ok, "RootDelay=10.5ms, ", ""), "RootDispersion=500us, ", ""), status_ok, 0, 7.0e-3, NULL);
	synth_eps("no root", replace(replace(show_ok, "RootDelay=10.5ms, ", ""), "RootDispersion=500us, ", ""),
		  replace(status_ok, "Root distance: 5.75ms (max: 5s)\n", ""), -1, 0.0, "no root");
	synth_eps("no offset", show_ok, replace(status_ok, "       Offset: -250us\n", ""), -1, 0.0, "no offset");
	synth_eps("offset n/a", show_ok, replace(status_ok, "-250us", "n/a"), -1, 0.0, "no offset");
	synth_eps("delay negative", show_ok, replace(status_ok, "Delay: 2ms", "Delay: -2ms"), -1, 0.0, "no offset");
	synth_eps("leap 3", replace(show_ok, "Leap=0", "Leap=3"), status_ok, -1, 0.0, "leap 3");
	synth_eps("stratum 0", replace(show_ok, "Stratum=2", "Stratum=0"), status_ok, -1, 0.0, "stratum");
	synth_eps("stratum 16", replace(show_ok, "Stratum=2", "Stratum=16"), status_ok, -1, 0.0, "stratum");
	synth_eps("packets differ", show_ok, replace(status_ok, "Packet count: 3", "Packet count: 4"), -1, 0.0, "changed");
	synth_eps("no message", replace(show_ok, "NTPMessage=", "NTPMessageX="), status_ok, -1, 0.0, "no time");
	synth_eps("message unclosed", replace(show_ok, "Jitter=1.5ms }", "Jitter=1.5ms"), status_ok, -1, 0.0, NULL);
	synth_eps("bad date", replace(show_ok, "DestinationTimestamp=Sat 2026-11-28 17:45:54 UTC", "DestinationTimestamp=Sat 2026-13-28 17:45:54 UTC"), status_ok, -1, 0.0, "no time");
	synth_eps("date n/a", replace(show_ok, "DestinationTimestamp=Sat 2026-11-28 17:45:54 UTC", "DestinationTimestamp=n/a"), status_ok, -1, 0.0, "no time");
	synth_eps("bad root delay", replace(show_ok, "RootDelay=10.5ms", "RootDelay=lots"), replace(status_ok, "Root distance: 5.75ms (max: 5s)\n", ""), -1, 0.0, "no root");
	/* a poll interval missing: 2048 s assumed for the age; an exchange 60 s old is fine */
	synth_eps("no poll", replace(show_ok, "PollIntervalUSec=8min 32s\n", ""), status_ok, 0, 7.0e-3, NULL);
	/* CR LF lines */
	synth_eps("crlf", replace(replace(show_ok, "Frequency=-131072\n", "Frequency=-131072\r\n"), "\n", "\r\n"),
		  replace(status_ok, "Packet count: 3\n", "Packet count: 3\r\n"), 0, 7.0e-3, NULL);
	/* empty, garbage, binary, very long lines: nothing taken, nothing crashes */
	synth_eps("empty", "", "", -1, 0.0, "no offset");
	synth_eps("garbage", "=\n==\n=}{\nNTPMessage={,,,=,=}\nNTPMessage=}\nNTPMessage={\n", ":\n::\nOffset:\nDelay: ms\nOffset: +\n", -1, 0.0, "no offset");
	for (i = 0; i < sizeof(big) - 1; i++)
		big[i] = (char)(1 + (i * 7919u) % 255);
	big[sizeof(big) - 1] = '\0';
	synth_eps("binary", big, big, -1, 0.0, NULL);
	memset(big, 'x', sizeof(big) - 1);
	memcpy(big, "NTPMessage={ Leap=", 18);
	synth_eps("long line", big, big, -1, 0.0, NULL);
	/* "Root distance: 1.037ms (max: 5s)" with something glued: not taken */
	memset(&t, 0, sizeof(t));
	ntp_parse_status("Root distance: 1.037msX\n", &t);
	CHECK(!(t.have & NTP_HAVE_ROOT_DIST), "root distance glued");
}

#ifdef TEST_NTP_HOOKS

static double mono(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void write_script(const char *path, const char *body)
{
	FILE *f = fopen(path, "w");

	if (!f) {
		printf("FAIL: %s can't be written\n", path);
		exit(1);
	}
	fprintf(f, "#!/bin/sh\n%s", body);
	fclose(f);
	chmod(path, 0755);
}

/* the "main loop": clock_ntp_get() at 1 kHz for secs, each call timed */
static double spin(double secs, clock_ntp_t *n, int *got)
{
	double end = mono() + secs, a, worst = 0.0;
	struct timespec ms = { 0, 1000000L };

	while ((a = mono()) < end) {
		double b;

		if (clock_ntp_get(n) == 1)
			(*got)++;
		b = mono();
		if (b - a > worst)
			worst = b - a;
		nanosleep(&ms, NULL);
	}
	return worst;
}

static int helper_case(const char *name, const char *work)
{
	char script[1024], body[4096], text[400], pidfile[1100];
	clock_ntp_t n;
	double worst, t0, stop_s;
	int got = 0, expect_state = CLOCK_NTP_UNSYNC;
	double run_s = 4.0;
	FILE *f;

	memset(&n, 0, sizeof(n));
	n.state = CLOCK_NTP_UNKNOWN;
	snprintf(script, sizeof(script), "%s/fake_timedatectl_%s", work, name);
	snprintf(pidfile, sizeof(pidfile), "%s/fake_%s.pid", work, name);
	unlink(pidfile);
	if (!strcmp(name, "good")) {
		/* the synthetic exchange, a minute ago */
		char date[64], dest[100], path[1100];
		time_t ago = time(NULL) - 60;
		struct tm tm;

		gmtime_r(&ago, &tm);
		strftime(date, sizeof(date), "%a %Y-%m-%d %H:%M:%S UTC", &tm);
		snprintf(dest, sizeof(dest), "DestinationTimestamp=%s", date);
		snprintf(path, sizeof(path), "%s/show.txt", work);
		f = fopen(path, "w");
		if (f) {
			fputs(replace(show_ok, "DestinationTimestamp=Sat 2026-11-28 17:45:54 UTC", dest), f);
			fclose(f);
		}
		snprintf(path, sizeof(path), "%s/status.txt", work);
		f = fopen(path, "w");
		if (f) {
			fputs(status_ok, f);
			fclose(f);
		}
		snprintf(body, sizeof(body), "case \"$2\" in show-timesync) cat '%s/show.txt';; timesync-status) cat '%s/status.txt';; esac\n", work, work);
		expect_state = CLOCK_NTP_SYNC;
	} else if (!strcmp(name, "hang"))
		snprintf(body, sizeof(body), "echo $$ > '%s'\necho ServerName=x\nexec sleep 60\n", pidfile);
	else if (!strcmp(name, "flood"))
		snprintf(body, sizeof(body), "echo $$ > '%s'\nexec yes NTPMessage={\n", pidfile);
	else if (!strcmp(name, "garbage"))
		snprintf(body, sizeof(body), "head -c 3000 /dev/urandom\n");
	else if (!strcmp(name, "fds"))
		/* what the child has: descriptors, signal mask, ignored signals, process group */
		snprintf(body, sizeof(body), "{ ls /proc/$$/fd | tr '\\n' ' '; echo; grep -E 'SigBlk|SigIgn' /proc/$$/status; "
			 "echo pgid $(ps -o pgid= -p $$) pid $$; env; } > '%s/fds.txt'\nexit 1\n", work);
	else if (!strcmp(name, "fail"))
		snprintf(body, sizeof(body), "echo 'Failed to query server' >&2\nexit 1\n");
	else if (!strcmp(name, "stall")) {
		snprintf(body, sizeof(body), "exit 1\n");
		expect_state = CLOCK_NTP_UNKNOWN;
		run_s = 20.0;
	} else if (!strcmp(name, "missing")) {
		snprintf(script, sizeof(script), "%s/does_not_exist", work);
		body[0] = '\0';
	} else if (!strcmp(name, "once")) {
		/* it fails at the first read: never run again, though a read every second is asked */
		snprintf(body, sizeof(body), "echo run >> '%s/once_runs.txt'\nexit 1\n", work);
		snprintf(text, sizeof(text), "%s/once_runs.txt", work);
		unlink(text);
		setenv("TEST_NTP_PERIOD_S", "1", 1);
	} else {
		printf("unknown case %s\n", name);
		return 1;
	}
	/* timedatectl missing, failing, hanging or flooding at the first read: the capability check
	 * fails, NTP unavailable for the run (unknown; garbage with exit 0 is read: not synchronised) */
	if (!strcmp(name, "hang") || !strcmp(name, "flood") || !strcmp(name, "fds") || !strcmp(name, "fail")
	 || !strcmp(name, "missing") || !strcmp(name, "once"))
		expect_state = CLOCK_NTP_UNKNOWN;
	if (body[0])
		write_script(script, body);
	setenv("TEST_NTP_TIMEDATECTL", script, 1);
	setenv("TEST_NTP_FORCE_TIMESYNCD", "1", 1);
	if (!strcmp(name, "stall"))
		setenv("TEST_NTP_STALL_S", "60", 1);
	t0 = mono();
	clock_ntp_start();
	worst = spin(run_s, &n, &got);
	clock_ntp_describe(&n, text, sizeof(text));
	printf("%s: state %d, %d copies, the longest get %.1f us, after %.1f s: %s\n", name, n.state, got, worst * 1e6, mono() - t0, text);
	CHECK(n.state == expect_state, "%s: state %d, want %d", name, n.state, expect_state);
	CHECK(worst < 1e-3, "%s: a get took %.3f ms", name, worst * 1e3);
	if (!strcmp(name, "good"))
		CHECK(fabs(n.eps - 7.0e-3) < 1e-9 && n.source == CLOCK_NTP_SRC_TIMESYNCD, "good: eps %g", n.eps);
	if (!strcmp(name, "stall"))
		CHECK(strstr(n.why, "disabled") != NULL, "stall: why '%s'", n.why);
	if (expect_state == CLOCK_NTP_UNKNOWN && strcmp(name, "stall"))
		CHECK(strstr(n.why, "NTP unavailable") != NULL, "%s: why '%s'", name, n.why);
	if (!strcmp(name, "once")) {
		int runs = 0;
		char line[64];

		snprintf(text, sizeof(text), "%s/once_runs.txt", work);
		f = fopen(text, "r");
		while (f && fgets(line, sizeof(line), f))
			runs++;
		if (f)
			fclose(f);
		CHECK(runs == 1, "once: timedatectl run %d times in %.0f s with a read every second, want 1", runs, run_s);
	}
	/* the child killed and reaped */
	f = fopen(pidfile, "r");
	if (f) {
		int pid = 0;

		if (fscanf(f, "%d", &pid) == 1 && pid > 0)
			CHECK(kill(pid, 0) < 0, "%s: the child %d still there", name, pid);
		fclose(f);
	}
	t0 = mono();
	clock_ntp_stop();
	stop_s = mono() - t0;
	printf("%s: stop took %.3f s\n", name, stop_s);
	CHECK(stop_s < 1.2, "%s: the stop took %.3f s", name, stop_s);
	/* after a stop or a disabled helper: unknown, no waiting */
	CHECK(clock_ntp_get(&n) == -1 && n.state == CLOCK_NTP_UNKNOWN, "%s: after the stop", name);
	return 0;
}

#endif

int main(int argc, char **argv)
{
	if (argc >= 4 && !strcmp(argv[1], "--helper")) {
#ifdef TEST_NTP_HOOKS
		helper_case(argv[2], argv[3]);
#else
		printf("a build with TEST_NTP_HOOKS needed\n");
		return 1;
#endif
	} else {
		test_timespan();
		test_real(argc > 1 ? argv[1] : "clock_ntp");
		test_synthetic();
	}
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails ? 1 : 0;
}
