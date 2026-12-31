/* recalibrate: why a valid result is not stored, as the "ended" event of the control socket and the JSON text tell it */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../recalibrate/progress.h"

void osmo_cc_set_log_cat(int cc_log_cat);
void osmo_cc_set_log_cat(int __attribute__((unused)) cc_log_cat) {}

static int fails;
static double now;
static const char SUBSCRIBE[] = "{\"op\":\"subscribe\",\"addr\":\"calibration\"}\n";

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static const char *label(int __attribute__((unused)) system, int __attribute__((unused)) id)
{
	return "none";
}

static int client(const char *path)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX };
	int fd = socket(AF_UNIX, SOCK_STREAM, 0);

	strcpy(a.sun_path, path);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0) {
		close(fd);
		return -1;
	}
	return fd;
}

/* What the program has sent so far */
static const char *take(int fd)
{
	static char text[65536];
	size_t len = 0;
	ssize_t n;
	int i;

	for (i = 0; i < 3; i++)
		control_poll(now += 0.01);
	while (len < sizeof(text) - 1 && (n = recv(fd, text + len, sizeof(text) - 1 - len, MSG_DONTWAIT)) > 0)
		len += n;
	text[len] = '\0';
	return text;
}

/* One run to its end; the events the client has got */
static const char *run(int fd, const char *error, const char *stored, const char *not_stored, const calibrate_result_t *result)
{
	static char got[65536];

	progress_end(result, error, stored, not_stored);
	snprintf(got, sizeof(got), "%s", take(fd));
	return got;
}

static void test_quote(void)
{
	char buf[64];

	check(progress_quote(buf, sizeof(buf), "(not stored: a \"b\" \\ c)") == 0 && !strcmp(buf, "\"(not stored: a \\\"b\\\" \\\\ c)\""), "quote: quotes and backslash escaped");
	check(progress_quote(buf, sizeof(buf), "x\n\t\x01y") == 0 && !strcmp(buf, "\"x\\u000a\\u0009\\u0001y\""), "quote: control characters escaped");
	check(progress_quote(buf, sizeof(buf), "a\xff" "b\xc3") == 0 && !strcmp(buf, "\"a\\ufffdb\\ufffd\""), "quote: bytes that are no UTF-8 become U+FFFD");
	check(progress_quote(buf, sizeof(buf), "\xc3\xa4") == 0 && !strcmp(buf, "\"\xc3\xa4\""), "quote: valid UTF-8 kept");
	check(progress_quote(buf, 8, "0123456789") == -ENOSPC, "quote: too small is refused");
}

int main(void)
{
	char dir[] = "recal-progress-XXXXXX", cwd[200], path[300];
	calibrate_config_t config;
	calibrate_result_t *result = calloc(1, sizeof(*result));
	const char *got;
	int fd;

	logging_init();
	test_quote();
	if (!mkdtemp(dir) || !getcwd(cwd, sizeof(cwd)) || !result)
		return 1;
	memset(&config, 0, sizeof(config));
	snprintf(path, sizeof(path), "%s/%s/s", cwd, dir);
	result->valid = 1;
	result->ppm_offset = 1.5;

	/* a valid result that is not stored: the reason is in the event, escaped */
	progress_start(path, &config, 0.0, label);
	fd = client(path);
	check(fd >= 0, "client connected");
	control_poll(now += 0.01);
	send(fd, SUBSCRIBE, sizeof(SUBSCRIBE) - 1, MSG_NOSIGNAL);
	take(fd);
	got = run(fd, NULL, "", "(not stored: a \"q\" \xff)", result);
	check(strstr(got, "\"addr\":\"calibration.ended\"") && strstr(got, "\"success\":true")
	      && strstr(got, "\"not_stored\":\"(not stored: a \\\"q\\\" \\ufffd)\""), "ended: success, not_stored carried and escaped");
	check(!strstr(got, "\"stored\":\""), "ended: no stored file told when not stored");
	close(fd);

	/* a stored result: no not_stored, even if a text is given */
	progress_start(path, &config, 0.0, label);
	fd = client(path);
	control_poll(now += 0.01);
	send(fd, SUBSCRIBE, sizeof(SUBSCRIBE) - 1, MSG_NOSIGNAL);
	take(fd);
	got = run(fd, NULL, "/x/cal", "(not stored: ignored)", result);
	check(strstr(got, "\"stored\":\"/x/cal\"") && !strstr(got, "\"not_stored\":\""), "ended: stored, no not_stored");
	close(fd);

	/* no result: the error, no not_stored */
	progress_start(path, &config, 0.0, label);
	fd = client(path);
	control_poll(now += 0.01);
	send(fd, SUBSCRIBE, sizeof(SUBSCRIBE) - 1, MSG_NOSIGNAL);
	take(fd);
	got = run(fd, "no confirmed tower", "", "(not stored: x)", result);
	check(strstr(got, "\"success\":false") && strstr(got, "\"error\":\"no confirmed tower\"") && !strstr(got, "\"not_stored\":\""), "ended: failure, no not_stored");
	close(fd);

	progress_start(path, &config, 0.0, label);
	fd = client(path);
	control_poll(now += 0.01);
	send(fd, SUBSCRIBE, sizeof(SUBSCRIBE) - 1, MSG_NOSIGNAL);
	take(fd);
	got = run(fd, NULL, "", NULL, result);
	check(strstr(got, "\"success\":true") && !strstr(got, "\"not_stored\":\""), "ended: NULL not_stored, field absent");
	close(fd);

	rmdir(dir);
	free(result);
	printf("%s\n", fails ? "FAILED" : "all ok");
	return fails ? 1 : 0;
}
