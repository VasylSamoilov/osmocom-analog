/* The time of the DCF77 transmitter through the receiver, on the control socket */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../dcf77/dcf77.h"

#define RATE	48000

static int fails, fd;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static const char *ask(const char *request)
{
	static char text[65536];
	static double now;
	ssize_t n;
	int i;

	if (send(fd, request, strlen(request), 0) < 0 || send(fd, "\n", 1, 0) < 0)
		return "";
	for (i = 0; i < 3; i++)
		control_poll(now += 1.0);
	n = recv(fd, text, sizeof(text) - 1, MSG_DONTWAIT);
	text[(n > 0) ? n : 0] = '\0';
	return text;
}

/* The answers and events of 130 s from the time on: two whole minutes */
static const char *receive(time_t from)
{
	dcf77_t *dcf77 = dcf77_create(RATE, 1, 1, 0);
	sample_t samples[RATE / 10];
	int i;

	dcf77_tx_start(dcf77, from, 0.0);
	for (i = 0; i < 1300; i++) {
		dcf77_encode_baseband(dcf77, samples, RATE / 10);
		dcf77_decode_baseband(dcf77, samples, RATE / 10);
	}
	dcf77_destroy(dcf77);
	return ask("{\"op\":\"get\",\"addr\":\"dcf77/time\"}");
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_dcf77_time.sock" };
	const char *got;

	setenv("TZ", "Europe/Berlin", 1);
	logging_init();
	dcf77_init(0);
	check(dcf77_control_add() == 0 && control_start("test", "1", "./test_dcf77_time.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"dcf77/time\"}"), "\"dcf77/time.time\":\"\",\"dcf77/time.age\":null,\"dcf77/time.frames\":0") != NULL, "no time yet");
	ask("{\"op\":\"subscribe\",\"addr\":\"dcf77/time\",\"every\":1000}");
	/* 2026-01-15 12:29:55 UTC */
	got = receive(1768480195);
	check(strstr(got, "\"addr\":\"dcf77/time.received\"") && strstr(got, "\"values\":{\"time\":\"2026-01-15T13:31:00+01:00\",\"zone_change\":false,\"leap_second\":false,"), "winter time");
	/* 2026-07-15 12:29:55 UTC */
	got = receive(1784118595);
	check(strstr(got, "\"values\":{\"time\":\"2026-07-15T14:31:00+02:00\",") != NULL, "summer time");
	/* 2026-10-25 00:29:55 UTC, summer time ends at 01:00 UTC */
	got = receive(1792888195);
	check(strstr(got, "\"time\":\"2026-10-25T02:31:00+02:00\",\"zone_change\":true") != NULL, "the hour before the change");

	close(fd);
	control_stop();
	dcf77_control_remove();
	dcf77_exit();
	printf("\n%s\n", fails ? "FAILED" : "all passed");
	return fails ? 1 : 0;
}
