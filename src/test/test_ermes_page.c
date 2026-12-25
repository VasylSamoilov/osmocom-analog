/* ERMES messages from the control socket: taken, refused, sent, repeated, cancelled */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../libmobile/clock_monitor.h"
#include "../libmobile/clock_ntp.h"
#include "../ermes/ermes.h"

/* the parts of the program that are not used */
sender_t *sender_head = NULL;
int dsp_buffer = 0;
int sample_clock_active(void);
int sample_clock_active(void) { return 1; }
double get_time(void);
double get_time(void) { return (double)time(NULL); }
void clock_ntp_start(void) { }
int clock_ntp_get(clock_ntp_t *n) { n->state = CLOCK_NTP_UNKNOWN; return -1; }
void clock_ntp_describe(const clock_ntp_t *n, char *buf, size_t size) { (void)n; snprintf(buf, size, "unknown"); }

static ermes_t ermes;
static double now_s = 1700000000.0;
static double test_time(void) { return now_s; }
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

static const char *page(const char *args)
{
	char request[1000];

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"ermes.page\",\"args\":{%s}}", args);
	return ask(request);
}

static int is(const char *addr, const char *value)
{
	char request[120], expected[120];

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"ermes/queue%s\"}", addr);
	snprintf(expected, sizeof(expected), "\"value\":%s}", value);
	return strstr(ask(request), expected) != NULL;
}

/* time slots of the network, 0.75 s each */
static void run(int slots)
{
	while (slots--) {
		ermes_scheduler_next_batch(&ermes);
		now_s += 0.75;
	}
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_ermes_page.sock" };
	ermes_network_t net = { .zone = 2, .country = 1, .operator = 2, .fsi = ERMES_FSI_ALL };
	const ermes_msg_t *m;

	logging_init();
	ermes_book_save_mode = ERMES_BOOK_SAVE_OFF;
	ermes_time_source = test_time;
	ermes_tx_latency = 0.0;
	ermes_utc_relock = 0;

	check(pages_open("ermes", &ermes_pages) == 0 && control_start("test", "1", "./test_ermes_page.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;

	check(strstr(page("\"to\":\"100\""), "No transmitter") != NULL, "refused without a transmitter");
	ermes.sender.kanal = "1";
	ermes.channel = 1;
	ermes.net = net;
	sender_head = &ermes.sender;

	check(strstr(page("\"to\":\"100\",\"text\":\"Hello\""), "\"result\":{\"msg\":1}") != NULL, "a message is taken");
	m = ermes_queue.head;
	check(m && m->page.local_address == 100 && m->page.category == ERMES_CAT_ALPHA && !strcmp(m->text, "Hello"), "one with a text is alphanumeric");
	check(is("/1.text", "\"Hello\""), "its text in the queue");
	check(strstr(page("\"to\":\"200\",\"type\":\"numeric\",\"text\":\"12\",\"priority\":\"high\",\"repeat\":2,\"interval\":30,\"alert\":3,\"urgent\":true"), "\"msg\":2") != NULL, "one with everything");
	m = m->next;
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"ermes\"}"), "\"choices\":[\"default\",\"low\",\"normal\",\"high\"]") != NULL, "the words of the priority");
	check(m && m->page.category == ERMES_CAT_NUMERIC && m->priority == ERMES_PRIORITY_HIGH && m->retransmit == 2 && m->retransmit_window == 60 && m->page.alert == 3 && m->page.urgent, "as it was given");
	check(strstr(page("\"to\":\"tempgroup:101 202\",\"text\":\"group\""), "\"msg\":3") && is("/3.to", "\"tempgroup of 2\""), "a group call");
	check(strstr(page("\"to\":\"300\",\"delay\":600"), "\"msg\":4") && is("/4.type", "\"tone\"") && is("/4.due", "600"), "a tone for later");
	check(strstr(page("\"to\":\"12x\""), "EINVAL") && strstr(page("\"to\":\"100 200\""), "Too many addresses"), "addresses that do not exist");
	check(strstr(page("\"to\":\"100\",\"at\":\"25:00\""), "not HH:MM") && strstr(page("\"to\":\"100\",\"at\":\"10:00 ssn=1\""), "EINVAL"), "times that do not exist");
	check(strstr(page("\"to\":\"100\",\"text\":\"x\",\"repeat\":15,\"interval\":3000"), "ERANGE") != NULL, "repeated over too long a time");
	check(strstr(page("\"to\":\"100\",\"type\":\"remote\",\"text\":\"pa add 99\""), "0..63") != NULL, "remote programming with a wrong value");
	check(is(".waiting", "4") && is(".taken", "4"), "four in the queue");

	check(strstr(ask("{\"op\":\"do\",\"addr\":\"ermes/queue/4.cancel\"}"), "\"ok\":true") && is(".waiting", "3"), "one is cancelled");
	/* 12 s: every receiver had its batch once, the group its address and not yet its text */
	run(16);
	check(is("/2.sent", "1") && !is("/2.due", "0"), "one is sent and waits for its repetition");
	run(16 * 10);
	check(is(".waiting", "0") && is(".sent_count", "5") && is(".cancelled", "1") && !ermes_queue.head, "all are sent: one, three times, the group");

	page("\"to\":\"tempgroup:101 202\",\"text\":\"group\"");
	while (ermes_queue.head->group->ctap < 0)
		run(1);
	check(is("/5.state", "\"sending\"") && strstr(ask("{\"op\":\"do\",\"addr\":\"ermes/queue/5.cancel\"}"), "EBUSY"), "a group call under way is not cancelled");
	run(40);
	check(is(".sent_count", "6") && is(".waiting", "0"), "and is sent");

	page("\"to\":\"100\",\"delay\":600");
	ermes_queue_flush(&ermes_queue);
	check(is(".waiting", "0") && is(".sent_count", "6"), "the queue is emptied");

	{
		static const int priorities[] = { ERMES_PRIORITY_LOW, ERMES_PRIORITY_NORMAL };
		static const char *const names[] = { "low", "normal" };
		char args[80];
		int i;

		for (i = 0; i < 2; i++) {
			snprintf(args, sizeof(args), "\"to\":\"100\",\"text\":\"x\",\"priority\":\"%s\"", names[i]);
			page(args);
			m = ermes_queue.head;
			check(m && m->priority == priorities[i], names[i]);
			ermes_queue_flush(&ermes_queue);
		}
	}

	pages_close();
	control_stop();
	close(fd);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
