/* FLEX messages from the control socket: taken, refused, sent, repeated, cancelled */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "../libcontrol/control.h"

#define main flexpager_main
int flexpager_main(int argc, char *argv[]);
#include "../flex/main.c"
#undef main

static flex_t flex;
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

static const char *action(const char *name, const char *args)
{
	char request[5000];

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"flex.%s\",\"args\":{%s}}", name, args);
	return ask(request);
}

/* The number of the message, or 0 */
static int page(const char *args)
{
	const char *p = strstr(action("page", args), "\"msg\":");

	return p ? atoi(p + 6) : 0;
}

static int is(int number, const char *name, const char *value)
{
	char request[120], expected[120];

	if (number)
		snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"flex/queue/%d.%s\"}", number, name);
	else
		snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"flex/queue.%s\"}", name);
	snprintf(expected, sizeof(expected), "\"value\":%s}", value);
	return strstr(ask(request), expected) != NULL;
}

static const char *cancel(int number)
{
	char request[120];

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"flex/queue/%d.cancel\"}", number);
	return ask(request);
}

static void frame(int count)
{
	while (count--) {
		flex_get_next_frame(&flex);
		sample_clock_advance(15, 8);
	}
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_flex_page.sock" };
	char text[1000], args[1200];
	const char *answer;
	int n, i;

	logging_init();
	sample_clock_set_start(1700000000.0);
	sample_clock_start();
	if (flex_scheduler_init(&flex) < 0)
		return 1;
	flex.sender.kanal = "1";
	flex.network_mode = 1;
	flex.sched_ers_done = 1;
	flex.state = FLEX_STATE_NET_FRAME;
	flex.fixed_speed = flex.td_collapse = -1;
	flex.num_transmissions = 1;
	flex.max_message_number = 63;
	sender_head = &flex.sender;

	check(pages_open("flex", &flex_pages) == 0 && control_start("test", "1", "./test_flex_page.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;

	check(strstr(action("page", "\"to\":\"1234567\",\"text\":\"x\""), "ENODEV") != NULL, "refused without a transmitter");
	flex.tx = 1;
	n = page("\"to\":\"1234567\",\"text\":\"Hello<LF>\"");
	check(n && flex.msg_list && flex.msg_list->capcode == 1234567 && flex.msg_list->msg_type == FLEX_MSG_TYPE_ALPHA && !strcmp(flex.msg_list->data, "Hello\n") && flex.msg_list->speed == 1600, "a message is taken as it was given");
	check(is(n, "to", "\"1234567\"") && is(n, "type", "\"alpha\"") && is(n, "state", "\"waiting\"") && is(n, "due", "0"), "and shown");
	frame(1);
	check(is(0, "sent_count", "1") && is(0, "waiting", "0") && !flex.msg_list, "and sent");

	check(strstr(action("page", "\"to\":\"0\",\"text\":\"x\""), "invalid capcode") && strstr(action("page", "\"to\":\"\",\"text\":\"x\""), "EINVAL"), "capcodes that do not exist");
	check(strstr(action("page", "\"to\":\"1234567\",\"type\":\"hex\",\"text\":\"XY\""), "EINVAL") != NULL, "a text that is not hex");
	check(strstr(action("page", "\"to\":\"1234567\",\"text\":\"\320\226\""), "EINVAL") != NULL, "a character that the codepage does not have");
	check(strstr(action("page", "\"to\":\"1234567\",\"charset\":\"none\",\"text\":\"x\""), "not a FLEX codepage") != NULL, "a codepage that does not exist");
	check(strstr(action("page", "\"to\":\"1234567\",\"msgnum\":64"), "ERANGE") != NULL, "a number out of range");
	check(!flex.msg_list && is(0, "taken", "1"), "nothing of these in the queue");

	n = page("\"to\":\"1234567\",\"type\":\"numeric\",\"text\":\"12\",\"polarity\":\"inverted\",\"speed\":\"3200-4fsk\",\"phase\":\"c\",\"priority\":\"high\"");
	check(n && flex.msg_list->polarity == -1.0 && flex.msg_list->speed == 3200 && flex.msg_list->modulation_type == FLEX_MOD_4FSK && flex.msg_list->phase == 2 && flex.msg_list->priority == 1, "options");
	check(strstr(cancel(n), "\"ok\":true") && !flex.msg_list && is(0, "cancelled", "1"), "cancelled");
	n = page("\"to\":\"1234567\",\"text\":\"x\",\"priority\":\"low\"");
	check(n && flex.msg_list->priority == 0 && strstr(cancel(n), "\"ok\":true"), "a low priority is a normal one");
	check(strstr(action("page", "\"text\":\"x\""), "to is missing") != NULL, "a pager is required");
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"flex\"}"), "\"generic-generic-kanji\"]") && strstr(ask("{\"op\":\"list\",\"addr\":\"flex\"}"), "\"result\":[{\"name\":\"idle_frames\","), "list tells the codepages and the results");

	n = page("\"to\":\"1234567\",\"text\":\"x\",\"repeat\":2,\"interval\":18.75,\"delay\":7.5");
	check(n && is(n, "due", "7.5") && is(n, "repeat", "2"), "to be sent later");
	{
		char request[80];

		snprintf(request, sizeof(request), "{\"op\":\"list\",\"addr\":\"flex/queue/%d\"}", n);
		answer = ask(request);
		check(strstr(answer, "{\"name\":\"due\",\"type\":\"double\",\"unit\":\"s\",\"ticks\":true") && strstr(answer, "{\"name\":\"queued_at\",\"type\":\"time\"")
		   && !strstr(answer, "\"name\":\"waiting\""), "due counts in frames and is marked, the rest are moments");
	}
	frame(3);
	check(is(n, "sent", "0"), "not yet");
	frame(1);
	check(is(n, "sent", "1") && is(n, "due", "18.75"), "sent, again after the interval");
	frame(9);
	check(is(n, "sent", "1") && is(n, "due", "1.875"), "not before it");
	frame(1);
	check(is(n, "sent", "2"), "and again");
	check(strstr(cancel(n), "\"ok\":true") && !flex.msg_list, "the last one is cancelled");

	memset(text, 'A', 800);
	text[800] = '\0';
	snprintf(args, sizeof(args), "\"to\":\"1234567\",\"type\":\"hex\",\"text\":\"%s\",\"repeat\":1,\"interval\":18.75", text);
	n = page(args);
	frame(1);
	check(n && flex.msg_list->total_fragments == 2 && is(n, "state", "\"sending\"") && is(n, "sent", "0"), "one of two frames keeps its number");
	check(strstr(cancel(n), "EBUSY") != NULL, "it is not cancelled between them");
	snprintf(args, sizeof(args), "{\"op\":\"get\",\"addr\":\"flex/queue/%d.text\"}", n);
	check(strstr(ask(args), text) != NULL, "nor loses its text");
	frame(1);
	check(is(n, "state", "\"waiting\"") && is(n, "sent", "1") && is(n, "due", "18.75") && is(0, "sent_count", "4"), "sent once");
	check(strstr(cancel(n), "\"ok\":true") && !flex.msg_list && is(0, "waiting", "0"), "then it is");

	n = page("\"to\":\"1234567 1234569\",\"text\":\"group\"");
	check(n && is(n, "to", "\"tempgroup of 2\"") && is(n, "text", "\"group\"") && is(0, "waiting", "1"), "a group is one message");
	check(strstr(cancel(n), "EBUSY") != NULL, "that is not cancelled");
	for (i = 0; i < 20 && flex.msg_list; i++)
		frame(1);
	check(!flex.msg_list && is(0, "sent_count", "5") && is(0, "waiting", "0"), "and sent");

	n = page("\"to\":\"1234567\",\"type\":\"secure\",\"sectype\":\"regack\",\"text\":\"\"");
	check(n && flex.msg_list && !strcmp(flex.msg_list->data, "="), "a registration acknowledgment needs no text");
	cancel(n);
	snprintf(args, sizeof(args), "\"to\":\"1234567\",\"type\":\"secure\",\"sectype\":\"regack\",\"text\":\"%s\"", text);
	n = page(args);
	check(n && flex.msg_list && !strcmp(flex.msg_list->data, "="), "and does not send one");
	cancel(n);

	answer = action("sysmsg", "\"to\":\"home\",\"text\":\"test\"");
	check(strstr(answer, "\"msg\":") && flex.msg_list && flex.msg_list->capcode == FLEX_ADDR_OPER_MSG_MIN - FLEX_SHORT_ADDR_OFFSET + 1 && flex.msg_list->sysmsg_method == 'b', "a system message");
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);
	check(strstr(action("ers", ""), "\"ok\":true") && flex.state == FLEX_STATE_NET_ERS, "synchronization");

	flex.network_mode = 0;
	flex.no_ers = 1;
	flex.state = FLEX_STATE_IDLE;
	check(strstr(action("page", "\"to\":\"1234567\",\"text\":\"x\",\"repeat\":1"), "ENOTSUP") != NULL, "no repeat without a network");
	n = page("\"to\":\"1234567\",\"text\":\"x\"");
	frame(1);
	check(n && strstr(cancel(n), "EBUSY") && is(n, "state", "\"sending\""), "sent in four frames");
	frame(3);
	check(!flex.msg_list && is(0, "sent_count", "6"), "sent once");

	page("\"to\":\"1234567\",\"text\":\"x\"");
	page("\"to\":\"1234569\",\"text\":\"x\"");
	frame(7);
	check(is(0, "waiting", "1"), "each of two in four frames");
	frame(1);
	check(is(0, "waiting", "0") && is(0, "sent_count", "8"), "both are sent");

	pages_close();
	control_stop();
	close(fd);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
