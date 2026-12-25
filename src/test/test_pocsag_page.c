/* POCSAG messages from the control socket: taken, refused, sent, repeated, cancelled */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <math.h>
#include <time.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../libmobile/main_mobile.h"
#include "../pocsag/pocsag.h"
#include "../pocsag/frame.h"

/* the parts of the program that are not used */
void print_help(const char __attribute__((unused)) *arg0) {}
int msg_receive(const char __attribute__((unused)) *text) { return 0; }

static pocsag_t pocsag;
static int fails, fd;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static char answer[65536];

static double now;

static const char *ask(const char *request)
{
	ssize_t n;
	int i;

	if (send(fd, request, strlen(request), 0) < 0 || send(fd, "\n", 1, 0) < 0)
		return "";
	for (i = 0; i < 3; i++)
		control_poll(now += 1.0);
	n = recv(fd, answer, sizeof(answer) - 1, MSG_DONTWAIT);
	answer[(n > 0) ? n : 0] = '\0';
	return answer;
}

static const char *page(const char *args)
{
	char request[1000];

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"pocsag.page\",\"args\":{%s}}", args);
	return ask(request);
}

static int is(const char *addr, const char *value)
{
	char request[120], expected[120];

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"pocsag/queue%s\"}", addr);
	snprintf(expected, sizeof(expected), "\"value\":%s}", value);
	return strstr(ask(request), expected) != NULL;
}

/* a moment of a message: seconds from now, as it is read; -1e9: not known */
static double moment(const char *addr)
{
	char request[120];
	const char *value;
	struct timespec t;

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"pocsag/queue%s\"}", addr);
	value = strstr(ask(request), "\"value\":");
	clock_gettime(CLOCK_REALTIME, &t);
	return (value && strncmp(value + 8, "null", 4)) ? atof(value + 8) - (t.tv_sec + t.tv_nsec / 1e9) : -1e9;
}

/* the message with this RIC in the queue */
static const pocsag_msg_t *queued(uint32_t ric)
{
	const pocsag_msg_t *msg;
	int pol, spd;

	for (pol = 0; pol < POCSAG_NUM_POL; pol++)
		for (spd = 0; spd < POCSAG_NUM_SPD; spd++)
			for (msg = pocsag.msg_list[pol][spd][ric & 7]; msg; msg = msg->next)
				if (msg->ric == ric)
					return msg;
	return NULL;
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_pocsag_page.sock" };
	const pocsag_msg_t *msg;
	int i;

	logging_init();
	pocsag.charset = pager_charset_lookup("pocsag", "generic-generic-ascii");
	pocsag.sender.kanal = "1";
	pocsag.default_speed = pocsag.tx_speed = 1200;
	pocsag.default_polarity = pocsag.tx_polarity = -1.0;
	pocsag.max_batches = 100;
	sender_head = &pocsag.sender;

	check(pages_open("pocsag", &pocsag_pages) == 0 && control_start("test", "1", "./test_pocsag_page.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;

	check(strstr(page("\"to\":\"1234567\",\"text\":\"x\""), "ENODEV") != NULL, "refused without a transmitter");
	pocsag.tx = 1;
	check(strstr(page("\"text\":\"x\""), "to is missing") && strstr(page("\"to\":\"12-34\",\"text\":\"x\""), "to: '12-34' is not"), "a pager is required");
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"pocsag\"}"), "{\"name\":\"to\",\"type\":\"string\",\"required\":true,\"pattern\":\"[0-9]+[A-Da-d]?\",") && strstr(answer, "\"generic-generic-latin-german\"")
	   && strstr(answer, "\"result\":[{\"name\":\"msg\",\"type\":\"int\""), "list tells it, the codepages and the result");
	check(strstr(page("\"to\":\"1234567B\",\"text\":\"Two\\nlines, \\\"quoted\\\"\",\"repeat\":1,\"interval\":60"), "\"result\":{\"msg\":1}") != NULL, "a message is taken");
	msg = queued(1234567);
	check(msg && msg->function == POCSAG_FUNCTION_B && msg->msg_type == POCSAG_MSG_TYPE_ALPHA && msg->speed == 1200 && msg->polarity == -1.0
		&& msg->data_length == 19 && !memcmp(msg->data, "Two\nlines, \"quoted\"", 19), "its text, with the speed and polarity of the channel");
	check(strstr(page("\"to\":\"200\",\"text\":\"Gr\303\274\303\237e\",\"charset\":\"generic-generic-latin-german\",\"speed\":\"2400\",\"polarity\":\"inverted\",\"delay\":3600"), "\"msg\":2") != NULL, "one with a codepage, speed and polarity");
	msg = queued(200);
	check(msg && msg->data_length == 5 && msg->speed == 2400 && msg->polarity == 1.0, "as it was given");

	check(strstr(page("\"to\":\"2007664\",\"text\":\"x\""), "ERANGE") != NULL, "a reserved RIC is refused");
	check(strstr(page("\"to\":\"200\",\"text\":\"Gr\303\274n\""), "no code in codepage") != NULL, "a character that the codepage does not have");
	check(strstr(page("\"to\":\"200\",\"text\":\"12x\",\"type\":\"numeric\""), "EINVAL") != NULL, "letters in a numeric message");
	check(is(".waiting", "2") && is(".taken", "2"), "two in the queue");
	check(is("/1.to", "\"1234567B\"") && is("/1.type", "\"alpha\"") && is("/1.text", "\"Two\\u000alines, \\\"quoted\\\"\"") && is("/2.text", "\"Gr\303\274\303\237e\"") && is("/1.state", "\"waiting\"") && is("/1.due_at", "null"), "the first one waits");
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"pocsag/queue/1\"}"), "\"choices\":[\"waiting\",\"sending\",\"waiting_for_carrier\"]") != NULL, "the states are single words");
	check(fabs(moment("/1.queued_at")) < 3.0 && fabs(moment("/2.due_at") - 3600.0) < 3.0, "the moments: when it was given, when it may be sent");
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"pocsag/queue/2\"}"), "{\"name\":\"due_at\",\"type\":\"time\"") && !strstr(answer, "\"name\":\"due\"")
	   && !strstr(answer, "\"name\":\"waiting\""), "they are moments, nothing counts");
	{
		char first[2000];

		snprintf(first, sizeof(first), "%s", ask("{\"op\":\"get\",\"addr\":\"pocsag/queue/2\"}"));
		usleep(20000);
		check(first[0] && !strcmp(first, ask("{\"op\":\"get\",\"addr\":\"pocsag/queue/2\"}")), "a message that waits reads the same later");
	}

	for (i = 0; i < 1000 && !pocsag.current_msg; i++)
		get_codeword(&pocsag);
	ask("{\"op\":\"subscribe\",\"addr\":\"pocsag/queue\",\"every\":1000}");
	check(is("/1.state", "\"sending\"") && strstr(ask("{\"op\":\"do\",\"addr\":\"pocsag/queue/1.cancel\"}"), "EBUSY"), "while it is sent it cannot be cancelled");
	for (i = 0; i < 1000 && pocsag.current_msg; i++)
		get_codeword(&pocsag);
	check(strstr(ask("{\"op\":\"hello\"}"), "\"addr\":\"pocsag/queue.sent\"") != NULL, "the event");
	ask("{\"op\":\"unsubscribe\",\"addr\":\"pocsag/queue\"}");
	ask("{\"op\":\"subscribe\",\"addr\":\"pocsag\",\"every\":1000}");
	pages_received(&(page_received_t){ .channel = "1", .address = "200A", .type = "alpha", .text = "Gr\303\274n \"1\"", .whole = 0, .corrected = 2, .lost = 1 });
	check(strstr(ask("{\"op\":\"hello\"}"), "\"addr\":\"pocsag.received\"") && strstr(answer, "\"values\":{\"channel\":\"1\",\"to\":\"200A\",\"type\":\"alpha\",\"text\":\"Gr\303\274n \\\"1\\\"\",\"message\":\"part\",\"corrected\":2,\"lost\":1,"), "a received message");
	ask("{\"op\":\"unsubscribe\",\"addr\":\"pocsag\"}");
	check(is("/1.sent", "1") && is("/1.state", "\"waiting\"") && moment("/1.due_at") > 1.0 && is(".sent_count", "1"), "sent, it waits for its repeat");
	check(strstr(ask("{\"op\":\"do\",\"addr\":\"pocsag/queue/1.cancel\"}"), "\"ok\":true") && !queued(1234567) && is(".waiting", "1") && is(".cancelled", "1"), "the repeat is cancelled");
	check(strstr(ask("{\"op\":\"do\",\"addr\":\"pocsag/queue/2.cancel\"}"), "\"ok\":true") && is(".waiting", "0"), "and the other message");

	page("\"to\":\"202\",\"text\":\"a<LF>b\"");
	msg = queued(202);
	check(msg && msg->data_length == 3 && msg->data[1] == '\n' && strstr(ask("{\"op\":\"do\",\"addr\":\"pocsag/queue/3.cancel\"}"), "\"ok\":true"), "a control character by its name");

	page("\"to\":\"201\"");
	check(queued(201) && queued(201)->msg_type == POCSAG_MSG_TYPE_TONE, "no text: a tone");
	for (i = 0; i < 1000 && queued(201); i++)
		get_codeword(&pocsag);
	check(is(".waiting", "0") && is(".sent_count", "2") && strstr(ask("{\"op\":\"get\",\"addr\":\"pocsag/queue/4\"}"), "ENOENT"), "sent and gone");

	/* what a subscriber is told about a message, with an interval that never comes */
	{
		const char *got, *added, *sent, *removed, *changed;

		ask("{\"op\":\"subscribe\",\"addr\":\"pocsag/queue\",\"every\":1000}");
		got = page("\"to\":\"203\",\"text\":\"x\",\"repeat\":1,\"interval\":60");
		added = strstr(got, "{\"event\":\"added\",\"addr\":\"pocsag/queue/5\",");
		check(strstr(got, "\"result\":{\"msg\":5}}\n") && added > got && strstr(added, "\"text\":\"x\",\"state\":\"waiting\",\"sent\":0,\"repeat\":1,")
		   && strstr(added, "\"kind\":\"message\"") && !strstr(added + 2, "\"event\""), "a message is taken: the answer, then one added with its kind and values");
		check(strstr(ask("{\"op\":\"hello\"}"), "\"root\":\"pocsag\",\"kind\":\"pager\",\"has\":[\"queue\"],") && strstr(answer, "\"messages\":1000}"), "hello: a pager with a queue and its size");
		for (i = 0; i < 1000 && !pocsag.current_msg; i++)
			get_codeword(&pocsag);
		for (i = 0; i < 1000 && pocsag.current_msg; i++)
			get_codeword(&pocsag);
		got = ask("{\"op\":\"hello\"}");
		sent = strstr(got, "\"addr\":\"pocsag/queue.sent\"");
		changed = strstr(got, "{\"event\":\"changed\",\"addr\":\"pocsag/queue/5.sent\",");
		check(sent && changed > sent && strstr(changed, "\"value\":1}"), "sent: the event, then its new count at once");
		got = ask("{\"op\":\"do\",\"addr\":\"pocsag/queue/5.cancel\"}");
		check(!strncmp(got, "{\"ok\":true}\n", 12) && strstr(got, "{\"event\":\"removed\",\"addr\":\"pocsag/queue/5\","), "cancelled: the answer, then removed");

		/* a message that is sent and gone before the socket is looked at again */
		got = "{\"op\":\"do\",\"addr\":\"pocsag.page\",\"args\":{\"to\":\"204\"}}\n";
		if (send(fd, got, strlen(got), 0) < 0)
			return 1;
		control_poll(now += 1.0);
		for (i = 0; i < 1000 && queued(204); i++)
			get_codeword(&pocsag);
		got = ask("{\"op\":\"hello\"}");
		added = strstr(got, "{\"event\":\"added\",\"addr\":\"pocsag/queue/6\",");
		sent = strstr(got, "\"addr\":\"pocsag/queue.sent\"");
		removed = strstr(got, "{\"event\":\"removed\",\"addr\":\"pocsag/queue/6\",");
		check(!strncmp(got, "{\"ok\":true,\"result\":{\"msg\":6}}\n", 31) && added && sent > added && removed > sent && !queued(204),
		      "sent at once: the answer, added, sent, removed");
		ask("{\"op\":\"unsubscribe\",\"addr\":\"pocsag/queue\"}");
	}

	/* a moment that passes */
	{
		double before;

		page("\"to\":\"205\",\"text\":\"x\",\"delay\":1");
		before = moment("/7.due_at");
		ask("{\"op\":\"subscribe\",\"addr\":\"pocsag/queue\",\"every\":0.05}");
		usleep(1200000);
		check(!strstr(ask("{\"op\":\"unsubscribe\",\"addr\":\"pocsag/queue\"}"), "\"event\":\"changed\"") && before > 0.0
		   && moment("/7.due_at") < 0.0 && moment("/7.due_at") > -3.0, "a message that is due keeps its moment, nothing is told");
	}

	/* priority */
	{
		const pocsag_msg_t *list;
		int order[4], n = 0, waited = 0;

		pocsag.state = POCSAG_MESSAGE;
		pocsag.word_count = 0;
		pocsag.network_mode = 1;
		ask("{\"op\":\"do\",\"addr\":\"pocsag/queue/7.cancel\"}");
		check(strstr(page("\"to\":\"301\",\"priority\":\"urgent\""), "EINVAL") != NULL, "a priority that does not exist is refused");
		/* RIC 304 and 312: frame 0, 309: frame 5; 60 characters take the frames 0 to 7 and 3 more */
		page("\"to\":\"304\",\"text\":\"012345678901234567890123456789012345678901234567890123456789\",\"type\":\"alpha\",\"repeat\":1,\"interval\":0.1");
		page("\"to\":\"312\",\"text\":\"normal\",\"priority\":\"low\"");
		page("\"to\":\"320\",\"text\":\"first\",\"priority\":\"high\"");
		pocsag_msg_send(pocsag.charset, "328,alpha,priority=high,second", 30);
		pocsag_msg_send(pocsag.charset, "336,alpha,priority=normal,last", 30);
		list = pocsag.msg_list[pocsag_pol_index(-1.0)][pocsag_speed_index(1200)][0];
		check(list && list->ric == 320 && list->next && list->next->ric == 328 && list->next->next && list->next->next->ric == 304
		   && list->next->next->next && list->next->next->next->ric == 312 && list->next->next->next->next && list->next->next->next->next->ric == 336,
		   "high goes to the top, behind the high ones that wait, the others keep their order");
		while (queued(320) || queued(328) || queued(312) || queued(336) || (queued(304) && !queued(304)->retransmit_count))
			get_codeword(&pocsag);
		while (queued(304))
			pocsag_msg_destroy((pocsag_msg_t *)queued(304));

		/* long messages of frame 0 and one with priority in frame 5 */
		pocsag.word_count = 0;
		page("\"to\":\"304\",\"text\":\"012345678901234567890123456789012345678901234567890123456789\",\"type\":\"alpha\"");
		page("\"to\":\"312\",\"text\":\"012345678901234567890123456789012345678901234567890123456789\",\"type\":\"alpha\"");
		page("\"to\":\"320\",\"text\":\"123\"");
		page("\"to\":\"309\",\"text\":\"now\",\"priority\":\"high\"");
		for (i = 0; i < 1000 && (queued(304) || queued(312) || queued(320) || queued(309)); i++) {
			const pocsag_msg_t *before = pocsag.current_msg;

			get_codeword(&pocsag);
			if (pocsag.current_msg && pocsag.current_msg != before && n < 4)
				order[n++] = pocsag.current_msg->ric;
			if (!n)
				waited++;
		}
		check(n == 4 && order[0] == 309 && order[1] == 304 && order[2] == 312 && order[3] == 320 && waited == 11,
		      "a long message waits until the frame of the one with priority is over");
		pocsag.word_count = 0;
		page("\"to\":\"304\",\"text\":\"short\",\"type\":\"alpha\"");
		page("\"to\":\"309\",\"text\":\"now\",\"priority\":\"high\"");
		for (i = 0, n = 0; i < 17; i++) {
			const pocsag_msg_t *before = pocsag.current_msg;

			get_codeword(&pocsag);
			if (pocsag.current_msg && pocsag.current_msg != before && n < 4)
				order[n++] = pocsag.current_msg->ric;
		}
		check(n == 2 && order[0] == 304 && order[1] == 309 && !queued(304) && !queued(309), "a short one goes before it in the same batch");
	}

	pages_close();
	control_stop();
	close(fd);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
