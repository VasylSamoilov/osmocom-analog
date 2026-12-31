/* FLEX check: the answer of page for the same arguments for one capcode, and nothing queued, numbered or sent by it */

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

static const char *chk(const char *args)
{
	return action("check", args);
}

/* the state that a page changes */
typedef struct state {
	flex_msg_t	*list;
	int		count[2], state, chan_setup, ers_done;
	char		queue[256];
} state_t;

static void snapshot(state_t *s)
{
	const char *a;

	s->list = flex.msg_list;
	s->count[0] = flex.tx_pol[0].msg_count;
	s->count[1] = flex.tx_pol[1].msg_count;
	s->state = flex.state;
	s->chan_setup = flex.chan_setup_enabled;
	s->ers_done = flex.sched_ers_done;
	a = ask("{\"op\":\"get\",\"addr\":\"flex/queue.taken\"}");
	snprintf(s->queue, sizeof(s->queue), "%s", a);
	a = ask("{\"op\":\"get\",\"addr\":\"flex/queue.waiting\"}");
	strncat(s->queue, a, sizeof(s->queue) - strlen(s->queue) - 1);
	a = ask("{\"op\":\"get\",\"addr\":\"flex/queue.last_id\"}");
	strncat(s->queue, a, sizeof(s->queue) - strlen(s->queue) - 1);
}

static int same(const state_t *a)
{
	state_t b;

	snapshot(&b);
	return a->list == b.list && a->count[0] == b.count[0] && a->count[1] == b.count[1] && a->state == b.state
	    && a->chan_setup == b.chan_setup && a->ers_done == b.ers_done && !strcmp(a->queue, b.queue);
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_flex_check.sock" };
	const char *answer;
	state_t before;
	int n;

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

	check(pages_open("flex", &flex_pages) == 0 && control_start("test", "1", "./test_flex_check.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;

	check(strstr(ask("{\"op\":\"list\",\"addr\":\"flex\"}"), "\"name\":\"check\"") != NULL, "check is offered");
	answer = chk("\"to\":\"1234567\",\"text\":\"x\"");
	check(strstr(answer, "\"ok\":false") && strstr(answer, "the transmitter is not enabled"), "refused without a transmitter, as a result");
	flex.tx = 1;
	snapshot(&before);

	answer = chk("\"to\":\"1234567\",\"text\":\"Hello\"");
	check(strstr(answer, "\"ok\":true") && strstr(answer, "\"address\":\"1234567\"") && strstr(answer, "\"address_rx\":\"001234567\"")
	   && strstr(answer, "\"type\":\"alpha\"") && strstr(answer, "\"charset\":\"generic-generic-ascii\"") && strstr(answer, "\"length\":5")
	   && strstr(answer, "\"codes_hex\":\"48656c6c6f\"") && strstr(answer, "\"speed\":1600") && strstr(answer, "\"polarity\":\"normal\""), "an alpha text with its codes");
	answer = chk("\"to\":\"1234567\",\"text\":\"12345\"");
	check(strstr(answer, "\"ok\":true") && strstr(answer, "\"type\":\"numeric\"") && strstr(answer, "\"charset\":\"\"") && strstr(answer, "\"codes_hex\":\"\""), "numeric by the text");
	answer = chk("\"to\":\"1234567\"");
	check(strstr(answer, "\"ok\":true") && strstr(answer, "\"type\":\"tone\"") && strstr(answer, "\"length\":0"), "tone without a text");
	answer = chk("\"to\":\"3E1234567\",\"text\":\"Hi\",\"polarity\":\"inverted\",\"speed\":\"3200\"");
	check(strstr(answer, "\"ok\":true") && strstr(answer, "\"address\":\"1234567\"") && strstr(answer, "\"polarity\":\"inverted\"") && strstr(answer, "\"speed\":3200"), "an Extended CAPCODE and options");
	answer = chk("\"to\":\"1234567\",\"type\":\"secure\",\"sectype\":\"regack\",\"text\":\"\"");
	check(strstr(answer, "\"ok\":true") && strstr(answer, "\"type\":\"secure\"") && strstr(answer, "\"length\":1"), "a registration acknowledgment is its operation code");

	/* refusals are results with the reason that page gives */
	check(strstr(chk("\"to\":\"0\",\"text\":\"x\""), "\"ok\":false,\"reason\":\"invalid capcode 0 from '0'") != NULL, "a capcode that does not exist");
	check(strstr(chk("\"to\":\"abc\",\"text\":\"x\""), "invalid capcode 0 from 'abc'") != NULL, "a capcode without digits");
	check(strstr(chk("\"to\":\"1934000\",\"text\":\"x\""), "\"ok\":false") != NULL, "a capcode in the gap");
	check(strstr(chk("\"to\":\"1234567\",\"type\":\"hex\",\"text\":\"XY\""), "the text is not valid for type hex") != NULL, "a text that is not hex");
	check(strstr(chk("\"to\":\"1234567\",\"type\":\"hex\",\"text\":\"ABC\",\"blocking\":8"), "rejecting hex capcode=1234567: 12 bits") != NULL, "a hex message that ends inside a character (12 bits, blocking 8)");
	check(strstr(chk("\"to\":\"1234567\",\"text\":\"\320\226\""), "\"ok\":false,\"reason\":\"message refused: character at") != NULL, "a character that the codepage does not have");
	check(strstr(chk("\"to\":\"1234567\",\"type\":\"alpha\",\"text\":\"a<ETX>\""), "\"ok\":false") != NULL, "a control character that the codepage does not have");
	check(strstr(chk("\"to\":\"1234567\",\"charset\":\"none\",\"text\":\"x\""), "'none' is not a FLEX codepage") != NULL, "a codepage that does not exist");
	check(strstr(chk("\"to\":\"1234567\",\"text\":\"x\",\"repeat\":1"), "\"ok\":true") != NULL, "repeat with a network");
	check(strstr(chk("\"to\":\"1234567\",\"text\":\"x\",\"msgnum\":64"), "ERANGE") != NULL, "an argument out of range is the answer of the socket");
	check(strstr(chk("\"text\":\"x\""), "to is missing") != NULL, "a pager is required");

	/* charsets, Kanji included */
	answer = chk("\"to\":\"1234567\",\"charset\":\"generic-generic-kanji\",\"text\":\"\346\227\245\346\234\254\"");
	check(strstr(answer, "\"ok\":true") && strstr(answer, "\"type\":\"hex\"") && strstr(answer, "\"charset\":\"generic-generic-kanji\"")
	   && strstr(answer, "\"length\":8") && strstr(answer, "\"codes_hex\":\"AF39B769\""), "Kanji: Shift JIS 93FA 967B as digits, lowest nibble first");
	answer = chk("\"to\":\"1234567\",\"charset\":\"generic-generic-kanji\",\"text\":\"A\346\227\245\"");
	check(strstr(answer, "\"codes_hex\":\"1400AF39\"") != NULL, "Kanji: a one byte character is four digits too");
	answer = chk("\"to\":\"1234567\",\"charset\":\"generic-generic-kanji\",\"text\":\"12345\"");
	check(strstr(answer, "\"type\":\"numeric\"") && strstr(answer, "\"charset\":\"\"") != NULL, "Kanji: digits stay numeric");
	answer = chk("\"to\":\"1234567\",\"charset\":\"generic-generic-kanji\",\"type\":\"hex\",\"text\":\"AF39B769\"");
	check(strstr(answer, "\"type\":\"hex\"") && strstr(answer, "\"charset\":\"\"") && strstr(answer, "\"codes_hex\":\"AF39B769\""), "Kanji: an explicit hex message is not converted");
	answer = chk("\"to\":\"1234567\",\"charset\":\"generic-generic-kanji\",\"text\":\"\360\237\230\200\"");
	check(strstr(answer, "\"ok\":false") && strstr(answer, "message refused: ") != NULL, "Kanji: a character without a Shift JIS code");
	answer = chk("\"to\":\"1234567\",\"charset\":\"generic-generic-ascii\",\"text\":\"Hi\"");
	check(strstr(answer, "\"type\":\"alpha\"") && strstr(answer, "\"charset\":\"generic-generic-ascii\"") != NULL, "a codepage of the request");

	/* a group is not checked, whatever it is */
	answer = chk("\"to\":\"1234567 1234569\",\"text\":\"group\"");
	check(strstr(answer, "\"ok\":false") && strstr(answer, "a temporary group is not checked") != NULL, "a group is refused as not checked");
	check(strstr(chk("\"to\":\"1234567 \",\"text\":\"x\""), "a temporary group is not checked") != NULL, "also a group of one");
	check(strstr(chk("\"to\":\"1234567 0\",\"text\":\"x\""), "a temporary group is not checked") != NULL, "also one with an invalid member");

	/* status tells an unsupported preview from an invalid page */
	check(strstr(answer, "\"status\":\"unsupported\"") != NULL, "a group is unsupported, not invalid");
	check(strstr(chk("\"to\":\"0\",\"text\":\"x\""), "\"status\":\"invalid\"") != NULL, "an invalid capcode is invalid");
	check(strstr(chk("\"to\":\"1234567\",\"type\":\"hex\",\"text\":\"XY\""), "\"status\":\"invalid\"") != NULL, "an invalid hex text is invalid");
	check(strstr(chk("\"to\":\"1234567\",\"text\":\"Hello\""), "\"status\":\"ok\"") != NULL, "an accepted page is ok");

	/* the unit of length */
	check(strstr(chk("\"to\":\"1234567\",\"text\":\"Hello\""), "\"length\":5,\"length_unit\":\"bytes\"") != NULL, "alpha: length in bytes");
	check(strstr(chk("\"to\":\"1234567\""), "\"length_unit\":\"bytes\"") != NULL, "tone: bytes");
	check(strstr(chk("\"to\":\"1234567\",\"type\":\"hex\",\"text\":\"AF39B769\""), "\"length\":8,\"length_unit\":\"hex_digits\"") != NULL, "hex: length in hex digits");
	check(strstr(chk("\"to\":\"1234567\",\"charset\":\"generic-generic-kanji\",\"text\":\"\346\227\245\346\234\254\""), "\"length\":8,\"length_unit\":\"hex_digits\"") != NULL, "Kanji: hex digits");
	check(strstr(chk("\"to\":\"1234567\",\"type\":\"secure\",\"sectype\":\"binary\",\"text\":\"AF39\""), "\"length\":4,\"length_unit\":\"hex_digits\"") != NULL, "secure binary: hex digits");
	check(strstr(chk("\"to\":\"1234567\",\"type\":\"secure\",\"sectype\":\"alpha\",\"text\":\"Hi\""), "\"length\":2,\"length_unit\":\"bytes\"") != NULL, "secure alpha: bytes");
	check(strstr(chk("\"to\":\"1234567\",\"type\":\"secure\",\"sectype\":\"regack\",\"text\":\"\""), "\"length\":1,\"length_unit\":\"bytes\"") != NULL, "regack: one byte");

	check(same(&before) && !flex.msg_list, "none of these changed the queue, a counter, the state or the transmitter");

	/* the same arguments: page does what check said */
	n = !!strstr(action("page", "\"to\":\"3E1234567\",\"text\":\"Hello\""), "\"msg\":");
	check(n && flex.msg_list && flex.msg_list->capcode == 1234567 && flex.msg_list->msg_type == FLEX_MSG_TYPE_ALPHA && flex.msg_list->data_length == 5 && !strcmp(flex.msg_list->data, "Hello"), "page of the same arguments queues what check told");
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);
	action("page", "\"to\":\"1234567\",\"charset\":\"generic-generic-kanji\",\"text\":\"\346\227\245\346\234\254\"");
	check(flex.msg_list && flex.msg_list->msg_type == FLEX_MSG_TYPE_HEX && flex.msg_list->data_length == 8 && !strcmp(flex.msg_list->data, "AF39B769"), "and for Kanji");
	while (flex.msg_list)
		flex_msg_destroy(flex.msg_list);

	/* the queue is not looked at: check is ok where page is refused */
	flex_queue_size = 1;
	action("page", "\"to\":\"1234567\",\"text\":\"x\"");
	snapshot(&before);
	check(strstr(action("page", "\"to\":\"1234569\",\"text\":\"x\""), "the queue is full") != NULL, "page is refused by a full queue");
	check(strstr(chk("\"to\":\"1234569\",\"text\":\"x\""), "\"ok\":true") != NULL, "check says nothing of the queue");
	check(same(&before), "and changes nothing");

	pages_close();
	control_stop();
	close(fd);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
