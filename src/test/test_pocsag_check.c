/* POCSAG check: the answer of page for the same arguments, and nothing queued, kept or sent by it */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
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
static char answer[65536];
static double now;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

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

static const char *action(const char *name, const char *args)
{
	char request[1000];

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"pocsag.%s\",\"args\":{%s}}", name, args);
	return ask(request);
}

static int is(const char *addr, const char *value)
{
	char request[120], expected[120];

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"pocsag/queue%s\"}", addr);
	snprintf(expected, sizeof(expected), "\"value\":%s}", value);
	return strstr(ask(request), expected) != NULL;
}

static int queued(void)
{
	int pol, spd, frame, n = 0;
	const pocsag_msg_t *msg;

	for (pol = 0; pol < POCSAG_NUM_POL; pol++)
		for (spd = 0; spd < POCSAG_NUM_SPD; spd++)
			for (frame = 0; frame < 8; frame++)
				for (msg = pocsag.msg_list[pol][spd][frame]; msg; msg = msg->next)
					n++;
	return n;
}

/* queue and transmitter untouched: nothing in the lists, counters zero, idle, no next number used */
static int untouched(void)
{
	return !queued() && !pocsag.current_msg && pocsag.state == POCSAG_IDLE && is(".taken", "0") && is(".waiting", "0");
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_pocsag_check.sock" };
	const char *got;

	logging_init();
	pocsag.charset = pager_charset_lookup("pocsag", "generic-generic-ascii");
	pocsag.sender.kanal = "1";
	pocsag.default_speed = pocsag.tx_speed = 1200;
	pocsag.default_polarity = pocsag.tx_polarity = -1.0;
	pocsag.max_batches = 100;
	sender_head = &pocsag.sender;

	check(pages_open("pocsag", &pocsag_pages) == 0 && control_start("test", "1", "./test_pocsag_check.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;

	check(strstr(ask("{\"op\":\"list\",\"addr\":\"pocsag\"}"), "\"name\":\"check\"") && strstr(answer, "\"name\":\"codes_hex\""), "list: check with its result");

	got = action("check", "\"to\":\"1234567\",\"text\":\"x\"");
	check(strstr(got, "\"ok\":false") && strstr(got, "the transmitter is not enabled"), "no transmitter: ok false and the reason of page");
	pocsag.tx = 1;

	got = action("check", "\"to\":\"0001234B\",\"type\":\"auto\",\"text\":\"1234\"");
	check(strstr(got, "\"ok\":true") && strstr(got, "\"address\":\"0001234B\"") && strstr(got, "\"address_rx\":\"1234B\"")
	   && strstr(got, "\"type\":\"numeric\"") && strstr(got, "\"charset\":\"\"") && strstr(got, "\"length\":4")
	   && strstr(got, "\"speed\":1200") && strstr(got, "\"polarity\":\"normal\""), "auto numeric text");
	got = action("check", "\"to\":\"1234567B\",\"text\":\"Hi\"");
	check(strstr(got, "\"type\":\"alpha\"") && strstr(got, "\"charset\":\"generic-generic-ascii\"") && strstr(got, "\"codes_hex\":\"4869\"")
	   && strstr(got, "\"length\":2"), "auto alpha text: codepage and payload");
	got = action("check", "\"to\":\"200\",\"text\":\"Gr\303\274\303\237e\",\"charset\":\"generic-generic-latin-german\",\"speed\":\"2400\",\"polarity\":\"inverted\"");
	check(strstr(got, "\"ok\":true") && strstr(got, "\"length\":5") && strstr(got, "\"speed\":2400") && strstr(got, "\"polarity\":\"inverted\"")
	   && strstr(got, "\"charset\":\"generic-generic-latin-german\""), "codepage, speed and polarity given");
	got = action("check", "\"to\":\"12345672\",\"type\":\"tone\"");
	check(strstr(got, "\"address\":\"1234567C\"") && strstr(got, "\"type\":\"tone\"") && strstr(got, "\"length\":0"), "8 digits: function C, tone");

	got = action("check", "\"to\":\"2007664\",\"text\":\"x\"");
	check(strstr(got, "\"ok\":false") && strstr(got, "Reserved for idle codeword"), "reserved RIC");
	got = action("check", "\"to\":\"2097152\",\"text\":\"x\"");
	check(strstr(got, "\"ok\":false") && strstr(got, "Maximum allowed RIC is (2^21)-1"), "RIC out of range");
	got = action("check", "\"to\":\"200\",\"text\":\"Gr\303\274n\"");
	check(strstr(got, "\"ok\":false") && strstr(got, "no code in codepage generic-generic-ascii"), "character without a code");
	got = action("check", "\"to\":\"200\",\"text\":\"12x\",\"type\":\"numeric\"");
	check(strstr(got, "\"ok\":false") && strstr(got, "Invalid character in numeric message: 'x'"), "letters in a numeric message");
	got = action("check", "\"to\":\"200\",\"text\":\"12<NUL>\",\"type\":\"numeric\"");
	check(strstr(got, "\"ok\":false") && strstr(got, "Invalid character in numeric message: '<0x00>'. Valid are"), "NUL in a numeric message is shown as <0x00>");
	got = action("check", "\"to\":\"200\",\"text\":\"abc\",\"type\":\"tone\"");
	check(strstr(got, "\"ok\":true") && strstr(got, "\"type\":\"tone\"") && strstr(got, "\"length\":0"), "tone with text: no payload");
	got = action("check", "\"to\":\"200\",\"text\":\"x\",\"charset\":\"nope\"");
	check(strstr(got, "\"ok\":false") && strstr(got, "is not a POCSAG codepage"), "unknown codepage");
	pocsag.max_batches = 0;
	got = action("check", "\"to\":\"200\",\"text\":\"x\",\"speed\":\"2400\"");
	check(strstr(got, "\"ok\":false") && strstr(got, "does not match locked 1200/normal"), "locked speed");
	pocsag.max_batches = 100;

	check(untouched(), "after all checks: no message, counters zero, transmitter idle");

	/* page refuses the same, and its first number is 1 */
	check(strstr(action("page", "\"to\":\"2007664\",\"text\":\"x\""), "ERANGE") != NULL, "page refuses the reserved RIC");
	check(untouched(), "a refused page leaves nothing either");
	check(strstr(action("page", "\"to\":\"1234567B\",\"text\":\"Hi\""), "\"result\":{\"msg\":1}") != NULL && queued() == 1, "page: first message gets number 1 after the checks");
	check(is(".taken", "1") && is("/1.to", "\"1234567B\"") && is("/1.type", "\"alpha\""), "its queue row");

	pocsag_msg_send(pocsag.charset, "200,alpha,,Hello", 16);
	check(queued() == 2 && is(".taken", "2"), "a line of the FIFO is queued");
	pocsag_msg_send(pocsag.charset, "2007664,alpha,,x", 16);
	check(queued() == 2 && is(".taken", "2"), "one with a reserved RIC is dropped");

	pages_close();
	control_stop();
	close(fd);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
