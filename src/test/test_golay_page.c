/* Golay messages from the control socket: taken, refused, sent, cancelled */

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
#include "../libmobile/call.h"
#include "../libmobile/cause.h"
#include "../golay/golay.h"

/* the parts of the program that are not used */
void print_help(const char __attribute__((unused)) *arg0) {}

static gsc_t gsc;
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

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"golay.page\",\"args\":{%s}}", args);
	return ask(request);
}

static int is(const char *addr, const char *value)
{
	char request[120], expected[120];

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"golay/queue%s\"}", addr);
	snprintf(expected, sizeof(expected), "\"value\":%s}", value);
	return strstr(ask(request), expected) != NULL;
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_golay_page.sock" };
	uint32_t scan = 1000249;
	FILE *file;
	int i;

	logging_init();
	init_golay();
	init_bch();
	gsc.sender.kanal = "1";
	gsc.fsk_polarity = 1.0;
	gsc.expiry_seconds = 1000;
	sender_head = &gsc.sender;

	check(pages_open("golay", &golay_pages) == 0 && control_start("test", "1", "./test_golay_page.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;

	check(strstr(page("\"to\":\"123456/2\",\"text\":\"x\""), "ENODEV") != NULL, "refused without a transmitter");
	gsc.tx = 1;
	check(strstr(page("\"to\":\"123456/2\",\"text\":\"Hello\""), "\"result\":{\"msg\":1}") != NULL, "a message is taken");
	check(gsc.msg_list && !strcmp(gsc.msg_list->address, "123456/2") && gsc.msg_list->type == TYPE_ALPHA && !strcmp(gsc.msg_list->data, "Hello") && gsc.msg_list->polarity == 0.0, "as it was given");
	check(strstr(page("\"to\":\"1234567\",\"text\":\"12\",\"type\":\"numeric\",\"priority\":\"high\",\"polarity\":\"inverted\""), "\"msg\":2") != NULL, "one with priority");
	check(gsc.priority_list && !strcmp(gsc.priority_list->address, "123456/3") && gsc.priority_list->type == TYPE_NUMERIC && gsc.priority_list->polarity == -1.0, "as it was given");
	check(strstr(page("\"text\":\"x\""), "to is missing") && strstr(page("\"to\":\"123456/5\""), "to: '123456/5' is not"), "a pager is required");
	check(strstr(page("\"to\":\"234567\",\"priority\":\"default\""), "\"msg\":3") && is("/3.type", "\"tone\""), "no text: a tone");
	check(strstr(page("\"to\":\"12\""), "EINVAL") && strstr(page("\"to\":\"100025/1\""), "illegal GSC code"), "addresses that do not exist");
	check(strstr(page("\"to\":\"123456\",\"text\":\"Gr\303\274n\""), "no code in codepage") != NULL, "a character that the codepage does not have");
	check(strstr(page("\"to\":\"123456\",\"type\":\"voice\",\"text\":\"/nonexistent\""), "EINVAL") != NULL, "a voice message without its file");
	check(is(".waiting", "3") && is("/1.to", "\"123456/2\"") && is("/1.text", "\"Hello\"") && is("/3.text", "null") && is("/2.to", "\"123456/3\""), "three in the queue");

	check(strstr(ask("{\"op\":\"do\",\"addr\":\"golay/queue/3.cancel\"}"), "\"ok\":true") && gsc.normal_count == 1 && gsc.priority_count == 1, "one is cancelled");
	get_bit(&gsc);
	check(is(".sent_count", "1") && is(".waiting", "1") && !gsc.priority_list, "the one with priority is sent first");
	for (i = 0; i < 100000 && get_bit(&gsc) >= 0; i++)
		;
	check(is(".sent_count", "2") && is(".waiting", "0") && is(".cancelled", "1"), "then the other one");

	page("\"to\":\"123456/2\",\"text\":\"late\"");
	gsc.expiry_seconds = 0;
	get_bit(&gsc);
	check(is(".waiting", "0") && is(".sent_count", "2"), "one that has expired is gone");

	gsc.expiry_seconds = 1000;
	gsc.default_message = "";
	check(call_down_setup(0, "", TYPE_UNKNOWN, "1000251") == -CAUSE_INVALNUMBER && is(".waiting", "0"), "the console refuses an address that does not exist");
	check(call_down_setup(0, "", TYPE_UNKNOWN, "1000261") == -CAUSE_NORMAL && is(".waiting", "1"), "and takes one that does");
	golay_scan_enqueue(&gsc, &scan, 1000262, TYPE_TONE, 16);
	check(scan == 1000262 && is(".waiting", "4"), "the scan leaves out the addresses that do not exist");

	file = fopen("test_golay_A.tmp", "w");
	if (!file)
		return 1;
	fclose(file);
	check(strstr(page("\"to\":\"123456\",\"type\":\"voice\",\"text\":\"test_golay_<0x41>.tmp\""), "\"msg\"") != NULL, "a voice file whose name is given with an escape");
	unlink("test_golay_A.tmp");

	pages_close();
	control_stop();
	close(fd);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
