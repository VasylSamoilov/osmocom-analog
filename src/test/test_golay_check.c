/* Golay check: the answer of page for the same arguments, and nothing queued, numbered or sent by it */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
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

static const char *action(const char *name, const char *args)
{
	char request[5000];

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"golay.%s\",\"args\":{%s}}", name, args);
	return ask(request);
}

static const char *chk(const char *args)
{
	return action("check", args);
}

/* the state that a page changes */
typedef struct state {
	gsc_msg_t	*list, *priority;
	int		count[2], bit_num;
	char		queue[256];
} state_t;

static void snapshot(state_t *s)
{
	s->list = gsc.msg_list;
	s->priority = gsc.priority_list;
	s->count[0] = gsc.normal_count;
	s->count[1] = gsc.priority_count;
	s->bit_num = gsc.bit_num;
	snprintf(s->queue, sizeof(s->queue), "%s", ask("{\"op\":\"get\",\"addr\":\"golay/queue.taken\"}"));
	strncat(s->queue, ask("{\"op\":\"get\",\"addr\":\"golay/queue.waiting\"}"), sizeof(s->queue) - strlen(s->queue) - 1);
	strncat(s->queue, ask("{\"op\":\"get\",\"addr\":\"golay/queue.last_id\"}"), sizeof(s->queue) - strlen(s->queue) - 1);
}

static int same(const state_t *a)
{
	state_t b;

	snapshot(&b);
	return a->list == b.list && a->priority == b.priority && a->count[0] == b.count[0] && a->count[1] == b.count[1]
	    && a->bit_num == b.bit_num && !strcmp(a->queue, b.queue);
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_golay_check.sock" };
	char path[] = "./test_golay_check_voice_XXXXXX", args[300], answer_page[1000];
	char dirpath[] = "./test_golay_check_dir_XXXXXX", conv[300], lit[300];
	const char *answer;
	state_t before;
	int vfd;

	logging_init();
	init_golay();
	init_bch();
	gsc.sender.kanal = "1";
	gsc.fsk_polarity = 1.0;
	gsc.expiry_seconds = 1000;
	sender_head = &gsc.sender;

	check(pages_open("golay", &golay_pages) == 0 && control_start("test", "1", "./test_golay_check.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;

	check(strstr(ask("{\"op\":\"list\",\"addr\":\"golay\"}"), "\"name\":\"check\"") != NULL, "check is offered");
	answer = chk("\"to\":\"123456/2\",\"text\":\"x\"");
	check(strstr(answer, "\"ok\":false") && strstr(answer, "the transmitter is not enabled"), "refused without a transmitter, as a result");
	gsc.tx = 1;
	snapshot(&before);

	/* what page takes: alpha, numeric and tone */
	answer = chk("\"to\":\"123456/2\",\"text\":\"Hello\"");
	check(strstr(answer, "\"ok\":true") && strstr(answer, "\"address\":\"123456/2\"") && strstr(answer, "\"type\":\"alpha\"")
	   && strstr(answer, "\"charset\":\"generic-generic-ascii\"") && strstr(answer, "\"length\":5") && strstr(answer, "\"polarity\":\"normal\"")
	   && strstr(answer, "\"voice\":\"\""), "an alpha text with its codepage");
	check(strstr(answer, "\"codes_hex\":\"") && !strstr(answer, "\"codes_hex\":\"\""), "and its codes");
	answer = chk("\"to\":\"1234567\",\"text\":\"12\",\"type\":\"numeric\",\"polarity\":\"inverted\"");
	check(strstr(answer, "\"ok\":true") && strstr(answer, "\"address\":\"123456/3\"") && strstr(answer, "\"type\":\"numeric\"")
	   && strstr(answer, "\"charset\":\"\"") && strstr(answer, "\"codes_hex\":\"\"") && strstr(answer, "\"polarity\":\"inverted\""), "numeric as given, inverted polarity");
	check(strstr(chk("\"to\":\"123456\",\"text\":\"12x\",\"type\":\"numeric\""), "\"ok\":true") != NULL, "a numeric text with another character is taken as page takes it");
	answer = chk("\"to\":\"234567\"");
	check(strstr(answer, "\"ok\":true") && strstr(answer, "\"type\":\"tone\"") && strstr(answer, "\"length\":0"), "no text: a tone");
	answer = chk("\"to\":\"234567\",\"text\":\"<0x41>\"");
	check(strstr(answer, "\"ok\":true") && strstr(answer, "\"length\":1"), "an escape counts as the one byte it names");

	/* refusals are results with the reason that page gives */
	/* refused by the argument check of the control layer before the action runs, the same for page and check */
	strcpy(answer_page, action("page", "\"to\":\"12\""));
	answer = chk("\"to\":\"12\"");
	check(strcmp(answer, "{\"ok\":false,\"error\":\"EINVAL\",\"reason\":\"to: '12' is not 6 digits, / and the address number 1-4 (123456/1), or 7, 6 or 5 digits\"}\n") == 0, "an address that does not exist");
	check(strcmp(answer, answer_page) == 0, "and page refuses it with the same answer");
	check(strstr(chk("\"to\":\"100025/1\""), "\"ok\":false,\"reason\":\"Validation failed: illegal GSC code") != NULL, "an illegal GSC code");
	check(strstr(chk("\"to\":\"123456\",\"text\":\"Gr\303\274n\""), "\"ok\":false,\"reason\":\"Message refused: character at") != NULL, "a character that the codepage does not have");
	check(strstr(chk("\"to\":\"123456\",\"type\":\"voice\",\"text\":\"/nonexistent\""), "\"ok\":false,\"reason\":\"Validation failed: voice file") != NULL, "a voice file that cannot be read");
	check(strstr(chk("\"to\":\"123456\",\"type\":\"voice\"") , "voice message requires a file path") != NULL, "a voice message without a path");
	gsc.nbs = 1;
	check(strstr(chk("\"to\":\"140123/1\""), "non-battery saver") != NULL, "an address of the wrong kind for a non-battery saver system");
	gsc.nbs = 0;
	check(strstr(chk("\"text\":\"x\""), "to is missing") != NULL, "a pager is required");

	/* voice: a readable file passes, and the answer says that this is all that was looked at */
	vfd = mkstemp(path);
	if (vfd < 0)
		return 1;
	if (write(vfd, "not a wave file", 15) != 15)
		return 1;
	close(vfd);
	snprintf(args, sizeof(args), "\"to\":\"123456\",\"type\":\"voice\",\"text\":\"%s\"", path);
	answer = chk(args);
	check(strstr(answer, "\"ok\":true") && strstr(answer, "\"type\":\"voice\"") && strstr(answer, "\"voice\":\"file is readable; playable audio is not checked\""),
	      "a readable file that is no audio passes, as page takes it, and the answer says playback is not checked");
	unlink(path);

	/* voice: the file that send opens is the text with its <0xNN> escapes converted, so that is the one that check looks at.
	 * A private directory with a file under the converted name (A) and one under the literal name (<0x42>); B does not exist. */
	if (mkdtemp(dirpath)) {
		snprintf(conv, sizeof(conv), "%s/A", dirpath);
		snprintf(lit, sizeof(lit), "%s/<0x42>", dirpath);
		vfd = open(conv, O_WRONLY | O_CREAT | O_EXCL, 0600);
		if (vfd >= 0)
			close(vfd);
		vfd = open(lit, O_WRONLY | O_CREAT | O_EXCL, 0600);
		if (vfd >= 0)
			close(vfd);
		snprintf(args, sizeof(args), "\"to\":\"123456\",\"type\":\"voice\",\"text\":\"%s/<0x41>\"", dirpath);
		check(strstr(chk(args), "\"result\":{\"ok\":true") != NULL, "a voice path with an escape: the file under the converted name is found");
		snprintf(args, sizeof(args), "\"to\":\"123456\",\"type\":\"voice\",\"text\":\"%s/<0x42>\"", dirpath);
		check(strstr(chk(args), "\"ok\":false,\"reason\":\"Validation failed: voice file") != NULL, "and a file that has only the literal name is not taken for it");
		unlink(conv);
		unlink(lit);
		rmdir(dirpath);
	} else
		check(0, "private directory for the voice path fixture");

	check(same(&before) && !gsc.msg_list && !gsc.priority_list, "none of these changed the queue, a counter or the bit buffer");

	/* the same arguments: page does what check said */
	check(strstr(action("page", "\"to\":\"123456/2\",\"text\":\"Hello\""), "\"msg\":1") != NULL, "page of the same arguments is taken");
	check(gsc.msg_list && !strcmp(gsc.msg_list->address, "123456/2") && gsc.msg_list->type == TYPE_ALPHA && !strcmp(gsc.msg_list->data, "Hello"), "and queues what check told");

	pages_close();
	control_stop();
	close(fd);
	unlink("test_golay_check.sock");
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
