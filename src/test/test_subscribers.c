/* The list of phones a network has heard: states, the file over a restart, the control socket */

#include <stdio.h>
#include <time.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../libdisplay/display.h"
#include "../libmobile/call.h"
#include "../libmobile/subscribers.h"

#define FILE_NAME	"test_subscribers.list"

void osmo_cc_set_log_cat(int cc_log_cat);
void osmo_cc_set_log_cat(int cc_log_cat) { (void)cc_log_cat; }

/* one call, of the phone 5550002 */
int call_get_callref(int index) { return (index == 0) ? 7 : 0; }
int call_get_info(int callref, call_info_t *info)
{
	(void)callref;
	memset(info, 0, sizeof(*info));
	info->state = CALL_INFO_ACTIVE;
	info->from_phone = 1;
	strcpy(info->caller, "5550002");
	strcpy(info->called, "5550001");
	return 0;
}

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
	for (i = 0; i < 3; i++) {
		subscribers_poll();
		control_poll(now += 1.0);
	}
	n = recv(fd, text, sizeof(text) - 1, MSG_DONTWAIT);
	text[(n > 0) ? n : 0] = '\0';
	return text;
}

static int is(const char *addr, const char *value)
{
	char request[120], expected[120];

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"net/subscribers%s\"}", addr);
	snprintf(expected, sizeof(expected), "\"value\":%s}", value);
	return strstr(ask(request), expected) != NULL;
}

static long file_size(void)
{
	struct stat st;

	return (stat(FILE_NAME, &st) == 0) ? (long)st.st_size : -1;
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_subscribers.sock" };
	struct stat st;
	long size;
	FILE *fp;

	logging_init();
	unlink(FILE_NAME);
	subscriber_heard("5550009", SUBSCRIBER_SEEN, "call", NULL, NULL);
	check(subscribers_open("net", FILE_NAME) == 0 && control_start("test", "1", "./test_subscribers.sock") == 0, "opened without a file");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;
	check(is(".known", "0"), "nothing is kept before it is opened");

	subscriber_heard("5550001", SUBSCRIBER_REGISTERED, "roaming update", "password=\"1\\2\"", "23");
	subscriber_heard("5550001", SUBSCRIBER_SEEN, "call", NULL, NULL);
	check(is("/5550001.state", "\"registered\"") && is("/5550001.how", "\"call\"") && is("/5550001.channel", "\"23\"") && is("/5550001.count", "2"), "a registered phone calls");
	check(is("/5550001.channel_path", "\"\""), "a channel that is not shown has no component");
	display_status_start();
	display_status_channel("23", "CC", "IDLE");
	display_status_end();
	check(is("/5550001.channel_path", "\"net/ch0\""), "the component of its channel");
	subscriber_heard("5550002", SUBSCRIBER_SEEN, "call", NULL, "24");
	check(is("/5550002.state", "\"seen\"") && is(".known", "2") && is(".registered", "1"), "one that calls only");
	check(is("/5550002.call", "7") && is("/5550001.call", "0"), "the call of a phone");
	{
		const char *got = ask("{\"op\":\"get\",\"addr\":\"net/subscribers/5550001\"}"), *first = strstr(got, "\"net/subscribers/5550001.first_at\":"),
			*last = strstr(got, "\"net/subscribers/5550001.last_at\":");

		check(first && last && atof(first + 35) > (double)time(NULL) - 5.0 && atof(last + 34) >= atof(first + 35) && atof(last + 34) < (double)time(NULL) + 5.0,
		      "the moments it was heard first and last");
		got = ask("{\"op\":\"list\",\"addr\":\"net/subscribers/5550001\"}");
		check(strstr(got, "\"kind\":\"subscriber\"") && strstr(ask("{\"op\":\"hello\"}"), "\"subscribers\":10000"), "its kind, and hello tells how many are shown");
		got = ask("{\"op\":\"list\",\"addr\":\"net/subscribers/5550001\"}");
		check(strstr(got, "{\"name\":\"first_at\",\"type\":\"time\"") && strstr(got, "{\"name\":\"last_at\",\"type\":\"time\"")
		   && !strstr(got, "\"name\":\"first\"") && !strstr(got, "\"name\":\"last\""), "they are moments");
	}
	subscriber_gone("5550001");
	subscriber_gone("5550002");
	subscriber_gone("5550003");
	check(is("/5550001.state", "\"gone\"") && is("/5550002.state", "\"seen\"") && is(".known", "2"), "a registered phone no longer answers");
	subscriber_heard("5550001", SUBSCRIBER_SEEN, "answer", NULL, NULL);
	check(is("/5550001.state", "\"registered\""), "it answers again");
	subscribers_all_gone();
	check(is("/5550001.state", "\"gone\"") && is("/5550002.state", "\"seen\"") && is(".registered", "0") && subscribers_print() == 0, "a base station has lost all");
	subscriber_heard("5550001", SUBSCRIBER_DEREGISTERED, "power down", NULL, NULL);
	subscriber_heard("5550003", SUBSCRIBER_REGISTERED, "attach", NULL, NULL);
	check(is("/5550001.state", "\"deregistered\""), "switched off");
	subscriber_heard("0.1/2", SUBSCRIBER_SEEN, "call", NULL, NULL);
	check(is("/0_1_2.number", "\"0.1/2\""), "a number with characters of an address");
	check(strstr(ask("{\"op\":\"do\",\"addr\":\"net/subscribers/5550003.forget\"}"), "\"ok\":true") && is(".known", "3"), "one is forgotten");

	/* what a subscriber is told, with an interval that never comes */
	{
		const char *got;

		ask("{\"op\":\"subscribe\",\"addr\":\"net/subscribers\",\"every\":1000}");
		subscriber_heard("5550004", SUBSCRIBER_REGISTERED, "attach", "esn=1", "25");
		got = ask("{\"op\":\"hello\"}");
		check(strstr(got, "{\"event\":\"added\",\"addr\":\"net/subscribers/5550004\",") == got
		   && strstr(got, "\"values\":{\"number\":\"5550004\",\"state\":\"registered\",\"how\":\"attach\",\"ids\":{\"esn\":\"1\"},\"channel\":\"25\",")
		   && strstr(got, "\"count\":1,\"heard\":true,\"call\":0,\"name\":\"\",\"note\":\"\"}}\n{\"event\":\"happened\",\"addr\":\"net/subscribers.heard\","), "a new phone: one added with all its values, then that it was heard");
		subscriber_heard("5550004", SUBSCRIBER_SEEN, "call", NULL, "26");
		got = ask("{\"op\":\"hello\"}");
		check(strstr(got, "{\"event\":\"changed\",\"addr\":\"net/subscribers/5550004.how\",") == got && strstr(got, "\"value\":\"call\"}")
		   && strstr(got, "\"addr\":\"net/subscribers/5550004.count\",") && !strstr(got, "5550004.state"), "heard again: what has changed is told at once");
		subscriber_gone("5550004");
		got = ask("{\"op\":\"hello\"}");
		check(strstr(got, "{\"event\":\"changed\",\"addr\":\"net/subscribers/5550004.state\",") == got && strstr(got, "\"value\":\"gone\"}"),
		      "it no longer answers: told at once");
		subscriber_heard("5550004", SUBSCRIBER_DEREGISTERED, "detach", NULL, "27");
		got = ask("{\"op\":\"hello\"}");
		check(strstr(got, "{\"event\":\"happened\",\"addr\":\"net/subscribers.heard\",") && strstr(got, "{\"number\":\"5550004\",\"state\":\"deregistered\",\"how\":\"detach\",\"channel\":\"27\"}"),
		      "a phone that is heard is an event of the list");
		subscriber_heard("5550004", SUBSCRIBER_REGISTERED, "attach", NULL, NULL);
		ask("{\"op\":\"hello\"}");
		subscriber_gone("5550004");
		check(strstr(ask("{\"op\":\"hello\"}"), "\"addr\":\"net/subscribers.gone\",") != NULL, "also one that no longer answers");
		subscriber_gone("5550004");
		check(!strstr(ask("{\"op\":\"hello\"}"), "subscribers.gone"), "once");
		got = ask("{\"op\":\"do\",\"addr\":\"net/subscribers/5550004.forget\"}");
		check(strstr(got, "{\"ok\":true}\n{\"event\":\"removed\",\"addr\":\"net/subscribers/5550004\",") == got, "forgotten: removed");
		ask("{\"op\":\"unsubscribe\",\"addr\":\"net/subscribers\"}");
	}

	/* a name and the longest note, each character of it takes the most room in the file */
	{
		char request[4000], note[4000] = "", expected[4000];
		int i;

		for (i = 0; i < 511; i++)
			strcat(note, "\\u0001");
		snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"net/subscribers/5550001.describe\",\"args\":{\"name\":\"Car \\\"1\\\"\",\"note\":\"%s\"}}", note);
		check(strstr(ask(request), "\"ok\":true") && is("/5550001.name", "\"Car \\\"1\\\"\""), "a phone gets a name and a note");
		snprintf(expected, sizeof(expected), "\"value\":\"%s\"}", note);
		check(strstr(ask("{\"op\":\"get\",\"addr\":\"net/subscribers/5550001.note\"}"), expected) != NULL, "the whole note");
		strcat(note, "x");
		snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"net/subscribers/5550001.describe\",\"args\":{\"note\":\"%s\"}}", note);
		check(strstr(ask(request), "\"ok\":false") && is("/5550001.name", "\"Car \\\"1\\\"\""), "one that is too long is refused and changes nothing");

	/* a restart */
	subscribers_close();
	check(stat(FILE_NAME, &st) == 0 && (st.st_mode & 0777) == 0600, "the file is only for its owner");
	check(subscribers_open("net", FILE_NAME) == 0 && is(".known", "3"), "read again");
		check(is("/5550001.name", "\"Car \\\"1\\\"\"") && strstr(ask("{\"op\":\"get\",\"addr\":\"net/subscribers/5550001.note\"}"), expected), "with its name and note");
		check(strstr(ask("{\"op\":\"do\",\"addr\":\"net/subscribers/5550001.describe\"}"), "\"ok\":true") && is("/5550001.name", "\"\"") && is("/5550001.note", "\"\""), "both are emptied");
	}
	{
		char text[4000] = "";
		const char *got;
		size_t n;

		fp = fopen(FILE_NAME, "r");
		n = fp ? fread(text, 1, sizeof(text) - 1, fp) : 0;
		if (fp)
			fclose(fp);
		text[n] = '\0';
		got = ask("{\"op\":\"get\",\"addr\":\"net/subscribers/5550001.first_at\"}");
		check(strstr(text, "\"first\":") && strstr(text, "\"last\":") && !strstr(text, "first_at") && strstr(got, "\"value\":")
		   && fabs(atof(strstr(got, "\"value\":") + 8) - (double)time(NULL)) < 10.0, "the file has its members as before, the moments are read from it");
	}
	check(is("/5550001.state", "\"deregistered\"") && is("/5550001.ids", "{\"password\":\"\\\"1\\\\2\\\"\"}") && is("/5550001.count", "4") && is("/5550001.heard", "false"), "with all it had");
	subscriber_heard("5550001", SUBSCRIBER_REGISTERED, "roaming update", NULL, NULL);
	check(is("/5550001.heard", "true"), "heard again");
	check(strstr(ask("{\"op\":\"do\",\"addr\":\"net/subscribers.forget_all\"}"), "\"ok\":true") && is(".known", "0"), "all are forgotten");
	subscribers_close();
	check(subscribers_open("net", FILE_NAME) == 0 && is(".known", "0"), "also in the file");
	subscribers_close();

	/* a file that is not ours stays as it is */
	fp = fopen(FILE_NAME, "a");
	fprintf(fp, "{\"number\":\"1\",\"state\":\"seen\"}\nsomething else\n");
	fclose(fp);
	size = file_size();
	check(subscribers_open("net", FILE_NAME) < 0 && is(".known", "0") && is(".file", "null"), "a damaged file is not used");
	subscriber_heard("5550001", SUBSCRIBER_SEEN, "call", NULL, NULL);
	check(is(".known", "1"), "the program goes on without it");
	subscribers_close();
	check(file_size() == size, "the file is unchanged");

	control_stop();
	close(fd);
	unlink(FILE_NAME);
	unlink(FILE_NAME ".lock");
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
