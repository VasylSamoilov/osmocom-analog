/* The messages of a pager queue beyond the 1000 that the control socket shows: they are offered as places
 * become free, in the order they were given, and can be cancelled then. Runs the real pages.c and control.c. */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../libcontrol/pages.h"

void osmo_cc_set_log_cat(int cc_log_cat);
void osmo_cc_set_log_cat(int __attribute__((unused)) cc_log_cat) {}

#define SHOWN	1000
#define MAXID	1100

typedef struct msg {
	page_t	page;
	int	alive, cancelled;
} msg_t;

static msg_t *by_id[MAXID + 1];	/* the program's message of each number, NULL: gone */
static int fails;
static double now;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static void get_info(const void *msg, page_info_t *info)
{
	(void)msg;
	snprintf(info->address, sizeof(info->address), "1234");
	snprintf(info->type, sizeof(info->type), "test");
}

static int cancel_msg(void *msg, char *why, size_t len)
{
	msg_t *m = msg;

	(void)why;
	(void)len;
	m->cancelled = 1;
	pages_remove(&m->page);
	return 0;
}

static const pages_ops_t ops = { .get = get_info, .cancel = cancel_msg };

static msg_t *add(void)
{
	msg_t *m = calloc(1, sizeof(*m));
	int id;

	m->alive = 1;
	id = pages_add(&m->page, m);
	pages_text(&m->page, "text of the message", -1);
	by_id[id] = m;
	return m;
}

/* the program drops it without the control socket */
static void drop(msg_t *m)
{
	int id = m->page.id;

	pages_remove(&m->page);
	by_id[id] = NULL;
	free(m);
}

static msg_t *move(msg_t *from)
{
	msg_t *to = calloc(1, sizeof(*to));
	int id = from->page.id;

	to->alive = 1;
	pages_move(&to->page, &from->page, to);
	by_id[id] = to;
	free(from);
	return to;
}

static void poll_control(int n)
{
	while (n--)
		control_poll(now += 0.01);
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

static const char *ask(int fd, const char *request)
{
	static char text[8192];
	size_t len = 0;
	ssize_t n;

	if (send(fd, request, strlen(request), MSG_NOSIGNAL) < 0 || send(fd, "\n", 1, MSG_NOSIGNAL) < 0)
		return "";
	poll_control(3);
	while (len < sizeof(text) - 1 && (n = recv(fd, text + len, sizeof(text) - 1 - len, MSG_DONTWAIT)) > 0) {
		len += n;
		poll_control(1);
	}
	text[len] = '\0';
	return text;
}

static int shown(int id)
{
	char path[32];

	snprintf(path, sizeof(path), "t/queue/%d", id);
	return control_has(path);
}

static int cancel_by_socket(int fd, int id)
{
	char request[100];
	msg_t *m = by_id[id];
	int ok;

	snprintf(request, sizeof(request), "{\"op\":\"do\",\"addr\":\"t/queue/%d.cancel\"}", id);
	ok = strstr(ask(fd, request), "\"ok\":true") != NULL;
	/* the callback got the program's current structure of the message, which is gone from the queue now */
	ok = ok && m && m->cancelled && m->page.id == 0 && !shown(id);
	if (ok) {
		free(m);
		by_id[id] = NULL;
	}
	return ok;
}

/* The control socket shows the oldest SHOWN messages that are alive, and no other */
static int is_as_expected(int *show_count, int *alive_count)
{
	int id, alive = 0, show = 0, ok = 1;

	for (id = 1; id <= MAXID; id++) {
		int expect;

		if (by_id[id])
			alive++;
		expect = by_id[id] && alive <= SHOWN;
		if (shown(id) != expect)
			ok = 0;
		show += shown(id);
	}
	*show_count = show;
	*alive_count = alive;
	return ok;
}

static void state(int fd, const char *what)
{
	int show, alive, ok;
	char request[] = "{\"op\":\"get\",\"addr\":\"t/queue.waiting\"}", want[64];

	ok = is_as_expected(&show, &alive);
	snprintf(want, sizeof(want), "\"value\":%d", alive);
	ok = ok && strstr(ask(fd, request), want) != NULL;
	printf("      %s: alive %d shown %d\n", what, alive, show);
	check(ok, what);
}

int main(void)
{
	char dir[] = "pages-cap-XXXXXX", path[300];
	msg_t *m;
	int fd, i, id;

	logging_init();
	if (!mkdtemp(dir))
		return 1;
	snprintf(path, sizeof(path), "%s/s", dir);
	check(pages_open("t", &ops) == 0, "the queue opens");
	check(control_start("test", "1.0", path) == 0, "the socket opens");
	fd = client(path);
	check(fd >= 0, "a client connects");

	for (i = 0; i < SHOWN + 5; i++)
		add();
	state(fd, "1005 added: the first 1000 shown, 1005 waiting");
	check(!shown(1001) && !shown(1005), "the 1001st is not shown");

	check(cancel_by_socket(fd, 1), "cancel of #1 by the socket");
	state(fd, "#1 cancelled: #1001 is shown in its place");
	check(shown(1001) && !shown(1002), "only the oldest hidden one is shown");

	drop(by_id[1003]);
	state(fd, "a hidden message dropped by the program: no hole shown");

	by_id[1004] = move(by_id[1004]);
	check(!shown(1004), "a hidden message moved stays hidden");
	state(fd, "after the move of a hidden message");

	m = by_id[5];
	by_id[5] = move(m);
	check(shown(5), "a shown message moved is still shown");
	state(fd, "after the move of a shown message");

	check(cancel_by_socket(fd, 2), "cancel of #2");
	check(shown(1002) && !shown(1004), "#1002 takes the place");
	check(cancel_by_socket(fd, 3), "cancel of #3");
	check(shown(1004) && !shown(1005), "the moved #1004 comes next, in its old place in the line");
	check(cancel_by_socket(fd, 1004), "the moved message is cancelled by the socket, its callback got the new structure");
	state(fd, "#1004 cancelled, #1005 shown");
	check(shown(1005), "#1005 is shown");

	check(cancel_by_socket(fd, 5), "cancel of the moved shown #5");
	state(fd, "no hidden message left");

	/* more again: the number goes on, the place of the freed ones is taken in order */
	for (i = 0; i < 10; i++)
		add();
	state(fd, "10 more added");
	for (id = 6; id < 12; id++)
		drop(by_id[id]);
	state(fd, "6 dropped by the program");

	/* close with hidden messages, then remove all: nothing is touched after the close */
	pages_close();
	for (id = 1; id <= MAXID; id++) {
		if (by_id[id])
			drop(by_id[id]);
	}
	check(!shown(1) && !shown(1000), "all gone after close and removal");
	check(pages_open("t", &ops) == 0, "the queue opens again");
	add();
	check(shown(1016), "a new message after reopen is shown");
	for (id = 1; id <= MAXID; id++) {
		if (by_id[id])
			drop(by_id[id]);
	}
	pages_close();

	close(fd);
	control_stop();
	unlink(path);
	rmdir(dir);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails ? 1 : 0;
}
