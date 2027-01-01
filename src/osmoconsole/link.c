/* The connection to one program (link.h) */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <unistd.h>
#include <sys/socket.h>
#include "../libconsole/print.h"
#include "../libconsole/socket.h"
#include "link.h"

#define HELLO		"{\"op\":\"hello\"}\n"
#define LINE_MAX_BYTES	(8 << 20)	/* a longer line ends the connection */
#define OUT_MAX		(256 << 10)	/* requests that a program may leave unread */
#define LINES_AT_ONCE	500		/* before the others have their turn */
#define RETRY_S		2.0
#define RETRY_REFUSED_S	10.0		/* after a secret that the program does not take */

double link_time(void)
{
	struct timespec now;

	clock_gettime(CLOCK_MONOTONIC, &now);
	return (double)now.tv_sec + (double)now.tv_nsec / 1e9;
}

time_t link_second(void)
{
	struct timespec now;

	clock_gettime(CLOCK_REALTIME, &now);
	return now.tv_sec;
}

link_t *link_new(const char *name, int tcp)
{
	link_t *link = calloc(1, sizeof(*link));

	if (!link)
		return NULL;
	link->name = strdup(name);
	link->sock = -1;
	link->lines.passed_fd = -1;
	link->tcp = tcp;
	if (!link->name) {
		free(link);
		return NULL;
	}
	return link;
}

/* Forget all that belongs to a connection */
static void reset(link_t *link)
{
	int i;

	if (link->sock >= 0)
		close(link->sock);
	link->sock = -1;
	link->connecting = link->ready = link->late = link->more = link->closing = 0;
	lines_free(&link->lines);
	buffer_free(&link->out);
	for (i = 0; i < link->question_count; i++)
		free(link->questions[i].addr);
	link->question_count = 0;
	wants_free(&link->held);
	link->held_for = 0;
	doc_free(&link->hello);
	model_free(&link->model);
}

void link_free(link_t *link)
{
	reset(link);
	free(link->questions);
	free(link->name);
	free(link);
}

void link_close(link_t *link, const char *reason)
{
	reset(link);
	link->retry_at = link_time() + RETRY_S;
	snprintf(link->reason, sizeof(link->reason), "%s", reason);
}

/* Send what waits. 0, or -1: the connection has ended */
static int flush(link_t *link)
{
	ssize_t n;

	if (link->connecting || !link->out.len)
		return 0;
	n = send(link->sock, link->out.data, link->out.len, MSG_NOSIGNAL | MSG_DONTWAIT);
	if (n < 0)
		return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
	buffer_drop(&link->out, (size_t)n);
	return 0;
}

/* Keep a question until its answer comes. Its number or -1 */
static long note_question(link_t *link, enum ask ask, const char *addr)
{
	question_t *longer = link->questions, *question;
	int size = link->question_size ? link->question_size * 2 : 16;

	if (link->question_count == link->question_size) {
		longer = realloc(link->questions, (size_t)size * sizeof(*longer));
		if (!longer)
			return -1;
		link->questions = longer;
		link->question_size = size;
	}
	question = &longer[link->question_count];
	*question = (question_t){ .id = link->last_id + 1, .ask = ask, .since = link_time(), .addr = strdup(addr) };
	if (!question->addr)
		return -1;
	link->question_count++;
	return ++link->last_id;
}

/* Send the text of a request, "{...}" and a line feed, with a number put into it */
static long ask_text(link_t *link, enum ask ask, const char *addr, const char *text, size_t len)
{
	char begin[40];
	long id;

	if (link->sock < 0 || len < 2 || link->out.len + len > OUT_MAX)
		return -1;
	id = note_question(link, ask, addr);
	if (id < 0)
		return -1;
	snprintf(begin, sizeof(begin), "{\"id\":%ld,", id);
	if (buffer_reserve(&link->out, strlen(begin) + len) < 0)
		return -1;
	buffer_add(&link->out, begin, strlen(begin));
	buffer_add(&link->out, text + 1, len - 1);
	/* an error is seen again when the connection is read */
	flush(link);
	return id;
}

long link_ask(link_t *link, enum ask ask, const char *addr, const json_out_t *request)
{
	return request->nomem ? -1 : ask_text(link, ask, addr, request->text, request->len);
}

long link_ask_simple(link_t *link, enum ask ask, const char *op, const char *addr)
{
	json_out_t out = { 0 };
	long id;

	json_open(&out, NULL, '{');
	json_string(&out, "op", op);
	json_string(&out, "addr", addr);
	json_close(&out, '}');
	json_newline(&out);
	id = link_ask(link, ask, addr, &out);
	json_free(&out);
	return id;
}

int link_open(link_t *link, const char *dir)
{
	char request[SOCKET_HELLO_MAX] = HELLO, file[300];
	int len = (int)strlen(HELLO), sock;

	reset(link);
	link->retry_at = link_time() + RETRY_S;
	if (link->tcp) {
		len = socket_hello(request, sizeof(request), file, sizeof(file));
		if (len < 0) {
			snprintf(link->reason, sizeof(link->reason), "no secret in %.150s", file);
			return len;
		}
	}
	sock = socket_connect(dir, link->name, SOCK_NONBLOCK);
	if (sock < 0) {
		snprintf(link->reason, sizeof(link->reason), "%s", strerror(-sock));
		return sock;
	}
	link->sock = sock;
	link->connecting = link->tcp;
	lines_init(&link->lines, sock, LINE_MAX_BYTES);
	return (ask_text(link, ASK_HELLO, "", request, (size_t)len) < 0) ? -ENOMEM : 0;
}

short link_poll_events(const link_t *link)
{
	return (short)(POLLIN | ((link->connecting || link->out.len) ? POLLOUT : 0));
}

/* The answer to hello: from now on the program can be asked */
static void take_hello(link_t *link, const json_node_t *answer)
{
	char reason[sizeof(link->reason)];

	if (!strcmp(text_of(answer, "ok"), "true")) {
		link->ready = 1;
		link->reason[0] = '\0';
		doc_copy(&link->hello, answer);
		return;
	}
	snprintf(reason, sizeof(reason), "%s", text_of(answer, "reason"));
	link_close(link, reason);
	link->retry_at = link_time() + RETRY_REFUSED_S;
}

/* Take the question with this number off the list. 0: there is none */
static int take_question(link_t *link, long id, question_t *question)
{
	int i;

	for (i = 0; i < link->question_count && link->questions[i].id != id; i++)
		;
	if (i == link->question_count)
		return 0;
	*question = link->questions[i];
	link->question_count--;
	memmove(link->questions + i, link->questions + i + 1, (size_t)(link->question_count - i) * sizeof(*question));
	return 1;
}

static void take_answer(link_t *link, const json_node_t *answer, link_told_t told, void *arg)
{
	question_t question;

	if (!take_question(link, strtol(text_of(answer, "id"), NULL, 10), &question))
		return;
	switch (question.ask) {
	case ASK_HELLO:
		take_hello(link, answer);
		break;
	case ASK_LIST:
	case ASK_DESCRIPTION:
		model_take_list(&link->model, answer, question.ask == ASK_LIST);
		break;
	case ASK_HISTORY:
		model_take_history(&link->model, answer);
		break;
	case ASK_VALUES:
		model_take_values(&link->model, question.addr, answer);
		break;
	case ASK_USER:
		told(arg, link, question.id, answer);
		break;
	case ASK_SUBSCRIPTION:
		break;
	}
	free(question.addr);
}

/* One line of the program. 1: something has changed */
static int take_line(link_t *link, char *text, link_told_t told, void *arg)
{
	const size_t count = json_count_nodes(text);
	json_node_t *nodes = calloc(count, sizeof(*nodes));
	int changed = 0;

	link->late = 0;
	if (nodes && json_parse(nodes, count, text) == 0) {
		if (json_get(nodes, "id")) {
			take_answer(link, nodes, told, arg);
			changed = 1;
		} else if (!strcmp(text_of(nodes, "event"), "closing")) {
			snprintf(link->reason, sizeof(link->reason), "%s", text_of(nodes, "reason"));
			link->closing = link->reason[0] != '\0';
		} else {
			changed = model_take_event(&link->model, nodes);
		}
	}
	free(nodes);
	return changed;
}

/* The end of a connection in words, unless the program has said why itself */
static void ended(link_t *link, int error, link_told_t told, void *arg)
{
	char reason[sizeof(link->reason)];

	snprintf(reason, sizeof(reason), "%s", link->closing ? link->reason : (error == ECONNRESET) ? "the program has closed the connection" : strerror(error));
	link_close(link, reason);
	told(arg, link, 0, NULL);
}

/* TCP: whether the connection has been made */
static int finish_connecting(link_t *link)
{
	int error = 0;
	socklen_t len = sizeof(error);

	if (getsockopt(link->sock, SOL_SOCKET, SO_ERROR, &error, &len) < 0)
		error = errno;
	link->connecting = 0;
	return error;
}

int link_serve(link_t *link, int revents, link_told_t told, void *arg)
{
	int i, changed = 0, error = 0;
	char *text = NULL;

	if (link->connecting && !revents)
		return 0;
	if (link->connecting)
		error = finish_connecting(link);
	if (!error && flush(link) < 0 && !(revents & POLLIN))
		error = errno;
	link->more = 0;
	for (i = 0; !error && i < LINES_AT_ONCE; i++) {
		text = lines_next(&link->lines);
		if (!text) {
			error = errno;
			break;
		}
		changed |= take_line(link, text, told, arg);
		/* an answer may have closed the connection */
		if (link->sock < 0)
			return 1;
	}
	link->more = !error;
	if (error && error != EAGAIN && error != EWOULDBLOCK) {
		ended(link, error, told, arg);
		return 1;
	}
	return changed;
}

int link_check(link_t *link)
{
	const int before = link->late;

	if (link->sock >= 0 && !link->connecting)
		link->late = link->question_count && link_time() - link->questions[0].since > LINK_LATE;
	return link->late != before;
}

/*
 * Subscriptions
 */

void wants_add(wants_t *wants, double every, const char *path, const char *name)
{
	const int size = wants->size ? wants->size * 2 : 8;
	want_t *longer = wants->list, *want;
	int n;

	if (wants->count == wants->size) {
		longer = realloc(wants->list, (size_t)size * sizeof(*longer));
		if (!longer)
			return;
		wants->list = longer;
		wants->size = size;
	}
	want = &longer[wants->count];
	n = snprintf(want->addr, sizeof(want->addr), "%s%s%s", path, name[0] ? "." : "", name);
	want->every = every;
	if (n >= 0 && (size_t)n < sizeof(want->addr))
		wants->count++;
}

void wants_free(wants_t *wants)
{
	free(wants->list);
	memset(wants, 0, sizeof(*wants));
}

static int has_want(const wants_t *wants, const want_t *want)
{
	int i;

	for (i = 0; i < wants->count; i++) {
		if (wants->list[i].every == want->every && !strcmp(wants->list[i].addr, want->addr))
			return 1;
	}
	return 0;
}

/* Write a request with a number: every of a subscription, after of the history */
static void ask_number(link_t *link, enum ask ask, const char *op, const char *addr, const char *key, double number)
{
	json_out_t out = { 0 };

	json_open(&out, NULL, '{');
	json_string(&out, "op", op);
	json_string(&out, "addr", addr);
	json_number(&out, key, number);
	json_close(&out, '}');
	json_newline(&out);
	link_ask(link, ask, addr, &out);
	json_free(&out);
}

/* 1 if there is a subscription to the address, of any interval */
static int has_addr(const wants_t *wants, const char *addr)
{
	int i;

	for (i = 0; i < wants->count && strcmp(wants->list[i].addr, addr); i++)
		;
	return i < wants->count;
}

void link_want(link_t *link, const wants_t *wants)
{
	wants_t held = { 0 };
	const want_t *want;
	int i;

	/* what is wanted at another interval is replaced by the new subscription */
	for (i = 0; i < link->held.count; i++) {
		if (!has_addr(wants, link->held.list[i].addr))
			link_ask_simple(link, ASK_SUBSCRIPTION, "unsubscribe", link->held.list[i].addr);
	}
	for (i = 0; i < wants->count; i++) {
		want = &wants->list[i];
		wants_add(&held, want->every, want->addr, "");
		if (has_want(&link->held, want))
			continue;
		ask_number(link, ASK_SUBSCRIPTION, "subscribe", want->addr, "every", want->every);
		if (want->addr[0])
			continue;
		link_ask_simple(link, ASK_LIST, "list", "");
		ask_number(link, ASK_HISTORY, "history", "", "after", (double)model_last_event(&link->model));
	}
	wants_free(&link->held);
	link->held = held;
}
