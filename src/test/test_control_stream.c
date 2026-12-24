/* Streams over the control socket: the descriptor comes with its answer, who holds a stream, what is left at the end */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <errno.h>
#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"

#define SOCKET	"test_control_stream.sock"
#define RATE	8000

void osmo_cc_set_log_cat(int cat);
void osmo_cc_set_log_cat(int cat) { (void)cat; }

static int fails;
static double now;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static control_stream_t streams[] = {
	{ .name = "audio", .help = "received", .unit = "Hz", .channels = 1, .rate = RATE },
	{ .name = "iq", .channels = 2, .rate = 2 * RATE },
	{ .name = NULL }
};

typedef struct status { char text[60000]; } status_t;
static char filler = 'a';

/* a text that is another one each time: events that nobody reads */
static void get_status(void *obj, void *status)
{
	status_t *s = status;

	(void)obj;
	memset(s->text, filler, sizeof(s->text) - 1);
	filler = (filler == 'z') ? 'a' : filler + 1;
}

static const control_field_t fields[] = { { .name = "text", .type = CONTROL_STRING }, { .name = NULL } };
static const control_component_t receiver = { .path = "rx", .help = "a receiver", .streams = streams };
static const control_component_t noise = { .path = "noise", .status = fields, .status_size = sizeof(status_t), .get_status = get_status };

static int descriptors(void)
{
	DIR *dir = opendir("/proc/self/fd");
	int n = 0;

	while (dir && readdir(dir))
		n++;
	closedir(dir);
	return n;
}

static void poll_program(int passes)
{
	while (passes--)
		control_poll(now += 0.1);
}

static int connect_client(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = SOCKET };
	int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0);

	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		check(0, "connect");
	poll_program(1);
	return fd;
}

static void request(int client, const char *op, const char *addr)
{
	char text[200];
	int len = snprintf(text, sizeof(text), "{\"op\":\"%s\",\"addr\":\"%s\"}\n", op, addr);

	if (send(client, text, len, 0) != len)
		check(0, "request sent");
}

static char got[8 << 20];

/* What there is, with the last descriptor that came (-1: none) and where in got the call began that brought it */
static size_t receive(int client, int *fd, size_t *with)
{
	size_t len = 0;
	int passes;

	*fd = -1;
	for (passes = 0; passes < 40; passes++) {
		char control[CMSG_SPACE(sizeof(int))];
		struct iovec part = { got + len, 5000 };
		struct msghdr m = { .msg_iov = &part, .msg_iovlen = 1, .msg_control = control, .msg_controllen = sizeof(control) };
		struct cmsghdr *c;
		ssize_t n = 0;

		while (len + 5000 < sizeof(got) && (n = recvmsg(client, &m, 0)) > 0) {
			c = CMSG_FIRSTHDR(&m);
			if (c && c->cmsg_type == SCM_RIGHTS) {
				if (*fd >= 0)
					close(*fd);
				memcpy(fd, CMSG_DATA(c), sizeof(int));
				*with = len;
			}
			len += n;
			part.iov_base = got + len;
			m.msg_controllen = sizeof(control);
		}
		poll_program(1);
	}
	got[len] = '\0';
	return len;
}

static void test_one(void)
{
	double samples[2][1500], *channel[2] = { samples[0], samples[1] };
	float read[2 * 1500];
	int client, fd, i;
	stream_reader_t r;
	size_t with = 0;

	client = connect_client();
	request(client, "list", "rx");
	receive(client, &fd, &with);
	check(strstr(got, "\"streams\":[{\"name\":\"audio\",\"help\":\"received\",\"unit\":\"Hz\",\"channels\":1,\"rate\":8000}") != NULL, "in the list");
	for (i = 0; i < 1500; i++) {
		samples[0][i] = i;
		samples[1][i] = -i;
	}
	control_stream_samples(&streams[1], channel, 1500);
	check(!streams[1].ring.header && !streams[1].holders, "nothing is made while nobody reads");
	request(client, "stream", "rx.iq");
	receive(client, &fd, &with);
	check(fd >= 0 && strstr(got, "\"ok\":true,\"stream\":{\"format\":\"float\",\"channels\":2,\"rate\":16000,\"frames\":16000}"), "the answer with a descriptor");
	check(stream_reader_open(&r, fd) == 0 && r.rate == 2 * RATE, "it is the stream");
	close(fd);
	control_stream_samples(&streams[1], channel, 1500);
	check(stream_read(&r, read, 1500) == 1500 && read[2 * 1499] == 1499.0 && read[2 * 1499 + 1] == -1499.0 && read[2 * 600] == 600.0, "its samples");
	request(client, "stream", "rx.iq");
	receive(client, &fd, &with);
	check(fd >= 0 && streams[1].holders == 1, "asked again: another descriptor, held once");
	close(fd);
	request(client, "unstream", "rx.iq");
	receive(client, &fd, &with);
	check(strstr(got, "\"ok\":true") && !streams[1].holders && !streams[1].ring.header, "given back");
	request(client, "unstream", "rx.iq");
	receive(client, &fd, &with);
	check(strstr(got, "ENOENT") != NULL, "not held any more");
	request(client, "stream", "rx.nothing");
	receive(client, &fd, &with);
	check(strstr(got, "ENOENT") && fd < 0, "no such stream");
	stream_reader_close(&r);
	close(client);
	poll_program(2);
}

static void test_two(void)
{
	int before = descriptors(), a, b, fd;
	size_t with;

	a = connect_client();
	b = connect_client();
	request(a, "stream", "rx.audio");
	receive(a, &fd, &with);
	close(fd);
	request(b, "stream", "rx.audio");
	receive(b, &fd, &with);
	close(fd);
	check(streams[0].holders == 2, "two clients");
	close(a);
	poll_program(2);
	check(streams[0].holders == 1 && streams[0].ring.header, "one has gone, the other one still reads");
	/* asks and goes without taking the answer */
	a = connect_client();
	request(a, "stream", "rx.iq");
	close(a);
	poll_program(2);
	check(!streams[1].holders && !streams[1].ring.header, "one that does not wait for its answer");
	control_remove(&receiver);
	receive(b, &fd, &with);
	check(strstr(got, "\"event\":\"ended\",\"addr\":\"rx.audio\"") && !streams[0].holders && !streams[0].ring.header, "the component goes: the reader is told");
	control_add(&receiver);
	close(b);
	poll_program(2);
	check(descriptors() == before, "no descriptor is left");
}

/* A client that has not read for a while: its events and answers fill the socket and the program's memory */
static void test_backlog(void)
{
	int client = connect_client(), fd, i, lines = 0;
	size_t with = 0, len, line;
	stream_reader_t r;
	char *p;

	request(client, "subscribe", "noise");
	poll_program(20);
	request(client, "stream", "rx.audio");
	poll_program(1);
	request(client, "stream", "rx.iq");
	poll_program(3);
	len = receive(client, &fd, &with);
	p = strstr(got, "\"rate\":8000");
	check(len > 700000 && p, "a client with much to read asks for two streams");
	/* the last one came with the call that has the first byte of its answer */
	p = strstr(got, "\"rate\":16000");
	for (line = p ? p - got : 0; line && got[line - 1] != '\n'; line--)
		;
	check(p && fd >= 0 && with <= line && line < with + 5000, "the descriptor comes with its answer");
	check(stream_reader_open(&r, fd) == 0 && r.channels == 2, "and is the right one");
	close(fd);
	stream_reader_close(&r);
	for (i = 0; i < (int)len; i++)
		lines += (got[i] == '\n');
	check(lines > 12 && got[0] == '{', "nothing else is lost");
	close(client);
	poll_program(2);
	check(!streams[0].holders && !streams[1].holders, "gone while holding both");
}

static void test_tcp(void)
{
	struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(47113) };
	int client, fd;
	size_t with;

	control_stop();
	check(control_start("test", "1", "tcp:127.0.0.1:47113") == 0, "over TCP");
	inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
	client = socket(AF_INET, SOCK_STREAM, 0);
	if (connect(client, (struct sockaddr *)&a, sizeof(a)) < 0)
		check(0, "connect");
	fcntl(client, F_SETFL, O_NONBLOCK);
	poll_program(2);
	request(client, "stream", "rx.audio");
	usleep(20000);
	receive(client, &fd, &with);
	check(strstr(got, "ENOTSUP") && !streams[0].holders, "no stream, and the reason");
	close(client);
}

int main(void)
{
	int before;

	logging_init();
	before = descriptors();
	control_add(&receiver);
	control_add(&noise);
	check(control_start("test", "1", "./" SOCKET) == 0, "started");
	test_one();
	test_two();
	test_backlog();
	close(connect_client());
	test_tcp();
	control_stop();
	check(descriptors() == before, "all closed at the end");
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
