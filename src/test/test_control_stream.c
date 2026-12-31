/* Streams over the control socket: the descriptor comes with its answer, who holds a stream, what is left at the end */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <errno.h>
#include <dirent.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <sys/wait.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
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
	{ .name = "microphone", .channels = 1, .rate = RATE, .to_program = 1 },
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

static char got[24 << 20];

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
	check(strstr(got, "\"event\":\"stream_ended\",\"addr\":\"rx.audio\"") && !streams[0].holders && !streams[0].ring.header, "the component goes: the reader is told");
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

/*
 * A stream to the program
 */

#define GUARD	12345.0F

/* What the program gets of the microphone, max at most; -1: more than that, or a value that is none */
static long get_frames(float *frames, size_t max, uint64_t *lost)
{
	size_t n, i;

	frames[max] = GUARD;
	n = control_stream_read(&streams[2], frames, max, lost);
	if (n > max || frames[max] != GUARD)
		return -1;
	for (i = 0; i < n; i++) {
		if (!(frames[i] >= -1.0F && frames[i] <= 1.0F))
			return -1;
	}
	return (long)n;
}

/* A value of 0..1 for each frame number, exact as a float */
static float value_of(uint64_t number)
{
	return (float)(number % 4096) / 4096.0F;
}

static void put_values(stream_writer_t *w, int num)
{
	float frames[4096];
	int i;

	for (i = 0; i < num; i++)
		frames[i] = value_of(w->count + (uint64_t)i);
	stream_write(w, frames, (size_t)num);
}

static int hold_microphone(int client, stream_writer_t *w)
{
	size_t with;
	int fd, rate = 0, rc;

	request(client, "stream", "rx.microphone");
	receive(client, &fd, &with);
	rc = (fd >= 0) ? stream_writer_attach(w, fd, &rate) : -1;
	if (fd >= 0)
		close(fd);
	return (rc == 0 && rate == RATE) ? 0 : -1;
}

/* Numbers that come one after the other, from first on */
static int in_order(const float *frames, long n, uint64_t first)
{
	long i;

	for (i = 0; i < n && frames[i] == value_of(first + (uint64_t)i); i++)
		;
	return i == n;
}

static void test_input(void)
{
	static float frames[8001];
	int before = descriptors(), a = connect_client(), b = connect_client(), fd, i, good = 1;
	uint64_t lost = 0, next = 0;
	stream_writer_t w, old;
	float odd[6] = { NAN, INFINITY, -INFINITY, 1e30F, -1e30F, 0.5F };
	size_t with;
	long n;

	request(a, "list", "rx");
	receive(a, &fd, &with);
	check(strstr(got, "{\"name\":\"microphone\",\"channels\":1,\"rate\":8000,\"direction\":\"to_program\"}") && strstr(got, "\"rate\":16000}"), "the list tells the direction, only of this one");
	check(get_frames(frames, 8000, &lost) == 0 && !streams[2].input.header, "nothing is made while nobody sends");

	request(a, "stream", "rx.microphone");
	receive(a, &fd, &with);
	check(strstr(got, "\"frames\":8000,\"direction\":\"to_program\"}") && fd >= 0, "the answer with a descriptor");
	check(ftruncate(fd, 4096) < 0 && ftruncate(fd, 1 << 20) < 0 && fcntl(fd, F_ADD_SEALS, F_SEAL_WRITE) < 0, "the client cannot change the size of the memory, nor seal it");
	check(stream_writer_attach(&w, fd, &i) == 0 && i == RATE && w.channels == 1, "it can write");
	close(fd);
	for (i = 0; i < 100; i++) {
		put_values(&w, 77 + i);
		n = get_frames(frames, 8000, &lost);
		good &= n == 77 + i && in_order(frames, n, next);
		next += (uint64_t)n;
	}
	check(good && !lost && next > 12000, "all samples arrive as they were sent, over the end of the ring");

	request(b, "stream", "rx.microphone");
	receive(b, &fd, &with);
	check(strstr(got, "EBUSY") && fd < 0 && streams[2].holders == 1, "a second client is refused");
	request(a, "stream", "rx.microphone");
	receive(a, &fd, &with);
	check(strstr(got, "EBUSY") && fd < 0 && streams[2].holders == 1, "and a second request of the first one");

	stream_write(&w, odd, 6);
	n = get_frames(frames, 8000, &lost);
	check(n == 6 && frames[0] == 0.0F && frames[1] == 0.0F && frames[2] == 0.0F && frames[3] == 1.0F && frames[4] == -1.0F && frames[5] == 0.5F,
	      "what is no number is 0, the rest is limited");
	for (i = 0; i < 5; i++)
		put_values(&w, 4000);
	lost = 0;
	n = get_frames(frames, 960, &lost);
	check(n == 960 && lost == 20000 - 960 && in_order(frames, n, w.count - 960), "too much at once: the newest, the others are counted");
	check(get_frames(frames, 960, &lost) == 0, "and nothing is left behind");

	old = w;
	request(a, "unstream", "rx.microphone");
	receive(a, &fd, &with);
	check(strstr(got, "\"ok\":true") && !streams[2].holders && !streams[2].input.header, "given back");
	check(hold_microphone(b, &w) == 0, "now the second client can have it");
	put_values(&old, 100);
	check(get_frames(frames, 960, &lost) == 0, "the first one can no longer send");
	stream_writer_close(&old);
	put_values(&w, 100);
	close(b);
	check(get_frames(frames, 960, &lost) == 100, "the last samples of a client that goes");
	poll_program(2);
	check(!streams[2].holders && !streams[2].input.header, "gone: released");
	stream_writer_close(&w);

	check(hold_microphone(a, &w) == 0, "held again");
	control_remove(&receiver);
	receive(a, &fd, &with);
	check(strstr(got, "\"event\":\"stream_ended\",\"addr\":\"rx.microphone\"") && !streams[2].holders, "the component goes: the client is told");
	control_add(&receiver);
	put_values(&w, 100);
	check(get_frames(frames, 960, &lost) == 0, "and its samples go nowhere");
	stream_writer_close(&w);
	close(a);
	poll_program(2);
	check(descriptors() == before, "no descriptor is left");
}

static double cpu_time(void)
{
	struct timespec t;

	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
	return (double)t.tv_sec + (double)t.tv_nsec / 1e9;
}

/* Another process that holds the microphone: it writes without a pause, with spoil it also overwrites the header */
static pid_t start_client(int spoil)
{
	static const uint64_t values[] = { 0, 1, 1000, 8000, 8001, 1ULL << 31, 1ULL << 32, 1ULL << 62, 1ULL << 63, ~0ULL };
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = SOCKET };
	char text[1000], control[CMSG_SPACE(sizeof(int))];
	struct iovec part = { text, sizeof(text) };
	struct msghdr m = { .msg_iov = &part, .msg_iovlen = 1, .msg_control = control, .msg_controllen = sizeof(control) };
	pid_t pid = fork();
	stream_writer_t w;
	uint64_t *header;
	int client, fd, rate, i;

	if (pid)
		return pid;
	alarm(30);
	client = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(client, (struct sockaddr *)&a, sizeof(a)) < 0)
		_exit(1);
	request(client, "stream", "rx.microphone");
	if (recvmsg(client, &m, 0) <= 0 || !CMSG_FIRSTHDR(&m))
		_exit(1);
	memcpy(&fd, CMSG_DATA(CMSG_FIRSTHDR(&m)), sizeof(int));
	if (stream_writer_attach(&w, fd, &rate) < 0)
		_exit(1);
	header = (uint64_t *)w.header;
	for (;;) {
		put_values(&w, 160);
		for (i = 0; spoil && i < 10; i++)
			header[random() % (long)(sizeof(stream_header_t) / sizeof(uint64_t))] = (random() & 1) ? values[random() % 10] : w.count + (uint64_t)(random() % 20000) - 10000;
	}
}

/* Read from such a client for a second, then it is killed */
static void test_other_process(int spoil)
{
	static float frames[961];
	pid_t pid = start_client(spoil);
	long reads = 0, bad = 0, all = 0, wrong = 0, n, i;
	double begin, took, whole = 0.0, longest = 0.0, end = control_time() + 1.0;
	uint64_t lost = 0;

	while (control_time() < end) {
		poll_program(1);
		begin = cpu_time();
		n = get_frames(frames, 960, &lost);
		took = cpu_time() - begin;
		longest = (took > longest) ? took : longest;
		whole += took;
		reads++;
		if (n < 0) {
			bad++;
			continue;
		}
		all += n;
		for (i = 1; i < n; i++)
			wrong += frames[i] != value_of((uint64_t)(frames[i - 1] * 4096.0F) + 1);
	}
	kill(pid, SIGKILL);
	waitpid(pid, NULL, 0);
	printf("      %ld reads, %ld frames, %ld not in order, a read takes %.1f us, the longest %.0f us\n", reads, all, wrong, whole / (double)reads * 1e6, longest * 1e6);
	check(!bad && all > 960 && (spoil || !wrong), spoil ? "a header that is overwritten at any time: never more than asked for, all values valid" : "a client that writes without a pause: all in order");
	poll_program(3);
	check(!streams[2].holders && !streams[2].input.header, "it dies while it writes: released");
}

/* Each field of the header with each value, one after the other */
static void test_header(void)
{
	static const uint64_t values[] = { 0, 1, 7999, 8000, 8001, 1ULL << 31, 1ULL << 32, 1ULL << 40, 1ULL << 63, ~0ULL };
	static float frames[961];
	int client = connect_client(), field, i, good = 1;
	stream_header_t kept;
	uint64_t lost = 0;
	stream_writer_t w;

	if (hold_microphone(client, &w) < 0) {
		check(0, "held");
		return;
	}
	for (field = 0; field < (int)(sizeof(kept) / sizeof(uint64_t)); field++) {
		for (i = 0; i < 20; i++) {
			put_values(&w, 100);
			memcpy(&kept, w.header, sizeof(kept));
			/* the value itself, then so far behind the right one */
			((uint64_t *)w.header)[field] = (i < 10) ? values[i] : ((uint64_t *)&kept)[field] - values[i - 10];
			good &= get_frames(frames, 960, &lost) >= 0 && get_frames(frames, 960, &lost) >= 0;
			memcpy(w.header, &kept, sizeof(kept));
			get_frames(frames, 960, &lost);
			put_values(&w, 100);
			good &= get_frames(frames, 960, &lost) == 100 && in_order(frames, 100, w.count - 100);
		}
	}
	check(good, "size, begun, written and the others with 20 values each: nothing invalid, afterwards all is right again");
	stream_writer_close(&w);
	close(client);
	poll_program(2);
}

/* what a page in a browser sends, with a request as its body */
#define HTTP_POST "POST / HTTP/1.1\r\nHost: 127.0.0.1:47113\r\nContent-Type: text/plain\r\nContent-Length: 15\r\n\r\n{\"op\":\"hello\"}\n"

static char secret[CONTROL_SECRET_LEN + 1];

/* A connection that has not sent the secret */
static int connect_bare(void)
{
	struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(47113) };
	int client = socket(AF_INET, SOCK_STREAM, 0);

	inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
	if (connect(client, (struct sockaddr *)&a, sizeof(a)) < 0)
		check(0, "connect");
	fcntl(client, F_SETFL, O_NONBLOCK);
	poll_program(2);
	return client;
}

static void send_hello(int client, const char *with)
{
	char text[200];
	int len = snprintf(text, sizeof(text), "{\"op\":\"hello\",\"secret\":\"%s\"}\n", with);

	if (send(client, text, len, 0) != len)
		check(0, "request sent");
}

static int connect_tcp(void)
{
	int client = connect_bare(), passes;
	char answer[500];
	size_t len = 0;
	ssize_t n;

	send_hello(client, secret);
	for (passes = 0; passes < 200 && !memchr(answer, '\n', len); passes++) {
		poll_program(1);
		n = recv(client, answer + len, sizeof(answer) - len, 0);
		if (n > 0)
			len += n;
		else
			usleep(500);
	}
	if (len < 10 || memcmp(answer, "{\"ok\":true", 10))
		check(0, "the secret is taken");
	return client;
}

/* The next samples of rx.iq: the number of the frame and its half */
static void write_frames(int num)
{
	static float next;
	float frames[2];

	while (num--) {
		frames[0] = next;
		frames[1] = next / 2;
		control_stream_frames(&streams[1], frames, 1);
		next++;
	}
}

/* Take what there is; 1: closed by the program */
static int take(int client, size_t *len)
{
	ssize_t n;
	int passes;

	for (passes = 0; passes < 20; passes++) {
		while ((n = recv(client, got + *len, sizeof(got) - *len, 0)) > 0)
			*len += n;
		if (n == 0)
			return 1;
		usleep(500);
		poll_program(1);
	}
	return 0;
}

/* The answer to a first request that is not admitted: the error, then the end of the connection */
static int refused(int client)
{
	size_t len = 0;
	int closed = take(client, &len);

	got[len] = '\0';
	close(client);
	return closed == 1 && strstr(got, "EACCES") && !strstr(got, "\"ok\":true");
}

/* The chunks in got from at on. The frames, -1: a wrong one; first: the number of the first frame, gaps: frames missing between chunks */
static long read_chunks(size_t at, size_t len, uint64_t *first, uint64_t *gaps)
{
	stream_chunk_t head;
	uint64_t next = 0;
	float frame[2], offset = 0.0;
	long all = 0;
	uint32_t i;

	*gaps = 0;
	while (at < len) {
		if (len - at < sizeof(head))
			return -1;
		memcpy(&head, got + at, sizeof(head));
		at += sizeof(head);
		if (!head.frames || head.bytes != head.frames * sizeof(frame) || head.bytes > len - at)
			return -1;
		for (i = 0; i < head.frames; i++, at += sizeof(frame)) {
			memcpy(frame, got + at, sizeof(frame));
			if (!all && !i)
				offset = frame[0] - head.number;
			if (frame[0] != offset + head.number + i || frame[1] != frame[0] / 2)
				return -1;
		}
		if (!all)
			*first = head.number;
		else
			*gaps += head.number - next;
		next = head.number + head.frames;
		all += head.frames;
	}
	return all;
}

/* A connection that has become the microphone, its answer is taken; -1: refused */
static int tcp_microphone(void)
{
	int client = connect_tcp(), fd, on = 1;
	size_t with;

	setsockopt(client, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
	request(client, "stream", "rx.microphone");
	usleep(5000);
	receive(client, &fd, &with);
	if (strstr(got, "\"direction\":\"to_program\"") && fd < 0)
		return client;
	close(client);
	return -1;
}

static int send_all(int client, const void *data, size_t len)
{
	return send(client, data, len, MSG_NOSIGNAL) == (ssize_t)len;
}

/* The program has closed the connection and released the microphone */
static int is_closed(int client)
{
	size_t len = 0;
	int closed = take(client, &len);

	close(client);
	return closed && !streams[2].holders && !streams[2].input.header;
}

static const struct {
	stream_chunk_t	head;
	const char	*what;
} wrong_chunks[] = {
	{ { 0, 0, 0 }, "a chunk without frames: closed" },
	{ { 0, 0xffffffff, 0xffffffff }, "the largest numbers: closed" },
	{ { 0, 0x40000000, 0 }, "frames whose bytes do not fit into 32 bits: closed" },
	{ { 0, 0x40000001, 4 }, "the same with the bytes of one frame: closed" },
	{ { 0, (STREAM_CHUNK_MAX - sizeof(stream_chunk_t)) / 4 + 1, STREAM_CHUNK_MAX - sizeof(stream_chunk_t) + 4 }, "one frame too long: closed" },
	{ { 0, 2, 7 }, "not a multiple of a frame: closed" },
	{ { 0, 3, 8 }, "frames and bytes that do not agree: closed" },
};

static void test_wrong_chunks(void)
{
	static float frames[961];
	char chunk[1000];
	uint64_t lost = 0;
	int client, i, good;

	for (i = 0; i < (int)(sizeof(wrong_chunks) / sizeof(wrong_chunks[0])); i++) {
		client = tcp_microphone();
		memset(chunk, 0, sizeof(chunk));
		memcpy(chunk, &wrong_chunks[i].head, sizeof(stream_chunk_t));
		good = send_all(client, chunk, sizeof(chunk));
		check(good && is_closed(client), wrong_chunks[i].what);
	}
	client = tcp_microphone();
	stream_chunk_make(chunk, 0, frames, 200, 1);
	good = send_all(client, chunk, 400);
	usleep(2000);
	poll_program(2);
	check(good && get_frames(frames, 960, &lost) == 0 && streams[2].holders == 1, "half a chunk: the rest is waited for");
	close(client);
	usleep(2000);
	poll_program(3);
	check(!streams[2].holders && !streams[2].input.header, "it goes in the middle of a chunk: released");
}

/* The shortest chunks without a pause */
static void test_flood(int client)
{
	static float frames[16385];
	static char flood[1 << 20];
	const size_t len = sizeof(flood) - sizeof(flood) % 20;
	double begin, took, longest = 0.0;
	uint64_t lost = 0;
	long n, most = 0, all = 0;
	ssize_t sent;
	size_t at;
	int i;

	for (at = 0; at < len; at += 20)
		stream_chunk_make(flood + at, 0, frames, 1, 1);
	for (i = 0, at = 0; i < 1000 && all < (long)len / 20; i++) {
		sent = (at < len) ? send(client, flood + at, len - at, MSG_NOSIGNAL) : 0;
		at += (sent > 0) ? (size_t)sent : 0;
		begin = cpu_time();
		poll_program(1);
		took = cpu_time() - begin;
		longest = (took > longest) ? took : longest;
		n = get_frames(frames, 16384, &lost);
		most = (n > most) ? n : most;
		all += n;
	}
	printf("      %ld chunks of one frame in %d passes, at most %ld in one, the longest %.0f us\n", all, i, most, longest * 1e6);
	check(all == (long)len / 20 && !lost && most <= 65536 / 20 + 1, "a client without a pause: a pass takes 64 KB at most");
	close(client);
	usleep(2000);
	poll_program(25);
	check(!streams[2].holders && !streams[2].input.header, "gone: released");
}

static void test_tcp_input(void)
{
	static float frames[16385], values[16384];
	static char chunk[STREAM_CHUNK_MAX];
	const int sizes[] = { 1, 80, 2048, (STREAM_CHUNK_MAX - sizeof(stream_chunk_t)) / sizeof(float) };
	const float odd[4] = { NAN, INFINITY, 1e30F, -1e30F };
	uint64_t lost = 0, number = 0;
	int client, second, i, k, good = 1;
	size_t len, at, part;
	long n;

	client = tcp_microphone();
	check(client >= 0 && streams[2].holders == 1, "a microphone over TCP: the answer, no descriptor");
	second = connect_tcp();
	request(second, "stream", "rx.microphone");
	usleep(5000);
	receive(second, &i, &len);
	check(strstr(got, "EBUSY") && streams[2].holders == 1, "a second client is refused");
	close(second);
	for (i = 0; i < 4; i++) {
		for (k = 0; k < sizes[i]; k++)
			values[k] = value_of(number + (uint64_t)k);
		len = stream_chunk_make(chunk, number, values, (size_t)sizes[i], 1);
		/* in pieces that end anywhere */
		for (at = 0; at < len; at += part) {
			part = (len - at < 6001) ? len - at : 6001;
			good &= send_all(client, chunk + at, part);
			usleep(500);
			poll_program(1);
		}
		poll_program(2);
		n = get_frames(frames, 16384, &lost);
		good &= n == ((sizes[i] < 8000) ? sizes[i] : 8000) && in_order(frames, n, number + (uint64_t)(sizes[i] - n));
		number += (uint64_t)sizes[i];
	}
	check(good && lost == (uint64_t)sizes[3] - 8000, "chunks of 1 to 16380 frames in pieces: exact samples, the ring keeps the newest second");
	len = stream_chunk_make(chunk, 0, odd, 4, 1);
	good = send_all(client, chunk, len);
	usleep(2000);
	poll_program(1);
	check(good && get_frames(frames, 960, &lost) == 4 && frames[0] == 0.0F && frames[1] == 0.0F && frames[2] == 1.0F && frames[3] == -1.0F, "what is no number is 0, the rest is limited");
	test_flood(client);
	test_wrong_chunks();

	client = tcp_microphone();
	control_remove(&receiver);
	check(client >= 0 && is_closed(client), "the component goes: closed");
	control_add(&receiver);
	client = tcp_microphone();
	check(client >= 0 && streams[2].holders == 1, "and it can be held again");
	control_stop();
	check(!streams[2].holders && !streams[2].input.header, "the end of the program: released");
	close(client);
	check(control_start("test", "1", "tcp:127.0.0.1:47113") == 0, "started again");
}

static void test_tcp(void)
{
	char dir[] = "control-stream-test-XXXXXX", cwd[200], full[256], file[400], sub[300], again[CONTROL_SECRET_LEN + 1] = "";
	uint64_t first = 0, gaps = 0;
	size_t len = 0, with;
	int client, slow, fd;
	struct stat st;
	char *end;
	FILE *fp;
	long n;

	control_stop();
	if (!mkdtemp(dir) || !getcwd(cwd, sizeof(cwd)))
		exit(1);
	snprintf(full, sizeof(full), "%s/%s", cwd, dir);
	snprintf(sub, sizeof(sub), "%s/osmocom", full);
	snprintf(file, sizeof(file), "%s/" CONTROL_SECRET_FILE, sub);
	setenv("XDG_RUNTIME_DIR", full, 1);
	check(control_start("test", "1", "tcp:127.0.0.1:47113") == 0, "over TCP");
	fp = fopen(file, "r");
	check(fp && fread(secret, 1, CONTROL_SECRET_LEN + 1, fp) == CONTROL_SECRET_LEN && strspn(secret, "0123456789abcdef") == CONTROL_SECRET_LEN
	   && stat(file, &st) == 0 && (st.st_mode & 0777) == 0600, "the secret is in a file only for this user");
	if (fp)
		fclose(fp);
	control_stop();
	chmod(file, 0640);
	check(control_start("test", "1", "tcp:127.0.0.1:47113") == -EPERM, "a secret that others can read is not taken");
	chmod(file, 0600);
	check(control_start("test", "1", "tcp:127.0.0.1:47113") == 0, "started again");
	fp = fopen(file, "r");
	check(fp && fread(again, 1, CONTROL_SECRET_LEN, fp) == CONTROL_SECRET_LEN && !strcmp(again, secret), "the same secret");
	if (fp)
		fclose(fp);

	client = connect_bare();
	request(client, "get", "noise");
	check(refused(client), "a first request without the secret: refused and closed");
	client = connect_bare();
	request(client, "hello", "");
	request(client, "get", "noise");
	check(refused(client), "hello without the secret: refused and closed");
	client = connect_bare();
	memset(again, '0', CONTROL_SECRET_LEN);
	send_hello(client, again);
	request(client, "get", "noise");
	check(refused(client), "a wrong secret: refused and closed");
	client = connect_bare();
	send_hello(client, "0");
	check(refused(client), "a short secret: refused and closed");

	client = connect_bare();
	if (send(client, HTTP_POST, sizeof(HTTP_POST) - 1, 0) != sizeof(HTTP_POST) - 1)
		check(0, "request sent");
	check(take(client, &len) == 1 && len == 0, "a first line that is no request: closed, nothing answered");
	close(client);

	client = connect_tcp();
	request(client, "hello", "");
	if (send(client, "GET / HTTP/1.1\r\n", 16, 0) != 16)
		check(0, "request sent");
	usleep(20000);
	receive(client, &fd, &with);
	check(strstr(got, "\"program\":\"test\"") && strstr(got, "EINVAL"), "a later line that is no request: an error, not closed");
	close(client);
	len = 0;

	client = connect_tcp();
	request(client, "subscribe", "rx");
	request(client, "stream", "rx.iq");
	usleep(20000);
	receive(client, &fd, &with);
	check(strstr(got, "EBUSY") && !streams[1].holders, "not on a connection with subscriptions");
	close(client);

	client = connect_tcp();
	request(client, "stream", "rx.iq");
	/* no longer a connection for requests */
	request(client, "hello", "");
	usleep(20000);
	poll_program(2);
	write_frames(20000);
	take(client, &len);
	write_frames(3);
	take(client, &len);
	end = memchr(got, '\n', len);
	check(end && !strncmp(got, "{\"ok\":true,\"stream\":{\"format\":\"float\",\"channels\":2", 50), "the answer, then samples");
	n = end ? read_chunks(end + 1 - got, len, &first, &gaps) : -1;
	printf("      %ld frames from number %llu, %llu missing\n", n, (unsigned long long)first, (unsigned long long)gaps);
	check(n == 16003 && first == 4000 && gaps == 0, "all that were in the ring, and those that came later");

	slow = connect_tcp();
	request(slow, "stream", "rx.iq");
	usleep(20000);
	poll_program(2);
	check(streams[1].holders == 2, "a second one that does not read");
	for (n = 0; n < 1500; n++) {
		write_frames(8000);
		control_poll(now += 0.1);
	}
	len = 0;
	check(streams[1].holders == 2, "it may be late");
	control_remove(&receiver);
	check(!streams[1].holders && !streams[1].ring.header, "the component goes");
	check(take(slow, &len) == 1, "the rest is sent, then it is closed");
	end = memchr(got, '\n', len);
	n = end ? read_chunks(end + 1 - got, len, &first, &gaps) : -1;
	printf("      %ld frames, %llu missing\n", n, (unsigned long long)gaps);
	check(n > 16000 && gaps > 0 && n + gaps == 1500 * 8000, "what it has lost is seen in the numbers");
	close(slow);
	close(client);
	poll_program(2);
	control_add(&receiver);

	/* gone in the middle */
	client = connect_tcp();
	request(client, "stream", "rx.iq");
	usleep(20000);
	poll_program(2);
	write_frames(1000);
	close(client);
	usleep(20000);
	poll_program(3);
	check(!streams[1].holders && !streams[1].ring.header, "a client that goes");
	test_tcp_input();
	unlink(file);
	rmdir(sub);
	rmdir(full);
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
	test_input();
	test_header();
	test_other_process(0);
	test_other_process(1);
	close(connect_client());
	test_tcp();
	control_stop();
	check(descriptors() == before, "all closed at the end");
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
