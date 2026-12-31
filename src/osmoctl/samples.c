/* The samples of a stream: to standard output, or from a file to the program (samples.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include "../libconsole/print.h"
#include "../libconsole/socket.h"
#include "../libcontrol/stream.h"
#include "samples.h"

static lines_t *in;			/* the connection */
static volatile sig_atomic_t stop;

static void on_signal(int sig)
{
	(void)sig;
	stop = 1;
}

/* The program has ended, or the component of the stream */
static int stream_ended(void)
{
	char text[4096];
	ssize_t n = recv(in->sock, text, sizeof(text), MSG_DONTWAIT);

	return n >= 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR);
}

static void print_format(const json_node_t *stream, int channels)
{
	fprintf(stderr, "%s frames per second, %d channel%s, float%s%s\n", text_of(stream, "rate"), channels, (channels == 1) ? "" : "s",
		text_of(stream, "unit")[0] ? ", " : "", text_of(stream, "unit"));
}

/* The exit status */
static int copy_result(unsigned long long all, unsigned long long lost, int failed, int early)
{
	fprintf(stderr, "%llu frames, %llu lost\n", all, lost);
	if (failed)
		fprintf(stderr, "Standard output cannot be written.\n");
	else if (early)
		fprintf(stderr, "The stream has ended before.\n");
	return (failed || early) ? 2 : 0;
}

/* Write the samples to standard output, all frames of so many seconds (0: until the end) */
static int copy_stream(const json_node_t *answer, double seconds)
{
	const struct timespec pause = { 0, 10000000 };
	const json_node_t *stream = json_get(answer, "stream");
	unsigned long long left, all = 0;
	stream_reader_t r;
	float *frames;
	size_t max, n;
	int rc, ended = 0, failed = 0;

	if (!stream || in->passed_fd < 0 || (rc = stream_reader_open(&r, in->passed_fd)) < 0) {
		fprintf(stderr, "The answer has no stream that can be read.\n");
		return 2;
	}
	close(in->passed_fd);
	in->passed_fd = -1;
	print_format(stream, r.channels);
	left = (seconds > 0.0) ? (unsigned long long)(seconds * r.rate + 0.5) : ~0ULL;
	max = 16384 / r.channels + 1;
	frames = malloc(max * r.channels * sizeof(*frames));
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	signal(SIGPIPE, SIG_IGN);
	while (frames && left && !stop && !failed) {
		n = stream_read(&r, frames, (left < max) ? left : max);
		if (n) {
			failed = (fwrite(frames, r.channels * sizeof(*frames), n, stdout) != n);
			all += n;
			left -= n;
		} else if (ended) {
			break;
		} else {
			/* what was written before the end is still read */
			ended = stream_ended();
			if (!ended) {
				fflush(stdout);
				nanosleep(&pause, NULL);
			}
		}
	}
	if (fflush(stdout) != 0)
		failed = 1;
	rc = copy_result(all, r.lost, failed || !frames, ended && left && seconds > 0.0);
	free(frames);
	stream_reader_close(&r);
	return rc;
}

/* The next bytes of the connection, those first that came with the answer. 0, -1: closed or stopped */
static int read_bytes(void *data, size_t len)
{
	char *to = data;
	size_t have = lines_rest(in, to, len);
	ssize_t n;

	for (len -= have, to += have; len; len -= n, to += n) {
		n = recv(in->sock, to, len, 0);
		if (n < 0 && !stop && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
			n = 0;
		else if (n <= 0)
			return -1;
	}
	return 0;
}

/* As copy_stream() over TCP, where the samples come in chunks on the connection */
static int copy_chunks(const json_node_t *answer, double seconds)
{
	const json_node_t *stream = json_get(answer, "stream");
	const int channels = stream ? atoi(text_of(stream, "channels")) : 0;
	unsigned long long left, n, all = 0, lost = 0;
	uint64_t next = 0;
	stream_chunk_t head;
	char *data = NULL, *p;
	size_t size = 0;
	int ended, failed = 0, begun = 0;

	if (channels < 1) {
		fprintf(stderr, "The answer has no stream that can be read.\n");
		return 2;
	}
	print_format(stream, channels);
	left = (seconds > 0.0) ? (unsigned long long)(seconds * atoi(text_of(stream, "rate")) + 0.5) : ~0ULL;
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	signal(SIGPIPE, SIG_IGN);
	while (left && !stop && !failed && read_bytes(&head, sizeof(head)) == 0) {
		if (head.bytes != (uint64_t)head.frames * channels * sizeof(float))
			break;
		if (head.bytes > size) {
			p = realloc(data, head.bytes);
			if (!p)
				break;
			data = p;
			size = head.bytes;
		}
		if (read_bytes(data, head.bytes) < 0)
			break;
		if (begun)
			lost += head.number - next;
		begun = 1;
		next = head.number + head.frames;
		n = (head.frames < left) ? head.frames : left;
		failed = (fwrite(data, channels * sizeof(float), n, stdout) != n || fflush(stdout) != 0);
		all += n;
		left -= n;
	}
	free(data);
	ended = (left && !stop && !failed);
	return copy_result(all, lost, failed, ended && seconds > 0.0);
}

#define SEND_FRAMES	2048		/* at once at most */
#define SEND_CHANNELS	7		/* of a stream at most: so many frames fit into a chunk */
#define SEND_STEP	0.01		/* s */
#define SEND_LATE	0.5		/* after a longer stop the pace starts anew (s) */
#define NANOSECONDS	1e9		/* of a second */
#define SEND_REST	0.05		/* the program looks at the memory this often at least (s) */

/* Where the samples go: to the memory, or over TCP */
typedef struct sink {
	stream_writer_t	w;		/* without a header: over TCP */
	uint64_t	number;		/* of the next frame */
	int		channels, rate;
} sink_t;

/* 0 or -errno */
static int put_frames(sink_t *sink, const float *frames, size_t n)
{
	char chunk[STREAM_CHUNK_MAX];

	if (sink->w.header) {
		stream_write(&sink->w, frames, n);
		return 0;
	}
	n = stream_chunk_make(chunk, sink->number, frames, n, sink->channels);
	return socket_send(in->sock, chunk, n);
}

/* 0 or -1: the answer has no stream to write to */
static int open_sink(sink_t *sink, const json_node_t *stream, int tcp)
{
	int rc = -1;

	memset(sink, 0, sizeof(*sink));
	if (tcp) {
		sink->channels = (int)strtol(text_of(stream, "channels"), NULL, 0);
		sink->rate = (int)strtol(text_of(stream, "rate"), NULL, 0);
	} else if (in->passed_fd >= 0) {
		rc = stream_writer_attach(&sink->w, in->passed_fd, &sink->rate);
		sink->channels = sink->w.channels;
		close(in->passed_fd);
		in->passed_fd = -1;
		if (rc < 0)
			return -1;
	}
	return (sink->rate > 0 && sink->channels > 0 && sink->channels <= SEND_CHANNELS) ? 0 : -1;
}

static double seconds_now(void)
{
	struct timespec time_now;

	clock_gettime(CLOCK_MONOTONIC, &time_now);
	return (double)time_now.tv_sec + (double)time_now.tv_nsec / NANOSECONDS;
}

/* The frames of the file at their pace. Returns the exit status */
static int send_frames(sink_t *sink, FILE *file)
{
	const struct timespec pause = { 0, (long)(SEND_STEP * NANOSECONDS) }, rest = { 0, (long)(SEND_REST * NANOSECONDS) };
	const size_t frame = sink->channels * sizeof(float);
	float *frames = malloc(SEND_FRAMES * frame);
	const long late = (long)(SEND_LATE * sink->rate);
	double begun = seconds_now();
	size_t n;
	long due;
	int ended = 0;

	while (frames && !feof(file) && !ferror(file) && !stop && !ended) {
		due = (long)((seconds_now() - begun) * sink->rate - (double)sink->number);
		if (due > late) {
			begun = seconds_now() - (double)sink->number / sink->rate;
			due = 0;
		}
		if (due > 0) {
			n = fread(frames, frame, (due < SEND_FRAMES) ? due : SEND_FRAMES, file);
			ended = n && put_frames(sink, frames, n) < 0;
			sink->number += n;
		}
		if (due <= SEND_FRAMES)
			nanosleep(&pause, NULL);
		ended |= stream_ended();
	}
	free(frames);
	nanosleep(&rest, NULL);
	fprintf(stderr, "%llu frames sent\n", (unsigned long long)sink->number);
	if (ferror(file))
		fprintf(stderr, "The file cannot be read.\n");
	else if (ended)
		fprintf(stderr, "The stream has ended before.\n");
	return (ferror(file) || ended || !frames) ? 2 : 0;
}

static int send_stream(const json_node_t *stream, const char *name, int tcp)
{
	const struct timeval timeout = { TIMEOUT, 0 };
	const int on = 1;
	FILE *file;
	sink_t sink;
	int rc;

	if (open_sink(&sink, stream, tcp) < 0) {
		fprintf(stderr, "The answer has no stream that can be written.\n");
		return 2;
	}
	file = fopen(name, "rb");
	if (!file) {
		fprintf(stderr, "%s: %s\n", name, strerror(errno));
		stream_writer_close(&sink.w);
		return 2;
	}
	print_format(stream, sink.channels);
	setsockopt(in->sock, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
	/* a chunk does not wait for the acknowledgement of the one before */
	if (tcp)
		setsockopt(in->sock, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	rc = send_frames(&sink, file);
	fclose(file);
	stream_writer_close(&sink.w);
	return rc;
}

/* End the connection and wait until the program has done so too: then another client can have the stream */
static void give_back(void)
{
	char text[4096];

	shutdown(in->sock, SHUT_WR);
	while (recv(in->sock, text, sizeof(text), 0) > 0)
		;
}

int run_stream(lines_t *connection, const json_node_t *answer, const char *name, double seconds, int tcp)
{
	const json_node_t *stream = json_get(answer, "stream");
	int rc = 2;

	in = connection;
	if (!stream || !is_to_program(stream)) {
		if (!name)
			return tcp ? copy_chunks(answer, seconds) : copy_stream(answer, seconds);
		fprintf(stderr, "This stream comes from the program, see the command stream.\n");
		return rc;
	}
	if (name)
		rc = send_stream(stream, name, tcp);
	else
		fprintf(stderr, "This stream goes to the program, see the command send.\n");
	give_back();
	return rc;
}
