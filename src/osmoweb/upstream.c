/* The programs: one connection to a control socket for each program a browser talks to */

#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "../libcontrol/json.h"
#include "web.h"

static int next_stream = 1;

void web_upstream_init(web_upstream_t *up)
{
	memset(up, 0, sizeof(*up));
	up->fd = -1;
	up->passed_fd = -1;
}

/* 1 if a name can be the file of a socket: letters, digits, '.', '-', '_', no leading '.' */
static int name_ok(const char *name)
{
	const char *p;

	if (!name[0] || name[0] == '.' || strlen(name) >= sizeof(((web_upstream_t *)0)->name))
		return 0;
	for (p = name; *p; p++) {
		if (!isalnum((unsigned char)*p) && *p != '.' && *p != '-' && *p != '_')
			return 0;
	}
	return 1;
}

/* A connection to the socket of this name, or -errno */
static int connect_program(const char *name)
{
	struct sockaddr_un addr = { .sun_family = AF_UNIX };
	int fd, n;

	n = snprintf(addr.sun_path, sizeof(addr.sun_path), "%s/%s.sock", web_config.dir, name);
	if (n < 0 || (size_t)n >= sizeof(addr.sun_path))
		return -ENAMETOOLONG;
	fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
	if (fd < 0)
		return -errno;
	if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
		n = -errno;
		close(fd);
		return n;
	}
	fcntl(fd, F_SETFL, O_NONBLOCK);
	return fd;
}

int web_upstream_alive(const char *name)
{
	int fd = name_ok(name) ? connect_program(name) : -1;

	if (fd < 0)
		return 0;
	close(fd);
	return 1;
}

/* An event of the bridge about a program: {"event":<event>,"program":<name>,...} */
static void tell(web_client_t *client, const char *event, const char *name, const char *key, const char *text)
{
	json_out_t out = { 0 };

	json_open(&out, NULL, '{');
	json_string(&out, "event", event);
	json_string(&out, "program", name);
	if (key)
		json_string(&out, key, text);
	json_close(&out, '}');
	if (!out.nomem)
		web_client_text(client, WEB_NAME, out.text, out.len);
	json_free(&out);
}

static void stream_close(web_stream_t *stream)
{
	stream_reader_close(&stream->reader);
	stream_writer_close(&stream->writer);
	stream->id = 0;
}

void web_upstream_close(web_client_t *client, web_upstream_t *up, const char *reason)
{
	int i;

	for (i = 0; i < WEB_STREAM_MAX; i++) {
		if (up->streams[i].id)
			stream_close(&up->streams[i]);
	}
	if (up->passed_fd >= 0)
		close(up->passed_fd);
	close(up->fd);
	web_buffer_free(&up->in);
	web_buffer_free(&up->out);
	if (reason)
		tell(client, "disconnected", up->name, "reason", reason);
	web_upstream_init(up);
}

/* The connection of a browser to a program, made if it is not there. NULL: told to the browser */
static web_upstream_t *upstream_get(web_client_t *client, const char *name)
{
	web_upstream_t *up = NULL;
	int i, fd;

	for (i = 0; i < WEB_UPSTREAM_MAX; i++) {
		if (client->up[i].fd >= 0 && !strcmp(client->up[i].name, name))
			return &client->up[i];
		if (client->up[i].fd < 0 && !up)
			up = &client->up[i];
	}
	fd = up ? connect_program(name) : -EMFILE;
	if (fd < 0) {
		tell(client, "disconnected", name, "reason", strerror(-fd));
		return NULL;
	}
	up->fd = fd;
	snprintf(up->name, sizeof(up->name), "%s", name);
	return up;
}

/* A request for a stream is remembered until its answer, one to end a stream ends it here too */
static void note_stream_request(web_upstream_t *up, const char *json, size_t len)
{
	json_node_t nodes[64];
	const char *op, *addr;
	const json_node_t *id;
	web_pending_t *pending;
	char *copy;
	int i;

	copy = malloc(len + 1);
	if (!copy)
		return;
	memcpy(copy, json, len);
	copy[len] = '\0';
	if (json_parse(nodes, 64, copy) == 0 && nodes[0].type == JSON_OBJECT) {
		op = json_get_string(&nodes[0], "op");
		addr = json_get_string(&nodes[0], "addr");
		id = json_get(&nodes[0], "id");
		if (op && addr && !strcmp(op, "stream") && up->pending_count < WEB_PENDING_MAX) {
			pending = &up->pending[up->pending_count++];
			snprintf(pending->id, sizeof(pending->id), "%s", (id && id->text) ? id->text : "");
			snprintf(pending->addr, sizeof(pending->addr), "%s", addr);
		}
		for (i = 0; op && addr && !strcmp(op, "unstream") && i < WEB_STREAM_MAX; i++) {
			if (up->streams[i].id && !strcmp(up->streams[i].addr, addr))
				stream_close(&up->streams[i]);
		}
	}
	free(copy);
}

void web_upstream_request(web_client_t *client, const char *name, char *json, size_t len)
{
	web_upstream_t *up;

	while (len && (json[len - 1] == '\n' || json[len - 1] == '\r' || json[len - 1] == ' '))
		len--;
	if (!name_ok(name) || !len || memchr(json, '\n', len) || memchr(json, '\r', len)) {
		tell(client, "refused", name, "reason", "a message is <program> and one line of JSON");
		return;
	}
	up = upstream_get(client, name);
	if (!up)
		return;
	if (len >= 8 && memmem(json, len, "stream", 6))
		note_stream_request(up, json, len);
	if (up->out.len + len + 1 > WEB_OUT_MAX || web_buffer_add(&up->out, json, len) < 0
	 || web_buffer_add(&up->out, "\n", 1) < 0)
		web_upstream_close(client, up, "the program does not read");
}

/* Map the memory of a stream by the direction in the answer. 0 or a negative error */
static int stream_map(web_stream_t *stream, const json_node_t *answer, int fd, int *channels, int *rate)
{
	const json_node_t *format = json_get(answer, "stream");
	const char *direction = json_get_string(format, "direction");
	int rc;

	if (direction && !strcmp(direction, "to_program")) {
		rc = stream_writer_attach(&stream->writer, fd, rate);
		*channels = stream->writer.channels;
		return rc;
	}
	rc = stream_reader_open(&stream->reader, fd);
	*channels = stream->reader.channels;
	*rate = stream->reader.rate;
	return rc;
}

/* The answer to a stream request has come with a descriptor: the stream is read or written from now on */
static void stream_open(web_client_t *client, web_upstream_t *up, const char *line, size_t len, int fd)
{
	json_node_t nodes[64];
	const json_node_t *id;
	web_stream_t *stream = NULL;
	json_out_t out = { 0 };
	char *copy;
	const json_node_t *answer = NULL;
	int i, which = 0, channels = 0, rate = 0;

	copy = malloc(len + 1);
	if (copy) {
		memcpy(copy, line, len);
		copy[len] = '\0';
	}
	if (copy && json_parse(nodes, 64, copy) == 0)
		answer = &nodes[0];
	id = json_get(answer, "id");
	for (i = 0; id && id->text && i < up->pending_count; i++) {
		if (!strcmp(up->pending[i].id, id->text))
			which = i;
	}
	for (i = 0; i < WEB_STREAM_MAX && !stream; i++) {
		if (!up->streams[i].id)
			stream = &up->streams[i];
	}
	if (up->pending_count && stream && stream_map(stream, answer, fd, &channels, &rate) == 0) {
		stream->id = next_stream++;
		snprintf(stream->addr, sizeof(stream->addr), "%s", up->pending[which].addr);
		json_open(&out, NULL, '{');
		json_string(&out, "event", "stream");
		json_string(&out, "program", up->name);
		json_string(&out, "addr", stream->addr);
		json_integer(&out, "stream", stream->id);
		json_integer(&out, "channels", channels);
		json_integer(&out, "rate", rate);
		if (stream->writer.header)
			json_string(&out, "direction", "to_program");
		json_close(&out, '}');
		if (!out.nomem)
			web_client_text(client, WEB_NAME, out.text, out.len);
		json_free(&out);
	}
	if (up->pending_count) {
		memmove(&up->pending[which], &up->pending[which + 1], (size_t)(up->pending_count - which - 1) * sizeof(up->pending[0]));
		up->pending_count--;
	}
	close(fd);
	free(copy);
}

/* The lines that are complete in the input go to the browser as they are */
static void lines(web_client_t *client, web_upstream_t *up)
{
	size_t start = 0, len;
	char *end;

	while ((end = memchr(up->in.data + start, '\n', up->in.len - start))) {
		len = (size_t)(end - (up->in.data + start));
		if (up->passed_fd >= 0 && up->passed_at == start) {
			stream_open(client, up, up->in.data + start, len, up->passed_fd);
			up->passed_fd = -1;
		}
		web_client_text(client, up->name, up->in.data + start, len);
		start += len + 1;
	}
	if (up->passed_fd >= 0)
		up->passed_at -= start;
	web_buffer_drop(&up->in, start);
}

void web_upstream_readable(web_client_t *client, web_upstream_t *up)
{
	char data[16384];
	union {
		struct cmsghdr	header;
		char		space[CMSG_SPACE(sizeof(int))];
	} control;
	struct iovec iov = { .iov_base = data, .iov_len = sizeof(data) };
	struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1, .msg_control = &control, .msg_controllen = sizeof(control) };
	struct cmsghdr *c;
	ssize_t n;

	n = recvmsg(up->fd, &m, MSG_CMSG_CLOEXEC);
	if (n < 0 && (errno == EAGAIN || errno == EINTR))
		return;
	if (n <= 0) {
		web_upstream_close(client, up, (n == 0) ? "the program has closed the connection" : strerror(errno));
		return;
	}
	c = CMSG_FIRSTHDR(&m);
	if (c && c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) {
		if (up->passed_fd >= 0)
			close(up->passed_fd);
		memcpy(&up->passed_fd, CMSG_DATA(c), sizeof(int));
		up->passed_at = up->in.len;
	}
	if (up->in.len + (size_t)n > WEB_OUT_MAX || web_buffer_add(&up->in, data, (size_t)n) < 0) {
		web_upstream_close(client, up, "a line of the program is too long");
		return;
	}
	lines(client, up);
}

void web_upstream_writable(web_client_t *client, web_upstream_t *up)
{
	ssize_t n;

	if (!up->out.len)
		return;
	n = send(up->fd, up->out.data, up->out.len, MSG_NOSIGNAL);
	if (n < 0 && (errno == EAGAIN || errno == EINTR))
		return;
	if (n < 0) {
		web_upstream_close(client, up, strerror(errno));
		return;
	}
	web_buffer_drop(&up->out, (size_t)n);
}

/* Frames of one stream as binary messages: stream number, channels, then the values. A stream
 * of up to WEB_STREAM_WHOLE values a second is sent whole; of a faster one only the first frames
 * of each interval are sent, as a picture of it. */
static void stream_send(web_client_t *client, web_stream_t *stream)
{
	static float frames[WEB_STREAM_FLOATS];
	uint32_t head[2];
	size_t channels = (size_t)stream->reader.channels;
	size_t max = WEB_STREAM_FLOATS / channels, n;
	int whole = (double)stream->reader.rate * (double)channels <= WEB_STREAM_WHOLE, sent = 0;

	if (!max)
		return;
	head[0] = (uint32_t)stream->id;
	head[1] = (uint32_t)channels;
	while ((n = stream_read(&stream->reader, frames, max)) > 0) {
		if (whole || !sent)
			web_client_binary(client, head, sizeof(head), frames, n * channels * sizeof(float));
		sent = 1;
		if (n < max)
			break;
	}
}

int web_upstream_frames(web_client_t *client, const uint8_t *data, size_t len)
{
	static float frames[WEB_MESSAGE_MAX / sizeof(float)];
	web_stream_t *stream = NULL;
	uint32_t head[2];
	int i, k;

	if (len < sizeof(head) || len - sizeof(head) > sizeof(frames))
		return -EPROTO;
	memcpy(head, data, sizeof(head));
	len -= sizeof(head);
	for (i = 0; i < WEB_UPSTREAM_MAX && head[0]; i++) {
		for (k = 0; client->up[i].fd >= 0 && k < WEB_STREAM_MAX; k++) {
			if ((uint32_t)client->up[i].streams[k].id == head[0])
				stream = &client->up[i].streams[k];
		}
	}
	/* the stream may have ended while the message was on its way */
	if (!stream)
		return 0;
	if (!stream->writer.header || head[1] != (uint32_t)stream->writer.channels || len % (head[1] * sizeof(float)))
		return -EPROTO;
	memcpy(frames, data + sizeof(head), len);
	stream_write(&stream->writer, frames, len / (head[1] * sizeof(float)));
	return 0;
}

void web_upstream_streams(web_client_t *client)
{
	int i, k;

	for (i = 0; i < WEB_UPSTREAM_MAX; i++) {
		for (k = 0; client->up[i].fd >= 0 && k < WEB_STREAM_MAX; k++) {
			if (client->up[i].streams[k].reader.header)
				stream_send(client, &client->up[i].streams[k]);
		}
	}
}
