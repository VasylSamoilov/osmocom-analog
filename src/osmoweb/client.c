/* The browsers: HTTP requests for the page files, then the WebSocket */

#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include "ws.h"
#include "web.h"

web_client_t web_clients[WEB_CLIENT_MAX];

void web_clients_init(void)
{
	int i;

	for (i = 0; i < WEB_CLIENT_MAX; i++)
		web_clients[i].fd = -1;
}

void web_client_close(web_client_t *client)
{
	int i;

	for (i = 0; i < WEB_UPSTREAM_MAX; i++) {
		if (client->up[i].fd >= 0)
			web_upstream_close(client, &client->up[i], NULL);
	}
	if (client->tls)
		tls_close(client->tls, !client->failed);
	client->tls = NULL;
	close(client->fd);
	web_buffer_free(&client->in);
	web_buffer_free(&client->out);
	client->fd = -1;
}

static void set_socket(int fd)
{
	const int on = 1, idle = WEB_GONE_MS / 2000, interval = 5, probes = 3;	/* seconds, seconds, count */
	const unsigned int unanswered = WEB_GONE_MS;

	/* a small message is sent at once and does not wait for the answer to the one before */
	setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
	/* a browser that is gone without a word gives its place and its microphone back */
	setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
	setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
	setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval));
	setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &probes, sizeof(probes));
	setsockopt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &unanswered, sizeof(unanswered));
}

void web_client_accept(int listen_fd, long long now)
{
	web_client_t *client = NULL;
	int fd, i;

	fd = accept4(listen_fd, NULL, NULL, SOCK_NONBLOCK | SOCK_CLOEXEC);
	if (fd < 0)
		return;
	for (i = 0; i < WEB_CLIENT_MAX && !client; i++) {
		if (web_clients[i].fd < 0)
			client = &web_clients[i];
	}
	if (!client) {
		close(fd);
		return;
	}
	set_socket(fd);
	memset(client, 0, sizeof(*client));
	client->fd = -1;
	if (web_config.tls) {
		client->tls = tls_open(fd);
		if (!client->tls) {
			close(fd);
			return;
		}
	}
	client->fd = fd;
	client->since = now;
	for (i = 0; i < WEB_UPSTREAM_MAX; i++)
		web_upstream_init(&client->up[i]);
}

short web_client_events(const web_client_t *client)
{
	short handshake = client->tls ? tls_handshake_events(client->tls) : 0;

	return handshake ? handshake : (short)(POLLIN | (client->out.len ? POLLOUT : 0));
}

void web_client_check_time(web_client_t *client, long long now)
{
	long long waited = now - client->since;

	if (client->websocket || client->finish)
		return;
	if (waited >= WEB_REQUEST_MS || (waited >= WEB_HANDSHAKE_MS && client->tls && tls_handshake_events(client->tls)))
		client->failed = 1;
}

/* Bytes from the browser, 0: it has closed, or a negative error */
static ssize_t client_recv(web_client_t *client, void *data, size_t len)
{
	ssize_t n;

	if (client->tls)
		return tls_read(client->tls, data, len);
	n = recv(client->fd, data, len, 0);
	return n < 0 ? -errno : n;
}

/* The start of the output to the browser. The bytes taken, or a negative error */
static ssize_t client_send(web_client_t *client)
{
	ssize_t n;

	if (client->tls)
		return tls_write(client->tls, client->out.data, client->out.len);
	n = send(client->fd, client->out.data, client->out.len, MSG_NOSIGNAL);
	return n < 0 ? -errno : n;
}

/* Bytes for a browser; one that leaves too much unread is closed */
static void client_out(web_client_t *client, const void *data, size_t len)
{
	if (client->failed)
		return;
	if (client->out.len + len > WEB_OUT_MAX || web_buffer_add(&client->out, data, len) < 0)
		client->failed = 1;
}

static void one_text(web_client_t *client, const char *name, const char *json, size_t len)
{
	uint8_t header[WS_HEADER_MAX];
	size_t nlen = strlen(name);

	if (client->fd < 0 || !client->websocket || client->finish)
		return;
	client_out(client, header, ws_write_header(header, WS_TEXT, nlen + 1 + len));
	client_out(client, name, nlen);
	client_out(client, " ", 1);
	client_out(client, json, len);
}

void web_client_text(web_client_t *client, const char *name, const char *json, size_t len)
{
	int i;

	while (len && (json[len - 1] == '\n' || json[len - 1] == '\r'))
		len--;
	if (client) {
		one_text(client, name, json, len);
		return;
	}
	for (i = 0; i < WEB_CLIENT_MAX; i++)
		one_text(&web_clients[i], name, json, len);
}

void web_client_binary(web_client_t *client, const void *head, size_t head_len, const void *data, size_t len)
{
	uint8_t header[WS_HEADER_MAX];

	if (!client->websocket || client->finish)
		return;
	client_out(client, header, ws_write_header(header, WS_BINARY, head_len + len));
	client_out(client, head, head_len);
	client_out(client, data, len);
}

/* An answer without a page file, then the connection ends */
static void respond(web_client_t *client, const char *status, const char *headers, const char *text)
{
	char head[1024];
	int n;

	n = snprintf(head, sizeof(head), "HTTP/1.1 %s\r\nContent-Type: text/plain; charset=utf-8\r\n"
		"Content-Length: %zu\r\nCache-Control: no-store\r\nConnection: close\r\n%s\r\n",
		status, strlen(text), headers);
	client_out(client, head, (size_t)n);
	client_out(client, text, strlen(text));
	client->finish = 1;
}

/* A page file from the directory of the pages */
static void respond_file(web_client_t *client, const http_request_t *req, const char *name)
{
	char path[600], head[1024], *data;
	struct stat st;
	ssize_t got;
	int fd, n;

	snprintf(path, sizeof(path), "%s/%s", web_config.web_root, name);
	fd = open(path, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
	if (fd < 0 || fstat(fd, &st) < 0 || !S_ISREG(st.st_mode) || st.st_size > WEB_FILE_MAX) {
		if (fd >= 0)
			close(fd);
		respond(client, "404 Not Found", "", "No such page.\n");
		return;
	}
	data = malloc((size_t)st.st_size + 1);
	got = data ? read(fd, data, (size_t)st.st_size) : -1;
	close(fd);
	if (got != st.st_size) {
		free(data);
		respond(client, "500 Internal Server Error", "", "The page cannot be read.\n");
		return;
	}
	n = snprintf(head, sizeof(head), "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
		"Cache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nReferrer-Policy: no-referrer\r\n"
		"Content-Security-Policy: default-src 'self'; connect-src 'self' ws://%s wss://%s\r\n"
		"Connection: close\r\n\r\n",
		http_content_type(name), (size_t)got, req->host, req->host);
	client_out(client, head, (size_t)n);
	client_out(client, data, (size_t)got);
	free(data);
	client->finish = 1;
}

/* The answer that makes the connection a WebSocket */
static void respond_upgrade(web_client_t *client, const http_request_t *req)
{
	char accept[WS_ACCEPT_BYTES], head[512];
	int n;

	if (req->ws_version != 13 || !req->ws_key[0]) {
		respond(client, "426 Upgrade Required", "Sec-WebSocket-Version: 13\r\n", "WebSocket version 13 only.\n");
		return;
	}
	if (!http_origin_ok(req, web_config.tls)) {
		respond(client, "403 Forbidden", "", "The page comes from another address.\n");
		return;
	}
	ws_accept_key(req->ws_key, accept);
	n = snprintf(head, sizeof(head), "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
		"Connection: Upgrade\r\nSec-WebSocket-Accept: %s\r\n\r\n", accept);
	client_out(client, head, (size_t)n);
	client->websocket = 1;
	web_bridge_hello(client);
}

/* One request of a browser that has no WebSocket yet */
static void http_request(web_client_t *client, const http_request_t *req)
{
	char headers[600];
	const char *name;
	enum http_token_place place;

	if (strcmp(req->method, "GET")) {
		respond(client, "405 Method Not Allowed", "Allow: GET\r\n", "GET only.\n");
		return;
	}
	if (strchr(req->host, '\r') || strchr(req->host, '\n') || strchr(req->host, ' ') || strchr(req->host, '\'')) {
		respond(client, "400 Bad Request", "", "Bad Host.\n");
		return;
	}
	place = http_token_place(req, web_config.token);
	if (place == HTTP_TOKEN_NONE) {
		respond(client, "401 Unauthorized", "WWW-Authenticate: Bearer\r\n",
			"The token is missing or wrong. Open the address that osmo-web has printed at its start.\n");
		return;
	}
	name = http_file_name(req->path);
	if (!strcmp(req->path, "/ws") && req->upgrade) {
		respond_upgrade(client, req);
		return;
	}
	if (!name) {
		respond(client, "404 Not Found", "", "No such page.\n");
		return;
	}
	if (place == HTTP_TOKEN_QUERY) {
		snprintf(headers, sizeof(headers), "Location: %s\r\nSet-Cookie: %s=%s; Path=/; HttpOnly; SameSite=Strict%s\r\n",
			req->path, web_config.tls ? HTTP_COOKIE_TLS : HTTP_COOKIE, web_config.token, web_config.tls ? "; Secure" : "");
		respond(client, "303 See Other", headers, "");
		return;
	}
	respond_file(client, req, name);
}

/* A close frame with a status, then the connection ends */
static void ws_close(web_client_t *client, int status)
{
	uint8_t frame[4];

	frame[0] = 0x80 | WS_CLOSE;
	frame[1] = 2;
	frame[2] = (uint8_t)(status >> 8);
	frame[3] = (uint8_t)status;
	client_out(client, frame, sizeof(frame));
	client->finish = 1;
}

/* A text message of a browser: "<name> <json>" */
static void ws_message(web_client_t *client, char *text, size_t len)
{
	char *json = memchr(text, ' ', len);
	size_t jlen;

	if (!json || json == text || memchr(text, '\0', len)) {
		ws_close(client, WS_STATUS_PROTOCOL);
		return;
	}
	*json++ = '\0';
	jlen = len - (size_t)(json - text);
	if (!strcmp(text, WEB_NAME))
		web_bridge_request(client, json);
	else
		web_upstream_request(client, text, json, jlen);
}

/* One frame of a browser; the payload has room for an end behind it */
static void ws_frame(web_client_t *client, ws_frame_t *frame)
{
	uint8_t header[WS_HEADER_MAX], after;

	switch (frame->opcode) {
	case WS_TEXT:
		if (!frame->fin) {
			ws_close(client, WS_STATUS_TOO_BIG);
			break;
		}
		after = frame->payload[frame->len];
		frame->payload[frame->len] = '\0';
		ws_message(client, (char *)frame->payload, frame->len);
		frame->payload[frame->len] = after;
		break;
	case WS_BINARY:
		if (!frame->fin)
			ws_close(client, WS_STATUS_TOO_BIG);
		else if (web_upstream_frames(client, frame->payload, frame->len) < 0)
			ws_close(client, WS_STATUS_PROTOCOL);
		break;
	case WS_PING:
		client_out(client, header, ws_write_header(header, WS_PONG, frame->len));
		client_out(client, frame->payload, frame->len);
		break;
	case WS_PONG:
		break;
	case WS_CLOSE:
		ws_close(client, WS_STATUS_NORMAL);
		break;
	default:
		ws_close(client, WS_STATUS_PROTOCOL);
	}
}

/* The frames that are complete in the input */
static void ws_input(web_client_t *client)
{
	ws_frame_t frame;
	long used;

	while (!client->finish && !client->failed) {
		used = ws_read_frame((uint8_t *)client->in.data, client->in.len, WEB_MESSAGE_MAX + 128, &frame);
		if (used == 0)
			break;
		if (used < 0) {
			ws_close(client, (used == -EMSGSIZE) ? WS_STATUS_TOO_BIG : WS_STATUS_PROTOCOL);
			break;
		}
		ws_frame(client, &frame);
		web_buffer_drop(&client->in, (size_t)used);
	}
}

/* The request head that is complete in the input */
static void http_input(web_client_t *client)
{
	http_request_t req;
	long used;

	used = http_parse(client->in.data, client->in.len, &req);
	if (used == 0)
		return;
	if (used < 0) {
		respond(client, (used == -E2BIG) ? "431 Request Header Fields Too Large" : "400 Bad Request", "", "No request.\n");
		return;
	}
	http_request(client, &req);
	web_buffer_drop(&client->in, (size_t)used);
}

/* Bytes that a browser has sent, as requests or frames */
static void client_input(web_client_t *client, const char *data, size_t len)
{
	/* one byte more than the data, for the end of a text in place */
	if (web_buffer_add(&client->in, data, len) < 0 || web_buffer_add(&client->in, "", 1) < 0) {
		client->failed = 1;
		return;
	}
	client->in.len--;
	if (client->websocket)
		ws_input(client);
	else
		http_input(client);
	if (client->websocket && !client->finish && !client->failed && client->in.len)
		ws_input(client);
}

/* A client that speaks HTTP where HTTPS is served gets one answer that is not encrypted */
static void refuse_http(web_client_t *client)
{
	char data[16384];

	tls_close(client->tls, 0);
	client->tls = NULL;
	if (recv(client->fd, data, sizeof(data), 0) > 0)
		respond(client, "400 Bad Request", "", "This port speaks HTTPS only: open the address with https:// in front.\n");
	else
		client->failed = 1;
}

void web_client_readable(web_client_t *client)
{
	char data[16384];
	ssize_t n;

	do {
		n = client_recv(client, data, sizeof(data));
		if (n > 0 && !client->finish)
			client_input(client, data, (size_t)n);
		else if (n == -EPROTONOSUPPORT)
			refuse_http(client);
		else if (n <= 0 && n != -EAGAIN && n != -EINTR)
			client->failed = 1;
	} while (!client->failed && client->tls && tls_pending(client->tls));
}

void web_client_writable(web_client_t *client)
{
	ssize_t n;

	if (!client->out.len && web_client_events(client) != POLLOUT)
		return;
	n = client_send(client);
	if (n == -EAGAIN || n == -EINTR)
		return;
	if (n < 0) {
		client->failed = 1;
		return;
	}
	web_buffer_drop(&client->out, (size_t)n);
}
