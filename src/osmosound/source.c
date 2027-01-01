/* A stream of another program (source.h)
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include "../libconsole/print.h"
#include "../libconsole/socket.h"
#include "../libcontrol/json.h"
#include "source.h"

#define ANSWER_TIME	5.0		/* s */
#define LINE_MAX_BYTES	(1 << 20)

int source_open(source_t *source, const char *program, const char *stream, double now)
{
	json_out_t out = { 0 };
	char dir[400];
	int sock, rc;

	memset(source, 0, sizeof(*source));
	if (socket_is_tcp(program)) {
		snprintf(source->why, sizeof(source->why), "only programs of this computer are played");
		return -ENOTSUP;
	}
	socket_dir(dir, sizeof(dir));
	sock = socket_connect(dir, program, SOCK_NONBLOCK);
	if (sock < 0) {
		snprintf(source->why, sizeof(source->why), "no connection to the program: %s", strerror(-sock));
		return sock;
	}
	json_open(&out, NULL, '{');
	json_string(&out, "op", "stream");
	json_string(&out, "addr", stream);
	json_close(&out, '}');
	json_newline(&out);
	rc = out.nomem ? -ENOMEM : socket_send(sock, out.text, out.len);
	json_free(&out);
	if (rc < 0) {
		snprintf(source->why, sizeof(source->why), "the program takes no request: %s", strerror(-rc));
		close(sock);
		return rc;
	}
	lines_init(&source->lines, sock, LINE_MAX_BYTES);
	source->since = now;
	return 0;
}

static void source_end(source_t *source, const char *why)
{
	source->state = SOURCE_ENDED;
	snprintf(source->why, sizeof(source->why), "%s", why);
}

void source_close(source_t *source)
{
	stream_reader_close(&source->reader);
	close(source->lines.sock);
	lines_free(&source->lines);
}

static void take_answer(source_t *source, const json_node_t *answer)
{
	const json_node_t *stream = json_get(answer, "stream");

	if (strcmp(text_of(answer, "ok"), "true")) {
		source_end(source, text_of(answer, "reason")[0] ? text_of(answer, "reason") : text_of(answer, "error"));
	} else if (!stream || is_to_program(stream) || text_of(stream, "unit")[0]) {
		/* sound has no unit, 1 is full scale */
		source_end(source, "this stream is no sound that can be played");
	} else if (source->lines.passed_fd < 0 || stream_reader_open(&source->reader, source->lines.passed_fd) < 0) {
		source_end(source, "the stream cannot be read");
	} else {
		close(source->lines.passed_fd);
		source->lines.passed_fd = -1;
		source->state = SOURCE_RUNS;
	}
}

static void take_line(source_t *source, char *text)
{
	const size_t count = json_count_nodes(text);
	json_node_t *nodes = calloc(count, sizeof(*nodes));

	if (nodes && json_parse(nodes, count, text) == 0) {
		if (!strcmp(text_of(nodes, "event"), "stream_ended") || !strcmp(text_of(nodes, "event"), "closing"))
			source_end(source, "the stream has ended");
		else if (source->state == SOURCE_ASKED && json_get(nodes, "ok"))
			take_answer(source, nodes);
	}
	free(nodes);
}

void source_poll(source_t *source, double now)
{
	char *text;

	while (source->state != SOURCE_ENDED && (text = lines_next(&source->lines)))
		take_line(source, text);
	if (source->state != SOURCE_ENDED && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
		source_end(source, "the program has ended");
	if (source->state == SOURCE_ASKED && now - source->since > ANSWER_TIME)
		source_end(source, "no answer of the program");
}
