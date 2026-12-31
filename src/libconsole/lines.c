/* The lines that come from a control socket (lines.h) */

#include <string.h>
#include <errno.h>
#include <unistd.h>
#include "socket.h"
#include "lines.h"

#define READ_MIN	65536		/* room for one recv() */

void lines_init(lines_t *lines, int sock, size_t max)
{
	memset(lines, 0, sizeof(*lines));
	lines->sock = sock;
	lines->passed_fd = -1;
	lines->max = max;
}

void lines_free(lines_t *lines)
{
	if (lines->passed_fd >= 0)
		close(lines->passed_fd);
	lines->passed_fd = -1;
	lines->used = 0;
	buffer_free(&lines->in);
}

/* Read what the socket gives behind the part of a line that is here. 0, or -1 with errno */
static int read_more(lines_t *lines)
{
	int fd = -1;
	ssize_t n;

	buffer_drop(&lines->in, lines->used);
	lines->used = 0;
	if (lines->max && lines->in.len > lines->max) {
		errno = EMSGSIZE;
		return -1;
	}
	if (lines->in.len == lines->in.size && buffer_reserve(&lines->in, lines->in.len ? 1 : READ_MIN) < 0) {
		errno = ENOMEM;
		return -1;
	}
	do {
		n = socket_receive(lines->sock, lines->in.data + lines->in.len, lines->in.size - lines->in.len, &fd);
	} while (n < 0 && errno == EINTR);
	if (n == 0)
		errno = ECONNRESET;
	if (n <= 0)
		return -1;
	if (fd >= 0 && lines->passed_fd >= 0)
		close(lines->passed_fd);
	if (fd >= 0)
		lines->passed_fd = fd;
	lines->in.len += (size_t)n;
	return 0;
}

char *lines_next(lines_t *lines)
{
	size_t searched = 0, here;	/* bytes of the line */
	char *line, *end;

	while (1) {
		here = lines->in.len - lines->used;
		line = here ? lines->in.data + lines->used : NULL;
		end = (here > searched) ? memchr(line + searched, '\n', here - searched) : NULL;
		if (end)
			break;
		searched = here;
		if (read_more(lines) < 0)
			return NULL;
	}
	*end = '\0';
	lines->used += (size_t)(end - line) + 1;
	return line;
}

size_t lines_rest(lines_t *lines, void *data, size_t len)
{
	size_t have = lines->in.len - lines->used;

	if (have > len)
		have = len;
	if (have)
		memcpy(data, lines->in.data + lines->used, have);
	lines->used += have;
	return have;
}
