/* The lines that come from a control socket */

#ifndef _LIBCONSOLE_LINES_H
#define _LIBCONSOLE_LINES_H

#include "buffer.h"

typedef struct lines {
	int		sock;
	int		passed_fd;	/* the descriptor that came last, -1: none; who uses it sets it to -1 */
	size_t		max;		/* bytes of a line, 0: any */
	buffer_t	in;
	size_t		used;		/* bytes of in that were given out already */
} lines_t;

void lines_init(lines_t *lines, int sock, size_t max);
/* Free the memory and close a descriptor that nobody has taken; the socket stays open */
void lines_free(lines_t *lines);

/* The next line without its end, valid until the next call. It waits for the line as the socket does.
 * NULL with errno: EAGAIN no line now, or none in the time of the socket; ECONNRESET the connection is closed;
 * EMSGSIZE the line is longer than max; ENOMEM; or the error of the socket */
char *lines_next(lines_t *lines);

/* The bytes behind the line given out last that are here already, at most len of them, for data that follows an
 * answer. Their number */
size_t lines_rest(lines_t *lines, void *data, size_t len);

#endif /* _LIBCONSOLE_LINES_H */
