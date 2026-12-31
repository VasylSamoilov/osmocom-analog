#ifndef _MSG_FIFO_H
#define _MSG_FIFO_H

/* The message FIFO of a transmitter: the command lines written to a named
 * pipe, or read from a file instead (--fifo-file, batch runs on IQ files). */

#include <sys/stat.h>
#include "../libcontrol/private.h"

#define MSG_FIFO_BUFFER	(66 * 1024)	/* a line: an ERMES message of 9000 characters (as <0xNN>
					 * codes too) or 65535 bits as hex, and its fields */

typedef struct msg_fifo {
	const char	*fifo_path;	/* named pipe made (NULL when a file is read) */
	char		own_path[512];	/* of a pipe at its default place */
	const char	*file;		/* file of command lines (NULL for the pipe) */
	struct stat	made;		/* the pipe that was made */
	int		fd;		/* -1: none, another program reads the pipe */
	int		eof;		/* the file is read to its end */
	char		buffer[MSG_FIFO_BUFFER];
	int		len;		/* bytes in the buffer */
	int		pos;		/* start of the next line */
	double		end_time;	/* batch: the time to end the run, 0 before */
} msg_fifo_t;

int msg_fifo_open(msg_fifo_t *fifo, const char *fifo_path, const char *name, const char *file);
void msg_fifo_close(msg_fifo_t *fifo);
void msg_fifo_read(msg_fifo_t *fifo);
char *msg_fifo_line(msg_fifo_t *fifo);
int msg_fifo_batch_end(msg_fifo_t *fifo, int idle, double tail);

#endif /* _MSG_FIFO_H */
