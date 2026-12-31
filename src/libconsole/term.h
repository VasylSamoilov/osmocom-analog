/* The terminal of the program: its modes, its size, and the signals that concern it */

#ifndef _LIBCONSOLE_TERM_H
#define _LIBCONSOLE_TERM_H

#include <poll.h>
#include "buffer.h"

/* What has happened, see term_events() */
#define TERM_RESIZED	0x01
#define TERM_STOP	0x02		/* asked to stop until it is continued: term_suspend() */
#define TERM_CONTINUED	0x04		/* it was stopped: term_resume() */
#define TERM_END	0x08		/* asked to end */

/* Take over the terminal of standard input and output: single keys, the alternate screen. It is given back by
 * term_close(), and also when the program is ended by an error (SIGSEGV, SIGABRT ...).
 * NULL, or in words why it cannot be done */
const char *term_open(void);
/* rest: what is left of the last frame, a terminal that is slow gets a moment for it */
void term_close(buffer_t *rest);

/* The size of the terminal, within limits; 24 rows of 80 columns when it is not known */
void term_size(int *rows, int *cols);

/* Write what the terminal takes now and drop it from the buffer. 0 all is written, 1 there is a rest, or -errno */
int term_write(buffer_t *out);
/* What can be written to when there was a rest */
int term_output_fd(void);

/* poll(); only while it waits the signals of the terminal come */
int term_poll(struct pollfd *fds, int count, int timeout_ms);
/* The TERM_ flags since the last call */
int term_events(void);

/* Give the terminal back and stop until the program is continued, then take it again. The screen has to be written
 * anew afterwards. group: all processes that the terminal has in front stop too, as with Ctrl-Z */
void term_suspend(int group);
/* Take the terminal again after a stop that could not be prepared */
void term_resume(void);

#endif /* _LIBCONSOLE_TERM_H */
