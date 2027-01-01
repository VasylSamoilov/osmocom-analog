/* A stream of another program, asked for over its control socket (docs/CONTROL.md, Streams). Nothing here waits. */

#ifndef _SOURCE_H
#define _SOURCE_H

#include "../libconsole/lines.h"
#include "../libcontrol/stream.h"

enum source_state { SOURCE_ASKED, SOURCE_RUNS, SOURCE_ENDED };

typedef struct source {
	enum source_state state;
	lines_t		lines;
	double		since;		/* asked for (s) */
	int		to_program;
	stream_reader_t	reader;
	stream_writer_t	writer;		/* to_program */
	int		rate, channels;		/* SOURCE_RUNS */
	char		why[160];	/* SOURCE_ENDED */
} source_t;

/* program: the name of its socket or its path; stream: <component>.<stream>, one that the program gives
 * or, with to_program, one that it takes. 0 or -errno with the reason in why */
int source_open(source_t *source, const char *program, const char *stream, int to_program, double now);
void source_close(source_t *source);
/* Look for the answer, and whether the stream has ended */
void source_poll(source_t *source, double now);

#endif /* _SOURCE_H */
