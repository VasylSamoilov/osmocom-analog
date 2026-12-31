/* The samples of a stream: to standard output, or from a file to the program */

#ifndef _OSMOCTL_SAMPLES_H
#define _OSMOCTL_SAMPLES_H

#include "../libconsole/lines.h"
#include "../libcontrol/json.h"

#define TIMEOUT	5	/* for an answer, and for the program to take samples (s) */

/* Samples to standard output, all frames of so many seconds (0: until the end), or from the file of this name.
 * connection: the answer to the request for the stream has come on it. Returns the exit status */
int run_stream(lines_t *connection, const json_node_t *answer, const char *name, double seconds, int tcp);

#endif /* _OSMOCTL_SAMPLES_H */
