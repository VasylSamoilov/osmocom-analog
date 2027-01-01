/* Programs that go on running when the one that has started them ends */

#ifndef _LIBCONSOLE_KEEPER_H
#define _LIBCONSOLE_KEEPER_H

#include <sys/types.h>

#define KEEPER_LOG_BYTES	(256 << 10)	/* of a log, then a new one begins and the one before is kept */

/* A started program. Between both stands a process of its own session that writes the output of the program to
 * the log and tells how it has ended. */
typedef struct keeper {
	pid_t	pid;			/* of the program */
	pid_t	helper;			/* that process, a child of this one */
	int	fd;			/* readable when the program has ended, -1: that was read */
	int	code;			/* then: its exit status, or minus the signal that ended it */
	char	log[512];		/* <directory>/<program>-<pid>.log; taken away after an exit with status 0 */
} keeper_t;

/* Start the program at this path with these arguments (the first one is its name, the last one NULL). The log goes
 * into the directory, which is made with mode 0700 if it is missing. 0 or -errno. A path that cannot be executed
 * ends with the status 127 and the reason in the log. */
int keeper_start(keeper_t *keeper, const char *path, char *const *argv, const char *dir);
/* After poll() has found fd readable. 1: the program has ended, code is known */
int keeper_ended(keeper_t *keeper);
/* The last bytes of the log from the begin of a line on, to be freed by the caller; NULL: there is none */
char *keeper_tail(const keeper_t *keeper, size_t bytes);

#endif /* _LIBCONSOLE_KEEPER_H */
