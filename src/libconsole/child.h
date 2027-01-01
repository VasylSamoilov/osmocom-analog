/* The programs that a client starts: child processes with their output kept */

#ifndef _LIBCONSOLE_CHILD_H
#define _LIBCONSOLE_CHILD_H

#include <sys/types.h>
#include <time.h>

#define CHILD_MAX	16
#define CHILD_ARGS_MAX	96		/* arguments of a program */
#define CHILD_ARG_BYTES	4096		/* all arguments of a program together */
#define CHILD_RING	65536		/* bytes of output kept */
#define CHILD_STOP_SEC	3		/* from the request to stop to SIGKILL */

typedef struct child {
	int	id;			/* from 1, 0: the place is free */
	pid_t	pid;
	int	fd;			/* its standard output and error, -1 when both are closed */
	int	running;
	int	code;			/* exit status, or minus the signal that ended it */
	time_t	started, ended, stop_asked;
	char	program[32];
	char	args[CHILD_ARG_BYTES];	/* each argument with its end, one after the other */
	int	argc;
	char	output[CHILD_RING];
	size_t	output_len;
} child_t;

/* 1 if a program of this name may be started */
int child_program_known(const char *program);

/* The file of a program: in the directory of the programs, or, when it is not there, in the program's own
 * directory beside it, as the source tree has them. 0 or -ENOENT */
int child_program_path(char *path, size_t size, const char *dir, const char *program);

/* Start <dir>/<program> with these arguments, without a shell. Returns the child, or NULL with
 * the reason: -ENOENT (not in the list of programs), -ENFILE (CHILD_MAX are kept), -E2BIG (too
 * many or too long arguments), or the error of pipe() or fork(). A program that cannot be executed
 * ends with code 127 and says so in its output. */
child_t *child_start(const char *dir, const char *program, const char *const *args, int argc, int *error);

/* The child with this number, or NULL */
child_t *child_find(int id);
/* The child at this place of the table, or NULL if the place is free */
child_t *child_at(int index);

/* Ask a running child to end (SIGTERM); child_poll() sends SIGKILL after CHILD_STOP_SEC */
void child_stop(child_t *child);
/* Take an ended child off the table. 0, or -EBUSY while it runs */
int child_forget(child_t *child);

/* Read what a child has written, up to size bytes, and keep it. Returns the bytes, 0: nothing now */
size_t child_read(child_t *child, char *text, size_t size);
/* Look for children that have ended and for stops that take too long. Returns 1 if a state changed */
int child_poll(void);
/* End all children and wait for them, at most CHILD_STOP_SEC, then SIGKILL */
void child_stop_all(void);

#endif /* _LIBCONSOLE_CHILD_H */
