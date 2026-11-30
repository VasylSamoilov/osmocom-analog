#ifndef _AMPS_CONTROL_FIFO_H
#define _AMPS_CONTROL_FIFO_H

#include <sys/stat.h>

/* the default path of the control FIFO (--control-fifo) */
#define AMPS_CONTROL_FIFO_DEFAULT	"/tmp/amps_control"

/* open the control FIFO at path for reading (non-blocking); one another live process reads is left
 * alone. Returns the fd, -EBUSY (in use), or another negative errno. *st: what we created. */
int control_fifo_open(const char *path, struct stat *st);

/* close it; the path is removed only if it is still the FIFO we created */
void control_fifo_close(int fd, const char *path, const struct stat *st);

#endif
