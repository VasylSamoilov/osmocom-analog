#ifndef _AMPS_CONTROL_FIFO_H
#define _AMPS_CONTROL_FIFO_H

#include <sys/stat.h>
#include "../libcontrol/private.h"

/* the default place of the control FIFO (--control-fifo): its name in the directory of the control
 * sockets, and the path as the help names it */
#define AMPS_CONTROL_FIFO_NAME		"amps_control"
#define AMPS_CONTROL_FIFO_DEFAULT	CONTROL_PRIVATE_DIR "/" AMPS_CONTROL_FIFO_NAME

/* open the control FIFO at path for reading (non-blocking), made with this mode; one another live
 * process reads is left alone. Returns the fd, -EBUSY (in use), or another negative errno. *st: what
 * this process created. */
int control_fifo_open(const char *path, mode_t mode, struct stat *st);

/* close it; the path is removed only if it is still the FIFO we created */
void control_fifo_close(int fd, const char *path, const struct stat *st);

#endif
