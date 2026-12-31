/* The command FIFO of a program */

#ifndef _CONTROL_FIFO_H
#define _CONTROL_FIFO_H

#include <sys/stat.h>

/* Make the FIFO at path with this mode and open it for reading (non-blocking). One that no process reads is
 * replaced. Returns the fd, -EBUSY when another process reads it, -EEXIST when path is no FIFO, or another
 * negative errno. *st: what was made, for control_fifo_close() */
int control_fifo_open(const char *path, mode_t mode, struct stat *st);

/* Close it; path is removed only if it is still the FIFO that was made */
void control_fifo_close(int fd, const char *path, const struct stat *st);

#endif /* _CONTROL_FIFO_H */
