/* AMPS control FIFO: one per running amps, never taken from another one
 *
 * Every amps used to remove the FIFO path at start and at exit: a second amps (a replay of an IQ
 * file next to a live run) took the path from the first, whose FIFO could no longer be reached.
 * Now a FIFO that another process has open for reading is left alone, a leftover (no reader) is
 * replaced, and at exit the path is removed only if it is still ours.
 *
 * (C) 2026 - osmocom-analog AMPS.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdio.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include "control_fifo.h"

int control_fifo_open(const char *path, mode_t mode, struct stat *st)
{
	struct stat old;
	int fd;

	if (lstat(path, &old) == 0) {
		if (!S_ISFIFO(old.st_mode))
			return -EEXIST;
		/* a writer opens only while a reader has it open: another live amps */
		fd = open(path, O_WRONLY | O_NONBLOCK);
		if (fd >= 0) {
			close(fd);
			return -EBUSY;
		}
		if (errno != ENXIO)
			return -errno;
		/* a leftover */
		if (unlink(path) < 0)
			return -errno;
	}
	if (mkfifo(path, mode) < 0)
		return -errno;
	fd = open(path, O_RDONLY | O_NONBLOCK);
	if (fd < 0)
		return -errno;
	if (fstat(fd, st) < 0) {
		int rc = -errno;

		close(fd);
		return rc;
	}
	return fd;
}

void control_fifo_close(int fd, const char *path, const struct stat *st)
{
	struct stat now;

	if (fd < 0)
		return;
	if (lstat(path, &now) == 0 && now.st_dev == st->st_dev && now.st_ino == st->st_ino)
		unlink(path);
	close(fd);
}
