/* The command FIFO of a program: one that another program reads is never taken from it
 *
 * (C) 2026 - osmocom-analog.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/file.h>
#include <sys/types.h>
#include <sys/stat.h>
#include "control_fifo.h"

/* The directory of path, open and locked: programs that start at the same time look at the path one after the other */
static int lock_directory(const char *path)
{
	const char *slash = strrchr(path, '/');
	char dir[512];
	int fd, n;

	if (!slash)
		n = snprintf(dir, sizeof(dir), ".");
	else
		n = snprintf(dir, sizeof(dir), "%.*s", (slash == path) ? 1 : (int)(slash - path), path);
	if (n < 0 || (size_t)n >= sizeof(dir))
		return -ENAMETOOLONG;
	fd = open(dir, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
	if (fd < 0)
		return -errno;
	if (flock(fd, LOCK_EX) < 0) {
		int rc = -errno;

		close(fd);
		return rc;
	}
	return fd;
}

/* Remove a FIFO that nobody reads. 0 when nothing is at path afterwards */
static int remove_leftover(const char *path)
{
	struct stat old;
	int fd;

	if (lstat(path, &old) < 0)
		return (errno == ENOENT) ? 0 : -errno;
	if (!S_ISFIFO(old.st_mode))
		return -EEXIST;
	/* opening for writing fails with ENXIO when no process has it open for reading */
	fd = open(path, O_WRONLY | O_NONBLOCK | O_CLOEXEC);
	if (fd >= 0) {
		close(fd);
		return -EBUSY;
	}
	if (errno != ENXIO)
		return -errno;
	return (unlink(path) < 0) ? -errno : 0;
}

int control_fifo_open(const char *path, mode_t mode, struct stat *st)
{
	int lock, fd, rc;

	lock = lock_directory(path);
	if (lock < 0)
		return lock;
	rc = remove_leftover(path);
	if (rc < 0)
		goto done;
	if (mkfifo(path, mode) < 0) {
		rc = -errno;
		goto done;
	}
	/* open for writing too: without a writer the FIFO does not read as ended */
	fd = open(path, O_RDWR | O_NONBLOCK);
	if (fd < 0) {
		rc = -errno;
		unlink(path);
		goto done;
	}
	if (fstat(fd, st) < 0) {
		rc = -errno;
		close(fd);
		unlink(path);
		goto done;
	}
	rc = fd;
done:
	close(lock);
	return rc;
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
