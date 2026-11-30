/* free space: the check before writing (grouped per filesystem), how long it lasts while recording
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <limits.h>
#include <pthread.h>
#include <libgen.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "wave.h"
#include "wave_int.h"

static int space_check_off;	/* --no-space-check */

void wave_space_check_set(int on)
{
	space_check_off = !on;
}

int wave_space_check_is_on(void)
{
	return !space_check_off;
}

/* sizes as wave_parse_size() takes them: 1000 based */
const char *wave_space_text(char *buf, size_t size, uint64_t bytes)
{
	if (bytes >= 1000000000000ULL)
		snprintf(buf, size, "%.1f TB", bytes / 1e12);
	else if (bytes >= 1000000000ULL)
		snprintf(buf, size, "%.1f GB", bytes / 1e9);
	else if (bytes >= 1000000ULL)
		snprintf(buf, size, "%.1f MB", bytes / 1e6);
	else
		snprintf(buf, size, "%.0f kB", bytes / 1e3);
	return buf;
}

static const char *duration_text(char *buf, size_t size, double seconds)
{
	long m = seconds / 60.0;

	if (seconds >= 360000.0 * 24)
		snprintf(buf, size, "more than %ld days", (long)(seconds / 86400.0));
	else
		snprintf(buf, size, "%ld:%02ld", m / 60, m % 60);
	return buf;
}

/* the file, or the nearest folder above it that exists (where it will be created) */
static int existing_of(const char *path, char *out, size_t size)
{
	struct stat st;
	char tmp[PATH_MAX];

	snprintf(out, size, "%s", path);
	while (stat(out, &st) < 0) {
		if (!strcmp(out, "/") || !strcmp(out, "."))
			return -errno;
		snprintf(tmp, sizeof(tmp), "%s", out);
		snprintf(out, size, "%s", dirname(tmp));
	}
	return 0;
}

/* the mount point: the topmost folder with the same device */
static void mount_of(const char *path, dev_t dev, char *out, size_t size)
{
	char cur[PATH_MAX], tmp[PATH_MAX], up[PATH_MAX];
	struct stat st;

	if (!realpath(path, cur)) {
		snprintf(out, size, "%s", path);
		return;
	}
	if (stat(cur, &st) == 0 && !S_ISDIR(st.st_mode)) {
		memcpy(tmp, cur, sizeof(tmp));
		snprintf(cur, sizeof(cur), "%s", dirname(tmp));
	}
	while (strcmp(cur, "/")) {
		memcpy(tmp, cur, sizeof(tmp));
		snprintf(up, sizeof(up), "%s", dirname(tmp));
		if (stat(up, &st) < 0 || st.st_dev != dev)
			break;
		memcpy(cur, up, sizeof(cur));
	}
	snprintf(out, size, "%s", cur);
}

int wave_space_free(const char *path, uint64_t *free_bytes, dev_t *dev, char *mount, size_t mount_size)
{
	char where[PATH_MAX];
	struct statvfs sv;
	struct stat st;
	const char *test;
	int rc;

	/* stdout, a pipe: not known */
	if (!strcmp(path, "-") || (stat(path, &st) == 0 && !S_ISREG(st.st_mode) && !S_ISDIR(st.st_mode)))
		return -ENOTSUP;
	rc = existing_of(path, where, sizeof(where));
	if (rc < 0)
		return rc;
	if (stat(where, &st) < 0 || statvfs(where, &sv) < 0)
		return -errno;
	*free_bytes = (uint64_t)sv.f_bavail * sv.f_frsize;
	/* test hook: the free space as given (bytes, k/M/G suffixes) */
	test = getenv("WAVE_TEST_FREE");
	if (test)
		wave_parse_size(test, free_bytes);
	if (dev)
		*dev = st.st_dev;
	if (mount)
		mount_of(where, st.st_dev, mount, mount_size);
	return 0;
}

uint64_t wave_container_overhead(enum wave_container_type container, enum wave_encoding encoding, int channels, double centre_freq, uint64_t data_bytes, int legacy)
{
	(void)channels;
	switch (container) {
	case WAVE_CONT_WAV:
		/* RIFF + JUNK/ds64 + fmt (16, or 18 + fact) [+ auxi] + data header, pad, the legacy empty chunks */
		return 12 + 36 + 8 + ((encoding == WAVE_ENC_PCM_U8 || encoding == WAVE_ENC_PCM_16 || encoding == WAVE_ENC_PCM_24
			|| encoding == WAVE_ENC_PCM_32) ? 16 : 18 + 12) + ((centre_freq) ? 8 + 164 : 0) + 8 + (data_bytes & 1) + ((legacy) ? 24 : 0);
	case WAVE_CONT_SDRIQ:
		return SDRIQ_HEADER;
	case WAVE_CONT_SIGMF:
		return 1024; /* the .sigmf-meta (a few hundred bytes) */
	case WAVE_CONT_RAW:
	default:
		return 0;
	}
}

int wave_space_check(const wave_space_req_t *req, int n)
{
	struct group {
		dev_t		dev;
		char		mount[PATH_MAX];
		uint64_t	needed, free, freed;
		double		rate;
		int		streaming;
	} *g;
	char a[32], b[32], c[32];
	int ng = 0, i, k, rc = 0;
	uint64_t free_bytes;
	dev_t dev;

	if (space_check_off || n <= 0)
		return 0;
	g = calloc(n, sizeof(*g));
	if (!g)
		return -ENOMEM;
	for (i = 0; i < n; i++) {
		char mount[PATH_MAX];
		if (wave_space_free(req[i].path, &free_bytes, &dev, mount, sizeof(mount)) < 0) {
			LOGP(DWAVE, LOGL_INFO, "Free space for '%s': not known (a pipe or stdout).\n", req[i].path);
			continue;
		}
		for (k = 0; k < ng; k++) {
			if (g[k].dev == dev)
				break;
		}
		if (k == ng) {
			g[k].dev = dev;
			g[k].free = free_bytes;
			snprintf(g[k].mount, sizeof(g[k].mount), "%s", mount);
			ng++;
		}
		g[k].needed += req[i].bytes;
		g[k].rate += req[i].bytes_per_s;
		/* a file that --overwrite replaces: its space comes free (the same filesystem: its name) */
		if (wave_overwrite_is_on()) {
			struct stat st;

			if (stat(req[i].path, &st) == 0 && S_ISREG(st.st_mode)) {
				g[k].free += (uint64_t)st.st_size;
				g[k].freed += (uint64_t)st.st_size;
			}
		}
		if (!req[i].bytes)
			g[k].streaming = 1;
	}
	for (k = 0; k < ng; k++) {
		if (g[k].needed) {
			if (g[k].freed)
				LOGP(DWAVE, LOGL_NOTICE, "%s needed, %s free on %s (%s of it the files --overwrite replaces).\n",
					wave_space_text(a, sizeof(a), g[k].needed), wave_space_text(b, sizeof(b), g[k].free), g[k].mount,
					wave_space_text(c, sizeof(c), g[k].freed));
			else
				LOGP(DWAVE, LOGL_NOTICE, "%s needed, %s free on %s.\n", wave_space_text(a, sizeof(a), g[k].needed),
					wave_space_text(b, sizeof(b), g[k].free), g[k].mount);
			if (g[k].needed + WAVE_SPACE_MARGIN > g[k].free) {
				LOGP(DWAVE, LOGL_ERROR, "Not enough space on %s: %s needed (and a margin of %s), %s free.\n", g[k].mount,
					wave_space_text(a, sizeof(a), g[k].needed), wave_space_text(c, sizeof(c), WAVE_SPACE_MARGIN),
					wave_space_text(b, sizeof(b), g[k].free));
				rc = -ENOSPC;
			}
		}
		if (g[k].streaming && g[k].rate > 0)
			wave_space_estimate_log(LOGL_NOTICE, g[k].mount, g[k].free, g[k].rate);
	}
	free(g);
	return rc;
}

void wave_space_estimate_log(int level, const char *mount, uint64_t free_bytes, double bytes_per_s)
{
	char a[32], d[48];
	double s = (free_bytes > WAVE_SPACE_MARGIN) ? (free_bytes - WAVE_SPACE_MARGIN) / bytes_per_s : 0.0;

	LOGP(DWAVE, level, "%s free on %s, lasts ~%s at %.2f MB/s.\n", wave_space_text(a, sizeof(a), free_bytes), mount,
		duration_text(d, sizeof(d), s), bytes_per_s / 1e6);
}

/*
 * the recordings running, per filesystem: their rates are summed for the estimate
 */

#define SPACE_RECS	64

static struct space_rec {
	const void	*rec;
	dev_t		dev;
	double		rate;
} space_recs[SPACE_RECS];
static pthread_mutex_t space_lock = PTHREAD_MUTEX_INITIALIZER;

void wave_space_register(const void *rec, dev_t dev, double bytes_per_s)
{
	int i;

	pthread_mutex_lock(&space_lock);
	for (i = 0; i < SPACE_RECS; i++) {
		if (!space_recs[i].rec) {
			space_recs[i].rec = rec;
			space_recs[i].dev = dev;
			space_recs[i].rate = bytes_per_s;
			break;
		}
	}
	pthread_mutex_unlock(&space_lock);
}

void wave_space_unregister(const void *rec)
{
	int i;

	pthread_mutex_lock(&space_lock);
	for (i = 0; i < SPACE_RECS; i++) {
		if (space_recs[i].rec == rec)
			space_recs[i].rec = NULL;
	}
	pthread_mutex_unlock(&space_lock);
}

double wave_space_rate(dev_t dev)
{
	double sum = 0.0;
	int i;

	pthread_mutex_lock(&space_lock);
	for (i = 0; i < SPACE_RECS; i++) {
		if (space_recs[i].rec && space_recs[i].dev == dev)
			sum += space_recs[i].rate;
	}
	pthread_mutex_unlock(&space_lock);
	return sum;
}
