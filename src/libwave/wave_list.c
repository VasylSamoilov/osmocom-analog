/* lists of files read as one stream, see wave_list.h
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
#include <strings.h>
#include <ctype.h>
#include <errno.h>
#include <glob.h>
#include <limits.h>
#include <libgen.h>
#include <sys/stat.h>
#include "../liblogging/logging.h"
#include "wave_list.h"

enum item_kind {
	ITEM_FILE,
	ITEM_GLOB,
	ITEM_M3U,
};

struct wave_list {
	/* the items: the lines of the name */
	char		**items;
	int		num_items, item;
	/* the item being read */
	enum item_kind	kind;
	glob_t		glob;
	size_t		glob_index;
	int		glob_open;
	FILE		*m3u;
	char		m3u_dir[PATH_MAX];
	int		m3u_line;
	char		m3u_name[PATH_MAX];
	int		item_started;
	/* the name given back (the list's folder and a line) */
	char		name[2 * PATH_MAX + 2];
	int		number;
};

static int ends_with(const char *s, const char *end)
{
	size_t ls = strlen(s), le = strlen(end);

	return ls >= le && !strcasecmp(s + ls - le, end);
}

static int is_m3u(const char *name)
{
	return name[0] == '@' || ends_with(name, ".m3u") || ends_with(name, ".m3u8");
}

static int is_glob(const char *name)
{
	struct stat st;

	return strpbrk(name, "*?[") && stat(name, &st) < 0;
}

int wave_name_is_list(const char *name)
{
	return strchr(name, '\n') || is_glob(name) || is_m3u(name);
}

struct wave_list *wave_list_open(const char *name, int *rc_p)
{
	struct wave_list *l;
	const char *p, *e;
	int n;

	l = calloc(1, sizeof(*l));
	if (!l) {
		*rc_p = -ENOMEM;
		return NULL;
	}
	/* the lines of the name */
	for (n = 1, p = name; *p; p++)
		n += (*p == '\n');
	l->items = calloc(n, sizeof(*l->items));
	if (!l->items) {
		free(l);
		*rc_p = -ENOMEM;
		return NULL;
	}
	for (p = name; ; p = e + 1) {
		e = strchr(p, '\n');
		if (!e)
			e = p + strlen(p);
		if (e > p)
			l->items[l->num_items++] = strndup(p, e - p);
		if (!*e)
			break;
	}
	*rc_p = 0;
	return l;
}

/* the next line of a .m3u, NULL at its end */
static const char *m3u_next(struct wave_list *l)
{
	char line[PATH_MAX], *s;
	size_t len;

	while (fgets(line, sizeof(line), l->m3u)) {
		l->m3u_line++;
		len = strlen(line);
		while (len && (line[len - 1] == '\n' || line[len - 1] == '\r'))
			line[--len] = '\0';
		s = line;
		/* a UTF-8 BOM */
		if (l->m3u_line == 1 && (unsigned char)s[0] == 0xef && (unsigned char)s[1] == 0xbb && (unsigned char)s[2] == 0xbf)
			s += 3;
		while (*s == ' ' || *s == '\t')
			s++;
		if (!*s || *s == '#')
			continue;
		if (s[0] == '/' || !l->m3u_dir[0])
			snprintf(l->name, sizeof(l->name), "%s", s);
		else
			snprintf(l->name, sizeof(l->name), "%s/%s", l->m3u_dir, s);
		return l->name;
	}
	return NULL;
}

/* the item to read: a file, a glob's matches or a .m3u; -1 on an error (logged) */
static int item_start(struct wave_list *l, const char *item)
{
	char tmp[PATH_MAX];
	int rc;

	l->m3u_line = 0;
	if (is_m3u(item)) {
		l->kind = ITEM_M3U;
		if (!strcmp(item, "@-")) {
			l->m3u = stdin;
			l->m3u_dir[0] = '\0';
			snprintf(l->m3u_name, sizeof(l->m3u_name), "stdin");
		} else {
			const char *f = (item[0] == '@') ? item + 1 : item;
			l->m3u = fopen(f, "r");
			if (!l->m3u) {
				LOGP(DWAVE, LOGL_ERROR, "Failed to open the list '%s'! (errno %d: %s)\n", f, errno, strerror(errno));
				return -1;
			}
			snprintf(tmp, sizeof(tmp), "%s", f);
			snprintf(l->m3u_dir, sizeof(l->m3u_dir), "%s", dirname(tmp));
			if (!strcmp(l->m3u_dir, "."))
				l->m3u_dir[0] = '\0';
			snprintf(l->m3u_name, sizeof(l->m3u_name), "%s", f);
		}
		LOGP(DWAVE, LOGL_NOTICE, "Reading the files of the list '%s'.\n", l->m3u_name);
		return 0;
	}
	if (is_glob(item)) {
		l->kind = ITEM_GLOB;
		rc = glob(item, 0, NULL, &l->glob);	/* sorted */
		if (rc == GLOB_NOMATCH) {
			LOGP(DWAVE, LOGL_ERROR, "No file matches '%s'!\n", item);
			return -1;
		}
		if (rc) {
			LOGP(DWAVE, LOGL_ERROR, "Failed to expand '%s'!\n", item);
			return -1;
		}
		l->glob_open = 1;
		l->glob_index = 0;
		LOGP(DWAVE, LOGL_NOTICE, "Reading the %zu files that match '%s'.\n", l->glob.gl_pathc, item);
		return 0;
	}
	l->kind = ITEM_FILE;
	return 0;
}

static void item_end(struct wave_list *l)
{
	if (l->m3u && l->m3u != stdin)
		fclose(l->m3u);
	l->m3u = NULL;
	if (l->glob_open)
		globfree(&l->glob);
	l->glob_open = 0;
	l->item_started = 0;
}

const char *wave_list_next(struct wave_list *l, int *number_p)
{
	const char *name;

	while (l->item < l->num_items) {
		if (!l->item_started) {
			l->item_started = 1;
			if (item_start(l, l->items[l->item]) < 0) {
				/* an item that cannot be read is a bad entry: the caller decides */
				item_end(l);
				l->item++;
				snprintf(l->name, sizeof(l->name), "%s", l->items[l->item - 1]);
				*number_p = ++l->number;
				return l->name;
			}
		}
		name = NULL;
		switch (l->kind) {
		case ITEM_FILE:
			if (l->item_started == 1) {
				l->item_started = 2;
				snprintf(l->name, sizeof(l->name), "%s", l->items[l->item]);
				name = l->name;
			}
			break;
		case ITEM_GLOB:
			if (l->glob_index < l->glob.gl_pathc) {
				snprintf(l->name, sizeof(l->name), "%s", l->glob.gl_pathv[l->glob_index++]);
				name = l->name;
			}
			break;
		case ITEM_M3U:
			name = m3u_next(l);
			break;
		}
		if (name) {
			*number_p = ++l->number;
			return name;
		}
		item_end(l);
		l->item++;
	}
	return NULL;
}

void wave_list_close(struct wave_list *l)
{
	int i;

	if (!l)
		return;
	item_end(l);
	for (i = 0; i < l->num_items; i++)
		free(l->items[i]);
	free(l->items);
	free(l);
}

/*
 * What an SDR program's IQ recording name tells (wave_iq_name_info(), wave.h)
 *
 * Only the exact patterns of the programs (their sources, checked 2026-11), never a number guessed
 * from a name:
 *  SDR#    SDRSharp_<yyyyMMdd>_<HHmmss>Z_<f>kHz_IQ.wav (open source: kHz truncated; newer ones Hz)
 *  HDSDR   HDSDR_<yyyyMMdd>_<HHmmss>Z_<f>kHz_RF.wav (closed source: names seen, 'z' too)
 *  SDR++   baseband_<f>Hz_<HH>-<mm>-<ss>_<dd>-<MM>-<yyyy>.wav (its default template, centre in Hz)
 *  GQRX    gqrx_<yyyyMMdd>_<HHmmss>_<f>_<rate>_fc.raw (Hz, S/s; complex float 32, little endian)
 * The audio recordings (SDR# _AF, HDSDR _AF / _IF, SDR++ audio_) are not IQ of the centre: not taken.
 * (Here and not in a file of its own: linked wherever the lists are.)
 */

int wave_list_first(const char *name, char *first, size_t size)
{
	struct wave_list *l;
	const char *n;
	int rc, number;

	/* stdin is read once: not here */
	if (!strcmp(name, "@-") || strstr(name, "\n@-"))
		return -EINVAL;
	l = wave_list_open(name, &rc);
	if (!l)
		return rc;
	n = wave_list_next(l, &number);
	if (n)
		snprintf(first, size, "%s", n);
	wave_list_close(l);
	return n ? 0 : -ENOENT;
}

#define DATE_DIGITS	8	/* yyyyMMdd */
#define TIME_DIGITS	6	/* HHmmss */
#define FIELD_DIGITS	2	/* HH, mm, ss, dd, MM of SDR++ */
#define YEAR_DIGITS	4
#define FREQ_DIGITS	18	/* at most, a frequency in Hz or kHz */
#define RATE_DIGITS	10	/* at most, a rate in S/s */
#define DECIMAL		10
#define HZ_PER_KHZ	1e3

/* between min and max digits at *at: their value, *at moved on; -1 if not */
static long long digits(const char **at, int min, int max)
{
	long long value = 0;
	int count = 0;

	while (isdigit((unsigned char)**at) && count < max) {
		value = value * DECIMAL + (**at - '0');
		(*at)++;
		count++;
	}
	if (count < min || isdigit((unsigned char)**at))
		return -1;
	return value;
}

/* the text at *at: *at moved past it; 0 if it is not there */
static int lit(const char **at, const char *text)
{
	size_t len = strlen(text);

	if (strncmp(*at, text, len) != 0)
		return 0;
	*at += len;
	return 1;
}

/* yyyyMMdd_HHmmss */
static int stamp(const char **at)
{
	return digits(at, DATE_DIGITS, DATE_DIGITS) >= 0 && lit(at, "_") && digits(at, TIME_DIGITS, TIME_DIGITS) >= 0;
}

/* a frequency's digits at *at into *freq: 1 if they are there */
static int frequency(const char **at, long long *freq)
{
	*freq = digits(at, 1, FREQ_DIGITS);
	return *freq >= 0;
}

/* SDRSharp_<yyyyMMdd>_<HHmmss>Z_<f>{Hz|kHz}_IQ.wav */
static int sdrsharp(const char *at, double *centre)
{
	long long freq;

	if (!lit(&at, "SDRSharp_") || !stamp(&at) || !lit(&at, "Z_") || !frequency(&at, &freq))
		return 0;
	if (lit(&at, "kHz_IQ.wav") && !*at) {
		*centre = (double)freq * HZ_PER_KHZ;
		return 1;
	}
	if (lit(&at, "Hz_IQ.wav") && !*at) {
		*centre = (double)freq;
		return 1;
	}
	return 0;
}

/* HDSDR_<yyyyMMdd>_<HHmmss>{Z|z}_<f>kHz_RF.wav */
static int hdsdr(const char *at, double *centre)
{
	long long freq;

	if (!lit(&at, "HDSDR_") || !stamp(&at) || !(lit(&at, "Z_") || lit(&at, "z_")) || !frequency(&at, &freq)
	 || !lit(&at, "kHz_RF.wav") || *at)
		return 0;
	*centre = (double)freq * HZ_PER_KHZ;
	return 1;
}

/* digits, a separator, digits, a separator, digits (SDR++'s time and date) */
static int three_fields(const char **at, char sep, int last_digits)
{
	char text[2] = { sep, '\0' };

	return digits(at, FIELD_DIGITS, FIELD_DIGITS) >= 0 && lit(at, text)
	    && digits(at, FIELD_DIGITS, FIELD_DIGITS) >= 0 && lit(at, text)
	    && digits(at, last_digits, last_digits) >= 0;
}

/* baseband_<f>Hz_<HH-mm-ss>_<dd-MM-yyyy>.wav (SDR++'s default template) */
static int sdrpp(const char *at, double *centre)
{
	long long freq;

	if (!lit(&at, "baseband_") || !frequency(&at, &freq) || !lit(&at, "Hz_")
	 || !three_fields(&at, '-', FIELD_DIGITS) || !lit(&at, "_") || !three_fields(&at, '-', YEAR_DIGITS)
	 || !lit(&at, ".wav") || *at)
		return 0;
	*centre = (double)freq;
	return 1;
}

/* gqrx_<yyyyMMdd>_<HHmmss>_<f>_<rate>_fc.{raw|sigmf-data} */
static int gqrx(const char *at, double *centre, int *rate, char *type, size_t type_size)
{
	long long freq, samplerate;

	if (!lit(&at, "gqrx_") || !stamp(&at) || !lit(&at, "_") || !frequency(&at, &freq) || !lit(&at, "_"))
		return 0;
	samplerate = digits(&at, 1, RATE_DIGITS);
	if (samplerate <= 0 || !lit(&at, "_fc.") || (strcmp(at, "raw") != 0 && strcmp(at, "sigmf-data") != 0))
		return 0;
	*centre = (double)freq;
	*rate = (int)samplerate;
	/* raw: complex float 32 (the SigMF one says it in its -meta) */
	if (!strcmp(at, "raw") && type_size)
		snprintf(type, type_size, "cf32");
	return 1;
}

int wave_iq_name_info(const char *name, double *centre, int *rate, char *type, size_t type_size)
{
	const char *base = strrchr(name, '/');

	*centre = 0.0;
	*rate = 0;
	if (type_size)
		type[0] = '\0';
	base = base ? base + 1 : name;
	return sdrsharp(base, centre) || hdsdr(base, centre) || sdrpp(base, centre)
	    || gqrx(base, centre, rate, type, type_size);
}
