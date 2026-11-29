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
