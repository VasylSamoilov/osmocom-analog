/* SigMF recordings: <name>.sigmf-meta (JSON) and <name>.sigmf-data (the samples)
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Read: global core:datatype, core:sample_rate, core:num_channels, the first
 * capture's core:frequency and core:datetime. Everything else is skipped (a
 * minimal JSON reader, no library). Write: the same keys, core:version 1.0.0.
 * Datatypes: [cr](i8|u8|i16|i32|f32|f64)[_le|_be]; complex: I, Q per channel.
 */

#define _GNU_SOURCE /* strptime(), timegm() */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <ctype.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "wave.h"
#include "wave_int.h"

#define SIGMF_META_MAX	(1 << 20)
#define SIGMF_TEXT	128

static int ends_with(const char *s, const char *end)
{
	size_t ls = strlen(s), le = strlen(end);

	return ls >= le && !strcasecmp(s + ls - le, end);
}

/* the base name: without .sigmf-meta or .sigmf-data */
static int base_len(const char *filename)
{
	int l = strlen(filename);

	if (ends_with(filename, ".sigmf-meta") || ends_with(filename, ".sigmf-data"))
		return l - 11;
	return l;
}

int sigmf_names(const char *filename, char *meta, char *data, size_t size)
{
	int l = base_len(filename);

	if ((size_t)l + 12 > size)
		return -EINVAL;
	snprintf(meta, size, "%.*s.sigmf-meta", l, filename);
	snprintf(data, size, "%.*s.sigmf-data", l, filename);
	return 0;
}

/* a SigMF name: one of the two files, or a base name whose -meta exists (and that is no file itself) */
int sigmf_name(const char *filename)
{
	char meta[1024], data[1024];

	if (ends_with(filename, ".sigmf-meta") || ends_with(filename, ".sigmf-data"))
		return 1;
	if (sigmf_names(filename, meta, data, sizeof(meta)) < 0)
		return 0;
	return access(filename, F_OK) < 0 && access(meta, R_OK) == 0;
}

/*
 * minimal JSON reader
 */

struct jp {
	const char	*p;
	int		depth;
};

struct sigmf_meta {
	char		datatype[SIGMF_TEXT];
	double		samplerate;
	double		num_channels_d;	/* as read, range checked before use */
	int		num_channels;
	double		frequency;
	char		datetime[SIGMF_TEXT];
};

static void ws(struct jp *j)
{
	while (*j->p == ' ' || *j->p == '\t' || *j->p == '\n' || *j->p == '\r')
		j->p++;
}

static int jstring(struct jp *j, char *out, size_t size)
{
	size_t n = 0;
	char c;
	int i;

	if (*j->p != '"')
		return -1;
	j->p++;
	while (*j->p && *j->p != '"') {
		c = *j->p++;
		if (c == '\\') {
			c = *j->p++;
			switch (c) {
			case 'b': c = '\b'; break;
			case 'f': c = '\f'; break;
			case 'n': c = '\n'; break;
			case 'r': c = '\r'; break;
			case 't': c = '\t'; break;
			case 'u':
				/* not needed for the keys read: kept as '?' (4 hex digits, no strlen: linear) */
				for (i = 0; i < 4; i++) {
					if (!isxdigit((unsigned char)j->p[i]))
						return -1;
				}
				j->p += 4;
				c = '?';
				break;
			case '\0':
				return -1;
			default:
				break; /* " \ / */
			}
		}
		if (n + 1 < size)
			out[n++] = c;
	}
	if (*j->p != '"')
		return -1;
	j->p++;
	out[n] = '\0';
	return 0;
}

/* depth of the value: 2 = a member of global, 3 = a member of a capture (deeper ones are other objects) */
static void report(struct sigmf_meta *m, const char *section, int index, const char *key, const char *str, double num, int is_str, int depth)
{
	if (!strcmp(section, "global") && depth == 2) {
		if (!strcmp(key, "core:datatype") && is_str)
			snprintf(m->datatype, sizeof(m->datatype), "%s", str);
		if (!strcmp(key, "core:sample_rate") && !is_str)
			m->samplerate = num;
		if (!strcmp(key, "core:num_channels") && !is_str)
			m->num_channels_d = num;
	}
	if (!strcmp(section, "captures") && index == 0 && depth == 3) {
		if (!strcmp(key, "core:frequency") && !is_str)
			m->frequency = num;
		if (!strcmp(key, "core:datetime") && is_str)
			snprintf(m->datetime, sizeof(m->datetime), "%s", str);
	}
}

/* a value; members of the root object name the section, array elements below it count the index */
static int jvalue(struct jp *j, struct sigmf_meta *m, const char *section, int index, const char *key, int depth)
{
	char k[SIGMF_TEXT], str[SIGMF_TEXT];
	char *end;
	double num;
	int i;

	if (depth > 32)
		return -1;
	ws(j);
	switch (*j->p) {
	case '{':
		j->p++;
		ws(j);
		if (*j->p == '}') {
			j->p++;
			return 0;
		}
		while (1) {
			ws(j);
			if (jstring(j, k, sizeof(k)) < 0)
				return -1;
			ws(j);
			if (*j->p++ != ':')
				return -1;
			if (jvalue(j, m, (depth == 0) ? k : section, index, k, depth + 1) < 0)
				return -1;
			ws(j);
			if (*j->p == ',') {
				j->p++;
				continue;
			}
			if (*j->p++ != '}')
				return -1;
			return 0;
		}
	case '[':
		j->p++;
		ws(j);
		if (*j->p == ']') {
			j->p++;
			return 0;
		}
		for (i = 0; ; i++) {
			if (jvalue(j, m, section, (depth == 1) ? i : index, key, depth + 1) < 0)
				return -1;
			ws(j);
			if (*j->p == ',') {
				j->p++;
				continue;
			}
			if (*j->p++ != ']')
				return -1;
			return 0;
		}
	case '"':
		if (jstring(j, str, sizeof(str)) < 0)
			return -1;
		report(m, section, index, key, str, 0.0, 1, depth);
		return 0;
	case 't':
		if (strncmp(j->p, "true", 4))
			return -1;
		j->p += 4;
		return 0;
	case 'f':
		if (strncmp(j->p, "false", 5))
			return -1;
		j->p += 5;
		return 0;
	case 'n':
		if (strncmp(j->p, "null", 4))
			return -1;
		j->p += 4;
		return 0;
	default:
		num = strtod(j->p, &end);
		if (end == j->p)
			return -1;
		j->p = end;
		report(m, section, index, key, NULL, num, 0, depth);
		return 0;
	}
}

/* ISO 8601 UTC: 2026-11-29T12:34:56.789Z */
static double parse_datetime(const char *s)
{
	struct tm tm;
	double frac = 0.0;
	const char *p;
	char *end;

	memset(&tm, 0, sizeof(tm));
	p = strptime(s, "%Y-%m-%dT%H:%M:%S", &tm);
	if (!p)
		return 0.0;
	if (*p == '.') {
		frac = strtod(p, &end);
		p = end;
	}
	return timegm(&tm) + frac;
}

/* datatype to encoding, complex, byte order */
static int datatype(const char *dt, enum wave_encoding *e, int *complex, int *big)
{
	static const struct { const char *name; enum wave_encoding e; } types[] = {
		{ "i8", WAVE_ENC_PCM_S8 }, { "u8", WAVE_ENC_PCM_U8 }, { "i16", WAVE_ENC_PCM_16 }, { "i32", WAVE_ENC_PCM_32 },
		{ "f32", WAVE_ENC_FLOAT_32 }, { "f64", WAVE_ENC_FLOAT_64 },
	};
	const char *rest;
	unsigned i;
	size_t l;

	if (dt[0] != 'c' && dt[0] != 'r')
		return -1;
	*complex = (dt[0] == 'c');
	for (i = 0; i < sizeof(types) / sizeof(types[0]); i++) {
		l = strlen(types[i].name);
		if (strncmp(dt + 1, types[i].name, l))
			continue;
		rest = dt + 1 + l;
		if (!strcmp(rest, "_be"))
			*big = 1;
		else if (!*rest || !strcmp(rest, "_le"))
			*big = 0;
		else
			continue;
		*e = types[i].e;
		return 0;
	}
	return -1;
}

static const char *datatype_name(enum wave_encoding e)
{
	switch (e) {
	case WAVE_ENC_PCM_S8: return "i8";
	case WAVE_ENC_PCM_U8: return "u8";
	case WAVE_ENC_PCM_16: return "i16";
	case WAVE_ENC_PCM_32: return "i32";
	case WAVE_ENC_FLOAT_32: return "f32";
	case WAVE_ENC_FLOAT_64: return "f64";
	default: return NULL;
	}
}

FILE *sigmf_open(const char *filename, struct wave_format *f, int *rc_p)
{
	char meta[1024], data[1024], *text = NULL;
	struct sigmf_meta m;
	struct jp j;
	FILE *fp;
	size_t len;
	uint64_t rest;
	int complex, big;

	memset(f, 0, sizeof(*f));
	*rc_p = -EINVAL;
	if (sigmf_names(filename, meta, data, sizeof(meta)) < 0)
		return NULL;
	fp = fopen(meta, "r");
	if (!fp) {
		*rc_p = -errno;
		LOGP(DWAVE, LOGL_ERROR, "Failed to open SigMF metadata '%s'! (errno %d)\n", meta, errno);
		return NULL;
	}
	text = malloc(SIGMF_META_MAX + 1);
	len = (text) ? fread(text, 1, SIGMF_META_MAX, fp) : 0;
	fclose(fp);
	if (!text) {
		*rc_p = -ENOMEM;
		return NULL;
	}
	text[len] = '\0';
	memset(&m, 0, sizeof(m));
	m.num_channels_d = 1;
	j.p = text;
	j.depth = 0;
	if (jvalue(&j, &m, "", -1, "", 0) < 0) {
		LOGP(DWAVE, LOGL_ERROR, "SigMF error: '%s' is no JSON (at byte %d)!\n", meta, (int)(j.p - text));
		free(text);
		return NULL;
	}
	free(text);
	if (datatype(m.datatype, &f->encoding, &complex, &big) < 0) {
		LOGP(DWAVE, LOGL_ERROR, "SigMF error: Datatype '%s' is not supported (c/r with i8, u8, i16, i32, f32, f64)!\n", m.datatype);
		return NULL;
	}
	/* range checked before the conversions to int */
	if (!(m.samplerate >= 1.0 && m.samplerate <= 2e9) || !(m.num_channels_d >= 1.0 && m.num_channels_d <= WAVE_MAX_CHANNELS / ((complex) ? 2 : 1))) {
		LOGP(DWAVE, LOGL_ERROR, "SigMF error: No or impossible sample rate (%g) or channels (%g) in '%s'!\n", m.samplerate, m.num_channels_d, meta);
		return NULL;
	}
	m.num_channels = m.num_channels_d;
	fp = fopen(data, "r");
	if (!fp) {
		*rc_p = -errno;
		LOGP(DWAVE, LOGL_ERROR, "Failed to open SigMF data '%s'! (errno %d)\n", data, errno);
		return NULL;
	}
	f->container = WAVE_C_SIGMF;
	f->big = big;
	f->bytes = wave_encoding_bytes(f->encoding);
	f->channels = m.num_channels * ((complex) ? 2 : 1);
	f->frame = f->bytes * f->channels;
	f->samplerate = m.samplerate + 0.5;
	f->centre_freq = m.frequency;
	f->start_time = (m.datetime[0]) ? parse_datetime(m.datetime) : 0.0;
	rest = wave_file_rest(fp);
	f->frames = (rest == WAVE_FRAMES_UNKNOWN) ? WAVE_FRAMES_UNKNOWN : rest / f->frame;
	*rc_p = 0;
	return fp;
}

int sigmf_write_meta(const char *meta, enum wave_encoding encoding, int big, int complex, int channels, int samplerate, double centre_freq, double start_time)
{
	const char *dt = datatype_name(encoding);
	char tbuf[64];
	struct tm tm;
	time_t t = start_time;
	FILE *fp;
	int rc;

	if (!dt)
		return -EINVAL;
	gmtime_r(&t, &tm);
	strftime(tbuf, sizeof(tbuf), "%Y-%m-%dT%H:%M:%S", &tm);
	fp = fopen(meta, "w");
	if (!fp)
		return -errno;
	fprintf(fp, "{\n    \"global\": {\n");
	fprintf(fp, "        \"core:datatype\": \"%c%s%s\",\n", (complex) ? 'c' : 'r', dt,
		(encoding == WAVE_ENC_PCM_U8 || encoding == WAVE_ENC_PCM_S8) ? "" : (big) ? "_be" : "_le");
	fprintf(fp, "        \"core:sample_rate\": %d,\n", samplerate);
	fprintf(fp, "        \"core:num_channels\": %d,\n", (complex) ? channels / 2 : channels);
	fprintf(fp, "        \"core:version\": \"1.0.0\",\n");
	fprintf(fp, "        \"core:recorder\": \"osmocom-analog libwave\"\n");
	fprintf(fp, "    },\n    \"captures\": [\n        {\n");
	fprintf(fp, "            \"core:sample_start\": 0,\n");
	if (centre_freq)
		fprintf(fp, "            \"core:frequency\": %.0f,\n", centre_freq);
	fprintf(fp, "            \"core:datetime\": \"%s.%03dZ\"\n", tbuf, (int)((start_time - t) * 1000.0));
	fprintf(fp, "        }\n    ],\n    \"annotations\": []\n}\n");
	rc = (ferror(fp)) ? -EIO : 0;
	if (fclose(fp))
		rc = -EIO;
	return rc;
}
