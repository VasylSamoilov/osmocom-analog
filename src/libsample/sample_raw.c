/* Raw sample formats (headerless files and pipes), see sample_raw.h
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <math.h>
#include "sample_raw.h"

static const struct {
	const char		*name;
	enum sample_raw_type	type;
	int			iq;
} raw_names[] = {
	{ "cu8", SAMPLE_RAW_U8, 1 },
	{ "cs8", SAMPLE_RAW_S8, 1 },
	{ "cs16", SAMPLE_RAW_S16, 1 },
	{ "cf32", SAMPLE_RAW_F32, 1 },
	{ "s16", SAMPLE_RAW_S16, 0 },
	{ "f32", SAMPLE_RAW_F32, 0 },
};
#define RAW_NAMES ((int)(sizeof(raw_names) / sizeof(raw_names[0])))

/* all types, without the 'c' of IQ */
static const struct {
	const char		*name;
	enum sample_raw_type	type;
} type_names[] = {
	{ "u8", SAMPLE_RAW_U8 },
	{ "s8", SAMPLE_RAW_S8 },
	{ "s16", SAMPLE_RAW_S16 },
	{ "s24in32", SAMPLE_RAW_S24IN32 },
	{ "s24", SAMPLE_RAW_S24 },
	{ "s32", SAMPLE_RAW_S32 },
	{ "f32", SAMPLE_RAW_F32 },
	{ "f64", SAMPLE_RAW_F64 },
	{ "alaw", SAMPLE_RAW_ALAW },
	{ "ulaw", SAMPLE_RAW_ULAW },
};
#define TYPE_NAMES ((int)(sizeof(type_names) / sizeof(type_names[0])))

int sample_raw_parse(const char *name, enum sample_raw_type *type, int *iq)
{
	int i;

	for (i = 0; i < RAW_NAMES; i++) {
		if (!strcasecmp(name, raw_names[i].name)) {
			*type = raw_names[i].type;
			*iq = raw_names[i].iq;
			return 0;
		}
	}
	return -EINVAL;
}

int sample_raw_parse_name(const char *name, sample_raw_t *raw, int *iq)
{
	const char *p = name, *rest;
	size_t l;
	int i, c = 0, big = 0;

	if ((p[0] == 'c' || p[0] == 'C') && strncasecmp(p, "c", 1) == 0 && p[1] != '\0') {
		c = 1;
		p++;
	}
	for (i = 0; i < TYPE_NAMES; i++) {
		l = strlen(type_names[i].name);
		if (strncasecmp(p, type_names[i].name, l))
			continue;
		rest = p + l;
		if (*rest == '_')
			rest++;
		if (!strcasecmp(rest, "be"))
			big = 1;
		else if (*rest && strcasecmp(rest, "le"))
			continue;
		/* G.711 is not IQ; byte order of one byte types has no meaning, but is taken */
		if (c && (type_names[i].type == SAMPLE_RAW_ALAW || type_names[i].type == SAMPLE_RAW_ULAW))
			return -EINVAL;
		sample_raw_init(raw, type_names[i].type);
		raw->big = big;
		*iq = c;
		return 0;
	}
	return -EINVAL;
}

const char *sample_raw_name(enum sample_raw_type type, int iq)
{
	static const char *const cnames[] = { "cu8", "cs8", "cs16", "cf32", "cs24", "cs24in32", "cs32", "cf64", "alaw", "ulaw" };
	int i;

	for (i = 0; i < RAW_NAMES; i++) {
		if (raw_names[i].type == type && raw_names[i].iq == !!iq)
			return raw_names[i].name;
	}
	if ((int)type < 0 || (int)type >= (int)(sizeof(cnames) / sizeof(cnames[0])))
		return "?";
	/* without 'c' for audio */
	if (!iq && cnames[type][0] == 'c')
		return cnames[type] + 1;
	return cnames[type];
}

int sample_raw_bytes(enum sample_raw_type type)
{
	switch (type) {
	case SAMPLE_RAW_U8:
	case SAMPLE_RAW_S8:
	case SAMPLE_RAW_ALAW:
	case SAMPLE_RAW_ULAW:
		return 1;
	case SAMPLE_RAW_S16:
		return 2;
	case SAMPLE_RAW_S24:
		return 3;
	case SAMPLE_RAW_S24IN32:
	case SAMPLE_RAW_S32:
	case SAMPLE_RAW_F32:
		return 4;
	case SAMPLE_RAW_F64:
		return 8;
	}
	return 0;
}

void sample_raw_init(sample_raw_t *raw, enum sample_raw_type type)
{
	raw->type = type;
	raw->offset = 0.0;
	raw->scale = 1.0;
	raw->big = 0;
	raw->trunc = 0;
	switch (type) {
	case SAMPLE_RAW_U8:
		raw->offset = SAMPLE_RAW_U8_OFFSET;
		raw->scale = SAMPLE_RAW_U8_SCALE;
		break;
	case SAMPLE_RAW_S8:
		raw->scale = SAMPLE_RAW_S8_SCALE;
		break;
	case SAMPLE_RAW_S16:
	case SAMPLE_RAW_ALAW:
	case SAMPLE_RAW_ULAW:
		raw->scale = SAMPLE_RAW_S16_SCALE;
		break;
	case SAMPLE_RAW_S24:
	case SAMPLE_RAW_S24IN32:
		raw->scale = SAMPLE_RAW_S24_SCALE;
		break;
	case SAMPLE_RAW_S32:
		raw->scale = SAMPLE_RAW_S32_SCALE;
		break;
	case SAMPLE_RAW_F32:
	case SAMPLE_RAW_F64:
		break;
	}
}

void sample_raw_init_legacy16(sample_raw_t *raw)
{
	sample_raw_init(raw, SAMPLE_RAW_S16);
	raw->scale = SAMPLE_RAW_S16_LEGACY_SCALE;
	raw->trunc = 1;
}

/* G.711 as the ITU-T reference (G.191 STL g711.c), 16 bit linear values */
static int alaw2lin(uint8_t log)
{
	int ix, iexp, mant;

	ix = (log ^ 0x55) & 0x7f;
	iexp = ix >> 4;
	mant = ix & 0x0f;
	if (iexp > 0)
		mant += 16;
	mant = (mant << 4) + 0x08;
	if (iexp > 1)
		mant <<= iexp - 1;
	return (log > 127) ? mant : -mant;
}

static int ulaw2lin(uint8_t log)
{
	int sign, mant, exponent, segment, step;

	sign = (log < 0x80) ? -1 : 1;
	mant = ~log;
	exponent = (mant >> 4) & 0x07;
	segment = exponent + 1;
	mant &= 0x0f;
	step = 4 << segment;
	return sign * ((0x80 << exponent) + step * mant + step / 2 - 4 * 33);
}

/* the 12 most significant bits of the magnitude (one's complement for negative values) */
static uint8_t lin2alaw(int lin)
{
	int ix, iexp;

	ix = (lin < 0) ? (~lin) >> 4 : lin >> 4;
	if (ix > 15) {
		iexp = 1;
		while (ix > 16 + 15) {
			ix >>= 1;
			iexp++;
		}
		ix -= 16;
		ix += iexp << 4;
	}
	if (lin >= 0)
		ix |= 0x80;
	return ix ^ 0x55;
}

/* 14 bit magnitude (one's complement for negative values) plus the bias 33 */
static uint8_t lin2ulaw(int lin)
{
	int absno, segno, i, high_nibble, low_nibble, log;

	absno = (lin < 0) ? ((~lin) >> 2) + 33 : (lin >> 2) + 33;
	if (absno > 0x1fff)
		absno = 0x1fff;
	i = absno >> 6;
	segno = 1;
	while (i != 0) {
		segno++;
		i >>= 1;
	}
	high_nibble = 0x08 - segno;
	low_nibble = 0x0f - ((absno >> segno) & 0x0f);
	log = (high_nibble << 4) | low_nibble;
	if (lin >= 0)
		log |= 0x80;
	return log;
}

static inline uint32_t get32(const uint8_t *p, int big)
{
	if (big)
		return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
	return p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void put32(uint8_t *p, uint32_t v, int big)
{
	if (big) {
		p[0] = v >> 24;
		p[1] = v >> 16;
		p[2] = v >> 8;
		p[3] = v;
	} else {
		p[0] = v;
		p[1] = v >> 8;
		p[2] = v >> 16;
		p[3] = v >> 24;
	}
}

/* the nearest code from lo to hi: the one shared conversion (sample_raw.h) */
#define round_clip sample_round_clip

/* libwave's rule: v * scale truncated, clipped to +-max, then the offset */
static inline long trunc_clip(double t, long max, double offset, int *clipped)
{
	long r;

	if (t != t) {
		(*clipped)++;
		return lround(offset);
	}
	/* in double first: the conversion of a value past 32 bit would overflow */
	if (t > (double)max) {
		(*clipped)++;
		r = max;
	} else if (t < -(double)max) {
		(*clipped)++;
		r = -max;
	} else
		r = (int32_t)t;
	return r + lround(offset);
}

/* the code of an integer type, by the rule of raw */
static inline long to_code(const sample_raw_t *raw, double v, long lo, long hi, long max, int *clipped)
{
	if (raw->trunc)
		return trunc_clip(v * raw->scale, max, raw->offset, clipped);
	return round_clip(v * raw->scale + raw->offset, lo, hi, clipped);
}

double sample_raw_decode_value(const sample_raw_t *raw, const uint8_t *p)
{
	int16_t v16; /* must be int16, so assembling bytes work */
	uint32_t u;
	float f;
	union { uint64_t u; double d; } f64;

	switch (raw->type) {
	case SAMPLE_RAW_U8:
		return ((double)p[0] - raw->offset) / raw->scale;
	case SAMPLE_RAW_S8:
		return ((double)(int8_t)p[0] - raw->offset) / raw->scale;
	case SAMPLE_RAW_S16:
		v16 = (raw->big) ? ((p[0] << 8) | p[1]) : (p[0] | (p[1] << 8));
		return ((double)v16 - raw->offset) / raw->scale;
	case SAMPLE_RAW_S24:
		if (raw->big)
			u = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8);
		else
			u = ((uint32_t)p[2] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[0] << 8);
		return ((double)((int32_t)u >> 8) - raw->offset) / raw->scale;
	case SAMPLE_RAW_S24IN32:
	case SAMPLE_RAW_S32:
		return ((double)(int32_t)get32(p, raw->big) - raw->offset) / raw->scale;
	case SAMPLE_RAW_F32:
		u = get32(p, raw->big);
		memcpy(&f, &u, sizeof(f));
		return f;
	case SAMPLE_RAW_F64:
		if (raw->big)
			f64.u = ((uint64_t)get32(p, 1) << 32) | get32(p + 4, 1);
		else
			f64.u = get32(p, 0) | ((uint64_t)get32(p + 4, 0) << 32);
		return f64.d;
	case SAMPLE_RAW_ALAW:
		return ((double)alaw2lin(p[0]) - raw->offset) / raw->scale;
	case SAMPLE_RAW_ULAW:
		return ((double)ulaw2lin(p[0]) - raw->offset) / raw->scale;
	}
	return 0.0;
}

static inline void encode_one(const sample_raw_t *raw, uint8_t *p, double v, int *clipped)
{
	long c;
	uint32_t u;
	float f;
	union { uint64_t u; double d; } f64;

	switch (raw->type) {
	case SAMPLE_RAW_U8:
		p[0] = to_code(raw, v, 0, 255, 127, clipped);
		break;
	case SAMPLE_RAW_S8:
		p[0] = (uint8_t)(int8_t)to_code(raw, v, -128, 127, 127, clipped);
		break;
	case SAMPLE_RAW_S16:
		c = to_code(raw, v, -32768, 32767, 32767, clipped);
		if (raw->big) {
			p[0] = (uint16_t)c >> 8;
			p[1] = c;
		} else {
			p[0] = c;
			p[1] = (uint16_t)c >> 8;
		}
		break;
	case SAMPLE_RAW_S24:
		c = to_code(raw, v, -8388608, 8388607, 8388607, clipped);
		if (raw->big) {
			p[0] = c >> 16;
			p[1] = c >> 8;
			p[2] = c;
		} else {
			p[0] = c;
			p[1] = c >> 8;
			p[2] = c >> 16;
		}
		break;
	case SAMPLE_RAW_S24IN32:
		c = to_code(raw, v, -8388608, 8388607, 8388607, clipped);
		put32(p, (uint32_t)c, raw->big);
		break;
	case SAMPLE_RAW_S32:
		c = to_code(raw, v, -2147483648L, 2147483647L, 2147483647L, clipped);
		put32(p, (uint32_t)c, raw->big);
		break;
	case SAMPLE_RAW_F32:
		f = v;
		memcpy(&u, &f, sizeof(u));
		put32(p, u, raw->big);
		break;
	case SAMPLE_RAW_F64:
		f64.d = v;
		if (raw->big) {
			put32(p, f64.u >> 32, 1);
			put32(p + 4, f64.u, 1);
		} else {
			put32(p, f64.u, 0);
			put32(p + 4, f64.u >> 32, 0);
		}
		break;
	case SAMPLE_RAW_ALAW:
	case SAMPLE_RAW_ULAW:
		/* the linear 16 bit value, then companded */
		c = to_code(raw, v, -32768, 32767, 32767, clipped);
		p[0] = (raw->type == SAMPLE_RAW_ALAW) ? lin2alaw(c) : lin2ulaw(c);
		break;
	}
}

int sample_raw_encode_value(const sample_raw_t *raw, uint8_t *p, double v)
{
	int clipped = 0;

	encode_one(raw, p, v, &clipped);
	return clipped;
}

void sample_raw_decode(const sample_raw_t *raw, const uint8_t *data, sample_t **samples, int channels, int num)
{
	int bytes = sample_raw_bytes(raw->type), i, c;

	for (i = 0; i < num; i++) {
		for (c = 0; c < channels; c++) {
			samples[c][i] = sample_raw_decode_value(raw, data);
			data += bytes;
		}
	}
}

int sample_raw_encode(const sample_raw_t *raw, uint8_t *data, sample_t **samples, int channels, int num)
{
	int bytes = sample_raw_bytes(raw->type), clipped = 0, i, c;

	for (i = 0; i < num; i++) {
		for (c = 0; c < channels; c++) {
			encode_one(raw, data, samples[c][i], &clipped);
			data += bytes;
		}
	}
	return clipped;
}

void sample_raw_decode_float(const sample_raw_t *raw, const uint8_t *data, float *values, int num)
{
	int bytes = sample_raw_bytes(raw->type), i;

	for (i = 0; i < num; i++) {
		values[i] = sample_raw_decode_value(raw, data);
		data += bytes;
	}
}

int sample_raw_encode_float(const sample_raw_t *raw, uint8_t *data, const float *values, int num)
{
	int bytes = sample_raw_bytes(raw->type), clipped = 0, i;

	for (i = 0; i < num; i++) {
		encode_one(raw, data, values[i], &clipped);
		data += bytes;
	}
	return clipped;
}

void sample_dither_init(sample_dither_t *d, uint32_t seed, double lsb)
{
	d->state = (seed) ? seed : 0x12345678;
	d->lsb = lsb;
}

/* TPDF: two uniform values in [-0.5, 0.5) added, times 2 lsb gives +-lsb triangular */
static inline double dither_next(sample_dither_t *d)
{
	uint32_t x = d->state, a, b;

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	a = x;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	b = x;
	d->state = x;
	return ((double)a / 4294967296.0 + (double)b / 4294967296.0 - 1.0) * d->lsb;
}

int sample_to_int16(int16_t *out, const sample_t *in, int num, double scale, sample_dither_t *dither)
{
	int clipped = 0, i;

	if (dither && dither->lsb) {
		for (i = 0; i < num; i++)
			out[i] = sample_round_clip(in[i] * scale + dither_next(dither), -32768, 32767, &clipped);
	} else {
		for (i = 0; i < num; i++)
			out[i] = sample_round_clip(in[i] * scale, -32768, 32767, &clipped);
	}
	return clipped;
}

int sample_to_int32(int32_t *out, const sample_t *in, int num, double scale, int32_t lo, int32_t hi, sample_dither_t *dither)
{
	int clipped = 0, i;

	if (dither && dither->lsb) {
		for (i = 0; i < num; i++)
			out[i] = sample_round_clip(in[i] * scale + dither_next(dither), lo, hi, &clipped);
	} else {
		for (i = 0; i < num; i++)
			out[i] = sample_round_clip(in[i] * scale, lo, hi, &clipped);
	}
	return clipped;
}

int sample_raw_quantize(const sample_raw_t *raw, sample_t *samples, int num)
{
	uint8_t p[8];
	int clipped = 0, i;

	for (i = 0; i < num; i++) {
		encode_one(raw, p, samples[i], &clipped);
		samples[i] = sample_raw_decode_value(raw, p);
	}
	return clipped;
}
