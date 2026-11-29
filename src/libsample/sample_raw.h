/* Raw sample formats (headerless files and pipes, and the samples inside libwave's containers)
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * The values of a sample are interleaved: IQ as I, Q; stereo as L, R.
 * Multi byte values are little endian, or big endian with 'big' set. Full
 * scale is 1.0 (as libwave at max_deviation 1.0 and libsdr's IQ). An integer
 * code c is the value (c - offset) / scale; G.711 codes are first expanded
 * to their 16 bit linear value (ITU-T G.711, G.191 reference), which is then c.
 * The defaults (sample_raw_init()): full scale 2^(n-1) as sox, ffmpeg and UHD,
 * so a change of width is an exact shift:
 *
 *   u8   (RTL, cu8):        offset 127.4, scale 128, as libsdr's rtl.c
 *                           (SoapyRTLSDR); 0 -> -0.9953, 255 -> +1.0109.
 *                           A device convention: set offset and scale per
 *                           device. WAV/sox 8 bit: offset 128, scale 128
 *                           (SAMPLE_RAW_U8_WAV_*), as libwave reads and writes it
 *   s8   (HackRF, cs8):     scale 128 (GNU Radio, HackRF)
 *   s16  (UHD sc16, cs16):  scale 32768
 *   s24:                    scale 8388608, 3 bytes
 *   s24in32 (SDRangel 24 bit .sdriq): scale 8388608, in 4 bytes
 *   s32:                    scale 2147483648
 *   f32, f64:               IEEE 754 as is (no offset, no scale)
 *   alaw, ulaw:             the linear 16 bit value, scale 32768
 *
 * The u8 and s8 defaults are the drivers' conventions, not measured on the
 * devices (to be measured later).
 *
 * To integers, two rules:
 *  - nearest (default): round to the nearest code (half away from zero),
 *    clipped to the code range (u8 0 .. 255, s8 -128 .. 127, s16 -32768 ..
 *    32767, ...). With an offset and a scale that map codes to distinct values
 *    (|scale| >= 1) every code converts back to itself.
 *  - trunc: v * scale truncated toward zero, clipped to +-(2^(n-1)-1), then the
 *    offset (rounded) added. Only for the legacy preset.
 * f32 and f64 are not clipped. NaN gives the middle code (0), counted as clipped.
 *
 * Legacy preset (sample_raw_init_legacy16()): s16, scale 32767, trunc. What
 * libwave has always read and written for 16 bit PCM WAV, bit identical; used
 * by wave_create_record(), wave_create_playback() and the _opts functions with
 * legacy16 set (libsdr's and libmobile's IQ files), for 16 bit PCM WAV only.
 */

#ifndef _SAMPLE_RAW_H
#define _SAMPLE_RAW_H

#include <stdint.h>
#include <math.h>
#include "sample.h"

enum sample_raw_type {
	SAMPLE_RAW_U8 = 0,
	SAMPLE_RAW_S8,
	SAMPLE_RAW_S16,
	SAMPLE_RAW_F32,
	SAMPLE_RAW_S24,
	SAMPLE_RAW_S24IN32,
	SAMPLE_RAW_S32,
	SAMPLE_RAW_F64,
	SAMPLE_RAW_ALAW,
	SAMPLE_RAW_ULAW,
};

#define SAMPLE_RAW_U8_OFFSET	127.4	/* as libsdr's rtl.c */
#define SAMPLE_RAW_U8_SCALE	128.0
#define SAMPLE_RAW_U8_WAV_OFFSET 128.0	/* WAV and sox */
#define SAMPLE_RAW_U8_WAV_SCALE	128.0
#define SAMPLE_RAW_S8_SCALE	128.0
#define SAMPLE_RAW_S16_SCALE	32768.0
#define SAMPLE_RAW_S24_SCALE	8388608.0
#define SAMPLE_RAW_S32_SCALE	2147483648.0
#define SAMPLE_RAW_S16_LEGACY_SCALE 32767.0	/* libwave's 16 bit WAV, always */

typedef struct sample_raw {
	enum sample_raw_type type;
	double		offset;		/* the code of 0.0 (integer types) */
	double		scale;		/* codes per 1.0 (integer types) */
	int		big;		/* big endian */
	int		trunc;		/* to integers by libwave's rule (see above) */
} sample_raw_t;

/* "cu8", "cs8", "cs16", "cf32" (IQ: iq = 1), "s16", "f32" (audio: iq = 0);
 * 0, or -EINVAL for another name */
int sample_raw_parse(const char *name, enum sample_raw_type *type, int *iq);
/* any type: [c]u8, [c]s8, [c]s16, [c]s24, [c]s24in32, [c]s32, [c]f32, [c]f64, alaw, ulaw
 * ('c': IQ), multi byte ones with "le" or "be" after, optionally with '_' ("cs16be", "cf32_le");
 * raw is set to the type's defaults and the byte order; 0, or -EINVAL */
int sample_raw_parse_name(const char *name, sample_raw_t *raw, int *iq);
/* the name of a type ("cs16", or "s16" with iq = 0) */
const char *sample_raw_name(enum sample_raw_type type, int iq);
/* bytes of one value */
int sample_raw_bytes(enum sample_raw_type type);
/* the type with its default offset and scale, little endian, nearest */
void sample_raw_init(sample_raw_t *raw, enum sample_raw_type type);
/* s16, scale 32767, truncated: libwave's 16 bit PCM WAV as it has always been (little endian) */
void sample_raw_init_legacy16(sample_raw_t *raw);

/* num samples of channels interleaved values <-> one array per channel;
 * encode returns the number of values clipped */
void sample_raw_decode(const sample_raw_t *raw, const uint8_t *data, sample_t **samples, int channels, int num);
int sample_raw_encode(const sample_raw_t *raw, uint8_t *data, sample_t **samples, int channels, int num);
/* num values <-> interleaved float (libsdr's band IQ: I, Q, I, Q ...) */
void sample_raw_decode_float(const sample_raw_t *raw, const uint8_t *data, float *values, int num);
int sample_raw_encode_float(const sample_raw_t *raw, uint8_t *data, const float *values, int num);
/* one value; encode returns 1 if clipped */
double sample_raw_decode_value(const sample_raw_t *raw, const uint8_t *p);
int sample_raw_encode_value(const sample_raw_t *raw, uint8_t *p, double v);
/* the values as the type would give them back (rounded and clipped to its
 * codes, f32: to single precision), in place; returns the number clipped */
int sample_raw_quantize(const sample_raw_t *raw, sample_t *samples, int num);

/*
 * The one conversion of samples to integers (for every place in the tree): v * scale to the nearest
 * integer (half away from zero), clipped to [lo, hi], clips counted. Standard scale: 2^(n-1)
 * (32768 for int16). NaN gives the middle code (0 for signed), counted. Optional TPDF dither: never for
 * IQ or data.
 */
typedef struct sample_dither {
	uint32_t	state;		/* PRNG (xorshift32), per instance */
	double		lsb;		/* TPDF amplitude in codes (+-lsb, triangular), 0 = off */
} sample_dither_t;
void sample_dither_init(sample_dither_t *d, uint32_t seed, double lsb);

static inline long sample_round_clip(double v, long lo, long hi, int *clipped)
{
	long r;

	if (v != v) {
		(*clipped)++;
		return (lo + hi + 1) / 2;	/* the middle code */
	}
	if (v <= (double)lo - 0.5) {
		if (v < (double)lo - 0.5)
			(*clipped)++;
		return lo;
	}
	if (v >= (double)hi + 0.5) {
		(*clipped)++;
		return hi;
	}
	r = lround(v);
	return (r > hi) ? hi : r;
}

/* num values * scale to int16 [-32768, 32767] / int32 [lo, hi]; dither NULL: none; returns the number clipped */
int sample_to_int16(int16_t *out, const sample_t *in, int num, double scale, sample_dither_t *dither);
int sample_to_int32(int32_t *out, const sample_t *in, int num, double scale, int32_t lo, int32_t hi, sample_dither_t *dither);

#endif /* _SAMPLE_RAW_H */
