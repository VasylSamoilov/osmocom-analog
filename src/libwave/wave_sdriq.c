/* SDRangel .sdriq files (sdrbase/dsp/filerecord.h): a 32 byte header, then I/Q
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Header, little endian, packed: sample rate (u32), centre frequency in Hz (u64),
 * start time in ms since 1970 (u64), sample size (u32: 16 = I/Q as int16,
 * 24 = I/Q as int32 with 24 bit values), filler (u32), CRC-32 of the 28 bytes
 * before it (u32, as boost::crc_32_type).
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <pthread.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "wave.h"
#include "wave_int.h"

static uint32_t crc32(const uint8_t *p, int len)
{
	uint32_t crc = 0xffffffff;
	int i, b;

	for (i = 0; i < len; i++) {
		crc ^= p[i];
		for (b = 0; b < 8; b++)
			crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320 : 0);
	}
	return crc ^ 0xffffffff;
}

int sdriq_check(const uint8_t *h)
{
	uint32_t size = get32(h + 20, 0);

	return crc32(h, 28) == get32(h + 28, 0) && (size == 16 || size == 24) && get32(h, 0) > 0;
}

int sdriq_parse(FILE *fp, const uint8_t *h, struct wave_format *f)
{
	uint64_t rest;

	memset(f, 0, sizeof(*f));
	f->container = WAVE_C_SDRIQ;
	f->samplerate = get32(h, 0);
	f->centre_freq = (double)get64(h + 4, 0);
	f->start_time = (double)get64(h + 12, 0) / 1000.0;
	f->encoding = (get32(h + 20, 0) == 16) ? WAVE_ENC_PCM_16 : WAVE_ENC_PCM_24IN32;
	f->bytes = wave_encoding_bytes(f->encoding);
	f->channels = 2;
	f->frame = f->bytes * 2;
	rest = wave_file_rest(fp);
	f->frames = (rest == WAVE_FRAMES_UNKNOWN) ? WAVE_FRAMES_UNKNOWN : rest / f->frame;
	return 0;
}

void sdriq_header(uint8_t *h, int samplerate, double centre_freq, double start_time, int bits)
{
	memset(h, 0, SDRIQ_HEADER);
	put32(h, samplerate, 0);
	put64(h + 4, (centre_freq > 0) ? (uint64_t)(centre_freq + 0.5) : 0, 0);
	put64(h + 12, (uint64_t)(start_time * 1000.0 + 0.5), 0);
	put32(h + 20, bits, 0);
	put32(h + 28, crc32(h, 28), 0);
}
