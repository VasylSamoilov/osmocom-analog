/* The sound of a client on its way to the phone (microphone.h)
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
#include <math.h>
#include "microphone.h"

#define FULL_SCALE	32768.0F	/* of a sample of 16 bits */

/* Take the oldest samples out */
static void remove_oldest(microphone_t *mic, int num)
{
	mic->len -= num;
	memmove(mic->spl, mic->spl + num, (size_t)mic->len * sizeof(mic->spl[0]));
}

void microphone_take(microphone_t *mic, const float *samples, int num, uint64_t lost)
{
	const int all = mic->len + num;
	const int drop = (all > MICROPHONE_MAX) ? all - MICROPHONE_TARGET : 0;
	const int old = (drop < mic->len) ? drop : mic->len;
	long value;
	int i;

	mic->dropped += lost + (unsigned long)drop;
	remove_oldest(mic, old);
	for (i = drop - old; i < num; i++) {
		value = lrintf(samples[i] * FULL_SCALE);
		mic->spl[mic->len++] = (int16_t)((value > INT16_MAX) ? INT16_MAX : value);
	}
}

void microphone_give(microphone_t *mic, int16_t *spl, int num, int held)
{
	int len = 0;

	if (mic->len >= MICROPHONE_TARGET || !held)
		mic->flowing = 1;
	if (mic->flowing) {
		len = (mic->len < num) ? mic->len : num;
		memcpy(spl, mic->spl, (size_t)len * sizeof(*spl));
		remove_oldest(mic, len);
		mic->flowing = held && len == num;
		mic->begun = held && (mic->begun || len);
	}
	memset(spl + len, 0, (size_t)(num - len) * sizeof(*spl));
	if (held && mic->begun)
		mic->filled += (unsigned long)(num - len);
}
