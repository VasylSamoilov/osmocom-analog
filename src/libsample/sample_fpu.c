/* Denormal numbers off for DSP threads, see sample_fpu.h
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
#include "sample_fpu.h"

#if defined(__x86_64__) || (defined(__i386__) && defined(__SSE__))
#include <xmmintrin.h>
#define MXCSR_FTZ	0x8000	/* flush to zero */
#define MXCSR_DAZ	0x0040	/* denormals are zero */
#endif

#define ARM_FZ		(1u << 24)	/* FPSCR / FPCR flush to zero */

void sample_fpu_denormals_off(void)
{
#if defined(__x86_64__) || (defined(__i386__) && defined(__SSE__))
	_mm_setcsr(_mm_getcsr() | MXCSR_FTZ | MXCSR_DAZ);
#elif defined(__aarch64__)
	uint64_t fpcr;

	__asm__ volatile("mrs %0, fpcr" : "=r" (fpcr));
	fpcr |= ARM_FZ;
	__asm__ volatile("msr fpcr, %0" : : "r" (fpcr));
#elif defined(__arm__) && defined(__ARM_FP)
	uint32_t fpscr;

	__asm__ volatile("vmrs %0, fpscr" : "=r" (fpscr));
	fpscr |= ARM_FZ;
	__asm__ volatile("vmsr fpscr, %0" : : "r" (fpscr));
#endif
}

int sample_fpu_denormals_are_off(void)
{
#if defined(__x86_64__) || (defined(__i386__) && defined(__SSE__))
	return (_mm_getcsr() & (MXCSR_FTZ | MXCSR_DAZ)) == (MXCSR_FTZ | MXCSR_DAZ);
#elif defined(__aarch64__)
	uint64_t fpcr;

	__asm__ volatile("mrs %0, fpcr" : "=r" (fpcr));
	return !!(fpcr & ARM_FZ);
#elif defined(__arm__) && defined(__ARM_FP)
	uint32_t fpscr;

	__asm__ volatile("vmrs %0, fpscr" : "=r" (fpscr));
	return !!(fpscr & ARM_FZ);
#else
	return 0;
#endif
}
