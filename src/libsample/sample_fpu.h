/* Denormal numbers off for DSP threads
 *
 * A filter whose input stops (digital silence after a file ends, a muted
 * device) lets its state decay into denormal (subnormal) doubles; every
 * multiply with them is many times slower (osmoradio RX: 10x, it falls
 * behind real time). sample_fpu_denormals_off() makes the FPU flush them to
 * zero: x86 SSE MXCSR flush-to-zero and denormals-are-zero, ARM/AArch64
 * FPSCR/FPCR FZ; a no-op elsewhere. The setting is per thread: each DSP
 * thread calls it (once, at its start). A new thread starts with the
 * setting of the thread that created it (Linux/glibc: pthread_create copies
 * the creator's FPU state), so calling it in main() before the threads are
 * created covers them, too.
 */

void sample_fpu_denormals_off(void);
/* 1 if the calling thread flushes denormals (as set above), 0 if not or not known */
int sample_fpu_denormals_are_off(void);
