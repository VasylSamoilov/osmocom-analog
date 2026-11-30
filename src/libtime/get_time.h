#include <time.h>

#include <sys/time.h>

/* The program's time of day (UTC): the wall clock, or the sample clock while it
 * runs (every sample from / to a file: the samples processed, from the file's
 * start time). Decoders and encoders take their times here, never time(NULL). */
double get_time(void);
void get_realtime(struct timespec *ts);
time_t get_time_t(void);		/* as time(NULL) */
void get_timeval(struct timeval *tv);	/* as gettimeofday() */

/* Sample clock: when every sample comes from and goes to a file, time is the
 * samples processed, not the wall clock, so a run is limited by the CPU and
 * gives the same result at any speed. */
void sample_clock_set_start(double seconds);
void sample_clock_start(void);
void sample_clock_advance(int samples, int samplerate);
int sample_clock_active(void);
