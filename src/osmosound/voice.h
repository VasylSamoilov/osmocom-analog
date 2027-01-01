/* One sound on its way to an output: its rate becomes that of the device, its clock that of the device
 *
 * The samples go through a resampler between the two nominal rates and through one that follows the drift between
 * the clocks, into a buffer. The device takes them from there; the length of the buffer steers the second one.
 */

#ifndef _VOICE_H
#define _VOICE_H

#include "../libchannels/asrc.h"
#include "../libchannels/resamp.h"

#define VOICE_MAX	0.300	/* a longer buffer is cut to the target (s) */
#define VOICE_SETTLE	1.0	/* the length of the buffer that is held is its mean of this time (s) */
#define VOICE_PAUSE	0.020	/* the output has stood still when it took so much less than the time that has passed (s) */
#define VOICE_PART	0.020	/* so much can come at once, the buffer may be longer by it (s) */
#define VOICE_CHANNELS	2	/* inside; a sound with one channel goes to both */

typedef struct voice {
	int		rate, channels;		/* of the samples given */
	int		out_rate;
	resamp_t	resamp;			/* the two channels are its complex signal */
	int		has_resamp;
	asrc_t		asrc;
	sample_t	*part[VOICE_CHANNELS], *paced[VOICE_CHANNELS];
	int		part_max, paced_max;
	sample_t	*ring[VOICE_CHANNELS];
	int		size, at, fill;		/* samples of the ring, the oldest one, how many */
	int		target, max;		/* samples */
	int		flowing;		/* the target was reached, the buffer has not run empty since */
	double		mixed;			/* time of the last samples taken (s) */
	double		since, sum;		/* the second in which the mean is taken: its begin (s), the lengths of the buffer added up */
	int		counted;		/* of them; -1: the mean is taken, the clock is followed */
	double		gain;			/* of the last sample taken */
	double		peak;			/* of the samples taken since it was read */
	unsigned long	gaps, cut;		/* times that the buffer ran empty; samples cut off */
} voice_t;

/* 0, -EINVAL: rates or channels that are not possible, -ENOMEM. target: length of the buffer (s) */
int voice_open(voice_t *voice, int rate, int channels, int out_rate, double target);
void voice_close(voice_t *voice);
/* Frames of the sound, one float per channel, 1 is full scale */
void voice_give(voice_t *voice, const float *frames, int count);
/* Add so many samples to the output, with a level that moves from that of the last call to gain; now: a clock (s) */
void voice_mix(voice_t *voice, sample_t *const *out, int count, double gain, double now);
/* The clock of the output against that of the sound, ppm */
double voice_ppm(const voice_t *voice);

#endif /* _VOICE_H */
