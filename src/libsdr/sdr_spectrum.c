/* The spectrum of the received samples (sdr_spectrum.h)
 *
 * A frame is the mean power of up to 16 windowed transforms that are spread evenly over its time.
 */

#include <string.h>
#include <errno.h>
#include <math.h>
#include "../libfft/fft.h"
#include "sdr_spectrum.h"

#define BINS		SDR_SPECTRUM_BINS
#define LOG2_BINS	10
#define BLOCKS_MAX	16
#define FLOOR		1e-20	/* -200 dB instead of no power at all */

int sdr_spectrum_init(sdr_spectrum_t *s, int rate)
{
	double sum = 0.0;
	int i;

	memset(s, 0, sizeof(*s));
	if (rate / SDR_SPECTRUM_RATE < BINS)
		return -EINVAL;
	s->rate = rate;
	s->blocks = rate / SDR_SPECTRUM_RATE / BINS;
	if (s->blocks > BLOCKS_MAX)
		s->blocks = BLOCKS_MAX;
	/* Hann; fft_process() divides by the number of samples, a carrier becomes 1 */
	for (i = 0; i < BINS; i++)
		sum += s->window[i] = 0.5 - 0.5 * cos(2.0 * M_PI * i / BINS);
	for (i = 0; i < BINS; i++)
		s->window[i] *= BINS / sum;
	return 0;
}

void sdr_spectrum_reset(sdr_spectrum_t *s)
{
	s->frame = s->pos = 0;
	s->block = s->fill = 0;
	memset(s->power, 0, sizeof(s->power));
}

static void transform(sdr_spectrum_t *s)
{
	int k;

	fft_process(1, LOG2_BINS, s->i, s->q);
	for (k = 0; k < BINS; k++)
		s->power[(k + BINS / 2) % BINS] += s->i[k] * s->i[k] + s->q[k] * s->q[k];
	s->fill = 0;
	s->block++;
}

int sdr_spectrum_feed(sdr_spectrum_t *s, const float *iq, int num, int *used)
{
	/* a rate that is no multiple of the frames: some are one sample longer */
	const uint64_t length = (s->frame + 1) * s->rate / SDR_SPECTRUM_RATE - s->frame * s->rate / SDR_SPECTRUM_RATE;
	uint64_t start;
	int n, i, done = 0;

	while (done < num && s->pos < length) {
		start = (s->block < s->blocks) ? s->block * (length / s->blocks) : length;
		if (s->pos < start) {
			n = (start - s->pos < (uint64_t)(num - done)) ? (int)(start - s->pos) : num - done;
		} else {
			n = (BINS - s->fill < num - done) ? BINS - s->fill : num - done;
			for (i = 0; i < n; i++) {
				s->i[s->fill + i] = iq[2 * (done + i)] * s->window[s->fill + i];
				s->q[s->fill + i] = iq[2 * (done + i) + 1] * s->window[s->fill + i];
			}
			s->fill += n;
			if (s->fill == BINS)
				transform(s);
		}
		s->pos += n;
		done += n;
	}
	*used = done;
	if (s->pos < length)
		return 0;
	for (i = 0; i < BINS; i++)
		s->level[i] = 10.0 * log10(s->power[i] / s->blocks + FLOOR);
	memset(s->power, 0, sizeof(s->power));
	s->frame++;
	s->pos = 0;
	s->block = 0;
	return 1;
}
