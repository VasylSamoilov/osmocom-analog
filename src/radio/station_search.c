/* The search for the next FM station: which frequencies are tried, and what counts as a station */

#include <stdio.h>
#include <math.h>
#include <errno.h>
#include "station_search.h"

#define EARLY_S		0.1	/* a clearly empty channel is left after this time */
#define EARLY_CNR	10.0	/* clearly empty: so far below min_cnr (dB) */
#define MEASURE_S	0.35
#define OFFSET_MAX	50000.0	/* a carrier farther off belongs to another channel (Hz), or half a step if that is less */

int station_search_start(station_search_t *s, double freq, double first, double last, char *why, size_t len)
{
	double at;

	if (!(s->step > 0.0) || s->high < s->low) {
		snprintf(why, len, "high is below low");
		return -EINVAL;
	}
	if (first > s->low)
		s->low += ceil((first - s->low) / s->step - 1e-6) * s->step;
	if (last < s->high)
		s->high = last;
	if (s->high < s->low) {
		snprintf(why, len, "the receiver cannot be tuned to this band");
		return -EINVAL;
	}
	s->channels = (int)floor((s->high - s->low) / s->step + 1e-6) + 1;
	s->tried = 0;
	at = (freq - s->low) / s->step;
	/* the channel before the first one to try, from outside of the band its end */
	s->index = s->down ? (int)ceil(fmin(at, s->channels) - 1e-3) : (int)floor(fmax(at, -1.0) + 1e-3);
	return 0;
}

int station_search_next(station_search_t *s)
{
	if (s->tried == s->channels)
		return 0;
	s->tried++;
	s->index += s->down ? -1 : 1;
	if (s->index < 0)
		s->index = s->channels - 1;
	if (s->index >= s->channels)
		s->index = 0;
	s->freq = s->low + s->index * s->step;
	return 1;
}

int station_search_judge(const station_search_t *s, double seconds, double cnr, double offset)
{
	double offset_max = fmin(OFFSET_MAX, s->step / 2.0);

	if (seconds < EARLY_S)
		return 0;
	if (!isfinite(cnr) || cnr < s->min_cnr - EARLY_CNR || fabs(offset) > 2.0 * offset_max)
		return -1;
	if (seconds < MEASURE_S)
		return 0;
	return (cnr >= s->min_cnr && fabs(offset) < offset_max) ? 1 : -1;
}
