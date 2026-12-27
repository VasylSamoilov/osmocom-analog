/* The search for the next FM station: which frequencies are tried, and what counts as a station */

#ifndef STATION_SEARCH_H
#define STATION_SEARCH_H

#include <stddef.h>

typedef struct station_search {
	double	low, high;	/* the band, both ends included (Hz) */
	double	step;		/* the channels are at low + n * step (Hz) */
	double	min_cnr;	/* a station has at least this carrier to noise (dB) */
	int	down;		/* toward lower frequencies */
	/* set by station_search_start() */
	int	channels, index, tried;
	double	freq;		/* tried now (Hz) */
} station_search_t;

/* Begin beside a frequency; only the part of the band from first to last (Hz) can be received.
 * 0 or -EINVAL, the reason in why */
int station_search_start(station_search_t *s, double freq, double first, double last, char *why, size_t len);
/* The next channel in freq, after the end of the band from its other end; 0: all were tried */
int station_search_next(station_search_t *s);
/* What seconds of measuring tell: 1 a station, -1 none, 0 more is needed.
 * cnr (dB): not finite if there is no signal at all; offset (Hz): of the carrier from the channel */
int station_search_judge(const station_search_t *s, double seconds, double cnr, double offset);

#endif /* STATION_SEARCH_H */
