/* The sound of a client on its way to the phone: a buffer between the client's clock and the one of the packets
 *
 * The sound begins when the target is reached, so a client may be late by this time. If the buffer runs empty,
 * silence is given until the target is reached again. If it gets longer than the highest length, the oldest
 * samples go, down to the target.
 */

#ifndef _MICROPHONE_H
#define _MICROPHONE_H

#include <stdint.h>

/* samples at 8000 per second */
#define MICROPHONE_TARGET	480	/* 60 ms: two parts of 20 ms from the client, and one packet */
#define MICROPHONE_MAX		960	/* 120 ms: a client that was late by the target may send all of it at once */

typedef struct microphone {
	int16_t		spl[MICROPHONE_MAX];
	int		len;
	int		flowing;		/* the target was reached, the buffer has not run empty since */
	int		begun;			/* there was sound of this client */
	unsigned long	dropped, filled;	/* samples left out, samples of silence in place of missing ones */
} microphone_t;

/* num: MICROPHONE_MAX at most, values of -1..1; lost: samples before them that were left out already */
void microphone_take(microphone_t *mic, const float *samples, int num, uint64_t lost);
/* The next samples for the phone. held: a client still sends; without it the rest is given without waiting for more. */
void microphone_give(microphone_t *mic, int16_t *spl, int num, int held);

#endif /* _MICROPHONE_H */
