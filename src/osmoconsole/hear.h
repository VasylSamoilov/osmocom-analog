/* What the user has asked osmo-sound for (hear.c) */

#ifndef _OSMOCONSOLE_HEAR_H
#define _OSMOCONSOLE_HEAR_H

#define HEAR_STREAMS	2		/* at once: both sides of a call */
#define HEAR_ADDR	256

typedef struct hear {
	char		program[200];	/* whose streams wait until osmo-sound runs, "": none do */
	char		streams[HEAR_STREAMS][HEAR_ADDR];
	int		count;
	int		sends;		/* a microphone is sent to the stream */
	double		since;		/* (s, monotonic clock) */
	long		pid;		/* of the osmo-sound whose events were read, 0: none runs */
	unsigned long	last_event;
	char		told[200];	/* the last fault of a device that was told */
} hear_t;

#endif /* _OSMOCONSOLE_HEAR_H */
