/* The sound devices of the computer, and an output that is open (ALSA) */

#ifndef _CARD_H
#define _CARD_H

#include "../libsample/sample.h"

#define CARD_NAME	64		/* bytes of the name of a device */
#define CARD_CHANNELS	2		/* that are given and taken */

typedef struct card_info {
	char	id[CARD_NAME];		/* in the addresses of this program: letters, digits, '-' and '_' */
	char	device[CARD_NAME];	/* the name for ALSA */
	char	name[120];		/* for people */
	int	plays, records;
} card_info_t;

/* Call for each device of the computer; "default" is the first one */
void card_list(void (*give)(void *arg, const card_info_t *info), void *arg);
/* The id of a device that was named by the user */
void card_make_id(char *id, size_t len, const char *device);

/* A device that is open, in one direction. A call of ALSA may wait for a sound server without an end, so a thread of its own makes
 * all of them. All that is shared is used under one lock: the program holds it except while it sleeps. */
enum card_state { CARD_OPENS, CARD_RUNS, CARD_ENDED };

/* Called with the lock held. An output has fill: write so many samples; an input has take: frames that came. */
typedef struct card_user {
	void	(*fill)(void *arg, sample_t *const *samples, long count);
	void	(*take)(void *arg, const float *frames, int channels, long count);
	void	*arg;
} card_user_t;

typedef struct card {
	char		device[CARD_NAME];
	int		rate_asked;
	card_user_t	user;
	int		quit;		/* asked to end */
	enum card_state	state;
	char		why[160];	/* it has ended by itself */
	int		rate, channels;
	int		unpaced;	/* it takes or gives all at once and has no clock: that of the computer is used */
	unsigned long	underruns;	/* of an input: overruns */
} card_t;

void card_lock(void);
void card_unlock(void);
/* Begin to open it. rate: 0 = 48000, or what the device has next to it. NULL: no memory or thread */
card_t *card_start(const char *device, int rate, const card_user_t *user);
/* Only in the state CARD_ENDED */
void card_free(card_t *card);

#endif /* _CARD_H */
