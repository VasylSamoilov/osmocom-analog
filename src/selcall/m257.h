/* Selective calling: maritime selective calling (ITU-R M.257-3) */

#ifndef SELCALL_M257_H
#define SELCALL_M257_H

#include "tone.h"

/* M.257-3 Annex 1 */
#define M257_CALL_INTERVAL	0.900	/* 1.1.10: between the call and its repetition */
#define M257_INFO_INTERVAL	0.350	/* 2.4, Fig. 2 */
#define M257_LEAD		1.000	/* Fig. 1, 2: before the code */
#define M257_ALL_SHIPS_PULSE	0.017	/* 3: 17 +-1 ms, gap at most 1 ms */
#define M257_ALL_SHIPS_TIME	5.0	/* 3: at least 5 s */

/* the tones: Table 1, 0-9 and the figure repetition (CCIR's) */
extern const double m257_freq[11];

/* RX of the all ships call: the 11 tones in turn, 17 ms each; in a 200 ms
 * window (Fig. 3: one turn) each holds about an eleventh of the energy */
#define M257_AS_WINDOW		1600	/* 200 ms at 8 kHz */
#define M257_AS_HOP		400	/* 50 ms */
typedef struct m257_all_ships {
	double		cosw[11], sinw[11];
	float		buf[M257_AS_WINDOW];
	int		pos, fill, hop_count;
	int		steps;			/* steps in a row that look like it */
	int		miss;			/* steps in a row that do not */
	int		reported;
	void		(*report)(void *priv, double seconds, int end);
	void		*priv;
} m257_all_ships_t;

void m257_all_ships_init(m257_all_ships_t *as, void (*report)(void *priv, double seconds, int end), void *priv);
void m257_all_ships_process(m257_all_ships_t *as, const float *samples, int length);

#endif
