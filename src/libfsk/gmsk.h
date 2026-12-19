#ifndef _GMSK_H
#define _GMSK_H

#include <stdint.h>
#include "../libsample/sample.h"

/* GMSK: the NRZ bits (+1, -1) through a Gaussian low-pass filter drive the FM deviation.
 *
 * The frequency pulse of a bit is a rectangle of one bit convolved with a Gaussian of the given BT,
 * cut to GMSK_SPAN_SYMBOLS bits and normalised so that a long run gives exactly the deviation.
 * Each bit gives one bit length of samples, delayed by 2 bits: the last bits of a frame come out
 * with the next frame or with the carrier (level 0 through the same filter). The bit clock and the
 * level on the air are continuous; a bit after carrier starts at the next sample. */

#define GMSK_SPAN_SYMBOLS	5
#define GMSK_TABLE_STEPS	256	/* pulse table entries per bit, linearly interpolated */

typedef struct gmsk_mod {
	double		deviation;		/* the level of a long run, times the polarity */
	double		symbol_samples;		/* samples per bit */
	double		step;			/* phase step per sample, in bits */
	double		phase;			/* position of the next sample in the newest bit, 0..1 */
	double		history[GMSK_SPAN_SYMBOLS]; /* the last bits, newest first: +1, -1, or 0 for carrier */
	int		active;			/* bits in the history that are not carrier */
	double		pulse[GMSK_SPAN_SYMBOLS * GMSK_TABLE_STEPS + 1]; /* by the time since the start of a bit */
} gmsk_mod_t;

void gmsk_mod_init(gmsk_mod_t *mod, int samplerate, double symbol_rate, double bt, double deviation, double polarity);
int gmsk_mod_bit(gmsk_mod_t *mod, int bit, sample_t *spl);
void gmsk_mod_carrier(gmsk_mod_t *mod, sample_t *spl, int count);

#endif /* _GMSK_H */
