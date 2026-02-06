/* Multifrequency tones: several tones at the same time, sent and received */

#ifndef _LIB_MF_H
#define _LIB_MF_H

#include "../libfilter/iir_filter.h"

struct mf_mod_tone {
	double rot;
	double phase;
	double amplitude;
};

typedef struct mf_mod {
	int tones;
	struct mf_mod_tone tone[0];
} mf_mod_t;

struct mf_demod_tone {
	double rot;
	double phase;
	iir_filter_t lp[2];
};

typedef struct mf_demod {
	int tones;
	struct mf_demod_tone tone[0];
} mf_demod_t;

/* fast math: sine from a table. Before the others, 0 or -ENOMEM */
int mf_init(int _fast_math);
void mf_exit(void);
/* freq (Hz) and amplitude of each tone */
mf_mod_t *mf_mod_init(double samplerate, int tones, double *freq, double *amplitude);
void mf_mod_exit(mf_mod_t *mod);
/* mask: for each sample the tones that are on, bit 0 is the first; transparent: add to the samples */
void mf_mod(mf_mod_t *mod, uint32_t *mask, sample_t *samples, int length, int transparent);
/* width: of the lowpass around each tone (Hz) */
mf_demod_t *mf_demod_init(double samplerate, int tones, double *freq, double *width);
void mf_demod_exit(mf_demod_t *demod);
/* levels_squared: for each tone the square of its amplitude at each sample */
void mf_demod(mf_demod_t *demod, sample_t *samples, int length, sample_t **levels_squared);

#endif /* _LIB_MF_H */
