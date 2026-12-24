/* The spectrum of the received samples, for a stream on the control socket */

#ifndef SDR_SPECTRUM_H
#define SDR_SPECTRUM_H

#include <stdint.h>

#define SDR_SPECTRUM_BINS	1024	/* from -rate/2 on; the middle one is the centre */
#define SDR_SPECTRUM_RATE	10	/* frames per second of samples */

typedef struct sdr_spectrum {
	int		rate;
	uint64_t	frame, pos;		/* the frame, and the sample in it */
	int		block, blocks;		/* transforms done and to do in it */
	int		fill;
	double		window[SDR_SPECTRUM_BINS];
	double		i[SDR_SPECTRUM_BINS], q[SDR_SPECTRUM_BINS];
	double		power[SDR_SPECTRUM_BINS];
	float		level[SDR_SPECTRUM_BINS];	/* the frame that is done (dB, 0: a carrier at full scale) */
} sdr_spectrum_t;

/* 0, -EINVAL: the rate is too low */
int sdr_spectrum_init(sdr_spectrum_t *s, int rate);
/* The next samples begin a new frame */
void sdr_spectrum_reset(sdr_spectrum_t *s);
/* Take samples until a frame is done: returns 1, else 0; used: those taken */
int sdr_spectrum_feed(sdr_spectrum_t *s, const float *iq, int num, int *used);

#endif /* SDR_SPECTRUM_H */
