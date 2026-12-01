/* AM carrier squelch for two-way radio (and AM in general), on the control API pattern
 * (docs/TODO.md LIB-19).
 *
 * The carrier's power (the channel's I/Q low-passed to 100 Hz around its centre: the carrier,
 * not the sidebands) against the noise beside the channel: the quietest of up to four 1 kHz
 * wide bands just outside the audio band (+-(-B + 1 kHz), +-(-B + 3 kHz)), as a density over
 * the channel (2 x -B). That carrier-to-noise ratio (dB) opens the squelch at open_db (30 ms
 * above) and closes it below close_db (60 ms), as the FM noise squelch (libfmsql). A neighbour
 * in all the bands makes the noise read high: the squelch opens later, never earlier. No input
 * (I/Q of zeros) is closed at once.
 *
 * Input: the channel's I/Q (interleaved, at the signal rate, the carrier at 0 Hz). Single thread.
 */

#ifndef _AMSQL_H
#define _AMSQL_H

#include "../libsample/sample.h"
#include "../libfilter/iir_filter.h"
#include "../libsettings/settings.h"

enum amsql_mode {
	AMSQL_OFF,
	AMSQL_CARRIER,
};

typedef struct amsql_cfg {
	int		mode;		/* enum amsql_mode */
	double		open_db;	/* opens at this carrier-to-noise in the channel (dB) */
	double		close_db;	/* closes below this (dB), at most open_db */
} amsql_cfg_t;

extern const setting_t amsql_settings[];

typedef struct amsql_status {
	unsigned long	seq;		/* change counter */
	int		open;
	double		cnr_db;		/* the estimate now (the last window) */
	int		bands;		/* noise bands in use (0: none fit, the squelch cannot work) */
	unsigned long	opens;		/* counter */
} amsql_status_t;

#define AMSQL_BANDS	4
#define AMSQL_WINDOW	4	/* 5 ms blocks averaged (20 ms) */

typedef struct amsql {
	double		fs, bw;
	amsql_cfg_t	cfg;
	amsql_status_t	st;
	iir_filter_t	car_i, car_q;			/* the carrier: low-pass 100 Hz */
	iir_filter_t	nb_i[AMSQL_BANDS], nb_q[AMSQL_BANDS];	/* each noise band: low-pass 500 Hz after its mixer */
	double		nb_f[AMSQL_BANDS];		/* their centres (Hz) */
	double		nb_ph[AMSQL_BANDS];
	double		nb_enbw;			/* a band's noise bandwidth (Hz) */
	double		nb_avg[AMSQL_BANDS];		/* each band's power, averaged */
	double		car_ref;			/* while open: the carrier's power, averaged */
	int		blk_len, blk_n;
	double		blk_car, blk_nb[AMSQL_BANDS], blk_iq;
	double		win_car[AMSQL_WINDOW];
	int		win_pos, win_n;
	double		above_s, below_s;
	sample_t	*buf;
	int		buf_size;
} amsql_t;

void amsql_cfg_defaults(amsql_cfg_t *c);
int amsql_cfg_check(const amsql_cfg_t *c, const char **bad);
/* fs: the signal rate; audio_bw: -B (the sidebands' extent); -EINVAL if no noise band fits */
int amsql_init(amsql_t *s, double fs, double audio_bw);
void amsql_exit(amsql_t *s);
int amsql_apply(amsql_t *s, const amsql_cfg_t *c);
void amsql_get_cfg(const amsql_t *s, amsql_cfg_t *c);
void amsql_get_status(const amsql_t *s, amsql_status_t *st);
void amsql_reset(amsql_t *s);
void amsql_reset_counters(amsql_t *s);
void amsql_process(amsql_t *s, const float *iq, int n);

#endif
