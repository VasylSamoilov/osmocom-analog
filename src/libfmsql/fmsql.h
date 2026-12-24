/* FM noise squelch for two-way radio (ANSI/TIA-603-E 3.1.13 - 3.1.16), on the control API
 * pattern (docs/TODO.md LIB-19).
 *
 * The discriminator's noise above the audio band falls as a carrier comes up: its power in a
 * band between the transmitters' audio edge (-B + 800 Hz) and the flat part of the channel
 * filter, with the FM noise shape (density ~ f^2) carried down to the audio band (300 Hz .. -B),
 * gives the audio's noise; against the standard test modulation (1 kHz at 60 % of the rated
 * deviation) that is the SINAD the receiver would show. The squelch opens at open_db and closes
 * below close_db (the hysteresis), so the thresholds are in the standard's own unit:
 *   threshold squelch opens below 8 dB SINAD, the tight one above 15 dB, a preset one below
 *   12 dB (3.1.13); attack <= 150 ms (3.1.15), closing <= 250 ms (3.1.16); modulation at the
 *   rated deviation must not close it (squelch blocking, 3.1.14).
 * No input (I/Q of zeros: an SDR's gap, a transmitter keyed off into a file) is no signal:
 * closed, whatever the discriminator says.
 *
 * Input: the discriminator in units of the rated deviation (before de-emphasis) and the I/Q
 * the discriminator was fed (for its power), at the signal rate. Single thread.
 */

#ifndef _FMSQL_H
#define _FMSQL_H

#include "../libsample/sample.h"
#include "../libfilter/iir_filter.h"
#include "../libsettings/settings.h"

enum fmsql_mode {
	FMSQL_OFF,
	FMSQL_NOISE,
};

typedef struct fmsql_cfg {
	int		mode;		/* enum fmsql_mode */
	double		open_db;	/* opens at this SINAD (dB) */
	double		close_db;	/* closes below this SINAD (dB), at most open_db */
} fmsql_cfg_t;

extern const setting_t fmsql_settings[];

typedef struct fmsql_status {
	unsigned long	seq;		/* change counter */
	int		open;
	double		sinad_db;	/* the estimate now (the last window) */
	double		band_lo, band_hi; /* the noise band in use (Hz) */
	unsigned long	opens;		/* counter */
} fmsql_status_t;

#define FMSQL_BLOCK_S	0.005	/* the power per 5 ms ... */
#define FMSQL_WINDOW	4	/* ... averaged over 4 blocks (20 ms) */

typedef struct fmsql {
	double		fs;
	fmsql_cfg_t	cfg;
	fmsql_status_t	st;
	iir_filter_t	hp, lp;
	double		audio_bw;
	double		k_audio;	/* the audio band's noise per noise band power (the f^2 shape) */
	double		s_ref;		/* the standard test modulation's power (deviation units) */
	int		blk_len, blk_n;
	double		blk_sum, blk_iq;
	double		win[FMSQL_WINDOW];
	int		win_pos, win_n;
	double		above_s, below_s;	/* how long above open / below close */
	sample_t	*buf;
	int		buf_size;
} fmsql_t;

void fmsql_cfg_defaults(fmsql_cfg_t *c);
int fmsql_cfg_check(const fmsql_cfg_t *c, const char **bad);
/* fs: the signal rate; audio_bw: -B; chan_flat: the channel filter's flat half width (Hz);
 * tau_us: the receiver's de-emphasis (0: none; 1 at 1 kHz, as two-way receivers are): the audio
 * noise is shaped by it; -EINVAL if no noise band fits between them (500 Hz at least) */
int fmsql_init(fmsql_t *s, double fs, double audio_bw, double chan_flat, double tau_us);
/* the receiver's de-emphasis has changed */
void fmsql_set_deemphasis(fmsql_t *s, double tau_us);
void fmsql_exit(fmsql_t *s);
int fmsql_apply(fmsql_t *s, const fmsql_cfg_t *c);
void fmsql_get_cfg(const fmsql_t *s, fmsql_cfg_t *c);
void fmsql_get_status(const fmsql_t *s, fmsql_status_t *st);
/* closed, the estimate from the start; settings and counters kept */
void fmsql_reset(fmsql_t *s);
void fmsql_reset_counters(fmsql_t *s);
/* disc: the discriminator (deviation units), iq: interleaved I/Q (its power), n samples */
void fmsql_process(fmsql_t *s, const sample_t *disc, const float *iq, int n);

#endif
