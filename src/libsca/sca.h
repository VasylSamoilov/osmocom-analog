/* SCA: FM subcarriers in the FM broadcast multiplex (67 kHz, 92 kHz), on the control API pattern
 * (docs/TODO.md LIB-19).
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * The rules set only where a subcarrier may sit and how much it may modulate the carrier; the
 * audio on it is industry practice:
 *   47 CFR 73.319: any modulation; the frequency range 20 .. 99 kHz (mono programme) or 53 .. 99 kHz
 *     (stereo), checked on the instantaneous frequency, subcarrier +- deviation, as BS.450 words it
 *     (a real 67k measured: down to the noise floor within -4.4 / +4.9 kHz, WITF, 2026-12-17); all
 *     subcarriers together at most 30 % (mono) / 20 % (stereo) of 75 kHz, those above 75 kHz at
 *     most 10 %. 73.1570(b)(2): the total may rise 0.5 % per 1 % of injection, to 110 %.
 *   ITU-R BS.450-4 2.2.3: a supplementary programme's instantaneous frequency within 53 .. 76 kHz,
 *     all supplementary signals at most 10 % of the baseband, the total never above 75 kHz.
 *   Practice (McMartin SCA application note): 67 kHz, +-6 kHz deviation, 9.5 .. 10 % injection,
 *     5 kHz audio; +-4 kHz for 4 dB less crosstalk. Beside RDS 67k runs at +-4 kHz here (measured,
 *     sca_beside_rds). No pre-emphasis is fixed anywhere (real
 *     stations measured from flat to ~150 us): a setting, flat by default.
 * Levels: the audio in units of the rated deviation (1.0 = 0 dBFS = the rated deviation, as the
 * main programme of FM broadcast); the receiver gives it back at RX_LEVEL (-6 dBFS, as the main
 * programme). The multiplex in units of 75 kHz (1.0 = 100 %).
 *
 * TX: audio low-pass, pre-emphasis, a look-ahead scaler (a smooth gain, never a clipper), FM at the
 * audio rate as complex baseband, shaped while it is brought up to the signal rate, moved to the
 * subcarrier and added to the multiplex. RX: the multiplex moved down, the channel filter while
 * it is brought down to the audio rate, the discriminator, de-emphasis, audio low-pass. Single
 * thread.
 */

#ifndef _SCA_H
#define _SCA_H

#include <stddef.h>
#include "../libsample/sample.h"
#include "../libsettings/settings.h"
#include "../libchannels/resamp.h"

#define SCA_MAX		4		/* subcarriers per station */
#define SCA_NAME_MAX	128
#define SCA_RX_LEVEL	0.5		/* the rated deviation comes back at -6 dBFS */
#define SCA_FULL_HZ	75000.0		/* the multiplex's 100 % */

enum sca_mode { SCA_OFF, SCA_ON };
enum sca_chan { SCA_CH_MONO, SCA_CH_LEFT, SCA_CH_RIGHT };	/* mono: both channels mixed / to both */
enum sca_std { SCA_STD_FCC, SCA_STD_ITU };

typedef struct sca_cfg {
	int		mode;			/* enum sca_mode */
	double		freq;			/* subcarrier (Hz) */
	double		deviation;		/* the rated deviation (Hz): 0 dBFS */
	double		injection;		/* % of the main deviation (osmoradio -D, 75 kHz by default) */
	double		audio_bw;		/* audio low-pass (Hz) */
	double		emph_us;		/* pre- / de-emphasis time constant (0: flat) */
	char		tx_dev[SCA_NAME_MAX];	/* TX source: a sound card ("" none) */
	int		tx_ch;			/* enum sca_chan */
	char		tx_file[SCA_NAME_MAX];	/* TX source: a WAV file played in a loop ("" none) */
	char		rx_dev[SCA_NAME_MAX];	/* RX output: a sound card ("" none) */
	int		rx_ch;			/* enum sca_chan */
	char		rx_file[SCA_NAME_MAX];	/* RX output: a WAV file ("" none) */
} sca_cfg_t;

extern const setting_t sca_settings[];

/* the defaults; freq 92 kHz and up (above 75 kHz): +-5 kHz, so frequency +- deviation stays within
 * 99 kHz (87 .. 97 kHz) */
void sca_cfg_defaults(sca_cfg_t *c, double freq);
/* RDS at 57 kHz beside a subcarrier below 75 kHz: at +-6 kHz RDS's upper half is in its channel
 * (a full-deviation tone 17 dB SINAD measured, +-4 kHz 47 dB, sca.c). sca_rds_too_close: the
 * deviation is above SCA_DEV_RDS; sca_beside_rds: the default deviation set to it (1 if changed) */
#define SCA_DEV_RDS	4000.0
int sca_rds_too_close(const sca_cfg_t *c);
int sca_beside_rds(sca_cfg_t *c);
int sca_cfg_check(const sca_cfg_t *c, const char **bad);
/* "67k", "92k" or Hz: 0 and *hz, or -EINVAL */
int sca_parse_freq(const char *text, double *hz);
/* the band of the significant sidebands (the shaping filter's flat part, Hz; beyond it 80 dB down
 * by deviation + 5 kHz) and the instantaneous frequency's (overlaps are checked on this one: RDS
 * at 57 kHz lives beside 67 kHz) */
void sca_tx_band(const sca_cfg_t *c, double *lo, double *hi);
void sca_inst_band(const sca_cfg_t *c, double *lo, double *hi);
/* the highest multiplex frequency TX and RX need (the filters' stop edges, Hz) */
double sca_extent(const sca_cfg_t *c);

/* All subcarriers of a station against the rules: stereo (the main programme), other_pct: other
 * subcarriers' injection (RDS: its %, its band other_lo .. other_hi, 0 .. 0 none), above75_pct:
 * theirs above 75 kHz. 0, or -ERANGE with the reason in err. */
int sca_budget_check(int std, int stereo, double other_pct, double other_lo, double other_hi, double above75_pct,
		     const sca_cfg_t *c, int n, char *err, size_t len);

/* the look-ahead scaler: a gain that is down before a peak arrives, back over release */
#define SCA_LIM_MAX	4096
typedef struct sca_lim {
	int		d;			/* look-ahead (samples) */
	double		target, rel_alpha, g, g_min;
	double		dq_val[SCA_LIM_MAX + 2];
	long		dq_idx[SCA_LIM_MAX + 2];
	int		dq_head, dq_tail;
	double		hist[SCA_LIM_MAX], box;
	int		pos;
	sample_t	dl[SCA_LIM_MAX];
	int		dl_pos;
	long		n;
	unsigned long	limited;		/* samples with the gain below 1 */
} sca_lim_t;

/* first order emphasis: pre (1 + s tau) / (1 + s tau2), de 1 / (1 + s tau). The curve is
 * BS.450-4 1.2's (1 + s tau); a digital (1 + s tau) needs a pole, put at 20 kHz (at most 0.4 x
 * the audio rate), above the audio band: TX -> RX response 100 .. 4500 Hz within -0.24 dB of
 * 1 kHz at 75 and 150 us (test_sca) */
typedef struct sca_emph {
	int		on;
	double		b0, b1, a1;
	double		x1, y1;
} sca_emph_t;

typedef struct sca_tx_status {
	unsigned long	seq;
	double		gain_min;		/* the scaler's least gain since the reset */
	unsigned long	limited;		/* samples it held down */
	double		peak;			/* the highest deviation sent (units of the rated) */
} sca_tx_status_t;

#define SCA_CARRY	64
typedef struct sca_tx {
	double		fa, fs;
	sca_cfg_t	cfg;
	sca_tx_status_t	st;
	resamp_t	alp;			/* audio low-pass (at fa) */
	sca_emph_t	emph;
	sca_lim_t	lim;
	double		phi;			/* the FM phase */
	resamp_t	up;			/* complex baseband fa -> fs, the shaping filter */
	double		nco_re, nco_im, rot_re, rot_im;	/* the subcarrier (rotator) */
	unsigned long	nco_n;
	sample_t	carry_i[SCA_CARRY], carry_q[SCA_CARRY];
	int		carry;
	double		inj;			/* injection (multiplex units) */
} sca_tx_t;

/* fa: the audio rate, fs: the signal rate (integers) */
int sca_tx_init(sca_tx_t *t, double fa, double fs, const sca_cfg_t *c);
void sca_tx_exit(sca_tx_t *t);
/* the settings that apply live (injection, mode ...); deviation, freq, audio_bw, emph: set up again */
int sca_tx_apply(sca_tx_t *t, const sca_cfg_t *c);
void sca_tx_get_status(const sca_tx_t *t, sca_tx_status_t *st);
void sca_tx_reset_counters(sca_tx_t *t);
/* audio samples needed for n more multiplex samples */
int sca_tx_need(const sca_tx_t *t, int n);
/* audio (sca_tx_need(n) samples, rated deviation units) -> added to mpx (n samples) */
void sca_tx_process(sca_tx_t *t, const sample_t *audio, int na, sample_t *mpx, int n);

typedef struct sca_rx_status {
	unsigned long	seq;
	/* plain readings over the last second, not calibrated measurements: the discriminator before
	 * de-emphasis and the audio low-pass (Hz, scaled by the dev setting, so only right when it
	 * matches the station; the mean includes the audio's own DC), and the level in the channel
	 * filter (% of the main deviation, as the injection: the subcarrier plus any noise and other
	 * energy in the channel) */
	double		disc_mean_hz;
	double		disc_rms_hz, disc_peak_hz;
	double		chan_level;
} sca_rx_status_t;

typedef struct sca_rx {
	double		fs, fa;
	sca_cfg_t	cfg;
	sca_rx_status_t	st;
	double		nco_re, nco_im, rot_re, rot_im;
	unsigned long	nco_n;
	resamp_t	down;			/* the channel filter fs -> fa */
	double		last_re, last_im;
	sca_emph_t	emph;
	resamp_t	alp;			/* audio low-pass */
	sample_t	*disc;			/* the discriminator of a block (deviation units) */
	int		buf_size;
	/* measurement over a second */
	double		m_sum, m_sum2, m_peak, m_mag;
	long		m_n, m_len;
} sca_rx_t;

int sca_rx_init(sca_rx_t *r, double fs, double fa, const sca_cfg_t *c);
void sca_rx_exit(sca_rx_t *r);
int sca_rx_apply(sca_rx_t *r, const sca_cfg_t *c);
void sca_rx_get_status(const sca_rx_t *r, sca_rx_status_t *st);
void sca_rx_reset(sca_rx_t *r);
/* audio samples n multiplex samples give at most */
int sca_rx_max_out(const sca_rx_t *r, int n);
/* mpx (n samples) -> audio (returned count, at most sca_rx_max_out(n)) */
int sca_rx_process(sca_rx_t *r, const sample_t *mpx, int n, sample_t *audio);

#endif
