
#include "../libmobile/sender.h"
#include "../libfm/fm.h"
#include "../libam/am.h"
#include "../libchannels/resamp.h"
#include "../libchannels/asrc.h"
#include "../libcompandor/compandor.h"
#include "../libpll/pll.h"
#include "rds.h"
#include "../libsca/sca.h"
#include "audio_debug.h"
#include "../libcalibrate/testsig.h"
#include "../libsubaudible/subaudible.h"
#include "../libtxctl/txctl.h"
#include "../libmsgrec/msgrec.h"
#include "../libfmsql/fmsql.h"
#include "../libamsql/amsql.h"

#define RADIO_TX_START_MAX	32	/* --tx-play / --tx-schedule items at the start */

/* The audio level convention (--audio-level).
 * Two-way (walkie-talkies: NFM up to 15 kHz deviation, AM up to 3.5 kHz audio): the telephone
 * level of the network programs (libsample: 0 dBm0 = -3 dBFS); the 1 kHz reference at -16 dBm0
 * (-19 dBFS) is 60 % of the rated deviation or 60 % AM (TIA-603-E's standard test modulation);
 * the rated deviation / 100 % AM at -14.6 dBFS, the same both ways: a received WAV sent again
 * gives what was received. Live audio and files pass a look-ahead scaler: a smooth gain, down
 * before a peak would pass the limit, back up slowly, never above 1 (no clipping; what fits
 * passes as it is).
 * Full scale (FM broadcast, its own calibration; wider AM until its standard is checked):
 * 0 dBFS = the rated deviation / 100 % AM on TX; RX FM at -6 dBFS. */
#define RADIO_LEVEL_AUTO	0
#define RADIO_LEVEL_TWO_WAY	1
#define RADIO_LEVEL_FULL_SCALE	2
#define RADIO_LEVEL_AM_BROADCAST 3	/* AM (DSB) broadcast: 1 kHz at -18 dBFS (EBU R68 alignment) is 30 %
					 * (the reference modulation), 100 % at -7.5 dBFS, both ways; auto for
					 * AM wider than 3.5 kHz; positive peaks to 100 % or up to 125 % (US) */

/* --polyphase-resampler: libchannels' rational resampler (resamp.c), both audio channels in
 * one (left as I, right as Q); what one input gives beyond what a call takes is carried to the
 * next, so a call gives exactly the number of samples asked for */
#define RADIO_RESAMP_CARRY	64
typedef struct radio_resamp {
	resamp_t	r;
	int		init;
	int		in_rate, out_rate;
	int		bypass;			/* the same rate: copied */
	int		carry_n, carry_pos;
	sample_t	carry_l[RADIO_RESAMP_CARRY], carry_r[RADIO_RESAMP_CARRY];
	long		dropped;		/* a caller's bug: logged once */
} radio_resamp_t;

/* FM TX at the audio rate (radio.c), on sum and difference before the
 * upsampling: pre-emphasis and the 15 kHz band limit as one linear-phase FIR
 * (1 + j w tau up to 15.8 kHz, Kaiser window: within 0.002 dB of it to 15
 * kHz, -92 dB at 16.6 kHz where the difference signal would land on the RDS
 * band), then the look-ahead limiter on its output (true peak: |sum| +
 * |diff| interpolated 4 times, the audio part's peak in the multiplex, kept
 * below the clip level), so the clipper gets nothing */
#define RADIO_TXF_TAPS	161
typedef struct radio_txf {
	double		h[RADIO_TXF_TAPS];
	sample_t	x[2][2 * RADIO_TXF_TAPS];	/* input rings, twice for a linear read */
	int		pos;
} radio_txf_t;

#define RADIO_TXLIM_MAX	2048
#define RADIO_TXLIM_DQ	(RADIO_TXLIM_MAX + 2)
#define RADIO_TP_OS	4		/* true peak: interpolation factor ... */
#define RADIO_TP_TAPS	8		/* ... and taps per phase */
typedef struct radio_txlim {
	int		d;			/* look-ahead, audio samples */
	int		dly;			/* the signal's delay: d + the detector's */
	double		target;
	double		rel_alpha;
	double		pos_scale;		/* positive peaks may reach this times the target (0 / 1: as negative) */
	double		tp_h[RADIO_TP_OS][RADIO_TP_TAPS];
	double		tp_x[2][2 * RADIO_TP_TAPS];
	int		tp_pos;
	sample_t	dl[2][RADIO_TXLIM_MAX + RADIO_TP_TAPS];	/* delay lines */
	int		dl_pos;
	double		hist[RADIO_TXLIM_MAX];	/* the sliding minimum, for the box average */
	int		pos;
	double		box;
	double		dq_val[RADIO_TXLIM_DQ];	/* monotonic deque: sliding minimum */
	long		dq_idx[RADIO_TXLIM_DQ];
	int		dq_head, dq_tail;
	long		n;
	double		g;
	double		g_min;			/* the least gain */
	long		limited;		/* samples with gain < 1 */
} radio_txlim_t;

/* FM RX: carrier-to-noise from the demodulated multiplex itself (radio.c),
 * for every RX path (no SDR noise floor needed): the noise density in
 * bands without programme (45 kHz without stereo, 63.5 kHz above RDS,
 * 79.5 kHz between the SCA subcarriers, 100 kHz, 106.5 kHz above them),
 * normalised by f^2 (FM noise rises so), the lowest of them (stereo or a
 * subcarrier fills some), calibrated to the CNR in 200 kHz */
#define RADIO_CNR_BANDS	5
typedef struct radio_cnr {
	int		on;
	double		rot_re[RADIO_CNR_BANDS], rot_im[RADIO_CNR_BANDS];	/* phasor step */
	double		ph_re[RADIO_CNR_BANDS], ph_im[RADIO_CNR_BANDS];	/* phasor */
#define RADIO_CNR_POLES	4
	double		lp_re[RADIO_CNR_BANDS][RADIO_CNR_POLES], lp_im[RADIO_CNR_BANDS][RADIO_CNR_POLES];	/* 4 one-poles in cascade */
	double		lp_a[RADIO_CNR_BANDS];
	double		pow[RADIO_CNR_BANDS];				/* smoothed |.|^2 */
	double		pow_a;
	double		norm[RADIO_CNR_BANDS];				/* to a density / f^2 */
	double		cnr_db;		/* the estimate (dB in 200 kHz), -1 before the first */
	double		band_db[RADIO_CNR_BANDS];	/* each band's own (-1: unused) */
	int		valid;		/* there is an estimate (on noise alone it is ~0 dB and
					 * can be below: the sign does not tell) */
} radio_cnr_t;

enum modulation {
	MODULATION_NONE = 0,
	MODULATION_FM,
	MODULATION_AM_DSB,
	MODULATION_AM_USB,
	MODULATION_AM_LSB,
};

enum audio_mode {
	AUDIO_MODE_NONE = 0,
	AUDIO_MODE_WAVEFILE = 1,
	AUDIO_MODE_AUDIODEV = 2,
	AUDIO_MODE_TESTTONE = 4,
	AUDIO_MODE_TESTSIG = 5,		/* --tx-test-signal (libcalibrate/testsig.h) */
};

enum radio_test_signal {
	RADIO_TEST_OFF = 0,
	RADIO_TEST_TONE,		/* 1 kHz, in stereo 400 Hz right */
	RADIO_TEST_CYCLE,		/* libcalibrate/testsig.h */
};

/* AFC (Automatic Frequency Control) state for FM
 * 
 * Uses FLL (Frequency-Locked Loop) on IQ samples BEFORE FM demodulation.
 * The FLL measures instantaneous frequency by tracking phase differences
 * between consecutive IQ samples, then IIR-filters to get average frequency.
 * This average frequency IS the carrier offset from center.
 * 
 * For broadcast FM with ±75 kHz deviation, a long time constant (3 seconds)
 * is needed to average out the audio modulation and get the true carrier offset.
 * 
 * The 19 kHz stereo pilot PLL cannot be used for AFC because the pilot is
 * always at 19 kHz in the FM baseband regardless of carrier offset - it only
 * measures the station's pilot accuracy, not tuning error.
 */
typedef struct afc_state {
	int enabled;              /* AFC on/off */
	/* FLL state (operates on IQ samples before FM demod) */
	double fll_last_phase;    /* Previous sample phase for frequency calculation */
	double fll_freq;          /* IIR-filtered instantaneous frequency (rad/sample) */
	double fll_alpha;         /* IIR filter coefficient (computed from time constant) */
	int fll_initialized;      /* 1 after first sample processed */
	double fll_samples;       /* samples averaged since the start, up to the time constant */
	int fll_confident;        /* the pilot was locked in the last block (stereo, RDS) */
	/* Computed values */
	double freq_error_hz;     /* Current carrier offset from FLL (Hz) */
	double correction_hz;     /* Applied NCO correction (Hz) */
	int moving;               /* 1 while the correction goes to a new value */
	double time_constant_s;   /* IIR time constant (default 3 s) */
	double max_correction_hz; /* Limit (default 5000 Hz) */
	/* Debug/statistics */
	double peak_error_hz;     /* Peak frequency error seen */
	uint64_t update_count;    /* Number of AFC updates */
} afc_state_t;

/* Station settings that are not radio_init() parameters (were file
 * statics in radio.c: one set per station now). radio_opts_init() gives
 * the defaults; radio_init() copies them into the radio. */
/* FM stereo reception: AUTO = high blend (the difference above 3 kHz faded out
 * as the CNR falls), BLEND = the whole difference scaled, FULL, MONO */
enum { RX_STEREO_AUTO = 0, RX_STEREO_FULL, RX_STEREO_MONO, RX_STEREO_BLEND };
#define RADIO_HB_TAPS	255	/* high blend: linear-phase 3 kHz low-pass at 48 kHz (odd) */

typedef struct radio_opts {
	int		polyphase;		/* polyphase resampler instead of the linear one */
	uint16_t	rds_pi;			/* --pi (0 = from the preset / callsign) */
	const char	*rds_callsign;		/* --callsign (NULL = none): PI from it (RBDS); kept by the caller */
	uint8_t		rds_ecc;		/* --rds-ecc, overrides the preset ECC, also on preset change (0 = not set) */
	int		rds_paging_preset;	/* start with the paging preset instead of the emphasis-selected one */
	int		rds_rx_paging;		/* --rds-rx-paging: RDS_RX_PAGING_* (default auto) */
	uint8_t		rds_ta;			/* Traffic Announcement */
	uint8_t		rds_di_artificial_head, rds_di_compressed, rds_di_dynamic_pty;
	int		rds_ct;			/* Clock-Time groups */
	int		tx, rx;			/* the station sends / receives: its RDS encoder / decoder
						 * (neither set: from the SDR's TX-only / RX-only mode) */
	int		rx_stereo_mode;		/* --rx-stereo: RX_STEREO_AUTO (high blend), _BLEND, _FULL, _MONO */
	double		rx_soft_mute_db;	/* --rx-soft-mute: FM, the most it turns down (dB), 0: off */
	double		rx_blend_stereo, rx_blend_mono, rx_blend_hf_mono; /* --rx-blend: CNR (dB) of full stereo, mono, no stereo above 3 kHz */
	double		rx_blend_attack_s, rx_blend_release_s; /* --rx-blend-time: toward mono, toward stereo (s) */
	int		tx_test_signal;		/* --tx-test-signal: the transmitter test signal as the audio */
	/* CTCSS / DCS (libsubaudible, the LIB-19 pattern): the settings from the options; the level
	 * from the deviation unless given */
	subaud_enc_cfg_t tx_subaud;
	int		tx_subaud_level_given;
	subaud_dec_cfg_t rx_subaud;
	int		rx_band_filtered;	/* the SDR filters the channel (linear phase): the FM
						 * demodulator without its own I/Q filter */
	int		tx_frequency_only;	/* the transmitter takes each IQ sample's phase step only
						 * (rpitx): FM needs the rate for its instantaneous
						 * frequency and the multiplex, not for the whole RF band */
	/* the transmitter's keying (libtxctl) and the received messages (libmsgrec), the LIB-19
	 * pattern; the items queued at the start ("play <file>" / "schedule <when>,<s>[,<file>]") */
	txctl_cfg_t	tx_ctl;
	msgrec_cfg_t	rx_rec;
	int		audio_level;		/* --audio-level: RADIO_LEVEL_AUTO, _TWO_WAY, _FULL_SCALE, _AM_BROADCAST */
	double		am_positive_peak;	/* --am-positive-peak: AM broadcast's positive peaks (%, 100 .. 125) */
	fmsql_cfg_t	rx_sql;			/* --rx-squelch: the FM noise squelch */
	amsql_cfg_t	rx_amsql;		/* --rx-am-squelch: the AM carrier squelch */
	/* SCA subcarriers (libsca, FM broadcast): --sca, --sca-67k, --sca-92k */
	sca_cfg_t	sca[SCA_MAX];
	int		sca_dev_given[SCA_MAX];	/* dev= given (else +-4 kHz beside RDS, sca_beside_rds) */
	int		sca_n;
	int		sca_std;		/* --sca-standard: SCA_STD_FCC (default), _ITU */
	int		sca_overmod;		/* --sca-overmod: 47 CFR 73.1570(b)(2), up to 110 % */
	/* the multiplex as a file (FM broadcast): --mpx-in (RX from it, no I/Q, no demodulator),
	 * --write-rx-mpx / --write-tx-mpx (the RX after the discriminator, the TX before the
	 * modulator); full scale = mpx_scale Hz of deviation */
	int		mpx_in;
	double		mpx_scale;		/* --mpx-scale (Hz, default 75000) */
	const char	*mpx_rx_out, *mpx_tx_out;
	int		mpx_out_rate;		/* --mpx-rate (0: the signal rate) */
	const char	*tx_start[RADIO_TX_START_MAX];
	int		tx_start_n;
} radio_opts_t;

void radio_opts_init(radio_opts_t *opts);

typedef struct radio {
	/* station settings (radio_opts_t) and state that was static */
	radio_opts_t	opts;
	int		rds_current_preset;	/* RDS preset in use ('f' cycles) */
	char		freq_name[2][64];	/* wave display names */
	/* modes */
	int		buffer_size;		/* maximum number of samples */
	enum modulation	modulation;		/* modulation type */
	enum audio_mode	tx_audio_mode;		/* mode for audio source */
	enum audio_mode	rx_audio_mode;		/* mode for audio sink */
	double		volume;			/* volume change (gain/dampen) */
	double		clip_level;		/* soft clipper threshold (audio budget after pilot/RDS) */
	int		stereo;			/* use stere FM */
	int		rds, rds2;		/* use RDS */
	int		emphasis;		/* use pre-/de-emphasis with FM */
	/* audio stage */
	double		tx_audio_samplerate;	/* sample rate of audio source */
	double		rx_audio_samplerate;	/* sample rate of audio sink */
	int		tx_audio_channels;	/* number of channels of audio source */
	int		rx_audio_channels;	/* number of channels of audio sink */
	double		audio_bandwidth;	/* audio bandwidth */
	const char 	*tx_wave_file;		/* wave file name of source */
	const char 	*rx_wave_file;		/* wave file name of sink */
	wave_play_t	wave_tx_play;		/* wave playback process */
	wave_rec_t	wave_rx_rec;		/* wave record process */
	void		*tx_sound;		/* sound card process */
	void		*rx_sound;		/* sound card process */
	jitter_t	tx_dejitter[2];		/* jitter buffer when reading from sound card */
	uint16_t	tx_sequence[2];		/* sequence & ts for jitter buffer */
	uint32_t	tx_timestamp[2];
	jitter_t	rx_dejitter[2];		/* jitter buffer when writing to sound card */
	uint16_t	rx_sequence[2];		/* sequence & ts for jitter buffer */
	uint32_t	rx_timestamp[2];
	sample_t	*testtone[2];		/* test tone sample */
	int		testtone_length;
	int		testtone_pos;
	testsig_t	testsig;		/* --tx-test-signal */
	enum radio_test_signal tx_test_signal;	/* sent instead of the live source */
	/* CTCSS / DCS: the encoder at the signal rate (after the voice's limiter, before the
	 * deviation), the voice's 300 Hz high-pass while it sends; the decoder on the discriminator
	 * (before de-emphasis), the received audio's high-pass and gate while it decodes */
	subaud_enc_t	tx_subaud;
	subaud_hp_t	tx_subaud_hp[2];
	subaud_dec_t	rx_subaud;
	subaud_hp_t	rx_subaud_hp[2];
	double		rx_subaud_gain;		/* the gate now (0 .. 1), ramped per block */
	unsigned long	rx_subaud_seq;		/* the decoder's status logged up to this change */
	/* the transmitter's keying: the carrier on in the block before, a file played once */
	txctl_t		txctl;
	unsigned long	txctl_seq;		/* its status logged up to this change */
	int		tx_carrier_prev;
	int64_t		tx_on_at;		/* keyed at (samples sent) */
	wave_play_t	tx_item_play;
	int		tx_item_open;
	double		tx_item_gain;		/* the file playing: its scaler */
	/* the audio level convention (RADIO_LEVEL_*) */
	int		two_way;
	int		am_broadcast;		/* AM broadcast levels (radio.h) */
	int		scaled;			/* two-way or AM broadcast: the scaled conventions */
	double		ref_fraction;		/* the reference's fraction of the rated (0.6 / 0.3) */
	double		am_pos_peak;		/* AM broadcast: positive peaks to this (1.0 .. 1.25) */
	double		tx_level_gain;		/* audio -> deviation units (1.0 = rated) */
	radio_txlim_t	*tx_scaler;		/* the look-ahead scaler at the signal rate (NULL: none) */
	double		tx_live_gain;		/* the live source's: the level gain, its scaler (-r) */
	double		rx_level_gain;		/* deviation units -> audio */
	double		tx_time_constant_us;	/* the pre-emphasis in use (0: none) */
	double		rx_time_constant_us;	/* the de-emphasis in use (0: none) */
	double		rx_volume;		/* of a receiver, by its de-emphasis */
	double		audio_budget;		/* broadcast FM: the part of the deviation for the audio */
	double		audio_matrix_peak;	/* its largest value at a volume of 1 */
	double		volume_given;		/* -v as given */
	double		ssb_pk, ssb_avg, ssb_floor;	/* two-way SSB RX: its AGC (radio_ssb_agc()) */
	int		ssb_hold;
	iir_filter_t	rx_audio_lp;		/* two-way FM RX: the audio band (-B) */
	int		rx_audio_lp_on;
	/* the FM noise squelch (libfmsql): its gate on the audio when no CTCSS / DCS decides */
	fmsql_t		rx_sql;
	int		rx_sql_init;		/* initialized (FM mono, a noise band fits) */
	double		rx_sql_gain;		/* the gate now (0 .. 1), ramped per block */
	unsigned long	rx_sql_seq;		/* its status logged up to this change */
	int		rx_sql_was_open;
	int		rx_sql_log;		/* samples since its last debug line */
	/* the AM carrier squelch (libamsql), AM (DSB): its gate on the audio */
	amsql_t		rx_amsql;
	int		rx_amsql_init;
	double		rx_amsql_gain;
	unsigned long	rx_amsql_seq;
	int		rx_amsql_was_open, rx_amsql_log;
	int		rx_am_settle;		/* AM RX: samples muted at the start (the carrier estimate settles) */
	/* the received messages: one per opening of the squelch (CTCSS / DCS or the noise squelch) */
	msgrec_t	rx_rec;
	int		rx_rec_active;		/* the squelch open: a message is being recorded */
	double		rx_rec_heard_hz, rx_rec_level_hz, rx_rec_freq_err; /* what was heard at its start */
	int		rx_rec_code, rx_rec_sense;
	double		rx_rec_sinad;		/* the noise squelch's SINAD at its start */
	double		rx_rec_cnr_sum;		/* the CNR over it (blocks with an estimate) */
	long		rx_rec_cnr_n;
	double		rx_rec_cnr_min;
	const double	*frequency_p;		/* the station's frequency (Hz, follows a retune), or NULL */
	double		frequency;		/* at the start */
	dispwav_t	dispwav[2];		/* display wave form */
	/* signal stage */
	double		signal_samplerate;
	/* who gets the received I and Q, at the signal rate */
	void		(*iq_tap)(void *arg, const float *iq, int num);
	void		*iq_tap_arg;
	/* who gets the received signal: the multiplex in units of the deviation (FM, audio 0) or the audio */
	void		(*rx_tap)(void *arg, int audio, sample_t **samples, int num);
	void		*rx_tap_arg;
	/* who gets the multiplex that is sent, in units of the deviation (FM) */
	void		(*tx_tap)(void *arg, sample_t *mpx, int num);
	void		*tx_tap_arg;
	double		baseband_extent;	/* max baseband freq (one-sided), e.g. 135 kHz for FM+RDS */
	double		rf_bandwidth;		/* full RF bandwidth = 2 * baseband_extent */
	double		required_samplerate;	/* min sample rate = rf_bandwidth / 0.75 (filter margin) */
	samplerate_t	tx_resampler[2];	/* resampling from audio rate to signal rate (two channels) */
	samplerate_t	rx_resampler[2];	/* resampling from signal rate to audi rate (two channels) */
	radio_resamp_t	tx_rs, rx_rs;		/* --polyphase-resampler: TX audio -> signal, RX signal -> audio */
	int		use_polyphase;		/* use the rational resampler instead of the linear one */
	emphasis_fast_t	fm_emphasis_fast_tx[2];	/* FM pre emphasis TX (optimized 1st-order) */
	emphasis_fast_t	fm_emphasis_fast_rx[2];	/* FM de emphasis RX (optimized 1st-order) */
	emphasis_t	fm_emphasis_tx[2];		/* FM pre emphasis TX */
	emphasis_t	fm_emphasis_rx[2];		/* FM de emphasis RX */
	dc_filter_fast_t rx_dc_filter[2];	/* RX DC blocking filter */
	double		fm_deviation;		/* deviation of fm signal */
	fm_mod_t	fm_mod;			/* FM modulation */
	double		tx_zoh_a;		/* frequency-only TX: the inverse-sinc's side tap (0: off) */
	sample_t	tx_zoh_x1, tx_zoh_x2;	/* its last two multiplex samples */
	fm_demod_t	fm_demod;		/* FM modulation */
	double		pilot_phasestep;	/* phase change of pilot tone for each sample */
	double		pilot_level;		/* pilot injection level (0.10 standard, 0.09 compandor) */
	double		tx_pilot_phase;		/* current phase of tx sine */
	double		rx_pilot_phase;		/* current phase of rx mixer (legacy, kept for TX) */
	pll_t		rx_pilot_pll;		/* PLL for 19 kHz pilot tracking */
	iir_filter_t	tx_dc_removal[2];	/* AM/FM DC level removal */
	radio_cnr_t	rx_cnr;			/* FM RX: carrier-to-noise from the multiplex */
	int		rx_cnr_log;		/* samples since its last log line */
	int		tx_wave_ended;		/* the TX audio file or list ended (said once) */
	asrc_t		rx_asrc;		/* RX audio to the sound card: the SDR clock to the card's */
	int		rx_asrc_on;
	sample_t	*rx_asrc_buf[2];	/* its output */
	int		rx_asrc_buf_size;
	double		rx_asrc_log;		/* seconds since its last log line */
	struct radio_conceal {			/* a gap in the RX audio to the sound card: a fade from the */
		sample_t	last;		/* last sample delivered to silence (not the jitter buffer's */
		double		gain;		/* repetition of its last frame: a buzz) */
		int		active;
	} rx_conceal[2], tx_conceal[2];
	asrc_t		tx_asrc;		/* TX audio from the sound card: the card's clock to the SDR's */
	int		tx_asrc_on;
	sample_t	*tx_asrc_buf[2];	/* its output */
	int		tx_asrc_buf_size;
	double		tx_asrc_log;		/* seconds since its last log line */
	resamp_t	rx_chan_filt;		/* FM: linear-phase channel filter of the station's I/Q, when
						 * the band is not filtered so already (several stations) */
	int		rx_chan_filt_on;
	radio_txf_t	*tx_fir;		/* FM: pre-emphasis + band limit at the audio rate (NULL: AM) */
	radio_txlim_t	*tx_lim;		/* FM: the limiter after it */
	long		tx_clipper_hits;	/* FM: samples above the clip level going into the clipper */
	long		tx_mpx_clipped;		/* FM: samples the multiplex safety limit cut */
	sample_t	tx_dc_prev_x[2], tx_dc_prev_y[2]; /* Manual DC filter state */
	iir_filter_t	tx_am_bw_limit;		/* AM bandwidth limiter */
	iir_filter_t	rx_lp_sum;		/* filter sum signal of stereo (linear resampler only) */
	iir_filter_t	rx_lp_diff;		/* filter differential signal of stereo (linear resampler only) */
	double		rx_pll_freq_offset;	/* tracked phase offset (rad) for stereo demod (legacy) */
	double		rx_pilot_mag;		/* pilot tone magnitude (0=no signal, ~0.1 on lock) */
	double		rx_pilot_mag_avg;	/* IIR-smoothed pilot magnitude for threshold decisions */
	double		rx_stereo_blend;	/* stereo blend factor from the CNR: 1.0=full stereo, 0.0=mono */
	double		rx_mute_cnr;		/* soft mute: its effective CNR (dB) */
	double		rx_mute_gain;		/* the gain now (1: none), ramped per audio block */
	double		rx_mute_target;		/* the gain the control asks for */
	int		rx_mute_on;		/* on (FM, depth > 0), switched at run time (key 'u') */
	/* the measurement of a channel for the station search, the audio is muted meanwhile */
	int		rx_probe_on;
	int		rx_probe_skip;		/* samples still to pass before it begins */
	long		rx_probe_num;		/* samples measured */
	double		rx_probe_sum;		/* of the carrier's offset in them (Hz) */
	int		rx_mute_wide;		/* its table: the channel filter flat to >= 100 kHz (stereo) */
	double		rx_blend_cnr;		/* the stereo blend's effective CNR (dB) */
	double		rx_hiblend_cnr;		/* the high blend's (above 3 kHz) */
	double		rx_blend_tgt;		/* the CNR both follow: moved when the CNR leaves its dead band */
	double		rx_blend_lo, rx_blend_hi; /* the difference below / above 3 kHz (0 .. 1) */
	double		rx_hb_h[RADIO_HB_TAPS];	/* high blend low-pass (audio rate) */
	sample_t	rx_hb_m[RADIO_HB_TAPS - 1], rx_hb_d[RADIO_HB_TAPS - 1]; /* sum / difference history */
	int		rx_hb_init;
	double		rx_input_snr_db;	/* external RF SNR estimate from signal meter */
	int		rx_pilot_locked;	/* 1 = pilot locked, 0 = mono fallback */
	int		rx_forced_mono;		/* 1 = force mono (B1 command), 0 = auto */
	double		rx_pilot_cooldown;	/* samples until next lock state change allowed */
	double		rx_pilot_above_samples;	/* samples continuously above LOCK_THR   */
	double		rx_pilot_below_samples;	/* samples continuously below UNLOCK_THR */
	/* RDS encoder */
	rds_encoder_t	rds_enc;		/* RDS encoder state */
	rds_decoder_t	rds_dec;		/* RDS decoder state */
	rds_rx_app_t	rds_app;		/* its application side: files, display, servers */
	rds_tx_app_t	rds_tx_app;		/* the encoder's: TX monitor, paging display */
	/* SCA subcarriers: TX into the multiplex after RDS, RX from the multiplex where RDS is
	 * decoded; each its own audio (a file / tone now, a sound card later) */
	struct radio_sca {
		sca_tx_t	tx;
		sca_rx_t	rx;
		int		tx_on, rx_on;
		wave_play_t	play;		/* TX: the file, in a loop */
		int		play_open, play_channels;
		wave_rec_t	rec;		/* RX: the file */
		int		rec_open;
		sample_t	*buf;		/* audio of a block */
		int		buf_size;
		unsigned long	log_seq;	/* the RX squelch logged up to this change */
		double		log_at;		/* the last status line (s of signal) */
		/* a sound card each way (radio_sca_card): its channel (left, right, mono: the
		 * mix on TX / both on RX) through an own ASRC (the card's clock to the SDR's and
		 * back) and jitter buffer, as the main programme's audio */
		struct radio_sca_link {
			int		card;		/* index in sca_card[] (-1 none) */
			asrc_t		asrc;
			int		asrc_on;
			jitter_t	dejitter;
			int		jitter_on;
			uint16_t	seq;
			uint32_t	ts;
			struct radio_conceal conceal;
			sample_t	*abuf;		/* the ASRC's output */
			int		abuf_size;
			double		log_s;
		} tx_link, rx_link;
	} sca[SCA_MAX];
	int		sca_n;
	/* the subcarriers' sound cards, each opened once a way (2 channels, or 1 if it has
	 * only one), read / written once a block */
	struct radio_sca_card {
		char		name[SCA_NAME_MAX];
		int		play;		/* 0: capture (TX), 1: playback (RX) */
		void		*sound;
		int		channels;
		sample_t	*buf[2];
		int		buf_size;
	} sca_card[2 * SCA_MAX];
	int		sca_card_n;
	double		sca_total;		/* the subcarriers' injection (multiplex units) */
	double		rds_level;		/* RDS's share of the budget (multiplex units) */
	/* the multiplex into a file: [0] RX, [1] TX (--write-rx-mpx, --write-tx-mpx) */
	struct radio_mpx_out {
		int		open;		/* wanted (the name checked) */
		int		created;	/* the file, at the first samples (their time its start) */
		const char	*name;
		int		rate;
		wave_rec_t	rec;
		resamp_t	rs;		/* to --mpx-rate */
		int		rs_on;
		sample_t	*buf;
		int		buf_size;
	} mpx_out[2];
	am_mod_t	am_mod;			/* AM modulation */
	am_demod_t	am_demod;		/* AM modulation */
	/* AM compandor (audio compressor for better modulation depth) */
	int		am_compandor;		/* enable AM compandor */
	compandor_t	am_compandor_state;	/* compandor state for AM */
	/* FM compandor (audio compressor for broadcast-like loudness) */
	int		fm_compandor;		/* enable FM compandor */
	compandor_t	fm_compandor_state;	/* compandor state for FM */
	/* buffers */
	sample_t	*audio_buffer;
	int		audio_buffer_size;
	sample_t	*tx_signal_buffer;		/* TX-only signal buffer */
	sample_t	*rx_signal_buffer;		/* RX-only signal buffer */
	uint8_t		*signal_power_buffer;		/* TX-only power buffer */
	int		signal_buffer_size;
	sample_t	*I_buffer;			/* RX-only I/Q buffers for demodulation */
	sample_t	*Q_buffer;
	sample_t	*carrier_buffer;		/* RX-only carrier buffer for AM */
	/* AFC state for mono FM */
	afc_state_t	afc;
} radio_t;

int radio_init(radio_t *radio, int buffer_size, int samplerate, double frequency, const char *tx_wave_file, const char *rx_wave_file, const char *tx_audiodev, const char *rx_audiodev, enum modulation modulation, double bandwidth, double deviation, double modulation_index, double time_constant, double volume, int stereo, int rds, int rds2, int rds_debug, int rds_verbose, int am_compandor, int fm_compandor, int rds_force_rbds, const radio_opts_t *opts);
void radio_exit(radio_t *radio);
int radio_start(radio_t *radio);
int radio_tx(radio_t *radio, float *baseband, int num);
int radio_rx(radio_t *radio, float *baseband, int num);

/* RDS preset switching (press 'f' to cycle) */
void rds_next_preset(radio_t *radio);

/* RDS debug flag flips (keyboard shortcuts for testing) */
void rds_flip_rt_ab(radio_t *radio);            /* key '1': flip RT A/B */
void rds_flip_rtplus_item_running(radio_t *radio); /* key '2': flip item_running */
void rds_flip_rtplus_toggle(radio_t *radio);     /* key '3': flip item_toggle */

/* Force mono mode (B1 command from XDR-GTK) */
void radio_set_forced_mono(radio_t *radio, int forced);
void radio_set_stereo_mode(radio_t *radio, int mode);
void radio_set_soft_mute(radio_t *radio, int on);
/* De-emphasis of a FM receiver, 0: none */
void radio_set_deemphasis(radio_t *radio, double time_constant_us);
/* Send a test signal instead of the live source: 0 or -ENOMEM */
int radio_set_test_signal(radio_t *radio, enum radio_test_signal signal);
const char *radio_stereo_mode_name(int mode);
void radio_set_rx_snr(radio_t *radio, double snr_db);

/* AFC control */
void radio_afc_enable(radio_t *radio, int enable);
/* begin a new measurement, for another station: a plain average until the time constant is reached */
void radio_afc_restart(radio_t *radio);
/* FM: measure the channel received now, after wait seconds, with the audio muted; until radio_probe_stop() */
void radio_probe_start(radio_t *radio, double wait);
void radio_probe_stop(radio_t *radio);
/* The seconds measured so far, the carrier to noise (dB, NAN: no signal) and the offset of the carrier (Hz) in them */
double radio_probe_get(const radio_t *radio, double *cnr, double *offset);
void radio_afc_set_time_constant(radio_t *radio, double tc_seconds);
void radio_afc_set_max_correction(radio_t *radio, double max_hz);
double radio_afc_get_correction(radio_t *radio);
double radio_afc_get_freq_error(radio_t *radio);

/* The transmitter's keying and the received messages, on the LIB-19 pattern: the command line,
 * rigctl and the keyboard take these (the DSP thread). 0 or -errno; err: a line for the caller
 * (also logged) */
int radio_tx_key(radio_t *radio, int on, char *err, size_t len);	/* on: key, off: unkey (and always=off) */
int radio_tx_play(radio_t *radio, const char *file, char *err, size_t len);
int radio_tx_schedule(radio_t *radio, const char *when, double seconds, const char *file, char *err, size_t len);
/* "play <file>" or "schedule <when>,<seconds>[,<file>]" (the start's items) */
int radio_tx_queue_text(radio_t *radio, const char *text, char *err, size_t len);
int radio_tx_apply(radio_t *radio, const txctl_cfg_t *c, char *err, size_t len);
/* one line: state, keyed, since, what plays, left, queued, counters */
void radio_tx_status_line(radio_t *radio, char *buf, size_t len);
/* the recording needs a squelch (CTCSS / DCS for now): refused without one */
int radio_rx_record_apply(radio_t *radio, const msgrec_cfg_t *c, char *err, size_t len);
/* the FM noise squelch's settings (refused if it could not be set up) */
int radio_rx_squelch_apply(radio_t *radio, const fmsql_cfg_t *c, char *err, size_t len);
int radio_rx_am_squelch_apply(radio_t *radio, const amsql_cfg_t *c, char *err, size_t len);
void radio_rx_record_status_line(radio_t *radio, char *buf, size_t len);
/* SCA subcarrier idx (0 ..): the live settings (injection, mode; frequency,
 * deviation, bandwidth, emphasis set it up again; the sources / outputs only at the start),
 * refused against the rules (sca_budget_check) as at the start */
int radio_sca_apply(radio_t *radio, int idx, const sca_cfg_t *c, char *err, size_t len);
void radio_sca_status_line(radio_t *radio, int idx, char *buf, size_t len);
void radio_sca_reset_counters(radio_t *radio, int idx);

