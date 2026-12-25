#ifndef SDR_CONFIG_H
#define SDR_CONFIG_H

/* the FM channels' filter before the demodulator (--sdr-rx-channel-filter) */
#define SDR_RX_FILTER_AUTO	0	/* by the channel's shape from the program (sdr_set_rx_shape()), else the IIR */
#define SDR_RX_FILTER_IIR	1	/* libfm's IIR low-pass at Carson / 2 everywhere (non-linear phase) */
#define SDR_RX_FILTER_LINEAR	2	/* linear phase (libchannels) everywhere: Carson where no shape is set */

typedef struct sdr_config {
	int		uhd,			/* select UHD API */
			soapy;			/* select Soapy SDR API */
	/* not under HAVE_RPITX: only libsdr defines it, the layout must be
	 * the same in every file that includes this header */
	int		rpitx;			/* select rpitx API (Raspberry Pi GPIO TX) */
	double		rpitx_ratio;		/* --sdr-rpitx-ratio, level of the second carrier */
	int		rpitx_drive;		/* --sdr-rpitx-drive, GPIO4 drive level 0..7 */
	int		rpitx_keying;		/* --sdr-rpitx-keying: 1 key the carrier by the IQ level (default), 0 once on it stays on */
	int		channel;		/* channel number */
	const char	*device_args,		/* arguments */
			*stream_args,
			*tune_args;
	int		samplerate;		/* ADC/DAC sample rate */
	double		lo_offset;		/* LO frequency offset */
	int		lo_offset_given,	/* given on the command line (else the default) */
			tx_lo_offset_given,
			rx_lo_offset_given;
	double		bandwidth;		/* IF bandwidth */
	int		bandwidth_given,	/* given on the command line (else from the rate, and the LO offset: sdr.c) */
			tx_bandwidth_given,
			rx_bandwidth_given;
	double		tx_gain,		/* gain */
			rx_gain;
	const char	*tx_antenna,		/* list/override antennas */
			*rx_antenna;
	const char	*clock_source;		/* list/override clock source */
	const char	*write_iq_tx_wave;	/* wave recording of what the device sends / receives */
	const char	*write_iq_rx_wave;
	int		swap_links;		/* swap DL and UL frequency */
	int		timestamps;		/* use time stamps when transmitting */
	/* Split device mode (mutually exclusive with unified mode above) */
	int		split_mode;		/* flag: using separate TX/RX devices */
	const char	*tx_device_args;	/* TX device arguments */
	int		tx_samplerate;		/* TX sample rate */
	double		tx_bandwidth;		/* TX IF bandwidth */
	double		tx_lo_offset;		/* TX LO offset */
	const char	*rx_device_args;	/* RX device arguments */
	int		rx_samplerate;		/* RX sample rate */
	double		rx_bandwidth;		/* RX IF bandwidth */
	double		rx_lo_offset;		/* RX LO offset */
	/* Frequency correction (crystal oscillator PPM error) */
	double		ppm;			/* unified PPM correction (both TX and RX) */
	double		tx_ppm;			/* split mode: TX device PPM correction */
	double		rx_ppm;			/* split mode: RX device PPM correction */
	int		clock_trim;		/* --sdr-clock-trim: 0 off, 1 dry run, 2 on */
	const char	*clock_log;		/* --sdr-clock-log: the clock monitor's points */
	/* Upconverter support (e.g., Ham-It-Up for kHz band reception) */
	double		tx_upconverter;		/* TX upconverter offset (Hz) */
	double		rx_upconverter;		/* RX upconverter offset (Hz) */
	/* TX-only / RX-only mode flags */
	int		tx_only;		/* --sdr-tx-only flag */
	int		rx_only;		/* --sdr-rx-only flag */
	/* the program's directions (sdr_config_directions(), its -T / -R) */
	int		dir_given, dir_tx, dir_rx;
	int		rx_clock_only;		/* TX only on a time-stamped device: its RX stream is the TX's clock, nothing received */
	int		filter_bank;		/* --sdr-filter-bank: -1 auto, 0 off, 1 on */
	const char	*backend;		/* --sdr-backend <socket>: channels on an SDR backend, no device */
	int		iq_status;		/* --sdr-iq-status: IQ level counters over every SDR sample (1 = on) */
	/* Per-device split overrides (split mode only) */
	int		tx_channel;		/* --sdr-tx-channel */
	int		rx_channel;		/* --sdr-rx-channel */
	int		tx_channel_given;	/* flag: --sdr-tx-channel was specified */
	int		rx_channel_given;	/* flag: --sdr-rx-channel was specified */
	const char	*tx_stream_args;	/* --sdr-tx-stream-args */
	const char	*rx_stream_args;	/* --sdr-rx-stream-args */
	const char	*tx_tune_args;		/* --sdr-tx-tune-args */
	const char	*rx_tune_args;		/* --sdr-rx-tune-args */
	const char	*tx_clock_source;	/* --sdr-tx-clock-source */
	const char	*rx_clock_source;	/* --sdr-rx-clock-source */
	/* Per-device driver selection (split mode only) */
	int		tx_uhd;			/* --sdr-tx-uhd */
	int		tx_soapy;		/* --sdr-tx-soapy */
	int		tx_rpitx;		/* --sdr-tx-rpitx */
	int		rx_uhd;			/* --sdr-rx-uhd */
	int		rx_soapy;		/* --sdr-rx-soapy */
	/* RTL-SDR on librtlsdr (rtl.c), RX only; not under HAVE_RTLSDR (the layout is the same
	 * everywhere). rtl: the RX device in unified mode (--sdr-rx-rtl without a TX device) */
	int		rx_rtl;			/* --sdr-rx-rtl */
	int		rtl;
	int		rtl_correction;		/* --sdr-rtl-correction: the stream's centre corrected (RTL, also via Soapy); -1 not given: by the librtlsdr version */
	int		rtl_bias_tee;		/* --sdr-rtl-bias-tee: 5 V on the antenna port (default 0: off) */
	int		rtl_direct_sampling;	/* --sdr-rtl-direct-sampling: 0 off, 1 I, 2 Q branch (HF) */
	double		rtl_buffer_ms;		/* --sdr-rtl-buffer: one USB transfer (ms of samples), 0: the default (as SoapyRTLSDR) */
	int		realtime;		/* --sdr-realtime: enum sdr_priority_mode (sdr_priority.h), 0 = rt */
	int		rx_chan_filter;		/* --sdr-rx-channel-filter: SDR_RX_FILTER_AUTO (default), _IIR, _LINEAR */
	double		rx_chan_pass, rx_chan_stop;	/* ... linear:<pass>,<stop> (measurements): fixed edges, factors of the bandwidth / 2 */
	/* a data channel's linear filter passes the carrier's possible offset: the phone's
	 * tolerance (the program's, from its standard; --sdr-rx-tolerance overrides it)
	 * + our own frequency's uncertainty (--sdr-ppm-accuracy) */
	double		rx_tol_ppm, rx_tol_hz;	/* --sdr-rx-tolerance */
	int		rx_tol_given;
	int		ppm_given;		/* --sdr-ppm / --sdr-rx-ppm given */
	int		tx_ppm_given, rx_ppm_given;	/* --sdr-ppm (both), --sdr-tx-ppm, --sdr-rx-ppm: wins over the calibration store */
	int		no_calibration;		/* --sdr-no-calibration: the store is not read */
	int		calibration_apply;	/* --sdr-calibration-apply: use the stored one (else only shown) */
	const char	*calibration_id;	/* --sdr-calibration-id: the device's name in the store */
	double		ppm_accuracy;		/* --sdr-ppm-accuracy, < 0: not given (the default, 5 ppm) */
	/* Bandwidth hint for auto rate selection */
	double		bandwidth_hint;		/* Total required bandwidth (Hz) */
	int		bandwidth_hint_set;	/* Flag: bandwidth hint was provided */
	int		rate_unit;		/* the rate selected for the hint is this (Hz) x 2^k where the device has it, 0: any */
	int		samplerate_given;	/* Flag: user explicitly set -s */
	int		sdr_samplerate_given;	/* Flag: user explicitly set --sdr-samplerate */
	int		auto_selection_done;	/* Flag: auto rate selection already completed */
	/* Auto-selected IF bandwidth from device query (0 = use samplerate) */
	double		tx_auto_bandwidth;	/* TX device auto-selected IF bandwidth */
	double		rx_auto_bandwidth;	/* RX device auto-selected IF bandwidth */
	/* An IQ file (or list) as the RX device (sdr_file.c) */
	const char	*rx_file;		/* --sdr-rx-file, one name per line */
	int		rx_file_real;		/* the RX file is a real signal, this channel of it (1 ..; a program's
						 * own input, osmoradio --mpx-in: read with sdr_file_rx_*() alone, no
						 * centre, as I with Q = 0), 0: IQ */
	const char	*tx_file;		/* --sdr-tx-file */
	double		file_centre;		/* --sdr-file-centre (Hz) */
	int		file_centre_given;
	const char	*file_format;		/* --sdr-file-format: raw samples of this type */
	int		file_fast;		/* --sdr-file-pace fast */
	int		file_loop;		/* --sdr-file-loop */
	double		file_seconds;		/* --sdr-file-seconds, 0: all */
	const char	*hw_ignored;		/* device options given that a file device ignores (their names) */
} sdr_config_t;

/* Sample rate information from device query */
typedef struct sdr_rate_info {
	double		*rates;			/* Array of discrete rates (NULL if continuous) */
	int		num_rates;		/* Number of discrete rates */
	double		min_rate;		/* Minimum rate (for continuous range) */
	double		max_rate;		/* Maximum rate (for continuous range) */
	int		is_continuous;		/* 1 if continuous range, 0 if discrete */
} sdr_rate_info_t;

typedef enum {
	SDR_MODE_SINGLE,	/* Single device (default) */
	SDR_MODE_SPLIT,		/* Separate TX and RX devices */
	SDR_MODE_TX_ONLY,	/* TX device only */
	SDR_MODE_RX_ONLY	/* RX device only */
} sdr_mode_t;

extern sdr_config_t *sdr_config;

void sdr_config_init(void);
void sdr_config_print_help(void);
void sdr_config_print_hotkeys(void);
void sdr_config_add_options(void);
int sdr_config_handle_options(int short_option, int argi, char **argv);
int sdr_configure(int samplerate);
/* The program's directions (a pager's -T / -R), before sdr_open(): RX only
 * opens no TX device; TX only opens no RX device, except where the TX is
 * time stamped (one device: UHD, or SoapySDR with a full duplex radio that
 * has hardware time): there the RX stream stays as the TX's clock and
 * nothing is received (no channels, no demodulator). --sdr-tx-only /
 * --sdr-rx-only given, or the IQ file device's own direction, win.
 * sdr_config_apply_directions(): -1 with a message if the radio does not
 * have a direction that the program uses. */
void sdr_config_directions(int tx, int rx);
int sdr_config_apply_directions(void);
sdr_mode_t sdr_get_mode(void);
/* what the device of a direction carries (sdr_lo.h): by the API and the device args */
struct sdr_device_rule;
const struct sdr_device_rule *sdr_config_device_rule(int tx);
int sdr_check_separate_device_support(int tx_only, int rx_only, int split_mode);

/* Bandwidth hint for auto rate selection */
void sdr_config_set_bandwidth(double max_deviation, double max_modulation, int num_channels, double channel_spacing);

/* Early rate selection - call BEFORE creating senders
 * Sets bandwidth hint and selects optimal SDR rate.
 * Updates dsp_samplerate if auto-selection finds a better rate.
 * required_bandwidth: Pre-calculated required bandwidth in Hz
 * Returns: 0 if no SDR, 1 if SDR configured, <0 on error
 */
int sdr_select_rate(double required_bandwidth, int *dsp_samplerate);

/* The widest RX rate for a band receiver (channels = 0, a scanner, a
 * calibrator): base * 2^k for a device with a continuous range, else the
 * widest listed rate from base up; at most max_wanted, 80 % of the device's
 * top rate, and half of what the USB link (from sysfs; USB 2 if unknown)
 * carries at the device's bytes per sample. Queries the device (opens it
 * once). Returns the rate, or <0 with a reason in info->why. Call after
 * sdr_configure(), before sdr_open(). */
typedef struct sdr_rate_widest {
	int		rate;
	double		device_max, bus_max;	/* the limits used, S/s */
	double		bus_load;		/* share of the link's practical throughput */
	int		usb_speed;		/* Mbit/s, 0 unknown */
	int		bytes_per_sample;
	char		why[256];
} sdr_rate_widest_t;
int sdr_rx_widest_rate(int base, int max_wanted, sdr_rate_widest_t *info);

/* Rate info helpers */
void sdr_rate_info_free(sdr_rate_info_t *info);
/* rule: what the device's stream carries (sdr_lo.h), its usable part sets the least rate */
struct sdr_device_rule;
int sdr_select_optimal_rate(double min_bandwidth, double min_if_bw, int dsp_rate, const sdr_rate_info_t *info, const struct sdr_device_rule *rule, int *out_rate);

#endif /* SDR_CONFIG_H */
