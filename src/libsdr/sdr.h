#ifndef SDR_H
#define SDR_H

/* C++ (a program that includes this, e.g. osmo-trx) declares an enum only with its type */
#ifdef __cplusplus
enum paging_signal : unsigned int;
#else
enum paging_signal;
#endif

int sdr_start(void *inst);
void *sdr_open(int direction, const char *audiodev, double *tx_frequency, double *rx_frequency, int *am, int channels, double paging_frequency, int samplerate, int buffer_size, double interval, double max_deviation, double max_modulation, double modulation_index);
void sdr_close(void *inst);
int sdr_write(void *inst, sample_t **samples, uint8_t **power, int num, enum paging_signal *paging_signal, int *on, int channels);
int sdr_read(void *inst, sample_t **samples, int num, int channels, double *rf_level_db);
int sdr_get_tosend(void *inst, int buffer_size);
/* the SDR cannot go on (TX transport broken): the program's exit code, 0: works */
int sdr_fatal(void);
/* an IQ file device (--sdr-rx-file) has played out (its last samples through the channels): end, exit 0 */
int sdr_finished(void);
/* a device whose centre frequency is fixed (an IQ file: its centre); 0, or -ENODEV: the caller places it */
int sdr_device_centre(int tx, double *centre);
/* --sdr-file-pace fast: the main loop does not sleep, its clock follows the samples (sdr_file_set_clock()) */
int sdr_file_fast(void);
void sdr_file_set_clock(void (*advance)(int samples, int samplerate));
double sdr_file_rx_start_time(void);

/* The device time and the system clocks at (nearly) the same moment. Without PPS the device time
 * is not UTC: it counts from when UHD set it at the start, so the pairs give the device clock's
 * drift against the system clocks, not an offset to UTC. */
typedef struct sdr_clock_pair {
	unsigned long	seq;		/* counts the readings: a new one when it changes */
	double		device;		/* device time, s */
	double		system;		/* CLOCK_REALTIME (NTP's UTC) */
	double		raw;		/* CLOCK_MONOTONIC_RAW: no NTP slews, the fair yardstick for
					 * the device clock's rate */
	double		uncertainty;	/* half the span of the system clock reads around the
					 * device's (the USB control round trip); 0: not known */
} sdr_clock_pair_t;

/* The device's clock: reference, time source, lock sensors, temperature, device time. Read by
 * libsdr's control thread (UHD), so the main loop never waits on a USB control round trip; the
 * main loop gets a copy. */
typedef struct sdr_clock_status {
	int		valid;			/* read at least once */
	char		clock_source[32];	/* "internal", "external", "gpsdo" ... */
	char		time_source[32];
	int		ref_locked;		/* 1 locked, 0 not, -1 no such sensor */
	int		gps_locked;		/* 1 locked, 0 not, -1 no such sensor (no GPSDO) */
	unsigned long	ref_changes, gps_changes; /* lock changes seen since the start */
	double		temperature;		/* °C (B210: the AD9361's sensor), NAN: no sensor */
	/* every 10 s: the device time read on the control path, bracketed by the system clocks */
	sdr_clock_pair_t poll_time;
	/* from the RX stream's time stamps: the end of a packet against the system clocks when it
	 * arrived, the packet with the least delay of a second (the delay only adds, so the least
	 * is the truest); no control call. seq 0: no RX time stamps */
	sdr_clock_pair_t rx_time;
	double		ctl_ms_max;		/* the longest control call of the thread (not in the
						 * main loop) */
	int		paced_by_pc;		/* TX paced by the PC's clock (no RX stream) */
} sdr_clock_status_t;
/* copy the clock status from the control thread (rate-limited to once a second) and log what
 * changed (lock changes, at most once a second): from the main loop */
void sdr_clock_poll(void);
/* the last status; 0, or -1 if the device has none (no UHD) */
int sdr_clock_status(sdr_clock_status_t *status);
/* rpitx: another drive level (0..7) and keying (--sdr-rpitx-drive, --sdr-rpitx-keying) while it
 * runs. 0, -EINVAL or -ENODEV: the transmitter is not rpitx */
int sdr_set_rpitx(int drive, int keying);
/* Another ppm correction (--sdr-tx-ppm, --sdr-rx-ppm) while the device runs, of the frequency only.
 * UHD changes its NCO, the others tune anew, with a short gap. A trim of the clock monitor ends.
 * 0, -EINVAL: more than SDR_MAX_PPM, -ENODEV, -ENOTSUP (a file, a backend, rpitx) or the driver's
 * error; nothing is changed on an error. */
#define SDR_MAX_PPM	1000.0
int sdr_set_ppm(int tx, double ppm);
/* The clock monitor's trim of the TX carrier, added to --sdr-tx-ppm: UHD only, without a gap */
int sdr_set_tx_trim(double ppm);
/* the host's CLOCK_MONOTONIC_RAW against the SDR's sample clock, from the RX stream (live
 * devices): (raw seconds per sample-clock second - 1) in ppm, its standard error, the span, the
 * points; 0 or -ENODATA */
int sdr_rx_clock_fit(double *ppm, double *se_ppm, double *span_s, int *points);
double sdr_set_rx_trim(void *inst, int channel, double hz);
void sdr_set_rx_bandwidth(void *inst, int channel, double hz);
/* The FM channels' filter shape (sdr.c "The FM channels' filter"): the IIR
 * (default), linear flat to the bandwidth asked / 2 (Carson: voice, a pager
 * with AFC), linear for data (its half width + the phone's tolerance + our own
 * uncertainty). From the program per channel, after sdr_open(). */
#define SDR_RX_SHAPE_IIR	0
#define SDR_RX_SHAPE_CARSON	1
#define SDR_RX_SHAPE_DATA	2
int sdr_set_rx_shape(void *inst, int channel, int shape, double data_hz, double tol_ppm, double tol_hz);
int sdr_rx_channel_linear(void *inst, int channel);
/* our own frequency's uncertainty, measured (ppm; < 0: the default again): DATA widths follow */
void sdr_set_rx_uncertainty(void *inst, double ppm);
/* the carrier offset (Hz) of the burst a decoder has just received, duration_s long */
int sdr_rx_burst_offset(void *inst, int channel, double duration_s, double *hz);
int sdr_rx_burst_offset_at(void *inst, int channel, double duration_s, double lag_s, double *hz);
/* the delay a channel's linear filter adds (DSP rate samples), constant; 0
 * with the IIR (its delay depends on the frequency, ~1/(2 pi f_c) at low
 * frequencies, as always) */
double sdr_rx_channel_delay(void *inst, int channel);
/* the latency the SDR path adds (s): TX from sdr_write() to the antenna, RX from the antenna to
 * sdr_read(); 0, or -ENOTSUP when a part is not known to this process (sdr.c) */
int sdr_path_latency(void *inst, int channel, double *tx_s, double *rx_s);
int sdr_set_rx_band_filter(void *inst, double pass_hz, double stop_hz);
/* the DC of the reception is measured for one second and taken off from then on; no longer taken off */
void calibrate_bias(void);
void clear_bias(void);
int sdr_get_samplerate(void *inst);
/* With an SDR backend a request to it, for the only channel of the program; it waits for the answer */
int sdr_set_rx_frequency(double frequency);
/* Why the SDR backend has refused the last one, empty: no backend, or it was granted */
const char *sdr_frequency_refused(void);
/* The frequencies that it takes, for an IQ file and a backend that keeps its device where it is the part of the band; a
 * device is asked when it is tuned: 0 to infinity */
void sdr_rx_frequency_limits(double *lowest, double *highest);
/* RX after sdr_set_rx_frequency(): drop what the ring holds and receives
 * until settle_sec after the retune returned, then what it holds at that
 * moment, so the next sdr_read() gives samples from the new frequency only,
 * settled (the ring keeps what came before the retune; while a retune runs
 * the B210 delivers zeros). Blocks until then. Returns the
 * number of SDR rate samples dropped. */
long sdr_rx_settle(void *inst, double settle_sec);
/* Another RX rate without reopening the device: for a band receiver whose
 * band passes unchanged (channels = 0, DSP rate = SDR rate, no LO offset or
 * shift), RX only, at most the rate it was opened at (the buffers and the
 * device's receive frames are sized for that). The read thread is stopped,
 * the device's stream stopped and started again at the new rate (analog
 * bandwidth = the rate unless --sdr-bandwidth was given), the ring
 * emptied; sdr_read() then gives the new rate (sdr_get_samplerate()), and
 * sdr_rx_settle() drops what came before the change settled. Returns 0,
 * -ENOTSUP for a configuration it does not cover (with the reason logged),
 * <0 when the device refused (the reception goes on at the old rate). */
int sdr_set_rx_rate(void *inst, int rate);
/* As sdr_set_rx_frequency() */
int sdr_set_tx_frequency(double frequency);
/* What the device of one direction has set. NAN or empty: not known, or the device has none; a gain
 * of NAN also while it is automatic. */
typedef struct sdr_front_end {
	double	gain, gain_min, gain_max;	/* dB */
	double	bandwidth;			/* of the analog filter (Hz) */
	char	antenna[64], antennas[256];	/* in use; all, separated by spaces */
} sdr_front_end_t;
/* The device is asked once, then after each change. 0, -ENODEV or -ENOTSUP: no device here, or none
 * with these settings (a file, a backend, rpitx) */
int sdr_get_front_end(int tx, sdr_front_end_t *f);
/* Changes while the device runs; sdr_config has the value in use afterwards. 0, -EINVAL: no such
 * value, -EIO: the device refused it, or as sdr_get_front_end(); nothing is changed on an error.
 * Gain (dB): -ERANGE outside the device's range; RTL-SDR: 0 is the automatic gain. */
int sdr_set_gain(int tx, double gain);
int sdr_set_bandwidth(int tx, double bandwidth);
int sdr_set_antenna(int tx, const char *antenna);
/* An IQ recording of the stream while it runs (--write-iq-rx-wave, --write-iq-tx-wave): to a new
 * file, or NULL: none. A failure of such a recording, also a full disk, does not end the program.
 * 0, -ENODEV: no device here (a backend has it), -EEXIST: the file is there (without --overwrite),
 * -EINVAL: no regular file or a format without IQ, -EIO */
int sdr_set_record(void *inst, int tx, const char *file);
typedef struct sdr_record_state {
	int		on, error;	/* error: why it ended, -errno */
	double		seconds;
	unsigned long	dropped;	/* samples, the disk was too slow */
} sdr_record_state_t;
int sdr_get_record(void *inst, int tx, sdr_record_state_t *state);
/* It goes on in the next file, with the centre frequency of now; -ENOENT: none runs */
int sdr_record_next(void *inst, int tx);
int sdr_calculate_optimal_rate(int master_rate, double bandwidth);
/* the device of an SDR backend: call before sdr_open() (no channels, the
 * frequencies are the centres, the DSP rate the highest of the programs);
 * nmax: most TX channels. The engine for sdr_backend_start(). */
struct sdr_engine;
void sdr_server_mode(int nmax);
struct sdr_engine *sdr_server_engine(void *inst);
void sdr_server_poll(void *inst);

/* What one direction of the open SDR does */
typedef struct sdr_direction_state {
	int		used;
	const char	*driver;	/* "uhd", "soapy", "rpitx", "rtl", "file", "backend" */
	const char	*duplex;	/* the device: "rx", "tx", "half", "full"; NULL: not known */
	double		centre;		/* middle of the stream (Hz), without the upconverter */
	double		band;		/* programs that take the whole band: its middle (Hz), else 0 */
	double		lo_offset;	/* of the local oscillator from the centre (Hz) */
	int		rate;		/* of the device (S/s), 0 on a backend */
	double		usable;		/* the usable part of the stream (Hz), 0 on a backend */
} sdr_direction_state_t;

typedef struct sdr_state {
	sdr_direction_state_t rx, tx;
	int		dsp_rate;	/* of the channels (S/s) */
	int		channels;
	int		filter_bank;	/* the channels are split by a filter bank */
	int		time_stamps;	/* the device's time stamps are in use */
	/* since sdr_open() */
	unsigned long	rx_overflows;	/* times that received samples were lost */
	unsigned long	tx_underflows, tx_seq_errors, tx_time_errors;	/* the device's events */
	long		rx_dropped, tx_missing;	/* rows of the filter bank */
	int		bias_running;	/* the DC of the reception is being measured */
	double		bias_i, bias_q;	/* and is taken off (1.0 = full scale) */
} sdr_state_t;
/* The state of an instance from sdr_open(); 0, or -ENODEV without one */
int sdr_get_state(void *inst, sdr_state_t *state);
/* the connection to the SDR backend, NULL without one */
struct sdr_client *sdr_get_client(void *inst);
/* Who gets the received samples at the rate of the device, I and Q in turn, in the thread that calls
 * sdr_read() or sdr_server_poll(); NULL: nobody */
void sdr_set_iq_tap(void (*tap)(const float *iq, int num));
/* The same for each channel, at the rate of the channels, before it is demodulated; in the thread that calls sdr_read() */
void sdr_set_channel_tap(void (*tap)(int channel, const float *iq, int num));
/* The counters start at zero again */
void sdr_reset_counters(void *inst);
/* One channel: its frequencies (Hz), its filter's bandwidth and frequency trim; 0 or -ENOENT */
typedef struct sdr_channel_state {
	double		rx_frequency, tx_frequency;	/* 0: not used */
	double		rx_bandwidth, rx_trim;		/* Hz */
	int		am;
} sdr_channel_state_t;
int sdr_get_channel(void *inst, int channel, sdr_channel_state_t *state);

/* SDR capability information */
typedef struct sdr_caps {
	/* Frequency ranges (Hz) - 0 means unknown/unlimited */
	double		rx_freq_min;
	double		rx_freq_max;
	double		tx_freq_min;
	double		tx_freq_max;

	/* Gain ranges (dB) */
	double		rx_gain_min;
	double		rx_gain_max;
	double		tx_gain_min;
	double		tx_gain_max;

	/* Gain element names (space-separated) */
	char		rx_gain_names[256];
	char		tx_gain_names[256];

	/* Upconverter offsets from config (Hz) */
	double		rx_upconverter;
	double		tx_upconverter;

	/* Sample rate ranges */
	double		sample_rate_min;
	double		sample_rate_max;

	/* Flags */
	int		has_rx;
	int		has_tx;
	int		is_split;	/* Separate TX/RX devices */
} sdr_caps_t;

/* Query SDR capabilities from configured device(s)
 * Call after sdr_configure() but before sdr_open()
 * Returns 0 on success, -1 on error */
int sdr_query_caps(sdr_caps_t *caps);


/*
 * The sample timeline, band mode (sdr_open() with channels = 0): which sample
 * is at the antenna when, against the host's CLOCK_MONOTONIC_RAW. A position
 * counts DSP rate samples from sdr_start(): those sdr_read() returned (RX), or
 * those sdr_write() took (TX). Lost RX samples come as zeros, so a position is
 * a time. A line, not a reading: the read and write threads measure it all
 * the time (sdr_timeline.h); a position p is at the antenna at
 *
 *     raw + (p - pos) / rate
 *
 * With the device's fixed delays in it (tuner, ADC, DAC, pin), the same at
 * every run: a program measures them once (a loop back) and adds them.
 * RX: every live device and IQ files. TX: devices that say what they still
 * hold (rpitx; an IQ file written at the rate's time), UHD with time stamps
 * (the device's clock), and every device paced by a blocking send() (UHD or
 * SoapySDR without time stamps, any split): when the sends return, with the
 * device's buffer in it as a fixed delay (delay_unknown). -ENOTSUP for others.
 * 0, -EAGAIN (not known yet: the first readings), -ENOTSUP.
 */
typedef struct sdr_timeline {
	double		pos;		/* a position (DSP samples) */
	double		raw;		/* when it is at the antenna (CLOCK_MONOTONIC_RAW, s) */
	double		rate;		/* DSP samples per raw second (the device's clock against the host's) */
	int		points;		/* the measurement's points (one a window) */
	unsigned long	resets;		/* times it started again (samples lost unseen, the device restarted) */
	int		same_clock;	/* RX and TX on one device: one oscillator, their rates are one */
	int		delay_unknown;	/* TX: a fixed delay not in it, other at each run (the device's
					 * buffer, the line from a blocking send()): a loop back measures it */
	double		lead;		/* TX: s a sample is handed to the device before it is on the
					 * air (the buffer measured behind a blocking send()): what is
					 * written must be at least that much ahead; 0: not known */
} sdr_timeline_t;
int sdr_rx_timeline(void *inst, sdr_timeline_t *tl);
int sdr_tx_timeline(void *inst, sdr_timeline_t *tl);
double sdr_raw_time(void);	/* CLOCK_MONOTONIC_RAW now, s */
/* our TX carrier's error as estimated now, up to a constant (ppm, + = above
 * its frequency; rpitx: its correction's moves since the start minus the
 * Pi's crystal's, as measured against NTP's time). What locks to our TX
 * (phones) moves with it: a receiver on another crystal moves its
 * expectation by its changes. 0, -EAGAIN (no estimate yet) or -ENOTSUP. */
int sdr_tx_freq_error(void *inst, double *ppm);
int sdr_tx_rate_error(void *inst, double *ppm);

#endif /* SDR_H */