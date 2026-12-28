/* SDR processing
 *
 * (C) 2017 by Andreas Eversberg <jolly@eversberg.eu>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

enum paging_signal;

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "../safestring.h"
#include <errno.h>
#include <sys/stat.h>
#include <math.h>
#include <limits.h>
#define __USE_GNU
#include <pthread.h>
extern char *program_invocation_short_name;	/* glibc */
#include <unistd.h>
#include "../libsample/sample.h"
#include "../libfm/fm.h"
#include "../libam/am.h"
#include <osmocom/core/timer.h>
#include "../libmobile/sender.h"
#include "sdr_config.h"
#include "sdr_duplex.h"
#include "sdr.h"
#include "sdr_status.h"
#include "sdr_file.h"
#ifdef HAVE_UHD
#include "uhd.h"
#endif
#ifdef HAVE_SOAPY
#include "soapy.h"
#include <SoapySDR/Constants.h>
#endif
#ifdef HAVE_RPITX
#include "rpitx.h"
#endif
#ifdef HAVE_RTLSDR
#include "rtl.h"
#endif
#include "../liblogging/logging.h"
#include "../libchannels/channelizer.h"
#include "../libchannels/pfb.h"
#include "sdr_engine.h"
#include "sdr_lo.h"
#include "sdr_backend.h"
#include "sdr_priority.h"
#include "sdr_cal.h"
#include "sdr_timeline.h"

/* enable to debug buffer handling */
//#define DEBUG_BUFFER

/* enable to test without oversampling filter */
//#define DISABLE_FILTER

/* limit the IQ level to prevent IIR filter from exceeding range of -1 .. 1 */
#define LIMIT_IQ_LEVEL		0.95

int sdr_rx_overflow = 0;

static int tx_driver;  /* 0=none, 1=uhd, 2=soapy, 3=rpitx */
static double tx_band_shift, rx_band_shift;	/* the band (channels = 0) above the device's centre: retune keeps it */
static double tx_centre, rx_centre;	/* middle of the device's stream (Hz), without the upconverter */
/* counted since sdr_open(); each has one writer */
static volatile unsigned long rx_overflows, tx_underflows, tx_seq_errors, tx_time_errors;
static unsigned long rx_overflows_0, tx_underflows_0, tx_seq_errors_0, tx_time_errors_0;	/* at the last reset */
static long rx_dropped_0, tx_missing_0;
static int rx_driver;  /* 0=none, 1=uhd, 2=soapy, 4=rtl (librtlsdr), 8=IQ file (sdr_file.c) */
static struct {
	int		asked;
	sdr_front_end_t	set;
} front_end[2];	/* RX, TX: what the device answered since the last change */
/* an IQ file's end: every sample of it handed to the ring (the read thread),
 * then all of them read (sdr_read()): a run ends there (sdr_finished()), not
 * when the file is read while the ring still holds its last blocks */
static volatile int rx_file_all_in, rx_file_drained;
static void *file_sdr;	/* the instance on an IQ file (its band retuned by sdr_set_rx_frequency()) */

/* rpitx sends the phase of the IQ signal on one carrier (see rpitx.c):
 * no DC offset to avoid, at most two carriers, the second one weaker. */
static int sdr_tx_is_rpitx(void)
{
#ifdef HAVE_RPITX
	return sdr_config->rpitx || sdr_config->tx_rpitx;
#else
	return 0;
#endif
}

/* Forward declaration for timing function used by threads */
static double get_time(void);
static void *sdr_read_child(void *arg);

/* The streams' timelines (sdr_rx_timeline(), sdr_tx_timeline()): the SDR rate
 * samples counted by the read and the write thread since they started, against
 * the host clock (sdr_timeline.h). RX: when each read returns (late only). TX:
 * after each send, what the driver still holds, if it can tell. */
static sdr_tl_t tl_rx, tl_tx;
/* TX paced by a blocking send() and the device cannot say what it holds
 * (UHD and SoapySDR without TX time stamps, any split): when each send
 * returns, late only as RX; a TX underflow starts it again */
static volatile int tl_tx_sent;
static volatile double tl_tx_lead;	/* s: what a device paced by send() holds (sdr_timeline_t lead) */
#define TL_RX_WINDOW	0.25	/* s */

/* The clock status of a device that gives no device time (all but UHD): the
 * RX stream's samples counted are its time. Of each second the read with the
 * least delay (it only adds), both system clocks read with it: a pair for the
 * clock monitor (sdr_clock_status()), as UHD's RX time stamps give. */
#define RX_PAIR_WINDOW	1.0	/* s */
#define SDR_MAX_PHASES	4096	/* the rate resampler's phases at most (live: its design time) */

static int sdr_one_device(void);
static int rx_pair_w;		/* reads in the window (read thread) */
static double rx_pair_start, rx_pair_d, rx_pair_dev, rx_pair_raw, rx_pair_sys;
static pthread_mutex_t rx_pair_lock = PTHREAD_MUTEX_INITIALIZER;
static sdr_clock_pair_t rx_pair;	/* the last window's (rx_pair_lock) */

static void rx_pair_feed(double dev, double raw, double sys)
{
	double d = raw - dev;

	if (rx_pair_w == 0) {
		rx_pair_start = raw;
		rx_pair_d = d + 1.0;
	}
	rx_pair_w++;
	if (d < rx_pair_d) {
		rx_pair_d = d;
		rx_pair_dev = dev;
		rx_pair_raw = raw;
		rx_pair_sys = sys;
	}
	if (raw - rx_pair_start < RX_PAIR_WINDOW)
		return;
	pthread_mutex_lock(&rx_pair_lock);
	rx_pair.seq++;
	rx_pair.device = rx_pair_dev;
	rx_pair.raw = rx_pair_raw;
	rx_pair.system = rx_pair_sys;
	rx_pair.uncertainty = 0.0;
	pthread_mutex_unlock(&rx_pair_lock);
	rx_pair_w = 0;
}
#define TL_TX_WINDOW	0.1
#define TL_RX_JUMP	2e-3	/* as RXCLK_JUMP_S */
#define TL_TX_JUMP	0.5e-3
#define TL_RX_SETTLE	0.5

/*
 * One device clock for RX and TX (UHD with time stamped TX): the device time
 * of each stream's sample 0, from the device time of its next sample and the
 * samples counted. TX sample c is on the air at tx_dev0 + c / tx rate, RX
 * sample m at rx_dev0 + m / rx rate: exact, no host clock in it. A TX
 * underrun moves tx_dev0 (the time of the samples dropped passes).
 */
static volatile double tx_dev0, rx_dev0;
static volatile int tx_dev0_valid, rx_dev0_valid;

/* samples sent to the TX device and not on the air yet, -1 not known */
static int sdr_tx_queued(void)
{
#ifdef HAVE_RPITX
	if (tx_driver == 3)
		return rpitx_tx_queued();
#endif
	/* an IQ file written at the rate's time: on the air when written */
	if (tx_driver == 8 && !sdr_file_fast())
		return 0;
	return -1;
}

typedef struct sdr_thread {
	int use;
	volatile int running, exit;	/* flags to control exit of threads */
	int buffer_size;
	volatile float *buffer;		/* ring of SDR rate IQ (interleaved float) */
	float *buffer2;			/* chunk between the ring and the device */
	volatile int in, out;		/* in and out pointers (atomic, so no locking required) */
	int max_fill;			/* measure maximum buffer fill */
	double max_fill_timer;		/* timer to display/reset maximum fill */
} sdr_thread_t;

/* Each channel is converted between the SDR rate and the DSP rate by its own
 * channelizer (RX) and synthesizer (TX), libchannels: NCO at the SDR rate,
 * halfband stages, rational resampler. The modulator and demodulator work at
 * 0 Hz at the DSP rate. See docs/CHANNELIZER.md. */
typedef struct sdr_chan {
	double		tx_frequency;	/* frequency used */
	double		rx_frequency;	/* frequency used */
	int		am;		/* use AM instead of FM */
	fm_mod_t	fm_mod;		/* modulator instance */
	fm_demod_t	fm_demod;	/* demodulator instance */
	am_mod_t	am_mod;		/* modulator instance */
	am_demod_t	am_demod;	/* demodulator instance */
	dispmeasparam_t	*dmp_rf_level;
	dispmeasparam_t	*dmp_freq_offset;
	dispmeasparam_t	*dmp_deviation;
	int		rx_init, tx_init;
	channelizer_t	rx_ch;		/* SDR rate -> DSP rate, channel at 0 Hz */
	channelizer_t	tx_ch;		/* DSP rate -> SDR rate, 0 Hz to the channel */
	double		tx_offset, rx_offset;	/* from the SDR centre (tx: engine mode) */
	double		rx_trim;	/* RX frequency trim of the demodulator (Hz), set by the decoder */
	double		rx_bandwidth_req;	/* RX channel filter asked by the decoder (Hz), 0 = not asked (Carson) */
	double		rx_bandwidth;	/* RX channel filter set (Hz), 0 = never changed */
	/* FM: the linear-phase channel filter (sdr_set_rx_shape(), --sdr-rx-channel-filter) */
	resamp_t	rx_fir;
	int		rx_fir_on;
	int		rx_shape;	/* SDR_RX_SHAPE_* */
	double		rx_carson;	/* the channel's own bandwidth (Hz, both sidebands) */
	double		rx_data_hz;	/* DATA: the signal's half width (Hz) */
	double		rx_tol_ppm, rx_tol_hz;	/* DATA: the phone's frequency tolerance (its standard) */
	double		rx_fir_trans;	/* stop - pass (Hz), fixed: the length */
	/* the demodulated frequency's history in 1 ms bins (sdr_rx_burst_offset()) */
	float		*rx_off_sum;	/* RX_OFF_BINS sums (Hz), NULL: none kept */
	int		rx_off_bin;	/* the bin being filled */
	int		rx_off_in;	/* samples in it */
	int		rx_off_len;	/* samples per bin */
	int		rx_off_bins;	/* bins filled, at most RX_OFF_BINS */
	long long	rx_off_total;	/* bins ever filled */
	long long	rx_off_last;	/* ... when the last burst was taken */
} sdr_chan_t;

/* An IQ recording at the SDR rate, of what the device sends or receives. The streaming threads
 * write it; it is started and stopped by the main thread while they run. */
typedef struct iq_record {
	wave_rec_t	*rec;		/* NULL: none */
	char		name[256];
	double		centre;		/* of the file (Hz) */
	int		moved;		/* the device was tuned elsewhere since */
	wave_rec_t	*ending;	/* the last one, written to its end by a thread of its own */
	pthread_t	ending_thread;
} iq_record_t;

static iq_record_t iq_records[2];	/* RX, TX */
static pthread_mutex_t iq_records_lock = PTHREAD_MUTEX_INITIALIZER;	/* held for a block at most */

static void record_iq(int tx, const float *iq, int num, sample_t *spl_i, sample_t *spl_q)
{
	sample_t *spl_list[2] = { spl_i, spl_q };
	iq_record_t *r = &iq_records[tx];
	int s;

	if (!__atomic_load_n(&r->rec, __ATOMIC_ACQUIRE))
		return;
	for (s = 0; s < num; s++) {
		spl_i[s] = iq[2 * s];
		spl_q[s] = iq[2 * s + 1];
	}
	pthread_mutex_lock(&iq_records_lock);
	if (r->rec && __atomic_load_n(&r->rec->fp, __ATOMIC_ACQUIRE))
		wave_write(r->rec, spl_list, num);
	pthread_mutex_unlock(&iq_records_lock);
}

static void *record_end(void *arg)
{
	wave_destroy_record(arg);
	return NULL;
}

/* the last recording that was stopped is in its file */
static void record_wait(iq_record_t *r)
{
	if (!r->ending)
		return;
	pthread_join(r->ending_thread, NULL);
	free(r->ending);
	r->ending = NULL;
}

/* another recording or none (NULL) in place of the one that runs, which is written to its end */
static void record_swap(iq_record_t *r, wave_rec_t *rec)
{
	wave_rec_t *old = r->rec;

	pthread_mutex_lock(&iq_records_lock);
	__atomic_store_n(&r->rec, rec, __ATOMIC_RELEASE);
	pthread_mutex_unlock(&iq_records_lock);
	if (!old)
		return;
	record_wait(r);
	if (pthread_create(&r->ending_thread, NULL, record_end, old) == 0) {
		r->ending = old;
	} else {
		wave_destroy_record(old);
		free(old);
	}
}

static void record_stop(int tx, int wait)
{
	record_swap(&iq_records[tx], NULL);
	if (wait)
		record_wait(&iq_records[tx]);
}

static int record_start(int tx, const char *file, int rate, double centre, int may_fail)
{
	iq_record_t *r = &iq_records[tx];
	wave_rec_opts_t o;
	wave_rec_t *rec;
	int rc;

	rec = calloc(1, sizeof(*rec));
	if (!rec)
		return -ENOMEM;
	memset(&o, 0, sizeof(o));
	o.container = wave_container_of_name(file);
	o.iq = 1;
	o.centre_freq = centre;
	o.may_fail = may_fail;
	rc = wave_create_record_opts(rec, file, rate, 2, 1.0, &o);
	if (rc < 0) {
		free(rec);
		return rc;
	}
	record_swap(r, rec);
	snprintf(r->name, sizeof(r->name), "%s", file);
	r->centre = centre;
	r->moved = 0;
	LOGP(DSDR, LOGL_INFO, "Recording %s IQ (%d S/s, centre %.6f MHz) to: %s\n", tx ? "TX" : "RX", rate, centre / 1e6, file);
	return 0;
}

/* The device is tuned elsewhere: a file has one centre, the next one gets the new */
static void record_retuned(int tx, double centre)
{
	iq_record_t *r = &iq_records[tx];

	if (!r->rec)
		return;
	wave_rec_set_centre(r->rec, centre);
	if (fabs(centre - r->centre) < 0.5)
		return;
	if (!r->moved)
		LOGP(DSDR, LOGL_NOTICE, "The %s IQ recording goes on at %.6f MHz, but its file says %.6f MHz: only a new file (SIGHUP, a split) has the new centre.\n",
		     tx ? "TX" : "RX", centre / 1e6, r->centre / 1e6);
	r->moved = 1;
}

typedef struct sdr {
	int		threads;	/* use threads */
	int		tx_rate;	/* SDR sample rate of TX */
	int		rx_rate;	/* SDR sample rate of RX */
	int		rx_rate_open;	/* ... at the open (sdr_set_rx_rate() at most this) */
	sdr_thread_t	thread_read,
			thread_write;
	sdr_chan_t	*chan;		/* settings for all channels (+ paging channel) */
	int		paging_channel;	/* if set, points to paging channel */
	int		channels;	/* number of frequencies */
	double		amplitude;	/* amplitude of each carrier */
	int		samplerate;	/* sample rate of audio data (DSP rate) */
	int		buffer_size;	/* buffer in audio samples */
	double		interval;	/* how often to process the loop */
	float		*modbuff;	/* DSP rate IQ of one channel (interleaved float) */
	sample_t	*modbuff_I;
	sample_t	*modbuff_Q;
	sample_t	*modbuff_carrier;
	sample_t	*ch_i, *ch_q;	/* DSP rate IQ of one channel (de-interleaved) */
	uint8_t		*zero_power;	/* all 0: a channel's carrier off (paging channel switched) */
	sample_t	*zero_spl;
	int		rx_max_in;	/* most SDR samples for buffer_size DSP samples */
	float		*rx_lin;	/* SDR rate IQ taken from the ring for one sdr_read() */
	int		tx_max_out;	/* most SDR samples from buffer_size DSP samples */
	float		*tx_sum;	/* SDR rate IQ of all channels for one sdr_write() */
	sample_t	*wavespl0;	/* sample buffer for wave recording / playback (SDR rate) */
	sample_t	*wavespl1;
	/* the LO offset to the driver and the band's shift off the DC, per
	 * direction (sdr_lo.c) */
	sdr_lo_plan_t	lo_tx, lo_rx;
	/* what each direction's device carries: the usable band, the analog bandwidth (sdr_lo.c) */
	const sdr_device_rule_t *rule_tx, *rule_rx;
	double		span_tx, span_rx;	/* what the channels take, both sides (Hz, 0: the band) */
	/* channels = 0 (osmoradio, tv, dcf77): the whole usable band, off the
	 * DC by lo_*.band_shift */
	int		band_rx_init, band_tx_init;
	channelizer_t	band_rx, band_tx;
	int		band_rx_pass;	/* band_rx has nothing to do (SDR rate = DSP rate, no shift): the ring as it is */
	/* engine mode: filter banks shared by all channels, run by the device
	 * threads; the program's channels are one group (docs/SDR-BACKEND.md) */
	int		use_engine;
	sdr_engine_t	engine;
	sdr_group_t	*group;
	sample_t	**eng_i, **eng_q;	/* DSP rate samples of every channel (TX: channels + paging) */
	int		eng_n;			/* number of them */
	double		bandwidth;		/* of each channel (Carson) */
	int		eng_chunk;		/* SDR samples per sdr_engine_tx_produce() */
	float		*rx_gap_zero;		/* zeros for lost RX samples (rx_max_in) */
	int		eng_advance;		/* TX: SDR samples the device is kept ahead (time stamps) */
	int		eng_ring_target;	/* TX: DSP samples kept in the group's ring */
	double		eng_report;		/* time of the last missing / dropped report */
	long		eng_missing, eng_dropped;	/* reported so far */
	/* the program side of the group: the engine's own (in-process) or a
	 * backend's view (client: no device, no device threads) */
	sdr_port_t	*port;
	int		use_client;
	int		band_client;	/* a band program (channels = 0) on the backend: one channel, its IQ */
	sdr_client_t	client;
	double		client_check;		/* time the backend was last checked */
} sdr_t;

/* use the filter banks: on request, or (auto) for two or more channels when
 * they fit the rates of every direction used */
static int sdr_engine_wanted(int tx_rate, int rx_rate, int dsp, int nchan)
{
	int fits = (!tx_rate || sdr_engine_bins(tx_rate, dsp, nchan)) && (!rx_rate || sdr_engine_bins(rx_rate, dsp, nchan));

	if (sdr_config->filter_bank == 0)
		return 0;
	if (sdr_config->filter_bank == 1) {
		if (!fits)
			LOGP(DSDR, LOGL_NOTICE, "No filter bank fits SDR rate %d / %d and DSP rate %d (sub-bands must be wider than the DSP rate), using a channelizer per channel.\n", tx_rate, rx_rate, dsp);
		return fits;
	}
	return (nchan >= 2) && fits;
}

static void show_spectrum(const char *direction, double halfbandwidth, double center, double *frequency, double paging_frequency, int num)
{
	char text[80];
	int i, x;

	memset(text, ' ', 79);
	text[79] = '\0';

	// FIXME: better solution
	if (num > 9)
		num = 9;

	for (i = 0; i < num; i++) {
		x = (frequency[i] - center) / halfbandwidth * 39.0 + 39.5;
		if (x >= 0 && x < 79)
			text[x] = '1' + i;
	}
	if (paging_frequency) {
		x = (paging_frequency - center) / halfbandwidth * 39.0 + 39.5;
		if (x >= 0 && x < 79)
			text[x] = 'P';
	}

	LOGP(DSDR, LOGL_INFO, "%s Spectrum:\n%s\n---------------------------------------+---------------------------------------\n", direction, text);
	for (i = 0; i < num; i++)
		LOGP(DSDR, LOGL_INFO, "Frequency %c = %.4f MHz\n", '1' + i, frequency[i] / 1e6);
	if (paging_frequency)
		LOGP(DSDR, LOGL_INFO, "Frequency P = %.4f MHz (Paging Frequency)\n", paging_frequency / 1e6);
}

/* Level of an FM carrier. Equal levels for SDRs. rpitx with two carriers:
 * the first one at 1 / (1 + r), the second one (the second channel or the
 * paging channel) at r / (1 + r). They must not be equal, else the sum of
 * both passes through zero, where its phase jumps. */
static double sdr_tx_amplitude(sdr_t *sdr, int c, int channels)
{
	double r;

	if (!sdr_tx_is_rpitx() || channels + (sdr->paging_channel ? 1 : 0) != 2)
		return sdr->amplitude;
	r = sdr_config->rpitx_ratio;
	return (c == 0) ? 1.0 / (1.0 + r) : r / (1.0 + r);
}

/* An LO offset the driver applies inside the stream puts the LO (its DC,
 * leakage) at centre + offset, which the channel placement (off the
 * centre) does not keep the channels from: say so for a channel on it
 * (SoapySDR applies it or not at open, soapy.c says which). */
static void lo_spur_notice(const char *dir, const sdr_lo_plan_t *p, double centre, int rate, const double *f, int n, double bandwidth)
{
	double spur = centre + p->lo_offset;
	int c;

	if (p->lo_offset == 0.0 || p->lo_outside || fabs(p->lo_offset) >= 0.5 * rate)
		return;
	for (c = 0; c < n; c++)
		if (fabs(f[c] - spur) < bandwidth / 2.0)
			LOGP(DSDR, LOGL_NOTICE, "%s channel %d (%.6f MHz) covers the LO at %.6f MHz (centre + the LO offset %.0f Hz): choose another --sdr-lo-offset, or none for the automatic one.\n",
			     dir, c, f[c] / 1e6, spur / 1e6, p->lo_offset);
}

/* The analog filter is centred on the LO (centre + offset), the band is
 * not: with the LO outside the stream it must reach |offset| + rate / 2
 * on the far side, i.e. a bandwidth of rate + 2 |offset| (B210 cable
 * loopback, 1.92 MS/s, automatic offset: with the bandwidth = rate the band
 * fell by 21 dB towards its far edge, 3 MHz still 2.5 dB, 4 MHz flat within
 * 1.8 dB). A bandwidth given is used as given. */
/* The usable band each side of the centre (Hz): the device's (sdr_lo.c); on a backend the
 * rate is the DSP rate of the client's port, kept at 0.375 as before */
static double usable_half(const sdr_t *sdr, int tx)
{
	int rate = tx ? sdr->tx_rate : sdr->rx_rate;

	if (sdr_config->backend)
		return 0.375 * rate;
	return sdr_usable_half(tx ? sdr->rule_tx : sdr->rule_rx, rate);
}

/* With the LO at the centre, the device's own rule where it has one (sdr_lo.c: the B210 1.5 x
 * the rate, flat to 0.1 dB; the HackRF 0.75 x, its only alias filter; the LimeSDR the span x 1.2,
 * at least 1.4 MHz), else the bandwidth configured (the rate, or one the device lists).
 * Only the UHD, SoapySDR and RTL-SDR opens set an analog bandwidth (rpitx has none). */
#ifdef HAVE_RPITX
/* the calibration store: rpitx is the Pi itself, named by the board's serial */
static void rpitx_cal_device(void)
{
	char serial[64] = "";

	if (sdr_cal_board_serial(serial, sizeof(serial)) < 0)
		serial[0] = '\0';
	sdr_cal_device("rpitx", serial, NULL, NULL, 1, 0);
}
#endif

#if defined(HAVE_UHD) || defined(HAVE_SOAPY) || defined(HAVE_RTLSDR)
static double lo_bandwidth(const char *dir, double bw, int given, const sdr_lo_plan_t *p, int rate, const sdr_device_rule_t *rule, double span)
{
	double need = rate + 2.0 * fabs(p->lo_offset);

	if (given)
		return bw;
	if (!p->lo_outside) {
		if (!rule || (rule->bw_fraction <= 0.0 && rule->bw_span_factor <= 0.0))
			return bw;
		need = sdr_device_bandwidth(rule, rate, span);
		if (need != bw)
			LOGP(DSDR, LOGL_INFO, "%s: analog bandwidth %.0f Hz (%s, the LO at the centre), not %.0f Hz.\n", dir, need, rule->name, bw);
		return need;
	}
	if (bw >= need)
		return bw;
	LOGP(DSDR, LOGL_INFO, "%s: analog bandwidth %.0f Hz (the rate + 2 x the LO offset: the filter is centred on the LO), not %.0f Hz.\n", dir, need, bw);
	return need;
}

/* One device: the bandwidth given for this direction (for_tx), or the same for both */
static double unified_bandwidth(sdr_t *sdr, int tx, int rx, int for_tx)
{
	if (for_tx ? sdr_config->tx_bandwidth_given : sdr_config->rx_bandwidth_given)
		return for_tx ? sdr_config->tx_bandwidth : sdr_config->rx_bandwidth;

	double t = tx ? lo_bandwidth("TX", sdr_config->bandwidth, sdr_config->bandwidth_given, &sdr->lo_tx, sdr->tx_rate, sdr->rule_tx, sdr->span_tx) : 0.0;
	double r = rx ? lo_bandwidth("RX", sdr_config->bandwidth, sdr_config->bandwidth_given, &sdr->lo_rx, sdr->rx_rate, sdr->rule_rx, sdr->span_rx) : 0.0;

	return (t > r) ? t : r;
}
#endif

/* Most samples at the SDR rate 'to' for n samples at the DSP rate 'from'.
 * A channelizer gives at most n * ceil(P/Q) * 2^k (channelizer_tx_max(), RX
 * needs no more), with ceil(P/Q) <= P/Q + 1 and 2^k <= to / from: at most
 * 2 n to / from. */
static int rate_max(int n, int from, int to)
{
	return (int)ceil(2.0 * n * to / from) + 64;
}

/* The device of an SDR backend (sdr_server_mode() before sdr_open() with no
 * channels, the frequencies are the centres): the engine runs in the
 * device threads without channels of its own, the backend registers the
 * programs' groups on it (sdr_server_engine()). */
static int server_nmax;		/* 0: not a backend */

void sdr_server_mode(int nmax)
{
	server_nmax = nmax;
}

sdr_engine_t *sdr_server_engine(void *inst)
{
	sdr_t *sdr = (sdr_t *)inst;

	return (sdr && sdr->use_engine && !sdr->use_client) ? &sdr->engine : NULL;
}

/* --sdr-backend: no device; the channels (by frequency) are registered on
 * the backend that owns the radio, it places them and runs the filter
 * banks; this program exchanges DSP rate samples with it through the
 * shared view, the same as engine mode in-process. The TX level of every
 * channel is the backend's (1 / its most channels, docs/SDR-BACKEND.md). */
/*
 * The FM channels' filter: libfm's IIR at half the Carson bandwidth, or
 * linear phase (libchannels' Kaiser design, 100 dB) on the IQ after the
 * demodulator's shift (its trim), by the channel's shape (sdr_set_rx_shape(),
 * from the program; --sdr-rx-channel-filter overrides):
 * - CARSON (voice, a pager's channel with AFC): flat to the bandwidth asked
 *   / 2 (Carson; the AFC asks wider while hunting);
 * - DATA (a control channel without AFC): flat to the data signal's half
 *   width + the offset its carrier
 *   may have: the phone's tolerance (its standard) + our own frequency's
 *   uncertainty (--sdr-ppm-accuracy; else 5 ppm, with or without --sdr-ppm:
 *   calibration sets the tuning, not the tolerances; then measured from the
 *   received bursts: sdr_set_rx_uncertainty()).
 * Stopped a transition of 0.3 of the Carson half width further. The length is
 * the one of that transition: every width has it (a narrower design is padded),
 * so the delay ((taps - 1) / 2 samples) never changes and a change keeps the
 * samples in the filter (no step). Measured (lib1 A/B, threshold, offsets up to
 * the standard's): NMT FFSK and AMPS RECC decode up to 5x what the IIR does,
 * speech THD at full deviation -74 dB against -30 dB (test_fm_channel_filter).
 */
#define RX_FIR_ATTEN	100.0
#define RX_OFF_BINS	4096	/* the demodulated frequency's history: 1 ms bins (sdr_rx_burst_offset()) */
#define RX_FIR_TRANS	0.3	/* the transition (stop - pass), factor of the Carson bandwidth / 2 */
/* our own frequency's uncertainty (ppm) when --sdr-ppm-accuracy is not given and
 * nothing is measured yet: the same with --sdr-ppm or without (the user's rule:
 * calibration sets the starting point - the tuning - not the tolerances). A
 * narrower start for a calibrated SDR cut a radio far beyond its standard's
 * tolerance and no burst came to widen it (MPT1327 3.3 kHz off: 0 of 1405, C-Netz
 * 2.8 kHz: 0); the received bursts narrow it (rx_measured_ppm) either way.
 * Uncalibrated the B210's TCXO was 4.39 ppm off (5). */
#define SDR_PPM_ACCURACY_DEFAULT	5.0

static double rx_measured_ppm = -1.0;	/* sdr_set_rx_uncertainty(), < 0: none */

/* our own frequency's uncertainty (ppm), and why */
static double rx_own_ppm(const char **why)
{
	if (rx_measured_ppm >= 0.0) {
		*why = "measured from the received bursts";
		return rx_measured_ppm;
	}
	if (sdr_config && sdr_config->ppm_accuracy >= 0.0) {
		*why = "--sdr-ppm-accuracy";
		return sdr_config->ppm_accuracy;
	}
	*why = "the default until the received bursts measure it";
	return SDR_PPM_ACCURACY_DEFAULT;
}

/* the edges for a bandwidth asked (both sidebands, CARSON) or the data width
 * with the offsets (DATA); at most 0.45 of the rate, the pass then keeps the
 * transition (and the length) where it can */
static void rx_fir_edges(const sdr_chan_t *ch, double bw, int rate, double *pass, double *stop)
{
	const char *why;

	if (sdr_config && sdr_config->rx_chan_stop > 0.0) {
		/* A/B (--sdr-rx-channel-filter linear:<pass>,<stop>): fixed factors */
		*stop = sdr_config->rx_chan_stop * bw / 2.0;
		*pass = sdr_config->rx_chan_pass * bw / 2.0;
		if (*stop > 0.45 * rate)
			*stop = 0.45 * rate;
		if (*pass > 0.75 * *stop)
			*pass = 0.75 * *stop;
		return;
	}
	if (ch->rx_shape == SDR_RX_SHAPE_DATA) {
		double f = fabs(ch->rx_frequency) * 1e-6;
		double tol_ppm = ch->rx_tol_ppm, tol_hz = ch->rx_tol_hz;

		if (sdr_config && sdr_config->rx_tol_given) {
			tol_ppm = sdr_config->rx_tol_ppm;
			tol_hz = sdr_config->rx_tol_hz;
		}
		*pass = ch->rx_data_hz + tol_hz + (tol_ppm + rx_own_ppm(&why)) * f;
		/* a wider bandwidth asked (not by the data programs) is kept */
		if (*pass < bw / 2.0 && bw > ch->rx_carson)
			*pass = bw / 2.0;
	} else
		*pass = bw / 2.0;
	*stop = *pass + ch->rx_fir_trans;
	if (*stop > 0.45 * rate) {
		*stop = 0.45 * rate;
		if (*pass > *stop - ch->rx_fir_trans)
			*pass = *stop - ch->rx_fir_trans;
		if (*pass < 0.5 * *stop)
			*pass = 0.5 * *stop;
	}
}

static void rx_fir_process(void *priv, sample_t *I, sample_t *Q, int length)
{
	resamp_t *r = priv;
	int s;

	for (s = 0; s < length; s++)
		resamp_process(r, I[s], Q[s], I + s, Q + s);
}

static void rx_fir_log(const sdr_chan_t *ch, int c, double pass, double stop, int rate)
{
	const char *why;
	double own = rx_own_ppm(&why);

	if (ch->rx_shape == SDR_RX_SHAPE_DATA) {
		int given = sdr_config && sdr_config->rx_tol_given;
		double f = fabs(ch->rx_frequency) * 1e-6;
		double tol = ((given) ? sdr_config->rx_tol_hz : ch->rx_tol_hz) + ((given) ? sdr_config->rx_tol_ppm : ch->rx_tol_ppm) * f;

		LOGP(DSDR, LOGL_INFO, "RX channel %d: linear channel filter (data), flat to +-%.0f Hz: data %.0f Hz + the phone's "
		     "tolerance %.0f Hz%s + ours %.0f Hz (%.2f ppm, %s); stopped from +-%.0f Hz, %d taps (delay %.3f ms)\n",
		     c, pass, ch->rx_data_hz, tol, (given) ? " (--sdr-rx-tolerance)" : "", own * f, own, why,
		     stop, ch->rx_fir.taps, 1000.0 * resamp_delay(&ch->rx_fir) / rate);
	}
	else
		LOGP(DSDR, LOGL_INFO, "RX channel %d: linear channel filter, flat to +-%.0f Hz, stopped from +-%.0f Hz, %d taps (delay %.3f ms)\n",
		     c, pass, stop, ch->rx_fir.taps, 1000.0 * resamp_delay(&ch->rx_fir) / rate);
}

/* the linear filter on a channel (its shape set), instead of the IIR */
static int rx_fir_start(sdr_t *sdr, int c)
{
	sdr_chan_t *ch = &sdr->chan[c];
	double pass, stop;
	int rc;

	ch->rx_fir_trans = RX_FIR_TRANS * ch->rx_carson / 2.0;
	rx_fir_edges(ch, ch->rx_carson, sdr->samplerate, &pass, &stop);
	/* the length of the transition, whatever the width */
	rc = resamp_init_filter_taps(&ch->rx_fir, sdr->samplerate, pass, stop, RX_FIR_ATTEN, 0);
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "RX channel %d: no linear channel filter (%.0f / %.0f Hz at %d S/s), the IIR kept\n", c, pass, stop, sdr->samplerate);
		return rc;
	}
	ch->rx_fir_on = 1;
	ch->rx_bandwidth = ch->rx_carson;
	fm_demod_set_filter(&ch->fm_demod, rx_fir_process, &ch->rx_fir);
	rx_fir_log(ch, c, pass, stop, sdr->samplerate);
	return 0;
}

/* an FM channel's demodulator with libfm's IIR; --sdr-rx-channel-filter
 * linear: the linear one at Carson (a program's shape changes it) */
static int rx_fm_init(sdr_t *sdr, int c, int samplerate, double bandwidth)
{
	sdr_chan_t *ch = &sdr->chan[c];
	int rc;

	ch->rx_carson = bandwidth;
	ch->rx_shape = SDR_RX_SHAPE_IIR;
	rc = fm_demod_init(&ch->fm_demod, samplerate, 0.0, bandwidth);
	if (rc < 0 || bandwidth <= 0.0 || !sdr_config || sdr_config->rx_chan_filter != SDR_RX_FILTER_LINEAR)
		return rc;
	ch->rx_shape = SDR_RX_SHAPE_CARSON;
	return rx_fir_start(sdr, c);
}

/* the shape of an FM channel's filter (SDR_RX_SHAPE_*): DATA with the data
 * signal's half width and the phone's tolerance (ppm of the frequency + Hz).
 * --sdr-rx-channel-filter iir keeps the IIR, linear makes IIR channels CARSON.
 * After sdr_open(), before sdr_start(). Main thread. */
int sdr_set_rx_shape(void *inst, int channel, int shape, double data_hz, double tol_ppm, double tol_hz)
{
	sdr_t *sdr = (sdr_t *)inst;
	sdr_chan_t *ch;

	if (!sdr || channel < 0 || channel >= sdr->channels || !sdr->chan[channel].rx_init || sdr->chan[channel].am)
		return -EINVAL;
	ch = &sdr->chan[channel];
	if (sdr_config && sdr_config->rx_chan_filter == SDR_RX_FILTER_IIR)
		return 0;
	if (shape == SDR_RX_SHAPE_IIR) {
		if (sdr_config && sdr_config->rx_chan_filter == SDR_RX_FILTER_LINEAR)
			return 0;	/* forced linear: stays CARSON */
		if (ch->rx_fir_on) {
			fm_demod_set_filter(&ch->fm_demod, NULL, NULL);
			resamp_exit(&ch->rx_fir);
			ch->rx_fir_on = 0;
		}
		ch->rx_shape = shape;
		return 0;
	}
	if (ch->rx_carson <= 0.0)
		return -EINVAL;
	ch->rx_shape = shape;
	ch->rx_data_hz = data_hz;
	ch->rx_tol_ppm = tol_ppm;
	ch->rx_tol_hz = tol_hz;
	if (ch->rx_fir_on) {
		resamp_exit(&ch->rx_fir);
		ch->rx_fir_on = 0;
	}
	if (rx_fir_start(sdr, channel) < 0) {
		fm_demod_set_filter(&ch->fm_demod, NULL, NULL);
		ch->rx_shape = SDR_RX_SHAPE_IIR;
		return -EINVAL;
	}
	/* a data channel's bursts give the carrier offset (sdr_rx_burst_offset()) */
	if (shape == SDR_RX_SHAPE_DATA && !ch->rx_off_sum) {
		ch->rx_off_len = sdr->samplerate / 1000;
		ch->rx_off_sum = calloc(RX_OFF_BINS, sizeof(*ch->rx_off_sum));
	}
	return 0;
}

/* is the channel's filter the linear one */
int sdr_rx_channel_linear(void *inst, int channel)
{
	sdr_t *sdr = (sdr_t *)inst;

	if (!sdr || channel < 0 || channel >= sdr->channels)
		return 0;
	return sdr->chan[channel].rx_fir_on;
}

double sdr_rx_channel_delay(void *inst, int channel)
{
	sdr_t *sdr = (sdr_t *)inst;

	if (!sdr || channel < 0 || channel >= sdr->channels || !sdr->chan[channel].rx_fir_on)
		return 0.0;
	return resamp_delay(&sdr->chan[channel].rx_fir);
}

/*
 * The latency the SDR path adds, as far as this process knows it (s): tx_s
 * from the samples sdr_write() takes to the antenna, rx_s from the antenna to
 * the samples sdr_read() gives. TX: the buffer the TX is kept ahead with time
 * stamps (UHD, SoapySDR), or the buffer and the DMA ring (rpitx). RX: one
 * device packet (UHD, SoapySDR) or USB transfer (librtlsdr), the main loop's
 * interval, and the channel's linear filter. Returns 0, or -ENOTSUP when a
 * part is outside this process: an IQ file or pipe, an SDR backend process,
 * TX paced by a blocking send (the device's own buffer), a device reached
 * over the network.
 */
int sdr_path_latency(void *inst, int channel, double *tx_s, double *rx_s)
{
	sdr_t *sdr = (sdr_t *)inst;
	double buffer_s, packet_s = 0.0;

	if (!sdr || sdr->use_client || sdr->samplerate <= 0 || sdr->rx_rate <= 0)
		return -ENOTSUP;
	buffer_s = (double)sdr->buffer_size / sdr->samplerate;
	switch (tx_driver) {
#ifdef HAVE_UHD
	case 1:
		if (uhd_tx_device_paced())
			return -ENOTSUP;
		*tx_s = buffer_s;
		break;
#endif
#ifdef HAVE_SOAPY
	case 2:
		if (soapy_tx_device_paced() || soapy_networked(1))
			return -ENOTSUP;
		*tx_s = buffer_s;
		break;
#endif
#ifdef HAVE_RPITX
	case 3:
		*tx_s = buffer_s + rpitx_fifo_seconds();
		break;
#endif
	default:
		return -ENOTSUP;
	}
	switch (rx_driver) {
#ifdef HAVE_UHD
	case 1:
		packet_s = (double)uhd_get_rx_mtu() / sdr->rx_rate;
		break;
#endif
#ifdef HAVE_SOAPY
	case 2:
		if (soapy_networked(0))
			return -ENOTSUP;
		packet_s = (double)soapy_get_rx_mtu() / sdr->rx_rate;
		break;
#endif
#ifdef HAVE_RTLSDR
	case 4:
		packet_s = rtl_transfer_seconds();
		break;
#endif
	default:
		return -ENOTSUP;
	}
	if (packet_s <= 0.0)
		return -ENOTSUP;
	*rx_s = packet_s + sdr->interval / 1000.0 + sdr_rx_channel_delay(inst, channel) / sdr->samplerate;
	return 0;
}

/*
 * The carrier offset of a burst a decoder received (libmobile/rx_offset.c):
 * the mean of the demodulated frequency over the burst, plus the channel's
 * trim. The data signals have no DC (FFSK, Manchester), so the mean is the
 * carrier's offset. A ring of 1 ms means keeps the last RX_OFF_BINS ms.
 */

static void rx_off_feed(sdr_chan_t *ch, const sample_t *f, int n)
{
	int s;

	for (s = 0; s < n; s++) {
		if (ch->rx_off_in == 0)
			ch->rx_off_sum[ch->rx_off_bin] = 0.0f;
		ch->rx_off_sum[ch->rx_off_bin] += f[s];
		if (++ch->rx_off_in == ch->rx_off_len) {
			ch->rx_off_sum[ch->rx_off_bin] /= (float)ch->rx_off_len;
			ch->rx_off_in = 0;
			ch->rx_off_bin = (ch->rx_off_bin + 1) % RX_OFF_BINS;
			if (ch->rx_off_bins < RX_OFF_BINS)
				ch->rx_off_bins++;
			ch->rx_off_total++;
		}
	}
}

/* the burst that ended now (the decoder has just decoded it), duration_s
 * long: its carrier offset (Hz, from the channel's frequency) over its middle
 * 80 % (the decoder's own delay and the filter's shift the window a little).
 * 0 or -EINVAL (no history: not a data channel's linear filter, an AM
 * channel, too short or too long, or the
 * window overlaps the last burst's: words of one message decoded at once).
 * Main thread. */
int sdr_rx_burst_offset(void *inst, int channel, double duration_s, double *hz)
{
	return sdr_rx_burst_offset_at(inst, channel, duration_s, 0.0, hz);
}

/* the same for a burst that ended lag_s before the newest sample (a decoder that finds the end
 * of its burst inside a block already in the history): for data whose mean is not 0 (NRZ) the
 * window must sit on the burst */
int sdr_rx_burst_offset_at(void *inst, int channel, double duration_s, double lag_s, double *hz)
{
	sdr_t *sdr = (sdr_t *)inst;
	sdr_chan_t *ch;
	int bins, skip, use, i, lag;
	double sum = 0.0;

	if (!sdr || channel < 0 || channel >= sdr->channels || sdr->chan[channel].am)
		return -EINVAL;
	ch = &sdr->chan[channel];
	/* kept for a data channel's linear filter only (sdr_set_rx_shape()) */
	if (!ch->rx_off_sum)
		return -EINVAL;
	bins = (int)(duration_s * 1000.0);
	skip = bins / 10;
	use = bins - 2 * skip;
	lag = (int)(lag_s * 1000.0 + 0.5);
	if (lag < 0)
		lag = 0;
	if (use < 5 || bins + lag >= ch->rx_off_bins || ch->rx_off_total - ch->rx_off_last < bins + lag)
		return -EINVAL;
	ch->rx_off_last = ch->rx_off_total;
	for (i = lag + skip; i < lag + skip + use; i++)
		sum += ch->rx_off_sum[(ch->rx_off_bin - 1 - i + 2 * RX_OFF_BINS) % RX_OFF_BINS];
	*hz = sum / use + ch->rx_trim;
	return 0;
}

static void apply_rx_bandwidth(sdr_t *sdr, int channel);

/* our own frequency's uncertainty, measured (ppm; < 0: back to the default):
 * the DATA channels' width follows. Main thread. */
void sdr_set_rx_uncertainty(void *inst, double ppm)
{
	sdr_t *sdr = (sdr_t *)inst;
	int c;

	rx_measured_ppm = ppm;
	if (!sdr)
		return;
	for (c = 0; c < sdr->channels; c++) {
		if (!sdr->chan[c].rx_fir_on || sdr->chan[c].rx_shape != SDR_RX_SHAPE_DATA)
			continue;
		sdr->chan[c].rx_bandwidth = -1.0;	/* recomputed */
		apply_rx_bandwidth(sdr, c);
	}
}

static sdr_t *client_sdr;	/* the instance on an SDR backend */

static int sdr_open_backend(sdr_t *sdr, double *tx_frequency, double *rx_frequency, int *am, int channels, double paging_frequency, int samplerate, int buffer_size, double bandwidth, double max_deviation, double max_modulation, double modulation_index)
{
	double tx_f[SDR_ENGINE_MAX_CHAN], rx_f[SDR_ENGINE_MAX_CHAN];
	int ntx, nrx, nbuf, c, rc, band = !channels;
	char err[256];

	/* a program that takes the band (channels = 0, osmoradio: its own
	 * modulation, IQ at its rate around its frequency) gets one channel at
	 * its frequency; above the backend's DSP rate it is on the chain */
	ntx = tx_frequency ? (band ? 1 : channels + (sdr->paging_channel ? 1 : 0)) : 0;
	nrx = rx_frequency ? (band ? 1 : channels) : 0;
	nbuf = (ntx > nrx) ? ntx : nrx;
	if (nbuf > SDR_ENGINE_MAX_CHAN) {
		LOGP(DSDR, LOGL_ERROR, "%d channels, the SDR backend takes at most %d.\n", nbuf, SDR_ENGINE_MAX_CHAN);
		return -EINVAL;
	}
	for (c = 0; c < ntx; c++)
		tx_f[c] = (band || c < channels) ? tx_frequency[c] : paging_frequency;
	for (c = 0; c < nrx; c++)
		rx_f[c] = rx_frequency[c];
	/* rings as in engine mode: 4 buffers; TX kept at one buffer (the
	 * device's advance is the backend's) */
	/* the program's name (pocsag, nmt, ...) in the backend's log and air time status */
	rc = sdr_client_open(&sdr->client, sdr_config->backend, program_invocation_short_name, samplerate, nrx, rx_f, ntx, tx_f,
			     (int)ceil(4.0 * buffer_size * 1000.0 / samplerate) + 10, buffer_size, err, sizeof(err));
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "%s\n", err);
		return rc;
	}
	sdr->use_client = 1;
	client_sdr = sdr;
	sdr->use_engine = 1;
	sdr->port = &sdr->client.port;
	sdr->eng_ring_target = sdr->port->tx_target;
	sdr->amplitude = sdr->client.tx_scale;
	LOGP(DSDR, LOGL_INFO, "SDR backend '%s': %d RX / %d TX channels registered (RX centre %.6f MHz, TX centre %.6f MHz), TX level 1/%.0f\n",
	     sdr_config->backend, nrx, ntx, sdr->client.rx_centre / 1e6, sdr->client.tx_centre / 1e6, 1.0 / sdr->client.tx_scale);
	if (band) {
		/* the program's IQ goes through as it is (TX scaled to the
		 * channel's level), no modulators here */
		sdr->band_client = 1;
		if (ntx)
			LOGP(DSDR, LOGL_INFO, "TX: %.6f MHz, offset %+.1f kHz, DSP rate %d, on the backend\n", tx_f[0] / 1e6, (tx_f[0] - sdr->client.tx_centre) / 1e3, samplerate);
		if (nrx)
			LOGP(DSDR, LOGL_INFO, "RX: %.6f MHz, offset %+.1f kHz, DSP rate %d, on the backend\n", rx_f[0] / 1e6, (rx_f[0] - sdr->client.rx_centre) / 1e3, samplerate);
		goto buffers;
	}

	/* modulators and demodulators at 0 Hz at the DSP rate */
	for (c = 0; c < ntx; c++) {
		sdr->chan[c].tx_frequency = tx_f[c];
		if (c < channels && am[c]) {
			double gain = modulation_index / 2.0, bias = 1.0 - gain;

			sdr->chan[c].am = 1;
			rc = am_mod_init(&sdr->chan[c].am_mod, samplerate, 0.0, sdr->amplitude * gain, sdr->amplitude * bias);
		} else
			rc = fm_mod_init(&sdr->chan[c].fm_mod, samplerate, 0.0, sdr->amplitude);
		if (rc < 0)
			return rc;
		sdr->chan[c].tx_offset = tx_f[c] - sdr->client.tx_centre;
		sdr->chan[c].tx_init = 1;
		if (fabs(sdr->chan[c].tx_offset) < bandwidth / 2.0)
			LOGP(DSDR, LOGL_NOTICE, "TX %s %d (%.6f MHz) covers the backend's TX centre (LO leakage): choose the backend's centre off the channels.\n", (c < channels) ? "channel" : "paging channel", c, tx_f[c] / 1e6);
		LOGP(DSDR, LOGL_INFO, "TX %s %d: %.6f MHz, offset %+.1f kHz, on the backend\n", (c < channels) ? "channel" : "paging channel", c, tx_f[c] / 1e6, sdr->chan[c].tx_offset / 1e3);
	}
	for (c = 0; c < nrx; c++) {
		sender_t *sender;

		sdr->chan[c].rx_frequency = rx_f[c];
		sdr->chan[c].am = am[c];
		if (am[c])
			rc = am_demod_init(&sdr->chan[c].am_demod, samplerate, 0.0, bandwidth / 2.0, 1.0 / modulation_index);
		else
			rc = rx_fm_init(sdr, c, samplerate, bandwidth);
		if (rc < 0)
			return rc;
		sdr->chan[c].rx_offset = rx_f[c] - sdr->client.rx_centre;
		sdr->chan[c].rx_init = 1;
		LOGP(DSDR, LOGL_INFO, "RX channel %d: %.6f MHz, offset %+.1f kHz, on the backend\n", c, rx_f[c] / 1e6, sdr->chan[c].rx_offset / 1e3);
		/* the backend's centre is its operator's choice: on it sit the
		 * receiver's DC and LO leakage */
		if (fabs(sdr->chan[c].rx_offset) < bandwidth / 2.0)
			LOGP(DSDR, LOGL_NOTICE, "RX channel %d (%.6f MHz) covers the backend's RX centre (DC, LO leakage): choose the backend's centre off the channels.\n", c, rx_f[c] / 1e6);
		/* measurements display, as with a device */
		sender = get_sender_by_empfangsfrequenz(rx_f[c]);
		if (!sender)
			continue;
		sdr->chan[c].dmp_rf_level = display_measurements_add(&sender->dispmeas, "RF Level", "%.1f dB", DISPLAY_MEAS_AVG, DISPLAY_MEAS_LEFT, -96.0, 0.0, -INFINITY);
		if (sdr->chan[c].dmp_rf_level)
			sdr->chan[c].dmp_rf_level->of_sdr = 1;
		if (!am[c]) {
			sdr->chan[c].dmp_freq_offset = display_measurements_add(&sender->dispmeas, "Freq. Offset", "%+.2f KHz", DISPLAY_MEAS_AVG, DISPLAY_MEAS_CENTER, -max_modulation / 1000.0 * 2.0, max_modulation / 1000.0 * 2.0, 0.0);
			if (sdr->chan[c].dmp_freq_offset)
				sdr->chan[c].dmp_freq_offset->of_sdr = 1;
			sdr->chan[c].dmp_deviation = display_measurements_add(&sender->dispmeas, "Deviation", "%.2f KHz", DISPLAY_MEAS_PEAK2PEAK, DISPLAY_MEAS_LEFT, 0.0, max_deviation / 1000.0 * 1.5, max_deviation / 1000.0);
			if (sdr->chan[c].dmp_deviation)
				sdr->chan[c].dmp_deviation->of_sdr = 1;
		}
	}
buffers:
	sdr->eng_i = calloc(nbuf, sizeof(*sdr->eng_i));
	sdr->eng_q = calloc(nbuf, sizeof(*sdr->eng_q));
	if (!sdr->eng_i || !sdr->eng_q)
		return -ENOMEM;
	sdr->eng_n = nbuf;
	for (c = 0; c < nbuf; c++) {
		sdr->eng_i[c] = calloc(buffer_size, sizeof(sample_t));
		sdr->eng_q[c] = calloc(buffer_size, sizeof(sample_t));
		if (!sdr->eng_i[c] || !sdr->eng_q[c])
			return -ENOMEM;
	}
	sdr_status_init(channels, 1.0);
	return 0;
}

/* an IQ file: f +- half within the file's band (centre +- rate / 2), else an error naming its edges;
 * the outer 10 % (the recorder's filter) and the file's DC (the recorder's LO) noticed */
static int file_band_check(const char *what, double f, double half, int notices)
{
	double c = sdr_file_rx_centre(), r = sdr_file_rx_rate(), lo = c - r / 2.0, hi = c + r / 2.0;

	if (f - half < lo || f + half > hi) {
		LOGP(DSDR, LOGL_ERROR, "%s %.6f MHz (%.1f kHz wide): outside the IQ file's band %.6f .. %.6f MHz (centre %.6f MHz, %.0f S/s).\n",
		     what, f / 1e6, 2.0 * half / 1e3, lo / 1e6, hi / 1e6, c / 1e6, r);
		return -EINVAL;
	}
	/* once per frequency (a program that opens again, or retunes, does not repeat them) */
	{
		static double noticed[16];
		static int n_noticed;
		int i;

		for (i = 0; i < n_noticed; i++)
			if (fabs(noticed[i] - f) < 0.5)
				notices = 0;
		if (notices && n_noticed < 16)
			noticed[n_noticed++] = f;
	}
	if (notices && fabs(f - c) + half > 0.4 * r)
		LOGP(DSDR, LOGL_NOTICE, "%s %.6f MHz: in the outer 10 %% of the IQ file's band (the recorder's filter may roll off there).\n", what, f / 1e6);
	if (notices && fabs(f - c) < half)
		LOGP(DSDR, LOGL_NOTICE, "%s %.6f MHz: the IQ file's centre (its DC, the recorder's LO) is in it.\n", what, f / 1e6);
	return 0;
}

/* SoapySDR: the directions planned again without an LO offset, which the
 * device did not apply (1 TX, 2 RX), and whether sdr_open() opens again */
static int sdr_lo_refused, sdr_lo_retry;

#ifdef HAVE_SOAPY
/* after soapy_open(): an LO offset the band was planned with but the device
 * did not apply (soapy.c read it back) leaves the DC where the plan does not
 * expect it: -EAGAIN, to open again, planned without */
static int soapy_lo_check(sdr_t *sdr)
{
	int m = soapy_lo_dropped(), need = 0;

	if ((m & 1) && sdr->lo_tx.lo_offset != 0.0 && !(sdr_lo_refused & 1))
		need |= 1;
	if ((m & 2) && sdr->lo_rx.lo_offset != 0.0 && !(sdr_lo_refused & 2))
		need |= 2;
	if (!need)
		return 0;
	sdr_lo_refused |= need;
	sdr_lo_retry = 1;
	LOGP(DSDR, LOGL_NOTICE, "The device did not apply the %s LO offset the band was planned with: opening it again, planned without one\n",
	     (need == 3) ? "TX and RX" : (need == 1) ? "TX" : "RX");
	return -EAGAIN;
}
#endif

/* The TX channels on the device: its centre frequency (off the channels where the device has a DC), each channel's
 * offset and modulator. Returns -1 on failure */
static int sdr_open_tx_channels(sdr_t *sdr, double *tx_frequency, int *am, int channels, double paging_frequency, int samplerate, double bandwidth, double modulation_index, int tx_file, double *tx_center_p)
{
	double tx_center_frequency = *tx_center_p;
	int rc, c;

	/* calculate required bandwidth (IQ rate) */

	double tx_low_frequency = 0.0, tx_high_frequency = 0.0;
	for (c = 0; c < channels; c++) {
		sdr->chan[c].tx_frequency = tx_frequency[c];
		if (c == 0 || sdr->chan[c].tx_frequency < tx_low_frequency)
			tx_low_frequency = sdr->chan[c].tx_frequency;
		if (c == 0 || sdr->chan[c].tx_frequency > tx_high_frequency)
			tx_high_frequency = sdr->chan[c].tx_frequency;
	}
	if (sdr->paging_channel) {
		sdr->chan[sdr->paging_channel].tx_frequency = paging_frequency;
		if (sdr->chan[sdr->paging_channel].tx_frequency < tx_low_frequency)
			tx_low_frequency = sdr->chan[sdr->paging_channel].tx_frequency;
		if (sdr->chan[sdr->paging_channel].tx_frequency > tx_high_frequency)
			tx_high_frequency = sdr->chan[sdr->paging_channel].tx_frequency;
	}
	tx_center_frequency = (tx_high_frequency + tx_low_frequency) / 2.0;

	if (sdr_tx_is_rpitx()) {
		int carriers = channels + (sdr->paging_channel ? 1 : 0);

		if (carriers > 2) {
			LOGP(DSDR, LOGL_ERROR, "rpitx can send one or two channels, not %d: it has one carrier that only moves in frequency.\n", carriers);
			return -1;
		}
		for (c = 0; c < channels; c++) {
			if (am[c])
				LOGP(DSDR, LOGL_NOTICE, "rpitx cannot modulate the amplitude: AM channel %d only gets the carrier keyed on and off.\n", c);
		}
		if (carriers == 2) {
			double spacing = tx_high_frequency - tx_low_frequency;
			int tx_rate = sdr->tx_rate;

			LOGP(DSDR, LOGL_NOTICE, "rpitx: two channels on one carrier (experimental, see docs/RPITX.md). The second channel at %.2f of the first one's level (--sdr-rpitx-ratio). The first channel should stay on (control channel), the second one may key on and off. One spacing on the far side of the first channel carries mixing products, keep it unused.\n", sdr_config->rpitx_ratio);
			if (spacing > tx_rate / 3.0)
				LOGP(DSDR, LOGL_NOTICE, "rpitx: the spacing of %.0f kHz is more than a third of the sample rate, mixing products fold back near the channels. Increase the sample rate.\n", spacing / 1e3);
		}
	}

	/* prevent channel bandwidth from overlapping with the center frequency,
	 * rpitx makes the carrier directly, it has no DC offset */
	if (channels == 1 && !sdr->paging_channel && sdr_tx_is_rpitx()) {
		LOGP(DSDR, LOGL_INFO, "rpitx: the carrier is the channel frequency.\n");
	} else if (tx_file) {
		/* an IQ file: no DC to keep off, the centre in the middle of the channels */
		LOGP(DSDR, LOGL_INFO, "TX: the IQ file's centre %.6f MHz, in the middle of the channels.\n", tx_center_frequency / 1e6);
	} else if (channels == 1 && !sdr->paging_channel) {
		/* simple: just move off the center by two times half of the bandwidth */
		tx_center_frequency -= 2.0 * bandwidth / 2.0;
		/* Note: tx_low_frequency is kept at old center.
		   Calculation of 'low_side' will become 0.
		   This is correct, since there is no bandwidth
		   below new center frequency.
		 */
		LOGP(DSDR, LOGL_INFO, "We shift center frequency %.0f KHz down (one channel bandwidth, the channel's edge half of it off the center), to prevent channel from overlapping with DC level.\n", bandwidth / 1e3);
	} else {
		/* find two channels that are aside the center */
		double low_dist = 0, high_dist = 0, dist;
		int low_c = -1, high_c = -1;
		for (c = 0; c < channels; c++) {
			dist = fabs(tx_center_frequency - sdr->chan[c].tx_frequency);
			if (round(sdr->chan[c].tx_frequency) >= round(tx_center_frequency)) {
				if (high_c < 0 || dist < high_dist) {
					high_dist = dist;
					high_c = c;
				}
			} else {
				if (low_c < 0 || dist < low_dist) {
					low_dist = dist;
					low_c = c;
				}
			}
		}
		if (sdr->paging_channel) {
			dist = fabs(tx_center_frequency - sdr->chan[sdr->paging_channel].tx_frequency);
			if (round(sdr->chan[sdr->paging_channel].tx_frequency) >= round(tx_center_frequency)) {
				if (high_c < 0 || dist < high_dist) {
					high_dist = dist;
					high_c = sdr->paging_channel;
				}
			} else {
				if (low_c < 0 || dist < low_dist) {
					low_dist = dist;
					low_c = sdr->paging_channel;
				}
			}
		}
		/* new center = center of the two frequencies aside old center */
		if (low_c >= 0 && high_c >= 0) {
			tx_center_frequency =
				((sdr->chan[low_c].tx_frequency) +
				 (sdr->chan[high_c].tx_frequency)) / 2.0;
			LOGP(DSDR, LOGL_INFO, "We move center frequency between the two channels in the middle, to prevent them from overlapping with DC level.\n");
		}
	}

	/* show spectrum */
	int tx_rate = sdr->tx_rate;
	show_spectrum("TX", (double)tx_rate / 2.0, tx_center_frequency, tx_frequency, paging_frequency, channels);

	/* range of TX */
	double low_side, high_side, range;
	low_side = (tx_center_frequency - tx_low_frequency) + bandwidth / 2.0;
	high_side = (tx_high_frequency - tx_center_frequency) + bandwidth / 2.0;
	range = ((low_side > high_side) ? low_side : high_side) * 2.0;
	LOGP(DSDR, LOGL_INFO, "Total bandwidth (two sidebands) for all TX Frequencies: %.0f Hz\n", range);
	sdr->span_tx = range;
	if (range > 2.0 * usable_half(sdr, 1)) {
		LOGP(DSDR, LOGL_NOTICE, "*******************************************************************************\n");
		LOGP(DSDR, LOGL_NOTICE, "The required bandwidth of %.0f Hz exceeds the usable %.0f Hz of the sample rate (%s).\n", range, 2.0 * usable_half(sdr, 1), sdr->rule_tx->name);
		LOGP(DSDR, LOGL_NOTICE, "Please increase samplerate!\n");
		LOGP(DSDR, LOGL_NOTICE, "*******************************************************************************\n");
		return -1;
	}
	LOGP(DSDR, LOGL_INFO, "Using center frequency: TX %.6f MHz\n", tx_center_frequency / 1e6);
	lo_spur_notice("TX", &sdr->lo_tx, tx_center_frequency, sdr->tx_rate, tx_frequency, channels, bandwidth);
	/* modulators at 0 Hz at the DSP rate, each channel's synthesizer
	 * moves it to its offset at the SDR rate (the paging channel has
	 * its own, so states stay continuous when a channel switches) */
	for (c = 0; c < channels + (sdr->paging_channel ? 1 : 0); c++) {
		double tx_offset = sdr->chan[c].tx_frequency - tx_center_frequency;

		if (c < channels) {
			sdr->chan[c].am = am[c];
			if (am[c]) {
				double gain, bias;
				gain = modulation_index / 2.0;
				bias = 1.0 - gain;
				rc = am_mod_init(&sdr->chan[c].am_mod, samplerate, 0.0, sdr->amplitude * gain, sdr->amplitude * bias);
			} else
				rc = fm_mod_init(&sdr->chan[c].fm_mod, samplerate, 0.0, sdr_tx_amplitude(sdr, c, channels));
		} else
			rc = fm_mod_init(&sdr->chan[c].fm_mod, samplerate, 0.0, sdr_tx_amplitude(sdr, c, channels));
		if (rc < 0)
			return -1;
		if (sdr->use_engine) {
			/* registered with the engine by the caller */
			sdr->chan[c].tx_offset = tx_offset;
			LOGP(DSDR, LOGL_INFO, "TX %s %d: %.6f MHz, offset %+.1f kHz, filter bank\n",
			     (c < channels) ? "channel" : "paging channel", c, sdr->chan[c].tx_frequency / 1e6, tx_offset / 1e3);
			continue;
		}
		rc = channelizer_tx_init(&sdr->chan[c].tx_ch, sdr->tx_rate, samplerate, tx_offset, bandwidth, sdr->buffer_size);
		if (rc < 0) {
			LOGP(DSDR, LOGL_ERROR, "TX %s %.6f MHz: %s\n", (c < channels) ? "channel" : "paging channel", sdr->chan[c].tx_frequency / 1e6, channelizer_error());
			return -1;
		}
		sdr->chan[c].tx_init = 1;
		LOGP(DSDR, LOGL_INFO, "TX %s %d: %.6f MHz, offset %+.1f kHz, %d halfband stage(s) to %d S/s%s\n",
		     (c < channels) ? "channel" : "paging channel", c, sdr->chan[c].tx_frequency / 1e6, tx_offset / 1e3,
		     sdr->chan[c].tx_ch.hb_stages, sdr->chan[c].tx_ch.mid_rate, sdr->chan[c].tx_ch.use_resamp ? ", resampler" : "");
	}
	/* show gain */
	LOGP(DSDR, LOGL_INFO, "Using gain: TX %.1f dB\n", sdr_config->tx_gain);

	*tx_center_p = tx_center_frequency;
	return 0;
}

/* The RX channels on the device: its centre frequency, each channel's offset and demodulator. Returns -1 on failure */
static int sdr_open_rx_channels(sdr_t *sdr, double *rx_frequency, int *am, int channels, int samplerate, double bandwidth, double max_deviation, double max_modulation,
				double modulation_index, int rx_file, double *rx_center_p)
{
	double rx_center_frequency = *rx_center_p;
	int rc, c;

	/* calculate required bandwidth (IQ rate) */
	double rx_low_frequency = 0.0, rx_high_frequency = 0.0;
	for (c = 0; c < channels; c++) {
		sdr->chan[c].rx_frequency = rx_frequency[c];
		if (c == 0 || sdr->chan[c].rx_frequency < rx_low_frequency)
			rx_low_frequency = sdr->chan[c].rx_frequency;
		if (c == 0 || sdr->chan[c].rx_frequency > rx_high_frequency)
			rx_high_frequency = sdr->chan[c].rx_frequency;
	}
	rx_center_frequency = (rx_high_frequency + rx_low_frequency) / 2.0;

	if (rx_file) {
		/* an IQ file: its centre, the channels where they are (no DC to avoid) */
		rx_center_frequency = sdr_file_rx_centre();
		if (rx_low_frequency > rx_center_frequency)
			rx_low_frequency = rx_center_frequency;
		if (rx_high_frequency < rx_center_frequency)
			rx_high_frequency = rx_center_frequency;
		for (c = 0; c < channels; c++) {
			if (file_band_check("RX channel", sdr->chan[c].rx_frequency, bandwidth / 2.0, 1) < 0)
				return -1;
		}
	} else
	/* prevent channel bandwidth from overlapping with the center frequency */
	if (channels == 1) {
		/* simple: just move off the center by two times half of the bandwidth */
		rx_center_frequency -= 2.0 * bandwidth / 2.0;
		/* Note: rx_low_frequency is kept at old center.
		   Calculation of 'low_side' will become 0.
		   This is correct, since there is no bandwidth
		   below new center frequency.
		 */
		LOGP(DSDR, LOGL_INFO, "We shift center frequency %.0f KHz down (one channel bandwidth, the channel's edge half of it off the center), to prevent channel from overlapping with DC level.\n", bandwidth / 1e3);
	} else {
		/* find two channels that are aside the center */
		double low_dist, high_dist, dist;
		int low_c = -1, high_c = -1;
		for (c = 0; c < channels; c++) {
			dist = fabs(rx_center_frequency - sdr->chan[c].rx_frequency);
			if (round(sdr->chan[c].rx_frequency) >= round(rx_center_frequency)) {
				if (high_c < 0 || dist < high_dist) {
					high_dist = dist;
					high_c = c;
				}
			} else {
				if (low_c < 0 || dist < low_dist) {
					low_dist = dist;
					low_c = c;
				}
			}
		}
		/* new center = center of the two frequencies aside old center */
		if (low_c >= 0 && high_c >= 0) {
			rx_center_frequency =
				((sdr->chan[low_c].rx_frequency) +
				 (sdr->chan[high_c].rx_frequency)) / 2.0;
			LOGP(DSDR, LOGL_INFO, "We move center frequency between the two channels in the middle, to prevent them from overlapping with DC level.\n");
		}
	}

	/* show spectrum */
	int rx_rate = sdr->rx_rate;
	show_spectrum("RX", (double)rx_rate / 2.0, rx_center_frequency, rx_frequency, 0.0, channels);

	/* range of RX */
	double low_side, high_side, range;
	low_side = (rx_center_frequency - rx_low_frequency) + bandwidth / 2.0;
	high_side = (rx_high_frequency - rx_center_frequency) + bandwidth / 2.0;
	range = ((low_side > high_side) ? low_side : high_side) * 2.0;
	LOGP(DSDR, LOGL_INFO, "Total bandwidth (two sidebands) for all RX Frequencies: %.0f Hz\n", range);
	sdr->span_rx = range;
	if (range > 2.0 * usable_half(sdr, 0)) {
		LOGP(DSDR, LOGL_NOTICE, "*******************************************************************************\n");
		LOGP(DSDR, LOGL_NOTICE, "The required bandwidth of %.0f Hz exceeds the usable %.0f Hz of the sample rate (%s).\n", range, 2.0 * usable_half(sdr, 0), sdr->rule_rx->name);
		LOGP(DSDR, LOGL_NOTICE, "Please increase samplerate!\n");
		LOGP(DSDR, LOGL_NOTICE, "*******************************************************************************\n");
		return -1;
	}
	LOGP(DSDR, LOGL_INFO, "Using center frequency: RX %.6f MHz\n", rx_center_frequency / 1e6);
	lo_spur_notice("RX", &sdr->lo_rx, rx_center_frequency, sdr->rx_rate, rx_frequency, channels, bandwidth);
	/* each channel's channelizer takes it from its offset at the SDR rate
	 * to 0 Hz at the DSP rate, the demodulators work at 0 Hz */
	if (sdr_config->rx_clock_only)
		LOGP(DSDR, LOGL_INFO, "RX: the stream as the TX's clock only: no channels, no demodulators.\n");
	for (c = 0; c < channels && !sdr_config->rx_clock_only; c++) {
		double rx_offset = sdr->chan[c].rx_frequency - rx_center_frequency;

		sdr->chan[c].am = am[c];
		if (am[c])
			rc = am_demod_init(&sdr->chan[c].am_demod, samplerate, 0.0, bandwidth / 2.0, 1.0 / modulation_index); /* bandwidth is only one side band */
		else
			rc = rx_fm_init(sdr, c, samplerate, bandwidth); /* bandwidth are deviation and both sidebands */
		if (rc < 0)
			return -1;
		sdr->chan[c].rx_offset = rx_offset;
		if (sdr->use_engine) {
			/* registered with the engine by the caller */
			LOGP(DSDR, LOGL_INFO, "RX channel %d: %.6f MHz, offset %+.1f kHz, filter bank\n",
			     c, sdr->chan[c].rx_frequency / 1e6, rx_offset / 1e3);
			continue;
		}
		rc = channelizer_rx_init(&sdr->chan[c].rx_ch, sdr->rx_rate, samplerate, rx_offset, bandwidth, sdr->rx_max_in);
		if (rc < 0) {
			LOGP(DSDR, LOGL_ERROR, "RX channel %.6f MHz: %s\n", sdr->chan[c].rx_frequency / 1e6, channelizer_error());
			return -1;
		}
		sdr->chan[c].rx_init = 1;
		LOGP(DSDR, LOGL_INFO, "RX channel %d: %.6f MHz, offset %+.1f kHz, %d halfband stage(s) to %d S/s%s\n",
		     c, sdr->chan[c].rx_frequency / 1e6, rx_offset / 1e3,
		     sdr->chan[c].rx_ch.hb_stages, sdr->chan[c].rx_ch.mid_rate, sdr->chan[c].rx_ch.use_resamp ? ", resampler" : "");
	}
	/* show gain */
	LOGP(DSDR, LOGL_INFO, "Using gain: RX %.1f dB\n", sdr_config->rx_gain);
	/* init measurements display */
	for (c = 0; c < channels; c++) {
		sender_t *sender = get_sender_by_empfangsfrequenz(sdr->chan[c].rx_frequency);
		if (!sender)
			continue;
		sdr->chan[c].dmp_rf_level = display_measurements_add(&sender->dispmeas, "RF Level", "%.1f dB", DISPLAY_MEAS_AVG, DISPLAY_MEAS_LEFT, -96.0, 0.0, -INFINITY);
		if (sdr->chan[c].dmp_rf_level)
			sdr->chan[c].dmp_rf_level->of_sdr = 1;
		if (!am[c]) {
			sdr->chan[c].dmp_freq_offset = display_measurements_add(&sender->dispmeas, "Freq. Offset", "%+.2f KHz", DISPLAY_MEAS_AVG, DISPLAY_MEAS_CENTER, -max_modulation / 1000.0 * 2.0, max_modulation / 1000.0 * 2.0, 0.0);
			if (sdr->chan[c].dmp_freq_offset)
				sdr->chan[c].dmp_freq_offset->of_sdr = 1;
			sdr->chan[c].dmp_deviation = display_measurements_add(&sender->dispmeas, "Deviation", "%.2f KHz", DISPLAY_MEAS_PEAK2PEAK, DISPLAY_MEAS_LEFT, 0.0, max_deviation / 1000.0 * 1.5, max_deviation / 1000.0);
			if (sdr->chan[c].dmp_deviation)
				sdr->chan[c].dmp_deviation->of_sdr = 1;
		}
	}

	*rx_center_p = rx_center_frequency;
	return 0;
}

/* The LO offset of each direction and the band's shift off the DC (a device of its own, not a backend's) */
static void sdr_open_lo_plan(sdr_t *sdr, double *tx_frequency, double *rx_frequency, int channels, int samplerate, int rx_file, int tx_file)
{
	int split = sdr_config->split_mode;
	int tx_given = split ? (sdr_config->tx_lo_offset_given || sdr_config->lo_offset_given) : sdr_config->lo_offset_given;
	int rx_given = split ? (sdr_config->rx_lo_offset_given || sdr_config->lo_offset_given) : sdr_config->lo_offset_given;
	double tx_off = (split && sdr_config->tx_lo_offset_given) ? sdr_config->tx_lo_offset : sdr_config->lo_offset;
	double rx_off = (split && sdr_config->rx_lo_offset_given) ? sdr_config->rx_lo_offset : sdr_config->lo_offset;
	int tx_uhd = split ? sdr_config->tx_uhd : sdr_config->uhd;
	int rx_uhd = split ? sdr_config->rx_uhd : sdr_config->uhd;
	int band = (!channels && !server_nmax) ? samplerate : 0;
	/* SoapySDR: an offset given is handed over (and then taken as applied, so the analog
	 * filter is widened with it); the automatic one only where a bandwidth given is wide
	 * enough for it (the --limesdr presets: 15 MHz at 5 MS/s) - whether the device can
	 * apply one is only known at open, and an unwidened filter tilts the band */
	double tx_bw = (split && sdr_config->tx_bandwidth_given) ? sdr_config->tx_bandwidth : sdr_config->bandwidth;
	double rx_bw = (split && sdr_config->rx_bandwidth_given) ? sdr_config->rx_bandwidth : sdr_config->bandwidth;
	int tx_bw_given = sdr_config->bandwidth_given || (split && sdr_config->tx_bandwidth_given);
	int rx_bw_given = sdr_config->bandwidth_given || (split && sdr_config->rx_bandwidth_given);
	int tx_wide = tx_bw_given && tx_bw >= sdr->tx_rate + 2.0 * fabs(sdr_lo_offset_auto(sdr->tx_rate));
	int rx_wide = rx_bw_given && rx_bw >= sdr->rx_rate + 2.0 * fabs(sdr_lo_offset_auto(sdr->rx_rate));
	int tx_applies = tx_uhd || (!sdr_tx_is_rpitx() && (tx_given || tx_wide));
	/* the RTL (librtlsdr) has no tuning stage after the LO: no offset applies */
	int rx_rtl = split ? sdr_config->rx_rtl : sdr_config->rtl;
	int rx_applies = !rx_rtl && (rx_uhd || rx_given || rx_wide);
	int tx_fits = !sdr->rule_tx->uhd_mcr || sdr_uhd_lo_fits(sdr->tx_rate);
	/* a SoapySDR device that did not apply the offset at the last open:
	 * planned without (sdr_open()) */
	if (sdr_lo_refused & 1)
		tx_given = tx_applies = 0;
	if (sdr_lo_refused & 2)
		rx_given = rx_applies = 0;
	int rx_fits = !sdr->rule_rx->uhd_mcr || sdr_uhd_lo_fits(sdr->rx_rate);

	sdr_lo_plan(&sdr->lo_tx, sdr->tx_rate, tx_given, tx_off, tx_applies, sdr_tx_is_rpitx(), band, tx_fits, sdr_usable_half(sdr->rule_tx, sdr->tx_rate));
	sdr_lo_plan(&sdr->lo_rx, sdr->rx_rate, rx_given, rx_off, rx_applies, 0, band, rx_fits, sdr_usable_half(sdr->rule_rx, sdr->rx_rate));
	/* an IQ file: no LO, nothing to plan (the channels are where the file has them) */
	if (rx_file) {
		memset(&sdr->lo_rx, 0, sizeof(sdr->lo_rx));
		rx_fits = 1;
	}
	if (tx_file) {
		memset(&sdr->lo_tx, 0, sizeof(sdr->lo_tx));
		tx_fits = 1;
	}
	/* the channel plans move a program's own channels off the DC (a narrow
	 * strip), a band program's band too; a backend's clients and
	 * osmoradio's stations stay where they are asked to be */
	if (!tx_given && tx_frequency && !tx_fits)
		LOGP(DSDR, LOGL_NOTICE, "TX: %d S/s is above the master clock / 4 of the device (%s): no LO offset, the LO in the middle of the band (its DC: a few kHz at the centre frequency, keep channels off it; the IQ mirror of a strong channel about 42 dB down on the other side).\n", sdr->tx_rate, sdr->rule_tx->name);
	if (!rx_given && rx_frequency && !rx_fits)
		LOGP(DSDR, LOGL_NOTICE, "RX: %d S/s is above the master clock / 4 of the device (%s): no LO offset, the LO in the middle of the band (its DC: a few kHz at the centre frequency, keep channels off it; the IQ mirror of a strong channel about 42 dB down on the other side).\n", sdr->rx_rate, sdr->rule_rx->name);
	if (tx_frequency && !tx_file)
		LOGP(DSDR, LOGL_INFO, "TX: LO offset %.0f Hz%s (%s)%s\n", sdr->lo_tx.lo_offset,
		     sdr_tx_is_rpitx() ? "" : (sdr->lo_tx.lo_outside ? ": the LO outside the band sent" : ": the DC in the band sent, kept off the channels"),
		     sdr_tx_is_rpitx() ? "rpitx: no LO" : (tx_given ? "given" : "automatic"),
		     sdr->lo_tx.band_no_room ? "; no room to move the band off the DC, it stays at the centre" : "");
	if (rx_frequency && !rx_file)
		LOGP(DSDR, LOGL_INFO, "RX: LO offset %.0f Hz%s (%s)%s\n", sdr->lo_rx.lo_offset,
		     sdr->lo_rx.lo_outside ? ": the LO outside the band received" : ": the DC in the band received, kept off the channels",
		     rx_given ? "given" : "automatic",
		     sdr->lo_rx.band_no_room ? "; no room to move the band off the DC, it stays at the centre" : "");
	if ((sdr->lo_tx.band_no_room && !sdr_config->rx_only) || (sdr->lo_rx.band_no_room && !sdr_config->tx_only))
		LOGP(DSDR, LOGL_NOTICE, "The band (%d S/s) is too wide for the SDR rate to move it off the DC: the DC is in the middle of it. A higher SDR rate, or an LO offset the device applies, avoids that.\n", samplerate);
}

/* The rings of the device threads and the work buffers. Returns -1 without memory */
static int sdr_open_buffers(sdr_t *sdr)
{
	/* RX ring of SDR rate IQ, 4 x buffer_size of headroom for the main loop jitter */
	if (!sdr_config->tx_only) {
		LOGP(DSDR, LOGL_NOTICE, "Allocating RX thread buffers\n");
		memset(&sdr->thread_read, 0, sizeof(sdr->thread_read));
		sdr->thread_read.buffer_size = sdr->rx_max_in * 2 * 4 + 2;
		sdr->thread_read.buffer = calloc(sdr->thread_read.buffer_size, sizeof(*sdr->thread_read.buffer));
		sdr->thread_read.buffer2 = calloc(sdr->thread_read.buffer_size, sizeof(*sdr->thread_read.buffer2));
		sdr->rx_lin = calloc(sdr->rx_max_in * 2, sizeof(*sdr->rx_lin));
		sdr->rx_gap_zero = calloc(sdr->rx_max_in * 2, sizeof(*sdr->rx_gap_zero));
		if (!sdr->thread_read.buffer || !sdr->thread_read.buffer2 || !sdr->rx_lin || !sdr->rx_gap_zero) {
			LOGP(DSDR, LOGL_ERROR, "No mem!\n");
			return -1;
		}
		sdr->thread_read.in = sdr->thread_read.out = 0;
	} else
		LOGP(DSDR, LOGL_INFO, "Skipping RX buffer allocation (TX-only mode)\n");
	/* TX ring of SDR rate IQ. It holds 3 x buffer_size: sdr_get_tosend()
	 * allows fill + tosend up to 2 x buffer_size (catch-up in time stamp
	 * mode); the third is margin, device paced mode keeps the fill at
	 * buffer_size, so the latency is unchanged. */
	if (!sdr_config->rx_only) {
		LOGP(DSDR, LOGL_NOTICE, "Allocating TX thread buffers\n");
		memset(&sdr->thread_write, 0, sizeof(sdr->thread_write));
		sdr->thread_write.buffer_size = sdr->tx_max_out * 2 * 3 + 2;
		sdr->thread_write.buffer = calloc(sdr->thread_write.buffer_size, sizeof(*sdr->thread_write.buffer));
		sdr->thread_write.buffer2 = calloc(sdr->tx_max_out * 2, sizeof(*sdr->thread_write.buffer2));
		sdr->tx_sum = calloc(sdr->tx_max_out * 2, sizeof(*sdr->tx_sum));
		if (!sdr->thread_write.buffer || !sdr->thread_write.buffer2 || !sdr->tx_sum) {
			LOGP(DSDR, LOGL_ERROR, "No mem!\n");
			return -1;
		}
		sdr->thread_write.in = sdr->thread_write.out = 0;
	} else
		LOGP(DSDR, LOGL_INFO, "Skipping TX buffer allocation (RX-only mode)\n");

	/* alloc fm modulation buffers */
	sdr->modbuff = calloc(sdr->buffer_size * 2, sizeof(*sdr->modbuff));
	if (!sdr->modbuff) {
		LOGP(DSDR, LOGL_ERROR, "NO MEM!\n");
		return -1;
	}
	sdr->modbuff_I = calloc(sdr->buffer_size, sizeof(*sdr->modbuff_I));
	if (!sdr->modbuff_I) {
		LOGP(DSDR, LOGL_ERROR, "NO MEM!\n");
		return -1;
	}
	sdr->modbuff_Q = calloc(sdr->buffer_size, sizeof(*sdr->modbuff_Q));
	if (!sdr->modbuff_Q) {
		LOGP(DSDR, LOGL_ERROR, "NO MEM!\n");
		return -1;
	}
	sdr->modbuff_carrier = calloc(sdr->buffer_size, sizeof(*sdr->modbuff_carrier));
	if (!sdr->modbuff_carrier) {
		LOGP(DSDR, LOGL_ERROR, "NO MEM!\n");
		return -1;
	}
	/* wave recording / playback of the IQ at the SDR rate */
	{
		int wmax = (sdr->rx_max_in > sdr->tx_max_out) ? sdr->rx_max_in : sdr->tx_max_out;

		sdr->wavespl0 = calloc(wmax, sizeof(*sdr->wavespl0));
		sdr->wavespl1 = calloc(wmax, sizeof(*sdr->wavespl1));
	}
	sdr->ch_i = calloc(sdr->buffer_size, sizeof(*sdr->ch_i));
	sdr->ch_q = calloc(sdr->buffer_size, sizeof(*sdr->ch_q));
	sdr->zero_power = calloc(sdr->buffer_size, sizeof(*sdr->zero_power));
	sdr->zero_spl = calloc(sdr->buffer_size, sizeof(*sdr->zero_spl));
	if (!sdr->wavespl0 || !sdr->wavespl1 || !sdr->ch_i || !sdr->ch_q || !sdr->zero_power || !sdr->zero_spl) {
		LOGP(DSDR, LOGL_ERROR, "NO MEM!\n");
		return -1;
	}

	return 0;
}

/* Engine mode: the program's channels as one group of the engine. Returns -1 on failure */
static int sdr_open_engine_group(sdr_t *sdr, double *tx_frequency, double *rx_frequency, int channels, int samplerate, int buffer_size)
{
	int c;

	int ntx = tx_frequency ? channels + (sdr->paging_channel ? 1 : 0) : 0;
	int nrx = (rx_frequency && !sdr_config->rx_clock_only) ? channels : 0, nbuf = (ntx > nrx) ? ntx : nrx;
	double tx_off[SDR_ENGINE_MAX_CHAN], rx_off[SDR_ENGINE_MAX_CHAN];

	if (nbuf > SDR_ENGINE_MAX_CHAN) {
		LOGP(DSDR, LOGL_ERROR, "%d channels, the filter bank engine takes at most %d.\n", nbuf, SDR_ENGINE_MAX_CHAN);
		return -1;
	}
	for (c = 0; c < ntx; c++)
		tx_off[c] = sdr->chan[c].tx_offset;
	for (c = 0; c < nrx; c++)
		rx_off[c] = sdr->chan[c].rx_offset;
	/* rings: 4 buffers of DSP samples; TX kept at one buffer (its latency) */
	sdr->group = sdr_engine_group_add(&sdr->engine, samplerate, nrx, rx_off, ntx, tx_off,
					  (int)ceil(4.0 * buffer_size * 1000.0 / samplerate) + 10, buffer_size);
	if (!sdr->group) {
		LOGP(DSDR, LOGL_ERROR, "Filter bank engine: %s\n", sdr_engine_error());
		return -1;
	}
	sdr->port = &sdr->group->port;
	for (c = 0; c < ntx; c++)
		sdr->chan[c].tx_init = 1;
	for (c = 0; c < nrx; c++)
		sdr->chan[c].rx_init = 1;
	sdr->eng_i = calloc(nbuf, sizeof(*sdr->eng_i));
	sdr->eng_q = calloc(nbuf, sizeof(*sdr->eng_q));
	if (!sdr->eng_i || !sdr->eng_q) {
		LOGP(DSDR, LOGL_ERROR, "NO MEM!\n");
		return -1;
	}
	sdr->eng_n = nbuf;
	for (c = 0; c < nbuf; c++) {
		sdr->eng_i[c] = calloc(buffer_size, sizeof(sample_t));
		sdr->eng_q[c] = calloc(buffer_size, sizeof(sample_t));
		if (!sdr->eng_i[c] || !sdr->eng_q[c]) {
			LOGP(DSDR, LOGL_ERROR, "NO MEM!\n");
			return -1;
		}
	}
	/* TX latency of one buffer: the device a few blocks ahead
	 * (at least 5 ms, 4 UHD packets), the group's ring the rest */
	if (ntx) {
		double adv = 0.005, buf = (double)buffer_size / samplerate;

		if (4.0 * 2040 / sdr->tx_rate > adv)
			adv = 4.0 * 2040 / sdr->tx_rate;
		if (adv > buf / 2.0)
			adv = buf / 2.0;
		sdr->eng_advance = (int)(adv * sdr->tx_rate);
		sdr->eng_ring_target = buffer_size - (int)(adv * samplerate);
		LOGP(DSDR, LOGL_INFO, "TX latency %.1f ms: %.1f ms in the device, %.1f ms in the filter bank ring\n",
		     buf * 1e3, adv * 1e3, (buf - adv) * 1e3);
	}
	for (c = 0; c < ntx; c++)
		LOGP(DSDR, LOGL_INFO, "TX %s %d: filter bank sub-band %d\n", (c < channels) ? "channel" : "paging channel", c, sdr->group->tx[c].bin);
	for (c = 0; c < nrx; c++)
		LOGP(DSDR, LOGL_INFO, "RX channel %d: filter bank sub-band %d\n", c, sdr->group->rx[c].bin);

	return 0;
}

/* The devices of both directions opened by their drivers: one device, or one per direction (split mode).
 * Returns -1 on failure */
static int sdr_open_devices(sdr_t *sdr, double actual_tx_center, double actual_rx_center)
{
	int rc;

	if (sdr_config->split_mode) {
		/* Split mode: open TX and RX devices independently, possibly with different drivers */
#ifdef HAVE_UHD
		if (sdr_config->tx_uhd) {
			rc = uhd_open(sdr_config->tx_channel, sdr_config->tx_device_args, sdr_config->tx_stream_args, sdr_config->tx_tune_args, sdr_config->tx_antenna, NULL, sdr_config->tx_clock_source, actual_tx_center, 0.0, sdr->lo_tx.lo_offset, (double)sdr_config->tx_samplerate, sdr_config->tx_gain, 0.0, lo_bandwidth("TX", sdr_config->tx_bandwidth, sdr_config->tx_bandwidth_given || sdr_config->bandwidth_given, &sdr->lo_tx, sdr->tx_rate, sdr->rule_tx, sdr->span_tx), 0.0, sdr_config->timestamps);
			if (rc)
				return -1;
			tx_driver = 1;
		}
#endif
#ifdef HAVE_SOAPY
		if (sdr_config->tx_soapy) {
			rc = soapy_open(sdr_config->tx_channel, sdr_config->tx_device_args, sdr_config->tx_stream_args, sdr_config->tx_tune_args, sdr_config->tx_antenna, NULL, sdr_config->tx_clock_source, actual_tx_center, 0.0, sdr->lo_tx.lo_offset, (double)sdr_config->tx_samplerate, sdr_config->tx_gain, 0.0, lo_bandwidth("TX", sdr_config->tx_bandwidth, sdr_config->tx_bandwidth_given || sdr_config->bandwidth_given, &sdr->lo_tx, sdr->tx_rate, sdr->rule_tx, sdr->span_tx), 0.0, sdr_config->timestamps);
			if (!rc)
				rc = soapy_lo_check(sdr);
			if (rc)
				return -1;
			tx_driver = 2;
		}
#endif
#ifdef HAVE_RPITX
		if (sdr_config->tx_rpitx) {
			double rpitx_freq = actual_tx_center;

			rpitx_cal_device();
			if (sdr_config->tx_ppm != 0.0) {
				rpitx_freq = actual_tx_center * (1.0 + sdr_config->tx_ppm / 1e6);
				LOGP(DSDR, LOGL_INFO, "Applying TX PPM correction %.3f for rpitx: %.0f Hz -> %.0f Hz\n", sdr_config->tx_ppm, actual_tx_center, rpitx_freq);
			}
			rc = rpitx_open(rpitx_freq, (double)sdr_config->tx_samplerate, sdr_config->tx_gain, sdr_config->rpitx_drive);
			if (rc)
				return -1;
			tx_driver = 3;
			rpitx_set_keying(sdr_config->rpitx_keying);
		}
#endif
#ifdef HAVE_UHD
		if (sdr_config->rx_uhd) {
			rc = uhd_open(sdr_config->rx_channel, sdr_config->rx_device_args, sdr_config->rx_stream_args, sdr_config->rx_tune_args, NULL, sdr_config->rx_antenna, sdr_config->rx_clock_source, 0.0, actual_rx_center, sdr->lo_rx.lo_offset, (double)sdr_config->rx_samplerate, 0.0, sdr_config->rx_gain, 0.0, lo_bandwidth("RX", sdr_config->rx_bandwidth, sdr_config->rx_bandwidth_given || sdr_config->bandwidth_given, &sdr->lo_rx, sdr->rx_rate, sdr->rule_rx, sdr->span_rx), sdr_config->timestamps);
			if (rc)
				return -1;
			rx_driver = 1;
		}
#endif
#ifdef HAVE_SOAPY
		if (sdr_config->rx_soapy) {
			rc = soapy_open(sdr_config->rx_channel, sdr_config->rx_device_args, sdr_config->rx_stream_args, sdr_config->rx_tune_args, NULL, sdr_config->rx_antenna, sdr_config->rx_clock_source, 0.0, actual_rx_center, sdr->lo_rx.lo_offset, (double)sdr_config->rx_samplerate, 0.0, sdr_config->rx_gain, 0.0, lo_bandwidth("RX", sdr_config->rx_bandwidth, sdr_config->rx_bandwidth_given || sdr_config->bandwidth_given, &sdr->lo_rx, sdr->rx_rate, sdr->rule_rx, sdr->span_rx), sdr_config->timestamps);
			if (!rc)
				rc = soapy_lo_check(sdr);
			if (rc)
				return -1;
			rx_driver = 2;
		}
#endif
#ifdef HAVE_RTLSDR
		if (sdr_config->rx_rtl) {
			rc = rtl_open(sdr_config->rx_device_args, actual_rx_center, (double)sdr_config->rx_samplerate, sdr_config->rx_gain, lo_bandwidth("RX", sdr_config->rx_bandwidth, sdr_config->rx_bandwidth_given || sdr_config->bandwidth_given, &sdr->lo_rx, sdr->rx_rate, sdr->rule_rx, sdr->span_rx), sdr->lo_rx.lo_offset);
			if (rc)
				return -1;
			rx_driver = 4;
		}
#endif
	} else {
		/* Single-device mode (including TX-only / RX-only) */
#ifdef HAVE_UHD
		if (sdr_config->uhd) {
			rc = uhd_open(sdr_config->channel, sdr_config->device_args, sdr_config->stream_args, sdr_config->tune_args, sdr_config->tx_antenna, sdr_config->rx_antenna, sdr_config->clock_source, actual_tx_center, actual_rx_center, (actual_rx_center != 0.0) ? sdr->lo_rx.lo_offset : sdr->lo_tx.lo_offset, sdr_config->samplerate, sdr_config->tx_gain, sdr_config->rx_gain, unified_bandwidth(sdr, actual_tx_center != 0.0, actual_rx_center != 0.0, 1), unified_bandwidth(sdr, actual_tx_center != 0.0, actual_rx_center != 0.0, 0), sdr_config->timestamps);
			if (rc)
				return -1;
			if (actual_tx_center != 0.0)
				tx_driver = 1;
			if (actual_rx_center != 0.0)
				rx_driver = 1;
		}
#endif
#ifdef HAVE_SOAPY
		if (sdr_config->soapy) {
			rc = soapy_open(sdr_config->channel, sdr_config->device_args, sdr_config->stream_args, sdr_config->tune_args, sdr_config->tx_antenna, sdr_config->rx_antenna, sdr_config->clock_source, actual_tx_center, actual_rx_center, (actual_rx_center != 0.0) ? sdr->lo_rx.lo_offset : sdr->lo_tx.lo_offset, sdr_config->samplerate, sdr_config->tx_gain, sdr_config->rx_gain, unified_bandwidth(sdr, actual_tx_center != 0.0, actual_rx_center != 0.0, 1), unified_bandwidth(sdr, actual_tx_center != 0.0, actual_rx_center != 0.0, 0), sdr_config->timestamps);
			if (!rc)
				rc = soapy_lo_check(sdr);
			if (rc)
				return -1;
			if (actual_tx_center != 0.0)
				tx_driver = 2;
			/* soapy_open() leaves the RX out where it would only be the TX's clock and gives no time */
			if (actual_rx_center != 0.0 && !sdr_config->tx_only)
				rx_driver = 2;
		}
#endif
#ifdef HAVE_RPITX
		if (sdr_config->rpitx) {
			double rpitx_freq = actual_tx_center;

			rpitx_cal_device();
			if (sdr_config->tx_ppm != 0.0) {
				rpitx_freq = actual_tx_center * (1.0 + sdr_config->tx_ppm / 1e6);
				LOGP(DSDR, LOGL_INFO, "Applying TX PPM correction %.3f for rpitx: %.0f Hz -> %.0f Hz\n", sdr_config->tx_ppm, actual_tx_center, rpitx_freq);
			}
			rc = rpitx_open(rpitx_freq, (double)sdr_config->samplerate, sdr_config->tx_gain, sdr_config->rpitx_drive);
			if (rc)
				return -1;
			tx_driver = 3;
			rpitx_set_keying(sdr_config->rpitx_keying);
		}
#endif
#ifdef HAVE_RTLSDR
		/* RX only (sdr_configure() made it so) */
		if (sdr_config->rtl && actual_rx_center != 0.0) {
			rc = rtl_open(sdr_config->device_args, actual_rx_center, (double)sdr_config->samplerate, sdr_config->rx_gain, unified_bandwidth(sdr, 0, 1, 0), sdr->lo_rx.lo_offset);
			if (rc)
				return -1;
			rx_driver = 4;
		}
#endif
	}

	return 0;
}

/* The SDR rate of each direction against the DSP rate, the largest block of each, the device rules. Returns -1 on failure */
static int sdr_open_rates(sdr_t *sdr, int samplerate, int buffer_size, int channels)
{
	/* SDR rate of each direction (split mode: each device its own) */
	sdr->tx_rate = (sdr_config->split_mode && sdr_config->tx_samplerate) ? sdr_config->tx_samplerate : sdr_config->samplerate;
	sdr->rx_rate = (sdr_config->split_mode && sdr_config->rx_samplerate) ? sdr_config->rx_samplerate : sdr_config->samplerate;
	/* on a backend the SDR rate is its own: here only DSP rate samples */
	if (sdr_config->backend)
		sdr->tx_rate = sdr->rx_rate = samplerate;
	if (sdr->tx_rate < samplerate || sdr->rx_rate < samplerate) {
		LOGP(DSDR, LOGL_ERROR, "The SDR sample rate (TX %d, RX %d) must be at least the DSP sample rate %d (-s).\n", sdr->tx_rate, sdr->rx_rate, samplerate);
		return -1;
	}
	/* a live radio: a resampler of many phases takes seconds and a GB to
	 * design (1083333 against 270833: 5 s, 1.1 GB a direction). Refused,
	 * naming a rate that does. (osmoconvert, offline, may take its time.) */
	for (int d = 0; d < 2; d++) {
		int r = d ? sdr->rx_rate : sdr->tx_rate;
		int ph = channelizer_phases(r, samplerate);

		if (ph > SDR_MAX_PHASES) {
			int m = (int)((double)r / samplerate + 0.5);

			LOGP(DSDR, LOGL_ERROR, "%s: the SDR rate %d and the DSP rate %d have no small ratio (the resampler would need %d phases, at most %d): an SDR rate of a whole multiple of the DSP rate (%d) does.\n",
			     d ? "RX" : "TX", r, samplerate, ph, SDR_MAX_PHASES, (m < 1 ? 1 : m) * samplerate);
			return -1;
		}
	}
	if (sdr->tx_rate % samplerate)
		LOGP(DSDR, LOGL_NOTICE, "TX: SDR rate %d is not an integer multiple of the DSP rate %d: rational resampling (an integer multiple is cheaper).\n", sdr->tx_rate, samplerate);
	if (sdr->rx_rate % samplerate && sdr->rx_rate != sdr->tx_rate)
		LOGP(DSDR, LOGL_NOTICE, "RX: SDR rate %d is not an integer multiple of the DSP rate %d: rational resampling (an integer multiple is cheaper).\n", sdr->rx_rate, samplerate);
	sdr->rx_max_in = rate_max(buffer_size, samplerate, sdr->rx_rate);
	sdr->tx_max_out = rate_max(buffer_size, samplerate, sdr->tx_rate);
	sdr->rx_rate_open = sdr->rx_rate;
	/* what each direction's device carries (sdr_lo.c) */
	sdr->rule_tx = sdr_config_device_rule(1);
	sdr->rule_rx = sdr_config_device_rule(0);
	/* the span the channels take is set with their range (the channel plans); a band: its rate */
	sdr->span_tx = sdr->span_rx = channels ? 0.0 : (double)samplerate;

	return 0;
}

/* A backend's device: the engine without channels of its own, for up to server_nmax channels of the programs.
 * Returns -1 on failure */
static int sdr_open_server_engine(sdr_t *sdr, double *tx_frequency, double *rx_frequency, int samplerate, int buffer_size, int rx_file, double *tx_center, double *rx_center)
{
	double tx_center_frequency = *tx_center, rx_center_frequency = *rx_center;
	int rc;
	int tx_r = tx_frequency ? sdr->tx_rate : 0, rx_r = rx_frequency ? sdr->rx_rate : 0;
	int max_block = (sdr->rx_max_in > sdr->tx_max_out) ? sdr->rx_max_in : sdr->tx_max_out;

	if (tx_frequency)
		tx_center_frequency = tx_frequency[0];
	if (rx_frequency)
		rx_center_frequency = rx_frequency[0];
	/* an IQ file: its centre (the bands' offsets from it, sdr_device_centre()) */
	if (rx_frequency && rx_file) {
		if (fabs(rx_center_frequency - sdr_file_rx_centre()) >= 0.5)
			LOGP(DSDR, LOGL_NOTICE, "RX: the centre is the IQ file's %.6f MHz, not %.6f MHz.\n", sdr_file_rx_centre() / 1e6, rx_center_frequency / 1e6);
		rx_center_frequency = sdr_file_rx_centre();
	}
	if (sdr_tx_is_rpitx()) {
		LOGP(DSDR, LOGL_ERROR, "SDR backend: rpitx makes its own carrier, it cannot carry the programs' channels.\n");
		return -1;
	}
	if ((tx_r && !sdr_engine_bins(tx_r, samplerate, server_nmax)) || (rx_r && !sdr_engine_bins(rx_r, samplerate, server_nmax))) {
		LOGP(DSDR, LOGL_ERROR, "SDR backend: no filter bank fits SDR rate %d / %d and DSP rate %d (sub-bands must be wider than the DSP rate).\n", tx_r, rx_r, samplerate);
		return -1;
	}
	rc = sdr_engine_init(&sdr->engine, rx_r, tx_r, samplerate, server_nmax, max_block);
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "Filter bank engine: %s\n", sdr_engine_error());
		return -1;
	}
	sdr->use_engine = 1;
	/* TX: the device a few blocks ahead, as in engine mode */
	if (tx_r) {
		double adv = 0.005, buf = (double)buffer_size / samplerate;

		if (4.0 * 2040 / sdr->tx_rate > adv)
			adv = 4.0 * 2040 / sdr->tx_rate;
		if (adv > buf / 2.0)
			adv = buf / 2.0;
		sdr->eng_advance = (int)(adv * sdr->tx_rate);
	}
	LOGP(DSDR, LOGL_INFO, "SDR backend: filter banks for up to %d TX channels at DSP rates up to %d, centre TX %.6f MHz, RX %.6f MHz\n",
	     server_nmax, samplerate, tx_center_frequency / 1e6, rx_center_frequency / 1e6);
	*tx_center = tx_center_frequency;
	*rx_center = rx_center_frequency;

	return 0;
}

/* Engine mode: the filter banks of the program's channels, where they pay off. Returns -1 on failure */
static int sdr_open_engine(sdr_t *sdr, double *tx_frequency, double *rx_frequency, int channels, int samplerate)
{
	int rc;
	int ntx = channels + (sdr->paging_channel ? 1 : 0);
	/* RX as the clock only: no RX filter bank */
	int tx_r = tx_frequency ? sdr->tx_rate : 0, rx_r = (rx_frequency && !sdr_config->rx_clock_only) ? sdr->rx_rate : 0;

	if (!sdr_tx_is_rpitx() && sdr_engine_wanted(tx_r, rx_r, samplerate, ntx)) {
		int max_block = (sdr->rx_max_in > sdr->tx_max_out) ? sdr->rx_max_in : sdr->tx_max_out;

		rc = sdr_engine_init(&sdr->engine, rx_r, tx_r, samplerate, ntx, max_block);
		if (rc < 0) {
			LOGP(DSDR, LOGL_ERROR, "Filter bank engine: %s\n", sdr_engine_error());
			return -1;
		}
		sdr->use_engine = 1;
		if (tx_r)
			LOGP(DSDR, LOGL_INFO, "TX filter bank: %d sub-bands of %.1f kHz at %d S/s, %d taps per branch\n",
			     sdr->engine.bank_tx.m, (double)tx_r / sdr->engine.bank_tx.m / 1e3, pfb_bin_rate(&sdr->engine.bank_tx), sdr->engine.bank_tx.t);
		if (rx_r)
			LOGP(DSDR, LOGL_INFO, "RX filter bank: %d sub-bands of %.1f kHz at %d S/s, %d taps per branch\n",
			     sdr->engine.bank_rx.m, (double)rx_r / sdr->engine.bank_rx.m / 1e3, pfb_bin_rate(&sdr->engine.bank_rx), sdr->engine.bank_rx.t);
	}

	return 0;
}

static void *sdr_open_internal(int direction, const char *device, double *tx_frequency, double *rx_frequency, int *am, int channels, double paging_frequency, int samplerate, int buffer_size, double interval, double max_deviation, double max_modulation, double modulation_index)
{
	sdr_t *sdr;
	double bandwidth;
	double tx_center_frequency = 0.0, rx_center_frequency = 0.0;
	int rx_file = sdr_file_rx_active();	/* the RX device is an IQ file: its centre, no LO plan */
	int tx_file = (sdr_config->tx_file != NULL);	/* the TX device is an IQ file: no LO plan, no DC */
	int rc;

	(void)direction;
	(void)device;

	LOGP(DSDR, LOGL_DEBUG, "Open SDR device\n");

	bandwidth = 2.0 * (max_deviation + max_modulation);
	if (bandwidth)
		LOGP(DSDR, LOGL_INFO, "Require bandwidth of each channel is 2 * (%.1f deviation + %.1f modulation) = %.1f KHz\n", max_deviation / 1e3, max_modulation / 1e3, bandwidth / 1e3);

	sdr = calloc(1, sizeof(*sdr));
	if (!sdr) {
		LOGP(DSDR, LOGL_ERROR, "NO MEM!\n");
		goto error;
	}
	sdr->channels = channels;
	sdr->amplitude = 1.0 / (double)channels;
	sdr->samplerate = samplerate;
	sdr->bandwidth = bandwidth;
	sdr->buffer_size = buffer_size;
	sdr->interval = interval;
	sdr->threads = 1; /* always required, because write may block */

	if (sdr_open_rates(sdr, samplerate, buffer_size, channels) < 0)
		goto error;

	/* the LO offset and the band's shift off the DC, per direction
	 * (sdr_lo.c): UHD applies an LO offset (its DSP moves the signal
	 * back); SoapySDR only knows at open whether it can, so the band is
	 * kept off the DC as without; rpitx has no LO */
	if (!sdr_config->backend)
		sdr_open_lo_plan(sdr, tx_frequency, rx_frequency, channels, samplerate, rx_file, tx_file);

	if (sdr_open_buffers(sdr) < 0)
		goto error;

	/* special case where we use a paging frequency */
	if (paging_frequency) {
		/* add extra paging channel */
		sdr->paging_channel = channels;
	}

	/* create list of channel states */
	if (channels) {
		sdr->chan = calloc(channels + (sdr->paging_channel != 0), sizeof(*sdr->chan));
		if (!sdr->chan) {
			LOGP(DSDR, LOGL_ERROR, "NO MEM!\n");
			goto error;
		}
	}

	/* swap links, if required */
	if (sdr_config->swap_links) {
		double *temp;
		LOGP(DSDR, LOGL_NOTICE, "Sapping RX and TX frequencies!\n");
		temp = rx_frequency;
		rx_frequency = tx_frequency;
		tx_frequency = temp;
	}

	/* Suppress unused direction for TX-only / RX-only modes */
	if (sdr_config->tx_only) {
		LOGP(DSDR, LOGL_NOTICE, "TX-only mode: suppressing RX frequency\n");
		rx_frequency = NULL;
	}
	if (sdr_config->rx_only) {
		LOGP(DSDR, LOGL_NOTICE, "RX-only mode: suppressing TX frequency\n");
		tx_frequency = NULL;
	}

	/* channels on a backend: no device */
	if (sdr_config->backend) {
		/* the main loop still makes the TX samples, the backend's rings are short */
		sdr_priority_radio(tx_frequency != NULL);
		if (sdr_open_backend(sdr, tx_frequency, rx_frequency, am, channels, paging_frequency, samplerate, buffer_size, bandwidth, max_deviation, max_modulation, modulation_index) < 0)
			goto error;
		return sdr;
	}

	/* a backend's device: the engine without channels of its own; the
	 * DSP rate given is the highest the programs may use */
	if (server_nmax && !channels) {
		if (sdr_open_server_engine(sdr, tx_frequency, rx_frequency, samplerate, buffer_size, rx_file, &tx_center_frequency, &rx_center_frequency) < 0)
			goto error;
	} else
	if (tx_frequency && !channels) {
		/* channels = 0: the caller's IQ is the whole band around its
		 * frequency, band_shift above the centre (off the DC) */
		tx_center_frequency = tx_frequency[0] - sdr->lo_tx.band_shift;
		if (sdr->lo_tx.band_shift != 0.0)
			LOGP(DSDR, LOGL_INFO, "TX: the band %+.1f kHz off the centre %.6f MHz (off the DC)\n", sdr->lo_tx.band_shift / 1e3, tx_center_frequency / 1e6);
		rc = channelizer_tx_init(&sdr->band_tx, sdr->tx_rate, samplerate, sdr->lo_tx.band_shift, 2.0 * CHANNELIZER_PASS * samplerate, sdr->buffer_size);
		if (rc < 0) {
			LOGP(DSDR, LOGL_ERROR, "TX: %s\n", channelizer_error());
			goto error;
		}
		sdr->band_tx_init = 1;
	}

	/* engine mode: the filter banks run in the device threads; the channels
	 * are registered as one group after their offsets are known (below) */
	if (channels && sdr_open_engine(sdr, tx_frequency, rx_frequency, channels, samplerate) < 0)
		goto error;

	if (tx_frequency && channels && sdr_open_tx_channels(sdr, tx_frequency, am, channels, paging_frequency, samplerate, bandwidth, modulation_index, tx_file, &tx_center_frequency) < 0)
		goto error;

	if (rx_frequency && !channels && !server_nmax && rx_file) {
		/* an IQ file: the band where the file has it (its offset from the file's centre) */
		double half = CHANNELIZER_PASS * samplerate;

		rx_center_frequency = sdr_file_rx_centre();
		sdr->lo_rx.band_shift = rx_frequency[0] - rx_center_frequency;
		if (file_band_check("RX", rx_frequency[0], half, 1) < 0)
			goto error;
		LOGP(DSDR, LOGL_INFO, "RX: the band at %.6f MHz, %+.1f kHz off the IQ file's centre %.6f MHz\n",
		     rx_frequency[0] / 1e6, sdr->lo_rx.band_shift / 1e3, rx_center_frequency / 1e6);
	} else
	if (rx_frequency && !channels && !server_nmax) {
		rx_center_frequency = rx_frequency[0] - sdr->lo_rx.band_shift;
		if (sdr->lo_rx.band_shift != 0.0)
			LOGP(DSDR, LOGL_INFO, "RX: the band %+.1f kHz off the centre %.6f MHz (off the DC)\n", sdr->lo_rx.band_shift / 1e3, rx_center_frequency / 1e6);
	}
	if (rx_frequency && channels && sdr_open_rx_channels(sdr, rx_frequency, am, channels, samplerate, bandwidth, max_deviation, max_modulation, modulation_index, rx_file, &rx_center_frequency) < 0)
		goto error;

	/* engine mode: the program's channels as one group (a backend's
	 * device has none, its programs register theirs) */
	if (sdr->use_engine && channels && sdr_open_engine_group(sdr, tx_frequency, rx_frequency, channels, samplerate, buffer_size) < 0)
		goto error;

	if (rx_frequency && !channels && !server_nmax && !sdr_config->rx_clock_only) {
		/* channels = 0: the whole usable band around the centre to the caller */
		rc = channelizer_rx_init(&sdr->band_rx, sdr->rx_rate, samplerate, sdr->lo_rx.band_shift, 2.0 * CHANNELIZER_PASS * samplerate, sdr->rx_max_in);
		if (rc < 0) {
			LOGP(DSDR, LOGL_ERROR, "RX: %s\n", channelizer_error());
			goto error;
		}
		sdr->band_rx_init = 1;
		/* no stage, no NCO step: its output is its input, bit for bit */
		sdr->band_rx_pass = (sdr->band_rx.hb_stages == 0 && !sdr->band_rx.use_resamp && sdr->band_rx.offset == 0.0);
	}

	/* IQ wave recordings at the SDR rate (sent to / received from the device), with the centre
	 * frequency and the start time (WAV auxi, .sdriq, SigMF): an IQ file device reads them back */
	if (tx_frequency && sdr_config->write_iq_tx_wave && record_start(1, sdr_config->write_iq_tx_wave, sdr->tx_rate, tx_center_frequency, 0) < 0) {
		LOGP(DSDR, LOGL_ERROR, "Failed to create TX WAVE recording instance!\n");
		goto error;
	}
	if (rx_frequency && sdr_config->write_iq_rx_wave && record_start(0, sdr_config->write_iq_rx_wave, sdr->rx_rate, rx_center_frequency, 0) < 0) {
		LOGP(DSDR, LOGL_ERROR, "Failed to create RX WAVE recording instance!\n");
		goto error;
	}

	/* IQ and spectrum display of the SDR rate IQ */
	display_iq_init(sdr->rx_rate);
	display_spectrum_init(sdr->rx_rate, rx_center_frequency);

	/* (the LO offsets: sdr->lo_tx / lo_rx, logged above) */
	rx_band_shift = sdr->lo_rx.band_shift;
	tx_band_shift = sdr->lo_tx.band_shift;

	/* Apply upconverter offset only when center frequency is set (i.e., that direction is used) */
	double actual_tx_center = (tx_center_frequency != 0.0) ? tx_center_frequency + sdr_config->tx_upconverter : 0.0;
	double actual_rx_center = (rx_center_frequency != 0.0) ? rx_center_frequency + sdr_config->rx_upconverter : 0.0;

	if (sdr_config->tx_upconverter != 0.0 && tx_center_frequency != 0.0) {
		LOGP(DSDR, LOGL_INFO, "Upconverter TX: %.6f MHz + %.6f MHz = %.6f MHz (SDR tuning)\n",
		     tx_center_frequency / 1e6, sdr_config->tx_upconverter / 1e6, actual_tx_center / 1e6);
	}
	if (sdr_config->rx_upconverter != 0.0 && rx_center_frequency != 0.0) {
		LOGP(DSDR, LOGL_INFO, "Upconverter RX: %.6f MHz + %.6f MHz = %.6f MHz (SDR tuning)\n",
		     rx_center_frequency / 1e6, sdr_config->rx_upconverter / 1e6, actual_rx_center / 1e6);
	}

	/* the radio path's priority (sdr_priority.c), checked at every start with a device (one
	 * log line), before the device is opened: the threads the driver starts and libsdr's TX
	 * and RX threads inherit it from this (the main) thread. Raised only when it transmits:
	 * the TX buffer is what must not run dry (an RX-only run has the RX ring; and
	 * recalibrate analyses in its main thread, for seconds) */
	if (sdr_config->uhd || sdr_config->soapy || sdr_config->rpitx || sdr_config->rtl
	 || sdr_config->tx_uhd || sdr_config->tx_soapy || sdr_config->tx_rpitx
	 || sdr_config->rx_uhd || sdr_config->rx_soapy || sdr_config->rx_rtl)
		sdr_priority_radio(tx_center_frequency != 0.0);

	/* Reset per-direction driver tracking */
	tx_driver = 0;
	rx_driver = 0;
	memset(front_end, 0, sizeof(front_end));
	/* the calibration store: the drivers report their devices as they open them */
	sdr_cal_reset();

	if (sdr_open_devices(sdr, actual_tx_center, actual_rx_center) < 0)
		goto error;

	/* an IQ file as a direction's device (the other one live, split mode, or a file too) */
	if (rx_file && rx_frequency) {
		rx_driver = 8;
		file_sdr = sdr;
	}
	if (tx_file && tx_frequency) {
		if (sdr_file_tx_open(sdr->tx_rate, tx_center_frequency) < 0)
			goto error;
		tx_driver = 8;
	}

	/* Initialize SDR status monitoring */
	sdr_status_init(channels, 1.0);
	sdr_status_iq_counters(sdr_config->iq_status);
	tx_centre = tx_center_frequency;
	rx_centre = rx_center_frequency;
	sdr_reset_counters(sdr);

	/* FFT-based spectral measurement is configured from main.c after sdr_open,
	 * using the same data path as the scan engine (decimated DSP-rate IQ). */

	return sdr;

error:
	sdr_close(sdr);
	return NULL;
}

void *sdr_open(int direction, const char *audiodev, double *tx_frequency, double *rx_frequency, int *am, int channels, double paging_frequency, int samplerate, int buffer_size, double interval, double max_deviation, double max_modulation, double modulation_index)
{
	void *p;

	sdr_lo_refused = 0;
	sdr_lo_retry = 0;
	/* the program's -T / -R (sdr_config_directions()) */
	if (sdr_config_apply_directions() < 0)
		return NULL;
#ifdef HAVE_SOAPY
	soapy_lo_dropped_clear();
#endif
	p = sdr_open_internal(direction, audiodev, tx_frequency, rx_frequency, am, channels, paging_frequency, samplerate, buffer_size, interval, max_deviation, max_modulation, modulation_index);
	if (!p && sdr_lo_retry) {
		/* once more, the band planned without the LO offset the device did not apply */
		sdr_lo_retry = 0;
#ifdef HAVE_SOAPY
		soapy_lo_dropped_clear();
#endif
		p = sdr_open_internal(direction, audiodev, tx_frequency, rx_frequency, am, channels, paging_frequency, samplerate, buffer_size, interval, max_deviation, max_modulation, modulation_index);
	}
	return p;
}

/* The DC of the reception: the main thread starts and clears it, the thread that reads measures it */
static struct {
	pthread_mutex_t	lock;
	int		on;	/* atomic: measured or taken off */
	int		count;	/* samples measured */
	double		i, q;	/* sums until all samples are counted, then the DC */
} bias = { .lock = PTHREAD_MUTEX_INITIALIZER };

static void bias_restart(int on)
{
	pthread_mutex_lock(&bias.lock);
	bias.count = 0;
	bias.i = bias.q = 0.0;
	__atomic_store_n(&bias.on, on, __ATOMIC_RELEASE);
	pthread_mutex_unlock(&bias.lock);
}

void calibrate_bias(void)
{
	bias_restart(1);
}

void clear_bias(void)
{
	bias_restart(0);
}

/* Set RX frequency on the active SDR backend */
static double rx_retune_done;	/* when the last RX retune returned (get_time()) */
static char client_refused[200];
#define CLIENT_TUNE_MS	1000	/* longer than a device needs for another band */

const char *sdr_frequency_refused(void)
{
	return client_refused;
}

void sdr_rx_frequency_limits(double *lowest, double *highest)
{
	const sdr_t *sdr = file_sdr;
	double half;

	*lowest = 0.0;
	*highest = INFINITY;
	if (client_sdr) {
		sdr_front_msg_t m;

		if (sdr_client_front(&client_sdr->client, 0, &m) < 0 || !m.magic || (m.live && !m.shared))
			return;
		half = m.usable / 2.0 - CHANNELIZER_PASS * client_sdr->samplerate;
		*lowest = m.centre - half;
		*highest = m.centre + half;
		return;
	}
	if (rx_driver != 8 || !sdr)
		return;
	half = sdr_file_rx_rate() / 2.0 - CHANNELIZER_PASS * sdr->samplerate;
	*lowest = sdr_file_rx_centre() - half;
	*highest = sdr_file_rx_centre() + half;
}

static int client_tune(int tx, double freq)
{
	const sdr_port_t *port = &client_sdr->client.port;
	int rc;

	client_refused[0] = '\0';
	if ((tx ? port->n_tx : port->n_rx) != 1) {
		snprintf(client_refused, sizeof(client_refused), "only a program with one %s channel can be tuned", tx ? "transmit" : "receive");
		return -ENOTSUP;
	}
	rc = sdr_client_tune(&client_sdr->client, tx, 0, freq, CLIENT_TUNE_MS, client_refused, sizeof(client_refused));
	if (rc < 0)
		LOGP(DSDR, LOGL_NOTICE, "%s %.6f MHz: %s\n", tx ? "TX" : "RX", freq / 1e6, client_refused);
	return rc;
}

int sdr_set_rx_frequency(double freq)
{
	int rc = -ENODEV;

	if (client_sdr)
		return client_tune(0, freq);
	/* an IQ file: its centre stays, the band moves to its new offset in the file */
	if (rx_driver == 8) {
		sdr_t *sdr = file_sdr;

		if (!sdr || !sdr->band_rx_init) {
			LOGP(DSDR, LOGL_ERROR, "Cannot set the RX frequency: the channels of an IQ file are where they were opened.\n");
			return -EINVAL;
		}
		/* the same offset: nothing to do (a retune per window of recalibrate) */
		if (fabs(freq - sdr_file_rx_centre() - sdr->lo_rx.band_shift) < 0.5) {
			rx_retune_done = get_time();
			return 0;
		}
		/* the notices (the outer 10 %, the DC) once per frequency, the error always */
		if (file_band_check("RX", freq, CHANNELIZER_PASS * sdr->samplerate, 1) < 0)
			return -EINVAL;
		channelizer_exit(&sdr->band_rx);
		rc = channelizer_rx_init(&sdr->band_rx, sdr->rx_rate, sdr->samplerate, freq - sdr_file_rx_centre(), 2.0 * CHANNELIZER_PASS * sdr->samplerate, sdr->rx_max_in);
		if (rc < 0) {
			sdr->band_rx_init = 0;
			LOGP(DSDR, LOGL_ERROR, "RX: %s\n", channelizer_error());
			return rc;
		}
		sdr->band_rx_pass = 0;
		sdr->lo_rx.band_shift = rx_band_shift = freq - sdr_file_rx_centre();
		rx_retune_done = get_time();
		return 0;
	}
	/* the band (channels = 0) is off the DC: the device that much lower */
	freq -= rx_band_shift;
#ifdef HAVE_UHD
	if (rx_driver == 1)
		rc = uhd_set_rx_frequency(freq);
	else
#endif
#ifdef HAVE_SOAPY
	if (rx_driver == 2)
		rc = soapy_set_rx_frequency(freq);
	else
#endif
#ifdef HAVE_RTLSDR
	if (rx_driver == 4)
		rc = rtl_set_rx_frequency(freq);
	else
#endif
		LOGP(DSDR, LOGL_ERROR, "Cannot set the RX frequency: no RX device is open\n");
	rx_retune_done = get_time();
	/* the stream goes on through the retune, its deliveries may not (an
	 * RTL-SDR's USB transfers: 50 us against the count, measured): the RX
	 * timeline continues, so what is placed by it (a TX) does not move */
	if (rc == 0) {
		sdr_tl_continue(&tl_rx);
		rx_centre = freq - sdr_config->rx_upconverter;
		record_retuned(0, rx_centre);
	}
	return rc;
}

/* Measured on the B210 (UHD 4.8, 1 MS/s): a step within a band returns in
 * 3 ms, another band in 100-120 ms; for as long as the call takes, the
 * stream carries exact zeros (no gap reported: they come from the device or
 * UHD, not from the gap fill here); the first samples at the new frequency
 * are in the ring 1-3 ms after the return, their level settles within
 * 2.5 ms. */
long sdr_rx_settle(void *inst, double settle_sec)
{
	sdr_t *sdr = (sdr_t *)inst;
	long dropped = 0;
	int avail, last = 0;

	if (!sdr || !sdr->thread_read.buffer)
		return 0;
	/* an IQ file: a retune is a new offset, nothing to settle, nothing dropped */
	if (rx_driver == 8)
		return 0;
	while (1) {
		/* the ring's samples so far: dropped (the read side owns out) */
		__sync_synchronize();
		avail = ((sdr->thread_read.in - sdr->thread_read.out + sdr->thread_read.buffer_size) % sdr->thread_read.buffer_size) / 2;
		sdr->thread_read.out = (sdr->thread_read.out + 2 * avail) % sdr->thread_read.buffer_size;
		dropped += avail;
		if (last)
			break;
		/* once more after the time: what came until then */
		if (get_time() >= rx_retune_done + settle_sec)
			last = 1;
		else
			usleep(1000);
	}
	/* the band channelizer's kept output is from before, too */
	if (sdr->band_rx_init)
		sdr->band_rx.fifo_len = 0;
	return dropped;
}

/* the rate, and the analog bandwidth with it, on the open device */
static int set_device_rx_rate(int __attribute__((unused)) rate)
{
	int rc = -ENOTSUP;
#if defined(HAVE_UHD) || defined(HAVE_SOAPY) || defined(HAVE_RTLSDR)
	double bw = (sdr_config->bandwidth_given || sdr_config->rx_bandwidth_given) ? 0.0 : (double)rate;
#endif
#ifdef HAVE_UHD
	if (rx_driver == 1)
		rc = uhd_set_rx_rate((double)rate, bw);
#endif
#ifdef HAVE_SOAPY
	if (rx_driver == 2)
		rc = soapy_set_rx_rate((double)rate, bw);
#endif
#ifdef HAVE_RTLSDR
	if (rx_driver == 4)
		rc = rtl_set_rx_rate((double)rate, bw);
#endif
	return rc;
}

int sdr_set_rx_rate(void *inst, int rate)
{
	sdr_t *sdr = (sdr_t *)inst;
	double t0 = get_time();
	int rc, running;
	const char *why = NULL;

	if (!sdr)
		return -EINVAL;
	if (rate == sdr->rx_rate)
		return 0;
	if (sdr->use_client || sdr->use_engine || sdr->channels != 0)
		why = "only a band receiver (channels = 0) on its own device";
	else if (tx_driver != 0)
		why = "RX only (the TX stream keeps its rate)";
	else if (!sdr->band_rx_init || !sdr->band_rx_pass || sdr->samplerate != sdr->rx_rate)
		why = "only a band that passes unchanged (DSP rate = SDR rate, no shift)";
	else if (sdr->lo_rx.lo_offset != 0.0)
		why = "no LO offset (it was planned for the rate of the open)";
	else if (rate > sdr->rx_rate_open || rate <= 0)
		why = "at most the rate of the open (the buffers are sized for it)";
	else if (iq_records[0].rec)
		why = "an IQ recording has one rate";
	if (why) {
		LOGP(DSDR, LOGL_ERROR, "Cannot change the RX rate to %d S/s without reopening: %s\n", rate, why);
		return -ENOTSUP;
	}
	/* the read thread stopped: it calls the driver's receive */
	running = sdr->threads && sdr->thread_read.running;
	if (running) {
		sdr->thread_read.running = 0;
		while (sdr->thread_read.exit == 0)
			usleep(1000);
	}
	rc = set_device_rx_rate(rate);
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "RX rate %d S/s not set, the reception goes on with %d S/s\n", rate, sdr->rx_rate);
		if (set_device_rx_rate(sdr->rx_rate) < 0)
			LOGP(DSDR, LOGL_ERROR, "RX rate %d S/s not set again\n", sdr->rx_rate);
	} else {
		sdr->rx_rate = rate;
		sdr->samplerate = rate;
		front_end[0].asked = 0;
		sdr_config->samplerate = rate;
		if (!sdr_config->bandwidth_given)
			sdr_config->bandwidth = rate;
	}
	/* the ring's backlog is from the old rate; sdr_rx_settle() counts from here */
	sdr->thread_read.out = sdr->thread_read.in;
	sdr->band_rx.fifo_len = 0;
	rx_retune_done = get_time();
	if (running) {
		pthread_t tid;

		sdr->thread_read.running = 1;
		sdr->thread_read.exit = 0;
		if (pthread_create(&tid, NULL, sdr_read_child, inst) != 0) {
			sdr->thread_read.running = 0;
			LOGP(DSDR, LOGL_ERROR, "Failed to create the read thread again\n");
			return -EIO;
		}
		pthread_setname_np(tid, "sdr_rx");
	}
	if (rc < 0)
		return rc;
	LOGP(DSDR, LOGL_INFO, "RX rate %d S/s, changed in %.1f ms without a reopen\n", rate, 1000.0 * (get_time() - t0));
	return 0;
}

/* Set TX frequency on the active SDR backend */
int sdr_set_tx_frequency(double freq)
{
	int rc = -ENODEV;

	if (client_sdr)
		return client_tune(1, freq);
	freq -= tx_band_shift;
#ifdef HAVE_UHD
	if (tx_driver == 1)
		rc = uhd_set_tx_frequency(freq);
	else
#endif
#ifdef HAVE_SOAPY
	if (tx_driver == 2)
		rc = soapy_set_tx_frequency(freq);
	else
#endif
		LOGP(DSDR, LOGL_ERROR, "Cannot set the TX frequency: %s\n", tx_driver ? "this device sends on the one it was opened at" : "no TX device is open");
	if (rc == 0) {
		tx_centre = freq - sdr_config->tx_upconverter;
		record_retuned(1, tx_centre);
	}
	return rc;
}

int sdr_get_front_end(int tx, sdr_front_end_t *f)
{
	sdr_front_end_t set = { .gain = NAN, .gain_min = NAN, .gain_max = NAN, .bandwidth = NAN };
	int driver = tx ? tx_driver : rx_driver;
	int rc = driver ? -ENOTSUP : -ENODEV;

	if (!front_end[!!tx].asked) {
#ifdef HAVE_UHD
		if (driver == 1)
			rc = uhd_get_front_end(tx, &set);
#endif
#ifdef HAVE_SOAPY
		if (driver == 2)
			rc = soapy_get_front_end(tx, &set);
#endif
#ifdef HAVE_RTLSDR
		if (driver == 4)
			rc = rtl_get_front_end(&set);
#endif
		if (rc < 0)
			return rc;
		front_end[!!tx].set = set;
		front_end[!!tx].asked = 1;
	}
	*f = front_end[!!tx].set;
	return 0;
}

int sdr_set_gain(int tx, double gain)
{
	int driver = tx ? tx_driver : rx_driver;
	int automatic = (driver == 4 && gain == 0.0);
	sdr_front_end_t f;
	int rc;

	if (!isfinite(gain))
		return -EINVAL;
	rc = sdr_get_front_end(tx, &f);
	if (rc < 0)
		return rc;
	if (!automatic && (gain < f.gain_min || gain > f.gain_max))
		return -ERANGE;
	rc = -ENOTSUP;
#ifdef HAVE_UHD
	if (driver == 1)
		rc = uhd_set_gain(tx, gain);
#endif
#ifdef HAVE_SOAPY
	if (driver == 2)
		rc = soapy_set_gain(tx, gain);
#endif
#ifdef HAVE_RTLSDR
	if (driver == 4)
		rc = rtl_set_gain(gain);
#endif
	front_end[!!tx].asked = 0;
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "%s gain %.1f dB: the device refused it.\n", tx ? "TX" : "RX", gain);
		return rc;
	}
	if (sdr_get_front_end(tx, &f) == 0 && isfinite(f.gain))
		gain = f.gain;
	if (tx)
		sdr_config->tx_gain = gain;
	else
		sdr_config->rx_gain = gain;
	if (automatic)
		LOGP(DSDR, LOGL_NOTICE, "RX gain is automatic.\n");
	else
		LOGP(DSDR, LOGL_NOTICE, "%s gain is %.1f dB.\n", tx ? "TX" : "RX", gain);
	return 0;
}

int sdr_set_bandwidth(int tx, double bandwidth)
{
	int driver = tx ? tx_driver : rx_driver;
	sdr_front_end_t f;
	int rc;

	if (!isfinite(bandwidth) || bandwidth <= 0.0 || bandwidth > 4e9)
		return -EINVAL;
	rc = sdr_get_front_end(tx, &f);
	if (rc < 0)
		return rc;
	rc = -ENOTSUP;
#ifdef HAVE_UHD
	if (driver == 1)
		rc = uhd_set_bandwidth(tx, bandwidth);
#endif
#ifdef HAVE_SOAPY
	if (driver == 2)
		rc = soapy_set_bandwidth(tx, bandwidth);
#endif
#ifdef HAVE_RTLSDR
	if (driver == 4)
		rc = rtl_set_bandwidth(bandwidth);
#endif
	front_end[!!tx].asked = 0;
	/* a tuner is set anew for it: as after a retune, the time line goes on */
	if (!tx)
		sdr_tl_continue(&tl_rx);
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "%s bandwidth %.0f Hz: the device refused it.\n", tx ? "TX" : "RX", bandwidth);
		return rc;
	}
	if (sdr_get_front_end(tx, &f) == 0 && isfinite(f.bandwidth))
		bandwidth = f.bandwidth;
	if (tx) {
		sdr_config->tx_bandwidth = bandwidth;
		sdr_config->tx_bandwidth_given = 1;
	} else {
		sdr_config->rx_bandwidth = bandwidth;
		sdr_config->rx_bandwidth_given = 1;
	}
	LOGP(DSDR, LOGL_NOTICE, "%s bandwidth is %.0f Hz.\n", tx ? "TX" : "RX", bandwidth);
	return 0;
}

int sdr_set_antenna(int tx, const char *antenna)
{
	static char in_use[2][64];
	int driver = tx ? tx_driver : rx_driver;
	sdr_front_end_t f;
	char *name, *next;
	int rc;

	rc = sdr_get_front_end(tx, &f);
	if (rc < 0)
		return rc;
	if (!f.antennas[0])
		return -ENOTSUP;
	/* as the device spells it */
	for (name = strtok_r(f.antennas, " ", &next); name; name = strtok_r(NULL, " ", &next)) {
		if (!strcasecmp(name, antenna))
			break;
	}
	if (!name)
		return -EINVAL;
	rc = -ENOTSUP;
#ifdef HAVE_UHD
	if (driver == 1)
		rc = uhd_set_antenna(tx, name);
#endif
#ifdef HAVE_SOAPY
	if (driver == 2)
		rc = soapy_set_antenna(tx, name);
#endif
	front_end[!!tx].asked = 0;
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "%s antenna '%s': the device refused it.\n", tx ? "TX" : "RX", name);
		return rc;
	}
	snprintf(in_use[!!tx], sizeof(in_use[0]), "%s", name);
	if (tx)
		sdr_config->tx_antenna = in_use[1];
	else
		sdr_config->rx_antenna = in_use[0];
	LOGP(DSDR, LOGL_NOTICE, "%s antenna is '%s'.\n", tx ? "TX" : "RX", name);
	return 0;
}

int sdr_set_record(void *inst, int tx, const char *file)
{
	sdr_t *sdr = (sdr_t *)inst;
	const char **config = tx ? &sdr_config->write_iq_tx_wave : &sdr_config->write_iq_rx_wave;
	struct stat st;
	int rc;

	tx = !!tx;
	if (!sdr || sdr->use_client || !(tx ? tx_driver : rx_driver))
		return -ENODEV;
	if (file && file[0]) {
		if (strlen(file) >= sizeof(iq_records[0].name))
			return -ENAMETOOLONG;
		/* a pipe would wait for its reader */
		if (!strcmp(file, "-") || (stat(file, &st) == 0 && !S_ISREG(st.st_mode)))
			return -EINVAL;
		if (!strcmp(file, iq_records[tx].name)) {
			if (iq_records[tx].rec)
				return -EEXIST;
			record_wait(&iq_records[tx]);
		}
		rc = record_start(tx, file, tx ? sdr->tx_rate : sdr->rx_rate, tx ? tx_centre : rx_centre, 1);
		if (rc < 0)
			return rc;
		*config = iq_records[tx].name;
	} else {
		record_stop(tx, 0);
		*config = NULL;
	}
	return 0;
}

int sdr_get_record(void *inst, int tx, sdr_record_state_t *state)
{
	sdr_t *sdr = (sdr_t *)inst;
	iq_record_t *r = &iq_records[!!tx];
	uint64_t dropped;

	memset(state, 0, sizeof(*state));
	if (!sdr || sdr->use_client || !(tx ? tx_driver : rx_driver))
		return -ENODEV;
	if (!r->rec)
		return 0;
	pthread_mutex_lock(&iq_records_lock);
	state->on = 1;
	state->error = wave_rec_status(r->rec, &dropped);
	state->dropped = dropped;
	state->seconds = (double)r->rec->written / r->rec->samplerate;
	pthread_mutex_unlock(&iq_records_lock);
	return 0;
}

int sdr_record_next(void *inst, int tx)
{
	iq_record_t *r = &iq_records[!!tx];
	int rc;

	if (!inst || !r->rec)
		return -ENOENT;
	pthread_mutex_lock(&iq_records_lock);
	rc = (wave_rec_status(r->rec, NULL) < 0) ? -EIO : wave_rec_next(r->rec, NULL, 0);
	pthread_mutex_unlock(&iq_records_lock);
	if (rc == 0) {
		r->centre = tx ? tx_centre : rx_centre;
		r->moved = 0;
	}
	return rc;
}

/* Get the negotiated sample rate */
int sdr_get_samplerate(void *inst)
{
	sdr_t *sdr = (sdr_t *)inst;
	if (!sdr)
		return 0;
	return sdr->samplerate;
}

/* Calculate optimal channel rate based on master rate and bandwidth */
int sdr_calculate_optimal_rate(int master_rate, double bandwidth)
{
	int rate = master_rate;
	/* Minimum rate requirement: signal processing sample rate must be at least
	 * one third greater than the signal's double bandwidth.
	 * This means: rate >= bandwidth * 2 / 0.75 = bandwidth * 2.666... */
	double min_rate = bandwidth * 2.0 / 0.75;
	
	/* We need at least the minimum required rate.
	 * Decimate by powers of 2 until we hit the limit. */
	while ((rate % 2) == 0) {
		int next_rate = rate / 2;
		if (next_rate < min_rate)
			break; /* Too low, keep current rate */
		rate = next_rate;
	}
	
	/* Ensure we meet the minimum requirement */
	if (rate < min_rate) {
		/* Round up to next power of 2 that meets the requirement */
		int pow2 = 1;
		while (pow2 < min_rate && pow2 < master_rate)
			pow2 *= 2;
		rate = pow2;
	}
	
	return rate;
}

static void sdr_bias(float *buffer, int count)
{
	int i;

	pthread_mutex_lock(&bias.lock);
	if (!bias.on) {
		pthread_mutex_unlock(&bias.lock);
		return;
	}
	if (bias.count < sdr_config->samplerate) {
		for (i = 0; i < count; i++) {
			bias.i += *buffer++;
			bias.q += *buffer++;
		}
		bias.count += count;
		if (bias.count >= sdr_config->samplerate) {
			bias.i /= bias.count;
			bias.q /= bias.count;
			LOGP(DSDR, LOGL_INFO, "DC bias calibration finished.\n");
		}
	} else {
		for (i = 0; i < count; i++) {
			*buffer++ -= bias.i;
			*buffer++ -= bias.q;
		}
	}
	pthread_mutex_unlock(&bias.lock);
}

static int sdr_tx_device_paced(void);

/* Number of RX samples the device dropped before the last received packet
 * (measured from device time stamps, 0 if unknown). Clears the value. */
static long sdr_rx_take_gap(void)
{
#ifdef HAVE_UHD
	if (rx_driver == 1)
		return uhd_rx_take_gap();
#endif
#ifdef HAVE_SOAPY
	if (rx_driver == 2)
		return soapy_rx_take_gap();
#endif
#ifdef HAVE_RTLSDR
	if (rx_driver == 4)
		return rtl_rx_take_gap();
#endif
	return 0;
}

static void *sdr_write_child(void *arg)
{
	sdr_t *sdr = (sdr_t *)arg;
	int num;
	int fill, out;
	int s, ss;

	/* Diagnostics for split mode */
	int diag_count = 0;

	sdr_priority_streaming();
	int empty_count = 0;
	int total_samples = 0;
	double last_diag_time = 0.0;
	int max_fill_diag = 0;
	int min_fill_diag = INT_MAX;
	int split_mode = sdr_config && sdr_config->split_mode;
	double tl_count = 0.0;	/* SDR rate samples sent */
	double send_t0 = 0.0, tx_start = 0.0;	/* raw time: this send() called, the first one */
	double tx_hold = -1.0;	/* samples a device paced by send() holds (its buffer); -1: not known yet */

	sdr_tl_init(&tl_tx, sdr->tx_rate, 0, TL_TX_WINDOW, TL_TX_JUMP, 0.0);
	tl_tx_sent = 0;
	tl_tx_lead = 0.0;

	/* Device TX event counters and send() drain rate */
	unsigned long ev_underflow = 0, ev_seq_error = 0, ev_time_error = 0;
	unsigned long ev_underflow_logged = 0, ev_seq_error_logged = 0, ev_time_error_logged = 0;
	double pace_start = 0.0, pace_last = 0.0, pace_last_poll = 0.0;
	long pace_samples = 0;

	/* The ring holds SDR rate IQ (sdr_write() synthesizes the channels).
	 * Chunk size: UHD and SoapySDR: the stream's MTU, so send() blocks as
	 * the pacemaker and each packet is full (a device's TX buffer counts
	 * packets: smaller ones hold less time, a B210 via SoapySDR sent 1 ms
	 * chunks and held 17 ms less than by UHD); others: about 1 ms. */
	int tx_chunk = 0;
#ifdef HAVE_UHD
	if (tx_driver == 1) {
		int mtu = uhd_get_tx_mtu();
		if (mtu > 0) {
			tx_chunk = mtu;
			LOGP(DSDR, LOGL_NOTICE, "WRITE_THREAD: UHD MTU=%d samples, tx_chunk=%d samples\n", mtu, tx_chunk);
		}
	}
#endif
#ifdef HAVE_SOAPY
	if (tx_driver == 2) {
		int mtu = soapy_get_tx_mtu();
		if (mtu > 0) {
			tx_chunk = mtu;
			LOGP(DSDR, LOGL_NOTICE, "WRITE_THREAD: SoapySDR MTU=%d samples, tx_chunk=%d samples\n", mtu, tx_chunk);
		}
	}
#endif
	if (tx_chunk == 0) {
		tx_chunk = sdr->tx_rate / 1000;
		if (tx_chunk < 100)
			tx_chunk = 100;
		LOGP(DSDR, LOGL_NOTICE, "WRITE_THREAD: using tx_chunk=%d samples (1 ms)\n", tx_chunk);
	}
	if (tx_chunk > sdr->tx_max_out)
		tx_chunk = sdr->tx_max_out;
	/* engine mode: this thread makes the SDR rate IQ, in whole TX bank
	 * frames; paced by the device's blocking send, or by what the driver
	 * says is needed to stay one buffer ahead (time stamps, as
	 * sdr_get_tosend() did for the ring) */
	int eng_chunk = 0, eng_step = 1, eng_target = 0;
	if (sdr->use_engine) {
		eng_step = sdr_engine_tx_step(&sdr->engine);
		eng_chunk = tx_chunk / eng_step * eng_step;
		if (eng_chunk < eng_step)
			eng_chunk = eng_step;
		/* the device's advance: small (the group's ring holds the rest of
		 * the buffer, sdr_get_tosend()), so the latency is one buffer as
		 * before */
		eng_target = sdr->eng_advance;
		LOGP(DSDR, LOGL_NOTICE, "WRITE_THREAD: filter bank engine, up to %d samples per block, device %.1f ms ahead\n",
		     eng_chunk, 1000.0 * eng_target / sdr->tx_rate);
	}

	while (sdr->thread_write.running) {
		if (sdr->use_engine) {
			num = eng_chunk;
			/* a TX file written fast: only what the program has made (no silence put in) */
			if (tx_driver == 8 && sdr_file_fast()) {
				int room = sdr_engine_tx_room(&sdr->engine);

				if (room < eng_step) {
					usleep(100);
					continue;
				}
				if (room < num)
					num = room / eng_step * eng_step;
			}
			if (!sdr_tx_device_paced()) {
				int want = 0;
#ifdef HAVE_UHD
				if (tx_driver == 1)
					want = uhd_get_tosend(eng_target);
#endif
#ifdef HAVE_SOAPY
				if (tx_driver == 2)
					want = soapy_get_tosend(eng_target);
#endif
				if (want < eng_step) {
					usleep(200);
					continue;
				}
				if (want < num)
					num = want / eng_step * eng_step;
			}
			sdr_engine_tx_produce(&sdr->engine, sdr->thread_write.buffer2, num);
			/* keep the sum within the range of the device */
			for (s = 0; s < 2 * num; s++)
				sdr->thread_write.buffer2[s] *= LIMIT_IQ_LEVEL;
			record_iq(1, sdr->thread_write.buffer2, num, sdr->wavespl0, sdr->wavespl1);
			sdr_status_tx_iq_accumulate(sdr->thread_write.buffer2, num);
			goto send_it;
		}
		/* Check how much data is available in ring buffer */
		fill = (sdr->thread_write.in - sdr->thread_write.out + sdr->thread_write.buffer_size) % sdr->thread_write.buffer_size;
		num = fill / 2;
		
		/* Track buffer statistics for split mode diagnostics */
		if (split_mode) {
			diag_count++;
			if (num == 0) {
				empty_count++;
			} else {
				if (fill > max_fill_diag) max_fill_diag = fill;
				if (fill < min_fill_diag) min_fill_diag = fill;
			}
			
			/* Log diagnostics every second */
			double now = get_time();
			if (last_diag_time == 0.0) last_diag_time = now;
			if (now - last_diag_time >= 1.0) {
				LOGP(DSDR, LOGL_DEBUG, "WRITE_THREAD: iterations=%d empty=%d (%.1f%%) samples=%d avg_fill=%d min=%d max=%d buf_size=%d chunk=%d\n",
				     diag_count, empty_count, 
				     diag_count > 0 ? (100.0 * empty_count / diag_count) : 0.0,
				     total_samples,
				     diag_count - empty_count > 0 ? total_samples / (diag_count - empty_count) : 0,
				     min_fill_diag == INT_MAX ? 0 : min_fill_diag,
				     max_fill_diag,
				     sdr->thread_write.buffer_size,
				     tx_chunk);
				diag_count = 0;
				empty_count = 0;
				total_samples = 0;
				max_fill_diag = 0;
				min_fill_diag = INT_MAX;
				last_diag_time = now;
			}
		}

		/* Send fixed-size chunks to keep the SDR FIFO continuously fed.
		 * Cap to tx_chunk so send() blocks as the pacemaker, spreading
		 * data evenly over time instead of sending bursts. */
		if (num >= tx_chunk)
			num = tx_chunk;
		else if (num == 0) {
			/* Ring buffer empty — short spin-wait to react quickly
			 * when the main loop produces more data. */
			usleep(50);
			continue;
		}
		/* else: num < tx_chunk but > 0 — send what we have to avoid starvation */

		if (split_mode)
			total_samples += num;

#ifdef DEBUG_BUFFER
		printf("Thread found %d samples in write buffer and forwards them to SDR.\n", num);
#endif
		out = sdr->thread_write.out;

		for (s = 0, ss = 0; s < num; s++) {
			sdr->thread_write.buffer2[ss++] = sdr->thread_write.buffer[out];
			sdr->thread_write.buffer2[ss++] = sdr->thread_write.buffer[out + 1];
			out = (out + 2) % sdr->thread_write.buffer_size;
		}
		sdr->thread_write.out = out;

send_it:
		/* send() blocks until the hardware is ready, acting as the
		 * pacemaker that keeps data flowing at the exact SDR rate;
		 * num = SDR rate samples to send */
		send_t0 = sdr_tl_raw_now();
		if (tx_start == 0.0)
			tx_start = send_t0;
#ifdef HAVE_UHD
		if (tx_driver == 1)
			uhd_send(sdr->thread_write.buffer2, num);
#endif
#ifdef HAVE_SOAPY
		if (tx_driver == 2)
			soapy_send(sdr->thread_write.buffer2, num);
#endif
#ifdef HAVE_RPITX
		if (tx_driver == 3)
			rpitx_send(sdr->thread_write.buffer2, num);
#endif
		/* an IQ file: written at the rate's time (real time) or at once (fast) */
		if (tx_driver == 8)
			sdr_file_tx_send(sdr->thread_write.buffer2, num);
		pace_samples += num;

		/* the timeline: the sample sent last minus what the device holds is on the air now */
		tl_count += num;
		{
			int queued = sdr_tx_queued();

			if (queued >= 0)
				sdr_tl_feed(&tl_tx, tl_count - queued, sdr_tl_raw_now());
			else if ((tx_driver == 1 || tx_driver == 2) && sdr_tx_device_paced()) {
				/* the device took them: those it still holds (its
				 * buffer, a constant) on the air no earlier. UHD and
				 * SoapySDR only: rpitx says what it holds (a moment
				 * at the start it cannot yet), an IQ file is written
				 * at the rate's time */
				double now = sdr_tl_raw_now();

				/* The device's buffer: what send() took before it
				 * first blocked (half a chunk's time) beyond what the
				 * time since the first send() played out. A B210 holds
				 * 63230 samples at 1083333 S/s (58 ms, 12.7 frames);
				 * taken as unknown, the loop back found an alias 10
				 * frames off (FCCH and SCH repeat every 10), the cell
				 * heard RACH but no SDCCH. After an underflow the
				 * buffer fills to the same depth: measured once. */
				if (tx_hold < 0.0 && now - send_t0 > 0.5 * num / sdr->tx_rate) {
					tx_hold = tl_count - (now - tx_start) * sdr->tx_rate;
					if (tx_hold < 0.0)
						tx_hold = 0.0;
					LOGP(DSDR, LOGL_NOTICE, "SDR TX: the device holds %.0f samples (%.1f ms) of what send() gave it\n",
					     tx_hold, 1000.0 * tx_hold / sdr->tx_rate);
					tl_tx_lead = tx_hold / sdr->tx_rate;
				}
				if (tx_hold < 0.0)
					goto fed;
				if (!tl_tx_sent) {
					sdr_tl_init(&tl_tx, sdr->tx_rate, 1, TL_TX_WINDOW, TL_RX_JUMP, TL_RX_SETTLE);
					tl_tx_sent = 1;
					LOGP(DSDR, LOGL_INFO, "SDR TX timeline: from the blocking send(), minus what the device holds\n");
				}
				sdr_tl_feed(&tl_tx, tl_count - tx_hold, now);
fed:				;
			}
		}
#if defined(HAVE_UHD) || defined(HAVE_SOAPY)
		if (tx_driver == 1 || tx_driver == 2) {
			double t;
			int rc = -1;

#ifdef HAVE_UHD
			if (tx_driver == 1)
				rc = uhd_tx_dev_next(&t);
#endif
#ifdef HAVE_SOAPY
			if (tx_driver == 2)
				rc = soapy_tx_dev_next(&t);
#endif
			if (rc == 0) {
				tx_dev0 = t - tl_count / sdr->tx_rate;
				__sync_synchronize();
				tx_dev0_valid = 1;
			}
			else
				tx_dev0_valid = 0;	/* time stamps off since: no device clock line */
		}
#endif

		/* Device TX events and pacing check, every 100 ms */
		{
			double now = get_time();

			if (pace_start == 0.0) {
				pace_start = now;
				pace_last = now;
				pace_last_poll = now;
			}
			if (now - pace_last_poll >= 0.1) {
				unsigned long u = 0, sq = 0, te = 0;

				pace_last_poll = now;
#ifdef HAVE_UHD
				if (tx_driver == 1)
					uhd_tx_poll_events(&u, &sq, &te);
#endif
#ifdef HAVE_SOAPY
				if (tx_driver == 2)
					soapy_tx_poll_events(&u, &sq, &te);
#endif
				ev_underflow += u;
				tx_underflows += u;
				tx_seq_errors += sq;
				tx_time_errors += te;
				/* the device ran dry and went on later: the samples after it are late by as much, unseen */
				if (u && tl_tx_sent)
					sdr_tl_restart(&tl_tx);
				ev_seq_error += sq;
				ev_time_error += te;
			}
			if (now - pace_last >= 1.0) {
				unsigned long du = ev_underflow - ev_underflow_logged;
				unsigned long dsq = ev_seq_error - ev_seq_error_logged;
				unsigned long dte = ev_time_error - ev_time_error_logged;
				double rate = pace_samples / (now - pace_last);

				if (du || dsq || dte)
					LOGP(DSDR, LOGL_ERROR, "SDR TX device events in last %.1fs: underflow %lu, seq error %lu, time error %lu (total %lu/%lu/%lu)\n",
					     now - pace_last, du, dsq, dte, ev_underflow, ev_seq_error, ev_time_error);
				ev_underflow_logged = ev_underflow;
				ev_seq_error_logged = ev_seq_error;
				ev_time_error_logged = ev_time_error;

				/* After the device buffers are filled, a device paced
				 * send() drains at the sample rate. Much faster means
				 * send() does not block and TX is not paced at all.
				 * (An IQ file written fast follows the program, not the rate.) */
				if (sdr_tx_device_paced() && !(tx_driver == 8 && sdr_config->file_fast)
				 && now - pace_start > 5.0 && rate > 1.5 * sdr->tx_rate)
					LOGP(DSDR, LOGL_ERROR, "SDR TX: send() drains %.0f samples/s, expected %d: driver send() is not blocking, TX is unpaced\n",
					     rate, sdr->tx_rate);
				pace_samples = 0;
				pace_last = now;
			}
		}
	}

	if (ev_underflow || ev_seq_error || ev_time_error)
		LOGP(DSDR, LOGL_NOTICE, "SDR TX device events total: underflow %lu, seq error %lu, time error %lu\n",
		     ev_underflow, ev_seq_error, ev_time_error);
	LOGP(DSDR, LOGL_DEBUG, "Thread received exit!\n");
	sdr->thread_write.exit = 1;
	return NULL;
}

/* The host's crystal against the SDR's sample clock (sdr_rx_clock_fit()): the read thread counts
 * the samples (device time = count / rate) against CLOCK_MONOTONIC_RAW when each read returns.
 * A read returns late by the USB and scheduling delay, which only adds: of each second the read
 * with the least delay is a point. A segment (one rate, a continuous count) starts with the
 * thread (an open, a rate change) and when the least delay jumps (samples lost unseen); the fit
 * has one slope for all segments. Not for an IQ file (no live clock). */
#define RXCLK_POINTS	8192
#define RXCLK_SETTLE_S	2.0	/* a segment's first seconds left out (the stream starting) */
#define RXCLK_JUMP_S	2e-3	/* least delay jumping more: a new segment */
static struct { double dev, raw; int seg; } rxclk[RXCLK_POINTS];
static int rxclk_n, rxclk_seg;
static pthread_mutex_t rxclk_lock = PTHREAD_MUTEX_INITIALIZER;

typedef struct {
	int		on;
	double		rate, count, t0;	/* the segment: its rate, samples, start (raw) */
	double		bucket, best_d, best_dev, best_raw, last_d;
	int		have_best, have_last;
} rxclk_state_t;

static double raw_now(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void rxclk_start(rxclk_state_t *c, double rate)
{
	memset(c, 0, sizeof(*c));
	c->on = (rx_driver != 8 && rate > 0.0);
	c->rate = rate;
	c->t0 = raw_now();
	pthread_mutex_lock(&rxclk_lock);
	rxclk_seg++;
	pthread_mutex_unlock(&rxclk_lock);
}

/* got samples (and lost ones the driver knows of) at the end of a read */
static void rxclk_feed(rxclk_state_t *c, long got)
{
	double raw, dev, d;

	if (!c->on || got <= 0)
		return;
	raw = raw_now();
	c->count += got;
	dev = c->count / c->rate;
	d = raw - dev;
	if (raw - c->t0 < RXCLK_SETTLE_S)
		return;
	if (!c->have_best || d < c->best_d) {
		c->best_d = d;
		c->best_dev = dev;
		c->best_raw = raw;
		c->have_best = 1;
	}
	if (c->bucket == 0.0)
		c->bucket = raw;
	if (raw - c->bucket < 1.0)
		return;
	pthread_mutex_lock(&rxclk_lock);
	if (c->have_last && fabs(c->best_d - c->last_d) > RXCLK_JUMP_S)
		rxclk_seg++;
	if (rxclk_n < RXCLK_POINTS) {
		rxclk[rxclk_n].dev = c->best_dev;
		rxclk[rxclk_n].raw = c->best_raw;
		rxclk[rxclk_n].seg = rxclk_seg;
		rxclk_n++;
	}
	pthread_mutex_unlock(&rxclk_lock);
	c->last_d = c->best_d;
	c->have_last = 1;
	c->have_best = 0;
	c->bucket = raw;
}

/* The host's CLOCK_MONOTONIC_RAW against the SDR's sample clock: (raw seconds per device second
 * - 1) in ppm, its standard error, the time spanned, the points. 0, or -ENODATA (too few). */
int sdr_rx_clock_fit(double *ppm, double *se_ppm, double *span_s, int *points)
{
	double sxy = 0.0, sxx = 0.0, sr = 0.0, lo = 0.0, hi = 0.0;
	int i, j, n = 0, nseg = 0, rc = -ENODATA;

	pthread_mutex_lock(&rxclk_lock);
	/* per segment: deviations from its means (one intercept each, one slope) */
	for (i = 0; i < rxclk_n; i = j) {
		double md = 0.0, mr = 0.0;
		int k;

		for (j = i; j < rxclk_n && rxclk[j].seg == rxclk[i].seg; j++) {
			md += rxclk[j].dev;
			mr += rxclk[j].raw;
		}
		if (j - i < 2)
			continue;
		md /= j - i;
		mr /= j - i;
		for (k = i; k < j; k++) {
			sxy += (rxclk[k].dev - md) * (rxclk[k].raw - mr);
			sxx += (rxclk[k].dev - md) * (rxclk[k].dev - md);
		}
		if (!n || rxclk[i].raw < lo)
			lo = rxclk[i].raw;
		if (!n || rxclk[j - 1].raw > hi)
			hi = rxclk[j - 1].raw;
		n += j - i;
		nseg++;
	}
	if (n - nseg >= 4 && sxx > 0.0) {
		double s = sxy / sxx;

		/* the residuals for the standard error */
		for (i = 0; i < rxclk_n; i = j) {
			double md = 0.0, mr = 0.0;
			int k;

			for (j = i; j < rxclk_n && rxclk[j].seg == rxclk[i].seg; j++) {
				md += rxclk[j].dev;
				mr += rxclk[j].raw;
			}
			if (j - i < 2)
				continue;
			md /= j - i;
			mr /= j - i;
			for (k = i; k < j; k++) {
				double e = (rxclk[k].raw - mr) - s * (rxclk[k].dev - md);

				sr += e * e;
			}
		}
		*ppm = (s - 1.0) * 1e6;
		*se_ppm = sqrt(sr / (n - nseg - 1) / sxx) * 1e6;
		*span_s = hi - lo;
		*points = n;
		rc = 0;
	}
	pthread_mutex_unlock(&rxclk_lock);
	return rc;
}

/* A read of the RX device, by its driver, with the bias when it is on. Returns the samples (count: as it was, when no driver reads) */
static int sdr_rx_device_receive(sdr_t *sdr, int num, int count)
{
#ifdef HAVE_UHD
	if (rx_driver == 1)
		count = uhd_receive(sdr->thread_read.buffer2, num);
#endif
#ifdef HAVE_SOAPY
	if (rx_driver == 2)
		count = soapy_receive(sdr->thread_read.buffer2, num);
#endif
#ifdef HAVE_RTLSDR
	if (rx_driver == 4) {
		count = rtl_receive(sdr->thread_read.buffer2, num);
		if (count > 0)
			sdr_status_hw_rx_accumulate(sdr->thread_read.buffer2, count);
	}
#endif
	if (rx_driver == 8) {
		int n = num;

		/* fast: only what the channels' rings take (nothing dropped); the call also
		 * takes the groups' changes, at the end too (a group removed waits for it) */
		if (sdr->use_engine) {
			int room = sdr_engine_rx_room(&sdr->engine);

			if (n > room && sdr_file_fast())
				n = room;
		}
		count = sdr_file_rx_receive(sdr->thread_read.buffer2, n);
	}
	if (count > 0 && __atomic_load_n(&bias.on, __ATOMIC_ACQUIRE))
		sdr_bias(sdr->thread_read.buffer2, count);

	return count;
}

/* What the device delivered into the ring (engine mode: into the channels, the ring takes what fits), samples lost
 * before it as zeros. Returns the samples that went into the ring */
static int sdr_rx_store(sdr_t *sdr, int count, int num, int space, long *rxclk_lost_p)
{
	int in, s, ss;

	in = sdr->thread_read.in;

	if (sdr->use_engine) {
		/* the lost samples as zeros (the timeline stays
		 * continuous), then the packet, into the channels */
		long gap = sdr_rx_take_gap();

		if (gap > 0)
			*rxclk_lost_p += gap;
		while (gap > 0) {
			int n = (gap > sdr->rx_max_in) ? sdr->rx_max_in : (int)gap;

			memset(sdr->rx_gap_zero, 0, sizeof(float) * 2 * n);
			sdr_engine_rx_feed(&sdr->engine, sdr->rx_gap_zero, n);
			gap -= n;
		}
		sdr_engine_rx_feed(&sdr->engine, sdr->thread_read.buffer2, count);
		/* the raw ring: what fits (status, displays) */
		if (count > space / 2)
			count = space / 2;
	} else
	/* Samples lost before this packet (device overflow), measured
	 * from device time stamps: insert the same number of zero
	 * samples, so the sample timeline seen by the DSP stays
	 * continuous (a fade of the right length, no time jump for
	 * PLLs and symbol timing). Limited by the free ring space. */
	{
		long gap = sdr_rx_take_gap();

		if (gap > 0)
			*rxclk_lost_p += gap;
		if (gap > 0) {
			long room = num - count;	/* free ring space after this packet */
			long fill_n = (gap < room) ? gap : room;
			float z[1024];

			if (fill_n < gap)
				LOGP(DSDR, LOGL_ERROR, "RX gap of %ld samples, ring has room for %ld: %ld samples skipped\n",
				     gap, fill_n, gap - fill_n);
			while (fill_n > 0) {
				int n = (fill_n > 512) ? 512 : (int)fill_n;

				memset(z, 0, sizeof(float) * n * 2);
				for (s = 0, ss = 0; s < n; s++) {
					sdr->thread_read.buffer[in++] = z[ss++];
					sdr->thread_read.buffer[in++] = z[ss++];
					in %= sdr->thread_read.buffer_size;
				}
				fill_n -= n;
			}
		}
	}

	/* into the ring: up to its end, the rest from its start */
	{
		int first = (sdr->thread_read.buffer_size - in) / 2;

		if (first > count)
			first = count;
		/* the volatile only orders the index updates (with
		 * __sync_synchronize); the samples are plain copies */
		memcpy((float *)sdr->thread_read.buffer + in, sdr->thread_read.buffer2, first * 2 * sizeof(float));
		memcpy((float *)sdr->thread_read.buffer, sdr->thread_read.buffer2 + first * 2, (count - first) * 2 * sizeof(float));
		in = (in + count * 2) % sdr->thread_read.buffer_size;
	}
	__sync_synchronize();  /* Memory barrier to ensure writes are visible */
	sdr->thread_read.in = in;

	return count;
}

static void *sdr_read_child(void *arg)
{
	sdr_t *sdr = (sdr_t *)arg;
	rxclk_state_t rxclk_st;
	long rxclk_lost = 0;
	int num, count = 0;
	int space;

	sdr_priority_streaming();
	/* The ring takes the SDR rate IQ as received; sdr_read() channelizes it. */
	sample_t *wav_i = calloc(sdr->rx_max_in, sizeof(*wav_i));
	sample_t *wav_q = calloc(sdr->rx_max_in, sizeof(*wav_q));

	if (!wav_i || !wav_q) {
		LOGP(DSDR, LOGL_ERROR, "No mem!\n");
		free(wav_i);
		free(wav_q);
		sdr->thread_read.exit = 1;
		return NULL;
	}
	/* the host clock against the sample count: a segment per thread (sdr_rx_clock_fit()) */
	rxclk_start(&rxclk_st, sdr->rx_rate);
	double tl_count = 0.0;	/* SDR rate samples received (and lost, as zeros) */
	sdr_tl_init(&tl_rx, sdr->rx_rate, 1, TL_RX_WINDOW, TL_RX_JUMP, TL_RX_SETTLE);
	rx_pair_w = 0;

	/* DEBUG: track thread activity */
	static int thr_dbg_cnt = 0;
	static int thr_total_written = 0;
	static int thr_zero_space = 0;
	static int thr_zero_count = 0;
	static double thr_timer = 0;

	while (sdr->thread_read.running) {
		int got = 0;	/* samples the device delivered (count may be cut to the ring's room) */

		/* read from SDR */
		space = (sdr->thread_read.out - sdr->thread_read.in + sdr->thread_read.buffer_size - 2 + sdr->thread_read.buffer_size) % sdr->thread_read.buffer_size;
		num = space / 2;
		/* engine mode: the channels are made here, never hold the device
		 * back for the ring (it only feeds the status and the displays) */
		if (sdr->use_engine)
			num = sdr->rx_max_in;
		/* the read chunk buffer holds at most rx_max_in samples */
		if (num > sdr->rx_max_in)
			num = sdr->rx_max_in;
		if (num) {
			count = sdr_rx_device_receive(sdr, num, count);
			got = count;
			/* IQ wave at the SDR rate: the recording keeps what goes into the ring */
			if (count > 0)
				record_iq(0, sdr->thread_read.buffer2, count, wav_i, wav_q);
			if (count > 0) {
				thr_total_written += count;
#ifdef DEBUG_BUFFER
				printf("Thread read %d samples from SDR and writes them to read buffer.\n", count);
#endif
				count = sdr_rx_store(sdr, count, num, space, &rxclk_lost);
			} else {
				thr_zero_count++;
			}
		} else {
			thr_zero_space++;
		}
		/* an IQ file's last samples (its drain) are in the ring / the engine */
		if (rx_driver == 8 && sdr_file_rx_ended() && !rx_file_all_in) {
			__sync_synchronize();
			rx_file_all_in = 1;
			sdr->engine.rx_more = 0;
		}

		/* the host clock: the samples of this read (and those lost before it) */
		if (got > 0) {
			tl_count += got + rxclk_lost;
			{
				double raw = sdr_tl_raw_now();
				struct timespec rt;

				clock_gettime(CLOCK_REALTIME, &rt);
				sdr_tl_feed(&tl_rx, tl_count, raw);
				rx_pair_feed(tl_count / sdr->rx_rate, raw, rt.tv_sec + rt.tv_nsec / 1e9);
			}
#if defined(HAVE_UHD) || defined(HAVE_SOAPY)
			if (rx_driver == 1 || rx_driver == 2) {
				double t;
				int rc = -1;

#ifdef HAVE_UHD
				if (rx_driver == 1)
					rc = uhd_rx_dev_next(&t);
#endif
#ifdef HAVE_SOAPY
				if (rx_driver == 2)
					rc = soapy_rx_dev_next(&t);
#endif
				if (rc == 0) {
					rx_dev0 = t - tl_count / sdr->rx_rate;
					__sync_synchronize();
					rx_dev0_valid = 1;
				}
			}
#endif
			rxclk_feed(&rxclk_st, got + rxclk_lost);
			rxclk_lost = 0;
		}

		thr_dbg_cnt++;
		if (thr_timer == 0.0) thr_timer = get_time();
		double now = get_time();
		if (now - thr_timer >= 1.0) {
			int fill = (sdr->thread_read.in - sdr->thread_read.out + sdr->thread_read.buffer_size) % sdr->thread_read.buffer_size;
			LOGP(DSDR, LOGL_DEBUG, "RX_THREAD: calls=%d written=%d zero_space=%d zero_count=%d | fill=%d/%d\n",
			     thr_dbg_cnt, thr_total_written, thr_zero_space, thr_zero_count,
			     fill/2, sdr->thread_read.buffer_size/2);
			thr_dbg_cnt = 0;
			thr_total_written = 0;
			thr_zero_space = 0;
			thr_zero_count = 0;
			thr_timer = now;
		}

		/* If receive functions block, we always receive something, so don't sleep.
		 * When ring buffer is full (num==0), use a very short sleep to
		 * avoid burning CPU while waiting for the consumer, but keep it
		 * short enough that UHD's internal FIFO doesn't overflow. */
		if (!num)
			usleep(100);
		else if (got <= 0)
			/* only when the device had nothing: in engine mode a full
			 * raw ring (status, displays; a backend does not read it)
			 * cuts count to 0, sleeping then makes this thread fall
			 * behind the device (RX time late, TX time stamps late) */
			usleep(sdr->interval * 1000.0);
	}

	free(wav_i);
	free(wav_q);
	LOGP(DSDR, LOGL_DEBUG, "Thread received exit!\n");
	sdr->thread_read.exit = 1;
	return NULL;
}

/* start streaming */
int sdr_start(void *inst)
{
	sdr_t *sdr = (sdr_t *)inst;
	int rc = 0, r;

	/* on a backend: its device threads run already */
	if (sdr->use_client)
		return 0;

	/* every direction's device started; any failure fails the start, each one logged */
	if (!tx_driver && !rx_driver) {
		LOGP(DSDR, LOGL_ERROR, "SDR start: no device is open (neither TX nor RX).\n");
		return -EINVAL;
	}
#ifdef HAVE_UHD
	if (tx_driver == 1 || rx_driver == 1) {
		r = uhd_start();
		if (r < 0) {
			LOGP(DSDR, LOGL_ERROR, "SDR start: UHD streaming did not start (%d).\n", r);
			rc = r;
		}
	}
#endif
#ifdef HAVE_SOAPY
	if (tx_driver == 2 || rx_driver == 2) {
		r = soapy_start();
		if (r < 0) {
			LOGP(DSDR, LOGL_ERROR, "SDR start: SoapySDR streaming did not start (%d).\n", r);
			rc = r;
		}
	}
#endif
#ifdef HAVE_RTLSDR
	if (rx_driver == 4) {
		r = rtl_start();
		if (r < 0) {
			LOGP(DSDR, LOGL_ERROR, "SDR start: the RTL-SDR's reading did not start (%d).\n", r);
			rc = r;
		}
	}
#endif
#ifdef HAVE_RPITX
	if (tx_driver == 3) {
		r = rpitx_start();
		if (r < 0) {
			LOGP(DSDR, LOGL_ERROR, "SDR start: rpitx did not start (%d).\n", r);
			rc = r;
		}
	}
#endif
	if (rx_driver == 8)
		sdr_file_rx_start();
	if (tx_driver == 8)
		sdr_file_tx_start();
	if (rc < 0)
		return rc;

	if (sdr->threads) {
		int rc;
		pthread_t tid;
		char tname[64];

		LOGP(DSDR, LOGL_DEBUG, "Create threads!\n");
		if (tx_driver != 0) {
			sdr->thread_write.running = 1;
			sdr->thread_write.exit = 0;
			rc = pthread_create(&tid, NULL, sdr_write_child, inst);
			if (rc < 0) {
				sdr->thread_write.running = 0;
				LOGP(DSDR, LOGL_ERROR, "Failed to create thread!\n");
				return rc;
			}
			pthread_getname_np(tid, tname, sizeof(tname));
			my_strlcat(tname, "-sdr_tx", sizeof(tname));
			pthread_setname_np(tid, tname);
		}
		if (rx_driver != 0) {
			sdr->thread_read.running = 1;
			sdr->thread_read.exit = 0;
			sdr->engine.rx_more = (rx_driver == 8 && sdr_file_fast());
			rc = pthread_create(&tid, NULL, sdr_read_child, inst);
			if (rc < 0) {
				sdr->thread_read.running = 0;
				LOGP(DSDR, LOGL_ERROR, "Failed to create thread!\n");
				return rc;
			}
			pthread_getname_np(tid, tname, sizeof(tname));
			my_strlcat(tname, "-sdr_rx", sizeof(tname));
			pthread_setname_np(tid, tname);
		}
	}

	return 0;
}

/* The buffers, channels, recordings and the engine of an instance released, then the instance itself */
static void sdr_close_free(sdr_t *sdr)
{
	free(sdr->modbuff);
	free(sdr->modbuff_I);
	free(sdr->modbuff_Q);
	free(sdr->modbuff_carrier);
	free(sdr->wavespl0);
	free(sdr->wavespl1);
	free(sdr->ch_i);
	free(sdr->ch_q);
	free(sdr->zero_power);
	free(sdr->zero_spl);
	free(sdr->rx_lin);
	free(sdr->rx_gap_zero);
	free(sdr->tx_sum);
	record_stop(0, 1);
	record_stop(1, 1);
	if (sdr->chan) {
		int c;

		for (c = 0; c < sdr->channels + (sdr->paging_channel ? 1 : 0); c++) {
			fm_mod_exit(&sdr->chan[c].fm_mod);
			if (c < sdr->channels) {
				fm_demod_exit(&sdr->chan[c].fm_demod);
				if (sdr->chan[c].rx_fir_on)
					resamp_exit(&sdr->chan[c].rx_fir);
				sdr->chan[c].rx_fir_on = 0;
				free(sdr->chan[c].rx_off_sum);
				sdr->chan[c].rx_off_sum = NULL;
				am_mod_exit(&sdr->chan[c].am_mod);
				am_demod_exit(&sdr->chan[c].am_demod);
			}
			if (sdr->chan[c].rx_init && !sdr->use_engine)
				channelizer_exit(&sdr->chan[c].rx_ch);
			if (sdr->chan[c].tx_init && !sdr->use_engine)
				channelizer_exit(&sdr->chan[c].tx_ch);
		}
		free(sdr->chan);
	}
	if (sdr->band_rx_init)
		channelizer_exit(&sdr->band_rx);
	if (sdr->band_tx_init)
		channelizer_exit(&sdr->band_tx);
	/* the device threads are stopped: the engine and its group go;
	 * on a backend the registration ends with the connection */
	if (sdr->use_client)
		sdr_client_close(&sdr->client);
	else if (sdr->use_engine)
		sdr_engine_exit(&sdr->engine);
	if (sdr->eng_i) {
		int b;

		for (b = 0; b < sdr->eng_n; b++) {
			free(sdr->eng_i[b]);
			free(sdr->eng_q[b]);
		}
	}
	free(sdr->eng_i);
	free(sdr->eng_q);
	free(sdr);
}

/* An IQ file as the TX device: the samples still in the ring are written before the TX thread stops */
static void sdr_close_drain_tx_file(sdr_t *sdr)
{
	while (!sdr->thread_write.exit && !sdr_file_tx_ended() && sdr->thread_write.in != sdr->thread_write.out) {
		usleep(100);
		__sync_synchronize();
	}
}

void sdr_close(void *inst)
{
	sdr_t *sdr = (sdr_t *)inst;

	LOGP(DSDR, LOGL_DEBUG, "Close SDR device\n");

	if (!sdr)
		return;
	if (sdr->threads) {
		if (sdr->thread_write.running) {
			if (tx_driver == 8 && !sdr->use_engine)
				sdr_close_drain_tx_file(sdr);
			LOGP(DSDR, LOGL_DEBUG, "Thread sending exit!\n");
			sdr->thread_write.running = 0;
			while (sdr->thread_write.exit == 0)
				usleep(1000);
		}
		if (sdr->thread_read.running) {
			LOGP(DSDR, LOGL_DEBUG, "Thread sending exit!\n");
			sdr->thread_read.running = 0;
			while (sdr->thread_read.exit == 0)
				usleep(1000);
		}
	}

	if (sdr->thread_read.buffer)
		free((void *)sdr->thread_read.buffer);
	if (sdr->thread_read.buffer2)
		free((void *)sdr->thread_read.buffer2);
	if (sdr->thread_write.buffer)
		free((void *)sdr->thread_write.buffer);
	if (sdr->thread_write.buffer2)
		free((void *)sdr->thread_write.buffer2);

#ifdef HAVE_UHD
	if (tx_driver == 1 || rx_driver == 1)
		uhd_close();
#endif

#ifdef HAVE_SOAPY
	if (tx_driver == 2 || rx_driver == 2)
		soapy_close();
#endif
#ifdef HAVE_RTLSDR
	if (rx_driver == 4)
		rtl_close();
#endif

#ifdef HAVE_RPITX
	if (tx_driver == 3)
		rpitx_close();
#endif
	if (rx_driver == 8)
		sdr_file_rx_close();
	if (tx_driver == 8)
		sdr_file_tx_close();
	file_sdr = NULL;
	client_sdr = NULL;

	tx_driver = 0;
	rx_driver = 0;
	memset(front_end, 0, sizeof(front_end));

	if (sdr)
		sdr_close_free(sdr);

	display_spectrum_exit();
}

static double get_time(void)
{
	static struct timespec tv;

	clock_gettime(CLOCK_REALTIME, &tv);

	return (double)tv.tv_sec + (double)tv.tv_nsec / 1000000000.0;
}

/* The channels, each modulated at 0 Hz and moved to its offset, summed at the SDR rate into buff (engine mode: their
 * DSP rate samples go to the group's TX ring). Returns the number of SDR rate samples made */
static int sdr_write_channels(sdr_t *sdr, sample_t **samples, uint8_t **power, int num, int *on, int channels, float *buff)
{
	int c, s;
	int n, total = -1;

	for (c = 0; c < channels + (sdr->paging_channel ? 1 : 0); c++) {
		sdr_chan_t *ch = &sdr->chan[c];

		memset(sdr->modbuff, 0, sizeof(*sdr->modbuff) * num * 2);
		if (c == sdr->paging_channel && sdr->paging_channel) {
			/* the paging channel carries the channel switched to it; else
			 * it runs without carrier, so its states stay continuous */
			int pc;

			for (pc = 0; pc < channels; pc++)
				if (on[pc])
					break;
			if (pc < channels)
				fm_modulate_complex(&ch->fm_mod, samples[pc], power[pc], num, sdr->modbuff);
			else
				fm_modulate_complex(&ch->fm_mod, sdr->zero_spl, sdr->zero_power, num, sdr->modbuff);
		} else if (on[c] && sdr->paging_channel) {
			/* switched to the paging channel: this one without carrier */
			fm_modulate_complex(&ch->fm_mod, sdr->zero_spl, sdr->zero_power, num, sdr->modbuff);
		} else if (ch->am)
			am_modulate_complex(&ch->am_mod, samples[c], power[c], num, sdr->modbuff);
		else
			fm_modulate_complex(&ch->fm_mod, samples[c], power[c], num, sdr->modbuff);
		for (s = 0; s < num; s++) {
			sdr->ch_i[s] = sdr->modbuff[2 * s];
			sdr->ch_q[s] = sdr->modbuff[2 * s + 1];
		}
		if (sdr->use_engine) {
			/* the channel's DSP samples, a row of all channels goes
			 * into the group's TX ring below */
			memcpy(sdr->eng_i[c], sdr->ch_i, num * sizeof(*sdr->ch_i));
			memcpy(sdr->eng_q[c], sdr->ch_q, num * sizeof(*sdr->ch_q));
			continue;
		}
		n = channelizer_tx_process(&ch->tx_ch, sdr->ch_i, sdr->ch_q, num, buff);
		if (total >= 0 && n != total)
			LOGP(DSDR, LOGL_ERROR, "TX synthesizers out of step (%d / %d samples), please fix!\n", n, total);
		total = n;
	}
	if (sdr->use_engine) {
		double chan_tx_freq[SDR_STATUS_MAX_CHANNELS];
		int written = sdr_port_write(sdr->port, sdr->eng_i, sdr->eng_q, num);

		if (written < num)
			LOGP(DSDR, LOGL_ERROR, "Write SDR buffer overflow (%d of %d DSP samples fit)!\n", written, num);
		/* the channels' state; the IQ levels count in the TX thread */
		for (c = 0; c < channels && c < SDR_STATUS_MAX_CHANNELS; c++)
			chan_tx_freq[c] = sdr->chan[c].tx_frequency;
		sdr_status_tx_accumulate(NULL, 0, power, num, channels, sdr->amplitude, chan_tx_freq);
		/* a TX file read fast without an RX file: the clock follows what is sent */
		if (tx_driver == 8 && rx_driver != 8)
			sdr_file_clock_advance(num, sdr->samplerate);
		return num;
	}
	return total;
}

/* The caller's IQ of the whole band at the SDR rate into buff (on a backend: to its ring at the DSP rate).
 * Returns the number of SDR rate samples made */
static int sdr_write_band(sdr_t *sdr, sample_t **samples, int num, float *buff)
{
	int s;
	/* channels = 0: the caller's IQ (interleaved float) is the whole band */
	float *in = (float *)samples;

	if (sdr->band_client) {
		/* on the backend: the channel's rows at its level (1 / N max
		 * of full scale, as every channel there) */
		int written;

		for (s = 0; s < num; s++) {
			sdr->eng_i[0][s] = in[2 * s] * sdr->amplitude;
			sdr->eng_q[0][s] = in[2 * s + 1] * sdr->amplitude;
		}
		written = sdr_port_write(sdr->port, sdr->eng_i, sdr->eng_q, num);
		if (written < num)
			LOGP(DSDR, LOGL_ERROR, "Write SDR buffer overflow (%d of %d DSP samples fit)!\n", written, num);
		return num;
	}
	for (s = 0; s < num; s++) {
		sdr->ch_i[s] = in[2 * s];
		sdr->ch_q[s] = in[2 * s + 1];
	}
	return channelizer_tx_process(&sdr->band_tx, sdr->ch_i, sdr->ch_q, num, buff);
}

/* The SDR rate IQ (sent pairs) into the ring of the TX thread */
static void sdr_write_ring(sdr_t *sdr, float *buff, int sent)
{
	/* store data towards SDR in ring buffer */
	int fill, space, in;

	fill = (sdr->thread_write.in - sdr->thread_write.out + sdr->thread_write.buffer_size) % sdr->thread_write.buffer_size;
	space = (sdr->thread_write.out - sdr->thread_write.in + sdr->thread_write.buffer_size - 2 + sdr->thread_write.buffer_size) % sdr->thread_write.buffer_size;

	/* debug fill level */
	if (fill > sdr->thread_write.max_fill)
		sdr->thread_write.max_fill = fill;
	if (sdr->thread_write.max_fill_timer == 0.0)
		sdr->thread_write.max_fill_timer = get_time();
	if (get_time() - sdr->thread_write.max_fill_timer > 1.0) {
		sdr->thread_write.max_fill = 0;
		sdr->thread_write.max_fill_timer += 1.0;
	}

	/* the ring holds SDR rate samples */
	if (space < sent * 2) {
		LOGP(DSDR, LOGL_ERROR, "Write SDR buffer overflow!\n");
		sent = space / 2;
	}
#ifdef DEBUG_BUFFER
	printf("Writing %d samples to write buffer.\n", sent);
#endif
	in = sdr->thread_write.in;
	{
		int first = (sdr->thread_write.buffer_size - in) / 2;	/* IQ pairs up to the end of the ring */

		if (first > sent)
			first = sent;
		/* the ring's volatile only orders the index updates (with
		 * __sync_synchronize); the samples are plain copies */
		memcpy((float *)sdr->thread_write.buffer + in, buff, first * 2 * sizeof(*buff));
		memcpy((float *)sdr->thread_write.buffer, buff + first * 2, (sent - first) * 2 * sizeof(*buff));
		in = (in + sent * 2) % sdr->thread_write.buffer_size;
	}
	__sync_synchronize();
	sdr->thread_write.in = in;
}

int sdr_write(void *inst, sample_t **samples, uint8_t **power, int num, enum paging_signal __attribute__((unused)) *paging_signal, int *on, int channels)
{
	sdr_t *sdr = (sdr_t *)inst;
	float *buff = NULL;
	int c, s;
	int sent = 0;

	/* Safety check: don't write if TX is not configured (rx_only mode) */
	if (sdr_config && sdr_config->rx_only) {
		LOGP(DSDR, LOGL_ERROR, "sdr_write() called in RX-only mode - this is a bug!\n");
		return num;  /* Pretend we sent everything */
	}

	if (num > sdr->buffer_size) {
		fprintf(stderr, "exceeding maximum size given by sdr->buffer_size, please fix!\n");
		abort();
	}
	if (channels != sdr->channels && channels != 0) {
		LOGP(DSDR, LOGL_ERROR, "Invalid number of channels, please fix!\n");
		abort();
	}

	/* sdr_read() evaluates the status once a second, but not when nothing is received */
	if (sdr_config && (sdr_config->tx_only || sdr_config->rx_clock_only))
		sdr_status_snapshot(get_time());

	/* all channels, each modulated at 0 Hz at the DSP rate and synthesized
	 * to its frequency at the SDR rate, added up in tx_sum */
	buff = sdr->tx_sum;
	if (channels && sdr->use_engine) {
		/* engine mode: the device TX thread makes the SDR rate IQ */
	} else
		memset(buff, 0, sizeof(*buff) * 2 * channelizer_tx_max(channels ? &sdr->chan[0].tx_ch : &sdr->band_tx, num));
	if (channels) {
		sent = sdr_write_channels(sdr, samples, power, num, on, channels, buff);
		if (sdr->use_engine)
			return num;
	} else {
		sent = sdr_write_band(sdr, samples, num, buff);
		if (sdr->band_client)
			return num;
	}
	/* keep the sum within the range of the device (all carriers at full level) */
	for (s = 0; s < sent * 2; s++)
		buff[s] *= LIMIT_IQ_LEVEL;

	/* TX level diagnostics via status objects */
	if (channels) {
		double chan_tx_freq[SDR_STATUS_MAX_CHANNELS];
		for (c = 0; c < channels && c < SDR_STATUS_MAX_CHANNELS; c++)
			chan_tx_freq[c] = sdr->chan[c].tx_frequency;
		sdr_status_tx_accumulate(buff, sent, power, num, channels, sdr->amplitude, chan_tx_freq);
	} else
		sdr_status_tx_iq_accumulate(buff, sent);

	record_iq(1, buff, sent, sdr->wavespl0, sdr->wavespl1);
	if (sdr->threads)
		sdr_write_ring(sdr, buff, sent);

	/* a TX file written fast without an RX file: the clock follows what is sent */
	if (tx_driver == 8 && rx_driver != 8)
		sdr_file_clock_advance(num, sdr->samplerate);
	/* the caller counts in DSP rate samples */
	return num;
}

/* The ADC level, as observations and recommendations (the gain is the
 * operator's): clipping hurts every channel, a level near full scale
 * leaves no room for a stronger signal. Each is told when it starts, every
 * 10 s while it lasts, and when it ends. Call it after a status snapshot
 * (snap: one was taken now). */
#define RX_NEAR_FULL_DBFS	-3.0	/* peak above it: near full scale */
#define RX_NEAR_FULL_HYST_DB	1.0	/* ends below RX_NEAR_FULL_DBFS by this */
#define RX_LEVEL_REPEAT_S	10.0
static void sdr_rx_level_notice(int snap, double now)
{
	static int clipping = 0, near_full = 0;
	static double clip_report = 0.0, near_report = 0.0;
	const sdr_rx_status_t *rx = &sdr_status_get()->rx;
	double peak, peak_db, rms_db;

	if (!snap || !rx->valid || rx->sample_count <= 0)
		return;
	peak = (rx->peak_i > rx->peak_q) ? rx->peak_i : rx->peak_q;
	peak_db = (peak > 0.0) ? 20.0 * log10(peak) : -120.0;
	rms_db = (rx->rms > 0.0) ? 20.0 * log10(rx->rms) : -120.0;

	if (rx->clip_soft > 0) {
		if (!clipping || now - clip_report >= RX_LEVEL_REPEAT_S) {
			LOGP(DSDR, LOGL_NOTICE, "RX clipping: %.2f %% of the samples near full scale (%.2f %% at the ADC rail), rms %.1f dBFS, DC %.3f / %.3f: the gain is too high for this signal, a lower --sdr-rx-gain is recommended.\n",
			     100.0 * rx->clip_soft / rx->sample_count, 100.0 * rx->clip_hard / rx->sample_count,
			     rms_db, rx->dc_offset_i, rx->dc_offset_q);
			clip_report = now;
		}
		clipping = 1;
		near_full = 0;	/* clipping says more; told again when it ends */
		return;
	}
	if (clipping) {
		LOGP(DSDR, LOGL_NOTICE, "RX clipping ended (peak %.1f dBFS).\n", peak_db);
		clipping = 0;
	}
	if (peak_db > RX_NEAR_FULL_DBFS) {
		if (!near_full || now - near_report >= RX_LEVEL_REPEAT_S) {
			LOGP(DSDR, LOGL_NOTICE, "RX level near full scale: peak %.1f dBFS (%.1f dB headroom), rms %.1f dBFS: a stronger signal will clip, a lower --sdr-rx-gain leaves room.\n",
			     peak_db, -peak_db, rms_db);
			near_report = now;
		}
		near_full = 1;
	} else if (near_full && peak_db < RX_NEAR_FULL_DBFS - RX_NEAR_FULL_HYST_DB) {
		LOGP(DSDR, LOGL_NOTICE, "RX level below %.0f dBFS again (peak %.1f dBFS).\n", RX_NEAR_FULL_DBFS, peak_db);
		near_full = 0;
	}
}

static void (*iq_tap)(const float *iq, int num);

void sdr_set_iq_tap(void (*tap)(const float *iq, int num))
{
	iq_tap = tap;
}

static void (*channel_tap)(int channel, const float *iq, int num);

void sdr_set_channel_tap(void (*tap)(int channel, const float *iq, int num))
{
	channel_tap = tap;
}

/* The channels of a read: each one from the SDR rate IQ (or the engine's rows), demodulated, its levels measured.
 * Returns the samples per channel */
static int sdr_read_channels(sdr_t *sdr, sample_t **samples, int num, int channels, double *rf_level_db, float *lin, int take, int all_in)
{
	int count = 0, c, s;

	int rows = 0;

	/* engine mode: the rows the device RX thread made, all channels */
	if (sdr->use_engine) {
		double now = get_time();

		rows = sdr_port_read(sdr->port, sdr->eng_i, sdr->eng_q, num);
		if (all_in && rows < num)
			rx_file_drained = 1;
		/* the engine's faults, once a second when they change */
		if (now - sdr->eng_report >= 1.0) {
			long missing = sdr->port->view->tx_missing, dropped = sdr->port->view->rx_dropped;

			if (missing != sdr->eng_missing || dropped != sdr->eng_dropped)
				LOGP(DSDR, LOGL_ERROR, "Filter bank engine: TX rows missing %ld, RX rows dropped %ld in the last %.1f s (total %ld / %ld)\n",
				     missing - sdr->eng_missing, dropped - sdr->eng_dropped, now - sdr->eng_report, missing, dropped);
			sdr->eng_missing = missing;
			sdr->eng_dropped = dropped;
			sdr->eng_report = now;
		}
	}
	for (c = 0; c < channels; c++) {
		sdr_chan_t *ch = &sdr->chan[c];
		int n;

		if (sdr->use_engine) {
			n = rows;
			memcpy(sdr->ch_i, sdr->eng_i[c], n * sizeof(*sdr->ch_i));
			memcpy(sdr->ch_q, sdr->eng_q[c], n * sizeof(*sdr->ch_q));
		} else
			n = channelizer_rx_process(&ch->rx_ch, lin, take, num, sdr->ch_i, sdr->ch_q);
		if (c == 0)
			count = n;
		else if (n != count)
			LOGP(DSDR, LOGL_ERROR, "RX channelizers out of step (%d / %d samples), please fix!\n", n, count);
		for (s = 0; s < n; s++) {
			sdr->modbuff[2 * s] = sdr->ch_i[s];
			sdr->modbuff[2 * s + 1] = sdr->ch_q[s];
		}
		if (channel_tap)
			channel_tap(c, sdr->modbuff, n);
		if (rf_level_db)
			rf_level_db[c] = NAN;
		if (ch->am)
			am_demodulate_complex(&ch->am_demod, samples[c], n, sdr->modbuff, sdr->modbuff_I, sdr->modbuff_Q, sdr->modbuff_carrier);
		else {
			fm_demodulate_complex(&ch->fm_demod, samples[c], n, sdr->modbuff, sdr->modbuff_I, sdr->modbuff_Q);
			if (ch->rx_off_sum)
				rx_off_feed(ch, samples[c], n);
		}
		sender_t *sender = get_sender_by_empfangsfrequenz(ch->rx_frequency);
		if (!sender || !n)
			continue;
		double min, max, avg;
		avg = 0.0;
		for (s = 0; s < n; s++) {
			/* average the square length of vector */
			avg += sdr->modbuff_I[s] * sdr->modbuff_I[s] + sdr->modbuff_Q[s] * sdr->modbuff_Q[s];
		}
		avg = sqrt(avg / (double)n); /* RMS */
		avg = log10(avg) * 20;
		display_measurements_update(ch->dmp_rf_level, avg, 0.0);
		if (rf_level_db)
			rf_level_db[c] = avg;
		if (!ch->am) {
			min = 0.0;
			max = 0.0;
			avg = 0.0;
			for (s = 0; s < n; s++) {
				avg += samples[c][s];
				if (s == 0 || samples[c][s] > max)
					max = samples[c][s];
				if (s == 0 || samples[c][s] < min)
					min = samples[c][s];
			}
			avg /= (double)n;
			display_measurements_update(ch->dmp_freq_offset, avg / 1000.0, 0.0);
			/* use half min and max, because we want the deviation above/below (+-) center frequency. */
			display_measurements_update(ch->dmp_deviation, min / 2.0 / 1000.0, max / 2.0 / 1000.0);
			sdr_status_rx_chan_update(c, rf_level_db ? rf_level_db[c] : avg, avg, max - min, ch->rx_frequency);
		}
	}

	return count;
}

/* A read without channels: the whole band as interleaved float. Returns the samples */
static int sdr_read_band(sdr_t *sdr, sample_t **samples, int num, float *lin, int take)
{
	int count, s;

	/* channels = 0: the whole band, interleaved float to the caller */
	float *o = (float *)samples;

	if (sdr->band_client) {
		/* on the backend: the channel's rows */
		count = sdr->port->n_rx ? sdr_port_read(sdr->port, sdr->eng_i, sdr->eng_q, num) : 0;
		for (s = 0; s < count; s++) {
			o[2 * s] = sdr->eng_i[0][s];
			o[2 * s + 1] = sdr->eng_q[0][s];
		}
	} else if (sdr->band_rx_pass) {
		/* in the caller's buffer already */
		count = take;
	} else {
		count = channelizer_rx_process(&sdr->band_rx, lin, take, num, sdr->ch_i, sdr->ch_q);
		for (s = 0; s < count; s++) {
			o[2 * s] = sdr->ch_i[s];
			o[2 * s + 1] = sdr->ch_q[s];
		}
	}

	return count;
}

int sdr_read(void *inst, sample_t **samples, int num, int channels, double *rf_level_db)
{
	sdr_t *sdr = (sdr_t *)inst;
	float *lin = sdr->rx_lin;
	int count = 0, avail, need, take, used = 0, out, all_in;

	/* on a backend: once a second, is it still there? Gone: the program
	 * ends (-EPERM: the sender loop quits) */
	if (sdr->use_client) {
		double t = get_time();

		if (t - sdr->client_check >= 1.0) {
			sdr->client_check = t;
			if (!sdr_client_alive(&sdr->client)) {
				LOGP(DSDR, LOGL_ERROR, "SDR backend '%s' is gone, ending.\n", sdr_config->backend);
				return -EPERM;
			}
		}
	}

	/* No RX in tx_only mode (e.g. rpitx). The sender loop of libmobile reads
	 * on every turn, so this is expected: nothing received. */
	if (sdr_config && sdr_config->tx_only)
		return 0;

	/* RX as the TX's clock only: the read thread keeps the time stamps
	 * coming; what it read is dropped here, nothing is received */
	if (sdr_config && sdr_config->rx_clock_only) {
		__sync_synchronize();
		sdr->thread_read.out = sdr->thread_read.in;
		__sync_synchronize();
		return 0;
	}

	if (num > sdr->buffer_size) {
		fprintf(stderr, "exceeding maximum size given by sdr->buffer_size, please fix!\n");
		abort();
	}

	/* an IQ file all in the ring before this read: a short read is its end */
	all_in = rx_file_all_in;
	/* SDR rate IQ from the ring: exactly what num DSP samples need (the
	 * same for every channel: same rates, same stages), or what is there */
	__sync_synchronize();
	avail =((sdr->thread_read.in - sdr->thread_read.out + sdr->thread_read.buffer_size) % sdr->thread_read.buffer_size) / 2;
	if (channels && sdr->use_engine) {
		/* the channels come from the engine; the raw ring only feeds the
		 * status and the displays: take what is there */
		need = avail;
	} else
		need = channelizer_rx_need(channels ? &sdr->chan[0].rx_ch : &sdr->band_rx, num);
	if (need > sdr->rx_max_in)
		need = sdr->rx_max_in;
	/* an IQ file read fast: the block is what the caller asks for, not
	 * what the read thread has put in the ring by now (that depends on the
	 * threads' timing, and a trim set by the decoder would come at another
	 * sample: runs of the same file would differ, 11 vs 13 POCSAG pages
	 * at 1 dB) */
	if (rx_driver == 8 && sdr_file_fast() && !(channels && sdr->use_engine)) {
		while (avail < need && !rx_file_all_in) {
			usleep(100);
			__sync_synchronize();
			avail = ((sdr->thread_read.in - sdr->thread_read.out + sdr->thread_read.buffer_size) % sdr->thread_read.buffer_size) / 2;
		}
		all_in = rx_file_all_in;
	}
	take = (avail < need) ? avail : need;
	if (all_in && take < need && !(channels && sdr->use_engine))
		rx_file_drained = 1;
	out = sdr->thread_read.out;
	/* the band passes unchanged: straight from the ring to the caller, the
	 * status and the displays below see the same samples there */
	if (!channels && !sdr->band_client && sdr->band_rx_pass)
		lin = (float *)samples;
	{
		int first = (sdr->thread_read.buffer_size - out) / 2;	/* IQ pairs up to the end of the ring */

		if (first > take)
			first = take;
		memcpy(lin, (const float *)sdr->thread_read.buffer + out, first * 2 * sizeof(*lin));
		memcpy(lin + first * 2, (const float *)sdr->thread_read.buffer, (take - first) * 2 * sizeof(*lin));
	}
	used = take;

	if (channels)
		count = sdr_read_channels(sdr, samples, num, channels, rf_level_db, lin, take, all_in);
	else
		count = sdr_read_band(sdr, samples, num, lin, take);

	/* the ring advances by what the channelizers took */
	sdr->thread_read.out = (sdr->thread_read.out + 2 * used) % sdr->thread_read.buffer_size;

	if (sdr_rx_overflow) {
		LOGP(DSDR, LOGL_ERROR, "SDR RX overflow!\n");
		sdr_rx_overflow = 0;
		rx_overflows++;
	}

	/* IQ level, status, IQ and spectrum display of the SDR rate IQ */
	sdr_status_rx_accumulate(lin, used);
	{
		double now = get_time();

		sdr_rx_level_notice(sdr_status_snapshot(now), now);
	}
	sdr_spectral_snapshot(get_time());
	if (iq_tap)
		iq_tap(lin, used);
	display_iq(lin, used);
	display_spectrum(lin, used);

	/* an IQ file read fast: the program's clock follows the samples it took (this thread) */
	if (count > 0 && rx_driver == 8)
		sdr_file_clock_advance(count, sdr->samplerate);

	return count;
}

/* Backend: drain the raw SDR rate ring that the RX thread fills beside the
 * engine (no program reads it there): the RX status (clipping, DC, levels)
 * and the overflow report. No displays (the backend has no terminal UI).
 * Call it from the backend's main loop, more often than the ring fills
 * (4 x buffer_size); a full ring only cuts what the status sees. */
void sdr_server_poll(void *inst)
{
	sdr_t *sdr = (sdr_t *)inst;
	int avail, take, first, out;

	if (!sdr || !sdr->rx_lin || !sdr->thread_read.buffer)
		return;
	while (1) {
		__sync_synchronize();
		avail = ((sdr->thread_read.in - sdr->thread_read.out + sdr->thread_read.buffer_size) % sdr->thread_read.buffer_size) / 2;
		if (!avail)
			break;
		take = (avail > sdr->rx_max_in) ? sdr->rx_max_in : avail;
		out = sdr->thread_read.out;
		first = (sdr->thread_read.buffer_size - out) / 2;
		if (first > take)
			first = take;
		memcpy(sdr->rx_lin, (const float *)sdr->thread_read.buffer + out, first * 2 * sizeof(*sdr->rx_lin));
		memcpy(sdr->rx_lin + first * 2, (const float *)sdr->thread_read.buffer, (take - first) * 2 * sizeof(*sdr->rx_lin));
		__sync_synchronize();	/* copied before the RX thread may reuse it */
		sdr->thread_read.out = (out + 2 * take) % sdr->thread_read.buffer_size;
		sdr_status_rx_accumulate(sdr->rx_lin, take);
		if (iq_tap)
			iq_tap(sdr->rx_lin, take);
	}
	/* an IQ file: played out when all of it is in, the raw ring is empty
	 * (above) and every group's rows are read (the programs read them
	 * from their ports, not through sdr_read) */
	if (rx_file_all_in && !rx_file_drained && sdr->use_engine && !sdr->use_client
	 && sdr_engine_rx_pending(&sdr->engine) == 0)
		rx_file_drained = 1;
	if (sdr_rx_overflow) {
		LOGP(DSDR, LOGL_ERROR, "SDR RX overflow!\n");
		sdr_rx_overflow = 0;
		rx_overflows++;
	}
	/* the ADC level hurts every program's channels: tell the operator */
	{
		double now = get_time();

		sdr_rx_level_notice(sdr_status_snapshot(now), now);
	}
}

/* TX driver has no device time reference, so its send() backpressure is the
 * only clock that matches the DAC rate. */
/* The SDR cannot go on (a TX transport broken): the exit code the program
 * should end with, 0: it works */
int sdr_finished(void)
{
	/* the RX file played out (it ends a run), else a TX file at its --sdr-file-seconds */
	if (rx_driver == 8)
		return sdr_file_rx_ended() && !sdr_file_rx_failed() && rx_file_drained;
	return tx_driver == 8 && sdr_file_tx_ended();
}

int sdr_device_centre(int tx, double *centre)
{
	if (tx || !sdr_file_rx_active())
		return -ENODEV;
	*centre = sdr_file_rx_centre();
	return 0;
}

int sdr_fatal(void)
{
	/* an IQ file that failed in the middle (a list entry with another centre ...) */
	if (rx_driver == 8 && sdr_file_rx_failed())
		return 1;
#ifdef HAVE_UHD
	if (tx_driver == 1 && uhd_tx_dead())
		return UHD_EXIT_TX_DEAD;
#endif
	return 0;
}

static sdr_clock_status_t clock_status;
#ifdef HAVE_UHD
static double clock_polled;
#endif

void sdr_clock_poll(void)
{
	/* no device time (not UHD): the RX stream's count is the device's clock */
	if (tx_driver != 1 && rx_driver != 1) {
		sdr_clock_status_t now;

		/* IQ files: no device; split: the RX device's clock is not the TX's */
		if (!rx_driver || rx_driver == 8 || (tx_driver && !sdr_one_device()))
			return;
		memset(&now, 0, sizeof(now));
		pthread_mutex_lock(&rx_pair_lock);
		now.rx_time = rx_pair;
		pthread_mutex_unlock(&rx_pair_lock);
		if (!now.rx_time.seq)
			return;
		now.valid = 1;
		snprintf(now.clock_source, sizeof(now.clock_source), "the device's own");
		snprintf(now.time_source, sizeof(now.time_source), "the RX samples counted");
		now.ref_locked = -1;
		now.gps_locked = -1;
		now.temperature = NAN;
		clock_status = now;
		return;
	}
#ifdef HAVE_UHD
	sdr_clock_status_t now;
	struct timespec ts;
	double t;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	t = ts.tv_sec + ts.tv_nsec / 1e9;
	if (t - clock_polled < 1.0)
		return;
	clock_polled = t;
	if (uhd_clock_status(&now) < 0)
		return;
	/* a lock change (the first state goes with the clock monitor's line) */
	if (clock_status.valid && (now.ref_changes != clock_status.ref_changes || now.gps_changes != clock_status.gps_changes))
		LOGP(DUHD, LOGL_NOTICE, "Clock: reference %s%s%s (lock changes so far: reference %lu, GPS %lu)\n",
		     now.clock_source,
		     now.ref_locked < 0 ? "" : now.ref_locked ? " locked" : " NOT LOCKED",
		     now.gps_locked < 0 ? "" : now.gps_locked ? ", GPS locked" : ", GPS NOT LOCKED",
		     now.ref_changes, now.gps_changes);
	clock_status = now;
#endif
}

int sdr_set_rpitx(int drive, int keying)
{
	int rc = -ENODEV;

#ifdef HAVE_RPITX
	if (tx_driver == 3) {
		rc = rpitx_set_drive(drive);
		if (rc == 0)
			rpitx_set_keying(keying);
	}
#endif
	if (rc < 0)
		return rc;
	sdr_config->rpitx_drive = drive;
	sdr_config->rpitx_keying = keying;
	LOGP(DSDR, LOGL_NOTICE, "rpitx: drive level %d, the carrier %s.\n", drive, keying ? "is keyed" : "stays on");
	return 0;
}

/* a driver that tunes anew for another correction; the frequency is the one it has */
static int retune_for_ppm(int tx, double ppm)
{
	int driver = tx ? tx_driver : rx_driver;
	int rc = -ENOTSUP;

#ifdef HAVE_SOAPY
	if (driver == 2)
		rc = soapy_set_ppm(tx, ppm);
#endif
#ifdef HAVE_RTLSDR
	if (driver == 4) {
		rtl_set_ppm(ppm);
		rc = 0;
	}
#endif
	if (rc < 0)
		return rc;
	return tx ? sdr_set_tx_frequency(tx_centre + sdr_config->tx_upconverter + tx_band_shift)
		  : sdr_set_rx_frequency(rx_centre + sdr_config->rx_upconverter + rx_band_shift);
}

int sdr_set_ppm(int tx, double ppm)
{
	int driver = tx ? tx_driver : rx_driver;
	double before = tx ? sdr_config->tx_ppm : sdr_config->rx_ppm;
	int rc;

	if (!isfinite(ppm) || fabs(ppm) > SDR_MAX_PPM)
		return -EINVAL;
	if (driver != 1 && driver != 2 && driver != 4)
		return driver ? -ENOTSUP : -ENODEV;
#ifdef HAVE_UHD
	if (driver == 1)
		rc = uhd_set_ppm(tx, ppm);
	else
#endif
	{
		rc = retune_for_ppm(tx, ppm);
		if (rc < 0)
			retune_for_ppm(tx, before);
	}
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "%s correction %+.3f ppm: the device refused it.\n", tx ? "TX" : "RX", ppm);
		return rc;
	}
	if (tx)
		sdr_config->tx_ppm = ppm;
	else
		sdr_config->rx_ppm = ppm;
	LOGP(DSDR, LOGL_NOTICE, "%s correction is %+.3f ppm.\n", tx ? "TX" : "RX", ppm);
	return 0;
}

int sdr_set_tx_trim(double ppm)
{
#ifdef HAVE_UHD
	if (tx_driver == 1)
		return uhd_set_ppm(1, sdr_config->tx_ppm + ppm);
#endif
	(void)ppm;
	return -ENOTSUP;
}

int sdr_clock_status(sdr_clock_status_t *status)
{
	if (!clock_status.valid)
		return -1;
	*status = clock_status;
	return 0;
}

static int sdr_tx_device_paced(void)
{
#ifdef HAVE_UHD
	if (tx_driver == 1)
		return uhd_tx_device_paced();
#endif
#ifdef HAVE_SOAPY
	if (tx_driver == 2)
		return soapy_tx_device_paced();
#endif
#ifdef HAVE_RPITX
	/* the blocking write into the DMA FIFO is the only clock */
	if (tx_driver == 3)
		return rpitx_tx_device_paced();
#endif
	/* an IQ file: its write waits for the samples' time (or the program, fast) */
	if (tx_driver == 8)
		return 1;
	return 0;
}

/* how much do we need to send (in audio sample duration) to get the target delay (buffer size) */
static void apply_rx_bandwidth(sdr_t *sdr, int channel);

/* RX frequency trim of one channel (Hz, added to the channel's frequency):
 * the FM demodulator's oscillator moves the channel to 0 Hz before its
 * lowpass (fm_demod_set_offset()), so the channel filter follows the signal.
 * For a decoder that measures the carrier offset (AFC). Applies to the
 * samples demodulated from the next sdr_read() on. Limited so the channel
 * stays in the usable DSP band (0.4 of the DSP rate each side, the
 * channelizer's flat part); returns the trim set. Main thread (as sdr_read()).
 * With the IIR the whole Carson band is kept inside; with the linear filter
 * its flat part (what the decoder uses): a data channel's is much narrower
 * than Carson (AMPS at 48 kHz: +-1.2 kHz of trim with Carson, +-8 kHz with the
 * data filter's flat part; uncalibrated, 6.4 kHz off, 7 dB CNR: 62 -> 105 of
 * 150 RECC words; the stop edge instead: 48, the filter is wide then). */
double sdr_set_rx_trim(void *inst, int channel, double hz)
{
	sdr_t *sdr = (sdr_t *)inst;
	double max;

	if (!sdr || channel < 0 || channel >= sdr->channels || !sdr->chan[channel].rx_init || sdr->chan[channel].am)
		return 0.0;
	if (sdr->chan[channel].rx_fir_on) {
		double pass, stop;

		rx_fir_edges(&sdr->chan[channel], sdr->chan[channel].rx_carson, sdr->samplerate, &pass, &stop);
		max = 0.4 * sdr->samplerate - pass;
	} else
		max = 0.4 * sdr->samplerate - sdr->bandwidth / 2.0;
	if (max < 0.0)
		max = 0.0;
	if (hz > max)
		hz = max;
	if (hz < -max)
		hz = -max;
	if (hz != sdr->chan[channel].rx_trim) {
		fm_demod_set_offset(&sdr->chan[channel].fm_demod, hz);
		sdr->chan[channel].rx_trim = hz;
		/* a wide filter moves with the channel: keep it off the centre */
		if (sdr->chan[channel].rx_bandwidth_req > 0.0)
			apply_rx_bandwidth(sdr, channel);
	}
	return hz;
}

/* the RX channel filter asked for, limited: wider than Carson only as far as
 * the filter stays off the SDR centre (its DC spike / LO leakage, the
 * channel placement keeps Carson off it) by RX_DC_GUARD, and within the
 * usable DSP band */
#define RX_DC_GUARD	1000.0
static void apply_rx_bandwidth(sdr_t *sdr, int channel)
{
	sdr_chan_t *ch = &sdr->chan[channel];
	double hz = ch->rx_bandwidth_req, room;

	if (hz <= 0.0)
		hz = sdr->bandwidth;
	if (hz > sdr->bandwidth) {
		room = 2.0 * (fabs(ch->rx_offset + ch->rx_trim) - RX_DC_GUARD);
		if (hz > room)
			hz = room;
		if (hz < sdr->bandwidth)
			hz = sdr->bandwidth;
	}
	if (hz > 0.8 * sdr->samplerate)
		hz = 0.8 * sdr->samplerate;
	if (hz != ch->rx_bandwidth) {
		if (ch->rx_fir_on) {
			double pass, stop;

			/* the same length (delay), the samples in it kept */
			rx_fir_edges(ch, hz, sdr->samplerate, &pass, &stop);
			if (resamp_filter_change(&ch->rx_fir, sdr->samplerate, pass, stop, RX_FIR_ATTEN) < 0) {
				LOGP(DSDR, LOGL_NOTICE, "RX channel %d: the channel filter cannot be %.0f Hz wide in %d taps: kept\n", channel, hz, ch->rx_fir.taps);
				return;
			}
			/* a DATA channel's width follows our uncertainty */
			if (ch->rx_shape == SDR_RX_SHAPE_DATA && ch->rx_bandwidth < 0.0)
				rx_fir_log(ch, channel, pass, stop, sdr->samplerate);
		} else
			fm_demod_set_bandwidth(&ch->fm_demod, hz);
		ch->rx_bandwidth = hz;
	}
}

/* A band receiver (channels = 0): a linear-phase channel filter on the band,
 * flat to pass_hz, stopped from stop_hz (each side of the centre). Without it
 * the band is as wide as its rate allows (halfbands pass 0.4 of the rate: a
 * neighbour 200 kHz away at 480 kHz passes). Call after sdr_open(), before
 * sdr_start(). Main thread. */
int sdr_set_rx_band_filter(void *inst, double pass_hz, double stop_hz)
{
	sdr_t *sdr = (sdr_t *)inst;
	int rc;

	if (!sdr || !sdr->band_rx_init)
		return -EINVAL;
	channelizer_exit(&sdr->band_rx);
	sdr->band_rx_init = 0;
	rc = channelizer_rx_init_filter(&sdr->band_rx, sdr->rx_rate, sdr->samplerate, sdr->lo_rx.band_shift, 2.0 * CHANNELIZER_PASS * sdr->samplerate, sdr->rx_max_in, pass_hz, stop_hz, 0.0);
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "RX band filter: %s\n", channelizer_error());
		return rc;
	}
	sdr->band_rx_init = 1;
	sdr->band_rx_pass = 0;
	LOGP(DSDR, LOGL_INFO, "RX band filter: flat to +-%.0f kHz, stopped from +-%.0f kHz (linear phase)\n", pass_hz / 1e3, stop_hz / 1e3);
	return 0;
}

/* RX channel filter bandwidth of one channel (Hz, both sidebands), for a
 * decoder that hunts with a wide filter and receives with a narrow one
 * (AFC); 0 = the channel's own (Carson) bandwidth. Limited (see
 * apply_rx_bandwidth()). Applies from the next sdr_read() on. Main thread. */
void sdr_set_rx_bandwidth(void *inst, int channel, double hz)
{
	sdr_t *sdr = (sdr_t *)inst;

	if (!sdr || channel < 0 || channel >= sdr->channels || !sdr->chan[channel].rx_init || sdr->chan[channel].am)
		return;
	sdr->chan[channel].rx_bandwidth_req = hz;
	apply_rx_bandwidth(sdr, channel);
}

int sdr_get_tosend(void *inst, int buffer_size)
{
	sdr_t *sdr = (sdr_t *)inst;
	int count = 0;
	double ratio;	/* DSP samples per SDR sample */

	/* RX-only: nothing to send. The sender loop asks every round, this is not an error (it logged
	 * an error here every millisecond, 12 MB of log per minute). */
	if (sdr_config && sdr_config->rx_only)
		return 0;
	ratio = (double)sdr->samplerate / sdr->tx_rate;

	/* engine mode: the group's TX ring (DSP samples) kept at buffer_size;
	 * the device TX thread takes from it at the device clock */
	if (sdr->use_engine && sdr->port && sdr->port->n_tx) {
		/* the device's advance is part of the buffer */
		count = buffer_size - (sdr->buffer_size - sdr->eng_ring_target) - sdr_port_tx_fill(sdr->port);
		return (count > 0) ? count : 0;
	}

	/* Device paced: keep the write ring filled to buffer_size. The write
	 * thread drains it through the blocking send(), i.e. at the device
	 * sample clock, so production follows that clock and cannot drift. */
	if (sdr->threads && sdr_tx_device_paced()) {
		int fill = (sdr->thread_write.in - sdr->thread_write.out + sdr->thread_write.buffer_size) % sdr->thread_write.buffer_size;
		static int logged = 0;

		if (!logged) {
			LOGP(DSDR, LOGL_NOTICE, "TX pacing: device sample clock (send backpressure), ring target %d samples (%.1f ms)\n",
			     buffer_size, 1000.0 * buffer_size / sdr->samplerate);
			logged = 1;
		}
		/* an IQ file written fast: whole buffers, each after the TX thread has taken the last */
		if (tx_driver == 8 && sdr_file_fast()) {
			while (fill > 0 && !sdr->thread_write.exit && !sdr_file_tx_ended()) {
				usleep(50);
				__sync_synchronize();
				fill = (sdr->thread_write.in - sdr->thread_write.out + sdr->thread_write.buffer_size) % sdr->thread_write.buffer_size;
			}
		}
		/* the ring holds SDR rate samples */
		count = buffer_size - (int)ceil(fill / 2 * ratio);
		return (count > 0) ? count : 0;
	}

#ifdef HAVE_UHD
	if (tx_driver == 1)
		count = uhd_get_tosend((int)(buffer_size / ratio));
#endif
#ifdef HAVE_SOAPY
	if (tx_driver == 2)
		count = soapy_get_tosend((int)(buffer_size / ratio));
#endif
#ifdef HAVE_RPITX
	if (tx_driver == 3)
		count = rpitx_get_tosend((int)(buffer_size / ratio));
#endif
	if (count < 0)
		return count;
	/* subtract what is in the ring, not sent to the SDR yet */
	{
		int fill = (sdr->thread_write.in - sdr->thread_write.out + sdr->thread_write.buffer_size) % sdr->thread_write.buffer_size;

		count -= fill / 2;
	}
	/* SDR rate -> DSP rate, rounding down, so we never overfill */
	count = (int)floor(count * ratio);
	if (count < 0)
		count = 0;
	return count;
}



/* Query SDR capabilities from configured device(s) */
static const char *driver_name(int driver)
{
	switch (driver) {
	case 1:
		return "uhd";
	case 2:
		return "soapy";
	case 3:
		return "rpitx";
	case 4:
		return "rtl";
	case 8:
		return "file";
	}
	return NULL;
}

/* What the device of a direction can do, NULL: no radio, or not known */
static const char *driver_duplex(int driver, int tx)
{
	enum sdr_duplex duplex = SDR_DUPLEX_NONE;

	(void)tx;
	switch (driver) {
#ifdef HAVE_UHD
	case 1:
		duplex = uhd_duplex(tx);
		break;
#endif
#ifdef HAVE_SOAPY
	case 2:
		duplex = soapy_duplex(tx);
		break;
#endif
	case 3:
		duplex = SDR_DUPLEX_TX;
		break;
	case 4:
		duplex = SDR_DUPLEX_RX;
		break;
	}
	return (duplex == SDR_DUPLEX_NONE) ? NULL : sdr_duplex_name(duplex);
}

static int time_stamps_used(void)
{
	int driver = tx_driver ? tx_driver : rx_driver;

#ifdef HAVE_UHD
	if (driver == 1)
		return uhd_time_stamps_used();
#endif
#ifdef HAVE_SOAPY
	if (driver == 2)
		return soapy_time_stamps_used();
#endif
	(void)driver;
	return 0;
}

struct sdr_client *sdr_get_client(void *inst)
{
	sdr_t *sdr = (sdr_t *)inst;

	return (sdr && sdr->use_client) ? &sdr->client : NULL;
}

int sdr_get_state(void *inst, sdr_state_t *state)
{
	sdr_t *sdr = (sdr_t *)inst;

	memset(state, 0, sizeof(*state));
	if (!sdr)
		return -ENODEV;
	state->dsp_rate = sdr->samplerate;
	state->channels = sdr->channels;
	state->filter_bank = sdr->use_engine && !sdr->use_client;
	if (sdr->use_client) {
		state->rx.used = sdr->port->n_rx > 0;
		state->tx.used = sdr->port->n_tx > 0;
		state->rx.driver = state->tx.driver = "backend";
		state->rx.centre = sdr->client.rx_centre;
		state->tx.centre = sdr->client.tx_centre;
	} else {
		state->rx.used = rx_driver != 0;
		state->time_stamps = time_stamps_used();
		state->rx.driver = driver_name(rx_driver);
		state->rx.duplex = driver_duplex(rx_driver, 0);
		state->rx.centre = rx_centre;
		state->rx.lo_offset = sdr->lo_rx.lo_offset;
		state->rx.rate = sdr->rx_rate;
		state->tx.used = tx_driver != 0;
		state->tx.driver = driver_name(tx_driver);
		state->tx.duplex = driver_duplex(tx_driver, 1);
		state->tx.centre = tx_centre;
		state->tx.lo_offset = sdr->lo_tx.lo_offset;
		state->tx.rate = sdr->tx_rate;
		if (sdr->rule_rx && state->rx.used)
			state->rx.usable = 2.0 * sdr_usable_half(sdr->rule_rx, sdr->rx_rate);
		if (sdr->rule_tx && state->tx.used)
			state->tx.usable = 2.0 * sdr_usable_half(sdr->rule_tx, sdr->tx_rate);
		if (!sdr->channels && !sdr->use_engine) {
			state->rx.band = state->rx.used ? rx_centre + rx_band_shift : 0.0;
			state->tx.band = state->tx.used ? tx_centre + tx_band_shift : 0.0;
		}
	}
	state->rx_overflows = rx_overflows - rx_overflows_0;
	state->tx_underflows = tx_underflows - tx_underflows_0;
	state->tx_seq_errors = tx_seq_errors - tx_seq_errors_0;
	state->tx_time_errors = tx_time_errors - tx_time_errors_0;
	if (sdr->port && sdr->port->view) {
		state->rx_dropped = sdr->port->view->rx_dropped - rx_dropped_0;
		state->tx_missing = sdr->port->view->tx_missing - tx_missing_0;
	}
	/* until enough samples are counted the values are sums */
	pthread_mutex_lock(&bias.lock);
	state->bias_running = bias.on && bias.count < sdr_config->samplerate;
	if (bias.on && !state->bias_running) {
		state->bias_i = bias.i;
		state->bias_q = bias.q;
	}
	pthread_mutex_unlock(&bias.lock);
	return 0;
}

void sdr_reset_counters(void *inst)
{
	sdr_t *sdr = (sdr_t *)inst;

	rx_overflows_0 = rx_overflows;
	tx_underflows_0 = tx_underflows;
	tx_seq_errors_0 = tx_seq_errors;
	tx_time_errors_0 = tx_time_errors;
	rx_dropped_0 = tx_missing_0 = 0;
	if (sdr && sdr->port && sdr->port->view) {
		rx_dropped_0 = sdr->port->view->rx_dropped;
		tx_missing_0 = sdr->port->view->tx_missing;
	}
}

int sdr_get_channel(void *inst, int channel, sdr_channel_state_t *state)
{
	sdr_t *sdr = (sdr_t *)inst;
	sdr_chan_t *ch;

	memset(state, 0, sizeof(*state));
	if (!sdr || channel < 0 || channel >= sdr->channels)
		return -ENOENT;
	ch = &sdr->chan[channel];
	state->rx_frequency = ch->rx_init ? ch->rx_frequency : 0.0;
	state->tx_frequency = ch->tx_init ? ch->tx_frequency : 0.0;
	state->rx_bandwidth = (ch->rx_bandwidth > 0.0) ? ch->rx_bandwidth : sdr->bandwidth;
	state->rx_trim = ch->rx_trim;
	state->am = ch->am;
	return 0;
}

int sdr_query_caps(sdr_caps_t *caps)
{
	int rc = 0;

	if (!caps)
		return -1;

	memset(caps, 0, sizeof(*caps));

	if (!sdr_config) {
		LOGP(DSDR, LOGL_ERROR, "SDR not configured, cannot query caps\n");
		return -1;
	}

	/* Copy upconverter offsets from config */
	caps->rx_upconverter = sdr_config->rx_upconverter;
	caps->tx_upconverter = sdr_config->tx_upconverter;

	/* Determine mode flags */
	caps->is_split = sdr_config->split_mode;
	caps->has_rx = !sdr_config->tx_only;
	caps->has_tx = !sdr_config->rx_only;

	/* Query RX device capabilities */
	if (caps->has_rx) {
#if defined(HAVE_UHD) || defined(HAVE_SOAPY) || defined(HAVE_RTLSDR)
		const char *rx_args = sdr_config->split_mode ?
			sdr_config->rx_device_args : sdr_config->device_args;
#endif
#if defined(HAVE_UHD) || defined(HAVE_SOAPY)
		int rx_channel = sdr_config->split_mode && sdr_config->rx_channel_given ?
			sdr_config->rx_channel : sdr_config->channel;
#endif

#ifdef HAVE_UHD
		int rx_is_uhd = sdr_config->split_mode ? sdr_config->rx_uhd : sdr_config->uhd;
		if (rx_is_uhd) {
			if (uhd_query_freq_range(rx_args, 0, rx_channel,
						 &caps->rx_freq_min, &caps->rx_freq_max) < 0) {
				LOGP(DSDR, LOGL_NOTICE, "Could not query RX freq range from UHD\n");
			}
			if (uhd_query_gain_info(rx_args, 0, rx_channel,
						&caps->rx_gain_min, &caps->rx_gain_max,
						caps->rx_gain_names, sizeof(caps->rx_gain_names)) < 0) {
				LOGP(DSDR, LOGL_NOTICE, "Could not query RX gain info from UHD\n");
			}
		}
#endif
#ifdef HAVE_SOAPY
		int rx_is_soapy = sdr_config->split_mode ? sdr_config->rx_soapy : sdr_config->soapy;
		if (rx_is_soapy) {
			if (soapy_query_freq_range(rx_args, SOAPY_SDR_RX, rx_channel,
						   &caps->rx_freq_min, &caps->rx_freq_max) < 0) {
				LOGP(DSDR, LOGL_NOTICE, "Could not query RX freq range from SoapySDR\n");
			}
			if (soapy_query_gain_info(rx_args, SOAPY_SDR_RX, rx_channel,
						  &caps->rx_gain_min, &caps->rx_gain_max,
						  caps->rx_gain_names, sizeof(caps->rx_gain_names)) < 0) {
				LOGP(DSDR, LOGL_NOTICE, "Could not query RX gain info from SoapySDR\n");
			}
		}
#endif
#ifdef HAVE_RTLSDR
		if (sdr_config->split_mode ? sdr_config->rx_rtl : sdr_config->rtl) {
			if (rtl_query_info(rx_args, &caps->rx_freq_min, &caps->rx_freq_max,
					   &caps->rx_gain_min, &caps->rx_gain_max) < 0)
				LOGP(DSDR, LOGL_NOTICE, "Could not query the RTL-SDR's RX range\n");
			else
				snprintf(caps->rx_gain_names, sizeof(caps->rx_gain_names), "TUNER");
		}
#endif
	}

	/* Query TX device capabilities */
	if (caps->has_tx) {
#if defined(HAVE_UHD) || defined(HAVE_SOAPY)
		const char *tx_args = sdr_config->split_mode ?
			sdr_config->tx_device_args : sdr_config->device_args;
		int tx_channel = sdr_config->split_mode && sdr_config->tx_channel_given ?
			sdr_config->tx_channel : sdr_config->channel;
#endif

#ifdef HAVE_UHD
		int tx_is_uhd = sdr_config->split_mode ? sdr_config->tx_uhd : sdr_config->uhd;
		if (tx_is_uhd) {
			if (uhd_query_freq_range(tx_args, 1, tx_channel,
						 &caps->tx_freq_min, &caps->tx_freq_max) < 0) {
				LOGP(DSDR, LOGL_NOTICE, "Could not query TX freq range from UHD\n");
			}
			if (uhd_query_gain_info(tx_args, 1, tx_channel,
						&caps->tx_gain_min, &caps->tx_gain_max,
						caps->tx_gain_names, sizeof(caps->tx_gain_names)) < 0) {
				LOGP(DSDR, LOGL_NOTICE, "Could not query TX gain info from UHD\n");
			}
		}
#endif
#ifdef HAVE_SOAPY
		int tx_is_soapy = sdr_config->split_mode ? sdr_config->tx_soapy : sdr_config->soapy;
		if (tx_is_soapy) {
			if (soapy_query_freq_range(tx_args, SOAPY_SDR_TX, tx_channel,
						   &caps->tx_freq_min, &caps->tx_freq_max) < 0) {
				LOGP(DSDR, LOGL_NOTICE, "Could not query TX freq range from SoapySDR\n");
			}
			if (soapy_query_gain_info(tx_args, SOAPY_SDR_TX, tx_channel,
						  &caps->tx_gain_min, &caps->tx_gain_max,
						  caps->tx_gain_names, sizeof(caps->tx_gain_names)) < 0) {
				LOGP(DSDR, LOGL_NOTICE, "Could not query TX gain info from SoapySDR\n");
			}
		}
#endif
	}

	LOGP(DSDR, LOGL_INFO, "SDR Capabilities:\n");
	LOGP(DSDR, LOGL_INFO, "  RX: %.0f - %.0f MHz, gain %.1f - %.1f dB, upconv %.0f Hz\n",
	     caps->rx_freq_min / 1e6, caps->rx_freq_max / 1e6,
	     caps->rx_gain_min, caps->rx_gain_max, caps->rx_upconverter);
	LOGP(DSDR, LOGL_INFO, "  TX: %.0f - %.0f MHz, gain %.1f - %.1f dB, upconv %.0f Hz\n",
	     caps->tx_freq_min / 1e6, caps->tx_freq_max / 1e6,
	     caps->tx_gain_min, caps->tx_gain_max, caps->tx_upconverter);
	if (caps->rx_gain_names[0])
		LOGP(DSDR, LOGL_INFO, "  RX gains: %s\n", caps->rx_gain_names);
	if (caps->tx_gain_names[0])
		LOGP(DSDR, LOGL_INFO, "  TX gains: %s\n", caps->tx_gain_names);

	return rc;
}



/*
 * The sample timeline (band mode, channels = 0), see sdr.h
 */

double sdr_raw_time(void)
{
	return sdr_tl_raw_now();
}

/* the band channelizers' delays, measured once (an impulse each time) */
static double band_rx_delay(sdr_t *sdr)
{
	static double d;
	static void *for_ch;

	if (!sdr->band_rx_init || sdr->band_rx_pass)
		return 0.0;
	if (for_ch != &sdr->band_rx) {
		d = channelizer_delay(&sdr->band_rx);
		if (isnan(d))
			d = 0.0;
		for_ch = &sdr->band_rx;
	}
	return d;
}

static double band_tx_delay(sdr_t *sdr)
{
	static double d;
	static void *for_ch;

	if (!sdr->band_tx_init)
		return 0.0;
	if (for_ch != &sdr->band_tx) {
		d = channelizer_delay(&sdr->band_tx);
		if (isnan(d))
			d = 0.0;
		for_ch = &sdr->band_tx;
	}
	return d;
}

/* RX and TX on one device: one oscillator clocks both */
static int sdr_one_device(void)
{
	return tx_driver && tx_driver == rx_driver && !(sdr_config && sdr_config->split_mode);
}

int sdr_rx_timeline(void *inst, sdr_timeline_t *tl)
{
	sdr_t *sdr = (sdr_t *)inst;
	sdr_tl_line_t l;
	double ratio;

	if (!sdr || sdr->channels || sdr->band_client || sdr->use_engine)
		return -ENOTSUP;
	if (sdr_tl_get(&tl_rx, &l) < 0)
		return -EAGAIN;
	/* DSP output k is the input at time k - delay (DSP samples): SDR sample (k - delay) / ratio */
	ratio = (double)sdr->samplerate / sdr->rx_rate;
	tl->pos = l.n0 * ratio + band_rx_delay(sdr);
	tl->raw = l.raw0;
	tl->rate = l.rate * ratio;
	tl->points = l.points;
	tl->resets = l.resets;
	tl->same_clock = sdr_one_device();
	tl->delay_unknown = 0;
	tl->lead = 0.0;
	return 0;
}

int sdr_tx_freq_error(void *inst, double *ppm)
{
	(void)inst;
#ifdef HAVE_RPITX
	if (tx_driver == 3) {
		int rc = rpitx_tx_freq_error(ppm);

		return (rc == 0) ? 0 : (rc == -2) ? -EAGAIN : -ENOTSUP;
	}
#endif
	(void)ppm;
	return -ENOTSUP;
}

/* how far the TX device's sample clock is off its rate against its own
 * carrier (ppm, + is fast); rpitx only, else -ENOTSUP */
int sdr_tx_rate_error(void *inst, double *ppm)
{
	(void)inst;
#ifdef HAVE_RPITX
	if (tx_driver == 3)
		return rpitx_tx_rate_error(ppm) == 0 ? 0 : -ENOTSUP;
#endif
	(void)ppm;
	return -ENOTSUP;
}

int sdr_tx_timeline(void *inst, sdr_timeline_t *tl)
{
	sdr_t *sdr = (sdr_t *)inst;
	sdr_tl_line_t l;
	double ratio;

	if (!sdr || sdr->channels || sdr->band_client || sdr->use_engine)
		return -ENOTSUP;
	/* one device clock: the TX sample on the air with RX sample n0 of the RX line */
	if (((tx_driver == 1 && rx_driver == 1) || (tx_driver == 2 && rx_driver == 2 && sdr_one_device())) && tx_dev0_valid && rx_dev0_valid) {
		double c;

		if (sdr_tl_get(&tl_rx, &l) < 0)
			return -EAGAIN;
		/* tx_dev0 + c / tx_rate = rx_dev0 + n0 / rx_rate */
		c = (rx_dev0 + l.n0 / sdr->rx_rate - tx_dev0) * sdr->tx_rate;
		ratio = (double)sdr->samplerate / sdr->tx_rate;
		tl->pos = (c - band_tx_delay(sdr)) * ratio;
		tl->raw = l.raw0;
		tl->rate = l.rate * sdr->tx_rate / sdr->rx_rate * ratio;
		tl->points = l.points;
		tl->resets = l.resets;
		tl->same_clock = 1;
		tl->delay_unknown = 0;
		tl->lead = 0.0;
		return 0;
	}
	if (sdr_tx_queued() < 0 && !tl_tx_sent) {
		if (tx_driver == 3 || tx_driver == 8)
			return -EAGAIN;
		/* a blocking send() paces it: its line comes with the first sends */
		return sdr->threads && sdr_tx_device_paced() ? -EAGAIN : -ENOTSUP;
	}
	if (sdr_tl_get(&tl_tx, &l) < 0)
		return -EAGAIN;
	/* SDR output m is the input at time m - delay (SDR samples): DSP sample (m - delay) * ratio */
	ratio = (double)sdr->samplerate / sdr->tx_rate;
	tl->pos = (l.n0 - band_tx_delay(sdr)) * ratio;
	tl->raw = l.raw0;
	tl->rate = l.rate * ratio;
	tl->points = l.points;
	tl->resets = l.resets;
	tl->same_clock = sdr_one_device();
	tl->delay_unknown = tl_tx_sent;
	tl->lead = tl_tx_sent ? tl_tx_lead : 0.0;
	return 0;
}
