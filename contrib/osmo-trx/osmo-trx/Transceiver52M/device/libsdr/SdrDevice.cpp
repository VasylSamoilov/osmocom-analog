/*
 * osmo-trx device on osmocom-analog's libsdr, see SdrDevice.h
 *
 * SPDX-License-Identifier: AGPL-3.0+
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Affero General Public License for more details.
 */

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstring>
#include <sstream>
#include <unistd.h>
#include <pthread.h>
#include <sched.h>

#include "Logger.h"
#include "SdrDevice.h"

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

extern "C" {
#include "libsample/sample.h"
#include "libsdr/sdr.h"
#include "libsdr/sdr_config.h"
#include "liboptions/options.h"

/* what libsdr asks of its program (osmocom-analog's programs have them in libmobile) */
typedef struct sender sender_t;
sender_t *get_sender_by_empfangsfrequenz(double freq);
sender_t *get_sender_by_empfangsfrequenz(double freq) { return NULL; }
void osmo_cc_set_log_cat(int cc_log_cat);
void osmo_cc_set_log_cat(int cc_log_cat) {}
int use_sdr = 0;	/* set by libsdr's options when a device is given */
}

/* the DSP rate: the GSM symbol rate (1625000 / 6) times tx-sps = rx-sps (1 or 4);
 * libsdr has one DSP rate for both directions. rpitx: 1, its pin changes the
 * frequency once per DMA sample (at most ~300 kS/s), more would only be thrown away. */
#define GSM_SYMBOL_RATE	(1625000.0 / 6.0)
#define RX_RING		(1 << 21)	/* samples: ~1.9 s */
#define TX_RING		(1 << 20)	/* samples: ~0.97 s */
#define BUFFER_MS	30.0		/* the TX lead (libsdr keeps this much queued), RX read size */
/* The clocks. A phone takes its timebase from the carrier it locks to and
 * re-tracks the downlink bursts only slowly (measured: half-symbol steps every
 * ~1.9 s, ~0.7 ppm at most); a symbol clock off the carrier by more walks its
 * receive window and its uplink away. Measured with the cell at a 2 ppm
 * mismatch (B210 recording, BTS uplink measurements): the uplink arrival
 * walked -0.6 symbol/s, the phone lost the downlink after ~14 s (RXQUAL 7),
 * the uplink left the detection window at -7 symbols, radio link timeout. So:
 * - The symbol rate on the air is exact: the Transceiver counts a GSM clock
 *   (GSM_SYMBOL_RATE * sps) while the devices run at the integer dsp_rate
 *   (270833 vs 270833.333: 1.23 ppm by itself). The TX takes tx_base osmo-trx
 *   samples per device sample, a constant: the TX device and the carrier share
 *   one oscillator (rpitx: the Pi's), so this alone makes them agree.
 * - The RX adapts: its device's clock (an RTL-SDR's crystal) is resampled onto
 *   the GSM clock by the ratio the frequency trim measures (the phones' carrier
 *   is our TX's; how far off the RX hears it is how far off its clock is).
 * - The TX position (where our bursts sit against the RX stream) is set at
 *   startup and only corrected for a long-term drift: the lines it is measured
 *   against refit by +-5 samples, and the TX must not follow that on the air. */
#define SERVO_GAIN	0.05		/* of the TX position error taken out per block (lines not full yet) */
#define TX_RATE_SLEW	0.01		/* ppm/s: the TX device's rate error followed after the first reading */
#define SERVO_MAX	5e-8		/* the most the TX step leaves tx_base (0.05 ppm) while the lines fill */
#define RX_SERVO_MAX	1.0		/* ppm the RX ring's clock ratio may be moved from the measured one:
					 * the crystals drift as they warm (0.45 ppm in 8 min measured) */
#define SERVO_RESYNC	2000.0		/* samples off: jump there */
#define TL_FULL_POINTS	150		/* a timeline's points when full (libsdr's SDR_TL_POINTS) */
#define SERVO_SLOW_S	60.0		/* s: the RX servo's time constant (its proportional part) */
/* s: its integral part. A proportional servo alone holds a lasting clock
 * mismatch only by a standing error: 81 samples per ppm at 300 s, and the
 * phones' bursts leave osmo-bts's window (toa below -2) at about 14 samples
 * (0.3 to 0.45 ppm walked in in every live run). With the integral the error
 * returns to 0; 2 x SERVO_SLOW_S: damped (0.7). The RX may move fast: the TX
 * on the air does not */
#define SERVO_INT_S	120.0
/* debug (A/B): LIBSDR_RX_SERVO=off|p (the old proportional servo), else PI */
static int rx_servo_mode(void)
{
	static int m = -1;

	if (m < 0) {
		const char *e = getenv("LIBSDR_RX_SERVO");

		m = !e ? 2 : !strcmp(e, "off") ? 0 : !strcmp(e, "p") ? 1 : 2;
	}
	return m;
}
#define REPORT_S	10.0
/* s: the window of the RX wait's maximum (two kept: a lower one taken
 * after one to two windows) */
#define RX_WAIT_WINDOW	30.0

/* our own options in dev-args, beside libsdr's */
#define OPT_TRX_TIMING_ADJ	0x7101
#define OPT_TRX_LATENCY		0x7102
#define OPT_TRX_RSSI_OFFSET	0x7103
#define OPT_TRX_LOOPBACK	0x7104
#define OPT_TRX_RX_FREQ		0x7105
#define OPT_TRX_BUFFER		0x7106
#define OPT_TRX_AFC		0x7107
#define OPT_TRX_STARTUP		0x7108
#define OPT_TRX_NO_RESAMPLE	0x7109	/* debug: the RX samples 1:1, no GSM clock */

/* the startup measurement */
#define SU_SETTLE	0.5		/* s after a retune */
#define SU_FULL_WAIT	120.0		/* s at most for the timelines to fill before measuring */
#define SU_GROUP	8		/* readings (0.25 s apart) a median: 2 s */
#define SU_STEADY	5		/* successive medians within a symbol: steady (10 s) */
#define SU_TRIES	480		/* readings at most (0.25 s apart): 2 min to become steady */
#define SU_OK_SYMBOLS	2.0		/* the check: our TX this close to its stamps */
/* the lag of our TX (loop back, symbols) that puts a phone's bursts where
 * osmo-trx looks for them: at 4 sps 0 (an access burst then arrives +3
 * symbols in its slot), at 1 sps osmo-trx's own timing differs (no
 * downsampler; cf. the B2XX_TIMING_1SPS / _4_4SPS offsets of its UHD
 * device): +11 puts it at +3 too (measured: TOA = lag - 8 symbols) */
#define SU_LAG_1SPS	11.0
#define SU_LAG_4SPS	0.0
#define SU_ROUNDS	3		/* checks at most (each one moves the timing by what it found) */
#define SU_MIN_RHO	0.5		/* correlation of a good reading */
#define SU_SERVO	0.5		/* s: the new timing on the air (a step) */
#define SU_SLOPE_MAX	0.02		/* samples/s of lag drift (0.07 ppm) the startup takes out of the RX clock ratio */
#define SU_SLOPE_GAIN	0.6		/* of the slope per step (the full slope overshot: -1.16, +0.82, -0.56 .. ppm) */

/* AFC: the bursts' frequency offsets move the RX trim */
#define AFC_MIN_CI	6.0		/* dB: bursts below are not used */
#define AFC_MAX_EST	8000.0		/* Hz: an estimate beyond is not a burst of ours */
#define AFC_BATCH	32		/* bursts: their median is one step */
#define AFC_GAIN	0.5		/* of the median per step */
#define AFC_HOLD	0.2		/* s after a step: bursts still received with the trim before */
#define AFC_LOG_STEP	50.0		/* Hz: the trim is logged when it moved this much */

/* loopback: RX samples against the TX samples of the same timestamps */
#define LB_N_SYMBOLS	4096		/* symbols correlated (~15 ms, 3 TDMA frames: an idle C0 has more than dummy bursts in there) */
#define LB_FRAMES	51		/* TDMA frames correlated to tell the slot and the frame: a multiframe
					 * (an idle C0 differs from frame to frame only in TS0: FCCH, SCH, BCCH) */
#define LB_FINE_SYMBOLS	625		/* +- symbols the peak is searched (more than a slot) */
#define LB_CAND		8		/* the short window's best peaks the long one decides among */
#define LB_UNIQUE	0.01		/* unique: the next best slot this much (of the best) below it (an idle
					 * C0 over a multiframe: the frames next to it 2-3 % below) */
#define LB_LAG_S	0.025		/* s searched either way: a TX device's buffer (no time stamps; a B210: 12 ms)
					 * can be some ms, more than a slot (577 us) */
#define LB_INTERVAL	1.0		/* s */

static SdrDevice *the_device;
static double opt_timing_adj, opt_rssi_offset;
static int opt_latency = -1;
static bool opt_loopback;
static double opt_rx_freq;
static double opt_buffer_ms;
static double opt_afc;
static bool opt_startup;
static bool opt_no_resample;

static int handle_option(int short_option, int argi, char **argv)
{
	switch (short_option) {
	case OPT_TRX_TIMING_ADJ:
		opt_timing_adj = atof(argv[argi]);
		return 1;
	case OPT_TRX_LATENCY:
		opt_latency = atoi(argv[argi]);
		return 1;
	case OPT_TRX_RSSI_OFFSET:
		opt_rssi_offset = atof(argv[argi]);
		return 1;
	case OPT_TRX_LOOPBACK:
		opt_loopback = true;
		return 1;
	case OPT_TRX_RX_FREQ:
		opt_rx_freq = atof(argv[argi]);
		return 1;
	case OPT_TRX_BUFFER:
		opt_buffer_ms = atof(argv[argi]);
		return 1;
	case OPT_TRX_AFC:
		opt_afc = atof(argv[argi]);
		return 1;
	case OPT_TRX_STARTUP:
		opt_startup = true;
		return 1;
	case OPT_TRX_NO_RESAMPLE:
		opt_no_resample = true;
		return 1;
	default:
		return sdr_config_handle_options(short_option, argi, argv);
	}
}

SdrDevice::SdrDevice(InterfaceType iface, const struct trx_cfg *cfg)
	: RadioDevice(iface, cfg), dsp_rate((int)(GSM_SYMBOL_RATE * cfg->tx_sps))
{
	buffer_size = (int)(dsp_rate * BUFFER_MS / 1000.0);
	/* the GSM clock against the devices' integer rate */
	tx_base = GSM_SYMBOL_RATE * cfg->tx_sps / dsp_rate;
	tx_step = tx_base;
	rx_step = dsp_rate / (GSM_SYMBOL_RATE * cfg->tx_sps);
	rx_ring.resize(2 * RX_RING);
	tx_ring.resize(2 * TX_RING);
}

SdrDevice::~SdrDevice()
{
	stop();
	the_device = nullptr;
}

int SdrDevice::open()
{
	std::vector<std::string> words;
	std::vector<char *> argv;
	std::istringstream in(charp2str(cfg->dev_args));
	std::string w;
	int rc;

	if (the_device) {
		LOGC(DDEV, ERROR) << "libsdr: one device per process";
		return -1;
	}
	the_device = this;

	sdr_config_init();
	sdr_config_add_options();
	option_add(OPT_TRX_TIMING_ADJ, "trx-timing-adj", 1);
	option_add(OPT_TRX_LATENCY, "trx-latency", 1);
	option_add(OPT_TRX_RSSI_OFFSET, "trx-rssi-offset", 1);
	option_add(OPT_TRX_LOOPBACK, "trx-loopback-measure", 0);
	option_add(OPT_TRX_RX_FREQ, "trx-rx-freq", 1);
	option_add(OPT_TRX_BUFFER, "trx-buffer-ms", 1);
	option_add(OPT_TRX_AFC, "trx-afc", 1);
	option_add(OPT_TRX_STARTUP, "trx-startup-measure", 0);
	option_add(OPT_TRX_NO_RESAMPLE, "trx-no-rx-resample", 0);

	/* dev-args: libsdr's command line options */
	words.push_back("osmo-trx-sdr");
	while (in >> w)
		words.push_back(w);
	for (auto &s : words)
		argv.push_back(&s[0]);
	argv.push_back(nullptr);
	LOGC(DDEV, NOTICE) << "libsdr options: " << charp2str(cfg->dev_args);
	rc = options_command_line((int)words.size(), argv.data(), handle_option);
	if (rc <= 0) {
		LOGC(DDEV, FATAL) << "libsdr: bad dev-args (see the libsdr options: osmocom-analog's --help)";
		return -1;
	}
	if (rc < (int)words.size()) {
		LOGC(DDEV, FATAL) << "libsdr: dev-args has '" << words[rc] << "', not an option";
		return -1;
	}
	timing_adj = opt_timing_adj;
	rssi_offset = opt_rssi_offset;
	if (opt_latency > 0)
		latency_frames = opt_latency;
	loopback = opt_loopback;
	rx_freq_force = opt_rx_freq;
	if (opt_buffer_ms > 0.0)
		buffer_size = (int)(dsp_rate * opt_buffer_ms / 1000.0);
	afc_range = std::max(0.0, opt_afc);
	startup = opt_startup;

	/* libsdr ends the program on a setting it cannot use */
	rc = sdr_configure(dsp_rate);
	if (rc <= 0) {
		LOGC(DDEV, FATAL) << "libsdr: no SDR selected in dev-args (--sdr-uhd, --sdr-soapy, --sdr-tx-rpitx, --sdr-rx-rtl, --sdr-rx-file ...)";
		return -1;
	}
	if (sdr_config->tx_only || sdr_config->rx_only) {
		LOGC(DDEV, FATAL) << "libsdr: a transceiver needs RX and TX (no --sdr-tx-only / --sdr-rx-only)";
		return -1;
	}
	rx_gain = sdr_config->rx_gain;
	/* the phones lock to our TX: a TX correction moves the uplink as well */
	if (sdr_config->tx_ppm_given && !sdr_config->rx_ppm_given && sdr_config->tx_ppm != 0.0 && !startup)
		LOGC(DDEV, NOTICE) << "libsdr: --sdr-tx-ppm " << sdr_config->tx_ppm
				   << " moves the phones' uplink by as much, but no --sdr-rx-ppm is given: give the RX"
				      " device's own correction plus that (--trx-loopback-measure measures it)";

	if (afc_range > 0.0)
		LOGC(DDEV, NOTICE) << "libsdr AFC: the RX follows the received bursts, at most +-" << afc_range << " Hz";
	LOGC(DDEV, NOTICE) << "libsdr: DSP rate " << dsp_rate << " S/s, SDR rate " << sdr_config->samplerate
			   << " S/s, TX timing adjust " << timing_adj << " samples, latency " << latency_frames
			   << " frames";
	return NORMAL;
}

/* The sample pump streams: two above the base real-time priority libsdr gave the
 * process (above the Transceiver's threads and the main loop), so when it reads or
 * writes does not depend on their load; equals under SCHED_FIFO do not preempt each
 * other. The correlation threads (a loopback reading takes ~0.1 s of CPU on a Pi 4)
 * are auxiliary: normal priority. */
static void thread_streaming()
{
	struct sched_param sp;
	int policy;

	if (pthread_getschedparam(pthread_self(), &policy, &sp) || (policy != SCHED_FIFO && policy != SCHED_RR))
		return;
	sp.sched_priority = std::min(sp.sched_priority + 2, sched_get_priority_max(policy));
	pthread_setschedparam(pthread_self(), policy, &sp);
}

static void thread_auxiliary()
{
	struct sched_param sp = {};

	pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
}

bool SdrDevice::start()
{
	double tx_f = tx_freq, rx_f = rx_freq;
	int i, rc;

	if (running)
		return true;
	if (tx_f <= 0.0 || rx_f <= 0.0) {
		LOGC(DDEV, ERROR) << "libsdr: no TX / RX frequency before the start";
		return false;
	}

	sdr = sdr_open(0, NULL, &tx_f, &rx_f, NULL, 0, 0.0, dsp_rate, buffer_size, 1.0, 0.0, 0.0, 0.0);
	if (!sdr) {
		LOGC(DDEV, ERROR) << "libsdr: failed to open the SDR";
		return false;
	}
	rc = sdr_start(sdr);
	if (rc < 0) {
		LOGC(DDEV, ERROR) << "libsdr: failed to start the SDR: " << strerror(-rc);
		sdr_close(sdr);
		sdr = nullptr;
		return false;
	}

	rx_end = 0;
	rx_dev_total = 0;
	rx_in_pos = 0.0;
	rx_prev_have = false;
	tx_begin = tx_end = -1;
	tx_pos = 0;
	tx_locked = false;
	tx_step = tx_base;
	tx_rate_have = false;
	tx_target_bias = 0.0;
	tx_bias_pending = false;
	su_ratio_ppm = 0.0;
	su_have = false;
	rx_servo_ppm = 0.0;
	rx_servo_int = 0.0;
	tx_late = tx_late_reported = tx_resyncs = 0;
	report_time = 0.0;
	{
		std::lock_guard<std::mutex> l(afc_lock);
		afc_trim = afc_logged = 0.0;
		afc_est.clear();
		afc_turn = 0.0;
		afc_phase = 0.0;
	}
	tx_err_ref_pending = true;
	tx_err_have = false;
	tx_corr_hz = 0.0;
	/* the turn moves as slowly as our carrier follows NTP (rpitx: 0.002 ppm/s) */
	sdr_follow_init(&tx_turn, 0.0, TX_TURN_SLEW, 100.0);
	running = true;
	thread = std::thread(&SdrDevice::pump, this);

	/* the first samples: their position is the initial timestamp */
	for (i = 0; i < 500; i++) {
		{
			std::lock_guard<std::mutex> l(rx_lock);
			if (rx_end > 0)
				break;
		}
		usleep(10000);
	}
	{
		std::lock_guard<std::mutex> l(rx_lock);
		if (rx_end <= 0) {
			LOGC(DDEV, ERROR) << "libsdr: nothing received in 5 s";
			running = false;
		}
		ts_initial = rx_end;
	}
	if (!running) {
		thread.join();
		sdr_close(sdr);
		sdr = nullptr;
		return false;
	}
	LOGC(DDEV, NOTICE) << "libsdr: started, initial timestamp " << ts_initial;
	if (startup && !loopback_busy.exchange(true)) {
		startup_active = true;
		std::thread([this] {
			thread_auxiliary();
			startup_measure();
			startup_active = false;
			loopback_busy = false;
		}).detach();
	}
	return true;
}

bool SdrDevice::stop()
{
	if (!running && !sdr)
		return true;
	running = false;
	rx_cond.notify_all();
	if (thread.joinable())
		thread.join();
	/* a loop back measurement still reading the rings */
	while (loopback_busy)
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	if (sdr) {
		/* rpitx: plays out what is queued and switches the carrier off */
		sdr_close(sdr);
		sdr = nullptr;
	}
	return true;
}

/* the TX samples for the next num DSP samples sdr_write() takes */
void SdrDevice::produce_tx(float *iq, int num)
{
	sdr_timeline_t rxl, txl;
	int rrc, trc, i;
	double target = 0.0;
	bool have = false, slow = false;
	/* the RX device position when our next sample is at the antenna, as the
	 * GSM clock the rings count in (the resampler's line: the pump keeps
	 * rx_in_pos and rx_end together, this runs on the pump) */
	auto rx_gsm = [this](double dev_pos) { return (double)rx_end + (dev_pos - rx_in_pos) / rx_step; };

	rrc = sdr_rx_timeline(sdr, &rxl);
	trc = sdr_tx_timeline(sdr, &txl);
	if (trc == 0)
		tx_lead = txl.lead;
	tx_timeline_rc = trc;
	if (rrc == 0 && trc == 0) {
		/* when our next sample is at the antenna, and the RX position then */
		double air = txl.raw + ((double)tx_pos - txl.pos) / txl.rate;

		target = rx_gsm(rxl.pos + (air - rxl.raw) * rxl.rate) + timing_adj - tx_target_bias;
		/* slowly once both lines are full (before, their first points
		 * still move them: followed at once). The rate is tx_base, the
		 * two lines' ratio is not used: an RX line fitted to when USB
		 * delivered is noisy by 0.3 ppm a window (measured, sd of 118
		 * reports; range -1.65..+0.38 ppm), and our TX followed it on
		 * the air */
		slow = txl.points >= TL_FULL_POINTS && rxl.points >= TL_FULL_POINTS;
		have = true;
		if (txl.delay_unknown && !tx_delay_warned) {
			tx_delay_warned = true;
			if (!startup)
				LOGC(DDEV, NOTICE) << "libsdr: the TX device's buffer adds a delay not known before (TX "
						      "paced by its send(), no time stamps): --trx-startup-measure measures it";
		}
	} else if (rrc == 0 && trc == -ENOTSUP) {
		/* the TX device cannot say when: one device for both (one
		 * clock), the TX lead is libsdr's buffer; placed once */
		double air = sdr_raw_time() + (double)buffer_size / dsp_rate;

		target = rx_gsm(rxl.pos + (air - rxl.raw) * rxl.rate) + timing_adj - tx_target_bias;
		have = true;
	}

	if (!have) {
		memset(iq, 0, sizeof(float) * 2 * num);
		tx_locked = false;
		return;
	}
	/* the TX device's samples off their rate against its carrier (rpitx's
	 * pacing divider): the symbol clock is the carrier's only if tx_base
	 * takes it out. The first reading at once, later ones slowly */
	{
		double e;

		if (sdr_tx_rate_error(sdr, &e) == 0) {
			if (!tx_rate_have) {
				tx_rate_have = true;
				tx_rate_ppm = e;
				LOGC(DDEV, NOTICE) << "libsdr: the TX device's samples are " << e
						   << " ppm off its rate against its carrier: the symbol clock takes it out";
			} else {
				double lim = TX_RATE_SLEW * num / dsp_rate;

				tx_rate_ppm += std::max(-lim, std::min(lim, e - tx_rate_ppm));
			}
			double nb = GSM_SYMBOL_RATE * tx_sps / (dsp_rate * (1.0 + tx_rate_ppm * 1e-6));

			tx_step += nb - tx_base;
			tx_base = nb;
		}
	}
	/* a line that started again (samples lost unseen, an underflow), or
	 * TX on a line now that was placed without one: the slow servo would
	 * take long, so at once */
	unsigned long line_resets = (rrc == 0 ? rxl.resets : 0) + (trc == 0 ? txl.resets : 0);
	bool new_line = trc == 0 && (line_resets != tx_line_resets || tx_trc_prev != 0);

	tx_line_resets = line_resets;
	tx_trc_prev = trc;
	if (!tx_locked || std::fabs(target - tx_p) > SERVO_RESYNC || (slow && new_line)) {
		if (tx_locked)
			tx_resyncs++;
		tx_p = target;
		tx_step = tx_base;
		tx_locked = true;
		rx_servo_int = 0.0;
		tx_adj_applied = timing_adj;
	} else if (timing_adj != tx_adj_applied) {
		/* a new timing (the startup measurement): one step, not slewed */
		tx_p += timing_adj - tx_adj_applied;
		tx_adj_applied = timing_adj;
	} else if (tx_bias_pending.exchange(false)) {
		/* the startup measurement put our TX where the RX hears it on its
		 * stamps; the lines (a model of the host's clock, the USB delivery)
		 * say otherwise by some samples. The measurement is the truth: the
		 * servo holds this position and follows only what moves from here */
		tx_target_bias += target - tx_p;
		LOGC(DDEV, NOTICE) << "libsdr: the TX position measured, the lines' model is " << target - tx_p
				   << " samples off it: held at the measurement";
	} else if (trc == 0 && slow) {
		/* the TX keeps its rate (the carrier's clock); a position error
		 * that lasts is the RX ring's clock against ours (the resampler's
		 * ratio off, the crystals warming): the RX adapts, slowly */
		double e = target - tx_p, corr;
		int mode = rx_servo_mode();

		/* the integral only once the startup is done (its steps are no drift) */
		if (mode == 2 && !startup_active) {
			rx_servo_int += e * num / dsp_rate / (SERVO_INT_S * SERVO_SLOW_S * dsp_rate) * 1e6;
			rx_servo_int = std::max(-RX_SERVO_MAX, std::min(RX_SERVO_MAX, rx_servo_int));
		}
		corr = mode == 0 ? 0.0 : e / (SERVO_SLOW_S * dsp_rate) * 1e6 + (mode == 2 ? rx_servo_int : 0.0);
		if (corr > RX_SERVO_MAX)
			corr = RX_SERVO_MAX;
		if (corr < -RX_SERVO_MAX)
			corr = -RX_SERVO_MAX;
		rx_servo_ppm = -corr;
		tx_step = tx_base;	/* whatever the fill left */
	} else if (trc == 0) {
		/* the lines not full yet: the TX follows them (they still move) */
		double corr = SERVO_GAIN * (target - tx_p) / num;

		if (corr > SERVO_MAX)
			corr = SERVO_MAX;
		if (corr < -SERVO_MAX)
			corr = -SERVO_MAX;
		tx_step = tx_base + corr;
	}
	tx_err = target - tx_p;
	if (std::fabs(tx_err) > tx_err_max)
		tx_err_max = std::fabs(tx_err);

	std::lock_guard<std::mutex> l(tx_lock);
	for (i = 0; i < num; i++) {
		long long k = (long long)std::floor(tx_p);
		double f = tx_p - (double)k;

		if (tx_end >= 0 && k >= tx_begin && k >= tx_end - TX_RING && k + 1 < tx_end) {
			const float *a = &tx_ring[2 * (k % TX_RING)], *b = &tx_ring[2 * ((k + 1) % TX_RING)];

			if (tx_sps == 1) {
				/* 1 sps: the phase turns up to 90 degrees from sample to
				 * sample (GMSK), a straight line between the IQ points
				 * would bend it: magnitude and phase in between */
				double pa = std::atan2(a[1], a[0]), pb = std::atan2(b[1], b[0]);
				double dp = std::remainder(pb - pa, 2.0 * M_PI);
				double ma = std::hypot(a[0], a[1]), mb = std::hypot(b[0], b[1]);
				double m = ma + f * (mb - ma), p = pa + f * dp;

				iq[2 * i] = (float)(m * std::cos(p));
				iq[2 * i + 1] = (float)(m * std::sin(p));
			} else {
				iq[2 * i] = (float)(a[0] + f * (b[0] - a[0]));
				iq[2 * i + 1] = (float)(a[1] + f * (b[1] - a[1]));
			}
		} else {
			iq[2 * i] = iq[2 * i + 1] = 0.0f;
			/* not written yet: osmo-trx is late */
			if (tx_end >= 0 && k + 1 >= tx_end)
				tx_late++;
		}
		tx_p += tx_step;
	}
}

/* a received burst's frequency offset (osmo-trx, from the training sequence) */
void SdrDevice::rxFreqOffset(double hz, double ci, size_t chan)
{
	double now, med, f, ppm;

	if (afc_range <= 0.0 || startup_active || ci < AFC_MIN_CI || std::fabs(hz) > AFC_MAX_EST)
		return;
	now = sdr_raw_time();
	std::lock_guard<std::mutex> l(afc_lock);
	afc_bursts++;
	if (now < afc_hold_until)
		return;
	afc_est.push_back((float)hz);
	if (afc_est.size() < AFC_BATCH)
		return;
	std::nth_element(afc_est.begin(), afc_est.begin() + AFC_BATCH / 2, afc_est.end());
	med = afc_est[AFC_BATCH / 2];
	afc_est.clear();
	afc_trim = std::max(-afc_range, std::min(afc_range, afc_trim + AFC_GAIN * med));
	afc_turn = afc_trim;
	afc_hold_until = now + AFC_HOLD;
	afc_steps++;
	if (afc_steps > 1 && std::fabs(afc_trim - afc_logged) < AFC_LOG_STEP)
		return;
	afc_logged = afc_trim;
	f = rx_freq > 0.0 ? rx_freq : 1.0;
	ppm = sdr_config->rx_ppm + afc_trim / f * 1e6;
	LOGC(DDEV, NOTICE) << "libsdr AFC: the bursts are " << med << " Hz off, RX trim now " << afc_trim
			   << " Hz (as --sdr-rx-ppm " << ppm << ")"
			   << (std::fabs(afc_trim) >= afc_range ? ": at the --trx-afc limit" : "");
}

void SdrDevice::report(double now)
{
	sdr_timeline_t rxl, txl;
	std::ostringstream os;

	os << "libsdr:";
	if (sdr_rx_timeline(sdr, &rxl) == 0)
		os << " RX clock " << (rxl.rate / dsp_rate - 1.0) * 1e6 << " ppm (" << rxl.points << " points, "
		   << rxl.resets << " restarts)";
	else
		os << " RX clock not known yet";
	if (tx_timeline_rc == 0 && sdr_tx_timeline(sdr, &txl) == 0)
		os << ", TX clock " << (txl.rate / dsp_rate - 1.0) * 1e6 << " ppm (" << txl.points << " points, "
		   << txl.resets << " restarts" << (txl.delay_unknown ? ", from send()" : "")
		   << (txl.same_clock ? ", one oscillator" : "") << ")";
	else if (tx_timeline_rc == -ENOTSUP)
		os << ", TX on the RX clock (the device has no TX timeline)";
	else
		os << ", TX clock not known yet";
	os << ", TX rate " << (tx_base - 1.0) * 1e6 << " ppm (the GSM clock)" << (tx_step != tx_base ? " following the lines" : "")
	   << ", RX clock ratio " << rx_ratio << " ppm (" << (su_have ? "measured " : "the trim ") << su_ratio_ppm
	   << ", servo " << rx_servo_ppm << ", its integral " << rx_servo_int << ") on " << (1.0 / rx_step - 1.0) * 1e6 - rx_ratio
	   << ", error " << tx_err << " (max " << tx_err_max << ") samples, late " << tx_late - tx_late_reported << ", resyncs " << tx_resyncs << ", RX overruns "
	   << rx_overruns << ", RX behind the antenna up to " << rx_wait_max * 1e3 << " ms (min latency "
	   << minLatency().FN() << " frames)";
	rx_wait_max = 0.0;
	/* how far each line's sample number at this moment moved since the last
	 * report beyond the nominal rate: a steady figure is the clock's offset
	 * (-11 ppm: -30 a report); a jump is the line itself moving (what the
	 * servo follows) */
	if (sdr_rx_timeline(sdr, &rxl) == 0 && tx_timeline_rc == 0 && sdr_tx_timeline(sdr, &txl) == 0) {
		double nrx = rxl.pos + (now - rxl.raw) * rxl.rate, ntx = txl.pos + (now - txl.raw) * txl.rate;

		if (rep_prev_t > 0.0)
			os << ", lines RX " << (nrx - rep_prev_nrx) - dsp_rate * (now - rep_prev_t)
			   << " TX " << (ntx - rep_prev_ntx) - dsp_rate * (now - rep_prev_t) << " samples";
		rep_prev_t = now;
		rep_prev_nrx = nrx;
		rep_prev_ntx = ntx;
	}
	if (afc_range > 0.0) {
		std::lock_guard<std::mutex> l(afc_lock);

		os << ", AFC trim " << afc_trim << " Hz (" << afc_bursts << " bursts, " << afc_steps << " steps)";
	}
	if (tx_err_have)
		os << ", our TX's estimated error " << tx_err_now << " ppm, the RX turned with it by " << tx_corr_hz
		   << " Hz since the reference " << tx_err_ref << " ppm";
	if (tx_late != tx_late_reported || tx_resyncs)
		LOGC(DDEV, NOTICE) << os.str();
	else
		LOGC(DDEV, INFO) << os.str();
	tx_late_reported = tx_late;
	tx_err_max = 0.0;
	report_time = now;
}

/*
 * Loopback measurement (--trx-loopback-measure; the RX tuned to the TX
 * frequency, e.g. ul-freq-override, through a cable): what is received at
 * timestamp T against what osmo-trx sent stamped T. Correlated on the
 * frequency (FM discriminator, the mean taken out), so the TX and RX clocks'
 * frequency errors do not matter. The lag is how much later than its stamp
 * our TX arrives on the RX timeline: TX and RX path together, which is the
 * time of arrival error a phone's uplink would have. --trx-timing-adj -lag
 * takes it out.
 */
SdrDevice::LoopbackResult SdrDevice::loopback_measure(bool log)
{
	LoopbackResult res;
	const int LB_N = LB_N_SYMBOLS * tx_sps;		/* the short window (the peak) */
	const int LB_N2 = LB_FRAMES * 1250 * tx_sps;	/* the long one (which slot) */
	const int LB_LAG = (int)(LB_LAG_S * dsp_rate);
	const int LB_FINE = LB_FINE_SYMBOLS * tx_sps;
	const double slot = 156.25 * tx_sps;
	/* RX: the long window t2 .. t2 + LB_N2, the short one its last LB_N (from off);
	 * TX: what may be on air in either, LB_LAG either way (index 0: t2 - LB_LAG) */
	std::vector<float> drx(LB_N2), dtx(LB_N2 + 2 * LB_LAG);
	std::vector<std::complex<float>> crx(LB_N), ctx(LB_N2 + 2 * LB_LAG);
	long long t2;
	int i, l, best = 0;
	double c, best_c = -1.0, c_m = 0.0, c_p = 0.0, e_rx = 0.0, e_tx = 0.0, m;
	const int off = LB_N2 - LB_N;	/* the short window in the long one */

	/* the samples copied under the locks (plain copies: the pump, which
	 * stores RX and makes TX under them, must not wait for the math; it
	 * did, ~20 ms a reading, and the RX ran 15 ms behind the antenna) */
	std::vector<std::complex<float>> rraw(LB_N2 + 1), traw(LB_N2 + 2 * LB_LAG + 1);
	{
		std::lock_guard<std::mutex> lr(rx_lock);
		/* RX that is in the ring, its TX all written long ago */
		t2 = rx_end - LB_N2 - 1;
		if (t2 - 1 < (long long)ts_initial)
			return res;
		for (i = 0; i <= LB_N2; i++) {
			long long a = (t2 + i - 1) % RX_RING;

			rraw[i] = std::complex<float>(rx_ring[2 * a], rx_ring[2 * a + 1]);
		}
	}
	{
		std::lock_guard<std::mutex> lt(tx_lock);
		if (tx_begin < 0 || t2 - LB_LAG - 1 < tx_begin || t2 + LB_N2 + LB_LAG > tx_end || t2 + LB_N2 + LB_LAG - tx_end < -TX_RING)
			return res;
		for (i = 0; i <= LB_N2 + 2 * LB_LAG; i++) {
			long long a = (t2 - LB_LAG + i - 1) % TX_RING;

			traw[i] = std::complex<float>(tx_ring[2 * a], tx_ring[2 * a + 1]);
		}
	}
	for (i = 0; i < LB_N2; i++) {
		const std::complex<float> &x = rraw[i], &y = rraw[i + 1];

		drx[i] = std::atan2(y.imag() * x.real() - y.real() * x.imag(), y.real() * x.real() + y.imag() * x.imag());
		if (i >= off)
			crx[i - off] = y;
	}
	for (i = 0; i < LB_N2 + 2 * LB_LAG; i++) {
		const std::complex<float> &x = traw[i], &y = traw[i + 1];

		dtx[i] = std::atan2(y.imag() * x.real() - y.real() * x.imag(), y.real() * x.real() + y.imag() * x.imag());
		ctx[i] = y;
	}
	m = 0.0;
	for (i = 0; i < LB_N2; i++)
		m += drx[i];
	m /= LB_N2;
	for (i = 0; i < LB_N2; i++)
		drx[i] -= m;
	for (i = off; i < LB_N2; i++)
		e_rx += drx[i] * drx[i];
	m = 0.0;
	for (i = 0; i < LB_N2 + 2 * LB_LAG; i++)
		m += dtx[i];
	m /= LB_N2 + 2 * LB_LAG;
	for (i = 0; i < LB_N2 + 2 * LB_LAG; i++)
		dtx[i] -= m;
	/* the TX of RX sample t2 + i at lag l: dtx[LB_LAG + i - l]; energies by prefix sums,
	 * each lag against its own TX stretch (a busy one must not win for that) */
	std::vector<double> etx(LB_N2 + 2 * LB_LAG + 1, 0.0);
	for (i = 0; i < LB_N2 + 2 * LB_LAG; i++)
		etx[i + 1] = etx[i] + dtx[i] * dtx[i];
	auto e_at = [&](int from, int n, int l) { return etx[LB_LAG + from - l + n] - etx[LB_LAG + from - l]; };
	e_tx = e_at(off, LB_N, 0);
	if (e_rx <= 0.0 || e_tx <= 0.0)
		return res;
	/* 1. the peak, within a slot or so: RX at t2 + i is the TX of t2 + i - lag
	 * (lag > 0: the TX arrives late). An idle C0 is the same dummy burst
	 * slot after slot, so this is the true lag or one some slots away */
	std::vector<double> cc(2 * LB_FINE + 1);
	for (l = -LB_FINE; l <= LB_FINE; l++) {
		double el = e_at(off, LB_N, l);

		c = 0.0;
		for (i = 0; i < LB_N; i++)
			c += drx[off + i] * dtx[LB_LAG + off + i - l];
		c = el > 0.0 ? c * std::sqrt(e_tx / el) : 0.0;
		cc[l + LB_FINE] = c;
		if (c > best_c) {
			best_c = c;
			best = l;
		}
	}
	/* 1b. the short window alone picks a wrong peak about every other
	 * reading (an idle C0 repeats itself: side peaks within a few per cent
	 * of the true one, which noise and a clipping RX reorder; recorded on
	 * the rpitx/RTL cell: 25..50 % right). Its LB_CAND best local peaks are
	 * candidates; the long window (LB_FRAMES frames) decides among them */
	double e_rx2 = 0.0;
	for (i = 0; i < LB_N2; i++)
		e_rx2 += drx[i] * drx[i];
	auto c_long = [&](int lk) {
		double el = e_at(0, LB_N2, lk), s = 0.0;

		if (lk <= -LB_LAG || lk >= LB_LAG || el <= 0.0)
			return -1.0;
		for (int j = 0; j < LB_N2; j++)
			s += drx[j] * dtx[LB_LAG + j - lk];
		return s / std::sqrt(e_rx2 * el);
	};
	{
		std::vector<std::pair<double, int>> peaks;

		for (l = -LB_FINE + 1; l < LB_FINE; l++) {
			double v = cc[l + LB_FINE];

			if (v > 0.0 && v >= cc[l - 1 + LB_FINE] && v > cc[l + 1 + LB_FINE])
				peaks.push_back({ v, l });
		}
		std::sort(peaks.begin(), peaks.end(), [](const std::pair<double, int> &a, const std::pair<double, int> &b) {
			return a.first > b.first;
		});
		if (peaks.size() > LB_CAND)
			peaks.resize(LB_CAND);
		double cl_best = -2.0;
		for (auto &p : peaks) {
			double cl = c_long(p.second);

			if (cl > cl_best) {
				cl_best = cl;
				best = p.second;
				best_c = p.first;
			}
		}
	}
	/* the peak between samples (a parabola through it and its neighbours) */
	double frac = 0.0;
	if (best > -LB_FINE && best < LB_FINE) {
		c_m = cc[best - 1 + LB_FINE];
		c_p = cc[best + 1 + LB_FINE];
		double den = c_m - 2.0 * best_c + c_p;
		if (den < 0.0)
			frac = 0.5 * (c_m - c_p) / den;
	}
	double rho = best_c / std::sqrt(e_rx * e_tx);
	/* 2. which slot: the peak and its copies a whole number of slots away,
	 * over LB_FRAMES frames (an FCCH in them, and TS0 other in every frame:
	 * only the true one fits all of it) */
	double c2_best = -1.0, c2_second = -1.0;
	int lag_best = best, k_lo = (int)std::ceil((-LB_LAG + 1 - best) / slot), k_hi = (int)std::floor((LB_LAG - 1 - best) / slot);
	for (int k = k_lo; k <= k_hi; k++) {
		/* slots are 157 and 156 symbols (156.25 on average): a copy is
		 * within a sample of k slots away, the best of the three */
		int lk0 = (int)std::lround(best + k * slot), lk_best = lk0;
		double c_k = -1.0;

		for (int lk = lk0 - 1; lk <= lk0 + 1; lk++) {
			double el;

			if (lk <= -LB_LAG || lk >= LB_LAG)
				continue;
			el = e_at(0, LB_N2, lk);
			if (el <= 0.0)
				continue;
			c = 0.0;
			for (i = 0; i < LB_N2; i++)
				c += drx[i] * dtx[LB_LAG + i - lk];
			c /= std::sqrt(e_rx2 * el);
			if (c > c_k) {
				c_k = c;
				lk_best = lk;
			}
		}
		if (c_k < 0.0)
			continue;
		c = c_k;
		if (c > c2_best) {
			c2_second = c2_best;
			c2_best = c;
			lag_best = lk_best;
		} else if (c > c2_second)
			c2_second = c;
	}
	double lag = lag_best + frac;
	best = lag_best;
	/* unique: the next slot's copy clearly below (the readings that agree
	 * are taken anyway: the startup measurement) */
	bool unique = c2_best > 0.0 && c2_second < c2_best * (1.0 - LB_UNIQUE);
	res.lag = lag;
	res.rho = rho;
	res.unique = unique;
	res.valid = rho >= 0.3;
	if (log)
		LOGC(DDEV, NOTICE) << "libsdr loopback: TX arrives " << lag << " samples (" << lag / dsp_rate * 1e6
			   << " us, " << lag / tx_sps << " symbols) after its timestamp, correlation " << rho
			   << " (over " << LB_FRAMES << " frames " << c2_best << ", the next slot's " << c2_second << ")"
			   << (rho < 0.3 ? " (weak: is the RX on the TX frequency?)" : "")
			   << (rho >= 0.3 && !unique ? " (ambiguous: another slot fits nearly as well)" : "");
	/* the frequency: what the RX hears against what we sent (the mean
	 * phase step). Phones follow our TX, so their uplink is off from the
	 * RX by as much (in ppm): a correction for the RX tuning */
	if (res.valid) {
		/* RX times the conjugate of the TX it carries (aligned by best):
		 * the data and the phase jumps between bursts cancel, what is left
		 * turns at the frequency offset. Its turn from block to block */
		const int nb = 256, bl = LB_N / nb;	/* +-dsp_rate / (2 bl) unambiguous: +-8.5 kHz */
		std::complex<double> p[nb], acc = 0.0;

		for (int k = 0; k < nb; k++) {
			p[k] = 0.0;
			for (i = k * bl; i < (k + 1) * bl; i++)
				p[k] += std::complex<double>(crx[i]) * std::conj(std::complex<double>(ctx[LB_LAG + off + i - best]));
		}
		for (int k = 1; k < nb; k++)
			acc += p[k] * std::conj(p[k - 1]);
		double df = std::arg(acc) / bl * dsp_rate / (2.0 * M_PI);
		double f = rx_freq > 0.0 ? rx_freq : tx_freq;
		double ppm = sdr_config->rx_ppm + df / f * 1e6;

		res.df = df;
		if (log)
			LOGC(DDEV, NOTICE) << "libsdr loopback: the RX hears our TX " << (df >= 0 ? "+" : "") << df
				   << " Hz off: --sdr-rx-ppm " << ppm << " would centre it (now "
				   << sdr_config->rx_ppm << ")";
	}
	return res;
}

void SdrDevice::startup_measure()
{
	std::vector<double> lags, dfs;
	double best_rho = 0.0, lag, df, lag2 = 0.0, df2 = 0.0, ul, trim;
	bool ok = false;
	int tries;

	auto sleep_s = [this](double s) {
		for (int i = 0; i < (int)(s * 100) && running; i++)
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
	};
	/* the lag of a steady state: our TX moves on the air for a while after
	 * a retune or a new timing (the timelines fitted to host times settle,
	 * the servo follows them), and readings of the move are no measurement
	 * (taken, a check corrected by a transient: 14 -> 27 -> 13 symbols).
	 * Readings 0.25 s apart, the good ones' median every SU_GROUP; steady:
	 * the last SU_STEADY medians within a symbol. Their median; false: not
	 * heard, or never steady */
	auto measure = [&](double *m_lag, double *m_df) {
		std::vector<LoopbackResult> group;
		std::vector<double> med_lag, med_df;

		lags.clear();
		dfs.clear();
		for (tries = 0; tries < SU_TRIES && running; tries++) {
			LoopbackResult r = loopback_measure(false);

			best_rho = std::max(best_rho, r.rho);
			if (r.valid && r.rho >= SU_MIN_RHO)
				group.push_back(r);
			if ((tries + 1) % SU_GROUP == 0) {
				/* a group with most of its readings good: its median
				 * (a wrong peak now and then is outvoted) */
				if ((int)group.size() * 2 > SU_GROUP) {
					std::vector<double> l, d;

					for (auto &g : group) {
						l.push_back(g.lag);
						d.push_back(g.df);
					}
					std::sort(l.begin(), l.end());
					std::sort(d.begin(), d.end());
					med_lag.push_back(l[l.size() / 2]);
					med_df.push_back(d[d.size() / 2]);
					/* the RX clock against ours, for the resampler now: first
					 * from the frequency (a proxy: the TX's pacing sits some
					 * 0.3 ppm off its PLL), then from the lag's own slope */
					if (!su_have) {
						su_ratio_ppm = med_df.back() / tx_freq * 1e6;
						su_have = true;
					}
				} else {
					med_lag.clear();
					med_df.clear();
				}
				group.clear();
				if ((int)med_lag.size() >= SU_STEADY) {
					/* the lag's slope over the last medians: the RX ring
					 * against our TX; taken out of the ratio, then steady anew */
					const int n = SU_STEADY;
					double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;

					for (int j = 0; j < n; j++) {
						double x = j * SU_GROUP * 0.25, y = med_lag[med_lag.size() - n + j];

						sx += x; sy += y; sxx += x * x; sxy += x * y;
					}
					double slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);	/* samples / s */

					if (std::fabs(slope) > SU_SLOPE_MAX) {
						su_ratio_ppm = su_ratio_ppm - SU_SLOPE_GAIN * slope / dsp_rate * 1e6;
						LOGC(DDEV, NOTICE) << "libsdr startup: our TX drifts " << slope << " samples/s in the RX ("
								   << slope / dsp_rate * 1e6 << " ppm): the RX clock ratio now " << su_ratio_ppm << " ppm";
						med_lag.clear();
						med_df.clear();
						sleep_s(0.25);
						continue;
					}
					auto first = med_lag.end() - SU_STEADY;
					auto mm = std::minmax_element(first, med_lag.end());

					if (*mm.second - *mm.first <= tx_sps) {
						lags.assign(first, med_lag.end());
						dfs.assign(med_df.end() - SU_STEADY, med_df.end());
						break;
					}
				}
			}
			sleep_s(0.25);
		}
		if ((int)lags.size() < SU_STEADY)
			return false;
		std::sort(lags.begin(), lags.end());
		std::sort(dfs.begin(), dfs.end());
		*m_lag = lags[lags.size() / 2];
		*m_df = dfs[dfs.size() / 2];
		return true;
	};

	/* the timelines full first: while they fill, the lower edge of a line
	 * fitted to host times still moves (by 20..45 samples at 4 sps after a
	 * measurement taken early, a send() line and an RTL-SDR's RX) */
	{
		double t0 = sdr_raw_time();
		sdr_timeline_t rxl, txl;
		bool full = false;

		while (running && sdr_raw_time() - t0 < SU_FULL_WAIT) {
			/* -ENOTSUP: no such line (nothing to wait for); -EAGAIN: not yet */
			int rrc = sdr_rx_timeline(sdr, &rxl);
			int trc = sdr_tx_timeline(sdr, &txl);
			bool rx_full = rrc == -ENOTSUP || (rrc == 0 && rxl.points >= TL_FULL_POINTS);
			bool tx_full = trc == -ENOTSUP || (trc == 0 && (!txl.delay_unknown || txl.points >= TL_FULL_POINTS));

			if ((full = rx_full && tx_full))
				break;
			sleep_s(0.5);
		}
		if (!running)
			return;
		LOGC(DDEV, NOTICE) << "libsdr startup: the timelines " << (full ? "full" : "not full yet") << " after "
				   << sdr_raw_time() - t0 << " s; measuring";
	}

	ul = rx_freq;
	LOGC(DDEV, NOTICE) << "libsdr startup: the RX listens to our TX on " << tx_freq << " Hz";
	if (sdr_set_rx_frequency(tx_freq) < 0) {
		LOGC(DDEV, ERROR) << "libsdr startup: cannot tune the RX to our TX; the given timing and frequency stay";
		return;
	}
	sleep_s(SU_SETTLE);
	if (!measure(&lag, &df)) {
		LOGC(DDEV, ERROR) << "libsdr startup: the RX does not hear our TX steadily (best correlation " << best_rho
				  << ", " << tries << " readings, never " << SU_STEADY << " medians of " << SU_GROUP / 4.0
				  << " s within a symbol); the given timing (--trx-timing-adj " << timing_adj
				  << ") and frequency stay";
		sdr_set_rx_frequency(rx_freq);
		return;
	}
	LOGC(DDEV, NOTICE) << "libsdr startup: our TX arrives " << lag << " samples (" << lag / tx_sps
			   << " symbols) after its stamp, steady (" << SU_STEADY * SU_GROUP / 4.0 << " s medians within " << lags.back() - lags.front()
			   << "), the RX hears it " << df << " Hz off (spread " << dfs.back() - dfs.front() << " Hz)";
	/* the timing, then a check; a check off moves it again (the lag may
	 * still settle after the first move) */
	const double want = (tx_sps == 1 ? SU_LAG_1SPS : SU_LAG_4SPS) * tx_sps;

	for (int round = 1; round <= SU_ROUNDS && running; round++) {
		timing_adj = timing_adj + lag - want;
		LOGC(DDEV, NOTICE) << "libsdr startup: the TX timing now " << timing_adj
				   << " samples (as --trx-timing-adj); checking";
		sleep_s(SU_SERVO);
		if (!measure(&lag2, &df2)) {
			LOGC(DDEV, ERROR) << "libsdr startup: no check measurement (best correlation " << best_rho << ")";
			break;
		}
		ok = std::fabs(lag2 - want) <= SU_OK_SYMBOLS * tx_sps;
		LOGC(DDEV, NOTICE) << "libsdr startup check " << round << ": our TX arrives " << lag2 << " samples ("
				   << lag2 / tx_sps << " symbols) after its stamp, wanted " << want / tx_sps << " symbols: "
				   << (ok ? "OK" : round < SU_ROUNDS ? "again" : "NOT on its stamps");
		if (ok)
			break;
		lag = lag2;
	}

	/* back on the uplink, the trim of what we measured (in ppm, as the
	 * phones follow our TX) */
	sdr_set_rx_frequency(rx_freq);
	if (ok)
		df = df2;	/* the latest */
	/* applied: the phones lock to our TX, so how far off the RX hears our TX
	 * is how far off it will hear them. The figure differs by hundreds of Hz
	 * from run to run and moves ~1 Hz/s while the Pi warms (138, 418, 597 Hz
	 * measured in one morning): a stored value would be a guess, this run's
	 * measurement is the truth of the moment, and --trx-afc follows the
	 * phones from here. Without it, 600 Hz off: the access bursts (41-bit
	 * correlation) decoded at C/I 6-9 dB, the normal bursts (148 symbols,
	 * a third of a turn) came out at 17-100 % bit errors, calls failed */
	trim = df * (ul > 0.0 ? ul : tx_freq) / tx_freq;
	if (afc_range > 0.0)
		trim = std::max(-afc_range, std::min(afc_range, trim));
	{
		std::lock_guard<std::mutex> l(afc_lock);
		afc_trim = afc_logged = trim;
		afc_est.clear();
		afc_hold_until = sdr_raw_time() + SU_SETTLE;
		afc_turn = trim;
	}
	/* the trim was measured against our TX as it is now */
	tx_err_ref_pending = true;
	if (ok)
		tx_bias_pending = true;
	LOGC(DDEV, NOTICE) << "libsdr startup: the RX back on " << rx_freq << " Hz, trim " << trim
			   << " Hz (as --sdr-rx-ppm " << sdr_config->rx_ppm + trim / (ul > 0.0 ? ul : tx_freq) * 1e6
			   << ")" << (afc_range > 0.0 ? ", the AFC follows from there" : ": fixed, no --trx-afc");
}

/* the only thread on libsdr: RX into the ring, TX from osmo-trx's stream */
void SdrDevice::pump()
{
	thread_streaming();
	std::vector<float> rx(2 * buffer_size), tx(2 * buffer_size);
	long long last_late = 0;

	while (running) {
		int n, tosend, i;
		bool idle = true;

		n = sdr_read(sdr, (sample_t **)(void *)rx.data(), buffer_size, 0, NULL);
		if (n < 0) {
			LOGC(DDEV, ERROR) << "libsdr: read failed (" << n << ")";
			break;
		}
		if (n > 0) {
			sdr_timeline_t rxl;
			double now_w = sdr_raw_time();

			/* how far behind the antenna what we have received runs,
			 * just before this delivery (USB chunks, the driver's
			 * buffers): osmo-trx's clock is that much late */
			if (sdr_rx_timeline(sdr, &rxl) == 0 && rxl.points >= 2) {
				double w = (rxl.pos + (now_w - rxl.raw) * rxl.rate - (double)rx_dev_total) / dsp_rate;

				if (rx_wait_t0 == 0.0)
					rx_wait_t0 = now_w;
				if (now_w - rx_wait_t0 >= RX_WAIT_WINDOW) {
					rx_wait_prev = rx_wait_cur;
					rx_wait_cur = 0.0;
					rx_wait_t0 = now_w;
				}
				if (w > rx_wait_cur)
					rx_wait_cur = w;
				if (w > rx_wait_max)
					rx_wait_max = w;
				rx_wait = std::max(rx_wait_cur, rx_wait_prev);
			}
		}
		if (n > 0) {
			std::lock_guard<std::mutex> l(rx_lock);
			double c, trim = afc_turn;

			/* our TX's crystal correction moved since the reference: the
			 * phones with it (not while the RX listens to our TX itself) */
			if (startup_active)
				tx_corr_hz = 0.0;
			else if (sdr_tx_freq_error(sdr, &c) == 0) {
				if (tx_err_ref_pending.exchange(false)) {
					/* the RX trim was measured without the turn */
					tx_err_ref = c;
					sdr_follow_init(&tx_turn, 0.0, TX_TURN_SLEW, 100.0);
					LOGC(DDEV, NOTICE) << "libsdr: the RX reference for our TX's estimated error " << c
							   << " ppm: the RX turns by its changes (the phones follow our TX)";
				}
				tx_err_have = true;
				tx_err_now = c;
				/* never a step: the estimate may move at once (a measured
				 * crystal move), the carrier and the phones only slowly */
				sdr_follow_estimate(&tx_turn, c - tx_err_ref, 1);
				tx_corr_hz = sdr_follow_step(&tx_turn, sdr_raw_time()) * 1e-6 * rx_freq;
			}
			trim += tx_corr_hz;

			/* AFC: turned down by the trim */
			if (trim != 0.0 || afc_phase != 0.0) {
				std::complex<double> z = std::polar(1.0, afc_phase);
				std::complex<double> r = std::polar(1.0, -2.0 * M_PI * trim / dsp_rate);

				for (i = 0; i < n; i++) {
					std::complex<double> v = std::complex<double>(rx[2 * i], rx[2 * i + 1]) * z;

					rx[2 * i] = (float)v.real();
					rx[2 * i + 1] = (float)v.imag();
					z *= r;
				}
				afc_phase = std::remainder(afc_phase - 2.0 * M_PI * trim / dsp_rate * n, 2.0 * M_PI);
			}
			/* onto the GSM clock: the trim says how far the phones' carrier
			 * (our TX's) is above the RX's, which is how far the RX device's
			 * clock is below theirs; the RX samples are taken that much
			 * faster, by a line between neighbours (at 4 sps: at most a
			 * 0.7 dB droop at the channel's edge, a delay otherwise; at 1
			 * sps the nearer sample) */
			{
				double f = rx_freq > 0.0 ? rx_freq : tx_freq;

				/* the ratio the startup measured (while it measures too:
				 * else the lag it watches drifts and never settles), the
				 * trim as a proxy without one; the servo's correction on
				 * top. Not the trim's changes: a phone with a poor AFC (the
				 * software phone) dragged the trim by 0.84 ppm */
				if (startup_active || su_have)
					rx_ratio = (double)su_ratio_ppm;
				else
					rx_ratio = f > 0.0 ? trim / f * 1e6 : 0.0;
				if (!startup_active)
					rx_ratio += rx_servo_ppm;
				rx_step = dsp_rate / (GSM_SYMBOL_RATE * tx_sps) * (1.0 - rx_ratio * 1e-6);
				if (opt_no_resample)	/* debug */
					rx_step = 1.0;
			}
			if (!rx_prev_have) {
				rx_prev_i = rx[0];
				rx_prev_q = rx[1];
				rx_prev_have = true;
				rx_in_pos = 0.0;
			}
			/* device samples rx_dev_total - 1 (rx_prev) .. rx_dev_total + n - 1 are at hand */
			while (std::floor(rx_in_pos) + 1 <= (double)(rx_dev_total + n - 1)) {
				double fl = std::floor(rx_in_pos);
				long long k0 = (long long)fl - rx_dev_total;	/* -1: rx_prev */
				double fr = rx_in_pos - fl;
				float a_i = k0 < 0 ? rx_prev_i : rx[2 * k0], a_q = k0 < 0 ? rx_prev_q : rx[2 * k0 + 1];
				float b_i = rx[2 * (k0 + 1)], b_q = rx[2 * (k0 + 1) + 1];
				float vi, vq;
				long long k = rx_end % RX_RING;

				if (tx_sps == 1) {
					/* 1 sps: a sample is a symbol; nothing in between is
					 * the signal (a line between the IQ points bends the
					 * GMSK phase, a line in phase and magnitude is not its
					 * trajectory either): the nearer sample. One sample is
					 * dropped or repeated per 1/ratio samples (every ~0.5
					 * s at 2 ppm): one burst in ~1000 shifted by a symbol */
					if (fr < 0.5) {
						vi = a_i * 32767.0f;
						vq = a_q * 32767.0f;
					} else {
						vi = b_i * 32767.0f;
						vq = b_q * 32767.0f;
					}
				} else {
					vi = (a_i + (b_i - a_i) * (float)fr) * 32767.0f;
					vq = (a_q + (b_q - a_q) * (float)fr) * 32767.0f;
				}

				rx_ring[2 * k] = (short)std::max(-32767.0f, std::min(32767.0f, vi));
				rx_ring[2 * k + 1] = (short)std::max(-32767.0f, std::min(32767.0f, vq));
				rx_end++;
				rx_in_pos += rx_step;
			}
			rx_prev_i = rx[2 * (n - 1)];
			rx_prev_q = rx[2 * (n - 1) + 1];
			rx_dev_total += n;
			idle = false;
		}
		if (n > 0)
			rx_cond.notify_all();

		tosend = sdr_get_tosend(sdr, buffer_size);
		if (tosend > buffer_size)
			tosend = buffer_size;
		if (tosend > 0) {
			produce_tx(tx.data(), tosend);
			sdr_write(sdr, (sample_t **)(void *)tx.data(), NULL, tosend, NULL, NULL, 0);
			tx_pos += tosend;
			idle = false;
		}
		if ((long long)tx_late != last_late) {
			last_late = tx_late;
			tx_underrun = true;
		}

		double now = sdr_raw_time();
		if (report_time == 0.0)
			report_time = now;
		if (now - report_time >= REPORT_S)
			report(now);
		/* the correlation is heavy (a slow CPU): its own thread, so it
		 * does not hold up what it measures */
		if (loopback && now - loopback_time >= LB_INTERVAL && !loopback_busy.exchange(true)) {
			loopback_time = now;
			std::thread([this] {
				thread_auxiliary();
				loopback_measure(true);
				loopback_busy = false;
			}).detach();
		}
		if (idle)
			usleep(500);
	}
	running = false;
	rx_cond.notify_all();
}

int SdrDevice::readSamples(std::vector<short *> &bufs, int len, bool *overrun, TIMESTAMP timestamp, bool *underrun)
{
	long long ts = (long long)timestamp;
	int i;

	*overrun = false;
	if (underrun)
		*underrun = false;
	if (bufs.size() != 1)
		return -1;

	std::unique_lock<std::mutex> l(rx_lock);
	if (!rx_cond.wait_for(l, std::chrono::seconds(2), [&] { return rx_end >= ts + len || !running; })) {
		LOGC(DDEV, ERROR) << "libsdr: no RX samples for 2 s";
		return 0;
	}
	if (!running)
		return 0;
	if (ts < rx_end - RX_RING) {
		*overrun = true;
		rx_overruns++;
		memset(bufs[0], 0, sizeof(short) * 2 * len);
		return len;
	}
	for (i = 0; i < len; i++) {
		long long k = (ts + i) % RX_RING;

		bufs[0][2 * i] = rx_ring[2 * k];
		bufs[0][2 * i + 1] = rx_ring[2 * k + 1];
	}
	return len;
}

int SdrDevice::writeSamples(std::vector<short *> &bufs, int len, bool *underrun, TIMESTAMP timestamp)
{
	long long ts = (long long)timestamp, k;
	const float scale = 1.0f / (float)fullScaleInputValue();
	int i;

	if (bufs.size() != 1)
		return -1;
	{
		std::lock_guard<std::mutex> l(tx_lock);

		/* a gap: zeros */
		if (tx_end >= 0 && ts > tx_end) {
			for (k = std::max(tx_end, ts - TX_RING); k < ts; k++)
				tx_ring[2 * (k % TX_RING)] = tx_ring[2 * (k % TX_RING) + 1] = 0.0f;
		}
		for (i = 0; i < len; i++) {
			k = (ts + i) % TX_RING;
			tx_ring[2 * k] = bufs[0][2 * i] * scale;
			tx_ring[2 * k + 1] = bufs[0][2 * i + 1] * scale;
		}
		if (tx_begin < 0)
			tx_begin = ts;
		if (ts + len > tx_end)
			tx_end = ts + len;
	}
	*underrun = tx_underrun.exchange(false);
	return len;
}

bool SdrDevice::setTxFreq(double wFreq, size_t chan)
{
	if (chan) {
		LOGC(DDEV, ALERT) << "Requested non-existent channel " << chan;
		return false;
	}
	LOGCHAN(chan, DDEV, NOTICE) << "Setting Tx Freq to " << wFreq << " Hz";
	if (sdr && sdr_set_tx_frequency(wFreq) < 0)
		return false;
	tx_freq = wFreq;
	return true;
}

bool SdrDevice::setRxFreq(double wFreq, size_t chan)
{
	if (chan) {
		LOGC(DDEV, ALERT) << "Requested non-existent channel " << chan;
		return false;
	}
	if (rx_freq_force > 0.0)
		wFreq = rx_freq_force;	/* --trx-rx-freq (a loop back) */
	LOGCHAN(chan, DDEV, NOTICE) << "Setting Rx Freq to " << wFreq << " Hz";
	if (sdr && sdr_set_rx_frequency(wFreq) < 0)
		return false;
	rx_freq = wFreq;
	return true;
}

double SdrDevice::setRxGain(double dB, size_t chan)
{
	/* libsdr's --sdr-rx-gain in dev-args sets it; at the open only */
	if (!sdr) {
		LOGC(DDEV, INFO) << "libsdr: RX gain is --sdr-rx-gain (" << rx_gain << " dB), not " << dB;
	}
	return rx_gain;
}

double SdrDevice::setPowerAttenuation(int atten, size_t chan)
{
	/* the whole attenuation is ours: no digital scaling (rpitx sends only
	 * the phase); the TX level is the device's (--sdr-tx-gain, --sdr-rpitx-drive) */
	tx_atten = atten;
	return atten;
}

RadioDevice *RadioDevice::make(InterfaceType type, const struct trx_cfg *cfg)
{
	if (cfg->tx_sps != cfg->rx_sps) {
		LOGC(DDEV, ERROR) << "libsdr: one DSP rate for both directions, tx-sps must be rx-sps (1 or 4)";
		return NULL;
	}
	if (type != NORMAL || cfg->num_chans != 1) {
		LOGC(DDEV, ERROR) << "libsdr: one channel, no multi-ARFCN";
		return NULL;
	}
	if (cfg->offset != 0.0) {
		LOGC(DDEV, ERROR) << "libsdr: no lo_offset (use --sdr-lo-offset in dev-args)";
		return NULL;
	}
	return new SdrDevice(type, cfg);
}
