/*
 * osmo-trx device on osmocom-analog's libsdr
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

#pragma once

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "radioDevice.h"

extern "C" {
#include "libsdr/sdr_follow.h"
}

#define TX_TURN_SLEW	0.002	/* ppm/s: the RX turn with our TX's error, as slowly as rpitx's carrier moves */

/*
 * libsdr (osmocom-analog) in band mode: IQ in and out at the DSP rate, any of
 * its devices (UHD, SoapySDR, RTL-SDR RX, rpitx TX, IQ files), RX and TX on
 * one device or two. The device options are libsdr's, given as dev-args:
 *
 *     dev-args --sdr-tx-rpitx --sdr-rx-rtl --sdr-rx-samplerate 1200000 ...
 *
 * libsdr streams without time stamps; its timeline API (sdr_rx_timeline(),
 * sdr_tx_timeline()) says when a sample is at the antenna. The RX sample count
 * is osmo-trx's clock (the timestamps); a TX sample stamped T goes on the air
 * when RX sample T comes in, plus --trx-timing-adj. The TX samples are read
 * from osmo-trx's stream at a fractional position that follows the RX clock
 * (the TX device may run on another crystal: rpitx and an RTL stick).
 *
 * --trx-startup-measure: at the start the RX listens to our own TX for a few
 * seconds (it must hear it: a cable, or the antennas near). The lag of our TX
 * against its stamps becomes the TX timing (on top of --trx-timing-adj), the
 * frequency the RX hears it at the RX trim (the phones lock to our TX, so the
 * uplink is off by as much, in ppm); then a second measurement checks both.
 * If the RX does not hear our TX, the given values stay. Logged.
 *
 * --trx-afc <Hz>: the phones lock to our TX; a receiver on its own crystal
 * (an RTL stick) drifts away from them. Each burst's frequency offset (from
 * its training sequence) moves a trim that turns the RX samples, by at most
 * that many Hz: the median of 32 bursts, half of it at a time. Without bursts
 * the trim stays. Each step is logged, with the --sdr-rx-ppm it amounts to.
 */
class SdrDevice : public RadioDevice {
    public:
	SdrDevice(InterfaceType iface, const struct trx_cfg *cfg);
	~SdrDevice();

	int open() override;
	bool start() override;
	bool stop() override;
	enum TxWindowType getWindowType() override { return TX_WINDOW_USRP1; }

	int readSamples(std::vector<short *> &bufs, int len, bool *overrun, TIMESTAMP timestamp,
			bool *underrun) override;
	int writeSamples(std::vector<short *> &bufs, int len, bool *underrun, TIMESTAMP timestamp) override;
	bool updateAlignment(TIMESTAMP timestamp) override { return true; }

	bool setTxFreq(double wFreq, size_t chan = 0) override;
	bool setRxFreq(double wFreq, size_t chan = 0) override;
	double getTxFreq(size_t chan = 0) override { return tx_freq; }
	double getRxFreq(size_t chan = 0) override { return rx_freq; }

	TIMESTAMP initialWriteTimestamp() override { return ts_initial; }
	TIMESTAMP initialReadTimestamp() override { return ts_initial; }

	double fullScaleInputValue() override { return 32767.0 * 0.7; }
	double fullScaleOutputValue() override { return 32767.0; }

	double setRxGain(double dB, size_t chan = 0) override;
	double getRxGain(size_t chan = 0) override { return rx_gain; }
	double maxRxGain() override { return 70.0; }
	double minRxGain() override { return 0.0; }
	double rssiOffset(size_t chan) override { return rssi_offset - rx_gain; }

	double setPowerAttenuation(int atten, size_t chan) override;
	double getPowerAttenuation(size_t chan = 0) override { return tx_atten; }
	int getNominalTxPower(size_t chan = 0) override { return 0; }

	bool setRxAntenna(const std::string &ant, size_t chan = 0) override { return true; }
	std::string getRxAntenna(size_t chan = 0) override { return ""; }
	bool setTxAntenna(const std::string &ant, size_t chan = 0) override { return true; }
	std::string getTxAntenna(size_t chan = 0) override { return ""; }

	bool requiresRadioAlign() override { return false; }
	/* the frames osmo-trx must be ahead, and the TX timing on top (a TX
	 * device's buffer the startup measurement found: TX that much earlier) */
	GSM::Time minLatency() override
	{
		/* plus the device's buffer behind a blocking send() (libsdr
		 * measures it once streaming): written that much earlier */
		/* and how far behind the antenna our clock (the RX received)
		 * runs at most: osmo-trx is that much later than it thinks */
		double adj = timing_adj + tx_lead * dsp_rate + rx_wait * dsp_rate;
		int extra = adj > 0.0 ? (int)std::ceil(adj / (1250.0 * tx_sps)) : 0;

		return GSM::Time(latency_frames + extra, 0);
	}
	double getSampleRate() override { return dsp_rate; }

	void rxFreqOffset(double hz, double ci, size_t chan = 0) override;

    private:
	void pump();
	void produce_tx(float *iq, int num);
	void report(double now);
	struct LoopbackResult {
		bool valid = false;	/* the RX heard our TX (correlation) */
		bool unique = false;	/* no peak near as high elsewhere (idle slots repeat) */
		double lag = 0.0;	/* samples our TX arrives after its stamp */
		double rho = 0.0;	/* correlation */
		double df = 0.0;	/* Hz the RX hears our TX above its frequency */
	};
	LoopbackResult loopback_measure(bool log);
	void startup_measure();

	void *sdr = nullptr;
	int dsp_rate;
	int buffer_size;
	double tx_freq = 0.0, rx_freq = 0.0;
	double rx_gain = 0.0, rssi_offset = 0.0;
	int tx_atten = 0;
	int latency_frames = 12;
	std::atomic<double> timing_adj{ 0.0 };	/* RX samples: TX later (+) or earlier (-) than the RX clock */
	TIMESTAMP ts_initial = 0;

	std::thread thread;
	std::atomic<bool> running{ false };

	/* RX: the samples by their RX position (osmo-trx timestamp) */
	std::mutex rx_lock;
	std::condition_variable rx_cond;
	std::vector<short> rx_ring;	/* interleaved IQ */
	long long rx_end = 0;		/* positions received (the GSM clock, see rx_step) */
	unsigned long rx_overruns = 0;
	/* the RX resampler: the device's samples (its own clock, at dsp_rate
	 * nominal) onto the GSM clock the Transceiver counts in, which is our
	 * TX carrier's clock (the phones lock to it) */
	long long rx_dev_total = 0;	/* device samples taken from libsdr */
	double rx_in_pos = 0.0;		/* device position of the next output sample */
	double rx_step = 1.0;		/* device samples per output sample */
	double rx_ratio = 0.0;		/* the trim as a clock ratio: the phones' carrier above the RX's, in ppm */
	float rx_prev_i = 0.0f, rx_prev_q = 0.0f;	/* the device sample before this chunk */
	bool rx_prev_have = false;

	/* TX: osmo-trx's samples by their timestamp */
	std::mutex tx_lock;
	std::vector<float> tx_ring;	/* interleaved IQ, 1.0 = full scale */
	long long tx_begin = -1, tx_end = -1;
	long long tx_pos = 0;		/* DSP samples given to sdr_write() */
	/* the read position in osmo-trx's stream (its timestamps) */
	bool tx_locked = false;
	double tx_p = 0.0;
	double tx_step = 1.0;
	double tx_rate_ppm = 0.0;	/* the TX device's rate error taken out (sdr_tx_rate_error) */
	bool tx_rate_have = false;
	double tx_base = 1.0;		/* osmo-trx samples per device sample: the exact symbol rate on the air */
	double tx_adj_applied = 0.0;	/* the timing_adj tx_p has in it */
	double tx_target_bias = 0.0;	/* samples the lines' target is off the measured position */
	std::atomic<bool> tx_bias_pending{ false };
	double tx_err = 0.0, tx_err_max = 0.0;
	unsigned long tx_late = 0, tx_late_reported = 0, tx_resyncs = 0;
	std::atomic<bool> tx_underrun{ false };
	std::atomic<double> tx_lead{ 0.0 };	/* s: libsdr's TX lead (sdr_timeline_t) */
	/* s: how far the RX received runs behind the antenna at most (its
	 * line), the largest of this and the last RX_WAIT_WINDOW */
	std::atomic<double> rx_wait{ 0.0 };
	double rx_wait_cur = 0.0, rx_wait_prev = 0.0, rx_wait_t0 = 0.0, rx_wait_max = 0.0;
	double rep_prev_t = 0.0, rep_prev_nrx = 0.0, rep_prev_ntx = 0.0;	/* report(): the lines last time */
	int tx_timeline_rc = 0;
	bool tx_delay_warned = false;
	unsigned long tx_line_resets = 0;	/* the RX and TX lines' restarts */
	int tx_trc_prev = -1;

	double report_time = 0.0;
	bool loopback = false;		/* --trx-loopback-measure: RX hears our TX */
	double loopback_time = 0.0;
	std::atomic<bool> loopback_busy{ false };
	double rx_freq_force = 0.0;	/* --trx-rx-freq */
	bool startup = false;		/* --trx-startup-measure */
	std::atomic<bool> startup_active{ false };	/* the RX is on our TX frequency */
	std::atomic<double> su_ratio_ppm{ 0.0 };	/* the RX clock against ours as the measurement hears it */
	std::atomic<bool> su_have{ false };		/* measured (the pump resamples by it) */
	double rx_servo_ppm = 0.0;			/* the slow servo's correction of the ratio (pump) */
	double rx_servo_int = 0.0;			/* its integral part (ppm) */

	/* AFC (--trx-afc <Hz>): the RX samples are turned by the received
	 * bursts' frequency offset, at most that much */
	double afc_range = 0.0;
	std::mutex afc_lock;
	std::vector<float> afc_est;	/* the bursts' offsets since the last step */
	double afc_trim = 0.0;		/* Hz the bursts are above the RX frequency */
	double afc_logged = 0.0;
	double afc_hold_until = 0.0;	/* bursts before were received with the trim before */
	unsigned long afc_bursts = 0, afc_steps = 0;
	std::atomic<double> afc_turn{ 0.0 };	/* the trim the RX samples are turned by */
	double afc_phase = 0.0;

	/* our TX carrier's estimated error (rpitx: its correction's moves minus
	 * the crystal's, measured against NTP's time): the phones lock to our TX,
	 * the RX turns by its changes since the reference (the start, or the
	 * startup measurement; taken at the first estimate after it) */
	std::atomic<bool> tx_err_ref_pending{ true };
	double tx_err_ref = 0.0, tx_err_now = 0.0;	/* ppm (pump) */
	bool tx_err_have = false;
	double tx_corr_hz = 0.0;		/* the RX turn it amounts to now (pump) */
	struct sdr_follow tx_turn;		/* that turn (ppm), moving slowly */
};
