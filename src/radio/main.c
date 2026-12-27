/* Radio main function
 *
 * (C) 2018 by Andreas Eversberg <jolly@eversberg.eu>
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

#define _GNU_SOURCE

enum paging_signal;

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
#include <stdlib.h>
#include <signal.h>
#include <sched.h>
#include <errno.h>
#include <math.h>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libsdr/sdr_config.h"
#include "../libsdr/sdr.h"
#include "../libsdr/sdr_status.h"
#include "../libsdr/sdr_engine.h"
#include "../libsdr/sdr_bands.h"
#include "../libsdr/sdr_lo.h"
#include "../libsdr/sdr_file.h"
#include "../liboptions/options.h"
#include <osmocom/cc/misc.h>
#include "../libcontrol/control.h"
#include "../libsdr/sdr_control.h"
#include "radio.h"
#include "radio_control.h"
#include "rds.h"
#include "rds_page.h"
#include "rds_protocol.h"
#include "rds_tables.h"
#include "rigctl_server.h"
#include "signal_meter.h"
#include "station_search.h"
#include "../libmobile/mcc.h"
#include "../libsample/sample_fpu.h"
#include "../libtime/get_time.h"

#include "../libcontrol/private.h"

/* the default place of the paging FIFO: its name in the directory of the control sockets, and the
 * path as the help names it */
#define RDS_PAGING_PIPE_NAME "rds_paging_send"
static const char rds_paging_pipe_default[] = CONTROL_PRIVATE_DIR "/" RDS_PAGING_PIPE_NAME;
#define RDS_PAGING_PIPE_DEFAULT rds_paging_pipe_default

/* Protocol server callback context */
typedef struct {
	rds_server_t *xdr_srv;
	rds_server_t *rdsspy_srv;
	rds_server_t *asciig_srv;
	radio_t *radio;
	struct station *station;	/* the station the servers belong to */
} rds_callback_ctx_t;

/* one station: its options, RDS, servers and files */
/* each setting once in the lines for all stations, in the lines of the station and on the command line */
#define RDS_SET_MAX	96	/* --rds-set */
#define SCA_SET_MAX	160	/* --sca-set */

typedef struct station {
	const char *rds_paging_pipe_path;
	char paging_pipe_own[512];	/* the path at the default place */
	int paging_pipe_fd;
	int paging_pipe_made;	/* this station made the FIFO (it removes it at exit) */
	char paging_buf[4096];	/* paging FIFO: the partial line */
	int paging_buf_len;

	/* Signal meter (file-scope so tune callback can access it) */
	signal_meter_t *meter;
	int spectral_freq_idx;	/* index of our registered frequency in spectral measurement */
	double level_cal;	/* FM: dBm of the channel at 0 dBFS (station_level_dbf()) */
	int level_cal_set;

	double frequency;
	int dsp_samplerate;
	const char *tx_wave_file;	/* one or more names, one per line (-r given more than once) */
	char **tx_wave_source;		/* where they are from (the config file or the command line), NULL: inherited */
	const char *rx_wave_file;
	const char *tx_audiodev;
	const char *rx_audiodev;
	enum modulation modulation;
	int rx, tx;
	/* Audio bandwidth defaults (Hz) - NOT RF/signal bandwidth.
	 * FM broadcast audio: 30 Hz - 15 kHz (matches 50/75µs pre-emphasis curve).
	 *
	 * Carson's Rule: BW = 2 * (Δf + fm)
	 *   where Δf = peak deviation (75 kHz), fm = max modulating freq
	 *
	 * Our variables map to Carson's Rule as:
	 *   Δf = deviation (75000 Hz)
	 *   fm = bandwidth_fm (15000 Hz) for mono, or highest subcarrier for stereo/RDS
	 *   baseband_extent = Δf + fm (one-sided max freq), RF bandwidth = 2x this
	 *
	 * Theoretical vs practical RF bandwidth:
	 *   Mono:   2*(75k+15k) = 180 kHz — fits 200 kHz channel
	 *   Stereo: 2*(75k+53k) = 256 kHz — theoretical, but fits 200 kHz
	 *   RDS:    2*(75k+60k) = 270 kHz — theoretical, but fits 200 kHz
	 *
	 * Real-world FM+RDS fits in 200 kHz because:
	 *   - RDS at 57 kHz is only ~5% injection level (low energy)
	 *   - High-frequency sidebands fall off rapidly
	 *   - Carson's Rule is worst-case; actual spectrum is narrower
	 *
	 * We use the theoretical values for baseband_extent to ensure our
	 * filters and sample rates capture the full baseband spectrum.
	 */
	double bandwidth_am;	/* AM audio bandwidth (Hz) */
	double bandwidth_fm;	/* FM audio bandwidth (Hz) */
	double bandwidth;	/* User-specified audio bandwidth override */
	double deviation;	/* FM deviation (Hz), ±75kHz for broadcast */
	double modulation_index;
	double time_constant_us;
	double volume;
	int stereo;
	int rds;
	int rds2;
	char *rds_set[RDS_SET_MAX];	/* --rds-set */
	int rds_set_n;
	char *sca_set[SCA_SET_MAX];	/* --sca-set */
	int sca_set_n;
	int rds_debug;
	int rds_verbose;
	int rds_force_rbds;
	int am_compandor;
	int fm_compandor;
	int rds_paging;
	int rds_paging_rpc;		/* Default RPC=4: group desig 001, batt sync 00 */
	uint16_t rds_paging_cc;		/* E.212 MCC for international (0=not set) */
	uint8_t rds_paging_opc;		/* OPC for international (0=not set) */
	uint8_t rds_paging_pac;		/* PAC for paging area (0=all areas) */
	int rds_paging_battery;		/* pagers use battery saving: place calls in their interval */
	uint8_t rds_ecc;		/* Extended Country Code for 1A variant 0 (0 = not set) */
	uint16_t rds_pi_opt;		/* --pi, for the ECC / PI country digit check */
	int rds_paging_13a;		/* enhanced paging 13A address notification */
	int rds_paging_scan;		/* address range scan enabled */
	uint32_t rds_paging_scan_from;
	uint32_t rds_paging_scan_to;
	int rds_paging_scan_type;	/* enum rds_paging_msg_type: NUM10 */
	const char *rds_hexrds_file;
	const char *rds_bitstream_file;
	const char *rds_tx_hexrds_file;
	const char *rds_tx_bitstream_file;
	const char *rds_tmc_events_file;
	const char *rds_tmc_locations_path;

	/* Protocol server endpoints */
	const char *xdr_gtk_server;
	const char *rdsspy_server;
	const char *uecp_server;
	const char *asciig_server;
	const char *rigctl_server_endpoint;
	const char *rigctl_allowed_hosts;
	const char *xdr_gtk_password;

	int channelizer_rate; /* IQ rate to the radio, 0 = automatic */
	radio_opts_t radio_opts; /* the station's settings outside radio_init()'s parameters (radio_opts_init() before the options) */
	int given[128];		/* the station options given on the command line for it (the kind check) */
	int num_given;
	int use_polyphase;
	int use_afc;
	double rx_time_constant_us;	/* --rx-emphasis, NAN: as --emphasis */
	double afc_tc_ms;
	double afc_max_hz;

	/* running (station_init() .. station_exit()) */
	int iq_rate;		/* IQ rate between the SDR and the radio */
	int buffer_size;	/* IQ samples per SDR read / write */
	float *sendbuff;
	radio_t radio;
	rds_server_t xdr_srv, rdsspy_srv, uecp_srv, asciig_srv;
	rigctl_server_t rigctl_srv;
	int xdr_enabled, rdsspy_enabled, uecp_enabled, asciig_enabled;
	int rigctl_enabled;
	rds_callback_ctx_t rds_cb_ctx;
	double baseband_extent;	/* one-sided, of its signal */
	int band;		/* several stations: its SDR band (sdr_bands), else -1 */
	char band_name[48];
	int64_t band_missing, band_dropped;	/* its band's faults reported so far */
	char log_tag[24];	/* several stations: "(station N) " before its log lines */
} station_t;

/* Options (docs/RADIO-STATIONS.md): the config file and the command line
 * options before the first -f fill station_default; each command line -f
 * starts a station as a copy of it, the options after it are that
 * station's. Process options (-v, --fast-math) and the SDR options are
 * process-wide wherever they stand. After the options st points at the
 * first station, never at the defaults. One station: the SDR as before
 * (its band around its frequency); several: one SDR, a band per station
 * (sdr_bands: in-process on the filter bank engine, or on the backend). */
#define STATIONS_MAX	8
static station_t station_default;
static station_t stations[STATIONS_MAX];
static int num_stations;
static int options_from_command_line;
static station_t *st = &station_default;
static sdr_bands_t bands;	/* several stations */

/* The station the log lines are about from now on (NULL: none, the
 * process): with several stations "(station N) " before each of its lines
 * (liblogging's logging_prefix); one station: none, as before. */
static void station_log(station_t *s)
{
	if (!s || num_stations < 2) {
		logging_prefix = "";
		return;
	}
	if (!s->log_tag[0])
		snprintf(s->log_tag, sizeof(s->log_tag), "(station %d) ", (int)(s - stations) + 1);
	logging_prefix = s->log_tag;
}

/* a station's own console lines, with its log tag (station_log()) */
#define station_printf(fmt, args...) printf("%s" fmt, logging_prefix, ## args)
#define station_eprintf(fmt, args...) fprintf(stderr, "%s" fmt, logging_prefix, ## args)

/* the initial values of a station's settings */
static void station_defaults(station_t *s)
{
	memset(s, 0, sizeof(*s));
	s->rds_paging_pipe_path = RDS_PAGING_PIPE_DEFAULT;
	s->paging_pipe_fd = -1;
	s->band = -1;
	s->meter = NULL;
	s->spectral_freq_idx = -1;
	s->frequency = 0.0;
	s->dsp_samplerate = 100000;
	s->modulation = MODULATION_NONE;
	s->rx = 0;
	s->tx = 0;
	s->bandwidth_am = 4500.0;
	s->bandwidth_fm = 15000.0;
	s->bandwidth = 0.0;
	s->deviation = 75000.0;
	s->modulation_index = 1.0;
	s->time_constant_us = 50.0;
	s->volume = 1.0;
	s->rds_paging_rpc = 4;
	s->rds_paging_scan_type = 1;
	s->channelizer_rate = 0;
	s->use_polyphase = 1;	/* flat; --linear-resampler for the older one */
	s->use_afc = 0;
	s->rx_time_constant_us = NAN;
	s->afc_tc_ms = 3000.0;
	s->afc_max_hz = 5000.0;
	radio_opts_init(&s->radio_opts);
}

sender_t *sender_head = NULL;
int use_sdr = 0;
int num_kanal = 1; /* only one channel used for debugging */
int rt_prio = 0;
int fast_math = 0;
static const char *control_where_asked;	/* --control, NULL: the default */

/* the multiplex as a file (one station): --mpx-in, --mpx-channel, --mpx-scale, --write-rx-mpx,
 * --write-tx-mpx, --mpx-rate */
static const char *mpx_in_file = NULL, *mpx_rx_out = NULL, *mpx_tx_out = NULL;
static int mpx_channel = 1, mpx_rate = 0;
static double mpx_scale = 75000.0;
/* given (an MPX file changes their defaults only) */
static int rx_stereo_given = 0, rx_soft_mute_given = 0;

sender_t *get_sender_by_empfangsfrequenz(double __attribute__((unused)) freq) { return NULL; }

static int dsp_buffer = 30;

/* global variable to quit main loop */
int quit = 0;

/* The tune callbacks move the SDR: with several stations that would move
 * all of them (per-station retune: docs/RADIO-STATIONS.md, slice 7) */
static int retune_refused(const char *who)
{
	if (num_stations <= 1)
		return 0;
	LOGP(DRADIO, LOGL_NOTICE, "%s: no retune with several stations (yet).\n", who);
	return 1;
}

/* Tune the device to a frequency on the air: an upconverter's offset comes on top */
static int device_tune(int tx, double freq_hz)
{
	return tx ? sdr_set_tx_frequency(freq_hz + sdr_config->tx_upconverter) : sdr_set_rx_frequency(freq_hz + sdr_config->rx_upconverter);
}

/* The frequency of a station and what its servers show; rigctl counts with the device's frequency */
static void station_set_frequency(station_t *s, int tx, double freq_hz)
{
	/* a station that also receives is where its receiver is */
	if (!tx || !s->rx)
		s->frequency = freq_hz;
	if (s->rigctl_enabled) {
		if (tx)
			s->rigctl_srv.tx_freq = freq_hz + sdr_config->tx_upconverter;
		else
			s->rigctl_srv.rx_freq = freq_hz + sdr_config->rx_upconverter;
	}
	if (tx && s->asciig_enabled)
		s->asciig_srv.freq_khz = (int)lround(freq_hz / 1000.0);
	if (!tx && s->xdr_enabled)
		s->xdr_srv.freq_khz = (int)lround(freq_hz / 1000.0);
	if (!tx && s->rdsspy_enabled)
		s->rdsspy_srv.freq_khz = (int)lround(freq_hz / 1000.0);
}

/* The search for the next station: only one station can be tuned, so there is one search */
static struct {
	int			on;
	station_search_t	search;
	double			from;	/* where it began (Hz) */
} station_search;
static void *station_sdr;		/* the SDR of the only station */

static void station_leave(station_t *s)
{
	if (s->rds) {
		if (s->radio.rds_dec.blocks_ok > 0) {
			LOGP(DRADIO, LOGL_NOTICE, "Leaving %.1f MHz, last known RDS data:\n",
			     s->frequency / 1e6);
			rds_decoder_status(&s->radio.rds_dec);
		} else {
			LOGP(DRADIO, LOGL_NOTICE, "Leaving %.1f MHz (no valid RDS blocks received)\n",
			     s->frequency / 1e6);
		}
	}
}

/* The device is at another station: what was measured and decoded belongs to the one before */
static void station_arrive(station_t *s, double freq_hz)
{
	station_set_frequency(s, 0, freq_hz);
	radio_afc_restart(&s->radio);
	if (s->meter)
		signal_meter_reset(s->meter);
	if (s->rds)
		rds_decoder_reset(&s->radio.rds_dec);
	sdr_spectral_set_center(freq_hz);
	sdr_spectral_clear_freq();
	s->spectral_freq_idx = sdr_spectral_register_freq(freq_hz);
	if (s->rdsspy_enabled)
		rds_server_send_reset(&s->rdsspy_srv);
}

/* Receive another station; it ends a search, also when the device refuses the frequency */
static int station_tune_rx(station_t *s, double freq_hz)
{
	int rc, searched = station_search.on;

	if (searched) {
		station_search.on = 0;
		radio_probe_stop(&s->radio);
	} else
		station_leave(s);
	LOGP(DRADIO, LOGL_NOTICE, "Re-tuning SDR RX to %.0f Hz\n", freq_hz);
	rc = device_tune(0, freq_hz);
	if (rc < 0) {
		LOGP(DRADIO, LOGL_ERROR, "Failed to re-tune SDR RX to %.0f Hz\n", freq_hz);
		if (searched && device_tune(0, station_search.from) == 0)
			station_arrive(s, station_search.from);
		return rc;
	}
	station_arrive(s, freq_hz);
	return 0;
}

static int station_tune_tx(station_t *s, double freq_hz)
{
	int rc;

	LOGP(DRADIO, LOGL_NOTICE, "Re-tuning SDR TX to %.0f Hz\n", freq_hz);
	rc = device_tune(1, freq_hz);
	if (rc < 0) {
		LOGP(DRADIO, LOGL_ERROR, "Failed to re-tune SDR TX to %.0f Hz\n", freq_hz);
		return rc;
	}
	station_set_frequency(s, 1, freq_hz);
	return 0;
}

/* Can the control socket tune: only one station, with an SDR of its own. 0 or -errno */
static int station_tunable(const radio_t *radio, char *why, size_t len)
{
	if (num_stations != 1 || radio != &stations[0].radio) {
		snprintf(why, len, "no retune with several stations");
		return -EBUSY;
	}
	if (mpx_in_file) {
		snprintf(why, len, "the input is a multiplex file");
		return -ENODEV;
	}
	if (sdr_config->backend && stations[0].tx) {
		snprintf(why, len, "on the SDR backend a transmit channel stays where it was registered");
		return -ENOTSUP;
	}
	return 0;
}

static int station_tune(radio_t *radio, double freq_hz, char *why, size_t len)
{
	station_t *s = &stations[0];
	double before = s->frequency;
	int rc = station_tunable(radio, why, len);

	if (rc < 0)
		return rc;
	if (s->rx)
		rc = station_tune_rx(s, freq_hz);
	if (rc == 0 && s->tx) {
		rc = station_tune_tx(s, freq_hz);
		if (rc < 0 && s->rx)
			station_tune_rx(s, before);
	}
	if (rc < 0)
		snprintf(why, len, "%s", sdr_rx_frequency_refused()[0] ? sdr_rx_frequency_refused() : "the SDR cannot be tuned there while it runs");
	return rc;
}

#define SEARCH_SETTLE_S	0.005	/* the device after a retune */
#define SEARCH_WAIT_S	0.05	/* the filters of the receiver after it */

/* Back to where the search began, or on the last channel tried when it is a station */
static void station_search_finish(station_t *s, int found, double cnr)
{
	double freq = station_search.search.freq;

	if (found) {
		station_search.on = 0;
		radio_probe_stop(&s->radio);
		station_arrive(s, freq);
		LOGP(DRADIO, LOGL_NOTICE, "Search: a station at %.3f MHz, CNR %.1f dB\n", freq / 1e6, cnr);
	} else {
		station_tune_rx(s, station_search.from);
		LOGP(DRADIO, LOGL_NOTICE, "Search: no station found\n");
	}
	radio_control_search_done(&s->radio, found, s->frequency, cnr);
}

/* Tune to the next channel and measure it */
static void station_search_step(station_t *s, void *sdr)
{
	double freq;

	if (!station_search_next(&station_search.search) || device_tune(0, station_search.search.freq) < 0) {
		station_search_finish(s, 0, NAN);
		return;
	}
	freq = station_search.search.freq;
	station_set_frequency(s, 0, freq);
	sdr_rx_settle(sdr, SEARCH_SETTLE_S);
	radio_probe_start(&s->radio, SEARCH_WAIT_S);
}

/* After each block received during a search */
static void station_search_poll(station_t *s, void *sdr)
{
	double cnr, offset, seconds = radio_probe_get(&s->radio, &cnr, &offset);
	int rc = station_search_judge(&station_search.search, seconds, cnr, offset);

	if (rc == 0)
		return;
	LOGP(DRADIO, LOGL_DEBUG, "Search: %.3f MHz CNR %.1f dB, carrier %+.1f kHz off, %.2f s: %s\n", station_search.search.freq / 1e6, cnr,
	     offset / 1e3, seconds, (rc > 0) ? "a station" : "none");
	if (rc > 0)
		station_search_finish(s, 1, cnr);
	else
		station_search_step(s, sdr);
}

static int station_search_begin(radio_t *radio, const station_search_t *search, char *why, size_t len)
{
	station_t *s = &stations[0];
	station_search_t next = *search;
	double from, first, last;
	int rc = station_tunable(radio, why, len);

	if (rc < 0)
		return rc;
	if (s->tx) {
		snprintf(why, len, "the transmitter would move along");
		return -EBUSY;
	}
	if (s->xdr_enabled && s->xdr_srv.scan_active) {
		snprintf(why, len, "a scan is running");
		return -EBUSY;
	}
	if (!radio->rx_cnr.on) {
		snprintf(why, len, "the reception is too narrow to measure a broadcast station");
		return -ENOTSUP;
	}
	/* does the SDR backend let this program tune at all */
	if (sdr_config->backend) {
		rc = device_tune(0, s->frequency);
		if (rc < 0) {
			snprintf(why, len, "%s", sdr_rx_frequency_refused());
			return rc;
		}
	}
	from = station_search.on ? station_search.from : s->frequency;
	sdr_rx_frequency_limits(&first, &last);
	rc = station_search_start(&next, s->frequency, first, last, why, len);
	if (rc < 0)
		return rc;
	if (!station_search.on) {
		station_leave(s);
		if (s->rds)
			rds_decoder_reset(&s->radio.rds_dec);
	}
	station_search.search = next;
	station_search.from = from;
	station_search.on = 1;
	station_search_step(s, station_sdr);
	return 0;
}

static int station_search_cancel(radio_t *radio)
{
	if (!station_search.on || radio != &stations[0].radio)
		return -ENOENT;
	return station_tune_rx(&stations[0], station_search.from);
}

/* Tune callback of XDR-GTK and RDS-Spy (RX side) */
static void radio_tune_cb(int freq_khz, void *arg)
{
	rds_callback_ctx_t *ctx = (rds_callback_ctx_t *)arg;

	if (!retune_refused("Tune"))
		station_tune_rx(ctx->station, freq_khz * 1000.0);
}

/* Scan retune callback for XDR-GTK spectral scan:
 * called only when the scan engine needs to shift the SDR window. */
static void radio_scan_cb(int freq_khz, void *arg)
{
	rds_callback_ctx_t *ctx = (rds_callback_ctx_t *)arg;
	double freq_hz = freq_khz * 1000.0;

	if (retune_refused("Scan"))
		return;
	if (station_search.on) {
		station_search.on = 0;
		radio_probe_stop(&ctx->station->radio);
	}
	if (device_tune(0, freq_hz) < 0)
		return;

	station_set_frequency(ctx->station, 0, freq_hz);
	/* Update spectral center for scan retune */
	sdr_spectral_set_center(freq_hz);
}

/* Setting callback for XDR-GTK: handles B (stereo/mono) and other settings */
static void radio_setting_cb(const char *name, int val, void *arg)
{
	rds_callback_ctx_t *ctx = (rds_callback_ctx_t *)arg;

	if (!ctx || !ctx->radio)
		return;

	if (name[0] == 'B') {
		/* B0 = auto stereo, B1 = forced mono */
		radio_set_forced_mono(ctx->radio, val != 0);
	}
	if (name[0] == 'G' && ctx->radio->stereo) {
		/* G<iMS><cEQ> (fm-dx-webserver): iMS on = highblend, off = blend; a
		 * mode given on the command line (stereo, mono) is not changed */
		int ims = (val / 10) % 10;
		if (ctx->radio->opts.rx_stereo_mode == RX_STEREO_AUTO || ctx->radio->opts.rx_stereo_mode == RX_STEREO_BLEND)
			radio_set_stereo_mode(ctx->radio, ims ? RX_STEREO_AUTO : RX_STEREO_BLEND);
	}
}

static void radio_tx_tune_cb(int freq_khz, void *arg)
{
	rds_callback_ctx_t *ctx = (rds_callback_ctx_t *)arg;

	if (!retune_refused("TX tune"))
		station_tune_tx(ctx->station, freq_khz * 1000.0);
}

/* Rigctl callbacks (arg: the station), with the frequency of the device */
static int rigctl_set_rx_freq(double freq_hz, void *arg)
{
	if (retune_refused("Rigctl"))
		return -1;
	return (station_tune_rx((station_t *)arg, freq_hz - sdr_config->rx_upconverter) < 0) ? -1 : 0;
}

static int rigctl_set_tx_freq(double freq_hz, void *arg)
{
	if (retune_refused("Rigctl"))
		return -1;
	return (station_tune_tx((station_t *)arg, freq_hz - sdr_config->tx_upconverter) < 0) ? -1 : 0;
}

static double rigctl_get_rx_freq(void *arg)
{
	return ((station_t *)arg)->frequency;
}

static double rigctl_get_tx_freq(void *arg)
{
	return ((station_t *)arg)->frequency;
}

/* Callback for decoded RDS groups - forwards to protocol servers */
static void rds_group_callback(const uint16_t blocks[4], const uint8_t status[4], void *arg)
{
	rds_callback_ctx_t *ctx = (rds_callback_ctx_t *)arg;

	if (ctx->xdr_srv) {
		rds_server_send_group(ctx->xdr_srv, blocks, status);
		/* XDR-GTK needs explicit PI messages to drive its rds_timeout counter.
		 * Send P<XXXX> for every group where block A is usable (error < uncorrectable).
		 * Map RDS_STATUS_* + BER to XDR-GTK error levels:
		 *   RDS_STATUS_ERROR -> 3 (severe, ⁇)
		 *   RDS_STATUS_CORRECTED + BER > 10% -> 2 (moderate, visible ?)
		 *   RDS_STATUS_CORRECTED + BER <= 10% -> 1 (minor, faint ?)
		 *   RDS_STATUS_VALID + BER >= 50% -> 2 (moderate, visible ?)
		 *   RDS_STATUS_VALID + BER > 20% -> 1 (minor, faint ?)
		 *   RDS_STATUS_VALID + BER <= 20% -> 0 (no error indicator) */
		if (status[0] < RDS_ERR_UNCORR) {
			int err_level = 0;
			double ber = (ctx->radio) ? ctx->radio->rds_dec.ber_percent : 0.0;
			if (status[0] == RDS_STATUS_ERROR) {
				err_level = 3;
			} else if (status[0] == RDS_STATUS_CORRECTED) {
				err_level = (ber > 10.0) ? 2 : 1;
			} else {
				/* RDS_STATUS_VALID */
				if (ber >= 50.0)
					err_level = 2;
				else if (ber > 20.0)
					err_level = 1;
			}
			rds_server_send_pi(ctx->xdr_srv, blocks[0], err_level);
		}
	}
	if (ctx->rdsspy_srv)
		rds_server_send_group(ctx->rdsspy_srv, blocks, status);
	if (ctx->asciig_srv)
		rds_server_send_group(ctx->asciig_srv, blocks, status);
}

/* a recording failed (disk full, write error): the program ends, the exit status is 1 */
static void wave_fatal(int __attribute__((unused)) error)
{
	quit = 1;
}

static void sighandler(int sigset)
{
	/* SIGHUP: every recording goes on in a new file (log rotation) */
	if (sigset == SIGHUP) {
		wave_rec_rotate_all();
		return;
	}
	if (sigset == SIGPIPE)
		return;

//	clear_console_text();
	printf("Signal received: %d\n", sigset);

	quit = 1;
}

static int get_char()
{
	struct timeval tv = {0, 0};
	fd_set fds;
	char c = 0;
	int __attribute__((__unused__)) rc;

	FD_ZERO(&fds);
	FD_SET(0, &fds);
	select(0+1, &fds, NULL, NULL, &tv);
	if (FD_ISSET(0, &fds)) {
		rc = read(0, &c, 1);
		return c;
	} else
		return -1;
}

static void print_help(const char *arg0)

{
	printf("Usage: %s --sdr-soapy|--sdr-uhd <sdr options> -f <frequency> -M <modulation> -R|-T [options]\n", arg0);
	/*      -                                                                             - */
	printf("\noptions:\n");
	printf(" -h --help\n");
	printf("        This help\n");
	printf(" --config [~/]<path to config file>\n");
	printf("        Give a config file to use. If it starts with '~/', path is at home dir.\n");
	printf("        Each line in config file is one option, '-' or '--' must not be given!\n");
	printf("        A line 'station <n> <option> [<value>]' is for one station only: the one\n");
	printf("        that the -f number <n> starts (1: the first, also without -f). It is\n");
	printf("        read when that -f is read: after the lines for all stations and the\n");
	printf("        options before the first -f, before the options after its -f. Station\n");
	printf("        options only (not -f, not those of the program and of the SDR).\n");
	printf(" -f --frequency <frequency>\n");
	printf("        Give frequency in Hertz. Starts a station: station options before\n");
	printf("        the first -f (and in the config file) are defaults, the ones after a\n");
	printf("        -f are that station's. Several -f (up to %d): several stations on one\n", STATIONS_MAX);
	printf("        SDR, each its own band (docs/RADIO-STATIONS.md).\n");
	printf("        FM options (stereo, RDS, SCA, deviation, emphasis, FM compandor, AFC,\n");
	printf("        the RDS servers) are for FM stations, -I and -C for AM: a default\n");
	printf("        applies to the stations of its modulation only, after -f one of\n");
	printf("        another modulation is refused.\n");
	printf(" -s --samplerate <sample rate>\n");
	printf("        Give signal processing sample rate in Hz. (default = %d)\n", st->dsp_samplerate);
	printf("        This sample rate must be high enough for the signal's spectrum to fit.\n");
	printf("        I will inform you, if this bandwidth is too low.\n");
	printf(" -r --tx-wave-file <filename>\n");
	printf("        Input transmitted audio from wave file\n");
	printf("    --ctcss <Hz>\n");
	printf("        FM (land mobile): send this CTCSS tone and open the audio only on it\n");
	printf("        (TIA-603-E: 39 tones 67.0 .. 250.3 Hz), the same as --tx-subaudible\n");
	printf("        mode=ctcss,ctcss=<Hz> with --rx-subaudible mode=ctcss,ctcss=<Hz>.\n");
	printf("    --dcs <code>[i]\n");
	printf("        The same with a DCS code (octal, TIA-603-E: 83 codes; i: inverted).\n");
	printf("    --tx-subaudible <name>=<value>[,...]\n");
	printf("        The CTCSS / DCS sent (changeable while running; the level follows the\n");
	printf("        deviation, -D, unless given):\n");
	settings_help(subaud_enc_settings, "      ");
	printf("    --rx-subaudible <name>=<value>[,...]\n");
	printf("        The CTCSS / DCS squelch (mode any: report what is heard):\n");
	settings_help(subaud_dec_settings, "      ");
	printf("    --audio-level auto | two-way | full-scale\n");
	printf("        The audio's level in WAV files and sound cards (default auto).\n");
	printf("        two-way (auto for walkie-talkies: FM below 15 kHz deviation without\n");
	printf("        stereo / RDS / SCA, AM up to 3.5 kHz audio, SSB): the telephone level\n");
	printf("        of the network programs - 1 kHz at -19 dBFS (-16 dBm0) is 60 %% of the\n");
	printf("        rated deviation / 60 %% AM, the rated at -14.6 dBFS, both ways (a\n");
	printf("        received WAV sent again gives what was received); live audio and\n");
	printf("        files pass a look-ahead scaler (a smooth gain, down before a peak\n");
	printf("        passes the rated, back up in %.1f s, never above 1: no clipping).\n", 1.5);
	printf("        am-broadcast (auto for AM wider than 3.5 kHz): 1 kHz at -18 dBFS (EBU R68\n");
	printf("        alignment) is 30 %% (NRSC-1, IEC 60315-3 reference modulation), 100 %% at\n");
	printf("        -7.5 dBFS, both ways (US 125 %% peaks at -5.6 dBFS); the scaler holds\n");
	printf("        negative peaks at 100 %%, positive at --am-positive-peak.\n");
	printf("        full-scale (auto for FM broadcast): 0 dBFS = the rated deviation /\n");
	printf("        100 %% AM on TX; RX FM -6 dBFS, AM 0 dBFS.\n");
	printf("    --am-positive-peak <percent>\n");
	printf("        AM broadcast: positive peaks up to this, 100 .. 125 (default 100;\n");
	printf("        125: US, 47 CFR 73.1570). The carrier is set so the peak envelope stays\n");
	printf("        within the transmitter's range.\n");
	printf("    --squelch off | <SINAD dB>\n");
	printf("        FM (mono): the noise squelch, opening at this SINAD (closing 3 dB\n");
	printf("        below). TIA-603-E 3.1.13: threshold below 8, preset below 12, tight\n");
	printf("        above 15 dB. With CTCSS / DCS their gate decides alone (3.4.1); the\n");
	printf("        decoder starts anew when the carrier goes. Messages (--rx-record) are\n");
	printf("        cut by it without a tone. Off by default. Noise alone reads up to\n");
	printf("        about 6.4 dB: below 8 dB it may open on noise.\n");
	printf("        AM (DSB): the carrier squelch, the number its carrier-to-noise in\n");
	printf("        the channel (dB): the carrier against the noise beside the channel.\n");
	printf("    --rx-am-squelch <name>=<value>[,...]\n");
	printf("        The AM carrier squelch by settings:\n");
	settings_help(amsql_settings, "      ");
	printf("    --rx-squelch <name>=<value>[,...]\n");
	printf("        The same by settings (live: rigctl \\set_squelch, \\get_squelch):\n");
	settings_help(fmsql_settings, "      ");
	printf("    --tx-always\n");
	printf("        The carrier on all the time with the audio source (-r, -a, the test\n");
	printf("        tone or signal), as before batches; the same as --tx-control always=on.\n");
	printf("        Without it the transmitter is off until there is something to send:\n");
	printf("        a key (rigctl T 1: the source for a batch from then; again before it\n");
	printf("        closes: a batch from then again), a file (--tx-play, rigctl\n");
	printf("        \\tx_play) or a schedule. A batch ends with the CTCSS reverse burst or\n");
	printf("        the DCS turn-off code, then the carrier off.\n");
	printf("    --tx-control <name>=<value>[,...]\n");
	printf("        The keying (changeable while running: rigctl \\set_tx):\n");
	settings_help(txctl_settings, "      ");
	printf("    --tx-play <file>\n");
	printf("        Send the file once (queued; more than once: one after the other,\n");
	printf("        batched). The transmitter's audio rate (-r's, 48000 for -a).\n");
	printf("    --tx-schedule <when>,<seconds>[,<file>]\n");
	printf("        Send the source (or the file, cut at <seconds>, 0: all of it) at\n");
	printf("        <when>: +<seconds> from the start, HH:MM[:SS] (the next one, local),\n");
	printf("        YYYY-MM-DDTHH:MM[:SS] (local) or @<unix seconds>. The time from then\n");
	printf("        on is counted in samples sent.\n");
	printf("    --rx-record on | off | <name>=<value>[,...]\n");
	printf("        FM: each received message (an opening of the CTCSS / DCS squelch) into\n");
	printf("        <time>-<number>.wav and .json (when, how long, the frequency, the\n");
	printf("        tone or code heard, its deviation and error, the CNR), the newest\n");
	printf("        kept (changeable while running: rigctl \\set_rx_record, U RECORD):\n");
	settings_help(msgrec_settings, "      ");
	printf("    --tx-test-signal\n");
	printf("        Transmit the transmitter test signal instead of audio, a 32 s cycle:\n");
	printf("        silence (the carrier), 1 kHz at half deviation, tones 100 Hz - 15 kHz,\n");
	printf("        a 1 s PN sequence (the audio clock), and frames with the clock time\n");
	printf("        and NTP's state when each was made. recalibrate measures it from a\n");
	printf("        calibrated receiver. With -E 0 for FM (pre-emphasis off: flat).\n");
	printf("        Needs --tx-always (not started without it: batches would cut it).\n");
	printf(" -w --rx-wave-file <filename>\n");
	printf("        Output received audio to wave file\n");
	printf(" -a --audio-device hw:<card>,<device>\n");
	printf("        Input audio from sound card's device number\n");
	printf(" -M --modulation fm | am | usb | lsb\n");
	printf("        fm = Frequency modulation to be used for VHF.\n");
	printf("        am = Amplitude modulation to be used for long/medium/short wave.\n");
	printf("        usb = Amplitude modulation with upper side band only.\n");
	printf("        lsb = Amplitude modulation with lower side band only.\n");
	printf(" -R --rx\n");
	printf("        Receive radio signal.\n");
	printf(" -T --tx\n");
	printf("        Transmit radio signal.\n");
	printf(" -B --bandwidth\n");
	printf("        Give bandwidth of audio frequency. (default AM=%.0f FM=%.0f)\n", st->bandwidth_am, st->bandwidth_fm);
	printf(" -D --deviation\n");
	printf("        Give deviation of frequency modulated signal. (default %.0f)\n", st->deviation);
	printf(" -I --modulation-index 0..1\n");
	printf("        Give modulation index of amplitude modulated signal. (default %.0f)\n", st->modulation_index);
	printf("        The depth at the rated level (full scale; two-way: -14.6 dBFS), the\n");
	printf("        receiver divides by it: a round trip is the same at any index.\n");
	printf(" -C --compandor\n");
	printf("        Enable audio compressor for AM to improve modulation depth.\n");
	printf("        Uses 2:1 compression with 5ms attack, 200ms recovery.\n");
	printf("    --fm-compandor\n");
	printf("        Enable audio compressor for FM to improve broadcast loudness.\n");
	printf("        Uses 2:1 compression with 1ms attack, 50ms recovery.\n");
	printf("        Raises average modulation to match commercial FM stations.\n");
	printf(" -E --emphasis <uS> | 0\n");
	printf("        Use given time constant of pre- and de-emphasis for frequency\n");
	printf("        modulation. Give 0 to disable emphasis. (default = %.0f uS)\n", st->time_constant_us);
	printf("        VHF broadcast 50 uS in Europe and 75 uS in the United States.\n");
	printf("        Other radio FM should use 530 uS, to cover complete speech spectrum.\n");
	printf("    --rx-emphasis <uS> | 0\n");
	printf("        De-emphasis of the reception only, when it differs from --emphasis.\n");
	printf("        Stereo has 50 or 75 uS.\n");
	printf(" -V --volume %.3f\n", st->volume);
	printf("        Change volume of radio side. (Gains transmission, dampens reception)\n");
	printf(" -S --stereo\n");
	printf("        Enables stereo carrier for frequency modulated UHF broadcast.\n");
	printf("        It uses the 'Pilot-tone' system.\n");
	printf("    --rds\n");
	printf("        Enables RDS (Radio Data System) 57 kHz subcarrier.\n");
	printf("        Reserves bandwidth for RDS but does not encode data (placeholder).\n");
	printf("    --rds2\n");
	printf("        Enables RDS2 with additional subcarriers up to 80 kHz.\n");
	printf("    --rds-set <name>=<value>\n");
	printf("        What the transmitter sends in RDS instead of the preset, one setting each\n");
	printf("        time it is given: --rds-set \"ps=RADIO 7\" --rds-set pty=10\n");
	radio_control_help_rds();
	printf("    --rds-debug\n");
	printf("        Enable RDS decoder debug logging (raw hex codes).\n");
	printf("    --rds-verbose\n");
	printf("        Enable RDS decoder verbose logging (human-readable interpretation).\n");
	printf("    --rbds\n");
	printf("        Force RBDS decoding (callsign lookup, US PTY names).\n");
	printf("    --rds-paging [rpc]\n");
	printf("        Enable RDS Radio Paging (EN 50067 Annex M, Groups 7A/1A/13A).\n");
	printf("        Implies --rds. Messages are sent via a named pipe (FIFO).\n");
	printf("        RPC = Radio Paging Code (0-31, default 4).\n");
	printf("          Encodes group designation (which address ranges) and battery\n");
	printf("          saving sync interval. RPC=0 means no paging. Default 4 covers\n");
	printf("          address groups 00-99 with sync=0 (recommended).\n");
	printf("        FIFO format: address,type,options,message\n");
	printf("        Types: tone, numeric, numeric10, numeric18, alpha, vnum, functions, intl15, intlfunc\n");
	printf("        tone, numeric and alpha are basic paging (EN 50067 M.2).\n");
	printf("        vnum, functions and any message with ni=1 use the enhanced protocol\n");
	printf("        (M.3.5). They need a pager that implements it and --rds-paging-opc\n");
	printf("        1-15. A basic pager ignores the control byte and shows the digits\n");
	printf("        as garbled alpha text.\n");
	printf("        Options (space-separated key=value, can be empty):\n");
	printf("          repeat=N      total send count, 1-15 (default 1)\n");
	printf("          interval=N    seconds between repeats (default 5)\n");
	printf("          tonetype=N    tone alert type 0-7 (tone-only messages, default 0)\n");
	printf("          ni=0|1        NI = National/International flag (default 0=national)\n");
	printf("          cc=NNN        MCC = Mobile Country Code per ITU E.212 (e.g. 255=Ukraine)\n");
	printf("          opc=N         OPC = Operator Code 1-15 for international messages\n");
	printf("          priority=high the first transmission before the calls without it\n");
	printf("        International mode (ni=1, EN 50067 M.3.5.7):\n");
	printf("          Requires cc= and opc= (per-message or --rds-paging-cc/opc).\n");
	printf("          Only alpha and vnum support NI. Tone and basic numeric do not.\n");
	printf("          MCC is 3 BCD digits (e.g. 255=Ukraine, 262=Germany, 208=France).\n");
	printf("          Recommended max alpha=78 chars, vnum=156 digits (vs 80/160 national).\n");
	printf("        International mode on a basic pager (EN 50067 M.2, roaming):\n");
	printf("          Basic paging has only intl15 and intlfunc as international\n");
	printf("          formats (M.2.1.6.5/6); cc must be the pager's home MCC.\n");
	printf("          The pager is set to the foreign PI country digit (--pi).\n");
	printf("          It ignores NI: ni=1 alpha shows I1I2I3OPC as two characters.\n");
	printf("          Tested pager: national types not shown in this mode. Example:\n");
	printf("          --pi D2E7 --rds-ecc E0, pager set to D, home MCC 255 (Ukraine):\n");
	printf("          echo '200078,intl15,cc=255,123456789012345' > %s\n", st->rds_paging_pipe_path);
	printf("        Message length limits (EN 50067):\n");
	printf("          numeric 18 digits, national alpha 80 chars, intl15 15 digits,\n");
	printf("          intlfunc 7 digits: longer messages are rejected.\n");
	printf("          vnum, functions and international alpha only have a recommended\n");
	printf("          maximum: longer messages are sent with a warning up to 10 times\n");
	printf("          that value and rejected beyond it. With battery saving a call must\n");
	printf("          fit the three interval windows of its address (about 90 groups).\n");
	printf("        Valid message characters (others are rejected):\n");
	printf("          numeric, numeric10, numeric18, vnum, intl15: digits 0-9 and space\n");
	printf("          (space is sent as hex A).\n");
	printf("          functions, intlfunc: hex digits 0-9 A-F (a-f too) and space.\n");
	printf("          alpha: any 8-bit character, see the pager charset; <0xCC> sends a raw byte.\n");
	printf("          tone: no message.\n");
	printf("        Hex escapes: <0xCC> in message sends raw byte 0xCC.\n");
	printf("        Examples:\n");
	printf("          echo '200078,tone,,' > %s\n", st->rds_paging_pipe_path);
	printf("          echo '200078,tone,tonetype=3 repeat=2,' > %s\n", st->rds_paging_pipe_path);
	printf("          echo '200078,numeric,,1234567890' > %s\n", st->rds_paging_pipe_path);
	printf("          echo '200078,alpha,,Hello World' > %s\n", st->rds_paging_pipe_path);
	printf("          echo '200078,alpha,repeat=3 interval=5,Hello, World!' > %s\n", st->rds_paging_pipe_path);
	printf("          echo '200078,alpha,ni=1 cc=255 opc=1,Intl msg' > %s\n", st->rds_paging_pipe_path);
	printf("          echo '200078,vnum,,31415926535' > %s\n", st->rds_paging_pipe_path);
	printf("          echo '200078,vnum,ni=1 cc=262 opc=3,0123456789' > %s\n", st->rds_paging_pipe_path);
	printf("    --rds-paging-fifo <path>\n");
	printf("        Path for the RDS paging named pipe (default %s).\n", RDS_PAGING_PIPE_DEFAULT);
	printf("    --rds-paging-cc <mcc>\n");
	printf("        MCC = Mobile Country Code, default for international paging (200-999).\n");
	printf("        Per ITU-T E.212. Used when ni=1 and no per-message cc= is given.\n");
	printf("        Examples: 255=Ukraine, 262=Germany, 208=France, 260=Poland.\n");
	printf("    --rds-paging-opc <opc>\n");
	printf("        OPC = Operator Code (0-15). Identifies the paging operator on this\n");
	printf("        channel. Broadcast in Group 1A for receiver channel locking.\n");
	printf("        0 = no enhanced paging (default, recommended unless multi-operator).\n");
	printf("        Also used as default OPC for international messages (ni=1).\n");
	printf("    --rds-paging-pac <pac>\n");
	printf("        PAC = Paging Area Code (0-63). Network-wide area filter broadcast\n");
	printf("        in Group 1A variant 2. Pagers outside this area ignore messages.\n");
	printf("        0 = all areas (default, recommended for single-transmitter setups).\n");
	printf("    --rds-ecc <hex> | list\n");
	printf("        ECC = Extended Country Code (hex 01-FF, EN 50067 Annex D), sent in\n");
	printf("        Group 1A variant 0. Together with the first digit of the PI it\n");
	printf("        identifies the country (e.g. PI Dxxx + ECC E0 = Germany). Required\n");
	printf("        with --rds-paging and --tx: paging pagers lock to the channel by\n");
	printf("        country (PI country digit and ECC, EN 50067 M.3.2.3).\n");
	printf("        'list' prints the ECC / PI country digit -> country mapping.\n");
	printf("    --rds-rx-paging off | auto | on\n");
	printf("        The receiver's paging decode (Groups 7A / 13A as Radio Paging), its\n");
	printf("        own setting: --rds-paging is the transmitter's. auto (default):\n");
	printf("        once the received station signals paging in Group 1A (RPC group\n");
	printf("        designation or OPC not 0; one error-free 1A or two in a row) and\n");
	printf("        no Group 3A assigns 7A / 13A to an ODA. on: always. off: never.\n");
	printf("    --rds-paging-13a\n");
	printf("        Enhanced paging address notification (EN 50067 M.3.4.1): one\n");
	printf("        Group 13A (25 notification bits) right after the first marker of\n");
	printf("        each interval. The bits flag pending messages for the sub groups\n");
	printf("        (address digits Z2Z3) of the pagers of that interval, so enhanced\n");
	printf("        pagers with a clear bit can go back to battery saving at once.\n");
	printf("    --rds-paging-battery-saving\n");
	printf("        For pagers that use battery saving (EN 50067 M.2.1.3). Each minute\n");
	printf("        has ten 6 s intervals I0..I9; a pager sleeps outside the interval of\n");
	printf("        the last digit of its address. With this option 1A carries the\n");
	printf("        interval sync bits and a call is only started inside the window of\n");
	printf("        its address: interval d and the two following (d = last digit), and\n");
	printf("        it must end inside the window. Other calls wait in the queue, so a\n");
	printf("        single call can be delayed up to 54 s. Clock-time (4A) is forced on\n");
	printf("        and the schedule is 4A, 1A, 0A (4 per second, PS) and 7A. Without this option\n");
	printf("        calls are sent at once, as for pagers that listen all the time.\n");
	printf("    --rds-paging-scan <from> <to>\n");
	printf("        Scan through the given paging address range (0-999999) with one\n");
	printf("        message per address. The message carries the 6-digit address, so\n");
	printf("        you can tell which address a pager responded to. Requires\n");
	printf("        --rds-paging; the RPC must cover the scanned group codes (default\n");
	printf("        RPC 4 covers 00-99). The group schedule is: 4A each minute, 1A at\n");
	printf("        the battery saving interval layout of EN 50067 M.2.1.3 (13 per 6 s\n");
	printf("        interval, 1A #1/#2 one second apart, interval sync bits in B1/B0),\n");
	printf("        type 0 groups two per second for PS (EN 50067 3.1.3 minimum when\n");
	printf("        capacity is needed for other applications) and 7A for the rest.\n");
	printf("        Clock-time (4A) is forced on. The FIFO stays usable.\n");
	printf("        Starts with the \"Paging\" RDS preset: PS \"PAGING\", PTY 0, TP 0,\n");
	printf("        no AF, LIC, PIN, RT or other services; PI from --pi, ECC from\n");
	printf("        --rds-ecc. 'f' still cycles through the other presets.\n");
	printf("    --rds-paging-scan-type numeric | alpha | tone\n");
	printf("        Message type for the scan (default numeric, 10 digit; alpha sends\n");
	printf("        the address as text; tone sends a tone-only page).\n");
	printf("        Groups per call: tone 1, numeric 2, alpha 2 if the range stays in one\n");
	printf("        group code (first two digits, e.g. 120000 129999: the pager shows\n");
	printf("        the last four digits), else alpha 3 (all six digits).\n");
	printf("    --rds-hexrds-file <filename>\n");
	printf("        Write received RDS groups to file in hexrds format.\n");
	printf("        Format: \"XXXX XXXX XXXX XXXX\" per line (---- for missing blocks).\n");
	printf("    --rds-bitstream-file <filename>\n");
	printf("        Write received RDS bitstream to file in binary format.\n");
	printf("        Raw bits packed MSB first, compatible with .rds files.\n");
	printf("    --rds-tx-hexrds-file <filename>\n");
	printf("        Transmit RDS groups from hexrds file (bypasses encoder).\n");
	printf("        Format: \"XXXX XXXX XXXX XXXX\" per line. Loops continuously.\n");
	printf("        Transmitted groups are logged using the decoder.\n");
	printf("    --rds-tx-bitstream-file <filename>\n");
	printf("        Transmit RDS bitstream from binary file (bypasses encoder).\n");
	printf("        Raw bits packed MSB first. Loops continuously.\n");
	printf("        Transmitted groups are logged using the decoder.\n");
	printf("    --rds-tmc-events <filename>\n");
	printf("        Load TMC event code descriptions from a semicolon-delimited CSV\n");
	printf("        (docs/rds/tmc_events.csv) for human-readable TMC event names in\n");
	printf("        the verbose log. Format: Code;Description;...\n");
	printf("        The file holds the 1552 events of the event list of ISO 14819-2.\n");
	printf("    --rds-tmc-locations <path>\n");
	printf("        Load TMC location descriptions for human-readable road names in\n");
	printf("        the verbose log. Accepts either:\n");
	printf("          - A standard ISO 14819-3 LCL directory with NAMES.DAT + ROADS.DAT\n");
	printf("            (produces 'A1 - road name' per LCD code)\n");
	printf("          - A plain CSV file: LCD;Name (e.g. converted from any national\n");
	printf("            NAMES.DAT)\n");
	printf("    --xdr-gtk-server <endpoint>\n");
	printf("        Enable XDR-GTK protocol server for RDS decoder output.\n");
	printf("        TCP: <ip>:<port> (e.g., 127.0.0.1:7373)\n");
	printf("        Serial: <device>,<speed>,<8N1>[,<flow>]\n");
	printf("    --xdr-gtk-password <password>\n");
	printf("        Set password for XDR-GTK TCP authentication (SHA1 challenge-response).\n");
	printf("        If not set, clients connect without a password.\n");
	printf("    --rdsspy-server <endpoint>\n");
	printf("        Enable RDS Spy protocol server for RDS decoder output.\n");
	printf("        TCP: <ip>:<port> (e.g., 127.0.0.1:7374)\n");
	printf("        Serial: <device>,<speed>,<8N1>[,<flow>]\n");
	printf("    --uecp-server <endpoint>\n");
	printf("        Enable UECP protocol server for RDS encoder control.\n");
	printf("        TCP: <ip>:<port> (e.g., 127.0.0.1:5001)\n");
	printf("        Serial: <device>,<speed>,<8N1>[,<flow>]\n");
	printf("    --asciig-server <endpoint>\n");
	printf("        Enable ASCII-G protocol server for RDS encoder control.\n");
	printf("        TCP: <ip>:<port> (e.g., 127.0.0.1:5002)\n");
	printf("        Serial: <device>,<speed>,<8N1>[,<flow>]\n");
	printf("    --rigctl-server <endpoint>\n");
	printf("        Enable hamlib-compatible rigctl server for remote control.\n");
	printf("        TCP: <ip>:<port> (e.g., 127.0.0.1:7356) or just <port>\n");
	printf("        Serial: <device>,<speed>,<8N1>[,<flow>]\n");
	printf("        Supports: f/F (freq), m/M (mode), l/L (levels), u/U (funcs)\n");
	printf("        Test with: rigctl -m 2 -r localhost:<port>\n");
	printf("    --rigctl-allowed-hosts <hosts>\n");
	printf("        Comma-separated list of allowed client IPs for rigctl.\n");
	printf("        If not set, all hosts are allowed.\n");
	printf("    --call-sign <WXXX>\n");
	printf("        Set RBDS Call Sign (e.g. WNYC) to automatically configure PI code.\n");
	printf("    --pi <HEX>\n");
	printf("        Set RDS PI code (hexadecimal), overriding preset or call sign.\n");
	printf("    --sca <67k|92k|Hz>[,<name>=<value>...]\n");
	printf("        An SCA subcarrier (FM, up to %d, each its own audio): TX from a sound card\n", SCA_MAX);
	printf("        (its left, right or both mixed), a WAV file (in a loop) or a tone; RX to\n");
	printf("        a sound card (left, right or both) and / or a WAV file. Subcarriers may\n");
	printf("        share a card (one on the left, one on the right); not the -a card. A\n");
	printf("        card name may have commas: tx-dev=hw:1,0,tx-ch=left. 0 dBFS = the rated\n");
	printf("        deviation, received at -6 dBFS. Its injection comes off the main programme; the\n");
	printf("        subcarriers are checked against --sca-standard. Live: rigctl\n");
	printf("        \\set_sca <n> <name> <value>, \\get_sca <n>, \\sca_status <n>. Settings:\n");
	settings_help(sca_settings, "      ");
	printf("    --sca-67k / --sca-92k\n");
	printf("        The same as --sca 67k / --sca 92k (67 kHz: +-6 kHz, +-4 kHz with RDS;\n");
	printf("        92 kHz: +-5 kHz; 10 %%).\n");
	printf("    --sca-set <n>.<name>=<value>[,<name>=<value>...]\n");
	printf("        Settings of the subcarrier that the --sca number <n> has started (the\n");
	printf("        first is 0, as in \\set_sca), read after all --sca: --sca-set 0.inj=8.\n");
	printf("        The config file keeps the changed settings of a subcarrier with it.\n");
	printf("        Without that subcarrier it is not used (a notice).\n");
	printf("    --sca-standard fcc|itu\n");
	printf("        fcc (default, 47 CFR 73.319): 20 .. 99 kHz mono / 53 .. 99 kHz stereo,\n");
	printf("        30 %% / 20 %% together, above 75 kHz 10 %%. itu (BS.450): 53 .. 76 kHz,\n");
	printf("        10 %% together.\n");
	printf("    --sca-overmod\n");
	printf("        FCC: the total may rise 0.5 %% per 1 %% of subcarrier injection, to\n");
	printf("        110 %% (47 CFR 73.1570(b)(2)). Off: the total stays at 100 %%.\n");
	printf("    --mpx-in <file>\n");
	printf("        FM broadcast RX from a multiplex file (the demodulated signal: stereo,\n");
	printf("        RDS, subcarriers) instead of an SDR: WAV, FLAC, a list, or raw samples\n");
	printf("        (--sdr-file-format f32, s16 ... and --sdr-samplerate). Read at its own\n");
	printf("        rate, which must hold the multiplex (a 92 kHz subcarrier: above 204 kHz).\n");
	printf("        --sdr-file-pace, --sdr-file-loop and --sdr-file-seconds apply. One station,\n");
	printf("        RX only; no noise squelch and no AFC (no I/Q). Soft mute off and the\n");
	printf("        stereo full unless given (the CNR's level is the file's).\n");
	printf("    --mpx-channel <n>\n");
	printf("        Its channel (1 ..; default 1). SDR# 'IQ' recordings of the multiplex: 2.\n");
	printf("    --mpx-scale <Hz>\n");
	printf("        The deviation a full scale sample stands for, in and out (default\n");
	printf("        75000: 1.0 = 100 %%). The pilot measured is logged: a check of it.\n");
	printf("    --write-rx-mpx <file>\n");
	printf("        The received multiplex into a file (after the discriminator; float WAV,\n");
	printf("        one channel, --mpx-scale). With --mpx-in: as read.\n");
	printf("    --write-tx-mpx <file>\n");
	printf("        The transmitted multiplex into a file (as the modulator takes it).\n");
	printf("    --mpx-rate <Hz>\n");
	printf("        The rate of those files (default the signal rate; 192000 is common).\n");
	control_print_help();
	printf("    --fast-math\n");
	printf("        Use fast math approximation for slow CPU / ARM based systems.\n");
	printf("    --channelizer-rate <rate>\n");
	printf("        IQ rate the SDR's channelizer delivers to the radio (Hz). Default: the lowest\n");
	printf("        SDR rate / 2^k that holds the signal, if the SDR rate is above the DSP rate.\n");
	printf("    --polyphase-resampler\n");
	printf("        Polyphase FIR resampler between the audio and the signal rate: flat to\n");
	printf("        15 kHz, 80 dB from half the audio rate on (default).\n");
	printf("    --linear-resampler\n");
	printf("        The older resampler instead: IIR low-pass (+3 dB at 10 kHz, 15 kHz\n");
	printf("        cut-off) and linear interpolation.\n");
	printf("    --limesdr\n");
	printf("        Auto-select several required options for LimeSDR\n");
	printf("    --limesdr-mini\n");
	printf("        Auto-select several required options for LimeSDR Mini\n");
	printf("    --afc\n");
	printf("        Enable AFC (Automatic Frequency Control) for mono FM.\n");
	printf("        Corrects frequency offset using DC measurement after FM demod.\n");
	printf("    --no-afc\n");
	printf("        No AFC (default), overrides --afc of the config file.\n");
	printf("    --afc-tc <ms>\n");
	printf("        AFC time constant in milliseconds (default 3000).\n");
	printf("        Larger values = slower but more stable tracking. After a start or a tune\n");
	printf("        the average begins short, so the first correction comes after 0.3 s.\n");
	printf("        The correction then stays until the carrier is 50 Hz away from it.\n");
	printf("    --afc-max <Hz>\n");
	printf("        Maximum AFC correction in Hz (default 5000).\n");
	printf("    --rx-stereo stereo | blend | highblend | mono\n");
	printf("        FM stereo reception (with -S), from the signal quality (the carrier-to-\n");
	printf("        noise ratio measured in the multiplex). stereo: full stereo whenever the\n");
	printf("        pilot is locked, no blend. blend: the stereo fades to mono as the signal\n");
	printf("        gets worse, full stereo from 22 dB, mono at 16 dB and below (--rx-blend).\n");
	printf("        highblend (default): the same, but the stereo above 3 kHz (most of the\n");
	printf("        audible hiss) goes faster, gone at 19 dB. mono: always mono. It starts\n");
	printf("        at full stereo when the pilot locks, then follows the CNR when it moves\n");
	printf("        more than 1 dB (--rx-blend-time). Also at run time: key 'o' (this\n");
	printf("        order), the web interface's iMS (on: highblend, off: blend) and its\n");
	printf("        mono button.\n");
	printf("    --rx-blend <stereo dB>,<mono dB>[,<above 3 kHz mono dB>]\n");
	printf("        The CNR of full stereo, of mono and (highblend) where the stereo above\n");
	printf("        3 kHz is gone (default 22,16,19). Measured audio SNR (A-weighted, 1 kHz\n");
	printf("        at 90 %% deviation): stereo about CNR + 15.5 dB, mono about CNR + 38 dB.\n");
	printf("    --rx-blend-time <to mono s>,<to stereo s>\n");
	printf("        The blend's time constants (default 2,5); above 3 kHz half of them.\n");
	printf("    --rx-soft-mute <dB> | off\n");
	printf("        FM reception: below a carrier-to-noise ratio of 15 dB the audio is\n");
	printf("        turned down by as much as the hiss rose (it stays at its level there),\n");
	printf("        near the FM threshold (10 dB, the clicks begin) by 6 dB, at most by\n");
	printf("        this much (default 20 dB; 0 or off: off). Down with a time constant\n");
	printf("        of 120 ms, up with 500 ms (as the TEF668X).\n");
	printf("        Also at run time: key 'u' (on / off).\n");
	wave_rec_print_help();
	logging_print_help();
	sdr_config_print_help();
}

#define	OPT_FAST_MATH		1007
#define	OPT_RDS			1008
#define	OPT_RDS2		1009
#define	OPT_SCA_67K		1010
#define	OPT_SCA_92K		1011
#define	OPT_RDS_DEBUG		1012
#define	OPT_RDS_VERBOSE		1013
#define	OPT_CHANNELIZER		1014
#define	OPT_CHANNELIZER_RATE	1015
#define OPT_LIMESDR		1100
#define OPT_LIMESDR_MINI	1101
#define OPT_CALL_SIGN		1102
#define OPT_PI			1103
#define OPT_POLYPHASE		1104
#define OPT_RBDS		1105
#define OPT_RDS_PAGING		1106
#define OPT_RDS_HEXRDS_FILE	1107
#define OPT_RDS_BITSTREAM_FILE	1108
#define OPT_AFC			1118
#define OPT_AFC_TC		1119
#define OPT_AFC_MAX		1120
#define OPT_XDR_GTK_SERVER	1109
#define OPT_RDSSPY_SERVER	1110
#define OPT_UECP_SERVER		1111
#define OPT_ASCIIG_SERVER	1112
#define OPT_XDR_GTK_PASSWORD	1113
#define OPT_RIGCTL_SERVER	1114
#define OPT_RIGCTL_ALLOWED	1115
#define OPT_RDS_TX_HEXRDS_FILE	1116
#define OPT_RDS_TX_BITSTREAM_FILE 1117
#define OPT_RDS_TMC_EVENTS	1126
#define OPT_RDS_TMC_LOCATIONS	1127
#define OPT_RDS_PAGING_FIFO	1121
#define OPT_RDS_PAGING_CC	1122
#define OPT_RDS_PAGING_OPC	1123
#define OPT_RDS_PAGING_PAC	1124
#define OPT_FM_COMPANDOR	1125
#define OPT_RDS_PAGING_SCAN	1128
#define OPT_RDS_PAGING_SCAN_TYPE 1129
#define OPT_RDS_PAGING_BATTERY	1130
#define OPT_RDS_ECC		1131
#define OPT_RDS_PAGING_13A	1132
#define OPT_RDS_RX_PAGING	1133
#define OPT_LINEAR_RESAMPLER	1134
#define OPT_REC_SPLIT_TIME	1135
#define OPT_REC_SPLIT_SIZE	1136
#define OPT_REC_SPLIT_ALIGN	1137
#define OPT_NO_SPACE_CHECK	1138
#define OPT_READ_SKIP_BAD	1139
#define OPT_OVERWRITE		1141
#define OPT_READ_CHANNELS	1143
#define OPT_WRITE_CHANNELS	1144
#define OPT_RX_SOFT_MUTE	1142
#define OPT_RX_STEREO		1140
#define OPT_RX_BLEND		1145
#define OPT_RX_BLEND_TIME	1146
#define OPT_TX_TEST_SIGNAL	1147
#define OPT_TX_SUBAUDIBLE	1148
#define OPT_RX_SUBAUDIBLE	1149
#define OPT_CTCSS		1150
#define OPT_DCS			1151
#define OPT_TX_ALWAYS		1152
#define OPT_TX_CONTROL		1153
#define OPT_TX_PLAY		1154
#define OPT_TX_SCHEDULE		1155
#define OPT_RX_RECORD		1156
#define OPT_AUDIO_LEVEL		1157
#define OPT_RX_SQUELCH		1158
#define OPT_SQUELCH		1159
#define OPT_RX_AM_SQUELCH	1160
#define OPT_AM_POSITIVE_PEAK	1161
#define OPT_SCA			1162
#define OPT_SCA_STANDARD	1163
#define OPT_SCA_OVERMOD		1164
#define OPT_MPX_IN		1165
#define OPT_MPX_CHANNEL		1166
#define OPT_MPX_SCALE		1167
#define OPT_WRITE_RX_MPX	1168
#define OPT_WRITE_TX_MPX	1169
#define OPT_MPX_RATE		1170
#define OPT_CONTROL		1171
#define OPT_NO_AFC		1172
#define OPT_RX_EMPHASIS		1173
#define OPT_RDS_SET		1174
#define OPT_SCA_SET		1175

/* The station kinds (the modulation) an option belongs to
 * (docs/RADIO-STATIONS.md): a default (config file, before the first -f)
 * applies only to the stations of its kinds, after a station's -f an option
 * of other kinds is refused. PROCESS: process-wide, wherever it stands (the
 * --sdr-* options are not in the table, they are process-wide too). */
#define KIND_FM		1
#define KIND_AM		2	/* DSB */
#define KIND_USB	4
#define KIND_LSB	8
#define KIND_ALL	(KIND_FM | KIND_AM | KIND_USB | KIND_LSB)
#define KIND_PROCESS	0

static const char *kind_names[] = { "fm", "am", "usb", "lsb" };

static struct {
	int short_option;
	const char *name;
	int params;
	int kinds;
} opt_table[128];
static int opt_table_num;

static void opt(int short_option, const char *long_option, int parameter_count, int kinds)
{
	option_add(short_option, long_option, parameter_count);
	if (opt_table_num == (int)(sizeof(opt_table) / sizeof(*opt_table))) {
		fprintf(stderr, "Option table full, please fix!\n");
		abort();
	}
	opt_table[opt_table_num].short_option = short_option;
	opt_table[opt_table_num].name = long_option;
	opt_table[opt_table_num].params = parameter_count;
	opt_table[opt_table_num].kinds = kinds;
	opt_table_num++;
}

/* the option's entry, -1 if it is not in the table (--sdr-*) */
static int opt_find(int short_option)
{
	int i;

	for (i = 0; i < opt_table_num; i++)
		if (opt_table[i].short_option == short_option)
			return i;
	return -1;
}

static int modulation_kind(enum modulation modulation)
{
	switch (modulation) {
	case MODULATION_FM:
		return KIND_FM;
	case MODULATION_AM_DSB:
		return KIND_AM;
	case MODULATION_AM_USB:
		return KIND_USB;
	case MODULATION_AM_LSB:
		return KIND_LSB;
	default:
		return 0;
	}
}

static void add_options(void)
{
	opt('h', "help", 0, KIND_PROCESS);
	opt('v', "verbose", 1, KIND_PROCESS);
	opt('f', "frequency", 1, KIND_ALL);
	opt('s', "samplerate", 1, KIND_ALL);
	opt('r', "tx-wave-file", 1, KIND_ALL);
	opt(OPT_TX_TEST_SIGNAL, "tx-test-signal", 0, KIND_ALL);
	opt(OPT_TX_SUBAUDIBLE, "tx-subaudible", 1, KIND_FM);
	opt(OPT_RX_SUBAUDIBLE, "rx-subaudible", 1, KIND_FM);
	opt(OPT_CTCSS, "ctcss", 1, KIND_FM);
	opt(OPT_DCS, "dcs", 1, KIND_FM);
	opt(OPT_TX_ALWAYS, "tx-always", 0, KIND_ALL);
	opt(OPT_TX_CONTROL, "tx-control", 1, KIND_ALL);
	opt(OPT_TX_PLAY, "tx-play", 1, KIND_ALL);
	opt(OPT_TX_SCHEDULE, "tx-schedule", 1, KIND_ALL);
	opt(OPT_RX_RECORD, "rx-record", 1, KIND_FM);
	opt(OPT_AUDIO_LEVEL, "audio-level", 1, KIND_ALL);
	opt(OPT_RX_SQUELCH, "rx-squelch", 1, KIND_FM);
	opt(OPT_SQUELCH, "squelch", 1, KIND_FM | KIND_AM);
	opt(OPT_RX_AM_SQUELCH, "rx-am-squelch", 1, KIND_AM);
	opt(OPT_AM_POSITIVE_PEAK, "am-positive-peak", 1, KIND_AM);
	opt('w', "rx-wave-file", 1, KIND_ALL);
	opt('a', "audio-device", 1, KIND_ALL);
	opt('M', "modulation", 1, KIND_ALL);
	opt('R', "rx", 0, KIND_ALL);
	opt('T', "tx", 0, KIND_ALL);
	opt('B', "bandwidth", 1, KIND_ALL);
	opt('D', "deviation", 1, KIND_FM);
	opt('I', "modulation-index", 1, KIND_AM);
	opt('C', "compandor", 0, KIND_AM);
	opt(OPT_FM_COMPANDOR, "fm-compandor", 0, KIND_FM);
	opt('E', "emphasis", 1, KIND_FM);
	opt('V', "volume", 1, KIND_ALL);
	opt('S', "stereo", 0, KIND_FM);
	opt(OPT_RDS, "rds", 0, KIND_FM);
	opt(OPT_RDS2, "rds2", 0, KIND_FM);
	opt(OPT_RDS_SET, "rds-set", 1, KIND_FM);
	opt(OPT_RDS_DEBUG, "rds-debug", 0, KIND_FM);
	opt(OPT_RDS_VERBOSE, "rds-verbose", 0, KIND_FM);
	opt(OPT_SCA_67K, "sca-67k", 0, KIND_FM);
	opt(OPT_SCA_92K, "sca-92k", 0, KIND_FM);
	opt(OPT_SCA, "sca", 1, KIND_FM);
	opt(OPT_SCA_SET, "sca-set", 1, KIND_FM);
	opt(OPT_SCA_STANDARD, "sca-standard", 1, KIND_FM);
	opt(OPT_SCA_OVERMOD, "sca-overmod", 0, KIND_FM);
	opt(OPT_MPX_IN, "mpx-in", 1, KIND_PROCESS);
	opt(OPT_MPX_CHANNEL, "mpx-channel", 1, KIND_PROCESS);
	opt(OPT_MPX_SCALE, "mpx-scale", 1, KIND_PROCESS);
	opt(OPT_WRITE_RX_MPX, "write-rx-mpx", 1, KIND_PROCESS);
	opt(OPT_WRITE_TX_MPX, "write-tx-mpx", 1, KIND_PROCESS);
	opt(OPT_MPX_RATE, "mpx-rate", 1, KIND_PROCESS);
	opt(OPT_FAST_MATH, "fast-math", 0, KIND_PROCESS);
	opt(OPT_CONTROL, "control", 1, KIND_PROCESS);
	opt(OPT_CHANNELIZER_RATE, "channelizer-rate", 1, KIND_ALL);
	opt(OPT_LIMESDR, "limesdr", 0, KIND_PROCESS);
	opt(OPT_LIMESDR_MINI, "limesdr-mini", 0, KIND_PROCESS);
	opt(OPT_CALL_SIGN, "call-sign", 1, KIND_FM);
	opt(OPT_PI, "pi", 1, KIND_FM);
	opt(OPT_POLYPHASE, "polyphase-resampler", 0, KIND_ALL);
	opt(OPT_LINEAR_RESAMPLER, "linear-resampler", 0, KIND_ALL);
	opt(OPT_RBDS, "rbds", 0, KIND_FM);
	opt(OPT_RDS_PAGING, "rds-paging", 1, KIND_FM);
	opt(OPT_RDS_PAGING_FIFO, "rds-paging-fifo", 1, KIND_FM);
	opt(OPT_RDS_PAGING_CC, "rds-paging-cc", 1, KIND_FM);
	opt(OPT_RDS_PAGING_OPC, "rds-paging-opc", 1, KIND_FM);
	opt(OPT_RDS_PAGING_PAC, "rds-paging-pac", 1, KIND_FM);
	opt(OPT_RDS_PAGING_BATTERY, "rds-paging-battery-saving", 0, KIND_FM);
	opt(OPT_RDS_ECC, "rds-ecc", 1, KIND_FM);
	opt(OPT_RDS_PAGING_13A, "rds-paging-13a", 0, KIND_FM);
	opt(OPT_RDS_RX_PAGING, "rds-rx-paging", 1, KIND_FM);
	opt(OPT_RDS_PAGING_SCAN, "rds-paging-scan", 2, KIND_FM);
	opt(OPT_RDS_PAGING_SCAN_TYPE, "rds-paging-scan-type", 1, KIND_FM);
	opt(OPT_RDS_HEXRDS_FILE, "rds-hexrds-file", 1, KIND_FM);
	opt(OPT_RDS_BITSTREAM_FILE, "rds-bitstream-file", 1, KIND_FM);
	opt(OPT_RDS_TX_HEXRDS_FILE, "rds-tx-hexrds-file", 1, KIND_FM);
	opt(OPT_RDS_TX_BITSTREAM_FILE, "rds-tx-bitstream-file", 1, KIND_FM);
	opt(OPT_RDS_TMC_EVENTS, "rds-tmc-events", 1, KIND_FM);
	opt(OPT_RDS_TMC_LOCATIONS, "rds-tmc-locations", 1, KIND_FM);
	/* the RDS servers (XDR-GTK too: it turns RDS on) */
	opt(OPT_XDR_GTK_SERVER, "xdr-gtk-server", 1, KIND_FM);
	opt(OPT_RDSSPY_SERVER, "rdsspy-server", 1, KIND_FM);
	opt(OPT_UECP_SERVER, "uecp-server", 1, KIND_FM);
	opt(OPT_ASCIIG_SERVER, "asciig-server", 1, KIND_FM);
	opt(OPT_XDR_GTK_PASSWORD, "xdr-gtk-password", 1, KIND_FM);
	opt(OPT_RIGCTL_SERVER, "rigctl-server", 1, KIND_ALL);
	opt(OPT_RIGCTL_ALLOWED, "rigctl-allowed-hosts", 1, KIND_ALL);
	opt(OPT_AFC, "afc", 0, KIND_FM);
	opt(OPT_NO_AFC, "no-afc", 0, KIND_FM);
	opt(OPT_RX_EMPHASIS, "rx-emphasis", 1, KIND_FM);
	opt(OPT_AFC_TC, "afc-tc", 1, KIND_FM);
	opt(OPT_AFC_MAX, "afc-max", 1, KIND_FM);
	opt(OPT_RX_STEREO, "rx-stereo", 1, KIND_FM);
	opt(OPT_RX_BLEND, "rx-blend", 1, KIND_FM);
	opt(OPT_RX_BLEND_TIME, "rx-blend-time", 1, KIND_FM);
	opt(OPT_RX_SOFT_MUTE, "rx-soft-mute", 1, KIND_FM);
	opt(OPT_REC_SPLIT_TIME, "rec-split-time", 1, KIND_PROCESS);
	opt(OPT_REC_SPLIT_SIZE, "rec-split-size", 1, KIND_PROCESS);
	opt(OPT_REC_SPLIT_ALIGN, "rec-split-align", 0, KIND_PROCESS);
	opt(OPT_NO_SPACE_CHECK, "no-space-check", 0, KIND_PROCESS);
	opt(OPT_READ_SKIP_BAD, "read-skip-bad", 0, KIND_PROCESS);
	opt(OPT_OVERWRITE, "overwrite", 0, KIND_PROCESS);
	opt(OPT_READ_CHANNELS, "read-channels", 1, KIND_PROCESS);
	opt(OPT_WRITE_CHANNELS, "write-channels", 1, KIND_PROCESS);
        sdr_config_add_options();
}

/* the station options given on the command line, for the kind check */
static void station_option_given(station_t *s, int short_option)
{
	int i = opt_find(short_option);

	if (i < 0 || opt_table[i].kinds == KIND_PROCESS)
		return;
	if (s->num_given == (int)(sizeof(s->given) / sizeof(*s->given))) {
		fprintf(stderr, "More than %d options for one station, please fix!\n", s->num_given);
		abort();
	}
	s->given[s->num_given++] = short_option;
}

/* After the options: a station option of another kind given for this
 * station (after its -f, or on the command line without -f) is refused;
 * the settings of the other kinds are the initial ones again (a default of
 * another kind does not apply to this station). The settings each kind's
 * options set, checked against handle_options(). */
static int station_kind_options(station_t *s, const station_t *p)
{
	int kind = modulation_kind(s->modulation), i, k, j;
	char kinds[32];

	if (!kind)
		return 0;	/* no modulation: said later */
	for (j = 0; j < s->num_given; j++) {
		i = opt_find(s->given[j]);
		if (opt_table[i].kinds & kind)
			continue;
		kinds[0] = '\0';
		for (k = 0; k < 4; k++) {
			if (!(opt_table[i].kinds & (1 << k)))
				continue;
			if (kinds[0])
				strcat(kinds, ", ");
			strcat(kinds, kind_names[k]);
		}
		for (k = 0; !(kind & (1 << k)); k++)
			;
		fprintf(stderr, "Option '--%s' is for stations with modulation %s, this station is %s, use '-h' for help!\n", opt_table[i].name, kinds, kind_names[k]);
		return -EINVAL;
	}
	if (!(kind & KIND_FM)) {
		/* -D -E --fm-compandor -S --rds* --sca* --call-sign --pi --rbds
		 * --rds-paging* --rds-ecc --rds-*-file --rds-tmc-* the RDS
		 * servers --afc* */
		s->deviation = p->deviation;
		s->time_constant_us = p->time_constant_us;
		s->fm_compandor = p->fm_compandor;
		s->stereo = p->stereo;
		s->rds = p->rds;
		s->rds2 = p->rds2;
		s->rds_debug = p->rds_debug;
		s->rds_verbose = p->rds_verbose;
		s->rds_force_rbds = p->rds_force_rbds;
		memcpy(s->radio_opts.sca, p->radio_opts.sca, sizeof(s->radio_opts.sca));
		memcpy(s->radio_opts.sca_dev_given, p->radio_opts.sca_dev_given, sizeof(s->radio_opts.sca_dev_given));
		s->radio_opts.sca_n = p->radio_opts.sca_n;
		memcpy(s->sca_set, p->sca_set, sizeof(s->sca_set));
		s->sca_set_n = p->sca_set_n;
		s->radio_opts.sca_std = p->radio_opts.sca_std;
		s->radio_opts.sca_overmod = p->radio_opts.sca_overmod;
		s->radio_opts.rds_callsign = p->radio_opts.rds_callsign;
		s->rds_pi_opt = p->rds_pi_opt;
		s->radio_opts.rds_pi = p->radio_opts.rds_pi;
		s->rds_paging = p->rds_paging;
		s->rds_paging_rpc = p->rds_paging_rpc;
		s->rds_paging_pipe_path = p->rds_paging_pipe_path;
		s->rds_paging_cc = p->rds_paging_cc;
		s->rds_paging_opc = p->rds_paging_opc;
		s->rds_paging_pac = p->rds_paging_pac;
		s->rds_paging_battery = p->rds_paging_battery;
		s->rds_paging_13a = p->rds_paging_13a;
		s->rds_ecc = p->rds_ecc;
		s->rds_paging_scan = p->rds_paging_scan;
		s->rds_paging_scan_from = p->rds_paging_scan_from;
		s->rds_paging_scan_to = p->rds_paging_scan_to;
		s->radio_opts.rds_paging_preset = p->radio_opts.rds_paging_preset;
		s->radio_opts.rds_rx_paging = p->radio_opts.rds_rx_paging;
		s->radio_opts.rx_stereo_mode = p->radio_opts.rx_stereo_mode;
		s->radio_opts.rx_soft_mute_db = p->radio_opts.rx_soft_mute_db;
		s->radio_opts.rx_blend_stereo = p->radio_opts.rx_blend_stereo;
		s->radio_opts.rx_blend_mono = p->radio_opts.rx_blend_mono;
		s->radio_opts.rx_blend_hf_mono = p->radio_opts.rx_blend_hf_mono;
		s->radio_opts.rx_blend_attack_s = p->radio_opts.rx_blend_attack_s;
		s->radio_opts.rx_blend_release_s = p->radio_opts.rx_blend_release_s;
		s->radio_opts.tx_test_signal = p->radio_opts.tx_test_signal;
		s->radio_opts.tx_subaud = p->radio_opts.tx_subaud;
		s->radio_opts.tx_subaud_level_given = p->radio_opts.tx_subaud_level_given;
		s->radio_opts.rx_subaud = p->radio_opts.rx_subaud;
		s->rds_paging_scan_type = p->rds_paging_scan_type;
		s->rds_hexrds_file = p->rds_hexrds_file;
		s->rds_bitstream_file = p->rds_bitstream_file;
		s->rds_tx_hexrds_file = p->rds_tx_hexrds_file;
		s->rds_tx_bitstream_file = p->rds_tx_bitstream_file;
		s->rds_tmc_events_file = p->rds_tmc_events_file;
		s->rds_tmc_locations_path = p->rds_tmc_locations_path;
		s->xdr_gtk_server = p->xdr_gtk_server;
		s->xdr_gtk_password = p->xdr_gtk_password;
		s->rdsspy_server = p->rdsspy_server;
		s->uecp_server = p->uecp_server;
		s->asciig_server = p->asciig_server;
		memcpy(s->rds_set, p->rds_set, sizeof(s->rds_set));
		s->rds_set_n = p->rds_set_n;
		s->use_afc = p->use_afc;
		s->rx_time_constant_us = p->rx_time_constant_us;
		s->afc_tc_ms = p->afc_tc_ms;
		s->afc_max_hz = p->afc_max_hz;
	}
	if (!(kind & KIND_AM)) {
		/* -I -C */
		s->modulation_index = p->modulation_index;
		s->am_compandor = p->am_compandor;
	}
	return 0;
}

/* a notice of a setting's value (clamped, warned, refused) on the command line */
static void option_notice(const char *text)
{
	fprintf(stderr, "%s\n", text);
}

/* --sca-set <n>.<name>=<value>...: into the subcarriers of the station, in the order given */
static int station_sca_set(station_t *s)
{
	const char *text, *list, *bad;
	char *end;
	sca_cfg_t c;
	long n;
	int i;

	for (i = 0; i < s->sca_set_n; i++) {
		text = s->sca_set[i];
		n = strtol(text, &end, 10);
		if (end == text || *end != '.' || n < 0 || n >= SCA_MAX) {
			fprintf(stderr, "--sca-set '%s': <n>.<name>=<value>, n 0 .. %d, use '-h' for help!\n", text, SCA_MAX - 1);
			return -EINVAL;
		}
		if (n >= s->radio_opts.sca_n) {
			LOGP(DRADIO, LOGL_NOTICE, "--sca-set '%s' is not used: the station has %d subcarrier(s)\n", text, s->radio_opts.sca_n);
			continue;
		}
		list = end + 1;
		c = s->radio_opts.sca[n];
		bad = NULL;
		if (settings_parse_list(sca_settings, &c, list, option_notice) < 0)
			return -EINVAL;
		if (sca_cfg_check(&c, &bad) < 0) {
			fprintf(stderr, "--sca-set %s: %s is not valid\n", text, bad ? bad : "a setting");
			return -EINVAL;
		}
		s->radio_opts.sca[n] = c;
		for (const char *p = list - 1; p; p = strchr(p + 1, ','))
			if (!strncasecmp(p + 1, "dev=", 4))
				s->radio_opts.sca_dev_given[n] = 1;
	}
	return 0;
}

static int handle_options(int short_option, int argi, char **argv);

/* A line of the config file for one station ("station <n> <option> [<value>]"), kept until that
 * station is made */
typedef struct station_line {
	int station;		/* from 1 */
	int short_option;
	char *args[2];
} station_line_t;

static station_line_t *station_lines;
static int station_lines_n;
static int station_lines_read;	/* they are handled now */

static int station_line_keep(int station, int short_option, int argi, char **argv)
{
	int i = opt_find(short_option), k;
	station_line_t *line;

	if (station > STATIONS_MAX) {
		fprintf(stderr, "Config file: 'station %d': there are at most %d stations, use '-h' for help!\n", station, STATIONS_MAX);
		return -EINVAL;
	}
	if (i < 0 || short_option == 'f' || opt_table[i].kinds == KIND_PROCESS) {
		fprintf(stderr, "Config file: 'station %d %s': only the options of a station (not -f, not those of the program and of the SDR), use '-h' for help!\n",
			station, (i < 0) ? "<SDR option>" : opt_table[i].name);
		return -EINVAL;
	}
	line = realloc(station_lines, (station_lines_n + 1) * sizeof(*line));
	if (!line) {
		fprintf(stderr, "No mem!\n");
		abort();
	}
	station_lines = line;
	line += station_lines_n++;
	line->station = station;
	line->short_option = short_option;
	for (k = 0; k < 2; k++)
		line->args[k] = (k < opt_table[i].params) ? argv[argi + k] : argv[0];
	return 1;
}

/* The lines of a station into the station that st points at. They are defaults of that station: no
 * option of them counts as given on the command line. */
static int station_lines_apply(int station)
{
	int from_command_line = options_from_command_line, i, rc = 1;

	options_from_command_line = 0;
	station_lines_read = 1;
	for (i = 0; i < station_lines_n && rc > 0; i++) {
		if (station_lines[i].station == station)
			rc = handle_options(station_lines[i].short_option, 0, station_lines[i].args);
	}
	station_lines_read = 0;
	options_from_command_line = from_command_line;
	return rc;
}

/* After the command line: the lines of stations that were not started are named, all are dropped */
static void station_lines_end(void)
{
	int i, told = 0;

	for (i = 0; i < station_lines_n; i++) {
		if (station_lines[i].station <= num_stations || (told & (1 << station_lines[i].station)))
			continue;
		told |= 1 << station_lines[i].station;
		LOGP(DRADIO, LOGL_NOTICE, "Config file: the lines of station %d are not used, %d station(s) started\n", station_lines[i].station, num_stations);
	}
	free(station_lines);
	station_lines = NULL;
	station_lines_n = 0;
}

static int handle_options(int short_option, int argi, char **argv)
{
	int rc;

	if (options_scope() && !station_lines_read)
		return station_line_keep(options_scope(), short_option, argi, argv);
	if (options_from_command_line && short_option != 'f')
		station_option_given(st, short_option);

	switch (short_option) {
	case 'h':
		print_help(argv[0]);
		return 0;
	case 'v':
		rc = parse_logging_opt(argv[argi]);
		if (rc > 0)
			return 0;
		if (rc < 0)
			return rc;
		break;
	case 'f':
		/* in the config file: the default frequency */
		if (options_from_command_line) {
			if (num_stations == STATIONS_MAX) {
				fprintf(stderr, "More than %d stations ('-f'), use '-h' for help!\n", STATIONS_MAX);
				return -EINVAL;
			}
			stations[num_stations] = station_default;
			stations[num_stations].num_given = 0;	/* the defaults' are not the station's */
			stations[num_stations].tx_wave_source = NULL;	/* a -r of the station replaces the default's */
			st = &stations[num_stations++];
			options_command_scope(num_stations);
			rc = station_lines_apply(num_stations);
			if (rc <= 0)
				return rc;
		}
		st->frequency = atof(argv[argi]);
		break;
	case 's':
		st->dsp_samplerate = atof(argv[argi]);
		sdr_config->samplerate_given = 1;
		break;
	case 'r':
		/* more than once: a list; the command line replaces the config file's */
		st->tx_wave_file = wave_name_option(st->tx_wave_file, argv, argi, &st->tx_wave_source);
		break;
	case OPT_TX_TEST_SIGNAL:
		st->radio_opts.tx_test_signal = 1;
		break;
	case OPT_TX_SUBAUDIBLE:
		if (settings_parse_list(subaud_enc_settings, &st->radio_opts.tx_subaud, argv[argi], option_notice) < 0)
			return -EINVAL;
		if (strstr(argv[argi], "level="))
			st->radio_opts.tx_subaud_level_given = 1;
		break;
	case OPT_RX_SUBAUDIBLE:
		if (settings_parse_list(subaud_dec_settings, &st->radio_opts.rx_subaud, argv[argi], option_notice) < 0)
			return -EINVAL;
		break;
	case OPT_CTCSS:
	{
		/* both ways: the tone sent and the squelch */
		char list[96];

		snprintf(list, sizeof(list), "mode=ctcss,ctcss=%s", argv[argi]);
		if (settings_parse_list(subaud_enc_settings, &st->radio_opts.tx_subaud, list, option_notice) < 0
		 || settings_parse_list(subaud_dec_settings, &st->radio_opts.rx_subaud, list, NULL) < 0)
			return -EINVAL;
		break;
	}
	case OPT_DCS:
	{
		/* both ways; a trailing i / n: the sense (inverted / normal) */
		char code[16], list[96];
		size_t l;
		int inv = 0;

		snprintf(code, sizeof(code), "%s", argv[argi]);
		l = strlen(code);
		if (l && (code[l - 1] == 'i' || code[l - 1] == 'I' || code[l - 1] == 'n' || code[l - 1] == 'N')) {
			inv = (code[l - 1] == 'i' || code[l - 1] == 'I');
			code[l - 1] = '\0';
		}
		snprintf(list, sizeof(list), "mode=dcs,dcs=%s,dcs-sense=%s", code, inv ? "b" : "a");
		if (settings_parse_list(subaud_enc_settings, &st->radio_opts.tx_subaud, list, option_notice) < 0
		 || settings_parse_list(subaud_dec_settings, &st->radio_opts.rx_subaud, list, NULL) < 0)
			return -EINVAL;
		break;
	}
	case OPT_TX_ALWAYS:
		st->radio_opts.tx_ctl.always = 1;
		break;
	case OPT_RX_SQUELCH:
		if (settings_parse_list(fmsql_settings, &st->radio_opts.rx_sql, argv[argi], option_notice) < 0)
			return -EINVAL;
		break;
	case OPT_SQUELCH:
	{
		/* off, or the opening SINAD (closing 3 dB below) */
		char list[96];

		if (!strcasecmp(argv[argi], "off"))
			snprintf(list, sizeof(list), "mode=off");
		else
			snprintf(list, sizeof(list), "mode=noise,close=0,open=%s,close=%.1f", argv[argi],
				 (atof(argv[argi]) > 3.0) ? atof(argv[argi]) - 3.0 : 0.0);
		if (settings_parse_list(fmsql_settings, &st->radio_opts.rx_sql, list, option_notice) < 0)
			return -EINVAL;
		/* AM: the carrier squelch at this carrier-to-noise (the mode named carrier) */
		if (!strcasecmp(argv[argi], "off"))
			snprintf(list, sizeof(list), "mode=off");
		else
			snprintf(list, sizeof(list), "mode=carrier,close=0,open=%s,close=%.1f", argv[argi],
				 (atof(argv[argi]) > 3.0) ? atof(argv[argi]) - 3.0 : 0.0);
		if (settings_parse_list(amsql_settings, &st->radio_opts.rx_amsql, list, option_notice) < 0)
			return -EINVAL;
		break;
	}
	case OPT_RX_AM_SQUELCH:
		if (settings_parse_list(amsql_settings, &st->radio_opts.rx_amsql, argv[argi], option_notice) < 0)
			return -EINVAL;
		break;
	case OPT_AUDIO_LEVEL:
		if (!strcasecmp(argv[argi], "auto"))
			st->radio_opts.audio_level = RADIO_LEVEL_AUTO;
		else if (!strcasecmp(argv[argi], "two-way"))
			st->radio_opts.audio_level = RADIO_LEVEL_TWO_WAY;
		else if (!strcasecmp(argv[argi], "full-scale"))
			st->radio_opts.audio_level = RADIO_LEVEL_FULL_SCALE;
		else if (!strcasecmp(argv[argi], "am-broadcast"))
			st->radio_opts.audio_level = RADIO_LEVEL_AM_BROADCAST;
		else {
			fprintf(stderr, "--audio-level: auto, two-way, am-broadcast or full-scale\n");
			return -EINVAL;
		}
		break;
	case OPT_AM_POSITIVE_PEAK:
		st->radio_opts.am_positive_peak = atof(argv[argi]);
		if (st->radio_opts.am_positive_peak < 100.0 || st->radio_opts.am_positive_peak > 125.0) {
			fprintf(stderr, "--am-positive-peak: 100 .. 125 (%%; 125: US, 47 CFR 73.1570)\n");
			return -EINVAL;
		}
		break;
	case OPT_TX_CONTROL:
		if (settings_parse_list(txctl_settings, &st->radio_opts.tx_ctl, argv[argi], option_notice) < 0)
			return -EINVAL;
		break;
	case OPT_TX_PLAY:
	case OPT_TX_SCHEDULE:
	{
		/* queued at the start, in the order given (checked then: the rate, the time) */
		char text[TXCTL_NAME_MAX + 64];

		if (st->radio_opts.tx_start_n == RADIO_TX_START_MAX) {
			fprintf(stderr, "More than %d --tx-play / --tx-schedule\n", RADIO_TX_START_MAX);
			return -EINVAL;
		}
		snprintf(text, sizeof(text), "%s %s", (short_option == OPT_TX_PLAY) ? "play" : "schedule", argv[argi]);
		st->radio_opts.tx_start[st->radio_opts.tx_start_n++] = options_strdup(text);
		break;
	}
	case OPT_RX_RECORD:
	{
		/* "on" / "off" first (alone or before the settings), or the settings */
		char list[512];
		const char *comma = strchr(argv[argi], ',');
		size_t first = comma ? (size_t)(comma - argv[argi]) : strlen(argv[argi]);

		if (!memchr(argv[argi], '=', first))
			snprintf(list, sizeof(list), "on=%s", argv[argi]);
		else
			snprintf(list, sizeof(list), "%s", argv[argi]);
		if (settings_parse_list(msgrec_settings, &st->radio_opts.rx_rec, list, option_notice) < 0)
			return -EINVAL;
		break;
	}
	case 'w':
		st->rx_wave_file = options_strdup(argv[argi]);
		break;
	case 'a':
		st->tx_audiodev = options_strdup(argv[argi]);
		st->rx_audiodev = options_strdup(argv[argi]);
		break;
	case 'M':
		if (!strcasecmp(argv[argi], "fm"))
			st->modulation = MODULATION_FM;
		else
		if (!strcasecmp(argv[argi], "am"))
			st->modulation = MODULATION_AM_DSB;
		else
		if (!strcasecmp(argv[argi], "usb"))
			st->modulation = MODULATION_AM_USB;
		else
		if (!strcasecmp(argv[argi], "lsb"))
			st->modulation = MODULATION_AM_LSB;
		else
		{
			fprintf(stderr, "Invalid modulation option, use '-h' for help!\n");
			return -EINVAL;
		}
		break;
	case 'R':
		st->rx = 1;
		break;
	case 'T':
		st->tx = 1;
		break;
	case 'B':
		st->bandwidth = atof(argv[argi]);
		break;
	case 'D':
		st->deviation = atof(argv[argi]);
		break;
	case 'I':
		st->modulation_index = atof(argv[argi]);
		if (st->modulation_index < 0.0 || st->modulation_index > 1.0) {
			fprintf(stderr, "Invalid modulation index, use '-h' for help!\n");
			return -EINVAL;
		}
		break;
	case 'C':
		st->am_compandor = 1;
		break;
	case OPT_FM_COMPANDOR:
		st->fm_compandor = 1;
		break;
	case 'E':
		st->time_constant_us = atof(argv[argi]);
		break;
	case 'V':
		st->volume = atof(argv[argi]);
		break;
	case 'S':
		st->stereo = 1;
		break;
	case OPT_RDS:
		st->rds = 1;
		break;
	case OPT_RDS2:
		st->rds2 = 1;
		break;
	case OPT_RDS_SET:
		if (st->rds_set_n == RDS_SET_MAX) {
			fprintf(stderr, "--rds-set: at most %d times\n", RDS_SET_MAX);
			return -EINVAL;
		}
		st->rds_set[st->rds_set_n++] = options_strdup(argv[argi]);
		break;
	case OPT_RDS_DEBUG:
		st->rds_debug = 1;
		break;
	case OPT_RDS_VERBOSE:
		st->rds_verbose = 1;
		break;
	case OPT_RBDS:
		st->rds_force_rbds = 1;
		break;
	case OPT_SCA_67K:
	case OPT_SCA_92K:
	case OPT_SCA:
	{
		/* <67k|92k|Hz>[,<name>=<value>...]: the defaults for the frequency, then the settings */
		char head[32];
		const char *text = (short_option == OPT_SCA_67K) ? "67k" : (short_option == OPT_SCA_92K) ? "92k" : argv[argi];
		const char *comma = strchr(text, ',');
		size_t hl = comma ? (size_t)(comma - text) : strlen(text);
		sca_cfg_t *c;
		const char *bad = NULL;
		double hz;

		if (st->radio_opts.sca_n == SCA_MAX) {
			fprintf(stderr, "--sca: at most %d subcarriers\n", SCA_MAX);
			return -EINVAL;
		}
		if (hl >= sizeof(head)) {
			fprintf(stderr, "--sca: '%s': the frequency first (67k, 92k or Hz)\n", text);
			return -EINVAL;
		}
		memcpy(head, text, hl);
		head[hl] = '\0';
		if (sca_parse_freq(head, &hz) < 0) {
			fprintf(stderr, "--sca: '%s' is not a frequency (67k, 92k or Hz)\n", head);
			return -EINVAL;
		}
		c = &st->radio_opts.sca[st->radio_opts.sca_n];
		sca_cfg_defaults(c, hz);
		if (comma && comma[1] && settings_parse_list(sca_settings, c, comma + 1, option_notice) < 0)
			return -EINVAL;
		if (sca_cfg_check(c, &bad) < 0) {
			fprintf(stderr, "--sca %s: %s is not valid\n", head, bad ? bad : "a setting");
			return -EINVAL;
		}
		/* dev= among the settings (not tx-dev= / rx-dev=) */
		st->radio_opts.sca_dev_given[st->radio_opts.sca_n] = 0;
		for (const char *p = comma; p; p = strchr(p + 1, ','))
			if (!strncasecmp(p + 1, "dev=", 4))
				st->radio_opts.sca_dev_given[st->radio_opts.sca_n] = 1;
		st->radio_opts.sca_n++;
		break;
	}
	case OPT_SCA_SET:
		if (st->sca_set_n == SCA_SET_MAX) {
			fprintf(stderr, "--sca-set: at most %d times\n", SCA_SET_MAX);
			return -EINVAL;
		}
		st->sca_set[st->sca_set_n++] = options_strdup(argv[argi]);
		break;
	case OPT_SCA_STANDARD:
		if (!strcasecmp(argv[argi], "fcc"))
			st->radio_opts.sca_std = SCA_STD_FCC;
		else if (!strcasecmp(argv[argi], "itu"))
			st->radio_opts.sca_std = SCA_STD_ITU;
		else {
			fprintf(stderr, "--sca-standard: fcc or itu\n");
			return -EINVAL;
		}
		break;
	case OPT_SCA_OVERMOD:
		st->radio_opts.sca_overmod = 1;
		break;
	case OPT_MPX_IN:
		mpx_in_file = options_strdup(argv[argi]);
		break;
	case OPT_MPX_CHANNEL:
		mpx_channel = atoi(argv[argi]);
		if (mpx_channel < 1 || mpx_channel > 8) {
			fprintf(stderr, "--mpx-channel: 1 .. 8\n");
			return -EINVAL;
		}
		break;
	case OPT_MPX_SCALE:
		mpx_scale = atof(argv[argi]);
		if (!(mpx_scale >= 1000.0 && mpx_scale <= 1000000.0)) {
			fprintf(stderr, "--mpx-scale: the deviation of full scale, 1000 .. 1000000 Hz\n");
			return -EINVAL;
		}
		break;
	case OPT_WRITE_RX_MPX:
		mpx_rx_out = options_strdup(argv[argi]);
		break;
	case OPT_WRITE_TX_MPX:
		mpx_tx_out = options_strdup(argv[argi]);
		break;
	case OPT_MPX_RATE:
		mpx_rate = atoi(argv[argi]);
		if (mpx_rate < 32000 || mpx_rate > 2000000) {
			fprintf(stderr, "--mpx-rate: 32000 .. 2000000 Hz\n");
			return -EINVAL;
		}
		break;
	case OPT_CONTROL:
		control_where_asked = options_strdup(argv[argi]);
		break;
	case OPT_FAST_MATH:
		fast_math = 1;
		break;
	case OPT_CHANNELIZER_RATE:
		st->channelizer_rate = atoi(argv[argi]);
		break;
	case OPT_CALL_SIGN:
		st->radio_opts.rds_callsign = options_strdup(argv[argi]);
		break;
	case OPT_PI:
		st->rds_pi_opt = (uint16_t)strtoul(argv[argi], NULL, 16);
		st->radio_opts.rds_pi = st->rds_pi_opt;
		break;
	case OPT_POLYPHASE:
		st->use_polyphase = 1;
		break;
	case OPT_LINEAR_RESAMPLER:
		st->use_polyphase = 0;
		break;
	case OPT_REC_SPLIT_TIME:
		if (wave_rec_option(WAVE_REC_OPT_SPLIT_TIME, argv[argi]) < 0)
			return -EINVAL;
		break;
	case OPT_REC_SPLIT_SIZE:
		if (wave_rec_option(WAVE_REC_OPT_SPLIT_SIZE, argv[argi]) < 0)
			return -EINVAL;
		break;
	case OPT_REC_SPLIT_ALIGN:
		wave_rec_option(WAVE_REC_OPT_SPLIT_ALIGN, NULL);
		break;
	case OPT_NO_SPACE_CHECK:
		wave_rec_option(WAVE_REC_OPT_NO_SPACE_CHECK, NULL);
		break;
	case OPT_OVERWRITE:
		wave_rec_option(WAVE_REC_OPT_OVERWRITE, NULL);
		break;
	case OPT_READ_CHANNELS:
		if (wave_rec_option(WAVE_REC_OPT_READ_CHANNELS, argv[argi]) < 0)
			return -EINVAL;
		break;
	case OPT_WRITE_CHANNELS:
		if (wave_rec_option(WAVE_REC_OPT_WRITE_CHANNELS, argv[argi]) < 0)
			return -EINVAL;
		break;
	case OPT_READ_SKIP_BAD:
		wave_rec_option(WAVE_REC_OPT_READ_SKIP_BAD, NULL);
		break;
	case OPT_RDS_PAGING:
		st->rds_paging = 1;
		st->rds = 1;  /* auto-enable RDS */
		{
			int rpc_val = atoi(argv[argi]);
			if (rpc_val < 0 || rpc_val > 31) {
				fprintf(stderr, "Invalid RPC value %d (must be 0-31), use '-h' for help!\n", rpc_val);
				return -EINVAL;
			}
			st->rds_paging_rpc = rpc_val;
		}
		break;
	case OPT_RDS_PAGING_FIFO:
		st->rds_paging_pipe_path = argv[argi];
		break;
	case OPT_RDS_PAGING_CC:
		st->rds_paging_cc = (uint16_t)atoi(argv[argi]);
		if (!mcc_valid(st->rds_paging_cc)) {
			const char *cname = mcc_name(st->rds_paging_cc);
			if (!cname) {
				fprintf(stderr, "Invalid E.212 MCC %d (must be 200-999), use '-h' for help!\n", st->rds_paging_cc);
				return -EINVAL;
			}
		}
		{
			const char *cname = mcc_name(st->rds_paging_cc);
			fprintf(stderr, "RDS Paging: international MCC=%d (%s)\n",
				st->rds_paging_cc, cname ? cname : "unknown");
		}
		break;
	case OPT_RDS_PAGING_OPC:
		st->rds_paging_opc = (uint8_t)atoi(argv[argi]);
		if (st->rds_paging_opc > 15) {
			fprintf(stderr, "Invalid OPC %d (must be 0-15), use '-h' for help!\n", st->rds_paging_opc);
			return -EINVAL;
		}
		break;
	case OPT_RDS_PAGING_PAC:
		st->rds_paging_pac = (uint8_t)atoi(argv[argi]);
		if (st->rds_paging_pac > 63) {
			fprintf(stderr, "Invalid PAC %d (must be 0-63), use '-h' for help!\n", st->rds_paging_pac);
			return -EINVAL;
		}
		break;
	case OPT_RDS_PAGING_BATTERY:
		st->rds_paging_battery = 1;
		break;
	case OPT_RDS_PAGING_13A:
		st->rds_paging_13a = 1;
		break;
	case OPT_RDS_RX_PAGING:
		if (!strcasecmp(argv[argi], "off"))
			st->radio_opts.rds_rx_paging = RDS_RX_PAGING_OFF;
		else if (!strcasecmp(argv[argi], "auto"))
			st->radio_opts.rds_rx_paging = RDS_RX_PAGING_AUTO;
		else if (!strcasecmp(argv[argi], "on"))
			st->radio_opts.rds_rx_paging = RDS_RX_PAGING_ON;
		else {
			fprintf(stderr, "Invalid --rds-rx-paging '%s' (off, auto or on), use '-h' for help!\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_RDS_ECC: {
		const char *a = argv[argi];
		char *end;
		unsigned long v;

		if (!strcasecmp(a, "list")) {
			rds_ecc_table_print(stdout);
			exit(0);
		}
		v = strtoul(a, &end, 16);
		if (*a == '\0' || *end != '\0' || v < 0x01 || v > 0xff) {
			fprintf(stderr, "Invalid ECC '%s' (hex 01-FF or 'list'), use '-h' for help!\n", a);
			return -EINVAL;
		}
		st->rds_ecc = (uint8_t)v;
		st->rds = 1;  /* auto-enable RDS */
		break;
	}
	case OPT_RDS_PAGING_SCAN: {
		long from = atol(argv[argi++]);
		long to = atol(argv[argi++]);

		if (from < 0 || to < from || to > RDS_PAGING_ADDR_MAX) {
			fprintf(stderr, "Invalid paging scan range %ld-%ld (must be 0-%d, from <= to), use '-h' for help!\n",
				from, to, RDS_PAGING_ADDR_MAX);
			return -EINVAL;
		}
		st->rds_paging_scan = 1;
		st->rds_paging_scan_from = from;
		st->rds_paging_scan_to = to;
		st->radio_opts.rds_paging_preset = 1;
		break;
	}
	case OPT_RDS_PAGING_SCAN_TYPE:
		if (!strcasecmp(argv[argi], "numeric"))
			st->rds_paging_scan_type = RDS_PAGING_NUM10;
		else if (!strcasecmp(argv[argi], "alpha"))
			st->rds_paging_scan_type = RDS_PAGING_ALPHA;
		else if (!strcasecmp(argv[argi], "tone"))
			st->rds_paging_scan_type = RDS_PAGING_TONE;
		else {
			fprintf(stderr, "Invalid paging scan type '%s' (numeric, alpha or tone), use '-h' for help!\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_RDS_HEXRDS_FILE:
		st->rds_hexrds_file = options_strdup(argv[argi]);
		st->rds = 1;  /* auto-enable RDS */
		break;
	case OPT_RDS_BITSTREAM_FILE:
		st->rds_bitstream_file = options_strdup(argv[argi]);
		st->rds = 1;  /* auto-enable RDS */
		break;
	case OPT_RDS_TX_HEXRDS_FILE:
		st->rds_tx_hexrds_file = options_strdup(argv[argi]);
		st->rds = 1;  /* auto-enable RDS */
		break;
	case OPT_RDS_TX_BITSTREAM_FILE:
		st->rds_tx_bitstream_file = options_strdup(argv[argi]);
		st->rds = 1;  /* auto-enable RDS */
		break;
	case OPT_RDS_TMC_EVENTS:
		st->rds_tmc_events_file = options_strdup(argv[argi]);
		break;
	case OPT_RDS_TMC_LOCATIONS:
		st->rds_tmc_locations_path = options_strdup(argv[argi]);
		break;
	case OPT_XDR_GTK_SERVER:
		st->xdr_gtk_server = options_strdup(argv[argi]);
		st->rds = 1;  /* auto-enable RDS */
		break;
	case OPT_XDR_GTK_PASSWORD:
		st->xdr_gtk_password = options_strdup(argv[argi]);
		break;
	case OPT_RIGCTL_SERVER:
		st->rigctl_server_endpoint = options_strdup(argv[argi]);
		break;
	case OPT_RIGCTL_ALLOWED:
		st->rigctl_allowed_hosts = options_strdup(argv[argi]);
		break;
	case OPT_RDSSPY_SERVER:
		st->rdsspy_server = options_strdup(argv[argi]);
		st->rds = 1;  /* auto-enable RDS */
		break;
	case OPT_UECP_SERVER:
		st->uecp_server = options_strdup(argv[argi]);
		st->rds = 1;  /* auto-enable RDS */
		break;
	case OPT_ASCIIG_SERVER:
		st->asciig_server = options_strdup(argv[argi]);
		st->rds = 1;  /* auto-enable RDS */
		break;
	case OPT_LIMESDR:
		{
			char *argv_lime[] = { argv[0],
				"--sdr-soapy",
				"--sdr-device-args", "driver=lime",
				"--sdr-rx-antenna", "LNAL",
				"--sdr-rx-gain", "50",
				"--sdr-tx-gain", "50",
				"--sdr-samplerate", "5000000",
				"--sdr-bandwidth", "15000000",
			};
			int argc_lime = sizeof(argv_lime) / sizeof (*argv_lime);
			return options_command_line(argc_lime, argv_lime, handle_options);
		}
	case OPT_LIMESDR_MINI:
		{
			char *argv_lime[] = { argv[0],
				"--sdr-soapy",
				"--sdr-device-args", "driver=lime",
				"--sdr-rx-antenna", "LNAW",
				"--sdr-tx-antenna", "BAND2",
				"--sdr-rx-gain", "50",
				"--sdr-tx-gain", "50",
				"--sdr-samplerate", "5000000",
				"--sdr-bandwidth", "15000000",
			};
			int argc_lime = sizeof(argv_lime) / sizeof (*argv_lime);
			return options_command_line(argc_lime, argv_lime, handle_options);
		}
	case OPT_AFC:
	case OPT_NO_AFC:
		st->use_afc = (short_option == OPT_AFC);
		break;
	case OPT_RX_EMPHASIS:
	{
		char *end;
		double us = strtod(argv[argi], &end);

		if (end == argv[argi] || *end || !(us >= 0.0 && us <= 1000.0)) {
			fprintf(stderr, "--rx-emphasis: 0 .. 1000 us, not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		st->rx_time_constant_us = us;
		break;
	}
	case OPT_AFC_TC:
		st->afc_tc_ms = atof(argv[argi]);
		if (st->afc_tc_ms < 10.0) st->afc_tc_ms = 10.0;
		if (st->afc_tc_ms > 10000.0) st->afc_tc_ms = 10000.0;
		break;
	case OPT_RX_STEREO:
		if (!strcasecmp(argv[argi], "stereo"))
			st->radio_opts.rx_stereo_mode = RX_STEREO_FULL;
		else if (!strcasecmp(argv[argi], "blend"))
			st->radio_opts.rx_stereo_mode = RX_STEREO_BLEND;
		else if (!strcasecmp(argv[argi], "highblend"))
			st->radio_opts.rx_stereo_mode = RX_STEREO_AUTO;
		else if (!strcasecmp(argv[argi], "mono"))
			st->radio_opts.rx_stereo_mode = RX_STEREO_MONO;
		else {
			fprintf(stderr, "--rx-stereo: stereo, blend, highblend or mono, not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		rx_stereo_given = 1;
		break;
	case OPT_RX_BLEND:
	{
		double v[3];
		int n;

		v[2] = NAN;
		n = sscanf(argv[argi], "%lf,%lf,%lf", &v[0], &v[1], &v[2]);
		if (n == 2)
			v[2] = (v[0] + v[1]) / 2.0;	/* between, as the defaults */
		if (n < 2 || v[0] <= v[1] || v[0] > 80.0 || v[1] < 0.0 || v[2] < v[1] || v[2] > v[0]) {
			fprintf(stderr, "--rx-blend: <stereo dB>,<mono dB>[,<above 3 kHz mono dB>], stereo above mono, the third between, not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		st->radio_opts.rx_blend_stereo = v[0];
		st->radio_opts.rx_blend_mono = v[1];
		st->radio_opts.rx_blend_hf_mono = v[2];
		break;
	}
	case OPT_RX_BLEND_TIME:
	{
		double a, r;

		if (sscanf(argv[argi], "%lf,%lf", &a, &r) != 2 || a < 0.01 || a > 60.0 || r < 0.01 || r > 60.0) {
			fprintf(stderr, "--rx-blend-time: <to mono s>,<to stereo s>, 0.01 .. 60, not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		st->radio_opts.rx_blend_attack_s = a;
		st->radio_opts.rx_blend_release_s = r;
		break;
	}
	case OPT_RX_SOFT_MUTE:
	{
		char *end;
		double db = strtod(argv[argi], &end);
		if (!strcasecmp(argv[argi], "off"))
			db = 0.0;
		else if (end == argv[argi] || *end || db < 0.0 || db > 60.0) {
			fprintf(stderr, "--rx-soft-mute: the most it turns down, 0 .. 60 dB (0 or off: off), not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		st->radio_opts.rx_soft_mute_db = db;
		rx_soft_mute_given = 1;
		break;
	}
	case OPT_AFC_MAX:
		st->afc_max_hz = atof(argv[argi]);
		if (st->afc_max_hz < 100.0) st->afc_max_hz = 100.0;
		if (st->afc_max_hz > 50000.0) st->afc_max_hz = 50000.0;
		break;
	default:
		return sdr_config_handle_options(short_option, argi, argv);
	}

	return 1;
}

static void paging_pipe_handler(station_t *s)
{
	rds_tx_app_t *app = &s->radio.rds_tx_app;
	char *buf = s->paging_buf;
	int buf_len = s->paging_buf_len;
	int rc, i, start;
	int space = sizeof(s->paging_buf) - buf_len;

	if (s->paging_pipe_fd < 0)
		return;

	rc = read(s->paging_pipe_fd, buf + buf_len, space);
	if (rc > 0) {
		buf_len += rc;

		/* Overflow handling */
		if (buf_len == (int)sizeof(s->paging_buf)) {
			int has_newline = 0;
			for (i = 0; i < buf_len; i++) {
				if (buf[i] == '\r' || buf[i] == '\n') {
					has_newline = 1;
					break;
				}
			}
			if (!has_newline) {
				LOGP(DRADIO, LOGL_ERROR, "RDS paging pipe: buffer overflow, discarding!\n");
				s->paging_buf_len = 0;
				return;
			}
		}

		/* Process all complete lines */
		start = 0;
		for (i = 0; i < buf_len; i++) {
			if (buf[i] == '\r' || buf[i] == '\n') {
				buf[i] = '\0';
				if (i > start)
					rds_page_line(app, buf + start);
				start = i + 1;
			}
		}

		/* Retain any partial line */
		if (start > 0 && start < buf_len) {
			memmove(buf, buf + start, buf_len - start);
			buf_len -= start;
		} else if (start >= buf_len) {
			buf_len = 0;
		}
		s->paging_buf_len = buf_len;
	}
}

/* The signal level for the XDR client (dBf = dBm + 120). FM: the channel's
 * power (time domain, dBFS) plus an offset set once, at the first known CNR:
 * the noise (power - CNR) taken as thermal noise in 200 kHz with an 8 dB
 * noise figure (-113 dBm). Relative values are exact; the absolute value is
 * an estimate, too low where the antenna noise is above that (it is here).
 * Before: the spectral meter's signal over a noise floor measured partly in
 * the channel filter's stop band (101.5 MHz: "46.5 dBf" for a 21 dB CNR).
 * Not FM: the spectral meter as before. */
static double station_level_dbf(station_t *s)
{
	double p = signal_meter_get_raw_dbfs(s->meter), cnr = s->radio.rx_cnr.cnr_db;

	if (s->radio.modulation != MODULATION_FM)
		return signal_meter_get_level_dbf(s->meter);
	if (p <= SIGNAL_METER_NO_VALUE + 1.0)
		return SIGNAL_METER_NO_VALUE;
	if (!s->level_cal_set) {
		if (cnr < 0.0)
			return SIGNAL_METER_NO_VALUE;
		s->level_cal = (-174.0 + 10.0 * log10(200e3) + 8.0) - (p - cnr);
		s->level_cal_set = 1;
		LOGP(DRADIO, LOGL_INFO, "Signal level: 0 dBFS = %.1f dBm (estimated from the noise at CNR %.1f dB)\n", s->level_cal, cnr);
	}
	return p + s->level_cal + 120.0;
}

/* The files of received and of sent RDS groups and the traffic message tables of a station */
static void station_init_rds_files(station_t *s)
{
	int rc;

	/* Set up RDS file output if requested */
	if (s->rds_hexrds_file) {
		rc = rds_rx_app_set_hexrds_file(&s->radio.rds_app, s->rds_hexrds_file);
		if (rc < 0) {
			station_eprintf("Failed to open hexrds output file, exitting!\n");
			exit(EXIT_FAILURE);
		}
	}
	if (s->rds_bitstream_file) {
		rc = rds_rx_app_set_bitstream_file(&s->radio.rds_app, s->rds_bitstream_file);
		if (rc < 0) {
			station_eprintf("Failed to open bitstream output file, exitting!\n");
			exit(EXIT_FAILURE);
		}
	}

	/* Load optional TMC event description table (docs/rds/tmc_events.csv).
	 * When loaded, the RDS 8A decoder logs human-readable event names. */
	if (s->rds_tmc_events_file) {
		if (rds_tmc_load_events(s->rds_tmc_events_file) < 0)
			station_eprintf("Warning: failed to load TMC events from '%s'\n",
			        s->rds_tmc_events_file);
	}

	/* Load optional TMC location table (ISO 14819-3 LCL directory or CSV).
	 * When loaded, the RDS 8A decoder logs human-readable road names. */
	if (s->rds_tmc_locations_path) {
		if (rds_tmc_load_locations(s->rds_tmc_locations_path) < 0)
			station_eprintf("Warning: failed to load TMC locations from '%s'\n",
			        s->rds_tmc_locations_path);
	}

	/* Set up RDS TX file input if requested (bypasses encoder) */
	if (s->rds_tx_hexrds_file && s->rds_tx_bitstream_file) {
		station_eprintf("Cannot use both --rds-tx-hexrds-file and --rds-tx-bitstream-file\n");
		exit(EXIT_FAILURE);
	}
	if (s->rds_tx_hexrds_file) {
		if (!s->tx) {
			station_eprintf("Warning: --rds-tx-hexrds-file requires --tx mode\n");
		}
		/* the TX monitor logs what the file sends */
		rds_tx_app_monitor(&s->radio.rds_tx_app, s->rds_debug, s->rds_verbose);
		rc = rds_enc_set_tx_hexrds_file(&s->radio.rds_enc, s->rds_tx_hexrds_file);
		if (rc < 0) {
			station_eprintf("Failed to open TX hexrds input file, exitting!\n");
			exit(EXIT_FAILURE);
		}
	}
	if (s->rds_tx_bitstream_file) {
		if (!s->tx) {
			station_eprintf("Warning: --rds-tx-bitstream-file requires --tx mode\n");
		}
		rds_tx_app_monitor(&s->radio.rds_tx_app, s->rds_debug, s->rds_verbose);
		rc = rds_enc_set_tx_bitstream_file(&s->radio.rds_enc, s->rds_tx_bitstream_file);
		if (rc < 0) {
			station_eprintf("Failed to open TX bitstream input file, exitting!\n");
			exit(EXIT_FAILURE);
		}
	}
}

/* The paging of a station: its settings, the pipe for messages, the address scan */
static void station_init_paging(station_t *s)
{
	int rc;

	/* Enable RDS paging if requested */
	if (s->rds_paging) {
		rds_enc_paging_set_enabled(&s->radio.rds_enc, 1);
		rds_enc_paging_set_rpc(&s->radio.rds_enc, s->rds_paging_rpc);
		rds_enc_paging_set_opc(&s->radio.rds_enc, s->rds_paging_opc);
		rds_enc_paging_set_pac(&s->radio.rds_enc, s->rds_paging_pac);
		/* International paging defaults (EN 50067 M.3.5.7) */
		rds_enc_paging_set_cc(&s->radio.rds_enc, s->rds_paging_cc);
		if (s->rds_paging_battery)
			rds_enc_paging_set_battery_saving(&s->radio.rds_enc, 1);
		if (s->rds_paging_13a)
			rds_enc_paging_set_13a_notify(&s->radio.rds_enc, 1);
		/* Create named pipe for paging commands */
		rc = 0;
		if (s->rds_paging_pipe_path == rds_paging_pipe_default)
			rc = control_private_path(s->paging_pipe_own, sizeof(s->paging_pipe_own), RDS_PAGING_PIPE_NAME);
		if (rc < 0) {
			errno = -rc;
		} else {
			if (s->rds_paging_pipe_path == rds_paging_pipe_default)
				s->rds_paging_pipe_path = s->paging_pipe_own;
			unlink(s->rds_paging_pipe_path);
			rc = mkfifo(s->rds_paging_pipe_path, (s->rds_paging_pipe_path == s->paging_pipe_own) ? 0600 : 0666);
		}
		if (rc < 0) {
			station_eprintf("Failed to create paging FIFO '%s': %s\n",
				s->rds_paging_pipe_path, strerror(errno));
		} else {
			s->paging_pipe_made = 1;
			s->paging_pipe_fd = open(s->rds_paging_pipe_path, O_RDWR | O_NONBLOCK);
			if (s->paging_pipe_fd < 0)
				station_eprintf("Failed to open paging FIFO '%s': %s\n",
					s->rds_paging_pipe_path, strerror(errno));
			else {
				char rpc_buf[80];
				station_printf("RDS Paging enabled: %s, OPC=%d%s, PAC=%d%s",
				       rds_paging_rpc_desc(s->rds_paging_rpc, rpc_buf, sizeof(rpc_buf)),
				       s->rds_paging_opc,
				       s->rds_paging_opc ? "" : " (no enhanced paging)",
				       s->rds_paging_pac,
				       s->rds_paging_pac ? "" : " (all areas)");
				if (s->rds_paging_cc) {
					const char *cname = mcc_name(s->rds_paging_cc);
					printf(", intl MCC=%d (%s)",
					       s->rds_paging_cc, cname ? cname : "unknown");
				}
				printf(", pipe: %s\n", s->rds_paging_pipe_path);
			}
		}
	}

	if (s->rds_paging_scan) {
		if (!s->rds_paging) {
			station_eprintf("--rds-paging-scan requires --rds-paging, use '-h' for help!\n");
			exit(EXIT_FAILURE);
		}
		if (!s->tx) {
			station_eprintf("--rds-paging-scan requires --tx, use '-h' for help!\n");
			exit(EXIT_FAILURE);
		}
		rc = rds_tx_app_paging_scan_start(&s->radio.rds_tx_app, s->rds_paging_scan_from, s->rds_paging_scan_to,
						  (enum rds_paging_msg_type)s->rds_paging_scan_type);
		if (rc < 0) {
			station_eprintf("Failed to start paging scan\n");
			exit(EXIT_FAILURE);
		}
		station_printf("RDS Paging scan: addresses %06u-%06u\n",
		       (unsigned)s->rds_paging_scan_from, (unsigned)s->rds_paging_scan_to);
	}
}

/* The RDS remote control servers of a station. Returns -1 when one cannot be started */
static int station_init_rds_servers(station_t *s)
{
	int rc;

	/* RX-only servers: XDR-GTK and RDS-Spy */
	if (s->xdr_gtk_server) {
		if (!s->rx)
			station_eprintf("Warning: --xdr-gtk-server is for RX mode (use with --rx)\n");
		rc = rds_server_init(&s->xdr_srv, s->xdr_gtk_server, RDS_PROTO_XDR_GTK, NULL);
		if (rc < 0) {
			station_eprintf("Failed to initialize XDR-GTK server\n");
			return -1;
		}
		if (s->xdr_gtk_password)
			rds_server_set_password(&s->xdr_srv, s->xdr_gtk_password);
		s->xdr_srv.freq_khz = (int)(s->frequency / 1000.0);
		/* The client is told the de-emphasis: 0 = 50 µs, 1 = 75 µs */
		if (s->time_constant_us == 50.0)
			rds_server_set_deemphasis(&s->xdr_srv, 0);
		else if (s->time_constant_us == 75.0)
			rds_server_set_deemphasis(&s->xdr_srv, 1);
		s->xdr_enabled = 1;
		station_printf("XDR-GTK protocol server enabled: %s%s\n",
		       s->xdr_gtk_server, s->xdr_gtk_password ? " (password protected)" : "");
	}

	if (s->rdsspy_server) {
		if (!s->rx)
			station_eprintf("Warning: --rdsspy-server is for RX mode (use with --rx)\n");
		rc = rds_server_init(&s->rdsspy_srv, s->rdsspy_server, RDS_PROTO_RDSSPY, NULL);
		if (rc < 0) {
			station_eprintf("Failed to initialize RDS Spy server\n");
			return -1;
		}
		s->rdsspy_enabled = 1;
		station_printf("RDS Spy protocol server enabled: %s\n", s->rdsspy_server);
	}

	/* TX-only servers: UECP and ASCII-G */
	if (s->uecp_server) {
		if (!s->tx)
			station_eprintf("Warning: --uecp-server is for TX mode (use with --tx)\n");
		rc = rds_server_init(&s->uecp_srv, s->uecp_server, RDS_PROTO_UECP, &s->radio.rds_enc);
		if (rc < 0) {
			station_eprintf("Failed to initialize UECP server\n");
			return -1;
		}
		s->uecp_enabled = 1;
		station_printf("UECP protocol server enabled: %s\n", s->uecp_server);
	}

	if (s->asciig_server) {
		if (!s->tx)
			station_eprintf("Warning: --asciig-server is for TX mode (use with --tx)\n");
		rc = rds_server_init(&s->asciig_srv, s->asciig_server, RDS_PROTO_ASCII_G, &s->radio.rds_enc);
		if (rc < 0) {
			station_eprintf("Failed to initialize ASCII-G server\n");
			return -1;
		}
		s->asciig_srv.freq_khz = (int)(s->frequency / 1000.0);
		s->asciig_enabled = 1;
		station_printf("ASCII-G protocol server enabled: %s\n", s->asciig_server);
	}

	return 0;
}

/* The rig control server of a station. Returns -1 when it cannot be started */
static int station_init_rigctl(station_t *s)
{
	int rc;

	if (s->rigctl_server_endpoint) {
		rc = rigctl_server_init(&s->rigctl_srv, s->rigctl_server_endpoint, s->rigctl_allowed_hosts);
		if (rc < 0) {
			station_eprintf("Failed to initialize rigctl server\n");
			return -1;
		}
		rigctl_server_set_mode_flags(&s->rigctl_srv, s->tx, s->rx);
		/* the SDR is not open yet: its ranges are not known, the offsets are */
		rigctl_sdr_caps_t offsets = { .rx_upconverter = sdr_config->rx_upconverter, .tx_upconverter = sdr_config->tx_upconverter };
		rigctl_server_set_sdr_caps(&s->rigctl_srv, &offsets);
		rigctl_server_set_frequency(&s->rigctl_srv, s->frequency + sdr_config->rx_upconverter, s->frequency + sdr_config->tx_upconverter);
		rigctl_server_set_modulation(&s->rigctl_srv, s->modulation, (int)s->radio.rf_bandwidth, s->deviation, s->modulation_index);
		rigctl_server_set_flags(&s->rigctl_srv, s->stereo, s->rds);
		rigctl_server_set_radio(&s->rigctl_srv, &s->radio);
		rigctl_server_set_meter(&s->rigctl_srv, s->meter);

		/* Set up callbacks */
		rigctl_callbacks_t rigctl_cb = {
			.set_rx_freq = rigctl_set_rx_freq,
			.set_tx_freq = rigctl_set_tx_freq,
			.get_rx_freq = rigctl_get_rx_freq,
			.get_tx_freq = rigctl_get_tx_freq,
			.arg = s
		};
		rigctl_server_set_callbacks(&s->rigctl_srv, &rigctl_cb);
		s->rigctl_enabled = 1;
		station_printf("Rigctl server enabled: %s\n", s->rigctl_server_endpoint);
	}

	return 0;
}

/* Start a station after the options and the SDR configuration: its radio,
 * meter, RDS files, paging, protocol servers and buffer. s->iq_rate is set.
 * The SDR is not open yet. Returns < 0 on error (the caller
 * calls station_exit()); bad options exit. */
static int station_init(station_t *s)
{
	int rc;

	/* now we have buffer size and sample rate
	 * buffer size is proportional to INPUT sample rate (SDR rate)
	 */
	s->buffer_size = s->iq_rate * dsp_buffer / 1000;

	s->radio_opts.polyphase = s->use_polyphase;
	/* its RDS encoder / decoder by its own directions, not the SDR's mode */
	s->radio_opts.tx = s->tx;
	s->radio_opts.rx = s->rx;
	/* rpitx sends each IQ sample's phase step: one station's FM is exact at the rate its
	 * deviation and multiplex need (radio_init()); several stations on rpitx are its two-carrier
	 * approximation and keep the IQ band's rule */
	s->radio_opts.tx_frequency_only = s->tx && num_stations <= 1 && sdr_config && (sdr_config->rpitx || sdr_config->tx_rpitx);

	rc = radio_init(&s->radio, s->buffer_size, s->iq_rate, s->frequency, s->tx_wave_file, s->rx_wave_file, (s->tx) ? s->tx_audiodev : NULL, (s->rx) ? s->rx_audiodev : NULL, s->modulation, s->bandwidth, s->deviation, s->modulation_index, s->time_constant_us, s->volume, s->stereo, s->rds, s->rds2, s->rds_debug, s->rds_verbose, s->am_compandor, s->fm_compandor, s->rds_force_rbds, &s->radio_opts);
	if (rc < 0) {
		station_eprintf("Failed to initialize radio with given options, exitting!\n");
		exit(1);
	}
	if (s->stereo && isfinite(s->rx_time_constant_us) && s->rx_time_constant_us != 50.0 && s->rx_time_constant_us != 75.0) {
		station_eprintf("--rx-emphasis: stereo has 50 or 75 uS\n");
		exit(1);
	}
	/* a received message's frequency follows a retune */
	s->radio.frequency_p = &s->frequency;

	/* The AFC can also be switched on later, over the control socket */
	if (s->modulation == MODULATION_FM) {
		if (s->afc_tc_ms / 1000.0 != s->radio.afc.time_constant_s)
			radio_afc_set_time_constant(&s->radio, s->afc_tc_ms / 1000.0);
		if (s->afc_max_hz != s->radio.afc.max_correction_hz)
			radio_afc_set_max_correction(&s->radio, s->afc_max_hz);
		if (s->use_afc)
			radio_afc_enable(&s->radio, 1);
		if (s->rx && isfinite(s->rx_time_constant_us) && s->rx_time_constant_us != s->time_constant_us)
			radio_set_deemphasis(&s->radio, s->rx_time_constant_us);
	}

	/* Initialize signal meter (FFT-based, same approach as scan engine).
	 * Uses 4096-point FFT with ±20 kHz integration and processing gain.
	 * Output: SNR in dB (signal - noise).
	 * The dbf_offset is a fallback before noise floor is established. */
	s->meter = signal_meter_init(s->iq_rate, 50.0);
	if (s->meter)
		signal_meter_register_thread(s->meter, "main", gettid());

	/* NOTE: spectral frequency registration moved after sdr_open_channelizer()
	 * because sdr_status_init() inside sdr_open zeroes the entire sdr_status
	 * struct, wiping any previously registered frequencies. */

	station_init_rds_files(s);

	if (s->tx && s->rds_set_n && s->modulation == MODULATION_FM && (s->rds || s->rds2)) {
		char why[256] = "";

		if (radio_control_set_rds(&s->radio, s->rds_set, s->rds_set_n, why, sizeof(why)) < 0) {
			station_eprintf("--rds-set: %s\n", why);
			exit(EXIT_FAILURE);
		}
	}

	station_init_paging(s);

	/* the servers' callbacks find their station here */
	s->rds_cb_ctx.station = s;

	/* Initialize protocol servers */
	memset(&s->xdr_srv, 0, sizeof(s->xdr_srv));
	memset(&s->rdsspy_srv, 0, sizeof(s->rdsspy_srv));
	memset(&s->uecp_srv, 0, sizeof(s->uecp_srv));
	memset(&s->asciig_srv, 0, sizeof(s->asciig_srv));
	memset(&s->rigctl_srv, 0, sizeof(s->rigctl_srv));

	if (station_init_rds_servers(s) < 0)
		return -1;
	if (station_init_rigctl(s) < 0)
		return -1;

	/* Set up RDS decoder callback for RX protocol servers (XDR-GTK, RDS-Spy) */
	if (s->xdr_enabled || s->rdsspy_enabled) {
		s->rds_cb_ctx.xdr_srv = s->xdr_enabled ? &s->xdr_srv : NULL;
		s->rds_cb_ctx.rdsspy_srv = s->rdsspy_enabled ? &s->rdsspy_srv : NULL;
		s->rds_cb_ctx.asciig_srv = NULL;
		s->rds_cb_ctx.radio = &s->radio;
		rds_rx_app_set_group_callback(&s->radio.rds_app, rds_group_callback, &s->rds_cb_ctx);
	}

	/* Wire tune callback into XDR-GTK and RDS-Spy servers (RX tuner control) */
	if (s->xdr_enabled)
		rds_server_set_callbacks(&s->xdr_srv, radio_tune_cb, radio_setting_cb, &s->rds_cb_ctx);
	if (s->rdsspy_enabled)
		rds_server_set_callbacks(&s->rdsspy_srv, radio_tune_cb, NULL, &s->rds_cb_ctx);
	/* Wire tune callback into ASCII-G server (TX tuner control) */
	if (s->asciig_enabled)
		rds_server_set_callbacks(&s->asciig_srv, radio_tx_tune_cb, NULL, &s->rds_cb_ctx);

	/* Wire spectral scan callback into XDR-GTK server */
	if (s->xdr_enabled && s->rx)
		rds_server_set_scan_callback(&s->xdr_srv, radio_scan_cb, &s->rds_cb_ctx);


	s->sendbuff = calloc(s->buffer_size * 2, sizeof(*s->sendbuff));
	if (!s->sendbuff) {
		station_eprintf("No mem!\n");
		return -1;
	}

	return 0;
}

/* One pass of a station: its paging pipe, servers, RX (read, meter, radio)
 * and TX (radio, write). Returns < 0 to stop, 1 when radio_tx() had no
 * audio (the caller skips the keys this pass, as before), else 0. */
static int station_poll(station_t *s, void *sdr)
{
	int tosend, got;

	/* Check paging pipe for new messages */
	if (s->paging_pipe_fd >= 0)
		paging_pipe_handler(s);

	/* Poll protocol servers (non-blocking) */
	if (s->xdr_enabled && s->rx && (s->radio.rx_time_constant_us == 50.0 || s->radio.rx_time_constant_us == 75.0))
		rds_server_set_deemphasis(&s->xdr_srv, s->radio.rx_time_constant_us == 75.0);
	if (s->xdr_enabled)
		rds_server_poll(&s->xdr_srv);
	if (s->rdsspy_enabled)
		rds_server_poll(&s->rdsspy_srv);
	if (s->uecp_enabled)
		rds_server_poll(&s->uecp_srv);
	if (s->asciig_enabled)
		rds_server_poll(&s->asciig_srv);
	if (s->rigctl_enabled)
		rigctl_server_poll(&s->rigctl_srv);

	got = 0;
	if (s->rx && s->band >= 0) {
		/* several stations: its band; the scan, the spectral measurement
		 * (one per process, at one rate) and the SNR from it are the
		 * single station's */
		got = sdr_band_read(&bands, s->band, s->sendbuff, s->buffer_size);
		if (got < 0) {
			LOGP(DRADIO, LOGL_ERROR, "Station %s: the SDR band is gone (%d).\n", s->band_name, got);
			return -1;
		}
		signal_meter_feed_iq(s->meter, s->sendbuff, got);
		got = radio_rx(&s->radio, s->sendbuff, got);
		if (got < 0)
			return -1;
		signal_meter_set_stereo_pilot(s->meter, s->radio.rx_pilot_mag_avg,
					      s->radio.rx_pilot_locked);
		/* the SNR stays unknown (the radio's initial value: no SNR
		 * driven stereo blend). Not the SDR's RX status: its noise
		 * floor is of the whole band, the other stations in it; a
		 * station's own needs its spectral measurement (one per
		 * process today, docs/RADIO-STATIONS.md) */
		if (s->xdr_enabled) {
			double sig = station_level_dbf(s);
			/* stereo playing (the blend above 0), not only present (pilot locked) */
			int is_stereo = s->radio.stereo && s->radio.rx_pilot_locked && !s->radio.rx_forced_mono && s->radio.rx_stereo_blend > 0.0;
			rds_server_update_signal(&s->xdr_srv,
				(sig > SIGNAL_METER_NO_VALUE) ? sig : -100.0,
				is_stereo,
				s->radio.rx_pilot_mag_avg);
		}
		if (s->rigctl_enabled) {
			double sig = signal_meter_get_level_dbfs(s->meter);
			rigctl_server_set_signal(&s->rigctl_srv,
				(sig > SIGNAL_METER_NO_VALUE) ? sig : -100.0);
		}
		signal_meter_update_cpu(s->meter);
	} else if (s->rx && s->radio.opts.mpx_in) {
		/* the multiplex from a file (as I): what is due (real time) or a buffer (fast) */
		got = sdr_file_rx_receive(s->sendbuff, s->buffer_size);
		if (got > 0) {
			sdr_file_clock_advance(got, s->iq_rate);
			got = radio_rx(&s->radio, s->sendbuff, got);
			if (got < 0)
				return -1;
		}
		if (s->rigctl_enabled)
			rigctl_server_set_signal(&s->rigctl_srv, -100.0);
	} else if (s->rx) {
		got = sdr_read(sdr, (void *)s->sendbuff, s->buffer_size, 0, NULL);
		/* Feed raw IQ into scan engine if active (FFT-based, no retuning needed
		 * unless scan range exceeds SDR bandwidth) */
		if (s->xdr_enabled && s->xdr_srv.scan_active)
			rds_server_scan_feed_iq(&s->xdr_srv, s->sendbuff, got,
						s->frequency, sdr_get_samplerate(sdr));

		/* Feed IQ into spectral measurement (same data/rate as scan) */
		sdr_spectral_feed_iq(s->sendbuff, got);

		/* Feed IQ into signal meter for time-domain RMS */
		signal_meter_feed_iq(s->meter, s->sendbuff, got);
		/* Use last known SNR estimate for stereo quieting heuristics in radio_rx(). */
		radio_set_rx_snr(&s->radio, signal_meter_get_snr(s->meter));

		got = radio_rx(&s->radio, s->sendbuff, got);
		if (got < 0)
			return -1;

		if (station_search.on)
			station_search_poll(s, sdr);

		/* Update 19 kHz stereo pilot info from radio_rx() results */
		signal_meter_set_stereo_pilot(s->meter, s->radio.rx_pilot_mag_avg,
					      s->radio.rx_pilot_locked);

		/* Feed FFT-based measurements to signal meter.
		 * Both signal power (at tuned frequency) and noise floor (minimum of offsets)
		 * come from FFT - same method as scan for consistent dBf output. */
		if (sdr_spectral_is_valid()) {
			double nf = sdr_spectral_get_noise_floor();
			signal_meter_set_noise_floor(s->meter, nf);
			if (s->spectral_freq_idx >= 0)
				signal_meter_set_signal_power(s->meter, sdr_spectral_get_power(s->spectral_freq_idx));
		} else {
			const sdr_status_t *ss = sdr_status_get();
			if (ss && ss->rx.valid)
				signal_meter_set_noise_floor(s->meter, ss->rx.noise_floor_db);
		}
		/* Refresh SNR after FFT/noise updates for next RX iteration. */
		radio_set_rx_snr(&s->radio, signal_meter_get_snr(s->meter));

		/* Feed signal level to XDR-GTK for periodic S reports */
		if (s->xdr_enabled) {
			double sig = station_level_dbf(s);
			/* stereo playing (the blend above 0), not only present (pilot locked) */
			int is_stereo = s->radio.stereo && s->radio.rx_pilot_locked && !s->radio.rx_forced_mono && s->radio.rx_stereo_blend > 0.0;
			rds_server_update_signal(&s->xdr_srv,
				(sig > SIGNAL_METER_NO_VALUE) ? sig : -100.0,
				is_stereo,
				s->radio.rx_pilot_mag_avg);
		}

		/* Feed signal level to rigctl server */
		if (s->rigctl_enabled) {
			double sig = signal_meter_get_level_dbfs(s->meter);
			rigctl_server_set_signal(&s->rigctl_srv,
				(sig > SIGNAL_METER_NO_VALUE) ? sig : -100.0);
		}

		/* CPU update (self-throttles to ~1/sec via internal wall-clock check) */
		signal_meter_update_cpu(s->meter);
	}

	/* TX processing - only if TX mode is enabled */
	if (s->tx) {
		if (s->band >= 0)
			tosend = sdr_band_tosend(&bands, s->band);
		else
			tosend = sdr_get_tosend(sdr, s->buffer_size);
		if (tosend > s->buffer_size)
			tosend = s->buffer_size;
		if (tosend == 0 || (s->band >= 0 && tosend < 0))
			return 0;
		/* perform radio modulation */
		tosend = radio_tx(&s->radio, s->sendbuff, tosend);
		if (tosend <= 0) {
			if (tosend < 0)
				return -1;
			return 1; /* radio_tx returned 0: no audio to process, skip SDR write */
		}
		/* write to SDR */
		if (s->band >= 0)
			sdr_band_write(&bands, s->band, s->sendbuff, tosend);
		else
			sdr_write(sdr, (void *)s->sendbuff, NULL, tosend, NULL, NULL, 0);
	}

	return 0;
}

/* Stop a station (after the SDR is closed): meter, paging pipe, protocol
 * servers, radio, buffer. Safe after a partial station_init(). */
static void station_exit(station_t *s)
{
	free(s->sendbuff);
	s->sendbuff = NULL;
	signal_meter_free(s->meter);
	s->meter = NULL;
	/* Clean up paging pipe */
	if (s->paging_pipe_fd >= 0)
		close(s->paging_pipe_fd);
	s->paging_pipe_fd = -1;
	/* only the FIFO this station made (another station's may be there) */
	if (s->paging_pipe_made)
		unlink(s->rds_paging_pipe_path);
	s->paging_pipe_made = 0;

	/* Clean up protocol servers */
	if (s->xdr_enabled)
		rds_server_cleanup(&s->xdr_srv);
	if (s->rdsspy_enabled)
		rds_server_cleanup(&s->rdsspy_srv);
	if (s->uecp_enabled)
		rds_server_cleanup(&s->uecp_srv);
	if (s->asciig_enabled)
		rds_server_cleanup(&s->asciig_srv);
	if (s->rigctl_enabled)
		rigctl_server_cleanup(&s->rigctl_srv);
	s->xdr_enabled = s->rdsspy_enabled = s->uecp_enabled = s->asciig_enabled = s->rigctl_enabled = 0;

	radio_exit(&s->radio);
}

/* After the options, per station (the global st): what its options need
 * (main's checks, moved as they were) */
static void station_check_options(char *arg0)
{
	if (st->frequency == 0.0) {
		printf("No frequency given, I suggest to use 100000000 (100 MHz) and FM\n\n");
		print_help(arg0);
		exit(EXIT_FAILURE);
	}

	/* --rds-ecc: check ECC + PI country digit against EN 50067 Table D.1.
	 * A mismatch is only a warning: the ECC is still transmitted as given. */
	if (st->rds_ecc && st->rds_pi_opt) {
		uint8_t pi_cc = st->rds_pi_opt >> 12;
		const char *c = rds_get_country_code(pi_cc, st->rds_ecc);

		if (c && strcmp(c, "--")) {
			station_eprintf("RDS: ECC %02X + PI %04X (country digit %X) = country %s\n", st->rds_ecc, st->rds_pi_opt, pi_cc, c);
		} else {
			const char *s = rds_ecc_suggest(pi_cc);

			station_eprintf("Warning: ECC %02X + PI %04X (country digit %X) is no country in EN 50067 Table D.1.\n", st->rds_ecc, st->rds_pi_opt, pi_cc);
			station_eprintf("         Receivers show no or a wrong country, pagers may not lock to this channel.\n");
			station_eprintf("         ECC %02X is still transmitted as given.\n", st->rds_ecc);
			if (s[0]) {
				station_eprintf("         For PI country digit %X use --rds-ecc %s\n", pi_cc, s);
				station_eprintf("         or set --pi to your country digit, see '--rds-ecc list'.\n");
			} else {
				station_eprintf("         PI country digit %X is not a country digit (1-F), set --pi to your\n", pi_cc);
				station_eprintf("         country digit, see '--rds-ecc list'.\n");
			}
		}
	}
	if (st->rds_ecc)
		st->radio_opts.rds_ecc = st->rds_ecc;	/* overrides the preset ECC, also on preset change */

	if (st->rds_paging && st->tx && !st->rds_ecc) {
		station_eprintf("RDS paging TX requires --rds-ecc <hex> (Extended Country Code, EN 50067 Annex D), use '-h' for help!\n");
		exit(EXIT_FAILURE);
	}
	/* 13A enhanced paging needs the operator code (EN 50067 M.3.2.7.2) */
	if (st->rds_paging_13a && (st->rds_paging_opc < 1 || st->rds_paging_opc > 15)) {
		station_eprintf("--rds-paging-13a requires --rds-paging-opc 1-15 (EN 50067 M.3.2.7.2), use '-h' for help!\n");
		exit(EXIT_FAILURE);
	}
}

/* Several stations, in-process: the filter banks' DSP rate (AM, NFM); the
 * wider stations are on the per-channel chain (docs/RADIO-STATIONS.md) */
#define BANK_DSP_RATE	48000

/* The bandwidth of a station (the global st) and the extent of its signal */
static void station_extent(void)
{
	/* Set default bandwidth based on modulation type (must be before channelizer rate calc) */
	if (st->bandwidth == 0) {
		if (st->modulation == MODULATION_FM)
			st->bandwidth = st->bandwidth_fm;
		else
			st->bandwidth = st->bandwidth_am;
	}

	/* Calculate baseband_extent (max baseband frequency, one-sided)
	 * Used for channelizer rate calculation before radio_init.
	 * After radio_init, use radio.baseband_extent instead. */
	double baseband_extent = 0;
	if (st->modulation == MODULATION_FM) {
		double audio_bw = st->bandwidth;
		/* FM broadcast with stereo/RDS needs more bandwidth */
		if (st->rds || st->rds2) audio_bw = 60000.0;
		else if (st->stereo) audio_bw = 53000.0;
		/* SCA subcarriers: beside RDS 67k at +-4 kHz unless dev= was given (measured:
		 * libsca/sca.c); up to their filters' stop edges */
		for (int k = 0; k < st->radio_opts.sca_n; k++) {
			sca_cfg_t *c = &st->radio_opts.sca[k];

			if (!(st->rds || st->rds2))
				continue;
			if (!st->radio_opts.sca_dev_given[k] && sca_beside_rds(c))
				LOGP(DRADIO, LOGL_NOTICE, "SCA %.0f Hz: +-%.0f Hz beside RDS (the default; dev= sets it)\n", c->freq, c->deviation);
		}
		for (int k = 0; k < st->radio_opts.sca_n; k++)
			if (st->radio_opts.sca[k].mode == SCA_ON && sca_extent(&st->radio_opts.sca[k]) > audio_bw)
				audio_bw = sca_extent(&st->radio_opts.sca[k]);
		baseband_extent = st->deviation + audio_bw;
	} else {
		/* AM: baseband_extent = audio bandwidth */
		baseband_extent = st->bandwidth;
	}
	st->baseband_extent = baseband_extent;
}

/* The rates chosen for a station are this (Hz) x 2^k where the device has them */
#define STATION_RATE_UNIT	240000

/* Before sdr_configure(), one station: if no rate is given and the default is too low for its signal,
 * the SDR's rate is selected by the signal's width (its filter needs a third more than the width) */
static void station_rate_hint(void)
{
	double need;

	if (sdr_config->samplerate_given || sdr_config->samplerate || sdr_config->rx_samplerate || sdr_config->tx_samplerate
	 || sdr_config->backend || sdr_config->rx_file || sdr_config->tx_file || st->channelizer_rate > 0)
		return;
	station_extent();
	need = st->baseband_extent * 2.0 / 0.75;
	if (need <= st->dsp_samplerate)
		return;
	sdr_config->bandwidth_hint = need;
	sdr_config->bandwidth_hint_set = 1;
	sdr_config->rate_unit = STATION_RATE_UNIT;
}

/* After sdr_configure(), per station (the global st): its bandwidth, the
 * extent of its signal and its IQ rate; the checks of its signal (main's,
 * moved as they were). One station: the lowest SDR rate / 2^k as before;
 * several: the rate class of the signal - the bank's DSP rate, 240 k or
 * 480 k (each band its own rate), or --channelizer-rate. */
static void station_signal(void)
{
	/* Determine input samplerate */
	if (st->channelizer_rate > 0)
		st->iq_rate = st->channelizer_rate;
	else
		st->iq_rate = st->dsp_samplerate;

	station_extent();
	double baseband_extent = st->baseband_extent;

	if (num_stations > 1) {
		double need = baseband_extent * 2.0 / 0.75;

		if (st->channelizer_rate == 0)
			st->iq_rate = (need <= BANK_DSP_RATE) ? BANK_DSP_RATE : (need <= 240000.0) ? 240000 : 480000;
		LOGP(DSDR, LOGL_NOTICE, "Station %.4f MHz: IQ=%d Hz (rf_bw=%.1f kHz)\n",
		     st->frequency / 1e6, st->iq_rate, 2.0 * baseband_extent / 1000.0);
	} else {
		/* The SDR's channelizer takes the band around the frequency to the
		 * radio's IQ rate: as given, else the lowest SDR rate / 2^k that holds
		 * the baseband (halfband stages only) */
		if (st->channelizer_rate == 0 && sdr_config && sdr_config->samplerate > st->dsp_samplerate)
			st->iq_rate = sdr_calculate_optimal_rate(sdr_config->samplerate, baseband_extent);

		if (sdr_config && !mpx_in_file)
			LOGP(DSDR, LOGL_NOTICE, "Channelizer: SDR=%d Hz -> IQ=%d Hz (rf_bw=%.1f kHz, signal=%.1f kHz)\n",
			     sdr_config->samplerate, st->iq_rate,
			     2.0 * baseband_extent / 1000.0, st->dsp_samplerate / 1000.0);
	}
	/* on an SDR backend the SDR rate is the backend's, this program does
	 * not know it: the IQ rate comes from -s unless it is given */
	if (sdr_config && sdr_config->backend && st->iq_rate < baseband_extent * 2.0 / 0.75)
		LOGP(DSDR, LOGL_NOTICE, "On the SDR backend: the IQ rate %d Hz is too low for this signal (%.0f kHz wide, needs %.0f Hz): give the backend's SDR rate with --sdr-samplerate, or --channelizer-rate.\n",
		     st->iq_rate, 2.0 * baseband_extent / 1000.0, ceil(baseband_extent * 2.0 / 0.75));

	if (st->modulation == MODULATION_NONE) {
		fprintf(stderr, "Please select modulation, use '-h' for help!\n");
		exit(EXIT_FAILURE);
	}

	if (st->stereo && st->modulation != MODULATION_FM) {
		fprintf(stderr, "Stereo works with FM only, use '-h' for help!\n");
		exit(EXIT_FAILURE);
	}
	if (!st->rx && !st->tx) {
		fprintf(stderr, "You need to specify --rx (receiver) and/or --tx (transmitter), use '-h' for help!\n");
		exit(EXIT_FAILURE);
	}
	if (st->stereo && st->bandwidth != 15000.0) {
		fprintf(stderr, "Warning: Stereo works with bandwidth of 15 KHz only, using this bandwidth!\n");
	}
	if (st->stereo && st->time_constant_us != 75.0 && st->time_constant_us != 50.0) {
		fprintf(stderr, "Stereo works with time constant of 50 uS or 75 uS only, use '-h' for help!\n");
		exit(EXIT_FAILURE);
	}
}

static double now_s(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}

/* two stations on one thing (string a of station i = string b of j) */
static int same_thing(const char *what, const char *a, const char *b, int i, int j)
{
	if (!a || !b || strcmp(a, b))
		return 0;
	fprintf(stderr, "Station %d and %d: the same %s '%s', use '-h' for help!\n", i + 1, j + 1, what, a);
	return 1;
}

/* Several stations: what they cannot share (docs/RADIO-STATIONS.md, piece
 * 9): a server endpoint, a paging FIFO, an audio device, an output file,
 * the TMC tables (one set per process), overlapping bands. */
static int stations_refused(void)
{
	int i, j, bad = 0;

	for (i = 0; i < num_stations; i++) {
		station_t *a = &stations[i];

		for (j = i + 1; j < num_stations; j++) {
			station_t *b = &stations[j];
			const char *ae[] = { a->xdr_gtk_server, a->rdsspy_server, a->uecp_server, a->asciig_server, a->rigctl_server_endpoint };
			const char *be[] = { b->xdr_gtk_server, b->rdsspy_server, b->uecp_server, b->asciig_server, b->rigctl_server_endpoint };
			int x, y;

			for (x = 0; x < 5; x++)
				for (y = 0; y < 5; y++)
					bad |= same_thing("server endpoint", ae[x], be[y], i, j);
			if (a->rds_paging && b->rds_paging)
				bad |= same_thing("paging FIFO", a->rds_paging_pipe_path, b->rds_paging_pipe_path, i, j);
			if (a->tx && b->tx)
				bad |= same_thing("audio input device", a->tx_audiodev, b->tx_audiodev, i, j);
			if (a->rx && b->rx)
				bad |= same_thing("audio output device", a->rx_audiodev, b->rx_audiodev, i, j);
			if (a->rx && b->rx)
				bad |= same_thing("RX wave file", a->rx_wave_file, b->rx_wave_file, i, j);
			bad |= same_thing("hexrds file", a->rds_hexrds_file, b->rds_hexrds_file, i, j);
			bad |= same_thing("RDS bitstream file", a->rds_bitstream_file, b->rds_bitstream_file, i, j);
			if ((a->rds_tmc_events_file && b->rds_tmc_events_file && strcmp(a->rds_tmc_events_file, b->rds_tmc_events_file))
			 || (a->rds_tmc_locations_path && b->rds_tmc_locations_path && strcmp(a->rds_tmc_locations_path, b->rds_tmc_locations_path))) {
				fprintf(stderr, "Station %d and %d: different TMC tables (one set per osmoradio), use '-h' for help!\n", i + 1, j + 1);
				bad = 1;
			}
			/* overlapping bands: a note, not refused - each receiving station
			 * filters its own channel out of the band; sending stations add up
			 * (as neighbouring transmitters do) */
			if (((a->rx && b->rx) || (a->tx && b->tx)) && fabs(a->frequency - b->frequency) < a->baseband_extent + b->baseband_extent)
				LOGP(DRADIO, LOGL_NOTICE, "Station %d (%.4f MHz) and %d (%.4f MHz): their bands partly overlap (%.0f / %.0f kHz wide)%s\n",
				     i + 1, a->frequency / 1e6, j + 1, b->frequency / 1e6, 2.0 * a->baseband_extent / 1e3, 2.0 * b->baseband_extent / 1e3,
				     (a->tx && b->tx) ? ": the sent spectra overlap" : "");
		}
	}
	return bad ? -EINVAL : 0;
}

/* Several stations in-process: the SDR's centre off all of them (DC, LO
 * leakage): between the lowest and the highest, moved beside a station
 * that covers it */
static double stations_centre(void)
{
	double lo = stations[0].frequency, hi = lo, c, guard = 10000.0;
	int i, moved, tries;

	for (i = 1; i < num_stations; i++) {
		if (stations[i].frequency < lo)
			lo = stations[i].frequency;
		if (stations[i].frequency > hi)
			hi = stations[i].frequency;
	}
	c = (lo + hi) / 2.0;
	for (tries = 0; tries < 2 * STATIONS_MAX; tries++) {
		moved = 0;
		for (i = 0; i < num_stations; i++) {
			station_t *s = &stations[i];

			if (fabs(c - s->frequency) < s->baseband_extent + guard) {
				/* to its nearer edge */
				c = (c < s->frequency) ? s->frequency - s->baseband_extent - guard : s->frequency + s->baseband_extent + guard;
				moved = 1;
			}
		}
		if (!moved)
			break;
	}
	return c;
}

/* Several stations in-process: the DSP rate of the filter banks. Normally
 * BANK_DSP_RATE (AM, NFM): the wider stations are on the per-channel chain.
 * A bank made for the widest station instead (every station on it, the
 * narrower ones through their resampler) when it is cheaper or needed:
 * bench_nwide2 (docs/SDR-BACKEND.md), % of a core RX / TX at 9.6 MS/s,
 * 240 k, 3 stations: chain 19 / 27, bank 16 / 16; 4: 28 / 36 against
 * 19 / 18; 8: 58 / 73 against 27 / 26. At 3 stations the bank wins only
 * with the SDR rate at least 20 x the station's (3.84 MS/s, 240 k: chain
 * 7.7 / 11.0, bank 9.6 / 10.8). Narrow stations keep their quality on the
 * wide bank (bench_wide: NFM SINAD 30.5 dB on both). More wide stations
 * than the chain takes (SDR_ENGINE_MAX_CHAIN per direction) need the
 * bank. No bank fits (low SDR rate): the chain, as before. */
#define WIDE_BANK_MIN_STATIONS	3
#define WIDE_BANK_MIN_RATIO	20

static int stations_bank_rate(int ntx)
{
	int i, wide_rx = 0, wide_tx = 0, widest = 0, wide, fs = sdr_config->samplerate;

	for (i = 0; i < num_stations; i++) {
		station_t *s = &stations[i];

		if (s->iq_rate <= BANK_DSP_RATE)
			continue;
		wide_rx += s->rx;
		wide_tx += s->tx;
		if (s->iq_rate > widest)
			widest = s->iq_rate;
	}
	wide = (wide_rx > wide_tx) ? wide_rx : wide_tx;
	if (!widest || !sdr_engine_bins(fs, widest, ntx ? ntx : 1))
		return BANK_DSP_RATE;
	if (wide > SDR_ENGINE_MAX_CHAIN
	 || (wide >= WIDE_BANK_MIN_STATIONS && fs >= WIDE_BANK_MIN_RATIO * widest))
		return widest;
	return BANK_DSP_RATE;
}

/* Several stations: one SDR (in-process: opened as a backend's device, the
 * engine without channels of its own) or the SDR backend, a band per
 * station. Returns the SDR (NULL on the backend) in *sdr_p; < 0 on error. */
static int stations_sdr_open(void **sdr_p, int any_rx, int any_tx)
{
	char err[256];
	int i, ntx = 0, bank_rate = BANK_DSP_RATE;

	*sdr_p = NULL;
	for (i = 0; i < num_stations; i++)
		ntx += stations[i].tx;
	if (sdr_config->backend) {
		sdr_bands_backend(&bands, sdr_config->backend);
	} else {
		double centre = stations_centre();
		sdr_engine_t *e;

		/* a device with its own centre (an IQ file): the stations are offsets from it */
		sdr_device_centre(0, &centre);

		LOGP(DSDR, LOGL_NOTICE, "%d stations on one SDR, centre %.6f MHz\n", num_stations, centre / 1e6);
		/* the usable band of the device (libsdr's table, as sdr.c), no
		 * filter is perfect; beyond it a band aliases */
		double half = 0.0;

		if (any_tx)
			half = sdr_usable_half(sdr_config_device_rule(1), sdr_config->samplerate);
		if (any_rx) {
			double h = sdr_usable_half(sdr_config_device_rule(0), sdr_config->samplerate);

			if (!any_tx || h < half)
				half = h;
		}
		for (i = 0; i < num_stations; i++) {
			station_t *s = &stations[i];

			if (fabs(s->frequency - centre) + s->baseband_extent > half) {
				fprintf(stderr, "Station %d (%.4f MHz, %.0f kHz wide): beyond the usable band of the SDR (%.4f .. %.4f MHz at %d S/s), use '-h' for help!\n",
					i + 1, s->frequency / 1e6, 2.0 * s->baseband_extent / 1e3,
					(centre - half) / 1e6, (centre + half) / 1e6, sdr_config->samplerate);
				return -EINVAL;
			}
		}
		bank_rate = stations_bank_rate(ntx);
		if (bank_rate > BANK_DSP_RATE)
			LOGP(DSDR, LOGL_NOTICE, "Filter banks made for %d Hz: the wide stations on the bank, not on the per-channel chain\n", bank_rate);
		sdr_server_mode(ntx ? ntx : 1);
		*sdr_p = sdr_open(0, NULL, any_tx ? &centre : NULL, any_rx ? &centre : NULL, NULL, 0, 0.0,
				  bank_rate, bank_rate * dsp_buffer / 1000, 1.0, 0.0, 0.0, 1.0);
		if (!*sdr_p)
			return -EIO;
		e = sdr_server_engine(*sdr_p);
		if (!e) {
			fprintf(stderr, "Several stations: the SDR has no filter bank engine.\n");
			return -EIO;
		}
		sdr_bands_engine(&bands, e, centre, centre);
	}
	for (i = 0; i < num_stations; i++) {
		station_t *s = &stations[i];
		sdr_band_def_t def;

		snprintf(s->band_name, sizeof(s->band_name), "osmoradio %.4f MHz", s->frequency / 1e6);
		def.name = s->band_name;
		def.rx = s->rx;
		def.tx = s->tx;
		def.rx_frequency = s->frequency;
		def.tx_frequency = s->frequency;
		def.iq_rate = s->iq_rate;
		def.buffer_size = s->buffer_size;
		s->band = sdr_band_add(&bands, &def, err, sizeof(err));
		if (s->band < 0) {
			fprintf(stderr, "Station %d: %s\n", i + 1, err);
			return s->band;
		}
		LOGP(DSDR, LOGL_NOTICE, "Station %d: %s, %s%s%s, IQ %d Hz, TX level 1/%.0f%s\n", i + 1, s->band_name,
		     s->rx ? "RX" : "", (s->rx && s->tx) ? " + " : "", s->tx ? "TX" : "", s->iq_rate,
		     s->tx ? 1.0 / sdr_band_tx_scale(&bands, s->band) : 0.0,
		     !bands.band[s->band].group ? "" : bands.band[s->band].group->chain ? ", per-channel chain" : ", filter bank");
	}
	return 0;
}

/* An IQ file read fast (--sdr-file-pace fast): the program's time is its
 * samples, from the file's start time (libtime's sample clock, as the libmobile
 * programs): RDS times (hexrds, RDS Spy, CT, AF, RT+ ...) are the recording's,
 * not the run's. Before the SDR starts, so its first samples count. */
static void file_sample_clock(void)
{
	if (!sdr_file_fast())
		return;
	if (sdr_file_rx_start_time() > 0.0)
		sample_clock_set_start(sdr_file_rx_start_time());
	sdr_file_set_clock(sample_clock_advance);
	sample_clock_start();
}

/* The multiplex file as the input of the one station: checked, opened, its rate taken */
static int main_mpx_input(void)
{
	if (st->tx || !st->rx) {
		fprintf(stderr, "--mpx-in: RX only (-R), it is what was received\n");
		return -EINVAL;
	}
	if (sdr_config->rx_file || sdr_config->tx_file || sdr_config->backend) {
		fprintf(stderr, "--mpx-in is the input: no SDR, IQ file or SDR backend with it\n");
		return -EINVAL;
	}
	if (st->use_afc || st->radio_opts.rx_sql.mode != FMSQL_OFF) {
		fprintf(stderr, "--mpx-in: no AFC and no noise squelch (they need the I/Q)\n");
		return -EINVAL;
	}
	st->radio_opts.mpx_in = 1;
	/* the CNR's level is the file's (--mpx-scale): soft mute off, the stereo full, unless given */
	if (!rx_stereo_given)
		st->radio_opts.rx_stereo_mode = RX_STEREO_FULL;
	if (!rx_soft_mute_given)
		st->radio_opts.rx_soft_mute_db = 0.0;
	sdr_config->rx_file = mpx_in_file;
	sdr_config->rx_file_real = mpx_channel;
	if (sdr_file_rx_open() < 0)
		return -EINVAL;
	/* fast: the recordings wait for the disk instead of dropping (as the IQ file device) */
	if (sdr_config->file_fast)
		wave_set_blocking(1);
	station_log(st);
	station_signal();
	station_log(NULL);
	st->iq_rate = sdr_file_rx_rate();

	return 0;
}

/* The directions of all stations, and the SDR limited to the one that is used */
static void main_directions(int *any_rx, int *any_tx)
{
	int si;

	/* a program that only receives leaves the SDR's transmit side off, one that only
	 * sends its receive side; several stations: the directions of all of them */
	for (si = 0; si < num_stations; si++) {
		*any_rx |= stations[si].rx;
		*any_tx |= stations[si].tx;
	}
	if ((sdr_config->rtl && *any_tx && !sdr_config->tx_file) || (sdr_config->rpitx && *any_rx && !sdr_config->rx_file)) {
		fprintf(stderr, "%s: use another radio to %s.\n", sdr_config->rtl ? "An RTL-SDR only receives" : "rpitx only sends",
			sdr_config->rtl ? "send" : "receive");
		exit(EXIT_FAILURE);
	}
	if (*any_rx && !*any_tx) {
		if (sdr_config->tx_only) {
			fprintf(stderr, "Conflicting options: --rx cannot be combined with --sdr-tx-only\n");
			exit(EXIT_FAILURE);
		}
		sdr_config->rx_only = 1;
	}
	if (*any_tx && !*any_rx) {
		if (sdr_config->rx_only) {
			fprintf(stderr, "Conflicting options: --tx cannot be combined with --sdr-rx-only\n");
			exit(EXIT_FAILURE);
		}
		sdr_config->tx_only = 1;
	}
}

/* The SDR opened and started: a band per station, or the one station's device; none with a multiplex file.
 * Returns -1 on failure (what was opened stays in *sdr_p) */
static int main_open_sdr(void **sdr_p, int any_rx, int any_tx)
{
	int rc;

	if (num_stations > 1) {
		/* a band per station; the spectral measurement is one station's */
		rc = stations_sdr_open(sdr_p, any_rx, any_tx);
		if (rc < 0) {
			fprintf(stderr, "The SDR (several stations) could not be opened (see above), exiting.\n");
			return -1;
		}
		file_sample_clock();
		if (*sdr_p && sdr_start(*sdr_p) < 0) {
			fprintf(stderr, "The SDR (several stations) did not start (see above), exiting.\n");
			return -1;
		}
	} else if (mpx_in_file) {
		/* the multiplex file is the input: no SDR (its time: the file's, read fast) */
		file_sample_clock();
	} else {
		double tx_frequencies[1], rx_frequencies[1];
		int am[1];
		tx_frequencies[0] = st->frequency;
		rx_frequencies[0] = st->frequency;
		am[0] = 0;
		/* the SDR not opened or started: an error exit, as with several stations */
		*sdr_p = sdr_open(0, NULL, tx_frequencies, rx_frequencies, am, 0, 0.0, st->iq_rate, st->buffer_size, 1.0, 0.0, 0.0, 0.0);
		if (!*sdr_p) {
			fprintf(stderr, "The SDR could not be opened (see above), exiting.\n");
			return -1;
		}
		if (st->radio_opts.rx_band_filtered) {
			/* flat over the station's band (+-baseband extent, 90 %), stopped from 120 %:
			 * +-115 / 154 kHz for stereo + RDS (synthetic: separation 58-75 dB) */
			double half = st->radio.baseband_extent;
			if (sdr_set_rx_band_filter(*sdr_p, 0.9 * half, 1.2 * half) < 0) {
				fprintf(stderr, "The SDR's RX band filter could not be set (see above), exiting.\n");
				return -1;
			}
		}
		file_sample_clock();
		if (sdr_start(*sdr_p) < 0) {
			fprintf(stderr, "The SDR did not start (see above), exiting.\n");
			return -1;
		}

		/* Configure spectral measurement - center matches SDR tuned frequency */
		sdr_spectral_configure(sdr_get_samplerate(*sdr_p), st->frequency);
		if (st->frequency > 0.0)
			st->spectral_freq_idx = sdr_spectral_register_freq(st->frequency);
	}

	return 0;
}

/* The SDR, the stations and the settings on the control socket */
static void main_control_add(void *sdr)
{
	int si;

	if (sdr && sdr_control_add(sdr) < 0)
		LOGP(DCONTROL, LOGL_ERROR, "The SDR is not on the control socket.\n");
	station_sdr = sdr;
	radio_control_set_tune(station_tune);
	radio_control_set_search(station_search_begin, station_search_cancel);
	for (si = 0; si < num_stations; si++) {
		station_t *s = &stations[si];

		if (radio_control_add(si, &s->radio, s->meter, s->rx, s->tx) < 0)
			LOGP(DCONTROL, LOGL_ERROR, "Station %d is not on the control socket.\n", si + 1);
	}
	config_control_add();
	control_start("osmoradio", PACKAGE_VERSION, control_where_asked);
}

/* Several stations: the SDR's receive status every 10 ms and each band's faults once a second */
static void main_report_bands(void *sdr, double *server_poll, double *band_report)
{
	int si;

	/* the SDR's RX status (raw ring, clipping, overflow: as the backend does) every 10 ms */
	if (sdr && now_s() - *server_poll >= 0.010) {
		*server_poll = now_s();
		sdr_server_poll(sdr);
	}
	/* each band's faults, once a second when they change
	 * (as sdr.c's engine mode does for its channels) */
	if (now_s() - *band_report >= 1.0) {
		for (si = 0; si < num_stations; si++) {
			station_t *s = &stations[si];
			sdr_view_t *v = bands.band[s->band].port->view;

			if (v->tx_missing != s->band_missing || v->rx_dropped != s->band_dropped)
				LOGP(DSDR, LOGL_ERROR, "Station %s: TX rows missing %ld, RX rows dropped %ld in the last %.1f s (total %ld / %ld)\n",
				     s->band_name, (long)(v->tx_missing - s->band_missing), (long)(v->rx_dropped - s->band_dropped),
				     now_s() - *band_report, (long)v->tx_missing, (long)v->rx_dropped);
			s->band_missing = v->tx_missing;
			s->band_dropped = v->rx_dropped;
		}
		*band_report = now_s();
	}
}

/* A key of the one station. Returns 1 when it was one (the next is read at once) */
static int main_key(int c)
{
	switch (c) {
	case 3:
		/* quit */
//			if (clear_console_text)
//				clear_console_text();
		printf("CTRL+c received, quitting!\n");
		quit = 1;
		return 1;
#if 0
- carrier frequency
- deviation
- modulation index
- stereo pilot
	case 'm':
		/* toggle measurements display */
		display_iq_on(0);
		display_spectrum_on(0);
		display_wave_on(0);
		display_measurements_on(-1);
		return 1;
#endif
	case 'q':
		/* toggle IQ display */
		display_measurements_on(0);
		display_spectrum_on(0);
		display_wave_on(0);
		display_iq_on(-1);
		return 1;
	case 's':
		/* toggle spectrum display */
		display_measurements_on(0);
		display_iq_on(0);
		display_wave_on(0);
		display_spectrum_on(-1);
		return 1;
	case 'w':
		/* toggle wave display */
		display_measurements_on(0);
		display_iq_on(0);
		display_spectrum_on(0);
		display_wave_on(-1);
		return 1;
	case 'b':
		calibrate_bias();
		return 1;
	case 'o':
		/* FM stereo mode: stereo, blend, highblend, mono, ... */
		if (st->rx && st->stereo) {
			static const int order[4] = { RX_STEREO_FULL, RX_STEREO_BLEND, RX_STEREO_AUTO, RX_STEREO_MONO };
			int k;
			for (k = 0; k < 4 && order[k] != st->radio.opts.rx_stereo_mode; k++);
			radio_set_stereo_mode(&st->radio, order[(k + 1) % 4]);
		}
		return 1;
	case 'u':
		/* FM soft mute on / off */
		if (st->rx)
			radio_set_soft_mute(&st->radio, !st->radio.rx_mute_on);
		return 1;
	case 'd':
		/* dump RDS status */
		if (st->rx && st->rds)
			rds_decoder_status(&st->radio.rds_dec);
		return 1;
	case 'f':
		/* cycle RDS presets */
		if (st->tx && st->rds)
			rds_next_preset(&st->radio);
		return 1;
	case '1':
		/* flip RT A/B flag */
		if (st->tx && st->rds)
			rds_flip_rt_ab(&st->radio);
		return 1;
	case '2':
		/* flip RT+ item_running */
		if (st->tx && st->rds)
			rds_flip_rtplus_item_running(&st->radio);
		return 1;
	case '3':
		/* flip RT+ item_toggle */
		if (st->tx && st->rds)
			rds_flip_rtplus_toggle(&st->radio);
		return 1;
	}

	return 0;
}

/* The end of the program: control socket, SDR, stations, libraries */
static void main_close(void *sdr, int num_started)
{
	int si;

	control_stop();
	radio_control_remove();
	sdr_control_remove();

	/* reset real time prio */
	if (rt_prio > 0) {
		struct sched_param schedp;

		memset(&schedp, 0, sizeof(schedp));
		schedp.sched_priority = 0;
		sched_setscheduler(0, SCHED_OTHER, &schedp);
	}

	/* the bands before the SDR: the engine frees its groups at exit, and
	 * a group of stopped device threads would not go */
	if (num_stations > 1)
		sdr_bands_close(&bands);
	if (sdr)
		sdr_close(sdr);
	if (mpx_in_file)
		sdr_file_rx_close();
	for (si = 0; si < num_started; si++) {
		station_log(&stations[si]);
		station_exit(&stations[si]);
	}
	station_log(NULL);

	/* global exits */
	fm_exit();
	am_exit();

	options_free();
}

int main(int argc, char *argv[])
{
	int rc, argi, si, any_rx = 0, any_tx = 0, num_started = 0, exit_rc = 0;
	struct termios term, term_orig;
	int c;
	void *sdr = NULL;
	double server_poll = 0.0, band_report = 0.0;

	loglevel = LOGL_NOTICE;
	logging_init();

	/* denormals off for the DSP, here before any thread starts (threads inherit it): filters decaying
	 * into silence (end of an IQ file, a muted device) run many times slower with them */
	sample_fpu_denormals_off();

	sdr_config_init();
	station_defaults(st);

	/* handle options / config file */
	add_options();
	options_scope_word("station");
	rc = options_config_file(argc, argv, "~/.osmocom/analog/radio.conf", handle_options);
	/* no -f on the command line: the one station is the defaults, its lines are read before the command line */
	if (rc > 0 && !options_command_line_has(argc, argv, "frequency"))
		rc = station_lines_apply(1);
	if (rc < 0)
		return 1;	/* a bad config file: nothing started */
	options_from_command_line = 1;
	argi = options_command_line(argc, argv, handle_options);
	if (argi <= 0)
		return (argi < 0) ? 1 : 0;	/* a bad option: 1; the help: 0 */
	/* no -f on the command line: the station is the defaults */
	if (!num_stations) {
		stations[0] = station_default;
		num_stations = 1;
	}
	station_lines_end();
	for (si = 0; si < num_stations; si++) {
		static station_t initial;

		st = &stations[si];
		station_log(st);
		station_defaults(&initial);
		rc = station_kind_options(st, &initial);
		if (rc < 0)
			return rc;
		rc = station_sca_set(st);
		if (rc < 0)
			return rc;
		station_check_options(argv[0]);
	}
	station_log(NULL);
	st = &stations[0];

	/* the multiplex as a file: one FM station (before the SDR's checks) */
	if ((mpx_in_file || mpx_rx_out || mpx_tx_out) && (num_stations > 1 || st->modulation != MODULATION_FM)) {
		fprintf(stderr, "--mpx-in, --write-rx-mpx, --write-tx-mpx: one FM station\n");
		return -EINVAL;
	}

	/* global inits */
	fm_init(fast_math);
	am_init(fast_math);

	/* Determine input samplerate */
	if (st->channelizer_rate > 0)
		st->iq_rate = st->channelizer_rate;
	else
		st->iq_rate = st->dsp_samplerate;

	/* several stations in-process: the SDR rate is not one station's IQ
	 * rate (sdr_configure() takes the rate given as the SDR rate when
	 * none is set): it is given, it must hold them all */
	/* (an IQ file device: its rate) */
	if (num_stations > 1 && !sdr_config->backend && !sdr_config->samplerate && !sdr_config->rx_samplerate && !sdr_config->tx_samplerate
	 && !sdr_config->rx_file) {
		double lo = stations[0].frequency, hi = lo;

		for (si = 1; si < num_stations; si++) {
			if (stations[si].frequency < lo)
				lo = stations[si].frequency;
			if (stations[si].frequency > hi)
				hi = stations[si].frequency;
		}
		fprintf(stderr, "Several stations on one SDR: give its sample rate (--sdr-samplerate), at least about %.0f S/s for %.4f .. %.4f MHz (75 %% of it usable), use '-h' for help!\n",
			(hi - lo + 2 * 240000.0) / 0.75, lo / 1e6, hi / 1e6);
		return -EINVAL;
	}
	if (num_stations == 1)
		station_rate_hint();
	/* the multiplex as a file: one FM station; read from it, no SDR */
	if (mpx_in_file || mpx_rx_out || mpx_tx_out) {
		st->radio_opts.mpx_scale = mpx_scale;
		st->radio_opts.mpx_rx_out = mpx_rx_out;
		st->radio_opts.mpx_tx_out = mpx_tx_out;
		st->radio_opts.mpx_out_rate = mpx_rate;
	}
	if (mpx_in_file) {
		rc = main_mpx_input();
		if (rc < 0)
			return rc;
	} else {
		rc = sdr_configure(st->iq_rate);
		if (rc < 0)
			return rc;
		if (rc == 0) {
			fprintf(stderr, "Please select SDR, use '-h' for help!\n");
			exit(EXIT_FAILURE);
		}

		for (si = 0; si < num_stations; si++) {
			st = &stations[si];
			station_log(st);
			station_signal();
		}
		station_log(NULL);
		st = &stations[0];
	}

	main_directions(&any_rx, &any_tx);

	if (num_stations > 1 && stations_refused() < 0)
		return -EINVAL;

	/* one FM station on its own band: the band's linear-phase channel filter
	 * (sdr_set_rx_band_filter() below) replaces the FM demodulator's IIR */
	if (num_stations == 1 && st->rx && st->modulation == MODULATION_FM && !sdr_config->backend)
		st->radio_opts.rx_band_filtered = 1;

	for (si = 0; si < num_stations; si++) {
		station_log(&stations[si]);
		rc = station_init(&stations[si]);
		station_log(NULL);
		num_started = si + 1;
		if (rc < 0)
			goto error;
	}

	/* real time priority */
	if (rt_prio > 0) {
		struct sched_param schedp;
		int rc;

		memset(&schedp, 0, sizeof(schedp));
		schedp.sched_priority = rt_prio;
		rc = sched_setscheduler(0, SCHED_RR, &schedp);
		if (rc) {
			fprintf(stderr, "Error setting SCHED_RR with prio %d\n", rt_prio);
			goto error;
		}
	}

	if (main_open_sdr(&sdr, any_rx, any_tx) < 0) {
		exit_rc = 1;
		goto error;
	}

	/* prepare terminal (the keys: one station only) */
	tcgetattr(0, &term_orig);
	term = term_orig;
	if (num_stations == 1) {
		term.c_lflag &= ~(ISIG|ICANON|ECHO);
		term.c_cc[VMIN]=1;
		term.c_cc[VTIME]=2;
		tcsetattr(0, TCSANOW, &term);
	}

	/* catch signals */
	wave_set_fatal_handler(wave_fatal);
	signal(SIGINT, sighandler);
	signal(SIGHUP, sighandler);
	signal(SIGTERM, sighandler);
	signal(SIGPIPE, sighandler);

	main_control_add(sdr);

	printf("Starting radio...\n");
	for (si = 0; si < num_stations; si++) {
		rc = radio_start(&stations[si].radio);
		if (rc < 0) {
			fprintf(stderr, "Failed to start radio's streaming, exitting!\n");
			goto error_start;
		}
	}

	while (!quit) {
		/* Adaptive sleep: shorter when TX buffer needs feeding.
		 * In TX mode the write thread drains the ring buffer continuously;
		 * sleeping a full 1ms risks starving the hardware (UHD underruns).
		 * Use 100us when TX is active to keep the buffer fed.
		 * In RX-only mode, use 250us to reduce ring buffer pressure
		 * and avoid SDR-side overflow on high sample rate devices. */
		/* an IQ file read fast: no sleep (its samples are there as fast as they are taken) */
		if (sdr_file_fast())
			;
		else if (any_tx)
			usleep(100);
		else
			usleep(250);
		/* an IQ file device: played out (exit 0), or failed */
		if (sdr_finished()) {
			LOGP(DSDR, LOGL_NOTICE, "The IQ file device has ended (read, or the time written), quitting.\n");
			break;
		}
		/* the multiplex file read (and its drain), or failed */
		if (mpx_in_file && sdr_file_rx_ended()) {
			LOGP(DSDR, LOGL_NOTICE, "The multiplex file has ended, quitting.\n");
			if (sdr_file_rx_failed())
				exit_rc = 1;
			break;
		}
		if (sdr_fatal()) {
			exit_rc = sdr_fatal();
			sdr_control_fatal(exit_rc);
			break;
		}

		control_poll(control_time());

		if (num_stations > 1) {
			main_report_bands(sdr, &server_poll, &band_report);
			for (si = 0; si < num_stations; si++) {
				station_log(&stations[si]);
				rc = station_poll(&stations[si], sdr);
				station_log(NULL);
				if (rc < 0)
					break;
			}
			if (rc < 0)
				break;
			/* no keys with several stations: the terminal is left
			 * as it is, CTRL+c is SIGINT (the keys are one station's
			 * operations: the status and control interface,
			 * docs/RADIO-STATIONS.md piece 8) */
			continue;
		}

		rc = station_poll(st, sdr);
		if (rc < 0)
			break;
		if (rc > 0)
			continue;

		/* process keyboard input */
next_char:
		c = get_char();
		if (main_key(c))
			goto next_char;
	}

error_start:
	/* reset signals */
	signal(SIGINT, SIG_DFL);
	signal(SIGHUP, SIG_DFL);
	signal(SIGTERM, SIG_DFL);
	signal(SIGPIPE, SIG_DFL);

	display_measurements_on(0);
	display_spectrum_on(0);
	display_wave_on(0);
	display_iq_on(0);

	/* reset terminal */
	if (num_stations == 1)
		tcsetattr(0, TCSANOW, &term_orig);
	
error:
	control_exit_code((!exit_rc && wave_fatal_error()) ? 1 : exit_rc);
	main_close(sdr, num_started);

	return exit_rc;
}

void osmo_cc_set_log_cat(int __attribute__((unused)) cc_log_cat) {}

