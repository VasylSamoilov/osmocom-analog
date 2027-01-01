/* SoapySDR device access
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

/* how time stamp process works:
 *
 * TX and RX time stamps are not valid in the beginning.
 *
 * If a first chunk is received from SDR, RX time becomes valid. The duration
 * of the received chunk is added to the RX time stamp, so it becomes the time
 * of the next expected chunk.
 *
 * If a RX time stamp is valid and first chunk is to be transmitted (tosend()
 * is called), TX time stamp becomes valid and is set to RX time stamp, but
 * advanced by the duration of the buffer size. tosend() always returns
 * the number of samples that are needed, to make TX time stamp advance RX time
 * stamp by given buffer size.
 *
 * If chunk is transmitted to SDR, the TX time stamp is advanced by the
 * duration of the transmitted chunk.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <pthread.h>
#include <unistd.h>
#include <dlfcn.h>
#include <SoapySDR/Device.h>
#include <SoapySDR/Formats.h>
#include <SoapySDR/Errors.h>
#include <SoapySDR/Time.h>
#include "../libsample/sample.h"
#include "sdr.h"
#include "soapy.h"
#include "sdr_config.h"
#include "sdr_cal.h"
#include "sdr_status.h"
#include "sdr_lo.h"
#include "rtl_centre.h"
#include "../liblogging/logging.h"
#include "../liboptions/options.h"

extern int sdr_rx_overflow;

/* test: every TX write fails 5-8 s after the first (as libsdr/uhd.c) */
#ifndef TEST_TX_FAIL
#define TEST_TX_FAIL 0
#endif

/* Per-device instance holding all state that was previously module-level static */
typedef struct soapy_instance {
	SoapySDRDevice		*sdr;
	SoapySDRStream		*txStream;
	SoapySDRStream		*rxStream;
	double			samplerate;
	long long		rx_timeNs;	/* time_base + the ticks' time (SoapySDR_ticksToTimeNs) */
	long long		tx_timeNs;
	long long		rx_tick;	/* the next RX sample, in samples since time_base */
	long long		tx_tick;	/* the next TX sample */
	long long		time_base;	/* ns: the device time of tick 0 (its first RX time stamp) */
	long long		tx_anchor;	/* ns: tx_timeNs = tx_anchor + the time of tx_tick */
	SoapySDRKwargs		tune_args;	/* the user's, kept for every retune */
	size_t			channel;
	double			lo_off[2];	/* the LO offset per direction (SOAPY_SDR_TX, _RX), 0 when not applied */
	int			use_time_stamps;
	int			hw_time;	/* the driver's RX time stamps: 0 being checked, 1 follow the
						 * samples (used), -1 do not (software clock) */
	int			hw_reads, hw_match;	/* the check: reads, those whose time stamp
						 * followed the samples */
	int			rx_valid;
	int			tx_valid;
	int			software_clock;
	struct timespec		software_base_ts;
	int			tx_samps_per_buff;
	int			rx_samps_per_buff;
	int			networked;	/* reached over the network: its transport delay is not known */
	enum sdr_duplex		duplex;
	pthread_mutex_t		timestamp_mutex;
	double			ppm_manual_rx;	/* correction of the RX frequencies, ppm */
	double			ppm_manual_tx;	/* correction of the TX frequencies, ppm */
	int			tx_status_unsupported; /* readStreamStatus() not implemented by driver */
	long long		rx_gap;		/* samples lost before the last packet, not yet filled */
	long long		tx_dropped;	/* TX samples not sent (failed writes), their time passed */
	double			tx_fail_since;	/* monotonic time of the first failed write, 0: writes work */
	double			tx_fail_logged;	/* last 'still failing' line */
	long long		tx_fail_dropped;/* tx_dropped when the failure began */
	unsigned long		tx_fail_writes;	/* failed writes of this failure */
	/* RTL-SDR via SoapyRTLSDR: its stream's centre lands off the frequency asked for; an NCO
	 * on what is received takes it back (rtl_centre.c, as for --sdr-rx-rtl) */
	rtl_centre_t		rtl;
} soapy_instance_t;

/* the RTL's centre after a tune, a rate or a bandwidth change */
static void soapy_rtl_update(soapy_instance_t *inst)
{
	inst->rtl.rate = inst->samplerate;
	rtl_centre_update(&inst->rtl);
}

static double soapy_mono_time(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

/* TX write state, logged when it changes (as libsdr/uhd.c) */
static void soapy_tx_write_failed(soapy_instance_t *inst, int error)
{
	double now = soapy_mono_time();

	inst->tx_fail_writes++;
	if (!inst->tx_fail_since) {
		inst->tx_fail_since = now;
		inst->tx_fail_logged = now;
		inst->tx_fail_dropped = inst->tx_dropped;
		LOGP(DSOAPY, LOGL_ERROR, "TX writes fail (error=%d): %s - samples are dropped until they work again\n",
		     error, error ? SoapySDR_errToStr(error) : "nothing sent");
		return;
	}
	if (now - inst->tx_fail_logged >= 5.0) {
		inst->tx_fail_logged = now;
		LOGP(DSOAPY, LOGL_ERROR, "TX writes still fail after %.0f s (%lu failed, %.1f s of samples dropped): %s\n",
		     now - inst->tx_fail_since, inst->tx_fail_writes,
		     (inst->tx_dropped - inst->tx_fail_dropped) / inst->samplerate,
		     error ? SoapySDR_errToStr(error) : "nothing sent");
	}
}

static void soapy_tx_write_ok(soapy_instance_t *inst)
{
	if (!inst->tx_fail_since)
		return;
	LOGP(DSOAPY, LOGL_NOTICE, "TX writes work again after %.1f s (%lu failed, %.3f s of samples dropped)\n",
	     soapy_mono_time() - inst->tx_fail_since, inst->tx_fail_writes,
	     (inst->tx_dropped - inst->tx_fail_dropped) / inst->samplerate);
	inst->tx_fail_since = 0;
	inst->tx_fail_writes = 0;
}

/* In single-device mode, both point to the same instance.
 * In split mode (future), they point to separate instances. */
static soapy_instance_t *soapy_tx_inst = NULL;
static soapy_instance_t *soapy_rx_inst = NULL;

static long long get_software_time_ns(soapy_instance_t *inst)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
	return (ts.tv_sec * 1000000000LL + ts.tv_nsec) -
	       (inst->software_base_ts.tv_sec * 1000000000LL + inst->software_base_ts.tv_nsec);
}

/* A setting read back: 1 the driver reports another value, 0 the same (or
 * nothing it can report: a getter that throws gives NAN through the C API;
 * logged once a what, the value is then taken as set) */
static int readback_off(const char *what, double got, double want, double tol)
{
	static char logged[16][32];
	int i;

	if (isfinite(got))
		return fabs(got - want) > tol;
	for (i = 0; i < 16 && logged[i][0]; i++) {
		if (!strcmp(logged[i], what))
			return 0;
	}
	if (i < 16)
		snprintf(logged[i], sizeof(logged[i]), "%s", what);
	LOGP(DSOAPY, LOGL_NOTICE, "%s: the driver does not report it back; taken as set (%g)\n", what, want);
	return 0;
}

/* a name a driver reports, NULL as "" */
static const char *soapy_str(const char *s)
{
	return s ? s : "";
}

/* samples <-> ns at the instance's rate, SoapySDR's own conversion (exact at
 * any rate, no whole number of ns per sample needed) */
static long long ticks_ns(const soapy_instance_t *inst, long long ticks)
{
	return SoapySDR_ticksToTimeNs(ticks, inst->samplerate);
}

static long long ns_ticks(const soapy_instance_t *inst, long long ns)
{
	return SoapySDR_timeNsToTicks(ns, inst->samplerate);
}

/* the driver's RX time stamps are used only if they follow the samples read:
 * this many reads checked, at least HW_CHECK_OK of them within a sample */
#define HW_CHECK_READS	64
#define HW_CHECK_OK	56

/* TX stream status reads a poll: more is a status that does not clear */
#define SOAPY_STATUS_MAX	256

/* TX time: an anchor and the samples since, so it carries no rounding */
static void tx_time_set(soapy_instance_t *inst, long long anchor_ns, long long tick)
{
	inst->tx_anchor = anchor_ns;
	inst->tx_tick = tick;
	inst->tx_timeNs = anchor_ns + ticks_ns(inst, tick);
}

static void tx_time_advance(soapy_instance_t *inst, long long samples)
{
	inst->tx_tick += samples;
	inst->tx_timeNs = inst->tx_anchor + ticks_ns(inst, inst->tx_tick);
}

static void init_software_clock(soapy_instance_t *inst)
{
	clock_gettime(CLOCK_MONOTONIC_RAW, &inst->software_base_ts);
	inst->rx_timeNs = 0;
	inst->rx_valid = 1;
	inst->software_clock = 1;
	LOGP(DSOAPY, LOGL_NOTICE, "Using software clock (may drift relative to SDR sample clock)\n");
}

static int parse_args(SoapySDRKwargs *args, const char *_args_string)
{
	char *args_string = options_strdup(_args_string), *key, *val;

	memset(args, 0, sizeof(*args));
	while (args_string && *args_string) {
		key = args_string;
		val = strchr(key, '=');
		if (!val) {
			LOGP(DSOAPY, LOGL_ERROR, "Error parsing SDR args: No '=' after key\n");
			soapy_close();
			return -EIO;
		}
		*val++ = '\0';
		args_string = strchr(val, ',');
		if (args_string)
			*args_string++ = '\0';
		LOGP(DSOAPY, LOGL_DEBUG, "SDR device args: key='%s' value='%s'\n", key, val);
		SoapySDRKwargs_set(args, key, val);
	}

	return 0;
}

/* Helper to assign instance for cleanup on error during soapy_open.
 * In split mode, only assign to the appropriate pointer based on what's being opened. */
static void assign_instance_for_cleanup(soapy_instance_t *inst, double tx_frequency, double rx_frequency)
{
	if (tx_frequency && !rx_frequency) {
		/* TX-only: assign to TX instance */
		soapy_tx_inst = inst;
	} else if (rx_frequency && !tx_frequency) {
		/* RX-only: assign to RX instance */
		soapy_rx_inst = inst;
	} else {
		/* Both or neither: assign to both */
		soapy_tx_inst = soapy_rx_inst = inst;
	}
}

/* A driver may accept the OFFSET tune argument and ignore it (no baseband / digital tuner, e.g. RTL-SDR,
 * PlutoSDR): read back where the RF part really is. Applied, the device moves its DC spike (LO leakage) away
 * at no cost to us. Not applied, the spike stays at the center frequency, which our channel placement keeps
 * off the channels (one channel: one channel bandwidth off the center; several: between two of them). */
static int has_tuning_stage(SoapySDRDevice *sdr, int direction, size_t channel)
{
	char **names;
	size_t length = 0, i;
	int found = 0;

	names = SoapySDRDevice_listFrequencies(sdr, direction, channel, &length);
	for (i = 0; i < length; i++) {
		/* RF is the LO itself, CORR a PPM correction (not a frequency) */
		if (strcasecmp(names[i], "RF") && strcasecmp(names[i], "CORR"))
			found = 1;
	}
	SoapySDRStrings_clear(&names, length);
	return found;
}

/* the directions whose LO offset was asked but not applied (1 TX, 2 RX) */
static int soapy_lo_dropped_mask;

int soapy_lo_dropped(void)
{
	return soapy_lo_dropped_mask;
}

void soapy_lo_dropped_clear(void)
{
	soapy_lo_dropped_mask = 0;
}

static void log_components(SoapySDRDevice *sdr, int direction, size_t channel, double frequency)
{
	const char *dir = (direction == SOAPY_SDR_RX) ? "RX" : "TX";
	char **names, list[256] = "";
	size_t length = 0, i;

	names = SoapySDRDevice_listFrequencies(sdr, direction, channel, &length);
	for (i = 0; i < length; i++) {
		size_t l = strlen(list);
		snprintf(list + l, sizeof(list) - l, "%s%s=%.0f", i ? " " : "", names[i],
			 SoapySDRDevice_getFrequencyComponent(sdr, direction, channel, names[i]));
	}
	SoapySDRStrings_clear(&names, length);
	LOGP(DSOAPY, LOGL_INFO, "%s frequency %.0f Hz, components: %s\n", dir, frequency, list[0] ? list : "(none listed)");
}

static int soapy_set_freq(soapy_instance_t *inst, int direction, double frequency, double offset)
{
	SoapySDRKwargs args;
	size_t i;
	int rc;

	memset(&args, 0, sizeof(args));
	for (i = 0; i < inst->tune_args.size; i++)
		SoapySDRKwargs_set(&args, inst->tune_args.keys[i], inst->tune_args.vals[i]);
	if (offset != 0.0) {
		char val[32];

		snprintf(val, sizeof(val), "%.0f", offset);
		SoapySDRKwargs_set(&args, "OFFSET", val);
	}
	rc = SoapySDRDevice_setFrequency(inst->sdr, direction, inst->channel, frequency, &args);
	SoapySDRKwargs_clear(&args);
	return rc;
}

/* Tune one direction, with its LO offset if the device applies it: the
 * driver gets OFFSET (the standard tune arg), and the offset counts as
 * applied only when the components read back so (sdr_lo_offset_applied():
 * the RF LO moved by it, the total on frequency). Otherwise it is tuned
 * again without (the LO on the carrier, its DC at the centre), the offset
 * is 0 from then on, and soapy_lo_dropped() says so. 0, or -errno. */
static int soapy_tune(soapy_instance_t *inst, int direction, double frequency)
{
	const char *dir = (direction == SOAPY_SDR_RX) ? "RX" : "TX";
	double *off = &inst->lo_off[direction == SOAPY_SDR_RX];
	double got;

	if (*off != 0.0 && !has_tuning_stage(inst->sdr, direction, inst->channel)) {
		/* Without a stage after the RF LO, SoapySDR puts the offset's
		 * remainder into the next component: an RTL-SDR got RF 1 MHz off
		 * and CORR (its PPM correction) = 1000000, "PLL not locked". */
		LOGP(DSOAPY, LOGL_NOTICE, "%s: the device has no tuning stage after its RF LO: LO offset %.0f Hz not used, its DC at the centre\n", dir, *off);
		*off = 0.0;
		soapy_lo_dropped_mask |= (direction == SOAPY_SDR_RX) ? 2 : 1;
	}
	if (soapy_set_freq(inst, direction, frequency, *off) != 0) {
		LOGP(DSOAPY, LOGL_ERROR, "Failed to set %s frequency to %.0f Hz\n", dir, frequency);
		return -EIO;
	}
	if (*off != 0.0) {
		double rf = SoapySDRDevice_getFrequencyComponent(inst->sdr, direction, inst->channel, "RF");
		double total = SoapySDRDevice_getFrequency(inst->sdr, direction, inst->channel);

		if (sdr_lo_offset_applied(frequency, *off, rf, total)) {
			LOGP(DSOAPY, LOGL_INFO, "%s LO offset %.0f Hz applied by the device (RF at %.0f Hz, the total %.0f Hz)\n", dir, *off, rf, total);
		} else {
			LOGP(DSOAPY, LOGL_NOTICE, "%s LO offset %.0f Hz not applied by the driver (RF at %.0f Hz, the total %.0f Hz; wanted %.0f and %.0f): tuned without it, its DC at the centre\n",
			     dir, *off, rf, total, frequency + *off, frequency);
			*off = 0.0;
			soapy_lo_dropped_mask |= (direction == SOAPY_SDR_RX) ? 2 : 1;
			if (soapy_set_freq(inst, direction, frequency, 0.0) != 0) {
				LOGP(DSOAPY, LOGL_ERROR, "Failed to set %s frequency to %.0f Hz\n", dir, frequency);
				return -EIO;
			}
		}
	}
	got = SoapySDRDevice_getFrequency(inst->sdr, direction, inst->channel);
	if (readback_off(direction == SOAPY_SDR_RX ? "RX frequency" : "TX frequency", got, frequency, 100.0)) {
		LOGP(DSOAPY, LOGL_ERROR, "Given %s frequency %.0f Hz is not supported, got %.0f Hz\n", dir, frequency, got);
		return -EINVAL;
	}
	log_components(inst->sdr, direction, inst->channel, frequency);
	return 0;
}

/* Does the open radio have the directions that are used? With TX only, *rx_frequency is set to 0 where the
 * RX stream gives the TX no time: the radio has no time stamps, or cannot receive while it sends.
 * The TX is then paced by the device, which takes samples as it sends them. Returns 0, or -ENOTSUP */
static int soapy_check_directions(soapy_instance_t *inst, size_t channel, const char *device_args, const char *stream_args, double tx_frequency, double *rx_frequency)
{
	int rx_channels = (int)SoapySDRDevice_getNumChannels(inst->sdr, SOAPY_SDR_RX);
	int tx_channels = (int)SoapySDRDevice_getNumChannels(inst->sdr, SOAPY_SDR_TX);
	const soapy_instance_t *other = tx_frequency ? soapy_rx_inst : soapy_tx_inst;
	int timed;

	inst->duplex = sdr_duplex(rx_channels, tx_channels, SoapySDRDevice_getFullDuplex(inst->sdr, SOAPY_SDR_RX, channel));
	if (tx_frequency && !tx_channels) {
		LOGP(DSOAPY, LOGL_ERROR, "This radio has no transmitter. Use another radio to send (--sdr-tx-soapy, --sdr-tx-device-args ...), or receive only.\n");
		return -ENOTSUP;
	}
	if (tx_frequency && *rx_frequency && sdr_config && sdr_config->rx_clock_only) {
		/* SoapyPlutoSDR gives time stamps only with this argument, and tells it once the stream is set up */
		timed = SoapySDRDevice_hasHardwareTime(inst->sdr, "") || strstr(device_args, "timestamp_every") || strstr(stream_args, "timestamp_every");
		if (inst->duplex == SDR_DUPLEX_FULL && timed) {
			LOGP(DSOAPY, LOGL_NOTICE, "TX only (-T): the RX stream stays as the clock of the time-stamped TX; nothing is received.\n");
		} else {
			LOGP(DSOAPY, LOGL_NOTICE, "TX only (-T): no RX stream, this radio %s.\n",
			     timed ? "does not receive while it sends" : "has no time stamps");
			sdr_config->rx_clock_only = 0;
			sdr_config->tx_only = 1;
			*rx_frequency = 0.0;
		}
	}
	if (*rx_frequency && !rx_channels) {
		LOGP(DSOAPY, LOGL_ERROR, "This radio has no receiver. Use another radio to receive (--sdr-rx-soapy, --sdr-rx-device-args ...), or send only.\n");
		return -ENOTSUP;
	}
	/* one radio given for both directions is the same device of SoapySDR */
	if (inst->duplex == SDR_DUPLEX_HALF && ((tx_frequency && *rx_frequency) || (other && other->sdr == inst->sdr))) {
		LOGP(DSOAPY, LOGL_ERROR, "This radio is half duplex: it cannot send and receive at the same time, as is needed here. "
		     "Use a second radio for one direction (--sdr-tx-soapy --sdr-tx-device-args ... with --sdr-rx-soapy --sdr-rx-device-args ...), or send only or receive only.\n");
		return -ENOTSUP;
	}
	return 0;
}

int soapy_open(size_t channel, const char *_device_args, const char *_stream_args, const char *_tune_args, const char *tx_antenna, const char *rx_antenna, const char *clock_source, double tx_frequency, double rx_frequency, double lo_offset, double rate, double tx_gain, double rx_gain, double tx_bandwidth, double rx_bandwidth, int timestamps)
{
	double got_rate, got_gain, got_bandwidth;
	const char *got_antenna, *got_clock;
	char serial[128] = "", port[64] = "";
	size_t num_channels;
	SoapySDRKwargs device_args;
	SoapySDRKwargs stream_args;
	SoapySDRKwargs tune_args;
	int rc;
	soapy_instance_t *inst;

	/* Allocate a new instance and zero-initialize */
	inst = calloc(1, sizeof(soapy_instance_t));
	if (!inst) {
		LOGP(DSOAPY, LOGL_ERROR, "Failed to allocate SoapySDR instance\n");
		return -ENOMEM;
	}

	/* time stamps at any rate: time is counted in samples and converted
	 * by SoapySDR_ticksToTimeNs(); the driver's are used once they are seen
	 * to follow the samples (soapy_receive()) */
	inst->use_time_stamps = timestamps;
	inst->samplerate = rate;

	/* parsing ARGS */
	LOGP(DSOAPY, LOGL_INFO, "Using device args \"%s\"\n", _device_args);
	rc = parse_args(&device_args, _device_args);
	if (rc < 0) {
		free(inst);
		return rc;
	}
	{
		const char *driver = SoapySDRKwargs_get(&device_args, "driver");
		const char *uri = SoapySDRKwargs_get(&device_args, "uri");

		inst->networked = (driver && !strcasecmp(driver, "remote")) || SoapySDRKwargs_get(&device_args, "remote")
				  || (uri && !strncasecmp(uri, "ip:", 3)) || SoapySDRKwargs_get(&device_args, "hostname")
				  || SoapySDRKwargs_get(&device_args, "addr");
	}
	LOGP(DSOAPY, LOGL_INFO, "Using stream args \"%s\"\n", _stream_args);
	rc = parse_args(&stream_args, _stream_args);
	if (rc < 0) {
		free(inst);
		return rc;
	}
	LOGP(DSOAPY, LOGL_INFO, "Using tune args \"%s\"\n", _tune_args);
	rc = parse_args(&tune_args, _tune_args);
	if (rc < 0) {
		free(inst);
		return rc;
	}

	/* the calibration store: the device's serial (and an RTL stick's USB
	 * port when its serial is generic), found before the device is opened
	 * and tuned (sdr_cal.h) */
	{
		SoapySDRKwargs *found;
		size_t n_found = 0;

		found = SoapySDRDevice_enumerate(&device_args, &n_found);
		if (found && n_found > 0) {
			const char *s = SoapySDRKwargs_get(&found[0], "serial");
			const char *d = SoapySDRKwargs_get(&found[0], "driver");

			if (s)
				snprintf(serial, sizeof(serial), "%s", s);
			if (d && !strcmp(d, "rtlsdr") && sdr_cal_serial_generic(serial)
			 && sdr_cal_rtl_port(serial, port, sizeof(port)) < 0)
				port[0] = '\0';
		}
		if (found)
			SoapySDRKwargsList_clear(found, n_found);
	}

	/* create SoapySDR device */
	inst->sdr = SoapySDRDevice_make(&device_args);
	if (!inst->sdr) {
		LOGP(DSOAPY, LOGL_ERROR, "Failed to create SoapySDR\n");
		assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
		soapy_close();
		return -EIO;
	}

	/* the tune args kept for retunes; the LO offset per direction (soapy_tune()) */
	inst->tune_args = tune_args;
	inst->channel = channel;
	inst->lo_off[0] = tx_frequency ? lo_offset : 0.0;
	inst->lo_off[1] = rx_frequency ? lo_offset : 0.0;

	/* RTL-SDR: the centre correction. (Its time stamps need no exception:
	 * SoapyRTLSDR up to 0.3.3 counts bytes, twice the samples, which the
	 * check in soapy_receive() finds and leaves; later ones count samples.) */
	{
		char *driver_key = SoapySDRDevice_getDriverKey(inst->sdr);
		if (driver_key) {
			if (strcasecmp(driver_key, "RTLSDR") == 0) {
				/* the centre correction (rtl_centre.c): the tuner from SoapyRTLSDR's
				 * hardware key ("R820T", "R828D", ...), the library SoapyRTLSDR loaded,
				 * the EEPROM strings by the stick's index */
				{
					char *tuner = SoapySDRDevice_getHardwareKey(inst->sdr);
					void *lib = dlopen("librtlsdr.so.0", RTLD_NOW | RTLD_NOLOAD);
					SoapySDRKwargs info = SoapySDRDevice_getHardwareInfo(inst->sdr);
					const char *index = SoapySDRKwargs_get(&info, "index");
					char m[256] = "", p[256] = "";
					const char *why;

					if (index)
						rtl_centre_usb_strings(lib, (unsigned)atoi(index), m, p);
					why = rtl_centre_refused(lib, tuner, m, p, &inst->rtl.v4);
					inst->rtl.allowed = !why;
					if (!why)
						rtl_centre_version(&inst->rtl, lib);
					if (why)
						LOGP(DSOAPY, LOGL_NOTICE, "RTL-SDR: %s, the stream's centre is not corrected (the PLL grid's error stays, up to 330 Hz at 900 MHz)\n", why);
					SoapySDRKwargs_clear(&info);
					if (lib)
						dlclose(lib);
					free(tuner);
				}
				/* Don't init software clock here - do it on first receive
				 * to avoid timing offset from device open to stream start */
			}
			free(driver_key);
		}
	}

	/* clock source */
	if (clock_source && clock_source[0]) {
		if (!strcasecmp(clock_source, "list")) {
			char **clocks;
			size_t clocks_length;
			int i;
			clocks = SoapySDRDevice_listClockSources(inst->sdr, &clocks_length);
			if (!clocks) {
				LOGP(DSOAPY, LOGL_ERROR, "Failed to request list of clock sources!\n");
				assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
				soapy_close();
				return -EIO;
			}
			if (clocks_length) {
				for (i = 0; i < (int)clocks_length; i++)
					LOGP(DSOAPY, LOGL_NOTICE, "Clock source: '%s'\n", clocks[i]);
				got_clock = SoapySDRDevice_getClockSource(inst->sdr);
				LOGP(DSOAPY, LOGL_NOTICE, "Default clock source: '%s'\n", got_clock);
			} else
				LOGP(DSOAPY, LOGL_NOTICE, "There are no clock sources configurable for this device.\n");
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return 1;
		}

		if (SoapySDRDevice_setClockSource(inst->sdr, clock_source) != 0) {
			LOGP(DSOAPY, LOGL_ERROR, "Failed to set clock source to '%s'\n", clock_source);
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EIO;
		}
		got_clock = SoapySDRDevice_getClockSource(inst->sdr);
		if (!!strcasecmp(clock_source, soapy_str(got_clock))) {
			LOGP(DSOAPY, LOGL_NOTICE, "Given clock source '%s' was accepted, but driver claims to use '%s'\n", clock_source, got_clock);
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EINVAL;
		}
	}
	/* the calibration store, before it is tuned: the correction belongs to the clock source */
	{
		char *source = SoapySDRDevice_getClockSource(inst->sdr);

		/* an empty name is the answer of a device without a choice */
		sdr_cal_device("soapy", serial, port, source ? source : SDR_CAL_CLOCK_UNKNOWN, tx_frequency != 0.0, rx_frequency != 0.0);
		free(source);
	}


	rc = soapy_check_directions(inst, channel, _device_args, _stream_args, tx_frequency, &rx_frequency);
	if (rc < 0) {
		assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
		soapy_close();
		return rc;
	}

	/* PPM frequency correction: the requested frequency is scaled, as with
	 * UHD. Not the driver's own correction: SoapyRTLSDR keeps it as the
	 * tuning component "CORR", which the following setFrequency() sets to 0
	 * again (measured: --sdr-ppm 10 moved the carrier by < 1 kHz at 932 MHz,
	 * readback RF=931950000 CORR=0). */
	if (sdr_config) {
		double rx_ppm_val = sdr_config->rx_ppm;
		double tx_ppm_val = sdr_config->tx_ppm;
		if (rx_frequency && rx_ppm_val != 0.0) {
			inst->ppm_manual_rx = rx_ppm_val;
			LOGP(DSOAPY, LOGL_INFO, "Applying RX PPM correction %.3f: %.0f Hz -> %.0f Hz\n", rx_ppm_val, rx_frequency, rx_frequency * (1.0 + rx_ppm_val / 1e6));
			rx_frequency = rx_frequency * (1.0 + rx_ppm_val / 1e6);
		}
		if (tx_frequency && tx_ppm_val != 0.0) {
			inst->ppm_manual_tx = tx_ppm_val;
			LOGP(DSOAPY, LOGL_INFO, "Applying TX PPM correction %.3f: %.0f Hz -> %.0f Hz\n", tx_ppm_val, tx_frequency, tx_frequency * (1.0 + tx_ppm_val / 1e6));
			tx_frequency = tx_frequency * (1.0 + tx_ppm_val / 1e6);
		}
	}

	if (rx_frequency) {
		/* get number of channels and check if requested channel is in range */
		num_channels = SoapySDRDevice_getNumChannels(inst->sdr, SOAPY_SDR_RX);
		LOGP(DSOAPY, LOGL_DEBUG, "We have %d RX channel, selecting channel #%d\n", (int)num_channels, (int)channel);
		if (channel >= num_channels) {
			LOGP(DSOAPY, LOGL_ERROR, "Requested channel #%d (capable of RX) does not exist. Please select channel %d..%d!\n", (int)channel, 0, (int)num_channels - 1);
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EIO;
		}

		/* antenna */
		if (rx_antenna && rx_antenna[0]) {
			if (!strcasecmp(rx_antenna, "list")) {
				char **antennas;
				size_t antennas_length;
				int i;
				antennas = SoapySDRDevice_listAntennas(inst->sdr, SOAPY_SDR_RX, channel, &antennas_length);
				if (!antennas) {
					LOGP(DSOAPY, LOGL_ERROR, "Failed to request list of RX antennas!\n");
					assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
					soapy_close();
					return -EIO;
				}
				for (i = 0; i < (int)antennas_length; i++)
					LOGP(DSOAPY, LOGL_NOTICE, "RX Antenna: '%s'\n", antennas[i]);
				got_antenna = SoapySDRDevice_getAntenna(inst->sdr, SOAPY_SDR_RX, channel);
				LOGP(DSOAPY, LOGL_NOTICE, "Default RX Antenna: '%s'\n", got_antenna);
				assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
				soapy_close();
				return 1;
			}

			if (SoapySDRDevice_setAntenna(inst->sdr, SOAPY_SDR_RX, channel, rx_antenna) != 0) {
				LOGP(DSOAPY, LOGL_ERROR, "Failed to set RX antenna to '%s'\n", rx_antenna);
				assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
				soapy_close();
				return -EIO;
			}
			got_antenna = SoapySDRDevice_getAntenna(inst->sdr, SOAPY_SDR_RX, channel);
			if (!!strcasecmp(rx_antenna, soapy_str(got_antenna))) {
				LOGP(DSOAPY, LOGL_NOTICE, "Given RX antenna '%s' was accepted, but driver claims to use '%s'\n", rx_antenna, got_antenna);
				assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
				soapy_close();
				return -EINVAL;
			}
		}

		/* set rate */
		if (SoapySDRDevice_setSampleRate(inst->sdr, SOAPY_SDR_RX, channel, rate) != 0) {
			LOGP(DSOAPY, LOGL_ERROR, "Failed to set RX rate to %.0f Hz\n", rate);
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EIO;
		}

		/* see what rate actually is */
		got_rate = SoapySDRDevice_getSampleRate(inst->sdr, SOAPY_SDR_RX, channel);
		if (readback_off("RX rate", got_rate, rate, 1.0)) {
			LOGP(DSOAPY, LOGL_ERROR, "Given RX rate %.3f Hz is not supported, try %.3f Hz\n", rate, got_rate);
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EINVAL;
		}
		/* the rate the driver reports (some read the hardware back, some echo
		 * what was asked): time is counted at it */
		if (!isfinite(got_rate) || got_rate <= 0.0)
			got_rate = rate;
		if (got_rate != rate)
			LOGP(DSOAPY, LOGL_INFO, "RX rate %.6f Hz (asked %.0f)\n", got_rate, rate);
		inst->samplerate = got_rate;

		if (rx_gain) {
			/* a given gain is a fixed gain: switch automatic gain off, the
			 * driver's default may be automatic (RTL-SDR) */
			if (SoapySDRDevice_hasGainMode(inst->sdr, SOAPY_SDR_RX, channel)) {
				if (SoapySDRDevice_setGainMode(inst->sdr, SOAPY_SDR_RX, channel, false) != 0)
					LOGP(DSOAPY, LOGL_NOTICE, "Failed to switch automatic RX gain off\n");
				else
					LOGP(DSOAPY, LOGL_INFO, "Automatic RX gain is off, the gain is fixed\n");
			}
			/* set gain */
			if (SoapySDRDevice_setGain(inst->sdr, SOAPY_SDR_RX, channel, rx_gain) != 0) {
				LOGP(DSOAPY, LOGL_ERROR, "Failed to set RX gain to %.0f\n", rx_gain);
				assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
				soapy_close();
				return -EIO;
			}

			/* see what gain actually is */
			got_gain = SoapySDRDevice_getGain(inst->sdr, SOAPY_SDR_RX, channel);
			if (readback_off("RX gain", got_gain, rx_gain, 0.001)) {
				LOGP(DSOAPY, LOGL_NOTICE, "Given RX gain %.3f is not supported, we use %.3f\n", rx_gain, got_gain);
				rx_gain = got_gain;
			}
		}

		/* hack to make limesdr tune rx to tx */
		if (tx_frequency == rx_frequency)
			rx_frequency += 1.0;

		/* set frequency */
		rc = soapy_tune(inst, SOAPY_SDR_RX, rx_frequency);
		if (rc) {
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return rc;
		}

		/* set bandwidth */
		if (rx_bandwidth > 0.0) {
		if (SoapySDRDevice_setBandwidth(inst->sdr, SOAPY_SDR_RX, channel, rx_bandwidth) != 0) {
			LOGP(DSOAPY, LOGL_ERROR, "Failed to set RX bandwidth to %.0f Hz\n", rx_bandwidth);
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EIO;
		}

		/* see what bandwidth actually is */
		got_bandwidth = SoapySDRDevice_getBandwidth(inst->sdr, SOAPY_SDR_RX, channel);
		if (readback_off("RX bandwidth", got_bandwidth, rx_bandwidth, 100.0)) {
			LOGP(DSOAPY, LOGL_NOTICE, "Given RX bandwidth %.0f Hz is not supported by device (got %.0f Hz), continuing anyway\n", rx_bandwidth, got_bandwidth);
		}
		}
		inst->rtl.freq = rx_frequency;
		inst->rtl.bw = rx_bandwidth;
		soapy_rtl_update(inst);

		/* set up streamer */
#ifdef SOAPY_0_8_0_OR_HIGHER
		if (!(inst->rxStream = SoapySDRDevice_setupStream(inst->sdr, SOAPY_SDR_RX, SOAPY_SDR_CF32, &channel, 1, &stream_args)))
#else
		if (SoapySDRDevice_setupStream(inst->sdr, &inst->rxStream, SOAPY_SDR_RX, SOAPY_SDR_CF32, &channel, 1, &stream_args) != 0)
#endif
		{
			LOGP(DSOAPY, LOGL_ERROR, "Failed to set RX streamer args\n");
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EIO;
		}

		/* get buffer sizes */
		inst->rx_samps_per_buff = SoapySDRDevice_getStreamMTU(inst->sdr, inst->rxStream);
		if (inst->rx_samps_per_buff == 0) {
			LOGP(DSOAPY, LOGL_ERROR, "Failed to get RX streamer sample buffer\n");
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EIO;
		}
	}

	if (tx_frequency) {
		/* get number of channels and check if requested channel is in range */
		num_channels = SoapySDRDevice_getNumChannels(inst->sdr, SOAPY_SDR_TX);
		LOGP(DSOAPY, LOGL_DEBUG, "We have %d TX channel, selecting channel #%d\n", (int)num_channels, (int)channel);
		if (channel >= num_channels) {
			LOGP(DSOAPY, LOGL_ERROR, "Requested channel #%d (capable of TX) does not exist. Please select channel %d..%d!\n", (int)channel, 0, (int)num_channels - 1);
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EIO;
		}

		/* antenna */
		if (tx_antenna && tx_antenna[0]) {
			if (!strcasecmp(tx_antenna, "list")) {
				char **antennas;
				size_t antennas_length;
				int i;
				antennas = SoapySDRDevice_listAntennas(inst->sdr, SOAPY_SDR_TX, channel, &antennas_length);
				if (!antennas) {
					LOGP(DSOAPY, LOGL_ERROR, "Failed to request list of TX antennas!\n");
					assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
					soapy_close();
					return -EIO;
				}
				for (i = 0; i < (int)antennas_length; i++)
					LOGP(DSOAPY, LOGL_NOTICE, "TX Antenna: '%s'\n", antennas[i]);
				got_antenna = SoapySDRDevice_getAntenna(inst->sdr, SOAPY_SDR_TX, channel);
				LOGP(DSOAPY, LOGL_NOTICE, "Default TX Antenna: '%s'\n", got_antenna);
				assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
				soapy_close();
				return 1;
			}

			if (SoapySDRDevice_setAntenna(inst->sdr, SOAPY_SDR_TX, channel, tx_antenna) != 0) {
				LOGP(DSOAPY, LOGL_ERROR, "Failed to set TX antenna to '%s'\n", tx_antenna);
				assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
				soapy_close();
				return -EIO;
			}
			got_antenna = SoapySDRDevice_getAntenna(inst->sdr, SOAPY_SDR_TX, channel);
			if (!!strcasecmp(tx_antenna, soapy_str(got_antenna))) {
				LOGP(DSOAPY, LOGL_NOTICE, "Given TX antenna '%s' was accepted, but driver claims to use '%s'\n", tx_antenna, got_antenna);
				assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
				soapy_close();
				return -EINVAL;
			}
		}

		/* set rate */
		if (SoapySDRDevice_setSampleRate(inst->sdr, SOAPY_SDR_TX, channel, rate) != 0) {
			LOGP(DSOAPY, LOGL_ERROR, "Failed to set TX rate to %.0f Hz\n", rate);
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EIO;
		}

		/* see what rate actually is */
		got_rate = SoapySDRDevice_getSampleRate(inst->sdr, SOAPY_SDR_TX, channel);
		if (readback_off("TX rate", got_rate, rate, 1.0)) {
			LOGP(DSOAPY, LOGL_ERROR, "Given TX rate %.3f Hz is not supported, try %.3f Hz\n", rate, got_rate);
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EINVAL;
		}
		/* the rate the driver reports (some read the hardware back, some echo
		 * what was asked): time is counted at it */
		if (!isfinite(got_rate) || got_rate <= 0.0)
			got_rate = rate;
		if (got_rate != rate)
			LOGP(DSOAPY, LOGL_INFO, "TX rate %.6f Hz (asked %.0f)\n", got_rate, rate);
		inst->samplerate = got_rate;

		if (tx_gain) {
			/* set gain */
			if (SoapySDRDevice_setGain(inst->sdr, SOAPY_SDR_TX, channel, tx_gain) != 0) {
				LOGP(DSOAPY, LOGL_ERROR, "Failed to set TX gain to %.0f\n", tx_gain);
				assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
				soapy_close();
				return -EIO;
			}

			/* see what gain actually is */
			got_gain = SoapySDRDevice_getGain(inst->sdr, SOAPY_SDR_TX, channel);
			if (readback_off("TX gain", got_gain, tx_gain, 0.001)) {
				LOGP(DSOAPY, LOGL_NOTICE, "Given TX gain %.3f is not supported, we use %.3f\n", tx_gain, got_gain);
				tx_gain = got_gain;
			}
		}

		/* set frequency */
		rc = soapy_tune(inst, SOAPY_SDR_TX, tx_frequency);
		if (rc) {
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return rc;
		}

		/* set bandwidth */
		if (tx_bandwidth > 0.0) {
		if (SoapySDRDevice_setBandwidth(inst->sdr, SOAPY_SDR_TX, channel, tx_bandwidth) != 0) {
			LOGP(DSOAPY, LOGL_ERROR, "Failed to set TX bandwidth to %.0f Hz\n", tx_bandwidth);
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EIO;
		}

		/* see what bandwidth actually is */
		got_bandwidth = SoapySDRDevice_getBandwidth(inst->sdr, SOAPY_SDR_TX, channel);
		if (readback_off("TX bandwidth", got_bandwidth, tx_bandwidth, 100.0)) {
			LOGP(DSOAPY, LOGL_NOTICE, "Given TX bandwidth %.0f Hz is not supported by device (got %.0f Hz), continuing anyway\n", tx_bandwidth, got_bandwidth);
		}
		}

		/* set up streamer */
#ifdef SOAPY_0_8_0_OR_HIGHER
		if (!(inst->txStream = SoapySDRDevice_setupStream(inst->sdr, SOAPY_SDR_TX, SOAPY_SDR_CF32, &channel, 1, &stream_args)))
#else
		if (SoapySDRDevice_setupStream(inst->sdr, &inst->txStream, SOAPY_SDR_TX, SOAPY_SDR_CF32, &channel, 1, &stream_args) != 0)
#endif
		{
			LOGP(DSOAPY, LOGL_ERROR, "Failed to set TX streamer args\n");
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EIO;
		}

		/* get buffer sizes */
		inst->tx_samps_per_buff = SoapySDRDevice_getStreamMTU(inst->sdr, inst->txStream);
		if (inst->tx_samps_per_buff == 0) {
			LOGP(DSOAPY, LOGL_ERROR, "Failed to get TX streamer sample buffer\n");
			assign_instance_for_cleanup(inst, tx_frequency, rx_frequency);
			soapy_close();
			return -EIO;
		}
	}

	/* create mutex for time stamp protection */
	rc = pthread_mutex_init(&inst->timestamp_mutex, NULL);
	if (rc < 0) {
		LOGP(DSOAPY, LOGL_ERROR, "Mutex init failed!\n");
		free(inst);
		return rc;
	}

	/* Assign instance based on what was configured (TX, RX, or both) */
	if (tx_frequency && !rx_frequency) {
		/* TX-only call (split mode TX device) */
		soapy_tx_inst = inst;
		LOGP(DSOAPY, LOGL_DEBUG, "Assigned TX instance (split mode)\n");
	} else if (rx_frequency && !tx_frequency) {
		/* RX-only call (split mode RX device) */
		soapy_rx_inst = inst;
		LOGP(DSOAPY, LOGL_DEBUG, "Assigned RX instance (split mode)\n");
	} else {
		/* Single-device mode: both TX and RX point to the same instance */
		soapy_tx_inst = soapy_rx_inst = inst;
	}

	return 0;
}

/* start streaming */
int soapy_start(void)
{
	/* enable rx stream if configured */
	if (soapy_rx_inst && soapy_rx_inst->rxStream) {
		if (SoapySDRDevice_activateStream(soapy_rx_inst->sdr, soapy_rx_inst->rxStream, 0, 0, 0) != 0) {
			LOGP(DSOAPY, LOGL_ERROR, "Failed to issue RX stream command\n");
			return -EIO;
		}
	}

	/* enable tx stream if configured */
	if (soapy_tx_inst && soapy_tx_inst->txStream) {
		if (SoapySDRDevice_activateStream(soapy_tx_inst->sdr, soapy_tx_inst->txStream, 0, 0, 0) != 0) {
			LOGP(DSOAPY, LOGL_ERROR, "Failed to issue TX stream command\n");
			return -EIO;
		}
	}

	/* TX-only mode: no RX stream to provide clock, use software clock */
	if (soapy_tx_inst && soapy_tx_inst->txStream && !(soapy_rx_inst && soapy_rx_inst->rxStream)) {
		init_software_clock(soapy_tx_inst);
	}

	/* Split mode: TX and RX on different devices, initialize software clock on TX instance */
	if (sdr_config && sdr_config->split_mode && soapy_tx_inst && soapy_tx_inst->txStream) {
		init_software_clock(soapy_tx_inst);
	}

	return 0;
}

void soapy_close(void)
{
	LOGP(DSOAPY, LOGL_DEBUG, "Clean up SoapySDR\n");
	if (soapy_tx_inst) {
		if (soapy_tx_inst->txStream) {
			SoapySDRDevice_deactivateStream(soapy_tx_inst->sdr, soapy_tx_inst->txStream, 0, 0);
			SoapySDRDevice_closeStream(soapy_tx_inst->sdr, soapy_tx_inst->txStream);
			soapy_tx_inst->txStream = NULL;
		}
		if (soapy_tx_inst == soapy_rx_inst) {
			/* single-device mode: also free RX resources from same instance */
			if (soapy_tx_inst->rxStream) {
				SoapySDRDevice_deactivateStream(soapy_tx_inst->sdr, soapy_tx_inst->rxStream, 0, 0);
				SoapySDRDevice_closeStream(soapy_tx_inst->sdr, soapy_tx_inst->rxStream);
				soapy_tx_inst->rxStream = NULL;
			}
		}
		if (soapy_tx_inst->sdr) {
			SoapySDRDevice_unmake(soapy_tx_inst->sdr);
			soapy_tx_inst->sdr = NULL;
			pthread_mutex_destroy(&soapy_tx_inst->timestamp_mutex);
		}
		SoapySDRKwargs_clear(&soapy_tx_inst->tune_args);
		free(soapy_tx_inst);
	}
	if (soapy_rx_inst && soapy_rx_inst != soapy_tx_inst) {
		/* split mode: free RX instance separately */
		if (soapy_rx_inst->rxStream) {
			SoapySDRDevice_deactivateStream(soapy_rx_inst->sdr, soapy_rx_inst->rxStream, 0, 0);
			SoapySDRDevice_closeStream(soapy_rx_inst->sdr, soapy_rx_inst->rxStream);
			soapy_rx_inst->rxStream = NULL;
		}
		if (soapy_rx_inst->sdr) {
			SoapySDRDevice_unmake(soapy_rx_inst->sdr);
			soapy_rx_inst->sdr = NULL;
			pthread_mutex_destroy(&soapy_rx_inst->timestamp_mutex);
		}
		SoapySDRKwargs_clear(&soapy_rx_inst->tune_args);
		free(soapy_rx_inst);
	}
	soapy_tx_inst = soapy_rx_inst = NULL;
}
/* Another RX rate on the open device (RX only): the stream deactivated,
 * rate and analog bandwidth set, the stream activated again. The receive
 * time line restarts. bandwidth 0: left as it is. */
int soapy_set_rx_rate(double rate, double bandwidth)
{
	soapy_instance_t *inst = soapy_rx_inst;
	double got_rate;

	if (!inst || !inst->sdr || !inst->rxStream)
		return -ENODEV;
	SoapySDRDevice_deactivateStream(inst->sdr, inst->rxStream, 0, 0);
	if (SoapySDRDevice_setSampleRate(inst->sdr, SOAPY_SDR_RX, 0, rate) != 0) {
		LOGP(DSOAPY, LOGL_ERROR, "Failed to set RX rate to %.0f Hz\n", rate);
		return -EIO;
	}
	got_rate = SoapySDRDevice_getSampleRate(inst->sdr, SOAPY_SDR_RX, 0);
	if (readback_off("RX rate", got_rate, rate, 1.0)) {
		LOGP(DSOAPY, LOGL_ERROR, "Given RX rate %.0f Hz is not supported, got %.0f Hz\n", rate, got_rate);
		return -EINVAL;
	}
	if (bandwidth > 0.0 && SoapySDRDevice_setBandwidth(inst->sdr, SOAPY_SDR_RX, 0, bandwidth) != 0)
		LOGP(DSOAPY, LOGL_NOTICE, "Failed to set RX bandwidth to %.0f Hz\n", bandwidth);
	inst->samplerate = (isfinite(got_rate) && got_rate > 0.0 && fabs(got_rate - rate) <= 1.0) ? got_rate : rate;
	inst->rx_valid = 0;
	inst->rx_gap = 0;
	/* time stamps checked again at the new rate */
	if (inst->hw_time > 0)
		inst->hw_time = 0;
	if (bandwidth > 0.0)
		inst->rtl.bw = bandwidth;
	soapy_rtl_update(inst);
	if (SoapySDRDevice_activateStream(inst->sdr, inst->rxStream, 0, 0, 0) != 0) {
		LOGP(DSOAPY, LOGL_ERROR, "Failed to activate the RX stream again\n");
		return -EIO;
	}
	LOGP(DSOAPY, LOGL_INFO, "RX rate set to %.0f Hz\n", got_rate);
	return 0;
}

/* What the device has set; 0 or -errno */
int soapy_get_front_end(int tx, struct sdr_front_end *f)
{
	soapy_instance_t *inst = tx ? soapy_tx_inst : soapy_rx_inst;
	int direction = tx ? SOAPY_SDR_TX : SOAPY_SDR_RX;
	SoapySDRRange range;
	char **antennas, *name;
	size_t i, num = 0, n = 0;

	if (!inst || !inst->sdr)
		return -ENODEV;
	f->gain = SoapySDRDevice_getGain(inst->sdr, direction, inst->channel);
	if (!tx && SoapySDRDevice_hasGainMode(inst->sdr, direction, inst->channel)
	 && SoapySDRDevice_getGainMode(inst->sdr, direction, inst->channel))
		f->gain = NAN;
	range = SoapySDRDevice_getGainRange(inst->sdr, direction, inst->channel);
	if (range.maximum > range.minimum) {
		f->gain_min = range.minimum;
		f->gain_max = range.maximum;
	}
	f->bandwidth = SoapySDRDevice_getBandwidth(inst->sdr, direction, inst->channel);
	if (f->bandwidth <= 0.0)
		f->bandwidth = NAN;
	name = SoapySDRDevice_getAntenna(inst->sdr, direction, inst->channel);
	snprintf(f->antenna, sizeof(f->antenna), "%s", soapy_str(name));
	free(name);
	antennas = SoapySDRDevice_listAntennas(inst->sdr, direction, inst->channel, &num);
	for (i = 0; antennas && i < num && n < sizeof(f->antennas); i++)
		n += snprintf(f->antennas + n, sizeof(f->antennas) - n, "%s%s", n ? " " : "", antennas[i]);
	SoapySDRStrings_clear(&antennas, num);
	return 0;
}

/* Another gain (dB) while the stream runs, the automatic gain is switched off; 0 or -errno */
int soapy_set_gain(int tx, double gain)
{
	soapy_instance_t *inst = tx ? soapy_tx_inst : soapy_rx_inst;
	int direction = tx ? SOAPY_SDR_TX : SOAPY_SDR_RX;

	if (!inst || !inst->sdr)
		return -ENODEV;
	if (!tx && SoapySDRDevice_hasGainMode(inst->sdr, direction, inst->channel)
	 && SoapySDRDevice_getGainMode(inst->sdr, direction, inst->channel)
	 && SoapySDRDevice_setGainMode(inst->sdr, direction, inst->channel, false) != 0)
		return -EIO;
	return SoapySDRDevice_setGain(inst->sdr, direction, inst->channel, gain) ? -EIO : 0;
}

/* Another analog bandwidth (Hz) while the stream runs; 0 or -errno */
int soapy_set_bandwidth(int tx, double bandwidth)
{
	soapy_instance_t *inst = tx ? soapy_tx_inst : soapy_rx_inst;

	if (!inst || !inst->sdr)
		return -ENODEV;
	if (SoapySDRDevice_setBandwidth(inst->sdr, tx ? SOAPY_SDR_TX : SOAPY_SDR_RX, inst->channel, bandwidth))
		return -EIO;
	if (!tx) {
		inst->rtl.bw = bandwidth;
		soapy_rtl_update(inst);
	}
	return 0;
}

/* Another antenna while the stream runs; 0 or -errno */
int soapy_set_antenna(int tx, const char *antenna)
{
	soapy_instance_t *inst = tx ? soapy_tx_inst : soapy_rx_inst;

	if (!inst || !inst->sdr)
		return -ENODEV;
	return SoapySDRDevice_setAntenna(inst->sdr, tx ? SOAPY_SDR_TX : SOAPY_SDR_RX, inst->channel, antenna) ? -EIO : 0;
}

/* Another ppm correction, from the next tune on; 0 or -errno */
int soapy_set_ppm(int tx, double ppm)
{
	soapy_instance_t *inst = tx ? soapy_tx_inst : soapy_rx_inst;

	if (!inst || !inst->sdr)
		return -ENODEV;
	if (tx)
		inst->ppm_manual_tx = ppm;
	else
		inst->ppm_manual_rx = ppm;
	return 0;
}

int soapy_set_rx_frequency(double frequency)
{
	soapy_instance_t *inst = soapy_rx_inst;
	double got_frequency;
	double corrected;
	int rc;

	if (!inst || !inst->sdr) {
		LOGP(DSOAPY, LOGL_ERROR, "Cannot set frequency: no device open\n");
		return -ENODEV;
	}

	/* apply manual PPM correction if device doesn't support setFrequencyCorrection */
	corrected = frequency;
	if (inst->ppm_manual_rx != 0.0)
		corrected = frequency * (1.0 + inst->ppm_manual_rx / 1e6);

	/* with the tune args and the LO offset of the open */
	rc = soapy_tune(inst, SOAPY_SDR_RX, corrected);
	if (rc)
		return rc;
	got_frequency = SoapySDRDevice_getFrequency(inst->sdr, SOAPY_SDR_RX, inst->channel);
	inst->rtl.freq = corrected;
	soapy_rtl_update(inst);

	LOGP(DSOAPY, LOGL_INFO, "RX frequency set to %.0f Hz\n", got_frequency);
	return 0;
}

int soapy_set_tx_frequency(double frequency)
{
	soapy_instance_t *inst = soapy_tx_inst;
	double got_frequency;
	double corrected;
	int rc;

	if (!inst || !inst->sdr) {
		LOGP(DSOAPY, LOGL_ERROR, "Cannot set TX frequency: no device open\n");
		return -ENODEV;
	}

	/* apply manual PPM correction if device doesn't support setFrequencyCorrection */
	corrected = frequency;
	if (inst->ppm_manual_tx != 0.0)
		corrected = frequency * (1.0 + inst->ppm_manual_tx / 1e6);

	/* with the tune args and the LO offset of the open */
	rc = soapy_tune(inst, SOAPY_SDR_TX, corrected);
	if (rc)
		return rc;
	got_frequency = SoapySDRDevice_getFrequency(inst->sdr, SOAPY_SDR_TX, inst->channel);

	LOGP(DSOAPY, LOGL_INFO, "TX frequency set to %.0f Hz\n", got_frequency);
	return 0;
}


/* TX timing comes from the host clock (TX-only, split mode or no hardware
 * time stamps). The host clock must not pace TX then: it drifts against
 * the device sample clock and drains the device FIFO. Pacing is done by
 * writeStream() backpressure instead. */
int soapy_tx_device_paced(void)
{
	if (!soapy_tx_inst || !soapy_tx_inst->txStream)
		return 0;
	return soapy_tx_inst->software_clock || (soapy_rx_inst && soapy_rx_inst->software_clock);
}

/* Collect pending TX stream status events without blocking, add them to the counters. */
void soapy_tx_poll_events(unsigned long *underflow, unsigned long *seq_error, unsigned long *time_error)
{
	/* Each status read is an event, until the driver has none pending. A
	 * driver whose status does not clear (LimeSuiteNG: the same at every
	 * read) never drains: a poll that does not drain within SOAPY_STATUS_MAX
	 * reads counts one event of each kind it saw, not every read (logged
	 * once). */
	static int level_logged;
	unsigned long n_under = 0, n_time = 0;
	size_t chan_mask;
	int flags, rc, i;
	long long time_ns;

	(void)seq_error;
	if (!soapy_tx_inst || !soapy_tx_inst->txStream || soapy_tx_inst->tx_status_unsupported)
		return;

	for (i = 0; i < SOAPY_STATUS_MAX; i++) {
		chan_mask = 0;
		flags = 0;
		time_ns = 0;
		rc = SoapySDRDevice_readStreamStatus(soapy_tx_inst->sdr, soapy_tx_inst->txStream, &chan_mask, &flags, &time_ns, 0);
		if (rc == SOAPY_SDR_NOT_SUPPORTED) {
			LOGP(DSOAPY, LOGL_NOTICE, "SDR TX: driver does not report stream status, no underflow counter\n");
			soapy_tx_inst->tx_status_unsupported = 1;
			break;
		}
		if (rc == SOAPY_SDR_UNDERFLOW)
			n_under++;
		else if (rc == SOAPY_SDR_TIME_ERROR)
			n_time++;
		else
			break;	/* timeout (nothing pending) or other status */
	}
	if (i == SOAPY_STATUS_MAX) {
		if (!level_logged) {
			level_logged = 1;
			LOGP(DSOAPY, LOGL_NOTICE, "SDR TX: the driver's stream status does not clear (%d reads in a row): counted once a poll while it stays\n",
			     SOAPY_STATUS_MAX);
		}
		n_under = !!n_under;
		n_time = !!n_time;
	}
	*underflow += n_under;
	*time_error += n_time;
}

/* the TX stream's MTU (samples a packet holds), 0: no TX stream */
int soapy_get_tx_mtu(void)
{
	if (!soapy_tx_inst || !soapy_tx_inst->txStream)
		return 0;
	return soapy_tx_inst->tx_samps_per_buff;
}

/* the RX stream's MTU (samples a packet holds), 0: no RX stream */
int soapy_get_rx_mtu(void)
{
	if (!soapy_rx_inst || !soapy_rx_inst->rxStream)
		return 0;
	return soapy_rx_inst->rx_samps_per_buff;
}

/* the device of that direction (tx 1: TX, 0: RX) is reached over the network (a remote driver, an
 * IP address or host name in the device args): 1, else 0 */
int soapy_networked(int tx)
{
	const soapy_instance_t *inst = tx ? soapy_tx_inst : soapy_rx_inst;

	return inst && inst->networked;
}

/* what the device of that direction can do */
enum sdr_duplex soapy_duplex(int tx)
{
	const soapy_instance_t *inst = tx ? soapy_tx_inst : soapy_rx_inst;

	return inst ? inst->duplex : SDR_DUPLEX_NONE;
}

/* 1: the driver's time stamps are used */
int soapy_time_stamps_used(void)
{
	return soapy_rx_inst && soapy_rx_inst->use_time_stamps && soapy_rx_inst->hw_time > 0 && !soapy_rx_inst->software_clock;
}

int soapy_send(float *buff, int num)
{
    	const void *buffs_ptr[1];
	int chunk;
	int sent = 0, count;
	int flags = 0;
	int split_mode = sdr_config && sdr_config->split_mode;
	static int send_logged = 0;

	if (!soapy_tx_inst || !soapy_tx_inst->txStream)
		return 0;

	if (!send_logged) {
		LOGP(DSOAPY, LOGL_NOTICE, "SOAPY_SEND: num=%d samplerate=%.6f%s\n",
		     num, soapy_tx_inst->samplerate, (soapy_tx_inst->use_time_stamps && soapy_rx_inst && soapy_rx_inst->hw_time > 0) ? ", timed (the device's clock)" : "");
		send_logged = 1;
	}

	while (num) {
		chunk = num;
		if (chunk > soapy_tx_inst->tx_samps_per_buff)
			chunk = soapy_tx_inst->tx_samps_per_buff;

		/* TX output level diagnostics via status objects */
		sdr_status_hw_tx_accumulate(buff, chunk, soapy_tx_inst->samplerate);

		/* write TX stream */
		buffs_ptr[0] = buff;
		/* In split mode, don't use hardware timestamps - we use software clock */
		if (soapy_tx_inst->use_time_stamps && !split_mode && soapy_rx_inst && soapy_rx_inst->hw_time > 0)
			flags |= SOAPY_SDR_HAS_TIME;
		count = SoapySDRDevice_writeStream(soapy_tx_inst->sdr, soapy_tx_inst->txStream, buffs_ptr, chunk, &flags, soapy_tx_inst->tx_timeNs, 1000000);
#if TEST_TX_FAIL
		{
			static struct timespec fail_t0;
			struct timespec fail_now;

			clock_gettime(CLOCK_MONOTONIC, &fail_now);
			if (!fail_t0.tv_sec)
				fail_t0 = fail_now;
			if (fail_now.tv_sec - fail_t0.tv_sec >= 5 && fail_now.tv_sec - fail_t0.tv_sec < 8)
				count = SOAPY_SDR_STREAM_ERROR;
		}
#endif
		/* 0 or a timeout: no room yet (a driver may return at once
		 * instead of blocking): again, until 1 s has passed without room */
		if (count == 0 || count == SOAPY_SDR_TIMEOUT) {
			double wait_start = soapy_mono_time();

			while ((count == 0 || count == SOAPY_SDR_TIMEOUT) && soapy_mono_time() - wait_start < 1.0) {
				usleep(100);
				flags = 0;
				if (soapy_tx_inst->use_time_stamps && !split_mode && soapy_rx_inst && soapy_rx_inst->hw_time > 0)
					flags |= SOAPY_SDR_HAS_TIME;
				count = SoapySDRDevice_writeStream(soapy_tx_inst->sdr, soapy_tx_inst->txStream, buffs_ptr, chunk, &flags, soapy_tx_inst->tx_timeNs, 100000);
			}
		}
		if (count <= 0) {
			LOGP(DSOAPY, LOGL_DEBUG, "Failed to write to TX streamer (error=%d)\n", count);
			soapy_tx_write_failed(soapy_tx_inst, count);
			break;
		}
		soapy_tx_write_ok(soapy_tx_inst);
		/* Update TX time for samples actually sent.
		 * When device paced, tosend() is not used and TX time is
		 * only a sample counter. */
		if (!soapy_tx_inst->tx_valid && soapy_tx_device_paced())
			soapy_tx_inst->tx_valid = 1;
		if (!soapy_tx_inst->tx_valid)
			LOGP(DSOAPY, LOGL_ERROR, "SDR TX: tosend() was not called before, please fix!\n");
		else {
			pthread_mutex_lock(&soapy_tx_inst->timestamp_mutex);
			tx_time_advance(soapy_tx_inst, count);
			pthread_mutex_unlock(&soapy_tx_inst->timestamp_mutex);
		}
		/* increment transmit counters */
		sent += count;
		buff += count * 2;
		num -= count;
	}

	/* Not sent: the samples are dropped, but their time passes as if sent
	 * (as libsdr/uhd.c) - TX time moves on, so the caller is not asked again
	 * for the same time; where a blocking write paces TX, wait their
	 * duration instead. */
	if (num > 0) {
		if (soapy_tx_inst->tx_valid) {
			pthread_mutex_lock(&soapy_tx_inst->timestamp_mutex);
			tx_time_advance(soapy_tx_inst, num);
			pthread_mutex_unlock(&soapy_tx_inst->timestamp_mutex);
		}
		soapy_tx_inst->tx_dropped += num;
		if (soapy_tx_device_paced())
			usleep((useconds_t)((double)num / soapy_tx_inst->samplerate * 1e6));
	}

	return sent;
}

/* read what we got, return 0, if buffer is empty, otherwise return the number of samples */
int soapy_receive(float *buff, int max)
{
    	void *buffs_ptr[1];
	int count;
	long long timeNs;
	int flags = 0;
	int num_to_read;
	int split_mode = sdr_config && sdr_config->split_mode;

	if (!soapy_rx_inst || !soapy_rx_inst->rxStream)
		return 0;

	if (max <= 0)
		return 0;
	/* read up to MTU, but no more than available buffer space */
	num_to_read = (max < soapy_rx_inst->rx_samps_per_buff) ? max : soapy_rx_inst->rx_samps_per_buff;
	/* read RX stream */
	buffs_ptr[0] = buff;
	count = SoapySDRDevice_readStream(soapy_rx_inst->sdr, soapy_rx_inst->rxStream, buffs_ptr, num_to_read, &flags, &timeNs, 0);
	if (count == SOAPY_SDR_OVERFLOW) {
		sdr_rx_overflow = 1;
		return 0;
	}
	if (count > 0)
		rtl_centre_apply(&soapy_rx_inst->rtl, buff, count);
	if (count > 0) {
		static int rx_debug_count = 0;
		
		/* Sample rate tracking */
		static long long rx_sample_total = 0;
		static double rx_rate_timer = 0;
		rx_sample_total += count;
		if (rx_rate_timer == 0.0) {
			struct timespec ts;
			clock_gettime(CLOCK_MONOTONIC, &ts);
			rx_rate_timer = ts.tv_sec + ts.tv_nsec / 1e9;
		} else {
			struct timespec ts;
			clock_gettime(CLOCK_MONOTONIC, &ts);
			double now = ts.tv_sec + ts.tv_nsec / 1e9;
			if (now - rx_rate_timer >= 1.0) {
				double actual_rate = rx_sample_total / (now - rx_rate_timer);
				LOGP(DSOAPY, LOGL_DEBUG, "RX RATE: actual=%.0f Hz (configured=%.0f Hz, diff=%.1f ppm)\n",
				     actual_rate, soapy_rx_inst->samplerate,
				     1e6 * (actual_rate - soapy_rx_inst->samplerate) / soapy_rx_inst->samplerate);
				rx_sample_total = 0;
				rx_rate_timer = now;
			}
		}
		/* Check if hardware timestamps are available */
		int has_hw_time = (flags & SOAPY_SDR_HAS_TIME) != 0;
		
		if (split_mode || !soapy_rx_inst->use_time_stamps || !has_hw_time || soapy_rx_inst->hw_time < 0) {
			/* AMPS/UHD-style software timing:
			 * Keep a monotonic sample-derived RX time in software mode and
			 * avoid wall-clock overflow inference (too sensitive with USB SDRs). */
			if (!soapy_rx_inst->software_clock) {
				if (has_hw_time && !soapy_rx_inst->use_time_stamps)
					LOGP(DSOAPY, LOGL_DEBUG, "SDR RX: Hardware timestamps disabled, using software clock.\n");
				else if (split_mode)
					LOGP(DSOAPY, LOGL_NOTICE, "SDR RX: Split mode using software clock.\n");
				else
					LOGP(DSOAPY, LOGL_NOTICE, "SDR RX: No hardware timestamps available, falling back to software clock.\n");
				init_software_clock(soapy_rx_inst);
			}

			if (!soapy_rx_inst->rx_valid) {
				soapy_rx_inst->rx_timeNs = 0;
				soapy_rx_inst->rx_tick = 0;
				soapy_rx_inst->time_base = 0;
				soapy_rx_inst->rx_valid = 1;
				LOGP(DSOAPY, LOGL_NOTICE, "RX INIT (software clock): count=%d samplerate=%.6f\n",
				     count, soapy_rx_inst->samplerate);
			}

			soapy_rx_inst->rx_tick += count;
			soapy_rx_inst->rx_timeNs = soapy_rx_inst->time_base + ticks_ns(soapy_rx_inst, soapy_rx_inst->rx_tick);
			sdr_status_hw_rx_accumulate(buff, count);
			return count;
		}
		/* else: use hardware timeNs from device */
		
		/* process RX time stamp: in samples since the first one */
		pthread_mutex_lock(&soapy_rx_inst->timestamp_mutex);
		if (!soapy_rx_inst->rx_valid) {
			soapy_rx_inst->time_base = timeNs;
			soapy_rx_inst->rx_tick = 0;
			soapy_rx_inst->rx_valid = 1;
			soapy_rx_inst->hw_reads = soapy_rx_inst->hw_match = 0;
			LOGP(DSOAPY, LOGL_INFO, "RX INIT: first_timeNs=%lld count=%d samplerate=%.6f\n",
			     timeNs, count, soapy_rx_inst->samplerate);
		}
		long long dev = ns_ticks(soapy_rx_inst, timeNs - soapy_rx_inst->time_base);
		long long lost = dev - soapy_rx_inst->rx_tick;

		if (soapy_rx_inst->hw_time == 0) {
			/* Do the driver's time stamps follow the samples read? (A
			 * driver may count something else, e.g. bytes, or report a
			 * time that does not move.) Checked over the first reads. */
			soapy_rx_inst->hw_reads++;
			if (llabs(lost) <= 1)
				soapy_rx_inst->hw_match++;
			if (soapy_rx_inst->hw_reads >= HW_CHECK_READS) {
				if (soapy_rx_inst->hw_match >= HW_CHECK_OK) {
					soapy_rx_inst->hw_time = 1;
					LOGP(DSOAPY, LOGL_NOTICE, "SDR RX: the driver's time stamps follow the samples (%d of %d reads): used, at %.6f S/s\n",
					     soapy_rx_inst->hw_match, soapy_rx_inst->hw_reads, soapy_rx_inst->samplerate);
				} else {
					soapy_rx_inst->hw_time = -1;
					soapy_rx_inst->use_time_stamps = 0;
					if (soapy_tx_inst == soapy_rx_inst)
						soapy_tx_inst->tx_valid = 0;
					LOGP(DSOAPY, LOGL_NOTICE, "SDR RX: the driver's time stamps do not follow the samples (%d of %d reads, the last %lld samples off): not used, the samples counted instead\n",
					     soapy_rx_inst->hw_match, soapy_rx_inst->hw_reads, lost);
					pthread_mutex_unlock(&soapy_rx_inst->timestamp_mutex);
					init_software_clock(soapy_rx_inst);
					soapy_rx_inst->rx_tick = count;
					soapy_rx_inst->time_base = 0;
					soapy_rx_inst->rx_timeNs = ticks_ns(soapy_rx_inst, count);
					sdr_status_hw_rx_accumulate(buff, count);
					return count;
				}
			}
		} else if (lost != 0) {
			if (rx_debug_count < 20) {
				LOGP(DSOAPY, LOGL_ERROR, "SDR RX overflow: %lld samples (time stamp %lld ns, expected %lld)\n",
				     lost, timeNs, soapy_rx_inst->time_base + ticks_ns(soapy_rx_inst, soapy_rx_inst->rx_tick));
				rx_debug_count++;
			}
			sdr_rx_overflow = 1;
			/* positive gap: lost samples, zero-filled by the caller.
			 * Negative or huge: time stamp jump, resync only. */
			if (lost > 0 && lost <= (long long)soapy_rx_inst->samplerate * 10)
				soapy_rx_inst->rx_gap += lost;
		}
		soapy_rx_inst->rx_tick = dev + count;
		soapy_rx_inst->rx_timeNs = soapy_rx_inst->time_base + ticks_ns(soapy_rx_inst, soapy_rx_inst->rx_tick);
		pthread_mutex_unlock(&soapy_rx_inst->timestamp_mutex);

		/* Raw RX sample diagnostics via status objects */
		sdr_status_hw_rx_accumulate(buff, count);
	}

	return count;
}

/* The device time (s) of the next TX sample, timed TX on the driver's time
 * stamps only: 0, or -1 */
int soapy_tx_dev_next(double *t)
{
	soapy_instance_t *tx = soapy_tx_inst, *rx = soapy_rx_inst;

	if (!tx || !rx || tx != rx || !tx->txStream || !tx->use_time_stamps || rx->hw_time <= 0 || !tx->tx_valid
	 || (sdr_config && sdr_config->split_mode))
		return -1;
	pthread_mutex_lock(&tx->timestamp_mutex);
	*t = tx->tx_timeNs / 1e9;
	pthread_mutex_unlock(&tx->timestamp_mutex);
	return 0;
}

/* The device time (s) of the next RX sample (after the last read), when the
 * driver's time stamps are used: 0, or -1 */
int soapy_rx_dev_next(double *t)
{
	soapy_instance_t *rx = soapy_rx_inst;

	if (!rx || !rx->rxStream || !rx->use_time_stamps || rx->hw_time <= 0 || !rx->rx_valid || rx->software_clock)
		return -1;
	pthread_mutex_lock(&rx->timestamp_mutex);
	*t = rx->rx_timeNs / 1e9;
	pthread_mutex_unlock(&rx->timestamp_mutex);
	return 0;
}

/* Return and clear the number of RX samples lost before the last packet
 * (hardware time stamp mode only, 0 otherwise). */
long soapy_rx_take_gap(void)
{
	long long gap;

	if (!soapy_rx_inst)
		return 0;
	pthread_mutex_lock(&soapy_rx_inst->timestamp_mutex);
	gap = soapy_rx_inst->rx_gap;
	soapy_rx_inst->rx_gap = 0;
	pthread_mutex_unlock(&soapy_rx_inst->timestamp_mutex);
	return (long)gap;
}

/* estimate number of samples that can be sent */
int soapy_get_tosend(int buffer_size)
{
	int tosend;
	static int debug_count = 0;

	if (!soapy_tx_inst)
		return 0;

	/* Split mode with software clock: independent timing based on wall clock.
	 * 
	 * tx_time tracks how much time we've "sent" - when we send N samples,
	 * tx_time advances by their time.
	 * 
	 * The goal is to keep tx_time ahead of now by buffer_duration.
	 * tosend = how many samples needed to reach that goal.
	 */
	if (sdr_config && sdr_config->split_mode && soapy_tx_inst->software_clock) {
		long long now_ns = get_software_time_ns(soapy_tx_inst);
		long long buffer_duration_ns = ticks_ns(soapy_tx_inst, buffer_size);
		long long target_tx_time_ns;
		static int underrun_count = 0;
		
		/* Initialize TX time on first call.
		 * Set tx_timeNs = now, target is now + buffer_duration.
		 * This means we need buffer_size samples to reach target. */
		if (!soapy_tx_inst->tx_valid) {
			tx_time_set(soapy_tx_inst, now_ns, 0);
			soapy_tx_inst->tx_valid = 1;
			LOGP(DSOAPY, LOGL_INFO, "SPLIT TX init: now_ns=%lld tx_timeNs=%lld target_headroom=%.3fms\n",
			     now_ns, now_ns, (double)buffer_duration_ns / 1000000.0);
			/* Return buffer_size on first call to build up headroom */
			return buffer_size;
		}
		
		/* Target: tx_timeNs should be (now + buffer_duration) ahead.
		 * tosend = the samples of (target - tx_time)
		 */
		target_tx_time_ns = now_ns + buffer_duration_ns;
		tosend = (int)ns_ticks(soapy_tx_inst, target_tx_time_ns - soapy_tx_inst->tx_timeNs);
		
		if (debug_count++ < 50 || (debug_count % 1000) == 0) {
			double ahead_ms = (double)(soapy_tx_inst->tx_timeNs - now_ns) / 1000000.0;
			LOGP(DSOAPY, LOGL_DEBUG, "SPLIT: now=%lld tx_time=%lld ahead=%.1fms tosend=%d\n",
			     now_ns, soapy_tx_inst->tx_timeNs, ahead_ms, tosend);
		}
		
		/* Allow up to 2x buffer_size for catch-up. */
		if (tosend > buffer_size * 2) {
			double behind_ms = (double)(target_tx_time_ns - soapy_tx_inst->tx_timeNs - buffer_duration_ns) / 1000000.0;
			underrun_count++;
			if (underrun_count <= 10 || (underrun_count % 100) == 0) {
				LOGP(DSOAPY, LOGL_NOTICE, "SPLIT TX catching up #%d: %.1f ms behind target (capping to 2x buf)\n",
				     underrun_count, behind_ms);
			}
			tosend = buffer_size * 2;
		}
		if (tosend < 0)
			tosend = 0;
		
		return tosend;
	}

	/* Update software clock if in use (TX-only or no HW timestamps) */
	if (soapy_rx_inst && soapy_rx_inst->software_clock) {
		soapy_rx_inst->rx_timeNs = get_software_time_ns(soapy_rx_inst);
	}

	/* if no RX time stamp is set, we must wait until we receive a valid time stamp */
	if (!soapy_rx_inst || !soapy_rx_inst->rx_valid)
		return 0;
	/* the driver's time stamps still being checked: TX waits (timed or not
	 * is decided then; a moment, HW_CHECK_READS reads) */
	if (soapy_rx_inst->use_time_stamps && !soapy_rx_inst->software_clock && soapy_rx_inst->hw_time == 0)
		return 0;

	/* RX time stamp is valid the first time, set the TX time stamp in advance */
	if (!soapy_tx_inst->tx_valid) {
		tx_time_set(soapy_tx_inst, soapy_rx_inst->rx_timeNs, buffer_size);
		soapy_tx_inst->tx_valid = 1;
		LOGP(DSOAPY, LOGL_DEBUG, "TX init: rx_timeNs=%lld tx_timeNs=%lld buffer_size=%d\n",
		     soapy_rx_inst->rx_timeNs, soapy_tx_inst->tx_timeNs, buffer_size);
		return 0;
	}

	/* we check how advance our transmitted time stamp is */
	pthread_mutex_lock(&soapy_tx_inst->timestamp_mutex);
	tosend = buffer_size - (int)ns_ticks(soapy_tx_inst, soapy_tx_inst->tx_timeNs - soapy_rx_inst->rx_timeNs);

	/* With TX time stamps, a packet stamped in the past is late and the
	 * device drops it: producing more samples cannot catch up, because
	 * tx_timeNs only moves on by the samples sent. Any deficit
	 * (tosend > buffer_size) needs a resync of tx_timeNs to
	 * rx_timeNs + buffer.
	 * Without time stamps, allow producing up to 2x buffer_size so the
	 * caller can catch up from small deficits; resync only when hopelessly
	 * behind (> 2x buffer = can't recover). */
	if (soapy_tx_inst->use_time_stamps && tosend > buffer_size) {
		LOGP(DSOAPY, LOGL_ERROR, "SDR TX late (%d samples behind), resync.\n", tosend - buffer_size);
		tx_time_set(soapy_tx_inst, soapy_rx_inst->rx_timeNs, buffer_size);
		tosend = buffer_size;
	} else if (tosend > buffer_size * 2) {
		LOGP(DSOAPY, LOGL_ERROR, "SDR TX underrun, resync.\n");
		if (!soapy_tx_inst->use_time_stamps) {
			tx_time_set(soapy_tx_inst, soapy_rx_inst->rx_timeNs, 0);
		}
		tosend = buffer_size;
	} else if (tosend > buffer_size) {
		static int catchup_count = 0;
		catchup_count++;
		if (catchup_count <= 10 || (catchup_count % 100) == 0)
			LOGP(DSOAPY, LOGL_NOTICE, "TX catching up #%d: %d samples behind, producing %d (buf=%d)\n",
				catchup_count, tosend - buffer_size, tosend, buffer_size);
	}
	pthread_mutex_unlock(&soapy_tx_inst->timestamp_mutex);

	/* race condition and routing errors may cause TX time stamps to be in advance of slightly more than buffer_size */
	if (tosend < 0)
		tosend = 0;

	return tosend;
}

/* Query supported sample rates and IF bandwidths from device in a single open.
 *
 * @param device_args   SoapySDR device arguments string
 * @param direction     SOAPY_SDR_TX (0) or SOAPY_SDR_RX (1)
 * @param channel       Channel number
 * @param rates_out     Output: supported sample rates (caller must free with sdr_rate_info_free)
 * @param bw_out        Output: supported IF bandwidths (caller must free), may be NULL
 * @return 0 on success (at least rates obtained), -1 on failure
 */
int soapy_query_device_info(const char *device_args, int direction, size_t channel, sdr_rate_info_t *rates_out, sdr_rate_info_t *bw_out)
{
	SoapySDRDevice *dev = NULL;
	SoapySDRKwargs args;
	size_t length = 0;
	double *rate_list = NULL;
	double *bw_list = NULL;
	SoapySDRRange *ranges = NULL;
	int got_rates = 0;
	size_t i;

	if (!rates_out)
		return -1;

	memset(rates_out, 0, sizeof(*rates_out));
	if (bw_out)
		memset(bw_out, 0, sizeof(*bw_out));

	LOGP(DSOAPY, LOGL_INFO, "Querying device '%s' (direction=%s, channel=%zu)\n",
	     device_args ? device_args : "(default)",
	     direction == SOAPY_SDR_TX ? "TX" : "RX", channel);

	/* Parse device args */
	memset(&args, 0, sizeof(args));
	if (device_args && device_args[0]) {
		char *args_copy = strdup(device_args);
		char *key, *val, *p = args_copy;
		while (p && *p) {
			key = p;
			val = strchr(key, '=');
			if (!val) break;
			*val++ = '\0';
			p = strchr(val, ',');
			if (p) *p++ = '\0';
			SoapySDRKwargs_set(&args, key, val);
		}
		free(args_copy);
	}

	/* Open device once for all queries */
	dev = SoapySDRDevice_make(&args);
	if (!dev) {
		LOGP(DSOAPY, LOGL_ERROR, "Failed to open SoapySDR device for query\n");
		SoapySDRKwargs_clear(&args);
		return -1;
	}

	/* --- Query IF bandwidths --- */
	if (bw_out) {
		length = 0;
		bw_list = SoapySDRDevice_listBandwidths(dev, direction, channel, &length);
		if (bw_list && length > 0) {
			LOGP(DSOAPY, LOGL_INFO, "Device %s supports %zu discrete bandwidths:\n",
			     direction == SOAPY_SDR_TX ? "TX" : "RX", length);

			bw_out->rates = malloc(length * sizeof(double));
			if (bw_out->rates) {
				memcpy(bw_out->rates, bw_list, length * sizeof(double));
				bw_out->num_rates = length;
				bw_out->is_continuous = 0;
				bw_out->min_rate = bw_out->max_rate = bw_list[0];
				for (i = 0; i < length; i++) {
					LOGP(DSOAPY, LOGL_INFO, "  BW %zu: %.0f Hz (%.3f MHz)\n",
					     i, bw_list[i], bw_list[i] / 1e6);
					if (bw_list[i] < bw_out->min_rate) bw_out->min_rate = bw_list[i];
					if (bw_list[i] > bw_out->max_rate) bw_out->max_rate = bw_list[i];
				}
			}
		} else {
			ranges = SoapySDRDevice_getBandwidthRange(dev, direction, channel, &length);
			if (ranges && length > 0) {
				bw_out->is_continuous = 1;
				bw_out->min_rate = ranges[0].minimum;
				bw_out->max_rate = ranges[0].maximum;
				bw_out->rates = NULL;
				bw_out->num_rates = 0;
				LOGP(DSOAPY, LOGL_INFO, "Device %s supports continuous bandwidth range: %.0f - %.0f Hz\n",
				     direction == SOAPY_SDR_TX ? "TX" : "RX",
				     bw_out->min_rate, bw_out->max_rate);
			}
			ranges = NULL;
		}
	}

	/* --- Query sample rates --- */
	length = 0;
	rate_list = SoapySDRDevice_listSampleRates(dev, direction, channel, &length);
	if (rate_list && length > 0) {
		LOGP(DSOAPY, LOGL_INFO, "Device supports %zu discrete sample rates:\n", length);

		rates_out->rates = malloc(length * sizeof(double));
		if (rates_out->rates) {
			memcpy(rates_out->rates, rate_list, length * sizeof(double));
			rates_out->num_rates = length;
			rates_out->is_continuous = 0;
			rates_out->min_rate = rates_out->max_rate = rate_list[0];
			for (i = 0; i < length; i++) {
				LOGP(DSOAPY, LOGL_INFO, "  Rate %zu: %.0f Hz (%.3f MHz)\n",
				     i, rate_list[i], rate_list[i] / 1e6);
				if (rate_list[i] < rates_out->min_rate) rates_out->min_rate = rate_list[i];
				if (rate_list[i] > rates_out->max_rate) rates_out->max_rate = rate_list[i];
			}
			LOGP(DSOAPY, LOGL_INFO, "Rate range: %.0f - %.0f Hz\n",
			     rates_out->min_rate, rates_out->max_rate);
			got_rates = 1;
		}
	} else {
		ranges = SoapySDRDevice_getSampleRateRange(dev, direction, channel, &length);
		if (ranges && length > 0) {
			rates_out->is_continuous = 1;
			rates_out->min_rate = ranges[0].minimum;
			rates_out->max_rate = ranges[0].maximum;
			rates_out->rates = NULL;
			rates_out->num_rates = 0;
			LOGP(DSOAPY, LOGL_INFO, "Device supports continuous sample rate range:\n");
			for (i = 0; i < length; i++) {
				LOGP(DSOAPY, LOGL_INFO, "  Range %zu: %.0f - %.0f Hz (%.3f - %.3f MHz)\n",
				     i, ranges[i].minimum, ranges[i].maximum,
				     ranges[i].minimum / 1e6, ranges[i].maximum / 1e6);
			}
			got_rates = 1;
		} else {
			LOGP(DSOAPY, LOGL_ERROR, "Failed to get sample rates from device\n");
		}
	}

	SoapySDRDevice_unmake(dev);
	SoapySDRKwargs_clear(&args);

	return got_rates ? 0 : -1;
}

/**
 * Select optimal IF bandwidth from supported values
 *
 * @param min_required  Minimum required bandwidth (typically sample rate)
 * @param info          Supported bandwidth info from device query
 * @param out_bw        Output: selected bandwidth
 * @return 0 on success, -1 on failure
 */
int soapy_select_bandwidth(double min_required, const sdr_rate_info_t *info, double *out_bw)
{
        int i;
        double best = 0;

        if (!info || !out_bw)
                return -1;

        if (info->is_continuous) {
                /* Continuous range: use min_required if within range, else use min */
                if (min_required >= info->min_rate && min_required <= info->max_rate) {
                        *out_bw = min_required;
                } else if (min_required < info->min_rate) {
                        *out_bw = info->min_rate;
                } else {
                        LOGP(DSOAPY, LOGL_ERROR, "Required bandwidth %.0f Hz exceeds device max %.0f Hz\n",
                             min_required, info->max_rate);
                        return -1;
                }
                return 0;
        }

        /* Discrete bandwidths: find smallest >= min_required */
        for (i = 0; i < info->num_rates; i++) {
                if (info->rates[i] >= min_required) {
                        if (best == 0 || info->rates[i] < best)
                                best = info->rates[i];
                }
        }

        if (best == 0) {
                LOGP(DSOAPY, LOGL_ERROR, "No supported bandwidth >= %.0f Hz (max supported: %.0f Hz)\n",
                     min_required, info->max_rate);
                return -1;
        }

        *out_bw = best;
        return 0;
}

/**
 * Query frequency range from SoapySDR device
 *
 * @param device_args   Device arguments string
 * @param direction     SOAPY_SDR_TX or SOAPY_SDR_RX
 * @param channel       Channel number
 * @param min_freq      Output: minimum frequency (Hz)
 * @param max_freq      Output: maximum frequency (Hz)
 * @return 0 on success, -1 on failure
 */
int soapy_query_freq_range(const char *device_args, int direction, size_t channel,
			   double *min_freq, double *max_freq)
{
	SoapySDRDevice *dev = NULL;
	SoapySDRKwargs args;
	SoapySDRRange *ranges = NULL;
	size_t length = 0;
	int rc = -1;

	if (!min_freq || !max_freq)
		return -1;

	*min_freq = 0;
	*max_freq = 0;

	/* Parse device args */
	memset(&args, 0, sizeof(args));
	if (device_args && device_args[0]) {
		char *args_copy = strdup(device_args);
		char *key, *val, *p = args_copy;
		while (p && *p) {
			key = p;
			val = strchr(key, '=');
			if (!val) break;
			*val++ = '\0';
			p = strchr(val, ',');
			if (p) *p++ = '\0';
			SoapySDRKwargs_set(&args, key, val);
		}
		free(args_copy);
	}

	/* Open device */
	dev = SoapySDRDevice_make(&args);
	if (!dev) {
		LOGP(DSOAPY, LOGL_ERROR, "Failed to open SoapySDR device for freq range query\n");
		SoapySDRKwargs_clear(&args);
		return -1;
	}

	/* Get frequency range */
	ranges = SoapySDRDevice_getFrequencyRange(dev, direction, channel, &length);
	if (ranges && length > 0) {
		/* Use first range (usually the main tunable range) */
		*min_freq = ranges[0].minimum;
		*max_freq = ranges[0].maximum;

		LOGP(DSOAPY, LOGL_INFO, "Device %s frequency range: %.0f - %.0f Hz (%.3f - %.3f MHz)\n",
		     direction == SOAPY_SDR_TX ? "TX" : "RX",
		     *min_freq, *max_freq, *min_freq / 1e6, *max_freq / 1e6);

		/* If multiple ranges, find overall min/max */
		for (size_t i = 1; i < length; i++) {
			if (ranges[i].minimum < *min_freq)
				*min_freq = ranges[i].minimum;
			if (ranges[i].maximum > *max_freq)
				*max_freq = ranges[i].maximum;
		}

		rc = 0;
	} else {
		LOGP(DSOAPY, LOGL_ERROR, "Failed to get frequency range from device\n");
	}

	SoapySDRDevice_unmake(dev);
	SoapySDRKwargs_clear(&args);

	return rc;
}

/**
 * Query gain range and available gain elements from SoapySDR device
 *
 * @param device_args   Device arguments string
 * @param direction     SOAPY_SDR_TX or SOAPY_SDR_RX
 * @param channel       Channel number
 * @param min_gain      Output: minimum overall gain (dB)
 * @param max_gain      Output: maximum overall gain (dB)
 * @param gain_names    Output: space-separated list of gain element names
 * @param gain_names_len Size of gain_names buffer
 * @return 0 on success, -1 on failure
 */
int soapy_query_gain_info(const char *device_args, int direction, size_t channel,
			  double *min_gain, double *max_gain,
			  char *gain_names, int gain_names_len)
{
	SoapySDRDevice *dev = NULL;
	SoapySDRKwargs args;
	SoapySDRRange range;
	char **names = NULL;
	size_t num_names = 0;
	int rc = -1;
	int pos = 0;

	if (!min_gain || !max_gain)
		return -1;

	*min_gain = 0;
	*max_gain = 0;
	if (gain_names && gain_names_len > 0)
		gain_names[0] = '\0';

	/* Parse device args */
	memset(&args, 0, sizeof(args));
	if (device_args && device_args[0]) {
		char *args_copy = strdup(device_args);
		char *key, *val, *p = args_copy;
		while (p && *p) {
			key = p;
			val = strchr(key, '=');
			if (!val) break;
			*val++ = '\0';
			p = strchr(val, ',');
			if (p) *p++ = '\0';
			SoapySDRKwargs_set(&args, key, val);
		}
		free(args_copy);
	}

	/* Open device */
	dev = SoapySDRDevice_make(&args);
	if (!dev) {
		LOGP(DSOAPY, LOGL_ERROR, "Failed to open SoapySDR device for gain query\n");
		SoapySDRKwargs_clear(&args);
		return -1;
	}

	/* Get overall gain range */
	range = SoapySDRDevice_getGainRange(dev, direction, channel);
	*min_gain = range.minimum;
	*max_gain = range.maximum;

	LOGP(DSOAPY, LOGL_INFO, "Device %s overall gain range: %.1f - %.1f dB\n",
	     direction == SOAPY_SDR_TX ? "TX" : "RX", *min_gain, *max_gain);

	/* Get list of gain elements */
	names = SoapySDRDevice_listGains(dev, direction, channel, &num_names);
	if (names && num_names > 0 && gain_names && gain_names_len > 0) {
		for (size_t i = 0; i < num_names; i++) {
			SoapySDRRange elem_range = SoapySDRDevice_getGainElementRange(dev, direction, channel, names[i]);
			int len = snprintf(gain_names + pos, gain_names_len - pos,
					   "%s%s", (i > 0) ? " " : "", names[i]);
			if (len > 0 && pos + len < gain_names_len)
				pos += len;

			LOGP(DSOAPY, LOGL_INFO, "  Gain element '%s': %.1f - %.1f dB\n",
			     names[i], elem_range.minimum, elem_range.maximum);
		}
	}

	rc = 0;

	SoapySDRDevice_unmake(dev);
	SoapySDRKwargs_clear(&args);

	return rc;
}
