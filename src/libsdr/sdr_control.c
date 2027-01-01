/* The SDR on the program's control socket (sdr_control.h) */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include "../libsample/sample.h"
#include "../libcontrol/control.h"
#include "sdr.h"
#include "sdr_config.h"
#include "sdr_status.h"
#include "sdr_control.h"
#include "sdr_cal.h"
#include "sdr_backend.h"
#include "sdr_file.h"
#include "sdr_spectrum.h"

#define TEXT_MAX	256

static void *instance;

static void copy_text(char *to, const char *from)
{
	snprintf(to, TEXT_MAX, "%s", from ? from : "");
}

static double dbfs(double level)
{
	return (level > 0.0) ? 20.0 * log10(level) : NAN;
}

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(struct_name, member), .unit = field_unit, .help = field_help }
#define SETTING(struct_name, member, setting_type, setting_unit, setting_help) \
	{ .name = #member, .type = setting_type, .offset = offsetof(struct_name, member), .apply = SETTING_RESTART, .unit = setting_unit, .help = setting_help }
#define TEXT_SETTING(struct_name, member, setting_help) \
	{ .name = #member, .type = SETTING_STRING, .offset = offsetof(struct_name, member), .max = TEXT_MAX, .apply = SETTING_RESTART, .help = setting_help }

/*
 * sdr
 */

typedef struct device_cfg {
	char	backend[TEXT_MAX];
	int	timestamps, filter_bank;
} device_cfg_t;

typedef struct device_status {
	int	state, dsp_rate, channels, filter_bank_used, timestamps_used;
} device_status_t;

static const char *const filter_bank_names[] = { "auto", "off", "on", NULL };
static const char *const state_names[] = { "running", "finished", "failed", NULL };

static const setting_t device_settings[] = {
	TEXT_SETTING(device_cfg_t, backend, "socket of the SDR backend that owns the device; empty: this program does"),
	SETTING(device_cfg_t, timestamps, SETTING_BOOL, NULL, "transmit with time stamps"),
	{ .name = "filter_bank", .type = SETTING_ENUM, .offset = offsetof(device_cfg_t, filter_bank), .choices = filter_bank_names,
	  .apply = SETTING_RESTART, .help = "split the channels by a filter bank" },
	{ .name = NULL }
};

static const control_field_t device_fields[] = {
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(device_status_t, state), .choices = state_names,
	  .help = "finished: an IQ file is at its end; failed: the program ends" },
	FIELD(device_status_t, dsp_rate, CONTROL_INT, "S/s", "sample rate of the channels"),
	FIELD(device_status_t, channels, CONTROL_INT, NULL, "0: the program takes the whole band"),
	FIELD(device_status_t, filter_bank_used, CONTROL_BOOL, NULL, "the filter bank is in use"),
	FIELD(device_status_t, timestamps_used, CONTROL_BOOL, NULL, "the device's time stamps are in use"),
	{ .name = NULL }
};

static void device_get_cfg(void __attribute__((unused)) *obj, void *cfg)
{
	device_cfg_t *c = cfg;

	copy_text(c->backend, sdr_config->backend);
	c->timestamps = sdr_config->timestamps;
	c->filter_bank = sdr_config->filter_bank + 1;
}

static void device_get_status(void __attribute__((unused)) *obj, void *status)
{
	device_status_t *s = status;
	sdr_state_t state;

	sdr_get_state(instance, &state);
	s->state = sdr_fatal() ? 2 : sdr_finished() ? 1 : 0;
	s->dsp_rate = state.dsp_rate;
	s->channels = state.channels;
	s->filter_bank_used = state.filter_bank;
	s->timestamps_used = state.time_stamps;
}

static int device_reset_counters(void __attribute__((unused)) *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	sdr_reset_counters(instance);
	return 0;
}

static const control_action_t device_actions[] = {
	{ .name = "reset_counters", .help = "the counters of the SDR start at zero again", .run = device_reset_counters },
	{ .name = NULL }
};

static const control_field_t broken_fields[] = {
	{ .name = "code", .type = CONTROL_INT, .offset = 0, .help = "exit code that the program ends with" },
	{ .name = NULL }
};

static const control_event_t device_events[] = {
	{ .name = "tx_broken", .help = "the device takes no more samples to send, the program ends", .fields = broken_fields },
	{ .name = NULL }
};

/*
 * sdr/rx and sdr/tx
 */

typedef struct direction_cfg {
	char	file[TEXT_MAX], args[TEXT_MAX], stream_args[TEXT_MAX], tune_args[TEXT_MAX], antenna[TEXT_MAX], clock_source[TEXT_MAX];
	double	gain, bandwidth, lo_offset, ppm, upconverter;
	int	rate;
} direction_cfg_t;

typedef struct direction_status {
	const char	*driver, *duplex;
	double		centre, band, lo, usable, gain_used, gain_min, gain_max, bandwidth_used;
	char		antenna_used[64], antennas[600];	/* antennas: as JSON */
	int		stream_rate;
	unsigned long	overflows, underflows, seq_errors, time_errors;
	long		dropped, missing;
} direction_status_t;

static const setting_t direction_settings[] = {
	TEXT_SETTING(direction_cfg_t, file, "IQ file in place of a device; several are one per line"),
	TEXT_SETTING(direction_cfg_t, args, "device arguments"),
	TEXT_SETTING(direction_cfg_t, stream_args, "stream arguments"),
	TEXT_SETTING(direction_cfg_t, tune_args, "tune arguments"),
	{ .name = "antenna", .type = SETTING_STRING, .offset = offsetof(direction_cfg_t, antenna), .max = TEXT_MAX, .apply = SETTING_LIVE,
	  .help = "one of antennas; empty: the device's default at the start" },
	TEXT_SETTING(direction_cfg_t, clock_source, "empty: the device's default"),
	SETTING(direction_cfg_t, rate, SETTING_INT, "S/s", "sample rate asked for"),
	{ .name = "gain", .type = SETTING_DOUBLE, .offset = offsetof(direction_cfg_t, gain), .apply = SETTING_LIVE, .unit = "dB",
	  .help = "within gain_min to gain_max; RTL-SDR: 0 is the automatic gain" },
	{ .name = "bandwidth", .type = SETTING_DOUBLE, .offset = offsetof(direction_cfg_t, bandwidth), .apply = SETTING_LIVE, .unit = "Hz",
	  .help = "analog bandwidth; 0: chosen by the program at its start" },
	SETTING(direction_cfg_t, lo_offset, SETTING_DOUBLE, "Hz", "offset of the local oscillator asked for, 0: none or chosen by the program"),
	{ .name = "ppm", .type = SETTING_DOUBLE, .offset = offsetof(direction_cfg_t, ppm), .min = -SDR_MAX_PPM, .max = SDR_MAX_PPM,
	  .apply = SETTING_LIVE, .unit = "ppm", .help = "frequency correction" },
	SETTING(direction_cfg_t, upconverter, SETTING_DOUBLE, "Hz", "offset of an upconverter before the device"),
	{ .name = NULL }
};

#define DIRECTION_OPTIONS(dir) { \
	{ "antenna", "sdr-" dir "-antenna", NULL, NULL, NULL }, \
	{ "gain", "sdr-" dir "-gain", NULL, NULL, NULL }, \
	{ "bandwidth", "sdr-" dir "-bandwidth", NULL, NULL, NULL }, \
	{ "ppm", "sdr-" dir "-ppm", "sdr-ppm", NULL, NULL }, \
	{ NULL, NULL, NULL, NULL, NULL } \
}

static const control_option_t rx_options[] = DIRECTION_OPTIONS("rx");
static const control_option_t tx_options[] = DIRECTION_OPTIONS("tx");

#define DIRECTION_FIELDS \
	FIELD(direction_status_t, driver, CONTROL_TEXT, NULL, "uhd, soapy, rpitx, rtl, file or backend"), \
	FIELD(direction_status_t, duplex, CONTROL_TEXT, NULL, "what the radio can do: rx, tx, half (one direction at a time) or full; unknown with a file or a backend"), \
	FIELD(direction_status_t, centre, CONTROL_DOUBLE, "Hz", "middle of the stream"), \
	FIELD(direction_status_t, band, CONTROL_DOUBLE, "Hz", "middle of what the program takes of it; unknown with channels"), \
	FIELD(direction_status_t, lo, CONTROL_DOUBLE, "Hz", "where the local oscillator is"), \
	FIELD(direction_status_t, stream_rate, CONTROL_INT, "S/s", "sample rate of the device in use"), \
	FIELD(direction_status_t, usable, CONTROL_DOUBLE, "Hz", "part of the stream without the slopes of the device's filters"), \
	FIELD(direction_status_t, gain_used, CONTROL_DOUBLE, "dB", "gain of the device, unknown while it is automatic"), \
	FIELD(direction_status_t, gain_min, CONTROL_DOUBLE, "dB", "lowest gain of the device"), \
	FIELD(direction_status_t, gain_max, CONTROL_DOUBLE, "dB", "highest gain of the device"), \
	FIELD(direction_status_t, bandwidth_used, CONTROL_DOUBLE, "Hz", "analog bandwidth of the device"), \
	FIELD(direction_status_t, antenna_used, CONTROL_STRING, NULL, "antenna of the device"), \
	FIELD(direction_status_t, antennas, CONTROL_LIST, NULL, "the device's antennas")

static const control_field_t rx_fields[] = {
	DIRECTION_FIELDS,
	FIELD(direction_status_t, overflows, CONTROL_ULONG, NULL, "times that samples were lost"),
	FIELD(direction_status_t, dropped, CONTROL_LONG, NULL, "samples of the channels that the program did not take in time"),
	{ .name = NULL }
};

static const control_field_t tx_fields[] = {
	DIRECTION_FIELDS,
	FIELD(direction_status_t, underflows, CONTROL_ULONG, NULL, "times that the device had nothing to send"),
	FIELD(direction_status_t, seq_errors, CONTROL_ULONG, NULL, "packets lost on the way to the device"),
	FIELD(direction_status_t, time_errors, CONTROL_ULONG, NULL, "packets that came too late for their time stamp"),
	FIELD(direction_status_t, missing, CONTROL_LONG, NULL, "samples of the channels that the program did not give in time"),
	{ .name = NULL }
};

/* obj is not NULL for the transmitter */
static void direction_get_cfg(void *obj, void *cfg)
{
	const sdr_config_t *s = sdr_config;
	direction_cfg_t *c = cfg;
	int split = s->split_mode;

	copy_text(c->file, obj ? s->tx_file : s->rx_file);
	copy_text(c->antenna, obj ? s->tx_antenna : s->rx_antenna);
	c->gain = obj ? s->tx_gain : s->rx_gain;
	c->ppm = obj ? s->tx_ppm : s->rx_ppm;
	c->upconverter = obj ? s->tx_upconverter : s->rx_upconverter;
	if (split) {
		copy_text(c->args, obj ? s->tx_device_args : s->rx_device_args);
		copy_text(c->stream_args, obj ? s->tx_stream_args : s->rx_stream_args);
		copy_text(c->tune_args, obj ? s->tx_tune_args : s->rx_tune_args);
		copy_text(c->clock_source, obj ? s->tx_clock_source : s->rx_clock_source);
		c->rate = obj ? s->tx_samplerate : s->rx_samplerate;
	} else {
		copy_text(c->args, s->device_args);
		copy_text(c->stream_args, s->stream_args);
		copy_text(c->tune_args, s->tune_args);
		copy_text(c->clock_source, s->clock_source);
		c->rate = s->samplerate;
	}
	if (obj ? s->tx_bandwidth_given : s->rx_bandwidth_given)
		c->bandwidth = obj ? s->tx_bandwidth : s->rx_bandwidth;
	else if (s->bandwidth_given)
		c->bandwidth = s->bandwidth;
	if (split && (obj ? s->tx_lo_offset_given : s->rx_lo_offset_given))
		c->lo_offset = obj ? s->tx_lo_offset : s->rx_lo_offset;
	else if (s->lo_offset_given)
		c->lo_offset = s->lo_offset;
}

/* A file and rpitx have none of the front end's settings, an RTL-SDR has no antennas */
static enum setting_apply direction_apply_class(void *obj, const setting_t *s)
{
	sdr_front_end_t f;

	if (s->apply == SETTING_LIVE && (sdr_get_front_end(obj != NULL, &f) < 0 || (!strcmp(s->name, "antenna") && !f.antennas[0])))
		return SETTING_RESTART;
	return s->apply;
}

/* The names that a device gives, separated by spaces */
static void antenna_list(const char *names, char *list, size_t size)
{
	char copy[256], *name, *next;
	json_out_t item = { 0 };

	snprintf(copy, sizeof(copy), "%s", names);
	for (name = strtok_r(copy, " ", &next); name; name = strtok_r(NULL, " ", &next)) {
		json_reset(&item);
		json_string(&item, NULL, name);
		json_list_add(list, size, &item);
	}
	json_free(&item);
}

static void front_limits(const setting_t *s, double gain_min, double gain_max, const char *antennas, control_limits_t *limits)
{
	if (!strcmp(s->name, "gain")) {
		limits->min = gain_min;
		limits->max = gain_max;
	} else if (!strcmp(s->name, "antenna")) {
		antenna_list(antennas, limits->choices, sizeof(limits->choices));
	}
}

static void direction_limits(void *obj, const setting_t *s, control_limits_t *limits)
{
	sdr_front_end_t f;

	if (sdr_get_front_end(obj != NULL, &f) == 0)
		front_limits(s, f.gain_min, f.gain_max, f.antennas, limits);
}

static int direction_apply(void *obj, const void *cfg, char *why, size_t len)
{
	const direction_cfg_t *c = cfg;
	direction_cfg_t old = { .bandwidth = 0.0 };
	const sdr_config_t before = *sdr_config;
	sdr_front_end_t was;
	int tx = (obj != NULL), rc;

	direction_get_cfg(obj, &old);
	rc = sdr_get_front_end(tx, &was);
	if (rc < 0)
		return rc;
	if (strcmp(c->antenna, old.antenna)) {
		rc = sdr_set_antenna(tx, c->antenna);
		if (rc < 0) {
			if (rc == -EINVAL)
				snprintf(why, len, "antenna: one of %s", was.antennas);
			else
				snprintf(why, len, "antenna: the device refused it");
			return rc;
		}
	}
	if (c->bandwidth != old.bandwidth) {
		rc = sdr_set_bandwidth(tx, c->bandwidth);
		if (rc < 0) {
			snprintf(why, len, (rc == -EINVAL) ? "bandwidth: above 0 while the program runs" : "bandwidth: the device refused it");
			goto undo_antenna;
		}
	}
	if (c->gain != old.gain) {
		rc = sdr_set_gain(tx, c->gain);
		if (rc < 0) {
			if (rc == -ERANGE)
				snprintf(why, len, "gain: %g to %g dB on this device", was.gain_min, was.gain_max);
			else
				snprintf(why, len, "gain: the device refused it");
			goto undo_bandwidth;
		}
	}
	if (c->ppm != old.ppm) {
		rc = sdr_set_ppm(tx, c->ppm);
		if (rc < 0) {
			snprintf(why, len, "ppm: the device refused it");
			goto undo_gain;
		}
	}
	return 0;

undo_gain:
	if (c->gain != old.gain)
		sdr_set_gain(tx, isfinite(was.gain) ? was.gain : old.gain);
undo_bandwidth:
	if (c->bandwidth != old.bandwidth)
		sdr_set_bandwidth(tx, was.bandwidth);
undo_antenna:
	if (strcmp(c->antenna, old.antenna))
		sdr_set_antenna(tx, was.antenna);
	/* also that a value was left to the program or to the device */
	if (tx) {
		sdr_config->tx_antenna = before.tx_antenna;
		sdr_config->tx_gain = before.tx_gain;
		sdr_config->tx_bandwidth = before.tx_bandwidth;
		sdr_config->tx_bandwidth_given = before.tx_bandwidth_given;
	} else {
		sdr_config->rx_antenna = before.rx_antenna;
		sdr_config->rx_gain = before.rx_gain;
		sdr_config->rx_bandwidth = before.rx_bandwidth;
		sdr_config->rx_bandwidth_given = before.rx_bandwidth_given;
	}
	return rc;
}

/*
 * the front end between the SDR backend and its programs
 */

int sdr_control_get_front(int tx, sdr_front_msg_t *m)
{
	direction_cfg_t cfg;
	sdr_front_end_t f;
	sdr_state_t state;
	const sdr_direction_state_t *d = tx ? &state.tx : &state.rx;

	memset(m, 0, sizeof(*m));
	memset(&cfg, 0, sizeof(cfg));
	if (!instance)
		return -ENODEV;
	direction_get_cfg(tx ? &instance : NULL, &cfg);
	m->magic = SDR_FRONT_MAGIC;
	m->proto = SDR_BACKEND_PROTO;
	m->type = SDR_FRONT_STATE;
	m->tx = tx;
	m->gain = cfg.gain;
	m->bandwidth = cfg.bandwidth;
	m->ppm = cfg.ppm;
	snprintf(m->antenna, sizeof(m->antenna), "%.63s", cfg.antenna);
	if (sdr_get_state(instance, &state) == 0) {
		m->centre = d->centre;
		m->usable = (d->usable > 0.0) ? d->usable : d->rate;
	}
	m->gain_used = m->gain_min = m->gain_max = m->bandwidth_used = NAN;
	if (sdr_get_front_end(tx, &f) == 0) {
		m->live = 1;
		m->gain_used = f.gain;
		m->gain_min = f.gain_min;
		m->gain_max = f.gain_max;
		m->bandwidth_used = f.bandwidth;
		snprintf(m->antenna_used, sizeof(m->antenna_used), "%s", f.antenna);
		snprintf(m->antennas, sizeof(m->antennas), "%s", f.antennas);
	}
	return 0;
}

int sdr_control_set_front(const sdr_front_msg_t *m, char *why, size_t len)
{
	direction_cfg_t cfg;
	void *obj = m->tx ? &instance : NULL;

	if (!instance)
		return -ENODEV;
	memset(&cfg, 0, sizeof(cfg));
	direction_get_cfg(obj, &cfg);
	if (m->what & SDR_FRONT_GAIN)
		cfg.gain = m->gain;
	if (m->what & SDR_FRONT_BANDWIDTH)
		cfg.bandwidth = m->bandwidth;
	if (m->what & SDR_FRONT_PPM)
		cfg.ppm = m->ppm;
	if (m->what & SDR_FRONT_ANTENNA)
		snprintf(cfg.antenna, sizeof(cfg.antenna), "%s", m->antenna);
	return direction_apply(obj, &cfg, why, len);
}

/* the state on the backend of this program, 0: no backend, or not told yet */
static int front_of_backend(int tx, sdr_front_msg_t *m)
{
	sdr_client_t *client = sdr_get_client(instance);

	return client && sdr_client_front(client, tx, m) == 0 && m->magic;
}

typedef struct client_cfg {
	double	gain, bandwidth, ppm;
	char	antenna[64];
} client_cfg_t;

static const setting_t client_settings[] = {
	{ .name = "antenna", .type = SETTING_STRING, .offset = offsetof(client_cfg_t, antenna), .max = 64, .apply = SETTING_LIVE,
	  .help = "one of antennas; empty: the device's default at the start" },
	{ .name = "gain", .type = SETTING_DOUBLE, .offset = offsetof(client_cfg_t, gain), .apply = SETTING_LIVE, .unit = "dB",
	  .help = "of the backend's device, granted only to the backend's only program" },
	{ .name = "bandwidth", .type = SETTING_DOUBLE, .offset = offsetof(client_cfg_t, bandwidth), .apply = SETTING_LIVE, .unit = "Hz",
	  .help = "analog bandwidth; 0: chosen by the backend at its start" },
	{ .name = "ppm", .type = SETTING_DOUBLE, .offset = offsetof(client_cfg_t, ppm), .min = -SDR_MAX_PPM, .max = SDR_MAX_PPM,
	  .apply = SETTING_LIVE, .unit = "ppm", .help = "frequency correction" },
	{ .name = NULL }
};

static void client_get_cfg(void *obj, void *cfg)
{
	client_cfg_t *c = cfg;
	sdr_front_msg_t m;

	if (!front_of_backend(obj != NULL, &m))
		return;
	c->gain = m.gain;
	c->bandwidth = m.bandwidth;
	c->ppm = m.ppm;
	snprintf(c->antenna, sizeof(c->antenna), "%s", m.antenna);
}

/* The program's main loop waits for the answer: longer than the backend's own loop and a device
 * need, less than would look like a hang */
#define CLIENT_SET_MS	1000

static int client_apply(void *obj, const void *cfg, char *why, size_t len)
{
	const client_cfg_t *c = cfg;
	client_cfg_t old = { .gain = 0.0 };
	sdr_client_t *client = sdr_get_client(instance);
	sdr_front_msg_t now;
	sdr_front_msg_t m = { .tx = (obj != NULL), .gain = c->gain, .bandwidth = c->bandwidth, .ppm = c->ppm };

	if (!client)
		return -ENODEV;
	if (!front_of_backend(obj != NULL, &now)) {
		snprintf(why, len, "the SDR backend has not told its settings");
		return -EAGAIN;
	}
	if (!now.live) {
		snprintf(why, len, "the SDR backend cannot change its device while it runs");
		return -ENOTSUP;
	}
	client_get_cfg(obj, &old);
	if (strcmp(c->antenna, old.antenna) && !now.antennas[0]) {
		snprintf(why, len, "antenna: the device of the SDR backend has no choice");
		return -ENOTSUP;
	}
	snprintf(m.antenna, sizeof(m.antenna), "%s", c->antenna);
	m.what = ((c->gain != old.gain) ? SDR_FRONT_GAIN : 0) | ((c->bandwidth != old.bandwidth) ? SDR_FRONT_BANDWIDTH : 0)
	       | ((c->ppm != old.ppm) ? SDR_FRONT_PPM : 0) | (strcmp(c->antenna, old.antenna) ? SDR_FRONT_ANTENNA : 0);
	return sdr_client_set_front(client, &m, CLIENT_SET_MS, why, len);
}

static void client_limits(void *obj, const setting_t *s, control_limits_t *limits)
{
	sdr_front_msg_t m;

	if (front_of_backend(obj != NULL, &m))
		front_limits(s, m.gain_min, m.gain_max, m.antennas, limits);
}

static void direction_get_status(void *obj, void *status)
{
	direction_status_t *s = status;
	const sdr_direction_state_t *d;
	sdr_state_t state;
	sdr_front_end_t f;
	sdr_front_msg_t m;

	sdr_get_state(instance, &state);
	d = obj ? &state.tx : &state.rx;
	s->driver = d->driver;
	s->duplex = d->duplex;
	s->centre = d->centre;
	s->band = (d->band != 0.0) ? d->band : NAN;
	/* a file has none, the one of a backend is not known here */
	s->lo = (d->rate && strcmp(d->driver ? d->driver : "", "file")) ? d->centre + d->lo_offset : NAN;
	s->usable = (d->usable > 0.0) ? d->usable : NAN;
	s->gain_used = s->gain_min = s->gain_max = s->bandwidth_used = NAN;
	if (front_of_backend(obj != NULL, &m)) {
		s->gain_used = m.gain_used;
		s->gain_min = m.gain_min;
		s->gain_max = m.gain_max;
		s->bandwidth_used = m.bandwidth_used;
		snprintf(s->antenna_used, sizeof(s->antenna_used), "%s", m.antenna_used);
		antenna_list(m.antennas, s->antennas, sizeof(s->antennas));
	} else if (sdr_get_front_end(obj != NULL, &f) == 0) {
		s->gain_used = f.gain;
		s->gain_min = f.gain_min;
		s->gain_max = f.gain_max;
		s->bandwidth_used = f.bandwidth;
		snprintf(s->antenna_used, sizeof(s->antenna_used), "%s", f.antenna);
		antenna_list(f.antennas, s->antennas, sizeof(s->antennas));
		/* the analog filter is centred on the oscillator */
		if (isfinite(s->usable) && isfinite(f.bandwidth))
			s->usable = fmin(s->usable, fmax(0.0, f.bandwidth - 2.0 * fabs(d->lo_offset)));
	}
	s->stream_rate = d->rate;
	s->overflows = state.rx_overflows;
	s->underflows = state.tx_underflows;
	s->seq_errors = state.tx_seq_errors;
	s->time_errors = state.tx_time_errors;
	s->dropped = state.rx_dropped;
	s->missing = state.tx_missing;
}

/*
 * sdr/rx/record and sdr/tx/record: the samples of the device into a file
 */

typedef struct record_cfg {
	char	file[TEXT_MAX];
} record_cfg_t;

typedef struct record_status {
	int		state;
	double		seconds;
	unsigned long	dropped;
} record_status_t;

static const char *const record_states[] = { "off", "recording", "disk_full", "failed", NULL };

static const setting_t record_settings[] = {
	{ .name = "file", .type = SETTING_STRING, .offset = offsetof(record_cfg_t, file), .max = TEXT_MAX, .apply = SETTING_LIVE,
	  .help = "a new file: .wav, .sdriq or .sigmf-meta; empty: no recording" },
	{ .name = NULL }
};

static const control_field_t record_fields[] = {
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(record_status_t, state), .choices = record_states },
	{ .name = "seconds", .type = CONTROL_DOUBLE, .offset = offsetof(record_status_t, seconds), .unit = "s", .ticks = 1, .help = "recorded" },
	FIELD(record_status_t, dropped, CONTROL_ULONG, NULL, "samples lost because the disk was too slow"),
	{ .name = NULL }
};

static void record_get_cfg(void *obj, void *cfg)
{
	copy_text(((record_cfg_t *)cfg)->file, obj ? sdr_config->write_iq_tx_wave : sdr_config->write_iq_rx_wave);
}

static int record_apply(void *obj, const void *cfg, char *why, size_t len)
{
	const record_cfg_t *c = cfg;
	int rc = sdr_set_record(instance, obj != NULL, c->file);

	if (rc == -EEXIST)
		snprintf(why, len, "file: '%.150s' exists, give another name", c->file);
	else if (rc == -EINVAL)
		snprintf(why, len, "file: no regular file, or a format that takes no IQ samples");
	else if (rc < 0)
		snprintf(why, len, "file: '%.150s' cannot be written", c->file);
	return rc;
}

static void record_get_status(void *obj, void *status)
{
	record_status_t *s = status;
	sdr_record_state_t state;

	if (sdr_get_record(instance, obj != NULL, &state) < 0)
		return;
	s->state = !state.on ? 0 : !state.error ? 1 : (state.error == -ENOSPC) ? 2 : 3;
	s->seconds = state.seconds;
	s->dropped = state.dropped;
}

static int record_next(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	int rc = sdr_record_next(instance, obj != NULL);

	if (rc == -ENOENT)
		snprintf(why, len, "no recording runs");
	else if (rc == -EIO)
		snprintf(why, len, "the recording has ended by an error, see state: give another name in file");
	else if (rc < 0)
		snprintf(why, len, "no next file (%s)", strerror(-rc));
	return rc;
}

static const control_action_t record_actions[] = {
	{ .name = "next_file", .help = "go on in a new file, <name>-<number>, without a gap", .run = record_next },
	{ .name = NULL }
};

/*
 * sdr/rx/calibration and sdr/tx/calibration: the correction stored for this device
 */

typedef struct calibration_cfg {
	int	apply_at_start;
	char	id[TEXT_MAX];
} calibration_cfg_t;

typedef struct calibration_status {
	char	driver[32], device[128], clock_source[32], method[32], by[32];
	double	ppm, uncertainty, temperature, measured_at;
	int	used;
} calibration_status_t;

static const setting_t calibration_settings[] = {
	SETTING(calibration_cfg_t, apply_at_start, SETTING_BOOL, NULL, "use the stored correction when the program starts"),
	TEXT_SETTING(calibration_cfg_t, id, "name of the device in the store; empty: its serial number or USB port"),
	{ .name = NULL }
};

static const control_field_t calibration_fields[] = {
	FIELD(calibration_status_t, driver, CONTROL_STRING, NULL, NULL),
	FIELD(calibration_status_t, device, CONTROL_STRING, NULL, "its name in the store"),
	FIELD(calibration_status_t, ppm, CONTROL_DOUBLE, "ppm", "the newest correction stored for the clock source in use, unknown: none"),
	FIELD(calibration_status_t, clock_source, CONTROL_STRING, NULL, "reference of the device's clock that the correction is for"),
	FIELD(calibration_status_t, used, CONTROL_BOOL, NULL, "it is the correction in use"),
	FIELD(calibration_status_t, measured_at, CONTROL_TIME, NULL, NULL),
	FIELD(calibration_status_t, uncertainty, CONTROL_DOUBLE, "ppm", NULL),
	FIELD(calibration_status_t, temperature, CONTROL_DOUBLE, "C", "of the device then"),
	FIELD(calibration_status_t, method, CONTROL_STRING, NULL, NULL),
	FIELD(calibration_status_t, by, CONTROL_STRING, NULL, "the program that measured"),
	{ .name = NULL }
};

static void calibration_get_cfg(void __attribute__((unused)) *obj, void *cfg)
{
	calibration_cfg_t *c = cfg;

	c->apply_at_start = sdr_config->calibration_apply;
	copy_text(c->id, sdr_config->calibration_id);
}

static void calibration_get_status(void *obj, void *status)
{
	/* the store is a file: read at most once a second */
	static struct {
		double		read_at;
		int		rc;
		sdr_cal_entry_t	entry;
	} cache[2];
	calibration_status_t *s = status;
	int tx = obj != NULL;
	double now = control_time();
	const sdr_cal_entry_t *e = &cache[tx].entry;

	s->ppm = s->uncertainty = s->temperature = s->measured_at = NAN;
	if (sdr_cal_found(tx, s->driver, sizeof(s->driver), s->device, sizeof(s->device)) < 0)
		return;
	snprintf(s->clock_source, sizeof(s->clock_source), "%s", sdr_cal_clock(tx));
	if (!cache[tx].read_at || now - cache[tx].read_at >= 1.0) {
		cache[tx].read_at = now;
		cache[tx].rc = sdr_cal_latest(s->driver, s->device, sdr_cal_clock(tx), &cache[tx].entry);
	}
	if (cache[tx].rc < 0)
		return;
	s->ppm = e->ppm;
	s->used = fabs((tx ? sdr_config->tx_ppm : sdr_config->rx_ppm) - e->ppm) < 0.0005;
	s->measured_at = (double)e->time;
	if (e->uncert_ppm >= 0.0)
		s->uncertainty = e->uncert_ppm;
	s->temperature = e->temp_c;
	snprintf(s->method, sizeof(s->method), "%s", e->method);
	snprintf(s->by, sizeof(s->by), "%s", e->by);
}

static int calibration_use(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	char driver[32], device[128];
	sdr_cal_entry_t e;
	int rc;

	rc = sdr_cal_found(obj != NULL, driver, sizeof(driver), device, sizeof(device));
	if (rc == 0)
		rc = sdr_cal_latest(driver, device, sdr_cal_clock(obj != NULL), &e);
	if (rc < 0) {
		snprintf(why, len, (rc == -ENOENT) ? "no correction is stored for this device and its clock source" : "the store cannot be read");
		return rc;
	}
	rc = sdr_set_ppm(obj != NULL, e.ppm);
	if (rc < 0)
		snprintf(why, len, "the correction cannot be changed while this device runs");
	return rc;
}

static const control_action_t calibration_actions[] = {
	{ .name = "use", .help = "take the newest correction stored, as a change of ppm", .run = calibration_use },
	{ .name = NULL }
};

static const control_component_t calibration[2] = {
	{ .path = "sdr/rx/calibration", .help = "the correction stored for the receiving device",
	  .settings = calibration_settings, .cfg_size = sizeof(calibration_cfg_t), .get_cfg = calibration_get_cfg,
	  .status = calibration_fields, .status_size = sizeof(calibration_status_t), .get_status = calibration_get_status, .actions = calibration_actions },
	{ .path = "sdr/tx/calibration", .help = "the correction stored for the sending device", .obj = &instance,
	  .settings = calibration_settings, .cfg_size = sizeof(calibration_cfg_t), .get_cfg = calibration_get_cfg,
	  .status = calibration_fields, .status_size = sizeof(calibration_status_t), .get_status = calibration_get_status, .actions = calibration_actions },
};

/*
 * sdr/rx/level and sdr/tx/level: what the samples of the last second had
 */

typedef struct level_status {
	double		peak, rms, dc_i, dc_q, clipping, rail, crest, noise, signal;
	int		quality;
} level_status_t;

static const char *const qualities[] = { "none", "weak", "good", "strong", "clipping", "saturated", NULL };

static const control_field_t rx_level_fields[] = {
	FIELD(level_status_t, peak, CONTROL_DOUBLE, "dBFS", NULL),
	FIELD(level_status_t, rms, CONTROL_DOUBLE, "dBFS", NULL),
	FIELD(level_status_t, crest, CONTROL_DOUBLE, "dB", "peak above rms"),
	FIELD(level_status_t, clipping, CONTROL_DOUBLE, "%", "samples near full scale"),
	FIELD(level_status_t, rail, CONTROL_DOUBLE, "%", "samples at full scale"),
	FIELD(level_status_t, dc_i, CONTROL_DOUBLE, NULL, "1 = full scale"),
	FIELD(level_status_t, dc_q, CONTROL_DOUBLE, NULL, "1 = full scale"),
	FIELD(level_status_t, noise, CONTROL_DOUBLE, "dBFS", "estimated from the distribution of the amplitudes"),
	FIELD(level_status_t, signal, CONTROL_DOUBLE, "dBFS", "estimated from the distribution of the amplitudes"),
	{ .name = "quality", .type = CONTROL_ENUM, .offset = offsetof(level_status_t, quality), .choices = qualities, .help = "of the level" },
	{ .name = NULL }
};

static const control_field_t tx_level_fields[] = {
	FIELD(level_status_t, peak, CONTROL_DOUBLE, "dBFS", NULL),
	FIELD(level_status_t, rms, CONTROL_DOUBLE, "dBFS", NULL),
	{ .name = NULL }
};

static void level_get_status(void *obj, void *status)
{
	const sdr_rx_status_t *rx = &sdr_status_get()->rx;
	const sdr_tx_status_t *tx = &sdr_status_get()->tx;
	level_status_t *s = status;

	s->peak = s->rms = s->crest = s->clipping = s->rail = s->dc_i = s->dc_q = s->noise = s->signal = NAN;
	s->quality = -1;
	if (obj) {
		if (tx->valid) {
			s->peak = dbfs(tx->peak);
			s->rms = dbfs(tx->rms);
		}
		return;
	}
	if (!rx->valid || rx->sample_count <= 0)
		return;
	s->peak = dbfs(fmax(rx->peak_i, rx->peak_q));
	s->rms = dbfs(rx->rms);
	s->crest = rx->crest_factor_db;
	s->clipping = 100.0 * rx->clip_soft / rx->sample_count;
	s->rail = 100.0 * rx->clip_hard / rx->sample_count;
	s->dc_i = rx->dc_offset_i;
	s->dc_q = rx->dc_offset_q;
	s->noise = rx->noise_floor_db;
	s->signal = rx->signal_power_db;
	s->quality = rx->quality;
}

/*
 * sdr/rx/ch<n> and sdr/tx/ch<n>
 */

typedef struct channel_status {
	double	freq, bandwidth, trim, level, offset, deviation, duty;
	int	am, on;
} channel_status_t;

static const control_field_t rx_channel_fields[] = {
	FIELD(channel_status_t, freq, CONTROL_DOUBLE, "Hz", NULL),
	FIELD(channel_status_t, am, CONTROL_BOOL, NULL, "amplitude modulation, else frequency modulation"),
	FIELD(channel_status_t, bandwidth, CONTROL_DOUBLE, "Hz", "of the channel's filter"),
	FIELD(channel_status_t, trim, CONTROL_DOUBLE, "Hz", "how far the decoder has moved the frequency"),
	FIELD(channel_status_t, level, CONTROL_DOUBLE, "dBFS", NULL),
	FIELD(channel_status_t, offset, CONTROL_DOUBLE, "Hz", "of the received carrier"),
	FIELD(channel_status_t, deviation, CONTROL_DOUBLE, "Hz", "peak to peak"),
	{ .name = NULL }
};

static const control_field_t tx_channel_fields[] = {
	FIELD(channel_status_t, freq, CONTROL_DOUBLE, "Hz", NULL),
	FIELD(channel_status_t, am, CONTROL_BOOL, NULL, "amplitude modulation, else frequency modulation"),
	FIELD(channel_status_t, on, CONTROL_BOOL, NULL, "the carrier is on"),
	FIELD(channel_status_t, duty, CONTROL_DOUBLE, "%", "time with the carrier on"),
	{ .name = NULL }
};

typedef struct channel {
	control_component_t	c;
	char			path[32];
	int			tx, number;
	control_stream_t	streams[2];	/* received */
} channel_t;

static channel_t *channels;
static int channels_n;

static void channel_get_status(void *obj, void *status)
{
	const channel_t *ch = obj;
	const sdr_status_t *all = sdr_status_get();
	channel_status_t *s = status;
	sdr_channel_state_t state;

	sdr_get_channel(instance, ch->number, &state);
	s->freq = ch->tx ? state.tx_frequency : state.rx_frequency;
	s->am = state.am;
	s->bandwidth = state.rx_bandwidth;
	s->trim = state.rx_trim;
	s->level = s->offset = s->deviation = s->duty = NAN;
	if (ch->number >= SDR_STATUS_MAX_CHANNELS)
		return;
	if (ch->tx) {
		s->on = all->tx.chan[ch->number].on;
		if (all->tx.chan[ch->number].valid)
			s->duty = 100.0 * all->tx.chan[ch->number].duty_cycle;
	}
	if (!ch->tx && all->rx.chan[ch->number].valid) {
		s->level = all->rx.chan[ch->number].rf_level_db;
		if (!state.am) {
			s->offset = all->rx.chan[ch->number].freq_offset_hz;
			s->deviation = all->rx.chan[ch->number].deviation_hz;
		}
	}
}

/*
 * sdr/clock
 */

static const char *const lock_names[] = { "unlocked", "locked", NULL };

static const control_field_t clock_fields[] = {
	FIELD(sdr_clock_status_t, clock_source, CONTROL_STRING, NULL, "reference of the device's clock"),
	FIELD(sdr_clock_status_t, time_source, CONTROL_STRING, NULL, "what the device's time is taken from"),
	{ .name = "reference", .type = CONTROL_ENUM, .offset = offsetof(sdr_clock_status_t, ref_locked), .choices = lock_names,
	  .help = "unknown when the device does not tell" },
	{ .name = "gps", .type = CONTROL_ENUM, .offset = offsetof(sdr_clock_status_t, gps_locked), .choices = lock_names,
	  .help = "unknown without a receiver" },
	{ .name = "reference_changes", .type = CONTROL_ULONG, .offset = offsetof(sdr_clock_status_t, ref_changes),
	  .help = "times that the lock came or went" },
	{ .name = "gps_changes", .type = CONTROL_ULONG, .offset = offsetof(sdr_clock_status_t, gps_changes),
	  .help = "times that the lock came or went" },
	FIELD(sdr_clock_status_t, temperature, CONTROL_DOUBLE, "C", NULL),
	{ .name = NULL }
};

static void clock_get_status(void __attribute__((unused)) *obj, void *status)
{
	sdr_clock_status_t *s = status;

	sdr_clock_poll();
	if (sdr_clock_status(s) < 0) {
		s->ref_locked = s->gps_locked = -1;
		s->temperature = NAN;
	}
}

/*
 * sdr/bias: the DC of the receiver, measured once and then taken off
 */

typedef struct bias_status {
	int	running;
	double	i, q;
} bias_status_t;

static const control_field_t bias_fields[] = {
	FIELD(bias_status_t, running, CONTROL_BOOL, NULL, "a measurement runs"),
	FIELD(bias_status_t, i, CONTROL_DOUBLE, NULL, "taken off the samples, 1 = full scale"),
	FIELD(bias_status_t, q, CONTROL_DOUBLE, NULL, "taken off the samples, 1 = full scale"),
	{ .name = NULL }
};

static void bias_get_status(void __attribute__((unused)) *obj, void *status)
{
	bias_status_t *s = status;
	sdr_state_t state;

	sdr_get_state(instance, &state);
	s->running = state.bias_running;
	s->i = state.bias_i;
	s->q = state.bias_q;
}

static int bias_calibrate(void __attribute__((unused)) *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	calibrate_bias();
	return 0;
}

static int bias_clear(void __attribute__((unused)) *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	clear_bias();
	return 0;
}

static const control_action_t bias_actions[] = {
	{ .name = "calibrate", .help = "measure the DC for one second and take it off from then on; without a signal at the centre", .run = bias_calibrate },
	{ .name = "clear", .help = "take nothing off, also stops a measurement", .run = bias_clear },
	{ .name = NULL }
};

/*
 * sdr/rpitx: the settings of that transmitter
 */

typedef struct rpitx_cfg {
	int	drive, keying;
	double	ratio;
} rpitx_cfg_t;

static const setting_t rpitx_settings[] = {
	{ .name = "drive", .type = SETTING_INT, .offset = offsetof(rpitx_cfg_t, drive), .def = 7, .max = 7, .apply = SETTING_LIVE,
	  .help = "drive level of the pin, 0 = 2 mA to 7 = 16 mA" },
	{ .name = "keying", .type = SETTING_BOOL, .offset = offsetof(rpitx_cfg_t, keying), .def = 1, .apply = SETTING_LIVE,
	  .help = "the level of the samples switches the carrier; false: once on, it stays on" },
	SETTING(rpitx_cfg_t, ratio, SETTING_DOUBLE, NULL, "level of the second carrier relative to the first"),
	{ .name = NULL }
};

static const control_option_t rpitx_options[] = {
	{ "drive", "sdr-rpitx-drive", NULL, NULL, NULL },
	{ "keying", "sdr-rpitx-keying", NULL, NULL, NULL },
	{ NULL, NULL, NULL, NULL, NULL }
};

static void rpitx_get_cfg(void __attribute__((unused)) *obj, void *cfg)
{
	rpitx_cfg_t *c = cfg;

	c->drive = sdr_config->rpitx_drive;
	c->keying = sdr_config->rpitx_keying;
	c->ratio = sdr_config->rpitx_ratio;
}

static int rpitx_apply(void __attribute__((unused)) *obj, const void *cfg, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	const rpitx_cfg_t *c = cfg;

	return sdr_set_rpitx(c->drive, c->keying);
}

static const control_component_t device = {
	.path = "sdr", .help = "the radio", .settings = device_settings, .cfg_size = sizeof(device_cfg_t), .get_cfg = device_get_cfg,
	.status = device_fields, .status_size = sizeof(device_status_t), .get_status = device_get_status, .actions = device_actions,
	.events = device_events,
};
static control_stream_t rx_streams[] = {
	{ .name = "iq", .help = "the samples of the device, I and Q, 1 is full scale", .channels = 2 },
	{ .name = "spectrum", .help = "a frame has the levels from the lowest frequency on, half of them below the centre; 0 is a carrier at full scale",
	  .unit = "dBFS", .channels = SDR_SPECTRUM_BINS, .rate = SDR_SPECTRUM_RATE },
	{ .name = NULL }
};
static sdr_spectrum_t spectrum;

static void iq_tap(const float *iq, int num)
{
	int used;

	control_stream_frames(&rx_streams[0], iq, num);
	if (!rx_streams[1].holders) {
		if (spectrum.pos || spectrum.frame)
			sdr_spectrum_reset(&spectrum);
		return;
	}
	for (; num; iq += 2 * used, num -= used) {
		if (sdr_spectrum_feed(&spectrum, iq, num, &used))
			control_stream_frames(&rx_streams[1], spectrum.level, 1);
	}
}

static void channel_tap(int number, const float *iq, int num)
{
	int i;

	for (i = 0; i < channels_n; i++) {
		if (!channels[i].tx && channels[i].number == number)
			control_stream_frames(&channels[i].streams[0], iq, num);
	}
}

static const control_component_t rx = {
	.path = "sdr/rx", .help = "reception", .settings = direction_settings, .cfg_size = sizeof(direction_cfg_t), .get_cfg = direction_get_cfg,
	.apply = direction_apply, .apply_class = direction_apply_class, .limits = direction_limits, .options = rx_options,
	.status = rx_fields, .status_size = sizeof(direction_status_t), .get_status = direction_get_status,
	.streams = rx_streams,
};
static const control_component_t rx_record = {
	.path = "sdr/rx/record", .help = "a recording of the received samples",
	.settings = record_settings, .cfg_size = sizeof(record_cfg_t), .get_cfg = record_get_cfg, .apply = record_apply,
	.status = record_fields, .status_size = sizeof(record_status_t), .get_status = record_get_status, .actions = record_actions,
};
static const control_component_t rx_level = {
	.path = "sdr/rx/level", .help = "received samples of the last second",
	.status = rx_level_fields, .status_size = sizeof(level_status_t), .get_status = level_get_status,
};
/*
 * an IQ file as the device
 */

typedef struct file_status {
	const char	*name;
	int		state, fast, loop;
	double		position, seconds, time;
} file_status_t;

/* in the order of enum sdr_file_state */
static const char *const file_states[] = { "running", "drain", "ended", "failed", NULL };

static const control_field_t file_fields[] = {
	FIELD(file_status_t, name, CONTROL_TEXT, NULL, "the first one of a list"),
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(file_status_t, state), .choices = file_states,
	  .help = "drain: at its end, the filters and decoders still work" },
	{ .name = "position", .type = CONTROL_DOUBLE, .offset = offsetof(file_status_t, position), .unit = "s", .ticks = 1,
	  .help = "read or written; counts on when the file plays again" },
	{ .name = "time", .type = CONTROL_TIME, .offset = offsetof(file_status_t, time), .ticks = 1,
	  .help = "moment of the recording at this position; unknown: the file does not say" },
	FIELD(file_status_t, fast, CONTROL_BOOL, NULL, "as fast as the program works, else in real time"),
	FIELD(file_status_t, loop, CONTROL_BOOL, NULL, "plays again at its end"),
	FIELD(file_status_t, seconds, CONTROL_DOUBLE, "s", "stops after so much; 0: all of it"),
	{ .name = NULL }
};

static void file_get_status(void *obj, void *status)
{
	file_status_t *s = status;
	sdr_file_status_t f;

	s->time = NAN;
	if (sdr_file_get_status(obj != NULL, &f) < 0)
		return;
	s->name = f.name;
	s->state = f.state;
	s->position = f.position;
	s->fast = sdr_config->file_fast;
	s->loop = sdr_config->file_loop && !obj;
	s->seconds = sdr_config->file_seconds;
	s->time = (f.time != 0.0) ? f.time : NAN;
}

static const control_component_t rx_file = { .path = "sdr/rx/file", .help = "the IQ file that is received",
	.status = file_fields, .status_size = sizeof(file_status_t), .get_status = file_get_status };
static const control_component_t tx_file = { .path = "sdr/tx/file", .help = "the IQ file that is written instead of a device", .obj = &instance,
	.status = file_fields, .status_size = sizeof(file_status_t), .get_status = file_get_status };

static const control_component_t rx_bias = {
	.path = "sdr/bias", .help = "DC of the receiver",
	.status = bias_fields, .status_size = sizeof(bias_status_t), .get_status = bias_get_status, .actions = bias_actions,
};
static const control_component_t tx = {
	.path = "sdr/tx", .help = "transmission", .obj = &instance, .settings = direction_settings, .cfg_size = sizeof(direction_cfg_t), .get_cfg = direction_get_cfg,
	.apply = direction_apply, .apply_class = direction_apply_class, .limits = direction_limits, .options = tx_options,
	.status = tx_fields, .status_size = sizeof(direction_status_t), .get_status = direction_get_status,
};
static const control_component_t tx_rpitx = {
	.path = "sdr/rpitx", .help = "the transmitter on a pin of the Raspberry Pi",
	.settings = rpitx_settings, .cfg_size = sizeof(rpitx_cfg_t), .get_cfg = rpitx_get_cfg, .apply = rpitx_apply, .options = rpitx_options,
};
static const control_component_t tx_record = {
	.path = "sdr/tx/record", .help = "a recording of the sent samples", .obj = &instance,
	.settings = record_settings, .cfg_size = sizeof(record_cfg_t), .get_cfg = record_get_cfg, .apply = record_apply,
	.status = record_fields, .status_size = sizeof(record_status_t), .get_status = record_get_status, .actions = record_actions,
};
static const control_component_t tx_level = {
	.path = "sdr/tx/level", .help = "sent samples of the last second", .obj = &instance,
	.status = tx_level_fields, .status_size = sizeof(level_status_t), .get_status = level_get_status,
};
static const control_component_t device_clock = {
	.path = "sdr/clock", .help = "the device's clock",
	.status = clock_fields, .status_size = sizeof(sdr_clock_status_t), .get_status = clock_get_status,
};

/* on a backend, which has the device and decides about its settings */
static const control_component_t client_rx = {
	.path = "sdr/rx", .help = "reception, by the SDR backend",
	.settings = client_settings, .cfg_size = sizeof(client_cfg_t), .get_cfg = client_get_cfg, .apply = client_apply, .limits = client_limits, .not_own = 1, .owner = "backend",
	.status = rx_fields, .status_size = sizeof(direction_status_t), .get_status = direction_get_status,
};
static const control_component_t client_tx = {
	.path = "sdr/tx", .help = "transmission, by the SDR backend", .obj = &instance,
	.settings = client_settings, .cfg_size = sizeof(client_cfg_t), .get_cfg = client_get_cfg, .apply = client_apply, .limits = client_limits, .not_own = 1, .owner = "backend",
	.status = tx_fields, .status_size = sizeof(direction_status_t), .get_status = direction_get_status,
};

enum { RX = 1, TX = 2 };
static const struct {
	const control_component_t	*c;
	int				direction;	/* only with this one, 0: always */
	int				on_device, on_backend;
	const char			*driver;	/* only with this one, NULL: any */
} parts[] = {
	{ &device, 0, 1, 1, NULL },
	{ &rx, RX, 1, 0, NULL }, { &rx_level, RX, 1, 0, NULL }, { &rx_record, RX, 1, 0, NULL }, { &rx_bias, RX, 1, 0, NULL }, { &client_rx, RX, 0, 1, NULL },
	{ &tx, TX, 1, 0, NULL }, { &tx_level, TX, 1, 0, NULL }, { &tx_record, TX, 1, 0, NULL }, { &client_tx, TX, 0, 1, NULL },
	{ &tx_rpitx, TX, 1, 0, "rpitx" },
	{ &rx_file, RX, 1, 0, "file" }, { &tx_file, TX, 1, 0, "file" },
	{ &device_clock, 0, 1, 0, NULL },
};
#define PARTS_N	((int)(sizeof(parts) / sizeof(parts[0])))

static int add_channel(int number, int is_tx, int rate)
{
	channel_t *ch = &channels[channels_n];
	int rc;

	ch->tx = is_tx;
	ch->number = number;
	snprintf(ch->path, sizeof(ch->path), "sdr/%s/ch%d", is_tx ? "tx" : "rx", number);
	ch->c.path = ch->path;
	ch->c.kind = "iq_channel";
	ch->c.obj = ch;
	ch->c.status = is_tx ? tx_channel_fields : rx_channel_fields;
	ch->c.status_size = sizeof(channel_status_t);
	ch->c.get_status = channel_get_status;
	if (!is_tx) {
		ch->streams[0] = (control_stream_t){ .name = "iq", .help = "the samples of the channel before they are demodulated, I and Q, 1 is full scale",
			.channels = 2, .rate = rate };
		ch->c.streams = ch->streams;
	}
	rc = control_add(&ch->c);
	if (rc == 0)
		channels_n++;
	return rc;
}

int sdr_control_add(void *inst)
{
	sdr_channel_state_t channel;
	sdr_state_t state;
	const char *driver;
	int i, rc;

	sdr_control_remove();
	rc = sdr_get_state(inst, &state);
	if (rc < 0)
		return rc;
	instance = inst;
	/* nobody reads the samples of a receiver that is only the clock of the transmitter */
	rx_streams[0].name = sdr_config->rx_clock_only ? NULL : "iq";
	rx_streams[1].name = "spectrum";
	channels = calloc(2 * state.channels + 1, sizeof(*channels));
	if (!channels)
		return -ENOMEM;
	for (i = 0; i < PARTS_N && rc == 0; i++) {
		if ((parts[i].direction == RX && !state.rx.used) || (parts[i].direction == TX && !state.tx.used))
			continue;
		driver = (parts[i].direction == TX) ? state.tx.driver : state.rx.driver;
		if (parts[i].driver && (!driver || strcmp(parts[i].driver, driver)))
			continue;
		if (!(sdr_config->backend ? parts[i].on_backend : parts[i].on_device))
			continue;
		rc = control_add(parts[i].c);
		if (rc == 0 && parts[i].c == &rx) {
			rx_streams[0].rate = state.rx.rate;
			if (sdr_spectrum_init(&spectrum, state.rx.rate) < 0)
				rx_streams[1].name = NULL;
			sdr_set_iq_tap(iq_tap);
		}
	}
	for (i = 0; i < 2 && rc == 0 && !sdr_config->backend && !sdr_config->no_calibration; i++) {
		char driver[32], device[128];

		if (sdr_cal_found(i, driver, sizeof(driver), device, sizeof(device)) == 0)
			rc = control_add(&calibration[i]);
	}
	for (i = 0; i < state.channels && rc == 0; i++) {
		sdr_get_channel(inst, i, &channel);
		if (channel.rx_frequency != 0.0)
			rc = add_channel(i, 0, state.dsp_rate);
		if (channel.tx_frequency != 0.0 && rc == 0)
			rc = add_channel(i, 1, state.dsp_rate);
	}
	if (rc < 0)
		sdr_control_remove();
	else if (channels_n)
		sdr_set_channel_tap(channel_tap);
	return rc;
}

void sdr_control_fatal(int code)
{
	/* 1: an IQ file has failed; the other codes are those of the transmit path of a device */
	if (code > 1)
		control_event(&device, "tx_broken", &code);
	control_exit_code(code);
}

void sdr_control_remove(void)
{
	int i;

	sdr_set_iq_tap(NULL);
	sdr_set_channel_tap(NULL);
	for (i = 0; i < PARTS_N; i++)
		control_remove(parts[i].c);
	for (i = 0; i < 2; i++)
		control_remove(&calibration[i]);
	for (i = 0; i < channels_n; i++)
		control_remove(&channels[i].c);
	free(channels);
	channels = NULL;
	channels_n = 0;
	instance = NULL;
}
