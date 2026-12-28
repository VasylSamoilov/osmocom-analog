/* A station on the program's control socket (radio_control.h) */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <errno.h>
#include <math.h>
#include "../libsample/sample.h"
#include "../libcontrol/control.h"
#include "radio.h"
#include "rds_tables.h"
#include "rds_page.h"
#include "signal_meter.h"
#include "station_search.h"
#include "radio_control.h"

#define COMPONENTS_MAX	(15 + 2 * SCA_MAX)
#define NETWORKS_TEXT	(RDS_EON_MAX_ENTRIES * 560)	/* other networks of RDS as JSON (bytes) */
#define TAGS_TEXT	1800	/* two marked parts of a text as JSON (bytes) */

typedef struct item {
	control_component_t	c;
	char			path[48];
	radio_t			*radio;
	const signal_meter_t	*meter;
	int			sca;		/* index of the subcarrier */
	int			station;	/* index of the station */
	control_stream_t	streams[3];	/* of the station, the receiver or the modulation */
} item_t;

static item_t items[RADIO_CONTROL_STATIONS * COMPONENTS_MAX];
static int items_n;

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(struct_name, member), .unit = field_unit, .help = field_help }
#define FIELD_ENUM(struct_name, member, field_choices, field_help) \
	{ .name = #member, .type = CONTROL_ENUM, .offset = offsetof(struct_name, member), .choices = field_choices, .help = field_help }

static radio_t *radio_of(void *obj)
{
	return ((item_t *)obj)->radio;
}

/*
 * the station
 */

typedef struct station_cfg {
	double	freq;
} station_cfg_t;

static int (*tune_station)(radio_t *radio, double freq, char *why, size_t len);

void radio_control_set_tune(int (*tune)(radio_t *radio, double freq, char *why, size_t len))
{
	tune_station = tune;
}

static const setting_t station_settings[] = {
	{ .name = "freq", .type = SETTING_DOUBLE, .offset = offsetof(station_cfg_t, freq), .min = 1.0, .max = 1e11, .range = SETTING_REFUSE,
	  .apply = SETTING_LIVE, .unit = " Hz", .help = "on the air; a station that receives and transmits moves with both" },
	{ .name = NULL }
};

static int (*search_start)(radio_t *radio, const station_search_t *search, char *why, size_t len);
static int (*search_stop)(radio_t *radio);

void radio_control_set_search(int (*start)(radio_t *radio, const station_search_t *search, char *why, size_t len), int (*stop)(radio_t *radio))
{
	search_start = start;
	search_stop = stop;
}

static const char *const search_directions[] = { "up", "down", NULL };

static const setting_t search_args[] = {
	{ .name = "direction", .type = SETTING_ENUM, .offset = offsetof(station_search_t, down), .choices = search_directions, .range = SETTING_REFUSE,
	  .help = "to higher or lower frequencies; after the end of the band from its other end" },
	{ .name = "min_cnr", .type = SETTING_DOUBLE, .offset = offsetof(station_search_t, min_cnr), .def = 20.0, .min = 5.0, .max = 60.0, .range = SETTING_REFUSE,
	  .unit = " dB", .help = "a station has at least this carrier to noise" },
	{ .name = "step", .type = SETTING_DOUBLE, .offset = offsetof(station_search_t, step), .def = 100e3, .min = 10e3, .max = 1e6, .range = SETTING_REFUSE,
	  .unit = " Hz", .help = "between the channels, counted from low" },
	{ .name = "low", .type = SETTING_DOUBLE, .offset = offsetof(station_search_t, low), .def = 87.5e6, .min = 1e6, .max = 1e10, .range = SETTING_REFUSE,
	  .unit = " Hz", .help = "lowest channel" },
	{ .name = "high", .type = SETTING_DOUBLE, .offset = offsetof(station_search_t, high), .def = 108e6, .min = 1e6, .max = 1e10, .range = SETTING_REFUSE,
	  .unit = " Hz", .help = "highest channel" },
	{ .name = NULL }
};

static int station_search_run(void *obj, const void *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	if (!search_start) {
		snprintf(why, len, "this program has no search");
		return -ENOTSUP;
	}
	return search_start(radio_of(obj), args, why, len);
}

static int station_search_end(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	int rc = search_stop ? search_stop(radio_of(obj)) : -ENOENT;

	if (rc < 0)
		snprintf(why, len, "no search is running");
	return rc;
}

static const control_action_t station_rx_actions[] = {
	{ .name = "search", .help = "tune to the next FM station, the audio is muted meanwhile", .args = search_args, .args_size = sizeof(station_search_t), .run = station_search_run },
	{ .name = "search_stop", .help = "end the search, back to the frequency where it began", .run = station_search_end },
	{ .name = NULL }
};

typedef struct station_status {
	int	searching;
} station_status_t;

static const control_field_t station_rx_fields[] = {
	FIELD(station_status_t, searching, CONTROL_BOOL, NULL, "for the next station; freq is the one tried now"),
	{ .name = NULL }
};

static void station_get_status(void *obj, void *status)
{
	((station_status_t *)status)->searching = radio_of(obj)->rx_probe_on;
}

typedef struct search_done {
	int	found;
	double	freq, cnr;
} search_done_t;

static const control_field_t search_done_fields[] = {
	FIELD(search_done_t, found, CONTROL_BOOL, NULL, NULL),
	FIELD(search_done_t, freq, CONTROL_DOUBLE, "Hz", "the station received now"),
	FIELD(search_done_t, cnr, CONTROL_DOUBLE, "dB", "its carrier to noise; unknown when none was found"),
	{ .name = NULL }
};

static const control_event_t station_rx_events[] = {
	{ .name = "search_done", .help = "a search has ended by itself; without a station the receiver is where it began", .fields = search_done_fields },
	{ .name = NULL }
};

static const control_option_t station_options[] = {
	{ "freq", "frequency", NULL, NULL, NULL },
	{ NULL, NULL, NULL, NULL, NULL }
};

static void station_get_cfg(void *obj, void *cfg)
{
	const radio_t *radio = radio_of(obj);

	((station_cfg_t *)cfg)->freq = radio->frequency_p ? *radio->frequency_p : radio->frequency;
}

static enum setting_apply station_apply_class(void __attribute__((unused)) *obj, const setting_t *s)
{
	return tune_station ? s->apply : SETTING_RESTART;
}

static int station_apply(void *obj, const void *cfg, char *why, size_t len)
{
	return tune_station(radio_of(obj), ((const station_cfg_t *)cfg)->freq, why, len);
}

/*
 * reception: receiver
 */

typedef struct receiver_cfg {
	int	stereo, mono;
	double	blend_stereo, blend_mono, blend_hf_mono, blend_attack, blend_release;
	double	soft_mute;
	int	afc;
	double	afc_time, afc_max, deemphasis;
} receiver_cfg_t;

/* in the order of RX_STEREO_* */
static const char *const stereo_modes[] = { "highblend", "stereo", "mono", "blend", NULL };

#define RECEIVER_DOUBLE(member, minimum, maximum, setting_unit, setting_help) \
	{ .name = #member, .type = SETTING_DOUBLE, .offset = offsetof(receiver_cfg_t, member), .min = minimum, .max = maximum, \
	  .range = SETTING_REFUSE, .apply = SETTING_LIVE, .unit = setting_unit, .help = setting_help }

static const setting_t receiver_settings[] = {
	{ .name = "stereo", .type = SETTING_ENUM, .offset = offsetof(receiver_cfg_t, stereo), .choices = stereo_modes, .range = SETTING_REFUSE,
	  .apply = SETTING_LIVE, .help = "stereo always, mono, or by the CNR: blend (all of the difference fades out), highblend (above 3 kHz first)" },
	{ .name = "mono", .type = SETTING_BOOL, .offset = offsetof(receiver_cfg_t, mono), .range = SETTING_REFUSE, .apply = SETTING_LIVE,
	  .help = "mono whatever the stereo mode is" },
	RECEIVER_DOUBLE(blend_stereo, 0.0, 80.0, " dB", "full stereo from this CNR on"),
	RECEIVER_DOUBLE(blend_mono, 0.0, 80.0, " dB", "mono below this CNR"),
	RECEIVER_DOUBLE(blend_hf_mono, 0.0, 80.0, " dB", "no stereo above 3 kHz below this CNR"),
	RECEIVER_DOUBLE(blend_attack, 0.01, 60.0, " s", "time constant toward mono"),
	RECEIVER_DOUBLE(blend_release, 0.01, 60.0, " s", "time constant toward stereo"),
	RECEIVER_DOUBLE(soft_mute, 0.0, 60.0, " dB", "the most that a weak signal's audio is turned down, 0: off"),
	{ .name = "afc", .type = SETTING_BOOL, .offset = offsetof(receiver_cfg_t, afc), .range = SETTING_REFUSE, .apply = SETTING_LIVE,
	  .help = "follow the frequency of the carrier" },
	RECEIVER_DOUBLE(afc_time, 0.1, 10.0, " s", "time constant of the frequency measurement"),
	RECEIVER_DOUBLE(afc_max, 100.0, 50000.0, " Hz", "the largest correction"),
	RECEIVER_DOUBLE(deemphasis, 0.0, 1000.0, " us", "time constant: 75 in North America, 50 elsewhere, 750 land mobile, 0: none; what is sent keeps that of the start"),
	{ .name = NULL }
};

static const char *choose_blend(const void *cfg, char *value, size_t len)
{
	const receiver_cfg_t *c = cfg;

	snprintf(value, len, "%.15g,%.15g,%.15g", c->blend_stereo, c->blend_mono, c->blend_hf_mono);
	return "rx-blend";
}

static const char *choose_blend_time(const void *cfg, char *value, size_t len)
{
	const receiver_cfg_t *c = cfg;

	snprintf(value, len, "%.15g,%.15g", c->blend_attack, c->blend_release);
	return "rx-blend-time";
}

static const char *choose_afc(const void *cfg, char __attribute__((unused)) *value, size_t __attribute__((unused)) len)
{
	return ((const receiver_cfg_t *)cfg)->afc ? "afc" : "no-afc";
}

/* the option is in ms */
static const char *choose_afc_time(const void *cfg, char *value, size_t len)
{
	snprintf(value, len, "%.12g", ((const receiver_cfg_t *)cfg)->afc_time * 1000.0);
	return "afc-tc";
}

static const control_option_t receiver_options[] = {
	{ .setting = "stereo", .option = "rx-stereo" },
	{ .setting = "blend_stereo", .choose = choose_blend },
	{ .setting = "blend_mono", .choose = choose_blend },
	{ .setting = "blend_hf_mono", .choose = choose_blend },
	{ .setting = "blend_attack", .choose = choose_blend_time },
	{ .setting = "blend_release", .choose = choose_blend_time },
	{ .setting = "soft_mute", .option = "rx-soft-mute" },
	{ .setting = "afc", .also = "afc no-afc", .choose = choose_afc },
	{ .setting = "afc_time", .choose = choose_afc_time },
	{ .setting = "afc_max", .option = "afc-max" },
	{ .setting = "deemphasis", .option = "rx-emphasis" },
	{ .setting = NULL }
};

static void receiver_get_cfg(void *obj, void *cfg)
{
	const radio_t *radio = radio_of(obj);
	receiver_cfg_t *c = cfg;

	c->stereo = radio->opts.rx_stereo_mode;
	c->mono = radio->rx_forced_mono;
	c->blend_stereo = radio->opts.rx_blend_stereo;
	c->blend_mono = radio->opts.rx_blend_mono;
	c->blend_hf_mono = radio->opts.rx_blend_hf_mono;
	c->blend_attack = radio->opts.rx_blend_attack_s;
	c->blend_release = radio->opts.rx_blend_release_s;
	c->soft_mute = radio->rx_mute_on ? radio->opts.rx_soft_mute_db : 0.0;
	c->afc = radio->afc.enabled;
	c->afc_time = fmax(radio->afc.time_constant_s, 0.1);
	c->afc_max = radio->afc.max_correction_hz;
	c->deemphasis = radio->rx_time_constant_us;
}

static int receiver_apply(void *obj, const void *cfg, char *why, size_t len)
{
	radio_t *radio = radio_of(obj);
	const receiver_cfg_t *c = cfg;
	receiver_cfg_t old;

	receiver_get_cfg(obj, &old);
	if (!radio->stereo && (c->stereo != old.stereo || c->mono != old.mono)) {
		snprintf(why, len, "the station is not received in stereo");
		return -EINVAL;
	}
	if (c->blend_stereo <= c->blend_mono || c->blend_hf_mono < c->blend_mono || c->blend_hf_mono > c->blend_stereo) {
		snprintf(why, len, "blend_stereo must be above blend_mono, and blend_hf_mono between them");
		return -EINVAL;
	}
	if (radio->stereo && c->deemphasis != old.deemphasis && c->deemphasis != 50.0 && c->deemphasis != 75.0) {
		snprintf(why, len, "deemphasis: stereo has 50 or 75 us");
		return -EINVAL;
	}
	if (c->afc && radio->opts.mpx_in) {
		snprintf(why, len, "no AFC with a multiplex file, it needs the I/Q");
		return -EINVAL;
	}

	radio_set_stereo_mode(radio, c->stereo);
	if (c->mono != old.mono)
		radio_set_forced_mono(radio, c->mono);
	radio->opts.rx_blend_stereo = c->blend_stereo;
	radio->opts.rx_blend_mono = c->blend_mono;
	radio->opts.rx_blend_hf_mono = c->blend_hf_mono;
	radio->opts.rx_blend_attack_s = c->blend_attack;
	radio->opts.rx_blend_release_s = c->blend_release;
	if (c->soft_mute != old.soft_mute) {
		/* switched off, the depth stays for the key that switches it on again */
		if (c->soft_mute > 0.0)
			radio->opts.rx_soft_mute_db = c->soft_mute;
		radio_set_soft_mute(radio, c->soft_mute > 0.0);
	}
	if (c->afc_time != old.afc_time) {
		radio_afc_set_time_constant(radio, c->afc_time);
		/* computed again from the time constant */
		radio->afc.fll_alpha = 0.0;
	}
	if (c->afc_max != old.afc_max)
		radio_afc_set_max_correction(radio, c->afc_max);
	if (c->afc != old.afc)
		radio_afc_enable(radio, c->afc);
	if (c->deemphasis != old.deemphasis)
		radio_set_deemphasis(radio, c->deemphasis);
	return 0;
}

typedef struct receiver_status {
	double	freq, level, snr, cnr;
	int	pilot;
	double	pilot_level, blend_low, blend_high, mute_gain, afc_error, afc_correction;
} receiver_status_t;

#define FIELD_FREQ	FIELD(receiver_status_t, freq, CONTROL_DOUBLE, "Hz", "of the station")
#define FIELD_LEVEL	FIELD(receiver_status_t, level, CONTROL_DOUBLE, "dBFS", "of the I/Q that the receiver gets")
#define FIELD_SNR	FIELD(receiver_status_t, snr, CONTROL_DOUBLE, "dB", "spectrum at the station above the noise beside it")

static const control_field_t receiver_fields[] = {
	FIELD_FREQ, FIELD_LEVEL, FIELD_SNR,
	{ .name = NULL }
};

static const control_field_t receiver_fm_fields[] = {
	FIELD_FREQ, FIELD_LEVEL, FIELD_SNR,
	FIELD(receiver_status_t, cnr, CONTROL_DOUBLE, "dB", "carrier to noise in 200 kHz, from the demodulated signal"),
	FIELD(receiver_status_t, pilot, CONTROL_BOOL, NULL, "stereo pilot found"),
	FIELD(receiver_status_t, pilot_level, CONTROL_DOUBLE, "%", "of the rated deviation"),
	FIELD(receiver_status_t, blend_low, CONTROL_DOUBLE, "%", "stereo below 3 kHz"),
	FIELD(receiver_status_t, blend_high, CONTROL_DOUBLE, "%", "stereo above 3 kHz"),
	FIELD(receiver_status_t, mute_gain, CONTROL_DOUBLE, "dB", "of the soft mute"),
	FIELD(receiver_status_t, afc_error, CONTROL_DOUBLE, "Hz", "offset of the carrier that the AFC measures"),
	FIELD(receiver_status_t, afc_correction, CONTROL_DOUBLE, "Hz", "taken off by the AFC"),
	{ .name = NULL }
};

static double meter_value(double value)
{
	return (value > SIGNAL_METER_NO_VALUE) ? value : NAN;
}

static void receiver_get_status(void *obj, void *status)
{
	const item_t *item = obj;
	const radio_t *radio = item->radio;
	receiver_status_t *s = status;
	int stereo = radio->stereo && radio->rx_pilot_locked && !radio->rx_forced_mono;

	s->freq = radio->frequency_p ? *radio->frequency_p : radio->frequency;
	s->level = s->snr = s->cnr = s->afc_error = s->afc_correction = NAN;
	if (item->meter) {
		s->level = meter_value(signal_meter_get_raw_dbfs(item->meter));
		if (isfinite(meter_value(signal_meter_get_noise_floor(item->meter))))
			s->snr = signal_meter_get_snr(item->meter);
	}
	if (radio->modulation != MODULATION_FM)
		return;
	if (radio->rx_cnr.valid)
		s->cnr = radio->rx_cnr.cnr_db;
	s->pilot = radio->rx_pilot_locked;
	s->pilot_level = radio->rx_pilot_mag_avg * 100.0;
	s->blend_low = stereo ? radio->rx_blend_lo * 100.0 : 0.0;
	s->blend_high = stereo ? radio->rx_blend_hi * 100.0 : 0.0;
	s->mute_gain = 20.0 * log10(radio->rx_mute_gain);
	if (radio->afc.enabled) {
		s->afc_error = radio->afc.freq_error_hz;
		s->afc_correction = radio->afc.correction_hz;
	}
}

/*
 * reception: CTCSS / DCS
 */

static const char *const subaud_modes[] = { "off", "ctcss", "dcs", "any", NULL };
static const char *const subaud_senses[] = { "a", "b", NULL };

typedef struct tone_rx_status {
	int		open_now;
	double		heard_tone;
	char		heard_code[8];
	int		heard_sense;
	double		heard_level, tone_error;
	unsigned long	opens, bursts, turnoffs;
} tone_rx_status_t;

static const control_field_t tone_rx_fields[] = {
	FIELD(tone_rx_status_t, open_now, CONTROL_BOOL, NULL, "the audio passes"),
	FIELD(tone_rx_status_t, heard_tone, CONTROL_DOUBLE, "Hz", "CTCSS tone received now"),
	FIELD(tone_rx_status_t, heard_code, CONTROL_STRING, NULL, "DCS code received now, octal"),
	FIELD_ENUM(tone_rx_status_t, heard_sense, subaud_senses, "sense of this code"),
	FIELD(tone_rx_status_t, heard_level, CONTROL_DOUBLE, "Hz", "deviation of the tone or code"),
	FIELD(tone_rx_status_t, tone_error, CONTROL_DOUBLE, "%", "offset of the tone from its frequency"),
	FIELD(tone_rx_status_t, opens, CONTROL_ULONG, NULL, "times opened"),
	FIELD(tone_rx_status_t, bursts, CONTROL_ULONG, NULL, "reverse bursts received"),
	FIELD(tone_rx_status_t, turnoffs, CONTROL_ULONG, NULL, "turn-off codes received"),
	{ .name = NULL }
};

static void tone_rx_get_cfg(void *obj, void *cfg)
{
	subaud_dec_get_cfg(&radio_of(obj)->rx_subaud, cfg);
}

static int tone_rx_apply(void *obj, const void *cfg, char *why, size_t len)
{
	const char *bad = NULL;
	int rc = subaud_dec_cfg_check(cfg, &bad);

	if (rc < 0) {
		snprintf(why, len, "%s is not valid", bad);
		return rc;
	}
	return subaud_dec_apply(&radio_of(obj)->rx_subaud, cfg);
}

static void tone_rx_get_status(void *obj, void *status)
{
	tone_rx_status_t *s = status;
	subaud_dec_status_t d;

	subaud_dec_get_status(&radio_of(obj)->rx_subaud, &d);
	s->open_now = d.open;
	s->heard_tone = (d.heard_hz > 0.0) ? d.heard_hz : NAN;
	s->heard_sense = -1;
	if (d.heard_code >= 0) {
		snprintf(s->heard_code, sizeof(s->heard_code), "%03o", d.heard_code & 0777);
		s->heard_sense = d.heard_sense;
	}
	s->heard_level = (d.level_hz > 0.0) ? d.level_hz : NAN;
	s->tone_error = (d.heard_hz > 0.0) ? d.freq_err * 100.0 : NAN;
	s->opens = d.opens;
	s->bursts = d.bursts;
	s->turnoffs = d.turnoffs;
}

static int tone_rx_reset_counters(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result,
				  char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	subaud_dec_reset_counters(&radio_of(obj)->rx_subaud);
	return 0;
}

#define RESET_COUNTERS(function)	{ .name = "reset_counters", .help = "the counters start at zero again", .run = function }

static const control_action_t tone_rx_actions[] = { RESET_COUNTERS(tone_rx_reset_counters), { .name = NULL } };

/*
 * reception: squelch
 */

typedef struct squelch_status {
	int		open_now;
	double		quality;
	unsigned long	opens;
} squelch_status_t;

#define SQUELCH_FIELDS(quality_name, quality_help) { \
	FIELD(squelch_status_t, open_now, CONTROL_BOOL, NULL, "the audio passes"), \
	{ .name = quality_name, .type = CONTROL_DOUBLE, .offset = offsetof(squelch_status_t, quality), .unit = "dB", .help = quality_help }, \
	FIELD(squelch_status_t, opens, CONTROL_ULONG, NULL, "times opened"), \
	{ .name = NULL } }

static const control_field_t squelch_fm_fields[] = SQUELCH_FIELDS("sinad", "estimate from the noise above the audio");
static const control_field_t squelch_am_fields[] = SQUELCH_FIELDS("cnr", "carrier to noise in the channel");

static void squelch_fm_get_cfg(void *obj, void *cfg)
{
	fmsql_get_cfg(&radio_of(obj)->rx_sql, cfg);
}

static int squelch_fm_apply(void *obj, const void *cfg, char *why, size_t len)
{
	return radio_rx_squelch_apply(radio_of(obj), cfg, why, len);
}

static void squelch_fm_get_status(void *obj, void *status)
{
	const radio_t *radio = radio_of(obj);
	squelch_status_t *s = status;
	fmsql_status_t f;

	fmsql_get_status(&radio->rx_sql, &f);
	s->open_now = f.open || radio->rx_sql.cfg.mode == FMSQL_OFF;
	s->quality = (radio->rx_sql.cfg.mode == FMSQL_OFF) ? NAN : f.sinad_db;
	s->opens = f.opens;
}

static int squelch_fm_reset_counters(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result,
				     char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	fmsql_reset_counters(&radio_of(obj)->rx_sql);
	return 0;
}

static void squelch_am_get_cfg(void *obj, void *cfg)
{
	amsql_get_cfg(&radio_of(obj)->rx_amsql, cfg);
}

static int squelch_am_apply(void *obj, const void *cfg, char *why, size_t len)
{
	return radio_rx_am_squelch_apply(radio_of(obj), cfg, why, len);
}

static void squelch_am_get_status(void *obj, void *status)
{
	const radio_t *radio = radio_of(obj);
	squelch_status_t *s = status;
	amsql_status_t a;

	amsql_get_status(&radio->rx_amsql, &a);
	s->open_now = a.open || radio->rx_amsql.cfg.mode == AMSQL_OFF;
	s->quality = (radio->rx_amsql.cfg.mode == AMSQL_OFF) ? NAN : a.cnr_db;
	s->opens = a.opens;
}

static int squelch_am_reset_counters(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result,
				     char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	amsql_reset_counters(&radio_of(obj)->rx_amsql);
	return 0;
}

static const control_action_t squelch_fm_actions[] = { RESET_COUNTERS(squelch_fm_reset_counters), { .name = NULL } };
static const control_action_t squelch_am_actions[] = { RESET_COUNTERS(squelch_am_reset_counters), { .name = NULL } };

/*
 * reception: a recording of each message
 */

static const control_field_t record_fields[] = {
	FIELD(msgrec_status_t, recording, CONTROL_BOOL, NULL, "a message is being recorded"),
	FIELD(msgrec_status_t, name, CONTROL_STRING, NULL, "file of this message or the last one, without extension"),
	{ .name = "length", .type = CONTROL_DOUBLE, .offset = offsetof(msgrec_status_t, length_s), .unit = "s", .ticks = 1, .help = "of this message so far" },
	{ .name = "directory", .type = CONTROL_STRING, .offset = offsetof(msgrec_status_t, dir), .help = "in use" },
	FIELD(msgrec_status_t, messages, CONTROL_ULONG, NULL, "written"),
	{ .name = "too_short", .type = CONTROL_ULONG, .offset = offsetof(msgrec_status_t, short_dropped), .help = "not kept, shorter than min" },
	FIELD(msgrec_status_t, deleted, CONTROL_ULONG, NULL, "older ones, more than keep"),
	FIELD(msgrec_status_t, errors, CONTROL_ULONG, NULL, "could not be written"),
	{ .name = NULL }
};

static void record_get_cfg(void *obj, void *cfg)
{
	msgrec_get_cfg(&radio_of(obj)->rx_rec, cfg);
}

static int record_apply(void *obj, const void *cfg, char *why, size_t len)
{
	return radio_rx_record_apply(radio_of(obj), cfg, why, len);
}

static void record_get_status(void *obj, void *status)
{
	msgrec_get_status(&radio_of(obj)->rx_rec, status);
}

static int record_reset_counters(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result,
				 char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	msgrec_reset_counters(&radio_of(obj)->rx_rec);
	return 0;
}

static const control_action_t record_actions[] = { RESET_COUNTERS(record_reset_counters), { .name = NULL } };

/*
 * RDS, for both directions
 */

/* 8 characters of the RDS character set as UTF-8, without the spaces that fill them up */
static void rds_get_name(const char *name, char *out, size_t size)
{
	size_t len;

	rds_text_to_display((const uint8_t *)name, 8, out, size);
	for (len = strlen(out); len && out[len - 1] == ' '; len--)
		out[len - 1] = '\0';
}

/* The frequencies of another network, each in the form that the action network takes */
static void rds_network_af(json_out_t *out, const rds_eon_entry_t *eon, int region2)
{
	char text[32];
	int i;

	json_open(out, "af", '[');
	for (i = 0; i < eon->af_count; i++) {
		if (eon->af_type[i] == RDS_AF_FREQ_VHF)
			snprintf(text, sizeof(text), "%.1f", eon->af[i] / 10.0);
		else
			snprintf(text, sizeof(text), "%s%d", (eon->af_type[i] == RDS_AF_FREQ_LF) ? "LF" : "MF", eon->af[i]);
		json_string(out, NULL, text);
	}
	for (i = 0; !eon->af_count && i < eon->mapped_af_count; i++) {
		const rds_mapped_af_t *pair = &eon->mapped_af[i];
		double tuned = 87.5 + pair->tuned_af / 10.0;

		if (pair->kind == RDS_MAPPED_LF_MF)
			snprintf(text, sizeof(text), "%.1f>%s%d", tuned, (pair->on_af <= 15) ? "LF" : "MF", rds_lf_mf_code_to_freq(pair->on_af, region2));
		else
			snprintf(text, sizeof(text), "%.1f>%.1f", tuned, ((pair->kind == RDS_MAPPED_OTHER_FM) ? 64.0 : 87.5) + pair->on_af / 10.0);
		json_string(out, NULL, text);
	}
	json_close(out, ']');
}

/* Received networks have only what has arrived of them; one that a single group
 * named may be a wrongly corrected PI */
static void rds_get_networks(const rds_eon_entry_t *eon, int count, int received, int region2, char *out, size_t size)
{
	char name[33], pi[8];
	json_out_t item = { 0 };
	int i;

	out[0] = '\0';
	for (i = 0; i < count; i++, eon++) {
		if (received && eon->groups < 2)
			continue;
		snprintf(pi, sizeof(pi), "%04X", eon->pi);
		rds_get_name(eon->ps, name, sizeof(name));
		json_reset(&item);
		json_open(&item, NULL, '{');
		json_string(&item, "pi", pi);
		json_string(&item, "name", (!received || eon->ps_segments == 0xf) ? name : NULL);
		json_number(&item, "pty", (!received || (eon->enable_flags & RDS_EON_FLAG_PTY)) ? eon->pty : NAN);
		json_bool(&item, "tp", eon->tp);
		json_bool(&item, "ta", eon->ta);
		rds_network_af(&item, eon, region2);
		json_close(&item, '}');
		json_list_add(out, size, &item);
	}
	json_free(&item);
}

/*
 * reception: RDS
 */

typedef struct rds_status {
	int	sync;
	char	pi[8], ps[64], text[512], tags[TAGS_TEXT], ert[RDS_ERT_LENGTH * 3 + 1], ert_tags[TAGS_TEXT], ptyn[33], ecc[8], item[16];
	double	clock, clock_offset;
	int	pty, tp, ta, music, stereo, artificial_head, compressed, dynamic_pty, language;
	double	errors;
	int	groups;
	long	blocks_ok, blocks_bad;
	char	networks[NETWORKS_TEXT];
	double	traffic_table, traffic_country, traffic_extended_country, traffic_service, traffic_gap, traffic_encryption_identifier;
	int	traffic_encrypted, traffic_all_frequencies;
	char	traffic_provider[33], traffic_scope[64];
} rds_status_t;

static const control_field_t rds_fields[] = {
	FIELD(rds_status_t, sync, CONTROL_BOOL, NULL, "blocks are being received"),
	FIELD(rds_status_t, pi, CONTROL_STRING, NULL, "programme identification, hexadecimal"),
	FIELD(rds_status_t, ps, CONTROL_STRING, NULL, "programme service name"),
	FIELD(rds_status_t, text, CONTROL_STRING, NULL, "radio text"),
	FIELD(rds_status_t, tags, CONTROL_LIST, NULL, "RadioText Plus: the parts of the text that are marked, each with type and text"),
	FIELD(rds_status_t, ert, CONTROL_STRING, NULL, "enhanced radio text, once it is complete"),
	FIELD(rds_status_t, ert_tags, CONTROL_LIST, NULL, "RadioText Plus: the parts of the enhanced text that are marked, each with type and text"),
	FIELD(rds_status_t, pty, CONTROL_INT, NULL, "programme type"),
	FIELD(rds_status_t, ptyn, CONTROL_STRING, NULL, "name of the programme type"),
	FIELD(rds_status_t, item, CONTROL_STRING, NULL, "programme item number, the planned start: day hour:minute"),
	FIELD(rds_status_t, ecc, CONTROL_STRING, NULL, "extended country code, hexadecimal"),
	FIELD(rds_status_t, language, CONTROL_INT, NULL, "language code, 0: not told"),
	FIELD(rds_status_t, music, CONTROL_BOOL, NULL, "music, false: speech"),
	FIELD(rds_status_t, stereo, CONTROL_BOOL, NULL, "decoder information: stereo"),
	FIELD(rds_status_t, artificial_head, CONTROL_BOOL, NULL, "decoder information: recorded with an artificial head"),
	FIELD(rds_status_t, compressed, CONTROL_BOOL, NULL, "decoder information: compressed"),
	FIELD(rds_status_t, dynamic_pty, CONTROL_BOOL, NULL, "decoder information: the programme type changes"),
	FIELD(rds_status_t, clock, CONTROL_TIME, NULL, "date and time last received"),
	FIELD(rds_status_t, clock_offset, CONTROL_DOUBLE, "h", "local time of the station against UTC, as received with the clock"),
	FIELD(rds_status_t, tp, CONTROL_BOOL, NULL, "a programme with traffic announcements"),
	FIELD(rds_status_t, ta, CONTROL_BOOL, NULL, "a traffic announcement now"),
	FIELD(rds_status_t, errors, CONTROL_DOUBLE, "%", "blocks with errors, lately"),
	FIELD(rds_status_t, groups, CONTROL_INT, NULL, "received"),
	FIELD(rds_status_t, blocks_ok, CONTROL_LONG, NULL, NULL),
	FIELD(rds_status_t, blocks_bad, CONTROL_LONG, NULL, NULL),
	FIELD(rds_status_t, networks, CONTROL_LIST, NULL, "other networks the station tells of (EON): pi, name, pty, tp, ta, af; null: has not arrived"),
	FIELD(rds_status_t, traffic_table, CONTROL_DOUBLE, NULL, "traffic messages (RDS-TMC): number of the location table, of an encrypted service that before encryption"),
	FIELD(rds_status_t, traffic_country, CONTROL_DOUBLE, NULL, "traffic messages: country code of the location table, null: not told, then it is that of the PI"),
	FIELD(rds_status_t, traffic_extended_country, CONTROL_DOUBLE, NULL, "traffic messages: extended country code of the location table"),
	FIELD(rds_status_t, traffic_service, CONTROL_DOUBLE, NULL, "traffic messages: service identifier, 0: a general service"),
	FIELD(rds_status_t, traffic_provider, CONTROL_STRING, NULL, "traffic messages: name of the service provider"),
	FIELD(rds_status_t, traffic_scope, CONTROL_LIST, NULL, "traffic messages: international, national, regional, urban"),
	FIELD(rds_status_t, traffic_all_frequencies, CONTROL_BOOL, NULL, "traffic messages: all frequencies of the programme have the service"),
	FIELD(rds_status_t, traffic_gap, CONTROL_DOUBLE, NULL, "traffic messages: least number of other groups between two of the service"),
	FIELD(rds_status_t, traffic_encrypted, CONTROL_BOOL, NULL, "traffic messages: the location codes are encrypted; null: there is no service, or not known yet"),
	FIELD(rds_status_t, traffic_encryption_identifier, CONTROL_DOUBLE, NULL, "traffic messages: which parameters of the service's key the encryption uses now, 0 to 31"),
	{ .name = NULL }
};

/* The byte at which a character starts */
static int rds_utf8_position(const uint8_t *text, int len, int character)
{
	int i;

	for (i = 0; i < len; i++) {
		if ((text[i] & 0xc0) != 0x80 && character-- == 0)
			break;
	}
	return i;
}

/* The marked parts of a text, in the characters of RDS or (enhanced) of UTF-8; without a part of which a
 * character has not been received (received: status of each, NULL: all there) */
static void rds_get_tags(const rds_rtplus_tag_t *tags, int count, const uint8_t *text, const uint8_t *received, int len, int enhanced, char *out, size_t size)
{
	char part[RDS_ERT_LENGTH * 3 + 1];
	json_out_t item = { 0 };
	int i, from, to;

	out[0] = '\0';
	for (i = 0; i < count; i++) {
		from = tags[i].start;
		to = from + tags[i].length;
		if (enhanced) {
			from = rds_utf8_position(text, len, from);
			to = rds_utf8_position(text, len, to);
		}
		if (tags[i].content_type == RDS_RTPLUS_CT_DUMMY || from >= len || to > len)
			continue;
		if (received && memchr(received + from, RDS_STATUS_NONE, to - from))
			continue;
		if (enhanced)
			snprintf(part, sizeof(part), "%.*s", to - from, (const char *)text + from);
		else
			rds_text_to_display(text + from, to - from, part, sizeof(part));
		json_reset(&item);
		json_open(&item, NULL, '{');
		json_string(&item, "type", rds_get_rtplus_content_type(tags[i].content_type));
		json_string(&item, "text", part);
		json_close(&item, '}');
		json_list_add(out, size, &item);
	}
	json_free(&item);
}

/* The enhanced text as UTF-8 */
static void rds_get_received_ert(const rds_decoder_t *rds, char *out, size_t size)
{
	uint8_t text[RDS_ERT_LENGTH];
	size_t len = 0;

	out[0] = '\0';
	if (!rds->ert_has_complete)
		return;
	rds_dec_get_ert(rds, text, &len, sizeof(text));
	len = (rds->ert_dec_complete.encoding == RDS_ERT_ENCODING_UTF8) ? rds_sanitize_utf8((const char *)text, len, out, size)
									: rds_ucs2_to_utf8(text, len & ~(size_t)1, out, size);
	out[len] = '\0';
}

static double known(int value)
{
	return (value < 0) ? NAN : value;
}

static void rds_get_traffic_service(const rds_decoder_t *rds, rds_status_t *s)
{
	static const char *const scopes[4] = { "international", "national", "regional", "urban" };
	rds_tmc_service_t service;
	json_out_t word = { 0 };
	int i;

	rds_dec_get_tmc_service(rds, &service);
	s->traffic_table = known(service.table);
	s->traffic_country = known(service.country);
	s->traffic_extended_country = known(service.extended_country);
	s->traffic_service = known(service.service);
	s->traffic_gap = known(service.gap);
	s->traffic_encryption_identifier = known(service.encryption_id);
	s->traffic_encrypted = service.encrypted;
	s->traffic_all_frequencies = service.all_frequencies;
	snprintf(s->traffic_provider, sizeof(s->traffic_provider), "%s", service.provider);
	s->traffic_scope[0] = '\0';
	for (i = 0; i < 4 && service.scope >= 0; i++) {
		if (!(service.scope & (8 >> i)))
			continue;
		json_reset(&word);
		json_string(&word, NULL, scopes[i]);
		json_list_add(s->traffic_scope, sizeof(s->traffic_scope), &word);
	}
	json_free(&word);
}

static void rds_get_status(void *obj, void *status)
{
	const rds_decoder_t *rds = &radio_of(obj)->rds_dec;
	rds_status_t *s = status;

	s->sync = rds->synced;
	if (rds->station_pi)
		snprintf(s->pi, sizeof(s->pi), "%04X", rds->station_pi);
	/* the last whole name of this station; before the first one, the parts of it that are there */
	if (rds->ps_prev_successful[0] && rds->ps_successful_pi == rds->station_pi)
		rds_text_to_display((const uint8_t *)rds->ps_prev_successful, 8, s->ps, sizeof(s->ps));
	else if (rds->ps_segments && !rds->ps_prev_successful[0])
		rds_text_to_display((const uint8_t *)rds->ps, 8, s->ps, sizeof(s->ps));
	/* a carriage return ends a text shorter than its groups */
	if (rds->rt_display_version != 0xff)
		rds_text_to_display((const uint8_t *)rds->rt, strcspn(rds->rt, "\r"), s->text, sizeof(s->text));
	rds_get_tags(rds->rtplus.text_tags, rds->rtplus.text_tag_count, (const uint8_t *)rds->rt, rds->rt_status, strcspn(rds->rt, "\r"), 0, s->tags, sizeof(s->tags));
	rds_get_received_ert(rds, s->ert, sizeof(s->ert));
	rds_get_tags(rds->ert_plus.text_tags, rds->ert_plus.text_tag_count, (const uint8_t *)s->ert, NULL, strlen(s->ert), 1, s->ert_tags, sizeof(s->ert_tags));
	if (rds->ptyn_segments == 3)
		rds_get_name(rds->ptyn, s->ptyn, sizeof(s->ptyn));
	if (rds->pin_day)
		snprintf(s->item, sizeof(s->item), "%02d %02d:%02d", rds->pin_day, rds->pin_hour, rds->pin_minute);
	if (rds->ecc)
		snprintf(s->ecc, sizeof(s->ecc), "%02X", rds->ecc);
	s->language = rds->language_code;
	s->music = rds->ms;
	s->stereo = rds->di_stereo;
	s->artificial_head = rds->di_artificial_head;
	s->compressed = rds->di_compressed;
	s->dynamic_pty = rds->di_dynamic_pty;
	s->clock = rds->ct_valid ? (double)rds->ct_utc_timestamp : NAN;
	s->clock_offset = rds->ct_valid ? rds->ct_offset / 2.0 : NAN;
	s->pty = rds->pty;
	s->tp = rds->tp;
	s->ta = rds->ta;
	s->errors = rds->blocks_received ? rds->ber_percent : NAN;
	s->groups = rds->groups_received;
	s->blocks_ok = rds->blocks_ok;
	s->blocks_bad = rds->blocks_bad;
	rds_get_networks(rds->eon, rds->eon_count, 1, rds->force_rbds || RDS_IS_ITU_REGION2(rds->ecc), s->networks, sizeof(s->networks));
	rds_get_traffic_service(rds, s);
}

typedef struct received_page {
	char		address[8];
	const char	*type, *text;
	int		international, country, repeat, counter, tone;
} received_page_t;

static const control_field_t rds_page_fields[] = {
	{ .name = "to", .type = CONTROL_STRING, .offset = offsetof(received_page_t, address), .help = "the pager, 6 digits" },
	FIELD(received_page_t, type, CONTROL_TEXT, NULL, NULL),
	FIELD(received_page_t, text, CONTROL_TEXT, NULL, NULL),
	FIELD(received_page_t, tone, CONTROL_INT, NULL, "with a tone: which one"),
	FIELD(received_page_t, repeat, CONTROL_BOOL, NULL, "enhanced paging: sent before"),
	FIELD(received_page_t, counter, CONTROL_INT, NULL, "enhanced paging: of the calls of this pager"),
	FIELD(received_page_t, international, CONTROL_BOOL, NULL, "enhanced paging"),
	FIELD(received_page_t, country, CONTROL_INT, NULL, "of an international call (E.212), 0: not known"),
	{ .name = NULL }
};

typedef struct received_traffic {
	int		event, location, direction, extent, diversion, encrypted, complete;
	double		table, country, duration;
	char		contents[RDS_TMC_ITEMS_MAX * 100 + 200];
} received_traffic_t;

static const char *const traffic_directions[] = { "positive", "negative", NULL };

static const control_field_t rds_traffic_fields[] = {
	FIELD(received_traffic_t, event, CONTROL_INT, NULL, "event code (ISO 14819-2); 2047 cancels the messages for the location"),
	FIELD(received_traffic_t, location, CONTROL_INT, NULL, "location code (ISO 14819-3), not usable when encrypted; 65535: all locations"),
	FIELD(received_traffic_t, table, CONTROL_DOUBLE, NULL, "number of the location table of all location codes in the message, it may be a foreign one"),
	FIELD(received_traffic_t, country, CONTROL_DOUBLE, NULL, "country code of that table, null: not told, then it is that of the PI"),
	{ .name = "direction", .type = CONTROL_ENUM, .offset = offsetof(received_traffic_t, direction), .choices = traffic_directions,
	  .help = "along the road from the location: where the queue grows to, against the traffic concerned" },
	FIELD(received_traffic_t, extent, CONTROL_INT, NULL, "steps in this direction to other locations that are concerned too, 0 to 31"),
	FIELD(received_traffic_t, diversion, CONTROL_BOOL, NULL, "a diversion is recommended"),
	FIELD(received_traffic_t, duration, CONTROL_DOUBLE, NULL, "duration code, 0 to 7 (ISO 14819-1 5.3.5); null: none was sent"),
	FIELD(received_traffic_t, contents, CONTROL_LIST, NULL, "optional contents in the order sent: type, code, text (null: the code has no meaning without a table)"),
	FIELD(received_traffic_t, encrypted, CONTROL_BOOL, NULL, "all location codes of the message are encrypted"),
	FIELD(received_traffic_t, complete, CONTROL_BOOL, NULL, "false: the last groups of the message are missing"),
	{ .name = NULL }
};

static const control_event_t rds_events[] = {
	{ .name = "received", .help = "a paging message (see --rds-rx-paging)", .fields = rds_page_fields },
	{ .name = "traffic_received", .help = "a new traffic message (RDS-TMC); repetitions are not told", .fields = rds_traffic_fields },
	{ .name = NULL }
};

static void rds_page_received(const rds_paging_rx_msg_t *msg, void *arg)
{
	const item_t *item = arg;
	char text[RDS_PAGING_DISP_SIZE];
	received_page_t page = {
		.type = rds_paging_type_name(msg->type), .text = msg->text, .tone = msg->tonetype, .repeat = msg->r_flag,
		.counter = msg->call_counter, .international = msg->ni, .country = msg->country_code,
	};

	snprintf(page.address, sizeof(page.address), "%06u", msg->address % 1000000);
	if (msg->type == RDS_PAGING_ALPHA) {
		rds_text_to_display((const uint8_t *)msg->text, msg->len, text, sizeof(text));
		page.text = text;
	}
	control_event(&item->c, "received", &page);
}

static void rds_traffic_received(const rds_tmc_msg_t *msg, void *arg)
{
	const item_t *item = arg;
	received_traffic_t traffic = {
		.event = msg->event, .location = msg->location, .extent = msg->extent, .diversion = msg->diversion,
		.encrypted = msg->encrypted, .complete = msg->complete, .direction = msg->direction,
		.table = msg->table ? msg->table : NAN, .country = msg->country ? msg->country : NAN,
		.duration = (msg->f || msg->dp) ? msg->dp : NAN,
	};
	json_out_t part = { 0 };
	char text[160];
	int i;

	for (i = 0; i < msg->item_count; i++) {
		json_reset(&part);
		json_open(&part, NULL, '{');
		json_string(&part, "type", rds_tmc_item_name(&msg->items[i]));
		json_integer(&part, "code", msg->items[i].value);
		json_string(&part, "text", rds_tmc_item_text(msg, &msg->items[i], text, sizeof(text)) ? text : NULL);
		json_close(&part, '}');
		json_list_add(traffic.contents, sizeof(traffic.contents), &part);
	}
	json_free(&part);
	control_event(&item->c, "traffic_received", &traffic);
}

/*
 * SCA subcarriers, one table of settings for both directions
 */

static void sca_get_cfg(void *obj, void *cfg)
{
	const item_t *item = obj;

	*(sca_cfg_t *)cfg = item->radio->opts.sca[item->sca];
}

static int sca_apply(void *obj, const void *cfg, char *why, size_t len)
{
	return radio_sca_apply(radio_of(obj), ((item_t *)obj)->sca, cfg, why, len);
}

static const control_field_t sca_rx_fields[] = {
	{ .name = "offset", .type = CONTROL_DOUBLE, .offset = offsetof(sca_rx_status_t, disc_mean_hz), .unit = "Hz",
	  .help = "mean of the discriminator, with the DC of the audio" },
	{ .name = "deviation_rms", .type = CONTROL_DOUBLE, .offset = offsetof(sca_rx_status_t, disc_rms_hz), .unit = "Hz", .help = "last second" },
	{ .name = "deviation_peak", .type = CONTROL_DOUBLE, .offset = offsetof(sca_rx_status_t, disc_peak_hz), .unit = "Hz", .help = "last second" },
	{ .name = "level", .type = CONTROL_DOUBLE, .offset = offsetof(sca_rx_status_t, chan_level), .unit = "%",
	  .help = "all that is in its channel, of the main deviation" },
	{ .name = NULL }
};

static void sca_rx_status(void *obj, void *status)
{
	const item_t *item = obj;

	sca_rx_get_status(&item->radio->sca[item->sca].rx, status);
}

static const control_field_t sca_tx_fields[] = {
	{ .name = "peak", .type = CONTROL_DOUBLE, .offset = offsetof(sca_tx_status_t, peak), .help = "highest deviation sent, 1: the rated one" },
	{ .name = "limited", .type = CONTROL_ULONG, .offset = offsetof(sca_tx_status_t, limited), .help = "audio samples turned down to the rated deviation" },
	{ .name = "gain_min", .type = CONTROL_DOUBLE, .offset = offsetof(sca_tx_status_t, gain_min), .help = "the lowest gain of these" },
	{ .name = NULL }
};

static void sca_tx_status(void *obj, void *status)
{
	const item_t *item = obj;

	sca_tx_get_status(&item->radio->sca[item->sca].tx, status);
}

static int sca_tx_reset(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result,
			char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	radio_sca_reset_counters(radio_of(obj), ((item_t *)obj)->sca);
	return 0;
}

static const control_action_t sca_tx_actions[] = { RESET_COUNTERS(sca_tx_reset), { .name = NULL } };

/*
 * transmission: modulation
 */

typedef struct modulation_status {
	long	limited, clipped, multiplex_clipped;
	double	gain_min;
} modulation_status_t;

static const control_field_t modulation_fields[] = {
	FIELD(modulation_status_t, limited, CONTROL_LONG, NULL, "samples for which the limiter took the gain back, since the start"),
	FIELD(modulation_status_t, gain_min, CONTROL_DOUBLE, "dB", "the least gain of the limiter since the start"),
	FIELD(modulation_status_t, clipped, CONTROL_LONG, NULL, "samples that the clipper cut"),
	FIELD(modulation_status_t, multiplex_clipped, CONTROL_LONG, NULL, "FM: samples cut to stay within the deviation"),
	{ .name = NULL }
};

static void modulation_get_status(void *obj, void *status)
{
	const radio_t *radio = radio_of(obj);
	const radio_txlim_t *limiter = radio->tx_scaler ? radio->tx_scaler : radio->tx_lim;
	modulation_status_t *s = status;

	s->limited = limiter ? limiter->limited : 0;
	s->gain_min = limiter ? 20.0 * log10(limiter->g_min) : NAN;
	s->clipped = radio->tx_clipper_hits;
	s->multiplex_clipped = radio->tx_mpx_clipped;
}

/*
 * transmission: test signal
 */

typedef struct test_cfg {
	int	signal;
} test_cfg_t;

/* in the order of RADIO_TEST_* */
static const char *const test_signals[] = { "off", "tone", "cycle", NULL };

static const setting_t test_settings[] = {
	{ .name = "signal", .type = SETTING_ENUM, .offset = offsetof(test_cfg_t, signal), .choices = test_signals, .range = SETTING_REFUSE,
	  .apply = SETTING_LIVE, .help = "instead of the audio of the station: tone: 1 kHz, in stereo 400 Hz right (not with audio of one channel); "
	  "cycle: 32 s of silence, 1 kHz, tones, noise and clock frames that recalibrate measures, needs keying.always; off: the audio, if the station has any" },
	{ .name = NULL }
};

/* the one that a station without audio was started with */
static enum radio_test_signal test_of_start(const radio_t *radio)
{
	return (radio->tx_audio_mode == AUDIO_MODE_TESTTONE) ? RADIO_TEST_TONE : (radio->tx_audio_mode == AUDIO_MODE_TESTSIG) ? RADIO_TEST_CYCLE : RADIO_TEST_OFF;
}

static enum radio_test_signal test_sent(const radio_t *radio)
{
	return radio->tx_test_signal ? radio->tx_test_signal : test_of_start(radio);
}

static void test_get_cfg(void *obj, void *cfg)
{
	((test_cfg_t *)cfg)->signal = test_sent(radio_of(obj));
}

static int test_apply(void *obj, const void *cfg, char *why, size_t len)
{
	radio_t *radio = radio_of(obj);
	int signal = ((const test_cfg_t *)cfg)->signal, rc;

	txctl_cfg_t keying;

	if (signal == RADIO_TEST_OFF && test_of_start(radio)) {
		snprintf(why, len, "the station has no other audio");
		return -EINVAL;
	}
	txctl_get_cfg(&radio->txctl, &keying);
	if (signal == RADIO_TEST_CYCLE && !keying.always) {
		snprintf(why, len, "the cycle needs a transmitter that is always on (keying.always), it must not be cut");
		return -EINVAL;
	}
	/* its tones go up to 15 kHz */
	if (signal == RADIO_TEST_CYCLE && radio->tx_audio_samplerate < 32000) {
		snprintf(why, len, "the audio of the station has %.0f Hz, the cycle needs 32000", (double)radio->tx_audio_samplerate);
		return -EINVAL;
	}
	rc = radio_set_test_signal(radio, signal);
	if (rc < 0)
		snprintf(why, len, "no memory");
	return rc;
}

/*
 * transmission: CTCSS / DCS
 */

static const char *const tail_states[] = { "none", "sending", "done", NULL };

typedef struct tone_tx_status {
	int		sending, tail, pending, level_standard;
	unsigned long	tails;
} tone_tx_status_t;

static const control_field_t tone_tx_fields[] = {
	FIELD_ENUM(tone_tx_status_t, sending, subaud_modes, "what is sent now"),
	FIELD(tone_tx_status_t, pending, CONTROL_BOOL, NULL, "a new code waits for the end of the word"),
	FIELD_ENUM(tone_tx_status_t, tail, tail_states, "reverse burst or turn-off code"),
	FIELD(tone_tx_status_t, tails, CONTROL_ULONG, NULL, "tails sent"),
	FIELD(tone_tx_status_t, level_standard, CONTROL_BOOL, NULL, "the level is within the standard's range for the deviation"),
	{ .name = NULL }
};

static void tone_tx_get_cfg(void *obj, void *cfg)
{
	subaud_enc_get_cfg(&radio_of(obj)->tx_subaud, cfg);
}

static int tone_tx_apply(void *obj, const void *cfg, char *why, size_t len)
{
	const char *bad = NULL;
	int rc = subaud_enc_cfg_check(cfg, &bad);

	if (rc < 0) {
		snprintf(why, len, "%s is not valid", bad);
		return rc;
	}
	return subaud_enc_apply(&radio_of(obj)->tx_subaud, cfg);
}

static void tone_tx_get_status(void *obj, void *status)
{
	tone_tx_status_t *s = status;
	subaud_enc_status_t e;

	subaud_enc_get_status(&radio_of(obj)->tx_subaud, &e);
	s->sending = e.mode;
	s->pending = e.pending;
	s->tail = e.tail;
	s->tails = e.tails;
	s->level_standard = e.level_standard;
}

static int tone_tx_reset_counters(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result,
				  char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	subaud_enc_reset_counters(&radio_of(obj)->tx_subaud);
	return 0;
}

static const control_action_t tone_tx_actions[] = { RESET_COUNTERS(tone_tx_reset_counters), { .name = NULL } };

/*
 * transmission: keying
 */

static const char *const keying_states[] = { "idle", "on", "tail", "gap", "always", NULL };
static const char *const keying_sources[] = { "none", "live", "file", NULL };

typedef struct keying_status {
	int		state, carrier, source;
	double		since, left, next;
	char		file[TXCTL_NAME_MAX];
	int		queued;
	unsigned long	batches, files, trimmed, dropped;
} keying_status_t;

static const control_field_t keying_fields[] = {
	FIELD_ENUM(keying_status_t, state, keying_states, NULL),
	FIELD(keying_status_t, carrier, CONTROL_BOOL, NULL, "the transmitter is on"),
	{ .name = "since", .type = CONTROL_DOUBLE, .offset = offsetof(keying_status_t, since), .unit = "s", .ticks = 1, .help = "the carrier is on, or off, for so long" },
	FIELD_ENUM(keying_status_t, source, keying_sources, "of the audio"),
	FIELD(keying_status_t, file, CONTROL_STRING, NULL, "being played"),
	{ .name = "left", .type = CONTROL_DOUBLE, .offset = offsetof(keying_status_t, left), .unit = "s", .ticks = 1, .help = "of this batch" },
	FIELD(keying_status_t, queued, CONTROL_INT, NULL, "items waiting"),
	{ .name = "next", .type = CONTROL_DOUBLE, .offset = offsetof(keying_status_t, next), .unit = "s", .ticks = 1, .help = "until the next scheduled item" },
	FIELD(keying_status_t, batches, CONTROL_ULONG, NULL, "sent"),
	FIELD(keying_status_t, files, CONTROL_ULONG, NULL, "played"),
	FIELD(keying_status_t, trimmed, CONTROL_ULONG, NULL, "files cut at the end of a batch"),
	FIELD(keying_status_t, dropped, CONTROL_ULONG, NULL, "items not sent"),
	{ .name = NULL }
};

static void keying_get_cfg(void *obj, void *cfg)
{
	txctl_get_cfg(&radio_of(obj)->txctl, cfg);
}

static int keying_apply(void *obj, const void *cfg, char *why, size_t len)
{
	if (test_sent(radio_of(obj)) == RADIO_TEST_CYCLE && !((const txctl_cfg_t *)cfg)->always) {
		snprintf(why, len, "the test signal needs a transmitter that is always on: set another test.signal first");
		return -EINVAL;
	}
	return radio_tx_apply(radio_of(obj), cfg, why, len);
}

static void keying_get_status(void *obj, void *status)
{
	const radio_t *radio = radio_of(obj);
	double rate = radio->signal_samplerate;
	keying_status_t *s = status;
	txctl_status_t t;

	txctl_get_status(&radio->txctl, &t);
	s->state = t.state;
	s->carrier = t.keyed;
	s->source = t.src;
	s->since = (t.now - t.since) / rate;
	s->left = (t.left >= 0) ? t.left / rate : NAN;
	s->next = (t.next_at >= 0) ? (t.next_at - t.now) / rate : NAN;
	snprintf(s->file, sizeof(s->file), "%s", t.file);
	s->queued = t.queued;
	s->batches = t.batches;
	s->files = t.files;
	s->trimmed = t.trimmed;
	s->dropped = t.dropped;
}

typedef struct play_args {
	char	when[64];
	double	seconds;
	char	file[TXCTL_NAME_MAX];
} play_args_t;

#define ARG_FILE(file_help) \
	{ .name = "file", .type = SETTING_STRING, .offset = offsetof(play_args_t, file), .max = TXCTL_NAME_MAX, .range = SETTING_REFUSE, .help = file_help }

static const setting_t play_settings[] = {
	ARG_FILE("a WAV file"),
	{ .name = NULL }
};

static const setting_t schedule_settings[] = {
	{ .name = "when", .type = SETTING_STRING, .offset = offsetof(play_args_t, when), .max = sizeof(((play_args_t *)0)->when), .range = SETTING_REFUSE,
	  .help = "+<seconds>, HH:MM[:SS], YYYY-MM-DDTHH:MM[:SS] or @<unix seconds>" },
	{ .name = "seconds", .type = SETTING_DOUBLE, .offset = offsetof(play_args_t, seconds), .max = 86400.0, .range = SETTING_REFUSE,
	  .unit = " s", .help = "how long; 0: as long as the file" },
	ARG_FILE("a WAV file; empty: live audio"),
	{ .name = NULL }
};

static int keying_key(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	return radio_tx_key(radio_of(obj), 1, why, len);
}

static int keying_unkey(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	return radio_tx_key(radio_of(obj), 0, why, len);
}

static int keying_play(void *obj, const void *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	const play_args_t *a = args;

	return radio_tx_play(radio_of(obj), a->file, why, len);
}

static int keying_schedule(void *obj, const void *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	const play_args_t *a = args;

	return radio_tx_schedule(radio_of(obj), a->when, a->seconds, a->file[0] ? a->file : NULL, why, len);
}

static int keying_clear(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result,
			char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	int rc = txctl_clear(&radio_of(obj)->txctl);

	return (rc < 0) ? rc : 0;
}

static int keying_reset_counters(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result,
				 char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	txctl_reset_counters(&radio_of(obj)->txctl);
	return 0;
}

static const control_required_t play_required[] = { { "file", NULL }, { NULL, NULL } };
static const control_required_t schedule_required[] = { { "when", NULL }, { NULL, NULL } };

static const control_action_t keying_actions[] = {
	{ .name = "key", .help = "send live audio for one batch from now", .run = keying_key },
	{ .name = "unkey", .help = "end the batch now, also always=on", .run = keying_unkey },
	{ .name = "play", .help = "send a file once", .args = play_settings, .args_size = sizeof(play_args_t), .required = play_required, .run = keying_play },
	{ .name = "schedule", .help = "send live audio or a file at a time", .args = schedule_settings, .args_size = sizeof(play_args_t), .required = schedule_required, .run = keying_schedule },
	{ .name = "clear", .help = "forget what waits; what is being sent goes on", .run = keying_clear },
	RESET_COUNTERS(keying_reset_counters),
	{ .name = NULL }
};

/*
 * transmission: RDS
 */

#define RDS_RUN_MAX	128	/* characters of a running name: at most 32 pages of whole words */

static const char *const rds_run_modes[] = { "scroll", "word", "page", NULL };	/* as rds_dynamic_ps_mode_t */

typedef struct rds_tx_cfg {
	char	pi[8], ps[33], ptyn[33], text[257], ecc[8];
	char	run_text[256], item[16], af[800], ert[RDS_ERT_LENGTH * 3 + 1];
	int	run_mode, run_repeat;
	int	pty, tp, ta, music, language;
	int	stereo, artificial_head, compressed, dynamic_pty;
	int	clock;
	double	clock_offset;
} rds_tx_cfg_t;

typedef struct rds_tx_status {
	char	ps_now[33], tags[TAGS_TEXT], ert_tags[TAGS_TEXT];
	int	dynamic_ps, text_flag, item_running, item_toggle, ert_item_running, ert_item_toggle;
	char	networks[NETWORKS_TEXT];
	double	networks_round;
} rds_tx_status_t;

#define RDS_TEXT(member, setting_help) \
	{ .name = #member, .type = SETTING_STRING, .offset = offsetof(rds_tx_cfg_t, member), .max = sizeof(((rds_tx_cfg_t *)0)->member), \
	  .apply = SETTING_LIVE, .help = setting_help }
#define RDS_INT(member, maximum, setting_help) \
	{ .name = #member, .type = SETTING_INT, .offset = offsetof(rds_tx_cfg_t, member), .max = maximum, .range = SETTING_REFUSE, \
	  .apply = SETTING_LIVE, .help = setting_help }
#define RDS_BOOL(member, setting_help) \
	{ .name = #member, .type = SETTING_BOOL, .offset = offsetof(rds_tx_cfg_t, member), .apply = SETTING_LIVE, .help = setting_help }

static const setting_t rds_tx_settings[] = {
	RDS_TEXT(pi, "programme identification, 4 hexadecimal digits"),
	RDS_TEXT(ps, "programme service name, 8 characters"),
	RDS_TEXT(run_text, "a longer text that runs through the service name (not in the standard, radio text is meant for that); empty: ps is sent"),
	{ .name = "run_mode", .type = SETTING_ENUM, .offset = offsetof(rds_tx_cfg_t, run_mode), .choices = rds_run_modes, .range = SETTING_REFUSE,
	  .apply = SETTING_LIVE, .help = "by one character, by whole words, or pages of 8 characters separated by | or line feeds" },
	{ .name = "run_repeat", .type = SETTING_INT, .offset = offsetof(rds_tx_cfg_t, run_repeat), .min = 1, .max = 50, .range = SETTING_REFUSE,
	  .apply = SETTING_LIVE, .help = "how often each step is sent; below 3 receivers may miss some" },
	RDS_TEXT(text, "radio text, 64 characters; empty: none; waits while there is an enhanced one (ert)"),
	RDS_TEXT(ert, "enhanced radio text, any characters of UTF-8, 128 bytes, sent instead of text; empty: receivers clear it, text is sent again"),
	RDS_TEXT(af, "alternative frequencies, MHz (LF, MF: kHz): 98.5,101.2,LF225; or lists for one tuned frequency each: "
		     "T98.5,101.2,R103.4;T101.2,98.5 (R: regional programme); empty: none"),
	RDS_TEXT(item, "programme item number, the planned start: day hour:minute (24 18:30); empty: none"),
	RDS_INT(pty, 31, "programme type"),
	RDS_TEXT(ptyn, "name of the programme type, 8 characters; empty: none"),
	RDS_BOOL(tp, "a programme with traffic announcements"),
	RDS_BOOL(ta, "a traffic announcement now"),
	RDS_BOOL(music, "music, false: speech"),
	RDS_TEXT(ecc, "extended country code, 2 hexadecimal digits; empty: none"),
	RDS_INT(language, 127, "language code, 0: none"),
	RDS_BOOL(stereo, "decoder information: stereo"),
	RDS_BOOL(artificial_head, "decoder information: recorded with an artificial head"),
	RDS_BOOL(compressed, "decoder information: compressed"),
	RDS_BOOL(dynamic_pty, "decoder information: the programme type changes"),
	RDS_BOOL(clock, "send date and time each minute"),
	{ .name = "clock_offset", .type = SETTING_DOUBLE, .offset = offsetof(rds_tx_cfg_t, clock_offset), .min = -12.0, .max = 12.0,
	  .range = SETTING_REFUSE, .apply = SETTING_LIVE, .unit = " h", .help = "of the local time from UTC, in steps of half an hour" },
	{ .name = NULL }
};

static const control_field_t rds_tx_fields[] = {
	FIELD(rds_tx_status_t, ps_now, CONTROL_STRING, NULL, "the service name that is sent now"),
	FIELD(rds_tx_status_t, dynamic_ps, CONTROL_BOOL, NULL, "a longer text runs through the service name; setting ps ends it"),
	FIELD(rds_tx_status_t, text_flag, CONTROL_INT, NULL, "text A/B flag, it changes with each new text"),
	FIELD(rds_tx_status_t, tags, CONTROL_LIST, NULL, "RadioText Plus: the parts of the text that are marked, each with type and text"),
	FIELD(rds_tx_status_t, item_running, CONTROL_BOOL, NULL, "RadioText Plus: a title is played now"),
	FIELD(rds_tx_status_t, item_toggle, CONTROL_INT, NULL, "RadioText Plus: changes with each new title"),
	FIELD(rds_tx_status_t, ert_tags, CONTROL_LIST, NULL, "RadioText Plus: the parts of the enhanced text that are marked, each with type and text"),
	FIELD(rds_tx_status_t, ert_item_running, CONTROL_BOOL, NULL, "the same of the enhanced text"),
	FIELD(rds_tx_status_t, ert_item_toggle, CONTROL_INT, NULL, "the same of the enhanced text"),
	FIELD(rds_tx_status_t, networks, CONTROL_LIST, NULL, "other networks told of (EON): pi, name, pty, tp, ta, af"),
	FIELD(rds_tx_status_t, networks_round, CONTROL_DOUBLE, "s", "until all is told of all of them once"),
	{ .name = NULL }
};

/* The frequencies in the form that the setting af takes */
static void rds_get_af(const rds_encoder_t *enc, char *out, size_t size)
{
	size_t n = 0;
	int i, j;

	out[0] = '\0';
	for (i = 0; rds_enc_af_get_method(enc) == 2 && i < enc->af_method_b.list_count && n < size; i++) {
		const rds_af_method_b_list_t *l = &enc->af_method_b.lists[i];

		n += snprintf(out + n, size - n, "%sT%.1f", i ? ";" : "", l->tuning_freq / 10.0);
		for (j = 0; j < l->af_count && n < size; j++)
			n += snprintf(out + n, size - n, ",%s%.1f", l->af_is_regional[j] ? "R" : "", l->af_freq[j] / 10.0);
	}
	if (rds_enc_af_get_method(enc) == 1) {
		const rds_af_method_a_t *l = &enc->af_method_a;

		for (i = 0; i < l->vhf_count && n < size; i++)
			n += snprintf(out + n, size - n, "%s%.1f", i ? "," : "", l->vhf_freq[i] / 10.0);
		for (j = 0; j < l->lf_mf_count && n < size; j++)
			n += snprintf(out + n, size - n, "%s%s%d", (i || j) ? "," : "", (l->lf_mf_type[j] == RDS_AF_FREQ_LF) ? "LF" : "MF", l->lf_mf_freq[j]);
	}
}

/* Take the frequencies, or with enc NULL only look whether they can be sent */
static int rds_set_af(rds_encoder_t *enc, const char *text, char *why, size_t len)
{
	char copy[sizeof(((rds_tx_cfg_t *)0)->af)], *list, *next;
	rds_af_method_a_t a;
	rds_af_method_b_list_t b;
	int i, n = 0;

	snprintf(why, len, "af: a list like 98.5,101.2,LF225 (at most 25) or T98.5,101.2,R103.4;T101.2,98.5 (at most 8 lists of 12), 87.6 .. 107.9 MHz");
	if (enc)
		rds_enc_af_clear(enc);
	if (!text[0])
		return 0;
	if (strspn(text, "0123456789., ;TtRrLlMmFf") != strlen(text))
		return -EINVAL;
	if (!strpbrk(text, "Tt;")) {
		if (strlen(text) > 250 || rds_af_method_a_parse(text, &a) < 0 || !a.slot_count)
			return -EINVAL;
		for (i = 0; i < a.lf_mf_count; i++) {
			int khz = a.lf_mf_freq[i];

			/* the grids of the frequency codes; MF of ITU region 2 has its own */
			if ((a.lf_mf_type[i] == RDS_AF_FREQ_LF) ? (khz - 153) % 9 : a.mf_region2 ? (khz < 540 || khz % 10) : (khz > 1602 || (khz - 531) % 9)) {
				snprintf(why, len, "af: %d kHz is not on the grid of LF and MF: 9 kHz from 153 and 531, or 10 kHz from 540", khz);
				return -EINVAL;
			}
		}
		return enc ? rds_enc_af_set_method_a(enc, text) : 0;
	}
	snprintf(copy, sizeof(copy), "%s", text);
	for (list = strtok_r(copy, ";", &next); list; list = strtok_r(NULL, ";", &next)) {
		if (++n > RDS_AF_METHOD_B_MAX_LISTS || strlen(list) > 250 || rds_af_method_b_parse(list, &b) < 0 || !b.af_count)
			return -EINVAL;
		if (enc)
			rds_enc_af_method_b_add(enc, list);
	}
	return n ? 0 : -EINVAL;
}

/* The enhanced radio text in UTF-8 without its end mark */
static void rds_get_ert(const rds_encoder_t *enc, char *out, size_t size)
{
	uint8_t text[RDS_ERT_LENGTH + 1];
	size_t len = 0;

	rds_enc_get_ert(enc, text, &len, RDS_ERT_LENGTH);
	if (enc->ert.encoding == RDS_ERT_ENCODING_UCS2 && enc->ert.length)
		len = rds_ucs2_to_utf8(text, len & ~(size_t)1, out, size);
	else
		memcpy(out, text, len);
	out[len] = '\0';
	out[strcspn(out, "\r")] = '\0';
}

static int rds_check_ert(const char *text, char *why, size_t len)
{
	size_t n = strlen(text), i, l;

	if (n > RDS_ERT_LENGTH) {
		snprintf(why, len, "ert: more than %d bytes", RDS_ERT_LENGTH);
		return -EINVAL;
	}
	for (i = 0; i < n; i += l) {
		l = rds_utf8_charlen(text, n, i);
		if (!l || (unsigned char)text[i] < ' ') {
			snprintf(why, len, "ert: not UTF-8, or a control character");
			return -EINVAL;
		}
	}
	return 0;
}

static void rds_get_item(const rds_encoder_t *enc, char *out, size_t size)
{
	uint8_t day, hour, minute;

	rds_enc_get_pin(enc, &day, &hour, &minute);
	out[0] = '\0';
	if (day)
		snprintf(out, size, "%02d %02d:%02d", day, hour, minute);
}

static int rds_check_item(const char *text, int *day, int *hour, int *minute)
{
	int end = 0;

	return (sscanf(text, "%2d %2d:%2d%n", day, hour, minute, &end) == 3 && !text[end]
	     && *day >= 1 && *day <= 31 && *hour >= 0 && *hour <= 23 && *minute >= 0 && *minute <= 59) ? 0 : -EINVAL;
}

static void rds_tx_get_cfg(void *obj, void *cfg)
{
	const rds_encoder_t *enc = &radio_of(obj)->rds_enc;
	rds_tx_cfg_t *c = cfg;
	char text[65];

	snprintf(c->pi, sizeof(c->pi), "%04X", rds_enc_get_pi(enc));
	rds_enc_get_static_ps(enc, text, sizeof(text));
	rds_get_name(text, c->ps, sizeof(c->ps));
	rds_enc_get_dynamic_ps_text(enc, c->run_text, sizeof(c->run_text));
	c->run_mode = enc->ps_dyn_mode;
	c->run_repeat = enc->ps_dyn_repeat ? enc->ps_dyn_repeat : RDS_DPS_REPEAT_NORMAL;
	rds_get_af(enc, c->af, sizeof(c->af));
	rds_get_item(enc, c->item, sizeof(c->item));
	rds_get_ert(enc, c->ert, sizeof(c->ert));
	rds_enc_get_ptyn(enc, text, sizeof(text));
	rds_get_name(text, c->ptyn, sizeof(c->ptyn));
	rds_enc_get_rt(enc, text, sizeof(text));
	rds_text_to_display((const uint8_t *)text, strcspn(text, "\r"), c->text, sizeof(c->text));
	c->pty = rds_enc_get_pty(enc);
	c->tp = rds_enc_get_tp(enc);
	c->ta = rds_enc_get_ta(enc);
	c->music = rds_enc_get_ms(enc);
	c->ecc[0] = '\0';
	if (rds_enc_get_ecc(enc))
		snprintf(c->ecc, sizeof(c->ecc), "%02X", rds_enc_get_ecc(enc));
	c->language = rds_enc_get_language(enc);
	rds_enc_get_di(enc, &c->stereo, &c->artificial_head, &c->compressed, &c->dynamic_pty);
	c->clock = rds_enc_get_ct_enabled(enc);
	c->clock_offset = rds_enc_get_ct_local_offset(enc) / 2.0;
}

/* A text that the character set has and that fits */
static int rds_check_text(const char *name, const char *text, int max, char *why, size_t len)
{
	uint8_t code[258];

	if (rds_validate_text(text, name) > 0) {
		snprintf(why, len, "%s: characters that the RDS character set does not have", name);
		return -EINVAL;
	}
	if (rds_encode_text(text, code, sizeof(code), NULL) > max) {
		snprintf(why, len, "%s: more than %d characters", name, max);
		return -EINVAL;
	}
	return 0;
}

/* Pages are separated by line feeds, if there are any, so that | can be in them */
static const char *rds_page_separator(const char *text)
{
	return strchr(text, '\n') ? "\n" : "|";
}

/* A text that is too long for the name itself, and pages that fit */
static int rds_check_run(const char *text, int mode, char *why, size_t len)
{
	char copy[256], *page, *next;
	uint8_t code[258];
	int n, from = 0, pages = 0, rc;

	rc = rds_check_text("run_text", text, RDS_RUN_MAX, why, len);
	if (rc < 0)
		return rc;
	if (mode == RDS_DPS_PAGE) {
		snprintf(copy, sizeof(copy), "%s", text);
		for (page = strtok_r(copy, rds_page_separator(text), &next); page; page = strtok_r(NULL, rds_page_separator(text), &next)) {
			pages++;
			while (*page == ' ')
				page++;
			n = rds_encode_text(page, code, sizeof(code), NULL);
			while (n > 0 && code[n - 1] == ' ')
				n--;
			if (n > 8) {
				snprintf(why, len, "run_text: a page has more than 8 characters");
				return -EINVAL;
			}
		}
		if (pages < 2 || pages > 32) {
			snprintf(why, len, "run_text: 2 to 32 pages, separated by | or line feeds");
			return -EINVAL;
		}
		return 0;
	}
	n = rds_encode_text(text, code, sizeof(code), NULL);
	while (n > 0 && code[n - 1] == ' ')
		n--;
	while (from < n && code[from] == ' ')
		from++;
	if (n - from <= 8) {
		snprintf(why, len, "run_text: it fits into ps");
		return -EINVAL;
	}
	return 0;
}

/* Exactly so many hexadecimal digits, -1 if not */
static int rds_hex(const char *text, size_t digits)
{
	if (strlen(text) != digits || strspn(text, "0123456789abcdefABCDEF") != digits)
		return -1;
	return strtol(text, NULL, 16);
}

/* An open data application needs its own group type, announced in group 3A */
static int rds_add_application(rds_encoder_t *enc, uint16_t aid, uint16_t message, char *why, size_t len)
{
	static const uint8_t groups[] = { RDS_GROUP_11A, RDS_GROUP_12A, RDS_GROUP_13A };
	/* pagers of enhanced paging (it has an operator code) read 13A as the notice of their calls */
	int paging = rds_enc_paging_get_13a_notify(enc) || (rds_enc_paging_get_enabled(enc) && rds_enc_paging_get_opc(enc));
	size_t g, count = paging ? 2 : 3;
	int i;

	for (i = 0; i < enc->oda_count; i++) {
		if (enc->oda[i].aid == aid && enc->oda[i].enabled)
			return (enc->oda[i].message == message) ? 0 : rds_enc_oda_add(enc, enc->oda[i].carrier_group, aid, message);
	}
	for (g = 0; g < count; g++) {
		for (i = 0; i < enc->oda_count && enc->oda[i].carrier_group != groups[g]; i++)
			;
		if (i == enc->oda_count && rds_enc_oda_add(enc, groups[g], aid, message) == 0)
			return 0;
	}
	snprintf(why, len, "no group type is free for it (11A, 12A, 13A)");
	return -EBUSY;
}

/* The group types for an enhanced radio text (and its marks), if it leaves the other networks
 * enough time; else nothing changes */
static int rds_prepare_ert(rds_encoder_t *enc, int marks, uint16_t message, char *why, size_t len)
{
	int count = enc->oda_count, length = enc->ert.length, rc = 0;
	double cycle;
	rds_oda_config_t before[sizeof(enc->oda) / sizeof(enc->oda[0])];

	memcpy(before, enc->oda, sizeof(before));
	if (marks)
		rc = rds_add_application(enc, RDS_ODA_AID_ERT_PLUS, message, why, len);
	if (rc == 0)
		rc = rds_add_application(enc, RDS_ODA_AID_ERT, RDS_ERT_3A_MSG_UTF8_LTR_E3, why, len);
	if (rc == 0) {
		/* as if there were a text */
		enc->ert.length = RDS_ERT_LENGTH;
		rds_enc_scheduler_update(enc);
		cycle = rds_enc_eon_cycle(enc);
		enc->ert.length = length;
		if (cycle > RDS_EON_CYCLE_MAX) {
			snprintf(why, len, "too much beside the other networks: a round of them would take %.0f s, at most %.0f s", cycle, RDS_EON_CYCLE_MAX);
			rc = -ENOSPC;
		}
	}
	if (rc < 0) {
		memcpy(enc->oda, before, sizeof(before));
		enc->oda_count = count;
	}
	rds_enc_scheduler_update(enc);
	return rc;
}

static int rds_tx_apply(void *obj, const void *cfg, char *why, size_t len)
{
	rds_encoder_t *enc = &radio_of(obj)->rds_enc;
	const rds_tx_cfg_t *c = cfg;
	int pi = rds_hex(c->pi, 4), ecc = c->ecc[0] ? rds_hex(c->ecc, 2) : 0, rc;
	rds_tx_cfg_t old;
	int day, hour, minute, run;
	char unused[8];

	rds_tx_get_cfg(obj, &old);
	run = strcmp(c->run_text, old.run_text) || c->run_mode != old.run_mode || c->run_repeat != old.run_repeat;
	if (pi < 0) {
		snprintf(why, len, "pi: 4 hexadecimal digits");
		return -EINVAL;
	}
	if (ecc < 0) {
		snprintf(why, len, "ecc: 2 hexadecimal digits");
		return -EINVAL;
	}
	if (c->clock_offset * 2.0 != rint(c->clock_offset * 2.0)) {
		snprintf(why, len, "clock_offset: only full and half hours");
		return -EINVAL;
	}
	rc = strcmp(c->ps, old.ps) ? rds_check_text("ps", c->ps, 8, why, len) : 0;
	if (rc == 0 && strcmp(c->ptyn, old.ptyn))
		rc = rds_check_text("ptyn", c->ptyn, 8, why, len);
	if (rc == 0 && strcmp(c->text, old.text))
		rc = rds_check_text("text", c->text, 64, why, len);
	if (rc == 0 && run && c->run_text[0])
		rc = rds_check_run(c->run_text, c->run_mode, why, len);
	if (rc == 0 && c->item[0] && strcmp(c->item, old.item) && rds_check_item(c->item, &day, &hour, &minute) < 0) {
		snprintf(why, len, "item: day hour:minute, like 24 18:30");
		rc = -EINVAL;
	}
	if (rc == 0 && strcmp(c->af, old.af)) {
		rc = rds_set_af(NULL, c->af, why, len);
		if (rc == 0)
			why[0] = '\0';
	}
	if (rc == 0 && strcmp(c->ert, old.ert))
		rc = rds_check_ert(c->ert, why, len);
	if (rc == 0 && strcmp(c->ert, old.ert))
		rc = c->ert[0] ? rds_prepare_ert(enc, 0, 0, why, len) : 0;
	if (rc < 0)
		return rc;

	/* a text that did not change is not sent anew */
	if (strcmp(c->ert, old.ert)) {
		/* the marks belong to the text before */
		enc->ert_plus.tag_count = 0;
		rds_enc_set_ert(enc, (const uint8_t *)c->ert, strlen(c->ert));
		rds_enc_scheduler_update(enc);
	}
	if (strcmp(c->ps, old.ps)) {
		rds_enc_clear_dynamic_ps(enc);
		rds_enc_set_ps(enc, c->ps);
	}
	if (run) {
		rds_enc_end_dynamic_ps(enc);
		enc->ps_dyn_mode = c->run_mode;
		enc->ps_dyn_repeat = c->run_repeat;
		if (c->run_text[0])
			rds_enc_set_dynamic_ps(enc, c->run_text, c->run_mode, c->run_repeat, rds_page_separator(c->run_text)[0]);
	}
	if (strcmp(c->af, old.af))
		rds_set_af(enc, c->af, unused, sizeof(unused));
	if (strcmp(c->item, old.item)) {
		if (c->item[0])
			rds_enc_set_pin(enc, day, hour, minute);
		else
			rds_enc_clear_pin(enc);
	}
	if (strcmp(c->ptyn, old.ptyn)) {
		if (c->ptyn[0])
			rds_enc_set_ptyn(enc, c->ptyn);
		else
			rds_enc_clear_ptyn(enc);
	}
	if (strcmp(c->text, old.text)) {
		/* the marks belong to the text before */
		rds_enc_rtplus_set_tags(enc, 0, 0, 0, 0, 0, 0);
		if (c->text[0])
			rds_enc_set_rt(enc, c->text);
		else
			rds_enc_clear_rt(enc);
	}
	rds_enc_set_pi(enc, pi);
	rds_enc_set_pty(enc, c->pty);
	rds_enc_set_tp(enc, c->tp);
	rds_enc_set_ta(enc, c->ta);
	rds_enc_set_ms(enc, c->music);
	rds_enc_set_ecc(enc, ecc);
	rds_enc_set_language(enc, c->language);
	rds_enc_set_di(enc, c->stereo, c->artificial_head, c->compressed, c->dynamic_pty);
	rds_enc_set_ct_enabled(enc, c->clock);
	rds_enc_set_ct_local_offset(enc, c->clock_offset * 2.0);
	return 0;
}

static void rds_tx_get_status(void *obj, void *status)
{
	const rds_encoder_t *enc = &radio_of(obj)->rds_enc;
	rds_tx_status_t *s = status;

	rds_get_name(enc->ps, s->ps_now, sizeof(s->ps_now));
	s->dynamic_ps = rds_enc_get_dynamic_ps_active(enc);
	rds_get_networks(enc->eon_tx, enc->eon_tx_count, 0, RDS_IS_ITU_REGION2(enc->ecc), s->networks, sizeof(s->networks));
	s->networks_round = rds_enc_eon_get_count(enc) ? rds_enc_eon_cycle(enc) : NAN;
	s->text_flag = rds_enc_get_rt_ab(enc);
	s->item_running = enc->rtplus.item_running;
	s->item_toggle = enc->rtplus.toggle;
	s->ert_item_running = enc->ert_plus.item_running;
	s->ert_item_toggle = enc->ert_plus.toggle;
	rds_get_tags(enc->ert_plus.tags, enc->ert_plus.tag_count, enc->ert.ert, NULL, enc->ert.length, 1, s->ert_tags, sizeof(s->ert_tags));
	rds_get_tags(enc->rtplus.tags, enc->rtplus.tag_count, (const uint8_t *)enc->rt, NULL, 64, 0, s->tags, sizeof(s->tags));
}

typedef struct rds_marked_args {
	char	text[257], part1[257], part2[257];
	int	type1, type2, running, new_item, enhanced;
} rds_marked_args_t;

#define MARKED(member) .name = #member, .offset = offsetof(rds_marked_args_t, member)

static const setting_t rds_marked_args[] = {
	{ MARKED(text), .type = SETTING_STRING, .max = 257, .help = "radio text, 64 characters" },
	{ MARKED(part1), .type = SETTING_STRING, .max = 257, .help = "a part of the text that is marked; empty: none" },
	{ MARKED(type1), .type = SETTING_INT, .def = RDS_RTPLUS_CT_ITEM_TITLE, .min = 1, .max = 63, .range = SETTING_REFUSE,
	  .help = "what part1 is, code of IEC 62106-6 table A.2: 1 title, 4 artist, 12 news, 33 programme now ..." },
	{ MARKED(part2), .type = SETTING_STRING, .max = 257, .help = "another part; one of both has at most 32 characters" },
	{ MARKED(type2), .type = SETTING_INT, .def = RDS_RTPLUS_CT_ITEM_ARTIST, .min = 1, .max = 63, .range = SETTING_REFUSE, .help = "what part2 is" },
	{ MARKED(running), .type = SETTING_BOOL, .def = 1, .help = "a title is played now" },
	{ MARKED(new_item), .type = SETTING_BOOL, .def = 1, .help = "it is another title than before" },
	{ MARKED(enhanced), .type = SETTING_BOOL, .help = "in the enhanced radio text (ert), any characters of UTF-8, 64 of them" },
	{ .name = NULL }
};

/* Where the part is in the text, outside of the tag before (NULL: none); -1: nowhere */
static int rds_find_part(const uint8_t *text, int text_len, const uint8_t *part, int len, const rds_rtplus_tag_t *before)
{
	int at;

	for (at = 0; at + len <= text_len; at++) {
		if (before && at < before->start + before->length && before->start < at + len)
			continue;
		if (!memcmp(text + at, part, len))
			return at;
	}
	return -1;
}

/* The characters in the first len bytes of UTF-8 */
static int rds_utf8_count(const uint8_t *text, int len)
{
	int i, n = 0;

	for (i = 0; i < len; i++)
		n += (text[i] & 0xc0) != 0x80;
	return n;
}

/* The characters as they are sent */
static int marked_encode(const rds_marked_args_t *a, const char *text, uint8_t *out, size_t size)
{
	if (a->enhanced)
		return snprintf((char *)out, size, "%s", text);
	return rds_encode_text(text, out, size, NULL);
}

/* Enhanced radio text and its marks, start and length in characters */
static int rds_send_marked_ert(rds_encoder_t *enc, const rds_marked_args_t *a, const rds_rtplus_tag_t *tags, uint16_t message, char *why, size_t len)
{
	int toggle = enc->ert_plus.toggle, rc;

	rc = rds_prepare_ert(enc, 1, message, why, len);
	if (rc < 0)
		return rc;
	rds_enc_set_ert(enc, (const uint8_t *)a->text, strlen(a->text));
	rds_enc_ertplus_set_tags(enc, tags[0].content_type, tags[0].start, tags[0].length, tags[1].content_type, tags[1].start, tags[1].length);
	rds_enc_ertplus_set_item_running(enc, a->running);
	rds_enc_ertplus_set_toggle(enc, toggle ^ a->new_item);
	rds_enc_scheduler_update(enc);
	return 0;
}

static int rds_tx_marked_text(void *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	rds_encoder_t *enc = &radio_of(obj)->rds_enc;
	const rds_marked_args_t *a = args;
	const char *const parts[2] = { a->part1, a->part2 };
	const int types[2] = { a->type1, a->type2 };
	int text_max = enc->use_2b ? 32 : 64, text_len, i, n = 0, rc;
	uint8_t text[258], part[258];
	rds_rtplus_tag_t tags[2] = { { 0 } };
	uint16_t message = 0;

	(void)result;
	/* the template that is announced already stays */
	for (i = 0; i < enc->oda_count; i++) {
		if (enc->oda[i].aid == (a->enhanced ? RDS_ODA_AID_ERT_PLUS : RDS_ODA_AID_RT_PLUS))
			message = enc->oda[i].message;
	}
	rc = a->enhanced ? rds_check_ert(a->text, why, len) : rds_check_text("text", a->text, text_max, why, len);
	if (rc < 0)
		return rc;
	text_len = marked_encode(a, a->text, text, sizeof(text));
	if (a->enhanced && rds_utf8_count(text, text_len) > 64) {
		snprintf(why, len, "text: with marks 64 characters");
		return -EINVAL;
	}
	for (i = 0; i < 2; i++) {
		int part_len = marked_encode(a, parts[i], part, sizeof(part)), at;

		if (!parts[i][0])
			continue;
		at = rds_find_part(text, text_len, part, part_len, n ? &tags[0] : NULL);
		if (!part_len || at < 0) {
			snprintf(why, len, "part%d: it is not in the text", i + 1);
			return -EINVAL;
		}
		tags[n++] = (rds_rtplus_tag_t){ .content_type = types[i], .start = at, .length = part_len };
	}
	for (i = 0; i < n && a->enhanced; i++) {
		int start = tags[i].start, end = start + tags[i].length;

		tags[i].start = rds_utf8_count(text, start);
		tags[i].length = rds_utf8_count(text, end) - tags[i].start;
	}
	/* only the first tag has room for a length above 32 */
	if (n == 2 && tags[1].length > RDS_RTPLUS_MAX_LEN_TAG2) {
		rds_rtplus_tag_t t = tags[0];

		tags[0] = tags[1];
		tags[1] = t;
	}
	if (a->enhanced)
		return rds_send_marked_ert(enc, a, tags, message, why, len);
	rc = rds_add_application(enc, RDS_ODA_AID_RT_PLUS, message, why, len);
	if (rc < 0)
		return rc;
	rds_enc_set_rt(enc, a->text);
	rds_enc_rtplus_set_tags(enc, tags[0].content_type, tags[0].start, tags[0].length, tags[1].content_type, tags[1].start, tags[1].length);
	rds_enc_rtplus_set_item_running(enc, a->running);
	if (a->new_item)
		rds_enc_rtplus_set_toggle(enc, !enc->rtplus.toggle);
	return 0;
}

typedef struct rds_network_args {
	char	pi[8], name[33], af[400];
	int	pty, tp, linked, link, ta;
} rds_network_args_t;

#define NETWORK(member) .name = #member, .offset = offsetof(rds_network_args_t, member)

static const setting_t rds_network_args[] = {
	{ NETWORK(pi), .type = SETTING_STRING, .max = 8, .help = "its programme identification, 4 hexadecimal digits" },
	{ NETWORK(name), .type = SETTING_STRING, .max = 33, .help = "its service name, 8 characters" },
	{ NETWORK(pty), .type = SETTING_INT, .max = 31, .range = SETTING_REFUSE, .help = "its programme type" },
	{ NETWORK(tp), .type = SETTING_BOOL, .help = "it has traffic announcements" },
	{ NETWORK(af), .type = SETTING_STRING, .max = 400, .help = "its frequencies: 98.5,101.2,LF225; or, for each frequency of this station, "
	  "the one of the other network at the same place (at most four): 99.5>100.0,99.5>MF1008" },
	{ NETWORK(linked), .type = SETTING_BOOL, .help = "it has the same programme now as the others of its linkage set" },
	{ NETWORK(link), .type = SETTING_INT, .max = 4095, .range = SETTING_REFUSE, .help = "number of its linkage set, 0: none" },
	{ .name = NULL }
};

static const setting_t rds_network_ta_args[] = {
	{ NETWORK(pi), .type = SETTING_STRING, .max = 8, .help = "the other network" },
	{ NETWORK(ta), .type = SETTING_BOOL, .def = 1, .help = "an announcement starts, false: it has ended" },
	{ .name = NULL }
};

static const setting_t rds_network_pi_args[] = {
	{ NETWORK(pi), .type = SETTING_STRING, .max = 8, .help = "the other network" },
	{ .name = NULL }
};

/* A frequency in AF codes. Returns the kind of a mapped one (RDS_MAPPED_*), -1: there is none */
static int rds_af_code(const char *text, int region2, uint8_t *code)
{
	int lf = !strncasecmp(text, "LF", 2), mf = !strncasecmp(text, "MF", 2);
	double value;
	int tenths, khz;
	char *end;

	value = strtod((lf || mf) ? text + 2 : text, &end);
	if (end == text || *end || !(value > 0.0 && value < 2000.0))
		return -1;
	if (lf || mf) {
		for (khz = lf ? 1 : 16; khz <= (lf ? 15 : 135); khz++) {
			if (rds_lf_mf_code_to_freq(khz, region2) == value) {
				*code = khz;
				return RDS_MAPPED_LF_MF;
			}
		}
		return -1;
	}
	tenths = lrint(value * 10.0);
	if (fabs(value * 10.0 - tenths) > 0.001 || tenths < 641 || tenths > 1079)
		return -1;
	if (tenths > RDS_AF_FM_BASE) {
		*code = tenths - RDS_AF_FM_BASE;
		return RDS_MAPPED_FM;
	}
	*code = tenths - 640;
	return RDS_MAPPED_OTHER_FM;
}

/* The frequencies of another network as groups 14A have them. Returns their length, <0: why */
static int rds_network_af_data(const rds_encoder_t *enc, const char *text, uint8_t *data, char *why, size_t len)
{
	int region2 = RDS_IS_ITU_REGION2(enc->ecc), n = 0, count = 0, lists = 0, pairs = 0, kind, i, same;
	char copy[sizeof(((rds_network_args_t *)0)->af)], *item, *other, *next;
	uint8_t codes[2 * RDS_EON_MAX_AF], tuned, code;

	snprintf(copy, sizeof(copy), "%s", text);
	for (item = strtok_r(copy, ", ", &next); item; item = strtok_r(NULL, ", ", &next)) {
		other = strchr(item, '>');
		if (other) {
			*other++ = '\0';
			kind = rds_af_code(other, region2, &code);
			if (rds_af_code(item, region2, &tuned) != RDS_MAPPED_FM || kind < 0)
				goto invalid;
			for (i = same = 0; i < n; i += 3)
				same += (data[i] <= RDS_14A_VARIANT_MAP_8 && data[i + 1] == tuned);
			if ((kind == RDS_MAPPED_FM && same >= 4) || ++pairs > RDS_EON_MAX_MAPPED_AF) {
				snprintf(why, len, "af: at most 4 frequencies for one of this station and %d in all", RDS_EON_MAX_MAPPED_AF);
				return -EINVAL;
			}
			data[n++] = (kind == RDS_MAPPED_FM) ? RDS_14A_VARIANT_MAP_5 + same : (kind == RDS_MAPPED_LF_MF) ? RDS_14A_VARIANT_MAP_9 : RDS_14A_VARIANT_MAP_10;
			data[n++] = tuned;
			data[n++] = code;
			continue;
		}
		kind = rds_af_code(item, region2, &code);
		if (kind != RDS_MAPPED_FM && kind != RDS_MAPPED_LF_MF)
			goto invalid;
		if (++lists > RDS_EON_MAX_AF) {
			snprintf(why, len, "af: more than %d frequencies", RDS_EON_MAX_AF);
			return -EINVAL;
		}
		if (kind == RDS_MAPPED_LF_MF)
			codes[count++] = RDS_AF_LF_MF_FOLLOWS;
		codes[count++] = code;
	}
	if (lists && pairs) {
		snprintf(why, len, "af: a list or pairs, not both");
		return -EINVAL;
	}
	for (i = 0; i < count; i += 2) {
		data[n++] = RDS_14A_VARIANT_AF;
		data[n++] = codes[i];
		data[n++] = (i + 1 < count) ? codes[i + 1] : RDS_AF_FILLER;
	}
	return n;

invalid:
	snprintf(why, len, "af: %s%s%s: 87.6 .. 107.9 MHz, after > also from 64.1, LF153 .. LF279 and MF by the grid of the region", item, other ? ">" : "", other ? other : "");
	return -EINVAL;
}

static int rds_tx_network(void *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	rds_encoder_t *enc = &radio_of(obj)->rds_enc;
	const rds_network_args_t *a = args;
	uint8_t data[3 * RDS_EON_MAX_GROUPS + 1];
	int pi = rds_hex(a->pi, 4), count = enc->eon_tx_count, enabled = enc->eon_enabled, rc, n;
	rds_eon_entry_t *before, *eon;

	(void)result;
	if (pi <= 0) {
		snprintf(why, len, "pi: 4 hexadecimal digits, not 0000");
		return -EINVAL;
	}
	rc = rds_check_text("name", a->name, 8, why, len);
	if (rc < 0)
		return rc;
	n = rds_network_af_data(enc, a->af, data, why, len);
	if (n < 0)
		return n;

	before = malloc(sizeof(enc->eon_tx));
	if (!before)
		return -ENOMEM;
	memcpy(before, enc->eon_tx, sizeof(enc->eon_tx));
	if (rds_enc_eon_add(enc, pi, a->name, a->pty, a->tp) < 0) {
		free(before);
		snprintf(why, len, "more than %d networks", RDS_EON_MAX_ENTRIES);
		return -ENOSPC;
	}
	eon = rds_enc_eon_ensure(enc, pi);
	eon->linkage_la = a->linked;
	eon->linkage_lsn = a->link;
	if (!a->tp)
		rds_enc_eon_set_ta(enc, pi, 0);
	rds_enc_eon_set_af_data(enc, pi, data, n);
	rc = 0;
	if (rds_enc_eon_cycle(enc) > RDS_EON_CYCLE_MAX) {
		snprintf(why, len, "too much for all networks: a round would take %.0f s, at most %.0f s", rds_enc_eon_cycle(enc), RDS_EON_CYCLE_MAX);
		memcpy(enc->eon_tx, before, sizeof(enc->eon_tx));
		enc->eon_tx_count = count;
		enc->eon_enabled = enabled;
		rds_enc_scheduler_update(enc);
		rc = -ENOSPC;
	}
	free(before);
	return rc;
}

static int rds_known_network(const rds_encoder_t *enc, const char *text, char *why, size_t len)
{
	const rds_eon_entry_t *eon;
	int pi = rds_hex(text, 4), i;

	for (i = 0; (eon = rds_enc_eon_get_by_index(enc, i)); i++) {
		if (eon->pi == pi)
			return i;
	}
	snprintf(why, len, "pi: no such network");
	return -ENOENT;
}

static int rds_tx_network_ta(void *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	rds_encoder_t *enc = &radio_of(obj)->rds_enc;
	const rds_network_args_t *a = args;
	int i = rds_known_network(enc, a->pi, why, len);

	(void)result;
	if (i < 0)
		return i;
	if (a->ta && !enc->eon_tx[i].tp) {
		snprintf(why, len, "ta: this network has no traffic announcements (tp)");
		return -EINVAL;
	}
	return rds_enc_eon_set_ta(enc, enc->eon_tx[i].pi, a->ta);
}

static int rds_tx_network_remove(void *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	rds_encoder_t *enc = &radio_of(obj)->rds_enc;
	int i = rds_known_network(enc, ((const rds_network_args_t *)args)->pi, why, len);

	(void)result;
	return (i < 0) ? i : rds_enc_eon_remove(enc, enc->eon_tx[i].pi);
}

static int rds_tx_page(void *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	return rds_page_run(&radio_of(obj)->rds_tx_app, args, result, why, len);
}

static const control_required_t rds_page_required[] = { { "to", "[0-9]+" }, { NULL, NULL } };
static const control_required_t rds_marked_required[] = { { "text", NULL }, { NULL, NULL } };
static const control_required_t rds_network_required[] = { { "pi", "[0-9A-Fa-f]{4}" }, { NULL, NULL } };

static const control_action_t rds_tx_actions[] = {
	{ .name = "page", .help = "send a paging call, needs --rds-paging",
	  .args = rds_page_args, .args_size = sizeof(rds_page_args_t), .required = rds_page_required, .result = page_result, .run = rds_tx_page },
	{ .name = "marked_text", .help = "send a radio text and tell receivers which parts are title, artist ... (RadioText Plus)",
	  .args = rds_marked_args, .args_size = sizeof(rds_marked_args_t), .required = rds_marked_required, .run = rds_tx_marked_text },
	{ .name = "network", .help = "tell receivers of another network (EON), or all of a known one anew",
	  .args = rds_network_args, .args_size = sizeof(rds_network_args_t), .required = rds_network_required, .run = rds_tx_network },
	{ .name = "network_ta", .help = "a traffic announcement of another network starts or ends: receivers may switch to it",
	  .args = rds_network_ta_args, .args_size = sizeof(rds_network_args_t), .required = rds_network_required, .run = rds_tx_network_ta },
	{ .name = "network_remove", .help = "tell no more of another network",
	  .args = rds_network_pi_args, .args_size = sizeof(rds_network_args_t), .required = rds_network_required, .run = rds_tx_network_remove },
	{ .name = NULL }
};

/*
 * the components of a station
 */

#define SETTINGS(table, type, get, set) \
	.settings = table, .cfg_size = sizeof(type), .get_cfg = get, .apply = set
#define STATUS(table, type, get) \
	.status = table, .status_size = sizeof(type), .get_status = get

static const control_component_t receiver_fm = { .help = "FM receiver",
	SETTINGS(receiver_settings, receiver_cfg_t, receiver_get_cfg, receiver_apply), STATUS(receiver_fm_fields, receiver_status_t, receiver_get_status),
	.options = receiver_options };
static const control_component_t receiver_am = { .help = "AM receiver", STATUS(receiver_fields, receiver_status_t, receiver_get_status) };
static const control_component_t tone_rx = { .help = "squelch by CTCSS tone or DCS code",
	SETTINGS(subaud_dec_settings, subaud_dec_cfg_t, tone_rx_get_cfg, tone_rx_apply), STATUS(tone_rx_fields, tone_rx_status_t, tone_rx_get_status),
	.actions = tone_rx_actions, .option_list = "rx-subaudible", .option_list_also = "ctcss dcs" };
static const control_component_t squelch_fm = { .help = "squelch by noise",
	SETTINGS(fmsql_settings, fmsql_cfg_t, squelch_fm_get_cfg, squelch_fm_apply), STATUS(squelch_fm_fields, squelch_status_t, squelch_fm_get_status),
	.actions = squelch_fm_actions, .option_list = "rx-squelch", .option_list_also = "squelch" };
static const control_component_t squelch_am = { .help = "squelch by carrier",
	SETTINGS(amsql_settings, amsql_cfg_t, squelch_am_get_cfg, squelch_am_apply), STATUS(squelch_am_fields, squelch_status_t, squelch_am_get_status),
	.actions = squelch_am_actions, .option_list = "rx-am-squelch", .option_list_also = "squelch" };
static const control_component_t record = { .help = "a recording of each received message",
	SETTINGS(msgrec_settings, msgrec_cfg_t, record_get_cfg, record_apply), STATUS(record_fields, msgrec_status_t, record_get_status),
	.actions = record_actions, .option_list = "rx-record" };
static const control_component_t rds_rx = { .help = "RDS received", STATUS(rds_fields, rds_status_t, rds_get_status), .events = rds_events };
static const control_component_t sca_rx = { .help = "subcarrier received",
	SETTINGS(sca_settings, sca_cfg_t, sca_get_cfg, sca_apply), STATUS(sca_rx_fields, sca_rx_status_t, sca_rx_status) };
static const control_component_t keying = { .help = "when the transmitter is on",
	SETTINGS(txctl_settings, txctl_cfg_t, keying_get_cfg, keying_apply), STATUS(keying_fields, keying_status_t, keying_get_status),
	.actions = keying_actions, .option_list = "tx-control", .option_list_also = "tx-always" };
static const control_component_t modulation = { .help = "what limits the modulation",
	STATUS(modulation_fields, modulation_status_t, modulation_get_status) };
static const control_component_t test_tx = { .help = "a test signal instead of the audio, while the transmitter is on",
	SETTINGS(test_settings, test_cfg_t, test_get_cfg, test_apply) };
static const control_component_t tone_tx = { .help = "CTCSS tone or DCS code sent",
	SETTINGS(subaud_enc_settings, subaud_enc_cfg_t, tone_tx_get_cfg, tone_tx_apply), STATUS(tone_tx_fields, tone_tx_status_t, tone_tx_get_status),
	.actions = tone_tx_actions, .option_list = "tx-subaudible", .option_list_also = "ctcss dcs" };

/* 0000: --pi knows it as not given */
static const char *choose_pi(const void *cfg, char *value, size_t len)
{
	const rds_tx_cfg_t *c = cfg;

	snprintf(value, len, "%s", c->pi);
	return strcmp(c->pi, "0000") ? "pi" : NULL;
}

static const char *choose_ecc(const void *cfg, char *value, size_t len)
{
	const rds_tx_cfg_t *c = cfg;

	snprintf(value, len, "%s", c->ecc);
	return c->ecc[0] ? "rds-ecc" : NULL;
}

static const control_option_t rds_tx_options[] = {
	{ .setting = "pi", .choose = choose_pi },
	{ .setting = "ecc", .choose = choose_ecc },
	{ .setting = NULL }
};

static const control_component_t rds_tx = { .help = "RDS sent",
	SETTINGS(rds_tx_settings, rds_tx_cfg_t, rds_tx_get_cfg, rds_tx_apply), STATUS(rds_tx_fields, rds_tx_status_t, rds_tx_get_status),
	.actions = rds_tx_actions, .options = rds_tx_options, .option_list = "rds-set" };
static const control_component_t sca_tx = { .help = "subcarrier sent",
	SETTINGS(sca_settings, sca_cfg_t, sca_get_cfg, sca_apply), STATUS(sca_tx_fields, sca_tx_status_t, sca_tx_status), .actions = sca_tx_actions };

/* --sca-set: the key of a setting of subcarrier n is "<n>.<name>=" */
#define SCA_OPTIONS_MAX	16
static char sca_keys[SCA_MAX][SCA_OPTIONS_MAX][32];
static control_option_t sca_options[SCA_MAX][SCA_OPTIONS_MAX + 1];

static const control_option_t *sca_options_of(int n)
{
	const setting_t *s;
	int i;

	for (s = sca_settings, i = 0; s->name && i < SCA_OPTIONS_MAX; s++, i++) {
		snprintf(sca_keys[n][i], sizeof(sca_keys[n][i]), "%d.%s=", n, setting_key(s));
		sca_options[n][i] = (control_option_t){ .setting = s->name, .option = "sca-set", .key = sca_keys[n][i] };
	}
	sca_options[n][i].setting = NULL;
	return sca_options[n];
}

static const control_component_t station = { .help = "the station",
	SETTINGS(station_settings, station_cfg_t, station_get_cfg, station_apply), .apply_class = station_apply_class, .options = station_options };

static const control_component_t station_fm_rx = { .help = "the station",
	SETTINGS(station_settings, station_cfg_t, station_get_cfg, station_apply), .apply_class = station_apply_class, .options = station_options,
	STATUS(station_rx_fields, station_status_t, station_get_status), .actions = station_rx_actions, .events = station_rx_events };

void radio_control_search_done(const radio_t *radio, int found, double freq, double cnr)
{
	search_done_t done = { .found = found, .freq = freq, .cnr = found ? cnr : NAN };
	int i;

	for (i = 0; i < items_n; i++) {
		if (items[i].radio == radio && items[i].c.events == station_rx_events)
			control_event(&items[i].c, "search_done", &done);
	}
}

int radio_control_set_rds(radio_t *radio, char *const *settings, int count, char *why, size_t len)
{
	item_t item = { .radio = radio };
	rds_tx_cfg_t cfg;
	char name[32];
	const setting_t *s;
	const char *value;
	int i, rc;

	memset(&cfg, 0, sizeof(cfg));
	rds_tx_get_cfg(&item, &cfg);
	for (i = 0; i < count; i++) {
		value = strchr(settings[i], '=');
		if (!value || value - settings[i] >= (int)sizeof(name)) {
			snprintf(why, len, "'%s': <name>=<value>", settings[i]);
			return -EINVAL;
		}
		snprintf(name, sizeof(name), "%.*s", (int)(value - settings[i]), settings[i]);
		s = setting_find(rds_tx_settings, name);
		if (!s) {
			snprintf(why, len, "no setting '%s'", name);
			return -EINVAL;
		}
		if (!strcmp(name, "pi") || !strcmp(name, "ecc")) {
			snprintf(why, len, "%s: there is --%s", name, name[0] == 'p' ? "pi" : "rds-ecc");
			return -EINVAL;
		}
		why[0] = '\0';
		rc = setting_parse(s, &cfg, value + 1, why, len);
		if (rc < 0) {
			if (!why[0])
				snprintf(why, len, "%s: not a value of it", name);
			return rc;
		}
	}
	return rds_tx_apply(&item, &cfg, why, len);
}

void radio_control_help_rds(void)
{
	const setting_t *s;

	for (s = rds_tx_settings; s->name; s++) {
		if (strcmp(s->name, "pi") && strcmp(s->name, "ecc"))
			printf("        %s: %s\n", s->name, s->help);
	}
}

static void station_tap(void *arg, const float *iq, int num)
{
	item_t *item = arg;

	control_stream_frames(&item->streams[0], iq, num);
}

/* The stream of the receiving station added last; a multiplex from a file has no I and Q */
static void add_station_stream(void)
{
	item_t *item = &items[items_n - 1];

	if (item->radio->opts.mpx_in)
		return;
	memset(item->streams, 0, sizeof(item->streams));
	item->streams[0] = (control_stream_t){ .name = "iq", .help = "the samples of the channel before they are demodulated, I and Q, 1 is full scale",
		.channels = 2, .rate = item->radio->signal_samplerate };
	item->c.streams = item->streams;
	item->radio->iq_tap_arg = item;
	item->radio->iq_tap = station_tap;
}

static void receiver_tap(void *arg, int audio, sample_t **samples, int num)
{
	item_t *item = arg;

	control_stream_samples(&item->streams[audio], samples, num);
}

/* The streams of the receiver added last; AM has no multiplex */
static void add_receiver_streams(void)
{
	item_t *item = &items[items_n - 1];
	radio_t *radio = item->radio;
	int fm = radio->modulation == MODULATION_FM;

	memset(item->streams, 0, sizeof(item->streams));
	item->streams[0] = (control_stream_t){ .name = "mpx", .help = "what the discriminator gives", .unit = "Hz",
		.channels = 1, .rate = radio->signal_samplerate, .scale = radio->fm_deviation };
	if (radio->rx_audio_channels > 0)
		item->streams[1] = (control_stream_t){ .name = "audio", .help = "the received audio, left and right with two channels, 1 is full scale",
			.channels = radio->rx_audio_channels, .rate = radio->rx_audio_samplerate };
	item->c.streams = fm ? &item->streams[0] : &item->streams[1];
	radio->rx_tap_arg = item;
	radio->rx_tap = receiver_tap;
}

static void modulation_tap(void *arg, sample_t *mpx, int num)
{
	item_t *item = arg;

	control_stream_samples(&item->streams[0], &mpx, num);
}

/* The stream of the modulation added last */
static void add_modulation_stream(void)
{
	item_t *item = &items[items_n - 1];
	radio_t *radio = item->radio;

	memset(item->streams, 0, sizeof(item->streams));
	item->streams[0] = (control_stream_t){ .name = "mpx", .help = "what the modulator gets while the transmitter is on", .unit = "Hz",
		.channels = 1, .rate = radio->signal_samplerate, .scale = radio->fm_deviation };
	item->c.streams = item->streams;
	radio->tx_tap_arg = item;
	radio->tx_tap = modulation_tap;
}

/* name NULL: the station itself */
static int add(int n, radio_t *radio, const signal_meter_t *meter, const char *direction, const char *name, int sca, const control_component_t *component)
{
	item_t *item = &items[items_n];
	int rc;

	if (items_n == RADIO_CONTROL_STATIONS * COMPONENTS_MAX)
		return -ENOMEM;
	item->c = *component;
	item->c.path = item->path;
	item->c.obj = item;
	item->radio = radio;
	item->meter = meter;
	item->sca = sca;
	item->station = n;
	if (sca >= 0)
		item->c.options = sca_options_of(sca);
	if (!name) {
		snprintf(item->path, sizeof(item->path), "sdr/%s/ch%d", direction, n);
		item->c.kind = "iq_channel";
	} else if (sca >= 0)
		snprintf(item->path, sizeof(item->path), "sdr/%s/ch%d/%s%d", direction, n, name, sca);
	else
		snprintf(item->path, sizeof(item->path), "sdr/%s/ch%d/%s", direction, n, name);
	rc = control_add(&item->c);
	if (rc == 0)
		items_n++;
	return rc;
}

int radio_control_add(int n, radio_t *radio, const signal_meter_t *meter, int rx, int tx)
{
	int fm = radio->modulation == MODULATION_FM, rc = 0, i;

	control_program("sdr", "radio");
	if (rx) {
		rc = add(n, radio, meter, "rx", NULL, -1, fm ? &station_fm_rx : &station);
		if (rc == 0)
			add_station_stream();
		if (rc == 0)
			rc = add(n, radio, meter, "rx", "receiver", -1, fm ? &receiver_fm : &receiver_am);
		if (rc == 0)
			add_receiver_streams();
		if (rc == 0 && radio->rx_sql_init)
			rc = add(n, radio, meter, "rx", "squelch", -1, &squelch_fm);
		if (rc == 0 && radio->rx_amsql_init)
			rc = add(n, radio, meter, "rx", "squelch", -1, &squelch_am);
		if (rc == 0 && fm)
			rc = add(n, radio, meter, "rx", "subaudible", -1, &tone_rx);
		if (rc == 0 && fm)
			rc = add(n, radio, meter, "rx", "record", -1, &record);
		if (rc == 0 && fm && (radio->rds || radio->rds2))
			rc = add(n, radio, meter, "rx", "rds", -1, &rds_rx);
		if (rc == 0 && fm && (radio->rds || radio->rds2)) {
			rds_rx_app_set_paging_callback(&radio->rds_app, rds_page_received, &items[items_n - 1]);
			rds_rx_app_set_tmc_callback(&radio->rds_app, rds_traffic_received, &items[items_n - 1]);
		}
		for (i = 0; i < radio->sca_n && rc == 0; i++) {
			if (radio->sca[i].rx_on)
				rc = add(n, radio, meter, "rx", "sca", i, &sca_rx);
		}
	}
	if (tx) {
		if (rc == 0)
			rc = add(n, radio, meter, "tx", NULL, -1, &station);
		if (rc == 0)
			rc = add(n, radio, meter, "tx", "keying", -1, &keying);
		if (rc == 0)
			rc = add(n, radio, meter, "tx", "modulation", -1, &modulation);
		if (rc == 0 && fm)
			add_modulation_stream();
		if (rc == 0)
			rc = add(n, radio, meter, "tx", "test", -1, &test_tx);
		if (rc == 0 && fm)
			rc = add(n, radio, meter, "tx", "subaudible", -1, &tone_tx);
		if (rc == 0 && fm && (radio->rds || radio->rds2))
			rc = add(n, radio, meter, "tx", "rds", -1, &rds_tx);
		if (rc == 0 && fm && (radio->rds || radio->rds2) && rds_enc_paging_get_enabled(&radio->rds_enc))
			rc = pages_queue_open(&radio->rds_tx_app.pages, items[items_n - 1].path, &rds_pages);
		for (i = 0; i < radio->sca_n && rc == 0; i++) {
			if (radio->sca[i].tx_on)
				rc = add(n, radio, meter, "tx", "sca", i, &sca_tx);
		}
	}
	/* A line of the config file is for all stations unless it names one. The frequency of one of several
	 * stations is that of its -f. */
	for (i = 0; i < items_n; i++) {
		items[i].c.option_scope = items[i].station + 1;
		items[i].c.option_scope_only = (n == 0);
		if (n > 0 && items[i].c.settings == station_settings)
			items[i].c.options = NULL;
	}
	return rc;
}

void radio_control_remove(void)
{
	while (items_n) {
		item_t *item = &items[--items_n];

		if (item->c.events == rds_events) {
			rds_rx_app_set_paging_callback(&item->radio->rds_app, NULL, NULL);
			rds_rx_app_set_tmc_callback(&item->radio->rds_app, NULL, NULL);
		}
		if (item->radio->iq_tap_arg == item)
			item->radio->iq_tap = NULL;
		if (item->radio->rx_tap_arg == item)
			item->radio->rx_tap = NULL;
		if (item->radio->tx_tap_arg == item)
			item->radio->tx_tap = NULL;
		control_remove(&item->c);
	}
}
