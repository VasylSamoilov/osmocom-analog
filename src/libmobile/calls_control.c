/* The calls of a network on the control socket (calls_control.h) */

#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <sys/time.h>
#include "../libsample/sample.h"
#include "../libcontrol/control.h"
#include "../libecho/suppressor.h"
#include "../libdisplay/display.h"
#include "call.h"
#include "calls_control.h"

#define CALLS_MAX	64	/* shown at the same time */

typedef struct item {
	control_component_t	c, echo;
	char			path[64], echo_path[72];
	int			callref;	/* 0: not used */
	control_stream_t	streams[3];	/* from the phone, to it */
} item_t;

static item_t items[CALLS_MAX];
static char network[32], calls_path[48], echo_path[56];
static int not_shown;	/* a call was set up while all items were in use */

extern echo_suppressor_config_t echo_suppressor_config;	/* of the options, for calls to come */

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(struct_name, member), .unit = field_unit, .help = field_help }

/*
 * <network>/calls/<callref>
 */

typedef struct call_status {
	call_info_t	info;
	char		channel_path[56];
} call_status_t;

/* The row of a radio channel, "": there is none */
static void find_channel(const char *channel, char *path, size_t size)
{
	int n = channel[0] ? display_status_find(channel) : -1;

	path[0] = '\0';
	if (n >= 0)
		snprintf(path, size, "%s/ch%d", network, n);
}

/* in the order of CALL_INFO_* */
static const char *const states[] = { "setup", "alerting", "active", "disconnect", NULL };
static const char *const directions[] = { "to_phone", "from_phone", NULL };

static const control_field_t call_fields[] = {
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(call_info_t, state), .choices = states,
	  .help = "disconnect: over, a tone or an announcement is still played" },
	{ .name = "direction", .type = CONTROL_ENUM, .offset = offsetof(call_info_t, from_phone), .choices = directions },
	FIELD(call_info_t, caller, CONTROL_STRING, NULL, "number, empty: not known"),
	FIELD(call_info_t, called, CONTROL_STRING, NULL, "number"),
	FIELD(call_info_t, channel, CONTROL_STRING, NULL, "radio channel the phone was heard on last, empty: not known; two calls of a phone have the same"),
	{ .name = "channel_path", .type = CONTROL_STRING, .offset = offsetof(call_status_t, channel_path), .help = "the component of this channel, empty: none" },
	FIELD(call_info_t, codec, CONTROL_STRING, NULL, "towards the network"),
	FIELD(call_info_t, held, CONTROL_BOOL, NULL, "the phone has put the other side on hold"),
	FIELD(call_info_t, started_at, CONTROL_TIME, NULL, "when it was set up"),
	FIELD(call_info_t, answered_at, CONTROL_TIME, NULL, "when it was answered, unknown: not yet"),
	{ .name = NULL }
};

static void call_get_status(void *obj, void *status)
{
	const item_t *item = obj;
	call_status_t *s = status;

	call_get_info(item->callref, &s->info);
	find_channel(s->info.channel, s->channel_path, sizeof(s->channel_path));
}

typedef struct release_args {
	int	cause;
} release_args_t;

static const setting_t release_settings[] = {
	{ .name = "cause", .type = SETTING_INT, .offset = offsetof(release_args_t, cause), .def = 16, .min = 1, .max = 127, .range = SETTING_REFUSE,
	  .help = "ITU-T Q.850, 16: normal clearing" },
	{ .name = NULL }
};

static int call_run_release(void *obj, const void *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	const item_t *item = obj;
	int rc;

	rc = call_release(item->callref, ((const release_args_t *)args)->cause);
	if (rc < 0)
		snprintf(why, len, "the call is over");
	return rc;
}

static const control_action_t call_actions[] = {
	{ .name = "release", .help = "end the call on both sides", .args = release_settings, .args_size = sizeof(release_args_t), .run = call_run_release },
	{ .name = NULL }
};

/*
 * <network>/calls/echo, <network>/calls/<callref>/echo
 */

typedef struct echo_cfg {
	int	on, auto_delay, hangover, delay;
	double	threshold, attenuation, double_talk;
} echo_cfg_t;

#define ECHO_SETTING(member, setting_type, default_value, lowest, highest, setting_unit, setting_help) \
	{ .name = #member, .type = setting_type, .offset = offsetof(echo_cfg_t, member), .def = default_value, .min = lowest, .max = highest, \
	  .range = SETTING_REFUSE, .apply = SETTING_LIVE, .unit = setting_unit, .help = setting_help }

static const setting_t echo_settings[] = {
	ECHO_SETTING(on, SETTING_BOOL, 1, 0, 0, NULL, "lower the phone's side while the other one talks"),
	ECHO_SETTING(threshold, SETTING_DOUBLE, -40, -90, 0, " dB", "level from which on the other side talks"),
	ECHO_SETTING(attenuation, SETTING_DOUBLE, 20, 0, 80, " dB", "of the phone's side"),
	ECHO_SETTING(hangover, SETTING_INT, 60, 0, 2000, " ms", "it goes on for so long after the other side"),
	ECHO_SETTING(double_talk, SETTING_DOUBLE, 20, 0, 80, " dB", "the phone's side is speech, no echo, from so far below the other side; 0: never"),
	ECHO_SETTING(auto_delay, SETTING_BOOL, 1, 0, 0, NULL, "measure the delay of the echo during the call"),
	ECHO_SETTING(delay, SETTING_INT, 160, 0, ECHO_DELAY_MAX_MS, " ms", "of the echo, without auto_delay"),
	{ .name = NULL }
};

static const char *choose_echo(const void *cfg, char __attribute__((unused)) *value, size_t __attribute__((unused)) len)
{
	return ((const echo_cfg_t *)cfg)->on ? "echo-suppressor" : "no-echo-suppressor";
}

/* the option gives the delay and with that ends auto_delay; there is none to start it again */
static const char *choose_echo_delay(const void *cfg, char *value, size_t len)
{
	const echo_cfg_t *c = cfg;

	if (c->auto_delay)
		return NULL;
	snprintf(value, len, "%d", c->delay);
	return "echo-delay";
}

static const control_option_t echo_options[] = {
	{ .setting = "on", .also = "echo-suppressor no-echo-suppressor", .choose = choose_echo },
	{ .setting = "auto_delay", .choose = choose_echo_delay },
	{ .setting = "delay", .choose = choose_echo_delay },
	{ .setting = "threshold", .option = "echo-threshold" },
	{ .setting = "attenuation", .option = "echo-attenuation" },
	{ .setting = "hangover", .option = "echo-hangover" },
	{ .setting = "double_talk", .option = "echo-double-talk" },
	{ .setting = NULL }
};

static void echo_from_config(echo_cfg_t *c, const echo_suppressor_config_t *config)
{
	c->on = config->enabled;
	c->threshold = config->threshold_db;
	c->attenuation = config->attenuation_db;
	c->hangover = config->hangover_ms;
	c->double_talk = config->doubletalk_threshold_db;
	c->auto_delay = !config->echo_delay_given;
	c->delay = config->echo_delay_ms;
}

static void echo_to_config(echo_suppressor_config_t *config, const echo_cfg_t *c)
{
	config->enabled = c->on;
	config->threshold_db = c->threshold;
	config->attenuation_db = c->attenuation;
	config->hangover_ms = c->hangover;
	config->doubletalk_threshold_db = c->double_talk;
	config->echo_delay_given = !c->auto_delay;
	config->echo_delay_ms = c->delay;
}

static void new_calls_echo_get_cfg(void __attribute__((unused)) *obj, void *cfg)
{
	echo_from_config(cfg, &echo_suppressor_config);
}

static int new_calls_echo_apply(void __attribute__((unused)) *obj, const void *cfg, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	echo_to_config(&echo_suppressor_config, cfg);
	return 0;
}

static const control_component_t new_calls_echo = {
	.path = echo_path, .help = "echo suppressor of the calls that are set up from now on",
	.settings = echo_settings, .cfg_size = sizeof(echo_cfg_t), .get_cfg = new_calls_echo_get_cfg, .apply = new_calls_echo_apply, .options = echo_options,
};

typedef struct echo_status {
	int	running, suppressing, near_end;
	double	other_level, phone_level, gain, measured_delay, match, suppressed;
} echo_status_t;

static const control_field_t echo_fields[] = {
	FIELD(echo_status_t, running, CONTROL_BOOL, NULL, "from the answer on"),
	FIELD(echo_status_t, other_level, CONTROL_DOUBLE, "dB", "what the phone gets"),
	FIELD(echo_status_t, phone_level, CONTROL_DOUBLE, "dB", "what comes from the phone, before the suppressor"),
	FIELD(echo_status_t, suppressing, CONTROL_BOOL, NULL, NULL),
	FIELD(echo_status_t, near_end, CONTROL_BOOL, NULL, "the phone's side talks and is let through"),
	FIELD(echo_status_t, gain, CONTROL_DOUBLE, "dB", "of the phone's side now"),
	FIELD(echo_status_t, measured_delay, CONTROL_DOUBLE, "ms", "of the echo, unknown: none was clear enough yet"),
	FIELD(echo_status_t, match, CONTROL_DOUBLE, NULL, "correlation of the echo at this delay, 0 .. 1"),
	FIELD(echo_status_t, suppressed, CONTROL_DOUBLE, "%", "share of the call"),
	{ .name = NULL }
};

static void echo_get_cfg(void *obj, void *cfg)
{
	const echo_suppressor_state_t *state;
	echo_suppressor_config_t config;

	if (call_get_echo(((const item_t *)obj)->callref, &config, &state) == 0)
		echo_from_config(cfg, &config);
}

static int echo_apply(void *obj, const void *cfg, char *why, size_t len)
{
	int callref = ((const item_t *)obj)->callref, rc;
	const echo_suppressor_state_t *state;
	echo_suppressor_config_t config;

	rc = call_get_echo(callref, &config, &state);
	if (rc == 0) {
		echo_to_config(&config, cfg);
		rc = call_set_echo(callref, &config);
	}
	if (rc < 0)
		snprintf(why, len, "%s", (rc == -ENOENT) ? "the call is over" : "no memory");
	return rc;
}

static void echo_get_status(void *obj, void *status)
{
	const echo_suppressor_state_t *state = NULL;
	echo_suppressor_config_t config;
	echo_status_t *s = status;

	s->other_level = s->phone_level = s->gain = s->measured_delay = s->match = s->suppressed = NAN;
	if (call_get_echo(((const item_t *)obj)->callref, &config, &state) < 0 || !state)
		return;
	s->running = 1;
	s->other_level = state->tx_energy_smooth;
	s->phone_level = state->rx_energy_smooth;
	s->near_end = state->near_hangover > 0;
	s->suppressing = !s->near_end && state->tx_hangover > 0;
	s->gain = 20.0 * log10(state->rx_gain);
	if (state->est_delay_ms >= 0) {
		s->measured_delay = state->est_delay_ms;
		s->match = state->est_corr;
	}
	if (state->rx_frames)
		s->suppressed = 100.0 * state->suppressed_frames / state->rx_frames;
}

/*
 * <network>/calls
 */

static const control_field_t calls_fields[] = {
	FIELD(call_counters_t, now, CONTROL_INT, NULL, "calls at present"),
	FIELD(call_counters_t, from_phones, CONTROL_ULONG, NULL, "made by phones since the start"),
	FIELD(call_counters_t, to_phones, CONTROL_ULONG, NULL, "to phones since the start"),
	FIELD(call_counters_t, answered, CONTROL_ULONG, NULL, "of both"),
	FIELD(call_counters_t, last_cause, CONTROL_INT, NULL, "why the last call ended, ITU-T Q.850; 0: none has"),
	{ .name = NULL }
};

static void calls_get_status(void __attribute__((unused)) *obj, void *status)
{
	call_get_counters(status);
}

typedef struct ended {
	int		callref, cause;
	call_info_t	info;
	char		channel_path[56];
} ended_t;

static const control_field_t ended_fields[] = {
	{ .name = "call", .type = CONTROL_INT, .offset = offsetof(ended_t, callref), .help = "its number in the list" },
	{ .name = "direction", .type = CONTROL_ENUM, .offset = offsetof(ended_t, info.from_phone), .choices = directions },
	{ .name = "caller", .type = CONTROL_STRING, .offset = offsetof(ended_t, info.caller) },
	{ .name = "called", .type = CONTROL_STRING, .offset = offsetof(ended_t, info.called) },
	{ .name = "channel", .type = CONTROL_STRING, .offset = offsetof(ended_t, info.channel) },
	{ .name = "channel_path", .type = CONTROL_STRING, .offset = offsetof(ended_t, channel_path), .help = "the component of this channel, empty: none" },
	{ .name = "started_at", .type = CONTROL_TIME, .offset = offsetof(ended_t, info.started_at), .help = "when it was set up" },
	{ .name = "answered_at", .type = CONTROL_TIME, .offset = offsetof(ended_t, info.answered_at), .help = "when it was answered, unknown: never" },
	{ .name = "duration", .type = CONTROL_DOUBLE, .offset = offsetof(ended_t, info.duration), .unit = "s", .help = "from the answer to the end, unknown: never answered" },
	{ .name = "cause", .type = CONTROL_INT, .offset = offsetof(ended_t, cause), .help = "ITU-T Q.850" },
	{ .name = NULL }
};

typedef struct digit {
	int	callref;
	char	digit[2];
} digit_t;

static const control_field_t digit_fields[] = {
	{ .name = "call", .type = CONTROL_INT, .offset = offsetof(digit_t, callref), .help = "its number in the list" },
	{ .name = "digit", .type = CONTROL_STRING, .offset = offsetof(digit_t, digit), .help = "0 .. 9, *, #, A .. D" },
	{ .name = NULL }
};

static const control_event_t calls_events[] = {
	{ .name = "digit", .help = "a phone has sent a DTMF digit in a call", .fields = digit_fields },
	{ .name = "ended", .help = "a call is over, with its tone", .fields = ended_fields },
	{ .name = NULL }
};

static const control_component_t calls = {
	.path = calls_path, .help = "calls of the phones",
	.status = calls_fields, .status_size = sizeof(call_counters_t), .get_status = calls_get_status, .events = calls_events,
};

/*
 * the audio
 */

static void audio_tap(int callref, int to_phone, const int16_t *spl, int num)
{
	control_stream_t *stream;
	float samples[160];
	int i, k, n;

	for (i = 0; i < CALLS_MAX && items[i].callref != callref; i++)
		;
	if (i == CALLS_MAX || !items[i].streams[to_phone].holders)
		return;
	stream = &items[i].streams[to_phone];
	for (; num; spl += n, num -= n) {
		n = (num < 160) ? num : 160;
		for (k = 0; k < n; k++)
			samples[k] = spl[k] / 32768.0;
		control_stream_frames(stream, samples, n);
	}
}

/*
 * coming and going
 */

int calls_control_add(const char *name)
{
	calls_control_remove();
	snprintf(network, sizeof(network), "%s", name);
	snprintf(calls_path, sizeof(calls_path), "%s/calls", network);
	snprintf(echo_path, sizeof(echo_path), "%s/calls/echo", network);
	if (control_add(&calls) < 0 || (call_echo_suppressor_is_used() && control_add(&new_calls_echo) < 0)) {
		calls_control_remove();
		return -EEXIST;
	}
	call_set_audio_tap(audio_tap);
	control_limit("calls", CALLS_MAX);
	not_shown = 1;
	return 0;
}

static item_t *find_item(int callref)
{
	int i;

	for (i = 0; i < CALLS_MAX && items[i].callref != callref; i++)
		;
	return (i < CALLS_MAX) ? &items[i] : NULL;
}

void calls_control_new(int callref)
{
	item_t *item;

	if (!network[0] || find_item(callref))
		return;
	item = find_item(0);
	if (!item) {
		not_shown = 1;
		return;
	}
	memset(item->streams, 0, sizeof(item->streams));
	item->streams[0] = (control_stream_t){ .name = "from_phone", .help = "what the phone says, 1 is full scale", .channels = 1, .rate = 8000 };
	item->streams[1] = (control_stream_t){ .name = "to_phone", .help = "what comes from the other side, 1 is full scale", .channels = 1, .rate = 8000 };
	snprintf(item->path, sizeof(item->path), "%s/calls/%d", network, callref);
	item->c = (control_component_t){
		.path = item->path, .help = "a call", .kind = "call", .obj = item,
		.status = call_fields, .status_size = sizeof(call_status_t), .get_status = call_get_status, .actions = call_actions,
		.streams = item->streams,
	};
	snprintf(item->echo_path, sizeof(item->echo_path), "%s/calls/%d/echo", network, callref);
	item->echo = (control_component_t){
		.path = item->echo_path, .help = "echo suppressor of this call", .obj = item,
		.settings = echo_settings, .cfg_size = sizeof(echo_cfg_t), .get_cfg = echo_get_cfg, .apply = echo_apply,
		.status = echo_fields, .status_size = sizeof(echo_status_t), .get_status = echo_get_status, .not_own = 1,
	};
	item->callref = callref;
	if (control_add(&item->c) < 0)
		item->callref = 0;
	else if (call_echo_suppressor_is_used())
		control_add(&item->echo);
}

void calls_control_changed(int callref)
{
	const item_t *item = network[0] ? find_item(callref) : NULL;

	if (item)
		control_changed(&item->c);
}

void calls_control_poll(void)
{
	int callref, n;

	if (!network[0] || !not_shown || !find_item(0))
		return;
	not_shown = 0;
	for (n = 0; (callref = call_get_callref(n)); n++)
		calls_control_new(callref);
}

void calls_control_ended(int callref, int cause)
{
	ended_t ended = { .callref = callref, .cause = cause };
	item_t *item;

	if (!network[0] || call_get_info(callref, &ended.info) < 0)
		return;
	find_channel(ended.info.channel, ended.channel_path, sizeof(ended.channel_path));
	item = find_item(callref);
	if (item)
		control_changed(&item->c);
	control_event(&calls, "ended", &ended);
	if (!item)
		return;
	control_remove(&item->echo);
	control_remove(&item->c);
	item->callref = 0;
}

void calls_control_digit(int callref, char digit)
{
	digit_t d = { .callref = callref, .digit = { digit } };

	if (network[0])
		control_event(&calls, "digit", &d);
}

void calls_control_remove(void)
{
	int i;

	if (!network[0])
		return;
	call_set_audio_tap(NULL);
	for (i = 0; i < CALLS_MAX; i++) {
		if (items[i].callref) {
			control_remove(&items[i].echo);
			control_remove(&items[i].c);
		}
		items[i].callref = 0;
	}
	control_remove(&new_calls_echo);
	control_remove(&calls);
	network[0] = '\0';
}
