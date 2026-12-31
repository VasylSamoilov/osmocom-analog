/* The operator's telephone: its calls on Osmo-CC and on the control socket (phone.h)
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <netinet/in.h>
#include <osmocom/core/logging.h>
#include <osmocom/core/select.h>
#include <osmocom/core/timer.h>
#include <osmocom/cc/endpoint.h>
#include <osmocom/cc/g711.h>
#include <osmocom/cc/helper.h>
#include <osmocom/cc/message.h>
#include <osmocom/cc/rtp.h>
#include <osmocom/cc/session.h>
#include "../liblogging/logging.h"
#include "../libsettings/settings.h"
#include "../libcontrol/control.h"
#include "../libcontrol/json.h"
#include "microphone.h"
#include "phone.h"

#define UNUSED		__attribute__((unused))
#define RATE		8000	/* samples per second */
#define FRAME		160	/* samples of a packet that is sent */
#define FRAME_SECONDS	((double)FRAME / RATE)
#define FULL_SCALE	32768.0F	/* of a sample of 16 bits */
#define NUMBER_SIZE	33	/* a phone number of 32 digits and the end of the string */
#define PATH_SIZE	32	/* a path phone/calls/<n> */
#define NANO		1e-9
#define LATE_MAX	0.2	/* packets that are later than this are left out (s) */
#define GAP_MAX		RATE	/* a longer gap between two received packets is a new start (samples) */
#define TONE_END	2.0	/* a tone after the disconnect is over when no packet has come for this time (s) */

enum { STREAM_RECEIVED, STREAM_MICROPHONE, STREAMS };

enum call_state {
	STATE_SETUP,
	STATE_ALERTING,
	STATE_ACTIVE,
	STATE_DISCONNECT,
};

typedef struct call {
	int			number;		/* 0: not used */
	uint32_t		callref;	/* of Osmo-CC */
	enum call_state		state;
	int			from_phone;
	char			caller[NUMBER_SIZE], called[NUMBER_SIZE];
	double			started_at, answered_at;	/* s since 1970, NAN: not yet */
	int			cause;		/* why the other side has disconnected, 0: it has not */
	osmo_cc_session_t	*session;
	osmo_cc_session_codec_t	*codec;		/* to send with, NULL: not agreed yet */
	char			*sdp;		/* the answer to the offer of the other side, sent when the call is answered */
	double			send_at;	/* when the next packet is due, 0: none was sent */
	int			heard;		/* next_timestamp and ssrc are set */
	uint32_t		next_timestamp, ssrc;
	int			packet;		/* one has come since the last poll */
	double			quiet_since;	/* of a tone after the disconnect, 0: not looked at yet */
	control_component_t	c;
	control_stream_t	streams[STREAMS + 1];
	microphone_t		microphone;
	char			path[PATH_SIZE];
} call_t;

typedef struct counters {
	int		now;
	unsigned long	from_phones, to_phones, answered;
	int		last_cause;
} counters_t;

static osmo_cc_endpoint_t *cc;
static call_t calls[PHONE_CALLS_MAX];
static counters_t counters;
static int last_number;

static const control_component_t calls_component;

static double moment_now(void)
{
	struct timespec moment;

	clock_gettime(CLOCK_REALTIME, &moment);
	return (double)moment.tv_sec + (double)moment.tv_nsec * NANO;
}

/*
 * the codecs
 */

/* L16 is in network byte order (RFC 3551 4.5.11) */
static void encode_l16(uint8_t *src_data, int src_len, uint8_t **dst_data, int *dst_len, void UNUSED *priv)
{
	const uint16_t *src = (const uint16_t *)src_data;
	int i, n = src_len / 2;
	uint16_t *dst;

	dst = malloc(n * sizeof(*dst));
	if (!dst)
		return;
	for (i = 0; i < n; i++)
		dst[i] = htons(src[i]);
	*dst_data = (uint8_t *)dst;
	*dst_len = n * (int)sizeof(*dst);
}

/* changing the byte order is the same in both directions */
static struct osmo_cc_helper_audio_codecs codecs[] = {
	{ "L16", NULL, RATE, 1, encode_l16, encode_l16, NULL, NULL },
	{ "PCMA", NULL, RATE, 1, g711_encode_alaw, g711_decode_alaw, NULL, NULL },
	{ "PCMU", NULL, RATE, 1, g711_encode_ulaw, g711_decode_ulaw, NULL, NULL },
	{ NULL, NULL, 0, 0, NULL, NULL, NULL, NULL },
};

/*
 * the sound
 */

static void stream_silence(control_stream_t *stream, int num)
{
	static const float silence[FRAME];
	int n;

	for (; num > 0; num -= n) {
		n = (num < FRAME) ? num : FRAME;
		control_stream_frames(stream, silence, n);
	}
}

static void stream_samples(control_stream_t *stream, const int16_t *spl, int num)
{
	float samples[FRAME];
	int i, n;

	for (; num > 0; spl += n, num -= n) {
		n = (num < FRAME) ? num : FRAME;
		for (i = 0; i < n; i++)
			samples[i] = (float)spl[i] / FULL_SCALE;
		control_stream_frames(stream, samples, n);
	}
}

/* A packet from the other side. The stream keeps the time of the sender: silence stands for packets that are lost,
 * one that comes after its place was filled is left out. */
static void receive_audio(struct osmo_cc_session_codec *codec, uint8_t UNUSED marker, uint16_t UNUSED sequence, uint32_t timestamp, uint32_t ssrc, uint8_t *payload, int payload_len)
{
	call_t *call = codec->media->session->priv;
	control_stream_t *stream = &call->streams[STREAM_RECEIVED];
	uint8_t *data = NULL;
	int len = 0;
	int32_t gap;

	call->packet = 1;
	if (!stream->holders) {
		call->heard = 0;
		return;
	}
	/* Osmo-CC gives packets of type 0 (PCMU) to a codec that was offered but not accepted, if there is one */
	if (!codec->decoder && call->codec && call->codec->payload_type_local == 0)
		codec = call->codec;
	if (!codec->decoder)
		return;
	gap = (call->heard && call->ssrc == ssrc) ? (int32_t)(timestamp - call->next_timestamp) : 0;
	if (gap < 0 && gap > -GAP_MAX)
		return;
	codec->decoder(payload, payload_len, &data, &len, call);
	if (!data)
		return;
	if (gap > 0 && gap <= GAP_MAX)
		stream_silence(stream, gap);
	len /= (int)sizeof(int16_t);
	stream_samples(stream, (const int16_t *)data, len);
	free(data);
	call->heard = 1;
	call->ssrc = ssrc;
	call->next_timestamp = timestamp + len;
}

static void take_microphone(call_t *call)
{
	control_stream_t *stream = &call->streams[STREAM_MICROPHONE];
	float samples[MICROPHONE_MAX];
	uint64_t lost = 0;
	int num;

	if (!stream->holders)
		return;
	num = (int)control_stream_read(stream, samples, MICROPHONE_MAX, &lost);
	/* nobody hears it before the answer and after the end */
	if (call->state == STATE_ACTIVE)
		microphone_take(&call->microphone, samples, num, lost);
}

/* The microphone, silence without one */
static void send_packet(call_t *call)
{
	const int held = call->streams[STREAM_MICROPHONE].holders > 0;
	int16_t spl[FRAME] = { 0 };
	uint8_t *payload = NULL;
	int len = 0;

	if (held || call->microphone.len || call->microphone.begun)
		microphone_give(&call->microphone, spl, FRAME, held);
	call->codec->encoder((uint8_t *)spl, sizeof(spl), &payload, &len, call);
	if (!payload)
		return;
	osmo_cc_rtp_send(call->codec, payload, len, 0, 1, FRAME);
	free(payload);
}

static void send_sound(call_t *call, double now)
{
	if (!call->codec)
		return;
	if (call->send_at == 0.0 || now - call->send_at > LATE_MAX)
		call->send_at = now;
	for (; now >= call->send_at; call->send_at += FRAME_SECONDS)
		send_packet(call);
}

/*
 * the messages to the other side
 */

static void send_msg(const call_t *call, osmo_cc_msg_t *msg)
{
	osmo_cc_ll_msg(cc, call->callref, msg);
}

static void send_setup(call_t *call)
{
	osmo_cc_msg_t *msg = osmo_cc_new_msg(OSMO_CC_MSG_SETUP_IND);

	if (call->caller[0])
		osmo_cc_add_ie_calling(msg, OSMO_CC_TYPE_UNKNOWN, OSMO_CC_PLAN_TELEPHONY, OSMO_CC_PRESENT_ALLOWED, OSMO_CC_SCREEN_USER_UNSCREENED, call->caller);
	osmo_cc_add_ie_called(msg, OSMO_CC_TYPE_UNKNOWN, OSMO_CC_PLAN_TELEPHONY, call->called);
	osmo_cc_add_ie_bearer(msg, OSMO_CC_CODING_ITU_T, OSMO_CC_CAPABILITY_AUDIO, OSMO_CC_MODE_CIRCUIT);
	call->session = osmo_cc_helper_audio_offer(&cc->session_config, call, codecs, receive_audio, msg, 1);
	if (!call->session) {
		osmo_cc_free_msg(msg);
		return;
	}
	call->callref = osmo_cc_call_new(cc)->callref;
	send_msg(call, msg);
}

static void send_answer(call_t *call)
{
	osmo_cc_msg_t *msg = osmo_cc_new_msg(OSMO_CC_MSG_SETUP_CNF);

	osmo_cc_add_ie_sdp(msg, call->sdp);
	free(call->sdp);
	call->sdp = NULL;
	send_msg(call, msg);
}

static void send_release_reject(uint32_t callref, int cause, uint8_t msg_type)
{
	osmo_cc_msg_t *msg = osmo_cc_new_msg(msg_type);

	osmo_cc_add_ie_cause(msg, OSMO_CC_LOCATION_USER, cause, 0, 0);
	osmo_cc_ll_msg(cc, callref, msg);
}

/*
 * phone/calls/<n>
 */

/* in the order of enum call_state */
static const char *const states[] = { "setup", "alerting", "active", "disconnect", NULL };
static const char *const directions[] = { "to_phone", "from_phone", NULL };

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = (field_type), .offset = offsetof(struct_name, member), .unit = (field_unit), .help = (field_help) }

typedef struct call_status {
	int	state, from_phone;
	char	caller[NUMBER_SIZE], called[NUMBER_SIZE];
	double	started_at, answered_at;
	unsigned long microphone_dropped, microphone_filled;
} call_status_t;

static const control_field_t call_fields[] = {
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(call_status_t, state), .choices = states,
	  .help = "alerting: it rings; disconnect: over, a tone or an announcement of the other side can still be heard" },
	{ .name = "direction", .type = CONTROL_ENUM, .offset = offsetof(call_status_t, from_phone), .choices = directions,
	  .help = "to_phone: dialled here, from_phone: it rings here" },
	FIELD(call_status_t, caller, CONTROL_STRING, NULL, "number, empty: not known"),
	FIELD(call_status_t, called, CONTROL_STRING, NULL, "number"),
	FIELD(call_status_t, started_at, CONTROL_TIME, NULL, "when it was set up"),
	FIELD(call_status_t, answered_at, CONTROL_TIME, NULL, "when it was answered, unknown: not yet"),
	FIELD(call_status_t, microphone_dropped, CONTROL_ULONG, "samples", "left out, more came than the phone takes"),
	FIELD(call_status_t, microphone_filled, CONTROL_ULONG, "samples", "of silence sent, nothing had come in time"),
	{ .name = NULL }
};

static void call_get_status(void *obj, void *status)
{
	const call_t *call = obj;
	call_status_t *info = status;

	info->state = call->state;
	info->from_phone = call->from_phone;
	memcpy(info->caller, call->caller, sizeof(info->caller));
	memcpy(info->called, call->called, sizeof(info->called));
	info->started_at = call->started_at;
	info->answered_at = call->answered_at;
	info->microphone_dropped = call->microphone.dropped;
	info->microphone_filled = call->microphone.filled;
}

static void set_state(call_t *call, enum call_state state)
{
	if (call->state == state)
		return;
	LOGP(DCALL, LOGL_DEBUG, "Call %d: state '%s' -> '%s'\n", call->number, states[call->state], states[state]);
	call->state = state;
	control_changed(&call->c);
}

static void set_answered(call_t *call)
{
	LOGP(DCALL, LOGL_INFO, "Call %d is answered.\n", call->number);
	call->answered_at = moment_now();
	counters.answered++;
	set_state(call, STATE_ACTIVE);
}

typedef struct ended {
	int		call, cause;
	call_status_t	info;
	double		duration;
} ended_t;

/* The call is over on both sides */
static void call_end(call_t *call, int cause)
{
	ended_t ended = { .call = call->number, .cause = call->cause ? call->cause : cause };

	LOGP(DCALL, LOGL_INFO, "Call %d is over, cause %d.\n", call->number, ended.cause);
	call_get_status(call, &ended.info);
	ended.duration = moment_now() - call->answered_at;
	counters.now--;
	counters.last_cause = ended.cause;
	control_event(&calls_component, "ended", &ended);
	control_remove(&call->c);
	if (call->session)
		osmo_cc_free_session(call->session);
	free(call->sdp);
	call->number = 0;
}

static void call_release(call_t *call, int cause)
{
	send_release_reject(call->callref, cause, OSMO_CC_MSG_REL_IND);
	call_end(call, cause);
}

static int run_answer(void *obj, const void UNUSED *args, json_out_t UNUSED *result, char *why, size_t len)
{
	call_t *call = obj;

	if (!call->from_phone || call->state != STATE_ALERTING) {
		snprintf(why, len, "it does not ring here");
		return -EINVAL;
	}
	send_answer(call);
	set_answered(call);
	return 0;
}

typedef struct release_args {
	int	cause;
} release_args_t;

static const setting_t release_settings[] = {
	{ .name = "cause", .type = SETTING_INT, .offset = offsetof(release_args_t, cause), .def = OSMO_CC_ISDN_CAUSE_NORM_CALL_CLEAR, .min = 1, .max = 127, .range = SETTING_REFUSE,
	  .help = "ITU-T Q.850, 16: normal clearing, 17: busy, 21: refused" },
	{ .name = NULL }
};

static int run_release(void *obj, const void *args, json_out_t UNUSED *result, char UNUSED *why, size_t UNUSED len)
{
	call_release(obj, ((const release_args_t *)args)->cause);
	return 0;
}

static const control_action_t call_actions[] = {
	{ .name = "answer", .help = "a call that rings here", .run = run_answer },
	{ .name = "release", .help = "end the call, or refuse it while it rings", .args = release_settings, .args_size = sizeof(release_args_t), .run = run_release },
	{ .name = NULL }
};

/* The next free call, its component is not offered yet; NULL: all are in use */
static call_t *call_new(int from_phone)
{
	call_t *call;
	int i;

	for (i = 0; i < PHONE_CALLS_MAX && calls[i].number; i++)
		;
	if (i == PHONE_CALLS_MAX)
		return NULL;
	call = &calls[i];
	memset(call, 0, sizeof(*call));
	call->number = ++last_number;
	call->from_phone = from_phone;
	call->started_at = moment_now();
	call->answered_at = NAN;
	return call;
}

/* The numbers of the call are set: count and offer it */
static void call_offer(call_t *call)
{
	counters.now++;
	if (call->from_phone)
		counters.from_phones++;
	else
		counters.to_phones++;
	snprintf(call->path, sizeof(call->path), "phone/calls/%d", call->number);
	call->streams[STREAM_RECEIVED] = (control_stream_t){ .name = "received", .help = "what the other side says, 1 is full scale", .channels = 1, .rate = RATE };
	call->streams[STREAM_MICROPHONE] = (control_stream_t){ .name = "microphone", .help = "what the phone hears, 1 is full scale; silence without it", .channels = 1, .rate = RATE, .to_program = 1 };
	call->c = (control_component_t){
		.path = call->path, .help = "a call", .kind = "call", .obj = call,
		.status = call_fields, .status_size = sizeof(call_status_t), .get_status = call_get_status, .actions = call_actions,
		.streams = call->streams,
	};
	control_add(&call->c);
}

/*
 * phone/calls
 */

static const control_field_t calls_fields[] = {
	FIELD(counters_t, now, CONTROL_INT, NULL, "calls at present"),
	FIELD(counters_t, from_phones, CONTROL_ULONG, NULL, "that rang here since the start"),
	FIELD(counters_t, to_phones, CONTROL_ULONG, NULL, "dialled here since the start"),
	FIELD(counters_t, answered, CONTROL_ULONG, NULL, "of both"),
	FIELD(counters_t, last_cause, CONTROL_INT, NULL, "why the last call ended, ITU-T Q.850; 0: none has"),
	{ .name = NULL }
};

static void calls_get_status(void UNUSED *obj, void *status)
{
	*(counters_t *)status = counters;
}

static const control_field_t ended_fields[] = {
	FIELD(ended_t, call, CONTROL_INT, NULL, "its number in the list"),
	{ .name = "direction", .type = CONTROL_ENUM, .offset = offsetof(ended_t, info.from_phone), .choices = directions },
	{ .name = "caller", .type = CONTROL_STRING, .offset = offsetof(ended_t, info.caller) },
	{ .name = "called", .type = CONTROL_STRING, .offset = offsetof(ended_t, info.called) },
	{ .name = "started_at", .type = CONTROL_TIME, .offset = offsetof(ended_t, info.started_at), .help = "when it was set up" },
	{ .name = "answered_at", .type = CONTROL_TIME, .offset = offsetof(ended_t, info.answered_at), .help = "when it was answered, unknown: never" },
	FIELD(ended_t, duration, CONTROL_DOUBLE, "s", "from the answer to the end, unknown: never answered"),
	FIELD(ended_t, cause, CONTROL_INT, NULL, "ITU-T Q.850"),
	{ .name = NULL }
};

static const control_event_t calls_events[] = {
	{ .name = "ended", .help = "a call is over", .fields = ended_fields },
	{ .name = NULL }
};

static const control_component_t calls_component = {
	.path = "phone/calls", .help = "calls of this telephone",
	.status = calls_fields, .status_size = sizeof(counters_t), .get_status = calls_get_status, .events = calls_events,
};

/*
 * phone
 */

typedef struct dial_args {
	char	to[NUMBER_SIZE], from[NUMBER_SIZE];
} dial_args_t;

static const setting_t dial_settings[] = {
	{ .name = "to", .type = SETTING_STRING, .offset = offsetof(dial_args_t, to), .max = NUMBER_SIZE, .range = SETTING_REFUSE, .help = "number, as the network takes it" },
	{ .name = "from", .type = SETTING_STRING, .offset = offsetof(dial_args_t, from), .max = NUMBER_SIZE, .range = SETTING_REFUSE, .help = "number that the phone is told as the caller, empty: none" },
	{ .name = NULL }
};

static const control_required_t dial_required[] = { { "to", "[!-~]{1,32}" }, { NULL, NULL } };

static const control_field_t dial_result[] = {
	{ .name = "call", .type = CONTROL_INT, .help = "its number in the list" },
	{ .name = NULL }
};

static int run_call(void UNUSED *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	const dial_args_t *numbers = args;
	call_t *call = call_new(0);

	if (!call) {
		snprintf(why, len, "there are %d calls, no more at the same time", PHONE_CALLS_MAX);
		return -EBUSY;
	}
	memcpy(call->caller, numbers->from, sizeof(call->caller));
	memcpy(call->called, numbers->to, sizeof(call->called));
	send_setup(call);
	if (!call->session) {
		call->number = 0;
		snprintf(why, len, "the sound of the call cannot be offered");
		return -EIO;
	}
	LOGP(DCALL, LOGL_INFO, "Call %d from '%s' to '%s'\n", call->number, call->caller, call->called);
	call_offer(call);
	json_integer(result, "call", call->number);
	return 0;
}

static const control_action_t phone_actions[] = {
	{ .name = "call", .help = "dial", .args = dial_settings, .args_size = sizeof(dial_args_t), .required = dial_required, .result = dial_result, .run = run_call },
	{ .name = NULL }
};

static const control_component_t phone_component = {
	.path = "phone", .help = "the operator's telephone", .actions = phone_actions,
};

/*
 * the messages from the other side
 */

static int msg_cause(osmo_cc_msg_t *msg)
{
	uint8_t location, isdn_cause, socket_cause;
	uint16_t sip_cause;

	if (osmo_cc_get_ie_cause(msg, 0, &location, &isdn_cause, &sip_cause, &socket_cause) < 0 || !isdn_cause)
		return OSMO_CC_ISDN_CAUSE_NORM_CALL_CLEAR;
	return isdn_cause;
}

static void setup_req(uint32_t callref, osmo_cc_msg_t *msg)
{
	uint8_t type, plan, present, screen;
	call_t *call = call_new(1);
	const char *sdp;

	if (!call) {
		LOGP(DCALL, LOGL_NOTICE, "A call is refused as busy, there are %d.\n", PHONE_CALLS_MAX);
		send_release_reject(callref, OSMO_CC_ISDN_CAUSE_USER_BUSY, OSMO_CC_MSG_REJ_IND);
		return;
	}
	call->callref = callref;
	sdp = osmo_cc_helper_audio_accept(&cc->session_config, call, codecs, receive_audio, msg, &call->session, &call->codec, 0);
	call->sdp = sdp ? strdup(sdp) : NULL;
	if (!call->sdp) {
		LOGP(DCALL, LOGL_NOTICE, "A call is refused, its codecs are not known here.\n");
		if (call->session)
			osmo_cc_free_session(call->session);
		call->number = 0;
		send_release_reject(callref, OSMO_CC_ISDN_CAUSE_RESOURCE_UNAVAIL, OSMO_CC_MSG_REJ_IND);
		return;
	}
	if (osmo_cc_get_ie_calling(msg, 0, &type, &plan, &present, &screen, call->caller, sizeof(call->caller)) < 0 || present == OSMO_CC_PRESENT_RESTRICTED)
		call->caller[0] = '\0';
	if (osmo_cc_get_ie_called(msg, 0, &type, &plan, call->called, sizeof(call->called)) < 0)
		call->called[0] = '\0';
	LOGP(DCALL, LOGL_INFO, "Call %d from '%s' to '%s' rings.\n", call->number, call->caller, call->called);
	call->state = STATE_ALERTING;
	call_offer(call);
	send_msg(call, osmo_cc_new_msg(OSMO_CC_MSG_ALERT_IND));
}

/* The release that follows a tone is not told by Osmo-CC, only its packets stop */
static void tone_poll(call_t *call, double now)
{
	if (call->packet || call->quiet_since == 0.0) {
		call->packet = 0;
		call->quiet_since = now;
	} else if (now - call->quiet_since >= TONE_END) {
		LOGP(DCALL, LOGL_INFO, "Call %d: the tone is over.\n", call->number);
		call_release(call, call->cause);
	}
}

/* With a tone or an announcement the call stays until this is over or the operator ends it */
static void disc_req(call_t *call, osmo_cc_msg_t *msg)
{
	const osmo_cc_call_t *cc_call = osmo_cc_call_by_callref(cc, call->callref);
	int cause = msg_cause(msg), rc;
	uint8_t coding, location, progress;

	rc = osmo_cc_get_ie_progress(msg, 0, &coding, &location, &progress);
	/* a release of the other side comes as a disconnect, too, and nothing follows it */
	if (rc < 0 || (progress != OSMO_CC_PROGRESS_NOT_END_TO_END_ISDN && progress != OSMO_CC_PROGRESS_INBAND_INFO_AVAILABLE) || call->state == STATE_DISCONNECT || !cc_call || cc_call->upper_layer_released) {
		call_release(call, cause);
		return;
	}
	LOGP(DCALL, LOGL_INFO, "Call %d is disconnected with a tone, cause %d.\n", call->number, cause);
	call->cause = cause;
	set_state(call, STATE_DISCONNECT);
}

static void call_msg(call_t *call, osmo_cc_msg_t *msg)
{
	switch (msg->type) {
	case OSMO_CC_MSG_REJ_REQ:
		call_end(call, msg_cause(msg));
		return;
	case OSMO_CC_MSG_REL_REQ:
		send_release_reject(call->callref, msg_cause(msg), OSMO_CC_MSG_REL_CNF);
		call_end(call, msg_cause(msg));
		return;
	default:
		break;
	}
	/* any of the others may bring the answer to the offer */
	if (osmo_cc_helper_audio_negotiate(msg, &call->session, &call->codec) < 0) {
		LOGP(DCALL, LOGL_NOTICE, "Call %d: no codec that both sides know.\n", call->number);
		call_release(call, OSMO_CC_ISDN_CAUSE_RESOURCE_UNAVAIL);
		return;
	}
	switch (msg->type) {
	case OSMO_CC_MSG_ALERT_REQ:
		set_state(call, STATE_ALERTING);
		break;
	case OSMO_CC_MSG_SETUP_RSP:
		send_msg(call, osmo_cc_new_msg(OSMO_CC_MSG_SETUP_COMP_IND));
		set_answered(call);
		break;
	case OSMO_CC_MSG_DISC_REQ:
		disc_req(call, msg);
		break;
	default:
		break;
	}
}

void phone_cc_msg(osmo_cc_endpoint_t UNUSED *ep, uint32_t callref, osmo_cc_msg_t *msg)
{
	int i;

	for (i = 0; i < PHONE_CALLS_MAX && (!calls[i].number || calls[i].callref != callref); i++)
		;
	if (i < PHONE_CALLS_MAX)
		call_msg(&calls[i], msg);
	else if (msg->type == OSMO_CC_MSG_SETUP_REQ)
		setup_req(callref, msg);
	osmo_cc_free_msg(msg);
}

/*
 * coming and going
 */

int phone_poll(double now)
{
	call_t *call;
	int i;

	if (!counters.now)
		return 0;
	for (i = 0; i < PHONE_CALLS_MAX; i++) {
		call = &calls[i];
		if (!call->number)
			continue;
		take_microphone(call);
		if (call->state == STATE_ACTIVE)
			send_sound(call, now);
		else if (call->state == STATE_DISCONNECT)
			tone_poll(call, now);
	}
	return counters.now;
}

void phone_start(osmo_cc_endpoint_t *ep)
{
	cc = ep;
	g711_init();
	control_add(&phone_component);
	control_add(&calls_component);
	control_limit("calls", PHONE_CALLS_MAX);
}

void phone_release_all(void)
{
	int i;

	for (i = 0; i < PHONE_CALLS_MAX; i++) {
		if (calls[i].number)
			call_release(&calls[i], OSMO_CC_ISDN_CAUSE_NORM_CALL_CLEAR);
	}
}

void phone_stop(void)
{
	control_remove(&calls_component);
	control_remove(&phone_component);
}
