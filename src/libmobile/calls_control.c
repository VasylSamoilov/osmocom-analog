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
#include "call.h"
#include "calls_control.h"

#define CALLS_MAX	64	/* shown at the same time */

typedef struct item {
	control_component_t	c;
	char			path[64];
	int			callref;	/* 0: not used */
} item_t;

static item_t items[CALLS_MAX];
static char network[32], calls_path[48];

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(struct_name, member), .unit = field_unit, .help = field_help }

/*
 * <network>/calls/<callref>
 */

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
	FIELD(call_info_t, codec, CONTROL_STRING, NULL, "towards the network"),
	FIELD(call_info_t, held, CONTROL_BOOL, NULL, "the phone has put the other side on hold"),
	FIELD(call_info_t, seconds, CONTROL_DOUBLE, "s", "since it was set up"),
	FIELD(call_info_t, active, CONTROL_DOUBLE, "s", "since it was answered, unknown: not yet"),
	{ .name = NULL }
};

static void call_get_status(void *obj, void *status)
{
	const item_t *item = obj;

	call_get_info(item->callref, status);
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
} ended_t;

static const control_field_t ended_fields[] = {
	{ .name = "call", .type = CONTROL_INT, .offset = offsetof(ended_t, callref), .help = "its number in the list" },
	{ .name = "direction", .type = CONTROL_ENUM, .offset = offsetof(ended_t, info.from_phone), .choices = directions },
	{ .name = "caller", .type = CONTROL_STRING, .offset = offsetof(ended_t, info.caller) },
	{ .name = "called", .type = CONTROL_STRING, .offset = offsetof(ended_t, info.called) },
	{ .name = "channel", .type = CONTROL_STRING, .offset = offsetof(ended_t, info.channel) },
	{ .name = "active", .type = CONTROL_DOUBLE, .offset = offsetof(ended_t, info.active), .unit = "s", .help = "since it was answered, unknown: never" },
	{ .name = "cause", .type = CONTROL_INT, .offset = offsetof(ended_t, cause), .help = "ITU-T Q.850" },
	{ .name = NULL }
};

static const control_event_t calls_events[] = {
	{ .name = "ended", .help = "a call is over, with its tone", .fields = ended_fields },
	{ .name = NULL }
};

static const control_component_t calls = {
	.path = calls_path, .help = "calls of the phones",
	.status = calls_fields, .status_size = sizeof(call_counters_t), .get_status = calls_get_status, .events = calls_events,
};

/*
 * coming and going
 */

int calls_control_add(const char *name)
{
	calls_control_remove();
	snprintf(network, sizeof(network), "%s", name);
	snprintf(calls_path, sizeof(calls_path), "%s/calls", network);
	return control_add(&calls);
}

void calls_control_poll(void)
{
	item_t *item, *unused;
	int callref, i, n;

	if (!network[0])
		return;
	for (i = 0; i < CALLS_MAX; i++) {
		item = &items[i];
		if (item->callref && call_get_info(item->callref, NULL) < 0) {
			control_remove(&item->c);
			item->callref = 0;
		}
	}
	for (n = 0; (callref = call_get_callref(n)); n++) {
		unused = NULL;
		for (i = 0; i < CALLS_MAX && items[i].callref != callref; i++) {
			if (!unused && !items[i].callref)
				unused = &items[i];
		}
		if (i < CALLS_MAX || !unused)
			continue;
		snprintf(unused->path, sizeof(unused->path), "%s/calls/%d", network, callref);
		unused->c = (control_component_t){
			.path = unused->path, .help = "a call", .obj = unused,
			.status = call_fields, .status_size = sizeof(call_info_t), .get_status = call_get_status, .actions = call_actions,
		};
		if (control_add(&unused->c) == 0)
			unused->callref = callref;
	}
}

void calls_control_ended(int callref, int cause)
{
	ended_t ended = { .callref = callref, .cause = cause };

	if (network[0] && call_get_info(callref, &ended.info) == 0)
		control_event(&calls, "ended", &ended);
}

void calls_control_remove(void)
{
	int i;

	if (!network[0])
		return;
	for (i = 0; i < CALLS_MAX; i++) {
		if (items[i].callref)
			control_remove(&items[i].c);
		items[i].callref = 0;
	}
	control_remove(&calls);
	network[0] = '\0';
}
