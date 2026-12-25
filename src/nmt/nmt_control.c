/* NMT on the control socket (nmt_control.h) */

#include <stdio.h>
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include "../libsample/sample.h"
#include "../libcontrol/control.h"
#include "nmt.h"
#include "nmt_control.h"

#define UNUSED	__attribute__((unused))
#define TO(args_type) \
	{ .name = "to", .type = SETTING_STRING, .offset = offsetof(args_type, to), .max = 8, .range = SETTING_REFUSE, .help = "the phone, 7 digits" }

static int check_number(const char *number, char *why, size_t len)
{
	if (strlen(number) == 7 && strspn(number, "0123456789") == 7)
		return 0;
	snprintf(why, len, "to is the number of a phone, 7 digits");
	return -EINVAL;
}

/*
 * nmt: orders
 */

typedef struct order_args {
	char	to[8];
	int	channel, level;
} order_args_t;

static const setting_t move_args[] = {
	TO(order_args_t),
	{ .name = "channel", .type = SETTING_INT, .offset = offsetof(order_args_t, channel), .min = 0, .max = 9999, .range = SETTING_REFUSE,
	  .help = "number of the traffic channel, 0: any free one" },
	{ .name = NULL }
};

static const setting_t power_args[] = {
	TO(order_args_t),
	{ .name = "level", .type = SETTING_INT, .offset = offsetof(order_args_t, level), .min = 0, .max = 3, .range = SETTING_REFUSE,
	  .help = "output power: 0 and 1 low, 2 medium, 3 high" },
	{ .name = NULL }
};

static int run_move(void UNUSED *obj, const void *args, json_out_t UNUSED *result, char *why, size_t len)
{
	const order_args_t *a = args;

	if (check_number(a->to, why, len) < 0)
		return -EINVAL;
	return nmt_move(a->to, a->channel, why, len);
}

static int run_power(void UNUSED *obj, const void *args, json_out_t UNUSED *result, char *why, size_t len)
{
	const order_args_t *a = args;

	if (check_number(a->to, why, len) < 0)
		return -EINVAL;
	return nmt_power(a->to, a->level, why, len);
}

static const control_action_t order_actions[] = {
	{ .name = "move", .help = "the call of a phone goes on on another traffic channel", .args = move_args, .args_size = sizeof(order_args_t), .run = run_move },
	{ .name = "power", .help = "output power of a phone in a call", .args = power_args, .args_size = sizeof(order_args_t), .run = run_power },
	{ .name = NULL }
};

/*
 * nmt/mwi
 */

typedef struct mwi_args {
	char	to[8];
	int	sms, voice, fax, email, data;
} mwi_args_t;

#define INDICATOR(member, indicator_help) \
	{ .name = #member, .type = SETTING_BOOL, .offset = offsetof(mwi_args_t, member), .help = indicator_help }

static const setting_t mwi_args[] = {
	TO(mwi_args_t),
	INDICATOR(sms, "short messages are waiting"),
	INDICATOR(voice, "voice mail"),
	INDICATOR(fax, "fax"),
	INDICATOR(email, "e-mail"),
	INDICATOR(data, "data"),
	{ .name = NULL }
};

static int run_mwi_set(void UNUSED *obj, const void *args, json_out_t UNUSED *result, char *why, size_t len)
{
	const mwi_args_t *a = args;
	uint8_t flags = a->sms | a->voice << 1 | a->fax << 2 | a->email << 3 | a->data << 4;

	if (check_number(a->to, why, len) < 0)
		return -EINVAL;
	if (!flags) {
		snprintf(why, len, "no indicator is given; the network can only set them, the phone resets them");
		return -EINVAL;
	}
	return nmt_mwi_set(a->to, flags, why, len);
}

static const control_action_t mwi_actions[] = {
	{ .name = "set", .help = "set indicators of a phone, at once or in its call", .args = mwi_args, .args_size = sizeof(mwi_args_t), .run = run_mwi_set },
	{ .name = NULL }
};

static const control_field_t mwi_fields[] = {
	{ .name = "confirmed_count", .type = CONTROL_ULONG, .offset = offsetof(nmt_mwi_counters_t, confirmed),
	  .help = "sent without a call, and the phone has answered" },
	{ .name = "failed_count", .type = CONTROL_ULONG, .offset = offsetof(nmt_mwi_counters_t, failed), .help = "without a call, and no answer" },
	{ .name = NULL }
};

static const control_field_t mwi_answer_fields[] = {
	{ .name = "to", .type = CONTROL_STRING, .offset = 0, .help = "the phone" },
	{ .name = NULL }
};

static const control_event_t mwi_events[] = {
	{ .name = "confirmed", .help = "a phone has answered", .fields = mwi_answer_fields },
	{ .name = "failed", .help = "a phone has not answered", .fields = mwi_answer_fields },
	{ .name = NULL }
};

static void mwi_get_status(void UNUSED *obj, void *status)
{
	*(nmt_mwi_counters_t *)status = nmt_mwi_counters;
}

static const control_component_t components[] = {
	{ .path = "nmt", .help = "the network", .actions = order_actions },
	{ .path = "nmt/mwi", .help = "message waiting indicators", .actions = mwi_actions,
	  .status = mwi_fields, .status_size = sizeof(nmt_mwi_counters_t), .get_status = mwi_get_status,
	  .events = mwi_events },
};

#define COMPONENTS	((int)(sizeof(components) / sizeof(components[0])))

void nmt_control_mwi(const char *number, int confirmed)
{
	control_event(&components[1], confirmed ? "confirmed" : "failed", number);
}

int nmt_control_add(void)
{
	int i, rc = 0;

	for (i = 0; i < COMPONENTS && rc == 0; i++)
		rc = control_add(&components[i]);
	return rc;
}

void nmt_control_remove(void)
{
	int i;

	for (i = 0; i < COMPONENTS; i++)
		control_remove(&components[i]);
}
