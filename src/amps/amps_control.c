/* AMPS, TACS and JTACS on the control socket (amps_control.h) */

#include <stdio.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/cause.h"
#include "../libcontrol/control.h"
#include "amps.h"
#include "amps_control.h"

#define UNUSED	__attribute__((unused))

/*
 * overhead
 */

/* the control channel after this one, NULL: the first one */
static amps_t *next_control_channel(const amps_t *amps)
{
	sender_t *sender = amps ? amps->sender.next : sender_head;

	for (; sender; sender = sender->next) {
		amps = (const amps_t *)sender;
		if (amps->chan_type == CHAN_TYPE_CC || amps->chan_type == CHAN_TYPE_CC_PC || amps->chan_type == CHAN_TYPE_CC_PC_VC)
			return (amps_t *)sender;
	}
	return NULL;
}

/* Apply an overhead system-parameter change to EVERY control channel at
 * runtime. The overhead train is rebuilt from each channel's si on every pass
 * (prepare_sysinfo is called per-train in frame.c), so updating si here makes
 * the change take effect on the next overhead train automatically. 'which'
 * selects the word for the log line; each override field <0 is left unchanged.
 * Returns channels updated. */
int apply_overhead_runtime(const char *which, const struct overhead_override *ov)
{
	amps_t *a = NULL;
	int updated = 0;

	while ((a = next_control_channel(a))) {
		if (ov->olc16 >= 0) {
			int b;
			for (b = 0; b < 16; b++)
				a->si.overload.olc[b] = (ov->olc16 >> b) & 1;
		}
		if (ov->maxbusy >= 0) {
			a->si.acc_attempt.maxbusy_pgr = ov->maxbusy;
			a->si.acc_attempt.maxbusy_other = ov->maxbusy;
		}
		if (ov->maxsztr >= 0) {
			a->si.acc_attempt.maxsztr_pgr = ov->maxsztr;
			a->si.acc_attempt.maxsztr_other = ov->maxsztr;
		}
		if (ov->newacc >= 0)
			a->si.new_acc.newacc = ov->newacc;
		if (ov->sdcc1 >= 0)
			a->si.filler.sdcc1 = ov->sdcc1 & 3;
		if (ov->sdcc2 >= 0)
			a->si.filler.sdcc2 = ov->sdcc2 & 3;
		if (ov->bscap >= 0)
			a->si.acc_type.bscap = ov->bscap & 7;
		if (ov->bspc >= 0)
			a->si.acc_type.bspc = ov->bspc & 15;
		updated++;
	}
	LOGP(DAMPS, LOGL_NOTICE, "Overhead runtime update (%s) applied to %d control channel(s); takes effect next overhead train\n",
		which, updated);
	return updated;
}

#define OVERHEAD(setting_name, member, default_value, max_value, setting_help) \
	{ .name = setting_name, .type = SETTING_INT, .offset = offsetof(struct overhead_override, member), .def = default_value, \
	  .min = 0, .max = max_value, .range = SETTING_REFUSE, .apply = SETTING_LIVE, .help = setting_help }

static const setting_t overhead_settings[] = {
	OVERHEAD("overload_classes", olc16, 65535, 65535, "bit n: phones of access overload class n may make calls"),
	OVERHEAD("max_busy", maxbusy, 10, 15, "how often a phone finds the control channel busy until it gives up"),
	OVERHEAD("max_seizures", maxsztr, 10, 15, "how often a phone tries to seize it"),
	OVERHEAD("new_access_channel", newacc, 0, 2047, "first access channel, if it is not the first paging channel; 0: not sent"),
	OVERHEAD("sdcc1", sdcc1, 0, 3, "supplementary digital colour code; both 0: off"),
	OVERHEAD("sdcc2", sdcc2, 0, 3, "its second part"),
	OVERHEAD("bscap", bscap, 1, 7, "version of the core analog protocol"),
	OVERHEAD("bspc", bspc, 0, 15, "version of the advanced protocol"),
	{ .name = NULL }
};

#define SYSINFO(setting_name, sysinfo_key) { setting_name, "sysinfo", NULL, sysinfo_key, NULL }

static const control_option_t overhead_options[] = {
	SYSINFO("overload_classes", "olc="),
	SYSINFO("max_busy", "maxbusy="),
	SYSINFO("max_seizures", "maxsztr="),
	SYSINFO("new_access_channel", "newacc="),
	SYSINFO("sdcc1", "sdcc1="),
	SYSINFO("sdcc2", "sdcc2="),
	SYSINFO("bscap", "bscap="),
	SYSINFO("bspc", "bspc="),
	{ NULL, NULL, NULL, NULL, NULL }
};

static void overhead_get(void UNUSED *obj, void *cfg)
{
	struct overhead_override *ov = cfg;
	const amps_t *a = next_control_channel(NULL);
	int i;

	settings_defaults(overhead_settings, ov);
	if (!a)
		return;
	ov->olc16 = 0;
	for (i = 0; i < 16; i++)
		ov->olc16 |= (a->si.overload.olc[i] & 1) << i;
	ov->maxbusy = a->si.acc_attempt.maxbusy_pgr;
	ov->maxsztr = a->si.acc_attempt.maxsztr_pgr;
	ov->newacc = a->si.new_acc.newacc;
	ov->sdcc1 = a->si.filler.sdcc1;
	ov->sdcc2 = a->si.filler.sdcc2;
	ov->bscap = a->si.acc_type.bscap;
	ov->bspc = a->si.acc_type.bspc;
}

static int overhead_apply(void UNUSED *obj, const void *cfg, char *why, size_t len)
{
	if (apply_overhead_runtime("control socket", cfg) > 0)
		return 0;
	snprintf(why, len, "there is no control channel");
	return -ENODEV;
}

/*
 * orders
 */

typedef struct order_args {
	char	to[11];
	int	level, count, code, channel, last, presentation, screening;
	char	text[34];
	char	positions[32];
	char	digits[48];
	char	delays[200];
	double	seconds;
} order_args_t;

#define ARG(member)	.name = #member, .offset = offsetof(order_args_t, member), .range = SETTING_REFUSE
#define TO		{ ARG(to), .type = SETTING_STRING, .max = 11, .help = "the phone, 10 digits" }

static const char *const presentations[] = { "allowed", "restricted", "not_available", NULL };
static const char *const screenings[] = { "not_screened", "passed", "failed", "network", NULL };

static const setting_t phone_args[] = {
	TO,
	{ .name = NULL }
};

static const setting_t power_args[] = {
	TO,
	{ ARG(level), .type = SETTING_INT, .min = 0, .max = 7, .help = "0: the highest power, 7: the lowest" },
	{ .name = NULL }
};

static const setting_t mwi_args[] = {
	TO,
	{ ARG(count), .type = SETTING_INT, .min = 0, .max = 31, .help = "messages that wait, 0: none" },
	{ .name = NULL }
};

static const setting_t flash_args[] = {
	TO,
	{ ARG(text), .type = SETTING_STRING, .max = 34, .help = "shown by the phone as the number of a caller: ASCII, at most 33 characters" },
	{ ARG(presentation), .type = SETTING_ENUM, .choices = presentations, .help = "whether the phone may show it" },
	{ ARG(screening), .type = SETTING_ENUM, .def = 3, .choices = screenings, .help = "who has checked it" },
	{ .name = NULL }
};

static const setting_t local_args[] = {
	TO,
	{ ARG(code), .type = SETTING_INT, .min = 0, .max = 31, .help = "defined by the maker of the phone" },
	{ .name = NULL }
};

static const setting_t handoff_args[] = {
	TO,
	{ ARG(channel), .type = SETTING_INT, .min = 0, .max = 2047, .help = "number of the voice channel, 0: any free one" },
	{ .name = NULL }
};

static const setting_t retry_args[] = {
	TO,
	{ ARG(positions), .type = SETTING_STRING, .max = 32, .help = "1 to 6 positions of control channels, 1-127: \"10,20,30\"" },
	{ ARG(last), .type = SETTING_BOOL, .help = "the phone gives up if they fail, too" },
	{ .name = NULL }
};

static const setting_t digits_args[] = {
	TO,
	{ ARG(digits), .type = SETTING_STRING, .max = 48, .help = "groups of up to 4 digits: \"0025,0100\"; 8 for a rate, 4 for a total" },
	{ .name = NULL }
};

static const setting_t flash_test_args[] = {
	{ ARG(delays), .type = SETTING_STRING, .max = 200, .help = "\"1,8,off\": seconds (0-60) after each next flash, at most 32" },
	{ .name = NULL }
};

static const setting_t burst_args[] = {
	TO,
	{ ARG(seconds), .type = SETTING_DOUBLE, .def = 1, .min = 0.1, .max = 4, .unit = "s", .help = "the phone turns off after 5 s without SAT" },
	{ .name = NULL }
};

/* The answer for a result of the functions in amps.c; when: the state in which a phone takes the order */
static int order_result(int rc, const char *when, char *why, size_t len)
{
	switch (rc) {
	case 0:
		return 0;
	case -CAUSE_OUTOFORDER:
		snprintf(why, len, "nothing goes on with this phone; it takes the order %s", when);
		return -ENOENT;
	case -CAUSE_NOCHANNEL:
		snprintf(why, len, "no channel is free for it");
		return -EAGAIN;
	case -CAUSE_TEMPFAIL:
		snprintf(why, len, "the order could not be started");
		return -EIO;
	default:
		snprintf(why, len, "not in the present state of the phone; it takes the order %s", when);
		return -EBUSY;
	}
}

#define RUN(run_name, call, when) \
static int run_name(void UNUSED *obj, const void *args, json_out_t UNUSED *result, char *why, size_t len) \
{ \
	const order_args_t *a = args; \
\
	return order_result(call, when, why, len); \
}

RUN(run_alert, amps_alert_order(a->to), "in a call")
RUN(run_abbreviated_alert, amps_abbreviated_alert(a->to), "when idle")
RUN(run_release, amps_release_order(a->to), "ringing or in a call")
RUN(run_reorder, amps_reorder(a->to), "while it makes a call, before the voice channel")
RUN(run_intercept, amps_intercept(a->to), "while it makes a call, before the voice channel")
RUN(run_stop_alert, amps_stopalert(a->to), "while it rings")
RUN(run_audit, amps_audit_order(a->to), "when idle, ringing or in a call")
RUN(run_called_address, amps_send_called_address(a->to), "in a call")
RUN(run_maintenance, amps_maintenance(a->to), "in a call")
RUN(run_power, amps_change_power_order(a->to, a->level), "ringing or in a call")
RUN(run_parameter_update, amps_param_update(a->to), "in a call")
RUN(run_serial_number, amps_serial_number_request(a->to), "in a call")
RUN(run_capability, amps_pci_query(a->to), "when idle or in a call")
RUN(run_local, amps_local_control(a->to, a->code), "in a call")
RUN(run_rescan, amps_rescan(a->to), "while it makes a call, before the voice channel")
RUN(run_silent_page, amps_silent_page(a->to), "when idle")
RUN(run_mwi, amps_mwi(a->to, a->count), "when idle, ringing or in a call")
RUN(run_disable_dtmf, amps_disable_dtmf(a->to), "in a call")

static int run_flash(void UNUSED *obj, const void *args, json_out_t UNUSED *result, char *why, size_t len)
{
	const order_args_t *a = args;
	const char *s;

	for (s = a->text; *s >= ' ' && *s <= '~'; s++)
		;
	if (*s || s == a->text) {
		snprintf(why, len, "text is 1 to 33 printable ASCII characters");
		return -EINVAL;
	}
	return order_result(amps_flash_with_info(a->to, a->text, a->presentation, a->screening), "ringing or in a call", why, len);
}

static int run_handoff(void UNUSED *obj, const void *args, json_out_t UNUSED *result, char *why, size_t len)
{
	const order_args_t *a = args;
	int rc;

	rc = amps_handoff(a->to, a->channel);
	if (rc == -CAUSE_INVALNUMBER) {
		snprintf(why, len, "the call is on channel %d", a->channel);
		return -EINVAL;
	}
	if (rc == -CAUSE_NOCHANNEL && a->channel) {
		snprintf(why, len, "channel %d is in use, or no voice channel of this program", a->channel);
		return -EBUSY;
	}
	return order_result(rc, "in a call", why, len);
}

static int run_retry(void UNUSED *obj, const void *args, json_out_t UNUSED *result, char *why, size_t len)
{
	const order_args_t *a = args;
	const char *s = a->positions;
	int positions[6], n = 0;
	char *end;
	long v;

	do {
		v = strtol(s, &end, 10);
		if (end == s || (*end && *end != ',') || v < 1 || v > 127 || n == 6) {
			snprintf(why, len, "positions are 1 to 6 numbers from 1 to 127, separated by commas");
			return -EINVAL;
		}
		positions[n++] = v;
		s = end + 1;
	} while (*end);
	return order_result(amps_directed_retry(a->to, positions, n, a->last), "while it makes a call, before the voice channel", why, len);
}

/* Charges: the digits in groups */
static int run_charge(int (*order)(const char *number, const char *digits), int groups, const char *when, const order_args_t *a, char *why, size_t len)
{
	const char *s = a->digits;
	size_t n;
	int i;

	for (i = 1; ; i++) {
		n = strspn(s, "0123456789");
		s += n;
		if (n < 1 || n > 4 || i > groups || (*s && *s != ',')) {
			snprintf(why, len, "digits are 1 to %d groups of 1 to 4 digits, separated by commas", groups);
			return -EINVAL;
		}
		if (!*s++)
			break;
	}
	return order_result(order(a->to, a->digits), when, why, len);
}

#define RUN_CHARGE(run_name, order, groups, when) \
static int run_name(void UNUSED *obj, const void *args, json_out_t UNUSED *result, char *why, size_t len) \
{ \
	return run_charge(order, groups, when, args, why, len); \
}

RUN_CHARGE(run_flash_rate, amps_flash_with_cri, 8, "in a call")
RUN_CHARGE(run_flash_total, amps_flash_with_tci, 4, "in a call")
RUN_CHARGE(run_alert_rate, amps_alert_with_cri, 8, "in a call")
RUN_CHARGE(run_alert_total, amps_alert_with_tci, 4, "in a call")

static int run_flash_test(void UNUSED *obj, const void *args, json_out_t UNUSED *result, char *why, size_t len)
{
	const order_args_t *a = args;

	if (amps_flash_test_set(a->delays) == 0)
		return 0;
	snprintf(why, len, "delays are up to 32 times of 0 to 60 s or \"off\", separated by commas");
	return -EINVAL;
}

static int run_burst(void UNUSED *obj, const void *args, json_out_t UNUSED *result, char *why, size_t len)
{
	const order_args_t *a = args;

	if (amps_flash_test_burst(a->to, a->seconds) == 0)
		return 0;
	snprintf(why, len, "only in a call, and with the flash test on (--flash-test or flash_test)");
	return -EBUSY;
}

/* what the actions cannot do without */
#define PHONE	{ "to", "[0-9]{10}" }
static const control_required_t phone_required[] = { PHONE, { NULL, NULL } };
static const control_required_t text_required[] = { PHONE, { "text", NULL }, { NULL, NULL } };
static const control_required_t positions_required[] = { PHONE, { "positions", "[0-9]{1,3}(,[0-9]{1,3}){0,5}" }, { NULL, NULL } };
static const control_required_t digits_required[] = { PHONE, { "digits", "[0-9]{1,4}(,[0-9]{1,4}){0,7}" }, { NULL, NULL } };
static const control_required_t delays_required[] = { { "delays", NULL }, { NULL, NULL } };

#define ACTION(action_name, table, function, action_help) \
	ACTION_OF(action_name, table, phone_required, function, action_help)
#define ACTION_OF(action_name, table, required_args, function, action_help) \
	{ .name = action_name, .args = table, .args_size = sizeof(order_args_t), .required = required_args, .run = function, .help = action_help }

static const control_action_t order_actions[] = {
	ACTION("alert", phone_args, run_alert, "a phone in a call rings"),
	ACTION("abbreviated_alert", phone_args, run_abbreviated_alert, "an idle phone gives a short tone"),
	ACTION("stop_alert", phone_args, run_stop_alert, "a phone that rings stops ringing, the call stays"),
	ACTION("release", phone_args, run_release, "end the call of a phone"),
	ACTION("reorder", phone_args, run_reorder, "refuse the call a phone makes: all circuits busy"),
	ACTION("intercept", phone_args, run_intercept, "refuse the call a phone makes: wrong number"),
	ACTION("audit", phone_args, run_audit, "ask whether a phone is there"),
	ACTION("power", power_args, run_power, "output power of a phone"),
	ACTION("handoff", handoff_args, run_handoff, "the call of a phone goes on on another voice channel"),
	ACTION_OF("retry", retry_args, positions_required, run_retry, "a phone that makes a call tries it on other control channels"),
	ACTION("rescan", phone_args, run_rescan, "the same, with the control channels of this network"),
	ACTION_OF("flash", flash_args, text_required, run_flash, "a text to a phone (flash with info)"),
	ACTION("called_address", phone_args, run_called_address, "a phone sends the digits dialled in its call; it answers within 10 s of a flash"),
	ACTION("maintenance", phone_args, run_maintenance, "a phone in a call waits for its user's answer, without ringing"),
	ACTION("silent_page", phone_args, run_silent_page, "try a voice channel with an idle phone: page, maintenance, release"),
	ACTION("serial_number", phone_args, run_serial_number, "a phone sends its serial number"),
	ACTION("capability", phone_args, run_capability, "a phone tells which protocols it has"),
	ACTION("parameter_update", phone_args, run_parameter_update, "a phone counts its call counter up"),
	ACTION("local", local_args, run_local, "an order defined by the maker of the phone"),
	{ .name = NULL }
};

static const control_action_t mwi_actions[] = {
	ACTION("set", mwi_args, run_mwi, "how many messages wait for a phone, at once or in its call"),
	{ .name = NULL }
};

static const control_action_t test_actions[] = {
	ACTION("disable_dtmf", phone_args, run_disable_dtmf, "a phone in a call sends no tones for its keys; part of authentication, which this network does not have"),
	ACTION_OF("flash_rate", digits_args, digits_required, run_flash_rate, "charging rate with a flash; how phones show it is not known"),
	ACTION_OF("flash_total", digits_args, digits_required, run_flash_total, "total charge with a flash"),
	ACTION_OF("alert_rate", digits_args, digits_required, run_alert_rate, "charging rate with an alert, the phone rings"),
	ACTION_OF("alert_total", digits_args, digits_required, run_alert_total, "total charge with an alert, the phone rings"),
	ACTION_OF("flash_test", flash_test_args, delays_required, run_flash_test, "when the dialled digits are asked for after a flash"),
	ACTION("order_burst", burst_args, run_burst, "audit orders without a gap"),
	{ .name = NULL }
};

typedef struct answer {
	const char	*from;
	const char	*order;
	char		value[80];
} answer_t;

#define FIELD(member, field_type, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(answer_t, member), .help = field_help }

static const control_field_t confirmed_fields[] = {
	{ .name = "to", .type = CONTROL_TEXT, .offset = offsetof(answer_t, from), .help = "the phone the order went to" },
	FIELD(order, CONTROL_TEXT, "the action it was sent with; mwi: mwi.set, disable_dtmf: test.disable_dtmf"),
	FIELD(value, CONTROL_STRING, "what the phone has told with it"),
	{ .name = NULL }
};

static const control_field_t failed_fields[] = {
	{ .name = "to", .type = CONTROL_TEXT, .offset = offsetof(answer_t, from), .help = "the phone the order went to" },
	FIELD(order, CONTROL_TEXT, "the action it was sent with; mwi: mwi.set, disable_dtmf: test.disable_dtmf"),
	FIELD(value, CONTROL_STRING, "why"),
	{ .name = NULL }
};

static const control_event_t order_events[] = {
	{ .name = "confirmed", .help = "a phone has answered an order; not all orders have an answer", .fields = confirmed_fields },
	{ .name = "failed", .help = "no answer in time to maintenance, handoff or silent_page", .fields = failed_fields },
	{ .name = NULL }
};

static char network_path[16], mwi_path[32], overhead_path[32], test_path[32];

static const control_component_t components[] = {
	{ .path = network_path, .help = "the network: orders to a phone", .actions = order_actions, .events = order_events },
	{ .path = mwi_path, .help = "message waiting", .actions = mwi_actions },
	{ .path = overhead_path, .help = "what every phone hears on the control channels", .settings = overhead_settings,
	  .cfg_size = sizeof(struct overhead_override), .get_cfg = overhead_get, .apply = overhead_apply, .options = overhead_options },
	{ .path = test_path, .help = "orders to try phones with, not in TIA/EIA-553-A or not for service", .actions = test_actions },
};

#define COMPONENTS	((int)(sizeof(components) / sizeof(components[0])))

void amps_control_confirmed(uint32_t min1, uint16_t min2, const char *order, const char *format, ...)
{
	answer_t answer = { .from = amps_min2number(min1, min2), .order = order };
	va_list args;

	va_start(args, format);
	vsnprintf(answer.value, sizeof(answer.value), format, args);
	va_end(args);
	control_event(&components[0], "confirmed", &answer);
}

void amps_control_failed(uint32_t min1, uint16_t min2, const char *order, const char *why)
{
	answer_t answer = { .from = amps_min2number(min1, min2), .order = order };

	snprintf(answer.value, sizeof(answer.value), "%s", why);
	control_event(&components[0], "failed", &answer);
}

int amps_control_add(const char *network)
{
	int i, rc = 0;

	snprintf(network_path, sizeof(network_path), "%s", network);
	snprintf(mwi_path, sizeof(mwi_path), "%s/mwi", network_path);
	snprintf(overhead_path, sizeof(overhead_path), "%s/overhead", network_path);
	snprintf(test_path, sizeof(test_path), "%s/test", network_path);
	for (i = 0; i < COMPONENTS && rc == 0; i++)
		rc = control_add(&components[i]);
	return rc;
}

void amps_control_remove(void)
{
	int i;

	for (i = 0; i < COMPONENTS; i++)
		control_remove(&components[i]);
}
