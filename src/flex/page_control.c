/* FLEX messages on the control socket: page, sysmsg, ers and the queue
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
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

#include <stdio.h>
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include "../libsample/sample.h"
#include "../libpagercharset/pager_charset.h"
#include "flex.h"
#include "scheduler.h"
#include "dsp.h"

#define FRAME_DURATION	1.875	/* s */
#define FRAMES_MAX	1920	/* 1 hour */

typedef struct page_args {
	char	to[512];
	int	type;
	char	text[4096], charset[64];
	int	priority, repeat;
	double	interval, delay;
	int	polarity, speed, phase, maildrop;
	int	blocking, display, header, statusinfo;
	int	sectype, sectag;
	int	msgnum, r;
	int	stype, ssource;
	int	itype, islot, iframe;
} page_args_t;

/* in the order of enum flex_msg_type */
static const char *const type_choices[] = { "auto", "tone", "numeric", "alpha", "hex", "instruction", "short", "secure", "special_num", "numbered_num", "numbered_special", NULL };
static const char *charset_choices[64];
static const char *const polarity_choices[] = { "default", "normal", "inverted", NULL };
static const char *const speed_choices[] = { "default", "1600", "3200", "3200-4fsk", "6400", NULL };
static const char *const phase_choices[] = { "default", "a", "b", "c", "d", NULL };
static const char *const display_choices[] = { "ltr", "rtl", NULL };
/* in the order of FLEX_SEC_ENC_*, FLEX_SMSG_TYPE_* and FLEX_INSTR_TYPE_* */
static const char *const sectype_choices[] = { "alpha", "binary", "regack", NULL };
static const char *const stype_choices[] = { "numeric", "source", "numbered", NULL };
static const char *const itype_choices[] = { "number", "tempaddr", "sysevent", NULL };

#define ARG(member)	.name = #member, .offset = offsetof(page_args_t, member)

static const setting_t page_args[] = {
	{ ARG(to), .type = SETTING_STRING, .max = 512, .help = "capcode, a number or as printed on the pager (3E007005031); several with spaces between them: a temporary group" },
	{ ARG(type), .type = SETTING_ENUM, .choices = type_choices, .help = "auto: by the text, tone without one" },
	{ ARG(text), .type = SETTING_STRING, .max = 4096, .help = "UTF-8, a control character also by its name as <LF>; hex digits for the types hex and secure binary" },
	{ ARG(charset), .type = SETTING_STRING, .max = 64, .choices = charset_choices, .help = "codepage of the text (--charset list), empty: that of the program" },
	{ ARG(priority), .type = SETTING_ENUM, .choices = page_priority_names, .help = "high: a priority address, before the others; FLEX has no other: default and low are normal" },
	{ ARG(repeat), .type = SETTING_INT, .def = -1, .min = -1, .max = 15, .range = SETTING_REFUSE, .help = "transmissions after the first one, with its number; -1: as the program (--retransmit)" },
	{ ARG(interval), .type = SETTING_DOUBLE, .min = 0, .max = FRAMES_MAX * FRAME_DURATION, .range = SETTING_REFUSE, .unit = "s", .help = "between transmissions, 0: as the program" },
	{ ARG(delay), .type = SETTING_DOUBLE, .def = -1, .min = -1, .max = FRAMES_MAX * FRAME_DURATION, .range = SETTING_REFUSE, .unit = "s", .help = "before the first one, -1: as the program" },
	{ ARG(polarity), .type = SETTING_ENUM, .choices = polarity_choices, .help = "default: that of the channel" },
	{ ARG(speed), .type = SETTING_ENUM, .choices = speed_choices, .unit = "bit/s", .help = "default: --speed or 1600" },
	{ ARG(phase), .type = SETTING_ENUM, .choices = phase_choices, .help = "default: that of the capcode" },
	{ ARG(maildrop), .type = SETTING_BOOL, .help = "to the mail drop of the pager, where a new message replaces the last one" },
	{ ARG(blocking), .type = SETTING_INT, .min = 0, .max = 16, .range = SETTING_REFUSE, .unit = "bit", .help = "type hex: length of a character, 0: as the program" },
	{ ARG(display), .type = SETTING_ENUM, .choices = display_choices, .help = "type hex: direction of the display" },
	{ ARG(header), .type = SETTING_BOOL, .help = "type hex: a header message, the data with its number follow" },
	{ ARG(statusinfo), .type = SETTING_BOOL, .help = "type hex: the first 8 bits tell the encoding" },
	{ ARG(sectype), .type = SETTING_ENUM, .choices = sectype_choices, .help = "type secure: characters, hex digits or registration acknowledgment" },
	{ ARG(sectag), .type = SETTING_INT, .def = -1, .min = -1, .max = 3, .range = SETTING_REFUSE, .help = "type secure: type for the pager, -1: from sectype" },
	{ ARG(msgnum), .type = SETTING_INT, .def = -1, .min = -1, .max = 63, .range = SETTING_REFUSE, .help = "numbered types: number of the message, -1: the next one of the pager" },
	{ ARG(r), .type = SETTING_INT, .def = -1, .min = -1, .max = 1, .range = SETTING_REFUSE, .help = "numbered types: retrieval flag, -1: 1 the first time, then 0" },
	{ ARG(stype), .type = SETTING_ENUM, .choices = stype_choices, .help = "type short: digits, source code or source code and message number" },
	{ ARG(ssource), .type = SETTING_INT, .max = 7, .range = SETTING_REFUSE, .help = "type short: source code" },
	{ ARG(itype), .type = SETTING_ENUM, .choices = itype_choices, .help = "type instruction: the text is its number, a temporary address (islot, iframe) or a system event (text: names of the events)" },
	{ ARG(islot), .type = SETTING_INT, .max = 15, .range = SETTING_REFUSE, .help = "itype tempaddr: temporary address" },
	{ ARG(iframe), .type = SETTING_INT, .max = 127, .range = SETTING_REFUSE, .help = "itype tempaddr: frame of the message" },
	{ .name = NULL }
};

/* at least one frame */
static int frames(double seconds)
{
	int n = (int)(seconds / FRAME_DURATION + 0.999);

	return (n < 1) ? 1 : n;
}

/* The options of a message from the arguments of page and check. 0, or -errno with the reason in why */
static int page_options(const page_args_t *a, flex_page_opts_t *o, char *why, size_t len)
{
	const flex_t *flex = (flex_t *)sender_head;
	flex_page_opts_t opts;

	flex_page_defaults(&opts);
	if (a->charset[0]) {
		opts.kanji = flex_kanji_key(a->charset);
		opts.charset = opts.kanji ? &pager_charset_flex_generic_generic_ascii : pager_charset_lookup("flex", a->charset);
		if (!opts.charset) {
			snprintf(why, len, "'%s' is not a FLEX codepage", a->charset);
			return -EINVAL;
		}
	}
	if (flex && !flex->network_mode && (a->repeat > 0 || a->interval > 0.0 || a->delay > 0.0)) {
		snprintf(why, len, "repeat, interval and delay only with --network");
		return -ENOTSUP;
	}
	opts.priority = (a->priority == PAGE_PRIORITY_HIGH);
	if (a->repeat >= 0)
		opts.retransmit = a->repeat;
	if (a->interval > 0.0)
		opts.retransmit_interval = frames(a->interval);
	if (a->delay >= 0.0)
		opts.send_delay = (a->delay > 0.0) ? frames(a->delay) : 0;
	if (a->polarity)
		opts.polarity = (a->polarity == 1) ? 1.0 : -1.0;
	if (a->speed) {
		opts.speed = (a->speed == 1) ? 1600 : (a->speed == 4) ? 6400 : 3200;
		opts.modulation_type = (a->speed >= 3) ? FLEX_MOD_4FSK : FLEX_MOD_2FSK;
	}
	opts.phase = a->phase - 1;
	opts.mail_drop = a->maildrop;
	if (a->blocking)
		opts.blocking_length = a->blocking % 16;	/* 0: 16 bits */
	opts.hex_display_rtl = a->display;
	opts.hex_header_msg = a->header;
	opts.hex_status_info = a->statusinfo;
	opts.secure_encoding = a->sectype;
	/* t1 t0: 00 for characters, 10 for binary data */
	opts.secure_subtype = (a->sectag >= 0) ? a->sectag : (a->sectype == FLEX_SEC_ENC_BINARY) ? 2 : 0;
	opts.numbered_msgnum = a->msgnum;
	opts.numbered_r = opts.short_msg_r = a->r;
	opts.short_msg_type = a->stype;
	opts.short_msg_source = a->ssource;
	opts.instr_type = a->itype - 1;
	opts.instr_slot = a->islot;
	opts.instr_frame = a->iframe;
	*o = opts;
	return 0;
}

static int run_page(void __attribute__((unused)) *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	const page_args_t *a = args;
	char text[sizeof(a->text)];
	flex_page_opts_t opts;
	int length, rc;

	rc = page_options(a, &opts, why, len);
	if (rc < 0)
		return rc;
	length = flex_scan_message(a->text, strlen(a->text), text, sizeof(text));
	if (strchr(a->to, ' '))
		rc = flex_page_group(a->to, a->type ? type_choices[a->type] : length ? "alpha" : "tone", &opts, text, length, why, len);
	else
		rc = flex_page(a->to, type_choices[a->type], &opts, text, length, why, len);
	if (rc < 0)
		return rc;
	json_integer(result, "msg", rc);
	return 0;
}

static const control_field_t check_result[] = {
	{ .name = "ok", .type = CONTROL_BOOL, .help = "page would not refuse the arguments; the queue is not looked at, so a full queue can still refuse it at send time; a temporary group (spaces in to) is not checked" },
	{ .name = "reason", .type = CONTROL_STRING, .help = "why page refuses it, empty when ok" },
	{ .name = "address", .type = CONTROL_STRING, .help = "capcode as the queue shows it" },
	{ .name = "address_rx", .type = CONTROL_STRING, .help = "as a received message shows it" },
	{ .name = "type", .type = CONTROL_STRING, .help = "after auto; hex for Kanji" },
	{ .name = "charset", .type = CONTROL_STRING, .help = "codepage of an alpha text or of Kanji, empty otherwise" },
	{ .name = "status", .type = CONTROL_STRING, .help = "ok; invalid: page refuses the arguments, see reason; unsupported: check does not preview it (a temporary group), page may still accept it" },
	{ .name = "length", .type = CONTROL_INT, .help = "length of the payload as it is sent, in the unit of length_unit" },
	{ .name = "length_unit", .type = CONTROL_STRING, .help = "bytes, or hex_digits (4 bits each) for the types hex and secure with sectype binary, and for Kanji" },
	{ .name = "codes_hex", .type = CONTROL_STRING, .help = "the payload of an alpha message in the codes of the codepage; for the type hex its digits as they are" },
	{ .name = "speed", .type = CONTROL_INT, .unit = "bit/s", .help = "of the message" },
	{ .name = "polarity", .type = CONTROL_STRING, .help = "normal or inverted" },
	{ .name = NULL }
};

static void check_refused(json_out_t *result, const char *status, const char *why)
{
	json_bool(result, "ok", 0);
	json_string(result, "reason", why);
	json_string(result, "status", status);
}

/* What page does with these arguments up to the queue: nothing is queued, numbered or sent. A refusal is a result. */
static int run_check(void __attribute__((unused)) *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	const page_args_t *a = args;
	char text[sizeof(a->text)], buf[sizeof(a->text) * 4 + 17], address[32], charset[200] = "";
	static char codes[sizeof(a->text) * 8 + 40];
	flex_page_prepared_t p;
	flex_page_opts_t opts;
	int length, i, kanji;

	if (page_options(a, &opts, why, len) < 0) {
		check_refused(result, "invalid", why);
		return 0;
	}
	if (strchr(a->to, ' ')) {
		check_refused(result, "unsupported", "a temporary group is not checked: page it to see what it does");
		return 0;
	}
	length = flex_scan_message(a->text, strlen(a->text), text, sizeof(text));
	if (flex_page_prepare(a->to, type_choices[a->type], &opts, text, length, buf, sizeof(buf), &p, why, len) < 0) {
		check_refused(result, "invalid", why);
		return 0;
	}
	kanji = opts.kanji && p.msg_type == FLEX_MSG_TYPE_HEX && a->type != FLEX_MSG_TYPE_HEX;
	codes[0] = '\0';
	if (kanji) {
		snprintf(charset, sizeof(charset), "generic-generic-kanji");
		snprintf(codes, sizeof(codes), "%.*s", p.length, buf);
	} else if (p.msg_type == FLEX_MSG_TYPE_HEX) {
		snprintf(codes, sizeof(codes), "%.*s", p.length, buf);
	} else if (p.msg_type == FLEX_MSG_TYPE_ALPHA) {
		snprintf(charset, sizeof(charset), "%s-%s-%s", opts.charset->vendor, opts.charset->model, opts.charset->charset);
		for (i = 0; i < p.length; i++)
			sprintf(codes + 2 * i, "%02x", (unsigned char)buf[i]);
	}
	json_bool(result, "ok", 1);
	json_string(result, "reason", "");
	snprintf(address, sizeof(address), "%llu", (unsigned long long)p.capcode);
	json_string(result, "address", address);
	snprintf(address, sizeof(address), "%09llu", (unsigned long long)p.capcode);
	json_string(result, "address_rx", address);
	json_string(result, "type", type_choices[p.msg_type]);
	json_string(result, "charset", charset);
	json_string(result, "status", "ok");
	json_integer(result, "length", p.length);
	/* a registration acknowledgment is one byte, its operation code, whatever the sectype */
	json_string(result, "length_unit", (p.msg_type == FLEX_MSG_TYPE_HEX
	    || (p.msg_type == FLEX_MSG_TYPE_SECURE && opts.secure_encoding == FLEX_SEC_ENC_BINARY)) ? "hex_digits" : "bytes");
	json_string(result, "codes_hex", codes);
	json_integer(result, "speed", opts.speed);
	json_string(result, "polarity", (opts.polarity < 0) ? "inverted" : "normal");
	return 0;
}

typedef struct sysmsg_args {
	int	to, type, method;
	char	text[4096];
} sysmsg_args_t;

static const char *const audience_choices[] = { "all", "home", "roaming", "ssid", "time", "ssidchange", "sysevent", NULL };
static const int audience_code[] = {
	FLEX_OPER_MSG_ALL_PAGERS, FLEX_OPER_MSG_HOME, FLEX_OPER_MSG_ROAMING, FLEX_OPER_MSG_SSID,
	FLEX_OPER_MSG_TIME, FLEX_OPER_MSG_SSID_CHANGE, FLEX_OPER_MSG_SYS_EVENT
};
static const char *const systype_choices[] = { "alpha", "numeric", "special_num", "hex", NULL };
static const enum flex_msg_type systype[] = {
	FLEX_MSG_TYPE_ALPHA, FLEX_MSG_TYPE_NUMERIC, FLEX_MSG_TYPE_SPECIAL_NUM, FLEX_MSG_TYPE_HEX
};
static const char *const method_choices[] = { "a", "b", "c", NULL };

#define SYSARG(member)	.name = #member, .offset = offsetof(sysmsg_args_t, member)

static const setting_t sysmsg_args[] = {
	{ SYSARG(to), .type = SETTING_ENUM, .choices = audience_choices, .help = "which pagers, or what the message is about" },
	{ SYSARG(type), .type = SETTING_ENUM, .choices = systype_choices },
	{ SYSARG(method), .type = SETTING_ENUM, .choices = method_choices, .def = 1, .help = "announced by a: the block information word, c: the operator messaging address, b: both" },
	{ SYSARG(text), .type = SETTING_STRING, .max = 4096, .help = "ASCII, a control character also by its name as <LF>" },
	{ .name = NULL }
};

static int run_sysmsg(void __attribute__((unused)) *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	const sysmsg_args_t *a = args;
	char text[sizeof(a->text)];
	int rc;

	rc = flex_page_system(audience_code[a->to], systype[a->type], 'a' + a->method, text, flex_scan_message(a->text, strlen(a->text), text, sizeof(text)), why, len);
	if (rc < 0)
		return rc;
	json_integer(result, "msg", rc);
	return 0;
}

static int run_ers(void __attribute__((unused)) *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	flex_t *flex = (flex_t *)sender_head;

	if (!flex || !flex->tx) {
		snprintf(why, len, "the transmitter is not enabled");
		return -ENODEV;
	}
	flex_trigger_ers(flex);
	return 0;
}

typedef struct network_args {
	int	collapse, transmissions, td_collapse, speed;
} network_args_t;

static const char *const td_collapse_choices[] = { "unchanged", "system", "5", "6", "7", NULL };
static const char *const network_speed_choices[] = { "unchanged", "any", "1600", "3200", "3200-4fsk", "6400", NULL };

#define NETARG(member)	.name = #member, .offset = offsetof(network_args_t, member)

static const setting_t network_args[] = {
	{ NETARG(collapse), .type = SETTING_INT, .def = -1, .min = -1, .max = 7, .range = SETTING_REFUSE, .help = "collapse value of the system: the pagers listen in one frame of 2 to the power of it; -1: unchanged" },
	{ NETARG(transmissions), .type = SETTING_INT, .def = -1, .min = -1, .max = 4, .range = SETTING_REFUSE, .help = "times each message is sent, 1 to 4; -1: unchanged" },
	{ NETARG(td_collapse), .type = SETTING_ENUM, .choices = td_collapse_choices, .help = "collapse value with multiple transmission; system: that of the system" },
	{ NETARG(speed), .type = SETTING_ENUM, .choices = network_speed_choices, .unit = "bit/s", .help = "of all messages; any: each message has its own, with a single transmission" },
	{ .name = NULL }
};

static int network_change(const network_args_t *a, json_out_t *result, char *why, size_t len)
{
	flex_t *flex = (flex_t *)sender_head;
	flex_network_params_t params;
	int rc;

	if (!flex || !flex->tx) {
		snprintf(why, len, "the transmitter is not enabled");
		return -ENODEV;
	}
	flex_scheduler_network_params(flex, &params);
	if (a->collapse >= 0)
		params.collapse = a->collapse;
	if (a->transmissions >= 0)
		params.num_transmissions = a->transmissions;
	if (a->td_collapse)
		params.td_collapse = (a->td_collapse == 1) ? -1 : a->td_collapse + 3;
	if (a->speed == 1) {
		params.speed = -1;
		params.mod_type = FLEX_MOD_2FSK;
	} else if (a->speed) {
		params.speed = (a->speed == 2) ? 1600 : (a->speed == 5) ? 6400 : 3200;
		params.mod_type = (a->speed >= 4) ? FLEX_MOD_4FSK : FLEX_MOD_2FSK;
	} else if (params.num_transmissions > 1 && params.speed < 0) {
		/* as at the start of the program */
		params.speed = 1600;
		params.mod_type = FLEX_MOD_2FSK;
	}
	rc = flex_scheduler_change_request(flex, &params, why, len);
	if (rc < 0)
		return rc;
	if (result)
		json_integer(result, "idle_frames", flex_scheduler_repeat_unit(flex));
	return 0;
}

static int run_network_change(void __attribute__((unused)) *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	return network_change(args, result, why, len);
}

static char *list_why;
static size_t list_why_len;

static void list_notice(const char *text)
{
	snprintf(list_why, list_why_len, "%s", text);
}

int flex_network_change(const char *list, char *why, size_t len)
{
	network_args_t args;
	char buf[256];
	size_t i;

	if (strlen(list) >= sizeof(buf)) {
		snprintf(why, len, "too many values");
		return -EINVAL;
	}
	for (i = 0; i <= strlen(list); i++)
		buf[i] = (list[i] == ' ') ? ',' : list[i];
	settings_defaults(network_args, &args);
	list_why = why;
	list_why_len = len;
	why[0] = '\0';
	if (settings_parse_list(network_args, &args, buf, list_notice) < 0) {
		if (!why[0])
			snprintf(why, len, "a value is not valid");
		return -EINVAL;
	}
	return network_change(&args, NULL, why, len);
}

static const char *const modulation_choices[] = { "2fsk", "4fsk", NULL };

static const control_field_t network_fields[] = {
	{ .name = "collapse", .type = CONTROL_INT, .offset = offsetof(flex_network_params_t, collapse) },
	{ .name = "transmissions", .type = CONTROL_INT, .offset = offsetof(flex_network_params_t, num_transmissions) },
	{ .name = "td_collapse", .type = CONTROL_INT, .offset = offsetof(flex_network_params_t, td_collapse), .help = "-1: that of the system" },
	{ .name = "speed", .type = CONTROL_INT, .offset = offsetof(flex_network_params_t, speed), .unit = "bit/s", .help = "-1: each message has its own" },
	{ .name = "modulation", .type = CONTROL_ENUM, .offset = offsetof(flex_network_params_t, mod_type), .choices = modulation_choices, .help = "with a speed" },
	{ .name = NULL }
};

static const control_event_t network_events[] = {
	{ .name = "network_changed", .help = "the values asked for with network_change are sent from now on", .fields = network_fields },
	{ .name = NULL }
};

static void get_page(const void *obj, page_info_t *info)
{
	const flex_msg_t *msg = obj, *state = flex_msg_state(msg);
	const flex_t *flex = msg->flex;

	if (msg->temp_delivery_slot >= 0)
		snprintf(info->address, sizeof(info->address), "tempgroup of %d",
			 flex->tx_pol[(msg->polarity < 0) ? FLEX_POL_INVERTED : FLEX_POL_NORMAL].tx_temp[msg->temp_delivery_slot].count);
	else
		snprintf(info->address, sizeof(info->address), "%llu", (unsigned long long)msg->capcode);
	snprintf(info->type, sizeof(info->type), "%s", type_choices[msg->msg_type]);
	info->state = flex_msg_under_way(msg) ? PAGE_SENDING : PAGE_WAITING;
	info->repeat = flex->network_mode ? msg->retransmit_max : 0;
	if (!state)
		return;
	info->sent = state->retransmit_count;
	if (flex->network_mode && state->next_send_frame > flex->sched_last_number)
		info->due = (state->next_send_frame - flex->sched_last_number) * FRAME_DURATION;
}

static int cancel_page(void *obj, char *why, size_t len)
{
	flex_msg_t *msg = obj;

	if (msg->temp_delivery_slot >= 0) {
		snprintf(why, len, "the members of the group are told to receive it");
		return -EBUSY;
	}
	if (flex_msg_under_way(msg)) {
		snprintf(why, len, "it is being sent");
		return -EBUSY;
	}
	flex_msg_cancel(msg);
	return 0;
}

static void complete_choices(void)
{
	int n;

	pager_charset_names("flex", charset_choices, sizeof(charset_choices) / sizeof(charset_choices[0]) - 1);
	for (n = 0; charset_choices[n] && !flex_kanji_key(charset_choices[n]); n++)
		;
	charset_choices[n] = "generic-generic-kanji";
}

static const control_required_t page_required[] = { { "to", NULL }, { NULL, NULL } };

static const control_field_t network_change_result[] = {
	{ .name = "idle_frames", .type = CONTROL_INT, .help = "frames without messages before the new values are sent" },
	{ .name = NULL }
};

static const control_action_t page_actions[] = {
	{ .name = "page", .help = "send a message", .args = page_args, .args_size = sizeof(page_args_t), .required = page_required, .result = page_result, .run = run_page },
	{ .name = "check", .help = "what page would do with these arguments, without queueing or sending; one capcode only", .args = page_args, .args_size = sizeof(page_args_t), .required = page_required, .result = check_result, .run = run_check },
	{ .name = "sysmsg", .help = "send a system message to all pagers of a kind", .args = sysmsg_args, .args_size = sizeof(sysmsg_args_t), .result = page_result, .run = run_sysmsg },
	{ .name = "ers", .help = "send the pattern on which pagers synchronize again", .run = run_ers },
	{ .name = "network_change", .help = "other parameters of the network (--network): the messages under way are completed, then frames without messages follow for one repeat unit, then the new values are sent; messages wait meanwhile", .args = network_args, .args_size = sizeof(network_args_t), .result = network_change_result, .run = run_network_change },
	{ .name = NULL }
};

typedef struct queue_cfg {
	int	size;
} queue_cfg_t;

static const setting_t queue_settings[] = {
	{ .name = "size", .type = SETTING_INT, .offset = offsetof(queue_cfg_t, size), .def = FLEX_MSG_QUEUE_DEFAULT,
	  .min = FLEX_MSG_QUEUE_LOWEST, .max = FLEX_MSG_QUEUE_HIGHEST, .range = SETTING_REFUSE, .unit = "messages",
	  .help = "messages that may wait in the queue of each polarity; with more than that waiting, new ones are refused until the queue is shorter" },
	{ .name = NULL }
};

static const control_option_t queue_options[] = {
	{ "size", "queue-size", NULL, NULL, NULL },
	{ NULL, NULL, NULL, NULL, NULL }
};

static void queue_get_cfg(void __attribute__((unused)) *obj, void *cfg)
{
	((queue_cfg_t *)cfg)->size = flex_queue_size;
}

static int queue_apply(void __attribute__((unused)) *obj, const void *cfg, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	flex_queue_size = ((const queue_cfg_t *)cfg)->size;
	return 0;
}

const pages_ops_t flex_pages = {
	.actions = page_actions, .open = complete_choices, .get = get_page, .cancel = cancel_page, .counts_due = 1,
	.settings = queue_settings, .cfg_size = sizeof(queue_cfg_t), .get_cfg = queue_get_cfg, .apply = queue_apply, .options = queue_options,
	.events = network_events,
};
