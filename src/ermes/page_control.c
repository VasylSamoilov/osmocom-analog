/* ERMES messages from the control socket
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
#include "../libmobile/sender.h"
#include "queue.h"
#include "scheduler.h"

typedef struct page_args {
	char	to[512];
	int	type;
	char	text[4096], charset[64];
	int	priority, repeat;
	double	interval, delay;
	char	at[16];
	int	urgent, alert, submessage, cycle, ssn, last;
	char	opid[16];
} page_args_t;

static const char *const type_choices[] = { "auto", "tone", "numeric", "alpha", "transparent", "numeric2", "alpha2", "lastnum", "remote", NULL };
/* ERMES_PRIORITY_* of enum page_priority, 0: not given */
static const int priority_values[] = { 0, ERMES_PRIORITY_LOW, ERMES_PRIORITY_NORMAL, ERMES_PRIORITY_HIGH };
static const char *charset_choices[64];

#define ARG(member)	.name = #member, .offset = offsetof(page_args_t, member)

static const setting_t page_args[] = {
	{ ARG(to), .type = SETTING_STRING, .max = 512, .help = "local address (decimal or 0x hex), nec-<label code>, or tempgroup:<address> <address> ..." },
	{ ARG(type), .type = SETTING_ENUM, .choices = type_choices, .help = "auto: the default type, or alpha when that is tone and there is a text; numeric2, alpha2: of edition 2; lastnum: the latest message number again; remote: remote programming" },
	{ ARG(text), .type = SETTING_STRING, .max = 4096, .help = "UTF-8, a code also as <0xNN>; empty: the default text" },
	{ ARG(charset), .type = SETTING_STRING, .max = 64, .choices = charset_choices, .help = "codepage of the text (--charset list), empty: that of the program" },
	{ ARG(priority), .type = SETTING_ENUM, .choices = page_priority_names, .help = "default: the receiver's in the book" },
	{ ARG(repeat), .type = SETTING_INT, .min = 0, .max = ERMES_RETRANSMIT_MAX, .range = SETTING_REFUSE, .help = "transmissions after the first one, with its number" },
	{ ARG(interval), .type = SETTING_DOUBLE, .min = 0, .max = ERMES_RETRANSMIT_WINDOW_MAX_S, .range = SETTING_REFUSE, .unit = "s", .help = "between transmissions, 0: spread over 300 s" },
	{ ARG(delay), .type = SETTING_DOUBLE, .min = 0, .max = 86400 * 7, .range = SETTING_REFUSE, .unit = "s", .help = "before the first one" },
	{ ARG(at), .type = SETTING_STRING, .max = 16, .help = "not before this time of the network clock, HH:MM or HH:MM:SS" },
	{ ARG(urgent), .type = SETTING_BOOL, .help = "urgent message indication" },
	{ ARG(alert), .type = SETTING_INT, .def = -1, .min = -1, .max = 7, .range = SETTING_REFUSE, .help = "alert signal, -1: the receiver's in the book" },
	{ ARG(submessage), .type = SETTING_INT, .def = -1, .min = -1, .max = ERMES_SUBMESSAGE_MAX, .range = SETTING_REFUSE, .help = "characters of a part of a long message, 0: in one piece, -1: as the program" },
	{ ARG(cycle), .type = SETTING_INT, .def = -1, .min = -1, .max = 59, .range = SETTING_REFUSE, .help = "only in this cycle, -1: in any" },
	{ ARG(ssn), .type = SETTING_INT, .def = -1, .min = -1, .max = 4, .range = SETTING_REFUSE, .help = "only in this subsequence, -1: in any" },
	{ ARG(last), .type = SETTING_BOOL, .help = "the last message of its batch" },
	{ ARG(opid), .type = SETTING_STRING, .max = 16, .help = "home operator of a visiting receiver, zone-country-operator" },
	{ .name = NULL }
};

/* An argument with the syntax of the option of a FIFO line */
static int text_option(const char *key, const char *value, ermes_page_opts_t *opts, char *why, size_t len)
{
	char option[96];

	if (!value[0])
		return 0;
	if (strchr(value, ' ')) {
		snprintf(why, len, "%s '%s' has a space", key, value);
		return -EINVAL;
	}
	snprintf(option, sizeof(option), "%s=%s", key, value);
	if (ermes_parse_page_opts(option, opts) < 0) {
		snprintf(why, len, "%s", ermes_refused());
		return -EINVAL;
	}
	return 0;
}

static double network_time(void)
{
	return ermes_system_time() + ermes_clock_offset;
}

static int run_page(void __attribute__((unused)) *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	const page_args_t *a = args;
	ermes_page_opts_t opts = ermes_default_opts;
	int rc;

	if (a->delay > 0.0 && a->at[0]) {
		snprintf(why, len, "either delay or at");
		return -EINVAL;
	}
	if (text_option("charset", a->charset, &opts, why, len) < 0
	 || text_option("at", a->at, &opts, why, len) < 0
	 || text_option("opid", a->opid, &opts, why, len) < 0)
		return -EINVAL;
	if (a->delay > 0.0)
		opts.at = network_time() + a->delay;
	if (a->priority) {
		opts.priority = priority_values[a->priority];
		opts.priority_given = 1;
	}
	if (a->alert >= 0) {
		opts.alert = a->alert;
		opts.alert_given = 1;
	}
	if (a->submessage >= 0) {
		opts.submessage = a->submessage;
		opts.submessage_given = 1;
	}
	if (a->repeat) {
		opts.retransmit = a->repeat;
		if (a->interval > 0.0) {
			double window = a->interval * a->repeat;

			if (window < 1.0 || window > ERMES_RETRANSMIT_WINDOW_MAX_S) {
				snprintf(why, len, "the transmissions take %.1f s, not 1..%d s", window, ERMES_RETRANSMIT_WINDOW_MAX_S);
				return -ERANGE;
			}
			opts.retransmit_window = (int)(window + 0.5);
		}
	}
	if (a->urgent)
		opts.urgent = 1;
	if (a->last)
		opts.last = 1;
	opts.cycle = a->cycle;
	opts.ssn = a->ssn;
	if (!a->type && a->text[0] && opts.category == ERMES_CAT_TONE)
		opts.category = ERMES_CAT_ALPHA;
	rc = ermes_page(a->to, a->type ? type_choices[a->type] : NULL, &opts, a->text[0] ? a->text : NULL);
	if (rc < 0) {
		snprintf(why, len, "%s", ermes_refused());
		return -EINVAL;
	}
	json_integer(result, "msg", rc);
	return 0;
}

/* A group call has its common temporary address, or the first part of a long message is sent */
static int under_way(const ermes_msg_t *m)
{
	return (m->group && m->group->ctap >= 0) || m->long_sent;
}

static void get_page(const void *obj, page_info_t *info)
{
	const ermes_msg_t *m = obj;
	double due = (m->sent && !m->long_total) ? m->next_time : m->at;

	if (m->group)
		snprintf(info->address, sizeof(info->address), "tempgroup of %d", m->group->num);
	else
		snprintf(info->address, sizeof(info->address), "%07u", m->page.local_address);
	snprintf(info->type, sizeof(info->type), "%s", m->page.last_number ? "lastnum" : m->page.remote.ain ? "remote" : ermes_type_name(m->page.category, m->page.ed2));
	info->state = under_way(m) ? PAGE_SENDING : PAGE_WAITING;
	info->sent = m->sent;
	info->repeat = m->long_total ? (m->long_total + m->long_part - 1) / m->long_part - 1 : m->retransmit_total;
	info->due = (due > network_time()) ? due - network_time() : 0.0;
}

static int cancel_page(void *obj, char *why, size_t len)
{
	ermes_msg_t *m = obj;

	if (under_way(m)) {
		snprintf(why, len, "it is being sent");
		return -EBUSY;
	}
	ermes_queue_remove(&ermes_queue, m);
	return 0;
}

static const control_required_t page_required[] = { { "to", NULL }, { NULL, NULL } };

static const control_action_t page_actions[] = {
	{ .name = "page", .help = "send a message", .args = page_args, .args_size = sizeof(page_args_t), .required = page_required, .result = page_result, .run = run_page },
	{ .name = NULL }
};

static void complete_choices(void)
{
	pager_charset_names("ermes", charset_choices, sizeof(charset_choices) / sizeof(charset_choices[0]));
}

const pages_ops_t ermes_pages = { .actions = page_actions, .open = complete_choices, .get = get_page, .cancel = cancel_page, .counts_due = 1 };
