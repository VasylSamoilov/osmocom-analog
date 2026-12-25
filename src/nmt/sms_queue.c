/* Short messages to phones (sms_queue.h) */

#include <stdio.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>
#include <time.h>
#include <osmocom/core/timer_compat.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libtime/get_time.h"
#include "../libmobile/cause.h"
#include "../libpagercharset/pager_charset.h"
#include "nmt.h"
#include "transaction.h"
#include "sms_queue.h"

#define SMS_MAX_CODES	160	/* of one message (Annex 24 2.2.3.13) */
#define SMS_MAX_FROM	20	/* digits (Annex 24 2.1.2.5) */
#define BUSY_INTERVAL	5.0	/* s, the phone is in a call or gets another message */
#define CAUSE_MEMORY	22	/* RP cause: memory capacity exceeded */

typedef struct sms_status {
	unsigned long	delivered, failed, expired, received;
	int		last_cause;
	char		from[34], to[34], text[1536];
} sms_status_t;

static nmt_sms_t *messages;
static pages_t queue;
static sms_status_t status;

static void tell(const char *event, const nmt_sms_t *sms);

static double now(void)
{
	struct timespec ts;

	osmo_clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void wait_for(nmt_sms_t *sms, double seconds)
{
	sms->due = now() + seconds;
	sms->due_at = get_time() + seconds;
	osmo_timer_schedule(&sms->timer, (int)seconds, (int)((seconds - (int)seconds) * 1e6));
}

static void forget(nmt_sms_t *sms)
{
	nmt_sms_t **link;

	osmo_timer_del(&sms->timer);
	if (sms->trans)
		sms->trans->sms = NULL;
	for (link = &messages; *link && *link != sms; link = &(*link)->next)
		;
	if (*link)
		*link = sms->next;
	pages_remove(&sms->page);
	free(sms);
}

/* 0, or the negative cause why the phone cannot be called now */
static int try(nmt_sms_t *sms)
{
	const nmt_sms_t *other;
	int rc;

	for (other = messages; other && other != sms; other = other->next) {
		if (!strcmp(other->to, sms->to))
			return -CAUSE_BUSY;
	}
	sms->reported = sms->delivered = sms->cause = 0;
	rc = nmt_sms_page(sms);
	if (rc == 0)
		sms->tries++;
	return rc;
}

/* Wait for the next try, the last one is when the message expires */
static void again(nmt_sms_t *sms, double seconds)
{
	double left = sms->expires - now();

	if (left < 0.001) {
		LOGP(DNMT, LOGL_NOTICE, "SMS to '%s' is not delivered after %d tries, giving up.\n", sms->to, sms->tries);
		status.expired++;
		tell("expired", sms);
		forget(sms);
		return;
	}
	wait_for(sms, (seconds < left) ? seconds : left);
}

static void timeout(void *data)
{
	nmt_sms_t *sms = data;
	int rc;

	rc = try(sms);
	if (rc < 0)
		again(sms, (rc == -CAUSE_BUSY) ? BUSY_INTERVAL : sms->interval);
}

int nmt_sms_add(const char *to, const char *from, enum number_type from_type, const char *text, int len, const char *shown,
		double keep, double interval, char *why, size_t size)
{
	nmt_sms_t *sms, **link;
	int rc, i, digits = 0;

	if (strlen(to) != 7 || strspn(to, "0123456789") != 7) {
		snprintf(why, size, "'%s' is not the number of a phone, 7 digits", to);
		return -EINVAL;
	}
	for (i = 0; from[i]; i++)
		digits += (isdigit((unsigned char)from[i]) || strchr("*#+", from[i])) ? 1 : 0;
	if (digits > SMS_MAX_FROM) {
		snprintf(why, size, "the number of the sender has %d digits, %d are possible", digits, SMS_MAX_FROM);
		return -EINVAL;
	}
	if (len > SMS_MAX_CODES) {
		snprintf(why, size, "the text has %d characters, %d are possible", len, SMS_MAX_CODES);
		return -EINVAL;
	}
	sms = calloc(1, sizeof(*sms));
	if (!sms) {
		snprintf(why, size, "out of memory");
		return -ENOMEM;
	}
	snprintf(sms->to, sizeof(sms->to), "%s", to);
	snprintf(sms->from, sizeof(sms->from), "%s", from);
	sms->from_type = from_type;
	memcpy(sms->text, text, len);
	sms->len = len;
	sms->interval = interval;
	sms->expires = now() + keep;
	osmo_timer_setup(&sms->timer, timeout, sms);
	for (link = &messages; *link; link = &(*link)->next)
		;
	*link = sms;

	rc = try(sms);
	if (rc < 0 && keep <= 0.0) {
		snprintf(why, size, "%s", (rc == -CAUSE_BUSY) ? "the phone is in a call or gets another message" : "no channel is free");
		forget(sms);
		return (rc == -CAUSE_BUSY) ? -EBUSY : -EAGAIN;
	}
	pages_queue_add(&queue, &sms->page, sms);
	pages_text(&sms->page, shown, -1);
	i = sms->page.id;
	if (rc < 0)
		again(sms, (rc == -CAUSE_BUSY) ? BUSY_INTERVAL : interval);
	return i;
}

int nmt_sms_encode(const char *message, char *text, int size, int strict, char *why, size_t len)
{
	const char *s = message, *next;
	int n = 0, code, skip;

	while (*s) {
		if (n > size - 2) {
			if (strict) {
				snprintf(why, len, "the text is too long");
				return -EINVAL;
			}
			break;
		}
		next = s;
		if (s[0] == '<' && s[1] == '0' && (s[2] == 'x' || s[2] == 'X')
		 && isxdigit((unsigned char)s[3]) && isxdigit((unsigned char)s[4]) && s[5] == '>') {
			text[n++] = (uint8_t)strtol(s + 1, NULL, 16);
			s += 6;
			continue;
		}
		code = pager_charset_encode(nmt_sms_charset, &next);
		if (code >= 0) {
			text[n++] = (uint8_t)code;
			s = next;
			continue;
		}
		/* ASCII that the codepage does not have: the GSM code or codes of it ('[' is 1Bh 3Ch) */
		if ((uint8_t)*s < 0x80 && *s != '`') {
			n += sms_ascii_to_gsm((uint8_t)*s++, (uint8_t *)text + n);
			continue;
		}
		skip = 1;
		while ((s[skip] & 0xc0) == 0x80)
			skip++;
		if (strict) {
			snprintf(why, len, "'%.*s' has no code in codepage %s-%s-%s", skip, s,
				 nmt_sms_charset->vendor, nmt_sms_charset->model, nmt_sms_charset->charset);
			return -EINVAL;
		}
		LOGP(DNMT, LOGL_NOTICE, "SMS character '%.*s' has no code in codepage %s-%s-%s, sending '?'\n",
			skip, s, nmt_sms_charset->vendor, nmt_sms_charset->model, nmt_sms_charset->charset);
		text[n++] = '?';
		s += skip;
	}
	return n;
}

void nmt_sms_report(nmt_sms_t *sms, int error, uint8_t cause)
{
	sms->reported = 1;
	sms->delivered = !error;
	sms->cause = cause;
	if (error)
		status.last_cause = cause;
}

void nmt_sms_ended(nmt_sms_t *sms)
{
	char to[8];

	sms->trans = NULL;
	memcpy(to, sms->to, sizeof(to));
	if (sms->reported && sms->delivered) {
		status.delivered++;
		tell("confirmed", sms);
		pages_sent(&sms->page);
		forget(sms);
		/* the next one */
		nmt_sms_heard(to, 0);
		return;
	}
	sms->memory_full = sms->reported && sms->cause == CAUSE_MEMORY;
	if (sms->reported && !sms->memory_full) {
		LOGP(DNMT, LOGL_NOTICE, "SMS to '%s' is refused by the phone (cause %d).\n", to, sms->cause);
		status.failed++;
		tell("failed", sms);
		forget(sms);
		return;
	}
	again(sms, sms->interval);
}

void nmt_sms_heard(const char *number, int memory_available)
{
	nmt_sms_t *sms;

	for (sms = messages; sms; sms = sms->next) {
		if (strcmp(sms->to, number) || sms->trans || (sms->memory_full && !memory_available))
			continue;
		sms->memory_full = 0;
		if (sms->due > now() + 1.0)
			wait_for(sms, 1.0);
	}
}

void nmt_sms_received(const char *from, const char *to, const char *text)
{
	snprintf(status.from, sizeof(status.from), "%s", from);
	snprintf(status.to, sizeof(status.to), "%s", to);
	snprintf(status.text, sizeof(status.text), "%s", text);
	status.received++;
	tell("received", NULL);
}

/*
 * control socket
 */

typedef struct send_args {
	char	to[8], from[33];
	int	from_type;
	char	text[1024];
	double	keep, interval;
} send_args_t;

static const char *const from_types[] = { "unknown", "international", "national", "subscriber", NULL };
static const enum number_type from_type_values[] = { TYPE_UNKNOWN, TYPE_INTERNATIONAL, TYPE_NATIONAL, TYPE_SUBSCRIBER };

#define ARG(member)	.name = #member, .offset = offsetof(send_args_t, member), .range = SETTING_REFUSE

static const setting_t send_args[] = {
	{ ARG(to), .type = SETTING_STRING, .max = 8, .help = "the phone, 7 digits" },
	{ ARG(from), .type = SETTING_STRING, .max = 33, .help = "number of the sender, empty: none" },
	{ ARG(from_type), .type = SETTING_ENUM, .choices = from_types, .help = "type of this number" },
	{ ARG(text), .type = SETTING_STRING, .max = 1024, .help = "UTF-8, a code of the alphabet as <0xNN>; at most 160 characters" },
	{ ARG(keep), .type = SETTING_DOUBLE, .def = NMT_SMS_KEEP, .min = 0, .max = 86400 * 7, .unit = "s", .help = "try again for so long; 0: only one try" },
	{ ARG(interval), .type = SETTING_DOUBLE, .def = NMT_SMS_INTERVAL, .min = 5, .max = 86400, .unit = "s", .help = "between tries" },
	{ .name = NULL }
};

static int run_send(void __attribute__((unused)) *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	const send_args_t *a = args;
	char text[256];
	int rc;

	rc = nmt_sms_encode(a->text, text, sizeof(text), 1, why, len);
	if (rc < 0)
		return rc;
	rc = nmt_sms_add(a->to, a->from, a->from[0] ? from_type_values[a->from_type] : TYPE_NOTAVAIL, text, rc, a->text, a->keep, a->interval, why, len);
	if (rc < 0)
		return rc;
	json_integer(result, "msg", rc);
	return 0;
}

static const control_required_t send_required[] = { { "to", "[0-9]{7}" }, { NULL, NULL } };

static const control_action_t sms_actions[] = {
	{ .name = "send", .help = "a message to a phone", .args = send_args, .args_size = sizeof(send_args_t), .required = send_required, .result = page_result, .run = run_send },
	{ .name = NULL }
};

#define FIELD(member, field_type, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(sms_status_t, member), .help = field_help }

static const control_field_t sms_fields[] = {
	{ .name = "confirmed_count", .type = CONTROL_ULONG, .offset = offsetof(sms_status_t, delivered), .help = "taken by phones since the start" },
	{ .name = "failed_count", .type = CONTROL_ULONG, .offset = offsetof(sms_status_t, failed), .help = "refused by phones" },
	{ .name = "expired_count", .type = CONTROL_ULONG, .offset = offsetof(sms_status_t, expired), .help = "not delivered in time" },
	FIELD(last_cause, CONTROL_INT, "why a phone has refused the last one, 22: its memory is full; 0: none has"),
	{ .name = "received_count", .type = CONTROL_ULONG, .offset = offsetof(sms_status_t, received), .help = "from phones" },
	FIELD(from, CONTROL_STRING, "the last message from a phone: its number"),
	FIELD(to, CONTROL_STRING, "whom it is for"),
	FIELD(text, CONTROL_STRING, "its text"),
	{ .name = NULL }
};

typedef struct result {
	int		msg, tries, cause;
	const char	*to;
} result_t;

#define RESULT(member, field_type, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(result_t, member), .help = field_help }

static const control_field_t result_fields[] = {
	RESULT(msg, CONTROL_INT, "its number in the queue"),
	RESULT(to, CONTROL_TEXT, "the phone"),
	RESULT(tries, CONTROL_INT, NULL),
	RESULT(cause, CONTROL_INT, "of the phone's last answer, 22: its memory is full; 0: none"),
	{ .name = NULL }
};

static const control_field_t received_fields[] = {
	FIELD(from, CONTROL_STRING, "the phone"),
	FIELD(to, CONTROL_STRING, "whom it is for"),
	FIELD(text, CONTROL_STRING, NULL),
	{ .name = NULL }
};

static const control_event_t sms_events[] = {
	{ .name = "received", .help = "a message from a phone", .fields = received_fields },
	{ .name = "confirmed", .help = "a phone has taken a message", .fields = result_fields },
	{ .name = "failed", .help = "a phone has refused a message", .fields = result_fields },
	{ .name = "expired", .help = "a message is not delivered in time", .fields = result_fields },
	{ .name = NULL }
};

static void sms_get_status(void __attribute__((unused)) *obj, void *s)
{
	*(sms_status_t *)s = status;
}

static const control_component_t component = {
	.path = "nmt/sms", .help = "short messages", .actions = sms_actions,
	.status = sms_fields, .status_size = sizeof(sms_status_t), .get_status = sms_get_status,
	.events = sms_events,
};

/* sms: the message of the event, NULL: the last one received */
static void tell(const char *event, const nmt_sms_t *sms)
{
	if (sms)
		control_event(&component, event, &(result_t){ sms->page.id, sms->tries, sms->cause, sms->to });
	else
		control_event(&component, event, &status);
}

static void get_message(const void *obj, page_info_t *info)
{
	const nmt_sms_t *sms = obj;

	snprintf(info->address, sizeof(info->address), "%s", sms->to);
	snprintf(info->type, sizeof(info->type), "sms");
	info->state = sms->trans ? PAGE_SENDING : PAGE_WAITING;
	info->sent = sms->trans ? sms->tries - 1 : sms->tries;
	info->due_at = (sms->trans || sms->due < now()) ? 0.0 : sms->due_at;
}

static int cancel_message(void *obj, char *why, size_t len)
{
	nmt_sms_t *sms = obj;

	if (sms->trans) {
		snprintf(why, len, "the phone is called for it");
		return -EBUSY;
	}
	forget(sms);
	return 0;
}

static const pages_ops_t queue_ops = { .get = get_message, .cancel = cancel_message };

int nmt_sms_control_add(void)
{
	int rc;

	rc = control_add(&component);
	if (rc == 0)
		rc = pages_queue_open(&queue, component.path, &queue_ops);
	return rc;
}

void nmt_sms_close(void)
{
	while (messages)
		forget(messages);
	pages_queue_close(&queue);
	control_remove(&component);
}
