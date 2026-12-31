/* The messages a pager system has to send (pages.h) */

#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <math.h>
#include "../libtime/get_time.h"
#include "pages.h"

#define OFFERED_MAX	1000	/* messages shown at the same time */

static pages_t network_queue;
static char network[32];

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(struct_name, member), .unit = field_unit, .help = field_help }

/* in the order of enum page_state */
static const char *const states[] = { "waiting", "sending", "waiting_for_carrier", NULL };

#define PAGE_FIELDS \
	{ .name = "to", .type = CONTROL_STRING, .offset = offsetof(page_info_t, address), .help = "the pager" }, \
	FIELD(page_info_t, type, CONTROL_STRING, NULL, NULL), \
	FIELD(page_info_t, text, CONTROL_TEXT, NULL, "as it was given, unknown: it has none"), \
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(page_info_t, state), .choices = states }, \
	FIELD(page_info_t, sent, CONTROL_INT, NULL, "transmissions done"), \
	FIELD(page_info_t, repeat, CONTROL_INT, NULL, "transmissions planned after the first one")

static const control_field_t page_fields[] = {
	PAGE_FIELDS,
	FIELD(page_info_t, due_at, CONTROL_TIME, NULL, "when it may be sent, unknown: at once"),
	FIELD(page_info_t, queued_at, CONTROL_TIME, NULL, "when it was given"),
	{ .name = NULL }
};

/* of a system that counts its own time */
static const control_field_t page_fields_counted[] = {
	PAGE_FIELDS,
	{ .name = "due", .type = CONTROL_DOUBLE, .offset = offsetof(page_info_t, due), .unit = "s", .ticks = 1,
	  .help = "until it may be sent in the time of the system, 0: at once" },
	FIELD(page_info_t, queued_at, CONTROL_TIME, NULL, "when it was given"),
	{ .name = NULL }
};

static void page_get_status(void *obj, void *status)
{
	page_t *page = obj;
	page_info_t *info = status;

	memset(info, 0, sizeof(*info));
	page->in->ops->get(page->msg, info);
	/* a moment that has passed stays until the message is sent or gets a new one */
	if (info->due_at > 0.0)
		page->due_at = info->due_at;
	info->due_at = (page->due_at > 0.0) ? page->due_at : NAN;
	info->queued_at = page->queued_at;
	info->text = page->text;
}

static int run_cancel(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	const page_t *page = obj;
	pages_t *pages = page->in;	/* the message is gone after this */
	int rc;

	rc = pages->ops->cancel(page->msg, why, len);
	if (rc == 0)
		pages->cancelled++;
	return rc;
}

static const control_action_t page_actions[] = {
	{ .name = "cancel", .help = "do not send it, or not again", .run = run_cancel },
	{ .name = NULL }
};

static const control_field_t queue_fields[] = {
	FIELD(pages_t, waiting, CONTROL_INT, NULL, "messages in the queue, also those that are sent again later"),
	FIELD(pages_t, taken, CONTROL_ULONG, NULL, "messages given since the start"),
	{ .name = "sent_count", .type = CONTROL_ULONG, .offset = offsetof(pages_t, sent), .help = "transmissions of messages since the start" },
	FIELD(pages_t, cancelled, CONTROL_ULONG, NULL, "since the start"),
	{ .name = NULL }
};

/* in the order of enum page_priority */
const char *const page_priority_names[] = { "default", "low", "normal", "high", NULL };

int page_priority_is_high(const char *word)
{
	int i;

	for (i = 0; page_priority_names[i]; i++) {
		if (!strcasecmp(word, page_priority_names[i]))
			return i == PAGE_PRIORITY_HIGH;
	}
	return -1;
}

/* the number is no member of a struct, run() writes it */
const control_field_t page_result[] = {
	{ .name = "msg", .type = CONTROL_INT, .help = "its number in the queue" },
	{ .name = NULL }
};

typedef struct page_sent {
	int		msg;
	page_info_t	info;
} page_sent_t;

static const control_field_t sent_fields[] = {
	{ .name = "msg", .type = CONTROL_INT, .offset = offsetof(page_sent_t, msg), .help = "its number in the queue" },
	{ .name = "to", .type = CONTROL_STRING, .offset = offsetof(page_sent_t, info.address), .help = "the pager" },
	{ .name = "type", .type = CONTROL_STRING, .offset = offsetof(page_sent_t, info.type) },
	{ .name = NULL }
};

static const control_event_t queue_events[] = {
	{ .name = "sent", .help = "one transmission of a message is done", .fields = sent_fields },
	{ .name = NULL }
};

static void queue_get_status(void *obj, void *status)
{
	*(pages_t *)status = *(const pages_t *)obj;
}

static const char *const parts[] = { "part", "whole", NULL };

static const control_field_t received_fields[] = {
	FIELD(page_received_t, channel, CONTROL_TEXT, NULL, NULL),
	{ .name = "to", .type = CONTROL_TEXT, .offset = offsetof(page_received_t, address), .help = "the pager" },
	FIELD(page_received_t, type, CONTROL_TEXT, NULL, NULL),
	FIELD(page_received_t, text, CONTROL_TEXT, NULL, NULL),
	{ .name = "message", .type = CONTROL_ENUM, .offset = offsetof(page_received_t, whole), .choices = parts,
	  .help = "part: one of a long message, or the end is missing" },
	FIELD(page_received_t, corrected, CONTROL_INT, NULL, "codewords with corrected bits, -1: not known"),
	FIELD(page_received_t, lost, CONTROL_INT, NULL, "codewords that could not be decoded, -1: not known"),
	FIELD(page_received_t, details, CONTROL_TEXT, NULL, "what else the system tells"),
	{ .name = NULL }
};

#define EVENTS_MAX	8	/* of the program */

/* "received", then the events of the program */
static control_event_t network_events[1 + EVENTS_MAX + 1] = {
	{ .name = "received", .help = "a message is decoded", .fields = received_fields },
	{ .name = NULL }
};

static control_component_t network_component = { .path = network, .help = "the pager system", .events = network_events };

static void hold(page_t *page)
{
	pages_t *pages = page->in;

	page->held = 1;
	page->held_next = NULL;
	page->held_prev = pages->held_tail;
	if (pages->held_tail)
		pages->held_tail->held_next = page;
	else
		pages->held_head = page;
	pages->held_tail = page;
}

static void unhold(page_t *page)
{
	pages_t *pages = page->in;

	if (!page->held)
		return;
	if (page->held_prev)
		page->held_prev->held_next = page->held_next;
	else
		pages->held_head = page->held_next;
	if (page->held_next)
		page->held_next->held_prev = page->held_prev;
	else
		pages->held_tail = page->held_prev;
	page->held = 0;
	page->held_next = page->held_prev = NULL;
}

static void offer(page_t *page)
{
	pages_t *pages = page->in;

	if (!pages->ops || page->offered || page->held)
		return;
	if (pages->offered >= OFFERED_MAX) {
		hold(page);	/* offered when a place is free */
		return;
	}
	snprintf(page->path, sizeof(page->path), "%s/%d", pages->path, page->id);
	page->c = (control_component_t){
		.path = page->path, .help = "a message", .kind = "message", .obj = page,
		.status = pages->ops->counts_due ? page_fields_counted : page_fields, .status_size = sizeof(page_info_t),
		.get_status = page_get_status, .actions = page_actions,
	};
	page->offered = (control_add(&page->c) == 0);
	pages->offered += page->offered;
}

static void withdraw(page_t *page)
{
	unhold(page);
	if (page->offered) {
		control_remove(&page->c);
		page->in->offered--;
	}
	page->offered = 0;
}

/* Offer the oldest messages that did not fit, as places are free */
static void promote(pages_t *pages)
{
	page_t *page;

	while (pages->ops && (page = pages->held_head) && pages->offered < OFFERED_MAX) {
		unhold(page);
		offer(page);
	}
}

int pages_queue_open(pages_t *pages, const char *parent, const pages_ops_t *ops)
{
	int rc;

	pages_queue_close(pages);
	snprintf(pages->path, sizeof(pages->path), "%s/queue", parent);
	pages->c = (control_component_t){
		.path = pages->path, .help = "messages to be sent", .obj = pages,
		.settings = ops->settings, .cfg_size = ops->cfg_size, .get_cfg = ops->get_cfg, .apply = ops->apply,
		.options = ops->options,
		.status = queue_fields, .status_size = sizeof(pages_t), .get_status = queue_get_status,
		.events = queue_events,
	};
	rc = control_add(&pages->c);
	if (rc == 0) {
		pages->ops = ops;
		control_limit("messages", OFFERED_MAX);
	}
	return rc;
}

void pages_queue_close(pages_t *pages)
{
	if (!pages->ops)
		return;
	while (pages->held_head)
		unhold(pages->held_head);
	control_remove(&pages->c);
	pages->ops = NULL;
}

int pages_queue_add(pages_t *pages, page_t *page, void *msg)
{
	page->in = pages;
	page->id = ++pages->last_id;
	page->msg = msg;
	page->queued_at = get_time();
	page->due_at = 0.0;
	pages->waiting++;
	pages->taken++;
	offer(page);
	return page->id;
}

int pages_open(const char *name, const pages_ops_t *ops)
{
	int rc, i;

	pages_close();
	snprintf(network, sizeof(network), "%s", name);
	control_program(name, "pager");
	if (ops->open)
		ops->open();
	network_component.actions = ops->actions;
	for (i = 0; i < EVENTS_MAX && ops->events && ops->events[i].name; i++)
		network_events[1 + i] = ops->events[i];
	network_events[1 + i].name = NULL;
	rc = control_add(&network_component);
	if (rc < 0)
		return rc;
	rc = pages_queue_open(&network_queue, name, ops);
	if (rc < 0)
		control_remove(&network_component);
	return rc;
}

int pages_add(page_t *page, void *msg)
{
	return pages_queue_add(&network_queue, page, msg);
}

void pages_text(page_t *page, const char *text, int len)
{
	if (!page->id || !page->in->ops || !text)
		return;
	free(page->text);
	page->text = (len < 0) ? strdup(text) : strndup(text, len);
	if (page->text && !page->text[0]) {
		free(page->text);
		page->text = NULL;
	}
}

void pages_move(page_t *to, page_t *from, void *msg)
{
	pages_t *pages;
	int was_held;

	if (!from->id)
		return;
	pages = from->in;
	was_held = from->held;
	to->in = pages;
	to->id = from->id;
	to->queued_at = from->queued_at;
	to->due_at = from->due_at;
	to->msg = msg;
	to->text = from->text;
	to->offered = to->held = 0;
	to->held_next = to->held_prev = NULL;
	if (was_held) {
		/* it keeps its place in the line */
		to->held = 1;
		to->held_prev = from->held_prev;
		to->held_next = from->held_next;
		if (to->held_prev)
			to->held_prev->held_next = to;
		else
			pages->held_head = to;
		if (to->held_next)
			to->held_next->held_prev = to;
		else
			pages->held_tail = to;
		from->held = 0;
		from->held_next = from->held_prev = NULL;
	}
	withdraw(from);
	from->text = NULL;
	from->id = 0;
	offer(to);
	promote(pages);
}

void pages_sent(page_t *page)
{
	page_sent_t sent = { .msg = page->id };

	if (!page->id)
		return;
	page->in->sent++;
	if (!page->in->ops)
		return;
	page->in->ops->get(page->msg, &sent.info);
	/* the message is told before its transmission, and again after the program has counted it */
	if (page->offered)
		control_changed(&page->c);
	control_event(&page->in->c, "sent", &sent);
	if (page->offered)
		control_changed_later(&page->c);
}

void pages_remove(page_t *page)
{
	if (!page->id)
		return;
	withdraw(page);
	free(page->text);
	page->text = NULL;
	page->id = 0;
	page->in->waiting--;
	promote(page->in);
}

void pages_received(const page_received_t *received)
{
	control_event(&network_component, "received", received);
}

void pages_event(const char *name, const void *data)
{
	if (network_queue.ops)
		control_event(&network_component, name, data);
}

void pages_close(void)
{
	if (!network_queue.ops)
		return;
	pages_queue_close(&network_queue);
	control_remove(&network_component);
}
