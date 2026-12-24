/* The messages a pager system has to send (pages.h) */

#include <stdio.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
#include "pages.h"

#define OFFERED_MAX	1000	/* messages shown at the same time */

typedef struct queue_status {
	int		waiting;
	unsigned long	taken, sent, cancelled;
} queue_status_t;

static const pages_ops_t *ops;
static char network[32], queue_path[40];
static queue_status_t queue;
static int last_id, offered;

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(struct_name, member), .unit = field_unit, .help = field_help }

/* in the order of enum page_state */
static const char *const states[] = { "waiting", "sending", NULL };

static const control_field_t page_fields[] = {
	FIELD(page_info_t, address, CONTROL_STRING, NULL, "the pager"),
	FIELD(page_info_t, type, CONTROL_STRING, NULL, NULL),
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(page_info_t, state), .choices = states },
	FIELD(page_info_t, sent, CONTROL_INT, NULL, "transmissions done"),
	FIELD(page_info_t, repeat, CONTROL_INT, NULL, "transmissions planned after the first one"),
	FIELD(page_info_t, due, CONTROL_DOUBLE, "s", "until it may be sent, 0: at once"),
	FIELD(page_info_t, waiting, CONTROL_DOUBLE, "s", "since it was given"),
	{ .name = NULL }
};

static void page_get_status(void *obj, void *status)
{
	const page_t *page = obj;
	page_info_t *info = status;

	memset(info, 0, sizeof(*info));
	ops->get(page->msg, info);
	info->waiting = control_time() - page->added;
}

static int run_cancel(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	const page_t *page = obj;
	int rc;

	rc = ops->cancel(page->msg, why, len);
	if (rc == 0)
		queue.cancelled++;
	return rc;
}

static const control_action_t page_actions[] = {
	{ .name = "cancel", .help = "do not send it, or not again", .run = run_cancel },
	{ .name = NULL }
};

static const control_field_t queue_fields[] = {
	FIELD(queue_status_t, waiting, CONTROL_INT, NULL, "messages in the queue, also those that are sent again later"),
	FIELD(queue_status_t, taken, CONTROL_ULONG, NULL, "messages given since the start"),
	FIELD(queue_status_t, sent, CONTROL_ULONG, NULL, "transmissions of messages since the start"),
	FIELD(queue_status_t, cancelled, CONTROL_ULONG, NULL, "since the start"),
	{ .name = NULL }
};

static void queue_get_status(void __attribute__((unused)) *obj, void *status)
{
	*(queue_status_t *)status = queue;
}

static const control_component_t queue_component = {
	.path = queue_path, .help = "messages to be sent",
	.status = queue_fields, .status_size = sizeof(queue_status_t), .get_status = queue_get_status,
};

static control_component_t network_component = { .path = network, .help = "the pager system" };

static void offer(page_t *page)
{
	if (!ops || page->offered || offered == OFFERED_MAX)
		return;
	snprintf(page->path, sizeof(page->path), "%s/%d", queue_path, page->id);
	page->c = (control_component_t){
		.path = page->path, .help = "a message", .obj = page, .status = page_fields, .status_size = sizeof(page_info_t),
		.get_status = page_get_status, .actions = page_actions,
	};
	page->offered = (control_add(&page->c) == 0);
	offered += page->offered;
}

int pages_open(const char *name, const pages_ops_t *pager)
{
	int rc;

	pages_close();
	snprintf(network, sizeof(network), "%s", name);
	snprintf(queue_path, sizeof(queue_path), "%s/queue", name);
	network_component.actions = pager->actions;
	rc = control_add(&network_component);
	if (rc == 0) {
		rc = control_add(&queue_component);
		if (rc < 0)
			control_remove(&network_component);
	}
	if (rc == 0)
		ops = pager;
	return rc;
}

int pages_add(page_t *page, void *msg)
{
	page->id = ++last_id;
	page->msg = msg;
	page->added = control_time();
	queue.waiting++;
	queue.taken++;
	offer(page);
	return page->id;
}

void pages_move(page_t *to, page_t *from, void *msg)
{
	if (!from->id)
		return;
	if (from->offered) {
		control_remove(&from->c);
		offered--;
	}
	to->id = from->id;
	to->added = from->added;
	to->msg = msg;
	from->offered = from->id = 0;
	offer(to);
}

void pages_sent(page_t *page)
{
	if (page->id)
		queue.sent++;
}

void pages_remove(page_t *page)
{
	if (!page->id)
		return;
	if (page->offered) {
		control_remove(&page->c);
		offered--;
	}
	page->offered = page->id = 0;
	queue.waiting--;
}

void pages_close(void)
{
	if (!ops)
		return;
	control_remove(&queue_component);
	control_remove(&network_component);
	ops = NULL;
}
