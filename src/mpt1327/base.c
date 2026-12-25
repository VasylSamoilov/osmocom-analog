/* base station: radio units, calls, messages of the control and the traffic channels
 *
 * (C) 2021 by Andreas Eversberg <jolly@eversberg.eu>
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

#define CHAN mpt1327->sender.kanal

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <inttypes.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include <osmocom/core/timer.h>
#include "../libmobile/call.h"
#include "../libmobile/cause.h"
#include "../libmobile/console.h"
#include "../libmobile/subscribers.h"
#include "../libmobile/rx_offset.h"
#include <osmocom/cc/message.h>
#include "mpt1327.h"
#include "dsp.h"
#include "message.h"
#include "base.h"

/* Timers and counters */
#define RESPONSE_TIMEOUT	1,0	/* for the answer to AHY and AHYC */
#define INCLUDE_TIMEOUT		0,600000 /* the same for another party of a call: all tries within TI (2 s, MPT 1343 B.2) */
#define RING_TIMEOUT		60,0	/* a called unit waits that long (TA, MPT 1327 9.2.2.4) */
#define DATA_TIMEOUT		300,0	/* limit of a data call, radio units send no call maintenance messages then */
#define CALLER_CHECK_SECONDS	40	/* a waiting calling unit is asked that long after its last message */
#define CALLER_CHECK_RETRY	3,0	/* asked again; all tries end below TW (60 s) less its tolerance of 10 % (9.1.1.10) */
#define CALLER_CHECK_LIMIT	54	/* no message to the calling unit later than this (s) */
#define TRIES_CALLER_CHECK	3
#define TC_LET_BITS		6	/* link establishment time of a transmission on a traffic channel, at least 6 bits (6.1.2.2) */
#define DEMAND_SECONDS		5	/* a registration within this time after ALHR is the reply to it */
#define TRIES_AHY		2
#define TRIES_AHYC		2
#define TRIES_DELIVERY		2
#define SEND_GTC		2	/* how often a message is sent */
#define SEND_REJECT		2
#define SEND_RESULT		2
#define SEND_GROUP		2	/* a short data message to a group */
#define SEND_AHYX		4
#define SEND_CLEAR		4

/*
 * Sysdef
 */

static mpt1327_sysdef_t sysdef;

void init_sysdef (uint16_t sys, int wt, int per, int pon, int timeout)
{
	memset(&sysdef, 0, sizeof(sysdef));

	sysdef.sys = sys;
	sysdef.wt = wt;
	sysdef.per = per;
	sysdef.pon = pon;
	sysdef.timeout = timeout;
	sysdef.framelength = 3;
	sysdef.bcast_slots = 10; /* every seconds is good */
}

/* The radio units announce their speech by 'Pressel On' messages. */
int mpt1327_pressel_messages(void)
{
	return sysdef.pon;
}

/*
 * Groups
 */

/* A block of idents that belong to groups, all other idents are radio units (MPT 1343 8.2.2.2) */
static struct group_block {
	int prefix;		/* -1: every prefix */
	int first, last;
} group_block[MAX_GROUP_BLOCKS];
static int group_block_num = 0;

/* Radio units that may register, no block: every unit (MPT 1327 8.1 d) */
static struct group_block unit_block[MAX_GROUP_BLOCKS];
static int unit_block_num = 0;
static int register_demand = 0;	/* a unit that has not registered is told to do so when it requests a call (8.3.1) */

static int add_block(struct group_block *blocks, int *num, const char *text);

int mpt1327_add_groups(const char *text)
{
	return add_block(group_block, &group_block_num, text);
}

/* NULL: every unit again */
int mpt1327_add_units(const char *text)
{
	if (!text) {
		unit_block_num = 0;
		return 0;
	}
	return add_block(unit_block, &unit_block_num, text);
}

void mpt1327_set_register_demand(int on)
{
	register_demand = on;
}

static int in_blocks(const struct group_block *blocks, int num, uint8_t prefix, uint16_t ident)
{
	int i;

	for (i = 0; i < num; i++) {
		if (blocks[i].prefix >= 0 && blocks[i].prefix != prefix)
			continue;
		if (ident >= blocks[i].first && ident <= blocks[i].last)
			return 1;
	}
	return 0;
}

/* "[<prefix>/]<first ident>[-<last ident>]" */
static int add_block(struct group_block *blocks, int *num, const char *text)
{
	struct group_block block = { -1, 0, 0 };
	const char *idents = strchr(text, '/');
	int len = 0;

	if (*num == MAX_GROUP_BLOCKS)
		return -ENOSPC;
	if (idents) {
		if (sscanf(text, "%3d%n", &block.prefix, &len) != 1 || text + len != idents || block.prefix < 0 || block.prefix > 127)
			return -EINVAL;
		idents++;
	} else
		idents = text;
	if (sscanf(idents, "%4d%n", &block.first, &len) != 1)
		return -EINVAL;
	block.last = block.first;
	if (idents[len] == '-') {
		idents += len + 1;
		if (sscanf(idents, "%4d%n", &block.last, &len) != 1)
			return -EINVAL;
	}
	if (idents[len] || block.first < 1 || block.last > IDENT_LAST || block.first > block.last)
		return -EINVAL;
	blocks[(*num)++] = block;
	return 0;
}

static int is_group(uint8_t prefix, uint16_t ident)
{
	if (ident == IDENT_ALLI)
		return 1;
	return in_blocks(group_block, group_block_num, prefix, ident);
}

/*
 * Radio units that may divert the calls of others
 */

static struct dispatcher {
	uint8_t		prefix;
	uint16_t	ident;
} dispatcher[MAX_DISPATCHERS];
static int dispatcher_num = 0;

/* "<pppiiii>" */
int mpt1327_add_dispatcher(const char *text)
{
	unsigned int prefix, ident;

	if (dispatcher_num == MAX_DISPATCHERS)
		return -ENOSPC;
	if (strlen(text) != 7 || strspn(text, "0123456789") != 7 || sscanf(text, "%3u%4u", &prefix, &ident) != 2 || prefix > 127 || ident < 1 || ident > IDENT_LAST)
		return -EINVAL;
	dispatcher[dispatcher_num].prefix = prefix;
	dispatcher[dispatcher_num++].ident = ident;
	return 0;
}

static int is_dispatcher(uint8_t prefix, uint16_t ident)
{
	int i;

	for (i = 0; i < dispatcher_num; i++) {
		if (dispatcher[i].prefix == prefix && dispatcher[i].ident == ident)
			return 1;
	}
	return 0;
}

/*
 * Radio units that were heard
 */

static mpt1327_unit_t *unit_list = NULL;

static mpt1327_unit_t *get_unit(uint8_t prefix, uint16_t ident)
{
	mpt1327_unit_t **unitp;

	for (unitp = &unit_list; *unitp; unitp = &((*unitp)->next)) {
		if ((*unitp)->prefix == prefix
		 && (*unitp)->ident == ident)
			break;
	}

	if (!(*unitp)) {
		LOGP(DDB, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) added to database\n", prefix, ident);
		*unitp = calloc(1, sizeof(mpt1327_unit_t));
		(*unitp)->prefix = prefix;
		(*unitp)->ident = ident;
	}

	return *unitp;
}

static void dump_units(void)
{
	mpt1327_unit_t *unit = unit_list;

	LOGP(DDB, LOGL_NOTICE, "Dump of Radio Unit list:\n");
	if (!unit) {
		LOGP(DDB, LOGL_NOTICE, " - No Radio Unit seen yet!\n");
		return;
	}

	while (unit) {
		LOGP(DDB, LOGL_NOTICE, " - Radio Unit (Prefix:%d Ident:%d) seen on this TSC.\n", unit->prefix, unit->ident);
		unit = unit->next;
	}
}

/*
 * Queue of messages for the control channel
 */

typedef struct mpt1327_message {
	struct mpt1327_message	*next;
	mpt1327_call_t		*call;		/* call the message belongs to, NULL: none */
	struct mpt1327_transfer	*transfer;	/* the same for a status or short data message */
	int			sends;		/* how often it is still to be sent */
	mpt1327_codeword_t	codeword;
	uint64_t		data[4];	/* contents of the data codewords that follow */
	int			data_num;	/* number of them, even on a control channel */
} mpt1327_message_t;

static mpt1327_message_t *append_message(mpt1327_t *cc, int sends, enum mpt1327_codeword_type type, uint8_t prefix, uint16_t ident1, uint16_t ident2)
{
	mpt1327_message_t **messagep, *message;

	message = calloc(1, sizeof(*message));
	if (!message) {
		LOGP(DMPT1327, LOGL_ERROR, "No memory!\n");
		abort();
	}
	message->sends = sends;
	message->codeword.type = type;
	message->codeword.params[MPT_PFIX] = prefix;
	message->codeword.params[MPT_IDENT1] = ident1;
	message->codeword.params[MPT_IDENT2] = ident2;

	for (messagep = &cc->queue; *messagep; messagep = &((*messagep)->next))
		;
	*messagep = message;
	return message;
}

/* Queue a message to be sent a number of times. The returned codeword may be completed. */
static mpt1327_codeword_t *queue_message(mpt1327_t *cc, mpt1327_call_t *call, int sends, enum mpt1327_codeword_type type, uint8_t prefix, uint16_t ident1, uint16_t ident2)
{
	mpt1327_message_t *message = append_message(cc, sends, type, prefix, ident1, ident2);

	message->call = call;
	return &message->codeword;
}

static void queue_ack(mpt1327_t *cc, int sends, enum mpt1327_codeword_type type, int qual, uint8_t prefix, uint16_t ident1, uint16_t ident2)
{
	queue_message(cc, NULL, sends, type, prefix, ident1, ident2)->params[MPT_QUAL] = qual;
}

/*
 * Availability check on a calling unit that waits (9.1.1.7): it restarts the unit's timer TW
 */

static int caller_check_age(const mpt1327_caller_check_t *check)
{
	struct timeval now;

	osmo_gettimeofday(&now, NULL);
	return now.tv_sec - check->heard.tv_sec;
}

/* heard: when the unit's last message was received, NULL: now */
static void caller_check_start(mpt1327_caller_check_t *check, void (*timeout)(void *), void *owner, const struct timeval *heard)
{
	int left;

	osmo_timer_setup(&check->timer, timeout, owner);
	if (heard)
		check->heard = *heard;
	else
		osmo_gettimeofday(&check->heard, NULL);
	check->tries = TRIES_CALLER_CHECK;
	check->asked = 0;
	left = CALLER_CHECK_SECONDS - caller_check_age(check);
	osmo_timer_schedule(&check->timer, (left > 0) ? left : 0, (left > 0) ? 0 : 100000);
}

/* A message for the call was received from the unit. */
static void caller_check_heard(mpt1327_caller_check_t *check)
{
	osmo_gettimeofday(&check->heard, NULL);
	check->tries = TRIES_CALLER_CHECK;
	check->asked = 0;
	osmo_timer_schedule(&check->timer, CALLER_CHECK_SECONDS, 0);
}

/* Ask the unit. Returns 0 if it has not responded and may have given up by now. */
static int caller_check_ask(mpt1327_caller_check_t *check, mpt1327_t *cc, uint8_t prefix, uint16_t request_ident, uint16_t ident, int emergency, int data)
{
	mpt1327_codeword_t *codeword;

	if (!check->tries || caller_check_age(check) >= CALLER_CHECK_LIMIT)
		return 0;
	codeword = queue_message(cc, NULL, 1, MPT_AHY, prefix, request_ident, ident);
	codeword->params[MPT_POINT] = 1;
	codeword->params[MPT_D] = data;
	codeword->params[MPT_E] = emergency;
	check->tries--;
	check->asked = 1;
	osmo_timer_schedule(&check->timer, CALLER_CHECK_RETRY);
	return 1;
}

static int is_queued(const mpt1327_t *cc, const mpt1327_call_t *call)
{
	const mpt1327_message_t *message;

	for (message = cc->queue; message; message = message->next) {
		if (message->call == call)
			return 1;
	}
	return 0;
}

/* Remove the messages of a call, NULL: every message */
static void unqueue_call(mpt1327_t *cc, const mpt1327_call_t *call)
{
	mpt1327_message_t **messagep = &cc->queue, *message;

	while ((message = *messagep)) {
		if (call && message->call != call) {
			messagep = &message->next;
			continue;
		}
		*messagep = message->next;
		free(message);
	}
}

void mpt1327_flush_queue(mpt1327_t *cc)
{
	unqueue_call(cc, NULL);
}

/* Remove a cancellation, because it was acknowledged. */
static void unqueue_ahyx(mpt1327_t *cc, uint8_t prefix, uint16_t ident1, uint16_t ident2)
{
	mpt1327_message_t **messagep = &cc->queue, *message;

	while ((message = *messagep)) {
		if (message->codeword.type != MPT_AHYX
		 || message->codeword.params[MPT_PFIX] != prefix
		 || message->codeword.params[MPT_IDENT1] != ident1
		 || message->codeword.params[MPT_IDENT2] != ident2) {
			messagep = &message->next;
			continue;
		}
		*messagep = message->next;
		free(message);
	}
}

/* Remove the availability checks on a calling unit for its request, with acks also the acknowledgements. */
static void unqueue_progress(mpt1327_t *cc, uint8_t prefix, uint16_t request_ident, uint16_t ident, int acks)
{
	mpt1327_message_t **messagep = &cc->queue, *message;
	enum mpt1327_codeword_type type;

	while ((message = *messagep)) {
		type = message->codeword.type;
		if (message->call || message->transfer
		 || !((acks && type >= MPT_ACK && type <= MPT_ACKB) || (type == MPT_AHY && message->codeword.params[MPT_POINT]))
		 || message->codeword.params[MPT_PFIX] != prefix
		 || message->codeword.params[MPT_IDENT1] != request_ident
		 || message->codeword.params[MPT_IDENT2] != ident) {
			messagep = &message->next;
			continue;
		}
		*messagep = message->next;
		free(message);
	}
}

/*
 * Calls
 */

static mpt1327_call_t *call_list = NULL;

static const char *call_state_name(enum mpt1327_call_state state)
{
	switch (state) {
	case CALL_NULL:
		return "NULL";
	case CALL_NUMBER:
		return "NUMBER";
	case CALL_CHECK:
		return "CHECK";
	case CALL_RINGING:
		return "RINGING";
	case CALL_ASSIGN:
		return "ASSIGN";
	case CALL_ACTIVE:
		return "ACTIVE";
	case CALL_CLEAR:
		return "CLEAR";
	}
	return "invalid";
}

static void call_new_state(mpt1327_call_t *call, enum mpt1327_call_state state)
{
	LOGP(DMPT1327, LOGL_DEBUG, "Call from %d/%d to %d/%d state: %s -> %s\n", call->prefix, call->ident, call->called_prefix, call->called_ident, call_state_name(call->state), call_state_name(state));
	call->state = state;
}

static void call_timeout(void *data);

static mpt1327_call_t *call_create(mpt1327_t *cc, mpt1327_t *tc, uint8_t prefix, uint16_t ident)
{
	mpt1327_call_t *call;

	call = calloc(1, sizeof(*call));
	if (!call) {
		LOGP(DMPT1327, LOGL_ERROR, "No memory!\n");
		abort();
	}
	osmo_timer_setup(&call->timer, call_timeout, call);
	call->cc = cc;
	call->tc = tc;
	call->prefix = prefix;
	call->ident = ident;
	call->next = call_list;
	call_list = call;
	LOGP(DMPT1327, LOGL_INFO, "Allocating Traffic Channel %s\n", tc->sender.kanal);
	mpt1327_new_state(tc, STATE_BUSY, call);
	return call;
}

static void include_free(mpt1327_call_t *call, int cancel);
static void include_channel_lost(mpt1327_call_t *call);
static void include_left(mpt1327_call_t *call, uint8_t prefix, uint16_t ident);
static int include_asks(const mpt1327_call_t *call, uint8_t prefix, uint16_t ident);

static void call_free(mpt1327_call_t *call)
{
	mpt1327_call_t **callp;

	osmo_timer_del(&call->timer);
	osmo_timer_del(&call->check.timer);
	include_free(call, 1);
	if (call->state == CALL_ACTIVE || call->state == CALL_CLEAR)
		mpt1327_flush_queue(call->tc);
	unqueue_call(call->cc, call);
	if (call->cc->rx_sched.call == call) {
		call->cc->rx_sched.call = NULL;
		call->cc->rx_sched.data_num = 0;
	}
	for (callp = &call_list; *callp != call; callp = &((*callp)->next))
		;
	*callp = call->next;
	mpt1327_go_idle(call->tc);
	free(call);
}

static void diversion_free_all(void);
static void transfer_free_all(const mpt1327_t *cc);
static struct mpt1327_transfer *find_transfer_to(uint8_t prefix, uint16_t ident1, uint16_t ident2);
static void transfer_end(struct mpt1327_transfer *transfer, enum mpt1327_codeword_type type, int qual);

static void waiting_free_all(void);
static void waiting_serve(mpt1327_t *cc);

/* Forget all calls and radio units; before the channels are destroyed */
void flush_units(void)
{
	mpt1327_unit_t *unit;

	while (call_list)
		call_free(call_list);
	waiting_free_all();
	transfer_free_all(NULL);
	diversion_free_all();
	while ((unit = unit_list)) {
		unit_list = unit->next;
		free(unit);
	}
}

mpt1327_call_t *find_call_callref(uint32_t callref)
{
	mpt1327_call_t *call;

	for (call = call_list; call; call = call->next) {
		if (call->callref == callref)
			break;
	}
	return call;
}

/* The entry of a radio unit or a group on the traffic channel, -1: none */
static int find_party(const mpt1327_call_t *call, uint8_t prefix, uint16_t ident)
{
	int i;

	for (i = 0; i < call->party_num; i++) {
		if (call->party[i].prefix == prefix && call->party[i].ident == ident)
			return i;
	}
	return -1;
}

static void add_party(mpt1327_call_t *call, uint8_t prefix, uint16_t ident)
{
	mpt1327_party_t *party = &call->party[call->party_num++];

	party->prefix = prefix;
	party->ident = ident;
	party->group = is_group(prefix, ident);
}

static int has_group(const mpt1327_call_t *call)
{
	int i;

	for (i = 0; i < call->party_num; i++) {
		if (call->party[i].group)
			return 1;
	}
	return 0;
}

/* Check if a call can go on with the parties that are left (9.1.2.6, 11.1.9): two of them, or one and a group.
 * The members of a group do not tell when they leave. */
static int enough_parties(const mpt1327_call_t *call, int network)
{
	int group = has_group(call), num = network, i;

	for (i = 0; i < call->party_num; i++) {
		if (!call->party[i].group)
			num++;
	}
	return num + group >= 2;
}

static int is_calling(const mpt1327_call_t *call, uint8_t prefix, uint16_t ident)
{
	if (call->from_network || call->prefix != prefix || call->ident != ident)
		return 0;
	return call->state != CALL_ACTIVE || find_party(call, prefix, ident) >= 0;
}

/* The called radio unit, on the traffic channel also one that has joined later */
static int is_called(const mpt1327_call_t *call, uint8_t prefix, uint16_t ident)
{
	if (call->state == CALL_ACTIVE)
		return !is_group(prefix, ident) && !is_calling(call, prefix, ident) && find_party(call, prefix, ident) >= 0;
	return !call->to_network && !call->group && call->state != CALL_NUMBER && call->called_prefix == prefix && call->called_ident == ident;
}

/* The call a radio unit has requested */
static mpt1327_call_t *find_call_from(uint8_t prefix, uint16_t ident)
{
	mpt1327_call_t *call;

	for (call = call_list; call; call = call->next) {
		if (is_calling(call, prefix, ident))
			break;
	}
	return call;
}

/* The call to a radio unit */
static mpt1327_call_t *find_call_to(uint8_t prefix, uint16_t ident)
{
	mpt1327_call_t *call;

	for (call = call_list; call; call = call->next) {
		if (is_called(call, prefix, ident))
			break;
	}
	return call;
}

/* A radio unit that is being cleared down is free for the next call. */
static int is_busy(uint8_t prefix, uint16_t ident)
{
	mpt1327_call_t *call;

	if (is_group(prefix, ident))
		return 0;
	for (call = call_list; call; call = call->next) {
		if (call->state == CALL_CLEAR)
			continue;
		if (is_calling(call, prefix, ident) || is_called(call, prefix, ident) || include_asks(call, prefix, ident))
			return 1;
	}
	return 0;
}

/* What the called unit is told as the calling party */
static uint16_t call_calling_ident(const mpt1327_call_t *call)
{
	if (call->from_network)
		return IDENT_PABXI;
	return (call->request_ident == IDENT_IPFIXI) ? IDENT_IPFIXI : call->ident;
}

static void call_release_network(mpt1327_call_t *call, int cause)
{
	int callref = call->callref;

	if (!callref)
		return;
	call->callref = 0;
	call_up_release(callref, cause);
}

/* Give up a call that is not on the traffic channel. The caller gets the acknowledgement with this
 * reason (0: none), the network this cause. */
static void call_fail(mpt1327_call_t *call, enum mpt1327_codeword_type type, int qual, int cause)
{
	call_release_network(call, cause);
	unqueue_call(call->cc, call);
	if (!call->from_network)
		unqueue_progress(call->cc, call->prefix, call->request_ident, call->ident, 0);
	if (call->asked)
		queue_message(call->cc, NULL, SEND_AHYX, MPT_AHYX, call->called_prefix, call->called_ident, call_calling_ident(call));
	if (type && !call->from_network)
		queue_ack(call->cc, SEND_REJECT, type, qual, call->prefix, call->request_ident, call->ident);
	call_free(call);
}

/* End a call in any state. */
static void call_end(mpt1327_call_t *call, int cause)
{
	switch (call->state) {
	case CALL_CLEAR:
		return;
	case CALL_ACTIVE:
		call_release_network(call, cause);
		osmo_timer_del(&call->timer);
		include_free(call, 1);
		mpt1327_flush_queue(call->tc);
		call->tc->tx_sched.data_num = 0;
		unqueue_call(call->cc, call);
		call->tc->pressel_on = 0;
		call->sends = SEND_CLEAR;
		call_new_state(call, CALL_CLEAR);
		return;
	default:
		call_fail(call, MPT_ACKV, 0, cause);
	}
}

/* A radio unit leaves the traffic channel. Returns 0 if too few parties are left, the call must be ended then. */
static int call_leave(mpt1327_call_t *call, uint8_t prefix, uint16_t ident)
{
	int i = find_party(call, prefix, ident);

	include_left(call, prefix, ident);
	if (i >= 0)
		call->party[i] = call->party[--call->party_num];
	if (!enough_parties(call, call->callref != 0))
		return 0;
	LOGP(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) has left the call, the others stay.\n", prefix, ident);
	call->tc->pressel_on = call->data;
	return 1;
}

/* A radio unit is on the control channel, so it has left its call. */
static void call_abandoned(mpt1327_call_t *call, uint8_t prefix, uint16_t ident)
{
	LOGP(DMPT1327, LOGL_INFO, "Radio Unit is not in its call any more.\n");
	if (call->state == CALL_ACTIVE) {
		if (call_leave(call, prefix, ident))
			return;
		if (!call->party_num) {
			/* nobody is left who needs the clear-down */
			call_release_network(call, CAUSE_NORMAL);
			call_free(call);
			return;
		}
	}
	call_end(call, CAUSE_NORMAL);
}

/* Queue the channel allocation (MPT 1327 5.4) */
static void queue_gtc(mpt1327_call_t *call)
{
	mpt1327_codeword_t *codeword;
	uint16_t chan = mpt1327_channel2chan(call->tc->band, atoi(call->tc->sender.kanal));
	int i;

	for (i = 0; i < SEND_GTC; i++) {
		if (!call->to_network) {
			codeword = queue_message(call->cc, call, 1, MPT_GTC, call->called_prefix, call->called_ident, call_calling_ident(call));
			codeword->params[MPT_CHAN] = chan;
			codeword->params[MPT_D] = call->data;
		}
		/* the calling unit has a message of its own if it asked for a gateway, it follows in the next slot (9.2.2.5) */
		if (call->to_network || call->request_ident == IDENT_IPFIXI) {
			codeword = queue_message(call->cc, call, 1, MPT_GTC, call->prefix, call->request_ident, call->ident);
			codeword->params[MPT_CHAN] = chan;
			codeword->params[MPT_D] = call->data;
		}
	}
}

static void call_assign(mpt1327_call_t *call)
{
	osmo_timer_del(&call->timer);
	call_new_state(call, CALL_ASSIGN);
	queue_gtc(call);
}

static void call_restart_timer(mpt1327_call_t *call)
{
	if (call->data)
		osmo_timer_schedule(&call->timer, DATA_TIMEOUT);
	else if (sysdef.timeout)
		osmo_timer_schedule(&call->timer, sysdef.timeout, 0);
}

/* Give up everything that needs the control channel, except this call. */
static void control_channel_lost(mpt1327_t *cc, const mpt1327_call_t *except)
{
	mpt1327_call_t *call, *next;

	for (call = call_list; call; call = next) {
		next = call->next;
		if (call == except || call->cc != cc)
			continue;
		include_channel_lost(call);
		if (call->state == CALL_ACTIVE || call->state == CALL_CLEAR)
			continue;
		LOGP(DMPT1327, LOGL_NOTICE, "Control Channel becomes Traffic Channel, releasing a call that is being set up.\n");
		call_release_network(call, CAUSE_NOCHANNEL);
		call_free(call);
	}
	transfer_free_all(cc);
	mpt1327_flush_queue(cc);
}

/* The radio units are sent to the traffic channel. */
static void call_active(mpt1327_call_t *call)
{
	char connected_id[32];

	if (!call->from_network)
		add_party(call, call->prefix, call->ident);
	if (!call->to_network)
		add_party(call, call->called_prefix, call->called_ident);
	call_new_state(call, CALL_ACTIVE);
	mpt1327_set_dsp_mode(call->tc, DSP_MODE_TRAFFIC, 1);
	/* nobody answers for a group */
	if (call->from_network && call->group) {
		sprintf(connected_id, "%03d%04d", call->called_prefix, call->called_ident);
		call_up_answer(call->callref, connected_id);
	}
	/* a radio unit does not announce its transmissions in a data call */
	if (call->data)
		call->tc->pressel_on = 1;
	if (call->tc == call->cc)
		control_channel_lost(call->cc, call);
	call_restart_timer(call);
}

/* Ask the called unit for its availability. A call of the network has to be answered by the user. */
static void queue_ahy(mpt1327_call_t *call)
{
	mpt1327_codeword_t *codeword;

	codeword = queue_message(call->cc, call, 1, MPT_AHY, call->called_prefix, call->called_ident, call_calling_ident(call));
	codeword->params[MPT_D] = call->data;
	codeword->params[MPT_CHECK] = call->from_network;
	codeword->params[MPT_E] = call->emergency;
	call->asked = 1;
	call->tries--;
}

/* The called party of a radio unit's call is known. */
static void call_to_radio(mpt1327_call_t *call)
{
	struct mpt1327_transfer *transfer;

	/* the response to a message with the same calling party looks like the response to the call */
	transfer = find_transfer_to(call->called_prefix, call->called_ident, call_calling_ident(call));
	if (transfer)
		transfer_end(transfer, MPT_ACKV, 1);

	/* an emergency call is not delayed by the check (10.1.6), groups have none */
	if (call->group || call->emergency) {
		call_assign(call);
		return;
	}
	call->tries = TRIES_AHY;
	call_new_state(call, CALL_CHECK);
	queue_ahy(call);
}

static void ahyc_address(mpt1327_codeword_t *codeword, enum mpt1327_called_type type);

/*
 * Numbers given to the network
 */

static int pbx_offset = 1000;		/* MPT 1347 8.2: a short extension number is the received ident + 1000 */
static char pstn_prefix[16] = "";	/* digits in front of a PSTN number dialled in full */

int mpt1327_set_numbers(int offset, const char *prefix)
{
	if (offset < 0 || offset > 9999 || strlen(prefix) >= sizeof(pstn_prefix) || strspn(prefix, "0123456789*#") != strlen(prefix))
		return -EINVAL;
	pbx_offset = offset;
	strcpy(pstn_prefix, prefix);
	return 0;
}

/* leading digits taken off and digits put in front of a number given to the network */
static struct number_rule {
	char strip[16];
	char prefix[16];
} number_rules[2];

int mpt1327_set_number_rule(enum mpt1327_number_rule which, const char *strip, const char *prefix)
{
	if (strlen(strip) >= sizeof(number_rules[0].strip) || strspn(strip, "0123456789*#") != strlen(strip)
	 || strlen(prefix) >= sizeof(number_rules[0].prefix) || strspn(prefix, "0123456789*#") != strlen(prefix))
		return -EINVAL;
	strcpy(number_rules[which].strip, strip);
	strcpy(number_rules[which].prefix, prefix);
	return 0;
}

/* A number that does not begin with the digits to take off keeps all its digits. */
static void apply_number_rule(enum mpt1327_number_rule which, const char *number, char *result, size_t size)
{
	const struct number_rule *rule = &number_rules[which];
	size_t strip = strlen(rule->strip);

	if (strip && !strncmp(number, rule->strip, strip))
		number += strip;
	snprintf(result, size, "%s%s", rule->prefix, number);
}

/* The number as the network gets it, from the number as the radio unit has sent it. */
static const char *network_number(enum mpt1327_called_type type, const char *number)
{
	static char dialing[64];
	char sent[48];

	switch (type) {
	case CALLED_TYPE_PBX_SHORT:
		sprintf(sent, "%d", atoi(number) + pbx_offset);
		break;
	case CALLED_TYPE_PSTN_LONG1:
	case CALLED_TYPE_PSTN_LONG2:
		snprintf(sent, sizeof(sent), "%s%s", pstn_prefix, number);
		break;
	default:
		snprintf(sent, sizeof(sent), "%s", number);
	}
	apply_number_rule(NUMBER_RULE_CALLED, sent, dialing, sizeof(dialing));
	return dialing;
}

/* The number of a calling radio unit as the network gets it. */
static void network_caller(uint8_t prefix, uint16_t ident, char *caller_id, size_t size)
{
	char number[8];

	sprintf(number, "%03d%04d", prefix & 127, ident & 8191);
	apply_number_rule(NUMBER_RULE_CALLER, number, caller_id, size);
}

/* Ask the calling unit for the called number (9.1.1.3). */
static void queue_ahyc(mpt1327_call_t *call)
{
	mpt1327_codeword_t *codeword;

	codeword = queue_message(call->cc, call, 1, MPT_AHYC, call->prefix, call->request_ident, call->ident);
	ahyc_address(codeword, call->called_type);
	call->tries--;
}

static void call_to_network(mpt1327_call_t *call, uint8_t network_type, int network_id)
{
	char caller_id[32], id[16] = "";
	const char *dialing = network_number(call->called_type, call->called_number);

	LOGP(DMPT1327, LOGL_INFO, "Setup call to network, number %s.\n", dialing);
	call->to_network = 1;
	network_caller(call->prefix, call->ident, caller_id, sizeof(caller_id));
	if (network_id)
		sprintf(id, "%d", network_id);
	call->callref = call_up_setup(caller_id, dialing, network_type, id);
	call_assign(call);
}

static void call_timeout(void *data)
{
	mpt1327_call_t *call = data;

	switch (call->state) {
	case CALL_NUMBER:
		if (call->cc->rx_sched.call == call) {
			call->cc->rx_sched.call = NULL;
			call->cc->rx_sched.data_num = 0;
		}
		if (call->tries) {
			LOGP(DMPT1327, LOGL_INFO, "No number received, asking again.\n");
			queue_ahyc(call);
			break;
		}
		LOGP(DMPT1327, LOGL_INFO, "No number received, releasing.\n");
		call_fail(call, MPT_ACKV, 0, CAUSE_NORMAL);
		break;
	case CALL_CHECK:
		if (call->tries) {
			LOGP(DMPT1327, LOGL_INFO, "Called Radio Unit does not respond, calling again.\n");
			queue_ahy(call);
			break;
		}
		LOGP(DMPT1327, LOGL_INFO, "Called Radio Unit does not respond, releasing.\n");
		call_fail(call, MPT_ACKV, 0, CAUSE_OUTOFORDER);
		break;
	case CALL_RINGING:
		LOGP(DMPT1327, LOGL_INFO, "Called Radio Unit does not answer, releasing.\n");
		call_fail(call, MPT_ACKV, 0, CAUSE_NOANSWER);
		break;
	case CALL_ACTIVE:
		LOGP(DMPT1327, LOGL_NOTICE, "Release call, because of timeout on the Traffic Channel.\n");
		call_end(call, CAUSE_NORMAL);
		break;
	default:
		LOGP(DMPT1327, LOGL_ERROR, "Timeout in state %s, please fix!\n", call_state_name(call->state));
	}
}

static void call_check_timeout(void *data)
{
	mpt1327_call_t *call = data;

	if (call->state == CALL_ASSIGN || call->state == CALL_ACTIVE || call->state == CALL_CLEAR)
		return;
	/* the response would look like the one of the called unit */
	if (call->state == CALL_CHECK) {
		osmo_timer_schedule(&call->check.timer, RESPONSE_TIMEOUT);
		return;
	}
	if (caller_check_ask(&call->check, call->cc, call->prefix, call->request_ident, call->ident, call->emergency, call->data))
		return;
	LOGP(DMPT1327, LOGL_NOTICE, "Calling Radio Unit does not respond, releasing.\n");
	call_fail(call, 0, 0, CAUSE_NORMAL);
}

/*
 * Diverted calls (MPT 1327 12)
 */

/* The destination of a diversion */
typedef struct mpt1327_address {
	enum mpt1327_called_type type;
	uint8_t			prefix;		/* radio unit or group */
	uint16_t		ident;		/* the same, or IDENT1 of a prearranged number */
	int			exchange;	/* short extension number of an exchange */
	char			number[33];	/* digits of a number outside of the radio network */
} mpt1327_address_t;

typedef struct mpt1327_diversion {
	struct mpt1327_diversion *next;
	uint8_t			prefix;		/* radio unit or group whose calls are diverted */
	uint16_t		ident;
	int			data;		/* calls for data and messages, not for speech */
	mpt1327_address_t	to;
} mpt1327_diversion_t;

static mpt1327_diversion_t *diversion_list = NULL;

static mpt1327_diversion_t *find_diversion(uint8_t prefix, uint16_t ident, int data)
{
	mpt1327_diversion_t *diversion;

	for (diversion = diversion_list; diversion; diversion = diversion->next) {
		if (diversion->prefix == prefix && diversion->ident == ident && diversion->data == data)
			break;
	}
	return diversion;
}

static void diversion_free(mpt1327_diversion_t *diversion)
{
	mpt1327_diversion_t **diversionp;

	for (diversionp = &diversion_list; *diversionp != diversion; diversionp = &((*diversionp)->next))
		;
	*diversionp = diversion->next;
	free(diversion);
}

static void diversion_free_all(void)
{
	while (diversion_list)
		diversion_free(diversion_list);
}

static int is_address(const mpt1327_address_t *address, uint8_t prefix, uint16_t ident)
{
	return address->type == CALLED_TYPE_UNIT && address->prefix == prefix && address->ident == ident;
}

/* Check if diversions lead from this destination to the radio unit or group. */
static int leads_to(const mpt1327_address_t *address, uint8_t prefix, uint16_t ident, int data)
{
	const mpt1327_diversion_t *diversion;

	while (!is_address(address, prefix, ident)) {
		if (address->type != CALLED_TYPE_UNIT)
			return 0;
		diversion = find_diversion(address->prefix, address->ident, data);
		if (!diversion)
			return 0;
		address = &diversion->to;
	}
	return 1;
}

static void diversion_set(uint8_t prefix, uint16_t ident, int data, const mpt1327_address_t *to)
{
	mpt1327_diversion_t *diversion;

	diversion = find_diversion(prefix, ident, data);
	if (!diversion) {
		diversion = calloc(1, sizeof(*diversion));
		if (!diversion) {
			LOGP(DMPT1327, LOGL_ERROR, "No memory!\n");
			abort();
		}
		diversion->prefix = prefix;
		diversion->ident = ident;
		diversion->data = data;
		diversion->next = diversion_list;
		diversion_list = diversion;
	}
	diversion->to = *to;
}

static uint64_t digits_to_bcd(const char *digits, int num)
{
	uint64_t bcd = 0;
	const char *p;

	while (num--) {
		p = (*digits) ? strchr(mpt1327_bcd, *digits++) : NULL;
		/* 15: no digit */
		bcd = bcd << 4 | ((p) ? p - mpt1327_bcd : 0xf);
	}
	return bcd;
}

/* If the calls to this party are diverted, tell the calling unit the destination, it may call it then (9.2.1.4).
 * Returns 0 if they are not. The destination itself can still call the party. */
static int divert_request(mpt1327_t *channel, uint8_t prefix, uint16_t ident, uint8_t called_prefix, uint16_t called_ident, int data)
{
	mpt1327_diversion_t *diversion = find_diversion(called_prefix, called_ident, data);
	const mpt1327_address_t *to;
	mpt1327_message_t *message;
	uint16_t ident1 = 0;
	uint64_t words[3] = { 0, 0, 0 };
	int num = 0, i;

	if (!diversion || is_address(&diversion->to, prefix, ident))
		return 0;
	to = &diversion->to;

	switch (to->type) {
	case CALLED_TYPE_UNIT:
		if (to->prefix == prefix && is_group(to->prefix, to->ident) == is_group(called_prefix, called_ident)) {
			ident1 = to->ident;
			break;
		}
		ident1 = IDENT_IPFIXI;
		words[num++] = (uint64_t)is_group(to->prefix, to->ident) << 20 | to->prefix << 13 | to->ident;
		break;
	case CALLED_TYPE_PSTN_PRE:
		ident1 = to->ident;
		break;
	case CALLED_TYPE_PBX_SHORT:
		ident1 = IDENT_PABXI;
		words[num++] = 1ULL << 36 | to->exchange << 13 | atoi(to->number);
		break;
	case CALLED_TYPE_PBX_LONG:
		ident1 = IDENT_PABXI;
		words[num++] = digits_to_bcd(to->number, 9);
		break;
	default:
		ident1 = IDENT_PSTNGI;
		num = (strlen(to->number) + 10) / 11;
		for (i = 0; i < num; i++)
			words[i] = (uint64_t)(num - 1 - i) << 44 | digits_to_bcd(to->number + i * 11, 11);
	}

	LOGP(DMPT1327, LOGL_INFO, "Calls to %d/%d are diverted, telling it to Radio Unit (Prefix:%d Ident:%d).\n", called_prefix, called_ident, prefix, ident);
	message = append_message(channel, SEND_RESULT, MPT_ACKT, prefix, ident1, ident);
	memcpy(message->data, words, sizeof(words));
	message->data_num = num;
	/* a traffic channel has no slots */
	if (channel->dsp_mode == DSP_MODE_TRAFFIC)
		return 1;
	/* fill up the slot, no response follows in the next one */
	message->data_num = (num + 1) & ~1;
	for (i = 1; i < message->data_num; i += 2)
		message->data[i] |= DATA_ACCESS;
	return 1;
}

/*
 * Transactions of a radio unit on the control channel: status messages between radio units (MPT 1327 13.2),
 * short data messages (MPT 1327 14) and requests to divert calls (MPT 1327 12)
 */

enum transfer_state {
	TRANSFER_ADDRESS,	/* the calling unit is asked for the called number */
	TRANSFER_BLOCKED,	/* the calling unit is asked whose calls it wants to divert */
	TRANSFER_DATA,		/* the calling unit is asked for the short data message */
	TRANSFER_DELIVERY,	/* the message is sent to the called unit */
};

enum divert {
	DIVERT_NONE = 0,
	DIVERT_SET,
	DIVERT_CANCEL,
};

#define DIVERT_SPEECH	1
#define DIVERT_DATA	2

typedef struct mpt1327_transfer {
	struct mpt1327_transfer	*next;
	enum transfer_state	state;
	struct osmo_timer_list	timer;		/* waiting for a response */
	mpt1327_t		*cc;
	int			from_base;	/* the message is not from a radio unit */
	uint8_t			prefix;		/* calling unit */
	uint16_t		ident;
	uint16_t		request_ident;	/* IDENT1 of the acknowledgements to the calling unit */
	uint8_t			called_prefix;	/* called unit or group, or the one whose calls are diverted */
	uint16_t		called_ident;
	enum divert		divert;		/* a request to divert calls, not a message */
	int			divert_types;	/* DIVERT_SPEECH, DIVERT_DATA */
	int			third_party;	/* the calls of another radio unit or group */
	mpt1327_address_t	to;		/* destination of the diversion */
	int			status;		/* -1: short data message */
	int			slots;		/* length of the short data message */
	uint64_t		data[4];	/* contents of its data codewords */
	int			data_num;
	int			tries;		/* how often a request without response is sent again */
} mpt1327_transfer_t;

static mpt1327_transfer_t *transfer_list = NULL;

static void transfer_timeout(void *data);

static mpt1327_transfer_t *transfer_create(mpt1327_t *cc, uint8_t prefix, uint16_t ident)
{
	mpt1327_transfer_t *transfer;

	transfer = calloc(1, sizeof(*transfer));
	if (!transfer) {
		LOGP(DMPT1327, LOGL_ERROR, "No memory!\n");
		abort();
	}
	osmo_timer_setup(&transfer->timer, transfer_timeout, transfer);
	transfer->cc = cc;
	transfer->prefix = prefix;
	transfer->ident = ident;
	transfer->status = -1;
	transfer->next = transfer_list;
	transfer_list = transfer;
	return transfer;
}

/* Nothing is expected from the calling unit any more. */
static void transfer_received(mpt1327_transfer_t *transfer)
{
	osmo_timer_del(&transfer->timer);
	if (transfer->cc->rx_sched.transfer == transfer) {
		transfer->cc->rx_sched.transfer = NULL;
		transfer->cc->rx_sched.data_num = 0;
	}
}

static void transfer_free(mpt1327_transfer_t *transfer)
{
	mpt1327_message_t **messagep = &transfer->cc->queue, *message;
	mpt1327_transfer_t **transferp;

	transfer_received(transfer);
	while ((message = *messagep)) {
		if (message->transfer != transfer) {
			messagep = &message->next;
			continue;
		}
		*messagep = message->next;
		free(message);
	}
	for (transferp = &transfer_list; *transferp != transfer; transferp = &((*transferp)->next))
		;
	*transferp = transfer->next;
	free(transfer);
}

/* NULL: of every control channel */
static void transfer_free_all(const mpt1327_t *cc)
{
	mpt1327_transfer_t *transfer, *next;

	for (transfer = transfer_list; transfer; transfer = next) {
		next = transfer->next;
		if (!cc || transfer->cc == cc)
			transfer_free(transfer);
	}
}

static mpt1327_transfer_t *find_transfer_from(uint8_t prefix, uint16_t ident)
{
	mpt1327_transfer_t *transfer;

	for (transfer = transfer_list; transfer; transfer = transfer->next) {
		if (!transfer->from_base && transfer->prefix == prefix && transfer->ident == ident)
			break;
	}
	return transfer;
}

/* What the called unit is told as the calling party. A status message has the prefix in a data codeword. */
static uint16_t transfer_calling_ident(const mpt1327_transfer_t *transfer)
{
	return (transfer->status >= 0 && transfer->request_ident == IDENT_IPFIXI) ? IDENT_IPFIXI : transfer->ident;
}

/* The message that is being sent to this unit with this calling party */
static mpt1327_transfer_t *find_transfer_to(uint8_t prefix, uint16_t ident1, uint16_t ident2)
{
	mpt1327_transfer_t *transfer;

	for (transfer = transfer_list; transfer; transfer = transfer->next) {
		if (transfer->state == TRANSFER_DELIVERY && transfer->called_prefix == prefix && transfer->called_ident == ident1 && transfer_calling_ident(transfer) == ident2)
			break;
	}
	return transfer;
}

/* End with an acknowledgement to the calling unit. */
static void transfer_end(mpt1327_transfer_t *transfer, enum mpt1327_codeword_type type, int qual)
{
	const char *what = (transfer->divert) ? "Diversion" : (transfer->status < 0) ? "Short data message" : "Status message";
	const char *result;

	switch (type) {
	case MPT_ACK:
		result = (transfer->divert == DIVERT_CANCEL) ? "is cancelled" : (is_group(transfer->called_prefix, transfer->called_ident)) ? "was sent" : "was accepted";
		break;
	case MPT_ACKV:
		result = (qual) ? "failed, the called unit is busy or refuses it" : "failed, no response";
		break;
	default:
		result = (qual) ? "failed, the called unit cannot take it now" : "failed, it is not possible for this address";
	}
	LOGP(DMPT1327, LOGL_NOTICE, "%s from %d/%d %s %d/%d %s.\n", what, transfer->prefix, transfer->ident, (transfer->divert) ? "for" : "to", transfer->called_prefix, transfer->called_ident, result);
	if (!transfer->from_base)
		queue_ack(transfer->cc, SEND_RESULT, type, qual, transfer->prefix, transfer->request_ident, transfer->ident);
	transfer_free(transfer);
}

/* DESC and SLOTS of AHYC for the address of this type (5.5.3.2.8) */
static void ahyc_address(mpt1327_codeword_t *codeword, enum mpt1327_called_type type)
{
	codeword->params[MPT_SLOTS] = (type == CALLED_TYPE_PSTN_LONG2) ? 2 : 1;
	codeword->params[MPT_DESC] = (type == CALLED_TYPE_PSTN_LONG1 || type == CALLED_TYPE_PSTN_LONG2) ? 1 : (type == CALLED_TYPE_PBX_LONG) ? 2 : 0;
}

/* Ask the calling unit for an address or for the short data message. */
static void queue_transfer_ahyc(mpt1327_transfer_t *transfer)
{
	mpt1327_message_t *message;
	uint16_t ident1 = (transfer->state == TRANSFER_DATA) ? IDENT_SDMI : (transfer->state == TRANSFER_BLOCKED) ? IDENT_DIVERTI : transfer->request_ident;

	message = append_message(transfer->cc, 1, MPT_AHYC, transfer->prefix, ident1, transfer->ident);
	message->transfer = transfer;
	if (transfer->state == TRANSFER_DATA)
		message->codeword.params[MPT_SLOTS] = transfer->slots;
	else
		ahyc_address(&message->codeword, (transfer->state == TRANSFER_ADDRESS) ? transfer->to.type : CALLED_TYPE_UNIT);
	transfer->tries--;
}

/* Queue the message to the called unit or group. */
static mpt1327_message_t *queue_delivery(mpt1327_transfer_t *transfer, int sends)
{
	mpt1327_message_t *message;
	int group = is_group(transfer->called_prefix, transfer->called_ident);
	int i;

	message = append_message(transfer->cc, sends, (transfer->status < 0) ? MPT_HEAD : MPT_AHYQ, transfer->called_prefix, transfer->called_ident, transfer_calling_ident(transfer));
	if (transfer->status >= 0) {
		message->codeword.params[MPT_STATUS] = transfer->status;
		if (transfer_calling_ident(transfer) == IDENT_IPFIXI) {
			message->data[0] = (transfer->prefix << 13) | transfer->ident;
			message->data_num = 2;
		}
		return message;
	}
	message->codeword.params[MPT_PREFIX2] = transfer->prefix;
	message->codeword.params[MPT_LEN] = transfer->data_num - 1;
	memcpy(message->data, transfer->data, sizeof(message->data));
	/* fill up the slot */
	message->data_num = (transfer->data_num + 1) & ~1;
	/* the second and fourth codeword tell if the slot after them is free (5.6.2), a group does not respond in it */
	for (i = 1; i < message->data_num; i += 2) {
		message->data[i] &= ~DATA_ACCESS;
		if (group)
			message->data[i] |= DATA_ACCESS;
	}
	return message;
}

static void transfer_deliver_again(mpt1327_transfer_t *transfer)
{
	osmo_timer_del(&transfer->timer);
	if (!transfer->tries) {
		transfer_end(transfer, MPT_ACKV, 0);
		return;
	}
	transfer->tries--;
	queue_delivery(transfer, 1)->transfer = transfer;
}

/* Check if the called party can get the message. If not, the transfer is ended. */
static int transfer_check(mpt1327_transfer_t *transfer)
{
	uint8_t prefix = transfer->called_prefix;
	uint16_t ident = transfer->called_ident;

	/* the base station itself */
	if (ident == IDENT_TSCI && transfer->status < 0)
		return 1;
	/* the status values 0 and 31 ask for a speech call (12) */
	if (!transfer->from_base && divert_request(transfer->cc, transfer->prefix, transfer->ident, prefix, ident, transfer->status != 0 && transfer->status != 31)) {
		transfer_free(transfer);
		return 0;
	}
	/* there is no status message to a group (13.2.2.1) */
	if (((ident < 1 || ident > IDENT_LAST) && ident != IDENT_ALLI) || (prefix == transfer->prefix && ident == transfer->ident) || (transfer->status >= 0 && is_group(prefix, ident))) {
		transfer_end(transfer, MPT_ACKX, 0);
		return 0;
	}
	/* two messages to a unit need different calling parties to tell the responses apart */
	if (is_busy(prefix, ident) || find_transfer_to(prefix, ident, transfer_calling_ident(transfer))) {
		transfer_end(transfer, MPT_ACKV, 1);
		return 0;
	}
	return 1;
}

/* The message is complete, send it to the called party. */
static void transfer_deliver(mpt1327_transfer_t *transfer)
{
	char text[SHORT_DATA_TEXT];

	if (!transfer_check(transfer))
		return;
	if (transfer->status < 0) {
		mpt1327_data_to_text(transfer->data, transfer->data_num, text);
		LOGP(DMPT1327, LOGL_NOTICE, "Short data message from %d/%d to %d/%d: %s\n", transfer->prefix, transfer->ident, transfer->called_prefix, transfer->called_ident, text);
		if (transfer->called_ident == IDENT_TSCI) {
			transfer_end(transfer, MPT_ACK, 0);
			return;
		}
		/* a group does not respond (14.1.7) */
		if (is_group(transfer->called_prefix, transfer->called_ident)) {
			queue_delivery(transfer, SEND_GROUP);
			transfer_end(transfer, MPT_ACK, 0);
			return;
		}
	}
	transfer->state = TRANSFER_DELIVERY;
	transfer->tries = TRIES_DELIVERY;
	transfer_deliver_again(transfer);
}

static void transfer_ask(mpt1327_transfer_t *transfer, enum transfer_state state)
{
	transfer->state = state;
	transfer->tries = TRIES_AHYC;
	queue_transfer_ahyc(transfer);
}

static void transfer_timeout(void *data)
{
	mpt1327_transfer_t *transfer = data;

	if (transfer->state == TRANSFER_DELIVERY) {
		transfer_deliver_again(transfer);
		return;
	}
	transfer_received(transfer);
	if (!transfer->tries) {
		transfer_end(transfer, MPT_ACKV, 0);
		return;
	}
	queue_transfer_ahyc(transfer);
}

/* The request to divert calls or to cancel a diversion is complete. */
static void divert_complete(mpt1327_transfer_t *transfer)
{
	uint8_t prefix = transfer->called_prefix;
	uint16_t ident = transfer->called_ident;
	const mpt1327_address_t *to = &transfer->to;
	mpt1327_diversion_t *diversion;
	int own = (prefix == transfer->prefix && ident == transfer->ident);
	int invalid, data;

	invalid = (ident < 1 || ident > IDENT_LAST || (!own && !is_dispatcher(transfer->prefix, transfer->ident)));
	if (transfer->divert == DIVERT_SET) {
		if (to->type == CALLED_TYPE_UNIT)
			invalid |= (to->ident < 1 || to->ident > IDENT_LAST);
		else if (to->type != CALLED_TYPE_PSTN_PRE)
			invalid |= !to->number[0];
	}
	for (data = 0; data < 2 && !invalid; data++) {
		if (transfer->divert == DIVERT_SET && (transfer->divert_types & (data ? DIVERT_DATA : DIVERT_SPEECH)))
			invalid = leads_to(to, prefix, ident, data);
	}
	if (invalid) {
		transfer_end(transfer, MPT_ACKX, 0);
		return;
	}

	for (data = 0; data < 2; data++) {
		if (!(transfer->divert_types & (data ? DIVERT_DATA : DIVERT_SPEECH)))
			continue;
		if (transfer->divert == DIVERT_SET) {
			diversion_set(prefix, ident, data, to);
			continue;
		}
		diversion = find_diversion(prefix, ident, data);
		if (diversion)
			diversion_free(diversion);
	}
	transfer_end(transfer, MPT_ACK, 0);
}

/* The address that was asked for is complete. */
static void transfer_address_received(mpt1327_transfer_t *transfer)
{
	transfer_received(transfer);
	if (!transfer->divert)
		transfer_deliver(transfer);
	else if (transfer->state == TRANSFER_ADDRESS && transfer->third_party)
		transfer_ask(transfer, TRANSFER_BLOCKED);
	else
		divert_complete(transfer);
}

/* Send a status message of the base station to a radio unit. */
int mpt1327_send_status(uint8_t prefix, uint16_t ident, int status)
{
	mpt1327_t *cc = search_cc();
	mpt1327_transfer_t *transfer;

	if (status < 0 || status > 31 || ident < 1 || ident > IDENT_LAST || is_group(prefix, ident))
		return -EINVAL;
	if (!cc || cc->dsp_mode != DSP_MODE_CONTROL || is_busy(prefix, ident) || find_transfer_to(prefix, ident, IDENT_TSCI))
		return -EBUSY;
	transfer = transfer_create(cc, prefix, IDENT_TSCI);
	transfer->from_base = 1;
	transfer->status = status;
	transfer->called_prefix = prefix;
	transfer->called_ident = ident;
	transfer_deliver(transfer);
	return 0;
}

/* Send a text of the base station to a radio unit, a group or all of them. */
int mpt1327_send_text(uint8_t prefix, uint16_t ident, const char *text)
{
	mpt1327_t *cc = search_cc();
	mpt1327_transfer_t *transfer;
	uint64_t data[4] = { 0, 0, 0, 0 };
	int num;

	num = mpt1327_text_to_data(text, data);
	if (num < 0 || ((ident < 1 || ident > IDENT_LAST) && ident != IDENT_ALLI))
		return -EINVAL;
	if (!cc || cc->dsp_mode != DSP_MODE_CONTROL || is_busy(prefix, ident) || find_transfer_to(prefix, ident, IDENT_TSCI))
		return -EBUSY;
	transfer = transfer_create(cc, prefix, IDENT_TSCI);
	transfer->from_base = 1;
	transfer->called_prefix = prefix;
	transfer->called_ident = ident;
	memcpy(transfer->data, data, sizeof(transfer->data));
	transfer->data_num = num;
	transfer_deliver(transfer);
	return 0;
}

/*
 * Another party joins a call that is on the traffic channel (MPT 1327 11)
 */

typedef struct mpt1327_include {
	struct osmo_timer_list	timer;		/* waiting for a response */
	uint8_t			prefix;		/* radio unit that has requested it */
	uint16_t		ident;
	uint16_t		request_ident;	/* IDENT1 of the messages to this radio unit */
	mpt1327_address_t	to;		/* the party that shall join */
	int			check;		/* the party is asked for its availability, before that the requesting unit for the address */
	int			tries;		/* how often a request without response is sent again */
} mpt1327_include_t;

/* Forget the request. Tell a radio unit that was asked already that it is not needed. */
static void include_free(mpt1327_call_t *call, int cancel)
{
	mpt1327_include_t *include = call->include;
	mpt1327_message_t **messagep = &call->cc->queue, *message;

	if (!include)
		return;
	call->include = NULL;
	osmo_timer_del(&include->timer);
	unqueue_call(call->tc, call);
	call->tc->rx_sched.data_num = 0;
	/* the channel allocations of this call stay in the queue */
	while ((message = *messagep)) {
		if (message->call != call || message->codeword.type != MPT_AHY) {
			messagep = &message->next;
			continue;
		}
		*messagep = message->next;
		free(message);
	}
	if (cancel && include->check)
		queue_message(call->cc, NULL, SEND_AHYX, MPT_AHYX, include->to.prefix, include->to.ident, IDENT_INCI);
	free(include);
}

/* End the request with an acknowledgement to the radio unit. */
static void include_end(mpt1327_call_t *call, enum mpt1327_codeword_type type, int qual, int cancel)
{
	mpt1327_include_t *include = call->include;

	LOGP(DMPT1327, LOGL_NOTICE, "Request of %d/%d to let another party join its call %s.\n", include->prefix, include->ident, (type == MPT_ACK) ? "was successful" : "failed");
	queue_ack(call->tc, SEND_RESULT, type, qual, include->prefix, include->request_ident, include->ident);
	include_free(call, cancel);
}

/* Without the control channel a radio unit that is asked to join cannot respond. */
static void include_channel_lost(mpt1327_call_t *call)
{
	if (call->include && call->include->check)
		include_end(call, MPT_ACKX, 1, 0);
}

/* The radio unit leaves the call, its request is void. */
static void include_left(mpt1327_call_t *call, uint8_t prefix, uint16_t ident)
{
	if (call->include && call->include->prefix == prefix && call->include->ident == ident)
		include_free(call, 1);
}

/* Check if this radio unit is asked to join the call. */
static int include_asks(const mpt1327_call_t *call, uint8_t prefix, uint16_t ident)
{
	return call->include && call->include->check && is_address(&call->include->to, prefix, ident);
}

/* Ask for the address or for the availability of the party. */
static void include_ask(mpt1327_call_t *call)
{
	mpt1327_include_t *include = call->include;
	mpt1327_message_t *message;

	include->tries--;
	if (!include->check) {
		ahyc_address(queue_message(call->tc, call, 1, MPT_AHYC, include->prefix, include->request_ident, include->ident), include->to.type);
		return;
	}
	message = append_message(call->cc, 1, MPT_AHY, include->to.prefix, include->to.ident, IDENT_INCI);
	message->call = call;
	message->codeword.params[MPT_D] = call->data;
	/* the address of the requesting unit (5.5.3.2.1), a second codeword fills up the slot */
	message->codeword.params[MPT_AD] = 1;
	message->data[0] = include->prefix << 13 | include->ident;
	message->data_num = 2;
}

static void include_timeout(void *data)
{
	mpt1327_call_t *call = data;

	call->tc->rx_sched.data_num = 0;
	if (call->include->tries)
		include_ask(call);
	else
		include_end(call, MPT_ACKV, 0, 1);
}

/* Send a radio unit or a group to the traffic channel of the call. */
static void include_gtc(mpt1327_call_t *call, uint8_t prefix, uint16_t ident)
{
	mpt1327_codeword_t *codeword;

	codeword = queue_message(call->cc, call, SEND_GTC, MPT_GTC, prefix, ident, IDENT_INCI);
	codeword->params[MPT_CHAN] = mpt1327_channel2chan(call->tc->band, atoi(call->tc->sender.kanal));
	codeword->params[MPT_D] = call->data;
}

static void include_join(mpt1327_call_t *call)
{
	const mpt1327_address_t *to = &call->include->to;

	add_party(call, to->prefix, to->ident);
	include_gtc(call, to->prefix, to->ident);
	include_end(call, MPT_ACK, 0, 0);
}

/* A number outside of the radio network. The call has one link to it. */
static void include_network(mpt1327_call_t *call)
{
	const mpt1327_include_t *include = call->include;
	const mpt1327_address_t *to = &include->to;
	int pbx = (to->type == CALLED_TYPE_PBX_SHORT || to->type == CALLED_TYPE_PBX_LONG);
	char caller_id[32], id[16] = "";

	/* the radio unit has not heard our response */
	if (call->callref && to->number[0] && !strcmp(call->called_number, to->number)) {
		include_end(call, MPT_ACK, 0, 0);
		return;
	}
	if (call->callref || !to->number[0]) {
		include_end(call, MPT_ACKX, 0, 0);
		return;
	}
	strcpy(call->called_number, to->number);
	network_caller(include->prefix, include->ident, caller_id, sizeof(caller_id));
	if (to->type == CALLED_TYPE_PBX_SHORT)
		sprintf(id, "%d", to->exchange);
	call->callref = call_up_setup(caller_id, network_number(to->type, to->number), (pbx) ? OSMO_CC_NETWORK_MPT1327_PBX : OSMO_CC_NETWORK_MPT1327_PSTN, id);
	include_end(call, MPT_ACK, 0, 0);
}

/* The address of the party is complete. */
static void include_address_received(mpt1327_call_t *call)
{
	mpt1327_include_t *include = call->include;
	const mpt1327_address_t *to = &include->to;

	osmo_timer_del(&include->timer);
	call->tc->rx_sched.data_num = 0;

	if (to->type != CALLED_TYPE_UNIT) {
		include_network(call);
		return;
	}
	if (to->ident < 1 || to->ident > IDENT_LAST || (to->prefix == include->prefix && to->ident == include->ident)) {
		include_end(call, MPT_ACKX, 0, 0);
		return;
	}
	/* a combined channel is no control channel during the call */
	if (call->cc->dsp_mode != DSP_MODE_CONTROL) {
		include_end(call, MPT_ACKX, 1, 0);
		return;
	}
	/* a party of this call: the channel allocation is repeated (11) */
	if (find_party(call, to->prefix, to->ident) >= 0) {
		include_gtc(call, to->prefix, to->ident);
		include_end(call, MPT_ACK, 0, 0);
		return;
	}
	if (divert_request(call->tc, include->prefix, include->ident, to->prefix, to->ident, call->data)) {
		include_free(call, 0);
		return;
	}
	if (is_busy(to->prefix, to->ident)) {
		include_end(call, MPT_ACKV, 1, 0);
		return;
	}
	if (call->party_num == MAX_PARTIES) {
		include_end(call, MPT_ACKX, 1, 0);
		return;
	}
	if (is_group(to->prefix, to->ident)) {
		include_join(call);
		return;
	}
	queue_ack(call->tc, 1, MPT_ACKI, 1, include->prefix, include->request_ident, include->ident);
	include->check = 1;
	include->tries = TRIES_AHY;
	include_ask(call);
}

/* A radio unit on the traffic channel wants another party to join (RQS). */
static void receive_include(mpt1327_call_t *call, const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident1 = codeword->params[MPT_IDENT1];
	uint16_t ident = codeword->params[MPT_IDENT2];
	int ext = codeword->params[MPT_EXT];
	uint16_t request_ident = (ext) ? IDENT_PABXI : ident1;
	mpt1327_include_t *include = call->include;

	LOGP(DMPT1327, LOGL_NOTICE, "Radio Unit (Prefix:%d Ident:%d) wants Ident:%d to join its call.\n", prefix, ident, ident1);

	if (include && (include->prefix != prefix || include->ident != ident)) {
		/* one request at a time */
		queue_ack(call->tc, SEND_RESULT, MPT_ACKX, 1, prefix, request_ident, ident);
		return;
	}
	if (include && include->request_ident == request_ident) {
		/* the radio unit has not heard our response */
		if (include->check)
			queue_ack(call->tc, 1, MPT_ACKI, 1, prefix, request_ident, ident);
		else if (!is_queued(call->tc, call) && include->tries)
			include_ask(call);
		return;
	}
	include_free(call, 1);

	include = calloc(1, sizeof(*include));
	if (!include) {
		LOGP(DMPT1327, LOGL_ERROR, "No memory!\n");
		abort();
	}
	call->include = include;
	osmo_timer_setup(&include->timer, include_timeout, call);
	include->prefix = prefix;
	include->ident = ident;
	include->request_ident = request_ident;
	include->to.type = CALLED_TYPE_UNIT;
	include->to.prefix = prefix;
	include->to.ident = ident1;

	if (ext) {
		include->to.type = CALLED_TYPE_PBX_SHORT;
		include->to.exchange = ((codeword->params[MPT_FLAG1] << 1) | codeword->params[MPT_FLAG2]) + 1;
		/* without a number the request is refused */
		if (ident1 <= IDENT_LAST_EXTENSION)
			sprintf(include->to.number, "%d", ident1);
	} else if (ident1 >= IDENT_PSTNSI1 && ident1 < IDENT_PSTNSI1 + 15) {
		include->to.type = CALLED_TYPE_PSTN_PRE;
		sprintf(include->to.number, "%d", ident1 - IDENT_PSTNSI1 + 1);
	} else if (ident1 == IDENT_IPFIXI || ident1 == IDENT_PABXI || ident1 == IDENT_PSTNGI) {
		if (ident1 == IDENT_PABXI)
			include->to.type = CALLED_TYPE_PBX_LONG;
		else if (ident1 == IDENT_PSTNGI)
			include->to.type = (codeword->params[MPT_FLAG1]) ? CALLED_TYPE_PSTN_LONG2 : CALLED_TYPE_PSTN_LONG1;
		include->tries = TRIES_AHYC;
		include_ask(call);
		return;
	}
	include_address_received(call);
}

/* The radio unit gives up its request (RQX), this is acknowledged in any case. */
static void receive_include_cancel(mpt1327_call_t *call, const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident = codeword->params[MPT_IDENT2];

	include_left(call, prefix, ident);
	queue_ack(call->tc, SEND_RESULT, MPT_ACK, 1, prefix, codeword->params[MPT_IDENT1], ident);
}

/* The response of a radio unit that is asked to join a call */
static void receive_include_ack(const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident = codeword->params[MPT_IDENT1];
	mpt1327_call_t *call;

	for (call = call_list; call; call = call->next) {
		if (include_asks(call, prefix, ident))
			break;
	}
	if (!call) {
		LOGP(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) responds, but no call waits for it.\n", prefix, ident);
		return;
	}
	switch (codeword->type) {
	case MPT_ACK:
		include_join(call);
		break;
	case MPT_ACKX:
		include_end(call, MPT_ACKX, 0, 0);
		break;
	case MPT_ACKV:
		include_end(call, MPT_ACKV, 1, 0);
		break;
	default:
		;
	}
}

/*
 * Transmission
 */

/* Aloha number: slots of the frame, GTC has its own coding (MPT 1327 table 7-1) */
static int aloha_number(enum mpt1327_codeword_type type, int length)
{
	if (type != MPT_GTC)
		return length;
	switch (length) {
	case 1:
		return 1;
	case 3:
		return 2;
	case 6:
		return 3;
	default:
		return 0;
	}
}

static int has_aloha_number(enum mpt1327_codeword_type type)
{
	return type == MPT_GTC || (type >= MPT_ALH && type <= MPT_ALHF) || (type >= MPT_ACK && type <= MPT_ACKB);
}

/* What follows from a message that is sent now */
static void message_sent(mpt1327_t *mpt1327, mpt1327_call_t *call, mpt1327_transfer_t *transfer, const mpt1327_codeword_t *codeword)
{
	if (transfer)
		osmo_timer_schedule(&transfer->timer, RESPONSE_TIMEOUT);

	/* another party shall join the call */
	if (call && call->state == CALL_ACTIVE) {
		if (codeword->type != MPT_GTC)
			osmo_timer_schedule(&call->include->timer, INCLUDE_TIMEOUT);
		return;
	}

	switch (codeword->type) {
	case MPT_AHYC:
		mpt1327->rx_sched.call = call;
		mpt1327->rx_sched.transfer = transfer;
		if (call)
			osmo_timer_schedule(&call->timer, RESPONSE_TIMEOUT);
		/* the response has more slots than the one after this message */
		mpt1327->tx_sched.dummy_slot = codeword->params[MPT_SLOTS] - 1;
		break;
	case MPT_AHY:
		if (call)
			osmo_timer_schedule(&call->timer, RESPONSE_TIMEOUT);
		break;
	case MPT_GTC:
		/* a combined channel stays control channel until everybody was told to change */
		if (call->state == CALL_ASSIGN && (call->tc != mpt1327 || !is_queued(mpt1327, call)))
			call_active(call);
		break;
	default:
		;
	}
}

/* Take the next message of the queue; 0: none */
static int send_queued(mpt1327_t *mpt1327, mpt1327_codeword_t *codeword)
{
	mpt1327_message_t **messagep, *message;
	mpt1327_call_t *call;
	mpt1327_transfer_t *transfer;

	for (messagep = &mpt1327->queue; (message = *messagep); messagep = &message->next) {
		/* the response to AHYC has no address: one at a time */
		if (message->codeword.type != MPT_AHYC || (!mpt1327->rx_sched.call && !mpt1327->rx_sched.transfer))
			break;
	}
	if (!message)
		return 0;

	*codeword = message->codeword;
	memcpy(mpt1327->tx_sched.data, message->data, sizeof(mpt1327->tx_sched.data));
	mpt1327->tx_sched.data_num = message->data_num;
	mpt1327->tx_sched.data_count = 0;
	call = message->call;
	transfer = message->transfer;
	if (!--message->sends) {
		*messagep = message->next;
		free(message);
	}
	message_sent(mpt1327, call, transfer, codeword);
	return 1;
}

/* Another slot begins, it may be the first one of a frame. */
static void next_slot(mpt1327_tx_sched_t *sched)
{
	/* count slots for each broadcast */
	if (sched->bcast_count < sysdef.bcast_slots)
		sched->bcast_count++;
	/* count slots in frame */
	if (!sched->frame_length || sched->frame_count == sched->frame_length) {
		sched->frame_length = sysdef.framelength;
		sched->frame_count = 0;
	}
}

/* Next codeword of the control channel: CCSC and address codewords in turn, after a start sequence.
 * The address codeword of a frame's first slot tells the number of slots for random access.
 * The data codewords of a message take the place of the codewords in the next slots (3.3.3.2). */
static int send_codeword_control(mpt1327_t *mpt1327, mpt1327_codeword_t *codeword)
{
	mpt1327_tx_sched_t *sched = &mpt1327->tx_sched;

	if (sched->data_count < sched->data_num && (sched->state == SCHED_STATE_CC_ADDR || sched->state == SCHED_STATE_CC_DATA)) {
		if (!(sched->data_count & 1)) {
			next_slot(sched);
			if (sched->frame_count == 0)
				sched->frame_length = 1;
			sched->frame_count++;
		}
		codeword->type = MPT_HEAD_DT;
		codeword->params[MPT_RSA] = sched->data[sched->data_count] / DATA_ACCESS;
		codeword->params[MPT_PARAMETERS] = sched->data[sched->data_count] % DATA_ACCESS;
		sched->data_count++;
		sched->state = SCHED_STATE_CC_DATA;
		return 0;
	}

	/* CC scheduler, the sched_state is what we have sent */
	switch (sched->state) {
	case SCHED_STATE_CC_ADDR:
	case SCHED_STATE_CC_DATA:
		waiting_serve(mpt1327);
		codeword->type = MPT_CCSC;
		codeword->params[MPT_SYS] = sysdef.sys;
		sched->state = SCHED_STATE_CC_CCSC;
		return 0;
	case SCHED_STATE_CC_STARTUP:
	case SCHED_STATE_CC_CCSC:
		break;
	default:
		/* on dirty state (e.g. changing from TC to CC), we start control channel framing */
		codeword->type = MPT_START_SYNC;
		sched->frame_length = 0;
		sched->state = SCHED_STATE_CC_STARTUP;
		return 0;
	}

	next_slot(sched);
	sched->state = SCHED_STATE_CC_ADDR;

	if (sched->dummy_slot) {
		/* reserve one more slot for a response */
		sched->dummy_slot--;
		codeword->type = MPT_AHY;
		codeword->params[MPT_PFIX] = 0x2a; /* just some alternating pattern (ignored) */
		codeword->params[MPT_IDENT1] = IDENT_DUMMYI;
		codeword->params[MPT_IDENT2] = IDENT_DUMMYI;
	} else if (send_queued(mpt1327, codeword)) {
		/* the next slot is a frame of its own for the reply of the addressed unit (8.3.1) */
		if (codeword->type == MPT_ALHR) {
			sched->frame_length = 1;
			sched->frame_count = 0;
		}
	} else if (sched->bcast_count == sysdef.bcast_slots && (sched->frame_count > 0 || sched->frame_length == 1)) {
		sched->bcast_count = 0;
		codeword->type = MPT_BCAST2;
		codeword->params[MPT_SYS] = sysdef.sys;
		codeword->params[MPT_IVAL] = sysdef.per;
		if (!sysdef.per)
			codeword->params[MPT_PER] = 1;
		if (!sysdef.pon)
			codeword->params[MPT_PON] = 1;
	} else {
		codeword->type = MPT_ALH;
		codeword->params[MPT_PFIX] = 0x2a; /* just some alternating pattern (ignored) */
		codeword->params[MPT_IDENT1] = 0x1555; /* dito */
		codeword->params[MPT_CHAN4] = mpt1327_channel2chan(mpt1327->band, atoi(mpt1327->sender.kanal)) & 0xf;
		codeword->params[MPT_WT] = (sysdef.wt < 5) ? sysdef.wt : sysdef.wt / 5 + 4;
	}

	/* a message without this number makes the frame one slot long */
	if (sched->frame_count == 0) {
		if (has_aloha_number(codeword->type))
			codeword->params[MPT_N] = aloha_number(codeword->type, sched->frame_length);
		else
			sched->frame_length = 1;
	}
	sched->frame_count++;

	return 0;
}

/* schedule messages on traffic channel
 *
 * a message is a SYNT, an ADDR codeword and its data codewords. the messages of
 * the queue are sent during the call, the clear-down is repeated as often as the
 * call demands. there is no codeword otherwise. returns the number of bits.
 */
static int send_codeword_traffic(mpt1327_t *mpt1327, mpt1327_codeword_t *codeword)
{
	mpt1327_tx_sched_t *sched = &mpt1327->tx_sched;
	mpt1327_call_t *call = mpt1327->call;
	int clear = (call && call->state == CALL_CLEAR);

	if (!call || (!clear && call->state != CALL_ACTIVE)) {
		sched->state = SCHED_STATE_TC_IDLE;
		return 0;
	}

	/* TC scheduler */
	if (sched->state != SCHED_STATE_TC_SYNT) {
		if (sched->data_count < sched->data_num) {
			codeword->type = MPT_HEAD_DT;
			codeword->params[MPT_RSA] = sched->data[sched->data_count] / DATA_ACCESS;
			codeword->params[MPT_PARAMETERS] = sched->data[sched->data_count] % DATA_ACCESS;
			sched->data_count++;
			sched->state = SCHED_STATE_TC_DATA;
			return 64;
		}
		if ((clear) ? !call->sends : !mpt1327->queue) {
			/* one more bit ends the transmission (3.1.4) */
			if (sched->state == SCHED_STATE_TC_ADDR || sched->state == SCHED_STATE_TC_DATA) {
				codeword->type = MPT_FILLER;
				sched->state = SCHED_STATE_TC_IDLE;
				return 1;
			}
			if (clear) {
				LOGP_CHAN(DMPT1327, LOGL_INFO, "Done sending clear down on traffic channel, releasing\n");
				call_free(call);
			}
			return 0;
		}
		if (clear)
			call->sends--;
		/* a message that follows another one is preceded by bit reversals only (3.3.2) */
		codeword->type = (sched->state == SCHED_STATE_TC_ADDR || sched->state == SCHED_STATE_TC_DATA) ? MPT_NEXT_SYNT : MPT_START_SYNT;
		sched->state = SCHED_STATE_TC_SYNT;
		return (codeword->type == MPT_START_SYNT) ? TC_LET_BITS + 32 : 64;
	}

	if (!clear) {
		if (!send_queued(mpt1327, codeword)) {
			sched->state = SCHED_STATE_TC_IDLE;
			return 0;
		}
		sched->state = SCHED_STATE_TC_ADDR;
		return 64;
	}

	codeword->type = MPT_CLEAR;
	codeword->params[MPT_CHAN] = mpt1327_channel2chan(mpt1327->band, atoi(mpt1327->sender.kanal));
	codeword->params[MPT_CONT] = mpt1327_channel2chan(call->cc->band, atoi(call->cc->sender.kanal));
	LOGP_CHAN(DMPT1327, LOGL_INFO, "Sending clear down on traffic channel\n");
	sched->state = SCHED_STATE_TC_ADDR;

	return 64;
}

/* Returns the number of bits to send, the first one is the most significant bit. 0: nothing to send */
int mpt1327_send_codeword(mpt1327_t *mpt1327, uint64_t *bits)
{
	mpt1327_codeword_t codeword;
	int num = 0;

	memset(&codeword, 0, sizeof(codeword));

	switch (mpt1327->dsp_mode) {
	case DSP_MODE_CONTROL:
		if (send_codeword_control(mpt1327, &codeword) == 0)
			num = 64;
		break;
	case DSP_MODE_TRAFFIC:
		num = send_codeword_traffic(mpt1327, &codeword);
		break;
	default:
		;
	}

	if (num)
		*bits = mpt1327_encode_codeword(&codeword);
	/* only the last bits of the link establishment time are sent */
	if (num && codeword.type == MPT_START_SYNT)
		*bits <<= 64 - num;
	return num;
}

/*
 * Reception
 */

/*
 * Calls that wait for a traffic channel or for the called unit (9.1.1.4)
 */

#define MAX_WAITING	16

typedef struct mpt1327_waiting {
	struct mpt1327_waiting	*next;
	mpt1327_t		*cc;
	mpt1327_codeword_t	request;	/* the RQS as received */
	int			qual;		/* QUAL of the ACKQ that was sent */
	struct osmo_timer_list	timer;		/* the longest time to wait */
	mpt1327_caller_check_t	check;
} mpt1327_waiting_t;

static mpt1327_waiting_t *waiting_list = NULL;
#define MAX_WAITING_SECONDS	600
static int waiting_seconds = 45;	/* 0: calls do not wait */
static const struct timeval *waiting_serving = NULL;	/* the request being handled has waited: when its unit was heard last */

static void receive_call(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword);
static void demand_registration(mpt1327_t *cc, uint8_t prefix, uint16_t ident);

int mpt1327_set_queue(int seconds)
{
	if (seconds < 0 || seconds > MAX_WAITING_SECONDS)
		return -EINVAL;
	waiting_seconds = seconds;
	return 0;
}

static uint16_t waiting_request_ident(const mpt1327_waiting_t *waiting)
{
	return (waiting->request.params[MPT_EXT]) ? IDENT_PABXI : waiting->request.params[MPT_IDENT1];
}

static mpt1327_waiting_t *find_waiting(uint8_t prefix, uint16_t ident)
{
	mpt1327_waiting_t *waiting;

	for (waiting = waiting_list; waiting; waiting = waiting->next) {
		if (waiting->request.params[MPT_PFIX] == prefix && waiting->request.params[MPT_IDENT2] == ident)
			break;
	}
	return waiting;
}

static void waiting_free(mpt1327_waiting_t *waiting)
{
	mpt1327_waiting_t **waitingp;

	osmo_timer_del(&waiting->timer);
	osmo_timer_del(&waiting->check.timer);
	unqueue_progress(waiting->cc, waiting->request.params[MPT_PFIX], waiting_request_ident(waiting), waiting->request.params[MPT_IDENT2], 0);
	for (waitingp = &waiting_list; *waitingp != waiting; waitingp = &((*waitingp)->next))
		;
	*waitingp = waiting->next;
	free(waiting);
}

static void waiting_free_all(void)
{
	while (waiting_list)
		waiting_free(waiting_list);
}

static void waiting_timeout(void *data)
{
	mpt1327_waiting_t *waiting = data;

	LOGP(DMPT1327, LOGL_NOTICE, "The call of Radio Unit (Prefix:%d Ident:%d) has waited too long, it is given up.\n", (int)waiting->request.params[MPT_PFIX], (int)waiting->request.params[MPT_IDENT2]);
	if (waiting->cc->dsp_mode == DSP_MODE_CONTROL && caller_check_age(&waiting->check) < CALLER_CHECK_LIMIT)
		queue_ack(waiting->cc, SEND_REJECT, MPT_ACKV, 0, waiting->request.params[MPT_PFIX], waiting_request_ident(waiting), waiting->request.params[MPT_IDENT2]);
	waiting_free(waiting);
}

static void waiting_check_timeout(void *data)
{
	mpt1327_waiting_t *waiting = data;

	if (waiting->cc->dsp_mode != DSP_MODE_CONTROL) {
		osmo_timer_schedule(&waiting->check.timer, RESPONSE_TIMEOUT);
		return;
	}
	if (caller_check_ask(&waiting->check, waiting->cc, waiting->request.params[MPT_PFIX], waiting_request_ident(waiting), waiting->request.params[MPT_IDENT2], 0, waiting->request.params[MPT_DT]))
		return;
	LOGP(DMPT1327, LOGL_NOTICE, "Radio Unit (Prefix:%d Ident:%d) does not respond, its waiting call is given up.\n", (int)waiting->request.params[MPT_PFIX], (int)waiting->request.params[MPT_IDENT2]);
	waiting_free(waiting);
}

/* Let the call wait, the calling unit is told with ACKQ. Returns 0 if it cannot wait. */
static int waiting_add(mpt1327_t *cc, const mpt1327_codeword_t *codeword, int qual)
{
	mpt1327_waiting_t *waiting, **waitingp;
	int num = 0;

	if (!waiting_seconds || waiting_serving)
		return 0;
	for (waitingp = &waiting_list; *waitingp; waitingp = &((*waitingp)->next))
		num++;
	if (num == MAX_WAITING)
		return 0;
	waiting = calloc(1, sizeof(*waiting));
	if (!waiting) {
		LOGP(DMPT1327, LOGL_ERROR, "No memory!\n");
		abort();
	}
	*waitingp = waiting;
	waiting->cc = cc;
	waiting->request = *codeword;
	waiting->qual = qual;
	osmo_timer_setup(&waiting->timer, waiting_timeout, waiting);
	osmo_timer_schedule(&waiting->timer, waiting_seconds, 0);
	caller_check_start(&waiting->check, waiting_check_timeout, waiting, NULL);
	LOGP(DMPT1327, LOGL_INFO, "The call waits for %s.\n", (qual) ? "the called Radio Unit" : "a Traffic Channel");
	queue_ack(cc, 1, MPT_ACKQ, qual, codeword->params[MPT_PFIX], waiting_request_ident(waiting), codeword->params[MPT_IDENT2]);
	return 1;
}

static int waits_for_channel(const mpt1327_t *cc)
{
	const mpt1327_waiting_t *waiting;

	for (waiting = waiting_list; waiting; waiting = waiting->next) {
		if (waiting->cc == cc && !waiting->qual)
			return 1;
	}
	return 0;
}

/* The radio unit is sent to a traffic channel or is on it. */
static int on_traffic_channel(uint8_t prefix, uint16_t ident)
{
	mpt1327_call_t *call;

	for (call = call_list; call; call = call->next) {
		if (call->state != CALL_ASSIGN && call->state != CALL_ACTIVE)
			continue;
		if (is_calling(call, prefix, ident) || is_called(call, prefix, ident))
			return 1;
	}
	return 0;
}

/* Set up the call that has waited longest and is possible now. */
static void waiting_serve(mpt1327_t *cc)
{
	mpt1327_waiting_t *waiting, *next;
	mpt1327_codeword_t request;
	struct timeval heard;

	if (!waiting_list || !search_free_tc())
		return;
	for (waiting = waiting_list; waiting; waiting = next) {
		next = waiting->next;
		if (waiting->cc != cc)
			continue;
		/* the calling unit is in another call by now */
		if (on_traffic_channel(waiting->request.params[MPT_PFIX], waiting->request.params[MPT_IDENT2])
		 || caller_check_age(&waiting->check) >= CALLER_CHECK_LIMIT) {
			waiting_free(waiting);
			continue;
		}
		/* its response would look like the one of the called unit */
		if (waiting->check.asked)
			continue;
		if (is_busy(waiting->request.params[MPT_PFIX], waiting->request.params[MPT_IDENT2]))
			continue;
		if (!waiting->request.params[MPT_EXT] && is_busy(waiting->request.params[MPT_PFIX], waiting->request.params[MPT_IDENT1]))
			continue;
		request = waiting->request;
		heard = waiting->check.heard;
		waiting_free(waiting);
		waiting_serving = &heard;
		receive_call(cc, &request);
		waiting_serving = NULL;
		return;
	}
}

/* Request of a call: RQS and RQE */
static void receive_call(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident1 = codeword->params[MPT_IDENT1];
	uint16_t ident = codeword->params[MPT_IDENT2];
	int emergency = (codeword->type == MPT_RQE);
	int data = (emergency) ? codeword->params[MPT_D] : codeword->params[MPT_DT];
	int ext = codeword->params[MPT_EXT];
	/* the ident of all further messages to the calling unit */
	uint16_t request_ident = (ext) ? IDENT_PABXI : ident1;
	int extended = (!ext && (ident1 == IDENT_IPFIXI || ident1 == IDENT_PSTNGI || ident1 == IDENT_PABXI));
	int short_pstn = (!ext && ident1 >= IDENT_PSTNSI1 && ident1 < IDENT_PSTNSI1 + 15);
	int to_radio = (!ext && ((ident1 >= 1 && ident1 <= IDENT_LAST) || ident1 == IDENT_ALLI));
	mpt1327_waiting_t *waiting;
	mpt1327_call_t *call;
	mpt1327_t *tc;
	int invalid;

	LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) calls Ident:%d%s\n", prefix, ident, ident1, (emergency) ? " (emergency)" : "");

	waiting = find_waiting(prefix, ident);
	if (waiting && waiting->request.type == codeword->type && !memcmp(waiting->request.params, codeword->params, sizeof(codeword->params))) {
		/* the radio unit has not heard our response */
		queue_ack(mpt1327, 1, MPT_ACKQ, waiting->qual, prefix, request_ident, ident);
		caller_check_heard(&waiting->check);
		return;
	}
	if (waiting) {
		/* after an emergency request the unit gets no more messages for its previous call (10.1.3) */
		if (emergency)
			unqueue_progress(mpt1327, prefix, waiting_request_ident(waiting), ident, 1);
		waiting_free(waiting);
	}

	call = find_call_from(prefix, ident);
	if (call && call->request_ident == request_ident && call->emergency == emergency) {
		/* the radio unit has not heard our response */
		caller_check_heard(&call->check);
		if (is_queued(mpt1327, call))
			return;
		if (call->state == CALL_NUMBER && mpt1327->rx_sched.call == call)
			return;
		if (call->state == CALL_CHECK || call->state == CALL_RINGING) {
			queue_ack(mpt1327, 1, MPT_ACKI, call->state == CALL_CHECK, prefix, request_ident, ident);
			return;
		}
		if (call->state == CALL_ACTIVE && !call->caller_heard) {
			queue_gtc(call);
			return;
		}
	}
	/* after an emergency request the unit gets no more messages for its previous call (10.1.3) */
	if (call && emergency)
		unqueue_progress(mpt1327, prefix, call->request_ident, ident, 1);
	if (call && emergency && call->state != CALL_ACTIVE && call->state != CALL_CLEAR)
		call_fail(call, 0, 0, CAUSE_NORMAL);
	else if (call)
		call_abandoned(call, prefix, ident);
	call = find_call_to(prefix, ident);
	if (call && call->state != CALL_CLEAR)
		call_abandoned(call, prefix, ident);

	/* RQE with EXT=0 and FLAG2=1 is a special service, which needs an arrangement (10.1) */
	invalid = (!ext && !extended && !short_pstn && !to_radio) || (to_radio && ident1 == ident) || (emergency && !ext && codeword->params[MPT_FLAG2]);
	/* extension numbers are 0 to 7999, the values above need an arrangement (MPT 1347 8.2) */
	invalid |= (ext && ident1 > IDENT_LAST_EXTENSION);

	/* these requests must be acknowledged first (10.1.1, 10.1.2) */
	tc = (invalid) ? NULL : search_free_tc();
	if (emergency && (extended || ext || !tc || (to_radio && (is_busy(prefix, ident1) || find_diversion(prefix, ident1, data)))))
		queue_ack(mpt1327, 1, MPT_ACKE, 0, prefix, request_ident, ident);

	if (invalid) {
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Ident %d cannot be called, call is rejected.\n", ident1);
		queue_ack(mpt1327, SEND_REJECT, MPT_ACKX, 0, prefix, request_ident, ident);
		return;
	}
	if (to_radio && divert_request(mpt1327, prefix, ident, prefix, ident1, data))
		return;
	if (to_radio && is_busy(prefix, ident1)) {
		if (!emergency && waiting_add(mpt1327, codeword, 1))
			return;
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Called Radio Unit is busy, call is rejected.\n");
		queue_ack(mpt1327, SEND_REJECT, MPT_ACKV, 1, prefix, request_ident, ident);
		return;
	}
	/* a free channel is for the call that waits for one */
	if (!tc || (!waiting_serving && waits_for_channel(mpt1327))) {
		if (!emergency && !extended && waiting_add(mpt1327, codeword, 0))
			return;
	}
	if (!tc) {
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "No free Traffic Channel, call is rejected.\n");
		queue_ack(mpt1327, SEND_REJECT, MPT_ACKX, 1, prefix, request_ident, ident);
		return;
	}

	call = call_create(mpt1327, tc, prefix, ident);
	call->request_ident = request_ident;
	call->emergency = emergency;
	call->data = data;
	caller_check_start(&call->check, call_check_timeout, call, waiting_serving);

	if (ext) {
		int exchange = ((codeword->params[MPT_FLAG1] << 1) | codeword->params[MPT_FLAG2]) + 1;

		call->called_type = CALLED_TYPE_PBX_SHORT;
		sprintf(call->called_number, "%d", ident1);
		LOGP_CHAN(DMPT1327, LOGL_INFO, " -> Call to PBX exchange %d, Number %s\n", exchange, call->called_number);
		call_to_network(call, OSMO_CC_NETWORK_MPT1327_PBX, exchange);
		return;
	}
	if (short_pstn) {
		call->called_type = CALLED_TYPE_PSTN_PRE;
		sprintf(call->called_number, "%d", ident1 - IDENT_PSTNSI1 + 1);
		LOGP_CHAN(DMPT1327, LOGL_INFO, " -> Call to PSTN with pre-arranged Number %s\n", call->called_number);
		call_to_network(call, OSMO_CC_NETWORK_MPT1327_PSTN, 0);
		return;
	}
	if (extended) {
		if (ident1 == IDENT_IPFIXI)
			call->called_type = CALLED_TYPE_INTERPFX;
		else if (ident1 == IDENT_PABXI)
			call->called_type = CALLED_TYPE_PBX_LONG;
		else
			call->called_type = (codeword->params[MPT_FLAG1]) ? CALLED_TYPE_PSTN_LONG2 : CALLED_TYPE_PSTN_LONG1;
		call->tries = TRIES_AHYC;
		call_new_state(call, CALL_NUMBER);
		queue_ahyc(call);
		return;
	}

	call->called_type = (ident1 == IDENT_ALLI) ? CALLED_TYPE_SYSTEM : CALLED_TYPE_UNIT;
	call->called_prefix = prefix;
	call->called_ident = ident1;
	call->group = is_group(prefix, ident1);
	LOGP_CHAN(DMPT1327, LOGL_INFO, " -> %s %d (same Prefix)\n", (ident1 == IDENT_ALLI) ? "System wide Call" : (call->group) ? "Call to Group" : "Call to Radio Unit", ident1);
	call_to_radio(call);
}

/* A radio unit starts another transaction on the control channel, so it is in no call. A call to it that is being
 * set up goes on. */
static void leave_calls(uint8_t prefix, uint16_t ident)
{
	mpt1327_call_t *call;

	if (find_waiting(prefix, ident))
		waiting_free(find_waiting(prefix, ident));
	call = find_call_from(prefix, ident);
	if (call)
		call_abandoned(call, prefix, ident);
	call = find_call_to(prefix, ident);
	if (call && call->state == CALL_ACTIVE)
		call_abandoned(call, prefix, ident);
}

/* Request to divert calls or to cancel diversions (RQT) */
static void receive_divert(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	static const int divert_types[4] = { DIVERT_SPEECH | DIVERT_DATA, DIVERT_SPEECH, DIVERT_DATA, 0 };
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident1 = codeword->params[MPT_IDENT1];
	uint16_t ident = codeword->params[MPT_IDENT2];
	int cancel = codeword->params[MPT_DIV];
	int types = divert_types[codeword->params[MPT_SD]];
	int third_party = (!cancel && codeword->params[MPT_FLAG2]);
	int to_radio = (ident1 >= 1 && ident1 <= IDENT_LAST);
	mpt1327_diversion_t *diversion, *next;
	mpt1327_transfer_t *transfer;

	LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Radio Unit (Prefix:%d Ident:%d) wants to %s, Ident:%d\n", prefix, ident, (cancel) ? "cancel a diversion" : (third_party) ? "divert the calls of others" : "divert its calls", ident1);
	leave_calls(prefix, ident);

	/* every diversion to this radio unit */
	if (cancel && types && ident1 == IDENT_DIVERTI) {
		for (diversion = diversion_list; diversion; diversion = next) {
			next = diversion->next;
			if (is_address(&diversion->to, prefix, ident) && (types & (diversion->data ? DIVERT_DATA : DIVERT_SPEECH)))
				diversion_free(diversion);
		}
		queue_ack(mpt1327, SEND_RESULT, MPT_ACK, 0, prefix, ident1, ident);
		return;
	}

	if (!types || (third_party && !is_dispatcher(prefix, ident))
	 || !(to_radio || ident1 == IDENT_IPFIXI || (!cancel && (ident1 == IDENT_PABXI || ident1 == IDENT_PSTNGI || (ident1 >= IDENT_PSTNSI1 && ident1 < IDENT_PSTNSI1 + 15))))) {
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "The Radio Unit may not do this, the request is rejected.\n");
		queue_ack(mpt1327, SEND_REJECT, MPT_ACKX, 0, prefix, ident1, ident);
		return;
	}

	transfer = transfer_create(mpt1327, prefix, ident);
	transfer->request_ident = ident1;
	transfer->divert = (cancel) ? DIVERT_CANCEL : DIVERT_SET;
	transfer->divert_types = types;
	transfer->third_party = third_party;
	transfer->called_prefix = prefix;
	transfer->called_ident = (cancel) ? ident1 : ident;
	transfer->to.prefix = prefix;
	transfer->to.ident = ident1;
	if (ident1 == IDENT_PABXI)
		transfer->to.type = CALLED_TYPE_PBX_LONG;
	else if (ident1 == IDENT_PSTNGI)
		transfer->to.type = (codeword->params[MPT_FLAG1]) ? CALLED_TYPE_PSTN_LONG2 : CALLED_TYPE_PSTN_LONG1;
	else if (ident1 >= IDENT_PSTNSI1 && ident1 != IDENT_IPFIXI)
		transfer->to.type = CALLED_TYPE_PSTN_PRE;
	else
		transfer->to.type = CALLED_TYPE_UNIT;

	if (ident1 == IDENT_IPFIXI || ident1 == IDENT_PABXI || ident1 == IDENT_PSTNGI)
		transfer_ask(transfer, TRANSFER_ADDRESS);
	else if (third_party)
		transfer_ask(transfer, TRANSFER_BLOCKED);
	else
		divert_complete(transfer);
}

/* Request to send a status message to a radio unit (RQQ) or a short data message (RQC) */
static void receive_transfer(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident1 = codeword->params[MPT_IDENT1];
	uint16_t ident = codeword->params[MPT_IDENT2];
	int status = (codeword->type == MPT_RQQ) ? (int)codeword->params[MPT_STATUS] : -1;
	int slots = codeword->params[MPT_SLOTS];
	mpt1327_transfer_t *transfer;

	transfer = find_transfer_from(prefix, ident);
	if (transfer && !transfer->divert && transfer->request_ident == ident1 && transfer->status == status && transfer->slots == slots) {
		/* the radio unit has not heard our response */
		if (transfer->state == TRANSFER_DELIVERY)
			queue_ack(mpt1327, 1, MPT_ACKI, 1, prefix, ident1, ident);
		return;
	}
	if (transfer)
		transfer_free(transfer);
	leave_calls(prefix, ident);

	/* exchanges and telephones get no short data messages, the lengths 0 and 1 are reserved */
	if (status < 0 && (codeword->params[MPT_EXT] || slots < 2)) {
		queue_ack(mpt1327, SEND_REJECT, MPT_ACKX, 0, prefix, (codeword->params[MPT_EXT]) ? IDENT_PABXI : ident1, ident);
		return;
	}

	transfer = transfer_create(mpt1327, prefix, ident);
	transfer->request_ident = ident1;
	transfer->status = status;
	transfer->slots = slots;
	transfer->called_prefix = prefix;
	transfer->called_ident = ident1;
	if (ident1 == IDENT_IPFIXI)
		/* a short data message has the called number in its first codeword (14.1.3) */
		transfer_ask(transfer, (status < 0) ? TRANSFER_DATA : TRANSFER_ADDRESS);
	else if (status >= 0)
		transfer_deliver(transfer);
	else if (transfer_check(transfer))
		transfer_ask(transfer, TRANSFER_DATA);
}

/* First codeword of a short data message */
static void receive_head(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	mpt1327_transfer_t *transfer = mpt1327->rx_sched.transfer;
	int num = codeword->params[MPT_LEN] + 1;

	if (!transfer || transfer->state != TRANSFER_DATA || transfer->prefix != codeword->params[MPT_PREFIX2] || transfer->ident != codeword->params[MPT_IDENT2]) {
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "A short data message is received, but not requested.\n");
		return;
	}
	if (transfer->request_ident == IDENT_IPFIXI) {
		transfer->called_prefix = codeword->params[MPT_PFIX];
		transfer->called_ident = codeword->params[MPT_IDENT1];
	}
	if (transfer->called_prefix != codeword->params[MPT_PFIX] || transfer->called_ident != codeword->params[MPT_IDENT1] || num > (transfer->slots - 1) * 2) {
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "The short data message does not match its request, dropping!\n");
		return;
	}
	transfer->data_num = 0;
	mpt1327->rx_sched.data_num = num;
	mpt1327->rx_sched.data_count = 0;
	mpt1327->rx_sched.data_word = MPT_HEAD_DT;
}

static void receive_head_data(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	mpt1327_transfer_t *transfer = mpt1327->rx_sched.transfer;

	if (!transfer)
		return;
	transfer->data[transfer->data_num++] = codeword->params[MPT_RSA] * DATA_ACCESS + codeword->params[MPT_PARAMETERS];
	if (transfer->data_num < mpt1327->rx_sched.data_num)
		return;
	transfer_received(transfer);
	transfer_deliver(transfer);
}

/* The called unit's response to a status or short data message */
static void receive_transfer_ack(mpt1327_transfer_t *transfer, const mpt1327_codeword_t *codeword)
{
	switch (codeword->type) {
	case MPT_ACK:
		transfer_end(transfer, MPT_ACK, 0);
		break;
	case MPT_ACKX:
		transfer_end(transfer, MPT_ACKX, codeword->params[MPT_QUAL]);
		break;
	case MPT_ACKV:
		transfer_end(transfer, MPT_ACKV, 1);
		break;
	case MPT_ACKB:
		/* the data codewords were not received */
		if (codeword->params[MPT_QUAL] == 1 && osmo_timer_pending(&transfer->timer))
			transfer_deliver_again(transfer);
		break;
	default:
		;
	}
}

/* Append digits, most significant first; the code after the last digit is not used */
static void add_digits(char number[33], uint64_t bcd, int num)
{
	int len = strlen(number);

	while (num-- && len < 32) {
		number[len] = mpt1327_bcd[(bcd >> (num * 4)) & 0xf];
		if (!number[len])
			return;
		number[++len] = '\0';
	}
}

/* The called number is complete. */
static void number_received(mpt1327_t *mpt1327, mpt1327_call_t *call)
{
	mpt1327->rx_sched.call = NULL;
	osmo_timer_del(&call->timer);

	if (call->called_type != CALLED_TYPE_INTERPFX) {
		if (!call->called_number[0]) {
			LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Number has no digits, call is rejected.\n");
			call_fail(call, MPT_ACKX, 0, CAUSE_INVALNUMBER);
			return;
		}
		call_to_network(call, (call->called_type == CALLED_TYPE_PBX_LONG) ? OSMO_CC_NETWORK_MPT1327_PBX : OSMO_CC_NETWORK_MPT1327_PSTN, 0);
		return;
	}

	LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) calls Prefix:%d Ident:%d\n", call->prefix, call->ident, call->called_prefix, call->called_ident);
	call->group = is_group(call->called_prefix, call->called_ident);
	if (call->called_ident < 1 || call->called_ident > IDENT_LAST || (call->called_prefix == call->prefix && call->called_ident == call->ident)) {
		call_fail(call, MPT_ACKX, 0, CAUSE_INVALNUMBER);
		return;
	}
	if (divert_request(mpt1327, call->prefix, call->ident, call->called_prefix, call->called_ident, call->data)) {
		call_fail(call, 0, 0, CAUSE_NORMAL);
		return;
	}
	if (is_busy(call->called_prefix, call->called_ident)) {
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Called Radio Unit is busy, call is rejected.\n");
		call_fail(call, MPT_ACKV, 1, CAUSE_BUSY);
		return;
	}
	call_to_radio(call);
}

/* The request on a traffic channel that waits for an address, NULL: none */
static mpt1327_include_t *include_waiting(const mpt1327_t *mpt1327)
{
	mpt1327_include_t *include = (mpt1327->call) ? mpt1327->call->include : NULL;

	return (include && !include->check) ? include : NULL;
}

/* The address or number is complete, tell it whoever has asked for it. */
static void address_received(mpt1327_t *mpt1327)
{
	if (include_waiting(mpt1327))
		include_address_received(mpt1327->call);
	else if (mpt1327->rx_sched.call)
		number_received(mpt1327, mpt1327->rx_sched.call);
	else
		transfer_address_received(mpt1327->rx_sched.transfer);
}

/* Called number (SAMIS), its first codeword */
static void receive_number(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	mpt1327_call_t *call = mpt1327->rx_sched.call;
	mpt1327_transfer_t *transfer = mpt1327->rx_sched.transfer;
	mpt1327_include_t *include = include_waiting(mpt1327);
	mpt1327_address_t *to;
	mpt1327_codeword_t asked;
	uint8_t prefix = codeword->params[MPT_PARAMETERS1] >> 13;
	uint16_t ident = codeword->params[MPT_PARAMETERS1] & 0x1fff;
	char *number;
	int desc, words;

	if (!include && !call && (!transfer || transfer->state == TRANSFER_DATA)) {
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "A number is received, but not requested.\n");
		return;
	}

	ahyc_address(&asked, (include) ? include->to.type : (call) ? call->called_type : (transfer->state == TRANSFER_ADDRESS) ? transfer->to.type : CALLED_TYPE_UNIT);
	desc = asked.params[MPT_DESC];
	if ((int)codeword->params[MPT_DESC] != desc) {
		LOGP_CHAN(DMPT1327, LOGL_ERROR, "Expecting DESC=%d from Radio Unit, but got DESC=%d, dropping!\n", desc, (int)codeword->params[MPT_DESC]);
		return;
	}

	if (desc == 0) {
		if (include || (!call && transfer->divert == DIVERT_SET && transfer->state == TRANSFER_ADDRESS)) {
			to = (include) ? &include->to : &transfer->to;
			to->prefix = prefix;
			to->ident = ident;
		} else if (call) {
			call->called_prefix = prefix;
			call->called_ident = ident;
		} else {
			transfer->called_prefix = prefix;
			transfer->called_ident = ident;
		}
		address_received(mpt1327);
		return;
	}
	/* a short extension number, only for diversions (5.6.1.2.2) */
	if (transfer && desc == 2 && (codeword->params[MPT_PARAMETERS2] >> 17)) {
		transfer->to.type = CALLED_TYPE_PBX_SHORT;
		transfer->to.exchange = prefix & 3;
		sprintf(transfer->to.number, "%d", ident);
		address_received(mpt1327);
		return;
	}

	number = (include) ? include->to.number : (call) ? call->called_number : transfer->to.number;
	number[0] = '\0';
	add_digits(number, codeword->params[MPT_PARAMETERS1] << 16 | (codeword->params[MPT_PARAMETERS2] & 0xffff), 9);
	/* data codewords that follow, 3 is reserved */
	words = (desc == 1) ? codeword->params[MPT_PARAMETERS2] >> 16 : 0;
	if (words == 3) {
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Number of data codewords is not valid, dropping!\n");
		return;
	}
	if (!words) {
		address_received(mpt1327);
		return;
	}
	mpt1327->rx_sched.data_num = words;
	mpt1327->rx_sched.data_count = 0;
	mpt1327->rx_sched.data_word = MPT_SAMIS_DT;
}

/* More digits of the called number */
static void receive_number_data(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	mpt1327_call_t *call = mpt1327->rx_sched.call;
	mpt1327_transfer_t *transfer = mpt1327->rx_sched.transfer;
	mpt1327_include_t *include = include_waiting(mpt1327);

	if (!include && !call && !transfer)
		return;
	add_digits((include) ? include->to.number : (call) ? call->called_number : transfer->to.number, codeword->params[MPT_BCD11], 11);
	if (mpt1327->rx_sched.data_count == mpt1327->rx_sched.data_num)
		address_received(mpt1327);
}

/* The called unit's response to AHY, or the acknowledgement of a cancelled call */
static void receive_ack(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident1 = codeword->params[MPT_IDENT1];
	uint16_t ident2 = codeword->params[MPT_IDENT2];
	int qual = codeword->params[MPT_QUAL];
	mpt1327_transfer_t *transfer;
	mpt1327_call_t *call;

	if (codeword->type == MPT_ACK && qual == 1) {
		unqueue_ahyx(mpt1327, prefix, ident1, ident2);
		return;
	}

	if (ident2 == IDENT_INCI) {
		receive_include_ack(codeword);
		return;
	}

	transfer = find_transfer_to(prefix, ident1, ident2);
	if (transfer) {
		receive_transfer_ack(transfer, codeword);
		return;
	}

	call = find_call_to(prefix, ident1);
	if (!call || call_calling_ident(call) != ident2 || (call->state != CALL_CHECK && call->state != CALL_RINGING)) {
		LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) responds, but there is no call.\n", prefix, ident1);
		return;
	}

	switch (codeword->type) {
	case MPT_ACK:
		LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) is ready for the call.\n", prefix, ident1);
		if (call->callref) {
			char connected_id[32];

			sprintf(connected_id, "%03d%04d", prefix, ident1);
			call_up_answer(call->callref, connected_id);
		}
		unqueue_call(mpt1327, call);
		call_assign(call);
		break;
	case MPT_ACKI:
		LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) is ringing.\n", prefix, ident1);
		unqueue_call(mpt1327, call);
		if (call->state == CALL_CHECK) {
			if (call->callref)
				call_up_alerting(call->callref);
			if (!call->from_network)
				queue_ack(mpt1327, 1, MPT_ACKI, 0, call->prefix, call->request_ident, call->ident);
			call_new_state(call, CALL_RINGING);
		}
		osmo_timer_schedule(&call->timer, RING_TIMEOUT);
		break;
	case MPT_ACKB:
		/* QUAL=1 asks for a repetition: the timer does it */
		if (qual)
			break;
		LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) will call back.\n", prefix, ident1);
		call->asked = 0;
		call_fail(call, MPT_ACKB, 0, CAUSE_BUSY);
		break;
	default:
		LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) refuses the call.\n", prefix, ident1);
		call->asked = 0;
		if (codeword->type == MPT_ACKV)
			call_fail(call, MPT_ACKV, 1, CAUSE_BUSY);
		else
			call_fail(call, MPT_ACKX, 0, CAUSE_REJECTED);
	}
}

/* The response of a calling unit that was asked whether it still waits (9.2.2.3). Returns 0 if it is none. */
static int receive_check_response(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident1 = codeword->params[MPT_IDENT1];
	uint16_t ident2 = codeword->params[MPT_IDENT2];
	mpt1327_waiting_t *waiting;
	mpt1327_call_t *call;

	if (codeword->params[MPT_QUAL] || (codeword->type != MPT_ACK && codeword->type != MPT_ACKX))
		return 0;
	waiting = find_waiting(prefix, ident2);
	if (waiting && waiting->check.asked && waiting_request_ident(waiting) == ident1) {
		if (codeword->type == MPT_ACK)
			caller_check_heard(&waiting->check);
		else
			waiting_free(waiting);
		return 1;
	}
	call = find_call_from(prefix, ident2);
	if (call && call->check.asked && call->request_ident == ident1 && call->state != CALL_CHECK) {
		if (codeword->type == MPT_ACK)
			caller_check_heard(&call->check);
		else {
			LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) does not wait for its call any more.\n", prefix, ident2);
			call_fail(call, 0, 0, CAUSE_NORMAL);
		}
		return 1;
	}
	return 0;
}

/* Status message; 0 and 31 to the base station are the answer to a call */
static void receive_status(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident1 = codeword->params[MPT_IDENT1];
	uint16_t ident = codeword->params[MPT_IDENT2];
	int status = codeword->params[MPT_STATUS];
	mpt1327_call_t *call;

	LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Radio Unit (Prefix:%d Ident:%d) sends status %d to Ident:%d\n", prefix, ident, status, ident1);

	if (ident1 != IDENT_TSCI) {
		receive_transfer(mpt1327, codeword);
		return;
	}

	call = find_call_to(prefix, ident);
	switch (status) {
	case STATUS_OFF_HOOK:
		if (call && (call->state == CALL_CHECK || call->state == CALL_RINGING)) {
			mpt1327_codeword_t ack = { .type = MPT_ACK, .params = { [MPT_PFIX] = prefix, [MPT_IDENT1] = ident, [MPT_IDENT2] = call_calling_ident(call) } };

			/* GTC acknowledges the status */
			receive_ack(mpt1327, &ack);
			return;
		}
		if (call && (call->state == CALL_ASSIGN || call->state == CALL_ACTIVE)) {
			if (!is_queued(mpt1327, call))
				queue_gtc(call);
			return;
		}
		queue_ack(mpt1327, 1, MPT_ACKX, 0, prefix, ident1, ident);
		return;
	case STATUS_ON_HOOK:
		if (call && (call->state == CALL_CHECK || call->state == CALL_RINGING)) {
			LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) rejects call, releasing\n", prefix, ident);
			/* AHYX acknowledges the status */
			call_fail(call, MPT_ACKV, 1, CAUSE_REJECTED);
			return;
		}
		break;
	}
	queue_ack(mpt1327, 1, MPT_ACK, 0, prefix, ident1, ident);
}

static void receive_registration(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident = codeword->params[MPT_IDENT1];
	mpt1327_unit_t *unit = get_unit(prefix, ident);
	struct timeval now;
	int demanded;
	mpt1327_call_t *call;
	char station_id[16], ids[48];

	osmo_gettimeofday(&now, NULL);
	demanded = (unit->demanded && now.tv_sec - unit->demanded <= DEMAND_SECONDS);

	LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) registers%s, INFO:%d\n", prefix, ident, (demanded) ? " on demand" : "", (int)codeword->params[MPT_INFO]);
	unit->demanded = 0;

	/* a unit that registers by itself has started again: it is in no call */
	if (!demanded) {
		if (find_waiting(prefix, ident))
			waiting_free(find_waiting(prefix, ident));
		call = find_call_from(prefix, ident);
		if (call)
			call_abandoned(call, prefix, ident);
		call = find_call_to(prefix, ident);
		if (call)
			call_abandoned(call, prefix, ident);
	}

	if (unit_block_num && !in_blocks(unit_block, unit_block_num, prefix, ident)) {
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Radio Unit (Prefix:%d Ident:%d) may not register, the registration is denied.\n", prefix, ident);
		unit->registration = REGISTRATION_DENIED;
		queue_ack(mpt1327, 1, MPT_ACKX, 0, prefix, IDENT_REGI, ident);
		return;
	}
	unit->registration = REGISTRATION_ACCEPTED;
	snprintf(station_id, sizeof(station_id), "%03d%04d", prefix, ident);
	console_inscription(station_id);
	snprintf(ids, sizeof(ids), "prefix=%d ident=%d", prefix, ident);
	subscriber_heard(station_id, SUBSCRIBER_REGISTERED, "registration", ids, mpt1327->sender.kanal);
	queue_ack(mpt1327, 1, MPT_ACK, 0, prefix, IDENT_REGI, ident);
}

/* Tell a unit that has not registered to do so (8.3.1). */
static void demand_registration(mpt1327_t *cc, uint8_t prefix, uint16_t ident)
{
	mpt1327_unit_t *unit = get_unit(prefix, ident);
	mpt1327_codeword_t *codeword;
	struct timeval now;

	if (!register_demand || unit->registration != REGISTRATION_NONE || cc->dsp_mode != DSP_MODE_CONTROL)
		return;
	osmo_gettimeofday(&now, NULL);
	if (unit->demanded && now.tv_sec - unit->demanded <= DEMAND_SECONDS)
		return;
	LOGP(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) has not registered, it is told to register.\n", prefix, ident);
	codeword = queue_message(cc, NULL, 1, MPT_ALHR, prefix, ident, 0);
	codeword->params[MPT_CHAN4] = mpt1327_channel2chan(cc->band, atoi(cc->sender.kanal)) & 0xf;
	codeword->params[MPT_WT] = (sysdef.wt < 5) ? sysdef.wt : sysdef.wt / 5 + 4;
	codeword->params[MPT_M] = 20;
	unit->demanded = now.tv_sec;
}

/* A unit without the ability to register answers ALHR with ACKX(QUAL=0), IDENT1 = TSCI (8.3.2.1 c).
 * Returns 1 if the message was this answer. */
static int receive_demand_response(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident = codeword->params[MPT_IDENT2];
	mpt1327_unit_t *unit;
	struct timeval now;

	if (codeword->type != MPT_ACKX || codeword->params[MPT_QUAL] || codeword->params[MPT_IDENT1] != IDENT_TSCI)
		return 0;
	unit = get_unit(prefix, ident);
	osmo_gettimeofday(&now, NULL);
	if (!unit->demanded || now.tv_sec - unit->demanded > DEMAND_SECONDS)
		return 0;
	LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) cannot register, it is not told again.\n", prefix, ident);
	unit->demanded = 0;
	unit->registration = REGISTRATION_UNABLE;
	return 1;
}

static void receive_cancel(mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident1 = codeword->params[MPT_IDENT1];
	uint16_t ident = codeword->params[MPT_IDENT2];
	mpt1327_transfer_t *transfer;
	mpt1327_call_t *call;

	LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) cancels call to %d\n", prefix, ident, ident1);
	/* acknowledged in any case (9.1.1.8) */
	queue_ack(mpt1327, 1, MPT_ACK, 1, prefix, ident1, ident);
	transfer = find_transfer_from(prefix, ident);
	if (transfer)
		transfer_free(transfer);
	if (find_waiting(prefix, ident))
		waiting_free(find_waiting(prefix, ident));
	call = find_call_from(prefix, ident);
	if (!call)
		return;
	if (call->state == CALL_ACTIVE || call->state == CALL_CLEAR)
		call_abandoned(call, prefix, ident);
	else
		call_fail(call, 0, 0, CAUSE_NORMAL);
}

static void receive_codeword_control(mpt1327_t *mpt1327, mpt1327_codeword_t *codeword)
{
	mpt1327_transfer_t *transfer;

	/* a radio unit has one request at a time (13.2.2, 14.2) */
	switch (codeword->type) {
	case MPT_RQS:
	case MPT_RQE:
	case MPT_RQT:
	case MPT_RQR:
		transfer = find_transfer_from(codeword->params[MPT_PFIX], codeword->params[(codeword->type == MPT_RQR) ? MPT_IDENT1 : MPT_IDENT2]);
		if (transfer)
			transfer_free(transfer);
		break;
	default:
		;
	}

	switch (codeword->type) {
	case MPT_RQS:
	case MPT_RQE:
	case MPT_RQT:
	case MPT_RQX:
	case MPT_RQQ:
	case MPT_RQC:
	case MPT_RQD:
		get_unit(codeword->params[MPT_PFIX], codeword->params[MPT_IDENT2]);
		break;
	case MPT_RQR:
		get_unit(codeword->params[MPT_PFIX], codeword->params[MPT_IDENT1]);
		break;
	default:
		;
	}

	switch (codeword->type) {
	case MPT_RQR:
		receive_registration(mpt1327, codeword);
		break;
	case MPT_RQS:
		receive_call(mpt1327, codeword);
		demand_registration(mpt1327, codeword->params[MPT_PFIX], codeword->params[MPT_IDENT2]);
		break;
	case MPT_RQE:
		receive_call(mpt1327, codeword);
		break;
	case MPT_RQX:
		receive_cancel(mpt1327, codeword);
		break;
	case MPT_RQQ:
		receive_status(mpt1327, codeword);
		break;
	case MPT_RQC:
		LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) wants to send a short data message to Ident:%d\n", (int)codeword->params[MPT_PFIX], (int)codeword->params[MPT_IDENT2], (int)codeword->params[MPT_IDENT1]);
		receive_transfer(mpt1327, codeword);
		break;
	case MPT_HEAD:
		receive_head(mpt1327, codeword);
		break;
	case MPT_HEAD_DT:
		receive_head_data(mpt1327, codeword);
		break;
	case MPT_RQT:
		receive_divert(mpt1327, codeword);
		break;
	case MPT_RQD: /* standard data */
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Radio Unit (Prefix:%d Ident:%d) sends '%s', not supported by TSC, rejecting...\n", (int)codeword->params[MPT_PFIX], (int)codeword->params[MPT_IDENT2], codeword->long_name);
		queue_ack(mpt1327, 1, MPT_ACKX, 0, codeword->params[MPT_PFIX], codeword->params[MPT_IDENT1], codeword->params[MPT_IDENT2]);
		break;
	case MPT_SAMIS:
		receive_number(mpt1327, codeword);
		break;
	case MPT_SAMIS_DT:
		receive_number_data(mpt1327, codeword);
		break;
	case MPT_ACK:
	case MPT_ACKI:
	case MPT_ACKX:
	case MPT_ACKV:
	case MPT_ACKB:
		if (!receive_demand_response(mpt1327, codeword) && !receive_check_response(mpt1327, codeword))
			receive_ack(mpt1327, codeword);
		break;
	case MPT_ALH: /* control channel Aloha for loopback mode */
	case MPT_ALHS:
	case MPT_ALHD:
	case MPT_ALHE:
	case MPT_ALHR:
	case MPT_ALHX:
	case MPT_ALHF:
		/* schedule reception of CCSC word */
		mpt1327->rx_sched.data_num = 1;
		mpt1327->rx_sched.data_count = 0;
		mpt1327->rx_sched.data_word = MPT_CCSC;
		break;
	default:
		if (mpt1327->sender.loopback)
			return;
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Received unsupported codeword '%s' = '%s' on control channel\n", codeword->short_name, codeword->long_name);
	}
}

/* Messages on the traffic channel about another party that shall join the call */
static void receive_codeword_include(mpt1327_call_t *call, const mpt1327_codeword_t *codeword)
{
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident = codeword->params[MPT_IDENT2];

	switch (codeword->type) {
	case MPT_RQS:
	case MPT_RQX:
	case MPT_ACKX:
		/* the members of a group are not known */
		if (find_party(call, prefix, ident) < 0 && !has_group(call)) {
			LOGP(DMPT1327, LOGL_NOTICE, "Radio Unit (Prefix:%d Ident:%d) sends a request, but it is not part of the call, ignoring!\n", prefix, ident);
			return;
		}
		if (is_calling(call, prefix, ident))
			call->caller_heard = 1;
		break;
	default:
		;
	}
	call_restart_timer(call);

	switch (codeword->type) {
	case MPT_RQS:
		receive_include(call, codeword);
		break;
	case MPT_RQX:
		receive_include_cancel(call, codeword);
		break;
	case MPT_ACKX:
		/* the radio unit does not give the address (11.3.1) */
		include_left(call, prefix, ident);
		break;
	case MPT_SAMIS:
		receive_number(call->tc, codeword);
		break;
	case MPT_SAMIS_DT:
		receive_number_data(call->tc, codeword);
		break;
	default:
		;
	}
}

static void receive_codeword_traffic(mpt1327_t *mpt1327, mpt1327_codeword_t *codeword)
{
	mpt1327_call_t *call = mpt1327->call;
	uint8_t prefix = codeword->params[MPT_PFIX];
	uint16_t ident = codeword->params[MPT_IDENT1];
	int party;

	switch (codeword->type) {
	case MPT_MAINT:
		break;
	case MPT_RQS:
	case MPT_RQX:
	case MPT_ACKX:
	case MPT_SAMIS:
	case MPT_SAMIS_DT:
		if (call && call->state == CALL_ACTIVE && !mpt1327->sender.loopback)
			receive_codeword_include(call, codeword);
		return;
	default:
		if (mpt1327->sender.loopback)
			return;
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Received unsupported codeword '%s' = '%s' on traffic channel\n", codeword->short_name, codeword->long_name);
		return;
	}

	if (codeword->params[MPT_CHAN] != mpt1327_channel2chan(mpt1327->band, atoi(mpt1327->sender.kanal))) {
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Radio Unit (Prefix:%d Ident:%d) sends maintenance message on wrong channel %d, ignoring!\n", prefix, ident, (int)codeword->params[MPT_CHAN]);
		return;
	}
	if (!call || call->state != CALL_ACTIVE)
		return;

	party = find_party(call, prefix, ident);
	/* units of a group may use their own address (9.2.2.6) */
	if (party < 0 && !has_group(call)) {
		LOGP_CHAN(DMPT1327, LOGL_NOTICE, "Radio Unit (Prefix:%d Ident:%d) sends maintenance, but it is not part of the call, ignoring!\n", prefix, ident);
		return;
	}
	if (is_calling(call, prefix, ident))
		call->caller_heard = 1;

	switch (codeword->params[MPT_OPER]) {
	case OPER_PRESSEL_ON:
		LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) starts transmission\n", prefix, ident);
		call_restart_timer(call);
		mpt1327->pressel_on = 1;
		break;
	case OPER_PRESSEL_OFF:
		LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) stops transmission\n", prefix, ident);
		call_restart_timer(call);
		mpt1327->pressel_on = call->data;
		break;
	case OPER_PERIODIC:
		LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) sends periodic message\n", prefix, ident);
		call_restart_timer(call);
		mpt1327->pressel_on = 1;
		break;
	case OPER_DISCONNECT:
		LOGP_CHAN(DMPT1327, LOGL_INFO, "Radio Unit (Prefix:%d Ident:%d) disconnects from channel\n", prefix, ident);
		/* one unit of a group leaves the others in the call (9.1.2.6) */
		if (party < 0 || call->party[party].group)
			mpt1327->pressel_on = 0;
		else if (!call_leave(call, prefix, ident))
			call_end(call, CAUSE_NORMAL);
		break;
	}
}

/* A codeword with bit errors ends the message, the next codeword is an address codeword. */
void mpt1327_receive_corrupt(mpt1327_t *mpt1327)
{
	mpt1327->rx_sched.data_num = 0;
}

void mpt1327_receive_codeword(mpt1327_t *mpt1327, uint64_t bits, double quality, double level)
{
	mpt1327_codeword_t codeword;
	int rc;

	LOGP_CHAN(DDSP, LOGL_INFO, "RX Level: %.0f%% Quality=%.0f%%\n", level * 100.0, quality * 100.0);

	rc = mpt1327_decode_codeword(&codeword, (mpt1327->rx_sched.data_num) ? mpt1327->rx_sched.data_word : -1, (mpt1327->sender.loopback) ? MPT_DOWN : MPT_UP, bits);
	if (rc < 0) {
		mpt1327->rx_sched.data_num = 0;
		mpt1327_reset_sync(mpt1327); /* message complete */
		return;
	}

	mpt1327_debug_codeword(&codeword, bits);

	/* the codeword's carrier offset (64 bits at 1200 Bd): the received offset (libmobile
	 * rx_offset.c: adapt the RX side, detect, advise) */
	rx_offset_burst(&mpt1327->sender, 64.0 / 1200.0, MPT1327_RX_TOL_HZ / mpt1327->sender.empfangsfrequenz * 1e6);

	/* count if we have data words */
	if (mpt1327->rx_sched.data_num)
		mpt1327->rx_sched.data_count++;

	switch (mpt1327->dsp_mode) {
	case DSP_MODE_CONTROL:
		receive_codeword_control(mpt1327, &codeword);
		break;
	case DSP_MODE_TRAFFIC:
		receive_codeword_traffic(mpt1327, &codeword);
		break;
	default:
		;
	}

	/* if all data words are received */
	if (mpt1327->rx_sched.data_num && mpt1327->rx_sched.data_count == mpt1327->rx_sched.data_num)
		mpt1327->rx_sched.data_num = 0;

	/* reset receiver unless there is a pending data word to be received */
	if (mpt1327->rx_sched.data_num == 0)
		mpt1327_reset_sync(mpt1327); /* message complete */
}

/* The squelch of a traffic channel is open. */
void mpt1327_signal_indication(mpt1327_t *mpt1327)
{
	if (mpt1327->call && mpt1327->call->state == CALL_ACTIVE)
		call_restart_timer(mpt1327->call);
}

/*
 * call control (from upper layer)
 */

/* Call control starts call towards mobile station. */
int call_down_setup(int callref, const char __attribute__((unused)) *caller_id, enum number_type __attribute__((unused)) caller_type, const char *dialing)
{
	mpt1327_call_t *call;
	mpt1327_diversion_t *diversion;
	mpt1327_t *cc, *tc;
	uint8_t prefix;
	uint16_t ident;

	/* 1. split number into prefix and ident */
	prefix = (dialing[0] - '0') * 100 + (dialing[1] - '0') * 10 + (dialing[2] - '0');
	ident = atoi(dialing + 3);

	/* diverted calls go to the other radio unit or group, a call cannot be sent back to the network */
	while ((diversion = find_diversion(prefix, ident, 0))) {
		if (diversion->to.type != CALLED_TYPE_UNIT) {
			LOGP(DMPT1327, LOGL_NOTICE, "Outgoing call, but the calls are diverted out of the radio network, rejecting!\n");
			return -CAUSE_REJECTED;
		}
		prefix = diversion->to.prefix;
		ident = diversion->to.ident;
		LOGP(DMPT1327, LOGL_INFO, "Outgoing call is diverted to %d/%d.\n", prefix, ident);
	}

	/* 2. check if given number is already in a call, return BUSY */
	if (is_busy(prefix, ident)) {
		LOGP(DMPT1327, LOGL_NOTICE, "Outgoing call to busy Radio Unit, rejecting!\n");
		return -CAUSE_BUSY;
	}

	/* 3. check if all channels are busy, return NOCHANNEL */
	cc = search_cc();
	tc = search_free_tc();
	if (!cc || cc->dsp_mode != DSP_MODE_CONTROL || !tc) {
		LOGP(DMPT1327, LOGL_NOTICE, "Outgoing call, but no free channel, rejecting!\n");
		return -CAUSE_NOCHANNEL;
	}

	LOGP(DMPT1327, LOGL_INFO, "Outgoing call to Radio Unit (Prefix:%d Ident:%d)\n", prefix, ident);

	/* 4. trying to reach radio unit */
	call = call_create(cc, tc, prefix, IDENT_PABXI);
	call->from_network = 1;
	call->callref = callref;
	call->called_prefix = prefix;
	call->called_ident = ident;
	call->group = is_group(prefix, ident);
	call_to_radio(call);

	return 0;
}

void call_down_answer(int __attribute__((unused)) callref, struct timeval __attribute__((unused)) *tv_meter)
{
}

void call_down_proceeding(int __attribute__((unused)) callref)
{
}

/* Call control sends disconnect (with tones).
 * An active call stays active, so tones and annoucements can be received
 * by mobile station.
 */
void call_down_disconnect(int callref, int cause)
{
	mpt1327_call_t *call;

	LOGP(DMPT1327, LOGL_INFO, "Call has been disconnected by network.\n");

	call = find_call_callref(callref);
	if (!call) {
		LOGP(DMPT1327, LOGL_NOTICE, "Outgoing disconnect, but no call for callref!\n");
		call_up_release(callref, CAUSE_INVALCALLREF);
		return;
	}

	/* The other parties go on without the network */
	if (call->state == CALL_ACTIVE && enough_parties(call, 0)) {
		call_release_network(call, cause);
		return;
	}
	/* Release when not active */
	if (call->state == CALL_ACTIVE || call->state == CALL_ASSIGN)
		return;
	LOGP(DMPT1327, LOGL_NOTICE, "Outgoing disconnect, but no call, releasing!\n");
	call_end(call, cause);
}

/* Call control releases call toward mobile station. */
void call_down_release(int callref, __attribute__((unused)) int cause)
{
	mpt1327_call_t *call;

	LOGP(DMPT1327, LOGL_INFO, "Call has been released by network, releasing call.\n");

	call = find_call_callref(callref);
	if (!call) {
		LOGP(DMPT1327, LOGL_NOTICE, "Outgoing release, but no call for callref!\n");
		/* don't send release, because caller already released */
		return;
	}

	/* the network has released already */
	call->callref = 0;
	if (call->state == CALL_ACTIVE && enough_parties(call, 0))
		return;
	call_end(call, CAUSE_NORMAL);
}

void dump_info(void)
{
	dump_units();
}

void dump_scheduler_hotkey(void) {}
