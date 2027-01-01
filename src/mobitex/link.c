/* Mobitex base: link-layer traffic to and from the mobiles, after the MIS (Mobitex Interface
 * Specification: System Description, Channel Access Algorithms) and the MASC/MPAK Protocol
 * Description (Traffic Handling Principles, Network Mailbox): the downlink queues per mobile and
 * their delivery with ACK, repeats and selective repeat, the mailbox, inactivity and the SVP5
 * poll, the battery saving schedule, the access grants, and the uplink timeline that keeps the
 * answers of the mobiles apart. */

#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <time.h>
#include <osmocom/core/bit32gen.h>
#include <osmocom/core/logging.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "mobitex.h"
#include "gateway.h"
#include "psub.h"

#define CHAN mobitex->sender.kanal

/* The typical network parameter values of the MIS Network Operator Information */
#define LINK_MAX_REP_BAS		3
#define LINK_ACK_TIMEOUT_S		1.5
#define LINK_PENDING_QUEUE		100
#define LINK_MOBILE_QUEUE		16
#define LINK_AKT_THRESHOLD		2
#define LINK_INACTIVATION_THRESHOLD	6
#define LINK_MAX_ATD_REB_REP		1
#define LINK_MAILBOX_TIME_H		24
#define LINK_MAILBOX_SIZE		100
#define LINK_GROUP_REPS			4
#define LINK_SVP5_PERIOD		3
#define LINK_SVP3_PERIOD		1
#define LINK_SVP5_TIMEOUT_MIN		240
#define LINK_SVP5_RECOVER_S		60.0
/* With a time to next of at most this (in units of 250 ms) a mobile never stands by */
#define LINK_NO_STANDBY_TIME_TO_NEXT	6
/* The start values of the uplink answer shift and of the slack around it (s), when the SDR does
 * not know its latency */
#define LINK_UL_DELAY_S			0.3
#define LINK_UL_SLACK_S			0.15
/* With the SDR's latency known: the mobile's turnaround from the end of the base's frame to the
 * start of its answer (measured on air: 5 ms at least, 6 to 7 ms median, 22 ms at most), a margin
 * for the demodulator and the scheduling, and the slack (s) */
#define LINK_TURNAROUND_S		0.008
#define LINK_LATENCY_MARGIN_S		0.005
#define LINK_UL_SLACK_KNOWN_S		0.06
#define LINK_SECONDS_PER_HOUR		3600

/* Bounds that keep the channel working whatever the options or the measurements (s): the slack
 * never below LINK_SLACK_MIN (a steady shift must not leave no margin) nor above LINK_SLACK_MAX,
 * the shift within 0 and LINK_SHIFT_MAX (one SVP interval of answer window would leave no room
 * for the free cycle and the downlink to take turns), and one measurement moves them by at most
 * LINK_STEP_MAX (one odd answer, such as one to an earlier frame, cannot throw them off). */
#define LINK_SLACK_MIN		0.05
#define LINK_SLACK_MAX		0.3
#define LINK_SHIFT_MAX		1.0
#define LINK_STEP_MAX		0.1
/* The expected answer has the slack on both sides of it */
#define LINK_SLACK_SIDES	2.0
/* A mobile's own estimate is used once it has this many samples, the base's before that */
#define LINK_EST_MIN		3
/* The gain of an estimate is 1/(n+1) for the first samples, then 1/LINK_GAIN_SAMPLES */
#define LINK_GAIN_SAMPLES	8
/* An answer later than this after its frame is not that frame's answer (s) */
#define LINK_ANSWER_LATEST_S	5.0

/* A mobile awake longer than this after an SVP6 is surely awake well past it, and is not listed
 * in that SVP6 (s) */
#define LINK_SVP6_AWAKE_S	2.0
/* The margin for a mobile's tick timer: an SVP6 up to this long before its transaction timer ends
 * still finds it awake (s) */
#define LINK_TIMER_SPARE_S	0.5
/* The shortest transaction timer a terminal starts (s): before an SVP6 gives it ours, while its
 * registration is not yet acknowledged, and after an AKT or an MRM it may take for a repeat; such
 * a start replaces a longer timer still running */
#define LINK_TRANSACTION_SHORT_S	3.0
/* A terminal that has received the ACK of its MRM may start its next packet: it halts its receiver
 * to set the channel (up to 20 ms) and reads its transmitter temperature twice (up to 20 ms each)
 * before it waits for a slot. An FRI that starts sooner after the ACK is lost to it (s) */
#define LINK_PACKET_START_S	0.06
/* The free cycles after our ACK in which the mobile may start its next packet (--turn-cycles) */
#define LINK_TURN_CYCLES	1

/* An uplink MRM of at most this many blocks with bad blocks is asked for again whole, with a
 * NACK (MIS: short messages, comprising only a few blocks, are retransmitted in full) */
#define LINK_NACK_MAX_BLOCKS	3

/* An uplink MRM with the same sequence number and the same bytes as the last one within this
 * time is a repeat (s) */
#define LINK_DUP_WINDOW_S	30.0
/* The hash of a frame's bytes for that check: 32-bit FNV-1a */
#define LINK_FNV_OFFSET		2166136261u
#define LINK_FNV_PRIME		16777619u

/* The network's time stamp counts minutes from 1985-01-01 00:00; struct tm counts years from 1900 */
#define LINK_TIME_EPOCH_YEAR	1985
#define LINK_TM_YEAR_BASE	1900
/* 1985-01-01 was a Tuesday (struct tm counts weekdays from Sunday = 0) */
#define LINK_TIME_EPOCH_WDAY	2
/* The last year whose minutes all fit in the 24-bit stamp: they run out in November 2016 */
#define LINK_TIME_LAST_YEAR	2015
#define LINK_DAYS_PER_WEEK	7
#define LINK_DAYS_PER_YEAR	365
#define LINK_HOURS_PER_DAY	24
#define LINK_MINUTES_PER_HOUR	60

/* The answer to a downlink frame (ACK, NACK, REB) and an AKT are one block */
#define LINK_ANSWER_BLOCKS	1

mobitex_link_params_t mobitex_link_defaults = {
	.base_max_rep  = LINK_MAX_REP_BAS,
	.ack_timeout   = LINK_ACK_TIMEOUT_S,
	.pending_queue = LINK_PENDING_QUEUE,
	.mobile_queue  = LINK_MOBILE_QUEUE,
	.akt_threshold = LINK_AKT_THRESHOLD,
	.inactivation  = LINK_INACTIVATION_THRESHOLD,
	.max_atd_rep   = LINK_MAX_ATD_REB_REP,
	.mailbox       = 1,
	.mailbox_time  = LINK_MAILBOX_TIME_H * LINK_SECONDS_PER_HOUR,
	.mailbox_size  = LINK_MAILBOX_SIZE,
	.ul_delay      = LINK_UL_DELAY_S,
	.ul_slack      = LINK_UL_SLACK_S,
	.group_reps    = LINK_GROUP_REPS,
	.svp5_period   = LINK_SVP5_PERIOD,
	.svp3_period   = LINK_SVP3_PERIOD,
	.svp5_timeout  = LINK_SVP5_TIMEOUT_MIN * MOBITEX_S_PER_MINUTE,
	.svp5_recover  = LINK_SVP5_RECOVER_S,
	.retro_time    = 1,
	.time_hourly   = 0,
	.time_on_register = 0,
	.turn_cycles   = LINK_TURN_CYCLES,
};

/* The groups other than the All Terminals group (--group) */
mobitex_group_t mobitex_groups[MOBITEX_GROUPS_MAX];
int mobitex_groups_n;

/* ---- Groups ---- */

/* The group other than the All Terminals group with this MAN, or NULL */
static const mobitex_group_t *link_group_find(uint32_t man)
{
	int i;

	for (i = 0; i < mobitex_groups_n; i++) {
		if (mobitex_groups[i].man == man)
			return &mobitex_groups[i];
	}
	return NULL;
}

/* Is the MAN a group MAN: the All Terminals group or one from --group? */
int link_is_group(uint32_t man)
{
	return man == MOBITEX_ALL_TERMINALS_GROUP || link_group_find(man);
}

int link_group_has_member(const mobitex_group_t *group, uint32_t man)
{
	int i;

	for (i = 0; i < group->members; i++) {
		if (group->member[i] == man)
			return 1;
	}
	return 0;
}

/* The groups other than the All Terminals group the mobile is a member of, at most max of them.
 * Returns their number. */
int link_groups_of(uint32_t member, uint32_t *groups, int max)
{
	int i, n = 0;

	for (i = 0; i < mobitex_groups_n && n < max; i++) {
		if (link_group_has_member(&mobitex_groups[i], member))
			groups[n++] = mobitex_groups[i].man;
	}
	return n;
}

/* ---- MPAKs and queues ---- */

static uint32_t link_mpak_sender(const mobitex_mrm_t *mrm)
{
	return osmo_load32be_ext_2(mrm->data + MPAK_SENDER, MOBITEX_MAN_BYTES);
}

static uint32_t link_mpak_addressee(const mobitex_mrm_t *mrm)
{
	return osmo_load32be_ext_2(mrm->data + MPAK_ADDRESSEE, MOBITEX_MAN_BYTES);
}

static uint8_t link_traffic_state(const uint8_t *mpak)
{
	return mpak[MPAK_FLAGS] >> MPAK_TRAFFIC_STATE_SHIFT;
}

static void link_set_traffic_state(uint8_t *mpak, int traffic_state)
{
	mpak[MPAK_FLAGS] = (uint8_t)((mpak[MPAK_FLAGS] & ~(MPAK_TRAFFIC_STATE_MASK << MPAK_TRAFFIC_STATE_SHIFT))
				     | traffic_state << MPAK_TRAFFIC_STATE_SHIFT);
}

/* The data blocks of an MRM with this MPAK: the link control and the MPAK */
static int link_mrm_blocks(const mobitex_mrm_t *mrm)
{
	return (MOBITEX_LC_BYTES + mrm->len + MOBITEX_DATA_BYTES - 1) / MOBITEX_DATA_BYTES;
}

/* The MRM sequence number after this one, 1 to 14 */
static uint8_t link_next_seq(uint8_t seq)
{
	return (uint8_t)(seq % MOBITEX_LC_SEQ_MAX + 1);
}

/* The mobile with this MAN; with create, a new one when there is none. */
static mobitex_mobile_t *link_mobile_get(mobitex_t *mobitex, uint32_t man, int create)
{
	mobitex_mobile_t *mo;

	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->man == man)
			return mo;
	}
	if (!create)
		return NULL;
	mo = calloc(1, sizeof(*mo));
	if (!mo) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "No memory for MAN=%06X.\n", man);
		return NULL;
	}
	mo->man = man;
	mo->group = link_is_group(man);
	mo->next = mobitex->mobiles;
	mobitex->mobiles = mo;
	return mo;
}

/* The MAN whose queue an MPAK addressed to man goes into, in queue_man: the terminal a personal subscription is
 * logged in at, otherwise man itself. Returns 0 for a personal subscription logged in nowhere, which has no queue. */
static int link_queue_man(uint32_t man, uint32_t *queue_man)
{
	uint32_t terminal = 0;

	switch (psub_route(man, &terminal)) {
	case PSUB_ROUTE_AT_REST:
		return 0;
	case PSUB_ROUTE_TERMINAL:
		*queue_man = terminal;
		return 1;
	default:
		*queue_man = man;
		return 1;
	}
}

static void link_fifo_put(mobitex_mrm_t **head, mobitex_mrm_t *mrm)
{
	mrm->next = NULL;
	while (*head)
		head = &(*head)->next;
	*head = mrm;
}

static mobitex_mrm_t *link_fifo_take(mobitex_mrm_t **head)
{
	mobitex_mrm_t *mrm = *head;

	if (mrm)
		*head = mrm->next;
	return mrm;
}

/* An MPAK into a mobile's queue, counted there and in the base's queue */
static void link_queue_put(mobitex_t *mobitex, mobitex_mobile_t *mo, mobitex_mrm_t *mrm)
{
	link_fifo_put(&mo->queue, mrm);
	mo->queued++;
	mobitex->link_pending++;
}

/* The head of a mobile's queue out of it, or NULL when the queue is empty */
static mobitex_mrm_t *link_queue_take(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	mobitex_mrm_t *mrm = link_fifo_take(&mo->queue);

	if (mrm) {
		mo->queued--;
		mobitex->link_pending--;
	}
	return mrm;
}

static void link_mpak_enqueue(mobitex_t *mobitex, uint32_t dest_man, const uint8_t *mpak, int mpak_len,
			      enum mobitex_mrm_kind kind);
static int link_sender_known(mobitex_t *mobitex, uint32_t sender);

/* A copy of an MPAK queued back to its sender, a mobile or a personal subscription, with the
 * traffic state; one to a sender not known here is only logged */
void link_return_queue(mobitex_t *mobitex, uint32_t sender, const uint8_t *back, int mpak_len)
{
	if (!link_is_group(sender) && link_sender_known(mobitex, sender)) {
		link_mpak_enqueue(mobitex, sender, back, mpak_len, MOBITEX_MRM_RETURN);
		return;
	}
	LOGP_CHAN(DDSP, LOGL_NOTICE, "Return to MAN=%06X discarded: that sender is not known here.\n", sender);
}

/* A return that cannot reach its sender is not returned again (MIS L13411-13413: it goes to the
 * sender's mailbox or is lost) */
static void link_return_lost(mobitex_t *mobitex, const mobitex_mrm_t *mrm)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "Return of an MPAK from MAN=%06X to MAN=%06X discarded: it cannot reach its "
		  "sender.\n", link_mpak_sender(mrm), link_mpak_addressee(mrm));
}

/* The network returns an MPAK it could not deliver (or the copy of one put in the mailbox, or a
 * positive acknowledgement) to its sender, the reason in the traffic state (MASC/MPAK Traffic
 * Handling Principles). The network itself (DTESERV, text messages) only logs it, the gateway passes
 * it on to its server, and a mobile or personal subscription that sent the MPAK on the uplink gets
 * the copy queued; its positive acknowledgement is queued by link_posack_send. An MPAK from the TUN
 * device whose IP source is a mobile's address was not sent by that mobile and is only logged. */
static void link_mpak_return(mobitex_t *mobitex, const mobitex_mrm_t *mrm, int traffic_state, int posack)
{
	uint32_t sender = link_mpak_sender(mrm);
	const char *who = (sender == mobitex->tx_base_man) ? "the network"
			: mobitex_gw_is_sender(sender) ? "the gateway" : "its sender";
	const char *what = posack ? "delivered (POSACK_F)"
			 : (traffic_state == MPAK_TS_IN_MAIL) ? "put in the mailbox" : "not delivered";
	uint8_t back[MOBITEX_FRAME_DATA_BYTES];

	if (mrm->kind == MOBITEX_MRM_RETURN) {
		link_return_lost(mobitex, mrm);
		return;
	}
	LOGP_CHAN(DDSP, (traffic_state == MPAK_TS_IN_MAIL || posack) ? LOGL_INFO : LOGL_NOTICE,
		  "MPAK from MAN=%06X to MAN=%06X (%d bytes) %s, returned to %s with traffic state %s.\n",
		  sender, link_mpak_addressee(mrm), mrm->len, what, who, mobitex_traffic_state_name(traffic_state));
	if (mobitex_gw_is_sender(sender)) {
		mobitex_gw_returned(mrm->data, mrm->len, traffic_state, posack);
		return;
	}
	if (posack || mrm->kind != MOBITEX_MRM_SWITCHED)
		return;
	memcpy(back, mrm->data, mrm->len);
	link_set_traffic_state(back, traffic_state);
	link_return_queue(mobitex, sender, back, mrm->len);
}

/* A positive acknowledgement that cannot reach the sender is discarded, never put in the mailbox
 * nor returned (MASC Guide 4.4.1). Takes it over. */
static void link_posack_discard(mobitex_t *mobitex, mobitex_mrm_t *mrm, const char *why)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "Positive acknowledgement to MAN=%06X of an MPAK to MAN=%06X discarded: %s.\n",
		  link_mpak_sender(mrm), link_mpak_addressee(mrm), why);
	free(mrm);
}

/* An MPAK into the mobile's mailbox, its sender told with IN_MAIL (not for a return, which goes to
 * its own sender's mailbox); returns 0 (logged) when the mailbox is full. Takes the MPAK over when
 * it returns 1. */
static int link_mailbox_put(mobitex_t *mobitex, mobitex_mobile_t *mo, mobitex_mrm_t *mrm)
{
	if (mo->mailboxed >= mobitex->link.mailbox_size) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Mailbox of MAN=%06X full (%d MPAKs).\n", mo->man, mo->mailboxed);
		return 0;
	}
	mrm->stored = mobitex->link_now;
	mrm->seq = 0;
	mrm->tries = 0;
	link_fifo_put(&mo->mailbox, mrm);
	mo->mailboxed++;
	if (mrm->kind == MOBITEX_MRM_RETURN)
		LOGP_CHAN(DDSP, LOGL_INFO, "Return of an MPAK from MAN=%06X to MAN=%06X kept in the mailbox of its "
			  "sender.\n", link_mpak_sender(mrm), link_mpak_addressee(mrm));
	else
		link_mpak_return(mobitex, mrm, MPAK_TS_IN_MAIL, 0);
	return 1;
}

/* Whether the mailbox may keep the MPAK: one with MAILBOX_F when the mobile subscribes to the
 * mailbox, and a DTESERV MPAK of the network's with MAILBOX_F (LIVE, GROUPLIST, AREALIST) even when
 * it does not (MIS L16221-16224, L16438-16441, L17015-17018). A return that cannot reach its sender
 * goes to the sender's mailbox without the flag (MIS L13411-13413); a positive acknowledgement
 * never does. */
static int link_mailbox_takes(const mobitex_t *mobitex, const mobitex_mrm_t *mrm)
{
	if (mrm->kind == MOBITEX_MRM_RETURN)
		return mobitex->link.mailbox;
	if (!(mrm->data[MPAK_FLAGS] & MPAK_FLAG_MAILBOX))
		return 0;
	return mobitex->link.mailbox
	    || (link_mpak_sender(mrm) == mobitex->tx_base_man
	     && (mrm->data[MPAK_CLASS_TYPE] >> MPAK_CLASS_SHIFT) == MPAK_CLASS_DTESERV);
}

/* An MPAK that cannot go to the mobile now: into the mailbox or back to the sender. Takes the MPAK
 * over. */
static void link_mpak_undeliverable(mobitex_t *mobitex, mobitex_mobile_t *mo, mobitex_mrm_t *mrm,
				    int traffic_state)
{
	if (mrm->kind == MOBITEX_MRM_POSACK) {
		link_posack_discard(mobitex, mrm, "the sender cannot be reached");
		return;
	}
	if (traffic_state == MPAK_TS_NO_TRANSFER && link_mailbox_takes(mobitex, mrm)
	 && link_mailbox_put(mobitex, mo, mrm))
		return;
	link_mpak_return(mobitex, mrm, traffic_state, 0);
	free(mrm);
}

/* ---- When a mobile listens ---- */

/* A mobile not in normal mode goes to stand-by only right after an SVP6, and only if its
 * transaction timer is not running, no uplink packet of its own is pending and the SVP6 does not
 * list it; then it sleeps until shortly before the next SVP6 (docs/mobitex/08 section 11.11). The
 * timer (TRANSACTION_TIME, in units of 250 ms) starts when the mobile receives an MRM to it, an
 * AKT, a BKD, an SVP6 that lists it or an SVP5 that polls it, and when it queues a packet of its
 * own; an ACK it receives does not start it.
 *
 * The start of the first sweep, with its SVP6, at or after the time (s). */
static double link_svp6_at(const mobitex_t *mobitex, double at)
{
	double cycle = mobitex->tx_cycle_time * MOBITEX_SVP6_TIME_UNIT_S, head = mobitex->sweep_next;

	if (at > head)
		head += ceil((at - head) / cycle) * cycle;
	return head;
}

/* It sent a frame (its own packet, an answer, a repeat): it is awake now and listens at least
 * until the next SVP6. Its timer started when it queued the packet or received the base's frame,
 * at a time not known here, so that gives no more. */
static void link_awake_heard(const mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	if (mobitex->sweep_next > mo->awake_until)
		mo->awake_until = mobitex->sweep_next;
}

/* It received a frame of the base's that started its timer, at start (the base's clock; it
 * receives the frame a downlink latency later, as it receives each SVP6, so the comparison holds
 * in either clock): it stays awake through every SVP6 before the timer ends, and listens until
 * the first SVP6 at or after that, with LINK_TIMER_SPARE_S to spare for its tick timer. Before
 * it has received an SVP6, and with short (an AKT, an MRM it may take for a repeat), its timer
 * may be LINK_TRANSACTION_SHORT_S; a short one replaces what was expected before, but it still
 * listens until the next SVP6. */
static void link_awake_timer(const mobitex_t *mobitex, mobitex_mobile_t *mo, double start, int short_timer)
{
	double length = mobitex->tx_transaction_time * MOBITEX_SVP6_TIME_UNIT_S, until;

	if ((mo->before_svp6 || short_timer) && length > LINK_TRANSACTION_SHORT_S)
		length = LINK_TRANSACTION_SHORT_S;
	until = link_svp6_at(mobitex, start + length - LINK_TIMER_SPARE_S);

	if (short_timer || until > mo->awake_until)
		mo->awake_until = until;
}

/* Its MODE MPAK (MIS 8:75): 1 battery saving, 0 normal. The only frame that tells the mode (with
 * REVISION INFO 0). */
void link_mode(mobitex_t *mobitex, uint32_t man, int battery)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 1);
	enum mobitex_mode mode = battery ? MOBITEX_MODE_BATTERY : MOBITEX_MODE_NORMAL;

	if (!mo || mo->group)
		return;
	if (mo->mode != mode)
		LOGP_CHAN(DDSP, LOGL_INFO, "MAN=%06X: %s mode.\n", man, battery ? "battery-saving" : "normal");
	mo->mode = mode;
}

/* It registered (BORN, ACTIVE, ROAM or MODE): until the base sends the next SVP6 its transaction
 * timer may have the terminal's own length. That SVP6 is sent after the registration was
 * received, so it reaches the mobile after the mobile sent it, whatever the latencies. An ACTIVE
 * that answers an SVP5 poll is no registration: the mobile was awake for the SVP6 after the SVP5.
 * Returns 1 for a registration, 0 for such an answer. */
int link_registered(mobitex_t *mobitex, uint32_t man)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 1);

	if (!mo || mo->group)
		return 0;
	if (mo->poll_answer_at && mobitex->link_now - mo->poll_answer_at < LINK_ANSWER_LATEST_S)
		return 0;
	mo->before_svp6 = 1;
	return 1;
}

/* An SVP5 polling it went out, ending frame_s from now: if it answers, its timer started at the
 * end. */
void link_svp5_sent(mobitex_t *mobitex, uint32_t man, double frame_s)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 0);

	if (!mo)
		return;
	if (!mo->inactive)
		LOGP_CHAN(DDSP, LOGL_INFO, "MAN=%06X: no MPAK for %.0f s, polled so that a stuck send queue goes on.\n",
			  man, mobitex->link_now - mo->recover_at);
	mo->svp5_at = mobitex->link_now + frame_s;
	mo->recover_at = mobitex->link_now;
}

/* Does a frame of frame_s seconds, started now, end before the next sweep? Nothing may overlap
 * the sweeps a battery saving mobile wakes for. */
int link_fits(const mobitex_t *mobitex, double frame_s)
{
	return !mobitex->link_tx_until || mobitex->link_now + frame_s <= mobitex->link_tx_until;
}

static double link_shift(const mobitex_t *mobitex, const mobitex_mobile_t *mo);
static double link_slack(const mobitex_t *mobitex, const mobitex_mobile_t *mo);

/* Does the mobile listen for a frame of frame_s seconds sent now, and its answer? One in normal
 * mode always, and every one while no SVP6 goes (a mobile stands by only after an SVP6); one in
 * battery saving or unknown mode only while it is surely awake, a group only after an SVP6 listed
 * it. */
static int link_listens(const mobitex_t *mobitex, const mobitex_mobile_t *mo, double frame_s)
{
	if (!mobitex->tx_svp_auto || (mo->mode == MOBITEX_MODE_NORMAL && !mo->group))
		return 1;
	return mobitex->link_now + frame_s + link_shift(mobitex, mo) + link_slack(mobitex, mo) < mo->awake_until;
}

/* Sort MANs, the highest first */
static void link_sort_descending(uint32_t *list, int n)
{
	int i, j;

	for (i = 1; i < n; i++) {
		for (j = i; j > 0 && list[j] > list[j - 1]; j--) {
			uint32_t swap = list[j];

			list[j] = list[j - 1];
			list[j - 1] = swap;
		}
	}
}

/* Is the MAN among the first n of the list? */
static int link_listed(const uint32_t *list, int n, uint32_t man)
{
	int i;

	for (i = 0; i < n; i++) {
		if (list[i] == man)
			return 1;
	}
	return 0;
}

/* The mobile with this MAN, or NULL */
static const mobitex_mobile_t *link_mobile_find(const mobitex_t *mobitex, uint32_t man)
{
	const mobitex_mobile_t *mo;

	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->man == man)
			return mo;
	}
	return NULL;
}

/* The members of a group from --group listed after the group: those the base knows that are
 * active, not in normal mode and may be asleep, so that a terminal that looks only for its own MAN
 * in the list wakes as well. Members that do not fit in the list are left out. Returns the new
 * number of list entries. */
static int link_svp6_members(const mobitex_t *mobitex, const mobitex_group_t *group, uint32_t *list, int n,
			     int max)
{
	const mobitex_mobile_t *member;
	int i;

	for (i = 0; i < group->members; i++) {
		member = link_mobile_find(mobitex, group->member[i]);
		if (!member || member->inactive || member->mode == MOBITEX_MODE_NORMAL
		 || member->awake_until > mobitex->link_now + LINK_SVP6_AWAKE_S || link_listed(list, n, member->man))
			continue;
		if (n >= max) {
			LOGP_CHAN(DDSP, LOGL_INFO, "SVP6: no room for MAN=%06X, member of group MAN=%06X.\n",
				  member->man, group->man);
			continue;
		}
		list[n++] = member->man;
	}
	return n;
}

/* The SVP6 traffic list: the mobiles not in normal mode and the groups with traffic waiting that
 * may be asleep, sorted descending (docs/mobitex/08 section 11.6). A mobile in normal mode ignores
 * SVP6, so listing one whose mode is unknown does no harm. A terminal wakes for a group MAN of its
 * GROUPLIST in the list; the members of a listed group from --group are listed as well, when there
 * is room. Returns their number; *g7 is set for traffic to the All Terminals group. */
int link_svp6_list(const mobitex_t *mobitex, uint32_t *list, int max, int *g7)
{
	const mobitex_mobile_t *mo;
	const mobitex_group_t *group;
	int n = 0, groups_listed = 0, i;

	*g7 = 0;
	for (mo = mobitex->mobiles; mo && n < max; mo = mo->next) {
		if (!mo->queue || mo->inactive || (mo->mode == MOBITEX_MODE_NORMAL && !mo->group))
			continue;
		if (mo->awake_until > mobitex->link_now + LINK_SVP6_AWAKE_S)
			continue;
		if (mo->man == MOBITEX_ALL_TERMINALS_GROUP)
			*g7 = 1;
		else if (mo->group)
			groups_listed = 1;
		list[n++] = mo->man;
	}
	for (i = 0; groups_listed && i < mobitex_groups_n; i++) {
		group = &mobitex_groups[i];
		if (link_listed(list, n, group->man))
			n = link_svp6_members(mobitex, group, list, n, max);
	}
	link_sort_descending(list, n);
	return n;
}

/* An SVP6 went out now, listing n mobiles: every mobile registered before it now has our
 * transaction time, and each listed one starts its timer at it. */
void link_svp6_sent(mobitex_t *mobitex, const uint32_t *list, int n)
{
	mobitex_mobile_t *mo;
	int i;

	for (mo = mobitex->mobiles; mo; mo = mo->next)
		mo->before_svp6 = 0;
	for (i = 0; i < n; i++) {
		mo = link_mobile_get(mobitex, list[i], 0);
		if (mo)
			link_awake_timer(mobitex, mo, mobitex->link_now, 0);
	}
}

/* ---- Activity of a mobile ---- */

/* A good MRM from the mobile replaces what was held of an earlier one. */
static void link_ul_hold_clear(mobitex_mobile_t *mo)
{
	mo->ul_hold_blocks = 0;
	mo->ul_due = 0;
}

/* The mobile is inactive, for the reason why: its queue goes to the mailbox or back to the
 * senders. One the network inactivated (polled) is polled with SVP5; one that sent INACTIVE itself
 * has its radio off and is not. */
static void link_set_inactive(mobitex_t *mobitex, mobitex_mobile_t *mo, const char *why, int polled)
{
	mobitex_mrm_t *mrm;

	if (!mo->inactive) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MAN=%06X inactive (%s), %d MPAKs waiting for it.\n", mo->man, why,
			  mo->queued);
		mo->inactive_at = mobitex->link_now;
	}
	mo->polled = polled;
	mo->inactive = 1;
	mo->tx = LINK_IDLE;
	mo->dl_reb = 0;
	mo->abd_blocks = 0;
	if (mobitex->link_grant_man == mo->man)
		mobitex->link_grant_man = 0;
	link_ul_hold_clear(mo);
	while ((mrm = link_queue_take(mobitex, mo)))
		link_mpak_undeliverable(mobitex, mo, mrm, MPAK_TS_NO_TRANSFER);
}

void link_inactive(mobitex_t *mobitex, uint32_t man)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 1);

	if (mo)
		link_set_inactive(mobitex, mo, "INACTIVE", 0);
}

/* The mailbox of a mobile active again goes out in its order, ahead of what came since; the
 * traffic state OK becomes FROM_MAIL. Returns the number of MPAKs. */
static int link_mailbox_release(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	mobitex_mrm_t *mrm;
	int n = 0;

	while ((mrm = link_fifo_take(&mo->mailbox))) {
		mo->mailboxed--;
		if (link_traffic_state(mrm->data) == MPAK_TS_OK)
			link_set_traffic_state(mrm->data, MPAK_TS_FROM_MAIL);
		link_queue_put(mobitex, mo, mrm);
		n++;
	}
	return n;
}

/* Any frame from a mobile: it is in reach. */
void link_heard(mobitex_t *mobitex, uint32_t man)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 1);
	int n, was_inactive;

	if (!mo)
		return;
	mo->failures = 0;
	mo->akt_ok = 1;
	if (!mo->heard)
		mo->recover_at = mobitex->link_now;
	mo->heard = 1;
	/* it sends: awake until the next SVP6 at least; if it answers an SVP5 poll, its timer started
	 * at the SVP5 */
	link_awake_heard(mobitex, mo);
	if (mo->svp5_at && mobitex->link_now - mo->svp5_at < mobitex->tx_transaction_time * MOBITEX_SVP6_TIME_UNIT_S) {
		link_awake_timer(mobitex, mo, mo->svp5_at, 0);
		mo->poll_answer_at = mobitex->link_now;
	}
	mo->svp5_at = 0;
	/* an active mobile's mailbox holds the MPAKs that failed MAX_REP while it stayed active */
	if (!mo->inactive && !mo->mailbox)
		return;
	was_inactive = mo->inactive;
	mo->inactive = 0;
	mo->polled = 0;
	n = link_mailbox_release(mobitex, mo);
	LOGP_CHAN(DDSP, LOGL_NOTICE, "MAN=%06X %s, %d MPAKs from the mailbox go out.\n", man,
		  was_inactive ? "active again" : "heard again", n);
}

/* ---- Downlink MPAKs into the queues ---- */

/* Is there room for one more MPAK to that mobile? An inactive mobile's MPAKs are handled at once:
 * mailbox or back to the sender. */
int link_mpak_room(mobitex_t *mobitex, uint32_t man)
{
	const mobitex_mobile_t *mo;

	if (!link_queue_man(man, &man))
		return 1;
	mo = link_mobile_get(mobitex, man, 0);
	if (mo && mo->inactive)
		return 1;
	if (mo && mo->queued >= mobitex->link.mobile_queue)
		return 0;
	return mobitex->link_pending < mobitex->link.pending_queue;
}

/* The MPAKs waiting in the queue of that mobile or group */
int link_mpak_queued(mobitex_t *mobitex, uint32_t man)
{
	const mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 0);

	return mo ? mo->queued : 0;
}

/* Whether an MPAK to man for which same(mpak, len, arg) is true waits in the queue it goes into, the one being sent
 * and not yet acknowledged included. Positive acknowledgements and returns on their way back are not looked at. */
int link_mpak_waiting(mobitex_t *mobitex, uint32_t man, int (*same)(const uint8_t *mpak, int len, const void *arg),
		      const void *arg)
{
	const mobitex_mobile_t *mo;
	const mobitex_mrm_t *mrm;

	if (!link_queue_man(man, &man))
		return 0;
	mo = link_mobile_get(mobitex, man, 0);
	for (mrm = mo ? mo->queue : NULL; mrm; mrm = mrm->next) {
		if (mrm->kind == MOBITEX_MRM_MPAK && same(mrm->data, mrm->len, arg))
			return 1;
	}
	return 0;
}

/* Gregorian leap years: every 4th, but not every 100th unless every 400th */
#define LINK_LEAP_EVERY		4
#define LINK_LEAP_NOT_EVERY	100
#define LINK_LEAP_STILL_EVERY	400

static int link_leap_year(int year)
{
	return (year % LINK_LEAP_EVERY == 0 && year % LINK_LEAP_NOT_EVERY != 0) || year % LINK_LEAP_STILL_EVERY == 0;
}

/* The stamp of a local time after LINK_TIME_LAST_YEAR, with the date moved to the latest year up to
 * then that has the same calendar (leap year or not, the same weekday on 1 January): a terminal
 * shows the right day, month, weekday and time, and the minutes do not wrap. */
static uint32_t link_retro_minute(const struct tm *local)
{
	int year = local->tm_year + LINK_TM_YEAR_BASE;
	int jan1_wday = ((local->tm_wday - local->tm_yday) % LINK_DAYS_PER_WEEK + LINK_DAYS_PER_WEEK)
			% LINK_DAYS_PER_WEEK;
	int days = 0, match_days = 0;
	int past;

	for (past = LINK_TIME_EPOCH_YEAR; past <= LINK_TIME_LAST_YEAR; past++) {
		if (link_leap_year(past) == link_leap_year(year)
		 && (LINK_TIME_EPOCH_WDAY + days) % LINK_DAYS_PER_WEEK == jan1_wday)
			match_days = days;
		days += LINK_DAYS_PER_YEAR + link_leap_year(past);
	}
	return ((uint32_t)(match_days + local->tm_yday) * LINK_HOURS_PER_DAY + (uint32_t)local->tm_hour)
	       * LINK_MINUTES_PER_HOUR + (uint32_t)local->tm_min;
}

/* The network's time stamp (MASC/MPAK "Time"): the minutes of local time since 1985-01-01 00:00,
 * inserted when the packet enters the network; senders leave it 0. Its 3 bytes keep the low 24
 * bits, or with retro_time the date is moved back as above. */
static uint32_t link_network_minute(const mobitex_t *mobitex)
{
	time_t now = time(NULL);
	struct tm local;
	time_t epoch;
	struct tm epoch_tm = { .tm_year = LINK_TIME_EPOCH_YEAR - LINK_TM_YEAR_BASE, .tm_mon = 0, .tm_mday = 1,
			       .tm_isdst = -1 };

	localtime_r(&now, &local);
	if (mobitex->link.retro_time && local.tm_year + LINK_TM_YEAR_BASE > LINK_TIME_LAST_YEAR)
		return link_retro_minute(&local);
	epoch = mktime(&epoch_tm);
	/* both converted to local wall-clock time the same way */
	return (uint32_t)((now + local.tm_gmtoff - (epoch + epoch_tm.tm_gmtoff)) / MOBITEX_S_PER_MINUTE);
}

/* Write the network's current time stamp, MPAK_TIME_BYTES bytes, to stamp */
void link_time_stamp(const mobitex_t *mobitex, uint8_t *stamp)
{
	osmo_store32be_ext(link_network_minute(mobitex), stamp, MPAK_TIME_BYTES);
}

/* User data (PSUBCOM: TEXT, DATA, STATUS, HPDATA) carries the time in its first 3 bytes: stamped
 * here when the sender left it 0. An MPAK with an address list has the list in that place and is
 * not stamped. */
static void link_mpak_stamp_time(const mobitex_t *mobitex, mobitex_mrm_t *mrm)
{
	uint8_t class_type = mrm->data[MPAK_CLASS_TYPE];
	uint8_t *stamp = mrm->data + MPAK_HEADER_BYTES;

	if (mrm->len < MPAK_HEADER_BYTES + MPAK_TIME_BYTES || (class_type >> MPAK_CLASS_SHIFT) != MPAK_CLASS_PSUBCOM
	 || (class_type & MPAK_FLAG_EXTERN) || (mrm->data[MPAK_FLAGS] & MPAK_FLAG_SENDLIST)
	 || osmo_load32be_ext_2(stamp, MPAK_TIME_BYTES))
		return;
	link_time_stamp(mobitex, stamp);
}

/* An MPAK to a personal subscription logged in nowhere. When the mailbox may keep it (link_mailbox_takes), it is
 * kept in the mailbox of an entry for the subscription's MAN until the subscription logs in (MIS L2276-2278); the
 * entry is inactive and never polled, so it takes no part in the traffic. Otherwise the MPAK goes back to its sender
 * with NO_TRANSFER. Takes the MPAK over. */
static void link_mpak_at_rest(mobitex_t *mobitex, uint32_t man, mobitex_mrm_t *mrm)
{
	mobitex_mobile_t *mo = NULL;

	if (link_mailbox_takes(mobitex, mrm))
		mo = link_mobile_get(mobitex, man, 1);
	if (!mo) {
		link_mpak_return(mobitex, mrm, MPAK_TS_NO_TRANSFER, 0);
		free(mrm);
		return;
	}
	mo->inactive = 1;
	link_mpak_undeliverable(mobitex, mo, mrm, MPAK_TS_NO_TRANSFER);
}

/* Subscription man has logged in at the terminal: the MPAKs the mailbox kept for it go to the terminal with traffic
 * state FROM_MAIL, and its mailbox entry is removed. Returns how many MPAKs went. */
int link_psub_login(mobitex_t *mobitex, uint32_t man, uint32_t terminal)
{
	mobitex_mobile_t **link, *mo, *to;
	mobitex_mrm_t *mrm;
	int n = 0;

	for (link = &mobitex->mobiles; (mo = *link) && mo->man != man; link = &mo->next)
		;
	if (!mo)
		return 0;
	*link = mo->next;
	to = link_mobile_get(mobitex, terminal, 1);
	while ((mrm = link_fifo_take(&mo->mailbox))) {
		if (link_traffic_state(mrm->data) == MPAK_TS_OK)
			link_set_traffic_state(mrm->data, MPAK_TS_FROM_MAIL);
		n++;
		if (!to) {
			link_mpak_return(mobitex, mrm, MPAK_TS_NO_TRANSFER, 0);
			free(mrm);
		} else if (to->inactive) {
			link_mpak_undeliverable(mobitex, to, mrm, MPAK_TS_NO_TRANSFER);
		} else {
			link_queue_put(mobitex, to, mrm);
		}
	}
	free(mo);
	return n;
}

/* Is it a DTESERV DIE, with or without the external flag? */
static int link_mpak_is_die(const uint8_t *mpak)
{
	return (mpak[MPAK_CLASS_TYPE] & ~MPAK_FLAG_EXTERN) == ((MPAK_CLASS_DTESERV << MPAK_CLASS_SHIFT) | MPAK_DTE_DIE);
}

/* Whether a DIE to this MAN is held back: always, unless the environment variable MOBITEX_ALLOW_DIE
 * is 1. Logged when it is. A DIE stops a mobile's traffic, and a Palm VII may clear its own MAN. */
int link_die_guarded(const mobitex_t *mobitex, uint32_t dest_man)
{
	const char *allow = getenv("MOBITEX_ALLOW_DIE");

	if (allow && !strcmp(allow, "1"))
		return 0;
	LOGP_CHAN(DDSP, LOGL_NOTICE, "WARNING: DIE to MAN=%06X not sent. MOBITEX_ALLOW_DIE=1 in the environment "
		  "allows it.\n", dest_man);
	return 1;
}

/* A copy of a downlink MPAK to queue, stamped with the time, or NULL (logged) when it does not fit
 * one MRM, there is no memory, or it is a DIE that is held back */
static mobitex_mrm_t *link_mrm_new(const mobitex_t *mobitex, uint32_t dest_man, const uint8_t *mpak, int mpak_len,
				   enum mobitex_mrm_kind kind)
{
	mobitex_mrm_t *mrm;

	if (mpak_len < MPAK_HEADER_BYTES || mpak_len > MOBITEX_MPAK_MAX_BYTES) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "MPAK of %d bytes to MAN=%06X does not fit one MRM, not queued.\n",
			  mpak_len, dest_man);
		return NULL;
	}
	if (link_mpak_is_die(mpak) && link_die_guarded(mobitex, dest_man))
		return NULL;
	mrm = calloc(1, sizeof(*mrm));
	if (!mrm) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "No memory for an MPAK to MAN=%06X.\n", dest_man);
		return NULL;
	}
	memcpy(mrm->data, mpak, mpak_len);
	mrm->len = mpak_len;
	mrm->kind = kind;
	link_mpak_stamp_time(mobitex, mrm);
	return mrm;
}

/* Is the mobile's queue or the base's queue full? */
static int link_queue_full(const mobitex_t *mobitex, const mobitex_mobile_t *mo)
{
	return mo->queued >= mobitex->link.mobile_queue || mobitex->link_pending >= mobitex->link.pending_queue;
}

/* An MPAK that finds the queue full goes back to its sender with CONGEST; a positive acknowledgement
 * is discarded, and a return goes to the mailbox of its sender or is discarded as one that cannot
 * reach it. Takes the MPAK over. */
static void link_mpak_congest(mobitex_t *mobitex, mobitex_mobile_t *mo, uint32_t queue_man, mobitex_mrm_t *mrm)
{
	LOGP_CHAN(DDSP, LOGL_NOTICE, "Queue full (MAN=%06X: %d of %d, base: %d of %d).\n", queue_man,
		  mo->queued, mobitex->link.mobile_queue, mobitex->link_pending, mobitex->link.pending_queue);
	if (mrm->kind == MOBITEX_MRM_POSACK) {
		link_posack_discard(mobitex, mrm, "the queue is full");
		return;
	}
	if (mrm->kind == MOBITEX_MRM_RETURN) {
		link_mpak_undeliverable(mobitex, mo, mrm, MPAK_TS_NO_TRANSFER);
		return;
	}
	link_mpak_return(mobitex, mrm, MPAK_TS_CONGEST, 0);
	free(mrm);
}

/* Queue a downlink MPAK (header and payload) to a mobile. The base holds BASE STATION PENDING
 * QUEUE MPAKs in all and BASE STATION INDIVIDUAL MOBILE QUEUE per mobile; beyond that an MPAK goes
 * back to its sender with CONGEST. Each mobile's MPAKs go out in queue order, the next one after
 * the mobile's ACK. An MPAK to a personal subscription goes into the queue of the terminal it is
 * logged in at. A positive acknowledgement to its sender is discarded where another MPAK would go to
 * the mailbox or back; a return to its sender goes to the sender's mailbox there or is discarded. */
static void link_mpak_enqueue(mobitex_t *mobitex, uint32_t dest_man, const uint8_t *mpak, int mpak_len,
			      enum mobitex_mrm_kind kind)
{
	uint32_t queue_man = dest_man;
	int at_rest = !link_queue_man(dest_man, &queue_man);
	mobitex_mobile_t *mo = at_rest ? NULL : link_mobile_get(mobitex, queue_man, 1);
	mobitex_mrm_t *mrm;

	if (!at_rest && !mo)
		return;
	mrm = link_mrm_new(mobitex, dest_man, mpak, mpak_len, kind);
	if (!mrm)
		return;
	if (at_rest && kind == MOBITEX_MRM_POSACK) {
		link_posack_discard(mobitex, mrm, "the subscription is logged in nowhere");
		return;
	}
	if (at_rest) {
		link_mpak_at_rest(mobitex, dest_man, mrm);
		return;
	}
	if (mo->inactive) {
		link_mpak_undeliverable(mobitex, mo, mrm, MPAK_TS_NO_TRANSFER);
		return;
	}
	if (link_queue_full(mobitex, mo)) {
		link_mpak_congest(mobitex, mo, queue_man, mrm);
		return;
	}
	link_queue_put(mobitex, mo, mrm);
}

void link_mpak_queue(mobitex_t *mobitex, uint32_t dest_man, const uint8_t *mpak, int mpak_len)
{
	link_mpak_enqueue(mobitex, dest_man, mpak, mpak_len, MOBITEX_MRM_MPAK);
}

/* The log line of an MPAK switched to its addressee, or to the terminal queue_man a personal
 * subscription is logged in at */
static void link_switch_log(const mobitex_t *mobitex, uint32_t sender, uint32_t dest, uint32_t queue_man,
			    int mpak_len)
{
	if (queue_man != dest)
		LOGP_CHAN(DDSP, LOGL_INFO, "MPAK from MAN=%06X to subscription MAN=%06X (%d bytes) switched to "
			  "MAN=%06X, where it is logged in.\n", sender, dest, mpak_len, queue_man);
	else
		LOGP_CHAN(DDSP, LOGL_INFO, "MPAK from MAN=%06X to MAN=%06X (%d bytes) switched to it.\n",
			  sender, dest, mpak_len);
}

/* An HPDATA MPAK to a subscriber not known here, taken by the gateway's tunnel when its datagram is
 * for it. Returns 1 if taken. */
static int link_switch_cudp(const uint8_t *mpak, int mpak_len, uint32_t sender, uint32_t dest)
{
	return mpak[MPAK_CLASS_TYPE] == ((MPAK_CLASS_PSUBCOM << MPAK_CLASS_SHIFT) | MPAK_PSUB_HPDATA)
	    && mobitex_gw_tun_cudp(sender, dest, mpak + MPAK_HEADER_BYTES, mpak_len - MPAK_HEADER_BYTES);
}

/* Whether an MPAK can go back to this sender: the gateway, a personal subscription or a mobile this base knows,
 * not the network itself */
static int link_sender_known(mobitex_t *mobitex, uint32_t sender)
{
	uint32_t terminal;

	return sender != mobitex->tx_base_man
	    && (mobitex_gw_is_sender(sender) || psub_route(sender, &terminal) != PSUB_ROUTE_OTHER
	     || link_mobile_get(mobitex, sender, 0));
}

/* An MPAK that cannot be switched goes back to its sender with traffic state NO_TRANSFER, for the
 * reason why. One from a sender not known here (MIS 7:31 allows only the terminal and the
 * subscriptions logged in at it) has no one to go back to and is only logged. */
static void link_switch_back(mobitex_t *mobitex, const uint8_t *mpak, int mpak_len, uint32_t sender, uint32_t dest,
			     const char *why)
{
	uint8_t back[MOBITEX_FRAME_DATA_BYTES];

	if (!link_sender_known(mobitex, sender)) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MPAK from MAN=%06X to MAN=%06X (%d bytes): %s, and its sender is not "
			  "known here, discarded.\n", sender, dest, mpak_len, why);
		return;
	}
	memcpy(back, mpak, mpak_len);
	link_set_traffic_state(back, MPAK_TS_NO_TRANSFER);
	LOGP_CHAN(DDSP, LOGL_NOTICE, "MPAK from MAN=%06X to MAN=%06X (%d bytes): %s, returned to its sender with "
		  "traffic state NO_TRANSFER.\n", sender, dest, mpak_len, why);
	link_return_queue(mobitex, sender, back, mpak_len);
}

/* An MPAK from a mobile to a MAN this base has not heard, which the mailbox may keep (MAILBOX_F, not
 * with --mailbox 0): an entry for that MAN, inactive and never polled, whose mailbox goes out when it is
 * first heard. Returns 0 when the MPAK is not for the mailbox; a group, the network and the gateway
 * are never terminals. */
static int link_switch_mailbox(mobitex_t *mobitex, const uint8_t *mpak, uint32_t man)
{
	mobitex_mobile_t *mo;

	if (!(mpak[MPAK_FLAGS] & MPAK_FLAG_MAILBOX) || !mobitex->link.mailbox || link_is_group(man)
	 || man == mobitex->tx_base_man || mobitex_gw_is_sender(man))
		return 0;
	mo = link_mobile_get(mobitex, man, 1);
	if (!mo)
		return 0;
	mo->inactive = 1;
	return 1;
}

/* Switching between subscribers (MASC/MPAK Traffic Handling Principles): an MPAK from a mobile to
 * another subscriber goes to that subscriber as it is. One for a subscriber that cannot be reached,
 * a terminal known as inactive, a personal subscription logged in nowhere or, with MAILBOX_F and
 * the mailbox on, a MAN not heard yet, goes to the mailbox as the network's own MPAKs do or back to its
 * sender (MASC L6336-6340, L6369-6390; MIS L2276-2278). Any other to a MAN not known here goes back
 * with traffic state NO_TRANSFER, not ERROR or ILLEGAL: a terminal may take an MPAK returned ILLEGAL
 * for the network's order to deactivate it. One from a sender not known here goes nowhere (MIS 7:31).
 * A mobile may send to itself. An MPAK to a personal subscription goes, its addressee kept, to the
 * terminal the subscription is logged in at. A group from --group is always known here; its MAN is
 * never a personal subscription's. */
static void link_switch_one(mobitex_t *mobitex, const uint8_t *mpak, int mpak_len)
{
	uint32_t sender, dest, queue_man;
	const mobitex_mobile_t *mo;
	int at_rest;
	const char *why;

	sender = osmo_load32be_ext_2(mpak + MPAK_SENDER, MOBITEX_MAN_BYTES);
	dest = osmo_load32be_ext_2(mpak + MPAK_ADDRESSEE, MOBITEX_MAN_BYTES);
	queue_man = dest;
	at_rest = !link_queue_man(dest, &queue_man);
	mo = at_rest ? NULL : link_mobile_get(mobitex, queue_man, link_group_find(queue_man) != NULL);
	if (mo && !mo->inactive) {
		link_switch_log(mobitex, sender, dest, queue_man, mpak_len);
		link_mpak_enqueue(mobitex, dest, mpak, mpak_len, MOBITEX_MRM_SWITCHED);
		return;
	}
	if (!mo && !at_rest && queue_man == dest && link_switch_cudp(mpak, mpak_len, sender, dest))
		return;
	why = at_rest ? "that subscription is logged in nowhere"
	    : mo ? "that subscriber is inactive" : "no such subscriber here";
	if (!link_sender_known(mobitex, sender) || (!mo && !at_rest && !link_switch_mailbox(mobitex, mpak, queue_man))) {
		link_switch_back(mobitex, mpak, mpak_len, sender, dest, why);
		return;
	}
	LOGP_CHAN(DDSP, LOGL_INFO, "MPAK from MAN=%06X to MAN=%06X (%d bytes): %s, to the mailbox or back to its "
		  "sender.\n", sender, dest, mpak_len, mo || at_rest ? why : "not heard here yet");
	link_mpak_enqueue(mobitex, dest, mpak, mpak_len, MOBITEX_MRM_SWITCHED);
}

/* An MPAK whose address list cannot be used goes back whole to its sender with traffic state
 * NO_TRANSFER */
static void link_sendlist_refuse(mobitex_t *mobitex, const uint8_t *mpak, int mpak_len, uint32_t sender)
{
	uint8_t back[MOBITEX_FRAME_DATA_BYTES];

	if (!link_sender_known(mobitex, sender)) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MPAK from MAN=%06X (%d bytes): its address list cannot be used, and its "
			  "sender is not known here, discarded.\n", sender, mpak_len);
		return;
	}
	memcpy(back, mpak, mpak_len);
	link_set_traffic_state(back, MPAK_TS_NO_TRANSFER);
	LOGP_CHAN(DDSP, LOGL_NOTICE, "MPAK from MAN=%06X (%d bytes): its address list cannot be used, returned "
		  "to its sender with traffic state NO_TRANSFER.\n", sender, mpak_len);
	link_return_queue(mobitex, sender, back, mpak_len);
}

/* An MPAK with an address list (MIS 7:24, MASC Guide 4.3 and 6.2.4): the header's addressee is the
 * network and the addressees are those listed. The network makes one copy per listed addressee,
 * identical but for SENDLIST_F cleared, the list left out and that addressee in the addressee
 * field, and switches each copy as any other MPAK. An MPAK whose list the network cannot unpack (a
 * packet type that takes no list, a number of addressees outside 1 to 7, a list cut short) goes
 * back whole, list included, to its sender with traffic state NO_TRANSFER, not ILLEGAL, as above. */
static void link_switch_sendlist(mobitex_t *mobitex, const uint8_t *mpak, int mpak_len)
{
	const uint8_t *list = mpak + MPAK_HEADER_BYTES;
	uint8_t class_type = mpak[MPAK_CLASS_TYPE], type = class_type & MPAK_TYPE_MASK;
	uint32_t sender = osmo_load32be_ext_2(mpak + MPAK_SENDER, MOBITEX_MAN_BYTES);
	uint8_t copy[MOBITEX_FRAME_DATA_BYTES];
	int copy_len = mpak_len - MPAK_SENDLIST_BYTES, count = 0, i;

	if (copy_len >= MPAK_HEADER_BYTES)
		count = list[MPAK_SENDLIST_COUNT];
	if ((class_type & MPAK_FLAG_EXTERN) || type < MPAK_PSUB_TEXT || type > MPAK_PSUB_HPDATA
	 || count < 1 || count > MPAK_SENDLIST_MAX_ADDRESSEES) {
		link_sendlist_refuse(mobitex, mpak, mpak_len, sender);
		return;
	}
	LOGP_CHAN(DDSP, LOGL_INFO, "MPAK from MAN=%06X (%d bytes) with an address list: one copy to each of %d "
		  "addressees.\n", sender, mpak_len, count);
	memcpy(copy, mpak, MPAK_HEADER_BYTES);
	copy[MPAK_FLAGS] &= (uint8_t)~MPAK_FLAG_SENDLIST;
	memcpy(copy + MPAK_HEADER_BYTES, list + MPAK_SENDLIST_BYTES, (size_t)(copy_len - MPAK_HEADER_BYTES));
	for (i = 0; i < count; i++) {
		memcpy(copy + MPAK_ADDRESSEE, list + MPAK_SENDLIST_MANS + (size_t)i * MOBITEX_MAN_BYTES,
		       MOBITEX_MAN_BYTES);
		link_switch_one(mobitex, copy, copy_len);
	}
}

/* An MPAK returned with UNKNOWN_F that goes back to no one: one in a traffic state other than OK
 * or FROM_MAIL, or one from a group. Logs it and returns 1 for such an MPAK. */
static int link_unknown_discarded(const mobitex_t *mobitex, uint32_t sender, uint32_t dest, uint8_t traffic_state,
				  int mpak_len)
{
	if (traffic_state != MPAK_TS_OK && traffic_state != MPAK_TS_FROM_MAIL) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MPAK from MAN=%06X to MAN=%06X (%d bytes) with traffic state %s came "
			  "back with UNKNOWN_F, discarded.\n", sender, dest, mpak_len,
			  mobitex_traffic_state_name(traffic_state));
		return 1;
	}
	if (link_is_group(sender)) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MPAK from group MAN=%06X to MAN=%06X (%d bytes) came back with "
			  "UNKNOWN_F, discarded.\n", sender, dest, mpak_len);
		return 1;
	}
	return 0;
}

/* The return of an MPAK that came back with UNKNOWN_F to its sender: the gateway, a personal
 * subscription or a mobile this base knows; to any other sender it is only logged. */
static void link_unknown_back(mobitex_t *mobitex, uint32_t sender, const uint8_t *back, int mpak_len)
{
	if (mobitex_gw_is_sender(sender))
		mobitex_gw_returned(back, mpak_len, MPAK_TS_NO_TRANSFER, 0);
	else
		link_return_queue(mobitex, sender, back, mpak_len);
}

/* An MPAK a mobile returned with UNKNOWN_F (MASC Guide 4.4.4 and 4.4.7, MIS 7:20): the subscriber
 * it was for is not at that terminal, which leaves the addresses, the other flags and the traffic
 * state as they were. One with traffic state OK or FROM_MAIL had been switched to that terminal and
 * goes back to its sender with traffic state NO_TRANSFER and UNKNOWN_F cleared, as any MPAK that
 * did not reach its addressee: to the gateway, to a personal subscription as any MPAK to it, or to
 * a mobile this base knows. One from the network itself, from a group (which sends nothing) or
 * from a subscriber not known here is only logged. One in another traffic state was a return the
 * network had made to the terminal, the network was its last sender, and it is discarded. */
static void link_switch_unknown(mobitex_t *mobitex, const uint8_t *mpak, int mpak_len)
{
	uint32_t sender = osmo_load32be_ext_2(mpak + MPAK_SENDER, MOBITEX_MAN_BYTES);
	uint32_t dest = osmo_load32be_ext_2(mpak + MPAK_ADDRESSEE, MOBITEX_MAN_BYTES);
	uint8_t back[MOBITEX_FRAME_DATA_BYTES];

	if (link_unknown_discarded(mobitex, sender, dest, link_traffic_state(mpak), mpak_len))
		return;
	memcpy(back, mpak, mpak_len);
	back[MPAK_FLAGS] &= (uint8_t)~MPAK_FLAG_UNKNOWN;
	link_set_traffic_state(back, MPAK_TS_NO_TRANSFER);
	LOGP_CHAN(DDSP, LOGL_NOTICE, "MPAK from MAN=%06X to MAN=%06X (%d bytes) came back with UNKNOWN_F, returned to "
		  "its sender with traffic state NO_TRANSFER.\n", sender, dest, mpak_len);
	link_unknown_back(mobitex, sender, back, mpak_len);
}

/* An MPAK from a mobile: one it returned with UNKNOWN_F back to its sender, any other switched to
 * its addressee or, with an address list, to each one listed */
void link_switch_mpak(mobitex_t *mobitex, const uint8_t *mpak, int mpak_len)
{
	if (mpak_len < MPAK_HEADER_BYTES || mpak_len > MOBITEX_FRAME_DATA_BYTES)
		return;
	if (mpak[MPAK_FLAGS] & MPAK_FLAG_UNKNOWN)
		link_switch_unknown(mobitex, mpak, mpak_len);
	else if (mpak[MPAK_FLAGS] & MPAK_FLAG_SENDLIST)
		link_switch_sendlist(mobitex, mpak, mpak_len);
	else
		link_switch_one(mobitex, mpak, mpak_len);
}

/* A mobile in normal mode that does not answer may have changed its mode with its MODE lost (it
 * sends MODE again only at power-on): it is reached as a battery saving one from now on. */
static void link_mode_forget(const mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	if (mo->mode != MOBITEX_MODE_NORMAL)
		return;
	LOGP_CHAN(DDSP, LOGL_INFO, "MAN=%06X: mode unknown again.\n", mo->man);
	mo->mode = MOBITEX_MODE_UNKNOWN;
}

/* The queue head of a mobile has failed, for the reason why. */
static void link_mpak_failed(mobitex_t *mobitex, mobitex_mobile_t *mo, const char *why)
{
	mobitex_mrm_t *mrm = link_queue_take(mobitex, mo);

	mo->tx = LINK_IDLE;
	if (mrm) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MPAK to MAN=%06X failed: %s.\n", mo->man, why);
		link_mode_forget(mobitex, mo);
		mrm->seq = 0;
		mrm->tries = 0;
		link_mpak_undeliverable(mobitex, mo, mrm, MPAK_TS_NO_TRANSFER);
	}
	mo->failures++;
	mo->akt_ok = 0;
	if (mo->failures >= mobitex->link.inactivation)
		link_set_inactive(mobitex, mo, "INACTIVATION THRESHOLD", 1);
}

/* ---- The uplink timeline ---- */

/* A frame the base sends now, frame_s long, makes a mobile answer answer_s long at once; on the
 * base's uplink the answer appears shifted by the round trip (radio, SDR and processing latency
 * both ways, and the mobile's turnaround), measured from the answers (link_measure()), with a slack
 * around it. Expected transmissions are kept as intervals: a frame that makes a mobile answer may
 * go only when its answer meets none of them, and is repeated only after its answer's window. */

static double link_shift(const mobitex_t *mobitex, const mobitex_mobile_t *mo)
{
	return (mo && mo->est_n >= LINK_EST_MIN) ? mo->shift : mobitex->link_shift;
}

static double link_slack(const mobitex_t *mobitex, const mobitex_mobile_t *mo)
{
	double slack = MOBITEX_LINK_SLACK_PER_DEV * ((mo && mo->est_n >= LINK_EST_MIN) ? mo->dev : mobitex->link_dev);

	if (slack < LINK_SLACK_MIN)
		return LINK_SLACK_MIN;
	return slack > LINK_SLACK_MAX ? LINK_SLACK_MAX : slack;
}

/* How long after the end of a frame its answer is overdue: at least the end of the window the
 * answer is expected in, so that no repeat goes before it. */
static double link_answer_timeout(const mobitex_t *mobitex, const mobitex_mobile_t *mo, double answer_s)
{
	double timeout = link_shift(mobitex, mo) + answer_s + LINK_SLACK_SIDES * link_slack(mobitex, mo);

	return timeout > mobitex->link.ack_timeout ? timeout : mobitex->link.ack_timeout;
}

/* The window in which the answer of mo (NULL: any mobile, as in the free cycle: the base's
 * estimate) to a frame of frame_s seconds sent now appears on the uplink */
static void link_answer_window(const mobitex_t *mobitex, const mobitex_mobile_t *mo, double frame_s,
			       double answer_s, double *from, double *to)
{
	double start = mobitex->link_now + frame_s + link_shift(mobitex, mo);

	*from = start - link_slack(mobitex, mo);
	*to = start + answer_s + link_slack(mobitex, mo);
}

int link_uplink_free(const mobitex_t *mobitex, const mobitex_mobile_t *mo, double frame_s, double answer_s)
{
	double from, to;
	int i;

	link_answer_window(mobitex, mo, frame_s, answer_s, &from, &to);
	for (i = 0; i < LINK_UL_SLOTS; i++) {
		if (mobitex->link_ul[i].to <= mobitex->link_now)
			continue;	/* over, or free */
		if (from < mobitex->link_ul[i].to && mobitex->link_ul[i].from < to)
			return 0;
	}
	return 1;
}

/* A frame of frame_s seconds is sent now and makes a mobile send answer_s seconds: keep that window
 * of the uplink. mo: the mobile that answers (NULL: any, the free cycle); it is sending then and
 * gets no downlink frame that would reach it meanwhile (half duplex). */
static void link_reserve_for(mobitex_t *mobitex, mobitex_mobile_t *mo, double frame_s, double answer_s)
{
	double from, to;
	int i, k = 0;

	link_answer_window(mobitex, mo, frame_s, answer_s, &from, &to);
	for (i = 0; i < LINK_UL_SLOTS; i++) {
		if (mobitex->link_ul[i].to <= mobitex->link_now) {
			k = i;
			break;
		}
		if (mobitex->link_ul[i].to < mobitex->link_ul[k].to)
			k = i;	/* all taken: the one that ends first is used again */
	}
	mobitex->link_ul[k].from = from;
	mobitex->link_ul[k].to = to;
	if (mo) {
		mo->tx_from = from;
		mo->tx_to = to;
		mo->expect_from = mobitex->link_now + frame_s;
		mo->expect_len = answer_s;
	}
}

/* An FRI starts now: one more free cycle of the turn of every mobile ACKed LINK_PACKET_START_S
 * before */
static void link_turn_fri(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo;

	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->turn_from && mobitex->link_now >= mo->turn_from)
			mo->turn_fris++;
	}
}

void link_reserve(mobitex_t *mobitex, double frame_s, double answer_s)
{
	double from;

	link_reserve_for(mobitex, NULL, frame_s, answer_s);
	link_answer_window(mobitex, NULL, frame_s, answer_s, &from, &mobitex->link_free_cycle_end);
	link_turn_fri(mobitex);
	mobitex->link_free_slots_end = mobitex->link_now + frame_s + answer_s;
}

/* Whether the base has received the whole free cycle of the last FRI. The answers to the requests
 * sent in it must go out before the next FRI (MIS, channel access algorithms), so the next FRI waits
 * until then. */
int link_free_cycle_heard(const mobitex_t *mobitex)
{
	return mobitex->link_now >= mobitex->link_free_cycle_end;
}

/* May a frame of frame_s seconds go to the mobile now? Not if it would be on air while the mobile
 * sends (half duplex). Its sending, seen on the base's uplink from tx_from to tx_to, is at the
 * mobile about half the round trip earlier, and the base's frame reaches it half the round trip
 * later: so the frame must not overlap that interval moved back by the shift. */
static int link_mobile_listens(const mobitex_t *mobitex, const mobitex_mobile_t *mo, double frame_s)
{
	double from = mo->tx_from - link_shift(mobitex, mo), to = mo->tx_to - link_shift(mobitex, mo);

	if (mo->tx_to <= mobitex->link_now)
		return 1;
	return !(mobitex->link_now < to && from < mobitex->link_now + frame_s);
}

/* Does the mobile have its turn on the uplink? After the ACK of its MRM it may start its next packet
 * and send it in the next free cycle it can hear (MIS 9.2.9: traffic initiated before the free
 * cycle goes in a random slot of it). The base may send to a mobile at any time except while it
 * knows the mobile sends (MIS 9.2.10): it sends it nothing until the free cycle of the
 * --turn-cycles-th FRI that started LINK_PACKET_START_S after that ACK has been received. Without
 * FRIs there is no turn. */
static int link_turn_open(const mobitex_t *mobitex, const mobitex_mobile_t *mo)
{
	if (!mo->turn_from || !mobitex->tx_svp_auto)
		return 0;
	return mo->turn_fris < mobitex->link.turn_cycles || !link_free_cycle_heard(mobitex);
}

/* One sample into an estimate of the shift and its mean deviation: the gain is 1/(n+1) for the
 * first samples, so the first answers count fully and a wrong start value is soon gone, then
 * 1/LINK_GAIN_SAMPLES. The error a sample may claim is bounded so that each step at that gain is at
 * most LINK_STEP_MAX; the shift and the deviation stay within their limits. */
static void link_estimate(double *shift, double *dev, int *count, double sample)
{
	double gain = 1.0 / (*count < LINK_GAIN_SAMPLES - 1 ? *count + 1 : LINK_GAIN_SAMPLES);
	double error = sample - *shift;

	if (error > LINK_STEP_MAX * LINK_GAIN_SAMPLES)
		error = LINK_STEP_MAX * LINK_GAIN_SAMPLES;
	if (error < -LINK_STEP_MAX * LINK_GAIN_SAMPLES)
		error = -LINK_STEP_MAX * LINK_GAIN_SAMPLES;
	*shift += error * gain;
	if (*shift < 0.0)
		*shift = 0.0;
	if (*shift > LINK_SHIFT_MAX)
		*shift = LINK_SHIFT_MAX;
	if (*count > 0)
		*dev += ((error < 0 ? -error : error) - *dev) * gain;
	if (*dev > LINK_SLACK_MAX / MOBITEX_LINK_SLACK_PER_DEV)
		*dev = LINK_SLACK_MAX / MOBITEX_LINK_SLACK_PER_DEV;
	(*count)++;
}

/* The answer expected from the mobile came, its frame complete now: one more sample of the shift,
 * from the end of the base's frame to the start of the answer. A new estimate of a mobile starts
 * at the base's. Returns 1 when the frame was that answer, 0 when none was expected or it came too
 * early or too late to be it. */
static int link_measure(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	double delay;

	if (!mo->expect_from)
		return 0;
	delay = mobitex->link_now - mo->expect_len - mo->expect_from;
	mo->expect_from = 0;
	if (delay < 0.0 || delay > LINK_ANSWER_LATEST_S)
		return 0;
	link_estimate(&mobitex->link_shift, &mobitex->link_dev, &mobitex->link_est_n, delay);
	if (!mo->est_n) {
		mo->shift = mobitex->link_shift;
		mo->dev = mobitex->link_dev;
	}
	link_estimate(&mo->shift, &mo->dev, &mo->est_n, delay);
	LOGP_CHAN(DDSP, LOGL_INFO, "Uplink answer of MAN=%06X after %.0f ms: shift %.0f ms, slack %.0f ms "
		  "(base: %.0f / %.0f ms).\n", mo->man, delay * MOBITEX_MS_PER_S,
		  link_shift(mobitex, mo) * MOBITEX_MS_PER_S, link_slack(mobitex, mo) * MOBITEX_MS_PER_S,
		  mobitex->link_shift * MOBITEX_MS_PER_S, link_slack(mobitex, NULL) * MOBITEX_MS_PER_S);
	return 1;
}

/* The mobile's expected answer has come complete: it is no longer sending, so the uplink window
 * kept for that answer ends now, and the downlink and the next FRI need not wait for the rest of
 * it (MIS System Description 4:36: downlink traffic is sent at any time except when the base knows
 * that the mobile is sending). */
static void link_release(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	int i;

	if (mo->tx_to <= mobitex->link_now)
		return;
	for (i = 0; i < LINK_UL_SLOTS; i++) {
		if (mobitex->link_ul[i].from == mo->tx_from && mobitex->link_ul[i].to == mo->tx_to)
			mobitex->link_ul[i].to = mobitex->link_now;
	}
	mo->tx_to = mobitex->link_now;
}

/* The start values of the shift and the slack, once the SDR is open: --ul-delay and --ul-slack
 * when given; otherwise, when the SDR knows its latency, that latency both ways plus the mobile's
 * turnaround and a margin, and LINK_UL_SLACK_KNOWN_S; otherwise the defaults. */
void link_start_values(mobitex_t *mobitex)
{
	mobitex_link_params_t *link = &mobitex->link;
	double tx_s, rx_s;
	int known;

	mobitex->link_start_set = 1;
	known = (!link->ul_delay_given || !link->ul_slack_given)
	     && sender_path_latency(&mobitex->sender, &tx_s, &rx_s) == 0;
	if (known && !link->ul_delay_given) {
		link->ul_delay = tx_s + rx_s + LINK_TURNAROUND_S + LINK_LATENCY_MARGIN_S;
		if (link->ul_delay > LINK_SHIFT_MAX)
			link->ul_delay = LINK_SHIFT_MAX;
	}
	if (known && !link->ul_slack_given)
		link->ul_slack = LINK_UL_SLACK_KNOWN_S;
	mobitex->link_shift = link->ul_delay;
	mobitex->link_dev = link->ul_slack / MOBITEX_LINK_SLACK_PER_DEV;

	if (link->ul_delay_given)
		LOGP_CHAN(DDSP, LOGL_INFO, "Uplink answer expected after %.0f ms (--ul-delay), slack %.0f ms.\n",
			  link->ul_delay * MOBITEX_MS_PER_S, link->ul_slack * MOBITEX_MS_PER_S);
	else if (known)
		LOGP_CHAN(DDSP, LOGL_INFO, "Uplink answer expected after %.0f ms (SDR latency %.1f + %.1f ms, turnaround "
			  "%.0f ms, margin %.0f ms), slack %.0f ms.\n", link->ul_delay * MOBITEX_MS_PER_S,
			  tx_s * MOBITEX_MS_PER_S, rx_s * MOBITEX_MS_PER_S, LINK_TURNAROUND_S * MOBITEX_MS_PER_S,
			  LINK_LATENCY_MARGIN_S * MOBITEX_MS_PER_S, link->ul_slack * MOBITEX_MS_PER_S);
	else
		LOGP_CHAN(DDSP, LOGL_INFO, "Uplink answer expected after %.0f ms (the SDR path's latency is not known "
			  "here), slack %.0f ms.\n", link->ul_delay * MOBITEX_MS_PER_S, link->ul_slack * MOBITEX_MS_PER_S);
}

/* ---- Uplink access requests ---- */

void link_rx_access_request(mobitex_t *mobitex, uint32_t man, int blocks, uint8_t grant)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 1);

	if (!mo)
		return;
	if (blocks < 1)
		blocks = 1;
	if (blocks > MOBITEX_MAX_BLOCKS)
		blocks = MOBITEX_MAX_BLOCKS;
	/* it asks again: the ATD did not reach it, or its MRM got lost */
	if (mobitex->link_grant_man == man)
		mobitex->link_grant_man = 0;
	if (!mo->abd_blocks)
		mo->abd_order = mobitex->link_order++;
	mo->abd_blocks = blocks;
	mo->abd_grant = grant;
}

/* When an MRM of this many blocks from the mobile is longer than its access request, pending or
 * granted, asked for: the blocks requested, else 0. An MRM of up to MAX_ACCESS blocks needs no
 * access request and is never too long. */
int link_mrm_too_long(mobitex_t *mobitex, uint32_t man, int blocks)
{
	const mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 0);

	if (!mo || !mo->abd_blocks || blocks <= mobitex->tx_max_access || blocks <= mo->abd_blocks)
		return 0;
	return mo->abd_blocks;
}

/* An MRM from a mobile arrived (good or not): a grant to it is used. */
void link_rx_mrm(mobitex_t *mobitex, uint32_t man, int good)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 0);

	if (mo && link_measure(mobitex, mo))
		link_release(mobitex, mo);
	if (good && mo)
		link_ul_hold_clear(mo);
	if (mobitex->link_grant_man != man)
		return;
	mobitex->link_grant_man = 0;
	if (mo)
		mo->abd_blocks = 0;
}

/* Is an access request waiting for its grant, or a grant for its MRM? */
int link_grant_pending(const mobitex_t *mobitex)
{
	const mobitex_mobile_t *mo;

	if (mobitex->link_grant_man)
		return 1;
	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->abd_blocks && !mo->inactive)
			return 1;
	}
	return 0;
}

/* The granted MRM did not come within the answer time: the mobile to send the ATD again to (a
 * second ATD makes the mobile send its MRM again, MASC 7.2.7), or NULL when the grant is given up
 * after its repetitions. */
static mobitex_mobile_t *link_grant_repeat(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, mobitex->link_grant_man, 0);

	if (mo && mobitex->link_grant_tries <= mobitex->link.max_atd_rep)
		return mo;
	LOGP_CHAN(DDSP, LOGL_NOTICE, "Grant to MAN=%06X unused after %d ATDs; it asks again.\n",
		  mobitex->link_grant_man, mobitex->link_grant_tries);
	if (mo)
		mo->abd_blocks = 0;
	mobitex->link_grant_man = 0;
	return NULL;
}

/* The mobile with the oldest access request, or NULL */
static mobitex_mobile_t *link_grant_oldest(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo, *oldest = NULL;

	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->abd_blocks && !mo->inactive
		 && (!oldest || (int32_t)(mo->abd_order - oldest->abd_order) < 0))
			oldest = mo;
	}
	return oldest;
}

/* The grant (ATD, or ATL to an alarm request) to the mobile, when the uplink is free for its MRM */
static int link_tx_atd(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	double frame_s = mobitex_frame_seconds(mobitex, 1);
	double mrm_s = mobitex_frame_seconds(mobitex, mo->abd_blocks);

	if (!link_fits(mobitex, frame_s) || !link_uplink_free(mobitex, mo, frame_s, mrm_s))
		return 0;
	mobitex->link_grant_man = mo->man;
	mobitex->link_grant_tries++;
	LOGP_CHAN(DDSP, LOGL_INFO, "Base: sending %s to MAN=%06X (%d blocks, grant %d).\n",
		  mo->abd_grant == MOBITEX_FT_ATL ? "ATL" : "ATD", mo->man, mo->abd_blocks, mobitex->link_grant_tries);
	mobitex_tx_response_now(mobitex, mo->abd_grant ? mo->abd_grant : MOBITEX_FT_ATD, mo->man, 0);
	link_reserve_for(mobitex, mo, frame_s, mrm_s);
	mobitex->link_grant_timer = mobitex->link_now + frame_s + link_answer_timeout(mobitex, mo, mrm_s);
	return 1;
}

/* Whether a grant is due but the uplink is not yet free for its MRM (after link_tx_grant() sent
 * none): the first grant to a request, or the repeat of one whose MRM did not come. The downlink
 * then waits, so that the answers its frames ask for do not hold back the granted MRM. */
static int link_grant_waiting(const mobitex_t *mobitex)
{
	if (mobitex->link_grant_man)
		return mobitex->link_now >= mobitex->link_grant_timer;
	return link_grant_pending(mobitex);
}

/* Grant the uplink to the oldest access request, when it is free. */
static int link_tx_grant(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo = NULL;

	if (mobitex->link_grant_man) {
		if (mobitex->link_now < mobitex->link_grant_timer)
			return 0;
		mo = link_grant_repeat(mobitex);
	}
	if (!mo) {
		mo = link_grant_oldest(mobitex);
		if (!mo)
			return 0;
		mobitex->link_grant_tries = 0;
	}
	return link_tx_atd(mobitex, mo);
}

/* ---- Answers to the base's MRMs and AKTs ---- */

static const char *link_answer_name(uint8_t frame_type)
{
	if (frame_type == MOBITEX_FT_ACK)
		return "ACK";
	return frame_type == MOBITEX_FT_NACK ? "NACK" : "REB";
}

/* Is the MPAK one delivered to its addressee whose positive acknowledgement goes to a mobile or a
 * personal subscription? Its sender is neither the network, the gateway nor a group, and its
 * traffic state is OK or FROM_MAIL: one in another state is a return to the sender. */
static int link_posack_to_mobile(const mobitex_t *mobitex, const mobitex_mrm_t *mrm)
{
	uint32_t sender = link_mpak_sender(mrm);
	uint8_t traffic_state = link_traffic_state(mrm->data);

	return sender != mobitex->tx_base_man && !mobitex_gw_is_sender(sender) && !link_is_group(sender)
	    && (traffic_state == MPAK_TS_OK || traffic_state == MPAK_TS_FROM_MAIL);
}

/* The positive acknowledgement of an MPAK the mobile acknowledged: the return to its sender, and a
 * copy queued to a mobile or personal subscription sender */
static void link_posack_send(mobitex_t *mobitex, const mobitex_mobile_t *mo, const mobitex_mrm_t *mrm)
{
	link_mpak_return(mobitex, mrm, link_traffic_state(mrm->data), 1);
	if (!mo->group && link_posack_to_mobile(mobitex, mrm))
		link_mpak_enqueue(mobitex, link_mpak_sender(mrm), mrm->data, mrm->len, MOBITEX_MRM_POSACK);
}

/* An ACK to the MRM: the MPAK is delivered. With POSACK_F it goes back to its sender as delivered
 * (MASC Guide 4.4.1, MIS 7:6): to the gateway, or as an identical copy, POSACK_F and the traffic
 * state kept, queued to a mobile sender or to the terminal a personal subscription sender is
 * logged in at. The copy, once acknowledged, makes no other one, and neither does a return with
 * POSACK_F still raised (IN_MAIL, NO_TRANSFER, CONGEST, MIS L13742-13747). Group MRMs are not acknowledged
 * and get no positive acknowledgement. */
static void link_rx_ack(mobitex_t *mobitex, mobitex_mobile_t *mo, uint8_t seq)
{
	mobitex_mrm_t *mrm = link_queue_take(mobitex, mo);

	LOGP_CHAN(DDSP, LOGL_INFO, "MRM seq=%d to MAN=%06X acknowledged%s.\n", seq, mo->man,
		  mo->dl_reb ? " (repaired by RES)" : "");
	mo->dl_reb = 0;
	mo->failures = 0;
	if ((mrm->data[MPAK_FLAGS] & MPAK_FLAG_POSACK)
	 && (mrm->kind == MOBITEX_MRM_MPAK || mrm->kind == MOBITEX_MRM_SWITCHED))
		link_posack_send(mobitex, mo, mrm);
	free(mrm);
}

/* A NACK: the whole MRM again, unless it went MAX_REP times */
static void link_rx_nack(mobitex_t *mobitex, mobitex_mobile_t *mo, uint8_t seq)
{
	mo->dl_reb = 0;
	if (mo->queue->tries > mobitex->link.base_max_rep) {
		link_mpak_failed(mobitex, mo, "still asked for again after MAX_REP repetitions");
		return;
	}
	LOGP_CHAN(DDSP, LOGL_INFO, "MRM seq=%d to MAN=%06X: NACK, sending it again.\n", seq, mo->man);
}

/* A REB: a RES with the blocks it asks for follows. Repairs go on until the MRM is right (MIS:
 * selective retransmissions), each round started by a whole MRM, which counts against MAX_REP: a
 * REB to the last one ends it. */
static void link_rx_reb(mobitex_t *mobitex, mobitex_mobile_t *mo, uint8_t seq, uint32_t reb_bitmap)
{
	if (mo->queue->tries > mobitex->link.base_max_rep) {
		mo->dl_reb = 0;
		link_mpak_failed(mobitex, mo, "still asked for again after MAX_REP transmissions");
		return;
	}
	/* the first block arrived, or there would be no REB */
	reb_bitmap &= ~MOBITEX_REB_BLOCK0;
	if (!mo->dl_reb)
		mo->res_tries = 0;
	mo->dl_reb = reb_bitmap;
	LOGP_CHAN(DDSP, LOGL_INFO, "MRM seq=%d to MAN=%06X: REB for blocks %08X, a RES follows.\n",
		  seq, mo->man, reb_bitmap);
}

/* It received the MRM or AKT: its timer started at its end (any MRM to it, before the sequence
 * number and the blocks are checked); short after an AKT or an MRM sent more than once */
static void link_answer_awake(const mobitex_t *mobitex, mobitex_mobile_t *mo, uint8_t seq)
{
	if (mo->tx == LINK_AKT_SENT || (mo->tx == LINK_MRM_SENT && mo->queue && mo->queue->seq == seq))
		link_awake_timer(mobitex, mo, mo->dl_end,
				 mo->tx == LINK_AKT_SENT || (mo->queue && mo->queue->tries > 1));
}

/* An ACK to the AKT: the mobile is reachable. */
static void link_akt_answered(const mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	LOGP_CHAN(DDSP, LOGL_INFO, "AKT to MAN=%06X answered.\n", mo->man);
	mo->tx = LINK_IDLE;
	mo->akt_ok = 1;
	mo->akt_tries = 0;
}

/* The mobile's answer to an MRM or AKT of the base (its link control MAN is the mobile's MAN). */
void link_rx_answer(mobitex_t *mobitex, uint8_t frame_type, uint32_t man, uint8_t seq, uint32_t reb_bitmap)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 0);

	if (mo) {
		if (link_measure(mobitex, mo))
			link_release(mobitex, mo);
		link_answer_awake(mobitex, mo, seq);
	}
	if (mo && mo->tx == LINK_AKT_SENT && frame_type == MOBITEX_FT_ACK) {
		link_akt_answered(mobitex, mo);
		return;
	}
	if (!mo || mo->tx != LINK_MRM_SENT || !mo->queue || mo->queue->seq != seq) {
		LOGP_CHAN(DDSP, LOGL_INFO, "%s(seq=%d) from MAN=%06X matches no MRM of ours.\n",
			  link_answer_name(frame_type), seq, man);
		return;
	}
	mo->tx = LINK_IDLE;
	switch (frame_type) {
	case MOBITEX_FT_ACK:
		link_rx_ack(mobitex, mo, seq);
		break;
	case MOBITEX_FT_NACK:
		link_rx_nack(mobitex, mo, seq);
		break;
	case MOBITEX_FT_REB:
		link_rx_reb(mobitex, mo, seq, reb_bitmap);
		break;
	default:
		/* any other frame type only ends the wait for the answer */
		break;
	}
}

/* ---- Answer timers ---- */

/* MPAKs kept in a mobile's mailbox longer than the mailbox time go back to their senders. */
static void link_mailbox_expire(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	mobitex_mrm_t **link, *mrm;

	for (link = &mo->mailbox; (mrm = *link); ) {
		if (mobitex->link_now - mrm->stored < mobitex->link.mailbox_time) {
			link = &mrm->next;
			continue;
		}
		*link = mrm->next;
		mo->mailboxed--;
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Mailbox time over for an MPAK to MAN=%06X.\n", mo->man);
		link_mpak_return(mobitex, mrm, MPAK_TS_NO_TRANSFER, 0);
		free(mrm);
	}
}

/* The AKT went unanswered: again, or after MAX_REP the queue head fails. */
static void link_akt_overdue(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	mo->tx = LINK_IDLE;
	if (mo->akt_tries <= mobitex->link.base_max_rep)
		return;
	LOGP_CHAN(DDSP, LOGL_NOTICE, "AKT to MAN=%06X unanswered after %d tries.\n", mo->man, mo->akt_tries);
	mo->akt_tries = 0;
	link_mpak_failed(mobitex, mo, "AKT unanswered");
}

/* The RES went unanswered: again, or after MAXIMUM ATD/REB REPETITIONS the whole MRM. */
static void link_res_overdue(const mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	if (++mo->res_tries <= mobitex->link.max_atd_rep)
		return;
	LOGP_CHAN(DDSP, LOGL_INFO, "RES to MAN=%06X unanswered, sending the whole MRM.\n", mo->man);
	mo->dl_reb = 0;
}

/* The MRM or RES went unanswered. A RES goes again, then the whole MRM; an MRM goes again, or
 * after MAX_REP it fails. */
static void link_mrm_overdue(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	mo->tx = LINK_IDLE;
	if (mo->dl_reb) {
		link_res_overdue(mobitex, mo);
		return;
	}
	if (mo->queue && mo->queue->tries > mobitex->link.base_max_rep)
		link_mpak_failed(mobitex, mo, "no answer after MAX_REP transmissions");
	else if (mo->queue)
		LOGP_CHAN(DDSP, LOGL_INFO, "MRM seq=%d to MAN=%06X: no answer, sending it again.\n",
			  mo->queue->seq, mo->man);
}

/* The clock goes on by elapsed seconds: the mailbox times and the answer timers. */
void link_timers(mobitex_t *mobitex, double elapsed)
{
	mobitex_mobile_t *mo;

	mobitex->link_now += elapsed;
	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		link_mailbox_expire(mobitex, mo);
		if (mo->turn_from && !link_turn_open(mobitex, mo)) {
			mo->turn_from = 0;
			mo->turn_fris = 0;
		}
		if (mo->tx == LINK_IDLE)
			continue;
		mo->timer -= elapsed;
		if (mo->timer > 0)
			continue;
		if (mo->tx == LINK_AKT_SENT)
			link_akt_overdue(mobitex, mo);
		else
			link_mrm_overdue(mobitex, mo);
	}
}

/* ---- Downlink frames ---- */

/* Is a selective repeat open at any mobile (it would end at a group message)? */
static int link_repair_open(const mobitex_t *mobitex)
{
	const mobitex_mobile_t *mo;

	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->dl_reb)
			return 1;
	}
	return 0;
}

/* May the queue head of the mobile go now, as far as the mobile is concerned? Not while it sends
 * (half duplex: its granted MRM, or its RES or MRM after a REB or NACK of the base, or its answer);
 * not a group message while a repair is open at a member; only a frame that ends before the
 * sweep's burst and reaches a battery saving mobile (or the group) while it listens. One that does
 * not listen is listed in the next SVP6. */
static int link_downlink_ready(const mobitex_t *mobitex, const mobitex_mobile_t *mo)
{
	double frame_s;

	if (mo->inactive || !mo->queue || mo->tx != LINK_IDLE)
		return 0;
	if (mobitex->link_grant_man == mo->man || link_turn_open(mobitex, mo))
		return 0;
	if (mo->group && link_repair_open(mobitex))
		return 0;
	frame_s = mobitex_frame_seconds(mobitex, link_mrm_blocks(mo->queue));
	return link_fits(mobitex, frame_s) && link_listens(mobitex, mo, frame_s);
}

/* Whether mo has a lower MAN than best, or there is no best yet (for the turns by MAN) */
static int link_man_lower(const mobitex_mobile_t *mo, const mobitex_mobile_t *best)
{
	return !best || mo->man < best->man;
}

/* The next mobile in turn whose queue head may go: the lowest MAN above the one served last, else
 * the lowest. Frames to several mobiles may follow each other: link_uplink_free() lets one go only
 * when its answer comes after the answers due before. */
static mobitex_mobile_t *link_downlink_next(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo, *next = NULL, *first = NULL;

	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (!link_downlink_ready(mobitex, mo))
			continue;
		if (link_man_lower(mo, first))
			first = mo;
		if (mo->man > mobitex->link_rr_man && link_man_lower(mo, next))
			next = mo;
	}
	return next ? next : first;
}

/* AKT substitution: a mobile that failed before is tested before it gets more. */
static int link_akt_due(const mobitex_t *mobitex, const mobitex_mobile_t *mo)
{
	return !mo->group && mobitex->link.akt_threshold && mo->failures >= mobitex->link.akt_threshold
	       && !mo->akt_ok;
}

static int link_tx_akt(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	double frame_s = mobitex_frame_seconds(mobitex, 1);
	double answer_s = mobitex_frame_seconds(mobitex, LINK_ANSWER_BLOCKS);

	if (!link_uplink_free(mobitex, mo, frame_s, answer_s) || !link_mobile_listens(mobitex, mo, frame_s))
		return 0;
	mobitex->link_rr_man = mo->man;
	mo->akt_tries++;
	LOGP_CHAN(DDSP, LOGL_INFO, "Base: sending AKT to MAN=%06X (%d failures).\n", mo->man, mo->failures);
	mobitex_tx_response_now(mobitex, MOBITEX_FT_AKT, mo->man, 0);
	mo->tx = LINK_AKT_SENT;
	mo->dl_end = mobitex->link_now + frame_s;
	mo->timer = frame_s + link_answer_timeout(mobitex, mo, answer_s);
	link_reserve_for(mobitex, mo, frame_s, answer_s);
	return 1;
}

/* The link control of a frame the link layer builds itself (REB, NACK, RES) */
static void link_put_link_control(uint8_t *block, uint32_t man, uint8_t frame_type, uint8_t seq, int blocks)
{
	osmo_store32be_ext(man, block + MOBITEX_LC_MAN, MOBITEX_MAN_BYTES);
	block[MOBITEX_LC_TYPE] = frame_type;
	block[MOBITEX_LC_SEQ] = seq & MOBITEX_LC_NIBBLE_MASK;
	block[MOBITEX_LC_BLOCKS] = (uint8_t)blocks;
}

/* The blocks of the MRM stream (blocks long) that the REB bitmap asks for, after the first block of
 * res in ascending order. Returns their number. */
static int link_res_collect(uint8_t *res, const uint8_t *stream, int blocks, uint32_t reb_bitmap)
{
	int i, n = 0;

	for (i = 1; i < blocks; i++) {
		if (reb_bitmap & (MOBITEX_REB_BLOCK0 >> i)) {
			n++;
			memcpy(res + (size_t)MOBITEX_DATA_BYTES * n, stream + (size_t)MOBITEX_DATA_BYTES * i,
			       MOBITEX_DATA_BYTES);
		}
	}
	return n;
}

enum link_res_result {
	LINK_RES_NONE = 0,	/* the REB asks for no block of the MRM */
	LINK_RES_WAIT,		/* the uplink or the mobile is busy */
	LINK_RES_SENT,
};

/* The RES to the mobile's REB for the queue head: the first block and the blocks asked for */
static enum link_res_result link_tx_res(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	uint8_t stream[MOBITEX_FRAME_DATA_BYTES];
	uint8_t res[MOBITEX_FRAME_DATA_BYTES];
	const mobitex_mrm_t *mrm = mo->queue;
	double frame_s, answer_s = mobitex_frame_seconds(mobitex, LINK_ANSWER_BLOCKS);
	int blocks, repeated;

	blocks = mobitex_mrm_stream(stream, mo->man, mrm->seq, mrm->data, mrm->len, NULL, 1);
	memset(res, 0, sizeof(res));
	repeated = link_res_collect(res, stream, blocks, mo->dl_reb);
	if (!repeated)
		return LINK_RES_NONE;
	frame_s = mobitex_frame_seconds(mobitex, 1 + repeated);
	if (!link_uplink_free(mobitex, mo, frame_s, answer_s) || !link_mobile_listens(mobitex, mo, frame_s))
		return LINK_RES_WAIT;
	mobitex->link_rr_man = mo->man;
	link_put_link_control(res, mo->man, MOBITEX_FT_RES, mrm->seq, 1 + repeated);
	LOGP_CHAN(DDSP, LOGL_INFO, "TX RES: MAN=%06X seq=%d, %d of %d blocks again.\n",
		  mo->man, mrm->seq, repeated, blocks);
	mobitex_tx_blocks(mobitex, res, 1 + repeated);
	mo->tx = LINK_MRM_SENT;
	mo->dl_end = mobitex->link_now + frame_s;
	mo->timer = frame_s + link_answer_timeout(mobitex, mo, answer_s);
	link_reserve_for(mobitex, mo, frame_s, answer_s);
	return LINK_RES_SENT;
}

/* A group message is not acknowledged: it is sent group_reps times with the same sequence number,
 * and the members drop the repeats (each keeps the last number per group MAN). The MRM does not ask
 * for an answer, as a terminal that acknowledges every MRM asking for one would answer at the same
 * time as the other members. */
static int link_tx_group_mrm(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	mobitex_mrm_t *mrm = mo->queue;

	mobitex->link_rr_man = mo->man;
	if (!mrm->seq) {
		mo->dl_seq = link_next_seq(mo->dl_seq);
		mrm->seq = mo->dl_seq;
	}
	mrm->tries++;
	mobitex_tx_mrm_frame(mobitex, mo->man, mrm->seq, mrm->data, mrm->len, 0);
	if (mrm->tries >= mobitex->link.group_reps) {
		LOGP_CHAN(DDSP, LOGL_INFO, "Group MRM seq=%d to MAN=%06X sent %d times.\n", mrm->seq, mo->man,
			  mrm->tries);
		free(link_queue_take(mobitex, mo));
	}
	return 1;
}

/* The sequence number of a new MRM to the mobile. A radio keeps the number of the last MRM it
 * received for its terminal MAN, not for each MAN it ever had (MASC/MPAK: SEQ_NUM_DO). One that
 * changes its MAN (a terminal may take a new temporary MAN for each activation attempt) drops a
 * first MRM with that same number as a repeat. So a MAN never sent to goes on from the last number
 * sent, and a MAN sent to before (temporary MANs come round again) never gets the number of the MRM
 * just sent to another MAN. */
static uint8_t link_dl_seq_new(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	if (!mo->dl_seq)
		mo->dl_seq = mobitex->link_dl_seq_last;
	mo->dl_seq = link_next_seq(mo->dl_seq);
	if (mo->man != mobitex->link_dl_seq_last_man && mo->dl_seq == mobitex->link_dl_seq_last)
		mo->dl_seq = link_next_seq(mo->dl_seq);
	mobitex->link_dl_seq_last = mo->dl_seq;
	mobitex->link_dl_seq_last_man = mo->man;
	return mo->dl_seq;
}

/* The queue head to the mobile as a whole MRM, which asks for an answer. Without an answer in time
 * it goes again, up to MAX_REP BAS repetitions, with the same sequence number, as the MIS
 * repetition rule asks: a mobile that dropped a repair it was holding (on a channel change) keeps
 * that number as seen, ACKs the repeat and drops it as a duplicate, and the base counts the MPAK
 * delivered. */
static int link_tx_mrm(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	mobitex_mrm_t *mrm = mo->queue;
	double frame_s, answer_s = mobitex_frame_seconds(mobitex, LINK_ANSWER_BLOCKS);

	if (mrm->tries > mobitex->link.base_max_rep) {
		/* a repair that ended without the RES answered, after the last whole MRM */
		link_mpak_failed(mobitex, mo, "not repaired after MAX_REP transmissions");
		return 0;
	}
	frame_s = mobitex_frame_seconds(mobitex, link_mrm_blocks(mrm));
	if (!link_uplink_free(mobitex, mo, frame_s, answer_s) || !link_mobile_listens(mobitex, mo, frame_s))
		return 0;
	mobitex->link_rr_man = mo->man;
	if (!mrm->seq)
		mrm->seq = link_dl_seq_new(mobitex, mo);
	mrm->tries++;
	mobitex_tx_mrm_frame(mobitex, mo->man, mrm->seq, mrm->data, mrm->len, 1);
	mo->tx = LINK_MRM_SENT;
	mo->dl_end = mobitex->link_now + frame_s;
	mo->timer = frame_s + link_answer_timeout(mobitex, mo, answer_s);
	link_reserve_for(mobitex, mo, frame_s, answer_s);
	return 1;
}

/* Send one downlink frame for the next mobile in turn: an AKT, a RES, or the MRM. None while the
 * slots of the free cycle are open: any mobile with traffic may send in them, and one that sends
 * does not receive (MIS 9.2.9, 9.2.10). The FRI and this frame take the same way to the antenna,
 * so the slots end on air when link_now passes the end of the FRI plus the slots. */
static int link_tx_downlink(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo;

	if (mobitex->link_now < mobitex->link_free_slots_end)
		return 0;
	mo = link_downlink_next(mobitex);
	if (!mo)
		return 0;
	if (link_akt_due(mobitex, mo))
		return link_tx_akt(mobitex, mo);
	if (mo->dl_reb && mo->queue->seq) {
		enum link_res_result res = link_tx_res(mobitex, mo);

		if (res != LINK_RES_NONE)
			return res == LINK_RES_SENT;
		mo->dl_reb = 0;	/* nothing it may ask for: the whole MRM */
	}
	if (mo->group)
		return link_tx_group_mrm(mobitex, mo);
	return link_tx_mrm(mobitex, mo);
}

/* ---- Uplink repair ---- */

/* The REB bitmap (bit 31 - i for block i) of a bitmap with bit i for block i */
static uint32_t link_reb_bitmap(uint32_t blocks)
{
	uint32_t bitmap = 0;
	int i;

	for (i = 0; i < MOBITEX_MAX_BLOCKS; i++)
		if (blocks & (1U << i))
			bitmap |= MOBITEX_REB_BLOCK0 >> i;
	return bitmap;
}

static int link_count_bits(uint32_t bits)
{
	int n = 0;

	for (; bits; bits &= bits - 1)
		n++;
	return n;
}

/* The bits of the blocks after the first in a frame of that many blocks (bit i for block i) */
static uint32_t link_blocks_after_first(int blocks)
{
	return (blocks >= MOBITEX_MAX_BLOCKS) ? ~(uint32_t)1 : ((1U << blocks) - 2);
}

/* An MRM from a mobile with bad blocks (bit n for block n; block 0, with the link control, is
 * good): it is held, and the bad blocks are asked for with a REB. A short one is asked for again
 * whole, with a NACK. */
void link_rx_mrm_bad(mobitex_t *mobitex, uint32_t man, uint8_t seq, int blocks, int bytes_last,
		     const int data[][MOBITEX_BLOCK_BYTES], uint32_t bad)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 1);
	int i, k;

	if (!mo)
		return;
	if (blocks > MOBITEX_MAX_BLOCKS)
		blocks = MOBITEX_MAX_BLOCKS;
	for (i = 0; i < blocks; i++)
		for (k = 0; k < MOBITEX_DATA_BYTES; k++)
			mo->ul_hold[i * MOBITEX_DATA_BYTES + k] = (uint8_t)data[i][k];
	mo->ul_hold_blocks = blocks;
	mo->ul_hold_bytes_last = bytes_last;
	mo->ul_hold_seq = seq;
	mo->ul_hold_bad = bad & link_blocks_after_first(blocks);
	mo->ul_hold_tries = 0;
	mo->ul_due = (blocks <= LINK_NACK_MAX_BLOCKS) ? MOBITEX_FT_NACK : MOBITEX_FT_REB;
}

/* The RES did not repair the held MRM (bad blocks or the wrong number of them): a REB again, or
 * after MAXIMUM ATD/REB REPETITIONS a NACK for the whole MRM. */
static void link_res_failed(mobitex_t *mobitex, mobitex_mobile_t *mo, uint32_t bad)
{
	const char *why = bad ? "bad blocks" : "wrong block count";

	if (++mo->ul_hold_tries <= mobitex->link.max_atd_rep) {
		LOGP_CHAN(DDSP, LOGL_INFO, "RES from MAN=%06X: %s, REB again.\n", mo->man, why);
		mo->ul_due = MOBITEX_FT_REB;
	} else {
		LOGP_CHAN(DDSP, LOGL_INFO, "RES from MAN=%06X: %s, NACK: the whole MRM again.\n", mo->man, why);
		mo->ul_due = MOBITEX_FT_NACK;
	}
}

/* The held MRM into out, its bad blocks replaced by the blocks of the RES after its first, in
 * bitmap order. Returns the number of blocks replaced. */
static int link_res_merge(const mobitex_mobile_t *mo, const int data[][MOBITEX_BLOCK_BYTES],
			  int out[][MOBITEX_BLOCK_BYTES])
{
	int i, k, n = 0;

	for (i = 0; i < mo->ul_hold_blocks; i++)
		for (k = 0; k < MOBITEX_DATA_BYTES; k++)
			out[i][k] = mo->ul_hold[i * MOBITEX_DATA_BYTES + k];
	for (i = 1; i < mo->ul_hold_blocks; i++) {
		if (!(mo->ul_hold_bad & (1U << i)))
			continue;
		n++;
		for (k = 0; k < MOBITEX_DATA_BYTES; k++)
			out[i][k] = data[n][k];
	}
	return n;
}

/* A RES from a mobile. With a held MRM and all the RES's blocks good, they go into the held MRM;
 * the repaired MRM is returned in out (1). Otherwise 0, and a REB again or a NACK is due. */
int link_rx_res(mobitex_t *mobitex, uint32_t man, int blocks, const int data[][MOBITEX_BLOCK_BYTES], uint32_t bad,
		uint8_t *seq, int *mrm_blocks, int *bytes_last, int out[][MOBITEX_BLOCK_BYTES])
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 0);
	int repaired;

	if (!mo || !mo->ul_hold_blocks) {
		LOGP_CHAN(DDSP, LOGL_INFO, "RES from MAN=%06X: no MRM of it is held.\n", man);
		return 0;
	}
	if (bad || blocks != 1 + link_count_bits(mo->ul_hold_bad)) {
		link_res_failed(mobitex, mo, bad);
		return 0;
	}
	repaired = link_res_merge(mo, data, out);
	*seq = mo->ul_hold_seq;
	*mrm_blocks = mo->ul_hold_blocks;
	*bytes_last = mo->ul_hold_bytes_last;
	LOGP_CHAN(DDSP, LOGL_INFO, "RES from MAN=%06X: MRM seq=%d repaired (%d blocks).\n",
		  man, mo->ul_hold_seq, repaired);
	mo->ul_hold_blocks = 0;
	mo->ul_due = 0;
	return 1;
}

/* The block of the REB (with the bitmap of the bad blocks) or the NACK the mobile is due */
static void link_ul_answer_block(const mobitex_t *mobitex, const mobitex_mobile_t *mo,
				 uint8_t block[MOBITEX_DATA_BYTES])
{
	memset(block, 0, MOBITEX_DATA_BYTES);
	link_put_link_control(block, mo->man, (uint8_t)mo->ul_due, mo->ul_hold_seq, 1);
	if (mo->ul_due == MOBITEX_FT_REB) {
		uint32_t bitmap = link_reb_bitmap(mo->ul_hold_bad);

		osmo_store32be(bitmap, block + MOBITEX_REB_BITMAP);
		LOGP_CHAN(DDSP, LOGL_INFO, "Base: sending REB(seq=%d, blocks %08X) to MAN=%06X.\n",
			  mo->ul_hold_seq, bitmap, mo->man);
	} else {
		LOGP_CHAN(DDSP, LOGL_INFO, "Base: sending NACK(seq=%d) to MAN=%06X.\n", mo->ul_hold_seq, mo->man);
	}
}

/* REB or NACK for a mobile's MRM: each makes it send at once. The first mobile in the list whose
 * answer the uplink has room for gets its own. */
static int link_tx_ul_answer(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo;
	double frame_s = mobitex_frame_seconds(mobitex, 1);
	uint8_t block[MOBITEX_DATA_BYTES];
	int answer_blocks;

	if (!link_fits(mobitex, frame_s))
		return 0;
	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (!mo->ul_due)
			continue;
		answer_blocks = (mo->ul_due == MOBITEX_FT_REB) ? 1 + link_count_bits(mo->ul_hold_bad)
							       : mo->ul_hold_blocks;
		if (link_uplink_free(mobitex, mo, frame_s, mobitex_frame_seconds(mobitex, answer_blocks)))
			break;
	}
	if (!mo)
		return 0;
	link_ul_answer_block(mobitex, mo, block);
	mobitex_tx_blocks(mobitex, block, 1);
	link_reserve_for(mobitex, mo, frame_s, mobitex_frame_seconds(mobitex, answer_blocks));
	if (mo->ul_due != MOBITEX_FT_REB)
		mo->ul_hold_blocks = 0;
	mo->ul_due = 0;
	return 1;
}

/* ---- The next frame ---- */

/* Is a downlink frame waiting that its mobile would take now, whatever the uplink? Then the free
 * cycle waits (mobitex_tx_fri_due()): an FRI keeps the uplink for its cycle and every mobile's
 * round trip, and FRIs after every SVP would leave short frames, whose answers come soon, no
 * gap. */
int link_downlink_waiting(const mobitex_t *mobitex)
{
	const mobitex_mobile_t *mo;

	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->inactive || !mo->queue || mo->tx != LINK_IDLE || mobitex->link_grant_man == mo->man
		 || link_turn_open(mobitex, mo))
			continue;
		if (link_listens(mobitex, mo, mobitex_frame_seconds(mobitex, link_mrm_blocks(mo->queue))))
			return 1;
	}
	return 0;
}

/* The base owes a mobile the ACK for its MRM (with its sequence number): one per mobile, as a
 * mobile has one MRM outstanding at a time (a later one replaces it). */
void link_ack(mobitex_t *mobitex, uint32_t man, uint8_t seq)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 1);

	if (!mo)
		return;
	mo->ack_due = 1;
	mo->ack_seq = seq;
}

/* Does an FRI that starts now give the turn to every mobile ACKed before? */
int link_fri_heard_after_ack(const mobitex_t *mobitex)
{
	return mobitex->link_now >= mobitex->link_turn_fri_from;
}

/* Send an owed ACK; it makes the mobile send nothing, and opens its turn. */
static int link_tx_ack(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo;
	double frame_s = mobitex_frame_seconds(mobitex, 1);

	if (!link_fits(mobitex, frame_s))
		return 0;
	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (!mo->ack_due)
			continue;
		mo->ack_due = 0;
		mo->turn_from = mobitex->link_now + frame_s + LINK_PACKET_START_S;
		mo->turn_fris = 0;
		mobitex->link_turn_fri_from = mo->turn_from;
		LOGP_CHAN(DDSP, LOGL_INFO, "Base: sending ACK(seq=%d) to MAN=%06X\n", mo->ack_seq, mo->man);
		mobitex_tx_response_now(mobitex, MOBITEX_FT_ACK, mo->man, mo->ack_seq);
		return 1;
	}
	return 0;
}

/* The next frame of the link layer into the empty TX buffer, if one may go now. Returns 1 if a
 * frame was sent. */
int link_tx(mobitex_t *mobitex, int fri_due)
{
	/* ACKs first: the mobile repeats its MRM after one or two FRIs without one */
	if (link_tx_ack(mobitex))
		return 1;
	/* then a mobile's MRM to repair: it waits with its blocks */
	if (link_tx_ul_answer(mobitex))
		return 1;
	/* then the access requests of the last free cycle: a mobile repeats its ABD at every FRI that
	 * comes without its ATD (MAX_REP MOB) */
	if (link_tx_grant(mobitex))
		return 1;
	/* an FRI that has waited --fri-interval for the downlink goes first */
	if (fri_due && mobitex->link_now - mobitex->link_last_fri >= mobitex->tx_fri_interval)
		return 0;
	if (link_grant_waiting(mobitex))
		return 0;
	return link_tx_downlink(mobitex);
}

/* The FNV-1a hash of a frame's bytes */
static uint32_t link_frame_hash(const uint8_t *data, int len)
{
	uint32_t hash = LINK_FNV_OFFSET;
	int i;

	for (i = 0; i < len; i++)
		hash = (hash ^ data[i]) * LINK_FNV_PRIME;
	return hash;
}

/* Uplink MRM duplicate check (MIS: a message with the same sequence number as the one immediately
 * before is deleted): number 15 (unnumbered) is always new; the last number again with the same
 * bytes, within LINK_DUP_WINDOW_S, is a repeat (the base's ACK or ATD made it send again). Number
 * 0 too: a mobile may send 0 on its first MRM after a reset and repeat it with 0, so a repeat of 0
 * is a repeat; a new 0 after a reset has other bytes or comes later. The same number with other
 * bytes (a reset, a group MAN used again) is new. Returns 1 when new. */
int link_rx_seq_new(mobitex_t *mobitex, uint32_t man, uint8_t seq, const uint8_t *data, int len)
{
	mobitex_mobile_t *mo = link_mobile_get(mobitex, man, 1);
	uint32_t hash = link_frame_hash(data, len);

	if (mo)
		mo->recover_at = mobitex->link_now;
	if (seq == MOBITEX_LC_SEQ_UNNUMBERED || !mo)
		return 1;
	if (mo->ul_used && seq == mo->ul_seq && hash == mo->ul_sum
	 && mobitex->link_now - mo->ul_time < LINK_DUP_WINDOW_S)
		return 0;
	mo->ul_used = 1;
	mo->ul_seq = seq;
	mo->ul_sum = hash;
	mo->ul_time = mobitex->link_now;
	return 1;
}

/* A mobile to poll so that a send queue it may have left stuck on entering stand-by starts again,
 * or 0: one that may stand by and has sent no MPAK, nor been polled so, for --svp5-recover, the
 * one waiting longest. Its ACTIVE, once acknowledged, makes its queue go on. */
static uint32_t link_recover_target(const mobitex_t *mobitex)
{
	const mobitex_mobile_t *mo, *oldest = NULL;

	if (!mobitex->link.svp5_recover || mobitex->tx_time_to_next <= LINK_NO_STANDBY_TIME_TO_NEXT)
		return 0;
	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->group || mo->inactive || mo->mode == MOBITEX_MODE_NORMAL || !mo->heard)
			continue;
		if (mobitex->link_now - mo->recover_at < mobitex->link.svp5_recover)
			continue;
		if (!oldest || mo->recover_at < oldest->recover_at)
			oldest = mo;
	}
	return oldest ? oldest->man : 0;
}

/* Has the mobile been polled for longer than <SVP5> TIMEOUT? Then it is polled no more; returns 1. */
static int link_svp5_timed_out(const mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	if (mobitex->link_now - mo->inactive_at > mobitex->link.svp5_timeout) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MAN=%06X: SVP5 TIMEOUT, no longer polled.\n", mo->man);
		mo->polled = 0;
		return 1;
	}
	return 0;
}

/* The next mobile to poll with SVP5: one to recover (link_recover_target), in any burst, as each
 * is polled so at most once per --svp5-recover; else, in an SVP5 slot (every --svp5-period-th
 * SVP6), one inactivated by the network after failed deliveries, in turn by MAN, for at most
 * <SVP5> TIMEOUT; else 0. */
uint32_t link_svp5_target(mobitex_t *mobitex, int svp5_slot)
{
	mobitex_mobile_t *mo;
	const mobitex_mobile_t *next = NULL, *first = NULL;
	uint32_t recover = link_recover_target(mobitex);

	if (recover || !svp5_slot)
		return recover;
	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (!mo->inactive || !mo->polled || link_svp5_timed_out(mobitex, mo))
			continue;
		if (link_man_lower(mo, first))
			first = mo;
		if (mo->man > mobitex->svp5_last_man && link_man_lower(mo, next))
			next = mo;
	}
	if (!next)
		next = first;
	if (!next)
		return 0;
	mobitex->svp5_last_man = next->man;
	return next->man;
}

void link_destroy(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo;

	while ((mo = mobitex->mobiles)) {
		mobitex_mrm_t *mrm;

		mobitex->mobiles = mo->next;
		while ((mrm = link_fifo_take(&mo->queue)))
			free(mrm);
		while ((mrm = link_fifo_take(&mo->mailbox)))
			free(mrm);
		free(mo);
	}
}
