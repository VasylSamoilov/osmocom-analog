/* Mobitex base: link-layer traffic to and from the mobiles
 *
 * What the base keeps per mobile and how it delivers MPAKs, after the MIS
 * (Mobitex Interface Specification) and the MASC/MPAK Protocol Description:
 *
 * Downlink (MIS System Description, Message Repetitions / Message Sequence
 * Numbers; MASC/MPAK Traffic Handling Principles, Network Mailbox):
 *   - Each mobile's MPAKs go out in queue order, one at a time: the next
 *     after the mobile's ACK. Mobiles with traffic take turns (round robin).
 *   - The MRM seq is kept per mobile, 1..14, so two MRMs in a row to one
 *     mobile never have the same seq (the mobile deletes a message with the
 *     same seq as the one before it).
 *   - No answer within the time limit: the whole MRM again, up to MAX_REP
 *     (BAS) repetitions. A NACK asks for it again at once.
 *   - Then the MPAK has failed: negative acknowledgement, it goes back to the
 *     sender with traffic state NO_TRANSFER, or into the network mailbox if
 *     its MAILBOX_F is set and the mobile subscribes (a copy with IN_MAIL to
 *     the sender). From the AKT SUBSTITUTION THRESHOLD of failures in a row
 *     on, the base tests the mobile with an AKT before the next MPAK; at the
 *     INACTIVATION THRESHOLD it is inactive.
 *   - Battery saving (MASC 7.2; 08 §11, §11.11): a mobile in battery-
 *     saving mode stands by only right after an SVP6, unless its
 *     transaction timer runs or the SVP6 lists it. The mode comes only
 *     from its MODE MPAK; until then (never heard since the base started,
 *     or heard without one) it is unknown and scheduled as battery saving,
 *     which reaches a mobile in either mode (a normal-mode Palm ignores
 *     SVP6). A frame heard from it: it listens until the next SVP6; an
 *     answer to our MRM or AKT, an SVP6 that listed it, an SVP5 it
 *     answered: until the first SVP6 at or after TRANSACTION_TIME from
 *     that frame. A downlink frame goes to it only while it listens;
 *     otherwise it waits, the next SVP6 lists the mobile, and the frame
 *     follows that SVP6. Group traffic the same, with G7. Nothing may run
 *     into the burst before an SVP6 (link_fits).
 *   - A mobile the network inactivated is polled with an SVP5 (one MAN, before
 *     every --svp5-period-th SVP6, for --svp5-timeout); it answers ACTIVE and
 *     is active again (MIS table 4.6, MASC 7.2.10; 07 section 8). One that
 *     sent INACTIVE itself has its radio off and is not polled.
 *   - An inactive mobile (also after its INACTIVE) gets no transmissions:
 *     its traffic goes to the mailbox or back to the sender at once. Any
 *     frame from it makes it active again; the mailbox then goes out, OK
 *     traffic states becoming FROM_MAIL.
 *   - Selective ARQ (MIS: Selective Block Retransmissions): a mobile that got
 *     an MRM with bad blocks asks for them with a REB (bytes 6-9 a bitmap,
 *     bit 31 - i = block i); the base sends a RES: a primary block {MAN, 05,
 *     seq, 1 + k} and the k original blocks in ascending order, coded as one
 *     frame (the Palm merges them; 07-palm-vii-rx-frames.md section 7).
 *     An unanswered RES goes again up to MAXIMUM
 *     ATD/REB REPETITIONS, then the whole MRM. The other way round the same:
 *     an uplink MRM with bad blocks (its primary block good) is held, the
 *     base sends a REB, merges the mobile's RES, delivers and ACKs; when the
 *     repair does not work, a NACK has the whole MRM sent again.
 *   - Queues: BASE STATION PENDING QUEUE MPAKs in all, BASE STATION
 *     INDIVIDUAL MOBILE QUEUE per mobile; beyond, back with CONGEST.
 *
 *   - A message to a group MAN (here the All Terminals Group 7) is not
 *     acknowledged (MIS: group traffic); it is sent group_reps times with
 *     the same seq, members drop the repeats, and not while a selective
 *     repeat is open at a mobile (any MRM to its group ends that repair).
 *   - Limit: when a mobile drops a repair it was holding (channel change),
 *     it keeps the MRM's seq as
 *     seen; our next whole repeat, with that seq as every repeat must
 *     have, is then ACKed and dropped as a duplicate and counted
 *     delivered. A new seq would deliver twice whenever only the ACK of a
 *     repair was lost, so the seq is kept, as the MIS repetition rule says.
 *
 * Timing: a mobile's answer appears on our uplink shifted by the round trip
 * (radio, SDR and processing latency both ways, 50-150 ms or more each with
 * an SDR) and its turnaround. The base measures that shift from the answers
 * it gets, per mobile and for all of them together, and keeps a slack of
 * three mean deviations (at least 50 ms) around it; a mobile's own estimate
 * is used from LINK_EST_MIN answers on, the base's before and for the free
 * cycle (start values --ul-delay, --ul-slack; the first answers count
 * fully, then 1/8 each). An answer is expected in [end of our frame + shift
 * - slack, + answer time + slack], and repeated only after that window
 * (--ack-timeout is a floor). No standard value exists for these: the MIS
 * leaves the base's repeat time to the operator, and the Palm counts its
 * own deadlines in FRIs, not in time (08-palm-vii-timing.md).
 *
 * Uplink (MIS System Description, Channel Access Algorithms):
 *   - The uplink is one channel for all mobiles. Spontaneous traffic only in
 *     the free cycle after an FRI (slotted ALOHA). A mobile answers an MRM at
 *     once (ACK, NACK, REB), an AKT with an ACK, and sends its MRM at once on
 *     the access grant (ATD). So the base sends a frame that makes a mobile
 *     transmit only when that answer cannot meet another transmission: not
 *     in the free cycle and not while a granted MRM or another answer is due
 *     (the uplink timeline), and sends a mobile nothing that would reach it
 *     while it is sending (half duplex). Access requests (ABD, and the alarm request ABL with an ATL)
 *     are granted one at a time, in the
 *     order they came, an ATD repeated up to MAXIMUM ATD/REB REPETITIONS.
 *   - Two mobiles in the same random slot collide; the base decodes neither
 *     (or the stronger), and each repeats after its backoff (MAX_REP MOB).
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <time.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "mobitex.h"
#include "gateway.h"

#define CHAN mobitex->sender.kanal

static void link_ul_hold_clear(mobitex_mobile_t *mo);
static int link_repair_open(mobitex_t *mobitex);
static double link_slack(mobitex_t *mobitex, mobitex_mobile_t *mo);
static double link_shift(mobitex_t *mobitex, mobitex_mobile_t *mo);

/* MIS Network Operator Information: typical network parameter values */
mobitex_link_params_t mobitex_link_defaults = {
	.base_max_rep  = 3,
	.ack_timeout   = 1.5,
	.pending_queue = 100,
	.mobile_queue  = 16,
	.akt_threshold = 2,
	.inactivation  = 6,
	.max_atd_rep   = 1,
	.mailbox       = 0,
	.mailbox_time  = 24 * 3600.0,
	.mailbox_size  = 100,
	.ul_delay      = 0.3,
	.ul_slack      = 0.15,
	.group_reps    = 4,
	.svp5_period   = 3,
	.svp3_period   = 1,
	.svp5_timeout  = 240 * 60.0,
};

/* Bounds that keep the channel working whatever the options or the
 * measurements: the slack never below LINK_SLACK_MIN (a steady shift must
 * not leave no margin) nor above LINK_SLACK_MAX, the shift within 0 and
 * LINK_SHIFT_MAX (one SVP interval of answer window would stop the free
 * cycle and the downlink taking turns from fitting in), and one measurement
 * moves them by at most LINK_STEP_MAX (one odd answer, e.g. from an earlier
 * frame, cannot throw them off). */
#define LINK_SLACK_MIN 0.05
#define LINK_SLACK_MAX 0.3
#define LINK_SHIFT_MAX 1.0
#define LINK_STEP_MAX  0.1

static const char *ts_name(int ts)
{
	static const char *n[8] = { "OK", "FROM_MAIL", "IN_MAIL", "NO_TRANSFER", "ILLEGAL", "CONGEST", "ERROR", "7" };
	return n[ts & 7];
}

static uint32_t mpak_sender(const mobitex_mrm_t *m)
{
	return (uint32_t)m->data[0] << 16 | m->data[1] << 8 | m->data[2];
}

static uint32_t mpak_addressee(const mobitex_mrm_t *m)
{
	return (uint32_t)m->data[3] << 16 | m->data[4] << 8 | m->data[5];
}

static mobitex_mobile_t *mobile_get(mobitex_t *mobitex, uint32_t man, int create)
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
	mo->group = (man == MOBITEX_ALL_TERMINALS_GROUP);
	mo->next = mobitex->mobiles;
	mobitex->mobiles = mo;
	return mo;
}

static void fifo_put(mobitex_mrm_t **head, mobitex_mrm_t *m)
{
	m->next = NULL;
	while (*head)
		head = &(*head)->next;
	*head = m;
}

static mobitex_mrm_t *fifo_take(mobitex_mrm_t **head)
{
	mobitex_mrm_t *m = *head;

	if (m)
		*head = m->next;
	return m;
}

/* The network returns an MPAK it could not deliver (or the copy of one put
 * in the mailbox, or a positive acknowledgement) to its sender, the reason
 * in the traffic state (MASC/MPAK Traffic Handling Principles). Our senders
 * are the network itself (DTESERV, text messages: logged) and the gateway,
 * which passes the return on to its server (gateway.c). */
static void mpak_return(mobitex_t *mobitex, const mobitex_mrm_t *m, int ts, int posack)
{
	uint32_t sender = mpak_sender(m);
	const char *who = (sender == mobitex->tx_base_man) ? "the network"
			: mobitex_gw_is_sender(sender) ? "the gateway" : "MAN";

	LOGP_CHAN(DDSP, (ts == MPAK_TS_IN_MAIL || posack) ? LOGL_INFO : LOGL_NOTICE,
		  "MPAK from MAN=%06X to MAN=%06X (%d bytes) %s, returned to %s with traffic state %s.\n",
		  sender, mpak_addressee(m), m->len,
		  posack ? "delivered (POSACK_F)" : (ts == MPAK_TS_IN_MAIL) ? "put in the mailbox" : "not delivered",
		  who, ts_name(ts));
	if (mobitex_gw_is_sender(sender))
		mobitex_gw_returned(m->data, m->len, ts, posack);
}

/* An MPAK that cannot go to the mobile now: mailbox (MAILBOX_F and the
 * subscription) or back to the sender. Takes ownership of m. */
static void mpak_undeliverable(mobitex_t *mobitex, mobitex_mobile_t *mo, mobitex_mrm_t *m, int ts)
{
	if (ts == MPAK_TS_NO_TRANSFER && (m->data[6] & 0x01) && mobitex->link.mailbox) {
		if (mo->mailboxed >= mobitex->link.mailbox_size) {
			LOGP_CHAN(DDSP, LOGL_NOTICE, "Mailbox of MAN=%06X full (%d MPAKs).\n", mo->man, mo->mailboxed);
		} else {
			m->stored = mobitex->link_now;
			m->seq = 0;
			m->tries = 0;
			fifo_put(&mo->mailbox, m);
			mo->mailboxed++;
			mpak_return(mobitex, m, MPAK_TS_IN_MAIL, 0);
			return;
		}
	}
	mpak_return(mobitex, m, ts, 0);
	free(m);
}

/* When a mobile not in normal mode listens (Palm, 08 section 11.11): it
 * goes to stand-by only right after an SVP6, and only if its transaction
 * timer is not running, no uplink packet of its own is pending and the SVP6
 * does not list it; then it sleeps until shortly before the next one. The
 * timer (TRANSACTION_TIME x 250 ms) starts when it receives an MRM to it,
 * an AKT, a BKD, an SVP6 that lists it or an SVP5 that polls it, and when
 * it queues a packet of its own; an ACK it receives does not start it.
 *
 * The first SVP6 head at or after t (the sweep's grid). */
static double link_svp6_at(mobitex_t *mobitex, double t)
{
	double cycle = mobitex->tx_cycle_time * 0.25, head = mobitex->sweep_next;

	if (t > head)
		head += ceil((t - head) / cycle) * cycle;
	return head;
}

/* It sent a frame (any: its own packet, an answer, a repeat): it is awake
 * now and listens at least until the next SVP6. Its timer started when it
 * queued the packet or received our frame, at an unknown time, so it
 * gives no more than that. */
static void link_awake_heard(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	if (mobitex->sweep_next > mo->awake_until)
		mo->awake_until = mobitex->sweep_next;
}

/* It received a frame of ours that started its timer, ending at start (our
 * clock; it receives it a downlink latency later, as it does each SVP6, so
 * the comparison holds in either clock): it stays awake through every SVP6
 * before the timer ends, and listens until the first SVP6 at or after
 * that (0.5 s to spare for its tick timer). */
static void link_awake_timer(mobitex_t *mobitex, mobitex_mobile_t *mo, double start)
{
	double until = link_svp6_at(mobitex, start + mobitex->tx_transaction_time * 0.25 - 0.5);

	if (until > mo->awake_until)
		mo->awake_until = until;
}

/* Its MODE MPAK (MIS 8:75): octet 9 = 1 battery saving, 0 normal. The only
 * frame that tells the mode (with REVISION INFO 0). */
void link_mode(mobitex_t *mobitex, uint32_t man, int battery)
{
	mobitex_mobile_t *mo = mobile_get(mobitex, man, 1);
	int mode = battery ? MOBITEX_MODE_BATTERY : MOBITEX_MODE_NORMAL;

	if (!mo || mo->group)
		return;
	if (mo->mode != mode)
		LOGP_CHAN(DDSP, LOGL_INFO, "MAN=%06X: %s mode.\n", man, battery ? "battery-saving" : "normal");
	mo->mode = mode;
}

/* An SVP5 polling it went out, ending frame_s from now: if it answers, its
 * timer started at the end. */
void link_svp5_sent(mobitex_t *mobitex, uint32_t man, double frame_s)
{
	mobitex_mobile_t *mo = mobile_get(mobitex, man, 0);

	if (mo)
		mo->svp5_at = mobitex->link_now + frame_s;
}

/* Does a frame of frame_s seconds, started now, end before the sweep's
 * burst? (Nothing may overlap the SVPs a battery-saving mobile wakes for.) */
int link_fits(mobitex_t *mobitex, double frame_s)
{
	return !mobitex->link_tx_until || mobitex->link_now + frame_s <= mobitex->link_tx_until;
}

/* Does the mobile listen for a frame of frame_s seconds sent now, and its
 * answer? One in normal mode always, and every one while no SVP6 goes (a
 * mobile stands by only after an SVP6); one in battery-saving or unknown
 * mode only while it is surely awake, a group only after an SVP6 listed it
 * (G7). */
static int link_listens(mobitex_t *mobitex, mobitex_mobile_t *mo, double frame_s)
{
	if (!mobitex->tx_svp_auto || (mo->mode == MOBITEX_MODE_NORMAL && !mo->group))
		return 1;
	return mobitex->link_now + frame_s + link_shift(mobitex, mo) + link_slack(mobitex, mo) < mo->awake_until;
}

/* The SVP6 traffic list: the mobiles not in normal mode (and the group)
 * with traffic waiting that may be asleep, sorted descending (08 §11.6).
 * A normal-mode Palm ignores SVP6, so listing one whose mode is
 * unknown is harmless.
 * Returns their number; *g7 for All Terminals group traffic. */
int link_svp6_list(mobitex_t *mobitex, uint32_t *list, int max, int *g7)
{
	mobitex_mobile_t *mo;
	int n = 0, i, j;

	*g7 = 0;
	for (mo = mobitex->mobiles; mo && n < max; mo = mo->next) {
		if (!mo->queue || mo->inactive || (mo->mode == MOBITEX_MODE_NORMAL && !mo->group))
			continue;
		if (mo->awake_until > mobitex->link_now + 2.0)
			continue;       /* surely awake well past this SVP6 */
		if (mo->group)
			*g7 = 1;
		list[n++] = mo->man;
	}
	for (i = 1; i < n; i++) {
		for (j = i; j > 0 && list[j] > list[j - 1]; j--) {
			uint32_t t = list[j];

			list[j] = list[j - 1];
			list[j - 1] = t;
		}
	}
	return n;
}

/* The SVP6 listing them went out now: each starts its timer at it. */
void link_svp6_sent(mobitex_t *mobitex, const uint32_t *list, int n)
{
	mobitex_mobile_t *mo;
	int i;

	for (i = 0; i < n; i++) {
		mo = mobile_get(mobitex, list[i], 0);
		if (mo)
			link_awake_timer(mobitex, mo, mobitex->link_now);
	}
}

static void mobile_set_inactive(mobitex_t *mobitex, mobitex_mobile_t *mo, const char *why)
{
	mobitex_mrm_t *m;
	int n = mo->queued;

	if (!mo->inactive)
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MAN=%06X inactive (%s), %d MPAKs waiting for it.\n", mo->man, why, n);
	if (!mo->inactive)
		mo->inactive_at = mobitex->link_now;
	/* the network inactivated it: poll it with SVP5 (a mobile that sent
	 * INACTIVE itself is off, and is not polled) */
	mo->polled = !strcmp(why, "INACTIVATION THRESHOLD");
	mo->inactive = 1;
	mo->tx = LINK_IDLE;
	mo->dl_reb = 0;
	mo->abd_blocks = 0;
	if (mobitex->link_grant_man == mo->man)
		mobitex->link_grant_man = 0;
	link_ul_hold_clear(mo);
	while ((m = fifo_take(&mo->queue))) {
		mo->queued--;
		mobitex->link_pending--;
		mpak_undeliverable(mobitex, mo, m, MPAK_TS_NO_TRANSFER);
	}
}

void link_inactive(mobitex_t *mobitex, uint32_t man)
{
	mobitex_mobile_t *mo = mobile_get(mobitex, man, 1);

	if (mo)
		mobile_set_inactive(mobitex, mo, "INACTIVE");
}

/* Any frame from a mobile: it is in reach. */
void link_heard(mobitex_t *mobitex, uint32_t man)
{
	mobitex_mobile_t *mo = mobile_get(mobitex, man, 1);
	mobitex_mrm_t *m;
	int n = 0;

	if (!mo)
		return;
	mo->failures = 0;
	mo->akt_ok = 1;
	/* it sends: awake until the next SVP6 at least; if it answers an SVP5
	 * poll, its timer started at the SVP5 */
	link_awake_heard(mobitex, mo);
	if (mo->svp5_at && mobitex->link_now - mo->svp5_at < mobitex->tx_transaction_time * 0.25)
		link_awake_timer(mobitex, mo, mo->svp5_at);
	mo->svp5_at = 0;
	if (!mo->inactive)
		return;
	mo->inactive = 0;
	mo->polled = 0;
	/* the mailbox, in its order, ahead of what came since */
	while ((m = fifo_take(&mo->mailbox))) {
		mo->mailboxed--;
		if ((m->data[6] >> 5) == MPAK_TS_OK)
			m->data[6] = (m->data[6] & 0x1F) | MPAK_TS_FROM_MAIL << 5;
		m->next = NULL;
		fifo_put(&mo->queue, m);
		mo->queued++;
		mobitex->link_pending++;
		n++;
	}
	LOGP_CHAN(DDSP, LOGL_NOTICE, "MAN=%06X active again, %d MPAKs from the mailbox go out.\n", man, n);
}

/* Is there room for one more MPAK to that mobile? (An inactive mobile's
 * MPAKs are handled at once: mailbox or back to the sender.) */
int link_mpak_room(mobitex_t *mobitex, uint32_t man)
{
	mobitex_mobile_t *mo = mobile_get(mobitex, man, 0);

	if (mo && mo->inactive)
		return 1;
	if (mo && mo->queued >= mobitex->link.mobile_queue)
		return 0;
	return mobitex->link_pending < mobitex->link.pending_queue;
}

/* Queue a downlink MPAK (header + payload) to a mobile. */
/* The network's time stamp (MASC/MPAK "Time"): minutes since 1985-01-01 00:00 (MASC: "since
 * 12.31.1984 at 12:00 midnight"; its own date formula gives minute 0 = 1985-01-01; RIM's Radio
 * API: "minutes since January 1, 1985")
 * local time, 3 bytes, inserted when the packet enters the network; senders
 * leave it 0. */
static uint32_t mobitex_minute(void)
{
	time_t now = time(NULL);
	struct tm lt;
	time_t base;
	struct tm b = { .tm_year = 85, .tm_mon = 0, .tm_mday = 1, .tm_isdst = -1 };

	localtime_r(&now, &lt);
	base = mktime(&b);
	/* local wall-clock minutes: both converted the same way */
	return (uint32_t)((now + lt.tm_gmtoff - (base + b.tm_gmtoff)) / 60) & 0xFFFFFF;
}

void link_mpak_queue(mobitex_t *mobitex, uint32_t dest_man, const uint8_t *mpak, int mpak_len)
{
	mobitex_mobile_t *mo = mobile_get(mobitex, dest_man, 1);
	mobitex_mrm_t *m;

	if (!mo)
		return;
	if (mpak_len < 8 || mpak_len > (int)sizeof(m->data) - 6) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "MPAK of %d bytes to MAN=%06X does not fit one MRM, not queued.\n",
			  mpak_len, dest_man);
		return;
	}
	m = calloc(1, sizeof(*m));
	if (!m) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "No memory for an MPAK to MAN=%06X.\n", dest_man);
		return;
	}
	memcpy(m->data, mpak, mpak_len);
	m->len = mpak_len;
	/* user data (PSUBCOM: TEXT, DATA, STATUS, HPDATA) carries the time in
	 * its first 3 octets: stamp it if the sender left it 0 */
	if (mpak_len >= 11 && (m->data[7] >> 6) == MPAK_CLASS_PSUBCOM && !(m->data[7] & 0x20)
	 && !m->data[8] && !m->data[9] && !m->data[10]) {
		uint32_t t = mobitex_minute();

		m->data[8] = t >> 16;
		m->data[9] = t >> 8;
		m->data[10] = t;
	}
	if (mo->inactive) {
		mpak_undeliverable(mobitex, mo, m, MPAK_TS_NO_TRANSFER);
		return;
	}
	if (mo->queued >= mobitex->link.mobile_queue || mobitex->link_pending >= mobitex->link.pending_queue) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Queue full (MAN=%06X: %d of %d, base: %d of %d).\n", dest_man,
			  mo->queued, mobitex->link.mobile_queue, mobitex->link_pending, mobitex->link.pending_queue);
		mpak_return(mobitex, m, MPAK_TS_CONGEST, 0);
		free(m);
		return;
	}
	fifo_put(&mo->queue, m);
	mo->queued++;
	mobitex->link_pending++;
}

/* Switching between subscribers (MASC/MPAK Traffic Handling Principles): an
 * MPAK from a mobile to another subscriber goes to that subscriber as it is.
 * One for a subscriber this base does not know, or knows as inactive, goes
 * back to its sender with traffic state NO_TRANSFER. (Never ILLEGAL: a Palm
 * VII/VIIx takes an MPAK returned ILLEGAL for the network's order to
 * deactivate it.) A mobile may send to itself: Diagnostics' Wireless Test on
 * the Palm does, and passes when the MPAK comes back. */
void link_switch_mpak(mobitex_t *mobitex, const uint8_t *mpak, int mpak_len)
{
	uint32_t sender, dest;
	mobitex_mobile_t *mo;
	uint8_t back[sizeof(((mobitex_mrm_t *)0)->data)];

	if (mpak_len < 8 || mpak_len > (int)sizeof(back))
		return;
	sender = (uint32_t)mpak[0] << 16 | mpak[1] << 8 | mpak[2];
	dest = (uint32_t)mpak[3] << 16 | mpak[4] << 8 | mpak[5];
	mo = mobile_get(mobitex, dest, 0);
	if (mo && !mo->inactive) {
		LOGP_CHAN(DDSP, LOGL_INFO, "MPAK from MAN=%06X to MAN=%06X (%d bytes) switched to it.\n",
			  sender, dest, mpak_len);
		link_mpak_queue(mobitex, dest, mpak, mpak_len);
		return;
	}
	if (!mo && mpak[7] == ((MPAK_CLASS_PSUBCOM << 6) | MPAK_PSUB_HPDATA)
	 && mobitex_gw_tun_cudp(sender, dest, mpak + 8, mpak_len - 8))
		return;
	memcpy(back, mpak, mpak_len);
	back[6] = (back[6] & 0x1F) | (MPAK_TS_NO_TRANSFER << 5);
	LOGP_CHAN(DDSP, LOGL_NOTICE, "MPAK from MAN=%06X to MAN=%06X (%d bytes): %s, returned to its sender with traffic state NO_TRANSFER.\n",
		  sender, dest, mpak_len, mo ? "that subscriber is inactive" : "no such subscriber here");
	link_mpak_queue(mobitex, sender, back, mpak_len);
}

/* The queue head of a mobile has failed: MAX_REP repetitions unanswered. */
static void mpak_failed(mobitex_t *mobitex, mobitex_mobile_t *mo, const char *why)
{
	mobitex_mrm_t *m = fifo_take(&mo->queue);

	mo->tx = LINK_IDLE;
	if (m) {
		mo->queued--;
		mobitex->link_pending--;
		LOGP_CHAN(DDSP, LOGL_NOTICE, "MPAK to MAN=%06X failed: %s.\n", mo->man, why);
		/* a normal-mode mobile that does not answer may have changed
		 * mode with its MODE lost (the Palm repeats a MODE only at
		 * power-on): reach it as a battery-saving one from now on */
		if (mo->mode == MOBITEX_MODE_NORMAL) {
			LOGP_CHAN(DDSP, LOGL_INFO, "MAN=%06X: mode unknown again.\n", mo->man);
			mo->mode = MOBITEX_MODE_UNKNOWN;
		}
		m->seq = 0;
		m->tries = 0;
		mpak_undeliverable(mobitex, mo, m, MPAK_TS_NO_TRANSFER);
	}
	mo->failures++;
	mo->akt_ok = 0;
	if (mo->failures >= mobitex->link.inactivation)
		mobile_set_inactive(mobitex, mo, "INACTIVATION THRESHOLD");
}

/* ---- uplink reservation ---- */

/* The uplink timeline. A frame we send now, frame_s long, makes a mobile
 * answer answer_s long; on the base's uplink that answer appears shifted by
 * the round trip (radio, SDR and processing latency both ways, and the
 * mobile's turnaround), measured from the answers that come (link_measure),
 * with a slack around it for how much that varies. Expected transmissions
 * are kept as intervals; a frame that makes a mobile answer may go only when
 * its answer meets none of them. */
/* A mobile's own estimate once it has this many samples, the base's before */
#define LINK_EST_MIN 3

static double link_shift(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	return (mo && mo->est_n >= LINK_EST_MIN) ? mo->shift : mobitex->link_shift;
}

static double link_slack(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	double sl = 3.0 * ((mo && mo->est_n >= LINK_EST_MIN) ? mo->dev : mobitex->link_dev);

	if (sl < LINK_SLACK_MIN)
		return LINK_SLACK_MIN;
	return sl > LINK_SLACK_MAX ? LINK_SLACK_MAX : sl;
}

/* How long after the end of a frame its answer is overdue: at least the end
 * of the window the answer is expected in, so no repeat goes before it. */
static double link_answer_timeout(mobitex_t *mobitex, mobitex_mobile_t *mo, double answer_s)
{
	double t = link_shift(mobitex, mo) + answer_s + 2.0 * link_slack(mobitex, mo);

	return t > mobitex->link.ack_timeout ? t : mobitex->link.ack_timeout;
}

/* The window in which the answer of mo (NULL: any mobile, e.g. the free
 * cycle: the base's estimate) to a frame of frame_s seconds sent now
 * appears on the uplink */
static void link_answer_window(mobitex_t *mobitex, mobitex_mobile_t *mo, double frame_s, double answer_s,
			       double *from, double *to)
{
	double start = mobitex->link_now + frame_s + link_shift(mobitex, mo);

	*from = start - link_slack(mobitex, mo);
	*to = start + answer_s + link_slack(mobitex, mo);
}

int link_uplink_free(mobitex_t *mobitex, mobitex_mobile_t *mo, double frame_s, double answer_s)
{
	double from, to;
	int i;

	link_answer_window(mobitex, mo, frame_s, answer_s, &from, &to);
	for (i = 0; i < LINK_UL_SLOTS; i++) {
		if (mobitex->link_ul[i].to <= mobitex->link_now)
			continue;       /* over (or free) */
		if (from < mobitex->link_ul[i].to && mobitex->link_ul[i].from < to)
			return 0;
	}
	return 1;
}

/* A frame of frame_s seconds is sent now and makes a mobile send answer_s
 * seconds: keep that window of the uplink. mo: the mobile that answers
 * (NULL: any, the free cycle); it is sending then and gets no downlink frame
 * that would reach it meanwhile (half duplex). */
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
			k = i;          /* all taken: reuse the one that ends first */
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

void link_reserve(mobitex_t *mobitex, double frame_s, double answer_s)
{
	double from;

	link_reserve_for(mobitex, NULL, frame_s, answer_s);
	link_answer_window(mobitex, NULL, frame_s, answer_s, &from, &mobitex->link_free_cycle_end);
}

/* Whether the base has received the whole free cycle of the last FRI. The answers to the requests
 * sent in it must go out before the next FRI (MIS, channel access algorithms), so the next FRI waits
 * until then. */
int link_free_cycle_heard(const mobitex_t *mobitex)
{
	return mobitex->link_now >= mobitex->link_free_cycle_end;
}

/* May a frame of frame_s seconds go to the mobile now? Not if it would be on
 * air while the mobile sends (half duplex). Its sending, seen on our uplink
 * at [tx_from, tx_to], is at the mobile about half the round trip earlier,
 * our frame there half of it later: so our frame must not overlap
 * [tx_from - shift, tx_to - shift] here. */
static int link_mobile_listens(mobitex_t *mobitex, mobitex_mobile_t *mo, double frame_s)
{
	double from = mo->tx_from - link_shift(mobitex, mo), to = mo->tx_to - link_shift(mobitex, mo);

	if (mo->tx_to <= mobitex->link_now)
		return 1;
	return !(mobitex->link_now < to && from < mobitex->link_now + frame_s);
}

/* One sample d into an estimate: the gain is 1/(n+1) for the first samples,
 * so the first answers count fully and a wrong start value is soon gone,
 * then 1/8; each step is bounded by LINK_STEP_MAX and the shift and
 * deviation by their limits. A new estimate starts at the base's. */
static void link_estimate(double *shift, double *dev, int *n, double d)
{
	double g = 1.0 / (*n < 7 ? *n + 1 : 8), e = d - *shift;

	/* the error a sample may claim is bounded (at gain 1/8 that bounds
	 * the step to LINK_STEP_MAX, as before) */
	if (e > LINK_STEP_MAX * 8.0)
		e = LINK_STEP_MAX * 8.0;
	if (e < -LINK_STEP_MAX * 8.0)
		e = -LINK_STEP_MAX * 8.0;
	*shift += e * g;
	if (*shift < 0.0)
		*shift = 0.0;
	if (*shift > LINK_SHIFT_MAX)
		*shift = LINK_SHIFT_MAX;
	if (*n > 0)
		*dev += ((e < 0 ? -e : e) - *dev) * g;
	if (*dev > LINK_SLACK_MAX / 3.0)
		*dev = LINK_SLACK_MAX / 3.0;
	(*n)++;
}

/* The answer we expected from the mobile came, its frame complete now: one
 * more sample of the shift (end of our frame -> start of the answer). */
static void link_measure(mobitex_t *mobitex, mobitex_mobile_t *mo)
{
	double d;

	if (!mo->expect_from)
		return;
	d = mobitex->link_now - mo->expect_len - mo->expect_from;
	mo->expect_from = 0;
	if (d < 0.0 || d > 5.0)
		return;         /* not this frame's answer */
	link_estimate(&mobitex->link_shift, &mobitex->link_dev, &mobitex->link_est_n, d);
	if (!mo->est_n) {
		mo->shift = mobitex->link_shift;
		mo->dev = mobitex->link_dev;
	}
	link_estimate(&mo->shift, &mo->dev, &mo->est_n, d);
	LOGP_CHAN(DDSP, LOGL_INFO, "Uplink answer of MAN=%06X after %.0f ms: shift %.0f ms, slack %.0f ms "
		  "(base: %.0f / %.0f ms).\n", mo->man, d * 1000.0, link_shift(mobitex, mo) * 1000.0,
		  link_slack(mobitex, mo) * 1000.0, mobitex->link_shift * 1000.0, link_slack(mobitex, NULL) * 1000.0);
}

/* ---- uplink access requests ---- */

void link_rx_access_request(mobitex_t *mobitex, uint32_t man, int blocks, uint8_t grant)
{
	mobitex_mobile_t *mo = mobile_get(mobitex, man, 1);

	if (!mo)
		return;
	if (blocks < 1)
		blocks = 1;
	if (blocks > MOBITEX_MAX_BLOCKS)
		blocks = MOBITEX_MAX_BLOCKS;
	if (mobitex->link_grant_man == man) {
		/* it asks again: our ATD did not reach it, or its MRM got lost */
		mobitex->link_grant_man = 0;
	}
	if (!mo->abd_blocks)
		mo->abd_order = mobitex->link_order++;
	mo->abd_blocks = blocks;
	mo->abd_grant = grant;
}

/* An MRM from a mobile arrived (good or not): a grant to it is used. */
void link_rx_mrm(mobitex_t *mobitex, uint32_t man, int good)
{
	mobitex_mobile_t *mo;

	mo = mobile_get(mobitex, man, 0);
	if (mo)
		link_measure(mobitex, mo);
	if (good && mo)
		link_ul_hold_clear(mo);
	if (mobitex->link_grant_man != man)
		return;
	mobitex->link_grant_man = 0;
	mo = mobile_get(mobitex, man, 0);
	if (mo)
		mo->abd_blocks = 0;
}

/* Is an access request waiting for its grant, or a grant for its MRM? */
int link_grant_pending(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo;

	if (mobitex->link_grant_man)
		return 1;
	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->abd_blocks && !mo->inactive)
			return 1;
	}
	return 0;
}

/* Grant the uplink to the oldest access request, when it is free. */
static int link_tx_grant(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo, *next = NULL;
	double frame_s = mobitex_frame_seconds(mobitex, 1);

	if (mobitex->link_grant_man) {
		/* the granted MRM did not come within the answer time: ATD again
		 * (a second ATD makes the mobile send its MRM again, MASC 7.2.7) */
		if (mobitex->link_now < mobitex->link_grant_timer)
			return 0;
		mo = mobile_get(mobitex, mobitex->link_grant_man, 0);
		if (mo && mobitex->link_grant_tries <= mobitex->link.max_atd_rep) {
			next = mo;
		} else {
			LOGP_CHAN(DDSP, LOGL_NOTICE, "Grant to MAN=%06X unused after %d ATDs; it asks again.\n",
				  mobitex->link_grant_man, mobitex->link_grant_tries);
			if (mo)
				mo->abd_blocks = 0;
			mobitex->link_grant_man = 0;
		}
	}
	if (!next) {
		for (mo = mobitex->mobiles; mo; mo = mo->next) {
			if (mo->abd_blocks && !mo->inactive
			 && (!next || (int32_t)(mo->abd_order - next->abd_order) < 0))
				next = mo;
		}
		if (!next)
			return 0;
		mobitex->link_grant_tries = 0;
	}
	if (!link_fits(mobitex, frame_s)
	 || !link_uplink_free(mobitex, next, frame_s, mobitex_frame_seconds(mobitex, next->abd_blocks)))
		return 0;
	mobitex->link_grant_man = next->man;
	mobitex->link_grant_tries++;
	LOGP_CHAN(DDSP, LOGL_INFO, "Base: sending %s to MAN=%06X (%d blocks, grant %d).\n",
		  next->abd_grant == MOBITEX_FT_ATL ? "ATL" : "ATD", next->man, next->abd_blocks,
		  mobitex->link_grant_tries);
	mobitex_tx_response_now(mobitex, next->abd_grant ? next->abd_grant : MOBITEX_FT_ATD, next->man, 0);
	link_reserve_for(mobitex, next, frame_s, mobitex_frame_seconds(mobitex, next->abd_blocks));
	mobitex->link_grant_timer = mobitex->link_now + frame_s
				    + link_answer_timeout(mobitex, next, mobitex_frame_seconds(mobitex, next->abd_blocks));
	return 1;
}

/* ---- downlink ---- */

/* The mobile's answer to our MRM or AKT (link control MAN = its MAN). */
void link_rx_answer(mobitex_t *mobitex, uint8_t frame_type, uint32_t man, uint8_t seq, uint32_t reb_bitmap)
{
	mobitex_mobile_t *mo = mobile_get(mobitex, man, 0);
	mobitex_mrm_t *m;

	if (mo)
		link_measure(mobitex, mo);
	/* it received our MRM or AKT: its timer started at its end (any MRM
	 * to it, before the sequence and block checks) */
	if (mo && (mo->tx == LINK_AKT_SENT || (mo->tx == LINK_MRM_SENT && mo->queue && mo->queue->seq == seq)))
		link_awake_timer(mobitex, mo, mo->dl_end);
	if (mo && mo->tx == LINK_AKT_SENT && frame_type == MOBITEX_FT_ACK) {
		LOGP_CHAN(DDSP, LOGL_INFO, "AKT to MAN=%06X answered.\n", man);
		mo->tx = LINK_IDLE;
		mo->akt_ok = 1;
		mo->akt_tries = 0;
		return;
	}
	if (!mo || mo->tx != LINK_MRM_SENT || !mo->queue || mo->queue->seq != seq) {
		LOGP_CHAN(DDSP, LOGL_INFO, "%s(seq=%d) from MAN=%06X matches no MRM of ours.\n",
			  frame_type == MOBITEX_FT_ACK ? "ACK" : frame_type == MOBITEX_FT_NACK ? "NACK" : "REB", seq, man);
		return;
	}
	m = mo->queue;
	mo->tx = LINK_IDLE;
	switch (frame_type) {
	case MOBITEX_FT_ACK:
		LOGP_CHAN(DDSP, LOGL_INFO, "MRM seq=%d to MAN=%06X acknowledged%s.\n", seq, man,
			  mo->dl_reb ? " (repaired by RES)" : "");
		mo->dl_reb = 0;
		fifo_take(&mo->queue);
		mo->queued--;
		mobitex->link_pending--;
		mo->failures = 0;
		if (m->data[6] & 0x02)
			mpak_return(mobitex, m, m->data[6] >> 5, 1);
		free(m);
		break;
	case MOBITEX_FT_NACK:
		mo->dl_reb = 0;
		if (m->tries > mobitex->link.base_max_rep) {
			mpak_failed(mobitex, mo, "still asked for again after MAX_REP repetitions");
			break;
		}
		LOGP_CHAN(DDSP, LOGL_INFO, "MRM seq=%d to MAN=%06X: NACK, sending it again.\n", seq, man);
		break;
	case MOBITEX_FT_REB:
		/* repairs go on until the MRM is right (MIS: selective
		 * retransmissions), each round started by a whole MRM, which
		 * counts against MAX_REP: a REB to the last one ends it */
		if (m->tries > mobitex->link.base_max_rep) {
			mo->dl_reb = 0;
			mpak_failed(mobitex, mo, "still asked for again after MAX_REP transmissions");
			break;
		}
		/* the primary block (bit 31) arrived, or there would be no REB */
		reb_bitmap &= 0x7FFFFFFF;
		if (!mo->dl_reb)
			mo->res_tries = 0;
		mo->dl_reb = reb_bitmap;
		LOGP_CHAN(DDSP, LOGL_INFO, "MRM seq=%d to MAN=%06X: REB for blocks %08X, a RES follows.\n",
			  seq, man, reb_bitmap);
		break;
	}
}

/* Count down the answer timers. */
void link_timers(mobitex_t *mobitex, double elapsed)
{
	mobitex_mobile_t *mo;
	mobitex_mrm_t **mp, *m;

	mobitex->link_now += elapsed;
	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		/* mailbox time */
		for (mp = &mo->mailbox; (m = *mp); ) {
			if (mobitex->link_now - m->stored < mobitex->link.mailbox_time) {
				mp = &m->next;
				continue;
			}
			*mp = m->next;
			mo->mailboxed--;
			LOGP_CHAN(DDSP, LOGL_NOTICE, "Mailbox time over for an MPAK to MAN=%06X.\n", mo->man);
			mpak_return(mobitex, m, MPAK_TS_NO_TRANSFER, 0);
			free(m);
		}
		if (mo->tx == LINK_IDLE)
			continue;
		mo->timer -= elapsed;
		if (mo->timer > 0)
			continue;
		if (mo->tx == LINK_AKT_SENT) {
			mo->tx = LINK_IDLE;
			if (mo->akt_tries > mobitex->link.base_max_rep) {
				LOGP_CHAN(DDSP, LOGL_NOTICE, "AKT to MAN=%06X unanswered after %d tries.\n",
					  mo->man, mo->akt_tries);
				mo->akt_tries = 0;
				mpak_failed(mobitex, mo, "AKT unanswered");
			}
			continue;
		}
		mo->tx = LINK_IDLE;
		if (mo->dl_reb) {
			/* the RES went unanswered: again, then the whole MRM */
			if (++mo->res_tries > mobitex->link.max_atd_rep) {
				LOGP_CHAN(DDSP, LOGL_INFO, "RES to MAN=%06X unanswered, sending the whole MRM.\n",
					  mo->man);
				mo->dl_reb = 0;
			}
			continue;
		}
		if (mo->queue && mo->queue->tries > mobitex->link.base_max_rep)
			mpak_failed(mobitex, mo, "no answer after MAX_REP transmissions");
		else if (mo->queue)
			LOGP_CHAN(DDSP, LOGL_INFO, "MRM seq=%d to MAN=%06X: no answer, sending it again.\n",
				  mo->queue->seq, mo->man);
	}
}

/* Send one downlink frame for the next mobile in turn. */
static int link_tx_downlink(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo, *next = NULL, *first = NULL;
	mobitex_mrm_t *m;
	int blocks;
	double frame_s;

	/* frames to several mobiles may follow each other: link_uplink_free()
	 * lets one go only when its answer comes after the answers due before */
	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->inactive || !mo->queue || mo->tx != LINK_IDLE)
			continue;
		/* half duplex: not while it sends (its granted MRM, its RES or
		 * MRM after our REB/NACK, its answer) */
		if (mobitex->link_grant_man == mo->man)
			continue;
		/* a group message ends any repair in progress at its members:
		 * none while one is open */
		if (mo->group && link_repair_open(mobitex))
			continue;
		/* the frame must end before the sweep's burst, and reach a
		 * battery-saving mobile (or the group) while it listens; one
		 * that does not is listed in the next SVP6 */
		{
			double fs = mobitex_frame_seconds(mobitex,
				(6 + mo->queue->len + MOBITEX_DATA_BYTES - 1) / MOBITEX_DATA_BYTES);

			if (!link_fits(mobitex, fs) || !link_listens(mobitex, mo, fs))
				continue;
		}
		if (!first || mo->man < first->man)
			first = mo;
		if (mo->man > mobitex->link_rr_man && (!next || mo->man < next->man))
			next = mo;
	}
	if (!next)
		next = first;
	if (!next)
		return 0;
	mo = next;
	m = mo->queue;

	/* AKT substitution: test a mobile that failed before sending it more */
	if (!mo->group && mobitex->link.akt_threshold && mo->failures >= mobitex->link.akt_threshold && !mo->akt_ok) {
		frame_s = mobitex_frame_seconds(mobitex, 1);
		if (!link_uplink_free(mobitex, mo, frame_s, mobitex_frame_seconds(mobitex, 1))
		 || !link_mobile_listens(mobitex, mo, frame_s))
			return 0;
		mobitex->link_rr_man = mo->man;
		mo->akt_tries++;
		LOGP_CHAN(DDSP, LOGL_INFO, "Base: sending AKT to MAN=%06X (%d failures).\n", mo->man, mo->failures);
		mobitex_tx_response_now(mobitex, MOBITEX_FT_AKT, mo->man, 0);
		mo->tx = LINK_AKT_SENT;
		mo->dl_end = mobitex->link_now + frame_s;
		mo->timer = frame_s + link_answer_timeout(mobitex, mo, mobitex_frame_seconds(mobitex, 1));
		link_reserve_for(mobitex, mo, frame_s, mobitex_frame_seconds(mobitex, 1));
		return 1;
	}

	if (mo->dl_reb && m->seq) {
		uint8_t stream[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES];
		uint8_t res[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES];
		int bl, i, k = 0;

		blocks = mobitex_mrm_stream(stream, mo->man, m->seq, m->data, m->len, &bl, 1);
		memset(res, 0, MOBITEX_DATA_BYTES);
		for (i = 1; i < blocks; i++) {
			if (mo->dl_reb & (0x80000000u >> i))
				memcpy(res + MOBITEX_DATA_BYTES * ++k, stream + MOBITEX_DATA_BYTES * i, MOBITEX_DATA_BYTES);
		}
		if (k) {
			frame_s = mobitex_frame_seconds(mobitex, 1 + k);
			if (!link_uplink_free(mobitex, mo, frame_s, mobitex_frame_seconds(mobitex, 1))
			 || !link_mobile_listens(mobitex, mo, frame_s))
				return 0;
			mobitex->link_rr_man = mo->man;
			res[0] = (mo->man >> 16) & 0xFF;
			res[1] = (mo->man >> 8) & 0xFF;
			res[2] = mo->man & 0xFF;
			res[3] = MOBITEX_FT_RES;
			res[4] = m->seq & 0x0F;
			res[5] = 1 + k;
			LOGP_CHAN(DDSP, LOGL_INFO, "TX RES: MAN=%06X seq=%d, %d of %d blocks again.\n",
				  mo->man, m->seq, k, blocks);
			mobitex_tx_blocks(mobitex, res, 1 + k);
			mo->tx = LINK_MRM_SENT;
			mo->timer = frame_s + link_answer_timeout(mobitex, mo, mobitex_frame_seconds(mobitex, 1));
			link_reserve_for(mobitex, mo, frame_s, mobitex_frame_seconds(mobitex, 1));
			return 1;
		}
		mo->dl_reb = 0;     /* nothing it may ask for: the whole MRM */
	}
	if (mo->group) {
		/* not acknowledged: sent group_reps times with the same seq, the
		 * members drop the repeats (duplicate check per group MAN) */
		blocks = (6 + m->len + MOBITEX_DATA_BYTES - 1) / MOBITEX_DATA_BYTES;
		mobitex->link_rr_man = mo->man;
		if (!m->seq) {
			mo->dl_seq = mo->dl_seq % 14 + 1;
			m->seq = mo->dl_seq;
		}
		m->tries++;
		mobitex_tx_mrm_frame(mobitex, mo->man, m->seq, m->data, m->len, 0);
		if (m->tries >= mobitex->link.group_reps) {
			LOGP_CHAN(DDSP, LOGL_INFO, "Group MRM seq=%d to MAN=%06X sent %d times.\n",
				  m->seq, mo->man, m->tries);
			fifo_take(&mo->queue);
			mo->queued--;
			mobitex->link_pending--;
			free(m);
		}
		return 1;
	}
	if (m->tries > mobitex->link.base_max_rep) {
		/* a repair that ended without the RES answered, after the last
		 * whole MRM */
		mpak_failed(mobitex, mo, "not repaired after MAX_REP transmissions");
		return 0;
	}
	blocks = (6 + m->len + MOBITEX_DATA_BYTES - 1) / MOBITEX_DATA_BYTES;
	frame_s = mobitex_frame_seconds(mobitex, blocks);
	if (!link_uplink_free(mobitex, mo, frame_s, mobitex_frame_seconds(mobitex, 1))
	 || !link_mobile_listens(mobitex, mo, frame_s))
		return 0;
	mobitex->link_rr_man = mo->man;
	if (!m->seq) {
		/* A radio keeps the seq of the last MRM it received for its terminal
		 * MAN, not for each MAN it ever had (MASC/MPAK: SEQ_NUM_DO). One that
		 * changes its MAN (a Palm VII/VIIx takes a new temporary MAN for each
		 * activation try) drops a first MRM with that same seq as a repeat.
		 * So a MAN we never sent to goes on from the last seq we sent, and a
		 * MAN we sent to before (the temporary MANs come round again) never
		 * gets the seq of the MRM just sent to another MAN. */
		if (!mo->dl_seq)
			mo->dl_seq = mobitex->link_dl_seq_last;
		mo->dl_seq = mo->dl_seq % 14 + 1;
		if (mo->man != mobitex->link_dl_seq_last_man && mo->dl_seq == mobitex->link_dl_seq_last)
			mo->dl_seq = mo->dl_seq % 14 + 1;
		m->seq = mo->dl_seq;
		mobitex->link_dl_seq_last = m->seq;
		mobitex->link_dl_seq_last_man = mo->man;
	}
	m->tries++;
	mobitex_tx_mrm_frame(mobitex, mo->man, m->seq, m->data, m->len, 1);
	mo->tx = LINK_MRM_SENT;
	mo->dl_end = mobitex->link_now + frame_s;
	mo->timer = frame_s + link_answer_timeout(mobitex, mo, mobitex_frame_seconds(mobitex, 1));
	link_reserve_for(mobitex, mo, frame_s, mobitex_frame_seconds(mobitex, 1));
	return 1;
}

/* ---- uplink repair ---- */

static uint32_t bitrev32(uint32_t v)
{
	uint32_t r = 0;
	int i;

	for (i = 0; i < 32; i++)
		if (v & (1u << i))
			r |= 0x80000000u >> i;
	return r;
}

static int popcount32(uint32_t v)
{
	int n = 0;

	for (; v; v &= v - 1)
		n++;
	return n;
}

/* An MRM from a mobile with bad blocks (bit n = block n; block 0, with the
 * link control, is good): hold it and ask for the bad ones with a REB. A short
 * one (3 blocks or fewer) is asked for again whole with a NACK (MIS: "Short
 * messages, comprising only a few blocks, are retransmitted in full"; the
 * Wavecom Mobitex-8000 description gives three blocks as the limit). */
void link_rx_mrm_bad(mobitex_t *mobitex, uint32_t man, uint8_t seq, int blocks, int bytes_last,
		     const int data[][20], uint32_t bad)
{
	mobitex_mobile_t *mo = mobile_get(mobitex, man, 1);
	int i, k;

	if (!mo)
		return;
	if (blocks > MOBITEX_MAX_BLOCKS)
		blocks = MOBITEX_MAX_BLOCKS;
	for (i = 0; i < blocks; i++)
		for (k = 0; k < MOBITEX_DATA_BYTES; k++)
			mo->ul_hold[i * MOBITEX_DATA_BYTES + k] = data[i][k];
	mo->ul_hold_blocks = blocks;
	mo->ul_hold_bytes_last = bytes_last;
	mo->ul_hold_seq = seq;
	mo->ul_hold_bad = bad & ((blocks >= 32) ? 0xFFFFFFFEu : ((1u << blocks) - 2));
	mo->ul_hold_tries = 0;
	mo->ul_due = (blocks <= 3) ? MOBITEX_FT_NACK : MOBITEX_FT_REB;
}

/* A RES from a mobile. With a held MRM and all its blocks good, the blocks
 * go into the held MRM in bitmap order; the repaired MRM is returned in out
 * (1). Otherwise 0, and a REB again or a NACK is due. */
int link_rx_res(mobitex_t *mobitex, uint32_t man, int blocks, const int data[][20], uint32_t bad,
		uint8_t *seq, int *mrm_blocks, int *bytes_last, int out[][20])
{
	mobitex_mobile_t *mo = mobile_get(mobitex, man, 0);
	int i, j, k;

	if (!mo || !mo->ul_hold_blocks) {
		LOGP_CHAN(DDSP, LOGL_INFO, "RES from MAN=%06X: no MRM of it is held.\n", man);
		return 0;
	}
	if (bad || blocks != 1 + popcount32(mo->ul_hold_bad)) {
		if (++mo->ul_hold_tries <= mobitex->link.max_atd_rep) {
			LOGP_CHAN(DDSP, LOGL_INFO, "RES from MAN=%06X: %s, REB again.\n", man,
				  bad ? "bad blocks" : "wrong block count");
			mo->ul_due = MOBITEX_FT_REB;
		} else {
			LOGP_CHAN(DDSP, LOGL_INFO, "RES from MAN=%06X: %s, NACK: the whole MRM again.\n", man,
				  bad ? "bad blocks" : "wrong block count");
			mo->ul_due = MOBITEX_FT_NACK;
		}
		return 0;
	}
	for (i = 0; i < mo->ul_hold_blocks; i++)
		for (k = 0; k < MOBITEX_DATA_BYTES; k++)
			out[i][k] = mo->ul_hold[i * MOBITEX_DATA_BYTES + k];
	for (i = 1, j = 1; i < mo->ul_hold_blocks; i++) {
		if (!(mo->ul_hold_bad & (1u << i)))
			continue;
		for (k = 0; k < MOBITEX_DATA_BYTES; k++)
			out[i][k] = data[j][k];
		j++;
	}
	*seq = mo->ul_hold_seq;
	*mrm_blocks = mo->ul_hold_blocks;
	*bytes_last = mo->ul_hold_bytes_last;
	LOGP_CHAN(DDSP, LOGL_INFO, "RES from MAN=%06X: MRM seq=%d repaired (%d blocks).\n",
		  man, mo->ul_hold_seq, j - 1);
	mo->ul_hold_blocks = 0;
	mo->ul_due = 0;
	return 1;
}

/* A good MRM from the mobile replaces what was held of an earlier one. */
static void link_ul_hold_clear(mobitex_mobile_t *mo)
{
	mo->ul_hold_blocks = 0;
	mo->ul_due = 0;
}

/* REB or NACK for a mobile's MRM: each makes it send at once. */
static int link_tx_ul_answer(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo;
	double frame_s = mobitex_frame_seconds(mobitex, 1);
	uint8_t blk[MOBITEX_DATA_BYTES];
	uint32_t map;

	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->ul_due)
			break;
	}
	if (!mo || !link_fits(mobitex, frame_s))
		return 0;
	if (!link_uplink_free(mobitex, mo, frame_s, mobitex_frame_seconds(mobitex, mo->ul_due == MOBITEX_FT_REB
				? 1 + popcount32(mo->ul_hold_bad) : mo->ul_hold_blocks)))
		return 0;
	memset(blk, 0, sizeof(blk));
	blk[0] = (mo->man >> 16) & 0xFF;
	blk[1] = (mo->man >> 8) & 0xFF;
	blk[2] = mo->man & 0xFF;
	blk[3] = mo->ul_due;
	blk[4] = mo->ul_hold_seq & 0x0F;
	blk[5] = 1;
	if (mo->ul_due == MOBITEX_FT_REB) {
		map = bitrev32(mo->ul_hold_bad);
		blk[6] = map >> 24;
		blk[7] = map >> 16;
		blk[8] = map >> 8;
		blk[9] = map;
		LOGP_CHAN(DDSP, LOGL_INFO, "Base: sending REB(seq=%d, blocks %08X) to MAN=%06X.\n",
			  mo->ul_hold_seq, map, mo->man);
		mobitex_tx_blocks(mobitex, blk, 1);
		link_reserve_for(mobitex, mo, frame_s, mobitex_frame_seconds(mobitex, 1 + popcount32(mo->ul_hold_bad)));
	} else {
		LOGP_CHAN(DDSP, LOGL_INFO, "Base: sending NACK(seq=%d) to MAN=%06X.\n", mo->ul_hold_seq, mo->man);
		mobitex_tx_blocks(mobitex, blk, 1);
		link_reserve_for(mobitex, mo, frame_s, mobitex_frame_seconds(mobitex, mo->ul_hold_blocks));
		mo->ul_hold_blocks = 0;
	}
	mo->ul_due = 0;
	return 1;
}

/* Is a downlink frame waiting that its mobile would take now, whatever the
 * uplink? Then the free cycle waits (mobitex_tx_idle_tick): an FRI keeps
 * the uplink for its cycle and every mobile's round trip, and FRIs after
 * every SVP would leave short frames, whose answers come soon, no gap. */
int link_downlink_waiting(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo;

	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->inactive || !mo->queue || mo->tx != LINK_IDLE || mobitex->link_grant_man == mo->man)
			continue;
		if (link_listens(mobitex, mo, mobitex_frame_seconds(mobitex,
				(6 + mo->queue->len + MOBITEX_DATA_BYTES - 1) / MOBITEX_DATA_BYTES)))
			return 1;
	}
	return 0;
}

/* Is a selective repeat open at any mobile (it would end at a group message)? */
static int link_repair_open(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo;

	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (mo->dl_reb)
			return 1;
	}
	return 0;
}

/* We owe a mobile the ACK for its MRM (with its seq): one per mobile, as a
 * mobile has one MRM outstanding at a time (a later one replaces it). */
void link_ack(mobitex_t *mobitex, uint32_t man, uint8_t seq)
{
	mobitex_mobile_t *mo = mobile_get(mobitex, man, 1);

	if (!mo)
		return;
	mo->ack_due = 1;
	mo->ack_seq = seq;
}

/* Send an owed ACK; it makes the mobile send nothing. */
static int link_tx_ack(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo;

	if (!link_fits(mobitex, mobitex_frame_seconds(mobitex, 1)))
		return 0;
	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (!mo->ack_due)
			continue;
		mo->ack_due = 0;
		LOGP_CHAN(DDSP, LOGL_INFO, "Base: sending ACK(seq=%d) to MAN=%06X\n", mo->ack_seq, mo->man);
		mobitex_tx_response_now(mobitex, MOBITEX_FT_ACK, mo->man, mo->ack_seq);
		return 1;
	}
	return 0;
}

/* The next frame of the link layer into the empty TX buffer, if one may go
 * now. Returns 1 if a frame was sent. */
int link_tx(mobitex_t *mobitex, int fri_due)
{
	/* ACKs first: the mobile repeats its MRM after one or two FRIs
	 * without one */
	if (link_tx_ack(mobitex))
		return 1;
	/* then a mobile's MRM to repair: it waits with its blocks */
	if (link_tx_ul_answer(mobitex))
		return 1;
	/* then the access requests of the last free cycle: a mobile repeats
	 * its ABD at every FRI that comes without its ATD (MAX_REP MOB) */
	if (link_tx_grant(mobitex))
		return 1;
	/* an FRI that has waited --fri-interval for the downlink goes first */
	if (fri_due && mobitex->link_now - mobitex->link_last_fri >= mobitex->tx_fri_interval)
		return 0;
	return link_tx_downlink(mobitex);
}

/* Uplink MRM duplicate check (MIS: a message with the same seq as the one
 * immediately before is deleted): 15 (unnumbered) is always new; the last
 * seq again with the same bytes, within LINK_DUP_WINDOW, is a repeat (our
 * ACK or ATD made it send again). Seq 0 too: the Palm sends 0 on its first
 * MRM after a reset and repeats it with 0, so a repeat of 0 is a repeat;
 * a new 0 after a reset has other bytes or comes later. The same seq with
 * other bytes (a reset, a GMAN used again) is new. Returns 1 when new. */
#define LINK_DUP_WINDOW 30.0
int link_rx_seq_new(mobitex_t *mobitex, uint32_t man, uint8_t seq, const uint8_t *data, int len)
{
	mobitex_mobile_t *mo = mobile_get(mobitex, man, 1);
	uint32_t sum = 2166136261u;
	int i;

	for (i = 0; i < len; i++)
		sum = (sum ^ data[i]) * 16777619u;
	if (seq == 15 || !mo)
		return 1;
	if (mo->ul_used && seq == mo->ul_seq && sum == mo->ul_sum
	 && mobitex->link_now - mo->ul_time < LINK_DUP_WINDOW)
		return 0;
	mo->ul_used = 1;
	mo->ul_seq = seq;
	mo->ul_sum = sum;
	mo->ul_time = mobitex->link_now;
	return 1;
}

/* The next mobile to poll with SVP5 (round robin), or 0: inactivated by
 * the network after failed deliveries, for at most <SVP5> TIMEOUT. */
uint32_t link_svp5_target(mobitex_t *mobitex)
{
	static uint32_t last;
	mobitex_mobile_t *mo, *next = NULL, *first = NULL;

	for (mo = mobitex->mobiles; mo; mo = mo->next) {
		if (!mo->inactive || !mo->polled)
			continue;
		if (mobitex->link_now - mo->inactive_at > mobitex->link.svp5_timeout) {
			LOGP_CHAN(DDSP, LOGL_NOTICE, "MAN=%06X: SVP5 TIMEOUT, no longer polled.\n", mo->man);
			mo->polled = 0;
			continue;
		}
		if (!first || mo->man < first->man)
			first = mo;
		if (mo->man > last && (!next || mo->man < next->man))
			next = mo;
	}
	if (!next)
		next = first;
	if (!next)
		return 0;
	last = next->man;
	return next->man;
}

void link_destroy(mobitex_t *mobitex)
{
	mobitex_mobile_t *mo;
	mobitex_mrm_t *m;

	while ((mo = mobitex->mobiles)) {
		mobitex->mobiles = mo->next;
		while ((m = fifo_take(&mo->queue)))
			free(m);
		while ((m = fifo_take(&mo->mailbox)))
			free(m);
		free(mo);
	}
}
