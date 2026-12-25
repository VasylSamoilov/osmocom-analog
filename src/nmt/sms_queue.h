/* Short messages to phones (NMT Doc 450-1 Annex 24): each waits here until the phone has taken it, one
 * at a time for each phone. On the control socket: "nmt/sms" and below it the queue. */

#ifndef NMT_SMS_QUEUE_H
#define NMT_SMS_QUEUE_H

#include <osmocom/core/timer.h>
#include "../libcontrol/pages.h"

#define NMT_SMS_KEEP		86400.0	/* s, default of the control socket */
#define NMT_SMS_INTERVAL	60.0	/* s */

struct transaction;

typedef struct nmt_sms {
	struct nmt_sms		*next;
	page_t			page;
	char			to[8];		/* country digit and number */
	char			from[33];
	enum number_type	from_type;
	char			text[256];	/* codes of the alphabet, also 0x00 */
	int			len;
	double			interval;	/* s until the next try */
	double			expires, due;	/* monotonic clock (s) */
	double			due_at;		/* due as a time of day, s since 1970 */
	int			tries;
	int			reported;	/* the phone has answered: delivered or refused with a cause */
	int			delivered;
	uint8_t			cause;		/* RP cause of the phone */
	int			memory_full;
	struct transaction	*trans;		/* it is being delivered */
	struct osmo_timer_list	timer;
} nmt_sms_t;

/* Take a message: at least one try, and then again until it is older than keep (s).
 * With keep 0 it is refused if the first try is not possible now.
 * The number of the message, or -errno with the reason in why */
int nmt_sms_add(const char *to, const char *from, enum number_type from_type, const char *text, int len, const char *shown,
		double keep, double interval, char *why, size_t size);
/* The codes of a text in UTF-8 and <0xNN>: their number. A character without a code is '?' and logged,
 * or with strict refused: -EINVAL with the reason in why */
int nmt_sms_encode(const char *message, char *text, int size, int strict, char *why, size_t len);
/* The phone's report, and the end of its transaction */
void nmt_sms_report(nmt_sms_t *sms, int error, uint8_t cause);
void nmt_sms_ended(nmt_sms_t *sms);
/* The phone is on, or has memory again: what waits for it is sent soon */
void nmt_sms_heard(const char *number, int memory_available);
/* A message from a phone, for the control socket */
void nmt_sms_received(const char *from, const char *to, const char *text);

int nmt_sms_control_add(void);
/* Forget all messages */
void nmt_sms_close(void);

/* nmt.c: call the phone to deliver the message; 0 or the negative cause (libmobile/cause.h) */
int nmt_sms_page(nmt_sms_t *sms);

#endif /* NMT_SMS_QUEUE_H */
