/* The messages a pager system has to send, on the control socket:
 *   <network>            the action "page" and others of the program
 *   <network>/queue      how many wait and were sent
 *   <network>/queue/<n>  a message, with the action "cancel"
 * and the event "received" of <network> for each message its receiver decodes, with the events of the program.
 * A program with several transmitters has a queue of its own (pages_t) for each of them.
 */

#ifndef _LIBCONTROL_PAGES_H
#define _LIBCONTROL_PAGES_H

#include "control.h"

enum page_state {
	PAGE_WAITING,
	PAGE_SENDING,
	PAGE_NO_CARRIER,	/* the transmitter is off and the message does not turn it on */
};

/* The argument "priority" of the action "page", the same words in every system */
enum page_priority {
	PAGE_PRIORITY_DEFAULT,
	PAGE_PRIORITY_LOW,
	PAGE_PRIORITY_NORMAL,
	PAGE_PRIORITY_HIGH,
};
extern const char *const page_priority_names[];
/* The value of such a word (1: high, 0: one of the others), -1: it is none of them */
int page_priority_is_high(const char *word);

/* The result of an action that puts a message into the queue */
extern const control_field_t page_result[];

typedef struct page_info {
	char	address[40], type[16];
	int	state;			/* enum page_state */
	int	sent, repeat;		/* transmissions done, and planned after the first one */
	double	due_at;			/* the moment it may be sent, s since 1970 as get_time(); 0: at once */
	double	due;			/* a system that counts its own time (counts_due): s until it may be sent, 0: at once */
	double	queued_at;		/* the moment it was given, filled in by pages.c */
	const char *text;		/* filled in by pages.c, NULL: none */
} page_info_t;

/* Part of the program's message, all fields zero at first */
typedef struct page {
	int			id;		/* > 0 in the queue */
	int			offered;
	int			held;		/* in the list of its queue of messages that wait for a free place on the socket */
	struct page		*held_next, *held_prev;
	struct pages		*in;		/* its queue */
	void			*msg;
	double			queued_at;	/* s since 1970 */
	double			due_at;		/* the last moment the system gave, 0: none */
	char			*text;		/* UTF-8, NULL: none or not known */
	control_component_t	c;
	char			path[56];
} page_t;

typedef struct pages_ops {
	const control_action_t	*actions;	/* of the program: "page" ... */
	void	(*open)(void);			/* pages_open() calls it first, to complete the tables; NULL: nothing to do */
	void	(*get)(const void *msg, page_info_t *info);
	/* take the message out of the queue, which calls pages_remove(); 0 or -errno with the reason in why */
	int	(*cancel)(void *msg, char *why, size_t len);
	/* settings of the queue, as those of a component (control.h); NULL: none */
	const setting_t		*settings;
	size_t			cfg_size;
	void	(*get_cfg)(void *obj, void *cfg);
	int	(*apply)(void *obj, const void *cfg, char *why, size_t len);
	const control_option_t	*options;
	/* events of the program beside "received", told with pages_event(); NULL: none */
	const control_event_t	*events;
	/* the system sends by a time of its own (frames, network time): get() fills in due, not due_at */
	int			counts_due;
} pages_ops_t;

typedef struct pages {
	const pages_ops_t	*ops;		/* NULL: not on the socket */
	char			path[40];
	control_component_t	c;
	int			last_id, offered;
	int			waiting;
	unsigned long		taken, sent, cancelled;
	/* messages over the limit of the socket, oldest first; each is offered when a place is free */
	struct page		*held_head, *held_tail;
} pages_t;

/* All of these run in the main loop. Without pages_open() messages only get their number. */
int pages_open(const char *network, const pages_ops_t *ops);
int pages_add(page_t *page, void *msg);		/* returns the number of the message */
/* The text of a message that was added, UTF-8 as it was given; len: its bytes, -1: all. It is copied, up to a NUL. */
void pages_text(page_t *page, const char *text, int len);
/* The message is now another structure: it keeps its number, time and text */
void pages_move(page_t *to, page_t *from, void *msg);
void pages_sent(page_t *page);			/* one transmission is done */
void pages_remove(page_t *page);
void pages_close(void);

typedef struct page_received {
	const char	*channel, *address, *type;
	const char	*text;			/* UTF-8, NULL: none */
	int		whole;			/* 0: a part of a long message, or its end is missing */
	int		corrected, lost;	/* codewords, -1: not known */
	const char	*details;		/* of the system, as in its log, NULL: none */
} page_received_t;

void pages_received(const page_received_t *received);
/* Tell an event of the program; data: the struct that its fields describe */
void pages_event(const char *name, const void *data);

/* The same for one of several queues, all fields zero at first; it is offered as "<parent>/queue",
 * the actions of ops are not used */
int pages_queue_open(pages_t *pages, const char *parent, const pages_ops_t *ops);
int pages_queue_add(pages_t *pages, page_t *page, void *msg);
void pages_queue_close(pages_t *pages);

#endif /* _LIBCONTROL_PAGES_H */
