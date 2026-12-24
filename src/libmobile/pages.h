/* The messages a pager system has to send, on the control socket:
 *   <network>            the action "page" and others of the program
 *   <network>/queue      how many wait and were sent
 *   <network>/queue/<n>  a message, with the action "cancel"
 */

#ifndef _LIBMOBILE_PAGES_H
#define _LIBMOBILE_PAGES_H

#include "../libcontrol/control.h"

enum page_state {
	PAGE_WAITING,
	PAGE_SENDING,
};

typedef struct page_info {
	char	address[40], type[16];
	int	state;			/* enum page_state */
	int	sent, repeat;		/* transmissions done, and planned after the first one */
	double	due;			/* s until it may be sent, 0: at once */
	double	waiting;		/* s since it was given, filled in by pages.c */
} page_info_t;

/* Part of the program's message, all fields zero at first */
typedef struct page {
	int			id;		/* > 0 in the queue */
	int			offered;
	void			*msg;
	double			added;
	control_component_t	c;
	char			path[56];
} page_t;

typedef struct pages_ops {
	const control_action_t	*actions;	/* of the program: "page" ... */
	void	(*get)(const void *msg, page_info_t *info);
	/* take the message out of the queue, which calls pages_remove(); 0 or -errno with the reason in why */
	int	(*cancel)(void *msg, char *why, size_t len);
} pages_ops_t;

/* All of these run in the main loop. Without pages_open() messages only get their number. */
int pages_open(const char *network, const pages_ops_t *ops);
int pages_add(page_t *page, void *msg);		/* returns the number of the message */
/* The message is now another structure: it keeps its number and time */
void pages_move(page_t *to, page_t *from, void *msg);
void pages_sent(page_t *page);			/* one transmission is done */
void pages_remove(page_t *page);
void pages_close(void);

#endif /* _LIBMOBILE_PAGES_H */
