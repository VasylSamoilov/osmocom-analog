/* The connection to one program */

#ifndef _OSMOCONSOLE_LINK_H
#define _OSMOCONSOLE_LINK_H

#include <poll.h>
#include <time.h>
#include "../libconsole/buffer.h"
#include "../libconsole/lines.h"
#include "../libcontrol/json.h"
#include "model.h"

#define LINK_LATE	5.0		/* a program that has not answered for so long is marked (s) */
#define LINK_ADDR_MAX	256		/* bytes of an address */

/* What a request was made for */
enum ask {
	ASK_SUBSCRIPTION,		/* only a refusal would matter */
	ASK_HELLO,
	ASK_LIST,			/* of all components */
	ASK_DESCRIPTION,		/* list of one component */
	ASK_HISTORY,
	ASK_VALUES,			/* get */
	ASK_USER,			/* the user waits for the answer */
};

typedef struct question {
	long		id;
	enum ask	ask;
	double		since;
	char		*addr;
} question_t;

/* A subscription: a path or one value, told at most once in so many seconds */
typedef struct want {
	char	addr[LINK_ADDR_MAX];
	double	every;
} want_t;

typedef struct wants {
	want_t	*list;
	int	count, size;
} wants_t;

typedef struct link {
	char		*name;		/* the name of its socket, or tcp:<address>:<port> */
	int		tcp;
	int		sock;		/* -1: not connected */
	int		connecting;
	int		ready;		/* hello was answered */
	int		late;		/* it does not answer */
	int		more;		/* lines are here that were not read yet */
	int		closing;	/* the program has told why it ends the connection: reason */
	double		retry_at;	/* TCP: when to connect again (s, monotonic clock) */
	char		reason[200];	/* why it is not connected */
	lines_t		lines;
	buffer_t	out;
	question_t	*questions;	/* without their answer */
	int		question_count, question_size;
	long		last_id;
	wants_t		held;
	unsigned long	held_for;	/* what they were chosen for, 0: nothing yet */
	doc_t		hello;
	model_t		model;
} link_t;

/* Told of what the user has to know. answer: the one to a request with ASK_USER, NULL: the connection has ended */
typedef void (*link_told_t)(void *arg, link_t *link, long id, const json_node_t *answer);

/* The clock of retry_at and since (s) */
double link_time(void);
/* The second of the clock. time() tells the one before for some ms after it has begun. */
time_t link_second(void);

link_t *link_new(const char *name, int tcp);
void link_free(link_t *link);
/* Connect and ask for hello. 0 or -errno */
int link_open(link_t *link, const char *dir);
void link_close(link_t *link, const char *reason);

/* What poll() waits for */
short link_poll_events(const link_t *link);
/* Read and send what poll() has found, also with 0 when link->more is set. Returns 1 when something has changed */
int link_serve(link_t *link, int revents, link_told_t told, void *arg);

/* Send a request; it is one JSON object in a line, without an id. addr: kept for the answer. Its number, or -1: the
 * program does not take it */
long link_ask(link_t *link, enum ask ask, const char *addr, const json_out_t *request);
/* Send {"op":<op>,"addr":<addr>} */
long link_ask_simple(link_t *link, enum ask ask, const char *op, const char *addr);
/* Look for questions without an answer. Returns 1 when link->late has changed */
int link_check(link_t *link);

/* Add to a list of subscriptions. All of a program, "", comes first. */
void wants_add(wants_t *wants, double every, const char *path, const char *name);
void wants_free(wants_t *wants);
/* Hold these subscriptions and no others. With the one for all of the program its list and its events are asked for
 * too, as they may have changed since. */
void link_want(link_t *link, const wants_t *wants);

#endif /* _OSMOCONSOLE_LINK_H */
