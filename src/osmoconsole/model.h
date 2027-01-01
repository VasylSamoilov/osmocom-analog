/* What is known of a program: its components with their values, and what has happened */

#ifndef _OSMOCONSOLE_MODEL_H
#define _OSMOCONSOLE_MODEL_H

#include <stddef.h>
#include "doc.h"

#define MODEL_EVENTS_MAX	1000		/* events of a program that are kept */
#define MODEL_EVENT_BYTES	(1 << 20)	/* their values together */

typedef struct value {
	char	*name;
	doc_t	doc;
} value_t;

typedef struct component {
	char	*path;
	doc_t	about;			/* what list tells of it, without nodes: not known yet */
	int	asked;			/* list was asked for it */
	int	listed;			/* it was in the list that is read now */
	value_t	*values;		/* in the order in which they came */
	int	count, size;
} component_t;

typedef struct happening {
	unsigned long	number;		/* of the program, counted up */
	double		time;		/* seconds since 1970 */
	char		*addr;
	doc_t		values;
} happening_t;

typedef struct model {
	component_t	**components;	/* sorted by path_compare() */
	int		count, size;
	happening_t	*events;	/* sorted by number */
	int		event_count, event_size;
	size_t		event_bytes;
	unsigned	shape;		/* changes when a component comes, goes or is described */
} model_t;

/* Compare two paths part by part, numbers in them by their value */
int path_compare(const char *a, const char *b);
/* 1 if path is addr or below it; "" is above all */
int path_below(const char *path, const char *addr);
/* Divide "<path>.<name>". Returns the name, NULL: the address has none; path_len: the bytes of the path */
const char *path_split(const char *addr, size_t *path_len);

void model_free(model_t *model);
/* Take a line of the program that is no answer: snapshot, changed, added, removed, happened. 1: something differs */
int model_take_event(model_t *model, const json_node_t *message);
/* Take the answer to list. whole: it was asked for all, so what is not in it is gone */
void model_take_list(model_t *model, const json_node_t *answer, int whole);
/* Take the answer to get for a path */
void model_take_values(model_t *model, const char *path, const json_node_t *answer);
/* Take the answer to history */
void model_take_history(model_t *model, const json_node_t *answer);
/* Take one value, the answer to set */
void model_take_value(model_t *model, const char *addr, const json_node_t *value);

/* The component at this path, or NULL */
component_t *model_find(const model_t *model, const char *path);
/* The value of a setting or a status, NULL: not told so far */
const json_node_t *component_value(const component_t *component, const char *name);
const json_node_t *model_value(const model_t *model, const char *path, const char *name);
/* The first item of one kind ("settings", "status" ...) of a component, the others follow by ->next, or NULL */
const json_node_t *component_items(const component_t *component, const char *kind);
/* The item of one kind with this name, or NULL */
const json_node_t *component_item(const component_t *component, const char *kind, const char *name);
/* The number of the newest event, 0: none */
unsigned long model_last_event(const model_t *model);

#endif /* _OSMOCONSOLE_MODEL_H */
