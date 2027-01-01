/* Lists of components and events, several of them on a page (app.h) */

#ifndef _OSMOCONSOLE_LISTS_H
#define _OSMOCONSOLE_LISTS_H

#include <stdio.h>
#include "../libconsole/layout.h"
#include "../libconsole/screen.h"
#include "model.h"
#include "show.h"

#define LIST_KEY	40		/* bytes of a key */

typedef struct list {
	const component_t	**components;	/* or */
	const happening_t	**events;
	char			(*keys)[LIST_KEY];	/* tells a row from the others, also later */
	int			count;
} list_t;

/* The chosen row of a list */
typedef struct chosen {
	char	key[LIST_KEY];
	int	at;
} chosen_t;

/* The components <parent>/<name> that take accepts by this name (NULL: all); the key is the name */
void list_children(list_t *list, const model_t *model, const char *parent, int (*take)(const char *name));
/* The events that take accepts, the newest first; the key is the number */
void list_events(list_t *list, const model_t *model, int (*take)(const happening_t *event, const void *arg), const void *arg);
void list_free(list_t *list);
/* The place of the chosen row, -1: the list is empty. follow: at the top, the first row stays chosen, not its key */
int list_choose(const list_t *list, chosen_t *chosen, int follow);
/* Move the choice. 1: it was a key for it */
int list_key(const list_t *list, chosen_t *chosen, enum key key, int page_rows);

/* A part of the screen */
typedef struct place {
	int	row, col, rows, cols;
} place_t;

/* Title and names of the columns, which get their places; the rows begin below. Returns how many there are */
int list_heads(screen_t *screen, const place_t *place, int active, const char *title, column_t *columns, int count);
/* Row number index below the names of the columns */
void list_row(screen_t *screen, const place_t *place, int index, const column_t *columns, int count, const char *const *texts, int chosen, int active);
/* A text in place of the first row */
void list_none(screen_t *screen, const place_t *place, const char *text);

/* A status as it is shown, "-": unknown or empty */
void list_add_status(words_t *out, const component_t *component, const char *name);
/* A moment; none: said when it is unknown */
void list_add_moment(words_t *out, const component_t *component, const char *name, const char *none);
/* The time since then, as minutes and seconds */
void list_add_since(words_t *out, const component_t *component, const char *name);

/* A line "<name>: <value>"; item tells of the value, NULL: nothing does */
void list_put_value(FILE *to, const char *name, const json_node_t *value, const json_node_t *item);
/* Such a line for each value of a component, or of an event */
void list_put_component(FILE *to, const component_t *component);
void list_put_event(FILE *to, const model_t *model, const happening_t *event);
/* The values of an event in one line; those that are unknown or empty are left out */
void list_add_event(words_t *out, const model_t *model, const happening_t *event);
/* What tells of a value of an event, NULL: nothing does */
const json_node_t *list_event_item(const model_t *model, const happening_t *event, const char *name);

#endif /* _OSMOCONSOLE_LISTS_H */
