/* What a component has, as rows of a list: settings, status, actions, streams, events, and what has happened */

#ifndef _OSMOCONSOLE_ITEMS_H
#define _OSMOCONSOLE_ITEMS_H

#include "model.h"
#include "show.h"

enum item_kind { ITEM_SETTING, ITEM_STATUS, ITEM_ACTION, ITEM_STREAM, ITEM_EVENT, ITEM_HAPPENED };

typedef struct item {
	enum item_kind		kind;
	const json_node_t	*meta;		/* what list tells of it */
	const char		*name;
	const happening_t	*event;		/* ITEM_HAPPENED */
	char			key[80];	/* tells it from the others of the component, also later */
} item_t;

/* 1 if a text contains the filter, in capitals or not; an empty filter is in all */
int items_match(const char *text, const char *filter);
/* 1 if the component or one of its items has the filter in its name */
int items_component_matches(const component_t *component, const char *filter);
/* The items that match, or all when the path of the component matches. Their number; the list is freed by the caller */
int items_list(const model_t *model, const component_t *component, const char *filter, item_t **list);

/* "Setting", "Status" ... */
const char *items_kind_name(enum item_kind kind);
/* 1: a setting that counts only at the start of the program */
int items_read_only(const item_t *item);
/* The value of the item, or what stands in its place */
void items_value(words_t *out, const component_t *component, const item_t *item);
/* What it is, in a few words */
void items_about(words_t *out, const item_t *item);
/* Its type and range, its arguments or its values */
void items_details(words_t *out, const item_t *item);

#endif /* _OSMOCONSOLE_ITEMS_H */
