/* The radios that were picked and set up on the pages of osmo-web, and the options they stand for */

#ifndef _OSMOCONSOLE_RADIOS_H
#define _OSMOCONSOLE_RADIOS_H

#include "../libconsole/child.h"
#include "doc.h"

/* The arguments of a program */
typedef struct args {
	char	*list[CHILD_ARGS_MAX + 1];	/* ends with NULL */
	int	count;
	int	failed;				/* too many, or no memory: not usable */
} args_t;

void args_add(args_t *args, const char *text);
/* An option with its value, unless the value is empty but for blanks around it */
void args_option(args_t *args, const char *name, const char *value);
void args_free(args_t *args);

/* Read the file that osmo-web keeps, {"radios":[{...},...]}. 0, also when there is none; -errno when it cannot be
 * read or has another form. It is never written here. */
int radios_load(doc_t *doc, const char *path);
/* The radio at this place, or NULL */
const json_node_t *radios_at(const doc_t *doc, int index);
/* 1 if the radio is used for this direction, "rx" or "tx" */
int radio_has(const json_node_t *radio, const char *side);
/* 1 if it receives or transmits, one at a time */
int radio_is_half(const json_node_t *radio);
/* Add the options for a program that receives with rx and sends with tx: the same radio, two, or NULL for a
 * direction that is not used. rx_clock: the antenna of the receiver is named also for a program that only sends,
 * as it takes its time from the receive stream. */
void radio_args(args_t *args, const json_node_t *rx, const json_node_t *tx, int rx_clock);

#endif /* _OSMOCONSOLE_RADIOS_H */
