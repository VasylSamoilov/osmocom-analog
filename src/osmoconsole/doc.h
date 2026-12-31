/* A JSON value with memory of its own */

#ifndef _OSMOCONSOLE_DOC_H
#define _OSMOCONSOLE_DOC_H

#include "../libcontrol/json.h"

typedef struct doc {
	char		*text;
	json_node_t	*nodes;		/* the first one is the value, NULL: there is none */
	size_t		bytes;		/* of memory */
} doc_t;

/* Keep a value that was read. 0 or -ENOMEM: the one before stays */
int doc_copy(doc_t *doc, const json_node_t *value);
/* Read a text; its memory belongs to doc from now on, whatever is returned. 0 or a negative value: it is no JSON,
 * doc is empty then */
int doc_read(doc_t *doc, char *text);
void doc_free(doc_t *doc);

#endif /* _OSMOCONSOLE_DOC_H */
