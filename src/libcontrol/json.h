/* JSON (RFC 8259) for the control socket: a reader for one text and a writer */

#ifndef _CONTROL_JSON_H
#define _CONTROL_JSON_H

#include <stddef.h>

enum json_type {
	JSON_NULL,
	JSON_BOOL,		/* text is "true" or "false" */
	JSON_NUMBER,		/* text is the number as written */
	JSON_STRING,		/* text is the string, UTF-8 */
	JSON_OBJECT,		/* child is the first member */
	JSON_ARRAY,		/* child is the first element */
};

typedef struct json_node {
	enum json_type		type;
	const char		*key;		/* name of a member of an object, else NULL */
	const char		*text;
	struct json_node	*child, *next;
} json_node_t;

#define JSON_MAX_DEPTH	8

/* The nodes a text can have at most, one for each value */
size_t json_count_nodes(const char *text);
/* Read a text into the caller's nodes; the first one is the whole text. The text is changed and
 * must stay as long as the nodes are used.
 * 0, -EINVAL (no JSON, or a string with a NUL character), -E2BIG (too many nodes or too deep) */
int json_parse(json_node_t *nodes, size_t max_nodes, char *text);
/* The member of an object with this name, or NULL */
const json_node_t *json_get(const json_node_t *object, const char *key);
/* The text of the string member with this name, or NULL */
const char *json_get_string(const json_node_t *object, const char *key);

/* A text being written; the buffer grows. Start with all fields zero. */
typedef struct json_out {
	char	*text;			/* always terminated, NULL until something is written */
	size_t	len, size;
	int	nomem;			/* memory was refused: the text is not usable */
} json_out_t;

/* Each writes one value; key is its name in an object, NULL in an array or at the top */
void json_open(json_out_t *out, const char *key, char bracket);	/* '{' or '[' */
void json_close(json_out_t *out, char bracket);			/* '}' or ']' */
/* bytes that are no UTF-8 become U+FFFD; a NULL text is written as null */
void json_string(json_out_t *out, const char *key, const char *text);
void json_number(json_out_t *out, const char *key, double value);	/* null if not finite */
void json_integer(json_out_t *out, const char *key, long long value);
void json_bool(json_out_t *out, const char *key, int value);
/* A value that is JSON already */
void json_text(json_out_t *out, const char *key, const char *value);
/* Put a value at the end of a list that is kept as text ("" at first, then "[...]").
 * 0, or -ENOSPC: there is no place for it, the list stays as it was */
int json_list_add(char *list, size_t size, const json_out_t *item);
/* A value that was read, written again */
void json_copy(json_out_t *out, const char *key, const json_node_t *node);
/* The end of a line */
void json_newline(json_out_t *out);
void json_reset(json_out_t *out);	/* empty, the memory is kept */
void json_free(json_out_t *out);

#endif /* _CONTROL_JSON_H */
