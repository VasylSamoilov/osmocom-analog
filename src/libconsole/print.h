/* The answers and events of a program as text for people */

#ifndef _LIBCONSOLE_PRINT_H
#define _LIBCONSOLE_PRINT_H

#include <stdio.h>
#include "../libcontrol/json.h"

typedef struct print {
	FILE	*out;			/* what was asked for */
	FILE	*notes;			/* refusals and notices */
	void	(*text)(FILE *to, const char *text);	/* writes a text that comes from the program */
} print_t;

/* The text of a member of an object, "" when it has none */
const char *text_of(const json_node_t *object, const char *key);
/* The samples of this stream go to the program */
int is_to_program(const json_node_t *stream);
/* A moment (seconds since 1970) as local date and time with ms, "-" if it is no number. Valid until the next call */
const char *moment_text(const char *seconds);

void print_value(const print_t *to, const json_node_t *value);
/* What has happened: the time, the address and the values */
void print_happened(const print_t *to, const json_node_t *event);
/* 0, or 1: the program has refused */
int print_answer(const print_t *to, const json_node_t *answer);

#endif /* _LIBCONSOLE_PRINT_H */
