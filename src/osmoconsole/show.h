/* Values of a program in words for people. The texts still have to be made harmless when they are drawn. */

#ifndef _OSMOCONSOLE_SHOW_H
#define _OSMOCONSOLE_SHOW_H

#include <stddef.h>
#include "../libcontrol/json.h"

/* A text that is written into fixed memory; what does not fit is left out. Start with len 0. */
typedef struct words {
	char	*text;
	size_t	size, len;
} words_t;

void words_add(words_t *words, const char *text);
/* The same with a separator before it, unless it is the first */
void words_join(words_t *words, const char *separator, const char *text);

/* A value by what list tells of it (meta, NULL: nothing), with its unit. "-": not known */
void show_value(words_t *out, const json_node_t *value, const json_node_t *meta);
/* The same without unit or rounding, as it can be typed again. */
void show_plain(words_t *out, const json_node_t *value);
/* A frequency in Hz as MHz with the digits that matter */
void show_mhz(words_t *out, double hz);
/* A moment in seconds since 1970 as local time: the time of a moment of today, else with the date */
void show_moment(words_t *out, double moment);
/* The type, range, choices, default and so on of a setting, an argument or a status */
void show_meta(words_t *out, const json_node_t *meta);

#endif /* _OSMOCONSOLE_SHOW_H */
