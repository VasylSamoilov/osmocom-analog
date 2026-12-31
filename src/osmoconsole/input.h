/* A line of text that is typed */

#ifndef _OSMOCONSOLE_INPUT_H
#define _OSMOCONSOLE_INPUT_H

#include "../libconsole/keys.h"
#include "../libconsole/screen.h"

#define INPUT_MAX	8192		/* bytes, with the end */

typedef struct input {
	char	*text;			/* NULL: empty */
	size_t	len, at;		/* bytes; at: the cursor */
} input_t;

void input_set(input_t *input, const char *text);
const char *input_text(const input_t *input);
void input_free(input_t *input);
/* 1: the key belongs to the line. text: of a character, as in keys_t */
int input_key(input_t *input, enum key key, const char *text);
/* Take away the line ends at the end of the text, as a paste brings them */
void input_trim(input_t *input);
/* Draw the part of the line around the cursor; focused: with the cursor of the terminal */
void input_draw(const input_t *input, screen_t *screen, int row, int col, int width, int look, int focused);

#endif /* _OSMOCONSOLE_INPUT_H */
