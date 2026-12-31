/* The keys of a terminal, read from the bytes that it sends */

#ifndef _LIBCONSOLE_KEYS_H
#define _LIBCONSOLE_KEYS_H

#include <stddef.h>

#define KEYS_BUFFER	256		/* bytes that wait to be read as keys */
#define KEYS_ESC_MS	50		/* an Esc that nothing follows for so long is the key */
#define KEYS_PASTE_MS	1000		/* a paste that has no end is over after so long without a byte */

enum key {
	KEY_NONE,			/* nothing yet */
	KEY_CHAR,			/* a character, see text */
	KEY_PASTED,			/* a character of a paste */
	KEY_UP, KEY_DOWN, KEY_LEFT, KEY_RIGHT, KEY_PAGE_UP, KEY_PAGE_DOWN, KEY_HOME, KEY_END,
	KEY_TAB, KEY_BACK_TAB, KEY_ENTER, KEY_ESC, KEY_BACKSPACE, KEY_DELETE,
	KEY_REDRAW,			/* Ctrl-L */
	KEY_QUIT,			/* Ctrl-C */
	KEY_SUSPEND,			/* Ctrl-Z */
};

typedef struct keys {
	char	bytes[KEYS_BUFFER];
	size_t	len;
	int	pasting;		/* between the marks of a paste */
	int	after_cr;		/* the last pasted byte was a carriage return */
	char	text[5];		/* KEY_CHAR and KEY_PASTED: the character as UTF-8; a pasted end of line is "\n" */
} keys_t;

/* Room for bytes that are read from the terminal; keys_next() empties it */
size_t keys_room(const keys_t *keys);
void keys_add(keys_t *keys, const char *bytes, size_t len);
/* The next key, KEY_NONE: there is none, or its bytes are not complete. timed_out: no byte has come for the time of
 * keys_wait(), so what is there is complete */
enum key keys_next(keys_t *keys, int timed_out);
/* After KEY_NONE: how long to wait for more bytes (ms), -1: any time */
int keys_wait(const keys_t *keys);

#endif /* _LIBCONSOLE_KEYS_H */
