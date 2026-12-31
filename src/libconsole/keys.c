/* The keys of a terminal, read from the bytes that it sends (keys.h) */

#include <string.h>
#include "keys.h"
#include "text.h"

#define ESC		0x1b
#define CTRL(letter)	((letter) & 0x1f)
#define DEL		0x7f
#define SEQUENCE_MAX	32		/* bytes; a longer one is dropped */
#define NUMBER_MAX	1000		/* above all parameters that mean something */
#define PASTE_BEGIN	200		/* the parameters of the marks of a paste */
#define PASTE_END	201

size_t keys_room(const keys_t *keys)
{
	return sizeof(keys->bytes) - keys->len;
}

void keys_add(keys_t *keys, const char *bytes, size_t len)
{
	if (len > keys_room(keys))
		len = keys_room(keys);
	memcpy(keys->bytes + keys->len, bytes, len);
	keys->len += len;
}

static void drop(keys_t *keys, size_t len)
{
	keys->len -= len;
	memmove(keys->bytes, keys->bytes + len, keys->len);
}

/* The keys that end with a letter, behind ESC [ or ESC O */
static enum key letter_key(char letter)
{
	switch (letter) {
	case 'A': return KEY_UP;
	case 'B': return KEY_DOWN;
	case 'C': return KEY_RIGHT;
	case 'D': return KEY_LEFT;
	case 'H': return KEY_HOME;
	case 'F': return KEY_END;
	case 'Z': return KEY_BACK_TAB;
	default: return KEY_NONE;
	}
}

/* The keys with a number and '~' */
static enum key number_key(int number)
{
	switch (number) {
	case 1:
	case 7: return KEY_HOME;
	case 4:
	case 8: return KEY_END;
	case 3: return KEY_DELETE;
	case 5: return KEY_PAGE_UP;
	case 6: return KEY_PAGE_DOWN;
	default: return KEY_NONE;
	}
}

/* The length of the sequence ESC [ parameters letter, or ESC O letter; 0: not complete, -1: it is none */
static int sequence_length(const keys_t *keys)
{
	size_t i = 2;

	if (keys->len < 2)
		return 0;
	if (keys->bytes[1] == 'O')
		return (keys->len > 2) ? 3 : 0;
	if (keys->bytes[1] != '[')
		return -1;
	while (i < keys->len && keys->bytes[i] >= 0x20 && keys->bytes[i] < 0x40)
		i++;
	if (i >= SEQUENCE_MAX)
		return (int)i;
	return (i < keys->len) ? (int)i + 1 : 0;
}

/* The first parameter of a complete sequence ESC [ */
static int first_number(const keys_t *keys, size_t len)
{
	int number = 0;
	size_t i;

	for (i = 2; i < len && i < SEQUENCE_MAX && keys->bytes[i] >= '0' && keys->bytes[i] <= '9' && number < NUMBER_MAX; i++)
		number = number * 10 + keys->bytes[i] - '0';
	return number;
}

/* Take a complete sequence. KEY_NONE: it means nothing here */
static enum key take_sequence(keys_t *keys, size_t len)
{
	const char last = keys->bytes[len - 1];
	const int number = (keys->bytes[1] == '[') ? first_number(keys, len) : 0;

	drop(keys, len);
	if (last != '~')
		return letter_key(last);
	if (number == PASTE_BEGIN || number == PASTE_END) {
		keys->pasting = (number == PASTE_BEGIN);
		keys->after_cr = 0;
	}
	return number_key(number);
}

static enum key control_key(unsigned char byte)
{
	switch (byte) {
	case '\r':
	case '\n': return KEY_ENTER;
	case '\t': return KEY_TAB;
	case '\b':
	case DEL: return KEY_BACKSPACE;
	case CTRL('L'): return KEY_REDRAW;
	case CTRL('C'): return KEY_QUIT;
	case CTRL('Z'): return KEY_SUSPEND;
	default: return KEY_NONE;
	}
}

/* 1 if the bytes may be the begin of a character whose rest has not come yet */
static int is_incomplete(const keys_t *keys)
{
	uint32_t code;
	const unsigned char first = (unsigned char)keys->bytes[0];
	const size_t need = (first >= 0xf0) ? 4 : (first >= 0xe0) ? 3 : 2;

	return first >= 0xc2 && first <= 0xf4 && keys->len < need && text_decode(keys->bytes, keys->len, &code) == (int)keys->len;
}

/* Take a character that is no control character. 0: it is none that can be typed */
static int take_character(keys_t *keys)
{
	uint32_t code;

	drop(keys, (size_t)text_decode(keys->bytes, keys->len, &code));
	if (code == TEXT_REPLACED || (code >= DEL && code < 0xa0) || (code >= DEL && !text_is_utf8()))
		return 0;
	text_encode(code, keys->text);
	return 1;
}

/* A byte of a paste: line ends of every kind are one line feed, other control characters are left out */
static enum key take_pasted(keys_t *keys)
{
	const char byte = keys->bytes[0];
	const int after_cr = keys->after_cr;

	keys->after_cr = (byte == '\r');
	if ((unsigned char)byte >= 0x20 && byte != DEL)
		return take_character(keys) ? KEY_PASTED : KEY_NONE;
	drop(keys, 1);
	if (byte != '\r' && (byte != '\n' || after_cr))
		return KEY_NONE;
	strcpy(keys->text, "\n");
	return KEY_PASTED;
}

/* The key that begins with ESC. wait: its bytes are not complete */
static enum key take_escape(keys_t *keys, int timed_out, int *wait)
{
	const int len = sequence_length(keys), pasting = keys->pasting;
	enum key key;

	if (len > 0) {
		key = take_sequence(keys, (size_t)len);
		return pasting ? KEY_NONE : key;
	}
	if (len == 0 && !timed_out) {
		*wait = 1;
		return KEY_NONE;
	}
	drop(keys, (len == 0) ? keys->len : 1);
	return keys->pasting ? KEY_NONE : KEY_ESC;
}

enum key keys_next(keys_t *keys, int timed_out)
{
	enum key key = KEY_NONE;
	int wait = 0;

	if (timed_out && !keys->len)
		keys->pasting = 0;
	while (keys->len && key == KEY_NONE && !wait) {
		if (keys->bytes[0] == ESC)
			key = take_escape(keys, timed_out, &wait);
		else if (is_incomplete(keys) && !timed_out)
			wait = 1;
		else if (keys->pasting)
			key = take_pasted(keys);
		else if ((unsigned char)keys->bytes[0] < 0x20 || keys->bytes[0] == DEL) {
			key = control_key((unsigned char)keys->bytes[0]);
			drop(keys, 1);
		} else if (take_character(keys)) {
			key = KEY_CHAR;
		}
	}
	return key;
}

int keys_wait(const keys_t *keys)
{
	if (keys->len)
		return KEYS_ESC_MS;
	return keys->pasting ? KEYS_PASTE_MS : -1;
}
