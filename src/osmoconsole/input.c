/* A line of text that is typed (input.h) */

#include <stdlib.h>
#include <string.h>
#include "../libconsole/text.h"
#include "input.h"

void input_set(input_t *input, const char *text)
{
	size_t len = strlen(text);

	if (!input->text)
		input->text = malloc(INPUT_MAX);
	if (!input->text)
		return;
	if (len >= INPUT_MAX)
		len = INPUT_MAX - 1;
	memcpy(input->text, text, len);
	input->text[len] = '\0';
	input->len = input->at = len;
}

const char *input_text(const input_t *input)
{
	return input->text ? input->text : "";
}

void input_free(input_t *input)
{
	free(input->text);
	memset(input, 0, sizeof(*input));
}

/* The bytes of the character at a place, with those that are set over it */
static size_t step(const input_t *input, size_t at)
{
	char piece[TEXT_PIECE_MAX];
	size_t len = 0;
	int used, columns;

	while ((used = text_next(input->text + at + len, piece, &columns)) > 0 && (len == 0 || columns == 0))
		len += (size_t)used;
	return len;
}

/* The begin of the character before the cursor */
static size_t before(const input_t *input)
{
	size_t at = 0, next = 0;

	while (next < input->at) {
		at = next;
		next += step(input, at);
	}
	return at;
}

static void remove_bytes(input_t *input, size_t from, size_t to)
{
	memmove(input->text + from, input->text + to, input->len - to + 1);
	input->len -= to - from;
	input->at = from;
}

static void insert(input_t *input, const char *text)
{
	const size_t len = strlen(text);

	if (input->len + len >= INPUT_MAX)
		return;
	memmove(input->text + input->at + len, input->text + input->at, input->len - input->at + 1);
	memcpy(input->text + input->at, text, len);
	input->len += len;
	input->at += len;
}

int input_key(input_t *input, enum key key, const char *text)
{
	if (!input->text)
		input_set(input, "");
	if (!input->text)
		return 0;
	switch (key) {
	case KEY_CHAR:
	case KEY_PASTED:
		insert(input, text);
		return 1;
	case KEY_LEFT:
		input->at = before(input);
		return 1;
	case KEY_RIGHT:
		input->at += step(input, input->at);
		return 1;
	case KEY_HOME:
		input->at = 0;
		return 1;
	case KEY_END:
		input->at = input->len;
		return 1;
	case KEY_BACKSPACE:
		if (input->at)
			remove_bytes(input, before(input), input->at);
		return 1;
	case KEY_DELETE:
		remove_bytes(input, input->at, input->at + step(input, input->at));
		return 1;
	default:
		return 0;
	}
}

void input_trim(input_t *input)
{
	while (input->len && input->text[input->len - 1] == '\n')
		input->text[--input->len] = '\0';
	if (input->at > input->len)
		input->at = input->len;
}

/* The columns of the text up to the cursor */
static int columns_before(const input_t *input, size_t from)
{
	char piece[TEXT_PIECE_MAX];
	size_t at = from;
	int used, columns, all = 0;

	while (at < input->at && (used = text_next(input->text + at, piece, &columns)) > 0) {
		all += columns;
		at += (size_t)used;
	}
	return all;
}

void input_draw(const input_t *input, screen_t *screen, int row, int col, int width, int look, int focused)
{
	char piece[TEXT_PIECE_MAX];
	size_t from = 0;
	int columns, left = (focused && input->text) ? columns_before(input, 0) : 0;

	if (width <= 0)
		return;
	/* the last column is for the cursor behind the text */
	while (left >= width) {
		from += (size_t)text_next(input->text + from, piece, &columns);
		left -= columns;
	}
	screen_field(screen, row, col, width, look, input->text ? input->text + from : "");
	if (focused && row < screen->rows)
		screen_cursor(screen, row, col + left);
}
