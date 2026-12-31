/* Texts on a terminal: what a program sends is made harmless here, and measured in columns (text.h) */

#define _GNU_SOURCE
#include <stdio.h>
#include <string.h>
#include <langinfo.h>
#include <wchar.h>
#include "text.h"

#define SYMBOL_LF	0x240a
#define SYMBOL_CR	0x240d
#define CONTINUED	0x3f		/* the bits of a character in a byte that is not its first one */

static int utf8;

void text_setup(void)
{
	utf8 = !strcmp(nl_langinfo(CODESET), "UTF-8");
}

int text_is_utf8(void)
{
	return utf8;
}

/* The bytes of a character by its first one, and the range of the second one, which leaves out forms that are longer
 * than needed, halves of a pair and codes above U+10FFFF. 0: no character begins so */
static int sequence(unsigned char first, unsigned char *low, unsigned char *high)
{
	*low = (first == 0xe0) ? 0xa0 : (first == 0xf0) ? 0x90 : 0x80;
	*high = (first == 0xed) ? 0x9f : (first == 0xf4) ? 0x8f : 0xbf;
	if (first < 0x80)
		return 1;
	if (first >= 0xc2 && first <= 0xdf)
		return 2;
	if (first >= 0xe0 && first <= 0xef)
		return 3;
	return (first >= 0xf0 && first <= 0xf4) ? 4 : 0;
}

int text_decode(const char *text, size_t len, uint32_t *code)
{
	const unsigned char *p = (const unsigned char *)text;
	unsigned char low, high;
	int n = sequence(p[0], &low, &high), i;
	uint32_t c;

	*code = TEXT_REPLACED;
	if (n == 0)
		return 1;
	c = (n == 1) ? p[0] : p[0] & (CONTINUED >> (n - 1));
	for (i = 1; i < n; i++) {
		if ((size_t)i >= len || p[i] < low || p[i] > high)
			return i;
		c = c << 6 | (p[i] & CONTINUED);
		low = 0x80;
		high = 0xbf;
	}
	*code = c;
	return n;
}

int text_encode(uint32_t code, char *out)
{
	static const unsigned char first[] = { 0, 0, 0xc0, 0xe0, 0xf0 };
	const int n = (code < 0x80) ? 1 : (code < 0x800) ? 2 : (code < 0x10000) ? 3 : 4;
	int i;

	for (i = n - 1; i > 0; i--) {
		out[i] = (char)(0x80 | (code & CONTINUED));
		code >>= 6;
	}
	out[0] = (char)(first[n] | code);
	out[n] = '\0';
	return n;
}

/* A character that changes the direction of the text, or stands for nothing that can be seen */
static int is_hidden(uint32_t c)
{
	return c == 0x061c || (c >= 0x200b && c <= 0x200f) || (c >= 0x2028 && c <= 0x202e) || (c >= 0x2060 && c <= 0x206f)
		|| c == 0xfeff || (c >= 0xfff9 && c <= 0xfffb) || (c >= 0xe0000 && c <= 0xe0fff);
}

int text_next(const char *text, char *piece, int *columns)
{
	uint32_t c;
	int used, width;

	if (!text[0])
		return 0;
	used = text_decode(text, strnlen(text, 4), &c);
	if (utf8 && c == '\n')
		c = SYMBOL_LF;
	else if (utf8 && c == '\r')
		c = SYMBOL_CR;
	if (c < 0x20 || (c >= 0x7f && c < 0xa0)) {
		*columns = sprintf(piece, "<0x%02X>", (unsigned int)c);
		return used;
	}
	width = (c < 0x7f) ? 1 : wcwidth((wchar_t)c);
	if (is_hidden(c) || (utf8 && width < 0 && c != TEXT_REPLACED)) {
		*columns = sprintf(piece, "<U+%04X>", (unsigned int)c);
		return used;
	}
	if (!utf8 && c > 0x7f)
		c = '?';
	text_encode(c, piece);
	*columns = (utf8 && width >= 0) ? width : 1;
	return used;
}

size_t text_safe(char *out, size_t size, const char *text)
{
	char piece[TEXT_PIECE_MAX];
	size_t len = 0, n;
	int used, columns;

	if (!size)
		return 0;
	while ((used = text_next(text, piece, &columns)) > 0) {
		n = strlen(piece);
		if (len + n >= size)
			break;
		memcpy(out + len, piece, n);
		len += n;
		text += used;
	}
	out[len] = '\0';
	return len;
}

int text_columns(const char *text)
{
	char piece[TEXT_PIECE_MAX];
	int used, columns, all = 0;

	while ((used = text_next(text, piece, &columns)) > 0) {
		all += columns;
		text += used;
	}
	return all;
}
