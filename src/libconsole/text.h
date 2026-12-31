/* Texts on a terminal: what a program sends is made harmless here, and measured in columns */

#ifndef _LIBCONSOLE_TEXT_H
#define _LIBCONSOLE_TEXT_H

#include <stddef.h>
#include <stdint.h>

#define TEXT_PIECE_MAX	12		/* bytes of the longest piece, "<U+10FFFF>", with its end */
#define TEXT_REPLACED	0xfffd		/* stands for bytes that are no UTF-8 */

/* Take the character set of the locale, after setlocale(). Without this call it is ASCII. */
void text_setup(void);
/* 1: the terminal shows UTF-8; 0: all but ASCII is replaced */
int text_is_utf8(void);

/* The character at the start of len bytes, TEXT_REPLACED for bytes that are none. Returns the bytes it takes, 1 or more */
int text_decode(const char *text, size_t len, uint32_t *code);
/* Write a character as UTF-8 with an end behind it. Returns its bytes */
int text_encode(uint32_t code, char *out);

/* The next character of a text as it may be written to a terminal, as UTF-8 in piece. A line feed becomes U+240A, a
 * carriage return U+240D, any other control character <0xNN>, bytes that are no UTF-8 U+FFFD, and characters that
 * change the direction of the text or cannot be seen <U+NNNN>. Where the terminal has only ASCII, the first two are
 * <0xNN> as well and all other characters '?'.
 * columns: the width on the terminal, 0 for a character that is set over the one before.
 * Returns the bytes taken from the text, 0 at its end */
int text_next(const char *text, char *piece, int *columns);

/* A whole text in this form. What does not fit is left out, whole pieces only. Returns the bytes written */
size_t text_safe(char *out, size_t size, const char *text);
/* The columns of a text in this form */
int text_columns(const char *text);

#endif /* _LIBCONSOLE_TEXT_H */
