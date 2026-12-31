/* The screen of a terminal as cells (screen.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "screen.h"
#include "text.h"

#define COLOUR_BASE	29		/* the sequence for a colour is 30 and its number */
#define ELLIPSIS	"\xe2\x80\xa6"	/* U+2026 */

static const cell_t blank = { .codes = { ' ' }, .width = 1 };

static void fill_blank(cell_t *cells, int count)
{
	int i;

	for (i = 0; i < count; i++)
		cells[i] = blank;
}

int screen_resize(screen_t *screen, int rows, int cols)
{
	const size_t count = (size_t)rows * (size_t)cols;
	cell_t *next = malloc(count * sizeof(*next)), *shown = malloc(count * sizeof(*shown));

	if (!next || !shown) {
		free(next);
		free(shown);
		return -ENOMEM;
	}
	free(screen->next);
	free(screen->shown);
	screen->next = next;
	screen->shown = shown;
	screen->rows = rows;
	screen->cols = cols;
	screen_clear(screen);
	screen_forget(screen);
	return 0;
}

void screen_free(screen_t *screen)
{
	free(screen->next);
	free(screen->shown);
	memset(screen, 0, sizeof(*screen));
}

void screen_clear(screen_t *screen)
{
	fill_blank(screen->next, screen->rows * screen->cols);
	screen->cursor_row = -1;
}

void screen_forget(screen_t *screen)
{
	screen->fresh = 1;
}

/* Put a character into a cell. Half of a wide one that was there becomes blank. */
static void set_cell(screen_t *screen, int row, int col, uint32_t code, int width, int look)
{
	cell_t *line = screen->next + (size_t)row * (size_t)screen->cols, *cell = line + col;

	if (cell->width == 0 && col > 0)
		line[col - 1] = blank;
	if (col + width < screen->cols && line[col + width].width == 0)
		line[col + width] = blank;
	*cell = blank;
	cell->codes[0] = code;
	cell->width = (uint8_t)width;
	cell->look = (uint8_t)(screen->colours ? look : look & ~LOOK_COLOUR);
	if (width > 1)
		cell[1] = (cell_t){ .width = 0, .look = cell->look };
}

/* Set a character over the one that ends before this column */
static void add_code(screen_t *screen, int row, int col, uint32_t code)
{
	cell_t *cell = screen->next + (size_t)row * (size_t)screen->cols + col - 1;
	int i;

	if (cell->width == 0)
		cell--;
	for (i = 1; i < CELL_CODES && cell->codes[i]; i++)
		;
	if (i < CELL_CODES)
		cell->codes[i] = code;
}

/* The characters of a piece of text_next(): one, or the ASCII ones of <0xNN> */
static int put_piece(screen_t *screen, int row, int col, int look, const char *piece, int columns)
{
	uint32_t code;
	int i;

	if (piece[0] == '<' && columns > 1) {
		for (i = 0; piece[i]; i++)
			set_cell(screen, row, col + i, (unsigned char)piece[i], 1, look);
		return columns;
	}
	text_decode(piece, strlen(piece), &code);
	set_cell(screen, row, col, code, columns, look);
	return columns;
}

int screen_put(screen_t *screen, int row, int col, int width, int look, const char *text)
{
	const int whole = text_columns(text);
	char piece[TEXT_PIECE_MAX];
	int used, columns, at = 0, room;
	uint32_t code;

	if (col + width > screen->cols)
		width = screen->cols - col;
	if (row < 0 || row >= screen->rows || col < 0 || width <= 0)
		return 0;
	room = (whole > width) ? width - 1 : width;
	while ((used = text_next(text, piece, &columns)) > 0 && at + columns <= room) {
		if (columns == 0 && at > 0) {
			text_decode(piece, strlen(piece), &code);
			add_code(screen, row, col + at, code);
		} else if (columns > 0) {
			at += put_piece(screen, row, col + at, look, piece, columns);
		}
		text += used;
	}
	if (whole > width)
		at += put_piece(screen, row, col + at, look, text_is_utf8() ? ELLIPSIS : "~", 1);
	return at;
}

void screen_field(screen_t *screen, int row, int col, int width, int look, const char *text)
{
	int at = screen_put(screen, row, col, width, look, text);

	for (; at < width; at++)
		screen_put(screen, row, col + at, 1, look, " ");
}

void screen_line(screen_t *screen, int row, int col, int width, int look, enum screen_line line)
{
	static const char *const forms[] = { "\xe2\x94\x80", "\xe2\x95\x90", "\xe2\x94\x82", "\xe2\x94\x8c", "\xe2\x94\x90", "\xe2\x94\x94", "\xe2\x94\x98" };
	static const char *const plain[] = { "-", "=", "|", "+", "+", "+", "+" };
	const char *form = text_is_utf8() ? forms[line] : plain[line];
	int i;

	for (i = 0; i < width; i++)
		screen_put(screen, row, col + i, 1, look, form);
}

void screen_cursor(screen_t *screen, int row, int col)
{
	screen->cursor_row = row;
	screen->cursor_col = (col < screen->cols) ? col : screen->cols - 1;
}

/* Where the terminal writes next, and with which look */
typedef struct pen {
	buffer_t	*out;
	int		row, col;	/* -1: not known */
	int		look;
} pen_t;

static void add_text(buffer_t *out, const char *text)
{
	buffer_add(out, text, strlen(text));
}

static void move_pen(pen_t *pen, int row, int col)
{
	char text[32];

	if (pen->row == row && pen->col == col)
		return;
	snprintf(text, sizeof(text), "\033[%d;%dH", row + 1, col + 1);
	add_text(pen->out, text);
	pen->row = row;
	pen->col = col;
}

static void set_look(pen_t *pen, int look)
{
	char text[32];

	if (pen->look == look)
		return;
	add_text(pen->out, "\033[0");
	if (look & LOOK_BOLD)
		add_text(pen->out, ";1");
	if (look & LOOK_DIM)
		add_text(pen->out, ";2");
	if (look & LOOK_REVERSE)
		add_text(pen->out, ";7");
	if (look & LOOK_COLOUR) {
		snprintf(text, sizeof(text), ";%d", COLOUR_BASE + (look & LOOK_COLOUR));
		add_text(pen->out, text);
	}
	add_text(pen->out, "m");
	pen->look = look;
}

/* After a character that is not one column wide in every terminal, and at the end of a row, the place of the
 * terminal's cursor is taken as not known */
static void write_cell(pen_t *pen, const cell_t *cell, int cols)
{
	char text[8];
	int i;

	set_look(pen, cell->look);
	for (i = 0; i < CELL_CODES && cell->codes[i]; i++) {
		text_encode(cell->codes[i], text);
		add_text(pen->out, text);
	}
	pen->col += cell->width;
	if (cell->width != 1 || cell->codes[1] || pen->col >= cols)
		pen->col = -1;
}

static void show_cursor(screen_t *screen, pen_t *pen)
{
	const int seen = screen->cursor_row >= 0;

	if (seen)
		move_pen(pen, screen->cursor_row, screen->cursor_col);
	if (seen != screen->shown_cursor || screen->fresh)
		add_text(pen->out, seen ? "\033[?25h" : "\033[?25l");
	screen->shown_cursor = seen;
}

static int is_same(const cell_t *a, const cell_t *b)
{
	return a->width == b->width && a->look == b->look && !memcmp(a->codes, b->codes, sizeof(a->codes));
}

void screen_frame(screen_t *screen, buffer_t *out)
{
	pen_t pen = { .out = out, .row = -1, .col = -1 };
	const cell_t *cell;
	cell_t *shown;
	int row, col;

	if (screen->fresh) {
		add_text(out, "\033[0m\033[2J");
		fill_blank(screen->shown, screen->rows * screen->cols);
	}
	for (row = 0; row < screen->rows; row++) {
		for (col = 0; col < screen->cols; col++) {
			cell = screen->next + (size_t)row * (size_t)screen->cols + col;
			shown = screen->shown + (size_t)row * (size_t)screen->cols + col;
			if (is_same(cell, shown))
				continue;
			*shown = *cell;
			if (cell->width == 0)
				continue;
			move_pen(&pen, row, col);
			write_cell(&pen, cell, screen->cols);
		}
	}
	set_look(&pen, 0);
	/* a cursor that is seen has been left at the end of what was written */
	show_cursor(screen, &pen);
	screen->fresh = 0;
}
