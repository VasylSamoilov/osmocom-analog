/* The screen of a terminal as cells: a page is drawn into them, and only what differs is written to the terminal */

#ifndef _LIBCONSOLE_SCREEN_H
#define _LIBCONSOLE_SCREEN_H

#include <stdint.h>
#include "buffer.h"

/* The look of a cell: one colour or none, and any of the others */
#define LOOK_RED	0x02		/* 1 + the number of the colour on the terminal */
#define LOOK_GREEN	0x03
#define LOOK_YELLOW	0x04
#define LOOK_BLUE	0x05
#define LOOK_CYAN	0x07
#define LOOK_COLOUR	0x0f		/* the bits of the colour */
#define LOOK_BOLD	0x10
#define LOOK_DIM	0x20
#define LOOK_REVERSE	0x40

#define CELL_CODES	4		/* a character and those set over it; more of them are left out */

typedef struct cell {
	uint32_t	codes[CELL_CODES];	/* ends with 0 when there are fewer */
	uint8_t		width;		/* columns, 0: the right half of the character before */
	uint8_t		look;
} cell_t;

typedef struct screen {
	int	rows, cols;
	int	colours;		/* 0: none is used */
	cell_t	*next;			/* what is drawn */
	cell_t	*shown;			/* what the terminal has */
	int	cursor_row, cursor_col;	/* where the next frame shows the cursor, row -1: nowhere */
	int	shown_cursor;		/* it can be seen now */
	int	fresh;			/* the terminal has something else: all is written */
} screen_t;

/* The lines of a frame around a panel */
enum screen_line { LINE_PLAIN, LINE_DOUBLE, LINE_UPRIGHT, LINE_TOP_LEFT, LINE_TOP_RIGHT, LINE_BOTTOM_LEFT, LINE_BOTTOM_RIGHT };

/* Take a size, the cells are empty then. 0 or -ENOMEM: the size before stays */
int screen_resize(screen_t *screen, int rows, int cols);
void screen_free(screen_t *screen);
/* All cells empty, no cursor: the start of a page */
void screen_clear(screen_t *screen);

/* Write a text of any origin into at most width columns of a row; it goes through text_next(). A text that does not
 * fit ends with an ellipsis. What is outside of the screen is left out. Returns the columns used */
int screen_put(screen_t *screen, int row, int col, int width, int look, const char *text);
/* The same, and the rest of the width is filled with blanks of the look */
void screen_field(screen_t *screen, int row, int col, int width, int look, const char *text);
/* A line or a corner, repeated over the width */
void screen_line(screen_t *screen, int row, int col, int width, int look, enum screen_line line);
/* The cursor is seen here in the next frame */
void screen_cursor(screen_t *screen, int row, int col);

/* The terminal has lost what was written: the next frame writes all */
void screen_forget(screen_t *screen);
/* Add to out what makes the terminal show the cells that were drawn */
void screen_frame(screen_t *screen, buffer_t *out);

#endif /* _LIBCONSOLE_SCREEN_H */
