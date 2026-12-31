/* Parts that several pages draw (app.h) */

#include <stdio.h>
#include <string.h>
#include "../libconsole/text.h"
#include "app.h"

void draw_title(screen_t *screen, int row, int col, int width, int active, const char *title)
{
	char text[LINK_ADDR_MAX + 2];
	const enum screen_line line = active ? LINE_DOUBLE : LINE_PLAIN;

	snprintf(text, sizeof(text), " %s ", title);
	screen_line(screen, row, col, width, 0, line);
	screen_put(screen, row, col + 2, width - 2, active ? LOOK_BOLD : 0, text);
}

/* The part of a text that fits into a row. Returns its bytes, *next: where the following row begins */
static size_t fit_row(const char *text, int width, size_t *next)
{
	char piece[TEXT_PIECE_MAX];
	size_t at = 0, blank = 0;
	int used, columns, all = 0;

	while ((used = text_next(text + at, piece, &columns)) > 0 && all + columns <= width) {
		if (text[at] == ' ')
			blank = at;
		all += columns;
		at += (size_t)used;
	}
	/* a character that is wider than the row is left out */
	if (used > 0 && at == 0)
		at = (size_t)used;
	*next = at;
	if (used > 0 && text[at] != ' ' && blank > 0) {
		*next = blank + 1;
		return blank;
	}
	*next += (used > 0 && text[at] == ' ');
	return at;
}

int draw_wrapped(screen_t *screen, int row, int col, int width, int rows, int look, const char *text, int skip)
{
	char line[(COLS_LEAST + 1000) * TEXT_PIECE_MAX];
	size_t len, next;
	int all = 0;

	if (width <= 0)
		return 0;
	do {
		len = fit_row(text, width, &next);
		if (all >= skip && all - skip < rows && len < sizeof(line)) {
			memcpy(line, text, len);
			line[len] = '\0';
			screen_put(screen, row + all - skip, col, width, look, line);
		}
		text += next;
		all++;
	} while (*text);
	return all;
}

void draw_keys(screen_t *screen, int row, const char *const *pairs)
{
	int count = 0, i, need = 1, at = 1, shown;

	while (pairs[count])
		count += 2;
	for (i = 0; i < count; i++)
		need += text_columns(pairs[i]) + 1 + i % 2;
	/* those in the middle go first */
	for (shown = count - 4; need > screen->cols && shown > 0; shown -= 2)
		need -= text_columns(pairs[shown - 2]) + text_columns(pairs[shown - 1]) + 3;
	for (i = 0; i < count; i += 2) {
		if (i >= shown && i < count - 4)
			continue;
		at += screen_put(screen, row, at, screen->cols - at, LOOK_BOLD, pairs[i]) + 1;
		at += screen_put(screen, row, at, screen->cols - at, 0, pairs[i + 1]) + 2;
	}
}

void draw_box(screen_t *screen, int row, int col, int rows, int cols, const char *title)
{
	int i;

	for (i = 0; i < rows; i++) {
		screen_field(screen, row + i, col, cols, 0, "");
		screen_line(screen, row + i, col, 1, 0, LINE_UPRIGHT);
		screen_line(screen, row + i, col + cols - 1, 1, 0, LINE_UPRIGHT);
	}
	draw_title(screen, row, col, cols, 0, title);
	screen_line(screen, row + rows - 1, col, cols, 0, LINE_PLAIN);
	screen_line(screen, row, col, 1, 0, LINE_TOP_LEFT);
	screen_line(screen, row, col + cols - 1, 1, 0, LINE_TOP_RIGHT);
	screen_line(screen, row + rows - 1, col, 1, 0, LINE_BOTTOM_LEFT);
	screen_line(screen, row + rows - 1, col + cols - 1, 1, 0, LINE_BOTTOM_RIGHT);
}
