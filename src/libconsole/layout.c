/* Places on a screen of any size (layout.h) */

#include "layout.h"

int layout_limit(int value, int low, int high)
{
	if (value > high)
		value = high;
	return (value < low) ? low : value;
}

int layout_top(int selected, int count, int rows)
{
	return layout_limit(selected - rows / 2, 0, count - rows);
}

/* The width that the columns still shown need at least; last: one with the highest rank among them */
static int needed(const column_t *columns, int count, int *last)
{
	int i, sum = -LAYOUT_GAP;

	*last = -1;
	for (i = 0; i < count; i++) {
		if (!columns[i].width)
			continue;
		sum += columns[i].width + LAYOUT_GAP;
		if (*last < 0 || columns[i].rank >= columns[*last].rank)
			*last = i;
	}
	return sum;
}

/* Divide what is left by the shares, each column from what those before it have left over */
static void divide(column_t *columns, int count, int left)
{
	int i, part, shares = 0;

	for (i = 0; i < count; i++)
		shares += columns[i].width ? columns[i].share : 0;
	for (i = 0; i < count; i++) {
		if (!columns[i].width || !columns[i].share)
			continue;
		part = left * columns[i].share / shares;
		columns[i].width += part;
		left -= part;
		shares -= columns[i].share;
	}
}

void layout_columns(column_t *columns, int count, int width)
{
	int i, last, shown = count, at = 0, need;

	for (i = 0; i < count; i++)
		columns[i].width = columns[i].min;
	while ((need = needed(columns, count, &last)) > width && shown > 1) {
		columns[last].width = 0;
		shown--;
	}
	if (need > width && last >= 0)
		columns[last].width = layout_limit(width, 0, columns[last].min);
	else
		divide(columns, count, width - need);
	for (i = 0; i < count; i++) {
		columns[i].at = at;
		at += columns[i].width ? columns[i].width + LAYOUT_GAP : 0;
	}
}
