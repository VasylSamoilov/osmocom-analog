/* Places on a screen of any size */

#ifndef _LIBCONSOLE_LAYOUT_H
#define _LIBCONSOLE_LAYOUT_H

#define LAYOUT_GAP	2		/* blanks between two columns */

typedef struct column {
	const char	*title;
	int		min;		/* its smallest width */
	int		share;		/* of the width that is left, 0: it stays at min */
	int		rank;		/* 1: goes last when there is no room */
	int		at, width;	/* set by layout_columns(), width 0: not shown */
} column_t;

/* Give the columns their places in this width. The one with the highest rank goes first when the smallest widths do
 * not fit; the last one that is left may be narrower than its smallest width. */
void layout_columns(column_t *columns, int count, int width);

/* The first row of a list that is shown, so that the selected one is in the middle as far as the ends allow. It
 * depends on nothing that was shown before. */
int layout_top(int selected, int count, int rows);

/* value within low..high; low when high is below it */
int layout_limit(int value, int low, int high);

#endif /* _LIBCONSOLE_LAYOUT_H */
