/* Lists with one chosen element (app.h) */

#include <stdio.h>
#include <string.h>
#include "../libconsole/layout.h"
#include "app.h"

int choose_place(const char *const *names, int count, char *chosen, size_t size, int *place)
{
	int i;

	for (i = 0; i < count && strcmp(names[i], chosen); i++)
		;
	if (i == count)
		i = layout_limit(*place, 0, count - 1);
	if (count)
		snprintf(chosen, size, "%s", names[i]);
	*place = i;
	return count ? i : -1;
}

int choose_move(enum key key, int place, int count, int page_rows)
{
	switch (key) {
	case KEY_UP: place--; break;
	case KEY_DOWN: place++; break;
	case KEY_PAGE_UP: place -= page_rows; break;
	case KEY_PAGE_DOWN: place += page_rows; break;
	case KEY_HOME: place = 0; break;
	case KEY_END: place = count - 1; break;
	default: return -1;
	}
	return layout_limit(place, 0, count - 1);
}
