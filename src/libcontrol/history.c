/* The last events of the program, for clients that come later (history.h) */

#include <stdlib.h>
#include <string.h>
#include "history.h"

#define KEEP_EACH	100		/* events of one address */
#define KEEP_BYTES	(1 << 20)	/* of all events */

typedef struct item {
	struct item	*next;
	unsigned long	number;
	double		t;
	size_t		size;
	const char	*values;	/* in text, behind the address */
	char		text[];
} item_t;

static item_t *oldest, **end = &oldest;
static size_t bytes;
static unsigned long number;

static void drop(item_t **link)
{
	item_t *item = *link;

	*link = item->next;
	if (end == &item->next)
		end = link;
	bytes -= item->size;
	free(item);
}

unsigned long history_add(const char *addr, double t, const char *values)
{
	size_t addr_len = strlen(addr) + 1, len = strlen(values) + 1, size = sizeof(item_t) + addr_len + len;
	item_t **link, **first = NULL, *item;
	int n = 0;

	number++;
	for (link = &oldest; *link; link = &(*link)->next) {
		if (strcmp((*link)->text, addr))
			continue;
		if (!first)
			first = link;
		n++;
	}
	if (n >= KEEP_EACH)
		drop(first);
	while (oldest && bytes + size > KEEP_BYTES)
		drop(&oldest);
	item = (size <= KEEP_BYTES) ? malloc(size) : NULL;
	if (!item)
		return number;
	item->next = NULL;
	item->number = number;
	item->t = t;
	item->size = size;
	memcpy(item->text, addr, addr_len);
	memcpy(item->text + addr_len, values, len);
	item->values = item->text + addr_len;
	bytes += size;
	*end = item;
	end = &item->next;
	return number;
}

void history_write(json_out_t *out, const char *addr, unsigned long after, int (*covered)(const char *event, const char *addr))
{
	const item_t *item;

	json_open(out, "events", '[');
	for (item = oldest; item; item = item->next) {
		if (item->number <= after || !covered(item->text, addr))
			continue;
		json_open(out, NULL, '{');
		json_string(out, "addr", item->text);
		json_integer(out, "number", item->number);
		json_number(out, "t", item->t);
		json_text(out, "values", item->values);
		json_close(out, '}');
	}
	json_close(out, ']');
}

void history_clear(void)
{
	while (oldest)
		drop(&oldest);
}
