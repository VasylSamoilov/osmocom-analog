/* The paths and addresses of the components of a program (model.h) */

#include <ctype.h>
#include <string.h>
#include "model.h"

/* Compare the numbers at *a and *b and go behind them */
static int compare_numbers(const char **a, const char **b)
{
	size_t la, lb;
	int rc;

	*a += strspn(*a, "0");
	*b += strspn(*b, "0");
	la = strspn(*a, "0123456789");
	lb = strspn(*b, "0123456789");
	rc = (la != lb) ? (la > lb) - (la < lb) : strncmp(*a, *b, la);
	*a += la;
	*b += lb;
	return rc;
}

/* The place of a character in the order: the end of a path, then '/', then the others */
static int rank(char c)
{
	return (c == '/') ? 1 : (c ? (unsigned char)c + 1 : 0);
}

int path_compare(const char *a, const char *b)
{
	const char *whole_a = a, *whole_b = b;
	int rc;

	while (*a && *b) {
		if (isdigit((unsigned char)*a) && isdigit((unsigned char)*b)) {
			rc = compare_numbers(&a, &b);
			if (rc)
				return rc;
			continue;
		}
		if (*a != *b)
			break;
		a++;
		b++;
	}
	rc = rank(*a) - rank(*b);
	/* "1" and "01" are two paths */
	return rc ? rc : strcmp(whole_a, whole_b);
}

int path_below(const char *path, const char *addr)
{
	const size_t len = strlen(addr);

	return !len || (!strncmp(path, addr, len) && (!path[len] || path[len] == '/'));
}

const char *path_split(const char *addr, size_t *path_len)
{
	const char *dot = strrchr(addr, '.');

	*path_len = dot ? (size_t)(dot - addr) : strlen(addr);
	return dot ? dot + 1 : NULL;
}
