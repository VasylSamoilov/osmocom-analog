/* The connections to all running programs */

#ifndef _OSMOCONSOLE_LINKS_H
#define _OSMOCONSOLE_LINKS_H

#include "link.h"

typedef struct links {
	char	dir[400];		/* of the control sockets */
	link_t	**list;			/* sorted by name; of those in the directory only the connected ones */
	int	count, size;
	int	watch_fd;		/* tells of new files in the directory, -1: not possible */
	int	watching;		/* the directory is there and watched */
	double	scan_at;		/* when to look into the directory (s, monotonic clock), 0: at no time */
	int	scan_again;		/* once more after the next look */
	unsigned shape;			/* changes when a program comes or goes */
} links_t;

/* Watch the directory; add programs on TCP afterwards */
void links_init(links_t *links, const char *dir);
void links_free(links_t *links);
void links_add_tcp(links_t *links, const char *where);
link_t *links_find(const links_t *links, const char *name);

/* Entries for poll(): that of the directory, then one for each connection. Their number */
int links_poll_list(const links_t *links, struct pollfd *fds, int max);
/* What poll() has found, for the same list. Returns 1 when something has changed */
int links_serve(links_t *links, const struct pollfd *fds, int count, link_told_t told, void *arg);
/* Look into the directory and connect again when it is time. Returns 1 when something has changed */
int links_check(links_t *links);
/* The time until links_serve() or links_check() has something to do without a descriptor (ms), -1: any time */
int links_wait(const links_t *links);

#endif /* _OSMOCONSOLE_LINKS_H */
