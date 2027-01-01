/* Programs started and stopped from the console */

#ifndef _OSMOCONSOLE_START_H
#define _OSMOCONSOLE_START_H

#include <poll.h>
#include "../libconsole/keeper.h"
#include "input.h"
#include "links.h"
#include "radios.h"

#define START_MAX	16		/* programs that are looked after at once */
#define SOURCES_MAX	64		/* radios to choose from */

enum start_field { START_LINE, START_RX, START_TX, START_BUTTON };

/* What a direction can use: nothing, a radio of the file, or a running osmo-sdr-backend */
typedef struct source {
	char			key[80];	/* how it is remembered, "": nothing */
	char			label[120];
	const json_node_t	*radio;		/* NULL: none of the file */
	const link_t		*running;	/* NULL: no running one */
} source_t;

/* A program that this console has started */
typedef struct started {
	keeper_t	keeper;			/* pid 0: the place is free */
	char		program[32];
	double		stop_at;		/* when it was asked to end (s, monotonic clock), 0: never */
} started_t;

typedef struct start {
	char		bin_dir[400], radios_file[512];
	char		dir[400], log_dir[440];	/* of the control sockets, and of the logs in it */
	doc_t		radios;
	int		radios_rc;		/* of the last reading of the file */
	input_t		line;			/* stays for the next start */
	char		rx[80], tx[80];		/* keys of the sources */
	enum start_field field;
	started_t	list[START_MAX];
} start_t;

/* Set the directories that are still empty: the programs beside this one, the file of osmo-web, logs in dir */
void start_defaults(start_t *start, const char *dir);
void start_free(start_t *start);
/* What a direction, "rx" or "tx", can use; the first one is nothing. Their number */
int start_sources(const start_t *start, const links_t *links, const char *side, source_t *sources);
/* The place of the one that is chosen, 0 if it is gone */
int start_chosen(const source_t *sources, int count, const char *key);
/* The whole command line. 0, or -1 with the reason */
int start_compose(const start_t *start, const links_t *links, args_t *args, char *why, size_t size);
/* Start it. The program, or NULL with the reason */
const started_t *start_run(start_t *start, const args_t *args, char *why, size_t size);
/* The running program with this process number, or NULL: this console has not started it */
started_t *start_find(start_t *start, long pid);

int start_poll_list(const start_t *start, struct pollfd *fds);
/* A program that has ended, for the same list, or NULL; its place is free after start_forget() */
started_t *start_ended(start_t *start, const struct pollfd *fds, int count);
void start_forget(started_t *started);

#endif /* _OSMOCONSOLE_START_H */
