/* The connections to all running programs (links.h) */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/inotify.h>
#include "../libconsole/socket.h"
#include "links.h"

#define SCAN_SOON	0.05		/* from a new file to the look: a socket is there before it can be connected to (s) */
#define SCAN_LATER	2.0		/* the second look, and between two looks when the directory cannot be watched */
#define MS_PER_S	1000.0

static void scan_in(links_t *links, double seconds)
{
	const double at = link_time() + seconds;

	if (!links->scan_at || at < links->scan_at)
		links->scan_at = at;
}

static void try_watch(links_t *links)
{
	links->watching = links->watch_fd >= 0
		&& inotify_add_watch(links->watch_fd, links->dir, IN_CREATE | IN_MOVED_TO | IN_DELETE_SELF | IN_MOVE_SELF | IN_ONLYDIR) >= 0;
}

void links_init(links_t *links, const char *dir)
{
	memset(links, 0, sizeof(*links));
	snprintf(links->dir, sizeof(links->dir), "%s", dir);
	links->watch_fd = inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
	scan_in(links, 0.0);
}

void links_free(links_t *links)
{
	int i;

	for (i = 0; i < links->count; i++)
		link_free(links->list[i]);
	free(links->list);
	if (links->watch_fd >= 0)
		close(links->watch_fd);
	memset(links, 0, sizeof(*links));
}

link_t *links_find(const links_t *links, const char *name)
{
	int i;

	for (i = 0; i < links->count; i++) {
		if (!strcmp(links->list[i]->name, name))
			return links->list[i];
	}
	return NULL;
}

/* Put a connection into the list at its place. 0 or -1: no memory */
static int insert(links_t *links, link_t *link)
{
	link_t **longer = realloc(links->list, (size_t)(links->count + 1) * sizeof(*longer));
	int at;

	if (!longer)
		return -1;
	links->list = longer;
	for (at = links->count; at > 0 && strcmp(longer[at - 1]->name, link->name) > 0; at--)
		longer[at] = longer[at - 1];
	longer[at] = link;
	links->count++;
	links->shape++;
	return 0;
}

void links_add_tcp(links_t *links, const char *where)
{
	link_t *link = links_find(links, where) ? NULL : link_new(where, 1);

	if (link && insert(links, link) < 0)
		link_free(link);
}

/* A file of the directory without a connection: nothing listens at it when the program has ended without removing it */
static int try_program(links_t *links, const char *name)
{
	link_t *link;

	if (socket_is_tcp(name) || links_find(links, name))
		return 0;
	link = link_new(name, 0);
	if (!link)
		return 0;
	if (link_open(link, links->dir) < 0 || insert(links, link) < 0) {
		link_free(link);
		return 0;
	}
	return 1;
}

static int scan(links_t *links)
{
	char **names;
	int i, count, changed = 0;

	if (!links->watching)
		try_watch(links);
	count = socket_names(links->dir, &names);
	for (i = 0; i < count; i++)
		changed |= try_program(links, names[i]);
	if (count >= 0)
		socket_names_free(names, count);
	links->scan_at = 0;
	if (links->scan_again || !links->watching)
		scan_in(links, SCAN_LATER);
	links->scan_again = 0;
	return changed;
}

/* Something has happened in the directory */
static void read_watch(links_t *links)
{
	struct inotify_event event;
	char data[4096];
	ssize_t n, at;

	while ((n = read(links->watch_fd, data, sizeof(data))) > 0) {
		for (at = 0; at < n; at += (ssize_t)(sizeof(event) + event.len)) {
			memcpy(&event, data + at, sizeof(event));
			if (event.mask & (IN_DELETE_SELF | IN_MOVE_SELF | IN_IGNORED))
				links->watching = 0;
		}
		links->scan_again = 1;
		scan_in(links, SCAN_SOON);
	}
}

int links_poll_list(const links_t *links, struct pollfd *fds, int max)
{
	int i, count = 0;

	fds[count++] = (struct pollfd){ .fd = links->watch_fd, .events = POLLIN };
	for (i = 0; i < links->count && count < max; i++)
		fds[count++] = (struct pollfd){ .fd = links->list[i]->sock, .events = link_poll_events(links->list[i]) };
	return count;
}

/* Take the programs of the directory whose connection has ended off the list */
static void drop_ended(links_t *links)
{
	int i, kept = 0;

	for (i = 0; i < links->count; i++) {
		if (links->list[i]->sock >= 0 || links->list[i]->tcp) {
			links->list[kept++] = links->list[i];
			continue;
		}
		link_free(links->list[i]);
		/* it may listen still, or again */
		scan_in(links, SCAN_LATER);
		links->shape++;
	}
	links->count = kept;
}

int links_serve(links_t *links, const struct pollfd *fds, int count, link_told_t told, void *arg)
{
	int i, changed = 0;
	link_t *link;

	if (fds[0].revents)
		read_watch(links);
	for (i = 1; i < count; i++) {
		link = links->list[i - 1];
		if (link->sock >= 0 && (fds[i].revents || link->more))
			changed |= link_serve(link, fds[i].revents, told, arg);
	}
	drop_ended(links);
	return changed;
}

int links_check(links_t *links)
{
	const double now = link_time();
	int i, changed = 0;
	link_t *link;

	if (links->scan_at && now >= links->scan_at)
		changed = scan(links);
	for (i = 0; i < links->count; i++) {
		link = links->list[i];
		changed |= link_check(link);
		if (link->tcp && link->sock < 0 && now >= link->retry_at) {
			link_open(link, links->dir);
			changed = 1;
		}
	}
	return changed;
}

int links_wait(const links_t *links)
{
	double at = links->scan_at, wait;
	int i;

	for (i = 0; i < links->count; i++) {
		if (links->list[i]->more)
			return 0;
		if (links->list[i]->tcp && links->list[i]->sock < 0 && (!at || links->list[i]->retry_at < at))
			at = links->list[i]->retry_at;
	}
	if (!at)
		return -1;
	wait = (at - link_time()) * MS_PER_S;
	return (wait > 0.0) ? (int)wait + 1 : 0;
}
