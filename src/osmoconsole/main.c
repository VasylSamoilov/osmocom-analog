/* osmo-console: the running programs in a terminal
 *
 * It connects to the control sockets of the programs (docs/CONTROL.md), shows what they tell, and
 * sends them what the user changes.
 */

#include <errno.h>
#include <locale.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "../libconsole/layout.h"
#include "../libconsole/socket.h"
#include "../libconsole/term.h"
#include "../libconsole/text.h"
#include "app.h"

#define FRAME_S		0.05		/* the shortest time between two frames, but after a key */
#define MS_PER_S	1000
#define NS_PER_MS	1000000
#define FDS_BEFORE	(2 + START_MAX)	/* entries for poll() before those of the connections */

/* The loop: what it waits for and what is not written yet */
typedef struct loop {
	keys_t		keys;
	double		key_at;		/* when the last byte was read (s, monotonic clock) */
	buffer_t	out;		/* the rest of a frame; no other one is made before it is written */
	int		dirty;		/* something has changed since the last frame */
	int		at_once;	/* the user waits for the next frame */
	double		frame_at;	/* the next one may be made */
	time_t		second;		/* of the clock on the screen */
	struct pollfd	*fds;
	int		fds_size;
} loop_t;

static void print_help(const char *name)
{
	printf("Usage: %s [options] [tcp:<address>:<port> ...]\n", name);
	printf("\nThe running programs in a terminal: it shows their state and values, changes their\n");
	printf("settings and runs their actions over the control sockets (docs/CONSOLE.md).\n");
	printf("Programs on TCP are shown beside those of the directory. They ask for a secret: it is\n");
	printf("read from the file named by OSMO_CONTROL_SECRET, else from control.secret in the\n");
	printf("directory of the sockets of this user.\n\n");
	printf(" -h --help\n");
	printf("        This help\n");
	printf("    --dir <directory>\n");
	printf("        Directory of the control sockets (default = $XDG_RUNTIME_DIR/osmocom)\n");
	printf("    --bin-dir <directory>\n");
	printf("        Directory of the programs that are started here (default = that of this program)\n");
	printf("    --radios-file <file>\n");
	printf("        Radios picked on the pages of osmo-web, to choose from at a start (default =\n");
	printf("        ~/.osmocom/analog/web-radios.json)\n");
}

/* The command line. 0, 1: help was shown, -1: wrong */
static int handle_options(app_t *app, int argc, char *argv[])
{
	char dir[sizeof(app->links.dir)], bin_dir[sizeof(app->start.bin_dir)] = "", radios[sizeof(app->start.radios_file)] = "";
	int i, first_tcp = argc;

	socket_dir(dir, sizeof(dir));
	for (i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) {
			print_help(argv[0]);
			return 1;
		}
		if (!strcmp(argv[i], "--dir") && i + 1 < argc && strlen(argv[i + 1]) < sizeof(dir)) {
			snprintf(dir, sizeof(dir), "%s", argv[++i]);
		} else if (!strcmp(argv[i], "--bin-dir") && i + 1 < argc && strlen(argv[i + 1]) < sizeof(bin_dir)) {
			snprintf(bin_dir, sizeof(bin_dir), "%s", argv[++i]);
		} else if (!strcmp(argv[i], "--radios-file") && i + 1 < argc && strlen(argv[i + 1]) < sizeof(radios)) {
			snprintf(radios, sizeof(radios), "%s", argv[++i]);
		} else if (!socket_is_tcp(argv[i])) {
			fprintf(stderr, "Option '%s': not known or without its parameter, use '-h' for help.\n", argv[i]);
			return -1;
		} else if (i < first_tcp) {
			first_tcp = i;
		}
	}
	app_init(app, dir);
	snprintf(app->start.bin_dir, sizeof(app->start.bin_dir), "%s", bin_dir);
	snprintf(app->start.radios_file, sizeof(app->start.radios_file), "%s", radios);
	start_defaults(&app->start, dir);
	for (i = first_tcp; i < argc; i++) {
		if (socket_is_tcp(argv[i]))
			links_add_tcp(&app->links, argv[i]);
	}
	return 0;
}

/*
 * Frames
 */

/* Draw the page and write what differs. 0, or -1: the terminal is gone */
static int draw(app_t *app, loop_t *loop)
{
	int rows, cols;

	if (loop->out.len || !loop->dirty || (!loop->at_once && link_time() < loop->frame_at))
		return 0;
	term_size(&rows, &cols);
	if ((rows != app->screen.rows || cols != app->screen.cols) && screen_resize(&app->screen, rows, cols) < 0)
		return -1;
	app_draw(app);
	screen_frame(&app->screen, &loop->out);
	loop->dirty = loop->at_once = 0;
	loop->frame_at = link_time() + FRAME_S;
	return (term_write(&loop->out) < 0) ? -1 : 0;
}

/* The time to wait for (ms) */
static int next_timeout(const app_t *app, const loop_t *loop)
{
	struct timespec now;
	int wait, one;

	clock_gettime(CLOCK_REALTIME, &now);
	wait = MS_PER_S - (int)(now.tv_nsec / NS_PER_MS);
	one = links_wait(&app->links);
	if (one >= 0 && one < wait)
		wait = one;
	one = keys_wait(&loop->keys);
	if (one >= 0 && one < wait)
		wait = one;
	if (loop->dirty && !loop->out.len) {
		one = (int)((loop->frame_at - link_time()) * MS_PER_S) + 1;
		if (one < wait)
			wait = layout_limit(one, 0, wait);
	}
	return wait;
}

/*
 * Input
 */

/* The terminal is taken again: nothing of the last frame is there */
static void begin_anew(app_t *app, loop_t *loop)
{
	buffer_free(&loop->out);
	screen_forget(&app->screen);
	loop->dirty = loop->at_once = 1;
}

static void take_key(app_t *app, loop_t *loop, enum key key)
{
	if (key == KEY_QUIT) {
		app->quit = 1;
	} else if (key == KEY_REDRAW) {
		screen_forget(&app->screen);
	} else if (key == KEY_SUSPEND) {
		term_suspend(1);
		begin_anew(app, loop);
	} else {
		app_key(app, key, loop->keys.text);
	}
	loop->dirty = loop->at_once = 1;
}

/* Read the keys that are there. 0, or -1: the terminal is gone */
static int read_keys(app_t *app, loop_t *loop, int revents)
{
	char bytes[KEYS_BUFFER];
	int timed_out;
	enum key key;
	ssize_t n;

	if (revents) {
		n = read(STDIN_FILENO, bytes, keys_room(&loop->keys));
		if (n == 0 || (n < 0 && errno != EINTR && errno != EAGAIN))
			return -1;
		if (n > 0)
			keys_add(&loop->keys, bytes, (size_t)n);
		loop->key_at = link_time();
	}
	timed_out = keys_wait(&loop->keys) >= 0 && (link_time() - loop->key_at) * MS_PER_S >= keys_wait(&loop->keys);
	while (!app->quit && (key = keys_next(&loop->keys, timed_out)) != KEY_NONE)
		take_key(app, loop, key);
	return 0;
}

static void take_events(app_t *app, loop_t *loop)
{
	const int events = term_events();

	if (events & TERM_END)
		app->quit = 1;
	if (events & TERM_RESIZED)
		loop->dirty = loop->at_once = 1;
	if (events & TERM_STOP)
		term_suspend(0);
	else if (events & TERM_CONTINUED)
		term_resume();
	if (events & (TERM_STOP | TERM_CONTINUED))
		begin_anew(app, loop);
}

/*
 * The loop
 */

/* The list for poll(): the keys, the terminal while a frame waits, the programs started here, then the connections.
 * Its length, or -1: no memory */
static int collect_fds(const app_t *app, loop_t *loop)
{
	const int size = app->links.count + 3 + START_MAX;
	struct pollfd *longer;

	if (!loop->fds || size > loop->fds_size) {
		longer = realloc(loop->fds, (size_t)size * sizeof(*longer));
		if (!longer)
			return -1;
		loop->fds = longer;
		loop->fds_size = size;
	}
	loop->fds[0] = (struct pollfd){ .fd = STDIN_FILENO, .events = POLLIN };
	loop->fds[1] = (struct pollfd){ .fd = loop->out.len ? term_output_fd() : -1, .events = POLLOUT };
	start_poll_list(&app->start, loop->fds + 2);
	return FDS_BEFORE + links_poll_list(&app->links, loop->fds + FDS_BEFORE, loop->fds_size - FDS_BEFORE);
}

/* One round. 0, or -1: it cannot go on */
static int serve(app_t *app, loop_t *loop)
{
	const int count = collect_fds(app, loop);
	int changed, rc;

	if (count < 0)
		return -1;
	rc = term_poll(loop->fds, count, next_timeout(app, loop));
	if (rc < 0 && errno != EINTR)
		return -1;
	/* after a signal nothing is known of the descriptors */
	if (rc < 0)
		memset(loop->fds, 0, (size_t)count * sizeof(*loop->fds));
	take_events(app, loop);
	if (loop->out.len && loop->fds[1].revents && term_write(&loop->out) < 0)
		return -1;
	changed = links_serve(&app->links, loop->fds + FDS_BEFORE, count - FDS_BEFORE, app_told, app);
	changed |= start_serve(app, loop->fds + 2, START_MAX);
	if (read_keys(app, loop, loop->fds[0].revents) < 0)
		return -1;
	changed |= links_check(&app->links);
	if (link_second() != loop->second) {
		loop->second = link_second();
		app_second(app);
		changed = 1;
	}
	loop->dirty |= changed;
	if (draw(app, loop) < 0)
		return -1;
	app_subscribe(app);
	return 0;
}

int main(int argc, char *argv[])
{
	const char *no_color = getenv("NO_COLOR"), *why;
	loop_t loop = { .dirty = 1 };
	static app_t app;
	int rc;

	rc = handle_options(&app, argc, argv);
	if (rc != 0)
		return rc > 0 ? 0 : 2;
	setlocale(LC_CTYPE, "");
	text_setup();
	app.screen.colours = !no_color || !no_color[0];
	signal(SIGPIPE, SIG_IGN);
	why = term_open();
	if (why) {
		fprintf(stderr, "%s: %s.\n", argv[0], why);
		app_free(&app);
		return 2;
	}
	if (draw(&app, &loop) == 0) {
		while (!app.quit && serve(&app, &loop) == 0)
			;
	}
	term_close(&loop.out);
	buffer_free(&loop.out);
	free(loop.fds);
	app_free(&app);
	return 0;
}
