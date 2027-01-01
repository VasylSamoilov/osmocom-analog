/* Programs started and stopped from the console (start.h) */

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
#include "../libconsole/print.h"
#include "app.h"

#define RADIOS_FILE	".osmocom/analog/web-radios.json"	/* below the home directory, as osmo-web has it */
#define BACKEND		"osmo-sdr-backend"

void start_defaults(start_t *start, const char *dir)
{
	const char *home = getenv("HOME");
	char *slash;
	ssize_t n;

	if (!start->bin_dir[0]) {
		n = readlink("/proc/self/exe", start->bin_dir, sizeof(start->bin_dir) - 1);
		start->bin_dir[n > 0 ? n : 0] = '\0';
		slash = strrchr(start->bin_dir, '/');
		if (slash)
			*slash = '\0';
	}
	if (!start->radios_file[0] && home && (size_t)snprintf(start->radios_file, sizeof(start->radios_file), "%s/" RADIOS_FILE, home) >= sizeof(start->radios_file))
		start->radios_file[0] = '\0';
	snprintf(start->dir, sizeof(start->dir), "%s", dir);
	snprintf(start->log_dir, sizeof(start->log_dir), "%s/log", dir);
}

void start_free(start_t *start)
{
	int i;

	input_free(&start->line);
	doc_free(&start->radios);
	for (i = 0; i < START_MAX; i++) {
		if (start->list[i].keeper.pid && start->list[i].keeper.fd >= 0)
			close(start->list[i].keeper.fd);
	}
}

/*
 * The radios
 */

/* The sample rate of a running radio in this direction, "": it has none */
static const char *running_rate(const link_t *link, const char *side)
{
	const json_node_t *rate = model_value(&link->model, strcmp(side, "rx") ? "sdr/tx" : "sdr/rx", "stream_rate");

	return (rate && rate->type == JSON_NUMBER) ? rate->text : "";
}

int start_sources(const start_t *start, const links_t *links, const char *side, source_t *sources)
{
	const json_node_t *radio;
	const link_t *link;
	int i, count = 1;

	memset(&sources[0], 0, sizeof(sources[0]));
	snprintf(sources[0].label, sizeof(sources[0].label), "nothing");
	for (i = 0; i < links->count && count < SOURCES_MAX; i++) {
		link = links->list[i];
		if (link->tcp || !link->ready || strncmp(link->name, BACKEND, strlen(BACKEND)) || !running_rate(link, side)[0])
			continue;
		memset(&sources[count], 0, sizeof(sources[count]));
		snprintf(sources[count].key, sizeof(sources[count].key), "run:%.70s", link->name);
		snprintf(sources[count].label, sizeof(sources[count].label), "%.90s (running)", link->name);
		sources[count++].running = link;
	}
	for (i = 0; (radio = radios_at(&start->radios, i)) && count < SOURCES_MAX; i++) {
		if (!radio_has(radio, side))
			continue;
		memset(&sources[count], 0, sizeof(sources[count]));
		snprintf(sources[count].key, sizeof(sources[count].key), "radio:%.60s", text_of(radio, "id"));
		snprintf(sources[count].label, sizeof(sources[count].label), "%.100s", text_of(radio, "name"));
		sources[count++].radio = radio;
	}
	return count;
}

int start_chosen(const source_t *sources, int count, const char *key)
{
	int i;

	for (i = count - 1; i > 0 && strcmp(sources[i].key, key); i--)
		;
	return i;
}

/* The options for a running radio. 0, or -1 with the reason */
static int add_running(args_t *args, const source_t *rx, const source_t *tx, char *why, size_t size)
{
	const link_t *link = rx->running ? rx->running : tx->running;
	const json_node_t *where = model_value(&link->model, "client", "socket");

	if (rx->radio || tx->radio || (rx->running && tx->running && rx->running != tx->running)) {
		snprintf(why, size, "A running radio is not used together with another one.");
		return -1;
	}
	if (!where || !where->text || !where->text[0]) {
		snprintf(why, size, "%.100s has not told its socket yet.", link->name);
		return -1;
	}
	args_option(args, "--sdr-backend", where->text);
	args_option(args, "--sdr-samplerate", running_rate(link, rx->running ? "rx" : "tx"));
	return 0;
}

static int add_radios(const start_t *start, const links_t *links, args_t *args, char *why, size_t size)
{
	source_t *list = calloc(2 * SOURCES_MAX, sizeof(*list)), *rx, *tx;
	int rc = 0;

	if (!list) {
		snprintf(why, size, "%s", strerror(ENOMEM));
		return -1;
	}
	rx = &list[start_chosen(list, start_sources(start, links, "rx", list), start->rx)];
	tx = &list[SOURCES_MAX + start_chosen(list + SOURCES_MAX, start_sources(start, links, "tx", list + SOURCES_MAX), start->tx)];
	if (rx->running || tx->running) {
		rc = add_running(args, rx, tx, why, size);
	} else if (rx->radio && rx->radio == tx->radio && radio_is_half(rx->radio)) {
		snprintf(why, size, "%.100s is half duplex: choose another radio for one direction.", rx->label);
		rc = -1;
	} else {
		radio_args(args, rx->radio, tx->radio, 1);
	}
	free(list);
	return rc;
}

/*
 * The command line
 */

int start_compose(const start_t *start, const links_t *links, args_t *args, char *why, size_t size)
{
	char *copy = strdup(input_text(&start->line)), *words[LINE_WORDS_MAX];
	int count = copy ? line_divide(copy, words) : -1, i, rc = -1;

	memset(args, 0, sizeof(*args));
	why[0] = '\0';
	for (i = 0; i < count; i++)
		args_add(args, words[i]);
	if (count < 0)
		snprintf(why, size, "A quote has no end, or the line has too many words.");
	else if (!count)
		snprintf(why, size, "Type a program and its options.");
	else if (!child_program_known(words[0]))
		snprintf(why, size, "'%.60s' is no program that is started here.", words[0]);
	else
		rc = add_radios(start, links, args, why, size);
	if (!rc && args->failed) {
		snprintf(why, size, "There are too many options.");
		rc = -1;
	}
	free(copy);
	return rc;
}

const started_t *start_run(start_t *start, const args_t *args, char *why, size_t size)
{
	started_t *started = NULL;
	char path[512];
	int i, rc;

	for (i = 0; i < START_MAX && !started; i++) {
		if (!start->list[i].keeper.pid)
			started = &start->list[i];
	}
	if (!started) {
		snprintf(why, size, "%d programs run already that were started here.", START_MAX);
		return NULL;
	}
	rc = child_program_path(path, sizeof(path), start->bin_dir, args->list[0]);
	/* before the first program runs the directory may be missing */
	if (!rc && mkdir(start->dir, 0700) < 0 && errno != EEXIST)
		rc = -errno;
	if (!rc)
		rc = keeper_start(&started->keeper, path, args->list, start->log_dir);
	if (rc < 0) {
		memset(started, 0, sizeof(*started));
		snprintf(why, size, "%.60s is not started: %s", args->list[0], strerror(-rc));
		return NULL;
	}
	snprintf(started->program, sizeof(started->program), "%s", args->list[0]);
	return started;
}

started_t *start_find(start_t *start, long pid)
{
	int i;

	for (i = 0; i < START_MAX; i++) {
		if (pid > 0 && start->list[i].keeper.pid == pid && start->list[i].keeper.fd >= 0)
			return &start->list[i];
	}
	return NULL;
}

int start_poll_list(const start_t *start, struct pollfd *fds)
{
	int i;

	for (i = 0; i < START_MAX; i++)
		fds[i] = (struct pollfd){ .fd = start->list[i].keeper.pid ? start->list[i].keeper.fd : -1, .events = POLLIN };
	return START_MAX;
}

started_t *start_ended(start_t *start, const struct pollfd *fds, int count)
{
	int i;

	for (i = 0; i < count && i < START_MAX; i++) {
		if (fds[i].revents && start->list[i].keeper.pid && keeper_ended(&start->list[i].keeper))
			return &start->list[i];
	}
	return NULL;
}

void start_forget(started_t *started)
{
	memset(started, 0, sizeof(*started));
}
