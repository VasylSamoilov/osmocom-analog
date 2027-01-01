/* The radios of osmo-web and their options (radios.h), the same as its pages make of them */

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
#include "../libconsole/print.h"
#include "radios.h"

#define FILE_BYTES_MAX	(256 << 10)
#define VALUE_MAX	1024
#define NAME_MAX_LEN	40		/* of an option */

/*
 * Arguments
 */

void args_add(args_t *args, const char *text)
{
	if (args->count < CHILD_ARGS_MAX)
		args->list[args->count] = strdup(text);
	if (args->count < CHILD_ARGS_MAX && args->list[args->count])
		args->count++;
	else
		args->failed = 1;
}

void args_option(args_t *args, const char *name, const char *value)
{
	char text[VALUE_MAX];
	size_t len;

	while (isspace((unsigned char)*value))
		value++;
	if (strlen(value) >= sizeof(text)) {
		args->failed = 1;
		return;
	}
	len = (size_t)snprintf(text, sizeof(text), "%s", value);
	while (len && isspace((unsigned char)text[len - 1]))
		text[--len] = '\0';
	if (!len)
		return;
	args_add(args, name);
	args_add(args, text);
}

void args_free(args_t *args)
{
	while (args->count)
		free(args->list[--args->count]);
	memset(args, 0, sizeof(*args));
}

/* A text that holds several arguments with blanks between them */
static void add_words(args_t *args, const char *text)
{
	char *copy = strdup(text), *word, *rest = NULL;

	if (!copy)
		args->failed = 1;
	for (word = copy ? strtok_r(copy, " \t\r\n", &rest) : NULL; word; word = strtok_r(NULL, " \t\r\n", &rest))
		args_add(args, word);
	free(copy);
}

/*
 * The file
 */

int radios_load(doc_t *doc, const char *path)
{
	const json_node_t *list, *n;
	struct stat st;
	char *text = NULL;
	ssize_t len = -1;
	int fd, rc;

	doc_free(doc);
	fd = open(path, O_RDONLY | O_CLOEXEC | O_NONBLOCK);
	if (fd < 0)
		return (errno == ENOENT) ? 0 : -errno;
	if (fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_size <= FILE_BYTES_MAX)
		text = malloc((size_t)st.st_size + 1);
	if (text)
		len = read(fd, text, (size_t)st.st_size);
	close(fd);
	if (len < 0) {
		free(text);
		return -EIO;
	}
	text[len] = '\0';
	rc = doc_read(doc, text);
	list = (rc < 0) ? NULL : json_get(doc->nodes, "radios");
	for (n = list ? list->child : NULL; n && n->type == JSON_OBJECT; n = n->next)
		;
	if (list && list->type == JSON_ARRAY && !n)
		return 0;
	doc_free(doc);
	return -EINVAL;
}

const json_node_t *radios_at(const doc_t *doc, int index)
{
	const json_node_t *list = doc->nodes ? json_get(doc->nodes, "radios") : NULL;
	const json_node_t *n = list ? list->child : NULL;

	while (n && index-- > 0)
		n = n->next;
	return n;
}

/*
 * What a radio can do
 */

static int is(const json_node_t *radio, const char *key, const char *value)
{
	return !strcmp(text_of(radio, key), value);
}

/* The member <side><name>, as rxgain */
static const char *side_text(const json_node_t *radio, const char *side, const char *name)
{
	char key[20];

	snprintf(key, sizeof(key), "%s%s", side, name);
	return text_of(radio, key);
}

/* Reached through UHD or SoapySDR, whose devices can have both directions */
static int is_live(const json_node_t *radio)
{
	return is(radio, "driver", "uhd") || is(radio, "driver", "soapy");
}

/* What was read from the device, NULL: nothing yet */
static const json_node_t *parameters(const json_node_t *radio)
{
	const json_node_t *n = json_get(radio, "parameters");

	return (n && n->type == JSON_OBJECT) ? n : NULL;
}

/* "full", "half", "rx", "tx" or "none"; "full" while it is not known */
static const char *duplex(const json_node_t *radio)
{
	const json_node_t *read = parameters(radio), *rx, *tx;
	int has_rx, has_tx;

	if (is(radio, "driver", "rtl"))
		return "rx";
	if (is(radio, "driver", "rpitx"))
		return "tx";
	if (is(radio, "driver", "file")) {
		has_rx = text_of(radio, "rxfile")[0] != '\0';
		has_tx = text_of(radio, "txfile")[0] != '\0';
	} else if (!read) {
		return "full";
	} else if (json_get_string(read, "duplex") && text_of(read, "duplex")[0]) {
		return text_of(read, "duplex");
	} else {
		rx = json_get(read, "rx");
		tx = json_get(read, "tx");
		has_rx = rx && rx->type != JSON_NULL;
		has_tx = tx && tx->type != JSON_NULL;
	}
	return (has_rx && has_tx) ? "full" : has_rx ? "rx" : has_tx ? "tx" : "none";
}

int radio_is_half(const json_node_t *radio)
{
	return !strcmp(duplex(radio), "half");
}

int radio_has(const json_node_t *radio, const char *side)
{
	const char *can = duplex(radio), *other = strcmp(side, "rx") ? "rx" : "tx";

	if (!strcmp(can, "full"))
		return is(radio, "driver", "file") || !is(radio, "use", other);
	return !strcmp(can, "half") || !strcmp(can, side);
}

/* How its clock is corrected: "none", "stored" or "ppm" */
static const char *correction(const json_node_t *radio)
{
	const char *text = text_of(radio, "correction"), *ppm = text_of(radio, "ppm");

	if (text[0])
		return text;
	return ppm[strspn(ppm, " \t")] ? "ppm" : "none";
}

/* Whether the device gives time stamps, as "true", "false" or "null"; "": not read */
static const char *time_stamps(const json_node_t *radio)
{
	const json_node_t *read = parameters(radio), *n = read ? json_get(read, "time_stamps") : NULL;

	return !n ? "" : n->type == JSON_NULL ? "null" : n->text;
}

/*
 * Options
 */

/* One radio for the directions that are wanted */
static void one_radio(args_t *args, const json_node_t *radio, int rx, int tx, int rx_clock)
{
	const int live = is_live(radio), has_rx = radio_has(radio, "rx"), has_tx = radio_has(radio, "tx");
	const int offered = live && (!strcmp(time_stamps(radio), "true") || !strcmp(time_stamps(radio), "null")) && strcmp(duplex(radio), "rx");
	const char *stamps = offered ? text_of(radio, "timestamps") : "";
	const int timed = strcmp(stamps, "0") && strcmp(time_stamps(radio), "false");
	const char *only = "";
	char name[NAME_MAX_LEN];

	if (live && has_rx != has_tx)
		only = has_rx ? "rx" : "tx";
	else if (live && radio_is_half(radio) && rx != tx)
		only = rx ? "rx" : "tx";
	rx = rx && has_rx;
	tx = tx && has_tx && !is(radio, "driver", "rpitx");
	if (live) {
		snprintf(name, sizeof(name), "--sdr-%s", text_of(radio, "driver"));
		args_add(args, name);
		args_option(args, "--sdr-device-args", text_of(radio, "args"));
	} else if (is(radio, "driver", "rtl")) {
		args_add(args, "--sdr-rx-rtl");
		args_option(args, "--sdr-rx-device-args", text_of(radio, "args"));
	} else if (is(radio, "driver", "rpitx")) {
		args_add(args, "--sdr-tx-rpitx");
	} else {
		args_option(args, "--sdr-rx-file", text_of(radio, "rxfile"));
		args_option(args, "--sdr-tx-file", text_of(radio, "txfile"));
	}
	if (only[0])
		args_add(args, strcmp(only, "rx") ? "--sdr-tx-only" : "--sdr-rx-only");
	else
		args_option(args, "--sdr-timestamps", stamps);
	if (live)
		args_option(args, "--sdr-clock-source", text_of(radio, "clock"));
	args_option(args, "--sdr-samplerate", text_of(radio, "rate"));
	if (!is(radio, "driver", "file")) {
		if (rx)
			args_option(args, "--sdr-rx-gain", text_of(radio, "rxgain"));
		if (tx)
			args_option(args, "--sdr-tx-gain", text_of(radio, "txgain"));
		if (rx || (rx_clock && live && !only[0] && has_rx && timed))
			args_option(args, "--sdr-rx-antenna", text_of(radio, "rxant"));
		if (tx)
			args_option(args, "--sdr-tx-antenna", text_of(radio, "txant"));
		if (!strcmp(correction(radio), "ppm"))
			args_option(args, "--sdr-ppm", text_of(radio, "ppm"));
		if (!strcmp(correction(radio), "stored"))
			args_add(args, "--sdr-calibration-apply");
	}
	add_words(args, text_of(radio, "more"));
}

static int is_stored(const json_node_t *radio)
{
	return !is(radio, "driver", "file") && !strcmp(correction(radio), "stored");
}

/* An option of one direction: --sdr-<side>-<name> */
static void side_option(args_t *args, const char *side, const char *name, const char *value)
{
	char option[NAME_MAX_LEN];

	snprintf(option, sizeof(option), "--sdr-%s-%s", side, name);
	args_option(args, option, value);
}

/* One of two radios. stored: the one option for the stored correction is given for both, so a radio that is not to
 * have it gets a correction of 0. */
static void side_radio(args_t *args, const json_node_t *radio, const char *side, int stored)
{
	const char *ppm = !strcmp(correction(radio), "ppm") ? text_of(radio, "ppm") : "";
	char option[NAME_MAX_LEN];

	if (is(radio, "driver", "file")) {
		side_option(args, side, "file", side_text(radio, side, "file"));
		side_option(args, side, "samplerate", text_of(radio, "rate"));
		return;
	}
	snprintf(option, sizeof(option), "--sdr-%s-%s", side, text_of(radio, "driver"));
	args_add(args, option);
	side_option(args, side, "device-args", text_of(radio, "args"));
	if (is_live(radio))
		side_option(args, side, "clock-source", text_of(radio, "clock"));
	side_option(args, side, "samplerate", text_of(radio, "rate"));
	if (!is(radio, "driver", "rpitx")) {
		side_option(args, side, "gain", side_text(radio, side, "gain"));
		side_option(args, side, "antenna", side_text(radio, side, "ant"));
	}
	if (ppm[strspn(ppm, " \t")])
		side_option(args, side, "ppm", ppm);
	else if (stored && !is_stored(radio))
		side_option(args, side, "ppm", "0");
}

void radio_args(args_t *args, const json_node_t *rx, const json_node_t *tx, int rx_clock)
{
	int stored;

	if (!rx && !tx)
		return;
	if (!rx || !tx || rx == tx) {
		one_radio(args, rx ? rx : tx, rx != NULL, tx != NULL, rx_clock);
		return;
	}
	stored = is_stored(rx) || is_stored(tx);
	side_radio(args, rx, "rx", stored);
	side_radio(args, tx, "tx", stored);
	if (stored)
		args_add(args, "--sdr-calibration-apply");
	add_words(args, text_of(rx, "more"));
	add_words(args, text_of(tx, "more"));
}
