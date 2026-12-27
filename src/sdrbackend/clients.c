/* The programs on the backend and their air time, on its control socket (clients.h) */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "../libcontrol/control.h"
#include "../libsdr/sdr_backend.h"
#include "clients.h"

static sdr_backend_t *backend;
static const char *backend_socket = "";

/* A component made for a slot or a frequency while it is in use */
typedef struct item {
	control_component_t	c;
	char			path[80];
	int			index;
	int			used;
	unsigned long		number;		/* of the registration */
	double			freq;		/* Hz */
} item_t;

static item_t clients[SDR_ENGINE_MAX_GROUPS], air[SDR_BACKEND_MAX_AIR];

/*
 * client/<name>/<slot>
 */

typedef struct client_status {
	int	dsp_rate, rx_channels, tx_channels;
	char	rx_freq[SDR_ENGINE_MAX_CHAN * 12 + 2], tx_freq[SDR_ENGINE_MAX_CHAN * 12 + 2];	/* as JSON */
	long	rx_dropped, tx_missing;
} client_status_t;

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(struct_name, member), .unit = field_unit, .help = field_help }

static const control_field_t client_fields[] = {
	FIELD(client_status_t, dsp_rate, CONTROL_INT, "S/s", "sample rate of its channels"),
	FIELD(client_status_t, rx_channels, CONTROL_INT, NULL, NULL),
	FIELD(client_status_t, tx_channels, CONTROL_INT, NULL, NULL),
	FIELD(client_status_t, rx_freq, CONTROL_LIST, "Hz", "of each channel"),
	FIELD(client_status_t, tx_freq, CONTROL_LIST, "Hz", "of each channel"),
	FIELD(client_status_t, rx_dropped, CONTROL_LONG, NULL, "samples that it did not take in time"),
	FIELD(client_status_t, tx_missing, CONTROL_LONG, NULL, "samples that it did not give in time"),
	{ .name = NULL }
};

static void put_frequencies(char *text, size_t size, const double *freq, int n)
{
	json_out_t item = { 0 };
	int i;

	for (i = 0; i < n; i++) {
		json_reset(&item);
		json_number(&item, NULL, freq[i]);
		json_list_add(text, size, &item);
	}
	json_free(&item);
}

static void client_get_status(void *obj, void *status)
{
	const item_t *item = obj;
	client_status_t *s = status;
	sdr_backend_client_t client;

	if (sdr_backend_get_client(backend, item->index, &client) < 0 || client.number != item->number)
		return;
	s->dsp_rate = client.dsp_rate;
	s->rx_channels = client.n_rx;
	s->tx_channels = client.n_tx;
	put_frequencies(s->rx_freq, sizeof(s->rx_freq), client.rx_freq, client.n_rx);
	put_frequencies(s->tx_freq, sizeof(s->tx_freq), client.tx_freq, client.n_tx);
	s->rx_dropped = client.rx_dropped;
	s->tx_missing = client.tx_missing;
}

/*
 * client
 */

typedef struct programs_cfg {
	int	tune;
} programs_cfg_t;

static programs_cfg_t programs_cfg = { .tune = 1 };

static const setting_t programs_settings[] = {
	{ .name = "tune", .type = SETTING_BOOL, .offset = offsetof(programs_cfg_t, tune), .def = 1, .range = SETTING_REFUSE, .apply = SETTING_LIVE,
	  .help = "a program gets another frequency when it asks for it; the device itself moves only for the only program on it" },
	{ .name = NULL }
};

static const char *choose_tune(const void *cfg, char *value, size_t len)
{
	const programs_cfg_t *c = cfg;

	snprintf(value, len, "%s", c->tune ? "yes" : "no");
	return "client-tune";
}

static const control_option_t programs_options[] = {
	{ .setting = "tune", .choose = choose_tune },
	{ .setting = NULL }
};

static void programs_get_cfg(void __attribute__((unused)) *obj, void *cfg)
{
	*(programs_cfg_t *)cfg = programs_cfg;
}

static int programs_apply(void __attribute__((unused)) *obj, const void *cfg, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	programs_cfg = *(const programs_cfg_t *)cfg;
	return 0;
}

int clients_set_tune(const char *text)
{
	if (strcmp(text, "yes") && strcmp(text, "no"))
		return -EINVAL;
	programs_cfg.tune = !strcmp(text, "yes");
	return 0;
}

int clients_tune(void)
{
	return programs_cfg.tune;
}

typedef struct programs_status {
	int	now;
	char	socket[108];
} programs_status_t;

static const control_field_t programs_fields[] = {
	FIELD(programs_status_t, now, CONTROL_INT, NULL, "programs on the backend"),
	FIELD(programs_status_t, socket, CONTROL_STRING, NULL, "what a program names with --sdr-backend to come here"),
	{ .name = NULL }
};

static void programs_get_status(void __attribute__((unused)) *obj, void *status)
{
	programs_status_t *s = status;
	sdr_backend_client_t client;
	int i;

	for (i = 0; i < SDR_ENGINE_MAX_GROUPS; i++)
		s->now += sdr_backend_get_client(backend, i, &client) == 0;
	snprintf(s->socket, sizeof(s->socket), "%s", backend_socket);
}

static const control_component_t programs = {
	.path = "client", .help = "the programs on this backend, each below it",
	.settings = programs_settings, .cfg_size = sizeof(programs_cfg_t), .get_cfg = programs_get_cfg, .apply = programs_apply,
	.options = programs_options,
	.status = programs_fields, .status_size = sizeof(programs_status_t), .get_status = programs_get_status,
};

/*
 * airtime/<Hz>
 */

typedef struct air_status {
	char	holder[32], who[160];
	double	length, held, unclaimed, overlap;
	int	waiting, programs, sending;
	long	grants, ended, forced;
} air_status_t;

static const control_field_t air_fields[] = {
	FIELD(air_status_t, holder, CONTROL_STRING, NULL, "the program that has the air time, empty: nobody"),
	FIELD(air_status_t, length, CONTROL_DOUBLE, "s", "of its grant, unknown: until it is released"),
	{ .name = "held", .type = CONTROL_DOUBLE, .offset = offsetof(air_status_t, held), .unit = "s", .ticks = 1, .help = "so far" },
	FIELD(air_status_t, waiting, CONTROL_INT, NULL, "programs in the queue"),
	FIELD(air_status_t, programs, CONTROL_INT, NULL, "with a channel on this frequency"),
	FIELD(air_status_t, sending, CONTROL_INT, NULL, "of them now"),
	FIELD(air_status_t, who, CONTROL_STRING, NULL, "names of those in the queue and those sending"),
	FIELD(air_status_t, grants, CONTROL_LONG, NULL, NULL),
	FIELD(air_status_t, ended, CONTROL_LONG, NULL, "grants whose length ran out"),
	FIELD(air_status_t, forced, CONTROL_LONG, NULL, "grants taken away"),
	FIELD(air_status_t, unclaimed, CONTROL_DOUBLE, "s", "sent without a grant"),
	FIELD(air_status_t, overlap, CONTROL_DOUBLE, "s", "two or more were sending"),
	{ .name = NULL }
};

static void air_get_status(void *obj, void *status)
{
	const item_t *item = obj;
	air_status_t *s = status;
	sdr_air_msg_t entry;

	s->length = s->held = NAN;
	if (sdr_backend_get_air(backend, item->index, &entry) < 0 || entry.freq != item->freq)
		return;
	snprintf(s->holder, sizeof(s->holder), "%s", entry.holder);
	snprintf(s->who, sizeof(s->who), "%s", entry.text);
	if (entry.holder[0]) {
		if (entry.ms)
			s->length = entry.ms / 1000.0;
		s->held = entry.held_s;
	}
	s->waiting = entry.waiting;
	s->programs = entry.tx_programs;
	s->sending = entry.sending;
	s->grants = entry.grants;
	s->ended = entry.ended;
	s->forced = entry.forced;
	s->unclaimed = entry.unclaimed_s;
	s->overlap = entry.overlap_s;
}

static int air_force_release(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	const item_t *item = obj;
	int rc;

	rc = sdr_backend_force_release(backend, item->freq, "control");
	if (rc == -ENOENT)
		snprintf(why, len, "nobody has the air time");
	return rc;
}

static const control_action_t air_actions[] = {
	{ .name = "force_release", .help = "take the air time from its holder; the next in the queue gets it", .run = air_force_release },
	{ .name = NULL }
};

/*
 * coming and going
 */

static void remove_item(item_t *item)
{
	if (item->used)
		control_remove_gone(&item->c);
	item->used = 0;
}

static void add_item(item_t *item, int index)
{
	char *p;

	/* a program chooses its name; a '.' ends a path */
	for (p = item->path; *p; p++) {
		if (*p == '.')
			*p = '_';
	}
	item->c.path = item->path;
	item->c.obj = item;
	item->index = index;
	item->used = control_add(&item->c) == 0;
}

void clients_control_poll(void)
{
	sdr_backend_client_t client;
	sdr_air_msg_t entry;
	item_t *item;
	int i, present;

	for (i = 0; i < SDR_ENGINE_MAX_GROUPS; i++) {
		item = &clients[i];
		present = sdr_backend_get_client(backend, i, &client) == 0;
		if (item->used && (!present || client.number != item->number))
			remove_item(item);
		if (!present || item->used)
			continue;
		item->number = client.number;
		item->c = (control_component_t){
			.help = "a program on this backend", .kind = "client",
			.status = client_fields, .status_size = sizeof(client_status_t), .get_status = client_get_status,
		};
		snprintf(item->path, sizeof(item->path), "client/%s", client.label);
		add_item(item, i);
	}
	for (i = 0; i < SDR_BACKEND_MAX_AIR; i++) {
		item = &air[i];
		present = sdr_backend_get_air(backend, i, &entry) == 0;
		if (item->used && (!present || entry.freq != item->freq))
			remove_item(item);
		if (!present || item->used)
			continue;
		item->freq = entry.freq;
		item->c = (control_component_t){
			.help = "who may send on this frequency", .kind = "airtime",
			.status = air_fields, .status_size = sizeof(air_status_t), .get_status = air_get_status, .actions = air_actions,
		};
		snprintf(item->path, sizeof(item->path), "airtime/%.0f", entry.freq);
		add_item(item, i);
	}
}

void clients_control_start(struct sdr_backend *b, const char *socket)
{
	backend = b;
	backend_socket = socket;
	control_program(NULL, "backend");
	control_add(&programs);
	clients_control_poll();
}

void clients_control_stop(void)
{
	int i;

	for (i = 0; i < SDR_ENGINE_MAX_GROUPS; i++)
		remove_item(&clients[i]);
	for (i = 0; i < SDR_BACKEND_MAX_AIR; i++)
		remove_item(&air[i]);
	control_remove(&programs);
	backend = NULL;
}
