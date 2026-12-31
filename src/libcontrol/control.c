/* The control socket of a program: its settings, status and actions as JSON lines (control.h) */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <regex.h>
#include <limits.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <dirent.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "../liblogging/logging.h"
#include "control.h"
#include "history.h"
#include "private.h"
#include "stream.h"

#define MAX_CLIENTS	16
#define MAX_LINE	65536		/* a request (bytes) */
#define MAX_NODES	512		/* values in a request */
#define MAX_OUTPUT	(4 << 20)	/* what a client has not taken yet (bytes) */
#define MAX_REQUESTS	16		/* of one client in one pass */
#define POLL_INTERVAL	0.005		/* the sockets are looked at this often (s) */
#define MIN_EVERY	0.05		/* the shortest interval of a subscription (s) */
#define DEFAULT_EVERY	0.1
#define MAX_HOLDS	8		/* streams of one client */
#define CHUNK_BYTES	65536		/* the largest part of a stream over TCP */
#define MAX_CHUNKS	64		/* to one client in one pass */
#define STREAM_SECONDS	1.0		/* that a reader may be late */
#define CLOSING_SECONDS	5.0		/* that a client may take for its last lines (s) */
#define IDLE_SECONDS	30.0		/* a connection that has sent no request is closed after this time (s) */
#define STOP_SECONDS	0.2		/* that the end of the program waits for all clients together (s) */

/* A component as offered; the number tells it from another one offered later in its place */
typedef struct entry {
	struct entry			*next;
	const control_component_t	*c;
	unsigned long			number;
	char				*base;		/* the settings at the start or as saved */
	int				untold;		/* offered or changed since the last pass: clients are told at the next one */
} entry_t;

/* What a client was told last about a component: its settings, then its status */
typedef struct seen {
	struct seen	*next;
	unsigned long	number;
	char		*path;
	size_t		cfg_size;
	char		data[];
} seen_t;

typedef struct subscription {
	struct subscription	*next;
	char			*addr;
	size_t			path_len;	/* of addr: the path */
	const char		*field;		/* in addr: the name of the one value, NULL: all values */
	double			every, due;
	int			is_due;		/* in the pass that runs */
} subscription_t;

typedef struct client {
	int		fd;		/* -1: this place is free */
	char		*in;		/* MAX_LINE bytes and a terminator */
	size_t		in_len;
	json_out_t	out;
	size_t		sent;		/* of out */
	json_out_t	later;		/* events that wait for the answer of the request that runs */
	int		in_line;	/* the last byte sent was not the end of a line */
	int		closing;	/* when all output is sent */
	double		close_at;	/* closing: at this time at the latest */
	int		eof;		/* the client has closed its sending side */
	double		since;		/* the time of the connection */
	int		asked;		/* a request has arrived */
	unsigned long	events;
	subscription_t	*subscriptions;
	seen_t		*seen;		/* one copy for all subscriptions */
	int		local;		/* a Unix socket: descriptors can be passed */
	int		admitted;	/* over TCP: the first request was hello with the secret */
	control_stream_t *holds[MAX_HOLDS];	/* NULL: this place is free */
	struct {
		size_t	at;		/* in out: the first byte of the answer that it belongs to */
		int	fd;
	} passing[MAX_HOLDS];		/* descriptors to be sent, in their order */
	int		passing_n;
	/* over TCP: the connection has become the one of this stream */
	stream_reader_t	feed;
	int		feed_ended;	/* what is in the ring is still sent */
	char		*chunk;		/* CHUNK_BYTES */
	size_t		chunk_len, chunk_sent;
	stream_writer_t	input;		/* the client sends the chunks of a stream to the program, they are written here */
} client_t;

static entry_t *entries;
static unsigned long entry_number;
static int untold_n;		/* entries that are untold */
static client_t clients[MAX_CLIENTS];
static int listen_fd = -1;
static char *where_text, *unlink_path;
static char program_name[64], program_version[64];
static char secret[CONTROL_SECRET_LEN + 1];	/* of the TCP socket */
static double next_poll;
static client_t *asking;	/* its action or change of settings runs now, NULL: none */

/*
 * Components
 */

static void end_streams(const control_component_t *c);
static void tell_removed(const entry_t *e, int read);

static entry_t *find_entry(const char *path, size_t len)
{
	entry_t *e;

	for (e = entries; e; e = e->next) {
		if (!strncmp(e->c->path, path, len) && !e->c->path[len])
			return e;
	}
	return NULL;
}

/* The name of one address must be one thing: a setting, a status field, an action, an event or a stream.
 * Returns the first name that a component has twice, NULL: none. */
static const char *name_twice(const control_component_t *c)
{
	const char *names[256];
	const setting_t *s;
	const control_field_t *f;
	const control_action_t *a;
	const control_event_t *e;
	const control_stream_t *st;
	int n = 0, i, k;

	for (s = c->settings; s && s->name && n < 256; s++)
		names[n++] = s->name;
	for (f = c->status; f && f->name && n < 256; f++)
		names[n++] = f->name;
	for (a = c->actions; a && a->name && n < 256; a++)
		names[n++] = a->name;
	for (e = c->events; e && e->name && n < 256; e++)
		names[n++] = e->name;
	for (st = c->streams; st && st->name && n < 256; st++)
		names[n++] = st->name;
	for (i = 1; i < n; i++) {
		for (k = 0; k < i; k++) {
			if (!strcmp(names[i], names[k]))
				return names[i];
		}
	}
	return NULL;
}

int control_has(const char *path)
{
	return find_entry(path, strlen(path)) != NULL;
}

int control_add(const control_component_t *component)
{
	entry_t *e, **link;
	const char *twice;

	if (!component->path || !component->path[0] || strchr(component->path, '.'))
		return -EINVAL;
	if (find_entry(component->path, strlen(component->path)))
		return -EEXIST;
	twice = name_twice(component);
	if (twice) {
		LOGP(DCONTROL, LOGL_ERROR, "Control socket: '%s' is not offered, the name '%s' is used twice in it.\n", component->path, twice);
		return -EINVAL;
	}
	e = calloc(1, sizeof(*e));
	if (!e)
		return -ENOMEM;
	if (component->settings) {
		e->base = calloc(1, component->cfg_size + 1);
		if (!e->base) {
			free(e);
			return -ENOMEM;
		}
		component->get_cfg(component->obj, e->base);
	}
	e->c = component;
	e->number = ++entry_number;
	e->untold = 1;
	untold_n++;
	for (link = &entries; *link; link = &(*link)->next)
		;
	*link = e;
	return 0;
}

static void remove_entry(const control_component_t *component, int read)
{
	entry_t *e, **link;

	for (link = &entries; (e = *link); link = &e->next) {
		if (e->c == component) {
			end_streams(component);
			tell_removed(e, read);
			untold_n -= e->untold;
			*link = e->next;
			free(e->base);
			free(e);
			return;
		}
	}
}

void control_remove(const control_component_t *component)
{
	remove_entry(component, 1);
}

void control_remove_gone(const control_component_t *component)
{
	remove_entry(component, 0);
}

/* The component's path is the address, or below it; an empty address is above all */
static int is_below(const char *path, const char *addr)
{
	size_t len = strlen(addr);

	return !len || (!strncmp(path, addr, len) && (!path[len] || path[len] == '/'));
}

static int same_setting(const setting_t *s, const void *a, const void *b)
{
	const char *p = (const char *)a + s->offset, *q = (const char *)b + s->offset;

	if (s->type == SETTING_STRING)
		return !strcmp(p, q);
	return !memcmp(p, q, (s->type == SETTING_DOUBLE) ? sizeof(double) : sizeof(int));
}

static void copy_setting(const setting_t *s, void *to, const void *from)
{
	size_t size = (s->type == SETTING_STRING) ? (size_t)s->max : (s->type == SETTING_DOUBLE) ? sizeof(double) : sizeof(int);

	memcpy((char *)to + s->offset, (const char *)from + s->offset, size);
}

int control_changed_settings(void (*give)(void *arg, const control_component_t *component, const setting_t *s, const void *cfg), void *arg)
{
	const entry_t *e;
	const setting_t *s;
	int count = 0;
	char *cfg;

	for (e = entries; e; e = e->next) {
		cfg = (e->c->settings && !e->c->not_own) ? calloc(1, e->c->cfg_size + 1) : NULL;
		if (!cfg)
			continue;
		e->c->get_cfg(e->c->obj, cfg);
		for (s = e->c->settings; s->name; s++) {
			if (same_setting(s, e->base, cfg))
				continue;
			count++;
			if (give)
				give(arg, e->c, s, cfg);
		}
		free(cfg);
	}
	return count;
}

void control_setting_saved(const control_component_t *component, const setting_t *s, const void *cfg)
{
	const entry_t *e;

	for (e = entries; e; e = e->next) {
		if (e->c == component)
			copy_setting(s, e->base, cfg);
	}
}

/* The component and the name of an address <path>.<name>; NULL if there is no such component */
static const control_component_t *split_address(const char *addr, const char **name)
{
	const char *dot = strrchr(addr, '.');
	entry_t *e;

	if (!dot)
		return NULL;
	e = find_entry(addr, dot - addr);
	*name = dot + 1;
	return e ? e->c : NULL;
}

static const control_field_t *find_field(const control_component_t *c, const char *name)
{
	const control_field_t *f;

	for (f = c->status; f && f->name; f++) {
		if (!strcmp(f->name, name))
			return f;
	}
	return NULL;
}

static const setting_t *find_setting(const control_component_t *c, const char *name)
{
	return c->settings ? setting_find(c->settings, name) : NULL;
}

static enum setting_apply apply_class(const control_component_t *c, const setting_t *s)
{
	if (!c->apply)
		return SETTING_RESTART;
	return c->apply_class ? c->apply_class(c->obj, s) : s->apply;
}

/* The settings and the status of a component in one block, to be freed */
static char *read_component(const control_component_t *c, size_t *cfg_size, size_t *size)
{
	/* the status is behind the settings, on an address for any type */
	size_t offset = (c->settings ? c->cfg_size + 15 : 0) & ~(size_t)15;
	char *data;

	*cfg_size = offset;
	*size = offset + (c->status ? c->status_size : 0);
	data = calloc(1, *size + 1);
	if (!data)
		return NULL;
	if (c->settings)
		c->get_cfg(c->obj, data);
	if (c->status)
		c->get_status(c->obj, data + offset);
	return data;
}

/*
 * Values
 */

static void write_setting(json_out_t *out, const char *key, const setting_t *s, const void *cfg)
{
	const char *p = (const char *)cfg + s->offset;
	char text[32];

	switch (s->type) {
	case SETTING_BOOL:
		json_bool(out, key, *(const int *)p);
		break;
	case SETTING_INT:
		json_integer(out, key, *(const int *)p);
		break;
	case SETTING_DOUBLE:
		json_number(out, key, *(const double *)p);
		break;
	case SETTING_STRING:
		json_string(out, key, p);
		break;
	default:
		setting_format(s, cfg, text, sizeof(text));
		json_string(out, key, text);
	}
}

static const char *choice(const char *const *choices, int index)
{
	int i;

	for (i = 0; choices && choices[i]; i++) {
		if (i == index)
			return choices[i];
	}
	return NULL;
}

static void write_field(json_out_t *out, const char *key, const control_field_t *f, const void *status)
{
	const char *p = (const char *)status + f->offset;

	switch (f->type) {
	case CONTROL_BOOL:
		if (*(const int *)p < 0)
			json_text(out, key, "null");
		else
			json_bool(out, key, *(const int *)p);
		break;
	case CONTROL_INT:
		json_integer(out, key, *(const int *)p);
		break;
	case CONTROL_LONG:
		json_integer(out, key, *(const long *)p);
		break;
	case CONTROL_ULONG:
		json_integer(out, key, *(const unsigned long *)p);
		break;
	case CONTROL_DOUBLE:
	case CONTROL_TIME:
		json_number(out, key, *(const double *)p);
		break;
	case CONTROL_ENUM:
		json_string(out, key, choice(f->choices, *(const int *)p));
		break;
	case CONTROL_STRING:
		json_string(out, key, p);
		break;
	case CONTROL_TEXT:
		json_string(out, key, *(const char *const *)p);
		break;
	case CONTROL_LIST:
		json_text(out, key, *p ? p : "[]");
		break;
	case CONTROL_JSON:
		json_text(out, key, *p ? p : "null");
		break;
	}
}

static int same_field(const control_field_t *f, const void *a, const void *b)
{
	const char *p = (const char *)a + f->offset, *q = (const char *)b + f->offset;

	switch (f->type) {
	case CONTROL_LONG:
	case CONTROL_ULONG:
		return !memcmp(p, q, sizeof(long));
	case CONTROL_DOUBLE:
	case CONTROL_TIME:
		return !memcmp(p, q, sizeof(double));
	case CONTROL_STRING:
	case CONTROL_LIST:
	case CONTROL_JSON:
		return !strcmp(p, q);
	case CONTROL_TEXT:
		p = *(const char *const *)p;
		q = *(const char *const *)q;
		return p == q || (p && q && !strcmp(p, q));
	default:
		return !memcmp(p, q, sizeof(int));
	}
}

/* Copy the values of a request into a settings struct, each as the command line would.
 * 0 or -errno with the reason in why; notices are collected in notice. */
static int take_value(const setting_t *s, void *cfg, const json_node_t *value, char *why, size_t len, json_out_t *notice)
{
	char text[256] = "";
	int rc;

	if (value->type != JSON_STRING && value->type != JSON_NUMBER && value->type != JSON_BOOL) {
		snprintf(why, len, "%s: a string, a number, true or false expected", s->name);
		return -EINVAL;
	}
	rc = setting_parse(s, cfg, value->text, text, sizeof(text));
	if (rc < 0) {
		if (text[0])
			snprintf(why, len, "%s", text);
		else
			snprintf(why, len, "%s: '%.100s' is not a value of it", s->name, value->text);
		return rc;
	}
	if (text[0])
		json_string(notice, NULL, text);
	return 0;
}

/*
 * Answers
 */

const char *control_errno_name(int err)
{
	static const struct {
		int		err;
		const char	*name;
	} names[] = {
		{ EINVAL, "EINVAL" }, { ERANGE, "ERANGE" }, { EBUSY, "EBUSY" }, { ENOENT, "ENOENT" },
		{ EAGAIN, "EAGAIN" }, { ENOTSUP, "ENOTSUP" }, { ENODEV, "ENODEV" }, { ENODATA, "ENODATA" },
		{ EIO, "EIO" }, { ENOMEM, "ENOMEM" }, { EPERM, "EPERM" }, { EACCES, "EACCES" },
		{ EEXIST, "EEXIST" }, { E2BIG, "E2BIG" }, { ENOSPC, "ENOSPC" }, { ETIMEDOUT, "ETIMEDOUT" },
	};
	size_t i;

	err = abs(err);
	for (i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		if (names[i].err == err)
			return names[i].name;
	}
	return "EIO";
}

/* Open the answer to a request: its id and whether it was done */
static void answer(json_out_t *out, const json_node_t *request, int ok)
{
	const json_node_t *id = json_get(request, "id");

	json_open(out, NULL, '{');
	if (id && id->type != JSON_OBJECT && id->type != JSON_ARRAY)
		json_copy(out, "id", id);
	json_bool(out, "ok", ok);
}

static void answer_end(json_out_t *out)
{
	json_close(out, '}');
	json_newline(out);
}

static void answer_error(json_out_t *out, const json_node_t *request, int err, const char *reason)
{
	answer(out, request, 0);
	json_string(out, "error", control_errno_name(err));
	json_string(out, "reason", reason);
	answer_end(out);
}

static void answer_no_address(json_out_t *out, const json_node_t *request, const char *addr)
{
	char why[160];

	snprintf(why, sizeof(why), "nothing at '%.100s'", addr);
	answer_error(out, request, ENOENT, why);
}

/* The collected notices, if there are any */
static void answer_notices(json_out_t *out, json_out_t *notices)
{
	if (notices->len > 1 && !notices->nomem) {
		json_node_t text = { .type = JSON_NUMBER, .text = notices->text };

		json_close(notices, ']');
		json_copy(out, "notice", &text);
	}
}

/*
 * Operations
 */

static const char *program_root(void);
static const char *program_kind(void);

/* The path is "<root of the program>/<word>" */
static int below_root(const char *path, const char *word)
{
	size_t n = strlen(program_root());

	return n && !strncmp(path, program_root(), n) && path[n] == '/' && !strcmp(path + n + 1, word);
}

#define LIMITS_MAX	8

static struct {
	const char	*name;
	long		most;
} limits[LIMITS_MAX];

void control_limit(const char *name, long most)
{
	int i;

	for (i = 0; i < LIMITS_MAX; i++) {
		if (!limits[i].name || !strcmp(limits[i].name, name)) {
			limits[i].name = name;
			limits[i].most = most;
			return;
		}
	}
}

static void do_hello(json_out_t *out, const json_node_t *request)
{
	entry_t *e;
	int channels = 0, calls = 0, subscribers = 0, queue = 0, i;

	answer(out, request, 1);
	json_string(out, "program", program_name);
	json_string(out, "version", program_version);
	json_integer(out, "protocol", CONTROL_PROTOCOL);
	json_integer(out, "pid", getpid());
	json_string(out, "root", program_root());
	json_string(out, "kind", program_kind());
	for (e = entries; e; e = e->next) {
		channels |= (e->c->kind && !strcmp(e->c->kind, "channel"));
		calls |= below_root(e->c->path, "calls");
		subscribers |= below_root(e->c->path, "subscribers");
		queue |= below_root(e->c->path, "queue");
	}
	json_open(out, "has", '[');
	if (channels)
		json_string(out, NULL, "channels");
	if (calls)
		json_string(out, NULL, "calls");
	if (subscribers)
		json_string(out, NULL, "subscribers");
	if (queue)
		json_string(out, NULL, "queue");
	json_close(out, ']');
	json_open(out, "limits", '{');
	json_integer(out, "clients", MAX_CLIENTS);
	json_integer(out, "streams", MAX_HOLDS);
	json_integer(out, "values", MAX_NODES);
	json_integer(out, "line", MAX_LINE);
	json_integer(out, "output", MAX_OUTPUT);
	for (i = 0; i < LIMITS_MAX && limits[i].name; i++)
		json_integer(out, limits[i].name, limits[i].most);
	json_close(out, '}');
	json_open(out, "components", '[');
	for (e = entries; e; e = e->next)
		json_string(out, NULL, e->c->path);
	json_close(out, ']');
	answer_end(out);
}

static const char *apply_name(enum setting_apply apply)
{
	static const char *const names[] = { "live", "reinit", "restart" };

	return names[apply];
}

static const control_required_t *required_arg(const control_action_t *a, const char *name)
{
	const control_required_t *r;

	for (r = a->required; r && r->arg; r++) {
		if (!strcmp(r->arg, name))
			return r;
	}
	return NULL;
}

/* A setting of c, or an argument of a, the other one is NULL */
static void list_setting(json_out_t *out, const control_component_t *c, const control_action_t *a, const setting_t *s)
{
	static const char *const types[] = { "bool", "int", "octal", "double", "enum", "string" };
	static const char *const ranges[] = { "refuse", "clamp", "warn" };
	control_limits_t device = { .min = NAN, .max = NAN };
	const control_required_t *required = a ? required_arg(a, s->name) : NULL;
	double min = s->min, max = s->max;
	int i;

	if (c && c->limits)
		c->limits(c->obj, s, &device);
	if (isfinite(device.min) && isfinite(device.max)) {
		min = device.min;
		max = device.max;
	}

	json_open(out, NULL, '{');
	json_string(out, "name", s->name);
	json_string(out, "type", types[s->type]);
	if (s->unit)
		json_string(out, "unit", s->unit + strspn(s->unit, " "));
	if (required) {
		json_bool(out, "required", 1);
		if (required->pattern)
			json_string(out, "pattern", required->pattern);
	}
	if (s->type == SETTING_STRING) {
		json_string(out, "default", s->def_text ? s->def_text : "");
		json_integer(out, "length", (long long)s->max - 1);
	} else if (s->type == SETTING_ENUM) {
		json_string(out, "default", choice(s->choices, (int)s->def));
	} else if (s->type == SETTING_BOOL) {
		json_bool(out, "default", s->def != 0.0);
	} else {
		json_number(out, "default", s->def);
		if (min != max) {
			json_number(out, "min", min);
			json_number(out, "max", max);
			json_string(out, "range", ranges[s->range]);
		}
	}
	if (device.choices[0]) {
		json_text(out, "choices", device.choices);
	} else if (s->choices && s->choices[0]) {
		json_open(out, "choices", '[');
		for (i = 0; s->choices[i]; i++)
			json_string(out, NULL, s->choices[i]);
		json_close(out, ']');
	}
	if (c)
		json_string(out, "apply", apply_name(apply_class(c, s)));
	if (s->help)
		json_string(out, "help", s->help);
	json_close(out, '}');
}

static void list_field(json_out_t *out, const control_field_t *f)
{
	static const char *const types[] = { "bool", "int", "int", "int", "double", "enum", "string", "string", "time", "list", "json" };
	int i;

	json_open(out, NULL, '{');
	json_string(out, "name", f->name);
	json_string(out, "type", types[f->type]);
	if (f->unit)
		json_string(out, "unit", f->unit);
	if (f->choices) {
		json_open(out, "choices", '[');
		for (i = 0; f->choices[i]; i++)
			json_string(out, NULL, f->choices[i]);
		json_close(out, ']');
	}
	if (f->ticks)
		json_bool(out, "ticks", 1);
	if (f->help)
		json_string(out, "help", f->help);
	json_close(out, '}');
}

static void list_component(json_out_t *out, const control_component_t *c)
{
	const setting_t *s;
	const control_field_t *f;
	const control_action_t *a;
	const control_event_t *e;
	const control_stream_t *st;

	json_open(out, NULL, '{');
	json_string(out, "path", c->path);
	if (c->kind)
		json_string(out, "kind", c->kind);
	if (c->owner)
		json_string(out, "owner", c->owner);
	if (c->help)
		json_string(out, "help", c->help);
	if (c->settings) {
		json_open(out, "settings", '[');
		for (s = c->settings; s->name; s++)
			list_setting(out, c, NULL, s);
		json_close(out, ']');
	}
	if (c->status) {
		json_open(out, "status", '[');
		for (f = c->status; f->name; f++)
			list_field(out, f);
		json_close(out, ']');
	}
	if (c->actions) {
		json_open(out, "actions", '[');
		for (a = c->actions; a->name; a++) {
			json_open(out, NULL, '{');
			json_string(out, "name", a->name);
			if (a->help)
				json_string(out, "help", a->help);
			json_open(out, "args", '[');
			for (s = a->args; s && s->name; s++)
				list_setting(out, NULL, a, s);
			json_close(out, ']');
			if (a->result) {
				json_open(out, "result", '[');
				for (f = a->result; f->name; f++)
					list_field(out, f);
				json_close(out, ']');
			}
			json_close(out, '}');
		}
		json_close(out, ']');
	}
	if (c->events) {
		json_open(out, "events", '[');
		for (e = c->events; e->name; e++) {
			json_open(out, NULL, '{');
			json_string(out, "name", e->name);
			if (e->help)
				json_string(out, "help", e->help);
			json_open(out, "values", '[');
			for (f = e->fields; f && f->name; f++)
				list_field(out, f);
			json_close(out, ']');
			json_close(out, '}');
		}
		json_close(out, ']');
	}
	if (c->streams) {
		json_open(out, "streams", '[');
		for (st = c->streams; st->name; st++) {
			json_open(out, NULL, '{');
			json_string(out, "name", st->name);
			if (st->help)
				json_string(out, "help", st->help);
			if (st->unit)
				json_string(out, "unit", st->unit);
			json_integer(out, "channels", st->channels);
			json_integer(out, "rate", st->rate);
			if (st->to_program)
				json_string(out, "direction", "to_program");
			json_close(out, '}');
		}
		json_close(out, ']');
	}
	json_close(out, '}');
}

static void do_list(json_out_t *out, const json_node_t *request, const char *addr)
{
	entry_t *e;
	int found = !addr[0];

	for (e = entries; e; e = e->next)
		found |= is_below(e->c->path, addr);
	if (!found) {
		answer_no_address(out, request, addr);
		return;
	}
	answer(out, request, 1);
	json_open(out, "components", '[');
	for (e = entries; e; e = e->next) {
		if (is_below(e->c->path, addr))
			list_component(out, e->c);
	}
	json_close(out, ']');
	answer_end(out);
}

/* Called with every value of a component, its address, and the struct the value is in */
typedef void (*value_cb_t)(void *arg, const char *addr, const setting_t *s, const control_field_t *f, const void *data);

static void each_value(const control_component_t *c, const char *data, size_t cfg_size, value_cb_t cb, void *arg)
{
	const setting_t *s;
	const control_field_t *f;
	char addr[256];

	for (s = c->settings; s && s->name; s++) {
		snprintf(addr, sizeof(addr), "%s.%s", c->path, s->name);
		cb(arg, addr, s, NULL, data);
	}
	for (f = c->status; f && f->name; f++) {
		snprintf(addr, sizeof(addr), "%s.%s", c->path, f->name);
		cb(arg, addr, NULL, f, data + cfg_size);
	}
}

static void write_member(void *arg, const char *addr, const setting_t *s, const control_field_t *f, const void *data)
{
	if (s)
		write_setting(arg, addr, s, data);
	else
		write_field(arg, addr, f, data);
}

static void do_get(json_out_t *out, const json_node_t *request, const char *addr)
{
	const control_component_t *c;
	const setting_t *s;
	const control_field_t *f;
	const char *name;
	char *data;
	size_t cfg_size, size;
	entry_t *e;
	int found = !addr[0];

	c = split_address(addr, &name);
	if (c) {
		s = find_setting(c, name);
		f = find_field(c, name);
		if (!s && !f) {
			answer_no_address(out, request, addr);
			return;
		}
		data = read_component(c, &cfg_size, &size);
		if (!data) {
			answer_error(out, request, ENOMEM, "no memory");
			return;
		}
		answer(out, request, 1);
		if (s)
			write_setting(out, "value", s, data);
		else
			write_field(out, "value", f, data + cfg_size);
		answer_end(out);
		free(data);
		return;
	}

	for (e = entries; e; e = e->next)
		found |= is_below(e->c->path, addr);
	if (!found) {
		answer_no_address(out, request, addr);
		return;
	}
	answer(out, request, 1);
	json_open(out, "values", '{');
	for (e = entries; e; e = e->next) {
		if (!is_below(e->c->path, addr))
			continue;
		data = read_component(e->c, &cfg_size, &size);
		if (!data)
			continue;
		each_value(e->c, data, cfg_size, write_member, out);
		free(data);
	}
	json_close(out, '}');
	answer_end(out);
}

/* One setting ("addr" of a field and "value"), or several of a component as one change
 * ("addr" of the component and "values") */
typedef struct unsaved {
	char	*list;
	size_t	size;
} unsaved_t;

static const entry_t *entry_of(const control_component_t *c)
{
	const entry_t *e;

	for (e = entries; e && e->c != c; e = e->next)
		;
	return e;
}

static void open_setting(json_out_t *out, const control_component_t *c, const setting_t *s)
{
	char addr[256];

	snprintf(addr, sizeof(addr), "%s.%s", c->path, s->name);
	json_open(out, NULL, '{');
	json_string(out, "setting", addr);
}

static void add_unsaved(void *arg, const control_component_t *c, const setting_t *s, const void *cfg)
{
	const unsaved_t *u = arg;
	json_out_t item = { 0 };

	open_setting(&item, c, s);
	write_setting(&item, "saved", s, entry_of(c)->base);
	write_setting(&item, "value", s, cfg);
	json_close(&item, '}');
	json_list_add(u->list, u->size, &item);
	json_free(&item);
}

void control_unsaved(char *list, size_t size)
{
	unsaved_t u = { .list = list, .size = size };

	list[0] = '\0';
	control_changed_settings(add_unsaved, &u);
}

/* The changed settings of one component, or the one called name */
static void revert_component(const entry_t *e, const char *name, json_out_t *done, json_out_t *refused)
{
	const control_component_t *c = e->c;
	size_t size = c->cfg_size + 1;
	char *old = calloc(1, size), *new = malloc(size), *now = calloc(1, size), why[256] = "";
	const setting_t *s;
	int rc = 0, differs = 0;

	if (!old || !new || !now)
		goto end;
	c->get_cfg(c->obj, old);
	memcpy(new, old, size);
	for (s = c->settings; s->name; s++) {
		if ((name && strcmp(s->name, name)) || same_setting(s, e->base, old))
			continue;
		if (!c->apply || apply_class(c, s) == SETTING_RESTART) {
			open_setting(refused, c, s);
			json_string(refused, "why", "only at the start of the program");
			json_close(refused, '}');
			continue;
		}
		copy_setting(s, new, e->base);
		differs = 1;
	}
	if (!differs)
		goto end;
	rc = c->apply(c->obj, new, why, sizeof(why));
	c->get_cfg(c->obj, now);
	for (s = c->settings; s->name; s++) {
		if (same_setting(s, old, new))
			continue;
		if (rc == 0 && same_setting(s, new, now)) {
			open_setting(done, c, s);
			write_setting(done, "value", s, now);
			json_close(done, '}');
		} else {
			open_setting(refused, c, s);
			json_string(refused, "why", (rc == 0) ? "the program uses another value" : why[0] ? why : "refused");
			json_close(refused, '}');
		}
	}
end:
	free(old);
	free(new);
	free(now);
}

int control_revert(const char *addr, json_out_t *result, char *why, size_t len)
{
	const char *name = NULL;
	const control_component_t *c = split_address(addr, &name);
	json_out_t done = { 0 }, refused = { 0 };
	json_node_t list = { .type = JSON_NUMBER };
	unsigned long last = 0;
	const entry_t *e;
	int found = 0;

	if (c && !find_setting(c, name))
		c = NULL;
	json_open(&done, NULL, '[');
	json_open(&refused, NULL, '[');
	/* applying a setting may offer or remove components: the next one is looked for by its number */
	while (1) {
		const entry_t *next = NULL;

		for (e = entries; e; e = e->next) {
			if (e->number > last && (!next || e->number < next->number))
				next = e;
		}
		if (!next)
			break;
		last = next->number;
		if (c ? (next->c != c) : (name || !is_below(next->c->path, addr)))
			continue;
		found = 1;
		if (next->c->settings && !next->c->not_own)
			revert_component(next, c ? name : NULL, &done, &refused);
	}
	json_close(&done, ']');
	json_close(&refused, ']');
	if (found) {
		list.text = done.text;
		json_copy(result, "reverted", &list);
		list.text = refused.text;
		json_copy(result, "not_reverted", &list);
	} else {
		snprintf(why, len, "nothing at '%.100s'", addr);
	}
	json_free(&done);
	json_free(&refused);
	return found ? 0 : -ENOENT;
}

static void do_set(json_out_t *out, const json_node_t *request, const char *addr)
{
	const json_node_t *value = json_get(request, "value"), *values = json_get(request, "values"), *v;
	const control_component_t *c;
	const setting_t *s = NULL;
	enum setting_apply applied = SETTING_LIVE, class;
	const char *name = NULL;
	json_out_t notices = { 0 };
	char *old, *new, why[256] = "";
	size_t cfg_size, size;
	entry_t *e;
	int rc = 0, differs = 0;

	if (value && !values) {
		c = split_address(addr, &name);
	} else if (values && !value && values->type == JSON_OBJECT && values->child) {
		e = find_entry(addr, strlen(addr));
		c = e ? e->c : NULL;
	} else {
		answer_error(out, request, EINVAL, "\"value\" of a field or \"values\" of a component expected");
		return;
	}
	if (c && name && find_field(c, name)) {
		answer_error(out, request, EPERM, "this is status, it can only be read");
		return;
	}
	if (!c || (name && !find_setting(c, name))) {
		answer_no_address(out, request, addr);
		return;
	}

	old = c->settings ? read_component(c, &cfg_size, &size) : NULL;
	new = old ? malloc(size + 1) : NULL;
	if (!new) {
		free(old);
		answer_error(out, request, c->settings ? ENOMEM : ENOENT, c->settings ? "no memory" : "no settings here");
		return;
	}
	memcpy(new, old, size + 1);
	json_open(&notices, NULL, '[');
	for (v = values ? values->child : value; v && rc == 0; v = values ? v->next : NULL) {
		s = find_setting(c, values ? v->key : name);
		if (!s) {
			snprintf(why, sizeof(why), "'%.100s': no such setting", v->key);
			rc = -ENOENT;
			break;
		}
		rc = take_value(s, new, v, why, sizeof(why), &notices);
		if (rc < 0 || same_setting(s, old, new))
			continue;
		differs = 1;
		class = apply_class(c, s);
		if (class == SETTING_RESTART) {
			snprintf(why, sizeof(why), "%s: only at the start of the program", s->name);
			rc = -ENOTSUP;
		} else if (class > applied) {
			applied = class;
		}
	}
	for (s = c->settings; rc == 0 && s->name; s++) {
		if (!same_setting(s, old, new)) {
			rc = c->apply(c->obj, new, why, sizeof(why));
			break;
		}
	}
	if (rc < 0) {
		answer_error(out, request, rc, why[0] ? why : "refused");
	} else {
		/* what is in use now, not what was asked */
		memset(new, 0, size + 1);
		c->get_cfg(c->obj, new);
		answer(out, request, 1);
		if (values) {
			json_open(out, "values", '{');
			for (v = values->child; v; v = v->next)
				write_setting(out, v->key, find_setting(c, v->key), new);
			json_close(out, '}');
		} else {
			write_setting(out, "value", find_setting(c, name), new);
		}
		json_string(out, "applied", differs ? apply_name(applied) : "unchanged");
		answer_notices(out, &notices);
		answer_end(out);
	}
	json_free(&notices);
	free(old);
	free(new);
}

/* Whether the arguments in data have what the action needs; 0 or -EINVAL with the reason in why */
static int check_required(const control_action_t *a, const char *data, char *why, size_t len)
{
	const control_required_t *r;
	const setting_t *s;
	const char *text;
	char pattern[128];
	regex_t regex;
	int rc;

	for (r = a->required; r && r->arg; r++) {
		s = setting_find(a->args, r->arg);
		if (!s || s->type != SETTING_STRING)
			continue;
		text = data + s->offset;
		if (!text[0]) {
			snprintf(why, len, "%s is missing%s%s", s->name, s->help ? ": " : "", s->help ? s->help : "");
			return -EINVAL;
		}
		if (!r->pattern)
			continue;
		snprintf(pattern, sizeof(pattern), "^(%s)$", r->pattern);
		if (regcomp(&regex, pattern, REG_EXTENDED | REG_NOSUB))
			continue;
		rc = regexec(&regex, text, 0, NULL, 0);
		regfree(&regex);
		if (rc) {
			snprintf(why, len, "%s: '%.60s' is not %s", s->name, text, s->help ? s->help : r->pattern);
			return -EINVAL;
		}
	}
	return 0;
}

static void do_action(json_out_t *out, const json_node_t *request, const char *addr)
{
	const json_node_t *args = json_get(request, "args"), *v;
	const control_component_t *c;
	const control_action_t *a = NULL;
	const setting_t *s;
	const char *name;
	json_out_t notices = { 0 }, result = { 0 };
	char *data, why[256] = "";
	int rc = 0;

	c = split_address(addr, &name);
	for (a = c ? c->actions : NULL; a && a->name; a++) {
		if (!strcmp(a->name, name))
			break;
	}
	if (!a || !a->name) {
		answer_no_address(out, request, addr);
		return;
	}
	if (args && args->type != JSON_OBJECT) {
		answer_error(out, request, EINVAL, "\"args\" is an object");
		return;
	}
	data = calloc(1, a->args_size + 1);
	if (!data) {
		answer_error(out, request, ENOMEM, "no memory");
		return;
	}
	if (a->args)
		settings_defaults(a->args, data);
	json_open(&notices, NULL, '[');
	for (v = args ? args->child : NULL; v && rc == 0; v = v->next) {
		s = a->args ? setting_find(a->args, v->key) : NULL;
		if (s) {
			rc = take_value(s, data, v, why, sizeof(why), &notices);
		} else {
			snprintf(why, sizeof(why), "'%.100s': no such argument", v->key);
			rc = -EINVAL;
		}
	}
	json_open(&result, NULL, '{');
	if (rc == 0)
		rc = check_required(a, data, why, sizeof(why));
	if (rc == 0)
		rc = a->run(c->obj, data, &result, why, sizeof(why));
	if (rc < 0) {
		answer_error(out, request, rc, why[0] ? why : "refused");
	} else {
		json_close(&result, '}');
		answer(out, request, 1);
		if (result.len > 2 && !result.nomem) {
			json_node_t text = { .type = JSON_NUMBER, .text = result.text };

			json_copy(out, "result", &text);
		}
		answer_notices(out, &notices);
		answer_end(out);
	}
	json_free(&result);
	json_free(&notices);
	free(data);
}

/*
 * Subscriptions
 */

static void free_seen(seen_t *seen)
{
	free(seen->path);
	free(seen);
}

static void free_subscription(subscription_t *sub)
{
	free(sub->addr);
	free(sub);
}

/* Where an event of the client is written: behind the answer, if its own request has caused it */
static json_out_t *event_out(client_t *client)
{
	return (client == asking) ? &client->later : &client->out;
}

/* The time now in seconds since 1970, to the ms */
static double moment(void)
{
	struct timespec t;

	clock_gettime(CLOCK_REALTIME, &t);
	return (double)t.tv_sec + (double)(t.tv_nsec / 1000000) / 1000.0;
}

static void event_open(client_t *client, const char *event, const char *addr)
{
	json_out_t *out = event_out(client);

	json_open(out, NULL, '{');
	json_string(out, "event", event);
	if (addr)
		json_string(out, "addr", addr);
	json_integer(out, "seq", ++client->events);
	json_number(out, "t", moment());
}

static void event_end(client_t *client)
{
	json_close(event_out(client), '}');
	json_newline(event_out(client));
}

/* Run a request of the client; the events that it causes follow its answer */
static void answer_first(client_t *client, void (*run)(json_out_t *out, const json_node_t *request, const char *addr),
			 const json_node_t *request, const char *addr)
{
	json_node_t lines = { .type = JSON_NUMBER, .text = NULL };

	asking = client;
	run(&client->out, request, addr);
	asking = NULL;
	lines.text = client->later.text;
	if (client->later.nomem)
		client->out.nomem = 1;
	else if (client->later.len)
		json_copy(&client->out, NULL, &lines);
	json_reset(&client->later);
}

/* The subscription covers the component at this path: all of it, or one of its values */
static int covers(const subscription_t *sub, const char *path)
{
	if (sub->field)
		return !strncmp(path, sub->addr, sub->path_len) && !path[sub->path_len];
	return is_below(path, sub->addr);
}

/* What the subscriptions of a client cover of the component at this path: 0 nothing, 1 single values, 2 all values.
 * due: one of these subscriptions is due in this pass. */
static int coverage(const client_t *client, const char *path, int *due)
{
	const subscription_t *sub;
	int most = 0;

	*due = 0;
	for (sub = client->subscriptions; sub; sub = sub->next) {
		if (!covers(sub, path))
			continue;
		if (!sub->field)
			most = 2;
		else if (!most)
			most = 1;
		*due |= sub->is_due;
	}
	return most;
}

/* A subscription of the client to a single value names this value */
static int is_named(const client_t *client, const char *path, const char *name)
{
	const subscription_t *sub;

	for (sub = client->subscriptions; sub; sub = sub->next) {
		if (sub->field && !strcmp(sub->field, name) && covers(sub, path))
			return 1;
	}
	return 0;
}

typedef struct tell {
	client_t	*client;
	const char	*event;
	const char	*before;	/* what the client was told, NULL: nothing yet */
	size_t		cfg_size;
	const char	*only;		/* the name of the one value to tell, NULL: all */
	const char	*named;		/* the path of the component: only the values that single subscriptions name */
} tell_t;

static void tell_value(void *arg, const char *addr, const setting_t *s, const control_field_t *f, const void *data)
{
	tell_t *tell = arg;
	const char *name = s ? s->name : f->name;

	if (tell->only && strcmp(tell->only, name))
		return;
	if (tell->named && !is_named(tell->client, tell->named, name))
		return;
	if (tell->before && f && f->ticks)
		return;
	if (tell->before && (s ? same_setting(s, tell->before, data) : same_field(f, tell->before + tell->cfg_size, data)))
		return;
	event_open(tell->client, tell->event, addr);
	write_member(event_out(tell->client), "value", s, f, data);
	event_end(tell->client);
}

static seen_t *find_seen(const client_t *client, unsigned long number)
{
	seen_t *seen;

	for (seen = client->seen; seen && seen->number != number; seen = seen->next)
		;
	return seen;
}

/* Keep the values of a component as what the client was told; seen is its copy so far, or NULL */
static void keep_seen(client_t *client, seen_t *seen, const entry_t *e, const char *data, size_t cfg_size, size_t size)
{
	if (!seen) {
		seen = calloc(1, sizeof(*seen) + size + 16);
		if (seen && !(seen->path = strdup(e->c->path))) {
			free(seen);
			seen = NULL;
		}
		if (!seen)
			return;
		seen->number = e->number;
		seen->cfg_size = cfg_size;
		seen->next = client->seen;
		client->seen = seen;
	}
	memcpy(seen->data, data, size);
}

/* Tell a client a component that it has not been told about, with all its values */
static void tell_added(client_t *client, const control_component_t *c, const char *data, size_t cfg_size)
{
	json_out_t *out = event_out(client);
	const setting_t *s;
	const control_field_t *f;

	event_open(client, "added", c->path);
	if (c->kind)
		json_string(out, "kind", c->kind);
	json_open(out, "values", '{');
	for (s = c->settings; s && s->name; s++)
		write_setting(out, s->name, s, data);
	for (f = c->status; f && f->name; f++)
		write_field(out, f->name, f, data + cfg_size);
	json_close(out, '}');
	event_end(client);
}

/* Tell a client what it was not told yet of a component with these values: the component itself, or the values that
 * differ. most: what its subscriptions cover of it, as coverage() */
static void tell_component(client_t *client, const entry_t *e, int most, const char *data, size_t cfg_size, size_t size)
{
	seen_t *seen = find_seen(client, e->number);

	if (!seen && most == 2)
		tell_added(client, e->c, data, cfg_size);
	else
		each_value(e->c, data, cfg_size, tell_value,
			   &(tell_t){ client, "changed", seen ? seen->data : NULL, seen ? seen->cfg_size : 0, NULL, (most == 1) ? e->c->path : NULL });
	keep_seen(client, seen, e, data, cfg_size, size);
}

/* Tell a client what has changed since the last time in the components that a due subscription covers. A value is
 * told once, however many subscriptions cover it. all: every subscription is due. */
static void serve_subscriptions(client_t *client, double now, int all)
{
	subscription_t *sub;
	entry_t *e;
	char *data;
	size_t cfg_size, size;
	int most, due = 0;

	for (sub = client->subscriptions; sub; sub = sub->next) {
		sub->is_due = all || now >= sub->due;
		if (sub->is_due)
			sub->due = now + sub->every;
		due |= sub->is_due;
	}
	if (!due)
		return;
	for (e = entries; e; e = e->next) {
		most = coverage(client, e->c->path, &due);
		data = (most && due) ? read_component(e->c, &cfg_size, &size) : NULL;
		if (!data)
			continue;
		tell_component(client, e, most, data, cfg_size, size);
		free(data);
	}
}

/* Tell every client that covers a component what it was not told yet of it, now */
static void tell_entry(entry_t *e)
{
	client_t *client;
	char *data = NULL;
	size_t cfg_size, size;
	int i, most, due;

	for (i = 0; i < MAX_CLIENTS; i++) {
		client = &clients[i];
		most = client->closing ? 0 : coverage(client, e->c->path, &due);
		if (!most)
			continue;
		if (!data)
			data = read_component(e->c, &cfg_size, &size);
		if (!data)
			break;
		tell_component(client, e, most, data, cfg_size, size);
	}
	free(data);
	untold_n -= e->untold;
	e->untold = 0;
}

void control_changed(const control_component_t *component)
{
	entry_t *e;

	for (e = entries; e && e->c != component; e = e->next)
		;
	if (e)
		tell_entry(e);
}

void control_changed_later(const control_component_t *component)
{
	entry_t *e;

	for (e = entries; e && e->c != component; e = e->next)
		;
	if (e && !e->untold) {
		e->untold = 1;
		untold_n++;
	}
}

/* A component goes: every client that covers it is told what it was not told yet, then that it is gone.
 * read: its values can still be read. */
static void tell_removed(const entry_t *e, int read)
{
	client_t *client;
	seen_t *seen, **link;
	char *data = NULL;
	size_t cfg_size, size;
	int i, most, due;

	for (i = 0; i < MAX_CLIENTS; i++) {
		client = &clients[i];
		most = client->closing ? 0 : coverage(client, e->c->path, &due);
		if (most && read && !data)
			data = read_component(e->c, &cfg_size, &size);
		if (most && data)
			tell_component(client, e, most, data, cfg_size, size);
		for (link = &client->seen; (seen = *link) && seen->number != e->number; link = &seen->next)
			;
		if (!seen)
			continue;
		if (most) {
			event_open(client, "removed", seen->path);
			event_end(client);
		}
		*link = seen->next;
		free_seen(seen);
	}
	free(data);
}

/* All values that a new subscription covers */
static void tell_snapshot(client_t *client, const subscription_t *sub)
{
	entry_t *e;
	char *data;
	size_t cfg_size, size;

	for (e = entries; e; e = e->next) {
		data = covers(sub, e->c->path) ? read_component(e->c, &cfg_size, &size) : NULL;
		if (!data)
			continue;
		each_value(e->c, data, cfg_size, tell_value, &(tell_t){ client, "snapshot", NULL, 0, sub->field, NULL });
		keep_seen(client, find_seen(client, e->number), e, data, cfg_size, size);
		free(data);
	}
}

/* Forget what the client was told about components that no subscription covers any more */
static void forget_seen(client_t *client)
{
	seen_t *seen, **link;
	int due;

	for (link = &client->seen; (seen = *link);) {
		if (coverage(client, seen->path, &due)) {
			link = &seen->next;
			continue;
		}
		*link = seen->next;
		free_seen(seen);
	}
}

void control_event(const control_component_t *component, const char *name, const void *data)
{
	const control_event_t *event;
	const control_field_t *f;
	const subscription_t *sub;
	const entry_t *e;
	json_out_t values = { 0 };
	unsigned long number;
	char addr[256];
	int i;

	if (listen_fd < 0)
		return;
	for (event = component->events; event && event->name && strcmp(event->name, name); event++)
		;
	for (e = entries; e && e->c != component; e = e->next)
		;
	if (!event || !event->name || !e)
		return;
	snprintf(addr, sizeof(addr), "%s.%s", component->path, name);
	json_open(&values, NULL, '{');
	for (f = event->fields; f && f->name; f++)
		write_field(&values, f->name, f, data);
	json_close(&values, '}');
	if (values.nomem) {
		json_free(&values);
		return;
	}
	number = history_add(addr, moment(), values.text);
	for (i = 0; i < MAX_CLIENTS; i++) {
		for (sub = clients[i].subscriptions; sub && (sub->field || !covers(sub, component->path)); sub = sub->next)
			;
		if (!sub || clients[i].closing)
			continue;
		event_open(&clients[i], "happened", addr);
		json_integer(event_out(&clients[i]), "number", number);
		json_text(event_out(&clients[i]), "values", values.text);
		event_end(&clients[i]);
	}
	json_free(&values);
}

/* Whether the address of an event, "<path>.<name>", is this address or belongs to a component at or below it */
static int event_covered(const char *event, const char *addr)
{
	size_t len = strlen(addr);

	return !len || (!strncmp(event, addr, len) && (!event[len] || event[len] == '/' || (event[len] == '.' && !strchr(addr, '.'))));
}

static void do_history(json_out_t *out, const json_node_t *request, const char *addr)
{
	const json_node_t *after = json_get(request, "after");

	if (after && (after->type != JSON_NUMBER || atof(after->text) < 0.0)) {
		answer_error(out, request, EINVAL, "\"after\" is the number of an event");
		return;
	}
	answer(out, request, 1);
	history_write(out, addr, after ? strtoul(after->text, NULL, 10) : 0, event_covered);
	answer_end(out);
}

static void do_subscribe(client_t *client, const json_node_t *request, const char *addr, double now)
{
	const json_node_t *every = json_get(request, "every");
	const char *dot = strrchr(addr, '.'), *name;
	const control_component_t *c;
	subscription_t *sub, **link;
	const entry_t *e;
	int count = 0;

	if (every && (every->type != JSON_NUMBER || atof(every->text) < 0.0)) {
		answer_error(&client->out, request, EINVAL, "\"every\" is a time in seconds");
		return;
	}
	c = split_address(addr, &name);
	if (dot && (!c || (!find_setting(c, name) && !find_field(c, name)))) {
		answer_no_address(&client->out, request, addr);
		return;
	}
	/* what the subscriptions so far have to tell comes first: the snapshot makes the copy new */
	serve_subscriptions(client, now, 1);
	/* the same address again replaces the subscription */
	for (link = &client->subscriptions; (sub = *link); link = &sub->next) {
		if (!strcmp(sub->addr, addr)) {
			*link = sub->next;
			free_subscription(sub);
			break;
		}
	}
	sub = calloc(1, sizeof(*sub));
	if (sub)
		sub->addr = strdup(addr);
	if (!sub || !sub->addr) {
		free(sub);
		answer_error(&client->out, request, ENOMEM, "no memory");
		return;
	}
	sub->path_len = dot ? (size_t)(dot - addr) : strlen(addr);
	sub->field = dot ? sub->addr + sub->path_len + 1 : NULL;
	sub->every = every ? atof(every->text) : DEFAULT_EVERY;
	if (sub->every < MIN_EVERY)
		sub->every = MIN_EVERY;
	sub->due = now + sub->every;
	sub->next = client->subscriptions;
	client->subscriptions = sub;
	for (e = entries; e; e = e->next)
		count += covers(sub, e->c->path);
	answer(&client->out, request, 1);
	json_number(&client->out, "every", sub->every);
	json_integer(&client->out, "covers", count);
	answer_end(&client->out);
	tell_snapshot(client, sub);
	event_open(client, "synced", addr);
	event_end(client);
}

static void do_unsubscribe(client_t *client, const json_node_t *request, const char *addr)
{
	subscription_t *sub, **link;

	for (link = &client->subscriptions; (sub = *link); link = &sub->next) {
		if (!strcmp(sub->addr, addr)) {
			*link = sub->next;
			free_subscription(sub);
			forget_seen(client);
			answer(&client->out, request, 1);
			answer_end(&client->out);
			return;
		}
	}
	answer_error(&client->out, request, ENOENT, "no subscription to this address");
}

/*
 * Streams
 */

void control_stream_samples(control_stream_t *stream, double *const *samples, int num)
{
	double scale = (stream->scale != 0.0) ? stream->scale : 1.0;
	float frames[1024];
	int most, done, n, i, c;

	if (!stream->holders)
		return;
	most = sizeof(frames) / sizeof(frames[0]) / stream->channels;
	for (done = 0; done < num; done += n) {
		n = (num - done < most) ? num - done : most;
		for (i = 0; i < n; i++) {
			for (c = 0; c < stream->channels; c++)
				frames[i * stream->channels + c] = samples[c][done + i] * scale;
		}
		stream_write(&stream->ring, frames, n);
	}
}

void control_stream_frames(control_stream_t *stream, const float *frames, int num)
{
	if (stream->holders && num > 0)
		stream_write(&stream->ring, frames, num);
}

size_t control_stream_read(control_stream_t *stream, float *frames, size_t max, uint64_t *lost)
{
	return stream->input.header ? stream_input_read(&stream->input, frames, max, lost) : 0;
}

/* 0 or -errno */
static int open_memory(control_stream_t *stream)
{
	if (stream->to_program)
		return stream_input_open(&stream->input, stream->channels, stream->rate, STREAM_SECONDS);
	return stream_writer_open(&stream->ring, stream->channels, stream->rate, STREAM_SECONDS);
}

/* Without a holder it is not needed */
static void close_memory(control_stream_t *stream)
{
	if (stream->holders)
		return;
	if (stream->to_program)
		stream_input_close(&stream->input);
	else
		stream_writer_close(&stream->ring);
}

static void release_stream(client_t *client, int hold)
{
	control_stream_t *stream = client->holds[hold];

	client->holds[hold] = NULL;
	stream->holders--;
	close_memory(stream);
}

/* The place of a stream among those the client holds, NULL: a free place; -1: there is none */
static int find_hold(const client_t *client, const control_stream_t *stream)
{
	int i;

	for (i = 0; i < MAX_HOLDS; i++) {
		if (client->holds[i] == stream)
			return i;
	}
	return -1;
}

static control_stream_t *find_stream(const char *addr)
{
	const control_component_t *c;
	control_stream_t *stream;
	const char *name;

	c = split_address(addr, &name);
	for (stream = c ? c->streams : NULL; stream && stream->name; stream++) {
		if (!strcmp(stream->name, name))
			return stream;
	}
	return NULL;
}

/* From its answer on the connection has only the chunks of this stream. 0 or -errno */
static int start_feed(client_t *client, const control_stream_t *stream)
{
	int rc, rate;

	if (stream->to_program)
		return stream_writer_attach(&client->input, stream->input.fd, &rate);
	client->chunk = malloc(CHUNK_BYTES);
	if (!client->chunk)
		return -ENOMEM;
	rc = stream_reader_open(&client->feed, stream->ring.fd);
	if (rc < 0) {
		free(client->chunk);
		client->chunk = NULL;
	}
	return rc;
}

/* The answer carries the descriptor of the memory, over TCP the samples follow it */
static void do_stream(client_t *client, const json_node_t *request, const char *addr)
{
	control_stream_t *stream = find_stream(addr);
	json_out_t *out = &client->out;
	int hold, fd, rc;

	if (!stream) {
		answer_no_address(out, request, addr);
		return;
	}
	if (!client->local && client->subscriptions) {
		answer_error(out, request, EBUSY, "over TCP a stream has a connection of its own, this one has subscriptions");
		return;
	}
	if (stream->to_program && stream->holders) {
		answer_error(out, request, EBUSY, "a client sends this stream already");
		return;
	}
	hold = find_hold(client, stream);
	if (hold < 0)
		hold = find_hold(client, NULL);
	if (hold < 0 || client->passing_n == MAX_HOLDS) {
		answer_error(out, request, EAGAIN, "too many streams for one client");
		return;
	}
	if (!stream->holders) {
		rc = open_memory(stream);
		if (rc < 0) {
			answer_error(out, request, rc, "no shared memory");
			return;
		}
	}
	fd = client->local ? fcntl(stream->to_program ? stream->input.fd : stream->ring.fd, F_DUPFD_CLOEXEC, 0) : -1;
	rc = !client->local ? start_feed(client, stream) : (fd < 0) ? -errno : 0;
	if (rc < 0) {
		close_memory(stream);
		answer_error(out, request, rc, "the shared memory cannot be passed on");
		return;
	}
	if (!client->holds[hold]) {
		client->holds[hold] = stream;
		stream->holders++;
	}
	if (client->local) {
		client->passing[client->passing_n].at = out->len;
		client->passing[client->passing_n++].fd = fd;
	}
	answer(out, request, 1);
	json_open(out, "stream", '{');
	json_string(out, "format", "float");
	json_integer(out, "channels", stream->channels);
	json_integer(out, "rate", stream->rate);
	if (stream->unit)
		json_string(out, "unit", stream->unit);
	json_integer(out, "frames", (long long)(stream->to_program ? stream->input.size : stream->ring.size));
	if (stream->to_program)
		json_string(out, "direction", "to_program");
	json_close(out, '}');
	answer_end(out);
}

static void do_unstream(client_t *client, const json_node_t *request, const char *addr)
{
	control_stream_t *stream = find_stream(addr);
	int hold = stream ? find_hold(client, stream) : -1;

	if (hold < 0) {
		answer_error(&client->out, request, ENOENT, "this stream is not held");
		return;
	}
	release_stream(client, hold);
	answer(&client->out, request, 1);
	answer_end(&client->out);
}

/* Over TCP: the connection is that of a stream and carries no lines */
static int is_feed(const client_t *client)
{
	return client->feed.header || client->input.header;
}

/* A component goes: its streams end */
static void end_streams(const control_component_t *c)
{
	control_stream_t *stream;
	char addr[256];
	int i, hold;

	for (stream = c->streams; stream && stream->name; stream++) {
		snprintf(addr, sizeof(addr), "%s.%s", c->path, stream->name);
		for (i = 0; i < MAX_CLIENTS; i++) {
			if (clients[i].fd < 0 || (hold = find_hold(&clients[i], stream)) < 0)
				continue;
			release_stream(&clients[i], hold);
			if (is_feed(&clients[i])) {
				clients[i].feed_ended = 1;
				continue;
			}
			if (clients[i].closing)
				continue;
			event_open(&clients[i], "stream_ended", addr);
			event_end(&clients[i]);
		}
	}
}

/*
 * Clients
 */

/* In constant time for a text of the right length */
static int is_secret(const char *text)
{
	unsigned char differ = 0;
	int i;

	if (!text || strlen(text) != CONTROL_SECRET_LEN)
		return 0;
	for (i = 0; i < CONTROL_SECRET_LEN; i++)
		differ |= text[i] ^ secret[i];
	return !differ;
}

/* The last line to a client before the program closes the connection */
static void write_closing(json_out_t *out, const char *reason)
{
	json_open(out, NULL, '{');
	json_string(out, "event", "closing");
	json_string(out, "reason", reason);
	json_close(out, '}');
	json_newline(out);
}

/* The connection takes no more requests and is closed when its output is sent */
static void end_client(client_t *client, double now)
{
	client->closing = 1;
	client->close_at = now + CLOSING_SECONDS;
}

/* -1: the connection is closed at once */
static int serve_request(client_t *client, char *line, double now)
{
	static json_node_t nodes[MAX_NODES];
	const json_node_t *request = &nodes[0], *node;
	const char *op = NULL, *addr;
	int rc;

	rc = json_parse(nodes, MAX_NODES, line);
	if (rc >= 0 && request->type == JSON_OBJECT)
		op = json_get_string(request, "op");
	if (!client->local && !client->admitted) {
		if (!op) {
			LOGP(DCONTROL, LOGL_NOTICE, "Control socket: client %d is closed, its first line is not a request.\n", (int)(client - clients) + 1);
			return -1;
		}
		if (strcmp(op, "hello") || !is_secret(json_get_string(request, "secret"))) {
			LOGP(DCONTROL, LOGL_NOTICE, "Control socket: client %d is refused, it has not sent the secret.\n", (int)(client - clients) + 1);
			answer_error(&client->out, request, EACCES, "over TCP the first request is hello with the secret");
			end_client(client, now);
			return 0;
		}
		client->admitted = 1;
	}
	if (rc < 0 || request->type != JSON_OBJECT) {
		answer_error(&client->out, NULL, rc < 0 ? rc : EINVAL, (rc == -E2BIG) ? "too many values or too deep" : "one JSON object per line expected");
		return 0;
	}
	node = json_get(request, "addr");
	addr = !node ? "" : (node->type == JSON_STRING) ? node->text : NULL;
	if (!op || !addr)
		answer_error(&client->out, request, EINVAL, op ? "\"addr\" is a string" : "\"op\" is missing");
	else if (!strcmp(op, "hello"))
		do_hello(&client->out, request);
	else if (!strcmp(op, "list"))
		do_list(&client->out, request, addr);
	else if (!strcmp(op, "get"))
		do_get(&client->out, request, addr);
	else if (!strcmp(op, "set"))
		answer_first(client, do_set, request, addr);
	else if (!strcmp(op, "do"))
		answer_first(client, do_action, request, addr);
	else if (!strcmp(op, "subscribe"))
		do_subscribe(client, request, addr, now);
	else if (!strcmp(op, "unsubscribe"))
		do_unsubscribe(client, request, addr);
	else if (!strcmp(op, "history"))
		do_history(&client->out, request, addr);
	else if (!strcmp(op, "stream"))
		do_stream(client, request, addr);
	else if (!strcmp(op, "unstream"))
		do_unstream(client, request, addr);
	else
		answer_error(&client->out, request, EINVAL, "no such operation");
	return 0;
}

static void close_client(client_t *client)
{
	subscription_t *sub;
	int i;

	close(client->fd);
	client->fd = -1;
	for (i = 0; i < client->passing_n; i++)
		close(client->passing[i].fd);
	for (i = 0; i < MAX_HOLDS; i++) {
		if (client->holds[i])
			release_stream(client, i);
	}
	while ((sub = client->subscriptions)) {
		client->subscriptions = sub->next;
		free_subscription(sub);
	}
	forget_seen(client);
	stream_reader_close(&client->feed);
	stream_writer_close(&client->input);
	free(client->chunk);
	free(client->in);
	json_free(&client->out);
	json_free(&client->later);
	memset(client, 0, sizeof(*client));
	client->fd = -1;
}

static int is_unix(int fd)
{
	int domain = 0;
	socklen_t len = sizeof(domain);

	return getsockopt(fd, SOL_SOCKET, SO_DOMAIN, &domain, &len) == 0 && domain == AF_UNIX;
}

static void accept_client(double now)
{
	client_t *client = NULL;
	json_out_t last = { 0 };
	int fd, i;

	fd = accept4(listen_fd, NULL, NULL, SOCK_NONBLOCK | SOCK_CLOEXEC);
	if (fd < 0)
		return;
	for (i = 0; i < MAX_CLIENTS && !client; i++) {
		if (clients[i].fd < 0)
			client = &clients[i];
	}
	if (client)
		client->in = malloc(MAX_LINE + 1);
	if (!client || !client->in) {
		LOGP(DCONTROL, LOGL_NOTICE, "Control socket: a client is refused, %s.\n", client ? "no memory" : "there are too many");
		if (!client) {
			write_closing(&last, "too many clients");
			if (!last.nomem)
				send(fd, last.text, last.len, MSG_NOSIGNAL);
			json_free(&last);
		}
		close(fd);
		return;
	}
	client->fd = fd;
	client->local = is_unix(fd);
	client->since = now;
	LOGP(DCONTROL, LOGL_DEBUG, "Control socket: client %d connected.\n", (int)(client - clients) + 1);
}

/* Send until the end, a descriptor with the first byte (fd < 0: none). As send() */
static ssize_t send_part(int sock, const char *text, size_t len, int fd)
{
	char control[CMSG_SPACE(sizeof(int))] = "";
	struct iovec part = { (void *)text, len };
	struct msghdr m = { .msg_iov = &part, .msg_iovlen = 1 };
	struct cmsghdr *c;

	if (fd >= 0) {
		m.msg_control = control;
		m.msg_controllen = sizeof(control);
		c = CMSG_FIRSTHDR(&m);
		c->cmsg_level = SOL_SOCKET;
		c->cmsg_type = SCM_RIGHTS;
		c->cmsg_len = CMSG_LEN(sizeof(int));
		memcpy(CMSG_DATA(c), &fd, sizeof(int));
	}
	return sendmsg(sock, &m, MSG_NOSIGNAL);
}

/* Drop the lines that are not begun, with their descriptors; the line that is being sent stays whole */
static void cut_output(client_t *client)
{
	json_out_t *out = &client->out;
	size_t end = client->sent;
	const char *p;
	int i;

	if (client->in_line) {
		p = memchr(out->text + end, '\n', out->len - end);
		end = p ? (size_t)(p - out->text) + 1 : out->len;
	}
	for (i = client->passing_n; i > 0 && client->passing[i - 1].at >= end; i--)
		close(client->passing[i - 1].fd);
	client->passing_n = i;
	out->len = end;
	out->text[end] = '\0';
}

/* Send what the client takes now. Returns -1 when it is gone. */
static int send_output(client_t *client, double now)
{
	json_out_t *out = &client->out;
	size_t end;
	ssize_t n;
	int fd, i;

	if (out->nomem) {
		LOGP(DCONTROL, LOGL_NOTICE, "Control socket: no memory for the answers to client %d, closed.\n", (int)(client - clients) + 1);
		return -1;
	}
	if (out->len - client->sent > MAX_OUTPUT && !client->closing) {
		LOGP(DCONTROL, LOGL_NOTICE, "Control socket: client %d does not read its answers, closed.\n", (int)(client - clients) + 1);
		cut_output(client);
		write_closing(out, "output not read");
		end_client(client, now);
	}
	/* a descriptor goes with the first byte of its answer: a part ends where such an answer begins */
	while (client->sent < out->len) {
		i = (client->passing_n && client->passing[0].at == client->sent);
		fd = i ? client->passing[0].fd : -1;
		end = (client->passing_n > i) ? client->passing[i].at : out->len;
		n = send_part(client->fd, out->text + client->sent, end - client->sent, fd);
		if (n < 0) {
			if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
				return -1;
			break;
		}
		if (fd >= 0) {
			close(fd);
			client->passing_n--;
			memmove(client->passing, client->passing + 1, client->passing_n * sizeof(client->passing[0]));
		}
		client->sent += n;
		if (n > 0)
			client->in_line = (out->text[client->sent - 1] != '\n');
		if (client->sent < end)
			break;
	}
	if (client->sent == out->len) {
		json_reset(out);
		client->sent = 0;
		if (client->closing)
			return -1;
	} else if (client->sent > MAX_LINE) {
		memmove(out->text, out->text + client->sent, out->len - client->sent + 1);
		out->len -= client->sent;
		for (i = 0; i < client->passing_n; i++)
			client->passing[i].at -= client->sent;
		client->sent = 0;
	}
	return 0;
}

/* Send the samples that the client takes now. Returns -1 when it is gone, or all has been sent after the end. */
static int send_feed(client_t *client)
{
	const size_t max = (CHUNK_BYTES - sizeof(stream_chunk_t)) / sizeof(float) / client->feed.channels;
	stream_chunk_t head;
	int chunks = 0;
	size_t n;
	ssize_t sent;

	for (;;) {
		if (client->chunk_sent == client->chunk_len) {
			if (chunks++ == MAX_CHUNKS)
				return 0;
			n = stream_read(&client->feed, (float *)(client->chunk + sizeof(head)), max);
			if (!n)
				return client->feed_ended ? -1 : 0;
			head = (stream_chunk_t){ .number = client->feed.count - n, .frames = n, .bytes = n * client->feed.channels * sizeof(float) };
			memcpy(client->chunk, &head, sizeof(head));
			client->chunk_len = sizeof(head) + head.bytes;
			client->chunk_sent = 0;
		}
		sent = send(client->fd, client->chunk + client->chunk_sent, client->chunk_len - client->chunk_sent, MSG_NOSIGNAL);
		if (sent < 0)
			return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
		client->chunk_sent += sent;
	}
}

/* Write the chunks that are complete to the stream, from the byte at of the input on. The input is no longer than
 * MAX_LINE, so is the work. Returns -1 when the client is gone or has sent something else. */
static int take_chunks(client_t *client, size_t at)
{
	static float frames[STREAM_CHUNK_MAX / sizeof(float)];
	const size_t frame = client->input.channels * sizeof(float);
	stream_chunk_t head;

	while (client->in_len - at >= sizeof(head)) {
		memcpy(&head, client->in + at, sizeof(head));
		if (!head.frames || head.bytes > STREAM_CHUNK_MAX - sizeof(head) || head.bytes % frame || head.bytes / frame != head.frames) {
			LOGP(DCONTROL, LOGL_NOTICE, "Control socket: client %d is closed, it has sent a chunk that is not valid.\n", (int)(client - clients) + 1);
			return -1;
		}
		if (client->in_len - at < sizeof(head) + head.bytes)
			break;
		memcpy(frames, client->in + at + sizeof(head), head.bytes);
		stream_write(&client->input, frames, head.frames);
		at += sizeof(head) + head.bytes;
	}
	client->in_len -= at;
	memmove(client->in, client->in + at, client->in_len);
	return (client->eof || client->feed_ended) ? -1 : 0;
}

/* Take the requests that have arrived. Returns -1 when the client is gone. */
static int receive_input(client_t *client, double now)
{
	char *line = client->in, *end;
	ssize_t n;
	int requests = 0;

	if (client->closing)
		return 0;
	if (client->in_len < MAX_LINE && !client->eof) {
		n = recv(client->fd, client->in + client->in_len, MAX_LINE - client->in_len, 0);
		if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
			return -1;
		if (n == 0)
			client->eof = 1;
		if (n > 0)
			client->in_len += n;
	}
	while (requests < MAX_REQUESTS && !client->closing && !is_feed(client) && (end = memchr(line, '\n', client->in + client->in_len - line))) {
		*end = '\0';
		if (end > line && end[-1] == '\r')
			end[-1] = '\0';
		if (*line) {
			client->asked = 1;
			if (serve_request(client, line, now) < 0)
				return -1;
			requests++;
		}
		line = end + 1;
	}
	if (client->feed.header) {
		client->in_len = 0;
		return client->eof ? -1 : 0;
	}
	if (client->input.header)
		return take_chunks(client, line - client->in);
	client->in_len -= line - client->in;
	memmove(client->in, line, client->in_len);
	if (client->in_len == MAX_LINE && !memchr(client->in, '\n', MAX_LINE)) {
		answer_error(&client->out, NULL, E2BIG, "the line is too long");
		end_client(client, now);
	} else if (client->eof && !memchr(client->in, '\n', client->in_len)) {
		/* the requests are answered, what is left is no request */
		end_client(client, now);
	}
	return 0;
}

double control_time(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec / 1e9;
}

void control_poll(double now)
{
	client_t *client;
	entry_t *e;
	int i;

	/* the clock of a caller may start anywhere */
	if (listen_fd < 0 || (now < next_poll && now > next_poll - 2.0 * POLL_INTERVAL))
		return;
	next_poll = now + POLL_INTERVAL;
	accept_client(now);
	for (e = entries; e && untold_n; e = e->next) {
		if (e->untold)
			tell_entry(e);
	}
	for (i = 0; i < MAX_CLIENTS; i++) {
		client = &clients[i];
		if (client->fd < 0)
			continue;
		if (receive_input(client, now) < 0) {
			close_client(client);
			continue;
		}
		if (!client->asked && !client->closing && now - client->since >= IDLE_SECONDS) {
			LOGP(DCONTROL, LOGL_NOTICE, "Control socket: client %d has sent no request, closed.\n", i + 1);
			write_closing(&client->out, "idle");
			end_client(client, now);
		}
		if (client->closing && now >= client->close_at) {
			LOGP(DCONTROL, LOGL_NOTICE, "Control socket: client %d has not taken its last answers, closed.\n", i + 1);
			close_client(client);
			continue;
		}
		if (!client->closing)
			serve_subscriptions(client, now, 0);
		if (send_output(client, now) < 0 || (client->feed.header && !client->out.len && send_feed(client) < 0))
			close_client(client);
	}
}

/*
 * The program
 */

typedef struct program_status {
	char	root[40];
	int	kind;
	double	started_at;
} program_status_t;

static const char *const program_kinds[] = { "tool", "network", "pager", "radio", "backend", NULL };

static const control_field_t program_fields[] = {
	{ .name = "root", .type = CONTROL_STRING, .offset = offsetof(program_status_t, root), .help = "path of the program's own components, empty: none" },
	{ .name = "kind", .type = CONTROL_ENUM, .offset = offsetof(program_status_t, kind), .choices = program_kinds },
	{ .name = "started_at", .type = CONTROL_TIME, .offset = offsetof(program_status_t, started_at) },
	{ .name = NULL }
};

static const control_field_t exit_fields[] = {
	{ .name = "code", .type = CONTROL_INT, .offset = 0, .help = "exit code of the program" },
	{ .name = NULL }
};

static const control_event_t program_events[] = {
	{ .name = "exit", .help = "the program ends, the connections are closed after it", .fields = exit_fields },
	{ .name = NULL }
};

static program_status_t program_status;
static int program_told, exit_code;

static void program_get_status(void __attribute__((unused)) *obj, void *status)
{
	*(program_status_t *)status = program_status;
}

static const char *program_root(void)
{
	return program_status.root;
}

static const char *program_kind(void)
{
	return program_kinds[program_status.kind];
}

static const control_component_t program_component = {
	.path = "program", .help = "the program itself", .kind = "program", .status = program_fields, .status_size = sizeof(program_status_t),
	.get_status = program_get_status, .events = program_events,
};

void control_program(const char *root, const char *kind)
{
	int i;

	if (program_told)
		return;
	program_told = 1;
	snprintf(program_status.root, sizeof(program_status.root), "%s", root ? root : "");
	for (i = 0; kind && program_kinds[i]; i++) {
		if (!strcmp(program_kinds[i], kind))
			program_status.kind = i;
	}
}

void control_exit_code(int code)
{
	exit_code = code;
}

/*
 * The socket
 */

const char *control_where(void)
{
	return where_text;
}

/* A process listens on this path */
static int is_served(const struct sockaddr_un *a)
{
	int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0), rc;

	if (fd < 0)
		return 0;
	rc = connect(fd, (const struct sockaddr *)a, sizeof(*a));
	/* a full queue is a live process, too */
	rc = rc == 0 || errno == EAGAIN;
	close(fd);
	return rc;
}

static int open_unix(const char *path)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX };
	struct stat st;
	mode_t mask;
	int fd, rc;

	if (strlen(path) >= sizeof(a.sun_path))
		return -ENAMETOOLONG;
	strcpy(a.sun_path, path);
	if (lstat(path, &st) == 0) {
		/* only the socket of a process that has ended is replaced */
		if (!S_ISSOCK(st.st_mode))
			return -EEXIST;
		if (is_served(&a))
			return -EADDRINUSE;
		unlink(path);
	}
	fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
	if (fd < 0)
		return -errno;
	/* the file mode is the access control: only this user */
	mask = umask(0177);
	rc = bind(fd, (struct sockaddr *)&a, sizeof(a)) < 0 ? -errno : 0;
	umask(mask);
	if (rc == 0 && listen(fd, MAX_CLIENTS) < 0)
		rc = -errno;
	if (rc < 0) {
		close(fd);
		return rc;
	}
	return fd;
}

/* "<address>:<port>" */
static int open_tcp(const char *text)
{
	struct sockaddr_in a = { .sin_family = AF_INET };
	const char *colon = strrchr(text, ':');
	char address[32], *end;
	long port;
	int fd, on = 1, rc;

	if (!colon || (size_t)(colon - text) >= sizeof(address))
		return -EINVAL;
	memcpy(address, text, colon - text);
	address[colon - text] = '\0';
	port = strtol(colon + 1, &end, 10);
	if (end == colon + 1 || *end || port < 1 || port > 65535 || inet_pton(AF_INET, address, &a.sin_addr) != 1)
		return -EINVAL;
	/* the secret crosses the connection as plain text: this computer only */
	if ((ntohl(a.sin_addr.s_addr) >> 24) != 127)
		return -EACCES;
	a.sin_port = htons(port);
	fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
	if (fd < 0)
		return -errno;
	setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
	if (bind(fd, (struct sockaddr *)&a, sizeof(a)) < 0 || listen(fd, MAX_CLIENTS) < 0) {
		rc = -errno;
		close(fd);
		return rc;
	}
	return fd;
}

/* The secret of the TCP socket from its file in the directory of the sockets; the file is made when it
 * is missing. It is taken only as a file of this user that nobody else can read. */
static int load_secret(const char *dir)
{
	unsigned char random[CONTROL_SECRET_LEN / 2];
	char path[512], temp[540], text[CONTROL_SECRET_LEN + 1];
	struct stat st;
	int fd, i, rc = 0;

	snprintf(path, sizeof(path), "%s/" CONTROL_SECRET_FILE, dir);
	fd = open(path, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
	if (fd < 0 && errno == ENOENT) {
		if (getrandom(random, sizeof(random), 0) != (ssize_t)sizeof(random))
			return -EIO;
		for (i = 0; i < (int)sizeof(random); i++)
			sprintf(text + 2 * i, "%02x", random[i]);
		snprintf(temp, sizeof(temp), "%s.%d", path, (int)getpid());
		unlink(temp);
		fd = open(temp, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0600);
		if (fd < 0)
			return -errno;
		if (fchmod(fd, 0600) < 0 || write(fd, text, CONTROL_SECRET_LEN) != CONTROL_SECRET_LEN)
			rc = -EIO;
		close(fd);
		/* a program that started at the same time may have made the file: then its secret is taken */
		if (rc == 0 && link(temp, path) < 0 && errno != EEXIST)
			rc = -errno;
		unlink(temp);
		if (rc < 0)
			return rc;
		fd = open(path, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
	}
	if (fd < 0)
		return -errno;
	if (fstat(fd, &st) < 0 || !S_ISREG(st.st_mode) || st.st_uid != getuid() || (st.st_mode & 077)) {
		LOGP(DCONTROL, LOGL_NOTICE, "%s is not a file of this user with mode 0600.\n", path);
		rc = -EPERM;
	} else if (read(fd, secret, CONTROL_SECRET_LEN) != CONTROL_SECRET_LEN || strspn(secret, "0123456789abcdef") != CONTROL_SECRET_LEN) {
		LOGP(DCONTROL, LOGL_NOTICE, "%s has not %d hexadecimal digits, remove it to get a new one.\n", path, CONTROL_SECRET_LEN);
		rc = -EINVAL;
	}
	close(fd);
	if (rc < 0)
		memset(secret, 0, sizeof(secret));
	return rc;
}

/* The directory of the sockets, made if it is missing */
static int socket_directory(char *path, size_t len)
{
	return control_private_path(path, len, NULL);
}

/* Remove the sockets "<program>-<process id>.sock" of this program in the directory whose process has ended */
static void remove_old_sockets(const char *dir)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX };
	const struct dirent *entry;
	struct stat st;
	char prefix[48], *end;
	size_t len;
	long pid;
	DIR *d;

	d = opendir(dir);
	if (!d)
		return;
	len = snprintf(prefix, sizeof(prefix), "%.40s-", program_name);
	while ((entry = readdir(d))) {
		if (strncmp(entry->d_name, prefix, len) || entry->d_name[len] < '1' || entry->d_name[len] > '9')
			continue;
		errno = 0;
		pid = strtol(entry->d_name + len, &end, 10);
		if (strcmp(end, ".sock") || errno || pid > INT_MAX)
			continue;
		if (kill(pid, 0) == 0 || errno != ESRCH)
			continue;
		if (snprintf(a.sun_path, sizeof(a.sun_path), "%s/%s", dir, entry->d_name) >= (int)sizeof(a.sun_path))
			continue;
		if (lstat(a.sun_path, &st) < 0 || !S_ISSOCK(st.st_mode) || is_served(&a))
			continue;
		if (unlink(a.sun_path) == 0)
			LOGP(DCONTROL, LOGL_INFO, "Control socket %s of an ended process removed.\n", a.sun_path);
	}
	closedir(d);
}

int control_start(const char *program, const char *version, const char *where)
{
	char path[512], dir[400] = "";
	struct timespec t;
	entry_t *e;
	int fd, i, rc;

	/* the program is set up now: from here on a setting counts as changed */
	for (e = entries; e; e = e->next) {
		if (e->base)
			e->c->get_cfg(e->c->obj, e->base);
	}
	if (listen_fd >= 0)
		return -EBUSY;
	snprintf(program_name, sizeof(program_name), "%s", program);
	snprintf(program_version, sizeof(program_version), "%s", version ? version : "");
	if (where && !strcmp(where, "none"))
		return 0;
	if (where && !strncmp(where, "tcp:", 4)) {
		snprintf(path, sizeof(path), "%s", where);
		fd = open_tcp(where + 4);
		rc = (fd < 0) ? 0 : socket_directory(dir, sizeof(dir));
		if (fd >= 0 && rc == 0)
			rc = load_secret(dir);
		if (rc < 0) {
			close(fd);
			fd = rc;
		}
	} else if (where && strchr(where, '/')) {
		snprintf(path, sizeof(path), "%s", where);
		fd = open_unix(path);
	} else {
		fd = socket_directory(dir, sizeof(dir));
		snprintf(path, sizeof(path), "%s/%.40s%s%.40s.sock", dir, program_name, where ? "-" : "", where ? where : "");
		if (fd == 0) {
			remove_old_sockets(dir);
			fd = open_unix(path);
		}
		if (fd == -EADDRINUSE && !where) {
			snprintf(path, sizeof(path), "%s/%.40s-%d.sock", dir, program_name, (int)getpid());
			fd = open_unix(path);
		}
	}
	if (fd >= 0) {
		where_text = strdup(path);
		if (strncmp(path, "tcp:", 4))
			unlink_path = strdup(path);
	}
	if (fd < 0) {
		LOGP(DCONTROL, LOGL_NOTICE, "No control socket at %s: %s.\n", path,
		     (fd == -EACCES && !strncmp(path, "tcp:", 4)) ? "only a loopback address is possible" : strerror(-fd));
		return fd;
	}
	for (i = 0; i < MAX_CLIENTS; i++)
		clients[i].fd = -1;
	listen_fd = fd;
	next_poll = 0.0;
	clock_gettime(CLOCK_REALTIME, &t);
	program_status.started_at = t.tv_sec + t.tv_nsec / 1e9;
	control_add(&program_component);
	LOGP(DCONTROL, LOGL_INFO, "Control socket %s\n", path);
	return 0;
}

void control_print_help(void)
{
	printf("    --control <name> | <path> | tcp:<address>:<port> | none\n");
	printf("        Socket to read and change the running program (osmo-ctl). By default it\n");
	printf("        is $XDG_RUNTIME_DIR/osmocom/<program>.sock; with a name,\n");
	printf("        <program>-<name>.sock. The address must be a loopback address (127.0.0.1);\n");
	printf("        a client there sends first the secret of the file " CONTROL_SECRET_FILE " in the\n");
	printf("        same directory, which only the user can read. 'none' turns it off.\n");
}

void control_stop(void)
{
	struct pollfd fds[MAX_CLIENTS];
	client_t *client;
	double end;
	int i, n;

	if (listen_fd < 0)
		return;
	control_event(&program_component, "exit", &exit_code);
	for (i = 0; i < MAX_CLIENTS; i++) {
		client = &clients[i];
		if (client->fd < 0)
			continue;
		/* a connection that has become a stream carries no lines */
		if (!client->closing && !is_feed(client))
			write_closing(&client->out, "program ends");
		client->closing = 1;
	}
	/* what is queued is sent as far as the clients take it in this time */
	end = control_time() + STOP_SECONDS;
	do {
		for (i = n = 0; i < MAX_CLIENTS; i++) {
			client = &clients[i];
			if (client->fd < 0)
				continue;
			if (send_output(client, end) < 0 || is_feed(client))
				close_client(client);
			else
				fds[n++] = (struct pollfd){ .fd = client->fd, .events = POLLOUT };
		}
	} while (n && control_time() < end && poll(fds, n, (int)((end - control_time()) * 1000.0) + 1) >= 0);
	for (i = 0; i < MAX_CLIENTS; i++) {
		if (clients[i].fd >= 0)
			close_client(&clients[i]);
	}
	close(listen_fd);
	listen_fd = -1;
	control_remove(&program_component);
	history_clear();
	if (unlink_path)
		unlink(unlink_path);
	free(unlink_path);
	free(where_text);
	unlink_path = where_text = NULL;
}
