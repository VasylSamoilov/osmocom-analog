/* The phones a network has heard (subscribers.h) */

#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/time.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../libdisplay/display.h"
#include "../libtime/get_time.h"
#include "call.h"
#include "subscribers.h"

#define SUBSCRIBERS_MAX	10000
#define SAVE_AFTER	5.0	/* s after a change, so that several changes are written once */
#define FILE_FORMAT	"osmocom-analog subscribers 1"

/* what is shown and stored */
typedef struct info {
	char		number[33];
	int		state;		/* enum subscriber_state */
	char		how[24], ids[96], channel[16];
	double		first, last;	/* s since 1970 */
	unsigned long	count;		/* how often heard */
	int		heard;		/* since the program has started */
	int		call;		/* 0: none */
	char		name[64], note[512];	/* given with the action describe */
} info_t;

typedef struct subscriber {
	struct subscriber	*next;
	info_t			info;
	int			forget;
	int			offered;
	control_component_t	c;
	char			path[80];
} subscriber_t;

static subscriber_t *subscribers;
static char network[32], list_path[48];
static char file_name[512];		/* empty: not kept */
static int lock_fd = -1;
static double changed_at;		/* control_time(), 0: nothing to write */

/* in the order of enum subscriber_state */
static const char *const states[] = { "registered", "deregistered", "seen", "gone", NULL };

/*
 * control socket
 */

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(struct_name, member), .unit = field_unit, .help = field_help }

typedef struct subscriber_status {
	info_t		info;
	char		ids[3 * sizeof(((info_t *)0)->ids)];	/* as JSON */
	char		channel_path[48];
} subscriber_status_t;

#define INFO(member, field_type, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(subscriber_status_t, info.member), .help = field_help }

static const control_field_t subscriber_fields[] = {
	INFO(number, CONTROL_STRING, NULL),
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(subscriber_status_t, info.state), .choices = states,
	  .help = "seen: it called or answered, but did not register; gone: it no longer answers when it is checked, or the base station has lost it" },
	INFO(how, CONTROL_STRING, "what the phone sent last"),
	FIELD(subscriber_status_t, ids, CONTROL_JSON, NULL, "identities other than the number, by name (esn, password, card ...); null: none is known"),
	INFO(channel, CONTROL_STRING, "where it was heard last"),
	FIELD(subscriber_status_t, channel_path, CONTROL_STRING, NULL, "the component of this channel, empty: none"),
	{ .name = "first_at", .type = CONTROL_TIME, .offset = offsetof(subscriber_status_t, info.first), .help = "when it was heard first" },
	{ .name = "last_at", .type = CONTROL_TIME, .offset = offsetof(subscriber_status_t, info.last), .help = "when it was heard last" },
	INFO(count, CONTROL_ULONG, "how often it was heard"),
	INFO(heard, CONTROL_BOOL, "heard since the program has started; no: known from the file"),
	INFO(call, CONTROL_INT, "number of its call, 0: none"),
	INFO(name, CONTROL_STRING, "given with describe"),
	INFO(note, CONTROL_STRING, "given with describe"),
	{ .name = NULL }
};

/* "esn=1 scm=2" as {"esn":"1","scm":"2"}; a word without '=' belongs to the value before it */
static void ids_to_json(const char *ids, char *text, size_t size)
{
	char copy[sizeof(((info_t *)0)->ids)], *name, *value, *next, *equal;
	json_out_t out = { 0 };

	snprintf(copy, sizeof(copy), "%s", ids);
	json_open(&out, NULL, '{');
	for (name = copy; name && (value = strchr(name, '=')); name = next) {
		*value++ = '\0';
		equal = strchr(value, '=');
		for (next = equal; next && next > value && *next != ' '; next--)
			;
		if (next && *next == ' ')
			*next++ = '\0';
		else
			next = NULL;
		json_string(&out, name, value);
	}
	json_close(&out, '}');
	if (!out.nomem && out.len > 2 && out.len < size)
		strcpy(text, out.text);
	json_free(&out);
}

static void subscriber_get_status(void *obj, void *status)
{
	const subscriber_t *s = obj;
	subscriber_status_t *st = status;
	info_t *info = &st->info;
	call_info_t call;
	int i, callref;

	*info = s->info;
	i = info->channel[0] ? display_status_find(info->channel) : -1;
	if (i >= 0)
		snprintf(st->channel_path, sizeof(st->channel_path), "%s/ch%d", network, i);
	ids_to_json(s->info.ids, st->ids, sizeof(st->ids));
	info->call = 0;
	for (i = 0; !info->call && (callref = call_get_callref(i)); i++) {
		if (call_get_info(callref, &call) == 0 && call.state != CALL_INFO_DISCONNECT
		 && !strcmp(call.from_phone ? call.caller : call.called, s->info.number))
			info->call = callref;
	}
}

static void set_changed(void)
{
	if (!changed_at)
		changed_at = control_time();
}

/* removed by subscribers_poll(), the component is still in use here */
static int run_forget(void *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	subscriber_t *s = obj;

	s->forget = 1;
	return 0;
}

static int run_forget_all(void __attribute__((unused)) *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	subscriber_t *s;

	for (s = subscribers; s; s = s->next)
		s->forget = 1;
	return 0;
}

typedef struct describe_args {
	char	name[sizeof(((info_t *)0)->name)], note[sizeof(((info_t *)0)->note)];
} describe_args_t;

static const setting_t describe_args[] = {
	{ .name = "name", .type = SETTING_STRING, .offset = offsetof(describe_args_t, name), .max = sizeof(((describe_args_t *)0)->name), .range = SETTING_REFUSE,
	  .help = "who or what it is; without it the name is empty" },
	{ .name = "note", .type = SETTING_STRING, .offset = offsetof(describe_args_t, note), .max = sizeof(((describe_args_t *)0)->note), .range = SETTING_REFUSE,
	  .help = "any text; without it the note is empty" },
	{ .name = NULL }
};

static int run_describe(void *obj, const void *args, json_out_t __attribute__((unused)) *result, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	const describe_args_t *a = args;
	subscriber_t *s = obj;

	strcpy(s->info.name, a->name);
	strcpy(s->info.note, a->note);
	set_changed();
	control_changed(&s->c);
	return 0;
}

static const control_action_t subscriber_actions[] = {
	{ .name = "describe", .help = "its name and a note, kept with it in the file", .args = describe_args, .args_size = sizeof(describe_args_t), .run = run_describe },
	{ .name = "forget", .help = "take it from the list and from the file", .run = run_forget },
	{ .name = NULL }
};

static const control_action_t list_actions[] = {
	{ .name = "forget_all", .help = "empty the list and the file", .run = run_forget_all },
	{ .name = NULL }
};

typedef struct list_status {
	int		known, registered;
	const char	*file;
} list_status_t;

static const control_field_t list_fields[] = {
	FIELD(list_status_t, known, CONTROL_INT, NULL, "phones in the list"),
	FIELD(list_status_t, registered, CONTROL_INT, NULL, "of them registered"),
	FIELD(list_status_t, file, CONTROL_TEXT, NULL, "keeps the list over a restart, unknown: none"),
	{ .name = NULL }
};

static void list_get_status(void __attribute__((unused)) *obj, void *status)
{
	list_status_t *st = status;
	const subscriber_t *s;

	memset(st, 0, sizeof(*st));
	for (s = subscribers; s; s = s->next) {
		st->known++;
		st->registered += (s->info.state == SUBSCRIBER_REGISTERED);
	}
	st->file = file_name[0] ? file_name : NULL;
}

/* the events give the phone as it is in the list after them */
static const control_field_t event_fields[] = {
	{ .name = "number", .type = CONTROL_STRING, .offset = offsetof(info_t, number) },
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(info_t, state), .choices = states },
	{ .name = "how", .type = CONTROL_STRING, .offset = offsetof(info_t, how), .help = "what the phone sent last" },
	{ .name = "channel", .type = CONTROL_STRING, .offset = offsetof(info_t, channel), .help = "where it was heard last" },
	{ .name = NULL }
};

static const control_event_t list_events[] = {
	{ .name = "heard", .help = "a phone has registered, deregistered, called or answered", .fields = event_fields },
	{ .name = "gone", .help = "a registered phone no longer answers", .fields = event_fields },
	{ .name = NULL }
};

static const control_component_t list = {
	.path = list_path, .help = "phones the network has heard",
	.status = list_fields, .status_size = sizeof(list_status_t), .get_status = list_get_status, .actions = list_actions,
	.events = list_events,
};

/*
 * list
 */

static subscriber_t *find(const char *number)
{
	subscriber_t *s;

	for (s = subscribers; s && strcmp(s->info.number, number); s = s->next)
		;
	return s;
}

static subscriber_t *add(const char *number)
{
	static int full;
	subscriber_t *s, **last;
	int n = 0;
	char *p;

	for (last = &subscribers; *last; last = &(*last)->next)
		n++;
	s = (n < SUBSCRIBERS_MAX) ? calloc(1, sizeof(*s)) : NULL;
	if (!s) {
		if (!full)
			LOGP(DDB, LOGL_NOTICE, "The list of phones is full, no more are added.\n");
		full = 1;
		return NULL;
	}
	full = 0;
	*last = s;
	snprintf(s->info.number, sizeof(s->info.number), "%s", number);
	snprintf(s->path, sizeof(s->path), "%s/subscribers/%s", network, s->info.number);
	/* a path has no '.' and a component no '/' */
	for (p = s->path + strlen(list_path) + 1; *p; p++) {
		if (!isalnum((unsigned char)*p) && *p != '-')
			*p = '_';
	}
	s->c = (control_component_t){
		.path = s->path, .help = "a phone", .kind = "subscriber", .obj = s, .status = subscriber_fields, .status_size = sizeof(subscriber_status_t),
		.get_status = subscriber_get_status, .actions = subscriber_actions,
	};
	s->offered = (control_add(&s->c) == 0);
	return s;
}

static void drop(subscriber_t **sp)
{
	subscriber_t *s = *sp;

	*sp = s->next;
	if (s->offered)
		control_remove(&s->c);
	free(s);
}

void subscriber_heard(const char *number, enum subscriber_state state, const char *how, const char *ids, const char *channel)
{
	subscriber_t *s;

	if (!network[0] || !number || !number[0])
		return;
	s = find(number);
	if (!s) {
		s = add(number);
		if (!s)
			return;
		s->info.first = get_time();
		s->info.state = state;
	}
	/* a phone told to be forgotten that is heard again before that is done, stays */
	s->forget = 0;
	/* a registration lasts: the phone that calls is the one that has registered */
	if (state == SUBSCRIBER_SEEN && (s->info.state == SUBSCRIBER_REGISTERED || s->info.state == SUBSCRIBER_GONE))
		state = SUBSCRIBER_REGISTERED;
	s->info.state = state;
	s->info.last = get_time();
	s->info.count++;
	s->info.heard = 1;
	if (how)
		snprintf(s->info.how, sizeof(s->info.how), "%s", how);
	if (ids)
		snprintf(s->info.ids, sizeof(s->info.ids), "%s", ids);
	if (channel)
		snprintf(s->info.channel, sizeof(s->info.channel), "%s", channel);
	set_changed();
	if (s->offered)
		control_changed(&s->c);
	control_event(&list, "heard", &s->info);
}

/* 1: it was registered */
static int set_gone(subscriber_t *s)
{
	if (s->info.state != SUBSCRIBER_REGISTERED)
		return 0;
	s->info.state = SUBSCRIBER_GONE;
	set_changed();
	if (s->offered)
		control_changed(&s->c);
	return 1;
}

void subscriber_gone(const char *number)
{
	subscriber_t *s = (network[0] && number) ? find(number) : NULL;

	if (s && set_gone(s))
		control_event(&list, "gone", &s->info);
}

void subscribers_all_gone(void)
{
	subscriber_t *s;

	/* without an event for each of up to SUBSCRIBERS_MAX phones */
	for (s = subscribers; s; s = s->next)
		set_gone(s);
}

int subscribers_print(void)
{
	const subscriber_t *s;
	int n = 0;

	LOGP(DDB, LOGL_NOTICE, "Registered phones:\n");
	for (s = subscribers; s; s = s->next) {
		if (s->info.state != SUBSCRIBER_REGISTERED)
			continue;
		LOGP(DDB, LOGL_NOTICE, " - '%s' %s%s\n", s->info.number, s->info.ids, s->info.heard ? "" : " (known from the file)");
		n++;
	}
	if (!n)
		LOGP(DDB, LOGL_NOTICE, " - none\n");
	return n;
}

/*
 * file: a line that names the format, then a JSON object for each phone
 */

static int save(void)
{
	json_out_t out = { 0 };
	const subscriber_t *s;
	char tmp[sizeof(file_name) + 8];
	size_t done;
	ssize_t n;
	int fd, rc = 0;

	json_open(&out, NULL, '{');
	json_string(&out, "format", FILE_FORMAT);
	json_close(&out, '}');
	json_newline(&out);
	for (s = subscribers; s; s = s->next) {
		if (s->forget)
			continue;
		json_open(&out, NULL, '{');
		json_string(&out, "number", s->info.number);
		json_string(&out, "state", states[s->info.state]);
		json_string(&out, "how", s->info.how);
		json_string(&out, "ids", s->info.ids);
		json_string(&out, "channel", s->info.channel);
		json_integer(&out, "first", (long long)s->info.first);
		json_integer(&out, "last", (long long)s->info.last);
		json_integer(&out, "count", s->info.count);
		json_string(&out, "name", s->info.name);
		json_string(&out, "note", s->info.note);
		json_close(&out, '}');
		json_newline(&out);
	}
	if (out.nomem) {
		json_free(&out);
		return -ENOMEM;
	}
	snprintf(tmp, sizeof(tmp), "%s.new", file_name);
	fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
	if (fd < 0)
		rc = -errno;
	for (done = 0; rc == 0 && done < out.len; done += n) {
		n = write(fd, out.text + done, out.len - done);
		if (n < 0)
			rc = -errno;
	}
	if (fd >= 0 && close(fd) < 0 && rc == 0)
		rc = -errno;
	if (rc == 0 && rename(tmp, file_name) < 0)
		rc = -errno;
	if (rc < 0 && fd >= 0)
		unlink(tmp);
	json_free(&out);
	return rc;
}

static void copy_text(const json_node_t *line, const char *key, char *to, size_t size)
{
	const char *text = json_get_string(line, key);

	snprintf(to, size, "%s", text ? text : "");
}

static double get_number(const json_node_t *line, const char *key)
{
	const json_node_t *node = json_get(line, key);

	return (node && node->type == JSON_NUMBER) ? strtod(node->text, NULL) : 0.0;
}

/* 0, also without a file; -errno; -EBADMSG: a line that is not ours */
static int load(void)
{
	json_node_t nodes[16];
	char line[8192];
	const char *number, *state;
	subscriber_t *s;
	int n, i, rc = 0;
	FILE *fp;

	fp = fopen(file_name, "re");
	if (!fp)
		return (errno == ENOENT) ? 0 : -errno;
	for (n = 1; rc == 0 && fgets(line, sizeof(line), fp); n++) {
		rc = -EBADMSG;
		if (json_parse(nodes, sizeof(nodes) / sizeof(nodes[0]), line) < 0)
			break;
		if (n == 1) {
			const char *format = json_get_string(nodes, "format");

			if (!format || strcmp(format, FILE_FORMAT))
				break;
			rc = 0;
			continue;
		}
		number = json_get_string(nodes, "number");
		state = json_get_string(nodes, "state");
		for (i = 0; state && states[i] && strcmp(states[i], state); i++)
			;
		if (!number || !number[0] || strlen(number) >= sizeof(s->info.number) || !state || !states[i] || find(number))
			break;
		s = add(number);
		if (!s) {
			rc = -ENOMEM;
			break;
		}
		s->info.state = i;
		copy_text(nodes, "how", s->info.how, sizeof(s->info.how));
		copy_text(nodes, "ids", s->info.ids, sizeof(s->info.ids));
		copy_text(nodes, "channel", s->info.channel, sizeof(s->info.channel));
		copy_text(nodes, "name", s->info.name, sizeof(s->info.name));
		copy_text(nodes, "note", s->info.note, sizeof(s->info.note));
		s->info.first = get_number(nodes, "first");
		s->info.last = get_number(nodes, "last");
		s->info.count = (unsigned long)get_number(nodes, "count");
		rc = 0;
	}
	if (rc == 0 && ferror(fp))
		rc = -EIO;
	fclose(fp);
	if (rc < 0)
		LOGP(DDB, LOGL_ERROR, "Cannot read the phones of '%s' at line %d (%s). It is left as it is, changes are not kept.\n", file_name, n, strerror(-rc));
	return rc;
}

/* The lock is a file of its own, because saving replaces the other one */
static int lock(void)
{
	char name[sizeof(file_name) + 8];

	snprintf(name, sizeof(name), "%s.lock", file_name);
	lock_fd = open(name, O_RDWR | O_CREAT | O_CLOEXEC, 0600);
	if (lock_fd < 0)
		return -errno;
	if (flock(lock_fd, LOCK_EX | LOCK_NB) < 0) {
		close(lock_fd);
		lock_fd = -1;
		return -EBUSY;
	}
	return 0;
}

static int default_file(const char *name)
{
	const char *home = getenv("HOME");
	char dir[400];

	if (!home || !home[0] || snprintf(dir, sizeof(dir), "%s/.osmocom", home) >= (int)sizeof(dir) - 10)
		return -ENOENT;
	mkdir(dir, 0755);
	strcat(dir, "/analog");
	mkdir(dir, 0755);
	snprintf(file_name, sizeof(file_name), "%s/%s.subscribers", dir, name);
	return 0;
}

int subscribers_open(const char *name, const char *file)
{
	int rc = 0;

	subscribers_close();
	snprintf(network, sizeof(network), "%s", name);
	snprintf(list_path, sizeof(list_path), "%s/subscribers", network);
	control_limit("subscribers", SUBSCRIBERS_MAX);
	rc = control_add(&list);
	if (rc < 0) {
		network[0] = '\0';
		return rc;
	}
	if (file && !strcmp(file, "none"))
		return 0;
	if (!file)
		rc = default_file(name);
	else if (snprintf(file_name, sizeof(file_name), "%s", file) >= (int)sizeof(file_name))
		rc = -ENAMETOOLONG;
	if (rc == 0) {
		rc = lock();
		if (rc == -EBUSY)
			LOGP(DDB, LOGL_NOTICE, "Another program keeps its phones in '%s', those of this one are not kept. Give another file with --subscribers.\n", file_name);
		else if (rc < 0)
			LOGP(DDB, LOGL_ERROR, "Cannot keep the phones in '%s': %s\n", file_name, strerror(-rc));
		else
			rc = load();
	}
	if (rc < 0) {
		while (subscribers)
			drop(&subscribers);
		file_name[0] = '\0';
		if (lock_fd >= 0)
			close(lock_fd);
		lock_fd = -1;
	}
	return rc;
}

static void write_changes(void)
{
	int rc;

	changed_at = 0;
	if (!file_name[0])
		return;
	rc = save();
	if (rc < 0)
		LOGP(DDB, LOGL_ERROR, "Cannot write the phones to '%s': %s\n", file_name, strerror(-rc));
}

void subscribers_poll(void)
{
	subscriber_t **sp;

	if (!network[0])
		return;
	for (sp = &subscribers; *sp; ) {
		if ((*sp)->forget) {
			drop(sp);
			set_changed();
		} else
			sp = &(*sp)->next;
	}
	if (changed_at && control_time() - changed_at >= SAVE_AFTER)
		write_changes();
}

void subscribers_close(void)
{
	if (!network[0])
		return;
	subscribers_poll();
	if (changed_at)
		write_changes();
	while (subscribers)
		drop(&subscribers);
	control_remove(&list);
	if (lock_fd >= 0)
		close(lock_fd);
	lock_fd = -1;
	file_name[0] = '\0';
	network[0] = '\0';
}

void subscribers_print_help(void)
{
	printf("    --subscribers <file> | none\n");
	printf("        Keep the phones that were heard in this file, 'none' keeps them only while\n");
	printf("        the program runs. (default = ~/.osmocom/analog/<network>.subscribers)\n");
}
