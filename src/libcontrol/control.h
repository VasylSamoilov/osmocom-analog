/* The control socket of a program: its settings, status and actions as JSON lines
 *
 * One JSON object per line. A client asks {"id":1,"op":"get","addr":"sdr/rx.gain"}, the answer
 * carries the same id. Operations: hello, list, get, set, do, subscribe, unsubscribe.
 *
 * What a program offers is a set of components. Each has a path ("sdr/rx"), a settings table
 * (libsettings), a table of status fields, a list of actions and a list of events; any of them may be
 * missing.
 * The address of a field or an action is <path>.<name>, "sdr/rx.gain".
 *
 * All functions and all callbacks run in the thread that calls control_poll(), the main loop.
 */

#ifndef _CONTROL_H
#define _CONTROL_H

#include <stddef.h>
#include "stream.h"
#include "../libsettings/settings.h"
#include "json.h"

#define CONTROL_PROTOCOL	2	/* counted up when something is removed or gets another meaning */

/* The file with the secret of the TCP socket, in the directory of the sockets. A client there sends
 * {"op":"hello","secret":"<the 64 characters of the file>"} as its first request. */
#define CONTROL_SECRET_FILE	"control.secret"
#define CONTROL_SECRET_LEN	64	/* hexadecimal digits */

enum control_type {
	CONTROL_BOOL,		/* int: 0 / 1, negative: not known */
	CONTROL_INT,		/* int */
	CONTROL_LONG,		/* long */
	CONTROL_ULONG,		/* unsigned long */
	CONTROL_DOUBLE,		/* double, not finite: not known */
	CONTROL_ENUM,		/* int: the index into choices, any other value: not known */
	CONTROL_STRING,		/* char[] */
	CONTROL_TEXT,		/* const char *, NULL: not known */
	CONTROL_TIME,		/* double: a moment, seconds since 1970 (UTC), not finite: not known */
	CONTROL_LIST,		/* char[]: a JSON list as text, written with json_list_add(); empty: a list without items */
	CONTROL_JSON,		/* char[]: a JSON object as text; empty: not known */
};

/* A status field: what the program measures or knows, read only */
typedef struct control_field {
	const char		*name;
	enum control_type	type;
	size_t			offset;		/* in the status struct */
	const char *const	*choices;	/* CONTROL_ENUM: the names, NULL terminated; CONTROL_STRING: NULL or all it can be */
	const char		*unit, *help;
	int			ticks;		/* it counts time: read with get and in snapshots, not told as a change */
} control_field_t;

/* A SETTING_STRING among the arguments that an action cannot do without */
typedef struct control_required {
	const char		*arg;
	const char		*pattern;	/* extended regular expression for the whole text, NULL: any text but an empty one */
} control_required_t;

/* Something a program does once */
typedef struct control_action {
	const char		*name, *help;
	const setting_t		*args;		/* NULL: none; one that is not given has its default */
	size_t			args_size;	/* of the struct the table describes */
	const control_required_t *required;	/* the action is refused without them, the table ends with .arg NULL; NULL: none */
	const control_field_t	*result;	/* the members that run() writes to the result, only for list; NULL: none */
	/* 0 or -errno with the reason in why; members of the result may be written to result */
	int			(*run)(void *obj, const void *args, json_out_t *result, char *why, size_t len);
} control_action_t;

/* Something that happens at one moment, a message received; a value that changes is a status field */
typedef struct control_event {
	const char		*name, *help;
	const control_field_t	*fields;	/* what is told with it, NULL: nothing */
} control_event_t;

/* Samples that a client reads from shared memory (stream.h), over TCP from a connection of its own; or that one client
 * writes there for the program. A struct for each stream, with holders, ring and input empty at the start. */
typedef struct control_stream {
	const char		*name, *help, *unit;
	int			channels, rate;
	int			to_program;	/* a client writes it, control_stream_read() gives the samples; 1 is full scale */
	double			scale;		/* of the samples given to control_stream_samples() to the unit, 0: 1 */
	int			holders;	/* clients that read or write it; 0: nothing has to be done for it */
	stream_writer_t		ring;
	stream_input_t		input;		/* to_program */
} control_stream_t;

/* The command line option with the same value as a setting: it is written into the config file */
typedef struct control_option {
	const char		*setting;
	const char		*option;	/* long name, it takes one value */
	const char		*also;		/* NULL or other options that set this value too, separated by spaces; the last one given counts */
	const char		*key;		/* NULL or what is before the value ("olc="), for an option with several keys */
	/* NULL or, where the value of the option is not the one of the setting: writes it to value and returns the
	 * option; value left as "": an option without one. NULL: no option says this. */
	const char		*(*choose)(const void *cfg, char *value, size_t len);
} control_option_t;

/* What a setting can be on the device in use, where the device decides it */
typedef struct control_limits {
	double		min, max;	/* not finite: as the table says */
	char		choices[600];	/* a JSON list as text, written with json_list_add(); empty: as the table says */
} control_limits_t;

typedef struct control_component {
	const char		*path;
	const char		*help;
	const char		*kind;		/* NULL or what a row of a table is: "channel", "call", "subscriber", "message" ... */
	const char		*owner;		/* NULL or who decides about the settings when it is not this program: "backend" */
	void			*obj;		/* given to every callback */

	const setting_t		*settings;	/* ends with a NULL name, as the others */
	size_t			cfg_size;
	void			(*get_cfg)(void *obj, void *cfg);
	/* All or nothing: 0 or -errno with the reason in why. NULL: nothing can be changed here. */
	int			(*apply)(void *obj, const void *cfg, char *why, size_t len);
	/* How a change applies on this device; NULL: as the table says */
	enum setting_apply	(*apply_class)(void *obj, const setting_t *s);
	/* The range or the choices of a setting on this device, for list; NULL: as the table says */
	void			(*limits)(void *obj, const setting_t *s, control_limits_t *limits);
	const control_option_t	*options;	/* of the settings that have one, ends with a NULL setting; NULL: none */
	const char		*option_list;	/* NULL or the option that takes all settings as <name>=<value> */
	const char		*option_list_also;	/* as also in control_option_t */
	int			option_scope;	/* 0, or which of several objects of the program it belongs to, from 1: its options are
						 * written as lines for that object (options_scope_word()) */
	int			option_scope_only;	/* there is only this object: as scope_only in option_save_t */
	int			not_own;	/* no settings to keep: those of another program, or of a call */

	const control_field_t	*status;
	size_t			status_size;
	void			(*get_status)(void *obj, void *status);

	const control_action_t	*actions;
	const control_event_t	*events;
	control_stream_t	*streams;	/* ends with a NULL name */
} control_component_t;

/* Offer a component; the struct and its tables must stay until it is removed. Components may be
 * added and removed at any time, also before the socket is opened.
 * 0, -EINVAL (path missing, or with a '.', or a name is used twice in it), -EEXIST (the path is taken), -ENOMEM */
int control_add(const control_component_t *component);
/* Whether a component has this path */
int control_has(const char *path);
/* Withdraw a component. Its values are read once more, for the clients that were not told the last of them. */
void control_remove(const control_component_t *component);
/* The same for a component whose object is gone already: nothing is read */
void control_remove_gone(const control_component_t *component);
/* The component is complete, or a value of it has changed: its subscribers are told now, not at their interval */
void control_changed(const control_component_t *component);
/* The same at the next pass of the socket, for values that the program still changes after this call */
void control_changed_later(const control_component_t *component);
/* Tell the subscribers of a component that is offered; data: the struct that the fields of the event describe */
void control_event(const control_component_t *component, const char *name, const void *data);

/* The next samples of a stream, one array per channel; main thread. Nothing happens without a holder. */
void control_stream_samples(control_stream_t *stream, double *const *samples, int num);
/* the same with whole frames, in the unit already */
void control_stream_frames(control_stream_t *stream, const float *frames, int num);
/* What the client has written to a stream to the program since the last call: the newest frames, max at most, with values
 * of -1..1. Those that were left out are added to lost. 0 without a holder. */
size_t control_stream_read(control_stream_t *stream, float *frames, size_t max, uint64_t *lost);

/* The settings that are not as they were at control_start(), or when the component was added later,
 * or at control_setting_saved(): calls give() for each and returns their number; cfg has the
 * component's settings of now, give may be NULL. Without those that are not the program's own. */
int control_changed_settings(void (*give)(void *arg, const control_component_t *component, const setting_t *s, const void *cfg), void *arg);
void control_setting_saved(const control_component_t *component, const setting_t *s, const void *cfg);
/* The same settings as a JSON list of objects with "setting" (the address), "saved" and "value" (of now): those that fit into size */
void control_unsaved(char *list, size_t size);
/* Give them their saved values again: those of the setting <path>.<name>, of a component and all below it, or all (""). The
 * settings of a component change together. Writes the lists "reverted" and "not_reverted" to result.
 * 0 or -ENOENT with the reason in why */
int control_revert(const char *addr, json_out_t *result, char *why, size_t len);

/* Offer the component "config" with the action "save"; for programs that read a config file (config.c) */
void config_control_add(void);

/* Open the socket of this program.
 *   NULL           $XDG_RUNTIME_DIR/osmocom/<program>.sock, or <program>-<pid>.sock if another
 *                  process has that name
 *   "none"         no socket
 *   "<name>"       <program>-<name>.sock in the same directory
 *   "<path>"       this path (it has a '/')
 *   "tcp:<address>:<port>"  a loopback address; there is no login
 * 0 or -errno; the reason is logged. The program can go on without the socket. */
int control_start(const char *program, const char *version, const char *where);
/* Serve the clients; now in seconds, any clock that only runs forward. Never waits. */
void control_poll(double now);
/* Such a clock: the time since the computer has started (s) */
double control_time(void);
/* What the component "program" tells about the program: the path of its own components ("nmt"), NULL: none, and
 * its kind: "network", "pager", "radio", "backend", NULL: a tool. The first call counts. */
void control_program(const char *root, const char *kind);
/* The most rows that a table of the program shows ("calls", "messages", "subscribers"), told in the answer to hello */
void control_limit(const char *name, long most);
/* The exit code that the event "exit" of the component "program" tells when the socket is closed; 0 without this call */
void control_exit_code(int code);
/* Command line help of the option --control <where> */
void control_print_help(void);
/* Close the socket and all clients; the components stay */
void control_stop(void);
/* The path or address of the open socket, NULL if there is none */
const char *control_where(void);

/* The name of an errno value ("ERANGE") */
const char *control_errno_name(int err);

#endif /* _CONTROL_H */
