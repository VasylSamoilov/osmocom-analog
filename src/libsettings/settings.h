/* Settings tables: the control API pattern (docs/TODO.md LIB-19), shared by all components.
 *
 * A component keeps its settings in a config struct (x_cfg_t) and describes each field once in
 * a table of setting_t: name, type, unit, range, default, help, what happens out of range and
 * how a change applies. From the table: defaults, parsing a value by name (the command line,
 * the config file and later the API take this one path), formatting it back.
 *
 * The component itself provides (by name, x = its prefix):
 *   x_cfg_defaults(&c)          settings_defaults(x_settings, &c), plus anything computed
 *   x_cfg_check(&c, &bad)       pure: linked fields checked together; 0 or -errno, bad = field
 *   x_apply(obj, &c)            diffs and switches at clean points; 0 or -errno, nothing changed
 *                               on error
 *   x_get_cfg(obj, &c)          what was asked (also while it is pending)
 *   x_get_status(obj, &s)       what happens now (read only; with a change counter)
 *   x_reset(obj)                the working state cleared, the settings kept
 *   x_reset_counters(obj)       the statistics cleared, nothing else
 *   actions by their own names  (once: a tail, a page ...)
 * "Off" is a value of a setting (a mode), never a function. Errors: 0 or -errno. apply runs on
 * the thread of the component's DSP (the main loop).
 */

#ifndef _SETTINGS_H
#define _SETTINGS_H

#include <stddef.h>

enum setting_type {
	SETTING_BOOL,		/* int: 0 / 1 (also on / off, yes / no) */
	SETTING_INT,		/* int */
	SETTING_OCTAL,		/* int, written and read in octal (DCS codes) */
	SETTING_DOUBLE,		/* double */
	SETTING_ENUM,		/* int: the index into choices */
	SETTING_STRING,		/* char[max] (min 0): a name, a path; the default is def_text */
};

/* out of range (min .. max, or not accepted by valid()) */
enum setting_range {
	SETTING_REFUSE,		/* -ERANGE, nothing changed */
	SETTING_CLAMP,		/* to the limit, with a notice */
	SETTING_WARN,		/* taken as given, with a notice (outside the standard, but works) */
};

/* how a change applies */
enum setting_apply {
	SETTING_LIVE,		/* while running, at a clean point */
	SETTING_REINIT,		/* the component is set up again (a short gap) */
	SETTING_RESTART,	/* only at the program's start */
};

typedef struct setting {
	const char	*name;
	enum setting_type type;
	size_t		offset;		/* in the config struct */
	double		def, min, max;	/* min == max: no range */
	const char *const *choices;	/* SETTING_ENUM: the names, NULL terminated; SETTING_STRING: NULL or what it can be, beside empty */
	int		(*valid)(double v);	/* optional: also in range (e.g. a list of values) */
	enum setting_range range;
	enum setting_apply apply;
	const char	*unit, *help;
	const char	*def_text;	/* SETTING_STRING: the default (NULL: empty) */
	const char	*key;		/* what it is called in "name=value" lists of the command line, NULL: its name */
} setting_t;

/* the table ends with a setting whose name is NULL */
const setting_t *setting_find(const setting_t *table, const char *name);
/* what a setting is called in a "name=value" list, and the setting of such a word */
const char *setting_key(const setting_t *s);
const setting_t *setting_find_key(const setting_t *table, const char *key);
void settings_defaults(const setting_t *table, void *cfg);
/* parse text into the field: 0 (notice[0] set when clamped / warned), -EINVAL (not a value
 * of its type), -ERANGE (refused); notice: a line for the log or the caller */
int setting_parse(const setting_t *s, void *cfg, const char *text, char *notice, size_t len);
/* "name=value,name=value ..." into cfg (each through setting_parse); notice() gets every notice
 * (clamped / warned) and the error; 0, or the first error (-EINVAL unknown name or value,
 * -ERANGE refused): the fields before it are set */
int settings_parse_list(const setting_t *table, void *cfg, const char *list, void (*notice)(const char *text));
/* the field as text (as setting_parse reads it) */
int setting_format(const setting_t *s, const void *cfg, char *buf, size_t len);
/* a help line per setting: name, type / choices, range, default, unit, help */
void settings_help(const setting_t *table, const char *prefix);

#endif
