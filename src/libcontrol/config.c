/* Settings changed while the program runs, written into its config file */

#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "control.h"
#include "../liboptions/options.h"

typedef struct config_status {
	const char	*file;
	int		changed;
} config_status_t;

/* the changed settings of one save */
typedef struct save_item {
	const control_component_t	*c;
	const setting_t			*s;
	control_option_t		o;		/* its option NULL: it has none */
	char				key[64];
	char				value[300];
	int				flag;		/* the option takes no value */
	int				option;		/* index into the list to save */
	int				saved;
} save_item_t;

typedef struct save_list {
	save_item_t	*items;
	int		count;
} save_list_t;

/* The value as command line options read it: all digits of a number, 1 and 0 for on and off */
static void format_value(const setting_t *s, const void *cfg, char *text, size_t len)
{
	const char *field = (const char *)cfg + s->offset;

	if (s->type == SETTING_DOUBLE)
		snprintf(text, len, "%.15g", *(const double *)field);
	else if (s->type == SETTING_BOOL)
		snprintf(text, len, "%d", !!*(const int *)field);
	else
		setting_format(s, cfg, text, len);
}

static void find_option(save_item_t *item)
{
	const control_option_t *o;

	for (o = item->c->options; o && o->setting; o++) {
		if (!strcmp(o->setting, item->s->name)) {
			item->o = *o;
			return;
		}
	}
	if (item->c->option_list) {
		snprintf(item->key, sizeof(item->key), "%s=", setting_key(item->s));
		item->o = (control_option_t){ .setting = item->s->name, .option = item->c->option_list, .also = item->c->option_list_also, .key = item->key };
	}
}

static void take_setting(void *arg, const control_component_t *c, const setting_t *s, const void *cfg)
{
	save_list_t *list = arg;
	save_item_t *item = &list->items[list->count];

	item->c = c;
	item->s = s;
	find_option(item);
	if (item->o.choose) {
		item->o.option = item->o.choose(cfg, item->value, sizeof(item->value));
		item->flag = !item->value[0];
	} else {
		format_value(s, cfg, item->value, sizeof(item->value));
	}
	list->count++;
}

/* The saved ones do not count as changed any more */
static void setting_saved(void *arg, const control_component_t *c, const setting_t *s, const void *cfg)
{
	const save_list_t *list = arg;
	int i;

	for (i = 0; i < list->count; i++) {
		if (list->items[i].c == c && list->items[i].s == s && list->items[i].saved)
			control_setting_saved(c, s, cfg);
	}
}

static void write_name(json_out_t *result, const save_item_t *item)
{
	char addr[256];

	snprintf(addr, sizeof(addr), "%s.%s", item->c->path, item->s->name);
	json_open(result, NULL, '{');
	json_string(result, "setting", addr);
}

static int run_save(void __attribute__((unused)) *obj, const void __attribute__((unused)) *args, json_out_t *result, char *why, size_t len)
{
	int n = control_changed_settings(NULL, NULL), i, options_n = 0, rc = 0;
	save_list_t list = { .items = calloc(n + 1, sizeof(*list.items)) };
	option_save_t *options = calloc(n + 1, sizeof(*options));
	const char *refused;
	int scope;

	if (!options_file()) {
		snprintf(why, len, "the program was started without a config file (--no-config)");
		rc = -ENOENT;
		goto done;
	}
	if (!list.items || !options) {
		snprintf(why, len, "no memory");
		rc = -ENOMEM;
		goto done;
	}
	control_changed_settings(take_setting, &list);
	for (i = 0; i < list.count; i++) {
		save_item_t *item = &list.items[i];

		if (!item->o.option)
			continue;
		item->option = options_n++;
		options[item->option] = (option_save_t){ .option = item->o.option, .also = item->o.also, .key = item->o.key,
							 .value = item->flag ? NULL : item->value,
							 .scope = item->c->option_scope, .scope_only = item->c->option_scope_only };
	}
	rc = options_save(options, options_n);
	if (rc < 0) {
		snprintf(why, len, "%s: %s", options_file(), strerror(-rc));
		goto done;
	}

	json_string(result, "file", options_file());
	json_open(result, "saved", '[');
	for (i = 0; i < list.count; i++) {
		save_item_t *item = &list.items[i];

		if (!item->o.option || options[item->option].refused)
			continue;
		item->saved = 1;
		write_name(result, item);
		json_string(result, "option", item->o.option);
		if (item->o.key)
			json_string(result, "key", item->o.key);
		if (!item->flag)
			json_string(result, "value", item->value);
		/* the command line is read after the file */
		scope = item->c->option_scope_only ? 0 : item->c->option_scope;
		json_bool(result, "command_line_wins", option_on_command_line_of(scope, item->o.option, item->o.key)
			  || (item->o.also && option_on_command_line_of(scope, item->o.also, NULL)));
		json_close(result, '}');
	}
	json_close(result, ']');
	control_changed_settings(setting_saved, &list);
	json_open(result, "not_saved", '[');
	for (i = 0; i < list.count; i++) {
		save_item_t *item = &list.items[i];

		refused = !item->o.option ? (item->o.choose ? "there is no option for this value" : "there is no option for it") : options[item->option].refused;
		if (!refused)
			continue;
		write_name(result, item);
		json_string(result, "why", refused);
		json_close(result, '}');
	}
	json_close(result, ']');
done:
	free(list.items);
	free(options);
	return rc;
}

static const control_field_t fields[] = {
	{ .name = "file", .type = CONTROL_TEXT, .offset = offsetof(config_status_t, file), .help = "read at the start, before the command line" },
	{ .name = "changed", .type = CONTROL_INT, .offset = offsetof(config_status_t, changed), .help = "settings changed since the start and not saved" },
	{ .name = NULL }
};

static void get_status(void __attribute__((unused)) *obj, void *status)
{
	config_status_t *s = status;

	s->file = options_file();
	s->changed = control_changed_settings(NULL, NULL);
}

static const control_field_t save_result[] = {
	{ .name = "file", .type = CONTROL_TEXT, .help = "the config file" },
	{ .name = "saved", .type = CONTROL_LIST, .help = "of each setting: setting (its address), option, key (in an option with a list of values), value (not with an option that has none), "
	  "command_line_wins (the option is on the command line too, which is read after the file)" },
	{ .name = "not_saved", .type = CONTROL_LIST, .help = "setting, why" },
	{ .name = NULL }
};

static const control_action_t actions[] = {
	{ .name = "save", .help = "write the settings changed since the start into the config file", .result = save_result, .run = run_save },
	{ .name = NULL }
};

static const control_component_t config = {
	.path = "config", .help = "the config file of the program", .kind = "config",
	.status = fields, .status_size = sizeof(config_status_t), .get_status = get_status, .actions = actions,
};

void config_control_add(void)
{
	control_add(&config);
}
