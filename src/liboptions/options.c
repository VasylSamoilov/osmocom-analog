/* command line options and config file parsing
 *
 * (C) 2018 by Andreas Eversberg <jolly@eversberg.eu>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <errno.h>
#include <unistd.h>
#include <sys/stat.h>
#include "options.h"
#include "../liblogging/logging.h"
#include "../libecho/suppressor.h"

const char *selected_config_file = NULL;

/* Echo suppressor configuration with defaults */
echo_suppressor_config_t echo_suppressor_config = {
	.enabled = 1,                    /* on by default, --no-echo-suppressor turns it off */
	.threshold_db = -40.0,           /* TX energy threshold */
	.attenuation_db = 20.0,          /* phone echo measured >= 28 dB down: 20 dB more gives >= 48 dB */
	.hangover_ms = 60,               /* hold time */
	.ramp_ms = 2,                    /* 2ms attack time */
	.release_ms = 200,               /* 200ms release time */
	.doubletalk_threshold_db = 20.0, /* near end: RX above delayed TX - 20 dB (echo is >= 28 dB down) */
	.stats_enabled = 0,              /* Statistics disabled by default */
	.echo_delay_ms = 160             /* SDR echo delay (~150-160ms typical) */
};

typedef struct given {
	struct given *next;
	const char *param;	/* the first parameter, NULL: it has none */
	int scope;		/* options_command_scope() when it was read */
} given_t;

typedef struct option {
	struct option *next;
	int short_option;
	const char *long_option;
	int parameter_count;
	given_t *given;		/* on the command line */
} option_t;

static option_t *option_head = NULL;
static option_t **option_tailp = &option_head;
static char config_path[256];	/* selected_config_file with the home directory */
static const char *scope_word;	/* options_scope_word() */
static int config_scope;	/* of the config file line that is handled */
static int command_scope;	/* options_command_scope() */

static struct options_strdup_entry {
	struct options_strdup_entry *next;
	char s[1];
} *options_strdup_list = NULL;

char *options_strdup(const char *s)
{
	struct options_strdup_entry *o;

	o = malloc(sizeof(struct options_strdup_entry) + strlen(s));
	if (!o) {
		LOGP(DOPTIONS, LOGL_ERROR, "No mem!\n");
		abort();
	}
	o->next = options_strdup_list;
	options_strdup_list = o;
	strcpy(o->s, s);

	return o->s;
}

void option_add(int short_option, const char *long_option, int parameter_count)
{
	option_t *option;

	/* check if option already exists or is not allowed */
	if (!strcmp(long_option, "config") || !strcmp(long_option, "no-config")) {
		LOGP(DOPTIONS, LOGL_ERROR, "Option '%s' is not allowed to add, please fix!\n", option->long_option);
		abort();
	}
	for (option = option_head; option; option = option->next) {
		if (option->short_option == short_option
		 || !strcmp(option->long_option, long_option)) {
			LOGP(DOPTIONS, LOGL_ERROR, "Option '%s' added twice, please fix!\n", option->long_option);
			abort();
		}
	}

	option = calloc(1, sizeof(*option));
	if (!option) {
		LOGP(DOPTIONS, LOGL_ERROR, "No mem!\n");
		abort();
	}

	option->short_option = short_option;
	option->long_option = long_option;
	option->parameter_count = parameter_count;
	*option_tailp = option;
	option_tailp = &(option->next);
}

/* White space and control characters end a word; a byte of a UTF-8 character does not */
static int is_white(char c)
{
	return (unsigned char)c <= ' ';
}

void options_scope_word(const char *word)
{
	scope_word = word;
}

int options_scope(void)
{
	return config_scope;
}

void options_command_scope(int scope)
{
	command_scope = scope;
}

/* Where the option of a config file line begins, and the object the line is for (0: none) */
static const char *line_scope(const char *line, const char *end, int *scope)
{
	size_t n = scope_word ? strlen(scope_word) : 0;
	const char *p;
	int value = 0;

	*scope = 0;
	while (line < end && is_white(*line))
		line++;
	if (!n || (size_t)(end - line) <= n || memcmp(line, scope_word, n) || !is_white(line[n]))
		return line;
	for (p = line + n; p < end && is_white(*p); p++)
		;
	if (p == end || *p < '0' || *p > '9')
		return line;
	for (; p < end && *p >= '0' && *p <= '9' && value < 100000; p++)
		value = value * 10 + (*p - '0');
	if (!value || (p < end && !is_white(*p)))
		return line;
	while (p < end && is_white(*p))
		p++;
	*scope = value;
	return p;
}

/* The path of the config file into config. Returns 1: read it, 0: no file to read, negative: error */
static int config_file_path(int argc, char *argv[], const char *_config_file, char *config, int size)
{
	static const char *home;
	int len;

	/* select for alternative config file */
	if (argc > 2 && !strcmp(argv[1], "--config"))
		selected_config_file = argv[2];
	else
		selected_config_file = _config_file;

	/* select for alternative config file */
	if (argc > 1 && !strcmp(argv[1], "--no-config")) {
		selected_config_file = NULL;
		config_path[0] = '\0';
		return 0;
	}

	/* add home directory */
	if (selected_config_file[0] == '~' && selected_config_file[1] == '/') {
		home = getenv("HOME");
		if (home == NULL)
			return 0;
		len = snprintf(config, size, "%s/%s", home, selected_config_file + 2);
	} else
		len = snprintf(config, size, "%s", selected_config_file);
	if (len < 0 || len >= size) {
		LOGP(DOPTIONS, LOGL_ERROR, "Config file '%s': its full path is longer than %d characters.\n", selected_config_file, size - 1);
		return -EINVAL;
	}

	return 1;
}

/* The parameters of a config file line: copies in args (up to args_max), quoted in params. Returns their number */
static int config_line_params(char *p, char *args[], int args_max, char *params)
{
	char param[256];
	int i, j, quote;

	/* get param from line */
	params[0] = '\0';
	i = 0;
	while (*p) {
		/* copy parameter */
		j = 0;
		quote = 0;
		while (*p) {
			/* escape allows all following characters */
			if (*p == '\\') {
				p++;
				if (*p)
					param[j++] = *p++;
				continue;
			}
			/* no quote, check for them or break on white space */
			if (quote == 0) {
				if (*p == '\'') {
					quote = 1;
					p++;
					continue;
				}
				if (*p == '\"') {
					quote = 2;
					p++;
					continue;
				}
				if (is_white(*p))
					break;
			}
			/* single quote, check for unquote */
			if (quote == 1 && *p == '\'') {
				quote = 0;
				p++;
				continue;
			}
			/* double quote, check for unquote */
			if (quote == 2 && *p == '\"') {
				quote = 0;
				p++;
				continue;
			}
			/* copy character */
			param[j++] = *p++;
		}
		param[j] = '\0';
		if (i < args_max)
			args[i] = options_strdup(param);
		sprintf(strchr(params, '\0'), " '%s'", param);
		/* skip white spaces behind option */
		while (*p && is_white(*p))
			p++;
		i++;
	}

	return i;
}

/* The option with the name opt (logged with its parameters), NULL when there is none */
static option_t *config_find_option(const char *opt, const char *params)
{
	option_t *option;

	/* search option */
	for (option = option_head; option; option = option->next) {
		if (opt[0] == option->short_option && opt[1] == '\0') {
			LOGP(DOPTIONS, LOGL_INFO, "Config file option '%s' ('%s'), parameter%s\n", opt, option->long_option, params);
			break;
		}
		if (!strcmp(opt, option->long_option)) {
			LOGP(DOPTIONS, LOGL_INFO, "Config file option '%s', parameter%s\n", opt, params);
			break;
		}
	}

	return option;
}

int options_config_file(int argc, char *argv[], const char *_config_file, int (*handle_options)(int short_option, int argi, char *argv[]))
{
	char config[256];
	FILE *fp;
	char buffer[256], opt[256], *p, *args[16];
	char params[1024];
	const char *start;
	int line;
	int rc;
	int i, scope;
	option_t *option;

	rc = config_file_path(argc, argv, _config_file, config, sizeof(config));
	if (rc <= 0)
		return rc ? rc : 1;

	strcpy(config_path, config);

	/* open config file */
	fp = fopen(config, "r");
	if (!fp) {
		LOGP(DOPTIONS, LOGL_INFO, "Config file '%s' seems not to exist, using command line options only.\n", config);
		return 1;
	}

	/* parse config file */
	line = 0;
	while((fgets(buffer, sizeof(buffer), fp))) {
		line++;
		/* prevent buffer overflow */
		buffer[sizeof(buffer) - 1] = '\0';
		/* cut away new-line and white spaces */
		while (buffer[0] && is_white(buffer[strlen(buffer) - 1]))
			 buffer[strlen(buffer) - 1] = '\0';
		/* remove white spaces in front of first keyword, and the object of the line */
		start = line_scope(buffer, buffer + strlen(buffer), &scope);
		p = buffer + (start - buffer);
		if ((scope && !*p) || (scope_word && !scope && !strncmp(p, scope_word, strlen(scope_word)) && is_white(p[strlen(scope_word)]))) {
			LOGP(DOPTIONS, LOGL_ERROR, "Config file '%s' at line %d: '%s <number from 1> <option> [<value>]', use '-h' for help!\n", selected_config_file, line, scope_word);
			rc = -EINVAL;
			goto done;
		}
		/* ignore '#' lines */
		if (*p == '#')
			continue;
		/* get option form line */
		i = 0;
		while (!is_white(*p))
			opt[i++] = *p++;
		opt[i] = '\0';
		if (opt[0] == '\0')
			continue;
		/* skip white spaces behind option */
		while (*p && is_white(*p))
			p++;
		i = config_line_params(p, args, sizeof(args) / sizeof(args[0]), params);
		option = config_find_option(opt, params);
		if (!option) {
			LOGP(DOPTIONS, LOGL_ERROR, "Given option '%s' in config file '%s' at line %d is not a valid option, use '-h' for help!\n", opt, selected_config_file, line);
			rc = -EINVAL;
			goto done;
		}
		if (option->parameter_count != i) {
			LOGP(DOPTIONS, LOGL_ERROR, "Given option '%s' in config file '%s' at line %d requires %d parameter(s), use '-h' for help!\n", opt, selected_config_file, line,  option->parameter_count);
			return -EINVAL;
		}
		if (!i)
			args[0] = argv[0];
		config_scope = scope;
		rc = handle_options(option->short_option, 0, args);
		config_scope = 0;
		if (rc <= 0)
			goto done;
	}

done:
	/* close config file */
	fclose(fp);

	return rc;
}

static void remember_given(option_t *option, const char *param)
{
	given_t *given = calloc(1, sizeof(*given));

	if (!given) {
		LOGP(DOPTIONS, LOGL_ERROR, "No mem!\n");
		abort();
	}
	given->param = param;
	given->scope = command_scope;
	given->next = option->given;
	option->given = given;
}

int options_command_line(int argc, char *argv[], int (*handle_options)(int short_option, int argi, char *argv[]))
{
	option_t *option;
	char params[1024];
	int argi, i;
	int rc;

	for (argi = 1; argi < argc; argi++) {
		/* --config */
		if (!strcmp(argv[argi], "--config")) {
			if (argi > 1) {
				LOGP(DOPTIONS, LOGL_ERROR, "Given command line option '%s' must be the first option specified, use '-h' for help!\n", argv[argi]);
				return -EINVAL;
			}
			if (argc <= 2) {
				LOGP(DOPTIONS, LOGL_ERROR, "Given command line option '%s' requires 1 parameter, use '-h' for help!\n", argv[argi]);
				return -EINVAL;
			}
			argi += 1;
			continue;
		}
		if (!strcmp(argv[argi], "--no-config"))
			continue;
		if (argv[argi][0] == '-') {
			if (argv[argi][1] != '-') {
				if (strlen(argv[argi]) != 2) {
					LOGP(DOPTIONS, LOGL_ERROR, "Given command line option '%s' exceeds one character, use '-h' for help!\n", argv[argi]);
					return -EINVAL;
				}
				/* -x */
				for (option = option_head; option; option = option->next) {
					if (argv[argi][1] == option->short_option) {
						if (option->parameter_count && argi + option->parameter_count < argc) {
							params[0] = '\0';
							for (i = 0; i < option->parameter_count; i++)
								sprintf(strchr(params, '\0'), " '%s'", argv[argi + 1 + i]);
							LOGP(DOPTIONS, LOGL_INFO, "Command line option '%s' ('--%s'), parameter%s\n", argv[argi], option->long_option, params);
						} else
							LOGP(DOPTIONS, LOGL_INFO, "Command line option '%s' ('--%s')\n", argv[argi], option->long_option);
						break;
					}
				}
			} else {
				/* --xxxxxx */
				for (option = option_head; option; option = option->next) {
					if (!strcmp(argv[argi] + 2, option->long_option)) {
						if (option->parameter_count && argi + option->parameter_count < argc) {
							params[0] = '\0';
							for (i = 0; i < option->parameter_count; i++)
								sprintf(strchr(params, '\0'), " '%s'", argv[argi + 1 + i]);
							LOGP(DOPTIONS, LOGL_INFO, "Command line option '%s', parameter%s\n", argv[argi], params);
						} else
							LOGP(DOPTIONS, LOGL_INFO, "Command line option '%s'\n", argv[argi]);
						break;
					}
				}
			}
			if (!option) {
				LOGP(DOPTIONS, LOGL_ERROR, "Given command line option '%s' is not a valid option, use '-h' for help!\n", argv[argi]);
				return -EINVAL;
			}
			if (argi + option->parameter_count >= argc) {
				LOGP(DOPTIONS, LOGL_ERROR, "Given command line option '%s' requires %d parameter(s), use '-h' for help!\n", argv[argi], option->parameter_count);
				return -EINVAL;
			}
			remember_given(option, option->parameter_count ? argv[argi + 1] : NULL);
			rc = handle_options(option->short_option, argi + 1, argv);
			if (rc <= 0)
				return rc;
			argi += option->parameter_count;
		} else
			break;
	}

	/* no more options, so we check if there is an option after a non-option parameter */
	for (i = argi; i < argc; i++) {
		if (argv[i][0] == '-') {
			LOGP(DOPTIONS, LOGL_ERROR, "Given command line option '%s' behind command line parameter '%s' not allowed! Please put all command line options before command line parameter(s).\n", argv[i], argv[argi]);
			return -EINVAL;
		}
	}

	return argi;
}

const char *options_file(void)
{
	return config_path[0] ? config_path : NULL;
}

static const option_t *find_option(const char *long_option)
{
	const option_t *option;

	for (option = option_head; option; option = option->next) {
		if (!strcmp(option->long_option, long_option))
			return option;
	}
	return NULL;
}

/* Does the parameter (up to end) set the key, "open=" in "mode=noise,open=8"?
 * 0: no, 1: it sets nothing else, 2: among others. A piece without '=' belongs to the value before it. */
static int param_sets(const char *param, const char *end, const char *key)
{
	const char *p, *next, *q;
	int keys = 0, found = 0;

	for (p = param; p < end; p = next) {
		next = memchr(p, ',', end - p);
		q = next ? next : end;
		next = next ? next + 1 : end;
		if (!memchr(p, '=', q - p))
			continue;
		keys++;
		if ((size_t)(q - p) >= strlen(key) && !strncasecmp(p, key, strlen(key)))
			found = 1;
	}
	return !found ? 0 : (keys == 1) ? 1 : 2;
}

int options_command_line_has(int argc, char *argv[], const char *long_option)
{
	const option_t *wanted = find_option(long_option), *option;
	int argi;

	for (argi = 1; wanted && argi < argc; argi++) {
		if (!strcmp(argv[argi], "--config")) {
			argi++;
			continue;
		}
		if (!strcmp(argv[argi], "--no-config"))
			continue;
		if (argv[argi][0] != '-')
			break;
		for (option = option_head; option; option = option->next) {
			if (argv[argi][1] == '-' ? !strcmp(argv[argi] + 2, option->long_option) : (argv[argi][1] == option->short_option && !argv[argi][2]))
				break;
		}
		if (!option)
			break;
		if (option == wanted)
			return 1;
		argi += option->parameter_count;
	}
	return 0;
}

int option_on_command_line(const char *long_options, const char *key)
{
	return option_on_command_line_of(0, long_options, key);
}

int option_on_command_line_of(int scope, const char *long_options, const char *key)
{
	const option_t *option;
	const given_t *given;
	char names[256], *name, *next;

	snprintf(names, sizeof(names), "%s", long_options);
	for (name = strtok_r(names, " ", &next); name; name = strtok_r(NULL, " ", &next)) {
		option = find_option(name);
		for (given = option ? option->given : NULL; given; given = given->next) {
			if (scope && given->scope != scope)
				continue;
			if (!key || (given->param && param_sets(given->param, given->param + strlen(given->param), key)))
				return 1;
		}
	}
	return 0;
}

/* The line of the config file that options_config_file() reads as this option and value;
 * NULL or why it cannot be written */
static const char *option_line(char *line, size_t size, int scope, const char *long_option, const char *key, const char *value)
{
	const option_t *option = find_option(long_option);
	char object[64] = "";
	size_t n;
	int quote = !key && value && !value[0];
	const char *p;

	if (!option)
		return "this program does not have the option";
	if (scope && !scope_word)
		return "the config file of this program has no lines for one of several";
	if (scope)
		snprintf(object, sizeof(object), "%s %d ", scope_word, scope);
	if (!value) {
		if (option->parameter_count)
			return "the option takes a value";
		snprintf(line, size, "%s%s\n", object, long_option);
		return NULL;
	}
	if (option->parameter_count != 1)
		return "the option does not take one value";
	for (p = key ? strchr(value, ',') : NULL; p; p = strchr(p + 1, ',')) {
		if (p[1 + strcspn(p + 1, ",=")] == '=')
			return "after a comma the value looks like another setting";
	}
	for (p = value; *p; p++) {
		if ((unsigned char)*p < ' ')
			return "a control character in the value";
		if (strchr(" #'\"\\", *p))
			quote = 1;
	}
	n = snprintf(line, size, "%s%s %s%s", object, long_option, quote ? "\"" : "", key ? key : "");
	for (p = value; *p && n + 3 < size; p++) {
		if (*p == '"' || *p == '\\')
			line[n++] = '\\';
		line[n++] = *p;
	}
	if (*p || n + 3 >= size)
		return "the value is too long for the config file";
	if (quote)
		line[n++] = '"';
	line[n++] = '\n';
	line[n] = '\0';
	return NULL;
}

/* Does this line of the config file set the option, by its long or short name, and the key, for this
 * object (0: for none)? The result is that of param_sets() */
static int line_sets(const char *line, size_t len, int scope, const char *long_option, const char *key)
{
	const option_t *option = find_option(long_option);
	const char *end = line + len;
	size_t n;
	int line_is_for;

	if (!option)
		return 0;
	line = line_scope(line, end, &line_is_for);
	if (line_is_for != scope)
		return 0;
	for (n = 0; line + n < end && !is_white(line[n]); n++)
		;
	if (!(n == strlen(long_option) && !memcmp(line, long_option, n)) && !(n == 1 && line[0] == option->short_option))
		return 0;
	if (!key)
		return 1;
	line += n;
	while (line < end && (is_white(*line) || *line == '"' || *line == '\''))
		line++;
	return param_sets(line, end, key);
}

/* the same for any of several options, their names separated by spaces */
static int line_sets_any(const char *line, size_t len, int scope, const char *long_options)
{
	char names[256], *name, *next;

	snprintf(names, sizeof(names), "%s", long_options ? long_options : "");
	for (name = strtok_r(names, " ", &next); name; name = strtok_r(NULL, " ", &next)) {
		if (line_sets(line, len, scope, name, NULL))
			return 1;
	}
	return 0;
}

/* The text with the option's line in it: in place of the last line that sets only this, or at the
 * end if there is none or if a later line sets the value too. NULL: no memory */
static char *put_line(char *text, const option_save_t *o, const char *line)
{
	char *p, *next, *old = NULL, *old_end = NULL, *new;
	size_t len = strlen(text), before, n = strlen(line);
	int last = 1, sets;

	for (p = text; *p; p = next) {
		next = strchr(p, '\n');
		next = next ? next + 1 : p + strlen(p);
		sets = line_sets(p, next - p, o->scope, o->option, o->key);
		if (sets == 1) {
			old = p;
			old_end = next;
			last = 1;
		} else if (sets || line_sets_any(p, next - p, o->scope, o->also)) {
			last = 0;
		}
	}
	new = malloc(len + n + 2);
	if (!new)
		return NULL;
	before = old ? (size_t)(old - text) : len;
	memcpy(new, text, before);
	if (old && last) {
		strcpy(new + before, line);
		strcat(new, old_end);
	} else {
		strcpy(new + before, old ? old_end : "");
		len = strlen(new);
		if (len && new[len - 1] != '\n')
			strcat(new, "\n");
		strcat(new, line);
	}
	free(text);
	return new;
}

/* Has the text a line that sets the option, or one of the others of the same value, for its object? */
static int text_sets(const char *text, const option_save_t *o)
{
	const char *p, *next;

	for (p = text; *p; p = next) {
		next = strchr(p, '\n');
		next = next ? next + 1 : p + strlen(p);
		if (line_sets(p, next - p, o->scope, o->option, o->key) || line_sets_any(p, next - p, o->scope, o->also))
			return 1;
	}
	return 0;
}

/* The whole file as text, an empty text if there is no file; NULL with errno set */
static char *read_text(const char *path, struct stat *st, int *exists)
{
	FILE *fp = fopen(path, "r");
	char *text;
	size_t n;

	*exists = (fp != NULL);
	if (!fp)
		return (errno == ENOENT) ? calloc(1, 1) : NULL;
	if (fstat(fileno(fp), st) < 0 || !S_ISREG(st->st_mode)) {
		fclose(fp);
		errno = EINVAL;
		return NULL;
	}
	text = malloc(st->st_size + 1);
	n = text ? fread(text, 1, st->st_size, fp) : 0;
	if (text && (n != (size_t)st->st_size || memchr(text, '\0', n))) {
		free(text);
		text = NULL;
		errno = EIO;
	}
	if (text)
		text[n] = '\0';
	fclose(fp);
	return text;
}

/* The text into a new file that then takes the name, so that the old file stays whole on an error */
static int write_text(const char *path, const char *text, const struct stat *st)
{
	char temp[4096 + 8], *p;
	size_t len = strlen(text);
	FILE *fp;
	int fd, rc = 0;

	if (!st) {
		/* the directories of a new file */
		snprintf(temp, sizeof(temp), "%s", path);
		for (p = strchr(temp + 1, '/'); p; p = strchr(p + 1, '/')) {
			*p = '\0';
			if (mkdir(temp, 0755) < 0 && errno != EEXIST)
				return -errno;
			*p = '/';
		}
	}
	if (snprintf(temp, sizeof(temp), "%s.XXXXXX", path) >= (int)sizeof(temp))
		return -ENAMETOOLONG;
	fd = mkstemp(temp);
	if (fd < 0)
		return -errno;
	fp = fdopen(fd, "w");
	if (!fp) {
		rc = -errno;
		close(fd);
		unlink(temp);
		return rc;
	}
	/* the owner can be kept only by root or if it is the same */
	if (st && fchown(fd, st->st_uid, st->st_gid) < 0)
		LOGP(DOPTIONS, LOGL_NOTICE, "Config file '%s': the owner changes to the user of this program.\n", path);
	if (fchmod(fd, st ? (st->st_mode & 0777) : 0644) < 0
	 || fwrite(text, 1, len, fp) != len || fflush(fp) || fsync(fd) < 0)
		rc = -errno;
	if (fclose(fp) && rc == 0)
		rc = -errno;
	if (rc == 0 && rename(temp, path) < 0)
		rc = -errno;
	if (rc < 0)
		unlink(temp);
	return rc;
}

int options_save(option_save_t *options, int count)
{
	char line[255], *real, *text, *new;
	const char *path;
	option_save_t put;
	struct stat st;
	int i, rc = 0, exists, lines = 0;

	if (!config_path[0])
		return -ENOENT;
	/* a link stays, the file it names is written */
	real = realpath(config_path, NULL);
	path = real ? real : config_path;
	text = read_text(path, &st, &exists);
	if (!text) {
		rc = -errno;
		free(real);
		return rc;
	}
	for (i = 0; i < count; i++) {
		put = options[i];
		if (put.scope_only && !text_sets(text, &put))
			put.scope = 0;
		options[i].refused = option_line(line, sizeof(line), put.scope, put.option, put.key, put.value);
		if (options[i].refused)
			continue;
		new = put_line(text, &put, line);
		if (!new) {
			rc = -ENOMEM;
			break;
		}
		text = new;
		lines++;
	}
	if (rc == 0 && lines)
		rc = write_text(path, text, exists ? &st : NULL);
	free(text);
	free(real);
	return rc;
}

void options_free(void)
{
	while (options_strdup_list) {
		struct options_strdup_entry *o;
		o = options_strdup_list;
		options_strdup_list = o->next;
		free(o);
	}

	while (option_head) {
		option_t *o;
		o = option_head;
		option_head = o->next;
		while (o->given) {
			given_t *given = o->given;

			o->given = given->next;
			free(given);
		}
		free(o);
	}
	option_tailp = &option_head;
	scope_word = NULL;
	command_scope = 0;
}

