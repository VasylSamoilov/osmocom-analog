extern const char *selected_config_file;
char *options_strdup(const char *s);
void option_add(int short_option, const char *long_option, int parameter_count);
int options_config_file(int argc, char *argv[], const char *config_file, int (*handle_options)(int short_option, int argi, char *argv[]));
int options_command_line(int argc, char *argv[], int (*handle_options)(int short_option, int argi, char *argv[]));
int option_is_first(void);
void options_free(void);

/* The path of the config file, also if it does not exist yet; NULL with --no-config */
const char *options_file(void);
/* key: NULL, or how the parameter has to begin ("olc=") */
int option_on_command_line(const char *long_option, const char *key);

/* An option with one value for the config file */
typedef struct option_save {
	const char	*option;	/* its long name */
	const char	*also;		/* NULL or another option that sets the same value; the line is put after it */
	const char	*key;		/* NULL or what is written before the value ("olc="), for an option that is given once per key */
	const char	*value;
	const char	*refused;	/* result: NULL or why it is not in the file */
} option_save_t;

/* Write the options into the config file; its other lines stay as they are.
 * 0 or -errno: the file is as it was */
int options_save(option_save_t *options, int count);

