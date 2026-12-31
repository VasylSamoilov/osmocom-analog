/* A request to a program in words, as it is typed for osmo-ctl (request.h) */

#include <string.h>
#include <errno.h>
#include "request.h"

/* The words behind the command and the address */
#define FIRST_PAIR	2

/* "<name>=<value>" words as the members of an object */
static int add_pairs(json_out_t *out, const char *key, char **words, int count, const char **no_pair)
{
	char *eq;
	int i;

	json_open(out, key, '{');
	for (i = 0; i < count; i++) {
		eq = strchr(words[i], '=');
		if (!eq || eq == words[i]) {
			*no_pair = words[i];
			return -EINVAL;
		}
		*eq = '\0';
		json_string(out, words[i], eq + 1);
	}
	json_close(out, '}');
	return 0;
}

/* set: one value, or several of a component */
static int add_values(json_out_t *out, char **words, int count, const char **no_pair)
{
	if (count <= FIRST_PAIR)
		return -EINVAL;
	if (!strchr(words[1], '.'))
		return add_pairs(out, "values", words + FIRST_PAIR, count - FIRST_PAIR, no_pair);
	if (count > FIRST_PAIR + 1)
		return -EINVAL;
	json_string(out, "value", words[FIRST_PAIR]);
	return 0;
}

int request_words(json_out_t *out, char **words, int count, const char **no_pair)
{
	const char *command = count ? words[0] : "";
	int rc = 0;

	*no_pair = NULL;
	json_open(out, NULL, '{');
	json_string(out, "op", command);
	if (count > 1)
		json_string(out, "addr", words[1]);
	if (!strcmp(command, "hello"))
		rc = (count > 1) ? -EINVAL : 0;
	else if (!strcmp(command, "list") || !strcmp(command, "get") || !strcmp(command, "history"))
		rc = (count > FIRST_PAIR) ? -EINVAL : 0;
	else if (!strcmp(command, "set"))
		rc = add_values(out, words, count, no_pair);
	else if (!strcmp(command, "do"))
		rc = (count > 1) ? add_pairs(out, "args", words + FIRST_PAIR, count - FIRST_PAIR, no_pair) : -EINVAL;
	else
		rc = -ENOTSUP;
	json_close(out, '}');
	json_newline(out);
	return (rc == 0 && out->nomem) ? -ENOMEM : rc;
}
