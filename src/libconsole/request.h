/* A request to a program in words, as it is typed for osmo-ctl */

#ifndef _LIBCONSOLE_REQUEST_H
#define _LIBCONSOLE_REQUEST_H

#include "../libcontrol/json.h"

/* Write the request of these words as one line of JSON:
 *   hello | list [<address>] | get [<address>] | history [<address>]
 *   set <component>.<setting> <value> | set <component> <setting>=<value> ...
 *   do <component>.<action> [<argument>=<value> ...]
 * The words are changed. 0, or -ENOTSUP: none of these commands, -EINVAL: words are missing or too many, then
 * no_pair is the word that is no <name>=<value>, or NULL; or -ENOMEM */
int request_words(json_out_t *out, char **words, int count, const char **no_pair);

#endif /* _LIBCONSOLE_REQUEST_H */
