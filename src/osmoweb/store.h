/* The radios the user has picked, kept in a file so that they are there after a restart */

#ifndef _OSMOWEB_STORE_H
#define _OSMOWEB_STORE_H

#include "../libcontrol/json.h"

#define STORE_FILE_MAX	(256 << 10)	/* bytes of the file */

/* Read the file. 0, also when there is none yet; -errno when it cannot be read or is not the
 * store's form: then nothing is kept and a later save does not replace it. */
int web_store_load(const char *path);
/* The list as a JSON array, "[]" when none is kept */
const char *web_store_radios(void);
/* When the list was saved last: seconds since 1970, 0: never */
long long web_store_saved_at(void);
/* Counts the lists kept since the program has started; another one means another list */
long long web_store_revision(void);
/* Keep a new list (an array) and write the file with mode 0600. 0 or -errno */
int web_store_save(const json_node_t *radios);
/* The directories above a file, each made with mode 0700 if it is missing */
void web_make_directories(const char *path);

#endif /* _OSMOWEB_STORE_H */
