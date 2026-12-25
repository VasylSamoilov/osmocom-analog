/* The directory of a user's control sockets and command FIFOs */

#ifndef _CONTROL_PRIVATE_H
#define _CONTROL_PRIVATE_H

#include <stddef.h>

/* The directory as the help texts name it */
#define CONTROL_PRIVATE_DIR	"$XDG_RUNTIME_DIR/osmocom"

/* The path of <name> in the directory (NULL: of the directory itself). The directory is made with
 * mode 0700 if it is missing. 0 or -errno */
int control_private_path(char *path, size_t len, const char *name);

#endif /* _CONTROL_PRIVATE_H */
