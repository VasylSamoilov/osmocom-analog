/* The directory of a user's control sockets and command FIFOs (private.h) */

#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include "private.h"

int control_private_path(char *path, size_t len, const char *name)
{
	const char *base = getenv("XDG_RUNTIME_DIR");
	char dir[400];
	int n;

	if (base && base[0] == '/')
		n = snprintf(dir, sizeof(dir), "%s/osmocom", base);
	else if (getuid() == 0)
		n = snprintf(dir, sizeof(dir), "/run/osmocom");
	else
		n = snprintf(dir, sizeof(dir), "/run/user/%u/osmocom", (unsigned int)getuid());
	if (n < 0 || (size_t)n >= sizeof(dir))
		return -ENAMETOOLONG;
	if (mkdir(dir, 0700) < 0 && errno != EEXIST)
		return -errno;
	n = snprintf(path, len, "%s%s%s", dir, name ? "/" : "", name ? name : "");
	if (n < 0 || (size_t)n >= len)
		return -ENAMETOOLONG;
	return 0;
}
