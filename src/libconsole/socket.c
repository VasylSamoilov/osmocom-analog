/* The way of a client to the control sockets of the programs (socket.h) */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <dirent.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "../libcontrol/control.h"
#include "socket.h"

#define TCP_PREFIX	"tcp:"
#define SECRET_ENV	"OSMO_CONTROL_SECRET"

void socket_dir(char *dir, size_t len)
{
	const char *base = getenv("XDG_RUNTIME_DIR");

	if (base && base[0] == '/')
		snprintf(dir, len, "%s/osmocom", base);
	else if (getuid() == 0)
		snprintf(dir, len, "/run/osmocom");
	else
		snprintf(dir, len, "/run/user/%u/osmocom", (unsigned int)getuid());
}

int socket_is_tcp(const char *where)
{
	return !strncmp(where, TCP_PREFIX, strlen(TCP_PREFIX));
}

/* "<address>:<port>" as a socket address. 0 or -EINVAL */
static int read_tcp(struct sockaddr_in *a, const char *text)
{
	const char *colon = strrchr(text, ':');
	char address[INET_ADDRSTRLEN * 2];

	if (!colon || (size_t)(colon - text) >= sizeof(address))
		return -EINVAL;
	snprintf(address, sizeof(address), "%.*s", (int)(colon - text), text);
	memset(a, 0, sizeof(*a));
	a->sin_family = AF_INET;
	a->sin_port = htons((unsigned short)strtol(colon + 1, NULL, 10));
	return (inet_pton(AF_INET, address, &a->sin_addr) == 1) ? 0 : -EINVAL;
}

/* A path, or a name in the directory, as a socket address. 0 or -ENAMETOOLONG */
static int read_unix(struct sockaddr_un *a, const char *dir, const char *where)
{
	int n;

	memset(a, 0, sizeof(*a));
	a->sun_family = AF_UNIX;
	if (strchr(where, '/'))
		n = snprintf(a->sun_path, sizeof(a->sun_path), "%s", where);
	else
		n = snprintf(a->sun_path, sizeof(a->sun_path), "%s/%s" SOCKET_SUFFIX, dir, where);
	return (n < 0 || (size_t)n >= sizeof(a->sun_path)) ? -ENAMETOOLONG : 0;
}

int socket_connect(const char *dir, const char *where, int flags)
{
	union {
		struct sockaddr		any;
		struct sockaddr_in	tcp;
		struct sockaddr_un	local;
	} a;
	int rc, sock, tcp = socket_is_tcp(where);

	rc = tcp ? read_tcp(&a.tcp, where + strlen(TCP_PREFIX)) : read_unix(&a.local, dir, where);
	if (rc < 0)
		return rc;
	sock = socket(a.any.sa_family, SOCK_STREAM | SOCK_CLOEXEC | flags, 0);
	if (sock < 0)
		return -errno;
	if (connect(sock, &a.any, tcp ? sizeof(a.tcp) : sizeof(a.local)) < 0 && errno != EINPROGRESS) {
		rc = -errno;
		close(sock);
		return rc;
	}
	return sock;
}

int socket_hello(char *request, size_t len, char *file, size_t file_len)
{
	const char *named = getenv(SECRET_ENV);
	char dir[400], secret[CONTROL_SECRET_LEN + 1] = "";
	size_t n;
	FILE *fp;

	socket_dir(dir, sizeof(dir));
	if (named)
		snprintf(file, file_len, "%s", named);
	else
		snprintf(file, file_len, "%s/" CONTROL_SECRET_FILE, dir);
	fp = fopen(file, "r");
	n = fp ? fread(secret, 1, CONTROL_SECRET_LEN, fp) : 0;
	if (fp)
		fclose(fp);
	if (n != CONTROL_SECRET_LEN || strspn(secret, "0123456789abcdef") != CONTROL_SECRET_LEN)
		return -EACCES;
	return snprintf(request, len, "{\"op\":\"hello\",\"secret\":\"%s\"}\n", secret);
}

ssize_t socket_receive(int sock, void *data, size_t len, int *passed_fd)
{
	union {
		struct cmsghdr	header;
		char		space[CMSG_SPACE(sizeof(int))];
	} control;
	struct iovec part = { data, len };
	struct msghdr m = { .msg_iov = &part, .msg_iovlen = 1, .msg_control = &control, .msg_controllen = sizeof(control) };
	const struct cmsghdr *c;
	ssize_t n = recvmsg(sock, &m, MSG_CMSG_CLOEXEC);

	c = (n > 0) ? CMSG_FIRSTHDR(&m) : NULL;
	if (c && c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS)
		memcpy(passed_fd, CMSG_DATA(c), sizeof(int));
	return n;
}

int socket_send(int sock, const char *text, size_t len)
{
	ssize_t n;

	while (len) {
		n = send(sock, text, len, MSG_NOSIGNAL);
		if (n < 0)
			return -errno;
		text += n;
		len -= (size_t)n;
	}
	return 0;
}

int socket_names(const char *dir, char ***names)
{
	const size_t suffix = strlen(SOCKET_SUFFIX);
	struct dirent **files;
	int n, i, count = 0;
	size_t len;

	*names = NULL;
	n = scandir(dir, &files, NULL, alphasort);
	if (n < 0)
		return -errno;
	*names = calloc((size_t)n + 1, sizeof(**names));
	for (i = 0; i < n; i++) {
		len = strlen(files[i]->d_name);
		if (*names && len > suffix && !strcmp(files[i]->d_name + len - suffix, SOCKET_SUFFIX))
			(*names)[count] = strndup(files[i]->d_name, len - suffix);
		if (*names && (*names)[count])
			count++;
		free(files[i]);
	}
	free(files);
	return *names ? count : -ENOMEM;
}

void socket_names_free(char **names, int count)
{
	int i;

	for (i = 0; i < count; i++)
		free(names[i]);
	free(names);
}
