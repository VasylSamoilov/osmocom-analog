/* The way of a client to the control sockets of the programs (docs/CONTROL.md) */

#ifndef _LIBCONSOLE_SOCKET_H
#define _LIBCONSOLE_SOCKET_H

#include <sys/types.h>

#define SOCKET_SUFFIX	".sock"		/* of the files in the directory */
#define SOCKET_HELLO_MAX 128		/* bytes of the first request over TCP */

/* The directory of the control sockets of this user. It is not made. */
void socket_dir(char *dir, size_t len);

/* 1 if this is the address of a program on TCP, "tcp:<address>:<port>" */
int socket_is_tcp(const char *where);

/* Connect to a program: tcp:<address>:<port>, the path of a socket, or the name of one in dir without its suffix.
 * flags: 0 or SOCK_NONBLOCK; then a TCP connection may still be under way when this returns.
 * The descriptor, or -errno; -EINVAL: no address */
int socket_connect(const char *dir, const char *where, int flags);

/* Make the first request over TCP, with the secret of the program. It is read from the file that the environment
 * variable OSMO_CONTROL_SECRET names, else from the one in the directory of the sockets; its path is written to file.
 * The length of the request, or -EACCES: there is no secret in this file */
int socket_hello(char *request, size_t len, char *file, size_t file_len);

/* recv(), and the descriptor that has come with the bytes: it is written to passed_fd, which stays as it is when
 * there is none */
ssize_t socket_receive(int sock, void *data, size_t len, int *passed_fd);

/* Send all of it, waiting where needed. 0 or -errno */
int socket_send(int sock, const char *text, size_t len);

/* The files of the directory that end like a socket, without the suffix, sorted by the name of the file. Whether a
 * program listens there is not looked at. Their number, or -errno; the list and each name are freed by the caller,
 * see socket_names_free() */
int socket_names(const char *dir, char ***names);
void socket_names_free(char **names, int count);

#endif /* _LIBCONSOLE_SOCKET_H */
