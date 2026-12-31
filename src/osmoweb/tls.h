/* HTTPS for the browsers: the certificate and its key, the encrypted connections */

#ifndef _OSMOWEB_TLS_H
#define _OSMOWEB_TLS_H

#include <stddef.h>
#include <time.h>
#include <sys/types.h>
#include <sys/socket.h>

#define TLS_FINGERPRINT_MAX	96	/* characters of a SHA-256 fingerprint in pairs with ':', and the end */

typedef struct tls_session tls_session_t;

/* 1 if the program is built with the TLS library. Without it all other functions fail. */
int tls_built_in(void);

/* The self-signed certificate of osmo-web and its key, each made if it is missing. A certificate that is over at
 * the time now, or that does not name the address, is replaced by one for the same key; an address that stands for
 * all of the computer needs no name. 0, or -1 with a message */
int tls_own_files(const char *cert_file, const char *key_file, const struct sockaddr *address, time_t now);

/* Use this certificate, with its chain if there is one, and this key (PEM) for all sessions. The fingerprint is that
 * of the first certificate. 0, or -1 with a message */
int tls_load(const char *cert_file, const char *key_file, char fingerprint[TLS_FINGERPRINT_MAX]);
void tls_unload(void);

/* A session on a socket that does not block, NULL without memory. The handshake is made by tls_read() and tls_write(). */
tls_session_t *tls_open(int fd);
/* With last also tells the client that no more data comes */
void tls_close(tls_session_t *session, int last);

/* What the handshake waits for, POLLIN or POLLOUT; 0: it is done */
short tls_handshake_events(const tls_session_t *session);

/* Bytes read, 0: the client has ended the session, -EAGAIN: nothing there yet, -EPROTONOSUPPORT: the client speaks
 * HTTP without encryption and nothing of it was read yet, or another negative value: the connection has failed */
ssize_t tls_read(tls_session_t *session, void *data, size_t len);
/* 1 if tls_read() has data that is no longer in the socket, so that poll() does not tell it */
int tls_pending(const tls_session_t *session);

/* Bytes that were sent, which may be 0, or a negative value: the connection has failed. The next call must begin with
 * the first byte that was not sent, and may have more behind it. */
ssize_t tls_write(tls_session_t *session, const void *data, size_t len);

#endif /* _OSMOWEB_TLS_H */
