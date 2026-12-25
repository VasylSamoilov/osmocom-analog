/* SHA-1 (RFC 3174), for the WebSocket handshake */

#ifndef _OSMOWEB_SHA1_H
#define _OSMOWEB_SHA1_H

#include <stddef.h>
#include <stdint.h>

#define SHA1_BYTES	20

/* The digest of len bytes of data */
void sha1(const uint8_t *data, size_t len, uint8_t digest[SHA1_BYTES]);

#endif /* _OSMOWEB_SHA1_H */
