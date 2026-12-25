/* WebSocket (RFC 6455): the key of the handshake and the frames */

#ifndef _OSMOWEB_WS_H
#define _OSMOWEB_WS_H

#include <stddef.h>
#include <stdint.h>

#define WS_ACCEPT_BYTES	29	/* 28 characters and the end */

enum ws_opcode {
	WS_CONTINUATION = 0,
	WS_TEXT = 1,
	WS_BINARY = 2,
	WS_CLOSE = 8,
	WS_PING = 9,
	WS_PONG = 10,
};

/* The status codes of a close frame that are used here (RFC 6455 7.4.1) */
#define WS_STATUS_NORMAL	1000
#define WS_STATUS_PROTOCOL	1002
#define WS_STATUS_POLICY	1008
#define WS_STATUS_TOO_BIG	1009

typedef struct ws_frame {
	int		fin;
	int		opcode;
	uint8_t		*payload;	/* in the buffer that was given, unmasked there */
	size_t		len;
} ws_frame_t;

/* The value of Sec-WebSocket-Accept for the key a client has sent */
void ws_accept_key(const char *key, char accept[WS_ACCEPT_BYTES]);

/* One frame of a client at the start of the buffer. Returns the bytes it takes, 0: not all of it
 * is there yet, -EPROTO: not a frame a client may send (no mask, reserved bits, a control frame
 * that is long or in parts), -EMSGSIZE: payload above max_payload */
long ws_read_frame(uint8_t *data, size_t len, size_t max_payload, ws_frame_t *frame);

/* The header of an unmasked final frame for a payload of len bytes. Returns its bytes, at most
 * WS_HEADER_MAX */
#define WS_HEADER_MAX	10
size_t ws_write_header(uint8_t *header, int opcode, size_t len);

/* Text as base64 with padding; out has room for 4 * ((len + 2) / 3) + 1 bytes */
void ws_base64(const uint8_t *data, size_t len, char *out);

#endif /* _OSMOWEB_WS_H */
