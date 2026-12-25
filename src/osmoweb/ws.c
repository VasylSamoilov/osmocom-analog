/* WebSocket (RFC 6455): the key of the handshake and the frames */

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include "sha1.h"
#include "ws.h"

/* RFC 6455 1.3 */
#define WS_GUID	"258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

void ws_base64(const uint8_t *data, size_t len, char *out)
{
	static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	size_t i, o = 0;

	for (i = 0; i + 2 < len; i += 3) {
		out[o++] = digits[data[i] >> 2];
		out[o++] = digits[(data[i] & 3) << 4 | data[i + 1] >> 4];
		out[o++] = digits[(data[i + 1] & 15) << 2 | data[i + 2] >> 6];
		out[o++] = digits[data[i + 2] & 63];
	}
	if (len - i == 1) {
		out[o++] = digits[data[i] >> 2];
		out[o++] = digits[(data[i] & 3) << 4];
		out[o++] = '=';
		out[o++] = '=';
	} else if (len - i == 2) {
		out[o++] = digits[data[i] >> 2];
		out[o++] = digits[(data[i] & 3) << 4 | data[i + 1] >> 4];
		out[o++] = digits[(data[i + 1] & 15) << 2];
		out[o++] = '=';
	}
	out[o] = '\0';
}

void ws_accept_key(const char *key, char accept[WS_ACCEPT_BYTES])
{
	char text[128];
	uint8_t digest[SHA1_BYTES];
	int n;

	n = snprintf(text, sizeof(text), "%.64s%s", key, WS_GUID);
	sha1((const uint8_t *)text, (size_t)n, digest);
	ws_base64(digest, SHA1_BYTES, accept);
}

long ws_read_frame(uint8_t *data, size_t len, size_t max_payload, ws_frame_t *frame)
{
	size_t head = 2, i;
	uint64_t plen;
	uint8_t *mask;

	if (len < 2)
		return 0;
	/* reserved bits are 0 without an extension, and a client masks every frame (RFC 6455 5.1, 5.2) */
	if ((data[0] & 0x70) || !(data[1] & 0x80))
		return -EPROTO;
	frame->fin = !!(data[0] & 0x80);
	frame->opcode = data[0] & 0x0f;
	plen = data[1] & 0x7f;
	/* a control frame is at most 125 bytes and not in parts (RFC 6455 5.5) */
	if (frame->opcode >= WS_CLOSE && (plen > 125 || !frame->fin))
		return -EPROTO;
	if (plen == 126) {
		if (len < 4)
			return 0;
		plen = (uint64_t)data[2] << 8 | data[3];
		head = 4;
	} else if (plen == 127) {
		if (len < 10)
			return 0;
		for (plen = 0, i = 2; i < 10; i++)
			plen = plen << 8 | data[i];
		head = 10;
	}
	if (plen > max_payload)
		return -EMSGSIZE;
	if (len < head + 4 + plen)
		return 0;
	mask = data + head;
	frame->payload = data + head + 4;
	frame->len = (size_t)plen;
	for (i = 0; i < frame->len; i++)
		frame->payload[i] ^= mask[i & 3];
	return (long)(head + 4 + plen);
}

size_t ws_write_header(uint8_t *header, int opcode, size_t len)
{
	int i;

	header[0] = (uint8_t)(0x80 | opcode);
	if (len < 126) {
		header[1] = (uint8_t)len;
		return 2;
	}
	if (len < 65536) {
		header[1] = 126;
		header[2] = (uint8_t)(len >> 8);
		header[3] = (uint8_t)len;
		return 4;
	}
	header[1] = 127;
	for (i = 0; i < 8; i++)
		header[2 + i] = (uint8_t)((uint64_t)len >> ((7 - i) * 8));
	return 10;
}
