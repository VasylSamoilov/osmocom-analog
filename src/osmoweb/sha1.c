/* SHA-1 (RFC 3174), for the WebSocket handshake */

#include <string.h>
#include "sha1.h"

#define ROL(x, n)	(((x) << (n)) | ((x) >> (32 - (n))))

/* One block of 64 bytes into the five words of the state (RFC 3174 6.1) */
static void sha1_block(uint32_t h[5], const uint8_t *block)
{
	uint32_t w[80], a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f, k, t;
	int i;

	for (i = 0; i < 16; i++)
		w[i] = (uint32_t)block[i * 4] << 24 | (uint32_t)block[i * 4 + 1] << 16
			| (uint32_t)block[i * 4 + 2] << 8 | block[i * 4 + 3];
	for (; i < 80; i++)
		w[i] = ROL(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
	for (i = 0; i < 80; i++) {
		if (i < 20) {
			f = (b & c) | (~b & d);
			k = 0x5a827999;
		} else if (i < 40) {
			f = b ^ c ^ d;
			k = 0x6ed9eba1;
		} else if (i < 60) {
			f = (b & c) | (b & d) | (c & d);
			k = 0x8f1bbcdc;
		} else {
			f = b ^ c ^ d;
			k = 0xca62c1d6;
		}
		t = ROL(a, 5) + f + e + k + w[i];
		e = d;
		d = c;
		c = ROL(b, 30);
		b = a;
		a = t;
	}
	h[0] += a;
	h[1] += b;
	h[2] += c;
	h[3] += d;
	h[4] += e;
}

void sha1(const uint8_t *data, size_t len, uint8_t digest[SHA1_BYTES])
{
	uint32_t h[5] = { 0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476, 0xc3d2e1f0 };
	uint8_t last[128];
	uint64_t bits = (uint64_t)len * 8;
	size_t rest = len % 64, pad, i;

	for (i = 0; i + 64 <= len; i += 64)
		sha1_block(h, data + i);
	/* the rest, a 1 bit, zeros, and the length in bits as the last 8 bytes of a block */
	memset(last, 0, sizeof(last));
	memcpy(last, data + i, rest);
	last[rest] = 0x80;
	pad = (rest < 56) ? 64 : 128;
	for (i = 0; i < 8; i++)
		last[pad - 1 - i] = (uint8_t)(bits >> (i * 8));
	sha1_block(h, last);
	if (pad == 128)
		sha1_block(h, last + 64);
	for (i = 0; i < 5; i++) {
		digest[i * 4] = (uint8_t)(h[i] >> 24);
		digest[i * 4 + 1] = (uint8_t)(h[i] >> 16);
		digest[i * 4 + 2] = (uint8_t)(h[i] >> 8);
		digest[i * 4 + 3] = (uint8_t)h[i];
	}
}
