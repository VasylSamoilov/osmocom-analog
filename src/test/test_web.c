/* The bridge for web browsers: the WebSocket handshake and frames, the request head, the token */

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include "../osmoweb/sha1.h"
#include "../osmoweb/ws.h"
#include "../osmoweb/http.h"

static int fails;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static void hex(const uint8_t *data, size_t len, char *out)
{
	size_t i;

	for (i = 0; i < len; i++)
		sprintf(out + i * 2, "%02x", data[i]);
}

/* FIPS 180-1 appendix A and B, and lengths around the block of 64 bytes */
static void test_sha1(void)
{
	uint8_t digest[SHA1_BYTES], text[200];
	char out[41];

	sha1((const uint8_t *)"abc", 3, digest);
	hex(digest, SHA1_BYTES, out);
	check(!strcmp(out, "a9993e364706816aba3e25717850c26c9cd0d89d"), "SHA-1 of \"abc\"");
	sha1((const uint8_t *)"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq", 56, digest);
	hex(digest, SHA1_BYTES, out);
	check(!strcmp(out, "84983e441c3bd26ebaae4aa1f95129e5e54670f1"), "SHA-1 of 56 bytes, the length in a second block");
	sha1((const uint8_t *)"", 0, digest);
	hex(digest, SHA1_BYTES, out);
	check(!strcmp(out, "da39a3ee5e6b4b0d3255bfef95601890afd80709"), "SHA-1 of nothing");
	memset(text, 'a', sizeof(text));
	sha1(text, 64, digest);
	hex(digest, SHA1_BYTES, out);
	check(!strcmp(out, "0098ba824b5c16427bd7a1122a5a442a25ec644d"), "SHA-1 of 64 bytes");
	sha1(text, 55, digest);
	hex(digest, SHA1_BYTES, out);
	check(!strcmp(out, "c1c8bbdc22796e28c0e15163d20899b65621d65a"), "SHA-1 of 55 bytes, the last that fits one block");
}

/* RFC 6455 1.3 and RFC 4648 10 */
static void test_handshake(void)
{
	char accept[WS_ACCEPT_BYTES], out[16];

	ws_accept_key("dGhlIHNhbXBsZSBub25jZQ==", accept);
	check(!strcmp(accept, "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="), "accept key of the example in RFC 6455");
	ws_base64((const uint8_t *)"f", 1, out);
	check(!strcmp(out, "Zg=="), "base64 of one byte");
	ws_base64((const uint8_t *)"fo", 2, out);
	check(!strcmp(out, "Zm8="), "base64 of two bytes");
	ws_base64((const uint8_t *)"foobar", 6, out);
	check(!strcmp(out, "Zm9vYmFy"), "base64 of six bytes");
}

/* RFC 6455 5.7: a masked "Hello", and what a client may not send */
static void test_frames(void)
{
	uint8_t hello[] = { 0x81, 0x85, 0x37, 0xfa, 0x21, 0x3d, 0x7f, 0x9f, 0x4d, 0x51, 0x58 };
	uint8_t unmasked[] = { 0x81, 0x05, 'H', 'e', 'l', 'l', 'o' };
	uint8_t reserved[] = { 0xc1, 0x80, 1, 2, 3, 4 };
	uint8_t long_ping[] = { 0x89, 0xfe, 0, 126, 1, 2, 3, 4 };
	uint8_t part_ping[] = { 0x09, 0x80, 1, 2, 3, 4 };
	uint8_t big[] = { 0x82, 0xff, 0, 0, 0, 1, 0, 0, 0, 0, 1, 2, 3, 4 };
	uint8_t mid[140] = { 0x82, 0xfe, 0, 126, 9, 9, 9, 9 };
	uint8_t header[WS_HEADER_MAX];
	ws_frame_t frame;
	long used;

	used = ws_read_frame(hello, sizeof(hello), 100, &frame);
	check(used == 11 && frame.fin && frame.opcode == WS_TEXT && frame.len == 5 && !memcmp(frame.payload, "Hello", 5),
		"a masked text frame is read and unmasked");
	check(ws_read_frame(hello, 10, 100, &frame) == 0 && ws_read_frame(hello, 1, 100, &frame) == 0,
		"a frame that is not complete is waited for");
	check(ws_read_frame(unmasked, sizeof(unmasked), 100, &frame) == -EPROTO, "a frame without a mask is refused");
	check(ws_read_frame(reserved, sizeof(reserved), 100, &frame) == -EPROTO, "a frame with a reserved bit is refused");
	check(ws_read_frame(long_ping, sizeof(long_ping), 1000, &frame) == -EPROTO, "a control frame above 125 bytes is refused");
	check(ws_read_frame(part_ping, sizeof(part_ping), 1000, &frame) == -EPROTO, "a control frame in parts is refused");
	check(ws_read_frame(big, sizeof(big), 65536, &frame) == -EMSGSIZE, "a frame above the limit is refused before it is there");
	used = ws_read_frame(mid, sizeof(mid), 126, &frame);
	check(used == 134 && frame.len == 126 && frame.payload == mid + 8, "a frame with a length of 16 bits");
	check(ws_read_frame(mid, sizeof(mid), 125, &frame) == -EMSGSIZE, "the limit counts the payload");
	check(ws_write_header(header, WS_TEXT, 5) == 2 && header[0] == 0x81 && header[1] == 5, "header of a short frame");
	check(ws_write_header(header, WS_BINARY, 300) == 4 && header[0] == 0x82 && header[1] == 126 && header[2] == 1 && header[3] == 44,
		"header of a frame of 300 bytes");
	check(ws_write_header(header, WS_BINARY, 70000) == 10 && header[1] == 127 && header[7] == 1 && header[8] == 0x11 && header[9] == 0x70,
		"header of a frame of 70000 bytes");
}

static long parse(const char *text, http_request_t *req)
{
	char copy[HTTP_HEAD_MAX + 64];

	strcpy(copy, text);
	return http_parse(copy, strlen(copy), req);
}

static void test_request(void)
{
	static char long_head[HTTP_HEAD_MAX + 32];
	const char *upgrade = "GET /ws?token=abc HTTP/1.1\r\nHost: 127.0.0.1:8074\r\nUpgrade: WebSocket\r\n"
		"Connection: keep-alive, Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
		"Sec-WebSocket-Version: 13\r\nOrigin: http://127.0.0.1:8074\r\n"
		"Cookie: other=1; osmo_web_token=secret-token-0123; last=2\r\n\r\nrest";
	http_request_t req;
	long used;

	used = parse(upgrade, &req);
	check(used == (long)strlen(upgrade) - 4, "the head ends at the empty line");
	check(!strcmp(req.method, "GET") && !strcmp(req.path, "/ws") && !strcmp(req.query_token, "abc"), "method, path and token of the query");
	check(req.upgrade && req.ws_version == 13 && !strcmp(req.ws_key, "dGhlIHNhbXBsZSBub25jZQ=="), "the WebSocket headers");
	check(!strcmp(req.cookie_token, "secret-token-0123"), "the token among other cookies");
	check(http_origin_ok(&req), "an Origin that is the Host is taken");
	check(http_token_place(&req, "secret-token-0123") == HTTP_TOKEN_HEADER, "the token of the cookie");
	check(http_token_place(&req, "abc") == HTTP_TOKEN_QUERY, "the token of the query");
	check(http_token_place(&req, "secret-token-012") == HTTP_TOKEN_NONE && http_token_place(&req, "secret-token-01234") == HTTP_TOKEN_NONE,
		"a token that is shorter or longer is wrong");
	parse("GET / HTTP/1.1\r\nHost: 127.0.0.1:8074\r\nOrigin: http://evil.example\r\n\r\n", &req);
	check(!http_origin_ok(&req), "an Origin of another host is refused");
	check(http_token_place(&req, "secret-token-0123") == HTTP_TOKEN_NONE, "no token");
	check(!req.upgrade, "no upgrade without its headers");
	parse("GET / HTTP/1.1\r\nHost: h\r\nUpgrade: websocket\r\n\r\n", &req);
	check(!req.upgrade, "no upgrade without Connection: Upgrade");
	parse("GET /app.js HTTP/1.1\r\nAuthorization: Bearer secret-token-0123\r\n\r\n", &req);
	check(http_token_place(&req, "secret-token-0123") == HTTP_TOKEN_HEADER && http_origin_ok(&req), "the token of Authorization, no Origin");
	check(parse("GET / HTTP/1.1\r\nHost: h\r\n", &req) == 0, "a head without its end is waited for");
	check(parse("hello\r\n\r\n", &req) == -EPROTO && parse("GET /\r\n\r\n", &req) == -EPROTO, "a first line that is no request is refused");
	check(parse("GET / HTTP/1.1\r\nno colon\r\n\r\n", &req) == -EPROTO, "a header line without a colon is refused");
	memset(long_head, 'a', sizeof(long_head) - 1);
	memcpy(long_head, "GET / HTTP/1.1\r\nX: ", 19);
	check(http_parse(long_head, sizeof(long_head) - 1, &req) == -E2BIG, "a head above the limit is refused");
	check(!http_same_text("abc", "") && !http_same_text("abc", "ab") && !http_same_text("abc", "abcabc") && http_same_text("abc", "abc"),
		"texts are equal only as a whole");
}

static void test_files(void)
{
	check(!strcmp(http_file_name("/"), "index.html"), "the root is index.html");
	check(!strcmp(http_file_name("/app.js"), "app.js"), "a file name");
	check(!http_file_name("/../etc/passwd") && !http_file_name("/a/b") && !http_file_name("/.hidden") && !http_file_name("/a%2fb")
		&& !http_file_name("app.js") && !http_file_name("//"), "a path with a directory, a leading dot or an escape is refused");
	check(!strcmp(http_content_type("index.html"), "text/html; charset=utf-8") && !strcmp(http_content_type("app.js"), "text/javascript; charset=utf-8")
		&& !strcmp(http_content_type("x"), "application/octet-stream"), "content types");
}

int main(void)
{
	test_sha1();
	test_handshake();
	test_frames();
	test_request();
	test_files();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails ? 1 : 0;
}
