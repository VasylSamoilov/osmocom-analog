/* The bridge for web browsers: the WebSocket handshake and frames, the request head, the token */

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include "../osmoweb/sha1.h"
#include "../osmoweb/ws.h"
#include "../osmoweb/http.h"
#include "../osmoweb/sdr_form.h"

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
	check(http_origin_ok(&req, 0), "an Origin that is the Host is taken");
	check(http_token_place(&req, "secret-token-0123") == HTTP_TOKEN_HEADER, "the token of the cookie");
	check(http_token_place(&req, "abc") == HTTP_TOKEN_QUERY, "the token of the query");
	check(http_token_place(&req, "secret-token-012") == HTTP_TOKEN_NONE && http_token_place(&req, "secret-token-01234") == HTTP_TOKEN_NONE,
		"a token that is shorter or longer is wrong");
	parse("GET / HTTP/1.1\r\nHost: 127.0.0.1:8074\r\nOrigin: http://evil.example\r\n\r\n", &req);
	check(!http_origin_ok(&req, 0), "an Origin of another host is refused");
	check(http_token_place(&req, "secret-token-0123") == HTTP_TOKEN_NONE, "no token");
	check(!req.upgrade, "no upgrade without its headers");
	parse("GET / HTTP/1.1\r\nHost: h\r\nUpgrade: websocket\r\n\r\n", &req);
	check(!req.upgrade, "no upgrade without Connection: Upgrade");
	parse("GET /app.js HTTP/1.1\r\nAuthorization: Bearer secret-token-0123\r\n\r\n", &req);
	check(http_token_place(&req, "secret-token-0123") == HTTP_TOKEN_HEADER && http_origin_ok(&req, 0), "the token of Authorization, no Origin");
	check(http_origin_ok(&req, 1), "no Origin with TLS");
	parse("GET / HTTP/1.1\r\nHost: h:1\r\nOrigin: http://h:1\r\nCookie: osmo_web_token=old; osmo_web_token_tls=new\r\n\r\n", &req);
	check(http_origin_ok(&req, 0) && !http_origin_ok(&req, 1), "an Origin without encryption is refused with TLS");
	check(!strcmp(req.cookie_token, "new"), "the cookie of HTTPS goes first");
	parse("GET / HTTP/1.1\r\nHost: h:1\r\nOrigin: https://h:1\r\nCookie: osmo_web_token_tls=new; osmo_web_token=old\r\n\r\n", &req);
	check(http_origin_ok(&req, 0) && http_origin_ok(&req, 1), "an https Origin is taken with and without TLS");
	check(!strcmp(req.cookie_token, "new"), "in any order");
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

/* How a device is reached, from the pairs that a driver would name */
static void test_connection(void)
{
	static const struct { const char *driver, *pairs, *connection; } devices[] = {
		{ "soapy", "driver=plutosdr,device=PlutoSDR,uri=usb:1.7.5", "usb" },
		{ "soapy", "driver=plutosdr,device=PlutoSDR,uri=ip:192.0.2.1", "network" },
		{ "soapy", "driver=plutosdr,device=PlutoSDR,hostname=radio.example", "network" },
		{ "soapy", "driver=plutosdr,device=PlutoSDR,uri=local:", "local" },
		{ "soapy", "driver=plutosdr", "" },
		{ "soapy", "driver=remote,remote=tcp://192.0.2.3:55132,remote:driver=rtlsdr", "network" },
		{ "soapy", "driver=lime,media=USB 3.0,addr=1d50:6108,serial=TEST123", "usb" },
		{ "soapy", "driver=lime,media=PCIe,addr=xillybus,serial=TEST123", "" },
		{ "soapy", "driver=hackrf,serial=TEST123", "usb" },
		{ "soapy", "driver=rtlsdr,serial=00000001", "usb" },
		{ "soapy", "driver=uhd,type=b200,serial=TEST123", "usb" },
		{ "soapy", "driver=unknown,serial=TEST123", "" },
		{ "uhd", "type=b200,name=,serial=TEST123,product=B210", "usb" },
		{ "uhd", "type=x300,addr=192.0.2.4,serial=TEST123", "network" },
		{ "uhd", "type=x300,resource=RIO0,serial=TEST123", "" },
		{ "rtl", "index=0", "usb" },
	};
	const char *keys[SDR_FORM_PAIRS], *vals[SDR_FORM_PAIRS];
	char text[160], what[240];
	size_t i;
	int count;

	for (i = 0; i < sizeof(devices) / sizeof(devices[0]); i++) {
		snprintf(text, sizeof(text), "%s", devices[i].pairs);
		count = sdr_form_split(text, keys, vals, SDR_FORM_PAIRS);
		snprintf(what, sizeof(what), "connection \"%s\": %s %s", devices[i].connection, devices[i].driver, devices[i].pairs);
		check(!strcmp(sdr_form_connection(devices[i].driver, keys, vals, count), devices[i].connection), what);
	}
}

/* What osmo-sdr-list writes for devices and parameters that a driver would name */
static void test_sdr_form(void)
{
	static sdr_probe_t probe;
	const char *keys[SDR_FORM_PAIRS], *vals[SDR_FORM_PAIRS];
	char text[160];
	json_out_t out = { 0 };
	int count, i;

	strcpy(text, "type=usb, name=Bench,serial=TEST123,product=Model,=x,novalue");
	count = sdr_form_split(text, keys, vals, SDR_FORM_PAIRS);
	check(count == 4 && !strcmp(keys[1], "name") && !strcmp(vals[1], "Bench") && !strcmp(sdr_form_value(keys, vals, count, "product"), "Model")
		&& !sdr_form_value(keys, vals, count, "addr"), "key=value pairs are split, a pair without key or value is left out");

	strcpy(text, "type=usb,name=Bench,serial=TEST123,product=Model");
	sdr_form_uhd(&out, text);
	check(!out.nomem && !strcmp(out.text, "{\"driver\":\"uhd\",\"args\":\"serial=TEST123\",\"values\":{\"type\":\"usb\",\"name\":\"Bench\","
		"\"serial\":\"TEST123\",\"product\":\"Model\"},\"label\":\"Model Bench TEST123\",\"serial\":\"TEST123\",\"connection\":\"\"}"), "a UHD device is selected by its serial");
	printf("%s\n", out.text);
	json_reset(&out);
	strcpy(text, "type=usrp2,addr=192.0.2.2");
	sdr_form_uhd(&out, text);
	check(strstr(out.text, "\"args\":\"type=usrp2,addr=192.0.2.2\"") && strstr(out.text, "\"label\":\"usrp2\"") && strstr(out.text, "\"serial\":\"\",\"connection\":\"network\""),
		"a UHD device without a serial is selected by all it is named with");
	json_reset(&out);
	sdr_form_rtl(&out, 1, "Generic stick", "Maker", "Product", "00000001", 1);
	check(!strcmp(out.text, "{\"driver\":\"rtl\",\"args\":\"serial=00000001\",\"values\":{\"index\":\"1\",\"name\":\"Generic stick\","
		"\"manufacturer\":\"Maker\",\"product\":\"Product\"},\"label\":\"Generic stick 00000001\",\"serial\":\"00000001\",\"connection\":\"usb\"}"), "an RTL-SDR stick is selected by its serial");
	printf("%s\n", out.text);
	json_reset(&out);
	sdr_form_rtl(&out, 1, "Generic stick", "Maker", "Product", "00000001", 0);
	check(strstr(out.text, "\"args\":\"index=1\"") != NULL, "a stick whose serial another one has is selected by its index");
	json_reset(&out);
	sdr_form_rtl(&out, 0, NULL, NULL, NULL, "", 1);
	check(strstr(out.text, "\"args\":\"index=0\"") && strstr(out.text, "\"label\":\"RTL-SDR\""), "a stick without a serial is selected by its index");
	json_reset(&out);

	probe.duplex = SDR_DUPLEX_RX;
	snprintf(probe.clock, sizeof(probe.clock), "external");
	probe.ref_locked = 0;
	probe.gps_locked = -1;
	probe.temperature = 38.5;
	probe.time_stamps = 1;
	probe.rx.present = 1;
	probe.rx.gain_known = 1;
	probe.rx.gain_min = 0.0;
	probe.rx.gain_max = 76.0;
	probe.rx.gain_step = 1.0;
	sdr_form_add_name(probe.rx.antennas, &probe.rx.antenna_count, "TX/RX");
	sdr_form_add_name(probe.rx.antennas, &probe.rx.antenna_count, "");
	sdr_form_add_name(probe.rx.antennas, &probe.rx.antenna_count, "RX2");
	sdr_form_add_rate(&probe.rx, 200000.0, 56000000.0);
	sdr_form_add_name(probe.clocks, &probe.clock_count, "internal");
	sdr_form_add_name(probe.clocks, &probe.clock_count, "external");
	sdr_form_probe(&out, "uhd", "serial=TEST123", &probe);
	check(!strcmp(out.text, "{\"probe\":{\"driver\":\"uhd\",\"args\":\"serial=TEST123\",\"duplex\":\"rx\",\"time_stamps\":true,\"rx\":{\"gain_min\":0,\"gain_max\":76,\"gain_step\":1,"
		"\"antennas\":[\"TX/RX\",\"RX2\"],\"rates\":[[200000,56000000]]},\"tx\":null,\"clock_sources\":[\"internal\",\"external\"],"
		"\"clock\":{\"source\":\"external\",\"reference\":\"unlocked\",\"gps\":null,\"temperature\":38.5}}}"),
		"the parameters of a device: gain range, antennas, rates, the clock and its lock; a direction it has not is null");
	printf("%s\n", out.text);
	json_reset(&out);
	probe.duplex = SDR_DUPLEX_HALF;
	probe.time_stamps = -1;
	probe.tx.present = 1;
	for (i = 0; i < SDR_FORM_NAMES + 4; i++)
		sdr_form_add_name(probe.tx.antennas, &probe.tx.antenna_count, "A");
	for (i = 0; i < SDR_FORM_RANGES + 4; i++)
		sdr_form_add_rate(&probe.tx, 1000.0 * i, 1000.0 * i);
	sdr_form_probe(&out, "soapy", "driver=null", &probe);
	check(probe.tx.antenna_count == SDR_FORM_NAMES && strstr(out.text, "\"tx\":{\"antennas\":[\"A\",") && strstr(out.text, "\"rates\":[[0,19000]]"),
		"names beyond the room are left out, rates become one range; an unknown gain range is not written");
	check(strstr(out.text, "\"duplex\":\"half\",\"time_stamps\":null,") != NULL, "one direction at a time; time stamps not known");
	json_reset(&out);
	probe.duplex = SDR_DUPLEX_FULL;
	probe.time_stamps = 0;
	sdr_form_probe(&out, "soapy", "driver=null", &probe);
	check(strstr(out.text, "\"duplex\":\"full\",\"time_stamps\":false,") != NULL, "both directions, no time stamps");
	json_free(&out);
}

int main(void)
{
	test_sha1();
	test_handshake();
	test_frames();
	test_request();
	test_files();
	test_sdr_form();
	test_connection();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails ? 1 : 0;
}
