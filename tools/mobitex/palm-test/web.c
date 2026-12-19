/* MbxTest: Web, INetLib (CTP through the proxy) in raw-data mode, optionally LZ77-compressed.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

#define WEB_MAX		4096		/* inetSettingMaxRspSize: the largest response taken */
#define CONV_NONE_LZ77	2		/* ctpConvNoneLZ77 (Palm OS 4.0 SDK CTP.h) */
#define CONV_NONE	3		/* ctpConvNone */
#define WI_X		146		/* where the signal-strength indicator sits in the title bar */
#define WI_Y		1
#define LZ_RING_BYTES	2048
#define LZ_POSITION_BITS 11
#define LZ_LENGTH_BITS	4
#define LZ_LENGTH_MIN	2
#define LZ_EXPANSION	8		/* the Palm's output buffer: this many bytes per compressed byte */
#define HTTP_STATUS	"HTTP/1.0 200 OK"
#define HTTP_STATUS_LEN	15
#define SIZE_PAGE_MIN	500
#define SIZE_PAGE_SPREAD 15000
#define MANUAL_LINES	5		/* lines of a page the Web button shows */

UInt16 inetRef;
MemHandle inetH;
Boolean inetOpen;

Boolean InetUp(void)
{
	INetConfigNameType cfg = { inetCfgNameCTPDefault };	/* as Clipper */
	UInt16 idx = 0;
	Err err;

	if (inetOpen)
		return true;
	err = SysLibFind(inetLibName, &inetRef);
	if (err) {
		SayErr("INet.lib", err);
		return false;
	}
	INetLibConfigIndexFromName(inetRef, &cfg, &idx);
	err = INetLibOpen(inetRef, idx, 0, NULL, 0, &inetH);
	if (err) {
		SayErr("INetLibOpen", err);
		return false;
	}
	inetOpen = true;
	/* the signal-strength indicator in the title bar */
	INetLibWiCmd(inetRef, wiCmdInit, 0, 0);
	INetLibWiCmd(inetRef, wiCmdSetLocation, WI_X, WI_Y);
	INetLibWiCmd(inetRef, wiCmdSetEnabled, 1, 0);
	return true;
}

/* Palm's LZ77 format (as tools/mobitex/elaine/lz77.py writes it): MSB-first bits; 1 + 8 bits a literal;
 * 0 + 11-bit ring position + 4-bit length - 2 a match; 0 + position 0 the end. A 2048-byte ring, all 0,
 * written from position 1. Returns the expanded size or -1. */
static UInt8 ring[LZ_RING_BYTES];

typedef struct {
	const UInt8 *src;
	UInt32 bit, nbits;
} LzInput;

/* n bits, or -1 when the input ends first */
static Int32 LzBits(LzInput *in, Int16 n)
{
	UInt32 v = 0;

	if (in->bit + n > in->nbits)
		return -1;
	while (n--) {
		v = (v << 1) | ((in->src[in->bit >> 3] >> (7 - (in->bit & 7))) & 1);
		in->bit++;
	}
	return v;
}

static Int32 Lz77Expand(const UInt8 *src, UInt32 n, UInt8 *dst, UInt32 max)
{
	LzInput in = { src, 0, n * 8 };
	UInt32 out = 0;
	UInt16 w = 1, i;
	Int32 flag, pos, len;

	MemSet(ring, sizeof(ring), 0);
	for (;;) {
		flag = LzBits(&in, 1);
		if (flag < 0)
			return -1;
		if (flag) {
			if (in.bit + 8 > in.nbits || out >= max)
				return -1;
			ring[w] = dst[out++] = LzBits(&in, 8);
			w = (w + 1) & (LZ_RING_BYTES - 1);
			continue;
		}
		pos = LzBits(&in, LZ_POSITION_BITS);
		if (pos < 0)
			return -1;
		if (!pos)
			break;			/* end marker */
		len = LzBits(&in, LZ_LENGTH_BITS);
		if (len < 0)
			return -1;
		for (i = 0; i < len + LZ_LENGTH_MIN; i++) {
			UInt8 c = ring[pos];

			pos = (pos + 1) & (LZ_RING_BYTES - 1);
			ring[w] = c;
			w = (w + 1) & (LZ_RING_BYTES - 1);
			if (out >= max)
				return -1;
			dst[out++] = c;
		}
	}
	return out;
}

static Boolean Contains(const UInt8 *p, UInt32 n, const Char *s)
{
	UInt16 m = StrLen(s);
	UInt32 i;

	for (i = 0; i + m <= n; i++)
		if (!MemCmp(p + i, s, m))
			return true;
	return false;
}

/* What test.mobitex/size/N holds in raw form: the line "0123456789abc...xyz\n" over and over. */
static Boolean SizePage(const UInt8 *p, UInt32 n, UInt32 want)
{
	static const Char line[] = "0123456789abcdefghijklmnopqrstuvwxyz\n";
	UInt32 i;

	if (n != want)
		return false;
	for (i = 0; i < n; i++)
		if (p[i] != (UInt8)line[i % (sizeof(line) - 1)])
			return false;
	return true;
}

/* The request on a new socket (*sock); 0 or the error */
static Err WebRequest(const Char *url, Boolean hdr, const Char *post, MemHandle *sock)
{
	UInt32 one = 1;
	Err err;

	err = INetLibSockOpen(inetRef, inetH, StrNCompare(url, "https:", 6) ? inetSchemeHTTP : inetSchemeHTTPS, sock);
	if (!err)
		err = INetLibSockHTTPReqCreate(inetRef, *sock, (UInt8 *)(post ? "POST" : "GET"), (UInt8 *)url, NULL);
	if (!err && hdr)
		err = INetLibSockHTTPAttrSet(inetRef, *sock, inetHTTPAttrIncHTTP, 0, (UInt8 *)&one, sizeof(one), 0);
	if (!err)
		err = INetLibSockHTTPReqSend(inetRef, *sock, (void *)post, post ? StrLen(post) : 0, SysTicksPerSecond());
	if (err == inetErrSendReqTimeout)
		err = 0;	/* still sending: the read waits for the answer, Stop and Home working */
	return err;
}

/* The response, up to WEB_MAX bytes, into buf; its length, or -1 when nothing came */
static Int32 WebRead(MemHandle sock, UInt8 *buf)
{
	UInt32 got, total = 0;
	Err err = 0;

	while (total < WEB_MAX) {
		err = INetRead(sock, buf + total, WEB_MAX - total, &got);
		if (err || !got)
			break;
		total += got;
	}
	if (err && !total) {
		SayErr("Web read", err);
		return -1;
	}
	return total;
}

/* The LZ77 body of total bytes in buf, expanded into a new block (*outP); its size or -1 */
static Int32 WebExpand(const UInt8 *buf, UInt32 total, UInt8 **outP)
{
	UInt8 *exp = MemPtrNew(LZ_EXPANSION * total + 1);
	Char line[LINE_MAX];
	Int32 r;

	if (!exp) {
		Say("LZ77: no memory");
		return -1;
	}
	r = Lz77Expand(buf, total, exp, LZ_EXPANSION * total);
	StrPrintF(line, "LZ77: %lu bytes received, %ld expanded", total, r);
	Say(line);
	if (r < 0)
		MemPtrFree(exp);
	else
		*outP = exp;
	return r;
}

/* GET or POST url through INetLib in raw mode; the body (expanded, for LZ77) in *outP (MemPtrFree it) */
static Int32 WebGet(const Char *url, Boolean hdr, Boolean lz, const Char *post, UInt8 **outP)
{
	MemHandle sock = 0;
	UInt32 conv = lz ? CONV_NONE_LZ77 : CONV_NONE, maxRsp = WEB_MAX;
	Int32 r = -1, total;
	UInt8 *buf = NULL;
	Char line[LINE_MAX];
	Err err;

	*outP = NULL;
	if (stopped || !NetUp() || !InetUp())
		return -1;
	INetLibSettingSet(inetRef, inetH, inetSettingConvAlgorithm, &conv, sizeof(conv));
	INetLibSettingSet(inetRef, inetH, inetSettingMaxRspSize, &maxRsp, sizeof(maxRsp));
	err = WebRequest(url, hdr, post, &sock);
	if (err)
		SayErr("Web request", err);
	else
		buf = MemPtrNew(WEB_MAX);
	total = buf ? WebRead(sock, buf) : -1;
	if (total >= 0 && !lz) {
		StrPrintF(line, "%lu bytes received", total);
		Say(line);
		*outP = buf;
		buf = NULL;
		r = total;
	} else if (total >= 0) {
		r = WebExpand(buf, total, outP);
	}
	if (buf)
		MemPtrFree(buf);
	if (sock)
		INetClose(sock);
	return r;
}

/* the Web button: the URL field, with Hdr, LZ77 and Post as ticked */
void TestWebManual(void)
{
	UInt8 *body;
	Char post[80], line[80];
	Boolean isPost = Checked(PostCheck);
	Int32 n;

	if (isPost)
		Payload(post, PAYLOAD_MAX);
	StrPrintF(line, "%s %s", isPost ? "POST" : "GET", FieldText(UrlField));
	Say(line);
	n = WebGet(FieldText(UrlField), Checked(HdrCheck), Checked(LzCheck), isPost ? post : NULL, &body);
	if (n >= 0 && body) {
		ShowText(body, n, MANUAL_LINES);
		MemPtrFree(body);
	}
}

/* One page with the checks of all; the body is freed */
static Boolean WebCheck(const Char *what, Int32 n, UInt8 *body, Boolean ok)
{
	if (body)
		MemPtrFree(body);
	return Result(what, n > 0 && ok);
}

Boolean TestWeb(void)
{
	UInt8 *body;
	Char url[96], post[80];
	UInt32 size;
	Int32 n;
	Boolean all = true;

	/* raw: Elaine's echo page returns the URL (with its changing query) */
	StrPrintF(url, "http://test.mobitex/echo?n=%u&r=%lu", seq + 1, Rand());
	seq++;
	Say("Web raw, GET echo");
	n = WebGet(url, false, false, NULL, &body);
	all &= WebCheck("Web raw", n, body, n > 0 && Contains(body, n, url));
	if (stopped)
		return false;

	/* POST: the changing data comes back */
	Payload(post, PAYLOAD_MAX);
	Say("Web POST echo");
	n = WebGet("http://test.mobitex/echo", false, false, post, &body);
	all &= WebCheck("Web POST", n, body, n > 0 && Contains(body, n, post));
	if (stopped)
		return false;

	/* with the HTTP response header in front */
	Say("Web raw with the HTTP header");
	n = WebGet(url, true, false, NULL, &body);
	all &= WebCheck("Web header", n, body, n > HTTP_STATUS_LEN && !MemCmp(body, HTTP_STATUS, HTTP_STATUS_LEN)
			&& Contains(body, n, url));
	if (stopped)
		return false;

	/* LZ77: a page of a random size, checked byte by byte */
	size = SIZE_PAGE_MIN + Rand() % SIZE_PAGE_SPREAD;
	StrPrintF(url, "http://test.mobitex/size/%lu", size);
	StrPrintF(post, "Web LZ77, %lu bytes", size);
	Say(post);
	n = WebGet(url, false, true, NULL, &body);
	all &= WebCheck("Web LZ77", n, body, n > 0 && SizePage(body, n, size));
	return all;
}
