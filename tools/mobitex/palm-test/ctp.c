/* MbxTest: CTP to the proxy: Echo, MsgGen and Discard, each a request of one RMP datagram.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

#define CTP_ECHO	2
#define CTP_MSGGEN	3
#define CTP_DISCARD	4
#define CTP_VERSION	0
#define CTP_OK		0
#define RMP_PORT_FIRST	5100		/* RMP: a local port of its own per transaction, from this range */
#define RMP_PORT_SPREAD	800
#define MSGGEN_MIN	1
#define MSGGEN_SPREAD	200

/* The request: the RMP header (the last datagram, index 0), the CTP head (version, the command, 0, not
 * encrypted), U dataSize, ALIGN, the data if withData; its length */
static UInt16 CtpRequest(UInt8 *req, UInt16 size, UInt16 cmd, const UInt8 *data, UInt16 dataSize,
			 Boolean withData)
{
	Bits b;
	UInt16 off;

	MemSet(req, size, 0);
	b.p = req;
	b.bit = 0;
	Put(&b, 1, 1);
	PutV(&b, 0);
	Align(&b);
	PutV(&b, CTP_VERSION);
	PutV(&b, cmd);
	PutV(&b, 0);
	Put(&b, 0, 1);
	PutV(&b, dataSize);
	Align(&b);
	off = b.bit >> 3;
	if (withData) {
		MemMove(req + off, data, dataSize);
		off += dataSize;
	}
	return off;
}

/* The data of an answer of n bytes (RMP header, U size, U result, ALIGN, the data) into ans; its
 * length, or -1 if the result is not 0 */
static Int16 CtpAnswer(UInt8 *buf, Int16 n, UInt8 *ans, UInt16 ansMax)
{
	Bits b;
	Int16 r;

	b.p = buf;
	b.bit = 0;
	Get(&b, 1);
	GetV(&b);
	Align(&b);
	GetV(&b);
	if (GetV(&b) != CTP_OK)
		return -1;
	Align(&b);
	r = n - (b.bit >> 3);
	if (r > (Int16)ansMax)
		r = ansMax;
	MemMove(ans, buf + (b.bit >> 3), r);
	return r;
}

/* One CTP request to the proxy, the answer's data into ans; its length, or -1 */
static Int16 CtpCall(UInt16 cmd, const UInt8 *data, UInt16 dataSize, Boolean withData, UInt8 *ans,
		     UInt16 ansMax)
{
	NetSocketAddrINType a, from;
	NetSocketRef s;
	Err err;
	UInt8 req[128], buf[512];
	Int16 n, r = -1;
	UInt16 fromLen = sizeof(from), len;
	Int32 t = TIMEOUT_TICKS;

	if (stopped)
		return -1;
	len = CtpRequest(req, sizeof(req), cmd, data, dataSize, withData);
	s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeDatagram, netSocketProtoIPUDP, t, &err);
	if (s < 0)
		return -1;
	BindAddress(&from, 0, RMP_PORT_FIRST + (UInt16)(Rand() % RMP_PORT_SPREAD));
	NetLibSocketBind(netRef, s, (NetSocketAddrType *)&from, sizeof(from), t, &err);
	Address(&a, PROXY, PROXY_PORT);
	if (NetLibSend(netRef, s, req, len, 0, &a, sizeof(a), t, &err) >= 0) {
		n = Receive(s, buf, sizeof(buf), &from, &fromLen, &err);
		if (n > 0)
			r = CtpAnswer(buf, n, ans, ansMax);
	}
	NetLibSocketClose(netRef, s, CloseTicks(), &err);
	return r;
}

Boolean TestCtp(void)
{
	Char msg[80], line[LINE_MAX];
	UInt8 ans[256];
	UInt16 len, k;
	Int16 r;
	Boolean all = true, ok;

	if (!NetUp())
		return false;
	len = Payload(msg, PAYLOAD_MAX);
	r = CtpCall(CTP_ECHO, (UInt8 *)msg, len, true, ans, sizeof(ans));
	StrPrintF(line, "CTP echo, %u bytes", len);
	Say(line);
	all &= Result("CTP echo", r == (Int16)len && !MemCmp(ans, msg, len));
	if (stopped)
		return false;

	len = MSGGEN_MIN + (UInt16)(Rand() % MSGGEN_SPREAD);
	r = CtpCall(CTP_MSGGEN, NULL, len, false, ans, sizeof(ans));
	ok = r == (Int16)len;
	for (k = 0; ok && k < len; k++)
		ok = ans[k] == (UInt8)k;
	StrPrintF(line, "CTP msggen, %u bytes asked for", len);
	Say(line);
	all &= Result("CTP msggen", ok);
	if (stopped)
		return false;

	len = Payload(msg, PAYLOAD_MAX);
	r = CtpCall(CTP_DISCARD, (UInt8 *)msg, len, true, ans, sizeof(ans));
	StrPrintF(line, "CTP discard, %u bytes", len);
	Say(line);
	all &= Result("CTP discard", r == 0);
	return all;
}
