/* MbxTest: TCP and UDP to echo-server.py ("echo: " + what was sent comes back), and ping through a raw
 * IP socket bound to the handheld's own address.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

#define UDP_PORT_FIRST	4000		/* a local UDP port from this range, a new one each time */
#define UDP_PORT_SPREAD	1000
#define IP_HEADER_BYTES	20
#define ICMP_HEADER_BYTES 8
#define PING_DATA_MIN	16
#define PING_DATA_SPREAD 48
#define PING_DATA_MAX	(PING_DATA_MIN + PING_DATA_SPREAD)
#define PING_TRIES	4		/* replies looked at before giving up */
#define IP_VERSION_IHL	0x45		/* IPv4, 5 words of header */
#define IP_TTL		64
#define IP_PROTO_ICMP	1
#define ICMP_ECHO_REQUEST 8
#define ICMP_ECHO_REPLY	0

static Boolean Matches(const UInt8 *got, Int16 n, const Char *sent, UInt16 len)
{
	return n == ECHO_PREFIX_LEN + (Int16)len && !MemCmp(got, ECHO_PREFIX, ECHO_PREFIX_LEN)
	       && !MemCmp(got + ECHO_PREFIX_LEN, sent, len);
}

/* Sends msg on a connected TCP socket and reads the echo of it; the bytes received */
static Int16 TcpExchange(NetSocketRef s, NetSocketAddrINType *a, const Char *msg, UInt16 len, UInt8 *buf,
			 UInt16 size)
{
	Int32 t = TIMEOUT_TICKS;
	Int16 n, got = 0;
	Err err;

	if (NetLibSocketConnect(netRef, s, (NetSocketAddrType *)a, sizeof(*a), t, &err) < 0) {
		SayErr("TCP connect", err);
		return -1;
	}
	if (NetLibSend(netRef, s, (void *)msg, len, 0, NULL, 0, t, &err) < 0) {
		SayErr("TCP send", err);
		return -1;
	}
	while (got < ECHO_PREFIX_LEN + (Int16)len) {
		n = Receive(s, buf + got, size - got, NULL, NULL, &err);
		if (n <= 0)
			break;
		got += n;
	}
	return got;
}

Boolean TestTcp(const Char *host, UInt16 port)
{
	NetSocketAddrINType a;
	NetSocketRef s;
	Err err;
	UInt8 buf[128];
	Char msg[80], line[LINE_MAX];
	Int16 got;
	UInt16 len;
	Int32 t = TIMEOUT_TICKS;
	Boolean ok = false;

	if (!NetUp() || !Address(&a, host, port))
		return false;
	len = Payload(msg, PAYLOAD_MAX);
	msg[len++] = '\n';
	msg[len] = 0;
	StrPrintF(line, "TCP %s:%u, %u bytes", host, port, len);
	Say(line);
	s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeStream, netSocketProtoIPTCP, t, &err);
	if (s < 0) {
		SayErr("TCP socket", err);
		return false;
	}
	got = TcpExchange(s, &a, msg, len, buf, sizeof(buf));
	if (got >= 0) {
		ShowText(buf, got, 1);
		ok = Matches(buf, got, msg, len);
	}
	NetLibSocketClose(netRef, s, CloseTicks(), &err);
	return Result("TCP", ok);
}

/* One datagram to host:port and its echo; quiet: only errors are written */
static Boolean Udp(const Char *host, UInt16 port, Boolean quiet)
{
	NetSocketAddrINType a, from;
	NetSocketRef s;
	Err err;
	UInt8 buf[128];
	Char msg[80], line[LINE_MAX];
	Int16 n;
	UInt16 len, fromLen = sizeof(from);
	Int32 t = TIMEOUT_TICKS;
	Boolean ok = false;

	if (!NetUp() || !Address(&a, host, port))
		return false;
	len = Payload(msg, PAYLOAD_MAX);
	if (!quiet) {
		StrPrintF(line, "UDP %s:%u, %u bytes", host, port, len);
		Say(line);
	}
	s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeDatagram, netSocketProtoIPUDP, t, &err);
	if (s < 0) {
		SayErr("UDP socket", err);
		return false;
	}
	/* without a bind NetLib sends from port 0, which no host can answer */
	BindAddress(&from, 0, UDP_PORT_FIRST + (UInt16)(Rand() % UDP_PORT_SPREAD));
	if (NetLibSocketBind(netRef, s, (NetSocketAddrType *)&from, sizeof(from), t, &err) < 0
	 || NetLibSend(netRef, s, msg, len, 0, &a, sizeof(a), t, &err) < 0) {
		SayErr("UDP send", err);
	} else {
		n = Receive(s, buf, sizeof(buf), &from, &fromLen, &err);
		if (n < 0) {
			SayErr("UDP receive", err);
		} else {
			if (!quiet)
				ShowText(buf, n, 1);
			ok = Matches(buf, n, msg, len);
		}
	}
	NetLibSocketClose(netRef, s, CloseTicks(), &err);
	return ok;
}

Boolean TestUdp(const Char *host, UInt16 port)
{
	return Result("UDP", Udp(host, port, false));
}

/* The Idle test's UDP echo: one line "idle udp <n>: OK|FAILED <ms>" */
Boolean IdleUdp(const Char *host, UInt16 port, UInt16 n)
{
	UInt32 start = TimGetTicks(), ms;
	Boolean ok = Udp(host, port, true);
	Char line[LINE_MAX];

	ms = (TimGetTicks() - start) * 1000 / SysTicksPerSecond();
	StrPrintF(line, "idle udp %u: %s %lu", n, ok ? "OK" : "FAILED", ms);
	Say(line);
	return ok;
}

/* The Internet checksum of len bytes */
static UInt16 Checksum(const UInt8 *p, Int16 len)
{
	UInt32 sum = 0;
	Int16 i;

	for (i = 0; i + 1 < len; i += 2)
		sum += ((UInt16)p[i] << 8) | p[i + 1];
	if (len & 1)
		sum += (UInt16)p[len - 1] << 8;
	while (sum >> 16)
		sum = (sum & 0xFFFF) + (sum >> 16);
	return ~sum & 0xFFFF;
}

static void PutChecksum(UInt8 *p, UInt16 c)
{
	p[0] = c >> 8;
	p[1] = c;
}

/* An ICMP echo request from the handheld to dst with dlen random data bytes, in pkt; its length */
static Int16 EchoRequest(UInt8 *pkt, UInt16 size, NetIPAddr dst, Int16 dlen)
{
	UInt8 *icmp = pkt + IP_HEADER_BYTES;
	Int16 i, tot = IP_HEADER_BYTES + ICMP_HEADER_BYTES + dlen;

	MemSet(pkt, size, 0);
	pkt[0] = IP_VERSION_IHL;
	pkt[3] = tot;
	pkt[8] = IP_TTL;
	pkt[9] = IP_PROTO_ICMP;
	MemMove(pkt + 12, &myIP, 4);
	MemMove(pkt + 16, &dst, 4);
	PutChecksum(pkt + 10, Checksum(pkt, IP_HEADER_BYTES));
	icmp[0] = ICMP_ECHO_REQUEST;
	icmp[4] = 'M';
	icmp[5] = 'B';			/* id */
	icmp[6] = seq >> 8;
	icmp[7] = seq;			/* sequence */
	for (i = 0; i < dlen; i++)
		icmp[ICMP_HEADER_BYTES + i] = (UInt8)Rand();
	PutChecksum(icmp + 2, Checksum(icmp, ICMP_HEADER_BYTES + dlen));
	return tot;
}

/* Whether the n bytes received are the echo reply to the request in pkt */
static Boolean IsEchoReply(const UInt8 *buf, Int16 n, const UInt8 *pkt, Int16 dlen)
{
	Int16 i = (n >= IP_HEADER_BYTES && (buf[0] >> 4) == 4) ? (buf[0] & 0x0F) * 4 : 0;
	const UInt8 *icmp = pkt + IP_HEADER_BYTES;

	return i && buf[9] == IP_PROTO_ICMP && n == i + ICMP_HEADER_BYTES + dlen && buf[i] == ICMP_ECHO_REPLY
	       && !MemCmp(buf + i + 4, icmp + 4, 4) && !MemCmp(buf + i + ICMP_HEADER_BYTES, icmp + ICMP_HEADER_BYTES, dlen);
}

static Boolean PingExchange(NetSocketRef s, NetSocketAddrINType *a, const Char *host, Boolean quiet)
{
	NetSocketAddrINType from;
	UInt8 pkt[IP_HEADER_BYTES + ICMP_HEADER_BYTES + PING_DATA_MAX], buf[256];
	Int16 n, tries, dlen, tot;
	UInt16 fromLen;
	Int32 t = TIMEOUT_TICKS;
	Char line[LINE_MAX];
	Err err;

	seq++;
	dlen = PING_DATA_MIN + (Int16)(Rand() % PING_DATA_SPREAD);
	tot = EchoRequest(pkt, sizeof(pkt), a->addr, dlen);
	if (!quiet) {
		StrPrintF(line, "ping %s, seq %u, %d data bytes", host, seq, dlen);
		Say(line);
	}
	if (NetLibSend(netRef, s, pkt, tot, 0, a, sizeof(*a), t, &err) < 0) {
		SayErr("ping send", err);
		return false;
	}
	for (tries = 0; tries < PING_TRIES; tries++) {
		fromLen = sizeof(from);
		n = Receive(s, buf, sizeof(buf), &from, &fromLen, &err);
		if (n < 0) {
			SayErr("ping receive", err);
			return false;
		}
		if (IsEchoReply(buf, n, pkt, dlen))
			return true;
	}
	return false;
}

/* One echo request to host and its reply; quiet: only errors are written */
static Boolean Ping(const Char *host, Boolean quiet)
{
	NetSocketAddrINType a, from;
	NetSocketRef s;
	Err err;
	Int32 t = TIMEOUT_TICKS;
	Boolean ok = false;

	if (!NetUp() || !Address(&a, host, 0))
		return false;
	s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeRaw, netSocketProtoIPRAW, t, &err);
	if (s < 0) {
		SayErr("raw socket", err);
		return false;
	}
	/* an INET raw socket is bound to an IP address (Palm OS Reference, NetLibSocketOpen) */
	BindAddress(&from, myIP, 0);
	if (NetLibSocketBind(netRef, s, (NetSocketAddrType *)&from, sizeof(from), t, &err) < 0)
		SayErr("raw bind", err);
	else
		ok = PingExchange(s, &a, host, quiet);
	NetLibSocketClose(netRef, s, CloseTicks(), &err);
	return ok;
}

Boolean TestPing(const Char *host)
{
	return Result("ping", Ping(host, false));
}

/* The Idle test's ping: one line "idle ping <n>: OK|FAILED <ms>", n counted from 1 in the run */
Boolean IdlePing(const Char *host, UInt16 n)
{
	UInt32 start = TimGetTicks(), ms;
	Boolean ok = Ping(host, true);
	Char line[LINE_MAX];

	ms = (TimGetTicks() - start) * 1000 / SysTicksPerSecond();
	StrPrintF(line, "idle ping %u: %s %lu", n, ok ? "OK" : "FAILED", ms);
	Say(line);
	return ok;
}
