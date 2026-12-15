/* MbxTest: a Palm OS test client for the osmocom Mobitex base and its proxy.
 *
 * Shows every way an application can use the Palm VII/VIIx radio, each with a
 * payload that changes on every send and is checked when it comes back:
 *   Info  the handheld's IP address and MAN, the proxy, the radio (state,
 *         signal, base, battery, network load, queue)
 *   TCP   to the Host (echo-server.py): a line out, "echo: " + the line back
 *   UDP   to the Host from a bound port: the same
 *   Ping  ICMP echo to the Host through a raw IP socket
 *   CTP   CTP's Echo, MsgGen and Discard to the proxy (Elaine)
 *   Web   INetLib (CTP through the proxy) in raw-data mode: the URL field,
 *         with the HTTP header (Hdr), LZ77-compressed (LZ77), as a POST (Post)
 *   All   all of them, with a summary
 * While it runs it holds one UDP socket open: the Palm keeps its radio up while
 * a socket is open.
 *
 * Build: make (prc-tools-remix with the Palm OS 3.5 SDK). Host side:
 * echo-server.py. See README.md.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <PalmOS.h>
#include <NetMgr.h>
#include <INetMgr.h>
#include "mbxtest.h"

#define TIMEOUT_S	90
#define PROXY		"10.1.134.165"	/* the Palm.Net proxy (Elaine), CTP on UDP 5002 */
#define TUN_HOST	"10.255.255.254"	/* the host's address in 10/8 (TCP, ping) */

static UInt16 netRef;
static Boolean netOpen;
static UInt16 openedCfg;		/* opened by name: 1 .CTPWireless, 2 .DefWireless; 0 the default */
static NetSocketRef holdSock = -1;
static UInt32 myIP;
static Char out[2048];
static UInt16 seq;			/* changes the payload of every test */
static UInt32 rnd;

/* ---- output ---- */

static FieldType *OutField_(void)
{
	FormType *frm = FrmGetActiveForm();

	return FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, OutField));
}

static void Show(void)
{
	FormType *frm = FrmGetActiveForm();
	FieldType *fld = OutField_();
	ScrollBarType *bar = FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, OutScroll));
	UInt16 pos, text, field;

	FldSetTextPtr(fld, out);
	FldRecalculateField(fld, true);
	FldGetScrollValues(fld, &pos, &text, &field);
	if (text > field)
		FldScrollField(fld, text - field, winDown);
	FldDrawField(fld);
	FldGetScrollValues(fld, &pos, &text, &field);
	SclSetScrollBar(bar, pos, 0, text > field ? text - field : 0, field);
}

static void Say(const Char *s)
{
	UInt16 n = StrLen(out), m = StrLen(s);

	if (n + m + 2 > sizeof(out)) {
		UInt16 cut = n / 2;	/* keep the newer half */

		MemMove(out, out + cut, n - cut + 1);
		n -= cut;
	}
	StrCopy(out + n, s);
	StrCat(out, "\n");
	Show();
}

static void SayErr(const Char *what, Err err)
{
	Char line[64];

	StrPrintF(line, "%s: error 0x%x", what, err);
	Say(line);
}

static Boolean Result(const Char *what, Boolean ok)
{
	Char line[64];

	StrPrintF(line, "%s: %s", what, ok ? "OK" : "FAILED");
	Say(line);
	return ok;
}

static const Char *FieldText(UInt16 id)
{
	FormType *frm = FrmGetActiveForm();
	Char *t = FldGetTextPtr(FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, id)));

	return t ? t : "";
}

static void SetField(UInt16 id, const Char *text)
{
	FormType *frm = FrmGetActiveForm();
	FieldType *fld = FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, id));
	MemHandle h = MemHandleNew(StrLen(text) + 1), old;

	StrCopy(MemHandleLock(h), text);
	MemHandleUnlock(h);
	old = FldGetTextHandle(fld);
	FldSetTextHandle(fld, h);
	if (old)
		MemHandleFree(old);
}

static Boolean Checked(UInt16 id)
{
	FormType *frm = FrmGetActiveForm();

	return CtlGetValue(FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, id))) != 0;
}

/* ---- payloads: a new one for every send ---- */

static UInt32 Rand(void)
{
	rnd = rnd * 1103515245UL + 12345UL + TimGetTicks();
	return (rnd >> 8) & 0xFFFFFF;
}

/* "MbxTest #<seq> t=<ticks> " and a random tail of letters: len bytes in all (<= max) */
static UInt16 Payload(Char *p, UInt16 max)
{
	UInt16 n, len = 24 + (UInt16)(Rand() % 40);

	seq++;
	StrPrintF(p, "MbxTest #%u t=%lu ", seq, TimGetTicks());
	n = StrLen(p);
	if (len > max - 1)
		len = max - 1;
	while (n < len)
		p[n++] = 'a' + (Char)(Rand() % 26);
	p[n] = 0;
	return n;
}

static void ShowText(const UInt8 *p, UInt32 n, Int16 maxLines)
{
	Char line[42];
	UInt32 i = 0;
	Int16 k, lines = 0;

	while (i < n && lines < maxLines) {
		for (k = 0; k < 40 && i < n; i++) {
			if (p[i] == '\n')
				break;
			if (p[i] != '\r')
				line[k++] = (p[i] >= 32 && p[i] < 127) ? p[i] : '.';
		}
		if (i < n && p[i] == '\n')
			i++;
		line[k] = 0;
		Say(line);
		lines++;
	}
}

/* ---- the Net Library ---- */

static Boolean NetUp(void)
{
	Err err;
	UInt16 ifErr = 0, len = sizeof(myIP);

	if (netOpen)
		return true;
	err = SysLibFind("Net.lib", &netRef);
	if (err) {
		SayErr("Net.lib", err);
		return false;
	}
	Say("opening the network...");
	/* the wireless configuration by name, as the Palm's own Diagnostics opens it (".CTPWireless");
	 * on a Palm VII (OS 3.2) the default configuration has no interface (NetLibOpen:
	 * netErrNoInterfaces) */
	{
		static const Char *names[] = { ".CTPWireless", netCfgNameDefWireless };
		NetConfigNameType cfg;
		UInt16 idx, k;
		Char line[64];

		err = 1;
		for (k = 0; k < 2 && err && err != netErrAlreadyOpen; k++) {
			StrCopy(cfg.name, names[k]);
			err = NetLibConfigIndexFromName(netRef, &cfg, &idx);
			if (!err)
				err = NetLibOpenConfig(netRef, idx, 0, &ifErr);
			StrPrintF(line, "open %s: 0x%x", names[k], err);
			Say(line);
			if (!err || err == netErrAlreadyOpen)
				openedCfg = k + 1;
		}
		if (err && err != netErrAlreadyOpen)
			err = NetLibOpen(netRef, &ifErr);
	}
	if (err == netErrAlreadyOpen)
		err = 0;
	if (err || ifErr) {
		SayErr("NetLibOpen", err ? err : ifErr);
		if (!err)
			NetLibClose(netRef, true);
		return false;
	}
	netOpen = true;
	NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, netIFSettingActualIPAddr, &myIP, &len);
	/* keep a socket open while the application runs: the Palm keeps its radio up then */
	holdSock = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeDatagram, netSocketProtoIPUDP,
				    SysTicksPerSecond() * 10, &err);
	return true;
}

static Boolean Address(NetSocketAddrINType *a, const Char *host, UInt16 port)
{
	MemSet(a, sizeof(*a), 0);
	a->family = netSocketAddrINET;
	a->addr = NetLibAddrAToIN(netRef, (Char *)host);
	a->port = port;
	if (a->addr == (NetIPAddr)-1 || !a->addr) {
		Say("host: give an IP address");
		return false;
	}
	return true;
}

/* ---- Info ---- */

static Int32 IfSetting(UInt16 setting, Boolean sign)
{
	UInt8 b[8];
	UInt16 len = sizeof(b);

	MemSet(b, sizeof(b), 0);
	if (NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, setting, b, &len))
		return 0x7FFFFFFFL;
	if (len == 1)
		return sign ? (Int32)(Int8)b[0] : b[0];
	if (len == 2)
		return sign ? (Int32)(Int16)((b[0] << 8) | b[1]) : (UInt16)((b[0] << 8) | b[1]);
	return (Int32)(((UInt32)b[0] << 24) | ((UInt32)b[1] << 16) | ((UInt32)b[2] << 8) | b[3]);
}

static void SayVal(const Char *name, Int32 v, const Char *unit)
{
	Char line[64];

	if (v == 0x7FFFFFFFL)
		StrPrintF(line, "%s: -", name);
	else
		StrPrintF(line, "%s: %ld%s", name, v, unit);
	Say(line);
}

static void TestInfo(void)
{
	static const Char *states[] = { "off", "on, scanning", "on, has a channel", "off, connected" };
	Char line[64], ip[20];
	UInt32 id[2];
	UInt16 len = sizeof(id);
	Int32 v;

	if (!NetUp())
		return;
	NetLibAddrINToA(netRef, myIP, ip);
	StrPrintF(line, "my IP %s, MAN %lu (0x%lx)", ip, myIP & 0xFFFFFFUL, myIP & 0xFFFFFFUL);
	Say(line);
	Say("proxy " PROXY " port 5002");
	Say(openedCfg == 1 ? "net opened: .CTPWireless" : openedCfg == 2 ? "net opened: .DefWireless" : "net opened: the default");
	{
		/* the configurations, and what the alias .Default stands for */
		NetConfigNameType names[12], q;
		UInt16 n = 12, i, idx, to;
		Boolean another = false;
		Err e;

		MemSet(names, sizeof(names), 0);
		if (!NetLibConfigList(netRef, names, &n)) {
			for (i = 0; i < n; i++) {
				StrPrintF(line, "config %u: %s", i, names[i].name);
				Say(line);
			}
			StrCopy(q.name, netCfgNameDefault);
			if (!NetLibConfigIndexFromName(netRef, &q, &idx)) {
				e = NetLibConfigAliasGet(netRef, idx, &to, &another);
				StrPrintF(line, ".Default = %u -> %u%s (0x%x)", idx, to, another ? ", alias" : "", e);
				Say(line);
			}
		}
	}
	v = IfSetting(netIFSettingRadioState, false);
	StrPrintF(line, "radio: %s", (v >= 0 && v <= 3) ? states[v] : "-");
	Say(line);
	SayVal("signal", IfSetting(netIFSettingRssi, true), " dBm");
	SayVal("signal", IfSetting(netIFSettingRssiAsPercent, true), " %");
	v = IfSetting(netIFSettingBase, false);
	if (v != 0x7FFFFFFFL) {
		StrPrintF(line, "base: 0x%lx", v);
		Say(line);
	}
	MemSet(id, sizeof(id), 0);
	if (!NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, netIFSettingRadioID, id, &len)) {
		StrPrintF(line, "radio ID: %lx %lx", id[0], id[1]);
		Say(line);
	}
	SayVal("battery", IfSetting(netIFSettingBattery, false), " %");
	SayVal("network load", IfSetting(netIFSettingNetworkLoad, false), " %");
	SayVal("packets sent", IfSetting(netIFSettingTxSent, false), "");
	SayVal("waiting to be sent", IfSetting(netIFSettingTxInQueue, false), "");
}

/* ---- TCP and UDP to echo-server.py: "echo: " + what was sent ---- */

static Boolean Matches(const UInt8 *got, Int16 n, const Char *sent, UInt16 len)
{
	return n == 6 + (Int16)len && !MemCmp(got, "echo: ", 6) && !MemCmp(got + 6, sent, len);
}

static Boolean TestTcp(const Char *host, UInt16 port)
{
	NetSocketAddrINType a;
	NetSocketRef s;
	Err err;
	UInt8 buf[128];
	Char msg[80], line[64];
	Int16 n, got = 0;
	UInt16 len;
	Int32 t = SysTicksPerSecond() * TIMEOUT_S;
	Boolean ok = false;

	if (!NetUp() || !Address(&a, host, port))
		return false;
	len = Payload(msg, 64);
	msg[len++] = '\n';
	msg[len] = 0;
	StrPrintF(line, "TCP %s:%u, %u bytes", host, port, len);
	Say(line);
	s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeStream, netSocketProtoIPTCP, t, &err);
	if (s < 0) {
		SayErr("TCP socket", err);
		return false;
	}
	if (NetLibSocketConnect(netRef, s, (NetSocketAddrType *)&a, sizeof(a), t, &err) < 0) {
		SayErr("TCP connect", err);
		goto done;
	}
	if (NetLibSend(netRef, s, msg, len, 0, NULL, 0, t, &err) < 0) {
		SayErr("TCP send", err);
		goto done;
	}
	while (got < 6 + (Int16)len) {
		n = NetLibReceive(netRef, s, buf + got, sizeof(buf) - got, 0, NULL, NULL, t, &err);
		if (n <= 0)
			break;
		got += n;
	}
	ShowText(buf, got, 1);
	ok = Matches(buf, got, msg, len);
done:
	NetLibSocketClose(netRef, s, t, &err);
	return Result("TCP", ok);
}

static Boolean TestUdp(const Char *host, UInt16 port)
{
	NetSocketAddrINType a, from;
	NetSocketRef s;
	Err err;
	UInt8 buf[128];
	Char msg[80], line[64];
	Int16 n;
	UInt16 len, fromLen = sizeof(from);
	Int32 t = SysTicksPerSecond() * TIMEOUT_S;
	Boolean ok = false;

	if (!NetUp() || !Address(&a, host, port))
		return false;
	len = Payload(msg, 64);
	StrPrintF(line, "UDP %s:%u, %u bytes", host, port, len);
	Say(line);
	s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeDatagram, netSocketProtoIPUDP, t, &err);
	if (s < 0) {
		SayErr("UDP socket", err);
		return false;
	}
	/* without a bind NetLib sends from port 0, which no host can answer */
	MemSet(&from, sizeof(from), 0);
	from.family = netSocketAddrINET;
	from.port = 4000 + (UInt16)(Rand() % 1000);
	if (NetLibSocketBind(netRef, s, (NetSocketAddrType *)&from, sizeof(from), t, &err) < 0
	 || NetLibSend(netRef, s, msg, len, 0, &a, sizeof(a), t, &err) < 0) {
		SayErr("UDP send", err);
		goto done;
	}
	n = NetLibReceive(netRef, s, buf, sizeof(buf), 0, &from, &fromLen, t, &err);
	if (n < 0) {
		SayErr("UDP receive", err);
		goto done;
	}
	ShowText(buf, n, 1);
	ok = Matches(buf, n, msg, len);
done:
	NetLibSocketClose(netRef, s, t, &err);
	return Result("UDP", ok);
}

/* ---- Ping: a raw IP socket bound to the handheld's own address ---- */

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

static Boolean TestPing(const Char *host)
{
	NetSocketAddrINType a, from;
	NetSocketRef s;
	Err err;
	UInt8 pkt[20 + 8 + 64], buf[256];
	Int16 n, i, tries, dlen, tot;
	UInt16 c, fromLen;
	Int32 t = SysTicksPerSecond() * TIMEOUT_S;
	Char line[64];
	Boolean ok = false;

	if (!NetUp() || !Address(&a, host, 0))
		return false;
	s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeRaw, netSocketProtoIPRAW, t, &err);
	if (s < 0) {
		SayErr("raw socket", err);
		return false;
	}
	/* an INET raw socket is bound to an IP address (Palm OS Reference, NetLibSocketOpen) */
	MemSet(&from, sizeof(from), 0);
	from.family = netSocketAddrINET;
	from.addr = myIP;
	if (NetLibSocketBind(netRef, s, (NetSocketAddrType *)&from, sizeof(from), t, &err) < 0) {
		SayErr("raw bind", err);
		goto done;
	}
	seq++;
	dlen = 16 + (Int16)(Rand() % 48);
	tot = 20 + 8 + dlen;
	MemSet(pkt, sizeof(pkt), 0);
	pkt[0] = 0x45;
	pkt[3] = tot;
	pkt[8] = 64;			/* TTL */
	pkt[9] = 1;			/* ICMP */
	MemMove(pkt + 12, &myIP, 4);
	MemMove(pkt + 16, &a.addr, 4);
	c = Checksum(pkt, 20);
	pkt[10] = c >> 8;
	pkt[11] = c;
	pkt[20] = 8;			/* echo request */
	pkt[24] = 'M';
	pkt[25] = 'B';			/* id */
	pkt[26] = seq >> 8;
	pkt[27] = seq;			/* sequence */
	for (i = 0; i < dlen; i++)
		pkt[28 + i] = (UInt8)Rand();
	c = Checksum(pkt + 20, 8 + dlen);
	pkt[22] = c >> 8;
	pkt[23] = c;
	StrPrintF(line, "ping %s, seq %u, %d data bytes", host, seq, dlen);
	Say(line);
	if (NetLibSend(netRef, s, pkt, tot, 0, &a, sizeof(a), t, &err) < 0) {
		SayErr("ping send", err);
		goto done;
	}
	for (tries = 0; tries < 4 && !ok; tries++) {
		fromLen = sizeof(from);
		n = NetLibReceive(netRef, s, buf, sizeof(buf), 0, &from, &fromLen, t, &err);
		if (n < 0) {
			SayErr("ping receive", err);
			break;
		}
		i = (n >= 20 && (buf[0] >> 4) == 4) ? (buf[0] & 0x0F) * 4 : 0;
		if (i && buf[9] == 1 && n == i + 8 + dlen && buf[i] == 0
		 && !MemCmp(buf + i + 4, pkt + 24, 4) && !MemCmp(buf + i + 8, pkt + 28, dlen))
			ok = true;
	}
done:
	NetLibSocketClose(netRef, s, t, &err);
	return Result("ping", ok);
}

/* ---- CTP to the proxy: Echo, MsgGen, Discard ---- */

/* bit writer and reader for CTP (MSB first; UIntV 0 | 10+3 | 110+6 | 1110+16 | 1111+32) */
typedef struct { UInt8 *p; UInt16 bit; } Bits;

static void Put(Bits *b, UInt32 v, Int16 n)
{
	while (n--) {
		if ((v >> n) & 1)
			b->p[b->bit >> 3] |= 0x80 >> (b->bit & 7);
		b->bit++;
	}
}

static void PutV(Bits *b, UInt32 v)
{
	if (v == 0)
		Put(b, 0, 1);
	else if (v < 8)
		Put(b, 2, 2), Put(b, v, 3);
	else if (v < 64)
		Put(b, 6, 3), Put(b, v, 6);
	else if (v < 65536UL)
		Put(b, 14, 4), Put(b, v, 16);
	else
		Put(b, 15, 4), Put(b, v, 32);
}

static UInt32 Get(Bits *b, Int16 n)
{
	UInt32 v = 0;

	while (n--) {
		v = (v << 1) | ((b->p[b->bit >> 3] >> (7 - (b->bit & 7))) & 1);
		b->bit++;
	}
	return v;
}

static UInt32 GetV(Bits *b)
{
	if (!Get(b, 1))
		return 0;
	if (!Get(b, 1))
		return Get(b, 3);
	if (!Get(b, 1))
		return Get(b, 6);
	if (!Get(b, 1))
		return Get(b, 16);
	return Get(b, 32);
}

/* one CTP request to the proxy (one RMP datagram), the answer's data; returns its length or -1 */
static Int16 CtpCall(UInt16 cmd, const UInt8 *data, UInt16 dataSize, Boolean withData, UInt8 *ans, UInt16 ansMax)
{
	NetSocketAddrINType a, from;
	NetSocketRef s;
	Err err;
	UInt8 req[128], buf[512];
	Bits b;
	Int16 n, r = -1;
	UInt16 fromLen = sizeof(from), off;
	UInt32 result;
	Int32 t = SysTicksPerSecond() * TIMEOUT_S;

	MemSet(req, sizeof(req), 0);
	b.p = req;
	b.bit = 0;
	Put(&b, 1, 1);			/* RMP: the last datagram */
	PutV(&b, 0);			/* its index */
	b.bit = (b.bit + 7) & ~7;
	PutV(&b, 0);			/* CTP version */
	PutV(&b, cmd);
	PutV(&b, 0);
	Put(&b, 0, 1);			/* not encrypted */
	PutV(&b, dataSize);
	b.bit = (b.bit + 7) & ~7;
	off = b.bit >> 3;
	if (withData) {
		MemMove(req + off, data, dataSize);
		off += dataSize;
	}
	s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeDatagram, netSocketProtoIPUDP, t, &err);
	if (s < 0)
		return -1;
	MemSet(&from, sizeof(from), 0);
	from.family = netSocketAddrINET;
	from.port = 5100 + (UInt16)(Rand() % 800);	/* RMP: a port of its own per transaction */
	NetLibSocketBind(netRef, s, (NetSocketAddrType *)&from, sizeof(from), t, &err);
	Address(&a, PROXY, 5002);
	if (NetLibSend(netRef, s, req, off, 0, &a, sizeof(a), t, &err) >= 0) {
		n = NetLibReceive(netRef, s, buf, sizeof(buf), 0, &from, &fromLen, t, &err);
		if (n > 0) {
			b.p = buf;
			b.bit = 0;
			Get(&b, 1);		/* RMP last */
			GetV(&b);		/* RMP index */
			b.bit = (b.bit + 7) & ~7;
			GetV(&b);		/* response size */
			result = GetV(&b);
			b.bit = (b.bit + 7) & ~7;
			if (result == 0) {
				r = n - (b.bit >> 3);
				if (r > (Int16)ansMax)
					r = ansMax;
				MemMove(ans, buf + (b.bit >> 3), r);
			}
		}
	}
	NetLibSocketClose(netRef, s, t, &err);
	return r;
}

static Boolean TestCtp(void)
{
	Char msg[80], line[64];
	UInt8 ans[256];
	UInt16 len, k;
	Int16 r;
	Boolean all = true, ok;

	if (!NetUp())
		return false;
	len = Payload(msg, 64);
	r = CtpCall(2, (UInt8 *)msg, len, true, ans, sizeof(ans));
	StrPrintF(line, "CTP echo, %u bytes", len);
	Say(line);
	all &= Result("CTP echo", r == (Int16)len && !MemCmp(ans, msg, len));

	len = 1 + (UInt16)(Rand() % 200);
	r = CtpCall(3, NULL, len, false, ans, sizeof(ans));
	ok = r == (Int16)len;
	for (k = 0; ok && k < len; k++)
		ok = ans[k] == (UInt8)k;
	StrPrintF(line, "CTP msggen, %u bytes asked for", len);
	Say(line);
	all &= Result("CTP msggen", ok);

	len = Payload(msg, 64);
	r = CtpCall(4, (UInt8 *)msg, len, true, ans, sizeof(ans));
	StrPrintF(line, "CTP discard, %u bytes", len);
	Say(line);
	all &= Result("CTP discard", r == 0);
	return all;
}

/* ---- Web: INetLib (CTP through the proxy), raw data, optionally LZ77 ---- */

#define WEB_MAX		4096		/* inetSettingMaxRspSize: the largest response taken */
#define CONV_NONE_LZ77	2		/* ctpConvNoneLZ77 (Palm OS 4.0 SDK CTP.h) */
#define CONV_NONE	3		/* ctpConvNone */

static UInt16 inetRef;
static MemHandle inetH;
static Boolean inetOpen;

static Boolean InetUp(void)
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
	INetLibWiCmd(inetRef, wiCmdSetLocation, 146, 1);
	INetLibWiCmd(inetRef, wiCmdSetEnabled, 1, 0);
	return true;
}

/* Palm's LZ77 format (as tools/mobitex/elaine/lz77.py writes it): MSB-first bits; 1 + 8 bits
 * a literal; 0 + 11-bit ring position + 4-bit length - 2 a match; 0 + position 0 the end.
 * A 2048-byte ring, all 0, written from position 1. Returns the expanded size or -1. */
static UInt8 ring[2048];

static Int32 Lz77Expand(const UInt8 *src, UInt32 n, UInt8 *dst, UInt32 max)
{
	UInt32 bit = 0, nbits = n * 8, out = 0;
	UInt16 w = 1, pos, len, i, v, k;

#define GETBIT()	((src[bit >> 3] >> (7 - (bit & 7))) & 1)
	MemSet(ring, sizeof(ring), 0);
	for (;;) {
		if (bit + 1 > nbits)
			return -1;
		if (GETBIT()) {
			bit++;
			if (bit + 8 > nbits || out >= max)
				return -1;
			for (v = 0, k = 0; k < 8; k++, bit++)
				v = (v << 1) | GETBIT();
			ring[w] = v;
			w = (w + 1) & 2047;
			dst[out++] = v;
			continue;
		}
		bit++;
		if (bit + 11 > nbits)
			return -1;
		for (pos = 0, k = 0; k < 11; k++, bit++)
			pos = (pos << 1) | GETBIT();
		if (!pos)
			break;			/* end marker */
		if (bit + 4 > nbits)
			return -1;
		for (len = 0, k = 0; k < 4; k++, bit++)
			len = (len << 1) | GETBIT();
		len += 2;
		for (i = 0; i < len; i++) {
			UInt8 c = ring[pos];

			pos = (pos + 1) & 2047;
			ring[w] = c;
			w = (w + 1) & 2047;
			if (out >= max)
				return -1;
			dst[out++] = c;
		}
	}
#undef GETBIT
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
		if (p[i] != (UInt8)line[i % 37])
			return false;
	return true;
}

/* GET or POST url through INetLib in raw mode; the body (expanded, for LZ77) in *outP (MemPtrFree it) */
static Int32 WebGet(const Char *url, Boolean hdr, Boolean lz, const Char *post, UInt8 **outP)
{
	MemHandle sock = 0;
	UInt32 conv = lz ? CONV_NONE_LZ77 : CONV_NONE, maxRsp = WEB_MAX, one = 1, got, total = 0;
	Int32 t = SysTicksPerSecond() * TIMEOUT_S, r = -1;
	UInt8 *buf = NULL, *exp = NULL;
	Char line[64];
	Err err;

	*outP = NULL;
	if (!NetUp() || !InetUp())
		return -1;
	INetLibSettingSet(inetRef, inetH, inetSettingConvAlgorithm, &conv, sizeof(conv));
	INetLibSettingSet(inetRef, inetH, inetSettingMaxRspSize, &maxRsp, sizeof(maxRsp));
	err = INetLibSockOpen(inetRef, inetH, StrNCompare(url, "https:", 6) ? inetSchemeHTTP : inetSchemeHTTPS, &sock);
	if (!err)
		err = INetLibSockHTTPReqCreate(inetRef, sock, (UInt8 *)(post ? "POST" : "GET"), (UInt8 *)url, NULL);
	if (!err && hdr)
		err = INetLibSockHTTPAttrSet(inetRef, sock, inetHTTPAttrIncHTTP, 0, (UInt8 *)&one, sizeof(one), 0);
	if (!err)
		err = INetLibSockHTTPReqSend(inetRef, sock, (void *)post, post ? StrLen(post) : 0, t);
	if (err) {
		SayErr("Web request", err);
		goto done;
	}
	buf = MemPtrNew(WEB_MAX);
	if (!buf)
		goto done;
	while (total < WEB_MAX) {
		err = INetLibSockRead(inetRef, sock, buf + total, WEB_MAX - total, &got, t);
		if (err || !got)
			break;
		total += got;
	}
	if (err && !total) {
		SayErr("Web read", err);
		goto done;
	}
	if (!lz) {
		StrPrintF(line, "%lu bytes received", total);
		Say(line);
		*outP = buf;
		buf = NULL;
		r = total;
		goto done;
	}
	exp = MemPtrNew(8 * total + 1);
	if (!exp) {
		Say("LZ77: no memory");
		goto done;
	}
	r = Lz77Expand(buf, total, exp, 8 * total);
	StrPrintF(line, "LZ77: %lu bytes received, %ld expanded", total, r);
	Say(line);
	if (r < 0) {
		MemPtrFree(exp);
	} else {
		*outP = exp;
	}
done:
	if (buf)
		MemPtrFree(buf);
	if (sock)
		INetLibSockClose(inetRef, sock);
	return r;
}

/* the Web button: the URL field, with Hdr, LZ77 and Post as ticked */
static void TestWebManual(void)
{
	UInt8 *body;
	Char post[80], line[80];
	Boolean isPost = Checked(PostCheck);
	Int32 n;

	if (isPost)
		Payload(post, 64);
	StrPrintF(line, "%s %s", isPost ? "POST" : "GET", FieldText(UrlField));
	Say(line);
	n = WebGet(FieldText(UrlField), Checked(HdrCheck), Checked(LzCheck), isPost ? post : NULL, &body);
	if (n >= 0 && body) {
		ShowText(body, n, 5);
		MemPtrFree(body);
	}
}

static Boolean TestWeb(void)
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
	all &= Result("Web raw", n > 0 && Contains(body, n, url));
	if (body)
		MemPtrFree(body);

	/* POST: the changing data comes back */
	Payload(post, 64);
	Say("Web POST echo");
	n = WebGet("http://test.mobitex/echo", false, false, post, &body);
	all &= Result("Web POST", n > 0 && Contains(body, n, post));
	if (body)
		MemPtrFree(body);

	/* with the HTTP response header in front */
	Say("Web raw with the HTTP header");
	n = WebGet(url, true, false, NULL, &body);
	all &= Result("Web header", n > 15 && !MemCmp(body, "HTTP/1.0 200 OK", 15) && Contains(body, n, url));
	if (body)
		MemPtrFree(body);

	/* LZ77: a page of a random size, checked byte by byte */
	size = 500 + Rand() % 15000;
	StrPrintF(url, "http://test.mobitex/size/%lu", size);
	StrPrintF(post, "Web LZ77, %lu bytes", size);
	Say(post);
	n = WebGet(url, false, true, NULL, &body);
	all &= Result("Web LZ77", n > 0 && SizePage(body, n, size));
	if (body)
		MemPtrFree(body);
	return all;
}

/* ---- Mail: INetLib's mail socket, as iMessenger uses it ----
 * The mail calls and their parameter blocks are those of INetMgrMail.h (Palm OS 3.0 SDK; later SDKs keep
 * only the trap numbers). One request: "check for new mail" plus one message to send; the reply is a
 * header, then records (new message, updated message, ack) until the end record. The message text is
 * tagged fields (t To, s Subject, b Body, each ended by CR) coded as CML text. */

typedef struct { UInt16 hi; UInt32 lo; } MailUID;
/* the "new mail" block as Palm OS 3.5's INet library reads it: 0x68 bytes (the 1998 header's is
 * shorter); contentVersion goes on the wire as the third field of the CTP head */
typedef struct {
	UInt16 idHi;			/* 0x00 */
	UInt32 idLo;			/* 0x02: 1 = check for new mail */
	UInt32 date;			/* 0x06: date of the id (only with an id) */
	UInt32 unused;			/* 0x0A */
	UInt32 availMemory;		/* 0x0E */
	UInt32 truncationSize;		/* 0x12 */
	UInt16 w16;			/* 0x16 */
	UInt32 networkID;		/* 0x18 */
	Char username[32];		/* 0x1C */
	Char password[32];		/* 0x3C */
	UInt8 serverFlags;		/* 0x5C */
	UInt8 b5d;			/* 0x5D */
	UInt16 contentVersion;		/* 0x5E: 2, as iMessenger */
	UInt32 blobLen;			/* 0x60 */
	void *blobP;			/* 0x64 */
} MailNew;
typedef struct {
	UInt16 priority;
	UInt8 confirmRead;
	UInt8 confirmDelivery;
	UInt16 attachmentCount;
	void *attachmentsP;
	UInt32 msgSize;
	void *msgP;
} MailSend;
typedef struct {
	UInt32 proxyErr;
	UInt32 serverErr;
	UInt32 rspSize;
	UInt16 contentType;
	UInt16 newMsgs;
	UInt16 updMsgs;
	UInt8 moreMailAvail;
} MailHeader;
typedef struct {
	UInt16 kind;			/* 0 end, 1 new message, 2 attachment, 3 updated message, 4 ack */
	UInt32 dataSize;
	union {
		UInt32 generic[8];
		struct {
			MailUID id;
			UInt16 addrType;
			UInt32 bodyEndOffset;
			UInt16 priority;
			UInt32 serverMsgSize;
			UInt16 serverNoteID;
			UInt16 attachmentCount;
			UInt32 timeStamp;
		} newMsg;
		struct {
			UInt16 cmd;
			UInt32 serverErr;
			MailUID id;
			UInt32 dataType;
		} ack;
	} p;
} MailRsp;

#define MAIL_CMD_SEND	1

Err INetLibSockMailReqCreate(UInt16 ref, MemHandle sockH, MailNew *paramsP, UInt16 paramsLen, Int32 timeout)
	SYS_TRAP(inetLibTrapSockMailReqCreate);
Err INetLibSockMailReqAdd(UInt16 ref, MemHandle sockH, UInt16 mailCmd, void *paramsP, UInt16 paramsLen)
	SYS_TRAP(inetLibTrapSockMailReqAdd);
Err INetLibSockMailReqSend(UInt16 ref, MemHandle sockH)
	SYS_TRAP(inetLibTrapSockMailReqSend);

/* plain text -> CML text: one 8-bit run (code 1, tag 0x70, the bytes, 0x00), then code 0 */
static UInt16 CmlText(const Char *t, UInt8 *out, UInt16 max)
{
	Bits b;
	UInt16 i, n = StrLen(t);

	if ((UInt16)(n + 6) > max)
		return 0;
	MemSet(out, n + 6, 0);
	b.p = out;
	b.bit = 0;
	Put(&b, 1, 5);
	Put(&b, 0x70, 8);
	for (i = 0; i < n; i++)
		Put(&b, (UInt8)t[i], 8);
	Put(&b, 0, 8);
	Put(&b, 0, 5);
	return (b.bit + 7) >> 3;
}

/* CML text -> plain text (5-bit codes: 0 end, 1 tag (0x70 = 8-bit run), 2 one 8-bit char, 3 '^',
 * 4 CR, 5 space, 6..31 a..z) */
static UInt16 CmlDecode(const UInt8 *in, UInt16 len, Char *out, UInt16 max)
{
	Bits b;
	UInt16 n = 0, c, tag;

	b.p = (UInt8 *)in;
	b.bit = 0;
	while (b.bit + 5 <= len * 8 && n + 1 < max) {
		c = Get(&b, 5);
		if (c == 0)
			break;
		if (c == 1) {
			tag = Get(&b, 1) ? (UInt16)(0x80 | Get(&b, 15)) : Get(&b, 7);
			if (tag == 0x70)
				while (b.bit + 8 <= len * 8 && n + 1 < max && (c = Get(&b, 8)) != 0)
					out[n++] = c;
		} else if (c == 2) {
			out[n++] = Get(&b, 8);
		} else {
			out[n++] = c == 3 ? '^' : c == 4 ? '\r' : c == 5 ? ' ' : (Char)(c + 0x5B);
		}
	}
	out[n] = 0;
	return n;
}

/* One request on a mail socket: check for new mail, and send msg (CML text) if given. Shows the
 * records; returns true if the send was acknowledged (or nothing was sent); sets mailFound when a
 * new message contains want. */
/* the sizes Palm OS 3.5 reads: checked at compile time */
typedef char MailNewSize[sizeof(MailNew) == 0x68 ? 1 : -1];
typedef char MailRspSize[sizeof(MailRsp) == 0x26 ? 1 : -1];
typedef char MailHdrSize[sizeof(MailHeader) == 0x14 ? 1 : -1];

static Boolean mailFound;		/* the wanted text came in a new message */

static Boolean MailRequest1(const UInt8 *msg, UInt16 msgLen, const Char *want, Boolean *again)
{
	MemHandle sock = 0;
	MailNew nw;
	MailSend sd;
	MailHeader hd;
	MailRsp rsp;
	UInt32 got;
	Int32 t = SysTicksPerSecond() * TIMEOUT_S;
	Char line[64], text[300];
	UInt8 data[400];
	Boolean acked = msg == NULL;
	Err err;
	Int16 guard;

	if (!NetUp() || !InetUp())
		return false;
	{
		UInt32 v = inetProxyCTP;

		INetLibSettingSet(inetRef, inetH, inetSettingProxyType, &v, sizeof(v));
		v = 5002;
		INetLibSettingSet(inetRef, inetH, inetSettingProxyPort, &v, sizeof(v));
	}
	err = INetLibSockOpen(inetRef, inetH, inetSchemeMail, &sock);
	if (err) {
		SayErr("mail socket", err);
		return false;
	}
	/* with the proxy set this only records it; the connection is made by the request */
	err = INetLibSockConnect(inetRef, sock, NULL, 0, t);
	if (err) {
		SayErr("mail connect", err);
		goto done;
	}
	MemSet(&nw, sizeof(nw), 0);
	nw.idLo = 1;			/* "the last reply arrived complete": send what is new */
	nw.contentVersion = 2;
	err = INetLibSockMailReqCreate(inetRef, sock, &nw, sizeof(nw), t);
	if (err) {
		SayErr("MailReqCreate", err);
		goto done;
	}
	if (msg) {
		MemSet(&sd, sizeof(sd), 0);
		sd.msgSize = msgLen;
		sd.msgP = (void *)msg;
		err = INetLibSockMailReqAdd(inetRef, sock, MAIL_CMD_SEND, &sd, sizeof(sd));
		if (err) {
			SayErr("MailReqAdd", err);
			goto done;
		}
	}
	err = INetLibSockMailReqSend(inetRef, sock);
	if (err) {
		SayErr("MailReqSend", err);
		goto done;
	}
	err = INetLibSockRead(inetRef, sock, &hd, sizeof(hd), &got, t);
	if (err || got != sizeof(hd)) {
		SayErr("mail header", err);
		goto done;
	}
	StrPrintF(line, "mail: %u new, %u upd, more %u, err %lx/%lx", hd.newMsgs, hd.updMsgs, hd.moreMailAvail,
		  hd.proxyErr, hd.serverErr);
	Say(line);
	if (hd.proxyErr || hd.serverErr)
		goto done;
	for (guard = 0; guard < 60; guard++) {
		err = INetLibSockRead(inetRef, sock, &rsp, sizeof(rsp), &got, t);
		if (err || got != sizeof(rsp) || rsp.kind == 0)
			break;
		got = 0;
		if (rsp.dataSize) {
			/* a read may return less than asked: read all of the record's data, keep what fits */
			UInt32 left = rsp.dataSize, g2;
			UInt8 junk[64];

			while (left) {
				UInt8 *dst = got < sizeof(data) ? data + got : junk;
				UInt32 room = got < sizeof(data) ? sizeof(data) - got : sizeof(junk);
				UInt32 k = left < room ? left : room;

				g2 = 0;
				if (INetLibSockRead(inetRef, sock, dst, k, &g2, t) || !g2)
					break;
				if (dst != junk)
					got += g2;
				left -= g2;
			}
		}
		if (rsp.kind == 4) {
			StrPrintF(line, "ack: cmd %u, server error %lx", rsp.p.ack.cmd, rsp.p.ack.serverErr);
			Say(line);
			if (rsp.p.ack.cmd == MAIL_CMD_SEND && !rsp.p.ack.serverErr)
				acked = true;
		} else if (rsp.kind == 1 || rsp.kind == 3) {
			CmlDecode(data, (UInt16)got, text, sizeof(text));
			StrPrintF(line, "%s: %lu bytes, id %u/%lu", rsp.kind == 1 ? "new message" : "update",
				  rsp.dataSize, rsp.p.newMsg.id.hi, rsp.p.newMsg.id.lo);
			Say(line);
			if (rsp.kind == 1) {
				StrPrintF(line, "  size %lu, note %u, time %lu", rsp.p.newMsg.serverMsgSize,
					  rsp.p.newMsg.serverNoteID, rsp.p.newMsg.timeStamp);
				Say(line);
			}
			if (want && StrStr(text, want)) {
				mailFound = true;
				Say("  that is the message sent: OK");
			}
		} else {
			StrPrintF(line, "record kind %u, %lu bytes", rsp.kind, rsp.dataSize);
			Say(line);
		}
	}
done:
	if (sock) {
		/* A request of more than one datagram needs the proxy's "multi-packet address"; until the
		 * INet library has one it fails with netErrStaleMultiPktAddr (0x127F). Closing the socket
		 * then asks the proxy for it (an empty URL), and returns 0x127E when it has it: send the
		 * request again. The address is kept in the INet preferences from then on. */
		Err cerr = INetLibSockClose(inetRef, sock);

		if (err == netErrStaleMultiPktAddr && cerr == netErrMultiPktAddrReset) {
			Say("multi-packet address learned: again");
			*again = true;
		}
	}
	return acked;
}

static Boolean MailRequest(const UInt8 *msg, UInt16 msgLen, const Char *want)
{
	Boolean again = false, ok = MailRequest1(msg, msgLen, want, &again);

	if (again)
		ok = MailRequest1(msg, msgLen, want, &again);
	return ok;
}

/* Mail: send a message with a changing text to the handheld's own address, then check mail until it
 * comes back (Elaine delivers mail between its users). */
static void ManHex(UInt32 ip, Char *out)
{
	static const Char hex[] = "0123456789abcdef";
	Int16 i;

	for (i = 0; i < 6; i++)
		out[i] = hex[(ip >> (20 - 4 * i)) & 0xF];
	out[6] = 0;
}

static Boolean TestMail(void)
{
	Char payload[80], man[8];
	static Char text[720];
	static UInt8 cml[740];
	UInt16 n;
	Int16 tries;
	Boolean ok;

	if (!NetUp())
		return false;
	Payload(payload, 64);
	ManHex(myIP, man);
	/* a body of about 600 characters: the request takes two datagrams (a long request) */
	StrPrintF(text, "t%s@mobitex.local\rsMbxTest %u\rb%s", man, seq, payload);
	{
		UInt16 k = StrLen(text);

		while (k < 640) {
			text[k] = 'a' + (Char)(k % 26);
			if (k % 61 == 60)
				text[k] = '\n';
			k++;
		}
		text[k++] = '\r';
		text[k] = 0;
	}
	n = CmlText(text, cml, sizeof(cml));
	{
		Char line[64];

		StrPrintF(line, "mail to %s@mobitex.local, %u bytes", man, n);
		Say(line);
	}
	mailFound = false;
	ok = MailRequest(cml, n, payload);	/* the reply may already carry it back */
	Result("mail sent", ok);
	if (!ok)
		return false;
	for (tries = 0; tries < 3 && !mailFound; tries++) {
		Say("checking mail");
		MailRequest(NULL, 0, payload);
	}
	return Result("mail back", mailFound);
}

/* ---- All ---- */

static void TestAll(void)
{
	static const Char *names[] = { "TCP 10/8", "TCP host", "UDP host", "ping 10/8", "ping host", "CTP", "Web", "Mail" };
	Boolean r[8];
	Char line[48];
	UInt16 port = (UInt16)StrAToI(FieldText(PortField));
	const Char *host = FieldText(HostField);
	Int16 i, pass = 0;

	if (!NetUp())
		return;
	TestInfo();
	r[0] = TestTcp(TUN_HOST, port);
	r[1] = TestTcp(host, port);
	r[2] = TestUdp(host, port);
	r[3] = TestPing(TUN_HOST);
	r[4] = TestPing(host);
	r[5] = TestCtp();
	r[6] = TestWeb();
	r[7] = TestMail();
	Say("---- summary ----");
	for (i = 0; i < 8; i++) {
		StrPrintF(line, "%s: %s", names[i], r[i] ? "OK" : "FAILED");
		Say(line);
		pass += r[i];
	}
	StrPrintF(line, "%d of 8 passed", pass);
	Say(line);
}

/* ---- the form ---- */

static Boolean MainHandler(EventType *e)
{
	UInt16 port;
	const Char *host;

	switch (e->eType) {
	case ctlSelectEvent:
		port = (UInt16)StrAToI(FieldText(PortField));
		host = FieldText(HostField);
		switch (e->data.ctlSelect.controlID) {
		case TcpButton:  TestTcp(host, port); return true;
		case UdpButton:  TestUdp(host, port); return true;
		case PingButton: TestPing(host); return true;
		case CtpButton:  TestCtp(); return true;
		case WebButton:  TestWebManual(); return true;
		case MailButton: TestMail(); return true;
		case InfoButton: TestInfo(); return true;
		case AllButton:  TestAll(); return true;
		case ClearButton: out[0] = 0; Show(); return true;
		}
		break;
	case sclRepeatEvent:
		FldScrollField(OutField_(),
			       e->data.sclRepeat.newValue > e->data.sclRepeat.value
			       ? e->data.sclRepeat.newValue - e->data.sclRepeat.value
			       : e->data.sclRepeat.value - e->data.sclRepeat.newValue,
			       e->data.sclRepeat.newValue > e->data.sclRepeat.value ? winDown : winUp);
		return false;
	case nilEvent:
		if (inetOpen)
			INetLibWiCmd(inetRef, wiCmdDraw, 0, 0);
		return false;
	default:
		break;
	}
	return false;
}

UInt32 PilotMain(UInt16 cmd, MemPtr pbp, UInt16 flags)
{
	EventType e;
	Err err;
	FormType *frm;

	(void)pbp;
	(void)flags;
	if (cmd != sysAppLaunchCmdNormalLaunch)
		return 0;
	out[0] = 0;
	rnd = TimGetTicks();
	frm = FrmInitForm(MainForm);
	FrmSetActiveForm(frm);
	FrmSetEventHandler(frm, MainHandler);
	SetField(HostField, "172.31.255.254");
	SetField(PortField, "7007");
	SetField(UrlField, "http://test.mobitex/");
	FrmDrawForm(frm);
	Say("MbxTest: every way to use the radio. All runs everything.");
	do {
		EvtGetEvent(&e, inetOpen ? SysTicksPerSecond() : evtWaitForever);
		if (SysHandleEvent(&e))
			continue;
		if (MenuHandleEvent(NULL, &e, &err))
			continue;
		FrmDispatchEvent(&e);
	} while (e.eType != appStopEvent);
	if (inetOpen)
		INetLibClose(inetRef, inetH);
	if (netOpen) {
		if (holdSock >= 0)
			NetLibSocketClose(netRef, holdSock, 0, &err);
		NetLibClose(netRef, false);
	}
	FrmCloseAllForms();
	return 0;
}
