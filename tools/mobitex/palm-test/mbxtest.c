/* MbxTest: a Palm OS test client for the osmocom Mobitex base.
 *
 * Opens the Net Library on the handheld's default (on a Palm VII/VIIx: the
 * Mobitex radio) configuration and tries plain sockets, which no ROM
 * application uses: a TCP connection, a UDP datagram, an ICMP echo (raw
 * socket). Each sends a short text and shows what comes back.
 *
 * Build: make (prc-tools-remix with the Palm OS 3.5 SDK).
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <PalmOS.h>
#include <NetMgr.h>
#include "mbxtest.h"

#define TIMEOUT_S	90

static UInt16 netRef;
static Boolean netOpen;
static NetSocketRef holdSock = -1;
static Char out[1024];

static void Show(void)
{
	FormType *frm = FrmGetActiveForm();
	FieldType *fld = FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, OutField));
	ScrollBarType *bar = FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, OutScroll));
	UInt16 pos, text, field;

	FldSetTextPtr(fld, out);
	FldRecalculateField(fld, true);
	FldDrawField(fld);
	FldGetScrollValues(fld, &pos, &text, &field);
	if (text > field)
		FldScrollField(fld, text - field, winDown);
	FldGetScrollValues(fld, &pos, &text, &field);
	SclSetScrollBar(bar, pos, 0, text > field ? text - field : 0, field);
}

static void Say(const Char *s)
{
	UInt16 n = StrLen(out), m = StrLen(s);

	if (n + m + 2 > sizeof(out)) {
		/* keep the newer half */
		UInt16 cut = n / 2;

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

static const Char *FieldText(UInt16 id)
{
	FormType *frm = FrmGetActiveForm();
	FieldType *fld = FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, id));
	Char *t = FldGetTextPtr(fld);

	return t ? t : "";
}

static Boolean NetUp(void)
{
	Err err;
	UInt16 ifErr = 0;

	if (netOpen)
		return true;
	err = SysLibFind("Net.lib", &netRef);
	if (err) {
		SayErr("Net.lib", err);
		return false;
	}
	Say("opening the network...");
	err = NetLibOpen(netRef, &ifErr);
	if (err == netErrAlreadyOpen)
		err = 0;
	if (err || ifErr) {
		SayErr("NetLibOpen", err ? err : ifErr);
		if (!err)
			NetLibClose(netRef, true);
		return false;
	}
	netOpen = true;
	/* hold one socket open for as long as the application runs: test whether the Mobitex
	 * interface stays up (no INACTIVE) while a socket is open */
	{
		Err e2;

		holdSock = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeDatagram, netSocketProtoIPUDP,
					    SysTicksPerSecond() * 10, &e2);
		Say(holdSock >= 0 ? "holding a socket open" : "no socket to hold");
	}
	return true;
}

static Boolean Address(NetSocketAddrINType *a, Boolean port)
{
	Char line[64];

	MemSet(a, sizeof(*a), 0);
	a->family = netSocketAddrINET;
	a->addr = NetLibAddrAToIN(netRef, (Char *)FieldText(HostField));
	a->port = (UInt16)StrAToI(FieldText(PortField));
	if (a->addr == (NetIPAddr)-1 || !a->addr) {
		Say("host: give an IP address");
		return false;
	}
	if (port)
		StrPrintF(line, "to %s port %u", FieldText(HostField), a->port);
	else
		StrPrintF(line, "to %s", FieldText(HostField));
	Say(line);
	return true;
}

static void ShowData(const Char *what, UInt8 *buf, Int16 n)
{
	Char line[80];
	Int16 i;

	StrPrintF(line, "%s: %d bytes", what, n);
	Say(line);
	for (i = 0; i < n && i < 60; i++)
		line[i] = (buf[i] >= 32 && buf[i] < 127) ? buf[i] : '.';
	line[i] = 0;
	Say(line);
}

static void TestTcp(void)
{
	NetSocketAddrINType a;
	NetSocketRef s;
	Err err;
	UInt8 buf[256];
	Int16 n;
	Int32 t = SysTicksPerSecond() * TIMEOUT_S;
	static Char msg[] = "hello over TCP from MbxTest\r\n";

	if (!NetUp() || !Address(&a, true))
		return;
	s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeStream, netSocketProtoIPTCP, t, &err);
	if (s < 0) {
		SayErr("TCP socket", err);
		return;
	}
	Say("TCP: connecting...");
	if (NetLibSocketConnect(netRef, s, (NetSocketAddrType *)&a, sizeof(a), t, &err) < 0) {
		SayErr("TCP connect", err);
		goto done;
	}
	Say("TCP: connected, sending");
	if (NetLibSend(netRef, s, msg, StrLen(msg), 0, NULL, 0, t, &err) < 0) {
		SayErr("TCP send", err);
		goto done;
	}
	n = NetLibReceive(netRef, s, buf, sizeof(buf), 0, NULL, NULL, t, &err);
	if (n < 0)
		SayErr("TCP receive", err);
	else
		ShowData("TCP reply", buf, n);
done:
	NetLibSocketClose(netRef, s, t, &err);
	Say("TCP: closed");
}

static void TestUdp(void)
{
	NetSocketAddrINType a, from;
	NetSocketRef s;
	Err err;
	UInt8 buf[256];
	Int16 n;
	UInt16 fromLen = sizeof(from);
	Int32 t = SysTicksPerSecond() * TIMEOUT_S;
	static Char msg[] = "hello over UDP from MbxTest";

	if (!NetUp() || !Address(&a, true))
		return;
	s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeDatagram, netSocketProtoIPUDP, t, &err);
	if (s < 0) {
		SayErr("UDP socket", err);
		return;
	}
	/* without a bind NetLib sends from port 0, which no host can answer */
	MemSet(&from, sizeof(from), 0);
	from.family = netSocketAddrINET;
	from.port = 4000 + (UInt16)(TimGetTicks() % 1000);
	if (NetLibSocketBind(netRef, s, (NetSocketAddrType *)&from, sizeof(from), t, &err) < 0) {
		SayErr("UDP bind", err);
		goto done;
	}
	if (NetLibSend(netRef, s, msg, StrLen(msg), 0, &a, sizeof(a), t, &err) < 0) {
		SayErr("UDP send", err);
		goto done;
	}
	Say("UDP: sent, waiting");
	n = NetLibReceive(netRef, s, buf, sizeof(buf), 0, &from, &fromLen, t, &err);
	if (n < 0)
		SayErr("UDP receive", err);
	else
		ShowData("UDP reply", buf, n);
done:
	NetLibSocketClose(netRef, s, t, &err);
}

static UInt16 Checksum(UInt8 *p, Int16 len)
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

/* ICMP echo through a raw IP socket: NetLib takes only TCP, UDP or IPRAW as the
 * protocol of an INET raw socket, and the sender builds the whole IP header. */
static void TestPing(void)
{
	NetSocketAddrINType a, from;
	NetSocketRef s;
	Err err;
	UInt8 pkt[20 + 40], buf[256];
	Int16 n, i, tries;
	UInt16 c, fromLen, len = sizeof(UInt32);
	UInt32 me = 0;
	Int32 t = SysTicksPerSecond() * TIMEOUT_S;
	Char line[64];

	if (!NetUp() || !Address(&a, false))
		return;
	a.port = 0;
	err = NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, netIFSettingActualIPAddr, &me, &len);
	if (err) {
		SayErr("own IP", err);
		return;
	}
	s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeRaw, netSocketProtoIPRAW, t, &err);
	if (s < 0) {
		SayErr("raw socket", err);
		return;
	}
	/* an INET raw socket is bound to an IP address (Palm OS Reference, NetLibSocketOpen):
	 * packets for that address come to it */
	MemSet(&from, sizeof(from), 0);
	from.family = netSocketAddrINET;
	from.addr = me;
	if (NetLibSocketBind(netRef, s, (NetSocketAddrType *)&from, sizeof(from), t, &err) < 0) {
		SayErr("raw bind", err);
		goto done;
	}
	MemSet(pkt, sizeof(pkt), 0);
	pkt[0] = 0x45;
	pkt[3] = sizeof(pkt);
	pkt[8] = 64;			/* TTL */
	pkt[9] = 1;			/* ICMP */
	MemMove(pkt + 12, &me, 4);
	MemMove(pkt + 16, &a.addr, 4);
	c = Checksum(pkt, 20);
	pkt[10] = c >> 8;
	pkt[11] = c;
	pkt[20] = 8;			/* echo request */
	pkt[24] = 0x4D; pkt[25] = 0x42;	/* id 'MB' */
	pkt[27] = 1;			/* sequence 1 */
	for (i = 28; i < (Int16)sizeof(pkt); i++)
		pkt[i] = 'a' + (i - 28) % 26;
	c = Checksum(pkt + 20, sizeof(pkt) - 20);
	pkt[22] = c >> 8;
	pkt[23] = c;
	{
		/* as the Diagnostics System Test does */
		UInt8 one = 1;

		NetLibSocketOptionSet(netRef, s, netSocketOptLevelSocket, netSocketOptSockRequireErrClear, &one, sizeof(one), t, &err);
	}
	/* a raw socket takes the address from the IP header */
	n = NetLibSend(netRef, s, pkt, sizeof(pkt), 0, NULL, 0, t, &err);
	StrPrintF(line, "ping from %d.%d.%d.%d: send %d", pkt[12], pkt[13], pkt[14], pkt[15], n);
	Say(line);
	if (n < 0) {
		SayErr("ping send", err);
		goto done;
	}
	Say("ping: sent, waiting");
	for (tries = 0; tries < 4; tries++) {
		fromLen = sizeof(from);
		n = NetLibReceive(netRef, s, buf, sizeof(buf), 0, &from, &fromLen, t, &err);
		if (n < 0) {
			SayErr("ping receive", err);
			goto done;
		}
		i = (n >= 20 && (buf[0] >> 4) == 4) ? (buf[0] & 0x0F) * 4 : 0;
		StrPrintF(line, "got %d bytes: protocol %d, ICMP type %d", n, i ? buf[9] : -1, n > i ? buf[i] : -1);
		Say(line);
		if (i && buf[9] == 1 && n > i && buf[i] == 0) {
			Say("ping: echo reply");
			break;
		}
	}
done:
	NetLibSocketClose(netRef, s, t, &err);
}

/* CTP's test commands to the proxy (10.1.134.165, UDP 5002): Echo "Hello",
 * MsgGen 10 bytes, Discard 3 bytes. Each request is one RMP datagram (last,
 * seq 0) with the CTP head (version 0, command, 0, not encrypted). */
static void TestCtp(void)
{
	static UInt8 echo[] = { 0x80, 0x48, 0xA8, 0x48, 0x65, 0x6C, 0x6C, 0x6F };
	static UInt8 msggen[] = { 0x80, 0x4C, 0xC5, 0x00 };
	static UInt8 discard[] = { 0x80, 0x50, 0x98, 0x00, 0x00, 0x00 };
	static UInt8 *req[3] = { echo, msggen, discard };
	static UInt16 len[3] = { sizeof(echo), sizeof(msggen), sizeof(discard) };
	static const Char *name[3] = { "echo", "msggen", "discard" };
	NetSocketAddrINType a, from;
	NetSocketRef s;
	Err err;
	UInt8 buf[256];
	Int16 n, i, k;
	UInt16 fromLen;
	Int32 t = SysTicksPerSecond() * TIMEOUT_S;
	Char line[80];

	if (!NetUp())
		return;
	for (i = 0; i < 3; i++) {
		s = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeDatagram, netSocketProtoIPUDP, t, &err);
		if (s < 0) {
			SayErr("CTP socket", err);
			return;
		}
		MemSet(&from, sizeof(from), 0);
		from.family = netSocketAddrINET;
		from.port = 5100 + i * 10 + (UInt16)(TimGetTicks() % 10);
		NetLibSocketBind(netRef, s, (NetSocketAddrType *)&from, sizeof(from), t, &err);
		MemSet(&a, sizeof(a), 0);
		a.family = netSocketAddrINET;
		a.addr = NetLibAddrAToIN(netRef, "10.1.134.165");
		a.port = 5002;
		if (NetLibSend(netRef, s, req[i], len[i], 0, &a, sizeof(a), t, &err) < 0) {
			SayErr(name[i], err);
		} else {
			fromLen = sizeof(from);
			n = NetLibReceive(netRef, s, buf, sizeof(buf), 0, &from, &fromLen, t, &err);
			if (n < 0) {
				SayErr(name[i], err);
			} else {
				StrPrintF(line, "%s: %d bytes:", name[i], n);
				for (k = 0; k < n && k < 14; k++)
					StrPrintF(line + StrLen(line), " %x", buf[k]);
				Say(line);
			}
		}
		NetLibSocketClose(netRef, s, t, &err);
	}
}

/* The Mobitex interface's inactivity timeout (seconds before NetLib brings it
 * down, 0 = none): show it, then set it to none. */
static void TestIdle(void)
{
	UInt16 v = 0, len = sizeof(v), nv = 0;
	UInt32 cw = 0;
	UInt16 cwlen = sizeof(cw);
	Err err;
	Char line[64];

	if (!NetUp())
		return;
	err = NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, netIFSettingInactivityTimeout, &v, &len);
	if (err) {
		SayErr("idle get", err);
		return;
	}
	err = NetLibSettingGet(netRef, netSettingCloseWaitTime, &cw, &cwlen);
	StrPrintF(line, "idle timeout %u s, close-wait %lu ms", v, err ? 0 : cw);
	Say(line);
	err = NetLibIFSettingSet(netRef, netIFCreatorRAM, 0, netIFSettingInactivityTimeout, &nv, sizeof(nv));
	if (err)
		SayErr("idle set", err);
	else
		Say("idle timeout now 0 (none)");
}

static Boolean MainHandler(EventType *e)
{
	FormType *frm;

	switch (e->eType) {
	case frmOpenEvent:
		frm = FrmGetActiveForm();
		FrmDrawForm(frm);
		Say("MbxTest: plain sockets over the radio");
		return true;
	case ctlSelectEvent:
		switch (e->data.ctlSelect.controlID) {
		case TcpButton:  TestTcp();  return true;
		case UdpButton:  TestUdp();  return true;
		case PingButton: TestPing(); return true;
		case IdleButton: TestIdle(); return true;
		case CtpButton: TestCtp(); return true;
		case ClearButton: out[0] = 0; Show(); return true;
		}
		break;
	case sclRepeatEvent:
		frm = FrmGetActiveForm();
		FldScrollField(FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, OutField)),
			       e->data.sclRepeat.newValue > e->data.sclRepeat.value
			       ? e->data.sclRepeat.newValue - e->data.sclRepeat.value
			       : e->data.sclRepeat.value - e->data.sclRepeat.newValue,
			       e->data.sclRepeat.newValue > e->data.sclRepeat.value ? winDown : winUp);
		return false;
	default:
		break;
	}
	return false;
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
	frm = FrmInitForm(MainForm);
	FrmSetActiveForm(frm);
	FrmSetEventHandler(frm, MainHandler);
	SetField(HostField, "172.31.255.254");
	SetField(PortField, "7007");
	FrmDrawForm(frm);
	Say("MbxTest: plain sockets over the radio");
	do {
		EvtGetEvent(&e, evtWaitForever);
		if (SysHandleEvent(&e))
			continue;
		if (MenuHandleEvent(NULL, &e, &err))
			continue;
		FrmDispatchEvent(&e);
	} while (e.eType != appStopEvent);
	if (netOpen) {
		Err e2;

		if (holdSock >= 0)
			NetLibSocketClose(netRef, holdSock, 0, &e2);
		NetLibClose(netRef, false);
	}
	FrmCloseAllForms();
	return 0;
}
