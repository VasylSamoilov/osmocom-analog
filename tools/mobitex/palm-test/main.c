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
 *   Mail  INetLib's mail socket: a message to the handheld itself, back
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

#include "app.h"

#define ALL_TESTS	8

static void TestAll(void)
{
	static const Char *names[ALL_TESTS] = { "TCP 10/8", "TCP host", "UDP host", "ping 10/8", "ping host", "CTP",
						"Web", "Mail" };
	Boolean r[ALL_TESTS];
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
	for (i = 0; i < ALL_TESTS; i++) {
		StrPrintF(line, "%s: %s", names[i], r[i] ? "OK" : "FAILED");
		Say(line);
		pass += r[i];
	}
	StrPrintF(line, "%d of 8 passed", pass);
	Say(line);
}

static Boolean Button(UInt16 id)
{
	UInt16 port = (UInt16)StrAToI(FieldText(PortField));
	const Char *host = FieldText(HostField);

	switch (id) {
	case TcpButton:
		TestTcp(host, port);
		return true;
	case UdpButton:
		TestUdp(host, port);
		return true;
	case PingButton:
		TestPing(host);
		return true;
	case CtpButton:
		TestCtp();
		return true;
	case WebButton:
		TestWebManual();
		return true;
	case MailButton:
		TestMail();
		return true;
	case InfoButton:
		TestInfo();
		return true;
	case AllButton:
		TestAll();
		return true;
	case ClearButton:
		out[0] = 0;
		Show();
		return true;
	}
	return false;
}

static void Scroll(const EventType *e)
{
	Int16 from = e->data.sclRepeat.value, to = e->data.sclRepeat.newValue;

	FldScrollField(OutFieldPtr(), to > from ? to - from : from - to, to > from ? winDown : winUp);
}

static Boolean MainHandler(EventType *e)
{
	switch (e->eType) {
	case ctlSelectEvent:
		return Button(e->data.ctlSelect.controlID);
	case sclRepeatEvent:
		Scroll(e);
		return false;
	case nilEvent:
		if (inetOpen)
			INetLibWiCmd(inetRef, wiCmdDraw, 0, 0);
		return false;
	default:
		return false;
	}
}

static void Close(void)
{
	Err err;

	if (inetOpen)
		INetLibClose(inetRef, inetH);
	if (netOpen) {
		if (holdSock >= 0)
			NetLibSocketClose(netRef, holdSock, 0, &err);
		NetLibClose(netRef, false);
	}
	FrmCloseAllForms();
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
	Close();
	return 0;
}
