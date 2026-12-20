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
 *   Idle  (menu, remote) the network open for a while: every minute one ping
 *         to the Host, one UDP echo to the Host and the radio counters
 * While it runs it holds one UDP socket open: the Palm keeps its radio up while
 * a socket is open. With Remote on (from the start, menu), a PC on the cradle serial port can
 * start the tests and receives the output (remote.c).
 *
 * Build: make (prc-tools-remix with the Palm OS 3.5 SDK). Host side:
 * echo-server.py, mbxremote.py. See README.md.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

#define ALL_TESTS	8

/* Tests by index: All's tests 0 to ALL_TESTS - 1, then these */
#define TEST_INFO	ALL_TESTS
#define TEST_ALL	(ALL_TESTS + 1)
#define TEST_IDLE	(ALL_TESTS + 2)
#define REMOTE_TESTS	(ALL_TESTS + 3)	/* the tests a remote RUN can name */
#define TEST_WEB_FORM	REMOTE_TESTS	/* the Web button: the URL field and the check boxes */
#define IDLE_SNAP_S	60		/* the Idle test's time between counter snapshots */

/* Each test's name in the output and in its memo, and as a remote RUN names it */
static const Char *testNames[REMOTE_TESTS] = { "TCP 10/8", "TCP host", "UDP host", "ping 10/8", "ping host", "CTP",
						"Web", "Mail", "Info", "All", "Idle" };
static const Char *remoteNames[REMOTE_TESTS] = { "TCP10", "TCP", "UDP", "PING10", "PING", "CTP", "WEB", "MAIL",
						 "INFO", "ALL", "IDLE" };

UInt32 idleSeconds = IDLE_DEFAULT_S;	/* the next Idle test's length */

/* The test a remote RUN names, by its index; -1 for an unknown name */
Int16 TestIndex(const Char *name)
{
	Int16 i;

	for (i = 0; i < REMOTE_TESTS; i++)
		if (!StrCaselessCompare(name, remoteNames[i]))
			return i;
	return -1;
}

/* Whether a remote RUN of the test takes a number of seconds after its name */
Boolean TestTakesSeconds(Int16 test)
{
	return test == TEST_IDLE;
}

/* The remote name of test i; NULL past the last */
const Char *TestRemoteName(Int16 i)
{
	return i >= 0 && i < REMOTE_TESTS ? remoteNames[i] : NULL;
}

/* A test's result */
#define RESULT_FAILED	0
#define RESULT_OK	1
#define RESULT_NA	2	/* the handheld cannot reach that address */

static const Char *resultNames[] = { "FAILED", "OK", "n/a" };

static Boolean AllTestRun(Int16 i, const Char *host, UInt16 port)
{
	switch (i) {
	case 0:
		return TestTcp(TUN_HOST, port);
	case 1:
		return TestTcp(host, port);
	case 2:
		return TestUdp(host, port);
	case 3:
		return TestPing(TUN_HOST);
	case 4:
		return TestPing(host);
	case 5:
		return TestCtp();
	case 6:
		return TestWeb();
	default:
		return TestMail();
	}
}

/* Test i; a test to the host at an address the handheld does not route is not run */
static Int16 AllTest(Int16 i, const Char *host, UInt16 port)
{
	Char line[LINE_MAX];

	if ((i == 1 || i == 2 || i == 4) && !HostRouted(host)) {
		StrPrintF(line, "%s: n/a, no route outside 10/8", testNames[i]);
		Say(line);
		return RESULT_NA;
	}
	return AllTestRun(i, host, port) ? RESULT_OK : RESULT_FAILED;
}

/* All tests in turn; a stop ends the run after the test that runs, the summary shows those that ran.
 * Returns how many passed, *ran how many ran and applied (not n/a). */
static Int16 TestAll(Int16 *ran)
{
	Int16 r[ALL_TESTS];
	Char line[LINE_MAX + RADIO_WHY_MAX];
	UInt16 port = (UInt16)StrAToI(FieldText(PortField));
	const Char *host = FieldText(HostField);
	Int16 i, pass = 0, na = 0;

	*ran = 0;
	if (!NetUp())
		return 0;
	TestInfo();
	while (*ran < ALL_TESTS && UserEvents()) {
		if (*ran == 0 || RadioCheck()) {
			r[*ran] = AllTest(*ran, host, port);
		} else {
			StrPrintF(line, "%s: radio unavailable: %s", testNames[*ran], radioWhy);
			Say(line);
			r[*ran] = RESULT_FAILED;
		}
		CtrSnap(testNames[*ran]);
		(*ran)++;
	}
	Say("---- summary ----");
	for (i = 0; i < *ran; i++) {
		StrPrintF(line, "%s: %s", testNames[i], resultNames[r[i]]);
		Say(line);
		pass += r[i] == RESULT_OK;
		na += r[i] == RESULT_NA;
	}
	StrPrintF(line, "%d of %d passed", pass, *ran - na);
	Say(line);
	if (*ran < ALL_TESTS) {
		StrPrintF(line, "stopped: %d of %d tests ran", *ran, ALL_TESTS);
		Say(line);
	}
	*ran -= na;
	CtrRunEnd();
	return pass;
}

/* The network stays open for secs seconds; every IDLE_SNAP_S seconds one ping to the Host, one UDP echo
 * to the Host at the Port and a counter snapshot, nothing else is sent; the
 * Palm does not switch itself off meanwhile */
static void TestIdle(UInt32 secs)
{
	Int32 tps = SysTicksPerSecond(), wait;
	UInt32 now, end, next;
	UInt16 pings = 0;
	const Char *host = FieldText(HostField);
	UInt16 port = (UInt16)StrAToI(FieldText(PortField));
	Char line[LINE_MAX + RADIO_WHY_MAX];

	StrPrintF(line, "idle %lu s, ping, UDP and counters every %d s", secs, IDLE_SNAP_S);
	Say(line);
	now = TimGetTicks();
	end = now + secs * tps;
	next = now + IDLE_SNAP_S * tps;
	while ((Int32)(end - now) > 0) {
		EvtResetAutoOffTimer();
		wait = (Int32)(next - end) < 0 ? (Int32)(next - now) : (Int32)(end - now);
		if (!Pause(wait))
			return;
		now = TimGetTicks();
		if ((Int32)(now - next) >= 0 && (Int32)(end - now) > 0) {
			++pings;
			if (RadioCheck()) {
				IdlePing(host, pings);
				if (stopped)
					return;
				IdleUdp(host, port, pings);
				if (stopped)
					return;
			} else {
				StrPrintF(line, "idle %u: radio unavailable: %s", pings, radioWhy);
				Say(line);
			}
			CtrSnap("idle");
			next += IDLE_SNAP_S * tps;
			now = TimGetTicks();
			if ((Int32)(now - next) >= 0)
				next = now + IDLE_SNAP_S * tps;
		}
	}
}

/* One test run, named name in its memo and to the PC */
static void Run(const Char *name, Int16 test)
{
	UInt16 port = (UInt16)StrAToI(FieldText(PortField));
	const Char *host = FieldText(HostField);
	Int16 pass = 0, ran = 1;
	Boolean ready;
	Char line[LINE_MAX];

	RunStart(name);
	if (NetUp()) {
		ready = RadioCheck();
		CtrRunStart();
		if (!ready && test != TEST_INFO && test != TEST_IDLE) {
			StrPrintF(line, "radio unavailable: %s", radioWhy);
			Say(line);
			if (test == TEST_WEB_FORM)
				ran = NO_VERDICT;
			test = -1;
		}
		switch (test) {
		case -1:
			break;
		case TEST_INFO:
			TestInfo();
			ran = NO_VERDICT;
			break;
		case TEST_WEB_FORM:
			TestWebManual();
			ran = NO_VERDICT;
			break;
		case TEST_ALL:
			pass = TestAll(&ran);
			break;
		case TEST_IDLE:
			TestIdle(idleSeconds);
			ran = NO_VERDICT;
			break;
		default:
			pass = AllTest(test, host, port);
			if (pass == RESULT_NA) {
				pass = 0;
				ran = NO_VERDICT;
			}
			break;
		}
		CtrRunEnd();
	}
	RunEnd();
	RemoteEnd(name, pass, ran);
}

static Boolean Button(UInt16 id)
{
	switch (id) {
	case TcpButton:
		Run("TCP", 1);
		return true;
	case UdpButton:
		Run("UDP", 2);
		return true;
	case PingButton:
		Run("Ping", 4);
		return true;
	case CtpButton:
		Run("CTP", 5);
		return true;
	case WebButton:
		Run("Web", TEST_WEB_FORM);
		return true;
	case MailButton:
		Run("Mail", 7);
		return true;
	case InfoButton:
		Run("Info", TEST_INFO);
		return true;
	case AllButton:
		Run("All", TEST_ALL);
		return true;
	case ClearButton:
		LogClear();
		return true;
	}
	return false;
}

/* The PC's commands; a RUN starts here, outside any other test */
static void RemoteIdle(void)
{
	Int16 test;

	RemotePoll();
	test = RemoteTakeRun();
	if (test >= 0)
		Run(testNames[test], test);
}

/* The up and down buttons scroll the output a page */
static Boolean PageKey(const EventType *e)
{
	UInt16 lines = FldGetVisibleLines(OutFieldPtr());

	if (e->data.keyDown.chr == vchrPageUp)
		ScrollOut(lines, winUp);
	else if (e->data.keyDown.chr == vchrPageDown)
		ScrollOut(lines, winDown);
	else
		return false;
	return true;
}

static void Scroll(const EventType *e)
{
	Int16 from = e->data.sclRepeat.value, to = e->data.sclRepeat.newValue;

	ScrollOut(to > from ? to - from : from - to, to > from ? winDown : winUp);
}

static UInt32 barsDrawn;	/* when the signal bars were last drawn (ticks) */

static Boolean MainHandler(EventType *e)
{
	switch (e->eType) {
	case ctlSelectEvent:
		return Button(e->data.ctlSelect.controlID);
	case menuEvent:
		if (e->data.menu.itemID == RemoteOnItem || e->data.menu.itemID == RemoteOffItem) {
			RemoteSet(e->data.menu.itemID == RemoteOnItem);
			return true;
		}
		if (e->data.menu.itemID == StatusItem) {
			if (!SayStatus())
				Say("status: the network is not open (run a test first)");
			return true;
		}
		if (e->data.menu.itemID == IdleItem) {
			if (!Running()) {
				idleSeconds = IDLE_DEFAULT_S;
				Run(testNames[TEST_IDLE], TEST_IDLE);
			}
			return true;
		}
		return false;
	case sclRepeatEvent:
		Scroll(e);
		return false;
	case keyDownEvent:
		return PageKey(e);
	case nilEvent:
		if (inetOpen && TimGetTicks() - barsDrawn >= SysTicksPerSecond()) {
			INetLibWiCmd(inetRef, wiCmdDraw, 0, 0);
			barsDrawn = TimGetTicks();
		}
		return false;
	default:
		return false;
	}
}

/* How long the event loop waits for an event: the port is read and the signal bars drawn between */
static Int32 EventWait(void)
{
	if (remoteOn)
		return REMOTE_POLL_TICKS;
	return inetOpen ? SysTicksPerSecond() : evtWaitForever;
}

static void Close(void)
{
	Err err;

	RemoteClose();
	if (inetOpen)
		INetLibClose(inetRef, inetH);
	if (netOpen) {
		if (holdSock >= 0)
			NetLibSocketClose(netRef, holdSock, 0, &err);
		NetLibClose(netRef, false);
	}
	LogClose();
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
	if (!LogOpen())
		return memErrNotEnoughSpace;
	rnd = TimGetTicks();
	frm = FrmInitForm(MainForm);
	FrmSetActiveForm(frm);
	FrmSetEventHandler(frm, MainHandler);
	SetField(HostField, "172.31.255.254");
	SetField(PortField, "7007");
	SetField(UrlField, "http://test.mobitex/");
	FrmDrawForm(frm);
	Say("MbxTest: every way to use the radio. All runs everything.");
	RemoteSet(true);
	do {
		EvtGetEvent(&e, EventWait());
		if (!SysHandleEvent(&e) && !MenuHandleEvent(NULL, &e, &err))
			FrmDispatchEvent(&e);
		if (e.eType != appStopEvent)
			RemoteIdle();
	} while (e.eType != appStopEvent);
	Close();
	return 0;
}
