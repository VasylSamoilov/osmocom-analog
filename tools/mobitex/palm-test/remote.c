/* MbxTest: remote control and telemetry over the cradle serial port.
 *
 * The PC sends one command a line (CR, LF or both end it, upper or lower case):
 *   PING            answered with OK
 *   RUN <test>      starts a test run: TCP10, TCP, UDP, PING10, PING, CTP, WEB, MAIL (All's tests), INFO, ALL,
 *                   IDLE [<seconds>] (default IDLE_DEFAULT_S)
 *   STOP            stops the running test, as the Stop button does
 *   CTR             a snapshot of the radio counters (the network must be open)
 *   STATUS          the transmitter charge state and battery voltages; the radio's state, signal, base,
 *                   radio ID, interface and power-up settings and counters (network open)
 * Every line MbxTest sends starts with a tag and TimGetTicks() (100 a second):
 *   HELLO <ticks> MbxTest remote        the port was opened
 *   OK <ticks> <command>                the command was taken
 *   ERR <ticks> <command>: <reason>     it was not
 *   RUN <ticks> <test>                  a test run starts (from the PC or from a button)
 *   L <ticks> <text>                    a line of the output, as it is written
 *   END <ticks> <test> <verdict> <passed>/<ran>   the run ended: PASS, FAIL, STOPPED or DONE (no check)
 *   BYE <ticks>                         the port closes
 * The port is the old Serial Manager's port 0 (the cradle) at 57600 bit/s, 8N1, no flow control, so
 * that a send never waits for a PC. The old Serial Manager's calls work on Palm OS 3.2 and later.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"
#include <SerialMgrOld.h>

#define REMOTE_BAUD	57600
#define REMOTE_PORT	0		/* the old Serial Manager's first port: the cradle */
#define CMD_MAX		40		/* the longest command line */
#define RX_CHUNK	32		/* bytes read from the port at a time */
#define TEXT_CHUNK	64		/* bytes of a log line sent at a time */
#define TAG_MAX		24		/* a tag and its ticks */

Boolean remoteOn;
static UInt16 serRef;
static Char cmd[CMD_MAX + 1];
static UInt16 cmdLen;
static Boolean cmdTooLong;	/* the line being received is longer than CMD_MAX: it is dropped */
static Int16 pendingRun = -1;	/* the test a RUN asked for, not started yet */

static void Send(const void *p, UInt16 n)
{
	Err err;

	if (n && SerSend(serRef, (void *)p, n, &err) != n)
		SerClearErr(serRef);
}

/* "<tag> <ticks>" and, when text is given, " <text>", then CR LF; unprintable characters as '.' */
static void SendLine(const Char *tag, const Char *text)
{
	Char head[TAG_MAX], chunk[TEXT_CHUNK];
	UInt16 k;

	if (!remoteOn)
		return;
	StrPrintF(head, "%s %lu", tag, TimGetTicks());
	Send(head, StrLen(head));
	if (text) {
		Send(" ", 1);
		while (*text) {
			for (k = 0; k < TEXT_CHUNK && text[k]; k++)
				chunk[k] = (text[k] >= ' ' && text[k] < 0x7F) ? text[k] : '.';
			Send(chunk, k);
			text += k;
		}
	}
	Send("\r\n", 2);
}

/* A line of the output, as Say writes it */
void RemoteLine(const Char *s)
{
	SendLine("L", s);
}

void RemoteRunStart(const Char *name)
{
	SendLine("RUN", name);
}

/* The end of a run: pass of ran checks passed; ran NO_VERDICT for a run without a check */
void RemoteEnd(const Char *name, Int16 pass, Int16 ran)
{
	Char line[LINE_MAX];
	const Char *verdict;

	if (stopped)
		verdict = "STOPPED";
	else if (ran == NO_VERDICT)
		verdict = "DONE";
	else if (ran > 0 && pass == ran)
		verdict = "PASS";
	else
		verdict = "FAIL";
	StrPrintF(line, "%s %s %d/%d", name, verdict, pass, ran == NO_VERDICT ? 0 : ran);
	SendLine("END", line);
}

static void Answer(Boolean ok, const Char *reason)
{
	Char line[CMD_MAX + LINE_MAX];

	if (ok) {
		SendLine("OK", cmd);
		return;
	}
	StrPrintF(line, "%s: %s", cmd, reason);
	SendLine("ERR", line);
}

/* RUN <test>, for IDLE also RUN IDLE <seconds> */
static void RunCommand(const Char *arg)
{
	Char list[LINE_MAX], name[CMD_MAX + 1];
	const Char *t, *secs;
	Int16 test, i;
	Int32 n = IDLE_DEFAULT_S;

	for (i = 0; arg[i] && arg[i] != ' '; i++)
		name[i] = arg[i];
	name[i] = 0;
	for (secs = arg + i; *secs == ' '; secs++)
		;
	test = TestIndex(name);
	if (test >= 0 && *secs) {
		n = StrAToI(secs);
		for (t = secs; *t >= '0' && *t <= '9'; t++)
			;
		if (!TestTakesSeconds(test)) {
			Answer(false, "this test takes no argument");
			return;
		}
		if (*t || n < 1 || n > IDLE_MAX_S) {
			StrPrintF(list, "seconds: 1 to %ld", IDLE_MAX_S);
			Answer(false, list);
			return;
		}
	}
	if (test < 0) {
		StrCopy(list, "tests:");
		for (i = 0; (t = TestRemoteName(i)) != NULL; i++) {
			StrCat(list, " ");
			StrCat(list, t);
		}
		Answer(false, list);
	} else if (Running() || pendingRun >= 0) {
		Answer(false, "a test runs");
	} else {
		if (TestTakesSeconds(test))
			idleSeconds = n;
		pendingRun = test;
		Answer(true, NULL);
	}
}

/* The command in cmd */
static void Command(void)
{
	Char *arg = cmd;

	while (*arg && *arg != ' ')
		arg++;
	while (*arg == ' ')
		arg++;
	if (!StrCaselessCompare(cmd, "PING")) {
		Answer(true, NULL);
	} else if (!StrCaselessCompare(cmd, "STOP")) {
		if (Running()) {
			stopped = true;
			Answer(true, NULL);
		} else {
			Answer(false, "no test runs");
		}
	} else if (!StrCaselessCompare(cmd, "CTR")) {
		if (!netOpen)
			Answer(false, "the network is not open");
		else if (CtrSnap("remote"))
			Answer(true, NULL);
		else
			Answer(false, "the counters cannot be read");
	} else if (!StrCaselessCompare(cmd, "STATUS")) {
		if (SayStatus())
			Answer(true, NULL);
		else
			Answer(false, "the network is not open");
	} else if (!StrNCaselessCompare(cmd, "RUN ", 4)) {
		RunCommand(arg);
	} else {
		Answer(false, "commands: PING, RUN <test>, STOP, CTR, STATUS");
	}
}

/* Reads what the PC sent and handles each whole line; keeps the Palm awake while the remote is on */
void RemotePoll(void)
{
	UInt8 buf[RX_CHUNK];
	UInt32 n, got, i;
	Err err;

	if (!remoteOn)
		return;
	EvtResetAutoOffTimer();
	err = SerReceiveCheck(serRef, &n);
	if (err) {
		SerClearErr(serRef);
		return;
	}
	while (n > 0) {
		got = SerReceive(serRef, buf, n < RX_CHUNK ? n : RX_CHUNK, 0, &err);
		if (err)
			SerClearErr(serRef);
		if (!got)
			break;
		n = n > got ? n - got : 0;
		for (i = 0; i < got && remoteOn; i++) {
			if (buf[i] == '\r' || buf[i] == '\n') {
				while (cmdLen && cmd[cmdLen - 1] == ' ')
					cmdLen--;
				cmd[cmdLen] = 0;
				if (cmdTooLong) {
					StrCopy(cmd, "?");
					Answer(false, "line too long");
				} else if (cmdLen) {
					Command();
				}
				cmdLen = 0;
				cmdTooLong = false;
			} else if (cmdLen < CMD_MAX) {
				if (cmdLen || buf[i] != ' ')
					cmd[cmdLen++] = buf[i];
			} else {
				cmdTooLong = true;
			}
		}
	}
}

/* The test a RUN asked for, once; -1 when none */
Int16 RemoteTakeRun(void)
{
	Int16 test = pendingRun;

	pendingRun = -1;
	return test;
}

/* Closes the port without a word in the output: also used when the application ends */
void RemoteClose(void)
{
	if (!remoteOn)
		return;
	SendLine("BYE", NULL);
	SerSendWait(serRef, -1);
	SerClose(serRef);
	remoteOn = false;
	pendingRun = -1;
}

/* The Remote on and Remote off menu items */
void RemoteSet(Boolean on)
{
	SerSettingsType s;
	Char line[LINE_MAX];
	Err err;

	if (on == remoteOn)
		return;
	if (!on) {
		RemoteClose();
		Say("remote: off");
		return;
	}
	err = SysLibFind("Serial Library", &serRef);
	if (!err)
		err = SerOpen(serRef, REMOTE_PORT, REMOTE_BAUD);
	if (err == serErrAlreadyOpen) {
		SerClose(serRef);
		Say("remote: the serial port is in use");
		return;
	}
	if (err) {
		SayErr("remote: serial port", err);
		return;
	}
	s.baudRate = REMOTE_BAUD;
	s.flags = serSettingsFlagBitsPerChar8 | serSettingsFlagStopBits1;
	s.ctsTimeout = 0;
	SerSetSettings(serRef, &s);
	SerReceiveFlush(serRef, 0);
	cmdLen = 0;
	cmdTooLong = false;
	pendingRun = -1;
	remoteOn = true;
	SendLine("HELLO", "MbxTest remote");
	StrPrintF(line, "remote: on, cradle serial %lu 8N1", (UInt32)REMOTE_BAUD);
	Say(line);
}
