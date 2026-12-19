/* MbxTest: waiting for the network while the user can stop a test, leave the application or scroll.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

#define SLICE_TICKS	((Int32)SysTicksPerSecond())	/* the longest single INetLibGetEvent wait */

Boolean stopped;		/* the user stopped the running test */
static Boolean quitting;	/* the application is to quit: its stop event is back in the queue */
static Boolean running;
static const Char stopLabel[] = "Stop", clearLabel[] = "Clear";

static void SetClearLabel(const Char *label)
{
	FormType *frm = FrmGetActiveForm();

	CtlSetLabel(FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, ClearButton)), label);
}

static const Char *runName;

Boolean Running(void)
{
	return running;
}

void RunStart(const Char *name)
{
	stopped = false;
	running = true;
	runName = name;
	LogRunStart();
	SetClearLabel(stopLabel);
	RemoteRunStart(name);
}

/* The end of a test run, finished, stopped or left with Home: its output goes to Memo Pad */
void RunEnd(void)
{
	const Char *text;
	UInt16 n;

	running = false;
	SetClearLabel(clearLabel);
	if (stopped)
		Say("stopped");
	text = LogRunText(&n);
	MemoSave(runName, text, n);
}

/* One event while a test runs: Home and the application buttons end the test and the application,
 * Stop (the Clear button) ends the test; scrolling works, the other buttons are ignored. */
static void TestEvent(EventType *e)
{
	Err err;

	if (e->eType == appStopEvent) {
		stopped = quitting = true;
		EvtAddEventToQueue(e);
		return;
	}
	if (e->eType == ctlSelectEvent) {
		if (e->data.ctlSelect.controlID == ClearButton)
			stopped = true;
		return;
	}
	if (SysHandleEvent(e) || MenuHandleEvent(NULL, e, &err))
		return;
	FrmDispatchEvent(e);
}

/* Handles the user's events waiting in the queue; whether the test goes on */
Boolean UserEvents(void)
{
	EventType e;

	RemotePoll();
	if (!running)
		return true;
	while (!quitting && (EvtSysEventAvail(false) || EvtEventAvail())) {
		EvtGetEvent(&e, 0);
		TestEvent(&e);
	}
	return !stopped;
}

/* Waits up to ticks while the user's events and the remote are handled; false when the test is stopped.
 * NetLibSelect on sysFileDescStdIn wakes on a user event; the network must be open. */
Boolean Pause(Int32 ticks)
{
	UInt32 end = TimGetTicks() + ticks;
	NetFDSetType rd, wr, ex;
	Int32 left, slice = remoteOn ? REMOTE_POLL_TICKS : SLICE_TICKS;
	Err err;

	while (UserEvents() && (left = (Int32)(end - TimGetTicks())) > 0) {
		netFDZero(&rd);
		netFDZero(&wr);
		netFDZero(&ex);
		netFDSet(sysFileDescStdIn, &rd);
		NetLibSelect(netRef, sysFileDescStdIn + 1, &rd, &wr, &ex, left < slice ? left : slice, &err);
	}
	return !stopped;
}

/* The close timeout: short once the test is stopped, as the network may no longer answer */
Int32 CloseTicks(void)
{
	return stopped ? (Int32)SysTicksPerSecond() : TIMEOUT_TICKS;
}

/* Waits up to the test timeout until socket s has something to read, handling the user's events
 * meanwhile (NetLibSelect wakes on them: sysFileDescStdIn); false when it timed out or was stopped */
static Boolean SocketReady(NetSocketRef s, Err *err)
{
	UInt32 end = TimGetTicks() + TIMEOUT_TICKS;
	NetFDSetType rd, wr, ex;
	UInt16 width = (s > sysFileDescStdIn ? s : sysFileDescStdIn) + 1;
	Int32 left;
	Int16 n;

	*err = netErrTimeout;
	while (UserEvents() && (left = (Int32)(end - TimGetTicks())) > 0) {
		netFDZero(&rd);
		netFDZero(&wr);
		netFDZero(&ex);
		netFDSet(sysFileDescStdIn, &rd);
		netFDSet(s, &rd);
		if (remoteOn && left > REMOTE_POLL_TICKS)
			left = REMOTE_POLL_TICKS;
		n = NetLibSelect(netRef, width, &rd, &wr, &ex, left, err);
		if (n < 0 && *err != netErrTimeout)
			return false;
		if (n > 0 && netFDIsSet(s, &rd))
			return true;
	}
	return false;
}

/* NetLibReceive that waits only while the test is not stopped */
Int16 Receive(NetSocketRef s, void *buf, UInt16 size, void *from, UInt16 *fromLen, Err *err)
{
	if (!SocketReady(s, err))
		return -1;
	return NetLibReceive(netRef, s, buf, size, 0, from, fromLen, TIMEOUT_TICKS, err);
}

static MemHandle readySock;	/* the socket that has had data to read: its further reads go straight on */

/* Waits up to the test timeout for the socket's ready event (inetSockReadyEvent with input, or a status
 * change to an error, the whole response or closed), handling the user's events meanwhile. A read
 * that times out aborts the request, so the read starts only once data is there; through the proxy
 * the socket status and its inputReady flag do not show that. */
static Boolean INetReady(MemHandle sock, Err *err)
{
	UInt32 end = TimGetTicks() + TIMEOUT_TICKS;
	INetEventType e;
	Int32 left, slice = remoteOn ? REMOTE_POLL_TICKS : SLICE_TICKS;

	*err = inetErrReadTimeout;
	if (sock == readySock)
		return true;
	while ((left = (Int32)(end - TimGetTicks())) > 0) {
		INetLibGetEvent(inetRef, inetH, &e, left < slice ? left : slice);
		if (e.eType == inetSockReadyEvent) {
			if (e.data.inetSockReady.sockH == sock && e.data.inetSockReady.inputReady) {
				readySock = sock;
				return true;
			}
		} else if (e.eType == inetSockStatusChangeEvent) {
			if (e.data.inetSockStatusChange.sockH != sock)
				continue;
			if (e.data.inetSockStatusChange.sockErr) {
				*err = e.data.inetSockStatusChange.sockErr;
				return false;
			}
			if (e.data.inetSockStatusChange.status >= inetStatusResponseReceived
			 && e.data.inetSockStatusChange.status <= inetStatusClosed) {
				readySock = sock;
				return true;
			}
		} else if (e.eType != nilEvent) {
			TestEvent((EventType *)&e);
		}
		if (!UserEvents())
			return false;
	}
	return false;
}

Err INetClose(MemHandle sock)
{
	if (sock == readySock)
		readySock = 0;
	return INetLibSockClose(inetRef, sock);
}

/* INetLibSockRead once the socket is ready, so that Stop and Home work while it waits */
Err INetRead(MemHandle sock, void *buf, UInt32 n, UInt32 *got)
{
	Err err;

	*got = 0;
	if (!INetReady(sock, &err))
		return err;
	return INetLibSockRead(inetRef, sock, buf, n, got, TIMEOUT_TICKS);
}
