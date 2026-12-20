/* MbxTest: the declarations its source files share.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#ifndef MBXTEST_APP_H
#define MBXTEST_APP_H

#include <PalmOS.h>
#include <NetMgr.h>
#include <INetMgr.h>
#include "mbxtest.h"

#define TIMEOUT_S	90
#define PROXY		"10.1.134.165"	/* the Palm.Net proxy (Elaine), CTP on UDP 5002 */
#define PROXY_PORT	5002
#define TUN_HOST	"10.255.255.254"	/* the host's address in 10/8 (TCP, ping) */
#define PAYLOAD_MAX	64		/* the largest test payload, its terminating 0 included */
#define LINE_MAX	64		/* a line of output */
#define NO_VALUE	0x7FFFFFFFL	/* an interface setting the radio did not give */
#define ECHO_PREFIX	"echo: "	/* what echo-server.py puts in front of what it got */
#define ECHO_PREFIX_LEN	6

/* timeouts in system ticks */
#define TIMEOUT_TICKS	((Int32)SysTicksPerSecond() * TIMEOUT_S)

/* ui.c: the output field and the form */
#define LOG_MAX		16384		/* characters kept in the output, its terminating 0 included */
extern Char *out;
Boolean LogOpen(void);
void LogClose(void);
void LogClear(void);
void LogRunStart(void);
const Char *LogRunText(UInt16 *n);
FieldType *OutFieldPtr(void);
void ScrollOut(Int16 lines, WinDirectionType dir);
void Show(void);
void Say(const Char *s);
void SayErr(const Char *what, Err err);
Boolean Result(const Char *what, Boolean ok);
const Char *FieldText(UInt16 id);
void SetField(UInt16 id, const Char *text);
Boolean Checked(UInt16 id);
void ShowText(const UInt8 *p, UInt32 n, Int16 maxLines);

/* wait.c: waiting while the user can stop a test (Stop, Home) or scroll */
extern Boolean stopped;
Boolean Running(void);
void RunStart(const Char *name);
void RunEnd(void);
Boolean UserEvents(void);
Boolean Pause(Int32 ticks);
Int32 CloseTicks(void);
Int16 Receive(NetSocketRef s, void *buf, UInt16 size, void *from, UInt16 *fromLen, Err *err);
Err INetRead(MemHandle sock, void *buf, UInt32 n, UInt32 *got);
Err INetClose(MemHandle sock);

/* remote.c: commands from the PC and the output to it over the cradle serial port */
#define REMOTE_POLL_TICKS	((Int32)SysTicksPerSecond() / 5)	/* the longest wait before the port is read */
#define NO_VERDICT	(-1)		/* a run without a check (Info, the Web button) */
extern Boolean remoteOn;
void RemoteSet(Boolean on);
void RemoteClose(void);
void RemotePoll(void);
Int16 RemoteTakeRun(void);
void RemoteLine(const Char *s);
void RemoteRunStart(const Char *name);
void RemoteEnd(const Char *name, Int16 pass, Int16 ran);

/* main.c: the tests a remote RUN names */
#define IDLE_DEFAULT_S	600		/* the Idle test's length when none is given */
#define IDLE_MAX_S	86400L		/* the longest Idle test */
extern UInt32 idleSeconds;
Int16 TestIndex(const Char *name);
Boolean TestTakesSeconds(Int16 test);
const Char *TestRemoteName(Int16 i);

/* memo.c: each test run's output in Memo Pad */
void MemoSave(const Char *what, const Char *text, UInt16 n);

/* ctr.c: the radio layer's counters before and after each test */
Boolean CtrSnap(const Char *what);
void CtrRunStart(void);
void CtrRunEnd(void);

/* payload.c: a new payload for every send */
extern UInt16 seq;
extern UInt32 rnd;
UInt32 Rand(void);
UInt16 Payload(Char *p, UInt16 max);

/* net.c: the Net Library */
extern UInt16 netRef;
extern Boolean netOpen;
extern UInt16 openedCfg;
extern NetSocketRef holdSock;
extern UInt32 myIP;
#define RADIO_WHY_MAX	40
extern Char radioWhy[RADIO_WHY_MAX];
Err HwrBattery(UInt16 cmd, void *cmdP) SYS_TRAP(sysTrapHwrBattery);
Boolean NetUp(void);
Boolean PalmOs4(void);
Boolean HostRouted(const Char *host);
Boolean RadioCheck(void);
Boolean SayCharge(void);
void SayBatteries(void);
Boolean Address(NetSocketAddrINType *a, const Char *host, UInt16 port);
void BindAddress(NetSocketAddrINType *a, NetIPAddr addr, UInt16 port);

/* info.c, ip.c, ctp.c, web.c, mail.c: the tests */
void TestInfo(void);
Boolean SayStatus(void);
Boolean TestTcp(const Char *host, UInt16 port);
Boolean TestUdp(const Char *host, UInt16 port);
Boolean TestPing(const Char *host);
Boolean IdlePing(const Char *host, UInt16 n);
Boolean IdleUdp(const Char *host, UInt16 port, UInt16 n);
Boolean TestCtp(void);
extern UInt16 inetRef;
extern MemHandle inetH;
extern Boolean inetOpen;
Boolean InetUp(void);
void TestWebManual(void);
Boolean TestWeb(void);
Boolean TestMail(void);

/* bits.c: bit fields as CTP and CML have them */
typedef struct {
	UInt8 *p;
	UInt16 bit;		/* the next bit, from bit 7 of p[0] */
} Bits;
void Put(Bits *b, UInt32 v, Int16 n);
void PutV(Bits *b, UInt32 v);
UInt32 Get(Bits *b, Int16 n);
UInt32 GetV(Bits *b);
void Align(Bits *b);

#endif
