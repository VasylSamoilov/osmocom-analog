/* MbxTest: Mail, INetLib's mail socket as iMessenger uses it.
 * The mail calls and their parameter blocks are those of INetMgrMail.h (Palm OS 3.0 SDK; later SDKs keep
 * only the trap numbers). One request: "check for new mail" plus one message to send; the reply is a
 * header, then records (new message, updated message, ack) until the end record. The message text is
 * tagged fields (t To, s Subject, b Body, each ended by CR) coded as CML text.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

typedef struct {
	UInt16 hi;
	UInt32 lo;
} MailUID;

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

enum { MAIL_END, MAIL_NEW, MAIL_ATTACHMENT, MAIL_UPDATE, MAIL_ACK };

typedef struct {
	UInt16 kind;			/* MAIL_END .. MAIL_ACK */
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

/* the sizes Palm OS 3.5 reads: checked at compile time */
typedef char MailNewSize[sizeof(MailNew) == 0x68 ? 1 : -1];
typedef char MailRspSize[sizeof(MailRsp) == 0x26 ? 1 : -1];
typedef char MailHdrSize[sizeof(MailHeader) == 0x14 ? 1 : -1];

#define MAIL_CMD_SEND		1
#define MAIL_CHECK_NEW		1	/* idLo: "the last reply arrived complete": send what is new */
#define MAIL_CONTENT_VERSION	2
#define MAIL_RECORDS_MAX	60
#define MAIL_CHECKS		3	/* mail checks after the send before giving up */
#define MAIL_BODY_LEN		640	/* about this many characters: the request takes two datagrams */
#define MAIL_LINE_LEN		61	/* a line break after this many body characters */
#define MAN_HEX_DIGITS		6
#define CML_CHAR_BITS		5
#define CML_TAG			1
#define CML_ESCAPE		2
#define CML_PARAGRAPH		3
#define CML_LINE_BREAK		4
#define CML_SPACE		5
#define CML_LETTER_OFFSET	0x5B
#define CML_RUN8		0x70	/* the tag of a run of 8-bit characters ended by 0 */
#define CML_RUN_OVERHEAD	6	/* bytes a run adds around its text */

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

	if ((UInt16)(n + CML_RUN_OVERHEAD) > max)
		return 0;
	MemSet(out, n + CML_RUN_OVERHEAD, 0);
	b.p = out;
	b.bit = 0;
	Put(&b, CML_TAG, CML_CHAR_BITS);
	Put(&b, CML_RUN8, 8);
	for (i = 0; i < n; i++)
		Put(&b, (UInt8)t[i], 8);
	Put(&b, 0, 8);
	Put(&b, 0, CML_CHAR_BITS);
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
	while (b.bit + CML_CHAR_BITS <= len * 8 && n + 1 < max) {
		c = Get(&b, CML_CHAR_BITS);
		if (c == 0)
			break;
		if (c == CML_TAG) {
			tag = Get(&b, 1) ? (UInt16)(0x80 | Get(&b, 15)) : Get(&b, 7);
			if (tag == CML_RUN8)
				while (b.bit + 8 <= len * 8 && n + 1 < max && (c = Get(&b, 8)) != 0)
					out[n++] = c;
		} else if (c == CML_ESCAPE) {
			out[n++] = Get(&b, 8);
		} else {
			out[n++] = c == CML_PARAGRAPH ? '^' : c == CML_LINE_BREAK ? '\r' : c == CML_SPACE ? ' '
				   : (Char)(c + CML_LETTER_OFFSET);
		}
	}
	out[n] = 0;
	return n;
}

static Boolean mailFound;		/* the wanted text came in a new message */

/* Connect (with the proxy set this only records it; the request makes the connection), create the
 * request, add the message if any, send; 0 or the error */
static Err MailSendRequest(MemHandle sock, const UInt8 *msg, UInt16 msgLen)
{
	MailNew nw;
	MailSend sd;
	Err err;

	err = INetLibSockConnect(inetRef, sock, NULL, 0, TIMEOUT_TICKS);
	if (err) {
		SayErr("mail connect", err);
		return err;
	}
	MemSet(&nw, sizeof(nw), 0);
	nw.idLo = MAIL_CHECK_NEW;
	nw.contentVersion = MAIL_CONTENT_VERSION;
	err = INetLibSockMailReqCreate(inetRef, sock, &nw, sizeof(nw), TIMEOUT_TICKS);
	if (err) {
		SayErr("MailReqCreate", err);
		return err;
	}
	if (msg) {
		MemSet(&sd, sizeof(sd), 0);
		sd.msgSize = msgLen;
		sd.msgP = (void *)msg;
		err = INetLibSockMailReqAdd(inetRef, sock, MAIL_CMD_SEND, &sd, sizeof(sd));
		if (err) {
			SayErr("MailReqAdd", err);
			return err;
		}
	}
	err = INetLibSockMailReqSend(inetRef, sock);
	if (err)
		SayErr("MailReqSend", err);
	return err;
}

/* All of a record's data; what fits in data (max bytes) is kept. Returns the bytes kept. A read may
 * return less than asked. */
static UInt32 MailRecordData(MemHandle sock, UInt32 left, UInt8 *data, UInt32 max)
{
	UInt32 got = 0, part;
	UInt8 junk[64];

	while (left) {
		UInt8 *dst = got < max ? data + got : junk;
		UInt32 room = got < max ? max - got : sizeof(junk);
		UInt32 k = left < room ? left : room;

		part = 0;
		if (INetLibSockRead(inetRef, sock, dst, k, &part, TIMEOUT_TICKS) || !part)
			break;
		if (dst != junk)
			got += part;
		left -= part;
	}
	return got;
}

static void MailMessage(const MailRsp *rsp, const UInt8 *data, UInt32 got, const Char *want)
{
	static Char text[300];
	Char line[LINE_MAX];

	CmlDecode(data, (UInt16)got, text, sizeof(text));
	StrPrintF(line, "%s: %lu bytes, id %u/%lu", rsp->kind == MAIL_NEW ? "new message" : "update",
		  rsp->dataSize, rsp->p.newMsg.id.hi, rsp->p.newMsg.id.lo);
	Say(line);
	if (rsp->kind == MAIL_NEW) {
		StrPrintF(line, "  size %lu, note %u, time %lu", rsp->p.newMsg.serverMsgSize,
			  rsp->p.newMsg.serverNoteID, rsp->p.newMsg.timeStamp);
		Say(line);
	}
	if (want && StrStr(text, want)) {
		mailFound = true;
		Say("  that is the message sent: OK");
	}
}

static void MailRecord(const MailRsp *rsp, const UInt8 *data, UInt32 got, const Char *want, Boolean *acked)
{
	Char line[LINE_MAX];

	if (rsp->kind == MAIL_ACK) {
		StrPrintF(line, "ack: cmd %u, server error %lx", rsp->p.ack.cmd, rsp->p.ack.serverErr);
		Say(line);
		if (rsp->p.ack.cmd == MAIL_CMD_SEND && !rsp->p.ack.serverErr)
			*acked = true;
	} else if (rsp->kind == MAIL_NEW || rsp->kind == MAIL_UPDATE) {
		MailMessage(rsp, data, got, want);
	} else {
		StrPrintF(line, "record kind %u, %lu bytes", rsp->kind, rsp->dataSize);
		Say(line);
	}
}

/* The reply's header and records; the last read's error */
static Err MailReadReply(MemHandle sock, const Char *want, Boolean *acked)
{
	MailHeader hd;
	MailRsp rsp;
	UInt32 got;
	Char line[LINE_MAX];
	static UInt8 data[400];
	Int16 guard;
	Err err;

	err = INetLibSockRead(inetRef, sock, &hd, sizeof(hd), &got, TIMEOUT_TICKS);
	if (err || got != sizeof(hd)) {
		SayErr("mail header", err);
		return err;
	}
	StrPrintF(line, "mail: %u new, %u upd, more %u, err %lx/%lx", hd.newMsgs, hd.updMsgs, hd.moreMailAvail,
		  hd.proxyErr, hd.serverErr);
	Say(line);
	if (hd.proxyErr || hd.serverErr)
		return err;
	for (guard = 0; guard < MAIL_RECORDS_MAX; guard++) {
		err = INetLibSockRead(inetRef, sock, &rsp, sizeof(rsp), &got, TIMEOUT_TICKS);
		if (err || got != sizeof(rsp) || rsp.kind == MAIL_END)
			break;
		got = rsp.dataSize ? MailRecordData(sock, rsp.dataSize, data, sizeof(data)) : 0;
		MailRecord(&rsp, data, got, want, acked);
	}
	return err;
}

/* One request on a mail socket: check for new mail, and send msg (CML text) if given. Shows the records;
 * returns true if the send was acknowledged (or nothing was sent); sets mailFound when a new message
 * contains want; sets *again when the request must go again. */
static Boolean MailRequest1(const UInt8 *msg, UInt16 msgLen, const Char *want, Boolean *again)
{
	MemHandle sock = 0;
	UInt32 v;
	Boolean acked = msg == NULL;
	Err err, cerr;

	if (!NetUp() || !InetUp())
		return false;
	v = inetProxyCTP;
	INetLibSettingSet(inetRef, inetH, inetSettingProxyType, &v, sizeof(v));
	v = PROXY_PORT;
	INetLibSettingSet(inetRef, inetH, inetSettingProxyPort, &v, sizeof(v));
	err = INetLibSockOpen(inetRef, inetH, inetSchemeMail, &sock);
	if (err) {
		SayErr("mail socket", err);
		return false;
	}
	err = MailSendRequest(sock, msg, msgLen);
	if (!err)
		err = MailReadReply(sock, want, &acked);
	/* A request of more than one datagram needs the proxy's "multi-packet address"; until the INet
	 * library has one it fails with netErrStaleMultiPktAddr (0x127F). Closing the socket then asks the
	 * proxy for it (an empty URL), and returns 0x127E when it has it: send the request again. The
	 * address is kept in the INet preferences from then on. */
	cerr = INetLibSockClose(inetRef, sock);
	if (err == netErrStaleMultiPktAddr && cerr == netErrMultiPktAddrReset) {
		Say("multi-packet address learned: again");
		*again = true;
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

/* The handheld's MAN (the low 24 bits of its IP address) as 6 hex digits */
static void ManHex(UInt32 ip, Char *out)
{
	static const Char hex[] = "0123456789abcdef";
	Int16 i;

	for (i = 0; i < MAN_HEX_DIGITS; i++)
		out[i] = hex[(ip >> (20 - 4 * i)) & 0xF];
	out[MAN_HEX_DIGITS] = 0;
}

/* The mail text: to the handheld's own address, the payload, and filler to about 640 characters */
static void MailText(Char *text, const Char *man, const Char *payload)
{
	UInt16 k;

	StrPrintF(text, "t%s@mobitex.local\rsMbxTest %u\rb%s", man, seq, payload);
	k = StrLen(text);
	while (k < MAIL_BODY_LEN) {
		text[k] = 'a' + (Char)(k % 26);
		if (k % MAIL_LINE_LEN == MAIL_LINE_LEN - 1)
			text[k] = '\n';
		k++;
	}
	text[k++] = '\r';
	text[k] = 0;
}

/* Mail: send a message with a changing text to the handheld's own address, then check mail until it
 * comes back (Elaine delivers mail between its users). */
Boolean TestMail(void)
{
	Char payload[80], man[8], line[LINE_MAX];
	static Char text[720];
	static UInt8 cml[740];
	UInt16 n;
	Int16 tries;
	Boolean ok;

	if (!NetUp())
		return false;
	Payload(payload, PAYLOAD_MAX);
	ManHex(myIP, man);
	MailText(text, man, payload);
	n = CmlText(text, cml, sizeof(cml));
	StrPrintF(line, "mail to %s@mobitex.local, %u bytes", man, n);
	Say(line);
	mailFound = false;
	ok = MailRequest(cml, n, payload);	/* the reply may already carry it back */
	Result("mail sent", ok);
	if (!ok)
		return false;
	for (tries = 0; tries < MAIL_CHECKS && !mailFound; tries++) {
		Say("checking mail");
		MailRequest(NULL, 0, payload);
	}
	return Result("mail back", mailFound);
}
