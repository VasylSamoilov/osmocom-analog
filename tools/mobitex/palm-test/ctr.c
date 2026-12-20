/* MbxTest: the radio layer's own counters, read from the Mobitex interface's globals before and after
 * each test, so that frames the base sent again can be matched to where the Palm dropped them.
 *
 * The interface gives the address of its globals (netIFSettingGlobalsPtr); the counters are read
 * there and never written. The globals exist only while the network is open.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

/* Offsets in the Mobitex interface's globals (Palm OS 3.2); longs and words big-endian */
#define G_MAILBOX_FULL	0x0E88	/* long: received frames dropped, the mailbox to the task full */
#define G_NO_BUFFER	0x0E8C	/* long: received frames dropped, no buffer */
#define G_BAD_BLOCKS	0x0E90	/* long: received blocks that failed their check */
#define G_HEADER_MSGS	0x0E94	/* long: frame header messages from the receiver */
#define G_BLOCK_MSGS	0x0E98	/* long: block messages from the receiver */
#define G_TX_COMMANDS	0x0E9C	/* long: transmit commands to the modem */
#define G_WAIT_DROPS	0x0EA8	/* long: received frames dropped while the host waited for the MAC */
#define G_FIRST_CRC	0x0EDA	/* long: frames whose first block failed its CRC */
#define G_SEND_RESULTS	0x0F4A	/* long per send result code */
#define G_FREQ_APPLIED	0x0F68	/* word: frequency corrections applied */
#define G_FREQ_UNDONE	0x0F6A	/* word: frequency corrections undone */
#define G_GIVEN_UP	0x0F91	/* byte: transactions given up after the last repeat */
#define G_CRC		0x14FE	/* long: received blocks with a bad CRC */
#define G_FRAMES	0x1502	/* long per frame type: frames received */
#define G_FREQ_OFFSET	0x1574	/* word: frequency offset measured by the receiver, unit not known */
#define G_SIGNAL	0x1578	/* word: received signal (dBuV) */
#define G_TEMP		0x1584	/* byte: the radio's last temperature reading, raw code in the low 5 bits */
#define G_TEMP_REF	0x1926	/* word: the temperature code at which frequency aging is allowed */
#define TEMP_MASK	0x1F

/* Frame types counted at G_FRAMES */
#define FRAME_MRM	1
#define FRAME_2		2
#define FRAME_FRI	14
#define FRAME_SVP	15

/* Send result codes counted at G_SEND_RESULTS */
#define SEND_OK		0	/* the whole send sequence ran */
#define SEND_TIMEOUT	1	/* no transmit slot within the slot timeout */
#define SEND_RSSI	2	/* refused: signal below the transmit threshold */
#define SEND_PREEMPT	3	/* the slot wait was pre-empted */
#define SEND_NICD	4	/* refused: NiCd cell too low */
#define SEND_QUALITY	5	/* refused: header quality too poor */
#define SEND_CODES	6

#define CTR_LINE_MAX	160	/* the longest counter line, every number at its widest */

typedef struct {
	UInt32 mailboxFull, noBuffer, badBlocks, headerMsgs, blockMsgs, txCommands, waitDrops, firstCrc, crc;
	UInt32 mrm, frame2, fri, svp;
	UInt32 send[SEND_CODES];
	UInt16 freqApplied, freqUndone, freqOffset, signal, tempRef;
	UInt8 temp;
	UInt8 givenUp;
} Counters;

static Counters first;		/* the run's first snapshot */
static Boolean haveFirst;	/* first holds a snapshot of this run */
static Boolean saidMissing;	/* this run has said that the counters cannot be read */
static Boolean ended;		/* this run's end snapshot is taken */

static UInt32 Long(const UInt8 *g, UInt16 off)
{
	UInt32 v;

	MemMove(&v, g + off, sizeof(v));
	return v;
}

static UInt16 Word(const UInt8 *g, UInt16 off)
{
	UInt16 v;

	MemMove(&v, g + off, sizeof(v));
	return v;
}

/* The counters now; false when the interface does not give its globals */
static Boolean Read(Counters *c)
{
	UInt8 *g = NULL;
	UInt16 len = sizeof(g), i;
	Char line[LINE_MAX];
	Err err;

	if (PalmOs4()) {
		if (!saidMissing) {
			Say("radio counters: n/a, the interface's globals on Palm OS 4 are laid out otherwise");
			saidMissing = true;
		}
		return false;
	}
	err = NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, netIFSettingGlobalsPtr, &g, &len);
	if (err || !g) {
		if (!saidMissing) {
			StrPrintF(line, "radio counters: not available (err 0x%x)", err);
			Say(line);
			saidMissing = true;
		}
		return false;
	}
	c->mailboxFull = Long(g, G_MAILBOX_FULL);
	c->noBuffer = Long(g, G_NO_BUFFER);
	c->badBlocks = Long(g, G_BAD_BLOCKS);
	c->headerMsgs = Long(g, G_HEADER_MSGS);
	c->blockMsgs = Long(g, G_BLOCK_MSGS);
	c->txCommands = Long(g, G_TX_COMMANDS);
	c->waitDrops = Long(g, G_WAIT_DROPS);
	c->firstCrc = Long(g, G_FIRST_CRC);
	c->crc = Long(g, G_CRC);
	c->mrm = Long(g, G_FRAMES + sizeof(UInt32) * FRAME_MRM);
	c->frame2 = Long(g, G_FRAMES + sizeof(UInt32) * FRAME_2);
	c->fri = Long(g, G_FRAMES + sizeof(UInt32) * FRAME_FRI);
	c->svp = Long(g, G_FRAMES + sizeof(UInt32) * FRAME_SVP);
	for (i = 0; i < SEND_CODES; i++)
		c->send[i] = Long(g, G_SEND_RESULTS + sizeof(UInt32) * i);
	c->freqApplied = Word(g, G_FREQ_APPLIED);
	c->freqUndone = Word(g, G_FREQ_UNDONE);
	c->freqOffset = Word(g, G_FREQ_OFFSET);
	c->signal = Word(g, G_SIGNAL);
	c->temp = g[G_TEMP] & TEMP_MASK;
	c->tempRef = Word(g, G_TEMP_REF);
	MemMove(&c->givenUp, g + G_GIVEN_UP, sizeof(c->givenUp));
	return true;
}

/* The counters in *c and in three lines headed "ctr <what> <ticks>:"; false when they cannot be read */
static Boolean Snap(const Char *what, Counters *c)
{
	Char line[CTR_LINE_MAX];

	if (!netOpen || !Read(c))
		return false;
	StrPrintF(line, "ctr %s %lu: drop E88 %lu E8C %lu EA8 %lu frq %u/%u off 0x%x sig %u temp %u/%u", what,
		  TimGetTicks(), c->mailboxFull, c->noBuffer, c->waitDrops, c->freqApplied, c->freqUndone, c->freqOffset,
		  c->signal, (UInt16)c->temp, c->tempRef);
	Say(line);
	StrPrintF(line, " rx hdr %lu blk %lu bad %lu crc %lu EDA %lu MRM %lu t2 %lu FRI %lu SVP %lu",
		  c->headerMsgs, c->blockMsgs, c->badBlocks, c->crc, c->firstCrc, c->mrm, c->frame2, c->fri, c->svp);
	Say(line);
	StrPrintF(line, " tx cmd %lu ok %lu to %lu rssi %lu pre %lu nicd %lu q %lu gu %u",
		  c->txCommands, c->send[SEND_OK], c->send[SEND_TIMEOUT], c->send[SEND_RSSI], c->send[SEND_PREEMPT],
		  c->send[SEND_NICD], c->send[SEND_QUALITY], (UInt16)c->givenUp);
	Say(line);
	if (!haveFirst) {
		first = *c;
		haveFirst = true;
	}
	return true;
}

/* A snapshot after a test step, named by the step; false when the counters cannot be read */
Boolean CtrSnap(const Char *what)
{
	Counters c;

	return Snap(what, &c);
}

/* The start of a test run, the network open: the first snapshot */
void CtrRunStart(void)
{
	haveFirst = saidMissing = ended = false;
	CtrSnap("start");
}

/* The end of a test run: the last snapshot and what changed since the first; once per run */
void CtrRunEnd(void)
{
	Counters c;
	Char line[CTR_LINE_MAX];
	Boolean hadFirst;

	if (ended || !netOpen)
		return;
	ended = true;
	hadFirst = haveFirst;
	if (!Snap("end", &c) || !hadFirst)
		return;
	StrPrintF(line, "ctr delta: EA8 +%lu EDA +%lu crc +%lu E88 +%lu E8C +%lu MRM +%lu",
		  c.waitDrops - first.waitDrops, c.firstCrc - first.firstCrc, c.crc - first.crc,
		  c.mailboxFull - first.mailboxFull, c.noBuffer - first.noBuffer, c.mrm - first.mrm);
	Say(line);
	StrPrintF(line, " tx ok +%lu to +%lu rssi +%lu pre +%lu nicd +%lu q +%lu",
		  c.send[SEND_OK] - first.send[SEND_OK], c.send[SEND_TIMEOUT] - first.send[SEND_TIMEOUT],
		  c.send[SEND_RSSI] - first.send[SEND_RSSI], c.send[SEND_PREEMPT] - first.send[SEND_PREEMPT],
		  c.send[SEND_NICD] - first.send[SEND_NICD], c.send[SEND_QUALITY] - first.send[SEND_QUALITY]);
	Say(line);
}
