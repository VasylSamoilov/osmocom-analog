/* MbxTest: a copy of each test run's output in Memo Pad, so that HotSync brings the results to the PC.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

#define MEMO_MAX	4000		/* characters a memo holds, its terminating 0 included */
#define MEMO_DB_TYPE	'DATA'
#define HEADER_MAX	64

/* One memo at the end of Memo Pad's database: header, then n characters of text */
static Boolean MemoAdd(DmOpenRef db, const Char *header, const Char *text, UInt16 n)
{
	UInt16 index = dmMaxRecordIndex, hl = StrLen(header);
	MemHandle h = DmNewRecord(db, &index, hl + n + 1);
	void *p;

	if (!h)
		return false;
	p = MemHandleLock(h);
	DmWrite(p, 0, header, hl);
	DmWrite(p, hl, text, n);
	DmSet(p, hl + n, 1, 0);
	MemHandleUnlock(h);
	DmReleaseRecord(db, index, true);
	return true;
}

/* The length of the memo's part of the text from at: up to room characters, ending at a line end unless
 * one line is longer than that */
static UInt16 PartLength(const Char *text, UInt16 n, UInt16 at, UInt16 room)
{
	UInt16 len = n - at > room ? room : n - at;

	if (at + len == n)
		return len;
	while (len > 1 && text[at + len - 1] != '\n')
		len--;
	return text[at + len - 1] == '\n' ? len : room;
}

/* The run's n characters of text in memos of up to MEMO_MAX characters; the first line of each is
 * "MbxTest <date> <time> <what> <i>/<count>" */
void MemoSave(const Char *what, const Char *text, UInt16 n)
{
	DmOpenRef db = DmOpenDatabaseByTypeCreator(MEMO_DB_TYPE, sysFileCMemo, dmModeReadWrite);
	DateTimeType now;
	Char date[dateStringLength], time[timeStringLength], header[HEADER_MAX], line[LINE_MAX];
	UInt16 room = MEMO_MAX - HEADER_MAX - 1, at, len, i, count;

	if (!db) {
		Say("Memo Pad: no memo database (open Memo Pad once)");
		return;
	}
	TimSecondsToDateTime(TimGetSeconds(), &now);
	DateToAscii(now.month, now.day, now.year, dfYMDWithDashes, date);
	TimeToAscii(now.hour, now.minute, tfColon24h, time);
	for (count = 0, at = 0; at < n; count++)
		at += PartLength(text, n, at, room);
	for (i = 1, at = 0; at < n; i++, at += len) {
		len = PartLength(text, n, at, room);
		StrPrintF(header, "MbxTest %s %s %s %u/%u\n", date, time, what, i, count);
		if (!MemoAdd(db, header, text + at, len)) {
			Say("Memo Pad: no room for the memo");
			break;
		}
	}
	DmCloseDatabase(db);
	StrPrintF(line, "copied to Memo Pad: %u memo(s)", i - 1);
	Say(line);
}
