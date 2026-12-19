/* MbxTest: the output field and the form's controls.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

#define SHOW_TEXT_WIDTH	40	/* characters of a received line shown */
#define PRINTABLE_FIRST	32
#define PRINTABLE_END	127

Char *out;
static UInt16 dropped;		/* characters dropped from the start of the log since the last Show */
static Boolean follow = true;	/* the view follows the end of the log: the user has not scrolled up */
static UInt16 runFrom;		/* where the running test's output starts in the log */

void LogRunStart(void)
{
	runFrom = StrLen(out);
}

/* The running test's output so far, its length in *n */
const Char *LogRunText(UInt16 *n)
{
	*n = StrLen(out) - runFrom;
	return out + runFrom;
}

Boolean LogOpen(void)
{
	out = MemPtrNew(LOG_MAX);
	if (out)
		out[0] = 0;
	return out != NULL;
}

void LogClose(void)
{
	FldSetTextPtr(OutFieldPtr(), NULL);
	MemPtrFree(out);
}

void LogClear(void)
{
	out[0] = 0;
	follow = true;
	runFrom = 0;
	Show();
}

static void *Object(UInt16 id)
{
	FormType *frm = FrmGetActiveForm();

	return FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, id));
}

FieldType *OutFieldPtr(void)
{
	return Object(OutField);
}

static void UpdateBar(FieldType *fld)
{
	UInt16 pos, text, field;

	FldGetScrollValues(fld, &pos, &text, &field);
	SclSetScrollBar(Object(OutScroll), pos, 0, text > field ? text - field : 0, field);
}

void ScrollOut(Int16 lines, WinDirectionType dir)
{
	FieldType *fld = OutFieldPtr();
	UInt16 pos, text, field;

	FldScrollField(fld, lines, dir);
	FldGetScrollValues(fld, &pos, &text, &field);
	follow = pos + field >= text;
	UpdateBar(fld);
}

void Show(void)
{
	FieldType *fld = OutFieldPtr();
	UInt16 pos, text, field, top = FldGetScrollPosition(fld);

	FldSetTextPtr(fld, out);
	FldRecalculateField(fld, true);
	if (follow) {
		FldGetScrollValues(fld, &pos, &text, &field);
		if (text > pos + field)
			FldScrollField(fld, text - field - pos, winDown);
	} else {
		FldSetScrollPosition(fld, top > dropped ? top - dropped : 0);
	}
	dropped = 0;
	FldDrawField(fld);
	UpdateBar(fld);
}

/* A line at the end of the log; when it is full, the oldest whole lines make room */
void Say(const Char *s)
{
	UInt16 n = StrLen(out), m = StrLen(s), cut;
	Char *nl;

	if (m + 2 > LOG_MAX)
		m = LOG_MAX - 2;
	if (n + m + 2 > LOG_MAX) {
		nl = StrChr(out + (n + m + 2 - LOG_MAX), '\n');
		cut = nl ? nl + 1 - out : n;
		MemMove(out, out + cut, n - cut + 1);
		n -= cut;
		dropped += cut;
		runFrom = runFrom > cut ? runFrom - cut : 0;
	}
	StrNCopy(out + n, s, m);
	out[n + m] = '\n';
	out[n + m + 1] = 0;
	Show();
	RemoteLine(s);
}

void SayErr(const Char *what, Err err)
{
	Char line[LINE_MAX];

	if (stopped)
		return;
	StrPrintF(line, "%s: error 0x%x", what, err);
	Say(line);
}

Boolean Result(const Char *what, Boolean ok)
{
	Char line[LINE_MAX];

	StrPrintF(line, "%s: %s", what, ok ? "OK" : "FAILED");
	Say(line);
	return ok;
}

const Char *FieldText(UInt16 id)
{
	Char *t = FldGetTextPtr(Object(id));

	return t ? t : "";
}

void SetField(UInt16 id, const Char *text)
{
	FieldType *fld = Object(id);
	MemHandle h = MemHandleNew(StrLen(text) + 1), old;

	StrCopy(MemHandleLock(h), text);
	MemHandleUnlock(h);
	old = FldGetTextHandle(fld);
	FldSetTextHandle(fld, h);
	if (old)
		MemHandleFree(old);
}

Boolean Checked(UInt16 id)
{
	return CtlGetValue(Object(id)) != 0;
}

/* At most maxLines lines of received bytes, unprintable ones as '.' */
void ShowText(const UInt8 *p, UInt32 n, Int16 maxLines)
{
	Char line[SHOW_TEXT_WIDTH + 2];
	UInt32 i = 0;
	Int16 k, lines = 0;

	while (i < n && lines < maxLines) {
		for (k = 0; k < SHOW_TEXT_WIDTH && i < n; i++) {
			if (p[i] == '\n')
				break;
			if (p[i] != '\r')
				line[k++] = (p[i] >= PRINTABLE_FIRST && p[i] < PRINTABLE_END) ? p[i] : '.';
		}
		if (i < n && p[i] == '\n')
			i++;
		line[k] = 0;
		Say(line);
		lines++;
	}
}
