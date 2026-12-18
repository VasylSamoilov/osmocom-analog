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

Char out[2048];

static void *Object(UInt16 id)
{
	FormType *frm = FrmGetActiveForm();

	return FrmGetObjectPtr(frm, FrmGetObjectIndex(frm, id));
}

FieldType *OutFieldPtr(void)
{
	return Object(OutField);
}

void Show(void)
{
	FieldType *fld = OutFieldPtr();
	ScrollBarType *bar = Object(OutScroll);
	UInt16 pos, text, field;

	FldSetTextPtr(fld, out);
	FldRecalculateField(fld, true);
	FldGetScrollValues(fld, &pos, &text, &field);
	if (text > field)
		FldScrollField(fld, text - field, winDown);
	FldDrawField(fld);
	FldGetScrollValues(fld, &pos, &text, &field);
	SclSetScrollBar(bar, pos, 0, text > field ? text - field : 0, field);
}

void Say(const Char *s)
{
	UInt16 n = StrLen(out), m = StrLen(s);

	if (n + m + 2 > sizeof(out)) {
		UInt16 cut = n / 2;	/* keep the newer half */

		MemMove(out, out + cut, n - cut + 1);
		n -= cut;
	}
	StrCopy(out + n, s);
	StrCat(out, "\n");
	Show();
}

void SayErr(const Char *what, Err err)
{
	Char line[LINE_MAX];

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
