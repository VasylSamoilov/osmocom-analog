/* MbxTest: payloads that change on every send.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

#define RAND_MULTIPLIER	1103515245UL
#define RAND_INCREMENT	12345UL
#define PAYLOAD_MIN	24	/* bytes of a payload at least, its head included */
#define PAYLOAD_SPREAD	40	/* and up to this many more */
#define LETTERS		26

UInt16 seq;			/* changes the payload of every test */
UInt32 rnd;

UInt32 Rand(void)
{
	rnd = rnd * RAND_MULTIPLIER + RAND_INCREMENT + TimGetTicks();
	return (rnd >> 8) & 0xFFFFFF;
}

/* "MbxTest #<seq> t=<ticks> " and a random tail of letters: len bytes in all (<= max) */
UInt16 Payload(Char *p, UInt16 max)
{
	UInt16 n, len = PAYLOAD_MIN + (UInt16)(Rand() % PAYLOAD_SPREAD);

	seq++;
	StrPrintF(p, "MbxTest #%u t=%lu ", seq, TimGetTicks());
	n = StrLen(p);
	if (len > max - 1)
		len = max - 1;
	while (n < len)
		p[n++] = 'a' + (Char)(Rand() % LETTERS);
	p[n] = 0;
	return n;
}
