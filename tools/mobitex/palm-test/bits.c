/* MbxTest: bit fields as CTP and CML have them, most significant bit first. UIntV, CTP's variable-length
 * unsigned integer: 0 | 10 + 3 bits | 110 + 6 | 1110 + 16 | 1111 + 32.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

void Put(Bits *b, UInt32 v, Int16 n)
{
	while (n--) {
		if ((v >> n) & 1)
			b->p[b->bit >> 3] |= 0x80 >> (b->bit & 7);
		b->bit++;
	}
}

void PutV(Bits *b, UInt32 v)
{
	if (v == 0) {
		Put(b, 0, 1);
	} else if (v < 8) {
		Put(b, 2, 2);
		Put(b, v, 3);
	} else if (v < 64) {
		Put(b, 6, 3);
		Put(b, v, 6);
	} else if (v < 65536UL) {
		Put(b, 14, 4);
		Put(b, v, 16);
	} else {
		Put(b, 15, 4);
		Put(b, v, 32);
	}
}

UInt32 Get(Bits *b, Int16 n)
{
	UInt32 v = 0;

	while (n--) {
		v = (v << 1) | ((b->p[b->bit >> 3] >> (7 - (b->bit & 7))) & 1);
		b->bit++;
	}
	return v;
}

UInt32 GetV(Bits *b)
{
	if (!Get(b, 1))
		return 0;
	if (!Get(b, 1))
		return Get(b, 3);
	if (!Get(b, 1))
		return Get(b, 6);
	if (!Get(b, 1))
		return Get(b, 16);
	return Get(b, 32);
}

/* To the next whole byte */
void Align(Bits *b)
{
	b->bit = (b->bit + 7) & ~7;
}
