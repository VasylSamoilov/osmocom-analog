/*
 * ERMES standard 7-bit codepage (character set indicator 00000).
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Protocol: ermes
 * Vendor:   generic
 * Model:    generic
 * Charset:  standard
 *
 * ETS 300 133-2 ed.2 (November 1997) Annex B, Table B.3 p.47-48: "The ERMES character set
 * for alphanumeric paging", 128 codes, each given by name and ISO 10646 row/column.
 * The basic set of editions 1 and 2 of ETS 300 133-4, sent without an indication (types alpha
 * and alpha2 of the ERMES program).
 * 0x11 DC1 is the End Of Message character (ETS 300 133-4 §5.5.4) and 0x1B ESCAPE a
 * control: no glyph. LF (0x0A) and CR (0x0D) are the controls of B.2.
 *
 * 0x19: the table names it GREEK SMALL LETTER THETA but gives row 3 column 181 (U+03B5,
 * epsilon); the name is taken (U+03B8). The same table gives 0x17 GREEK SMALL LETTER PSI
 * (U+03C8) and 0x16 GREEK CAPITAL LETTER PI (U+03A0) as printed.
 */

#include "pager_charset.h"

static const pager_charset_entry entries[128] = {
	/* 0x00 */ { "@" },
	/* 0x01 */ { "£" },
	/* 0x02 */ { "$" },
	/* 0x03 */ { "¥" },
	/* 0x04 */ { "è" },
	/* 0x05 */ { "é" },
	/* 0x06 */ { "ù" },
	/* 0x07 */ { "ì" },
	/* 0x08 */ { "ò" },
	/* 0x09 */ { "ç" },
	/* 0x0A */ { "␊", "\n" },  /* U+240A, LINE FEED */
	/* 0x0B */ { "Ø" },
	/* 0x0C */ { "ø" },
	/* 0x0D */ { "␍", "\r" },  /* U+240D, CARRIAGE RETURN */
	/* 0x0E */ { "Å" },
	/* 0x0F */ { "å" },
	/* 0x10 */ { "Δ" },
	/* 0x11 */ { NULL },       /* DC1 = EOM, End Of Message */
	/* 0x12 */ { "Φ" },
	/* 0x13 */ { "Γ" },
	/* 0x14 */ { "Λ" },
	/* 0x15 */ { "Ω" },
	/* 0x16 */ { "Π" },
	/* 0x17 */ { "ψ" },
	/* 0x18 */ { "Σ" },
	/* 0x19 */ { "θ" },
	/* 0x1A */ { "Ξ" },
	/* 0x1B */ { "␛", "\x1b" },  /* U+241B, ESCAPE (also <0x1B>) */
	/* 0x1C */ { "Æ" },
	/* 0x1D */ { "æ" },
	/* 0x1E */ { "ß" },
	/* 0x1F */ { "É" },
	/* 0x20 */ { " " },
	/* 0x21 */ { "!" },
	/* 0x22 */ { "\"" },
	/* 0x23 */ { "#" },
	/* 0x24 */ { "¤" },
	/* 0x25 */ { "%" },
	/* 0x26 */ { "&" },
	/* 0x27 */ { "'" },
	/* 0x28 */ { "(" },
	/* 0x29 */ { ")" },
	/* 0x2A */ { "*" },
	/* 0x2B */ { "+" },
	/* 0x2C */ { "," },
	/* 0x2D */ { "-" },
	/* 0x2E */ { "." },
	/* 0x2F */ { "/" },
	/* 0x30 */ { "0" },
	/* 0x31 */ { "1" },
	/* 0x32 */ { "2" },
	/* 0x33 */ { "3" },
	/* 0x34 */ { "4" },
	/* 0x35 */ { "5" },
	/* 0x36 */ { "6" },
	/* 0x37 */ { "7" },
	/* 0x38 */ { "8" },
	/* 0x39 */ { "9" },
	/* 0x3A */ { ":" },
	/* 0x3B */ { ";" },
	/* 0x3C */ { "<" },
	/* 0x3D */ { "=" },
	/* 0x3E */ { ">" },
	/* 0x3F */ { "?" },
	/* 0x40 */ { "¡" },
	/* 0x41 */ { "A" },
	/* 0x42 */ { "B" },
	/* 0x43 */ { "C" },
	/* 0x44 */ { "D" },
	/* 0x45 */ { "E" },
	/* 0x46 */ { "F" },
	/* 0x47 */ { "G" },
	/* 0x48 */ { "H" },
	/* 0x49 */ { "I" },
	/* 0x4A */ { "J" },
	/* 0x4B */ { "K" },
	/* 0x4C */ { "L" },
	/* 0x4D */ { "M" },
	/* 0x4E */ { "N" },
	/* 0x4F */ { "O" },
	/* 0x50 */ { "P" },
	/* 0x51 */ { "Q" },
	/* 0x52 */ { "R" },
	/* 0x53 */ { "S" },
	/* 0x54 */ { "T" },
	/* 0x55 */ { "U" },
	/* 0x56 */ { "V" },
	/* 0x57 */ { "W" },
	/* 0x58 */ { "X" },
	/* 0x59 */ { "Y" },
	/* 0x5A */ { "Z" },
	/* 0x5B */ { "Ä" },
	/* 0x5C */ { "Ö" },
	/* 0x5D */ { "Ñ" },
	/* 0x5E */ { "Ü" },
	/* 0x5F */ { "§" },
	/* 0x60 */ { "¿" },
	/* 0x61 */ { "a" },
	/* 0x62 */ { "b" },
	/* 0x63 */ { "c" },
	/* 0x64 */ { "d" },
	/* 0x65 */ { "e" },
	/* 0x66 */ { "f" },
	/* 0x67 */ { "g" },
	/* 0x68 */ { "h" },
	/* 0x69 */ { "i" },
	/* 0x6A */ { "j" },
	/* 0x6B */ { "k" },
	/* 0x6C */ { "l" },
	/* 0x6D */ { "m" },
	/* 0x6E */ { "n" },
	/* 0x6F */ { "o" },
	/* 0x70 */ { "p" },
	/* 0x71 */ { "q" },
	/* 0x72 */ { "r" },
	/* 0x73 */ { "s" },
	/* 0x74 */ { "t" },
	/* 0x75 */ { "u" },
	/* 0x76 */ { "v" },
	/* 0x77 */ { "w" },
	/* 0x78 */ { "x" },
	/* 0x79 */ { "y" },
	/* 0x7A */ { "z" },
	/* 0x7B */ { "ä" },
	/* 0x7C */ { "ö" },
	/* 0x7D */ { "ñ" },
	/* 0x7E */ { "ü" },
	/* 0x7F */ { "à" },
};

const struct pager_charset pager_charset_ermes_generic_generic_standard = {
	.protocol  = "ermes",
	.vendor    = "generic",
	.model     = "generic",
	.charset   = "standard",
	.code_bits = 7,
	.num_codes = 128,
	.entries   = entries,
};
