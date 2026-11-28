/*
 * ERMES optional 7-bit codepage, Cyrillic (character set indicator 00101).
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
 * Charset:  cyrillic
 *
 * ETS 300 133-2 ed.2 (November 1997) Annex B, Table B.13 p.62-63 (each code by name and ISO 10646
 * row/column, the column decimal: row 04 column 144 = U+0490) and its grid Table B.14 p.64:
 * "Optional character set for alphanumeric paging (character set indicator 00101)". Russian,
 * Ukrainian (Є І Ї Ґ є і ї ґ), Byelorussian (Ў ў) and Serbian/Macedonian letters. Sent with the
 * indication AII 1, AIT 100, AIN 0010 (ETS 300 133-4 Table 15 p.22).
 *
 * (ed.2) An edition 2 feature: the 11 bit indication is ETS 300 133-4 ed.2 (1997) Fig.13; edition
 * 1 (1992) has a 5 bit AIF there and no sets defined. The ERMES program sends it only with the
 * type alpha2 (to receivers with edition=2 in its book).
 *
 * 0x11 DC1 is the End Of Message character (B.14 note 1) and 0x1B ESCAPE a control: no glyph,
 * as in the standard set. LF (0x0A) and CR (0x0D) as there. No "$", "&", "@", "_" and no Latin
 * letters: the table has none, and no look-alike aliases are taken (a Latin letter has no code).
 * 0x2D: the name HYPHEN-MINUS of B.13 is taken (B.14 draws a dash).
 */

#include "pager_charset.h"

static const pager_charset_entry entries[128] = {
	/* 0x00 */ { "Ђ" },        /* U+0402 */
	/* 0x01 */ { "Ѓ" },        /* U+0403 */
	/* 0x02 */ { "ѓ" },        /* U+0453 */
	/* 0x03 */ { "Љ" },        /* U+0409 */
	/* 0x04 */ { "Њ" },        /* U+040A */
	/* 0x05 */ { "Ќ" },        /* U+040C */
	/* 0x06 */ { "Ћ" },        /* U+040B */
	/* 0x07 */ { "Џ" },        /* U+040F */
	/* 0x08 */ { "ђ" },        /* U+0452 */
	/* 0x09 */ { "љ" },        /* U+0459 */
	/* 0x0A */ { "␊", "\n" },  /* U+240A, LINE FEED */
	/* 0x0B */ { "њ" },        /* U+045A */
	/* 0x0C */ { "ќ" },        /* U+045C */
	/* 0x0D */ { "␍", "\r" },  /* U+240D, CARRIAGE RETURN */
	/* 0x0E */ { "ћ" },        /* U+045B */
	/* 0x0F */ { "џ" },        /* U+045F */
	/* 0x10 */ { "Ў" },        /* U+040E */
	/* 0x11 */ { NULL },       /* DC1 = EOM, End Of Message */
	/* 0x12 */ { "ў" },        /* U+045E */
	/* 0x13 */ { "Ј" },        /* U+0408 */
	/* 0x14 */ { "Ґ" },        /* U+0490 */
	/* 0x15 */ { "Ё" },        /* U+0401 */
	/* 0x16 */ { "Є" },        /* U+0404 */
	/* 0x17 */ { "Ї" },        /* U+0407 */
	/* 0x18 */ { "І" },        /* U+0406 */
	/* 0x19 */ { "і" },        /* U+0456 */
	/* 0x1A */ { "ґ" },        /* U+0491 */
	/* 0x1B */ { "␛", "\x1b" },  /* U+241B, ESCAPE (also <0x1B>) */
	/* 0x1C */ { "ё" },        /* U+0451 */
	/* 0x1D */ { "є" },        /* U+0454 */
	/* 0x1E */ { "ј" },        /* U+0458 */
	/* 0x1F */ { "Ѕ" },        /* U+0405 */
	/* 0x20 */ { " " },
	/* 0x21 */ { "!" },
	/* 0x22 */ { "\"" },
	/* 0x23 */ { "#" },
	/* 0x24 */ { "ѕ" },        /* U+0455 */
	/* 0x25 */ { "%" },
	/* 0x26 */ { "ї" },        /* U+0457 */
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
	/* 0x40 */ { "А" },        /* U+0410 */
	/* 0x41 */ { "Б" },
	/* 0x42 */ { "В" },
	/* 0x43 */ { "Г" },
	/* 0x44 */ { "Д" },
	/* 0x45 */ { "Е" },
	/* 0x46 */ { "Ж" },
	/* 0x47 */ { "З" },
	/* 0x48 */ { "И" },
	/* 0x49 */ { "Й" },
	/* 0x4A */ { "К" },
	/* 0x4B */ { "Л" },
	/* 0x4C */ { "М" },
	/* 0x4D */ { "Н" },
	/* 0x4E */ { "О" },
	/* 0x4F */ { "П" },
	/* 0x50 */ { "Р" },
	/* 0x51 */ { "С" },
	/* 0x52 */ { "Т" },
	/* 0x53 */ { "У" },
	/* 0x54 */ { "Ф" },
	/* 0x55 */ { "Х" },
	/* 0x56 */ { "Ц" },
	/* 0x57 */ { "Ч" },
	/* 0x58 */ { "Ш" },
	/* 0x59 */ { "Щ" },
	/* 0x5A */ { "Ъ" },
	/* 0x5B */ { "Ы" },
	/* 0x5C */ { "Ь" },
	/* 0x5D */ { "Э" },
	/* 0x5E */ { "Ю" },
	/* 0x5F */ { "Я" },        /* U+042F */
	/* 0x60 */ { "а" },        /* U+0430 */
	/* 0x61 */ { "б" },
	/* 0x62 */ { "в" },
	/* 0x63 */ { "г" },
	/* 0x64 */ { "д" },
	/* 0x65 */ { "е" },
	/* 0x66 */ { "ж" },
	/* 0x67 */ { "з" },
	/* 0x68 */ { "и" },
	/* 0x69 */ { "й" },
	/* 0x6A */ { "к" },
	/* 0x6B */ { "л" },
	/* 0x6C */ { "м" },
	/* 0x6D */ { "н" },
	/* 0x6E */ { "о" },
	/* 0x6F */ { "п" },
	/* 0x70 */ { "р" },
	/* 0x71 */ { "с" },
	/* 0x72 */ { "т" },
	/* 0x73 */ { "у" },
	/* 0x74 */ { "ф" },
	/* 0x75 */ { "х" },
	/* 0x76 */ { "ц" },
	/* 0x77 */ { "ч" },
	/* 0x78 */ { "ш" },
	/* 0x79 */ { "щ" },
	/* 0x7A */ { "ъ" },
	/* 0x7B */ { "ы" },
	/* 0x7C */ { "ь" },
	/* 0x7D */ { "э" },
	/* 0x7E */ { "ю" },
	/* 0x7F */ { "я" },        /* U+044F */
};

const struct pager_charset pager_charset_ermes_generic_generic_cyrillic = {
	.protocol  = "ermes",
	.vendor    = "generic",
	.model     = "generic",
	.charset   = "cyrillic",
	.code_bits = 7,
	.num_codes = 128,
	.entries   = entries,
};
