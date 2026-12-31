#!/usr/bin/env python3
"""CML (Compressed Markup Language) writer for Palm Web Clipping, and an HTML-subset converter.

Format: docs/mobitex/11-cml-clipper.md section 3; tag numbers from the SDK's CMLConst.h. A 5-bit
document (the only kind Clipper asks for):
  characters: 0 end tag / end of string, 1 tag (F(8) number), 2 one 8-bit char, 3 paragraph break,
              4 line break, 5 space, 6..31 'a'..'z'; tag 0x70 = run of 8-bit chars ended by 0x00
  attributes: Bool 1 bit, Fixed(n) n bits, U8/U16/UIntV = UIntV, colours F(8), TextZ = chars + 0
  document:   TextZ title, then content, then tag 0x71 (CMLEnd; without it the page is incomplete)
"""
import datetime
import html.parser
import os
import re
import unicodedata
from dataclasses import dataclass
from typing import Optional
from urllib.parse import urljoin

import bitstream

CHAR_END = 0
CHAR_TAG = 1
CHAR_ESCAPE = 2
CHAR_PARAGRAPH = 3
CHAR_LINE_BREAK = 4
CHAR_SPACE = 5
LETTER_OFFSET = 0x5B          # 'a' is character 6
CHAR_BITS = 5
TAG_BITS = 8
RUN_MIN = 2                   # 8-bit characters in a row sent as a run rather than one by one

# tag numbers (CMLConst.h enum CMLTag)
TAGS = dict(anchor=0x00, bgcolor=0x01, textcolor=0x02, linkcolor=0x03, textsize=0x04, bold=0x05, italic=0x06,
            underline=0x07, align=0x08, hr=0x09, h1=0x0A, blockquote=0x10, link=0x11, address=0x12,
            strike=0x13, mono=0x14, sub=0x15, sup=0x16, clear=0x17, history=0x18, isindex=0x19, ol=0x1A,
            ul=0x1B, dl=0x1C, licustom=0x1D, li=0x1E, dt=0x1F, dd=0x20, form=0x21, text=0x22, password=0x23,
            radio=0x24, checkbox=0x25, submit=0x26, reset=0x27, hidden=0x28, textarea=0x29, select=0x2A,
            option=0x2B, optioncustom=0x2C, date=0x2D, time=0x2E, table=0x2F, tr=0x30, caption=0x31, td=0x32,
            th=0x33, image=0x34, run8=0x70, end=0x71)
TAG_NAMES = {number: name for name, number in TAGS.items()}
TAG_NAMES.update({TAGS['h1'] + level: 'h%d' % (level + 1) for level in range(1, 6)})
ALIGN = dict(left=0, center=1, right=2)
VALIGN = dict(top=0, middle=1, bottom=2)
ALIGN_NONE = 3                # CmlAlignEnum / CmlVAlignEnum: not given
ALIGN_BITS = 2
TEXTSIZE_BITS = 3
LIST_KIND_BITS = 3
# list kinds (CmlListEnum)
LIST_DISC, LIST_SQUARE, LIST_CIRCLE = 0, 1, 2
LIST_NUMBERS, LIST_LOWER, LIST_UPPER, LIST_ROMAN_LOWER, LIST_ROMAN_UPPER = 3, 4, 5, 6, 7
LIST_ITEM_KIND, LIST_ITEM_VALUE = 0x1, 0x2
LIST_ITEM_FLAG_BITS = 2

HR_SIZE_WIDTH = 0x01          # size and width follow
HR_ALIGN_SHIFT = 1            # the alignment (left 0, center 1, right 2, none 3) in bits 1-2
HR_NOSHADE = 0x08
HR_PERCENT = 0x10             # the width is a percentage, F(8)
HR_FLAG_BITS = 5
HR_WIDTH_PIXELS = 160
HR_WIDTH_PERCENT = 100

LINK_BUTTON = 0x001
LINK_TITLE = 0x002
LINK_PAGE = 0x004             # a page of the PQA: U index
LINK_FRAGMENT = 0x008
LINK_HTTPS = 0x010
LINK_HREF = 0x020
LINK_LOCAL = 0x040            # a fragment of this page
LINK_LOCAL_REF = 0x100        # handled on the device (PQA page, file:, mailto:, palm:): no over-the-air mark
LINK_BINARY = 0x200           # a file: Palm OS 3.5 asks for it unconverted (ctpConvNone) and stores it
LINK_FLAG_BITS = 10
LOCAL_SCHEMES = ('file:', 'mailto:', 'palm:', 'palmcall:')

IMAGE_EMBEDDED = 0x01         # a Palm OS bitmap follows, byte-aligned
IMAGE_ALIGN = 0x02
IMAGE_BORDER = 0x04
IMAGE_HSPACE = 0x08
IMAGE_VSPACE = 0x10
IMAGE_SRC = 0x20
IMAGE_ALT = 0x40
IMAGE_PQA_INDEX = 0x80
IMAGE_FLAG_BITS = 8
IMAGE_ALIGN_BITS = 3

TABLE_ALIGN, TABLE_WIDTH, TABLE_BORDER, TABLE_SPACING, TABLE_PADDING = 0x01, 0x02, 0x04, 0x08, 0x10
TABLE_KEEP_ROW, TABLE_KEEP_COLUMN = 0x20, 0x40
TABLE_FLAG_BITS = 7
CELL_ALIGN, CELL_VALIGN, CELL_COLSPAN, CELL_ROWSPAN = 0x01, 0x02, 0x04, 0x08
CELL_HEIGHT, CELL_WIDTH, CELL_NOWRAP = 0x10, 0x20, 0x40
CELL_FLAG_BITS = 7

FORM_FLAGS = 1                # the form has an action
FORM_FLAG_BITS = 3
INPUT_NAME, INPUT_VALUE = 0x1, 0x2
CHOICE_NAME, CHOICE_VALUE, CHOICE_CHECKED, CHOICE_TEXT = 0x1, 0x2, 0x4, 0x8
CHOICE_FLAG_BITS = 4
SUBMIT_NAME, SUBMIT_VALUE = 0x1, 0x2
SELECT_NAME, SELECT_MULTIPLE = 0x1, 0x2
OPTION_SELECTED, OPTION_VALUE = 0x1, 0x2

BITMAP_MAX_WIDTH = 153        # pixels a picture may have across the screen
DEPTH_GREY = 2                # bits of a pixel of four greys
PHOTO_COLOURS = 256           # a picture with more distinct colours is a photo and is dithered
BITMAP_CELL_MAX_WIDTH = 76    # pixels a web picture may have in a table cell: two fit side by side
BITMAP_COMPRESSED = 0x8000    # BitmapFlagsType compressed: scanline compression
BITMAP_VERSION = 1
BITMAP_HEADER = 16            # bytes of a BitmapType header without a colour table
BITMAP_HAS_COLOUR_TABLE = 0x40   # in the high byte of the flags
BITMAP_VERSION_2 = 2          # the version with compressionType (header byte 13)
BITMAP_SCANLINE, BITMAP_RLE, BITMAP_PACKBITS = 0, 1, 2   # BitmapCompressionType
RLE_RUN_MAX = 255             # bytes one RLE pair repeats
PACKBITS_MAX = 127            # bytes of one PackBits packet (the decoder also takes 128 literal bytes)
# version 2 bitmaps for Palm OS 4.1 (ELAINE_BITMAP_V2): every picture in one compression, or the
# shortest form of each
BITMAP_V2_MODES = {'rle': (BITMAP_RLE,), 'packbits': (BITMAP_PACKBITS,),
                   'auto': (BITMAP_RLE, BITMAP_PACKBITS)}


def _five(c):
    return c == ' ' or 'a' <= c <= 'z'


# Palm OS Latin is code page 1252 (SDK CharLatin.h) except for these: the euro sign at 0x80 is a numeric
# space up to Palm OS 3.2, 0x8E and 0x9E are undefined
PALM_NOT_IN_LATIN = {'\u20ac': 'EUR', '\u017d': 'Z', '\u017e': 'z'}


def palm_bytes(text):
    """text in the Palm OS Latin encoding; a character outside it as its letter without accents if it has
    one, else '?'"""
    out = bytearray()
    for character in text:
        shown = PALM_NOT_IN_LATIN.get(character, character)
        try:
            out += shown.encode('cp1252')
        except UnicodeEncodeError:
            out += unicodedata.normalize('NFKD', shown).encode('cp1252', 'ignore') or b'?'
    return bytes(out)


class CML:
    """Builds one 5-bit CML document. Elements that 'push' (bold, link, table, form, ...) are closed
    with end()."""

    def __init__(self, title=''):
        self.w = bitstream.BitWriter()
        self.textz(title)

    # ---- characters ----
    def _eight_bit(self, chunk):
        """Characters outside the 5-bit set: a run, or each escaped"""
        if len(chunk) >= RUN_MIN and not any(b in (CHAR_END, CHAR_TAG, CHAR_ESCAPE) for b in chunk):
            self.tag('run8')
            self.w.put_bytes(chunk)
            self.w.put(0, 8)
            return
        for b in chunk:
            self.w.put(CHAR_ESCAPE, CHAR_BITS)
            self.w.put(b, 8)

    def text(self, s):
        i = 0
        while i < len(s):
            c = s[i]
            if c == '\n':
                self.w.put(CHAR_LINE_BREAK, CHAR_BITS)
                i += 1
            elif _five(c):
                self.w.put(CHAR_SPACE if c == ' ' else ord(c) - LETTER_OFFSET, CHAR_BITS)
                i += 1
            else:
                j = i
                while j < len(s) and not _five(s[j]) and s[j] != '\n':
                    j += 1
                self._eight_bit(palm_bytes(s[i:j]).replace(b'\x0a', b''))
                i = j

    def textz(self, s):
        self.text(s.replace('\n', ' ') if s else s)
        self.w.put(CHAR_END, CHAR_BITS)

    def para(self):
        self.w.put(CHAR_PARAGRAPH, CHAR_BITS)

    def br(self):
        self.w.put(CHAR_LINE_BREAK, CHAR_BITS)

    def tag(self, name):
        self.w.put(CHAR_TAG, CHAR_BITS)
        self.w.put(TAGS[name] if isinstance(name, str) else name, TAG_BITS)

    def end(self):
        self.w.put(CHAR_END, CHAR_BITS)

    def finish(self):
        self.tag('end')
        return self.w.getvalue()

    # ---- simple tags ----
    def bold(self):
        self.tag('bold')

    def italic(self):
        self.tag('italic')

    def underline(self):
        self.tag('underline')

    def strike(self):
        self.tag('strike')

    def mono(self):
        self.tag('mono')

    def sub(self):
        self.tag('sub')

    def sup(self):
        self.tag('sup')

    def blockquote(self):
        self.tag('blockquote')

    def address(self):
        self.tag('address')

    def anchor(self, name):
        self.tag('anchor')
        self.textz(name)

    def color(self, which, red, green, blue):
        """which: 'bgcolor' or 'textcolor'"""
        self.tag(which)
        for value in (red, green, blue):
            self.w.put(value, 8)

    def textsize(self, size):
        """1..7, 3 = normal"""
        self.tag('textsize')
        self.w.put(size, TEXTSIZE_BITS)

    def align(self, a):
        self.tag('align')
        self.w.put(ALIGN.get(a, a) if isinstance(a, str) else a, ALIGN_BITS)

    def heading(self, level, align=None):
        """Pushes"""
        self.tag(TAGS['h1'] + level - 1)
        self.w.put(1 if align is not None else 0, 1)
        if align is not None:
            self.w.put(ALIGN.get(align, 0), ALIGN_BITS)

    def hr(self, width=None, percent=False, size=None, align=None, noshade=False):
        flags = (HR_SIZE_WIDTH if (width is not None or size is not None) else 0) | \
            (HR_NOSHADE if noshade else 0) | (HR_PERCENT if percent else 0)
        if align is not None:
            flags |= (ALIGN.get(align, 0) & 3) << HR_ALIGN_SHIFT
        self.tag('hr')
        self.w.put(flags, HR_FLAG_BITS)
        if flags & HR_SIZE_WIDTH:
            self.w.uintv(size or 1)
            if percent:
                self.w.put(width or HR_WIDTH_PERCENT, 8)
            else:
                self.w.uintv(width or HR_WIDTH_PIXELS)

    def clear(self, v=0):
        self.tag('clear')
        self.w.put(v, 2)

    def history(self, text):
        self.tag('history')
        self.textz(text)

    def link(self, href=None, page=None, fragment=None, title=None, button=False,  # noqa: PLR0913
             binary=False):
        """Pushes. button: drawn as a rounded button instead of underlined text. binary: the target is a
        file to store, not a page"""
        flags = (LINK_BUTTON if button else 0) | (LINK_TITLE if title else 0) | (LINK_BINARY if binary else 0)
        if page is not None:
            flags |= LINK_LOCAL_REF | LINK_PAGE | (LINK_FRAGMENT if fragment else 0)
        elif href is not None:
            flags |= LINK_HREF | (LINK_HTTPS if href.startswith('https:') else 0) | \
                (LINK_LOCAL_REF if href.startswith(LOCAL_SCHEMES) else 0)
        elif fragment is not None:
            flags |= LINK_LOCAL | LINK_FRAGMENT
        self.tag('link')
        self.w.put(flags, LINK_FLAG_BITS)
        if flags & LINK_LOCAL:
            if flags & LINK_FRAGMENT:
                self.textz(fragment)
        elif flags & LINK_PAGE:
            self.w.uintv(page)
            if flags & LINK_FRAGMENT:
                self.textz(fragment)
        elif flags & LINK_HREF:
            self.textz(href)
        if flags & LINK_TITLE:
            self.textz(title)

    def image(self, bitmap=None, src=None, alt=None, pqa_index=None, align=None,  # noqa: PLR0913
              border=None, hspace=None, vspace=None):
        """The Image tag: each argument given is one of its attributes. align: CmlIAlignEnum (0 left and
        2 right float with the text around it, 1 centre, 3 top, 4 middle, 5 bottom). border: the Palm
        VII draws a 1-pixel frame for any value but 0, outside the picture's line, so the next line
        covers its bottom edge unless a paragraph break follows."""
        flags = (IMAGE_PQA_INDEX if pqa_index is not None else 0) | \
            (IMAGE_ALIGN if align is not None else 0) | (IMAGE_BORDER if border is not None else 0) | \
            (IMAGE_HSPACE if hspace is not None else 0) | (IMAGE_VSPACE if vspace is not None else 0) | \
            (IMAGE_SRC if src else 0) | (IMAGE_ALT if alt else 0) | (IMAGE_EMBEDDED if bitmap else 0)
        self.tag('image')
        self.w.put(flags, IMAGE_FLAG_BITS)
        for flag, value in ((IMAGE_PQA_INDEX, pqa_index), (IMAGE_ALIGN, align), (IMAGE_BORDER, border),
                            (IMAGE_HSPACE, hspace), (IMAGE_VSPACE, vspace)):
            if flags & flag:
                if flag == IMAGE_ALIGN:
                    self.w.put(value, IMAGE_ALIGN_BITS)
                else:
                    self.w.uintv(value)
        if flags & IMAGE_SRC:
            self.textz(src)
        if flags & IMAGE_ALT:
            self.textz(alt)
        if bitmap:
            self.w.align()                    # the document starts byte-aligned
            self.w.put_bytes(bitmap)

    # ---- lists ----
    def ol(self, kind=LIST_NUMBERS, start=1):
        """Pushes. The list carries the first number minus 1."""
        self.tag('ol')
        self.w.put(kind, LIST_KIND_BITS)
        self.w.uintv(start - 1)

    def ul(self, kind=LIST_DISC):
        """Pushes"""
        self.tag('ul')
        self.w.put(kind, LIST_KIND_BITS)

    def dl(self):
        self.tag('dl')

    def li(self, kind=None, value=None):
        """An item; kind (a LIST_ constant) or value (its number) override the list's"""
        if kind is None and value is None:
            self.tag('li')
            return
        self.tag('licustom')
        flags = (LIST_ITEM_KIND if kind is not None else 0) | (LIST_ITEM_VALUE if value is not None else 0)
        self.w.put(flags, LIST_ITEM_FLAG_BITS)
        if kind is not None:
            self.w.put(kind, LIST_KIND_BITS)
        if value is not None:
            self.w.uintv(value - 1)

    def dt(self):
        self.tag('dt')

    def dd(self):
        self.tag('dd')

    # ---- tables (no nesting) ----
    def table(self, align=None, width=None, border=None, spacing=None, padding=None):
        """Pushes"""
        flags = (TABLE_ALIGN if align is not None else 0) | (TABLE_WIDTH if width is not None else 0) | \
            (TABLE_BORDER if border is not None else 0) | (TABLE_SPACING if spacing is not None else 0) | \
            (TABLE_PADDING if padding is not None else 0)
        self.tag('table')
        self.w.put(flags, TABLE_FLAG_BITS)
        if flags & TABLE_ALIGN:
            self.w.put(ALIGN.get(align, 0), ALIGN_BITS)
        for flag, value in ((TABLE_WIDTH, width), (TABLE_BORDER, border), (TABLE_SPACING, spacing),
                            (TABLE_PADDING, padding)):
            if flags & flag:
                self.w.uintv(value)

    def tr(self, align=None, valign=None):
        """Pushes. align, valign: for all cells of the row (both are sent when one is given)"""
        self.tag('tr')
        self.w.put(1 if align or valign else 0, 1)
        if align or valign:
            self.w.put(ALIGN.get(align, ALIGN_NONE), ALIGN_BITS)
            self.w.put(VALIGN.get(valign, ALIGN_NONE), ALIGN_BITS)

    def caption(self):
        """Pushes"""
        self.tag('caption')
        self.w.put(0, 1)

    def td(self, header=False, align=None, colspan=None, width=None, valign=None, rowspan=None,  # noqa: PLR0913
           height=None, nowrap=False):
        """Pushes. header: a header cell, drawn bold; nowrap: the text is not wrapped"""
        flags = (CELL_ALIGN if align is not None else 0) | (CELL_VALIGN if valign is not None else 0) | \
            (CELL_COLSPAN if colspan else 0) | (CELL_ROWSPAN if rowspan else 0) | \
            (CELL_HEIGHT if height else 0) | (CELL_WIDTH if width else 0) | (CELL_NOWRAP if nowrap else 0)
        self.tag('th' if header else 'td')
        self.w.put(flags, CELL_FLAG_BITS)
        if flags & CELL_ALIGN:
            self.w.put(ALIGN.get(align, 0), ALIGN_BITS)
        if flags & CELL_VALIGN:
            self.w.put(VALIGN.get(valign, 0), ALIGN_BITS)
        if flags & CELL_COLSPAN:
            self.w.uintv(colspan)
        if flags & CELL_ROWSPAN:
            self.w.uintv(rowspan)
        if flags & CELL_HEIGHT:
            self.w.uintv(height)
        if flags & CELL_WIDTH:
            self.w.uintv(width)

    # ---- forms (standalone, absolute action: no proxy-side form state) ----
    def form(self, action, index=0, post=False):
        """Pushes"""
        self.tag('form')
        self.w.uintv(index)
        self.w.put(FORM_FLAGS, FORM_FLAG_BITS)
        self.w.put(1 if post else 0, 1)
        self.textz('')
        self.textz(action)

    def input_text(self, name, value=None, size=20, maxlength=40, password=False):
        self.tag('password' if password else 'text')
        self.w.uintv(size)
        self.w.uintv(maxlength)
        self.w.put(INPUT_NAME | (INPUT_VALUE if value is not None else 0), 2)
        self.textz(name)
        if value is not None:
            self.textz(value)

    def _choice(self, name, value, text, checked):
        flags = CHOICE_NAME | CHOICE_VALUE | (CHOICE_CHECKED if checked else 0) | (CHOICE_TEXT if text else 0)
        self.w.put(flags, CHOICE_FLAG_BITS)
        self.textz(name)
        self.textz(value)
        if text:
            self.textz(text)

    def radio(self, name, value, text=None, checked=False, kind=0):
        self.tag('radio')
        self.w.uintv(kind)
        self._choice(name, value, text, checked)

    def checkbox(self, name, value, text=None, checked=False):
        self.tag('checkbox')
        self._choice(name, value, text, checked)

    def submit(self, value=None, name=None):
        self.tag('submit')
        self.w.put((SUBMIT_NAME if name else 0) | (SUBMIT_VALUE if value else 0), 2)
        if name:
            self.textz(name)
        if value:
            self.textz(value)

    def reset(self, value=None):
        self.tag('reset')
        self.w.put(1 if value else 0, 1)
        if value:
            self.textz(value)

    def hidden(self, name, value):
        self.tag('hidden')
        self.w.put(INPUT_NAME | INPUT_VALUE, 2)
        self.textz(name)
        self.textz(value)

    def textarea(self, name, text='', rows=3, cols=30):
        self.tag('textarea')
        self.w.uintv(rows)
        self.w.uintv(cols)
        self.w.put(1, 1)
        self.textz(name)
        self.textz(text)

    def select(self, name, size=0, multiple=False):
        """Pushes. size 0: a pop-up list; more: a list showing the items (check boxes when multiple)"""
        self.tag('select')
        self.w.put(SELECT_NAME | (SELECT_MULTIPLE if multiple else 0), 2)
        self.w.uintv(size)
        self.textz(name)

    def option(self, text, value=None, selected=False):
        if value is None and not selected:
            self.tag('option')
            self.textz(text)
            return
        self.tag('optioncustom')
        self.w.put((OPTION_SELECTED if selected else 0) | (OPTION_VALUE if value is not None else 0), 2)
        if value is not None:
            self.textz(value)
        self.textz(text)

    def datepicker(self, name, value=0):
        """value: seconds since 1904-01-01, 0 = today. Sent as name=YYYY-MM-DD."""
        self.tag('date')
        self.w.put(1, 1)
        self.w.uintv(value)
        self.textz(name)

    def timepicker(self, name, value=0):
        """value: seconds since midnight, 0 = now. Sent as name=HH:MM (24 hours)."""
        self.tag('time')
        self.w.put(1, 1)
        self.w.uintv(value)
        self.textz(name)


class CMLError(ValueError):
    pass


class _Recoder:
    """Reads a CML document of one width and writes it again in the other (or the same) width. In an
    8-bit document a character is one byte; Bool is 8 bits, Fixed(n) n rounded up to whole bytes, and
    UIntV, U16 and U8 are 32, 16 and 8 bits (11-cml-clipper.md 3.1). Every value read is kept in tokens.
    os41: the Palm OS 4.1 viewer's layout, which reads an image's hspace and vspace as U8, not UIntV."""

    def __init__(self, data, source_eight, target_eight, os41=False):
        self.r = bitstream.BitReader(data)
        self.w = bitstream.BitWriter()
        self.source_eight = source_eight
        self.target_eight = target_eight
        self.os41 = os41
        self.tokens = []
        self.bitmaps = []         # (byte offset, size) of each embedded bitmap in the source

    # ---- attribute primitives ----
    def _field(self, kind, bits5, bits8):
        """A number of bits5 bits (None: a UIntV) in a 5-bit document and bits8 bits in an 8-bit one"""
        if self.source_eight:
            value = self.r.bits(bits8)
        else:
            value = self.r.uintv() if bits5 is None else self.r.bits(bits5)
        if self.target_eight:
            self.w.put(value, bits8)
        elif bits5 is None:
            self.w.uintv(value)
        else:
            self.w.put(value, bits5)
        self.tokens.append((kind, value))
        return value

    def bool(self):
        return self._field('bool', 1, 8)

    def fixed(self, bits):
        return self._field('fixed', bits, (bits + 7) // 8 * 8)

    def colour(self):
        return self._field('colour', 8, 8)

    def u8(self):
        return self._field('u8', None, 8)

    def u16(self):
        return self._field('u16', None, 16)

    def uintv(self):
        return self._field('uintv', None, 32)

    # ---- characters ----
    def _char(self, code):
        self.w.put(code, 8 if self.target_eight else CHAR_BITS)

    def _literal(self, byte):
        """A character outside the control codes: in a 5-bit document a letter, a space or an escaped byte;
        an 8-bit document cannot carry the bytes of the control codes 0 to 5 as text"""
        self.tokens.append(('char', byte))
        if self.target_eight:
            self._char(byte if byte > CHAR_SPACE else ord('?'))
        elif byte == ord(' '):
            self._char(CHAR_SPACE)
        elif ord('a') <= byte <= ord('z'):
            self._char(byte - LETTER_OFFSET)
        else:
            self._char(CHAR_ESCAPE)
            self.w.put(byte, 8)

    def _run(self):
        """The bytes of an 8-bit run in a 5-bit document, up to the 0 or 1 that ends it; that byte"""
        while True:
            byte = self.r.bits(8)
            if byte in (CHAR_END, CHAR_TAG):
                return byte
            self._literal(byte)

    def _tag(self):
        """The tag after a start code; an 8-bit run of a 5-bit document is read here: None when a 0 ends it"""
        tag = self.r.bits(TAG_BITS)
        if tag != TAGS['run8'] or self.source_eight:
            return tag
        if self._run() == CHAR_END:
            return None
        tag = self.r.bits(TAG_BITS)
        if tag == TAGS['run8']:
            raise CMLError('8-bit run directly after another')
        return tag

    def text(self):
        """Characters up to an end code (returns 0) or a tag other than the 8-bit run (returns the tag)"""
        while True:
            code = self.r.bits(8 if self.source_eight else CHAR_BITS)
            if code == CHAR_TAG:
                tag = self._tag()
                if tag is not None:
                    return tag
            elif code == CHAR_END:
                return CHAR_END
            elif code == CHAR_ESCAPE:
                self._literal(self.r.bits(8))
            elif code in (CHAR_PARAGRAPH, CHAR_LINE_BREAK):
                self.tokens.append(('code', code))
                self._char(code)
            elif code == CHAR_SPACE:
                self._literal(ord(' '))
            elif self.source_eight:
                self._literal(code)
            else:
                self._literal(code + LETTER_OFFSET)

    def textz(self):
        if self.text() != CHAR_END:
            raise CMLError('tag inside a string')
        self.tokens.append(('textz-end', 0))
        self._char(CHAR_END)

    def bitmap(self):
        """ALIGN, then a Palm OS BitmapType, as long as the viewer takes it (11-cml-clipper.md 3.4)"""
        self.r.align()
        self.w.align()
        start = self.r.position // 8
        head = self.r.data[start:start + BITMAP_HEADER]
        if len(head) < BITMAP_HEADER:
            raise CMLError('bitmap header cut')
        if head[6] & 0x80:
            size = int.from_bytes(self.r.data[start + BITMAP_HEADER:start + BITMAP_HEADER + 2], 'big') + \
                BITMAP_HEADER + 2
        else:
            size = int.from_bytes(head[4:6], 'big') * int.from_bytes(head[2:4], 'big') + BITMAP_HEADER
        bitmap = self.r.byte_string(size)
        if len(bitmap) < size:
            raise CMLError('bitmap cut')
        self.bitmaps.append((start, size))
        self.w.put_bytes(bitmap)
        self.tokens.append(('bitmap', bitmap))

    # ---- tags ----
    def _choice(self):
        flags = self.fixed(CHOICE_FLAG_BITS)
        for flag in (CHOICE_NAME, CHOICE_VALUE, CHOICE_TEXT):
            if flags & flag:
                self.textz()

    def _named(self, bits):
        """Fixed(bits) flags 1 name, 2 value; the strings given"""
        flags = self.fixed(bits)
        for flag in (INPUT_NAME, INPUT_VALUE):
            if flags & flag:
                self.textz()

    def _link(self):
        flags = self.fixed(LINK_FLAG_BITS)
        if flags & LINK_LOCAL:
            if flags & LINK_FRAGMENT:
                self.textz()
        elif flags & LINK_PAGE:
            self.u16()
            if flags & LINK_FRAGMENT:
                self.textz()
        elif flags & LINK_HREF:
            self.textz()
        else:
            self.u16()
            self.u16()
        if flags & LINK_TITLE:
            self.textz()

    def _image(self):
        flags = self.fixed(IMAGE_FLAG_BITS)
        if flags & IMAGE_PQA_INDEX:
            self.u16()
        if flags & IMAGE_ALIGN:
            self.fixed(IMAGE_ALIGN_BITS)
        if flags & IMAGE_BORDER:
            self.u8()
        for flag in (IMAGE_HSPACE, IMAGE_VSPACE):
            if flags & flag:
                if self.os41:
                    self.u8()
                else:
                    self.uintv()
        for flag in (IMAGE_SRC, IMAGE_ALT):
            if flags & flag:
                self.textz()
        if flags & IMAGE_EMBEDDED:
            self.bitmap()

    def _hr(self):
        flags = self.fixed(HR_FLAG_BITS)
        if flags & HR_SIZE_WIDTH:
            self.u16()
            if flags & HR_PERCENT:
                self.fixed(8)
            else:
                self.u16()

    def _table(self):
        flags = self.fixed(TABLE_FLAG_BITS)
        if flags & TABLE_ALIGN:
            self.fixed(ALIGN_BITS)
        if flags & TABLE_WIDTH:
            self.u16()
        for flag in (TABLE_BORDER, TABLE_SPACING, TABLE_PADDING, TABLE_KEEP_ROW, TABLE_KEEP_COLUMN):
            if flags & flag:
                self.u8()

    def _cell(self):
        flags = self.fixed(CELL_FLAG_BITS)
        for flag in (CELL_ALIGN, CELL_VALIGN):
            if flags & flag:
                self.fixed(ALIGN_BITS)
        for flag in (CELL_COLSPAN, CELL_ROWSPAN):
            if flags & flag:
                self.u8()
        for flag in (CELL_HEIGHT, CELL_WIDTH):
            if flags & flag:
                self.u16()

    def _form(self):
        self.u16()
        if self.fixed(FORM_FLAG_BITS) & FORM_FLAGS:
            self.bool()
            self.textz()
            self.textz()

    def _colours(self):
        for _ in range(3):
            self.colour()

    def _link_colours(self):
        self.fixed(2)
        self._colours()

    def _text_size(self):
        self.fixed(TEXTSIZE_BITS)

    def _align(self):
        self.fixed(ALIGN_BITS)

    def _heading(self):
        if self.bool():
            self._align()

    def _is_index(self):
        action = self.bool()
        self.textz()
        if action:
            self.textz()

    def _bullet_list(self):
        self.fixed(LIST_KIND_BITS)

    def _numbered_list(self):
        self.fixed(LIST_KIND_BITS)
        self.u16()

    def _list_item(self):
        flags = self.fixed(LIST_ITEM_FLAG_BITS)
        if flags & LIST_ITEM_KIND:
            self.fixed(LIST_KIND_BITS)
        if flags & LIST_ITEM_VALUE:
            self.u16()

    def _text_field(self):
        self.u16()
        self.u16()
        self._named(2)

    def _radio(self):
        self.u16()
        self._choice()

    def _button(self):
        self._named(2)

    def _reset(self):
        if self.fixed(1):
            self.textz()

    def _text_area(self):
        self.u16()
        self.u16()
        if self.fixed(1):
            self.textz()
        self.textz()

    def _select(self):
        flags = self.fixed(2)
        self.u16()
        if flags & SELECT_NAME:
            self.textz()

    def _option_custom(self):
        if self.fixed(2) & OPTION_VALUE:
            self.textz()
        self.textz()

    def _picker(self):
        named = self.fixed(1)
        self.uintv()
        if named:
            self.textz()

    def _row(self):
        if self.bool():
            self._align()
            self._align()

    # what follows each tag that has attributes, by tag name
    LAYOUTS = dict(anchor=textz, history=textz, option=textz, bgcolor=_colours, textcolor=_colours,
                   linkcolor=_link_colours, textsize=_text_size, align=_align, clear=_align, hr=_hr,
                   h1=_heading, h2=_heading, h3=_heading, h4=_heading, h5=_heading, h6=_heading,
                   link=_link, isindex=_is_index, ol=_numbered_list, ul=_bullet_list, licustom=_list_item,
                   form=_form, text=_text_field, password=_text_field, radio=_radio, checkbox=_choice,
                   submit=_button, hidden=_button, reset=_reset, textarea=_text_area, select=_select,
                   optioncustom=_option_custom, date=_picker, time=_picker, table=_table, tr=_row,
                   caption=bool, td=_cell, th=_cell, image=_image)

    def _attributes(self, tag):
        if tag not in TAG_NAMES:
            raise CMLError('tag 0x%02X not known' % tag)
        layout = self.LAYOUTS.get(TAG_NAMES[tag])
        if layout:
            layout(self)

    def document(self):
        """The title, then the content up to CMLEnd"""
        self.textz()
        while True:
            tag = self.text()
            if tag == CHAR_END:
                self.tokens.append(('end', 0))
                self._char(CHAR_END)
                continue
            self.tokens.append(('tag', tag))
            self._char(CHAR_TAG)
            self.w.put(tag, TAG_BITS)
            if tag == TAGS['end']:
                return self.w.getvalue()
            self._attributes(tag)


def recode(data, source_eight=False, target_eight=True, os41=False):
    """(document, tokens): a CML document written again in the target width; the tokens are the values
    read, the same for a document in either width. os41: the layout of the Palm OS 4.1 viewer (_Recoder).
    Raises CMLError or EndOfData for a broken document."""
    recoder = _Recoder(data, source_eight, target_eight, os41)
    return recoder.document(), recoder.tokens


def eight_bit(data, os41=False):
    """A 5-bit CML document as an 8-bit one (compression id 0, CmlConvCML8Bit) for the Palm OS 3.2 and 3.5
    viewers, or with os41 for the Palm OS 4.1 one"""
    return recode(data, os41=os41)[0]


def _scanline_compressed(data, row_bytes):
    """Palm OS scanline compression: per row, for each group of 8 bytes a flag byte (bit 7 = first byte)
    marks the bytes that differ from the row above, and only those bytes follow; every byte of the first
    row is sent (the Palm has no row above it). A 16-bit count of the bytes after it comes first."""
    out = bytearray()
    previous = None
    for start in range(0, len(data), row_bytes):
        row = data[start:start + row_bytes]
        for group in range(0, row_bytes, 8):
            flags = 0
            changed = bytearray()
            for k, byte in enumerate(row[group:group + 8]):
                if previous is None or byte != previous[group + k]:
                    flags |= 0x80 >> k
                    changed.append(byte)
            out.append(flags)
            out += changed
        previous = row
    return len(out).to_bytes(2, 'big') + bytes(out)


def _levels(image, depth, photo=False):
    """Rows of pixel levels, 0 = white up to 1 (depth 1, Pillow's dithering) or 3 (depth 2) = black.
    Depth 2: grey values 0, 85, 170 and 255 give the four levels exactly; others go to the nearest, or
    for a photo are dithered (Floyd-Steinberg) over the four greys."""
    from PIL import Image
    width, height = image.size
    if depth == 1:
        pixels = image.convert('1').load()
        return [[int(pixels[x, y] == 0) for x in range(width)] for y in range(height)]
    if photo:
        palette = Image.new('P', (1, 1))
        palette.putpalette([grey for level in range(4) for grey in (255 - level * 85,) * 3] + [0] * 252 * 3)
        pixels = image.convert('RGB').quantize(palette=palette, dither=Image.Dither.FLOYDSTEINBERG).load()
        return [[pixels[x, y] for x in range(width)] for y in range(height)]
    pixels = image.load()
    return [[((255 - pixels[x, y]) * 6 // 255 + 1) >> 1 for x in range(width)] for y in range(height)]


def picture_is_photo(image):
    """True for a photo: more than PHOTO_COLOURS distinct colours; logos, charts and text have fewer and
    keep sharp edges without dithering"""
    return image.convert('RGB').getcolors(PHOTO_COLOURS) is None


def _grey_image(image):
    """The picture as 8-bit grey; transparent pixels become white"""
    from PIL import Image
    if image.mode in ('RGBA', 'LA', 'PA') or (image.mode == 'P' and 'transparency' in image.info):
        image = image.convert('RGBA')
        white = Image.new('RGBA', image.size, (255, 255, 255, 255))
        image = Image.alpha_composite(white, image)
    return image.convert('L')


def picture_depth(image):
    """1 for a black and white picture (mode '1', or only grey values 0 and 255), else 2"""
    if image.mode == '1':
        return 1
    histogram = _grey_image(image).histogram()
    return 1 if sum(histogram[1:255]) == 0 else 2


def palm_bitmap(path_or_image, max_width=BITMAP_MAX_WIDTH, depth=1, compress=False):
    """A Palm OS BitmapType version 1 (SDK Bitmap.h): width, height, rowBytes, flags, pixelSize, version,
    then 6 bytes of zeros; then the rows in whole 16-bit words, or scanline-compressed.
    depth 1: black and white (Pillow's dithering); depth 2: four grey levels (white, light grey, dark grey,
    black: grey values 255, 170, 85, 0), the way the built-in PQAs keep their pictures; None: 1 for a black
    and white picture, else 2 (picture_depth), decided before any scaling.
    compress: True, False, or None for whichever is smaller."""
    from PIL import Image
    if hasattr(path_or_image, 'size'):
        image = path_or_image
    else:
        with Image.open(path_or_image) as file:
            image = file.copy()
    if depth is None:
        depth = picture_depth(image)
    # a picture scaled before carries the decision made on its original in info['photo']
    photo = depth == DEPTH_GREY and \
        (image.info['photo'] if 'photo' in image.info else picture_is_photo(image))
    image = _grey_image(image)
    if image.size[0] > max_width:
        image = image.resize((max_width, max(1, image.size[1] * max_width // image.size[0])))
    width, height = image.size
    row_bytes = (width * depth + 15) // 16 * 2
    per_byte = 8 // depth
    data = bytearray()
    for levels in _levels(image, depth, photo):
        line = bytearray(row_bytes)
        for x, level in enumerate(levels):
            line[x // per_byte] |= level << (8 - depth * (x % per_byte + 1))
        data += line
    packed = _scanline_compressed(bytes(data), row_bytes)
    if compress is None:
        compress = len(packed) < len(data)
    flags = BITMAP_COMPRESSED if compress else 0
    header = width.to_bytes(2, 'big') + height.to_bytes(2, 'big') + row_bytes.to_bytes(2, 'big') + \
        flags.to_bytes(2, 'big') + bytes([depth, BITMAP_VERSION]) + bytes(6)
    return header + (packed if compress else bytes(data))


def _scanline_expanded(packed, row_bytes, height):
    """The rows of scanline-compressed data (after its 16-bit count)"""
    out = bytearray()
    position = 0
    previous = bytes(row_bytes)
    for _ in range(height):
        row = bytearray(previous)
        for group in range(0, row_bytes, 8):
            flags = packed[position]
            position += 1
            for k in range(min(8, row_bytes - group)):
                if flags & (0x80 >> k):
                    row[group + k] = packed[position]
                    position += 1
        out += row
        previous = row
    return bytes(out)


def _rle(data, row_bytes):
    """Palm OS RLE (compressionType 1): pairs of a count (1 to 255) and the byte repeated, each row on its
    own"""
    out = bytearray()
    for start in range(0, len(data), row_bytes):
        row = data[start:start + row_bytes]
        i = 0
        while i < len(row):
            j = i + 1
            while j < len(row) and row[j] == row[i] and j - i < RLE_RUN_MAX:
                j += 1
            out += bytes([j - i, row[i]])
            i = j
    return bytes(out)


def _packbits(data, row_bytes):
    """Palm OS PackBits (compressionType 2), each row on its own: a count byte n, then n + 1 bytes as they
    are (n 0 to 127), or one byte repeated 1 - n times (n -1 to -127)"""
    out = bytearray()
    for start in range(0, len(data), row_bytes):
        row = data[start:start + row_bytes]
        i = 0
        literal = bytearray()
        while i < len(row):
            j = i + 1
            while j < len(row) and row[j] == row[i] and j - i < PACKBITS_MAX:
                j += 1
            if j - i > 1:
                if literal:
                    out += bytes([len(literal) - 1]) + literal
                    literal = bytearray()
                out += bytes([(1 - (j - i)) & 0xFF, row[i]])
            else:
                literal.append(row[i])
                if len(literal) == PACKBITS_MAX:
                    out += bytes([len(literal) - 1]) + literal
                    literal = bytearray()
            i = j
        if literal:
            out += bytes([len(literal) - 1]) + literal
    return bytes(out)


def bitmap_rows(bitmap):
    """(header, rows) of a BitmapType of version 1 or 2, uncompressed or scanline-compressed; None for
    another compression or a colour table"""
    header = bitmap[:BITMAP_HEADER]
    height, row_bytes = int.from_bytes(header[2:4], 'big'), int.from_bytes(header[4:6], 'big')
    if header[6] & BITMAP_HAS_COLOUR_TABLE:
        return None
    if not header[6] & 0x80:
        return header, bitmap[BITMAP_HEADER:BITMAP_HEADER + height * row_bytes]
    if header[9] >= BITMAP_VERSION_2 and header[13] != BITMAP_SCANLINE:
        return None
    return header, _scanline_expanded(bitmap[BITMAP_HEADER + 2:], row_bytes, height)


def _version_2(header, kind, data):
    """A version 2 bitmap with compressionType kind: the 16-bit count of the bytes after it, then the
    packed rows"""
    row_bytes = int.from_bytes(header[4:6], 'big')
    packed = (_rle if kind == BITMAP_RLE else _packbits)(data, row_bytes)
    return header[:6] + BITMAP_COMPRESSED.to_bytes(2, 'big') + \
        bytes([header[8], BITMAP_VERSION_2, 0, 0, 0, kind]) + bytes(2) + \
        len(packed).to_bytes(2, 'big') + packed


def bitmap_v2(bitmap, compressions):
    """The bitmap for a Palm OS 4.1 viewer: with one compression, in it (version 2); with more, the shortest
    of uncompressed, scanline (version 1) and the version 2 forms. A bitmap that cannot be read stays."""
    rows = bitmap_rows(bitmap)
    if rows is None:
        return bitmap
    header, data = rows
    if len(compressions) == 1:
        return _version_2(header, compressions[0], data)
    row_bytes = int.from_bytes(header[4:6], 'big')
    v1 = header[:6] + bytes(2) + bytes([header[8], BITMAP_VERSION]) + bytes(6)
    scanline = v1[:6] + BITMAP_COMPRESSED.to_bytes(2, 'big') + v1[8:] + _scanline_compressed(data, row_bytes)
    forms = [v1 + data, scanline] + [_version_2(header, kind, data) for kind in compressions]
    return min(forms, key=len)


def repack_bitmaps(data, compressions):
    """A 5-bit CML document with each embedded bitmap made by bitmap_v2; the document as it is if it
    cannot be read"""
    recoder = _Recoder(data, False, False)
    try:
        recoder.document()
    except (CMLError, bitstream.EndOfData):
        return data
    out = bytearray()
    end = 0
    for start, size in recoder.bitmaps:
        out += data[end:start] + bitmap_v2(data[start:start + size], compressions)
        end = start + size
    return bytes(out + data[end:])


def _number(attributes, name, default):
    """A whole-number attribute, default if it is missing or not a number"""
    value = _optional_number(attributes, name)
    return default if value is None else value


def _optional_number(attributes, name):
    """A whole-number attribute, None if it is missing or not a number (also a percentage)"""
    value = attributes.get(name, '').strip()
    return int(value) if value.isdigit() else None


@dataclass
class _Option:
    value: Optional[str]
    selected: bool
    text: str


@dataclass
class _TextArea:
    name: str
    text: str
    rows: int
    cols: int


class _HTML(html.parser.HTMLParser):
    """The HTML subset Web Clipping supports, to CML: the document as a list of CML calls, since the
    title must come first"""
    # one CML call, closed by the end tag
    PUSH = {'b': 'bold', 'strong': 'bold', 'i': 'italic', 'em': 'italic', 'cite': 'italic',
            'dfn': 'italic', 'var': 'italic', 'u': 'underline', 's': 'strike', 'strike': 'strike',
            'tt': 'mono', 'code': 'mono', 'samp': 'mono', 'kbd': 'mono', 'sub': 'sub', 'sup': 'sup',
            'blockquote': 'blockquote', 'address': 'address', 'dl': 'dl', 'caption': 'caption'}
    SIMPLE = {'dt': 'dt', 'dd': 'dd'}    # one CML call, nothing to close
    NOT_SHOWN = ('script', 'style')      # elements whose text is code, not page text
    HEADINGS = ('h1', 'h2', 'h3', 'h4', 'h5', 'h6')
    PREFORMATTED = ('pre', 'xmp', 'listing', 'plaintext')
    TEXTSIZE_MAX = 7
    TEXTSIZE_NORMAL = 3
    OL_TYPES = {'1': LIST_NUMBERS, 'a': LIST_LOWER, 'A': LIST_UPPER, 'i': LIST_ROMAN_LOWER,
                'I': LIST_ROMAN_UPPER}
    LIST_TYPES = dict(OL_TYPES, disc=LIST_DISC, square=LIST_SQUARE, circle=LIST_CIRCLE)
    # the four shades of the Web Clipping Developer's Guide, and their names
    COLOURS = {'black': (0, 0, 0), 'gray': (128, 128, 128), 'grey': (128, 128, 128),
               'silver': (192, 192, 192), 'white': (255, 255, 255)}
    BLACK = (0, 0, 0)
    # CmlIAlignEnum: left and right float, the others sit on the text line
    IMAGE_ALIGN = dict(left=0, center=1, right=2, top=3, middle=4, bottom=5)
    CLEAR = dict(left=0, all=1, right=2)     # CmlClearEnum
    EPOCH_1904 = 1904                        # date picker values count seconds from 1904-01-01
    DAY_S = 86400
    HOUR_S = 3600
    MINUTE_S = 60
    TWO_DIGIT_YEAR_PIVOT = 70                # MM/DD/YY: 70 to 99 are 19xx, the others 20xx

    def __init__(self, base_dir=None, base_url=None, image_loader=None):
        super().__init__(convert_charrefs=True)
        self.image_loader = image_loader  # absolute URL -> Pillow image or None, for pictures not in base_dir
        self.inner_tables = 0         # open tables inside a table, which CML does not have: cells become text
        self.title = ''
        self.in_title = False
        self.body = []
        self.stack = []
        self.base_dir = base_dir
        self.base_url = base_url
        self.form_index = 0
        self.size = self.TEXTSIZE_NORMAL
        self.colour = self.BLACK
        self.fonts = []               # (size, colour) to restore at each open <font>, <big> or <small>
        self.line_start = True        # no text yet since the last line boundary
        self.option = None            # an _Option while in an <option>
        self.textarea = None          # a _TextArea while in a <textarea>
        self.pre = False

    # tags at which a line starts or ends: white space next to them is not shown
    BLOCKS = {'p', 'br', 'li', 'dt', 'dd', 'ul', 'ol', 'dl', 'table', 'tr', 'td', 'th', 'caption', 'form',
              'blockquote', 'address', 'center', 'div', 'hr', 'body', 'head', 'html', 'title',
              'meta'} | set(HEADINGS) | set(PREFORMATTED)

    def ops(self, *op):
        self.body.append(op)

    def push(self, tag, *op):
        self.ops(*op)
        self.stack.append(tag)

    def _line_boundary(self):
        """White space at the end of the text before a line boundary is not shown"""
        if self.body and self.body[-1][0] == 'text' and not self.pre:
            text = self.body[-1][1].rstrip(' ')
            if text:
                self.body[-1] = ('text', text)
            else:
                self.body.pop()

    def _url(self, url):
        """A relative URL made absolute against the page's own URL; '#name' and schemes are kept"""
        if self.base_url and url is not None and not url.startswith('#'):
            return urljoin(self.base_url, url)
        return url

    def handle_starttag(self, tag, attrs):
        attributes = {name: '' if value is None else value for name, value in attrs}
        if tag in self.BLOCKS:
            self._line_boundary()
            self.line_start = True
        elif tag in ('img', 'input'):
            self.line_start = False
        if self._start_in_inner_table(tag):
            return
        if tag in self.PUSH:
            self.push(tag, self.PUSH[tag])
        elif tag in self.SIMPLE:
            self.ops(self.SIMPLE[tag])
        elif tag in self.HEADINGS:
            self.push(tag, 'heading', int(tag[1]), attributes.get('align'))
        elif tag in self.PREFORMATTED:
            self.push(tag, 'mono')
            self.pre = True
        else:
            handler = getattr(self, '_start_' + tag, None)
            if handler:
                handler(attributes)

    def _start_in_inner_table(self, tag):
        """True for a table inside a table and for its rows and cells: they make no CML, a cell a space"""
        if tag == 'table' and 'table' in self.stack:
            self.inner_tables += 1
            return True
        if tag in ('tr', 'td', 'th') and self.inner_tables:
            if tag != 'tr':
                self.handle_data(' ')
            return True
        return False

    def _start_title(self, _attributes):
        self.in_title = True

    def _start_meta(self, a):
        if a.get('name', '').lower() == 'historylisttext' and a.get('content'):
            self.ops('history', a['content'])

    def _colour(self, value):
        """(red, green, blue) of #RRGGBB or a colour name, None if neither"""
        value = (value or '').strip().lower()
        if value in self.COLOURS:
            return self.COLOURS[value]
        digits = value.lstrip('#')
        if len(digits) == 6:      # noqa: PLR2004 RRGGBB
            try:
                return tuple(int(digits[i:i + 2], 16) for i in (0, 2, 4))
            except ValueError:
                return None
        return None

    def _start_body(self, a):
        background = self._colour(a.get('bgcolor'))
        if background:
            self.ops('color', 'bgcolor', *background)
        text = self._colour(a.get('text'))
        if text:
            self.colour = text
            self.ops('color', 'textcolor', *text)

    def _start_br(self, a):
        clear = self.CLEAR.get(a.get('clear', '').lower())
        if clear is None:
            self.ops('br')
        else:
            self.ops('clear', clear)

    def _start_p(self, a):
        self.ops('para')
        if a.get('align'):
            self.ops('align', a['align'])

    def _start_center(self, a):
        self.ops('align', a.get('align', 'center'))

    def _start_div(self, a):
        if a.get('align'):
            self.ops('align', a['align'])

    def _start_hr(self, a):
        width = a.get('width')
        self.ops('hr', int(width.rstrip('%')) if width else None, bool(width and width.endswith('%')),
                 int(a['size']) if a.get('size') else None,
                 a.get('align', 'center' if width else None), 'noshade' in a)   # HTML centres a narrow rule

    def _font(self, tag, size=None, colour=None):
        """<font>, <big>, <small>: the size and colour until the end tag restores the ones before"""
        self.fonts.append((self.size, self.colour))
        self.stack.append(tag)
        if size is not None and size != self.size:
            self.size = size
            self.ops('textsize', size)
        if colour is not None and colour != self.colour:
            self.colour = colour
            self.ops('color', 'textcolor', *colour)

    def _end_font(self):
        size, colour = self.fonts.pop()
        if size != self.size:
            self.size = size
            self.ops('textsize', size)
        if colour != self.colour:
            self.colour = colour
            self.ops('color', 'textcolor', *colour)

    def _clamped_size(self, value):
        value = value.strip()
        size = self.TEXTSIZE_NORMAL + int(value) if value[:1] in '+-' else int(value)
        return max(1, min(self.TEXTSIZE_MAX, size))

    def _start_font(self, a):
        size = self._clamped_size(a['size']) if a.get('size') else None
        self._font('font', size, self._colour(a.get('color')))

    def _start_big(self, _attributes):
        self._font('big', min(self.TEXTSIZE_MAX, self.size + 1))

    def _start_small(self, _attributes):
        self._font('small', max(1, self.size - 1))

    def _start_ul(self, a):
        self.push('ul', 'ul', self.LIST_TYPES.get(a.get('type', '').lower(), LIST_DISC))

    def _start_ol(self, a):
        self.push('ol', 'ol', self.OL_TYPES.get(a.get('type'), LIST_NUMBERS), int(a.get('start', 1)))

    def _start_li(self, a):
        kind = a.get('type')
        kind = self.LIST_TYPES.get(kind, self.LIST_TYPES.get((kind or '').lower()))
        value = int(a['value']) if a.get('value', '').isdigit() else None
        self.ops('li', kind, value)

    def _start_a(self, a):
        if 'href' in a:
            href = a['href']
            title = a.get('title') or None
            if href.startswith('#'):
                self.ops('link', None, None, href[1:], title, 'button' in a)
            else:
                # Only our own pages (they have a folder) mark files. The href is one of http://test.mobitex/files/:
                # those go whole, a file under pages/ is cut to the 1 KB that Web Clipping names as its limit.
                binary = [True] if 'download' in a and self.base_dir else []
                self.ops('link', self._url(href), None, None, title, 'button' in a, *binary)
            self.stack.append('a')
        elif a.get('name'):
            self.ops('anchor', a['name'])

    def _start_img(self, a):
        bitmap = None
        src = a.get('src')
        if src and self.base_dir and '://' not in src:
            bitmap = palm_bitmap(os.path.join(self.base_dir, src), depth=None, compress=None)
        elif src and self.image_loader:
            image = self.image_loader(self._url(src))
            if image is not None:
                in_cell = 'td' in self.stack or 'th' in self.stack
                bitmap = palm_bitmap(image, BITMAP_CELL_MAX_WIDTH if in_cell else BITMAP_MAX_WIDTH,
                                     depth=None, compress=None)
        self.ops('image', bitmap, None if bitmap else src or None, a.get('alt') or None, None,
                 self.IMAGE_ALIGN.get(a.get('align', '').lower()), _optional_number(a, 'border'),
                 _optional_number(a, 'hspace'), _optional_number(a, 'vspace'))

    @staticmethod
    def _width(a):
        """A width in pixels that fits the screen, None if wider (the Palm then fits the element itself)"""
        width = _optional_number(a, 'width')
        return width if width is not None and width <= BITMAP_MAX_WIDTH else None

    def _start_table(self, a):
        self.push('table', 'table', a.get('align'), self._width(a),
                  _optional_number(a, 'border'), _optional_number(a, 'cellspacing'),
                  _optional_number(a, 'cellpadding'))

    def _start_tr(self, a):
        self.push('tr', 'tr', a.get('align'), a.get('valign'))

    def _cell(self, tag, a):
        self.push(tag, 'td', tag == 'th', a.get('align'), _optional_number(a, 'colspan'),
                  self._width(a), a.get('valign'), _optional_number(a, 'rowspan'),
                  _optional_number(a, 'height'), 'nowrap' in a)

    def _start_td(self, a):
        self._cell('td', a)

    def _start_th(self, a):
        self._cell('th', a)

    def _start_form(self, a):
        action = self._url(a.get('action') or self.base_url or '')
        self.push('form', 'form', action, self.form_index, a.get('method', '').lower() == 'post')
        self.form_index += 1

    def _date_value(self, value):
        """Seconds from 1904-01-01 to MM/DD/YY, 0 (today) if not given or not a date"""
        try:
            month, day, year = (int(part) for part in value.split('/'))
            if year < 100:      # noqa: PLR2004 a two-digit year
                year += 1900 if year >= self.TWO_DIGIT_YEAR_PIVOT else 2000
            return (datetime.date(year, month, day) - datetime.date(self.EPOCH_1904, 1, 1)).days * self.DAY_S
        except ValueError:
            return 0

    def _time_value(self, value):
        """Seconds from midnight to HH:MM (24 hours, or with AM or PM), 0 (now) if not given"""
        match = re.fullmatch(r'\s*(\d{1,2}):(\d{2})\s*:?\s*([AaPp][Mm])?\s*', value)
        if not match:
            return 0
        hour = int(match.group(1)) % 12 if match.group(3) else int(match.group(1))
        if match.group(3) and match.group(3).lower() == 'pm':
            hour += 12
        return hour * self.HOUR_S + int(match.group(2)) * self.MINUTE_S

    def _start_input(self, a):
        kind = a.get('type', 'text').lower()
        name = a.get('name', '')
        if kind in ('text', 'password'):
            self.ops('input_text', name, a.get('value'), _number(a, 'size', 20), _number(a, 'maxlength', 40),
                     kind == 'password')
        elif kind in ('radio', 'checkbox'):
            self.ops(kind, name, a.get('value', '' if kind == 'radio' else 'on'), None, 'checked' in a)
        elif kind == 'submit':
            self.ops('submit', a.get('value'), a.get('name'))
        elif kind == 'reset':
            self.ops('reset', a.get('value'))
        elif kind == 'hidden':
            self.ops('hidden', name, a.get('value', ''))
        elif kind in ('date', 'datepicker'):
            self.ops('datepicker', name, self._date_value(a.get('value', '')))
        elif kind in ('time', 'timepicker'):
            self.ops('timepicker', name, self._time_value(a.get('value', '')))

    def _start_textarea(self, a):
        self.textarea = _TextArea(a.get('name', ''), '', _number(a, 'rows', 3), _number(a, 'cols', 30))

    def _start_select(self, a):
        size = _number(a, 'size', 1)
        self.push('select', 'select', a.get('name', ''), 0 if size <= 1 else size, 'multiple' in a)

    def _start_option(self, a):
        if self.option:
            self._close_option()
        self.option = _Option(a.get('value'), 'selected' in a, '')

    def _close_option(self):
        self.ops('option', self.option.text.strip(), self.option.value, self.option.selected)
        self.option = None

    def handle_endtag(self, tag):
        if tag in self.BLOCKS and not self.pre:
            self._line_boundary()
            self.line_start = True
        if tag in ('table', 'tr', 'td', 'th') and self.inner_tables:
            if tag == 'table':
                self.inner_tables -= 1
            return
        if tag == 'title':
            self.in_title = False
        elif tag == 'option' and self.option:
            self._close_option()
        elif tag == 'textarea' and self.textarea:
            area = self.textarea
            self.ops('textarea', area.name, area.text, area.rows, area.cols)
            self.textarea = None
        elif tag != 'p' and tag in self.stack:
            if tag == 'select' and self.option:
                self._close_option()
            self._close(tag)

    def _close(self, tag):
        """Ends the open elements down to and including tag"""
        while self.stack:
            top = self.stack.pop()
            if top in ('font', 'big', 'small'):
                self._end_font()
            else:
                self.ops('end')
            if top in self.PREFORMATTED:
                self.pre = False
                self.line_start = True
            if top == tag:
                break

    def handle_data(self, data):
        if self.lasttag in self.NOT_SHOWN and self.cdata_elem is not None:
            return
        if self.in_title:
            self.title += data
        elif self.option is not None:
            self.option.text += data
        elif self.textarea is not None:
            self.textarea.text += data
        elif self.stack and self.stack[-1] == 'select':
            return
        elif self.pre:
            self._preformatted(data)
        elif data:
            self._words(data)

    def _preformatted(self, data):
        if self.body and self.body[-1] == ('mono',):
            data = data.removeprefix('\n')     # HTML leaves out a line break right after <pre>
        if data:
            self.ops('text', data)

    def _words(self, data):
        """Text with its white space joined; none at the start of a line"""
        words = ' '.join(data.split())
        text = (' ' if data[0].isspace() and not self.line_start else '') + words + \
            (' ' if data[-1].isspace() and words else '')
        if text:
            self.ops('text', text)
            self.line_start = False


def from_html(source, base_dir=None, base_url=None, image_loader=None):
    """CML of an HTML page; base_dir: where its pictures are, base_url: its own URL, for relative links;
    image_loader: gives the Pillow image of a picture's absolute URL, or None"""
    parser = _HTML(base_dir, base_url, image_loader)
    parser.feed(source)
    parser.close()
    page = CML(' '.join(parser.title.split()))
    for name, *args in parser.body:
        getattr(page, name)(*args)
    return page.finish()
