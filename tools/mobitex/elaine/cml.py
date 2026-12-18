#!/usr/bin/env python3
"""CML (Compressed Markup Language) writer for Palm Web Clipping, and an HTML-subset converter.

Format: docs/mobitex/11-cml-clipper.md section 3; tag numbers from the SDK's CMLConst.h. A 5-bit
document (the only kind Clipper asks for):
  characters: 0 end tag / end of string, 1 tag (F(8) number), 2 one 8-bit char, 3 paragraph break,
              4 line break, 5 space, 6..31 'a'..'z'; tag 0x70 = run of 8-bit chars ended by 0x00
  attributes: Bool 1 bit, Fixed(n) n bits, U8/U16/UIntV = UIntV, colours F(8), TextZ = chars + 0
  document:   TextZ title, then content, then tag 0x71 (CMLEnd; without it the page is incomplete)
"""
import html.parser
import os
from dataclasses import dataclass
from typing import Optional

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
ALIGN = dict(left=0, center=1, right=2)
ALIGN_BITS = 2
TEXTSIZE_BITS = 3
LIST_KIND_BITS = 3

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
LINK_PAGE_INDEX = 0x100
LINK_FLAG_BITS = 10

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
TABLE_FLAG_BITS = 7
CELL_ALIGN, CELL_COLSPAN, CELL_WIDTH = 0x01, 0x04, 0x20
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
BITMAP_PIXEL_SIZE = 1
BITMAP_VERSION = 1


def _five(c):
    return c == ' ' or 'a' <= c <= 'z'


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
                self._eight_bit(s[i:j].encode('latin-1', 'replace').replace(b'\x0a', b''))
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

    def link(self, href=None, page=None, fragment=None, title=None, button=False):
        """Pushes"""
        flags = (LINK_BUTTON if button else 0) | (LINK_TITLE if title else 0)
        if page is not None:
            flags |= LINK_PAGE_INDEX | LINK_PAGE | (LINK_FRAGMENT if fragment else 0)
        elif href is not None:
            flags |= LINK_HREF | (LINK_HTTPS if href.startswith('https:') else 0)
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
        """The Image tag: each argument given is one of its attributes"""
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
    def ol(self, kind=0, start=1):
        """Pushes"""
        self.tag('ol')
        self.w.put(kind, LIST_KIND_BITS)
        self.w.uintv(start)

    def ul(self, kind=0):
        """Pushes"""
        self.tag('ul')
        self.w.put(kind, LIST_KIND_BITS)

    def dl(self):
        self.tag('dl')

    def li(self):
        self.tag('li')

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

    def tr(self):
        """Pushes"""
        self.tag('tr')
        self.w.put(0, 1)

    def caption(self):
        """Pushes"""
        self.tag('caption')
        self.w.put(0, 1)

    def td(self, header=False, align=None, colspan=None, width=None):
        """Pushes"""
        flags = (CELL_ALIGN if align is not None else 0) | (CELL_COLSPAN if colspan else 0) | \
            (CELL_WIDTH if width else 0)
        self.tag('th' if header else 'td')
        self.w.put(flags, CELL_FLAG_BITS)
        if flags & CELL_ALIGN:
            self.w.put(ALIGN.get(align, 0), ALIGN_BITS)
        if flags & CELL_COLSPAN:
            self.w.uintv(colspan)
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

    def select(self, name, size=1, multiple=False):
        """Pushes"""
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
        self.tag('date')
        self.w.put(1, 1)
        self.w.uintv(value)
        self.textz(name)

    def timepicker(self, name, value=0):
        self.tag('time')
        self.w.put(1, 1)
        self.w.uintv(value)
        self.textz(name)


def palm_bitmap(path_or_image, max_width=BITMAP_MAX_WIDTH):
    """A 1-bit Palm OS BitmapType (SDK Bitmap.h: width, height, rowBytes, flags, pixelSize 1, version 1,
    nextDepthOffset 0, ...; 16-byte header, then rows of whole 16-bit words, 1 = black)."""
    from PIL import Image
    image = path_or_image if hasattr(path_or_image, 'size') else Image.open(path_or_image)
    image = image.convert('L')
    if image.size[0] > max_width:
        image = image.resize((max_width, max(1, image.size[1] * max_width // image.size[0])))
    image = image.convert('1')
    width, height = image.size
    row_bytes = (width + 15) // 16 * 2
    data = bytearray()
    pixels = image.load()
    for y in range(height):
        line = bytearray(row_bytes)
        for x in range(width):
            if pixels[x, y] == 0:
                line[x >> 3] |= 0x80 >> (x & 7)
        data += line
    header = width.to_bytes(2, 'big') + height.to_bytes(2, 'big') + row_bytes.to_bytes(2, 'big') + \
        bytes(2) + bytes([BITMAP_PIXEL_SIZE, BITMAP_VERSION]) + bytes(6)
    return header + bytes(data)


def _number(attributes, name, default):
    return int(attributes.get(name, default))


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
    PUSH = {'b': 'bold', 'strong': 'bold', 'i': 'italic', 'em': 'italic', 'u': 'underline', 's': 'strike',
            'strike': 'strike', 'tt': 'mono', 'code': 'mono', 'sub': 'sub', 'sup': 'sup',
            'blockquote': 'blockquote', 'address': 'address', 'dl': 'dl', 'ul': 'ul', 'caption': 'caption',
            'tr': 'tr'}
    SIMPLE = {'br': 'br', 'li': 'li', 'dt': 'dt', 'dd': 'dd'}    # one CML call, nothing to close
    HEADINGS = ('h1', 'h2', 'h3', 'h4', 'h5', 'h6')
    TEXTSIZE_MAX = 7

    def __init__(self, base_dir=None):
        super().__init__(convert_charrefs=True)
        self.title = ''
        self.in_title = False
        self.body = []
        self.stack = []
        self.base_dir = base_dir
        self.form_index = 0
        self.option = None            # an _Option while in an <option>
        self.textarea = None          # a _TextArea while in a <textarea>
        self.pre = False

    def ops(self, *op):
        self.body.append(op)

    def push(self, tag, *op):
        self.ops(*op)
        self.stack.append(tag)

    def handle_starttag(self, tag, attrs):
        attributes = dict(attrs)
        if tag in self.PUSH:
            self.push(tag, self.PUSH[tag])
        elif tag in self.SIMPLE:
            self.ops(self.SIMPLE[tag])
        elif tag in self.HEADINGS:
            self.push(tag, 'heading', int(tag[1]), attributes.get('align'))
        else:
            handler = getattr(self, '_start_' + tag, None)
            if handler:
                handler(attributes)

    def _start_title(self, _attributes):
        self.in_title = True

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

    def _start_font(self, a):
        if a.get('size'):
            self.ops('textsize', max(1, min(self.TEXTSIZE_MAX, int(a['size']))))

    def _start_ol(self, a):
        self.push('ol', 'ol', 0, int(a.get('start', 1)))

    def _start_a(self, a):
        if a.get('href'):
            href = a['href']
            if href.startswith('#'):
                self.ops('link', None, None, href[1:])
            else:
                self.ops('link', href, None, None)
            self.stack.append('a')
        elif a.get('name'):
            self.ops('anchor', a['name'])

    def _start_img(self, a):
        bitmap = None
        if a.get('src') and self.base_dir and not a['src'].startswith(('http:', 'https:')):
            bitmap = palm_bitmap(os.path.join(self.base_dir, a['src']))
        self.ops('image', bitmap, None if bitmap else a.get('src'), a.get('alt'))

    def _start_table(self, a):
        self.push('table', 'table', a.get('align'), int(a['width']) if a.get('width', '').isdigit() else None,
                  int(a['border']) if a.get('border', '').isdigit() else None)

    def _cell(self, tag, a):
        self.push(tag, 'td', tag == 'th', a.get('align'), int(a['colspan']) if a.get('colspan') else None)

    def _start_td(self, a):
        self._cell('td', a)

    def _start_th(self, a):
        self._cell('th', a)

    def _start_form(self, a):
        self.push('form', 'form', a.get('action', ''), self.form_index, a.get('method', '').lower() == 'post')
        self.form_index += 1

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
        elif kind in ('date', 'time'):
            self.ops(kind + 'picker', name)

    def _start_textarea(self, a):
        self.textarea = _TextArea(a.get('name', ''), '', _number(a, 'rows', 3), _number(a, 'cols', 30))

    def _start_select(self, a):
        self.push('select', 'select', a.get('name', ''), _number(a, 'size', 1), 'multiple' in a)

    def _start_option(self, a):
        self.option = _Option(a.get('value'), 'selected' in a, '')

    def _start_pre(self, _attributes):
        self.push('pre', 'mono')
        self.pre = True

    def _close_option(self):
        self.ops('option', self.option.text.strip(), self.option.value, self.option.selected)
        self.option = None

    def handle_endtag(self, tag):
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
            while self.stack:
                top = self.stack.pop()
                self.ops('end')
                if top == 'pre':
                    self.pre = False
                if top == tag:
                    break

    def handle_data(self, data):
        if self.in_title:
            self.title += data
        elif self.option is not None:
            self.option.text += data
        elif self.textarea is not None:
            self.textarea.text += data
        else:
            if not self.pre:
                data = ' '.join(data.split()) + (' ' if data[-1:].isspace() and data.strip() else '')
                if data.strip() == '':
                    data = ' ' if data else ''
            if data:
                self.ops('text', data)


def from_html(source, base_dir=None):
    parser = _HTML(base_dir)
    parser.feed(source)
    parser.close()
    page = CML(' '.join(parser.title.split()))
    for name, *args in parser.body:
        getattr(page, name)(*args)
    return page.finish()
