#!/usr/bin/env python3
"""CML (Compressed Markup Language) writer for Palm Web Clipping, and an HTML-subset converter.

Format: docs/mobitex/11-cml-clipper.md section 3; tag numbers from the SDK's CMLConst.h. 5-bit document (the only kind Clipper asks for):
  characters: 0 end tag / end of string, 1 tag (F(8) number), 2 one 8-bit char, 3 paragraph break,
              4 line break, 5 space, 6..31 'a'..'z'; tag 0x70 = run of 8-bit chars ended by 0x00
  attributes: Bool 1 bit, Fixed(n) n bits, U8/U16/UIntV = UIntV, colours F(8), TextZ = chars + 0
  document:   TextZ title, then content, then tag 0x71 (CMLEnd; without it the page is incomplete)
"""
import html.parser


class Bits:
    def __init__(self):
        self.b = []

    def put(self, v, n):
        self.b += [(v >> (n - 1 - i)) & 1 for i in range(n)]

    def uintv(self, v):
        if v == 0:
            self.put(0, 1)
        elif v < 8:
            self.put(0b10, 2); self.put(v, 3)
        elif v < 64:
            self.put(0b110, 3); self.put(v, 6)
        elif v < 65536:
            self.put(0b1110, 4); self.put(v, 16)
        else:
            self.put(0b1111, 4); self.put(v, 32)

    def align(self):
        self.b += [0] * (-len(self.b) % 8)

    def bytes(self):
        b = self.b + [0] * (-len(self.b) % 8)
        return bytes(int(''.join(map(str, b[i:i + 8])), 2) for i in range(0, len(b), 8))


def _five(c):
    return c == ' ' or 'a' <= c <= 'z'


# tag numbers (CMLConst.h enum CMLTag)
T = dict(anchor=0x00, bgcolor=0x01, textcolor=0x02, linkcolor=0x03, textsize=0x04, bold=0x05, italic=0x06,
         underline=0x07, align=0x08, hr=0x09, h1=0x0A, blockquote=0x10, link=0x11, address=0x12, strike=0x13,
         mono=0x14, sub=0x15, sup=0x16, clear=0x17, history=0x18, isindex=0x19, ol=0x1A, ul=0x1B, dl=0x1C,
         licustom=0x1D, li=0x1E, dt=0x1F, dd=0x20, form=0x21, text=0x22, password=0x23, radio=0x24,
         checkbox=0x25, submit=0x26, reset=0x27, hidden=0x28, textarea=0x29, select=0x2A, option=0x2B,
         optioncustom=0x2C, date=0x2D, time=0x2E, table=0x2F, tr=0x30, caption=0x31, td=0x32, th=0x33,
         image=0x34, run8=0x70, end=0x71)
ALIGN = dict(left=0, center=1, right=2)


class CML:
    """Builds one 5-bit CML document. Elements that 'push' (bold, link, table, form, ...) are closed
    with end()."""

    def __init__(self, title=''):
        self.w = Bits()
        self.textz(title)

    # ---- characters ----
    def text(self, s):
        i = 0
        while i < len(s):
            c = s[i]
            if c == '\n':
                self.w.put(4, 5); i += 1
            elif _five(c):
                self.w.put(5 if c == ' ' else ord(c) - 0x5B, 5); i += 1
            else:
                j = i
                while j < len(s) and not _five(s[j]) and s[j] != '\n':
                    j += 1
                chunk = s[i:j].encode('latin-1', 'replace').replace(b'\x0a', b'')
                if len(chunk) >= 2 and not any(b in (0, 1, 2) for b in chunk):
                    self.w.put(1, 5); self.w.put(T['run8'], 8)      # 18 + 8n bits
                    for b in chunk:
                        self.w.put(b, 8)
                    self.w.put(0, 8)
                else:
                    for b in chunk:
                        self.w.put(2, 5); self.w.put(b, 8)         # 13 bits each
                i = j

    def textz(self, s):
        self.text(s.replace('\n', ' ') if s else s)
        self.w.put(0, 5)

    def para(self):
        self.w.put(3, 5)

    def br(self):
        self.w.put(4, 5)

    def tag(self, name):
        self.w.put(1, 5); self.w.put(T[name] if isinstance(name, str) else name, 8)

    def end(self):
        self.w.put(0, 5)

    def finish(self):
        self.tag('end')
        return self.w.bytes()

    # ---- simple tags ----
    def bold(self): self.tag('bold')
    def italic(self): self.tag('italic')
    def underline(self): self.tag('underline')
    def strike(self): self.tag('strike')
    def mono(self): self.tag('mono')
    def sub(self): self.tag('sub')
    def sup(self): self.tag('sup')
    def blockquote(self): self.tag('blockquote')
    def address(self): self.tag('address')

    def anchor(self, name):
        self.tag('anchor'); self.textz(name)

    def color(self, which, r, g, b):          # 'bgcolor' / 'textcolor'
        self.tag(which); self.w.put(r, 8); self.w.put(g, 8); self.w.put(b, 8)

    def textsize(self, n):                    # 1..7, 3 = normal
        self.tag('textsize'); self.w.put(n, 3)

    def align(self, a):
        self.tag('align'); self.w.put(ALIGN.get(a, a) if isinstance(a, str) else a, 2)

    def heading(self, level, align=None):     # pushes
        self.tag(T['h1'] + level - 1); self.w.put(1 if align is not None else 0, 1)
        if align is not None:
            self.w.put(ALIGN.get(align, 0), 2)

    def hr(self, width=None, percent=False, size=None, align=None, noshade=False):
        flags = (1 if (width is not None or size is not None) else 0) | (8 if noshade else 0) | (0x10 if percent else 0)
        if align is not None:                 # cmlFlagHRAlign: CmlAlignEnum (left 0 center 1 right 2 none 3) << 1
            flags |= (ALIGN.get(align, 0) & 3) << 1
        self.tag('hr'); self.w.put(flags, 5)
        if flags & 1:
            self.w.uintv(size or 1)
            if percent:
                self.w.put(width or 100, 8)
            else:
                self.w.uintv(width or 160)

    def clear(self, v=0):
        self.tag('clear'); self.w.put(v, 2)

    def history(self, text):
        self.tag('history'); self.textz(text)

    def link(self, href=None, page=None, fragment=None, title=None, button=False):   # pushes
        flags = (1 if button else 0) | (2 if title else 0)
        if page is not None:
            flags |= 0x104 | (8 if fragment else 0)
        elif href is not None:
            flags |= 0x20 | (0x10 if href.startswith('https:') else 0)
        elif fragment is not None:
            flags |= 0x48
        self.tag('link'); self.w.put(flags, 10)
        if flags & 0x40:
            if flags & 8:
                self.textz(fragment)
        elif flags & 0x04:
            self.w.uintv(page)
            if flags & 8:
                self.textz(fragment)
        elif flags & 0x20:
            self.textz(href)
        if flags & 2:
            self.textz(title)

    def image(self, bitmap=None, src=None, alt=None, pqa_index=None, align=None, border=None, hspace=None,
              vspace=None):
        flags = (0x80 if pqa_index is not None else 0) | (2 if align is not None else 0) | \
                (4 if border is not None else 0) | (8 if hspace is not None else 0) | \
                (0x10 if vspace is not None else 0) | (0x20 if src else 0) | (0x40 if alt else 0) | \
                (1 if bitmap else 0)
        self.tag('image'); self.w.put(flags, 8)
        if flags & 0x80: self.w.uintv(pqa_index)
        if flags & 2: self.w.put(align, 3)
        if flags & 4: self.w.uintv(border)
        if flags & 8: self.w.uintv(hspace)
        if flags & 0x10: self.w.uintv(vspace)
        if flags & 0x20: self.textz(src)
        if flags & 0x40: self.textz(alt)
        if bitmap:
            self.w.align()                    # aligned to a byte (the document starts byte-aligned)
            for b in bitmap:
                self.w.put(b, 8)

    # ---- lists ----
    def ol(self, kind=0, start=1):            # pushes
        self.tag('ol'); self.w.put(kind, 3); self.w.uintv(start)

    def ul(self, kind=0):                     # pushes
        self.tag('ul'); self.w.put(kind, 3)

    def dl(self): self.tag('dl')
    def li(self): self.tag('li')
    def dt(self): self.tag('dt')
    def dd(self): self.tag('dd')

    # ---- tables (no nesting) ----
    def table(self, align=None, width=None, border=None, spacing=None, padding=None):   # pushes
        flags = (1 if align is not None else 0) | (2 if width is not None else 0) | (4 if border is not None else 0) | \
                (8 if spacing is not None else 0) | (0x10 if padding is not None else 0)
        self.tag('table'); self.w.put(flags, 7)
        if flags & 1: self.w.put(ALIGN.get(align, 0), 2)
        if flags & 2: self.w.uintv(width)
        if flags & 4: self.w.uintv(border)
        if flags & 8: self.w.uintv(spacing)
        if flags & 0x10: self.w.uintv(padding)

    def tr(self):                             # pushes
        self.tag('tr'); self.w.put(0, 1)

    def caption(self):                        # pushes
        self.tag('caption'); self.w.put(0, 1)

    def td(self, header=False, align=None, colspan=None, width=None):   # pushes
        flags = (1 if align is not None else 0) | (4 if colspan else 0) | (0x20 if width else 0)
        self.tag('th' if header else 'td'); self.w.put(flags, 7)
        if flags & 1: self.w.put(ALIGN.get(align, 0), 2)
        if flags & 4: self.w.uintv(colspan)
        if flags & 0x20: self.w.uintv(width)

    # ---- forms (standalone, absolute action: no proxy-side form state) ----
    def form(self, action, index=0, post=False):   # pushes
        self.tag('form'); self.w.uintv(index); self.w.put(1, 3)
        self.w.put(1 if post else 0, 1); self.textz(''); self.textz(action)

    def input_text(self, name, value=None, size=20, maxlength=40, password=False):
        self.tag('password' if password else 'text'); self.w.uintv(size); self.w.uintv(maxlength)
        self.w.put(1 | (2 if value is not None else 0), 2); self.textz(name)
        if value is not None: self.textz(value)

    def radio(self, name, value, text=None, checked=False, kind=0):
        f = 1 | 2 | (4 if checked else 0) | (8 if text else 0)
        self.tag('radio'); self.w.uintv(kind); self.w.put(f, 4); self.textz(name); self.textz(value)
        if text: self.textz(text)

    def checkbox(self, name, value, text=None, checked=False):
        f = 1 | 2 | (4 if checked else 0) | (8 if text else 0)
        self.tag('checkbox'); self.w.put(f, 4); self.textz(name); self.textz(value)
        if text: self.textz(text)

    def submit(self, value=None, name=None):
        f = (1 if name else 0) | (2 if value else 0)
        self.tag('submit'); self.w.put(f, 2)
        if name: self.textz(name)
        if value: self.textz(value)

    def reset(self, value=None):
        self.tag('reset'); self.w.put(1 if value else 0, 1)
        if value: self.textz(value)

    def hidden(self, name, value):
        self.tag('hidden'); self.w.put(3, 2); self.textz(name); self.textz(value)

    def textarea(self, name, text='', rows=3, cols=30):
        self.tag('textarea'); self.w.uintv(rows); self.w.uintv(cols); self.w.put(1, 1); self.textz(name)
        self.textz(text)

    def select(self, name, size=1, multiple=False):    # pushes
        self.tag('select'); self.w.put(1 | (2 if multiple else 0), 2); self.w.uintv(size); self.textz(name)

    def option(self, text, value=None, selected=False):
        if value is None and not selected:
            self.tag('option'); self.textz(text)
        else:
            f = (1 if selected else 0) | (2 if value is not None else 0)
            self.tag('optioncustom'); self.w.put(f, 2)
            if value is not None: self.textz(value)
            self.textz(text)

    def datepicker(self, name, value=0):
        self.tag('date'); self.w.put(1, 1); self.w.uintv(value); self.textz(name)

    def timepicker(self, name, value=0):
        self.tag('time'); self.w.put(1, 1); self.w.uintv(value); self.textz(name)


def palm_bitmap(path_or_image, max_width=153):
    """A 1-bit Palm OS BitmapType (SDK Bitmap.h: width, height, rowBytes, flags, pixelSize 1, version 1,
    nextDepthOffset 0, ...; 16-byte header, then rows, 1 = black)."""
    from PIL import Image
    im = path_or_image if hasattr(path_or_image, 'size') else Image.open(path_or_image)
    im = im.convert('L')
    if im.size[0] > max_width:
        im = im.resize((max_width, max(1, im.size[1] * max_width // im.size[0])))
    im = im.convert('1')
    w, h = im.size
    row = (w + 15) // 16 * 2
    data = bytearray()
    px = im.load()
    for y in range(h):
        line = bytearray(row)
        for x in range(w):
            if px[x, y] == 0:
                line[x >> 3] |= 0x80 >> (x & 7)
        data += line
    hdr = w.to_bytes(2, 'big') + h.to_bytes(2, 'big') + row.to_bytes(2, 'big') + b'\x00\x00' + bytes([1, 1]) + \
        b'\x00\x00' + b'\x00\x00' + b'\x00\x00'
    return hdr + bytes(data)


class _HTML(html.parser.HTMLParser):
    """The HTML subset Web Clipping supports, to CML."""
    PUSH = {'b': 'bold', 'strong': 'bold', 'i': 'italic', 'em': 'italic', 'u': 'underline', 's': 'strike',
            'strike': 'strike', 'tt': 'mono', 'code': 'mono', 'sub': 'sub', 'sup': 'sup', 'blockquote': 'blockquote',
            'address': 'address', 'dl': 'dl'}

    def __init__(self, base_dir=None):
        super().__init__(convert_charrefs=True)
        self.c = None
        self.title = ''
        self.in_title = False
        self.body = []                        # deferred: the title must come first
        self.stack = []
        self.base_dir = base_dir
        self.form_index = 0
        self.in_select = None
        self.option = None
        self.textarea = None
        self.pre = False

    def ops(self, *op):
        self.body.append(op)

    def handle_starttag(self, tag, a):
        a = dict(a)
        if tag == 'title':
            self.in_title = True
        elif tag in self.PUSH:
            self.ops(self.PUSH[tag]); self.stack.append(tag)
        elif tag in ('h1', 'h2', 'h3', 'h4', 'h5', 'h6'):
            self.ops('heading', int(tag[1]), a.get('align')); self.stack.append(tag)
        elif tag == 'br':
            self.ops('br')
        elif tag == 'p':
            self.ops('para')
            if a.get('align'):
                self.ops('align', a['align'])
        elif tag in ('center', 'div') and (tag == 'center' or a.get('align')):
            self.ops('align', a.get('align', 'center'))
        elif tag == 'hr':
            w = a.get('width')
            self.ops('hr', int(w.rstrip('%')) if w else None, bool(w and w.endswith('%')),
                     int(a['size']) if a.get('size') else None,
                     a.get('align', 'center' if w else None), 'noshade' in a)   # HTML centres a narrow rule
        elif tag == 'font' and a.get('size'):
            self.ops('textsize', max(1, min(7, int(a['size']))))
        elif tag == 'a':
            if a.get('href'):
                h = a['href']
                if h.startswith('#'):
                    self.ops('link', None, None, h[1:])
                else:
                    self.ops('link', h, None, None)
                self.stack.append('a')
            elif a.get('name'):
                self.ops('anchor', a['name'])
        elif tag == 'img':
            bm = None
            if a.get('src') and self.base_dir and not a['src'].startswith(('http:', 'https:')):
                import os
                bm = palm_bitmap(os.path.join(self.base_dir, a['src']))
            self.ops('image', bm, None if bm else a.get('src'), a.get('alt'))
        elif tag == 'ol':
            self.ops('ol', 0, int(a.get('start', 1))); self.stack.append(tag)
        elif tag == 'ul':
            self.ops('ul'); self.stack.append(tag)
        elif tag in ('li', 'dt', 'dd'):
            self.ops(tag)
        elif tag == 'table':
            self.ops('table', a.get('align'), int(a['width']) if a.get('width', '').isdigit() else None,
                     int(a['border']) if a.get('border', '').isdigit() else None)
            self.stack.append(tag)
        elif tag == 'caption':
            self.ops('caption'); self.stack.append(tag)
        elif tag == 'tr':
            self.ops('tr'); self.stack.append(tag)
        elif tag in ('td', 'th'):
            self.ops('td', tag == 'th', a.get('align'), int(a['colspan']) if a.get('colspan') else None)
            self.stack.append(tag)
        elif tag == 'form':
            self.ops('form', a.get('action', ''), self.form_index, a.get('method', '').lower() == 'post')
            self.form_index += 1
            self.stack.append(tag)
        elif tag == 'input':
            t = a.get('type', 'text').lower()
            if t in ('text', 'password'):
                self.ops('input_text', a.get('name', ''), a.get('value'), int(a.get('size', 20)),
                         int(a.get('maxlength', 40)), t == 'password')
            elif t == 'radio':
                self.ops('radio', a.get('name', ''), a.get('value', ''), None, 'checked' in a)
            elif t == 'checkbox':
                self.ops('checkbox', a.get('name', ''), a.get('value', 'on'), None, 'checked' in a)
            elif t == 'submit':
                self.ops('submit', a.get('value'), a.get('name'))
            elif t == 'reset':
                self.ops('reset', a.get('value'))
            elif t == 'hidden':
                self.ops('hidden', a.get('name', ''), a.get('value', ''))
            elif t == 'date':
                self.ops('datepicker', a.get('name', ''))
            elif t == 'time':
                self.ops('timepicker', a.get('name', ''))
        elif tag == 'textarea':
            self.textarea = [a.get('name', ''), '', int(a.get('rows', 3)), int(a.get('cols', 30))]
        elif tag == 'select':
            self.ops('select', a.get('name', ''), int(a.get('size', 1)), 'multiple' in a)
            self.stack.append(tag)
        elif tag == 'option':
            self.option = [a.get('value'), 'selected' in a, '']
        elif tag == 'pre':
            self.ops('mono'); self.stack.append(tag); self.pre = True

    def handle_endtag(self, tag):
        if tag == 'title':
            self.in_title = False
        elif tag == 'option' and self.option:
            self.ops('option', self.option[2].strip(), self.option[0], self.option[1]); self.option = None
        elif tag == 'textarea' and self.textarea:
            n, t, r, c = self.textarea
            self.ops('textarea', n, t, r, c); self.textarea = None
        elif tag in ('p',):
            pass
        elif tag in self.stack:
            if tag == 'select' and self.option:
                self.ops('option', self.option[2].strip(), self.option[0], self.option[1]); self.option = None
            while self.stack:
                t = self.stack.pop()
                self.ops('end')
                if t == 'pre':
                    self.pre = False
                if t == tag:
                    break

    def handle_data(self, d):
        if self.in_title:
            self.title += d
        elif self.option is not None:
            self.option[2] += d
        elif self.textarea is not None:
            self.textarea[1] += d
        else:
            if not self.pre:
                d = ' '.join(d.split()) + (' ' if d[-1:].isspace() and d.strip() else '')
                if d.strip() == '':
                    d = ' ' if d else ''
            if d:
                self.ops('text', d)


def from_html(source, base_dir=None):
    p = _HTML(base_dir)
    p.feed(source)
    p.close()
    c = CML(' '.join(p.title.split()))
    for op in p.body:
        name, args = op[0], op[1:]
        if name in ('bold', 'italic', 'underline', 'strike', 'mono', 'sub', 'sup', 'blockquote', 'address', 'dl'):
            getattr(c, name)()
        else:
            getattr(c, name)(*args)
    return c.finish()
