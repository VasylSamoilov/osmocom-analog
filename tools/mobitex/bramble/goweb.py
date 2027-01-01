#!/usr/bin/env python3
"""The server of the Go.Web browser on the BlackBerry 950/957 (handheld software 2.1).

goweb.py URL [OUTDIR]   fetches a page and prints the records the handheld gets; with OUTDIR its
                        pictures are written there as PNG files
goweb.py --selftest

Go.Web sends its requests itself, not through the mail transport: as HPDATA MPAKs (class/type 0x04,
higher protocol id 5) to the gateway MAN set in its preferences. All numbers are big-endian.

Every MPAK, both ways, after the higher protocol id:
    11 00, source port (2), destination port (2)      the server's port is 4011
    flags (1), command (1), block (2), number of blocks (2), offset (4), total length (4), data
    With 0xC0 set in the flags the block, number, offset and length fields are absent.
    flags: 01 request or answer, 02 control, 04 and 08 encryption, 10 compressed
Request:  the URL, 00, options (4), options (4); only the URL is compressed.
    first options:  bits 0-1 pictures (0 none), bits 26-31 screen width / 10
    second options: bits 0-29 longest page in bytes (before compression), bits 30-31 table formatting
Answer:   the page, always compressed, in blocks of 480 bytes. An answer of more than one block is
    acknowledged: control command 2 has all, or command 1 with the blocks received, one byte each.
Control command 1 to the handheld lists the blocks received of a request of more than one block.
Encryption (preference "Encryption Method: Type II") starts with a key exchange that needs the
secret key of the original gateway and is not supported; with "Type I" the handheld sends and
expects everything uncoded.

Compression: an adaptive Huffman code over literals, an end mark and copies from the last bytes
(class Model, compress).

A page is a list of records: type (4), flags (4), text length (2), attribute length (2), text,
attribute. The constants below name the types and flags that are used here.
The address in the first record (HEAD) ends with 00: the handheld resets or shows nothing without it.
Picture (record type PICTURE): width (2), height (2), then the pixels row by row, 8 to a byte, the
leftmost pixel of a row in the lowest bit, a 1 bit black. There is a second picture type, 0x0D, with
the pixels in another order; RIM's simulator stops when such a picture scrolls off the screen.
"""
import collections
import html.parser
import http.client
import http.cookiejar
import io
import queue
import struct
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import zlib
from dataclasses import dataclass, field
from typing import NamedTuple

import wml
from settings import CT_HPDATA, GOWEB_HOME, WEB, log

try:
    from PIL import Image
except ImportError:
    Image = None        # without Pillow pages show the texts of pictures only

# ------------------------------------------------------------------ compression
SYMBOLS = 505           # 256 literals, the end mark, 4 * 62 copies
END_MARK = 256
ROOT = 1
NODES = 2 * SYMBOLS     # node numbers 1..1009; the leaf of a symbol is symbol + 505
FREQUENCY_MAX = 2000    # the frequencies are halved when the root reaches this
COPY_MIN, COPY_MAX = 3, 64
COPY_CODES = COPY_MAX - COPY_MIN + 1
COPY_FIRST = END_MARK + 1
DISTANCES = ((0, 4), (16, 6), (80, 8), (336, 10))      # (first distance, extra bits) of the four classes
DISTANCE_MAX = 1359     # from the end of the copied bytes to the current position
CANDIDATES = 64         # positions tried for the longest copy
BYTE = 8


class Model:
    """The code tree, the same on both sides: after each symbol its leaf counts one more, and nodes that
    have become more frequent than a neighbour nearer to the root change places with it"""

    def __init__(self):
        self.parent = [i // 2 for i in range(NODES)]
        self.child = [[2 * i, 2 * i + 1] for i in range(SYMBOLS)]
        self.freq = [1] * NODES

    def bits(self, symbol):
        """The code of a symbol, from the root to its leaf"""
        out, node = [], symbol + SYMBOLS
        while node != ROOT:
            up = self.parent[node]
            out.append(self.child[up][1] == node)
            node = up
        return out[::-1]

    def sibling(self, node):
        left, right = self.child[self.parent[node]]
        return right if left == node else left

    def add_up(self, node):
        """The frequencies above a node, up to the root"""
        while node != ROOT:
            up = self.parent[node]
            self.freq[up] = self.freq[node] + self.freq[self.sibling(node)]
            node = up
        if self.freq[ROOT] == FREQUENCY_MAX:
            self.freq = [f // 2 for f in self.freq]

    def update(self, symbol):
        node = symbol + SYMBOLS
        self.freq[node] += 1
        up = self.parent[node]
        if up == ROOT:
            return
        self.add_up(node)
        while up != ROOT:
            top, other = self.parent[up], self.sibling(up)
            if self.freq[other] < self.freq[node]:
                self.child[top][self.child[top].index(other)] = node
                self.child[up][self.child[up].index(node)] = other
                self.parent[other], self.parent[node] = up, top
                self.add_up(other)
            node, up = up, self.parent[up]


class BitWriter:
    def __init__(self):
        self.bits = []

    def symbol(self, model, symbol):
        self.bits += model.bits(symbol)
        model.update(symbol)

    def number(self, value, count):
        """A number, lowest bit first"""
        self.bits += [bool(value >> i & 1) for i in range(count)]

    def data(self):
        """The bits as bytes, the first bit in the highest place"""
        bits = self.bits + [False] * (-len(self.bits) % BYTE)
        return bytes(sum(b << (7 - j) for j, b in enumerate(bits[i:i + BYTE]))
                     for i in range(0, len(bits), BYTE))


def _longest_copy(data, pos, starts):
    """(length, distance) of the longest earlier copy of the bytes at pos that does not reach into them"""
    best = (0, 0)
    for start in list(starts)[:-CANDIDATES - 1:-1]:
        most = min(COPY_MAX, len(data) - pos, pos - start)
        n = COPY_MIN
        while n < most and data[start + n] == data[pos + n]:
            n += 1
        distance = pos - start - n
        if distance > DISTANCE_MAX:
            break
        if distance >= 0 and n > best[0]:
            best = (n, distance)
    return best


def compress(data):
    model, out = Model(), BitWriter()
    seen = collections.defaultdict(list)    # 3 bytes -> positions
    pos = 0
    while pos < len(data):
        length, distance = _longest_copy(data, pos, seen[data[pos:pos + COPY_MIN]])
        if length:
            kind = next(i for i in range(len(DISTANCES) - 1, -1, -1) if distance >= DISTANCES[i][0])
            first, extra = DISTANCES[kind]
            out.symbol(model, COPY_FIRST + kind * COPY_CODES + length - COPY_MIN)
            out.number(distance - first, extra)
        else:
            length = 1
            out.symbol(model, data[pos])
        for p in range(pos, pos + length):
            if p + COPY_MIN <= len(data):
                seen[data[p:p + COPY_MIN]].append(p)
        pos += length
    out.symbol(model, END_MARK)
    return out.data()


def decompress(data, limit=65536):
    """The uncompressed bytes; ValueError when the data is not complete"""
    model, out = Model(), bytearray()
    bits = (b >> (7 - i) & 1 for b in data for i in range(BYTE))

    def symbol():
        node = ROOT
        while node < SYMBOLS:
            node = model.child[node][next(bits)]
        model.update(node - SYMBOLS)
        return node - SYMBOLS
    try:
        while (s := symbol()) != END_MARK:
            if s < END_MARK:
                out.append(s)
            else:
                kind, length = divmod(s - COPY_FIRST, COPY_CODES)
                length += COPY_MIN
                first, extra = DISTANCES[kind]
                start = len(out) - length - first - sum(next(bits) << i for i in range(extra))
                if start < 0:
                    raise ValueError('copy from before the start')
                out += out[start:start + length]
            if len(out) > limit:
                raise ValueError('too long')
    except StopIteration:
        raise ValueError('compressed data cut off') from None
    return bytes(out)


# ------------------------------------------------------------------ packets
HPID = 5                # the higher protocol id
PORT = 4011             # of the server
PUSH_SETTING_PORT = 1999    # source port of the message with the push setting
MARK = b'\x11\x00'
ADDRESS = struct.Struct('>2sHH')            # mark, source port, destination port
LONG = struct.Struct('>BBHHII')             # flags, command, block, number of blocks, offset, total length
SHORT_FLAGS = 0xC0
F_DATA, F_CONTROL, F_ENCRYPTED, F_COMPRESSED = 0x01, 0x02, 0x0C, 0x10
CONTROL_RECEIVED, CONTROL_DONE = 1, 2
BLOCK = 480
OPTIONS = struct.Struct('>II')
PICTURES_MASK = 0x03
WIDTH_SHIFT, WIDTH_UNIT = 26, 10
PAGE_MAX_MASK = 0x3FFFFFFF
WIDTH_957 = 160


class Packet(NamedTuple):
    port: int           # of the handheld
    flags: int
    command: int
    block: int
    blocks: int
    data: bytes


def packet_parse(data):
    """What a handheld sent, from the higher protocol id on; ValueError for anything else"""
    if len(data) < 1 + ADDRESS.size + 2 or data[0] != HPID:
        raise ValueError('not a Go.Web packet')
    mark, port, to = ADDRESS.unpack_from(data, 1)
    if mark != MARK or to != PORT:
        raise ValueError('not a Go.Web packet')
    rest = data[1 + ADDRESS.size:]
    if rest[0] & SHORT_FLAGS == SHORT_FLAGS:
        return Packet(port, rest[0] & ~SHORT_FLAGS, rest[1], 0, 0, rest[2:])
    if len(rest) < LONG.size:
        raise ValueError('packet too short')
    flags, command, block, blocks, _, _ = LONG.unpack_from(rest)
    return Packet(port, flags, command, block, blocks, rest[LONG.size:])


def packet_build(port, head, data):
    """A packet to the handheld; head: the fields of LONG"""
    return bytes([HPID]) + ADDRESS.pack(MARK, PORT, port) + LONG.pack(*head) + data


def answer_packets(port, page):
    """An uncompressed page as packets to the handheld"""
    data = compress(page)
    count = -(-len(data) // BLOCK)
    return [packet_build(port, (F_DATA | F_COMPRESSED, 0, i, count, i * BLOCK, len(data)),
                         data[i * BLOCK:(i + 1) * BLOCK]) for i in range(count)]


class Request(NamedTuple):
    url: str
    pictures: bool
    width: int
    page_max: int


def request_parse(data, compressed):
    if len(data) <= OPTIONS.size:
        raise ValueError('request too short')
    url, (first, second) = data[:-OPTIONS.size], OPTIONS.unpack(data[-OPTIONS.size:])
    if compressed:
        url = decompress(url)
    return Request(url.split(b'\0')[0].decode('latin-1'), bool(first & PICTURES_MASK),
                   (first >> WIDTH_SHIFT) * WIDTH_UNIT or WIDTH_957, second & PAGE_MAX_MASK)


# ------------------------------------------------------------------ pages
RECORD = struct.Struct('>IIHH')
TITLE, TEXT, ACTIVE, VARIABLE, HEAD, PICTURE, RULE = 0x01, 0x02, 0x03, 0x06, 0x0A, 0x0C, 0x13
BOLD = 0x00000002
LINK = 0x00000008
PARAGRAPH = 0x00010000      # starts a new paragraph, with some space above
BULLET = 0x00020000         # starts a new line with a bullet
LINE = 0x00100000           # starts a new line
CENTER = 0x00400000
FIELD = 0x02000000          # a text field
CHOICE = 0x08000000         # a list to choose from
BUTTON = 0x20000000
SET = 0xC0000000            # a variable gets the value of the page even if it has one already

LIFETIME_S = 3600           # the handheld shows a page again from its store for this time
TEXT_MAX = 1000             # characters of one record
TITLE_MAX = 40
VALUE_MAX = 200
LABEL_MAX = 30
CHOICES_MAX = 60
FIELD_SIZE, FIELD_SIZE_MAX = 16, 24
PAGE_MIN, PAGE_MAX, PAGE_RESERVE = 1500, 20000, 300     # bytes of a page; the reserve is for head and links
PICTURES_MAX = 10           # pictures fetched for a page
PICTURE_SMALLEST = 4        # pixels; smaller ones only fill space in the layout
PICTURE_HEIGHT = 140
PICTURE_MARGIN = 8
WHITE, BLACK_BELOW = 255, 128
ALPHA_MODES = ('RGBA', 'LA', 'PA', 'P')

OWN_HOST = 'bramble'        # the URLs of Bramble itself
HOME_HOST = 'device'        # http://device:home/ is the start page
HOME_HOSTS = ('goamerica.net', 'goamerica.com')     # of the original portal, which has links in the program
FORM_PATH = '/form'
MORE_PATH = '/more'
OPEN_PATH = '/open'


class Record(NamedTuple):
    kind: int
    flags: int = 0
    text: bytes = b''
    attr: bytes = b''

    def build(self):
        return RECORD.pack(self.kind, self.flags, len(self.text), len(self.attr)) + self.text + self.attr


def records_parse(page):
    """The records of a page"""
    out, at = [], 0
    while at < len(page):
        kind, flags, n, m = RECORD.unpack_from(page, at)
        at += RECORD.size
        out.append(Record(kind, flags, page[at:at + n], page[at + n:at + n + m]))
        at += n + m
    return out


def shown(text):
    """Text as the handheld shows it: Latin-1, and no $( that would name a variable"""
    return wml.latin1(text).replace(b'$(', b'$ (')


def quoted(text):
    return urllib.parse.quote(text, safe='')


def own_url(path, **fields):
    query = '&'.join('%s=%s' % (k, quoted(str(v))) for k, v in fields.items())
    return 'http://%s%s?%s' % (OWN_HOST, path, query)


class PictureRef(NamedTuple):
    """A picture of a page that is not fetched yet"""
    flags: int
    url: str
    alt: str
    link: bytes


@dataclass
class Form:
    """A form while its page is read. The handheld keeps the fields as variables; a button is a link
    with their values in the URL"""
    action: str
    method: str
    fields: list = field(default_factory=list)      # 'name=value', the value a variable or fixed
    buttons: list = field(default_factory=list)     # (place in the records, its own 'name=value' or '')
    radios: dict = field(default_factory=dict)      # name -> [place in the records, options, selected]

    def url(self, own):
        return '&'.join([own_url(FORM_PATH, post=int(self.method == 'post'), to=self.action), *self.fields,
                         *([own] if own else [])])


class PageReader(html.parser.HTMLParser):
    """Turns HTML into records"""
    BLOCKS = {'p', 'div', 'h1', 'h2', 'h3', 'h4', 'h5', 'h6', 'ul', 'ol', 'dl', 'table', 'pre', 'blockquote',
              'form', 'article', 'section', 'header', 'footer', 'nav', 'main', 'aside', 'fieldset', 'figure',
              'address', 'center'}
    LINES = {'tr', 'dt', 'dd', 'legend', 'figcaption', 'caption'}
    HEADINGS = {'h1', 'h2', 'h3', 'h4', 'h5', 'h6'}
    BOLDS = {'b', 'strong', 'th', *HEADINGS}
    SKIPPED = {'script', 'style', 'template', 'svg', 'math', 'iframe', 'object', 'canvas', 'audio', 'video',
               'noembed'}

    def __init__(self, url):
        super().__init__(convert_charrefs=True)
        self.base = url
        self.prefix = 'v%04x' % (zlib.crc32(url.encode()) & 0xFFFF)     # of the variables of this page
        self.variables = 0
        self.records = []
        self.title = ''
        self.skip = []          # open tags whose content is not shown
        self.inside = collections.Counter()     # open tags that matter for the text
        self.start = 0          # PARAGRAPH, LINE or BULLET for the next record
        self.blank = True       # the last character shown was a blank, or a line starts
        self.link = None
        self.form = None
        self.select = None      # [name, [(value, text)], index of the selected one]
        self.area = None        # [name, text] of an open textarea
        self.button = None      # [own 'name=value', text] of an open button

    # -- output
    def add(self, kind, flags, text, attr=b''):
        if self.inside['center']:
            flags |= CENTER
        self.records.append(Record(kind, flags | self.start, text, attr))
        self.start, self.blank = 0, False

    def new(self, start):
        """Something starts on a new line"""
        self.start |= start
        if self.start & PARAGRAPH:
            self.start &= ~LINE
        self.blank = True

    def show(self, text):
        pre = self.inside['pre']
        if not pre:
            words = ' '.join(text.split())
            lead = ' ' if text[:1].isspace() and not self.blank else ''
            text = lead + words + (' ' if words and text[-1].isspace() else '')
        if not text or self.blank and not text.strip():
            return
        flags = BOLD if any(self.inside[t] for t in self.BOLDS) else 0
        data = shown(text)
        for i in range(0, len(data), TEXT_MAX):
            if self.link:
                self.add(ACTIVE, flags | LINK, data[i:i + TEXT_MAX], self.link)
            else:
                self.add(TEXT, flags, data[i:i + TEXT_MAX])
        self.blank = text[-1].isspace()

    # -- parser callbacks
    def handle_data(self, data):
        if self.inside['title']:
            self.title += data
        elif self.skip:
            return
        elif self.select:
            if self.select[1]:
                self.select[1][-1][1] += data
        elif self.area or self.button:
            (self.area or self.button)[1] += data
        elif self.inside['pre']:
            for i, line in enumerate(data.split('\n')):
                if i:
                    self.new(LINE)
                self.show(line)
        else:
            self.show(data)

    def handle_starttag(self, tag, attrs):
        a = {k: v or '' for k, v in attrs}
        if self.skip or tag in self.SKIPPED:
            if tag in self.SKIPPED:
                self.skip.append(tag)
            return
        if tag in self.BLOCKS or tag in self.LINES:
            self.new(PARAGRAPH if tag in self.BLOCKS else LINE)
        if tag in self.BOLDS or tag in ('pre', 'title', 'center'):
            self.inside[tag] += 1
        handler = getattr(self, 'start_' + tag, None)
        if handler:
            handler(a)

    def handle_endtag(self, tag):
        if self.skip:
            if tag == self.skip[-1]:
                self.skip.pop()
            return
        if self.inside[tag]:
            self.inside[tag] -= 1
        handler = getattr(self, 'end_' + tag, None)
        if handler:
            handler()
        if tag in self.BLOCKS:
            self.new(PARAGRAPH)
        elif tag == 'tr':
            self.new(LINE)

    def handle_startendtag(self, tag, attrs):
        self.handle_starttag(tag, attrs)
        self.handle_endtag(tag)

    def start_base(self, a):
        self.base = urllib.parse.urljoin(self.base, a.get('href', ''))

    def start_a(self, a):
        url = wml.link_url(self.base, a.get('href'))
        self.link = url and url.replace('$', '%24').encode('latin-1', 'replace')

    def end_a(self):
        self.link = None

    def start_br(self, _):
        self.new(PARAGRAPH if self.start == LINE and self.records else LINE)

    def start_li(self, _):
        self.new(BULLET)

    def start_td(self, _):
        self.show(' ')

    start_th = start_td

    def start_hr(self, _):
        self.new(PARAGRAPH)
        self.add(RULE, 0, b'100%')
        self.new(PARAGRAPH)

    def start_img(self, a):
        url = wml.link_url(self.base, a.get('src'))
        alt = ' '.join(a.get('alt', '').split())
        if url:
            flags = self.start | (CENTER if self.inside['center'] else 0)
            self.records.append(PictureRef(flags, url, alt, self.link or b''))
            self.start, self.blank = 0, False
        elif alt:
            self.show('[%s]' % alt)

    # -- forms
    def start_form(self, a):
        action = wml.link_url(self.base, a.get('action') or self.base)
        self.form = action and Form(action, a.get('method', 'get').lower())

    def end_form(self):
        form, self.form = self.form, None
        if not form:
            return
        if form.fields and not form.buttons:
            self.form = form
            self.submit('', 'Submit')
            self.form = None
        for place, own in form.buttons:
            url = form.url(own).encode('latin-1', 'replace')
            self.records[place] = self.records[place]._replace(attr=url)

    def variable(self, name, value, flags=0):
        """A variable for a form field; its name on the handheld"""
        self.variables += 1
        var = '%s_%d' % (self.prefix, self.variables)
        self.records.append(Record(VARIABLE, flags | SET, var.encode(), value))
        self.form.fields.append('%s=$(%s:esc)' % (quoted(name), var))
        return var

    def submit(self, own, label):
        label = shown('[%s]' % (' '.join(label.split())[:LABEL_MAX] or 'Submit'))
        self.form.buttons.append((len(self.records), own))
        self.add(ACTIVE, LINK | BUTTON, label)

    def text_field(self, name, value, size=''):
        size = min(int(size), FIELD_SIZE_MAX) if size.isdigit() and int(size) else FIELD_SIZE
        var = self.variable(name, shown(value[:VALUE_MAX]))
        self.add(ACTIVE, LINK | FIELD, b'[$(%s)]' % var.encode(), b'%d-0|%s' % (size, var.encode()))

    def choice(self, name, options, selected=0):
        """A list; options: (value, text) pairs"""
        if not options:
            return
        var = self.variable(name, b'', CHOICE)
        self.add(ACTIVE, CHOICE, b'\x17$(%s)' % var.encode())
        self.fill_choice(len(self.records) - 1, options, selected)

    def fill_choice(self, place, options, selected):
        """The options of the list at a place in the records; its variable is the record before it"""
        options = [[shown(part[:LABEL_MAX]).replace(b'|', b'/') for part in option]
                   for option in options[:CHOICES_MAX]]
        var = self.records[place - 1]
        self.records[place - 1] = var._replace(attr=b'|'.join(options[min(selected, len(options) - 1)]))
        head = b'%d-%d|%s|' % (max(len(text) for _, text in options), len(options), var.text)
        self.records[place] = self.records[place]._replace(
            attr=head + b''.join(b'%s|%s|' % (value, text) for value, text in options))

    def start_input(self, a):
        kind, name, value = a.get('type', 'text').lower(), a.get('name', ''), a.get('value', '')
        if not self.form:
            return
        own = '%s=%s' % (quoted(name), quoted(value)) if name else ''
        if kind in ('submit', 'image'):
            self.submit(own, value or a.get('alt', ''))
        elif not name or kind in ('button', 'reset', 'file'):
            return
        elif kind == 'hidden':
            self.form.fields.append(own)
        elif kind == 'checkbox':
            self.choice(name, [('', 'No'), (value or 'on', 'Yes')], int('checked' in a))
        elif kind == 'radio':
            self.radio(name, value, a)
        else:
            self.text_field(name, value, a.get('size', ''))

    def radio(self, name, value, a):
        """The buttons of one name are one list, where the first of them is. It shows their values: which
        text on the page belongs to a button is not known."""
        if name not in self.form.radios:
            self.choice(name, [(value, value)])
            self.form.radios[name] = [len(self.records) - 1, [], 0]
        known = self.form.radios[name]
        if 'checked' in a:
            known[2] = len(known[1])
        known[1].append((value, value))
        self.fill_choice(*known)

    def start_select(self, a):
        self.select = [a.get('name', ''), [], 0]

    def start_option(self, a):
        if self.select:
            if 'selected' in a:
                self.select[2] = len(self.select[1])
            self.select[1].append([a.get('value'), ''])

    def end_select(self):
        if self.select and self.select[0] and self.form:
            name, options, selected = self.select
            texts = [' '.join(text.split()) for _, text in options]
            self.choice(name, [(text if value is None else value, text)
                               for (value, _), text in zip(options, texts, strict=True)], selected)
        self.select = None

    def start_textarea(self, a):
        self.area = [a.get('name', ''), '']

    def end_textarea(self):
        if self.area and self.area[0] and self.form:
            self.text_field(*self.area, str(FIELD_SIZE_MAX))
        self.area = None

    def start_button(self, a):
        own = '%s=%s' % (quoted(a['name']), quoted(a.get('value', ''))) if a.get('name') else ''
        self.button = [own, '', a.get('type', 'submit').lower()]

    def end_button(self):
        if self.button and self.form and self.button[2] == 'submit':
            self.submit(*self.button[:2])
        self.button = None

    def close(self):
        super().close()
        self.end_select()
        self.end_form()


def read_page(text, url):
    """HTML -> (title, records)"""
    reader = PageReader(url)
    reader.feed(text)
    reader.close()
    return ' '.join(reader.title.split()) or wml.url_title(url), reader.records


def read_text(text):
    out, start = [], 0
    for line in text.expandtabs(4).splitlines():
        if line.strip():
            out.append(Record(TEXT, start, shown(line[:TEXT_MAX])))
        start = LINE if line.strip() else PARAGRAPH
    return out


def message_page(title, text):
    return title, [Record(TEXT, PARAGRAPH, shown(line)) for line in text.split('\n') if line]


def split_pages(records, room):
    """The records in groups of at most room bytes; a variable stays with the field after it"""
    pages, page, used = [], [], 0
    for r in records:
        size = len(r.build())
        if page and used + size > room and page[-1].kind != VARIABLE:
            pages.append(page)
            page, used = [], 0
        page.append(r)
        used += size
    return [*pages, page]


def page_build(url, title, records, lifetime=LIFETIME_S):
    """The whole page: its address, the title, the records"""
    return b''.join(r.build() for r in (Record(HEAD, lifetime, url.encode('latin-1', 'replace') + b'\0'),
                                        Record(TITLE, 0, shown(title[:TITLE_MAX])), *records))


# ------------------------------------------------------------------ pictures
def picture_scaled(data, width):
    """An image file as a black and white image that fits on the screen; None when there is nothing to show"""
    with Image.open(io.BytesIO(data)) as source:
        if min(source.size) < PICTURE_SMALLEST:
            return None
        im = source.convert('RGBA' if source.mode in ALPHA_MODES else 'L')
    if im.mode == 'RGBA':
        paper = Image.new('RGBA', im.size, (WHITE, WHITE, WHITE, WHITE))
        im = Image.alpha_composite(paper, im).convert('L')
    scale = min(1, (width - PICTURE_MARGIN) / im.width, PICTURE_HEIGHT / im.height)
    if scale < 1:
        im = im.resize([max(1, round(x * scale)) for x in im.size], Image.Resampling.LANCZOS)
    return im.convert('1')


def picture_build(im):
    """A black and white image in the handheld's form: the pixels row by row, 8 to a byte, the
    leftmost pixel of a row in the lowest bit, a 1 bit black"""
    pixels = im.convert('L').tobytes()
    w, h = im.size
    out = bytearray(-(-w * h // BYTE))
    for i, p in enumerate(pixels):
        if p < BLACK_BELOW:
            out[i // BYTE] |= 1 << i % BYTE
    return struct.pack('>HH', w, h) + bytes(out)


def picture(data, width):
    """An image file in the handheld's form, or None"""
    if Image is None:
        return None
    try:
        im = picture_scaled(data, width)
    except Exception as e:  # noqa: BLE001  the image library raises many kinds for a damaged file
        log('Go.Web: picture not read: %s' % e)
        return None
    return im and picture_build(im)


# ------------------------------------------------------------------ the web
FETCH_TIMEOUT_S = 15
PICTURES_TIME_S = 15        # for all pictures of a page; the handheld gives up after 45 s without an answer
FETCH_MAX = 2 * 1024 * 1024
HTML_TYPES = ('text/html', 'application/xhtml+xml')
AGENT = 'Mozilla/4.0 (compatible; Bramble; BlackBerry 957)'
HOME_PAGE = '''<title>Bramble</title>
<form action="http://%s%s"><b>Web address:</b><br><input name="url" value="http://" size="24"><br>
<input type="submit" value="Open page"></form>''' % (OWN_HOST, OPEN_PATH)


@dataclass
class Session:
    """What is kept for a handheld"""
    jar: http.cookiejar.CookieJar = field(default_factory=http.cookiejar.CookieJar)
    blocks: dict = field(default_factory=dict)      # of a request that is not complete
    request: tuple = ()                             # the last one: port, data
    answer: list = field(default_factory=list)      # its packets, empty while it is fetched
    pages: list = field(default_factory=list)       # of a page too long for the handheld
    source: tuple = ('', '')                        # URL and title of these pages


class Fetched(NamedTuple):
    url: str
    kind: str
    charset: str
    body: bytes


def fetch(url, jar, body=None, timeout=FETCH_TIMEOUT_S):
    """A page or picture from the web; an error page of the web server counts as a page"""
    if urllib.parse.urlsplit(url).scheme not in ('http', 'https'):
        raise ValueError('Not a web address: %s' % url)
    opener = urllib.request.build_opener(urllib.request.HTTPCookieProcessor(jar))
    request = urllib.request.Request(wml.ascii_url(url), body, {'User-Agent': AGENT})
    try:
        answer = opener.open(request, timeout=timeout)
    except urllib.error.HTTPError as e:
        answer = e
    with answer:
        return Fetched(answer.url or url, answer.headers.get_content_type(),
                       answer.headers.get_content_charset(), answer.read(FETCH_MAX))


def form_target(query):
    """(URL, body) of a form the handheld sent to us. It writes the values in Latin-1; the web gets UTF-8."""
    fields = urllib.parse.parse_qsl(query, keep_blank_values=True, encoding='latin-1')
    (_, post), (_, url), *values = fields
    sent = urllib.parse.urlencode(values)
    if post == '1':
        return url, sent.encode()
    return urllib.parse.urlsplit(url)._replace(query=sent).geturl(), None


def page_of(got, width):
    """What was fetched as (title, records)"""
    title = wml.url_title(got.url)
    if got.kind in HTML_TYPES:
        return read_page(wml.decode_html(got.body, got.charset), got.url)
    if got.kind.startswith('text/'):
        return title, read_text(wml.decode_html(got.body, got.charset))
    if got.kind.startswith('image/'):
        data = picture(got.body, width)
        if data:
            return title, [Record(PICTURE, 0, data)]
    return message_page(title, 'The handheld cannot show this (%s, %d bytes).' % (got.kind, len(got.body)))


def fetch_pictures(urls, width, jar):
    """{URL: picture} of the first pictures of a page, as many as there is time for"""
    out, until = {}, time.monotonic() + PICTURES_TIME_S
    for url in list(dict.fromkeys(urls))[:PICTURES_MAX]:
        left = until - time.monotonic()
        if left < 1:
            break
        try:
            out[url] = picture(fetch(url, jar, timeout=left).body, width)
        except (OSError, ValueError, http.client.HTTPException) as e:
            log('Go.Web: picture %s not fetched: %s' % (url, e))
    return out


def with_pictures(records, req, jar):
    """The records with the pictures fetched, or their texts in place of them"""
    wanted = [r.url for r in records if isinstance(r, PictureRef)] if req.pictures and Image else []
    pictures = fetch_pictures(wanted, req.width, jar)
    out = []
    for r in records:
        if not isinstance(r, PictureRef):
            out.append(r)
        elif pictures.get(r.url):
            out.append(Record(PICTURE, r.flags, pictures[r.url], r.link))
        elif r.link:
            out.append(Record(ACTIVE, r.flags | LINK, shown('[%s]' % (r.alt or 'picture')), r.link))
        elif r.alt or r.flags:
            out.append(Record(TEXT, r.flags, shown('[%s]' % r.alt) if r.alt else b''))
    return out


class Gateway:
    """Answers the Go.Web programs of the handhelds. send(man, data, sender, class_type) sends an MPAK."""

    def __init__(self, send):
        self.send = send
        self.sessions = {}
        self.done = queue.Queue()       # (man, gateway MAN, request, packets) from the fetches

    def uplink(self, man, dest, data):
        """An HPDATA MPAK from a handheld, from the higher protocol id on"""
        try:
            p = packet_parse(data)
        except ValueError as e:
            log('MAN %06X: HPDATA ignored (%s): %s' % (man, e, data.hex()))
            return
        s = self.sessions.setdefault(man, Session())
        if p.flags & F_ENCRYPTED:
            log('MAN %06X: Go.Web wants encryption, which is not supported: set "Encryption Method" to '
                '"Type I" in its preferences' % man)
        elif p.flags & F_CONTROL:
            self.control(man, dest, s, p)
        elif p.port == PUSH_SETTING_PORT:
            log('MAN %06X: Go.Web push setting, ignored' % man)
        elif p.flags & F_DATA:
            self.request_block(man, dest, s, p)

    def control(self, man, dest, s, p):
        """Acknowledgements of the last answer; the blocks that are missing go again"""
        if p.command != CONTROL_RECEIVED or p.port != (s.request or (0,))[0]:
            return
        missing = [i for i in range(len(s.answer)) if i not in p.data]
        log('MAN %06X: Go.Web misses blocks %s' % (man, missing))
        for i in missing:
            self.send(man, s.answer[i], dest, CT_HPDATA)

    def request_block(self, man, dest, s, p):
        """A block of a request; the last field of a longer request is the number of its last block"""
        if p.block == 0:
            s.blocks = {}
        s.blocks[p.block] = p.data
        if p.blocks:
            head = (F_CONTROL, CONTROL_RECEIVED, 0, p.blocks, 0, 0)
            self.send(man, packet_build(p.port, head, bytes(sorted(s.blocks))), dest, CT_HPDATA)
            if len(s.blocks) <= p.blocks:
                return
        data = b''.join(s.blocks[i] for i in sorted(s.blocks))
        if s.request == (p.port, data):
            log('MAN %06X: Go.Web asks again, %d blocks' % (man, len(s.answer)))
            for packet in s.answer:
                self.send(man, packet, dest, CT_HPDATA)
            return
        try:
            req = request_parse(data, p.flags & F_COMPRESSED)
        except ValueError as e:
            log('MAN %06X: Go.Web request not decoded (%s): %s' % (man, e, data.hex()))
            return
        s.request, s.answer = (p.port, data), []
        log('MAN %06X: Go.Web %s' % (man, req.url))
        threading.Thread(target=self.work, args=(man, dest, s, req), daemon=True).start()

    def work(self, man, dest, s, req):
        request = s.request
        try:
            page = self.page(s, req)
        except Exception as e:  # noqa: BLE001  any failure becomes an answer, never a lost request
            page = page_build(req.url, *message_page('Not available', '%s\n%s' % (req.url, e)), lifetime=0)
        self.done.put((man, dest, request, answer_packets(request[0], page)))

    def answers(self):
        """Sends the answers that are ready; one to a request the user has left is dropped"""
        while not self.done.empty():
            man, dest, request, packets = self.done.get_nowait()
            s = self.sessions[man]
            if s.request != request:
                continue
            s.answer = packets
            log('MAN %06X: Go.Web answer, %d blocks' % (man, len(packets)))
            for packet in packets:
                self.send(man, packet, dest, CT_HPDATA)

    def page(self, s, req):
        """The answer to a request, uncompressed"""
        u = urllib.parse.urlsplit(req.url)
        url, body = req.url, None
        if u.hostname == OWN_HOST and u.path == MORE_PATH:
            n = int(urllib.parse.parse_qs(u.query)['n'][0])
            return self.part(s, req, n)
        if u.hostname == OWN_HOST and u.path == FORM_PATH:
            url, body = form_target(u.query)
            u = urllib.parse.urlsplit(url)
        if u.hostname == OWN_HOST and u.path == OPEN_PATH:
            url = urllib.parse.parse_qs(u.query).get('url', [''])[0].strip()
            url = url if '://' in url else 'http://' + url
        elif (u.hostname or '').endswith(HOME_HOSTS) or u.hostname in (OWN_HOST, HOME_HOST):
            url = GOWEB_HOME
        if not WEB:
            title, records = message_page('Web', 'The web gateway is off.')
        elif url:
            got = fetch(url, s.jar, body)
            title, records = page_of(got, req.width)
            url = got.url
        else:
            url = 'http://%s/' % OWN_HOST
            title, records = read_page(HOME_PAGE, url)
        room = min(max(req.page_max, PAGE_MIN), PAGE_MAX) - PAGE_RESERVE - len(url)
        s.pages, s.source = split_pages(with_pictures(records, req, s.jar), room), (url, title)
        return self.part(s, req, 0)

    @staticmethod
    def part(s, req, n):
        """Page n of the last long page"""
        url, title = s.source
        if n >= len(s.pages):
            raise ValueError('The rest of this page is no longer here. Open it again.')
        records = list(s.pages[n])
        if n + 1 < len(s.pages):
            more = own_url(MORE_PATH, n=n + 1, id=zlib.crc32(url.encode()))
            records.append(Record(ACTIVE, LINK | PARAGRAPH, b'More (%d of %d)' % (n + 2, len(s.pages)),
                                  more.encode()))
        return page_build(req.url if n else url, title, records)


# ------------------------------------------------------------------ test
def _test_compress():
    # the request for the start page, as a handheld sends it
    assert compress(b'http://device:home/').hex() == '30d5fe7f3082f3b4b9f695983c0ab17bf2'
    texts = [b'', b'a', b'aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa', bytes(range(256)) * 12,
             b'The quick brown fox jumps over the lazy dog. ' * 300]
    for text in texts:
        assert decompress(compress(text)) == text
    assert len(compress(texts[-1])) * 10 < len(texts[-1])
    try:
        decompress(compress(b'some text')[:4])
    except ValueError:
        return
    raise AssertionError('data cut off not noticed')


def _test_html():
    title, records = read_page('''<title>A  page</title><style>x</style><h1>Head</h1>
        <p>Some <b>bold</b> text, <a href="/b?c=1">a link</a>.<ul><li>one<li>two</ul><hr>
        <img src="p.png" alt="pic"><form action="s" method=post><input name=q value="a b">
        <select name=c><option value=1>One<option value=2 selected>Two</select>
        <input type=radio name=r value=x><input type=radio name=r value=y checked>
        <input type=hidden name=h value="$1"><input type=submit name=go value=Go></form>''', 'http://host/a')
    assert title == 'A page'
    by_kind = collections.Counter(type(r).__name__ for r in records)
    assert by_kind['PictureRef'] == 1
    records = with_pictures(records, Request('', False, WIDTH_957, 0), None)
    assert records[0] == Record(TEXT, PARAGRAPH | BOLD, b'Head')
    assert Record(ACTIVE, LINK, b'a link', b'http://host/b?c=1') in records
    assert Record(TEXT, BULLET, b'two') in records
    assert any(r.text == b'[pic]' for r in records)
    values = [r.attr for r in records if r.kind == VARIABLE]
    assert values == [b'a b', b'2|Two', b'y|y']
    url = next(r.attr for r in records if r.flags & BUTTON).decode()
    names = [r.text.decode() for r in records if r.kind == VARIABLE]
    for name, value in zip(names, ('%E9', '2', 'y'), strict=True):
        url = url.replace('$(%s:esc)' % name, value)
    target = form_target(urllib.parse.urlsplit(url).query)
    assert target == ('http://host/s', b'q=%C3%A9&c=2&r=y&h=%241&go=Go')
    page = page_build('http://host/a', title, records)
    assert records_parse(page)[2:] == records


def _test_gateway():
    sent = []
    g = Gateway(lambda *mpak: sent.append(mpak))
    request = compress(b'http://www.goamerica.net/\0') + OPTIONS.pack(0x40000001, 0x80000000 | 12000)
    uplink = bytes([HPID]) + ADDRESS.pack(MARK, 5001, PORT) + LONG.pack(0x11, 0, 0, 0, 0, 0) + request
    g.uplink(1, 2, uplink)
    until = time.monotonic() + 10
    while g.done.empty() and time.monotonic() < until:
        time.sleep(0.01)
    g.answers()
    man, data, sender, kind = sent[0]
    assert (man, sender, kind) == (1, 2, CT_HPDATA)
    assert ADDRESS.unpack_from(data, 1) == (MARK, PORT, 5001)
    page = decompress(b''.join(d[1 + ADDRESS.size + LONG.size:] for _, d, _, _ in sent))
    assert records_parse(page)[0].kind == HEAD
    count = len(sent)
    g.uplink(1, 2, uplink)
    assert sent[count:] == sent[:count]
    g.uplink(1, 2, bytes([HPID]) + ADDRESS.pack(MARK, 5001, PORT) + LONG.pack(F_CONTROL, 1, 0, count, 0, 0))
    assert len(sent) == 3 * count


def _test_picture():
    if Image is None:
        return
    im = Image.new('L', (9, 10), WHITE)
    im.putpixel((8, 9), 0)
    data = picture_build(im)
    assert data == bytes([0, 9, 0, 10]) + bytes(11) + b'\x02'
    f = io.BytesIO()
    Image.new('RGB', (1000, 500)).save(f, 'PNG')
    assert picture(f.getvalue(), WIDTH_957)[:4] == bytes([0, 152, 0, 76])
    assert picture(b'no image', WIDTH_957) is None


def selftest():
    for test in (_test_compress, _test_html, _test_gateway, _test_picture):
        test()
        print('%s ok' % test.__name__)


def main(args):
    if args == ['--selftest']:
        selftest()
        return
    if not args:
        sys.exit(__doc__)
    s = Session()
    page = Gateway(None).page(s, Request(args[0], True, WIDTH_957, 12000))
    print('%d bytes, compressed %d' % (len(page), len(compress(page))))
    for i, r in enumerate(records_parse(page)):
        if r.kind != PICTURE:
            print('%02X %08X %r %r' % r)
            continue
        w, h = struct.unpack_from('>HH', r.text)
        print('%02X %08X picture %d x %d %r' % (r.kind, r.flags, w, h, r.attr))
        if args[1:]:
            rows = r.text[4:]
            im = Image.new('1', (w, h))
            im.putdata([not rows[y // BYTE * w + x] >> y % BYTE & 1 for y in range(h) for x in range(w)])
            im.save('%s/%03d.png' % (args[1], i))


if __name__ == '__main__':
    main(sys.argv[1:])
