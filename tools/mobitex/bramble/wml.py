#!/usr/bin/env python3
"""Compiled WML (WMLC) for the BlackBerry 950/957 browser (handheld software 2.5).

The 2.5 browser shows two content types: text/plain and application/vnd.wap.wmlc,
WML 1.1 in the WAP binary XML form (WBXML).  This module writes such decks, reads them
back (for tests), and turns an HTML page into one or more decks.

What the browser reads
----------------------
    version (1 byte)        must be below 4; we send 0x01 (WBXML 1.1)
    public id (mb_u_int32)  2, 4, 9 or 10 (WML 1.0 .. 1.3); we send 4 (WML 1.1)
    charset (1 byte)        must be 4 (ISO-8859-1): text is Latin-1 bytes, no UTF-8
    string table length (mb_u_int32), string table
    body: one element

Tokens in the body:
    01           END
    03 text 00   inline string (Latin-1)
    83 index     string from the string table
    40-42, 80-82 variable references ($(name)); C3 len data: opaque
    05-3F        element; | 0x40 = has content, | 0x80 = has attributes
    00           (code-page switch) is not accepted at all, so only page 0 exists.
    02           (character entity) is read and dropped: send the character inline.
    04/44/84/C4  (literal tag) loses its string reference: never send.
Attributes: an attribute-start token (< 0x80), then value parts (inline or table
strings, variables, or the WML 1.1 value tokens 85..A0) up to the next start or END.

Elements the browser builds: wml, card, p, br, a, anchor, go, prev, noop, refresh,
do, onevent, template, head, access, timer, setvar, postfield, img, input, select,
option, table, tr, td.  Other tags (b, i, u, em, strong, big, small, fieldset, optgroup,
meta) are skipped: their content flows into the parent.  Attributes used here:
card title (the page title on the screen) and id; p align (center/left/right); a href and
title.  Text is laid out with word wrap; a literal '$' in an inline string is text.

Pages for the 957 are kept small (PAGE_BYTES of WMLC each); a longer HTML page becomes
several decks, each ending in a "More" link to the next one.
"""
import html
import html.parser
import re
import sys
import unicodedata
import urllib.parse

CONTENT_TYPE = 'application/vnd.wap.wmlc'
WBXML_VERSION = 0x01
PUBLIC_ID_WML11 = 0x04
CHARSET_LATIN1 = 0x04
ACCEPTED_PUBLIC_IDS = (2, 4, 9, 10)

PAGE_BYTES = 2800           # WMLC bytes per deck before a page is split
TITLE_MAX = 26              # characters of the card title (the 957 shows about 26)
LINK_TEXT_MAX = 60
URL_MAX = 900               # longer links are shown as text

END, STR_I, STR_T, OPAQUE = 0x01, 0x03, 0x83, 0xC3

# WML 1.1 tag tokens (code page 0)
TAGS = {
    'a': 0x1C, 'td': 0x1D, 'tr': 0x1E, 'table': 0x1F, 'p': 0x20, 'postfield': 0x21,
    'anchor': 0x22, 'access': 0x23, 'b': 0x24, 'big': 0x25, 'br': 0x26, 'card': 0x27,
    'do': 0x28, 'em': 0x29, 'fieldset': 0x2A, 'go': 0x2B, 'head': 0x2C, 'i': 0x2D,
    'img': 0x2E, 'input': 0x2F, 'meta': 0x30, 'noop': 0x31, 'prev': 0x32, 'onevent': 0x33,
    'optgroup': 0x34, 'option': 0x35, 'refresh': 0x36, 'select': 0x37, 'small': 0x38,
    'strong': 0x39, 'template': 0x3B, 'timer': 0x3C, 'u': 0x3D, 'setvar': 0x3E, 'wml': 0x3F,
}
TAG_NAMES = {v: k for k, v in TAGS.items()}

# WML 1.1 attribute-start tokens: (name, value prefix)
ATTR_STARTS = {
    0x05: ('accept-charset', ''), 0x06: ('align', 'bottom'), 0x07: ('align', 'center'),
    0x08: ('align', 'left'), 0x09: ('align', 'middle'), 0x0A: ('align', 'right'),
    0x0B: ('align', 'top'), 0x0C: ('alt', ''), 0x0D: ('content', ''), 0x0F: ('domain', ''),
    0x10: ('emptyok', 'false'), 0x11: ('emptyok', 'true'), 0x12: ('format', ''),
    0x13: ('height', ''), 0x14: ('hspace', ''), 0x15: ('ivalue', ''), 0x16: ('iname', ''),
    0x18: ('label', ''), 0x19: ('localsrc', ''), 0x1A: ('maxlength', ''),
    0x1B: ('method', 'get'), 0x1C: ('method', 'post'), 0x1D: ('mode', 'nowrap'),
    0x1E: ('mode', 'wrap'), 0x1F: ('multiple', 'false'), 0x20: ('multiple', 'true'),
    0x21: ('name', ''), 0x22: ('newcontext', 'false'), 0x23: ('newcontext', 'true'),
    0x24: ('onpick', ''), 0x25: ('onenterbackward', ''), 0x26: ('onenterforward', ''),
    0x27: ('ontimer', ''), 0x28: ('optional', 'false'), 0x29: ('optional', 'true'),
    0x2A: ('path', ''), 0x2E: ('scheme', ''), 0x2F: ('sendreferer', 'false'),
    0x30: ('sendreferer', 'true'), 0x31: ('size', ''), 0x32: ('src', ''),
    0x33: ('ordered', 'true'), 0x34: ('ordered', 'false'), 0x35: ('tabindex', ''),
    0x36: ('title', ''), 0x37: ('type', ''), 0x38: ('type', 'accept'),
    0x39: ('type', 'delete'), 0x3A: ('type', 'help'), 0x3B: ('type', 'password'),
    0x3C: ('type', 'onpick'), 0x3D: ('type', 'onenterbackward'),
    0x3E: ('type', 'onenterforward'), 0x3F: ('type', 'ontimer'), 0x45: ('type', 'options'),
    0x46: ('type', 'prev'), 0x47: ('type', 'reset'), 0x48: ('type', 'text'),
    0x49: ('type', 'vnd.'), 0x4A: ('href', ''), 0x4B: ('href', 'http://'),
    0x4C: ('href', 'https://'), 0x4D: ('value', ''), 0x4E: ('vspace', ''),
    0x4F: ('width', ''), 0x50: ('xml:lang', ''), 0x52: ('align', ''), 0x53: ('columns', ''),
    0x54: ('class', ''), 0x55: ('id', ''), 0x56: ('forua', 'false'), 0x57: ('forua', 'true'),
    0x58: ('src', 'http://'), 0x59: ('src', 'https://'), 0x5A: ('http-equiv', ''),
    0x5B: ('http-equiv', 'Content-Type'),
    0x5C: ('content', 'application/vnd.wap.wmlc;charset='), 0x5D: ('http-equiv', 'Expires'),
}
# WML 1.1 attribute-value tokens (only read, never written: values go inline)
ATTR_VALUES = {
    0x85: '.com/', 0x86: '.edu/', 0x87: '.net/', 0x88: '.org/', 0x89: 'accept',
    0x8A: 'bottom', 0x8B: 'clear', 0x8C: 'delete', 0x8D: 'help', 0x8E: 'http://',
    0x8F: 'http://www.', 0x90: 'https://', 0x91: 'https://www.', 0x93: 'middle',
    0x94: 'nowrap', 0x95: 'onpick', 0x96: 'onenterbackward', 0x97: 'onenterforward',
    0x98: 'ontimer', 0x99: 'options', 0x9A: 'password', 0x9B: 'reset', 0x9D: 'text',
    0x9E: 'top', 0x9F: 'unknown', 0xA0: 'wrap',
}
# whole name="value" pairs that have a token of their own; other values go inline after
# the plain name token
_ATTR_EXACT = {(n, v): t for t, (n, v) in ATTR_STARTS.items() if v and n not in ('href', 'src')
               and not v.endswith(('.', '=', '/'))}
_ATTR_NAME = {n: t for t, (n, v) in ATTR_STARTS.items() if not v}


class WmlError(ValueError):
    pass


# ------------------------------------------------------------------ text
_PUNCT = {
    0x2018: "'", 0x2019: "'", 0x201A: "'", 0x201B: "'", 0x2032: "'", 0x201C: '"',
    0x201D: '"', 0x201E: '"', 0x201F: '"', 0x2033: '"', 0x2010: '-', 0x2011: '-',
    0x2012: '-', 0x2013: '-', 0x2014: '-', 0x2015: '-', 0x2212: '-', 0x2026: '...',
    0x2022: '*', 0x2023: '*', 0x25CF: '*', 0x25AA: '*', 0x2027: '-', 0x20AC: 'EUR',
    0x2122: '(TM)', 0x2190: '<-', 0x2192: '->', 0x2039: '<', 0x203A: '>', 0x2044: '/',
    0x00A0: ' ', 0x2002: ' ', 0x2003: ' ', 0x2009: ' ', 0x200A: ' ', 0x202F: ' ',
    0x200B: '', 0x200C: '', 0x200D: '', 0x2060: '', 0xFEFF: '', 0x00AD: '',
}


def latin1(s):
    """Text -> Latin-1 bytes the handheld can show: letters outside Latin-1 lose their
    accents or become '?'; control characters except newline are dropped."""
    out = []
    for ch in s:
        o = ord(ch)
        if o in _PUNCT:
            out.append(_PUNCT[o])
        elif o == 10 or 0x20 <= o < 0x7F or 0xA0 <= o <= 0xFF:
            out.append(ch)
        elif o == 9:
            out.append(' ')
        elif o < 0x20 or 0x7F <= o < 0xA0:
            continue
        else:
            d = unicodedata.normalize('NFKD', ch)
            d = ''.join(c for c in d if ord(c) < 0x100 and not unicodedata.combining(c))
            out.append(d if d and all(0x20 <= ord(c) for c in d) else '?')
    return ''.join(out).encode('latin-1')


def mb_uint(v):
    out = [v & 0x7F]
    v >>= 7
    while v:
        out.append(0x80 | (v & 0x7F))
        v >>= 7
    return bytes(reversed(out))


def read_mb_uint(data, pos):
    v = 0
    for _ in range(5):
        if pos >= len(data):
            raise WmlError('truncated number')
        b = data[pos]
        pos += 1
        v = (v << 7) | (b & 0x7F)
        if not b & 0x80:
            return v, pos
    raise WmlError('number too long')


# ------------------------------------------------------------------ element tree
class El:
    """A WML element: tag, attributes [(name, value)], children (El or str)."""
    __slots__ = ('tag', 'attrs', 'children')

    def __init__(self, tag, attrs=None, children=None):
        if tag not in TAGS:
            raise WmlError('no token for <%s>' % tag)
        self.tag = tag
        self.attrs = list(attrs or [])
        self.children = list(children or [])

    def add(self, *kids):
        self.children.extend(kids)
        return self

    def xml(self):
        a = ''.join(' %s="%s"' % (n, html.escape(v)) for n, v in self.attrs)
        if not self.children:
            return '<%s%s/>' % (self.tag, a)
        inner = ''.join(c.xml() if isinstance(c, El) else html.escape(c, quote=False)
                        for c in self.children)
        return '<%s%s>%s</%s>' % (self.tag, a, inner, self.tag)


def _encode_attr(name, value):
    t = _ATTR_EXACT.get((name, value))
    if t is not None:
        return bytes([t])
    t = _ATTR_NAME.get(name)
    if t is None:
        raise WmlError('no token for attribute %s' % name)
    out = bytes([t])
    if value:
        out += _inline(value)
    return out


def _inline(text):
    b = latin1(text) if isinstance(text, str) else bytes(text)
    if b'\0' in b:
        raise WmlError('NUL in text')
    return bytes([STR_I]) + b + b'\0'


def _encode_el(el, out):
    tok = TAGS[el.tag]
    if el.attrs:
        tok |= 0x80
    if el.children:
        tok |= 0x40
    out.append(tok)
    if el.attrs:
        for n, v in el.attrs:
            out += _encode_attr(n, v)
        out.append(END)
    if el.children:
        text = []
        for c in el.children:
            if isinstance(c, El):
                if text:
                    out += _inline(''.join(text))
                    text = []
                _encode_el(c, out)
            elif c:
                text.append(c)
        if text:
            out += _inline(''.join(text))
        out.append(END)


def encode(root):
    """El tree (root <wml>) -> WMLC bytes as the 2.5 browser reads them."""
    if root.tag != 'wml':
        raise WmlError('root must be <wml>')
    out = bytearray([WBXML_VERSION, PUBLIC_ID_WML11, CHARSET_LATIN1, 0])
    _encode_el(root, out)
    return bytes(out)


def decode(data):
    """WMLC -> XML text, refusing what the 2.5 browser refuses (see module doc)."""
    if len(data) < 4:
        raise WmlError('too short')
    if data[0] >= 4:
        raise WmlError('version %d' % data[0])
    pid, pos = read_mb_uint(data, 1)
    if pid == 0:
        raise WmlError('public id from the string table')
    if pid not in ACCEPTED_PUBLIC_IDS:
        raise WmlError('public id %d' % pid)
    if data[pos] != CHARSET_LATIN1:
        raise WmlError('charset %d' % data[pos])
    n, pos = read_mb_uint(data, pos + 1)
    strtbl = data[pos:pos + n]
    pos += n

    def table_str(i):
        e = strtbl.find(b'\0', i)
        if i >= len(strtbl) or e < 0:
            raise WmlError('bad string table index %d' % i)
        return strtbl[i:e].decode('latin-1')

    def value_part(pos):
        b = data[pos]
        if b == STR_I:
            e = data.index(b'\0', pos + 1)
            return data[pos + 1:e].decode('latin-1'), e + 1
        if b == STR_T:
            i, pos = read_mb_uint(data, pos + 1)
            return table_str(i), pos
        if b in ATTR_VALUES:
            return ATTR_VALUES[b], pos + 1
        if b in (0x40, 0x41, 0x42):
            e = data.index(b'\0', pos + 1)
            return '$(%s)' % data[pos + 1:e].decode('latin-1'), e + 1
        if b in (0x80, 0x81, 0x82):
            i, pos = read_mb_uint(data, pos + 1)
            return '$(%s)' % table_str(i), pos
        if b == OPAQUE:
            n, pos = read_mb_uint(data, pos + 1)
            return '', pos + n
        raise WmlError('token %02X in a value' % b)

    def element(pos):
        tok = data[pos]
        if tok in (0, 2):
            raise WmlError('token %02X not accepted' % tok)
        if tok & 0x3F == 4:
            raise WmlError('literal tag')
        tag = TAG_NAMES.get(tok & 0x3F)
        if tag is None:
            raise WmlError('unknown tag %02X' % tok)
        pos += 1
        attrs = ''
        if tok & 0x80:
            while data[pos] != END:
                a = data[pos]
                if a >= 0x80 or a not in ATTR_STARTS:
                    raise WmlError('attribute token %02X' % a)
                name, val = ATTR_STARTS[a]
                pos += 1
                while data[pos] != END and data[pos] >= 0x80 or data[pos] in (STR_I, 0x40, 0x41, 0x42):
                    v, pos = value_part(pos)
                    val += v
                attrs += ' %s="%s"' % (name, html.escape(val))
            pos += 1
        if not tok & 0x40:
            return '<%s%s/>' % (tag, attrs), pos
        inner = []
        while data[pos] != END:
            b = data[pos]
            if b in (STR_I, STR_T, 0x40, 0x41, 0x42, 0x80, 0x81, 0x82, OPAQUE):
                v, pos = value_part(pos)
                inner.append(html.escape(v, quote=False))
            elif b in (0, 2):
                raise WmlError('token %02X not accepted' % b)
            else:
                s, pos = element(pos)
                inner.append(s)
        return '<%s%s>%s</%s>' % (tag, attrs, ''.join(inner), tag), pos + 1

    try:
        xml, pos = element(pos)
    except IndexError:
        raise WmlError('truncated')
    if pos != len(data):
        raise WmlError('%d bytes after the body' % (len(data) - pos))
    return xml


# ------------------------------------------------------------------ simple cards
def card(title, paragraphs, card_id='c'):
    """A one-card deck: paragraphs are El('p') or lists of str / El (br, a)."""
    c = El('card', [('id', card_id), ('title', _cut(title, TITLE_MAX))])
    for p in paragraphs:
        c.add(p if isinstance(p, El) else El('p', children=p))
    return El('wml', children=[c])


def message_deck(title, text):
    """A card with a title and text (lines kept): for errors and notices."""
    paras = []
    for block in re.split(r'\n\s*\n', text.strip()):
        kids = []
        for i, line in enumerate(block.split('\n')):
            if i:
                kids.append(El('br'))
            kids.append(line)
        paras.append(kids)
    return encode(card(title, paras or [['']]))


def error_deck(status, reason, text=''):
    title = ('%d %s' % (status, reason or '')).strip()
    return message_deck(title, text or title)


def _cut(s, n):
    s = ' '.join(s.split())
    return s if len(s) <= n else s[:n - 3].rstrip() + '...'


# ------------------------------------------------------------------ HTML -> WML
_BLOCK = {'p', 'div', 'h1', 'h2', 'h3', 'h4', 'h5', 'h6', 'ul', 'ol', 'dl', 'table', 'tr',
          'blockquote', 'pre', 'section', 'article', 'header', 'footer', 'nav', 'aside',
          'main', 'form', 'fieldset', 'address', 'figure', 'figcaption', 'center', 'hr',
          'details', 'summary', 'caption', 'tbody', 'thead', 'tfoot', 'menu', 'dir'}
_LINE = {'li', 'dt', 'dd', 'option'}
_HEADINGS = {'h1', 'h2', 'h3', 'h4', 'h5', 'h6'}
_SKIP = {'script', 'style', 'template', 'svg', 'math', 'iframe', 'object', 'embed',
         'select', 'textarea', 'button', 'canvas', 'audio', 'video', 'map', 'noembed'}
_VOID = {'br', 'img', 'hr', 'input', 'meta', 'link', 'area', 'base', 'col', 'embed',
         'param', 'source', 'track', 'wbr'}


class Doc:
    """An HTML page reduced to what the handheld can show: a title and paragraphs,
    each a list of items: ('t', text), ('br',), ('a', url, text)."""

    def __init__(self, title='', paras=None):
        self.title = title
        self.paras = paras or []


class _HtmlReader(html.parser.HTMLParser):
    def __init__(self, base):
        super().__init__(convert_charrefs=True)
        self.base = base
        self.title = None
        self.paras = []
        self.cur = []
        self.skip = []          # stack of tags whose content is dropped
        self.in_title = False
        self.title_parts = []
        self.pre = 0
        self.link = None        # [url, text parts]
        self.lists = []

    # -- structure
    def _para(self):
        self._end_link()
        items = _tidy(self.cur, self.pre)
        if any(it[0] == 'a' or it[0] == 't' and it[1].strip() for it in items):
            self.paras.append(items)
        self.cur = []

    def _br(self):
        if self.cur and self.cur[-1] != ('br',):
            self.cur.append(('br',))

    def _text(self, s):
        if self.link is not None:
            self.link[1].append(s)
        elif self.cur and self.cur[-1][0] == 't':
            self.cur[-1] = ('t', self.cur[-1][1] + s)
        else:
            self.cur.append(('t', s))

    def _end_link(self):
        if self.link is None:
            return
        url, parts = self.link
        self.link = None
        text = ' '.join(''.join(parts).split())
        if url and text:
            self.cur.append(('a', url, _cut(text, LINK_TEXT_MAX)))
        elif text:
            self._text(text)

    # -- parser callbacks
    def handle_starttag(self, tag, attrs):
        a = dict(attrs)
        if self.skip:
            if tag not in _VOID:
                self.skip.append(tag)
            return
        if tag == 'title':
            self.in_title = True
            return
        if tag == 'base' and a.get('href'):
            self.base = urllib.parse.urljoin(self.base, a['href'])
            return
        if tag in _SKIP:
            if tag not in _VOID:
                self.skip.append(tag)
            return
        if tag in _BLOCK:
            self._para()
            if tag in _HEADINGS:
                self.cur.append(('sp',))
            if tag == 'pre':
                self.pre += 1
            if tag in ('ul', 'ol', 'menu', 'dir'):
                self.lists.append([tag, 0])
        elif tag in _LINE:
            self._end_link()
            self._br()
            if tag == 'li':
                if self.lists and self.lists[-1][0] == 'ol':
                    self.lists[-1][1] += 1
                    self._text('%d. ' % self.lists[-1][1])
                else:
                    self._text('- ')
            elif tag == 'dd':
                self._text('  ')
        elif tag == 'br':
            self._end_link()
            self.cur.append(('br',))
        elif tag in ('td', 'th'):
            if self.cur and self.cur[-1] != ('br',):
                self._text(' ')
        elif tag == 'a':
            self._end_link()
            self.link = [link_url(self.base, a.get('href')), []]
        elif tag == 'img':
            alt = (a.get('alt') or '').strip()
            if alt:
                self._text('[%s]' % alt)
        elif tag == 'input' and (a.get('type') or '').lower() in ('submit', 'button'):
            pass

    def handle_endtag(self, tag):
        if self.skip:
            if tag in self.skip:
                while self.skip and self.skip.pop() != tag:
                    pass
            return
        if tag == 'title':
            self.in_title = False
            return
        if tag == 'a':
            self._end_link()
        elif tag in _BLOCK:
            self._para()
            if tag == 'pre' and self.pre:
                self.pre -= 1
            if tag in ('ul', 'ol', 'menu', 'dir') and self.lists:
                self.lists.pop()
        elif tag in _LINE:
            self._end_link()
        elif tag == 'tr':
            self._br()

    def handle_startendtag(self, tag, attrs):
        self.handle_starttag(tag, attrs)
        if tag not in _VOID:
            self.handle_endtag(tag)

    def handle_data(self, data):
        if self.in_title:
            self.title_parts.append(data)
            return
        if self.skip:
            return
        if self.pre:
            lines = data.split('\n')
            for i, line in enumerate(lines):
                if i:
                    self._end_link()
                    self.cur.append(('br',))
                if line:
                    self._text(line)
        else:
            self._text(re.sub(r'\s+', ' ', data))

    def close(self):
        super().close()
        self._para()


def _tidy(items, pre=False):
    """No blanks at the start or end of a line, no empty lines at the start or end."""
    out = []
    for i, it in enumerate(items):
        if it[0] == 't':
            t = it[1]
            if not pre:
                if not out or out[-1] == ('br',):
                    t = t.lstrip()
                if i + 1 == len(items) or items[i + 1] == ('br',):
                    t = t.rstrip()
            if not t:
                continue
            it = ('t', t)
        elif it == ('br',) and (not out or out[-1] in (('br',), ('sp',)) and not pre):
            continue
        elif it == ('sp',) and out:
            continue
        out.append(it)
    while out and out[-1] in (('br',), ('sp',)):
        out.pop()
    return out


def link_url(base, href):
    """An HTML href -> an absolute URL the handheld can follow, or None (shown as text)."""
    if not href:
        return None
    href = href.strip()
    if href.startswith('#') or href.lower().startswith(('javascript:', 'data:', 'tel:', 'sms:')):
        return None
    url = urllib.parse.urljoin(base, href)
    u = urllib.parse.urlsplit(url)
    if u.scheme == 'mailto':
        return url
    if u.scheme not in ('http', 'https') or not u.netloc:
        return None
    url = urllib.parse.urlunsplit((u.scheme, u.netloc, u.path or '/', u.query, ''))
    url = ascii_url(url)
    return url if len(url) <= URL_MAX else None


def ascii_url(url):
    """Percent-encode what is not printable ASCII (the handheld's request line and
    headers carry 0x20..0x7E only); the host name goes to IDNA."""
    u = urllib.parse.urlsplit(url)
    host = u.netloc
    try:
        host.encode('ascii')
    except UnicodeEncodeError:
        userinfo, _, hp = host.rpartition('@')
        h, sep, port = hp.partition(':')
        try:
            h = h.encode('idna').decode('ascii')
        except UnicodeError:
            h = urllib.parse.quote(h)
        host = (userinfo + '@' if userinfo else '') + h + sep + port
    safe = "/:@!$&'()*+,;=-._~%?"
    path = urllib.parse.quote(u.path, safe=safe)
    query = urllib.parse.quote(u.query, safe=safe)
    return urllib.parse.urlunsplit((u.scheme, host, path, query, ''))


def _sniff_charset(raw):
    m = re.search(rb'<meta[^>]+charset=["\']?([\w.:-]+)', raw[:4096], re.I)
    return m.group(1).decode('ascii', 'replace') if m else None


def decode_html(raw, charset=None):
    for cs in (charset, _sniff_charset(raw), 'utf-8'):
        if not cs:
            continue
        try:
            return raw.decode(cs)
        except (LookupError, UnicodeDecodeError):
            continue
    return raw.decode('latin-1')


def html_doc(raw, url, charset=None):
    """HTML bytes -> Doc (title, paragraphs with absolute links)."""
    text = decode_html(raw, charset) if isinstance(raw, bytes) else raw
    r = _HtmlReader(url)
    r.feed(text)
    r.close()
    title = ' '.join(''.join(r.title_parts).split()) or url_title(url)
    return Doc(title, r.paras)


def text_doc(text, url):
    """Plain text -> Doc: blank lines separate paragraphs, lines are kept."""
    paras = []
    for block in re.split(r'\n[ \t]*\n', text.replace('\r\n', '\n').replace('\r', '\n')):
        items = [('sp',)]
        for line in block.split('\n'):
            if len(items) > 1:
                items.append(('br',))
            items.append(('t', line.rstrip()))
        items = _tidy(items, pre=True)
        if any(it[0] == 't' and it[1].strip() for it in items):
            paras.append(items)
    return Doc(url_title(url), paras)


def doc_text(doc):
    """The text of a Doc, a line per paragraph or line break (links as their text)."""
    lines = []
    for p in doc.paras:
        line = ''
        for it in p:
            if it[0] == 'br':
                lines.append(line)
                line = ''
            elif it[0] in ('t', 'a'):
                line += it[-1]
        lines.append(line)
    return '\n'.join(lines)


def url_title(url):
    u = urllib.parse.urlsplit(url or '')
    name = urllib.parse.unquote(u.path.rstrip('/').rsplit('/', 1)[-1])
    return name or u.hostname or 'Page'


# ------------------------------------------------------------------ pages
def _item_els(items):
    out = []
    for it in items:
        if it[0] == 't':
            out.append(it[1])
        elif it[0] == 'br':
            out.append(El('br'))
        elif it[0] == 'a':
            out.append(El('a', [('href', it[1])], [it[2]]))
    return out


def _para_els(items, first):
    """A paragraph; one marked ('sp',) (a heading, a paragraph of a text file) gets an
    empty line above it.  The handheld leaves no space between paragraphs and ignores
    <br/> on an empty line; a paragraph holding a blank is an empty line."""
    kids = _item_els(items)
    if items and items[0] == ('sp',) and not first:
        return [El('p', children=[' ']), El('p', children=kids)]
    return [El('p', children=kids)]


def _item_size(it):
    if it[0] == 't':
        return len(it[1]) + 2
    if it[0] in ('br', 'sp'):
        return 1
    return len(it[1]) + len(it[2]) + 7


def _split_items(items, room):
    """Cut a paragraph so that the first part takes about `room` bytes."""
    head, used = [], 0
    for i, it in enumerate(items):
        n = _item_size(it)
        if used + n <= room:
            head.append(it)
            used += n
            continue
        if it[0] == 't' and room - used > 40:
            cut = it[1].rfind(' ', 0, room - used - 2)
            if cut < 20:
                cut = room - used - 2
            head.append(('t', it[1][:cut]))
            return head, [('t', it[1][cut:].lstrip())] + items[i + 1:]
        if not head:            # a single item bigger than a page: take it anyway
            return [it], items[i + 1:]
        return head, items[i:]
    return head, []


def paginate(doc, budget=PAGE_BYTES):
    """Doc -> list of pages, each a list of paragraphs, every page within `budget`
    estimated bytes (title, More link and markup are left room for)."""
    room = budget - len(doc.title) - 120
    room = max(room, 300)
    pages, page, used = [], [], 0
    queue = [list(p) for p in doc.paras]
    while queue:
        p = queue.pop(0)
        n = sum(_item_size(it) for it in p) + 3
        if used + n <= room:
            page.append(p)
            used += n
            continue
        free = room - used
        if free > 200 or not page:
            head, rest = _split_items(p, free - 3)
            if head:
                page.append(head)
            if rest:
                queue.insert(0, rest)
        else:
            queue.insert(0, p)
        pages.append(page)
        page, used = [], 0
    if page or not pages:
        pages.append(page)
    return pages


def page_deck(doc, pages, n, more_url=None):
    """Deck for page n (0-based) of `pages`; more_url(n) gives the next page's URL."""
    title = doc.title
    if len(pages) > 1:
        tag = ' (%d/%d)' % (n + 1, len(pages))
        title = _cut(title, TITLE_MAX - len(tag)) + tag
    paras = [e for i, p in enumerate(pages[n]) for e in _para_els(p, i == 0)] or [['']]
    if n + 1 < len(pages) and more_url:
        paras.append([El('a', [('href', more_url(n + 1))], ['More (%d/%d)' % (n + 2, len(pages))])])
    deck = encode(card(title, paras))
    return deck


# ------------------------------------------------------------------ self-test
def selftest():
    ok = 0
    # header, tokens and a known compiled deck
    deck = encode(El('wml', children=[El('card', [('id', 'c'), ('title', 'Hi')], [
        El('p', [('align', 'center')], ['Hello', El('br'), El('a', [('href', 'http://x/')], ['go'])])])]))
    want = bytes.fromhex('01040400' '7f' 'e7' '5503' + b'c'.hex() + '00' '3603' + b'Hi'.hex() + '00' '01'
                         'e0' '07' '01' '03' + b'Hello'.hex() + '00' '26'
                         'dc' '4a03' + b'http://x/'.hex() + '00' '01' '03' + b'go'.hex() + '00' '01'
                         '01' '01' '01')
    assert deck == want, deck.hex()
    assert decode(deck) == ('<wml><card id="c" title="Hi"><p align="center">Hello<br/>'
                            '<a href="http://x/">go</a></p></card></wml>'), decode(deck)
    ok += 1
    # what the handheld refuses
    for bad, why in ((b'\x04\x04\x04\x00\x3f', 'version'), (b'\x01\x04\x6a\x00\x3f', 'charset'),
                     (b'\x01\x01\x04\x00\x3f', 'public id'), (b'\x01\x04\x04\x00\x7f\x00\x01', 'token 00'),
                     (b'\x01\x04\x04\x00\x7f\x02\x41\x01', 'token 02'), (b'\x01\x04\x04\x00\x44\x00\x01', 'literal')):
        try:
            decode(bad)
        except WmlError as e:
            assert why in str(e), (why, e)
        else:
            raise AssertionError(why)
    ok += 1
    # Latin-1 text
    assert latin1('café “x” – €1 Ωmega\x07\n') == b'caf\xe9 "x" - EUR1 ?mega\n'
    assert mb_uint(0) == b'\0' and mb_uint(0x80) == b'\x81\x00' and read_mb_uint(b'\x81\x00', 0) == (128, 2)
    ok += 1
    # HTML -> doc
    page = b'''<html><head><title> Test  page </title><style>p{x}</style>
      <script>var a = "<p>no</p>";</script></head><body>
      <h1>Heading</h1><p>Para one with <b>bold</b> and <a href="sub/two.html">a link</a>.</p>
      <ul><li>first</li><li><a href="/abs">second</a></li></ul>
      <p>x<br>y &amp; z &eacute;</p><a href="#top">top</a> <a href="javascript:void(0)">js</a>
      <a href="https://s.example/p?q=\xc3\xa4">sec</a><img src="i.gif" alt="logo"></body></html>'''
    d = html_doc(page, 'http://h:8099/dir/index.html', 'utf-8')
    assert d.title == 'Test page', d.title
    flat = [it for p in d.paras for it in p]
    links = [it[1:] for it in flat if it[0] == 'a']
    assert links == [('http://h:8099/dir/sub/two.html', 'a link'), ('http://h:8099/abs', 'second'),
                     ('https://s.example/p?q=%C3%A4', 'sec')], links
    text = ''.join(it[1] if it[0] == 't' else '|' for it in flat)
    assert 'no' not in text.split() and 'p{x}' not in text and 'Heading' in text
    assert 'y & z \xe9' in text and 'top js' in text and '[logo]' in text and '- first' in text, text
    ok += 1
    # pages
    long = '<title>Long</title>' + ''.join('<p>Paragraph %d %s</p>' % (i, 'word ' * 60) for i in range(40))
    d = html_doc(long.encode(), 'http://h/long.html')
    pages = paginate(d)
    assert len(pages) > 3
    seen = []
    for n in range(len(pages)):
        deck = page_deck(d, pages, n, lambda k: 'http://more/%d' % k)
        assert len(deck) <= PAGE_BYTES, (n, len(deck))
        x = decode(deck)
        assert ('More (%d/%d)' % (n + 2, len(pages)) in x) == (n + 1 < len(pages))
        seen.append(re.sub(r'<[^>]*>', ' ', x.split('<a href="http://more')[0]))
    words = ' '.join(seen).split()
    assert words.count('word') == 40 * 60, words.count('word')
    for i in range(40):
        assert 'Paragraph' in words and str(i) in words
    ok += 1
    # a single huge word, a page with nothing in it, errors
    d = html_doc(b'<p>' + b'x' * 9000 + b'</p>', 'http://h/')
    pages = paginate(d)
    assert sum(len(it[1]) for p in pages for q in p for it in q) == 9000 and len(pages) >= 4
    assert '<card id="c" title="h">' in decode(page_deck(html_doc(b'', 'http://h/'), [[]], 0))
    x = decode(error_deck(404, 'Not Found', 'No such page:\nhttp://h/x'))
    assert x == ('<wml><card id="c" title="404 Not Found"><p>No such page:<br/>http://h/x</p>'
                 '</card></wml>'), x
    ok += 1
    # an empty line above headings (not at the top) and text paragraphs
    d = html_doc(b'<h1>A</h1><p>b</p><h2>C</h2><p>d</p>', 'http://h/')
    x = decode(page_deck(d, paginate(d), 0))
    assert '<card id="c" title="h"><p>A</p><p>b</p><p> </p><p>C</p><p>d</p></card>' in x, x
    d = text_doc('Line 1\nLine 2\n\nPara 2\n', 'http://h/notes.txt')
    assert d.title == 'notes.txt' and len(d.paras) == 2
    x = decode(page_deck(d, paginate(d), 0))
    assert '<p>Line 1<br/>Line 2</p><p> </p><p>Para 2</p>' in x, x
    ok += 1
    return ok


if __name__ == '__main__':
    if len(sys.argv) > 2 and sys.argv[1] == 'html':
        url = sys.argv[3] if len(sys.argv) > 3 else 'http://localhost/'
        d = html_doc(open(sys.argv[2], 'rb').read(), url)
        pages = paginate(d)
        for n in range(len(pages)):
            deck = page_deck(d, pages, n, lambda k: '%s#page%d' % (url, k))
            print('page %d: %d bytes' % (n + 1, len(deck)))
            print(decode(deck))
    elif len(sys.argv) > 2 and sys.argv[1] == 'dump':
        print(decode(open(sys.argv[2], 'rb').read()))
    else:
        print('wml selftest: %d groups ok' % selftest())
