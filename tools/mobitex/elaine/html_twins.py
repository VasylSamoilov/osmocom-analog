#!/usr/bin/env python3
"""HTML twins of the pages Elaine builds in Python: every test page of http://test.mobitex/ (pages.py)
and every sample application page (apps.py), as HTML files under pages/html.mobitex/ with the same
paths, their pictures as PNG files, so that the Python page and the HTML file can be opened side by side.

  html_twins.py generate [FOLDER]   writes the twins (default pages/html.mobitex next to this script).
                                    It OVERWRITES the files there: hand edits of the twins are lost.
  html_twins.py compare [FOLDER]    converts each twin with cml.from_html and compares it with the
                                    Python page: identical, or the CML calls that differ.

Both build the Python pages on the date FIXED_DATE, since some sample figures depend on the day. Links
to pages that have a twin go to html.mobitex; links with a query and form actions stay on test.mobitex,
where Python answers them. CML calls that the HTML subset cannot express are left out of the twin and
show in the comparison."""
import datetime
import difflib
import hashlib
import html
from html.entities import codepoint2name
import inspect
import os
import re
from contextlib import contextmanager
from types import SimpleNamespace

import cml
import pages
import settings

HERE = os.path.dirname(os.path.abspath(__file__))
TWIN_HOST = 'html.mobitex'
FIXED_DATE = datetime.date(2026, 12, 20)
PICTURES = 'pictures'
SIZE_PAGES = (1024, 2048, 4096, 8192)
TEXTSIZE_NORMAL = 3
BLACK = (0, 0, 0)
COLOUR_NAMES = {(0, 0, 0): 'black', (128, 128, 128): 'gray', (192, 192, 192): 'silver',
                (255, 255, 255): 'white'}
ASCII_END = 0x80              # characters from here on are written as entities
LIST_NAMES = {cml.LIST_DISC: 'disc', cml.LIST_SQUARE: 'square', cml.LIST_CIRCLE: 'circle',
              cml.LIST_NUMBERS: '1', cml.LIST_LOWER: 'a', cml.LIST_UPPER: 'A', cml.LIST_ROMAN_LOWER: 'i',
              cml.LIST_ROMAN_UPPER: 'I'}
IMAGE_ALIGN_NAMES = {value: name for name, value in cml._HTML.IMAGE_ALIGN.items()}
CLEAR_NAMES = {value: name for name, value in cml._HTML.CLEAR.items()}
DAY_S = 86400
HOUR_S = 3600
MINUTE_S = 60
EPOCH_1904 = datetime.date(1904, 1, 1)
# tags at a line boundary: the HTML gets a line break after them, which the converter leaves out
LINE_TAGS = cml._HTML.BLOCKS


class _FixedDate(datetime.date):
    @classmethod
    def today(cls):
        return FIXED_DATE


@contextmanager
def _fixed_date():
    import apps
    real = apps.datetime
    apps.datetime = SimpleNamespace(date=_FixedDate, datetime=datetime.datetime, timedelta=datetime.timedelta)
    try:
        yield
    finally:
        apps.datetime = real


@contextmanager
def _replaced_cml(cls):
    real = cml.CML
    cml.CML = cls
    try:
        yield
    finally:
        cml.CML = real


# ---- the pages ----
def page_list():
    """(test.mobitex URL, path) of every page that gets a twin"""
    import apps
    urls = [('', 'http://test.mobitex/')]
    urls += [(path, 'http://test.mobitex/' + path) for path in pages.TEST_PAGES
             if path not in ('', 'index.html', 'secure')]
    urls += [('secure', 'https://test.mobitex/secure')]
    urls += [('size/%d' % size, 'http://test.mobitex/size/%d' % size) for size in SIZE_PAGES]
    urls += [(_apps_path(name), 'http://test.mobitex/' + _apps_path(name)) for name in apps.PAGES]
    urls += [(_apps_path(name), 'https://test.mobitex/' + _apps_path(name)) for name in apps.SECURE_PAGES]
    urls += [(_apps_path('news/%d' % n), 'http://test.mobitex/apps/news/%d' % n)
             for n in range(1, len(apps.STORIES) + 1)]
    return sorted(set(urls))


def _apps_path(name):
    return pages.APPS_PATH + ('/' + name if name else '')


def python_page(url):
    """(CML, the list of CML calls that made it) of the page Elaine builds in Python for url, or None"""
    recorder = _recorder_class()
    with _replaced_cml(recorder):
        result = pages.url_result(url)
    if not isinstance(result, pages.Page):
        return None
    return result.content, recorder.last.calls


def twin_file(path):
    return 'index.html' if path == '' else path + '.html'


def twin_url(url, paths):
    """A link to a test.mobitex page that has a twin, moved to the twin host; other URLs as they are"""
    match = re.fullmatch(r'(https?)://test\.mobitex/([^?#]*)(#.*)?', url)
    if match and match.group(2).rstrip('/') in paths:
        return '%s://%s/%s%s' % (match.group(1), TWIN_HOST, match.group(2), match.group(3) or '')
    return url


# ---- bitmaps ----
def bitmap_levels(bitmap):
    """(depth, rows of levels, compressed) of a version 1 Palm OS bitmap as palm_bitmap writes it"""
    width = int.from_bytes(bitmap[0:2], 'big')
    height = int.from_bytes(bitmap[2:4], 'big')
    row_bytes = int.from_bytes(bitmap[4:6], 'big')
    compressed = bool(int.from_bytes(bitmap[6:8], 'big') & cml.BITMAP_COMPRESSED)
    depth = bitmap[8]
    data = bitmap[16:]
    rows = []
    if compressed:
        position = 2
        previous = bytes(row_bytes)
        for _ in range(height):
            row = bytearray(previous)
            for group in range(0, row_bytes, 8):
                flags = data[position]
                position += 1
                for k in range(min(8, row_bytes - group)):
                    if flags & (0x80 >> k):
                        row[group + k] = data[position]
                        position += 1
            rows.append(bytes(row))
            previous = row
    else:
        rows = [data[y * row_bytes:(y + 1) * row_bytes] for y in range(height)]
    per_byte = 8 // depth
    mask = (1 << depth) - 1
    levels = [[(row[x // per_byte] >> (8 - depth * (x % per_byte + 1))) & mask for x in range(width)]
              for row in rows]
    return depth, levels, compressed


def bitmap_image(bitmap):
    """The picture as Pillow image: mode '1' for 1 bit, else greys 255, 170, 85, 0"""
    from PIL import Image
    depth, levels, _ = bitmap_levels(bitmap)
    height, width = len(levels), len(levels[0]) if levels else 0
    if depth == 1:
        image = Image.new('1', (width, height), 1)
        image.putdata([0 if level else 1 for row in levels for level in row])
    else:
        image = Image.new('L', (width, height), 255)
        image.putdata([255 - level * 255 // 3 for row in levels for level in row])
    return image


# ---- HTML writer: the CML calls of a Python page as HTML ----
def _escape(text, quote=False):
    """HTML text in ASCII: & < > (and quotes in attributes) escaped, other characters as named entities"""
    out = html.escape(text, quote=quote)
    return ''.join(c if ord(c) < ASCII_END else '&%s;' % codepoint2name.get(ord(c), '#%d' % ord(c))
                   for c in out)


def _attr(name, value):
    if value is True:
        return ' ' + name
    return ' %s="%s"' % (name, _escape(str(value), quote=True))


class HtmlWriter:
    """Takes the place of cml.CML while a Python page is built and writes the same page as HTML"""
    picture_sink = None           # function(bitmap) -> src of the PNG file, set by generate()
    url_map = staticmethod(lambda url: url)
    unsupported = None            # list the calls the HTML cannot express are added to

    def __init__(self, title=''):
        self.title = title
        self.meta = []
        self.body_attributes = ''
        self.out = []
        self.stack = []           # open elements: tag names; fonts as 'font-size' and 'font-color'
        self.divs = []            # stack depth at which an alignment <div> is open
        self.size = TEXTSIZE_NORMAL
        self.colour = BLACK
        self.content = False

    def _missing(self, what):
        if HtmlWriter.unsupported is not None:
            HtmlWriter.unsupported.append(what)

    def _put(self, text, content=True):
        self.out.append(text)
        self.content = self.content or content

    def _open(self, tag, attributes=''):
        self._put('<%s%s>' % (tag, attributes))
        if tag in LINE_TAGS:
            self._put('\n', False)

    def _push(self, tag, attributes=''):
        self._open(tag, attributes)
        self.stack.append(tag)

    def _close_top(self):
        tag = self.stack.pop()
        while self.divs and self.divs[-1] > len(self.stack):
            self.divs.pop()
            self._put('</div>')
        if tag == 'font-size':
            self.size = TEXTSIZE_NORMAL
            tag = 'font'
        elif tag == 'font-color':
            self.colour = BLACK
            tag = 'font'
        self._put('</%s>' % tag)
        if tag in LINE_TAGS:
            self._put('\n', False)

    # ---- characters ----
    def text(self, s):
        lines = s.split('\n')
        for index, line in enumerate(lines):
            if index:
                self._open('br')
            if line:
                self._put(_escape(line))

    def para(self):
        self._open('p')

    def br(self):
        self._open('br')

    def end(self):
        while self.stack and self.stack[-1].startswith('font-'):
            self._close_top()
        if self.stack:
            self._close_top()

    def finish(self):
        while self.stack:
            self._close_top()
        while self.divs:
            self.divs.pop()
            self._put('</div>')
        head = '<title>%s</title>\n' % _escape(self.title) + ''.join(self.meta)
        body = ''.join(self.out).strip('\n')
        return '<html>\n<head>\n%s</head>\n<body%s>\n%s\n</body>\n</html>\n' % (
            head, self.body_attributes, body)

    # ---- styles ----
    def bold(self):
        self._push('b')

    def italic(self):
        self._push('i')

    def underline(self):
        self._push('u')

    def strike(self):
        self._push('s')

    def mono(self):
        self._push('tt')

    def sub(self):
        self._push('sub')

    def sup(self):
        self._push('sup')

    def blockquote(self):
        self._push('blockquote')

    def address(self):
        self._push('address')

    def anchor(self, name):
        self._put('<a name="%s"></a>' % _escape(name, quote=True), False)

    def history(self, text):
        self.meta.append('<meta name="HistoryListText" content="%s">\n' % _escape(text, quote=True))

    def color(self, which, red, green, blue):
        rgb = (red, green, blue)
        value = COLOUR_NAMES.get(rgb, '#%02X%02X%02X' % rgb)
        if which == 'bgcolor':
            if self.content or 'bgcolor' in self.body_attributes:
                self._missing('background colour in the middle of a page')
            else:
                self.body_attributes += _attr('bgcolor', value)
            return
        if self.stack and self.stack[-1] == 'font-color':
            self._close_top()
        if rgb != self.colour:
            self.stack.append('font-color')
            self._put('<font%s>' % _attr('color', value))
            self.colour = rgb

    def textsize(self, size):
        if self.stack and self.stack[-1] == 'font-size':
            self._close_top()
        if size != self.size:
            self.stack.append('font-size')
            self._put('<font size="%d">' % size)
            self.size = size

    def align(self, a):
        name = a if isinstance(a, str) else {v: k for k, v in cml.ALIGN.items()}[a]
        if self.divs and self.divs[-1] == len(self.stack):
            self.divs.pop()
            self._put('</div>')
        self._put('<div align="%s">' % name, False)
        self.divs.append(len(self.stack))

    def heading(self, level, align=None):
        self._push('h%d' % level, _attr('align', align) if align else '')

    def hr(self, width=None, percent=False, size=None, align=None, noshade=False):
        attributes = ''
        if width is not None:
            attributes += _attr('width', '%d%%' % width if percent else width)
            if align is None:
                self._missing('rule with a width and no alignment (HTML centres it)')
        if size is not None:
            attributes += _attr('size', size)
        if align is not None:
            attributes += _attr('align', align if isinstance(align, str) else
                                {v: k for k, v in cml.ALIGN.items()}[align])
        if noshade:
            attributes += ' noshade'
        self._open('hr', attributes)

    def clear(self, v=0):
        self._open('br', _attr('clear', CLEAR_NAMES[v]))

    def link(self, href=None, page=None, fragment=None, title=None, button=False):
        if page is not None:
            self._missing('link to a page of a PQA')
        target = '#' + fragment if href is None and fragment is not None else HtmlWriter.url_map(href or '')
        self._push('a', _attr('href', target) + (_attr('title', title) if title else '') +
                   (' button' if button else ''))

    def image(self, bitmap=None, src=None, alt=None, pqa_index=None, align=None,  # noqa: PLR0913
              border=None, hspace=None, vspace=None):
        if pqa_index is not None:
            self._missing('picture of a PQA')
        source = HtmlWriter.picture_sink(bitmap) if bitmap else src
        attributes = (_attr('src', source) if source else '') + (_attr('alt', alt) if alt else '')
        for name, value in (('align', IMAGE_ALIGN_NAMES.get(align)), ('border', border), ('hspace', hspace),
                            ('vspace', vspace)):
            if value is not None:
                attributes += _attr(name, value)
        self._put('<img%s>' % attributes)

    # ---- lists ----
    def ol(self, kind=cml.LIST_NUMBERS, start=1):
        attributes = (_attr('type', LIST_NAMES[kind]) if kind != cml.LIST_NUMBERS else '') + \
            (_attr('start', start) if start != 1 else '')
        self._push('ol', attributes)

    def ul(self, kind=cml.LIST_DISC):
        self._push('ul', _attr('type', LIST_NAMES[kind]) if kind != cml.LIST_DISC else '')

    def dl(self):
        self._push('dl')

    def li(self, kind=None, value=None):
        attributes = (_attr('type', LIST_NAMES[kind]) if kind is not None else '') + \
            (_attr('value', value) if value is not None else '')
        self._open('li', attributes)

    def dt(self):
        self._open('dt')

    def dd(self):
        self._open('dd')

    # ---- tables ----
    def table(self, align=None, width=None, border=None, spacing=None, padding=None):
        attributes = ''
        for name, value in (('align', align), ('width', width), ('border', border), ('cellspacing', spacing),
                            ('cellpadding', padding)):
            if value is not None:
                attributes += _attr(name, value)
        self._push('table', attributes)

    def tr(self, align=None, valign=None):
        self._push('tr', (_attr('align', align) if align else '') +
                   (_attr('valign', valign) if valign else ''))

    def caption(self):
        self._push('caption')

    def td(self, header=False, align=None, colspan=None, width=None, valign=None, rowspan=None,  # noqa: PLR0913
           height=None, nowrap=False):
        attributes = ''
        for name, value in (('align', align), ('valign', valign), ('colspan', colspan), ('rowspan', rowspan),
                            ('width', width), ('height', height)):
            if value:
                attributes += _attr(name, value)
        if nowrap:
            attributes += ' nowrap'
        self._push('th' if header else 'td', attributes)

    # ---- forms ----
    def form(self, action, index=0, post=False):  # noqa: ARG002 HTML numbers the forms itself
        self._push('form', _attr('action', HtmlWriter.url_map(action)) +
                   (_attr('method', 'post') if post else ''))

    def input_text(self, name, value=None, size=20, maxlength=40, password=False):
        self._put('<input%s%s%s%s%s>' % (_attr('type', 'password') if password else '', _attr('name', name),
                                          _attr('value', value) if value is not None else '',
                                          _attr('size', size), _attr('maxlength', maxlength)))

    def _choice(self, kind, name, value, text, checked):
        self._put('<input%s%s%s%s>' % (_attr('type', kind), _attr('name', name), _attr('value', value),
                                       ' checked' if checked else ''))
        if text:
            self._missing('%s with its own label text (HTML: text after the control)' % kind)
            self.text(' ' + text)

    def radio(self, name, value, text=None, checked=False, kind=0):
        if kind:
            self._missing('radio button kind %d' % kind)
        self._choice('radio', name, value, text, checked)

    def checkbox(self, name, value, text=None, checked=False):
        self._choice('checkbox', name, value, text, checked)

    def submit(self, value=None, name=None):
        self._put('<input type="submit"%s%s>' % (_attr('name', name) if name else '',
                                                  _attr('value', value) if value else ''))

    def reset(self, value=None):
        self._put('<input type="reset"%s>' % (_attr('value', value) if value else ''))

    def hidden(self, name, value):
        self._put('<input type="hidden"%s%s>' % (_attr('name', name), _attr('value', value)), False)

    def textarea(self, name, text='', rows=3, cols=30):
        self._put('<textarea%s%s%s>%s</textarea>' % (_attr('name', name), _attr('rows', rows),
                                                     _attr('cols', cols), _escape(text)))

    def select(self, name, size=0, multiple=False):
        self._push('select', _attr('name', name) + (_attr('size', size) if size else '') +
                   (' multiple' if multiple else ''))

    def option(self, text, value=None, selected=False):
        self._put('<option%s%s>%s\n' % (_attr('value', value) if value is not None else '',
                                        ' selected' if selected else '', _escape(text)))

    def datepicker(self, name, value=0):
        day = EPOCH_1904 + datetime.timedelta(days=value // DAY_S)
        given = _attr('value', day.strftime('%m/%d/%y')) if value else ''
        self._put('<input type="datepicker"%s%s>' % (_attr('name', name), given))

    def timepicker(self, name, value=0):
        clock = '%02d:%02d' % (value // HOUR_S, value % HOUR_S // MINUTE_S)
        given = _attr('value', clock) if value else ''
        self._put('<input type="timepicker"%s%s>' % (_attr('name', name), given))


# ---- generate ----
def _picture_sink(folder, page_path, names):
    """Saves a bitmap as a PNG file under pictures/ (once per picture) and returns its src from the page"""
    def sink(bitmap):
        depth, levels, _ = bitmap_levels(bitmap)
        key = hashlib.sha1(repr((depth, levels)).encode()).hexdigest()
        if key not in names:
            names[key] = '%s/%s-%d.png' % (PICTURES, (page_path or 'index').replace('/', '-'), len(names) + 1)
            file = os.path.join(folder, names[key])
            os.makedirs(os.path.dirname(file), exist_ok=True)
            bitmap_image(bitmap).save(file, optimize=True)
        page_dir = os.path.dirname(twin_file(page_path))
        return os.path.relpath(names[key], page_dir or '.')
    return sink


@contextmanager
def _no_page_hosts():
    real = settings.PAGES
    settings.PAGES = os.path.join(HERE, 'no-such-folder')
    try:
        yield
    finally:
        settings.PAGES = real


def generate(folder):
    paths = {path for path, _ in page_list()}
    names = {}
    HtmlWriter.url_map = staticmethod(lambda url: twin_url(url, paths))
    report = {}
    with _fixed_date(), _no_page_hosts():
        for path, url in page_list():
            built = python_page(url)
            if built is None:
                continue
            HtmlWriter.picture_sink = _picture_sink(folder, path, names)
            HtmlWriter.unsupported = []
            calls = built[1]
            writer = HtmlWriter(calls[0][1])
            for name, *args in calls[1:]:
                getattr(writer, name)(*args)
            document = writer.finish()
            file = os.path.join(folder, twin_file(path))
            os.makedirs(os.path.dirname(file), exist_ok=True)
            with open(file, 'w', encoding='latin-1') as out:
                out.write(document)
            report[path] = sorted(set(HtmlWriter.unsupported))
    for path, missing in sorted(report.items()):
        print('%-28s %s' % (path or '(index)', '; '.join(missing) or 'all expressed'))
    print('%d pages, %d pictures in %s' % (len(report), len(names), folder))


# ---- compare ----
_SIGNATURES = {}


def _bound(method, name, args, kwargs):
    """The arguments of a CML call in the order of its signature, defaults filled in"""
    if name not in _SIGNATURES:
        _SIGNATURES[name] = inspect.signature(method)
    bound = _SIGNATURES[name].bind(None, *args, **kwargs)
    bound.apply_defaults()
    return tuple(bound.arguments.values())[1:]


RECORDED = ('text', 'para', 'br', 'end', 'bold', 'italic', 'underline', 'strike', 'mono', 'sub', 'sup',
            'blockquote', 'address', 'anchor', 'color', 'textsize', 'align', 'heading', 'hr', 'clear',
            'history', 'link', 'image', 'ol', 'ul', 'dl', 'li', 'dt', 'dd', 'table', 'tr', 'caption', 'td',
            'form', 'input_text', 'radio', 'checkbox', 'submit', 'reset', 'hidden', 'textarea', 'select',
            'option', 'datepicker', 'timepicker')


def _recorder_class():
    """A cml.CML that keeps the list of calls a page makes (not the calls the CML methods make inside)"""
    real = cml.CML

    class Recorder(real):
        last = None               # the page whose finish() was called last: the one returned

        def __init__(self, title=''):
            self.calls = [('title', title)]
            self.depth = 1
            super().__init__(title)
            self.depth = 0

        def finish(self):
            Recorder.last = self
            return super().finish()

    def wrap(name):
        method = getattr(real, name)

        def recorded(self, *args, **kwargs):
            if self.depth == 0:
                self.calls.append((name, *_bound(method, name, args, kwargs)))
            self.depth += 1
            try:
                return method(self, *args, **kwargs)
            finally:
                self.depth -= 1
        return recorded

    for name in RECORDED:
        setattr(Recorder, name, wrap(name))
    return Recorder


LINE_CALLS = ('title', 'br', 'para', 'clear', 'hr', 'align', 'li', 'dt', 'dd', 'table', 'tr', 'td', 'caption',
              'ul', 'ol', 'dl', 'form', 'heading')


def _without_line_end_spaces(calls):
    """White space at the start and end of a line left out, as HTML does not show it: (calls, changed)"""
    out = list(calls)
    changed = False
    for index, call in enumerate(out):
        if call[0] != 'text':
            continue
        text = call[1]
        if index == 0 or out[index - 1][0] in LINE_CALLS:
            text = text.lstrip(' ')
        if index + 1 == len(out) or out[index + 1][0] in LINE_CALLS:
            text = text.rstrip(' ')
        if text != call[1]:
            out[index] = ('text', text)
            changed = True
    return [call for call in out if call != ('text', '')], changed


def _without_idle_settings(calls):
    """Text size and colour settings that change nothing (the same value, or another one before any text)
    left out: (calls, changed)"""
    out = []
    current = {'textsize': (TEXTSIZE_NORMAL,), 'textcolor': BLACK}
    pending = dict(current)
    for call in calls:
        if call[0] == 'textsize':
            pending['textsize'] = call[1:]
            continue
        if call[0] == 'color' and call[1] == 'textcolor':
            pending['textcolor'] = call[2:]
            continue
        for kind in ('textsize', 'textcolor'):
            if pending[kind] != current[kind]:
                prefix = ('textsize',) if kind == 'textsize' else ('color', kind)
                out.append((*prefix, *pending[kind]))
                current[kind] = pending[kind]
        out.append(call)
    return out, out != list(calls)


def _normalised(calls, url_back):
    """Text split at line breaks and joined; pictures as (depth, pixels); URLs back on test.mobitex"""
    out = []
    for call in calls:
        name = call[0]
        if name == 'title':
            out.append(('title', ' '.join(call[1].split())))
            continue
        if name == 'text':
            for index, line in enumerate(call[1].split('\n')):
                if index:
                    out.append(('br',))
                if line:
                    if out and out[-1][0] == 'text':
                        out[-1] = ('text', out[-1][1] + line)
                    else:
                        out.append(('text', line))
            continue
        if name == 'image' and call[1]:
            depth, levels, compressed = bitmap_levels(call[1])
            digest = hashlib.sha1(repr(levels).encode()).hexdigest()[:8]
            picture = 'bitmap %dx%d %d-bit pixels %s%s' % (len(levels[0]), len(levels), depth, digest,
                                                             ' compressed' if compressed else '')
            out.append(('image', picture, *call[2:]))
        elif name in ('link', 'form') and isinstance(call[1], str):
            out.append((name, url_back(call[1]), *call[2:]))
        else:
            out.append(call)
    return out


def _reason(left, right):
    """Why a run of Python calls (left) differs from the HTML twin's (right)"""
    names = ({call[0] for call in left}, {call[0] for call in right})
    same_count = len(left) == len(right)
    if names == ({'hr'}, {'hr'}) and same_count and \
            all(a[:4] + a[5:] == b[:4] + b[5:] for a, b in zip(left, right, strict=True)):
        return 'rule with a width and no alignment: HTML centres it'
    if names[0] <= {'radio', 'checkbox'} and names[1] <= {'radio', 'checkbox', 'text'} and 'text' in names[1]:
        return 'label text inside a radio button or check box: CML only, ' \
            'the HTML has it as text after the control'
    if names == ({'image'}, {'image'}) and same_count:
        pairs = list(zip(left, right, strict=True))
        if all(a[1].split()[:2] == b[1].split()[:2] and a[1].split()[3:4] == b[1].split()[3:4]
               for a, b in pairs if a[1] and b[1]) and all(a[2:] == b[2:] for a, b in pairs):
            if any(a[1].split()[2] != b[1].split()[2] for a, b in pairs):
                return 'picture depth: a 2-bit picture with only black and white is sent with 1 bit'
            return 'picture compression: an HTML picture is compressed when that is smaller'
    if names == ({'text'}, {'text'}) and [' '.join(a[1].split()) for a in left] == \
            [' '.join(b[1].split()) for b in right]:
        return 'repeated spaces: HTML joins them'
    if names == ({'form'}, {'form'}):
        return 'form number: HTML counts the forms of a page'
    return 'calls %s -> %s' % (','.join(sorted(names[0])) or '-', ','.join(sorted(names[1])) or '-')


def _explain(python, twin):
    """Reasons for the differing calls of one page, each once"""
    reasons = []
    matcher = difflib.SequenceMatcher(a=python, b=twin, autojunk=False)
    for tag, i1, i2, j1, j2 in matcher.get_opcodes():
        if tag != 'equal':
            reason = _reason(python[i1:i2], twin[j1:j2])
            if reason not in reasons:
                reasons.append(reason)
    return reasons


def compare(folder, verbose=False):
    url_back = lambda url: re.sub(r'^(https?)://html\.mobitex/', r'\1://test.mobitex/', url)  # noqa: E731
    recorder = _recorder_class()
    rows = []
    with _fixed_date(), _no_page_hosts():
        for path, url in page_list():
            file = os.path.join(folder, twin_file(path))
            built = python_page(url)
            if built is None or not os.path.isfile(file):
                rows.append((path, 'no twin', ''))
                continue
            python_calls = built[1]
            with open(file, encoding='latin-1') as source:
                with _replaced_cml(recorder):
                    twin_url_of_page = url.replace('test.mobitex', TWIN_HOST)
                    cml.from_html(source.read(), os.path.dirname(file), twin_url_of_page)
                    twin_calls = recorder.last.calls
            left, right = _normalised(python_calls, url_back), _normalised(twin_calls, url_back)
            if left == right:
                rows.append((path, 'identical', ''))
                continue
            notes = []
            for step, note in ((_without_idle_settings, 'idle size or colour settings'),
                               (_without_line_end_spaces, 'spaces at line ends')):
                left, changed_left = step(left)
                right, changed_right = step(right)
                if changed_left or changed_right:
                    notes.append(note)
            if left == right:
                rows.append((path, 'same on the screen', 'only ' + ' and '.join(notes)))
                continue
            reasons = _explain(left, right)
            rows.append((path, 'differs', '; '.join(reasons)))
            if verbose:
                print('==== %s' % (path or '(index)'))
                for line in difflib.unified_diff([repr(c) for c in left], [repr(c) for c in right], 'python',
                                                 'html', lineterm='', n=1):
                    print(line)
    print('| page | result | differing calls (Python -> HTML) |')
    print('|---|---|---|')
    for path, result, detail in rows:
        print('| %s | %s | %s |' % (path or '(index)', result, detail))
    identical = sum(1 for row in rows if row[1] == 'identical')
    print('\n%d of %d pages identical' % (identical, len(rows)))
    return rows


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('generate', 'compare'))
    parser.add_argument('folder', nargs='?', default=os.path.join(settings.PAGES, TWIN_HOST))
    parser.add_argument('-v', '--verbose', action='store_true',
                        help='compare: the differing calls of each page')
    args = parser.parse_args()
    if args.command == 'generate':
        generate(args.folder)
    else:
        compare(args.folder, args.verbose)


if __name__ == '__main__':
    main()
