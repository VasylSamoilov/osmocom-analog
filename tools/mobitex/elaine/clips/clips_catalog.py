#!/usr/bin/env python3
"""Writes the catalogs of the web clipping applications each Palm came with: vii.json, viix.json, i705.json in
this folder. A catalog lists every link and form that asks the network: application, page of the application,
link text, method, URL, form fields and the device values that go along.

Palm VII and VIIx: from the web clipping applications (PQA) themselves. A PQA is a Palm database whose
page records (content type 4) hold CML (docs/mobitex/11-cml-clipper.md 3.5); given as a file, or as a folder
with one file recNN.bin per record. Palm i705: from the extracted resources of its ROM programs, one folder
per program.

clips_catalog.py vii PQA...        clips_catalog.py viix PQA...        clips_catalog.py i705 FOLDER
"""
import glob
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import cml  # noqa: E402

# a Palm database: the number of records and the list of their offsets (8 bytes each, the offset first)
DB_NAME_BYTES = 32
DB_RECORDS_AT, DB_LIST_AT, DB_ENTRY = 0x4C, 0x4E, 8
# a PQA record: offset and length of its content, content type, compression, then its name
RECORD_CONTENT_AT, RECORD_LENGTH_AT, RECORD_TYPE_AT, RECORD_COMPRESSION_AT, RECORD_NAME_AT = 8, 10, 12, 13, 20
TYPE_CML = 4
COMPRESSION_5_BIT = 1

# tags that an end code closes (docs/mobitex/11-cml-clipper.md 3.3)
PUSHING = {'bold', 'italic', 'underline', 'strike', 'mono', 'sub', 'sup', 'h1', 'h2', 'h3', 'h4', 'h5', 'h6',
           'blockquote', 'link', 'address', 'ol', 'ul', 'dl', 'form', 'select', 'table', 'tr', 'caption',
           'td', 'th'}
DEVICE_VALUES = re.compile(r'%(?:deviceid|zipcode)', re.IGNORECASE)
# typed fields with a name, an address, an account or a message in them, by their names in the forms
PRIVATE_FIELDS = {
    'username', 'userid', 'pin', 'first', 'last', 'ad1', 'ad2', 'ad_zip', 'email', 'Email', 'FirstName',
    'LastName', 'cfirstName', 'clastName', 'mfirstName', 'mlastName', 'phone', 'textareaName', 'rn', 'em',
    'f', 'c', 'y', 'ey', 'n', 'ADDR_ORIGIN', 'ADDR_DESTINATION'}
NOT_PRIVATE = {('palm.uswestdex.com', 'c')}      # the city there, the end of a letter elsewhere
TYPED = ('text', 'password', 'textarea')         # the types of the fields that are typed in
LINE_MAX = 150                                   # characters of a line of the JSON files, where possible

HTTPS_NOTE = 'an https link works only with our key on the Palm (docs/mobitex/server-key.md); its page is ' \
             'the same as over http'
PALMS = {
    'vii': ('Palm VII', 'in the ROM (hidden program Setup), read from the copies in the memory of a Palm'),
    'viix': ('Palm VIIx', 'in the ROM (hidden program Setup)'),
    'i705': ('Palm i705', 'MyPalm 1.5 in the ROM; the ROM has no web clipping application (PQA)')}

# MyPalm: address in the program -> (screen, text there, name of the typed field that is put behind it)
MYPALM_PORTAL = 'http://mpcontent.palm.com/wca/portal/us/'
MYPALM_GO = 'http://mpcontent.palm.com/cgi-bin/go2.cgi?page='
MYPALM = {MYPALM_GO + 'v2new': ('Download', 'New This Week', None),
          MYPALM_GO + 'v2top': ('Download', 'Top 10 Downloads', None),
          MYPALM_GO + 'v2search&search=': ('Download', 'Search', 'search'),
          'http://mpcontent.palm.com/cgi-bin/mypalmbrowse.cgi?v=hidden&r=':
          ('Browse and Search', 'URL to visit', 'r'),
          'http://www.google.com/pqa?client=palm&site=search&hl=en&pqa_version=2&sg=1&q=':
          ('Browse and Search', 'Enter your search terms', 'q')}
MYPALM_PROGRAM = 'MyPalm'
MYPALM_CODE = os.path.join(MYPALM_PROGRAM, 'code_0001.bin')
# other programs of the i705's ROM: (folder, name, who answers); they are no web clipping pages
OTHER_PROGRAMS = (('ActivationPlugIn_enUS', 'Activate', 'activation or MobileReg, no demo page'),
                  ('Clipper', 'Clipper', 'nobody: an address used inside the program; it has no bookmarks'))
NOT_IN_ROM = (('MyPalm, newer version', 'CD', 'MyPalm itself asks to install it from the CD; not at hand'),
              ('MyPalm Update', 'CD', 'looks for newer web clipping applications; not at hand'),
              ('AIM, VersaMail 2.0', 'CD or download', 'not web clipping; not at hand'))
ADDRESS = re.compile(rb'https?://[!-~]{4,}')


class CatalogError(ValueError):
    pass


# ---- the pages of a PQA ----
class _TokenReader(cml._Recoder):
    """Reads the tokens of a page without its anchors: their tag number is 0, the same as an end code"""

    def _tag(self):
        tag = super()._tag()
        if tag != cml.TAGS['anchor']:
            return tag
        kept = len(self.tokens)
        self.textz()
        del self.tokens[kept:]
        return None


def records(path):
    """(name of the PQA, its records)"""
    if os.path.isdir(path):
        contents = []
        for file in sorted(glob.glob(os.path.join(path, 'rec*.bin'))):
            with open(file, 'rb') as record:
                contents.append(record.read())
        return os.path.basename(path.rstrip('/')), contents
    with open(path, 'rb') as file:
        data = file.read()
    count = int.from_bytes(data[DB_RECORDS_AT:DB_RECORDS_AT + 2], 'big')
    starts = [int.from_bytes(data[at:at + 4], 'big')
              for at in range(DB_LIST_AT, DB_LIST_AT + DB_ENTRY * count, DB_ENTRY)] + [len(data)]
    name = data[:DB_NAME_BYTES].split(b'\0')[0].decode('cp1252')
    return name, [data[start:end] for start, end in zip(starts, starts[1:], strict=False)]


def cml_page(record):
    """(name, CML tokens) of a page record, None for a record with something else"""
    if record[RECORD_TYPE_AT] != TYPE_CML:
        return None
    start = int.from_bytes(record[RECORD_CONTENT_AT:RECORD_CONTENT_AT + 2], 'big')
    length = int.from_bytes(record[RECORD_LENGTH_AT:RECORD_LENGTH_AT + 2], 'big')
    name = record[RECORD_NAME_AT:start].split(b'\0')[0].decode('cp1252')
    source_eight = record[RECORD_COMPRESSION_AT] != COMPRESSION_5_BIT
    reader = _TokenReader(record[start:start + length], source_eight, source_eight)
    reader.document()
    return name, reader.tokens


class PageReader:
    """The links and forms of one page, from its CML tokens"""

    def __init__(self, tokens):
        self.tokens = tokens
        self.at = 0
        self.open = []            # the tags not closed yet; a link or form with its entry
        self.links = []
        self.local = {}           # kind of address handled on the device -> number of links

    def _string(self):
        """The characters up to the end of a string"""
        out = bytearray()
        while self.tokens[self.at][0] != 'textz-end':
            kind, value = self.tokens[self.at]
            out += bytes([value]) if kind == 'char' else b' '
            self.at += 1
        self.at += 1
        return out.decode('cp1252')

    def _number(self):
        self.at += 1
        return self.tokens[self.at - 1][1]

    def _strings(self, flags, *bits):
        """The strings of a tag: for each flag bit its string, '' without the flag"""
        return [self._string() if flags & bit else '' for bit in bits]

    def _innermost(self, tag):
        return next((entry for name, entry in reversed(self.open) if name == tag), None)

    def _field(self, name, kind, **more):
        form = self._innermost('form')
        if form is None:
            raise CatalogError('field %s outside a form' % name)
        form['fields'].append(dict({'name': name, 'type': kind}, **more))

    def _say(self, text):
        entry = self._innermost('link')
        if entry is not None:
            entry['text'] += text

    # ---- tags ----
    def _link(self):
        flags = self._number()
        entry = {'text': '', 'method': 'GET', 'url': ''}
        if flags & (cml.LINK_LOCAL | cml.LINK_PAGE):
            kind = 'page'
        elif flags & cml.LINK_HREF:
            entry['url'] = self._string()
            kind = entry['url'].split(':', 1)[0].lower()
        else:
            raise CatalogError('link of an unknown kind')
        if kind in ('http', 'https'):
            self.links.append(entry)
        else:
            self.local[kind] = self.local.get(kind, 0) + 1
        return entry

    def _form(self):
        self._number()
        if not self._number() & cml.FORM_FLAGS:
            raise CatalogError('form without an address')
        post = self._number()
        self._string()
        entry = {'text': '', 'method': 'POST' if post else 'GET', 'url': self._string(), 'fields': []}
        self.links.append(entry)
        return entry

    def _typed(self, kind):
        self._number()
        self._number()
        name, value = self._strings(self._number(), cml.INPUT_NAME, cml.INPUT_VALUE)
        self._field(name, kind, **({'value': value} if value else {}))

    def _named_value(self, kind):
        name, value = self._strings(self._number(), cml.INPUT_NAME, cml.INPUT_VALUE)
        self._field(name, kind, value=value)
        form = self._innermost('form')
        if kind == 'submit' and not form['text']:
            form['text'] = value

    def _choice(self, kind):
        if kind == 'radio':
            self._number()
        flags = self._number()
        name, value, _ = self._strings(flags, cml.CHOICE_NAME, cml.CHOICE_VALUE, cml.CHOICE_TEXT)
        self._field(name, kind, value=value)

    def _text_area(self):
        self._number()
        self._number()
        name = self._string() if self._number() else ''
        self._field(name, 'textarea')
        self._string()

    def _select(self):
        flags = self._number()
        self._number()
        self._field(self._string() if flags & cml.SELECT_NAME else '', 'select', options=[])

    def _option(self, custom):
        """An option is sent as its value, without one as its text"""
        value = None
        if custom and self._number() & cml.OPTION_VALUE:
            value = self._string()
        text = self._string()
        self._innermost('form')['fields'][-1]['options'].append(text if value is None else value)

    def _picker(self, kind):
        named = self._number()
        self._number()
        self._field(self._string() if named else '', kind)

    TAGS = {'link': _link, 'form': _form, 'select': _select, 'textarea': _text_area,
            'text': lambda self: self._typed('text'), 'password': lambda self: self._typed('password'),
            'submit': lambda self: self._named_value('submit'),
            'hidden': lambda self: self._named_value('hidden'),
            'radio': lambda self: self._choice('radio'), 'checkbox': lambda self: self._choice('checkbox'),
            'option': lambda self: self._option(False), 'optioncustom': lambda self: self._option(True),
            'date': lambda self: self._picker('date'), 'time': lambda self: self._picker('time')}

    def _skip_attributes(self):
        """To the end of the values of a tag that is of no interest here"""
        while self.at < len(self.tokens) and self.tokens[self.at][0] not in ('char', 'code', 'tag', 'end'):
            self.at += 1

    def _tag(self, name):
        if name == 'isindex':
            raise CatalogError('ISINDEX is not read')
        if name in self.TAGS:
            entry = self.TAGS[name](self)
        elif name == 'history':
            entry = self._string()
        else:
            self._skip_attributes()
            if name == 'image':
                self._image_strings()
            entry = None
        if name in PUSHING:
            self.open.append((name, entry))

    def _image_strings(self):
        """The strings of a picture (address, text): characters up to the end of a string"""
        ahead = self.at
        while ahead < len(self.tokens) and self.tokens[ahead][0] in ('char', 'code'):
            ahead += 1
        if ahead < len(self.tokens) and self.tokens[ahead][0] == 'textz-end':
            self._string()
            self._skip_attributes()
            self._image_strings()

    def read(self):
        self._string()                                      # the title
        while self.at < len(self.tokens):
            kind, value = self.tokens[self.at]
            self.at += 1
            if kind == 'char':
                self._say(bytes([value]).decode('cp1252'))
            elif kind == 'code':
                self._say(' ')
            elif kind == 'end' and self.open:
                self.open.pop()
            elif kind == 'tag':
                self._tag(cml.TAG_NAMES[value])
        return self


# ---- the catalog ----
def private(url, form):
    """Marks the typed fields of a form that must never be logged or shown: those of PRIVATE_FIELDS, and
    every typed field of a form that has a password"""
    host = url.split('/')[2]
    sign_in = any(field['type'] == 'password' for field in form)
    for field in form:
        named = field['name'] in PRIVATE_FIELDS and (host, field['name']) not in NOT_PRIVATE
        if field['type'] in TYPED and (sign_in or named):
            field['private'] = True


def finished(entry):
    """An entry with its last facts: a text for a link without one, https, the device values it sends"""
    entry['text'] = ' '.join(entry['text'].split()) or ('[no button]' if 'fields' in entry else '[picture]')
    values = [entry['url']] + [field.get('value', '') for field in entry.get('fields', ())]
    out = {key: entry[key] for key in ('text', 'method', 'url')}
    out['https'] = entry['url'].lower().startswith('https:')
    out['sends'] = sorted({value.lower() for text in values for value in DEVICE_VALUES.findall(text)})
    if 'fields' in entry:
        private(entry['url'], entry['fields'])
        out['fields'] = entry['fields']
    return out


def pqa_app(path):
    name, contents = records(path)
    pages = []
    local = {}
    for page_name, tokens in filter(None, map(cml_page, contents)):
        reader = PageReader(tokens).read()
        for kind, count in reader.local.items():
            local[kind] = local.get(kind, 0) + count
        if reader.links:
            pages.append({'page': page_name, 'links': [finished(entry) for entry in reader.links]})
    return {'app': re.sub(r'\.pqa$', '', name), 'local_links': dict(sorted(local.items())), 'pages': pages}


def mypalm_app(folder):
    """The pages MyPalm opens, by the addresses in its code"""
    with open(os.path.join(folder, MYPALM_CODE), 'rb') as code:
        found = {match.decode() for match in ADDRESS.findall(code.read())} - {'http://www.'}
    screens = {'Web Directory': [], 'Browse and Search': [], 'Download': []}
    for address in sorted(found):
        if address.startswith(MYPALM_PORTAL):
            screen, text, typed = 'Web Directory', address[len(MYPALM_PORTAL):-len('.html')].title(), None
        elif address in MYPALM:
            screen, text, typed = MYPALM[address]
        else:
            raise CatalogError('MyPalm: address %s not known' % address)
        entry = {'text': text, 'method': 'GET', 'url': address}
        if typed:
            entry.update(url=address[:-len('&%s=' % typed)], fields=[{'name': typed, 'type': 'text'}])
        screens[screen].append(finished(entry))
    return {'app': MYPALM_PROGRAM, 'local_links': {},
            'pages': [{'page': screen, 'links': links} for screen, links in screens.items()]}


def other_requests(folder):
    """The addresses in the i705's other programs"""
    out = []
    for name, program, answered in OTHER_PROGRAMS:
        found = set()
        for file in sorted(glob.glob(os.path.join(folder, name, '*.bin'))):
            with open(file, 'rb') as resource:
                found |= {match.decode() for match in ADDRESS.findall(resource.read())}
        out += [{'program': program, 'url': address, 'answered_by': answered} for address in sorted(found)]
    return out


def catalog(palm, paths):
    name, origin = PALMS[palm]
    out = {'palm': name, 'origin': origin, 'https': HTTPS_NOTE}
    if palm == 'i705':
        out['apps'] = [mypalm_app(paths[0])]
        out['other_requests'] = other_requests(paths[0])
        out['not_in_rom'] = [{'program': program, 'from': source, 'note': note}
                             for program, source, note in NOT_IN_ROM]
    else:
        out['apps'] = sorted((pqa_app(path) for path in paths), key=lambda app: app['app'].lower())
    return out


def lines(value, indent=''):
    """value as JSON: on one line where it fits, else one item per line; long lists of texts are filled"""
    flat = json.dumps(value, ensure_ascii=False)
    if not isinstance(value, (dict, list)) or len(indent + flat) <= LINE_MAX and '[{' not in flat:
        return flat
    inner = indent + ' '
    if isinstance(value, dict):
        items = ['%s: %s' % (json.dumps(key), lines(item, inner)) for key, item in value.items()]
        return '{\n%s%s\n%s}' % (inner, (',\n' + inner).join(items), indent)
    if all(isinstance(item, str) for item in value):
        rows = ['']
        for item in value:
            text = json.dumps(item, ensure_ascii=False) + ', '
            if len(inner + rows[-1] + text) > LINE_MAX:
                rows.append('')
            rows[-1] += text
        return '[\n%s%s\n%s]' % (inner, ('\n' + inner).join(row.rstrip() for row in rows)[:-1], indent)
    return '[\n%s%s\n%s]' % (inner, (',\n' + inner).join(lines(item, inner) for item in value), indent)


def main(arguments):
    if len(arguments) < 2 or arguments[0] not in PALMS:  # noqa: PLR2004 the Palm and one path
        sys.exit(__doc__)
    palm, *paths = arguments
    found = catalog(palm, paths)
    with open(os.path.join(HERE, palm + '.json'), 'w', encoding='utf-8') as file:
        file.write(lines(found) + '\n')
    for app in found['apps']:
        entries = [entry for page in app['pages'] for entry in page['links']]
        print('%-14s %3d links, %2d forms' % (app['app'], sum('fields' not in entry for entry in entries),
                                              sum('fields' in entry for entry in entries)))


if __name__ == '__main__':
    main(sys.argv[1:])
