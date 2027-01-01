#!/usr/bin/env python3
"""Contacts: the handheld's address attachment to and from a vCard, and the search in the address book.

The handheld attaches an entry of its Address Book as text: lines "label:value", each ended by a
carriage return, an empty line, and a 0 byte. A line that starts with a space or a tab continues the
line before it. The first Name is the first name, the second one the last name; any label may be missing.

  python3 contacts.py     self-test
"""
import os
import re
import sys

NAME = 'Name'
NAME_PARTS = 2              # first and last name
ENCODING = 'latin-1'        # characters of the handheld
FOLDED = 75                 # longest line of a vCard (characters)
# label on the handheld: property of the vCard and its TYPE
LABELS = {'Email': ('EMAIL', None), 'PIN': ('X-RIM-PIN', None), 'Title': ('TITLE', None),
          'Company': ('ORG', None), 'Work #': ('TEL', 'WORK'), 'Home #': ('TEL', 'HOME'),
          'Mobile #': ('TEL', 'CELL'), 'Fax #': ('TEL', 'FAX'), '1-way Pager': ('TEL', 'PAGER'),
          'Notes': ('NOTE', None)}
# places of the address lines in the ADR property, which begins with a post office box
ADDRESS = ('Address2', 'Address1', 'City', 'State/Prov', 'ZIP/Postal Code', 'Country')
ORDER = ('Email', 'PIN', 'Title', 'Company', 'Work #', 'Home #', 'Mobile #', 'Fax #', '1-way Pager',
         'Address1', 'Address2', 'City', 'State/Prov', 'ZIP/Postal Code', 'Country', 'Notes')
PHONE_TYPES = ('FAX', 'PAGER', 'CELL', 'HOME', 'WORK')      # the first of these in a TEL decides its label

ADDRESS_BOOK_KEYS = ('name', 'email', 'phone', 'fax', 'pager', 'pin', 'company')
ADDRESS_BOOK_LABELS = {'email': 'Email', 'phone': 'Work #', 'fax': 'Fax #', 'pager': '1-way Pager',
                       'pin': 'PIN', 'company': 'Company'}
LOOKUP_KEYS = ('name', 'email', 'company')


# ---- the handheld's text ----

def parse(data):
    """The handheld's text -> [(label, value)]"""
    fields = []
    for line in data.decode(ENCODING).partition('\0')[0].split('\r'):
        if line[:1] in (' ', '\t') and fields and line.strip():
            fields[-1] = (fields[-1][0], fields[-1][1] + '\n' + line[1:])
        elif ':' in line:
            label, _, value = line.partition(':')
            fields.append((label.strip(), value.strip()))
    return fields


def build(fields):
    """[(label, value)] -> the handheld's text"""
    lines = ['%s:%s\r' % (label, '\r\t'.join(value.splitlines())) for label, value in fields if value]
    return (''.join(lines) + '\r\0').encode(ENCODING, 'replace')


def full_name(fields):
    return ' '.join(value for label, value in fields if label == NAME and value) or 'contact'


# ---- vCard ----

def _escape(value):
    return re.sub(r'([\\;,])', r'\\\1', value).replace('\n', '\\n')


def _unescape(value):
    return re.sub(r'\\(.)', lambda m: '\n' if m.group(1) in 'nN' else m.group(1), value)


def _split(value):
    """The parts of a value that are separated by semicolons"""
    return [_unescape(part).strip() for part in re.split(r'(?<!\\);', value)]


def to_vcard(fields):
    """[(label, value)] -> the text of a vCard 3.0"""
    names = [value for label, value in fields if label == NAME][:NAME_PARTS]
    first, last = (names + ['', ''])[:NAME_PARTS]
    lines = ['BEGIN:VCARD', 'VERSION:3.0', 'N:%s;%s;;;' % (_escape(last), _escape(first)),
             'FN:' + _escape(full_name(fields))]
    for label, value in fields:
        if label in LABELS and value:
            name, kind = LABELS[label]
            lines.append('%s%s:%s' % (name, kind and ';TYPE=' + kind or '', _escape(value)))
    address = dict(fields)
    if any(address.get(label) for label in ADDRESS):
        lines.append('ADR:;' + ';'.join(_escape(address.get(label, '')) for label in ADDRESS))
    out = []
    for line in [*lines, 'END:VCARD']:
        out += [line[:FOLDED]] + [' ' + line[i:i + FOLDED - 1] for i in range(FOLDED, len(line), FOLDED - 1)]
    return '\r\n'.join(out) + '\r\n'


def _property(name, kinds, value):
    """The (label, value) pairs of one property of a vCard, without the name"""
    if name == 'ADR':
        return list(zip(ADDRESS, _split(value)[1:], strict=False))
    if name == 'TEL':
        kind = next((k for k in PHONE_TYPES if k in kinds), 'WORK')
        return [(next(label for label, place in LABELS.items() if place == ('TEL', kind)), _unescape(value))]
    return [(label, _split(value)[0] if name == 'ORG' else _unescape(value))
            for label, place in LABELS.items() if place == (name, None)]


def from_vcards(text):
    """The contacts in the text of a .vcf file: a list of [(label, value)]. Of several values for one
    label the first is taken; other properties are left out."""
    contacts, card, names, full = [], None, [], ''
    for line in re.sub(r'\r?\n[ \t]', '', text).splitlines():
        head, _, value = line.partition(':')
        name, *parameters = head.upper().split(';')
        name = name.rpartition('.')[2]
        value = value.strip()
        if name == 'BEGIN':
            card, names, full = {}, ['', ''], ''
        elif card is None or not value:
            continue
        elif name == 'END':
            if not any(names):
                names = [full, '']
            contacts.append([(NAME, n) for n in names if n] + [(k, card[k]) for k in ORDER if card.get(k)])
            card = None
        elif name == 'N':
            last, first = (_split(value) + [''])[:NAME_PARTS]
            names = [first, last]
        elif name == 'FN':
            full = _unescape(value)
        else:
            for label, v in _property(name, re.split('[=,;"]', ';'.join(parameters)), value):
                card.setdefault(label, v)
    return contacts


# ---- the address book on the server ----

def search(path, query):
    """The entries of an address book file (lines name;email;phone;fax;pager;pin;company) whose name, e-mail
    and company hold every word of the query, each as [(key, value)]"""
    found = []
    try:
        with open(path, encoding='utf-8') as f:
            for line in f:
                if not line.strip() or line.startswith('#'):
                    continue
                values = [x.strip() for x in line.rstrip('\n').split(';')]
                rec = dict(zip(ADDRESS_BOOK_KEYS, values))  # noqa: B905  a line may hold fewer fields
                hay = ' '.join(rec.get(k, '') for k in LOOKUP_KEYS).lower()
                if all(w in hay for w in query.lower().split()):
                    found.append([(k, rec.get(k, '')) for k in ADDRESS_BOOK_KEYS])
    except OSError:
        pass
    return found


def from_address_book(entry):
    """An entry of the address book -> [(label, value)]"""
    entry = dict(entry)
    first, _, last = entry.get('name', '').rpartition(' ')
    return [(NAME, n) for n in (first, last) if n] + \
        [(label, entry[key]) for key, label in ADDRESS_BOOK_LABELS.items() if entry.get(key)]


def _selftest():
    sample = (b'Name:Testa\rName:Person\rEmail:testa@example.net\rPIN:12345678\rTitle:Boss\r'
              b'Company:Example Ltd\rWork #:5551000\rHome #:5552000\rMobile #:5553000\r'
              b'Fax #:5554000\r1-way Pager:5555000\rAddress1:Main Street 1\rCity:Town\r'
              b'State/Prov:ST\rZIP/Postal Code:12345\rCountry:Land\r'
              b'Notes:Some notes; and, more\r\tsecond line\r\r\0')
    fields = parse(sample)
    assert build(fields) == sample, build(fields)
    card = to_vcard(fields)
    assert 'N:Person;Testa;;;' in card and 'TEL;TYPE=CELL:5553000' in card, card
    assert from_vcards(card + card) == [fields, fields], from_vcards(card)
    other = ('BEGIN:VCARD\nVERSION:2.1\nFN:Ann Other\nitem1.TEL;CELL;VOICE:1\nTEL;type=HOME,FAX:2\n'
             'ORG:Firm;Unit\nPHOTO:x\nEND:VCARD\n')
    ann = [(NAME, 'Ann'), (NAME, 'Other')]
    assert from_vcards(other) == [
        [(NAME, 'Ann Other'), ('Company', 'Firm'), ('Mobile #', '1'), ('Fax #', '2')]]
    assert from_address_book([('name', 'Ann Other'), ('pin', '1')]) == [*ann, ('PIN', '1')]
    assert search(os.devnull, 'x') == []
    print(card)
    print('self-test passed')


if __name__ == '__main__':
    sys.exit(_selftest())
