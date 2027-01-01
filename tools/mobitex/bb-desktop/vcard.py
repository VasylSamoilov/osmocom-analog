"""Contacts as vCard 3.0 (RFC 2426)."""
from contentlines import escape, fold, read_components, split_value, unescape
from organizer import Contact

PHONES = {  # name of the value: types of the TEL line, in the order in which they are tried
    'fax': {'FAX'}, 'pager': {'PAGER'}, 'mobile': {'CELL'}, 'work_phone': {'WORK'}, 'home_phone': {'HOME'},
    'phone': {'VOICE'},
}
SECOND_PHONES = {'work_phone': 'work_phone_2', 'home_phone': 'home_phone_2'}
EXTRA_PHONES = ('phone', 'other_phone')
ADDRESS_PARTS = ('city', 'province', 'postal_code', 'country')
ADDRESS_LINES = 3
SIMPLE = {'org': 'company', 'title': 'title', 'url': 'url', 'note': 'notes', 'x-blackberry-pin': 'pin',
          'x-user-1': 'user_1', 'x-user-2': 'user_2', 'x-user-3': 'user_3', 'x-user-4': 'user_4'}


def _address(values, place):
    street = '\n'.join(filter(None, (values.get(f'{place}_address_{number}')
                                     for number in range(1, ADDRESS_LINES + 1))))
    return ['', '', street, *(values.get(f'{place}_{part}', '') for part in ADDRESS_PARTS)]


def _lines(contact):
    values = contact.values
    first, last, prefix = (values.get(name, '') for name in ('first_name', 'last_name', 'prefix'))
    yield 'N', ';'.join(map(escape, (last, first, '', prefix, '')))
    yield 'FN', escape(' '.join(filter(None, (prefix, first, last))) or values['company'])
    for name, key in SIMPLE.items():
        if key in values:
            yield name.upper(), escape(values[key])
    for key, types in PHONES.items():
        for name in filter(None, (key, SECOND_PHONES.get(key))):
            if name in values:
                yield f'TEL;TYPE={",".join(types)}', escape(values[name])
    if 'other_phone' in values:
        yield 'TEL;TYPE=VOICE', escape(values['other_phone'])
    for mail in filter(None, values.get('email', '').split('\n')):
        yield 'EMAIL;TYPE=INTERNET', escape(mail)
    for place in ('work', 'home'):
        parts = _address(values, place)
        if any(parts):
            yield f'ADR;TYPE={place.upper()}', ';'.join(map(escape, parts))


def dump(contacts):
    text = ''
    for contact in contacts:
        text += 'BEGIN:VCARD\r\nVERSION:3.0\r\n'
        text += ''.join(fold(f'{name}:{value}') for name, value in _lines(contact))
        text += 'END:VCARD\r\n'
    return text


def _add_phone(values, types, number):
    key = next((name for name, wanted in PHONES.items() if wanted & types), 'phone')
    if key in values and key in SECOND_PHONES:
        key = SECOND_PHONES[key]
    if key in values:
        key = next((name for name in EXTRA_PHONES if name not in values), None)
    if key:
        values[key] = number


def _add_address(values, types, value):
    place = 'home' if 'HOME' in types else 'work'
    parts = (split_value(value) + [''] * 7)[:7]
    lines = [line for part in parts[:3] for line in part.split('\n') if line]
    if len(lines) > ADDRESS_LINES:
        lines = [*lines[:ADDRESS_LINES - 1], ', '.join(lines[ADDRESS_LINES - 1:])]
    for number, line in enumerate(lines, 1):
        values[f'{place}_address_{number}'] = line
    for name, part in zip(ADDRESS_PARTS, parts[3:], strict=True):
        values[f'{place}_{name}'] = part


def _contact(lines):
    values, full_name = {}, ''
    for name, parameters, value in lines:
        types = {part.upper() for part in parameters.get('TYPE', [])}
        if name == 'N':
            last, first, _, prefix = (split_value(value) + [''] * 4)[:4]
            values.update(last_name=last, first_name=first, prefix=prefix)
        elif name == 'FN':
            full_name = unescape(value)
        elif name == 'TEL':
            _add_phone(values, types, unescape(value))
        elif name == 'EMAIL':
            values['email'] = '\n'.join(filter(None, (values.get('email'), unescape(value))))
        elif name == 'ADR':
            _add_address(values, types, value)
        elif name == 'ORG':
            values['company'] = ', '.join(filter(None, split_value(value)))
        elif name.lower() in SIMPLE:
            values[SIMPLE[name.lower()]] = unescape(value)
    if not any(values.get(name) for name in ('first_name', 'last_name', 'company')):
        values['last_name'] = full_name
    return Contact(values)


def load(text):
    return [_contact(lines) for lines in read_components(text, 'VCARD')]
