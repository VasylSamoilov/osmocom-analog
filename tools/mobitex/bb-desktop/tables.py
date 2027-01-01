"""Contacts, memos and AutoText as CSV tables with a heading line, and memos as plain text."""
import csv
import io

from contentlines import FormatError
from organizer import ALL_LANGUAGES, CONTACT_NAMES, Contact, Memo, Phrase

MEMO_END = '\f'  # a form feed stands between two memos in a text file
COLUMNS = {Contact: CONTACT_NAMES, Memo: ['title', 'body'], Phrase: ['source', 'target', 'language']}


def _row(item):
    if isinstance(item, Contact):
        return item.values
    row = {name: getattr(item, name) for name in COLUMNS[type(item)]}
    if row.get('language') == ALL_LANGUAGES:
        row['language'] = ''
    return row


def dump_csv(items, kind):
    out = io.StringIO()
    writer = csv.DictWriter(out, COLUMNS[kind], restval='')
    writer.writeheader()
    writer.writerows(_row(item) for item in items)
    return out.getvalue()


def load_csv(text, kind):
    reader = csv.DictReader(io.StringIO(text))
    unknown = set(reader.fieldnames or ['(nothing)']) - set(COLUMNS[kind])
    if unknown:
        raise FormatError(f'unknown columns: {", ".join(sorted(unknown))}')
    items = []
    for row in reader:
        if None in row:
            raise FormatError(f'line {reader.line_num} has too many columns')
        values = {name: value or '' for name, value in row.items()}
        if kind is Contact:
            items.append(Contact(values))
        elif kind is Memo:
            items.append(Memo(values.get('title', ''), values.get('body', '')))
        else:
            language = int(values.get('language') or ALL_LANGUAGES)
            items.append(Phrase(values.get('source', ''), values.get('target', ''), language))
    return items


def dump_text(memos):
    """The title in the first line, then the text."""
    return MEMO_END.join(f'{memo.title}\n{memo.body}\n' for memo in memos)


def load_text(text):
    memos = []
    for part in text.replace('\r\n', '\n').split(MEMO_END):
        if part.strip():
            title, _, body = part.partition('\n')
            memos.append(Memo(title, body.removesuffix('\n')))
    return memos
