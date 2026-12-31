"""The mails between the PC side (desklink.py) and the Business account of a Palm i705.

To the Palm: the subject is one encrypted unit (mailcipher.py) and the text is
  <size of the head, 4 characters> CR LF
  X-PALM-FROM: <encrypted sender> CR LF
  X-PALM-ENTID: <id of the mail> CR LF
  X-PALM-SOURCE: <id of the mailbox> CR LF
  one encrypted unit with the lines Date, To, From, Reply-To, Cc and Subject and an empty line
  the encrypted units of the body
The head is all from X-PALM-FROM to the end of its unit. The Palm asks for the first 512 bytes only, so a head
has at most 506. It cuts the body into pieces of 5128 characters and decrypts each alone: a full unit holds
3732 clear bytes, the last of them 00h in a text. An attachment is a MIME part with an encrypted name, its
content in units of 3732 bytes without a final 00h.

From the Palm, by the subject: ???E-N send a mail, ???C-D delete mails, ???C-F the filters, ???C-S read or
unread, ???C-C read or unread and delete, ???S-P pause, ???S-T start again, ???S-D end the program. The body
is one encrypted unit. MultiMail 1.0 writes version 1 of the subjects, MultiMail 1.2 version 2. Version 2,
???E-R (reply), ???E-F (forward), ???C-S, ???C-C and ???S were not tested with a Palm program."""
import base64
import binascii
import contextlib
import datetime
import email
import email.policy
import email.utils
import re
import secrets
import time
from dataclasses import dataclass, field
from typing import List

import mailcipher
import mailfile
import mailstore

HEAD_MAX = 506
SIZE_LINE = b'%4d\r\n'
UNIT_CLEAR = 3732             # clear bytes in an encrypted unit of 5128 characters
TEXT_MAX = 44754              # clear bytes of a text: 61440 encrypted characters
FILES_MAX = 10
FILE_MAX = 153600             # bytes of an attachment
NOTICE_MAX = 50               # characters of the sender and of the subject in a new mail notice
SUBJECT_STEP, SUBJECT_MIN = 8, 16
ADDRESS_MIN = 16
NO_BODY = b'\xa0'             # after the empty line of the head
END = b'\0'
CRLF = '\r\n'
DAY_S, KILOBYTE = 24 * 3600, 1024
MARKS = {1: 'Director Message', 2: 'Desktop Link Message'}
EXACT = re.compile(r'\?\?\?(E-N|C-[CDFS])-(?:(1) Director Message|(2) Desktop Link Message) - Do Not Delete')
BY_START = re.compile(r'\?\?\?(E-[RF]|S-[DPT])-([12]?)')
SENDS = SEND, REPLY, FORWARD = 'E-N', 'E-R', 'E-F'
DELETE, FILTERS, STATE, STATE_AND_DELETE = 'C-D', 'C-F', 'C-S', 'C-C'
PAUSE, START, STOP = 'S-P', 'S-T', 'S-D'
PLAIN_KINDS = (PAUSE, START, STOP)
FORWARD_SUBJECT = 'fwd:'
READ, UNREAD = '1:', '0:'     # before the id in STATE and STATE_AND_DELETE
NO_FILTERS = 'No filters present'
TO, FROM, SUBJECT, CC, AGE, SIZE = range(6)                  # the field of a filter
CONTAINS, STARTS, CONTAINS_NOT = range(3)                    # its rule for a text
OLDER_OR_LARGER, NEWER_OR_SMALLER = range(2)                 # its rule for AGE (days) and SIZE (KB)
FILTER_PARTS = 5
FILTER_HEADERS = {TO: 'to', FROM: 'from', SUBJECT: 'subject', CC: 'cc'}
TRUNCATED = "*** Recipient list truncated;  You were on the '%s:' list ***\n\n"
OMITTED = ('-Attachment Omitted-', '-Attachments Omitted-')


class NotControl(Exception):
    """Not a control mail of the Palm, or one that says nothing usable"""


def welcome_subject(version):
    return '???C-H-%d    %s - Do Not Delete' % (version, MARKS[version])


# ---- to the Palm ----

def _line(text):
    """A header value as the Palm shows it, in one line"""
    return ' '.join(mailfile.palm_text(text or '').split())


def _cut(text, most):
    return text if len(text) <= most else text[:most - 3] + '...'


def _address(shown):
    """The address alone from 'name <address>'"""
    return (mailstore.recipients(shown) or [shown])[0]


def addresses(text):
    """['name <address>'] from the text of an address header"""
    return [_line(mailfile._mailbox(name, address))
            for name, address in email.utils.getaddresses([text or '']) if address]


@dataclass
class Head:
    """What the encrypted head says, in the Palm's characters"""
    date: str = ''
    to: List[str] = field(default_factory=list)
    sender: str = ''
    reply_to: str = ''
    copies: List[str] = field(default_factory=list)
    subject: str = ''
    no_body: bool = False
    truncated: bool = False   # recipients were left out

    def unit(self, key):
        lines = [('Date', self.date), ('To', ', '.join(self.to)), ('From', self.sender),
                 ('Reply-To', self.reply_to), ('Cc', ', '.join(self.copies)), ('Subject', self.subject)]
        text = ''.join('%s: %s\r\n' % line for line in lines if line[1]) + CRLF
        return mailcipher.encrypt(key, text.encode('latin-1') + NO_BODY * self.no_body, lines=True)

    def shorten(self):
        """Leaves out the next least important thing; False when nothing is left to leave out"""
        listed = [_address(x) for x in self.to], [_address(x) for x in self.copies]
        if (self.to, self.copies) != listed:
            self.to, self.copies = listed
        elif self.copies or len(self.to) > 1:
            (self.copies or self.to).pop()
            self.truncated = True
        elif (self.sender, self.reply_to) != (_address(self.sender), _address(self.reply_to)):
            self.sender, self.reply_to = _address(self.sender), _address(self.reply_to)
        elif len(self.subject) > SUBJECT_MIN:
            self.subject = _cut(self.subject, max(SUBJECT_MIN, len(self.subject) - SUBJECT_STEP))
        elif self.to:
            self.to, self.truncated = [], True
        elif self.date:
            self.date = ''
        elif len(self.sender) > ADDRESS_MIN:
            self.sender = _cut(self.sender, max(ADDRESS_MIN, len(self.sender) - SUBJECT_STEP))
        else:
            return False
        return True


def _short_sender(sender):
    return sender if len(sender) <= NOTICE_MAX else _cut(_address(sender), NOTICE_MAX)


def _whole_head(key, head, uid, source):
    """The size line and the head, shortened until the Palm gets it whole"""
    outer = b'X-PALM-FROM: %s\r\nX-PALM-ENTID: %s\r\nX-PALM-SOURCE: %s\r\n' % (
        mailcipher.encrypt(key, _short_sender(head.sender).encode('latin-1') + END),
        uid.encode(), source.encode())
    while len(whole := outer + head.unit(key)) > HEAD_MAX:
        if not head.shorten():
            raise ValueError('the head of a mail is too long')
    return SIZE_LINE % len(whole) + whole


def _text_units(key, text):
    """The body in units, each with its own final 00h"""
    if len(text) > TEXT_MAX:
        text = text[:TEXT_MAX - 3] + b'...'
    step = UNIT_CLEAR - len(END)
    return b''.join(mailcipher.encrypt(key, text[at:at + step] + END, lines=True)
                    for at in range(0, len(text), step))


def _file_units(key, content):
    return b''.join(mailcipher.encrypt(key, content[at:at + UNIT_CLEAR], lines=True)
                    for at in range(0, len(content), UNIT_CLEAR))


class Contents(mailfile._Contents):
    """The texts of a mail and its attachments with their contents"""

    def __init__(self, message):
        super().__init__()
        self.files = []       # [(name, content, message part, line for the text)]
        self.add(message)

    def _alternative(self, part):
        """The first form that is not blank, and the attachments of all"""
        chosen = []
        for form in map(Contents, part.iter_parts()):
            self.files += form.files
            chosen = chosen or form.texts
        self.texts += chosen

    def add(self, part):
        known = len(self.attachments)
        super().add(part)
        if not part.is_multipart() and len(self.attachments) > known:
            content = part.get_payload(decode=True) or b''
            name = part.get_filename() or part.get_content_type().replace('/', '.')
            self.files.append((name, content, part, self.attachments.pop()))


def _body(contents, with_files):
    """(the text with the names of what is left out, [(name, content)] of the attachments to send)"""
    files, left_out = [], []
    for name, content, _, line in contents.files:
        if with_files and len(files) < FILES_MAX and 0 < len(content) <= FILE_MAX:
            files.append((name, content))
        else:
            left_out.append(line)
    texts = list(contents.texts)
    if left_out:
        texts.append('\n'.join([OMITTED[len(left_out) > 1], *left_out]))
    return '\n\n'.join(texts), files


@dataclass
class Recipient:
    """The Palm a mail goes to, as in the key file"""
    key: bytes
    mailbox: str              # the address of the Palm's hidden mailbox
    address: str              # the user's own address


def _packed(palm, subject, date, text, files):
    """The whole mail. Its Date header is that of the original, for the notice and the list on the Palm."""
    subject = mailcipher.encrypt(palm.key, _cut(subject, NOTICE_MAX).encode('latin-1') + END)
    boundary = b'=_' + secrets.token_hex(12).encode()       # '_' does not occur in base64
    kind = b'multipart/mixed; boundary="%s"' % boundary if files else b'text/plain; charset=us-ascii'
    domain = palm.address.rpartition('@')[2]
    lines = [b'From: ' + palm.address.encode(), b'To: ' + palm.mailbox.encode(), b'Subject: ' + subject,
             b'Date: ' + email.utils.format_datetime(date).encode(),
             b'Message-ID: ' + email.utils.make_msgid(domain=domain).encode(),
             b'MIME-Version: 1.0', b'Content-Type: ' + kind, b'Content-Transfer-Encoding: 7bit', b'', b'']
    head = b'\r\n'.join(lines)
    if not files:
        return head + text
    out = [head, b'--%s\r\nContent-Type: text/plain; charset=us-ascii\r\n\r\n%s' % (boundary, text)]
    for name, content in files:
        hidden = mailcipher.encrypt(palm.key, _line(name).encode('latin-1') + END)
        out.append(b'\r\n--%s\r\nContent-Type: text/plain; name="%s"\r\nContent-Disposition: attachment; '
                   b'filename="%s"\r\n\r\n%s' % (boundary, hidden, hidden, _file_units(palm.key, content)))
    return b''.join(out) + b'\r\n--%s--\r\n' % boundary


def date_of(message):
    """The date of a mail in UTC, now without a usable one"""
    now = datetime.datetime.now(datetime.timezone.utc)
    try:
        date = email.utils.parsedate_to_datetime(mailfile.header(message, 'date') or '')
        if date.tzinfo is None:       # the zone -0000: UTC
            date = date.replace(tzinfo=datetime.timezone.utc)
        return date.astimezone(datetime.timezone.utc)
    except (OverflowError, TypeError, ValueError):
        return now


def _asctime(date):
    return time.asctime(date.timetuple()) + ' 0000'


def _list_with(address, message):
    """The header that names an address"""
    for name in ('To', 'Cc'):
        if address.lower() in (mailfile.header(message, name.lower()) or '').lower():
            return name
    return 'Bcc'


def for_palm(palm, message, uid, source, with_files=True):
    """A mail of the user's mailbox as the Palm gets it, in bytes"""
    text, files = _body(Contents(message), with_files)
    data = mailfile.palm_text(text).encode('latin-1')
    date = date_of(message)
    head = Head(date=_asctime(date), to=addresses(mailfile.header(message, 'to')),
                sender=(addresses(mailfile.header(message, 'from')) or [palm.address])[0],
                reply_to=(addresses(mailfile.header(message, 'reply-to')) or [''])[0],
                copies=addresses(mailfile.header(message, 'cc')),
                subject=_line(mailfile.header(message, 'subject')), no_body=not data)
    subject = head.subject
    whole = _whole_head(palm.key, head, uid, source)
    if head.truncated and data:
        data = (TRUNCATED % _list_with(palm.address, message)).encode('latin-1') + data
    return _packed(palm, subject, date, whole + _text_units(palm.key, data), files)


def welcome(palm, uid, source, version, text):
    """The mail that tells the Palm the user's own address: it takes the Reply-To of this subject"""
    date = datetime.datetime.now(datetime.timezone.utc)
    subject = welcome_subject(version)
    head = Head(date=_asctime(date), to=[palm.address], sender=palm.address, reply_to=palm.address,
                subject=subject)
    units = _text_units(palm.key, text.encode('latin-1'))
    return _packed(palm, subject, date, _whole_head(palm.key, head, uid, source) + units, [])


# ---- from the Palm ----

@dataclass
class Control:
    """A control mail, decrypted; the texts as Unicode"""
    kind: str
    version: int
    fields: dict              # {name in capitals: [values]}
    text: str                 # what follows the empty line, or all without one
    files: List[tuple]        # [(name, content)]
    damaged: int              # attachments that cannot be decrypted

    def value(self, name):
        return self.fields.get(name, [''])[0]

    def uids(self):
        return self.fields.get('X-PALM-ENTID', [])


def _kind(subject):
    """(kind, version, or 0 when the subject has none)"""
    subject = ' '.join(subject.split())
    found = EXACT.fullmatch(subject)
    if found:
        return found[1], int(found[2] or found[3])
    found = BY_START.match(subject)
    if found:
        return found[1], int(found[2] or 0)
    raise NotControl('not the subject of a control mail')


def _file(key, part):
    """(name, content) of an attachment from the Palm. MultiMail codes some kinds of files in base64 before it
    encrypts them, with the 00h that it keeps after each file; others it sends as they are."""
    name = mailcipher.decrypt(key, part.get_filename().encode('ascii', 'replace')).rstrip(END)
    content = mailcipher.decrypt(key, part.get_payload(decode=True))
    content = content.removesuffix(END)
    with contextlib.suppress(binascii.Error):
        content = base64.b64decode(b''.join(content.split()), validate=True).removesuffix(END)
    return mailfile.from_palm(name.decode('latin-1')), content


def _fields(head):
    """{name in capitals: [values]} of lines 'name: value' or 'name: <value>'"""
    fields = {}
    for line in head.split(CRLF):
        name, colon, value = line.partition(': ')
        if colon:
            whole = value.startswith('<') and value.endswith('>') and name != 'Subject'
            fields.setdefault(name.upper(), []).append(value[1:-1] if whole else value)
    return fields


def control(key, content):
    """The Control of a mail from the Palm. Raises NotControl, or CipherError when it was not made with this
    key."""
    message = email.message_from_bytes(content)
    kind, version = _kind(str(message.get('Subject', '')))
    leaves = [part for part in message.walk() if not part.is_multipart()]
    bodies = [part for part in leaves if not part.get_filename()]
    if not bodies:
        raise mailcipher.CipherError('no text')
    clear = mailcipher.decrypt(key, bodies[0].get_payload(decode=True)).partition(END)[0]
    text = mailfile.from_palm(clear.decode('latin-1'))
    if kind in PLAIN_KINDS and not text.startswith('???%s-' % kind):
        raise NotControl('the text does not repeat the subject')
    head, _, rest = text.partition(CRLF * 2)
    files, damaged = [], 0
    for part in leaves:
        if part.get_filename():
            try:
                files.append(_file(key, part))
            except mailcipher.CipherError:
                damaged += 1
    return Control(kind, version, {} if kind == FILTERS else _fields(head), text if kind == FILTERS else rest,
                   files, damaged)


# ---- filters ----

def filters(text):
    """[[name, field, rule, text]] of a filter mail. Raises NotControl when one line is wrong."""
    if text.strip() == NO_FILTERS:
        return []
    found = []
    for line in filter(None, text.split(CRLF)):
        parts = line.split(';')
        # the text of a filter may hold the separator itself
        numbers = parts[1:3]
        if len(parts) < FILTER_PARTS or not all(x.isdecimal() for x in numbers):
            raise NotControl('a malformed filter; none was changed')
        what, rule, wanted = int(numbers[0]), int(numbers[1]), ';'.join(parts[3:-1])
        is_number = what in (AGE, SIZE)
        if what > SIZE or rule > (NEWER_OR_SMALLER if is_number else CONTAINS_NOT) \
                or is_number and not wanted.strip().isdecimal():
            raise NotControl('a malformed filter; none was changed')
        found.append([parts[0], what, rule, wanted])
    if not found:
        raise NotControl('an empty list of filters')
    return found


def _number_passes(message, size, what, rule, wanted):
    limit = int(wanted) * (DAY_S if what == AGE else KILOBYTE)
    value = time.time() - date_of(message).timestamp() if what == AGE else size
    return value >= limit if rule == OLDER_OR_LARGER else value <= limit


def _text_passes(message, what, rule, wanted):
    """Compared as the Palm shows the header, capitals and small letters being equal"""
    shown = mailfile.from_palm(_line(mailfile.header(message, FILTER_HEADERS[what]))).lower()
    wanted = wanted.lower().strip()
    if rule == STARTS:
        starts = [shown] + (mailstore.recipients(shown) if what != SUBJECT else [])
        return bool(wanted) and any(x.startswith(wanted) for x in starts)
    return (wanted in shown) == (rule == CONTAINS)


def passes(message, size, wanted):
    """Whether a mail goes to the Palm: at least one of the filters matches, or there are none"""
    return not wanted or any(
        _number_passes(message, size, what, rule, text) if what in (AGE, SIZE)
        else _text_passes(message, what, rule, text) for _, what, rule, text in wanted)
