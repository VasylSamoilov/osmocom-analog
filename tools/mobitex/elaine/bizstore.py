"""The mailbox of the Palm i705's Business account, business/<MAN>/ in the spool: in/ holds the mails from the
PC side to the Palm, out/ the control mails from the Palm to the PC side.

A file is one complete mail (RFC 5322) with CR LF line ends, named <microseconds since 1970>-<random>.eml. It
gets this name only when it is complete, and its reader deletes it when it is done. The text and the
attachments are encrypted; the key is only on the Palm and on the PC side. The text begins with

  <size, 4 characters> CR LF
  X-PALM-FROM: <encrypted sender> CR LF
  X-PALM-ENTID: <id of the mail on the PC side> CR LF
  X-PALM-SOURCE: <id of the mailbox there> CR LF
  <encrypted header of the mail>

where the size counts from X-PALM-FROM to the end of the encrypted header; a value may stand in < >. The
encrypted body follows. The Subject header holds the encrypted subject, or in clear one of the subjects of
control mails, which begin with '???'. An attachment is a MIME part with an encrypted name and content."""
import email
import email.policy
import email.utils
import os
import re
import secrets
import time
from typing import List, NamedTuple

import mailstore

IN, OUT = 'in', 'out'
SUFFIX = '.eml'
TEMPORARY = '.tmp'
NAME = re.compile(r'\d+-[0-9a-f]+' + re.escape(SUFFIX))
RANDOM_BYTES = 4
CONTROL = '???'               # the subject of a control mail begins with these characters
HEAD_MAX = 506                # MultiMail asks for 512 bytes first: the size line (6 bytes) and the head
HEAD = re.compile(rb'([ \d]{3}\d)\r\nX-PALM-FROM: ([^\r\n]*)\r\nX-PALM-ENTID: ([^\r\n]*)\r\n'
                  rb'X-PALM-SOURCE: ([^\r\n]*)\r\n')
NOT_SENT = re.compile(rb'[\0-\x04]')     # the separators of the mail gateway's answers
FOLD = re.compile(r'\r?\n[ \t]*')
CRLF = b'\r\n'
TEXT_PLAIN = 'text/plain'


class Attachment(NamedTuple):
    """One attachment, name and content encrypted"""
    kind: str                 # MIME type
    name: str
    content: bytes


class Mail(NamedTuple):
    """A mail from the PC side: what the gateway needs of it"""
    sender: str               # encrypted
    enterprise_id: str
    source: str
    subject: str              # encrypted, or a control mail's subject
    text: bytes
    attachments: List[Attachment]


def _folder(man, side):
    return mailstore.directory('business', '%06X' % man, side)


def path(man, side, name):
    return os.path.join(_folder(man, side), name)


def mans():
    """The MANs that have a Business mailbox"""
    found = os.listdir(mailstore.directory('business'))
    return sorted(int(name, 16) for name in found if re.fullmatch('[0-9A-F]{6}', name))


def names(man, side):
    """The complete mails of a side, oldest first"""
    return sorted(name for name in os.listdir(_folder(man, side)) if NAME.fullmatch(name))


def put(man, side, content):
    """Stores a complete mail (bytes); its name"""
    name = '%016d-%s%s' % (time.time_ns() // 1000, secrets.token_hex(RANDOM_BYTES), SUFFIX)
    final = path(man, side, name)
    with open(final + TEMPORARY, 'wb') as mail:
        mail.write(content)
    os.replace(final + TEMPORARY, final)
    return name


def read(man, side, name):
    with open(path(man, side, name), 'rb') as mail:
        return mail.read()


def delete(man, side, name):
    """Removes a mail; one that is gone already is no error"""
    try:
        os.unlink(path(man, side, name))
    except FileNotFoundError:
        pass


def _value(field):
    """The value of an X-PALM- line without the < > around it"""
    text = field.decode('latin-1').strip()
    return text[1:-1].strip() if text.startswith('<') and text.endswith('>') else text


def _parts(message):
    """(text, attachments) of a mail, their bytes as they were sent"""
    if not message.is_multipart():
        return message.get_payload(decode=True), []
    text, attachments = None, []
    for part in message.walk():
        if part.is_multipart():
            continue
        name, content = part.get_filename(), part.get_payload(decode=True)
        if name is not None:
            attachments.append(Attachment(part.get_content_type(), ''.join(name.split()), content))
        elif text is None:
            text = content
    return text, attachments


def parse(content):
    """The Mail in a file of in/. Raises ValueError for one the Palm would refuse."""
    message = email.message_from_bytes(content, policy=email.policy.compat32)
    text, attachments = _parts(message)
    head = HEAD.match(text or b'')
    if not head:
        raise ValueError('the text does not begin with the size and the three X-PALM- lines')
    size = int(head.group(1))
    if not head.end() - len(head.group(1) + CRLF) <= size <= HEAD_MAX:
        raise ValueError('the size of the head is %d, at most %d is possible' % (size, HEAD_MAX))
    sender, enterprise_id, source = map(_value, head.groups()[1:])
    if not enterprise_id:
        raise ValueError('X-PALM-ENTID is empty')
    sent = [text, *(x.kind.encode() + x.name.encode('latin-1') + x.content for x in attachments)]
    if any(map(NOT_SENT.search, sent)):
        raise ValueError('a byte 00h to 04h in the text or in an attachment')
    subject = FOLD.sub('', str(message.get('Subject', ''))).strip()
    return Mail(sender, enterprise_id, source, subject, text, attachments)


def _header(name, value):
    return ('%s: %s' % (name, FOLD.sub(' ', value))).encode('latin-1', 'replace') + CRLF


def compose(sender, recipient, subject, text, attachments=()):
    """A control mail for out/ (bytes), with the text and the attachments unchanged"""
    head = b''.join([_header('From', sender), _header('To', recipient), _header('Subject', subject),
                     _header('Date', email.utils.formatdate(localtime=True)), _header('MIME-Version', '1.0')])
    if not attachments:
        return head + _header('Content-Type', TEXT_PLAIN) + CRLF + text
    boundary = secrets.token_hex(16)
    border = CRLF + b'--' + boundary.encode()
    body = [border + CRLF + _header('Content-Type', TEXT_PLAIN) + CRLF + text]
    for attachment in attachments:
        disposition = 'attachment; filename="%s"' % attachment.name.replace('"', '')
        body.append(border + CRLF + _header('Content-Type', attachment.kind)
                    + _header('Content-Disposition', disposition) + CRLF + attachment.content)
    return (head + _header('Content-Type', 'multipart/mixed; boundary="%s"' % boundary)
            + b''.join(body) + border + b'--' + CRLF)
