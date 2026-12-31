"""The wireless mail gateway of the Palm i705 (Palm OS 4.1) mail application MultiMail: an HTTP POST to
mailgateway.glb.palm.net:81 through the proxy (conversion 3), answered with the bare body.

Request, form-urlencoded: m=<account data>&1<a>=<action>&2<a>=<action>..., the letter a being n (fetch), s
(send), d (delete) or c (more of a message). The answer: <status> 0x01, then for each action in the
request's order <length> 0x01 <data> 0x01. Inside an action the fields are separated by 0x02, inside a
message by 0x03, inside a message part by 0x04; no field may hold 0x00 to 0x04, and the last field at
each level must not be empty. The whole answer stays within the 10000 bytes the client reads.

  fetch  <max messages> 0x02 <bound> 0x02 ...; a bound of message ids is 2 0x03 5 0x04 1 0x04 <criteria>
         0x04 <id type> 0x04 <id>;<id>;... with criteria 1: not these, the client has them; 2: only
         these (after a new mail notice). Answer: 0 0x02 2 0x02 <count> 0x02 <message> 0x02
         <message>..., each message
         <id> 0x03 <id> 0x03 <read: 1> 0x03 <from> 0x03 <reply to> 0x03 <to> 0x03 <cc> 0x03
         <date: seconds since 1904, local> 0x03 <subject> 0x03 <part>, a plain part being
         2 0x04 <total> 0x04 <retrieved> 0x04 0 0x04 0 0x04 <name> 0x04 <text> 0x04 <more: 0>
  send   <reply to> 0x02 <to> 0x02 <cc> 0x02 <bcc> 0x02 <subject> 0x02 <part>; answer: <status>
  delete <id type><id>; answer: <status>

The account data m: <number><client id> 0x01 <account type> 0x01 <user name> 0x01 <password> 0x01
<e-mail address> 0x01 <display name> 0x01 <mail server> 0x01, the address and the name in base64.

The client never confirms a fetch: a mail given to it stays listed by its id (state/<MAN>.mm.json) and is
sent again until the client names that id in its bound or deletes it. The account is the MAN's (Elaine's
activation); of the client's own account data only the sender of a send is logged.

MultiMail sends only from an account that has an e-mail address (its account setting 11); without one it
shows "Cannot send message without SMTP server and email address" and sends nothing. The user sets it in
Options, Servers..., Server..., Outgoing Mail: Email Address (and Your Name); the gateway it sends to is
the one shown under More... (Wireless Email Gateway).

New mail notice: a TEXT MPAK to the Palm, the byte 2 (a MIME type follows), "rfc822/message" 0x00, then six
strings, each ending in 0x00, an empty one two bytes 0x00: message id, source, key (enterprise mail only),
from, subject, date. About 40 s later the Palm fetches that message and shows it in Reminders. It keeps at
most 512 bytes after the MIME type and does not check the length.
"""
import base64
import binascii
import json
import logging
import os
import re
from urllib.parse import parse_qsl

import mail
import mailstore
import settings

log = logging.getLogger('elaine')

HOST = 'mailgateway.glb.palm.net'
SEP_TOP, SEP_ACTION, SEP_MESSAGE, SEP_PART = '\x01', '\x02', '\x03', '\x04'
SEPARATORS = '\x00\x01\x02\x03\x04'
OK = 0
ERR_PROTOCOL = 1005           # "Email protocol error"
ERR_NO_RECIPIENT = 5001       # "No acceptable recipients"
MESSAGE_TYPE_PALM = 2         # what a Palm.com account reads
PART_PLAIN = 2
ANSWER_MAX = 9500             # the client reads at most 10000 bytes
FETCH_MAX_DEFAULT = 30
ACTION_KEY = re.compile(r'^(\d+)([nsdc])$')
BOUND_IDS = re.compile(r'(\d+);')
BOUND_ONLY = re.compile(r'2\x035\x041\x042\x04\d+\x04((?:\d+;)+)$')     # criteria 2: only these ids
STATE_FILE = re.compile(r'^([0-9A-F]{6})\.mm\.json$')
NOTICE_TYPE = b'\x02rfc822/message\0'
NOTICE_FIELD_MAX = 100        # characters of the sender and of the subject in a notice
NOTICE_DATE = '%b %d, %Y %H:%M:%S'
SEND_FIELDS = 6               # reply to, to, cc, bcc, subject, part
PART_TEXT_AT = 6              # in a plain part: type, total, retrieved, start, number, name, text
TEXT_ENCODING = 'latin-1'
ACCOUNT_ADDRESS_AT = 4        # in the account data: the e-mail address, then the display name


def _clean(text):
    """A field: no separator bytes, LF line ends"""
    text = text.replace('\r\n', '\n').replace('\r', '\n')
    return ''.join(' ' if c in SEPARATORS else c for c in text)


def _state_path(man):
    return os.path.join(mailstore.directory('state'), '%06X.mm.json' % man)


def _load(man):
    try:
        with open(_state_path(man)) as stored:
            return {int(k): v for k, v in json.load(stored).items()}
    except (OSError, ValueError):
        return {}


def _save(man, given):
    with open(_state_path(man), 'w') as stored:
        json.dump(given, stored)


def units():
    """The MANs of the Palms that use MultiMail"""
    return [int(m.group(1), 16) for m in map(STATE_FILE.match, os.listdir(mailstore.directory('state'))) if m]


def add_unit(man):
    """The Palm of this MAN uses MultiMail"""
    if not os.path.exists(_state_path(man)):
        _save(man, {})


def notice(man, name):
    """The text of the new mail notice for a file of the inbox; the mail gets its id and counts as given"""
    values = dict(mailstore.read_mail(os.path.join(mailstore.inbox(man), name)))
    date = mailstore.mail_date(os.path.join(mailstore.inbox(man), name))
    uid = mailstore.next_message_id(man)
    os.replace(os.path.join(mailstore.inbox(man), name), os.path.join(mailstore.delivered(man), name))
    _save(man, {**_load(man), uid: name})
    log.info('  MultiMail: new mail notice to MAN %06X: %s id %d', man, name, uid)
    fields = [str(uid), '', '', _clean(values.get('f', ''))[:NOTICE_FIELD_MAX],
              _clean(values.get('s', ''))[:NOTICE_FIELD_MAX], date.strftime(NOTICE_DATE)]
    return NOTICE_TYPE + b''.join(field.encode(TEXT_ENCODING, 'replace') + b'\0' if field else b'\0\0'
                                  for field in fields)


def _address(man):
    account = mailstore.account_of(man)
    return '%s@%s' % (account['user'] if account else '%06X' % man, settings.DOMAIN)


def _message(man, uid, path):
    """One message of a fetch answer"""
    values = dict(mailstore.read_mail(path))
    text = _clean(values.get('b', ' ')) or ' '
    size = str(len(text.encode(TEXT_ENCODING, 'replace')))
    part = SEP_PART.join([str(PART_PLAIN), size, size, '0', '0', '', text, '0'])
    date = mailstore.palm_seconds(mailstore.mail_date(path))
    subject = _clean(values.get('s', '')) or ' '
    return SEP_MESSAGE.join([str(uid), str(uid), '1', _clean(values.get('f', '')), '', _address(man),
                             _clean(values.get('c', '')), str(date), subject, part])


def _fetch_only(man, uids):
    """The mails with these ids"""
    given = _load(man)
    found = [uid for uid in uids if uid in given]
    log.info('  MultiMail: asks for id %s only: %d found', ', '.join(map(str, uids)), len(found))
    messages = [_message(man, uid, os.path.join(mailstore.delivered(man), given[uid])) for uid in found]
    return SEP_ACTION.join([str(OK), str(MESSAGE_TYPE_PALM), str(len(messages))] + messages)


def _fetch(man, value):
    """Mails the client does not have yet: those given before and not named in its bound, then new ones"""
    fields = value.split(SEP_ACTION)
    only = BOUND_ONLY.match(fields[1]) if len(fields) > 1 else None
    if only:
        return _fetch_only(man, [int(x) for x in BOUND_IDS.findall(only.group(1))])
    try:
        most = max(1, int(fields[0]))
    except ValueError:
        most = FETCH_MAX_DEFAULT
    has = {int(x) for x in BOUND_IDS.findall(fields[1])} if len(fields) > 1 else set()
    given = {uid: name for uid, name in _load(man).items() if uid not in has}
    delivered, inbox = mailstore.delivered(man), mailstore.inbox(man)
    messages, size = [], 0
    for uid, name in sorted(given.items()):
        text = _message(man, uid, os.path.join(delivered, name))
        if len(messages) >= most or size + len(text) > ANSWER_MAX:
            break
        messages.append(text)
        size += len(text)
        log.info('  MultiMail: mail to the Palm again: %s id %d', name, uid)
    for name in sorted(os.listdir(inbox)):
        uid = mailstore.next_message_id(man)
        text = _message(man, uid, os.path.join(inbox, name))
        if len(messages) >= most or size + len(text) > ANSWER_MAX:
            break
        os.replace(os.path.join(inbox, name), os.path.join(delivered, name))
        given[uid] = name
        messages.append(text)
        size += len(text)
        log.info('  MultiMail: mail to the Palm: %s id %d', name, uid)
    _save(man, given)
    return SEP_ACTION.join([str(OK), str(MESSAGE_TYPE_PALM), str(len(messages))] + messages)


def _base64_text(field):
    try:
        return base64.b64decode(field, validate=True).decode(TEXT_ENCODING)
    except (binascii.Error, ValueError):
        return field


def _sender(account):
    """'name <address>' from the account data m"""
    fields = account.split(SEP_TOP)
    address, name = (_base64_text(fields[i]) if i < len(fields) else ''
                     for i in (ACCOUNT_ADDRESS_AT, ACCOUNT_ADDRESS_AT + 1))
    return ('%s <%s>' % (name, address)) if name else '<%s>' % address


def _send(man, value):
    fields = value.split(SEP_ACTION)
    if len(fields) < SEND_FIELDS:
        return str(ERR_PROTOCOL)
    part = fields[5].split(SEP_PART)
    text = part[PART_TEXT_AT] if len(part) > PART_TEXT_AT else ''
    recipients = [x for x in re.split('[;,]', ';'.join(fields[1:4])) if x.strip()]
    if not recipients:
        return str(ERR_NO_RECIPIENT)
    number = mailstore.next_message_id(man)
    mail.store_sent(man, number, [('t', '\n'.join(recipients)), ('s', fields[4]), ('b', text)])
    mail.store_for_user(man, number, {'s': fields[4], 'b': text}, recipients)
    return str(OK)


def _delete(man, value):
    given = _load(man)
    try:
        uid = int(value[1:])
    except ValueError:
        return str(ERR_PROTOCOL)
    if given.pop(uid, None) is not None:
        log.info('  MultiMail: id %d deleted', uid)
    _save(man, given)
    return str(OK)


ACTIONS = {'n': _fetch, 's': _send, 'd': _delete}


def answer(man, post):
    """The answer body (bytes) to the POST body post of MAN man"""
    form = parse_qsl((post or b'').decode(TEXT_ENCODING), keep_blank_values=True, encoding=TEXT_ENCODING)
    actions = sorted((int(m.group(1)), m.group(2), value) for key, value in form
                     for m in [ACTION_KEY.match(key)] if m)
    log.info('  MultiMail gateway, MAN %06X: %s', man, ' '.join('%d%s' % (n, a) for n, a, _ in actions))
    if any(letter == 's' for _, letter, _ in actions):
        log.info('  MultiMail: mail from the Palm, sender %s', _sender(dict(form).get('m', '')))
    out = [str(OK)]
    for _, letter, value in actions:
        data = ACTIONS[letter](man, value) if letter in ACTIONS else str(ERR_PROTOCOL)
        data = data.encode(TEXT_ENCODING, 'replace').decode(TEXT_ENCODING)
        out += [str(len(data.encode(TEXT_ENCODING))), data]
    return (SEP_TOP.join(out) + SEP_TOP).encode(TEXT_ENCODING)
