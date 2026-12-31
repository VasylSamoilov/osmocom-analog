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
<e-mail address> 0x01 <display name> 0x01 <mail server> 0x01, the texts in base64. Account type 1 is the
Palm.com account: the mails of inbox/. Type 2 is the Business account (bizstore.py). Its mails are encrypted
for the PC side; the gateway passes them on byte for byte. What differs for it:

  fetch  the field TAPT 0x03 <bytes> 0x03 1 of the request says how much of each text the Palm takes now: 512
         at Get Mail, 5640 after a notice. A longer text is cut exactly there. Answer: message type 3, each
         message with three ids: <id> 0x03 <id> 0x03 <enterprise id> 0x03 <read> 0x03 ...; the addresses and
         the subject are empty, the Palm takes them from the text. With attachments the part is
         1 0x04 1 0x04 <parts> 0x04 <plain part> 0x04 <attachment> 0x04 ..., each attachment
         3 0x04 <MIME type> 0x04 <total> 0x04 0 0x04 0 0x04 <number from 1> 0x04 <name> 0x04 (no content)
         0x04 7bit 0x04 1
  more   <id type><id> 0x02 <part number, 0 the text> 0x02 <first byte> 0x02 <bytes>; answer: <status> 0x02
         <content> 0x02 <1: there is more>
  delete the id type is 1 or 3 for our id, 2 for the enterprise id. The mail is deleted here.
  send   only the control mails for the PC side, whose subject begins with '???'; they go to out/.

Types 3 (POP3) and 4 (IMAP) are accounts with another provider: the mails are read from the mail server named
in m (ownmail.py). What differs for them:

  fetch  <maximum number> 0x02 <bound>. In the bound are the ids that the client has or, for a POP3 account
         with more than 60 mails on the Palm, 2 0x04 1 0x04 <seconds since 1904> 0x04 3: only mails after this
         date; 4 0x04 1 0x04 2: only unread mails. Answer: message type 1, each message with one id, that of
         the server: <id> 0x03 <read> 0x03 ..., and the first bytes of its text.
  more   as for the Business account, part 0
  delete the id type is 3, the mail is deleted on the server
  send   refused: the Palm names no server for outgoing mail

The client never confirms a fetch: a mail given to it is sent again at each Get Mail until the client names
its id in the bound or deletes it. state/<MAN>.mm.json keeps for each id the file in delivered/ and three
times in Unix seconds: "announced" (the notice was given to the base), "fetched" (first given to the Palm)
and "confirmed" (named or deleted by the Palm). The account is the MAN's (Elaine's
activation); of the client's own account data only the sender of a send is logged.

MultiMail sends only from an account that has an e-mail address (its account setting 11); without one it
shows "Cannot send message without SMTP server and email address" and sends nothing. The user sets it in
Options, Servers..., Server..., Outgoing Mail: Email Address (and Your Name); the gateway it sends to is
the one shown under More... (Wireless Email Gateway).

New mail notice: a TEXT MPAK to the Palm, the byte 2 (a MIME type follows), "rfc822/message" 0x00, then six
strings, each ending in 0x00, an empty one two bytes 0x00: message id, source, enterprise id (both for the
Business account only), from, subject (both encrypted for the Business account), date. About 40 s later the
Palm fetches that message and shows it in Reminders. It keeps at most 512 bytes after the MIME type and does
not check the length.
"""
import base64
import binascii
import contextlib
import functools
import hashlib
import logging
import os
import re
import time
from typing import NamedTuple
from urllib.parse import parse_qsl

import bizstore
import mail
import mailfile
import mailstore
import mobilereg
import ownmail
import settings

log = logging.getLogger('elaine')

HOST = 'mailgateway.glb.palm.net'
SEP_TOP, SEP_ACTION, SEP_MESSAGE, SEP_PART = '\x01', '\x02', '\x03', '\x04'
SEPARATORS = '\x00\x01\x02\x03\x04'
OK = 0
ERR_PROTOCOL = 1005           # "Email protocol error"
ERR_NO_RECIPIENT = 5001       # "No acceptable recipients"
ERR_NO_MESSAGE = 5003         # "Email protocol error"
ERR_NO_SERVER = 5004          # "Email Gateway cannot connect to mail server"
ERR_LOGIN = 5000              # "Error logging into server"
ACCOUNT_PALM, ACCOUNT_BUSINESS, ACCOUNT_POP3, ACCOUNT_IMAP = 1, 2, 3, 4
MESSAGE_TYPE_OWN = 1          # what an account with another provider reads
MESSAGE_TYPE_PALM = 2         # what a Palm.com account reads
MESSAGE_TYPE_BUSINESS = 3     # what the Business account reads
PART_MULTI, PART_PLAIN, PART_OTHER = 1, 2, 3
MULTI_MIXED = 1
ERR_SEND = 5002               # "SMTP error while sending email"
REFUSAL_CODES = {mail.REFUSED_RECIPIENT: ERR_NO_RECIPIENT, mail.REFUSED_SIZE: ERR_SEND}
ANSWER_MAX = 9500             # the client reads at most 10000 bytes
FIELD_MAX = 500               # characters of the sender, the copies and the subject in a fetch answer
NUMBERS_ROOM = 60             # bytes for the two message ids and the sizes of the text
CONFIRMED_KEPT = 20           # mails the Palm holds that stay in the state, for mbxmail.py status
REPEAT_S = 180                # the same mail from the Palm within this time is a repeat after a lost answer
FETCH_MAX_DEFAULT = 30
ACTION_KEY = re.compile(r'^(\d+)([nsdc])$')
BOUND_IDS = re.compile(r'(\d+);')
BOUND_ONLY = re.compile(r'2\x035\x041\x042\x04\d+\x04((?:\d+;)+)$')     # criteria 2: only these ids
BOUND_HAS = re.compile(r'\x035\x041\x041\x043\x04([^\x02\x03]*)')     # not these ids of the server
BOUND_AFTER = re.compile(r'\x032\x041\x04(\d+)\x043')
BOUND_UNREAD = re.compile(r'\x034\x041\x042')
BYTES_ASKED = re.compile(r'\x02TAPT\x03(\d+)')
MORE_REQUEST = re.compile(r'(\d)([^\x02]+)\x02(\d+)\x02(\d+)\x02(\d+)$')     # id type, id, part, start, bytes
BYTES_DEFAULT = 512           # of a Business text when the request names no number
BYTES_MAX = 8192              # of a text or an attachment in one answer
READING_S = 10                # after this time a fetch answer takes no further mail from the server
ID_ENTERPRISE = '2'           # id type of the id that the PC side gave the mail
STATE_PALM, STATE_BUSINESS = 'mm.json', 'business.json'
STATE_FILE = re.compile(r'^([0-9A-F]{6})\.mm\.json$')
REQUEST_FILE = re.compile(r'^([0-9A-F]{6})-(\d+)$')      # in announce/: MAN and message id
NOTICE_TYPE = b'\x02rfc822/message\0'
NOTICE_MAX = 512              # bytes after the MIME type
NOTICE_FIELD_MAX = 100        # characters of the sender and of the subject in a notice
NOTICE_DATE = '%b %d, %Y %H:%M:%S'
SEND_FIELDS = 6               # reply to, to, cc, bcc, subject, part
PART_TEXT_AT = 6              # in a plain part: type, total, retrieved, start, number, name, text
TEXT_ENCODING = 'latin-1'
PLAIN_FIELDS, OTHER_FIELDS = 7, 9      # of the parts of a mail from the Palm


class Account(NamedTuple):
    """The account data m of a request"""
    kind: int
    user: str = ''
    password: str = ''
    address: str = ''
    name: str = ''
    server: str = ''


def _clean(text):
    """A field: no separator bytes, LF line ends"""
    text = text.replace('\r\n', '\n').replace('\r', '\n')
    return ''.join(' ' if c in SEPARATORS else c for c in text)


def load(man, kind=STATE_PALM):
    """The state of a Palm: 'mails', {id: {'file', 'announced', 'fetched', 'confirmed'}} without the times of
    what has not happened, and 'sent', {hash: time} of the mails from it in the last REPEAT_S. The Business
    account has a state of its own; its files are those of bizstore.IN, and an entry also has the
    'enterprise_id' once the mail was read."""
    state = mailstore.load_json(mailstore.state_path(man, kind))
    return {'mails': {int(uid): entry for uid, entry in state.get('mails', {}).items()},
            'sent': state.get('sent', {})}


def _save(man, state):
    mails = state['mails']
    for uid in sorted(uid for uid in mails if 'confirmed' in mails[uid])[:-CONFIRMED_KEPT]:
        del mails[uid]
    mailstore.save_json(mailstore.state_path(man, STATE_PALM), state)


def _save_business(man, state):
    mailstore.save_json(mailstore.state_path(man, STATE_BUSINESS), state)


def _load_business(man):
    """The state of the Business account, with an id for each mail that came since"""
    state = load(man, STATE_BUSINESS)
    mails, names = state['mails'], bizstore.names(man, bizstore.IN)
    gone = [uid for uid, entry in mails.items() if entry['file'] not in names]
    for uid in gone:
        del mails[uid]
    known = {entry['file'] for entry in mails.values()}
    new = [name for name in names if name not in known]
    for name in new:
        mails[mailstore.next_message_id(man)] = {'file': name}
    if gone or new:
        _save_business(man, state)
    return state


def all_mails(man):
    """{id: entry} of both accounts; an id is used once"""
    return {**load(man)['mails'], **load(man, STATE_BUSINESS)['mails']}


def units():
    """The MANs of the Palms that use MultiMail"""
    return [int(m.group(1), 16) for m in map(STATE_FILE.match, os.listdir(mailstore.directory('state'))) if m]


def add_unit(man):
    """The Palm of this MAN uses MultiMail"""
    if not os.path.exists(mailstore.state_path(man, STATE_PALM)):
        _save(man, load(man))


def _notice_text(uid, path, *fields):
    """A notice from the source, enterprise id, sender and subject"""
    fields = [str(uid), *fields, mailstore.mail_date(path).strftime(NOTICE_DATE)]
    return NOTICE_TYPE + b''.join((field or '\0').encode(TEXT_ENCODING) + b'\0' for field in fields)


def _notice(uid, path):
    """The text of the new mail notice for a mail file"""
    values = dict(mailstore.read_mail(path))
    sender, subject = (_clean(values[tag])[:NOTICE_FIELD_MAX] for tag in 'fs')
    return _notice_text(uid, path, '', '', sender, subject)


def announce(man, name, send):
    """A notice for a file of the inbox: send(MAN, text) gives it to the base, then the mail has its id and is
    in delivered/. When send fails the mail stays in the inbox, also when the Palm wants no notices."""
    if not mobilereg.wanted(man, mobilereg.MAILBOX_PALM):
        return
    uid = mailstore.next_message_id(man)
    text = mailstore.usable(man, os.path.join(mailstore.inbox(man), name), functools.partial(_notice, uid))
    if text is None:
        return
    send(man, text)
    state = load(man)
    state['mails'][uid] = {'file': mailstore.deliver(man, name, uid), 'announced': int(time.time())}
    _save(man, state)
    log.info('  MultiMail: new mail notice to MAN %06X: %s id %d', man, name, uid)


def request_path(man, uid):
    """The file that asks for another notice of a mail (mbxmail.py announce); it is gone when that is done"""
    return os.path.join(mailstore.directory('announce'), '%06X-%d' % (man, uid))


def _business_waiting():
    """[(MAN, message id)] of the Business mails that need a notice"""
    return [(man, uid) for man in bizstore.mans() if mobilereg.wanted(man, mobilereg.MAILBOX_BUSINESS)
            for uid, entry in _load_business(man)['mails'].items()
            if not {'announced', 'fetched', 'confirmed'} & set(entry)]


def requests():
    """[(MAN, message id)] of the notices to send by id: those asked for and those of new Business mails"""
    found = map(REQUEST_FILE.match, os.listdir(mailstore.directory('announce')))
    asked = [(int(m.group(1), 16), int(m.group(2))) for m in found if m]
    return asked + [each for each in _business_waiting() if each not in asked]


def _business_notice(uid, path):
    """The notice for a Business mail. An encrypted text cannot be shortened: the subject, then the sender, is
    left out when the notice would be too long."""
    with open(path, 'rb') as stored:
        found = bizstore.parse(stored.read())
    for sender, subject in ((found.sender, found.subject), (found.sender, ''), ('', '')):
        text = _notice_text(uid, path, found.source, found.enterprise_id, sender, subject)
        if len(text) - len(NOTICE_TYPE) <= NOTICE_MAX:
            break
    return text


def _announce_business(man, uid, send):
    state = _load_business(man)
    entry = state['mails'].get(uid)
    if not entry:
        return
    path = bizstore.path(man, bizstore.IN, entry['file'])
    text = mailstore.usable(man, path, functools.partial(_business_notice, uid))
    if text is None:
        del state['mails'][uid]
    else:
        send(man, text)
        entry['announced'] = int(time.time())
        entry.pop('fetched', None)
        log.info('  MultiMail: new Business mail notice to MAN %06X: id %d', man, uid)
    _save_business(man, state)


def announce_again(man, uid, send):
    """A notice with the id the mail has: a Palm that holds the mail ignores it"""
    state = load(man)
    entry = state['mails'].get(uid)
    if entry:
        path = os.path.join(mailstore.delivered(man), entry['file'])
        text = mailstore.usable(man, path, functools.partial(_notice, uid))
        if text is None:
            del state['mails'][uid]
        else:
            send(man, text)
            entry['announced'] = int(time.time())
            entry.pop('fetched', None)
            log.info('  MultiMail: new mail notice again to MAN %06X: id %d', man, uid)
        _save(man, state)
    elif man in bizstore.mans():
        _announce_business(man, uid, send)
    with contextlib.suppress(FileNotFoundError):
        os.unlink(request_path(man, uid))


def _address(man):
    return '%s@%s' % (mailstore.user_name(man), settings.DOMAIN)


def _message(man, path):
    """One message of a fetch answer after its two ids. A text too long for an answer is cut and ends in
    '[<characters sent> of <all> characters]'."""
    values = dict(mailstore.read_mail(path))
    sender, copies, subject = (_clean(values.get(tag, ''))[:FIELD_MAX] for tag in 'fcs')
    head = SEP_MESSAGE.join(['', '1', sender, '', _address(man), copies,
                             str(mailstore.palm_seconds(mailstore.mail_date(path))), subject or ' ', ''])
    text = _clean(values['b'])
    room = ANSWER_MAX - NUMBERS_ROOM - len(head)
    if len(text) > room:
        mark = '\n[%d of %d characters]'
        cut = room - len(mark % (room, len(text)))
        text = text[:cut] + mark % (cut, len(text))
    size = str(len(text))
    return head + SEP_PART.join([str(PART_PLAIN), size, size, '0', '0', '', text, '0'])


class _Messages:
    """The messages of a fetch answer, at most a number of them and ANSWER_MAX bytes"""

    def __init__(self, most, message_type):
        self.most, self.message_type = most, message_type
        self.messages = []
        self.size = 0

    def append(self, message):
        """False when the message does not fit any more"""
        if len(self.messages) >= self.most or self.size + len(message) > ANSWER_MAX:
            return False
        self.messages.append(message)
        self.size += len(message) + 1
        return True

    def text(self):
        return SEP_ACTION.join([str(OK), str(self.message_type), str(len(self.messages))] + self.messages)


class _Answer(_Messages):
    """A fetch answer for the Palm.com account"""

    def __init__(self, man, state, most):
        super().__init__(most, MESSAGE_TYPE_PALM)
        self.man, self.state = man, state

    def add(self, uid, message):
        return self.append(SEP_MESSAGE.join([str(uid), str(uid)]) + message)

    def add_given(self, uid):
        """A mail of the state; one whose file cannot be read is dropped from it"""
        entry = self.state['mails'][uid]
        path = os.path.join(mailstore.delivered(self.man), entry['file'])
        message = mailstore.usable(self.man, path, functools.partial(_message, self.man))
        if message is None:
            del self.state['mails'][uid]
        elif self.add(uid, message):
            entry.setdefault('fetched', int(time.time()))
            log.info('  MultiMail: mail to the Palm: %s id %d', entry['file'], uid)
        else:
            return False
        return True


def _fetch_only(man, state, uids):
    """The mails with these ids"""
    found = _Answer(man, state, len(uids))
    for uid in uids:
        if uid in state['mails'] and not found.add_given(uid):
            break
    log.info('  MultiMail: asks for id %s only: %d found', ', '.join(map(str, uids)), len(found.messages))
    return found.text()


def _fetch_new(man, state, most, has):
    """At most this many mails the client does not have: those given before that are not in has, the ids it
    names, then those of the inbox"""
    for uid in has & set(state['mails']):
        state['mails'][uid].setdefault('confirmed', int(time.time()))
    found = _Answer(man, state, most)
    for uid in sorted(uid for uid, entry in state['mails'].items() if 'confirmed' not in entry):
        if not found.add_given(uid):
            return found.text()
    for name in sorted(os.listdir(mailstore.inbox(man))):
        path = os.path.join(mailstore.inbox(man), name)
        message = mailstore.usable(man, path, functools.partial(_message, man))
        if message is None:
            continue
        uid = mailstore.next_message_id(man)
        if not found.add(uid, message):
            break
        state['mails'][uid] = {'file': mailstore.deliver(man, name, uid), 'fetched': int(time.time())}
        log.info('  MultiMail: mail to the Palm: %s id %d', name, uid)
    return found.text()


def _fetch_request(value):
    """(at most this many, only these ids or None, the ids the client has) of a fetch"""
    fields = value.split(SEP_ACTION)
    bound = fields[1] if len(fields) > 1 else ''
    only = BOUND_ONLY.match(bound)
    if only:
        uids = [int(x) for x in BOUND_IDS.findall(only.group(1))]
        return len(uids), uids, set()
    try:
        most = max(1, int(fields[0]))
    except ValueError:
        most = FETCH_MAX_DEFAULT
    return most, None, {int(x) for x in BOUND_IDS.findall(bound)}


def _fetch(man, state, value):
    most, only, has = _fetch_request(value)
    if only is not None:
        return _fetch_only(man, state, only)
    return _fetch_new(man, state, most, has)


def _base64_text(field):
    try:
        return base64.b64decode(field, validate=True).decode(TEXT_ENCODING)
    except (binascii.Error, ValueError):
        return field


def _account(data):
    """The Account in the account data m; without a type the Palm.com account"""
    _, kind, *texts = [*data.split(SEP_TOP), ''][:len(Account._fields) + 1]
    return Account(int(kind) if kind.isdecimal() else ACCOUNT_PALM, *map(_base64_text, texts))


def _sender(account):
    """'name <address>' of an account"""
    return ('%s <%s>' % (account.name, account.address)) if account.name else '<%s>' % account.address


def _is_repeat(state, value):
    """Whether the Palm sent the same mail a short time ago; the older ones are forgotten"""
    now = int(time.time())
    state['sent'] = {key: at for key, at in state['sent'].items() if now - at < REPEAT_S}
    if _digest(value) in state['sent']:
        log.info('  MultiMail: the same mail from the Palm again: not stored twice')
        return True
    return False


def _digest(value):
    return hashlib.sha1(value.encode(TEXT_ENCODING)).hexdigest()


def _send(man, state, value):
    fields = value.split(SEP_ACTION)
    if len(fields) < SEND_FIELDS:
        return str(ERR_PROTOCOL)
    part = fields[5].split(SEP_PART)
    text = part[PART_TEXT_AT] if len(part) > PART_TEXT_AT else ''
    recipients = mailstore.recipients(';'.join(fields[1:4]))
    refused = mail.refusal(man, text, recipients)
    if refused:
        return str(REFUSAL_CODES[refused])
    if _is_repeat(state, value):
        return str(OK)
    values = {'t': fields[1], 'c': fields[2], 's': fields[4], 'b': text}
    values = {tag: value for tag, value in values.items() if value or tag != 'c'}
    mail.store(man, mailstore.next_message_id(man), values, recipients)
    state['sent'][_digest(value)] = int(time.time())
    return str(OK)


def _delete(_man, state, value):
    try:
        uid = int(value[1:])
    except ValueError:
        return str(ERR_PROTOCOL)
    if uid in state['mails']:
        state['mails'][uid].setdefault('confirmed', int(time.time()))
        log.info('  MultiMail: id %d deleted', uid)
    return str(OK)


ACTIONS = {'n': _fetch, 's': _send, 'd': _delete}


def _palm_action(man, _account_data, letter, value):
    state = load(man)
    data = ACTIONS[letter](man, state, value) if letter in ACTIONS else str(ERR_PROTOCOL)
    _save(man, state)
    return data


def _business_mail(man, entry):
    """The mail of an entry, or None: then its file is in failed/"""
    def make(path):
        with open(path, 'rb') as stored:
            return bizstore.parse(stored.read())
    found = mailstore.usable(man, bizstore.path(man, bizstore.IN, entry['file']), make)
    if found:
        entry['enterprise_id'] = found.enterprise_id
    return found


def _plain_part(text, first, start):
    """A plain part with the first bytes of a text; start is where the client asks for more"""
    return SEP_PART.join([str(PART_PLAIN), str(len(text)), str(len(first)), str(start), '0', '', first,
                          '1' if len(text) > len(first) else '0'])


def _bytes_asked(value):
    """How much of each text a fetch asks for"""
    asked = BYTES_ASKED.search(value)
    return min(int(asked.group(1)), BYTES_MAX) if asked else BYTES_DEFAULT


def _business_part(found, size):
    """The part of a Business mail with the first bytes of its text, the attachments without content"""
    text = found.text.decode(TEXT_ENCODING)
    plain = _plain_part(text, text[:size], 0)     # the client counts the start by itself
    if not found.attachments:
        return plain
    parts = [SEP_PART.join([str(PART_OTHER), each.kind, str(len(each.content)), '0', '0', str(number),
                            each.name, '', '7bit', '1']) for number, each in enumerate(found.attachments, 1)]
    head = [str(PART_MULTI), str(MULTI_MIXED), str(len(parts) + 1)]
    return SEP_PART.join([*head, plain, *parts, ''])


def _business_fetch(man, _account_data, state, value):
    most, only, has = _fetch_request(value)
    size = _bytes_asked(value)
    mails, messages = state['mails'], _Messages(most, MESSAGE_TYPE_BUSINESS)
    for uid in has & set(mails):
        mails[uid].setdefault('confirmed', int(time.time()))
    for uid in sorted(set(mails) - has if only is None else set(mails) & set(only)):
        found = _business_mail(man, mails[uid])
        if found is None:
            del mails[uid]
            continue
        date = mailstore.mail_date(bizstore.path(man, bizstore.IN, mails[uid]['file']))
        if not messages.append(SEP_MESSAGE.join(
                [str(uid), str(uid), found.enterprise_id, '1', '', '', '', '',
                 str(mailstore.palm_seconds(date)), '', _business_part(found, size)])):
            break
        mails[uid].setdefault('fetched', int(time.time()))
        log.info('  MultiMail: Business mail to the Palm: id %d', uid)
    return messages.text()


def _business_uids(state, id_type, name):
    """The ids of the mails that an id of the client means"""
    if id_type == ID_ENTERPRISE:
        return [uid for uid, entry in state['mails'].items() if entry.get('enterprise_id') == name]
    return [int(name)] if name.isdecimal() and int(name) in state['mails'] else []


def _more(content, start, size):
    end = start + min(size, BYTES_MAX)
    return SEP_ACTION.join([str(OK), content[start:end], '1' if end < len(content) else '0'])


def _business_more(man, _account_data, state, value):
    request = MORE_REQUEST.match(value)
    if not request:
        return str(ERR_PROTOCOL)
    uids = _business_uids(state, *request.group(1, 2))
    found = _business_mail(man, state['mails'][uids[0]]) if uids else None
    number, start, size = map(int, request.group(3, 4, 5))
    if not found or number > len(found.attachments):
        return str(ERR_NO_MESSAGE)
    content = found.attachments[number - 1].content if number else found.text
    log.info('  MultiMail: Business mail id %d part %d, from byte %d of %d', uids[0], number, start,
             len(content))
    return _more(content.decode(TEXT_ENCODING), start, size)


def _business_delete(man, _account_data, state, value):
    for uid in _business_uids(state, value[:1], value[1:]):
        bizstore.delete(man, bizstore.IN, state['mails'].pop(uid)['file'])
        log.info('  MultiMail: Business mail id %d deleted', uid)
    return str(OK)


def _sent_parts(part):
    """(text, attachments) of the part of a mail from the Palm; raises ValueError when it is not complete"""
    fields = part.split(SEP_PART)
    if fields[0] == str(PART_MULTI):
        count, fields = int(fields[2]), fields[3:]
    else:
        count = 1
    text, attachments = '', []
    for _ in range(count):
        if fields[0] == str(PART_PLAIN) and len(fields) >= PLAIN_FIELDS:
            text, fields = fields[PART_TEXT_AT], fields[PLAIN_FIELDS:] or ['']
        elif fields[0] == str(PART_OTHER) and len(fields) >= OTHER_FIELDS:
            _, kind, _, _, _, _, name, content, _ = fields[:OTHER_FIELDS]
            attachments.append(bizstore.Attachment(kind, name, content.encode(TEXT_ENCODING)))
            fields = fields[OTHER_FIELDS:] or ['']
        else:
            raise ValueError('a part of a mail from the Palm is not complete')
    return text.encode(TEXT_ENCODING), attachments


def _business_send(man, account, state, value):
    fields = value.split(SEP_ACTION)
    try:
        _, recipient, _, _, subject, part = fields[:SEND_FIELDS]
        text, attachments = _sent_parts(part)
    except (IndexError, ValueError):
        return str(ERR_PROTOCOL)
    if not subject.startswith(bizstore.CONTROL):
        log.info('  MultiMail: the Business account sends only control mails: refused')
        return str(ERR_NO_RECIPIENT)
    if not _is_repeat(state, value):
        name = bizstore.put(man, bizstore.OUT,
                            bizstore.compose(account.address, recipient, subject, text, attachments))
        state['sent'][_digest(value)] = int(time.time())
        log.info('  MultiMail: control mail for the PC side: %s', name)
    return str(OK)


BUSINESS_ACTIONS = {'n': _business_fetch, 's': _business_send, 'd': _business_delete, 'c': _business_more}


def _business_action(man, account, letter, value):
    state = _load_business(man)
    data = BUSINESS_ACTIONS[letter](man, account, state, value)
    _save_business(man, state)
    return data


def _own_text(message):
    return _clean(mailfile.palm_text(mailfile.body(message)).rstrip('\n')) or ' '


def _own_message(uid, content, size):
    """One message of a fetch answer for an account with another provider"""
    message = mailfile.parse(content)
    sender, to, copies, subject = (
        _clean(mailfile.palm_text(' '.join((mailfile.header(message, name) or '').split())))[:FIELD_MAX]
        for name in ('from', 'to', 'cc', 'subject'))
    head = SEP_MESSAGE.join([uid, '1', sender, '', to, copies, str(ownmail.palm_date(message) or ''),
                             subject or ' ', ''])
    text = _own_text(message)
    first = text[:min(size, ANSWER_MAX - NUMBERS_ROOM - len(head))]
    return head + _plain_part(text, first, len(first))


def _own_fetch(value, box):
    most, _, _ = _fetch_request(value)
    has, after = BOUND_HAS.search(value), BOUND_AFTER.search(value)
    known = ';' + has.group(1) if has else ''
    messages, end = _Messages(most, MESSAGE_TYPE_OWN), time.monotonic() + READING_S
    for uid in box.ids(int(after.group(1)) if after else None, bool(BOUND_UNREAD.search(value))):
        if ';%s;' % uid in known:
            continue
        content = box.get(uid)
        if content is None:
            continue
        if not messages.append(_own_message(uid, content, _bytes_asked(value))) or time.monotonic() > end:
            break
    log.info('  MultiMail: %d mails of the mail server to the Palm', len(messages.messages))
    return messages.text()


def _own_more(value, box):
    request = MORE_REQUEST.match(value)
    if not request:
        return str(ERR_PROTOCOL)
    content = box.get(request.group(2))
    if content is None or int(request.group(3)):
        return str(ERR_NO_MESSAGE)
    return _more(_own_text(mailfile.parse(content)), *map(int, request.group(4, 5)))


def _own_delete(value, box):
    box.delete(value[1:])
    return str(OK)


OWN_ACTIONS = {'n': _own_fetch, 'd': _own_delete, 'c': _own_more}
OWN_KINDS = {ACCOUNT_POP3: ownmail.POP3, ACCOUNT_IMAP: ownmail.IMAP}


def _own_actions(account, actions):
    """The answers to all actions of a request, with one connection to the mail server"""
    def work(box):
        return [OWN_ACTIONS[letter](value, box) for letter, value in actions]
    if any(letter == 's' for letter, _ in actions):
        log.info('  MultiMail: the Palm names no server for outgoing mail: refused')
        return [str(ERR_SEND)] * len(actions)
    try:
        return ownmail.use(OWN_KINDS[account.kind], account.server, account.user, account.password, work)
    except ownmail.LoginError:
        log.info('  MultiMail: mail server %s: login refused', account.server)
        return [str(ERR_LOGIN)] * len(actions)
    except ownmail.ServerError as error:
        log.info('  MultiMail: mail server %s: %s', account.server, error)
        return [str(ERR_NO_SERVER)] * len(actions)


def _no_action(_man, account, _letter, _value):
    log.info('  MultiMail: account type %d is not served', account.kind)
    return str(ERR_NO_SERVER)


ACCOUNT_ACTIONS = {ACCOUNT_PALM: _palm_action, ACCOUNT_BUSINESS: _business_action}


def _results(man, account, actions):
    if account.kind in OWN_KINDS:
        return _own_actions(account, actions)
    act = ACCOUNT_ACTIONS.get(account.kind, _no_action)
    return [act(man, account, letter, value) for letter, value in actions]


def answer(man, post):
    """The answer body (bytes) to the POST body post of MAN man"""
    form = parse_qsl((post or b'').decode(TEXT_ENCODING), keep_blank_values=True, encoding=TEXT_ENCODING)
    account = _account(dict(form).get('m', ''))
    actions = sorted((int(m.group(1)), m.group(2), value) for key, value in form
                     for m in [ACTION_KEY.match(key)] if m)
    log.info('  MultiMail gateway, MAN %06X, account type %d: %s', man, account.kind,
             ' '.join('%d%s' % (n, a) for n, a, _ in actions))
    if any(letter == 's' for _, letter, _ in actions):
        log.info('  MultiMail: mail from the Palm, sender %s', _sender(account))
    mailstore.note_request(man, 'MultiMail')
    out = [str(OK)]
    for data in _results(man, account, [(letter, value) for _, letter, value in actions]):
        out += [str(len(data)), data]
    return (SEP_TOP.join(out) + SEP_TOP).encode(TEXT_ENCODING)
