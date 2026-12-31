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
strings, each ending in 0x00, an empty one two bytes 0x00: message id, source, key (enterprise mail only),
from, subject, date. About 40 s later the Palm fetches that message and shows it in Reminders. It keeps at
most 512 bytes after the MIME type and does not check the length.
"""
import base64
import binascii
import functools
import hashlib
import logging
import os
import re
import time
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
STATE_FILE = re.compile(r'^([0-9A-F]{6})\.mm\.json$')
REQUEST_FILE = re.compile(r'^([0-9A-F]{6})-(\d+)$')      # in announce/: MAN and message id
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
    return mailstore.state_path(man, 'mm.json')


def load(man):
    """The state of a Palm: 'mails', {id: {'file', 'announced', 'fetched', 'confirmed'}} without the times of
    what has not happened, and 'sent', {hash: time} of the mails from it in the last REPEAT_S"""
    state = mailstore.load_json(_state_path(man))
    return {'mails': {int(uid): entry for uid, entry in state.get('mails', {}).items()},
            'sent': state.get('sent', {})}


def _save(man, state):
    mails = state['mails']
    for uid in sorted(uid for uid in mails if 'confirmed' in mails[uid])[:-CONFIRMED_KEPT]:
        del mails[uid]
    mailstore.save_json(_state_path(man), state)


def units():
    """The MANs of the Palms that use MultiMail"""
    return [int(m.group(1), 16) for m in map(STATE_FILE.match, os.listdir(mailstore.directory('state'))) if m]


def add_unit(man):
    """The Palm of this MAN uses MultiMail"""
    if not os.path.exists(_state_path(man)):
        _save(man, load(man))


def _notice(uid, path):
    """The text of the new mail notice for a mail file"""
    values = dict(mailstore.read_mail(path))
    sender, subject = (_clean(values[tag])[:NOTICE_FIELD_MAX] for tag in 'fs')
    fields = [str(uid), '', '', sender, subject, mailstore.mail_date(path).strftime(NOTICE_DATE)]
    return NOTICE_TYPE + b''.join((field or '\0').encode(TEXT_ENCODING) + b'\0' for field in fields)


def announce(man, name, send):
    """A notice for a file of the inbox: send(MAN, text) gives it to the base, then the mail has its id and is
    in delivered/. When send fails the mail stays in the inbox."""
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


def requests():
    """[(MAN, message id)] of the notices asked for"""
    found = map(REQUEST_FILE.match, os.listdir(mailstore.directory('announce')))
    return [(int(m.group(1), 16), int(m.group(2))) for m in found if m]


def announce_again(man, uid, send):
    """Another notice with the id the mail has: a Palm that holds the mail ignores it"""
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


class _Answer:
    """The messages of a fetch answer, at most a number of them and ANSWER_MAX bytes"""

    def __init__(self, man, state, most):
        self.man, self.state, self.most = man, state, most
        self.messages = []
        self.size = 0

    def add(self, uid, message):
        """False when the message does not fit any more"""
        text = SEP_MESSAGE.join([str(uid), str(uid)]) + message
        if len(self.messages) >= self.most or self.size + len(text) > ANSWER_MAX:
            return False
        self.messages.append(text)
        self.size += len(text) + 1
        return True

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

    def text(self):
        return SEP_ACTION.join([str(OK), str(MESSAGE_TYPE_PALM), str(len(self.messages))] + self.messages)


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


def _fetch(man, state, value):
    fields = value.split(SEP_ACTION)
    bound = fields[1] if len(fields) > 1 else ''
    only = BOUND_ONLY.match(bound)
    if only:
        return _fetch_only(man, state, [int(x) for x in BOUND_IDS.findall(only.group(1))])
    try:
        most = max(1, int(fields[0]))
    except ValueError:
        most = FETCH_MAX_DEFAULT
    return _fetch_new(man, state, most, {int(x) for x in BOUND_IDS.findall(bound)})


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
    digest, now = hashlib.sha1(value.encode(TEXT_ENCODING)).hexdigest(), int(time.time())
    state['sent'] = {key: at for key, at in state['sent'].items() if now - at < REPEAT_S}
    if digest in state['sent']:
        log.info('  MultiMail: the same mail from the Palm again: not stored twice')
        return str(OK)
    values = {'t': fields[1], 'c': fields[2], 's': fields[4], 'b': text}
    values = {tag: value for tag, value in values.items() if value or tag != 'c'}
    mail.store(man, mailstore.next_message_id(man), values, recipients)
    state['sent'][digest] = now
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


def answer(man, post):
    """The answer body (bytes) to the POST body post of MAN man"""
    form = parse_qsl((post or b'').decode(TEXT_ENCODING), keep_blank_values=True, encoding=TEXT_ENCODING)
    actions = sorted((int(m.group(1)), m.group(2), value) for key, value in form
                     for m in [ACTION_KEY.match(key)] if m)
    log.info('  MultiMail gateway, MAN %06X: %s', man, ' '.join('%d%s' % (n, a) for n, a, _ in actions))
    if any(letter == 's' for _, letter, _ in actions):
        log.info('  MultiMail: mail from the Palm, sender %s', _sender(dict(form).get('m', '')))
    mailstore.note_request(man, 'MultiMail')
    out = [str(OK)]
    for _, letter, value in actions:
        state = load(man)
        data = ACTIONS[letter](man, state, value) if letter in ACTIONS else str(ERR_PROTOCOL)
        _save(man, state)
        out += [str(len(data)), data]
    return (SEP_TOP.join(out) + SEP_TOP).encode(TEXT_ENCODING)
