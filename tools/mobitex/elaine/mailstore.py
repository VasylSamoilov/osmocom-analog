"""The mail spool: inbox/<MAN>/ waiting for a Palm, delivered/<MAN>/ sent to it, failed/<MAN>/ mails that
could not be read, sent/ from the Palms, outbound/ on the way to the Internet (internet.py), fetch/
what was taken from there (mailfetch.py), state/<MAN>.json, .last.json and .msgid per Palm, announce/ requests
of mbxmail.py, and the accounts our activation made (activation.py). Times are Unix seconds."""
import datetime
import email.utils
import hashlib
import json
import logging
import os
import re
import threading
import time
from dataclasses import asdict, dataclass, field
from typing import List, NamedTuple

import activation
import mailfile
import settings

PALM_EPOCH = datetime.datetime(1904, 1, 1)
PALM_SECONDS_END = 2 ** 32    # the Palm's clock has 32 bits
NO_SUBJECT = '(no subject)'
FIELDS = (('f', 'from'), ('s', 'subject'), ('t', 'to'), ('c', 'cc'))      # iMessenger's tag, mail header
MAN_DIGITS = re.compile('[0-9a-f]{6}')
STATE_FILE = re.compile(r'([0-9A-F]{6})\.')
DELIVERED_NAME = re.compile(r'(\d+)-')
FIELD_MAX = 500               # characters of a header for the Palm
SETTLE_S = 1.0                # a mail file unchanged for this long is complete

log = logging.getLogger('elaine')


def directory(*parts):
    path = os.path.join(settings.SPOOL, *parts)
    os.makedirs(path, exist_ok=True)
    return path


def inbox(man):
    return directory('inbox', '%06X' % man)


def settled(man):
    """The inbox files of this MAN, oldest name first, without those still being written"""
    newest = time.time() - SETTLE_S
    return [e.name for e in sorted(os.scandir(inbox(man)), key=lambda e: e.name)
            if e.is_file() and e.stat().st_mtime <= newest]


def delivered(man):
    return directory('delivered', '%06X' % man)


def delivered_name(name, message_id):
    """The name of an inbox file in delivered/, different for each mail"""
    return '%d-%s' % (message_id, name)


def deliver(man, name, message_id):
    """Moves an inbox file to delivered/; its name there"""
    given = delivered_name(name, message_id)
    os.replace(os.path.join(inbox(man), name), os.path.join(delivered(man), given))
    return given


def _store(folder, content, origin):
    """A new file with the time and origin in its name, complete from the moment it is there; its name"""
    temporary = os.path.join(directory('tmp'), '%d-%d.txt' % (os.getpid(), threading.get_ident()))
    with open(temporary, 'wb') as mail:
        mail.write(content)
    stamp, number = time.strftime('%Y%m%d-%H%M%S-') + origin, 1
    while True:
        name = '%s-%02d.txt' % (stamp, number)
        try:
            os.link(temporary, os.path.join(folder, name))
            break
        except FileExistsError:
            number += 1
    os.unlink(temporary)
    return name


def put(man, content, origin):
    """A mail (bytes) into the inbox of this MAN; origin, a word for its source, goes into its name"""
    return _store(inbox(man), content, origin)


def put_sent(content, origin):
    """A mail (bytes) from a Palm into sent/; the file's name"""
    return _store(directory('sent'), content, origin)


def put_outbound(content, origin):
    """A mail (bytes) for the Internet into outbound/; the file's name"""
    return _store(directory('outbound'), content, origin)


def usable(man, path, make):
    """make(path) for a mail file, or None when that fails: the file, if any, goes to failed/<MAN>/"""
    try:
        return make(path)
    except Exception as error:  # noqa: BLE001 whatever is wrong with one mail must not stop the others
        log.info('  mail %s left out: %s: %s', os.path.basename(path), type(error).__name__, error)
    if os.path.lexists(path):
        os.replace(path, os.path.join(directory('failed', '%06X' % man),
                                      time.strftime('%Y%m%d-%H%M%S-') + os.path.basename(path)))
    return None


def _message(path):
    with open(path, 'rb') as mail:
        return mailfile.parse(mail.read())


def _reply_to(message, sender):
    """The Reply-To addresses of a mail, or [] when replies go to the sender anyway"""
    text = mailfile.header(message, 'reply-to')
    addresses = recipients(text) if text else []
    return addresses if addresses != recipients(sender) else []


def read_mail(path):
    """A mail file as [(tag, value)], as iMessenger receives them, in the Palm's characters (palm_text)"""
    message = _message(path)
    values = {'from': 'postmaster@' + settings.DOMAIN, 'subject': NO_SUBJECT}
    for _, name in FIELDS:
        value = mailfile.header(message, name)
        if value is not None:
            values[name] = ' '.join(value.split())[:FIELD_MAX]
    fields = [(tag, mailfile.palm_text(values[name])) for tag, name in FIELDS if name in values]
    reply_to = _reply_to(message, values['from'])
    if reply_to:
        fields.append(('r', mailfile.palm_text(', '.join(reply_to)[:FIELD_MAX])))
    return fields + [('b', mailfile.palm_text(mailfile.body(message)).rstrip('\n') or ' ')]


def mail_date(path):
    """The mail's own date (local time): its Date header, else when the file arrived in the spool"""
    try:
        date = email.utils.parsedate_to_datetime(mailfile.header(_message(path), 'date') or '')
        local = datetime.datetime.fromtimestamp(date.timestamp())
        if 0 <= palm_seconds(local) < PALM_SECONDS_END:
            return local
    except (OSError, OverflowError, TypeError, ValueError):
        pass
    return datetime.datetime.fromtimestamp(os.path.getmtime(path))


def palm_seconds(date):
    """A local time as the Palm counts it: seconds since 1904"""
    return int((date - PALM_EPOCH).total_seconds())


def next_message_id(man):
    path = os.path.join(directory('state'), '%06X.msgid' % man)
    number = 1
    if os.path.exists(path):
        with open(path) as last:
            number = int(last.read()) + 1
    with open(path, 'w') as last:
        last.write(str(number))
    return number


def state_path(man, kind):
    return os.path.join(directory('state'), '%06X.%s' % (man, kind))


def save_json(path, data):
    """Written whole: mbxmail.py may read it at any time"""
    with open(path + '.new', 'w') as stored:
        json.dump(data, stored)
    os.replace(path + '.new', path)


def load_json(path):
    """A state file's dictionary, empty without a usable file"""
    try:
        with open(path) as stored:
            data = json.load(stored)
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def note_request(man, program):
    """The Palm asked for mail now, with this mail program"""
    save_json(state_path(man, 'last.json'), {'program': program, 'time': int(time.time())})


def last_request(man):
    """{'program', 'time'} of note_request, or {}"""
    return load_json(state_path(man, 'last.json'))


class Pending(NamedTuple):
    """A mail sent to the Palm and not yet confirmed (stored as [id, name])"""
    message_id: int
    name: str                 # the file in delivered/


@dataclass
class DeliveryState:
    """Per Palm: the mails sent but not yet confirmed; the highest id of the last reply; hashes of the
    mails the Palm sent in the last request (acked in the last reply); the mails of the time the user chose
    in the out of sync dialog that are still to be sent again"""
    pending: List[Pending] = field(default_factory=list)
    last_max: int = 0
    last_sends: List[str] = field(default_factory=list)
    again: List[Pending] = field(default_factory=list)


def load_state(man):
    try:
        with open(state_path(man, 'json')) as stored:
            state = DeliveryState(**json.load(stored))
    except (OSError, ValueError):
        return DeliveryState()
    state.pending = [Pending(*entry) for entry in state.pending]
    state.again = [Pending(*entry) for entry in state.again]
    return state


def delivered_since(man, moment):
    """A Pending for each mail in delivered/ that arrived in the spool at this time or later"""
    recent = [entry.name for entry in os.scandir(delivered(man)) if entry.stat().st_mtime >= moment]
    found = map(DELIVERED_NAME.match, recent)
    return sorted(Pending(int(m.group(1)), m.string) for m in found if m)


def save_state(man, state):
    save_json(state_path(man, 'json'), asdict(state))


def accounts():
    return activation.load_accounts(settings.SPOOL)


def account_of(man):
    return next((a for a in accounts().values() if a.get('man') == man), None)


def palms():
    """The MANs of the Palms known here: those with an account and those that have asked for mail"""
    states = map(STATE_FILE.match, os.listdir(directory('state')))
    return {a['man'] for a in accounts().values()} | {int(m.group(1), 16) for m in states if m}


def user_name(man):
    """The user name of a Palm, its MAN without an account"""
    account = account_of(man)
    return account['user'] if account else '%06X' % man


def local_man(address):
    """The MAN of one of our Palms for a user name or a MAN, alone or with @DOMAIN, else None"""
    local, _, domain = address.strip().strip('<>').lower().partition('@')
    if domain and domain != settings.DOMAIN.lower():
        return None
    for account in accounts().values():
        if account.get('user', '').lower() == local:
            return account['man']
    man = int(local, 16) if MAN_DIGITS.fullmatch(local) else None
    return man if man in palms() else None


def recipients(text):
    """The addresses in a list separated by commas, semicolons or lines, without the names beside them"""
    parts = re.split('[;,\r\n]', re.sub('"[^"]*"', '', text))
    found = [(re.search('<([^>]*)>', part) or [None, part])[1].strip() for part in parts]
    return [address for address in found if address]


def mail_hash(cml_text):
    return hashlib.sha1(cml_text).hexdigest()


def contents(fields):
    """A mail's fields for the end of a log line, only with ELAINE_DEBUG"""
    return '  %s' % fields if settings.DEBUG else ''
