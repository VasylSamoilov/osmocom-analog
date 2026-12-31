"""The mail spool: inbox/<MAN>/ waiting for a Palm, delivered/<MAN>/ sent to it, sent/ from the Palms,
state/<MAN>.json and .msgid per Palm, and the accounts our activation made (activation.py)."""
import datetime
import email.utils
import hashlib
import json
import logging
import os
import time
from dataclasses import asdict, dataclass, field
from typing import List, NamedTuple

import activation
import settings

PALM_EPOCH = datetime.datetime(1904, 1, 1)
NO_SUBJECT = '(no subject)'
MAN_HEX_DIGITS = 6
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


def parse_mail_file(text):
    """'From: a\\nSubject: b\\n\\nbody' (headers optional) -> [(tag, value)] as iMessenger receives them"""
    header, _, body = text.partition('\n\n') if '\n\n' in text else ('', '', text)
    values = {'from': 'postmaster@' + settings.DOMAIN, 'subject': NO_SUBJECT}
    for line in header.splitlines():
        key, _, value = line.partition(':')
        if key.strip().lower() in ('from', 'subject', 'to', 'cc'):
            values[key.strip().lower()] = value.strip()
    fields = [('f', values['from']), ('s', values['subject'])]
    if 'to' in values:
        fields.append(('t', values['to']))
    if 'cc' in values:
        fields.append(('c', values['cc']))
    fields.append(('b', body.replace('\r\n', '\n').replace('\r', '\n').rstrip('\n') or ' '))
    return fields


def read_mail(path):
    with open(path, errors='replace') as mail:
        return parse_mail_file(mail.read())


def mail_date(path):
    """The mail's own date (local time): its Date header, else when the file arrived in the spool"""
    try:
        with open(path, errors='replace') as mail:
            header = mail.read().partition('\n\n')[0]
        for line in header.splitlines():
            if line.lower().startswith('date:'):
                date = email.utils.parsedate_to_datetime(line[len('date:'):].strip())
                return datetime.datetime.fromtimestamp(date.timestamp())
        return datetime.datetime.fromtimestamp(os.path.getmtime(path))
    except (OSError, TypeError, ValueError):
        return datetime.datetime.now()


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


class Pending(NamedTuple):
    """A mail sent to the Palm and not yet confirmed (stored as [id, name])"""
    message_id: int
    name: str                 # the file in delivered/


@dataclass
class DeliveryState:
    """Per Palm: the mails sent but not yet confirmed; the highest id of the last reply; hashes of the
    mails the Palm sent in the last request (acked in the last reply)"""
    pending: List[Pending] = field(default_factory=list)
    last_max: int = 0
    last_sends: List[str] = field(default_factory=list)


def _state_path(man):
    return os.path.join(directory('state'), '%06X.json' % man)


def load_state(man):
    try:
        with open(_state_path(man)) as stored:
            state = DeliveryState(**json.load(stored))
    except (OSError, ValueError):
        return DeliveryState()
    state.pending = [Pending(*entry) for entry in state.pending]
    return state


def save_state(man, state):
    with open(_state_path(man), 'w') as stored:
        json.dump(asdict(state), stored)


def accounts():
    return activation.load_accounts(settings.SPOOL)


def account_of(man):
    return next((a for a in accounts().values() if a.get('man') == man), None)


def local_man(address):
    """The MAN of one of our users for an address 'user', 'user@DOMAIN' or '<MAN>@DOMAIN', else None"""
    address = address.strip().strip('<>').lower()
    local, _, domain = address.partition('@')
    if domain and domain != settings.DOMAIN.lower():
        return None
    for account in accounts().values():
        if account.get('user', '').lower() == local:
            return account['man']
    try:
        return int(local, 16) if domain and len(local) == MAN_HEX_DIGITS else None
    except ValueError:
        return None


def mail_hash(cml_text):
    return hashlib.sha1(cml_text).hexdigest()
