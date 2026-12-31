"""Takes new mail from the POP3 or IMAP accounts of our users (internet.py) into their inboxes.

fetch/<user>.json in the spool remembers what was taken:
  POP3  "uidls": the ids taken; "skipped": those older than the first look took
  IMAP  "uidvalidity", "last_uid": mails with a higher UID are new; "keys": the Message-IDs taken, against
        which the mails are compared when the server has numbered them anew (another UIDVALIDITY)
Another account starts afresh. A mail is stored first, then remembered, then marked or deleted on the server:
an interruption can bring one mail twice, none is lost. fetch/<user>.last.json has the time and error of the
last look."""
import contextlib
import email.parser
import email.policy
import fcntl
import hashlib
import imaplib
import logging
import os
import poplib
import re
import time
import urllib.parse

import internet
import mailstore

KEYS_MAX = 20000
POP3_LINE_MAX = 1 << 20       # poplib gives up at lines over 2048 bytes, which mails do have
STEP_S = 5
OK = 'OK'
IMAP_PLAIN = re.compile(r'[^\s"\\(){}%*\]]+')
IMAP_UID = re.compile(rb'UID (\d+)')
IDENTITY = ('Date', 'From', 'To', 'Subject')    # of a mail without Message-ID

poplib._MAXLINE = POP3_LINE_MAX
log = logging.getLogger('elaine')


class FetchError(Exception):
    """The server does not do what is needed"""


def _path(man, kind):
    name = urllib.parse.quote(mailstore.user_name(man).lower(), safe='')
    return os.path.join(mailstore.directory('fetch'), '%s.%s' % (name, kind))


class _Box:
    """What was taken from an account, and the way of a mail into the inbox"""

    def __init__(self, man, account):
        self.man, self.account = man, account
        name = '%s://%s@%s/%s' % (account.kind, account.server.user, account.server.host.lower(),
                                  account.folder)
        self.state = mailstore.load_json(_path(man, 'json'))
        if self.state.get('account') != name:
            self.state = {'account': name}
        self.taken = 0

    def save(self):
        mailstore.save_json(_path(self.man, 'json'), self.state)

    def store(self, content):
        name = mailstore.put(self.man, content, 'fetch')
        self.taken += 1
        log.info('mail from the Internet for %s: %s', mailstore.user_name(self.man), name)

    def newest(self, numbers):
        """(older, newest): the mails of a first look, split by the setting "initial\""""
        split = max(0, len(numbers) - self.account.initial) if self.account.initial else 0
        return numbers[:split], numbers[split:]


def message_key(content):
    """The identity of a mail, the same from the whole mail and from its header"""
    header = email.parser.BytesHeaderParser(policy=email.policy.compat32).parsebytes(content)
    message_id = ' '.join(str(header.get('Message-ID', '')).split())
    if message_id:
        return message_id
    text = '\n'.join(' '.join(str(header.get(name, '')).split()) for name in IDENTITY)
    return hashlib.sha256(text.encode('utf-8', 'replace')).hexdigest()


def _pop3_connect(server):
    context = internet.tls_context(server)
    if server.security == internet.SSL:
        connection = poplib.POP3_SSL(server.host, server.port, timeout=internet.TIMEOUT_S, context=context)
    else:
        connection = poplib.POP3(server.host, server.port, timeout=internet.TIMEOUT_S)
    try:
        if server.security == internet.STARTTLS:
            connection.stls(context=context)
        connection.user(server.user)
        connection.pass_(server.password)
    except BaseException:
        with contextlib.suppress(OSError):
            connection.close()
        raise
    return connection


def _pop3_list(connection):
    """[(id, message number)], oldest first"""
    try:
        lines = connection.uidl()[1]
    except poplib.error_proto as error:
        raise FetchError('the server has no UIDL, new mail cannot be told from old: %s' % error) from None
    pairs = [line.decode('latin-1').split(None, 1) for line in lines]
    return sorted(((uid.strip(), int(number)) for number, uid in pairs), key=lambda pair: pair[1])


def _pop3(box):
    connection = _pop3_connect(box.account.server)
    try:
        listing = _pop3_list(connection)
        present = {uid for uid, _ in listing}
        first = 'uidls' not in box.state
        known = set(box.state.get('uidls', [])) & present
        skipped = {uid for uid, _ in box.newest(listing)[0]} if first else \
            set(box.state.get('skipped', [])) & present
        box.state.update(uidls=sorted(known), skipped=sorted(skipped))
        box.save()
        for uid, number in listing:
            if uid in skipped:
                continue
            if uid not in known:
                box.store(b'\r\n'.join(connection.retr(number)[1]) + b'\r\n')
                known.add(uid)
                box.state['uidls'] = sorted(known)
                box.save()
            if box.account.after == internet.DELETE:
                connection.dele(number)
        connection.quit()     # the server deletes only now
    finally:
        with contextlib.suppress(OSError):
            connection.close()


def _imap_connect(server):
    context = internet.tls_context(server)
    if server.security == internet.SSL:
        connection = imaplib.IMAP4_SSL(server.host, server.port, ssl_context=context,
                                       timeout=internet.TIMEOUT_S)
    else:
        connection = imaplib.IMAP4(server.host, server.port, timeout=internet.TIMEOUT_S)
    try:
        if server.security == internet.STARTTLS:
            connection.starttls(ssl_context=context)
        connection.login(server.user, server.password)
    except BaseException:
        with contextlib.suppress(OSError):
            connection.shutdown()
        raise
    return connection


def _imap_search(connection, *criteria):
    status, data = connection.uid('SEARCH', *criteria)
    if status != OK:
        raise FetchError('search failed: %s' % data)
    return sorted({int(uid) for part in data if part for uid in part.split()})


def _imap_get(connection, uids, what):
    """{UID: bytes}. The UID stands before the bytes or after them, in the next element."""
    status, data = connection.uid('FETCH', uids, '(%s)' % what)
    if status != OK:
        raise FetchError('fetch failed: %s' % data)
    found = {}
    for item, following in zip(data, data[1:] + [None], strict=True):
        if isinstance(item, tuple):
            after = following if isinstance(following, bytes) else b''
            uid = IMAP_UID.search(item[0]) or IMAP_UID.search(after)
            if uid:
                found[int(uid.group(1))] = item[1]
    return found


def _imap_open(connection, account):
    """Opens the folder, read-only when nothing is to change there; its UIDVALIDITY"""
    folder = account.folder
    if not IMAP_PLAIN.fullmatch(folder):
        folder = '"%s"' % folder.replace('\\', '\\\\').replace('"', '\\"')
    status, data = connection.select(folder, readonly=account.after == internet.KEEP)
    if status != OK:
        raise FetchError('cannot open the folder %s: %s' % (account.folder, data))
    validity = connection.response('UIDVALIDITY')[1]
    if not validity or not validity[0]:
        raise FetchError('the server gives no UIDVALIDITY')
    return int(validity[0])


def _imap_new(connection, box, validity):
    """The UIDs to take. For a folder not seen before, or numbered anew, "last_uid" is set below the first."""
    state = box.state
    if state.get('uidvalidity') == validity:
        last = state['last_uid']
        # 'n:*' always finds the last mail, also below n
        return [uid for uid in _imap_search(connection, 'UID', '%d:*' % (last + 1)) if uid > last]
    everything = _imap_search(connection, 'ALL')
    new = box.newest(everything)[1]
    known = set(state.setdefault('keys', []))
    if known and new:
        headers = _imap_get(connection, '%d:*' % new[0], 'BODY.PEEK[HEADER]')
        new = [uid for uid in new if uid not in headers or message_key(headers[uid]) not in known]
    state.update(uidvalidity=validity, last_uid=new[0] - 1 if new else max(everything, default=0))
    box.save()
    return new


def _imap_take(connection, box, uid):
    """One mail; whether it is to be deleted on the server"""
    content = _imap_get(connection, str(uid), 'BODY.PEEK[]').get(uid)
    if content is None:
        return False          # deleted since the search
    key = message_key(content)
    new = key not in box.state['keys']
    if new:
        box.store(content)
        box.state['keys'] = (box.state['keys'] + [key])[-KEYS_MAX:]
    box.state['last_uid'] = uid
    box.save()
    flag = {internet.SEEN: r'(\Seen)', internet.DELETE: r'(\Deleted)'}.get(box.account.after)
    if new and flag:
        connection.uid('STORE', str(uid), '+FLAGS.SILENT', flag)
    return new and box.account.after == internet.DELETE


def _imap(box):
    connection = _imap_connect(box.account.server)
    try:
        new = _imap_new(connection, box, _imap_open(connection, box.account))
        if any([_imap_take(connection, box, uid) for uid in new]):
            connection.expunge()
        connection.logout()
    finally:
        with contextlib.suppress(OSError):
            connection.shutdown()


@contextlib.contextmanager
def _locked(man):
    """One look at an account at a time, also with mbxmail.py beside Elaine"""
    with open(_path(man, 'lock'), 'w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise FetchError('another look at this account is still going on') from None
        yield


def fetch(man, account):
    """Takes the new mails of one account; their number. Raises FetchError, OSError or an error of imaplib or
    poplib."""
    box = _Box(man, account)
    with _locked(man):
        {'imap': _imap, 'pop3': _pop3}[account.kind](box)
    return box.taken


def error_text(error):
    """An error of a mail server as one line"""
    of_library = isinstance(error, (imaplib.IMAP4.error, poplib.error_proto)) and error.args
    text = error.args[0] if of_library else error
    text = text.decode('utf-8', 'replace') if isinstance(text, bytes) else str(text)
    return ' '.join(text.split()) or type(error).__name__


def try_fetch(man):
    """fetch() for a Palm, the outcome kept for mbxmail.py: (mails taken, error text), (0, None) for a Palm
    without an account to look at"""
    taken, failure = 0, ''
    try:
        account = internet.fetch_account(man)
        if account is None:
            return 0, None
        taken = fetch(man, account)
    except Exception as error:  # noqa: BLE001 one account must not stop the others
        failure = error_text(error)
    before = last_look(man).get('error', '')
    mailstore.save_json(_path(man, 'last.json'), {'time': int(time.time()), 'error': failure})
    if failure != before:
        log.info('mail account of %s: %s', mailstore.user_name(man), failure or 'works again')
    return taken, failure


def last_look(man):
    """{'time', 'error'} of the last look at a Palm's account, or {}"""
    return mailstore.load_json(_path(man, 'last.json'))


class Poller:
    """Looks at each account when its interval has passed"""

    def __init__(self):
        self.next = {}

    def step(self):
        for man in mailstore.palms():
            now = time.monotonic()
            if self.next.get(man, now) > now:
                continue
            try:
                account = internet.fetch_account(man)
                interval = account.interval if account else STEP_S
            except internet.ConfigError:
                interval = internet.INTERVAL_S
            self.next[man] = now + interval
            try_fetch(man)
