"""Takes new mail from the POP3 or IMAP accounts of our users (internet.py) into their inboxes.

fetch/<user>.json in the spool remembers what was taken:
  POP3  "uidls": the ids taken; "skipped": those older than the first look took
  IMAP  "uidvalidity", "last_uid": mails with a higher UID are new; "keys": the Message-IDs taken, against
        which the mails are compared when the server has numbered them anew (another UIDVALIDITY); "marks":
        UIDs of mails taken that are still to be marked or deleted on the server
  both  "first", "looked": the times of the first and the last complete look; "trouble": [id, looks] of a mail
        that the server does not give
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
import mailfile
import mailstore
import settings

KEYS_MAX = 20000
POP3_HUNG_UP = 'EOF'          # in the error of poplib when the connection has ended
POP3_LINE_MAX = 1 << 20       # poplib gives up at lines over 2048 bytes, which mails do have
STEP_S = 5
TROUBLE_LOOKS = 3             # a mail the server does not give is left out after so many looks
UIDS_MAX = 200                # in one IMAP command
LATE_MAIL_S = 3 * 24 * 3600   # a mail comes at most this long after it was sent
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

    def in_trouble(self, uid, error):
        """The server did not give a mail. Raises the error, for the next look to try again, until the mail is
        left out: then the user is told."""
        last, looks = self.state.get('trouble', [None, 0])
        looks = looks + 1 if last == uid else 1
        self.state['trouble'] = [uid, looks]
        self.save()
        if looks < TROUBLE_LOOKS:
            raise error
        text = 'The mail server does not give one of your mails. It stays there.\n\n' + error_text(error)
        headers = [('From', 'postmaster@' + settings.DOMAIN), ('Subject', 'A mail could not be fetched')]
        mailstore.put(self.man, mailfile.compose(headers, text), 'report')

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
                try:
                    box.store(b'\r\n'.join(connection.retr(number)[1]) + b'\r\n')
                except poplib.error_proto as error:
                    if POP3_HUNG_UP in error_text(error):
                        raise
                    box.in_trouble(uid, error)
                    skipped.add(uid)
                    box.state['skipped'] = sorted(skipped)
                    box.save()
                    continue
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
    """{UID: bytes} for a list of UIDs. The UID stands before the bytes or after them, in the next element."""
    status, data = connection.uid('FETCH', ','.join(map(str, uids)), '(%s)' % what)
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


def _imap_unknown(connection, box, uids):
    """Those of the UIDs whose mails were not taken, as far as their headers tell"""
    known, unknown = set(box.state['keys']), []
    for start in range(0, len(uids), UIDS_MAX):
        part = uids[start:start + UIDS_MAX]
        headers = _imap_get(connection, part, 'BODY.PEEK[HEADER]')
        unknown += [uid for uid in part if uid not in headers or message_key(headers[uid]) not in known]
    return unknown


def _imap_new(connection, box, validity):
    """The UIDs to take. For a folder not seen before, or numbered anew, "last_uid" is set below the first."""
    state = box.state
    if state.get('uidvalidity') == validity:
        last = state['last_uid']
        # 'n:*' always finds the last mail, also below n
        return [uid for uid in _imap_search(connection, 'UID', '%d:*' % (last + 1)) if uid > last]
    everything = _imap_search(connection, 'ALL')
    if 'looked' in state:
        # by the date in the mail: the server's own dates may be new as well
        since = time.gmtime(max(state['first'], state['looked'] - LATE_MAIL_S))
        new = _imap_unknown(connection, box, _imap_search(connection, 'SENTSINCE',
                                                          time.strftime('%d-%b-%Y', since)))
    else:
        new = box.newest(everything)[1]
    state.setdefault('keys', [])
    state.update(uidvalidity=validity, last_uid=new[0] - 1 if new else max(everything, default=0), marks=[])
    box.save()
    return new


def _imap_take(connection, box, uid):
    """One mail; one with the Message-ID of a mail taken before is a copy of it"""
    state = box.state
    try:
        content = _imap_get(connection, [uid], 'BODY.PEEK[]').get(uid)
    except imaplib.IMAP4.abort:
        raise                 # the connection is gone, that is not the mail's fault
    except (FetchError, imaplib.IMAP4.error) as error:
        box.in_trouble(uid, error)
        state['last_uid'] = uid
        box.save()
        return
    if content is None:
        return                # deleted since the search
    key = message_key(content)
    if key not in state['keys']:
        box.store(content)
        state['keys'] = (state['keys'] + [key])[-KEYS_MAX:]
    state['last_uid'] = uid
    if box.account.after != internet.KEEP:
        state['marks'].append(uid)
    box.save()


def _imap_mark(connection, box):
    """Marks the mails taken as seen, or deletes them. Without UIDPLUS they are only marked as deleted:
    EXPUNGE alone would also remove what another mail program has marked."""
    deletes = box.account.after == internet.DELETE
    uidplus = deletes and b'UIDPLUS' in b' '.join(connection.capability()[1]).upper().split()
    flag = r'(\Deleted)' if deletes else r'(\Seen)'
    while box.state['marks'] and box.account.after != internet.KEEP:
        uids = ','.join(map(str, box.state['marks'][:UIDS_MAX]))
        status, data = connection.uid('STORE', uids, '+FLAGS.SILENT', flag)
        if status == OK and uidplus:
            status, data = connection.uid('EXPUNGE', uids)
        if status != OK:
            raise FetchError('the mails taken cannot be marked: %s' % data)
        box.state['marks'] = box.state['marks'][UIDS_MAX:]
        box.save()


def _imap(box):
    connection = _imap_connect(box.account.server)
    try:
        for uid in _imap_new(connection, box, _imap_open(connection, box.account)):
            _imap_take(connection, box, uid)
        _imap_mark(connection, box)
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
    with _locked(man):
        box = _Box(man, account)
        {'imap': _imap, 'pop3': _pop3}[account.kind](box)
        box.state['looked'] = int(time.time())
        box.state.setdefault('first', box.state['looked'])
        box.save()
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
