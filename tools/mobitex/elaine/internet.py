"""Internet mail of our users, each through a mail account of its own: sent by SMTP from the queue outbound/
of the spool, received by POP3 or IMAP (mailfetch.py). The accounts are in the JSON file ELAINE_MAIL_ACCOUNTS,
by user name or MAN:

  {"user1": {"email": "user1@example.org",
             "smtp":  {"host": "smtp.example.org", "user": "user1@example.org", "password": "..."},
             "fetch": {"protocol": "imaps", "host": "imap.example.org", "user": "user1@example.org",
                       "password": "..."}}}

smtp:  port (default 587, 465 for ssl), security starttls (default), ssl or none, verify_tls (default true).
fetch: protocol imaps, imap, pop3s or pop3; security ssl (default of imaps and pop3s), starttls (default of
       the others) or none; port; verify_tls; folder (IMAP, default INBOX); interval, seconds between looks
       (default 300); after: keep (default), seen or delete, what happens on the server to a mail that was
       taken; initial: how many of the newest mails the first look takes (default 5, 0 for all).
With starttls a server that does not offer it gets no password. The file is read again at each use."""
import contextlib
import email.message
import email.policy
import email.utils
import json
import logging
import os
import re
import smtplib
import ssl
import threading
import time
from typing import NamedTuple

import mailfile
import mailstore
import settings

SSL, STARTTLS, NONE = 'ssl', 'starttls', 'none'
SMTP_PORTS = {SSL: 465, STARTTLS: 587, NONE: 587}
FETCH_PORTS = {('imap', True): 993, ('imap', False): 143, ('pop3', True): 995, ('pop3', False): 110}
PROTOCOLS = ('imaps', 'imap', 'pop3s', 'pop3')
KEEP, SEEN, DELETE = 'keep', 'seen', 'delete'
INTERVAL_S, INTERVAL_MIN_S = 300, 10
INITIAL = 5                   # each mail takes about a minute on the radio channel
TIMEOUT_S = 60                # of a connection to a mail server
QUEUE_STEP_S = 5
RETRY_S = 900
TRIES_MAX = 96                # one day
SMTP_PERMANENT = 500          # reply codes from here on: trying again does not help
SMTP_LOGIN = (530, 534, 535)  # except these: the login failed, the account can be corrected
SMTP_NOT_SENT = (451, 'not sent, another recipient was refused')
OTHERS_MAY_READ = 0o077
ADDRESS = re.compile(r"[\w.!#$%&'*+/=?^`{|}~-]+@[A-Za-z0-9-]+(\.[A-Za-z0-9-]+)+", re.ASCII)
MAIL_POLICY = email.policy.SMTP.clone(cte_type='7bit')
META = '.json'

log = logging.getLogger('elaine')
unsaved = {}                  # {name: data} of the mails in outbound/ whose new state could not be written


class ConfigError(Exception):
    """Something in ELAINE_MAIL_ACCOUNTS cannot be used"""


class Server(NamedTuple):
    """How to reach a mail server and log in"""
    host: str
    port: int
    security: str
    user: str
    password: str
    verify_tls: bool


class Fetch(NamedTuple):
    """The "fetch" entry of a user"""
    kind: str                 # 'imap' or 'pop3'
    server: Server
    folder: str
    interval: int
    after: str
    initial: int


def _choice(entry, name, values, default):
    value = str(entry.get(name) or default).lower()
    if value not in values:
        raise ConfigError('"%s" must be one of %s' % (name, ', '.join(values)))
    return value


def _number(entry, name, default, least):
    try:
        value = int(entry.get(name, default))
    except (TypeError, ValueError):
        value = least - 1
    if value < least:
        raise ConfigError('"%s" must be a number, at least %d' % (name, least))
    return value


def _server(entry, security, port):
    if not isinstance(entry.get('host'), str) or not entry['host']:
        raise ConfigError('"host" is missing')
    return Server(entry['host'], _number(entry, 'port', port, 1), security, str(entry.get('user', '')),
                  str(entry.get('password', '')), entry.get('verify_tls', True) is not False)


def accounts():
    """{user name or MAN in lower case: its entry}, empty without ELAINE_MAIL_ACCOUNTS"""
    if not settings.MAIL_ACCOUNTS:
        return {}
    try:
        with open(settings.MAIL_ACCOUNTS, encoding='utf-8') as stored:
            entries = json.load(stored)
    except (OSError, ValueError) as error:
        raise ConfigError('%s: %s' % (settings.MAIL_ACCOUNTS, error)) from None
    if not isinstance(entries, dict) or not all(isinstance(e, dict) for e in entries.values()):
        raise ConfigError('%s: not in the form {"user": {...}}' % settings.MAIL_ACCOUNTS)
    return {name.lower(): entry for name, entry in entries.items()}


def _section(man, name):
    """(a Palm's entry, its part "smtp" or "fetch" or None)"""
    entries = accounts()
    entry = entries.get(mailstore.user_name(man).lower(), entries.get('%06x' % man, {}))
    section = entry.get(name)
    if section is not None and not isinstance(section, dict):
        raise ConfigError('"%s" must be an object' % name)
    return entry, section


def smtp_account(man):
    """(Server, e-mail address) a Palm sends with, None without one"""
    entry, section = _section(man, 'smtp')
    if section is None:
        return None
    security = _choice(section, 'security', tuple(SMTP_PORTS), STARTTLS)
    server = _server(section, security, SMTP_PORTS[security])
    address = str(entry.get('email') or server.user)
    if not ADDRESS.fullmatch(address):
        raise ConfigError('"email" is missing or not an address')
    return server, address


def fetch_account(man):
    """The Fetch of a Palm, None without one"""
    section = _section(man, 'fetch')[1]
    if section is None:
        return None
    protocol = _choice(section, 'protocol', PROTOCOLS, '')
    security = _choice(section, 'security', tuple(SMTP_PORTS), SSL if protocol.endswith('s') else STARTTLS)
    kind = protocol.rstrip('s')
    return Fetch(kind, _server(section, security, FETCH_PORTS[kind, security == SSL]),
                 str(section.get('folder') or 'INBOX'),
                 _number(section, 'interval', INTERVAL_S, INTERVAL_MIN_S),
                 _choice(section, 'after', (KEEP, SEEN, DELETE), KEEP),
                 _number(section, 'initial', INITIAL, 0))


def is_outside(address):
    """Whether this is an Internet address, not one of our domain"""
    return bool(ADDRESS.fullmatch(address)) and address.rpartition('@')[2].lower() != settings.DOMAIN.lower()


def can_send(man, address):
    """Whether this Palm can send a mail to this Internet address"""
    if not is_outside(address):
        return False
    try:
        return smtp_account(man) is not None
    except ConfigError as error:
        log.info('  mail account of %s: %s', mailstore.user_name(man), error)
        return False


def tls_context(server):
    context = ssl.create_default_context()
    if not server.verify_tls:
        context.check_hostname = False
        context.verify_mode = ssl.CERT_NONE
    return context


@contextlib.contextmanager
def smtp_connection(server):
    """A connection to an SMTP server, logged in. An error while it is closed is ignored: the mail is with the
    server by then, another try would send it twice."""
    context = tls_context(server)
    if server.security == SSL:
        connection = smtplib.SMTP_SSL(server.host, server.port, timeout=TIMEOUT_S, context=context)
    else:
        connection = smtplib.SMTP(server.host, server.port, timeout=TIMEOUT_S)
    try:
        if server.security == STARTTLS:
            connection.starttls(context=context)
        if server.user:
            connection.login(server.user, server.password)
        yield connection
        with contextlib.suppress(OSError):
            connection.quit()
    finally:
        connection.close()


def _public(address):
    """A recipient in a mail to the Internet: a user of ours by the e-mail address of its account"""
    man = mailstore.local_man(address)
    if man is None:
        return address
    try:
        account = smtp_account(man)
    except ConfigError:
        account = None
    return account[1] if account else '%s@%s' % (mailstore.user_name(man), settings.DOMAIN)


def compose(sender, values):
    """The mail from a Palm as sent to the Internet, from its fields 't', 'c', 'r', 's' and 'b' as received.
    Blind copies are not in it."""
    message = email.message.EmailMessage(policy=MAIL_POLICY)
    message['From'] = sender
    for name, tag in (('To', 't'), ('Cc', 'c'), ('Reply-To', 'r')):
        addresses = [_public(x) for x in mailstore.recipients(values.get(tag, ''))]
        if addresses:
            message[name] = ', '.join(addresses)
    subject = mailfile.from_palm(values.get('s', ''))
    message['Subject'] = ' '.join(mailfile.NOT_SHOWN.sub(' ', subject).split())
    message['Date'] = email.utils.localtime()
    message['Message-ID'] = email.utils.make_msgid(domain=sender.rpartition('@')[2])
    text = mailfile.from_palm(values.get('b', '')).replace('\r\n', '\n').replace('\r', '\n')
    message.set_content(text)
    return message.as_bytes()


def queue(man, origin, values, addresses):
    """Puts an accepted mail from a Palm for these Internet addresses into outbound/"""
    _, sender = smtp_account(man)
    name = mailstore.put_outbound(compose(sender, values), origin)
    mailstore.save_json(_path(name + META),
                        {'man': man, 'sender': sender, 'recipients': addresses, 'failed': {},
                         'tries': 0, 'next': 0, 'error': '',
                         'subject': ' '.join(mailfile.from_palm(values.get('s', '')).split())})
    log.info('  mail to the Internet, for %s: %s', ', '.join(addresses), name)


def _path(name):
    return os.path.join(mailstore.directory('outbound'), name)


def waiting():
    """[(name, its data)] of the mails in outbound/"""
    files = sorted(os.listdir(mailstore.directory('outbound')))
    names = [file[:-len(META)] for file in files if file.endswith(META)]
    found = [(name, unsaved.get(name) or mailstore.load_json(_path(name + META))) for name in names]
    return [(name, data) for name, data in found if data]     # one sent since the listing has no data


def _save(name, data):
    """Keeps the state of a mail, in memory when it cannot be written: who has it must not get it again"""
    try:
        mailstore.save_json(_path(name + META), data)
        unsaved.pop(name, None)
    except OSError as error:
        unsaved[name] = data
        log.info('mail %s: its state cannot be written: %s', name, error)


def _transmit(name, data):
    """Sends a mail; {address: (reply code, text)} of the recipients the server did not take. Raises OSError
    (that of smtplib included) or ConfigError when it could not be sent to any."""
    account = smtp_account(data['man'])
    if account is None:
        raise ConfigError('the mail account has no "smtp" any more')
    with open(_path(name), 'rb') as stored:
        content = stored.read()
    with smtp_connection(account[0]) as connection:
        try:
            return connection.sendmail(data['sender'], data['recipients'], content)
        except smtplib.SMTPRecipientsRefused as error:
            # nobody got the mail; when the server hung up, only some of the recipients are named
            return {x: error.recipients.get(x, SMTP_NOT_SENT) for x in data['recipients']}


def _attempt(name, data):
    """One try to send a mail: ({address: reason} refused for good, {address: reason} to try again)"""
    everyone = data['recipients']
    try:
        refused = _transmit(name, data)
    except smtplib.SMTPResponseException as error:
        refused = dict.fromkeys(everyone, (error.smtp_code, error.smtp_error))
    except (OSError, ValueError, ConfigError) as error:
        return {}, dict.fromkeys(everyone, str(error) or type(error).__name__)
    final, later = {}, {}
    for address, (code, reply) in refused.items():
        text = reply.decode('utf-8', 'replace') if isinstance(reply, bytes) else str(reply)
        permanent = code >= SMTP_PERMANENT and code not in SMTP_LOGIN
        (final if permanent else later)[address] = '%d %s' % (code, ' '.join(text.split()))
    return final, later


def _report(name, data):
    """Tells the Palm's user that a mail did not reach these addresses; the mail is kept in failed/<MAN>/"""
    text = 'Your mail was not delivered.\n\nSubject: %s\n' % data['subject']
    text += ''.join('\n%s\n%s\n' % entry for entry in data['failed'].items())
    headers = [('From', 'postmaster@' + settings.DOMAIN), ('Subject', 'Not delivered: ' + data['subject'])]
    kept = os.path.join(mailstore.directory('failed', '%06X' % data['man']), name)
    if not os.path.exists(kept):
        os.link(_path(name), kept)
    mailstore.put(data['man'], mailfile.compose(headers, text), 'report')
    log.info('mail %s refused: %s', name, data['failed'])


def _try(name, data):
    """One try to send a mail; its new state. "failed" are the recipients to report."""
    final, later = _attempt(name, data)
    tries = data['tries'] + 1
    if later and tries >= TRIES_MAX:
        final.update(later)
        later = {}
    if len(final) + len(later) < len(data['recipients']):
        log.info('mail %s sent to the Internet', name)
    error = '; '.join(sorted(set(later.values())))
    if later:
        log.info('mail %s not sent yet, next try in %d s: %s', name, RETRY_S, error)
    return {**data, 'recipients': list(later), 'failed': final, 'tries': tries, 'error': error,
            'next': int(time.time()) + RETRY_S}


def _send(name, data):
    """The state is kept after each step: an error in a later one does not send the mail again"""
    if data['recipients']:
        data = _try(name, data)
        _save(name, data)
    if data['failed']:
        _report(name, data)
        data = {**data, 'failed': {}}
        _save(name, data)
    if not data['recipients']:
        os.unlink(_path(name + META))
        os.unlink(_path(name))
        unsaved.pop(name, None)


def send_queue():
    """Sends the mails in outbound/ whose time has come"""
    for name, data in waiting():
        if data.get('next', 0) > time.time():
            continue
        try:
            _send(name, data)
        except Exception:  # noqa: BLE001 one mail must not stop the others
            log.exception('mail %s', name)


def warn_readable():
    """The file holds passwords: a line in the log when others may read it"""
    with contextlib.suppress(OSError):
        if os.stat(settings.MAIL_ACCOUNTS).st_mode & OTHERS_MAY_READ:
            log.info('elaine: %s holds passwords and others may read it: chmod 600', settings.MAIL_ACCOUNTS)


def repeat(step, pause):
    """Runs step() again and again in a thread of its own, so that a slow mail server does not hold up the
    Palms"""
    def loop():
        while True:
            try:
                step()
            except Exception:  # noqa: BLE001 the thread has to go on
                log.exception('elaine: Internet mail')
            time.sleep(pause)
    threading.Thread(target=loop, daemon=True).start()
