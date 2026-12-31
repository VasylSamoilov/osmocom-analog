#!/usr/bin/env python3
"""The PC side of the Business mail account of a Palm i705. Runs beside Elaine for one user, holds the key,
and does for that account what Palm's Desktop Link did: each new mail of the user's IMAP mailbox goes to the
Palm encrypted, and what the Palm orders is carried out: mails sent as the user, mails deleted in the mailbox,
filters. Elaine only carries encrypted mail, in <ELAINE_SPOOL>/business/<MAN>/ (desklink_store.py).

Two files, both readable for the user alone (chmod 600):
  accounts  JSON in the form of ELAINE_MAIL_ACCOUNTS (internet.py), the user by MAN or user name, with "smtp"
            and "fetch"; the protocol must be imaps or imap, and "after" has no effect: only the Palm's orders
            change the mailbox. "business": {"attachments": false} leaves attachments out.
  key       JSON written at a HotSync: {"man", "key", "mailbox", "address", "name", "created"}
Beside the key file, <key file>.state keeps what was given to the Palm, the filters and the mails that are
still to be sent. A new key in the key file is used at once: the welcome mail and all unread mails go to the
Palm again with it."""
import argparse
import base64
import contextlib
import email.message
import email.utils
import fcntl
import hashlib
import imaplib
import json
import logging
import mimetypes
import os
import smtplib
import sys
import time

import desklink_box
import desklink_mail
import desklink_store
import internet
import mailcipher
import mailfetch
import mailfile
import mailstore
import settings

ACCOUNTS = os.environ.get('ELAINE_DESKLINK_ACCOUNTS', '')   # mail account of the Business user, a JSON file
KEY_FILE = os.environ.get('ELAINE_DESKLINK_KEY', '')        # key of the Business account, a JSON file

STEP_S = 5                    # between looks for control mails and for a new key
OTHERS_MAY_READ = 0o077
ID_DIGITS, SOURCE_DIGITS = 16, 8
FIRST_VERSION = 1
MAILS_KEPT = 20000
NO_TEXT_LEFT = 'This mail could not be prepared for the Palm. It is in your mailbox.'
WELCOME = ('Welcome to your Business account.\n\nNew mails of your mailbox come to this Palm. Mails that you '
           'write, delete or filter here are sent, deleted and filtered in your mailbox.')
REPORT_SUBJECT = 'Non-Delivery Report'
REPORT = 'Your message: %s \ncould not be sent to: %s \nfor the following reason: %s\n'
UNREADABLE_SUBJECT = 'A mail could not be fetched'
UNREADABLE = 'The mail server does not give one of your mails. It stays there.\n\n%s\n'
TROUBLES = (OSError, imaplib.IMAP4.error, mailfetch.FetchError, internet.ConfigError)

log = logging.getLogger('desklink')


class SetupError(Exception):
    """A file that is missing, damaged or open to others"""


def _private_json(path):
    try:
        with open(path, encoding='utf-8') as stored:
            if os.fstat(stored.fileno()).st_mode & OTHERS_MAY_READ:
                raise SetupError('%s holds secrets and others may read it: chmod 600' % path)
            data = json.load(stored)
    except (OSError, ValueError) as error:
        raise SetupError('%s: %s' % (path, error)) from None
    if not isinstance(data, dict):
        raise SetupError('%s: not a JSON object' % path)
    return data


def _digits(text, count):
    return hashlib.sha256(text.encode('utf-8', 'surrogateescape')).hexdigest()[:count]


class Key:
    """The key file"""

    def __init__(self, path):
        data = _private_json(path)
        try:
            self.man = int(data['man'], 16)
            self.key = base64.b64decode(data['key'], validate=True)
        except (KeyError, TypeError, ValueError):
            raise SetupError('%s: no usable "man" and "key"' % path) from None
        if len(self.key) != mailcipher.KEY_BYTES:
            raise SetupError('%s: the key does not have %d bytes' % (path, mailcipher.KEY_BYTES))
        self.mailbox = str(data.get('mailbox') or '%06X@%s' % (self.man, settings.DOMAIN))
        self.address = str(data.get('address') or '')
        self.mark = hashlib.sha256(self.key).hexdigest()[:ID_DIGITS]      # tells keys apart in the state


class State:
    """The state file, a dictionary in .data:
    account             the mailbox; another one starts afresh
    uidvalidity, last_uid, keys, first, looked, trouble       as in mailfetch.py
    mails               {id at the Palm: {"uid", "validity", "key": Message-ID, "file": name in in/}}
    notices             Message-IDs of our own reports, which pass the filters
    key, again          mark of the key in use; ids of the mails that are still to be checked for this key
    not_taken           those of them that the gateway had not taken
    withdraw, pending   names in in/ that are still to be deleted or handed over
    welcome             true while a welcome mail is due
    version, paused, filters     as last heard from the Palm
    jobs                {name in out/: what was done of a control mail so far}
    error               of the last look at the mailbox"""
    DEFAULTS = {'mails': dict, 'notices': list, 'again': list, 'not_taken': list, 'withdraw': list,
                'jobs': dict, 'filters': list}

    def __init__(self, path):
        self.path = path
        self.data = {}
        if os.path.exists(path):
            self.data = _private_json(path)
        for name, make in self.DEFAULTS.items():
            self.data.setdefault(name, make())

    def save(self):
        new = self.path + '.new'
        descriptor = os.open(new, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with open(descriptor, 'w', encoding='utf-8') as stored:
            json.dump(self.data, stored)
            stored.flush()
            os.fsync(stored.fileno())
        os.replace(new, self.path)


class Link:
    """One user's Business account"""

    def __init__(self, accounts, key_file):
        self.accounts, self.key_file = accounts, key_file
        self.next_look = 0.0          # time.monotonic() of the next look at the mailbox
        self.stopped = False          # the Palm has ended the program
        self.key = self.store = self.keeper = self.box = self.server = None
        self.state = {}
        self.address = ''             # the user's own, as the sender of mails
        self.with_files = True

    # ---- one step ----

    @contextlib.contextmanager
    def _locked(self):
        """One program at a time works with the state file"""
        with open(os.open(self.key_file + '.lock', os.O_WRONLY | os.O_CREAT, 0o600), 'w') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            yield

    def load(self):
        """Reads the files"""
        _private_json(self.accounts)
        self.key = Key(self.key_file)
        self.store = desklink_store.Store(self.key.man)
        self.keeper = State(self.key_file + '.state')
        self.state = self.keeper.data
        smtp, account = internet.smtp_account(self.key.man), internet.fetch_account(self.key.man)
        if smtp is None or account is None:
            raise SetupError('%s: "smtp" and "fetch" are needed for %06X or its user name'
                             % (self.accounts, self.key.man))
        self.server, self.address = smtp
        self.key.address = self.key.address or self.address
        options = internet._section(self.key.man, 'business')[1] or {}
        self.with_files = options.get('attachments', True) is not False
        self.box = desklink_box.Mailbox(account)

    def save(self):
        self.keeper.save()

    @property
    def account(self):
        return self.box.account

    def step(self, look=False, greet=False):
        """The Palm's orders, then new mail when it is time or look is set. greet: a welcome mail first."""
        with self._locked():
            self.load()
            try:
                self._recover()
                self._check_account()
                self._check_key()
                if greet or self.state.get('welcome'):
                    self._welcome()
                self._obey()
                if not self.state.get('paused') and (look or time.monotonic() >= self.next_look):
                    self.next_look = time.monotonic() + self.account.interval
                    self._look()
            finally:
                self.box.close()

    def _recover(self):
        """Ends what an interruption left half done"""
        if self.state.get('pending'):
            self.store.commit(self.state['pending'])
        self.store.clean()
        for name in self.state['withdraw']:
            self.store.withdraw(name)
        self.state['withdraw'] = []

    def _check_account(self):
        account = self.account
        name = 'imap://%s@%s/%s' % (account.server.user, account.server.host.lower(), account.folder)
        if self.state.get('account') == name:
            return
        for old in ('uidvalidity', 'last_uid', 'keys', 'first', 'looked', 'trouble'):
            self.state.pop(old, None)
        self.state.update(account=name, mails={}, notices=[], again=[], not_taken=[])
        self.save()

    def _check_key(self):
        """After a new key: what the Palm cannot read any more is taken back, a welcome mail and the unread
        mails are due"""
        if self.state.get('key') == self.key.mark:
            return
        log.info('a new key: the welcome mail and unread mails go to the Palm')
        waiting = set(self.store.waiting())
        mails = self.state['mails']
        not_taken = {ident for ident, entry in mails.items() if entry['file'] in waiting}
        self.state.update(key=self.key.mark, welcome=True, again=list(mails), withdraw=sorted(waiting),
                          not_taken=sorted(not_taken.union(self.state['not_taken'])))
        self.save()
        self._recover()
        self.next_look = 0.0

    def _give(self, content):
        """Prepares a mail for the gateway: (its name, a function that saves the state and hands it over). The
        state is changed between the two, so that an interruption neither loses nor doubles the mail."""
        name = self.store.prepare(content)

        def finish():
            self.state['pending'] = name
            self.save()
            self.store.commit(name)
        return name, finish

    def _source(self):
        return _digits(self.state['account'], SOURCE_DIGITS)

    def _palm(self):
        return desklink_mail.Recipient(self.key.key, self.key.mailbox, self.key.address)

    def _welcome(self):
        version = self.state.get('version', FIRST_VERSION)
        uid = _digits('welcome %f' % time.time(), ID_DIGITS)
        _, finish = self._give(desklink_mail.welcome(self._palm(), uid, self._source(), version, WELCOME))
        self.state['welcome'] = False
        finish()
        log.info('welcome mail to the Palm, version %d', version)

    # ---- the mailbox to the Palm ----

    def _look(self):
        error = 'the look was interrupted'
        try:
            self._send_again()
            for uid in self.box.new(self):
                self._take(uid)
            now = int(time.time())
            self.state['looked'] = now
            self.state.setdefault('first', now)
            error = ''
        except TROUBLES as trouble:
            error = mailfetch.error_text(trouble)
            raise
        finally:
            self.state['error'] = error
            self.save()

    def newest(self, numbers):
        """(older, newest) mails of a first look, for mailfetch.py"""
        split = max(0, len(numbers) - self.account.initial) if self.account.initial else 0
        return numbers[:split], numbers[split:]

    def _take(self, uid):
        """One new mail; one with the Message-ID of a mail taken before is a copy of it"""
        try:
            content = self.box.content(uid)
        except imaplib.IMAP4.abort:
            raise             # the connection is gone, that is not the mail's fault
        except (mailfetch.FetchError, imaplib.IMAP4.error) as error:
            self._in_trouble(uid, error)
            return
        key = mailfetch.message_key(content) if content is not None else None
        if key is None or key in self.state['keys']:
            self.state['last_uid'] = uid
            self.save()
            return
        message = mailfile.parse(content)
        if key in self.state['notices'] or self._passes(message, len(content)):
            self._forward(message, uid, key)
            return
        log.info('mail with UID %d did not pass the filters', uid)
        self._taken(uid, key)
        self.save()

    def _taken(self, uid, key):
        """Notes a new mail as dealt with"""
        self.state['last_uid'] = uid
        self.state['keys'] = (self.state['keys'] + [key])[-mailfetch.KEYS_MAX:]
        self.state['notices'] = [x for x in self.state['notices'] if x != key]

    def _passes(self, message, size):
        try:
            return desklink_mail.passes(message, size, self.state['filters'])
        except Exception as error:  # noqa: BLE001 a mail with damaged headers must not stop the others
            log.info('the filters cannot be used on a mail: %s', type(error).__name__)
            return True

    def _in_trouble(self, uid, error):
        """The server did not give a mail: raises the error, for the next look to try again, until the mail is
        left out"""
        last, looks = self.state.get('trouble', [None, 0])
        looks = looks + 1 if last == uid else 1
        self.state['trouble'] = [uid, looks]
        self.save()
        if looks < mailfetch.TROUBLE_LOOKS:
            raise error
        self._notice(UNREADABLE_SUBJECT, UNREADABLE % mailfetch.error_text(error), 'unreadable-%d' % uid)
        self.state['last_uid'] = uid
        self.save()

    def _forward(self, message, uid, key):
        ident, palm, source = _digits(key, ID_DIGITS), self._palm(), self._source()
        try:
            content = desklink_mail.for_palm(palm, message, ident, source, self.with_files)
        except Exception as error:  # noqa: BLE001 whatever is wrong with one mail must not stop the others
            log.info('mail %s cannot be converted: %s', ident, type(error).__name__)
            message = mailfile.parse(mailfile.compose([('Subject', NO_TEXT_LEFT)], NO_TEXT_LEFT))
            content = desklink_mail.for_palm(palm, message, ident, source)
        name, finish = self._give(content)
        mails = self.state['mails']
        mails.pop(ident, None)
        mails[ident] = {'uid': uid, 'validity': self.box.validity, 'key': key, 'file': name}
        for old in list(mails)[:-MAILS_KEPT]:
            del mails[old]
        if key not in self.state['keys']:
            self._taken(uid, key)
        self._checked(ident)
        finish()
        log.info('mail %s to the Palm, %d bytes', ident, len(content))

    def _checked(self, ident):
        for name in ('again', 'not_taken'):
            self.state[name] = [x for x in self.state[name] if x != ident]

    def _send_again(self):
        """After a new key: the mails that are unread, or that the gateway had not taken. One that the server
        does not give is tried again at the next look."""
        for ident in list(self.state['again']):
            entry = self.state['mails'].get(ident)
            uid = self.box.find(entry) if entry else None
            content = None
            if uid is not None and (ident in self.state['not_taken'] or self.box.is_unread(uid)):
                try:
                    content = self.box.content(uid)
                except mailfetch.FetchError:
                    log.info('mail %s: the server does not give it', ident)
                    continue
            if content is not None:
                self._forward(mailfile.parse(content), uid, entry['key'])
            else:
                self._checked(ident)
                self.save()

    # ---- the Palm's orders ----

    def _obey(self):
        """The control mails, the oldest first. One that cannot be done now stays for a later try."""
        names = self.store.controls()
        self.state['jobs'] = {name: job for name, job in self.state['jobs'].items() if name in names}
        for name in names:
            job = self.state['jobs'].get(name, {'tries': 0, 'next': 0})
            if job['next'] > time.time():
                continue
            if self._try(name, job):
                self.store.done(name)
                self.state['jobs'].pop(name, None)
                self.save()
            else:
                job.update(tries=job['tries'] + 1, next=int(time.time()) + internet.RETRY_S)
                self.state['jobs'][name] = job
                self.save()

    def _try(self, name, job):
        """Whether a control mail is done with"""
        try:
            order = desklink_mail.control(self.key.key, self.store.read(name))
        except (desklink_mail.NotControl, mailcipher.CipherError) as error:
            log.warning('control mail %s ignored: %s', name, error)
            return True
        if order.version:
            self.state['version'] = order.version
        try:
            return self._carry_out(name, order, job)
        except desklink_mail.NotControl as error:
            log.warning('control mail %s ignored: %s', name, error)
            return True
        except TROUBLES as error:
            self.box.close()
            log.info('control mail %s not done yet, next try in %d s: %s', name, internet.RETRY_S,
                     type(error).__name__)
            # a mail that is not sent, or whose report is due, is never given up
            unsent = order.kind in desklink_mail.SENDS and (job.get('failed') or not job.get('sent'))
            return not unsent and job['tries'] + 1 >= internet.TRIES_MAX

    def _carry_out(self, name, order, job):
        kind = order.kind
        if kind in desklink_mail.SENDS:
            return self._send(name, order, job)
        if kind in (desklink_mail.DELETE, desklink_mail.STATE, desklink_mail.STATE_AND_DELETE):
            self._change_mails(order.uids())
        elif kind == desklink_mail.FILTERS:
            self.state['filters'] = desklink_mail.filters(order.text)
            log.info('%d filters set', len(self.state['filters']))
        elif kind == desklink_mail.STOP:
            self.stopped = True
            log.info('the Palm ends the program')
        else:
            self.state['paused'] = kind == desklink_mail.PAUSE
            self.next_look = 0.0
            log.info('the Palm %s the forwarding', 'pauses' if self.state['paused'] else 'starts')
        return True

    def _change_mails(self, values):
        """An id alone: delete the mail; one after 1: or 0: its mark as read or unread"""
        for value in values:
            mark = value[:len(desklink_mail.READ)]
            is_mark = mark in (desklink_mail.READ, desklink_mail.UNREAD)
            ident = value[len(mark):] if is_mark else value
            entry = self.state['mails'].get(ident)
            uid = self.box.find(entry) if entry else None
            if uid is None:
                log.info('mail %s is not in the mailbox any more', ident if entry else 'with an unknown id')
            elif is_mark:
                self.box.set_read(uid, mark == desklink_mail.READ)
                log.info('mail %s marked as %s', ident, 'read' if mark == desklink_mail.READ else 'unread')
            else:
                self.box.delete(uid)
                log.info('mail %s deleted in the mailbox', ident)

    # ---- mails from the Palm ----

    def _send(self, name, order, job):
        """Sends a mail as the user. The job keeps the recipients "left", those "failed" with the reasons,
        and "sent" and "copied" once that is done."""
        recipients = {kind: mailstore.recipients(order.value(kind)) for kind in ('TO', 'CC', 'BCC')}
        if 'left' not in job:
            everyone = list(dict.fromkeys(sum(recipients.values(), [])))
            job.update(self._first_job(everyone, order.damaged), date=int(time.time()))
        message = None
        if job['left'] or job.get('sent') and not job.get('copied'):
            message = self._made(name, order, recipients, job)
        if job['left']:
            self._transmit(name, message, job)
        if job.get('sent') and not job.get('copied'):
            if recipients['BCC']:
                message['Bcc'] = ', '.join(recipients['BCC'])
            self.box.keep_sent(message.as_bytes(), message['Message-ID'])
            job['copied'] = True
            self._save_job(name, job)
        if job['left']:
            return False
        if job['failed']:
            subject = ' '.join(order.value('SUBJECT').split())
            text = '\n'.join(REPORT % (subject, *failure) for failure in job['failed'].items())
            self._notice(REPORT_SUBJECT, text, name)
        return True

    def _made(self, name, order, recipients, job):
        """The mail to send. One that cannot be made is noted in the job as failed."""
        try:
            return self._compose(name, order, recipients, job['date'])
        except TROUBLES:
            raise
        except Exception as error:  # noqa: BLE001 one mail must not stop the others
            log.info('mail from the Palm %s cannot be made: %s', name, type(error).__name__)
            failed = dict.fromkeys(job['left'], 'the mail could not be made')
            job.update(left=[], copied=True, failed={**job['failed'], **failed})
            return None

    @staticmethod
    def _first_job(everyone, damaged):
        """{"left": who can be tried, "failed": {who cannot: reason}}"""
        if not everyone:
            return {'left': [], 'failed': {'(nobody)': 'the message has no recipient'}}
        if damaged:
            return {'left': [], 'failed': dict.fromkeys(everyone, 'an attachment did not arrive whole')}
        left = [x for x in everyone if internet.ADDRESS.fullmatch(x)]
        return {'left': left, 'failed': {x: 'not an e-mail address' for x in everyone if x not in left}}

    def _save_job(self, name, job):
        self.state['jobs'][name] = job
        self.save()

    def _message_id(self, name):
        """The same for each try with one control mail"""
        return '<%s.desklink@%s>' % (_digits(name, ID_DIGITS), self.address.rpartition('@')[2])

    def _compose(self, name, order, recipients, date):
        message = email.message.EmailMessage(policy=internet.MAIL_POLICY)
        message['From'] = self.address
        for header, kind in (('To', 'TO'), ('Cc', 'CC')):
            listed = [x for x in recipients[kind] if internet.ADDRESS.fullmatch(x)]
            if listed:
                message[header] = ', '.join(listed)
        subject = ' '.join(mailfile.NOT_SHOWN.sub(' ', order.value('SUBJECT')).split())
        message['Subject'] = subject
        message['Date'] = email.utils.formatdate(date, localtime=True)
        message['Message-ID'] = self._message_id(name)
        forwards = order.kind == desklink_mail.FORWARD \
            or subject.lower().startswith(desklink_mail.FORWARD_SUBJECT)
        original = self._original(order.value('X-PALM-ENTID'), forwards)
        self._thread(message, original, forwards)
        message.set_content(order.text.replace('\r\n', '\n').replace('\r', '\n'))
        attached = self._attach_original(message, original) if forwards and original is not None else set()
        for file_name, content in order.files:
            if file_name.lower() in attached:
                continue
            kind = mimetypes.guess_type(file_name)[0] or ''
            if not kind or kind.startswith(('message/', 'multipart/')):       # these may not be in base64
                kind = 'application/octet-stream'
            message.add_attachment(content, *kind.split('/'), filename=file_name)
        return message

    def _original(self, ident, whole):
        """The mail that is answered or forwarded, its header alone unless whole is set; None without one"""
        entry = self.state['mails'].get(ident)
        if not entry:
            return None
        uid = self.box.find(entry)
        content = self.box.content(uid, header_only=not whole) if uid is not None else None
        if content is None:
            content = b'Message-ID: %s\r\n\r\n' % entry['key'].encode('utf-8', 'surrogateescape')
        return mailfile.parse(content)

    @staticmethod
    def _thread(message, original, forwards):
        """The headers that put a mail into the conversation of the original, RFC 5322 section 3.6.4"""
        if original is None:
            return
        ids = desklink_box.MESSAGE_ID
        found = ids.findall(mailfile.header(original, 'message-id') or '')
        chain = ids.findall(mailfile.header(original, 'references')
                            or mailfile.header(original, 'in-reply-to') or '')
        if found:
            message['References'] = ' '.join(dict.fromkeys(chain + found[:1]))
            if not forwards:
                message['In-Reply-To'] = found[0]

    @staticmethod
    def _attach_original(message, original):
        """Adds the attachments of a forwarded mail; their names in small letters. The Palm sends them too,
        but without their type and with an end of line that it added."""
        files = desklink_mail.Contents(original).files[:desklink_mail.FILES_MAX]
        for name, content, part, _ in files:
            message.add_attachment(content, *part.get_content_type().split('/'), filename=name)
        return {name.lower() for name, *_ in files}

    def _transmit(self, name, message, job):
        """One try with the recipients left; the outcome is in the job"""
        content, everyone = message.as_bytes(), job['left']
        try:
            with internet.smtp_connection(self.server) as connection:
                refused = connection.sendmail(self.address, everyone, content)
        except smtplib.SMTPRecipientsRefused as error:
            refused = {x: error.recipients.get(x, internet.SMTP_NOT_SENT) for x in everyone}
        except smtplib.SMTPResponseException as error:
            refused = dict.fromkeys(everyone, (error.smtp_code, error.smtp_error))
        except (OSError, ValueError) as error:
            refused = dict.fromkeys(everyone, (0, str(error) or type(error).__name__))
        job['left'] = []
        for address, (code, reply) in refused.items():
            text = reply.decode('utf-8', 'replace') if isinstance(reply, bytes) else str(reply)
            permanent = code >= internet.SMTP_PERMANENT and code not in internet.SMTP_LOGIN
            if permanent or job['tries'] + 1 >= internet.TRIES_MAX:
                job['failed'][address] = ' '.join(('%d %s' % (code, text) if code else text).split())
            else:
                job['left'].append(address)
        if len(refused) < len(everyone):
            job['sent'] = True
        self._save_job(name, job)
        log.info('mail from the Palm %s: sent to %d, refused by %d, to try again %d', name,
                 len(everyone) - len(refused), len(refused) - len(job['left']), len(job['left']))

    def _notice(self, subject, text, name):
        """A mail to the user, put into the mailbox; it goes to the Palm past the filters"""
        message = email.message.EmailMessage(policy=internet.MAIL_POLICY)
        message['From'] = message['To'] = self.address
        message['Subject'] = subject
        message['Date'] = email.utils.localtime()
        message['Message-ID'] = ident = self._message_id('notice ' + name)
        message.set_content(text)
        if ident not in self.state['notices']:
            self.state['notices'].append(ident)
            self.save()
        self.box.deliver(message.as_bytes(), ident)
        self.next_look = 0.0


# ---- commands ----

def _clock(seconds):
    return time.strftime('%Y-%m-%d %H:%M', time.localtime(seconds)) if seconds else 'never'


def status(link):
    link.load()
    state = link.state
    print('%06X %s' % (link.key.man, link.key.address))
    if state.get('key') != link.key.mark:
        print('  key: not used yet')
    print('  forwarding: %s' % ('paused by the Palm' if state.get('paused') else 'on'))
    print('  mailbox: last look %s, %s' % (_clock(state.get('looked')), state.get('error') or 'ok'))
    print('  mails to the Palm: %d given, %d not taken by the gateway'
          % (len(state['mails']), len(link.store.waiting())))
    print('  orders of the Palm: %d waiting' % len(link.store.controls()))
    for name, job in sorted(state['jobs'].items()):
        print('    %s: %d tries, next %s' % (name, job['tries'], _clock(job['next'])))
    print('  filters: %d' % len(state['filters']))
    for name, what, rule, text in state['filters']:
        print('    %s: %s' % (name, _filter_words(what, rule, text)))


def _filter_words(what, rule, text):
    if what == desklink_mail.AGE:
        return '%s than %s days' % (('older', 'newer')[rule], text)
    if what == desklink_mail.SIZE:
        return '%s than %s KB' % (('larger', 'smaller')[rule], text)
    return '%s %s "%s"' % (desklink_mail.FILTER_HEADERS[what],
                           ('contains', 'begins with', 'does not contain')[rule], text)


def run(link):
    """Works until the Palm or the user ends it"""
    last = None
    while not link.stopped:
        trouble = ''
        try:
            link.step()
        except (*TROUBLES, SetupError) as error:
            trouble = mailfetch.error_text(error)
        if trouble and trouble != last:
            log.warning('%s', trouble)
        if trouble or not link.state.get('error'):
            last = trouble
        if not link.stopped:
            time.sleep(STEP_S)


def main():
    form = argparse.RawDescriptionHelpFormatter
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=form)
    parser.add_argument('-a', dest='accounts', default=ACCOUNTS,
                        help='mail account file (default: ELAINE_DESKLINK_ACCOUNTS)')
    parser.add_argument('-k', dest='key', default=KEY_FILE, help='key file (default: ELAINE_DESKLINK_KEY)')
    commands = parser.add_subparsers(dest='command', required=True, metavar='command')
    commands.add_parser('run', help='work until stopped')
    commands.add_parser('once', help='carry out the orders of the Palm, look for new mail and end')
    commands.add_parser('status', help='what was done and what waits')
    commands.add_parser('welcome', help='send the welcome mail again')
    arguments = parser.parse_args()
    if not arguments.accounts or not arguments.key:
        parser.error('the account file (-a) and the key file (-k) are needed')
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s', datefmt='%H:%M:%S')
    settings.MAIL_ACCOUNTS = arguments.accounts
    link = Link(arguments.accounts, arguments.key)
    try:
        if arguments.command == 'run':
            run(link)
        elif arguments.command == 'status':
            status(link)
        else:
            link.step(look=arguments.command == 'once', greet=arguments.command == 'welcome')
    except (*TROUBLES, SetupError) as error:
        sys.exit('desklink: ' + mailfetch.error_text(error))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
