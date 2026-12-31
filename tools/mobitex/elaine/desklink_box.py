"""The user's mailbox on an IMAP server, for desklink.py: new mails, one mail again, deleting, the read mark,
and copies of mails into its folders. The connection is made at the first use."""
import contextlib
import imaplib
import re

import internet
import mailfetch

LISTED = re.compile(rb'\(([^)]*)\) (?:"\\?(.)"|NIL) (.+)')      # flags, separator and name of a folder
TRASH, SENT = rb'\trash', rb'\sent'                             # the use of a folder, RFC 6154
NAMES = {TRASH: ('trash', 'deleted items', 'deleted messages', 'bin'),
         SENT: ('sent', 'sent items', 'sent messages', 'sent mail')}
PLAIN = re.compile(rb'[^\s"\\(){}%*\]]+')
SEEN = r'(\Seen)'
MESSAGE_ID = re.compile(r'<[^\s<>"\\]+>')
NEEDS_IMAP = 'the PC side of a Business account needs an IMAP mailbox'


class Mailbox:
    """The folder of the "fetch" entry, open for changes"""

    def __init__(self, account):
        if account.kind != 'imap':
            raise internet.ConfigError(NEEDS_IMAP)
        self.account = account._replace(after=internet.SEEN)     # not read-only
        self.connection = None
        self.validity = None

    def open(self):
        """The connection, with the folder open; its UIDVALIDITY is in .validity"""
        if self.connection is None:
            self.connection = mailfetch._imap_connect(self.account.server)
            self._select()
        return self.connection

    def _select(self):
        self.validity = mailfetch._imap_open(self.connection, self.account)

    def close(self):
        if self.connection is not None:
            with contextlib.suppress(OSError, imaplib.IMAP4.error):
                self.connection.logout()
            with contextlib.suppress(OSError):
                self.connection.shutdown()
            self.connection = None

    def new(self, look):
        """The UIDs of the new mails; look has .state, .account and .save() as in mailfetch.py"""
        return mailfetch._imap_new(self.open(), look, self.validity)

    def content(self, uid, header_only=False):
        """The bytes of a mail, None when it is gone. The mail stays unread."""
        what = 'BODY.PEEK[HEADER]' if header_only else 'BODY.PEEK[]'
        return mailfetch._imap_get(self.open(), [uid], what).get(uid)

    def _with_id(self, message_id):
        """The UIDs of the mails in the open folder with this Message-ID"""
        if not MESSAGE_ID.fullmatch(message_id) or not message_id.isascii():
            return []
        return mailfetch._imap_search(self.connection, 'HEADER', 'Message-ID', '"%s"' % message_id)

    def find(self, entry):
        """The UID of a mail, from its "uid", "validity" and Message-ID in "key"; None when it is gone"""
        self.open()
        if entry['validity'] == self.validity:
            found = mailfetch._imap_search(self.connection, 'UID', str(entry['uid']))
            return entry['uid'] if entry['uid'] in found else None
        return (self._with_id(entry['key']) or [None])[-1]

    def is_unread(self, uid):
        status, data = self.open().uid('FETCH', str(uid), '(FLAGS)')
        self._check(status, data)
        lines = [x[0] if isinstance(x, tuple) else x for x in data if x]
        return not any(rb'\seen' in line.lower() for line in lines)

    def set_read(self, uid, is_read):
        self._check(*self.open().uid('STORE', str(uid), '%sFLAGS.SILENT' % '-+'[is_read], SEEN))

    def delete(self, uid):
        """Moves a mail to the folder for deleted mails, without such a folder deletes it"""
        trash = self._folder(TRASH)
        if trash and trash != self._quoted(self.account.folder):
            if b'MOVE' in self.connection.capability()[1][0].upper().split():
                self._check(*self.connection.uid('MOVE', str(uid), trash))
                return
            self._check(*self.connection.uid('COPY', str(uid), trash))
        mailfetch._imap_mark(self.connection, _Mark(self.account, uid))

    def keep_sent(self, content, message_id):
        """A copy into the folder for sent mails, unless there is none or the server has made the copy"""
        folder = self._folder(SENT)
        if folder:
            self._append(folder, content, message_id, SEEN)

    def deliver(self, content, message_id):
        """A new mail into the user's inbox"""
        self.open()
        self._append(self._quoted(self.account.folder), content, message_id, None)

    def _append(self, folder, content, message_id, flags):
        self._check(*self.connection.select(folder, readonly=True))
        if not self._with_id(message_id):
            self._check(*self.connection.append(folder, flags, None, content))
        self._select()

    @staticmethod
    def _quoted(name):
        return '"%s"' % name.replace('\\', '\\\\').replace('"', '\\"')

    def _folder(self, use):
        """The folder with this use, as it stands in a command: by its flag, else by its name; else None"""
        status, data = self.open().list()
        self._check(status, data)
        named = None
        for found in (LISTED.fullmatch(line) for line in data if isinstance(line, bytes)):
            if not found:
                continue
            flags, separator, name = found.groups()
            if use in flags.lower().split():
                return self._command_name(name)
            last = name.strip(b'"').rpartition(separator)[2] if separator else name.strip(b'"')
            if named is None and last.lower().decode('latin-1') in NAMES[use]:
                named = self._command_name(name)
        return named

    @staticmethod
    def _command_name(name):
        return ('"%s"' % name.decode() if PLAIN.fullmatch(name) else name.decode('utf-8', 'surrogateescape'))

    @staticmethod
    def _check(status, data):
        if status != mailfetch.OK:
            raise mailfetch.FetchError('the mail server refuses: %s' % data)


class _Mark:
    """One mail to delete, in the form mailfetch.py takes"""

    def __init__(self, account, uid):
        self.account = account._replace(after=internet.DELETE)
        self.state = {'marks': [uid]}

    def save(self):
        """Nothing to keep: the control mail is there until the work is done"""
