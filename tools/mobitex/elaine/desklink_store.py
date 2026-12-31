"""The folder of a Palm's Business account, <spool>/business/<MAN>/, as the user's side uses it (desklink.py):
in/ holds the mails to the Palm, out/ the control mails from it. Each file <time>-<random>.eml is one whole
RFC 822 message in raw bytes. A file is written under a name ending in .tmp and renamed; who reads it deletes
it when done."""
import contextlib
import os
import secrets
import time

import settings

SUFFIX, UNFINISHED = '.eml', '.tmp'
MICROSECONDS = 1000000


class Store:
    """in/ and out/ of one Palm"""

    def __init__(self, man):
        folder = os.path.join(settings.SPOOL, 'business', '%06X' % man)
        self.to_palm, self.from_palm = os.path.join(folder, 'in'), os.path.join(folder, 'out')

    def prepare(self, content):
        """Writes a mail to the Palm that nobody takes before commit(); its name"""
        os.makedirs(self.to_palm, exist_ok=True)
        now = time.time()
        name = '%d-%06d%s%s' % (now, now * MICROSECONDS % MICROSECONDS, secrets.token_hex(4), SUFFIX)
        with open(os.path.join(self.to_palm, name + UNFINISHED), 'wb') as mail:
            mail.write(content)
            mail.flush()
            os.fsync(mail.fileno())
        return name

    def commit(self, name):
        """Hands over a prepared mail; nothing happens when that was done before"""
        path = os.path.join(self.to_palm, name)
        with contextlib.suppress(FileNotFoundError):
            os.replace(path + UNFINISHED, path)

    def clean(self):
        """Deletes mails that were prepared and never handed over"""
        for name in self._names(self.to_palm, UNFINISHED):
            self._remove(self.to_palm, name)

    def waiting(self):
        """The names of the mails to the Palm that the gateway has not taken yet"""
        return self._names(self.to_palm, SUFFIX)

    def withdraw(self, name):
        """Deletes a mail to the Palm unless the gateway has taken it"""
        self._remove(self.to_palm, name)

    def controls(self):
        """The names of the control mails from the Palm, the oldest first"""
        return self._names(self.from_palm, SUFFIX)

    def read(self, name):
        """The bytes of a control mail"""
        with open(os.path.join(self.from_palm, name), 'rb') as mail:
            return mail.read()

    def done(self, name):
        """Deletes a control mail"""
        self._remove(self.from_palm, name)

    @staticmethod
    def _names(folder, suffix):
        try:
            return sorted(name for name in os.listdir(folder) if name.endswith(suffix))
        except FileNotFoundError:
            return []

    @staticmethod
    def _remove(folder, name):
        with contextlib.suppress(FileNotFoundError):
            os.unlink(os.path.join(folder, name))
