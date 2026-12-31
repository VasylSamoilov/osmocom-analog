"""The mailbox of an account that a user of a Palm has with another provider, on a POP3 or IMAP server.

MultiMail names the server, the user name and the password in each request to the gateway (mmgateway.py). The
mails stay on that server and are read from there each time the Palm asks: nothing is kept here, the password
least of all. The Palm names neither a port nor a security: the connection uses TLS from its start, at the
port for it (993 or 995), and the server's certificate is checked."""
import concurrent.futures
import contextlib
import email.utils
import imaplib
import logging
import poplib
import types

import internet
import mailfetch
import mailfile
import mailstore

POP3, IMAP = 'pop3', 'imap'
SECURITY = internet.SSL
FOLDER = 'INBOX'
ANSWER_S = 30                 # the longest wait for a mail server; Elaine serves no Palm meanwhile
DATES_MAX = 60                # of so many of the newest mails the date is looked at
MINUTE_S = 60

log = logging.getLogger('elaine')


class LoginError(Exception):
    """The server does not accept the user name or the password"""


class ServerError(Exception):
    """The server cannot be reached or does not do what is needed"""


def palm_date(message):
    """The date of a mail in the seconds of the Palm, None without one. The Palm keeps full minutes and later
    asks for the mails after the date it has: with seconds it would get the same mail again."""
    try:
        date = email.utils.parsedate_to_datetime(mailfile.header(message, 'date') or '')
        seconds = mailstore.palm_seconds(date.astimezone().replace(tzinfo=None))
    except (OSError, OverflowError, TypeError, ValueError):
        return None
    return seconds - seconds % MINUTE_S if 0 <= seconds < mailstore.PALM_SECONDS_END else None


class Pop3Box:
    """The mails by their unique ids (UIDL)"""

    def __init__(self, connection):
        self.connection = connection
        self.numbers = dict(mailfetch._pop3_list(connection))

    def ids(self, after, _unread):
        """The newest mail first; with a date, in seconds, those after it with the oldest first"""
        newest = list(reversed(self.numbers))
        if after is None:
            return newest
        return [uid for uid in reversed(newest[:DATES_MAX]) if (self._date(uid) or 0) > after]

    def _date(self, uid):
        lines = self.connection.top(self.numbers[uid], 0)[1]
        return palm_date(mailfile.parse(b'\r\n'.join(lines) + b'\r\n\r\n'))

    def get(self, uid):
        """The mail, None when it is no longer there"""
        if uid not in self.numbers:
            return None
        return b'\r\n'.join(self.connection.retr(self.numbers[uid])[1]) + b'\r\n'

    def delete(self, uid):
        if uid in self.numbers:
            self.connection.dele(self.numbers[uid])

    def close(self):
        """The server deletes only now"""
        self.connection.quit()


class ImapBox:
    """The mails of the inbox by their UIDs"""

    def __init__(self, connection):
        self.connection = connection
        self.account = internet.Fetch(IMAP, None, FOLDER, 0, internet.DELETE, 0)
        mailfetch._imap_open(connection, self.account)

    def ids(self, _after, unread):
        """The newest mail first"""
        found = mailfetch._imap_search(self.connection, 'UNSEEN' if unread else 'ALL')
        return [str(uid) for uid in reversed(found)]

    def get(self, uid):
        """The mail, None when it is no longer there; it stays unread on the server"""
        if not uid.isdecimal():
            return None
        return mailfetch._imap_get(self.connection, [int(uid)], 'BODY.PEEK[]').get(int(uid))

    def delete(self, uid):
        if uid.isdecimal():
            mailfetch._imap_mark(self.connection, types.SimpleNamespace(
                account=self.account, state={'marks': [int(uid)]}, save=lambda: None))

    def close(self):
        self.connection.logout()


def _connect(kind, server):
    """A connection that is logged in"""
    try:
        return {POP3: mailfetch._pop3_connect, IMAP: mailfetch._imap_connect}[kind](server)
    except (OSError, EOFError, imaplib.IMAP4.abort) as error:
        raise ServerError(mailfetch.error_text(error)) from None
    except (poplib.error_proto, imaplib.IMAP4.error) as error:
        text = mailfetch.error_text(error)
        if mailfetch.POP3_HUNG_UP in text:
            raise ServerError(text) from None
        raise LoginError from None
    except ValueError:        # characters that cannot be sent
        raise LoginError from None


def _work(kind, server, work):
    connection = _connect(kind, server)
    try:
        box = {POP3: Pop3Box, IMAP: ImapBox}[kind](connection)
        done = work(box)
        box.close()
        return done
    except (OSError, EOFError, mailfetch.FetchError, poplib.error_proto, imaplib.IMAP4.error) as error:
        raise ServerError(mailfetch.error_text(error)) from None
    finally:
        with contextlib.suppress(OSError):
            {POP3: poplib.POP3.close, IMAP: imaplib.IMAP4.shutdown}[kind](connection)


def use(kind, host, user, password, work):
    """What work(box) returns for the Pop3Box or ImapBox of an account. Raises LoginError or ServerError, the
    latter also after ANSWER_S; a connection that hangs then ends by itself."""
    if not host:
        raise ServerError('the account names no mail server')
    port = internet.FETCH_PORTS[kind, SECURITY == internet.SSL]
    server = internet.Server(host, port, SECURITY, user, password, True)
    executor = concurrent.futures.ThreadPoolExecutor(1)
    try:
        return executor.submit(_work, kind, server, work).result(ANSWER_S)
    except concurrent.futures.TimeoutError:
        raise ServerError('no answer in %d s' % ANSWER_S) from None
    finally:
        executor.shutdown(wait=False)
