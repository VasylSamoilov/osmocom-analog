#!/usr/bin/env python3
"""Internet mail through servers on localhost: python3 -m unittest test_internet"""
import contextlib
import email
import email.policy
import email.utils
import io
import json
import os
import sys
import time
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ctp  # noqa: E402
import internet  # noqa: E402
import mail  # noqa: E402
import mailfetch  # noqa: E402
import mailfile  # noqa: E402
import mailservers  # noqa: E402
import mailstore  # noqa: E402
import mbxmail  # noqa: E402
import settings  # noqa: E402
import test_mail  # noqa: E402

MAN, OTHER = test_mail.MAN, test_mail.OTHER
ME = mailservers.USER
BOB, EVE = 'bob@example.net', 'eve@example.net'
LONG_LINE = 5000              # characters, more than poplib takes by itself


def content(number, body='text', days=0):
    """A mail sent so many days ago"""
    date = email.utils.formatdate(time.time() - days * 24 * 3600)
    return ('From: a@example.net\r\nSubject: mail %d\r\nMessage-ID: <%d@example.net>\r\n'
            'Date: %s\r\n\r\n%s\r\n'
            % (number, number, date, body)).encode()


class Accounts(test_mail.Spool):
    """The scratch spool, with a file of mail accounts"""

    def setUp(self):
        super().setUp()
        self.file = os.path.join(self.spool, 'mail-accounts.json')
        for module, name, value in ((settings, 'MAIL_ACCOUNTS', self.file), (internet, 'TIMEOUT_S', 3)):
            patch = mock.patch.object(module, name, value)
            patch.start()
            self.addCleanup(patch.stop)

    def start(self, server):
        self.addCleanup(server.close)
        return server

    def configure(self, server, section, **more):
        entry = {'host': '127.0.0.1', 'port': server.port, 'security': 'none', 'user': ME,
                 'password': mailservers.PASSWORD, **more}
        with open(self.file, 'w') as f:
            json.dump({'User1': {'email': ME, section: entry}}, f)

    def inbox(self, man=MAN):
        """The subjects in the inbox"""
        return [dict(mailstore.read_mail(os.path.join(mailstore.inbox(man), name)))['s']
                for name in self.files('inbox', '%06X' % man)]


class Sending(Accounts):
    def setUp(self):
        super().setUp()
        self.server = self.start(mailservers.Smtp())
        self.configure(self.server, 'smtp')

    def send(self, to, copies='', blind='', text='hello'):
        part = '\x04'.join(['0', '5', '0', '0', '0', '', text])
        return self.multimail(('s', '\x02'.join(['', to, copies, blind, 'Caf\xe9', part])))[0]

    def due(self):
        """The time of the next try has come"""
        for name, data in internet.waiting():
            path = os.path.join(mailstore.directory('outbound'), name + internet.META)
            mailstore.save_json(path, {**data, 'next': 0})

    def test_mail_as_sent(self):
        """To, copies, and blind copies only in the envelope; one of our users gets it here"""
        self.assertEqual(self.send(BOB, 'Eve <%s>; user2' % EVE, 'blind@example.net', 'one\n.two \x80'), '0')
        internet.send_queue()
        (sender, recipients, data), = self.server.mails
        self.assertEqual((sender, recipients), (ME, [BOB, EVE, 'blind@example.net']))
        self.assertNotIn(b'blind', data)
        self.assertTrue(data.isascii())
        message = email.message_from_bytes(data, policy=email.policy.default)
        self.assertEqual([message[x] for x in ('From', 'To', 'Cc', 'Subject')],
                         [ME, BOB, EVE + ', user2@mobitex.local', 'Caf\xe9'])
        self.assertTrue(message['Date'] and message['Message-ID'])
        text = message.get_content().replace('\r\n', '\n').replace('\n..', '\n.')
        self.assertEqual(text, 'one\n.two \u20ac\n')
        self.assertEqual(self.inbox(OTHER), ['Caf\xe9'])
        self.assertEqual((self.files('outbound'), self.inbox()), ([], []))

    def test_imessenger(self):
        acks = self.imessenger([('t', BOB), ('s', 'Hi'), ('b', 'x')])[0]
        self.assertEqual([a.code for a in acks if isinstance(a, ctp.MailAck)], [0])
        internet.send_queue()
        self.assertEqual(self.server.mails[0][1], [BOB])

    def test_who_can_send(self):
        """Not a user without an account, not to our own domain, not to what is no address"""
        for man, address, expected in ((MAN, BOB, True), (OTHER, BOB, False), (MAN, 'x@mobitex.local', False),
                                       (MAN, 'bob', False), (MAN, 'b\xf6b@example.net', False),
                                       (MAN, 'bob@example.net\r\nRCPT', False)):
            with self.subTest(address=address, man=man):
                self.assertEqual(internet.can_send(man, address), expected)
        with open(self.file, 'w') as f:
            f.write('{')
        self.assertFalse(internet.can_send(MAN, BOB))
        self.assertEqual(self.send(BOB), '5001')

    def test_refused(self):
        """One recipient refused for good: reported, the other gets the mail once"""
        self.server.refuse = {EVE: '550 no such user'}
        self.send(BOB, EVE)
        internet.send_queue()
        self.due()
        internet.send_queue()
        self.assertEqual([m[1] for m in self.server.mails], [[BOB]])
        self.assertEqual(self.inbox(), ['Not delivered: Caf\xe9'])
        name, = self.files('inbox', '01B001')
        report = dict(mailstore.read_mail(os.path.join(mailstore.inbox(MAN), name)))
        self.assertIn(EVE + '\n550 no such user', report['b'])
        self.assertNotIn(BOB, report['b'])
        self.assertEqual((self.files('outbound'), len(self.files('failed', '01B001'))), ([], 1))

    def test_later(self):
        """Refused for now: only that recipient is tried again, and not before the time"""
        self.server.refuse = {EVE: '451 try later'}
        self.send(BOB, EVE)
        internet.send_queue()
        self.server.refuse = {}
        internet.send_queue()
        self.assertEqual([m[1] for m in self.server.mails], [[BOB]])
        self.due()
        internet.send_queue()
        self.assertEqual([m[1] for m in self.server.mails], [[BOB], [EVE]])
        self.assertEqual((self.files('outbound'), self.inbox()), ([], []))

    def test_no_server(self):
        """Tried again, reported after the last try"""
        self.send(BOB)
        self.server.close()
        with mock.patch.object(internet, 'TRIES_MAX', 2):
            internet.send_queue()
            (_, data), = internet.waiting()
            self.assertEqual((data['tries'], self.inbox()), (1, []))
            self.assertTrue(data['error'])
            self.due()
            internet.send_queue()
        self.assertEqual((internet.waiting(), self.inbox()), ([], ['Not delivered: Caf\xe9']))

    def test_wrong_password(self):
        """The mail waits until the account is corrected"""
        self.server.login = '535 wrong password'
        self.send(BOB)
        internet.send_queue()
        self.assertEqual((self.server.mails, self.inbox()), ([], []))
        self.server.login = '235 ok'
        self.due()
        internet.send_queue()
        self.assertEqual(len(self.server.mails), 1)

    def test_password_not_ascii(self):
        self.configure(self.server, 'smtp', password='gehe\xfcm')
        self.send(BOB)
        internet.send_queue()
        (_, data), = internet.waiting()
        self.assertGreater(data['next'], time.time())
        self.assertIn('failed: ', mbxmail.smtp_check(MAN))

    def test_server_hangs_up(self):
        """Nobody got the mail: all recipients are tried again"""
        self.server.refuse = {EVE: '421 closing'}
        self.send('%s, %s, c@example.net' % (BOB, EVE))
        internet.send_queue()
        self.assertEqual(self.server.mails, [])
        self.server.refuse = {}
        self.due()
        internet.send_queue()
        self.assertEqual([m[1] for m in self.server.mails], [[BOB, EVE, 'c@example.net']])

    def test_disk_full(self):
        """Who has the mail does not get it again when neither the state nor the report can be written"""
        self.server.refuse = {EVE: '550 no such user'}
        self.send(BOB, EVE)
        with mock.patch.object(mailstore, 'save_json', side_effect=OSError('disk full')), \
                mock.patch.object(mailstore, 'put', side_effect=OSError('disk full')), \
                self.assertLogs('elaine', 'ERROR'):
            internet.send_queue()
            internet.send_queue()
        later = time.time() + 2 * internet.RETRY_S
        with mock.patch.object(internet.time, 'time', lambda: later):
            internet.send_queue()
        self.assertEqual([m[1] for m in self.server.mails], [[BOB]])
        self.assertEqual((self.inbox(), self.files('outbound')), (['Not delivered: Caf\xe9'], []))

    def test_sent_while_listed(self):
        self.send(BOB)
        with mock.patch.object(mailstore, 'load_json', return_value={}):
            self.assertEqual(internet.waiting(), [])

    def test_no_password_in_clear_text(self):
        """With starttls, the default, a server without it gets no login"""
        self.configure(self.server, 'smtp', security=None)
        self.send(BOB)
        internet.send_queue()
        self.assertFalse([c for c in self.server.commands if c.startswith('AUTH')])
        self.assertEqual(len(internet.waiting()), 1)


class Fetching(Accounts):
    KINDS = (('imap', mailservers.Imap), ('pop3', mailservers.Pop3))

    def each(self, contents, **more):
        """A server of each kind with these mails, configured for the first user, with an empty spool"""
        for kind, make in self.KINDS:
            with self.subTest(kind=kind):
                for folder in ('fetch', 'inbox/01B001'):
                    for name in self.files(folder):
                        os.unlink(os.path.join(mailstore.directory(folder), name))
                server = self.start(make(contents))
                self.configure(server, 'fetch', protocol=kind, **more)
                yield server

    def test_new_mail_once(self):
        """The first look takes the newest, later ones each new mail"""
        for server in self.each([content(n) for n in range(1, 9)], initial=3):
            self.assertEqual(mailfetch.try_fetch(MAN), (3, ''))
            self.assertEqual(self.inbox(), ['mail 6', 'mail 7', 'mail 8'])
            self.assertEqual(mailfetch.try_fetch(MAN), (0, ''))
            server.add(content(9, '.dot\r\n' + 'x' * LONG_LINE))
            self.assertEqual(mailfetch.try_fetch(MAN), (1, ''))
            self.assertEqual(self.inbox()[3:], ['mail 9'])
            self.assertEqual([m[2] for m in server.mails], [set()] * 9)

    def test_empty_account(self):
        for server in self.each([]):
            self.assertEqual(mailfetch.try_fetch(MAN), (0, ''))
            server.add(content(1))
            self.assertEqual(mailfetch.try_fetch(MAN), (1, ''))

    def test_delete(self):
        """Only the mails taken are deleted"""
        for server in self.each([content(n) for n in (1, 2, 3)], initial=2, after='delete'):
            self.assertEqual(mailfetch.try_fetch(MAN), (2, ''))
            self.assertEqual([m[1] for m in server.mails], [content(1)])

    def test_delete_nothing_else(self):
        """What another mail program has marked as deleted stays, also without UIDPLUS"""
        for uidplus, left in ((True, 1), (False, 2)):
            server = self.start(mailservers.Imap([content(1), content(2)]))
            server.uidplus = uidplus
            server.mails[0][2].add(r'\Deleted')
            self.configure(server, 'fetch', protocol='imap', after='delete', initial=1, folder=str(uidplus))
            self.assertEqual(mailfetch.try_fetch(MAN), (1, ''))
            self.assertEqual(server.mails[0][0], 1)
            self.assertEqual(len(server.mails), left)

    def test_mark_later(self):
        """A mark the server does not accept is made at a later look; the mail does not come again"""
        server = self.start(mailservers.Imap([content(1), content(1)]))
        server.refuse_store = True
        self.configure(server, 'fetch', protocol='imap', after='delete')
        self.assertIn('cannot be marked', mailfetch.try_fetch(MAN)[1])
        server.refuse_store = False
        self.assertEqual(mailfetch.try_fetch(MAN), (0, ''))
        self.assertEqual((server.mails, self.inbox()), ([], ['mail 1']))

    def test_damaged_mail(self):
        """Left out at the third look, with a report; the mails after it come"""
        for server in self.each([content(1), content(2), content(3)]):
            server.broken = 2
            for _ in range(mailfetch.TROUBLE_LOOKS - 1):
                self.assertTrue(mailfetch.try_fetch(MAN)[1])
            self.assertEqual(mailfetch.try_fetch(MAN), (1, ''))
            self.assertEqual(sorted(self.inbox()), ['A mail could not be fetched', 'mail 1', 'mail 3'])
            self.assertEqual(mailfetch.try_fetch(MAN), (0, ''))

    def test_state_read_under_the_lock(self):
        """A look that waits for its turn must not go by an old state"""
        server = self.start(mailservers.Imap([content(1)]))
        self.configure(server, 'fetch', protocol='imap')
        locked = mailfetch._locked

        @contextlib.contextmanager
        def after_another_look(man):
            with mock.patch.object(mailfetch, '_locked', locked):
                mailfetch.fetch(MAN, internet.fetch_account(MAN))
            with locked(man):
                yield
        with mock.patch.object(mailfetch, '_locked', after_another_look):
            self.assertEqual(mailfetch.try_fetch(MAN), (0, ''))

    def test_seen(self):
        server = self.start(mailservers.Imap([content(1)]))
        self.configure(server, 'fetch', protocol='imap', after='seen')
        mailfetch.try_fetch(MAN)
        self.assertEqual(server.mails[0][2], {r'\Seen'})

    def test_numbered_anew(self):
        """After another UIDVALIDITY all mails not taken before come, not those the first look left"""
        server = self.start(mailservers.Imap([content(n, days=30) for n in (1, 2, 3)]))
        self.configure(server, 'fetch', protocol='imap', initial=2)
        mailfetch.try_fetch(MAN)
        server.renumber()
        for number in (4, 5, 6):
            server.add(content(number))
        self.assertEqual(mailfetch.try_fetch(MAN), (3, ''))
        self.assertEqual(mailfetch.try_fetch(MAN), (0, ''))
        self.assertEqual(self.inbox(), ['mail %d' % n for n in range(2, 7)])

    def test_interrupted(self):
        """An error at the second mail: the next look goes on there and leaves the older ones"""
        for _ in self.each([content(n) for n in range(1, 6)], initial=3):
            put, calls = mailstore.put, []

            def failing(*arguments, put=put, calls=calls):
                calls.append(1)
                if len(calls) == 2:  # noqa: PLR2004
                    raise OSError('disk full')
                return put(*arguments)
            with mock.patch.object(mailstore, 'put', failing):
                self.assertEqual(mailfetch.try_fetch(MAN), (0, 'disk full'))
            self.assertEqual(mailfetch.try_fetch(MAN), (2, ''))
            self.assertEqual(self.inbox(), ['mail 3', 'mail 4', 'mail 5'])

    def test_errors(self):
        for _ in self.each([], password='wrong'):
            taken, error = mailfetch.try_fetch(MAN)
            self.assertEqual(taken, 0)
            self.assertIn('wrong password', error)
            self.assertEqual(mailfetch.last_look(MAN)['error'], error)
        for server in self.each([], security=None):
            self.assertTrue(mailfetch.try_fetch(MAN)[1])
            self.assertFalse([c for c in server.commands if 'secret' in c])
        self.assertEqual(mailfetch.try_fetch(OTHER), (0, None))

    def test_poller(self):
        """Each account at its interval"""
        server = self.start(mailservers.Imap([content(1)]))
        self.configure(server, 'fetch', protocol='imap', interval=10)
        poller = mailfetch.Poller()
        with mock.patch.object(mailfetch.time, 'monotonic', return_value=100.0) as clock:
            poller.step()
            server.add(content(2))
            poller.step()
            self.assertEqual(self.inbox(), ['mail 1'])
            clock.return_value = 111.0
            poller.step()
        self.assertEqual(self.inbox(), ['mail 1', 'mail 2'])


class Settings(Accounts):
    def account(self, section, **entry):
        with open(self.file, 'w') as f:
            json.dump({'01b001': {section: entry}}, f)
        return (internet.smtp_account if section == 'smtp' else internet.fetch_account)(MAN)

    def test_defaults(self):
        server, address = self.account('smtp', host='h', user=ME)
        self.assertEqual((server.port, server.security, server.verify_tls), (587, 'starttls', True))
        self.assertEqual(address, ME)
        self.assertEqual(self.account('smtp', host='h', user=ME, security='ssl')[0].port, 465)
        for protocol, port, security in (('imaps', 993, 'ssl'), ('imap', 143, 'starttls'),
                                         ('pop3s', 995, 'ssl'), ('pop3', 110, 'starttls')):
            account = self.account('fetch', host='h', protocol=protocol)
            self.assertEqual((account.server.port, account.server.security), (port, security))

    def test_wrong(self):
        for section, entry in (('smtp', {}), ('smtp', {'host': 'h', 'user': 'x'}), ('fetch', {'host': 'h'}),
                               ('smtp', {'host': 'h', 'user': ME, 'security': 'tls'}),
                               ('fetch', {'host': 'h', 'protocol': 'imaps', 'interval': 1})):
            with self.subTest(entry=entry), self.assertRaises(internet.ConfigError):
                self.account(section, **entry)


class Program(Accounts):
    def run_program(self, *arguments):
        """(output, exit code) of mbxmail.py"""
        out, code = io.StringIO(), 0
        with mock.patch.object(sys, 'argv', ['mbxmail.py', *arguments]), contextlib.redirect_stdout(out):
            try:
                mbxmail.main()
            except SystemExit as end:
                code = end.code
        return out.getvalue(), code

    def test_check_and_status(self):
        server = self.start(mailservers.Imap([content(1)]))
        self.configure(server, 'fetch', protocol='imap')
        out, code = self.run_program('check', 'user1')
        self.assertEqual((out, code), ('01B001 user1\n  sending: none\n  fetching: ok, 1 new\n', 0))
        self.assertIn('01B001 Internet mail: last look ', self.run_program('status')[0])
        self.configure(self.start(mailservers.Smtp()), 'smtp')
        self.assertIn('sending: ok, as ' + ME, self.run_program('check')[0])
        self.assertEqual(mail.refusal(MAN, 'x', [BOB]), None)
        internet.queue(MAN, 'x', {'t': BOB}, [BOB])
        self.assertIn('01B001 to %s: is being sent' % BOB, self.run_program('status')[0])
        self.configure(server, 'fetch', protocol='imap', password='wrong')
        self.assertEqual(self.run_program('check')[1], 1)


class Names(unittest.TestCase):
    def test_comma_in_an_encoded_name(self):
        """The sender as shown can be answered"""
        message = mailfile.parse(b'From: =?utf-8?q?Doe=2C_J=C3=B6rg?= <j@example.net>\n\nx')
        shown = mailfile.header(message, 'from')
        self.assertEqual(shown, '"Doe, J\xf6rg" <j@example.net>')
        self.assertEqual(mailstore.recipients(shown), ['j@example.net'])


if __name__ == '__main__':
    unittest.main()
