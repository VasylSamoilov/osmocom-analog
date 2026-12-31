#!/usr/bin/env python3
"""Accounts with another provider at the mail gateway: python3 -m unittest test_ownmail

The requests are those the ROM code of the Palm i705's MultiMail 1.0 makes for made-up accounts and mails."""
import base64
import os
import socket
import threading
import time
import unittest
from unittest import mock
from urllib.parse import quote

import internet
import mailfile
import mailservers
import ownmail
import test_mmbusiness

GET_MAIL = '1n=30%02%02%02'
GET_MAIL_HAS = '1n=30%022%035%041%041%043%04{}%02%02'
GET_MAIL_AFTER = '1n=30%022%032%041%04{}%043%02%02'
GET_MAIL_UNREAD = '1n=30%021%031%032%034%041%042%032%035%041%041%043%04{}%02%02'
SEND = '1s=%02c%40example.com%02%02%02Hi%022%040%045%040%040%04%04Hello%04'
MORE = '1c=3{}%020%02{}%02{}'
DELETE = '1d=3{}'
LONG = 'line of the text\r\n' * 200
TLS_HANDSHAKE = 0x16


class Pop3(mailservers.Pop3):
    def read(self, stream):
        """TOP answers like RETR"""
        command = super().read(stream)
        return 'RETR ' + command.split()[1] if (command or '').startswith('TOP ') else command


class Imap(mailservers.Imap):
    def _uid(self, argument):
        if argument == 'SEARCH UNSEEN':
            unread = [str(uid) for uid, _, flags in self.mails if not flags]
            return mailservers.lines('* SEARCH ' + ' '.join(unread))
        return super()._uid(argument)


def mail(number, text='text\r\n', minute=0, date=True):
    dated = 'Date: Thu, 31 Dec 2026 10:%02d:33 +0200\r\n' % minute if date else ''
    return ('From: Bob <bob@example.com>\r\nTo: user1@example.org\r\nCc: carol@example.com\r\n'
            'Subject: mail %d\r\n%s\r\n%s' % (number, dated, text)).encode()


class Own(test_mmbusiness.Business):
    """both() yields once for each kind of server, with what its ids begin with"""

    def setUp(self):
        super().setUp()
        patcher = mock.patch.object(ownmail, 'SECURITY', internet.NONE)
        patcher.start()
        self.addCleanup(patcher.stop)

    def serve(self, kind, contents):
        server = {ownmail.POP3: Pop3, ownmail.IMAP: Imap}[kind](contents)
        self.addCleanup(server.close)
        self.port(kind, server.port)
        self.kind, self.server = kind, server
        return server

    def port(self, kind, port):
        patcher = mock.patch.dict(internet.FETCH_PORTS, {(kind, False): port, (kind, True): port})
        patcher.start()
        self.addCleanup(patcher.stop)

    def both(self, *contents):
        for kind in (ownmail.POP3, ownmail.IMAP):
            self.serve(kind, contents)
            yield 'id' if kind == ownmail.POP3 else ''

    def own(self, request, *values, password=mailservers.PASSWORD, host='127.0.0.1'):
        texts = [mailservers.USER, password, 'user1@example.org', 'User One', host]
        kind = '3' if self.kind == ownmail.POP3 else '4'
        fields = ['1GUID0001', kind, *(base64.b64encode(text.encode()).decode() for text in texts), '']
        return self.ask(request, *values, account='m=%s&' % quote('\x01'.join(fields)))

    def fetched(self, request, *values):
        status, kind, count, *messages = self.own(request, *values).split('\x02')
        self.assertEqual((status, kind, int(count)), ('0', '1', len(messages)))
        return [message.split('\x03') for message in messages]


class Fetch(Own):
    def test_message(self):
        for prefix in self.both(mail(1)):
            (*fields, part), = self.fetched(GET_MAIL)
            date = ownmail.palm_date(mailfile.parse(mail(1)))
            self.assertEqual(date % 60, 0)
            self.assertEqual(fields, [prefix + '1', '1', 'Bob <bob@example.com>', '', 'user1@example.org',
                                      'carol@example.com', str(date), 'mail 1'])
            self.assertEqual(part.split('\x04'), ['2', '4', '4', '4', '0', '', 'text', '0'])

    def test_long_text(self):
        """The first bytes, then the rest from the start that the part names"""
        whole = LONG.replace('\r\n', '\n').rstrip()
        for prefix in self.both(mail(1, LONG)):
            part = self.fetched(GET_MAIL)[0][-1].split('\x04')
            self.assertEqual(part, ['2', str(len(whole)), '512', '512', '0', '', whole[:512], '1'])
            status, more, further = self.own(MORE, prefix + '1', 512, 1000).split('\x02')
            self.assertEqual((status, more, further), ('0', whole[512:1512], '1'))
            status, more, further = self.own(MORE, prefix + '1', 1512, 5128).split('\x02')
            self.assertEqual((status, more, further), ('0', whole[1512:], '0'))
            self.assertEqual(self.own(MORE, prefix + '9', 0, 10), '5003')

    def test_not_twice(self):
        """Newest first, without those the Palm has"""
        for prefix in self.both(*map(mail, range(1, 13))):
            ids = [message[0] for message in self.fetched(GET_MAIL)]
            self.assertEqual(ids, [prefix + str(n) for n in range(12, 0, -1)])
            has = ';'.join(prefix + str(n) for n in range(2, 13)) + ';'
            self.assertEqual([message[0] for message in self.fetched(GET_MAIL_HAS, has)], [prefix + '1'])

    def test_after_date(self):
        """A POP3 account with many mails on the Palm: those after the newest it has, the oldest first. The
        date is that of the mail in full minutes and one second."""
        self.serve(ownmail.POP3, [mail(1, minute=1), mail(2, minute=5), mail(3, date=False),
                                  mail(4, minute=9), mail(5, minute=7)])
        date = ownmail.palm_date(mailfile.parse(mail(2, minute=5)))
        self.assertEqual([message[0] for message in self.fetched(GET_MAIL_AFTER, date + 1)], ['id4', 'id5'])

    def test_no_date(self):
        for _ in self.both(mail(1, date=False)):
            self.assertEqual(self.fetched(GET_MAIL)[0][6], '')

    def test_unread(self):
        server = self.serve(ownmail.IMAP, [mail(1), mail(2), mail(3)])
        server.mails[1][2].add(r'\Seen')
        self.assertEqual([message[0] for message in self.fetched(GET_MAIL_UNREAD, '1;')], ['3'])
        self.assertEqual(server.mails[2][2], set())

    def test_answer_size(self):
        for _ in self.both(*(mail(n, LONG) for n in range(40))):
            self.assertGreater(len(self.fetched(GET_MAIL)), 10)

    def test_slow_server(self):
        """What was read in time is delivered"""
        for _ in self.both(mail(1), mail(2)):
            with mock.patch('mmgateway.READING_S', -1):
                self.assertEqual(len(self.fetched(GET_MAIL)), 1)


class Server(Own):
    def test_delete(self):
        """All with one connection"""
        for prefix in self.both(mail(1), mail(2), mail(3)):
            answer = self.own_all('1d=3%s1&2d=3%s3&3d=3%s9' % ((prefix,) * 3))
            self.assertEqual(answer, ['0'] * 3)
            self.assertEqual([uid for uid, *_ in self.server.mails], [2])
            self.assertEqual(sum(c.startswith('USER') or ' LOGIN ' in c for c in self.server.commands), 1)

    def own_all(self, actions):
        with mock.patch.object(self, 'ask', lambda request, account: account + request):
            post = self.own(actions)
        fields = test_mmbusiness.mmgateway.answer(test_mmbusiness.MAN, post.encode()).decode().split('\x01')
        return fields[2::2]

    def test_nothing_kept(self):
        """No mail in the mailboxes here, and the password neither in a file nor in the log"""
        for prefix in self.both(mail(1), mail(2)):
            with self.assertLogs('elaine') as logged:
                self.own(GET_MAIL)
                self.own(MORE, prefix + '1', 0, 10)
                self.own(DELETE, prefix + '1')
                self.own(SEND)
                self.assertEqual(self.own(GET_MAIL, password='wrong-one'), '5000')
                self.server.close()
                self.assertEqual(self.own(GET_MAIL), '5004')
            everything = '\n'.join(logged.output)
            for folder, _, names in os.walk(self.spool):
                for name in names:
                    with open(os.path.join(folder, name), encoding='latin-1') as stored:
                        everything += stored.read()
            for password in (mailservers.PASSWORD, 'wrong-one'):
                self.assertNotIn(password, everything)
                self.assertNotIn(base64.b64encode(password.encode()).decode(), everything)
            self.assertEqual(self.files('inbox', '%06X' % test_mmbusiness.MAN), [])
            self.assertEqual(self.files('sent'), [])

    def test_password_not_sendable(self):
        self.serve(ownmail.IMAP, [])
        self.assertEqual(self.own(GET_MAIL, password='p\u00e4ss'), '5000')

    def test_no_server_name(self):
        for _ in self.both():
            self.assertEqual(self.own(GET_MAIL, host=''), '5004')

    def test_send_refused(self):
        for _ in self.both():
            self.assertEqual(self.own(SEND), '5002')
            self.assertEqual(self.server.commands, [])

    def listen(self, serve):
        listener = socket.create_server(('127.0.0.1', 0))
        self.addCleanup(listener.close)
        self.kind = ownmail.POP3
        self.port(ownmail.POP3, listener.getsockname()[1])
        threading.Thread(target=serve, args=(listener,), daemon=True).start()

    def test_hanging_server(self):
        self.listen(lambda _: None)
        with mock.patch.object(ownmail, 'ANSWER_S', 0.2), mock.patch.object(internet, 'TIMEOUT_S', 1):
            start = time.monotonic()
            self.assertEqual(self.own(GET_MAIL), '5004')
            self.assertLess(time.monotonic() - start, 0.9)

    def test_only_tls(self):
        """The connection begins with TLS: a server without it gets no password"""
        received = []

        def serve(listener):
            connection, _ = listener.accept()
            with connection:
                received.append(connection.recv(100))
        self.listen(serve)
        with mock.patch.object(ownmail, 'SECURITY', internet.SSL):
            self.assertEqual(self.own(GET_MAIL), '5004')
        self.assertEqual(received[0][0], TLS_HANDSHAKE)


if __name__ == '__main__':
    unittest.main()
