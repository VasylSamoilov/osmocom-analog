#!/usr/bin/env python3
"""Unit tests of the mail exchange on a scratch spool: python3 -m unittest test_mail"""
import base64
import contextlib
import io
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock
from urllib.parse import quote

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ctp  # noqa: E402
import elaine  # noqa: E402
import mail  # noqa: E402
import mailstore  # noqa: E402
import mailtext  # noqa: E402
import mmgateway  # noqa: E402
import settings  # noqa: E402
from bitstream import BitReader, BitWriter  # noqa: E402

MAN, OTHER = 0x01B001, 0x01B002
STRANGER = 'nobody@mobitex.local'
ACCOUNTS = {'01': {'man': MAN, 'user': 'user1', 'pw_md5': None},
            '02': {'man': OTHER, 'user': 'user2', 'pw_md5': None}}
CLIENT_MAX = 10000            # bytes of an answer MultiMail reads
NOTICE_MAX = 512              # bytes of a notice after its MIME type
ONE_MEGABYTE = 1 << 20
SHORT = 'From: a@example.org\nSubject: %s\n\n%s\n'
FILE, ANNOUNCED, FETCHED, CONFIRMED = 'file', 'announced', 'fetched', 'confirmed'


class Spool(unittest.TestCase):
    """A scratch spool with two users"""

    def setUp(self):
        self.spool = tempfile.mkdtemp(prefix='elaine-test-')
        self.addCleanup(shutil.rmtree, self.spool)
        for name, value in (('SPOOL', self.spool), ('DOMAIN', 'mobitex.local'), ('LISTEN', ('127.0.0.1', 0))):
            patch = mock.patch.object(settings, name, value)
            patch.start()
            self.addCleanup(patch.stop)
        with open(os.path.join(self.spool, 'accounts.json'), 'w') as f:
            json.dump(ACCOUNTS, f)

    def add(self, name, content, man=MAN):
        """A mail file in the inbox, old enough to be complete"""
        path = os.path.join(mailstore.inbox(man), name)
        with open(path, 'wb') as f:
            f.write(content if isinstance(content, bytes) else content.encode())
        os.utime(path, (time.time() - 60,) * 2)

    def files(self, *parts):
        return sorted(os.listdir(mailstore.directory(*parts)))

    def multimail(self, *actions, man=MAN):
        """The data of each action of an answer to MultiMail"""
        post = 'm=1&' + '&'.join('%d%s=%s' % (i, letter, quote(value.encode('latin-1')))
                                 for i, (letter, value) in enumerate(actions, 1))
        body = mmgateway.answer(man, post.encode())
        self.assertLessEqual(len(body), CLIENT_MAX)
        fields = body.decode('latin-1').split('\x01')
        self.assertEqual(fields[0], '0')
        return fields[2::2]

    def get_mail(self, has=()):
        """Get Mail of a client that holds these ids: [(id, sender, subject, text)]"""
        ids = ''.join('%d;' % i for i in has)
        bound = '2\x035\x041\x041\x041\x04' + ids if has else '2\x034\x041\x042\x04'
        return self.messages(self.multimail(('n', '30\x02%s\x02\x02' % bound))[0])

    def fetch(self, uid):
        """The fetch that follows a new mail notice"""
        return self.messages(self.multimail(('n', '1\x022\x035\x041\x042\x041\x04%d;\x02\x02' % uid))[0])

    def messages(self, data):
        status, _, count, *messages = data.split('\x02')
        self.assertEqual((status, int(count)), ('0', len(messages)))
        fields = [m.split('\x03') for m in messages]
        return [(int(f[0]), f[3], f[8], f[9].split('\x04')[6]) for f in fields]

    def send_multimail(self, to, text='hello', subject='Test'):
        part = '\x04'.join(['0', '5', '0', '0', '0', '', text])
        return self.multimail(('s', '\x02'.join(['', to, '', '', subject, part])))[0]

    def imessenger(self, *sends, word=0, long=1, man=MAN):
        """The reply to Check & Send with these outgoing mails [(tag, value)]"""
        body = ctp.MailBody(0, 0, 0, 0, word, long, sends=[mailtext.encode(mailtext.join(s)) for s in sends])
        with mock.patch.object(ctp, 'mail_response', lambda records, count, flags=0: (records, count, flags)):
            return mail.answer(man, body)

    def received(self, records):
        return [dict(mailtext.fields(mailtext.decode(r.data))) for r in records if isinstance(r, ctp.NewMail)]


class Server(Spool):
    """The notices, with a pipe in place of the base's FIFO"""

    def setUp(self):
        super().setUp()
        self.server = elaine.Server()
        self.addCleanup(self.server.sock.close)
        mmgateway.add_unit(MAN)

    def notices(self, base_reads=True):
        """The lines the base gets, or none with a base that has just gone"""
        reader, writer = os.pipe()
        if not base_reads:
            os.close(reader)
        with mock.patch.object(settings, 'BASE_FIFO', 'fifo'), \
                mock.patch.object(elaine.os, 'open', lambda *_: os.dup(writer)):
            with contextlib.suppress(BrokenPipeError):
                self.server.send_notices()
        os.close(writer)
        if not base_reads:
            return []
        with os.fdopen(reader, 'rb') as lines:
            return lines.read().decode().splitlines()


class Faults(Server):
    """One bad mail, file or datagram costs only itself"""

    def test_long_mail_first_get_mail(self):
        self.add('1.txt', SHORT % ('long', 'x' * 12000))
        self.add('2.txt', SHORT % ('short', 'second'))
        long = self.get_mail()
        self.assertEqual([m[2] for m in long], ['long'])
        self.assertRegex(long[0][3], r'x\n\[9\d\d\d of 12000 characters\]$')
        cut = int(re.search(r'\[(\d+) of', long[0][3])[1])
        self.assertEqual(long[0][3].count('x'), cut)
        self.assertEqual([m[2:] for m in self.get_mail([long[0][0]])], [('short', 'second')])

    def test_long_mail_after_notice(self):
        self.add('1.txt', SHORT % ('long', 'x' * 12000))
        self.assertEqual(len(self.notices()), 1)
        self.assertIn(' of 12000 characters]', self.fetch(1)[0][3])

    def test_long_headers(self):
        self.add('1.txt', SHORT % ('s' * 12000, 'text'))
        self.assertEqual(self.get_mail()[0][3], 'text')

    def test_missing_file(self):
        for name in ('1.txt', '2.txt'):
            self.add(name, SHORT % (name, 'text'))
        self.assertEqual(len(self.get_mail()), 2)
        gone = next(x for x in self.files('delivered', '%06X' % MAN) if x.endswith('1.txt'))
        os.unlink(os.path.join(mailstore.delivered(MAN), gone))
        self.assertEqual(self.fetch(1), [])
        self.assertEqual([m[2] for m in self.get_mail()], ['2.txt'])

    def test_missing_file_imessenger(self):
        for name in ('1.txt', '2.txt'):
            self.add(name, SHORT % (name, 'text'))
        self.assertEqual(self.imessenger()[1], 2)
        gone = next(x for x in self.files('delivered', '%06X' % MAN) if x.endswith('1.txt'))
        os.unlink(os.path.join(mailstore.delivered(MAN), gone))
        for _ in range(2):    # the reply did not arrive whole: once more
            records, count, _ = self.imessenger(long=2)
            self.assertEqual((count, self.received(records)[0]['s']), (1, '2.txt'))

    def test_unreadable_mail(self):
        """A folder in the inbox stands for a file that cannot be read"""
        for get in (self.get_mail, lambda: self.received(self.imessenger()[0]), self.notices):
            os.mkdir(os.path.join(mailstore.inbox(MAN), '1.txt'))
            self.add('2.txt', SHORT % ('good', 'text'))
            self.assertEqual(len(get()), 1)
            self.assertEqual(self.files('inbox', '%06X' % MAN), [] if get != self.notices else ['1.txt'])
            shutil.rmtree(os.path.join(mailstore.inbox(MAN), '1.txt'), ignore_errors=True)

    def test_same_name_twice(self):
        self.add('mail.txt', SHORT % ('first', 'one'))
        self.get_mail()
        self.add('mail.txt', SHORT % ('second', 'two'))
        self.assertEqual([m[2:] for m in self.get_mail()], [('first', 'one'), ('second', 'two')])

    def test_same_name_twice_imessenger(self):
        self.add('mail.txt', SHORT % ('first', 'one'))
        self.imessenger()
        self.add('mail.txt', SHORT % ('second', 'two'))
        records = self.imessenger(long=2)[0]
        self.assertEqual([m['s'] for m in self.received(records)], ['first', 'second'])

    def test_notice_not_written(self):
        self.add('1.txt', SHORT % ('hello', 'text'))
        self.assertEqual(self.notices(base_reads=False), [])
        self.assertEqual(self.files('inbox', '%06X' % MAN), ['1.txt'])
        self.assertEqual(len(self.notices()), 1)
        self.assertEqual(self.files('inbox', '%06X' % MAN), [])


def datagram(url, post=b''):
    """A web request in the clear as it comes from the base"""
    w = BitWriter()
    w.put(1, 1)
    w.uintv(0)
    w.align()
    for value in (ctp.VERSION, ctp.CMD_URL, 0x8001):
        w.uintv(value)
    w.put(0, 1)
    for value in (0, 0, 1, 0):
        w.uintv(value)
    w.put(1, 1)
    w.put(0, 3)               # http://
    w.put(0, 1)
    w.put_bytes(url.encode() + b'\0')
    w.put(1, 1)
    for value in (ctp.EXT_CONVERT_TO, 1, ctp.CONV_NONE, 0):
        w.put(value, 8)
    w.uintv(0)
    w.uintv(0)
    w.put(1 if post else 0, 1)
    if post:
        w.uintv(len(post))
        w.align()
        w.put_bytes(post)
    return MAN.to_bytes(4, 'big') + bytes([0x50, 0, 0, 0]) + w.getvalue()


class Process(Spool):
    """elaine.py as a program"""

    def start(self, **environment):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as free:
            free.bind(('127.0.0.1', 0))
            port = free.getsockname()[1]
        variables = {'PATH': os.environ['PATH'], 'ELAINE_SPOOL': self.spool, 'ELAINE_WEB': '0',
                     'ELAINE_LISTEN': '127.0.0.1:%d' % port, 'PYTHONDONTWRITEBYTECODE': '1', **environment}
        process = subprocess.Popen([sys.executable, '-u', os.path.join(HERE, 'elaine.py')], env=variables,
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.addCleanup(process.communicate)
        self.addCleanup(process.kill)
        self.assertIn('listening', process.stdout.readline())
        palm = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(palm.close)
        palm.settimeout(3)
        palm.connect(('127.0.0.1', port))
        return process, palm

    def log(self, process):
        process.kill()
        return process.stdout.read()

    def test_broken_request(self):
        """An error in one request does not end the server"""
        process, palm = self.start()
        palm.send(datagram('[broken/'))
        palm.send(b'\x40')
        palm.send(b'\x40' + bytes(40))
        palm.send(datagram('test.mobitex/echo'))
        try:
            self.assertTrue(palm.recv(ONE_MEGABYTE))
        except (socket.timeout, ConnectionRefusedError):
            self.fail('no answer:\n' + self.log(process))

    def test_error_in_a_step(self):
        """Logged with its trace, the server goes on"""
        server = elaine.Server()
        self.addCleanup(server.sock.close)
        with self.assertLogs('elaine', 'ERROR') as logged:
            server.attempt('request', lambda data: data[5], b'')
        self.assertIn('IndexError', logged.output[0])

    def exchange(self, **environment):
        """The log of a Get Mail with one mail"""
        self.add('1.txt', SHORT % ('hello', 'secret words'))
        process, palm = self.start(**environment)
        palm.send(datagram(mmgateway.HOST + ':81', b'm=1&1n=30%022%034%041%042%02%02'))
        self.assertIn(b'secret words', palm.recv(ONE_MEGABYTE))
        return self.log(process)

    def test_log(self):
        """Time and URL on the lines, no contents and no hex dump"""
        text = self.exchange()
        self.assertRegex(text, r'(?m)^\d\d:\d\d:\d\d   url=http://%s:81$' % re.escape(mmgateway.HOST))
        self.assertRegex(text, r'(?m)^\d\d:\d\d:\d\d   MultiMail: mail to the Palm: 1.txt id 1$')
        for word in ('secret', 'hello', b'secret'.hex(), 'post='):
            self.assertNotIn(word, text)

    def test_log_debug(self):
        self.assertIn(b'secret'.hex(), self.exchange(ELAINE_DEBUG='1'))


class Recipients(Spool):
    """Mail from the Palms is accepted only when every recipient is one of ours"""
    REFUSED = [STRANGER, 'nobody', 'user2@example.org', 'user2, ' + STRANGER,
               '"Two, User" <user2>; user@example.org', '']
    ACCEPTED = ['user2', 'USER2@Mobitex.Local', '01b002@mobitex.local', '"Two, User" <user2@mobitex.local>']

    def assert_stored(self, count):
        self.assertEqual((len(self.files('inbox', '%06X' % OTHER)), len(self.files('sent'))), (count, count))

    def test_multimail(self):
        for to in self.REFUSED:
            self.assertEqual(self.send_multimail(to), '5001', to)
        self.assert_stored(0)
        for number, to in enumerate(self.ACCEPTED, 1):
            self.assertEqual(self.send_multimail(to), '0', to)
            self.assert_stored(number)

    def test_imessenger(self):
        for to in self.REFUSED:
            (ack,), _, _ = self.imessenger([('t', to), ('s', 'Test'), ('b', 'hello')])
            self.assertEqual(ack.code, mail.ERR_UNKNOWN_RECIPIENT, to)
        self.assert_stored(0)
        for number, to in enumerate(self.ACCEPTED, 1):
            (ack,), _, _ = self.imessenger([('t', to), ('s', 'Test'), ('b', 'hello')])
            self.assertEqual(ack.code, 0, to)
            self.assert_stored(number)

    def test_several(self):
        self.assertEqual(self.send_multimail('user1; user2; 01B002@mobitex.local'), '0')
        self.assert_stored(1)
        self.assertEqual(len(self.files('inbox', '%06X' % MAN)), 1)

    def test_too_long(self):
        text = 'x' * (settings.SEND_MAX + 1)
        self.assertEqual(self.send_multimail('user2', text), '5002')
        self.assertEqual(self.imessenger([('t', 'user2'), ('b', text)])[0][0].code, mail.ERR_TOO_BIG)
        self.assert_stored(0)

    def test_repeat(self):
        """The same mail again after a lost answer is accepted and stored once"""
        for _ in range(2):
            self.assertEqual(self.send_multimail('user2'), '0')
            self.assert_stored(1)
        later = time.time() + 3600
        with mock.patch.object(mmgateway.time, 'time', lambda: later):
            self.assertEqual(self.send_multimail('user2'), '0')
        self.assert_stored(2)

    def test_repeat_of_two(self):
        """Two mails in one request, the answer lost: each is stored once"""
        part = '\x04'.join(['0', '5', '0', '0', '0', '', 'text'])
        sends = [('s', '\x02'.join(['', 'user2', '', '', subject, part])) for subject in 'AB']
        for _ in range(2):
            self.assertEqual(self.multimail(*sends), ['0', '0'])
        self.assert_stored(2)

    def test_palm_without_account(self):
        """A Palm that has asked for mail is known by its MAN"""
        self.assertIsNone(mailstore.local_man('01b003@mobitex.local'))
        self.imessenger(man=0x01B003)
        self.assertEqual(mailstore.local_man('01b003@mobitex.local'), 0x01B003)

    def test_between_palms(self):
        """Characters of code page 1252 arrive as they were sent; the stored file has them in UTF-8"""
        text = 'caf\xe9 \x93quoted\x94 \x85'
        self.assertEqual(self.send_multimail('user2', text, 'na\xefve'), '0')
        name, = self.files('inbox', '%06X' % OTHER)
        with open(os.path.join(mailstore.inbox(OTHER), name), encoding='utf-8') as f:
            self.assertIn('caf\u00e9 \u201cquoted\u201d \u2026', f.read())
        record, = self.received(self.imessenger(man=OTHER)[0])
        self.assertEqual((record['f'], record['s'], record['b']), ('user1@mobitex.local', 'na\xefve', text))


class States(Server):
    """The state of the mails, and mbxmail.py"""

    def run_mbxmail(self, *arguments, stdin=b''):
        """(exit code or message, output)"""
        import mbxmail
        out, code = io.StringIO(), 0
        with mock.patch.object(sys, 'argv', ['mbxmail.py', *arguments]), contextlib.redirect_stdout(out), \
                mock.patch.object(sys, 'stdin', mock.Mock(buffer=io.BytesIO(stdin))):
            try:
                mbxmail.main()
            except SystemExit as end:
                code = end.code
        return code, out.getvalue()

    def entry(self, uid=1):
        return mmgateway.load(MAN)['mails'][uid]

    def shift(self, seconds, uid=1):
        """Moves what happened to a mail into the past"""
        path = mailstore.state_path(MAN, 'mm.json')
        state = mailstore.load_json(path)
        for key in (ANNOUNCED, FETCHED):
            if key in state['mails'][str(uid)]:
                state['mails'][str(uid)][key] -= seconds
        mailstore.save_json(path, state)

    def test_announce_fetch(self):
        self.add('1.txt', SHORT % ('hello', 'text'))
        line, = self.notices()
        start = 'TEXTHEX %06X %s' % (MAN, b'\x02rfc822/message\x001\0\0\0\0\0a@example.org\0hello\0'.hex())
        self.assertTrue(line.startswith(start), line)
        self.assertEqual(set(self.entry()), {FILE, ANNOUNCED})
        self.assertRegex(self.run_mbxmail('status')[1],
                         r'(?m)^01B001 id 1   announced \d\d:\d\d, not fetched$')
        self.shift(45)
        self.assertEqual(self.fetch(1), [(1, 'a@example.org', 'hello', 'text')])
        self.assertIn(' (45 s)', self.run_mbxmail('status')[1])
        self.assertEqual([m[0] for m in self.get_mail()], [1])
        self.assertEqual(self.get_mail([1]), [])
        self.assertEqual(set(self.entry()), {FILE, ANNOUNCED, FETCHED, CONFIRMED})
        self.assertEqual(self.get_mail(), [])

    def test_get_mail_and_delete(self):
        self.add('1.txt', SHORT % ('hello', 'text'))
        self.assertEqual([m[0] for m in self.get_mail()], [1])
        self.assertEqual(set(self.entry()), {FILE, FETCHED})
        self.assertEqual(self.multimail(('d', '11'), ('d', '199')), ['0', '0'])
        self.assertIn(CONFIRMED, self.entry())
        self.assertEqual(self.get_mail(), [])

    def test_late(self):
        """Late only after a notice that was alone"""
        self.add('1.txt', SHORT % ('hello', 'text'))
        self.notices()
        self.shift(480)
        self.fetch(1)
        self.assertIn(' (8 min), late', self.run_mbxmail('status')[1])
        self.add('2.txt', SHORT % ('hello', 'text'))
        self.notices()
        self.shift(100, 2)
        self.assertNotIn('late', self.run_mbxmail('status')[1])

    def test_announce_again(self):
        self.add('1.txt', SHORT % ('hello', 'text'))
        first = self.notices()
        self.shift(600)
        with open(mmgateway.request_path(MAN, 1), 'w'):
            pass
        self.assertEqual(self.notices(base_reads=False), [])
        self.assertEqual(self.files('announce'), ['01B001-1'])
        self.assertEqual(self.notices(), first)
        self.assertEqual(self.files('announce'), [])
        self.assertLess(time.time() - self.entry()[ANNOUNCED], 60)
        self.assertEqual(self.notices(), [])

    def test_announce_refused(self):
        import mbxmail
        self.add('1.txt', SHORT % ('hello', 'text'))
        self.notices()
        self.assertIn('no mail with id 9', self.run_mbxmail('announce', 'user1', '9')[0])
        with mock.patch.object(mbxmail, 'ANNOUNCE_WAIT_S', 0):
            self.assertIn('Not announced', self.run_mbxmail('announce', 'user1', '1')[0])
        self.assertEqual(self.files('announce'), [])
        self.get_mail([1])
        self.assertIn('on the Palm already', self.run_mbxmail('announce', '01B001', '1')[0])

    def test_state_of_before(self):
        """A state file of another form is not used; the id counter goes on"""
        with open(mailstore.state_path(MAN, 'mm.json'), 'w') as f:
            json.dump({'7': 'old.txt'}, f)
        with open(mailstore.state_path(MAN, 'msgid'), 'w') as f:
            f.write('7')
        self.assertEqual(self.get_mail(), [])
        self.add('1.txt', SHORT % ('hello', 'text'))
        self.assertEqual([m[0] for m in self.get_mail()], [8])

    def test_confirmed_kept(self):
        """The state does not grow with the mails the Palm holds"""
        for i in range(25):
            self.add('%02d.txt' % i, SHORT % ('hello', 'text'))
        self.get_mail(range(1, 100))
        self.get_mail(range(1, 100))
        self.assertEqual(sorted(mmgateway.load(MAN)['mails']), list(range(6, 26)))

    def test_status(self):
        self.imessenger(man=OTHER)
        self.add('1.txt', SHORT % ('a', 'text'), OTHER)
        self.add('1.txt', SHORT % ('b', 'text'))
        self.notices()
        self.get_mail([5])
        code, text = self.run_mbxmail('status')
        lines = text.splitlines()
        self.assertEqual(code, 0)
        self.assertEqual(lines[0].split('  ')[0], 'MAN   '.strip())
        self.assertRegex(lines[1], r'^01B001  user1  MultiMail     \d\d:\d\d             0        0$')
        self.assertRegex(lines[2], r'^01B002  user2  iMessenger    \d\d:\d\d             1        0$')

    def test_send(self):
        code, text = self.run_mbxmail('send', 'user1', '-s', 'Lunch', 'At one?\nOr two?')
        self.assertEqual((code, text), (0, 'Mail for user1 (01B001) is in the inbox.\n'))
        self.assertEqual(self.run_mbxmail('send', '01b001', 'Again')[0], 0)
        self.assertEqual([m[1:] for m in self.get_mail()],
                         [('postmaster@mobitex.local', 'Lunch', 'At one?\nOr two?'),
                          ('postmaster@mobitex.local', '(no subject)', 'Again')])
        for name in ('nobody', '01B009', 'user1@example.org'):
            code = self.run_mbxmail('send', name, 'text')[0]
            self.assertEqual(code, 'Unknown user: %s\nKnown:\n  01B001  user1\n  01B002  user2' % name)

    def test_deliver(self):
        name = base64.b64encode('Олена'.encode()).decode()
        headers = ('From: =?UTF-8?B?%s?= <b@example.org>\r\nSubject: hello\r\n'
                   'Content-Type: text/plain; charset=koi8-u\r\n\r\n') % name
        content = headers.encode() + 'Київ\r\n'.encode('koi8-u')
        self.assertEqual(self.run_mbxmail('deliver', 'user1', stdin=content)[0], 0)
        name, = self.files('inbox', '%06X' % MAN)
        with open(os.path.join(mailstore.inbox(MAN), name), 'rb') as f:
            self.assertEqual(f.read(), content)
        self.assertEqual(self.get_mail()[0][1:], ('Olena <b@example.org>', 'hello', 'Kyiv'))
        self.assertIn('No mail', self.run_mbxmail('deliver', 'user1')[0])


MULTIPART = b'''From: =?iso-8859-1?Q?Andr=E9?= <a@example.org>
Subject: =?utf-8?Q?Gr=C3=BC=C3=9Fe?=
 =?utf-8?Q?_aus_K=C3=B6ln?=
MIME-Version: 1.0
Content-Type: multipart/mixed; boundary="b1"

--b1
Content-Type: multipart/alternative; boundary="b2"

--b2
Content-Type: text/plain; charset=utf-8
Content-Transfer-Encoding: quoted-printable

Sch=C3=B6n =E2=80=93 ja
--b2
Content-Type: text/html

<p>not this</p>
--b2--
--b1
Content-Type: application/pdf; name="plan.pdf"
Content-Disposition: attachment; filename="plan.pdf"
Content-Transfer-Encoding: base64

%s
--b1--
''' % base64.b64encode(bytes(3000))
HTML = b'''From: a@example.org
Subject: page
Content-Type: text/html; charset=utf-8

<html><head><title>t</title><style>p {}</style></head><body><p>One &amp;
two</p><p>caf\xc3\xa9<br>three</p><ul><li>four</li></ul></body></html>
'''
# examples of the resolution, one for each of its rules
UKRAINIAN = {
    'Алушта': 'Alushta', 'Борщагівка': 'Borshchahivka', 'Вінниця': 'Vinnytsia', 'Гадяч': 'Hadiach',
    'Згорани': 'Zghorany',
    'Ґалаґан': 'Galagan', 'Донецьк': 'Donetsk', 'Єнакієве': 'Yenakiieve', 'Гаєвич': 'Haievych',
    "Короп'є": 'Koropie',
    'Житомир': 'Zhytomyr', 'Їжакевич': 'Yizhakevych', 'Кадиївка': 'Kadyivka', "Мар'їне": 'Marine',
    'Йосипівка': 'Yosypivka',
    'Стрий': 'Stryi', 'Олексій': 'Oleksii', 'Київ': 'Kyiv', 'Ужгород': 'Uzhhorod', 'Харків': 'Kharkiv',
    'Біла Церква': 'Bila Tserkva', 'Чернівці': 'Chernivtsi', 'Шостка': 'Shostka', 'Щербухи': 'Shcherbukhy',
    'Юрій': 'Yurii', 'Корюківка': 'Koriukivka', 'Яготин': 'Yahotyn', 'Костянтин': 'Kostiantyn',
    "Знам'янка": 'Znamianka',
    'Феодосія': 'Feodosiia', 'Розгон': 'Rozghon'}


class HttpsKeys(unittest.TestCase):
    def test_wrong_file(self):
        """An error at each request, not only at the first"""
        with mock.patch.object(settings, 'KEY_FILES', ['/nonexistent']):
            keys = elaine.Keys()
            for _ in range(2):
                self.assertRaises(OSError, keys.get)


class Texts(Spool):
    """Mail files as text for the Palm"""

    def shown(self, content):
        """(sender, subject, text) on the Palm, as Unicode"""
        self.add('1.txt', content)
        uid, *fields = self.get_mail()[0]
        self.get_mail([uid])
        return tuple(x.encode('latin-1').decode('cp1252') for x in fields)

    def test_multipart(self):
        self.assertEqual(self.shown(MULTIPART), ('André <a@example.org>', 'Grüße aus Köln',
                                                 'Schön – ja\n\n[attachment plan.pdf, 3 KB]'))

    def test_text_around_a_picture(self):
        head = 'Subject: x\nMIME-Version: 1.0\nContent-Type: multipart/%s; boundary=B\n\n'
        parts = ('--B\nContent-Type: text/plain\n\none\n--B\nContent-Type: image/png; name=x.png\n\nabc\n'
                 '--B\nContent-Type: text/plain\n\ntwo\n--B\nContent-Type: message/rfc822\n\n'
                 'From: b@example.org\nSubject: old\n\ninner\n--B--\n')
        self.assertEqual(self.shown(head % 'mixed' + parts)[2],
                         'one\n\ntwo\n\n[forwarded mail]\nFrom: b@example.org\nSubject: old\n\ninner\n\n'
                         '[attachment x.png, 3 bytes]')
        blank = '--B\nContent-Type: text/plain\n\n \n--B\nContent-Type: text/html\n\n<p>hello</p>\n--B--\n'
        self.assertEqual(self.shown(head % 'alternative' + blank)[2], 'hello')

    def test_html_only(self):
        self.assertEqual(self.shown(HTML)[2], 'One & two\n\ncafé\nthree\n\nfour')

    def test_short_files(self):
        self.assertEqual(self.shown('Just a line'),
                         ('postmaster@mobitex.local', '(no subject)', 'Just a line'))
        for text in ('One\n\nTwo', 'Lunch: at one?', '10:30 meeting\nroom 4', 'Note: a\n\nFrom: b'):
            self.assertEqual(self.shown(text)[2], text)
        self.assertEqual(self.shown('Subject: é €\n\nñ “x” 日')[1:], ('é EUR', 'ñ “x” ?'))
        self.assertEqual(self.shown('Subject: \xe9\n\n\xf1'.encode('latin-1'))[1:], ('é', 'ñ'))
        self.assertEqual(self.shown('From: a@example.org\nSubject: empty\n')[2], ' ')

    def test_broken_mime(self):
        broken = 'Subject: =?none?B?!!?= x\nContent-Type: text/plain; charset=none\n\ntext'
        self.assertEqual(self.shown(broken)[2], 'text')
        self.assertIn('attachment', self.shown('Subject: x\nContent-Type: multipart/mixed\n\ntext')[2])

    def test_ukrainian(self):
        import mailfile
        for text, latin in UKRAINIAN.items():
            self.assertEqual(mailfile.transliterate(text), latin)
            self.assertEqual(mailfile.transliterate(text.replace("'", '\u2019').upper()), latin.upper())
        for text, latin in {'“Її” є’, я!': '“Yii” ye’, ya!', 'ЩО? Що. Я': 'SHCHO? Shcho. Ya',
                            "'Юля'": "'Yulia'",
                            'Email: є-mail': 'Email: ye-mail', 'згода, Зграя': 'zghoda, Zghraia'}.items():
            self.assertEqual(mailfile.transliterate(text), latin)
        self.assertEqual(mailfile.palm_text('и\u0306'), 'y')      # a letter and its accent as two characters

    def test_ukrainian_mail(self):
        """Both programs and the notice get Latin letters, the file keeps the original"""
        content = 'From: Юлія <y@example.org>\nSubject: Щось\n\nДобрий день, André\n'
        expected = ('Yuliia <y@example.org>', 'Shchos', 'Dobryi den, André')
        self.assertEqual(self.shown(content), expected)
        name, = self.files('delivered', '%06X' % MAN)
        with open(os.path.join(mailstore.delivered(MAN), name), encoding='utf-8') as f:
            self.assertEqual(f.read(), content)
        self.add('2.txt', content, OTHER)
        record, = self.received(self.imessenger(man=OTHER)[0])
        self.assertEqual((record['f'], record['s'], record['b']), expected)

    def test_notice_size(self):
        """The Palm's buffer for a notice has 512 bytes and it does not check the length"""
        mmgateway.add_unit(MAN)
        self.add('1.txt', 'From: %s <y@example.org>\nSubject: %s\n\ntext' % ('Щ' * 200, 'щ' * 200))
        texts = []
        mmgateway.announce(MAN, '1.txt', lambda _man, text: texts.append(text))
        self.assertLess(len(texts[0]) - len(mmgateway.NOTICE_TYPE), NOTICE_MAX)

    def test_parts(self):
        """iMessenger gets a long mail in parts, counted in the characters it is sent"""
        text = 'щ' * 3000
        self.add('1.txt', SHORT % ('long', text))
        record = self.imessenger()[0][0]
        held = dict(mailtext.fields(mailtext.decode(record.data)))
        self.assertEqual(len(held['b']), settings.BODY_MAX)
        server_data = mailtext.encode(mailtext.join([('z', held['z'])]))
        more = ctp.GetMore(1, 1, mail.GET_REST, record.cursor, server_data)
        with mock.patch.object(ctp, 'mail_response', lambda records, **_: records):
            _, rest = mail.answer(MAN, ctp.MailBody(0, 0, 0, 0, 0, 1, get_more=[more]))
        held['b'] += dict(mailtext.fields(mailtext.decode(rest.data)))['b']
        self.assertEqual(held['b'], 'shch' * 3000)
        self.assertEqual(record.total, sum(map(len, held.values())))


class Encoding(unittest.TestCase):
    def test_every_character(self):
        """Every byte of the Palm's text but the two separators goes through iMessenger's coding"""
        text = bytes(set(range(1, 256)) - {ord('\r')})
        self.assertEqual(mailtext.decode(mailtext.encode(text)), text)
        self.assertEqual(BitReader(b'\x80').bits(1), 1)


if __name__ == '__main__':
    unittest.main()
