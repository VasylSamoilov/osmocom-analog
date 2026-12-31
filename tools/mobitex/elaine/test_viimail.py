#!/usr/bin/env python3
"""Unit tests of iMessenger's Reply-To, out of sync dialog and verbose errors:
python3 -m unittest test_viimail"""
import email
import email.policy
import json
import os
import sys
import time
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ctp  # noqa: E402
import elaine  # noqa: E402
import mail  # noqa: E402
import mailstore  # noqa: E402
import mailtext  # noqa: E402
import settings  # noqa: E402
from bitstream import BitReader  # noqa: E402
from test_mail import MAN, OTHER, SHORT, Spool  # noqa: E402

DAY_S = 86400
# what iMessenger of Palm OS 3.2 and 3.5 sends as the second number of the message id for each button
THREE_DAYS, SEVEN_DAYS, FOURTEEN_DAYS, ALL_MESSAGES = 5, 9, 16, 2
VERBOSE = 4                   # the server flags with the Palm's verbose errors switched on
DROP_HELD, MORE = 4, 1        # flags of a reply
CORRECT_REPLY_TO = [('user2', 'user2@mobitex.local'), ('user2@mobitex.local', 'user2@mobitex.local'),
                    ('home@example.net', 'home@example.net')]
WRONG_REPLY_TO = ['nobody', 'nobody@mobitex.local', 'home@', 'a@example.net, b@example.net',
                  'home@example.net\nBcc: other@example.net', 'home@example.net\nX', '\n']
SMTP = {'user1': {'email': 'user1@example.org',
                  'smtp': {'host': 'smtp.example.org', 'user': 'login1', 'password': 'secret1'}}}


def outgoing(to='user2', **fields):
    return [('t', to), *fields.items(), ('s', 'Test'), ('b', 'hello')]


class ReplyTo(Spool):
    def setUp(self):
        super().setUp()
        path = os.path.join(self.spool, 'mail.json')
        with open(path, 'w') as f:
            json.dump(SMTP, f)
        os.chmod(path, 0o600)
        patch = mock.patch.object(settings, 'MAIL_ACCOUNTS', path)
        patch.start()
        self.addCleanup(patch.stop)

    def headers(self, folder):
        name, = [x for x in self.files(folder) if x.endswith('.txt')]
        with open(os.path.join(mailstore.directory(folder), name), 'rb') as f:
            message = email.message_from_bytes(f.read(), policy=email.policy.default)
        os.unlink(os.path.join(mailstore.directory(folder), name))
        return message

    def test_to_a_palm(self):
        for reply_to, expected in CORRECT_REPLY_TO:
            self.assertEqual(self.imessenger(outgoing(r=reply_to))[0][0].code, 0)
            record, = self.received(self.imessenger(man=OTHER)[0])
            self.assertEqual((record['f'], record['r']), ('user1@mobitex.local', expected))
            self.assertEqual(self.headers('sent')['Reply-To'], expected)

    def test_to_the_internet(self):
        for reply_to, expected in [('home@example.net', 'home@example.net'), ('user1', 'user1@example.org')]:
            self.assertEqual(self.imessenger(outgoing('friend@example.com', r=reply_to))[0][0].code, 0)
            message = self.headers('outbound')
            self.assertEqual((message['From'], message['Reply-To']), ('user1@example.org', expected))
            self.headers('sent')

    def test_wrong(self):
        """The mail stays on the Palm with the error for wrong addresses"""
        for reply_to in WRONG_REPLY_TO:
            for to in ('user2', 'friend@example.com'):
                (ack,), _, _ = self.imessenger(outgoing(to, r=reply_to))
                self.assertEqual(ack.code, mail.ERR_UNKNOWN_RECIPIENT, reply_to)
        for folder in (['sent'], ['outbound'], ['inbox', '%06X' % OTHER]):
            self.assertEqual(self.files(*folder), [])

    def test_from_the_internet(self):
        """The total counts the field, as the Palm does"""
        self.add('1.txt', 'From: A <a@example.org>\nReply-To: "List, The" <list@example.org>\n\ntext\n')
        self.add('2.txt', 'From: A <a@example.org>\nReply-To: a@example.org\n\ntext\n')
        records = self.imessenger()[0]
        first, second = self.received(records)
        self.assertEqual(first['r'], 'list@example.org')
        self.assertNotIn('r', second)
        self.assertEqual(records[0].total, sum(map(len, first.values())))


class OutOfSync(Spool):
    def deliver(self, *ages):
        """Mails of these ages in days, the oldest first, received and confirmed by the Palm"""
        for number, age in enumerate(ages, 1):
            name = '%d.txt' % number
            self.add(name, SHORT % (age, 'text'))
            os.utime(os.path.join(mailstore.inbox(MAN), name), (time.time() - age * DAY_S,) * 2)
        self.assertEqual(self.imessenger()[1], len(ages))
        self.assertEqual(self.imessenger()[1], 0)

    def ids(self, **request):
        """(the ids of the mails in a reply, its flags)"""
        records, count, flags = self.imessenger(**request)
        self.assertEqual(count, len(records))
        return [r.id_word for r in records], flags

    def test_choices(self):
        self.deliver(40, 20, 10, 5, 1)
        for choice, expected in ((THREE_DAYS, [5]), (SEVEN_DAYS, [4, 5]), (FOURTEEN_DAYS, [3, 4, 5]),
                                 (ALL_MESSAGES, [2, 3, 4, 5])):
            with self.subTest(choice):
                self.assertEqual(self.ids(long=choice), (expected, DROP_HELD))
                self.assertEqual(self.ids(word=5), ([], 0))
                self.assertEqual(self.ids(), ([], 0))

    def test_new_and_unconfirmed(self):
        """An unconfirmed mail comes again whatever its age, a new one for the first time"""
        self.deliver(20, 10, 1)
        self.add('old.txt', SHORT % ('old', 'text'))
        os.utime(os.path.join(mailstore.inbox(MAN), 'old.txt'), (time.time() - 20 * DAY_S,) * 2)
        self.assertEqual(self.ids(), ([4], 0))
        self.add('new.txt', SHORT % ('new', 'text'))
        self.assertEqual(self.ids(long=THREE_DAYS), ([3, 4, 5], DROP_HELD))
        self.assertEqual(self.ids(), ([], 0))

    def test_nothing_to_send_again(self):
        """No flag that would bring the dialog again: the only mail is lost"""
        self.add('1.txt', SHORT % ('hello', 'text'))
        self.imessenger()
        os.unlink(os.path.join(mailstore.delivered(MAN), '1-1.txt'))
        self.assertEqual(self.ids(long=THREE_DAYS), ([], 0))

    def test_no_check(self):
        """A request that only sends or gets more brings no mail, the check after it brings all"""
        self.deliver(1, 1)
        self.add('new.txt', SHORT % ('new', 'text'))
        with mock.patch.object(mail, 'REPLY_MAILS_MAX', 1):
            self.assertEqual(self.ids(long=THREE_DAYS), ([1], DROP_HELD | MORE))
            self.assertEqual(self.ids(long=0), ([], 0))
            self.assertEqual(self.ids(word=1), ([2], DROP_HELD | MORE))
            self.assertEqual(len(self.ids(word=2)[0]), 1)

    def test_several_replies(self):
        self.deliver(*[1] * 5)
        with mock.patch.object(mail, 'REPLY_MAILS_MAX', 2):
            self.assertEqual(self.ids(long=THREE_DAYS), ([1, 2], DROP_HELD | MORE))
            self.assertEqual(self.ids(word=2), ([3, 4], DROP_HELD | MORE))
            self.assertEqual(self.ids(word=2), ([3, 4], DROP_HELD | MORE))
            self.assertEqual(self.ids(word=4), ([5], DROP_HELD))
            self.assertEqual(self.ids(word=5), ([], 0))
        self.assertEqual(self.ids(), ([], 0))

    def test_choices_do_not_add_up(self):
        self.deliver(10, 1)
        self.assertEqual(self.ids(long=FOURTEEN_DAYS)[0], [1, 2])
        self.assertEqual(self.ids(long=THREE_DAYS)[0], [2])
        self.assertEqual(self.ids()[0], [])
        self.add('new.txt', SHORT % ('new', 'text'))
        self.assertEqual(self.ids(), ([3], 0))

    def test_state_of_before(self):
        """A state file without the list of mails to send again"""
        self.deliver(1)
        state = {'pending': [], 'last_max': 1, 'last_sends': []}
        mailstore.save_json(mailstore.state_path(MAN, 'json'), state)
        self.assertEqual(self.ids(long=THREE_DAYS)[0], [1])


def ack_of(response):
    """(type, code, text or None) of the first record, read as INet Library of the Palms does: type, code,
    two numbers, the text's length, and only with a text the padding to a byte"""
    reader = BitReader(response)
    size, result = reader.uintv(), reader.uintv()
    reader.align()
    reader.bits(2)
    for _ in range(3):
        reader.uintv()
    more, kind = reader.bit(), reader.bits(2)
    values = [reader.uintv() for _ in range(5)]
    text = mailtext.decode(reader.byte_string(values[4])).decode('latin-1') if values[4] else None
    assert (size, result, more, kind, values[2:4], reader.bit()) == (len(response), 0, 1, 3, [0, 0], 0)
    return values[0], values[1], text


class VerboseErrors(Spool):
    def answer(self, server_flags, **request):
        body = ctp.MailBody(0, 0, 0, 0, 0, 1, server_flags=server_flags, **request)
        return elaine.ctp_answer(MAN, ctp.Request(1, 0, ctp.VERSION, ctp.CMD_MAIL, 0, 0, mail=body))

    def assert_errors(self, code, kind, text, **request):
        for quiet in (None, 0):
            self.assertEqual(ack_of(self.answer(quiet, **request)), (kind, code, None))
        self.assertEqual(ack_of(self.answer(VERBOSE, **request)), (kind, code, text))

    def refused(self, code, text, fields):
        self.assert_errors(code, 1, text, sends=[mailtext.encode(mailtext.join(fields))])

    def test_refused_mail(self):
        self.refused(mail.ERR_UNKNOWN_RECIPIENT, 'Cannot deliver to: nobody, a@example.org',
                     outgoing('user2, nobody, a@example.org'))
        self.refused(mail.ERR_UNKNOWN_RECIPIENT, 'Cannot deliver to: (no recipient)', outgoing(''))
        self.refused(mail.ERR_UNKNOWN_RECIPIENT, 'Not a valid Reply To Address: nobody', outgoing(r='nobody'))
        with mock.patch.object(settings, 'SEND_MAX', 4):
            self.refused(mail.ERR_TOO_BIG, 'The mail has 5 characters, at most 4 are accepted.', outgoing())

    def test_get_more(self):
        more = ctp.GetMore(7, 0, 0, 100, mailtext.encode(b'z7-1.txt\r'))
        text = 'Message 7 is not on the server.'
        self.assert_errors(mail.ERR_MESSAGE_UNAVAILABLE, 2, text, get_more=[more])

    def test_long_text(self):
        text = ack_of(self.answer(VERBOSE, sends=[mailtext.encode(b't' + b'x' * 5000 + b'\r')]))[2]
        self.assertEqual(len(text), mail.ERROR_TEXT_MAX)

    def test_authentication(self):
        for flags, expected in ((None, b''), (0, b''), (VERBOSE, b'Wrong user name.')):
            reader = BitReader(self.answer(flags, user='other'))
            size, result = reader.uintv(), reader.uintv()
            reader.align()
            self.assertEqual((result, reader.bits(32)), (ctp.ERR_MSG_PROXY, mail.ERR_AUTHENTICATION))
            text = reader.rest()
            self.assertEqual((size, mailtext.decode(text)), (4 + len(text), expected))

    def test_accounts_file(self):
        """An error in the file of the mail accounts is not told to the Palm"""
        with mock.patch.object(settings, 'MAIL_ACCOUNTS', os.path.join(self.spool, 'missing.json')):
            self.refused(mail.ERR_UNKNOWN_RECIPIENT, 'Cannot deliver to: a@example.org',
                         outgoing('a@example.org'))


if __name__ == '__main__':
    unittest.main()
