#!/usr/bin/env python3
"""The Business account at the mail gateway: python3 -m unittest test_mmbusiness

The requests are those the ROM code of the Palm i705's MultiMail 1.0 makes for made-up accounts and mails."""
import email
import os
import re
import unittest
from urllib.parse import quote

import bizstore
import mailstore
import mmgateway
import test_mail
from test_bizstore import NAME, SENDER, SUBJECT, text
from test_mail import MAN, OTHER

ACCOUNT = ('m=1GUID0001%012%01dXNlcjEvL2J1c2luZXNzLm1vYml0ZXgubG9jYWw%3D%01cHcx%01dXNlcjFAZXhhbXBsZS5jb20%3D'
           '%01VXNlciBPbmU%3D%01%01&')
GET_MAIL = '1n=10%02%02%02TAPT%03512%031'
GET_MAIL_HAS = '1n=10%022%035%041%041%043%04{}%3B%02%02TAPT%03512%031'
AFTER_NOTICE = '1n=1%022%035%041%042%041%04{}%3B%02%02TAPT%035640%031'
MORE = '1c=3{}%02{}%02{}%02{}'
CONTROL = '%3F%3F%3FE-N-1++++Director+Message+-+Do+Not+Delete'
TEXT_SENT = b'AA3uns8rR7h5HidvOIw5x4soZtoAVZZh4JaAdYInBbJRLaeqX80JmlAgq3tchyUBZisNK\r\nBT0xesQg==\r\n'
SEND = '1s=%02user1%40example.com%02%02%02' + CONTROL + '%022%0486%0486%040%040%04%04{}%04'
SEND_TWO = ('1s=%02user1%40example.com%02%02%02' + CONTROL + '%021%043%043%042%0486%040%040%040%04%04{}%04'
            '3%04text%2Fplain%0412%040%040%041%04AAx5UiD6RlZwq5vyF23OFfLN%04QUJD%0D%0AREVG%0D%0A%047bit%04'
            '3%04text%2Fplain%044%040%040%042%04AAzEjiAOTsljvNd9eezF7SnR%04R0hJ%047bit%04')
NOTICE_MAX = 512
DATE = b'Date: Thu, 31 Dec 2026 10:00:00 +0200\r\n'


class Business(test_mail.Server):
    def put(self, content=None, attachments=(), subject=SUBJECT, man=MAN):
        content = text() if content is None else content
        mail = bizstore.compose('a@example.com', 'b@example.com', subject, content, attachments)
        return bizstore.put(man, bizstore.IN, DATE + re.sub(b'Date: [^\r]*\r\n', b'', mail, count=1))

    def ask(self, request, *values, account=ACCOUNT):
        """The data of the only action of an answer"""
        post = account + request.format(*(quote(str(value)) for value in values))
        body = mmgateway.answer(MAN, post.encode())
        self.assertLessEqual(len(body), test_mail.CLIENT_MAX)
        top = re.fullmatch('0\x01(\\d+)\x01(.*)\x01', body.decode('latin-1'), re.DOTALL)
        self.assertEqual(int(top[1]), len(top[2]))
        return top[2]

    def business(self, request, *values):
        """The messages of a fetch, each as its fields"""
        status, kind, count, *messages = self.ask(request, *values).split('\x02')
        self.assertEqual((status, kind, int(count)), ('0', '3', len(messages)))
        return [message.split('\x03') for message in messages]

    def waiting(self, man=MAN):
        return bizstore.names(man, bizstore.IN)


class Fetch(Business):
    def test_message(self):
        """The ids, the date and the text byte for byte"""
        content = text(body='Qm9k\r\neQ== \r\n\r\n')
        self.put(content)
        (*fields, part), = self.business(GET_MAIL)
        date = mailstore.palm_seconds(mailstore.mail_date(bizstore.path(MAN, bizstore.IN, self.waiting()[0])))
        self.assertEqual(fields, ['1', '1', 'E77', '1', '', '', '', '', str(date), ''])
        size = str(len(content))
        self.assertEqual(part.split('\x04'), ['2', size, size, '0', '0', '', content.decode(), '0'])

    def test_exact_size(self):
        """Exactly the bytes asked for, the full total, no mark in the text"""
        content = text(body='x' * 9000)
        self.put(content)
        for request, values, size in ((GET_MAIL, (), 512), (AFTER_NOTICE, (1,), 5640)):
            (*_, part), = self.business(request, *values)
            self.assertEqual(part.split('\x04'), ['2', str(len(content)), str(size), '0', '0', '',
                                                  content[:size].decode(), '1'])

    def test_more(self):
        content, attachment = text(body='0123456789' * 900), b'QUJD\r\n' * 1000
        self.put(content, [bizstore.Attachment('text/plain', NAME, attachment)])
        self.business(GET_MAIL)
        for number, whole in ((0, content), (1, attachment)):
            for start, size in ((0, 512), (222, 5128), (len(whole) - 5, 5), (len(whole) - 5, 100)):
                more = '1' if start + size < len(whole) else '0'
                expected = '\x02'.join(['0', whole[start:start + size].decode(), more])
                self.assertEqual(self.ask(MORE, 1, number, start, size), expected)
        self.assertEqual(self.ask(MORE, 1, 2, 0, 100), '5003')
        self.assertEqual(self.ask(MORE, 9, 0, 0, 100), '5003')

    def test_attachments(self):
        self.put(attachments=[bizstore.Attachment('text/plain', NAME, b'QUJD'),
                              bizstore.Attachment('image/gif', NAME, b'QUJDREVG')])
        (*_, part), = self.business(GET_MAIL)
        size = str(len(text()))
        self.assertEqual(part, '\x04'.join([
            '1', '1', '3', '2', size, size, '0', '0', '', text().decode(), '0',
            '3', 'text/plain', '4', '0', '0', '1', NAME, '', '7bit', '1',
            '3', 'image/gif', '8', '0', '0', '2', NAME, '', '7bit', '1', '']))

    def test_kept_until_deleted(self):
        for enterprise_id in ('E1', 'E2', 'E3'):
            self.put(text(enterprise_id=enterprise_id))
        self.assertEqual(sorted(m[0] for m in self.business(GET_MAIL)), ['1', '2', '3'])
        self.assertEqual(sorted(m[0] for m in self.business(GET_MAIL_HAS, 2)), ['1', '3'])
        self.assertEqual(len(self.business(GET_MAIL)), 3)
        self.assertEqual(self.ask('1d={}', '2E2'), '0')
        self.assertEqual(self.ask('1d={}', '3' + self.business(GET_MAIL)[0][0]), '0')
        self.assertEqual((len(self.business(GET_MAIL)), len(self.waiting())), (1, 1))
        self.assertEqual(self.ask('1d={}', '2E9'), '0')
        self.assertEqual(self.ask('1d={}', '399'), '0')
        self.assertEqual(len(self.waiting()), 1)
        self.assertEqual(self.files('business', '%06X' % MAN, 'out'), [])

    def test_bad_mail(self):
        """It goes to failed/, the others are delivered"""
        self.put(b'no head')
        self.put()
        self.assertEqual(len(self.business(GET_MAIL)), 1)
        self.assertEqual((len(self.waiting()), len(self.files('failed', '%06X' % MAN))), (1, 1))

    def test_accounts_apart(self):
        self.add('1.txt', test_mail.SHORT % ('hello', 'text'))
        self.assertEqual(self.business(GET_MAIL), [])
        self.put()
        self.put(man=OTHER)
        self.assertEqual([m[2] for m in self.get_mail()], ['hello'])
        self.assertEqual([m[2] for m in self.business(GET_MAIL)], ['E77'])
        self.assertEqual(self.multimail(('d', '12')), ['0'])
        self.assertEqual((len(self.waiting()), len(self.waiting(OTHER))), (1, 1))


class Send(Business):
    def sent(self):
        return [email.message_from_bytes(bizstore.read(MAN, bizstore.OUT, name))
                for name in bizstore.names(MAN, bizstore.OUT)]

    def test_control_mail(self):
        for _ in range(2):    # the second is the repeat after a lost answer
            self.assertEqual(self.ask(SEND, TEXT_SENT.decode()), '0')
        mail, = self.sent()
        self.assertEqual((mail['Subject'], mail['To'], mail['From']),
                         ('???E-N-1    Director Message - Do Not Delete', *['user1@example.com'] * 2))
        self.assertEqual(mail.get_payload(decode=True), TEXT_SENT)
        self.assertEqual((self.files('sent'), self.files('inbox', '%06X' % MAN)), ([], []))

    def test_attachments(self):
        self.assertEqual(self.ask(SEND_TWO, TEXT_SENT.decode()), '0')
        first, *others = self.sent()[0].get_payload()
        self.assertEqual(first.get_payload(decode=True), TEXT_SENT)
        found = [(x.get_filename(), x.get_content_type(), x.get_payload(decode=True)) for x in others]
        self.assertEqual(found,
                         [('AAx5UiD6RlZwq5vyF23OFfLN', 'text/plain', b'QUJD\r\nREVG\r\n'),
                          ('AAzEjiAOTsljvNd9eezF7SnR', 'text/plain', b'R0hJ')])

    def test_refused(self):
        self.assertEqual(self.ask(SEND.replace(CONTROL, 'Hello'), 'text'), '5001')
        self.assertEqual(self.ask(SEND_TWO.replace('%047bit%04', ''), 'text'), '1005')
        self.assertEqual(self.ask('1s=user1%02'), '1005')
        self.assertEqual((self.sent(), self.files('sent')), ([], []))


class Notices(Business):
    def notice(self, line):
        """The six strings of a notice"""
        data = bytes.fromhex(line.split()[2])
        self.assertTrue(data.startswith(mmgateway.NOTICE_TYPE))
        data = data[len(mmgateway.NOTICE_TYPE):]
        self.assertLessEqual(len(data), NOTICE_MAX)
        return re.fullmatch(rb'([^\0]+)\0' + rb'(\0|[^\0]+)\0' * 5, data).groups()

    def test_notice_and_fetch(self):
        self.put()
        line, = self.notices()
        fields = self.notice(line)
        self.assertEqual(fields[:5], (b'1', b'Inbox', b'E77', SENDER.encode(), SUBJECT.encode()))
        self.assertRegex(fields[5], rb'^Dec 31, 2026 \d\d:00:00$')
        self.assertEqual(self.notices(), [])
        self.assertEqual([m[:3] for m in self.business(AFTER_NOTICE, 1)], [['1', '1', 'E77']])
        self.assertEqual(self.notices(), [])

    def test_no_notice_after_fetch(self):
        self.put()
        self.business(GET_MAIL)
        self.assertEqual(self.notices(), [])

    def test_too_long(self):
        """The subject is left out, then the sender, never the ids"""
        long_id, long_text = 'E' * 200, 'QUJD' * 50
        self.put(text(enterprise_id=long_id), subject=long_text * 2)
        self.put(text(enterprise_id=long_id, sender=long_text, source='S' * 40), subject=long_text)
        first, second = map(self.notice, self.notices())
        self.assertEqual(first[2:5], (long_id.encode(), SENDER.encode(), b'\0'))
        self.assertEqual(second[2:5], (long_id.encode(), long_text.encode(), b'\0'))

    def test_base_gone(self):
        self.put()
        self.assertEqual(self.notices(base_reads=False), [])
        self.assertEqual(len(self.notices()), 1)

    def test_ids_of_both_accounts(self):
        """An id is used for one mail only"""
        self.put()
        self.add('1.txt', test_mail.SHORT % ('hello', 'text'))
        ids = [self.notice(line)[0] for line in self.notices()]
        self.assertEqual(sorted(ids), [b'1', b'2'])
        self.assertEqual(sorted(mmgateway.all_mails(MAN)), [1, 2])

    def test_asked_again(self):
        self.put()
        self.notices()
        with open(mmgateway.request_path(MAN, 1), 'w'):
            pass
        self.assertEqual([self.notice(line)[0] for line in self.notices()], [b'1'])
        self.assertFalse(os.path.exists(mmgateway.request_path(MAN, 1)))


class Accounts(Business):
    def test_password_not_kept(self):
        """Neither the log nor a file has the password"""
        self.put()
        with self.assertLogs('elaine') as logged:
            for request, values in ((GET_MAIL, ()), (SEND, ('QUJD',)), (MORE, (1, 0, 0, 9))):
                self.ask(request, *values)
        everything = '\n'.join(logged.output)
        for folder, _, names in os.walk(self.spool):
            for name in names:
                with open(os.path.join(folder, name), encoding='latin-1') as stored:
                    everything += stored.read()
        self.assertNotIn('cHcx', everything)
        self.assertNotIn('pw1', everything)

    def test_palm_account_types(self):
        """Type 1 and a request without a type are the Palm.com account"""
        self.add('1.txt', test_mail.SHORT % ('hello', 'text'))
        for account in ('m=1&', 'm=1GUID%011%01dQ%01%01%01%01&', ACCOUNT.replace('%012%01', '%011%01', 1)):
            self.assertIn('hello', self.ask('1n=30%02%02%02TAPT%038192%031', account=account))


if __name__ == '__main__':
    unittest.main()
