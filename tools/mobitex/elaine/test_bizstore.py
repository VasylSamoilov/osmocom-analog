#!/usr/bin/env python3
"""The mailbox of the Business account: python3 -m unittest test_bizstore"""
import os
import re
import unittest

import bizstore
import test_mail
from test_mail import MAN

SENDER, SUBJECT, NAME = 'AAc0U2VuZGVy', 'AAg1U3ViamVjdA==', 'AAk2TmFtZQ=='
HEADER = 'SGVhZGVy'
CONTENT = b'QUJD\r\nREVG\r\n'


def text(sender=SENDER, enterprise_id='E77', source='Inbox', body='Qm9keQ==\r\n', size=None):
    """The text of a mail from the PC side"""
    head = 'X-PALM-FROM: %s\r\nX-PALM-ENTID: %s\r\nX-PALM-SOURCE: %s\r\n' % (sender, enterprise_id, source)
    head += HEADER
    return ('%4d\r\n%s%s' % (len(head) if size is None else size, head, body)).encode()


def plain(content, subject=SUBJECT):
    return b'From: a@example.com\r\nSubject: ' + subject.encode() + b'\r\n\r\n' + content


class Files(test_mail.Spool):
    def test_put_read_delete(self):
        names = [bizstore.put(MAN, bizstore.OUT, content) for content in (b'one\r\n', b'two \n\r\n\r\n')]
        folder = os.path.join(self.spool, 'business', '%06X' % MAN, 'out')
        self.assertEqual(sorted(os.listdir(folder)), sorted(names))
        for name in names:
            self.assertRegex(name, r'^\d{16}-[0-9a-f]{8}\.eml$')
        self.assertEqual(set(bizstore.names(MAN, bizstore.OUT)), set(names))
        self.assertEqual(bizstore.names(MAN, bizstore.IN), [])
        self.assertEqual(bizstore.read(MAN, bizstore.OUT, names[1]), b'two \n\r\n\r\n')
        self.assertEqual(bizstore.mans(), [MAN])
        for _ in range(2):
            bizstore.delete(MAN, bizstore.OUT, names[0])
        self.assertEqual(bizstore.names(MAN, bizstore.OUT), names[1:])

    def test_incomplete_file(self):
        """A file that is still being written is not a mail yet"""
        with open(bizstore.path(MAN, bizstore.IN, '1-00.eml.tmp'), 'wb'):
            pass
        self.assertEqual(bizstore.names(MAN, bizstore.IN), [])


class Mails(unittest.TestCase):
    def test_plain(self):
        for body in ('', 'Qm9keQ==', 'Qm9keQ==\r\n', 'Qm9k\r\neQ==\r\n\r\n', 'Qm9k \t\n\r\n '):
            content = text(body=body)
            found = bizstore.parse(plain(content))
            self.assertEqual(found, (SENDER, 'E77', 'Inbox', SUBJECT, content, []))

    def test_values_in_brackets(self):
        found = bizstore.parse(plain(text('<%s>' % SENDER, '<E77>', '<Inbox>')))
        self.assertEqual(found[:3], (SENDER, 'E77', 'Inbox'))

    def test_folded_subject(self):
        found = bizstore.parse(plain(text(), '\r\n ' + SUBJECT[:4] + '\r\n ' + SUBJECT[4:]))
        self.assertEqual(found.subject, SUBJECT)

    def test_attachments(self):
        """Through compose() and with parts in base64"""
        attachments = [bizstore.Attachment('text/plain', NAME, CONTENT),
                       bizstore.Attachment('image/gif', NAME, b'')]
        mail = bizstore.compose('a@example.com', 'b@example.com', SUBJECT, text(), attachments)
        found = bizstore.parse(mail)
        self.assertEqual((found.text, found.attachments), (text(), attachments))
        self.assertNotRegex(mail, rb'[^\r]\n')
        encoded = re.sub(rb'(Content-Type: text/plain\r\nContent-Disp[^\r]*\r\n)\r\n' + re.escape(CONTENT),
                         rb'\1Content-Transfer-Encoding: base64\r\n\r\nUVVKRA0KUkVWRw0K', mail)
        self.assertNotEqual(encoded, mail)
        self.assertEqual(bizstore.parse(encoded).attachments, attachments)

    def test_refused(self):
        """What the Palm would delete unread, or could not be sent to it"""
        for content in (b'hello', text().replace(b'\r\n', b'\n'), text(size=507), text(size=0), text(size=20),
                        text(enterprise_id=''), text(enterprise_id='<>'), text(body='a\x02b'), b''):
            with self.assertRaises(ValueError, msg=content):
                bizstore.parse(plain(content))
        self.assertEqual(bizstore.parse(plain(text(size=506))).enterprise_id, 'E77')

    def test_control_mail(self):
        subject = '???C-D-1    Director Message - Do Not Delete'
        mail = bizstore.compose('a@example.com', 'b@example.com\r\nBcc: c', subject, CONTENT)
        head, _, body = mail.partition(b'\r\n\r\n')
        self.assertEqual(body, CONTENT)
        self.assertIn(b'\r\nSubject: ' + subject.encode() + b'\r\n', head)
        self.assertNotIn(b'\r\nBcc', head)


if __name__ == '__main__':
    unittest.main()
