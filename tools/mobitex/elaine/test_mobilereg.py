#!/usr/bin/env python3
"""The registration page of the Palm i705: python3 -m unittest test_mobilereg"""
import unittest

import ctp
import elaine
import mailstore
import mmgateway
import mobilereg
import pages
import test_bizstore
import test_mail
from test_mail import MAN, OTHER

URL = 'http://mymail.palm.com/MobileReg?func=i705-%s&HSN=1/2/3&MAN=%d'


def palm_accepts(text):
    """MMDeviceFPI in the ROM of the Palm i705, function at 1026E5F2"""
    return text[:1] == b'0' or b'OK\r\n' in text


def installer_accepts(text):
    """MMGenSync.dll of Palm's installer, function at 10023420: a number at the start must be 0 or 606"""
    digits = text.lstrip()[:len(text.lstrip()) - len(text.lstrip().lstrip(b'0123456789'))]
    return int(digits or b'0') in (0, 606)


class MobileReg(test_mail.Server):
    def ask(self, url, post=None):
        return pages.native_for(url, post)[0]

    def test_answers(self):
        body = b'func=i705-Notify&HSN=1&MAN=%d&Op=A' % MAN
        for url, post in ((URL % ('Notify', MAN) + '&Op=A', None), ('http://mymail.palm.com/MobileReg', body),
                          (URL % ('MailstoreNotify', MAN) + '&Mailbox=C&Enable=Y', None),
                          (URL % ('NotifyFilter', MAN) + '&Version=1.0', b'Filter=Always|')):
            answer = self.ask(url, post)
            self.assertTrue(palm_accepts(answer) and installer_accepts(answer), url)

    def test_refused(self):
        for url in (URL % ('Notify', 5), URL % ('Other', MAN), URL % ('Notify', 1 << 24),
                    URL % ('MailstoreNotify', MAN) + '&Mailbox=X&Enable=N',
                    URL % ('MailstoreNotify', MAN) + '&Mailbox=C', 'http://mymail.palm.com/MobileReg'):
            answer = self.ask(url)
            self.assertFalse(palm_accepts(answer) or installer_accepts(answer), url)
            self.assertNotEqual(answer.split(b'\r\n')[1], b'')
        self.assertEqual(self.files('state'), ['%06X.mm.json' % MAN])

    def test_over_the_air(self):
        url = ctp.UrlBody(3, 0, 1, 0, URL % ('Notify', MAN), [(ctp.EXT_CONVERT_TO, bytes([ctp.CONV_NONE]))])
        self.assertIn(b'OK\r\n', elaine.url_answer(url, MAN))

    def switch(self, mailbox, enable, man=MAN):
        self.ask(URL % ('MailstoreNotify', man) + '&Mailbox=%s&Enable=%s' % (mailbox, enable))

    def test_notices_off(self):
        """Each mailbox and each Palm for itself; the mail waits and is announced when notices are on again"""
        mmgateway.add_unit(OTHER)
        self.add('1.txt', test_mail.SHORT % ('hello', 'text'))
        self.switch('C', 'N', OTHER)
        self.switch('E', 'N')
        self.assertEqual(len(self.notices()), 1)
        self.add('2.txt', test_mail.SHORT % ('hello', 'text'))
        self.switch('C', 'N')
        self.assertEqual(self.notices(), [])
        self.assertEqual(self.files('inbox', '%06X' % MAN), ['2.txt'])
        self.switch('C', 'Y')
        self.assertEqual(len(self.notices()), 1)
        self.assertFalse(mobilereg.wanted(MAN, mobilereg.MAILBOX_BUSINESS))
        self.assertIn('%06X.notify.json' % MAN, self.files('state'))
        kept = mailstore.load_json(mailstore.state_path(MAN, 'notify.json'))
        self.assertEqual(kept, {'E': False, 'C': True})

    def test_business_notices_off(self):
        test_bizstore.bizstore.put(MAN, 'in', test_bizstore.plain(test_bizstore.text()))
        self.switch('E', 'N')
        self.assertEqual(self.notices(), [])
        self.switch('E', 'Y')
        self.assertEqual(len(self.notices()), 1)


if __name__ == '__main__':
    unittest.main()
