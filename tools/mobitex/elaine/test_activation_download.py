#!/usr/bin/env python3
"""The application a Palm i705 downloads: python3 -m unittest test_activation_download"""
import struct
import unittest

import activation
import mailsetup

DOMAIN = 'mobitex.local'
CODE_START = bytes.fromhex('4E56FFF4')
RECORD_START = 88             # in a database with one record: header 78 bytes, index 8, padding 2


def parts(user):
    """The text and the databases that follow the code, found the way the code finds them"""
    prc = activation.download_application(0x01B001, user, DOMAIN)
    code = prc[prc.index(CODE_START):]
    after = code[activation.DOWNLOAD_CODE_BYTES:]
    text = after[:after.index(b'\0')]
    lea = code.index(bytes.fromhex('45FA'))
    offset = lea + 2 + struct.unpack_from('>H', code, lea + 2)[0]
    databases = []
    while True:
        length, = struct.unpack_from('>H', code, offset)
        if not length:
            return text, databases, len(code) - offset
        databases.append(code[offset + 2:offset + 2 + length])
        offset += 2 + length + length % 2


class Download(unittest.TestCase):
    def test_contents(self):
        """User names of any length: the text, then the mail settings and the radio settings"""
        for user in ('a', 'ab', 'abc', 'palm01b001'):
            with self.subTest(user=user):
                text, databases, left = parts(user)
                self.assertEqual(text, b'110593\n%s@mobitex.local\n' % user.encode())
                self.assertEqual(databases,
                                 [mailsetup.database(user, DOMAIN), activation.wireless_settings()])
                self.assertEqual(left, 2)

    def test_wireless_settings(self):
        """The record the Wireless panel writes when Always On is chosen"""
        image = activation.wireless_settings()
        self.assertEqual(image[:32].rstrip(b'\0'), b'WirelessPanelSetup')
        self.assertEqual(image[60:68], b'WLSPwlsp')
        self.assertEqual(image[RECORD_START:], bytes.fromhex('0001000108001400').ljust(0x5C, b'\0'))


if __name__ == '__main__':
    unittest.main()
