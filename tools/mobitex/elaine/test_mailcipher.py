#!/usr/bin/env python3
"""Unit tests of the cipher of the Business mail account: python3 -m unittest test_mailcipher"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mailcipher  # noqa: E402

KEY = bytes(range(1, 33))
SHORT = b'Hello\0'
LONG = b'The quick brown fox jumps over the lazy dog. 0123456789\0'
# made by an implementation that was compared with the code of the i705's ROM
SHORT_UNIT = b'AArrJLgcZTtGjqhjY+EXc4sK'
LONG_UNIT = (b'ADzzxY5aLLKmUmKha3u2Q/khudALVFyR5aXToC12c5TCnS2RV0zC5DkfANvEl4l4jJl95K\r\n'
             b'H5wggo2nYY88jrztoq')


class MailCipher(unittest.TestCase):
    def test_known_units(self):
        self.assertEqual(mailcipher.encrypt(KEY, SHORT), SHORT_UNIT)
        self.assertEqual(mailcipher.encrypt(KEY, LONG, lines=True), LONG_UNIT)
        self.assertEqual(mailcipher.decrypt(KEY, SHORT_UNIT), SHORT)
        self.assertEqual(mailcipher.decrypt(KEY, LONG_UNIT), LONG)

    def test_all_lengths_of_a_block(self):
        for length in range(3 * mailcipher.BLOCK):
            data = bytes(range(length))
            self.assertEqual(mailcipher.decrypt(KEY, mailcipher.encrypt(KEY, data)), data)

    def test_other_filler(self):
        unit = mailcipher.encrypt(KEY, b'')
        self.assertIn(b'=', unit)
        self.assertEqual(mailcipher.decrypt(KEY, unit.replace(b'=', b'}')), b'')

    def test_other_key_and_damage(self):
        for unit in (mailcipher.encrypt(mailcipher.new_key(), SHORT), SHORT_UNIT[:-4], b'', b'no base64!'):
            with self.assertRaises(mailcipher.CipherError):
                mailcipher.decrypt(KEY, unit)

    def test_key_records(self):
        record = mailcipher.key_record(KEY)
        self.assertEqual(len(record), 45)
        self.assertEqual(mailcipher.record_key(record), KEY)
        self.assertEqual(mailcipher.record_key(mailcipher.RECORD_RAW + KEY), KEY)
        with self.assertRaises(ValueError):
            mailcipher.record_key(record[:20])


if __name__ == '__main__':
    unittest.main()
