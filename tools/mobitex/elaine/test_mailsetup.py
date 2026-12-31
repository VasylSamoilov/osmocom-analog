#!/usr/bin/env python3
"""The mail settings for MultiMail: python3 -m unittest test_mailsetup"""
import struct
import unittest

import mailsetup

HEADER_BYTES, ENTRY_BYTES, COUNT_AT = 78, 8, 76


class Database(unittest.TestCase):
    def test_records(self):
        """The order of the Palm's own setup program: address, user name and password of each account"""
        image = mailsetup.database('user1', 'mobitex.local')
        count, = struct.unpack_from('>H', image, COUNT_AT)
        starts = [struct.unpack_from('>I', image, HEADER_BYTES + ENTRY_BYTES * i)[0] for i in range(count)]
        records = [image[start:end] for start, end in zip(starts, starts[1:] + [len(image)], strict=True)]
        self.assertEqual(records, [b'user1@mobitex.local\0', b'user1//mobitex.local\0', b'\0',
                                   b'user1@business.mobitex.local\0', b'user1//business.mobitex.local\0',
                                   b'\0'])


if __name__ == '__main__':
    unittest.main()
