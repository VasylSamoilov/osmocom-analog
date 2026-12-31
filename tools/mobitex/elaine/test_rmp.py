#!/usr/bin/env python3
"""Unit tests of the reassembly of requests: python3 -m unittest test_rmp"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rmp  # noqa: E402

MAN, PORT = 0x01B001, 5000
SEQ_MAX = 0xFFFFFFFF          # the largest number the header can carry


class Reassembly(unittest.TestCase):
    def setUp(self):
        self.reassembly = rmp.Reassembly()

    def collect(self, last, seq, payload):
        return self.reassembly.collect(MAN, PORT, rmp.header(last, seq) + payload)

    def test_sequence_number_too_high(self):
        """Dropped, and the parts of a request that is under way stay"""
        self.assertIsNone(self.collect(False, 0, b'one '))
        for seq in (rmp.PARTS_MAX, SEQ_MAX):
            for last in (False, True):
                self.assertIsNone(self.collect(last, seq, b'x'))
        self.assertEqual(self.collect(True, 1, b'two'), rmp.header(True, 0) + b'one two')
        self.assertEqual(self.reassembly.pending, {})

    def test_longest_request(self):
        """As many datagrams as allowed, the last one first"""
        self.assertIsNone(self.collect(True, rmp.PARTS_MAX - 1, b'z'))
        for seq in range(rmp.PARTS_MAX - 2):
            self.assertIsNone(self.collect(False, seq, b'a'))
        whole = self.collect(False, rmp.PARTS_MAX - 2, b'b')
        self.assertEqual(whole, rmp.header(True, 0) + b'a' * (rmp.PARTS_MAX - 2) + b'bz')


if __name__ == '__main__':
    unittest.main()
