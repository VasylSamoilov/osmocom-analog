#!/usr/bin/env python3
"""Unit tests of the CML widths and compressions Elaine answers with: python3 -m unittest test_compress"""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cml  # noqa: E402
import ctp  # noqa: E402
import elaine  # noqa: E402
import lz77  # noqa: E402
import pages  # noqa: E402
from bitstream import BitReader, BitWriter  # noqa: E402

MAN = 0x01ABCD
URL_EXTENSIONS = 1            # F(1) of a URL request: extensions follow


def url_request(url, extensions=()):
    """A URL request in the clear as Clipper sends it, with the URL in 8-bit form and the extensions
    [(id, bytes)] given"""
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
    w.put(0, 3)
    w.put(0, 1)
    w.put_bytes(url.split('://', 1)[1].encode() + b'\0')
    w.put(URL_EXTENSIONS if extensions else 0, 1)
    for ext_id, value in extensions:
        w.put(ext_id, 8)
        if ext_id >= ctp.EXT_LONG:
            w.put(len(value), 8)
            w.put_bytes(value)
    if extensions:
        w.put(0, 8)
    w.uintv(0)
    w.uintv(0)
    w.put(0, 1)
    return w.getvalue()


def page_of(response):
    """(extensions, content) of a CTP page response"""
    r = BitReader(response)
    size, result = r.uintv(), r.uintv()
    assert size == len(response) and result == ctp.RESULT_OK
    assert r.bit() == 0
    extensions = []
    if r.bit():
        while True:
            ext_id = r.bits(8)
            if ext_id == 0:
                break
            extensions.append((ext_id, bytes(r.bits(8) for _ in range(r.bits(8)))))
    return extensions, r.rest()


def answer(url, extensions=()):
    return elaine.ctp_answer(MAN, ctp.decode_request(url_request(url, extensions)))


class EightBitCML(unittest.TestCase):
    def test_attribute_widths(self):
        """Bool 8 bits, Fixed(5) 8 bits, U16 16 bits, Fixed(8) 8 bits, characters and tags 8 bits"""
        page = cml.CML('A')
        page.hr(width=50, percent=True, size=2)
        page.heading(1)
        page.end()
        self.assertEqual(cml.eight_bit(page.finish()).hex(' '),
                         '41 00 01 09 11 00 02 32 01 0a 00 00 01 71')

    def test_uintv_is_32_bits(self):
        page = cml.CML('')
        page.timepicker('t', 7)
        self.assertEqual(cml.eight_bit(page.finish()).hex(' '),
                         '00 01 2e 01 00 00 00 07 74 00 01 71')

    def test_image_spacing_32_bits_on_os_3_and_8_bits_on_os_4_1(self):
        page = cml.CML('')
        page.image(alt='x', hspace=2)
        five = page.finish()
        self.assertEqual(cml.eight_bit(five).hex(' '), '00 01 34 48 00 00 00 02 78 00 01 71')
        self.assertEqual(cml.eight_bit(five, os41=True).hex(' '), '00 01 34 48 02 78 00 01 71')

    def test_runs_and_escapes_become_bytes(self):
        page = cml.CML('')
        page.text('a B 12\n')
        self.assertEqual(cml.eight_bit(page.finish()), b'\x00a B 12\x04\x01\x71')

    def test_control_bytes_are_not_text(self):
        page = cml.CML('')
        page.text('\x01')
        self.assertEqual(cml.eight_bit(page.finish()), b'\x00?\x01\x71')

    def test_every_test_page_keeps_its_content(self):
        for path in list(pages.TEST_PAGES) + ['size/1024', 'apps', 'apps/weather']:
            with self.subTest(path=path):
                five = pages.url_result(pages.TEST + path).content
                eight, tokens = cml.recode(five)
                again, tokens8 = cml.recode(eight, source_eight=True, target_eight=True)
                self.assertEqual(again, eight)
                self.assertEqual(tokens8, tokens)


class Conversion8Bit(unittest.TestCase):
    def test_conversion_1_answered_with_8_bit_cml(self):
        url = pages.TEST + 'form'
        extensions, content = page_of(answer(url, [(ctp.EXT_CONVERT_TO, bytes([ctp.CONV_CML8]))]))
        self.assertEqual(extensions, [])
        self.assertEqual(content, cml.eight_bit(pages.url_result(url).content))

    def test_conversion_1_in_the_layout_of_the_os_that_asks(self):
        """A request with an extension above ctpExtConvertTo comes from Palm OS 4.1"""
        url = pages.TEST + 'apps/news'
        five = pages.url_result(url).content
        conv1 = (ctp.EXT_CONVERT_TO, bytes([ctp.CONV_CML8]))
        self.assertEqual(page_of(answer(url, [conv1]))[1], cml.eight_bit(five))
        self.assertEqual(page_of(answer(url, [conv1, (0x8C, b'\0')]))[1], cml.eight_bit(five, os41=True))
        self.assertNotEqual(cml.eight_bit(five), cml.eight_bit(five, os41=True))

    def test_no_conversion_extension_answered_with_5_bit_cml(self):
        url = pages.TEST + 'form'
        self.assertEqual(page_of(answer(url))[1], pages.url_result(url).content)


def synthetic_primer():
    """A stand-in for Primer1: 8-bit CML of test pages, 2000 bytes"""
    text = b''.join(cml.eight_bit(pages.url_result(pages.TEST + path).content)
                    for path in ('form', 'hr', 'text'))
    return (text * 20)[:2000]


class Lz77Primer(unittest.TestCase):
    def test_ring_holds_primer_from_position_1(self):
        """A match at ring position 1 copies the primer's first bytes; the first byte of the stream goes to
        the position after the primer"""
        w = BitWriter()
        w.put(1, 1)
        w.put(ord('!'), 8)
        w.put(0, 1)
        w.put(1, lz77.WINDOW_BITS)
        w.put(5 - lz77.MIN_MATCH, lz77.LEN_BITS)
        w.put(0, 1)
        w.put(6, lz77.WINDOW_BITS)
        w.put(2 - lz77.MIN_MATCH, lz77.LEN_BITS)
        w.put(0, 1 + lz77.WINDOW_BITS)
        self.assertEqual(lz77.expand(w.getvalue(), limit=0, primer=b'hello'), b'!hello!h')

    def test_round_trip_uses_primer(self):
        primer = synthetic_primer()
        data = cml.eight_bit(pages.url_result(pages.TEST + 'form').content)
        packed = lz77.compress(data, primer=primer)
        self.assertEqual(lz77.expand(packed, limit=0, primer=primer), data)
        self.assertLess(len(packed), len(lz77.compress(data)) // 4)

    def test_primer_from_resource(self):
        primer = synthetic_primer()
        packed = lz77.compress(primer)
        with tempfile.TemporaryDirectory() as directory:
            for name, data in (('resource', len(packed).to_bytes(2, 'big') + packed), ('expanded', primer)):
                path = os.path.join(directory, name)
                with open(path, 'wb') as file:
                    file.write(data)
                self.assertEqual(pages._load_primer(path), primer)


class Primer1Answer(unittest.TestCase):
    BEST = (ctp.EXT_CONVERT_TO, bytes([ctp.CONV_BEST]))

    def setUp(self):
        self.primer = synthetic_primer()
        pages._primer1[:] = [self.primer]

    def tearDown(self):
        pages._primer1[:] = []

    def test_lz77_with_primer1(self):
        """8-bit CML in the layout of the Palm OS 4.1 viewer (a picture with hspace on the page)"""
        url = pages.TEST + 'apps/news'
        extensions, body = page_of(answer(url, [self.BEST, (ctp.EXT_COMPRESS_SUPPORTED, b'\x07')]))
        self.assertEqual(extensions, [(ctp.EXT_COMPRESSED_WITH, bytes([ctp.CONV_LZ77_PRIMER1]))])
        self.assertEqual(lz77.expand(body, limit=len(self.primer), primer=self.primer),
                         cml.eight_bit(pages.url_result(url).content, os41=True))

    def test_5_bit_without_the_capability(self):
        url = pages.TEST + 'form'
        for supported in ([], [(ctp.EXT_COMPRESS_SUPPORTED, b'\x03')]):
            extensions, body = page_of(answer(url, [self.BEST] + supported))
            self.assertEqual(extensions, [(ctp.EXT_COMPRESSED_WITH, bytes([ctp.CONV_CML]))])
            self.assertEqual(body, pages.url_result(url).content)

    def test_5_bit_without_primer(self):
        pages._primer1[:] = [None]
        request = [self.BEST, (ctp.EXT_COMPRESS_SUPPORTED, b'\x07')]
        extensions = page_of(answer(pages.TEST + 'form', request))[0]
        self.assertEqual(extensions, [(ctp.EXT_COMPRESSED_WITH, bytes([ctp.CONV_CML]))])

    def test_5_bit_for_sized_pages(self):
        request = [self.BEST, (ctp.EXT_COMPRESS_SUPPORTED, b'\x07')]
        extensions = page_of(answer(pages.TEST + 'size/1024', request))[0]
        self.assertEqual(extensions, [(ctp.EXT_COMPRESSED_WITH, bytes([ctp.CONV_CML]))])

    def test_uncompress_size_with_a_page_longer_than_the_primer(self):
        url = pages.TEST + 'apps'
        eight = cml.eight_bit(pages.url_result(url).content, os41=True)
        self.assertGreater(len(eight), len(self.primer))
        extensions, body = page_of(answer(url, [self.BEST, (ctp.EXT_COMPRESS_SUPPORTED, b'\x07')]))
        self.assertEqual(extensions, [(ctp.EXT_COMPRESSED_WITH, bytes([ctp.CONV_LZ77_PRIMER1])),
                                      (ctp.EXT_UNCOMPRESS_SIZE, len(eight).to_bytes(4, 'big'))])
        self.assertEqual(lz77.expand(body, limit=len(eight), primer=self.primer), eight)

    def test_no_uncompress_size_with_a_short_page(self):
        request = [self.BEST, (ctp.EXT_COMPRESS_SUPPORTED, b'\x07')]
        extensions = page_of(answer(pages.TEST + 'form', request))[0]
        self.assertNotIn(ctp.EXT_UNCOMPRESS_SIZE, dict(extensions))

    def test_no_new_extensions_without_conversion_4(self):
        self.assertEqual(page_of(answer(pages.TEST + 'form', [(ctp.EXT_COMPRESS_SUPPORTED, b'\x07')]))[0], [])


if __name__ == '__main__':
    unittest.main()
