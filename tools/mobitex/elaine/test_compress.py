#!/usr/bin/env python3
"""Unit tests of the CML widths and compressions Elaine answers with: python3 -m unittest test_compress"""
import hashlib
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import activation  # noqa: E402
import cml  # noqa: E402
import ctp  # noqa: E402
import elaine  # noqa: E402
import lz77  # noqa: E402
import pages  # noqa: E402
import palmprimer  # noqa: E402
import settings  # noqa: E402
from bitstream import BitReader, BitWriter  # noqa: E402

MAN = 0x01ABCD
URL_EXTENSIONS = 1            # F(1) of a URL request: extensions follow


class ActivationDownload(unittest.TestCase):
    def test_file(self):
        """activation-download.prc is what activation.py builds"""
        example = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'activation-download.prc')
        built = activation.download_application(0x01B001, 'palm01b001', 'mobitex.local')
        with open(example, 'rb') as f:
            self.assertEqual(f.read(), built)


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

    def test_anchor_is_a_tag(self):
        """The number of the tag is 0, as the code that ends a string"""
        page = cml.CML('')
        page.anchor('ab')
        page.text('c')
        self.assertEqual(cml.eight_bit(page.finish()), b'\x00\x01\x00ab\x00c\x01\x71')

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

    def test_primer_json_from_resource_and_database(self):
        """palmprimer.py extract takes the tbin resource or a resource database that holds it"""
        primer = synthetic_primer()
        packed = lz77.compress(primer)
        resource = len(packed).to_bytes(2, 'big') + packed
        other = b'other resource'
        offset = palmprimer.PDB_HEADER + 2 * palmprimer.RESOURCE_ENTRY
        database = bytes(palmprimer.PDB_RECORDS) + (2).to_bytes(2, 'big') + \
            b'tSTR' + (1000).to_bytes(2, 'big') + offset.to_bytes(4, 'big') + \
            b'tbin' + (0x300D).to_bytes(2, 'big') + (offset + len(other)).to_bytes(4, 'big') + \
            other + resource
        with tempfile.TemporaryDirectory() as directory:
            for name, data in (('tbin_300d.bin', resource), ('Clipper_enUS.prc', database)):
                path = os.path.join(directory, name)
                with open(path, 'wb') as file:
                    file.write(data)
                item = palmprimer.extract(path)
                self.assertEqual((item['length'], item['sha256']),
                                 (len(primer), hashlib.sha256(primer).hexdigest()))
                with open(path + '.json', 'w', encoding='ascii') as file:
                    json.dump(item, file)
                self.assertEqual(pages._load_primer(path + '.json'), primer)

    def test_primer_json_checked(self):
        """a wrong length or sha256 gives no primer"""
        primer = synthetic_primer()
        good = palmprimer.record(primer, 'synthetic')
        with tempfile.TemporaryDirectory() as directory:
            for change in ({'length': len(primer) + 1}, {'sha256': '0' * 64}, {'primer': '!'}):
                path = os.path.join(directory, 'primer.json')
                with open(path, 'w', encoding='ascii') as file:
                    json.dump(dict(good, **change), file)
                with self.assertLogs('elaine', 'ERROR'):
                    self.assertIsNone(pages._load_primer(path), change)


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


def unrle(packed, size):
    """Palm OS RLE as the OS expands it: count, byte"""
    out = bytearray()
    for i in range(0, len(packed), 2):
        assert packed[i]
        out += bytes([packed[i + 1]]) * packed[i]
    assert len(out) == size
    return bytes(out)


def unpackbits(packed, row_bytes, size):
    """Palm OS PackBits as the OS expands it, a packet never crossing the end of a row"""
    out = bytearray()
    i = 0
    while i < len(packed):
        n = packed[i] - 256 if packed[i] > cml.PACKBITS_MAX else packed[i]
        row_end = (len(out) // row_bytes + 1) * row_bytes
        if n < 0:
            assert n >= -cml.PACKBITS_MAX
            out += bytes([packed[i + 1]]) * (1 - n)
            i += 2
        else:
            out += packed[i + 1:i + 2 + n]
            i += n + 2
        assert len(out) <= row_end
    assert len(out) == size
    return bytes(out)


def bitmaps_of(content):
    recoder = cml._Recoder(content, False, False)
    recoder.document()
    return [content[start:start + size] for start, size in recoder.bitmaps]


def pixels(bitmap):
    """The rows of any bitmap form"""
    header = bitmap[:cml.BITMAP_HEADER]
    row_bytes, height = int.from_bytes(header[4:6], 'big'), int.from_bytes(header[2:4], 'big')
    if header[9] == cml.BITMAP_VERSION_2 and header[13] == cml.BITMAP_RLE:
        return unrle(bitmap[cml.BITMAP_HEADER + 2:], row_bytes * height)
    if header[9] == cml.BITMAP_VERSION_2 and header[13] == cml.BITMAP_PACKBITS:
        return unpackbits(bitmap[cml.BITMAP_HEADER + 2:], row_bytes, row_bytes * height)
    return cml.bitmap_rows(bitmap)[1]


class BitmapVersion2(unittest.TestCase):
    I705 = [(ctp.EXT_CONVERT_TO, bytes([ctp.CONV_BEST])), (ctp.EXT_COMPRESS_SUPPORTED, b'\x07')]

    def tearDown(self):
        settings.BITMAP_V2 = ''

    def test_rle_bytes(self):
        """count and byte pairs, each row on its own"""
        self.assertEqual(cml._rle(b'\0\0\0\x05\xff\xff', 3).hex(' '), '03 00 01 05 02 ff')
        self.assertEqual(cml._rle(b'\x07' * 300, 300).hex(' '), 'ff 07 2d 07')

    def test_packbits_bytes(self):
        """a run of n as 1 - n, n literal bytes after n - 1; packets end at the end of a row"""
        self.assertEqual(cml._packbits(b'\0\0\0\x01\x02\x03\x03', 7).hex(' '), 'fe 00 01 01 02 ff 03')
        self.assertEqual(cml._packbits(b'\x01\x02\x02\x02', 2).hex(' '), '01 01 02 ff 02')
        self.assertEqual(cml._packbits(bytes(130), 130).hex(' '), '82 00 fe 00')

    def test_rle_and_packbits_expand_to_the_rows(self):
        row_bytes = 20
        rows = bytes(20) + b'\x01\x02\x03\x04' * 5 + b'\xff' * 300 + bytes(range(256)) + bytes(4)
        data = rows[:len(rows) // row_bytes * row_bytes]
        self.assertEqual(unrle(cml._rle(data, row_bytes), len(data)), data)
        self.assertEqual(unpackbits(cml._packbits(data, row_bytes), row_bytes, len(data)), data)

    def test_version_2_header_and_size_word(self):
        """compressionType in byte 13, the compressed flag, and the 16-bit count of the bytes after it that
        the viewer skips by"""
        from PIL import Image
        bitmap = cml.bitmap_v2(cml.palm_bitmap(Image.new('1', (64, 2), 1)), (cml.BITMAP_PACKBITS,))
        self.assertEqual(bitmap.hex(' '), '00 40 00 02 00 08 80 00 01 02 00 00 00 02 00 00 00 04 f9 00 f9 00')

    def test_every_form_keeps_the_pixels(self):
        for path in ('images', 'apps/weather', 'apps/photo'):
            for bitmap in bitmaps_of(pages.url_result(pages.TEST + path).content):
                for mode, kinds in cml.BITMAP_V2_MODES.items():
                    form = cml.bitmap_v2(bitmap, kinds)
                    self.assertEqual(pixels(form), pixels(bitmap), mode)
                    if mode == 'auto':
                        self.assertLessEqual(len(form), len(bitmap))

    def test_repacked_page_keeps_everything_else(self):
        content = pages.url_result(pages.TEST + 'apps/weather').content
        repacked = cml.repack_bitmaps(content, cml.BITMAP_V2_MODES['auto'])
        self.assertLess(len(repacked), len(content))
        strip = [token for token in cml.recode(content)[1] if token[0] != 'bitmap']
        self.assertEqual([token for token in cml.recode(repacked)[1] if token[0] != 'bitmap'], strip)
        self.assertEqual([pixels(b) for b in bitmaps_of(repacked)], [pixels(b) for b in bitmaps_of(content)])

    def test_off_by_default(self):
        url = pages.TEST + 'apps/weather'
        self.assertEqual(page_of(answer(url, self.I705))[1], pages.url_result(url).content)

    def test_only_palm_os_4_1_requests(self):
        url = pages.TEST + 'apps/weather'
        content = pages.url_result(url).content
        for mode, kinds in cml.BITMAP_V2_MODES.items():
            settings.BITMAP_V2 = mode
            self.assertEqual(page_of(answer(url))[1], content, mode)
            self.assertEqual(page_of(answer(url, self.I705))[1], cml.repack_bitmaps(content, kinds), mode)


if __name__ == '__main__':
    unittest.main()
