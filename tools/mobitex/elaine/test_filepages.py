#!/usr/bin/env python3
"""Files for the Palms (filepages.py): python3 -m unittest test_filepages
write_files(folder) makes the test files, also for tests with a Palm:
python3 -c "import test_filepages; test_filepages.write_files('files')" """
import os
import re
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cml  # noqa: E402
import ctp  # noqa: E402
import elaine  # noqa: E402
import filepages  # noqa: E402
import mailsetup  # noqa: E402
import settings  # noqa: E402

MAN = 0x01B001
PIECE = 4096
DOWNLOADER_MAX_KB = 19        # MaxRspSize 20480 of the Download application, in KB less 1
CONVERT = ctp.EXT_CONVERT_TO
OS41 = (0x87, b'\7')          # only Palm OS 4.1 writes a request extension above 0x85
RECORD_START = 78 + 8 + 2     # in a database with one record
VCARD = b'BEGIN:VCARD\r\nVERSION:2.1\r\nN:One;User\r\nEMAIL:user1@example.com\r\nEND:VCARD\r\n'
VCALENDAR = (b'BEGIN:VCALENDAR\r\nVERSION:1.0\r\nBEGIN:VEVENT\r\nSUMMARY:Test entry\r\n'
             b'DTSTART:20020110T100000\r\nDTEND:20020110T110000\r\nEND:VEVENT\r\nEND:VCALENDAR\r\n')


def database(name, size):
    """A database of size bytes with one record, which no program of the Palm opens"""
    record = (b'Mobitex test ' * size)[:size - RECORD_START]
    return mailsetup.palm_database(name, 0, 1, b'DATA', b'mbxT', [record])


def write_files(folder):
    """The test files in folder; name -> content"""
    contents = {'Text200.txt': (b'0123456789 test text\n' * 10)[:200], 'User1.vcf': VCARD,
                'Entry.vcs': VCALENDAR, 'Small.pdb': database(b'MbxTestSmall', 200),
                'Exact4096.pdb': database(b'MbxTest4096', PIECE),
                'Exact8192.pdb': database(b'MbxTest8192', 2 * PIECE)}
    os.makedirs(folder, exist_ok=True)
    for name, content in contents.items():
        with open(os.path.join(folder, name), 'wb') as out:
            out.write(content)
    return contents


def ask(url, conversion=None, os41=False, max_kb=0):
    """Elaine's whole reply to a request for url"""
    extensions = [(CONVERT, bytes([conversion]))] if conversion is not None else []
    if os41:
        extensions.append(OS41)
    return elaine.url_answer(ctp.UrlBody(max_kb, 0, 1, 0, url, extensions), MAN)


def bits(text):
    """Bytes of a string of 0 and 1 (blanks ignored), the last one filled with 0 bits"""
    digits = text.replace(' ', '')
    digits += '0' * (-len(digits) % 8)
    return bytes(int(digits[at:at + 8], 2) for at in range(0, len(digits), 8))


def expected(content_type, body, conversion_used=None, path=None):
    """The reply that carries body, from the field list in docs/mobitex/11-cml-clipper.md section 2.
    path: that of an http URL which the reply names"""
    # F(1) a URL follows, F(3) scheme 0, F(1) 0: 8-bit characters up to a zero byte
    named = '1 000 0' + ''.join('{:08b}'.format(byte) for byte in path + b'\0') if path else '0'
    extensions = '' if conversion_used is None else '10000101 00000001 {:08b}'.format(conversion_used)
    extensions += '10000000 {:08b}'.format(len(content_type))
    extensions += ''.join('{:08b}'.format(byte) for byte in content_type) + '00000000'
    # U rspSize, U result 0, the URL, F(1) extensions; a UIntV below 64 is 110 + 6 bits, else 1110 + 16
    for form in ('110{:06b}', '1110{:016b}'):
        size = len(bits(form.format(0) + '0' + named + '1' + extensions)) + len(body)
        if len(form.format(size)) == len(form.format(0)):
            break
    return bits(form.format(size) + '0' + named + '1' + extensions) + body


def links(page):
    """{href: link flags} of a page in 8-bit CML: tag 0x11 after the start code 1, 16 bits of flags, the
    href up to a zero byte"""
    return {href.decode(): int.from_bytes(flags, 'big')
            for flags, href in re.findall(rb'\x01\x11(..)([^\0]*)\0', page, re.DOTALL)}


class Folder(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = os.path.join(folder.name, 'files')
        self.contents = write_files(self.root)
        self.addCleanup(setattr, settings, 'FILES', settings.FILES)
        settings.FILES = self.root

    def write(self, name, content):
        with open(os.path.join(self.root, name), 'wb') as out:
            out.write(content)

    def listed(self, os41=False):
        """The list of files in 8-bit CML"""
        return ask('http://test.mobitex/files', ctp.CONV_CML8, os41)


class BinaryLink(unittest.TestCase):
    def test_5_bit(self):
        """Flags in 10 bits: 0x20 an href, 0x200 a file"""
        page = cml.CML()
        page.link(href='ab', binary=True)
        self.assertTrue(page.finish().startswith(bits(
            '00000  00001 00010001  1000100000  00110 00111 00000')[:-1]))

    def test_8_bit(self):
        """Flags in 16 bits"""
        page = cml.CML()
        page.link(href='ab', binary=True)
        self.assertTrue(cml.eight_bit(page.finish()).startswith(bytes.fromhex('00 01 11 0220 616200')))

    def test_html(self):
        """<a download> marks a file on our own pages, not on pages from the web"""
        source = '<a href="a.pdb" download>a</a><a href="b.html">b</a>'
        own = cml.eight_bit(cml.from_html(source, self.id(), 'http://site.mobitex/'))
        self.assertEqual(links(own), {'http://site.mobitex/a.pdb': 0x220, 'http://site.mobitex/b.html': 0x20})
        web = cml.eight_bit(cml.from_html(source, None, 'http://site.mobitex/'))
        self.assertEqual(set(links(web).values()), {0x20})


class WholeFile(Folder):
    """Palm OS 3.5: the file at the URL whose path ends in its name, asked for with ctpConvNone"""

    def test_reply(self):
        types = {'.txt': b'text/plain', '.vcf': b'text/x-vcard', '.vcs': b'text/x-vcalendar',
                 '.pdb': b'application/vnd.palm'}
        for name, content in self.contents.items():
            with self.subTest(name=name):
                # the Palm names a limit of 1 KB for every page; a cut file would be stored cut
                self.assertEqual(ask('http://test.mobitex/files/' + name, ctp.CONV_NONE, max_kb=0),
                                 expected(types[os.path.splitext(name)[1]], content,
                                          path=b'test.mobitex/files/' + name.encode()))

    def test_palm_vii(self):
        """The Palm VII ignores the link flag and asks for CML: a page, as any other type is error 0x1A04"""
        for conversion in (None, ctp.CONV_CML, ctp.CONV_CML8):
            reply = ask('http://test.mobitex/files/Small.pdb', conversion)
            self.assertEqual(reply, ask('http://test.mobitex/files/User1.vcf', conversion))
        self.assertIn(b'cannot receive files', reply)


class Pieces(Folder):
    """Palm OS 4.1: the ROM's Download application"""

    def download(self, name, received=b''):
        """The file as the application collects it: up to 4096 bytes from what it has; when it got them all
        it asks again, else the file is complete. Also the number of requests"""
        requests = 0
        while True:
            target = len(received) + PIECE
            reply = ask('http://test.mobitex/files?file=%s&size=1&offset=%d' % (name, len(received)),
                        ctp.CONV_NONE, max_kb=DOWNLOADER_MAX_KB)
            content = self.contents[name][len(received):target]
            self.assertEqual(reply, expected(b'application/vnd.palm', content))
            received += content
            requests += 1
            if len(received) != target:
                return received, requests

    def test_download(self):
        for name, requests in (('Small.pdb', 1), ('Exact4096.pdb', 2), ('Exact8192.pdb', 3)):
            with self.subTest(name=name):
                self.assertEqual(self.download(name), (self.contents[name], requests))

    def test_resume(self):
        """After an error the application goes on from the bytes it has, any number"""
        content = self.contents['Exact8192.pdb']
        for have in (1, 1024, 4095, 5001, 8191, 8192):
            with self.subTest(have=have):
                self.assertEqual(self.download('Exact8192.pdb', content[:have])[0], content)

    def test_ordinary_link(self):
        """Web clipping of Palm OS 4.1 asks with conversion 4 and needs CompressedWith, here 3 (none)"""
        self.assertEqual(ask('http://test.mobitex/files/User1.vcf', ctp.CONV_BEST, os41=True),
                         expected(b'text/x-vcard', VCARD, 3, b'test.mobitex/files/User1.vcf'))


class List(Folder):
    def test_links_of_palm_os_3(self):
        page = self.listed()
        self.assertEqual(links(page), {'http://test.mobitex/files/' + name: 0x220 for name in self.contents})
        self.assertIn(b'Only a Palm i705 can store files', page)
        self.assertIn(b'memo, 200 bytes', page)

    def test_links_of_palm_os_4_1(self):
        """Databases through the Download application (flag 0x100: handled on the Palm), the size in KB"""
        download = 'palm:PLMR.appl?http://test.mobitex/files?file=%s&size=%d'
        self.assertEqual(links(self.listed(os41=True)), {
            download % ('Small.pdb', 1): 0x120, download % ('Exact4096.pdb', 4): 0x120,
            download % ('Exact8192.pdb', 8): 0x120, 'http://test.mobitex/files/Text200.txt': 0x20,
            'http://test.mobitex/files/User1.vcf': 0x20, 'http://test.mobitex/files/Entry.vcs': 0x20})

    def test_index(self):
        self.assertIn('http://test.mobitex/files', links(ask('http://test.mobitex/', ctp.CONV_CML8)))

    def refused(self, name):
        for conversion in (ctp.CONV_NONE, ctp.CONV_BEST):
            url = 'http://test.mobitex/files/' + name
            self.assertEqual(ask(url, conversion, os41=True), elaine.pages.not_found(url).response)

    def test_refused(self):
        """Listed without a link: too large, or a name the Palm would take for another file type"""
        self.write('Largest.txt', b'x' * 65535)
        self.write('Large.txt', b'x' * 65536)
        self.write('Two.dots.txt', b'x')
        self.write('a b.txt', b'x')
        page = self.listed()
        self.assertIn('http://test.mobitex/files/Largest.txt', links(page))
        self.assertEqual(len(links(page)), len(self.contents) + 1)
        for name in ('Large.txt', 'Two.dots.txt', 'a b.txt'):
            self.assertIn(name.encode(), page)
            self.refused(name)
        self.assertIn(b'too large, at most 65535 bytes', page)

    def test_only_the_folder(self):
        outside = os.path.join(os.path.dirname(self.root), 'outside.txt')
        with open(outside, 'wb') as out:
            out.write(b'outside')
        os.symlink(outside, os.path.join(self.root, 'Link.txt'))
        os.mkdir(os.path.join(self.root, 'Folder.txt'))
        self.write('script.py', b'x')
        self.assertEqual(len(links(self.listed())), len(self.contents))
        for name in ('../outside.txt', '%2e%2e/outside.txt', outside, 'Link.txt', 'Folder.txt', 'script.py'):
            with self.subTest(name=name):
                self.refused(name)
                reply = ask('http://test.mobitex/files?file=%s&offset=0' % name, ctp.CONV_NONE)
                self.assertNotIn(b'outside', reply[8:])

    def test_no_folder(self):
        settings.FILES = os.path.join(self.root, 'missing')
        self.assertIn(b'No files.', self.listed())


class Databases(Folder):
    def test_broken_left_out(self):
        good = self.contents['Small.pdb']
        broken = {'Short.pdb': good[:77], 'Index.pdb': good[:80], 'Name.prc': b'x' * 32 + good[32:],
                  'Offset.pqa': good[:78] + b'\0\1\0\0' + good[82:],
                  'Early.pdb': good[:78] + b'\0\0\0\1' + good[82:]}
        for name, content in broken.items():
            self.write(name, content)
        with self.assertLogs('elaine', 'WARNING') as logged:
            page = self.listed()
        self.assertEqual(len(links(page)), len(self.contents))
        for name in broken:
            self.assertNotIn(name.encode(), page)
            self.assertEqual(sum(name in line for line in logged.output), 1)

    def test_order_of_parts(self):
        parts = mailsetup.palm_database(b'MbxTestOrder', 0, 1, b'DATA', b'mbxT', [b'one', b'two'])
        self.assertIsNone(filepages.database_fault(parts))
        swapped = parts[:78] + parts[86:94] + parts[78:86] + parts[94:]
        self.assertIsNotNone(filepages.database_fault(swapped))

    def test_program(self):
        """A resource database, whose index has 10 bytes per part"""
        import activation
        program = activation.download_application(MAN, 'user1', 'mobitex.local')
        self.assertIsNone(filepages.database_fault(program))
        self.write('Program.prc', program)
        self.assertIn('http://test.mobitex/files/Program.prc', links(self.listed()))


if __name__ == '__main__':
    unittest.main()
