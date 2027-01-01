"""Tests of flashdump.py against simulated handhelds. Run: make test"""
import contextlib
import io
import json
import os
import re
import stat
import tempfile
import unittest
from unittest import mock

import flash
import flashdump
import links
import mock_handheld
from mock_handheld import MockLoader, MockProgram

DATA = mock_handheld.sample_flash()
TOP = '3fe0000-4000000'                 #!< two sectors, for the short tests
TOP_START = 0x3FE0000
TOP_DATA = DATA[TOP_START - flash.FLASH_START:]
HERE = os.path.dirname(os.path.abspath(__file__))


def run(*args):
    """Run flashdump.py. Returns its exit status and what it printed."""
    text = io.StringIO()
    with contextlib.redirect_stdout(text), contextlib.redirect_stderr(text):
        status = flashdump.main([str(arg) for arg in args])
    return status, text.getvalue()


def damage(numbers, change):
    """Faults for the blocks with these numbers, counted from 1."""
    return lambda number, answer: change(answer) if number in numbers else answer


class Case(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = folder.name
        self.image = os.path.join(self.folder, 'unit.img')

    def copy(self, handheld, *more):
        handheld.start()
        link = 'program' if isinstance(handheld, MockProgram) else 'loader'
        return run('copy', '--port', handheld.device, '--link', link, *more, self.image)

    def content(self, path=None):
        with open(path or self.image, 'rb') as f:
            return f.read()

    def manifest(self):
        with open(self.image + '.json') as f:
            return json.load(f)


class BothLinks:
    """The same tests for the loader and for the program on the handheld."""
    HANDHELD = None

    def test_whole_flash(self):
        handheld = self.HANDHELD(DATA)
        status, text = self.copy(handheld)
        self.assertEqual(status, 0, text)
        self.assertEqual(self.content(), DATA)
        self.assertEqual(stat.S_IMODE(os.stat(self.image).st_mode), 0o600)
        manifest = self.manifest()
        self.assertTrue(manifest['checked by the handheld'])
        self.assertEqual(manifest['size'], flash.FLASH_SIZE)
        self.assertEqual(manifest['regions'][-1]['end'], '0x4000000')
        self.assertEqual(sorted(os.listdir(self.folder)), ['unit.img', 'unit.img.json'])
        for address, count in handheld.reads:
            self.assertTrue(flash.FLASH_START <= address and address + count <= flash.FLASH_END)

    def test_bad_line(self):
        changes = {
            'damaged': lambda answer: answer[:100] + bytes([answer[100] ^ 4]) + answer[101:],
            'lost': lambda answer: answer[:0],
            'cut': lambda answer: answer[:200],
            'one byte lost': lambda answer: answer[:50] + answer[51:],
            'noise in front': lambda answer: b'FD\x00\x06' + answer,
        }
        for number, (name, change) in enumerate(changes.items()):
            with self.subTest(name):
                self.image = os.path.join(self.folder, f'{number}.img')
                status, text = self.copy(self.HANDHELD(DATA, damage({3, 7, 8}, change)), '--range', TOP)
                self.assertEqual(status, 0, text)
                self.assertEqual(self.content(), TOP_DATA)
                if name != 'noise in front':
                    self.assertIn('3 blocks repeated', text)

    def test_dead_line_and_resume(self):
        dead = damage(range(100, 100000), lambda answer: answer[:0])
        status, text = self.copy(self.HANDHELD(DATA, dead), '--range', TOP)
        self.assertEqual(status, 1, text)
        self.assertFalse(os.path.exists(self.image))
        status, text = self.copy(self.HANDHELD(DATA), '--range', TOP)
        self.assertEqual(status, 0, text)
        self.assertEqual(self.content(), TOP_DATA)

    def test_stop_and_resume(self):
        handheld = self.HANDHELD(DATA)
        in_second_sector = 140 if self.HANDHELD is MockLoader else 70

        def interrupt(simulated):
            if simulated.blocks == in_second_sector:
                os.kill(os.getpid(), flashdump.signal.SIGINT)
        handheld.after_block = interrupt
        status, text = self.copy(handheld, '--range', TOP)
        self.assertEqual(status, 1, text)
        self.assertIn('goes on', text)
        with open(self.image + '.part.json') as f:
            self.assertEqual(json.load(f)['done'], [TOP_START])
        second = self.HANDHELD(DATA)
        status, text = self.copy(second, '--range', TOP)
        self.assertEqual(status, 0, text)
        self.assertIn('1 of 2 sectors', text)
        self.assertEqual(min(address for address, _ in second.reads), flash.FIXED_START)
        self.assertEqual(self.content(), TOP_DATA)

    def test_changed_between_two_parts(self):
        old = bytearray(DATA)
        old[TOP_START - flash.FLASH_START + 5] ^= 0xFF
        with mock.patch.object(flashdump.Copy, 'verify', side_effect=links.LinkError('gone')):
            self.copy(self.HANDHELD(old), '--range', TOP)
        status, text = self.copy(self.HANDHELD(DATA), '--range', TOP)
        self.assertEqual(status, 0, text)
        self.assertIn('read again: 0x3fe0000', text)
        self.assertEqual(self.content(), TOP_DATA)

    def test_refused_block(self):
        handheld = self.HANDHELD(DATA)
        handheld.refuse = range(0x3FF6000, 0x3FF8000)
        status, text = self.copy(handheld, '--range', TOP)
        self.assertEqual(status, 1)
        self.assertIn('refused: 0x3ff6', text)
        self.assertFalse(os.path.exists(self.image))
        status, text = self.copy(MockProgram(DATA), '--range', TOP)
        self.assertEqual(status, 0, text)
        self.assertEqual(self.content(), TOP_DATA)

    def test_nothing_overwritten(self):
        for name in ('unit.img', 'unit.img.json', 'unit.img.part'):
            with self.subTest(name):
                path = os.path.join(self.folder, name)
                with open(path, 'w') as f:
                    f.write('mine')
                handheld = self.HANDHELD(DATA)
                status, text = self.copy(handheld)
                self.assertEqual(status, 1)
                self.assertIn('exists', text)
                self.assertEqual(self.content(path), b'mine')
                self.assertEqual(handheld.reads, [])
                os.remove(path)


class LoaderTest(BothLinks, Case):
    HANDHELD = MockLoader

    def test_only_reading_commands(self):
        handheld = MockLoader(DATA)
        self.copy(handheld, '--range', TOP)
        self.assertEqual(''.join(handheld.commands[:6]), 'BBUvRI')
        self.assertEqual(set(handheld.commands), set('BUvRIVX'))
        self.assertEqual(handheld.commands[-1], 'X')
        link = links.LoaderLink(mock.Mock())
        for number in range(256):
            if chr(number) not in 'BUvRIVX':
                with self.assertRaises(ValueError):
                    link._command(chr(number))
        link.line.write.assert_not_called()

    def test_password(self):
        handheld = MockLoader(DATA, locked=True)
        status, text = self.copy(handheld)
        self.assertEqual(status, 1)
        self.assertIn('password', text)
        self.assertEqual(''.join(handheld.commands), 'BBUvRX')

    def test_other_handheld(self):
        status, text = self.copy(MockLoader(DATA, flash_type=0x8890))
        self.assertEqual(status, 1)
        self.assertIn('not that of a 957', text)

    def test_no_checksum_command(self):
        handheld = MockLoader(DATA)
        handheld.has_checksum = False
        status, text = self.copy(handheld, '--range', TOP)
        self.assertEqual(status, 0, text)
        self.assertIn('second copy', text)
        self.assertFalse(self.manifest()['checked by the handheld'])

    def test_nobody_there(self):
        handheld = MockLoader(DATA)
        handheld.serve = lambda: None
        with mock.patch.object(links.LoaderLink, 'ATTENTION_TRIES', 2):
            status, text = self.copy(handheld)
        self.assertEqual(status, 1)
        self.assertIn('does not answer', text)


class ProgramTest(BothLinks, Case):
    HANDHELD = MockProgram

    def test_stop_on_the_handheld(self):
        handheld = MockProgram(DATA)
        last_block = 70

        def stop(simulated):
            if simulated.blocks == last_block:
                simulated.press_stop()
        handheld.after_block = stop
        status, text = self.copy(handheld, '--range', TOP)
        self.assertEqual(status, 1)
        self.assertIn('stopped on the handheld', text)


class RangeTest(unittest.TestCase):
    def test_never_outside_the_flash(self):
        outside = (
            (flash.FLASH_START - 1, 1), (flash.FLASH_START - 4, 8), (flash.FLASH_END, 1),
            (flash.FLASH_END - 4, 5), (0, 4), (flash.FLASH_START, 0), (0x3C00000, -1),
        )
        for kind in links.LINKS.values():
            link = kind(mock.Mock())
            for address, count in outside:
                for function in (link.read_block, link.checksum):
                    with self.assertRaises(ValueError):
                        function(address, count)
            link.line.write.assert_not_called()

    def test_argument(self):
        self.assertEqual(flashdump.parse_range('0x3ff0000-4000000'), (0x3FF0000, 0x4000000))
        for text in ('3b00000-3b10000', '3ff0000-4002000', '3ff0001-4000000', '4000000-3ff0000', 'all'):
            with self.assertRaises(flashdump.argparse.ArgumentTypeError):
                flashdump.parse_range(text)

    def test_same_range_in_the_program(self):
        with open(os.path.join(HERE, 'flashcopy.c')) as f:
            source = f.read()
        for name in ('FLASH_START', 'FLASH_END'):
            value = re.search(rf'#define {name}\s+(0x[0-9A-F]+)ul', source)[1]
            self.assertEqual(int(value, 16), getattr(flash, name))


class ImageTest(Case):
    def setUp(self):
        super().setUp()
        self.write('unit.img', DATA)

    def write(self, name, data):
        path = os.path.join(self.folder, name)
        with open(path, 'wb') as f:
            f.write(data)
        return path

    def one_changed(self, name, address):
        data = bytearray(DATA)
        data[address - flash.FLASH_START] ^= 1
        return self.write(name, data)

    def test_modules(self):
        folder = os.path.join(self.folder, 'out')
        status, text = run('modules', self.image, '--extract', folder)
        self.assertEqual(status, 0)
        self.assertRegex(text, r'SYSTEM\.EXE +2\.1\.1\.23 .* good')
        self.assertRegex(text, r'Program\.dll +2\.1\.1\.23 .* good')
        names = os.listdir(folder)
        self.assertEqual(len(names), 2)
        for name in names:
            self.assertIn(self.content(os.path.join(folder, name)), DATA)
        self.assertEqual(run('modules', self.image, '--extract', folder)[0], 1)

    def test_check(self):
        self.assertEqual(run('check', self.image)[0], 0)
        saved = bytearray(b'\xff' * len(DATA))
        for start, end in ((flash.FLASH_START, 0x3E60000), (flash.ALLOCATION_START, 0x3FF6000)):
            part = slice(start - flash.FLASH_START, end - flash.FLASH_START)
            saved[part] = DATA[part]
        dump = self.write('savefs', saved)
        status, text = run('check', self.image, '--savefs', dump, '--second', self.image)
        self.assertEqual(status, 0, text)
        status, text = run('check', self.image, '--second', self.one_changed('second', 0x3B20000))
        self.assertEqual(status, 1)
        self.assertIn('1 bytes differ', text)

    def test_damaged_module(self):
        status, text = run('check', self.one_changed('bad', flash.FIXED_START - 500))
        self.assertEqual(status, 1)
        self.assertIn('wrong checksum: SYSTEM.EXE', text)

    def test_blank_programs(self):
        data = bytearray(DATA)
        data[0x3E60000 - flash.FLASH_START:flash.FIXED_START - flash.FLASH_START] = b'\xff' * 0x190000
        self.assertEqual(run('check', self.write('blank', data))[0], 1)

    def test_wrong_size(self):
        self.assertEqual(run('check', self.write('short', DATA[:-1]))[0], 1)


if __name__ == '__main__':
    unittest.main()
