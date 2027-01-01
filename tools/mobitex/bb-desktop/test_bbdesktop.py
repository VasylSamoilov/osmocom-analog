#!/usr/bin/env python3
"""Self-tests: the command line against a simulated loader and a simulated handheld software."""
import contextlib
import datetime
import io
import os
import struct
import tempfile
import unittest
from unittest import mock
from zoneinfo import ZoneInfo

import bbdesktop
import desktop_commands
import desktop_link
import icalendar
import tables
import vcard
from checksums import crc16, crc32_raw
from contentlines import MAX_LINE, FormatError, fold, split_value
from databases import Record, build_fields, parse_fields
from flash import APPS_END, FLASH_END, LOG_START, SECTOR, TABLE_START, Flash
from ipd import IpdError, read_ipd
from mock_desktop import MockDesktop
from mock_dll import install_system, make_dll
from mock_loader import MockLoader, empty_flash
from organizer import (DAILY, MONTHLY_DATE, MONTHLY_DAY, WEEKLY, YEARLY_DATE, YEARLY_DAY, Appointment,
                       Contact, Memo, Phrase, Repeat)

NEW_YORK = ZoneInfo('America/New_York')
NEW_YORK_NUMBER = 0x23
BASE = FLASH_END - 79 * SECTOR
DESTRUCTIVE = ('C', 'W', 'S')


def utc(*args):
    return datetime.datetime(*args, tzinfo=NEW_YORK).astimezone(datetime.UTC)


class CommandTest(unittest.TestCase):
    """Runs the program with the device of a mock as its port."""

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = directory.name
        for module, name, value in ((desktop_link, 'DTR_TIME', 0), (desktop_link, 'QUIET_TIME', 0.05),
                                    (desktop_commands, 'CLOCK_SETTLE', 0)):
            patch = mock.patch.object(module, name, value)
            patch.start()
            self.addCleanup(patch.stop)

    def path(self, name):
        return os.path.join(self.directory, name)

    def write(self, name, data):
        with open(self.path(name), 'wb') as out:
            out.write(data)
        return self.path(name)

    def content(self, name):
        with open(self.path(name), 'rb') as stream:
            return stream.read()

    def run_on(self, device, *args, password=None):
        """Return the exit code and everything printed."""
        words = ['-p', device.device, '--no-modem-lines', *(['--ask-password'] if password else []), *args]
        out = io.StringIO()
        device.start()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out), \
                mock.patch('getpass.getpass', return_value=password):
            code = bbdesktop.main(words)
        return code, out.getvalue()


class ImageReader:
    """Reads an image of the flash in place of a loader session."""
    flash_id = 0x5056

    def __init__(self, flash):
        self.flash = flash

    def read(self, address, count):
        return bytes(self.flash[address - BASE:address - BASE + count])

    read_block = read


class LoaderTest(CommandTest):

    def setUp(self):
        super().setUp()
        self.flash = install_system(empty_flash())
        self.first = self.write('first.dll', make_dll('First.dll', {'RIMOS.EXE': ['OsOne', 2]},
                                                      ('RimHeader', 'FirstCall')))
        self.second = self.write('second.dll', make_dll('Second.dll', {'RIMOS.EXE': ['OsTwo'],
                                                                       'First.dll': ['FirstCall']}))

    def loader(self, *args, flash=None, password=None, device_password=None):
        device = MockLoader(bytearray(flash or self.flash), password=device_password)
        code, text = self.run_on(device, *args, password=password)
        return code, text, device

    def assert_untouched(self, device):
        self.assertFalse(set(DESTRUCTIVE) & set(device.commands), device.commands)

    def loaded(self):
        code, text, device = self.loader('load', self.first, self.second, '--yes')
        self.assertEqual(code, 0, text)
        return device.flash

    def put(self, flash, address, data):
        flash[address - BASE:address - BASE + len(data)] = data

    def test_reading_commands_change_nothing(self):
        flash = self.loaded()
        for command in (['hardware'], ['dir', '-v'], ['map'], ['save-files', self.path('x.dmp')]):
            code, text, device = self.loader(*command, flash=flash)
            self.assertEqual(code, 0, text)
            self.assert_untouched(device)
            self.assertEqual(device.commands[-1], 'X')
            self.assertEqual(device.flash, flash)

    def test_dir_and_map(self):
        flash = self.loaded()
        text = self.loader('dir', '-v', flash=flash)[1]
        self.assertRegex(text, r'PAGER957.EXE +2.5.5.0 +262144 +group 0')
        self.assertRegex(text, r'Second.dll[^\n]*group 1\n +needs RIMOS.EXE, First.dll')
        text = self.loader('map', flash=flash)[1]
        self.assertRegex(text, r'3e30000-[0-9a-f]+ +\d+  \(free\)')

    def assert_first_call(self, flash, address):
        """The second function of First.dll is at offset 4 of its code, which starts with its name."""
        self.assertEqual(bytes(flash[address - 4 - BASE:address + 5 - BASE]), b'First.dll')

    def test_load_links_calls(self):
        """The jump table of the second application holds the addresses in the system and the first one."""
        flash = self.loaded()
        table = struct.unpack_from('<3I', flash, TABLE_START + 4 - BASE)
        self.assertEqual(table, (APPS_END - 4 * SECTOR, APPS_END - 4 * SECTOR + 16, 0))
        system, _, call, _ = struct.unpack_from('<4I', flash, TABLE_START + 16 - BASE)
        self.assertEqual(system, APPS_END - 4 * SECTOR + 16)
        self.assert_first_call(flash, call)

    def test_load_needs_yes(self):
        code, text, device = self.loader('load', self.first)
        self.assertEqual(code, 1)
        self.assertIn('--yes', text)
        self.assert_untouched(device)

    def test_load_missing_library(self):
        code, text, device = self.loader('load', self.second, '--yes')
        self.assertEqual((code, text.strip()), (1, 'Second.dll needs First.dll'))
        self.assert_untouched(device)

    def test_load_missing_function(self):
        bad = self.write('bad.dll', make_dll('Bad.dll', {'RIMOS.EXE': ['OsNine']}))
        code, text, device = self.loader('load', bad, '--yes')
        self.assertEqual((code, text.strip()), (1, 'Bad.dll needs function OsNine of RIMOS.EXE'))
        self.assert_untouched(device)

    def test_load_refuses_other_files(self):
        for name, data in (('text.dll', b'hello'), ('cut.dll', make_dll('A.dll', {})[:300])):
            code, text, device = self.loader('load', self.write(name, data), '--yes')
            self.assertEqual(code, 1, text)
            self.assertEqual(device.commands, [])

    def test_replace_keeps_users_working(self):
        """A new version at another place: the application that uses it gets the new address."""
        flash = self.loaded()
        code, text, device = self.loader('load', self.first, '--join', '--yes', flash=flash)
        self.assertEqual(code, 0, text)
        call = struct.unpack_from('<I', device.flash, TABLE_START + 24 - BASE)[0]
        self.assert_first_call(device.flash, call)
        self.assertNotEqual(call, struct.unpack_from('<I', flash, TABLE_START + 24 - BASE)[0])

    def test_erase(self):
        flash = self.loaded()
        code, text, device = self.loader('erase', 'first.dll', '--yes', flash=flash)
        self.assertEqual((code, text.strip()), (1, 'Second.dll needs First.dll'))
        self.assert_untouched(device)
        code, text, device = self.loader('erase', 'second.dll', '--yes', flash=flash)
        self.assertEqual(code, 0, text)
        self.assertNotIn('Second.dll', self.loader('dir', flash=device.flash)[1])
        code, text, device = self.loader('erase', 'first.dll', '--yes', flash=device.flash)
        self.assertEqual(code, 0, text)
        size = APPS_END - BASE
        self.assertEqual(device.flash[:size], self.flash[:size])

    def test_erase_leaves_the_system(self):
        code, _, device = self.loader('erase', 'PAGER957.EXE', '--yes')
        self.assertEqual(code, 1)
        self.assert_untouched(device)

    def names(self, flash):
        """The applications in the flash, after checking their images and their jump tables."""
        layout = Flash(ImageReader(flash))
        self.assertEqual(layout.release(), -2)
        apps = {app.name: app for group in layout.groups() for app in group if not app.erased}
        for app in list(apps.values())[1:]:
            data = flash[app.base - BASE:app.header - BASE]
            self.assertEqual(crc32_raw(data), app.words[5], app.name)
            for library, address, functions in app.libraries:
                source = apps['PAGER957.EXE' if library == 'RIMOS.EXE' else library]
                found = struct.unpack_from(f'<{len(functions) + 1}I', flash, address - BASE)
                self.assertEqual(found, (*(source.exports.find(name) for name in functions), 0), app.name)
        return set(apps) - {'PAGER957.EXE'}

    def interrupted(self, flash, *args):
        """The flash after each point at which the handheld can stop in the command."""
        quick = {'REPLY_TIME': 0.03, 'ERASE_TIME': 0.03, 'CHECK_TIME': 0.03, 'RETRIES': 1}
        for count in range(100):
            device = MockLoader(bytearray(flash))
            device.changes_left = count
            with mock.patch.multiple('loader', **quick):
                code, _ = self.run_on(device, *args)
            if code == 0:
                self.assertGreater(count, 3)
                return
            yield device.flash

    def repaired(self, flash):
        """Half of the release word already has its final value, so the last point needs no repair."""
        if not Flash(ImageReader(flash)).interrupted:
            return flash
        code, text, device = self.loader('repair', '--yes', flash=flash)
        self.assertEqual(code, 0, text)
        return device.flash

    def test_interrupted_erase(self):
        """Repair works at each point, and the application is then either whole or gone."""
        flash = self.loaded()
        third = self.write('third.dll', make_dll('Third.dll', {'RIMOS.EXE': ['OsOne']}))
        flash = self.loader('load', third, '--yes', flash=flash)[2].flash
        both = {'First.dll', 'Second.dll'}
        for victims in ({'Second.dll'}, both, {'Third.dll'}):
            for broken in self.interrupted(flash, 'erase', *sorted(victims), '--yes'):
                left = self.names(self.repaired(broken))
                self.assertEqual(left | victims, both | {'Third.dll'})

    def test_interrupted_load(self):
        """The same command again works at each point, and so does repair."""
        flash = self.loader('load', self.first, '--yes')[2].flash
        for extra in ([], ['--join']):
            command = ['load', self.second, '--yes', *extra]
            for broken in self.interrupted(flash, *command):
                code, text, device = self.loader(*command, flash=broken)
                self.assertEqual(code, 0, text)
                self.assertEqual(self.names(device.flash), {'First.dll', 'Second.dll'})
                self.assertIn('First.dll', self.names(self.repaired(broken)))

    def test_interrupted_load_then_other_file(self):
        flash = self.loader('load', self.first, '--yes')[2].flash
        other = self.write('other.dll', make_dll('Other.dll', {'RIMOS.EXE': ['OsOne']}, size=0x3000))
        for extra in ([], ['--join']):
            for broken in self.interrupted(flash, 'load', self.second, '--yes', *extra):
                code, text, device = self.loader('load', other, '--yes', flash=broken)
                self.assertEqual(code, 0, text)
                self.assertLessEqual({'First.dll', 'Other.dll'}, self.names(device.flash))

    def test_interrupted_replacement(self):
        """Second.dll uses the replaced First.dll."""
        flash = self.loaded()
        for extra in ([], ['--join']):
            command = ['load', self.first, '--yes', *extra]
            for broken in self.interrupted(flash, *command):
                code, text, device = self.loader(*command, flash=broken)
                self.assertEqual(code, 0, text)
                self.assertEqual(self.names(device.flash), {'First.dll', 'Second.dll'})

    def test_nothing_to_repair(self):
        code, text, device = self.loader('repair', '--yes', flash=self.loaded())
        self.assertEqual((code, text.strip()), (1, 'there is nothing to repair'))
        self.assert_untouched(device)

    def test_map_with_erased_group(self):
        flash = self.loaded()
        third = self.write('third.dll', make_dll('Third.dll', {'RIMOS.EXE': ['OsOne']}))
        flash = self.loader('load', third, '--yes', flash=flash)[2].flash
        flash = self.loader('erase', 'First.dll', 'Second.dll', '--yes', flash=flash)[2].flash
        text = self.loader('map', flash=flash)[1]
        self.assertRegex(text, r'3fa0000-3faffff +65536  \(erased')
        self.assertRegex(text, r'3e30000-[0-9a-f]+ +\d+  \(free\)')

    def files(self):
        flash = bytearray(self.flash)
        self.put(flash, BASE + 5000, b'some data')
        self.put(flash, BASE + 3 * SECTOR, bytes(range(256)) * 300)
        return flash

    def test_save_and_load_files(self):
        flash = self.files()
        self.assertEqual(self.loader('save-files', self.path('a.dmp'), flash=flash)[0], 0)
        code, text, device = self.loader('load-files', self.path('a.dmp'), '--backup', self.path('b.dmp'),
                                         '--yes')
        self.assertEqual(code, 0, text)
        self.assertEqual(device.flash, flash)
        self.assertEqual(set(self.content('b.dmp')), {0xFF})

    def test_other_checksum_means_reading_back(self):
        """A handheld that works out another checksum than expected is still compared correctly."""
        with mock.patch('mock_loader.crc32_raw', return_value=1):
            code, text, device = self.loader('save-files', self.path('a.dmp'), flash=self.files())
            self.assertEqual(code, 0, text)
            code, text, device = self.loader('load', self.first, '--yes')
        self.assertEqual(code, 0, text)
        self.assertIn('V', device.commands)

    def test_save_does_not_overwrite(self):
        code, _, _ = self.loader('save-files', self.write('a.dmp', b'old'))
        self.assertEqual((code, self.content('a.dmp')), (1, b'old'))

    def test_wipe_files(self):
        flash = self.files()
        for args in (['--yes'], ['--no-backup'], ['--yes', '--backup', self.write('old', b'')]):
            code, text, device = self.loader('wipe-files', *args, flash=flash)
            self.assertEqual(code, 1, text)
            self.assert_untouched(device)
        code, text, device = self.loader('wipe-files', '--backup', self.path('b.dmp'), '--yes', flash=flash)
        self.assertEqual(code, 0, text)
        self.assertEqual(device.flash, self.flash)
        self.assertEqual(self.content('b.dmp')[:SECTOR * 50], flash[:SECTOR * 50])

    def test_load_files_checks_the_dump(self):
        blank = b'\xff' * len(self.flash)
        log = struct.pack('<10I', 0xF50AA05F, 0, BASE, 0x3E60000, 0x3E60000, APPS_END, 0, 0, 0, 0)
        log += struct.pack('<2I', crc32_raw(log), 2)
        start = LOG_START - BASE
        other_size = blank[:start] + log + blank[start + len(log):]
        behind = blank[:50 * SECTOR] + b'\0' + blank[50 * SECTOR + 1:]
        cases = [(blank[:-1], ['--model', '957']), (blank, []), (blank, ['--model', '12345678']),
                 (other_size, ['--model', '957']), (behind, ['--model', '957'])]
        for number, (data, extra) in enumerate(cases):
            code, text, device = self.loader('load-files', self.write(f'{number}.dmp', data), *extra,
                                             '--no-backup', '--yes')
            self.assertEqual(code, 1, text)
            self.assert_untouched(device)

    def test_load_files_changed_after_saving(self):
        self.loader('save-files', self.path('a.dmp'))
        data = bytearray(self.content('a.dmp'))
        data[0] = 0
        code, text, device = self.loader('load-files', self.write('a.dmp', data), '--no-backup', '--yes')
        self.assertEqual(code, 1, text)
        self.assertEqual(device.commands, [])

    def test_password(self):
        code, text, device = self.loader('dir', device_password='secret')
        self.assertEqual((code, device.attempts), (1, 10), text)
        code, text, device = self.loader('dir', device_password='secret', password='wrong')
        self.assertEqual((code, device.attempts), (1, 9), text)
        code, text, device = self.loader('dir', device_password='secret', password='secret')
        self.assertEqual(code, 0, text)


class DesktopTest(CommandTest):

    def desktop(self, *args, password=None, **options):
        device = MockDesktop(**options)
        code, text = self.run_on(device, *args, password=password)
        return code, text, device

    def contents(self):
        return {'Memos': [Memo(f'Memo {number}', 'x' * 1500).to_record() for number in range(3)],
                'Address Book': [Contact({'first_name': 'Ann', 'last_name': 'Example'}).to_record()],
                'AutoText': [], 'Calendar': []}

    def test_info_and_list(self):
        code, text, _ = self.desktop('info')
        self.assertEqual(code, 0, text)
        self.assertIn('2002-03-04 09:00:00', text)
        text = self.desktop('list', databases=self.contents())[1]
        self.assertRegex(text, r' 3 +\d+  Memos')

    def test_broken_frame_is_asked_for_again(self):
        device = MockDesktop(self.contents())
        device.broken_frames = 2
        code, text = self.run_on(device, 'list')
        self.assertEqual(code, 0, text)

    def test_password(self):
        for password, code, attempts in ((None, 1, 10), ('wrong1', 1, 9), ('secret', 0, 10)):
            device = MockDesktop(password='secret')
            found, text = self.run_on(device, 'list', password=password)
            self.assertEqual((found, device.attempts), (code, attempts), text)

    def test_backup_and_restore(self):
        code, text, _ = self.desktop('backup', self.path('a.ipd'), databases=self.contents())
        self.assertEqual(code, 0, text)
        code, text, device = self.desktop('restore', self.path('a.ipd'), '--database', 'memos', '--backup',
                                          self.path('b.ipd'), '--yes')
        self.assertEqual(code, 0, text)
        self.assertEqual([record.fields for record in device.databases['Memos']],
                         [record.fields for record in self.contents()['Memos']])
        self.assertEqual(device.databases['Address Book'], [])
        self.assertIn('K0CAAAK1', device.letters)
        self.assertEqual([name for name, _ in read_ipd(self.content('b.ipd'))], list(self.contents()))

    def test_changes_need_yes(self):
        self.desktop('backup', self.path('a.ipd'), databases=self.contents())
        vcf = self.write('a.vcf', vcard.dump([Contact({'last_name': 'X'})]).encode())
        for args in (['restore', self.path('a.ipd'), '--database', 'Memos', '--no-backup'],
                     ['restore', self.path('a.ipd'), '--database', 'Memos', '--yes'],
                     ['import', 'contacts', vcf], ['set-clock']):
            code, text, device = self.desktop(*args)
            self.assertEqual((code, device.letters), (1, ''), text)

    def test_import_twice(self):
        vcf = self.write('a.vcf', vcard.dump([Contact({'last_name': 'X', 'work_phone': '1'})]).encode())
        code, text, device = self.desktop('import', 'contacts', vcf, '--yes')
        self.assertEqual((code, len(device.databases['Address Book'])), (0, 1), text)
        code, text, device = self.desktop('import', 'contacts', vcf, '--yes', databases=device.databases)
        self.assertEqual((code, len(device.databases['Address Book'])), (0, 1), text)

    def test_export(self):
        for name in ('contacts.vcf', 'contacts.csv', 'memos.txt', 'memos.csv', 'autotext.csv',
                     'calendar.ics'):
            code, text, _ = self.desktop('export', name.split('.')[0], self.path(name),
                                         databases=self.contents())
            self.assertEqual(code, 0, text)
        self.assertIn(b'N:Example;Ann;;;', self.content('contacts.vcf'))
        code, _, device = self.desktop('export', 'calendar', self.path('a.vcf'))
        self.assertEqual((code, device.letters), (1, ''))

    def test_clock(self):
        """With the wrong summer time flag the handheld is an hour off, and the time is sent again."""
        for summer, letters in ((False, 'YH'), (True, 'YHYH')):
            with mock.patch('zoneinfo.ZoneInfo', return_value=datetime.UTC):
                code, text, device = self.desktop('set-clock', '--zone', 'Europe/London', '--yes',
                                                  summer=summer)
            self.assertEqual((code, device.letters), (0, letters), text)


class FormatTest(unittest.TestCase):

    def test_checksums(self):
        self.assertEqual(crc16(b'123456789'), 0x2189)
        self.assertEqual(crc32_raw(b'123456789'), 0x2DFD2D88)

    def test_fields(self):
        fields = [(1, b'abc'), (2, b'')]
        self.assertEqual(parse_fields(build_fields(fields) + b'\xff' * 6), fields)
        with self.assertRaises(ValueError):
            parse_fields(b'\x09\0\x01abc')

    def test_ipd_errors(self):
        for data in (b'', b'Inter@ctive Pager Backup/Restore File\n\x02\0'):
            with self.assertRaises(IpdError):
                read_ipd(data)

    def test_records(self):
        items = [Contact({'first_name': 'Jürgen', 'email': 'a@example.com\nb@example.com', 'notes': 'x\ny'}),
                 Memo('Title', 'Line\nLine'), Phrase('teh', 'the')]
        for item in items:
            self.assertEqual(type(item).from_record(item.to_record()), item)
        with self.assertRaises(ValueError):
            Contact({'notes': 'no name'})
        self.assertEqual(Memo('日', '').to_record().fields[0][1], b'?\0')

    def appointments(self):
        def item(name, repeat=None, **options):
            return Appointment(name, utc(2002, 3, 29, 17), utc(2002, 3, 29, 18), zone=NEW_YORK_NUMBER,
                               repeat=repeat, **options)
        return [
            item('Single', location='Room; 5', notes='a,b\nc', reminder=utc(2002, 3, 29, 16, 45)),
            item('Daily', Repeat(DAILY, 3, utc(2002, 4, 29, 17), day=29, month=3)),
            item('Weekly', Repeat(WEEKLY, 2, days=0b100010, day=29, month=3)),
            item('Date', Repeat(MONTHLY_DATE, day=29, month=3)),
            item('Day', Repeat(MONTHLY_DAY, day=29, month=3, weekday=5, week=5)),
            item('Year', Repeat(YEARLY_DATE, day=29, month=3)),
            item('Last Friday', Repeat(YEARLY_DAY, day=29, month=3, weekday=5, week=5)),
            Appointment('All day', utc(2002, 4, 7), utc(2002, 4, 8), zone=NEW_YORK_NUMBER, all_day=True),
        ]

    def test_appointment_bytes(self):
        """Times count minutes since 1900; the Unix time starts 2208988800 seconds later."""
        start = datetime.datetime(2002, 3, 6, 14, tzinfo=datetime.UTC)
        item = Appointment('S', start, start, zone=NEW_YORK_NUMBER, repeat=Repeat(WEEKLY, days=10))
        number = struct.pack('<I', int((start.timestamp() + 2208988800) // 60))
        self.assertEqual(item.to_record().fields, [
            (1, b'*'), (2, b'S\0'), (0x1E, b'\x23\0'), (6, number), (7, number), (5, b'\xff' * 4),
            (0x1A, b'\xff' * 4), (0xFF, b'\0'),
            (0x0C, b'\x0c\x01\x01\0' + number + b'\xff' * 4 + b'\x0a' + bytes(5))])

    def test_calendar_through_ics(self):
        items = self.appointments()
        found, skipped = icalendar.load(icalendar.dump(items, NEW_YORK), NEW_YORK)
        self.assertEqual(skipped, [])
        self.assertEqual(found, items)

    def test_calendar_that_does_not_fit(self):
        head = 'BEGIN:VCALENDAR\nBEGIN:VEVENT\nSUMMARY:A\nDTSTART:20020304T150000Z\n'
        for line in ('RRULE:FREQ=DAILY;COUNT=3', 'RRULE:FREQ=MONTHLY;BYDAY=MO,TU', 'RRULE:FREQ=HOURLY',
                     'RRULE:FREQ=MONTHLY;BYMONTHDAY=9', 'EXDATE:20020305T150000Z', 'DTEND;TZID=No/Where:1T2'):
            found, skipped = icalendar.load(f'{head}{line}\nEND:VEVENT\nEND:VCALENDAR\n', NEW_YORK)
            self.assertEqual((found, len(skipped)), ([], 1), line)
        with self.assertRaises(FormatError):
            icalendar.load(head, NEW_YORK)

    def test_duration(self):
        text = ('BEGIN:VEVENT\nDTSTART;TZID="America/New_York":20020304T100000\nDURATION:PT1H30M\n'
                'BEGIN:VALARM\nTRIGGER:-P1D\nEND:VALARM\nEND:VEVENT\n')
        item = icalendar.load(text, ZoneInfo('Europe/Berlin'))[0][0]
        self.assertEqual((item.start, item.end), (utc(2002, 3, 4, 10), utc(2002, 3, 4, 11, 30)))
        self.assertEqual(item.reminder, utc(2002, 3, 3, 10))
        self.assertEqual(item.zone, NEW_YORK_NUMBER)

    def test_contacts_through_files(self):
        contacts = [Contact({'first_name': 'Ann', 'last_name': 'Ex; ample', 'prefix': 'Dr', 'company': 'A, B',
                             'work_phone': '1', 'work_phone_2': '2', 'home_phone': '3', 'mobile': '4',
                             'fax': '5', 'pager': '6', 'phone': '7', 'other_phone': '8', 'pin': '12345678',
                             'email': 'a@example.com\nb@example.com', 'work_address_1': 'Street 1',
                             'work_address_2': 'Floor 2', 'work_city': 'Waterloo', 'home_country': 'Canada',
                             'notes': 'long ' * 50, 'user_1': 'u'}),
                    Contact({'company': 'Only'})]
        self.assertEqual(vcard.load(vcard.dump(contacts)), contacts)
        self.assertEqual(tables.load_csv(tables.dump_csv(contacts, Contact), Contact), contacts)

    def test_old_vcard(self):
        text = ('BEGIN:VCARD\r\nVERSION:2.1\r\nFN:Just Name\r\nTEL;CELL:+1 2\r\nitem1.TEL;HOME;FAX:3\r\n'
                'END:VCARD\r\n')
        expected = Contact({'last_name': 'Just Name', 'mobile': '+1 2', 'fax': '3'})
        self.assertEqual(vcard.load(text), [expected])

    def test_memos_through_files(self):
        memos = [Memo('One', 'a\n\nb\n'), Memo('Two', '')]
        self.assertEqual(tables.load_text(tables.dump_text(memos)), memos)
        self.assertEqual(tables.load_csv(tables.dump_csv(memos, Memo), Memo), memos)
        with self.assertRaises(FormatError):
            tables.load_csv('name\nx\n', Memo)

    def test_lines(self):
        self.assertEqual(split_value('a\\;b;;c'), ['a;b', '', 'c'])
        self.assertTrue(all(len(part.encode()) <= MAX_LINE for part in fold('ü' * 100).split('\r\n')))

    def test_record_default(self):
        self.assertIsNot(Record().fields, Record().fields)


if __name__ == '__main__':
    unittest.main()
