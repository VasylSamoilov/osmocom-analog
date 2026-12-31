"""palm-ident.py business: the real command over a pseudo terminal against a simulated Palm i705"""
import base64
import glob
import importlib.util
import json
import os
import pty
import re
import select
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tty
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, 'palm-ident.py')
spec = importlib.util.spec_from_file_location('palm_ident', TOOL)
ident = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ident)

MESSAGES, KEYS = 'MultiMail Messages', 'MultiMail SData'
KEY_FILE = 'business-key-01B001.json'
RUN_TIMEOUT_S = 60
NOT_FOUND, PARAMETER, DATABASE_OPEN, NONE_OPEN, CANNOT_OPEN, NO_SPACE = 5, 4, 7, 6, 10, 16
ALL_BYTES, CATEGORIES = 0xFFFF, 16
PROCESS_RPC = 0x2D
NVPREF_GET, GET_ROM_TOKEN, MEM_MOVE = 0xA35F, 0xA340, 0xA026      # system calls
KEY = bytes(range(32))
# the MultiMail and MMNotify programs in the ROM of the i705 read this record as KEY
KEY_RECORD = b'\x01AAECAwQFBgcICQoLDA0ODxAREhMUFRYXGBkaGxwdHh8='


class PalmError(Exception):
    pass


def check(condition, error=PARAMETER):
    if not condition:
        raise PalmError(error)


def fields(layout, data):
    """The fields of an argument that must have exactly the size of the layout"""
    check(len(data) == struct.calcsize(layout))
    return struct.unpack(layout, data)


def name_after(layout, data):
    """The fields in front of a database name, and the name, which ends with a zero byte"""
    size = struct.calcsize(layout)
    check(len(data) > size + 1 and data[-1] == 0)
    return *struct.unpack(layout, data[:size]), data[size:-1].decode('latin-1')


class Wire:
    """The Palm's end of the cable, as a port for the packet layers of palm-ident.py"""

    def __init__(self, fd):
        self.fd = fd

    def write(self, data):
        while data:
            data = data[os.write(self.fd, data):]

    def read(self, count, timeout):
        ready, _, _ = select.select([self.fd], [], [], timeout)
        return os.read(self.fd, count) if ready else b''

    def exactly(self, count):
        data = b''
        while len(data) < count:
            data += os.read(self.fd, count - len(data))
        return data


class NetSyncLink:
    """USB: the Palm's side of the handshake, then packets of type, transaction id, size and data"""

    def __init__(self, wire):
        self.wire = wire
        wire.write(bytes.fromhex('90010000000000000020000000080100000000000000'))
        for size in (50, 8):
            self.receive()
            self.send(bytes(size))

    def receive(self):
        _, self.txid, size = struct.unpack('>BBI', self.wire.exactly(6))
        return self.wire.exactly(size)

    def send(self, data):
        self.wire.write(struct.pack('>BBI', 1, self.txid, len(data)) + data)


class SerialLink:
    """Serial: the CMP wakeup and its answer, then PADP messages"""

    def __init__(self, wire):
        self.padp = ident.PADP(ident.SLP(wire))
        self.padp.send(0xFF, struct.pack('>BBHHI', 1, 0, 0x0101, 0, 57600))
        _, answer = self.padp.recv()
        assert answer[0] == ident.CMP_INIT

    def receive(self):
        self.txid, data = self.padp.recv()
        return data

    def send(self, data):
        self.padp.send(self.txid, data)


class Database:
    def __init__(self, kind, version, records=(), attributes=0):
        self.kind, self.version, self.attributes = kind, version, attributes
        self.records = [[0x5A0001 + i, 0, 0, data] for i, data in enumerate(records)]   # id, attributes, ...
        self.next_id = 0x5A0100

    def contents(self):
        return [record[3] for record in self.records]


class Palm:
    """Databases and preferences in memory. The checks of the arguments are those of the DLP server in the
    ROM of the i705."""

    def __init__(self, name='@@Business', keys=None, version=0x0400):
        self.prefs = {0x01: struct.pack('>H', 4) + bytes(178), 0x23: name.encode() + b'\0',
                      0x24: b'user1\0', 0x25: b'wordofuser1\0', 0x28: b'mail.mobitex.local\0',
                      0x29: b'box1@mobitex.local\0'}
        self.databases = {MESSAGES: Database('Dat5', version)}
        if keys is not None:
            self.databases[KEYS] = Database('Dat9', version, keys)
        self.man, self.serial = 0x01B001, b'SIMULATED001'
        self.in_use = ()             # databases that a program on the Palm has open
        self.fail = {}               # DLP command: error
        self.log, self.cut_after, self.end_reason = [], None, None
        self.open_name, self.created = None, False

    def state(self):
        databases = {name: (db.kind, db.version, db.attributes, db.contents())
                     for name, db in self.databases.items()}
        return dict(self.prefs), databases

    def serve(self, fd, link):
        """One HotSync; the cable is pulled after cut_after requests"""
        try:
            link = link(Wire(fd))
            while self.end_reason is None and self.cut_after != 0:
                link.send(self.answer(link.receive()))
                if self.cut_after:
                    self.cut_after -= 1
        except OSError:
            pass
        finally:
            if self.open_name and self.created:
                del self.databases[self.open_name]
            self.open_name = None
            if self.cut_after == 0:
                os.close(fd)

    def answer(self, request):
        command, count = request[:2]
        if command == PROCESS_RPC:
            return self.rpc(request)
        self.log.append(command)
        data = b''
        if count:
            data = request[4:]                          # after id 20h and the size, both one byte
            assert (count, request[2], request[3]) == (1, 0x20, len(data))
        try:
            check(command not in self.fail, self.fail.get(command))
            result = getattr(self, 'dlp_%02x' % command)(data)
        except PalmError as error:
            return bytes([command | 0x80, 0]) + struct.pack('>H', error.args[0])
        if result is None:
            return bytes([command | 0x80, 0, 0, 0])
        return bytes([command | 0x80, 1, 0, 0, 0xA0, 0]) + struct.pack('>H', len(result)) + result

    def rpc(self, request):
        trap, count = struct.unpack('>H', request[4:6])[0], struct.unpack('>H', request[14:16])[0]
        at, args = 16, []
        for _ in range(count):
            size = request[at + 1]
            args.insert(0, [request[at], request[at + 2:at + 2 + size]])
            at += 2 + ((size + 1) & ~1)
        error = 0
        if trap == NVPREF_GET:
            assert args[0][1] == b'rdio' and args[1][1] == b'\0\x03'
            record = bytes.fromhex('000000200000002f') + struct.pack('>I', self.man) + bytes(6)
            args[2][1], args[3][1] = record, struct.pack('>H', len(record))
        elif trap == GET_ROM_TOKEN:
            args[2][1], args[3][1] = bytes(4), struct.pack('>H', len(self.serial))
        elif trap == MEM_MOVE:
            args[0][1] = self.serial
        else:
            raise AssertionError('trap %04x' % trap)
        out = struct.pack('>BBHHHIIH', 0xAD, 1, 0, 0, 0, error, 0, count)
        for by_pointer, value in reversed(args):
            out += bytes([by_pointer, len(value)]) + value + bytes(len(value) & 1)
        return out

    def database(self, handle):
        check(self.open_name, NONE_OPEN)
        check(handle == 1)
        return self.databases[self.open_name]

    def dlp_12(self, _data):                             # ReadSysInfo
        return struct.pack('>I', 0x04103000)

    def dlp_2e(self, _data):                             # OpenConduit
        return None

    def dlp_2f(self, data):                              # EndOfSync
        self.end_reason, = struct.unpack('>H', data)

    def dlp_17(self, data):                              # OpenDB
        check(not self.open_name, 8)
        card, mode, name = name_after('>BB', data)
        check(card == 0 and mode & 0xC0)
        check(name in self.databases, NOT_FOUND)
        check(name not in self.in_use, CANNOT_OPEN)
        self.open_name, self.created = name, False
        return b'\x01'

    def dlp_18(self, data):                              # CreateDB
        check(not self.open_name, 8)
        creator, kind, card, flags, version, name = name_after('>4s4sBxHH', data)
        check(card == 0)
        check(name not in self.databases, 9)
        assert creator == b'asc3'
        self.databases[name] = Database(kind.decode(), version, attributes=flags)
        self.open_name, self.created = name, True
        return b'\x01'

    def dlp_19(self, data):                              # CloseDB
        self.database(data[0])
        self.open_name = None

    def dlp_1a(self, data):                              # DeleteDB
        card, name = name_after('>Bx', data)
        check(card == 0)
        check(name in self.databases, NOT_FOUND)
        check(name not in self.in_use and name != self.open_name, DATABASE_OPEN)
        del self.databases[name]

    def dlp_2b(self, data):                              # ReadOpenDBInfo
        return struct.pack('>H', len(self.database(data[0]).records))

    def dlp_31(self, data):                              # ReadRecordIDList
        handle, start, most = fields('>BxHH', data)
        records = self.database(handle).records
        check(start < len(records), NOT_FOUND)
        ids = [record[0] for record in records[start:start + most]]
        return struct.pack('>H%dI' % len(ids), len(ids), *ids)

    def dlp_20(self, data):                              # ReadRecord by id
        handle, record_id, offset, most = fields('>BxIHH', data)
        for index, (number, attributes, category, content) in enumerate(self.database(handle).records):
            if number == record_id:
                part = content[offset:] if most == ALL_BYTES else content[offset:offset + most]
                return struct.pack('>IHHBB', number, index, len(content), attributes, category) + part
        raise PalmError(NOT_FOUND)

    def dlp_21(self, data):                              # WriteRecord
        handle, flags, record_id, attributes, category = fields('>BBIBB', data[:8])
        database = self.database(handle)
        check(category < CATEGORIES)
        assert (flags, record_id) == (0x80, 0)
        database.next_id += 1
        database.records.append([database.next_id, attributes & 0xD0, category, data[8:]])
        return struct.pack('>I', database.next_id)

    def dlp_22(self, data):                              # DeleteRecord
        handle, flags, record_id = fields('>BBI', data)
        assert flags == 0
        records = self.database(handle).records
        found = [record for record in records if record[0] == record_id]
        check(found, NOT_FOUND)
        records.remove(found[0])

    def dlp_34(self, data):                              # ReadAppPreference
        creator, pref, most, flags = fields('>4sHHBx', data)
        check(creator == b'asc3' and flags & 0x80 and pref in self.prefs, NOT_FOUND)
        value = self.prefs[pref]
        return struct.pack('>HHH', 0x0400, len(value), min(len(value), most)) + value[:most]

    def dlp_35(self, data):                              # WriteAppPreference
        creator, pref, version, size, flags = fields('>4sHHHBx', data[:12])
        check(size == len(data) - 12)
        assert creator == b'asc3' and flags & 0x80 and version == self.databases[MESSAGES].version
        if size:
            self.prefs[pref] = data[12:]
        else:
            self.prefs.pop(pref, None)

    def dlp_39(self, data):                              # FindDB by name
        _, name = name_after('>Bx', data)
        check(name in self.databases, NOT_FOUND)
        database, name = self.databases[name], name.encode('latin-1') + b'\0'
        return bytes(10) + struct.pack('>BBH4s4sH', 44 + len(name), 0, database.attributes,
                                       database.kind.encode(), b'asc3', database.version) + bytes(30) + name


class BusinessTest(unittest.TestCase):
    link = NetSyncLink

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = folder.name

    def run_tool(self, palm, *words):
        """The exit code and the output of one HotSync"""
        palm.end_reason, palm.log = None, []
        master, slave = pty.openpty()
        tty.setraw(slave)
        with subprocess.Popen([sys.executable, TOOL, '-p', os.ttyname(slave), *words], cwd=self.folder,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as process:
            first = process.stdout.readline()              # the port is open and set by now
            os.close(slave)
            if not first.startswith('Press'):
                os.close(master)
                return process.wait(RUN_TIMEOUT_S), first + process.stdout.read()
            thread = threading.Thread(target=palm.serve, args=(master, self.link))
            thread.start()
            try:
                output = process.communicate(timeout=RUN_TIMEOUT_S)[0]
            finally:
                process.kill()
                thread.join(RUN_TIMEOUT_S)
                if palm.cut_after != 0:
                    os.close(master)
        self.assertNotIn('Traceback', output)
        return process.returncode, first + output

    def business(self, palm, *words, code=0):
        result, output = self.run_tool(palm, 'business', *words)
        self.assertEqual(result, code, output)
        return output

    def key_file(self, name=KEY_FILE):
        with open(os.path.join(self.folder, name)) as file:
            return json.load(file)

    def saved(self):
        return sorted(glob.glob(os.path.join(self.folder, 'business-saved-*.json')))

    def put_key_file(self, key):
        with open(os.path.join(self.folder, KEY_FILE), 'w') as file:
            json.dump({'man': '01B001', 'key': base64.b64encode(key).decode(), 'created': 1}, file)

    def check_last_key(self, palm):
        """The last record on the Palm is the key of the key file, in the form of 45 bytes"""
        record = palm.databases[KEYS].contents()[-1]
        self.assertEqual(len(record), 45)
        self.assertEqual(record, b'\x01' + self.key_file()['key'].encode())


class SetTest(BusinessTest):
    def test_first_set(self):
        palm = Palm()
        before = time.time()
        output = self.business(palm, 'set', 'user1@example.com')
        self.assertEqual((palm.prefs[0x23], palm.prefs[0x1E]), (b'Business\0', b'user1@example.com\0'))
        keys = palm.databases[KEYS]
        self.assertEqual((keys.kind, keys.version, keys.attributes), ('Dat9', 0x0400, 0))
        self.assertEqual([record[1:3] for record in keys.records], [[0, 0]])
        self.check_last_key(palm)
        content = self.key_file()
        self.assertEqual({name: content[name] for name in ('man', 'mailbox', 'address', 'name')},
                         {'man': '01B001', 'mailbox': 'box1@mobitex.local', 'address': 'user1@example.com',
                          'name': 'Business'})
        self.assertGreaterEqual(content['created'], int(before))
        self.assertNotIn(content['key'], output)
        self.assertNotIn('wordofuser1', output)
        for line in ('user name: user1', 'password: set', 'gateway: mail.mobitex.local'):
            self.assertIn(line, output)

    def test_no_login_on_the_palm(self):
        palm = Palm()
        palm.prefs[0x25] = b'\0'
        for pref in (0x24, 0x28, 0x29):
            del palm.prefs[pref]
        output = self.business(palm, 'set')
        for name in ('hidden mailbox', 'user name', 'password', 'gateway'):
            self.assertIn(name + ': none', output)
        self.assertEqual(self.key_file()['mailbox'], '')

    def test_deleted_account_is_set_up_again(self):
        palm = Palm('@@deleted')
        self.business(palm, 'set')
        self.assertEqual(palm.prefs[0x23], b'Business\0')

    def test_files_and_end(self):
        palm = Palm()
        self.business(palm, 'set')
        self.assertEqual(palm.end_reason, 0)
        for name in [KEY_FILE, *self.saved()]:
            self.assertEqual(os.stat(os.path.join(self.folder, name)).st_mode & 0o777, 0o600)

    def test_second_set_writes_nothing(self):
        palm = Palm()
        self.business(palm, 'set', 'user1@example.com')
        state, content = palm.state(), self.key_file()
        self.assertIn('the key stays', self.business(palm, 'set'))
        self.assertFalse({0x18, 0x1A, 0x21, 0x22, 0x35} & set(palm.log))
        self.assertEqual((palm.state(), self.key_file()), (state, content))
        self.assertEqual(len(self.saved()), 1)

    def test_key_of_the_palm_is_kept(self):
        palm = Palm(keys=[KEY_RECORD])
        self.business(palm, 'set')
        self.assertEqual(palm.databases[KEYS].contents(), [KEY_RECORD])
        self.assertEqual(base64.b64decode(self.key_file()['key']), KEY)

    def test_key_as_32_plain_bytes(self):
        palm = Palm(keys=[b'\x02' + KEY])
        self.business(palm, 'set')
        self.assertEqual(base64.b64decode(self.key_file()['key']), KEY)

    def test_damaged_or_empty_key_database(self):
        for keys in ([], [b'\x01AAEC'], [KEY_RECORD, b'\x01!']):
            with self.subTest(keys):
                palm = Palm(keys=keys)
                self.business(palm, 'set')
                self.assertEqual(palm.databases[KEYS].contents()[:-1], keys)
                self.check_last_key(palm)
                os.remove(os.path.join(self.folder, KEY_FILE))
                os.remove(self.saved()[0])

    def test_key_file_of_another_key(self):
        palm = Palm(keys=[KEY_RECORD])
        self.put_key_file(KEY[::-1])
        state = palm.state()
        self.assertIn('nothing is changed', self.business(palm, 'set', code=1))
        self.assertEqual(palm.state(), state)
        self.assertEqual(base64.b64decode(self.key_file()['key']), KEY[::-1])

    def test_name_given_by_the_user_stays(self):
        palm = Palm('Work', keys=[KEY_RECORD])
        self.business(palm, 'set')
        self.assertEqual(palm.prefs[0x23], b'Work\0')

    def test_version_of_the_other_client(self):
        palm = Palm(version=0x0420)
        self.business(palm, 'set')
        self.assertEqual(palm.databases[KEYS].version, 0x0420)

    def test_key_file_option(self):
        self.business(Palm(), 'set', '--key-file', 'other.json')
        self.assertEqual(self.key_file('other.json')['man'], '01B001')


class OtherCommandsTest(BusinessTest):
    def test_new_key_leaves_two_old_ones(self):
        records = [b'\x02' + bytes([i]) * 32 for i in range(5)]
        for count in range(1, 6):
            with self.subTest(count):
                palm = Palm('Business', keys=records[:count])
                self.assertIn('no longer read', self.business(palm, 'new-key'))
                self.assertEqual(palm.databases[KEYS].contents()[:-1], records[:count][-2:])
                self.check_last_key(palm)
                os.remove(self.saved()[0])

    def test_new_key_needs_an_account(self):
        palm = Palm()
        self.assertIn('business set', self.business(palm, 'new-key', code=1))
        self.assertNotIn(KEYS, palm.databases)

    def test_show(self):
        palm = Palm('Business', keys=[KEY_RECORD])
        state = palm.state()
        output = self.business(palm, 'show')
        self.assertIn('there is no key file', output)
        self.assertIn('password: set', output)
        for secret in ('wordofuser1', KEY_RECORD[1:].decode(), KEY.hex()):
            self.assertNotIn(secret, output)
        self.put_key_file(KEY)
        self.assertIn('the same as in the key file', self.business(palm, 'show'))
        self.put_key_file(KEY[::-1])
        self.assertIn('NOT the one', self.business(palm, 'show'))
        self.assertEqual(palm.state(), state)

    def test_remove(self):
        palm = Palm('Business', keys=[KEY_RECORD])
        self.assertIn('--yes', self.run_tool(palm, 'business', 'remove')[1])
        self.assertIn(KEYS, palm.databases)
        self.business(palm, 'remove', '--yes')
        self.assertNotIn(KEYS, palm.databases)
        self.assertEqual(palm.prefs[0x23], b'@@Business\0')

    def test_restore(self):
        for keys, words in ((None, ('set', 'user1@example.com')), ([KEY_RECORD] * 4, ('new-key',)),
                            ([KEY_RECORD], ('remove', '--yes'))):
            with self.subTest(words):
                palm = Palm('Business' if keys else '@@Business', keys=keys)
                self.put_key_file(KEY)
                state, content = palm.state(), self.key_file()
                self.business(palm, *words)
                self.assertNotEqual(palm.state(), state)
                saved = self.saved()[0]
                code, output = self.run_tool(palm, 'restore', saved)
                self.assertEqual((code, palm.state(), self.key_file()), (0, state, content), output)
                os.remove(saved)

    def test_restore_of_another_unit(self):
        palm = Palm()
        self.business(palm, 'set')
        state, palm.serial = palm.state(), b'SIMULATED002'
        self.assertEqual(self.run_tool(palm, 'restore', self.saved()[0])[0], 1)
        self.assertEqual(palm.state(), state)


class ErrorTest(BusinessTest):
    def refused(self, palm, text, *words):
        state = palm.state()
        self.assertIn(text, self.business(palm, *(words or ('set',)), code=1))
        self.assertEqual(palm.state(), state)
        self.assertEqual(palm.end_reason, 3)
        self.assertFalse(os.path.exists(os.path.join(self.folder, KEY_FILE)))

    def test_multimail_never_started(self):
        palm = Palm()
        del palm.databases[MESSAGES]
        self.refused(palm, 'start MultiMail')
        palm = Palm()
        del palm.prefs[0x01]
        self.refused(palm, 'start MultiMail')

    def test_other_account_or_edition(self):
        palm = Palm()
        palm.prefs[0x01] = bytes(180)
        self.refused(palm, 'not the Business account')
        self.refused(Palm(version=0x0300), 'unknown version')
        palm = Palm()
        palm.databases['MMPROIII Messages'] = Database('Dat5', 0x0400)
        self.refused(palm, 'another edition')

    def test_not_activated(self):
        palm = Palm()
        palm.man = 0x20
        self.refused(palm, 'activate')

    def test_key_database_open_on_the_palm(self):
        palm = Palm('Business', keys=[KEY_RECORD])
        palm.in_use = (KEYS,)
        for words in (('set',), ('new-key',), ('remove', '--yes')):
            self.refused(palm, 'cannot be opened', *words)

    def test_database_opened_before_the_delete(self):
        palm = Palm('Business', keys=[KEY_RECORD])
        palm.fail = {0x1A: DATABASE_OPEN}
        self.refused(palm, 'open on the Palm', 'remove', '--yes')

    def test_no_memory_for_the_key(self):
        palm = Palm()
        palm.fail = {0x21: NO_SPACE}
        self.assertIn('not enough memory', self.business(palm, 'set', code=1))
        self.assertNotIn(KEYS, palm.databases)
        self.assertFalse(os.path.exists(os.path.join(self.folder, KEY_FILE)))

    def test_cable_pulled_at_each_step(self):
        """The key file never holds a key that the Palm does not have, and the command can be repeated"""
        for name, keys, words in (('@@Business', None, ('set', 'user1@example.com')),
                                  ('Business', [KEY_RECORD] * 4, ('new-key',))):
            for step in range(1, 100):
                palm = Palm(name, keys=keys)
                palm.cut_after = step
                state = palm.state()
                code, output = self.run_tool(palm, 'business', *words)
                palm.cut_after = None
                if code == 0:
                    break
                if os.path.exists(os.path.join(self.folder, KEY_FILE)):
                    self.check_last_key(palm)
                if palm.state() != state:
                    self.check_restore(palm, state)
                self.clear_folder()
                self.business(palm, *words)
                self.check_last_key(palm)
                self.clear_folder()
            self.assertGreater(step, 20, output)
            self.assertEqual(palm.end_reason, 0)
            self.clear_folder()

    def clear_folder(self):
        for name in os.listdir(self.folder):
            os.remove(os.path.join(self.folder, name))

    def check_restore(self, palm, state):
        saved = self.saved()[0]
        self.assertEqual(self.run_tool(palm, 'restore', saved)[0], 0)
        self.assertEqual(palm.state(), state)

    def test_arguments(self):
        for words in ((), ('other',), ('set', 'user1'), ('set', 'user1@example.com', 'more'),
                      ('show', 'more')):
            code, output = self.run_tool(Palm(), 'business', *words)
            self.assertEqual(code, 2)
            self.assertTrue(re.search('business (show|set)', output), output)


class SerialTest(BusinessTest):
    link = SerialLink

    def test_all(self):
        palm = Palm()
        self.business(palm, 'set', 'user1@example.com')
        self.check_last_key(palm)
        for _ in range(3):
            os.remove(self.saved()[0])
            self.business(palm, 'new-key')
            self.check_last_key(palm)
        os.remove(self.saved()[0])
        self.assertEqual(len(palm.databases[KEYS].records), 3)
        self.assertIn('the same as in the key file', self.business(palm, 'show'))
        self.business(palm, 'remove', '--yes')
        self.assertNotIn(KEYS, palm.databases)


if __name__ == '__main__':
    unittest.main()
