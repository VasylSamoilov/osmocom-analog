"""A simulated handheld software for the tests: login, databases and clock of the desktop link."""
import datetime
import os
import struct
import threading
import tty

from databases import Record, build_fields, parse_fields
from desktop_link import (ACK, CHALLENGE_SIZE, FLAG_MORE, FLAG_STATUS, LOGIN, MAX_DATA, SESSION, START,
                          STATUS_NO_RECORD, STATUS_OK, STATUS_WRONG_PASSWORD, WAKE, make_frame, make_status)

WAKE_ANSWER = bytes.fromhex('d9aefbc1d9aefbce')
END_SIZE = 3
ATTEMPTS = 10
NO_SUCH_DATABASE = 6
UNKNOWN_COMMAND = 5
HOUR = datetime.timedelta(hours=1)


class MockDesktop(threading.Thread):
    """The handheld end of a pseudo terminal; the host opens self.device.

    databases is a dictionary of record lists by name. summer tells if the clock is in summer time.
    """

    def __init__(self, databases=None, password=None, summer=False):
        super().__init__(daemon=True)
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.device = os.ttyname(self.slave)
        names = ('Memos', 'Address Book', 'AutoText', 'Calendar')
        self.databases = databases if databases is not None else {name: [] for name in names}
        self.password = password
        self.attempts = ATTEMPTS
        self.summer = summer
        self.now = datetime.datetime(2002, 3, 4, 9, 0)
        self.letters = ''  # requests so far
        self.broken_frames = 0  # number of next answers that are sent with a wrong checksum
        self.next_uid = 1
        self.channel = SESSION
        self.handlers = {
            b'L': self.list, b'B': self.read, b'A': self.add, b'R': self.delete, b'C': self.clear,
            b'K': self.change, b'M': self.space, b'H': self.clock, b'Y': self.set_clock,
        }

    def _get(self, count):
        data = b''
        while len(data) < count:
            data += os.read(self.master, count - len(data))
        return data

    def _wait_for(self, pattern):
        seen = b''
        while seen != pattern:
            seen = (seen + self._get(1))[-len(pattern):]

    def run(self):
        self._wait_for(WAKE)
        os.write(self.master, WAKE_ANSWER)
        while True:
            channel, data = self._message()
            if channel == SESSION:
                self._session(data)
            else:
                self._request(data)

    def _message(self):
        message = b''
        while True:
            self._wait_for(START)
            flags = self._get(1)[0]
            if flags == FLAG_STATUS:
                self._get(2 + END_SIZE)
                continue
            channel, size = struct.unpack('>BH', self._get(3))
            message += self._get(size)
            self._get(2 + END_SIZE)
            os.write(self.master, ACK)
            if not flags & FLAG_MORE:
                return channel, message

    def _send(self, data):
        for at in range(0, len(data), MAX_DATA):
            frame = make_frame(self.channel, data[at:at + MAX_DATA], at + MAX_DATA < len(data))
            if self.broken_frames:
                self.broken_frames -= 1
                broken = bytearray(frame)
                broken[-END_SIZE - 1] ^= 1
                os.write(self.master, broken)
                self._get(1)
            os.write(self.master, frame)
            self._get(1)

    def _status(self, status):
        os.write(self.master, make_status(status))

    def _session(self, data):
        self.channel = SESSION
        if data == bytes([LOGIN]):
            answer = bytes.fromhex('0002050201') + struct.pack('>IIH', 1, 115200, MAX_DATA)
            locked = self.password is not None
            answer += bytes([locked])
            if locked:
                answer += bytes(CHALLENGE_SIZE) + bytes([self.attempts, 0])
            self._send(answer)
            self._status(STATUS_OK)
        elif self.password is not None and data[6:] != self.password.encode() + b'\0':
            self.attempts -= 1
            end = make_status(STATUS_WRONG_PASSWORD)
            os.write(self.master, end[:-END_SIZE] + bytes([self.attempts]) + end[-END_SIZE:])
        else:
            self._send(b'\x0f\x01Database Access\x0c\x02Service Book')
            self._status(STATUS_OK)

    def _request(self, data):
        self.channel = 1
        letter = data[:1]
        self.letters += letter.decode('latin-1')
        handler = self.handlers.get(letter)
        self._status(handler(data[1:]) or STATUS_OK if handler else UNKNOWN_COMMAND)

    def _records(self, data):
        number = struct.unpack_from('<H', data)[0]
        names = list(self.databases)
        return self.databases[names[number - 1]] if 1 <= number <= len(names) else None

    def list(self, _):
        answer = b'L' + struct.pack('<H', len(self.databases))
        for number, (name, records) in enumerate(self.databases.items(), 1):
            size = sum(len(build_fields(record.fields)) for record in records)
            answer += struct.pack('<HBIIH', number, 0, size, len(records), len(name) + 1)
            answer += name.encode() + b'\0'
        self._send(answer)

    def read(self, data):
        records = self._records(data)
        if records is None:
            return NO_SUCH_DATABASE
        for handle, record in enumerate(records, 1):
            head = b'D' + struct.pack('<BHIB', record.version, handle, record.uid, record.changed)
            self._send(head + build_fields(record.fields))
        return STATUS_OK

    def add(self, data):
        _, version, uid, changed = struct.unpack_from('<HBIB', data)
        records = self._records(data)
        if records is None:
            return NO_SUCH_DATABASE
        if not uid:
            uid, self.next_uid = self.next_uid, self.next_uid + 1
        records.append(Record(version, 0, uid, bool(changed), parse_fields(data[8:])))
        return STATUS_OK

    def delete(self, data):
        records, handle = self._records(data), struct.unpack_from('<H', data, 2)[0]
        if not 1 <= handle <= len(records):
            return STATUS_NO_RECORD
        del records[handle - 1]
        return STATUS_OK

    def clear(self, data):
        self._records(data).clear()

    def change(self, data):
        self.letters += str(data[0])

    def space(self, _):
        self._send(b'M' + struct.pack('<II', 1000, 2000))

    def clock(self, _):
        now = self.now
        self._send(b'T' + struct.pack('<6BHBx', now.second, now.minute, now.hour, now.day, now.month,
                                      now.isoweekday() % 7, now.year, 0))

    def set_clock(self, data):
        """Like the handheld: a flag that does not fit the rule for summer time moves the clock."""
        second, minute, hour, day, month, _, year, _ = struct.unpack_from('<6BHBx', data)
        self.now = datetime.datetime(year, month, day, hour, minute, second)
        flag = bool(data[10])
        if flag != self.summer:
            self.now += HOUR if self.summer else -HOUR
