"""The database service of the handheld: list, read and change databases, and the clock.

A request starts with a letter; numbers are little-endian. A record travels as its format version,
its handle (position in the handheld's file system), its unique number, a flag that is set when it was
changed since the last synchronisation, and its fields. A field is its size, its type and its data.
"""
import contextlib
import datetime
import struct
from dataclasses import dataclass, field

from desktop_link import STATUS_NO_RECORD, DesktopError

SERVICE = 'Database Access'
NO_FIELD = 0xFFFF  # size that ends the fields; the rest of the record is padding
CHANGE_BEGIN = 0
CHANGE_END = 1
TIME_FORMAT = '<6BHBx'  # second, minute, hour, day, month, weekday (Sunday = 0), year, zone
KEEP_ZONE = 0xFFFF
DAYS_IN_WEEK = 7


@dataclass
class Database:
    """One entry of the list of databases."""
    number: int
    version: int
    size: int
    count: int
    name: str


@dataclass
class Record:
    """One record; fields is a list of (type, data)."""
    version: int = 0
    handle: int = 0
    uid: int = 0
    changed: bool = False
    fields: list = field(default_factory=list)


def parse_fields(data):
    fields, at = [], 0
    while at + 3 <= len(data):
        size, kind = struct.unpack_from('<HB', data, at)
        if size == NO_FIELD:
            break
        if at + 3 + size > len(data):
            raise ValueError('a field is longer than its record')
        fields.append((kind, data[at + 3:at + 3 + size]))
        at += 3 + size
    return fields


def build_fields(fields):
    return b''.join(struct.pack('<HB', len(data), kind) + data for kind, data in fields)


def _check(reply, letter):
    if len(reply) != 1 or reply[0][:1] != letter:
        raise DesktopError(f'unexpected answer to request {letter.decode()}')
    return reply[0]


class Databases:
    """The databases of a connected handheld."""

    def __init__(self, link):
        self.link = link

    def _ask(self, letter, data=b''):
        return self.link.request(SERVICE, letter + data)

    def list(self):
        data = _check(self._ask(b'L'), b'L')
        count, at, found = struct.unpack_from('<H', data, 1)[0], 3, []
        for _ in range(count):
            number, version, size, records, length = struct.unpack_from('<HBIIH', data, at)
            at += 13
            name = data[at:at + length].split(b'\0')[0].decode('latin-1')
            found.append(Database(number, version, size, records, name))
            at += length
        return found

    def find(self, name):
        for database in self.list():
            if database.name.lower() == name.lower():
                return database
        raise DesktopError(f'the handheld has no database "{name}"')

    def read(self, database):
        """All records of a database."""
        records = []
        for reply in self._ask(b'B', struct.pack('<H', database.number)):
            if reply[:1] != b'D':
                raise DesktopError('unexpected answer in place of a record')
            try:
                version, handle, uid, changed = struct.unpack_from('<BHIB', reply, 1)
                fields = parse_fields(reply[9:])
            except (struct.error, ValueError) as error:
                raise DesktopError(f'a record in "{database.name}" is damaged: {error}') from error
            records.append(Record(version, handle, uid, bool(changed), fields))
        return records

    def add(self, database, record):
        """Add a record; with uid 0 the handheld gives it a new unique number."""
        head = struct.pack('<HBIB', database.number, record.version, record.uid, record.changed)
        self._ask(b'A', head + build_fields(record.fields))

    def delete(self, database, handle):
        try:
            self._ask(b'R', struct.pack('<HH', database.number, handle))
        except DesktopError as error:
            if error.status != STATUS_NO_RECORD:
                raise

    def clear(self, database):
        """Delete all records of a database."""
        self._ask(b'C', struct.pack('<H', database.number))

    @contextlib.contextmanager
    def changes(self):
        """The applications of the handheld leave its databases alone until the end of the block."""
        self._ask(b'K', struct.pack('<H', CHANGE_BEGIN))
        try:
            yield
        finally:
            self._ask(b'K', struct.pack('<H', CHANGE_END))

    def free_space(self):
        """Free bytes in the file system and in the RAM."""
        return struct.unpack_from('<II', _check(self._ask(b'M'), b'M'), 1)

    def clock(self):
        """Date and time of the handheld, without a time zone."""
        data = _check(self._ask(b'H'), b'T')
        second, minute, hour, day, month, _, year, _ = struct.unpack_from(TIME_FORMAT, data, 1)
        return datetime.datetime(year, month, day, hour, minute, second)

    def set_clock(self, when, summer_time, zone=None):
        """Set the clock to local time; zone is a time zone number, None keeps the present one."""
        weekday = when.isoweekday() % DAYS_IN_WEEK
        data = struct.pack(TIME_FORMAT, when.second, when.minute, when.hour, when.day, when.month,
                           weekday, when.year, 0)
        self._ask(b'Y', data + struct.pack('<BH', summer_time, KEEP_ZONE if zone is None else zone))
