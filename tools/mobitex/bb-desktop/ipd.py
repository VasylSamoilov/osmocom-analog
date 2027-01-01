"""Backup files in the IPD format of the BlackBerry desktop software.

The file is a line of text, the format version, the number of databases (big-endian), a zero byte, the
names, each with its length and a closing zero byte, and the records. All other numbers are
little-endian. A record is the number of its database, its length, format version, handle, unique
number and fields.
"""
import struct

from databases import Record, build_fields, parse_fields

MAGIC = b'Inter@ctive Pager Backup/Restore File\n'
FORMAT_VERSION = 2
RECORD_HEAD = '<BHI'  # format version, handle, unique number; counted in the length
RECORD_HEAD_SIZE = struct.calcsize(RECORD_HEAD)


class IpdError(Exception):
    """The file is not a complete IPD file."""


def write_ipd(stream, databases):
    """databases is a list of (name, records)."""
    stream.write(MAGIC + bytes([FORMAT_VERSION]) + struct.pack('>HB', len(databases), 0))
    for name, _ in databases:
        text = name.encode('latin-1') + b'\0'
        stream.write(struct.pack('<H', len(text)) + text)
    for number, (_, records) in enumerate(databases):
        for record in records:
            data = struct.pack(RECORD_HEAD, record.version, record.handle, record.uid)
            data += build_fields(record.fields)
            stream.write(struct.pack('<HI', number, len(data)) + data)


def read_ipd(data):
    """Return a list of (name, records)."""
    if not data.startswith(MAGIC):
        raise IpdError('this is not an IPD file')
    try:
        return _read(data, len(MAGIC))
    except (struct.error, IndexError, ValueError) as error:
        raise IpdError(f'the IPD file is damaged: {error}') from error


def _read(data, at):
    version, count = struct.unpack_from('>BH', data, at)
    if version != FORMAT_VERSION:
        raise IpdError(f'IPD format version {version} is not known')
    at += 4
    databases = []
    for _ in range(count):
        length = struct.unpack_from('<H', data, at)[0]
        databases.append((data[at + 2:at + 2 + length].split(b'\0')[0].decode('latin-1'), []))
        at += 2 + length
    while at < len(data):
        number, length = struct.unpack_from('<HI', data, at)
        body = data[at + 6:at + 6 + length]
        if len(body) != length:
            raise ValueError('the last record is cut off')
        version, handle, uid = struct.unpack_from(RECORD_HEAD, body)
        record = Record(version, handle, uid, False, parse_fields(body[RECORD_HEAD_SIZE:]))
        databases[number][1].append(record)
        at += 6 + length
    return databases
