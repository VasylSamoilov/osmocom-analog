"""What is in the flash of the handheld: the file system, the operating system and the applications.

The flash ends at 0x4000000. It starts with the file system; the applications fill the rest downwards
from 0x3FF0000, in groups that start at a border of 64 KiB. The last 64 KiB hold the allocation log,
which tells where the file system ends, the jump table of the applications and the boot code.
"""
import struct
from dataclasses import dataclass, field
from functools import cached_property

from checksums import crc32_raw
from dll import BY_ORDINAL, IMPORT_ENTRY, Exports
from loader import LoaderError

FLASH_END = 0x4000000
SECTOR = 0x10000
SMALL_SECTOR = 0x2000
APPS_END = 0x3FF0000
TABLE_START = 0x3FF6000  # release word, then the jump table of the applications
TABLE_SIZE = 0x4000
LOG_BLOCK = 0x3FF4000  # the 8 KiB with the allocation log; the only part outside the file area in a dump
LOG_START = 0x3FF4010
LOG_ENTRIES = 16
LOG_ENTRY = struct.Struct('<12I')
LOG_MAGIC = 0xF50AA05F
LOG_CRC_SIZE = 40
LOG_STATE_MASK = 3
LOG_VALID = 2

HEADER = struct.Struct('<18I')
INFO_SIZE = 36  # block in front of the header; the version stands at offset 8, lowest part first
VERSION_OFFSET = 8
NONE = 0xFFFFFFFF
NEXT_WORD = 0  # address of the next header in the group
BASE_WORD = 6  # address of the application
ENTRY_WORD = 16  # address of its start block, 0 when the application is erased
OWN_WORD = 17  # address of the header itself
ERASED_GROUP = 1  # address of the application in the header of an erased group
ERASED_HEADER = (NONE, 0, 0, 0, 0, 0, ERASED_GROUP, *[0] * 10)  # without its own address
EXPORT_NAME_OFFSET = 12
NAME_SIZE = 64

# Flash type: sectors of 64 KiB (8 sectors of 8 KiB follow), sectors of the file system without a log entry.
# A 957 with boot code 1.0.13.0 answers 0x4F, its size in units of 64 KiB.
FLASH_TYPES = {0x4F: (78, 50), 0x5056: (78, 50), 0x3008: (46, 30), 0x8890: (31, 16), 0x8892: (15, 5),
               0x8894: (7, 2), 0x8896: (63, 40)}


@dataclass
class App:
    """One application as it stands in the flash."""
    header: int
    words: tuple
    read: object  # function that reads the flash
    name: str = ''
    version: str = ''
    libraries: list = field(default_factory=list)  # (name, address in the jump table, functions)
    table: int = 0  # address of its part of the jump table
    unmarked: bool = False  # an erased sector that lacks its header

    @property
    def imports(self):
        return [library[0] for library in self.libraries]

    @cached_property
    def exports(self):
        """The functions that it offers."""
        return Exports(self.read, self.words[11])

    @property
    def erased(self):
        return self.words[ENTRY_WORD] == 0 or self.base == ERASED_GROUP

    @property
    def base(self):
        return self.words[BASE_WORD]

    @property
    def size(self):
        """Bytes in the flash, 0 for the header of an erased sector."""
        return 0 if self.base == ERASED_GROUP else self.header + HEADER.size - self.base

    @property
    def ram(self):
        """Address and size of the RAM it uses; the operating system has its own in other words."""
        return (self.words[3], self.words[4]) if self.words[4] else (self.words[1], self.words[2])

    @property
    def table_size(self):
        """Bytes in the jump table, one address of four bytes for each imported function."""
        return self.words[15]


class Flash:
    """The layout of the flash of a connected handheld."""

    def __init__(self, loader):
        self.loader = loader
        if loader.flash_id not in FLASH_TYPES:
            raise LoaderError(f'unknown flash type 0x{loader.flash_id:04x}')
        sectors, file_sectors = FLASH_TYPES[loader.flash_id]
        self.size = (sectors + 1) * SECTOR
        self.base = FLASH_END - self.size
        self.files_end = self.base + file_sectors * SECTOR
        self.apps_start = self.files_end
        self.log_entry = None
        self._read_log()

    def _read_log(self):
        log = self.loader.read(LOG_START, LOG_ENTRIES * LOG_ENTRY.size)
        entry = find_log_entry(log)
        if entry:
            if entry[2] != self.base:
                raise LoaderError('the allocation log does not fit the flash type')
            self.log_entry = entry
            self.files_end, self.apps_start = entry[3:5]

    def file_sectors(self):
        return range(self.base, self.files_end, SECTOR)

    def groups(self):
        """The applications, one list for each group; the first group is the operating system.

        An erased sector between groups counts as a group of its own. An interrupted change can leave
        such a sector without its header; it is then in the list too, marked as unmarked.
        """
        groups, top = [], APPS_END
        while top > self.files_end:
            group = self._group(top)
            if not group:
                if not self.interrupted:
                    break
                header = top - HEADER.size
                group = [App(header, (*ERASED_HEADER, header), self.loader.read, unmarked=True)]
            groups.append(group)
            lowest = group[-1].base
            top = top - SECTOR if lowest == ERASED_GROUP else min(lowest, top - 1) // SECTOR * SECTOR
        while groups and groups[-1][0].unmarked:
            groups.pop()
        return groups

    def _group(self, top):
        """The applications of the group that ends at top; empty when there is none."""
        group, header = [], top - HEADER.size
        while self.files_end < header < top:
            words = HEADER.unpack(self.loader.read_block(header, HEADER.size))
            if words[OWN_WORD] != header:
                break
            group.append(self._app(header, words))
            if words[NEXT_WORD] in (0, NONE) or words[NEXT_WORD] >= header:
                break
            header = words[NEXT_WORD]
        return group

    def _app(self, header, words):
        app = App(header, words, self.loader.read)
        if app.erased:
            return app
        info = self.loader.read_block(header - INFO_SIZE, INFO_SIZE)
        parts = struct.unpack_from('<4H', info, VERSION_OFFSET)
        app.version = '.'.join(str(part) for part in reversed(parts))
        exports, size = words[11], words[12]
        if exports != NONE and size:
            app.name = self._string(struct.unpack('<I', self.loader.read_block(
                exports + EXPORT_NAME_OFFSET, 4))[0])
        if words[13] != NONE and words[14]:
            self._read_imports(app, words[13], words[14])
        return app

    def _string(self, address):
        size = min(NAME_SIZE, FLASH_END - address)
        return self.loader.read_block(address, size).split(b'\0')[0].decode('latin-1')

    def _read_imports(self, app, address, size):
        """The import table has one entry for each library: its name and its place in the jump table."""
        block = self.loader.read(address, size)

        def text(at):
            return block[at - address:].split(b'\0')[0].decode('latin-1')

        for at in range(0, size - IMPORT_ENTRY.size, IMPORT_ENTRY.size):
            lookup, _, _, name, table = IMPORT_ENTRY.unpack_from(block, at)
            if not name:
                break
            functions = []
            while value := struct.unpack_from('<I', block, lookup - address + 4 * len(functions))[0]:
                functions.append(value & 0xFFFF if value & BY_ORDINAL else text(value + 2))
            app.libraries.append((text(name), table, functions))
        app.table = min((table for _, table, _ in app.libraries), default=0)

    def release(self):
        """The release number of the loaded set; -1 when the last change was not finished."""
        return struct.unpack('<i', self.loader.read_block(TABLE_START, 4))[0]

    @cached_property
    def interrupted(self):
        """True when the last change of the applications was not finished."""
        return self.release() == -1


def find_log_entry(log):
    """The newest valid entry of the allocation log, or None."""
    found = None
    for number in range(LOG_ENTRIES):
        data = log[number * LOG_ENTRY.size:(number + 1) * LOG_ENTRY.size]
        words = LOG_ENTRY.unpack(data)
        if (words[0] == LOG_MAGIC and words[10] == crc32_raw(data[:LOG_CRC_SIZE])
                and words[11] & LOG_STATE_MASK == LOG_VALID
                and words[2] < words[3] <= words[4] < words[5] < FLASH_END):
            found = words
    return found
