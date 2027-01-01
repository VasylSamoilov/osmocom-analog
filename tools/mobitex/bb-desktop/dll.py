"""Reading an application for the handheld: a 32 bit Windows DLL (PE format) with fixed section names."""
import struct
from dataclasses import dataclass, field

MZ_HEADER_OFFSET = 0x3C
MACHINE_I386 = 0x14C
PE32 = 0x10B
SECTION = struct.Struct('<8s6I2HI')
DIRECTORIES_OFFSET = 96  # from the start of the optional header
IMAGE_BASE_OFFSET = 28
IMAGE_SIZE_OFFSET = 56
MAX_IMAGE = 0x1000000
EXPORTS, IMPORTS, RESOURCES, RELOCATIONS, IMPORT_TABLE = 0, 1, 2, 5, 12  # numbers of the directories
IMPORT_ENTRY = struct.Struct('<5I')
EXPORT_TABLE = struct.Struct('<2I2H7I')
BY_ORDINAL = 0x80000000
RELOCATE_DWORD = 3
BLOCK_HEAD = 8  # bytes in front of the entries of a relocation block: page address and length
RESOURCE_VERSION = 16
FIXED_INFO = b'\xbd\x04\xef\xfe'  # start of the fixed part of a version resource
SECTIONS = {'.text', '.rdata', '.data', '.version', '.rimdep', '.rsrc', '.reloc'}
NEEDED = {'.text', '.rdata', '.data', '.version', '.reloc'}


class DllError(Exception):
    """The file is not an application for the handheld."""


@dataclass
class Library:
    """One library that the application takes functions from."""
    entry: int  # address of the entry in the import directory
    name_at: int
    name: str
    lookup: int  # address of the list with names or numbers
    table: int  # address of its part of the import table
    functions: list = field(default_factory=list)  # names or numbers


class Dll:
    """All addresses are offsets from the start of the loaded DLL, as in the file."""

    def __init__(self, data):
        try:
            self._read_headers(data)
            self._read_relocations()
            self._read_imports()
            self._read_exports()
            self.version = self._read_version()
        except (struct.error, IndexError, ValueError) as error:
            raise DllError(f'damaged DLL: {error}') from error

    def _read_headers(self, data):
        pe = struct.unpack_from('<I', data, MZ_HEADER_OFFSET)[0]
        if data[:2] != b'MZ' or data[pe:pe + 4] != b'PE\0\0':
            raise DllError('this is not a DLL')
        machine, count = struct.unpack_from('<2H', data, pe + 4)
        optional_size = struct.unpack_from('<H', data, pe + 20)[0]
        optional = pe + 24
        if machine != MACHINE_I386 or struct.unpack_from('<H', data, optional)[0] != PE32:
            raise DllError('this is not a 32 bit x86 DLL')
        self.image_base = struct.unpack_from('<I', data, optional + IMAGE_BASE_OFFSET)[0]
        size = struct.unpack_from('<I', data, optional + IMAGE_SIZE_OFFSET)[0]
        if size > MAX_IMAGE:
            raise DllError('the DLL is too large')
        self.directories = list(struct.iter_unpack('<II', data[optional + DIRECTORIES_OFFSET:][:16 * 8]))
        self.image = bytearray(size)
        self.sections = {}
        for number in range(count):
            part = SECTION.unpack_from(data, optional + optional_size + number * SECTION.size)
            name = part[0].rstrip(b'\0').decode('latin-1')
            length, address, raw_size, raw = part[1:5]
            self.sections[name] = (address, length)
            self.image[address:address + min(length, raw_size)] = data[raw:raw + min(length, raw_size)]
        if len(self.image) != size:
            raise DllError('a section lies outside of the DLL')
        if not NEEDED <= self.sections.keys() <= SECTIONS:
            raise DllError('the sections are not those of an application for the handheld')

    def word(self, address):
        return struct.unpack_from('<I', self.image, address)[0]

    def text(self, address):
        return self.image[address:self.image.index(0, address)].decode('latin-1')

    def _read_relocations(self):
        """Lists of the addresses of pointers, one list for each block."""
        self.relocations = []
        at, size = self.directories[RELOCATIONS]
        end = at + size
        while at < end:
            page, length = struct.unpack_from('<2I', self.image, at)
            if length < BLOCK_HEAD:
                raise DllError('damaged relocation table')
            words = struct.unpack_from(f'<{(length - BLOCK_HEAD) // 2}H', self.image, at + BLOCK_HEAD)
            self.relocations.append((words, page))
            at += length

    def _read_imports(self):
        self.libraries = []
        at = self.directories[IMPORTS][0]
        self.imports_end = at
        while at:
            lookup, _, _, name, table = IMPORT_ENTRY.unpack_from(self.image, at)
            if not name:
                break
            if not lookup:
                raise DllError('the import directory has no list of names')
            library = Library(at, name, self.text(name), lookup, table)
            self._end_of_imports(name + len(library.name) + 1)
            self._read_functions(library)
            self.libraries.append(library)
            at += IMPORT_ENTRY.size

    def _end_of_imports(self, address):
        self.imports_end = max(self.imports_end, address)

    def _read_functions(self, library):
        at = library.lookup
        while self.word(at):
            value = self.word(at)
            if value & BY_ORDINAL:
                library.functions.append(value & 0xFFFF)
            else:
                name = self.text(value + 2)  # a hint of two bytes stands before the name
                library.functions.append(name)
                self._end_of_imports(value + 2 + len(name) + 1)
            at += 4

    def _read_exports(self):
        at = self.directories[EXPORTS][0]
        if not at:
            raise DllError('the DLL exports nothing')
        self.exports = EXPORT_TABLE.unpack_from(self.image, at)
        self.name = self.text(self.exports[4])

    def _read_version(self):
        """File version as four numbers, highest first."""
        at, size = self.directories[RESOURCES]
        found = self.image.find(FIXED_INFO, at, at + size) if at else -1
        if found < 0:
            return (0, 0, 0, 0)
        high, low = struct.unpack_from('<2I', self.image, found + 8)
        return (high >> 16, high & 0xFFFF, low >> 16, low & 0xFFFF)


class Exports:
    """The functions that an application or the operating system offers, as absolute addresses."""

    def __init__(self, read, address):
        """read(address, size) gives bytes at absolute addresses."""
        table = EXPORT_TABLE.unpack(read(address, EXPORT_TABLE.size))
        self.first, count, names = table[5:8]
        self.functions = struct.unpack(f'<{count}I', read(table[8], 4 * count))
        pointers = struct.unpack(f'<{names}I', read(table[9], 4 * names))
        numbers = struct.unpack(f'<{names}H', read(table[10], 2 * names))
        self.names = {}
        if names:
            start = min(pointers)
            texts = read(start, max(pointers) - start + 256)
            self.names = {texts[at - start:texts.index(0, at - start)].decode('latin-1'): number
                          for at, number in zip(pointers, numbers, strict=True)}

    def find(self, function):
        """Address of a function by its name or number, or None."""
        index = self.names.get(function) if isinstance(function, str) else function - self.first
        if index is None or not 0 <= index < len(self.functions):
            return None
        return self.functions[index] or None
