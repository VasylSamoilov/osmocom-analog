"""Turning a DLL into what stands in the flash.

The flash image of an application is, from its lowest address: code, constants, start values of the
variables (without the zeros at the end), start block, version records, relocation table, an
information block of 36 bytes and a header of 72 bytes. Each part starts at a multiple of 16. The
last two parts end at a multiple of 16.

The variables have fixed RAM addresses. Calls to other libraries go through the jump table, which
stands in another place of the flash, so each application has an address there too.
"""
import struct
from dataclasses import dataclass

from checksums import crc32_raw
from dll import BY_ORDINAL, EXPORTS, IMPORT_TABLE, IMPORTS, RELOCATE_DWORD, DllError, Exports
from flash import HEADER, INFO_SIZE, NONE

ALIGN = 16
INFO = struct.Struct('<2I4H5I')
CODE_PARTS = ('.text', '.rdata', '.data', '.version', '.rimdep')


def align(value):
    return (value + ALIGN - 1) // ALIGN * ALIGN


@dataclass
class Linked:
    """An application ready for the flash."""
    name: str
    base: int
    header: int
    table: tuple  # address in the jump table, data
    data: bytes  # without the header
    words: list  # the header


class Linker:
    """Works out the image of one DLL. Addresses are first counted from the start of the image."""

    def __init__(self, dll):
        self.dll = dll
        self.places = {}  # section: offset in the image
        at = 0
        for name in CODE_PARTS:
            if name in dll.sections:
                self.places[name] = at
                at += align(self._used(name))
        self.relocations_at = at
        self.relocations = self._relocation_table()
        self.body_size = align(at + len(self.relocations))
        self.size = align(self.body_size + INFO_SIZE + HEADER.size)
        self.ram_size = dll.sections['.data'][1]
        self.table_size = dll.directories[IMPORT_TABLE][1]
        self.exports = Exports(lambda at, size: dll.image[at:at + size], dll.directories[EXPORTS][0])

    def _used(self, name):
        address, size = self.dll.sections[name]
        if name != '.data':
            return size
        return len(self.dll.image[address:address + size].rstrip(b'\0'))

    def _section(self, address):
        for name, (start, size) in self.dll.sections.items():
            if start <= address <= start + size and name in self.places:
                return name
        raise DllError(f'nothing for the flash at 0x{address:x}')

    def _offset(self, address):
        """Place in the image of something at the given address of the DLL."""
        name = self._section(address)
        return address - self.dll.sections[name][0] + self.places[name]

    def _relocation_table(self):
        """Each block starts at the first pointer of it; the offsets count from there."""
        blocks = []
        for words, page in self.dll.relocations:
            offsets = [word & 0xFFF for word in words if word >> 12 == RELOCATE_DWORD]
            if not offsets:
                continue
            first = offsets[0]
            moved = [word - first if word >> 12 == RELOCATE_DWORD else word for word in words]
            blocks.append(struct.pack(f'<2I{len(words)}H', self._offset(page + first),
                                      8 + 2 * len(words), *moved))
        return b''.join(blocks)

    def place(self, top, ram, table):
        """Give the image its addresses: its end in the flash, its RAM, its part of the jump table."""
        self.base = top - self.size
        self.header = top - HEADER.size
        self.ram = ram
        self.table = table

    def find(self, function):
        """Absolute address of a function that the DLL offers, or None."""
        address = self.exports.find(function)
        return None if address is None else self._address(address)

    def link(self, resolve):
        """Build the image. resolve(library, function) gives the address of a function or None."""
        image = bytearray(b'\0' * self.body_size + b'\xff' * (self.size - self.body_size - HEADER.size))
        for name, place in self.places.items():
            start = self.dll.sections[name][0]
            size = self._used(name)
            image[place:place + size] = self.dll.image[start:start + size]
        image[self.relocations_at:self.relocations_at + len(self.relocations)] = self.relocations
        self._move_pointers(image)
        jumps = self._move_imports(image, resolve)
        self._move_exports(image)
        versions = self.places.get('.rimdep', self.relocations_at)
        high, middle, low, build = self.dll.version
        INFO.pack_into(image, len(image) - INFO_SIZE, self.base + self.relocations_at,
                       len(self.relocations), build, low, middle, high, versions,
                       self.relocations_at - versions, 0, INFO_SIZE,
                       self.header - INFO_SIZE)
        return Linked(self.dll.name, self.base, self.header, (self.table, jumps), bytes(image),
                      self._header_words(image))

    def _address(self, address):
        """Absolute address in the handheld of something at the given address of the DLL."""
        table, size = self.dll.directories[IMPORT_TABLE]
        if table <= address < table + size:
            return self.table + address - table
        name = self._section(address)
        if name == '.data':
            return self.ram + address - self.dll.sections[name][0]
        return self.base + self._offset(address)

    def _move_pointers(self, image):
        for words, page in self.dll.relocations:
            for word in words:
                if word >> 12 == RELOCATE_DWORD:
                    at = page + (word & 0xFFF)
                    self._put(image, at, self._address(self.dll.word(at) - self.dll.image_base))

    def _put(self, image, at, value):
        struct.pack_into('<I', image, self._offset(at), value)

    def _move_imports(self, image, resolve):
        """Fill in the libraries; returns the jump table of the application."""
        table, size = self.dll.directories[IMPORT_TABLE]
        for library in self.dll.libraries:
            for at, value in zip((0, 12, 16), (library.lookup, library.name_at, library.table),
                                 strict=True):
                self._put(image, library.entry + at, self._address(value))
            for number, function in enumerate(library.functions):
                lookup = self.dll.word(library.lookup + 4 * number)
                if not lookup & BY_ORDINAL:
                    self._put(image, library.lookup + 4 * number, self._address(lookup))
                target = resolve(library.name, function)
                if target is None:
                    raise DllError(f'{self.dll.name} needs function {function} of {library.name}')
                self._put(image, library.table + 4 * number, target)
        start = self._offset(table) if size else 0
        return bytes(image[start:start + size])

    def _move_exports(self, image):
        at = self.dll.directories[EXPORTS][0]
        name, _, count, names, functions, pointers, numbers = self.dll.exports[4:]
        for offset, value in ((12, name), (28, functions), (32, pointers), (36, numbers)):
            self._put(image, at + offset, self._address(value))
        for start, length in ((functions, count), (pointers, names)):
            for place in range(start, start + 4 * length, 4):
                if self.dll.word(place):
                    self._put(image, place, self._address(self.dll.word(place)))

    def _header_words(self, image):
        dll = self.dll
        exports, exports_size = dll.directories[EXPORTS]
        imports = dll.directories[IMPORTS][0]
        start = align(self._used('.data'))
        return [NONE, self.ram, self.ram_size, 0, 0, crc32_raw(image), self.base,
                self.base + self.places['.data'] if start else NONE, start, NONE, 0,
                self._address(exports), exports_size,
                self._address(imports) if imports else NONE, dll.imports_end - imports,
                self.table_size, self.base + self.places['.version'], self.header]
