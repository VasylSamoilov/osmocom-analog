"""Small applications and an operating system for the tests."""
import struct

from checksums import crc32_raw
from flash import APPS_END, FLASH_END, HEADER, INFO_SIZE, NONE, SECTOR

IMAGE_BASE = 0x10000000
TEXT, RDATA, DATA, VERSION, RELOC = range(0x1000, 0x6000, 0x1000)
PAGE = 0x1000
SYSTEM_SIZE = 4 * SECTOR
SYSTEM_BASE = APPS_END - SYSTEM_SIZE


class Area:
    """Bytes that grow, at a fixed start address."""

    def __init__(self, start):
        self.start = start
        self.data = bytearray()

    def add(self, data):
        """Append data at a multiple of 4 and return its address."""
        self.data += bytes(-len(self.data) % 4)
        self.data += data
        return self.start + len(self.data) - len(data)

    def put(self, address, *words):
        struct.pack_into(f'<{len(words)}I', self.data, address - self.start, *words)


def add_exports(area, name, functions):
    """Append an export directory; functions maps names to addresses. Returns its address and size."""
    at = area.add(bytes(40))
    names = sorted(functions)
    name_at = area.add(name.encode() + b'\0')
    texts = [area.add(text.encode() + b'\0') for text in names]
    table = area.add(struct.pack(f'<{len(names)}I', *(functions[text] for text in names)))
    pointers = area.add(struct.pack(f'<{len(names)}I', *texts))
    numbers = area.add(struct.pack(f'<{len(names)}H', *range(len(names))))
    area.put(at, 0, 0, 0, name_at, 1, len(names), len(names), table, pointers, numbers)
    return at, area.start + len(area.data) - at


def _add_imports(area, imports):
    """imports maps library names to lists of names or numbers. Returns table size and directory."""
    table_size = sum(4 * len(functions) + 4 for functions in imports.values())
    table = area.add(bytes(table_size))
    directory = area.add(bytes(20 * (len(imports) + 1)))
    entry = directory
    for library, functions in imports.items():
        lookup = area.add(bytes(4 * len(functions) + 4))
        for number, function in enumerate(functions):
            value = function | 0x80000000 if isinstance(function, int) else area.add(
                b'\0\0' + function.encode() + b'\0')
            area.put(lookup + 4 * number, value)
            area.put(table + 4 * number, value)
        area.put(entry, lookup, 0, 0, area.add(library.encode() + b'\0'), table)
        table += 4 * len(functions) + 4
        entry += 20
    return table_size, directory


def make_dll(name, imports, exports=('RimHeader',), size=0x900, ram=0x40):
    """A DLL whose code holds a pointer to its data and one to its import table."""
    text = Area(TEXT)
    text.add(name.encode().ljust(16, b'\x90'))
    text.add(struct.pack('<2I', IMAGE_BASE + DATA, IMAGE_BASE + RDATA))
    text.add(bytes(range(256)) * (size // 256))
    rdata = Area(RDATA)
    table_size, directory = _add_imports(rdata, imports)
    export_at, export_size = add_exports(rdata, name, {text: TEXT + 4 * number
                                                       for number, text in enumerate(exports)})
    data = b'\0\0\0\0start' + bytes(ram - 9)
    version = b'\xff\xff\xff\xffRIM\0' + struct.pack('<4I', IMAGE_BASE + TEXT, 0x205, 0, 0)
    reloc = struct.pack('<2I2H', TEXT, 12, 0x3010, 0x3014) + struct.pack('<2I2H', VERSION, 12, 0x3008, 0)
    parts = [(b'.text', TEXT, bytes(text.data)), (b'.rdata', RDATA, bytes(rdata.data)),
             (b'.data', DATA, data), (b'.version', VERSION, version), (b'.reloc', RELOC, reloc)]
    directories = [(0, 0)] * 16
    directories[0] = (export_at, export_size)
    directories[1] = (directory, 20 * (len(imports) + 1))
    directories[5] = (RELOC, len(reloc))
    directories[12] = (RDATA, table_size)
    return _pe_file(parts, directories)


def _pe_file(parts, directories):
    optional = bytearray(96)
    struct.pack_into('<H', optional, 0, 0x10B)
    struct.pack_into('<I', optional, 28, IMAGE_BASE)
    struct.pack_into('<I', optional, 56, RELOC + PAGE)
    optional += b''.join(struct.pack('<2I', *directory) for directory in directories)
    head = b'MZ'.ljust(0x3C, b'\0') + struct.pack('<I', 0x40) + b'PE\0\0'
    head += struct.pack('<2H3I2H', 0x14C, len(parts), 0, 0, 0, len(optional), 0) + optional
    at, body = PAGE, b''
    for name, address, content in parts:
        head += struct.pack('<8s6I2HI', name, len(content), address, len(content), at + len(body),
                            0, 0, 0, 0, 0)
        body += content
    return head.ljust(PAGE, b'\0') + body


def install_system(flash, functions=('OsOne', 'OsTwo')):
    """Put an operating system into the image of a flash."""
    area = Area(SYSTEM_BASE)
    area.add(bytes(0x1000))
    exports, size = add_exports(area, 'PAGER957.EXE', {text: SYSTEM_BASE + 16 * number
                                                       for number, text in enumerate(functions)})
    image = bytes(area.data).ljust(SYSTEM_SIZE - INFO_SIZE - HEADER.size, b'\xff')
    image += struct.pack('<2I4H5I', 0, 0, 0, 5, 5, 2, 0, 0, 0, INFO_SIZE, 0)
    header = APPS_END - HEADER.size
    image += HEADER.pack(NONE, 0x50C000, 0, 0x5F0000, 0x1C000, crc32_raw(image), SYSTEM_BASE, NONE, 0, NONE,
                         NONE, exports, size, NONE, 0, 0, SYSTEM_BASE, header)
    start = SYSTEM_BASE - FLASH_END + len(flash)
    flash[start:start + len(image)] = image
    return flash
