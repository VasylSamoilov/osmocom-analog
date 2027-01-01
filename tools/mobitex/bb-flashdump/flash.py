"""The flash of a BlackBerry 957 (Mobitex): its areas, the installed modules, and comparisons.

The flash is 79 sectors of 64 KiB at the top of the 64 MiB address space, in this order: the file
system, free sectors, the applications and the operating system, and the last sector with settings,
the jump table and the boot code. All numbers in it are little-endian.
"""
import struct
import zlib

FLASH_START = 0x3B10000
FLASH_END = 0x4000000
FLASH_SIZE = FLASH_END - FLASH_START
SECTOR = 0x10000
SMALL_SECTOR = 0x2000           #!< the last 64 KiB have sectors of 8 KiB

FIXED_START = 0x3FF0000
ALLOCATION_START = 0x3FF4000    #!< sector with the sizes of the areas
ALLOCATION_LOG = 0x3FF4010
JUMP_TABLE_START = 0x3FF6000    #!< entry points through which the programs call each other
BOOT_START = 0x3FFC000
BOOT_INFO = 0x3FFC020
BOOT_INFO_SIZE = 204
BOOT_INFO_MAGIC = b'\xab\xcd\xefRim:V'
BOOT_VERSION_OFFSET = 116

ENTRY_SIZE = 48                 #!< one entry of the allocation log
ENTRY_COUNT = 16
ENTRY_MAGIC = 0xF50AA05F
ENTRY_SUMMED = 40               #!< bytes of an entry under its checksum
ENTRY_VALID = 2                 #!< value of the two lowest bits of the state

HEADER_SIZE = 72                #!< the header of a module stands at the end of its flash range
EXTENSION_SIZE = 36             #!< optional second header in front of it, with the version
BLANK = 0xFFFFFFFF
JUMP_GROUP = 1                  #!< start address of an entry that is no module
MAX_MODULES = 256
EXPORT_NAME_OFFSET = 12         #!< pointer to the module name in the export directory
MAX_NAME = 64

SCRAMBLE_MARK = b'SCRM'         #!< end of an operating system file that is not stored in plain form
CHUNK = 16                      #!< bytes compared as one piece by shared_part


class FlashError(Exception):
    """The image does not have the expected structure."""


def crc32_raw(data):
    """CRC-32 with start value 0 and no final inversion, as the handheld computes it."""
    return zlib.crc32(data, 0xFFFFFFFF) ^ 0xFFFFFFFF


def version_text(high, low):
    return f'{high >> 16}.{high & 0xFFFF}.{low >> 16}.{low & 0xFFFF}'


class Module:
    """An installed program or the operating system."""

    def __init__(self, image, header_address):
        header = struct.unpack('<18I', image.read(header_address, HEADER_SIZE))
        self.next = header[0]
        self.crc = header[5]
        self.start = header[6]
        self.exports = header[11]
        self.end = header_address + HEADER_SIZE
        self.valid = header[17] == header_address
        self.version = '?'
        self.name = '?'
        self.intact = False
        if self.valid and self.start != JUMP_GROUP:
            self._read(image)

    def _read(self, image):
        if not image.start <= self.start < self.end - HEADER_SIZE:
            raise FlashError(f'module at 0x{self.end:x} starts at 0x{self.start:x}')
        data = image.read(self.start, self.end - self.start)
        sizes = [HEADER_SIZE]
        mark = self.end - HEADER_SIZE - EXTENSION_SIZE
        if mark >= self.start:
            extension = struct.unpack('<9I', image.read(mark, EXTENSION_SIZE))
            if extension[7:] == (EXTENSION_SIZE, mark):
                sizes.append(HEADER_SIZE + EXTENSION_SIZE)
                if extension[3] != BLANK:
                    self.version = version_text(extension[3], extension[2])
        self.intact = any(crc32_raw(data[:-size]) == self.crc for size in sizes)
        if self.start <= self.exports < self.end:
            name = struct.unpack('<I', image.read(self.exports + EXPORT_NAME_OFFSET, 4))[0]
            if self.start <= name < self.end:
                text = image.read(name, min(MAX_NAME, self.end - name)).split(b'\0')[0]
                self.name = text.decode('ascii', 'replace')


class Image:
    """A copy of the flash, or of the part of it that begins at start."""

    def __init__(self, data, start=FLASH_START):
        self.data = data
        self.start = start
        self.end = start + len(data)

    @classmethod
    def load(cls, path):
        with open(path, 'rb') as f:
            data = f.read()
        if len(data) != FLASH_SIZE:
            raise FlashError(f'{path}: {len(data)} bytes, a complete image has {FLASH_SIZE}')
        return cls(data)

    def read(self, address, count):
        if address < self.start or address + count > self.end:
            raise FlashError(f'0x{address:x} is outside the image')
        return self.data[address - self.start:address - self.start + count]

    def allocation(self):
        """Start of the files, of the free sectors, of the programs and of the fixed part, or None."""
        for index in reversed(range(ENTRY_COUNT)):
            raw = self.read(ALLOCATION_LOG + index * ENTRY_SIZE, ENTRY_SIZE)
            entry = struct.unpack('<12I', raw)
            bounds = entry[2:6]
            if entry[0] == ENTRY_MAGIC and entry[10] == entry_sum(raw) and \
                    entry[11] & 3 == ENTRY_VALID and list(bounds) == sorted(bounds):
                return bounds
        return None

    def regions(self):
        """The areas as (name, start, end)."""
        files, free, programs, fixed = self.allocation() or (FLASH_START,) + 3 * (FIXED_START,)
        names = [
            ('files', files, free), ('free', free, programs), ('programs', programs, fixed),
            ('settings', fixed, ALLOCATION_START), ('allocation', ALLOCATION_START, JUMP_TABLE_START),
            ('jump table', JUMP_TABLE_START, BOOT_START), ('boot code', BOOT_START, FLASH_END),
        ]
        return [region for region in names if region[1] < region[2]]

    def modules(self):
        """The installed modules, from the operating system at the top downwards."""
        bounds = self.allocation()
        top = bounds[3] if bounds else FIXED_START
        found = []
        while len(found) < MAX_MODULES and top - HEADER_SIZE >= self.start:
            module = Module(self, top - HEADER_SIZE)
            if not module.valid:
                break
            if module.start == JUMP_GROUP:
                module.start = module.end - HEADER_SIZE
            else:
                found.append(module)
            if module.next in (0, BLANK):
                following = module.start // SECTOR * SECTOR
            else:
                following = module.next + HEADER_SIZE
            if following >= top:
                raise FlashError(f'the chain of modules does not go down at 0x{top:x}')
            top = following
        return found

    def boot_version(self):
        return boot_version(self.read(BOOT_INFO, BOOT_INFO_SIZE))


def boot_version(info):
    """Version of the boot code as text, from its description. Four bits for each part."""
    if not info.startswith(BOOT_INFO_MAGIC):
        raise FlashError('no known boot code')
    value = struct.unpack_from('<H', info, BOOT_VERSION_OFFSET)[0]
    return '.'.join(str(value >> shift & 15) for shift in (12, 8, 4, 0))


def entry_sum(raw):
    """The checksum kept in an entry of the allocation log."""
    return crc32_raw(raw[:ENTRY_SUMMED])


def shared_part(data, reference):
    """Part (0..1) of the 16-byte pieces of data that occur anywhere in reference.

    Pieces of one repeated byte are left out. Addresses in the code differ between the file and the
    flash, so the result stays below 1 even for the same version.
    """
    pieces = [data[i:i + CHUNK] for i in range(0, len(data) - CHUNK + 1, CHUNK)]
    pieces = [piece for piece in pieces if piece.count(piece[0]) != CHUNK]
    if not pieces:
        return 0.0
    known = {reference[i:i + CHUNK] for i in range(len(reference) - CHUNK + 1)}
    return sum(piece in known for piece in pieces) / len(pieces)
