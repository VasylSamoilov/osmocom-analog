"""A simulated loader for the tests: answers the loader commands from an image of the flash in memory."""
import hashlib
import os
import struct
import threading
import tty

from checksums import apply_key_stream, crc16, crc32_raw

ACK = b'\x06'
NAK = b'\x15'
LOCKED = b'\x7f'
ATTENTION = b'\x0e\xaa\x0f\xf0'
COMMAND_SIZE = 3
FLASH_END = 0x4000000
SECTOR = 0x10000
SMALL_SECTOR = 0x2000
SMALL_START = FLASH_END - SECTOR  # the last 64 KiB have sectors of 8 KiB
FLASH_ID_957 = 0x5056
HARDWARE_ID_957 = 0x01010400
SECTORS_957 = 79  # flash size in units of 64 KiB
BOOT_INFO = 0x3FFC020
SESSION_KEY = 0x1234
ATTEMPTS = 10


def empty_flash(boot_version=0x10D0, ram_kib=1024):
    """An erased flash with nothing but the description of the boot code."""
    flash = bytearray(b'\xff' * (SECTORS_957 * SECTOR))
    info = bytearray(204)
    info[:8] = b'\xab\xcd\xefRim:V'
    struct.pack_into('<H', info, 116, boot_version)
    struct.pack_into('<H', info, 200, ram_kib)
    offset = len(flash) - FLASH_END + BOOT_INFO
    flash[offset:offset + len(info)] = info
    return flash


class MockLoader(threading.Thread):
    """The handheld end of a pseudo terminal; the host opens self.device."""

    def __init__(self, flash=None, password=None, trace=None):
        super().__init__(daemon=True)
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.device = os.ttyname(self.slave)
        self.flash = flash if flash is not None else empty_flash()
        self.base = FLASH_END - len(self.flash)
        self.password = password
        self.unlocked = password is None
        self.attempts = ATTEMPTS
        self.trace = trace
        self.commands = []
        self.changes_left = None  # the handheld stops in the middle of this change of the flash, from 0
        self.in_session = False
        self.handlers = {
            'B': self.rate, 'U': self.identify, 'R': self.read_flash, 'p': self.unlock,
            'I': self.flash_type, 'H': self.hardware, 'T': self.blank_check, 'C': self.erase, 'S': self.mode,
            'W': self.write_flash, 'V': self.checksum, 'r': self.ram_size, 'X': self.leave,
        }

    def run(self):
        try:
            window = b''
            while True:
                window = (window + self.take(1))[-len(ATTENTION):]
                if window == ATTENTION:
                    self.in_session = True
                    self.send(ACK)
                    window = b''
                elif self.in_session and self.is_command(window[-COMMAND_SIZE:]):
                    letter = chr(window[-2])
                    window = b''
                    self.commands.append(letter)
                    self.dispatch(letter)
        except OSError:
            self.in_session = False

    @staticmethod
    def is_command(data):
        return len(data) == COMMAND_SIZE and data[0] == 1 and data[-1:] == b'\x04'

    def dispatch(self, letter):
        if letter not in self.handlers:
            self.send(NAK)
        elif not self.unlocked and letter not in 'BUvpX':
            self.send(LOCKED)
        else:
            self.handlers[letter]()

    def take(self, count):
        data = b''
        while len(data) < count:
            data += os.read(self.master, count - len(data))
        if self.trace:
            self.trace('>', data)
        return data

    def send(self, data):
        if self.trace:
            self.trace('<', data)
        view = memoryview(data)
        while view:
            view = view[os.write(self.master, view):]

    def stops_now(self):
        if self.changes_left is None:
            return False
        self.changes_left -= 1
        return self.changes_left < 0

    def rate(self):
        self.send(b'\x04')
        baud = struct.unpack('<I', self.take(4))[0]
        self.send(ACK if baud else NAK)

    def identify(self):
        self.send(ACK)
        vendor = self.take(4)
        self.send(ACK)
        self.send(struct.pack('<H', SESSION_KEY if vendor == b'RIM\0' else 0))

    def unlock(self):
        if self.unlocked:
            self.send(NAK)
            return
        self.send(ACK)
        digest = self.take(20)
        self.unlocked = digest == hashlib.sha1(self.password.encode('latin-1')).digest()
        if not self.unlocked:
            self.attempts -= 1
        self.send((ACK if self.unlocked else NAK) + bytes([self.attempts]))

    def flash_type(self):
        self.send(ACK + struct.pack('<H', FLASH_ID_957))

    def hardware(self):
        name = b'RIM Handheld for Mobitex (Intel)'
        self.send(ACK + (b'WHMR' + struct.pack('<I', HARDWARE_ID_957) + name).ljust(62, b'\0'))

    def mode(self):
        self.send(ACK)
        self.take(2)
        self.send(ACK)

    def read_flash(self):
        self.send(ACK)
        address, count = struct.unpack('<IH', self.take(6))
        data = bytes(self.flash[address - self.base:address - self.base + count])
        self.send(ACK + data + struct.pack('<H', crc16(data)))

    def blank_check(self):
        self.send(ACK)
        address, count = struct.unpack('<II', self.take(8))
        part = self.flash[address - self.base:address - self.base + count]
        self.send(ACK if part.count(0xFF) == len(part) else NAK)

    def erase(self):
        self.send(ACK)
        address = struct.unpack('<I', self.take(4))[0]
        size = SMALL_SECTOR if address >= SMALL_START else SECTOR
        start = address // size * size - self.base
        if self.stops_now():
            self.flash[start:start + size // 2] = b'\xff' * (size // 2)
            raise OSError('stopped')
        self.flash[start:start + size] = b'\xff' * size
        self.send(ACK)

    def write_flash(self):
        self.send(ACK)
        head = self.take(6)
        address, count = struct.unpack('<IH', head)
        body = self.take(count)
        if struct.unpack('<H', self.take(2))[0] != crc16(head + body):
            self.send(NAK + b'\x01')
            return
        start = address - self.base
        stops = self.stops_now()
        if stops:
            body = body[:count // 2]
        for index, value in enumerate(apply_key_stream(body, SESSION_KEY)):
            self.flash[start + index] &= value
        if stops:
            raise OSError('stopped')
        self.send(ACK)

    def checksum(self):
        self.send(ACK)
        address, count = struct.unpack('<II', self.take(8))
        part = self.flash[address - self.base:address - self.base + count]
        self.send(ACK + struct.pack('<I', crc32_raw(part)))

    def ram_size(self):
        kib = struct.unpack_from('<H', self.flash, BOOT_INFO - self.base + 200)[0]
        self.send(ACK + struct.pack('<I', kib * 1024))

    def leave(self):
        self.send(ACK)
        self.in_session = False
