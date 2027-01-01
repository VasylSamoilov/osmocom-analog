"""The loader protocol: reading and writing the flash of the handheld through the cradle.

The host sends a command as three bytes, SOH, a letter, EOT. The handheld answers ACK, NAK or, when a
password is needed first, 0x7F. Arguments and results follow as little-endian numbers. A session starts
at 9600 bit/s with a four-byte attention pattern and then moves to a higher rate.
"""
import hashlib
import struct
import time

from checksums import apply_key_stream, crc16, crc32_raw
from transport import LinkError

ATTENTION = b'\x0e\xaa\x0f\xf0'  # makes the running handheld software start the loader
ACK = 0x06
NAK = 0x15
EOT = 0x04
LOCKED = 0x7F  # a password is needed before this command
BUSY = 0x41  # the handheld software refuses to start the loader now

START_BAUD = 9600
DEFAULT_BAUD = 115200
REPLY_TIME = 0.5  # time for an answer (s)
ERASE_TIME = 16.0  # time to erase one flash sector (s)
SETTLE_TIME = 0.05  # pause after DTR goes on and before the rate changes (s)
CHECK_TIME = 2.0  # time to start a check of the flash (s)
CHECK_RATE = 32000  # bytes the handheld checks in a second, at least
WRITE_RATE = 8000  # bytes the handheld writes in a second, at least
CONNECT_TRIES = 11
RETRIES = 8  # tries of one command

READ_SIZE = 508  # largest block of one read
WRITE_SIZE = 4087  # largest block of one write
VENDOR_KEY = b'RIM\0'  # vendor name sent to receive the key of the session
HOST_VERSION = bytes.fromhex('2300000000000100')  # version of the loading program the host claims to be
VERSION_SIZE = 8

BOOT_INFO = 0x3FFC020  # flash address of the description of the boot code
BOOT_INFO_SIZE = 204
BOOT_INFO_MAGIC = b'\xab\xcd\xefRim:V'
BOOT_VERSION_OFFSET = 116
BOOT_RAM_OFFSET = 200  # size of the RAM in units of 1024 bytes
VERSION_WITH_RAM = 0x1090  # boot code 1.0.9.0, the first that tells its RAM size
VERSION_WITH_CHECKSUM = 0x10B0  # boot code 1.0.11.0, the first with the checksum command

HARDWARE_SIZE = 62
HARDWARE_ID_OFFSET = 4
HARDWARE_NAME_OFFSET = 8


class LoaderError(LinkError):
    """A loader command failed."""


class PasswordNeeded(LoaderError):
    """The handheld is locked with a password."""


class Loader:
    """One loader session. Use as a context manager: leaving it restarts the handheld software."""

    def __init__(self, line, baud=DEFAULT_BAUD, password=None):
        self.line = line
        self.baud = baud
        self.password = password
        self.key = 0
        self.connected = False
        self.boot_version = 0
        self.ram_size = 0
        self.hardware_id = 0
        self.hardware_name = ''
        self.flash_id = 0

    def __enter__(self):
        try:
            self.connect()
        except BaseException:
            self.disconnect()
            raise
        return self

    def __exit__(self, *exc):
        self.disconnect()

    def connect(self):
        """Start the loader, pass the password if the handheld has one, and read what it is."""
        self._attention()
        self.key = self._identify()
        self._tell_version()
        self._unlock()
        self._read_boot_info()
        self._read_flash_id()

    def disconnect(self):
        """End the session; the handheld restarts its software."""
        if self.connected:
            self.connected = False
            self._send('X')
            self.line.read(1, REPLY_TIME)
        self.line.set_dtr(False)

    def _send(self, letter):
        self.line.write(bytes([0x01, ord(letter), EOT]))

    def _reply(self, timeout=REPLY_TIME):
        data = self.line.read(1, timeout)
        return data[0] if data else None

    def _attention(self):
        """Call the handheld at 9600 bit/s until the loader answers, then change the rate."""
        self.line.set_baud(START_BAUD)
        self.line.set_dtr(True)
        if not self.line.device_present():
            raise LoaderError('no handheld in the cradle (DSR is off)')
        time.sleep(SETTLE_TIME)
        self.line.purge()
        for _ in range(CONNECT_TRIES):
            self.line.write(ATTENTION)
            answer = self._reply()
            if answer == BUSY:
                raise LoaderError('the handheld refuses to start the loader')
            if answer == ACK:
                self.connected = True
                if self._leave_start_rate():
                    return
        raise LoaderError('no answer from the handheld')

    def _leave_start_rate(self):
        """Check that the loader listens with a rate of 0, which it must refuse, then set the rate."""
        if self._ask_rate(0) != NAK:
            return False
        if self.baud == START_BAUD:
            return True
        if self._ask_rate(self.baud) != ACK:
            return False
        time.sleep(SETTLE_TIME)
        self.line.set_baud(self.baud)
        return True

    def _ask_rate(self, baud):
        self._send('B')
        answer = self._reply()
        while answer not in (EOT, None):
            answer = self._reply()
        if answer is None:
            return None
        self.line.write(struct.pack('<I', baud))
        return self._reply()

    def command(self, letter):
        """Send a command and return True for ACK, False for NAK."""
        for _ in range(RETRIES):
            self._send(letter)
            answer = self._reply()
            if answer == ACK:
                return True
            if answer == NAK:
                return False
            if answer == LOCKED:
                raise PasswordNeeded('the handheld asks for its password')
            self.line.purge()
        raise LoaderError(f'no answer to command {letter!r}')

    def _result(self, count, what):
        data = self.line.read(count, REPLY_TIME)
        if len(data) != count:
            raise LoaderError(f'{what}: {len(data)} of {count} bytes received')
        return data

    def _expect_ack(self, what, timeout=REPLY_TIME):
        if self._reply(timeout) != ACK:
            raise LoaderError(f'{what} refused by the handheld')

    def _identify(self):
        if not self.command('U'):
            return 0
        self.line.write(VENDOR_KEY)
        self._expect_ack('vendor name')
        return struct.unpack('<H', self._result(2, 'session key'))[0]

    def _tell_version(self):
        """Older boot code does not know this command and answers NAK, which is no error."""
        if not self.command('v'):
            return
        self.line.write(HOST_VERSION)
        if self._reply() != ACK:
            wanted = self._result(VERSION_SIZE, 'version').hex(' ')
            raise LoaderError(f'the handheld wants a newer loading program ({wanted})')

    def _unlock(self):
        """Pass the password. Without one nothing is sent: a wrong answer costs an attempt."""
        if not self.command('p'):
            return
        if self.password is None:
            raise PasswordNeeded('the handheld has a password: give it with --ask-password')
        self.line.write(hashlib.sha1(self.password.encode('latin-1')).digest())
        answer = self._reply()
        left = self._reply()
        if answer != ACK:
            raise PasswordNeeded(f'wrong password, {"?" if left is None else left} attempts left')

    def _read_boot_info(self):
        info = self.read_block(BOOT_INFO, BOOT_INFO_SIZE)
        if not info.startswith(BOOT_INFO_MAGIC):
            raise LoaderError('no known boot code found in the handheld')
        self.boot_version = struct.unpack_from('<H', info, BOOT_VERSION_OFFSET)[0]
        self.ram_size = struct.unpack_from('<H', info, BOOT_RAM_OFFSET)[0] * 1024

    def _read_flash_id(self):
        if not self.command('I'):
            raise LoaderError('the handheld does not tell its flash type')
        self.flash_id = struct.unpack('<H', self._result(2, 'flash type'))[0]

    def read_hardware(self):
        """Read the number and the name of the model."""
        if self.command('H'):
            data = self._result(HARDWARE_SIZE, 'hardware name')
            self.hardware_id = struct.unpack_from('<I', data, HARDWARE_ID_OFFSET)[0]
            self.hardware_name = data[HARDWARE_NAME_OFFSET:].split(b'\0')[0].decode('latin-1')

    def read_ram_size(self):
        """Ask for the size of the RAM; older boot code only has the number in its description."""
        if self.boot_version >= VERSION_WITH_RAM and self.command('r'):
            self.ram_size = struct.unpack('<I', self._result(4, 'RAM size'))[0]

    def read_block(self, address, count):
        """Read up to READ_SIZE bytes of the flash."""
        for _ in range(RETRIES):
            if not self.command('R'):
                continue
            self.line.write(struct.pack('<IH', address, count))
            if self._reply() != ACK:
                continue
            data = self.line.read(count + 2, REPLY_TIME)
            if len(data) == count + 2 and crc16(data[:count]) == struct.unpack_from('<H', data, count)[0]:
                return data[:count]
            self.line.purge()
        raise LoaderError(f'cannot read {count} bytes at 0x{address:x}')

    def read(self, address, count):
        data = bytearray()
        while len(data) < count:
            data += self.read_block(address + len(data), min(READ_SIZE, count - len(data)))
        return bytes(data)

    def is_blank(self, address, count):
        """True when all bytes of the range are 0xFF; the handheld checks it itself."""
        for _ in range(RETRIES):
            if not self.command('T'):
                continue
            self.line.write(struct.pack('<II', address, count))
            answer = self._reply(CHECK_TIME + count / CHECK_RATE)
            if answer in (ACK, NAK):
                return answer == ACK
        raise LoaderError(f'cannot check 0x{address:x}')

    def checksum(self, address, count):
        """CRC-32 of a range, worked out by the handheld; None when its boot code cannot do it."""
        if self.boot_version < VERSION_WITH_CHECKSUM or not self.command('V'):
            return None
        self.line.write(struct.pack('<II', address, count))
        self._expect_ack('checksum', CHECK_TIME + count / CHECK_RATE)
        return struct.unpack('<I', self._result(4, 'checksum'))[0]

    def holds(self, address, data):
        """True when the flash holds data; it is read back unless the checksum already matches."""
        if data.count(0xFF) == len(data):
            return self.is_blank(address, len(data))
        try:
            if self.checksum(address, len(data)) == crc32_raw(data):
                return True
        except LoaderError:
            self.line.purge()
        return self.read(address, len(data)) == data

    def erase_sector(self, address):
        """Erase the flash sector that holds address."""
        if not self.command('C'):
            raise LoaderError('erase refused by the handheld')
        self.line.write(struct.pack('<I', address))
        self._expect_ack(f'erase of the sector at 0x{address:x}', ERASE_TIME)

    def write(self, address, data):
        """Write to erased flash: bits can only change from 1 to 0."""
        for start in range(0, len(data), WRITE_SIZE):
            self._write_block(address + start, data[start:start + WRITE_SIZE])

    def _write_block(self, address, data):
        payload = apply_key_stream(data, self.key) if self.key else data
        body = struct.pack('<IH', address, len(data)) + payload
        for _ in range(RETRIES):
            if not self.command('S'):
                continue
            self.line.write(struct.pack('<H', 0))
            if self._reply() != ACK or not self.command('W'):
                continue
            self.line.write(body + struct.pack('<H', crc16(body)))
            answer = self._reply(REPLY_TIME + len(data) / WRITE_RATE)
            if answer == ACK:
                return
            self.line.read(1, REPLY_TIME)
        raise LoaderError(f'cannot write {len(data)} bytes at 0x{address:x}')
