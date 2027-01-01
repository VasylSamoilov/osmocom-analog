"""Two ways to read the flash of the handheld over its serial cradle. Both only read.

LoaderLink talks to the loader that every handheld has in its boot code. ProgramLink talks to the
program flashcopy.dll running on the handheld. Both have read_block(), checksum() and BLOCK.
"""
import binascii
import struct
import time
import zlib

import serial

from flash import BOOT_INFO, BOOT_INFO_SIZE, FLASH_END, FLASH_START, FlashError, boot_version

DEFAULT_BAUD = 115200
TRIES = 8                       #!< tries of one block
REFUSALS = 3                    #!< a block refused so often in a row counts as unreadable
CRC32_SIZE = 4


class LinkError(Exception):
    """The handheld does not answer, or the connection is too bad."""


class Refused(LinkError):
    """The handheld refuses to read this address."""


class Cancelled(LinkError):
    """The user stopped the copy on the handheld."""


def check_range(address, count):
    if count <= 0 or address < FLASH_START or address + count > FLASH_END:
        raise ValueError(f'0x{address:x}, {count} bytes: not in the flash')


class SerialLine:
    """A serial port: 8 data bits, no parity, 1 stop bit, no flow control."""

    def __init__(self, device):
        self.port = serial.Serial(device, baudrate=DEFAULT_BAUD, timeout=0, exclusive=True)
        try:
            self.port.dtr = True
            self.modem_lines = True
        except OSError:         # a pseudo terminal has no modem lines
            self.modem_lines = False
        try:
            # USB adapters otherwise hold short answers back for up to 16 ms
            self.port.set_low_latency_mode(True)
        except (OSError, ValueError, AttributeError, NotImplementedError):
            print('note: no low latency mode on this port, the copy takes longer')

    def close(self):
        self.port.close()

    def set_dtr(self, state):
        if self.modem_lines:
            self.port.dtr = state

    def device_present(self, tries=3):
        """True when the handheld in the cradle drives DSR.

        It does so 0.5 s after DTR goes on, and only for 2 s when it receives nothing.
        """
        if not self.modem_lines:
            return True
        for _ in range(tries):
            self.port.dtr = False
            time.sleep(0.5)
            self.port.dtr = True
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                if self.port.dsr:
                    return True
                time.sleep(0.02)
        return False

    def set_baud(self, baud):
        self.port.flush()
        self.port.baudrate = baud

    def write(self, data):
        self.port.write(data)

    def read(self, count, timeout):
        """Up to count bytes; fewer when timeout (s) plus the transmission time passes."""
        data = bytearray()
        end = time.monotonic() + timeout + count * 10 / self.port.baudrate
        while len(data) < count:
            left = end - time.monotonic()
            if left <= 0:
                break
            self.port.timeout = left
            data += self.port.read(count - len(data))
        return bytes(data)

    def settle(self, quiet=0.05):
        """Drop everything that still arrives until the line is quiet for the given time (s)."""
        end = time.monotonic() + 2
        while self.read(1, quiet) and time.monotonic() < end:
            self.port.reset_input_buffer()


class Link:
    """Common part: a context manager that always ends the session."""

    def __init__(self, line, baud=DEFAULT_BAUD):
        self.line = line
        self.baud = baud
        self.repeats = 0        #!< blocks asked for again
        self.about = {}         #!< what the handheld tells about itself

    def __enter__(self):
        try:
            self.open()
        except BaseException:
            self.close()
            raise
        return self

    def __exit__(self, *exc):
        self.close()

    def open(self):
        raise NotImplementedError

    def close(self):
        raise NotImplementedError


class LoaderLink(Link):
    """The loader in the boot code.

    A command is SOH, a letter, EOT. The answer is ACK, NAK, or 0x7F when the handheld has a password.
    Only the commands in LETTERS are sent, and none of them changes the flash.
    """
    NAME = 'loader'
    BLOCK = 508                 #!< largest block of one read
    LETTERS = frozenset('BUvRIVX')      #!< speed, vendor, interface, read, flash type, checksum, leave

    ATTENTION = b'\x0e\xaa\x0f\xf0'     #!< makes the running handheld software start the loader
    ATTENTION_TRIES = 11
    START_BAUD = 9600
    ACK = 0x06
    NAK = 0x15
    EOT = 0x04
    BUSY = 0x41
    LOCKED = 0x7F
    REPLY_TIME = 0.5
    VENDOR = b'RIM\0'
    INTERFACE = b'\x23\0\0\0\0\0\x01\0'
    KEY_SIZE = 2
    FLASH_TYPES = (0x4F, 0x5056)        #!< a 957 with boot code 1.0.13.0 answers 79, its number of sectors

    def __init__(self, line, baud=DEFAULT_BAUD):
        super().__init__(line, baud)
        self.connected = False

    def _command(self, letter):
        if letter not in self.LETTERS:
            raise ValueError(f'command {letter!r} is not used here')
        self.line.write(bytes([1, ord(letter), self.EOT]))

    def _reply(self, timeout=REPLY_TIME):
        data = self.line.read(1, timeout)
        return data[0] if data else None

    def _ask(self, letter):
        self._command(letter)
        answer = self._reply()
        if answer == self.LOCKED:
            raise LinkError('the handheld has a password: switch it off in its Options first')
        return answer

    def _exactly(self, count, timeout=REPLY_TIME):
        data = self.line.read(count, timeout)
        if len(data) != count:
            raise LinkError(f'{len(data)} of {count} bytes received')
        return data

    def open(self):
        if not self.line.device_present():
            raise LinkError('no handheld in the cradle (DSR is off)')
        self.line.settle()
        self.line.set_baud(self.START_BAUD)
        self._attention()
        self._introduce()
        try:
            self.about['boot code'] = boot_version(self.read_block(BOOT_INFO, BOOT_INFO_SIZE))
        except FlashError as error:
            raise LinkError(str(error)) from error
        if self._ask('I') != self.ACK:
            raise LinkError('the handheld does not tell its flash type')
        flash_type = struct.unpack('<H', self._exactly(2))[0]
        if flash_type not in self.FLASH_TYPES:
            raise LinkError(f'flash type 0x{flash_type:04x} is not that of a 957')

    def _attention(self):
        for _ in range(self.ATTENTION_TRIES):
            self.line.write(self.ATTENTION)
            answer = self._reply()
            if answer == self.BUSY:
                raise LinkError('the handheld refuses to start the loader now')
            if answer != self.ACK:
                continue
            self.connected = True
            # A rate of 0 must be refused; this shows that the loader listens
            if self._rate(0) != self.NAK:
                continue
            if self._rate(self.baud) != self.ACK:
                raise LinkError(f'{self.baud} bit/s refused')
            time.sleep(0.05)
            self.line.set_baud(self.baud)
            return
        raise LinkError('the handheld does not answer: is it on and in the cradle?')

    def _rate(self, baud):
        self._command('B')
        answer = self._reply()
        while answer not in (self.EOT, None):
            answer = self._reply()
        if answer is None:
            return None
        self.line.write(struct.pack('<I', baud))
        return self._reply()

    def _introduce(self):
        if self._ask('U') == self.ACK:
            self.line.write(self.VENDOR)
            if self._reply() != self.ACK:
                raise LinkError('the loader refuses the vendor name')
            self._exactly(self.KEY_SIZE)
        if self._ask('v') == self.ACK:
            self.line.write(self.INTERFACE)
            if self._reply() != self.ACK:
                raise LinkError('the loader wants another interface version')

    def read_block(self, address, count):
        check_range(address, count)
        refusals = 0
        for attempt in range(TRIES):
            if attempt:
                self.repeats += 1
                self.line.settle()
            answer, data = self._read_once(address, count)
            if data is not None:
                return data
            refusals = refusals + 1 if answer == self.NAK else 0
            if refusals == REFUSALS:
                raise Refused(f'0x{address:x} refused')
        raise LinkError(f'no good answer for 0x{address:x}')

    def _read_once(self, address, count):
        """Ask once. Returns the last answer byte, and the data or None."""
        answer = self._ask('R')
        if answer == self.ACK:
            self.line.write(struct.pack('<IH', address, count))
            answer = self._reply()
        if answer != self.ACK:
            return answer, None
        data = self.line.read(count + 2, self.REPLY_TIME)
        if len(data) != count + 2 or crc16(data[:count]) != struct.unpack_from('<H', data, count)[0]:
            return answer, None
        return answer, data[:count]

    def checksum(self, address, count):
        """CRC-32 computed by the handheld, or None when its loader has no such command."""
        check_range(address, count)
        for _ in range(TRIES):
            answer = self._ask('V')
            if answer == self.NAK:
                return None
            if answer == self.ACK:
                self.line.write(struct.pack('<II', address, count))
                if self._reply(2 + count / 32000) == self.ACK:
                    data = self.line.read(CRC32_SIZE, self.REPLY_TIME)
                    if len(data) == CRC32_SIZE:
                        return struct.unpack('<I', data)[0]
            self.line.settle()
        raise LinkError(f'no checksum for 0x{address:x}')

    def close(self):
        """Leave the loader: the handheld starts its software again."""
        if self.connected:
            self.connected = False
            self.line.settle()
            self._command('X')
            self._reply()
        self.line.set_dtr(False)


REVERSED = bytes(int(f'{value:08b}'[::-1], 2) for value in range(256))


def crc16(data):
    """CRC-16 CCITT, least significant bit first, start value 0, no final inversion."""
    # crc_hqx takes the most significant bit first, so the bits of each byte are turned round
    value = binascii.crc_hqx(data.translate(REVERSED), 0)
    return REVERSED[value & 0xFF] << 8 | REVERSED[value >> 8]


class ProgramLink(Link):
    """flashcopy.dll on the handheld.

    A frame is "FD", a type, a sequence number (16 bits), an address and a length (32 bits each), the
    payload, and the CRC-32 (the usual one) of all that. In a request the length is the number of bytes
    wanted and there is no payload. In an answer it is the length of the payload.
    """
    NAME = 'program'
    BLOCK = 1024
    MAGIC = b'FD'
    HEADER = struct.Struct('<2scHII')
    INFO = struct.Struct('<HHII')       #!< program version, largest block, start and end of the range
    VERSION = 1
    WAIT = 120                  #!< time for the user to start the program (s)
    REPLY_TIME = 1.0
    CHECKSUM_TIME = 20.0

    def __init__(self, line, baud=DEFAULT_BAUD):
        super().__init__(line, baud)
        self.sequence = 0
        self.opened = False

    def open(self):
        self.line.set_baud(self.baud)
        print('start "Flash Copy" on the handheld and press S')
        end = time.monotonic() + self.WAIT
        answer = None
        while not answer:
            if time.monotonic() > end:
                raise LinkError('the program on the handheld does not answer')
            answer = self._request(b'I', 0, 0, self.INFO.size, self.REPLY_TIME)
        self.opened = True
        if len(answer[1]) != self.INFO.size:
            raise LinkError('unknown answer of the program on the handheld')
        version, block, start, stop = self.INFO.unpack(answer[1])
        if (version, start, stop) != (self.VERSION, FLASH_START, FLASH_END) or block < self.BLOCK:
            raise LinkError('the program on the handheld has another version or range')
        self.about['program'] = str(version)

    def _request(self, kind, address, count, size, timeout):
        """Send a request and return (type, payload) of its answer, or None."""
        self.sequence = (self.sequence + 1) & 0xFFFF
        frame = self.HEADER.pack(self.MAGIC, kind, self.sequence, address, count)
        self.line.write(frame + struct.pack('<I', zlib.crc32(frame)))
        answer = self._frame(size, timeout)
        if answer is None:
            return None
        answer_kind, sequence, answer_address, payload = answer
        if answer_kind == b'q':
            self.opened = False
            raise Cancelled('stopped on the handheld')
        if sequence != self.sequence or answer_address != address:
            return None
        return answer_kind, payload

    def _frame(self, size, timeout):
        """The next good frame, with up to size bytes of payload, or None."""
        data = self.line.read(self.HEADER.size, timeout)
        while True:
            start = data.find(self.MAGIC)
            if start < 0:
                return None
            data = data[start:]
            need = self.HEADER.size
            if len(data) >= need:
                _, kind, sequence, address, length = self.HEADER.unpack_from(data)
                if length > size:
                    data = data[len(self.MAGIC):]
                    continue
                need += length + CRC32_SIZE
                if len(data) >= need:
                    break
            more = self.line.read(need - len(data), 0.2)
            if not more:
                return None
            data += more
        body, crc = data[:need - CRC32_SIZE], data[need - CRC32_SIZE:need]
        if struct.pack('<I', zlib.crc32(body)) != crc:
            return None
        return kind, sequence, address, body[self.HEADER.size:]

    def _ask(self, kind, address, count, size, timeout):
        check_range(address, count)
        for attempt in range(TRIES):
            if attempt:
                self.repeats += 1
                self.line.settle()
            answer = self._request(kind, address, count, size, timeout)
            if answer and answer[0] == b'x':
                raise Refused(f'0x{address:x} refused')
            if answer and answer[0] == kind.lower() and len(answer[1]) == size:
                return answer[1]
        raise LinkError(f'no good answer for 0x{address:x}')

    def read_block(self, address, count):
        return self._ask(b'R', address, count, count, self.REPLY_TIME)

    def checksum(self, address, count):
        """CRC-32 computed by the handheld."""
        answer = self._ask(b'K', address, count, CRC32_SIZE, self.CHECKSUM_TIME)
        return struct.unpack('<I', answer)[0]

    def close(self):
        """Tell the program that the copy is over; it closes its serial port."""
        if self.opened:
            self.opened = False
            self.line.settle()
            self._request(b'E', 0, 0, 0, self.REPLY_TIME)
        self.line.set_dtr(False)


LINKS = {link.NAME: link for link in (LoaderLink, ProgramLink)}
