"""The desktop link: framing, login and channels of the handheld software over the cradle.

A frame is D9 AE FB, flags, channel, length (16 bits, big-endian), data, an inverted CRC-16 (low byte
first) over all of that, and BF EA 9D. The receiver answers each frame with ACK or NAK. A short frame
with flags 41 carries a 16-bit status in place of channel and data, and is not acknowledged.
"""
import struct
import time

from checksums import crc16
from transport import LinkError

START = b'\xd9\xae\xfb'
END = b'\xbf\xea\x9d'
WAKE = START + b'\xcf' + END  # makes the handheld software open its serial port for the desktop

FLAG_DATA = 0x40
FLAG_MORE = 0x20  # the message goes on in the next frame
FLAG_STATUS = 0x41
TYPE_MASK = 0x43

ACK = b'\x06'
NAK = b'\x15'
CRC_START = 0xFFFF
MAX_DATA = 1024  # largest data part of a frame

START_BAUD = 9600
DEFAULT_BAUD = 115200
BAUD_RATES = (9600, 19200, 38400, 57600, 115200)
WAKE_TRIES = 10
WAKE_TIME = 1.0  # time between two wake patterns (s)
QUIET_TIME = 0.3  # silence that ends the answer to WAKE (s)
DTR_TIME = 1.0  # time the handheld needs to see a change of DTR (s)
BAUD_TIME = 0.1  # pause before the first frame at the new rate (s)
REPLY_TIME = 30.0  # time for an answer; the handheld may search its flash (s)
ACK_TIME = 3.0
SEND_TRIES = 4

SESSION = 0  # channel of the login
LOGIN = 0x11  # login request; the answer tells if a password is needed
LOGIN_FIXED = 15  # bytes of the login answer before the password part
CHALLENGE_SIZE = 20  # random bytes in the login answer of a locked handheld

STATUS_OK = 0
STATUS_NO_RECORD = 7
STATUS_WRONG_PASSWORD = 0x8006
STATUS_TEXT = {
    1: 'no database is open', 2: 'malformed request', 5: 'unknown command', 6: 'no such database',
    STATUS_NO_RECORD: 'no such record', 8: 'the handheld could not do it',
    0x8000: 'not supported', 0x8002: 'session closed', 0x8003: 'timeout',
    0x8004: 'too many errors on the line', 0x8005: 'no such service',
    STATUS_WRONG_PASSWORD: 'wrong password', 0x8007: 'login refused',
}


class DesktopError(LinkError):
    """The handheld refused a desktop request; status is its 16-bit answer, if it gave one."""

    def __init__(self, text, status=None):
        super().__init__(text)
        self.status = status


class DesktopLocked(DesktopError):
    """The handheld has a password and none, or a wrong one, was given."""


def status_text(status):
    return f'{STATUS_TEXT.get(status, "error")} (0x{status:04x})'


def make_frame(channel, data, more=False):
    """One data frame, ready to send."""
    flags = FLAG_DATA | (FLAG_MORE if more else 0)
    body = START + struct.pack('>BBH', flags, channel, len(data)) + data
    return body + struct.pack('<H', crc16(body, CRC_START) ^ 0xFFFF) + END


def make_status(status):
    return START + struct.pack('>BH', FLAG_STATUS, status) + END


def parse_channels(data):
    """Service list: for each one the length of its name, its channel and the name."""
    channels, at = {}, 0
    while at + 2 <= len(data):
        size, channel = data[at], data[at + 1]
        channels[data[at + 2:at + 2 + size].decode('latin-1')] = channel
        at += 2 + size
    return channels


class Login:
    """What the handheld tells before the login."""

    def __init__(self, data):
        try:
            self.version = tuple(data[1:4])
            self.address, self.baud, self.max_data = struct.unpack_from('>IIH', data, 5)
            self.locked = data[LOGIN_FIXED] != 0
            self.attempts = data[LOGIN_FIXED + 1 + CHALLENGE_SIZE] if self.locked else None
        except (struct.error, IndexError) as error:
            raise DesktopError('the login answer is too short') from error


class FrameReader:
    """Reads frames from the line and acknowledges the data frames."""

    def __init__(self, line):
        self.line = line

    def next_message(self):
        """Return (FLAG_STATUS, status) or (FLAG_DATA, data); data messages are confirmed."""
        data = b''
        while True:
            flags = self._find_start()
            if flags & TYPE_MASK == FLAG_STATUS:
                status = struct.unpack('>H', self._read(2))[0]
                self._skip_end()
                return FLAG_STATUS, status
            part = self._read_data(flags)
            if part is None:
                self.line.write(NAK)
                continue
            self.line.write(ACK)
            data += part
            if not flags & FLAG_MORE:
                self.line.write(make_status(STATUS_OK))
                return FLAG_DATA, data

    def _read_data(self, flags):
        """The data part of a frame, or None when its checksum is wrong."""
        head = self._read(3)
        size = struct.unpack_from('>H', head, 1)[0]
        if size > MAX_DATA:
            return None
        data = self._read(size)
        check = struct.unpack('<H', self._read(2))[0] ^ 0xFFFF
        self._skip_end()
        return data if crc16(START + bytes([flags]) + head + data, CRC_START) == check else None

    def _find_start(self):
        seen = b''
        while seen != START:
            seen = (seen + self._read(1))[-len(START):]
        return self._read(1)[0]

    def _skip_end(self):
        """A wrong password status has one more byte before the end mark."""
        seen = b''
        while seen[-len(END):] != END:
            seen += self._read(1)
            if len(seen) > len(END) + 1:
                raise DesktopError('a frame without an end mark')

    def _read(self, count):
        data = self.line.read(count, REPLY_TIME)
        if len(data) != count:
            raise DesktopError('the handheld stopped answering')
        return data


class DesktopLink:
    """One session. Use as a context manager: leaving it closes the session on the handheld."""

    def __init__(self, line, baud=DEFAULT_BAUD, password=None):
        self.line = line
        self.reader = FrameReader(line)
        self.baud = baud
        self.password = password
        self.channels = {}
        self.login = None

    def __enter__(self):
        try:
            self.connect()
        except BaseException:
            self.close()
            raise
        return self

    def __exit__(self, *exc):
        self.close()

    def connect(self):
        if self.baud not in BAUD_RATES:
            raise DesktopError(f'{self.baud} bit/s is not possible')
        self._wake()
        self._login()

    def close(self):
        """DTR off ends the session; the handheld closes its serial port."""
        self.line.set_dtr(False)

    def _wake(self):
        """The handheld opens its port when it sees the wake pattern after DTR has gone on."""
        self.line.set_baud(START_BAUD)
        self.line.set_dtr(False)
        time.sleep(DTR_TIME)
        self.line.set_dtr(True)
        time.sleep(DTR_TIME)
        for _ in range(WAKE_TRIES):
            self.line.purge()
            self.line.write(WAKE)
            if self.line.read(len(START), WAKE_TIME) == START:
                while self.line.read(1, QUIET_TIME):
                    pass
                return
        raise DesktopError('no answer: is the handheld on, in the cradle and at its home screen?')

    def _login(self):
        self._send(SESSION, bytes([LOGIN]))
        self.login = Login(self._receive())
        self._expect_ok()
        if self.login.locked and not self.password:
            raise DesktopLocked(f'the handheld has a password, {self.login.attempts} attempts left: '
                                'give it with --ask-password')
        request = struct.pack('>IH', self.baud, MAX_DATA)
        if self.login.locked:
            request += self.password.encode('latin-1') + b'\0'
        self._send(SESSION, request)
        self.channels = parse_channels(self._receive())
        self._expect_ok()
        self.line.set_baud(self.baud)
        time.sleep(BAUD_TIME)

    def request(self, service, data):
        """Send one message to a service by name and return the messages it answers with."""
        if service not in self.channels:
            raise DesktopError(f'the handheld has no service "{service}"')
        self._send(self.channels[service], data)
        replies = []
        while True:
            kind, value = self.reader.next_message()
            if kind == FLAG_DATA:
                replies.append(value)
            elif value == STATUS_OK:
                return replies
            else:
                raise DesktopError(status_text(value), value)

    def _send(self, channel, data):
        for at in range(0, len(data), MAX_DATA):
            self._send_frame(make_frame(channel, data[at:at + MAX_DATA], at + MAX_DATA < len(data)))

    def _send_frame(self, frame):
        for _ in range(SEND_TRIES):
            self.line.write(frame)
            answer = self.line.read(1, ACK_TIME)
            if answer == ACK:
                return
            if answer != NAK:
                break
            self.line.purge()
        raise DesktopError('the handheld does not accept a frame')

    def _expect_ok(self):
        kind, value = self.reader.next_message()
        if kind != FLAG_STATUS:
            raise DesktopError('data in place of a status')
        self._check(value)

    def _receive(self):
        kind, value = self.reader.next_message()
        if kind == FLAG_STATUS:
            self._check(value)
            raise DesktopError('a status in place of data')
        return value

    @staticmethod
    def _check(status):
        if status == STATUS_WRONG_PASSWORD:
            raise DesktopLocked(status_text(status), status)
        if status != STATUS_OK:
            raise DesktopError(status_text(status), status)
