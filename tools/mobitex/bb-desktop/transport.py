"""The serial line to the cradle: 8 data bits, no parity, 1 stop bit, no flow control."""
import time

import serial

DSR_WAIT = 1.5  # time the handheld has to raise DSR after DTR (s)
DSR_TRIES = 3  # times DTR is switched off and on
DTR_OFF_TIME = 0.5  # s
BITS_PER_BYTE = 10  # start bit, 8 data bits, stop bit


class LinkError(Exception):
    """The handheld did not answer, or answered something the protocol does not allow."""


class SerialLine:
    """A serial port. On a pseudo terminal, which has no modem lines, pass modem_lines=False."""

    def __init__(self, device, modem_lines=True, trace=None):
        self.modem_lines = modem_lines
        self.trace = trace
        self.port = serial.Serial(None, baudrate=9600, timeout=0, exclusive=True)
        if modem_lines:
            self.port.dtr = False
        self.port.port = device
        self.port.open()

    def close(self):
        self.port.close()

    def set_dtr(self, state):
        """DTR on tells the handheld that a computer wants to talk."""
        if self.modem_lines:
            self.port.dtr = state

    def device_present(self, tries=DSR_TRIES):
        """True when the handheld in the cradle drives DSR. Always true without modem lines.

        The handheld drives DSR 0.5 s after DTR goes on, and only for 2 s when it receives nothing.
        """
        if not self.modem_lines:
            return True
        for _ in range(tries):
            self.port.dtr = False
            time.sleep(DTR_OFF_TIME)
            self.port.dtr = True
            end = time.monotonic() + DSR_WAIT
            while time.monotonic() < end:
                if self.port.dsr:
                    return True
                time.sleep(0.02)
        return False

    def set_baud(self, baud):
        self.port.flush()
        self.port.baudrate = baud

    def purge(self):
        """Drop everything received and not read yet."""
        self.port.reset_input_buffer()

    def write(self, data):
        if self.trace:
            self.trace('>', data)
        self.port.write(data)

    def read(self, count, timeout):
        """Read up to count bytes; returns fewer when timeout (s) passes without the rest."""
        data = bytearray()
        end = time.monotonic() + timeout + count * BITS_PER_BYTE / self.port.baudrate
        while len(data) < count:
            left = end - time.monotonic()
            if left <= 0:
                break
            self.port.timeout = left
            data += self.port.read(count - len(data))
        if self.trace and data:
            self.trace('<', bytes(data))
        return bytes(data)


def hex_trace(stream):
    """A trace function for SerialLine: one line with the direction and the bytes in hex."""
    def write(direction, data):
        print(direction, data.hex(' '), file=stream, flush=True)
    return write
