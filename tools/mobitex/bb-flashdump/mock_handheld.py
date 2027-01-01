"""Simulated handhelds on a pseudo terminal for the tests: the loader and the program flashcopy.dll."""
import contextlib
import os
import struct
import threading
import time
import tty
import zlib

import flash
import links

FRAME_HEADER = 13       #!< a request of the computer to flashcopy.dll, without its CRC
REQUEST_SIZE = 17


def entry(files, free, programs, fixed):
    """A valid entry of the allocation log."""
    raw = bytearray(struct.pack('<12I', flash.ENTRY_MAGIC, 0, files, free, programs, fixed, 0, 0, 0, 0, 0,
                                flash.ENTRY_VALID))
    struct.pack_into('<I', raw, 40, flash.entry_sum(raw))
    return raw


def module(name, start, body, following):
    """A module as it stands in the flash, with its name in an export directory."""
    text = name.encode() + b'\0'
    data = bytearray(struct.pack('<10I', 0, 0, 0, start + 40, 0, 0, 0, 0, 0, 0) + text + body)
    data += b'\0' * (-len(data) % 4)
    mark = start + len(data)
    data += struct.pack('<9I', 1, 0, 1 << 16 | 23, 2 << 16 | 1, 0, 0, 0, flash.EXTENSION_SIZE, mark)
    header = [flash.BLANK] * 18
    header[0], header[5], header[6] = following, flash.crc32_raw(data[:-flash.EXTENSION_SIZE]), start
    header[11], header[12], header[17] = start, 40, mark + flash.EXTENSION_SIZE
    return data + struct.pack('<18I', *header)


def sample_flash():
    """A whole flash with made-up file data, two modules and the description of the boot code."""
    data = bytearray(b'\xff' * flash.FLASH_SIZE)

    def put(address, part):
        data[address - flash.FLASH_START:address - flash.FLASH_START + len(part)] = part
    for address in range(flash.FLASH_START, 0x3E00000, flash.SECTOR):
        put(address, struct.pack('<16I', *(address * 7 + i for i in range(16))) * 1000)
    top = flash.FIXED_START
    modules = ('SYSTEM.EXE', b'\x90\x12' * 1000, False), ('Program.dll', b'\x55\x8b' * 800, True)
    for name, body, last in modules:
        start = top - len(module(name, 0, body, 0))
        put(start, module(name, start, body, 0 if last else start - flash.HEADER_SIZE))
        top = start
    put(flash.ALLOCATION_LOG, entry(flash.FLASH_START, 0x3E60000, 0x3E60000, flash.FIXED_START))
    info = bytearray(flash.BOOT_INFO_SIZE)
    info[:len(flash.BOOT_INFO_MAGIC)] = flash.BOOT_INFO_MAGIC
    struct.pack_into('<H', info, flash.BOOT_VERSION_OFFSET, 0x10D0)
    put(flash.BOOT_INFO, info)
    return data


class Handheld(threading.Thread):
    """One end of a pseudo terminal; the computer opens self.device. faults changes answers."""

    def __init__(self, data, faults=None):
        super().__init__(daemon=True)
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.device = os.ttyname(self.slave)
        self.data = data
        self.faults = faults
        self.blocks = 0
        self.reads = []                 #!< all addresses read, with their lengths
        self.refuse = range(0)          #!< addresses the handheld does not read
        self.has_checksum = True
        self.after_block = None

    def run(self):
        with contextlib.suppress(OSError):
            self.serve()

    def serve(self):
        raise NotImplementedError

    def take(self, count):
        data = b''
        while len(data) < count:
            data += os.read(self.master, count - len(data))
        return data

    def send(self, data):
        view = memoryview(data)
        while view:
            view = view[os.write(self.master, view):]

    def send_block(self, answer):
        """Send the answer to a read, damaged or dropped as the test wants."""
        self.blocks += 1
        self.send(self.faults(self.blocks, answer) if self.faults else answer)
        if self.after_block:
            self.after_block(self)

    def memory(self, address, count):
        self.reads.append((address, count))
        offset = address - flash.FLASH_START
        return bytes(self.data[offset:offset + count])

    def checksum_of(self, address, count):
        offset = address - flash.FLASH_START
        return struct.pack('<I', flash.crc32_raw(self.data[offset:offset + count]))


class MockLoader(Handheld):
    """The loader in the boot code. Commands other than those for reading are recorded and refused."""

    def __init__(self, data, faults=None, locked=False, flash_type=0x5056):
        super().__init__(data, faults)
        self.locked = locked
        self.flash_type = flash_type
        self.commands = []

    def serve(self):
        window = bytes(4)
        while True:
            window = window[1:] + self.take(1)
            if window == links.LoaderLink.ATTENTION:
                self.send(b'\x06')
            elif window[1] == 1 and window[3] == links.LoaderLink.EOT:
                letter = chr(window[2])
                window = bytes(4)
                self.commands.append(letter)
                self.command(letter)

    def command(self, letter):
        if self.locked and letter in 'RIV':
            self.send(b'\x7f')
            return
        handlers = {'B': self.rate, 'U': self.vendor, 'R': self.read, 'I': self.type, 'V': self.checksum}
        if letter in handlers and (letter != 'V' or self.has_checksum):
            handlers[letter]()
        else:
            self.send(b'\x06' if letter == 'X' else b'\x15')

    def rate(self):
        self.send(b'\x04')
        self.send(b'\x06' if any(self.take(4)) else b'\x15')

    def vendor(self):
        self.send(b'\x06')
        self.take(4)
        self.send(b'\x06\x34\x12')

    def type(self):
        self.send(b'\x06' + struct.pack('<H', self.flash_type))

    def read(self):
        self.send(b'\x06')
        address, count = struct.unpack('<IH', self.take(6))
        if address in self.refuse:
            self.send(b'\x15')
            return
        data = self.memory(address, count)
        self.send_block(b'\x06' + data + struct.pack('<H', links.crc16(data)))

    def checksum(self):
        self.send(b'\x06')
        self.send(b'\x06' + self.checksum_of(*struct.unpack('<II', self.take(8))))


class MockProgram(Handheld):
    """flashcopy.dll."""

    def serve(self):
        window = bytes(REQUEST_SIZE)
        while True:
            window = window[1:] + self.take(1)
            if window.startswith(b'FD') and \
                    struct.pack('<I', zlib.crc32(window[:FRAME_HEADER])) == window[FRAME_HEADER:]:
                self.answer(*struct.unpack('<2scHII', window[:FRAME_HEADER])[1:])

    def answer(self, kind, sequence, address, length):
        payload = b''
        reply = kind.lower()
        if kind == b'I':
            payload = struct.pack('<HHII', 1, 1024, flash.FLASH_START, flash.FLASH_END)
        elif kind == b'R' and address in self.refuse:
            reply = b'x'
        elif kind == b'R':
            payload = self.memory(address, length)
        elif kind == b'K':
            payload = self.checksum_of(address, length)
        frame = self.frame(reply, sequence, address, payload)
        if kind == b'R':
            self.send_block(frame)
        else:
            self.send(frame)

    @staticmethod
    def frame(reply, sequence, address, payload):
        frame = struct.pack('<2scHII', b'FD', reply, sequence, address, len(payload)) + payload
        return frame + struct.pack('<I', zlib.crc32(frame))

    def press_stop(self):
        """What the handheld sends when the user presses Q."""
        self.send(self.frame(b'q', 0, 0, b''))
        time.sleep(0.01)
