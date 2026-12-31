#!/usr/bin/env python3
"""palm-ident.py: read and set the Mobitex identity and server key of a Palm VII, VIIx or i705 over HotSync.

Pure Python (standard library only): the HotSync protocol stacks (serial: SLP framing, PADP packets, CMP
handshake; USB: NetSync packets and their handshake; DLP over both) are implemented here, and the Palm's
own system calls are run through DLP RPC, so nothing has to be installed on the Palm. Palm OS 3.x (the
Palm VII 3.2, the VIIx 3.5) and 4.1 (the i705).

  palm-ident.py [-p /dev/ttyUSB0 | -p usb] [-b 57600] COMMAND
    -p usb               a Palm on USB (the i705's cradle), through the Linux kernel's visor driver; its
                         ports exist only during a HotSync, so they are waited for
    info                 everything below at once, plus ROM tokens, system and user info, batteries
    read                 radio identity ('rdio' #3: MAN, network id), 'inet' IP / UN / it
    read-key             the server key 'SECU' 'PK' (none: the Palm's built-in Palm.Net key)
    set-key HEX|FILE     install our server key: the 54-byte Key2 record as hex, or a key file of
                         elaine/palmsec.py genkey (its public part is used)
    del-key              remove it: back to the built-in Palm.Net key
    activate MAN [USER]  Palm VII, VIIx: write a MAN (and the user name) directly (a test shortcut: Activate
                         over the air is the proper way)
    activate MAN ADDRESS Palm i705: write the MAN, the user number (the MAN) and the e-mail address, as its
                         Activate program stores them
    deactivate           MAN 0 and no user name, on the Palm i705 also no user number and no address: the unit
                         is as before its first activation; the server key stays
    restore FILE         write back what activate or deactivate saved: both first save the activation of the
                         unit into activation-<MAN>-<time>.json in the current directory
    del-download         Palm i705: delete the "Activation Download" database that an interrupted activation
                         leaves (Activate then shows "Download Error"). The Palm opens it at each soft reset
                         and then cannot delete it: hold the scroll-up button during a reset, which
                         starts the Palm without its applications, run this, then soft-reset
    battery              transmitter (NiCd) and AAA voltages
    clock                the Palm's date and time, how far they are from this computer's, and its time zone
    set-clock [TIME [ZONE]]
                         set them: TIME is "now" (the default) or "2026-12-31 16:20[:00]", ZONE a name as
                         Europe/Kyiv or an offset as GMT+02:00 (default: this computer's). Palm OS 3 keeps
                         no time zone: only the date and time are set there
Every command waits for the HotSync button (cradle or cable) and ends the HotSync session itself.
set-key and del-key also delete the RAM database "Local Security Database", where the Security
Library keeps the key it used last (it would otherwise go on using the old one).
set-key and activate also set the Palm's clock and time zone to this computer's.
"""
import argparse
import datetime
import glob
import json
import os
import select
import signal
import struct
import sys
import termios
import time
import zoneinfo
from typing import NamedTuple


class ProtocolError(Exception):
    pass


# ---------------------------------------------------------------- serial port

BAUDS = {9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400, 57600: termios.B57600,
         115200: termios.B115200}
START_BAUD = 9600             # every serial HotSync starts at this rate
READ_CHUNK = 4096
# the fields of termios.tcgetattr()
TERMIOS_IFLAG, TERMIOS_OFLAG, TERMIOS_CFLAG, TERMIOS_LFLAG = range(4)
TERMIOS_ISPEED, TERMIOS_OSPEED, TERMIOS_CC = range(4, 7)


class Port:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        self.ahead = b''            # read by peek()
        self.set_speed(START_BAUD)

    def set_speed(self, baud):
        """Raw 8-bit mode at baud bit/s"""
        attributes = termios.tcgetattr(self.fd)
        attributes[TERMIOS_IFLAG] = 0
        attributes[TERMIOS_OFLAG] = 0
        attributes[TERMIOS_CFLAG] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attributes[TERMIOS_LFLAG] = 0
        attributes[TERMIOS_ISPEED] = attributes[TERMIOS_OSPEED] = BAUDS[baud]
        attributes[TERMIOS_CC][termios.VMIN] = 0
        attributes[TERMIOS_CC][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attributes)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def write(self, data):
        while data:
            n = os.write(self.fd, data)
            data = data[n:]
        termios.tcdrain(self.fd)

    def read(self, n, timeout):
        """Up to n bytes; b'' after timeout seconds without any."""
        if self.ahead:
            data, self.ahead = self.ahead[:n], self.ahead[n:]
            return data
        r, _, _ = select.select([self.fd], [], [], timeout)
        return os.read(self.fd, n) if r else b''

    def peek(self, timeout):
        """The next byte, which read() returns again; b'' after timeout seconds without any."""
        if not self.ahead:
            self.ahead = self.read(READ_CHUNK, timeout)
        return self.ahead[:1]

    def close(self):
        os.close(self.fd)


USB_PORT = 'usb'              # the port name that stands for a Palm on USB
USB_VENDOR_PALM = '0830'
USB_POLL_S = 0.2


def usb_ports():
    """The serial ports of the Palms on USB (the visor driver makes two for each)"""
    ports = []
    for tty in sorted(glob.glob('/sys/class/tty/ttyUSB*')):
        try:
            with open(os.path.join(os.path.realpath(tty + '/device'), '..', '..', 'idVendor')) as vendor:
                if vendor.read().strip() == USB_VENDOR_PALM:
                    ports.append('/dev/' + os.path.basename(tty))
        except OSError:
            pass                    # not a USB device, or gone meanwhile
    return ports


def talking_port(paths, deadline):
    """The first of these ports on which the Palm sends something, or None when they go away"""
    ports = []
    try:
        ports = [Port(path) for path in paths]
        while time.monotonic() < deadline:
            ready, _, _ = select.select([port.fd for port in ports], [], [], USB_POLL_S)
            for port in ports:
                if port.fd in ready:
                    if not port.peek(0):
                        return None
                    ports.remove(port)
                    return port
            if not all(os.path.exists(path) for path in paths):
                return None
        return None
    except (OSError, termios.error):
        return None
    finally:
        for port in ports:
            port.close()


def open_usb(timeout):
    """The port of a Palm on USB, once a HotSync has made it and the Palm sends on it"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        paths = usb_ports()
        port = talking_port(paths, deadline) if paths else None
        if port:
            return port
        time.sleep(USB_POLL_S)
    raise ProtocolError('no HotSync from a Palm on USB')


# ---------------------------------------------------------------- SLP framing

CRC_POLY = 0x1021             # CRC-16-CCITT, from 0, most significant bit first


def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ CRC_POLY) if crc & 0x8000 else crc << 1
        crc &= 0xFFFF
    return crc


SLP_SOCK_DLP, SLP_TYPE_PADP, SLP_TYPE_LOOP = 3, 2, 3
SLP_SIGNATURE = b'\xbe\xef\xed'
SLP_HEADER_BYTES = 10         # signature, destination, source, type, size (2), transaction id, checksum
SLP_CRC_BYTES = 2


class SlpHeader(NamedTuple):
    kind: int
    size: int
    txid: int


def slp_header(data):
    """The header at the start of data, or None if its checksum is wrong"""
    if sum(data[:SLP_HEADER_BYTES - 1]) & 0xFF != data[SLP_HEADER_BYTES - 1]:
        return None
    return SlpHeader(data[5], struct.unpack('>H', data[6:8])[0], data[8])


class SLP:
    def __init__(self, port, debug=False):
        self.port, self.debug, self.buf = port, debug, b''

    def send(self, txid, body, typ=SLP_TYPE_PADP):
        header = SLP_SIGNATURE + bytes([SLP_SOCK_DLP, SLP_SOCK_DLP, typ])
        header += struct.pack('>HB', len(body), txid)
        header += bytes([sum(header) & 0xFF])
        pkt = header + body
        pkt += struct.pack('>H', crc16(pkt))
        if self.debug:
            print('  SLP tx', pkt.hex(), file=sys.stderr)
        self.port.write(pkt)

    def _fill(self, n, deadline):
        while len(self.buf) < n:
            left = deadline - time.monotonic()
            if left <= 0:
                return False
            self.buf += self.port.read(READ_CHUNK, left)
        return True

    def _packet(self, deadline):
        """The next packet whose header checks out (CRC not yet checked), or None at the deadline"""
        while True:
            if not self._fill(len(SLP_SIGNATURE), deadline):
                return None
            i = self.buf.find(SLP_SIGNATURE)
            if i < 0:
                self.buf = self.buf[-(len(SLP_SIGNATURE) - 1):]
                continue
            self.buf = self.buf[i:]
            if not self._fill(SLP_HEADER_BYTES, deadline):
                return None
            header = slp_header(self.buf)
            if header is None:
                self.buf = self.buf[1:]                  # not a header: resynchronise
                continue
            length = SLP_HEADER_BYTES + header.size + SLP_CRC_BYTES
            if not self._fill(length, deadline):
                return None
            pkt, self.buf = self.buf[:length], self.buf[length:]
            return header, pkt

    def recv(self, timeout):
        """(type, txid, body) of the next good packet, or None after timeout seconds."""
        deadline = time.monotonic() + timeout
        while True:
            got = self._packet(deadline)
            if got is None:
                return None
            header, pkt = got
            if crc16(pkt[:-SLP_CRC_BYTES]) != struct.unpack('>H', pkt[-SLP_CRC_BYTES:])[0]:
                if self.debug:
                    print('  SLP rx bad CRC', pkt.hex(), file=sys.stderr)
                continue
            if self.debug:
                print('  SLP rx', pkt.hex(), file=sys.stderr)
            if header.kind == SLP_TYPE_LOOP:
                continue
            return header.kind, header.txid, pkt[SLP_HEADER_BYTES:-SLP_CRC_BYTES]


# ---------------------------------------------------------------- PADP packets, acks and fragments

PADP_DATA, PADP_ACK, PADP_TICKLE, PADP_ABORT = 1, 2, 4, 8
FL_FIRST, FL_LAST, FL_MEMERROR, FL_LONG = 0x80, 0x40, 0x20, 0x10
PADP_MTU = 1024
PADP_HEADER_MIN = 4
ACK_TIMEOUT_S = 4.0
SEND_RETRIES = 10
RECEIVE_TIMEOUT_S = 30.0
GOT_ACK, GOT_REPLY = 'ack', 'reply'


class PadpPacket(NamedTuple):
    kind: int
    flags: int
    size: int                 # of the whole message in a first fragment, else the offset
    data: bytes


def padp_packet(body):
    if body[1] & FL_LONG:
        return PadpPacket(body[0], body[1], struct.unpack('>I', body[2:6])[0], body[6:])
    return PadpPacket(body[0], body[1], struct.unpack('>H', body[2:4])[0], body[4:])


class PADP:
    pending = None            # a reply that came while an ack was awaited

    def __init__(self, slp):
        self.slp = slp
        self.long = False        # long size field (CMP_FL_LONG_PACKET_SUPPORT)

    def _header(self, typ, flags, size):
        if self.long:
            return struct.pack('>BBI', typ, flags | FL_LONG, size)
        return struct.pack('>BBH', typ, flags, size)

    def _ack(self, txid, flags, size):
        self.slp.send(txid, self._header(PADP_ACK, flags & ~FL_LONG, size))

    def _send_fragment(self, txid, pkt, last, timeout, retries):
        """True when the fragment is acknowledged, or the reply came for the last one"""
        for _ in range(retries):
            self.slp.send(txid, pkt)
            got = self._wait_ack(txid, timeout)
            if got == GOT_ACK or (got == GOT_REPLY and last):
                return got
        raise ProtocolError('no acknowledgement from the Palm')

    def send(self, txid, data, timeout=ACK_TIMEOUT_S, retries=SEND_RETRIES):
        """Send data (fragmented) and wait for each fragment's ack."""
        off, first = 0, True
        while True:
            chunk = data[off:off + PADP_MTU]
            last = off + len(chunk) >= len(data)
            flags = (FL_FIRST if first else 0) | (FL_LAST if last else 0)
            pkt = self._header(PADP_DATA, flags, len(data) if first else off) + chunk
            if self._send_fragment(txid, pkt, last, timeout, retries) == GOT_REPLY:
                return                  # the answer came, its ack was lost
            off += len(chunk)
            first = False
            if last:
                return

    def _wait_ack(self, txid, timeout):
        deadline = time.monotonic() + timeout
        while True:
            p = self.slp.recv(max(0.0, deadline - time.monotonic()))
            if p is None:
                return None
            _, rtxid, body = p
            if len(body) < PADP_HEADER_MIN:
                continue
            packet = padp_packet(body)
            if packet.kind == PADP_TICKLE:
                deadline = time.monotonic() + timeout
                continue
            if packet.kind == PADP_ACK and rtxid == txid:
                if packet.flags & FL_MEMERROR:
                    raise ProtocolError('the Palm is out of memory for this packet')
                return GOT_ACK
            if packet.kind == PADP_DATA and rtxid == txid:
                self.pending = p
                return GOT_REPLY

    def _next_packet(self, deadline):
        if self.pending:
            p, self.pending = self.pending, None
        else:
            p = self.slp.recv(max(0.0, deadline - time.monotonic()))
        if p is None:
            raise ProtocolError('the Palm does not answer')
        return p

    def recv(self, txid=None, timeout=RECEIVE_TIMEOUT_S):
        """Receive one (reassembled) data message; txid None = any. Returns (txid, data)."""
        data, want = b'', None
        deadline = time.monotonic() + timeout
        while True:
            _, rtxid, body = self._next_packet(deadline)
            if len(body) < PADP_HEADER_MIN:
                continue
            packet = padp_packet(body)
            if packet.kind == PADP_TICKLE:
                deadline = time.monotonic() + timeout
                continue
            if packet.kind == PADP_ABORT:
                raise ProtocolError('the Palm aborted the session')
            if packet.kind != PADP_DATA or (txid is not None and rtxid != txid):
                continue
            self._ack(rtxid, packet.flags, packet.size)
            if packet.flags & FL_FIRST:
                data, want = b'', packet.size
            elif want is None or packet.size != len(data):
                continue                    # a repeat of a fragment we have, or out of order
            data += packet.data
            if packet.flags & FL_LAST or len(data) >= want:
                return rtxid, data


# ---------------------------------------------------------------- NetSync packets (USB)

NET_DATA, NET_TICKLE = 1, 2
NET_HEADER = '>BBI'           # type, transaction id, size of the data
NET_HEADER_BYTES = 6
NET_SIZE_MAX = 0x100000
NET_WRITE_CHUNK = 4096        # the header and each such part of the data are written on their own
# the Palm's first packet can come without its header; its data then starts with this byte
NET_HELLO = 0x90
NET_HELLO_BYTES = 22
NET_LAST_TXID = 0xFE
# the desktop's two answers of the handshake, as Palm's own desktop software sends them
NET_ANSWER_1 = bytes.fromhex('12010000000000000020000000' '24ffffffff3c003c000000000000000000c0a8a51f04270000'
                             '000000000000000000000000')
NET_ANSWER_2 = bytes.fromhex('13010000000000000020000000' '20ffffffff003c003c00000000000000010000000000000000'
                             '0000000000000000')


class Net:
    """NetSync packets: a header and the data, without checksums or acknowledgements"""

    def __init__(self, port, debug=False):
        self.port, self.debug, self.txid = port, debug, 0

    def _read(self, n, deadline):
        data = b''
        while len(data) < n:
            left = deadline - time.monotonic()
            if left <= 0:
                raise ProtocolError('the Palm does not answer')
            data += self.port.read(n - len(data), left)
        return data

    def _packet(self, timeout=RECEIVE_TIMEOUT_S):
        """(transaction id, data) of the next data packet"""
        while True:
            kind, txid, size = struct.unpack(NET_HEADER,
                                             self._read(NET_HEADER_BYTES, time.monotonic() + timeout))
            if kind not in (NET_DATA, NET_TICKLE) or size > NET_SIZE_MAX:
                raise ProtocolError('no NetSync packet: type %d, %d bytes' % (kind, size))
            data = self._read(size, time.monotonic() + timeout)
            if self.debug:
                print('  NET rx', kind, txid, data.hex(), file=sys.stderr)
            if kind == NET_DATA:
                return txid, data

    def _send(self, data):
        if self.debug:
            print('  NET tx', self.txid, data.hex(), file=sys.stderr)
        self.port.write(struct.pack(NET_HEADER, NET_DATA, self.txid, len(data)))
        for at in range(0, len(data), NET_WRITE_CHUNK):
            self.port.write(data[at:at + NET_WRITE_CHUNK])

    def accept(self):
        """The handshake: the Palm speaks first, each answer carries the transaction id of its packet"""
        if self.port.peek(RECEIVE_TIMEOUT_S) == bytes([NET_HELLO]):
            self._read(NET_HELLO_BYTES, time.monotonic() + RECEIVE_TIMEOUT_S)
            self.txid = 1
        else:
            self.txid, _ = self._packet()
        for answer in (NET_ANSWER_1, NET_ANSWER_2):
            self._send(answer)
            self.txid, _ = self._packet()

    def exchange(self, data):
        self._send(data)
        _, answer = self._packet()
        self.txid = self.txid + 1 if self.txid < NET_LAST_TXID else 1
        return answer


# ---------------------------------------------------------------- CMP + DLP

CMP_WAKEUP, CMP_INIT = 1, 2
CMP_VERSION = 0x0101
CMP_MAJOR_VERSION = 1
CMP_WAKEUP_BYTES = 10
CMP_FL_CHANGE_BAUD = 0x80
CMP_FL_LONG_PACKETS = 0x10
WAKEUP_TIMEOUT_S = 120.0
BAUD_SWITCH_PAUSE_S = 0.05
FIRST_TXID, LAST_TXID = 1, 0xFE

DLP_READ_USER_INFO, DLP_READ_SYS_INFO, DLP_DELETE_DB = 0x10, 0x12, 0x1A
DLP_GET_TIME, DLP_SET_TIME = 0x13, 0x14
DLP_PROCESS_RPC, DLP_OPEN_CONDUIT, DLP_END_OF_SYNC = 0x2D, 0x2E, 0x2F
DLP_RESPONSE = 0x80           # set in the command byte of an answer
DLP_ARG_FIRST_ID = 0x20
DLP_ARG_WORD_SIZE = 0x80      # argument id flags: the size is 16 bits, or 32 bits
DLP_ARG_LONG_SIZE = 0x40
DLP_ARG_BYTE_LIMIT, DLP_ARG_WORD_LIMIT = 0x100, 0x10000   # argument sizes an 8- and a 16-bit field hold
DLP_ANSWER_HEADER_BYTES = 4   # command, argument count, error (2)


class DLPError(Exception):
    pass


class CmpWakeup(NamedTuple):
    flags: int
    version: int
    baud: int                 # the fastest rate the Palm offers, 0: none


def cmp_wakeup(data):
    if len(data) < CMP_WAKEUP_BYTES or data[0] != CMP_WAKEUP:
        raise ProtocolError('no CMP wakeup from the Palm: %s' % data.hex())
    return CmpWakeup(data[1], struct.unpack('>H', data[2:4])[0], struct.unpack('>I', data[6:10])[0])


def dlp_arguments(args):
    """The arguments of a DLP command (ids from 0x20), each with a size field as long as it needs"""
    body = b''
    for i, arg in enumerate(args):
        arg_id = DLP_ARG_FIRST_ID + i
        if len(arg) < DLP_ARG_BYTE_LIMIT:
            body += bytes([arg_id, len(arg)]) + arg
        elif len(arg) < DLP_ARG_WORD_LIMIT:
            body += bytes([arg_id | DLP_ARG_WORD_SIZE, 0]) + struct.pack('>H', len(arg)) + arg
        else:
            body += bytes([arg_id | DLP_ARG_LONG_SIZE, 0]) + struct.pack('>I', len(arg)) + arg
    return body


def dlp_answer_arguments(answer):
    out, p = [], DLP_ANSWER_HEADER_BYTES
    for _ in range(answer[1]):
        arg_id = answer[p]
        if arg_id & DLP_ARG_LONG_SIZE:
            n = struct.unpack('>I', answer[p + 2:p + 6])[0]
            p += 6
        elif arg_id & DLP_ARG_WORD_SIZE:
            n = struct.unpack('>H', answer[p + 2:p + 4])[0]
            p += 4
        else:
            n = answer[p + 1]
            p += 2
        out.append(answer[p:p + n])
        p += n
    return out


class RpcParam(NamedTuple):
    """A system call parameter: 'w' a word, 'l' a long, 'ref' a buffer passed by pointer (copied back)"""
    kind: str
    value: object

    def data(self):
        if self.kind == 'w':
            return struct.pack('>H', self.value & 0xFFFF)
        if self.kind == 'l':
            return struct.pack('>I', self.value & 0xFFFFFFFF)
        return bytes(self.value)

    def size(self):
        return {'w': 2, 'l': 4}.get(self.kind) or len(self.value)


RPC_ANSWER = DLP_PROCESS_RPC | DLP_RESPONSE
RPC_D0_A0_OFFSET = 8
RPC_PARAMS_OFFSET = 18


def rpc_request(trap, params):
    body = struct.pack('>BBBBHIIH', DLP_PROCESS_RPC, 1, 0, 0, trap, 0, 0, len(params))
    for param in reversed(params):                  # the Palm takes them last first
        data = param.data()
        body += bytes([1 if param.kind == 'ref' else 0, len(data)]) + data + (b'\0' if len(data) & 1 else b'')
    return body


def rpc_buffers(answer, params):
    """The buffers passed by pointer, as the call left them, in call order (None for the others)"""
    outs, p = {}, RPC_PARAMS_OFFSET
    for i in range(len(params) - 1, -1, -1):
        n = params[i].size()
        if params[i].kind == 'ref':
            outs[i] = answer[p + 2:p + 2 + n]
        p += 2 + ((n + 1) & ~1)
    return [outs.get(i) for i in range(len(params))]


# the reason in EndOfSync
END_NORMAL, END_CANCELLED, END_OTHER = 0, 2, 3


class Cancelled(Exception):
    pass


class HotSync:
    """One HotSync session: accept() waits for the button, then dlp()/rpc(), then end()."""

    def __init__(self, path, baud=57600, debug=False):
        self.usb, self.debug = path == USB_PORT, debug
        self.port = None if self.usb else Port(path)
        self.padp = self.net = None
        self.baud, self.txid = baud, 0xFF
        self.rate = START_BAUD
        self.started = self.cancelled = False

    def cancel(self, *_signal):
        """A signal handler: stops the wait for the button at once, but a session that has started only
        before its next request, so that it can still be ended with EndOfSync."""
        self.cancelled = True
        if not self.started:
            raise Cancelled

    def _next_txid(self):
        self.txid = FIRST_TXID if self.txid >= LAST_TXID else self.txid + 1
        return self.txid

    def accept(self, timeout=WAKEUP_TIMEOUT_S):
        print('Press the HotSync button (cradle or cable)...', flush=True)
        if self.usb:
            self.port = open_usb(timeout)
        first = self.port.peek(timeout)
        if not first:
            raise ProtocolError('no HotSync from the Palm')
        self.started = True
        if first[0] in (NET_HELLO, NET_DATA):
            self.net = Net(self.port, self.debug)
            self.net.accept()
        else:
            self._accept_cmp(timeout)

    def _accept_cmp(self, timeout):
        self.padp = PADP(SLP(self.port, self.debug))
        _, data = self.padp.recv(None, timeout)
        wake = cmp_wakeup(data)
        if wake.version >> 8 != CMP_MAJOR_VERSION:
            raise ProtocolError('CMP version %04x' % wake.version)
        rate = min(self.baud, wake.baud) if wake.baud else self.baud
        out_flags = (CMP_FL_CHANGE_BAUD if rate != START_BAUD else 0) | (wake.flags & CMP_FL_LONG_PACKETS)
        self.padp.send(self._next_txid(), struct.pack('>BBHHI', CMP_INIT, out_flags, CMP_VERSION, 0, rate))
        if wake.flags & CMP_FL_LONG_PACKETS:
            self.padp.long = True
        if rate != START_BAUD:
            time.sleep(BAUD_SWITCH_PAUSE_S)
            self.port.set_speed(rate)
            time.sleep(BAUD_SWITCH_PAUSE_S)
        self.rate = rate

    def _exchange(self, body):
        if self.net:
            return self.net.exchange(body)
        txid = self._next_txid()
        self.padp.send(txid, body)
        return self.padp.recv(txid)[1]

    def dlp(self, cmd, args=()):
        """args: list of argument bytes (ids from 0x20). Returns the response's arguments."""
        if self.cancelled and cmd != DLP_END_OF_SYNC:
            raise Cancelled
        answer = self._exchange(bytes([cmd, len(args)]) + dlp_arguments(args))
        if answer[0] != cmd | DLP_RESPONSE:
            raise ProtocolError('DLP answer 0x%02x to command 0x%02x' % (answer[0], cmd))
        err = struct.unpack('>H', answer[2:4])[0]
        if err:
            raise DLPError('DLP command 0x%02x: error %d' % (cmd, err))
        return dlp_answer_arguments(answer)

    def rpc(self, trap, params, reply='int'):
        """Run a system call on the Palm (DLP RPC). params: RpcParam in call order.
        Returns (D0, or A0 with reply 'ptr', [buffers after the call])."""
        if self.cancelled:
            raise Cancelled
        answer = self._exchange(rpc_request(trap, params))
        if answer[0] != RPC_ANSWER:
            raise ProtocolError('RPC answer 0x%02x' % answer[0])
        err = struct.unpack('>H', answer[2:4])[0]
        if err:
            raise DLPError('RPC trap 0x%04x: error %d' % (trap, err))
        d0, a0 = struct.unpack('>II', answer[RPC_D0_A0_OFFSET:RPC_D0_A0_OFFSET + 8])
        return (a0 if reply == 'ptr' else d0), rpc_buffers(answer, params)

    def end(self, reason=END_NORMAL):
        """Ends the session. The Palm keeps its alarm notifications off until a session has ended."""
        if not self.port:
            return
        try:
            if self.net or self.padp:
                self.dlp(DLP_END_OF_SYNC, [struct.pack('>H', reason)])
        finally:
            self.port.close()


# ---------------------------------------------------------------- the Palm's system calls

TRAP_MEM_MOVE = 0xA026
TRAP_DM_DELETE_DATABASE = 0xA042
TRAP_DM_FIND_DATABASE = 0xA045
TRAP_TIM_GET_TICKS = 0xA0F7
TICKS_PER_S = 100
TRAP_PREF_GET, TRAP_PREF_SET = 0xA2D1, 0xA2D2
PREF_TIME_ZONE, PREF_DAYLIGHT_SAVING = 43, 44    # minutes east of GMT; minutes added for summer time
DM_ERR_DATABASE_OPEN = 0x0205
TRAP_HWR_GET_ROM_TOKEN = 0xA340
TRAP_HWR_NVPREF_SET = 0xA35E
TRAP_HWR_NVPREF_GET = 0xA35F
TRAP_HWR_BATTERY = 0xA368
MEM_MOVE_MAX = 200            # bytes copied per call
BATTERY_AAA, BATTERY_NICD = 2, 3
NVPREF_BUFFER = 96

PID_IP, PID_UN, PID_IT, PID_PK = 0x4950, 0x554E, 0x6974, 0x504B     # 'IP' 'UN' 'it' 'PK'
PID_SP, PID_EM = 0x5350, 0x454D                                     # 'SP' 'EM'
NVPREF_NOT_FOUND = 0x1D07     # the error for a preference that is not there (Palm OS 4.1)


def fourcc(s):
    return struct.unpack('>I', s.encode('latin-1'))[0]


def word(value):
    return RpcParam('w', value)


def byte(value):
    return RpcParam('w', value << 8)        # on the stack a byte is the upper half of a word


def long_(value):
    return RpcParam('l', value)


def ref(data):
    return RpcParam('ref', data)


def nvpref_get(hs, creator, pid, cap=NVPREF_BUFFER, strict=False):
    """The preference, or None if it is not there; strict: another error is raised, else it is None too"""
    err, (_, _, buf, size) = hs.rpc(TRAP_HWR_NVPREF_GET, [long_(fourcc(creator)), word(pid), ref(bytes(cap)),
                                                          ref(struct.pack('>H', cap))])
    if strict and err & 0xFFFF not in (0, NVPREF_NOT_FOUND):
        raise DLPError("HwrNVPrefGet '%s' #%d: error 0x%04x" % (creator, pid, err & 0xFFFF))
    if err & 0xFFFF:
        return None
    return buf[:struct.unpack('>H', size)[0]]


def nvpref_set(hs, creator, pid, data):
    err, _ = hs.rpc(TRAP_HWR_NVPREF_SET,
                    [long_(fourcc(creator)), word(pid), ref(data or b'\0'), word(len(data))])
    if err & 0xFFFF:
        raise DLPError("HwrNVPrefSet '%s' #%d: error 0x%04x" % (creator, pid, err & 0xFFFF))


def nvpref_delete(hs, creator, pid):
    err, _ = hs.rpc(TRAP_HWR_NVPREF_SET, [long_(fourcc(creator)), word(pid), long_(0), word(0)])
    if err & 0xFFFF not in (0, NVPREF_NOT_FOUND):
        raise DLPError("HwrNVPrefSet '%s' #%d, delete: error 0x%04x" % (creator, pid, err & 0xFFFF))


def read_mem(hs, addr, n):
    """Copy n bytes of the Palm's memory (MemMove into an RPC buffer)."""
    out = b''
    while n > 0:
        k = min(n, MEM_MOVE_MAX)
        _, (buf, _, _) = hs.rpc(TRAP_MEM_MOVE, [ref(bytes(k)), long_(addr), long_(k)])
        out += buf
        addr += k
        n -= k
    return out


def rom_token(hs, token):
    err, (_, _, ptr, size) = hs.rpc(TRAP_HWR_GET_ROM_TOKEN, [word(0), long_(fourcc(token)), ref(bytes(4)),
                                                             ref(bytes(2))])
    if err & 0xFFFF:
        return None
    n = struct.unpack('>H', size)[0]
    return read_mem(hs, struct.unpack('>I', ptr)[0], n) if n else b''


def battery_mv(hs, selector):
    """HwrBattery(selector, &word): 2 = AAA cells, 3 = transmitter NiCd, in mV."""
    err, (_, buf) = hs.rpc(TRAP_HWR_BATTERY, [word(selector), ref(bytes(4))])
    if err & 0xFFFF:
        return None
    return struct.unpack('>H', buf[:2])[0]


# ---------------------------------------------------------------- the records the commands read and write

MAN_ACTIVATED_MIN = 0x30      # MANs below this are not a unit's own
MAN_TEMPORARY_MIN = 0x20
MAN_MAX = 0xFFFFFF
RADIO_IDENTITY_BYTES = 18     # 'rdio' #3
RADIO_IDENTITY_DEFAULT = bytes.fromhex('00000020' '0000002f' '00000000' '00018aa0' 'b433')
KEY2_BYTES = 54
KEY2_TAG = b'Key2'
KEY2_HEADER_BYTES = 8         # the tag, flags and the key version
INET_UN_BYTES = 0x41
IPV4_BYTES = 4
ROM_VERSION_BYTES = 4
ACTIVATE_ARGS_MAX = 2         # the MAN and the user name or address
SET_CLOCK_ARGS_MAX = 2        # the time and the zone
ADDRESS_BYTES = 128           # 'skyw' 'EM' of the i705, with its zero byte
USER_NUMBER_BYTES = 8         # 'sofp' 'SP' of the i705
USER_NUMBER_HALF = 10 ** 8
RADIO_TOKEN_BYTES = 68        # the i705's 'mbtx' token, ending in serial extension and radio serial number
ACTIVATION_KEY_DIGITS = 5
ZERO_DIGIT_VALUE = 9          # a 0 in the serial number counts as 9
PALM_OS_4 = 0x04000000        # ROM version: the i705 has 4.1, the VII and VIIx have 3.x
# what activation stores: creator, id, size of the buffer to read it
ACTIVATION_RECORDS = (('rdio', 3, RADIO_IDENTITY_BYTES), ('inet', PID_UN, INET_UN_BYTES),
                      ('sofp', PID_SP, USER_NUMBER_BYTES), ('skyw', PID_EM, ADDRESS_BYTES))
LOCAL_SECURITY_DB = b'Local Security Database\0'
ACTIVATION_DOWNLOAD_DB = b'Activation Download\0'


class RadioIdentity(NamedTuple):
    man: int
    network_id: int


def radio_identity(record):
    """The MAN (bytes 8-11) and network id (bytes 16-17) of an 'rdio' #3 record"""
    return RadioIdentity(struct.unpack('>I', record[8:12])[0], struct.unpack('>H', record[16:18])[0])


def with_man(record, man):
    """The 'rdio' #3 record with another MAN"""
    record = bytearray(record)
    record[8:12] = struct.pack('>I', man)
    return bytes(record)


def user_number(record):
    """The 16-digit user number of a 'sofp' 'SP' record: two numbers of 8 decimal digits"""
    return '%08d%08d' % struct.unpack('>II', record)


def user_number_record(number):
    return struct.pack('>II', *divmod(number, USER_NUMBER_HALF))


def activation_key(token):
    """The key that the Activate program of an i705 asks for: a check number over the radio serial number
    and its extension (the last two longs of the 'mbtx' ROM token)"""
    extension, serial = struct.unpack('>II', token[-8:])
    digits = '%03d%02d%06d%03d%03d%03d' % (serial >> 24, serial >> 18 & 0x3F, serial & 0x3FFFF,
                                           extension >> 16 & 0xFF, extension >> 8 & 0xFF, extension & 0xFF)
    key = [0] * ACTIVATION_KEY_DIGITS
    for i, digit in enumerate(int(c) for c in digits):
        value = digit or ZERO_DIGIT_VALUE
        first, other = i % ACTIVATION_KEY_DIGITS, (i + value) % ACTIVATION_KEY_DIGITS
        key[first] = (key[first] + key[other] + value) % 10
        key[(i + digit) % ACTIVATION_KEY_DIGITS] = (key[other] + key[first] + value) % 10
    return ''.join(str(k) for k in key)


def man_text(man):
    if man >= MAN_ACTIVATED_MIN:
        return 'activated MAN'
    if man >= MAN_TEMPORARY_MIN:
        return 'temporary MAN: not activated'
    return 'none: not activated'


def key_version(record):
    return struct.unpack('>H', record[6:8])[0]


# ---------------------------------------------------------------- commands

def rom_version(hs):
    system = hs.dlp(DLP_READ_SYS_INFO)
    if not system or len(system[0]) < ROM_VERSION_BYTES:
        raise ProtocolError('the Palm does not tell its ROM version')
    return struct.unpack('>I', system[0][:ROM_VERSION_BYTES])[0]


def is_i705(hs):
    return rom_version(hs) >= PALM_OS_4


def show_identity(hs):
    rec = nvpref_get(hs, 'rdio', 3, RADIO_IDENTITY_BYTES)
    print("Radio identity 'rdio' #3:", rec.hex() if rec else 'none')
    if rec and len(rec) >= RADIO_IDENTITY_BYTES:
        identity = radio_identity(rec)
        print('  MAN 0x%06X (%d): %s' % (identity.man, identity.man, man_text(identity.man)))
        print('  network id 0x%04X' % identity.network_id)
    r2 = nvpref_get(hs, 'rdio', 2, 8)
    print("Radio 'rdio' #2:", r2.hex() if r2 else 'none')
    ip = nvpref_get(hs, 'inet', PID_IP, 4)
    if ip and len(ip) == IPV4_BYTES:
        print("INet 'IP' (the proxy): %d.%d.%d.%d" % tuple(ip))
    un = nvpref_get(hs, 'inet', PID_UN, INET_UN_BYTES)
    print("INet 'UN' (user name):", repr(un.split(b'\0')[0].decode('latin-1')) if un else 'none')
    it = nvpref_get(hs, 'inet', PID_IT, 1)
    if it:
        print("INet 'it' (server index):", it[0])
    if is_i705(hs):
        number = nvpref_get(hs, 'sofp', PID_SP, USER_NUMBER_BYTES)
        print("User number 'sofp' 'SP':", user_number(number) if number else 'none: service not activated')
        address = nvpref_get(hs, 'skyw', PID_EM, ADDRESS_BYTES)
        print("Address 'skyw' 'EM':", address.split(b'\0')[0].decode('latin-1') if address else 'none')
        token = rom_token(hs, 'mbtx')
        if token and len(token) == RADIO_TOKEN_BYTES:
            print('Activation key (for Activate):', activation_key(token))


def show_key(hs):
    k = nvpref_get(hs, 'SECU', PID_PK, 64)
    if not k:
        print("Server key 'SECU' 'PK': none (the Palm uses its built-in Palm.Net key)")
        return
    print("Server key 'SECU' 'PK':", k.hex())
    if k[:len(KEY2_TAG)] == KEY2_TAG and len(k) >= KEY2_HEADER_BYTES:
        print('  Key2 record, key version %d' % key_version(k))


def show_battery(hs):
    nicd, aaa = battery_mv(hs, BATTERY_NICD), battery_mv(hs, BATTERY_AAA)
    if nicd is not None:
        print('Transmitter (NiCd): %.2f V' % (nicd / 1000))
    if aaa is not None:
        print('AAA cells: %.2f V' % (aaa / 1000))


def drop_key_cache(hs):
    try:
        hs.dlp(DLP_DELETE_DB, [bytes([0, 0]) + LOCAL_SECURITY_DB])
        print('  "Local Security Database" deleted (made again with the new key at the next secure request)')
    except DLPError:
        print('  "Local Security Database": not there, nothing cached')


def key_record(arg):
    """The Key2 record from hex or from a palmsec.py key file."""
    if os.path.isfile(arg):
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'elaine'))
        import palmsec
        return palmsec.Key.load(arg).record()
    return bytes.fromhex(arg)


CLOCK_FORMAT = '>H5Bx'        # DLP date and time: year, month, day, hour, minute, second
CLOCK_YEARS = range(1904, 2032)
CLOCK_TOLERANCE_S = 5         # between setting the clock and reading it back
MINUTE = datetime.timedelta(minutes=1)


class Zone(NamedTuple):
    """A time zone as Palm OS 4 keeps it, in minutes"""
    east: int                 # of GMT, without summer time
    summer: int               # added now, 0 or 60

    def text(self):
        sign, minutes = '-' if self.east < 0 else '+', abs(self.east)
        return 'GMT%s%d:%02d%s' % (sign, minutes // 60, minutes % 60,
                                   ', summer time +%d min' % self.summer if self.summer else '')


def computer_zone(when):
    """This computer's zone at the local time"""
    local = time.localtime(when.timestamp())
    standard = -time.timezone if local.tm_isdst > 0 else local.tm_gmtoff
    return Zone(standard // 60, (local.tm_gmtoff - standard) // 60)


def clock_setting(when, zone):
    """(date and time or None for now, tzinfo or None for this computer's) as (date and time, Zone)"""
    when = when or datetime.datetime.now(zone).replace(tzinfo=None)
    if not zone:
        return when, computer_zone(when)
    there = when.replace(tzinfo=zone)
    summer = there.dst() or datetime.timedelta()
    return when, Zone((there.utcoffset() - summer) // MINUTE, summer // MINUTE)


def clock_get(hs):
    answer = hs.dlp(DLP_GET_TIME)
    if not answer or len(answer[0]) < struct.calcsize(CLOCK_FORMAT):
        raise ProtocolError('the Palm does not tell its time')
    return datetime.datetime(*struct.unpack_from(CLOCK_FORMAT, answer[0]))


def minutes_pref(hs, choice):
    """A system preference that is a signed 16-bit number of minutes"""
    return struct.unpack('>h', struct.pack('>H', hs.rpc(TRAP_PREF_GET, [byte(choice)])[0] & 0xFFFF))[0]


def zone_get(hs):
    return Zone(minutes_pref(hs, PREF_TIME_ZONE), minutes_pref(hs, PREF_DAYLIGHT_SAVING))


def show_clock(hs):
    palm = clock_get(hs)
    off = round((palm - datetime.datetime.now()).total_seconds())
    if abs(off) <= CLOCK_TOLERANCE_S:
        text = "this computer's time"
    else:
        text = "%d s %s this computer's" % (abs(off), 'ahead of' if off > 0 else 'behind')
    print("Palm's clock: %s (%s)" % (palm, text))
    print("Palm's time zone:", zone_get(hs).text() if is_i705(hs) else 'not kept by Palm OS 3')


def set_clock(hs, when=None, tzinfo=None):
    zone = clock_setting(when, tzinfo)[1]
    if is_i705(hs):
        for choice, minutes in ((PREF_TIME_ZONE, zone.east), (PREF_DAYLIGHT_SAVING, zone.summer)):
            hs.rpc(TRAP_PREF_SET, [byte(choice), long_(minutes)])
        if zone_get(hs) != zone:
            raise ProtocolError('the time zone does not read back as written')
    wanted = clock_setting(when, tzinfo)[0]
    hs.dlp(DLP_SET_TIME, [struct.pack(CLOCK_FORMAT, *wanted.timetuple()[:6])])
    if abs((clock_get(hs) - wanted).total_seconds()) > CLOCK_TOLERANCE_S:
        raise ProtocolError('the clock does not read back as written')
    print('clock set')
    show_clock(hs)


def command_set_clock(hs, args):
    set_clock(hs, args.when, args.zone)


USER_INFO_NAME_LENGTH = 28    # the name's length byte in DLP ReadUserInfo's answer; the name at 30


def command_info(hs, _args):
    print('ROM version 0x%08X' % rom_version(hs))
    user = hs.dlp(DLP_READ_USER_INFO)
    if user and len(user[0]) > USER_INFO_NAME_LENGTH + 2:
        length = user[0][USER_INFO_NAME_LENGTH]
        start = USER_INFO_NAME_LENGTH + 2
        print('HotSync user:', repr(user[0][start:start + length].split(b'\0')[0].decode('latin-1')))
    for token in ('snum', 'mbtx'):
        value = rom_token(hs, token)
        print("ROM token '%s':" % token, value.hex() if value is not None else 'none')
    show_identity(hs)
    show_key(hs)
    show_battery(hs)
    show_clock(hs)


def command_set_key(hs, args):
    record = args.key
    show_key(hs)
    print("writing 'SECU' 'PK', key version %d" % key_version(record))
    nvpref_set(hs, 'SECU', PID_PK, record)
    drop_key_cache(hs)
    show_key(hs)
    set_clock(hs)


def command_del_key(hs, _args):
    nvpref_set(hs, 'SECU', PID_PK, b'')
    drop_key_cache(hs)
    show_key(hs)


def serial_number(hs):
    token = rom_token(hs, 'snum')
    return token.hex() if token else ''


def save_activation(hs, i705):
    """The unit's activation records into a new file; returns the radio identity"""
    records = {(creator, pid): nvpref_get(hs, creator, pid, size, strict=i705)
               for creator, pid, size in ACTIVATION_RECORDS}
    identity = records['rdio', 3]
    if not identity or len(identity) != RADIO_IDENTITY_BYTES:
        if i705:
            raise ProtocolError('the radio identity cannot be read: nothing is changed')
        identity = RADIO_IDENTITY_DEFAULT
    saved = {'%s %d' % key: record.hex() if record else None for key, record in records.items()}
    name = 'activation-%06X-%s.json' % (radio_identity(identity).man, time.strftime('%Y%m%d-%H%M%S'))
    with open(name, 'x') as file:
        json.dump({'serial': serial_number(hs), 'records': saved}, file, indent=1)
    print('the activation so far is saved in', name)
    return identity


def write_record(hs, creator, pid, record):
    """Write a preference (None: delete it) unless it is so already, and read it back"""
    size = {(c, p): n for c, p, n in ACTIVATION_RECORDS}[creator, pid]
    if nvpref_get(hs, creator, pid, size) == record:
        return
    if record is None:
        nvpref_delete(hs, creator, pid)
    else:
        nvpref_set(hs, creator, pid, record)
    if nvpref_get(hs, creator, pid, size) != record:
        raise ProtocolError("'%s' #%d does not read back as written" % (creator, pid))


def activation_done(hs):
    show_identity(hs)
    show_key(hs)
    print('done: soft-reset the Palm (it reads its activation when it starts)')


def command_activate(hs, args):
    text = args.args[1].encode('latin-1') + b'\0' if len(args.args) > 1 else None
    i705 = is_i705(hs)
    if i705 and (not text or b'@' not in text or len(text) > ADDRESS_BYTES):
        raise ProtocolError('the Palm i705 needs an e-mail address: activate MAN ADDRESS')
    identity = save_activation(hs, i705)
    write_record(hs, 'rdio', 3, with_man(identity, args.man))
    # 'inet' 'IP' is the proxy address, not the unit's: leave it alone
    if i705:
        write_record(hs, 'skyw', PID_EM, text)
        write_record(hs, 'sofp', PID_SP, user_number_record(args.man))
    elif text:
        write_record(hs, 'inet', PID_UN, text)
    set_clock(hs)
    activation_done(hs)


def command_deactivate(hs, _args):
    i705 = is_i705(hs)
    identity = save_activation(hs, i705)
    if i705:
        write_record(hs, 'sofp', PID_SP, None)
        write_record(hs, 'skyw', PID_EM, None)
    write_record(hs, 'inet', PID_UN, None)
    write_record(hs, 'rdio', 3, with_man(identity, 0))
    activation_done(hs)


def command_restore(hs, args):
    if args.saved['serial'] != serial_number(hs):
        raise ProtocolError('%s is of another unit' % args.args[0])
    for creator, pid, _ in ACTIVATION_RECORDS:
        record = args.saved['records']['%s %d' % (creator, pid)]
        write_record(hs, creator, pid, bytes.fromhex(record) if record else None)
    activation_done(hs)


def command_del_download(hs, _args):
    ticks, _ = hs.rpc(TRAP_TIM_GET_TICKS, [])
    print('the Palm started %d s ago' % (ticks // TICKS_PER_S))
    database, _ = hs.rpc(TRAP_DM_FIND_DATABASE, [word(0), RpcParam('ref', ACTIVATION_DOWNLOAD_DB)])
    if not database:
        print('"Activation Download": not there')
        return
    error = hs.rpc(TRAP_DM_DELETE_DATABASE, [word(0), long_(database)])[0] & 0xFFFF
    if error == DM_ERR_DATABASE_OPEN:
        raise DLPError('"Activation Download" is open: hold the scroll-up button while you press the reset '
                       'button, then run del-download again')
    elif error:
        raise DLPError('"Activation Download" cannot be deleted: error 0x%04x' % error)
    elif hs.rpc(TRAP_DM_FIND_DATABASE, [word(0), RpcParam('ref', ACTIVATION_DOWNLOAD_DB)])[0]:
        raise DLPError('"Activation Download" is still there')
    else:
        print('"Activation Download" deleted')


COMMANDS = {'info': command_info, 'read': lambda hs, _args: show_identity(hs),
            'read-key': lambda hs, _args: show_key(hs), 'set-key': command_set_key,
            'del-key': command_del_key, 'activate': command_activate, 'deactivate': command_deactivate,
            'restore': command_restore, 'del-download': command_del_download,
            'battery': lambda hs, _args: show_battery(hs), 'clock': lambda hs, _args: show_clock(hs),
            'set-clock': command_set_clock}


def time_argument(text):
    """The date and time of set-clock, None for now"""
    if text == 'now':
        return None
    when = datetime.datetime.fromisoformat(text)
    if when.tzinfo or when.year not in CLOCK_YEARS:
        raise ValueError(text)
    return when


def zone_argument(text):
    """The time zone of set-clock: GMT+HH:MM, GMT-HH:MM or a name"""
    if text.startswith(('GMT+', 'GMT-')):
        return datetime.datetime.strptime(text[len('GMT'):], '%z').tzinfo
    return zoneinfo.ZoneInfo(text)


def set_clock_arguments(ap, args):
    if len(args) > SET_CLOCK_ARGS_MAX:
        ap.error('set-clock [TIME [ZONE]]: put the TIME in quotes')
    try:
        when = time_argument(args[0]) if args else None
        return when, zone_argument(args[1]) if len(args) == SET_CLOCK_ARGS_MAX else None
    except (ValueError, IndexError, zoneinfo.ZoneInfoNotFoundError):
        ap.error('as: set-clock "2026-12-31 16:20" Europe/Kyiv, or: set-clock now GMT+02:00')


def parse_arguments():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('-p', '--port', default='/dev/ttyUSB0', help='serial port, or "usb"')
    ap.add_argument('-b', '--baud', type=int, default=57600, choices=sorted(BAUDS))
    ap.add_argument('-d', '--debug', action='store_true', help='print every packet')
    ap.add_argument('command', choices=list(COMMANDS))
    ap.add_argument('args', nargs='*')
    a = ap.parse_args()
    if a.command == 'set-key':
        if len(a.args) != 1:
            ap.error('set-key HEX|KEYFILE')
        a.key = key_record(a.args[0])
        if len(a.key) != KEY2_BYTES or a.key[:len(KEY2_TAG)] != KEY2_TAG:
            ap.error('the key must be the 54-byte Key2 record (palmsec.py pub prints it)')
    if a.command == 'set-clock':
        a.when, a.zone = set_clock_arguments(ap, a.args)
    if a.command == 'restore':
        if len(a.args) != 1:
            ap.error('restore FILE')
        with open(a.args[0]) as file:
            a.saved = json.load(file)
    if a.command == 'activate':
        if not 1 <= len(a.args) <= ACTIVATE_ARGS_MAX:
            ap.error('activate MAN [USER or ADDRESS]')
        a.man = int(a.args[0], 0)
        if not MAN_ACTIVATED_MIN <= a.man <= MAN_MAX:
            ap.error('MAN must be 0x30..0xFFFFFF')
    return a


def main():
    a = parse_arguments()
    hs = HotSync(a.port, a.baud, a.debug)
    for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, hs.cancel)
    reason = END_OTHER
    try:
        hs.accept()
        print('Connected over USB' if hs.net else 'Connected at %d bit/s' % hs.rate)
        hs.dlp(DLP_OPEN_CONDUIT)
        COMMANDS[a.command](hs, a)
        reason = END_NORMAL
    except Cancelled:
        print('cancelled', file=sys.stderr)
        reason = END_CANCELLED
    except (ProtocolError, DLPError, OSError) as e:
        print('error:', e, file=sys.stderr)
    finally:
        try:
            hs.end(reason)
        except (OSError, termios.error, ProtocolError, DLPError, IndexError, struct.error) as e:
            print('error: the Palm did not confirm the end of the HotSync (%s): if it still shows HotSync, '
                  'cancel it there' % e, file=sys.stderr)
            reason = END_OTHER
    return int(reason != END_NORMAL)


if __name__ == '__main__':
    sys.exit(main())
