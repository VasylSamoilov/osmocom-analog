#!/usr/bin/env python3
"""palm-ident.py: read and set a Palm VII / VIIx's Mobitex identity and server key over HotSync.

Pure Python (standard library only): the HotSync serial protocol stack (SLP framing, PADP packets,
CMP handshake, DLP) is implemented here, and the Palm's own system calls are run through DLP RPC,
so nothing has to be installed on the Palm. Palm OS 3.x (the Palm VII 3.2, the VIIx 3.5).

  palm-ident.py [-p /dev/ttyUSB0] [-b 57600] COMMAND
    info                 everything below at once, plus ROM tokens, system and user info, batteries
    read                 radio identity ('rdio' #3: MAN, network id), 'inet' IP / UN / it
    read-key             the server key 'SECU' 'PK' (none: the Palm's built-in Palm.Net key)
    set-key HEX|FILE     install our server key: the 54-byte Key2 record as hex, or a key file of
                         elaine/palmsec.py genkey (its public part is used)
    del-key              remove it: back to the built-in Palm.Net key
    set-man MAN [USER]   write a MAN (and the user name) directly, without activation (Palm VIIx; a test
                         shortcut: Activate over the air is the proper way)
    deactivate           MAN 0 and no user name: the unit is not activated (Activate runs again)
    battery              transmitter (NiCd) and AAA voltages
Every command waits for the HotSync button (cradle or cable) and ends the HotSync session itself.
set-key and del-key also delete the RAM database "Local Security Database", where the Security
Library keeps the key it used last (it would otherwise go on using the old one).
"""
import argparse
import os
import select
import struct
import sys
import termios
import time
from typing import NamedTuple

# ---------------------------------------------------------------- serial port

BAUDS = {9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400, 57600: termios.B57600,
         115200: termios.B115200}
START_BAUD = 9600             # every HotSync starts at this rate
# the fields of termios.tcgetattr()
TERMIOS_IFLAG, TERMIOS_OFLAG, TERMIOS_CFLAG, TERMIOS_LFLAG = range(4)
TERMIOS_ISPEED, TERMIOS_OSPEED, TERMIOS_CC = range(4, 7)


class Port:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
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
        r, _, _ = select.select([self.fd], [], [], timeout)
        return os.read(self.fd, n) if r else b''

    def close(self):
        os.close(self.fd)


# ---------------------------------------------------------------- SLP framing

CRC_POLY = 0x1021             # CRC-16-CCITT, from 0, most significant bit first
READ_CHUNK = 4096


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


class ProtocolError(Exception):
    pass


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


class HotSync:
    """One HotSync session: accept() waits for the button, then dlp()/rpc(), then end()."""

    def __init__(self, path, baud=57600, debug=False):
        self.port = Port(path)
        self.padp = PADP(SLP(self.port, debug))
        self.baud, self.txid = baud, 0xFF
        self.rate = START_BAUD

    def _next_txid(self):
        self.txid = FIRST_TXID if self.txid >= LAST_TXID else self.txid + 1
        return self.txid

    def accept(self, timeout=WAKEUP_TIMEOUT_S):
        print('Press the HotSync button (cradle or cable)...', flush=True)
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
        txid = self._next_txid()
        self.padp.send(txid, body)
        return self.padp.recv(txid)[1]

    def dlp(self, cmd, args=()):
        """args: list of argument bytes (ids from 0x20). Returns the response's arguments."""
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
        answer = self._exchange(rpc_request(trap, params))
        if answer[0] != RPC_ANSWER:
            raise ProtocolError('RPC answer 0x%02x' % answer[0])
        err = struct.unpack('>H', answer[2:4])[0]
        if err:
            raise DLPError('RPC trap 0x%04x: error %d' % (trap, err))
        d0, a0 = struct.unpack('>II', answer[RPC_D0_A0_OFFSET:RPC_D0_A0_OFFSET + 8])
        return (a0 if reply == 'ptr' else d0), rpc_buffers(answer, params)

    def end(self, status=0):
        try:
            self.dlp(DLP_END_OF_SYNC, [struct.pack('>H', status)])
        finally:
            self.port.close()


# ---------------------------------------------------------------- the Palm's system calls

TRAP_MEM_MOVE = 0xA026
TRAP_HWR_GET_ROM_TOKEN = 0xA340
TRAP_HWR_NVPREF_SET = 0xA35E
TRAP_HWR_NVPREF_GET = 0xA35F
TRAP_HWR_BATTERY = 0xA368
MEM_MOVE_MAX = 200            # bytes copied per call
BATTERY_AAA, BATTERY_NICD = 2, 3
NVPREF_BUFFER = 96

PID_IP, PID_UN, PID_IT, PID_PK = 0x4950, 0x554E, 0x6974, 0x504B     # 'IP' 'UN' 'it' 'PK'


def fourcc(s):
    return struct.unpack('>I', s.encode('latin-1'))[0]


def word(value):
    return RpcParam('w', value)


def long_(value):
    return RpcParam('l', value)


def ref(data):
    return RpcParam('ref', data)


def nvpref_get(hs, creator, pid, cap=NVPREF_BUFFER):
    err, (_, _, buf, size) = hs.rpc(TRAP_HWR_NVPREF_GET, [long_(fourcc(creator)), word(pid), ref(bytes(cap)),
                                                          ref(struct.pack('>H', cap))])
    if err & 0xFFFF:
        return None
    return buf[:struct.unpack('>H', size)[0]]


def nvpref_set(hs, creator, pid, data):
    err, _ = hs.rpc(TRAP_HWR_NVPREF_SET,
                    [long_(fourcc(creator)), word(pid), ref(data or b'\0'), word(len(data))])
    if err & 0xFFFF:
        raise DLPError("HwrNVPrefSet '%s' #%d: error 0x%04x" % (creator, pid, err & 0xFFFF))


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
IPV4_BYTES = 4
ROM_VERSION_BYTES = 4
SET_MAN_ARGS_MAX = 2          # the MAN and the user name
INET_UN_BYTES = 0x41
LOCAL_SECURITY_DB = b'Local Security Database\0'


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


def man_text(man):
    if man >= MAN_ACTIVATED_MIN:
        return 'activated MAN'
    if man >= MAN_TEMPORARY_MIN:
        return 'temporary MAN: not activated'
    return 'none: not activated'


def key_version(record):
    return struct.unpack('>H', record[6:8])[0]


# ---------------------------------------------------------------- commands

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


USER_INFO_NAME_LENGTH = 28    # the name's length byte in DLP ReadUserInfo's answer; the name at 30


def command_info(hs, _args):
    system = hs.dlp(DLP_READ_SYS_INFO)
    if system and len(system[0]) >= ROM_VERSION_BYTES:
        print('ROM version 0x%08X' % struct.unpack('>I', system[0][:4])[0])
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


def command_set_key(hs, args):
    record = args.key
    print("writing 'SECU' 'PK', key version %d" % key_version(record))
    nvpref_set(hs, 'SECU', PID_PK, record)
    drop_key_cache(hs)
    show_key(hs)


def command_del_key(hs, _args):
    nvpref_set(hs, 'SECU', PID_PK, b'')
    drop_key_cache(hs)
    show_key(hs)


def command_identity(hs, args):
    """set-man and deactivate: the MAN in 'rdio' #3, the user name in 'inet' 'UN'"""
    current = nvpref_get(hs, 'rdio', 3, RADIO_IDENTITY_BYTES)
    record = current if current and len(current) == RADIO_IDENTITY_BYTES else RADIO_IDENTITY_DEFAULT
    record = with_man(record, args.man if args.command == 'set-man' else 0)
    print("writing 'rdio' #3:", record.hex())
    nvpref_set(hs, 'rdio', 3, record)
    if args.command == 'set-man':
        # 'inet' 'IP' is the proxy address, not the unit's: leave it alone
        if len(args.args) > 1:
            nvpref_set(hs, 'inet', PID_UN, args.args[1].encode('latin-1') + b'\0')
    else:
        nvpref_set(hs, 'inet', PID_UN, b'')
    print('done: soft-reset the Palm (the radio reads its identity when it starts)')


COMMANDS = {'info': command_info, 'read': lambda hs, _args: show_identity(hs),
            'read-key': lambda hs, _args: show_key(hs), 'set-key': command_set_key,
            'del-key': command_del_key, 'set-man': command_identity, 'deactivate': command_identity,
            'battery': lambda hs, _args: show_battery(hs)}


def parse_arguments():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('-p', '--port', default='/dev/ttyUSB0')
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
    if a.command == 'set-man':
        if not 1 <= len(a.args) <= SET_MAN_ARGS_MAX:
            ap.error('set-man MAN [USER]')
        a.man = int(a.args[0], 0)
        if not MAN_ACTIVATED_MIN <= a.man <= MAN_MAX:
            ap.error('MAN must be 0x30..0xFFFFFF')
    return a


def main():
    a = parse_arguments()
    hs = HotSync(a.port, a.baud, a.debug)
    status = 0
    try:
        hs.accept()
        print('Connected at %d bit/s' % hs.rate)
        hs.dlp(DLP_OPEN_CONDUIT)
        COMMANDS[a.command](hs, a)
    except (ProtocolError, DLPError) as e:
        print('error:', e, file=sys.stderr)
        status = 1
    finally:
        try:
            hs.end(status)
        except (OSError, termios.error, ProtocolError, DLPError, IndexError, struct.error):
            pass
    return status


if __name__ == '__main__':
    sys.exit(main())
