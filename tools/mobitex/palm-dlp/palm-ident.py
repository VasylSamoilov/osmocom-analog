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
import argparse, json, os, select, struct, sys, termios, time

# ---------------------------------------------------------------- serial port

BAUDS = {9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400, 57600: termios.B57600,
         115200: termios.B115200}


class Port:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        self.set_speed(9600)

    def set_speed(self, baud):
        a = termios.tcgetattr(self.fd)
        a[0] = 0                                         # iflag: raw
        a[1] = 0                                         # oflag
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[3] = 0                                         # lflag
        a[4] = a[5] = BAUDS[baud]
        a[6][termios.VMIN] = 0
        a[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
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


# ---------------------------------------------------------------- SLP (framing)

def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
        crc &= 0xFFFF
    return crc


SLP_SOCK_DLP, SLP_TYPE_PADP, SLP_TYPE_LOOP = 3, 2, 3


class SLP:
    def __init__(self, port, debug=False):
        self.port, self.debug, self.buf = port, debug, b''

    def send(self, txid, body, typ=SLP_TYPE_PADP):
        h = bytes([0xBE, 0xEF, 0xED, SLP_SOCK_DLP, SLP_SOCK_DLP, typ]) + struct.pack('>HB', len(body), txid)
        h += bytes([sum(h) & 0xFF])
        pkt = h + body
        pkt += struct.pack('>H', crc16(pkt))
        if self.debug:
            print('  SLP tx', pkt.hex(), file=sys.stderr)
        self.port.write(pkt)

    def _fill(self, n, deadline):
        while len(self.buf) < n:
            left = deadline - time.monotonic()
            if left <= 0:
                return False
            self.buf += self.port.read(4096, left)
        return True

    def recv(self, timeout):
        """(type, txid, body) of the next good packet, or None after timeout seconds."""
        deadline = time.monotonic() + timeout
        while True:
            if not self._fill(3, deadline):
                return None
            i = self.buf.find(b'\xbe\xef\xed')
            if i < 0:
                self.buf = self.buf[-2:]
                continue
            self.buf = self.buf[i:]
            if not self._fill(10, deadline):
                return None
            h = self.buf[:10]
            if sum(h[:9]) & 0xFF != h[9]:
                self.buf = self.buf[1:]                  # not a header: resynchronise
                continue
            size = struct.unpack('>H', h[6:8])[0]
            if not self._fill(10 + size + 2, deadline):
                return None
            pkt, self.buf = self.buf[:10 + size + 2], self.buf[10 + size + 2:]
            if crc16(pkt[:-2]) != struct.unpack('>H', pkt[-2:])[0]:
                if self.debug:
                    print('  SLP rx bad CRC', pkt.hex(), file=sys.stderr)
                continue
            if self.debug:
                print('  SLP rx', pkt.hex(), file=sys.stderr)
            if h[5] == SLP_TYPE_LOOP:
                continue
            return h[5], h[8], pkt[10:-2]


# ---------------------------------------------------------------- PADP (packets, acks, fragments)

PADP_DATA, PADP_ACK, PADP_TICKLE, PADP_ABORT = 1, 2, 4, 8
FL_FIRST, FL_LAST, FL_MEMERROR, FL_LONG = 0x80, 0x40, 0x20, 0x10
PADP_MTU = 1024


class ProtocolError(Exception):
    pass


class PADP:
    def __init__(self, slp):
        self.slp = slp
        self.long = False        # long size field (CMP_FL_LONG_PACKET_SUPPORT)

    def _header(self, typ, flags, size):
        if self.long:
            return struct.pack('>BBI', typ, flags | FL_LONG, size)
        return struct.pack('>BBH', typ, flags, size)

    @staticmethod
    def _parse(body):
        typ, flags = body[0], body[1]
        if flags & FL_LONG:
            return typ, flags, struct.unpack('>I', body[2:6])[0], body[6:]
        return typ, flags, struct.unpack('>H', body[2:4])[0], body[4:]

    def _ack(self, txid, flags, size):
        self.slp.send(txid, self._header(PADP_ACK, flags & ~FL_LONG, size))

    def send(self, txid, data, timeout=4.0, retries=10):
        """Send data (fragmented) and wait for each fragment's ack."""
        off, first = 0, True
        while True:
            chunk = data[off:off + PADP_MTU]
            last = off + len(chunk) >= len(data)
            flags = (FL_FIRST if first else 0) | (FL_LAST if last else 0)
            pkt = self._header(PADP_DATA, flags, len(data) if first else off) + chunk
            for _ in range(retries):
                self.slp.send(txid, pkt)
                got = self._wait_ack(txid, timeout)
                if got == 'ack':
                    break
                if got == 'reply' and last:
                    return                  # the answer came, its ack was lost
            else:
                raise ProtocolError('no acknowledgement from the Palm')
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
            typ, rtxid, body = p
            if len(body) < 4:
                continue
            ptyp, flags, size, _ = self._parse(body)
            if ptyp == PADP_TICKLE:
                deadline = time.monotonic() + timeout
                continue
            if ptyp == PADP_ACK and rtxid == txid:
                if flags & FL_MEMERROR:
                    raise ProtocolError('the Palm is out of memory for this packet')
                return 'ack'
            if ptyp == PADP_DATA and rtxid == txid:
                self.pending = p
                return 'reply'

    pending = None

    def recv(self, txid=None, timeout=30.0):
        """Receive one (reassembled) data message; txid None = any. Returns (txid, data)."""
        data, want = b'', None
        deadline = time.monotonic() + timeout
        while True:
            if self.pending:
                p, self.pending = self.pending, None
            else:
                p = self.slp.recv(max(0.0, deadline - time.monotonic()))
            if p is None:
                raise ProtocolError('the Palm does not answer')
            typ, rtxid, body = p
            if len(body) < 4:
                continue
            ptyp, flags, size, chunk = self._parse(body)
            if ptyp == PADP_TICKLE:
                deadline = time.monotonic() + timeout
                continue
            if ptyp == PADP_ABORT:
                raise ProtocolError('the Palm aborted the session')
            if ptyp != PADP_DATA or (txid is not None and rtxid != txid):
                continue
            self._ack(rtxid, flags, size)
            if flags & FL_FIRST:
                data, want = b'', size
            elif want is None or size != len(data):
                continue                    # a repeat of a fragment we have, or out of order
            data += chunk
            if flags & FL_LAST or len(data) >= want:
                return rtxid, data


# ---------------------------------------------------------------- CMP + DLP

DLP_READ_USER_INFO, DLP_READ_SYS_INFO, DLP_DELETE_DB = 0x10, 0x12, 0x1A
DLP_PROCESS_RPC, DLP_OPEN_CONDUIT, DLP_END_OF_SYNC = 0x2D, 0x2E, 0x2F


class DLPError(Exception):
    pass


class HotSync:
    """One HotSync session: accept() waits for the button, then dlp()/rpc(), then end()."""

    def __init__(self, path, baud=57600, debug=False):
        self.port = Port(path)
        self.padp = PADP(SLP(self.port, debug))
        self.baud, self.txid = baud, 0xFF

    def _next_txid(self):
        self.txid = 1 if self.txid >= 0xFE else self.txid + 1
        return self.txid

    def accept(self, timeout=120.0):
        print('Press the HotSync button (cradle or cable)...', flush=True)
        _, wake = self.padp.recv(None, timeout)
        if len(wake) < 10 or wake[0] != 1:
            raise ProtocolError('no CMP wakeup from the Palm: %s' % wake.hex())
        flags, version, baud = wake[1], struct.unpack('>H', wake[2:4])[0], struct.unpack('>I', wake[6:10])[0]
        if version >> 8 != 1:
            raise ProtocolError('CMP version %04x' % version)
        rate = min(self.baud, baud) if baud else self.baud
        out_flags = (0x80 if rate != 9600 else 0) | (0x10 if flags & 0x10 else 0)
        init = struct.pack('>BBHHI', 2, out_flags, 0x0101, 0, rate)
        self.padp.send(self._next_txid(), init)
        if flags & 0x10:
            self.padp.long = True
        if rate != 9600:
            time.sleep(0.05)
            self.port.set_speed(rate)
            time.sleep(0.05)
        self.rate = rate

    def dlp(self, cmd, args=()):
        """args: list of argument bytes (ids from 0x20). Returns the response's arguments."""
        body = bytes([cmd, len(args)])
        for i, a in enumerate(args):
            aid = 0x20 + i
            if len(a) < 256:
                body += bytes([aid, len(a)]) + a
            elif len(a) < 65536:
                body += bytes([aid | 0x80, 0]) + struct.pack('>H', len(a)) + a
            else:
                body += bytes([aid | 0x40, 0]) + struct.pack('>I', len(a)) + a
        txid = self._next_txid()
        self.padp.send(txid, body)
        _, rsp = self.padp.recv(txid)
        if rsp[0] != cmd | 0x80:
            raise ProtocolError('DLP answer 0x%02x to command 0x%02x' % (rsp[0], cmd))
        err = struct.unpack('>H', rsp[2:4])[0]
        if err:
            raise DLPError('DLP command 0x%02x: error %d' % (cmd, err))
        out, p = [], 4
        for _ in range(rsp[1]):
            aid = rsp[p]
            if aid & 0x40:
                n = struct.unpack('>I', rsp[p + 2:p + 6])[0]; p += 6
            elif aid & 0x80:
                n = struct.unpack('>H', rsp[p + 2:p + 4])[0]; p += 4
            else:
                n = rsp[p + 1]; p += 2
            out.append(rsp[p:p + n]); p += n
        return out

    def rpc(self, trap, params, reply='int'):
        """Run a system call on the Palm (DLP RPC). params, in call order: ('w', value) word,
        ('l', value) long, ('ref', bytes) a buffer passed by pointer (copied back).
        Returns (D0 or A0, [buffers after the call])."""
        body = struct.pack('>BBBBHIIH', DLP_PROCESS_RPC, 1, 0, 0, trap, 0, 0, len(params))
        for kind, v in reversed(params):             # the Palm takes them last first
            if kind == 'w':
                data, ref = struct.pack('>H', v & 0xFFFF), 0
            elif kind == 'l':
                data, ref = struct.pack('>I', v & 0xFFFFFFFF), 0
            else:
                data, ref = bytes(v), 1
            body += bytes([ref, len(data)]) + data + (b'\0' if len(data) & 1 else b'')
        txid = self._next_txid()
        self.padp.send(txid, body)
        _, rsp = self.padp.recv(txid)
        if rsp[0] != 0xAD:
            raise ProtocolError('RPC answer 0x%02x' % rsp[0])
        err = struct.unpack('>H', rsp[2:4])[0]
        if err:
            raise DLPError('RPC trap 0x%04x: error %d' % (trap, err))
        d0, a0 = struct.unpack('>II', rsp[8:16])
        outs, p = {}, 18
        for i in range(len(params) - 1, -1, -1):
            kind, v = params[i]
            n = 2 if kind == 'w' else 4 if kind == 'l' else len(v)
            if kind == 'ref':
                outs[i] = rsp[p + 2:p + 2 + n]
            p += 2 + ((n + 1) & ~1)
        return (a0 if reply == 'ptr' else d0), [outs.get(i) for i in range(len(params))]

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


PID_IP, PID_UN, PID_IT, PID_PK = 0x4950, 0x554E, 0x6974, 0x504B     # 'IP' 'UN' 'it' 'PK'


def fourcc(s):
    return struct.unpack('>I', s.encode('latin-1'))[0]


def nvpref_get(hs, creator, pid, cap=96):
    err, (_, _, buf, size) = hs.rpc(TRAP_HWR_NVPREF_GET, [('l', fourcc(creator)), ('w', pid),
                                                          ('ref', bytes(cap)), ('ref', struct.pack('>H', cap))])
    if err & 0xFFFF:
        return None
    return buf[:struct.unpack('>H', size)[0]]


def nvpref_set(hs, creator, pid, data):
    err, _ = hs.rpc(TRAP_HWR_NVPREF_SET, [('l', fourcc(creator)), ('w', pid),
                                          ('ref', data or b'\0'), ('w', len(data))])
    if err & 0xFFFF:
        raise DLPError("HwrNVPrefSet '%s' #%d: error 0x%04x" % (creator, pid, err & 0xFFFF))


def read_mem(hs, addr, n):
    """Copy n bytes of the Palm's memory (MemMove into an RPC buffer)."""
    out = b''
    while n > 0:
        k = min(n, 200)
        _, (buf, _, _) = hs.rpc(TRAP_MEM_MOVE, [('ref', bytes(k)), ('l', addr), ('l', k)])
        out += buf
        addr += k
        n -= k
    return out


def rom_token(hs, token):
    err, (_, _, ptr, size) = hs.rpc(TRAP_HWR_GET_ROM_TOKEN, [('w', 0), ('l', fourcc(token)),
                                                             ('ref', bytes(4)), ('ref', bytes(2))])
    if err & 0xFFFF:
        return None
    n = struct.unpack('>H', size)[0]
    return read_mem(hs, struct.unpack('>I', ptr)[0], n) if n else b''


def battery_mv(hs, selector):
    """HwrBattery(selector, &word): 2 = AAA cells, 3 = transmitter NiCd, in mV."""
    err, (_, buf) = hs.rpc(TRAP_HWR_BATTERY, [('w', selector), ('ref', bytes(4))])
    if err & 0xFFFF:
        return None
    return struct.unpack('>H', buf[:2])[0]


# ---------------------------------------------------------------- commands

def man_text(man):
    if man >= 0x30:
        return 'activated MAN'
    if man >= 0x20:
        return 'temporary MAN: not activated'
    return 'none: not activated'


def show_identity(hs):
    rec = nvpref_get(hs, 'rdio', 3, 18)
    print("Radio identity 'rdio' #3:", rec.hex() if rec else 'none')
    if rec and len(rec) >= 18:
        man = struct.unpack('>I', rec[8:12])[0]
        print('  MAN 0x%06X (%d): %s' % (man, man, man_text(man)))
        print('  network id 0x%04X' % struct.unpack('>H', rec[16:18])[0])
    r2 = nvpref_get(hs, 'rdio', 2, 8)
    print("Radio 'rdio' #2:", r2.hex() if r2 else 'none')
    ip = nvpref_get(hs, 'inet', PID_IP, 4)
    if ip and len(ip) == 4:
        print("INet 'IP' (the proxy): %d.%d.%d.%d" % tuple(ip))
    un = nvpref_get(hs, 'inet', PID_UN, 0x41)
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
    if k[:4] == b'Key2' and len(k) >= 8:
        print('  Key2 record, key version %d' % struct.unpack('>H', k[6:8])[0])


def show_battery(hs):
    nicd, aaa = battery_mv(hs, 3), battery_mv(hs, 2)
    if nicd is not None:
        print('Transmitter (NiCd): %.2f V' % (nicd / 1000))
    if aaa is not None:
        print('AAA cells: %.2f V' % (aaa / 1000))


def drop_key_cache(hs):
    name = b'Local Security Database\0'
    try:
        hs.dlp(DLP_DELETE_DB, [bytes([0, 0]) + name])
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


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('-p', '--port', default='/dev/ttyUSB0')
    ap.add_argument('-b', '--baud', type=int, default=57600, choices=sorted(BAUDS))
    ap.add_argument('-d', '--debug', action='store_true', help='print every packet')
    ap.add_argument('command', choices=['info', 'read', 'read-key', 'set-key', 'del-key', 'set-man',
                                        'deactivate', 'battery'])
    ap.add_argument('args', nargs='*')
    a = ap.parse_args()

    if a.command == 'set-key':
        if len(a.args) != 1:
            ap.error('set-key HEX|KEYFILE')
        rec = key_record(a.args[0])
        if len(rec) != 54 or rec[:4] != b'Key2':
            ap.error('the key must be the 54-byte Key2 record (palmsec.py pub prints it)')
    if a.command == 'set-man':
        if not 1 <= len(a.args) <= 2:
            ap.error('set-man MAN [USER]')
        man = int(a.args[0], 0)
        if not 0x30 <= man <= 0xFFFFFF:
            ap.error('MAN must be 0x30..0xFFFFFF')

    hs = HotSync(a.port, a.baud, a.debug)
    status = 0
    try:
        hs.accept()
        print('Connected at %d bit/s' % hs.rate)
        hs.dlp(DLP_OPEN_CONDUIT)
        if a.command == 'info':
            si = hs.dlp(DLP_READ_SYS_INFO)
            if si and len(si[0]) >= 4:
                print('ROM version 0x%08X' % struct.unpack('>I', si[0][:4])[0])
            ui = hs.dlp(DLP_READ_USER_INFO)
            if ui and len(ui[0]) > 30:
                nlen = ui[0][28]
                print('HotSync user:', repr(ui[0][30:30 + nlen].split(b'\0')[0].decode('latin-1')))
            for t in ('snum', 'mbtx'):
                v = rom_token(hs, t)
                print("ROM token '%s':" % t, v.hex() if v is not None else 'none')
            show_identity(hs)
            show_key(hs)
            show_battery(hs)
        elif a.command == 'read':
            show_identity(hs)
        elif a.command == 'read-key':
            show_key(hs)
        elif a.command == 'battery':
            show_battery(hs)
        elif a.command == 'set-key':
            print("writing 'SECU' 'PK', key version %d" % struct.unpack('>H', rec[6:8])[0])
            nvpref_set(hs, 'SECU', PID_PK, rec)
            drop_key_cache(hs)
            show_key(hs)
        elif a.command == 'del-key':
            nvpref_set(hs, 'SECU', PID_PK, b'')
            drop_key_cache(hs)
            show_key(hs)
        elif a.command in ('set-man', 'deactivate'):
            cur = nvpref_get(hs, 'rdio', 3, 18)
            rec = bytearray(cur if cur and len(cur) == 18 else
                            bytes.fromhex('00000020' '0000002f' '00000000' '00018aa0' 'b433'))
            new = man if a.command == 'set-man' else 0
            rec[8:12] = struct.pack('>I', new)
            print("writing 'rdio' #3:", bytes(rec).hex())
            nvpref_set(hs, 'rdio', 3, bytes(rec))
            if a.command == 'set-man':
                # 'inet' 'IP' is the proxy address, not the unit's: leave it alone
                if len(a.args) > 1:
                    nvpref_set(hs, 'inet', PID_UN, a.args[1].encode('latin-1') + b'\0')
            else:
                nvpref_set(hs, 'inet', PID_UN, b'')
            print('done: soft-reset the Palm (the radio reads its identity when it starts)')
    except (ProtocolError, DLPError) as e:
        print('error:', e, file=sys.stderr)
        status = 1
    finally:
        try:
            hs.end(status)
        except Exception:
            pass
    return status


if __name__ == '__main__':
    sys.exit(main())
