#!/usr/bin/env python3
"""Minimal GDB remote-protocol client for CloudPilot's GDB stub (emu started with --listen PORT).

  rsp.py PORT SECONDS name=hexaddr [name=hexaddr ...]
Sets a breakpoint at each address, continues, and on every hit prints the name, A6/A7 and a
few stack words, then continues. Counts hits until SECONDS have passed, then removes the
breakpoints and leaves the target running.
Addresses are absolute (hex).
"""
import os
import socket
import sys
import time

READ_CHUNK = 4096
PC_INDEX, SP_INDEX, A6_INDEX = 17, 15, 14     # in the 'g' answer: D0-D7, A0-A7, SR, PC
RAM_END = 0x80000                             # an argument pointer below this is shown
SHOW_DEFAULT = '5'                            # hits shown in full per breakpoint (RSP_SHOW)
CHECKSUM_DIGITS = 3                           # '#' and two hex digits end a packet


class RSP:
    def __init__(self, port):
        self.s = socket.create_connection(('127.0.0.1', port))
        self.s.settimeout(0.5)
        self.buf = b''

    def send(self, pkt):
        data = pkt.encode()
        self.s.sendall(b'$' + data + b'#%02x' % (sum(data) & 0xFF))
        return self.recv()

    def recv(self, timeout=5.0):
        t = time.time() + timeout
        while time.time() < t:
            i = self.buf.find(b'$')
            j = self.buf.find(b'#', i + 1)
            if i >= 0 and j >= 0 and len(self.buf) >= j + CHECKSUM_DIGITS:
                pkt = self.buf[i + 1:j].decode()
                self.buf = self.buf[j + CHECKSUM_DIGITS:]
                self.s.sendall(b'+')
                return pkt
            try:
                d = self.s.recv(READ_CHUNK)
                if not d:
                    break
                self.buf += d
            except socket.timeout:
                pass
        return None

    def regs(self):
        r = self.send('g')
        vals = [int(r[i:i + 8], 16) for i in range(0, len(r), 8)]
        return vals   # D0-D7, A0-A7, SR, PC

    def mem(self, addr, n):
        r = self.send('m%x,%x' % (addr, n))
        return bytes.fromhex(r) if r and not r.startswith('E') else b''


CONTINUE = b'$c#63'
INTERRUPT = b'\x03'


def show_hit(g, name, v):
    """The registers, the stack and what the first argument points to"""
    pc, sp = v[PC_INDEX], v[SP_INDEX]
    st = g.mem(sp, 16).hex()
    arg = int.from_bytes(g.mem(sp + 4, 4), 'big')
    am = g.mem(arg, 16).hex() if 0 < arg < RAM_END else ''
    print('HIT %-28s pc=%08x d0=%08x a6=%08x sp=%08x stack=%s *arg1=%s'
          % (name, pc, v[0], v[A6_INDEX], sp, st, am))


def trace(g, bps, secs):
    """Counts the hits of each breakpoint for secs seconds"""
    counts = {n: 0 for n in bps.values()}
    show = int(os.environ.get('RSP_SHOW', SHOW_DEFAULT))
    t_end = time.time() + secs
    g.s.sendall(CONTINUE)
    while time.time() < t_end:
        r = g.recv(timeout=0.5)
        if r is None or not r.startswith(('T', 'S')):
            continue
        v = g.regs()
        pc = v[PC_INDEX]
        name = bps.get(pc, hex(pc))
        counts[name] = counts.get(name, 0) + 1
        if counts[name] <= show:
            show_hit(g, name, v)
        if pc in bps:
            # step over the breakpoint: continuing at it would trap on it again at once
            g.send('z0,%x,2' % pc)
            g.send('s')
            g.send('Z0,%x,2' % pc)
        g.s.sendall(CONTINUE)
    return counts


def main():
    port, secs = int(sys.argv[1]), float(sys.argv[2])
    bps = {}
    for a in sys.argv[3:]:
        n, h = a.split('=')
        bps[int(h, 16)] = n
    g = RSP(port)
    g.send('?')
    for a in bps:
        print('Z0', bps[a], hex(a), g.send('Z0,%x,2' % a))
    counts = trace(g, bps, secs)
    g.s.sendall(INTERRUPT)
    g.recv()
    for a in bps:
        g.send('z0,%x,2' % a)
    g.s.sendall(CONTINUE)
    print('COUNTS', counts)


if __name__ == '__main__':
    main()
