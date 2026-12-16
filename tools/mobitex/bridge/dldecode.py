"""Streaming decoder for osmocom's Mobitex downlink IQ (cf32), for the emulator bridge.

feed(iq chunk) -> list of frames (header_word, [18-byte blocks], {indices of bad blocks});
header-only frames have no blocks; a frame whose primary block is bad is ('bad', header_word, 0).
FM discriminator, decimation to 6 samples/bit, DC-tracking slicer with a DPLL bit clock (as
osmocom's receiver), sync on the last 8 bit-sync bits + frame sync 0xB433, header (two (12,8)
codewords, checked), then 240-bit blocks: descrambling (9-bit LFSR, seed 0x1E, run on across the
frame), 20x12 de-interleave, (12,8) FEC, CRC-16 (SR 0xF8E7, CR 0x2A5D, poly 0x0811). The coding is
the one that decodes the real Palm VII bursts (tools/burstdec/pydec.py).
"""
import numpy as np

H = [0xEC, 0xD3, 0xBA, 0x75]
COL = [sum((((h >> b) & 1) << (3 - i)) for i, h in enumerate(H)) for b in range(7, -1, -1)] + [8, 4, 2, 1]
SYNC = 0xB433


def _par(d):
    return sum(((bin(d & h).count('1') & 1) << (3 - i)) for i, h in enumerate(H))


PAR = [_par(d) for d in range(256)]


def fec_decode(c):
    d = (c >> 4) & 0xFF
    s = PAR[d] ^ (c & 15)
    if s == 0:
        return d, 0
    if s in COL:
        c ^= 1 << (11 - COL.index(s))
        return (c >> 4) & 0xFF, 1
    return d, 2


def crc(data):
    sr, cr = 0xF8E7, 0x2A5D
    for byte in data:
        for j in range(8):
            if (byte >> j) & 1:
                cr ^= sr
            sr = ((sr << 1) ^ 0x0811) & 0xFFFF if sr & 0x8000 else (sr << 1) & 0xFFFF
    return cr


def scrambler(n):
    sr, out = 0x1E, []
    for _ in range(n):
        o = (sr & 1) ^ ((sr >> 4) & 1)
        sr >>= 1
        sr |= o << 8
        out.append(o)
    return out


MAX_BLOCKS = 32      # the Palm's receive buffer (osmocom MOBITEX_MAX_BLOCKS)
SCR = scrambler(240 * MAX_BLOCKS)


def decode_block(bits, k):
    """bits: 240 received bits of block k (0-based in the frame) -> (18 bytes, ok)"""
    b = [x ^ SCR[240 * k + i] for i, x in enumerate(bits)]
    out, bad = [], 0
    for i in range(20):
        cw = 0
        for j in range(12):
            cw = (cw << 1) | b[j * 20 + i]
        d, e = fec_decode(cw)
        bad |= e == 2
        out.append(d)
    ok = not bad and crc(out[:18]) == ((out[18] << 8) | out[19])
    return bytes(out[:18]), ok


class Decoder:
    def __init__(self, fs, deviation=2000.0, bitsync=0xCC):
        self.fs = fs
        self.dec = int(round(fs / 48000.0))         # to 48 kS/s, 6 samples per bit
        self.dev = deviation
        self.bitsync = bitsync & 0xFF
        self.prev = 1 + 0j
        self.rest = np.zeros(0)
        self.dc = 0.0
        self.ph = 0.0
        self.last = 0
        self.word = 0
        self.state = 0       # 0 hunt, 1 header, 2 blocks
        self.bits = []
        self.hdr = 0
        self.blocks = []
        self.nblocks = 1
        self.inv = False

    def feed(self, iq):
        frames = []
        z = np.concatenate([[self.prev], iq])
        self.prev = iq[-1] if len(iq) else self.prev
        f = np.angle(z[1:] * np.conj(z[:-1])) * self.fs / (2 * np.pi) / self.dev
        f = np.concatenate([self.rest, f])
        n = len(f) // self.dec
        self.rest = f[n * self.dec:]
        x48 = f[:n * self.dec].reshape(n, self.dec).mean(axis=1)
        step = 1 / 6.0
        for s in np.clip(x48, -1.0, 1.0):
            self.dc += (s - self.dc) * (step / (16.0 if self.state == 0 else 64.0))
            v = s - self.dc
            bit = 1 if v > 0 else 0
            if bit != self.last:
                self.last = bit
                self.ph += (0.5 - self.ph) * 0.35
            self.ph += step
            if self.ph < 1.0:
                continue
            self.ph -= 1.0
            b = self.last ^ (1 if self.inv else 0)
            fr = self._bit(b)
            if fr:
                frames.append(fr)
        return frames

    def _bit(self, b):
        if self.state == 0:
            self.word = ((self.word << 1) | (self.last)) & 0xFFFFFF
            target = (self.bitsync << 16) | SYNC
            if self.word == target:
                self.inv = False
            elif self.word == (~target & 0xFFFFFF):
                self.inv = True
            else:
                return None
            self.state, self.bits = 1, []
            return None
        self.bits.append(b)
        if self.state == 1 and len(self.bits) == 24:
            bb = self.bits
            c1 = int(''.join(map(str, bb[0:8])), 2)
            c2 = int(''.join(map(str, bb[8:16])), 2)
            p1 = int(''.join(map(str, bb[16:20])), 2)
            p2 = int(''.join(map(str, bb[20:24])), 2)
            d1, e1 = fec_decode((c1 << 4) | p1)
            d2, e2 = fec_decode((c2 << 4) | p2)
            self.bits = []
            if e1 == 2 or e2 == 2:
                self.state = 0
                return None
            base, area, cflags = d1 >> 2, ((d1 & 3) << 4) | (d2 >> 4), d2 & 0xF
            self.hdr = (base << 10) | (area << 4) | cflags
            if cflags & 0x3:         # header only: CFlags bit 0 or 1 (bit 2: FRI, opens the free cycle)
                self.state = 0
                return (self.hdr, [], set())
            self.state, self.blocks, self.nblocks = 2, [], 1
            return None
        if self.state == 2 and len(self.bits) == 240:
            data, ok = decode_block(self.bits, len(self.blocks))
            self.bits = []
            if not self.blocks:
                if not ok:              # no link control: neither whose nor how long
                    self.state = 0
                    return ('bad', self.hdr, 0)
                self.nblocks = max(1, min(MAX_BLOCKS, data[5]))
                self.bad = set()
            if not ok:                  # a later block: the receiver marks it bad
                self.bad.add(len(self.blocks))
            self.blocks.append(data)
            if len(self.blocks) >= self.nblocks:
                self.state = 0
                return (self.hdr, self.blocks, self.bad)
        return None
