#!/usr/bin/env python3
"""Synthesize Palm VII-style uplink Mobitex frames as complex IQ (cf32) for offline osmocom tests.

usage: mkup.py out.cf32 frame [frame ...]
  frame = born | hpdata14 | abd14 | sbfack<seq>
  sbfack<seq>: the extended battery saving short ACK <SBF_ACK> (MASC; docs/mobitex/14):
  header CFlags bit 0, one short block MAN 0x20|seq + CRC (6 codewords), sent twice back to back
Each frame is a burst (bitsync 0x3333, frame sync 0xB433, header base 1 area 1 CFlags 0,
blocks as the Palm builds them: one data stream = link control 6 + MPAK 8 + payload),
separated by 1.5 s of noise. 240 kS/s, FSK +-2.5 kHz at 8 kb/s, -600 Hz offset, Gaussian-ish
shaping, ~25 dB SNR. Coding as osmocom frame.c / tools/burstdec/pydec.py (verified on real bursts).
"""
import sys, numpy as np

FS = 240000
H = [0xEC, 0xD3, 0xBA, 0x75]
MAN = 0x00002A
GATEWAY = 0x018AA0
ESN = 0x0B09C861          # this unit's ESN (Diagnostics MSN 11/2/116833)


def par(d):
    return sum(((bin(d & h).count('1') & 1) << (3 - i)) for i, h in enumerate(H))


def fec(d):
    return (d << 4) | par(d)


def crc_bytes(data):
    """X.25 FCS (CRC-CCITT from 0xFFFF, complemented) of any length; equals crc() for 18 bytes.
    The short block's CRC (crc() holds start values for 18 bytes only)."""
    c = 0xFFFF
    for b in data:
        x = (c ^ b) & 0xFF
        x = (x ^ (x << 4)) & 0xFF
        c = ((c >> 8) ^ (x << 8) ^ (x << 3) ^ (x >> 4)) & 0xFFFF
    return c ^ 0xFFFF


def crc(data):
    sr, cr = 0xF8E7, 0x2A5D
    for byte in data:
        for j in range(8):
            if (byte >> j) & 1:
                cr ^= sr
            sr = ((sr << 1) ^ 0x0811) & 0xFFFF if sr & 0x8000 else (sr << 1) & 0xFFFF
    return cr


def scr(n):
    sr, out = 0x1E, []
    for _ in range(n):
        o = (sr & 1) ^ ((sr >> 4) & 1)
        sr >>= 1
        sr |= o << 8
        out.append(o)
    return out


def rotl9(v, n):
    n %= 9
    return ((v << n) | (v >> (9 - n))) & 0x1FF


def esn_code(e):
    hi = rotl9((e >> 9) & 0x1FF, ((e >> 24) & 3) + 3)
    lo = rotl9(e & 0x1FF, ((e >> 18) & 3) + 4)
    return (e & 0xFFFC0000) | (((hi << 9) | lo) ^ 0x2AAAA)


def short_frame_bits(data):
    """<SBF_ACK> (docs/mobitex/14): header with CFlags bit 0, a block of 4 data bytes + CRC-16 as 6
    codewords (CRC: the X.25 FCS of the 4 bytes), interleaved column-wise (12 x 6) and PRBS9-whitened
    as a normal block; the same bits as a RIM 950 sends"""
    c = crc_bytes(data)
    cws = [fec(x) for x in list(data) + [c >> 8, c & 0xFF]]
    blk = [0] * 72
    for i in range(6):
        for j in range(12):
            blk[j * 6 + i] = (cws[i] >> (11 - j)) & 1
    s = scr(72)
    return ([int(c) for c in '0011001100110011' * 2 + '1011010000110011'] + header_bits(cflags=1)
            + [b ^ s[i] for i, b in enumerate(blk)])


def header_bits(base=1, area=1, cflags=0):
    cb1 = ((base & 0x3F) << 2) | ((area >> 4) & 3)
    cb2 = ((area & 0xF) << 4) | (cflags & 0xF)
    b = [(cb1 >> (7 - i)) & 1 for i in range(8)] + [(cb2 >> (7 - i)) & 1 for i in range(8)]
    b += [(par(cb1) >> (3 - i)) & 1 for i in range(4)] + [(par(cb2) >> (3 - i)) & 1 for i in range(4)]
    return b


def frame_bits(stream, bad=()):
    """stream: frame data bytes (link control + MPAK + payload), padded to whole blocks.
    bad: block indices sent with a wrong CRC (the receiver finds them bad; loss tests)"""
    n = (len(stream) + 17) // 18
    stream = list(stream) + [0] * (18 * n - len(stream))
    bits = [int(c) for c in '0011001100110011' * 2 + '1011010000110011'] + header_bits()
    s = scr(240 * n)
    for k in range(n):
        d = stream[18 * k:18 * k + 18]
        c = crc(d) ^ (0x5A5A if k in bad else 0)
        cws = [fec(x) for x in d + [c >> 8, c & 0xFF]]
        blk = [0] * 240
        for i in range(20):
            for j in range(12):
                blk[j * 20 + i] = (cws[i] >> (11 - j)) & 1
        bits += [b ^ s[240 * k + i] for i, b in enumerate(blk)]
    return bits


def mrm(seq, mpak):
    L = 6 + len(mpak)
    n = (L + 17) // 18
    bl = L - 18 * (n - 1)
    lc = [MAN >> 16, (MAN >> 8) & 0xFF, MAN & 0xFF, 0x80 | (((bl >> 4) & 1) << 5) | 0x01, ((bl & 0xF) << 4) | seq, n]
    return lc + list(mpak)


def mpak(sender, addressee, flags, ctype, payload):
    return [sender >> 16, (sender >> 8) & 0xFF, sender & 0xFF,
            addressee >> 16, (addressee >> 8) & 0xFF, addressee & 0xFF, flags, ctype] + list(payload)


def frames(name):
    if name == 'born':   # DTESERV BORN (0xC6) from own MAN to MAN 1, coded ESN, status seq 0xF
        x = esn_code(ESN)
        return mrm(0xF, mpak(MAN, 1, 0, 0xC6, [x >> 24, (x >> 16) & 0xFF, (x >> 8) & 0xFF, x & 0xFF]))
    if name == 'hpdata14':   # HPDATA to the gateway: time 0, HPID 5, 08 00, 216-byte "IP" -> 14 blocks
        ip = [0x45, 0, 0, 216] + [(i * 7) & 0xFF for i in range(212)]
        return mrm(1, mpak(MAN, GATEWAY, 0, 0x04, [0, 0, 0, 5, 0x08, 0x00] + ip))
    if name == 'abd14':
        return [MAN >> 16, (MAN >> 8) & 0xFF, MAN & 0xFF, 0x06, 14, 1, 0] + [0] * 11
    raise SystemExit('unknown frame ' + name)


def modulate(bits):
    sps = FS // 8000
    nrz = np.repeat(np.array(bits) * 2.0 - 1.0, sps)
    g = np.exp(-0.5 * (np.arange(-2 * sps, 2 * sps + 1) / (0.45 * sps)) ** 2)
    f = np.convolve(nrz, g / g.sum(), 'same') * 2500.0 - 600.0
    ph = 2 * np.pi * np.cumsum(f) / FS
    return np.exp(1j * ph)


def main():
    out = sys.argv[1]
    rng = np.random.default_rng(1)
    parts = [np.zeros(int(1.5 * FS), complex)]
    for name in sys.argv[2:]:
        if name.startswith('sbfack'):
            sb = short_frame_bits([MAN >> 16, (MAN >> 8) & 0xFF, MAN & 0xFF, 0x20 | int(name[6:] or 1)])
            parts.append(modulate(sb + sb))
        else:
            parts.append(modulate(frame_bits(frames(name))))
        parts.append(np.zeros(int(1.5 * FS), complex))
    sig = np.concatenate(parts)
    sig = sig + (rng.normal(size=len(sig)) + 1j * rng.normal(size=len(sig))) * 0.04
    sig.astype(np.complex64).tofile(out)
    print(out, len(sig) / FS, 's')


if __name__ == '__main__':
    main()
