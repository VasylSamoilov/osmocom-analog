#!/usr/bin/env python3
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
"""Palm's LZ77 format as INetLib applications expand it with the Lz77 library ("Lz77.lib").

Used for CTP replies with ConvertTo = ctpConvNoneLZ77 (2, "raw data with LZ77, no primer"). The Palm
expands such a body the way Palm's SDK sample INetLow does (INetLowLz77Decompress; API in Lz77Mgr.h):
Lz77LibMaxBufferSize(lz77Expand, n) gives 8 * n, Lz77LibOpen(lz77Expand, useVerNum 0, no primer)
into a buffer of that size, one Lz77LibChunk over all n received bytes, Lz77LibClose returns the size.

Format (an LZSS with a 2 KB ring buffer):
  bits       MSB first: bit 7 of byte 0 is the first bit; multi-bit fields are sent MSB first.
  header     none. With useVerNum 1 (the only other value Lz77LibOpen takes) the stream starts with a
             2-bit version that expand checks against useVerNum; INetLow passes 0.
  literal    1, then the byte (8 bits)
  match      0, then a ring position (11 bits, 1..2047), then length - 2 (4 bits): length 2..17
  end        0, then position 0 (11 zero bits); no length field. Zero bits pad to a whole byte.
  ring       2048 bytes, all 0 at the start; the write position starts at 1 (not 0) and each output
             byte is stored at it, then it advances (mod 2048). A match copies `length` bytes one by
             one from ring[pos], ring[pos+1], ... (mod 2048), storing each as it goes, so a match
             may overlap the bytes it produces. The position is absolute in the ring, not a distance:
             output byte k sits at ring position (k + 1) mod 2048.
  checks     the stream must end with the end marker, and the end marker must be in the last byte:
             a byte after it is an error ("unfinished input buffer"), as is input that ends before it.
             Output beyond the buffer (8 * compressed size with INetLow's sizing) is an error, so a
             stream must not expand to more than 8 times its own length; a 17-byte match (16 bits)
             would, so compress() uses matches of at most 16 bytes by default.
"""

WINDOW_BITS = 11
WINDOW = 1 << WINDOW_BITS          # 2048
LEN_BITS = 4
MIN_MATCH = 2
MAX_MATCH = MIN_MATCH + (1 << LEN_BITS) - 1   # 17, what the format can carry
SAFE_MATCH = 16                    # keeps every token at <= 8 output bytes per compressed byte


class Lz77Error(ValueError):
    pass


class _BitReader:
    def __init__(self, data):
        self.d = data
        self.p = 0
        self.n = len(data) * 8

    def bits(self, count):
        if self.p + count > self.n:
            raise Lz77Error('input ends before the end marker')
        v = 0
        for _ in range(count):
            v = (v << 1) | ((self.d[self.p >> 3] >> (7 - (self.p & 7))) & 1)
            self.p += 1
        return v


class _BitWriter:
    def __init__(self):
        self.out = bytearray()
        self.acc = 0
        self.nacc = 0

    def bits(self, value, count):
        for i in range(count - 1, -1, -1):
            self.acc = (self.acc << 1) | ((value >> i) & 1)
            self.nacc += 1
            if self.nacc == 8:
                self.out.append(self.acc)
                self.acc = self.nacc = 0

    def finish(self):
        if self.nacc:
            self.out.append(self.acc << (8 - self.nacc))
            self.acc = self.nacc = 0
        return bytes(self.out)


def max_expanded_size(compressed_len):
    """Output buffer the Palm allocates for a compressed body (Lz77LibMaxBufferSize, expand)."""
    return 8 * compressed_len


def expand(data, version=0, limit=None):
    """Expand a stream. version: the useVerNum given to Lz77LibOpen (0: no version field).
    limit: output buffer size; None = 8 * len(data) as on the Palm, 0 = unlimited."""
    data = bytes(data)
    if version not in (0, 1):
        raise Lz77Error('version must be 0 or 1')
    if limit is None:
        limit = max_expanded_size(len(data))
    r = _BitReader(data)
    if version:
        if r.bits(2) != version:
            raise Lz77Error('version field does not match')
    ring = bytearray(WINDOW)
    wpos = 1
    out = bytearray()

    def put(b):
        nonlocal wpos
        if limit and len(out) >= limit:
            raise Lz77Error('output buffer full (%d bytes)' % limit)
        out.append(b)
        ring[wpos] = b
        wpos = (wpos + 1) & (WINDOW - 1)

    while True:
        if r.bits(1):
            put(r.bits(8))
            continue
        pos = r.bits(WINDOW_BITS)
        if pos == 0:
            break
        length = r.bits(LEN_BITS) + MIN_MATCH
        for _ in range(length):
            put(ring[pos])
            pos = (pos + 1) & (WINDOW - 1)
    if (r.p + 7) >> 3 != len(data):
        raise Lz77Error('%d bytes after the end marker' % (len(data) - ((r.p + 7) >> 3)))
    return bytes(out)


def compress(data, version=0, max_match=SAFE_MATCH, max_chain=256):
    """Compress with greedy matching. The result expands on the Palm within 8 * its length as long
    as max_match <= 16 (17 is valid for the format but may overflow INetLow's buffer)."""
    data = bytes(data)
    if not MIN_MATCH <= max_match <= MAX_MATCH:
        raise ValueError('max_match must be %d..%d' % (MIN_MATCH, MAX_MATCH))
    if version not in (0, 1):
        raise ValueError('version must be 0 or 1')
    w = _BitWriter()
    if version:
        w.bits(version, 2)
    n = len(data)
    heads = {}       # 2-byte prefix -> list of input positions (most recent last)
    i = 0
    pruned = 0

    def remember(k):
        if k + 1 < n:
            heads.setdefault(data[k:k + 2], []).append(k)

    while i < n:
        best_len, best_j = 0, -1
        limit = min(max_match, n - i)
        if limit >= MIN_MATCH:
            cand = heads.get(data[i:i + 2])
            if cand:
                tried = 0
                for j in reversed(cand):
                    if i - j > WINDOW - 1:
                        break
                    tried += 1
                    if tried > max_chain:
                        break
                    if ((j + 1) & (WINDOW - 1)) == 0:
                        continue     # ring position 0 is the end marker
                    m = 2
                    while m < limit and data[j + m] == data[i + m]:
                        m += 1
                    if m > best_len:
                        best_len, best_j = m, j
                        if m == limit:
                            break
        if best_len >= MIN_MATCH:
            w.bits(0, 1)
            w.bits((best_j + 1) & (WINDOW - 1), WINDOW_BITS)
            w.bits(best_len - MIN_MATCH, LEN_BITS)
            step = best_len
        else:
            w.bits(1, 1)
            w.bits(data[i], 8)
            step = 1
        for k in range(i, i + step):
            remember(k)
        i += step
        if i - pruned >= 4 * WINDOW:      # now and then drop positions out of reach
            pruned = i
            for key in list(heads):
                lst = [p for p in heads[key] if i - p < WINDOW]
                if lst:
                    heads[key] = lst
                else:
                    del heads[key]
    w.bits(0, 1)
    w.bits(0, WINDOW_BITS)
    return w.finish()


def _selftest():
    import random
    rnd = random.Random(1)
    text = (b'Palm VII web clipping over Mobitex. The quick brown fox jumps over the lazy dog. ' * 3
            + bytes(range(256)))
    cases = {
        'empty': b'',
        '1 byte': b'A',
        '2 bytes same': b'AA',
        'text': text,
        'repetitive text': b'abcabcabcabd' * 500,
        'random 64K': bytes(rnd.getrandbits(8) for _ in range(65536)),
        'zeros 64K': bytes(65536),
        'run 0xFF 5000': b'\xff' * 5000,
        'runs mixed': b''.join(bytes([rnd.getrandbits(8)]) * rnd.randint(1, 300) for _ in range(500)),
        'ring wrap': (bytes(rnd.getrandbits(8) for _ in range(3000)) + b'x' * 100) * 3,
    }
    ok = True
    for name, d in cases.items():
        for mm in (SAFE_MATCH, MAX_MATCH):
            c = compress(d, max_match=mm)
            try:
                e = expand(c, limit=0)
            except Lz77Error as ex:
                e = ex
            fits = len(d) <= max_expanded_size(len(c))
            good = e == d and (fits or mm == MAX_MATCH)
            ok &= good
            print('%-16s max %2d: %6d -> %6d bytes  %s%s' % (
                name, mm, len(d), len(c), 'ok' if e == d else 'MISMATCH',
                '' if fits else '  (exceeds 8x buffer)'))
    c = compress(b'')
    assert c == b'\x00\x00', c
    for bad, why in ((compress(b'hello') + b'\x00', 'trailing byte'), (compress(b'hello')[:-1], 'truncated')):
        try:
            expand(bad)
            print('accepted a stream with a %s' % why)
            ok = False
        except Lz77Error:
            pass
    assert expand(compress(b'hello world', version=1), version=1) == b'hello world'
    print('all ok' if ok else 'FAILED')
    return ok


if __name__ == '__main__':
    import sys
    sys.exit(0 if _selftest() else 1)
