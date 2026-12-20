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
import bitstream

WINDOW_BITS = 11
WINDOW = 1 << WINDOW_BITS          # 2048
LEN_BITS = 4
MIN_MATCH = 2
MAX_MATCH = MIN_MATCH + (1 << LEN_BITS) - 1   # 17, what the format can carry
SAFE_MATCH = 16                    # keeps every token at <= 8 output bytes per compressed byte
VERSION_BITS = 2
EXPANSION_LIMIT = 8                # the Palm's output buffer, in bytes per compressed byte
MAX_CHAIN = 256                    # earlier positions tried per match search
PRUNE_EVERY = 4 * WINDOW           # input bytes between drops of positions out of the ring's reach


class Lz77Error(ValueError):
    pass


def max_expanded_size(compressed_len):
    """Output buffer the Palm allocates for a compressed body (Lz77LibMaxBufferSize, expand)."""
    return EXPANSION_LIMIT * compressed_len


class _Ring:
    """The expander's output and its 2 KB ring"""

    def __init__(self, limit, primer=b''):
        self.ring = bytearray(WINDOW)
        self.ring[1:1 + len(primer)] = primer
        self.position = (1 + len(primer)) & (WINDOW - 1)
        self.out = bytearray()
        self.limit = limit

    def put(self, byte):
        if self.limit and len(self.out) >= self.limit:
            raise Lz77Error('output buffer full (%d bytes)' % self.limit)
        self.out.append(byte)
        self.ring[self.position] = byte
        self.position = (self.position + 1) & (WINDOW - 1)

    def copy(self, position, length):
        for _ in range(length):
            self.put(self.ring[position])
            position = (position + 1) & (WINDOW - 1)


def _expand_tokens(reader, ring):
    """The tokens up to the end marker"""
    while True:
        if reader.bit():
            ring.put(reader.bits(8))
            continue
        position = reader.bits(WINDOW_BITS)
        if position == 0:
            return
        ring.copy(position, reader.bits(LEN_BITS) + MIN_MATCH)


def expand(data, version=0, limit=None, primer=b''):
    """Expand a stream. version: the useVerNum given to Lz77LibOpen (0: no version field).
    limit: output buffer size; None = 8 * len(data) as on the Palm, 0 = unlimited.
    primer: the expanded primer the ring holds before the stream, not part of the output."""
    data = bytes(data)
    if version not in (0, 1):
        raise Lz77Error('version must be 0 or 1')
    if len(primer) >= WINDOW:
        raise Lz77Error('primer longer than the ring')
    if limit is None:
        limit = max_expanded_size(len(data))
    reader = bitstream.BitReader(data)
    ring = _Ring(limit, primer)
    try:
        if version and reader.bits(VERSION_BITS) != version:
            raise Lz77Error('version field does not match')
        _expand_tokens(reader, ring)
    except bitstream.EndOfData:
        raise Lz77Error('input ends before the end marker') from None
    used = (reader.position + 7) >> 3
    if used != len(data):
        raise Lz77Error('%d bytes after the end marker' % (len(data) - used))
    return bytes(ring.out)


class _Matcher:
    """Earlier input positions by their first 2 bytes, for the match search"""

    def __init__(self, data, max_match, max_chain):
        self.data = data
        self.max_match = max_match
        self.max_chain = max_chain
        self.heads = {}          # 2-byte prefix -> input positions, most recent last
        self.pruned = 0

    def remember(self, start, end):
        for k in range(start, end):
            if k + 1 < len(self.data):
                self.heads.setdefault(self.data[k:k + 2], []).append(k)

    def longest(self, i):
        """(length, earlier position) of the longest match at input position i; length 0 for none"""
        data = self.data
        best_len, best_j = 0, -1
        limit = min(self.max_match, len(data) - i)
        if limit < MIN_MATCH:
            return best_len, best_j
        for tried, j in enumerate(reversed(self.heads.get(data[i:i + 2], ())), 1):
            if i - j > WINDOW - 1 or tried > self.max_chain:
                break
            if ((j + 1) & (WINDOW - 1)) == 0:
                continue     # ring position 0 is the end marker
            m = MIN_MATCH
            while m < limit and data[j + m] == data[i + m]:
                m += 1
            if m > best_len:
                best_len, best_j = m, j
                if m == limit:
                    break
        return best_len, best_j

    def prune(self, i):
        """Now and then: drop positions out of the ring's reach"""
        if i - self.pruned < PRUNE_EVERY:
            return
        self.pruned = i
        for key in list(self.heads):
            reachable = [p for p in self.heads[key] if i - p < WINDOW]
            if reachable:
                self.heads[key] = reachable
            else:
                del self.heads[key]


def compress(data, version=0, max_match=SAFE_MATCH, max_chain=MAX_CHAIN, primer=b''):
    """Compress with greedy matching. The result expands on the Palm within 8 * its length as long
    as max_match <= 16 (17 is valid for the format but may overflow INetLow's buffer).
    primer: bytes the expander's ring holds from position 1 on before the stream (Lz77LibOpen's primer,
    expanded); matches may copy from it."""
    if not MIN_MATCH <= max_match <= MAX_MATCH:
        raise ValueError('max_match must be %d..%d' % (MIN_MATCH, MAX_MATCH))
    if version not in (0, 1):
        raise ValueError('version must be 0 or 1')
    if len(primer) >= WINDOW:
        raise ValueError('primer longer than the ring')
    data = bytes(primer) + bytes(data)
    writer = bitstream.BitWriter()
    if version:
        writer.put(version, VERSION_BITS)
    matcher = _Matcher(data, max_match, max_chain)
    matcher.remember(0, len(primer))
    i = len(primer)
    while i < len(data):
        length, j = matcher.longest(i)
        if length >= MIN_MATCH:
            writer.put(0, 1)
            writer.put((j + 1) & (WINDOW - 1), WINDOW_BITS)
            writer.put(length - MIN_MATCH, LEN_BITS)
        else:
            writer.put(1, 1)
            writer.put(data[i], 8)
            length = 1
        matcher.remember(i, i + length)
        i += length
        matcher.prune(i)
    writer.put(0, 1)
    writer.put(0, WINDOW_BITS)
    return writer.getvalue()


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
