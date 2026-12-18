#!/usr/bin/env python3
"""RIM BlackBerry (handheld software 2.x) compression, as used in the mail container.

The compressed stream is a sequence of blocks, each coding up to 4096 bytes:

  0x2? LEN_hi LEN_lo  <LZ bit stream>            LZ77, 16-byte window
  0xC0 LEN_hi LEN_lo  <LEN raw bytes>            stored
  0xCA IDX_hi IDX_lo  <5 weight bytes> <bits>    BWT + move-to-front + RLE + Huffman
  0x1?                                            end of stream

compress() reproduces the handheld's encoder byte for byte (same block choice,
same match search, same sort, same Huffman tree); decompress() accepts every
block kind.  Format: docs/mobitex/blackberry.md (container).
"""
import os

CHUNK = 4096
PAD = 8                       # the container's stream coder works in groups of this many bytes

BLOCK_END = 0x1               # block type: the high nibble of the first byte
BLOCK_LZ = 0x2
BLOCK_STORED = 0xC0           # these two: the whole first byte
BLOCK_BWT = 0xCA
END_BYTE = 0x10
LZ_BYTE = 0x20

LZ_WINDOW = 16
LZ_DIST_BITS = 5
LZ_LEN_BITS = 4
LZ_MAX_SHARE = (2, 5)         # an LZ block is used when it is below 2/5 of the input

# move-to-front start table (256 distinct bytes, English text order first)
BYTE_VALUES = 256
BYTE_BITS = 8
MTF_INIT = (b' etnoairsldcp\nhumg,wfy.vIbCMS9kAP1DRTEWx()7B5N-HU":\'0/236F4LO8+JKZ@Gz?VYjq'
            b'!#$%&*;<=>QX[\\]^_`{|}~'
            + bytes(range(0x00, 0x0a)) + bytes(range(0x0b, 0x20)) + bytes(range(0x7f, 0x100)))
assert len(MTF_INIT) == BYTE_VALUES and len(set(MTF_INIT)) == BYTE_VALUES

# 11 symbol groups (Huffman leaves): group g covers values BASE[g] .. BASE[g]+SIZE[g]-1,
# the value inside the group follows the Huffman code as EXTRA[g] raw bits.
# Values 0..255 are MTF indexes / run counts, 256 ends the block.
SIZE = (1, 1, 2, 2, 4, 4, 8, 8, 16, 32, 178)
EXTRA = (0, 0, 1, 1, 2, 2, 3, 3, 4, 5, 8)
BASE = (0, 1, 2, 4, 6, 10, 14, 22, 30, 46, 78, 257)
EOB = 256
GROUPS = 11                   # the tree's leaves are nodes 0..10, its inner nodes 11..20
NODES = 2 * GROUPS - 1
ROOT = NODES - 1
ZERO_WEIGHT = 32              # group 0's weight: the others are scaled to it
WEIGHT_MAX = 15               # the other weights are sent as 4-bit values
RUN_MIN = 4                   # a run of this many equal values carries an extra count
RUN_MAX = 258
INDEX_BYTES = 2
STORE_MARGIN = 10             # bytes the estimate adds for the BWT block's header


class FormatError(ValueError):
    pass


def _group(v):
    for g in range(GROUPS):
        if v < BASE[g + 1]:
            return g
    raise ValueError(v)


def _group_count(freq, g):
    return sum(freq[BASE[g]:BASE[g] + SIZE[g]])


# ---------------------------------------------------------------- bit I/O

class BitWriter:
    """MSB first, zero padded to a byte boundary."""

    def __init__(self):
        self.out = bytearray()
        self.acc = 0
        self.n = 0

    def put(self, v, n):
        self.acc = (self.acc << n) | (v & ((1 << n) - 1))
        self.n += n
        while self.n >= BYTE_BITS:
            self.n -= BYTE_BITS
            self.out.append((self.acc >> self.n) & 0xff)
        self.acc &= (1 << self.n) - 1

    def flush(self):
        if self.n:
            self.put(0, 8 - self.n)
        return bytes(self.out)


class Reader:
    def __init__(self, data):
        self.d = data
        self.p = 0
        self.acc = 0
        self.n = 0

    def byte(self):
        if self.p >= len(self.d):
            raise FormatError('truncated')
        b = self.d[self.p]
        self.p += 1
        return b

    def word(self):
        return (self.byte() << 8) | self.byte()

    def bits_reset(self):
        self.acc = 0
        self.n = 0

    def bits(self, n):
        while self.n < n:
            self.acc = (self.acc << 8) | self.byte()
            self.n += 8
        self.n -= n
        v = self.acc >> self.n
        self.acc &= (1 << self.n) - 1
        return v


# ---------------------------------------------------------------- Huffman tree

def _lightest(w, parent, before):
    """The parentless node of least weight below node `before`, ties to the higher node number"""
    best, res = 255, 0
    for a in range(before - 1, -1, -1):
        if parent[a] == 0 and w[a] < best:
            res, best = a, w[a]
    return res


def build_tree(w):
    """w: 11 leaf weights (bytes).  Returns (left, right, codes, lengths).
    Nodes 0..10 leaves, 11..20 internal, 20 the root.  Each step joins the two
    parentless nodes of least weight, ties to the higher node number; the first
    picked becomes the 0 (left) child."""
    w = list(w) + [0] * (NODES - GROUPS)
    parent = [0] * NODES
    left = [0] * NODES
    right = [0] * NODES
    for k in range(GROUPS, NODES):
        a = _lightest(w, parent, k)
        parent[a] = k
        b = _lightest(w, parent, k)
        parent[b] = k
        w[k] = (w[a] + w[b]) & 0xff
        left[k], right[k] = a, b
    codes, lens = [], []
    for leaf in range(GROUPS):
        code, n, cur, p = 0, 0, leaf, parent[leaf]
        while p:
            code |= (1 if right[p] == cur else 0) << n
            n += 1
            cur, p = p, parent[p]
        codes.append(code)
        lens.append(n)
    return left, right, codes, lens


# ---------------------------------------------------------------- decoder

def _lz_block(r, length):
    out = bytearray()
    r.bits_reset()
    while len(out) < length:
        if r.bits(1) == 0:
            out.append(r.bits(8))
        else:
            dist = r.bits(LZ_DIST_BITS)
            n = r.bits(LZ_LEN_BITS)
            if dist == 0 or dist > len(out):
                raise FormatError('LZ distance %d at %d' % (dist, len(out)))
            for _ in range(n):
                out.append(out[-dist])
    return bytes(out)          # the handheld passes on any overshoot as well


def _bwt_symbols(r, left, right):
    """The block's move-to-front indexes, the runs expanded"""
    def sym():
        node = ROOT
        while node >= GROUPS:
            node = right[node] if r.bits(1) else left[node]
        return r.bits(EXTRA[node]) + BASE[node]

    m = bytearray()
    prev, cnt = None, 1
    while True:
        v = sym()
        if v == EOB or len(m) >= CHUNK:
            return m
        m.append(v & 0xff)
        if v == prev:
            cnt += 1
            if cnt == RUN_MIN:
                k = min(sym(), CHUNK - len(m))
                m.extend(bytes([v & 0xff]) * k)
                prev, cnt = None, 1
        else:
            prev, cnt = v, 1


def _inverse_mtf(m):
    t = bytearray(MTF_INIT)
    last = bytearray(len(m))
    for i, x in enumerate(m):
        c = t[x]
        last[i] = c
        if x:
            del t[x]
            t.insert(0, c)
    return last


def _inverse_bwt(last, idx):
    n = len(last)
    if idx >= n:
        raise FormatError('BWT index %d >= %d' % (idx, n))
    cnt = [0] * 257
    for c in last:
        cnt[c + 1] += 1
    for c in range(256):
        cnt[c + 1] += cnt[c]
    following = [0] * n
    for i, c in enumerate(last):
        following[cnt[c]] = i
        cnt[c] += 1
    out = bytearray(n)
    p = idx
    for k in range(n):
        out[k] = last[p]
        p = following[p]
    return bytes(out)


def _bwt_block(r):
    idx = r.word()
    w = [ZERO_WEIGHT]
    for _ in range((GROUPS - 1) // 2):
        b = r.byte()
        w += [b & 0xf, b >> 4]
    left, right, _, _ = build_tree(w)
    r.bits_reset()   # the handheld keeps its bit buffer; leftovers are the zero padding
    m = _bwt_symbols(r, left, right)
    if not m:
        raise FormatError('empty block')
    return _inverse_bwt(_inverse_mtf(m), idx)


def decompress(data, strict=True):
    """Decode a compressed stream (the bytes after the container coding byte).
    Returns the plain bytes.  With strict=False returns (bytes, bytes_used);
    the coder consumes whole 8-byte groups, so in the container the coded part
    ends at bytes_used rounded up to a multiple of 8 (zero fill)."""
    r = Reader(data)
    out = bytearray()
    while True:
        b = r.byte()
        if b >> 4 == BLOCK_END:
            break
        if b >> 4 == BLOCK_LZ:
            n = r.word()
            if n == 0:
                raise FormatError('empty LZ block')
            out += _lz_block(r, n)
        elif b == BLOCK_STORED:
            n = r.word()
            if n == 0 or n > CHUNK:
                raise FormatError('stored length %d' % n)
            out += bytes(r.byte() for _ in range(n))
        elif b == BLOCK_BWT:
            out += _bwt_block(r)
        else:
            raise FormatError('block byte %02x' % b)
    if strict:
        return bytes(out)
    return bytes(out), r.p


# ---------------------------------------------------------------- encoder

def _match(buf, pos, win, look):
    """(length, distance) of the longest match the handheld's search finds at pos"""
    n = len(buf)
    best, dist = 0, 0
    for d in range(1, win + 1):
        s = pos - d
        if buf[s] != buf[pos]:
            continue
        k = 1
        if pos + 1 < n and buf[s + 1] == buf[pos + 1]:
            while k <= look - 2:
                k += 1
                if buf[s + k] != buf[pos + k]:
                    break
        if best < k:
            best, dist = k, d
    return best, dist


def _lz_trial(buf):
    """The encoder's LZ pass.  Returns the coded bytes, or None when it gave up
    (output grew past half the input)."""
    n = len(buf)
    bw = BitWriter()
    pos, win = 0, 0
    look = min(LZ_WINDOW, n)
    while look > 0:
        # the handheld's writer holds back a full byte until the 9th bit comes:
        # its byte count is (bits - 1) // 8
        bits = len(bw.out) * 8 + bw.n
        if bits and (bits - 1) // 8 > n // 2:
            return None
        best, dist = _match(buf, pos, win, look)
        if best > 1:
            bw.put(1, 1)
            bw.put(dist, LZ_DIST_BITS)
            bw.put(best, LZ_LEN_BITS)
        else:
            bw.put(0, 1)
            bw.put(buf[pos], 8)
            best = 1
        for _ in range(best):
            pos += 1
            if look + pos > n:
                look -= 1
            if win < LZ_WINDOW:
                win += 1
    return bw.flush()


QSORT_SEGMENT = 16            # the quicksort leaves segments up to this size + 1 to the insertion pass


def _partition(order, rot, lo, hi):
    """The handheld's partition around rot[order[hi]]; the pivot's final place"""
    i, j = lo - 1, hi
    pivot = rot[order[hi]]
    while i < j:
        while True:
            i += 1
            if rot[order[i]] >= pivot or i >= j:
                break
        if i >= j:
            break
        while True:
            j -= 1
            if rot[order[j]] <= pivot or i >= j:
                break
        if i >= j:
            break
        order[i], order[j] = order[j], order[i]
    order[hi], order[i] = order[i], order[hi]
    return i


def _qsort(order, rot, lo, hi):
    """The handheld's quicksort: the smaller side recursively, the larger in the loop"""
    while hi - lo > QSORT_SEGMENT:
        p = _partition(order, rot, lo, hi)
        if p - lo >= hi - p:
            _qsort(order, rot, p + 1, hi)
            hi = p - 1
        else:
            _qsort(order, rot, lo, p - 1)
            lo = p + 1


def _insertion_pass(order, rot):
    for i in range(1, len(order)):
        v = order[i]
        if rot[order[i - 1]] > rot[v]:
            j = i
            while True:
                order[j] = order[j - 1]
                j -= 1
                if j <= 0 or not rot[order[j - 1]] > rot[v]:
                    break
            order[j] = v


def _bwt(buf):
    """Sorted rotation start positions, sorted the handheld's way."""
    n = len(buf)
    dbl = buf + buf
    rot = [dbl[i:i + n] for i in range(n)]
    cnt = [0] * 256
    for c in buf:
        cnt[c] += 1
    for c in range(1, 256):
        cnt[c] += cnt[c - 1]
    order = [0] * n
    for i in range(n - 1, -1, -1):
        cnt[buf[i]] -= 1
        order[cnt[buf[i]]] = i
    for c in range(255):
        _qsort(order, rot, cnt[c], cnt[c + 1] - 1)
    _qsort(order, rot, cnt[255], n - 1)
    _insertion_pass(order, rot)
    return order


def _mtf(buf, order):
    t = bytearray(MTF_INIT)
    m = []
    for s in order:
        c = buf[s]
        x = t.index(c)
        m.append(x)
        if x:
            del t[x]
            t.insert(0, c)
    return m


def _runs(m, n):
    """Marks runs (the 4th of a run of 4 or more carries the extra count in bits 8 and up) and counts
    the values; the counts"""
    m.append(m[-1] + 1)
    freq = [0] * 256
    i = 0
    while i < n:
        v = m[i]
        k = 1
        while k < RUN_MAX and m[i + k] == v:
            k += 1
        if k >= RUN_MIN:
            m[i + RUN_MIN - 1] = v | ((k - RUN_MIN + 1) << 8)
            freq[v] += RUN_MIN
            freq[k - RUN_MIN] += 1
        else:
            freq[v] += k
        i += k
    if freq[0] == 0:
        freq[0] = 1
    return freq


def _weights(freq):
    w = []
    for g in range(GROUPS):
        w.append(((ZERO_WEIGHT * _group_count(freq, g) + freq[0] // 2) // freq[0]) & 0xff)
    return [w[0]] + [min(x, WEIGHT_MAX) for x in w[1:]]


def _huffman(m, n, codes, lens):
    bw = BitWriter()

    def put(v):
        g = _group(v)
        bw.put(codes[g], lens[g])
        bw.put(v - BASE[g], EXTRA[g])
    i = 0
    while i < n:
        v = m[i]
        put(v & 0xff)
        hi = v >> 8
        if hi:
            put(hi - 1)
            i += hi - 1
        i += 1
    put(EOB)
    return bw.flush()


def _bwt_block_enc(buf, prev_idx):
    """Returns (block bytes, primary index); block is stored when the estimate
    says the BWT/Huffman coding would not be shorter."""
    n = len(buf)
    order = _bwt(buf)
    idx = prev_idx
    for i in range(n - 1, -1, -1):
        if order[i] == 1:
            idx = i
            break
    m = _mtf(buf, [(s or n) - 1 for s in order])
    freq = _runs(m, n)
    w = _weights(freq)
    _, _, codes, lens = build_tree(w)
    est = sum((lens[g] + EXTRA[g]) * _group_count(freq, g) for g in range(GROUPS)) // 8 + STORE_MARGIN
    if est >= n:
        return bytes([BLOCK_STORED]) + (n & 0xffff).to_bytes(INDEX_BYTES, 'big') + bytes(buf), idx
    weights = [w[k] | (w[k + 1] << 4) for k in range(1, GROUPS, 2)]
    hdr = bytes([BLOCK_BWT]) + (idx & 0xffff).to_bytes(INDEX_BYTES, 'big') + bytes(weights)
    return hdr + _huffman(m, n, codes, lens), idx


def _pad8(b):
    return b + bytes(-len(b) % PAD)


def compress(data, pad8=True, chunk=CHUNK):
    """Encode like the handheld: per 4096-byte chunk an LZ block if the LZ pass
    gets below 2/5 of the chunk, else a BWT block, else a stored block.

    pad8: the container stream coder passes the compressor output on in
    8-byte groups and zero-fills the last one, also without a cipher; its
    decoder reads 8 bytes at a time and mis-reads a short last group.  So the
    stream after the coding byte must be a multiple of 8 bytes: keep pad8=True
    for anything sent to a handheld.  pad8=False gives the bare compressor
    output."""
    out = bytearray()
    idx = 0
    for p in range(0, len(data), chunk):
        buf = bytes(data[p:p + chunk])
        n = len(buf)
        lz = _lz_trial(buf)
        if lz is not None and 0 < len(lz) < LZ_MAX_SHARE[0] * n // LZ_MAX_SHARE[1]:
            out += bytes([LZ_BYTE]) + (n & 0xffff).to_bytes(INDEX_BYTES, 'big') + lz
        else:
            blk, idx = _bwt_block_enc(buf, idx)
            out += blk
    out.append(END_BYTE)
    return _pad8(bytes(out)) if pad8 else bytes(out)


def stored(data, pad8=True):
    """Simplest valid stream: stored blocks only (pad8 as for compress)."""
    out = bytearray()
    for p in range(0, len(data), CHUNK):
        b = data[p:p + CHUNK]
        out += bytes([BLOCK_STORED, len(b) >> 8, len(b) & 0xff]) + b
    out.append(END_BYTE)
    return _pad8(bytes(out)) if pad8 else bytes(out)


def _selftest():
    samples = [b'', b'a', b'hello', b'Hello hello hello world ' * 10, os.urandom(5000),
               b'x' * 10000, bytes(range(256)) * 20]
    for s in samples:
        c = compress(s)
        assert decompress(c) == s, s[:20]
        assert decompress(stored(s)) == s
        print(len(s), '->', len(c), c[:1].hex())
    print('round trip ok')
    # a published capture of a RIM 950's uplink (2002): the coded part of a container (coding byte 0x10 =
    # compressed, no cipher)
    kp = bytes.fromhex('c0004c021004136b696e6770696e4061747374616b652e636f6d010931363538393637'
                       '320007043c1116e40803466f6f0b0101f1044b8317940001020201000f53656c6c2074'
                       '6865206661726d2e0a10')
    assert compress(decompress(kp)) == kp
    print('captured handheld vector ok')


if __name__ == '__main__':
    _selftest()
