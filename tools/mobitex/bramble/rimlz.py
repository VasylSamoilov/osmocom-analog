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

CHUNK = 4096

# move-to-front start table (256 distinct bytes, English text order first)
MTF_INIT = (b' etnoairsldcp\nhumg,wfy.vIbCMS9kAP1DRTEWx()7B5N-HU":\'0/236F4LO8+JKZ@Gz?VYjq!#$%&*;<=>QX[\\]^_`{|}~'
            + bytes(range(0x00, 0x0a)) + bytes(range(0x0b, 0x20)) + bytes(range(0x7f, 0x100)))
assert len(MTF_INIT) == 256 and len(set(MTF_INIT)) == 256

# 11 symbol groups (Huffman leaves): group g covers values BASE[g] .. BASE[g]+SIZE[g]-1,
# the value inside the group follows the Huffman code as EXTRA[g] raw bits.
# Values 0..255 are MTF indexes / run counts, 256 ends the block.
SIZE = (1, 1, 2, 2, 4, 4, 8, 8, 16, 32, 178)
EXTRA = (0, 0, 1, 1, 2, 2, 3, 3, 4, 5, 8)
BASE = (0, 1, 2, 4, 6, 10, 14, 22, 30, 46, 78, 257)
EOB = 256


class FormatError(ValueError):
    pass


def _group(v):
    for g in range(11):
        if v < BASE[g + 1]:
            return g
    raise ValueError(v)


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
        while self.n >= 8:
            self.n -= 8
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

def build_tree(w):
    """w: 11 leaf weights (bytes).  Returns (left, right, codes, lengths).
    Nodes 0..10 leaves, 11..20 internal, 20 the root.  Each step joins the two
    parentless nodes of least weight, ties to the higher node number; the first
    picked becomes the 0 (left) child."""
    w = list(w) + [0] * 10
    parent = [0] * 21
    left = [0] * 21
    right = [0] * 21
    for k in range(11, 21):
        pair = []
        for _ in range(2):
            best, res = 255, 0
            for a in range(k - 1, -1, -1):
                if parent[a] == 0 and w[a] < best:
                    res, best = a, w[a]
            parent[res] = k
            pair.append(res)
        a, b = pair
        w[k] = (w[a] + w[b]) & 0xff
        left[k], right[k] = a, b
    codes, lens = [], []
    for leaf in range(11):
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
            dist = r.bits(5)
            n = r.bits(4)
            if dist == 0 or dist > len(out):
                raise FormatError('LZ distance %d at %d' % (dist, len(out)))
            for _ in range(n):
                out.append(out[-dist])
    return bytes(out)          # the handheld passes on any overshoot as well


def _bwt_block(r):
    idx = (r.byte() << 8) | r.byte()
    w = [32]
    for _ in range(5):
        b = r.byte()
        w += [b & 0xf, b >> 4]
    left, right, _, _ = build_tree(w)
    r.bits_reset()   # the handheld keeps its bit buffer; leftovers are the zero padding

    def sym():
        node = 20
        while node >= 11:
            node = right[node] if r.bits(1) else left[node]
        return r.bits(EXTRA[node]) + BASE[node]

    m = bytearray()
    prev, cnt = None, 1
    while True:
        v = sym()
        if v == EOB or len(m) >= CHUNK:
            break
        m.append(v & 0xff)
        if v == prev:
            cnt += 1
            if cnt == 4:
                k = min(sym(), CHUNK - len(m))
                m.extend(bytes([v & 0xff]) * k)
                prev, cnt = None, 1
        else:
            prev, cnt = v, 1
    n = len(m)
    if n == 0:
        raise FormatError('empty block')
    # inverse move to front
    t = bytearray(MTF_INIT)
    L = bytearray(n)
    for i, x in enumerate(m):
        c = t[x]
        L[i] = c
        if x:
            del t[x]
            t.insert(0, c)
    # inverse BWT
    if idx >= n:
        raise FormatError('BWT index %d >= %d' % (idx, n))
    cnt = [0] * 257
    for c in L:
        cnt[c + 1] += 1
    for c in range(256):
        cnt[c + 1] += cnt[c]
    T = [0] * n
    for i, c in enumerate(L):
        T[cnt[c]] = i
        cnt[c] += 1
    out = bytearray(n)
    p = idx
    for k in range(n):
        out[k] = L[p]
        p = T[p]
    return bytes(out)


def decompress(data, strict=True):
    """Decode a compressed stream (the bytes after the container coding byte).
    Returns the plain bytes.  With strict=False returns (bytes, bytes_used);
    the coder consumes whole 8-byte groups, so in the container the coded part
    ends at bytes_used rounded up to a multiple of 8 (zero fill)."""
    r = Reader(data)
    out = bytearray()
    while True:
        b = r.byte()
        t = b >> 4
        if t == 1:
            break
        if t == 2:
            n = (r.byte() << 8) | r.byte()
            if n == 0:
                raise FormatError('empty LZ block')
            out += _lz_block(r, n)
        elif b == 0xC0:
            n = (r.byte() << 8) | r.byte()
            if n == 0 or n > CHUNK:
                raise FormatError('stored length %d' % n)
            out += bytes(r.byte() for _ in range(n))
        elif b == 0xCA:
            out += _bwt_block(r)
        else:
            raise FormatError('block byte %02x' % b)
    if strict:
        return bytes(out)
    return bytes(out), r.p


# ---------------------------------------------------------------- encoder

def _lz_trial(buf):
    """The encoder's LZ pass.  Returns the coded bytes, or None when it gave up
    (output grew past half the input)."""
    n = len(buf)
    bw = BitWriter()
    pos, win = 0, 0
    look = min(16, n)
    while look > 0:
        # the handheld's writer holds back a full byte until the 9th bit comes:
        # its byte count is (bits - 1) // 8
        bits = len(bw.out) * 8 + bw.n
        if bits and (bits - 1) // 8 > n // 2:
            return None
        best, dist = 0, 0
        for d in range(1, win + 1):
            s = pos - d
            if buf[s] == buf[pos]:
                k = 1
                if pos + 1 < n and buf[s + 1] == buf[pos + 1]:
                    while True:
                        if k > look - 2:
                            break
                        k += 1
                        if buf[s + k] != buf[pos + k]:
                            break
                if best < k:
                    best, dist = k, d
        if best > 1:
            bw.put(1, 1)
            bw.put(dist, 5)
            bw.put(best, 4)
        else:
            bw.put(0, 1)
            bw.put(buf[pos], 8)
            best = 1
        for _ in range(best):
            pos += 1
            if look + pos > n:
                look -= 1
            if win < 16:
                win += 1
    return bw.flush()


def _qsort(SA, rot, lo, hi):
    # the handheld's quicksort (segments of up to 17 left for the insertion pass)
    a1, a2 = lo, hi
    while a2 - a1 > 16:
        v7, v6 = a1 - 1, a2
        pv = rot[SA[a2]]
        while v7 < v6:
            while True:
                v7 += 1
                if rot[SA[v7]] >= pv:
                    break
                if v7 >= v6:
                    break
            if v7 >= v6:
                break
            while True:
                v6 -= 1
                if rot[SA[v6]] <= pv:
                    break
                if v7 >= v6:
                    break
            if v7 >= v6:
                break
            SA[v7], SA[v6] = SA[v6], SA[v7]
        piv = SA[a2]
        SA[a2] = SA[v7]
        SA[v7] = piv
        if v7 - a1 >= a2 - v7:
            _qsort(SA, rot, v7 + 1, a2)
            a2 = v7 - 1
        else:
            _qsort(SA, rot, a1, v7 - 1)
            a1 = v7 + 1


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
    SA = [0] * n
    for i in range(n - 1, -1, -1):
        cnt[buf[i]] -= 1
        SA[cnt[buf[i]]] = i
    for c in range(255):
        _qsort(SA, rot, cnt[c], cnt[c + 1] - 1)
    _qsort(SA, rot, cnt[255], n - 1)
    for i in range(1, n):
        v = SA[i]
        if rot[SA[i - 1]] > rot[v]:
            j = i
            while True:
                SA[j] = SA[j - 1]
                j -= 1
                if j <= 0 or not rot[SA[j - 1]] > rot[v]:
                    break
            SA[j] = v
    return SA


def _bwt_block_enc(buf, prev_idx):
    """Returns (block bytes, primary index); block is stored when the estimate
    says the BWT/Huffman coding would not be shorter."""
    n = len(buf)
    SA = _bwt(buf)
    idx = prev_idx
    for i in range(n - 1, -1, -1):
        if SA[i] == 1:
            idx = i
            break
    SA = [(s or n) - 1 for s in SA]
    # move to front
    t = bytearray(MTF_INIT)
    M = []
    for s in SA:
        c = buf[s]
        x = t.index(c)
        M.append(x)
        if x:
            del t[x]
            t.insert(0, c)
    # zero... any-value run length: 4th of a run >= 4 carries the extra count
    M.append(M[-1] + 1)
    freq = [0] * 256
    i = 0
    while i < n:
        v = M[i]
        k = 1
        while k < 258 and M[i + k] == v:
            k += 1
        if k >= 4:
            M[i + 3] = v | ((k - 3) << 8)
            freq[v] += 4
            freq[k - 4] += 1
        else:
            freq[v] += k
        i += k
    if freq[0] == 0:
        freq[0] = 1
    w = []
    for g in range(11):
        s = sum(freq[BASE[g]:BASE[g] + SIZE[g]])
        w.append(((32 * s + freq[0] // 2) // freq[0]) & 0xff)
    w = [w[0]] + [min(x, 15) for x in w[1:]]
    left, right, codes, lens = build_tree(w)
    est = sum((lens[g] + EXTRA[g]) * sum(freq[BASE[g]:BASE[g] + SIZE[g]]) for g in range(11)) // 8 + 10
    if est >= n:
        return bytes([0xC0, (n >> 8) & 0xff, n & 0xff]) + bytes(buf), idx
    bw = BitWriter()

    def put(v):
        g = _group(v)
        bw.put(codes[g], lens[g])
        bw.put(v - BASE[g], EXTRA[g])
    i = 0
    while i < n:
        v = M[i]
        put(v & 0xff)
        hi = v >> 8
        if hi:
            put(hi - 1)
            i += hi - 1
        i += 1
    put(EOB)
    hdr = bytes([0xCA, (idx >> 8) & 0xff, idx & 0xff] + [w[k] | (w[k + 1] << 4) for k in range(1, 11, 2)])
    return hdr + bw.flush(), idx


def _pad8(b):
    return b + bytes(-len(b) % 8)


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
        if lz is not None and 0 < len(lz) < 2 * n // 5:
            out += bytes([0x20, (n >> 8) & 0xff, n & 0xff]) + lz
        else:
            blk, idx = _bwt_block_enc(buf, idx)
            out += blk
    out.append(0x10)
    return _pad8(bytes(out)) if pad8 else bytes(out)


def stored(data, pad8=True):
    """Simplest valid stream: stored blocks only (pad8 as for compress)."""
    out = bytearray()
    for p in range(0, len(data), CHUNK):
        b = data[p:p + CHUNK]
        out += bytes([0xC0, len(b) >> 8, len(b) & 0xff]) + b
    out.append(0x10)
    return _pad8(bytes(out)) if pad8 else bytes(out)


if __name__ == '__main__':
    import os
    samples = [b'', b'a', b'hello', b'Hello hello hello world ' * 10, os.urandom(5000),
               b'x' * 10000, bytes(range(256)) * 20]
    for s in samples:
        c = compress(s)
        assert decompress(c) == s, s[:20]
        assert decompress(stored(s)) == s
        print(len(s), '->', len(c), c[:1].hex())
    print('round trip ok')
    # real handheld uplink (RIM 950, 2002 capture published by @stake): the coded
    # part of a container (coding byte 0x10 = compressed, no cipher)
    kp = bytes.fromhex('c0004c021004136b696e6770696e4061747374616b652e636f6d010931363538393637'
                       '320007043c1116e40803466f6f0b0101f1044b8317940001020201000f53656c6c2074'
                       '6865206661726d2e0a10')
    assert compress(decompress(kp)) == kp
    print('captured handheld vector ok')
