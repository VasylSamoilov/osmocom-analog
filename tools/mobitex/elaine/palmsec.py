#!/usr/bin/env python3
"""Server side of the Palm VII https ("secure clipping") encryption, for a proxy that holds its own key.

The Palm encrypts the body of an https URL request (CTP, 10-ctp section 5) to the proxy's public key and
the proxy encrypts its reply with the same session key. The scheme (docs/mobitex/11-cml-clipper.md section 4):

  curve      sect163r1 (SEC 2), polynomial basis z^163 + z^7 + z^6 + z^3 + 1
  element    21 bytes, big-endian 168-bit number whose low 163 bits hold the coefficients of z^0..z^162
             in reverse order: the coefficient of z^i is bit (162 - i), i.e. the bit-reversed polynomial
  key record 'Key2' | UInt16 0 | UInt16 version | UInt16 42 | UInt16 0 | x (21) | y (21)        (54 bytes)
  request    UInt16 key version | UInt8 21 | x of the ephemeral public key (21) | UInt16 seq | 0 | 0
             | ciphertext | MIC (4)
  secret     SHA-1(x(d_server * R_ephemeral) as 21 bytes)                            (20 bytes)
  key        secret[0:16] | SHA-1(secret)[0:16] = K (8) | K1 (8) | K2 (8) | IV (8)
  cipher     DES-X in 64-bit CFB: keystream block = K2 ^ DES_K(register ^ K1), register = ciphertext
             block; a short last block is cut (the stream needs no padding)
  MIC        SHA-1(clear header | plaintext)[0:4], in the clear after the ciphertext
  response   UInt16 0 | UInt8 0 | UInt16 seq of the request | 0 | 0 | ciphertext | MIC (4), with the same
             K, K1, K2 and the cipher started again from IV

python3 palmsec.py genkey FILE [VERSION]   new key pair: FILE (private, JSON) and prints the Key2 record (hex)
python3 palmsec.py pub FILE                prints the Key2 record of a key file
python3 palmsec.py selftest
"""
import hashlib
import json
import os
import secrets
import sys

from Crypto.Cipher import DES

M = 163
F = (1 << 163) | (1 << 7) | (1 << 6) | (1 << 3) | 1
A = 0x07B6882CAAEFA84F9554FF8428BD88E246D2782AE2
B = 0x0713612DCDDCB40AAB946BDA29CA91F73AF958AFD9
G = (0x0369979697AB43897789566789567F787A7876A654, 0x00435EDB42EFAFB2989D51FEFCE3C80988F41FF883)
N = 0x03FFFFFFFFFFFFFFFFFFFF48AAB689C29CA710279B
MASK = (1 << M) - 1


def fmul(a, b):
    r = 0
    while b:
        if b & 1:
            r ^= a
        b >>= 1
        a <<= 1
        if a >> M:
            a ^= F
    return r


def fsqr(a):
    return fmul(a, a)


def finv(a):
    # a^(2^163 - 2)
    r, e = 1, (1 << M) - 2
    while e:
        if e & 1:
            r = fmul(r, a)
        a = fsqr(a)
        e >>= 1
    return r


def on_curve(P):
    x, y = P
    return fsqr(y) ^ fmul(x, y) == fmul(fsqr(x), x) ^ fmul(A, fsqr(x)) ^ B


def padd(P, Q):
    if P is None:
        return Q
    if Q is None:
        return P
    x1, y1 = P
    x2, y2 = Q
    if x1 == x2:
        if y1 != y2 or x1 == 0:
            return None
        lam = x1 ^ fmul(y1, finv(x1))
        x3 = fsqr(lam) ^ lam ^ A
        return x3, fsqr(x1) ^ fmul(lam ^ 1, x3)
    lam = fmul(y1 ^ y2, finv(x1 ^ x2))
    x3 = fsqr(lam) ^ lam ^ x1 ^ x2 ^ A
    return x3, fmul(lam, x1 ^ x3) ^ x3 ^ y1


def pmul(k, P):
    R = None
    while k:
        if k & 1:
            R = padd(R, P)
        P = padd(P, P)
        k >>= 1
    return R


def xmul(k, x):
    """x of k*P from x of P (Lopez-Dahab Montgomery ladder; None for the point at infinity)."""
    if k % N == 0 or x == 0:
        return None
    X1, Z1, X2, Z2 = x, 1, fsqr(fsqr(x)) ^ B, fsqr(x)
    for i in range(k.bit_length() - 2, -1, -1):
        if (k >> i) & 1:
            t1, t2 = fmul(X1, Z2), fmul(X2, Z1)
            Z1 = fsqr(t1 ^ t2); X1 = fmul(x, Z1) ^ fmul(t1, t2)
            X2s, Z2s = fsqr(X2), fsqr(Z2)
            X2, Z2 = fsqr(X2s) ^ fmul(B, fsqr(Z2s)), fmul(X2s, Z2s)
        else:
            t1, t2 = fmul(X2, Z1), fmul(X1, Z2)
            Z2 = fsqr(t1 ^ t2); X2 = fmul(x, Z2) ^ fmul(t1, t2)
            X1s, Z1s = fsqr(X1), fsqr(Z1)
            X1, Z1 = fsqr(X1s) ^ fmul(B, fsqr(Z1s)), fmul(X1s, Z1s)
    return None if Z1 == 0 else fmul(X1, finv(Z1))


def decompress(x):
    """A point with this x (either of the two: ECDH uses only x of the product)."""
    if x == 0:
        raise ValueError('x = 0')
    beta = x ^ A ^ fmul(B, fsqr(finv(x)))
    z, t = beta, beta                  # half-trace: sum of beta^(4^i), i = 0..81
    for _ in range((M - 1) // 2):
        t = fsqr(fsqr(t))
        z ^= t
    if fsqr(z) ^ z != beta:
        raise ValueError('x is not on the curve')
    P = (x, fmul(x, z))
    assert on_curve(P)
    return P


def _rev(v):
    return int(format(v & MASK, '0163b')[::-1], 2)


def elem_from_bytes(b):
    return _rev(int.from_bytes(b, 'big'))


def elem_to_bytes(e):
    return _rev(e).to_bytes(21, 'big')


def key_record(P, version):
    return b'Key2' + (0).to_bytes(2, 'big') + version.to_bytes(2, 'big') + (42).to_bytes(2, 'big') + \
        bytes(2) + elem_to_bytes(P[0]) + elem_to_bytes(P[1])


def parse_key_record(rec):
    if rec[:4] != b'Key2' or int.from_bytes(rec[8:10], 'big') != 42:
        raise ValueError('not a 42-byte Key2 record')
    P = (elem_from_bytes(rec[12:33]), elem_from_bytes(rec[33:54]))
    if not on_curve(P):
        raise ValueError('key is not on sect163r1')
    return int.from_bytes(rec[6:8], 'big'), P


class Key:
    def __init__(self, d, version, P=None):
        self.d, self.version = d, version
        if P is None:
            P = pmul(d, G)
        elif xmul(d, G[0]) != P[0]:
            raise ValueError('public key does not belong to the private key')
        self.P = P

    def record(self):
        return key_record(self.P, self.version)

    @classmethod
    def generate(cls, version):
        return cls(1 + secrets.randbelow(N - 1), version)

    @classmethod
    def load(cls, path):
        j = json.load(open(path))
        return cls(int(j['d'], 16), j['version'], parse_key_record(bytes.fromhex(j['record']))[1])

    def save(self, path):
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, 'w') as f:
            json.dump({'curve': 'sect163r1', 'version': self.version, 'd': '%x' % self.d,
                       'record': self.record().hex()}, f, indent=1)
            f.write('\n')


def session_key(shared_x):
    secret = hashlib.sha1(elem_to_bytes(shared_x)).digest()
    return secret[:16] + hashlib.sha1(secret).digest()[:16]


class DesxCfb:
    def __init__(self, key32):
        self.des = DES.new(key32[0:8], DES.MODE_ECB)
        self.k1, self.k2, self.reg = key32[8:16], key32[16:24], key32[24:32]

    def _ks(self):
        blk = self.des.encrypt(bytes(a ^ b for a, b in zip(self.reg, self.k1)))
        return bytes(a ^ b for a, b in zip(blk, self.k2))

    def crypt(self, data, decrypt):
        out = bytearray()
        for i in range(0, len(data), 8):
            blk = data[i:i + 8]
            o = bytes(a ^ b for a, b in zip(blk, self._ks()))
            out += o
            if len(blk) == 8:
                self.reg = blk if decrypt else o
        return bytes(out)


def mic(header, plaintext):
    return hashlib.sha1(header + plaintext).digest()[:4]


class Session:
    """One https exchange: open() an encrypted request, seal() the reply."""
    def __init__(self, key32, seq, version):
        self.key32, self.seq, self.version = key32, seq, version


def open_request(keys, data):
    """keys: {version: Key}. data: the encrypted part of the request (after the CTP head's ALIGN).
    Returns (Session, plaintext); raises ValueError on a wrong key version, bad point or MIC."""
    if len(data) < 28 + 4:
        raise ValueError('encrypted request too short')
    version = int.from_bytes(data[0:2], 'big')
    n = data[2]
    if version not in keys:
        raise ValueError('request for key version %d, have %s' % (version, sorted(keys)))
    if n != 21:
        raise ValueError('ephemeral key length %d' % n)
    hdr = data[:3 + n + 4]
    seq = int.from_bytes(data[3 + n:5 + n], 'big')
    x = elem_from_bytes(data[3:3 + n])
    decompress(x)                      # the ephemeral key must be a point of the curve
    Sx = xmul(keys[version].d, x)
    if Sx is None:
        raise ValueError('shared point at infinity')
    key32 = session_key(Sx)
    body, tag = data[len(hdr):-4], data[-4:]
    plain = DesxCfb(key32).crypt(body, True)
    if mic(hdr, plain) != tag:
        raise ValueError('MIC mismatch (wrong key?)')
    return Session(key32, seq, version), plain


def seal_response(sess, plaintext):
    hdr = bytes(3) + sess.seq.to_bytes(2, 'big') + bytes(2)
    return hdr + DesxCfb(sess.key32).crypt(plaintext, False) + mic(hdr, plaintext)


def seal_request(record, plaintext, seq=1, eph=None):
    """Client side (as the Palm does it), for tests."""
    version, Q = parse_key_record(record)
    e = eph or 1 + secrets.randbelow(N - 1)
    hdr = version.to_bytes(2, 'big') + bytes([21]) + elem_to_bytes(xmul(e, G[0])) + seq.to_bytes(2, 'big') + bytes(2)
    key32 = session_key(xmul(e, Q[0]))
    return hdr + DesxCfb(key32).crypt(plaintext, False) + mic(hdr, plaintext), key32


def open_response(key32, seq, data):
    hdr, body, tag = data[:7], data[7:-4], data[-4:]
    if int.from_bytes(hdr[3:5], 'big') != seq:
        raise ValueError('sequence number mismatch')
    plain = DesxCfb(key32).crypt(body, True)
    if mic(hdr, plain) != tag:
        raise ValueError('MIC mismatch')
    return plain


def selftest():
    assert on_curve(G) and xmul(N - 1, G[0]) == G[0]
    for _ in range(3):
        a, b = 1 + secrets.randbelow(N - 1), 1 + secrets.randbelow(N - 1)
        assert xmul(a, xmul(b, G[0])) == xmul(b, xmul(a, G[0])) == pmul(a * b % N, G)[0]
    k = Key.generate(100)
    v, P = parse_key_record(k.record())
    assert v == 100 and P == k.P
    for n in (0, 1, 7, 8, 9, 16, 61, 300):
        pt = os.urandom(n)
        req, key32 = seal_request(k.record(), pt, seq=7)
        sess, got = open_request({100: k}, req)
        assert got == pt and sess.seq == 7 and sess.key32 == key32
        rp = os.urandom(n + 3)
        assert open_response(key32, 7, seal_response(sess, rp)) == rp
    print('selftest ok')


def main(argv):
    if len(argv) >= 3 and argv[1] == 'genkey':
        k = Key.generate(int(argv[3], 0) if len(argv) > 3 else 100)
        k.save(argv[2])
        print(k.record().hex())
    elif len(argv) == 3 and argv[1] == 'pub':
        print(Key.load(argv[2]).record().hex())
    elif len(argv) == 2 and argv[1] == 'selftest':
        selftest()
    else:
        print(__doc__[__doc__.index('python3 palmsec.py'):], end='')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
