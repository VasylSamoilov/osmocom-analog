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

Scheme 1 (Palm OS 4.1, the CTP key index of the request is 1): before the request the Palm sends CTP
command 5 and takes 8 bytes from a reply U 8 | U result | ALIGN | nonce (8); any other reply gives 8 zero
bytes. The nonce replaces bytes 12 to 19 of the 32-byte session key (the second half of K1 and the first
half of K2), for the request and its response. The Palm does not check the seq of a scheme 1 response.

python3 palmsec.py genkey FILE [VERSION]   new key pair: FILE (private, JSON) and prints the Key2 record (hex)
python3 palmsec.py pub FILE                prints the Key2 record of a key file
python3 palmsec.py selftest
"""
import hashlib
import json
import os
import secrets
import sys
from dataclasses import dataclass
from typing import NamedTuple

from Crypto.Cipher import DES

# The field GF(2^163) and the curve sect163r1 y^2 + xy = x^3 + A x^2 + B (SEC 2 section 3.2).
FIELD_DEGREE = 163
FIELD_POLYNOMIAL = (1 << 163) | (1 << 7) | (1 << 6) | (1 << 3) | 1
ELEMENT_MASK = (1 << FIELD_DEGREE) - 1
A = 0x07B6882CAAEFA84F9554FF8428BD88E246D2782AE2
B = 0x0713612DCDDCB40AAB946BDA29CA91F73AF958AFD9
N = 0x03FFFFFFFFFFFFFFFFFFFF48AAB689C29CA710279B     # order of the generator G


class Point(NamedTuple):
    """A curve point in affine coordinates; None stands for the point at infinity."""
    x: int
    y: int


G = Point(0x0369979697AB43897789566789567F787A7876A654, 0x00435EDB42EFAFB2989D51FEFCE3C80988F41FF883)

ELEMENT_BYTES = 21              # one field element on the wire

KEY_TAG = b'Key2'
KEY_VERSION_AT = 6              # UInt16 key version in the Key2 record
KEY_LENGTH_AT = 8               # UInt16 length of x and y in the Key2 record
KEY_LENGTH = 2 * ELEMENT_BYTES
KEY_GAP_BYTES = 2               # the UInt16 0 between the length and x
KEY_X_AT = 12
KEY_Y_AT = KEY_X_AT + ELEMENT_BYTES
KEY_END = KEY_Y_AT + ELEMENT_BYTES
DEFAULT_KEY_VERSION = 100       # the version genkey gives a key when none is named

SEQ_BYTES = 2                   # UInt16 seq in a request or response header
ZERO_BYTES = 2                  # the two zero bytes that end a request or response header
REQUEST_VERSION_AT = 0          # UInt16 key version the request is encrypted to
REQUEST_POINT_LENGTH_AT = 2     # UInt8 length of the ephemeral key's x, always ELEMENT_BYTES
REQUEST_POINT_AT = 3
REQUEST_SEQ_AT = REQUEST_POINT_AT + ELEMENT_BYTES
REQUEST_HEADER_BYTES = REQUEST_SEQ_AT + SEQ_BYTES + ZERO_BYTES
RESPONSE_SEQ_AT = 3             # UInt16 seq after UInt16 0 and UInt8 0
RESPONSE_HEADER_BYTES = RESPONSE_SEQ_AT + SEQ_BYTES + ZERO_BYTES
MIC_BYTES = 4

DES_BLOCK = 8                   # bytes of one DES block, of K, K1, K2 and IV
SECRET_PART = 16                # bytes each SHA-1 digest gives to the 32-byte session key

SCHEME_PLAIN = 0                # CTP key index of Palm OS 3.2 and 3.5 requests
SCHEME_NONCE = 1                # CTP key index of Palm OS 4.1 requests: session key mixed with a nonce
NONCE_AT = 12                   # offset of the nonce in the 32-byte session key
NONCE_BYTES = 8
NO_NONCE = bytes(NONCE_BYTES)   # what the Palm uses when the command 5 reply carries no nonce


def _get_be16(data, at):
    """The big-endian UInt16 at offset at."""
    return int.from_bytes(data[at:at + 2], 'big')


def _be16(value):
    """value as a big-endian UInt16."""
    return value.to_bytes(2, 'big')


def fmul(a, b):
    """Product of two field elements."""
    product = 0
    while b:
        if b & 1:
            product ^= a
        b >>= 1
        a <<= 1
        if a >> FIELD_DEGREE:
            a ^= FIELD_POLYNOMIAL
    return product


def fsqr(a):
    """Square of a field element."""
    return fmul(a, a)


def finv(a):
    """Inverse of a field element, computed as a to the power 2^163 - 2."""
    inverse, exponent = 1, (1 << FIELD_DEGREE) - 2
    while exponent:
        if exponent & 1:
            inverse = fmul(inverse, a)
        a = fsqr(a)
        exponent >>= 1
    return inverse


def on_curve(P):
    x, y = P
    return fsqr(y) ^ fmul(x, y) == fmul(fsqr(x), x) ^ fmul(A, fsqr(x)) ^ B


def padd(P, Q):
    """P + Q; P + P doubles."""
    if P is None:
        return Q
    if Q is None:
        return P
    x1, y1 = P
    x2, y2 = Q
    if x1 == x2:
        if y1 != y2 or x1 == 0:
            return None
        slope = x1 ^ fmul(y1, finv(x1))
        x3 = fsqr(slope) ^ slope ^ A
        return Point(x3, fsqr(x1) ^ fmul(slope ^ 1, x3))
    slope = fmul(y1 ^ y2, finv(x1 ^ x2))
    x3 = fsqr(slope) ^ slope ^ x1 ^ x2 ^ A
    return Point(x3, fmul(slope, x1 ^ x3) ^ x3 ^ y1)


def pmul(k, P):
    """k * P by double and add."""
    result = None
    while k:
        if k & 1:
            result = padd(result, P)
        P = padd(P, P)
        k >>= 1
    return result


def _ladder_add(x, X1, Z1, X2, Z2):
    """Projective x of P1 + P2 from those of P1 and P2, whose difference has the affine x."""
    t1, t2 = fmul(X1, Z2), fmul(X2, Z1)
    Z = fsqr(t1 ^ t2)
    return fmul(x, Z) ^ fmul(t1, t2), Z


def _ladder_double(X, Z):
    """Projective x of 2 P from that of P."""
    X_squared, Z_squared = fsqr(X), fsqr(Z)
    return fsqr(X_squared) ^ fmul(B, fsqr(Z_squared)), fmul(X_squared, Z_squared)


def xmul(k, x):
    """x of k*P from x of P (Lopez-Dahab Montgomery ladder; None for the point at infinity)."""
    if k % N == 0 or x == 0:
        return None
    X1, Z1 = x, 1
    X2, Z2 = _ladder_double(x, 1)
    for i in range(k.bit_length() - 2, -1, -1):
        if (k >> i) & 1:
            X1, Z1 = _ladder_add(x, X1, Z1, X2, Z2)
            X2, Z2 = _ladder_double(X2, Z2)
        else:
            X2, Z2 = _ladder_add(x, X2, Z2, X1, Z1)
            X1, Z1 = _ladder_double(X1, Z1)
    return None if Z1 == 0 else fmul(X1, finv(Z1))


def decompress(x):
    """A point with this x (either of the two: ECDH uses only x of the product)."""
    if x == 0:
        raise ValueError('x = 0')
    beta = x ^ A ^ fmul(B, fsqr(finv(x)))
    # The half-trace of beta, the sum of beta to the powers 4^i for i from 0 to 81, solves z^2 + z = beta.
    z, term = beta, beta
    for _ in range((FIELD_DEGREE - 1) // 2):
        term = fsqr(fsqr(term))
        z ^= term
    if fsqr(z) ^ z != beta:
        raise ValueError('x is not on the curve')
    P = Point(x, fmul(x, z))
    assert on_curve(P)
    return P


def _rev(value):
    """The low 163 bits of value in reverse order."""
    return int(format(value & ELEMENT_MASK, '0163b')[::-1], 2)


def elem_from_bytes(data):
    return _rev(int.from_bytes(data, 'big'))


def elem_to_bytes(element):
    return _rev(element).to_bytes(ELEMENT_BYTES, 'big')


class KeyRecord(NamedTuple):
    """The contents of a Key2 record."""
    version: int
    point: Point


def key_record(P, version):
    """The 54-byte Key2 record of public key P."""
    x, y = P
    return KEY_TAG + _be16(0) + _be16(version) + _be16(KEY_LENGTH) + bytes(KEY_GAP_BYTES) + \
        elem_to_bytes(x) + elem_to_bytes(y)


def parse_key_record(record):
    """The KeyRecord of a Key2 record; raises ValueError for a bad record or a point off the curve."""
    if record[:len(KEY_TAG)] != KEY_TAG or _get_be16(record, KEY_LENGTH_AT) != KEY_LENGTH:
        raise ValueError('not a 42-byte Key2 record')
    P = Point(elem_from_bytes(record[KEY_X_AT:KEY_Y_AT]), elem_from_bytes(record[KEY_Y_AT:KEY_END]))
    if not on_curve(P):
        raise ValueError('key is not on sect163r1')
    return KeyRecord(_get_be16(record, KEY_VERSION_AT), P)


class Key:
    """A key pair: private d, public P = d * G, and the key version the Palm names it by."""

    def __init__(self, d, version, P=None):
        self.d, self.version = d, version
        if P is None:
            P = pmul(d, G)
        elif xmul(d, G.x) != P[0]:
            raise ValueError('public key does not belong to the private key')
        self.P = P

    def record(self):
        return key_record(self.P, self.version)

    @classmethod
    def generate(cls, version):
        return cls(1 + secrets.randbelow(N - 1), version)

    @classmethod
    def load(cls, path):
        """A key file of save(): JSON with the version, d in hex and the Key2 record in hex."""
        with open(path) as f:
            fields = json.load(f)
        d, version = int(fields['d'], 16), fields['version']
        return cls(d, version, parse_key_record(bytes.fromhex(fields['record'])).point)

    def save(self, path):
        """Writes the key file, readable by its owner only."""
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, 'w') as f:
            json.dump({'curve': 'sect163r1', 'version': self.version, 'd': '%x' % self.d,
                       'record': self.record().hex()}, f, indent=1)
            f.write('\n')


def session_key(shared_x):
    """The 32-byte session key K | K1 | K2 | IV from x of the shared point."""
    secret = hashlib.sha1(elem_to_bytes(shared_x)).digest()
    return secret[:SECRET_PART] + hashlib.sha1(secret).digest()[:SECRET_PART]


def scheme_key(key32, scheme, nonce):
    """The session key a request of this scheme is encrypted with."""
    if scheme == SCHEME_PLAIN:
        return key32
    if scheme == SCHEME_NONCE:
        return key32[:NONCE_AT] + nonce + key32[NONCE_AT + NONCE_BYTES:]
    raise ValueError('encryption scheme %d' % scheme)


def _xor(a, b):
    """a XOR b, as long as the shorter of the two."""
    return bytes(x ^ y for x, y in zip(a, b, strict=False))


class DesxCfb:
    """DES-X in 64-bit CFB, started from the IV of a 32-byte session key."""

    def __init__(self, key32):
        self.des = DES.new(key32[0:DES_BLOCK], DES.MODE_ECB)
        self.k1 = key32[DES_BLOCK:2 * DES_BLOCK]
        self.k2 = key32[2 * DES_BLOCK:3 * DES_BLOCK]
        self.reg = key32[3 * DES_BLOCK:4 * DES_BLOCK]

    def _keystream(self):
        return _xor(self.des.encrypt(_xor(self.reg, self.k1)), self.k2)

    def crypt(self, data, decrypt):
        out = bytearray()
        for at in range(0, len(data), DES_BLOCK):
            block = data[at:at + DES_BLOCK]
            result = _xor(block, self._keystream())
            out += result
            if len(block) == DES_BLOCK:
                self.reg = block if decrypt else result
        return bytes(out)


def mic(header, plaintext):
    return hashlib.sha1(header + plaintext).digest()[:MIC_BYTES]


@dataclass(eq=False)
class Session:
    """One https exchange: open() an encrypted request, seal() the reply."""
    key32: bytes
    seq: int
    version: int


@dataclass
class SealedRequest:
    """The parts of an encrypted request."""
    version: int
    point_length: int
    ephemeral_x: int
    seq: int
    header: bytes
    body: bytes
    mic: bytes


def _decode_request(data):
    """The parts of an encrypted request; raises ValueError if it is too short."""
    if len(data) < REQUEST_HEADER_BYTES + MIC_BYTES:
        raise ValueError('encrypted request too short')
    return SealedRequest(version=_get_be16(data, REQUEST_VERSION_AT),
                         point_length=data[REQUEST_POINT_LENGTH_AT],
                         ephemeral_x=elem_from_bytes(data[REQUEST_POINT_AT:REQUEST_SEQ_AT]),
                         seq=_get_be16(data, REQUEST_SEQ_AT),
                         header=data[:REQUEST_HEADER_BYTES],
                         body=data[REQUEST_HEADER_BYTES:-MIC_BYTES],
                         mic=data[-MIC_BYTES:])


def open_request(keys, data, scheme=SCHEME_PLAIN, nonces=(NO_NONCE,)):
    """keys: {version: Key}. data: the encrypted part of the request (after the CTP head's ALIGN).
    scheme: the CTP key index. nonces: the scheme 1 nonces to try, in order.
    Returns (Session, plaintext); raises ValueError on a wrong key version, bad point or MIC."""
    request = _decode_request(data)
    if request.version not in keys:
        raise ValueError('request for key version %d, have %s' % (request.version, sorted(keys)))
    if request.point_length != ELEMENT_BYTES:
        raise ValueError('ephemeral key length %d' % request.point_length)
    decompress(request.ephemeral_x)    # the ephemeral key must be a point of the curve
    shared_x = xmul(keys[request.version].d, request.ephemeral_x)
    if shared_x is None:
        raise ValueError('shared point at infinity')
    base = session_key(shared_x)
    for nonce in (nonces if scheme == SCHEME_NONCE else (None,)):
        key32 = scheme_key(base, scheme, nonce)
        plain = DesxCfb(key32).crypt(request.body, True)
        if mic(request.header, plain) == request.mic:
            return Session(key32, request.seq, request.version), plain
    raise ValueError('MIC mismatch (wrong key?)')


def seal_response(sess, plaintext):
    header = bytes(RESPONSE_SEQ_AT) + _be16(sess.seq) + bytes(ZERO_BYTES)
    return header + DesxCfb(sess.key32).crypt(plaintext, False) + mic(header, plaintext)


def seal_request(record, plaintext, seq=1, eph=None, scheme=SCHEME_PLAIN, nonce=NO_NONCE):
    """Client side (as the Palm does it), for tests. Returns (request, session key)."""
    version, Q = parse_key_record(record)
    ephemeral = eph or 1 + secrets.randbelow(N - 1)
    header = _be16(version) + bytes([ELEMENT_BYTES]) + elem_to_bytes(xmul(ephemeral, G.x)) + \
        _be16(seq) + bytes(ZERO_BYTES)
    key32 = scheme_key(session_key(xmul(ephemeral, Q[0])), scheme, nonce)
    return header + DesxCfb(key32).crypt(plaintext, False) + mic(header, plaintext), key32


def open_response(key32, seq, data):
    """Client side, for tests: the plaintext of a response; raises ValueError on a wrong seq or MIC."""
    header = data[:RESPONSE_HEADER_BYTES]
    if _get_be16(header, RESPONSE_SEQ_AT) != seq:
        raise ValueError('sequence number mismatch')
    plain = DesxCfb(key32).crypt(data[RESPONSE_HEADER_BYTES:-MIC_BYTES], True)
    if mic(header, plain) != data[-MIC_BYTES:]:
        raise ValueError('MIC mismatch')
    return plain


def selftest():
    assert on_curve(G) and xmul(N - 1, G.x) == G.x
    for _ in range(3):
        a, b = 1 + secrets.randbelow(N - 1), 1 + secrets.randbelow(N - 1)
        assert xmul(a, xmul(b, G.x)) == xmul(b, xmul(a, G.x)) == pmul(a * b % N, G).x
    version, seq = DEFAULT_KEY_VERSION, 7
    key = Key.generate(version)
    assert parse_key_record(key.record()) == (version, key.P)
    for length in (0, 1, 7, 8, 9, 16, 61, 300):
        plaintext = os.urandom(length)
        request, key32 = seal_request(key.record(), plaintext, seq=seq)
        session, opened = open_request({version: key}, request)
        assert opened == plaintext and session.seq == seq and session.key32 == key32
        reply = os.urandom(length + 3)
        assert open_response(key32, seq, seal_response(session, reply)) == reply
        nonce = os.urandom(NONCE_BYTES)
        request, key32 = seal_request(key.record(), plaintext, seq=seq, scheme=SCHEME_NONCE, nonce=nonce)
        # An empty body cannot tell nonces apart: its MIC covers the clear header only.
        tried = (NO_NONCE, nonce) if length else (nonce,)
        session, opened = open_request({version: key}, request, SCHEME_NONCE, tried)
        assert opened == plaintext and session.key32 == key32
        assert open_response(key32, seq, seal_response(session, reply)) == reply
    print('selftest ok')


def main(argv):
    command, args = (argv[1], argv[2:]) if len(argv) > 1 else ('', [])
    if command == 'genkey' and args:
        key = Key.generate(int(args[1], 0) if len(args) > 1 else DEFAULT_KEY_VERSION)
        key.save(args[0])
        print(key.record().hex())
    elif command == 'pub' and len(args) == 1:
        print(Key.load(args[0]).record().hex())
    elif command == 'selftest' and not args:
        selftest()
    else:
        print(__doc__[__doc__.index('python3 palmsec.py'):], end='')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
