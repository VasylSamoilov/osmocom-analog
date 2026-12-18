"""ECNR (elliptic-curve Nyberg-Rueppel) signatures over sect163r1, the scheme that verifies a
server-pushed key on the Palm VII/VIIx.

Reuses the field, curve and point code in palmsec.py. The wire format and every step:

  Payload (90 bytes), what the handler parses and what the proxy sends in the grant-41 trailer:
      version (UInt16) | keylen = 0x2a (UInt16) | x (21) | y (21)   <- 46-byte key section
      siglen  = 0x2a  (UInt16) | r (21) | s (21)                    <- 44-byte signature
    x and y are the server public key in the bit-reversed field encoding palmsec uses for keys.
    r and s are plain big-endian 163-bit integers.
    The handler rebuilds the 'Key2' record from the key section itself, so the key section does
    NOT carry the "Key2" tag, the flags word or the gap word that a stored Key2 record has.

  Signed message: the 46-byte key section exactly.
  e = SHA-1(message) as a big-endian integer (160 bits < N).

  domain: curve sect163r1, generator G, order N; auth private d, auth public Q = d*G.
  sign(message):
    k random in [1, N-1];  R = k*G;  c = rev(x(R)) mod N  (c != 0)
    r = (c + e) mod N      (r != 0)
    s = (k - r*d) mod N    (s != 0)
  verify(r, s): R = s*G + r*Q;  c = rev(x(R)) mod N;  accept if (r - c) mod N == e.

rev(x(R)) is x(R) taken in the on-wire (bit-reversed) field encoding (palmsec.elem_to_bytes) before
the mod-N reduction.
"""

import hashlib
import secrets

import palmsec

ELEM_BYTES = 21
KEY_LEN = 0x2a                       # UInt16 keylen the handler checks: 42 = x + y
SIG_BLOB_LEN = 0x2a                  # UInt16 siglen the handler checks: 42 = r + s


def hash_int(message: bytes) -> int:
    """SHA-1 of the message as a big-endian integer (160 bits < N, so already reduced)."""
    return int.from_bytes(hashlib.sha1(message).digest(), "big")


def _x_mod_n(point) -> int:
    """c = x(R) mod N, with x in the bit-reversed on-wire field encoding (palmsec.elem_to_bytes)."""
    if point is None:
        return 0
    return palmsec._rev(point[0]) % palmsec.N


def key_section(server_key: "palmsec.Key") -> bytes:
    """The 46-byte key section: version | keylen | x | y, in the stripped layout the receiver expects.

    Derived from the canonical Key2 record so x and y keep palmsec's bit-reversed encoding:
    record = Key2(4) | flags(2) | version(2) | keylen(2) | gap(2) | x(21) | y(21)."""
    rec = server_key.record()
    return rec[6:10] + rec[12:54]        # version|keylen , then x|y (drops Key2, flags, gap)


def sign(auth_key: "palmsec.Key", message: bytes) -> bytes:
    """Return the 44-byte signature blob (siglen | r | s) for auth_key.d over message."""
    e = hash_int(message)
    while True:
        k = 1 + secrets.randbelow(palmsec.N - 1)
        c = _x_mod_n(palmsec.pmul(k, palmsec.G))
        if c == 0:
            continue
        r = (c + e) % palmsec.N
        if r == 0:
            continue
        s = (k - r * auth_key.d) % palmsec.N
        if s == 0:
            continue
        return SIG_BLOB_LEN.to_bytes(2, "big") + r.to_bytes(ELEM_BYTES, "big") + s.to_bytes(ELEM_BYTES, "big")


def signed_payload(auth_key: "palmsec.Key", server_key: "palmsec.Key") -> bytes:
    """The full 90-byte grant-41 / ctpErr-6 payload: key section signed with the auth key."""
    section = key_section(server_key)
    return section + sign(auth_key, section)


def parse_payload(payload: bytes):
    """(version, x, y, r, s) from a 90-byte payload; raises on a bad length or length prefix."""
    if len(payload) != 90:
        raise ValueError("payload is %d bytes, expected 90" % len(payload))
    if int.from_bytes(payload[2:4], "big") != KEY_LEN or int.from_bytes(payload[46:48], "big") != SIG_BLOB_LEN:
        raise ValueError("bad keylen/siglen prefix")
    version = int.from_bytes(payload[0:2], "big")
    x = palmsec.elem_from_bytes(payload[4:25])
    y = palmsec.elem_from_bytes(payload[25:46])
    r = int.from_bytes(payload[48:69], "big")
    s = int.from_bytes(payload[69:90], "big")
    return version, (x, y), r, s


def verify_payload(auth_pub, payload: bytes) -> bool:
    """True if the signature in a 90-byte payload verifies over its key section for auth_pub."""
    try:
        _, _, r, s = parse_payload(payload)
    except ValueError:
        return False
    if not (0 < r < palmsec.N and 0 < s < palmsec.N):
        return False
    R = palmsec.padd(palmsec.pmul(s, palmsec.G), palmsec.pmul(r, auth_pub))
    c = _x_mod_n(R)
    return (r - c) % palmsec.N == hash_int(payload[:46])


def _selftest(cases: int = 3) -> None:
    # A self-consistent roundtrip; only a real device confirms the on-wire conventions.
    auth = palmsec.Key.generate(0)
    server = palmsec.Key.generate(9)
    for i in range(cases):
        server = palmsec.Key.generate(9 + i)
        payload = signed_payload(auth, server)
        assert len(payload) == 90, len(payload)
        v, P, r, s = parse_payload(payload)
        assert v == server.version and P == server.P, "key section mismatch"
        assert verify_payload(auth.P, payload), "roundtrip failed"
    bad = bytearray(payload); bad[48] ^= 1
    assert not verify_payload(auth.P, bytes(bad)), "accepted a tampered signature"
    other = palmsec.Key.generate(0)
    assert not verify_payload(other.P, payload), "accepted under the wrong auth key"
    print("palmsign selftest: ECNR sign/verify roundtrip OK (%d cases, +tamper, +wrong-key)" % cases)


def _usage():
    print("usage:\n"
          "  palmsign.py presign AUTH_KEY.json SERVER_KEY.json [OUT.bin]   write the 90-byte payload\n"
          "  palmsign.py verify  AUTH_KEY.json PAYLOAD.bin                 check a payload\n"
          "  palmsign.py selftest")


if __name__ == "__main__":
    import sys
    if len(sys.argv) >= 2 and sys.argv[1] == "presign":
        auth = palmsec.Key.load(sys.argv[2])
        server = palmsec.Key.load(sys.argv[3])
        payload = signed_payload(auth, server)
        assert verify_payload(auth.P, payload)
        if len(sys.argv) >= 5:
            with open(sys.argv[4], "wb") as f:
                f.write(payload)
            print("wrote %d bytes to %s" % (len(payload), sys.argv[4]))
        print("server key version %d, signed with auth key version %d" % (server.version, auth.version))
        print(payload.hex())
    elif len(sys.argv) == 4 and sys.argv[1] == "verify":
        auth = palmsec.Key.load(sys.argv[2])
        with open(sys.argv[3], "rb") as f:
            payload = f.read()
        print("verify:", verify_payload(auth.P, payload))
    elif len(sys.argv) >= 2 and sys.argv[1] == "selftest":
        _selftest()
    else:
        _usage()
