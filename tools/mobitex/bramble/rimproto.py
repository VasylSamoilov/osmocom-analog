#!/usr/bin/env python3
"""The BlackBerry (RIM 950/957, handheld software 2.x) mail format over Mobitex.

Layers, inside a Mobitex DATA MPAK between the handheld and its mail gateway MAN:

  MDP       transport header, 8 bytes on the first part of a datagram, 3 on the rest:
              0  datagram id (1..127)
              1  part number; bit 7: the sender wants this part acknowledged
              2  number of parts - 1 (a datagram has at most 32 parts)
              3  flags: bit 7 = acknowledge the whole datagram; bits 0-2: control type
              4  source port (2, big endian)
              6  destination port (2)
            then data: at most 504 bytes in the first part, 509 in each further one.
            A part whose byte 1 is 0x7F is a control answer: [id, 0x7F, code, ...]
            (code 1: too many parts). Acknowledgements are short MPAKs of their own:
            [id] = datagram received, [id, part] = part received.
  GME       the gateway envelope, on port 2:
              version (0x20) | fields: tag (1) + string ... | 0 | transaction id (4) |
              'P' | content type (string, "CMIME") | command (1) | ...
            command 3 = data: 0x40 | length (varint) | content
            Field tags: from the handheld 0x20/0x21 = a service id it uses, 0x10 = its own MAN
            (decimal); from the gateway 0x10/0x11 = the service id the handheld looks up.
            Strings are a length (varint) and the bytes. A varint is 7 bits per byte,
            most significant first, bit 7 set on every byte but the last.
  container (the content of a GME data command):
              0 | algorithm (0) | per key: its name, 0-terminated, and the session key
              enciphered with it (16 bytes) | 0 | coding byte | data
            coding byte: high nibble 1 = compressed, low nibble = cipher (0 none, 9 Triple-DES
            with a 16-byte key, CBC, zero IV; it also enciphers the session key). The data is
            compressed first, then enciphered.
            Compressed data: blocks of up to 4096 bytes each (rimlz.py): 0x2? LZ77,
            0xC0 stored, 0xCA Burrows-Wheeler + move-to-front + Huffman, 0x1? end;
            padded with zeros to a multiple of 8 bytes.
  CMIME     the mail: command (1: message? 2: message) | version (0x10) |
              fields: tag (1) + string ... | 0 | body parts.
            Field tags: 1 From, 2 and 3 other sender fields, 4 To, 5 Cc, 6 Bcc, 7 date
            (4 bytes, seconds since 1970), 8 Subject; others kept as they are.
            Body part: fields (tag 1 = kind and encoding: 2 bytes, 02 01 = text) | 0 |
            text (string).

A published capture of a RIM 950's mail (January 2002) is the test vector: python3 rimproto.py
"""

import dataclasses
import datetime
import os
import struct
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import rimlz

GME_PORT = 2
MDP_FIRST = 504
MDP_NEXT = 509
MDP_MAX_PARTS = 32
MDP_FIRST_HEADER = 8
MDP_NEXT_HEADER = 3
MDP_CONTROL = 0x7F            # byte 1 of a control answer
MDP_PART_MASK = 0x7F
MDP_WANT_ACK = 0x80           # byte 1: acknowledge this part; byte 3: acknowledge the datagram
MDP_CONTROL_TYPE = 0x07
MDP_REPEATS_KEPT = 16         # datagrams remembered to tell a repeat
MDP_PART_ACK_BYTES = 2        # [id, part]
BYTE_LIMIT, WORD_LIMIT = 0x100, 0x10000   # values a 1-byte and a 2-byte field hold

VARINT_MAX_BYTES = 5
TXID_BYTES = 4

GME_VERSION = 0x20
VERSION_MASK = 0xF0
GME_P = 0x50                  # 'P'
GME_DATA = 3                  # the command that carries content
GME_DATA_MARKER = 0x40
GME_LENGTH_WIDTH = 4          # the content length is sent as a 4-byte varint
GME_TAG_GATEWAY = 0x10        # the service id (from the gateway) or the handheld's MAN (from it)
GME_TAG_SERVICE = 0x20        # from the handheld: a service id it uses (or a PIN)
GME_TAG_SERVICE_2 = 0x21      # the same; software 2.1 uses it for a PIN

CODING_COMPRESSED = 0x10      # the container's coding byte: compressed, no cipher
CIPHER_MASK = 0x0F
CIPHER_3DES = 9               # Triple-DES with a 16-byte key
CIPHER_BLOCK = 8
SESSION_KEY_BYTES = 16

CMIME_VERSION = 0x10
CMD_MESSAGE_1, CMD_MESSAGE = 1, 2
CMD_MORE_REQUEST, CMD_MORE_DATA = 4, 5
CMD_SYSTEM, CMD_NETWORK, CMD_REGISTRATION = 0xF7, 0xF8, 0xF9
CMD_CONFIRM, CMD_ERROR = 0xFB, 0xFE
NOTICES = {'system': CMD_SYSTEM, 'network': CMD_NETWORK, 'registration': CMD_REGISTRATION}

TAG_FROM, TAG_SENDER, TAG_REPLY_TO, TAG_TO, TAG_CC, TAG_BCC = 1, 2, 3, 4, 5, 6
TAG_DATE, TAG_SUBJECT, TAG_MESSAGE_ID, TAG_ORIGINAL_ID, TAG_PRIORITY = 7, 8, 9, 10, 0x0B
TAG_REF, TAG_ORIGINAL_REF, TAG_KIND, TAG_CONFIRM, TAG_LEVEL = 0xF1, 0xF2, 0xF6, 0xF8, 0xF9
PART_TAG_KIND, PART_TAG_TOTAL, PART_TAG_PART_ID, PART_TAG_NAME = 1, 0xF0, 0xF1, 0xF2
PART_KIND_BYTES = 2
INT30 = 0x30
INT30_SIZES = (1, 2, 4)
DATE_BYTES = 4
PRIORITY_HIGH = 2
ATTACHMENT_NAME_MAX = 64
PIN_DIGITS = (6, 8)


# ---- varints and strings ----

def vint_enc(v, width=0):
    """Varint, 7 bits per byte, most significant first; width pads with 0x80 bytes."""
    out = [v & 0x7F]
    v >>= 7
    while v:
        out.append(0x80 | (v & 0x7F))
        v >>= 7
    while len(out) < width:
        out.append(0x80)
    return bytes(reversed(out))


class Reader:
    def __init__(self, data):
        self.b = bytes(data)
        self.i = 0

    def left(self):
        return len(self.b) - self.i

    def u8(self):
        if self.i >= len(self.b):
            raise ValueError('short data')
        v = self.b[self.i]
        self.i += 1
        return v

    def take(self, n):
        if self.i + n > len(self.b):
            raise ValueError('short data')
        v = self.b[self.i:self.i + n]
        self.i += n
        return v

    def vint(self):
        v = 0
        for _ in range(VARINT_MAX_BYTES):
            c = self.u8()
            v = (v << 7) | (c & 0x7F)
            if not c & 0x80:
                return v
        raise ValueError('varint too long')

    def vstr(self):
        return self.take(self.vint())

    def cstr(self):
        """A 0-terminated string, without its 0"""
        end = self.b.find(b'\0', self.i)
        if end < 0:
            raise ValueError('string without an end')
        return self.take(end + 1 - self.i)[:-1]

    def rest(self):
        return self.take(self.left())

    def tagged(self):
        """tag (1) + string ... up to a tag 0"""
        fields = []
        while True:
            t = self.u8()
            if t == 0:
                return fields
            fields.append((t, self.vstr()))


def vstr(b):
    return vint_enc(len(b)) + bytes(b)


# ---- MDP ----

@dataclass
class MdpPart:
    """One MDP part (kind 'data', 'ack', 'part-ack', 'control', 'probe'), or a whole datagram from
    MdpAssembler (the first part's fields, all the data, repeat)"""
    kind: str
    id: int
    part: Optional[int] = None
    part_ack: bool = False
    count: int = 0
    flags: Optional[int] = None       # first part only
    ack: bool = False                 # first part: acknowledge the datagram
    control: int = 0
    sport: int = 0
    dport: int = 0
    data: bytes = b''
    code: Optional[int] = None        # control answer
    rest: bytes = b''
    repeat: bool = False              # a whole datagram: one already received

    def as_dict(self):
        """The fields this kind of part carries, as they are logged"""
        names = {'probe': ('kind', 'id'), 'ack': ('kind', 'id'), 'part-ack': ('kind', 'id', 'part'),
                 'control': ('kind', 'id', 'code', 'rest')}.get(self.kind)
        if names is None:
            names = ('kind', 'id', 'part', 'part_ack', 'count') + (
                ('flags', 'ack', 'control', 'sport', 'dport', 'data') if self.part == 0 else ('data',))
        return {name: getattr(self, name) for name in names}


def mdp_parse(data):
    """One MDP part -> MdpPart"""
    d = bytes(data)
    if len(d) == 1:
        return MdpPart('probe' if d[0] == 0 else 'ack', d[0])
    if len(d) == MDP_PART_ACK_BYTES:
        return MdpPart('part-ack', d[0], part=d[1] & MDP_PART_MASK)
    if len(d) >= MDP_NEXT_HEADER and d[1] == MDP_CONTROL:
        return MdpPart('control', d[0], code=d[2], rest=d[3:])
    if len(d) < MDP_NEXT_HEADER:
        raise ValueError('MDP part too short')
    part = d[1] & MDP_PART_MASK
    p = MdpPart('data', d[0], part=part, part_ack=bool(d[1] & MDP_WANT_ACK),
                count=(d[2] & MDP_PART_MASK) + 1)
    if part == 0:
        if len(d) < MDP_FIRST_HEADER:
            raise ValueError('MDP first part too short')
        p.flags, p.ack, p.control = d[3], bool(d[3] & MDP_WANT_ACK), d[3] & MDP_CONTROL_TYPE
        p.sport, p.dport, p.data = d[4] << 8 | d[5], d[6] << 8 | d[7], d[MDP_FIRST_HEADER:]
    else:
        p.data = d[MDP_NEXT_HEADER:]
    return p


def mdp_build(did, data, sport=GME_PORT, dport=GME_PORT, ack=False):
    """A datagram -> its parts (each the data of one DATA MPAK)."""
    data = bytes(data)
    chunks = [data[:MDP_FIRST]]
    rest = data[MDP_FIRST:]
    while rest:
        chunks.append(rest[:MDP_NEXT])
        rest = rest[MDP_NEXT:]
    if len(chunks) > MDP_MAX_PARTS:
        raise ValueError('datagram too long (%d parts)' % len(chunks))
    n = len(chunks) - 1
    flags = MDP_WANT_ACK if ack else 0
    header = bytes([did, 0, n, flags, sport >> 8, sport & 0xFF, dport >> 8, dport & 0xFF])
    parts = [header + chunks[0]]
    for i, c in enumerate(chunks[1:], 1):
        parts.append(bytes([did, i, n]) + c)
    return parts


@dataclass
class _Collecting:
    count: int
    parts: Dict[int, bytes] = field(default_factory=dict)
    first: Optional[MdpPart] = None
    since: float = 0.0      # when its first part came


class MdpAssembler:
    """Collects the parts of the datagrams from one MAN. With max_age (s), a datagram whose parts did not
    all come in that time is dropped, so that a later datagram with its id is not mixed with it."""

    def __init__(self, max_age=None):
        self.pending = {}   # id -> _Collecting
        self.done = []      # recent (id, data) to drop repeats
        self.max_age = max_age

    def add(self, p):
        """The whole datagram (an MdpPart with all the data) once its last part came, else None"""
        now = time.time()
        e = self.pending.get(p.id)
        if e is None or e.count != p.count or self.max_age is not None and now - e.since > self.max_age:
            e = self.pending[p.id] = _Collecting(p.count, since=now)
        if p.part >= e.count:
            return None
        e.parts[p.part] = p.data
        if p.part == 0:
            e.first = p
        if e.first is None or len(e.parts) < e.count:
            return None
        del self.pending[p.id]
        data = b''.join(e.parts[i] for i in range(e.count))
        key = (p.id, data)
        repeat = key in self.done
        if not repeat:
            self.done = (self.done + [key])[-MDP_REPEATS_KEPT:]
        return dataclasses.replace(e.first, data=data, repeat=repeat)


# ---- GME ----

@dataclass
class Gme:
    version: int
    fields: List[Tuple[int, bytes]] = field(default_factory=list)
    txid: int = 0
    ctype: bytes = b''
    command: int = 0
    marker: Optional[int] = None      # a data command
    content: Optional[bytes] = None   # a data command
    rest: Optional[bytes] = None      # any other command


def gme_parse(data):
    r = Reader(data)
    g = Gme(r.u8())
    if g.version & VERSION_MASK != GME_VERSION:
        raise ValueError('GME version 0x%02X' % g.version)
    g.fields = r.tagged()
    g.txid = struct.unpack('>I', r.take(TXID_BYTES))[0]
    if r.u8() != GME_P:
        raise ValueError('GME: no P')
    g.ctype = r.vstr()
    g.command = r.u8()
    if g.command == GME_DATA:
        g.marker = r.u8()
        g.content = r.take(r.vint())
    else:
        g.rest = r.rest()
    return g


def gme_build(txid, content, fields=(), ctype=b'CMIME'):
    out = bytes([GME_VERSION])
    for t, v in fields:
        out += bytes([t]) + vstr(v)
    out += b'\0' + struct.pack('>I', txid) + bytes([GME_P]) + vstr(ctype) + bytes([GME_DATA, GME_DATA_MARKER])
    return out + vint_enc(len(content), GME_LENGTH_WIDTH) + content


# ---- container ----

def _tdes(key):
    """Triple-DES with a 16-byte key, CBC, zero IV"""
    try:
        from Crypto.Cipher import DES3  # noqa: PLC0415  needed only for handhelds with a key
    except ImportError:
        raise ValueError('container: encryption needs the Python package pycryptodome') from None
    return DES3.new(key, DES3.MODE_CBC, bytes(CIPHER_BLOCK))


def _session_key():
    """A random key; the handheld refuses one with the top bit of a byte set"""
    while True:
        key = bytes(b & 0x7F for b in os.urandom(SESSION_KEY_BYTES))
        # DES ignores the lowest bit of each key byte; equal halves would be single DES
        if bytes(b & 0xFE for b in key[:8]) != bytes(b & 0xFE for b in key[8:]):
            return key


def container_parse(data, key=None):
    """(content, {'names': key names, 'coding': coding byte}); key: the handheld's master key"""
    r = Reader(data)
    if r.u8() != 0:
        raise ValueError('container: first byte not 0')
    alg = r.u8()
    if alg != 0:
        raise ValueError('container: algorithm %d not supported' % alg)
    names, wrapped = [], []
    while name := r.cstr():
        names.append(name)
        wrapped.append(r.take(SESSION_KEY_BYTES))
    coding = r.u8()
    body = r.rest()
    cipher = coding & CIPHER_MASK
    if cipher:
        if cipher != CIPHER_3DES:
            raise ValueError('container: cipher %d not supported' % cipher)
        if not key or len(names) != 1:
            raise ValueError('container: enciphered with the key %s, %s'
                             % (names, 'one key expected' if key else 'no key for this handheld'))
        if len(body) % CIPHER_BLOCK:
            raise ValueError('container: %d enciphered bytes, not whole blocks' % len(body))
        body = _tdes(_tdes(key).decrypt(wrapped[0])).decrypt(body)
    meta = {'names': names, 'coding': coding}
    if not coding >> 4:
        return body, meta
    try:
        return rimlz.decompress(body, strict=False)[0], meta
    except rimlz.FormatError as e:
        raise ValueError('container: %s' % e) from None


def container_build(data, compressed_form=True, key=None, key_name=b''):
    """Compressed as the handheld compresses (stored, LZ or BWT blocks, padded to 8 bytes,
    which the handheld's decoder needs), or plain. With a master key: compressed and enciphered."""
    if key:
        session = _session_key()
        return (b'\0\0' + key_name + b'\0' + _tdes(key).encrypt(session) + b'\0'
                + bytes([CODING_COMPRESSED | CIPHER_3DES])
                + _tdes(session).encrypt(rimlz.compress(data, pad8=True)))
    if not compressed_form:
        return b'\0\0\0\x00' + data
    return b'\0\0\0' + bytes([CODING_COMPRESSED]) + rimlz.compress(data, pad8=True)


# ---- registration ----
# A handheld without a gateway sends a registration request to the registration MAN (101386
# by default), MDP port 3 to port 3: software 2.0 sends 21 07; 2.5 sends 30 07 80 28 and
# tagged fields (1 OS version, 2 ?, 3 MAN, 4 model "RIM957", 5 network code, 8 ESN; each tag,
# length (1 byte), value), 84 and its service ids, maybe 86 01 01, then 00. The answer must come
# from that same MAN, port 3: 10 08 00000001 <gateway MAN, 4 bytes> 00000000 gives the handheld
# one host routing record with that gateway as its default. It then sends the gateway an
# envelope with the content type "RIM_REG".

REG_20 = b'\x21\x07'
REG_25 = b'\x30\x07\x80\x28'
REG_TAG_MODEL = 4
REG_TAG_END = 0x80            # a byte from here on ends the tagged fields
REG_NAMES = {1: 'os', 2: 'id2', 3: 'man', REG_TAG_MODEL: 'model', 5: 'network', 8: 'esn'}


def registration_reply(gateway_man):
    return b'\x10\x08' + struct.pack('>III', 1, gateway_man, 0)


def registration_text(data):
    d = bytes(data)
    if d[:len(REG_20)] == REG_20:
        return '(software 2.0)'
    if d[:len(REG_25)] != REG_25:
        return d.hex()
    out, i = [], len(REG_25)
    while i + 2 <= len(d) and d[i] < REG_TAG_END:
        t, n = d[i], d[i + 1]
        v = d[i + 2:i + 2 + n]
        out.append('%s=%s' % (REG_NAMES.get(t, 'tag%d' % t),
                              v.rstrip(b'\0').decode('latin-1') if t == REG_TAG_MODEL else v.hex()))
        i += 2 + n
    return '(software 2.5) ' + ' '.join(out) + (' rest ' + d[i:].hex() if i < len(d) else '')


# ---- service book ----
# A service record tells the handheld which service (UID) handles a content type and through
# which gateway; without one its mail program has no e-mail service at all. It travels as
# an ordinary data datagram with the content type "SERVICE_BOOK" (envelope without fields,
# plain container): version 0x10, then tag | length (varint) | value until tag 0.
# Tags: 1 name, 2 account address, 4 network address (MAN, 4 bytes), 5 port (4 bytes),
# 6 UID, 8 content id, 0x0A compression and 0x0B encryption mode (4 bytes; 1 = never, missing
# = 2), 0x28 host routing (the gateway MAN, needed on a handheld without a routing table),
# 0x32 description, 9 application data (for mail: the address types it serves, below), 0x14 the
# key of the service: 1, its name (0-terminated, <realm>+<key set>+<version>), 16 bytes. The key
# is not protected in the record. A second record with a UID that the handheld has: software 2.1
# replaces the old one and may list the new one in bold until the user accepts it; 2.5 ignores it.

ADDR_ALL = 0x1C1E   # address types a service serves (bit n = type n): e-mail 2, phone 4, fax 8,
                    # one-way pager 0x10, PIN 0x400, IVR 0x800, I@P 0x1000
SB_VERSION = 0x10
SB_NAME, SB_ADDRESS, SB_MAN, SB_PORT, SB_UID, SB_CID = 1, 2, 4, 5, 6, 8
SB_APP_DATA, SB_COMPRESSION, SB_ENCRYPTION, SB_ROUTING, SB_DESCRIPTION = 9, 0x0A, 0x0B, 0x28, 0x32
SB_KEY = 0x14
SB_NEVER, SB_ALWAYS = 1, 2                 # compression and encryption modes
SB_KEY_SYMMETRIC = b'\x01'                 # the first byte of the key field
SB_APP_ADDRESS_TYPES = b'\x10\x30\x04'    # application data version 0x10, a 4-byte 30-int


def _sb_field(tag, value):
    return bytes([tag]) + vstr(value)


def service_book_build(uid, gateway_man, name='Bramble', address='', cid='CMIME',  # noqa: PLR0913
                       description='Bramble gateway', address_types=None, key=None, key_name=b''):
    """A service record; with a key, the handheld enciphers what it sends to the service"""
    mode = SB_ALWAYS if key else SB_NEVER
    m4 = struct.pack('>I', gateway_man)
    route = b'\x20\x08\x02\x00' + vstr(b'Mobitex') + b'\x05\x00\x05\x01' + m4 + b'\x00'
    out = bytes([SB_VERSION]) + _sb_field(SB_NAME, name.encode())
    if address:
        out += _sb_field(SB_ADDRESS, address.encode())
    out += _sb_field(SB_MAN, m4) + _sb_field(SB_PORT, struct.pack('>I', GME_PORT))
    out += _sb_field(SB_UID, uid.encode()) + _sb_field(SB_CID, cid.encode()) + _sb_field(SB_ROUTING, route)
    if address_types is not None:
        # application data: version 0x10, entries tag | varint length | value, 0; 0x30 = a
        # 30-int: the address types (without it e-mail only)
        out += _sb_field(SB_APP_DATA, SB_APP_ADDRESS_TYPES + struct.pack('>I', address_types) + b'\x00')
    out += _sb_field(SB_COMPRESSION, struct.pack('>I', mode))
    out += _sb_field(SB_ENCRYPTION, struct.pack('>I', mode))
    if key:
        out += _sb_field(SB_KEY, SB_KEY_SYMMETRIC + key_name + b'\0' + key)
    if description:
        out += _sb_field(SB_DESCRIPTION, description.encode())
    return out + b'\x00'


def service_book_gme(txid, record):
    return gme_build(txid, container_build(record, False), (), ctype=b'SERVICE_BOOK')


# ---- CMIME mail ----
# Content: a command byte, then for a message (1, 2) version 0x10, header fields (tag, varint
# length, value) until 0, then body parts. Commands:
#   1, 2  message (both directions; the handheld sends 2)
#   4     "More" request from the handheld: 30-ints ref id, part id, bytes held, bytes wanted
#   5     "More" data from the gateway: ref id, part id, offset, total, a byte, text (string)
#   0xF7  System Message, 0xF8 Network Error Message, 0xF9 Registration: text, 0-terminated
#   0xFB  delivery confirmation: ref id, then '@' + address per delivered recipient (exactly as
#         the handheld wrote it, prefix included), 0
#   0xFE  error for a sent message: ref id, code, optional '@' + text
# A "30-int" is 0x30, a length (1, 2 or 4) and the value, big endian.
# Header tags: 1 From, 2 Sender, 3 Reply-To, 4 To, 5 Cc, 6 Bcc, 7 date (4 bytes, seconds since
# 1970), 8 Subject, 9 message id, 10 original message id, 0x0B priority (1 normal, 2 high),
# 0xF1 message reference id (4 bytes), 0xF2 the original's reference id (a reply or forward
# whose original text the gateway adds), 0xF6 2 reply / 4 forward, 0xF8 confirmations asked
# (bit 0 delivery, bit 1 read), 0xF9 notification level (1 byte; 1 = urgent, see the handheld's
# option "Level 1 Notify Only").
# Addresses: "address[\0name]"; prefixes PHN: phone, FAX: fax (with \0 name), TAP: one-way
# pager, IVR: voice call, IAP: another pager, PIN: (or 6..8 digits) a handheld's PIN, which the
# handheld sends straight to that handheld's MAN; anything else is an e-mail address.
# Body part: fields (1 = kind and encoding, 2 bytes; 0xF0 total length; 0xF1 part id for "More";
# 0xF2 file name) | 0 | data (string). Kinds: 1 multipart (data = parts), 2 text, 3 attachment,
# 4 receipt data (tag, 1-byte length, value: F1 ref id, F9 recipient, FA status 0x10 read,
# 0x20 delivered, 0x40 error). Encoding 0xFF: a string with the type follows; the handheld's own
# attachments have kind 3 and the type "X-rimdevice<name>", for a contact "X-rimdeviceAddress Book:<name>"
# with its fields as text (contacts.py).

FIELD_NAMES = {TAG_FROM: 'From', TAG_SENDER: 'Sender', TAG_REPLY_TO: 'Reply-To', TAG_TO: 'To', TAG_CC: 'Cc',
               TAG_BCC: 'Bcc', TAG_DATE: 'Date', TAG_SUBJECT: 'Subject', TAG_MESSAGE_ID: 'Message-Id',
               TAG_ORIGINAL_ID: 'In-Reply-To-Id'}
ADDRESS_TAGS = (TAG_FROM, TAG_SENDER, TAG_REPLY_TO, TAG_TO, TAG_CC, TAG_BCC)
PREFIXES = {'PHN:': 'phone', 'FAX:': 'fax', 'TAP:': 'pager', 'IVR:': 'voice', 'IAP:': 'iap', 'PIN:': 'pin'}
KIND_TEXT, KIND_MULTI, KIND_ATTACH, KIND_RECEIPT = 2, 1, 3, 4
TEXT_KIND = bytes([KIND_TEXT, 1])          # kind and encoding of a text part
ATTACH_KIND = bytes([KIND_ATTACH, 1])
ENCODING_NAMED = 0xFF                      # the type of the part is a string
DEVICE_TYPE = 'X-rimdevice'
CONTACT_TYPE = DEVICE_TYPE + 'Address Book:'


@dataclass
class Part:
    """A body part"""
    fields: List[Tuple[int, bytes]]
    data: bytes
    kind: int = KIND_TEXT
    encoding: int = 1
    total: Optional[int] = None
    part_id: Optional[int] = None
    name: Optional[str] = None
    type: Optional[str] = None        # with encoding 0xFF
    parts: List['Part'] = field(default_factory=list)   # a multipart's parts

    def is_contact(self):
        return bool(self.type and self.type.startswith(CONTACT_TYPE))


@dataclass
class Mail:
    """A CMIME content: a message (command 1, 2), a "More" request (4), a notice (text) or another
    command (rest)"""
    command: int
    version: Optional[int] = None
    fields: List[Tuple[int, bytes]] = field(default_factory=list)
    parts: List[Part] = field(default_factory=list)
    ref: Optional[int] = None
    part_id: Optional[int] = None
    held: Optional[int] = None
    wanted: Optional[int] = None
    text: Optional[bytes] = None
    rest: Optional[bytes] = None


def int30(v):
    v = int(v)
    if 0 <= v < BYTE_LIMIT:
        return bytes([INT30, 1, v])
    if 0 <= v < WORD_LIMIT:
        return bytes([INT30, 2]) + struct.pack('>H', v)
    return bytes([INT30, 4]) + struct.pack('>I', v & 0xFFFFFFFF)


def read_int30(r):
    if r.u8() != INT30:
        raise ValueError('not a 30-int')
    n = r.u8()
    if n not in INT30_SIZES:
        raise ValueError('30-int of %d bytes' % n)
    return int.from_bytes(r.take(n), 'big')


def int_field(v):
    """A header or part field holding an int: 1, 2 or 4 bytes."""
    return struct.pack('>B' if v < BYTE_LIMIT else '>H' if v < WORD_LIMIT else '>I', v)


def address_kind(a):
    """(kind, number or address, name) of an address value."""
    a, _, name = a.partition('\0')
    a = a.strip()
    for p, k in PREFIXES.items():
        if a.upper().startswith(p):
            return k, a[len(p):], name
    if a.isdigit() and PIN_DIGITS[0] <= len(a) <= PIN_DIGITS[1]:
        return 'pin', a, name
    return 'email', a, name


def _part(r):
    p = Part(r.tagged(), b'')
    p.data = r.vstr()
    for t, v in p.fields:
        if t == PART_TAG_KIND and len(v) >= PART_KIND_BYTES:
            p.kind, p.encoding = v[0], v[1]
            if p.encoding == ENCODING_NAMED:
                p.type = Reader(v[PART_KIND_BYTES:]).vstr().decode('latin-1')
        elif t == PART_TAG_TOTAL and v:
            p.total = int.from_bytes(v, 'big')
        elif t == PART_TAG_PART_ID and v:
            p.part_id = int.from_bytes(v, 'big')
        elif t == PART_TAG_NAME:
            p.name = v.decode('latin-1')
    if p.kind == KIND_MULTI:
        p.parts = _parts(Reader(p.data))
    return p


def _parts(r):
    parts = []
    while r.left():
        parts.append(_part(r))
    return parts


def mail_parse(data):
    """A CMIME content -> Mail"""
    r = Reader(data)
    m = Mail(r.u8())
    if m.command == CMD_MORE_REQUEST:
        m.ref, m.part_id, m.held, m.wanted = read_int30(r), read_int30(r), read_int30(r), read_int30(r)
        return m
    if m.command in NOTICES.values():
        m.text = r.rest()
        return m
    if m.command not in (CMD_MESSAGE_1, CMD_MESSAGE):
        m.rest = r.rest()
        return m
    m.version = r.u8()
    if m.version & VERSION_MASK != CMIME_VERSION:
        raise ValueError('CMIME version 0x%02X' % m.version)
    m.fields = r.tagged()
    m.parts = _parts(r)
    return m


def mail_fields(m, tag):
    return [v for t, v in m.fields if t == tag]


def mail_int(m, tag):
    v = mail_fields(m, tag)
    return int.from_bytes(v[0], 'big') if v and v[0] else None


def flat_parts(parts):
    for p in parts:
        if p.kind == KIND_MULTI:
            yield from flat_parts(p.parts)
        else:
            yield p


def mail_body(m):
    return b''.join(p.data for p in flat_parts(m.parts) if p.kind == KIND_TEXT)


def receipt_parse(data):
    """The TLV list of a receipt part: tag, 1-byte length, value, 0 at the end."""
    out, i = {}, 0
    while i < len(data) and data[i]:
        t, n = data[i], data[i + 1]
        out[t] = data[i + 2:i + 2 + n]
        i += 2 + n
    return out


def text_part(text, total=None, part_id=None):
    f = bytes([PART_TAG_KIND]) + vstr(TEXT_KIND)
    if total is not None:
        f += bytes([PART_TAG_TOTAL]) + vstr(int_field(total))
    if part_id is not None:
        f += bytes([PART_TAG_PART_ID]) + vstr(int_field(part_id))
    return f + b'\0' + vstr(text)


def attachment_part(name, size):
    """An attachment the handheld lists by name (its data stays at the gateway)."""
    return bytes([PART_TAG_KIND]) + vstr(ATTACH_KIND) + bytes([PART_TAG_NAME]) + \
        vstr(name.encode('latin-1', 'replace')[:ATTACHMENT_NAME_MAX]) + \
        bytes([PART_TAG_TOTAL]) + vstr(int_field(size)) + b'\0' + vstr(b'')


def contact_part(name, data):
    """A contact that the handheld can open and add to its Address Book"""
    kind = bytes([KIND_ATTACH, ENCODING_NAMED]) + vstr(
        (CONTACT_TYPE + name).encode('latin-1', 'replace')[:ATTACHMENT_NAME_MAX])
    total = struct.pack('>I', len(data))
    return bytes([PART_TAG_KIND]) + vstr(kind) + bytes([PART_TAG_TOTAL]) + vstr(total) + b'\0' + vstr(data)


def _latin1(x):
    return x if isinstance(x, bytes) else x.encode('latin-1', 'replace')


def _field(tag, value):
    return bytes([tag]) + vstr(value)


def mail_build(frm, to, subject, text, when=None, command=CMD_MESSAGE, extra=(), cc=(),  # noqa: PLR0913
               reply_to=None, ref=None, priority=None, total=None, part_id=None, attachments=(),
               contacts=()):
    """A message to the handheld. text: the part sent now (bytes or str); total/part_id: the
    whole text's length and an id when only the first part is sent ("More" fetches the rest).
    attachments: (name, size) listed by name; contacts: (name, the handheld's text of a contact)."""
    when = int(when if when is not None else datetime.datetime.now(datetime.timezone.utc).timestamp())
    out = bytes([command, CMIME_VERSION]) + _field(TAG_FROM, _latin1(frm) + b'\0')
    if reply_to:
        out += _field(TAG_REPLY_TO, _latin1(reply_to))
    for a in ([to] if isinstance(to, str) else to):
        out += _field(TAG_TO, _latin1(a))
    for a in cc:
        out += _field(TAG_CC, _latin1(a))
    out += _field(TAG_DATE, struct.pack('>I', when & 0xFFFFFFFF)) + _field(TAG_SUBJECT, _latin1(subject))
    if priority:
        out += _field(TAG_PRIORITY, bytes([priority]))
    if ref is not None:
        out += _field(TAG_REF, struct.pack('>I', ref & 0xFFFFFFFF))
    for t, v in extra:
        out += _field(t, v)
    out += b'\0' + text_part(_latin1(text), total, part_id)
    for name, size in attachments:
        out += attachment_part(name, size)
    for name, data in contacts:
        out += contact_part(name, data)
    return out


def more_build(ref, part_id, offset, total, text):
    """Command 5: the next piece of a text the handheld asked for."""
    return bytes([CMD_MORE_DATA]) + int30(ref) + int30(part_id) + int30(offset) + int30(total) + b'\x00' + \
        vstr(text)


def confirm_build(ref, addresses):
    """Command 0xFB: these recipients of the handheld's message (ref id) got it."""
    out = bytes([CMD_CONFIRM]) + int30(ref)
    for a in addresses:
        out += b'@' + vstr(a.encode('latin-1', 'replace'))
    return out + b'\0'


def error_build(ref, code, text=''):
    """Command 0xFE: the handheld's message (ref id) failed: 0x23 invalid address, 0x24 body,
    0x25 structure, 0x26 unknown attachment, 0x31 original not found, 0x42..0x44 "More"."""
    out = bytes([CMD_ERROR]) + int30(ref) + int30(code)
    if text:
        out += b'@' + vstr(text.encode('latin-1', 'replace'))
    return out


def notice_build(kind, text):
    """0xF7 System Message, 0xF8 Network Error Message, 0xF9 Registration."""
    return bytes([NOTICES[kind]]) + text.encode('latin-1', 'replace') + b'\0'   # a 0-terminated string


def _field_line(t, v):
    """The header line of one field"""
    if t == TAG_DATE and len(v) == DATE_BYTES:
        v = datetime.datetime.fromtimestamp(struct.unpack('>I', v)[0], datetime.timezone.utc) \
            .strftime('%a, %d %b %Y %H:%M:%S +0000')
        return 'Date: %s' % v
    if t in ADDRESS_TAGS:
        k, a, name = address_kind(v.decode('latin-1'))
        a = a if k == 'email' else '%s:%s' % (k, a)
        return '%s: %s' % (FIELD_NAMES[t], ('"%s" <%s>' % (name, a)) if name else a)
    if t in FIELD_NAMES:
        return '%s: %s' % (FIELD_NAMES[t], v.rstrip(b'\0').decode('latin-1'))
    if t == TAG_PRIORITY and v:
        return 'X-Priority: %s' % ('1 (Highest)' if v[0] == PRIORITY_HIGH else '3 (Normal)')
    if t in (TAG_REF, TAG_ORIGINAL_REF) and v:
        return 'X-RIM-%s: %d' % ('Ref' if t == TAG_REF else 'Original-Ref', int.from_bytes(v, 'big'))
    if t == TAG_KIND and v:
        return 'X-RIM-Kind: %s' % {2: 'reply', 4: 'forward'}.get(v[0], v[0])
    if t == TAG_CONFIRM and v:
        return 'X-RIM-Confirm: %s' % ' '.join(n for b, n in ((1, 'delivery'), (2, 'read')) if v[0] & b)
    if t == TAG_LEVEL and v:
        return 'X-Bramble-Level: %d' % v[0]
    return 'X-RIM-Field-%02X: %s' % (t, v.hex())


def mail_text(m):
    """A readable RFC 822 style text of a parsed message."""
    lines = [_field_line(t, v) for t, v in m.fields]
    for p in flat_parts(m.parts):
        if p.kind == KIND_ATTACH:
            name = p.type.removeprefix(DEVICE_TYPE) if p.type else p.name
            lines.append('X-RIM-Attachment: %s' % (name if name is not None else 'unrecognized'))
    return '\n'.join(lines) + '\n\n' + mail_body(m).decode('latin-1')


# ---- remote address lookup ("ALP") ----
# Envelope content type "ALP". A STR is a varint length and the bytes, an INT a varint length and
# the shortest big-endian value. Request from the handheld:
#   10 | query id (4) | 01 | 02 STR(query) | 08 STR(sort order) | [05 INT(offset)] |
#   [06 INT(number wanted)] | [07 STR(fields wanted)] | 00
# Answer: 10 | query id (4) | 02 (results; 0x80/0x81 error) | tags | 00, tags:
#   01 varint length + record: pairs of a field type byte and a STR; 03 INT results in this
#   answer; 04 INT results available; 0x81 STR error text; 0x82 INT error code.
# Field types: 1 e-mail, 2 phone (not shown), 3 fax, 6 work, 7 home, 8 mobile phone, 9 pager,
# 10 PIN, 32 name, 33 company.

# the field types sent for an entry of the address book; 'phone' is the work phone (2 is not shown)
ALP_FIELDS = {'email': 1, 'phone': 6, 'fax': 3, 'pager': 9, 'pin': 10, 'name': 32, 'company': 33}
ALP_VERSION = 0x10
ALP_QUERY, ALP_OFFSET, ALP_COUNT, ALP_FIELDS_WANTED, ALP_SORT = 2, 5, 6, 7, 8
ALP_RESULTS, ALP_ERROR = 0x02, 0x80
ALP_RECORD, ALP_IN_ANSWER, ALP_AVAILABLE, ALP_ERROR_TEXT, ALP_ERROR_CODE = 0x01, 0x03, 0x04, 0x81, 0x82
ALP_COUNT_DEFAULT = 10


@dataclass
class AlpQuery:
    id: int
    command: int
    offset: int = 0
    count: int = ALP_COUNT_DEFAULT
    query: Optional[str] = None
    sort: Optional[str] = None
    fields: Optional[str] = None


def alp_int(v):
    b = v.to_bytes(max(1, (v.bit_length() + 7) // 8), 'big')
    return vint_enc(len(b)) + b


def alp_parse_request(data):
    r = Reader(data)
    if r.u8() != ALP_VERSION:
        raise ValueError('ALP version')
    q = AlpQuery(struct.unpack('>I', r.take(TXID_BYTES))[0], r.u8())
    while r.left():
        t = r.u8()
        if t == 0:
            break
        v = r.vstr()
        if t == ALP_QUERY:
            q.query = v.decode('latin-1')
        elif t == ALP_SORT:
            q.sort = v.decode('latin-1')
        elif t == ALP_OFFSET:
            q.offset = int.from_bytes(v, 'big')
        elif t == ALP_COUNT:
            q.count = int.from_bytes(v, 'big')
        elif t == ALP_FIELDS_WANTED:
            q.fields = v.decode('latin-1')
    return q


def alp_build_results(qid, records, available):
    """records: lists of (field name, value)."""
    out = bytes([ALP_VERSION]) + struct.pack('>I', qid) + bytes([ALP_RESULTS])
    for rec in records:
        body = b''.join(bytes([ALP_FIELDS[k]]) + vstr(v.encode('latin-1', 'replace')) for k, v in rec if v)
        out += bytes([ALP_RECORD]) + vstr(body)
    out += bytes([ALP_IN_ANSWER]) + alp_int(len(records))
    return out + bytes([ALP_AVAILABLE]) + alp_int(available) + b'\x00'


def alp_build_error(qid, code, text):
    return bytes([ALP_VERSION]) + struct.pack('>I', qid) + bytes([ALP_ERROR, ALP_ERROR_TEXT]) + \
        vstr(text.encode('latin-1', 'replace')) + bytes([ALP_ERROR_CODE]) + alp_int(code) + b'\x00'


# ---- self-test: the 2002 capture ----

CAPTURE_2002 = """FD236881B808FD23680186BF00020000002510DF 000000000200022020074731303131303100A357
07AFFFAB5005434D494D4503408080805400A303 000010C0004C021004136B696E6770696E405D94
61747374616B652E636F6D01093136353839612C 3637320007043C1116E40803466F6F0B010151BA
F1044B8317940001020201000F53656C6C20A06B 746865206661726D2E0A1000000000000000DE5E""".split()

CAPTURE_MPAK_TYPE = 0x02      # the captured MPAK is a DATA MPAK
CAPTURE_TXID = 0x07AFFFAB

# the service book record the SDK 2.5 simulator accepted (gateway 100031, UID G101101)
SERVICE_BOOK_VECTOR = bytes.fromhex(
    '1001074272616d626c65021173696d406272616d626c652e6c6f63616c0404000186bf05040000000206074731303131303108'
    '05434d494d45281520080200074d6f626974657805000501000186bf000a04000000010b0400000001320f4272616d626c6520'
    '6761746577617900')


def _capture_mpak():
    """The MPAK of the captured frame: its blocks without CRCs, cut to the bytes used"""
    s = b''.join(bytes.fromhex(line[:36]) for line in CAPTURE_2002)
    last = (s[4] >> 4) | ((s[3] >> 5) & 1) << 4
    return s[:18 * (s[5] - 1) + last][6:]


def _selftest():
    mpak = _capture_mpak()
    assert mpak[7] == CAPTURE_MPAK_TYPE, 'DATA'
    dg = MdpAssembler().add(mdp_parse(mpak[11:]))
    assert dg and dg.sport == GME_PORT and dg.dport == GME_PORT
    g = gme_parse(dg.data)
    assert g.fields == [(GME_TAG_SERVICE, b'G101101')] and g.txid == CAPTURE_TXID and g.ctype == b'CMIME'
    content, _ = container_parse(g.content)
    m = mail_parse(content)
    text = mail_text(m)
    assert 'To: kingpin@atstake.com' in text and 'Subject: Foo' in text and 'Sell the farm.' in text
    assert 'Date: Fri, 07 Dec 2001 19:22:12 +0000' in text
    # the encoder gives back the same layers
    assert gme_parse(gme_build(g.txid, g.content, g.fields)) == g
    assert container_parse(container_build(content))[0] == content
    try:
        import Crypto  # noqa: F401, PLC0415
    except ImportError:
        print('pycryptodome is not installed: encryption not tested')
    else:
        key = bytes(range(16))
        keyed = container_build(content, key=key, key_name=b'B+1+1')
        assert keyed[:8] == b'\0\0B+1+1\0' and keyed[24:26] == b'\0\x19' and len(keyed[26:]) % 8 == 0
        assert container_parse(keyed, key) == (content, {'names': [b'B+1+1'], 'coding': 0x19})
    sb = service_book_build('G101101', 0x0186BF, address='sim@bramble.local')
    assert sb == SERVICE_BOOK_VECTOR, sb.hex()
    mb = mail_build('16589672', 'kingpin@atstake.com', 'Foo', 'Sell the farm.\n', when=0x3C1116E4,
                    extra=[(TAG_PRIORITY, b'\x01'), (TAG_REF, bytes.fromhex('4B831794'))])
    assert sorted(mail_parse(mb).fields) == sorted(m.fields), (mail_parse(mb), m)
    long = bytes(range(256)) * 8
    big = mdp_build(5, long)
    asm2 = MdpAssembler()
    out = [asm2.add(mdp_parse(x)) for x in big]
    assert out[-1].data == long and len(big) == 1 + -(-(len(long) - MDP_FIRST) // MDP_NEXT)
    q = alp_parse_request(bytes.fromhex('10000000010102') + vstr(b'smith') + bytes.fromhex('080006010A00'))
    assert q == AlpQuery(1, 1, query='smith', sort=''), q
    print(text)
    print('self-test passed')


if __name__ == '__main__':
    _selftest()
