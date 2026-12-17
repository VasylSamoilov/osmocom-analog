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
              0 | algorithm (0: no key) | key alias (string, empty) | coding byte |
              data
            coding byte: high nibble 1 = compressed, low nibble = cipher (0 none).
            Compressed data: blocks of up to 4096 bytes each (rimlz.py): 0x2? LZ77,
            0xC0 stored, 0xCA Burrows-Wheeler + move-to-front + Huffman, 0x1? end;
            padded with zeros to a multiple of 8 bytes.
  CMIME     the mail: command (1: message? 2: message) | version (0x10) |
              fields: tag (1) + string ... | 0 | body parts.
            Field tags: 1 From, 2 and 3 other sender fields, 4 To, 5 Cc, 6 Bcc, 7 date
            (4 bytes, seconds since 1970), 8 Subject; others kept as they are.
            Body part: fields (tag 1 = kind and encoding: 2 bytes, 02 01 = text) | 0 |
            text (string).

The published capture (Kingpin, @stake, January 2002) is the test vector: python3 rimproto.py
"""

import datetime
import struct

import rimlz

GME_PORT = 2
MDP_FIRST = 504
MDP_NEXT = 509
MDP_MAX_PARTS = 32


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
        for _ in range(5):
            c = self.u8()
            v = (v << 7) | (c & 0x7F)
            if not c & 0x80:
                return v
        raise ValueError('varint too long')

    def vstr(self):
        return self.take(self.vint())

    def rest(self):
        return self.take(self.left())


def vstr(b):
    return vint_enc(len(b)) + bytes(b)


# ---- MDP ----

def mdp_parse(data):
    """One MDP part -> dict (kind 'data', 'ack', 'part-ack', 'control', 'probe')."""
    d = bytes(data)
    if len(d) == 1:
        return {'kind': 'probe' if d[0] == 0 else 'ack', 'id': d[0]}
    if len(d) == 2:
        return {'kind': 'part-ack', 'id': d[0], 'part': d[1] & 0x7F}
    if len(d) >= 3 and d[1] == 0x7F:
        return {'kind': 'control', 'id': d[0], 'code': d[2], 'rest': d[3:]}
    if len(d) < 3:
        raise ValueError('MDP part too short')
    part = d[1] & 0x7F
    p = {'kind': 'data', 'id': d[0], 'part': part, 'part_ack': bool(d[1] & 0x80),
         'count': (d[2] & 0x7F) + 1}
    if part == 0:
        if len(d) < 8:
            raise ValueError('MDP first part too short')
        p.update(flags=d[3], ack=bool(d[3] & 0x80), control=d[3] & 7,
                 sport=d[4] << 8 | d[5], dport=d[6] << 8 | d[7], data=d[8:])
    else:
        p['data'] = d[3:]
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
    parts = [bytes([did, 0, n, 0x80 if ack else 0, sport >> 8, sport & 0xFF, dport >> 8, dport & 0xFF]) + chunks[0]]
    for i, c in enumerate(chunks[1:], 1):
        parts.append(bytes([did, i, n]) + c)
    return parts


class MdpAssembler:
    """Collects the parts of the datagrams from one MAN."""

    def __init__(self):
        self.pending = {}   # id -> {'count', 'parts': {n: data}, 'first': dict}
        self.done = []      # recent (id, data) to drop repeats

    def add(self, p):
        """Returns (complete datagram dict or None)."""
        e = self.pending.setdefault(p['id'], {'count': p['count'], 'parts': {}, 'first': None})
        if p['part'] >= e['count']:
            return None
        e['parts'][p['part']] = p['data']
        if p['part'] == 0:
            e['first'] = p
        if e['first'] is None or len(e['parts']) < e['count']:
            return None
        del self.pending[p['id']]
        data = b''.join(e['parts'][i] for i in range(e['count']))
        key = (p['id'], data)
        if key in self.done:
            return {'repeat': True, **e['first'], 'data': data}
        self.done = (self.done + [key])[-16:]
        return {'repeat': False, **e['first'], 'data': data}


# ---- GME ----

def gme_parse(data):
    r = Reader(data)
    g = {'version': r.u8(), 'fields': []}
    if g['version'] & 0xF0 != 0x20:
        raise ValueError('GME version 0x%02X' % g['version'])
    while True:
        t = r.u8()
        if t == 0:
            break
        g['fields'].append((t, r.vstr()))
    g['txid'] = struct.unpack('>I', r.take(4))[0]
    if r.u8() != 0x50:
        raise ValueError('GME: no P')
    g['ctype'] = r.vstr()
    g['command'] = r.u8()
    if g['command'] == 3:
        g['marker'] = r.u8()
        g['content'] = r.take(r.vint())
    else:
        g['rest'] = r.rest()
    return g


def gme_build(txid, content, fields=(), ctype=b'CMIME'):
    out = bytes([0x20])
    for t, v in fields:
        out += bytes([t]) + vstr(v)
    out += b'\0' + struct.pack('>I', txid) + b'P' + vstr(ctype) + b'\x03\x40'
    return out + vint_enc(len(content), 4) + content


# ---- container ----

def container_parse(data):
    r = Reader(data)
    if r.u8() != 0:
        raise ValueError('container: first byte not 0')
    alg = r.u8()
    if alg != 0:
        raise ValueError('container: algorithm %d (keyed) not supported' % alg)
    alias = r.vstr()
    coding = r.u8()
    if coding & 0x0F:
        raise ValueError('container: cipher %d not supported' % (coding & 0x0F))
    if not coding >> 4:
        return r.rest(), {'alias': alias, 'coding': coding}
    try:
        return rimlz.decompress(r.rest(), strict=False)[0], {'alias': alias, 'coding': coding}
    except rimlz.FormatError as e:
        raise ValueError('container: %s' % e)


def container_build(data, compressed_form=True):
    """Compressed as the handheld compresses (stored, LZ or BWT blocks, padded to 8 bytes,
    which the handheld's decoder needs), or plain."""
    if not compressed_form:
        return b'\0\0\0\x00' + data
    return b'\0\0\0\x10' + rimlz.compress(data, pad8=True)


# ---- registration ----
# A handheld without a gateway sends a registration request to the registration MAN (101386
# by default), MDP port 3 to port 3: software 2.0 sends 21 07; 2.5 sends 30 07 80 28 and
# tagged fields (1 OS version, 2 ?, 3 MAN, 4 model "RIM957", 5 network code, 8 ESN; each tag,
# length (1 byte), value), 84 and its service ids, maybe 86 01 01, then 00. The answer must come
# from that same MAN, port 3: 10 08 00000001 <gateway MAN, 4 bytes> 00000000 gives the handheld
# one host routing record with that gateway as its default. It then sends the gateway an
# envelope with the content type "RIM_REG".

def registration_reply(gateway_man):
    return b'\x10\x08' + struct.pack('>III', 1, gateway_man, 0)


def registration_text(data):
    d = bytes(data)
    if d[:2] == b'\x21\x07':
        return '(software 2.0)'
    if d[:4] != b'\x30\x07\x80\x28':
        return d.hex()
    out, i = [], 4
    names = {1: 'os', 2: 'id2', 3: 'man', 4: 'model', 5: 'network', 8: 'esn'}
    while i + 2 <= len(d) and d[i] < 0x80:
        t, n = d[i], d[i + 1]
        v = d[i + 2:i + 2 + n]
        out.append('%s=%s' % (names.get(t, 'tag%d' % t),
                              v.rstrip(b'\0').decode('latin-1') if t == 4 else v.hex()))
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
# 0x32 description, 9 application data (for mail: the address types it serves, below). A handheld
# ignores a second record with a UID it already has.

ADDR_ALL = 0x1C1E   # address types a service serves (bit n = type n): e-mail 2, phone 4, fax 8,
                    # one-way pager 0x10, PIN 0x400, IVR 0x800, I@P 0x1000


def service_book_build(uid, gateway_man, name='Bramble', address='', cid='CMIME',
                       description='Bramble gateway', compression=1, encryption=1, address_types=None):
    m4 = struct.pack('>I', gateway_man)
    route = b'\x20\x08\x02\x00' + vstr(b'Mobitex') + b'\x05\x00\x05\x01' + m4 + b'\x00'
    out = b'\x10' + b'\x01' + vstr(name.encode())
    if address:
        out += b'\x02' + vstr(address.encode())
    out += b'\x04' + vstr(m4) + b'\x05' + vstr(struct.pack('>I', GME_PORT))
    out += b'\x06' + vstr(uid.encode()) + b'\x08' + vstr(cid.encode()) + b'\x28' + vstr(route)
    if address_types is not None:
        # application data: version 0x10, entries tag | varint length | value, 0; 0x30 = a
        # 30-int: the address types (without it e-mail only)
        out += b'\x09' + vstr(b'\x10\x30\x04' + struct.pack('>I', address_types) + b'\x00')
    out += b'\x0a' + vstr(struct.pack('>I', compression)) + b'\x0b' + vstr(struct.pack('>I', encryption))
    if description:
        out += b'\x32' + vstr(description.encode())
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
# (bit 0 delivery, bit 1 read), 0xF9 notification level.
# Addresses: "address[\0name]"; prefixes PHN: phone, FAX: fax (with \0 name), TAP: one-way
# pager, IVR: voice call, IAP: another pager, PIN: (or 6..8 digits) a handheld's PIN, which the
# handheld sends straight to that handheld's MAN; anything else is an e-mail address.
# Body part: fields (1 = kind and encoding, 2 bytes; 0xF0 total length; 0xF1 part id for "More";
# 0xF2 file name) | 0 | data (string). Kinds: 1 multipart (data = parts), 2 text, 3 attachment,
# 4 receipt data (tag, 1-byte length, value: F1 ref id, F9 recipient, FA status 0x10 read,
# 0x20 delivered, 0x40 error).

FIELD_NAMES = {1: 'From', 2: 'Sender', 3: 'Reply-To', 4: 'To', 5: 'Cc', 6: 'Bcc', 7: 'Date', 8: 'Subject',
               9: 'Message-Id', 10: 'In-Reply-To-Id'}
ADDRESS_TAGS = (1, 2, 3, 4, 5, 6)
PREFIXES = {'PHN:': 'phone', 'FAX:': 'fax', 'TAP:': 'pager', 'IVR:': 'voice', 'IAP:': 'iap', 'PIN:': 'pin'}
KIND_TEXT, KIND_MULTI, KIND_ATTACH, KIND_RECEIPT = 2, 1, 3, 4


def int30(v):
    v = int(v)
    if 0 <= v < 0x100:
        return b'\x30\x01' + bytes([v])
    if 0 <= v < 0x10000:
        return b'\x30\x02' + struct.pack('>H', v)
    return b'\x30\x04' + struct.pack('>I', v & 0xFFFFFFFF)


def read_int30(r):
    if r.u8() != 0x30:
        raise ValueError('not a 30-int')
    n = r.u8()
    if n not in (1, 2, 4):
        raise ValueError('30-int of %d bytes' % n)
    return int.from_bytes(r.take(n), 'big')


def int_field(v):
    """A header or part field holding an int: 1, 2 or 4 bytes."""
    return struct.pack('>B' if v < 0x100 else '>H' if v < 0x10000 else '>I', v)


def address_kind(a):
    """(kind, number or address, name) of an address value."""
    a, _, name = a.partition('\0')
    a = a.strip()
    for p, k in PREFIXES.items():
        if a.upper().startswith(p):
            return k, a[len(p):], name
    if a.isdigit() and 6 <= len(a) <= 8:
        return 'pin', a, name
    return 'email', a, name


def _parts(r):
    parts = []
    while r.left():
        pf = []
        while True:
            t = r.u8()
            if t == 0:
                break
            pf.append((t, r.vstr()))
        p = {'fields': pf, 'data': r.vstr(), 'kind': KIND_TEXT, 'encoding': 1}
        for t, v in pf:
            if t == 1 and len(v) >= 2:
                p['kind'], p['encoding'] = v[0], v[1]
            elif t in (0xF0, 0xF1) and v:
                p['total' if t == 0xF0 else 'part_id'] = int.from_bytes(v, 'big')
            elif t == 0xF2:
                p['name'] = v.decode('latin-1')
        if p['kind'] == KIND_MULTI:
            p['parts'] = _parts(Reader(p['data']))
        parts.append(p)
    return parts


def mail_parse(data):
    """A CMIME content: a message (command 1/2), or a dict for the other commands."""
    r = Reader(data)
    m = {'command': r.u8()}
    c = m['command']
    if c == 4:
        m.update(ref=read_int30(r), part_id=read_int30(r), held=read_int30(r), wanted=read_int30(r))
        return m
    if c in (0xF7, 0xF8, 0xF9):
        m['text'] = r.rest()
        return m
    if c not in (1, 2):
        m['rest'] = r.rest()
        return m
    m['version'] = r.u8()
    m['fields'] = []
    if m['version'] & 0xF0 != 0x10:
        raise ValueError('CMIME version 0x%02X' % m['version'])
    while True:
        t = r.u8()
        if t == 0:
            break
        m['fields'].append((t, r.vstr()))
    m['parts'] = _parts(r)
    return m


def mail_fields(m, tag):
    return [v for t, v in m.get('fields', []) if t == tag]


def mail_int(m, tag):
    v = mail_fields(m, tag)
    return int.from_bytes(v[0], 'big') if v and v[0] else None


def flat_parts(parts):
    for p in parts:
        if p['kind'] == KIND_MULTI:
            yield from flat_parts(p.get('parts', []))
        else:
            yield p


def mail_body(m):
    return b''.join(p['data'] for p in flat_parts(m.get('parts', [])) if p['kind'] == KIND_TEXT)


def receipt_parse(data):
    """The TLV list of a receipt part: tag, 1-byte length, value, 0 at the end."""
    out, i = {}, 0
    while i < len(data) and data[i]:
        t, n = data[i], data[i + 1]
        out[t] = data[i + 2:i + 2 + n]
        i += 2 + n
    return out


def text_part(text, total=None, part_id=None):
    f = b'\x01' + vstr(b'\x02\x01')
    if total is not None:
        f += b'\xf0' + vstr(int_field(total))
    if part_id is not None:
        f += b'\xf1' + vstr(int_field(part_id))
    return f + b'\0' + vstr(text)


def attachment_part(name, size):
    """An attachment the handheld lists by name (its data stays at the gateway)."""
    return b'\x01' + vstr(b'\x03\x01') + b'\xf2' + vstr(name.encode('latin-1', 'replace')[:64]) + \
        b'\xf0' + vstr(int_field(size)) + b'\0' + vstr(b'')


def mail_build(frm, to, subject, text, when=None, command=2, extra=(), cc=(), reply_to=None,
               ref=None, priority=None, total=None, part_id=None, attachments=()):
    """A message to the handheld. text: the part sent now (bytes or str); total/part_id: the
    whole text's length and an id when only the first part is sent ("More" fetches the rest)."""
    when = int(when if when is not None else datetime.datetime.now(datetime.timezone.utc).timestamp())
    enc = lambda x: x if isinstance(x, bytes) else x.encode('latin-1', 'replace')
    out = bytes([command, 0x10])
    out += b'\x01' + vstr(enc(frm) + b'\0')
    if reply_to:
        out += b'\x03' + vstr(enc(reply_to))
    for a in ([to] if isinstance(to, str) else to):
        out += b'\x04' + vstr(enc(a))
    for a in cc:
        out += b'\x05' + vstr(enc(a))
    out += b'\x07' + vstr(struct.pack('>I', when & 0xFFFFFFFF))
    out += b'\x08' + vstr(enc(subject))
    if priority:
        out += b'\x0b' + vstr(bytes([priority]))
    if ref is not None:
        out += b'\xf1' + vstr(struct.pack('>I', ref & 0xFFFFFFFF))
    for t, v in extra:
        out += bytes([t]) + vstr(v)
    out += b'\0' + text_part(enc(text), total, part_id)
    for name, size in attachments:
        out += attachment_part(name, size)
    return out


def more_build(ref, part_id, offset, total, text):
    """Command 5: the next piece of a text the handheld asked for."""
    return b'\x05' + int30(ref) + int30(part_id) + int30(offset) + int30(total) + b'\x00' + vstr(text)


def confirm_build(ref, addresses):
    """Command 0xFB: these recipients of the handheld's message (ref id) got it."""
    out = b'\xfb' + int30(ref)
    for a in addresses:
        out += b'@' + vstr(a.encode('latin-1', 'replace'))
    return out + b'\0'


def error_build(ref, code, text=''):
    """Command 0xFE: the handheld's message (ref id) failed: 0x23 invalid address, 0x24 body,
    0x25 structure, 0x26 unknown attachment, 0x31 original not found, 0x42..0x44 "More"."""
    out = b'\xfe' + int30(ref) + int30(code)
    if text:
        out += b'@' + vstr(text.encode('latin-1', 'replace'))
    return out


def notice_build(kind, text):
    """0xF7 System Message, 0xF8 Network Error Message, 0xF9 Registration."""
    return bytes([{'system': 0xF7, 'network': 0xF8, 'registration': 0xF9}[kind]]) + \
        text.encode('latin-1', 'replace') + b'\0'      # the handheld reads a 0-terminated string


def mail_text(m):
    """A readable RFC 822 style text of a parsed message."""
    lines = []
    for t, v in m['fields']:
        if t == 7 and len(v) == 4:
            v = datetime.datetime.fromtimestamp(struct.unpack('>I', v)[0], datetime.timezone.utc) \
                .strftime('%a, %d %b %Y %H:%M:%S +0000')
            lines.append('Date: %s' % v)
        elif t in ADDRESS_TAGS:
            k, a, name = address_kind(v.decode('latin-1'))
            a = a if k == 'email' else '%s:%s' % (k, a)
            lines.append('%s: %s' % (FIELD_NAMES[t], ('"%s" <%s>' % (name, a)) if name else a))
        elif t in FIELD_NAMES:
            lines.append('%s: %s' % (FIELD_NAMES[t], v.rstrip(b'\0').decode('latin-1')))
        elif t == 0x0B and v:
            lines.append('X-Priority: %s' % ('1 (Highest)' if v[0] == 2 else '3 (Normal)'))
        elif t in (0xF1, 0xF2) and v:
            lines.append('X-RIM-%s: %d' % ('Ref' if t == 0xF1 else 'Original-Ref', int.from_bytes(v, 'big')))
        elif t == 0xF6 and v:
            lines.append('X-RIM-Kind: %s' % {2: 'reply', 4: 'forward'}.get(v[0], v[0]))
        elif t == 0xF8 and v:
            lines.append('X-RIM-Confirm: %s' % ' '.join(n for b, n in ((1, 'delivery'), (2, 'read')) if v[0] & b))
        else:
            lines.append('X-RIM-Field-%02X: %s' % (t, v.hex()))
    for p in flat_parts(m['parts']):
        if p['kind'] == KIND_ATTACH:
            lines.append('X-RIM-Attachment: %s' % p.get('name', 'unrecognized'))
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

ALP_FIELDS = {'email': 1, 'phone': 6, 'fax': 3, 'pager': 9, 'pin': 10, 'name': 32, 'company': 33}   # 6 = work phone (2 is not shown)


def alp_int(v):
    b = v.to_bytes(max(1, (v.bit_length() + 7) // 8), 'big')
    return vint_enc(len(b)) + b


def alp_parse_request(data):
    r = Reader(data)
    if r.u8() != 0x10:
        raise ValueError('ALP version')
    q = {'id': struct.unpack('>I', r.take(4))[0], 'command': r.u8(), 'offset': 0, 'count': 10}
    while r.left():
        t = r.u8()
        if t == 0:
            break
        v = r.vstr()
        if t == 2:
            q['query'] = v.decode('latin-1')
        elif t == 8:
            q['sort'] = v.decode('latin-1')
        elif t == 5:
            q['offset'] = int.from_bytes(v, 'big')
        elif t == 6:
            q['count'] = int.from_bytes(v, 'big')
        elif t == 7:
            q['fields'] = v.decode('latin-1')
    return q


def alp_build_results(qid, records, available):
    """records: lists of (field name, value)."""
    out = b'\x10' + struct.pack('>I', qid) + b'\x02'
    for rec in records:
        body = b''.join(bytes([ALP_FIELDS[k]]) + vstr(v.encode('latin-1', 'replace')) for k, v in rec if v)
        out += b'\x01' + vstr(body)
    return out + b'\x03' + alp_int(len(records)) + b'\x04' + alp_int(available) + b'\x00'


def alp_build_error(qid, code, text):
    return b'\x10' + struct.pack('>I', qid) + b'\x80' + b'\x81' + vstr(text.encode('latin-1', 'replace')) + \
        b'\x82' + alp_int(code) + b'\x00'


# ---- self-test: the 2002 capture ----

KINGPIN = """FD236881B808FD23680186BF00020000002510DF 000000000200022020074731303131303100A357
07AFFFAB5005434D494D4503408080805400A303 000010C0004C021004136B696E6770696E405D94
61747374616B652E636F6D01093136353839612C 3637320007043C1116E40803466F6F0B010151BA
F1044B8317940001020201000F53656C6C20A06B 746865206661726D2E0A1000000000000000DE5E""".split()


def _selftest():
    s = b''.join(bytes.fromhex(l[:36]) for l in KINGPIN)
    last = (s[4] >> 4) | ((s[3] >> 5) & 1) << 4
    s = s[:18 * (s[5] - 1) + last]
    mpak = s[6:]
    assert mpak[7] == 0x02, 'DATA'
    p = mdp_parse(mpak[11:])
    asm = MdpAssembler()
    dg = asm.add(p)
    assert dg and dg['sport'] == 2 and dg['dport'] == 2
    g = gme_parse(dg['data'])
    assert g['fields'] == [(0x20, b'G101101')] and g['txid'] == 0x07AFFFAB and g['ctype'] == b'CMIME'
    content, info = container_parse(g['content'])
    m = mail_parse(content)
    text = mail_text(m)
    assert 'To: kingpin@atstake.com' in text and 'Subject: Foo' in text and 'Sell the farm.' in text
    assert 'Date: Fri, 07 Dec 2001 19:22:12 +0000' in text
    # the encoder gives back the same layers
    assert gme_parse(gme_build(g['txid'], g['content'], g['fields'])) == g
    assert container_parse(container_build(content))[0] == content
    # the service book record the SDK 2.5 simulator accepted (gateway 100031, UID G101101)
    sb = service_book_build('G101101', 0x0186BF, address='sim@bramble.local')
    assert sb == bytes.fromhex('1001074272616d626c6502117369 6d4062 72616d626c652e6c6f63616c040400 0186bf05040000000206074731303131303108054d4d494d45'.replace(' ', '').replace('054d4d494d45', '05434d494d45')) + \
        bytes.fromhex('281520080200074d6f6269746578050005010001 86bf000a0400000001 0b04000000013 20f4272616d626c6520676174657761790 0'.replace(' ', '')), sb.hex()
    mb = mail_build('16589672', 'kingpin@atstake.com', 'Foo', 'Sell the farm.\n', when=0x3C1116E4,
                    extra=[(0x0B, b'\x01'), (0xF1, bytes.fromhex('4B831794'))])
    assert sorted(mail_parse(mb)['fields']) == sorted(m['fields']), (mail_parse(mb), m)
    big = mdp_build(5, bytes(range(256)) * 8)
    asm2 = MdpAssembler()
    out = [asm2.add(mdp_parse(x)) for x in big]
    assert out[-1]['data'] == bytes(range(256)) * 8 and len(big) == 5
    q = alp_parse_request(bytes.fromhex('10000000010102') + vstr(b'smith') + bytes.fromhex('080006010A00'))
    assert q == {'id': 1, 'command': 1, 'offset': 0, 'count': 10, 'query': 'smith', 'sort': ''}, q
    print(text)
    print('self-test passed')


if __name__ == '__main__':
    _selftest()
