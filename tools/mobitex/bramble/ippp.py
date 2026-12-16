#!/usr/bin/env python3
"""IPPP: the BlackBerry 950/957 (handheld software 2.5) browser protocol.

The browser talks HTTP to a gateway over GME data commands whose content type is
"IPPP", sent to the service named in the service-book record with content id "IPPP".
Each GME data command carries one IPPP datagram:

    10 | connection id (4, BE, signed) | sequence (1) | flags (1) | 00 00 00 00
       | [address header, if flags bit 0] | payload

    address header: STR(protocol, "httpc") 06 10 STR(host) port (2, BE)
    STR = 2-byte BE length + text (Latin-1 bytes >= 0x80 are sent as 2-byte UTF-8,
          the length counts the UTF-8 bytes)

    A datagram is at most 1024 bytes including its header.

Flags (uplink, handheld -> gateway):
    0x01  address header present: the first datagram (sequence 0) of a connection the
          handheld opened (connection id >= 0)
    0x04  connection closed by the handheld (sent only if it drops the connection before
          the gateway's last datagram arrived); may carry no payload
Flags (downlink, gateway -> handheld); only these exact values are accepted:
    0x00  data
    0x04  data, last datagram (the response is complete)
    0x01  data with address header, sequence 0 only: opens a new incoming connection
          (push: connection id < 0, port 7874)
    0x05  0x01 + 0x04
    0x80  abort; optional payload 7F|FF + text (logged by the handheld)

Sequence numbers count datagrams per direction from 0 (8 bits).  The handheld follows
the wrap only once and only while it is still reading the first 256, so a response
must fit in 256 datagrams.  There is no
IPPP-level acknowledgement: the handheld sends the next uplink datagram after the
transport reported the previous one sent, and it files a repeated sequence number as a
new datagram, so a datagram must never be delivered twice (retransmit below IPPP with
the same GME transaction id).

The payload stream of a connection is compact HTTP:

    10 | start line, dictionary 2 compressed | 00 | header* | 00 | body

    request start line:  METHOD SP /path SP HTTP/1.x      (METHOD: GET, HEAD, POST)
    response start line: HTTP/1.x SP status [SP reason]   (reason omitted = the standard
                                                           phrase)
    header: token (0x80 + index into HEADER_NAMES) followed by a typed value, or
            name 00 value 00 for names not in the table.
    typed values (HEADER_TYPES, low nibble):
        1 date:   integer (Unix time) or, if it did not parse, a string
        2 int:    integer, or a string if not all digits
        3 string: text 00 (a leading 7F is an escape and is dropped)
        4 dict:   text compressed with dictionary (high nibble) 00
    integer: 0..127 -> one byte 0x80 + v; else one length byte (1..4) + BE bytes
    dictionary compression: an entry is replaced by one byte, its 1-based index; the
        other bytes are literal (must be 0x20..0x7F).

A first payload byte >= 0x20 instead of 0x10 makes the handheld read the response as
plain-text HTTP (CRLF lines); the compact form is what it sends itself.
"""
import email.utils
import html
import re
import struct
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import zlib

import wml

# ------------------------------------------------------------------ tables
DICTS = [
    [  # 0: content types (accept, content-type)
        'application/*', 'application/java-vm', 'application/octet-stream',
        'application/vnd.rim.', 'application/vnd.rim.cod', 'application/vnd.rim.htmlc',
        'application/vnd.wap.wmlc', 'application/vnd.wap.wmlscriptc',
        'application/x-www-form-urlencoded', 'image/*', 'image/gif', 'image/jpeg',
        'image/png', 'image/vnd.wap.wbmp', 'multipart/*', 'multipart/alternative',
        'multipart/byteranges', 'multipart/form-data', 'multipart/mixed', 'text/*',
        'text/html', 'text/plain', 'text/vnd.sun.j2me.app-descriptor', 'text/vnd.wap.wml',
        'text/vnd.wap.wmlscript', 'text/x-vcalendar', 'text/x-vcard', 'text/xml'],
    [  # 1: header parameter words
        '100-continue', 'attachment', 'basic ', 'bytes', 'chunked', 'close', 'compress',
        'deflate', 'filename', 'gzip', 'identity', 'ISO-8859-1', 'Keep-Alive', 'max-age=',
        'max-stale', 'min-fresh=', 'must-revalidate', 'no-cache', 'no-store',
        'no-transform', 'none', 'only-if-cached', 'private', 'proxy-revalidate', 'public',
        'realm=', 's-maxage=', 'US-ASCII', 'UTF-8'],
    [  # 2: start line, hosts and URLs
        '.asp', '.com:80', '.net:80', '.org:80', '.wml', 'BlackBerry/', 'CONNECT', 'DELETE',
        'GET', 'HEAD', 'HTTP/1.0', 'HTTP/1.1', 'http://', 'http://mobile.', 'http://wap.',
        'http://www.', 'OPTIONS', 'POST', 'PUT', 'TRACE'],
    [  # 3: x-rim push words
        'browser-channel', 'browser-content', 'browser-message', 'cookie', 'etag',
        'server', 'set-cookie', 'via', 'warning'],
]

HEADER_NAMES = [
    'accept', 'accept-charset', 'accept-encoding', 'accept-language', 'accept-ranges',
    'age', 'allow', 'authorization', 'cache-control', 'connection', 'content-disposition',
    'content-encoding', 'content-language', 'content-length', 'content-location',
    'content-md5', 'content-range', 'content-type', 'cookie', 'date', 'etag', 'expect',
    'expires', 'from', 'host', 'if-match', 'if-modified-since', 'if-none-match',
    'if-range', 'if-unmodified-since', 'last-modified', 'location', 'max-forwards',
    'pragma', 'proxy-authenticate', 'proxy-authorization', 'range', 'referer',
    'retry-after', 'server', 'set-cookie', 'te', 'trailer', 'transfer-encoding',
    'upgrade', 'user-agent', 'vary', 'via', 'warning', 'www-authenticate',
    'x-rim-exclude-headers', 'x-rim-push-channel-id', 'x-rim-push-description',
    'x-rim-push-read-icon-url', 'x-rim-push-ribbon-position', 'x-rim-push-title',
    'x-rim-push-type', 'x-rim-push-unread-icon-url']

HEADER_TYPES = bytes.fromhex(
    '04141403140224141414141403022403030424010314010324030103010101240214141414'
    '240124241403140324030303243403033402033434')

T_DATE, T_INT, T_STRING, T_DICT = 1, 2, 3, 4

STATUS_REASONS = {
    100: 'Continue', 101: 'Switching Protocols', 200: 'OK', 201: 'Created',
    202: 'Accepted', 203: 'Non-Authoritative Information', 204: 'No Content',
    205: 'Reset Content', 206: 'Partial Content', 300: 'Multiple Choices',
    301: 'Moved Permanently', 302: 'Found', 303: 'See Other', 304: 'Not Modified',
    305: 'Use Proxy', 306: '(reserved)', 307: 'Temporary Redirect', 400: 'Bad Request',
    401: 'Access Denied', 402: 'Payment required', 403: 'Forbidden', 404: 'Not Found',
    405: 'Method not allowed', 406: 'Not Acceptable',
    407: 'Proxy Authentication Required', 408: 'Request Time-out', 409: 'Conflict',
    410: 'Gone', 411: 'Length Required', 412: 'Precondition Failed',
    413: 'Request Entity Too Large', 414: 'Request-URI Too Large',
    415: 'Unsupported Media Type', 416: 'Requested range not satisfiable',
    417: 'Expectation Failed', 500: 'Internal Server Error', 501: 'Not Implemented',
    502: 'Bad Gateway', 503: 'Service Unavailable', 504: 'Gateway Time-out',
    505: 'HTTP Version not supported'}

IPPP_VERSION = 0x10           # first byte of a datagram and of the compact HTTP stream
MAX_DATAGRAM = 1024           # header included
MAX_DATAGRAMS = 256           # per direction: the handheld cannot follow the sequence
                              # number past one wrap, so a response must fit in 256
MAX_BODY = 200 * 1024         # what the proxy fetches at most
F_ADDR, F_END, F_ABORT = 0x01, 0x04, 0x80
PUSH_PORT = 7874
PROTOCOL_HTTP = 'httpc'


class IpppError(ValueError):
    pass


# ------------------------------------------------------------------ dictionaries
def _first_chars(d):
    s = set()
    for e in d:
        s.add(e[0].lower())
        s.add(e[0].upper())
    return s


_FIRST = [_first_chars(d) for d in DICTS]


def _match_longest(idx, text, pos):
    best = None
    for k, e in enumerate(DICTS[idx]):
        if text.startswith(e.encode(), pos) and (best is None or len(e) > len(DICTS[idx][best])):
            best = k
    return best


def dict_compress(idx, text):
    """Replace dictionary entries in text (str or bytes, ASCII) by their 1-based index:
    at each position whose character can start an entry, the longest entry that is an
    exact (case-sensitive) prefix.  (Any other choice, or none, expands the same.)"""
    if isinstance(text, str):
        text = text.encode('latin-1')
    first = {ord(c) for c in _FIRST[idx]}
    out = bytearray()
    i = 0
    while i < len(text):
        if text[i] in first:
            k = _match_longest(idx, text, i)
            if k is not None:
                out.append(k + 1)
                i += len(DICTS[idx][k])
                continue
        out.append(text[i])
        i += 1
    return bytes(out)


def dict_expand(idx, data):
    """Inverse of dict_compress (data without the terminating 00); a leading 7F is dropped."""
    if data[:1] == b'\x7f':
        data = data[1:]
    d = DICTS[idx]
    out = bytearray()
    for b in data:
        if b < 0x20:
            if not 1 <= b <= len(d):
                raise IpppError('dictionary %d has no entry %d' % (idx, b))
            out += d[b - 1].encode()
        else:
            out.append(b)
    return bytes(out)


def _dict_safe(text):
    """Bytes a dictionary-compressed value may carry: 0x20..0x7E (others would be read as
    dictionary indexes).  Non-ASCII is percent-encoded, controls are dropped."""
    if isinstance(text, str):
        text = text.encode('latin-1', 'replace')
    out = bytearray()
    for b in text:
        if 0x20 <= b < 0x7F:
            out.append(b)
        elif b >= 0x80:
            out += b'%%%02X' % b
    return bytes(out)


# ------------------------------------------------------------------ integers
def encode_int(v):
    if v < 0 or v > 0xFFFFFFFF:
        raise IpppError('integer out of range: %r' % v)
    if v < 0x80:
        return bytes([0x80 + v])
    n = (v.bit_length() + 7) // 8
    return bytes([n]) + v.to_bytes(n, 'big')


def decode_int(data, pos):
    b = data[pos]
    if b >= 0x80:
        return b - 0x80, pos + 1
    if b > 4:
        raise IpppError('bad integer length %d' % b)
    return int.from_bytes(data[pos + 1:pos + 1 + b], 'big'), pos + 1 + b


def format_date(t):
    return email.utils.formatdate(t, usegmt=True)


def parse_date(s):
    try:
        dt = email.utils.parsedate_to_datetime(s)
    except (TypeError, ValueError, IndexError):
        return None
    if dt is None:
        return None
    if dt.tzinfo is None:
        import datetime
        dt = dt.replace(tzinfo=datetime.timezone.utc)
    t = int(dt.timestamp())
    return t if t >= 0 else 0


# ------------------------------------------------------------------ headers
def header_token(name):
    try:
        return HEADER_NAMES.index(name.lower())
    except ValueError:
        return None


def encode_header(name, value):
    """One header record.  Returns b'' for a header the handheld could not read
    (an empty dictionary-typed value)."""
    if isinstance(value, bytes):
        value = value.decode('latin-1')
    i = header_token(name)
    if i is None:
        n = name.encode('latin-1')
        if not n or not all(0x21 <= c < 0x7F and c != 0x3A for c in n):
            raise IpppError('bad header name %r' % name)
        v = value.encode('latin-1', 'replace')
        v = v.replace(b'\0', b'')
        if v and not 0x20 <= v[0] < 0x7F:
            v = b' ' + v              # a first byte outside 20..7E would be read as an integer
        return n + b'\0' + v + b'\0'
    value = value.lstrip(' \t')
    t = HEADER_TYPES[i]
    kind = t & 0x0F
    tok = bytes([0x80 + i])
    if kind == T_DATE:
        d = parse_date(value)
        if d is not None and d < 0x80000000:
            return tok + encode_int(d)
    elif kind == T_INT:
        if value.isdigit() and int(value) < 0x80000000:     # the handheld's integers are signed
            return tok + encode_int(int(value))
        if value == '':
            return tok + encode_int(0)
    elif kind == T_DICT:
        v = _dict_safe(value)
        if not v:
            return b''
        return tok + dict_compress(t >> 4, v) + b'\0'
    v = value.encode('latin-1', 'replace').replace(b'\0', b'')
    if v and not 0x20 <= v[0] < 0x7F:
        v = b'\x7f' + v
    return tok + v + b'\0'


def _cstring(data, pos):
    end = data.find(b'\0', pos)
    if end < 0:
        raise IpppError('unterminated string')
    return data[pos:end], end + 1


def decode_header(data, pos):
    """Decode the header record at pos -> (name, value, new pos); name None at the 00
    that ends the headers."""
    b = data[pos]
    if b == 0:
        return None, None, pos + 1
    if 0x80 <= b < 0x80 + len(HEADER_NAMES):
        i = b - 0x80
        name, t = HEADER_NAMES[i], HEADER_TYPES[i]
        pos += 1
        kind = t & 0x0F
        v0 = data[pos]
        if kind == T_DICT:
            raw, pos = _cstring(data, pos)
            return name, dict_expand(t >> 4, raw).decode('latin-1'), pos
        if 0x20 <= v0 < 0x80:
            raw, pos = _cstring(data, pos)
            if raw[:1] == b'\x7f':
                raw = raw[1:]
            return name, raw.decode('latin-1'), pos
        if v0 == 0:
            return name, '0' if kind in (T_INT, T_DATE) else '', pos + 1
        n, pos = decode_int(data, pos)
        if kind == T_DATE:
            return name, format_date(n), pos
        return name, str(n), pos
    if 0x20 <= b < 0x80:
        n, pos = _cstring(data, pos)
        v0 = data[pos]
        if v0 == 0:
            return n.decode('latin-1'), '', pos + 1
        if 0x20 <= v0 < 0x80:
            v, pos = _cstring(data, pos)
            return n.decode('latin-1'), v.decode('latin-1'), pos
        n2, pos = decode_int(data, pos)
        return n.decode('latin-1'), str(n2), pos
    raise IpppError('bad header byte %#x' % b)


# ------------------------------------------------------------------ messages
class Message:
    """A compact HTTP message.  Requests have method/path, responses status/reason."""

    def __init__(self, method=None, path=None, status=None, reason=None, headers=None,
                 body=b'', version=0x11):
        self.method, self.path, self.status, self.reason = method, path, status, reason
        self.headers = list(headers or [])
        self.body = body
        self.version = version

    @property
    def is_response(self):
        return self.status is not None

    def header(self, name, default=None):
        for n, v in self.headers:
            if n.lower() == name.lower():
                return v
        return default

    def __repr__(self):
        if self.is_response:
            return '<Response %d %r %r body=%d>' % (self.status, self.reason, self.headers, len(self.body))
        return '<Request %s %s %r body=%d>' % (self.method, self.path, self.headers, len(self.body))


def _version_text(v):
    return 'HTTP/1.%d' % (v & 0x0F)


def encode_message(msg, body=True):
    out = bytearray([IPPP_VERSION])
    if msg.is_response:
        line = '%s %d' % (_version_text(msg.version), msg.status)
        reason = _dict_safe(msg.reason or b'').decode()
        if reason and reason != STATUS_REASONS.get(msg.status):
            line += ' ' + reason
    else:
        line = '%s %s %s' % (msg.method, msg.path, _version_text(msg.version))
    out += dict_compress(2, _dict_safe(line)) + b'\0'
    for n, v in msg.headers:
        out += encode_header(n, v)
    out += b'\0'
    if body:
        out += msg.body
    return bytes(out)


def decode_message(data, need_body=None):
    """Decode a compact HTTP stream.  Returns (Message, consumed) where consumed is
    where the body starts; the body is everything after that (msg.body).
    Raises IpppError (or IndexError for truncated data)."""
    if not data or data[0] != IPPP_VERSION:
        raise IpppError('not compact HTTP (first byte %r)' % data[:1])
    raw, pos = _cstring(data, 1)
    line = dict_expand(2, raw).decode('latin-1')
    headers = []
    while True:
        n, v, pos = decode_header(data, pos)
        if n is None:
            break
        headers.append((n, v))
    if line.upper().startswith('HTTP/1.'):
        version = 0x10 + (ord(line[7]) - 0x30)
        rest = line[9:].lstrip(' \t')
        m = re.match(r'(\d*)[ \t]*(.*)', rest)
        status = int(m.group(1) or 0)
        reason = m.group(2) or STATUS_REASONS.get(status, '')
        msg = Message(status=status, reason=reason, headers=headers, version=version)
    else:
        parts = line.split(' ')
        if len(parts) < 3:
            raise IpppError('bad request line %r' % line)
        method, path, ver = parts[0], ' '.join(parts[1:-1]), parts[-1]
        version = 0x10 + (ord(ver[7]) - 0x30) if ver.upper().startswith('HTTP/1.') and len(ver) > 7 else 0x11
        msg = Message(method=method, path=path, headers=headers, version=version)
    msg.body = data[pos:]
    return msg, pos


def request_complete(data):
    """True when data (the concatenated uplink payloads) holds a whole request:
    the headers and Content-Length bytes of body (the handheld always sends
    Content-Length)."""
    try:
        msg, pos = decode_message(data)
    except (IpppError, IndexError):
        return False
    cl = msg.header('content-length')
    n = int(cl) if cl and cl.isdigit() else 0
    return len(data) - pos >= n


# ------------------------------------------------------------------ datagrams
def _str(s):
    b = s.encode('latin-1') if isinstance(s, str) else s
    u = b.decode('latin-1').encode('utf-8')
    if len(u) > 0xFFFF:
        raise IpppError('address string too long')
    return struct.pack('>H', len(u)) + u


def _unstr(data, pos):
    n = (data[pos] << 8) | data[pos + 1]
    raw = data[pos + 2:pos + 2 + n]
    if len(raw) != n:
        raise IpppError('truncated address string')
    return raw.decode('utf-8', 'replace').encode('latin-1', 'replace').decode('latin-1'), pos + 2 + n


class Datagram:
    def __init__(self, conn_id, seq, flags, payload=b'', protocol=None, host=None, port=None):
        self.conn_id, self.seq, self.flags, self.payload = conn_id, seq, flags, payload
        self.protocol, self.host, self.port = protocol, host, port

    def __repr__(self):
        a = ' %s %s:%s' % (self.protocol, self.host, self.port) if self.flags & F_ADDR else ''
        return '<Datagram conn=%d seq=%d flags=%02x%s payload=%d>' % (
            self.conn_id, self.seq, self.flags, a, len(self.payload))

    def header(self):
        h = struct.pack('>BiBB', IPPP_VERSION, self.conn_id, self.seq & 0xFF, self.flags) + b'\0' * 4
        if self.flags & F_ADDR:
            h += _str(self.protocol or PROTOCOL_HTTP) + b'\x06\x10' + _str(self.host or '') + \
                struct.pack('>H', self.port or 0)
        return h

    def encode(self):
        return self.header() + self.payload


def decode_datagram(data):
    if len(data) < 11 or data[0] != IPPP_VERSION:
        raise IpppError('not an IPPP datagram')
    _, conn, seq, flags = struct.unpack_from('>BiBB', data, 0)
    pos = 11
    proto = host = port = None
    if flags & F_ADDR:
        proto, pos = _unstr(data, pos)
        if data[pos:pos + 2] != b'\x06\x10':
            raise IpppError('bad address header %r' % data[pos:pos + 2])
        host, pos = _unstr(data, pos + 2)
        port = struct.unpack_from('>H', data, pos)[0]
        pos += 2
    return Datagram(conn, seq, flags, data[pos:], proto, host, port)


def split_payload(conn_id, payload, first_seq=0, end=True, address=None):
    """Cut a payload stream into downlink datagrams of at most MAX_DATAGRAM bytes.
    address = (protocol, host, port) puts an address header on the first datagram
    (push only).  The last datagram gets F_END if end."""
    out = []
    seq, pos = first_seq, 0
    while True:
        if len(out) >= MAX_DATAGRAMS:
            raise IpppError('payload needs more than %d datagrams' % MAX_DATAGRAMS)
        flags = F_ADDR if (address and seq == first_seq) else 0
        d = Datagram(conn_id, seq, flags, b'', *(address if flags else (None, None, None)))
        room = MAX_DATAGRAM - len(d.header())
        d.payload = payload[pos:pos + room]
        pos += len(d.payload)
        if pos >= len(payload):
            if end:
                d.flags |= F_END
            out.append(d)
            return out
        out.append(d)
        seq = (seq + 1) & 0xFF


def abort_datagram(conn_id, seq, text=None):
    return Datagram(conn_id, seq, F_ABORT, (b'\x7f' + text.encode('latin-1')) if text else b'')


def push_datagrams(conn_id, msg, host='', protocol=PROTOCOL_HTTP, port=PUSH_PORT):
    """Datagrams that push msg (a request, e.g. POST with X-Rim-Push-Type) to the
    browser's listener.  conn_id must be negative."""
    if conn_id >= 0:
        raise IpppError('push connection ids are negative')
    if msg.header('content-length') is None:
        msg.headers.append(('Content-Length', str(len(msg.body))))
    return split_payload(conn_id, encode_message(msg), address=(protocol, host, port))


# ------------------------------------------------------------------ connection state
class Connection:
    """Gateway side of one handheld-opened connection (key: handheld + conn_id)."""

    def __init__(self, conn_id):
        self.conn_id = conn_id
        self.rx = {}            # seq -> payload, uplink
        self.next_rx = 0
        self.stream = bytearray()
        self.host = self.port = self.protocol = None
        self.closed = False     # handheld sent F_END
        self.aborted = False
        self.answered = False
        self.tx_seq = 0

    def feed(self, dg):
        """Add an uplink datagram.  Returns 'request' when a whole request is in,
        'closed' when the handheld closed it, 'push' for data on a connection the
        gateway opened (negative id: not a request), None otherwise."""
        if dg.conn_id < 0:
            return 'push'
        if dg.flags & F_ABORT:
            self.aborted = True
            return 'closed'
        if dg.seq in self.rx or ((dg.seq - self.next_rx) & 0xFF) >= 0x80:
            return None         # duplicate (the handheld numbers each datagram once)
        self.rx[dg.seq] = dg
        while self.next_rx in self.rx:
            d = self.rx.pop(self.next_rx)
            if d.flags & F_ADDR:
                self.protocol, self.host, self.port = d.protocol, d.host, d.port
            self.stream += d.payload
            if d.flags & F_END:
                self.closed = True
            self.next_rx = (self.next_rx + 1) & 0xFF
        if self.closed and not self.answered:
            return 'closed'
        if not self.answered and request_complete(bytes(self.stream)):
            return 'request'
        return None

    def request(self):
        msg = decode_message(bytes(self.stream))[0]
        msg.protocol = self.protocol    # "httpc", or "https" for an https:// URL
        return msg

    def response_datagrams(self, msg_or_payload):
        payload = msg_or_payload if isinstance(msg_or_payload, (bytes, bytearray)) else encode_message(msg_or_payload)
        dgs = split_payload(self.conn_id, bytes(payload), first_seq=self.tx_seq)
        self.tx_seq = (dgs[-1].seq + 1) & 0xFF
        self.answered = True
        return dgs


# ------------------------------------------------------------------ minimal proxy
ACCEPTED = ('application/vnd.wap.wmlc', 'text/plain', 'image/vnd.wap.wbmp')


def html_to_text(raw, charset='latin-1'):
    s = raw.decode(charset or 'latin-1', 'replace')
    s = re.sub(r'(?is)<(script|style|head)\b.*?</\1\s*>', ' ', s)
    s = re.sub(r'(?i)<\s*(br|/p|p|/div|/h\d|/li|/tr|hr)\b[^>]*>', '\n', s)
    s = re.sub(r'(?s)<[^>]*>', '', s)
    s = html.unescape(s)
    s = re.sub(r'[ \t\r\f\v]+', ' ', s)
    s = re.sub(r' *\n[ \n]*', '\n', s).strip()
    return s


def _to_device_text(s):
    return s.encode('latin-1', 'replace')


TEXT_AS_WML = True           # plain text files as a WML card too (title = file name)
MORE_HOST = 'more.bramble'  # "More" links of a split page: http://more.bramble/<id>/<n>?<url>
_PAGES = {}                 # id -> (time, Doc, pages), the split pages of recent answers
_PAGES_MAX = 64
_PAGES_LOCK = threading.Lock()


def wants_wml(req):
    """The 2.5 browser always asks for WMLC; a request that names other types only
    gets text."""
    if req is None:
        return False
    acc = req.header('accept')
    return acc is None or 'application/vnd.wap.wmlc' in acc.lower()


def request_url(req, host=None, port=None):
    h = req.header('host') or (('%s:%d' % (host, port)) if host else None)
    if not h:
        return None
    # an https:// URL comes as protocol "https" in the address header (the request
    # itself is the same compact HTTP, in clear to the gateway)
    scheme = 'https' if getattr(req, 'protocol', None) == 'https' or h.endswith(':443') else 'http'
    if h.endswith(':443') and scheme == 'https' or h.endswith(':80') and scheme == 'http':
        h = h.rsplit(':', 1)[0]
    return scheme + '://' + h + (req.path if req.path.startswith('/') else '/' + req.path)


def _get(url, req, timeout=20, opener=None, method=None, data=None):
    """urllib fetch with the handheld's headers -> (status, reason, headers, body, final
    URL), or an error Message."""
    fwd = {}
    for n, v in req.headers:
        ln = n.lower()
        if ln in ('host', 'content-length', 'x-rim-exclude-headers', 'connection', 'accept'):
            continue
        fwd[n] = v
    r = urllib.request.Request(url, data=data, headers=fwd, method=method or 'GET')
    opener = opener or urllib.request.build_opener()
    try:
        resp = opener.open(r, timeout=timeout)
        return resp.status, resp.reason, resp.headers, resp.read(MAX_BODY), resp.geturl() or url
    except urllib.error.HTTPError as e:
        return e.code, e.reason, e.headers, e.read(MAX_BODY), url
    except (urllib.error.URLError, OSError) as e:
        return error_response(502, 'Cannot fetch %s: %s' % (url, getattr(e, 'reason', e)), req=req)


def fetch(req, host=None, port=None, timeout=20, opener=None):
    """Fetch a decoded request with urllib and return the response Message
    (body converted to something the 2.5 browser shows)."""
    url = request_url(req, host, port)
    if not url:
        return error_response(400, 'No host', req=req)
    if urllib.parse.urlsplit(url).hostname == MORE_HOST:
        return more_page(req, url, timeout, opener)
    got = _get(url, req, timeout, opener, req.method, req.body if req.method == 'POST' else None)
    if isinstance(got, Message):
        return got
    status, reason, hdrs, body, final = got
    resp = convert_response(status, reason, hdrs, body, req, url=final)
    if final != url and resp.header('content-location') is None:
        resp.headers.append(('Content-Location', final))     # redirect followed here
    return resp


def _doc(ctype, hdrs, body, url):
    """A page the browser gets as WML -> wml.Doc; None for other content."""
    charset = hdrs.get_content_charset() if hasattr(hdrs, 'get_content_charset') else None
    if ctype in ('text/html', 'application/xhtml+xml'):
        return wml.html_doc(body, url or 'http://localhost/', charset)
    if ctype.startswith('text/') and ctype != 'text/plain' or ctype == 'text/plain' and TEXT_AS_WML:
        return wml.text_doc(body.decode(charset or 'latin-1', 'replace'), url)
    return None


def convert_response(status, reason, hdrs, body, req=None, url=None):
    ctype = (hdrs.get('Content-Type') or 'application/octet-stream').split(';')[0].strip().lower()
    charset = hdrs.get_content_charset() if hasattr(hdrs, 'get_content_charset') else None
    if req is not None and req.method == 'HEAD':
        body = b''
    doc = _doc(ctype, hdrs, body, url) if wants_wml(req) and body else None
    if status >= 400 and wants_wml(req) and ctype != wml.CONTENT_TYPE:
        # an error page of the web server: a small card with the status, and its first lines
        text = ''
        if ctype in ('text/html', 'application/xhtml+xml'):
            d = wml.html_doc(body, url or 'http://localhost/', charset)
            text = wml.doc_text(d) or d.title
        elif ctype.startswith('text/'):
            text = body.decode(charset or 'latin-1', 'replace')
        text = '\n'.join(text.strip().split('\n')[:6])[:300]
        body = wml.error_deck(status, reason or STATUS_REASONS.get(status, ''), (text + '\n\n' if text else '') + (url or ''))
        out_type = wml.CONTENT_TYPE
    elif doc is not None:
        body, out_type = wml_pages(doc, url), wml.CONTENT_TYPE
    elif ctype in ACCEPTED:
        out_type = ctype
    elif ctype in ('text/html', 'application/xhtml+xml'):
        body, out_type = _to_device_text(html_to_text(body, charset)), 'text/plain'
    elif ctype.startswith('text/'):
        body, out_type = _to_device_text(body.decode(charset or 'latin-1', 'replace')), 'text/plain'
    elif wants_wml(req):
        body = wml.message_deck(wml.url_title(url), '[%s, %d bytes, not shown]' % (ctype, len(body)))
        out_type = wml.CONTENT_TYPE
    else:
        body = _to_device_text('[%s, %d bytes, not shown]' % (ctype, len(body)))
        out_type = 'text/plain'
    headers = [('Content-Type', out_type), ('Content-Length', str(len(body)))]
    for n in ('Date', 'Last-Modified', 'Expires', 'Location', 'Cache-Control', 'Content-Location'):
        v = hdrs.get(n)
        if v:
            headers.append((n, v))
    return Message(status=status, reason=reason, headers=headers, body=body)


def wml_pages(doc, url, n=0, key=None):
    """Doc -> the WMLC deck of its page n; a longer document is kept for its More links."""
    pages = wml.paginate(doc)
    if len(pages) > 1:
        key = key or '%08x' % (zlib.crc32(('%s %f' % (url, time.time())).encode()) & 0xFFFFFFFF)
        with _PAGES_LOCK:
            _PAGES[key] = (time.time(), doc, pages)
            while len(_PAGES) > _PAGES_MAX:
                del _PAGES[min(_PAGES, key=lambda k: _PAGES[k][0])]
    if not 0 <= n < len(pages):
        return None

    def more(k):
        return 'http://%s/%s/%d?%s' % (MORE_HOST, key, k, url or '')
    return wml.page_deck(doc, pages, n, more)


def more_page(req, url, timeout=20, opener=None):
    """http://more.bramble/<id>/<n>?<url>: page n of a split answer, from the kept pages
    or, when they are gone, from the URL fetched again."""
    u = urllib.parse.urlsplit(url)
    parts = u.path.strip('/').split('/')
    orig = u.query
    try:
        key, n = parts[0], int(parts[1])
    except (IndexError, ValueError):
        return error_response(404, 'No such page.', req=req)
    with _PAGES_LOCK:
        kept = _PAGES.get(key)
    if kept is not None:
        body = wml_pages(kept[1], orig, n, key)      # also marks them as used now
    else:
        if not orig.startswith(('http://', 'https://')):
            return error_response(404, 'This page is gone; load it again.', req=req)
        got = _get(orig, req, timeout, opener)
        if isinstance(got, Message):
            return got
        status, reason, hdrs, raw, final = got
        ctype = (hdrs.get('Content-Type') or '').split(';')[0].strip().lower()
        doc = _doc(ctype, hdrs, raw, final) if status == 200 else None
        if doc is None:
            return convert_response(status, reason, hdrs, raw, req, url=final)
        body = wml_pages(doc, orig, n, key)
    if body is None:
        return error_response(404, 'No such page.', req=req)
    return Message(status=200, headers=[('Content-Type', wml.CONTENT_TYPE),
                                        ('Content-Length', str(len(body)))], body=body)


def error_response(status, text, req=None, reason=None):
    """An error answer: a small WML card (status as the title, the text below) for the
    browser, plain text for anything that does not take WMLC."""
    if req is None or wants_wml(req):
        body, ctype = wml.error_deck(status, reason or STATUS_REASONS.get(status, ''), text), wml.CONTENT_TYPE
    else:
        body, ctype = text.encode('latin-1', 'replace'), 'text/plain'
    return Message(status=status, reason=reason, headers=[('Content-Type', ctype),
                                                          ('Content-Length', str(len(body)))], body=body)


def proxy(datagrams, timeout=20):
    """Request datagrams (bytes, in any order) -> response datagram bytes."""
    conn = None
    state = None
    for raw in datagrams:
        dg = decode_datagram(raw)
        if conn is None:
            conn = Connection(dg.conn_id)
        state = conn.feed(dg)
    if state != 'request':
        raise IpppError('no complete request (%s)' % state)   # 'push': uplink on a gateway-opened id
    req = conn.request()
    resp = fetch(req, conn.host, conn.port, timeout=timeout)
    return [d.encode() for d in conn.response_datagrams(resp)]


# ------------------------------------------------------------------ self-test
# Reference encodings (request and datagrams as the handheld sends them, responses as
# the handheld reads them).
VEC_REQUEST = bytes.fromhex(
    '1009202f696e6465782e68746d6c200c0080072c201600ad06322e3520283935372900b2052c20'
    '062c20082c2009008d80987777772e6578616d706c65020000')
VEC_RESPONSE = bytes.fromhex(
    '100c20323030009116008d8c93046b226120a77800582d466f6f00626172008812009f10657861'
    '6d706c652e636f6d2f61050000')
VEC_RESPONSE_404 = bytes.fromhex('100c2034303420476f6e652066697368696e670000')
VEC_DGRAM = bytes.fromhex(
    '1000000005000100000000000568747470630610000f7777772e6578616d706c652e636f6d0050414243')
VEC_DGRAM_CLOSE = bytes.fromhex(
    '1000000005000500000000000568747470630610000f7777772e6578616d706c652e636f6d0050414243')
VEC_DGRAM_NOADDR = bytes.fromhex('10fffffff9000000000000')
# the first datagram of a request for https://127.0.0.1:8097/... (a 2.5 handheld)
VEC_DGRAM_HTTPS = '10000000030001000000000005687474707306100009313237' '2e302e302e311fa1'


def selftest():
    ok = 0
    # request built by the handheld
    m, pos = decode_message(VEC_REQUEST)
    assert (m.method, m.path, m.version) == ('GET', '/index.html', 0x11), m
    assert m.headers == [('accept', 'application/vnd.wap.wmlc, text/plain'),
                         ('user-agent', 'BlackBerry/2.5 (957)'),
                         ('x-rim-exclude-headers', 'etag, server, via, warning'),
                         ('content-length', '0'), ('host', 'www.example.com:80')], m.headers
    assert pos == len(VEC_REQUEST) and request_complete(VEC_REQUEST)
    m2 = Message(method='GET', path='/index.html', headers=[
        ('accept', 'application/vnd.wap.wmlc, text/plain'), ('user-agent', 'BlackBerry/2.5 (957)'),
        ('x-rim-exclude-headers', 'etag, server, via, warning'), ('Content-Length', '0'),
        ('Host', 'www.example.com:80')])
    assert encode_message(m2) == VEC_REQUEST, encode_message(m2).hex()
    ok += 3
    # response serialised by the handheld's encoder
    m, pos = decode_message(VEC_RESPONSE + b'hello world\n')
    assert (m.status, m.reason) == (200, 'OK') and m.body == b'hello world\n'
    assert m.headers == [('content-type', 'text/plain'), ('content-length', '12'),
                         ('date', 'Wed, 16 Dec 2026 10:00:00 GMT'), ('server', 'x'),
                         ('X-Foo', 'bar'), ('cache-control', 'no-cache'),
                         ('location', 'http://www.example.com/a.wml')], m.headers
    r = Message(status=200, headers=[('Content-Type', 'text/plain'), ('Content-Length', '12'),
                                     ('Date', 'Wed, 16 Dec 2026 10:00:00 GMT'), ('Server', 'x'),
                                     ('X-Foo', 'bar'), ('Cache-Control', 'no-cache'),
                                     ('Location', 'http://www.example.com/a.wml')])
    assert encode_message(r, body=False) == VEC_RESPONSE, encode_message(r).hex()
    m, _ = decode_message(VEC_RESPONSE_404)
    assert (m.status, m.reason, m.headers) == (404, 'Gone fishing', [])
    assert encode_message(Message(status=404, reason='Gone fishing'), body=False) == VEC_RESPONSE_404
    ok += 4
    # datagrams built by the handheld
    d = decode_datagram(VEC_DGRAM)
    assert (d.conn_id, d.seq, d.flags, d.protocol, d.host, d.port, d.payload) == \
        (5, 0, 1, 'httpc', 'www.example.com', 80, b'ABC'), d
    assert Datagram(5, 0, 1, b'ABC', 'httpc', 'www.example.com', 80).encode() == VEC_DGRAM
    assert decode_datagram(VEC_DGRAM_CLOSE).flags == 5
    d = decode_datagram(VEC_DGRAM_NOADDR)
    assert (d.conn_id, d.flags, d.payload) == (-7, 0, b'')
    ok += 4
    # integers, dates, splitting
    for v in (0, 1, 127, 128, 255, 256, 65535, 1 << 24, 0xFFFFFFFF):
        assert decode_int(encode_int(v), 0) == (v, len(encode_int(v)))
    big = bytes(range(256)) * 9
    dgs = split_payload(3, big)
    assert all(len(x.encode()) <= MAX_DATAGRAM for x in dgs)
    assert [x.flags for x in dgs] == [0] * (len(dgs) - 1) + [F_END]
    assert b''.join(x.payload for x in dgs) == big and [x.seq for x in dgs] == list(range(len(dgs)))
    p = push_datagrams(-2, Message(method='POST', path='/', headers=[('X-Rim-Push-Type', 'Browser-Message')]))
    assert p[0].flags == F_ADDR | F_END and p[0].port == PUSH_PORT
    ok += 3
    # connection: two-datagram request in reverse order, duplicate ignored
    body = b'x' * 1500
    req = Message(method='POST', path='/f', headers=[('Content-Length', str(len(body))), ('Host', 'h:80')], body=body)
    s = encode_message(req)
    d0 = Datagram(9, 0, F_ADDR, s[:900], 'httpc', 'h', 80)
    d1 = Datagram(9, 1, 0, s[900:])
    c = Connection(9)
    assert c.feed(decode_datagram(d1.encode())) is None
    assert c.feed(decode_datagram(d0.encode())) == 'request'
    assert c.request().body == body
    # an https link: protocol "https" in the address header (as the handheld sent it)
    c = Connection(3)
    c.feed(decode_datagram(bytes.fromhex(VEC_DGRAM_HTTPS)))
    assert (c.protocol, c.host, c.port) == ('https', '127.0.0.1', 8097)
    c.feed(Datagram(3, 1, 0, encode_message(Message(method='GET', path='/sub/page2.html', headers=[
        ('Content-Length', '0'), ('Host', '127.0.0.1:8097')]))))
    assert request_url(c.request()) == 'https://127.0.0.1:8097/sub/page2.html'
    assert request_url(Message(method='GET', path='/', headers=[('host', 'h:443')])) == 'https://h/'
    assert request_url(Message(method='GET', path='/a', headers=[('host', 'h:80')])) == 'http://h/a'
    ok += 1
    # answers: HTML -> WMLC for the browser, text for others; split pages; errors
    import email.message
    hd = email.message.Message()
    hd['Content-Type'] = 'text/html; charset=utf-8'
    page = ('<title>T</title><p>caf\u00e9 <a href="b.html">B</a></p>' + '<p>%s</p>' % ('w ' * 3000)).encode()
    br = Message(method='GET', path='/a/i.html', headers=[('accept', 'application/vnd.wap.wmlc, text/plain'),
                                                         ('host', 'h:8099')])
    r = convert_response(200, 'OK', hd, page, br, url='http://h:8099/a/i.html')
    assert r.header('content-type') == wml.CONTENT_TYPE
    x = wml.decode(r.body)
    assert 'title="T (1/' in x and 'caf\u00e9' in x and '<a href="http://h:8099/a/b.html">B</a>' in x, x
    more = re.search(r'href="(http://%s/[^"]*)">More' % MORE_HOST, x).group(1)
    assert more.endswith('?http://h:8099/a/i.html')
    u = urllib.parse.urlsplit(more)
    r2 = fetch(Message(method='GET', path=u.path + '?' + u.query,
                       headers=[('host', MORE_HOST + ':80')]))
    assert 'title="T (2/' in wml.decode(r2.body)
    tr = Message(method='GET', path='/', headers=[('accept', 'text/plain'), ('host', 'h:80')])
    r = convert_response(200, 'OK', hd, page, tr)
    assert r.header('content-type') == 'text/plain' and r.body.startswith(b'T\ncaf\xe9 B')
    e = error_response(404, 'No such page', br)
    assert wml.decode(e.body) == '<wml><card id="c" title="404 Not Found"><p>No such page</p></card></wml>'
    assert error_response(404, 'x', tr).body == b'x'
    r = convert_response(404, 'File not found', hd, b'<title>Oops</title><h1>Not here</h1><p>Gone.</p>', br,
                         url='http://h:8099/x')
    x = wml.decode(r.body)
    assert r.status == 404 and x == ('<wml><card id="c" title="404 File not found"><p>Not here<br/>'
                                     'Gone.</p><p>http://h:8099/x</p></card></wml>'), x
    hd2 = email.message.Message()
    hd2['Content-Type'] = 'image/png'
    x = wml.decode(convert_response(500, '', hd2, b'\x89PNG', br, url='http://h/i').body)
    assert 'title="500 Internal Server Error"' in x and '<p>http://h/i</p>' in x, x
    ok += 1
    return ok


if __name__ == '__main__':
    n = selftest()
    print('ippp selftest: %d groups ok' % n)
    if len(sys.argv) > 1 and sys.argv[1] == 'dump':
        for h in sys.argv[2:]:
            b = bytes.fromhex(h)
            d = decode_datagram(b)
            print(d)
            try:
                print(decode_message(d.payload)[0])
            except Exception as e:
                print('payload:', e)
