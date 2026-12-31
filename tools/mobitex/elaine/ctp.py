"""CTP, the Palm.Net proxy protocol (docs/mobitex/10-ctp.md, 11-cml-clipper.md; the SDK's CTP.h):
requests decoded into records, responses built from them. Bit fields: F(n) n bits, U a UIntV, ALIGN
to the next byte (bitstream.py). Every request starts with the RMP header (rmp.py)."""
import dataclasses
from dataclasses import dataclass, field
from typing import List, NamedTuple, Optional, Tuple

import mailtext
from bitstream import BitReader, BitWriter, EndOfData

VERSION = 0
CMD_URL, CMD_MAIL, CMD_ECHO, CMD_MSGGEN, CMD_DISCARD = 0, 1, 2, 3, 4
TEST_COMMANDS = (CMD_ECHO, CMD_MSGGEN, CMD_DISCARD)

RESULT_OK = 0
ERR_PROXY = 3                 # ctpErrProxy
ERR_SERVER = 4                # ctpErrServer
ERR_MSG_PROXY = 7             # ctpErrMsgProxy: a mail error, its text CML-coded
WARN_TRUNCATED = 0x8000       # ctpWarnTruncated

# extensions: an id of 128 or more has a length byte and that many bytes
EXT_LONG = 128
EXT_INC_HTTP_RESPONSE = 1     # ctpExtIncHTTPResponse
EXT_CONTENT_TYPE = 128
EXT_CONTENT_ENCODING = 129
EXT_UNCOMPRESS_SIZE = 130     # ctpExtUncompressSize: the content's size before compression, 32 bits
EXT_UNTRUNCATED_SIZE = 131
EXT_PASSWORD_MD5 = 0x82
EXT_USER_NAME = 0x83
EXT_SERVER_FLAGS = 0x84
SERVER_FLAG_VERBOSE = 4       # iMessenger asks for a text with each mail error
EXT_CONVERT_TO = 0x85         # ctpExtConvertTo
CONV_CML, CONV_CML8, CONV_NONE_LZ77, CONV_NONE = 0, 1, 2, 3   # ctpConvXXX (2 as in SDK 4.0)
CONV_BEST = 4                 # ctpConvBest: the proxy chooses (Palm OS 4.1 web clipping)
# Response: the conversion the page was made with (ctpExtCompressedWith). Palm OS 4.1 needs it after
# CONV_BEST; Palm OS 3.2 and 3.5 cannot skip it, so it goes only to a request that asked CONV_BEST.
EXT_COMPRESSED_WITH = 0x85
CONV_LZ77_PRIMER1 = 5         # ctpConvLZ77Primer1: 8-bit CML in LZ77 with the Primer1 dictionary (OS 4.1)
# Request: the compressions the client takes (ctpExtCompressSupported), a bit mask
EXT_COMPRESS_SUPPORTED = 0x87
COMPRESS_LZ77_PRIMER1 = 0x04
CONTENT_TYPE_MAX = 31         # bytes of a content type sent

URL_SCHEMES = {0: 'http://', 1: 'https://', 2: 'ftp://'}
SCHEME_OTHER = 7              # the URL is written with its scheme
URL_CODES = {2: '.com', 3: 'www.', 4: '/', 5: '.'}   # 5-bit URL coding: 0 end, 1 an 8-bit character
URL_CODE_CHAR = 1
URL_LETTER_OFFSET = 0x5B
SCHEME_BITS = 3
TIMESLOT_BITS = 7

# mail commands in a request, and the records of a mail response (2 bits each)
MAIL_CMD_SEND = 1
MAIL_CMD_GET_MORE = 2
MAIL_NEW, MAIL_UPDATE, MAIL_ACK = 1, 2, 3
MAIL_NEW_CURSOR_FORM = 3      # the form of a new message's header that carries a cursor
ACK_SEND, ACK_GET_MORE = 1, 2
SIZE_ROUNDS = 6               # a response size settles within this many builds (5 UIntV forms)


@dataclass
class UrlBody:
    max_kb: int               # the largest response the client takes, in KB less 1
    part: int                 # the part of a truncated response asked for
    one: int
    width: int
    url: str
    extensions: Optional[List[Tuple[int, bytes]]] = None
    checkmail: Optional[Tuple[int, int]] = None
    post: Optional[bytes] = None


class GetMore(NamedTuple):
    """Retrieve More: the rest of a mail the Palm holds a part of"""
    id_word: int
    id_long: int
    choice: int               # 0 the next part, 1 all that is left, else that many characters
    cursor: int               # characters the Palm has
    server_data: bytes        # what the last part's 'z' field carried, as CML text


@dataclass
class MailBody:
    m1: int
    m2: int
    m3: int
    timeslot: int
    msgid_word: int           # how the last reply ended (docs/mobitex/10-ctp.md 9.3)
    msgid_long: int
    date: Optional[int] = None
    sends: List[bytes] = field(default_factory=list)          # outgoing mails, as CML text
    get_more: List[GetMore] = field(default_factory=list)
    other_commands: List[int] = field(default_factory=list)   # command types not served
    user: Optional[str] = None
    pw_md5: Optional[str] = None
    server_flags: Optional[int] = None
    extensions: List[Tuple[int, str]] = field(default_factory=list)


@dataclass
class TestBody:
    data_size: int            # MsgGen: the size asked for
    data: Optional[bytes] = None


@dataclass
class Request:
    rmp_last: int
    rmp_seq: int
    version: int
    cmd: int
    field3: int
    encrypted: int
    key_index: Optional[int] = None
    sealed: Optional[bytes] = None   # the encrypted rest (palmsec.py)
    url: Optional[UrlBody] = None
    mail: Optional[MailBody] = None
    test: Optional[TestBody] = None

    def describe(self):
        """Every field received, as 'name=value' words"""
        words = []
        for name, value in vars(self).items():
            if value is None:
                continue
            if dataclasses.is_dataclass(value):
                words += ['%s=%s' % item for item in vars(value).items() if item[1] is not None]
            else:
                words.append('%s=%s' % (name, value))
        return ' '.join(words)


def _extension_value(reader, ext_id):
    return bytes(reader.bits(8) for _ in range(reader.bits(8))) if ext_id >= EXT_LONG else b''


def _extensions(reader):
    """F(1), then extensions F(8) id [F(8) length, the bytes] ... up to id 0"""
    while True:
        ext_id = reader.bits(8)
        if ext_id == 0:
            return
        yield ext_id, _extension_value(reader, ext_id)


def _url(reader):
    url = URL_SCHEMES.get(reader.bits(SCHEME_BITS), '')
    if reader.bit():
        while True:
            code = reader.bits(5)
            if code == 0:
                return url
            if code == URL_CODE_CHAR:
                url += chr(reader.bits(8))
            else:
                url += URL_CODES.get(code, chr(URL_LETTER_OFFSET + code))
    while True:
        c = reader.bits(8)
        if c == 0:
            return url
        url += chr(c)


def decode_url_body(reader):
    """A URL request after the CTP head, in the clear or decrypted (docs/mobitex/10-ctp.md 3.3).
    The fields after the URL are optional: what the request does not carry stays None."""
    body = UrlBody(reader.uintv(), reader.uintv(), reader.uintv(), reader.uintv(), '')
    reader.bit()
    body.url = _url(reader)
    try:
        if reader.bit():
            body.extensions = list(_extensions(reader))
        body.checkmail = (reader.uintv(), reader.uintv())
        if reader.bit():
            body.post = reader.byte_string(reader.uintv())
    except EndOfData:
        pass
    return body


def _skip_bytes(reader):
    """U length, then (only when not 0) ALIGN and that many bytes"""
    count = reader.uintv()
    return reader.byte_string(count) if count else b''


def _mail_commands(reader, body):
    """F(1) more, F(2) type, the command; up to a 0 bit (docs/mobitex/10-ctp.md section 9)"""
    while reader.bit():
        kind = reader.bits(2)
        if kind == MAIL_CMD_SEND:
            reader.bits(2)
            reader.uintv()
            body.sends.append(reader.byte_string(reader.uintv()))
        elif kind == MAIL_CMD_GET_MORE:
            values = [reader.uintv() for _ in range(4)]
            body.get_more.append(GetMore(*values, _skip_bytes(reader)))
        else:
            reader.uintv()
            _skip_bytes(reader)
            body.other_commands.append(kind)


def _mail_extensions(reader, body):
    """The optional extensions at the end (docs/mobitex/10-ctp.md 3.2); those read stay when the
    request ends early"""
    try:
        if not reader.bit():
            return
        for ext_id, value in _extensions(reader):
            if ext_id == EXT_USER_NAME:
                body.user = value.split(b'\0')[0].decode('latin-1')
            elif ext_id == EXT_PASSWORD_MD5:
                body.pw_md5 = value.hex()
            elif ext_id == EXT_SERVER_FLAGS:
                body.server_flags = value[0] if value else 0
            else:
                body.extensions.append((ext_id, value.hex()))
    except EndOfData:
        pass


def _mail_body(reader):
    body = MailBody(reader.uintv(), reader.uintv(), reader.uintv(), reader.bits(TIMESLOT_BITS),
                    reader.uintv(), reader.uintv())
    if body.msgid_word or body.msgid_long:
        body.date = reader.uintv()
        _skip_bytes(reader)
    _mail_commands(reader, body)
    _mail_extensions(reader, body)
    return body


def _test_body(reader, cmd):
    body = TestBody(reader.uintv())
    if cmd != CMD_MSGGEN:
        body.data = reader.byte_string(body.data_size)
    return body


def decode_request(datagram):
    """RMP header, CTP head and the command's fields. Raises EndOfData when a required field is missing."""
    reader = BitReader(datagram)
    rmp_last, rmp_seq = reader.bit(), reader.uintv()
    reader.align()
    request = Request(rmp_last, rmp_seq, reader.uintv(), reader.uintv(), reader.uintv(), reader.bit())
    if request.encrypted:
        request.key_index = reader.uintv()
        request.sealed = reader.rest()
        return request
    if request.cmd == CMD_URL:
        request.url = decode_url_body(reader)
    elif request.cmd in TEST_COMMANDS:
        request.test = _test_body(reader, request.cmd)
    elif request.cmd == CMD_MAIL:
        request.mail = _mail_body(reader)
    return request


def sized(build, total=None):
    """A response whose first field, U rspSize, is the size of the whole response, the field itself
    included. build(size) -> bytes. Some sizes have two consistent encodings (61 bytes after a 2-byte
    header are 63 bytes; with the 3-byte UIntV of 64 they are 64): the smallest is taken, or the one of
    the given total (None if there is none)."""
    if total is not None:
        response = build(total)
        return response if len(response) == total else None
    size = 0
    for _ in range(SIZE_ROUNDS):
        response = build(size)
        if len(response) == size:
            return response
        size = len(response)
    raise ValueError('no consistent response size')


def _head(size, result):
    writer = BitWriter()
    writer.uintv(size)
    writer.uintv(result)
    return writer


def page_head(size, extensions=()):
    """A page response before its content: U rspSize, U result 0, F(1) no URL, F(1) extensions
    [(id, bytes)] up to id 0, ALIGN"""
    writer = _head(size, RESULT_OK)
    writer.put(0, 1)
    writer.put(1 if extensions else 0, 1)
    for ext_id, value in extensions:
        writer.put(ext_id, 8)
        writer.put(len(value), 8)
        writer.put_bytes(value)
    if extensions:
        writer.put(0, 8)
    return writer.getvalue()


def url_page(content, total=None, extensions=()):
    """A page response: its head, then the content (CML). total: the size to declare (None: the
    smallest consistent one)."""
    return sized(lambda size: page_head(size, extensions) + content, total)


def url_error(text, detail=1, result=ERR_PROXY):
    """U rspSize, U result, ALIGN, F(32) detail, the reason text. The Palm shows the text (as "text
    (detail)") only when the detail is not 0; with detail 0 it shows its own text for the result
    (docs/mobitex/13-errors.md 1.2)."""
    reason = text.encode('latin-1', 'replace')

    def build(size):
        writer = _head(size, result)
        writer.align()
        writer.put(detail, 32)
        return writer.getvalue() + reason
    return sized(build)


def data_response(data):
    """U rspSize, U result 0, ALIGN, the data: the test commands' answer"""
    def build(size):
        writer = _head(size, RESULT_OK)
        writer.align()
        return writer.getvalue() + data
    return sized(build)


def secure_head(extensions=()):
    """What a sealed page starts with, before encryption: F(1) no URL, F(1) extensions [(id, bytes)] up
    to id 0, ALIGN"""
    writer = BitWriter()
    writer.put(0, 1)
    writer.put(1 if extensions else 0, 1)
    for ext_id, value in extensions:
        writer.put(ext_id, 8)
        writer.put(len(value), 8)
        writer.put_bytes(value)
    if extensions:
        writer.put(0, 8)
    return writer.getvalue()


def _put_url(writer, url):
    """F(3) scheme, F(1) 0: 8-bit characters, the rest of the URL, a zero byte
    (docs/mobitex/11-cml-clipper.md 1.1)"""
    scheme, start = next(((code, text) for code, text in URL_SCHEMES.items() if url.startswith(text)),
                         (SCHEME_OTHER, ''))
    writer.put(scheme, SCHEME_BITS)
    writer.put(0, 1)
    writer.put_bytes(url[len(start):].encode('latin-1', 'replace') + b'\0')


def native_page(body, extensions, result=RESULT_OK, url=None):
    """U rspSize, U result, F(1) whether a URL follows, F(1) extensions [(id, bytes)], ALIGN, the body in its
    own format. Palm OS 3.5 takes the name of a file from the URL and cannot store the file without it."""
    def build(size):
        writer = _head(size, result)
        writer.put(1 if url else 0, 1)
        if url:
            _put_url(writer, url)
        writer.put(1, 1)
        for ext_id, value in extensions:
            writer.put(ext_id, 8)
            writer.put(len(value), 8)
            writer.put_bytes(value)
        writer.put(0, 8)
        writer.align()
        return writer.getvalue() + body
    return sized(build)


def mail_error(text, code=0):
    """U length 4+n, U result 7, ALIGN, F(32) code, n bytes of CML text (iMessenger decodes the text as
    CML; docs/mobitex/13-errors.md 1.3 for the code bits)"""
    reason = mailtext.encode(text.encode('latin-1', 'replace')) if text else b''
    writer = _head(4 + len(reason), ERR_MSG_PROXY)
    writer.align()
    writer.put(code, 32)
    return writer.getvalue() + reason


class NewMail(NamedTuple):
    id_word: int
    id_long: int
    date: int                 # seconds since 1904, local time
    total: int                # characters of the whole mail
    data: bytes               # its fields as CML text, the body perhaps only in part
    cursor: int = 0           # characters of the body sent, 0 = all


class MailUpdate(NamedTuple):
    """The next part of a mail the Palm holds"""
    id_word: int
    id_long: int
    cursor: int               # 0 = the mail is complete
    data: bytes


class MailAck(NamedTuple):
    code: int                 # 0, or the error code (docs/mobitex/13-errors.md)
    kind: int = ACK_SEND
    text: str = ''            # shown in the Palm's Details log beside the error


def _mail_record(writer, record):
    writer.put(1, 1)
    if isinstance(record, NewMail):
        writer.put(MAIL_NEW, 2)
        writer.uintv(record.id_word)
        writer.uintv(record.id_long)
        writer.put(MAIL_NEW_CURSOR_FORM, 2)
        writer.uintv(record.cursor)
        writer.put(record.date, 32)
        writer.uintv(record.total)
        writer.uintv(0)
        writer.uintv(len(record.data))
        writer.align()
        writer.put_bytes(record.data)
    elif isinstance(record, MailUpdate):
        writer.put(MAIL_UPDATE, 2)
        for value in (record.id_word, record.id_long, record.cursor, 0, len(record.data)):
            writer.uintv(value)
        writer.align()
        writer.put_bytes(record.data)
    else:
        text = mailtext.encode(record.text.encode('latin-1', 'replace')) if record.text else b''
        writer.put(MAIL_ACK, 2)
        for value in (record.kind, record.code, 0, 0, len(text)):
            writer.uintv(value)
        if text:
            writer.align()
            writer.put_bytes(text)


def mail_response(records, count, flags=0):
    """A mail reply (docs/mobitex/10-ctp.md section 9): records of NewMail, MailUpdate and MailAck;
    count: the new mails; flags bit 0 more waiting, bit 2 drop ids already held. ALIGN counts from
    the start of CTP."""
    def build(size):
        writer = _head(size, RESULT_OK)
        writer.align()
        writer.put(0, 2)
        writer.uintv(count)
        writer.uintv(0)
        writer.uintv(flags)
        for record in records:
            _mail_record(writer, record)
        writer.put(0, 1)
        return writer.getvalue()
    return sized(build)
