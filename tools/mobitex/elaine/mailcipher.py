"""The cipher of the Palm i705's Business mail account: DES-X in CBC mode.

The key is 32 bytes: DES key, input whitening, output whitening, initial vector, 8 bytes each. For each
block C = DES(key, P xor previous C xor input) xor output; every unit starts again with the initial vector.
A unit is 'FJDJ', the data and bytes 0x01 up to a multiple of 8. In front of the cipher text stands the
length of the data + 4 as two bytes, the high byte first, and all of it goes as base64."""
import base64
import secrets

from Crypto.Cipher import DES

KEY_BYTES = 32
BLOCK = 8
MAGIC = b'FJDJ'
PADDING = b'\x01'
RECORD_BASE64 = b'\x01'       # first byte of a key record: base64 of the key follows
RECORD_RAW = b'\x02'          # first byte of a key record: the 32 bytes follow
LINE = 70                     # characters of base64 before each CR LF


class CipherError(Exception):
    """A unit that was not made with this key, or is damaged"""


def new_key():
    return secrets.token_bytes(KEY_BYTES)


def key_record(key):
    """The key as the 45-byte record of the Palm's database 'MultiMail SData'"""
    if len(key) != KEY_BYTES:
        raise ValueError('a key has %d bytes' % KEY_BYTES)
    return RECORD_BASE64 + base64.b64encode(key)


def record_key(record):
    """The key in a record of 'MultiMail SData', in either form"""
    key = base64.b64decode(record[1:]) if record[:1] == RECORD_BASE64 else record[1:]
    if len(key) < KEY_BYTES:
        raise ValueError('a key record without %d bytes of key' % KEY_BYTES)
    return key[:KEY_BYTES]


def _parts(key):
    if len(key) != KEY_BYTES:
        raise ValueError('a key has %d bytes' % KEY_BYTES)
    des, before, after, vector = (key[at:at + BLOCK] for at in range(0, KEY_BYTES, BLOCK))
    return DES.new(des, DES.MODE_ECB), before, after, vector


def _xor(*blocks):
    result = 0
    for block in blocks:
        result ^= int.from_bytes(block, 'big')
    return result.to_bytes(BLOCK, 'big')


def encrypt(key, data, lines=False):
    """One unit in base64; lines: CR LF after each 70 characters and at the end, as the Palm writes it"""
    des, before, after, previous = _parts(key)
    clear = MAGIC + data
    raw = len(clear).to_bytes(2, 'big')
    clear += PADDING * (-len(clear) % BLOCK)
    for at in range(0, len(clear), BLOCK):
        previous = _xor(des.encrypt(_xor(clear[at:at + BLOCK], previous, before)), after)
        raw += previous
    text = base64.b64encode(raw)
    if not lines:
        return text
    rows = [text[at:at + LINE] for at in range(0, len(text), LINE)]
    return b''.join(row + (b'\r\n' if len(row) == LINE else b'') for row in rows) \
        + (b'\r\n' if len(raw) > LINE else b'')


def decrypt(key, text):
    """The data of one unit. CR, LF and blanks in the text are skipped; '}' stands for '=' as filler."""
    des, before, after, previous = _parts(key)
    try:
        raw = base64.b64decode(b''.join(text.split()).replace(b'}', b'='), validate=True)
    except ValueError as error:
        raise CipherError('not base64: %s' % error) from error
    size, body = int.from_bytes(raw[:2], 'big'), raw[2:]
    if size < len(MAGIC) or len(body) % BLOCK or size > len(body):
        raise CipherError('a damaged unit')
    clear = b''
    for at in range(0, len(body), BLOCK):
        block = body[at:at + BLOCK]
        clear += _xor(des.decrypt(_xor(block, after)), before, previous)
        previous = block
    if clear[:len(MAGIC)] != MAGIC:
        raise CipherError('made with another key')
    return clear[len(MAGIC):size]
