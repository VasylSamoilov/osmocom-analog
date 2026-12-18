"""Mail text as iMessenger codes it: CML text (docs/mobitex/10-ctp.md section 9). A mail is a list of
fields 'tvalue\\r': t To, r Reply-To, s Subject, c Cc, f From, z server data, b Body.
CML characters are 5 bits: 0 end, 1 tag (F(8); 0x70 starts a run of 8-bit characters ended by 0), 2 one
8-bit character, 4 line break (the Palm's 0x0D), 5 space, 6..31 'a'..'z'."""
from bitstream import BitReader, BitWriter, EndOfData

CHAR_END = 0
CHAR_TAG = 1
CHAR_ESCAPE = 2
CHAR_LINE_BREAK = 4
CHAR_SPACE = 5
LETTER_OFFSET = 0x5B          # 'a' (0x61) is character 6
TAG_RUN8 = 0x70
RUN_LOOKAHEAD = 4             # an 8-bit run starts only before 4 more 8-bit characters
PALM_LINE_BREAK = 0x0D
SPACE = 0x20
FIELD_END = b'\r'
FIVE_BIT, EIGHT_BIT = 5, 8    # character widths


def _five_bit(c):
    return c in (SPACE, PALM_LINE_BREAK) or ord('a') <= c <= ord('z')


def _five_bit_code(c):
    return CHAR_SPACE if c == SPACE else CHAR_LINE_BREAK if c == PALM_LINE_BREAK else c - LETTER_OFFSET


def encode(text):
    """Plain text (bytes) -> CML text, as the Palm codes it"""
    t = text + b'\0'
    writer = BitWriter()
    run = False
    for i, c in enumerate(t):
        if _five_bit(c):
            if run:
                writer.put(0, 8)
                run = False
            writer.put(_five_bit_code(c), 5)
        elif c == 0:
            if run:
                writer.put(0, 8)
            writer.put(CHAR_END, 5)
            return writer.getvalue()
        elif run:
            writer.put(c, 8)
        elif any(j >= len(t) or t[j] == 0 or _five_bit(t[j]) for j in range(i + 1, i + 1 + RUN_LOOKAHEAD)):
            writer.put(CHAR_ESCAPE, 5)
            writer.put(c, 8)
        else:
            run = True
            writer.put(CHAR_TAG, 5)
            writer.put(TAG_RUN8, 8)
            writer.put(c, 8)
    return writer.getvalue()


def _tag(reader):
    """A tag number: 7 bits after a 0 bit, else 16 bits with that bit as its top bit"""
    if reader.bit():
        reader.position -= 1
        return reader.bits(16)
    return reader.bits(7)


def _decode(reader, out):
    width, single = FIVE_BIT, False
    while True:
        value = reader.bits(width)
        if width == EIGHT_BIT:
            if value == 0:
                width = FIVE_BIT
                continue
            out.append(value)
            if single:
                width, single = FIVE_BIT, False
        elif value == CHAR_END:
            return
        elif value == CHAR_TAG:
            if _tag(reader) == TAG_RUN8:
                width = EIGHT_BIT
        elif value == CHAR_ESCAPE:
            width, single = EIGHT_BIT, True
        else:
            out.append(PALM_LINE_BREAK if value == CHAR_LINE_BREAK else 0x20 if value == CHAR_SPACE
                       else value + LETTER_OFFSET)


def decode(data):
    """CML text -> plain text (bytes), as the Palm decodes it; text cut short ends where the data does"""
    out = bytearray()
    try:
        _decode(BitReader(data), out)
    except EndOfData:
        pass
    return bytes(out)


def fields(text):
    """'tvalue\\r...' (bytes) -> [(tag, value)]"""
    return [(f[:1].decode('latin-1'), f[1:].decode('latin-1')) for f in text.split(FIELD_END) if f]


def join(mail_fields):
    """[(tag, value)] -> 'tvalue\\r...' (bytes), characters outside Latin-1 as '?'"""
    return b''.join(t.encode() + v.encode('latin-1', 'replace') + FIELD_END for t, v in mail_fields)
