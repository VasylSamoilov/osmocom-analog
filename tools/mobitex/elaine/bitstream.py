"""Bit streams as CTP, CML and Palm's LZ77 use them: most significant bit first, bit 7 of byte 0 first,
fields most significant bit first. UIntV is CTP's variable-length unsigned integer
(docs/mobitex/10-ctp.md): a prefix of 1 bits ended by a 0 bit selects the width of the value."""

# UIntV: (prefix, prefix bits, value bits, largest value + 1) for each width; prefix 1111 takes 32 bits
UINTV_FORMS = ((0b0, 1, 0, 1), (0b10, 2, 3, 8), (0b110, 3, 6, 64), (0b1110, 4, 16, 65536))
UINTV_PREFIX_LONG = 0b1111
UINTV_LONG_BITS = 32
BYTE_BITS = 8


class EndOfData(IndexError):
    """A read past the end of the data"""


class BitReader:
    def __init__(self, data):
        self.data = data
        self.position = 0            # in bits from the start

    def bit(self):
        if self.position >= len(self.data) * 8:
            raise EndOfData('read past the end of %d bytes' % len(self.data))
        value = (self.data[self.position >> 3] >> (7 - (self.position & 7))) & 1
        self.position += 1
        return value

    def bits(self, count):
        value = 0
        for _ in range(count):
            value = value << 1 | self.bit()
        return value

    def uintv(self):
        for _, _, value_bits, _ in UINTV_FORMS:
            if not self.bit():
                return self.bits(value_bits)
        return self.bits(UINTV_LONG_BITS)

    def align(self):
        self.position = (self.position + 7) & ~7

    def byte_string(self, count):
        """count bytes from the next whole byte on (fewer if the data ends first)"""
        self.align()
        start = self.position // 8
        self.position += 8 * count
        return bytes(self.data[start:start + count])

    def rest(self):
        """The bytes from the next whole byte to the end"""
        self.align()
        return bytes(self.data[self.position // 8:])


class BitWriter:
    def __init__(self):
        self.out = bytearray()
        self.pending = 0             # bits not yet a whole byte
        self.pending_count = 0

    @property
    def bit_count(self):
        return len(self.out) * 8 + self.pending_count

    def put(self, value, count):
        for i in range(count - 1, -1, -1):
            self.pending = self.pending << 1 | ((value >> i) & 1)
            self.pending_count += 1
            if self.pending_count == BYTE_BITS:
                self.out.append(self.pending)
                self.pending = self.pending_count = 0

    def uintv(self, value):
        for prefix, prefix_bits, value_bits, limit in UINTV_FORMS:
            if value < limit:
                self.put(prefix, prefix_bits)
                self.put(value, value_bits)
                return
        self.put(UINTV_PREFIX_LONG, 4)
        self.put(value, UINTV_LONG_BITS)

    def put_bytes(self, data):
        for byte in data:
            self.put(byte, 8)

    def align(self):
        if self.pending_count:
            self.put(0, 8 - self.pending_count)

    def getvalue(self):
        """The bytes written so far, the last one filled with 0 bits"""
        if not self.pending_count:
            return bytes(self.out)
        return bytes(self.out) + bytes([self.pending << (8 - self.pending_count)])
