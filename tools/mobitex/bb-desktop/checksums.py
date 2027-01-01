"""Checksums and the key stream of the loader and desktop protocols."""
import struct

CRC16_POLY = 0x8408  # CCITT polynomial 0x1021, bit reversed
CRC32_POLY = 0xEDB88320  # CRC-32 polynomial 0x04C11DB7, bit reversed
WORD = 0xFFFF


def _table(poly):
    table = []
    for byte in range(256):
        value = byte
        for _ in range(8):
            value = value >> 1 ^ (poly if value & 1 else 0)
        table.append(value)
    return table


CRC16_TABLE = _table(CRC16_POLY)
CRC32_TABLE = _table(CRC32_POLY)
CRC16_BYTES = struct.pack('<256H', *CRC16_TABLE) + struct.pack('<16I', *CRC32_TABLE[:16])


def crc16(data, crc=0):
    """CRC-16 CCITT, least significant bit first, start value 0, no final inversion."""
    for byte in data:
        crc = crc >> 8 ^ CRC16_TABLE[(crc ^ byte) & 0xFF]
    return crc


def crc32_raw(data, crc=0):
    """CRC-32 without the usual inversions: start value 0, no final inversion."""
    for byte in data:
        crc = crc >> 8 ^ CRC32_TABLE[(crc ^ byte) & 0xFF]
    return crc


def key_stream(key, length):
    """The bytes XORed over the data of a loader write.

    key is the 16-bit value the handheld hands out at the start of a session. The stream is made
    in rows of eight 16-bit words, each from words of the CRC-16 table read at any byte offset.
    """
    def word(offset):
        return CRC16_BYTES[offset] | CRC16_BYTES[offset + 1] << 8

    column = (key | 0x10000) % 37
    step = (key | 0x20000) % 19
    out = bytearray()
    for row in range((length + 15) // 16):
        index = (row + column) & 0xFF
        value = (word(index) + row) & WORD
        value = (value >> 8 | (value & 0xFF) << 8) - row & WORD
        words = [value]
        for operation, operand in (('+', word(step + 8)), ('^', word(index + 10)), ('+', word(index + 16)),
                                   ('^', word(step + index)), ('-', word(column + 30)),
                                   ('+', word(step + 28)), ('+', word(step + 34))):
            if operation == '+':
                value = value + operand & WORD
            elif operation == '-':
                value = value - operand & WORD
            else:
                value ^= operand
            words.append(value)
        out += struct.pack('<8H', *words)
        column = (column + 36) % 37
        step = (step + 18) % 19
    return bytes(out[:length])


def apply_key_stream(data, key):
    """XOR data with the key stream; the same call encodes and decodes."""
    return bytes(a ^ b for a, b in zip(data, key_stream(key, len(data)), strict=True))
