"""Mobitex frame coding, shared by the bridge's downlink decoder, the uplink synthesizer and the burst
decoder: the frame header, the (12,8) Hamming code, the block CRC, the bit scrambler and the block
interleaver. The same coding as the base's src/mobitex/frame.c.

A frame on the air: bit sync (16 bits), frame sync (16 bits), the header (two bytes, each with 4
parity bits), then data blocks of 240 bits: 18 data bytes and a 16-bit CRC as 20 codewords of 12
bits, interleaved (bit j of codeword i at position 20 * j + i) and scrambled by a 9-bit LFSR that
runs on across the blocks of the frame.
"""
from typing import List, NamedTuple, Optional, Sequence, Tuple

BAUD = 8000
BIT_SYNC_MOBILE = 0x3333                 # the uplink's bit sync
BIT_SYNC_BASE = 0xCCCC                   # the downlink's bit sync
BIT_SYNC_BITS = 16
FRAME_SYNC = 0xB433                      # the frame sync of the US RAM network
FRAME_SYNC_BITS = 16
HEADER_BITS = 24
CODEWORD_BITS = 12
DATA_BITS = 8
PARITY_BITS = 4
BLOCK_DATA_BYTES = 18
BLOCK_CODEWORDS = 20                     # the data bytes and the two CRC bytes
BLOCK_BITS = BLOCK_CODEWORDS * CODEWORD_BITS
SHORT_DATA_BYTES = 4                     # a short block (the short ACK): the MAN and a byte
SHORT_CODEWORDS = 6
SHORT_BITS = SHORT_CODEWORDS * CODEWORD_BITS
MAX_BLOCKS = 32                          # the most blocks a frame has (the Palm's receive buffer)
UPLINK_BIT_SYNC_WORDS = 2                # a terminal sends the bit sync twice before the frame sync
BAD_BLOCK_CRC_XOR = 0x5A5A               # what a block sent bad has its CRC changed by

# The parity check rows of the (12,8) code: parity bit 3 to 0 is the parity of the data bits under
# each mask
PARITY_ROWS = (0xEC, 0xD3, 0xBA, 0x75)

# The header's control flags
CFLAGS_SHORT_BLOCK = 0x1                 # uplink: a short block follows
CFLAGS_HEADER_ONLY = 0x2
CFLAGS_FREE_CYCLE = 0x4                  # an FRI: opens the free cycle

# The block CRC: a 16-bit shift register with this feedback, from these start values, bits of each
# byte least significant first
CRC_POLY = 0x0811
CRC_SHIFT_START = 0xF8E7
CRC_START = 0x2A5D
SCRAMBLER_SEED = 0x1E                    # the 9-bit LFSR's start value at the first block of a frame
SCRAMBLER_TAP = 4                        # output = bit 0 xor bit 4, fed back into bit 8
SCRAMBLER_TOP_BIT = 8


UNCORRECTABLE = 2                        # FecResult.errors of a codeword the code cannot correct


class FecResult(NamedTuple):
    data: int        # the corrected data byte
    errors: int      # 0 none, 1 one bit corrected, UNCORRECTABLE (data as received)


class Header(NamedTuple):
    base_id: int
    area_id: int
    cflags: int


class DecodedBlock(NamedTuple):
    data: bytes      # the 18 data bytes
    good: bool       # every codeword correctable and the CRC right
    crc_right: bool  # the CRC alone right
    errors: int      # the codewords' FecResult.errors added up


def parity(data: int) -> int:
    """The 4 parity bits of a data byte"""
    bits = 0
    for row in PARITY_ROWS:
        bits = (bits << 1) | (bin(data & row).count('1') & 1)
    return bits


_PARITY = [parity(byte) for byte in range(256)]
# The syndrome a single wrong bit gives, for codeword bit 11 (data bit 7) down to bit 0 (parity bit 0)
_SYNDROMES = [_PARITY[1 << bit] for bit in range(DATA_BITS - 1, -1, -1)] + [8, 4, 2, 1]


def fec_encode(data: int) -> int:
    """A data byte as its 12-bit codeword: the byte, then its parity"""
    return (data << PARITY_BITS) | _PARITY[data]


def fec_decode(codeword: int) -> FecResult:
    data = (codeword >> PARITY_BITS) & 0xFF
    syndrome = _PARITY[data] ^ (codeword & 0xF)
    if not syndrome:
        return FecResult(data, 0)
    if syndrome in _SYNDROMES:
        codeword ^= 1 << (CODEWORD_BITS - 1 - _SYNDROMES.index(syndrome))
        return FecResult((codeword >> PARITY_BITS) & 0xFF, 1)
    return FecResult(data, UNCORRECTABLE)


def block_crc(data: Sequence[int], shift_start: int = CRC_SHIFT_START, start: int = CRC_START) -> int:
    """The block CRC of 18 data bytes (other start values: for trying unknown networks)"""
    shift, crc = shift_start, start
    for byte in data:
        for bit in range(8):
            if (byte >> bit) & 1:
                crc ^= shift
            shift = ((shift << 1) ^ CRC_POLY) & 0xFFFF if shift & 0x8000 else (shift << 1) & 0xFFFF
    return crc


def short_crc(data: Sequence[int]) -> int:
    """The CRC of a short block: the X.25 frame check sequence (CRC-CCITT from 0xFFFF, complemented)"""
    crc = 0xFFFF
    for byte in data:
        x = (crc ^ byte) & 0xFF
        x = (x ^ (x << 4)) & 0xFF
        crc = ((crc >> 8) ^ (x << 8) ^ (x << 3) ^ (x >> 4)) & 0xFFFF
    return crc ^ 0xFFFF


def scrambler(count: int) -> List[int]:
    """The first count bits of the scrambler sequence"""
    register, out = SCRAMBLER_SEED, []
    for _ in range(count):
        bit = (register & 1) ^ ((register >> SCRAMBLER_TAP) & 1)
        register = (register >> 1) | (bit << SCRAMBLER_TOP_BIT)
        out.append(bit)
    return out


_SCRAMBLE = scrambler(BLOCK_BITS * MAX_BLOCKS)


def word_bits(value: int, count: int) -> List[int]:
    """value as count bits, most significant first"""
    return [(value >> (count - 1 - i)) & 1 for i in range(count)]


def bits_word(bits: Sequence[int]) -> int:
    value = 0
    for bit in bits:
        value = (value << 1) | bit
    return value


def sync_bits(bit_sync: int = BIT_SYNC_MOBILE, frame_sync: int = FRAME_SYNC,
              bit_sync_words: int = UPLINK_BIT_SYNC_WORDS) -> List[int]:
    return word_bits(bit_sync, BIT_SYNC_BITS) * bit_sync_words + word_bits(frame_sync, FRAME_SYNC_BITS)


def header_encode(base_id: int = 1, area_id: int = 1, cflags: int = 0) -> List[int]:
    """The 24 header bits: two bytes (base ID, area ID, control flags), then the parity of each"""
    first = ((base_id & 0x3F) << 2) | ((area_id >> 4) & 0x3)
    second = ((area_id & 0xF) << 4) | (cflags & 0xF)
    return (word_bits(first, DATA_BITS) + word_bits(second, DATA_BITS)
            + word_bits(_PARITY[first], PARITY_BITS) + word_bits(_PARITY[second], PARITY_BITS))


def header_decode(bits: Sequence[int]) -> Optional[Header]:
    """The header from its 24 bits, None when a byte cannot be corrected"""
    first = fec_decode((bits_word(bits[0:8]) << PARITY_BITS) | bits_word(bits[16:20]))
    second = fec_decode((bits_word(bits[8:16]) << PARITY_BITS) | bits_word(bits[20:24]))
    if UNCORRECTABLE in (first.errors, second.errors):
        return None
    return Header(first.data >> 2, ((first.data & 0x3) << 4) | (second.data >> 4), second.data & 0xF)


def _interleave(codewords: Sequence[int]) -> List[int]:
    """Bit j of codeword i at position len(codewords) * j + i"""
    count = len(codewords)
    bits = [0] * (count * CODEWORD_BITS)
    for i, codeword in enumerate(codewords):
        for j in range(CODEWORD_BITS):
            bits[j * count + i] = (codeword >> (CODEWORD_BITS - 1 - j)) & 1
    return bits


def _deinterleave(bits: Sequence[int], count: int) -> List[int]:
    return [bits_word([bits[j * count + i] for j in range(CODEWORD_BITS)]) for i in range(count)]


def block_encode(data: Sequence[int], index: int, crc_xor: int = 0) -> List[int]:
    """Block index (from 0) of a frame: 18 data bytes as 240 scrambled bits. crc_xor makes the CRC
    wrong on purpose (a block the receiver finds bad)."""
    crc = block_crc(data) ^ crc_xor
    codewords = [fec_encode(byte) for byte in list(data) + [crc >> 8, crc & 0xFF]]
    scramble = _SCRAMBLE[BLOCK_BITS * index:BLOCK_BITS * (index + 1)]
    return [bit ^ scramble[i] for i, bit in enumerate(_interleave(codewords))]


def block_decode(bits: Sequence[int], index: int, scrambled: bool = True,
                 crc_start: Tuple[int, int] = (CRC_SHIFT_START, CRC_START)) -> DecodedBlock:
    """240 received bits of block index (from 0) of a frame"""
    if scrambled:
        scramble = _SCRAMBLE[BLOCK_BITS * index:BLOCK_BITS * (index + 1)]
        bits = [bit ^ scramble[i] for i, bit in enumerate(bits)]
    results = [fec_decode(codeword) for codeword in _deinterleave(bits, BLOCK_CODEWORDS)]
    data = [result.data for result in results]
    correctable = all(result.errors != UNCORRECTABLE for result in results)
    crc_right = block_crc(data[:BLOCK_DATA_BYTES], *crc_start) == ((data[18] << 8) | data[19])
    return DecodedBlock(bytes(data[:BLOCK_DATA_BYTES]), correctable and crc_right, crc_right,
                        sum(result.errors for result in results))


def frame_bits(stream: Sequence[int], bad: Sequence[int] = (), base_id: int = 1, area_id: int = 1,
               bit_sync: int = BIT_SYNC_MOBILE) -> List[int]:
    """A frame's bits: the syncs, the header and the stream (link control, MPAK and payload) in whole
    blocks; the blocks in bad are sent with a wrong CRC"""
    count = (len(stream) + BLOCK_DATA_BYTES - 1) // BLOCK_DATA_BYTES
    stream = list(stream) + [0] * (BLOCK_DATA_BYTES * count - len(stream))
    bits = sync_bits(bit_sync) + header_encode(base_id, area_id)
    for index in range(count):
        block = stream[BLOCK_DATA_BYTES * index:BLOCK_DATA_BYTES * (index + 1)]
        bits += block_encode(block, index, BAD_BLOCK_CRC_XOR if index in bad else 0)
    return bits


def short_frame_bits(data: Sequence[int], base_id: int = 1, area_id: int = 1) -> List[int]:
    """A frame of one short block: the syncs, the header with the short block flag, and 4 data bytes
    with their CRC as 6 codewords, interleaved and scrambled as a block"""
    crc = short_crc(data)
    codewords = [fec_encode(byte) for byte in list(data) + [crc >> 8, crc & 0xFF]]
    scramble = _SCRAMBLE[:SHORT_BITS]
    return (sync_bits() + header_encode(base_id, area_id, CFLAGS_SHORT_BLOCK)
            + [bit ^ scramble[i] for i, bit in enumerate(_interleave(codewords))])
