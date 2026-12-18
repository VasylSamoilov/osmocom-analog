#!/usr/bin/env python3
"""The first block of recorded bursts (the .bits files of bits.py): decoded with and without the
scrambler and at bit offsets around the end of the header; the best result is printed with whether
its CRC is right for the given CRC start values.

usage: pydec.py SHIFT_START CRC_START FILE.bits [FILE.bits ...]   (start values in hex, e.g. F8E7 2A5D)"""
import sys

import coding

OFFSETS = range(-4, 5)       # bit offsets tried around the end of the header


def best_block(bits, crc_start):
    """(crc_right, errors, offset, scrambled, data) of the best decode: a right CRC first, then fewest
    errors"""
    best = None
    for offset in OFFSETS:
        for scrambled in (True, False):
            start = coding.HEADER_BITS + offset
            if start < 0 or start + coding.BLOCK_BITS > len(bits):
                continue
            block = coding.block_decode(bits[start:start + coding.BLOCK_BITS], 0, scrambled, crc_start)
            if best is None or (block.crc_right, -block.errors) > (best[0], -best[1]):
                best = (block.crc_right, block.errors, offset, scrambled, block.data)
    return best


def main():
    crc_start = (int(sys.argv[1], 16), int(sys.argv[2], 16))
    for path in sys.argv[3:]:
        with open(path) as bits_file:
            bits = [int(char) for char in bits_file.read().strip()]
        crc_right, errors, offset, scrambled, data = best_block(bits, crc_start)
        print(path, 'crc', crc_right, 'fecerr', errors, 'off', offset, 'scr', int(scrambled),
              ' '.join('%02x' % byte for byte in data))


if __name__ == '__main__':
    main()
