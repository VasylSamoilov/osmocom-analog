#!/usr/bin/env python3
"""A recorded uplink burst (unsigned 8-bit IQ) -> its hard bits after the bit and frame sync: the header
and the first blocks, at the best frequency offset, sampling phase and polarity. Writes <name>.bits (one
character per bit) in the current directory and prints the choice it made.

usage: bits.py [--rate HZ] [--blocks N] FILE.cu8 [FILE.cu8 ...]"""
import argparse

import numpy as np

import coding

DEFAULT_RATE = 1024000
OFFSETS_HZ = (-600, -300, -900, 0, -1200)    # tried in this order; a Palm VII sits about 600 Hz low
FILTER_HZ = 7000                             # the channel filter's cut-off
FILTER_TAPS = 513
PHASE_STEP = 4                               # sampling phases tried, in samples
U8_ZERO = 127.5
DEFAULT_BLOCKS = 3
UPLINK_SYNC = coding.sync_bits(bit_sync_words=1)


def discriminator(path, offset_hz, rate):
    """The FM discriminator output of the recording, moved by offset_hz, filtered and averaged over a bit"""
    raw = np.fromfile(path, dtype=np.uint8).astype(np.float32) - U8_ZERO
    iq = raw[0::2] + 1j * raw[1::2]
    iq = iq * np.exp(-2j * np.pi * offset_hz * np.arange(len(iq)) / rate)
    half = FILTER_TAPS // 2
    taps = np.sinc(np.arange(-half, half + 1) * 2 * FILTER_HZ / rate) * np.hamming(FILTER_TAPS)
    iq = np.convolve(iq, taps / taps.sum(), 'same')
    frequency = np.angle(iq[1:] * np.conj(iq[:-1]))
    samples_per_bit = rate / coding.BAUD
    return np.convolve(frequency, np.ones(int(samples_per_bit)) / samples_per_bit, 'same')


def best_bits(path, rate, length):
    """(quality, offset, phase, inverted, bits): the choice with the widest eye over the frame"""
    sync = ''.join(str(bit) for bit in UPLINK_SYNC)
    samples_per_bit = rate / coding.BAUD
    best = None
    for offset in OFFSETS_HZ:
        frequency = discriminator(path, offset, rate)
        for phase in np.arange(0, samples_per_bit, PHASE_STEP):
            values = frequency[np.arange(phase, len(frequency) - 1, samples_per_bit).astype(int)]
            text = ''.join('1' if value > 0 else '0' for value in values)
            for inverted in (False, True):
                candidate = text.translate(str.maketrans('01', '10')) if inverted else text
                start = candidate.find(sync)
                if start < 0:
                    continue
                start += len(sync)
                quality = np.mean(np.abs(values[start:start + length]))
                if best is None or quality > best[0]:
                    best = (quality, offset, phase, inverted, candidate[start:start + length])
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--rate', type=int, default=DEFAULT_RATE, help='sample rate (Hz)')
    parser.add_argument('--blocks', type=int, default=DEFAULT_BLOCKS, help='blocks to keep after the header')
    parser.add_argument('files', nargs='+')
    args = parser.parse_args()
    length = coding.HEADER_BITS + args.blocks * coding.BLOCK_BITS
    for path in args.files:
        best = best_bits(path, args.rate, length)
        if best is None:
            print(path, 'no sync')
            continue
        quality, offset, phase, inverted, bits = best
        with open(path.rsplit('/', 1)[-1] + '.bits', 'w') as out:
            out.write(bits)
        print(path, 'off', offset, 'phase', phase, 'inv', int(inverted), 'q %.3f' % quality,
              'bits', len(bits))


if __name__ == '__main__':
    main()
