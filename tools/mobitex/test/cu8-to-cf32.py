#!/usr/bin/env python3
"""Converts an uplink recording (unsigned 8-bit IQ at 1.024 MS/s) into the base's file input.

usage: cu8-to-cf32.py IN.cu8 OUT.cf32

The output is complex float32 IQ at 240 kS/s, scaled to a peak amplitude of 0.5, with 1 s of silence
before the recording and 2 s after it, so the base's receiver has settled before the burst arrives and
has time to finish the frame after it.
"""
import math
import sys

import numpy as np
from scipy.signal import resample_poly

SOURCE_RATE_HZ = 1024000
TARGET_RATE_HZ = 240000
CU8_ZERO = 127.5            # the unsigned sample value of 0
PEAK = 0.5                  # peak amplitude of the output
LEAD_S = 1
TAIL_S = 2
USAGE = 'usage: cu8-to-cf32.py IN.cu8 OUT.cf32'
ARGUMENTS = 2


def read_cu8(path):
    raw = np.fromfile(path, dtype=np.uint8).astype(np.float64)
    return ((raw[0::2] - CU8_ZERO) + 1j * (raw[1::2] - CU8_ZERO)) / CU8_ZERO


def convert(iq):
    common = math.gcd(SOURCE_RATE_HZ, TARGET_RATE_HZ)
    resampled = resample_poly(iq, TARGET_RATE_HZ // common, SOURCE_RATE_HZ // common)
    resampled *= PEAK / np.abs(resampled).max()
    lead = np.zeros(LEAD_S * TARGET_RATE_HZ)
    tail = np.zeros(TAIL_S * TARGET_RATE_HZ)
    return np.concatenate((lead, resampled, tail)).astype(np.complex64)


def main():
    args = sys.argv[1:]
    if len(args) != ARGUMENTS:
        sys.exit(USAGE)
    source, target = args
    convert(read_cu8(source)).tofile(target)


if __name__ == '__main__':
    main()
