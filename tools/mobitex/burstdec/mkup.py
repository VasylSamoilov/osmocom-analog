#!/usr/bin/env python3
"""Synthesize Palm VII-style uplink Mobitex frames as complex IQ (cf32) for offline osmocom tests.

usage: mkup.py out.cf32 frame [frame ...]
  frame = born | hpdata14 | logout | abd14 | sbfack<seq>
  sbfack<seq>: the extended battery saving short ACK <SBF_ACK> (MASC; docs/mobitex/14):
  header CFlags bit 0, one short block MAN 0x20|seq + CRC (6 codewords), sent twice back to back
Each frame is a burst (bit sync 0x3333 twice, frame sync 0xB433, header base 1 area 1 CFlags 0,
blocks as the Palm builds them: one data stream = link control 6 + MPAK 8 + payload),
separated by 1.5 s of noise. 240 kS/s, FSK +-2.5 kHz at 8 kb/s, -600 Hz offset, Gaussian
shaping, about 25 dB SNR. Coding: coding.py (verified on real Palm VII bursts).
"""
import sys

import numpy as np

import coding

SAMPLE_RATE = 240000
DEVIATION_HZ = 2500.0
OFFSET_HZ = -600.0
GAUSS_SPAN_BITS = 2                      # the shaping filter reaches this many bits each way
GAUSS_WIDTH_BITS = 0.45                  # its standard deviation
GAP_S = 1.5                              # noise before, between and after the bursts
NOISE = 0.04                             # noise amplitude per I and Q (signal amplitude 1)
NOISE_SEED = 1

MAN = 0x00002A
GATEWAY = 0x018AA0
ESN = 0x0B09C861          # this unit's ESN (Diagnostics MSN 11/2/116833)

MPAK_TYPE_BORN = 0xC6     # DTESERV BORN
MPAK_TYPE_HPDATA = 0x04   # PSUBCOM HPDATA
MPAK_TYPE_LOGOUT = 0xC4   # DTESERV LOGOUT
SUBSCRIPTION = 0x0F0001   # a personal subscription that sends LOGOUT
FRAME_TYPE_ABD = 0x06
LC_RESPONSE_REQUIRED = 0x80
LC_FRAME_MRM = 0x01
LC_BYTES_LAST_HIGH = 0x20
SEQ_UNNUMBERED = 0xF
SHORT_ACK_TAG = 0x20
ESN_SCRAMBLE = 0x2AAAA     # the coded ESN's low 18 bits are also inverted in every other bit


def man_bytes(man):
    return [man >> 16, (man >> 8) & 0xFF, man & 0xFF]


def rotate_left_9(value, count):
    count %= 9
    return ((value << count) | (value >> (9 - count))) & 0x1FF


def esn_code(esn):
    """The ESN as a BORN carries it: two 9-bit halves rotated by amounts the ESN's top bits give"""
    high = rotate_left_9((esn >> 9) & 0x1FF, ((esn >> 24) & 3) + 3)
    low = rotate_left_9(esn & 0x1FF, ((esn >> 18) & 3) + 4)
    return (esn & 0xFFFC0000) | (((high << 9) | low) ^ ESN_SCRAMBLE)


def mrm(seq, mpak_bytes):
    """An MRM's data stream: the link control (the MAN, the frame type with the answer wanted, the
    bytes used in the last block and the sequence number, the block count), then the MPAK"""
    length = 6 + len(mpak_bytes)
    blocks = (length + coding.BLOCK_DATA_BYTES - 1) // coding.BLOCK_DATA_BYTES
    bytes_last = length - coding.BLOCK_DATA_BYTES * (blocks - 1)
    type_byte = LC_RESPONSE_REQUIRED | (LC_BYTES_LAST_HIGH if bytes_last & 0x10 else 0) | LC_FRAME_MRM
    return man_bytes(MAN) + [type_byte, ((bytes_last & 0xF) << 4) | seq, blocks] + list(mpak_bytes)


def mpak(sender, addressee, flags, class_type, payload):
    return man_bytes(sender) + man_bytes(addressee) + [flags, class_type] + list(payload)


def frames(name):
    if name == 'born':   # DTESERV BORN from own MAN to MAN 1, coded ESN, the unnumbered status seq
        coded = esn_code(ESN)
        return mrm(SEQ_UNNUMBERED, mpak(MAN, 1, 0, MPAK_TYPE_BORN, coded.to_bytes(4, 'big')))
    if name == 'hpdata14':   # HPDATA to the gateway: time 0, HPID 5, 08 00, 216-byte "IP" -> 14 blocks
        ip = [0x45, 0, 0, 216] + [(i * 7) & 0xFF for i in range(212)]
        return mrm(1, mpak(MAN, GATEWAY, 0, MPAK_TYPE_HPDATA, [0, 0, 0, 5, 0x08, 0x00] + ip))
    if name == 'logout':     # DTESERV LOGOUT (MIS 8:37-8:38) from SUBSCRIPTION to MAN 1, naming own MAN
        return mrm(2, mpak(SUBSCRIPTION, 1, 0, MPAK_TYPE_LOGOUT, man_bytes(MAN)))
    if name == 'abd14':      # an access request for 14 blocks, attempt 0
        return man_bytes(MAN) + [FRAME_TYPE_ABD, 14, 1, 0] + [0] * 11
    raise SystemExit('unknown frame ' + name)


def modulate(bits):
    """FSK with Gaussian shaping, at the offset, as IQ at SAMPLE_RATE"""
    samples_per_bit = SAMPLE_RATE // coding.BAUD
    nrz = np.repeat(np.array(bits) * 2.0 - 1.0, samples_per_bit)
    span = GAUSS_SPAN_BITS * samples_per_bit
    gauss = np.exp(-0.5 * (np.arange(-span, span + 1) / (GAUSS_WIDTH_BITS * samples_per_bit)) ** 2)
    frequency = np.convolve(nrz, gauss / gauss.sum(), 'same') * DEVIATION_HZ + OFFSET_HZ
    phase = 2 * np.pi * np.cumsum(frequency) / SAMPLE_RATE
    return np.exp(1j * phase)


def main():
    out = sys.argv[1]
    rng = np.random.default_rng(NOISE_SEED)
    parts = [np.zeros(int(GAP_S * SAMPLE_RATE), complex)]
    for name in sys.argv[2:]:
        if name.startswith('sbfack'):
            short = coding.short_frame_bits(man_bytes(MAN) + [SHORT_ACK_TAG | int(name[6:] or 1)])
            parts.append(modulate(short + short))
        else:
            parts.append(modulate(coding.frame_bits(frames(name))))
        parts.append(np.zeros(int(GAP_S * SAMPLE_RATE), complex))
    signal = np.concatenate(parts)
    signal = signal + (rng.normal(size=len(signal)) + 1j * rng.normal(size=len(signal))) * NOISE
    signal.astype(np.complex64).tofile(out)
    print(out, len(signal) / SAMPLE_RATE, 's')


if __name__ == '__main__':
    main()
