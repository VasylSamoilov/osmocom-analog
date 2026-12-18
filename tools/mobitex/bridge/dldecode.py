"""Streaming decoder for osmocom's Mobitex downlink IQ (cf32), for the emulator bridge.

Decoder.feed(IQ samples) returns the frames completed in them: a Frame (the header word, the
18-byte blocks, the indices of bad blocks; a header-only frame has no blocks) or a BadFrame when
the first block is bad, so that neither the length nor the addressee is known.
FM discriminator, decimation to 6 samples a bit, a DC-tracking slicer with a DPLL bit clock (as
osmocom's receiver), sync on the last 8 bits of the bit sync and the frame sync, then the header
and the blocks as coding.py decodes them.
"""
import os
import sys
from typing import List, NamedTuple, Set

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'burstdec'))
import coding  # noqa: E402

MAX_BLOCKS = coding.MAX_BLOCKS
DSP_RATE = 48000                 # the rate the discriminator output is averaged down to
DEVIATION_HZ = 2000.0
DC_TRACK_HUNT_BITS = 16.0        # the slicer's DC estimate follows over this many bits while hunting
DC_TRACK_FRAME_BITS = 64.0       # and over this many inside a frame
DPLL_GAIN = 0.35                 # how far the bit clock moves towards each transition
SYNC_WORD_BITS = 24              # the last 8 bits of the bit sync and the 16 of the frame sync
SYNC_WORD_MASK = (1 << SYNC_WORD_BITS) - 1
HEADER_ONLY_FLAGS = coding.CFLAGS_SHORT_BLOCK | coding.CFLAGS_HEADER_ONLY
LC_BLOCKS = 5                    # the link control byte with the frame's block count


class Frame(NamedTuple):
    header: int                  # base ID << 10 | area ID << 4 | control flags
    blocks: List[bytes]
    bad: Set[int]


class BadFrame(NamedTuple):
    header: int


def header_word(header: coding.Header) -> int:
    return (header.base_id << 10) | (header.area_id << 4) | header.cflags


class Decoder:
    HUNT, HEADER, BLOCKS = range(3)

    def __init__(self, sample_rate, deviation=DEVIATION_HZ, bit_sync=coding.BIT_SYNC_BASE,
                 frame_sync=coding.FRAME_SYNC):
        self.sample_rate = sample_rate
        self.decimation = int(round(sample_rate / DSP_RATE))
        self.deviation = deviation
        self.sync_word = ((bit_sync & 0xFF) << coding.FRAME_SYNC_BITS) | frame_sync
        self.previous = 1 + 0j
        self.rest = np.zeros(0)
        self.dc = 0.0
        self.clock = 0.0
        self.last = 0
        self.word = 0
        self.state = self.HUNT
        self.bits = []
        self.header = 0
        self.blocks = []
        self.block_count = 1
        self.bad = set()
        self.inverted = False

    def feed(self, iq):
        """IQ samples at the sample rate -> the frames completed in them"""
        frames = []
        samples = np.concatenate([[self.previous], iq])
        self.previous = iq[-1] if len(iq) else self.previous
        frequency = (np.angle(samples[1:] * np.conj(samples[:-1])) * self.sample_rate / (2 * np.pi)
                     / self.deviation)
        frequency = np.concatenate([self.rest, frequency])
        count = len(frequency) // self.decimation
        self.rest = frequency[count * self.decimation:]
        averaged = frequency[:count * self.decimation].reshape(count, self.decimation).mean(axis=1)
        step = 1 / (DSP_RATE / coding.BAUD)
        for value in np.clip(averaged, -1.0, 1.0):
            track = DC_TRACK_HUNT_BITS if self.state == self.HUNT else DC_TRACK_FRAME_BITS
            self.dc += (value - self.dc) * (step / track)
            bit = 1 if value - self.dc > 0 else 0
            if bit != self.last:
                self.last = bit
                self.clock += (0.5 - self.clock) * DPLL_GAIN
            self.clock += step
            if self.clock < 1.0:
                continue
            self.clock -= 1.0
            frame = self._bit(self.last ^ (1 if self.inverted else 0))
            if frame:
                frames.append(frame)
        return frames

    def _bit(self, bit):
        if self.state == self.HUNT:
            return self._hunt()
        self.bits.append(bit)
        if self.state == self.HEADER and len(self.bits) == coding.HEADER_BITS:
            return self._header()
        if self.state == self.BLOCKS and len(self.bits) == coding.BLOCK_BITS:
            return self._block()
        return None

    def _hunt(self):
        """The sync word, upright or inverted, starts a frame"""
        self.word = ((self.word << 1) | self.last) & SYNC_WORD_MASK
        if self.word == self.sync_word:
            self.inverted = False
        elif self.word == (~self.sync_word & SYNC_WORD_MASK):
            self.inverted = True
        else:
            return None
        self.state, self.bits = self.HEADER, []
        return None

    def _header(self):
        header = coding.header_decode(self.bits)
        self.bits = []
        if header is None:
            self.state = self.HUNT
            return None
        self.header = header_word(header)
        if header.cflags & HEADER_ONLY_FLAGS:
            self.state = self.HUNT
            return Frame(self.header, [], set())
        self.state, self.blocks, self.block_count = self.BLOCKS, [], 1
        return None

    def _block(self):
        """A block; a bad first block ends the frame, a bad later one is marked"""
        block = coding.block_decode(self.bits, len(self.blocks))
        self.bits = []
        if not self.blocks:
            if not block.good:
                self.state = self.HUNT
                return BadFrame(self.header)
            self.block_count = max(1, min(MAX_BLOCKS, block.data[LC_BLOCKS]))
            self.bad = set()
        if not block.good:
            self.bad.add(len(self.blocks))
        self.blocks.append(block.data)
        if len(self.blocks) >= self.block_count:
            self.state = self.HUNT
            return Frame(self.header, self.blocks, self.bad)
        return None
