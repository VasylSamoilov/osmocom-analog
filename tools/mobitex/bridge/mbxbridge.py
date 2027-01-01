#!/usr/bin/env python3
"""Bridge: osmocom Mobitex base (IQ) <-> emulated Palm VIIx (CloudPilot DSP shim, blocks). No radio.

  downlink: base TX IQ -> named pipe -> decoded here (dldecode.py: FM, DPLL, sync, header, FEC,
            descrambling, CRC) -> 'mbx <header> <blocks>' on the emulator's CLI (stdin pipe)
  uplink:   emulator stderr 'DSP CMD: 0x59' .. 'DSP TX BLOCK: <18 bytes>' .. 'DSP TX: done'
            -> coded burst (PALM_CARRIER_LEAD_MS of carrier, default 8, bitsync 0x3333, frame sync
            0xB433, header base/area, FEC, interleave, scrambling, CRC; FSK +-2.5 kHz at 8 kb/s,
            -600 Hz, noise) -> base RX IQ FIFO

All links are pipes: the IQ goes through named pipes (FIFOs) between the bridge and osmocom, and
the bridge starts the emulator itself with its CLI on a stdin pipe and its
DSP-shim log on a stderr pipe.   mbxbridge.py [seconds] [image]
A downlink frame with bad later blocks is passed on with those blocks marked bad ('!' on the mbx
command: the Palm answers with a REB); one with a bad primary block is dropped.
Downlink frames the base does not send: '<header> <blocks hex>' lines to <log dir>/dl_inject.fifo
go straight to the emulator. Emulator commands during the run (e.g. 'reset-soft'): lines to
<log dir>/emu.fifo.
Other mobiles: hex frames written to <log dir>/ul_inject.fifo (one frame a line: its blocks, 18 bytes
each) go up as bursts at once (overlapping bursts collide); FAKE_MANS (hex list) are synthetic
mobiles that ACK an MRM with the RE bit and an AKT, FAKE_DELAY_MS (50) after the frame.
Scripted loss: <log dir>/loss.fifo, rules below. Loss injection: DL_DROP, DL_BAD, UL_DROP, UL_BAD
(probabilities), LOSS_SEED; BASE_ARGS: more options for osmocom's mobitex (e.g. '--mobile-queue 64').
The base sends no network time of its own by default, so the test summaries count only the run's own
MRMs; BASE_ARGS='--time-on-register 1' turns it on.
EMU_DEVICE: the emulated device, PalmVIIx (default), PalmVII (Palm OS 3.2) or PalmI705 (Palm OS 4.1).
The emulator gets the base's downlink channel as PALM_CHANNELS: the Palm i705's channel scans find it.
Several runs side by side, each with its own: EMU_DISPLAY (the X display, default :79), GATEWAY (the
gateway's address, default 127.0.0.1:4061) and GATEWAY_BIND (the base's end, default 127.0.0.1:4060).
Logs in $BRIDGE_OUT_DIR/bridge-<time>/ (default: the current directory; base.log, emu.err, bridge.log).
BRIDGE_KEEP_IQ: set to keep a copy of the base's receive and transmit IQ there (rx.keep.cf32,
tx.keep.cf32, 1.9 MB per second each), for replays through another base.
"""
import os
import queue
import random
import re
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import List, NamedTuple, Optional, Set

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'burstdec'))
import coding  # noqa: E402  (the frame coding, verified on real Palm bursts)
import mkup  # noqa: E402  (the uplink modulation)
import dldecode  # noqa: E402  (the downlink decoder)

# osmocom's mobitex in this tree; the emulator (CloudPilot with emu/cloudpilot-palmviix-mobitex.patch:
# cloudpilot-bin, emu.sh, the session image) in PALM_DIR
MOBITEX_BIN = os.environ.get('MOBITEX_BIN', os.path.join(HERE, '..', '..', '..', 'src', 'mobitex', 'mobitex'))
PALM_DIR = os.environ.get('PALM_DIR', os.path.join(HERE, '..', 'emu'))
SAMPLE_RATE = 240000
DOWNLINK_CHANNEL, UPLINK_CHANNEL = 3981, 861
UPLINK_HZ = 900762500
FBI = 4
EMU_START_WAIT = 20        # s: the emulator must answer its command line within this, or it is started again
EMU_FIRST_WAIT_S = 4       # s: before the emulator is asked to answer
EMU_LAUNCH_WAIT = 10       # s: an app launch not reported done within this has hung the emulator
EMU_COMMAND_GAP_S = 2      # s: between two start-up commands
POLL_S = 0.1               # s: how often a wait looks again
HDR_ONLY_MIN_GAP = 0.1     # s: header-only frames to the emulator at most this often (the DSP would pass all)
# s: extra latency from the emulator's transmission to the base's receive IQ, and from the base's
# transmission to the emulator (in memory)
UL_DELAY = float(os.environ.get('UL_DELAY_MS', '0')) / 1000
DL_DELAY = float(os.environ.get('DL_DELAY_MS', '0')) / 1000
KEEP_IQ = bool(os.environ.get('BRIDGE_KEEP_IQ'))
# s: wait before feeding osmocom's receive pipe (0: libwave reads a pipe as its data comes)
RX_START_DELAY = float(os.environ.get('RX_START_DELAY', '0'))
RX_CHUNK_S = 0.02          # s of IQ written to the base at a time
RX_AHEAD_S = 0.03          # s the receive IQ may run ahead of the wall clock
BURST_START_S = 0.01       # s from a burst's arrival to its first sample in the receive IQ
# s of unmodulated carrier the Palm sends before a frame's bit sync (the seven Palm VII uplink
# recordings: 8.2 to 9.3 ms above half power, 9.4 to 10.1 ms from key-up with the power ramp)
PALM_CARRIER_LEAD_S = float(os.environ.get('PALM_CARRIER_LEAD_MS', '8')) / 1000
RX_NOISE = 0.04            # noise amplitude per I and Q (a burst has amplitude 1)
RX_NOISE_SEED = 2
BASE_STOP_WAIT_S = 5
BASE_RESTART_GAP_S = 2.0
LOG_LINE_MAX = 220         # characters of a base log line shown
BASE_GATEWAY = '127.0.0.1:4061'
BASE_GATEWAY_BIND = '127.0.0.1:4060'
# Loss injection (probabilities 0..1), for the retransmission paths of both ends:
DL_DROP = float(os.environ.get('DL_DROP', '0'))  # a downlink data frame does not reach the emulator
DL_BAD = float(os.environ.get('DL_BAD', '0'))    # each later downlink block arrives bad (the Palm REBs)
UL_DROP = float(os.environ.get('UL_DROP', '0'))  # an uplink burst does not reach the base
UL_BAD = float(os.environ.get('UL_BAD', '0'))    # each later uplink block arrives bad (the base REBs)
LOSS = random.Random(int(os.environ.get('LOSS_SEED', '1')))
# Synthetic mobiles (FAKE_MANS=01ABCE,01ABCF): they answer the base as a Palm does: ACK an MRM
# with the RE bit (its seq), ACK an AKT (seq 0); FAKE_DELAY_MS after the frame
FAKE_MANS = {int(man, 16) for man in os.environ.get('FAKE_MANS', '').split(',') if man}
FAKE_DELAY = float(os.environ.get('FAKE_DELAY_MS', '50')) / 1000
fake_muted = set()
fake_rx = {}                # MAN -> MRMs received (new seqs)
fake_last_seq = {}

# The link control, the first 6 bytes of a frame's first block
FRAME_MRM = 0x01
FRAME_ACK = 0x02
FRAME_FRI = 0x0E
FRAME_SVP = 0x0F
FRAME_AKT = 0x11
BROADCAST_FRAMES = (FRAME_FRI, FRAME_SVP)   # frames for every mobile: no loss is applied to them
LC_TYPE_MASK = 0x1F
LC_RESPONSE_REQUIRED = 0x80
LC_SEQ_MASK = 0x0F
ACK_BYTES_LAST = 0x10       # an ACK's byte 4: bytes used in its block 1 (high nibble), then the seq


class LinkControl(NamedTuple):
    man: int
    frame_type: int
    response_required: bool
    seq: int
    blocks: int


def link_control(block: bytes) -> LinkControl:
    return LinkControl(int.from_bytes(block[0:3], 'big'), block[3] & LC_TYPE_MASK,
                       bool(block[3] & LC_RESPONSE_REQUIRED), block[4] & LC_SEQ_MASK, block[5])


def ack_block(man: int, seq: int) -> bytes:
    """A one-block ACK of the sequence number from the mobile with this MAN"""
    return man.to_bytes(3, 'big') + bytes([FRAME_ACK, ACK_BYTES_LAST | seq, 1]) + bytes(12)


def split_blocks(data: bytes) -> List[bytes]:
    """data padded to whole blocks, as blocks"""
    data += bytes(-len(data) % coding.BLOCK_DATA_BYTES)
    return [data[i:i + coding.BLOCK_DATA_BYTES] for i in range(0, len(data), coding.BLOCK_DATA_BYTES)]


# Scripted loss, from <log dir>/loss.fifo, one rule a line, each used up by the frames it matches:
#   dl|ul drop [id=<hex>] [man=<hex>] [min=<blocks>] [n=<count>]   the frame does not arrive
#   dl|ul bad blocks=<i,j,..> [id=..] [man=..] [min=..] [n=..]  those blocks arrive bad
#   fake <MAN hex> mute|on                             a synthetic mobile stops/starts answering
@dataclass
class LossRule:
    direction: str                      # 'dl' or 'ul'
    what: str                           # 'drop' or 'bad'
    count: int = 1                      # frames it still applies to
    blocks: List[int] = field(default_factory=list)
    frame_type: Optional[int] = None
    man: Optional[int] = None
    min_blocks: int = 0

    def matches(self, direction, frame_type, man, blocks):
        return (self.direction == direction and self.count > 0
                and (self.frame_type is None or self.frame_type == frame_type)
                and (self.man is None or self.man == man) and blocks >= self.min_blocks)


class LossAction(NamedTuple):
    drop: bool
    bad: Set[int]


LOSS_RULE_MIN_WORDS = 2     # direction and what
FAKE_COMMAND_WORDS = 3      # fake, the MAN, mute or on
loss_rules = []
loss_lock = threading.Lock()


def loss_rule(direction, frame_type, man, blocks=1) -> Optional[LossAction]:
    """The first rule for this frame (and use it up): None, or what it does to the frame"""
    with loss_lock:
        for rule in loss_rules:
            if rule.matches(direction, frame_type, man, blocks):
                rule.count -= 1
                return LossAction(rule.what == 'drop', set(rule.blocks))
    return None


def parse_loss_rule(words) -> Optional[LossRule]:
    """A rule from the words of a loss.fifo line, None if it is not one"""
    if len(words) < LOSS_RULE_MIN_WORDS or words[0] not in ('dl', 'ul') or words[1] not in ('drop', 'bad'):
        return None
    rule = LossRule(words[0], words[1])
    for word in words[2:]:
        key, _, value = word.partition('=')
        if key == 'id':
            rule.frame_type = int(value, 16)
        elif key == 'man':
            rule.man = int(value, 16)
        elif key == 'min':
            rule.min_blocks = int(value)
        elif key == 'n':
            rule.count = int(value)
        elif key == 'blocks':
            rule.blocks = [int(index) for index in value.split(',')]
    return rule


def loss_fifo_reader(path):
    while not stop.is_set():
        with open(path) as fifo:
            for line in fifo:
                words = line.split()
                if not words:
                    continue
                if words[0] == 'fake' and len(words) == FAKE_COMMAND_WORDS:
                    (fake_muted.add if words[2] == 'mute' else fake_muted.discard)(int(words[1], 16))
                    log('loss.fifo: fake %s %s' % (words[1], words[2]))
                    continue
                rule = parse_loss_rule(words)
                if not rule:
                    log('loss.fifo: bad rule %r' % line.strip())
                    continue
                with loss_lock:
                    loss_rules.append(rule)
                log('loss.fifo: rule %s' % rule)


def fake_answer(blocks):
    """A synthetic mobile's answer to a downlink frame for it (or None)."""
    lc = link_control(blocks[0])
    if lc.man not in FAKE_MANS or lc.man in fake_muted:
        return None
    if lc.frame_type == FRAME_MRM and lc.response_required:
        if fake_last_seq.get(lc.man) != lc.seq:
            fake_rx[lc.man] = fake_rx.get(lc.man, 0) + 1
        fake_last_seq[lc.man] = lc.seq
        log('fake %06X: MRM seq=%d (%d MRMs taken), ACK' % (lc.man, lc.seq, fake_rx[lc.man]))
        return ack_block(lc.man, lc.seq)
    if lc.frame_type == FRAME_AKT:
        log('fake %06X: AKT, ACK' % lc.man)
        return ack_block(lc.man, 0)
    return None


stop = threading.Event()
bursts = queue.Queue()


class BridgeLog:
    """bridge.log: its file and the time its lines count from"""

    def __init__(self):
        self.start = time.monotonic()
        self.file = None

    def seconds(self):
        return time.monotonic() - self.start


BRIDGE_LOG = BridgeLog()


def log(msg):
    line = '%8.3f %s' % (BRIDGE_LOG.seconds(), msg)
    print(line, flush=True)
    BRIDGE_LOG.file.write(line + '\n')
    BRIDGE_LOG.file.flush()


def keep_file(path):
    """The file for a copy of the IQ in the pipe at path, or None without BRIDGE_KEEP_IQ."""
    return open(path.replace('.cf32', '.keep.cf32'), 'wb') if KEEP_IQ else None


def rx_writer(path):
    """Continuous base RX IQ: noise, with the uplink bursts added at the time each is sent. Bursts
    that overlap are summed, as on air: two mobiles sending at once collide."""
    rng = np.random.default_rng(RX_NOISE_SEED)
    chunk = int(SAMPLE_RATE * RX_CHUNK_S)
    active = []         # [start sample, IQ]
    keep = keep_file(path)
    with open(path, 'wb', buffering=0) as pipe:
        time.sleep(RX_START_DELAY)
        t0, sent = time.monotonic(), 0
        while not stop.is_set():
            ahead = t0 + sent / SAMPLE_RATE - time.monotonic()
            if ahead > RX_AHEAD_S:
                time.sleep(ahead - RX_AHEAD_S)
            while not bursts.empty():
                burst = bursts.get()
                start = sent + int(SAMPLE_RATE * BURST_START_S)
                if any(other < start + len(iq) and start < other + len(iq) for other, iq in active):
                    log('UL burst overlaps another one on air: they collide')
                active.append([start, burst])
                log('UL burst into the base RX pipe at sample %d (%.3f s of base time)'
                    % (start, start / SAMPLE_RATE))
            signal = (rng.normal(size=chunk) + 1j * rng.normal(size=chunk)) * RX_NOISE
            for start, iq in active:
                low, high = max(start, sent), min(start + len(iq), sent + chunk)
                if low < high:
                    signal[low - sent:high - sent] += iq[low - start:high - start]
            active = [item for item in active if item[0] + len(item[1]) > sent + chunk]
            sent += chunk
            data = signal.astype(np.complex64).tobytes()
            if keep:
                keep.write(data)
            try:
                pipe.write(data)
            except BrokenPipeError:
                return


_emu_lock = threading.Lock()


def emu_cmd(fifo, line, delay=0.0):
    def send():
        with _emu_lock:
            fifo.write(line + '\n')
            fifo.flush()
    if delay > 0:
        threading.Timer(delay, send).start()
    else:
        send()


class DownlinkState:
    """What the downlink keeps between frames"""

    def __init__(self):
        self.last_header_only = 0.0


def downlink_header_only(frame, fifo, state):
    now = time.monotonic()
    if now - state.last_header_only >= HDR_ONLY_MIN_GAP:
        emu_cmd(fifo, 'mbx %04x' % frame.header, DL_DELAY)
        state.last_header_only = now


def downlink_frame(frame, fifo, state):
    """A decoded downlink frame: to the emulator, to a synthetic mobile, or lost on purpose"""
    if isinstance(frame, dldecode.BadFrame):
        log('downlink frame (hdr %04x) with a bad primary block, not forwarded' % frame.header)
        return
    if not frame.blocks:
        downlink_header_only(frame, fifo, state)
        return
    blocks, bad = frame.blocks, frame.bad
    lc = link_control(blocks[0])
    data_frame = lc.frame_type not in BROADCAST_FRAMES
    rule = loss_rule('dl', lc.frame_type, lc.man, len(blocks)) if data_frame else None
    if rule and rule.drop:
        log('DL frame id %02X MAN %06X blocks %d: DROPPED (loss.fifo)' % (lc.frame_type, lc.man, len(blocks)))
        return
    if rule:
        bad = bad | {i for i in rule.bad if 0 < i < len(blocks)}
    if lc.man in FAKE_MANS:
        answer = fake_answer(blocks) if not bad else None
        if answer:
            threading.Timer(FAKE_DELAY, emit_burst, ([answer], 'fake')).start()
        return
    if data_frame and DL_DROP and LOSS.random() < DL_DROP:
        log('DL frame id %02X MAN %06X blocks %d: DROPPED (DL_DROP)' % (lc.frame_type, lc.man, len(blocks)))
        return
    if data_frame and DL_BAD:
        bad = bad | {i for i in range(1, len(blocks)) if LOSS.random() < DL_BAD}
    emu_cmd(fifo, 'mbx %04x %s' % (frame.header, ' '.join(block.hex() + ('!' if i in bad else '')
                                                          for i, block in enumerate(blocks))), DL_DELAY)
    if data_frame:
        log('DL -> emu: hdr %04x id %02X MAN %06X blocks %d%s  %s' % (
            frame.header, lc.frame_type, lc.man, len(blocks), ' bad %s' % sorted(bad) if bad else '',
            blocks[0].hex()))


def downlink_reader(path, fifo):
    """The base's TX IQ from its pipe, decoded here (dldecode): frames -> 'mbx' into the emulator."""
    decoder = dldecode.Decoder(SAMPLE_RATE)
    state = DownlinkState()
    rest = b''
    keep = keep_file(path)
    sample_bytes = np.dtype(np.complex64).itemsize
    with open(path, 'rb', buffering=0) as pipe:
        while not stop.is_set():
            raw = pipe.read(SAMPLE_RATE // 100 * sample_bytes)          # 10 ms of cf32
            if not raw:
                break
            if keep:
                keep.write(raw)
            # a pipe read need not end on a sample: keep the rest for the next one
            raw = rest + raw
            whole = len(raw) // sample_bytes * sample_bytes
            rest = raw[whole:]
            for frame in decoder.feed(np.frombuffer(raw[:whole], dtype=np.complex64)):
                downlink_frame(frame, fifo, state)


def ul_inject_reader(path):
    """Uplink frames of other (synthetic) mobiles: each line written to the FIFO is the hex of one
    frame's blocks (link control + data, 18 bytes a block), sent as a burst at once."""
    while not stop.is_set():
        with open(path) as fifo:
            for line in fifo:
                text = line.strip().replace(' ', '')
                if not text:
                    continue
                emit_burst(split_blocks(bytes.fromhex(text)), 'inject')


def dl_inject_reader(path, fifo):
    """Downlink frames the base does not send (BKD, TST, ...), straight to the emulator: each line
    written to the FIFO is the frame header (4 hex digits: base, area, control flags) and the hex
    of its blocks (18 bytes each, without CRC)."""
    while not stop.is_set():
        with open(path) as inject:
            for line in inject:
                words = line.split()
                if not words:
                    continue
                header, blocks = int(words[0], 16), split_blocks(bytes.fromhex(''.join(words[1:])))
                emu_cmd(fifo, 'mbx %04x %s' % (header, ' '.join(block.hex() for block in blocks)))
                lc = link_control(blocks[0]) if blocks else None
                log('DL inject -> emu: hdr %04x id %02X MAN %06X blocks %d  %s' % (
                    header, lc.frame_type, lc.man, len(blocks), blocks[0].hex())
                    if blocks else 'DL inject -> emu: hdr %04x' % header)


def emu_cli_reader(path, fifo):
    """emu.fifo: each line is an emulator command (as EMU_CMDS takes them, e.g. reset-soft), passed on
    while the run goes on."""
    while not stop.is_set():
        with open(path) as commands:
            for line in commands:
                command = line.strip()
                if command:
                    emu_cmd(fifo, command)
                    log('emu CLI: ' + command)


def palm_burst(bits):
    """A transmission as the Palm's radio sends it: the carrier at the burst's offset, then the bits"""
    burst = mkup.modulate(bits)
    lead = np.arange(-int(SAMPLE_RATE * PALM_CARRIER_LEAD_S), 0)
    carrier = np.exp(1j * (np.angle(burst[0]) + 2 * np.pi * mkup.OFFSET_HZ * lead / SAMPLE_RATE))
    return np.concatenate((carrier, burst))


def emit_burst(blocks, who='emu'):
    """One transmission's blocks -> coded burst into the base RX pipe (after UL_DELAY)."""
    lc = link_control(blocks[0])
    rule = loss_rule('ul', lc.frame_type, lc.man, len(blocks))
    if rule and rule.drop:
        log('UL <- %s: %d blocks  id %02X MAN %06X: DROPPED (loss.fifo)'
            % (who, len(blocks), lc.frame_type, lc.man))
        return
    if UL_DROP and LOSS.random() < UL_DROP:
        log('UL <- %s: %d blocks  id %02X MAN %06X: DROPPED (UL_DROP)'
            % (who, len(blocks), lc.frame_type, lc.man))
        return
    bad = {i for i in range(1, len(blocks)) if UL_BAD and LOSS.random() < UL_BAD}
    if rule:
        bad |= {i for i in rule.bad if 0 < i < len(blocks)}
    burst = palm_burst(coding.frame_bits(list(b''.join(blocks)), bad))
    if UL_DELAY > 0:
        threading.Timer(UL_DELAY, bursts.put, (burst,)).start()
    else:
        bursts.put(burst)
    log('UL <- %s: %d blocks  id %02X MAN %06X%s  %s'
        % (who, len(blocks), lc.frame_type, lc.man, ' bad %s' % sorted(bad) if bad else '', blocks[0].hex()))


EMU_SHORT_ACK = re.compile(r'DSP TX ACK42: MAN ([0-9a-f]{6}) arg ([0-9a-f]{2})')


def emit_short_ack(line):
    """The Palm's short ACK (extended battery saving protocol), which its DSP sends itself: two short
    frames back to back, each the MAN and the byte the Palm gives (0x20 and the MRM's sequence
    number), as the base decodes them (docs/mobitex 14 A.4)."""
    match = EMU_SHORT_ACK.search(line)
    if not match:
        log('emu: short ACK not understood: ' + line.strip())
        return
    data = list(bytes.fromhex(match.group(1) + match.group(2)))
    man = int(match.group(1), 16)
    if UL_DROP and LOSS.random() < UL_DROP:
        log('UL <- emu: short ACK MAN %06X %02X: DROPPED (UL_DROP)' % (man, data[-1]))
        return
    short = coding.short_frame_bits(data)
    burst = palm_burst(short + short)
    if UL_DELAY > 0:
        threading.Timer(UL_DELAY, bursts.put, (burst,)).start()
    else:
        bursts.put(burst)
    log('UL <- emu: short ACK MAN %06X %02X, two short frames' % (man, data[-1]))


class TxGather:
    """The blocks of one transmission of the emulator, sent to the base as one burst.

    The burst is sent when it holds the number of blocks given in byte 5 of its first
    block, or when no block came for TIMEOUT s if that count is never reached.
    It then plays over its real air time; the shim reports the end of the air time to the
    Palm (DSP message 0x01) after the same 7 + 30 x blocks ms."""
    TIMEOUT = 0.100

    def __init__(self):
        self.blocks, self.count, self.timer = [], 0, None
        self.lock = threading.Lock()

    def _stop_timer(self):
        if self.timer:
            self.timer.cancel()
            self.timer = None

    def reset(self):
        """Key-on: whatever was gathered is not sent."""
        with self.lock:
            self._stop_timer()
            self.blocks = []

    def add(self, block):
        with self.lock:
            if not self.blocks:
                self.count = max(1, min(coding.MAX_BLOCKS, link_control(block).blocks))
            self.blocks.append(block)
            self._stop_timer()
            complete = len(self.blocks) >= self.count
            if not complete:
                self.timer = threading.Timer(self.TIMEOUT, self.flush)
                self.timer.start()
        if complete:
            self.flush()

    def flush(self):
        with self.lock:
            blocks, self.blocks, self.timer = self.blocks, [], None
        if blocks:
            emit_burst(blocks)


EMU_LOG_KEEP = ('DSP ', 'NVPREF')
# the per-byte SPI/port/IRQ trace is about 4 MB a minute, and these come many times a second
EMU_LOG_SKIP = ('DSP SPI', 'DSP CMD: 0x58 tune', 'DSP CMD: 0x05 get RSSI', 'DSP INJECT: dropped')
EMU_TX_KEY_ON = 'DSP CMD: 0x59'
EMU_TX_BLOCK = 'DSP TX BLOCK:'


def emu_tx_reader(pipe, raw_log):
    """Emulator stderr (DSP shim): a transmission's blocks -> an uplink burst."""
    gather = TxGather()
    for line in pipe:
        if stop.is_set():
            break
        if line.startswith(EMU_LOG_KEEP) and not line.startswith(EMU_LOG_SKIP):
            raw_log.write('%8.3f %s' % (BRIDGE_LOG.seconds(), line))
        if EMU_TX_KEY_ON in line:
            gather.reset()
        elif EMU_TX_BLOCK in line:
            gather.add(bytes.fromhex(line.split(EMU_TX_BLOCK)[1].strip()[:2 * coding.BLOCK_DATA_BYTES]))
        elif 'DSP TX ACK42' in line:
            emit_short_ack(line)
        elif 'DSP INJECT: dropped' in line:
            log('emu: ' + line.strip())


def start_emu(image, env, out):
    """The emulator and its stderr reader; None if it does not answer its command line."""
    emu_out = os.path.join(out, 'emu.out')
    emu = subprocess.Popen([os.path.join(PALM_DIR, 'cloudpilot-bin'), os.path.join(PALM_DIR, image),
                            '-d', os.environ.get('EMU_DEVICE', 'PalmVIIx')]
                           + os.environ.get('EMU_ARGS', '').split(),
                           cwd=PALM_DIR, env=env, stdin=subprocess.PIPE, stdout=open(emu_out, 'a'),
                           stderr=subprocess.PIPE, text=True, errors='replace', bufsize=1)
    threading.Thread(target=emu_tx_reader, args=(emu.stderr, open(os.path.join(out, 'emu.err'), 'a')),
                     daemon=True).start()
    time.sleep(EMU_FIRST_WAIT_S)
    size = os.path.getsize(emu_out)
    # 'mbx' without arguments only prints its usage
    emu.stdin.write('mbx\n')
    emu.stdin.flush()
    for _ in range(int(EMU_START_WAIT / POLL_S)):
        if os.path.getsize(emu_out) > size:
            log('emulator up: pid %d, image %s' % (emu.pid, image))
            return emu
        if emu.poll() is not None:
            break
        time.sleep(POLL_S)
    log('emulator pid %d did not answer within %d s' % (emu.pid, EMU_START_WAIT))
    emu.kill()
    emu.wait()
    return None


def emu_launch_done(emu_out, size):
    """Whether the emulator reports an app launch done in its output after its first size bytes,
    within EMU_LAUNCH_WAIT s. A launch given while the Palm is still starting up can hang its
    command line for good."""
    for _ in range(int(EMU_LAUNCH_WAIT / POLL_S)):
        time.sleep(POLL_S)
        with open(emu_out, errors='replace') as output:
            output.seek(size)
            if 'app launched successfully' in output.read():
                return True
    return False


def emu_startup(fifo, emu_out):
    """The emulator commands of EMU_CMDS, 2 s apart; a launch is followed until it is done. The radio
    stack runs only while an app has the network open: Diagnostics by default."""
    for cmd in (command.strip() for command in os.environ.get('EMU_CMDS', 'launch Diagnostics').split(';')):
        if not cmd:
            continue
        size = os.path.getsize(emu_out)
        emu_cmd(fifo, cmd)
        log('emu CLI: ' + cmd)
        if cmd.startswith('launch '):
            log('emulator: app launched' if emu_launch_done(emu_out, size) else 'emulator: launch hung')
        else:
            time.sleep(EMU_COMMAND_GAP_S)


def emu_running(image, env, out):
    """The emulator, started at most twice; the bridge ends if it does not start."""
    emu = start_emu(image, env, out) or start_emu(image, env, out)
    if not emu:
        log('emulator did not start')
        sys.exit(1)
    return emu


BASE_LOG_KEYS = ('Gateway:', 'Access request', 'Base: sending', 'DTESERV', 'BORN', 'ACTIVE', 'Received:',
                 'acknowledged', 'no ACK', 'NACK', 'TX MRM', 'bad blocks')
ANSI_COLOUR = re.compile(r'\x1b\[[0-9;]*m')


def base_log_tail(path):
    """Show what the base decodes and answers."""
    while not os.path.exists(path) and not stop.is_set():
        time.sleep(POLL_S)
    with open(path, 'r', errors='replace') as base_log:
        while not stop.is_set():
            line = base_log.readline()
            if not line:
                time.sleep(POLL_S / 2)
                continue
            line = ANSI_COLOUR.sub('', line).strip()
            if any(key in line for key in BASE_LOG_KEYS):
                log('base: ' + line[:LOG_LINE_MAX])


def base_command(rx, tx):
    """The base's command line: its IQ on the two pipes, the gateway unless GATEWAY is off"""
    gateway = os.environ.get('GATEWAY', BASE_GATEWAY)
    command = [MOBITEX_BIN, '--no-config', '--headless', '--tx-channel', str(DOWNLINK_CHANNEL),
               '--rx-channel', str(UPLINK_CHANNEL), '--upfreq', str(UPLINK_CHANNEL), '--fbi', str(FBI),
               '--base-id', '1', '--area-id', '1',
               '--sdr-rx-file', rx, '--sdr-file-format', 'cf32', '--sdr-samplerate', str(SAMPLE_RATE),
               '--sdr-file-centre', str(UPLINK_HZ), '--sdr-file-pace', os.environ.get('BASE_PACE', 'real'),
               '--sdr-tx-file', tx, '-v', '6', '-v', 'time-ms'] + os.environ.get('BASE_ARGS', '').split()
    if gateway != 'off':
        command += ['--gateway', gateway, '--gateway-bind', os.environ.get('GATEWAY_BIND', BASE_GATEWAY_BIND)]
    return command


class Bases:
    """The base, started again on request (a base that lost its state)"""

    def __init__(self, out, rx, tx, fifo):
        self.out, self.rx, self.tx, self.fifo = out, rx, tx, fifo
        self.running = []

    def start(self):
        """The base, its RX and TX pipes and its log; the pipe threads end when it does."""
        number = len(self.running) + 1
        logname = 'base.log' if number == 1 else 'base-%d.log' % number
        threading.Thread(target=rx_writer, args=(self.rx,), daemon=True).start()
        base = subprocess.Popen(base_command(self.rx, self.tx),
                                stdout=open(os.path.join(self.out, logname), 'w'), stderr=subprocess.STDOUT)
        threading.Thread(target=downlink_reader, args=(self.tx, self.fifo), daemon=True).start()
        threading.Thread(target=base_log_tail, args=(os.path.join(self.out, logname),), daemon=True).start()
        self.running.append(base)
        return base

    def restart(self, gap_s):
        old = self.running[-1]
        old.terminate()
        try:
            old.wait(BASE_STOP_WAIT_S)
        except subprocess.TimeoutExpired:
            old.kill()
        log('base pid %d stopped' % old.pid)
        time.sleep(gap_s)
        new = self.start()
        log('base restarted: pid %d, log base-%d.log' % (new.pid, len(self.running)))

    def control_reader(self, path):
        """base.fifo: 'restart [seconds]' stops the base and starts a new one (log base-N.log)
        after that many seconds (default 2), the emulator running on: a base that lost its state."""
        while not stop.is_set():
            with open(path) as control:
                for line in control:
                    words = line.split()
                    if words and words[0] == 'restart':
                        self.restart(float(words[1]) if len(words) > 1 else BASE_RESTART_GAP_S)


def fifo_thread(out, name, target, *args):
    """A FIFO in the log folder and a thread that reads it"""
    path = os.path.join(out, name)
    os.mkfifo(path)
    threading.Thread(target=target, args=(path,) + args, daemon=True).start()


def shut_down(base, emu):
    """The base and the emulator are stopped while the pipe threads still serve them, so the base
    can finish its exit (it may still read or write a pipe on the way); then the threads stop."""
    for process in (base, emu):
        process.terminate()
    for process in (base, emu):
        try:
            process.wait(BASE_STOP_WAIT_S)
        except subprocess.TimeoutExpired:
            process.kill()
    stop.set()
    log('bridge down')


DEFAULT_SECONDS = 120
# MAN 0x01ABCD: 0x0186A5 is the Palm.Net proxy's MAN (INetMgr.h), where INet sends to
DEFAULT_IMAGE = 'palm-viix-man01ABCD.img'


def main():
    args = sys.argv[1:]
    secs = float(args[0]) if args else DEFAULT_SECONDS
    image = args[1] if len(args) > 1 else DEFAULT_IMAGE
    out = os.path.join(os.environ.get('BRIDGE_OUT_DIR', '.'), 'bridge-' + time.strftime('%Y%m%d-%H%M%S'))
    os.makedirs(out)
    BRIDGE_LOG.start = time.monotonic()
    BRIDGE_LOG.file = open(os.path.join(out, 'bridge.log'), 'w')
    rx, tx = os.path.join(out, 'rx.cf32'), os.path.join(out, 'tx.cf32')
    os.mkfifo(rx)
    os.mkfifo(tx)
    subprocess.run([os.path.join(PALM_DIR, 'emu.sh'), 'xvfb'], check=True)
    env = dict(os.environ, DISPLAY=os.environ.get('EMU_DISPLAY', ':79'), SDL_AUDIODRIVER='dummy',
               PALM_MAN=os.environ.get('PALM_MAN', '0x01ABCD'),
               PALM_USER=os.environ.get('PALM_USER', 'palmuser'), PALM_CHANNELS=str(DOWNLINK_CHANNEL))
    emu = emu_running(image, env, out)
    fifo = emu.stdin
    threading.Thread(target=emu_startup, args=(fifo, os.path.join(out, 'emu.out')), daemon=True).start()
    fifo_thread(out, 'ul_inject.fifo', ul_inject_reader)
    fifo_thread(out, 'dl_inject.fifo', dl_inject_reader, fifo)
    fifo_thread(out, 'emu.fifo', emu_cli_reader, fifo)
    fifo_thread(out, 'loss.fifo', loss_fifo_reader)
    bases = Bases(out, rx, tx, fifo)
    fifo_thread(out, 'base.fifo', bases.control_reader)
    base = bases.start()
    log('bridge up: base pid %d, logs %s' % (base.pid, out))
    try:
        time.sleep(secs)
    except KeyboardInterrupt:
        pass
    shut_down(bases.running[-1], emu)


if __name__ == '__main__':
    main()
