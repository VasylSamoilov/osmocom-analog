#!/usr/bin/env python3
"""Bridge: osmocom Mobitex base (IQ) <-> emulated Palm VIIx (CloudPilot DSP shim, blocks). No radio.

  downlink: base TX IQ -> named pipe -> decoded here (dldecode.py: FM, DPLL, sync, header, FEC,
            descrambling, CRC) -> 'mbx <header> <blocks>' on the emulator's CLI (stdin pipe)
  uplink:   emulator stderr 'DSP CMD: 0x59' .. 'DSP TX BLOCK: <18 bytes>' .. 'DSP TX: done'
            -> coded burst (bitsync 0x3333, frame sync 0xB433, header base/area, FEC, interleave,
            scrambling, CRC; FSK +-2.5 kHz at 8 kb/s, -600 Hz, noise) -> base RX IQ FIFO

All links are pipes: the IQ goes through named pipes (FIFOs) between the bridge and osmocom, and
the bridge starts the emulator itself with its CLI on a stdin pipe and its
DSP-shim log on a stderr pipe.   mbxbridge.py [seconds] [image]
A downlink frame with bad later blocks is passed on with those blocks marked bad ('!' on the mbx
command: the Palm answers with a REB); one with a bad primary block is dropped.
Downlink frames the base does not send: '<header> <blocks hex>' lines to <log dir>/dl_inject.fifo
go straight to the emulator.
Other mobiles: hex frames written to <log dir>/ul_inject.fifo (one frame a line: its blocks, 18 bytes
each) go up as bursts at once (overlapping bursts collide); FAKE_MANS (hex list) are synthetic
mobiles that ACK an MRM with the RE bit and an AKT, FAKE_DELAY_MS (50) after the frame.
Scripted loss: <log dir>/loss.fifo, rules below. Loss injection: DL_DROP, DL_BAD, UL_DROP, UL_BAD
(probabilities), LOSS_SEED; BASE_ARGS: more options for osmocom's mobitex (e.g. '--mobile-queue 64').
EMU_DEVICE: the emulated device, PalmVIIx (default) or PalmVII (Palm OS 3.2).
Several runs side by side, each with its own: EMU_DISPLAY (the X display, default :79), GATEWAY (the
gateway's address, default 127.0.0.1:4061) and GATEWAY_BIND (the base's end, default 127.0.0.1:4060).
Logs in $BRIDGE_OUT_DIR/bridge-<time>/ (default: the current directory; base.log, emu.err, bridge.log).
BRIDGE_KEEP_IQ: set to keep a copy of the base's receive and transmit IQ there (rx.keep.cf32,
tx.keep.cf32, 1.9 MB per second each), for replays through another base.
"""
import os, sys, time, threading, subprocess, queue, re
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'burstdec'))
import mkup  # noqa: E402  (coding + modulation, verified on real Palm bursts)
import dldecode  # noqa: E402  (downlink decoder, same coding)

# osmocom's mobitex in this tree; the emulator (CloudPilot with emu/cloudpilot-palmviix-mobitex.patch:
# cloudpilot-bin, emu.sh, the session image) in PALM_DIR
M = os.environ.get('MOBITEX_BIN', os.path.join(HERE, '..', '..', '..', 'src', 'mobitex', 'mobitex'))
PALM = os.environ.get('PALM_DIR', os.path.join(HERE, '..', 'emu'))
FS = 240000
DL_CH, UL_CH = 3981, 861
DL_HZ, UL_HZ = 939762500, 900762500
EMU_START_WAIT = 20        # s: the emulator must answer its command line within this, or it is started again
EMU_LAUNCH_WAIT = 10       # s: an app launch not reported done within this has hung the emulator
HDR_ONLY_MIN_GAP = 0.1    # s: header-only frames to the emulator at most this often (the DSP would pass all)
UL_DELAY = float(os.environ.get('UL_DELAY_MS', '0')) / 1000  # extra latency, emulator TX -> base RX (in memory)
DL_DELAY = float(os.environ.get('DL_DELAY_MS', '0')) / 1000  # extra latency, base TX -> emulator RX (in memory)
KEEP_IQ = bool(os.environ.get('BRIDGE_KEEP_IQ'))
RX_START_DELAY = float(os.environ.get('RX_START_DELAY', '0'))  # s: wait before feeding osmocom's RX pipe (0: libwave reads a pipe as its data comes)
# Loss injection (probabilities 0..1), for the retransmission paths of both ends:
DL_DROP = float(os.environ.get('DL_DROP', '0'))  # a downlink data frame does not reach the emulator
DL_BAD = float(os.environ.get('DL_BAD', '0'))    # each later block of a downlink frame arrives bad (the Palm REBs)
UL_DROP = float(os.environ.get('UL_DROP', '0'))  # an uplink burst does not reach the base
UL_BAD = float(os.environ.get('UL_BAD', '0'))    # each later block of an uplink burst arrives bad (the base REBs)
LOSS = __import__('random').Random(int(os.environ.get('LOSS_SEED', '1')))
# Synthetic mobiles (FAKE_MANS=01ABCE,01ABCF): they answer the base as a Palm does: ACK an MRM
# with the RE bit (its seq), ACK an AKT (seq 0); FAKE_DELAY_MS after the frame
FAKE_MANS = {int(x, 16) for x in os.environ.get('FAKE_MANS', '').split(',') if x}
FAKE_DELAY = float(os.environ.get('FAKE_DELAY_MS', '50')) / 1000
fake_muted = set()
fake_rx = {}                # MAN -> MRMs received (new seqs)
fake_last_seq = {}

# Scripted loss, from <log dir>/loss.fifo, one rule a line, each used up by the frames it matches:
#   dl|ul drop [id=<hex>] [man=<hex>] [min=<blocks>] [n=<count>]   the frame does not arrive
#   dl|ul bad blocks=<i,j,..> [id=..] [man=..] [min=..] [n=..]  those blocks arrive bad
#   fake <MAN hex> mute|on                             a synthetic mobile stops/starts answering
loss_rules = []
loss_lock = threading.Lock()


def loss_rule(direction, fid, man, blocks=1):
    """The first rule for this frame (and use it up): None, ('drop',) or ('bad', {blocks})."""
    with loss_lock:
        for r in loss_rules:
            if r['dir'] != direction or r['n'] <= 0:
                continue
            if r.get('id') is not None and r['id'] != fid:
                continue
            if r.get('man') is not None and r['man'] != man:
                continue
            if blocks < r.get('min', 0):
                continue
            r['n'] -= 1
            return ('drop',) if r['what'] == 'drop' else ('bad', set(r['blocks']))
    return None


def loss_fifo_reader(path):
    while not stop.is_set():
        with open(path) as f:
            for line in f:
                w = line.split()
                if not w:
                    continue
                if w[0] == 'fake' and len(w) == 3:
                    (fake_muted.add if w[2] == 'mute' else fake_muted.discard)(int(w[1], 16))
                    log('loss.fifo: fake %s %s' % (w[1], w[2]))
                    continue
                if len(w) < 2 or w[0] not in ('dl', 'ul') or w[1] not in ('drop', 'bad'):
                    log('loss.fifo: bad rule %r' % line.strip())
                    continue
                r = {'dir': w[0], 'what': w[1], 'n': 1, 'blocks': []}
                for kv in w[2:]:
                    k, _, v = kv.partition('=')
                    if k in ('id', 'man'):
                        r[k] = int(v, 16)
                    elif k == 'min':
                        r['min'] = int(v)
                    elif k == 'n':
                        r['n'] = int(v)
                    elif k == 'blocks':
                        r['blocks'] = [int(x) for x in v.split(',')]
                with loss_lock:
                    loss_rules.append(r)
                log('loss.fifo: rule %s' % r)


def fake_answer(blocks):
    """A synthetic mobile's answer to a downlink frame for it (or None)."""
    b0 = blocks[0]
    man = int.from_bytes(b0[0:3], 'big')
    fid = b0[3] & 0x1F
    if man not in FAKE_MANS or man in fake_muted:
        return None
    if fid == 0x01 and b0[3] & 0x80:            # MRM, response required: ACK with its seq
        seq = b0[4] & 0x0F
        if fake_last_seq.get(man) != seq:
            fake_rx[man] = fake_rx.get(man, 0) + 1
        fake_last_seq[man] = seq
        log('fake %06X: MRM seq=%d (%d MRMs taken), ACK' % (man, seq, fake_rx[man]))
        return bytes([b0[0], b0[1], b0[2], 0x02, 0x10 | seq, 1]) + bytes(12)
    if fid == 0x11:                             # AKT: ACK seq 0
        log('fake %06X: AKT, ACK' % man)
        return bytes([b0[0], b0[1], b0[2], 0x02, 0x10, 1]) + bytes(12)
    return None

stop = threading.Event()
bursts = queue.Queue()
logf = None


def log(msg):
    line = '%8.3f %s' % (time.monotonic() - T0, msg)
    print(line, flush=True)
    logf.write(line + '\n')
    logf.flush()


def keep_file(path):
    """The file for a copy of the IQ in the pipe at path, or None without BRIDGE_KEEP_IQ."""
    return open(path.replace('.cf32', '.keep.cf32'), 'wb') if KEEP_IQ else None


def rx_writer(path):
    """Continuous base RX IQ: noise, with the uplink bursts added at the time each is sent. Bursts
    that overlap are summed, as on air: two mobiles sending at once collide."""
    rng = np.random.default_rng(2)
    chunk = FS // 50
    active = []         # [start sample, IQ]
    keep = keep_file(path)
    with open(path, 'wb', buffering=0) as f:
        time.sleep(RX_START_DELAY)
        t0, sent = time.monotonic(), 0
        while not stop.is_set():
            ahead = t0 + sent / FS - time.monotonic()
            if ahead > 0.03:
                time.sleep(ahead - 0.03)
            while not bursts.empty():
                b = bursts.get()
                start = sent + FS // 100
                if any(st < start + len(a) and start < st + len(a) for st, a in active):
                    log('UL burst overlaps another one on air: they collide')
                active.append([start, b])
                log('UL burst into the base RX pipe at sample %d (%.3f s of base time)' % (start, start / FS))
            n = chunk
            sig = (rng.normal(size=n) + 1j * rng.normal(size=n)) * 0.04
            for st, a in active:
                lo, hi = max(st, sent), min(st + len(a), sent + n)
                if lo < hi:
                    sig[lo - sent:hi - sent] += a[lo - st:hi - st]
            active = [x for x in active if x[0] + len(x[1]) > sent + n]
            sent += n
            data = sig.astype(np.complex64).tobytes()
            if keep:
                keep.write(data)
            try:
                f.write(data)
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


def downlink_reader(path, fifo):
    """The base's TX IQ from its pipe, decoded here (dldecode): frames -> 'mbx' into the emulator."""
    dec = dldecode.Decoder(FS)
    last_hdr_only = 0.0
    rest = b''
    keep = keep_file(path)
    with open(path, 'rb', buffering=0) as f:
        while not stop.is_set():
            raw = f.read(FS // 100 * 8)          # 10 ms of cf32
            if not raw:
                break
            if keep:
                keep.write(raw)
            # a pipe read need not end on a sample: keep the rest for the next one
            raw = rest + raw
            n = len(raw) // 8 * 8
            rest = raw[n:]
            iq = np.frombuffer(raw[:n], dtype=np.complex64)
            for fr in dec.feed(iq):
                if fr[0] == 'bad':
                    log('downlink frame (hdr %04x) with a bad primary block, not forwarded' % fr[1])
                    continue
                hdr, blocks, bad = fr
                if not blocks:
                    now = time.monotonic()
                    if now - last_hdr_only >= HDR_ONLY_MIN_GAP:
                        emu_cmd(fifo, 'mbx %04x' % hdr, DL_DELAY)
                        last_hdr_only = now
                    continue
                b0 = blocks[0]
                fid = b0[3] & 0x1F
                rule = loss_rule('dl', fid, int.from_bytes(b0[0:3], 'big'), len(blocks)) if fid not in (0x0E, 0x0F) else None
                if rule and rule[0] == 'drop':
                    log('DL frame id %02X MAN %06X blocks %d: DROPPED (loss.fifo)' % (
                        fid, int.from_bytes(b0[0:3], 'big'), len(blocks)))
                    continue
                if rule:
                    bad = bad | {i for i in rule[1] if 0 < i < len(blocks)}
                if int.from_bytes(b0[0:3], 'big') in FAKE_MANS:
                    a = fake_answer(blocks) if not bad else None
                    if a:
                        threading.Timer(FAKE_DELAY, emit_burst, ([a], 'fake')).start()
                    continue
                if fid not in (0x0E, 0x0F) and DL_DROP and LOSS.random() < DL_DROP:
                    log('DL frame id %02X MAN %06X blocks %d: DROPPED (DL_DROP)' % (
                        fid, int.from_bytes(b0[0:3], 'big'), len(blocks)))
                    continue
                if fid not in (0x0E, 0x0F) and DL_BAD:
                    bad = bad | {i for i in range(1, len(blocks)) if LOSS.random() < DL_BAD}
                emu_cmd(fifo, 'mbx %04x %s' % (hdr, ' '.join(b.hex() + ('!' if i in bad else '')
                                                           for i, b in enumerate(blocks))), DL_DELAY)
                if fid not in (0x0E, 0x0F):
                    log('DL -> emu: hdr %04x id %02X MAN %06X blocks %d%s  %s' % (
                        hdr, fid, int.from_bytes(b0[0:3], 'big'), len(blocks),
                        ' bad %s' % sorted(bad) if bad else '', b0.hex()))


def ul_inject_reader(path):
    """Uplink frames of other (synthetic) mobiles: each line written to the FIFO is the hex of one
    frame's blocks (link control + data, 18 bytes a block), sent as a burst at once."""
    while not stop.is_set():
        with open(path) as f:
            for line in f:
                h = line.strip().replace(' ', '')
                if not h:
                    continue
                data = bytes.fromhex(h)
                data += bytes(-len(data) % 18)
                emit_burst([data[i:i + 18] for i in range(0, len(data), 18)], 'inject')


def dl_inject_reader(path, fifo):
    """Downlink frames the base does not send (BKD, TST, ...), straight to the emulator: each line
    written to the FIFO is the frame header (4 hex digits: base, area, control flags) and the hex
    of its blocks (18 bytes each, without CRC)."""
    while not stop.is_set():
        with open(path) as f:
            for line in f:
                w = line.split()
                if not w:
                    continue
                hdr, data = int(w[0], 16), bytes.fromhex(''.join(w[1:]))
                data += bytes(-len(data) % 18)
                blocks = [data[i:i + 18] for i in range(0, len(data), 18)]
                emu_cmd(fifo, 'mbx %04x %s' % (hdr, ' '.join(b.hex() for b in blocks)))
                log('DL inject -> emu: hdr %04x id %02X MAN %06X blocks %d  %s' % (
                    hdr, blocks[0][3] & 0x1F, int.from_bytes(blocks[0][0:3], 'big'), len(blocks),
                    blocks[0].hex()) if blocks else 'DL inject -> emu: hdr %04x' % hdr)


def emit_burst(blocks, who='emu'):
    """One transmission's blocks -> coded burst into the base RX pipe (after UL_DELAY)."""
    stream = b''.join(blocks)
    rule = loss_rule('ul', blocks[0][3] & 0x1F, int.from_bytes(blocks[0][0:3], 'big'), len(blocks))
    if rule and rule[0] == 'drop':
        log('UL <- %s: %d blocks  id %02X MAN %06X: DROPPED (loss.fifo)' % (
            who, len(blocks), blocks[0][3] & 0x1F, int.from_bytes(blocks[0][0:3], 'big')))
        return
    if UL_DROP and LOSS.random() < UL_DROP:
        log('UL <- %s: %d blocks  id %02X MAN %06X: DROPPED (UL_DROP)' % (who,
            len(blocks), blocks[0][3] & 0x1F, int.from_bytes(blocks[0][0:3], 'big')))
        return
    bad = {i for i in range(1, len(blocks)) if UL_BAD and LOSS.random() < UL_BAD}
    if rule:
        bad |= {i for i in rule[1] if 0 < i < len(blocks)}
    burst = mkup.modulate(mkup.frame_bits(list(stream), bad))
    if UL_DELAY > 0:
        threading.Timer(UL_DELAY, bursts.put, (burst,)).start()
    else:
        bursts.put(burst)
    log('UL <- %s: %d blocks  id %02X MAN %06X%s  %s' % (who,
        len(blocks), blocks[0][3] & 0x1F, int.from_bytes(blocks[0][0:3], 'big'),
        ' bad %s' % sorted(bad) if bad else '', blocks[0].hex()))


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
                self.count = max(1, min(dldecode.MAX_BLOCKS, block[5]))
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


def emu_tx_reader(pipe, raw_log):
    """Emulator stderr (DSP shim): a transmission's blocks -> an uplink burst."""
    gather = TxGather()
    for line in pipe:
        if stop.is_set():
            break
        # only the protocol lines: the per-byte SPI/port/IRQ trace is ~4 MB a minute
        if line.startswith(('DSP ', 'NVPREF')) and not line.startswith(('DSP SPI', 'DSP CMD: 0x58 tune', 'DSP CMD: 0x05 get RSSI', 'DSP INJECT: dropped')):
            raw_log.write('%8.3f %s' % (time.monotonic() - T0, line))
        if 'DSP CMD: 0x59' in line:
            gather.reset()
        elif 'DSP TX BLOCK:' in line:
            gather.add(bytes.fromhex(line.split('DSP TX BLOCK:')[1].strip()[:36]))
        elif 'DSP TX ACK42' in line:
            log('emu: ' + line.strip())
        elif 'DSP INJECT: dropped' in line:
            log('emu: ' + line.strip())


def start_emu(image, env, out):
    """The emulator and its stderr reader; None if it does not answer its command line."""
    emu_out = os.path.join(out, 'emu.out')
    e = subprocess.Popen([os.path.join(PALM, 'cloudpilot-bin'), os.path.join(PALM, image),
                          '-d', os.environ.get('EMU_DEVICE', 'PalmVIIx')]
                         + os.environ.get('EMU_ARGS', '').split(),
                         cwd=PALM, env=env, stdin=subprocess.PIPE, stdout=open(emu_out, 'a'),
                         stderr=subprocess.PIPE, text=True, errors='replace', bufsize=1)
    threading.Thread(target=emu_tx_reader, args=(e.stderr, open(os.path.join(out, 'emu.err'), 'a')),
                     daemon=True).start()
    time.sleep(4)
    size = os.path.getsize(emu_out)
    # 'mbx' without arguments only prints its usage
    e.stdin.write('mbx\n')
    e.stdin.flush()
    for _ in range(EMU_START_WAIT * 10):
        if os.path.getsize(emu_out) > size:
            log('emulator up: pid %d, image %s' % (e.pid, image))
            return e
        if e.poll() is not None:
            break
        time.sleep(0.1)
    log('emulator pid %d did not answer within %d s' % (e.pid, EMU_START_WAIT))
    e.kill()
    e.wait()
    return None


def emu_launch_done(emu_out, size):
    """Whether the emulator reports an app launch done in its output after its first size bytes,
    within EMU_LAUNCH_WAIT s. A launch given while the Palm is still starting up can hang its
    command line for good."""
    for _ in range(EMU_LAUNCH_WAIT * 10):
        time.sleep(0.1)
        with open(emu_out, errors='replace') as f:
            f.seek(size)
            if 'app launched successfully' in f.read():
                return True
    return False


def emu_startup(fifo, emu_out):
    """The emulator commands of EMU_CMDS, 2 s apart; a launch is followed until it is done. The radio
    stack runs only while an app has the network open: Diagnostics by default."""
    for cmd in (c.strip() for c in os.environ.get('EMU_CMDS', 'launch Diagnostics').split(';')):
        if not cmd:
            continue
        size = os.path.getsize(emu_out)
        emu_cmd(fifo, cmd)
        log('emu CLI: ' + cmd)
        if cmd.startswith('launch '):
            log('emulator: app launched' if emu_launch_done(emu_out, size) else 'emulator: launch hung')
        else:
            time.sleep(2)


def emu_running(image, env, out):
    """The emulator, started at most twice; the bridge ends if it does not start."""
    emu = start_emu(image, env, out) or start_emu(image, env, out)
    if not emu:
        log('emulator did not start')
        sys.exit(1)
    return emu


def base_log_tail(path):
    """Show what the base decodes and answers."""
    keys = ('Gateway:', 'Access request', 'Base: sending', 'DTESERV', 'BORN', 'ACTIVE', 'Received:',
            'acknowledged', 'no ACK', 'NACK', 'TX MRM', 'bad blocks')
    while not os.path.exists(path) and not stop.is_set():
        time.sleep(0.1)
    with open(path, 'r', errors='replace') as f:
        while not stop.is_set():
            line = f.readline()
            if not line:
                time.sleep(0.05)
                continue
            line = re.sub(r'\x1b\[[0-9;]*m', '', line).strip()
            if any(k in line for k in keys):
                log('base: ' + line[:220])


def main():
    global T0, logf
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 120
    out = os.path.join(os.environ.get('BRIDGE_OUT_DIR', '.'), 'bridge-' + time.strftime('%Y%m%d-%H%M%S'))
    os.makedirs(out)
    T0 = time.monotonic()
    logf = open(os.path.join(out, 'bridge.log'), 'w')
    rx, tx = os.path.join(out, 'rx.cf32'), os.path.join(out, 'tx.cf32')
    os.mkfifo(rx)
    os.mkfifo(tx)
    # MAN 0x01ABCD: 0x0186A5 is the Palm.Net proxy's MAN (INetMgr.h), where INet sends to
    image = sys.argv[2] if len(sys.argv) > 2 else 'palm-viix-man01ABCD.img'
    subprocess.run([os.path.join(PALM, 'emu.sh'), 'xvfb'], check=True)
    env = dict(os.environ, DISPLAY=os.environ.get('EMU_DISPLAY', ':79'), SDL_AUDIODRIVER='dummy',
               PALM_MAN=os.environ.get('PALM_MAN', '0x01ABCD'), PALM_USER=os.environ.get('PALM_USER', 'palmuser'))
    emu = emu_running(image, env, out)
    fifo = emu.stdin

    threading.Thread(target=emu_startup, args=(fifo, os.path.join(out, 'emu.out')), daemon=True).start()

    inj = os.path.join(out, 'ul_inject.fifo')
    os.mkfifo(inj)
    threading.Thread(target=ul_inject_reader, args=(inj,), daemon=True).start()
    dinj = os.path.join(out, 'dl_inject.fifo')
    os.mkfifo(dinj)
    threading.Thread(target=dl_inject_reader, args=(dinj, fifo), daemon=True).start()
    lf = os.path.join(out, 'loss.fifo')
    os.mkfifo(lf)
    threading.Thread(target=loss_fifo_reader, args=(lf,), daemon=True).start()
    bases = []

    def start_base(n):
        """The base, its RX and TX pipes and its log; the pipe threads end when it does."""
        logname = 'base.log' if n == 1 else 'base-%d.log' % n
        threading.Thread(target=rx_writer, args=(rx,), daemon=True).start()
        b = subprocess.Popen(
            [M, '--no-config', '--headless', '-T', '-R', '--tx-channel', str(DL_CH), '--rx-channel', str(UL_CH),
             '--fbi', '4', '--base-id', '1', '--area-id', '1',
             '--sdr-rx-file', rx, '--sdr-file-format', 'cf32', '--sdr-samplerate', str(FS),
             '--sdr-file-centre', str(UL_HZ), '--sdr-file-pace', os.environ.get('BASE_PACE', 'real'),
             '--sdr-tx-file', tx, '-v', '6', '-v', 'date-ms']
            + os.environ.get('BASE_ARGS', '').split()
            + (['--gateway', os.environ.get('GATEWAY', '127.0.0.1:4061'),
                '--gateway-bind', os.environ.get('GATEWAY_BIND', '127.0.0.1:4060')]
               if os.environ.get('GATEWAY', '127.0.0.1:4061') != 'off' else []),
            stdout=open(os.path.join(out, logname), 'w'), stderr=subprocess.STDOUT)
        threading.Thread(target=downlink_reader, args=(tx, fifo), daemon=True).start()
        threading.Thread(target=base_log_tail, args=(os.path.join(out, logname),), daemon=True).start()
        bases.append(b)
        return b

    def base_ctl_reader(path):
        """base.fifo: 'restart [seconds]' stops the base and starts a new one (log base-N.log)
        after that many seconds (default 2), the emulator running on: a base that lost its state."""
        while not stop.is_set():
            with open(path) as f:
                for line in f:
                    w = line.split()
                    if not w or w[0] != 'restart':
                        continue
                    old = bases[-1]
                    old.terminate()
                    try:
                        old.wait(5)
                    except subprocess.TimeoutExpired:
                        old.kill()
                    log('base pid %d stopped' % old.pid)
                    time.sleep(float(w[1]) if len(w) > 1 else 2.0)
                    nb = start_base(len(bases) + 1)
                    log('base restarted: pid %d, log base-%d.log' % (nb.pid, len(bases)))

    ctl = os.path.join(out, 'base.fifo')
    os.mkfifo(ctl)
    threading.Thread(target=base_ctl_reader, args=(ctl,), daemon=True).start()
    base = start_base(1)
    log('bridge up: base pid %d, logs %s' % (base.pid, out))
    try:
        time.sleep(secs)
    except KeyboardInterrupt:
        pass
    # The base and the emulator are stopped while the pipe threads still serve them, so the base
    # can finish its exit (it may still read or write a pipe on the way); then the threads stop.
    for p in (bases[-1], emu):
        p.terminate()
    for p in (bases[-1], emu):
        try:
            p.wait(5)
        except subprocess.TimeoutExpired:
            p.kill()
    stop.set()
    log('bridge down')


if __name__ == '__main__':
    main()
