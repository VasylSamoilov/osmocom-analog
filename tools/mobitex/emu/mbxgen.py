#!/usr/bin/env python3
"""Generate Mobitex downlink frames as 'mbx' CLI lines for the CloudPilot Palm VIIx DSP emulation.

Frame contents follow osmocom-analog src/mobitex/mobitex.c (mobitex_tx_svp / mobitex_tx_fri /
mobitex_tx_silence) with its default options, so the emulated Palm sees what our base transmits.
Header word = base<<10 | area<<4 | cflags.

  ./mbxgen.py loop [seconds]   SVP/FRI cadence written to the emulator FIFO (default 60 s)
  ./mbxgen.py print            print one SVP1, SVP3, SVP6, FRI and Silence line
"""
import os
import sys
import time

BASE_ID, AREA_ID = 1, 1          # osmocom --base-id / --area-id (its defaults are 0)
FIFO = os.path.expanduser('~/.cache/palm-emu/cmd.fifo')

# osmocom main.c defaults
TXPOW, RSSI_PROC, RSSI_PERIOD, MAX_REP = 0, 1, 5, 3
SCAN_TIME, BAD_BASE, GOOD_BASE, BETTER_BASE, PRIO = 5, 9, 9, 5, 0
CYCLE_TIME, TIME_TO_NEXT, TRANS_TIME = 40, 39, 40     # --battery-saving medium
EVAL_CUR, EVAL_OTH, DSI = 60, 3, 0
RAND_SLOTS, FREE_SLOTS, MAX_ACCESS, SLOT_LENGTH, MAX_SPEECH = 5, 5, 1, 17, 0
REVISION_INFO = 0                # FRI byte 17
UPFREQ, DOFREQ = 0, 3981         # the SVP3 list's own entry as the base sends it for --tx-channel 3981
SVP1, SVP3, SVP6 = 1, 3, 6
CFLAGS_FREE_CYCLE = 4            # the FRI's header: a free cycle follows


def header(cflags):
    return (BASE_ID << 10) | (AREA_ID << 4) | (cflags & 0xF)


def link_control(dest, frame_id, seq, block_len, bytes_last):
    # osmocom mobitex_build_link_control
    return [(dest >> 16) & 0xFF, (dest >> 8) & 0xFF, dest & 0xFF,
            (frame_id & 0x1F) | (((bytes_last >> 4) & 1) << 5),
            (seq & 0xF) | ((bytes_last & 0xF) << 4),
            block_len & 0xFF]


def svp(svp_type, sweep=0):
    """An SVP frame; sweep: the SVP6's number (SVP6NUM, its low 4 bits)"""
    blocks = []
    b = link_control(0, 0x0F, 8, 1, 1) + [svp_type] + [0] * 11
    if svp_type in (SVP1, SVP3):
        b[7:18] = [TXPOW, 1 if RSSI_PROC else 0, RSSI_PERIOD, 9, MAX_REP, 0,
                   SCAN_TIME, BAD_BASE, GOOD_BASE, BETTER_BASE, PRIO]
    elif svp_type == SVP6:
        b[7:14] = [CYCLE_TIME, TIME_TO_NEXT, TRANS_TIME, EVAL_CUR, EVAL_OTH, 0,
                   (DSI & 0xF) << 4 | (sweep & 0xF)]
    elif svp_type in (2, 4):
        b[7:12] = [1, UPFREQ >> 8, UPFREQ & 0xFF, DOFREQ >> 8, DOFREQ & 0xFF]
    blocks.append(b)
    if svp_type == SVP3:   # osmocom: second block with own channel pair, block_len 2
        b[0:6] = link_control(0, 0x0F, 8, 2, 1)
        blocks.append([1, 0, UPFREQ >> 8, UPFREQ & 0xFF, DOFREQ >> 8, DOFREQ & 0xFF] + [0] * 12)
    return header(0), blocks


def fri():
    b = link_control(0, 0x0E, 8, 1, 17) + [0] * 12
    b[6:13] = [RAND_SLOTS, FREE_SLOTS, MAX_ACCESS, SLOT_LENGTH, MAX_SPEECH, 0, PRIO]
    b[17] = REVISION_INFO
    b[3] |= 0x46
    return header(CFLAGS_FREE_CYCLE), [b]


def silence():
    return header(2), []


def line(frame):
    hdr, blocks = frame
    return 'mbx %04X %s' % (hdr, ' '.join(bytes(b).hex().upper() for b in blocks))


def send(fifo, frame):
    fifo.write(line(frame) + '\n')
    fifo.flush()


SLOT_UNIT_S = 0.004              # a slot length unit: 32 bits at 8000 bit/s
CYCLE_UNIT_S = 0.25              # CYCLE_TIME counts these
SVP_INTERVAL_S = 0.5             # --svp-interval: an SVP1 this often between the SVP6s
SWEEP_FIRST_S = 1.0              # the first SVP6 this long after the start
LOOP_DEFAULT_S = 60


def loop(secs):
    """The base's cadence: an SVP1 and FRI every SVP_INTERVAL_S, and on the sweep grid (CYCLE_TIME) the
    SVP3 and the SVP6 instead (--svp3-period 1)"""
    free_cycle = max(FREE_SLOTS, RAND_SLOTS) * SLOT_LENGTH * SLOT_UNIT_S
    start = time.time()
    t_end = start + secs
    next_sweep = start + SWEEP_FIRST_S
    sweep = 0
    with open(FIFO, 'w') as fifo:
        while time.time() < t_end:
            if time.time() >= next_sweep:
                send(fifo, svp(SVP3))
                send(fifo, svp(SVP6, sweep))
                sweep += 1
                next_sweep += CYCLE_TIME * CYCLE_UNIT_S
            else:
                send(fifo, svp(SVP1))
            send(fifo, fri())
            time.sleep(free_cycle)
            send(fifo, silence())
            time.sleep(max(0.0, SVP_INTERVAL_S - free_cycle))


if __name__ == '__main__':
    args = sys.argv[1:]
    mode = args[0] if args else 'print'
    if mode == 'print':
        for f in (svp(SVP1), svp(SVP3), svp(SVP6), fri(), silence()):
            print(line(f))
    elif mode == 'loop':
        loop(float(args[1]) if len(args) > 1 else LOOP_DEFAULT_S)
