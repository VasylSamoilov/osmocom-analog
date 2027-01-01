#!/usr/bin/env python3
"""synth.py SCENARIO OUT_DIR: the base against scripted synthetic terminals, no emulator.

The base runs as the bridge runs it (../bridge/mbxbridge.py: IQ through named pipes, real time, the
downlink decoded by dldecode.py, uplink bursts coded as a Palm codes them), without the gateway. The
terminals are MANs of the bridge's synthetic mobiles: each acknowledges every MRM and AKT to it unless
it is muted, and sends the MPAKs a scenario gives it as MRMs of their own. A scenario checks the
base's log and the MPAKs decoded on the downlink, prints each check with ok or FAILED and ends with
PASS (exit 0) or FAIL (exit 1). `synth.py list` names the scenarios. synth.sh runs them in a network
namespace of their own with a TUN device, for the scenario that needs --gateway-tun.
"""
import os
import re
import socket
import sys
import threading
import time
from typing import List, NamedTuple, Optional

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'bridge'))
sys.path.insert(0, os.path.join(HERE, '..', 'burstdec'))
import coding  # noqa: E402
import dldecode  # noqa: E402
import mbxbridge as bridge  # noqa: E402
import mkup  # noqa: E402
import numpy as np  # noqa: E402

TUN_DEVICE = os.environ.get('SYNTH_TUN', 'mbxs0')
BASE_UP_S = 4.0           # s from the start of the base to the first frame of a terminal
SEND_GAP_S = 1.0          # s between two MRMs of the scenario
WAIT_S = 30.0             # s a check waits for what it expects
QUIET_S = 6.0             # s a check that expects nothing waits
POLL_S = 0.1
STOP_WAIT_S = 5.0
SEQ_MAX = 14              # MRM sequence numbers 1 to 14
SLOT_S = 0.03             # s from the decoded end of an FRI to the terminal's burst in the free cycle
ANSWER_CLEAR_S = 0.3      # s after a terminal's answer before its next burst
ACK_WAIT_S = 2.0          # s a terminal waits for the ACK of its MRM
MAX_REP = 3               # repetitions of an MRM the base does not acknowledge

LC_BYTES = 6
LC_MRM_RE = 0x81          # an MRM, an answer wanted
LC_BYTES_LAST_HIGH = 0x20
LC_BYTES_LAST_HIGH_ADD = 16
LC_TYPE_MASK = 0x1F
FRAME_MRM = 0x01
NIBBLE = 4
NIBBLE_MASK = 0xF

# MPAK (MIS 7:7-7:24): sender, addressee, flags (traffic state in the top 3 bits), class and type
MPAK_HEADER = 8
MPAK_FLAGS = 6
MPAK_CLASS_TYPE = 7
MPAK_HPID = 11            # the higher protocol ID of an HPDATA MPAK, after the 3 time octets
TS_SHIFT = 5
FLAG_POSACK = 0x02
FLAG_MAILBOX = 0x01
TS_OK, TS_FROM_MAIL, TS_IN_MAIL, TS_NO_TRANSFER, TS_CONGEST = 0, 1, 2, 3, 5
CT_TEXT = 0x01
CT_HPDATA = 0x04
CT_BORN = 0xC6
CT_ACTIVE = 0xC7
CT_INACTIVE = 0xC8
CT_LIVE = 0xCA
CT_MODE = 0xD8
MODE_NORMAL = 0

SAMPLE_RATE = bridge.SAMPLE_RATE
DL_READ_BYTES = SAMPLE_RATE // 100 * np.dtype(np.complex64).itemsize   # 10 ms of cf32


class Mpak(NamedTuple):
    """An MPAK on the downlink to the terminal man"""
    at: float
    man: int
    data: bytes

    def sender(self):
        return int.from_bytes(self.data[0:3], 'big')

    def addressee(self):
        return int.from_bytes(self.data[3:6], 'big')

    def traffic_state(self):
        return self.data[MPAK_FLAGS] >> TS_SHIFT

    def class_type(self):
        return self.data[MPAK_CLASS_TYPE]


def man_bytes(man):
    return man.to_bytes(3, 'big')


def mpak(sender, addressee, flags, class_type, payload=b''):
    return man_bytes(sender) + man_bytes(addressee) + bytes([flags, class_type]) + bytes(payload)


def hpdata(sender, addressee, hpid, data, flags=0):
    return mpak(sender, addressee, flags, CT_HPDATA, bytes(3) + bytes([hpid]) + bytes(data))


def text(sender, addressee, flags, words):
    return mpak(sender, addressee, flags, CT_TEXT, bytes(3) + words.encode())


class Run:
    """One base, its pipes, its log, and the terminals' MPAKs and checks"""

    def __init__(self, out, base_args):
        self.out = out
        self.base_args = base_args
        self.base = None
        self.fifo = os.path.join(out, 'msg.fifo')
        self.log_path = os.path.join(out, 'base.log')
        self.log_seen = 0
        self.mpaks: List[Mpak] = []
        self.lock = threading.Lock()
        self.seq = {}
        self.failed = 0
        self.fri = threading.Condition()
        self.fri_count = 0
        self.answer_at = 0.0
        self.acks = threading.Condition()
        self.acked = []             # (MAN, seq) of the base's ACKs, in order

    def start(self, terminals):
        os.makedirs(self.out, exist_ok=True)
        bridge.BRIDGE_LOG.start = time.monotonic()
        bridge.BRIDGE_LOG.file = open(os.path.join(self.out, 'bridge.log'), 'w')
        bridge.FAKE_MANS = set(terminals)
        rx, tx = os.path.join(self.out, 'rx.cf32'), os.path.join(self.out, 'tx.cf32')
        for path in (rx, tx):
            if os.path.exists(path):
                os.unlink(path)
            os.mkfifo(path)
        os.environ['GATEWAY'] = 'off'
        os.environ['BASE_ARGS'] = ' '.join(['--fifo', self.fifo] + self.base_args)
        threading.Thread(target=bridge.rx_writer, args=(rx,), daemon=True).start()
        command = bridge.base_command(rx, tx)
        bridge.log('base: ' + ' '.join(command))
        self.base = bridge.subprocess.Popen(command, stdout=open(self.log_path, 'w'),
                                            stderr=bridge.subprocess.STDOUT)
        threading.Thread(target=self.downlink_reader, args=(tx,), daemon=True).start()
        time.sleep(BASE_UP_S)

    def stop(self):
        """Stops the base; returns its exit code (a signal is negative)"""
        if self.base.poll() is None:
            self.base.terminate()
            try:
                self.base.wait(STOP_WAIT_S)
            except bridge.subprocess.TimeoutExpired:
                self.base.kill()
                self.base.wait()
        bridge.stop.set()
        return self.base.returncode

    def downlink_reader(self, path):
        decoder = dldecode.Decoder(SAMPLE_RATE)
        rest = b''
        sample_bytes = np.dtype(np.complex64).itemsize
        with open(path, 'rb', buffering=0) as pipe:
            while not bridge.stop.is_set():
                raw = pipe.read(DL_READ_BYTES)
                if not raw:
                    break
                raw = rest + raw
                whole = len(raw) // sample_bytes * sample_bytes
                rest = raw[whole:]
                for frame in decoder.feed(np.frombuffer(raw[:whole], dtype=np.complex64)):
                    self.downlink_frame(frame)

    def downlink_frame(self, frame):
        if isinstance(frame, dldecode.BadFrame) or not frame.blocks or frame.bad:
            return
        blocks = frame.blocks
        lc = bridge.link_control(blocks[0])
        if lc.frame_type == bridge.FRAME_FRI:
            with self.fri:
                self.fri_count += 1
                self.fri.notify_all()
            return
        if lc.man not in bridge.FAKE_MANS:
            return
        if lc.frame_type == bridge.FRAME_ACK:
            with self.acks:
                self.acked.append((lc.man, lc.seq))
                self.acks.notify_all()
            return
        answer = bridge.fake_answer(blocks)
        if answer:
            self.answer_at = time.monotonic() + bridge.FAKE_DELAY
            threading.Timer(bridge.FAKE_DELAY, bridge.emit_burst, ([answer], 'synth')).start()
        if lc.frame_type != FRAME_MRM or (lc.man in bridge.fake_muted):
            return
        data = b''.join(blocks)
        bytes_last = (data[4] >> NIBBLE) + (LC_BYTES_LAST_HIGH_ADD if data[3] & LC_BYTES_LAST_HIGH else 0)
        end = coding.BLOCK_DATA_BYTES * (len(blocks) - 1) + bytes_last
        item = Mpak(time.monotonic(), lc.man, data[LC_BYTES:end])
        with self.lock:
            if not any(old.man == item.man and old.data == item.data and item.at - old.at < WAIT_S
                       for old in self.mpaks):
                self.mpaks.append(item)
        bridge.log('MPAK to %06X: %s' % (lc.man, item.data.hex()))

    def free_cycle(self):
        """Waits for the free cycle of the next FRI that comes after the terminals' last answer"""
        while True:
            with self.fri:
                count = self.fri_count
                if not self.fri.wait_for(lambda count=count: self.fri_count > count, WAIT_S):
                    bridge.log('no FRI within %.0f s' % WAIT_S)
                    return
            if time.monotonic() > self.answer_at + ANSWER_CLEAR_S:
                time.sleep(SLOT_S)
                return

    def acked_since(self, count, man, seq, timeout):
        """Whether the base acknowledges seq of man in an ACK after the first count ones, within timeout"""
        with self.acks:
            return self.acks.wait_for(lambda: (man, seq) in self.acked[count:], timeout)

    def send(self, man, data):
        """An MRM of the terminal man with this MPAK, as one burst in a free cycle, sent again as a
        terminal does until the base acknowledges it, at most MAX_REP times more"""
        seq = self.seq.get(man, 0) % SEQ_MAX + 1
        self.seq[man] = seq
        length = LC_BYTES + len(data)
        blocks = (length + coding.BLOCK_DATA_BYTES - 1) // coding.BLOCK_DATA_BYTES
        bytes_last = length - coding.BLOCK_DATA_BYTES * (blocks - 1)
        type_byte = LC_MRM_RE | (LC_BYTES_LAST_HIGH if bytes_last & LC_BYTES_LAST_HIGH_ADD else 0)
        control = bytes([type_byte, ((bytes_last & NIBBLE_MASK) << NIBBLE) | seq, blocks])
        for _ in range(1 + MAX_REP):
            self.free_cycle()
            with self.acks:
                count = len(self.acked)
            bridge.emit_burst(bridge.split_blocks(man_bytes(man) + control + data), 'synth')
            if self.acked_since(count, man, seq, ACK_WAIT_S):
                break
        time.sleep(SEND_GAP_S)

    def register(self, man):
        """ACTIVE, then MODE normal (express mode: no battery saving schedule)"""
        self.send(man, mpak(man, 1, 0, CT_ACTIVE, bytes(4)))
        self.send(man, mpak(man, 1, 0, CT_MODE, bytes([MODE_NORMAL])))

    def order(self, line):
        with open(self.fifo, 'w') as fifo:
            fifo.write(line + '\n')
        bridge.log('order: ' + line)

    def mute(self, man, muted):
        (bridge.fake_muted.add if muted else bridge.fake_muted.discard)(man)

    def log_wait(self, pattern, timeout=WAIT_S) -> Optional[str]:
        """The first base log line after the last one found that matches, None after timeout"""
        regex = re.compile(pattern)
        end = time.monotonic() + timeout
        while True:
            with open(self.log_path, errors='replace') as log:
                lines = log.read().splitlines()
            for index in range(self.log_seen, len(lines)):
                if regex.search(lines[index]):
                    self.log_seen = index + 1
                    return lines[index]
            if time.monotonic() > end:
                return None
            time.sleep(POLL_S)

    def mpak_wait(self, match, timeout=WAIT_S, since=0.0) -> Optional[Mpak]:
        end = time.monotonic() + timeout
        while True:
            with self.lock:
                for item in self.mpaks:
                    if item.at >= since and match(item):
                        return item
            if time.monotonic() > end:
                return None
            time.sleep(POLL_S)

    def check(self, name, good):
        print('%-72s %s' % (name, 'ok' if good else 'FAILED'), flush=True)
        bridge.log('check %s: %s' % (name, 'ok' if good else 'FAILED'))
        if not good:
            self.failed += 1


def returned(man, sender, addressee, traffic_state, class_type=None):
    """A matcher: an MPAK to man from sender to addressee in that traffic state"""
    def match(item):
        return (item.man == man and item.sender() == sender and item.addressee() == addressee
                and item.traffic_state() == traffic_state
                and (class_type is None or item.class_type() == class_type))
    return match


def of_type(man, class_type):
    """A matcher: any MPAK of that class and type to man"""
    return lambda item: item.man == man and item.class_type() == class_type


# ---- scenarios ----

TERMINAL_A = 0x00002A
TERMINAL_B = 0x00002B
TERMINAL_C = 0x00002C
TERMINAL_D = 0x00002D
UNKNOWN_MAN = 0x0A0B0C      # no terminal: HPDATA to it with --gateway-tun may be the Palm's CUDP
UNKNOWN_MAN_TCP = 0x0A0B0D  # others, one per datagram: the host may answer to that MAN, which then
UNKNOWN_MAN_SHORT = 0x0A0B0E  # has an entry and is no longer unknown
HPID_MTP1 = 3
HPID_TWO_WAY = 4
HPID_TWELVE = 12
HPID_SIXTY_FOUR = 64        # the CUDP version flag alone, here with a header length of 1 (0x11)
HPID_ARTOUR = 0x93
CUDP_SHORT = 0x80
CUDP_PROTOCOL = 0x10
IP_TCP = 6
SHORT_PORT = b'\x04\x00'
# long enough for the fields the flags 0x04 and 0x0C would name, and for the ports after them
HPDATA_BYTES = bytes(range(0x11, 0x21))
NETWORK_MAN = 1


def scenario_hpid(run):
    """HPDATA to a MAN that is no terminal while --gateway-tun is open: only the Palm's CUDP form
    goes to the TUN device, any other higher protocol ID back to the sender with NO_TRANSFER."""
    born = mkup.esn_code(mkup.ESN).to_bytes(4, 'big')
    back = returned(TERMINAL_A, TERMINAL_A, UNKNOWN_MAN, TS_NO_TRANSFER, CT_HPDATA)
    run.start([TERMINAL_A])
    run.send(TERMINAL_A, mpak(TERMINAL_A, NETWORK_MAN, 0, CT_BORN, born))
    run.check('BORN acknowledged', run.log_wait(r'BORN from MAN=00002A') is not None)
    for hpid in (HPID_ARTOUR, HPID_MTP1, HPID_TWO_WAY, HPID_TWELVE, HPID_SIXTY_FOUR):
        start = time.monotonic()
        run.send(TERMINAL_A, hpdata(TERMINAL_A, UNKNOWN_MAN, hpid, HPDATA_BYTES))
        found = run.mpak_wait(lambda item, hpid=hpid: back(item) and item.data[MPAK_HPID] == hpid,
                              since=start)
        run.check('HPID %d back to the sender with NO_TRANSFER' % hpid, found is not None)
    start = time.monotonic()
    run.send(TERMINAL_A, hpdata(TERMINAL_A, UNKNOWN_MAN_SHORT, CUDP_SHORT, SHORT_PORT + b'ctp'))
    line = run.log_wait(r'IP protocol 17, 31 bytes from MAN=00002A to 10\.10\.11\.14, to the host')
    run.check('CUDP short form to the host', line is not None)
    run.send(TERMINAL_A, hpdata(TERMINAL_A, UNKNOWN_MAN_TCP, CUDP_PROTOCOL, bytes([IP_TCP]) + bytes(20)))
    line = run.log_wait(r'IP protocol 6, 40 bytes from MAN=00002A to 10\.10\.11\.13, to the host')
    run.check('CUDP flags 0x10 (TCP) to the host', line is not None)
    found = run.mpak_wait(lambda item: item.man == TERMINAL_A and item.traffic_state() == TS_NO_TRANSFER
                          and item.class_type() == CT_HPDATA, timeout=QUIET_S, since=start)
    run.check('no CUDP payload returned', found is None)


FAIL_WAIT_S = 120.0         # s for MAX_REP transmissions to a terminal that does not answer
CT_DIE = 0xC9
DIE_HELD_BACK = r'WARNING: DIE to MAN=00002B not sent'
FLAG_EXTERN = 0x20          # the external flag in the class and type octet
TERM_SERVER = ('127.0.0.1', 4062)
TERM_MAN = 0x0186BF
KIND_TERM = 0x50            # datagram: kind, terminal MAN, gateway MAN, class and type, payload
TERM_PAYLOAD_MIN = bytes(3)   # the base drops a datagram with a shorter payload


def live_die_refused(run, server):
    """A DIE is held back from the FIFO and from the terminal gateway's server"""
    run.order('DIE 2B')
    run.check('DIE from the FIFO not sent', run.log_wait(DIE_HELD_BACK) is not None)
    _, base = server.recvfrom(1)
    mans = TERMINAL_B.to_bytes(3, 'big') + TERM_MAN.to_bytes(3, 'big')
    for name, class_type in (('', CT_DIE), (' with the external flag', CT_DIE | FLAG_EXTERN)):
        server.sendto(bytes([KIND_TERM]) + mans + bytes([class_type]) + TERM_PAYLOAD_MIN, base)
        run.check('DIE%s from the gateway not sent' % name, run.log_wait(DIE_HELD_BACK) is not None)


def scenario_die(run):
    """With MOBITEX_ALLOW_DIE=1 a DIE ordered on the FIFO goes to the terminal"""
    os.environ['MOBITEX_ALLOW_DIE'] = '1'
    run.start([TERMINAL_B])
    run.register(TERMINAL_B)
    run.check('ACTIVE registered', run.log_wait(r'ACTIVE from MAN=00002B') is not None)
    start = time.monotonic()
    run.order('DIE 2B')
    run.check('DIE sent', run.mpak_wait(of_type(TERMINAL_B, CT_DIE), since=start) is not None)


def scenario_live(run):
    """Without the mailbox subscription (--mailbox 0): ACTIVE alone gets no LIVE (MIS dialogue 16.3);
    a LIVE ordered while the terminal is inactive, or one that fails MAX_REP to a terminal not heard
    yet, waits in the mailbox and goes out FROM_MAIL when the terminal is heard again (MIS L16221-16224,
    dialogue L18799-18801). A DIE is not sent by default."""
    os.environ.pop('MOBITEX_ALLOW_DIE', None)
    live = returned(TERMINAL_B, NETWORK_MAN, TERMINAL_B, TS_FROM_MAIL, CT_LIVE)
    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(TERM_SERVER)
    server.settimeout(WAIT_S)
    run.start([TERMINAL_B, TERMINAL_C])
    start = time.monotonic()
    run.register(TERMINAL_B)
    run.check('ACTIVE registered', run.log_wait(r'ACTIVE from MAN=00002B') is not None)
    run.check('no LIVE for ACTIVE', run.mpak_wait(of_type(TERMINAL_B, CT_LIVE), QUIET_S, start) is None)
    run.send(TERMINAL_B, mpak(TERMINAL_B, NETWORK_MAN, 0, CT_INACTIVE))
    run.check('INACTIVE', run.log_wait(r'MAN=00002B inactive') is not None)
    run.order('LIVE 2B')
    line = run.log_wait(r'MPAK from MAN=000001 to MAN=00002B \(8 bytes\) put in the mailbox')
    run.check('LIVE to the inactive terminal kept in the mailbox', line is not None)
    live_die_refused(run, server)
    start = time.monotonic()
    run.register(TERMINAL_B)
    run.check('LIVE from the mailbox at ACTIVE', run.mpak_wait(live, since=start) is not None)
    run.check('no DIE at ACTIVE', run.mpak_wait(of_type(TERMINAL_B, CT_DIE), QUIET_S, start) is None)
    run.mute(TERMINAL_C, True)
    run.order('LIVE 2C')
    run.check('LIVE to a terminal not heard fails MAX_REP',
              run.log_wait(r'MPAK to MAN=00002C failed', FAIL_WAIT_S) is not None)
    line = run.log_wait(r'MPAK from MAN=000001 to MAN=00002C \(8 bytes\) put in the mailbox')
    run.check('that LIVE kept in the mailbox', line is not None)
    run.mute(TERMINAL_C, False)
    start = time.monotonic()
    run.register(TERMINAL_C)
    found = run.mpak_wait(returned(TERMINAL_C, NETWORK_MAN, TERMINAL_C, TS_FROM_MAIL, CT_LIVE), since=start)
    run.check('that LIVE from the mailbox at ACTIVE', found is not None)


SUBSCRIPTION = 0x0F0001    # a personal subscription, logged in nowhere
ALL_TERMINALS = 0x000007   # the All Terminals group
MAILBOX_ARGS = ['--mailbox-time', '0.75', '--mobile-queue', '2',
                '--subscription', '0F0001:secret']
MAILBOX_TIME_S = 45.0       # s: the mailbox time of MAILBOX_ARGS
EXPIRY_WAIT_S = 90.0        # s: the mailbox time and the return
TEXT_AT = MPAK_HEADER + 3   # the text of a TEXT MPAK, after the time stamp


def text_back(man, addressee, traffic_state, words, posack=False):
    """A matcher: the TEXT man sent to addressee with these words, back to man in that traffic state"""
    match = returned(man, man, addressee, traffic_state, CT_TEXT)
    return lambda item: (match(item) and item.data[TEXT_AT:] == words.encode()
                         and bool(item.data[MPAK_FLAGS] & FLAG_POSACK) == posack)


def mailbox_inactive(run):
    """A TEXT with MAILBOX_F and POSACK_F to an inactive terminal: IN_MAIL to the sender, FROM_MAIL to
    the addressee at its ACTIVE, then the positive acknowledgement FROM_MAIL (MIS dialogue 10.3)"""
    flags = FLAG_MAILBOX | FLAG_POSACK
    run.send(TERMINAL_B, mpak(TERMINAL_B, NETWORK_MAN, 0, CT_INACTIVE))
    run.check('B inactive', run.log_wait(r'MAN=00002B inactive') is not None)
    start = time.monotonic()
    run.send(TERMINAL_A, text(TERMINAL_A, TERMINAL_B, flags, 'mailbox'))
    found = run.mpak_wait(text_back(TERMINAL_A, TERMINAL_B, TS_IN_MAIL, 'mailbox', True), since=start)
    run.check('IN_MAIL copy to the sender', found is not None)
    start = time.monotonic()
    run.register(TERMINAL_B)
    found = run.mpak_wait(lambda item: item.man == TERMINAL_B and item.sender() == TERMINAL_A
                          and item.traffic_state() == TS_FROM_MAIL and item.data[TEXT_AT:] == b'mailbox',
                          since=start)
    run.check('FROM_MAIL to the addressee at its ACTIVE', found is not None)
    found = run.mpak_wait(text_back(TERMINAL_A, TERMINAL_B, TS_FROM_MAIL, 'mailbox', True), since=start)
    run.check('positive acknowledgement FROM_MAIL to the sender', found is not None)


def mailbox_not_heard(run):
    """A TEXT with MAILBOX_F to a terminal not heard yet and to a subscription logged in nowhere:
    IN_MAIL to the sender; the terminal gets it FROM_MAIL when it sends ACTIVE. Without MAILBOX_F
    the subscription's goes back NO_TRANSFER."""
    start = time.monotonic()
    run.send(TERMINAL_A, text(TERMINAL_A, TERMINAL_C, FLAG_MAILBOX, 'later'))
    found = run.mpak_wait(text_back(TERMINAL_A, TERMINAL_C, TS_IN_MAIL, 'later'), since=start)
    run.check('IN_MAIL copy for a terminal not heard yet', found is not None)
    start = time.monotonic()
    run.register(TERMINAL_C)
    found = run.mpak_wait(lambda item: item.man == TERMINAL_C and item.traffic_state() == TS_FROM_MAIL
                          and item.data[TEXT_AT:] == b'later', since=start)
    run.check('FROM_MAIL to that terminal at its ACTIVE', found is not None)
    start = time.monotonic()
    run.send(TERMINAL_A, text(TERMINAL_A, SUBSCRIPTION, FLAG_MAILBOX, 'psub'))
    found = run.mpak_wait(text_back(TERMINAL_A, SUBSCRIPTION, TS_IN_MAIL, 'psub'), since=start)
    run.check('IN_MAIL copy for a subscription logged in nowhere', found is not None)
    run.send(TERMINAL_A, text(TERMINAL_A, SUBSCRIPTION, 0, 'psub2'))
    found = run.mpak_wait(text_back(TERMINAL_A, SUBSCRIPTION, TS_NO_TRANSFER, 'psub2'), since=start)
    run.check('NO_TRANSFER for it without MAILBOX_F', found is not None)


def mailbox_group(run):
    """A TEXT with MAILBOX_F to the All Terminals group goes back NO_TRANSFER as before (no group
    entry for a mobile's MPAK) and leaves the group working: a FIFO text to MAN 7 still goes out"""
    start = time.monotonic()
    run.send(TERMINAL_A, text(TERMINAL_A, ALL_TERMINALS, FLAG_MAILBOX, 'group'))
    found = run.mpak_wait(text_back(TERMINAL_A, ALL_TERMINALS, TS_NO_TRANSFER, 'group'), since=start)
    run.check('TEXT with MAILBOX_F to MAN 7 back NO_TRANSFER', found is not None)
    start = time.monotonic()
    run.order('7,network')
    found = run.mpak_wait(lambda item: item.man == ALL_TERMINALS and item.data[TEXT_AT:] == b'network',
                          since=start)
    run.check('FIFO text to MAN 7 still sent', found is not None)


def mailbox_expiry(run):
    """A TEXT kept in the mailbox past the mailbox time goes back to the sender NO_TRANSFER"""
    start = time.monotonic()
    run.send(TERMINAL_A, text(TERMINAL_A, TERMINAL_D, FLAG_MAILBOX, 'expires'))
    found = run.mpak_wait(text_back(TERMINAL_A, TERMINAL_D, TS_IN_MAIL, 'expires'), since=start)
    run.check('IN_MAIL copy for the mailbox that expires', found is not None)
    found = run.mpak_wait(text_back(TERMINAL_A, TERMINAL_D, TS_NO_TRANSFER, 'expires'), EXPIRY_WAIT_S, start)
    run.check('NO_TRANSFER to the sender when the mailbox time is over',
              found is not None and found.at - start >= MAILBOX_TIME_S)


def mailbox_failures(run):
    """Three TEXTs to a terminal that stopped answering, with room for two: CONGEST for the third,
    NO_TRANSFER after MAX_REP for the first, both back to the sending terminal"""
    run.mute(TERMINAL_B, True)
    start = time.monotonic()
    for words in ('one', 'two', 'three'):
        run.send(TERMINAL_A, text(TERMINAL_A, TERMINAL_B, 0, words))
    found = run.mpak_wait(text_back(TERMINAL_A, TERMINAL_B, TS_CONGEST, 'three'), since=start)
    run.check('CONGEST to the sender at a full queue', found is not None)
    found = run.mpak_wait(text_back(TERMINAL_A, TERMINAL_B, TS_NO_TRANSFER, 'one'), FAIL_WAIT_S, start)
    run.check('NO_TRANSFER to the sender after MAX_REP', found is not None)


def scenario_mailbox(run):
    """Mobile-originated MPAKs: the mailbox for a terminal that is inactive or not heard
    yet and for a subscription logged in nowhere, with the IN_MAIL copy and the positive
    acknowledgement after the mailbox; and the later returns to the sending terminal: CONGEST,
    NO_TRANSFER after MAX_REP, NO_TRANSFER at mailbox expiry (MASC L6270-6275, L6369-6390,
    L9888-9916; MIS L13398-13419)."""
    run.start([TERMINAL_A, TERMINAL_B, TERMINAL_C, TERMINAL_D, ALL_TERMINALS])
    run.register(TERMINAL_A)
    run.register(TERMINAL_B)
    run.check('A and B registered', run.log_wait(r'ACTIVE from MAN=00002B') is not None)
    mailbox_inactive(run)
    mailbox_not_heard(run)
    mailbox_group(run)
    mailbox_expiry(run)
    mailbox_failures(run)


SCENARIOS = {
    'die': (scenario_die, []),
    'hpid': (scenario_hpid, ['--gateway-tun', TUN_DEVICE]),
    'live': (scenario_live, ['--mailbox', '0', '--gateway-term', '%s:%d' % TERM_SERVER,
                             '--gateway-term-man', '0x%06X' % TERM_MAN]),
    'mailbox': (scenario_mailbox, MAILBOX_ARGS),
}


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in SCENARIOS:   # noqa: PLR2004 (the scenario argument)
        print('usage: synth.py SCENARIO OUT_DIR; scenarios: ' + ' '.join(SCENARIOS))
        return 0 if len(sys.argv) > 1 and sys.argv[1] == 'list' else 2
    name = sys.argv[1]
    function, base_args = SCENARIOS[name]
    run = Run(os.path.join(sys.argv[2], name), base_args)
    try:
        function(run)
    finally:
        code = run.stop()
    run.check('base exit code 0 (got %s)' % code, code == 0)
    print('%s: %s' % (name, 'PASS' if not run.failed else 'FAIL'))
    return 1 if run.failed else 0


if __name__ == '__main__':
    sys.exit(main())
