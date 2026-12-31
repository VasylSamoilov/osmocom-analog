"""RMP, the datagram layer under CTP (docs/mobitex/10-ctp.md section 2): each datagram starts with
F(1) last, U sequence number, ALIGN. A request longer than one datagram comes as datagrams 0..n, all
but the last with last = 0, each request on a socket of its own; a response is cut the same way."""
import logging
import time
from dataclasses import dataclass, field
from typing import Dict, Optional

from bitstream import BitReader, BitWriter

DATAGRAM_MAX = 512            # bytes per datagram, the header included
PARTS_TIMEOUT_S = 60.0        # parts of a request still incomplete after this are dropped
PARTS_MAX = 128               # datagrams of one request, about 60 KB

log = logging.getLogger('elaine')


def header(last, seq):
    writer = BitWriter()
    writer.put(1 if last else 0, 1)
    writer.uintv(seq)
    writer.align()
    return writer.getvalue()


def split(ctp):
    """One CTP response as RMP datagrams (seq 0.., the last flag on the final one), each <= DATAGRAM_MAX"""
    datagrams, seq, position = [], 0, 0
    while True:
        room = DATAGRAM_MAX - len(header(False, seq))
        last = position + room >= len(ctp)
        datagrams.append(header(last, seq) + ctp[position:position + room])
        position += room
        seq += 1
        if last:
            return datagrams


@dataclass
class _Parts:
    """The datagrams of one request received so far"""
    time: float
    payloads: Dict[int, bytes] = field(default_factory=dict)
    last: Optional[int] = None          # the sequence number of the last datagram, once it came

    def missing(self):
        """The sequence numbers still missing, None while the last datagram has not come"""
        if self.last is None:
            return None
        return [seq for seq in range(self.last + 1) if seq not in self.payloads]


class Reassembly:
    """Requests of several datagrams, per (MAN, Palm port)"""

    def __init__(self):
        self.pending = {}

    def _drop_stale(self, now):
        for key in [k for k, parts in self.pending.items() if now - parts.time > PARTS_TIMEOUT_S]:
            log.info('  RMP: parts of a request from MAN=%06X port %d dropped (incomplete after %d s): '
                     'seq %s', key[0], key[1], PARTS_TIMEOUT_S, sorted(self.pending[key].payloads))
            del self.pending[key]

    def collect(self, man, palm_port, datagram):
        """The whole request (as one datagram: last = 1, seq 0) once all its parts are here, else None"""
        reader = BitReader(datagram)
        last, seq = reader.bit(), reader.uintv()
        payload = reader.rest()
        if seq >= PARTS_MAX:
            log.info('  RMP: datagram seq %d from MAN=%06X port %d dropped, a request has at most %d',
                     seq, man, palm_port, PARTS_MAX)
            return None
        now = time.time()
        self._drop_stale(now)
        key = (man, palm_port)
        if last and seq == 0 and key not in self.pending:
            return datagram
        parts = self.pending.setdefault(key, _Parts(now))
        parts.time = now
        parts.payloads[seq] = payload
        if last:
            parts.last = seq
        missing = parts.missing()
        if missing is None or missing:
            log.info('  RMP: part seq %d%s of a request from MAN=%06X port %d, waiting for %s', seq,
                     ' (last)' if last else '', man, palm_port,
                     'the last one' if missing is None else 'seq ' + ','.join(str(i) for i in missing))
            return None
        whole = b''.join(parts.payloads[i] for i in range(parts.last + 1))
        del self.pending[key]
        log.info('  RMP: request from MAN=%06X port %d complete, %d datagrams, %d bytes',
                 man, palm_port, len(parts.payloads), len(whole))
        return header(True, 0) + whole
