"""What Bramble keeps per handheld: its send queue, the datagrams in flight, and its state file
(spool/state/<MAN>.json)"""
import json
import os
import time
from dataclasses import dataclass
from typing import Optional

import rimproto as rp
from settings import DATAGRAM_ID_MAX, KEY_SERVICE, KEYS, PARTS_KEEP_S, SPOOL, TXID_MASK, log

REF_CLOCK_MAX = 0x3FFFFFFF      # reference ids from the clock stay in the handheld's 30-bit integers


@dataclass
class Outgoing:
    """An envelope for a handheld, waiting or in flight"""
    envelope: bytes
    what: str                   # for the log
    path: Optional[str]         # its inbox file, 'sb:<UID>', 'sbnote:<UIDs>' or 'pin:<MAN>'; None for a reply
    tries: int = 0              # times it came back
    not_before: float = 0.0     # waiting: not sent before this time
    sent: float = 0.0           # in flight: when it was sent


class Handheld:
    def __init__(self, man):
        self.man = man
        self.asm = rp.MdpAssembler(PARTS_KEEP_S)
        self.next_id = 1
        self.sending = {}       # datagram id -> inbox file
        self.retry = {}         # inbox file -> time it may be sent again
        self.refs = {}          # inbox file -> its reference id, kept for its tries until delivered
        self.outq = []          # Outgoing datagrams waiting
        self.inflight = {}      # datagram id -> Outgoing sent, not yet acknowledged
        self.hold = 0           # after a return: send nothing new before this time
        self.sb_sent = {}       # service book UID -> time sent, until acknowledged
        self.sb_notice = 0      # time the mail about new services was sent, until acknowledged
        self.web = {}           # browser connection id -> ippp.Connection
        self.txid = int(time.time()) & TXID_MASK
        self.state_file = state_file(man)
        self.state = self.load()

    def load(self):
        """The state file. A corrupt one is kept as <MAN>.json.bad, and the reference ids go on from
        the clock so that none given before it is given again."""
        try:
            with open(self.state_file) as f:
                state = json.load(f)
            if not isinstance(state, dict):
                raise ValueError('not an object')
        except OSError:
            return {}
        except ValueError as e:
            os.replace(self.state_file, self.state_file + '.bad')
            log('MAN %06X: state file unreadable (%s), kept as %s.bad'
                % (self.man, e, os.path.basename(self.state_file)))
            return {'next_ref': int(time.time()) % REF_CLOCK_MAX + 1}
        return state

    def save(self):
        """The state file replaced as a whole, never left half written"""
        os.makedirs(os.path.dirname(self.state_file), exist_ok=True)
        tmp = self.state_file + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(self.state, f)
        os.replace(tmp, self.state_file)

    def has_key(self):
        """It acknowledged the service record with its key"""
        return self.man in KEYS and KEY_SERVICE.decode() in self.state.get('service_books', [])

    def forget_service_book(self):
        """Its service records count as not given, so that they are sent again; the caller saves"""
        for k in ('service_books', 'service_book', 'key_in_use'):
            self.state.pop(k, None)
        self.sb_sent.clear()
        self.sb_notice = 0

    def note_key_use(self, encrypted):
        """Whether the last mail of a handheld with a key was encrypted: in its state file (key_in_use),
        and in the log when that changes and for every mail that was not"""
        if not encrypted:
            log('MAN %06X: WARNING: mail NOT encrypted, the handheld does not use its record with the key: '
                'accept the bold entry of its service book' % self.man)
        elif not self.state.get('key_in_use'):
            log('MAN %06X: mail encrypted, the handheld uses its record with the key' % self.man)
        if self.state.get('key_in_use') != encrypted:
            self.state['key_in_use'] = encrypted
            self.save()

    def new_datagram_id(self):
        did = self.next_id
        self.next_id = self.next_id % DATAGRAM_ID_MAX + 1
        return did

    def new_txid(self):
        self.txid = (self.txid + 1) & TXID_MASK
        return self.txid


def state_file(man):
    return os.path.join(SPOOL, 'state', '%06X.json' % man)


def load_state(man):
    """A handheld's state file, empty when there is none or it cannot be read"""
    try:
        with open(state_file(man)) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}
