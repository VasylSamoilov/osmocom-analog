"""Bramble's settings (from the environment, see bramble.py), its constants and its log"""
import datetime
import os
import socket

_l = os.environ.get('BRAMBLE_LISTEN', '127.0.0.1:4062')
LISTEN = (_l.rsplit(':', 1)[0], int(_l.rsplit(':', 1)[1]))
_b, _, _bp = os.environ.get('BRAMBLE_BASE', '127.0.0.1').partition(':')
BASE_HOST = socket.gethostbyname(_b)                    # only datagrams from here are the base's
BASE_PORT = int(_bp) if _bp else None                   # and from this port, if one is given
SPOOL = os.environ.get('BRAMBLE_SPOOL', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'spool'))
ADDRESS_BOOK = os.path.join(SPOOL, 'addressbook.txt')
MAN = int(os.environ.get('BRAMBLE_MAN', '0x0186BF'), 0)
REG_MAN = int(os.environ.get('BRAMBLE_REG_MAN', '0x018C0A'), 0)
REG_PORT = 3
SERVICE = os.environ.get('BRAMBLE_SERVICE', 'G101101').encode()
ALP_SERVICE = os.environ.get('BRAMBLE_ALP_SERVICE', 'A101101').encode()
ADDRESS_TYPES = int(os.environ.get('BRAMBLE_ADDRESS_TYPES', '0x1C1E'), 0)
IPPP_SERVICE = os.environ.get('BRAMBLE_IPPP_SERVICE', 'I101101').encode()
WEB = os.environ.get('BRAMBLE_WEB', '1') != "0"
GOWEB_HOME = os.environ.get('BRAMBLE_GOWEB_HOME', '')   # the start page of Go.Web; none: a page of our own
STORED = os.environ.get('BRAMBLE_STORED', '1') != '0'
DOMAIN = os.environ.get('BRAMBLE_DOMAIN', 'bramble.local')
FIND = os.environ.get('BRAMBLE_FIND', 'find')           # <this>@<domain> answers with address book entries
FIND_MAX = 10                                           # most entries in one answer
KEY_BYTES = 16


def _load_keys(directory):
    """({MAN: master key}, {MAN: address}) of the files <MAN>.key: 32 hex digits, then the handheld's
    e-mail address if it has one of its own"""
    keys, addresses = {}, {}
    for name in sorted(os.listdir(directory)) if directory else ():
        stem, ext = os.path.splitext(name)
        if ext != '.key':
            continue
        with open(os.path.join(directory, name), encoding='ascii') as f:
            words = f.read().split()
        try:
            man, key = int(stem, 16), bytes.fromhex(words.pop(0))
        except (ValueError, IndexError):
            man, key = 0, b''
        if len(key) != KEY_BYTES or key[:8] == key[8:] or words[1:]:    # equal halves: single DES
            raise SystemExit('%s: not "<32 hex digits> [address]" in a file <MAN>.key' % name)
        keys[man] = key
        if words:
            addresses[man] = words[0]
    return keys, addresses


KEYS, ADDRESSES = _load_keys(os.environ.get('BRAMBLE_KEYS', ''))
KEY_SERVICE = os.environ.get('BRAMBLE_KEY_SERVICE', 'G101102').encode()
KEY_NAME = b'B+1+1'     # <realm>+<key set>+<version>
HOOKS = os.environ.get('BRAMBLE_HOOKS', '')
HOOK_TIMEOUT = float(os.environ.get('BRAMBLE_HOOK_TIMEOUT', '60'))
HOOK_ROUTES = ('pager', 'phone', 'fax', 'voice')
FIRST = int(os.environ.get('BRAMBLE_FIRST', '2048'))    # bytes of a text sent at first; the rest by "More"
MORE_MAX = 2048                                         # most bytes one "More" answer carries
WINDOW = 4                                              # datagrams in flight per handheld
LOST_AFTER = 180                                        # s without acknowledgement: lost
RESENDS = 5                                             # resends of a returned datagram
RESEND_BASE_S = 5                                       # a returned datagram goes again after 5 s * 2^tries
RETRY_AFTER_S = 60                                      # s until an inbox mail not delivered goes again
SERVICE_BOOK_AGAIN_S = 120                              # s until an unacknowledged service book goes again
PARTS_KEEP_S = 300                                      # s a datagram may take for all its parts to come
WEB_IDLE_S = 300                                        # s a browser connection is kept without a datagram
SENT_KEEP = 100                                        # messages per handheld kept for "More" and replies
CT_DATA = 0x02          # MPAK class 0 (PSUBCOM), type 2 (DATA)
CT_HPDATA = 0x04        # MPAK class 0, type 4 (HPDATA)
DATAGRAM_ID_MAX = 127   # MDP datagram ids run 1..127
TXID_MASK = 0x7FFFFFFF
REF_MAX = 0x7FFFFFFF


def address_of(man):
    """A handheld's e-mail address"""
    return ADDRESSES.get(man, '%d@%s' % (man, DOMAIN))


def backoff(tries):
    return RESEND_BASE_S * 2 ** tries


def log(*a):
    print(datetime.datetime.now().strftime('%H:%M:%S'), *a, flush=True)
