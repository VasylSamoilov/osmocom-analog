"""Bramble's datagrams to a handheld: through the base as DATA MPAKs, at most WINDOW in flight, sent again
when the network returns them, given up when never acknowledged"""
import os
import time

import rimproto as rp
from handheld import Outgoing
from settings import (CT_DATA, KEY_NAME, KEY_SERVICE, KEYS, LOST_AFTER, MAN, RESENDS, RETRY_AFTER_S, SERVICE,
                      SPOOL, STORED, WINDOW, backoff, log)

MPAK_TO_BASE = 0x50     # the first byte of an MPAK datagram between Bramble and the base
RETURNED_DELIVERED = 0x08
RETURNED_STATE = 0x07
STATE_IN_MAILBOX = 2    # traffic state: the network keeps the MPAK in the mobile's mailbox
MDP_ID_OFFSET = 3       # the datagram id in a returned MPAK's data (after the 3 bytes of the MPAK head)


class Delivery:
    """The datagrams to the handheld (a part of Bramble)"""

    def send_mpak(self, man, data, sender=MAN):
        if not self.base:
            log('no base yet, MPAK for %06X not sent' % man)
            return
        self.sock.sendto(bytes([MPAK_TO_BASE]) + man.to_bytes(3, 'big') + sender.to_bytes(3, 'big') +
                         bytes([CT_DATA]) + b'\0\0\0' + data, self.base)

    def delivered(self, man, fn):
        d = os.path.join(SPOOL, 'delivered', '%06X' % man)
        os.makedirs(d, exist_ok=True)
        os.replace(fn, os.path.join(d, os.path.basename(fn)))

    def send_datagram(self, h, g, what, path=None):
        """An envelope as one datagram (acknowledgement asked) in MDP parts. At most WINDOW
        datagrams are in flight to a handheld; the rest wait for acknowledgements."""
        h.outq.append(Outgoing(g, what, path))
        self.pump(h)

    def send_cmime(self, h, content, what, path=None):
        if h.has_key():
            service, body = KEY_SERVICE, rp.container_build(content, key=KEYS[h.man], key_name=KEY_NAME)
        else:
            service, body = SERVICE, rp.container_build(content, STORED)
        g = rp.gme_build(h.new_txid(), body, [(rp.GME_TAG_GATEWAY, service)])
        self.send_datagram(h, g, what, path)

    def pump(self, h):
        now = time.time()
        if now < h.hold:
            return
        while len(h.inflight) < WINDOW:
            item = next((x for x in h.outq if x.not_before <= now), None)
            if item is None:
                return
            h.outq.remove(item)
            g, what, path = item.envelope, item.what, item.path
            did = h.new_datagram_id()
            h.sending.pop(did, None)
            h.inflight.pop(did, None)
            parts = rp.mdp_build(did, g, ack=True)
            if path:
                h.sending[did] = path
            h.inflight[did] = Outgoing(g, what, path, item.tries, sent=now)
            log('MAN %06X: %s as datagram %d (%d bytes, %d parts)' % (h.man, what, did, len(g), len(parts)))
            for part in parts:
                self.send_mpak(h.man, part)

    def tick(self):
        """Datagrams never acknowledged count as lost after LOST_AFTER s (a mail goes again
        from the inbox, a service book with the next contact, anything else is dropped)."""
        now = time.time()
        for h in list(self.hh.values()):
            for did, item in list(h.inflight.items()):
                if now - item.sent < LOST_AFTER:
                    continue
                del h.inflight[did]
                f = h.sending.pop(did, None)
                log('MAN %06X: %s (datagram %d) not acknowledged, given up' % (h.man, item.what, did))
                if f and f.startswith('sb:'):
                    h.sb_sent.pop(f[3:], None)
                elif f and not f.startswith('pin:'):
                    h.retry[f] = now + RETRY_AFTER_S
            self.expire_browser(h, now)
            self.pump(h)

    def returned(self, flags, man, _ct, pl):
        """The network gave back one of our MPAKs: not delivered (send the mail again in a
        minute), or a copy (in the mailbox, or delivered)."""
        ts = flags & RETURNED_STATE
        log('MAN %06X: our MPAK came back (traffic state %d%s)'
            % (man, ts, ', delivered' if flags & RETURNED_DELIVERED else ''))
        if flags & RETURNED_DELIVERED or ts == STATE_IN_MAILBOX or len(pl) < MDP_ID_OFFSET + 3:
            return
        h = self.handheld(man)
        item = h.inflight.pop(pl[MDP_ID_OFFSET], None)
        f = h.sending.pop(pl[MDP_ID_OFFSET], None)
        if item and not f and item.tries < RESENDS:
            # a reply, browser datagram or notice: the same envelope again (the same
            # transaction id), later each time
            item.tries += 1
            item.not_before = time.time() + backoff(item.tries)
            h.outq.insert(0, item)
            log('MAN %06X: %s came back, again in %d s' % (man, item.what, backoff(item.tries)))
        elif item and not f:
            log('MAN %06X: %s came back %d times, given up' % (man, item.what, item.tries + 1))
        # the handheld is out of reach: hold the rest instead of sending it into the void
        h.hold = max(h.hold, time.time() + backoff(item.tries if item else 1))
        self.pump(h)
        if f and f.startswith('sb:'):
            h.sb_sent.pop(f[3:], None)      # sent again with the next mail or contact
            log('MAN %06X: service book %s not delivered, sent again later' % (man, f[3:]))
        elif f and f.startswith('pin:'):
            log('MAN %06X: relayed PIN message not delivered' % man)
        elif f:
            h.retry[f] = time.time() + RETRY_AFTER_S
            log('MAN %06X: %s not delivered, again in 60 s' % (man, os.path.basename(f)))
