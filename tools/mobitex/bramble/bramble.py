#!/usr/bin/env python3
"""Bramble: a BlackBerry (RIM 950/957) mail gateway for the osmocom Mobitex base.

The base passes every MPAK addressed to the terminal gateway MAN (--gateway-term
<this host:port>, default MAN 0x0186BF) here and sends what Bramble answers. The
handheld's mail comes as DATA MPAKs (format: rimproto.py):

  from the handheld: mail -> spool/outbox/<MAN>/<time>.eml; acknowledgements as asked
  to the handheld:    spool/inbox/<MAN>/*.txt (header lines, empty line, body) ->
                      one mail each, the file moved to spool/delivered/<MAN>/ when the
                      handheld acknowledges it

Settings (environment):
  BRAMBLE_LISTEN   host:port to listen on (default 127.0.0.1:4062)
  BRAMBLE_SPOOL    spool directory (default ./spool next to this file)
  BRAMBLE_MAN      the gateway MAN (default 0x0186BF)
  BRAMBLE_REG_MAN  the registration MAN a handheld sends to first (default 0x018C0A); Bramble
                   answers from it with the gateway MAN as the handheld's default gateway
  BRAMBLE_SERVICE  service id named in the envelope (tag 0x10; default G101101, the one the
                   handheld named in the 2002 capture)
  BRAMBLE_STORED   1: send the mail compressed as a handheld does (padded to 8 bytes), 0: uncoded
                   (default 1)
  BRAMBLE_DOMAIN   the handheld's address in its service book: <MAN in decimal>@<domain>
                   (default bramble.local)

A handheld gets a service book (its e-mail service record, gateway route included) before the
first mail Bramble sends it or the first datagram it sends; Bramble keeps in
spool/state/<MAN>.json that it has one. Not done: the handheld's registration with a real
network's registrar, encryption (Enterprise Edition).
"""

import datetime
import email.parser
import json
import os
import select
import socket
import struct
import sys
import time

import rimproto as rp

_l = os.environ.get('BRAMBLE_LISTEN', '127.0.0.1:4062')
LISTEN = (_l.rsplit(':', 1)[0], int(_l.rsplit(':', 1)[1]))
SPOOL = os.environ.get('BRAMBLE_SPOOL', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'spool'))
MAN = int(os.environ.get('BRAMBLE_MAN', '0x0186BF'), 0)
REG_MAN = int(os.environ.get('BRAMBLE_REG_MAN', '0x018C0A'), 0)
REG_PORT = 3
SERVICE = os.environ.get('BRAMBLE_SERVICE', 'G101101').encode()
STORED = os.environ.get('BRAMBLE_STORED', '1') != '0'
DOMAIN = os.environ.get('BRAMBLE_DOMAIN', 'bramble.local')
CT_DATA = 0x02          # MPAK class 0 (PSUBCOM), type 2 (DATA)


def log(*a):
    print(datetime.datetime.now().strftime('%H:%M:%S'), *a, flush=True)


class Handheld:
    def __init__(self, man):
        self.man = man
        self.asm = rp.MdpAssembler()
        self.next_id = 1
        self.sending = {}       # datagram id -> inbox file
        self.retry = {}         # inbox file -> time it may be sent again
        self.txid = int(time.time()) & 0x7FFFFFFF
        self.state_file = os.path.join(SPOOL, 'state', '%06X.json' % man)
        try:
            with open(self.state_file) as f:
                self.state = json.load(f)
        except (OSError, ValueError):
            self.state = {}

    def save(self):
        os.makedirs(os.path.dirname(self.state_file), exist_ok=True)
        with open(self.state_file, 'w') as f:
            json.dump(self.state, f)


class Bramble:
    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(LISTEN)
        self.base = None
        self.hh = {}
        for d in ('inbox', 'outbox', 'delivered', 'state'):
            os.makedirs(os.path.join(SPOOL, d), exist_ok=True)

    def handheld(self, man):
        if man not in self.hh:
            self.hh[man] = Handheld(man)
        return self.hh[man]

    # ---- to the base ----

    def send_mpak(self, man, data, sender=MAN):
        if not self.base:
            log('no base yet, MPAK for %06X not sent' % man)
            return
        self.sock.sendto(bytes([0x50]) + man.to_bytes(3, 'big') + sender.to_bytes(3, 'big') + bytes([CT_DATA]) +
                         b'\0\0\0' + data, self.base)

    def registration(self, h, dg):
        """A handheld's registration request (to the registration MAN, port 3): answer from
        that MAN with a host routing table of one record, our gateway MAN as the default."""
        log('MAN %06X: registration request %s' % (h.man, rp.registration_text(dg['data'])))
        did = h.next_id
        h.next_id = h.next_id % 127 + 1
        for part in rp.mdp_build(did, rp.registration_reply(MAN), sport=REG_PORT, dport=REG_PORT):
            self.send_mpak(h.man, part, sender=REG_MAN)
        log('MAN %06X: registered, gateway %06X' % (h.man, MAN))
        h.state['registered'] = MAN
        h.save()

    # ---- from the handheld ----

    def uplink(self, man, dest, ct, pl):
        if ct != CT_DATA:
            log('MAN %06X: MPAK class/type 0x%02X, not DATA, ignored' % (man, ct))
            return
        h = self.handheld(man)
        if dest != REG_MAN:
            self.ensure_service_book(h)
        try:
            p = rp.mdp_parse(pl[3:])
        except ValueError as e:
            log('MAN %06X: bad MDP part (%s): %s' % (man, e, pl.hex()))
            return
        if p['kind'] == 'ack':
            f = h.sending.pop(p['id'], None)
            log('MAN %06X: datagram %d acknowledged%s' % (man, p['id'], f and ' (%s)' % os.path.basename(f) or ''))
            if f:
                self.delivered(man, f)
            return
        if p['kind'] in ('part-ack', 'probe', 'control'):
            log('MAN %06X: MDP %s %s' % (man, p['kind'], p))
            return
        if p['part_ack']:
            self.send_mpak(man, bytes([p['id'], p['part']]), sender=dest)
        dg = h.asm.add(p)
        if not dg:
            return
        if dg['ack']:
            self.send_mpak(man, bytes([dg['id']]), sender=dest)
        if dest == REG_MAN or dg['dport'] == REG_PORT:
            if not dg['repeat']:
                self.registration(h, dg)
            return
        if dg['repeat']:
            log('MAN %06X: datagram %d again, acknowledged, dropped' % (man, dg['id']))
            return
        if dg['dport'] != rp.GME_PORT:
            log('MAN %06X: datagram %d to port %d (%d bytes), not handled' % (man, dg['id'], dg['dport'], len(dg['data'])))
            return
        try:
            g = rp.gme_parse(dg['data'])
        except ValueError as e:
            log('MAN %06X: bad envelope (%s): %s' % (man, e, dg['data'].hex()))
            return
        log('MAN %06X: envelope %s txid %08X type %s command %d' %
            (man, [(hex(t), v) for t, v in g['fields']], g['txid'], g['ctype'], g['command']))
        if g['ctype'] == b'RIM_REG':
            log('MAN %06X: registration confirmed (RIM_REG)' % man)
            return
        if g['command'] != 3 or g['ctype'] != b'CMIME':
            return
        try:
            content, info = rp.container_parse(g['content'])
            m = rp.mail_parse(content)
        except ValueError as e:
            log('MAN %06X: mail not decoded (%s): %s' % (man, e, g['content'].hex()))
            return
        text = rp.mail_text(m)
        d = os.path.join(SPOOL, 'outbox', '%06X' % man)
        os.makedirs(d, exist_ok=True)
        fn = os.path.join(d, time.strftime('%Y%m%d-%H%M%S-') + '%08X.eml' % g['txid'])
        with open(fn, 'w') as f:
            f.write(text)
        log('MAN %06X: mail from the handheld -> %s\n%s' % (man, fn, text))

    def returned(self, flags, man, ct, pl):
        """The network gave back one of our MPAKs: not delivered (send the mail again in a
        minute), or a copy (in the mailbox, or delivered)."""
        ts = flags & 7
        log('MAN %06X: our MPAK came back (traffic state %d%s)' % (man, ts, ', delivered' if flags & 8 else ''))
        if flags & 8 or ts == 2 or len(pl) < 3 + 3:
            return
        h = self.handheld(man)
        f = h.sending.pop(pl[3], None)
        if f:
            h.retry[f] = time.time() + 60
            log('MAN %06X: %s not delivered, again in 60 s' % (man, os.path.basename(f)))

    # ---- to the handheld ----

    def delivered(self, man, fn):
        d = os.path.join(SPOOL, 'delivered', '%06X' % man)
        os.makedirs(d, exist_ok=True)
        os.replace(fn, os.path.join(d, os.path.basename(fn)))

    def send_datagram(self, h, g, what, path=None):
        """An envelope as one datagram (acknowledgement asked) in MDP parts."""
        did = h.next_id
        h.next_id = h.next_id % 127 + 1
        parts = rp.mdp_build(did, g, ack=True)
        if path:
            h.sending[did] = path
        log('MAN %06X: %s as datagram %d (%d bytes, %d parts)' % (h.man, what, did, len(g), len(parts)))
        for part in parts:
            self.send_mpak(h.man, part)

    def ensure_service_book(self, h):
        """The handheld's mail program has no e-mail service without a service record; a
        handheld keeps the first record of a UID and ignores later ones."""
        if h.state.get('service_book') == SERVICE.decode():
            return
        rec = rp.service_book_build(SERVICE.decode(), MAN, address='%d@%s' % (h.man, DOMAIN))
        h.txid = (h.txid + 1) & 0x7FFFFFFF
        self.send_datagram(h, rp.service_book_gme(h.txid, rec), 'service book %s' % SERVICE.decode())
        h.state['service_book'] = SERVICE.decode()
        h.save()

    def scan_inbox(self):
        root = os.path.join(SPOOL, 'inbox')
        for md in sorted(os.listdir(root)):
            try:
                man = int(md, 16)
            except ValueError:
                continue
            h = self.handheld(man)
            for fn in sorted(os.listdir(os.path.join(root, md))):
                path = os.path.join(root, md, fn)
                if path in h.sending.values() or not fn.endswith('.txt') or h.retry.get(path, 0) > time.time():
                    continue
                self.send_mail(h, path)

    def send_mail(self, h, path):
        with open(path, encoding='latin-1') as f:
            msg = email.parser.Parser().parse(f)
        body = msg.get_payload()
        if not isinstance(body, str):
            body = str(body)
        content = rp.mail_build(msg.get('From', 'bramble@localhost'), msg.get('To', str(h.man)),
                                msg.get('Subject', ''), body.replace('\r\n', '\n'))
        self.ensure_service_book(h)
        h.txid = (h.txid + 1) & 0x7FFFFFFF
        g = rp.gme_build(h.txid, rp.container_build(content, STORED), [(0x10, SERVICE)])
        self.send_datagram(h, g, os.path.basename(path), path)

    def run(self):
        log('Bramble: gateway MAN %06X, listening on %s:%d, spool %s' % (MAN, LISTEN[0], LISTEN[1], SPOOL))
        last = 0
        while True:
            r, _, _ = select.select([self.sock], [], [], 1.0)
            if r:
                data, peer = self.sock.recvfrom(4096)
                self.base = peer
                if len(data) < 8 and data[:1] != b'\x5F':
                    continue
                kind = data[0]
                man = int.from_bytes(data[1:4], 'big')
                if kind == 0x5F:
                    log('the base is up (%s:%d)' % peer)
                elif kind == 0x50:
                    self.uplink(man, int.from_bytes(data[4:7], 'big'), data[7], data[8:])
                elif kind & 0xF0 == 0xD0:
                    self.returned(kind, man, data[7], data[8:])
                else:
                    log('datagram 0x%02X from the base ignored' % kind)
            if self.base and time.time() - last >= 2:
                last = time.time()
                self.scan_inbox()


if __name__ == '__main__':
    try:
        Bramble().run()
    except KeyboardInterrupt:
        sys.exit(0)
