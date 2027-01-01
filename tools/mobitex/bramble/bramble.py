#!/usr/bin/env python3
"""Bramble: a BlackBerry (RIM 950/957) mail gateway for the osmocom Mobitex base.

The base passes every MPAK addressed to the terminal gateway MAN (--gateway-term
<this host:port>, default MAN 0x0186BF) here and sends what Bramble answers. The
handheld's mail comes as DATA MPAKs (format: rimproto.py):

  from the handheld: mail -> spool/outbox/<MAN>/<time>-<txid>.eml (X-Bramble-Route: email,
                      phone, fax, pager, voice, iap), confirmed per recipient (0xFB) or refused
                      (0xFE 0x23 invalid address); pager, phone, fax and voice recipients handed
                      to hook programs (BRAMBLE_HOOKS); iap: to our own handheld's inbox; a reply
                      or forward that names one of our mails
                      gets its original text added (0xFE 0x31 if we no longer have it); read
                      receipts -> spool/outbox/<MAN>/<time>-receipt-<ref>.txt; attachments as
                      files next to the mail; a mail to <BRAMBLE_FIND>@<domain> answered with the
                      address book entries that match its subject; "More" requests
                      answered from the text kept in spool/state/<MAN>.json
  to the handheld:    spool/inbox/<MAN>/*.txt (an RFC 822 mail, MIME allowed: From, To, Cc,
                      Reply-To, Subject, X-Priority/Importance, X-Bramble-Level; attachments: vCards
                      as contacts, texts below the mail, others listed by name) ->
                      one mail each with a reference id, long texts cut at BRAMBLE_FIRST bytes;
                      with "X-Bramble-Notice: system|network|registration" a notice instead;
                      the file moves to spool/delivered/<MAN>/ when the handheld acknowledges it

Settings (environment):
  BRAMBLE_LISTEN   host:port to listen on (default 127.0.0.1:4062)
  BRAMBLE_BASE     host[:port] of the base; datagrams from elsewhere are dropped (default 127.0.0.1)
  BRAMBLE_SPOOL    spool directory (default ./spool next to this file)
  BRAMBLE_MAN      the gateway MAN (default 0x0186BF)
  BRAMBLE_REG_MAN  the registration MAN a handheld sends to first (default 0x018C0A); Bramble
                   answers from it with the gateway MAN as the handheld's default gateway
  BRAMBLE_SERVICE  service id named in the envelope (tag 0x10; default G101101, the one the
                   handheld named in the 2002 capture)
  BRAMBLE_ADDRESS_TYPES  address types the mail service serves (bit n = type n; default 0x1C1E:
                   e-mail, phone, fax, one-way pager, PIN, IVR, I@P)
  BRAMBLE_IPPP_SERVICE  service id of the web gateway for the handheld's browser (default I101101)
  BRAMBLE_WEB      1: the browser's requests are fetched from the web (pages turned into WML);
                   0: answered "off" (default 1)
  BRAMBLE_GOWEB_HOME  URL of the start page of the Go.Web browser (default: a page of Bramble's own
                   with a field for a web address)
  BRAMBLE_ALP_SERVICE  service id of the address lookup (default A101101); the directory is
                   spool/addressbook.txt, one line a person: name;email;phone;fax;pager;pin;company
  BRAMBLE_STORED   1: send the mail compressed as a handheld does (padded to 8 bytes), 0: uncoded
                   (default 1)
  BRAMBLE_FIRST    bytes of a long text sent at first (default 2048); the handheld fetches the
                   rest with "More"
  BRAMBLE_DOMAIN   the handheld's address in its service book: <MAN in decimal>@<domain>
                   (default bramble.local)
  BRAMBLE_FIND     name of the address book search by mail (default find)
  BRAMBLE_KEYS     directory of the files <MAN>.key of handhelds with encrypted mail: 32 hex digits (the
                   master key), then the handheld's address if it is not <MAN in decimal>@<domain>
                   (default: none; needs pycryptodome). The key goes to the handheld unprotected, in
                   a service record of its own: whoever receives the downlink then can read it.
  BRAMBLE_KEY_SERVICE  service id of that record (default G101102)
  BRAMBLE_HOOKS    directory of hook programs for the recipients that are not e-mail: <dir>/pager
                   (TAP:), phone (PHN:), fax (FAX:), voice (IVR:), run if it exists and is executable
                   (default: none, these recipients stay in the outbox file only)
  BRAMBLE_HOOK_TIMEOUT  seconds a hook may run (default 60)

Hooks: a hook gets the number (and the name, if the address has one: a fax) as arguments, the text
on stdin, and BRAMBLE_FROM (the sender's address), BRAMBLE_SUBJECT, BRAMBLE_MAN (the sender's MAN,
hex) and BRAMBLE_SPOOL in its environment. Exit 0: the recipient is confirmed (0xFB); else the
message is refused for it (0xFE 0x23, the first line of the hook's stderr as the text). Hooks run
in the background; the answers go to the handheld when all hooks of a message are done.

"IAP:<n>" (another interactive pager): n is a handheld of ours, its MAN in decimal (6 to 8 digits)
that Bramble has heard from; the message goes to its inbox as a mail from <sender MAN>@<domain>.
Unknown or invalid: 0xFE 0x23.

A handheld gets a service book (its e-mail service record, gateway route included) before the
first mail Bramble sends it or the first datagram it sends. A record that is new or has changed is
sent in the same way, and a mail tells the user about it; what the handheld has acknowledged is in
spool/state/<MAN>.json (service_book.py prints it). Not done: the handheld's registration with a real
network's registrar. Mail for a handheld with a key waits until it has its record.

Modules: settings.py (the environment), handheld.py (what Bramble keeps per handheld), delivery.py
(datagrams to the handheld), mailin.py and mailout.py (mail from and to it), service_book.py (its
service records), services.py (registration, browser, PIN messages, lookup), contacts.py
(contacts as vCards, the search in the address book), rimproto.py and
rimlz.py (the formats), ippp.py and wml.py (the browser's protocol and pages), goweb.py (the same for
the Go.Web browser).
"""

import os
import queue
import select
import socket
import sys
import time
import traceback

import goweb
import rimproto as rp
from delivery import RETURNED_DELIVERED, RETURNED_STATE, Delivery
from handheld import Handheld
from mailin import MailIn
from mailout import MailOut
from service_book import NOTICE_PATH, RECORD_PATH, ServiceBook
from services import Services
from settings import (BASE_HOST, BASE_PORT, CT_DATA, CT_HPDATA, KEYS, LISTEN, MAN, REG_MAN, REG_PORT,
                      SPOOL, log)

DATAGRAM_MAX = 4096
SELECT_TIMEOUT_S = 1.0
INBOX_SCAN_S = 2
FROM_BASE_HELLO = 0x5F       # the base is up
FROM_BASE_MPAK = 0x50        # an MPAK for us
FROM_BASE_RETURNED = 0xD0    # one of our MPAKs given back (the low nibble: delivered flag, traffic state)
TYPE_MASK = 0xF0
STRANGERS_LOGGED = 100      # addresses logged at most when datagrams come from others than the base
HEADER_BYTES = 8            # type, MAN, sender, class/type
BASE_FILE = os.path.join(SPOOL, 'base')     # the base's address and port


def is_base(peer):
    return peer[0] == BASE_HOST and BASE_PORT in (None, peer[1])


class Bramble(Delivery, MailIn, MailOut, ServiceBook, Services):
    """The gateway: the base's datagrams in, the parts of the gateway (delivery, mail in and out,
    service book, services) for what they carry"""

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(LISTEN)
        self.base = self.known_base()
        self.hh = {}
        self.done = queue.Queue()   # (handheld, connection, answer) from the web fetches
        self.hooked = queue.Queue()  # (handheld, ref, delivered, failed) from the hooks
        self.goweb = goweb.Gateway(self.send_mpak)
        self.strangers = set()      # addresses whose datagrams were dropped, for logging each once
        for d in ('inbox', 'outbox', 'delivered', 'state'):
            os.makedirs(os.path.join(SPOOL, d), exist_ok=True)

    def known_base(self):
        """The base's address from the last run, or None. The base says hello only when it starts, so without
        it nothing could go out after a restart of Bramble until a handheld sends something."""
        try:
            with open(BASE_FILE, encoding='ascii') as f:
                host, port = f.read().split()
            return (host, int(port)) if is_base((host, int(port))) else None
        except (OSError, ValueError):
            return None

    def base_heard(self, peer):
        if peer == self.base:
            return
        self.base = peer
        try:
            with open(BASE_FILE + '.tmp', 'w', encoding='ascii') as f:
                f.write('%s %d\n' % peer)
            os.replace(BASE_FILE + '.tmp', BASE_FILE)
        except OSError as e:
            log('the address of the base is not stored: %s' % e)

    def handheld(self, man):
        if man not in self.hh:
            self.hh[man] = Handheld(man)
        return self.hh[man]

    def acknowledged(self, h, p):
        """The handheld acknowledged a datagram of ours"""
        h.inflight.pop(p.id, None)
        f = h.sending.pop(p.id, None)
        log('MAN %06X: datagram %d acknowledged%s' % (h.man, p.id, f and ' (%s)' % os.path.basename(f) or ''))
        if f and f.startswith((RECORD_PATH, NOTICE_PATH)):
            self.service_acknowledged(h, f)
        elif f and not f.startswith('pin:'):
            h.refs.pop(f, None)
            self.delivered(h.man, f)
        self.pump(h)

    def uplink(self, man, dest, ct, pl):
        if ct == CT_HPDATA:
            self.goweb.uplink(man, dest, pl[3:])
            return
        if ct != CT_DATA:
            log('MAN %06X: MPAK class/type 0x%02X, not DATA, ignored' % (man, ct))
            return
        h = self.handheld(man)
        if not h.state.get('heard'):
            h.state['heard'] = int(time.time())     # a handheld of ours (IAP: can reach it)
            h.save()
        if dest != REG_MAN:
            self.ensure_service_book(h)
        try:
            p = rp.mdp_parse(pl[3:])
        except ValueError as e:
            log('MAN %06X: bad MDP part (%s): %s' % (man, e, pl.hex()))
            return
        if p.kind == 'ack':
            self.acknowledged(h, p)
            return
        if p.kind in ('part-ack', 'probe', 'control'):
            log('MAN %06X: MDP %s %s' % (man, p.kind, p.as_dict()))
            return
        if p.part_ack:
            self.send_mpak(man, bytes([p.id, p.part]), sender=dest)
        dg = h.asm.add(p)
        if dg:
            self.datagram_in(h, dest, dg)

    def datagram_in(self, h, dest, dg):
        """A whole datagram from the handheld"""
        man = h.man
        if dg.ack:
            self.send_mpak(man, bytes([dg.id]), sender=dest)
        if dest == REG_MAN or dg.dport == REG_PORT:
            if not dg.repeat:
                self.registration(h, dg)
            return
        if dg.repeat:
            log('MAN %06X: datagram %d again, acknowledged, dropped' % (man, dg.id))
            return
        if dg.dport != rp.GME_PORT:
            log('MAN %06X: datagram %d to port %d (%d bytes), not handled'
                % (man, dg.id, dg.dport, len(dg.data)))
            return
        try:
            g = rp.gme_parse(dg.data)
        except ValueError as e:
            log('MAN %06X: bad envelope (%s): %s' % (man, e, dg.data.hex()))
            return
        self.envelope(h, g)

    def service_content(self, h, g, what, handle):
        """The container of a service's envelope to its handler"""
        try:
            handle(h, rp.container_parse(g.content)[0])
        except ValueError as e:
            log('MAN %06X: %s container not decoded (%s)' % (h.man, what, e))

    def envelope(self, h, g):
        """An envelope from the handheld: a PIN message to relay, a registration confirmation, or the
        data of a service"""
        man = h.man
        log('MAN %06X: envelope %s txid %08X type %s command %d' %
            (man, [(hex(t), v) for t, v in g.fields], g.txid, g.ctype, g.command))
        pins = [v.decode() for t, v in g.fields
                if t in (rp.GME_TAG_SERVICE, rp.GME_TAG_SERVICE_2) and v.isdigit()
                and rp.PIN_DIGITS[0] <= len(v) <= rp.PIN_DIGITS[1]]
        if pins and g.command == rp.GME_DATA:
            self.relay_pin(h, g, pins[0])
        elif g.ctype == b'RIM_REG':
            log('MAN %06X: registration confirmed (RIM_REG)' % man)
        elif g.command == rp.GME_DATA and g.ctype == b'IPPP':
            self.service_content(h, g, 'browser', self.browser)
        elif g.command == rp.GME_DATA and g.ctype == b'ALP':
            self.service_content(h, g, 'lookup', self.lookup)
        elif g.command == rp.GME_DATA and g.ctype == b'CMIME':
            self.cmime(h, g)

    def cmime(self, h, g):
        """A mail program's envelope: a message, or a "More" request"""
        try:
            content, meta = rp.container_parse(g.content, KEYS.get(h.man))
            m = rp.mail_parse(content)
        except ValueError as e:
            log('MAN %06X: mail not decoded (%s): %s' % (h.man, e, g.content.hex()))
            return
        if h.man in KEYS:
            h.note_key_use(bool(meta['coding'] & rp.CIPHER_MASK))
        if m.command == rp.CMD_MORE_REQUEST:
            self.more(h, m)
        elif m.command in (rp.CMD_MESSAGE_1, rp.CMD_MESSAGE):
            self.mail_from_handheld(h, m, g.txid)
        else:
            log('MAN %06X: CMIME command 0x%02X not handled: %s' % (h.man, m.command, content.hex()))

    def datagram(self, data, peer):
        """One datagram from the base; a failure in its handling is logged and the datagram dropped.
        A datagram from another address is dropped, logged once per address."""
        if not is_base(peer):
            if peer not in self.strangers and len(self.strangers) < STRANGERS_LOGGED:
                self.strangers.add(peer)
                log('datagram from %s:%d dropped: not the base (BRAMBLE_BASE)' % peer)
            return
        self.base_heard(peer)
        if len(data) < HEADER_BYTES and data[:1] != bytes([FROM_BASE_HELLO]):
            return
        kind = data[0]
        man = int.from_bytes(data[1:4], 'big')
        try:
            if kind == FROM_BASE_HELLO:
                log('the base is up (%s:%d)' % peer)
            elif kind == FROM_BASE_MPAK:
                self.uplink(man, int.from_bytes(data[4:7], 'big'), data[7], data[8:])
            elif kind & TYPE_MASK == FROM_BASE_RETURNED:
                if data[7] == CT_HPDATA:
                    log('MAN %06X: Go.Web packet came back (traffic state %d%s)'
                        % (man, kind & RETURNED_STATE, ', delivered' if kind & RETURNED_DELIVERED else ''))
                else:
                    self.returned(kind, man, data[7], data[8:])
            else:
                log('datagram 0x%02X from the base ignored' % kind)
        except Exception:  # noqa: BLE001
            log('datagram from the base dropped, its handling failed: %s\n%s'
                % (data.hex(), traceback.format_exc()))

    def run(self):
        log('Bramble: gateway MAN %06X, listening on %s:%d, spool %s' % (MAN, LISTEN[0], LISTEN[1], SPOOL))
        last = 0
        while True:
            r, _, _ = select.select([self.sock], [], [], SELECT_TIMEOUT_S)
            if r:
                self.datagram(*self.sock.recvfrom(DATAGRAM_MAX))
            self.browser_answers()
            self.goweb.answers()
            self.hook_answers()
            self.tick()
            if self.base and time.time() - last >= INBOX_SCAN_S:
                last = time.time()
                self.scan_inbox()


if __name__ == '__main__':
    try:
        Bramble().run()
    except KeyboardInterrupt:
        sys.exit(0)
