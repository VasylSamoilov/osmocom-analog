#!/usr/bin/env python3
"""Bramble: a BlackBerry (RIM 950/957) mail gateway for the osmocom Mobitex base.

The base passes every MPAK addressed to the terminal gateway MAN (--gateway-term
<this host:port>, default MAN 0x0186BF) here and sends what Bramble answers. The
handheld's mail comes as DATA MPAKs (format: rimproto.py):

  from the handheld: mail -> spool/outbox/<MAN>/<time>-<txid>.eml (X-Bramble-Route: email,
                      phone, fax, pager, voice, iap), confirmed per recipient (0xFB) or refused
                      (0xFE 0x23 invalid address); pager, phone, fax and voice recipients handed
                      to hook programs (BRAMBLE_HOOKS); iap: to our own handheld's inbox; a reply or forward that names one of our mails
                      gets its original text added (0xFE 0x31 if we no longer have it); read
                      receipts -> spool/outbox/<MAN>/<time>-receipt-<ref>.txt; "More" requests
                      answered from the text kept in spool/state/<MAN>.json
  to the handheld:    spool/inbox/<MAN>/*.txt (an RFC 822 mail, MIME allowed: From, To, Cc,
                      Reply-To, Subject, X-Priority/Importance, attachments listed by name) ->
                      one mail each with a reference id, long texts cut at BRAMBLE_FIRST bytes;
                      with "X-Bramble-Notice: system|network|registration" a notice instead;
                      the file moves to spool/delivered/<MAN>/ when the handheld acknowledges it

Settings (environment):
  BRAMBLE_LISTEN   host:port to listen on (default 127.0.0.1:4062)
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
  BRAMBLE_ALP_SERVICE  service id of the address lookup (default A101101); the directory is
                   spool/addressbook.txt, one line a person: name;email;phone;fax;pager;pin;company
  BRAMBLE_STORED   1: send the mail compressed as a handheld does (padded to 8 bytes), 0: uncoded
                   (default 1)
  BRAMBLE_FIRST    bytes of a long text sent at first (default 2048); the handheld fetches the
                   rest with "More"
  BRAMBLE_DOMAIN   the handheld's address in its service book: <MAN in decimal>@<domain>
                   (default bramble.local)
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

import queue
import subprocess
import threading
import traceback
from dataclasses import dataclass
from typing import Optional

import ippp
import rimproto as rp

_l = os.environ.get('BRAMBLE_LISTEN', '127.0.0.1:4062')
LISTEN = (_l.rsplit(':', 1)[0], int(_l.rsplit(':', 1)[1]))
SPOOL = os.environ.get('BRAMBLE_SPOOL', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'spool'))
MAN = int(os.environ.get('BRAMBLE_MAN', '0x0186BF'), 0)
REG_MAN = int(os.environ.get('BRAMBLE_REG_MAN', '0x018C0A'), 0)
REG_PORT = 3
SERVICE = os.environ.get('BRAMBLE_SERVICE', 'G101101').encode()
ALP_SERVICE = os.environ.get('BRAMBLE_ALP_SERVICE', 'A101101').encode()
ADDRESS_TYPES = int(os.environ.get('BRAMBLE_ADDRESS_TYPES', '0x1C1E'), 0)
IPPP_SERVICE = os.environ.get('BRAMBLE_IPPP_SERVICE', 'I101101').encode()
WEB = os.environ.get('BRAMBLE_WEB', '1') != "0"
STORED = os.environ.get('BRAMBLE_STORED', '1') != '0'
DOMAIN = os.environ.get('BRAMBLE_DOMAIN', 'bramble.local')
HOOKS = os.environ.get('BRAMBLE_HOOKS', '')
HOOK_TIMEOUT = float(os.environ.get('BRAMBLE_HOOK_TIMEOUT', '60'))
HOOK_ROUTES = ('pager', 'phone', 'fax', 'voice')
FIRST = int(os.environ.get('BRAMBLE_FIRST', '2048'))    # bytes of a text sent at first; the rest by "More"
MORE_MAX = 2048                                         # most bytes one "More" answer carries
WINDOW = 4                                              # datagrams in flight per handheld
LOST_AFTER = 180                                        # s without acknowledgement: lost
RESENDS = 5                                             # resends of a returned datagram
SENT_KEEP = 100                                         # messages per handheld kept for "More" and replies
CT_DATA = 0x02          # MPAK class 0 (PSUBCOM), type 2 (DATA)


RESEND_BASE_S = 5                                       # a returned datagram goes again after 5 s * 2^tries


def backoff(tries):
    return RESEND_BASE_S * 2 ** tries


def log(*a):
    print(datetime.datetime.now().strftime('%H:%M:%S'), *a, flush=True)


@dataclass
class Outgoing:
    """An envelope for a handheld, waiting or in flight"""
    envelope: bytes
    what: str                   # for the log
    path: Optional[str]         # its inbox file, 'sb:<UID>' or 'pin:<MAN>'; None for a reply or notice
    tries: int = 0              # times it came back
    not_before: float = 0.0     # waiting: not sent before this time
    sent: float = 0.0           # in flight: when it was sent


class Handheld:
    def __init__(self, man):
        self.man = man
        self.asm = rp.MdpAssembler()
        self.next_id = 1
        self.sending = {}       # datagram id -> inbox file
        self.retry = {}         # inbox file -> time it may be sent again
        self.outq = []          # Outgoing datagrams waiting
        self.inflight = {}      # datagram id -> Outgoing sent, not yet acknowledged
        self.hold = 0           # after a return: send nothing new before this time
        self.sb_sent = {}       # service book UID -> time sent, until acknowledged
        self.web = {}           # browser connection id -> ippp.Connection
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
        self.done = queue.Queue()   # (handheld, connection, answer) from the web fetches
        self.hooked = queue.Queue() # (handheld, ref, delivered, failed) from the hooks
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
        log('MAN %06X: registration request %s' % (h.man, rp.registration_text(dg.data)))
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
            h.inflight.pop(p.id, None)
            f = h.sending.pop(p.id, None)
            log('MAN %06X: datagram %d acknowledged%s' % (man, p.id, f and ' (%s)' % os.path.basename(f) or ''))
            if f and f.startswith('sb:'):
                uid = f[3:]
                h.sb_sent.pop(uid, None)
                h.state['service_books'] = sorted(set(h.state.get('service_books', [])) | {uid})
                h.save()
            elif f and not f.startswith('pin:'):
                self.delivered(man, f)
            self.pump(h)
            return
        if p.kind in ('part-ack', 'probe', 'control'):
            log('MAN %06X: MDP %s %s' % (man, p.kind, p.as_dict()))
            return
        if p.part_ack:
            self.send_mpak(man, bytes([p.id, p.part]), sender=dest)
        dg = h.asm.add(p)
        if not dg:
            return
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
            log('MAN %06X: datagram %d to port %d (%d bytes), not handled' % (man, dg.id, dg.dport, len(dg.data)))
            return
        try:
            g = rp.gme_parse(dg.data)
        except ValueError as e:
            log('MAN %06X: bad envelope (%s): %s' % (man, e, dg.data.hex()))
            return
        self.envelope(h, g)

    def envelope(self, h, g):
        """An envelope from the handheld: a PIN message to relay, a registration confirmation, or the
        data of a service"""
        man = h.man
        log('MAN %06X: envelope %s txid %08X type %s command %d' %
            (man, [(hex(t), v) for t, v in g.fields], g.txid, g.ctype, g.command))
        pins = [v.decode() for t, v in g.fields if t == rp.GME_TAG_SERVICE and v.isdigit()
                and rp.PIN_DIGITS[0] <= len(v) <= rp.PIN_DIGITS[1]]
        if pins and g.command == rp.GME_DATA:
            self.relay_pin(h, g, pins[0])
            return
        if g.ctype == b'RIM_REG':
            log('MAN %06X: registration confirmed (RIM_REG)' % man)
            return
        if g.command == rp.GME_DATA and g.ctype == b'IPPP':
            try:
                self.browser(h, rp.container_parse(g.content)[0])
            except ValueError as e:
                log('MAN %06X: browser container not decoded (%s)' % (man, e))
            return
        if g.command == rp.GME_DATA and g.ctype == b'ALP':
            try:
                self.lookup(h, rp.container_parse(g.content)[0])
            except ValueError as e:
                log('MAN %06X: lookup container not decoded (%s)' % (man, e))
            return
        if g.command != rp.GME_DATA or g.ctype != b'CMIME':
            return
        try:
            content, _ = rp.container_parse(g.content)
            m = rp.mail_parse(content)
        except ValueError as e:
            log('MAN %06X: mail not decoded (%s): %s' % (man, e, g.content.hex()))
            return
        if m.command == rp.CMD_MORE_REQUEST:
            self.more(h, m)
        elif m.command in (rp.CMD_MESSAGE_1, rp.CMD_MESSAGE):
            self.mail_from_handheld(h, m, g.txid)
        else:
            log('MAN %06X: CMIME command 0x%02X not handled: %s' % (man, m.command, content.hex()))

    def save_outbox(self, h, name, text):
        d = os.path.join(SPOOL, 'outbox', '%06X' % h.man)
        os.makedirs(d, exist_ok=True)
        fn = os.path.join(d, time.strftime('%Y%m%d-%H%M%S-') + name)
        with open(fn, 'w') as f:
            f.write(text)
        return fn

    def mail_from_handheld(self, h, m, txid):
        """A message, a reply or forward, or a read receipt from the handheld."""
        ref = rp.mail_int(m, rp.TAG_REF) or 0
        receipts = [p for p in rp.flat_parts(m.parts) if p.kind == rp.KIND_RECEIPT]
        if receipts:
            r = rp.receipt_parse(receipts[0].data)
            status = {0x10: 'read', 0x20: 'delivered', 0x40: 'error'}.get((r.get(0xFA) or b'\0')[0], '?')
            oref = int.from_bytes(r.get(0xF1, b''), 'big') if r.get(0xF1) else None
            fn = self.save_outbox(h, 'receipt-%s.txt' % oref, 'Receipt: %s\nOriginal-Ref: %s\nBy: %s\n' %
                                  (status, oref, r.get(0xF9, b'').decode('latin-1')))
            log('MAN %06X: receipt (%s) for our message %s -> %s' % (h.man, status, oref, fn))
            return
        text = rp.mail_text(m).replace('From: pin:%d' % h.man, 'From: %d@%s' % (h.man, DOMAIN))
        body = rp.mail_body(m).decode('latin-1')
        oref = rp.mail_int(m, rp.TAG_ORIGINAL_REF)
        if oref is not None:
            orig = h.state.get('sent', {}).get(str(oref))
            if not orig:
                log('MAN %06X: reply/forward to our message %d, which we no longer have: error 0x31' % (h.man, oref))
                self.send_cmime(h, rp.error_build(ref, 0x31), 'error 0x31 (original not found)')
                return
            quote = '\n\n-----Original Message-----\nFrom: %s\nSubject: %s\n\n%s' % (
                orig['from'], orig['subject'], orig['text'])
            text += quote
            body += quote
        subject = b''.join(rp.mail_fields(m, rp.TAG_SUBJECT)[:1]).rstrip(b'\0').decode('latin-1')
        recipients, bad = [], []
        for t in (rp.TAG_TO, rp.TAG_CC, rp.TAG_BCC):
            for v in rp.mail_fields(m, t):
                raw = v.decode('latin-1').partition('\0')[0].strip()
                kind, addr, name = rp.address_kind(v.decode('latin-1'))
                local, _, domain = addr.partition('@')
                if kind == 'email' and domain.lower() == DOMAIN.lower() and self.iap_man(local) is not None:
                    kind, addr = 'iap', local      # <MAN>@our domain: one of our handhelds (a reply)
                if kind == 'email' and '@' not in addr:
                    bad.append(addr)
                elif kind == 'iap' and self.iap_man(addr) is None:
                    bad.append(raw)
                else:
                    recipients.append((kind, raw, addr, name))
        if bad:
            log('MAN %06X: invalid address %s: error 0x23' % (h.man, bad))
            self.send_cmime(h, rp.error_build(ref, 0x23, 'invalid address: %s' % ', '.join(bad)),
                            'error 0x23 (invalid address)')
            return
        routes = sorted({r[0] for r in recipients})
        text = 'X-Bramble-Route: %s\n' % ' '.join(routes) + text
        fn = self.save_outbox(h, '%08X.eml' % txid, text)
        log('MAN %06X: mail from the handheld (%s) -> %s\n%s' % (h.man, ' '.join(routes), fn, text))
        sender = '%d@%s' % (h.man, DOMAIN)
        done, hooked = [], []
        for kind, raw, addr, name in recipients:
            if kind == 'iap':
                self.deliver_iap(h, self.iap_man(addr), txid, sender, subject, body)
                done.append(raw)
            elif kind in HOOK_ROUTES and self.hook(kind):
                hooked.append((kind, raw, addr, name))
            else:
                done.append(raw)
        if not hooked:
            if ref:
                self.send_cmime(h, rp.confirm_build(ref, done), 'delivery confirmation for %d' % ref)
            return

        def work():
            failed = []
            for kind, raw, addr, name in hooked:
                try:
                    err = self.run_hook(h, kind, addr, name, sender, subject, body)
                except Exception as e:      # any failure becomes an answer, never a lost one
                    log('MAN %06X: %s hook for %s failed: %s' % (h.man, kind, addr, e))
                    err = '%s %s not sent' % (kind, addr)
                if err is None:
                    done.append(raw)
                else:
                    failed.append((raw, err))
            self.hooked.put((h, ref, done, failed))
        threading.Thread(target=work, daemon=True).start()

    # ---- recipients that are not e-mail ----

    def hook(self, route):
        """The hook program of a route, if there is one."""
        if not HOOKS:
            return None
        path = os.path.join(HOOKS, route)
        return path if os.path.isfile(path) and os.access(path, os.X_OK) else None

    def run_hook(self, h, route, number, name, sender, subject, text):
        """Run a route's hook for one recipient (in a worker thread): None when it went out,
        else the error text."""
        args = [self.hook(route), number] + ([name] if name else [])
        env = dict(os.environ, BRAMBLE_FROM=sender, BRAMBLE_SUBJECT=subject, BRAMBLE_MAN='%06X' % h.man,
                   BRAMBLE_SPOOL=SPOOL)
        try:
            p = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                 env=env, start_new_session=True)
        except OSError as e:
            log('MAN %06X: %s hook for %s not run: %s' % (h.man, route, number, e))
            return '%s not sent' % route
        try:
            out, err = p.communicate(text.encode('utf-8', 'replace'), timeout=HOOK_TIMEOUT)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(p.pid, 9)     # the hook and what it started
            except OSError:
                pass
            p.communicate()
            log('MAN %06X: %s hook for %s: no answer in %g s' % (h.man, route, number, HOOK_TIMEOUT))
            return '%s %s: timeout' % (route, number)
        first = (err.decode('utf-8', 'replace').strip().splitlines() or [''])[0]
        log('MAN %06X: %s hook for %s: exit %d%s' % (h.man, route, number, p.returncode, first and ': ' + first))
        if p.returncode == 0:
            return None
        return first or '%s %s not sent' % (route, number)

    def hook_answers(self):
        while True:
            try:
                h, ref, done, failed = self.hooked.get_nowait()
            except queue.Empty:
                return
            if not ref:
                continue
            if done:
                self.send_cmime(h, rp.confirm_build(ref, done), 'delivery confirmation for %d' % ref)
            if failed:
                log('MAN %06X: not sent to %s: error 0x23' % (h.man, [a for a, e in failed]))
                self.send_cmime(h, rp.error_build(ref, 0x23, '; '.join(e for a, e in failed)[:200]),
                                'error 0x23 (%s)' % ', '.join(a for a, e in failed))

    def iap_man(self, number):
        """The MAN of "IAP:<n>": n in decimal, 6 to 8 digits, a handheld we have heard from."""
        if not (number.isdigit() and 6 <= len(number) <= 8):
            return None
        man = int(number)
        if man > 0xFFFFFF or man in (MAN, REG_MAN):
            return None
        if man in self.hh:
            st = self.hh[man].state
        else:
            try:
                with open(os.path.join(SPOOL, 'state', '%06X.json' % man)) as f:
                    st = json.load(f)
            except (OSError, ValueError):
                return None
        return man if any(st.get(k) for k in ('heard', 'registered', 'service_books', 'service_book')) else None

    def deliver_iap(self, h, man, txid, sender, subject, text):
        """A message to another handheld of ours: a mail in its inbox."""
        d = os.path.join(SPOOL, 'inbox', '%06X' % man)
        os.makedirs(d, exist_ok=True)
        clean = lambda x: ' '.join(x.split())
        fn = os.path.join(d, '%s-iap-%06X-%08X.txt' % (time.strftime('%Y%m%d-%H%M%S'), h.man, txid))
        with open(fn + '.tmp', 'w', encoding='latin-1', errors='replace') as f:
            f.write('From: %s\nTo: %d@%s\nSubject: %s\n\n%s' % (sender, man, DOMAIN, clean(subject), text))
        os.replace(fn + '.tmp', fn)
        log('MAN %06X: message to handheld %d (MAN %06X) -> %s' % (h.man, man, man, fn))

    def more(self, h, m):
        """The handheld asks for more of a long text (command 4)."""
        orig = h.state.get('sent', {}).get(str(m.ref))
        if not orig:
            log('MAN %06X: "More" for message %d, which we no longer have: error 0x43' % (h.man, m.ref))
            self.send_cmime(h, rp.error_build(m.ref, 0x43), 'error 0x43')
            return
        full = orig['text'].encode('latin-1', 'replace')
        off = m.held
        piece = full[off:off + max(1, min(m.wanted, MORE_MAX))]
        log('MAN %06X: "More" for message %d: %d bytes from %d of %d' % (h.man, m.ref, len(piece), off, len(full)))
        self.send_cmime(h, rp.more_build(m.ref, m.part_id, off, len(full), piece), 'more data')

    def returned(self, flags, man, ct, pl):
        """The network gave back one of our MPAKs: not delivered (send the mail again in a
        minute), or a copy (in the mailbox, or delivered)."""
        ts = flags & 7
        log('MAN %06X: our MPAK came back (traffic state %d%s)' % (man, ts, ', delivered' if flags & 8 else ''))
        if flags & 8 or ts == 2 or len(pl) < 3 + 3:
            return
        h = self.handheld(man)
        item = h.inflight.pop(pl[3], None)
        f = h.sending.pop(pl[3], None)
        if item and not f and item.tries < RESENDS:
            # a reply, browser datagram or notice: the same envelope again (the same
            # transaction id), later each time
            item.tries += 1
            item.not_before = time.time() + backoff(item.tries)
            h.outq.insert(0, item)
            log('MAN %06X: %s came back, again in %d s' % (man, item.what, backoff(item.tries)))
        # the handheld is out of reach: hold the rest instead of sending it into the void
        h.hold = max(h.hold, time.time() + backoff(item.tries if item else 1))
        self.pump(h)
        if f and f.startswith('sb:'):
            h.sb_sent.pop(f[3:], None)      # sent again with the next mail or contact
            log('MAN %06X: service book %s not delivered, sent again later' % (man, f[3:]))
        elif f and f.startswith('pin:'):
            log('MAN %06X: relayed PIN message not delivered' % man)
        elif f:
            h.retry[f] = time.time() + 60
            log('MAN %06X: %s not delivered, again in 60 s' % (man, os.path.basename(f)))

    # ---- to the handheld ----

    def delivered(self, man, fn):
        d = os.path.join(SPOOL, 'delivered', '%06X' % man)
        os.makedirs(d, exist_ok=True)
        os.replace(fn, os.path.join(d, os.path.basename(fn)))

    def send_datagram(self, h, g, what, path=None):
        """An envelope as one datagram (acknowledgement asked) in MDP parts. At most WINDOW
        datagrams are in flight to a handheld; the rest wait for acknowledgements."""
        h.outq.append(Outgoing(g, what, path))
        self.pump(h)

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
            did = h.next_id
            h.next_id = h.next_id % 127 + 1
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
                    h.retry[f] = now + 60
            self.pump(h)

    def ensure_service_book(self, h):
        """The handheld's programs have no service without a service record (mail: CMIME,
        address lookup: ALP); a handheld keeps the first record of a UID and ignores later
        ones. A record counts as given when the handheld acknowledges it; one that came back
        or is not acknowledged within two minutes is sent again."""
        have = set(h.state.get('service_books', []))
        if h.state.get('service_book'):
            have.add(h.state['service_book'])
        for cid, uid, name, desc, types in (
                ('CMIME', SERVICE.decode(), 'Bramble', 'Bramble gateway', ADDRESS_TYPES),
                ('ALP', ALP_SERVICE.decode(), 'Bramble lookup', 'Bramble address lookup', None),
                ('IPPP', IPPP_SERVICE.decode(), 'Bramble web', 'Bramble web gateway', None)):
            if uid in have or time.time() - h.sb_sent.get(uid, 0) < 120:
                continue
            rec = rp.service_book_build(uid, MAN, name=name, address='%d@%s' % (h.man, DOMAIN), cid=cid,
                                        description=desc, address_types=types)
            h.txid = (h.txid + 1) & 0x7FFFFFFF
            self.send_datagram(h, rp.service_book_gme(h.txid, rec), 'service book %s (%s)' % (uid, cid),
                               'sb:' + uid)
            h.sb_sent[uid] = time.time()

    def browser(self, h, content):
        """A datagram of the handheld's web browser (IPPP): collect the request; when it is
        complete fetch it in the background and send the answer back."""
        try:
            dg = ippp.decode_datagram(content)
        except ValueError as e:
            log('MAN %06X: browser datagram not decoded (%s): %s' % (h.man, e, content.hex()))
            return
        conn = h.web.setdefault(dg.conn_id, ippp.Connection(dg.conn_id))
        state = conn.feed(dg)
        if state == 'closed':
            log('MAN %06X: browser connection %d closed' % (h.man, dg.conn_id))
            h.web.pop(dg.conn_id, None)
        elif state == 'request':
            req = conn.request()
            log('MAN %06X: browser %s %s (host %s:%s)' % (h.man, req.method, req.path, conn.host, conn.port))
            if not WEB:
                self.done.put((h, conn, ippp.error_response(503, 'The web gateway is off.', req=req)))
                return

            def work():
                try:
                    ans = ippp.fetch(req, conn.host, conn.port)
                except Exception as e:      # any failure becomes an answer, never a lost request
                    ans = ippp.error_response(502, 'Bramble: %s' % e, req=req)
                self.done.put((h, conn, ans))
            threading.Thread(target=work, daemon=True).start()

    def browser_answers(self):
        while True:
            try:
                h, conn, ans = self.done.get_nowait()
            except queue.Empty:
                return
            dgs = conn.response_datagrams(ans)
            log('MAN %06X: browser answer, %d datagrams' % (h.man, len(dgs)))
            for d in dgs:
                h.txid = (h.txid + 1) & 0x7FFFFFFF
                g = rp.gme_build(h.txid, rp.container_build(d.encode(), STORED), [(0x10, IPPP_SERVICE)],
                                 ctype=b'IPPP')
                self.send_datagram(h, g, 'browser datagram %d' % d.seq)
            h.web.pop(conn.conn_id, None)

    def relay_pin(self, h, g, pin):
        """A message from one handheld to another by PIN comes to the gateway (encrypted with
        the handhelds' PIN key): pass it on unchanged to the MAN = PIN, the destination field
        (0x20) replaced by the sender's PIN (0x10)."""
        to = self.handheld(int(pin))
        fields = [(rp.GME_TAG_GATEWAY, str(h.man).encode()) if t == rp.GME_TAG_SERVICE else (t, v)
                  for t, v in g.fields]
        g2 = rp.gme_build(g.txid, g.content, fields, ctype=g.ctype)
        log('MAN %06X: PIN message to %s (MAN %06X), relayed' % (h.man, pin, to.man))
        self.send_datagram(to, g2, 'PIN message from %d' % h.man, 'pin:%d' % h.man)

    def lookup(self, h, content):
        """An address lookup from the handheld: search spool/addressbook.txt (lines
        name;email;phone;fax;pager;pin;company) in name, e-mail and company."""
        try:
            q = rp.alp_parse_request(content)
        except ValueError as e:
            log('MAN %06X: lookup not decoded (%s): %s' % (h.man, e, content.hex()))
            return
        keys = ('name', 'email', 'phone', 'fax', 'pager', 'pin', 'company')
        found = []
        try:
            with open(os.path.join(SPOOL, 'addressbook.txt'), encoding='utf-8') as f:
                for line in f:
                    if not line.strip() or line.startswith('#'):
                        continue
                    rec = dict(zip(keys, [x.strip() for x in line.rstrip('\n').split(';')]))
                    hay = ' '.join(rec.get(k, '') for k in ('name', 'email', 'company')).lower()
                    if all(w in hay for w in (q.query if q.query is not None else '').lower().split()):
                        found.append([(k, rec.get(k, '')) for k in keys])
        except OSError:
            pass
        count = q.count or rp.ALP_COUNT_DEFAULT
        page = found[q.offset:q.offset + count]
        log('MAN %06X: lookup %r: %d found, %d sent from %d' % (h.man, q.query, len(found), len(page), q.offset))
        h.txid = (h.txid + 1) & 0x7FFFFFFF
        g = rp.gme_build(h.txid, rp.container_build(rp.alp_build_results(q.id, page, len(found)), STORED),
                         [(0x10, ALP_SERVICE)], ctype=b'ALP')
        self.send_datagram(h, g, 'lookup answer')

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
                if path in h.sending.values() or path in [x.path for x in h.outq] or not fn.endswith('.txt') \
                        or h.retry.get(path, 0) > time.time():
                    continue
                try:
                    self.send_mail(h, path)
                except Exception as e:  # noqa: BLE001
                    failed = os.path.join(SPOOL, 'failed', md)
                    os.makedirs(failed, exist_ok=True)
                    os.replace(path, os.path.join(failed, fn))
                    log('MAN %06X: %s not sent (%s: %s), moved to failed/%s/'
                        % (man, fn, type(e).__name__, e, md))

    def send_cmime(self, h, content, what, path=None):
        h.txid = (h.txid + 1) & 0x7FFFFFFF
        g = rp.gme_build(h.txid, rp.container_build(content, STORED), [(0x10, SERVICE)])
        self.send_datagram(h, g, what, path)

    def send_mail(self, h, path):
        """An inbox file: a mail (RFC 822, MIME allowed) or, with the header
        X-Bramble-Notice: system|network|registration, a notice in the handheld's inbox."""
        with open(path, encoding='latin-1') as f:
            msg = email.parser.Parser().parse(f)
        self.ensure_service_book(h)
        notice = (msg.get('X-Bramble-Notice') or '').strip().lower()
        text, attachments = '', []
        for part in (msg.walk() if msg.is_multipart() else [msg]):
            if part.is_multipart():
                continue
            name = part.get_filename()
            if name:
                attachments.append((name, len(part.get_payload(decode=True) or b'')))
            elif part.get_content_type() == 'text/plain' and not text:
                text = part.get_payload(decode=True).decode(part.get_content_charset() or 'latin-1', 'replace') \
                    if msg.is_multipart() else part.get_payload()
        text = text.replace('\r\n', '\n')
        if notice in ('system', 'network', 'registration'):
            self.send_cmime(h, rp.notice_build(notice, text), '%s (%s notice)' % (os.path.basename(path), notice), path)
            return
        ref = h.state.get('next_ref', 1)
        h.state['next_ref'] = ref % 0x7FFFFFFF + 1
        sent = h.state.setdefault('sent', {})
        sent[str(ref)] = {'from': msg.get('From', ''), 'subject': msg.get('Subject', ''), 'text': text}
        for k in sorted(sent, key=int)[:-SENT_KEEP]:
            del sent[k]
        h.save()
        prio = 2 if (msg.get('X-Priority', '3').strip()[:1] in ('1', '2')
                     or (msg.get('Importance') or '').lower() == 'high') else None
        full = text.encode('latin-1', 'replace')
        first, total, part_id = full, None, None
        if len(full) > FIRST:
            first, total, part_id = full[:FIRST], len(full), ref
        cc = [a.strip() for a in (msg.get('Cc') or '').split(',') if a.strip()]
        # confirmations asked of the handheld (field 0xF8): bit 1 read receipt
        extra = [(0xF8, b'\x02')] if (msg.get('Disposition-Notification-To') or msg.get('Return-Receipt-To')) else []
        content = rp.mail_build(msg.get('From', 'bramble@localhost'), msg.get('To', str(h.man)),
                                msg.get('Subject', ''), first, cc=cc, reply_to=msg.get('Reply-To'),
                                ref=ref, priority=prio, total=total, part_id=part_id, attachments=attachments,
                                extra=extra)
        self.send_cmime(h, content, '%s (ref %d%s)' % (os.path.basename(path), ref,
                                                       ', first %d of %d' % (FIRST, total) if total else ''), path)

    def datagram(self, data, peer):
        """One datagram from the base; a failure in its handling is logged and the datagram dropped."""
        self.base = peer
        if len(data) < 8 and data[:1] != b'\x5F':
            return
        kind = data[0]
        man = int.from_bytes(data[1:4], 'big')
        try:
            if kind == 0x5F:
                log('the base is up (%s:%d)' % peer)
            elif kind == 0x50:
                self.uplink(man, int.from_bytes(data[4:7], 'big'), data[7], data[8:])
            elif kind & 0xF0 == 0xD0:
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
            r, _, _ = select.select([self.sock], [], [], 1.0)
            if r:
                self.datagram(*self.sock.recvfrom(4096))
            self.browser_answers()
            self.hook_answers()
            self.tick()
            if self.base and time.time() - last >= 2:
                last = time.time()
                self.scan_inbox()


if __name__ == '__main__':
    try:
        Bramble().run()
    except KeyboardInterrupt:
        sys.exit(0)
