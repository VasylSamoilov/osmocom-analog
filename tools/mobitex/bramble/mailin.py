"""Mail from the handheld: into the outbox, confirmed or refused per recipient; recipients that are not
e-mail handed to the hook programs; IAP: to another handheld of ours; read receipts; "More" requests"""
import os
import queue
import subprocess
import threading
import time

import rimproto as rp
from handheld import load_state
from settings import (ADDRESSES, DOMAIN, HOOK_ROUTES, HOOK_TIMEOUT, HOOKS, MAN, MORE_MAX, REG_MAN, SPOOL,
                      address_of, log)

ERR_INVALID_ADDRESS = 0x23
ERR_ORIGINAL_NOT_FOUND = 0x31
ERR_MORE_UNKNOWN = 0x43
RECEIPT_REF, RECEIPT_RECIPIENT, RECEIPT_STATUS = 0xF1, 0xF9, 0xFA
RECEIPT_STATES = {0x10: 'read', 0x20: 'delivered', 0x40: 'error'}
ERROR_TEXT_MAX = 200
SIGKILL = 9
MAN_MAX = 0xFFFFFF
KNOWN_MARKS = ('heard', 'registered', 'service_books', 'service_book')   # state keys of a handheld we know


class MailIn:
    """Mail from the handheld (a part of Bramble)"""

    def save_outbox(self, h, name, text):
        d = os.path.join(SPOOL, 'outbox', '%06X' % h.man)
        os.makedirs(d, exist_ok=True)
        fn = os.path.join(d, time.strftime('%Y%m%d-%H%M%S-') + name)
        with open(fn, 'w') as f:
            f.write(text)
        return fn

    def receipt(self, h, part):
        """A read receipt: into the outbox"""
        r = rp.receipt_parse(part.data)
        status = RECEIPT_STATES.get((r.get(RECEIPT_STATUS) or b'\0')[0], '?')
        oref = int.from_bytes(r.get(RECEIPT_REF, b''), 'big') if r.get(RECEIPT_REF) else None
        fn = self.save_outbox(h, 'receipt-%s.txt' % oref, 'Receipt: %s\nOriginal-Ref: %s\nBy: %s\n' %
                              (status, oref, r.get(RECEIPT_RECIPIENT, b'').decode('latin-1')))
        log('MAN %06X: receipt (%s) for our message %s -> %s' % (h.man, status, oref, fn))

    def original(self, h, m, ref):
        """The text of our mail a reply or forward names, to add to it; '' when it names none, None
        when we no longer have it (the handheld is told)"""
        oref = rp.mail_int(m, rp.TAG_ORIGINAL_REF)
        if oref is None:
            return ''
        orig = h.state.get('sent', {}).get(str(oref))
        if not orig:
            log('MAN %06X: reply/forward to our message %d, which we no longer have: error 0x31'
                % (h.man, oref))
            self.send_cmime(h, rp.error_build(ref, ERR_ORIGINAL_NOT_FOUND), 'error 0x31 (original not found)')
            return None
        return '\n\n-----Original Message-----\nFrom: %s\nSubject: %s\n\n%s' % (
            orig['from'], orig['subject'], orig['text'])

    def recipients(self, m):
        """([(route, address as written, address, name)], [invalid addresses])"""
        recipients, bad = [], []
        own = {a.lower(): str(man) for man, a in ADDRESSES.items()}
        for t in (rp.TAG_TO, rp.TAG_CC, rp.TAG_BCC):
            for v in rp.mail_fields(m, t):
                raw = v.decode('latin-1').partition('\0')[0].strip()
                kind, addr, name = rp.address_kind(v.decode('latin-1'))
                local, _, domain = addr.partition('@')
                if addr.lower() in own:
                    local, domain = own[addr.lower()], DOMAIN
                if kind == 'email' and domain.lower() == DOMAIN.lower() and self.iap_man(local) is not None:
                    kind, addr = 'iap', local      # <MAN>@our domain: one of our handhelds (a reply)
                if kind == 'email' and '@' not in addr:
                    bad.append(addr)
                elif kind == 'iap' and self.iap_man(addr) is None:
                    bad.append(raw)
                else:
                    recipients.append((kind, raw, addr, name))
        return recipients, bad

    def mail_from_handheld(self, h, m, txid):
        """A message, a reply or forward, or a read receipt from the handheld."""
        ref = rp.mail_int(m, rp.TAG_REF) or 0
        receipts = [p for p in rp.flat_parts(m.parts) if p.kind == rp.KIND_RECEIPT]
        if receipts:
            self.receipt(h, receipts[0])
            return
        text = rp.mail_text(m).replace('From: pin:%d' % h.man, 'From: ' + address_of(h.man))
        body = rp.mail_body(m).decode('latin-1')
        quote = self.original(h, m, ref)
        if quote is None:
            return
        text += quote
        body += quote
        subject = b''.join(rp.mail_fields(m, rp.TAG_SUBJECT)[:1]).rstrip(b'\0').decode('latin-1')
        recipients, bad = self.recipients(m)
        if bad:
            log('MAN %06X: invalid address %s: error 0x23' % (h.man, bad))
            error = rp.error_build(ref, ERR_INVALID_ADDRESS, 'invalid address: %s' % ', '.join(bad))
            self.send_cmime(h, error, 'error 0x23 (invalid address)')
            return
        routes = sorted({r[0] for r in recipients})
        text = 'X-Bramble-Route: %s\n' % ' '.join(routes) + text
        fn = self.save_outbox(h, '%08X.eml' % txid, text)
        log('MAN %06X: mail from the handheld (%s) -> %s\n%s' % (h.man, ' '.join(routes), fn, text))
        self.route(h, ref, txid, recipients, subject, body)

    def route(self, h, ref, txid, recipients, subject, body):
        """Each recipient: IAP to its handheld, a hooked route to its hook in the background, the rest
        confirmed (the outbox file has them)"""
        sender = address_of(h.man)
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
                except Exception as e:  # noqa: BLE001  any failure becomes an answer, never a lost one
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

    def run_hook(self, h, route, number, name, sender, subject, text):  # noqa: PLR0913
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
            _, err = p.communicate(text.encode('utf-8', 'replace'), timeout=HOOK_TIMEOUT)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(p.pid, SIGKILL)     # the hook and what it started
            except OSError:
                pass
            p.communicate()
            log('MAN %06X: %s hook for %s: no answer in %g s' % (h.man, route, number, HOOK_TIMEOUT))
            return '%s %s: timeout' % (route, number)
        first = (err.decode('utf-8', 'replace').strip().splitlines() or [''])[0]
        log('MAN %06X: %s hook for %s: exit %d%s'
            % (h.man, route, number, p.returncode, first and ': ' + first))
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
                self.send_cmime(h, rp.error_build(ref, ERR_INVALID_ADDRESS,
                                                  '; '.join(e for a, e in failed)[:ERROR_TEXT_MAX]),
                                'error 0x23 (%s)' % ', '.join(a for a, e in failed))

    def iap_man(self, number):
        """The MAN of "IAP:<n>": n in decimal, 6 to 8 digits, a handheld we have heard from."""
        if not (number.isdigit() and rp.PIN_DIGITS[0] <= len(number) <= rp.PIN_DIGITS[1]):
            return None
        man = int(number)
        if man > MAN_MAX or man in (MAN, REG_MAN):
            return None
        st = self.hh[man].state if man in self.hh else load_state(man)
        return man if any(st.get(k) for k in KNOWN_MARKS) else None

    def deliver_iap(self, h, man, txid, sender, subject, text):  # noqa: PLR0913
        """A message to another handheld of ours: a mail in its inbox."""
        d = os.path.join(SPOOL, 'inbox', '%06X' % man)
        os.makedirs(d, exist_ok=True)
        fn = os.path.join(d, '%s-iap-%06X-%08X.txt' % (time.strftime('%Y%m%d-%H%M%S'), h.man, txid))
        with open(fn + '.tmp', 'w', encoding='latin-1', errors='replace') as f:
            f.write('From: %s\nTo: %s\nSubject: %s\n\n%s'
                    % (sender, address_of(man), ' '.join(subject.split()), text))
        os.replace(fn + '.tmp', fn)
        log('MAN %06X: message to handheld %d (MAN %06X) -> %s' % (h.man, man, man, fn))

    def more(self, h, m):
        """The handheld asks for more of a long text (command 4)."""
        orig = h.state.get('sent', {}).get(str(m.ref))
        if not orig:
            log('MAN %06X: "More" for message %d, which we no longer have: error 0x43' % (h.man, m.ref))
            self.send_cmime(h, rp.error_build(m.ref, ERR_MORE_UNKNOWN), 'error 0x43')
            return
        full = orig['text'].encode('latin-1', 'replace')
        off = m.held
        piece = full[off:off + max(1, min(m.wanted, MORE_MAX))]
        log('MAN %06X: "More" for message %d: %d bytes from %d of %d'
            % (h.man, m.ref, len(piece), off, len(full)))
        self.send_cmime(h, rp.more_build(m.ref, m.part_id, off, len(full), piece), 'more data')
