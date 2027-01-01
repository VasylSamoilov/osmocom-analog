"""Mail from the handheld: into the outbox, confirmed or refused per recipient; recipients that are not
e-mail handed to the hook programs; IAP: to another handheld of ours; the address book search by mail;
read receipts; "More" requests"""
import email.message
import email.policy
import os
import queue
import re
import subprocess
import threading
import time

import contacts
import rimproto as rp
from handheld import load_state
from mailout import stored_files
from settings import (ADDRESS_BOOK, ADDRESSES, DOMAIN, FIND, FIND_MAX, HOOK_ROUTES, HOOK_TIMEOUT, HOOKS, MAN,
                      MORE_MAX, REG_MAN, SPOOL, address_of, log)

ERR_INVALID_ADDRESS = 0x23
ERR_ORIGINAL_NOT_FOUND = 0x31
ERR_MORE_UNKNOWN = 0x43
KIND_FORWARD = b'\x04'          # field 0xF6: the mail is a forward
RECEIPT_REF, RECEIPT_RECIPIENT, RECEIPT_STATUS = 0xF1, 0xF9, 0xFA
RECEIPT_STATES = {0x10: 'read', 0x20: 'delivered', 0x40: 'error'}
ERROR_TEXT_MAX = 200
SIGKILL = 9
MAN_MAX = 0xFFFFFF
KNOWN_MARKS = ('heard', 'registered', 'service_books', 'service_book')   # state keys of a handheld we know


def _files(parts):
    """(file name, content, the contact's fields or None) of the attachments that came with their content"""
    files = []
    for p in rp.flat_parts(parts):
        if p.kind != rp.KIND_ATTACH or not p.data:
            continue
        if p.is_contact():
            fields = contacts.parse(p.data)
            name, data = contacts.full_name(fields) + '.vcf', contacts.to_vcard(fields).encode()
        else:
            fields, name, data = None, p.name or p.type or 'attachment', p.data
        files.append((_file_name(name), data, fields))
    return files


def _file_name(name):
    return re.sub(r'[^\w.-]+', '_', name).strip('.') or 'attachment'


def _mime_mail(sender, to, subject, text, cards, files=()):  # noqa: PLR0913
    """A mail with contacts, each a vCard file, and with other files (MailFile)"""
    msg = email.message.EmailMessage(policy=email.policy.SMTP.clone(linesep='\n'))
    msg['From'], msg['To'], msg['Subject'] = sender, to, ' '.join(subject.split())
    msg.set_content(text)
    for fields in cards:
        msg.add_attachment(contacts.to_vcard(fields).encode(), 'text', 'vcard',
                           filename=contacts.full_name(fields) + '.vcf')
    for file in files:
        kind, _, subtype = file.kind.partition('/')
        if kind == 'message':       # only for a whole mail, which this is not
            kind, subtype = 'application', 'octet-stream'
        msg.add_attachment(file.data, kind, subtype, filename=' '.join(file.name.split()))
    return msg.as_string()


def _with_forwarded(files, forwarded):
    """What goes along with a mail: (files for the outbox, as of _files(); contacts and files for another
    handheld). A contact that the handheld sent itself is not added again. Attached texts are part of the
    forwarded text, so another handheld does not get them as files."""
    cards = [fields for _, _, fields in files if fields]
    sent = {contacts.full_name(fields) for fields in cards}
    outbox, listed = list(files), []
    for file in forwarded:
        new = [c for c in file.cards if contacts.full_name(c) not in sent]
        cards += new
        if new or not file.cards:
            outbox.append((_file_name(file.name), file.data, None))
        if file.listed:
            listed.append(file)
    return outbox, cards, listed


class MailIn:
    """Mail from the handheld (a part of Bramble)"""

    def save_outbox(self, h, name, text, files=()):
        """Write a mail, and next to it its attachments as <mail>-<number>-<name>"""
        d = os.path.join(SPOOL, 'outbox', '%06X' % h.man)
        os.makedirs(d, exist_ok=True)
        fn = os.path.join(d, time.strftime('%Y%m%d-%H%M%S-') + name)
        for number, (file_name, data, _) in enumerate(files, 1):
            path = '%s-%d-%s' % (os.path.splitext(fn)[0], number, file_name)
            with open(path, 'wb') as f:
                f.write(data)
            text = 'X-Bramble-File: %s\n' % os.path.basename(path) + text
        with open(fn, 'w') as f:
            f.write(text)
        return fn

    def put_inbox(self, man, name, text):
        """A mail for a handheld, written as a whole; returns its path"""
        d = os.path.join(SPOOL, 'inbox', '%06X' % man)
        os.makedirs(d, exist_ok=True)
        fn = os.path.join(d, '%s-%s.txt' % (time.strftime('%Y%m%d-%H%M%S'), name))
        with open(fn + '.tmp', 'w', encoding='latin-1', errors='replace') as f:
            f.write(text)
        os.replace(fn + '.tmp', fn)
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
            self.original_gone(h, oref, ref)
            return None
        return '\n\n-----Original Message-----\nFrom: %s\nSubject: %s\n\n%s' % (
            orig['from'], orig['subject'], orig['text'])

    def original_gone(self, h, oref, ref):
        log('MAN %06X: reply/forward to our message %d, which we no longer have: error 0x31' % (h.man, oref))
        self.send_cmime(h, rp.error_build(ref, ERR_ORIGINAL_NOT_FOUND), 'error 0x31 (original not found)')

    def forwarded_files(self, h, m, ref):
        """The files of our mail that a forward names, which the handheld has only by name; None when that
        mail is no longer in the spool (the handheld is told)"""
        oref = rp.mail_int(m, rp.TAG_ORIGINAL_REF)
        kind = b''.join(rp.mail_fields(m, rp.TAG_KIND)[:1])[:1]
        mail = h.state.get('sent', {}).get(str(oref), {}).get('mail')
        if kind != KIND_FORWARD or not mail:
            return []
        files = stored_files(h.man, *mail)
        if files is None:
            self.original_gone(h, oref, ref)
        return files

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
                elif kind == 'email' and addr.lower() == ('%s@%s' % (FIND, DOMAIN)).lower():
                    kind = 'find'
                if kind == 'email' and addr.count('@') != 1:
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
        forwarded = self.forwarded_files(h, m, ref)
        if forwarded is None:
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
        files, cards, listed = _with_forwarded(_files(m.parts), forwarded)
        fn = self.save_outbox(h, '%08X.eml' % txid, text, files)
        log('MAN %06X: mail from the handheld (%s), %d attached -> %s\n%s'
            % (h.man, ' '.join(routes), len(files), fn, text))
        self.route(h, ref, txid, recipients, subject, body, (cards, listed))

    def route(self, h, ref, txid, recipients, subject, body, attached):  # noqa: PLR0913
        """Each recipient: IAP to its handheld with what is attached (contacts, files), a hooked route to
        its hook in the background, a search answered, the rest confirmed (the outbox file has them)"""
        sender = address_of(h.man)
        done, hooked = [], []
        for kind, raw, addr, name in recipients:
            if kind == 'iap':
                self.deliver_iap(h, self.iap_man(addr), txid, sender, subject, body, attached)
                done.append(raw)
            elif kind == 'find':
                self.find(h, txid, subject, body)
                done.append(raw)
            elif kind in HOOK_ROUTES and self.hook(kind):
                hooked.append((kind, raw, addr, name))
            else:
                done.append(raw)
        if hooked:
            self.route_hooked(h, ref, hooked, done, (sender, subject, body))
        elif ref:
            self.send_cmime(h, rp.confirm_build(ref, done), 'delivery confirmation for %d' % ref)

    def route_hooked(self, h, ref, hooked, done, mail):  # noqa: PLR0913
        """Run the hooks of these recipients one after the other in the background; hook_answers() answers"""
        sender, subject, body = mail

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

    def find(self, h, txid, subject, body):
        """A search in the address book by mail: the words are the subject, or the first line of the text
        if there is none. The answer lists the entries found and has each as a contact."""
        query = re.sub(r'^(re|fw|fwd):\s*', '', subject.strip(), flags=re.IGNORECASE)
        query = query or body.strip().partition('\n')[0].strip()
        found = contacts.search(ADDRESS_BOOK, query) if query else []
        shown = [contacts.from_address_book(entry) for entry in found[:FIND_MAX]]
        if not query:
            text = 'Write the name, e-mail address or company you look for as the subject.\n'
        elif not found:
            text = 'Nothing found for "%s".\n' % query
        else:
            text = '%d found for "%s"%s\n' % (len(found), query, '.' if len(found) == len(shown)
                                              else ', the first %d:' % len(shown))
            for fields in shown:
                text += '\n%s\n' % contacts.full_name(fields)
                text += ''.join('%s: %s\n' % f for f in fields if f[0] != contacts.NAME)
        mail = _mime_mail('%s@%s' % (FIND, DOMAIN), address_of(h.man), 'Found: %s' % query, text, shown)
        fn = self.put_inbox(h.man, 'find-%08X' % txid, mail)
        log('MAN %06X: search for %r by mail: %d found -> %s' % (h.man, query, len(found), fn))

    def deliver_iap(self, h, man, txid, sender, subject, text, attached=((), ())):  # noqa: PLR0913
        """A message to another handheld of ours: a mail in its inbox."""
        if any(attached):
            mail = _mime_mail(sender, address_of(man), subject, text, *attached)
        else:
            mail = 'From: %s\nTo: %s\nSubject: %s\n\n%s' % (
                sender, address_of(man), ' '.join(subject.split()), text)
        fn = self.put_inbox(man, 'iap-%06X-%08X' % (h.man, txid), mail)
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
