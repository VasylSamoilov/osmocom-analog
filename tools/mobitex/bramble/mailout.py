"""Mail to the handheld: the files of spool/inbox/<MAN>/ as mails (or notices), and the service books a
handheld needs before any of them"""
import email.parser
import os
import time

import rimproto as rp
from settings import (ADDRESS_TYPES, ALP_SERVICE, FIRST, IPPP_SERVICE, KEY_NAME, KEY_SERVICE, KEYS, MAN,
                      REF_MAX, SENT_KEEP, SERVICE, SERVICE_BOOK_AGAIN_S, SPOOL, address_of, log)

NOTICE_KINDS = ('system', 'network', 'registration')
CONFIRM_READ = b'\x02'          # field 0xF8: a read receipt is asked


def _text_and_attachments(msg):
    """The first text/plain part, and (name, size) of each attachment"""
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
    return text.replace('\r\n', '\n'), attachments


class MailOut:
    """Mail to the handheld (a part of Bramble)"""

    def ensure_service_book(self, h):
        """The handheld's programs have no service without a service record (mail: CMIME,
        address lookup: ALP). A record with a UID that the handheld has may need the user's
        consent on the handheld (see rimproto.py), so none is repeated needlessly. A record
        counts as given when the handheld acknowledges it; one that came back or is not
        acknowledged within two minutes is sent again."""
        have = set(h.state.get('service_books', []))
        if h.state.get('service_book'):
            have.add(h.state['service_book'])
        key = KEYS.get(h.man)
        mail_uid = (KEY_SERVICE if key else SERVICE).decode()
        mail_name = 'Bramble secure' if key else 'Bramble'
        for cid, uid, name, desc, types in (
                ('CMIME', mail_uid, mail_name, 'Bramble gateway', ADDRESS_TYPES),
                ('ALP', ALP_SERVICE.decode(), 'Bramble lookup', 'Bramble address lookup', None),
                ('IPPP', IPPP_SERVICE.decode(), 'Bramble web', 'Bramble web gateway', None)):
            if uid in have or time.time() - h.sb_sent.get(uid, 0) < SERVICE_BOOK_AGAIN_S:
                continue
            rec = rp.service_book_build(uid, MAN, name=name, address=address_of(h.man), cid=cid,
                                        description=desc, address_types=types,
                                        key=key if cid == 'CMIME' else None, key_name=KEY_NAME)
            self.send_datagram(h, rp.service_book_gme(h.new_txid(), rec), 'service book %s (%s)' % (uid, cid),
                               'sb:' + uid)
            h.sb_sent[uid] = time.time()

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
                    h.refs.pop(path, None)
                    failed = os.path.join(SPOOL, 'failed', md)
                    os.makedirs(failed, exist_ok=True)
                    os.replace(path, os.path.join(failed, fn))
                    log('MAN %06X: %s not sent (%s: %s), moved to failed/%s/'
                        % (man, fn, type(e).__name__, e, md))

    def keep_sent(self, h, msg, text, ref=None):
        """The mail's reference id, a new one unless given; its sender, subject and text kept under it for
        "More" and replies"""
        if ref is None:
            ref = h.state.get('next_ref', 1)
            h.state['next_ref'] = ref % REF_MAX + 1
        sent = h.state.setdefault('sent', {})
        sent[str(ref)] = {'from': msg.get('From', ''), 'subject': msg.get('Subject', ''), 'text': text}
        for k in sorted(sent, key=int)[:-SENT_KEEP]:
            del sent[k]
        h.save()
        return ref

    def send_mail(self, h, path):
        """An inbox file: a mail (RFC 822, MIME allowed) or, with the header
        X-Bramble-Notice: system|network|registration, a notice in the handheld's inbox."""
        with open(path, encoding='latin-1') as f:
            msg = email.parser.Parser().parse(f)
        self.ensure_service_book(h)
        if h.man in KEYS and not h.has_key():
            return
        notice = (msg.get('X-Bramble-Notice') or '').strip().lower()
        text, attachments = _text_and_attachments(msg)
        if notice in NOTICE_KINDS:
            what = '%s (%s notice)' % (os.path.basename(path), notice)
            self.send_cmime(h, rp.notice_build(notice, text), what, path)
            return
        ref = h.refs[path] = self.keep_sent(h, msg, text, h.refs.get(path))
        prio = rp.PRIORITY_HIGH if (msg.get('X-Priority', '3').strip()[:1] in ('1', '2')
                                    or (msg.get('Importance') or '').lower() == 'high') else None
        full = text.encode('latin-1', 'replace')
        first, total, part_id = full, None, None
        if len(full) > FIRST:
            first, total, part_id = full[:FIRST], len(full), ref
        cc = [a.strip() for a in (msg.get('Cc') or '').split(',') if a.strip()]
        asked = msg.get('Disposition-Notification-To') or msg.get('Return-Receipt-To')
        extra = [(rp.TAG_CONFIRM, CONFIRM_READ)] if asked else []
        content = rp.mail_build(msg.get('From', 'bramble@localhost'), msg.get('To', str(h.man)),
                                msg.get('Subject', ''), first, cc=cc, reply_to=msg.get('Reply-To'),
                                ref=ref, priority=prio, total=total, part_id=part_id, attachments=attachments,
                                extra=extra)
        cut = ', first %d of %d' % (FIRST, total) if total else ''
        what = '%s (ref %d%s)' % (os.path.basename(path), ref, cut)
        self.send_cmime(h, content, what, path)
