"""Mail to the handheld: the files of spool/inbox/<MAN>/ as mails (or notices)"""
import email.errors
import email.header
import email.parser
import hashlib
import html.parser
import os
import time
from dataclasses import dataclass, field

import contacts
import rimproto as rp
from settings import FIRST, KEYS, REF_MAX, SENT_KEEP, SPOOL, log

NOTICE_KINDS = ('system', 'network', 'registration')
CONFIRM_READ = b'\x02'          # field 0xF8: a read receipt is asked
LEVEL_URGENT, LEVEL_NORMAL, LEVEL_MAX = 1, 2, 7
TEXT_FILES = ('.txt', '.csv', '.log', '.md', '.ics', '.htm', '.html')
CARD_TYPES = ('text/vcard', 'text/x-vcard', 'text/directory')
HTML_BLOCKS = ('p', 'div', 'br', 'tr', 'li', 'table', 'h1', 'h2', 'h3', 'h4', 'h5', 'h6')
HTML_HIDDEN = ('script', 'style', 'head')


class _HtmlText(html.parser.HTMLParser):
    """The text of an HTML page"""

    def __init__(self):
        super().__init__()
        self.lines, self.hidden = [''], 0

    def handle_starttag(self, tag, attrs):  # noqa: ARG002  the name is given by HTMLParser
        if tag in HTML_HIDDEN:
            self.hidden += 1
        elif tag in HTML_BLOCKS:
            self.lines.append('')
        elif tag in ('td', 'th'):
            self.lines[-1] += ' '

    def handle_endtag(self, tag):
        if tag in HTML_HIDDEN:
            self.hidden = max(0, self.hidden - 1)
        elif tag in HTML_BLOCKS:
            self.lines.append('')

    def handle_data(self, data):
        if not self.hidden:
            self.lines[-1] += data

    def text(self):
        return '\n'.join(line for line in (' '.join(x.split()) for x in self.lines) if line) + '\n'


def _html_text(page):
    parser = _HtmlText()
    parser.feed(page)
    parser.close()
    return parser.text()


@dataclass
class Body:
    """What the handheld gets of a mail's parts"""
    text: str = ''
    attachments: list = field(default_factory=list)     # (name, size) of those it only lists
    contacts: list = field(default_factory=list)        # (name, the handheld's text of a contact)


def _decoded(part):
    data = part.get_payload(decode=True) or b''
    try:
        text = data.decode(part.get_content_charset() or 'latin-1', 'replace')
    except LookupError:         # a character set that Python does not know
        text = data.decode('latin-1')
    return text.replace('\r\n', '\n')


def _attached(body, part, name):
    """A file in a mail: a vCard becomes contacts, a text goes below the mail, others are listed"""
    kind, ending = part.get_content_type(), os.path.splitext(name)[1].lower()
    if kind in CARD_TYPES or ending == '.vcf':
        cards = contacts.from_vcards(_decoded(part))
        if cards:
            body.contacts += [(contacts.full_name(c), contacts.build(c)) for c in cards]
            return ''
    elif kind.startswith('text/') or ending in TEXT_FILES:
        text = _decoded(part)
        page = kind == 'text/html' or ending in ('.htm', '.html')
        return '\n\n----- %s -----\n%s' % (name, _html_text(text) if page else text)
    body.attachments.append((name, len(part.get_payload(decode=True) or b'')))
    return ''


def _body(msg):
    """The first text/plain part (else the first HTML part as text), then the attached texts"""
    body, page, files = Body(), '', ''
    for part in msg.walk():
        name, kind = part.get_filename(), part.get_content_type()
        if part.is_multipart():
            continue
        if name or kind in CARD_TYPES:
            files += _attached(body, part, name or 'contact.vcf')
        elif kind == 'text/plain' and not body.text:
            mime = msg.is_multipart() or 'Content-Transfer-Encoding' in msg or 'Content-Type' in msg
            body.text = _decoded(part) if mime else part.get_payload().replace('\r\n', '\n')
        elif kind == 'text/html' and not page:
            page = _html_text(_decoded(part))
    body.text = (body.text or page) + files
    return body


@dataclass
class MailFile:
    """A file attached to a mail for a handheld"""
    name: str
    data: bytes
    kind: str                   # its MIME type
    cards: list                 # the contacts in it, each as [(label, value)]
    listed: bool                # the handheld gets only its name and size


def _mail_files(msg):
    files = []
    for part in msg.walk():
        name, kind = part.get_filename(), part.get_content_type()
        if part.is_multipart() or not (name or kind in CARD_TYPES):
            continue
        name, shown = name or 'contact.vcf', Body()
        _attached(shown, part, name)
        cards = contacts.from_vcards(_decoded(part)) if shown.contacts else []
        data = part.get_payload(decode=True) or b''
        files.append(MailFile(name, data, kind, cards, bool(shown.attachments)))
    return files


def _digest(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def stored_files(man, name, digest):
    """The files of a mail that went to a handheld, read from the spool; None when a file of that name with
    that SHA-256 digest is no longer there"""
    for d in ('delivered', 'inbox'):
        path = os.path.join(SPOOL, d, '%06X' % man, name)
        try:
            if _digest(path) != digest:
                continue
            with open(path, encoding='latin-1') as f:
                return _mail_files(email.parser.Parser().parse(f))
        except OSError:
            continue
    return None


def _header(msg, name, default=''):
    """A header line with its encoded words decoded, or as it is if they cannot be decoded"""
    value = msg.get(name)
    if value is None:
        return default
    try:
        return str(email.header.make_header(email.header.decode_header(value)))
    except (LookupError, UnicodeError, email.errors.HeaderParseError):
        return value


def _level(msg, urgent):
    """The notification level: of the header X-Bramble-Level, else 1 for an urgent mail and 2 for others"""
    wanted = (msg.get('X-Bramble-Level') or '').strip()
    if wanted.isdecimal() and LEVEL_URGENT <= int(wanted) <= LEVEL_MAX:
        return int(wanted)
    return LEVEL_URGENT if urgent else LEVEL_NORMAL


class MailOut:
    """Mail to the handheld (a part of Bramble)"""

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

    def keep_sent(self, h, msg, text, ref=None, path=None):  # noqa: PLR0913
        """The mail's reference id, a new one unless given; its sender, subject and text kept under it for
        "More" and replies, and for forwards the name and digest of its file (path) if it has attachments"""
        if ref is None:
            ref = h.state.get('next_ref', 1)
            h.state['next_ref'] = ref % REF_MAX + 1
        sent = h.state.setdefault('sent', {})
        sent[str(ref)] = {'from': _header(msg, 'From'), 'subject': _header(msg, 'Subject'), 'text': text}
        if path and _mail_files(msg):
            sent[str(ref)]['mail'] = [os.path.basename(path), _digest(path)]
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
        body = _body(msg)
        text = body.text
        if notice in NOTICE_KINDS:
            what = '%s (%s notice)' % (os.path.basename(path), notice)
            self.send_cmime(h, rp.notice_build(notice, text), what, path)
            return
        ref = h.refs[path] = self.keep_sent(h, msg, text, h.refs.get(path), path)
        prio = rp.PRIORITY_HIGH if (msg.get('X-Priority', '3').strip()[:1] in ('1', '2')
                                    or (msg.get('Importance') or '').lower() == 'high') else None
        full = text.encode('latin-1', 'replace')
        first, total, part_id = full, None, None
        if len(full) > FIRST:
            first, total, part_id = full[:FIRST], len(full), ref
        cc = [a.strip() for a in (msg.get('Cc') or '').split(',') if a.strip()]
        asked = msg.get('Disposition-Notification-To') or msg.get('Return-Receipt-To')
        extra = [(rp.TAG_LEVEL, bytes([_level(msg, prio)]))]
        if asked:
            extra.append((rp.TAG_CONFIRM, CONFIRM_READ))
        content = rp.mail_build(_header(msg, 'From', 'bramble@localhost'), msg.get('To', str(h.man)),
                                _header(msg, 'Subject'), first, cc=cc, reply_to=msg.get('Reply-To'),
                                ref=ref, priority=prio, total=total, part_id=part_id,
                                attachments=body.attachments, contacts=body.contacts, extra=extra)
        cut = ', first %d of %d' % (FIRST, total) if total else ''
        what = '%s (ref %d%s)' % (os.path.basename(path), ref, cut)
        self.send_cmime(h, content, what, path)
