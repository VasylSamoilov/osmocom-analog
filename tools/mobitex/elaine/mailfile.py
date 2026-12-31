"""A mail file as text for the Palm. A file is a complete mail (RFC 5322, with or without MIME) or a short
hand-written one: 'From: a', 'Subject: b', an empty line, the text, all in UTF-8 and the headers optional.
The Palm shows code page 1252; Ukrainian text is written in Latin letters for it."""
import email
import email.policy
import email.utils
import html.parser
import re
import unicodedata

import cml

# The official transliteration of Ukrainian (Cabinet of Ministers of Ukraine, resolution 55 of 2010).
# The soft sign and the apostrophe are left out.
LATIN = {'а': 'a', 'б': 'b', 'в': 'v', 'г': 'h', 'ґ': 'g', 'д': 'd', 'е': 'e', 'є': 'ie', 'ж': 'zh', 'з': 'z',
         'и': 'y', 'і': 'i', 'ї': 'i', 'й': 'i', 'к': 'k', 'л': 'l', 'м': 'm', 'н': 'n', 'о': 'o', 'п': 'p',
         'р': 'r', 'с': 's', 'т': 't', 'у': 'u', 'ф': 'f', 'х': 'kh', 'ц': 'ts', 'ч': 'ch', 'ш': 'sh',
         'щ': 'shch', 'ь': '', 'ю': 'iu', 'я': 'ia'}
LATIN_AT_WORD_START = {'є': 'ye', 'ї': 'yi', 'й': 'y', 'ю': 'yu', 'я': 'ya'}
APOSTROPHES = "'\u2019\u02bc"
NOT_SHOWN = re.compile('[\0-\x08\x0b-\x1f\x7f]')      # control characters other than tab and line feed
KILOBYTE = 1024
ADDRESS_HEADERS = ('from', 'to', 'cc', 'reply-to')
ENCODED_WORD = '=?'
MAIL_HEADER = re.compile(rb'(from|to|cc|subject|date|received|message-id|mime-version|content-type)[ \t]*:',
                         re.IGNORECASE)
LIST_CHARACTERS = re.compile('[,;:<>"]')


def _latin_letter(last, letter, following):
    """One Ukrainian letter in Latin letters; last is the letter before it in the word, '' at its start, and
    following the character after it"""
    low = letter.lower()
    if low == 'г' and last.lower() == 'з':
        latin = 'gh'          # 'zh' stands for another letter
    else:
        latin = LATIN[low] if last else LATIN_AT_WORD_START.get(low, LATIN[low])
    if letter == low:
        return latin
    in_capitals = following.isupper() if following.lower() in LATIN else last.isupper()
    return latin.upper() if in_capitals else latin.capitalize()


def transliterate(text):
    """text with its Ukrainian letters written in Latin ones; everything else stays"""
    out, last = [], ''
    for i, character in enumerate(text):
        following = text[i + 1:i + 2]
        if character.lower() in LATIN:
            out.append(_latin_letter(last, character, following))
            last = character
        elif not (last and character in APOSTROPHES and following.lower() in LATIN):
            out.append(character)
            last = ''
    return ''.join(out)


def palm_text(text):
    """text as the Palm shows it: a string with one character, U+0000 to U+00FF, for each byte sent"""
    text = NOT_SHOWN.sub('', text.replace('\r\n', '\n').replace('\r', '\n'))
    return cml.palm_bytes(transliterate(unicodedata.normalize('NFC', text))).decode('latin-1')


def from_palm(text):
    """Text received from a Palm, one character for each byte, as Unicode text"""
    return text.encode('latin-1').decode('cp1252', 'replace')


class _HtmlText(html.parser.HTMLParser):
    """The text of an HTML mail, in lines"""
    LINES = ('address', 'blockquote', 'br', 'div', 'h1', 'h2', 'h3', 'h4', 'h5', 'h6', 'hr', 'li', 'ol', 'p',
             'pre', 'table', 'tr', 'ul')
    HIDDEN = ('script', 'style', 'title')

    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.parts = []
        self.hidden = 0

    def handle_starttag(self, tag, _attrs):
        if tag in self.HIDDEN:
            self.hidden += 1
        elif tag in self.LINES:
            self.parts.append('\n')
        elif tag in ('td', 'th'):
            self.parts.append(' ')

    def handle_endtag(self, tag):
        if tag in self.HIDDEN:
            self.hidden = max(0, self.hidden - 1)
        elif tag in self.LINES and tag != 'br':
            self.parts.append('\n')

    def handle_data(self, data):
        if not self.hidden:
            self.parts.append(re.sub(r'\s+', ' ', data))


def html_text(source):
    parser = _HtmlText()
    parser.feed(source)
    parser.close()
    lines = [re.sub(' +', ' ', line).strip() for line in ''.join(parser.parts).split('\n')]
    return re.sub('\n{3,}', '\n\n', '\n'.join(lines)).strip()


def _decoded(data, charset=None):
    """Bytes of a mail as text; without a usable character set UTF-8, else code page 1252"""
    if charset and charset.lower() != 'us-ascii':
        try:
            return data.decode(charset, 'replace')
        except LookupError:
            pass
    try:
        return data.decode('utf-8')
    except UnicodeDecodeError:
        return data.decode('cp1252', 'replace')


def parse(data):
    """The bytes of a mail file as a message of Python's email package. Without one of the usual headers
    before the first empty line all of it is text."""
    head = re.split(rb'\r?\n\r?\n', data, maxsplit=1)[0]
    if not any(MAIL_HEADER.match(line) for line in head.splitlines()):
        data = b'\n' + data
    return email.message_from_bytes(data, policy=email.policy.default)


def _words(text):
    """A header's text with its encoded words decoded. As an unstructured header: addresses stay as they are
    written."""
    return str(email.policy.default.header_factory('subject', text)).strip()


def _mailbox(shown, address):
    """'name <address>', the name in quotes when a list of addresses could not be read otherwise"""
    if LIST_CHARACTERS.search(shown):
        shown = '"%s"' % shown.replace('"', "'")
    return '%s <%s>' % (shown, address) if shown else address


def header(message, name):
    """A header as text, encoded words decoded, or None without it"""
    raw = next((value for key, value in message.raw_items() if key.lower() == name), None)
    if raw is None:
        return None
    text = _decoded(re.sub(r'[\r\n]+', '', raw).encode('utf-8', 'surrogateescape'))
    if name in ADDRESS_HEADERS and ENCODED_WORD in text:
        pairs = email.utils.getaddresses([text])
        listed = [_mailbox(_words(shown), address) for shown, address in pairs if address]
        return ', '.join(listed) or _words(text)
    return _words(text)


def _size(count):
    return '%d KB' % ((count + KILOBYTE - 1) // KILOBYTE) if count >= KILOBYTE else '%d bytes' % count


class _Contents:
    """The texts of a mail and a line for each attachment"""

    def __init__(self):
        self.texts, self.attachments = [], []

    def add(self, part):
        kind = part.get_content_type()
        parts = part.is_multipart()     # not when its boundary is missing
        if parts and kind == 'multipart/alternative':
            self._alternative(part)
        elif parts and part.get_content_maintype() == 'multipart':
            for inner in part.iter_parts():
                self.add(inner)
        elif parts and kind == 'message/rfc822':
            self._forwarded(part.get_payload(0))
        elif kind in ('text/plain', 'text/html') and not part.is_attachment() \
                and not (self.texts and part.get_filename()):
            self._text(part)
        else:
            content = part.get_payload(decode=True)
            size = len(part.as_bytes() if content is None else content)
            self.attachments.append('[attachment %s, %s]' % (part.get_filename() or kind, _size(size)))

    def _alternative(self, part):
        """The same text in several forms, the plainest first: the first that is not blank"""
        chosen = []
        for inner in part.iter_parts():
            form = _Contents()
            form.add(inner)
            self.attachments += form.attachments
            chosen = chosen or form.texts
        self.texts += chosen

    def _forwarded(self, message):
        heads = ['%s: %s' % (name.capitalize(), header(message, name) or '') for name in ('from', 'subject')]
        self.texts.append('\n'.join(['[forwarded mail]', *heads, '', body(message)]))

    def _text(self, part):
        text = _decoded(part.get_payload(decode=True), part.get_content_charset())
        if part.get_content_subtype() == 'html':
            text = html_text(text)
        if text.strip():
            self.texts.append(text.rstrip('\r\n'))


def body(message):
    """The text of a mail: its text parts, each as plain text or else its HTML as text, and the mails
    forwarded in it; then a line for each attachment"""
    contents = _Contents()
    contents.add(message)
    return '\n\n'.join(x for x in (*contents.texts, '\n'.join(contents.attachments)) if x)


def compose(headers, text):
    """The bytes of a short mail file from [(header name, value)] and a text"""
    lines = ['%s: %s' % (name, ' '.join(value.split())) for name, value in headers]
    return ('\n'.join(lines) + '\n\n' + text + '\n').encode('utf-8', 'replace')
