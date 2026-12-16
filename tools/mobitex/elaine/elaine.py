#!/usr/bin/env python3
"""Minimal Palm.Net "Elaine" (CTP proxy) behind osmocom's Mobitex gateway (--gateway 127.0.0.1:4061).

Datagrams from the base:  MAN (4, BE) | Palm UDP port (2) | server port (2, 0 = not sent) | CTP request
Datagrams to the base:    MAN (4, BE) | Palm UDP port (2) | server port (2) | RMP + CTP response
Returned by the base:     0x80 | 0x08 POSACK | traffic state (1) | MAN (3) | Palm port | server port | the
                          datagram's payload: one of ours the network returned (not delivered, put in the
                          mailbox, or delivered with POSACK; osmocom gateway.c). Logged.
CTP layout: 10-ctp.md and SDK CTP.h. Requests are decoded and logged.
Mail both ways (spool/: inbox/<MAN>/ to the Palm, sent/ from it; nothing lost with a lost reply, 10-ctp 9.3);
web clipping: test pages at http://test.mobitex/ (features, sizes, images, an error page), other hosts from
pages/<host>/ (HTML subset -> CML); https with our own key (ELAINE_KEYS, palmsec.py), else an error reply,
as for unknown commands (13-errors.md).
Activation (activation.py): datagrams 0x40 | sender (3) | addressee (3) | HPDATA payload, both ways, for the
activation MAN; returned ones 0xC0 | ...; and the activation page .../cgi-bin/activation.cgi.
"""
import socket, sys, time, os, datetime
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import activation

_l = os.environ.get('ELAINE_LISTEN', '127.0.0.1:4061')       # where the base's --gateway sends
LISTEN = (_l.rpartition(':')[0], int(_l.rpartition(':')[2]))
SPOOL = os.environ.get('ELAINE_SPOOL', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'spool'))
DOMAIN = os.environ.get('ELAINE_DOMAIN', 'mobitex.local')   # From of sent mail: <MAN>@DOMAIN (the Palm sends no From)
BODY_MAX = int(os.environ.get('ELAINE_BODY_MAX', '5000'))   # a longer body goes in parts (Get More)
RMP_MAX = 512        # RMP receive: at most 512 bytes per datagram incl. the header (10-ctp)
CTP_PORT = int(__import__('os').environ.get('CTP_PORT', '5002'))     # the Palm's proxy: 10.1.134.165 port 5002, RMP over UDP (10-ctp)


class Bits:
    """MSB-first bit reader with CTP's UIntV (10-ctp: 0 | 10+3 | 110+6 | 1110+16 | 1111+32)."""
    def __init__(self, data):
        self.d, self.p = data, 0

    def bit(self):
        b = (self.d[self.p >> 3] >> (7 - (self.p & 7))) & 1
        self.p += 1
        return b

    def bits(self, n):
        v = 0
        for _ in range(n):
            v = v << 1 | self.bit()
        return v

    def align(self):
        self.p = (self.p + 7) & ~7


def uintv(r):
    if not r.bit():
        return 0
    if not r.bit():
        return r.bits(3)
    if not r.bit():
        return r.bits(6)
    if not r.bit():
        return r.bits(16)
    return r.bits(32)


class Writer:
    def __init__(self):
        self.bitsl = []

    def put(self, v, n):
        self.bitsl += [(v >> (n - 1 - i)) & 1 for i in range(n)]

    def uintv(self, v):
        if v == 0:
            self.put(0, 1)
        elif v < 8:
            self.put(0b10, 2); self.put(v, 3)
        elif v < 64:
            self.put(0b110, 3); self.put(v, 6)
        elif v < 65536:
            self.put(0b1110, 4); self.put(v, 16)
        else:
            self.put(0b1111, 4); self.put(v, 32)

    def align(self):
        while len(self.bitsl) % 8:
            self.bitsl.append(0)

    def bytes(self):
        self.align()
        return bytes(int(''.join(map(str, self.bitsl[i:i + 8])), 2) for i in range(0, len(self.bitsl), 8))


def rmp_header(last, seq):
    w = Writer()
    w.put(1 if last else 0, 1)
    w.uintv(seq)
    return w.bytes()


def decode_url_body(r):
    """URL request fields after the CTP head (11-cml-clipper 1), in the clear or decrypted."""
    out = {}
    out['max_kb'], out['part'], out['one'], out['width'] = uintv(r), uintv(r), uintv(r), uintv(r)
    r.bit()
    scheme = r.bits(3)
    url = {0: 'http://', 1: 'https://', 2: 'ftp://'}.get(scheme, '')
    if r.bit():
        while True:
            c = r.bits(5)
            if c == 0:
                break
            url += chr(r.bits(8)) if c == 1 else {2: '.com', 3: 'www.', 4: '/', 5: '.'}.get(c, chr(0x5B + c))
    else:
        while True:
            c = r.bits(8)
            if c == 0:
                break
            url += chr(c)
    out['url'] = url
    # then (10-ctp 3.3): F(1) extensions [F(8) id (>= 128: F(8) len, len bytes) ... 0], U CheckMailHi,
    # U CheckMailLo, F(1) post data [U len, ALIGN, len bytes]
    try:
        if r.bit():
            ext = []
            while True:
                eid = r.bits(8)
                if eid == 0:
                    break
                val = bytes(r.bits(8) for _ in range(r.bits(8))) if eid >= 128 else b''
                ext.append((eid, val))
            out['ext'] = ext
        out['checkmail'] = (uintv(r), uintv(r))
        if r.bit():
            n = uintv(r)
            r.align()
            out['post'] = bytes(r.d[r.p // 8: r.p // 8 + n])
            r.p += 8 * n
    except IndexError:
        pass
    return out


# ---- RMP reassembly (10-ctp section 2): a request longer than one datagram (483 bytes with the RMP header)
# comes as datagrams seq 0..n, all but the last with last=0; each request on a socket of its own ----
RMP_PARTS = {}          # (MAN, Palm port) -> {'t': time of the last part, 'parts': {seq: payload}}
RMP_TIMEOUT = 60.0


def rmp_collect(man, pport, req):
    """The whole request (one RMP datagram, last=1, seq 0) once all its parts are here, else None."""
    r = Bits(req)
    last, seq = r.bit(), uintv(r)
    r.align()
    payload = req[r.p // 8:]
    now = time.time()
    for k in [k for k, v in RMP_PARTS.items() if now - v['t'] > RMP_TIMEOUT]:
        print('  RMP: parts of a request from MAN=%06X port %d dropped (incomplete after %d s): seq %s' % (
            k[0], k[1], RMP_TIMEOUT, sorted(RMP_PARTS[k]['parts'])), flush=True)
        del RMP_PARTS[k]
    if last and seq == 0 and (man, pport) not in RMP_PARTS:
        return req                          # the usual case: one datagram
    e = RMP_PARTS.setdefault((man, pport), {'t': now, 'parts': {}, 'last': None})
    e['t'] = now
    e['parts'][seq] = payload
    if last:
        e['last'] = seq
    if e['last'] is None or any(i not in e['parts'] for i in range(e['last'] + 1)):
        print('  RMP: part seq %d%s of a request from MAN=%06X port %d, waiting for %s' % (
            seq, ' (last)' if last else '', man, pport,
            'the last one' if e['last'] is None else
            'seq ' + ','.join(str(i) for i in range(e['last'] + 1) if i not in e['parts'])), flush=True)
        return None
    whole = b''.join(e['parts'][i] for i in range(e['last'] + 1))
    del RMP_PARTS[(man, pport)]
    print('  RMP: request from MAN=%06X port %d complete, %d datagrams, %d bytes' % (
        man, pport, len(e['parts']), len(whole)), flush=True)
    return rmp_header(True, 0) + whole


def decode_request(req):
    """RMP header + CTP head (+ mail body start), as a dict; 10-ctp."""
    r = Bits(req)
    out = {'rmp_last': r.bit(), 'rmp_seq': uintv(r)}
    r.align()
    out['version'] = uintv(r)
    out['cmd'] = uintv(r)
    out['field3'] = uintv(r)
    out['encrypted'] = r.bit()
    if out['encrypted']:
        # https (10-ctp 5): U keyIndex, ALIGN, the rest is encrypted to the proxy's key (palmsec.py)
        out['key_index'] = uintv(r)
        r.align()
        out['sealed'] = bytes(req[r.p // 8:])
    if out['cmd'] == 0 and not out['encrypted']:
        out.update(decode_url_body(r))
    if out['cmd'] in (CTP_ECHO, CTP_MSGGEN, CTP_DISCARD) and not out['encrypted']:
        # U dataSize, ALIGN, the data (none for MsgGen: dataSize is the size asked for)
        out['data_size'] = uintv(r)
        if out['cmd'] != CTP_MSGGEN:
            r.align()
            out['data'] = bytes(req[r.p // 8: r.p // 8 + out['data_size']])
    if out['cmd'] == 1 and not out['encrypted']:
        out['m1'], out['m2'], out['m3'] = uintv(r), uintv(r), uintv(r)
        out['timeslot'] = r.bits(7)
        out['msgid_word'], out['msgid_long'] = uintv(r), uintv(r)
        if out['msgid_word'] or out['msgid_long']:
            out['date'] = uintv(r)
            n = uintv(r)
            if n:
                r.align(); r.p += 8 * n
        # commands (10-ctp section 9): F(1) more, F(2) type
        sends, others = [], []
        while r.bit():
            t = r.bits(2)
            if t == 1:                      # send mail: F(2), U, U len, ALIGN, len bytes of CML text
                r.bits(2); uintv(r); n = uintv(r); r.align()
                sends.append(bytes(req[r.p // 8: r.p // 8 + n])); r.p += 8 * n
            elif t == 2:                    # get more: U id_w, U id_l, U 0 next / 1 rest, U cursor, U len, [ALIGN bytes]
                v = [uintv(r) for _ in range(4)]; n = uintv(r); data = b''
                if n:
                    r.align(); data = bytes(req[r.p // 8: r.p // 8 + n]); r.p += 8 * n
                others.append(('getmore', v, data))
            else:                           # type 3: U, U len, [ALIGN len bytes]
                uintv(r); n = uintv(r)
                if n:
                    r.align(); r.p += 8 * n
                others.append(('type%d' % t, None))
        out['sends'] = sends
        out['others'] = others
        # extensions (10-ctp 3.2): F(1), then F(8) id (>= 128: F(8) len, len bytes) ..., 0
        try:
            if r.bit():
                while True:
                    eid = r.bits(8)
                    if eid == 0:
                        break
                    val = bytes(r.bits(8) for _ in range(r.bits(8))) if eid >= 128 else b''
                    if eid == 0x83:
                        out['user'] = val.split(b'\0')[0].decode('latin-1')
                    elif eid == 0x82:
                        out['pw_md5'] = val.hex()
                    elif eid == 0x84:
                        out['server_flags'] = val[0] if val else 0
                    else:
                        out.setdefault('ext', []).append((eid, val.hex()))
        except IndexError:
            pass
    return out


def answer(man, port, req):
    """(server port, RMP + CTP response) for a request, or None (no answer)."""
    try:
        q = decode_request(req)
    except IndexError:
        print('  request too short to decode', flush=True)
        return None
    print('  ' + ' '.join('%s=%s' % kv for kv in q.items()), flush=True)
    if q['version'] != 0:
        return None
    if q['encrypted']:
        return CTP_PORT, rmp_split(secure_answer(q))
    if q['cmd'] == 1 and 'unsupported_mail' in q:
        return CTP_PORT, rmp_split(mail_error(q['unsupported_mail']))
    if q['cmd'] == 1:
        bad = mail_auth(man, q)
        if bad:
            return CTP_PORT, rmp_split(mail_error(bad, 0x02260503))
        return CTP_PORT, rmp_split(mail_answer(man, q))
    if q['cmd'] in (CTP_ECHO, CTP_MSGGEN, CTP_DISCARD):
        return CTP_PORT, rmp_split(test_command(q))
    if q['cmd'] == 0 and q.get('url') in ('http:///', 'http://'):
        # The INet library sends this empty URL when a request of more than one datagram found no
        # "multi-packet address" yet (netErrStaleMultiPktAddr): it learns the address from the
        # source of any reply, reads a few bytes and closes the socket (the application then sends
        # the request again). Anything more than one datagram would only be lost. The smallest page.
        print('  empty URL (multi-datagram address probe): the smallest page', flush=True)
        return CTP_PORT, rmp_split(url_page(cml_page('', [])))
    if q['cmd'] == 0 and 'url' in q:
        ext = dict(q.get('ext', []))
        conv = ext[0x85][0] if ext.get(0x85) else CONV_CML
        if conv in (CONV_NONE, CONV_NONE_LZ77):
            return CTP_PORT, rmp_split(url_native(q['url'], q.get('post'), conv, 1 in ext,
                                                  q.get('max_kb', 0), q.get('part', 0)))
        return CTP_PORT, rmp_split(url_response(q['url'], q.get('post')))
    if q['cmd'] == 0:
        return CTP_PORT, rmp_split(url_error('Web clipping is not served by this proxy yet.'))
    return CTP_PORT, rmp_split(url_error('CTP command %d is not served by this proxy.' % q['cmd']))


# ---- CML (11-cml-clipper: Web Library; 5-bit characters 0 end, 1 tag, 2 escape+8 bits, 3 paragraph,
# 4 line break, 5 space, 6-31 a-z; tag 0x11 hyperlink, 0x70 8-bit run, 0x71 CMLEnd) ----
def cml_text(w, t):
    for c in t:
        if 'a' <= c <= 'z':
            w.put(ord(c) - 0x5B, 5)
        elif c == ' ':
            w.put(5, 5)
        elif c == '\n':
            w.put(4, 5)
        else:
            w.put(2, 5); w.put(ord(c) & 0xFF, 8)


def cml_run8(w, t):
    w.put(1, 5); w.put(0x70, 8)
    for c in t:
        w.put(ord(c) & 0xFF, 8)
    w.put(0, 8)


def cml_page(title, items):
    """items: str (text, '\n' = line break) or ('link', href, text)."""
    w = Writer()
    cml_text(w, title); w.put(0, 5)                     # title, TextZ
    for it in items:
        if isinstance(it, str):
            cml_text(w, it)
        else:
            _, href, text = it
            w.put(1, 5); w.put(0x11, 8); w.put(0x020, 10)   # hyperlink, flags: href
            cml_run8(w, href); w.put(0, 5)                  # href TextZ
            cml_text(w, text); w.put(0, 5)                  # link text, end tag
    w.put(1, 5); w.put(0x71, 8)                         # CMLEnd (without it the page is incomplete)
    return w.bytes()


PAGES = os.environ.get('ELAINE_PAGES', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pages'))
TEST = 'http://test.mobitex/'
CTP_MAX_RSP = 1024   # Clipper's request: max response size code 0 = 1 KB, a hint only: the Palm reads more (11-cml-clipper 5)


def _filled(title, total):
    """A page whose whole CTP response (header + CML) is `total` bytes."""
    import cml
    n = 0
    for _ in range(40):
        c = cml.CML(title); c.text('x' * n); b = c.finish()
        size = len(url_page(b))
        if size == total:
            return b
        n += max(1, (total - size) * 8 // 5) if size < total else -1
    return b


SIZE_MAX = 65535


def size_page(total):
    """A page whose whole CTP response (url_page(): header + CML) is exactly `total` bytes: markers
    '#NNNN' (NNNN = the response byte offset the marker starts at), 'x' padding, then 'END' last, so the
    screen shows how much of the page arrived. None if `total` is too small or over SIZE_MAX.
    Serve it with url_page(content, total): the size field must declare exactly `total`."""
    import cml
    if total > SIZE_MAX:
        return None
    h = Writer(); h.uintv(total); h.uintv(0); h.put(0, 1); h.put(0, 1)
    hdr = len(h.bytes())
    c = cml.CML('Size %d' % total)
    room = (total - hdr) * 8                     # bits for the CML

    def bits(t):                                 # CML bits of text t
        m = cml.CML(); n = len(m.w.b); m.text(t); return len(m.w.b) - n
    marker = lambda off: '#%04d ' % off
    tail = bits(' END') + 13                     # + the CMLEnd tag
    while True:
        off = hdr + len(c.w.b) // 8
        if len(c.w.b) + bits(marker(off)) + tail > room:
            break
        c.text(marker(off))
    pad = 0                                      # 'x' (5 bits) until the last byte is the response's last
    while (len(c.w.b) + 5 * pad + tail + 7) // 8 < total - hdr:
        pad += 1
    if (len(c.w.b) + 5 * pad + tail + 7) // 8 != total - hdr:
        return None
    c.text('x' * pad + ' END')
    b = c.finish()
    return b if url_page(b, total) is not None else None


def _test_pictures():
    """Simple 1-bit test pictures (Pillow; 0 = black): name -> image."""
    from PIL import Image, ImageDraw
    pics = {}
    im = Image.new('1', (16, 16), 1); d = ImageDraw.Draw(im)       # 16x16: frame, diagonals
    d.rectangle((0, 0, 15, 15), outline=0); d.line((0, 0, 15, 15), fill=0); d.line((0, 15, 15, 0), fill=0)
    pics['16x16'] = im
    im = Image.new('1', (64, 32), 1); d = ImageDraw.Draw(im)       # 64x32: frame, 8x8 checkers in the middle
    d.rectangle((0, 0, 63, 31), outline=0)
    for y in range(8, 24, 4):
        for x in range(16, 48, 4):
            if (x // 4 + y // 4) % 2:
                d.rectangle((x, y, x + 3, y + 3), fill=0)
    pics['64x32'] = im
    im = Image.new('1', (153, 20), 1); d = ImageDraw.Draw(im)      # full width: ruler, a tick every 10 px
    d.line((0, 19, 152, 19), fill=0)
    for x in range(0, 153, 10):
        d.line((x, 19 - (12 if x % 50 == 0 else 6), x, 19), fill=0)
    d.line((152, 0, 152, 19), fill=0)
    pics['ruler'] = im
    im = Image.new('1', (32, 32), 1); d = ImageDraw.Draw(im)       # centred: a ring with a dot
    d.ellipse((0, 0, 31, 31), outline=0, width=2); d.ellipse((13, 13, 18, 18), fill=0)
    pics['ring'] = im
    im = Image.new('1', (24, 24), 1); d = ImageDraw.Draw(im)       # with a border: a plus
    d.rectangle((10, 2, 13, 21), fill=0); d.rectangle((2, 10, 21, 13), fill=0)
    pics['plus'] = im
    return pics


def images_page():
    """Embedded pictures (Image tag 0x34, flag Embedded: a Palm OS BitmapType in the page,
    11-cml-clipper.md 3.4)."""
    import cml
    p = _test_pictures()
    c = cml.CML('Images')
    c.text('16x16 '); c.image(bitmap=cml.palm_bitmap(p['16x16'])); c.br()
    c.text('64x32'); c.br(); c.image(bitmap=cml.palm_bitmap(p['64x32'])); c.br()
    c.text('full width 153'); c.br(); c.image(bitmap=cml.palm_bitmap(p['ruler'])); c.br()
    c.text('centred'); c.br()
    c.align('center'); c.image(bitmap=cml.palm_bitmap(p['ring']), align=1); c.br(); c.align('left')
    c.text('border 2 '); c.image(bitmap=cml.palm_bitmap(p['plus']), border=2); c.br()
    c.text('alt only: '); c.image(alt='[no picture]'); c.br()
    c.text('END')
    return c.finish()


def test_page(path):
    import cml
    if path in ('', 'index.html'):
        c = cml.CML('Mobitex tests')
        c.text('Test pages\n')
        for href, name in (('features', 'all features'), ('min', 'minimal page'), ('max', 'max size 1024'),
                           ('over', 'over the limit'), ('text', 'text and wrapping'),
                           ('size/1024', '1024 bytes'), ('size/2048', '2048 bytes'), ('size/4096', '4096 bytes'),
                           ('size/8192', '8192 bytes'), ('images', 'embedded images'),
                           ('error', 'error reply'), ('form', 'forms (GET, POST)'), ('hr', 'horizontal rules'),
                           ('no-such-page', 'missing page (404)'),
                           ('https://test.mobitex/secure', 'secure page (https)')):
            c.link(href=href if '://' in href else TEST + href); c.text(name); c.end(); c.br()
        return c.finish()
    if path == 'hr':
        c = cml.CML('Rules')
        for a in ('left', 'center', 'right'):
            c.text(a + ':\n'); c.hr(width=50, percent=True, size=2, align=a)
        c.text('none given:\n'); c.hr(width=50, percent=True, size=2)
        c.link(href=TEST); c.text('back to the tests'); c.end(); c.br()
        return c.finish()
    if path == 'form':
        c = cml.CML('Forms')
        c.text('GET form:\n')
        c.form(TEST + 'echo'); c.input_text('q', value='hello', size=12); c.br(); c.submit('Send GET'); c.end()
        c.text('POST form:\n')
        c.form(TEST + 'echo', post=True); c.input_text('name', size=12); c.br()
        c.input_text('note', value='a b&c', size=12); c.br(); c.submit('Send POST'); c.end()
        c.link(href=TEST); c.text('back to the tests'); c.end(); c.br()
        return c.finish()
    if path == 'secure':
        c = cml.CML('Secure test')
        c.text('This page came encrypted.\n')
        c.link(href=TEST); c.text('back to the tests'); c.end(); c.br()
        return c.finish()
    if path == 'images':
        return images_page()
    if path == 'features':
        import test_features
        return test_features.features()
    if path == 'min':
        return cml.CML('').finish()
    if path == 'max':
        return _filled('Max', CTP_MAX_RSP)
    if path == 'over':
        return _filled('Over', CTP_MAX_RSP + 200)
    if path == 'text':
        c = cml.CML('Text')
        c.text('A long line that has to wrap on the 160 pixel wide screen of the Palm VIIx, twice over.\n')
        c.text('UPPER lower 0123456789 !\"#$%&()*+,-./:;<=>?@[]^_{|}~\n')
        c.text('Latin-1: \u00e9\u00e8\u00fc\u00f1\u00e7 \u00a9 \u00b0 \u00bd\n')
        c.mono(); c.text('mono  spaced'); c.end(); c.br()
        return c.finish()
    return None


def echo_page(url, post):
    """What a form sent: the query of the URL and the POST data, field by field."""
    import cml
    from urllib.parse import parse_qsl
    query = url.split('?', 1)[1] if '?' in url else ''
    c = cml.CML('Echo')
    c.text('Method: %s\n' % ('POST' if post is not None else 'GET'))
    for what, data in (('Query', query), ('POST data', (post or b'').decode('latin-1'))):
        if data:
            c.text('%s: %s\n' % (what, data))
            for k, v in parse_qsl(data, keep_blank_values=True):
                c.text('  %s = %s\n' % (k, v))
    print('  echo: query %r post %r' % (query, post), flush=True)
    c.link(href=TEST + 'form'); c.text('back to the forms'); c.end(); c.br()
    return c.finish()


def url_result(url, post=None):
    """(content, size to declare or None) for a URL, or the bytes of an error reply: a size test page
    declares exactly its size; one that cannot be built gets an error reply, the others the page of
    page_for()."""
    rest = url.split('://', 1)[-1]
    host, _, path = rest.partition('/')
    path = path.split('?', 1)[0]
    if path == 'cgi-bin/activation.cgi':
        return activation.page(url, SPOOL), None
    if host == 'test.mobitex' and path == 'echo':
        return echo_page(url, post), None
    if host == 'test.mobitex' and path == 'error':
        # 13-errors.md 3.1: result 4 (ctpErrServer), detail 404 -> "Page not found. (404)"
        return url_error('Page not found.', 404, 4)
    if host == 'test.mobitex' and path.startswith('size/') and path[5:].isdigit():
        n = int(path[5:])
        b = size_page(n)
        if b is None:
            return url_error('No page of exactly %d bytes: 20 to %d.' % (n, SIZE_MAX), detail=n)
        return b, n
    b = page_for(url)
    if b is None:
        if host == 'test.mobitex' or os.path.isdir(os.path.join(PAGES, host)):
            return not_found(url)
        b = test_page('')           # a host we have no pages for (the built-in PQAs): the test index
    return b, None


def url_response(url, post=None):
    r = url_result(url, post)
    return r if isinstance(r, bytes) else url_page(*r)


# ---- https (10-ctp 5, palmsec.py): only with a key of our own that the Palm was given ('SECU' 'PK') ----
def load_keys():
    """ELAINE_KEYS: key files of palmsec.py genkey, separated by ':' -> {key version: Key}."""
    import palmsec
    keys = {}
    for f in filter(None, os.environ.get('ELAINE_KEYS', '').split(':')):
        k = palmsec.Key.load(f)
        keys[k.version] = k
        print('elaine: https key version %d from %s' % (k.version, f), flush=True)
    return keys


KEYS = None


def secure_answer(q):
    """The reply to an encrypted URL request: errors in the clear (the Palm reads them before any
    decryption), a page as U rspSize, U result 0, ALIGN, then the sealed F(1) no URL, F(1) no
    extensions, ALIGN, content."""
    import palmsec
    global KEYS
    if KEYS is None:
        KEYS = load_keys()
    if not KEYS:
        return url_error('Secure pages are not served by this proxy.')
    if q['cmd'] != 0:
        return url_error('CTP command %d is not served by this proxy.' % q['cmd'])
    try:
        sess, plain = palmsec.open_request(KEYS, q['sealed'])
    except ValueError as e:
        print('  https request not decrypted: %s' % e, flush=True)
        return url_error('Secure request not readable here: %s.' % e)
    u = decode_url_body(Bits(plain))
    print('  https, key version %d, seq %d, plaintext %s' % (sess.version, sess.seq, plain.hex()), flush=True)
    print('  ' + ' '.join('%s=%s' % kv for kv in u.items()), flush=True)
    r = url_result(u['url'], u.get('post'))
    if isinstance(r, bytes):
        return r
    w = Writer()
    w.put(0, 1); w.put(0, 1)
    sealed = palmsec.seal_response(sess, w.bytes() + r[0])

    def build(size):
        w = Writer()
        w.uintv(size); w.uintv(0); w.align()
        return w.bytes() + sealed
    return _ctp_sized(build)


def page_for(url):
    """Local pages: test.mobitex built-ins, else pages/<host>/<path> (.html, HTML subset -> CML), else None."""
    import cml
    rest = url.split('://', 1)[-1]
    host, _, path = rest.partition('/')
    path = path.split('?', 1)[0]
    if host == 'test.mobitex':
        b = test_page(path)
        if b is not None:
            return b
    f = os.path.join(PAGES, host, path or 'index.html')
    if os.path.isfile(f):
        return cml.from_html(open(f, encoding='latin-1').read(), os.path.dirname(f))
    return None


def not_found(url):
    """A page we do not have on a host we serve (test.mobitex, pages/<host>/): an error reply,
    "Page not found. (404)" on the Palm (13-errors 3.1)."""
    print('  page not found: %s' % url, flush=True)
    return url_error('Page not found.', 404, 4)


def _ctp_sized(build, total=None):
    """A CTP response whose first field, U rspSize, is the size of the whole response, the field
    itself included. build(size) -> bytes. Some sizes have two consistent encodings (61 bytes after
    a 2-byte header are 63 bytes; with the 3-byte UIntV of 64 they are 64): the smallest is taken,
    or the one of the given total (None if there is none)."""
    if total is not None:
        b = build(total)
        return b if len(b) == total else None
    size = 0
    for _ in range(6):
        b = build(size)
        if len(b) == size:
            return b
        size = len(b)
    raise ValueError('no consistent response size')


def url_page(content, total=None):
    """URL response: U rspSize (whole response), U result 0, F(1) no URL, F(1) no extensions, ALIGN,
    content (10-ctp 4.2 / 11-cml-clipper). total: the size to declare (None: the smallest consistent one)."""
    def build(size):
        w = Writer()
        w.uintv(size); w.uintv(0); w.put(0, 1); w.put(0, 1)
        return w.bytes() + content
    return _ctp_sized(build, total)


# ---- mail (10-ctp section 9: iMessenger; text coded as CML, as the Palm codes it) ----
def _lc(c):
    return c in (0x20, 0x0D) or 0x61 <= c <= 0x7A


def cmltext_encode(text):
    """Plain text -> CML text as the Palm codes it (with a 4-character lookahead for 8-bit runs)."""
    t = text + b'\0'
    w = Writer(); run = False; i = 0
    while True:
        c = t[i]; i += 1
        if _lc(c):
            if run:
                w.put(0, 8); run = False
            w.put(5 if c == 0x20 else 4 if c == 0x0D else c - 0x5B, 5)
        elif c == 0:
            if run:
                w.put(0, 8)
            w.put(0, 5)
            return w.bytes()
        elif run:
            w.put(c, 8)
        elif any(j >= len(t) or t[j] == 0 or _lc(t[j]) for j in range(i, i + 4)):
            w.put(2, 5); w.put(c, 8)
        else:
            run = True; w.put(1, 5); w.put(0x70, 8); w.put(c, 8)


def cmltext_decode(data):
    """CML text -> plain text, as the Palm decodes it."""
    r = Bits(data); width = 5; single = False; out = bytearray()
    try:
        while True:
            v = r.bits(width)
            if width == 8:
                if v == 0:
                    width = 5; continue
                out.append(v)
                if single:
                    width = 5; single = False
                continue
            if v == 0:
                return bytes(out)
            if v == 1:
                if r.bit():
                    r.p -= 1; tag = r.bits(16)
                else:
                    tag = r.bits(7)
                if tag == 0x70:
                    width = 8
                continue
            if v == 2:
                width = 8; single = True; continue
            out.append(0x0D if v == 4 else 0x20 if v == 5 else v + 0x5B)
    except IndexError:
        return bytes(out)


def mail_fields(simple):
    """'tvalue\\r...' -> [(tag, value)]: t To, r Reply-To, s Subject, z server data, b Body (outgoing)."""
    return [(f[:1].decode('latin-1'), f[1:].decode('latin-1')) for f in simple.split(b'\r') if f]


def palm_secs(dt):
    return int((dt - datetime.datetime(1904, 1, 1)).total_seconds())


def mail_response(records, count, flags=0):
    """records: ('new', id_w, id_l, date, total, data[, cursor]) | ('upd', id_w, id_l, cursor, data) |
    ('ack', code[, type]). Layout: 10-ctp section 9;
    ALIGN counted from the CTP start."""
    def build(length):
        w = Writer()
        w.uintv(length); w.uintv(0); w.align(); w.put(0, 2); w.uintv(count); w.uintv(0); w.uintv(flags)
        for r in records:
            w.put(1, 1)
            if r[0] == 'new':
                _, iw, il, date, tot, data = r[:6]
                cursor = r[6] if len(r) > 6 else 0
                w.put(1, 2); w.uintv(iw); w.uintv(il); w.put(3, 2); w.uintv(cursor); w.put(date, 32)
                w.uintv(tot); w.uintv(0); w.uintv(len(data)); w.align()
                for x in data:
                    w.put(x, 8)
            elif r[0] == 'upd':             # UpdMsg: id_w, id_l, cursor (0 = complete), notes, data
                _, iw, il, cursor, data = r
                w.put(2, 2); w.uintv(iw); w.uintv(il); w.uintv(cursor); w.uintv(0); w.uintv(len(data)); w.align()
                for x in data:
                    w.put(x, 8)
            else:                           # ack: type (1 send, 2 Get More), code
                typ = r[2] if len(r) > 2 else 1
                w.put(3, 2); w.uintv(typ); w.uintv(r[1]); w.uintv(0); w.uintv(0); w.uintv(0)
        w.put(0, 1)
        return w.bytes()
    n = 0
    for _ in range(6):
        b = build(n)
        if len(b) == n:
            break
        n = len(b)
    return b


def rmp_split(ctp):
    """One CTP response as RMP datagrams (seq 0.., last flag on the final one), each <= RMP_MAX."""
    out, seq, pos = [], 0, 0
    while True:
        h = rmp_header(False, seq)
        n = RMP_MAX - len(h)
        last = pos + n >= len(ctp)
        out.append(rmp_header(last, seq) + ctp[pos:pos + n])
        pos += n; seq += 1
        if last:
            return out


def spool_dir(*p):
    d = os.path.join(SPOOL, *p)
    os.makedirs(d, exist_ok=True)
    return d


def parse_mail_file(text):
    """'From: a\\nSubject: b\\n\\nbody' (headers optional) -> [(tag, value)] as iMessenger receives them."""
    hdr, _, body = text.partition('\n\n') if '\n\n' in text else ('', '', text)
    f = {'from': 'postmaster@' + DOMAIN, 'subject': '(no subject)'}
    for line in hdr.splitlines():
        k, _, v = line.partition(':')
        if k.strip().lower() in ('from', 'subject', 'to', 'cc'):
            f[k.strip().lower()] = v.strip()
    fields = [('f', f['from']), ('s', f['subject'])]
    if 'to' in f:
        fields.append(('t', f['to']))
    if 'cc' in f:
        fields.append(('c', f['cc']))
    fields.append(('b', body.replace('\r\n', '\n').replace('\r', '\n').rstrip('\n') or ' '))
    return fields


def mail_date(path):
    """The mail's own date as the Palm wants it (local time): its Date header, else when the file
    arrived in the spool."""
    import email.utils
    try:
        hdr = open(path, errors='replace').read().partition('\n\n')[0]
        for line in hdr.splitlines():
            if line.lower().startswith('date:'):
                return datetime.datetime.fromtimestamp(email.utils.parsedate_to_datetime(line[5:].strip()).timestamp())
        return datetime.datetime.fromtimestamp(os.path.getmtime(path))
    except (OSError, TypeError, ValueError):
        return datetime.datetime.now()


def next_msgid(man):
    p = os.path.join(spool_dir('state'), '%06X.msgid' % man)
    n = int(open(p).read()) + 1 if os.path.exists(p) else 1
    open(p, 'w').write(str(n))
    return n


def mail_state(man, st=None):
    """Per-MAN delivery state (spool/state/<MAN>.json): 'pending' = [[id, file name in delivered/]] sent
    but not yet confirmed by the Palm, 'last_max' = the highest id of the last reply, 'last_sends' =
    hashes of the mails the Palm sent in the last request (acked in the last reply)."""
    import json
    p = os.path.join(spool_dir('state'), '%06X.json' % man)
    if st is None:
        try:
            return json.load(open(p))
        except (OSError, ValueError):
            return {'pending': [], 'last_max': 0, 'last_sends': []}
    json.dump(st, open(p, 'w'))


def mail_answer(man, q):
    """Store the Palm's outgoing mail, ack each send (one ack per send, in order), deliver waiting mail.

    Nothing is lost with a lost reply (10-ctp 9.3): iMessenger's request says how the last one ended.
    (0, 1) = it arrived completely: what it carried is confirmed. A saved message id (w, l) = the
    Palm holds the mails up to id w: the rest of the last reply goes again, first. (0, 2/5/9/16) = out
    of sync: all of it again. (0, 0) = no mail check (send only): nothing is confirmed. A mail the Palm
    sends again because our ack was lost (its Outbox keeps it) is acked again but stored once."""
    import hashlib
    st = mail_state(man)
    w, l = q.get('msgid_word', 0), q.get('msgid_long', 0)
    complete = (w == 0 and l == 1)
    if complete:
        st['pending'] = [e for e in st['pending'] if e[0] > st['last_max']]
    elif w:
        st['pending'] = [e for e in st['pending'] if e[0] > w]
    resend = st['pending'] if (w or l > 1) else []
    if resend:
        print('  last reply not complete (request id %d/%d): %d mails again' % (w, l, len(resend)), flush=True)
    repeat_ok = set(st['last_sends']) if not complete else set()
    records, sends = [], []
    for i, cml in enumerate(q.get('sends', [])):
        fields = mail_fields(cmltext_decode(cml))
        f = dict(fields)
        h = hashlib.sha1(cml).hexdigest()
        if h in repeat_ok:
            sends.append(h)
            print('  mail from the Palm again (our ack was lost): acked, not stored twice', flush=True)
        else:
            rcpts = [x for x in f.get('t', '').replace(',', '\n').split('\n') if x.strip()]
            unknown = [x for x in rcpts if '@' not in x and local_man(x) is None]
            if not rcpts or unknown:
                print('  mail from the Palm refused: unknown recipient %r' % (unknown or rcpts), flush=True)
                records.append(('ack', 0x02260309))      # 13-errors 3.4 variant: stays in the Outbox
                continue
            if len(f.get('b', '')) > SEND_MAX:
                print('  mail from the Palm refused: %d characters, more than %d' % (len(f.get('b', '')), SEND_MAX),
                      flush=True)
                records.append(('ack', 0x02280808))      # 13-errors 3.5: "Request too big"
                continue
            for x in rcpts:                             # to one of our users: into that Palm's inbox
                lm = local_man(x)
                if lm is not None:
                    ln = time.strftime('%Y%m%d-%H%M%S') + '-from-%06X-%d.txt' % (man, i)
                    sender = next((a['user'] for a in accounts().values() if a.get('man') == man), '%06X' % man)
                    with open(os.path.join(spool_dir('inbox', '%06X' % lm), ln), 'w') as fo:
                        fo.write('From: %s@%s\nSubject: %s\n\n%s\n' % (sender, DOMAIN, f.get('s', ''), f.get('b', '')))
                    print('  mail to our user %s: into the inbox of MAN %06X' % (x.strip(), lm), flush=True)
            name = time.strftime('%Y%m%d-%H%M%S') + '-%06X-%d.txt' % (man, i)
            with open(os.path.join(spool_dir('sent'), name), 'w') as fo:
                fo.write('From: %06X@%s\nTo: %s\nSubject: %s\n\n%s\n' % (
                    man, DOMAIN, f.get('t', '').replace('\n', ', '), f.get('s', ''), f.get('b', '')))
            print('  mail from the Palm stored: %s  %s' % (name, fields), flush=True)
            sends.append(h)                             # only accepted mails count as sent (repeats)
        records.append(('ack', 0))
    inbox = spool_dir('inbox', '%06X' % man)
    delivered = spool_dir('delivered', '%06X' % man)
    for o in q.get('others', []):
        if o[0] != 'getmore':
            continue
        (iw, il, mx, cursor), raw = o[1], o[2]
        sd = dict(mail_fields(cmltext_decode(raw))).get('z', '') if raw else ''
        path = os.path.join(delivered, os.path.basename(sd)) if sd else ''
        if not sd or not os.path.isfile(path):
            print('  Get More for id %d/%d at %d: no such message (server data %r)' % (iw, il, cursor, sd), flush=True)
            # class 6: "Message Unavailable. Partially viewed messages are deleted from your mailbox
            # after 30 days" (13-errors)
            records.append(('ack', 0x01F40006, 2))
            continue
        body = dict(parse_mail_file(open(path, errors='replace').read())).get('b', '')
        # the third value is the user's choice in "Retrieve More": 0 Get Next (the next part), 1 Get
        # Rest (all that is left), or a number of characters (Get Rest capped, e.g. 6000)
        part = body[cursor:cursor + BODY_MAX] if mx == 0 else body[cursor:] if mx == 1 else body[cursor:cursor + mx]
        nxt = cursor + len(part) if cursor + len(part) < len(body) else 0
        fields = [('b', part)] + ([('z', sd)] if nxt else [])
        data = cmltext_encode(b''.join(t.encode() + v.encode('latin-1', 'replace') + b'\r' for t, v in fields))
        records.append(('ack', 0, 2))
        records.append(('upd', iw, il, nxt, data))
        print('  Get More for %s (id %d/%d): chars %d..%d of %d%s' % (
            sd, iw, il, cursor, cursor + len(part), len(body), ', more left' if nxt else ', complete'), flush=True)
    new, size, pending = [], 0, []

    def record(mid, fields, name=None, path=None):
        # a body longer than BODY_MAX goes in parts: the first now, the rest on Get More; the
        # cursor says how much was sent, 'z' (server data, sent back with Get More) names the file.
        # The size is that of every field the Palm gets, the whole body and 'z' included: the Palm
        # counts what it holds against it ("characters left", unsigned).
        cursor = 0
        body = dict(fields).get('b', '')
        tot = sum(len(v) for t, v in fields)
        if name and len(body) > BODY_MAX:
            fields = [(t, v[:BODY_MAX] if t == 'b' else v) for t, v in fields] + [('z', name)]
            cursor = BODY_MAX
            tot += len(name)
        text = b''.join(t.encode() + v.encode('latin-1', 'replace') + b'\r' for t, v in fields)
        data = cmltext_encode(text)
        date = mail_date(path) if path else datetime.datetime.now()
        return data, ('new', mid, 1, palm_secs(date), tot, data, cursor)

    for mid, name in resend:
        fields = parse_mail_file(open(os.path.join(delivered, name), errors='replace').read())
        data, rec = record(mid, fields, name, os.path.join(delivered, name))
        if len(new) == 50 or (new and size + len(data) > 5000):
            break
        new.append(rec); size += len(data); pending.append([mid, name])
        print('  mail to the Palm again: %s id %d' % (name, mid), flush=True)
    left = len(resend) - len(pending)
    for name in sorted(os.listdir(inbox)) if not left else []:
        fields = parse_mail_file(open(os.path.join(inbox, name), errors='replace').read())
        data, rec = record(0, fields)
        if len(new) == 50 or (new and size + len(data) > 5000):   # at most 50 / 5000 text bytes per reply
            break
        mid = next_msgid(man)
        data, rec = record(mid, fields, name, os.path.join(inbox, name))
        new.append(rec); size += len(data); pending.append([mid, name])
        os.replace(os.path.join(inbox, name), os.path.join(delivered, name))
        print('  mail to the Palm: %s id %d  %s' % (name, mid, fields), flush=True)
    more = 1 if (left or os.listdir(inbox)) else 0
    # what this reply carries is pending until the Palm confirms it; older unconfirmed ones not
    # sent again this time stay pending too
    sent_ids = {e[0] for e in pending}
    st['pending'] = sorted([e for e in st['pending'] if e[0] not in sent_ids] + pending)
    st['last_max'] = max(sent_ids) if sent_ids else st['last_max']
    st['last_sends'] = sends
    mail_state(man, st)
    # flags bit 0: more waiting; bit 2: drop ids already held, for the mails sent again
    return mail_response(records + new, count=len(new), flags=more | (4 if resend else 0))


MAIL_AUTH = os.environ.get('ELAINE_MAIL_AUTH', '')        # 'strict': only MANs with an account
SEND_MAX = int(os.environ.get('ELAINE_SEND_MAX', '20000'))  # a longer outgoing mail is refused


def accounts():
    import activation
    return activation.load_accounts(SPOOL)


def mail_auth(man, q):
    """None when the mail request may go on, else the text for an Authentication Error (13-errors 3.4).
    The accounts are those our activation made (spool/accounts.json): when the Palm sends a user name and
    password (iMessenger does when both are set), they must be the account's. ELAINE_MAIL_AUTH=strict
    also refuses a MAN without an account."""
    a = next((x for x in accounts().values() if x.get('man') == man), None)
    if a is None:
        if MAIL_AUTH == 'strict':
            print('  mail: MAN %06X has no account: Authentication Error' % man, flush=True)
            return 'No account for this handheld.'
        return None
    user, pw = q.get('user'), q.get('pw_md5')
    if user is not None and user.lower() != a['user'].lower():
        print('  mail: MAN %06X sent user %r, the account is %r: Authentication Error' % (man, user, a['user']), flush=True)
        return 'Wrong user name.'
    if pw is not None and pw != a.get('pw_md5'):
        print('  mail: MAN %06X sent a wrong password: Authentication Error' % man, flush=True)
        return 'Wrong password.'
    if MAIL_AUTH == 'strict' and pw is None:
        print('  mail: MAN %06X sent no password: Authentication Error' % man, flush=True)
        return 'No password sent.'
    return None


def local_man(addr):
    """The MAN of one of our users for an address 'user', 'user@DOMAIN' or '<MAN>@DOMAIN', else None."""
    addr = addr.strip().strip('<>').lower()
    local, _, dom = addr.partition('@')
    if dom and dom != DOMAIN.lower():
        return None
    for a in accounts().values():
        if a.get('user', '').lower() == local:
            return a['man']
    try:
        return int(local, 16) if dom and len(local) == 6 else None
    except ValueError:
        return None


def mail_error(text, code=0):
    """Mail error reply: U length 4+n, U result 7 (ctpErrMsgProxy), ALIGN, F(32) code, n bytes of CML
    text (10-ctp: iMessenger decodes the text as CML, so it is CML-coded; 13-errors.md 1.3 for
    the code bits)."""
    t = cmltext_encode(text.encode('latin-1', 'replace')) if text else b''
    w = Writer()
    w.uintv(4 + len(t)); w.uintv(7); w.align(); w.put(code, 32)
    return w.bytes() + t


# ---- CTP's test commands and content conversions (Palm OS SDK CTP.h; Palm.Net patent US 2001/0032254 A1,
# "CTP Commands") ----
CTP_ECHO, CTP_MSGGEN, CTP_DISCARD = 2, 3, 4
CONV_CML, CONV_CML8, CONV_NONE_LZ77, CONV_NONE = 0, 1, 2, 3     # ctpConvXXX (ctpExtConvertTo, 0x85; 2 as in SDK 4.0)
CTP_WARN_TRUNCATED = 0x8000


def test_command(q):
    """Echo: the request's data back; MsgGen: dataSize bytes 0, 1, 2, ...; Discard: no data.
    U rspSize (the whole response, as for URLs), U result 0, ALIGN, the data."""
    n = q.get('data_size', 0)
    data = {CTP_ECHO: q.get('data', b''), CTP_MSGGEN: bytes(i & 0xFF for i in range(min(n, 8192)))}.get(q['cmd'], b'')
    print('  CTP %s: %d bytes' % ({CTP_ECHO: 'echo', CTP_MSGGEN: 'message generation', CTP_DISCARD: 'discard'}[q['cmd']],
                                  n), flush=True)

    def build(size):
        w = Writer()
        w.uintv(size); w.uintv(0); w.align()
        return w.bytes() + data
    return _ctp_sized(build)


MIME = {'.html': 'text/html', '.htm': 'text/html', '.txt': 'text/plain', '.gif': 'image/gif',
        '.jpg': 'image/jpeg', '.jpeg': 'image/jpeg', '.png': 'image/png'}


def native_for(url, post=None):
    """(bytes, MIME type) of a URL in its own format (ctpConvNone), or None: files under pages/<host>/
    as they are; test.mobitex: the index as HTML, echo and size/N as text."""
    rest = url.split('://', 1)[-1]
    host, _, path = rest.partition('/')
    path = path.split('?', 1)[0]
    if host == 'test.mobitex':
        if path in ('', 'index.html'):
            links = ''.join('<a href="%s">%s</a><br>\n' % (h, h) for h in ('echo', 'size/1024', 'size/4096'))
            return ('<html><head><title>Mobitex tests</title></head><body>\n<p>Test pages (raw)</p>\n%s'
                    '</body></html>\n' % links).encode(), 'text/html'
        if path == 'echo':
            return ('URL: %s\nPOST: %s\n' % (url, (post or b'').decode('latin-1'))).encode('latin-1'), 'text/plain'
        if path.startswith('size/') and path[5:].isdigit():
            n = min(int(path[5:]), 65536)
            line = b'0123456789abcdefghijklmnopqrstuvwxyz\n'
            return (line * (n // len(line) + 1))[:n], 'text/plain'
    f = os.path.join(PAGES, host, path or 'index.html')
    if os.path.isfile(f):
        return open(f, 'rb').read(), MIME.get(os.path.splitext(f)[1].lower(), 'application/octet-stream')
    return None


def url_native(url, post, conv, inc_http, max_kb, part):
    """URL response in the content's own format (ctpConvNone), as INetLib applications ask for it:
    F(1) no URL, F(1) extensions: 128 ContentType [, 131 UntruncatedSize], 0; ALIGN; the bytes, with
    the HTTP response header in front if asked (ctpExtIncHTTPResponse). A response longer than the
    client takes ((max_kb + 1) KB) is cut into parts: result ctpWarnTruncated, part N from the request.
    ConvertTo none with LZ77 (2): the same bytes in Palm's LZ77 format (lz77.py), ContentEncoding "lz77"."""
    r = native_for(url, post)
    if r is None:
        return not_found(url)
    body, mime = r
    if inc_http:
        body = ('HTTP/1.0 200 OK\r\nContent-Type: %s\r\nContent-Length: %d\r\n\r\n' % (mime, len(body))).encode() + body
    limit = (max_kb + 1) * 1024
    result, total, full = 0, len(body), body
    lz = conv == CONV_NONE_LZ77
    if lz:
        import lz77
        body = lz77.compress(full)

    def build(size):
        w = Writer()
        w.uintv(size); w.uintv(result); w.put(0, 1); w.put(1, 1)
        ext = [(128, mime.encode()[:31])]
        if lz:
            ext.append((129, b'lz77'))
        if result:
            ext.append((131, total.to_bytes(4, 'big')))
        for eid, val in ext:
            w.put(eid, 8); w.put(len(val), 8)
            for b in val:
                w.put(b, 8)
        w.put(0, 8)
        w.align()
        return w.bytes() + body
    b = _ctp_sized(build)
    if len(b) > limit:
        # the whole response (header too) within the client's maximum: its buffer is that size
        result = CTP_WARN_TRUNCATED
        body = b''
        room = limit - len(_ctp_sized(build)) - 4
        if lz:
            # a compressed stream cannot be cut: compress the longest prefix that fits
            lo, hi = 0, len(full) - part * room
            src = full[part * room:]
            while lo < hi:
                mid = (lo + hi + 1) // 2
                if len(lz77.compress(src[:mid])) <= room:
                    lo = mid
                else:
                    hi = mid - 1
            body = lz77.compress(src[:lo])
        else:
            body = full[part * room:(part + 1) * room]
        b = _ctp_sized(build)
    print('  native %s%s, %d bytes%s, response %d bytes%s' % (
        mime, ' LZ77-compressed' if lz else '', total, ' with the HTTP header' if inc_http else '', len(b),
        ' (part %d, truncated to the %d KB asked for)' % (part, limit // 1024) if result else ''), flush=True)
    return b


def url_error(text, detail=1, result=3):
    """URL error reply: U rspSize (whole response incl. header), U result (3 ctpErrProxy), ALIGN,
    F(32) detail, the rest = reason text (10-ctp 4.2).
    Clipper shows the text (as "text (detail)") only when the detail is not 0; with detail 0 it
    shows its own text for the result instead (13-errors.md 1.2)."""
    t = text.encode('latin-1', 'replace')

    def build(size):
        w = Writer()
        w.uintv(size); w.uintv(result); w.align(); w.put(detail, 32)
        return w.bytes() + t
    return _ctp_sized(build)


TRAFFIC_STATES = ('OK', 'FROM_MAIL', 'IN_MAIL', 'NO_TRANSFER', 'ILLEGAL', 'CONGEST', 'ERROR', '7')


def main():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(LISTEN)
    print('elaine: listening on %s:%d' % LISTEN, flush=True)
    # the base's gateway address: ELAINE_GATEWAY (host:port, the base's --gateway-bind), else known
    # from the base's first datagram; needed to send the network's own orders (deactivation)
    g = os.environ.get('ELAINE_GATEWAY', '')
    gateway = (g.rpartition(':')[0], int(g.rpartition(':')[2])) if g else None
    waiting_told = False
    s.settimeout(2.0)
    while True:
        if not gateway and not waiting_told and os.path.exists(os.path.join(SPOOL, 'deactivate.txt')) \
                and os.path.getsize(os.path.join(SPOOL, 'deactivate.txt')):
            print('elaine: a deactivation waits until the base is known (ELAINE_GATEWAY or its first datagram)',
                  flush=True)
            waiting_told = True
        if gateway:
            for man, pl in activation.deactivate_requests(SPOOL):
                s.sendto(bytes([0x40]) + man.to_bytes(3, 'big') + activation.ACT_MAN.to_bytes(3, 'big') + pl, gateway)
        try:
            data, peer = s.recvfrom(4096)
        except socket.timeout:
            continue
        gateway = peer
        if len(data) < 8:
            continue
        if data[0] == 0x40:
            # HPDATA for the activation MAN (gateway.c), passed on as it is
            global KEYS
            if KEYS is None:
                KEYS = load_keys()
            a = activation.handle(data, KEYS, SPOOL)
            if a is not None:
                s.sendto(a, peer)
                print('  activation reply, %d bytes: %s' % (len(a) - 7, a[7:].hex()), flush=True)
            continue
        if data[0] & 0xC0 == 0xC0:
            print('%s returned: activation reply to MAN=%06X, traffic state %s%s' % (
                time.strftime('%H:%M:%S'), int.from_bytes(data[1:4], 'big'), TRAFFIC_STATES[data[0] & 7],
                ' (positive acknowledgement)' if data[0] & 0x08 else ''), flush=True)
            continue
        if data[0] & 0x80:
            # the network returned one of our datagrams (gateway.c: 0x80 | 0x08 POSACK | traffic state)
            ts = data[0] & 7
            print('%s returned: MAN=%06X port %d, traffic state %s%s, %d bytes' % (
                time.strftime('%H:%M:%S'), int.from_bytes(data[1:4], 'big'), int.from_bytes(data[4:6], 'big'),
                TRAFFIC_STATES[ts], ' (positive acknowledgement)' if data[0] & 0x08 else '', len(data) - 8),
                flush=True)
            continue
        man = int.from_bytes(data[0:4], 'big')
        pport = int.from_bytes(data[4:6], 'big')
        sport = int.from_bytes(data[6:8], 'big')
        req = data[8:]
        print('%s request MAN=%06X port %d -> %d: %s' % (time.strftime('%H:%M:%S'), man, pport, sport, req.hex()),
              flush=True)
        req = rmp_collect(man, pport, req)
        if req is None:
            continue
        a = answer(man, pport, req)
        if a is not None:
            sport, rsp = a
            for dg in (rsp if isinstance(rsp, list) else [rsp]):
                s.sendto(data[0:6] + sport.to_bytes(2, 'big') + dg, peer)
                print('  response from port %d, %d bytes: %s' % (sport, len(dg), dg.hex()), flush=True)


if __name__ == '__main__':
    sys.exit(main())
