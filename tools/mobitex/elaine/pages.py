"""The web pages Elaine serves: the test pages at http://test.mobitex/, pages/<host>/ (an HTML subset
converted to CML), the activation page, and the same content in its own format for INetLib applications
(ctpConvNone). docs/mobitex/11-cml-clipper.md, 13-errors.md."""
import logging
import os
from typing import NamedTuple, Optional
from urllib.parse import parse_qsl, urlencode

import activation
import clips_match
import cml
import ctp
import mobilereg
import settings

TEST_HOST = 'test.mobitex'
TEST = 'http://%s/' % TEST_HOST
ACTIVATION_PATH = 'cgi-bin/activation.cgi'
SIZE_PATH = 'size/'
APPS_PATH = 'apps'            # the sample applications (apps.py)
CLIPS_PATH = 'clips'          # the catalogs of the Palms' own web clipping applications (clips.py)
SIZE_MAX = 65535              # the largest size page: its size is a 16-bit UIntV
NATIVE_SIZE_MAX = 65536
CLIPPER_RESPONSE_MAX = 1024   # Clipper's maximum response code 0 = 1 KB, a hint only: the Palm reads more
OVER_THE_LIMIT = 200          # bytes the 'over' page has beyond that
FILL_ROUNDS = 40
CML_END_BITS = 13             # the CMLEnd tag: 5-bit tag character and its 8-bit number
CML_LETTER_BITS = 5
NOT_FOUND = 404
SAMPLE_FAILED = 500           # HTTP status shown when a sample page raised an error
TEST_PICTURE_WIDTH = 153      # the widest picture the screen shows whole
MIME = {'.html': 'text/html', '.htm': 'text/html', '.txt': 'text/plain', '.gif': 'image/gif',
        '.jpg': 'image/jpeg', '.jpeg': 'image/jpeg', '.png': 'image/png'}
MIME_DEFAULT = 'application/octet-stream'
HTTP_HEADER = 'HTTP/1.0 200 OK\r\nContent-Type: {}\r\nContent-Length: {}\r\n\r\n'
# sites made for old computers and slow links, linked from the index unless ELAINE_WEB=0
WEB_INDEX = (('FrogFind search', 'http://frogfind.com/'),
             ('68k.news', 'http://68k.news/'),
             ('wiby.me search', 'http://wiby.me/'),
             ('DuckDuckGo lite', 'http://lite.duckduckgo.com/lite/'),
             ('Legible News', 'http://legiblenews.com/'),
             ('CNN lite', 'http://lite.cnn.com/'),
             ('BBC News, with pictures', 'http://feeds.bbci.co.uk/news/rss.xml'),
             ('NPR News, with pictures', 'http://feeds.npr.org/1001/rss.xml'),
             ('TheOldNet', 'http://theoldnet.com/'))
OPEN_PATH = 'open'            # the index's form: the URL typed on the Palm is fetched from the web
WIKIPEDIA_PATH = 'wikipedia'  # the index's Wikipedia search
PROTOWEB_PATH = 'protoweb'    # the index's old-web form: the URL fetched through Protoweb's proxy
WEB_FAILED = 502
# hosts of the Palms' built-in applications: without ELAINE_EMULATE_PALM_CLIPS they get the test index
BUILT_IN_HOSTS = ('palm.com', 'palm.net', 'abcnews.go.com')

log = logging.getLogger('elaine')


class Page(NamedTuple):
    content: bytes                 # CML
    total: Optional[int] = None    # the response size to declare (a size test page), None: any


class ErrorReply(NamedTuple):
    response: bytes                # a whole CTP error response


def split_url(url):
    """(host, path without the query)"""
    host, _, path = url.split('://', 1)[-1].partition('/')
    return host, path.split('?', 1)[0]


def page_response(page, extensions=()):
    # a page made for an exact size without extensions comes out a few bytes longer with them
    response = ctp.url_page(page.content, page.total, extensions)
    return response if response is not None else ctp.url_page(page.content, None, extensions)


def _filled(title, total):
    """A page whose whole response is total bytes"""
    size = 0
    content = b''
    for _ in range(FILL_ROUNDS):
        page = cml.CML(title)
        page.text('x' * size)
        content = page.finish()
        length = len(ctp.url_page(content))
        if length == total:
            return content
        size += max(1, (total - length) * 8 // CML_LETTER_BITS) if length < total else -1
    return content


def _text_bits(text):
    page = cml.CML()
    start = page.w.bit_count
    page.text(text)
    return page.w.bit_count - start


def size_page(total):
    """A page whose whole response is exactly total bytes: markers '#NNNN' (the response byte offset the
    marker starts at), 'x' padding, then 'END' last, so the screen shows how much of the page arrived.
    None if total is too small or over SIZE_MAX. Its response must declare exactly total."""
    if total > SIZE_MAX:
        return None
    header = len(ctp.page_head(total))
    page = cml.CML('Size %d' % total)
    room = (total - header) * 8
    tail = _text_bits(' END') + CML_END_BITS
    while True:
        offset = header + page.w.bit_count // 8
        if page.w.bit_count + _text_bits('#%04d ' % offset) + tail > room:
            break
        page.text('#%04d ' % offset)
    pad = 0
    while (page.w.bit_count + CML_LETTER_BITS * pad + tail + 7) // 8 < total - header:
        pad += 1
    if (page.w.bit_count + CML_LETTER_BITS * pad + tail + 7) // 8 != total - header:
        return None
    page.text('x' * pad + ' END')
    content = page.finish()
    return content if ctp.url_page(content, total) is not None else None


def _test_pictures():
    """Simple 1-bit test pictures (Pillow; 0 = black): name -> image"""
    from PIL import Image, ImageDraw
    pictures = {}
    image = Image.new('1', (16, 16), 1)
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, 15, 15), outline=0)
    draw.line((0, 0, 15, 15), fill=0)
    draw.line((0, 15, 15, 0), fill=0)
    pictures['16x16'] = image
    image = Image.new('1', (64, 32), 1)
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, 63, 31), outline=0)
    for y in range(8, 24, 4):
        for x in range(16, 48, 4):
            if (x // 4 + y // 4) % 2:
                draw.rectangle((x, y, x + 3, y + 3), fill=0)
    pictures['64x32'] = image
    image = Image.new('1', (TEST_PICTURE_WIDTH, 20), 1)
    draw = ImageDraw.Draw(image)
    draw.line((0, 19, TEST_PICTURE_WIDTH - 1, 19), fill=0)
    for x in range(0, TEST_PICTURE_WIDTH, 10):
        draw.line((x, 19 - (12 if x % 50 == 0 else 6), x, 19), fill=0)
    draw.line((TEST_PICTURE_WIDTH - 1, 0, TEST_PICTURE_WIDTH - 1, 19), fill=0)
    pictures['ruler'] = image
    image = Image.new('1', (32, 32), 1)
    draw = ImageDraw.Draw(image)
    draw.ellipse((0, 0, 31, 31), outline=0, width=2)
    draw.ellipse((13, 13, 18, 18), fill=0)
    pictures['ring'] = image
    image = Image.new('1', (24, 24), 1)
    draw = ImageDraw.Draw(image)
    draw.rectangle((10, 2, 13, 21), fill=0)
    draw.rectangle((2, 10, 21, 13), fill=0)
    pictures['plus'] = image
    return pictures


def _images_page():
    """Embedded pictures (Image tag 0x34, flag Embedded: a Palm OS BitmapType in the page)"""
    pictures = _test_pictures()
    page = cml.CML('Images')
    page.text('16x16 ')
    page.image(bitmap=cml.palm_bitmap(pictures['16x16']))
    page.br()
    page.text('64x32')
    page.br()
    page.image(bitmap=cml.palm_bitmap(pictures['64x32']))
    page.br()
    page.text('full width 153')
    page.br()
    page.image(bitmap=cml.palm_bitmap(pictures['ruler']))
    page.br()
    page.text('centred')
    page.br()
    page.align('center')
    page.image(bitmap=cml.palm_bitmap(pictures['ring']), align=1)
    page.br()
    page.align('left')
    page.text('border ')
    page.image(bitmap=cml.palm_bitmap(pictures['plus']), border=1)
    page.para()
    page.text('alt only: ')
    page.image(alt='[no picture]')
    page.br()
    page.text('END')
    return page.finish()


TEST_INDEX = (('features', 'all features'), ('min', 'minimal page'), ('max', 'max size 1024'),
              ('over', 'over the limit'), ('text', 'text and wrapping'), ('size/1024', '1024 bytes'),
              ('size/2048', '2048 bytes'), ('size/4096', '4096 bytes'), ('size/8192', '8192 bytes'),
              ('images', 'embedded images'), ('error', 'error reply'), ('form', 'forms (GET, POST)'),
              ('hr', 'horizontal rules'), ('no-such-page', 'missing page (404)'),
              ('https://test.mobitex/secure', 'secure page (https)'), ('apps', 'sample applications'),
              ('files', 'files for the Palm'))


def _link(page, href, text):
    page.link(href=href)
    page.text(text)
    page.end()
    page.br()


def page_hosts():
    """The host folders under pages/, sorted"""
    try:
        names = os.listdir(settings.PAGES)
    except OSError:
        return []
    return sorted(name for name in names if os.path.isdir(os.path.join(settings.PAGES, name)))


def _index_page():
    page = cml.CML('Mobitex tests')
    page.text('Test pages\n')
    for href, name in TEST_INDEX:
        _link(page, href if '://' in href else TEST + href, name)
    if settings.EMULATE_PALM_CLIPS:
        _link(page, TEST + CLIPS_PATH, 'Original clippings')
    hosts = page_hosts()
    if hosts:
        page.text('Pages from files\n')
        for host in hosts:
            _link(page, 'http://%s/' % host, host)
    if settings.WEB:
        page.text('Web\n')
        for name, href in WEB_INDEX:
            _link(page, href, name)
        page.form(TEST + OPEN_PATH)
        page.input_text('url', size=16, maxlength=200)
        page.br()
        page.submit('Open URL')
        page.end()
        page.form(TEST + WIKIPEDIA_PATH)
        page.input_text('q', size=12, maxlength=100)
        page.input_text('lang', value='en', size=3, maxlength=12)
        page.br()
        page.submit('Wikipedia')
        page.end()
        page.form(TEST + PROTOWEB_PATH)
        page.input_text('url', value='www.yahoo.com', size=16, maxlength=200)
        page.br()
        page.submit('Old web (Protoweb)')
        page.end()
    return page.finish()


def _rules_page():
    page = cml.CML('Rules')
    for align in ('left', 'center', 'right'):
        page.text(align + ':\n')
        page.hr(width=50, percent=True, size=2, align=align)
    page.text('none given:\n')
    page.hr(width=50, percent=True, size=2)
    _link(page, TEST, 'back to the tests')
    return page.finish()


def _form_page():
    page = cml.CML('Forms')
    page.text('GET form:\n')
    page.form(TEST + 'echo')
    page.input_text('q', value='hello', size=12)
    page.br()
    page.submit('Send GET')
    page.end()
    page.text('POST form:\n')
    page.form(TEST + 'echo', post=True)
    page.input_text('name', size=12)
    page.br()
    page.input_text('note', value='a b&c', size=12)
    page.br()
    page.submit('Send POST')
    page.end()
    _link(page, TEST, 'back to the tests')
    return page.finish()


def _secure_page():
    page = cml.CML('Secure test')
    page.text('This page came encrypted.\n')
    _link(page, TEST, 'back to the tests')
    return page.finish()


def _text_page():
    page = cml.CML('Text')
    page.text('A long line that has to wrap on the 160 pixel wide screen of the Palm VIIx, twice over.\n')
    page.text('UPPER lower 0123456789 !\"#$%&()*+,-./:;<=>?@[]^_{|}~\n')
    page.text('Latin-1: éèüñç © ° ½\n')
    page.mono()
    page.text('mono  spaced')
    page.end()
    page.br()
    return page.finish()


def _features_page():
    import test_features
    return test_features.features()


TEST_PAGES = {'': _index_page, 'index.html': _index_page, 'hr': _rules_page, 'form': _form_page,
              'secure': _secure_page, 'images': _images_page, 'features': _features_page,
              'min': lambda: cml.CML('').finish(), 'max': lambda: _filled('Max', CLIPPER_RESPONSE_MAX),
              'over': lambda: _filled('Over', CLIPPER_RESPONSE_MAX + OVER_THE_LIMIT), 'text': _text_page}


def echo_page(url, post):
    """What a form sent: the query of the URL and the POST data, field by field"""
    query = url.split('?', 1)[1] if '?' in url else ''
    page = cml.CML('Echo')
    page.text('Method: %s\n' % ('POST' if post is not None else 'GET'))
    for what, data in (('Query', query), ('POST data', (post or b'').decode('latin-1'))):
        if data:
            page.text('%s: %s\n' % (what, data))
            for key, value in parse_qsl(data, keep_blank_values=True):
                page.text('  %s = %s\n' % (key, value))
    log.info('  echo: query %r post %r', query, post)
    _link(page, TEST + 'form', 'back to the forms')
    return page.finish()


def page_file(host, path):
    """The file under pages/<host>/ for a path: the path itself, else path.html, else path/index.html;
    None if there is none or the path leads out of the host's folder"""
    root = os.path.realpath(settings.PAGES)
    folder = os.path.realpath(os.path.join(root, host))
    base = os.path.realpath(os.path.join(folder, path))
    if not folder.startswith(root + os.sep) or (base != folder and not base.startswith(folder + os.sep)):
        return None
    candidates = (base, os.path.join(base, 'index.html')) if base == folder else \
        (base, base + '.html', os.path.join(base, 'index.html'))
    for file in candidates:
        if os.path.isfile(file):
            return file
    return None


def page_for(url):
    """Local pages: the test.mobitex built-ins, else pages/<host>/<path> (HTML subset -> CML), else None"""
    host, path = split_url(url)
    if host == TEST_HOST and path in TEST_PAGES:
        return TEST_PAGES[path]()
    file = page_file(host, path)
    if file:
        with open(file, encoding='latin-1') as html:
            return cml.from_html(html.read(), os.path.dirname(file), url)
    return None


def not_found(url):
    """A page we do not have on a host we serve: "Page not found. (404)" on the Palm"""
    log.info('  page not found: %s', url)
    return ErrorReply(ctp.url_error('Page not found.', NOT_FOUND, ctp.ERR_SERVER))


def _size_result(path):
    size = int(path[len(SIZE_PATH):])
    content = size_page(size)
    if content is None:
        reason = 'No page of exactly %d bytes: 20 to %d.' % (size, SIZE_MAX)
        return ErrorReply(ctp.url_error(reason, detail=size))
    return Page(content, size)


def _part_url(target):
    """The link to the rest of a web page, from a character of its HTML on"""
    return lambda at: TEST + OPEN_PATH + '?' + urlencode({'url': target, 'at': at})


def _protoweb_url(target, at=0):
    """The link to a page of the old web, fetched through Protoweb's proxy"""
    return TEST + PROTOWEB_PATH + '?' + urlencode(dict({'url': target}, **({'at': at} if at else {})))


def _protoweb_result(url):
    """The old-web page whose address is the url field of the query, through Protoweb's proxy"""
    query = dict(parse_qsl(url.split('?', 1)[1] if '?' in url else ''))
    target = query.get('url', '').strip()
    if not target:
        return Page(_index_page())
    if '://' not in target:
        target = 'http://' + target
    at = query.get('at', '0')
    return _web_result(target, at=int(at) if at.isdigit() else 0, part_url=lambda n: _protoweb_url(target, n),
                       proxy=settings.WEB_PROTOWEB_PROXY, link_url=_protoweb_url)


def _web_result(target, post=None, at=0, part_url=None, proxy=None, link_url=None):
    import web
    try:
        return Page(web.page(target, post, at, part_url or _part_url(target), proxy, link_url))
    except web.WebError as error:
        log.info('  web: %s: %s', target, error)
        return ErrorReply(ctp.url_error('Could not open %s: %s.' % (target[:60], str(error)[:60]),
                                        WEB_FAILED, ctp.ERR_SERVER))


def _open_result(url):
    """The web page whose address is the url field of the query (http:// added if no scheme is given),
    from character at of its HTML on"""
    query = dict(parse_qsl(url.split('?', 1)[1] if '?' in url else ''))
    target = query.get('url', '').strip()
    if not target:
        return Page(_index_page())
    if '://' not in target:
        target = 'http://' + target
    at = query.get('at', '0')
    return _web_result(target, at=int(at) if at.isdigit() else 0)


def _wikipedia_result(url):
    import web
    query = dict(parse_qsl(url.split('?', 1)[1] if '?' in url else ''))
    lang = query.get('lang', 'en').strip().lower() or 'en'
    if not query.get('q', '').strip() or not lang.replace('-', '').isalnum():
        return Page(_index_page())
    try:
        return Page(web.wikipedia_search(query['q'].strip(), lang))
    except web.WebError as error:
        return ErrorReply(ctp.url_error('Wikipedia: %s.' % str(error)[:60], WEB_FAILED, ctp.ERR_SERVER))


def _sample_result(url, path, post):
    import apps     # Pillow, only when a sample page is asked for
    try:
        content = apps.page(url, path, post)
    except Exception:  # noqa: BLE001 a broken sample page must not stop the proxy
        log.exception('  sample page %s failed', url)
        return ErrorReply(ctp.url_error('Sample page failed.', SAMPLE_FAILED, ctp.ERR_SERVER))
    return Page(content) if content is not None else not_found(url)


def _clips_result(url, post=None, path=None):
    """The demo page for a request of one of the Palms' own web clipping applications, or a page of their
    catalogs (path on the test host)"""
    try:
        import clips    # Pillow, only when a demo page is asked for
        content = clips.page(url, post) if path is None else clips.catalog_page(path)
    except Exception:  # noqa: BLE001 a broken demo page must not stop the proxy
        log.exception('  demo page for %s failed', split_url(url)[0])
        return ErrorReply(ctp.url_error('Demo page failed.', SAMPLE_FAILED, ctp.ERR_SERVER))
    return Page(content) if content is not None else not_found(url)


# the test host's paths that fetch from the web
WEB_PATHS = {OPEN_PATH: _open_result, WIKIPEDIA_PATH: _wikipedia_result, PROTOWEB_PATH: _protoweb_result}


def _test_host_result(url, path, post):
    """The result of a test host's path that is made for the request, None for the other paths"""
    if path == 'echo':
        return Page(echo_page(url, post))
    if path in WEB_PATHS and settings.WEB:
        return WEB_PATHS[path](url)
    if path == 'error':
        return ErrorReply(ctp.url_error('Page not found.', NOT_FOUND, ctp.ERR_SERVER))
    if path.startswith(SIZE_PATH) and path[len(SIZE_PATH):].isdigit():
        return _size_result(path)
    if path == APPS_PATH or path.startswith(APPS_PATH + '/'):
        return _sample_result(url, path, post)
    if settings.EMULATE_PALM_CLIPS and (path == CLIPS_PATH or path.startswith(CLIPS_PATH + '/')):
        return _clips_result(url, path=path)
    return None


def url_result(url, post=None):
    """The Page for a URL, or an ErrorReply"""
    host, path = split_url(url)
    if path == ACTIVATION_PATH:
        return Page(activation.page(url, settings.SPOOL))
    if host == TEST_HOST:
        result = _test_host_result(url, path, post)
        if result is not None:
            return result
    content = page_for(url)
    if content is not None:
        return Page(content)
    if clips_match.app_of(url) is not None:
        return _clips_result(url, post)
    if host == TEST_HOST or os.path.isdir(os.path.join(settings.PAGES, host)):
        return not_found(url)
    if settings.WEB and not host.lower().endswith(BUILT_IN_HOSTS):
        return _web_result(url, post)
    return Page(_index_page())      # a host we have no pages for (the built-in PQAs): the test index


def converted(page, conversion, os41=False):
    """The page in the CML a conversion asks for: 8-bit for ctpConvCML8Bit (os41: in the layout of the
    Palm OS 4.1 viewer), else 5-bit"""
    if conversion == ctp.CONV_CML8:
        return Page(cml.eight_bit(page.content, os41))
    return page


_primer1 = []


def _load_primer(path):
    import palmprimer
    try:
        data = palmprimer.load(path)
    except palmprimer.PrimerError as error:
        log.error('elaine: no LZ77 primer, %s: %s', path, error)
        return None
    log.info('elaine: LZ77 primer of %d bytes from %s', len(data), path)
    return data


def primer1():
    """The expanded Primer1 dictionary of the JSON file ELAINE_LZ77_PRIMER (palmprimer.py), or None; read
    once"""
    if not _primer1:
        _primer1.append(_load_primer(settings.LZ77_PRIMER) if settings.LZ77_PRIMER else None)
    return _primer1[0]


def primer1_response(page, primer):
    """After conversion 4 from a client that takes Primer1: the page as 8-bit CML in LZ77 with the primer
    in the ring (CompressedWith 5), or as 5-bit CML (CompressedWith 0) when that is not longer. The Palm
    expands into a buffer of the primer's size or of UncompressSize if that is larger, so UncompressSize
    goes with a page longer than the primer. A page made for an exact size stays 5-bit."""
    import lz77
    five = page_response(page, [(ctp.EXT_COMPRESSED_WITH, bytes([ctp.CONV_CML]))])
    if page.total is not None:
        return five
    eight = cml.eight_bit(page.content, os41=True)
    extensions = [(ctp.EXT_COMPRESSED_WITH, bytes([ctp.CONV_LZ77_PRIMER1]))]
    if len(eight) > len(primer):
        extensions.append((ctp.EXT_UNCOMPRESS_SIZE, len(eight).to_bytes(4, 'big')))
    packed = ctp.url_page(lz77.compress(eight, primer=primer), None, extensions)
    log.info('  Primer1 LZ77: 8-bit CML of %d bytes, response %d bytes, 5-bit CML %d bytes: %s sent',
             len(eight), len(packed), len(five), 'LZ77' if len(packed) < len(five) else '5-bit CML')
    return packed if len(packed) < len(five) else five


def url_response(url, post=None, extensions=(), conversion=ctp.CONV_CML, primer=None, os41=False):
    """The response to a URL; with primer (conversion 4 only), the smaller of Primer1 LZ77 and 5-bit CML.
    os41: the request came from Palm OS 4.1, whose pictures follow ELAINE_BITMAP_V2."""
    import filepages
    file_response = filepages.unasked_file(url, conversion, os41)
    if file_response is not None:
        return file_response
    result = filepages.page(url, os41) or url_result(url, post)
    if isinstance(result, ErrorReply):
        return result.response
    compressions = cml.BITMAP_V2_MODES.get(settings.BITMAP_V2, ()) if os41 else ()
    if compressions:
        repacked = Page(cml.repack_bitmaps(result.content, compressions), result.total)
        # with 'auto' the pictures as they were stay a choice: LZ77 may find more in them
        candidates = [repacked] if len(compressions) == 1 or primer is None else [result, repacked]
    else:
        candidates = [result]
    if primer is not None:
        return min((primer1_response(page, primer) for page in candidates), key=len)
    return page_response(converted(candidates[0], conversion, os41), extensions)


def _native_extensions(mime, compressed, untruncated_size):
    extensions = [(ctp.EXT_CONTENT_TYPE, mime.encode()[:ctp.CONTENT_TYPE_MAX])]
    if compressed:
        extensions.append((ctp.EXT_CONTENT_ENCODING, b'lz77'))
    if untruncated_size is not None:
        extensions.append((ctp.EXT_UNTRUNCATED_SIZE, untruncated_size.to_bytes(4, 'big')))
    return extensions


def _longest_compressed_prefix(source, room):
    """A compressed stream cannot be cut: the compression of the longest prefix of source that fits room"""
    import lz77
    low, high = 0, len(source)
    while low < high:
        middle = (low + high + 1) // 2
        if len(lz77.compress(source[:middle])) <= room:
            low = middle
        else:
            high = middle - 1
    return lz77.compress(source[:low])


def native_response(url, post, conversion, http_header, max_kb, part):
    """A URL response in the content's own format, as INetLib applications ask for it: content type,
    the HTTP response header in front if asked. A response longer than the client takes ((max_kb + 1)
    KB, the header too) is cut into parts: result ctpWarnTruncated, the part the request names.
    With LZ77 (ctpConvNoneLZ77) the bytes are in Palm's LZ77 format (lz77.py). The files of filepages.py
    go whole, whatever size the client names."""
    if conversion == ctp.CONV_NONE:
        import filepages
        file_response = filepages.file_response(url)
        if file_response is not None:
            return file_response
    native = native_for(url, post)
    if native is None:
        return not_found(url).response
    full, mime = native
    if http_header:
        full = HTTP_HEADER.format(mime, len(full)).encode() + full
    limit = (max_kb + 1) * 1024
    compressed = conversion == ctp.CONV_NONE_LZ77
    if compressed:
        import lz77
        body = lz77.compress(full)
    else:
        body = full
    page_url = url if conversion == ctp.CONV_NONE and not http_header else None
    response = ctp.native_page(body, _native_extensions(mime, compressed, None), url=page_url)
    truncated = len(response) > limit
    if truncated:
        extensions = _native_extensions(mime, compressed, len(full))
        room = limit - len(ctp.native_page(b'', extensions, ctp.WARN_TRUNCATED)) - 4
        if compressed:
            body = _longest_compressed_prefix(full[part * room:], room)
        else:
            body = full[part * room:(part + 1) * room]
        response = ctp.native_page(body, extensions, ctp.WARN_TRUNCATED)
    log.info('  native %s%s, %d bytes%s, response %d bytes%s', mime, ' LZ77-compressed' if compressed else '',
             len(full), ' with the HTTP header' if http_header else '', len(response),
             ' (part %d, truncated to the %d KB asked for)' % (part, limit // 1024) if truncated else '')
    return response


def native_for(url, post=None):
    """(bytes, MIME type) of a URL in its own format, or None: files under pages/<host>/ as they are;
    test.mobitex: the index as HTML, echo and size/N as text"""
    host, path = split_url(url)
    if (host, path) == (mobilereg.HOST, mobilereg.PATH):
        return mobilereg.answer(url, post)
    if host == TEST_HOST:
        if path in ('', 'index.html'):
            links = ''.join('<a href="%s">%s</a><br>\n' % (h, h) for h in ('echo', 'size/1024', 'size/4096'))
            return ('<html><head><title>Mobitex tests</title></head><body>\n<p>Test pages (raw)</p>\n%s'
                    '</body></html>\n' % links).encode(), 'text/html'
        if path == 'echo':
            text = 'URL: %s\nPOST: %s\n' % (url, (post or b'').decode('latin-1'))
            return text.encode('latin-1'), 'text/plain'
        if path.startswith(SIZE_PATH) and path[len(SIZE_PATH):].isdigit():
            size = min(int(path[len(SIZE_PATH):]), NATIVE_SIZE_MAX)
            line = b'0123456789abcdefghijklmnopqrstuvwxyz\n'
            return (line * (size // len(line) + 1))[:size], 'text/plain'
    file = page_file(host, path)
    if file:
        with open(file, 'rb') as content:
            return content.read(), MIME.get(os.path.splitext(file)[1].lower(), MIME_DEFAULT)
    return None
