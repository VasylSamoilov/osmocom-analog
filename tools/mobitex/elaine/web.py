"""Pages from the web (ELAINE_WEB=1): a URL Elaine has no page for is fetched and its HTML converted to
CML. A page larger than WEB_CML_MAX goes in parts, each ending in a link to the next one. Wikipedia
articles come from Wikipedia's API as plain article text with the lead picture."""
import collections
import io
import json
import logging
import re
import urllib.error
import urllib.parse
import urllib.request

import cml
import settings

USER_AGENT = 'Mozilla/4.0 (compatible; Elaine web clipping proxy)'
CHARSET_DEFAULT = 'utf-8'
CACHE_PAGES = 8               # fetched pages kept, so that their parts are not fetched again
WIKIPEDIA_HOST = re.compile(r'^([a-z][a-z0-9-]*)\.(?:m\.)?wikipedia\.org$')
WIKIPEDIA_RESULTS = 10
# the end or start of an HTML block: a page is cut into parts there; at the end of any tag only if a
# single block is larger than a part
BLOCK_END = re.compile(r'</(?:p|li|h[1-6]|tr|table|ul|ol|dl|dd|div|blockquote|pre|center)\s*>|<br\s*/?>'
                       r'|(?=<(?:p|li|h[1-6]|tr|div|dt|dd|hr)\b)', re.IGNORECASE)
TAG_END = re.compile(r'>')
TITLE = re.compile(r'<title[^>]*>(.*?)</title>', re.IGNORECASE | re.DOTALL)

log = logging.getLogger('elaine')
_cache = collections.OrderedDict()


class WebError(Exception):
    """A page that could not be fetched; the text is shown on the Palm"""


def _get(url, post=None, limit=None):
    """(bytes, content type, charset, final URL) of url"""
    request = urllib.request.Request(url, data=post, headers={'User-Agent': USER_AGENT})
    if post is not None:
        request.add_header('Content-Type', 'application/x-www-form-urlencoded')
    try:
        with urllib.request.urlopen(request, timeout=settings.WEB_TIMEOUT_S) as reply:
            body = reply.read() if limit is None else reply.read(limit + 1)
            return (body, reply.headers.get_content_type(), reply.headers.get_content_charset(),
                    reply.geturl())
    except urllib.error.HTTPError as error:
        raise WebError('%s %d' % (error.reason, error.code)) from error
    except (urllib.error.URLError, OSError, ValueError) as error:
        raise WebError(str(getattr(error, 'reason', error))) from error


def _fetch(url, post):
    """(HTML text, final URL) of url; post: the form data of a POST"""
    body, mime, charset, final = _get(url, post, settings.WEB_HTML_MAX)
    if 'html' not in mime and not mime.startswith('text/'):
        raise WebError('not a page: %s' % mime)
    if len(body) > settings.WEB_HTML_MAX:
        log.info('  web: %s is over %d bytes, cut', url, settings.WEB_HTML_MAX)
        body = body[:settings.WEB_HTML_MAX]
    text = body.decode(charset or CHARSET_DEFAULT, 'replace')
    if mime == 'text/plain':
        text = '<pre>%s</pre>' % text.replace('&', '&amp;').replace('<', '&lt;')
    return text, final


def _wikipedia_api(lang, **query):
    url = 'https://%s.wikipedia.org/w/api.php?%s' % (lang, urllib.parse.urlencode(
        dict(query, format='json', formatversion='2')))
    return json.loads(_get(url)[0])


def _wikipedia_article(lang, title):
    """(HTML, its URL) of a Wikipedia article: title, lead picture, the article text without its
    tables, infoboxes and references"""
    data = _wikipedia_api(lang, action='query', prop='extracts|pageimages', redirects='1',
                          pithumbsize=str(cml.BITMAP_MAX_WIDTH * 2), titles=title)
    pages = data.get('query', {}).get('pages', [])
    if not pages or pages[0].get('missing'):
        raise WebError('no article "%s"' % title)
    article = pages[0]
    picture = article.get('thumbnail', {}).get('source')
    escape = article['title'].replace('&', '&amp;').replace('<', '&lt;')
    html = '<html><head><title>%s</title></head><body><h2>%s</h2>' % (escape, escape)
    if picture:
        html += '<img src="%s" alt="picture"><br>' % picture
    html += article.get('extract', '') + '</body></html>'
    return html, 'http://%s.wikipedia.org/wiki/%s' % (lang, urllib.parse.quote(article['title'].replace(' ', '_')))


def wikipedia_search(query, lang='en'):
    """CML of the Wikipedia articles that match query, as links"""
    found = _wikipedia_api(lang, action='opensearch', limit=str(WIKIPEDIA_RESULTS), search=query)
    html = '<html><head><title>Wikipedia: %s</title></head><body>' % query.replace('<', '&lt;')
    for title in found[1] if len(found) > 1 else []:
        html += '<a href="http://%s.wikipedia.org/wiki/%s">%s</a><br>' % (
            lang, urllib.parse.quote(title.replace(' ', '_')), title.replace('<', '&lt;'))
    if len(found) < 2 or not found[1]:
        html += 'Nothing found.'
    return cml.from_html(html + '</body></html>')


def _source(url, post):
    """(HTML, its URL) for url, from the cache or the web"""
    key = (url, post)
    if key in _cache:
        _cache.move_to_end(key)
        return _cache[key]
    host, _, path = url.split('://', 1)[-1].partition('/')
    wikipedia = WIKIPEDIA_HOST.match(host.lower())
    if wikipedia and path.startswith('wiki/') and post is None:
        title = urllib.parse.unquote(path[len('wiki/'):].split('#')[0].split('?')[0]).replace('_', ' ')
        source = _wikipedia_article(wikipedia.group(1), title)
    else:
        source = _fetch(url, post)
    _cache[key] = source
    while len(_cache) > CACHE_PAGES:
        _cache.popitem(last=False)
    return source


class _Pictures:
    """Loads a page's pictures from the web, at most WEB_PICTURES of them, none smaller than PICTURE_MIN_PX
    on a side (spacers and counters), scaled to the Palm: black and white ones stay 1-bit, the others
    become four greys (cml.palm_bitmap)"""
    PICTURE_MIN_PX = 8

    def __init__(self):
        self.images = {}

    def __call__(self, url):
        if url in self.images:
            return self.images[url]
        if len(self.images) >= settings.WEB_PICTURES or not url.startswith(('http://', 'https://')):
            return None
        self.images[url] = image = self._load(url)
        return image

    def _load(self, url):
        from PIL import Image
        try:
            data = _get(url, limit=settings.WEB_PICTURE_MAX)[0]
            if len(data) > settings.WEB_PICTURE_MAX:
                log.info('  web: picture %s over %d bytes, left out', url, settings.WEB_PICTURE_MAX)
                return None
            image = Image.open(io.BytesIO(data))
            image.load()
        except (WebError, OSError, ValueError) as error:
            log.info('  web: picture %s failed: %s', url, error)
            return None
        if min(image.size) < self.PICTURE_MIN_PX:
            return None
        black_and_white = cml.picture_depth(image) == 1
        image.thumbnail((cml.BITMAP_MAX_WIDTH, settings.WEB_PICTURE_HEIGHT_MAX))
        if black_and_white:
            image = image.convert('L').convert('1', dither=Image.Dither.NONE)
        return image


def page(url, post=None, at=0, part_url=None):
    """CML of the web page at url from character at of its HTML, as much as fits WEB_CML_MAX, cut at
    the end of a block; part_url(next) is the link to the rest. Raises WebError."""
    html, base = _source(url, post)
    found = TITLE.search(html)
    title = ' '.join(found.group(1).split()) if found else url
    pictures = _Pictures() if settings.WEB_PICTURES else None
    def build(end):
        head = '' if at == 0 else '<title>%s</title>' % title
        tail = '' if end >= len(html) or part_url is None else \
            '<p><a href="%s">Next part</a></p>' % part_url(end).replace('&', '&amp;')
        return cml.from_html(head + html[at:end] + tail, None, base, pictures)

    def largest(ends):
        """(end, CML) of the longest part ending at one of ends that fits, None if none does"""
        low, high, best = 0, len(ends) - 1, None
        while low <= high:
            middle = (low + high) // 2
            content = build(ends[middle])
            if len(content) <= settings.WEB_CML_MAX:
                best, low = (ends[middle], content), middle + 1
            else:
                high = middle - 1
        return best

    ends = sorted({m.end() for m in BLOCK_END.finditer(html, at) if m.end() > at} | {len(html)})
    best = largest(ends) or largest([m.end() for m in TAG_END.finditer(html, at)] + [len(html)])
    if best is None:
        best = (ends[0], build(ends[0]))
    end, content = best
    log.info('  web: %s, characters %d to %d of %d, %d bytes of CML', base, at, end, len(html), len(content))
    return content
