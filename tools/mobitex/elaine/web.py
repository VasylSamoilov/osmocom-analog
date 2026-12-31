"""Pages from the web (ELAINE_WEB=0: none): a URL Elaine has no page for is fetched, made light and converted
to CML. Light means: a feed (RSS, Atom) as headline links, a site's home page as the feed it names, any
other page as its main text (reader mode); sites made for old computers are used as they are. A page
larger than WEB_CML_MAX goes in parts, each ending in a link to the next one. Wikipedia articles come
from Wikipedia's API as plain article text with the lead picture."""
import collections
import html as html_module
import io
import json
import logging
import re
import urllib.error
import urllib.parse
import urllib.request

import cml
import feed
import settings

USER_AGENT = 'Mozilla/4.0 (compatible; Elaine web clipping proxy)'
CHARSET_DEFAULT = 'utf-8'
CACHE_PAGES = 8               # fetched pages kept, so that their parts are not fetched again
WIKIPEDIA_HOST = re.compile(r'^([a-z][a-z0-9-]*)\.(?:m\.)?wikipedia\.org$')
WIKIPEDIA_RESULTS = 10
READER_TEXT_MIN = 1000        # characters of main text below which a page is not an article
HOME_PATHS = ('', 'index.html', 'index.htm')
# sites made for old computers and slow links: their pages are used as they are, not squished
LIGHT_HOSTS = ('frogfind.com', '68k.news', 'wiby.me', 'lite.duckduckgo.com', 'legiblenews.com',
               'lite.cnn.com', 'text.npr.org', 'theoldnet.com')
# the end or start of an HTML block: a page is cut into parts there; at the end of any tag only if a
# single block is larger than a part
BLOCK_END = re.compile(r'</(?:p|li|h[1-6]|tr|table|ul|ol|dl|dd|div|blockquote|pre|center)\s*>|<br\s*/?>'
                       r'|(?=<(?:p|li|h[1-6]|tr|div|dt|dd|hr)\b)', re.IGNORECASE)
TAG_END = re.compile(r'>')
LINK = re.compile(r'''(\b(?:href|action)\s*=\s*)(["'])([^"']*)\2''', re.IGNORECASE)
TITLE = re.compile(r'<title[^>]*>(.*?)</title>', re.IGNORECASE | re.DOTALL)

log = logging.getLogger('elaine')
_cache = collections.OrderedDict()
_starts = {}                  # (url, post, proxy): the characters its pages start at, as far as known


class WebError(Exception):
    """A page that could not be fetched; the text is shown on the Palm"""


def _get(url, post=None, limit=None, proxy=None):
    """(bytes, content type, charset, final URL) of url; proxy: an HTTP proxy host:port to fetch it through"""
    request = urllib.request.Request(url, data=post, headers={'User-Agent': USER_AGENT})
    if post is not None:
        request.add_header('Content-Type', 'application/x-www-form-urlencoded')
    opener = urllib.request.build_opener(urllib.request.ProxyHandler(
        {'http': 'http://' + proxy, 'https': 'http://' + proxy} if proxy else {}))
    try:
        with opener.open(request, timeout=settings.WEB_TIMEOUT_S) as reply:
            body = reply.read() if limit is None else reply.read(limit + 1)
            return (body, reply.headers.get_content_type(), reply.headers.get_content_charset(),
                    reply.geturl())
    except urllib.error.HTTPError as error:
        raise WebError('%s %d' % (error.reason, error.code)) from error
    except (urllib.error.URLError, OSError, ValueError) as error:
        raise WebError(str(getattr(error, 'reason', error))) from error


def _fetch(url, post, proxy=None):
    """(HTML text, final URL) of url; post: the form data of a POST"""
    body, mime, charset, final = _get(url, post, settings.WEB_HTML_MAX, proxy)
    if 'html' not in mime and 'xml' not in mime and not mime.startswith('text/'):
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


def _wikipedia_url(lang, title):
    return 'http://%s.wikipedia.org/wiki/%s' % (lang, urllib.parse.quote(title.replace(' ', '_')))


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
    return html, _wikipedia_url(lang, article['title'])


def wikipedia_search(query, lang='en'):
    """CML of the Wikipedia articles that match query, as links"""
    found = _wikipedia_api(lang, action='opensearch', limit=str(WIKIPEDIA_RESULTS), search=query)
    titles = found[1] if len(found) > 1 else []      # the answer: the query, then the titles
    html = '<html><head><title>Wikipedia: %s</title></head><body>' % query.replace('<', '&lt;')
    for title in titles:
        html += '<a href="%s">%s</a><br>' % (_wikipedia_url(lang, title), title.replace('<', '&lt;'))
    if not titles:
        html += 'Nothing found.'
    return cml.from_html(html + '</body></html>')


def _reader_html(html, base):
    """The main text of an article page (reader mode): title, the article's own markup only; None if
    it cannot be read or is too short for an article"""
    try:
        from readability import Document
        document = Document(html, url=base)
        title = feed.escape(document.short_title())
        reader = '<html><head><title>%s</title></head><body><h2>%s</h2>%s</body></html>' % (
            title, title, document.summary(html_partial=True))
    except Exception as error:  # noqa: BLE001 a page reader mode cannot read is sent as it is
        log.info('  web: reader mode failed on %s: %s', base, error)
        return None
    return reader if len(feed.plain_text(reader)) >= READER_TEXT_MIN else None


def _named_feed(text, final):
    """The feed a page names as HTML, None if it names none or the feed cannot be read"""
    link = feed.link_of(text, final)
    if not link:
        return None
    try:
        html = feed.to_html(_fetch(link, None)[0], link)
    except WebError as error:
        log.info('  web: feed %s failed: %s', link, error)
        return None
    if html:
        log.info('  web: %s as its feed %s', final, link)
    return html


def _squished(text, final):
    """A light version of a fetched page: the feed if it is one or names one (a site's home page), else
    its main text; pages of LIGHT_HOSTS as they are"""
    host, _, path = final.split('://', 1)[-1].partition('/')
    if host.lower().split(':')[0].endswith(LIGHT_HOSTS):
        return text
    html = feed.to_html(text, final) if feed.is_feed(text) else None
    if html:
        return html
    article = _reader_html(text, final)
    if article is None or path.strip('/') in HOME_PATHS:
        html = _named_feed(text, final)
    return html or article or text


def _source(url, post, proxy=None):
    """(HTML, its URL) for url, from the cache or the web; a page through a proxy (an old-web service)
    is used as it is"""
    key = (url, post, proxy)
    if key in _cache:
        _cache.move_to_end(key)
        return _cache[key]
    host, _, path = url.split('://', 1)[-1].partition('/')
    wikipedia = WIKIPEDIA_HOST.match(host.lower())
    if proxy:
        source = _fetch(url, post, proxy)
    elif wikipedia and path.startswith('wiki/') and post is None:
        title = urllib.parse.unquote(path[len('wiki/'):].split('#')[0].split('?')[0]).replace('_', ' ')
        source = _wikipedia_article(wikipedia.group(1), title)
    else:
        text, final = _fetch(url, post)
        source = _squished(text, final), final
    _cache[key] = source
    while len(_cache) > CACHE_PAGES:
        _cache.popitem(last=False)
    return source


class _Pictures:
    """Loads a page's pictures from the web, at most WEB_PICTURES of them, none smaller than PICTURE_MIN_PX
    on a side (spacers and counters), scaled to the Palm: black and white ones stay 1-bit, the others
    become four greys (cml.palm_bitmap)"""
    PICTURE_MIN_PX = 8

    def __init__(self, proxy=None):
        self.images = {}
        self.proxy = proxy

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
            data = _get(url, limit=settings.WEB_PICTURE_MAX, proxy=self.proxy)[0]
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
        photo = not black_and_white and cml.picture_is_photo(image)
        image.thumbnail((cml.BITMAP_MAX_WIDTH, settings.WEB_PICTURE_HEIGHT_MAX))
        if black_and_white:
            image = image.convert('L').convert('1', dither=Image.Dither.NONE)
        image.info['photo'] = photo
        return image


def _links_through(html, base, link_url):
    """html with its links and form actions made absolute and passed through link_url"""
    def replace(match):
        target = urllib.parse.urljoin(base, html_module.unescape(match.group(3)))
        if not target.startswith(('http://', 'https://')):
            return match.group(0)
        return '%s%s%s%s' % (match.group(1), match.group(2), feed.escape(link_url(target)), match.group(2))
    return LINK.sub(replace, html)


class _Parts:
    """A web page cut into pages of at most WEB_CML_MAX bytes of CML. starts: the characters of html they
    start at, as far as known, kept by the caller and added to here; part_url(start): the link to a page."""

    def __init__(self, html, base, title, starts, part_url=None, pictures=None):  # noqa: PLR0913 a record
        self.html = html
        self.base = base
        self.title = title
        self.starts = starts
        self.part_url = part_url
        self.pictures = pictures

    def _link(self, start, text):
        return '<a href="%s">%s</a>' % (feed.escape(self.part_url(start)), text)

    def _navigation(self, index, end):
        """The links to the pages before and after page index, which ends at end; '' for a single page"""
        previous = self._link(self.starts[index - 1], '&laquo; Previous') + ' ' if index > 0 else ''
        following = ' ' + self._link(end, 'Next &raquo;') if end < len(self.html) else ''
        return '<p>%sPage %d%s</p>' % (previous, index + 1, following) if previous or following else ''

    def _cml(self, index, end):
        """Page index as CML when it ends at end"""
        start = self.starts[index]
        navigation = self._navigation(index, end) if self.part_url else ''
        head = '<title>%s</title>%s' % (self.title, navigation) if start else ''
        return cml.from_html(head + self.html[start:end] + navigation, None, self.base, self.pictures)

    def _largest(self, index, ends):
        """(end, CML) of the longest page index ending at one of ends that fits, None if none does"""
        low, high, best = 0, len(ends) - 1, None
        while low <= high:
            middle = (low + high) // 2
            content = self._cml(index, ends[middle])
            if len(content) <= settings.WEB_CML_MAX:
                best, low = (ends[middle], content), middle + 1
            else:
                high = middle - 1
        return best

    def _page(self, index):
        """(end, CML) of page index: cut at the end of a block, else of a tag, else one block too large"""
        start = self.starts[index]
        blocks = sorted({match.end() for match in BLOCK_END.finditer(self.html, start) if match.end() > start}
                        | {len(self.html)})
        best = self._largest(index, blocks)
        if best is None:
            best = self._largest(index, [match.end() for match in TAG_END.finditer(self.html, start)]
                                 + [len(self.html)])
        return best or (blocks[0], self._cml(index, blocks[0]))

    def _index_of(self, at):
        """The index of the page that starts at character at; the pages before it are made if they are
        not known yet"""
        while self.starts[-1] < at:
            end = self._page(len(self.starts) - 1)[0]
            if end >= len(self.html):
                break
            self.starts.append(end)
        if at not in self.starts:
            self.starts.append(at)
            self.starts.sort()
        return self.starts.index(at)

    def content(self, at):
        """The CML of the page that starts at character at"""
        index = self._index_of(at)
        end, content = self._page(index)
        if end < len(self.html) and index == len(self.starts) - 1:
            self.starts.append(end)
        log.info('  web: %s, page %d, characters %d to %d of %d, %d bytes of CML', self.base, index + 1, at,
                 end, len(self.html), len(content))
        return content


def _known_starts(key):
    """The page starts of a web page, the most recently used pages kept"""
    starts = _starts.pop(key, [0])
    _starts[key] = starts
    while len(_starts) > CACHE_PAGES:
        _starts.pop(next(iter(_starts)))
    return starts


def page(url, post=None, at=0, part_url=None, proxy=None, link_url=None):
    """CML of the page of the web page at url that starts at character at of its HTML, as much as fits
    WEB_CML_MAX, cut at the end of a block, with links to the previous and next page made by
    part_url(start). proxy: fetch the page and its pictures through this HTTP proxy (host:port);
    link_url(url): the link put in place of each of its links. Raises WebError."""
    html, base = _source(url, post, proxy)
    if link_url:
        html = _links_through(html, base, link_url)
    found = TITLE.search(html)
    title = ' '.join(found.group(1).split()) if found else url
    parts = _Parts(html, base, title, _known_starts((url, post, proxy)), part_url,
                   _Pictures(proxy) if settings.WEB_PICTURES else None)
    return parts.content(at)
