"""Pages from the web (ELAINE_WEB=1): a URL Elaine has no page for is fetched, made light and converted to
CML. Light means: a feed (RSS, Atom) as headline links, a site's home page as the feed it names, any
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
from xml.etree import ElementTree

import cml
import settings

USER_AGENT = 'Mozilla/4.0 (compatible; Elaine web clipping proxy)'
CHARSET_DEFAULT = 'utf-8'
CACHE_PAGES = 8               # fetched pages kept, so that their parts are not fetched again
WIKIPEDIA_HOST = re.compile(r'^([a-z][a-z0-9-]*)\.(?:m\.)?wikipedia\.org$')
WIKIPEDIA_RESULTS = 10
FEED_ITEMS = 30
FEED_SUMMARY_MAX = 160        # characters of an item's summary
FEED_LOOK_MAX = 300000        # characters of a page searched for the link to its feed
READER_TEXT_MIN = 1000        # characters of main text below which a page is not an article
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


def _text(html, limit=None):
    """Plain text of an HTML fragment, white space joined, at most limit characters"""
    text = ' '.join(html_module.unescape(re.sub(r'<[^>]*>', ' ', html or '')).split())
    return text if limit is None or len(text) <= limit else text[:limit].rsplit(' ', 1)[0] + '...'


def _escape(text):
    return text.replace('&', '&amp;').replace('<', '&lt;').replace('"', '&quot;')


def _feed_html(xml, url):
    """Simple HTML of an RSS or Atom feed: its items as links with date and summary; None if xml is not
    a feed"""
    try:
        root = ElementTree.fromstring(xml.encode('utf-8') if isinstance(xml, str) else xml)
    except ElementTree.ParseError:
        return None
    def local(element):
        return element.tag.rsplit('}', 1)[-1]

    def child_text(element, *names):
        for name in names:
            found = next((c for c in element if local(c) == name), None)
            if found is not None and (found.text or '').strip():
                return found.text
        return None

    def picture(item, _summary):
        """The item's picture: a thumbnail, an image media content or enclosure, else the first image in
        any of its texts"""
        for c in item.iter():
            if local(c) == 'thumbnail' and c.get('url'):
                return c.get('url')
        for c in item.iter():
            if local(c) in ('content', 'enclosure') and c.get('url') and \
                    (c.get('medium') == 'image' or (c.get('type') or '').startswith('image/')):
                return c.get('url')
        texts = ' '.join(c.text for c in item.iter() if c.text)
        found = re.search(r'<img\b[^>]*\bsrc\s*=\s*["\']([^"\']+)', texts, re.IGNORECASE)
        return html_module.unescape(found.group(1)) if found else None

    if local(root) == 'rss':
        channel = root.find('channel')
        if channel is None:
            return None
        title = channel.findtext('title') or url
        entries = channel.findall('item')
        items = []
        for i in entries:
            summary = child_text(i, 'description', 'encoded')
            items.append((i.findtext('title'), i.findtext('link'), i.findtext('pubDate'), summary,
                          picture(i, summary)))
    elif local(root) == 'feed':
        title = child_text(root, 'title') or url
        items = []
        for entry in (c for c in root if local(c) == 'entry'):
            link = next((c.get('href') for c in entry if local(c) == 'link'
                         and c.get('rel', 'alternate') == 'alternate'), None)
            summary = child_text(entry, 'summary', 'content')
            items.append((child_text(entry, 'title'), link, child_text(entry, 'updated', 'published'), summary,
                          picture(entry, summary)))
    else:
        return None
    html = '<html><head><title>%s</title></head><body>' % _escape(_text(title))
    for name, link, date, summary, image in items[:FEED_ITEMS]:
        text = '<a href="%s">%s</a>' % (_escape(link or url), _escape(_text(name) or 'Item'))
        if date:
            text += '<br><small>%s</small>' % _escape(_text(date))
        if image:
            html += '<table><tr><td valign="top"><img src="%s" alt=""></td><td valign="top">%s</td></tr>' \
                    '</table>' % (_escape(urllib.parse.urljoin(url, image)), text)
        else:
            html += '<p>%s</p>' % text
        if summary:
            html += '<p>%s</p>' % _escape(_text(summary, FEED_SUMMARY_MAX))
    return html + '</body></html>'


def _feed_link(html, base):
    """The absolute URL of the RSS or Atom feed a page names, None if none"""
    for tag in re.findall(r'<link\b[^>]*>', html[:FEED_LOOK_MAX], re.IGNORECASE):
        if re.search(r'type\s*=\s*["\']application/(?:rss|atom)\+xml', tag, re.IGNORECASE):
            href = re.search(r'href\s*=\s*["\']([^"\']+)', tag, re.IGNORECASE)
            if href:
                return urllib.parse.urljoin(base, html_module.unescape(href.group(1)))
    return None


def _reader_html(html, base):
    """The main text of an article page (reader mode): title, the article's own markup only"""
    from readability import Document
    document = Document(html, url=base)
    return '<html><head><title>%s</title></head><body><h2>%s</h2>%s</body></html>' % (
        _escape(document.short_title()), _escape(document.short_title()), document.summary(html_partial=True))


def _squished(text, final):
    """A light version of a fetched page: the feed if it is one or names one (a site's home page), else
    its main text; pages of LIGHT_HOSTS as they are"""
    host, _, path = final.split('://', 1)[-1].partition('/')
    host = host.lower().split(':')[0]
    if host.endswith(LIGHT_HOSTS):
        return text
    feed = _feed_html(text, final) if text.lstrip()[:100].lstrip('\ufeff').startswith(('<?xml', '<rss', '<feed')) \
        else None
    if feed:
        return feed
    try:
        reader = _reader_html(text, final)
    except Exception as error:  # noqa: BLE001 a page reader mode cannot read is sent as it is
        log.info('  web: reader mode failed on %s: %s', final, error)
        reader = None
    article = reader is not None and len(_text(reader)) >= READER_TEXT_MIN
    link = _feed_link(text, final) if not article or path.strip('/') in ('', 'index.html', 'index.htm') \
        else None
    if link:
        try:
            feed = _feed_html(_fetch(link, None)[0], link)
        except WebError as error:
            log.info('  web: feed %s failed: %s', link, error)
        if feed:
            log.info('  web: %s as its feed %s', final, link)
            return feed
    return reader if article else text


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
        return '%s%s%s%s' % (match.group(1), match.group(2), _escape(link_url(target)), match.group(2))
    return LINK.sub(replace, html)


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
    pictures = _Pictures(proxy) if settings.WEB_PICTURES else None
    key = (url, post, proxy)
    starts = _starts.pop(key, [0])
    _starts[key] = starts
    while len(_starts) > CACHE_PAGES:
        _starts.pop(next(iter(_starts)))

    def link(start):
        return _escape(part_url(start)) if part_url else None

    def build(start, index, end):
        previous = link(starts[index - 1]) if index > 0 else None
        following = link(end) if end < len(html) else None
        nav = ''
        if previous or following:
            nav = '<p>%sPage %d%s</p>' % ('<a href="%s">&laquo; Previous</a> ' % previous if previous else '',
                                           index + 1, ' <a href="%s">Next &raquo;</a>' % following
                                           if following else '')
        head = '' if start == 0 else '<title>%s</title>%s' % (title, nav)
        return cml.from_html(head + html[start:end] + nav, None, base, pictures)

    def largest(start, index, ends):
        """(end, CML) of the longest page ending at one of ends that fits, None if none does"""
        low, high, best = 0, len(ends) - 1, None
        while low <= high:
            middle = (low + high) // 2
            content = build(start, index, ends[middle])
            if len(content) <= settings.WEB_CML_MAX:
                best, low = (ends[middle], content), middle + 1
            else:
                high = middle - 1
        return best

    def part(start, index):
        ends = sorted({m.end() for m in BLOCK_END.finditer(html, start) if m.end() > start} | {len(html)})
        best = largest(start, index, ends) or \
            largest(start, index, [m.end() for m in TAG_END.finditer(html, start)] + [len(html)])
        return best or (ends[0], build(start, index, ends[0]))

    while starts[-1] < at:             # a page not reached in order: the pages before it, as the Palm saw them
        end = part(starts[-1], len(starts) - 1)[0]
        if end >= len(html):
            break
        starts.append(end)
    if at not in starts:
        starts.append(at)
        starts.sort()
    index = starts.index(at)
    end, content = part(at, index)
    if end < len(html) and index == len(starts) - 1:
        starts.append(end)
    log.info('  web: %s, page %d, characters %d to %d of %d, %d bytes of CML', base, index + 1, at, end,
             len(html), len(content))
    return content
