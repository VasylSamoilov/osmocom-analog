"""Pages from the web (ELAINE_WEB=1): a URL Elaine has no page for is fetched and its HTML converted to
CML. Simple pages (text-only and retro-web sites) fit the Palm; large modern pages are refused."""
import io
import logging
import urllib.error
import urllib.request

import cml
import settings

USER_AGENT = 'Mozilla/4.0 (compatible; Elaine web clipping proxy)'
CHARSET_DEFAULT = 'utf-8'

log = logging.getLogger('elaine')


def _fetch(url, post):
    """(HTML text, final URL) of url, or None; post: the form data of a POST"""
    request = urllib.request.Request(url, data=post, headers={'User-Agent': USER_AGENT})
    if post is not None:
        request.add_header('Content-Type', 'application/x-www-form-urlencoded')
    try:
        with urllib.request.urlopen(request, timeout=settings.WEB_TIMEOUT_S) as reply:
            if 'html' not in reply.headers.get_content_type() and 'text' not in reply.headers.get_content_type():
                log.info('  web: %s is %s, not a page', url, reply.headers.get_content_type())
                return None
            body = reply.read(settings.WEB_HTML_MAX + 1)
            charset = reply.headers.get_content_charset() or CHARSET_DEFAULT
            final = reply.geturl()
    except (urllib.error.URLError, OSError, ValueError) as error:
        log.info('  web: %s failed: %s', url, error)
        return None
    if len(body) > settings.WEB_HTML_MAX:
        log.info('  web: %s is over %d bytes, cut', url, settings.WEB_HTML_MAX)
        body = body[:settings.WEB_HTML_MAX]
    return body.decode(charset, 'replace'), final


class _Pictures:
    """Loads a page's pictures from the web, at most WEB_PICTURES of them, none smaller than PICTURE_MIN_PX
    on a side (spacers and counters), scaled to the Palm: black and white ones stay 1-bit, the others
    become four greys (cml.palm_bitmap)"""
    PICTURE_MIN_PX = 8

    def __init__(self):
        self.count = 0

    def __call__(self, url):
        if self.count >= settings.WEB_PICTURES or not url.startswith(('http://', 'https://')):
            return None
        self.count += 1
        from PIL import Image
        try:
            request = urllib.request.Request(url, headers={'User-Agent': USER_AGENT})
            with urllib.request.urlopen(request, timeout=settings.WEB_TIMEOUT_S) as reply:
                data = reply.read(settings.WEB_PICTURE_MAX + 1)
            if len(data) > settings.WEB_PICTURE_MAX:
                log.info('  web: picture %s over %d bytes, left out', url, settings.WEB_PICTURE_MAX)
                return None
            image = Image.open(io.BytesIO(data))
            image.load()
        except (urllib.error.URLError, OSError, ValueError) as error:
            log.info('  web: picture %s failed: %s', url, error)
            return None
        if min(image.size) < self.PICTURE_MIN_PX:
            return None
        black_and_white = cml.picture_depth(image) == 1
        image.thumbnail((cml.BITMAP_MAX_WIDTH, settings.WEB_PICTURE_HEIGHT_MAX))
        if black_and_white:
            image = image.convert('L').convert('1', dither=Image.Dither.NONE)
        return image


def page(url, post=None):
    """CML of the web page at url with its pictures, without them if that is too large, or None if it
    cannot be fetched or is too large for the Palm even without pictures"""
    fetched = _fetch(url, post)
    if fetched is None:
        return None
    text, final = fetched
    content = cml.from_html(text, None, final, _Pictures() if settings.WEB_PICTURES else None)
    if len(content) > settings.WEB_CML_MAX and settings.WEB_PICTURES:
        log.info('  web: %s with pictures is %d bytes of CML, sent without them', url, len(content))
        content = cml.from_html(text, None, final)
    if len(content) > settings.WEB_CML_MAX:
        log.info('  web: %s gives %d bytes of CML, over %d', url, len(content), settings.WEB_CML_MAX)
        return None
    log.info('  web: %s, %d bytes of HTML, %d bytes of CML', final, len(text), len(content))
    return content
