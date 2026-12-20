"""Pages from the web (ELAINE_WEB=1): a URL Elaine has no page for is fetched and its HTML converted to
CML. Simple pages (text-only and retro-web sites) fit the Palm; large modern pages are refused."""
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


def page(url, post=None):
    """CML of the web page at url, or None if it cannot be fetched or is too large for the Palm"""
    fetched = _fetch(url, post)
    if fetched is None:
        return None
    text, final = fetched
    content = cml.from_html(text, None, final)
    if len(content) > settings.WEB_CML_MAX:
        log.info('  web: %s gives %d bytes of CML, over %d', url, len(content), settings.WEB_CML_MAX)
        return None
    log.info('  web: %s, %d bytes of HTML, %d bytes of CML', final, len(text), len(content))
    return content
