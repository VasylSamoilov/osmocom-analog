"""RSS and Atom feeds as simple HTML: each item a headline link with its date, a short summary and its
picture."""
import html as html_module
import re
import urllib.parse
from typing import NamedTuple, Optional
from xml.etree import ElementTree

ITEMS_MAX = 30
SUMMARY_MAX = 160             # characters of an item's summary
LOOK_MAX = 300000             # characters of a page searched for the link to its feed
STARTS = ('<?xml', '<rss', '<feed')
START_LOOK_MAX = 100          # characters at the start of a document searched for one of them
IMAGE = re.compile(r'<img\b[^>]*\bsrc\s*=\s*["\']([^"\']+)', re.IGNORECASE)


class Item(NamedTuple):
    title: Optional[str]
    link: Optional[str]
    date: Optional[str]
    summary: Optional[str]    # HTML or plain text
    picture: Optional[str]    # its URL, may be relative to the feed's


def plain_text(html, limit=None):
    """Plain text of an HTML fragment, white space joined, at most limit characters"""
    text = ' '.join(html_module.unescape(re.sub(r'<[^>]*>', ' ', html or '')).split())
    return text if limit is None or len(text) <= limit else text[:limit].rsplit(' ', 1)[0] + '...'


def escape(text):
    return text.replace('&', '&amp;').replace('<', '&lt;').replace('"', '&quot;')


def _local(element):
    """The tag of an element without its namespace"""
    return element.tag.rsplit('}', 1)[-1]


def _child_text(element, *names):
    """The text of the first child with one of the names, in the order of the names, that has one"""
    for name in names:
        found = next((child for child in element if _local(child) == name), None)
        if found is not None and (found.text or '').strip():
            return found.text
    return None


def _picture(item):
    """The URL of an item's picture: a thumbnail, an image media content or enclosure, else the first
    image in any of its texts; None if it has none"""
    for element in item.iter():
        if _local(element) == 'thumbnail' and element.get('url'):
            return element.get('url')
    for element in item.iter():
        if _local(element) in ('content', 'enclosure') and element.get('url') and \
                (element.get('medium') == 'image' or (element.get('type') or '').startswith('image/')):
            return element.get('url')
    found = IMAGE.search(' '.join(element.text for element in item.iter() if element.text))
    return html_module.unescape(found.group(1)) if found else None


def _rss(root):
    """(title, items) of an RSS document, None if it has no channel"""
    channel = root.find('channel')
    if channel is None:
        return None
    return channel.findtext('title'), [
        Item(item.findtext('title'), item.findtext('link'), item.findtext('pubDate'),
             _child_text(item, 'description', 'encoded'), _picture(item))
        for item in channel.findall('item')]


def _atom_link(entry):
    return next((child.get('href') for child in entry if _local(child) == 'link'
                 and child.get('rel', 'alternate') == 'alternate'), None)


def _atom(root):
    """(title, items) of an Atom document"""
    return _child_text(root, 'title'), [
        Item(_child_text(entry, 'title'), _atom_link(entry), _child_text(entry, 'updated', 'published'),
             _child_text(entry, 'summary', 'content'), _picture(entry))
        for entry in root if _local(entry) == 'entry']


def _item_html(item, url):
    head = '<a href="%s">%s</a>' % (escape(item.link or url), escape(plain_text(item.title) or 'Item'))
    if item.date:
        head += '<br><small>%s</small>' % escape(plain_text(item.date))
    if item.picture:
        html = '<table><tr><td valign="top"><img src="%s" alt=""></td><td valign="top">%s</td></tr></table>' \
            % (escape(urllib.parse.urljoin(url, item.picture)), head)
    else:
        html = '<p>%s</p>' % head
    if item.summary:
        html += '<p>%s</p>' % escape(plain_text(item.summary, SUMMARY_MAX))
    return html


def is_feed(text):
    """True if a document starts as a feed may (any XML document does)"""
    return text.lstrip()[:START_LOOK_MAX].lstrip('\ufeff').startswith(STARTS)


def to_html(xml, url):
    """Simple HTML of the feed xml at url; None if it is not a feed"""
    try:
        root = ElementTree.fromstring(xml.encode('utf-8') if isinstance(xml, str) else xml)
    except ElementTree.ParseError:
        return None
    reader = {'rss': _rss, 'feed': _atom}.get(_local(root))
    content = reader(root) if reader else None
    if content is None:
        return None
    title, items = content
    return '<html><head><title>%s</title></head><body>%s</body></html>' % (
        escape(plain_text(title or url)), ''.join(_item_html(item, url) for item in items[:ITEMS_MAX]))


def link_of(html, base):
    """The absolute URL of the RSS or Atom feed a page names, None if none"""
    for tag in re.findall(r'<link\b[^>]*>', html[:LOOK_MAX], re.IGNORECASE):
        if re.search(r'type\s*=\s*["\']application/(?:rss|atom)\+xml', tag, re.IGNORECASE):
            href = re.search(r'href\s*=\s*["\']([^"\']+)', tag, re.IGNORECASE)
            if href:
                return urllib.parse.urljoin(base, html_module.unescape(href.group(1)))
    return None
