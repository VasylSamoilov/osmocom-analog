"""The catalogs of the web clipping applications the Palms came with (clips/*.json, written by
clips/clips_catalog.py): which application a URL belongs to, and which of its links or forms a request comes
from. Every URL request passes here, so this module does not load what the demo pages need (clips.py)."""
import functools
import json
import os
import re
from typing import Dict, NamedTuple
from urllib.parse import parse_qsl

import activation
import mmgateway
import settings

FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'clips')
PALMS = ('vii', 'viix', 'i705')
PALM_DOMAINS = ('palm.com', 'palm.net')
# hosts below these domains without an entry of their own get the first page of this application
DOMAINS = {'palm.com': 'MyPalm', 'palm.net': 'MyPalm', 'abcnews.go.com': 'abcnews'}
# requests of the activation, the mail set-up and the mail gateway: no web clipping, answered elsewhere
OTHER_HOSTS = ('register.palm.com', 'samplereg.palm.com', 'mybeta.palm.com', 'mymail.palm.com',
               mmgateway.HOST)
OTHER_PATHS = ('activation.cgi', activation.DOWNLOAD_PATH, 'MobileReg', 'FetchPRC.cgi')   # on Palm's hosts
PLACEHOLDER = re.compile(r'%(?:deviceid|zipcode)', re.IGNORECASE)   # the Palm puts in its own values
TYPED = ('text', 'password', 'textarea', 'date', 'time')            # types of the fields that are typed in


class Entry(NamedTuple):
    """A link or form of an application"""
    app: str
    page: str
    link: Dict                     # as in the catalog
    host: str
    path: 're.Pattern'             # of the path, the device values left open
    fixed: Dict[str, str]          # fields whose value is given; '' where the Palm puts in its own
    typed: tuple                   # the names of the typed fields

    @property
    def subject(self):
        """Address and fields, for the patterns of clips_pages.SERVICES"""
        words = [self.link['url']]
        for field in self.link.get('fields', ()):
            given = field['type'] in ('hidden', 'submit')
            words.append(field['name'] + ('=' + field['value'] if given else ':' + field['type']))
        return ' '.join(words)


def split(url):
    """(host in small letters without a port, path, query) of a URL"""
    rest = url.split('://', 1)[-1]
    host, slash, path = re.match(r'([^/?#]*)(/?)(.*)', rest, re.DOTALL).groups()
    path, _, query = path.partition('?') if slash else ('', '', path.lstrip('?'))
    return host.split(':')[0].rstrip('.').lower(), path.split('#', 1)[0], query


def _entry(app, page, link):
    host, path, query = split(link['url'])
    pattern = '[^/]*'.join(re.escape(part) for part in PLACEHOLDER.split(path))
    fields = link.get('fields', ())
    fixed = dict(parse_qsl(PLACEHOLDER.sub('', query), keep_blank_values=True))
    fixed.update((field['name'], PLACEHOLDER.sub('', field['value']))
                 for field in fields if field['type'] == 'hidden')
    return Entry(app, page, link, host, re.compile(pattern), fixed,
                 tuple(field['name'] for field in fields if field['type'] in TYPED))


@functools.lru_cache(maxsize=None)
def catalog(palm):
    """(name of the Palm, {application: its entries}) of a catalog file"""
    with open(os.path.join(FOLDER, palm + '.json'), encoding='utf-8') as file:
        found = json.load(file)
    return found['palm'], {app['app']: [_entry(app['app'], page['page'], link)
                                        for page in app['pages'] for link in page['links']]
                           for app in found['apps']}


@functools.lru_cache(maxsize=None)
def _by_host():
    hosts = {}
    for palm in PALMS:
        for entries in catalog(palm)[1].values():
            for entry in entries:
                hosts.setdefault(entry.host, []).append(entry)
    return hosts


def _domain(host, domains):
    """The domain a host belongs to, None if to none of them"""
    return next((domain for domain in domains if host == domain or host.endswith('.' + domain)), None)


def app_of(url):
    """The application a URL belongs to by its host, None: not for the demo pages, or they are off"""
    if not settings.EMULATE_PALM_CLIPS:
        return None
    host, path, _ = split(url)
    if host in OTHER_HOSTS or (_domain(host, PALM_DOMAINS) and path.rsplit('/', 1)[-1] in OTHER_PATHS):
        return None
    if host in _by_host():
        return _by_host()[host][0].app
    return DOMAINS.get(_domain(host, DOMAINS))


def sent_fields(url, post):
    """Name -> the values of a request's fields: those of the address, then the POST data (8-bit text)"""
    sent = {}
    for part in (split(url)[2], (post or b'').decode('latin-1')):
        for name, value in parse_qsl(part, keep_blank_values=True, encoding='cp1252', errors='replace'):
            sent.setdefault(name, []).append(value)
    return sent


def _all_arrived(fixed, sent):
    """Whether every fixed field was sent, with its value where that is known"""
    return all(name in sent and (not value or value in sent[name]) for name, value in fixed.items())


def entry_of(url, sent):
    """The entry a request comes from, None if there is none. Several forms of a page may have the same
    address, and a Palm may send the fields of all forms of the page: the form whose fixed fields all arrived
    counts, before others the one that something was typed into, then the one with the most fixed fields."""
    host, path, _ = split(url)
    best, best_rank = None, None
    for entry in _by_host().get(host, ()):
        if not entry.path.fullmatch(path) or not _all_arrived(entry.fixed, sent):
            continue
        rank = (sum(any(sent.get(name, ())) for name in entry.typed), len(entry.fixed))
        if best is None or rank > best_rank:
            best, best_rank = entry, rank
    return best


def logged_url(url):
    """A URL as it may be logged: without its fields when it goes to the demo pages"""
    return url if app_of(url) is None else url.partition('?')[0]
