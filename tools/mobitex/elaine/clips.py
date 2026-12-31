"""Answers to the web clipping applications the Palms came with (ELAINE_EMULATE_PALM_CLIPS, on unless 0).
Every request to a host of a catalog (clips_match.py) gets a small demo page made here (clips_pages.py) and
never goes to the Internet, also when the catalogs do not know its path.

Each page starts with the line "Demo, not from <service>" and ends with a link to the test pages. Which link
or form a request belongs to is found by host, path and fixed fields; what was typed is left open. Fields that
a catalog marks private (names, passwords, accounts, addresses, messages) are dropped here before a page is
made; the log names the application and its page, never a field.

http://test.mobitex/clips lists the catalogs with a link to every demo page. A link there asks with GET and
sample fields, also for a form that the application sends with POST; an https entry has a second link over
http, for a Palm without our key."""
import logging
import re
from urllib.parse import quote

import apps
import clips_match
import clips_pages
import cml
from clips_match import PALMS, PLACEHOLDER, TYPED, catalog

TEST_URL = 'http://test.mobitex/'
CATALOG_URL = TEST_URL + 'clips'
ROWS_PER_PAGE = 20                 # entries on one page of a catalog, about 1.5 KB
FIRST_PAGE_LINKS = 12              # entries on the first page of an application
TITLE_MAX = 20                     # characters of a page title
# sample values of typed fields for the links of a catalog, by field name; any other: SAMPLE_WORD
SAMPLES = {'symbol': 'SMPL', 'ticker': 'SMPL', 'symb': 'SMPL', 'darp': 'NPT', 'aarp': 'BYV', 'fltno': '100',
           'r': 'test.mobitex/', 'ZID': '%zipcode', 'zz': '%zipcode', 'desc': 'Lakeside', 'dt': '',
           'city_destination': 'Lakeside', 'City': 'Lakeside', 'c': 'Lakeside', 's': 'AZ', 'State': 'az',
           'CITY_ORIGIN': 'Northport', 'CITY_DESTINATION': 'Bayview', 'STATE_ORIGIN': '',
           'STATE_DESTINATION': '', 'Domain': 'example.com', 'h': '', 'company': 'Sample'}
SAMPLE_WORD = 'sample'

log = logging.getLogger('elaine')


# ---- a request ----
def _value(values):
    """The value of a field that arrived more than once: a typed one before one the Palm put in"""
    given = [value for value in values if value]
    return next((value for value in given if apps.base_station(value) is None), given[0] if given else '')


def _visible_fields(entry, sent, url):
    """The fields of an entry that a page may use: no private ones, none the catalog does not know"""
    fields = entry.link.get('fields', ())
    if [field['type'] for field in fields] == ['text']:
        # MyPalm puts the typed text behind its address as it is, '&' and '+' included
        name = fields[0]['name']
        return {name: url.partition('&%s=' % name)[2]}
    names = {field['name']: field['type'] for field in fields if not field.get('private')}
    visible = {name: ' '.join(sent[name]) if kind == 'checkbox' else _value(sent[name])
               for name, kind in names.items() if name in sent}
    visible.update({name: value for name, value in entry.fixed.items() if value})
    return visible


def page(url, post=None):
    """The demo page (CML) for a URL that clips_match.app_of gives an application for"""
    app = clips_match.app_of(url)
    host, path, _ = clips_match.split(url)
    story = clips_pages.is_story(path)
    if story:
        log.info('  demo page: %s, a story', app)
        return _story_page(app, host, story)
    sent = clips_match.sent_fields(url, post)
    entry = clips_match.entry_of(url, sent)
    builder = clips_pages.builder_for(entry.app, entry.subject) if entry else None
    if builder is None:
        log.info('  demo page: %s, first page', app)
        return _first_page(app, host)
    log.info('  demo page: %s, %s: %s', entry.app, entry.page, entry.link['text'])
    ask = clips_pages.Ask(host, entry.link['text'], entry.subject, _visible_fields(entry, sent, url))
    out = _start(entry.app)
    builder(out, ask)
    return _finish(out, host)


# ---- pages ----
def _start(app):
    """A page with its first line. The title does not name the service."""
    out = cml.CML('Demo')
    out.history('Demo %s &date &time' % clips_pages.SERVICES[app][0])
    out.text('Demo, not from %s\n' % clips_pages.SERVICES[app][0])
    return out


def _link(out, href, text):
    apps._link(out, href, text)
    out.br()


def _finish(out, host=None):
    """The last lines: the first page of the application, the test pages"""
    out.hr()
    if host:
        _link(out, 'http://%s/' % host, 'First page')
    _link(out, TEST_URL, 'Test pages')
    return out.finish()


def _story_page(app, host, story):
    out = _start(app)
    clips_pages.story(out, *story)
    return _finish(out, host)


def _row_text(entry):
    """What a link in a list says: the text in the application; for a button or picture also the page, and
    the action or program asked for"""
    text = entry.link['text']
    if text.startswith('[') or 'fields' in entry.link:
        program = clips_match.split(entry.link['url'])[1].rstrip('/').rsplit('/', 1)[-1]
        return '%s (%s, %s)' % (text.strip('[]'), entry.page, entry.fixed.get('fw_action') or program)
    return text


def _sample_fields(entry):
    """The fields of a form with sample values, without the private ones"""
    names = set()
    for field in entry.link.get('fields', ()):
        name, kind = field['name'], field['type']
        if field.get('private') or not name or name in names:
            continue
        names.add(name)
        if kind == 'select':
            value = next((option for option in field['options'] if option[:1].isalnum()), field['options'][0])
        elif kind in TYPED:
            value = SAMPLES.get(name, SAMPLE_WORD)
        else:
            value = field['value']
        yield name, value


def sample_url(entry):
    """The address that opens the page of an entry with sample fields. %deviceid and %zipcode stay as they
    are: the Palm puts in its values, also in a link of a page it got from the server."""
    url = entry.link['url']
    for name, value in _sample_fields(entry):
        safe = '%/' if PLACEHOLDER.fullmatch(value) or '/' in value else ''
        url += '%s%s=%s' % ('&' if '?' in url else '?', quote(name), quote(value, safe=safe))
    return url


def _entry_links(out, entry):
    """A link to the page of an entry; an https one also over http, which works without our key"""
    url = sample_url(entry)
    apps._link(out, url, _row_text(entry))
    if entry.link['https']:
        out.text(' https, needs our key; ')
        apps._link(out, 'http:' + url.partition(':')[2], 'without')
    out.br()


def _distinct(entries):
    """Entries without those that ask the same"""
    return list({sample_url(entry): entry for entry in reversed(entries)}.values())[::-1]


def slug(app):
    return re.sub(r'\W+', '-', app).strip('-').lower()


def _first_page(app, host):
    """The first page of an application: links to its first pages, and to all of them in the catalog of the
    newest Palm that has it"""
    out = _start(app)
    _link(out, TEST_URL, 'Test pages')
    palm = next(palm for palm in reversed(PALMS) if app in catalog(palm)[1])
    entries = _distinct(catalog(palm)[1][app])
    of_host = [entry for entry in entries if entry.host == host]
    for entry in (of_host or entries)[:FIRST_PAGE_LINKS]:
        _entry_links(out, entry)
    _link(out, '%s/%s/%s' % (CATALOG_URL, palm, slug(app)), 'All pages')
    return _finish(out)


def _catalog_app_page(palm, app, start):
    out = cml.CML(clips_pages.SERVICES[app][0][:TITLE_MAX])
    entries = _distinct(catalog(palm)[1][app])
    end = min(start + ROWS_PER_PAGE, len(entries))
    out.text('%s, demo pages %d to %d of %d\n' % (app, start + 1, end, len(entries)))
    for entry in entries[start:end]:
        _entry_links(out, entry)
    if end < len(entries):
        _link(out, '%s/%s/%s/%d' % (CATALOG_URL, palm, slug(app), end), 'More')
    _link(out, '%s/%s' % (CATALOG_URL, palm), catalog(palm)[0])
    return _finish(out)


def catalog_page(path):
    """The catalogs at http://test.mobitex/clips: the Palms, .../<palm>: its applications,
    .../<palm>/<application>[/<number of the first entry>]: its pages. None for another path"""
    _, *parts = path.strip('/').split('/')
    if not parts:
        out = cml.CML('Original clippings')
        out.text('Demo pages for the web clipping applications of each Palm\n')
        for palm in PALMS:
            _link(out, '%s/%s' % (CATALOG_URL, palm), catalog(palm)[0])
        return _finish(out)
    palm, *rest = parts
    if palm not in PALMS:
        return None
    if not rest:
        out = cml.CML(catalog(palm)[0])
        for app, entries in catalog(palm)[1].items():
            _link(out, '%s/%s/%s' % (CATALOG_URL, palm, slug(app)),
                  '%s (%d)' % (app, len(_distinct(entries))))
        return _finish(out)
    app = next((name for name in catalog(palm)[1] if slug(name) == rest[0]), None)
    start = rest[1] if rest[1:] else '0'
    if app is None or not start.isdecimal() or int(start) >= len(_distinct(catalog(palm)[1][app])):
        return None
    return _catalog_app_page(palm, app, int(start))
