"""Demo pages behind the links of the Palms' own web clipping applications: one builder for each kind of
answer (headlines, quote, weather, route, addresses, ...) and, for each application, which of its requests get
which kind. All data is invented (clips_data.py, apps.py); the figures of quotes, scores and weather change
with the day, else the same question gives the same answer.

A builder writes the body of a page: builder(page, ask). The first line (it is a demo) and the last links are
written by clips.py. No page has a sign-in form, and no builder ever gets a private field (Ask.fields)."""
import dataclasses
import datetime
import re
from typing import Dict
from urllib.parse import quote_plus

import apps
import art
import clips_data as data
import settings

SHOWN_MAX = 40                 # characters of a typed word shown on a page
MILES_MAX = 60
FLIGHTS = 4
FLIGHT_MINUTES = (0, 10, 25, 40, 55)
WEEKDAYS = 5                   # days of a forecast
LIST_LENGTH = 3
TEST_ROOT = 'http://test.mobitex/'
FILES_URL = TEST_ROOT + 'files'
STORY_PATH = 'demo/story/'     # on the host of an application: <topic>/<number>
WEB_SCHEMES = ('http://', 'https://')


@dataclasses.dataclass
class Ask:
    """What a page is asked for"""
    host: str
    text: str                  # the text of the link or button
    subject: str               # address and fixed fields of the link or form, without what the Palm put in
    fields: Dict[str, str]     # the fields of the form that are not private

    def get(self, name, default=''):
        """A field as it can be shown: one line, not too long. The first line of a list, such as
        '** Select One **', is no choice."""
        text = ''.join(c for c in self.fields.get(name, '') if c.isprintable()).strip()
        return default if not text or text.startswith('**') else text[:SHOWN_MAX]

    def link(self, path):
        return 'http://%s/%s' % (self.host, path)

    def near(self, *names):
        """The place asked about: a typed one, else the city that stands for the base station"""
        for name in names:
            value = self.get(name)
            station = apps.base_station(value)
            if station is not None:
                return apps.CITIES[station % len(apps.CITIES)]
            if value and '%' not in value and value.strip('0'):
                return 'ZIP ' + value if value.isdigit() else value
        return apps.CITIES[0]


def _title(page, text):
    apps._bold(page, text)
    page.br()


def _note(page, text):
    apps._small(page, text)
    page.br()


def _table(page, header, rows):
    """A table; the columns after the first are right-aligned"""
    page.table(width=150, border=1, padding=1)
    for is_header, cells in [(True, header)] + [(False, row) for row in rows]:
        page.tr()
        for column, text in enumerate(cells):
            apps._cell(page, text, header=is_header, align='right' if column else None)
        page.end()
    page.end()


def _links(page, links):
    """A list of (address, text)"""
    page.ul()
    for href, text in links:
        page.li()
        apps._link(page, href, text)
    page.end()


def _first(words, text, default):
    return next((kind for word, kind in words if re.search(word, text, re.IGNORECASE)), default)


# ---- news ----
def headlines(page, ask):
    """The headlines of the topic named by the chosen category or the address, each a link to its story"""
    chosen = ask.get('cat')
    topic = _first(data.TOPIC_WORDS, chosen, '') or _first(data.TOPIC_WORDS, ask.subject, 'general')
    _title(page, chosen or ask.text)
    _note(page, datetime.date.today().strftime('%d %B %Y'))
    _links(page, [(ask.link('%s%s/%d' % (STORY_PATH, topic, number)), title)
                  for number, (title, _) in enumerate(data.STORIES[topic], 1)])


def story(page, topic, number):
    title, text = data.STORIES[topic][number - 1]
    _title(page, title)
    page.text(text)
    page.br()


def is_story(path):
    """(topic, number) of the path of a story, None for another path"""
    topic, _, number = path[len(STORY_PATH):].partition('/')
    if path.startswith(STORY_PATH) and topic in data.STORIES and number in ('1', '2', '3'):
        return topic, int(number)
    return None


# ---- money ----
def _signed(change):
    return '%+.2f' % change


def quote(page, ask):
    """A quote for any typed symbol; as chart or with news when asked for"""
    symbol = (ask.get('symbol') or ask.get('ticker') or ask.get('symb') or 'SMPL').upper()
    view = (ask.get('view') or ask.get('destination') or 'b').lower()[0]
    last, change, opening, high, low, volume, closes = apps._quote(symbol)
    _title(page, '%s (%s)' % (apps.SYMBOLS.get(symbol, 'Sample company'), symbol))
    page.textsize(apps.TEXT_LARGE)
    page.text('%.2f ' % last)
    page.textsize(apps.TEXT_NORMAL)
    page.text('%s\n' % _signed(change))
    if view in ('b', 'd', 'q'):
        _table(page, ('Open', 'High', 'Low', 'Volume'),
               [('%.2f' % opening, '%.2f' % high, '%.2f' % low, '{:,}'.format(volume))])
    if view == 'c':
        page.image(bitmap=art.chart(closes), alt='chart')
        page.br()
    if view in ('n', 'm'):
        story(page, 'business', apps._seeded(symbol).randint(1, LIST_LENGTH))


def find_symbol(page, ask):
    _title(page, 'Symbols for "%s"' % ask.get('company', 'sample'))
    _table(page, ('Company', 'Symbol'), [(name, symbol) for symbol, name in apps.SYMBOLS.items()])


def watchlist(page, ask):
    number = ask.get('listid')
    _title(page, 'List ' + number if number else 'Portfolio')
    if ask.get('task') == 'e' or ask.get('portfolio').startswith('Edit'):
        page.text('The list of the demo is fixed.\n')
    rows = [(symbol,) + apps._quote(symbol)[:2] for symbol in apps.SYMBOLS]
    _table(page, ('Symbol', 'Last', 'Change'),
           [(symbol, '%.2f' % last, _signed(change)) for symbol, last, change in rows])


def indices(page, _ask):
    _title(page, 'Markets')
    rows = [(name,) + apps._quote(name)[:2] for name in data.INDICES]
    _table(page, ('Index', 'Last', 'Change'),
           [(name, '%.1f' % (last * 100), _signed(change * 100)) for name, last, change in rows])


def index_chart(page, _ask):
    _title(page, data.INDICES[0])
    page.image(bitmap=art.chart(apps._quote(data.INDICES[0])[-1]), alt='chart')
    page.br()


def movers(page, ask):
    """The largest gains, losses or volumes of an exchange. cat: '.TT', then P per cent or N dollars and
    G gain or L loss, or MA most active"""
    exchange = {'.N': 'NYSE', '.Q': 'NASDAQ', '.A': 'AMEX'}.get(ask.get('ex'), 'NYSE')
    category = ask.get('cat', '.TTPG')
    rows = [(symbol,) + apps._quote(exchange + symbol) for symbol in apps.SYMBOLS]
    if category.endswith('MA'):
        _title(page, '%s: most active' % exchange)
        rows.sort(key=lambda row: -row[6])
        _table(page, ('Symbol', 'Last', 'Volume'),
               [(row[0], '%.2f' % row[1], '{:,}'.format(row[6])) for row in rows])
        return
    sign = -1 if category.endswith('L') else 1
    _title(page, '%s: %s' % (exchange, 'losers' if sign < 0 else 'gainers'))
    rows.sort(key=lambda row: -abs(row[2]))
    _table(page, ('Symbol', 'Last', 'Change'),
           [(row[0], '%.2f' % row[1], _signed(sign * abs(row[2]))) for row in rows])


# ---- weather ----
def _forecast(page, place):
    today = datetime.date.today()
    rng = apps._seeded('clips weather', place.lower(), today)
    sky = apps.SKIES[rng.randrange(len(apps.SKIES))]
    _title(page, place)
    page.image(bitmap=art.weather(sky[0], 32), alt=sky[1])
    page.text(' %s, %d\xb0 C\n' % (sky[1], rng.randint(6, 25)))
    days = [apps.DAYS[(today.weekday() + k) % len(apps.DAYS)] for k in range(WEEKDAYS)]
    apps._forecast_table(page, apps._forecast(rng, days))


def weather(page, ask):
    """The weather of the typed city or of the base station's area"""
    _forecast(page, ask.near('city_destination', 'zip'))


def weather_places(page, ask):
    """The places of a state, each a link to its weather"""
    state = ask.get('selectRegion', 'AL')
    _title(page, 'Places in ' + state)
    address = ask.link('cgi-bin/3com/palm/palm_city_search.pl?city_destination=')
    _links(page, [(address + quote_plus('%s, %s' % (city, state)), city) for city in apps.CITIES])


# ---- on the road ----
def route(page, ask):
    """Directions between two towns. Street addresses are private fields and are not shown."""
    towns = []
    for end, town in (('ORIGIN', apps.CITIES[0]), ('DESTINATION', apps.CITIES[4])):
        typed = ask.get('CITY_' + end)
        state = ask.get('STATE_' + end)
        towns.append(', '.join(part for part in (typed or town, state) if part))
    _title(page, '%s to %s' % tuple(towns))
    rng = apps._seeded('route', *towns)
    page.ol()
    miles = 0
    for turn in data.TURNS:
        length = rng.randint(1, MILES_MAX // len(data.TURNS))
        miles += length
        page.li()
        page.text('%s %s, %d mi' % (turn, rng.choice(data.STREETS), length))
    page.li()
    page.text('Arrive in ' + towns[1])
    page.end()
    page.text('%d miles, about %d minutes.\n' % (miles, miles * 3 // 2 + 5))


def traffic(page, ask):
    place = ask.get('tc') or ask.near('zip')
    _title(page, 'Traffic: ' + place)
    rng = apps._seeded('traffic', place, datetime.date.today())
    _links_less(page, ['%s: %s' % (street, rng.choice(data.INCIDENTS))
                       for street in rng.sample(data.STREETS, LIST_LENGTH)])


def _links_less(page, texts):
    """A list of texts without links"""
    page.ul()
    for text in texts:
        page.li()
        page.text(text)
    page.end()


def _addresses(page, kind, place):
    """Businesses with address and telephone number (555-01xx: numbers kept free for examples)"""
    rng = apps._seeded(kind, place.lower())
    page.table(width=150, padding=1)
    for name in data.BUSINESSES.get(kind, data.BUSINESSES['shop']):
        page.tr()
        page.td()
        apps._bold(page, name)
        page.br()
        apps._small(page, '%d %s, %.1f mi, 555-01%02d' % (rng.randint(1, 99), rng.choice(data.STREETS),
                                                          rng.uniform(0.2, 6), rng.randint(0, 99)))
        page.end()
        page.end()
    page.end()


def near(kind, heading):
    """A builder: businesses of one kind near the place asked about"""
    def build(page, ask):
        place = ask.near('zz', 'ZID', 'zip', 'z')
        _title(page, '%s near %s' % (heading, place))
        _addresses(page, kind, place)
    return build


def tow(page, ask):
    page.text('No truck was called: this page only shows a list.\n')
    near('tow', 'Road help')(page, ask)


def yellow_pages(page, ask):
    """The category is the first part of 'name#number#number#word', or a typed heading"""
    heading = ask.get('h') or ask.get('v', 'Shops').split('#')[0]
    town = ', '.join(part for part in (ask.get('c', apps.CITIES[0]), ask.get('s')) if part)
    _title(page, '%s in %s' % (heading, town))
    _addresses(page, _first(((r'hotel|otels', 'hotel'), (r'restaurant', 'food'), (r'book', 'books')),
                            heading, 'shop'), heading + town)


def brands(page, ask):
    """The boxes that were ticked, sent as codes"""
    kinds = [BRAND_KINDS[code] for code in ask.fields.get('br', '').split() if code in BRAND_KINDS]
    names = ', '.join(kinds[:LIST_LENGTH]) or 'Shops'
    _title(page, names + ' near ' + apps.CITIES[0])
    _addresses(page, 'food' if names == 'Food' else 'shop', names)


BRAND_KINDS = {'mo': 'Banks', 'ca': 'Auto', 'fa': 'Fashion', 'el': 'Electronics', 'dp': 'Dept stores',
               'en': 'Entertainment', 'gr': 'Groceries', 'fo': 'Food', 'ho': 'Home', 'ga': 'Gas stations',
               'of': 'Office', 'he': 'Health', 'sh': 'Shipping', 'ht': 'Hotels', 'sp': 'Sporting',
               'tr': 'Travel'}


def people(page, _ask):
    """Always the same invented persons: the typed name is a private field and is not used"""
    _title(page, 'People found')
    rng = apps._seeded('people')
    _table(page, ('Name', 'Telephone'), [(name, '555-01%02d' % rng.randint(0, 99)) for name in data.PLAYERS])


# ---- flights ----
def _clock(minutes):
    return '%02d:%02d' % (minutes // 60 % 24, minutes % 60)


def _departure_hour(text):
    """The hour of a time such as 600A or 1200P; 6 if there is none"""
    match = re.fullmatch(r'(\d{1,2})00([AP])', text)
    return int(match.group(1)) % 12 + (12 if match.group(2) == 'P' else 0) if match else 6


def timetable(page, ask):
    origin, destination = ask.get('darp', 'NPT').upper(), ask.get('aarp', 'BYV').upper()
    _title(page, 'Flights %s - %s' % (origin, destination))
    if ask.get('dt'):
        _note(page, ask.get('dt'))
    rng = apps._seeded('timetable', origin, destination, ask.get('dt'))
    airline = ask.get('aln') if len(ask.get('aln')) == len('XX') else 'XX'
    rows = []
    for k in range(FLIGHTS):
        start = (_departure_hour(ask.get('tm')) + 2 * k) * 60 + rng.choice(FLIGHT_MINUTES)
        rows.append(('%s%d' % (airline, rng.randint(100, 999)), _clock(start),
                     _clock(start + rng.randint(50, 200))))
    _table(page, ('Flight', 'Dep', 'Arr'), rows)


def flight_status(page, ask):
    number = '%s %s' % (ask.get('aln', 'XX'), ask.get('fltno', '100'))
    _title(page, 'Flight %s, %s' % (number, ask.get('dt', 'Today')))
    rng = apps._seeded('flight', number, ask.get('dt'))
    start = rng.randint(6 * 60, 20 * 60)
    late = rng.choice((0, 0, 0, 15, 40))
    end = start + rng.randint(50, 200)
    _table(page, ('', 'Plan', 'Now'), [('Dep', _clock(start), _clock(start + late)),
                                       ('Arr', _clock(end), _clock(end + late))])
    page.text('On time.\n' if not late else '%d minutes late.\n' % late)


def flight_search(page, ask):
    _title(page, 'Flights')
    page.form(ask.link('ppttdisp.ctl'), post=True)
    for name, value in (('Service', 'PALM'), ('DID', '%deviceid'), ('Ver', '1.0')):
        page.hidden(name, value)
    for label, name, value in (('From ', 'darp', 'NPT'), ('To ', 'aarp', 'BYV')):
        page.text(label)
        page.input_text(name, value, size=4, maxlength=3)
        page.text(' ')
    page.br()
    page.datepicker('dt')
    page.br()
    page.submit('Timetable')
    page.end()
    page.text('Nothing can be booked here.\n')


def airports(page, ask):
    words = ask.get('desc').lower()
    found = [row for row in data.AIRPORTS if words and words in row[1].lower()] or data.AIRPORTS
    _title(page, 'Airport codes')
    _table(page, ('City', 'Code'), [(city, code) for code, city in found])


# ---- sport ----
def _league(ask):
    """The name of a league or tour from the address: .../nfl/sco.html, .../golf/pga_rank.html"""
    folder, _, file = ask.subject.partition(' ')[0].rpartition('/')
    name = file.split('_')[0] if '_' in file and not re.match(r'stand_|rank_', file) else \
        re.sub(r'/(?:sched)$', '', folder).split('/')[-1]
    return name.upper()


def scores(page, ask):
    _title(page, 'Scores ' + _league(ask))
    apps._scores(page, _league(ask))


def standings(page, ask):
    individual = re.search(r'/(?:golf|car)/', ask.subject)
    _title(page, '%s %s' % (_league(ask), ask.text))
    rng = apps._seeded('clips standings', ask.subject)
    points = sorted((rng.randint(20, 99) for _ in data.PLAYERS), reverse=True)
    names = rng.sample(data.PLAYERS if individual else apps.TEAMS, len(points))
    _table(page, ('Name', 'Points'), [(name, str(count)) for name, count in zip(names, points, strict=True)])


def schedule(page, ask):
    _title(page, '%s: %s' % (_league(ask), ask.text))
    rng = apps._seeded('clips schedule', ask.subject)
    today = datetime.date.today()
    individual = re.search(r'/(?:golf|car)/', ask.subject)
    rows = []
    for week in range(1, FLIGHTS + 1):
        day = today + datetime.timedelta(days=7 * week - rng.randint(0, 2))
        what = rng.choice(apps.CITIES) if individual else 'vs ' + rng.choice(data.OPPONENTS)
        rows.append((what, day.strftime('%d %b')))
    _table(page, ('Event' if individual else 'Game', 'Date'), rows)


# ---- films, goods, answers ----
def films(page, ask):
    _title(page, 'Films near ' + ask.near('ZID'))
    rng = apps._seeded('films', ask.near('ZID'))
    _table(page, ('Film', 'Kind', 'Time'),
           [(name, kind, _clock(rng.randint(17 * 4, 21 * 4) * 15)) for name, kind in data.FILMS])


def goods(page, ask):
    """Goods found for typed words, or the most wanted ones of a department"""
    words = ask.get('validation-form-field.keywords') or ask.get('k')
    department = ask.get('validation-form-field.index') + ' ' + ask.subject
    kind = _first(data.PRODUCT_WORDS, department, 'goods')
    _title(page, 'Found for "%s"' % words if words else 'Most wanted: ' + kind)
    rng = apps._seeded('goods', kind, words.lower())
    page.ol()
    for name, maker in data.PRODUCTS[kind]:
        page.li()
        page.text('%s, %s, %d.90' % (name, maker, rng.randint(5, 40)))
    page.end()
    page.text('Nothing can be bought here.\n')


def answers(page, ask):
    """Search results for a typed question or words, or the questions of a channel"""
    words = ask.get('ask') if 'ask.asp' in ask.subject else ask.get('q')
    _title(page, 'Results for "%s"' % words if words else ask.text)
    topic = _first(data.TOPIC_WORDS, words or ask.subject, 'general')
    results = [(ask.link('%s%s/%d' % (STORY_PATH, topic, number)), title)
               for number, (title, _) in enumerate(data.STORIES[topic], 1)]
    _links(page, results + [(TEST_ROOT + 'apps/reference', 'Reference'), (TEST_ROOT + 'apps/maps', 'Map')])


def hot_sites(page, _ask):
    _title(page, 'Hot sites')
    _links(page, [(TEST_ROOT + 'apps/' + name, title) for name, title, _ in apps.APP_LIST])


# ---- accounts and messages that go nowhere ----
def usage(page, _ask):
    """The account page of the wireless service: invented figures, no name"""
    _title(page, 'Usage this month')
    rng = apps._seeded('usage', datetime.date.today().strftime('%Y-%m'))
    web, mail = rng.randint(10, 90), rng.randint(5, 40)
    _table(page, ('Used for', 'Kilobytes'),
           [('Web', str(web)), ('Mail', str(mail)), ('All', str(web + mail))])
    page.text('No sign-in is needed here. What was typed was dropped.\n')


def orders(page, _ask):
    _title(page, 'Orders')
    _table(page, ('Order', 'State'), [('Sample 1001', 'sent'), ('Sample 1002', 'being packed')])


def no_account(page, _ask):
    _title(page, 'Account')
    page.text('This demo has no accounts and needs no sign-in. What was typed was dropped.\n')


def not_done(heading, text):
    """A builder: says that nothing was sent, ordered or changed"""
    def build(page, _ask):
        _title(page, heading)
        page.text(text + '\n')
    return build


# ---- the i705's MyPalm ----
def directory(page, ask):
    category = re.search(r'/us/(\w+)\.html', ask.subject).group(1)
    _title(page, category.title())
    _links(page, [('http://%s/' % host, name) for name, host in data.DIRECTORY[category]])


def visit(page, ask):
    """The address typed into MyPalm, as a link: only a tap on it asks for that page"""
    address = ''.join(c for c in ask.fields.get('r', '') if c.isprintable() and c != ' ')
    if address and not address.lower().startswith(WEB_SCHEMES):
        address = 'http://' + address
    _title(page, 'Go to')
    if address.lower().rstrip('/') in ('', 'http:', 'http://www.'):
        page.text('No address was typed.\n')
        return
    apps._link(page, address, address[:SHOWN_MAX])
    page.br()
    if not settings.WEB:
        _note(page, 'Pages from the web are switched off.')


def downloads(page, ask):
    words = ask.get('search')
    _title(page, 'Found for "%s"' % words if words else ask.text)
    page.ol()
    for name in sorted(data.DOWNLOADS, key=lambda name: apps._seeded(ask.subject, words, name).random()):
        page.li()
        page.text(name)
    page.end()
    apps._link(page, FILES_URL, 'Files to download')
    page.br()


# application (its name in the catalogs) -> (name of the service, ((pattern in the address and the fixed
# fields, builder), ...)); the first pattern found counts, a request without one gets the first page. The
# account form of 'Palm Inc' is the one of 'palmnet'.
SERVICES = {
    'abcnews': ('ABCNEWS.com', (
        (r'/newsflash/|/sections/', headlines), (r'portfolio', watchlist), (r'indices', indices),
        (r'symbol\.html', quote), (r'company\.html', find_symbol),
        (r'/(?:status|login|logout)\.', no_account))),
    'ESPN': ('ESPN.com', (
        (r'/sco\.', scores), (r'stand_|_standings|rank|_leader', standings), (r'sched', schedule),
        (r'news|/other/', headlines))),
    'Fidelity': ('Fidelity', (
        (r':password|new_acct|so_n?[rb]', no_account), (r'fw_action=q[dr]', quote),
        (r'fw_action=watch', watchlist), (r'mktidx', indices), (r'tenlst', movers))),
    'MapQuest': ('MapQuest', ((r'trip', route), (r'traffic', traffic))),
    'palmnet': ('Palm.Net', ((r'device_usage', usage),)),
    'Palm Inc': ('Palm', (
        (r'storehome', goods), (r'page=(?:storestatus|ordersupport)', orders), (r'page=news', headlines))),
    'People Srch': ('Yahoo People Search', ((r'.', people),)),
    'Travelocity': ('Travelocity', (
        (r'ppairavail', flight_search), (r'pphotrqst', near('hotel', 'Hotels')),
        (r'ppcarrqst', near('rental', 'Rental cars')),
        (r'ppexrqst', not_done('Itineraries', 'There are none: nothing can be booked here.')),
        (r'pplogoff', no_account), (r'ppfmdisp', flight_status), (r'ppttdisp', timetable),
        (r'ppendisp', not_done('Flight paging', 'No page will be sent. What was typed was dropped.')),
        (r'ppdelist', airports))),
    'USWEST': ('U S WEST Dex', ((r'n:text', people), (r'search', yellow_pages))),
    'Weather': ('weather.com', (
        (r'weathernews', headlines), (r'city_select', weather_places), (r'search', weather))),
    'wsj.com': ('wsj.com', ((r'headlines', headlines),)),
    'Amazon': ('Amazon.com', ((r'/ya\.|setup|sign-in', no_account), (r'.', goods))),
    'AskJeeves': ('Ask Jeeves', ((r'.', answers),)),
    'bn': ('bn.com', (
        (r'os\.pl\?s=De', not_done('Login', 'This demo has no accounts: there is nothing to switch off.')),
        (r'os\.pl', orders), (r'sl\.pl', near('books', 'Bookshops')),
        (r'ec\.pl', not_done('Greeting card', 'No card was sent. What was typed was dropped.')),
        (r'ws\.pl', not_done('About', 'This page and all others here are made by this network.')),
        (r'.', goods))),
    'BrandFinder': ('BrandFinder', (
        (r'about', not_done('About', 'The shops shown here are invented.')), (r'.', brands))),
    'CBS-MKTW': ('MarketWatch', ((r'/news\.asp', quote), (r'rthead', headlines), (r'portfolio', watchlist))),
    'Moviefone': ('Moviefone', ((r'ClosestTheatres', near('theatre', 'Theatres')), (r'MovieGenre', films))),
    'TravelSOS': ('TravelerSOS', (
        (r'tow_form|business', tow), (r'taxi', near('taxi', 'Taxis')),
        (r'rental', near('rental', 'Rental cars')), (r'hotel|category=H', near('hotel', 'Hotels')),
        (r'rest\.cfm|category=F', near('food', 'Food')),
        (r'mail_msg', not_done('Message', 'No message was sent. What was typed was dropped.')),
        (r'register', no_account))),
    'usatoday': ('USATODAY.com', (
        (r'/market\.', indices), (r'djia', index_chart), (r'hotsites', hot_sites), (r'.', headlines))),
    'MyPalm': ('MyPalm', (
        (r'/portal/', directory), (r'mypalmbrowse', visit), (r'google', answers), (r'go2\.cgi', downloads)))}


def builder_for(app, subject):
    """The builder for a request of an application, None: its first page"""
    return next((builder for pattern, builder in SERVICES[app][1] if re.search(pattern, subject)), None)
