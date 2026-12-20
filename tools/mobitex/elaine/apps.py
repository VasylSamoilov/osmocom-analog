"""Sample web clipping applications at http://test.mobitex/apps/: one page per topic, the way the Palm VII's
built-in clipping applications are made (weather, news, quotes, scores, flights, maps, search,
reference, shop, bank), a full-screen photograph and a style sheet of every text format. Together they
use every CML feature the Palm VII (Palm OS 3.2) shows: docs/mobitex/web-clipping-pages.md.
All names, places and figures are invented samples.

Forms post back here; the answers are made from what was sent. The Palm sends %zipcode and %deviceid
as placeholders that the proxy replaces (Web Library PrvHandleSubstitutions): "[z" + base station ID
+ "]" and "[d" + MAN + "." + the radio ID's other half + "]", each number in base 26 written with
the letters a to z, most significant first."""
import datetime
import random
import re
from urllib.parse import parse_qsl

import art
import cml

HOST = 'test.mobitex'
ROOT = 'http://%s/' % HOST
SECURE_ROOT = 'https://%s/' % HOST
APPS = 'apps'
BASE26 = 26
TEXT_SMALL, TEXT_NORMAL, TEXT_LARGE, TEXT_HUGE = 2, 3, 5, 7
GREY_TEXT = (128, 128, 128)      # rendered dark grey (Web Clipping Developer's Guide: four shades)
SILVER = (192, 192, 192)         # rendered light grey
BLACK_TEXT = (0, 0, 0)
WHITE = (255, 255, 255)
CITIES = ('Northport', 'Lakeside', 'Hillcrest', 'Riverton', 'Bayview')
DAYS = ('Mon', 'Tue', 'Wed', 'Thu', 'Fri', 'Sat', 'Sun')
SKIES = (('sun', 'Sunny'), ('partly', 'Partly cloudy'), ('cloud', 'Cloudy'), ('rain', 'Rain'),
         ('snow', 'Snow'), ('storm', 'Thunderstorms'))
CHART_POINTS = 24
PICTURE_TOP, PICTURE_MIDDLE, PICTURE_BOTTOM = 3, 4, 5     # CmlIAlignEnum
FLIGHTS = 4
DEFAULT_DEPARTURE_S = 8 * 3600   # the time picker's first value: 08:00, seconds after midnight
FLIGHT_WITH_STOP = 2             # the flight that has a stop unless nonstop ones were asked for


# ---- what the Palm sends ----
def _base26(letters):
    value = 0
    for letter in letters:
        value = value * BASE26 + ord(letter) - ord('a')
    return value


def base_station(value):
    """The base station ID in a %zipcode placeholder, or None"""
    match = re.fullmatch(r'\[z([a-z]+)\]', value or '')
    return _base26(match.group(1)) if match else None


def device(value):
    """(MAN, other half of the radio ID) of a %deviceid placeholder, or None"""
    match = re.fullmatch(r'\[d([a-z]+)\.([a-z]+)\]', value or '')
    return (_base26(match.group(1)), _base26(match.group(2))) if match else None


def _form_fields(url, post):
    """The form fields of a request: the URL's query and the POST data"""
    query = url.split('?', 1)[1] if '?' in url else ''
    fields = dict(parse_qsl(query, keep_blank_values=True))
    fields.update(parse_qsl((post or b'').decode('latin-1'), keep_blank_values=True))
    return fields


def _seeded(*keys):
    """Sample figures that stay the same for the same question"""
    return random.Random('/'.join(str(key) for key in keys))


# ---- page parts ----
def _app_url(path='', secure=False):
    return (SECURE_ROOT if secure else ROOT) + APPS + ('/' + path if path else '')


def _page(title, app, history=None):
    """A page that starts with the application's banner"""
    page = cml.CML(title)
    page.history(history or title)
    page.image(bitmap=art.banner(APP_TITLES[app], app))
    page.br()
    return page


def _link(page, href, text, button=False):
    """A link; '#name' goes to an anchor of the same page without a request"""
    if href.startswith('#'):
        page.link(fragment=href[1:], button=button)
    else:
        page.link(href=href, button=button)
    page.text(text)
    page.end()


def _styled(page, style, text):
    """text in a style that pushes (bold, sup, address, ...), or plain when style is None"""
    if style:
        getattr(page, style)()
    page.text(text)
    if style:
        page.end()


def _bold(page, text):
    page.bold()
    page.text(text)
    page.end()


def _small(page, text):
    page.textsize(TEXT_SMALL)
    page.text(text)
    page.textsize(TEXT_NORMAL)


def _grey(page, text, colour=GREY_TEXT):
    page.color('textcolor', *colour)
    page.text(text)
    page.color('textcolor', *BLACK_TEXT)


def _cell(page, text, header=False, align=None, **more):
    page.td(header=header, align=align, **more)
    page.text(text)
    page.end()


def _label_row(page, label):
    """A form table row: the label right-aligned, then the open cell for the field"""
    page.tr()
    _cell(page, label, align='right')
    page.td()


def _end_row(page):
    page.end()
    page.end()


def _footer(page, *links):
    """A rule, then buttons back to the application and to the list of applications"""
    page.para()
    page.hr(width=100, percent=True, size=1, noshade=True)
    page.align('center')
    for href, text in links + ((_app_url(), 'Apps'),):
        _link(page, href, text, button=True)
        page.text(' ')
    page.align('left')
    return page.finish()


# ---- home ----
def home(_fields):
    page = cml.CML('Sample Apps')
    page.history('Sample apps &date &time')
    page.align('center')
    page.heading(5)
    page.text('Sample web clipping')
    page.end()
    page.table(width=153, align='center')
    for row in range(0, len(APP_LIST), 3):
        page.tr()
        for name, title, _ in APP_LIST[row:row + 3]:
            page.td(align='center', width=51)
            page.link(href=_app_url(name, secure=name == 'bank'))
            page.image(bitmap=art.app_icon(name))
            page.br()
            page.textsize(TEXT_SMALL)
            page.text(title)
            page.textsize(TEXT_NORMAL)
            page.end()
            page.end()
        page.end()
    page.end()
    page.para()
    _small(page, 'All names and figures are invented samples.')
    page.br()
    _link(page, ROOT, 'Back to the tests')
    page.align('left')
    return page.finish()


# ---- weather ----
def _forecast(rng, days):
    """(day, sky index, high, low) for days days"""
    out = []
    high = rng.randint(8, 24)
    for day in days:
        high += rng.randint(-3, 3)
        out.append((day, rng.randrange(len(SKIES)), high, high - rng.randint(4, 9)))
    return out


def _forecast_table(page, rows):
    page.table(width=150, padding=1)
    page.tr()
    for text, align in (('Day', None), ('', None), ('High', 'right'), ('Low', 'right')):
        _cell(page, text, header=True, align=align)
    page.end()
    for day, sky, high, low in rows:
        page.tr()
        _cell(page, day)
        page.td(align='center')
        page.image(bitmap=art.weather(SKIES[sky][0]), alt=SKIES[sky][1])
        page.end()
        _cell(page, '%d\xb0' % high, align='right')
        page.td(align='right')
        _grey(page, '%d\xb0' % low)
        page.end()
        page.end()
    page.end()


def weather(_fields):
    page = _page('Weather', 'weather', 'Weather &date &time')
    rng = _seeded('weather', datetime.date.today())
    sky = rng.randrange(len(SKIES))
    page.table(width=150)
    page.tr()
    page.td(valign='middle', width=36)
    page.image(bitmap=art.weather(SKIES[sky][0], 32), alt=SKIES[sky][1])
    page.end()
    page.td(valign='middle')
    _bold(page, CITIES[0])
    page.br()
    page.textsize(TEXT_HUGE)
    page.text('%d\xb0' % rng.randint(10, 25))
    page.textsize(TEXT_NORMAL)
    page.text(' C')
    page.br()
    _small(page, SKIES[sky][1])
    page.end()
    page.end()
    page.end()
    _small(page, 'Wind NW %d km/h, humidity %d%%' % (rng.randint(5, 30), rng.randint(40, 90)))
    page.br()
    _forecast_table(page, _forecast(rng, DAYS[:5]))
    page.para()
    page.form(_app_url('weather/forecast'))
    page.hidden('zip', '%zipcode')
    page.text('City ')
    page.select('city')
    page.option('My area', value='', selected=True)
    for city in CITIES:
        page.option(city)
    page.end()
    page.br()
    page.text('From ')
    page.datepicker('date')
    page.text(' ')
    page.submit('Forecast')
    page.end()
    return _footer(page)


def weather_forecast(fields):
    city = fields.get('city', '')
    station = base_station(fields.get('zip'))
    if not city:
        city = CITIES[station % len(CITIES)] if station is not None else CITIES[0]
    page = _page('Weather: ' + city, 'weather', city + ' &date &time')
    try:
        start = datetime.date.fromisoformat(fields.get('date', ''))
    except ValueError:
        start = datetime.date.today()
    _bold(page, city)
    page.text(' from %s\n' % start.strftime('%d %b %Y'))
    if station is not None:
        _small(page, 'Base station %d (the proxy reads it from %%zipcode: %s)' % (station, fields['zip']))
        page.br()
    days = [DAYS[(start.weekday() + k) % len(DAYS)] for k in range(5)]
    _forecast_table(page, _forecast(_seeded('weather', city, start), days))
    return _footer(page, (_app_url('weather'), 'Weather'))


# ---- news ----
STORIES = (
    ('Harbour opens new ferry pier', 'The sample city of Northport opened a second ferry pier on Monday. '
     'Crossings to Bayview now leave every twenty minutes.', 'We expect twice the passengers by summer,',
     'said the harbour office.'),
    ('Library extends evening hours', 'The Lakeside library stays open until nine on weekdays from next '
     'month. Readers asked for later hours in a survey.', 'Evenings are when people have time to read,',
     'a librarian said.'),
    ('Hillcrest marathon draws record field', 'Over 3000 runners entered the sample marathon, the most '
     'since it began. The course follows the river.', 'The hills at mile twenty decide the race,',
     'a runner said.'),
    ('Riverton tests quiet buses', 'Three electric buses join the Riverton routes for a six-month trial. '
     'Riders can comment at the depot.', 'They are quieter than the old ones,', 'one rider said.'),
)


def news(_fields):
    page = _page('News', 'news', 'News &date &time')
    _small(page, datetime.date.today().strftime('%A %d %B %Y'))
    page.br()
    page.image(bitmap=art.harbour(), align=0, hspace=2)
    page.link(href=_app_url('news/1'))
    _bold(page, STORIES[0][0])
    page.end()
    page.br()
    _small(page, STORIES[0][1][:70] + '...')
    page.clear(1)
    page.para()
    page.heading(6)
    page.text('More headlines')
    page.end()
    page.ul(cml.LIST_SQUARE)
    for number, story in enumerate(STORIES[1:], 2):
        page.li()
        _link(page, _app_url('news/%d' % number), story[0])
    page.end()
    page.form(_app_url('news/section'))
    page.text('Section ')
    page.select('s')
    for section in ('Local', 'Business', 'Science', 'Travel'):
        page.option(section)
    page.end()
    page.submit('Go')
    page.end()
    return _footer(page)


def news_story(number):
    title, body, quote, said = STORIES[number - 1]
    page = _page('News %d' % number, 'news', title)
    page.anchor('top')
    page.heading(4)
    page.text(title)
    page.end()
    page.italic()
    page.text('By the sample desk')
    page.end()
    page.br()
    if number == 1:
        page.align('center')
        page.image(bitmap=art.harbour(), alt='Harbour')
        page.br()
        _small(page, 'The new pier at dawn.')
        page.align('left')
        page.para()
    page.text(body)
    page.para()
    page.blockquote()
    page.text('"%s" %s' % (quote, said))
    page.end()
    page.text('More details follow in the evening edition. ')
    _link(page, '#top', 'Top')
    page.para()
    page.align('center')
    if number > 1:
        _link(page, _app_url('news/%d' % (number - 1)), '< Prev', button=True)
        page.text(' ')
    if number < len(STORIES):
        _link(page, _app_url('news/%d' % (number + 1)), 'Next >', button=True)
    page.align('left')
    return _footer(page, (_app_url('news'), 'Headlines'))


def news_section(fields):
    section = fields.get('s') or 'Local'
    page = _page('News: ' + section, 'news', section + ' &date &time')
    page.heading(5)
    page.text(section)
    page.end()
    page.ol()
    for number, story in enumerate(STORIES, 1):
        page.li()
        _link(page, _app_url('news/%d' % number), story[0])
    page.end()
    return _footer(page, (_app_url('news'), 'Headlines'))


# ---- quotes ----
SYMBOLS = {'SMPL': 'Sample Industries', 'DEMO': 'Demo Systems', 'XMPL': 'Example Foods',
           'TSTX': 'Test Exchange Group', 'MOCK': 'Mockup Motors'}


def _quote(symbol):
    """(last, change, opening, high, low, volume, closes) of a sample symbol, the same all day"""
    rng = _seeded('quote', symbol, datetime.date.today())
    price = rng.uniform(8, 120)
    closes = []
    for _ in range(CHART_POINTS):
        price *= 1 + rng.uniform(-0.04, 0.045)
        closes.append(price)
    last, previous = closes[-1], closes[-2]
    opening = previous * (1 + rng.uniform(-0.01, 0.01))
    return (last, last - previous, opening, max(last, opening) * 1.01, min(last, opening) * 0.99,
            rng.randint(10, 900) * 1000, closes)


def _change(page, change):
    if change < 0:
        _grey(page, '%.2f' % change)
    else:
        page.text('+%.2f' % change)


def stocks(_fields):
    page = _page('Quotes', 'stocks', 'Quotes &date &time')
    page.form(_app_url('stocks/quote'))
    page.text('Symbol ')
    page.input_text('sym', 'SMPL', size=6, maxlength=8)
    page.text(' ')
    page.select('view')
    page.option('Basic', value='b', selected=True)
    page.option('Detail', value='d')
    page.option('Chart', value='c')
    page.end()
    page.br()
    page.submit('Get quote')
    page.end()
    page.para()
    page.table(width=150, border=1, padding=1)
    page.caption()
    _small(page, 'Delayed 20 minutes. Sample data.')
    page.end()
    page.tr()
    for text, align in (('Symbol', None), ('Last', 'right'), ('Change', 'right')):
        _cell(page, text, header=True, align=align)
    page.end()
    for symbol in SYMBOLS:
        last, change = _quote(symbol)[:2]
        page.tr()
        page.td()
        _link(page, _app_url('stocks/quote?sym=%s&view=d' % symbol), symbol)
        page.end()
        _cell(page, '%.2f' % last, align='right')
        page.td(align='right')
        _change(page, change)
        page.end()
        page.end()
    page.end()
    page.para()
    _bold(page, 'Sample 100 index')
    page.br()
    page.image(bitmap=art.chart(_quote('index')[6]), alt='index chart')
    return _footer(page)


def stocks_quote(fields):
    symbol = (fields.get('sym') or '').strip().upper()
    view = fields.get('view', 'b')
    page = _page('Quote ' + symbol, 'stocks', symbol + ' &time')
    if symbol not in SYMBOLS:
        page.text('No sample symbol "%s". Try one of: %s.' % (symbol, ', '.join(SYMBOLS)))
        return _footer(page, (_app_url('stocks'), 'Quotes'))
    last, change, opening, high, low, volume, closes = _quote(symbol)
    _bold(page, '%s (%s)' % (SYMBOLS[symbol], symbol))
    page.br()
    page.textsize(TEXT_LARGE)
    page.text('%.2f ' % last)
    page.textsize(TEXT_NORMAL)
    _change(page, change)
    page.text(' (%+.1f%%)' % (100 * change / (last - change)))
    page.br()
    if view in ('d', 'c'):
        page.table(width=150, padding=1)
        for label, value, label2, value2 in (('Open', '%.2f' % opening, 'High', '%.2f' % high),
                                             ('Volume', '{:,}'.format(volume), 'Low', '%.2f' % low)):
            page.tr()
            _cell(page, label, header=True)
            _cell(page, value, align='right')
            _cell(page, label2, header=True)
            _cell(page, value2, align='right')
            page.end()
        page.end()
    if view == 'c':
        page.image(bitmap=art.chart(closes), alt='chart')
        page.br()
        _small(page, 'Last %d trading days' % CHART_POINTS)
    return _footer(page, (_app_url('stocks'), 'Quotes'))


# ---- scores ----
TEAMS = ('Northport Herons', 'Lakeside Otters', 'Hillcrest Owls', 'Riverton Foxes', 'Bayview Gulls',
         'Pinewood Elks')


def _games(league):
    rng = _seeded('games', league, datetime.date.today())
    teams = list(TEAMS)
    rng.shuffle(teams)
    return [(teams[k], rng.randint(0, 5), teams[k + 1], rng.randint(0, 5)) for k in range(0, len(teams), 2)]


def _scores(page, league):
    """The games of the week, two rows each: the winner bold, 'Final' over both rows"""
    page.table(width=150, border=1, padding=1)
    page.tr()
    _cell(page, 'Team', header=True)
    _cell(page, 'Goals', header=True, align='right')
    _cell(page, '', header=True)
    page.end()
    for home_team, home_goals, away_team, away_goals in _games(league):
        for k, (team, goals) in enumerate(((home_team, home_goals), (away_team, away_goals))):
            page.tr()
            page.td()
            if goals > (away_goals if k == 0 else home_goals):
                _bold(page, team)
            else:
                page.text(team)
            page.end()
            _cell(page, str(goals), align='right')
            if k == 0:
                page.td(align='center', valign='middle', rowspan=2)
                _small(page, 'Final')
                page.end()
            page.end()
    page.end()


def sports(fields):
    league = fields.get('league') or 'Sample League'
    page = _page('Scores', 'sports', league + ' &date')
    page.heading(5, align='center')
    page.text(league + ', week 12')
    page.end()
    _scores(page, league)
    page.para()
    _bold(page, 'Standings')
    page.ol()
    rng = _seeded('standings', league)
    records = sorted(((rng.randint(3, 11), rng.randint(0, 8), team) for team in TEAMS), reverse=True)
    for won, lost, team in records:
        page.li()
        page.text(team + ' ')
        page.mono()
        page.text('%d-%d' % (won, lost))
        page.end()
    page.end()
    page.form(_app_url('sports'))
    page.select('league')
    for name in ('Sample League', 'Example Cup', 'Demo Division'):
        page.option(name, selected=name == league)
    page.end()
    page.submit('Show')
    page.end()
    return _footer(page)


# ---- flights ----
def travel(_fields):
    page = _page('Flights', 'travel', 'Flights')
    page.form(_app_url('travel/search'), post=True)
    page.radio('trip', 'one', text='One way', checked=True)
    page.radio('trip', 'round', text='Round trip')
    page.table(width=150)
    for label, name, value in (('From', 'from', 'Northport'), ('To', 'to', 'Bayview')):
        _label_row(page, label)
        page.input_text(name, value, size=12, maxlength=24)
        _end_row(page)
    _label_row(page, 'Date')
    page.datepicker('date')
    _end_row(page)
    _label_row(page, 'After')
    page.timepicker('time', DEFAULT_DEPARTURE_S)
    _end_row(page)
    _label_row(page, 'Seats')
    page.select('seats')
    for count in '1234':
        page.option(count)
    page.end()
    page.text(' ')
    page.select('class')
    page.option('Economy', value='y', selected=True)
    page.option('Business', value='c')
    page.end()
    _end_row(page)
    page.end()
    page.checkbox('nonstop', 'yes', text='Nonstop only')
    page.br()
    page.submit('Search')
    page.text(' ')
    page.reset('Clear')
    page.end()
    return _footer(page)


def travel_search(fields):
    origin, destination = fields.get('from') or 'Northport', fields.get('to') or 'Bayview'
    page = _page('Flights found', 'travel', '%s-%s' % (origin, destination))
    _bold(page, '%s to %s' % (origin, destination))
    page.br()
    cabin = 'business' if fields.get('class') == 'c' else 'economy'
    _small(page, '%s after %s, %s seat(s), %s%s' % (fields.get('date', ''), fields.get('time', ''),
                                                     fields.get('seats', '1'), cabin,
                                                     ', nonstop' if fields.get('nonstop') else ''))
    page.br()
    rng = _seeded('flights', origin, destination, fields.get('date'))
    try:
        hour = int(fields.get('time', '08:00').split(':')[0])
    except ValueError:
        hour = 8
    page.table(width=150, border=1, padding=1)
    page.tr()
    for text in ('Flight', 'Dep', 'Arr', 'Fare'):
        _cell(page, text, header=True)
    page.end()
    for k in range(FLIGHTS):
        depart = (hour + 2 * k + rng.randint(0, 1)) % 24
        minutes = rng.choice((0, 15, 30, 45))
        stop = not fields.get('nonstop') and k == FLIGHT_WITH_STOP
        flight = 'SX%d' % (100 + 7 * k)
        page.tr()
        page.td()
        page.link(href=_app_url('travel/book?f=' + flight, secure=True))
        page.text(flight)
        page.end()
        if stop:
            page.sup()
            page.text('1')
            page.end()
        page.end()
        _cell(page, '%02d:%02d' % (depart, minutes))
        _cell(page, '%02d:%02d' % ((depart + 1 + int(stop)) % 24, (minutes + 50) % 60))
        _cell(page, '%d' % rng.randint(59, 240), align='right')
        page.end()
    page.end()
    page.sup()
    page.text('1')
    page.end()
    _small(page, ' one stop. Tap a flight to book it (secure).')
    return _footer(page, (_app_url('travel'), 'Flights'))


def travel_book(fields, secure):
    flight = fields.get('f', 'SX100')
    page = _page('Book ' + flight, 'travel', 'Booking ' + flight)
    if not secure:
        page.text('Bookings are made over the secure link only.\n')
        return _footer(page, (_app_url('travel/book?f=' + flight, secure=True), 'Secure'))
    _bold(page, 'Flight %s' % flight)
    page.text(' - this page came encrypted.\n')
    page.form(_app_url('travel/booked', secure=True), post=True)
    page.hidden('f', flight)
    page.text('Name ')
    page.input_text('name', size=14, maxlength=30)
    page.br()
    page.text('PIN ')
    page.input_text('pin', size=6, maxlength=6, password=True)
    page.br()
    page.submit('Confirm')
    page.end()
    return _footer(page, (_app_url('travel'), 'Flights'))


def travel_booked(fields, secure):
    page = _page('Booked', 'travel', 'Booked ' + fields.get('f', ''))
    page.align('center')
    page.heading(4)
    page.text('Booked' if secure else 'Not booked')
    page.end()
    page.text('Flight %s for %s. ' % (fields.get('f', '?'), fields.get('name') or 'you'))
    page.text('PIN received (%d characters, sent encrypted).' % len(fields.get('pin', '')))
    page.align('left')
    return _footer(page, (_app_url('travel'), 'Flights'))


# ---- maps ----
ROUTE = (('Start at', 'Harbour St'), ('Left on', 'Mill Rd'), ('Right on', 'Park Ave'),
         ('Left on', 'Hill Rd'), ('Arrive at', 'Hill Rd 12'))


def maps(fields):
    origin = fields.get('from') or 'Harbour St'
    destination = fields.get('to') or 'Hill Rd 12'
    page = _page('Maps', 'maps', 'Route to ' + destination)
    page.image(bitmap=art.city_map(), alt='map')
    page.br()
    _small(page, 'Circle: %s. Triangle: %s.' % (origin, destination))
    page.para()
    page.ol()
    for number, (turn, street) in enumerate(ROUTE, 1):
        if number == len(ROUTE):
            page.li(kind=cml.LIST_DISC)
        else:
            page.li()
        page.text(turn + ' ')
        _bold(page, destination if number == len(ROUTE) else origin if number == 1 else street)
    page.end()
    page.dl()
    page.dt()
    page.text('Distance')
    page.dd()
    page.text('4.2 km')
    page.dt()
    page.text('Driving time')
    page.dd()
    page.text('about 9 minutes')
    page.end()
    page.form(_app_url('maps'))
    page.text('From ')
    page.input_text('from', origin, size=12)
    page.br()
    page.text('To ')
    page.input_text('to', destination, size=12)
    page.text(' ')
    page.submit('Route')
    page.end()
    return _footer(page)


# ---- search ----
def search(_fields):
    page = _page('Search', 'search', 'Search')
    page.form(_app_url('search/results'))
    page.input_text('q', size=16, maxlength=40)
    page.submit('Find')
    page.br()
    page.checkbox('in', 'web', text='Pages', checked=True)
    page.checkbox('in', 'people', text='People')
    page.br()
    page.checkbox('in', 'places', text='Businesses')
    page.br()
    page.text('Near ')
    page.select('near')
    page.option('My area', value='%zipcode', selected=True)
    for city in CITIES:
        page.option(city)
    page.end()
    page.end()
    page.para()
    _small(page, 'Popular: ')
    for word in ('weather', 'ferry', 'library'):
        _link(page, _app_url('search/results?q=' + word), word)
        page.text(' ')
    return _footer(page)


def search_results(fields):
    words = fields.get('q', '').strip() or 'sample'
    page = _page('Found: ' + words, 'search', 'Search: ' + words)
    page.text('Results for ')
    _bold(page, words)
    near = fields.get('near', '')
    station = base_station(near)
    if station is not None:
        page.text(' near base station %d' % station)
    elif near:
        page.text(' near ' + near)
    page.text(':\n')
    page.ol()
    for href, text in ((_app_url('weather'), 'Weather for %s' % CITIES[0]),
                       (_app_url('news/1'), STORIES[0][0]),
                       (_app_url('maps?to=' + words.title()), 'Map: ' + words.title()),
                       (_app_url('reference#' + words[0].lower()), 'Reference: ' + words[0].upper())):
        page.li()
        _link(page, href, text)
    page.end()
    page.heading(6)
    page.text('Contacts')
    page.end()
    page.text('Sample Help Desk, ')
    _link(page, 'mailto:help@example.org?subject=' + words, 'write')
    page.br()
    page.text('Keep a note: ')
    _link(page, 'palm:memo.appl', 'Memo Pad')
    return _footer(page, (_app_url('search'), 'Search'))


# ---- reference ----
ENTRIES = (
    ('a', 'atlas', 'AT-les', 'A book of maps.', None),
    ('b', 'beacon', 'BEE-ken', 'A light or signal that guides ships.', 'beakon'),
    ('c', 'cove', 'KOHV', 'A small sheltered bay.', None),
    ('d', 'delta', 'DEL-te', 'Land at a river mouth; also the Greek letter D.', None),
    ('e', 'estuary', 'ES-choo-er-ee', 'Where a river meets the sea.', None),
)


def reference(_fields):
    page = _page('Reference', 'reference', 'Reference')
    page.anchor('top')
    page.align('center')
    for letter, *_ in ENTRIES:
        _link(page, '#' + letter, letter.upper())
        page.text(' ')
    page.align('left')
    page.dl()
    for letter, word, sound, meaning, old in ENTRIES:
        page.dt()
        page.anchor(letter)
        _bold(page, word)
        page.text(' ')
        page.mono()
        page.text(sound)
        page.end()
        page.dd()
        page.text(meaning)
        if old:
            page.text(' Old spelling: ')
            page.strike()
            page.text(old)
            page.end()
        page.text(' ')
        _link(page, '#top', '^')
    page.end()
    page.para()
    for style, text in ((None, 'Units: m'), ('sup', '2'), (None, ', H'), ('sub', '2'), (None, 'O. '),
                        ('underline', 'Underlined'), (None, ', '), ('italic', 'italic'), (None, '.'),
                        ('address', 'Sample Reference Desk, 1 Example Square')):
        _styled(page, style, text)
    return _footer(page)


# ---- shop ----
def shop(_fields):
    page = _page('Shop', 'shop', 'Shop')
    page.image(bitmap=art.kettle(), align=2, hspace=2)
    page.heading(5)
    page.text('Kettle, 1.5 litres')
    page.end()
    page.textsize(TEXT_LARGE)
    _bold(page, '29.90')
    page.textsize(TEXT_NORMAL)
    page.br()
    page.image(bitmap=art.stars(4), alt='4 of 5 stars')
    _small(page, ' 38 reviews')
    page.br()
    _small(page, 'Steel, boils one cup in 50 s.')
    page.clear(1)
    page.para()
    page.form(_app_url('shop/cart'), post=True)
    page.hidden('sku', 'K15-SAMPLE')
    page.text('Colour ')
    page.radio('colour', 'silver', text='Silver', checked=True)
    page.radio('colour', 'black', text='Black')
    page.br()
    page.text('Qty ')
    page.select('qty')
    for count in '12345':
        page.option(count)
    page.end()
    page.text(' ')
    page.submit('Add to cart')
    page.end()
    return _footer(page)


def shop_cart(fields):
    page = _page('Cart', 'shop', 'Cart')
    try:
        quantity = max(1, int(fields.get('qty', '1')))
    except ValueError:
        quantity = 1
    page.table(width=150, border=1, padding=1)
    page.tr()
    for text, align in (('Item', None), ('Qty', 'right'), ('Sum', 'right')):
        _cell(page, text, header=True, align=align)
    page.end()
    page.tr()
    _cell(page, 'Kettle, %s' % fields.get('colour', 'silver'))
    _cell(page, str(quantity), align='right')
    _cell(page, '%.2f' % (29.9 * quantity), align='right')
    page.end()
    page.tr()
    _cell(page, 'Total', header=True, colspan=2)
    _cell(page, '%.2f' % (29.9 * quantity), header=True, align='right')
    page.end()
    page.end()
    _small(page, 'Item %s' % fields.get('sku', '?'))
    page.para()
    page.align('center')
    _link(page, _app_url('shop/checkout?qty=%d' % quantity, secure=True), 'Check out', button=True)
    page.align('left')
    return _footer(page, (_app_url('shop'), 'Shop'))


def shop_checkout(fields, secure):
    page = _page('Check out', 'shop', 'Check out')
    page.form(_app_url('shop/ordered', secure=True), post=True)
    page.hidden('qty', fields.get('qty', '1'))
    page.text('Deliver to\n')
    page.input_text('name', 'Sample Customer', size=18, maxlength=40)
    page.br()
    page.input_text('street', '1 Example Square', size=18, maxlength=40)
    page.br()
    page.text('Note for the courier\n')
    page.textarea('note', 'Ring twice.', rows=2, cols=24)
    page.br()
    page.checkbox('gift', 'yes', text='Gift wrap')
    page.br()
    page.submit('Place order')
    page.end()
    if not secure:
        _small(page, '(Not encrypted: open it from the cart.)')
    return _footer(page, (_app_url('shop'), 'Shop'))


def shop_ordered(fields, secure):
    page = _page('Ordered', 'shop', 'Order &date &time')
    page.heading(4, align='center')
    page.text('Thank you')
    page.end()
    page.text('%s kettle(s) to %s, %s.' % (fields.get('qty', '1'), fields.get('name', '?'),
                                           fields.get('street', '?')))
    if fields.get('gift'):
        page.text(' Gift wrapped.')
    page.para()
    page.blockquote()
    page.italic()
    page.text(fields.get('note', ''))
    page.end()
    page.end()
    _small(page, 'Sent %s.' % ('encrypted' if secure else 'in the clear'))
    return _footer(page, (_app_url('shop'), 'Shop'))


# ---- bank ----
ACCOUNTS = (('Current', 1250.40, -35.10), ('Savings', 8020.00, 0.0), ('Card', -312.75, -48.00))
SAMPLE_CUSTOMER = '12345678'


def bank(_fields, secure):
    page = _page('Bank', 'bank', 'Bank')
    if not secure:
        page.text('The bank pages are served over the secure link only: ')
        _link(page, _app_url('bank', secure=True), 'sign in')
        return _footer(page)
    page.text('Sign in. This page came encrypted.\n')
    page.form(_app_url('bank/accounts', secure=True), post=True)
    page.hidden('id', '%deviceid')
    page.table()
    for label, name, password in (('Customer', 'user', False), ('PIN', 'pin', True)):
        _label_row(page, label)
        page.input_text(name, None if password else SAMPLE_CUSTOMER, size=10, maxlength=10, password=password)
        _end_row(page)
    page.end()
    page.checkbox('keep', 'yes', text='Remember me')
    page.br()
    page.submit('Sign in')
    page.text(' ')
    page.reset('Clear')
    page.end()
    return _footer(page)


def bank_accounts(fields, secure):
    page = _page('Accounts', 'bank', 'Accounts &date &time')
    if not secure:
        page.text('Please sign in over the secure link.')
        return _footer(page, (_app_url('bank', secure=True), 'Sign in'))
    handheld = device(fields.get('id'))
    _bold(page, 'Customer %s' % fields.get('user', '?'))
    page.br()
    if handheld:
        _small(page, 'Handheld MAN %06X (%%deviceid: %s)' % (handheld[0], fields['id']))
        page.br()
    page.table(width=150, border=1, padding=1)
    page.tr()
    for text, align in (('Account', None), ('Balance', 'right'), ('Pending', 'right')):
        _cell(page, text, header=True, align=align)
    page.end()
    for name, balance, pending in ACCOUNTS:
        page.tr()
        _cell(page, name)
        _cell(page, '%.2f' % balance, align='right')
        page.td(align='right')
        _grey(page, '%.2f' % pending if pending else '-')
        page.end()
        page.end()
    page.end()
    page.para()
    _transfer_form(page)
    return _footer(page, (_app_url('bank', secure=True), 'Sign out'))


def _transfer_form(page):
    page.form(_app_url('bank/transfer', secure=True), post=True)
    _bold(page, 'Transfer')
    page.br()
    page.select('from')
    for name, *_ in ACCOUNTS:
        page.option(name)
    page.end()
    page.text(' to ')
    page.select('to')
    page.option('Savings')
    page.option('Current')
    page.end()
    page.br()
    page.text('Amount ')
    page.input_text('amount', '100.00', size=8, maxlength=10)
    page.br()
    page.text('On ')
    page.datepicker('date')
    page.br()
    page.textarea('memo', 'Monthly saving', rows=2, cols=24)
    page.br()
    page.submit('Transfer')
    page.end()


def bank_transfer(fields, secure):
    page = _page('Transfer', 'bank', 'Transfer &date &time')
    page.heading(5, align='center')
    page.text('Transfer %s' % ('done' if secure else 'refused'))
    page.end()
    page.text('%s from %s to %s on %s.\n' % (fields.get('amount', '?'), fields.get('from', '?'),
                                            fields.get('to', '?'), fields.get('date', '?')))
    _small(page, 'Memo: ' + fields.get('memo', ''))
    return _footer(page, (_app_url('bank/accounts', secure=True), 'Accounts'))


# ---- photo and styles ----
def photo(_fields):
    page = cml.CML('Photo')
    page.history('Photo')
    page.image(bitmap=art.photo(), alt='Mountain lake')
    page.br()
    _small(page, 'Mountain lake in four greys. Photo: public domain (CC0).')
    return _footer(page)


def styles(_fields):
    page = _page('Styles', 'styles', 'Styles')
    for level in range(1, 7):
        page.heading(level)
        page.text('Heading %d' % level)
        page.end()
    for size in range(1, 8):
        page.textsize(size)
        page.text('%d ' % size)
    page.textsize(TEXT_NORMAL)
    page.br()
    for name in ('bold', 'italic', 'underline', 'strike', 'mono'):
        getattr(page, name)()
        page.text(name)
        page.end()
        page.text(' ')
    page.br()
    for colour, name in ((GREY_TEXT, 'gray'), (SILVER, 'silver'), (BLACK_TEXT, 'black')):
        _grey(page, name + ' ', colour)
    page.br()
    for align in ('left', 'center', 'right'):
        page.align(align)
        page.text(align + '\n')
    page.align('left')
    page.hr()
    page.hr(width=50, percent=True, size=3, align='right')
    page.hr(width=80, size=2, align='center', noshade=True)
    for kinds in ((cml.LIST_DISC, cml.LIST_SQUARE, cml.LIST_CIRCLE),
                  (cml.LIST_LOWER, cml.LIST_UPPER, cml.LIST_ROMAN_UPPER)):
        if kinds[0] < cml.LIST_NUMBERS:
            page.ul(kinds[0])
        else:
            page.ol(kinds[0])
        for kind in kinds:
            page.li(kind=kind)
            page.text('item')
        page.end()
    page.blockquote()
    page.text('A block quote is indented.')
    page.end()
    _styles_pictures(page)
    _styles_table_and_lists(page)
    page.para()
    page.text('Silver page: ')
    page.link(href=_app_url('styles/silver'), title='Styles on silver')
    page.text('open')
    page.end()
    return _footer(page)


def _styles_pictures(page):
    """Picture alignment against the text, and vertical space"""
    icon = art.app_icon('photo', art.SMALL_ICON)
    for align, name in ((PICTURE_TOP, 'top'), (PICTURE_MIDDLE, 'middle'), (PICTURE_BOTTOM, 'bottom')):
        page.text(name)
        page.image(bitmap=icon, align=align)
        page.text(' ')
    page.br()
    page.align('center')
    page.image(bitmap=icon, vspace=4)
    page.br()
    page.align('left')
    _small(page, 'centred, 4 pixels above and below')
    page.para()


def _styles_table_and_lists(page):
    """Cell spacing, row alignment, cell height and no wrapping; a pop-up list and a multiple choice. A
    single-choice list box (size > 0) is left out: the Palm VII leaves its first highlight standing after
    another item is tapped and cuts its frame (docs/mobitex/web-clipping-pages.md)."""
    page.table(border=1, spacing=3, padding=1)
    page.tr(align='center', valign='bottom')
    _cell(page, 'row', height=24)
    _cell(page, 'centred, at the bottom')
    page.end()
    page.tr()
    _cell(page, 'no wrap: one long line', nowrap=True, colspan=2)
    page.end()
    page.end()
    page.para()
    page.form(ROOT + 'echo')
    page.text('One of a list ')
    page.select('one')
    for name in ('Pop-up', 'list', 'items'):
        page.option(name)
    page.end()
    page.br()
    page.text('Several of a list:\n')
    page.select('many', size=3, multiple=True)
    for name in ('First', 'Second', 'Third'):
        page.option(name)
    page.end()
    page.br()
    page.submit('Send')
    page.end()
    page.para()


def styles_silver(_fields):
    page = cml.CML('Silver')
    page.history('Silver page')
    page.color('bgcolor', *SILVER)
    page.heading(4)
    page.text('Silver background')
    page.end()
    page.text('Black text, ')
    _grey(page, 'gray text', GREY_TEXT)
    page.text(', ')
    _grey(page, 'white text', WHITE)
    page.text('.\n')
    page.image(bitmap=art.app_icon('photo'))
    page.text(' a picture on it')
    return _footer(page, (_app_url('styles'), 'Styles'))


APP_LIST = (('weather', 'Weather', weather), ('news', 'News', news), ('stocks', 'Quotes', stocks),
            ('sports', 'Scores', sports), ('travel', 'Flights', travel), ('maps', 'Maps', maps),
            ('search', 'Search', search), ('reference', 'Reference', reference), ('shop', 'Shop', shop),
            ('bank', 'Bank', None), ('photo', 'Photo', photo), ('styles', 'Styles', styles))
APP_TITLES = {name: title for name, title, _ in APP_LIST}
PAGES = {'': home, 'weather/forecast': weather_forecast, 'news/section': news_section,
         'stocks/quote': stocks_quote, 'travel/search': travel_search, 'search/results': search_results,
         'shop/cart': shop_cart, 'styles/silver': styles_silver}
PAGES.update({name: function for name, _, function in APP_LIST if function})
SECURE_PAGES = {'bank': bank, 'bank/accounts': bank_accounts, 'bank/transfer': bank_transfer,
                'travel/book': travel_book, 'travel/booked': travel_booked, 'shop/checkout': shop_checkout,
                'shop/ordered': shop_ordered}


def page(url, path, post=None):
    """The CML of apps/... (path without the query), or None"""
    name = path[len(APPS):].split('#', 1)[0].strip('/')
    fields = _form_fields(url, post)
    if name in PAGES:
        return PAGES[name](fields)
    if name in SECURE_PAGES:
        return SECURE_PAGES[name](fields, url.startswith('https:'))
    match = re.fullmatch(r'news/(\d+)', name)
    if match and 1 <= int(match.group(1)) <= len(STORIES):
        return news_story(int(match.group(1)))
    return None
