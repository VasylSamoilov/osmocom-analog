#!/usr/bin/env python3
"""The demo pages for the Palms' own web clipping applications (clips.py): every link and form of the three
catalogs, asked for as a Palm asks. Unit tests: python3 -m unittest test_clips"""
import inspect
import json
import os
import re
import subprocess
import sys
import unittest
from unittest import mock
from urllib.parse import quote_plus

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import activation  # noqa: E402
import clips  # noqa: E402
import clips_match  # noqa: E402
import clips_data  # noqa: E402
import clips_pages  # noqa: E402
import cml  # noqa: E402
import ctp  # noqa: E402
import elaine  # noqa: E402
import mmgateway  # noqa: E402
import pages  # noqa: E402
import settings  # noqa: E402
import web  # noqa: E402

DEVICE = '[dghpp.ppgoll]'       # what the Palm with MAN 01B001 sends for %deviceid
STATION = '[zjx]'               # area 1, base 1 for %zipcode
SECRET = 'Xyzzy77'              # typed into every private field
TYPED_WORD = 'Zorkmid'          # typed into every other field
PAGE_MAX = 8000                 # bytes of CML, as one part of a page from the web (ELAINE_WEB_CML_MAX)
WEB_FUNCTIONS = [name for name, value in vars(web).items()
                 if inspect.isfunction(value) and value.__module__ == 'web']


def _on_the_palm(text):
    """The text of a link or a hidden field with the values the Palm puts in"""
    text = re.sub('%deviceid', DEVICE, text, flags=re.IGNORECASE)
    return re.sub('%zipcode', STATION, text, flags=re.IGNORECASE)


def _escaped(value):
    return quote_plus(_on_the_palm(value), safe="!\"#$'(),-.<>\\]^_`{|}~")


def _typed_value(field):
    if field['type'] == 'select':
        return field['options'][0]
    if field['type'] in ('hidden', 'submit', 'checkbox', 'radio'):
        return field['value']
    return SECRET if field.get('private') else TYPED_WORD


def _pairs(form):
    return ['%s=%s' % (quote_plus(field['name']), _escaped(_typed_value(field)))
            for field in form['fields'] if field['name']]


def _request(link, forms):
    """(url, POST data) as a Palm sends them for a link, or for a form with the fields of the given forms"""
    url = _on_the_palm(link['url'])
    if 'fields' not in link:
        return url, None
    data = '&'.join(pair for form in forms for pair in _pairs(form))
    if link['method'] == 'POST':
        return url, data.encode('latin-1')
    return url + ('&' if '?' in url else '?') + data, None


def _catalog_links():
    """(palm, application, page, link) of all three catalogs"""
    for palm in clips_match.PALMS:
        with open(os.path.join(clips_match.FOLDER, palm + '.json'), encoding='utf-8') as file:
            for app in json.load(file)['apps']:
                for page in app['pages']:
                    for link in page['links']:
                        yield palm, app['app'], page, link


def _requests():
    """Every link and form; a form with its own fields only, and with those of all forms of its page"""
    for palm, app, page, link in _catalog_links():
        yield (palm, app, page['page'], link['text'], 'own'), app, _request(link, [link])
        forms = [other for other in page['links'] if 'fields' in other and other['method'] == link['method']]
        if 'fields' in link and len(forms) > 1:
            yield (palm, app, page['page'], link['text'], 'all'), app, _request(link, forms)


def _asks_nothing(app, url, post=None):
    """Whether a request is the one of Fidelity's form without a button: it sends no action"""
    return app == 'Fidelity' and b'fw_action' not in url.encode() + (post or b'')


def _text(content):
    """The page as 8-bit CML, in which its texts are plain bytes"""
    return cml.eight_bit(content).decode('latin-1')


class Case(unittest.TestCase):
    def setUp(self):
        self.enterContext(mock.patch.object(settings, 'EMULATE_PALM_CLIPS', True))
        self.enterContext(mock.patch.object(settings, 'WEB', True))
        for name in WEB_FUNCTIONS:
            error = AssertionError('asked the web: ' + name)
            self.enterContext(mock.patch.object(web, name, side_effect=error))

    def check_page(self, content, service):
        self.assertLess(len(content), PAGE_MAX)
        for os41 in (False, True):
            cml.recode(content, os41=os41)
        text = _text(content)
        self.assertIn('Demo, not from ' + service, text)
        self.assertIn('http://test.mobitex/\0Test pages', text)
        self.assertNotIn(SECRET.lower(), text.lower())


class EveryLink(Case):
    def test_every_request_gets_its_demo_page(self):
        for what, app, (url, post) in _requests():
            with self.subTest(what), self.assertLogs('elaine') as logged:
                result = pages.url_result(url, post)
                self.assertIsInstance(result, pages.Page)
                self.check_page(result.content, clips_pages.SERVICES[app][0])
                self.assertTrue(pages.url_response(url, post))
                lines = ' '.join(logged.output)
                self.assertIn('demo page: %s, ' % ('palmnet' if 'myaccount' in url else app), lines)
                self.assertEqual('first page' in lines, _asks_nothing(app, url, post))
                for private in (SECRET, TYPED_WORD, DEVICE):
                    self.assertNotIn(private.lower(), lines.lower())

    def test_no_page_asks_for_a_password(self):
        for what, _, (url, post) in _requests():
            with self.subTest(what):
                tokens = cml.recode(pages.url_result(url, post).content)[1]
                self.assertNotIn(('tag', cml.TAGS['password']), tokens)

    def test_links_of_a_catalog_page_open_demo_pages(self):
        for palm in clips_match.PALMS:
            for app, entries in clips_match.catalog(palm)[1].items():
                for entry in entries:
                    url = _on_the_palm(clips.sample_url(entry))
                    with self.subTest((palm, app, url)), self.assertLogs('elaine') as logged:
                        self.check_page(pages.url_result(url).content, clips_pages.SERVICES[app][0])
                        self.assertEqual('first page' in ' '.join(logged.output), _asks_nothing(app, url))


class Answers(Case):
    """What was asked for is on the page"""

    def text_of(self, url, post=None):
        return _text(pages.url_result(url, post).content)

    def test_quote(self):
        for post in (b'src_ver=2.0&zip=a&device=b&fw_action=qd&symbol=abcd&view=b',
                     b'src_ver=2.0&zip=a&device=b&fw_action=qd&symbol=abcd&view=b&fw_action=watch&qt_action=qd'
                     b'&listid=1&task=r'):
            self.assertIn('(ABCD)', self.text_of('http://fens.fidelityinv.com/cgi-bin/PalmServer', post))

    def test_route(self):
        post = (b'results_display_mode=text&OPC=x&ADDR_ORIGIN=1+Secret+Way&CITY_ORIGIN=Oldtown'
                b'&STATE_ORIGIN=AZ&DPC=x&ADDR_DESTINATION=&CITY_DESTINATION=Newtown&STATE_DESTINATION=')
        text = self.text_of('http://palm.mapquest.com/PalmVII/2.0/mqtripplus', post)
        self.assertIn('Oldtown, AZ to Newtown', text)
        self.assertNotIn('Secret Way', text)

    def test_weather(self):
        url = 'http://harvest.weather.com/cgi-bin/3com/palm/palm_city_search.pl'
        self.assertIn('Oldtown', self.text_of(url, b'city_destination=Oldtown&action=Go'))
        self.assertEqual(self.text_of(url, b'city_destination=Oldtown&action=Go'),
                         self.text_of(url, b'city_destination=Oldtown&action=Go'))

    def test_portal(self):
        text = self.text_of('http://mpcontent.palm.com/cgi-bin/go2.cgi?page=v2top')
        self.assertIn('http://test.mobitex/files', text)
        text = self.text_of('http://mpcontent.palm.com/cgi-bin/mypalmbrowse.cgi?v=hidden'
                            '&r=www.example.com/a?b=1&c=2')
        self.assertIn('http://www.example.com/a?b=1&c=2\0', text)
        for category in ('finance', 'news', 'local'):
            text = self.text_of('http://mpcontent.palm.com/wca/portal/us/%s.html' % category)
            self.assertIn('http://%s/' % clips_data.DIRECTORY[category][0][1], text)

    def test_unknown_path_gets_the_first_page(self):
        for url in ('http://espn.go.com/nothing/here.html', 'http://ESPN.go.com:80/', 'http://espn.go.com',
                    'http://espn.go.com?x=1'):
            text = self.text_of(url)
            self.assertIn('Demo, not from ESPN.com', text)
            self.assertIn('http://test.mobitex/clips/vii/espn', text)
        self.assertIn('Demo, not from MyPalm', self.text_of('http://www.palm.net/x'))
        self.assertIn('Demo, not from ABCNEWS.com', self.text_of('http://abcnews.go.com/x'))

    def test_links_and_forms_on_demo_pages_are_known(self):
        seen = set()
        for _, _, (url, post) in _requests():
            seen.update(re.findall(r'http://[^\0]+', self.text_of(url, post)))
        for url in sorted(seen):
            if clips_match.app_of(url) is None or url.count('/') == len('//' '/') or '%' in url:
                continue
            with self.subTest(url), self.assertLogs('elaine') as logged:
                self.assertNotIn(' ', url)
                fields = b'Service=PALM&DID=x&Ver=1.0' if url.endswith('ppttdisp.ctl') else None
                pages.url_result(url, fields)
                self.assertNotIn('first page', ' '.join(logged.output))

    def test_flight_search_sends_what_the_timetable_needs(self):
        tokens = self.text_of('http://dps1.travelocity.com/ppairavailrqst.ctl?Service=PALM&DID=x&Ver=1.0')
        for field in ('Service\0PALM\0', 'DID\0%deviceid\0', 'Ver\0001.0\0'):
            self.assertIn(field, tokens)

    def test_a_list_left_alone_is_no_choice(self):
        text = self.text_of('http://dps1.travelocity.com/ppfmdisp.ctl',
                            b'Service=PALM&DID=x&Ver=1.0&fltno=12&aln=**+Select+One+**&dt=Today')
        self.assertIn('Flight XX 12, Today', text)

    def test_any_byte_can_be_typed(self):
        url = 'http://harvest.weather.com/cgi-bin/3com/palm/palm_city_search.pl'
        self.assertIn('Orl\xe9ans', self.text_of(url, b'city_destination=Orl%E9ans&action=Go'))
        self.assertIn('Orl\xe9ans', self.text_of(url, b'city_destination=Orl\xe9ans&action=Go'))
        for value in range(1, 256):
            result = pages.url_result(url, b'action=Go&city_destination=x%%%02Xx' % value)
            self.assertIsInstance(result, pages.Page, value)

    def test_story(self):
        self.assertIn('Demo, not from wsj.com', self.text_of('http://public.wsj.com/demo/story/tech/1'))


class Catalogs(Case):
    def test_index_leads_to_every_link(self):
        index = _text(pages.url_result(pages.TEST).content)
        self.assertIn('http://test.mobitex/clips\0Original clippings', index)
        seen, waiting, found = set(), ['http://test.mobitex/clips'], ''
        while waiting:
            url = waiting.pop()
            seen.add(url)
            content = pages.url_result(url).content
            self.assertLess(len(content), PAGE_MAX)
            text = _text(content)
            found += text
            waiting += set(re.findall(r'http://test\.mobitex/clips[^\0]*', text)) - seen - set(waiting)
        for palm in clips_match.PALMS:
            for entries in clips_match.catalog(palm)[1].values():
                for entry in entries:
                    self.assertIn(clips.sample_url(entry) + '\0', found)

    def test_unknown_catalog_page(self):
        for path in ('clips/x', 'clips/vii/x', 'clips/vii/espn/x', 'clips/vii/espn/9999'):
            self.assertNotIsInstance(pages.url_result(pages.TEST + path), pages.Page)


class NotTouched(Case):
    """Requests that other parts of Elaine answer"""

    def test_other_requests(self):
        for url in ('http://mymail.palm.com/x/MobileReg', 'http://register.palm.com/MobileReg',
                    'http://samplereg.palm.com/cgi-bin/FetchPRC.cgi', 'http://%s/x' % mmgateway.HOST,
                    'http://www.palm.net/' + activation.DOWNLOAD_PATH, 'http://www.example.com/',
                    'http://notpalm.com/', 'http://test.mobitex/clip'):
            self.assertIsNone(clips_match.app_of(url), url)

    def test_paths_of_the_activation_are_only_palms(self):
        self.assertEqual(clips_match.app_of('http://espn.go.com/x/MobileReg'), 'ESPN')

    def test_request_for_the_own_format_stays_not_found(self):
        url = 'http://espn.go.com/palm/news/index.html'
        response = pages.native_response(url, None, ctp.CONV_NONE, False, 1, 0)
        self.assertEqual(response, pages.not_found(url).response)

    def test_other_requests_need_no_pillow(self):
        program = ('import sys; sys.modules["PIL"] = None\n'
                   'import elaine, clips_match, mmgateway, pages, web\n'
                   'web.page = lambda *_: b"web"\n'
                   'for url in ("http://%s/x" % mmgateway.HOST, "http://www.example.com/?a=1"):\n'
                   '    assert clips_match.logged_url(url) == url\n'
                   'assert pages.url_result("http://www.example.com/").content == b"web"\n')
        environment = dict(os.environ, ELAINE_EMULATE_PALM_CLIPS='1', ELAINE_WEB='1')
        subprocess.run([sys.executable, '-c', program], check=True, timeout=60, env=environment,
                       cwd=os.path.dirname(os.path.abspath(__file__)))

    def test_activation_comes_first(self):
        with mock.patch.object(activation, 'page', return_value=b'activation'):
            result = pages.url_result('http://www.palm.net/' + pages.ACTIVATION_PATH)
        self.assertEqual(result.content, b'activation')

    def test_option_off(self):
        clip = 'http://espn.go.com/palm/news/index.html'
        with mock.patch.object(settings, 'EMULATE_PALM_CLIPS', False):
            index = pages._index_page()
            self.assertNotIn('Original clippings', _text(index))
            for url in ('http://www.abcnews.go.com/palm/sections/us/index.html', 'http://mpcontent.palm.com/'):
                self.assertEqual(pages.url_result(url).content, index)
            self.assertNotIsInstance(pages.url_result('http://test.mobitex/clips'), pages.Page)
            self.assertEqual(clips_match.logged_url(clip + '?a=1'), clip + '?a=1')
            with mock.patch.object(web, 'page', return_value=b'web') as asked:
                self.assertEqual(pages.url_result(clip).content, b'web')
                asked.assert_called_once()


class Log(Case):
    def test_request_line_has_no_fields(self):
        url = 'http://air.go.com/PalmVII/abcnews/login.html?palmid=%s&username=%s&password=%s&login=Log+In'
        url %= (DEVICE, SECRET, SECRET)
        request = mock.Mock(url=mock.Mock(url=url), version=ctp.VERSION)
        with mock.patch.object(elaine.ctp, 'decode_request', return_value=request), \
                mock.patch.object(elaine, 'ctp_answer', return_value=b''), \
                mock.patch.object(settings, 'DEBUG', False), self.assertLogs('elaine') as logged:
            elaine.answer(0x01B001, b'')
        self.assertIn('url=http://air.go.com/PalmVII/abcnews/login.html', ' '.join(logged.output))
        self.assertNotIn(SECRET, ' '.join(logged.output))

    def test_other_urls_are_logged_whole(self):
        self.assertEqual(clips_match.logged_url('http://www.example.com/?a=1'), 'http://www.example.com/?a=1')


if __name__ == '__main__':
    unittest.main()
