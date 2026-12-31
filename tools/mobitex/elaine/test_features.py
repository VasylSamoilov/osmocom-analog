#!/usr/bin/env python3
"""Build the CML feature test page and check that it decodes completely
(with a CML decoder given in CMLDEC). Unit tests: python3 -m unittest test_features"""
import datetime
import os
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cml  # noqa: E402

BITMAP_HEADER = 16            # bytes of a version 1 BitmapType header
DEPTH_BYTE = 8                # pixelSize in the header
FLAGS_BYTE = 6                # the 16-bit flags in the header
MID_GREY = 128                # noise pictures: centre and black or white threshold (grey value)


def _styles(c):
    c.bold()
    c.text('bold')
    c.end()
    c.text(' ')
    c.italic()
    c.text('italic')
    c.end()
    c.text(' ')
    c.underline()
    c.text('under')
    c.end()
    c.br()
    c.textsize(5)
    c.text('Big')
    c.textsize(3)
    c.br()


def _list_and_link(c):
    c.ul()
    c.li()
    c.text('item one')
    c.li()
    c.text('item two')
    c.end()
    c.link(href='http://test.mobitex/a.html')
    c.text('a link')
    c.end()
    c.br()


def _table_and_form(c):
    c.table(border=1)
    c.tr()
    for cell in ('a', 'b'):
        c.td()
        c.text(cell)
        c.end()
    c.end()
    c.end()
    c.form('http://test.mobitex/form')
    c.input_text('q', 'hi')
    c.checkbox('c', 'on', 'check')
    c.submit('Go')
    c.end()


def features():
    c = cml.CML('Features')
    c.history('Feature test')
    c.heading(1)
    c.text('Heading one')
    c.end()
    _styles(c)
    _list_and_link(c)
    _table_and_form(c)
    return c.finish()


def _html_bitmap(directory, name, image):
    """The embedded bitmap of <img src=name> after image is saved there as a PNG file"""
    image.save(os.path.join(directory, name))
    parser = cml._HTML(directory)
    parser.feed('<img src="%s">' % name)
    (op,) = [op for op in parser.body if op[0] == 'image']
    return op[1]


class PictureDepth(unittest.TestCase):
    """The depth of an <img> picture follows its file"""

    def setUp(self):
        from PIL import Image, ImageDraw
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.mono = Image.new('1', (20, 10), 1)
        ImageDraw.Draw(self.mono).rectangle((2, 2, 9, 7), fill=0)
        self.black_white = Image.new('L', (20, 10), 255)
        ImageDraw.Draw(self.black_white).line((0, 0, 19, 9), fill=0)
        self.grey = Image.new('L', (8, 1))
        self.grey.putdata([255, 170, 85, 0, 250, 160, 90, 10])

    def bitmap(self, name, image):
        return _html_bitmap(self.directory.name, name, image)

    def test_mode_1_file_is_1_bit(self):
        self.assertEqual(self.bitmap('mono.png', self.mono)[DEPTH_BYTE], 1)

    def test_black_and_white_grey_file_is_1_bit(self):
        self.assertEqual(self.bitmap('bw.png', self.black_white)[DEPTH_BYTE], 1)
        self.assertEqual(self.bitmap('bw.gif', self.black_white.convert('P'))[DEPTH_BYTE], 1)

    def test_grey_file_is_2_bits_nearest_level(self):
        bitmap = self.bitmap('grey.png', self.grey)
        self.assertEqual(bitmap, cml.palm_bitmap(self.grey, depth=2, compress=None))
        row = cml.palm_bitmap(self.grey, depth=2, compress=False)[BITMAP_HEADER:]
        levels = [(row[x // 4] >> (6 - 2 * (x % 4))) & 3 for x in range(8)]
        self.assertEqual(levels, [0, 1, 2, 3, 0, 1, 2, 3])

    def test_colour_file_is_2_bits(self):
        from PIL import Image
        red = Image.new('RGB', (4, 4), (255, 0, 0))
        self.assertEqual(self.bitmap('red.png', red)[DEPTH_BYTE], 2)

    def test_transparent_pixels_are_white(self):
        from PIL import Image
        image = Image.new('RGBA', (16, 4), (0, 0, 0, 0))
        image.putpixel((0, 0), (0, 0, 0, 255))
        bitmap = cml.palm_bitmap(image, depth=None, compress=False)
        self.assertEqual(bitmap[DEPTH_BYTE], 1)
        self.assertEqual(bitmap[BITMAP_HEADER:BITMAP_HEADER + 2], b'\x80\x00')
        self.assertEqual(set(bitmap[BITMAP_HEADER + 2:]), {0})

    def test_wide_file_scaled_keeps_its_depth(self):
        from PIL import Image
        wide = Image.new('1', (306, 20), 1)
        bitmap = self.bitmap('wide.png', wide)
        self.assertEqual(int.from_bytes(bitmap[0:2], 'big'), cml.BITMAP_MAX_WIDTH)
        self.assertEqual(int.from_bytes(bitmap[2:4], 'big'), 10)
        self.assertEqual(bitmap[DEPTH_BYTE], 1)

    def test_smaller_form_chosen(self):
        from PIL import Image
        flat = Image.new('1', (64, 32), 1)
        self.assertTrue(int.from_bytes(self.bitmap('flat.png', flat)[FLAGS_BYTE:FLAGS_BYTE + 2], 'big')
                        & cml.BITMAP_COMPRESSED)
        noise = Image.effect_noise((32, 2), MID_GREY).point(lambda v: 0 if v < MID_GREY else 255).convert('1')
        raw = cml.palm_bitmap(noise, depth=1, compress=False)
        packed = cml.palm_bitmap(noise, depth=1, compress=True)
        self.assertEqual(len(self.bitmap('noise.png', noise)), min(len(raw), len(packed)))

    def test_default_depth_unchanged(self):
        self.assertEqual(cml.palm_bitmap(self.grey)[DEPTH_BYTE], 1)


class PageFiles(unittest.TestCase):
    """Where pages/<host>/<path> is looked for"""

    def setUp(self):
        import settings
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = self.directory.name
        old = settings.PAGES
        settings.PAGES = os.path.join(self.root, 'pages')
        self.addCleanup(setattr, settings, 'PAGES', old)
        for folder, name in (('pages', 'site/index.html'), ('pages', 'site/apps.html'),
                             ('pages', 'site/apps/weather.html'), ('pages', 'site/raw'),
                             ('pages', 'site/news/index.html'), ('', 'outside.html')):
            file = os.path.join(self.root, folder, name)
            os.makedirs(os.path.dirname(file), exist_ok=True)
            with open(file, 'w') as out:
                out.write('<title>%s</title>' % name)

    def found(self, path):
        import pages
        file = pages.page_file('site', path)
        return os.path.relpath(file, os.path.join(self.root, 'pages', 'site')) if file else None

    def test_lookup_order(self):
        self.assertEqual(self.found(''), 'index.html')
        self.assertEqual(self.found('apps'), 'apps.html')
        self.assertEqual(self.found('apps/weather'), 'apps/weather.html')
        self.assertEqual(self.found('apps/weather.html'), 'apps/weather.html')
        self.assertEqual(self.found('news'), 'news/index.html')
        self.assertEqual(self.found('news/'), 'news/index.html')
        self.assertEqual(self.found('raw'), 'raw')
        self.assertIsNone(self.found('missing'))

    def test_index_lists_hosts(self):
        import pages
        import settings
        os.makedirs(os.path.join(settings.PAGES, 'another.mobitex'))
        self.assertEqual(pages.page_hosts(), ['another.mobitex', 'site'])
        self.addCleanup(setattr, settings, 'WEB', settings.WEB)
        settings.WEB = False
        links = []
        original = pages._link
        pages._link = lambda page, href, text: links.append(href) or original(page, href, text)
        self.addCleanup(setattr, pages, '_link', original)
        pages._index_page()
        self.assertEqual(links[-2:], ['http://another.mobitex/', 'http://site/'])
        settings.PAGES = os.path.join(self.root, 'missing')
        self.assertEqual(pages.page_hosts(), [])

    def test_no_way_out(self):
        import pages
        self.assertIsNone(self.found('../outside.html'))
        self.assertIsNone(self.found('../../outside.html'))
        self.assertIsNone(pages.page_file('..', 'outside.html'))


def _ops(source, url='http://site.mobitex/dir/page.html'):
    parser = cml._HTML(None, url)
    parser.feed(source)
    parser.close()
    return parser.body


class HtmlConverter(unittest.TestCase):
    """The HTML subset to CML calls"""

    def test_white_space(self):
        self.assertEqual(_ops('<p>\n  one <b>two</b>\n three\n</p>\n<p>four</p>'),
                         [('para',), ('text', 'one '), ('bold',), ('text', 'two'), ('end',),
                          ('text', ' three'), ('para',), ('text', 'four')])
        self.assertEqual(_ops('<a href="x">x</a> after'),
                         [('link', 'http://site.mobitex/dir/x', None, None, None, False), ('text', 'x'),
                          ('end',), ('text', ' after')])
        self.assertEqual(_ops('<table>\n<tr>\n<td>a</td>\n</tr>\n</table>'),
                         [('table', None, None, None, None, None), ('tr', None, None),
                          ('td', False, None, None, None, None, None, None, False), ('text', 'a'),
                          ('end',), ('end',), ('end',)])
        self.assertEqual(_ops('<pre>a  b\nc</pre>'), [('mono',), ('text', 'a  b\nc'), ('end',)])
        self.assertEqual(_ops('<pre>\na\n</pre>'), [('mono',), ('text', 'a\n'), ('end',)])
        self.assertEqual(_ops('one <select name=s><option>a</select> two <img alt=x>'),
                         [('text', 'one '), ('select', 's', 0, False), ('option', 'a', None, False), ('end',),
                          ('text', ' two '), ('image', None, None, 'x', None, None, None, None, None)])

    def test_options_without_end_tags(self):
        self.assertEqual(_ops('<select name=s>\n<option>a\n<option selected value=2>b\n</select>'),
                         [('select', 's', 0, False), ('option', 'a', None, False), ('option', 'b', '2', True),
                          ('end',)])

    def test_font_restores(self):
        self.assertEqual(_ops('<body text=silver><font size=2 color="#808080">s</font>'
                              '<font size=+2>b</font>'),
                         [('color', 'textcolor', 192, 192, 192), ('textsize', 2),
                          ('color', 'textcolor', 128, 128, 128), ('text', 's'), ('textsize', 3),
                          ('color', 'textcolor', 192, 192, 192), ('textsize', 5), ('text', 'b'),
                          ('textsize', 3)])
        self.assertEqual(_ops('<small>s</small>'), [('textsize', 2), ('text', 's'), ('textsize', 3)])

    def test_head_and_body(self):
        self.assertEqual(_ops('<head><meta name="HistoryListText" content="Mine &date"></head>'
                              '<body bgcolor=silver>'),
                         [('history', 'Mine &date'), ('color', 'bgcolor', 192, 192, 192)])

    def test_attributes(self):
        self.assertEqual(_ops('<ul type=square><li type=circle>x</ul>'),
                         [('ul', cml.LIST_SQUARE), ('li', cml.LIST_CIRCLE, None), ('text', 'x'), ('end',)])
        self.assertEqual(_ops('<ol start=3><li value=7>x</ol>'),
                         [('ol', cml.LIST_NUMBERS, 3), ('li', None, 7), ('text', 'x'), ('end',)])
        self.assertEqual(_ops('<img src="http://e/p.gif" alt=P align=right hspace=2 vspace=3 border=1>'),
                         [('image', None, 'http://e/p.gif', 'P', None, 2, 1, 2, 3)])
        self.assertEqual(_ops('<table cellspacing=3 cellpadding=1><tr align=center valign=bottom>'
                              '<td rowspan=2 width=40 height=20 valign=top nowrap>x'),
                         [('table', None, None, None, 3, 1), ('tr', 'center', 'bottom'),
                          ('td', False, None, None, 40, 'top', 2, 20, True), ('text', 'x')])
        self.assertEqual(_ops('x<br clear=all>y'), [('text', 'x'), ('clear', 1), ('text', 'y')])
        self.assertEqual(_ops('<a href="#top" title="Up" button>^</a>'),
                         [('link', None, None, 'top', 'Up', True), ('text', '^'), ('end',)])

    def test_forms(self):
        self.assertEqual(_ops('<form><input type=datepicker name=d value="01/02/04">'
                              '<input type=timepicker name=t value="8:30 PM"></form>')[:3],
                         [('form', 'http://site.mobitex/dir/page.html', 0, False),
                          ('datepicker', 'd',
                           (datetime.date(2004, 1, 2) - datetime.date(1904, 1, 1)).days * 86400),
                          ('timepicker', 't', 20 * 3600 + 30 * 60)])
        self.assertEqual(_ops('<form action="/cgi" method=POST></form>')[0],
                         ('form', 'http://site.mobitex/cgi', 0, True))
        self.assertEqual(_ops('<a href="mailto:a@b">m</a><a href="palm:memo.appl">p</a>')[::3],
                         [('link', 'mailto:a@b', None, None, None, False),
                          ('link', 'palm:memo.appl', None, None, None, False)])


class HtmlTwins(unittest.TestCase):
    """pages/html.mobitex/ has an HTML twin for every Python page"""

    def test_every_page_has_a_twin(self):
        import contextlib
        import io

        import html_twins
        with contextlib.redirect_stdout(io.StringIO()):
            rows = html_twins.compare(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pages',
                                                   html_twins.TWIN_HOST))
        self.assertEqual([row[0] for row in rows if row[1] == 'no twin'], [])
        self.assertIn(('apps', 'identical', ''), rows)


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else 'features.cml'
    page = features()
    with open(out, 'wb') as f:
        f.write(page)
    print(len(page), 'bytes')
    decoder = os.environ.get('CMLDEC')
    if decoder:
        result = subprocess.run(['python3', decoder, out, '0'], capture_output=True, text=True, check=False)
        print(result.stdout)
