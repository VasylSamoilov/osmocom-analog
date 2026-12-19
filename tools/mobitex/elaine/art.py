"""Pictures of the sample applications (apps.py), drawn with Pillow in the four grey levels of the Palm VII
screen, and returned as Palm OS bitmaps. All of them are invented: no logos of real products.
Small pictures are drawn four times larger and scaled down, then every pixel goes to the nearest level."""
import functools
import math
import os

from PIL import Image, ImageDraw, ImageFont

import cml

WHITE, LIGHT, DARK, BLACK = 255, 170, 85, 0     # the four levels (cml.palm_bitmap depth 2)
LEVELS = (WHITE, LIGHT, DARK, BLACK)
OVERSAMPLE = 4
BANNER_WIDTH = 153
BANNER_HEIGHT = 20
BANNER_EDGE = 3                                   # rows of the light edge under the banner
ICON = 24
SMALL_ICON = 16
FONT_TITLE = 13                                   # banner title, pixels
PHOTO_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'images', 'lake.png')


def bitmap(image):
    """A 2-bit Palm bitmap, compressed when that is smaller"""
    return cml.palm_bitmap(image, depth=2, compress=None)


def _canvas(width, height, fill=WHITE):
    image = Image.new('L', (width, height), fill)
    return image, ImageDraw.Draw(image)


def _font(size):
    return ImageFont.load_default(size=size)


def _four(image):
    """Every pixel to the nearest of the four levels (anti-aliased edges)"""
    return image.point(lambda v: min(LEVELS, key=lambda level: abs(level - v)))


class Pen:
    """Draws on a canvas width x height pixels in coordinates from 0.0 to 1.0 across and down"""

    def __init__(self, draw, width, height=None):
        self.draw = draw
        self.s = width
        self.h = height or width

    def _xy(self, points):
        return [(x * self.s, y * self.h) for x, y in points]

    def box(self, x0, y0, x1, y1):
        return (x0 * self.s, y0 * self.h, x1 * self.s, y1 * self.h)

    def rect(self, box, fill=None, outline=None, width=1):
        self.draw.rectangle(self.box(*box), fill=fill, outline=outline, width=width)

    def oval(self, box, fill=None, outline=None, width=1):
        self.draw.ellipse(self.box(*box), fill=fill, outline=outline, width=width)

    def poly(self, points, fill=None, outline=None):
        self.draw.polygon(self._xy(points), fill=fill, outline=outline)

    def line(self, points, fill=BLACK, width=1):
        self.draw.line(self._xy(points), fill=fill, width=width)

    def cloud(self, x, y, w, fill=WHITE):
        """Three bumps on a flat base, from (x, y), w wide"""
        h = w / 2
        for box in ((x, y + h / 3, x + w / 2, y + h), (x + w / 4, y, x + w * 3 / 4, y + h * 3 / 4),
                    (x + w / 2, y + h / 4, x + w, y + h)):
            self.oval(box, fill=fill, outline=BLACK, width=2)
        self.rect((x + w / 4, y + h / 2, x + w * 3 / 4, y + h - 0.01), fill=fill)
        self.line(((x + w / 4, y + h), (x + w * 3 / 4, y + h)), width=2)

    def rays(self, cx, cy, inner, outer, fill=DARK, width=4):
        for k in range(8):
            a = k * math.pi / 4
            self.line(((cx + math.cos(a) * inner, cy + math.sin(a) * inner),
                       (cx + math.cos(a) * outer, cy + math.sin(a) * outer)), fill=fill, width=width)


def _drawn(size, paint, background=WHITE, height=None):
    """A size x size (or size x height) picture painted by paint(pen) at four times the size"""
    height = height or size
    image, draw = _canvas(size * OVERSAMPLE, height * OVERSAMPLE, background)
    paint(Pen(draw, size * OVERSAMPLE, height * OVERSAMPLE))
    return _four(image.resize((size, height), Image.LANCZOS))


# ---- weather ----
def _sky_sun(pen):
    pen.oval((0.27, 0.27, 0.73, 0.73), fill=LIGHT, outline=BLACK, width=3)
    pen.rays(0.5, 0.5, 0.33, 0.47)


def _sky_partly(pen):
    pen.oval((0.3, 0.05, 0.85, 0.6), fill=LIGHT, outline=BLACK, width=3)
    pen.cloud(0.02, 0.38, 0.8)


def _sky_cloud(pen):
    pen.cloud(0.05, 0.1, 0.9, LIGHT)


def _sky_rain(pen):
    pen.cloud(0.05, 0.1, 0.9, DARK)
    for x in (0.3, 0.5, 0.7):
        pen.line(((x, 0.65), (x - 0.08, 0.92)), width=4)


def _sky_snow(pen):
    pen.cloud(0.05, 0.1, 0.9, LIGHT)
    for x, y in ((0.3, 0.75), (0.55, 0.85), (0.75, 0.72)):
        pen.oval((x - 0.06, y - 0.06, x + 0.06, y + 0.06), fill=BLACK)


def _sky_storm(pen):
    pen.cloud(0.05, 0.1, 0.9, DARK)
    pen.poly(((0.55, 0.55), (0.38, 0.78), (0.5, 0.78), (0.4, 0.98), (0.65, 0.7), (0.52, 0.7), (0.62, 0.55)),
             fill=BLACK)


SKY = {'sun': _sky_sun, 'partly': _sky_partly, 'cloud': _sky_cloud, 'rain': _sky_rain, 'snow': _sky_snow,
       'storm': _sky_storm}


# ---- the applications ----
def _weather(pen):
    pen.oval((0.35, 0.05, 0.9, 0.6), fill=LIGHT, outline=BLACK, width=3)
    pen.cloud(0.05, 0.4, 0.75)


def _news(pen):
    pen.rect((0.12, 0.1, 0.88, 0.9), fill=WHITE, outline=BLACK, width=3)
    pen.rect((0.2, 0.18, 0.8, 0.32), fill=BLACK)
    pen.rect((0.2, 0.4, 0.45, 0.62), fill=DARK)
    for y in (0.42, 0.52, 0.62):
        pen.line(((0.52, y), (0.8, y)), fill=DARK, width=3)
    for y in (0.72, 0.8):
        pen.line(((0.2, y), (0.8, y)), fill=DARK, width=3)


def _stocks(pen):
    points = ((0.05, 0.75), (0.3, 0.5), (0.5, 0.6), (0.75, 0.25), (0.95, 0.15))
    pen.poly((*points, (0.95, 0.85), (0.05, 0.85)), fill=LIGHT)
    pen.line(points, width=5)
    pen.line(((0.05, 0.05), (0.05, 0.85), (0.95, 0.85)), width=3)


def _sports(pen):
    pen.oval((0.1, 0.1, 0.9, 0.9), fill=WHITE, outline=BLACK, width=3)
    pen.draw.regular_polygon((pen.s * 0.5, pen.s * 0.5, pen.s * 0.16), 5, fill=BLACK)
    for k in range(5):
        a = -math.pi / 2 + k * 2 * math.pi / 5
        centre = (pen.s * (0.5 + math.cos(a) * 0.36), pen.s * (0.5 + math.sin(a) * 0.36), pen.s * 0.09)
        pen.draw.regular_polygon(centre, 5, fill=DARK)


def _travel(pen):
    pen.oval((0.05, 0.6, 0.95, 0.95), fill=LIGHT)
    pen.poly(((0.08, 0.5), (0.9, 0.2), (0.95, 0.28), (0.2, 0.6)), fill=BLACK)
    pen.poly(((0.4, 0.42), (0.55, 0.12), (0.65, 0.15), (0.58, 0.38)), fill=DARK)
    pen.poly(((0.45, 0.48), (0.62, 0.75), (0.7, 0.72), (0.6, 0.42)), fill=DARK)


def _maps(pen):
    pen.rect((0, 0, 1, 1), fill=LIGHT)
    pen.line(((0, 0.7), (1, 0.3)), fill=WHITE, width=6)
    pen.line(((0.3, 0), (0.45, 1)), fill=WHITE, width=5)
    pen.oval((0.45, 0.08, 0.85, 0.48), fill=BLACK)
    pen.poly(((0.48, 0.36), (0.82, 0.36), (0.65, 0.75)), fill=BLACK)
    pen.oval((0.58, 0.18, 0.72, 0.32), fill=WHITE)


def _search(pen):
    pen.oval((0.1, 0.1, 0.62, 0.62), fill=LIGHT, outline=BLACK, width=5)
    pen.line(((0.55, 0.55), (0.9, 0.9)), width=9)


def _reference(pen):
    pen.poly(((0.1, 0.2), (0.5, 0.3), (0.5, 0.92), (0.1, 0.82)), fill=WHITE, outline=BLACK)
    pen.poly(((0.9, 0.2), (0.5, 0.3), (0.5, 0.92), (0.9, 0.82)), fill=LIGHT, outline=BLACK)
    pen.line(((0.5, 0.3), (0.5, 0.92)), width=3)
    for y in (0.42, 0.55, 0.68):
        pen.line(((0.17, y), (0.42, y + 0.06)), fill=DARK, width=2)


def _shop(pen):
    pen.rect((0.15, 0.35, 0.85, 0.92), fill=DARK, outline=BLACK, width=3)
    pen.draw.arc(pen.box(0.3, 0.1, 0.7, 0.55), 180, 360, fill=BLACK, width=4)
    pen.rect((0.15, 0.35, 0.85, 0.45), fill=LIGHT)


def _bank(pen):
    pen.poly(((0.05, 0.32), (0.5, 0.06), (0.95, 0.32)), fill=DARK, outline=BLACK)
    for x in (0.18, 0.4, 0.6, 0.82):
        pen.rect((x - 0.05, 0.38, x + 0.05, 0.8), fill=LIGHT, outline=BLACK)
    pen.rect((0.05, 0.82, 0.95, 0.94), fill=BLACK)


def _photo(pen):
    pen.rect((0, 0, 1, 1), fill=LIGHT)
    pen.oval((0.65, 0.1, 0.85, 0.3), fill=WHITE)
    pen.poly(((0, 1), (0.35, 0.35), (0.6, 0.65), (0.75, 0.5), (1, 1)), fill=DARK)
    pen.poly(((0.28, 0.43), (0.35, 0.35), (0.42, 0.43)), fill=WHITE)
    pen.rect((0, 0.85, 1, 1), fill=BLACK)


def _styles(pen):
    pen.draw.text((pen.s * 0.1, pen.s * 0.02), 'A', font=_font(int(pen.s * 0.7)), fill=BLACK)
    pen.draw.text((pen.s * 0.58, pen.s * 0.38), 'a', font=_font(int(pen.s * 0.5)), fill=DARK)
    pen.line(((0.08, 0.9), (0.92, 0.9)), fill=LIGHT, width=5)


APP_PICTURES = {'weather': _weather, 'news': _news, 'stocks': _stocks, 'sports': _sports, 'travel': _travel,
                'maps': _maps, 'search': _search, 'reference': _reference, 'shop': _shop, 'bank': _bank,
                'photo': _photo, 'styles': _styles}


@functools.lru_cache(maxsize=None)
def app_icon(name, size=ICON):
    """The picture of an application (apps.APP_LIST), size x size"""
    return bitmap(_drawn(size, APP_PICTURES[name]))


@functools.lru_cache(maxsize=None)
def banner(title, name):
    """The head of an application's pages: its picture on a white disc and its title, white on dark grey,
    over a light grey edge"""
    image, draw = _canvas(BANNER_WIDTH, BANNER_HEIGHT)
    draw.rectangle((0, 0, BANNER_WIDTH - 1, BANNER_HEIGHT - BANNER_EDGE - 1), fill=DARK)
    draw.rectangle((0, BANNER_HEIGHT - BANNER_EDGE, BANNER_WIDTH - 1, BANNER_HEIGHT - 2), fill=LIGHT)

    def disc(pen):
        pen.oval((0, 0, 0.99, 0.99), fill=WHITE)
        APP_PICTURES[name](pen)

    side = SMALL_ICON * OVERSAMPLE
    picture, draw_picture = _canvas(side, side, DARK)
    disc(Pen(draw_picture, side))
    mask = Image.new('L', picture.size, 0)
    ImageDraw.Draw(mask).ellipse((0, 0, side - 1, side - 1), fill=WHITE)
    tile = Image.new('L', picture.size, DARK)
    tile.paste(picture, (0, 0), mask)
    image.paste(_four(tile.resize((SMALL_ICON, SMALL_ICON), Image.LANCZOS)), (1, 0))
    draw.text((SMALL_ICON + 5, 0), title, font=_font(FONT_TITLE), fill=WHITE)
    return bitmap(_four(image))


@functools.lru_cache(maxsize=None)
def weather(kind, size=SMALL_ICON):
    """A weather picture: sun, partly, cloud, rain, snow, storm"""
    return bitmap(_drawn(size, SKY[kind]))


def chart(values, width=150, height=48):
    """A price chart: dotted grid, the area under the line light grey, the line black, the last value
    marked"""
    image, draw = _canvas(width, height)
    low, high = min(values), max(values)
    span = (high - low) or 1
    for k in range(1, 4):
        for x in range(0, width, 4):
            draw.point((x, height * k // 4), fill=DARK)
    points = [(i * (width - 1) / (len(values) - 1), (height - 4) - (v - low) / span * (height - 8))
              for i, v in enumerate(values)]
    draw.polygon([*points, (width - 1, height - 1), (0, height - 1)], fill=LIGHT)
    draw.line(points, fill=BLACK, width=1)
    x, y = points[-1]
    draw.ellipse((x - 2, y - 2, x + 2, y + 2), fill=BLACK)
    draw.rectangle((0, 0, width - 1, height - 1), outline=BLACK)
    return bitmap(image)


@functools.lru_cache(maxsize=None)
def city_map(width=150, height=96):
    """A street map in pixels: blocks, a park, the river, main roads, the route and its two ends"""
    image, draw = _canvas(width, height, LIGHT)
    draw.polygon([(0, 70), (40, 62), (80, 72), (120, 60), (width, 66), (width, 80), (120, 74), (80, 86),
                  (40, 76), (0, 84)], fill=DARK)
    draw.rectangle((96, 8, 140, 40), fill=WHITE)
    for x in range(100, 138, 9):
        for y in range(12, 38, 9):
            draw.ellipse((x, y, x + 5, y + 5), fill=DARK)
    for x in range(10, width, 28):
        draw.line((x, 0, x, height), fill=WHITE, width=2)
    for y in (18, 46, 92):
        draw.line((0, y, width, y), fill=WHITE, width=2)
    draw.line((0, 34, width, 28), fill=WHITE, width=4)
    draw.line((66, 0, 70, height), fill=WHITE, width=4)
    draw.line((14, 92, 14, 46, 68, 46, 68, 30, 122, 30), fill=BLACK, width=3)
    draw.ellipse((9, 87, 19, 97), fill=BLACK)
    draw.ellipse((11, 89, 17, 95), fill=WHITE)
    draw.polygon([(116, 18), (128, 18), (122, 30)], fill=BLACK)
    draw.rectangle((0, 0, width - 1, height - 1), outline=BLACK)
    return bitmap(image)


def _harbour(pen):
    pen.rect((0, 0, 1, 1), fill=LIGHT)
    pen.oval((0.67, 0.07, 0.85, 0.33), fill=WHITE)
    pen.rect((0, 0.62, 1, 1), fill=DARK)
    for y in (0.69, 0.78, 0.87, 0.96):
        pen.line(((0, y), (1, y + 0.03)), fill=LIGHT, width=2)
    pen.poly(((0.13, 0.65), (0.58, 0.65), (0.51, 0.79), (0.2, 0.79)), fill=BLACK)
    pen.poly(((0.35, 0.62), (0.35, 0.19), (0.55, 0.62)), fill=WHITE, outline=BLACK)
    pen.line(((0.35, 0.19), (0.35, 0.65)), width=4)
    pen.rect((0.82, 0.31, 0.91, 0.65), fill=WHITE, outline=BLACK, width=3)
    pen.rect((0.82, 0.41, 0.91, 0.47), fill=BLACK)
    pen.poly(((0.8, 0.31), (0.87, 0.2), (0.93, 0.31)), fill=BLACK)


@functools.lru_cache(maxsize=None)
def harbour(width=56, height=40):
    """The news picture: a harbour with a boat and a lighthouse"""
    return bitmap(_drawn(width, _harbour, height=height))


def _kettle(pen):
    pen.oval((0.12, 0.86, 0.88, 0.98), fill=LIGHT)
    pen.poly(((0.22, 0.92), (0.3, 0.32), (0.7, 0.32), (0.78, 0.92)), fill=DARK, outline=BLACK)
    pen.poly(((0.3, 0.92), (0.36, 0.36), (0.44, 0.36), (0.4, 0.92)), fill=LIGHT)
    pen.draw.arc(pen.box(0.62, 0.38, 0.95, 0.8), 270, 90, fill=BLACK, width=10)
    pen.poly(((0.25, 0.5), (0.04, 0.3), (0.08, 0.26), (0.27, 0.4)), fill=BLACK)
    pen.rect((0.28, 0.26, 0.72, 0.33), fill=BLACK)
    pen.oval((0.44, 0.18, 0.56, 0.28), fill=BLACK)


@functools.lru_cache(maxsize=None)
def kettle(size=48):
    """The shop's product picture, shaded in grey"""
    return bitmap(_drawn(size, _kettle))


@functools.lru_cache(maxsize=None)
def stars(rating, count=5, size=9):
    """A rating: rating stars black, the rest light grey"""
    s = size * OVERSAMPLE
    image, draw = _canvas(s * count, s)
    for k in range(count):
        cx, cy, r = k * s + s / 2, s / 2 + 2, s / 2 - 2
        points = []
        for j in range(10):
            a = -math.pi / 2 + j * math.pi / 5
            radius = r if j % 2 == 0 else r * 0.45
            points.append((cx + math.cos(a) * radius, cy + math.sin(a) * radius))
        draw.polygon(points, fill=BLACK if k < rating else LIGHT)
    return bitmap(_four(image.resize((size * count, size), Image.LANCZOS)))


@functools.lru_cache(maxsize=None)
def photo():
    """The full-screen photograph (images/lake.png, already in the four levels)"""
    return bitmap(Image.open(PHOTO_FILE))
