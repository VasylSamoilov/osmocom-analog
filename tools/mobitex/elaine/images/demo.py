#!/usr/bin/env python3
"""Draws the pictures of the sample site pages/demo.mobitex/ (images/demo.txt):
  demo.py [FOLDER]      (default: ../pages/demo.mobitex next to this script)
logo.png and arrow.png are black and white (Elaine sends them with 1 bit per pixel), shades.png and
sky.png have greys (2 bits per pixel, each grey to the nearest of the Palm's four). Needs Pillow."""
import os
import sys

from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
WHITE, LIGHT, DARK, BLACK = 255, 170, 85, 0     # the four grey levels of the Palm VII screen


def logo():
    """A radio mast with waves, 1 bit"""
    image = Image.new('1', (40, 24), 1)
    draw = ImageDraw.Draw(image)
    draw.line((20, 6, 13, 23), fill=0)
    draw.line((20, 6, 27, 23), fill=0)
    draw.line((15, 17, 25, 17), fill=0)
    draw.ellipse((18, 4, 22, 8), fill=0)
    for radius in (6, 10):
        draw.arc((20 - radius, 6 - radius, 20 + radius, 6 + radius), 300, 60, fill=0)
        draw.arc((20 - radius, 6 - radius, 20 + radius, 6 + radius), 120, 240, fill=0)
    return image


def arrow():
    """A right arrow, 1 bit"""
    image = Image.new('1', (16, 16), 1)
    draw = ImageDraw.Draw(image)
    draw.rectangle((1, 6, 9, 9), fill=0)
    draw.polygon(((9, 2), (15, 7), (15, 8), (9, 13)), fill=0)
    return image


def shades():
    """The four greys side by side in a black frame"""
    image = Image.new('L', (64, 20), WHITE)
    draw = ImageDraw.Draw(image)
    for index, level in enumerate((WHITE, LIGHT, DARK, BLACK)):
        draw.rectangle((index * 16, 0, index * 16 + 15, 19), fill=level)
    draw.rectangle((0, 0, 63, 19), outline=BLACK)
    return image


def sky():
    """A smooth grey gradient with a sun and a hill: every grey goes to the nearest level"""
    image = Image.new('L', (48, 40), WHITE)
    for y in range(40):
        ImageDraw.Draw(image).line((0, y, 47, y), fill=110 + y * 140 // 39)
    draw = ImageDraw.Draw(image)
    draw.ellipse((28, 4, 40, 16), fill=WHITE, outline=BLACK)
    draw.pieslice((-10, 26, 40, 60), 180, 360, fill=BLACK)
    return image


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', 'pages', 'demo.mobitex')
    os.makedirs(folder, exist_ok=True)
    for name, draw in (('logo', logo), ('arrow', arrow), ('shades', shades), ('sky', sky)):
        draw().save(os.path.join(folder, name + '.png'), optimize=True)


if __name__ == '__main__':
    main()
