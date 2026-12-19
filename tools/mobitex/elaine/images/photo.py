#!/usr/bin/env python3
"""Turns a photograph into the four grey levels of the Palm VII screen (grey values 255, 170, 85, 0), the
way lake.png was made (lake.txt):
  photo.py SOURCE OUT.png [--left PIXELS] [--gamma G] [--equalize E] [--sharpen PERCENT] [--ordered]
The picture is cut to the viewer's content area (153 x 144 pixels) from the left offset, stretched to
full contrast, partly equalized, sharpened, and dithered by error diffusion (Floyd-Steinberg) or, with
--ordered, by a 4 x 4 ordered matrix. Needs Pillow and NumPy."""
import argparse

import numpy as np
from PIL import Image, ImageFilter, ImageOps

WIDTH = 153                     # the widest picture the screen shows whole
HEIGHT = 144                    # the content area's height below the title bar
TOP = 3                         # darkest of the four levels, 0 = white
BAYER = np.array([[0, 8, 2, 10], [12, 4, 14, 6], [3, 11, 1, 9], [15, 7, 13, 5]]) / 16.0 - 0.5 + 1 / 32
CUTOFF = 1                      # per cent of the darkest and lightest pixels clipped by the contrast stretch


def prepared(source, left, gamma, equalize, sharpen):
    """The picture cut and scaled to the content area, brightness 0.0 (black) to 1.0 (white)"""
    image = Image.open(source).convert('L')
    width = image.size[1] * WIDTH // HEIGHT
    image = image.crop((left, 0, left + width, image.size[1])).resize((WIDTH, HEIGHT), Image.LANCZOS)
    image = ImageOps.autocontrast(image, cutoff=CUTOFF)
    image = Image.blend(image, ImageOps.equalize(image), equalize)
    image = image.filter(ImageFilter.UnsharpMask(radius=1.5, percent=sharpen, threshold=2))
    return (np.asarray(image, dtype=float) / 255.0) ** gamma


def diffused(bright):
    """Levels 0 (black) to 3 (white) by Floyd-Steinberg error diffusion"""
    bright = bright.copy()
    out = np.zeros(bright.shape, int)
    height, width = bright.shape
    for y in range(height):
        for x in range(width):
            level = min(TOP, max(0, round(bright[y, x] * TOP)))
            out[y, x] = level
            error = bright[y, x] - level / TOP
            if x + 1 < width:
                bright[y, x + 1] += error * 7 / 16
            if y + 1 < height:
                if x > 0:
                    bright[y + 1, x - 1] += error * 3 / 16
                bright[y + 1, x] += error * 5 / 16
                if x + 1 < width:
                    bright[y + 1, x + 1] += error / 16
    return out


def ordered(bright):
    """Levels 0 (black) to 3 (white) by a 4 x 4 ordered matrix"""
    height, width = bright.shape
    threshold = np.tile(BAYER, (height // 4 + 1, width // 4 + 1))[:height, :width]
    return np.clip(np.floor(bright * TOP + 0.5 + threshold), 0, TOP).astype(int)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    parser.add_argument('source')
    parser.add_argument('out')
    parser.add_argument('--left', type=int, default=0, help='left edge of the cut, source pixels')
    parser.add_argument('--gamma', type=float, default=1.0, help='below 1 lightens the mid greys')
    parser.add_argument('--equalize', type=float, default=0.0, help='0 to 1: share of histogram equalization')
    parser.add_argument('--sharpen', type=int, default=0, help='unsharp mask strength, per cent')
    parser.add_argument('--ordered', action='store_true', help='ordered dithering instead of error diffusion')
    args = parser.parse_args()
    bright = prepared(args.source, args.left, args.gamma, args.equalize, args.sharpen)
    levels = ordered(bright) if args.ordered else diffused(bright)
    Image.fromarray((levels * 255 // TOP).astype('uint8')).save(args.out, optimize=True)


if __name__ == '__main__':
    main()
