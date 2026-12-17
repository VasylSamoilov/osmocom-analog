#!/bin/bash
# mbx-ocr.sh PNG...: reads the output field of the MbxTest Palm application in full-screen screenshots
# (full-*.png of check.sh and act.sh, the shots of mbx.sh) by text recognition, and prints its lines.

# The field is at Palm screen 2,86 (148 x 72); on the X display a little more than that: width x height
# + left + top, in pixels.
OUTPUT_FIELD=450x220+163+376
BLUR=0x1.5		# softens the enlarged screen pixels; the Palm font's digits are then read right
SCALE=200%
BLACK_LEVEL=55%		# grey levels below this become black, the rest white
BORDER_PX=20		# white margin around the text
SINGLE_BLOCK=6		# text recognition page mode: one uniform block of text

for shot in "$@"; do
	convert "$shot" -crop "$OUTPUT_FIELD" +repage -colorspace Gray -blur "$BLUR" -resize "$SCALE" \
		-threshold "$BLACK_LEVEL" -bordercolor white -border "$BORDER_PX" png:- 2> /dev/null \
		| tesseract stdin stdout --psm "$SINGLE_BLOCK" 2> /dev/null
done
