#!/bin/bash
# mbx-ocr.sh PNG...: reads the output field of the MbxTest Palm application in full-screen screenshots
# (full-*.png of check.sh and act.sh) by text recognition, and prints its lines.

# The field is at Palm screen 2,86 (148 x 72); on the X display a little more than that: width x height
# + left + top, in pixels.
OUTPUT_FIELD=450x220+163+376
SCALE=200%
BLACK_LEVEL=60%		# grey levels below this become black, the rest white
SINGLE_BLOCK=6		# text recognition page mode: one uniform block of text

for shot in "$@"; do
	convert "$shot" -crop "$OUTPUT_FIELD" +repage -colorspace Gray -resize "$SCALE" -threshold "$BLACK_LEVEL" png:- \
		2> /dev/null | tesseract stdin stdout --psm "$SINGLE_BLOCK" 2> /dev/null
done
