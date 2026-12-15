#!/usr/bin/env python3
"""Build the CML feature test page and check that it decodes completely
(with a CML decoder given in CMLDEC)."""
import os, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cml import CML


def features():
    c = CML('Features')
    c.history('Feature test')
    c.heading(1); c.text('Heading one'); c.end()
    c.bold(); c.text('bold'); c.end(); c.text(' ')
    c.italic(); c.text('italic'); c.end(); c.text(' ')
    c.underline(); c.text('under'); c.end(); c.br()
    c.textsize(5); c.text('Big'); c.textsize(3); c.br()
    c.ul(); c.li(); c.text('item one'); c.li(); c.text('item two'); c.end()
    c.link(href='http://test.mobitex/a.html'); c.text('a link'); c.end(); c.br()
    c.table(border=1); c.tr(); c.td(); c.text('a'); c.end(); c.td(); c.text('b'); c.end(); c.end(); c.end()
    c.form('http://test.mobitex/form'); c.input_text('q', 'hi'); c.checkbox('c', 'on', 'check'); c.submit('Go'); c.end()
    return c.finish()


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else 'features.cml'
    b = features()
    open(out, 'wb').write(b)
    print(len(b), 'bytes')
    dec = os.environ.get('CMLDEC')
    if dec:
        print(subprocess.run(['python3', dec, out, '0'], capture_output=True, text=True).stdout)
