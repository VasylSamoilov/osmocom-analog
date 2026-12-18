#!/usr/bin/env python3
"""Build the CML feature test page and check that it decodes completely
(with a CML decoder given in CMLDEC)."""
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cml import CML  # noqa: E402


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
    c = CML('Features')
    c.history('Feature test')
    c.heading(1)
    c.text('Heading one')
    c.end()
    _styles(c)
    _list_and_link(c)
    _table_and_form(c)
    return c.finish()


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
