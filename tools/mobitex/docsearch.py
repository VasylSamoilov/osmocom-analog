#!/usr/bin/env python3
"""Search the official Mobitex documents (docs-txt/, pdftotext -layout output, one form feed per PDF page).

  docsearch.py [-C n] [-d doc] [-a] regex [regex ...]
    every hit as  doc  p.<pdf page>  L<line>: text   (with n lines of context)
    -a: lines matching ALL regexes within the same page (instead of any)
    -d: only documents whose file name contains this text
Case-insensitive. Each line is also searched in its shifted-font reading (catalog 01: headings and
some words are printed in a font whose characters are chr(ord(c) - 29); "127" there = NOT); such
hits are shown decoded, marked [shifted]. Line numbers are those of the .txt files (catalog 01-03
cite them as L1234).
MASC_Guide.txt and MOBITEX_MASC_Guide.txt are the same document; the second is skipped.
"""
import os
import re
import sys

# pdftotext -layout output of the official PDFs (not in this tree): MOBITEX_DOCS_TXT
DOCS = os.environ.get('MOBITEX_DOCS_TXT', 'docs-txt')
SKIP = {'MOBITEX_MASC_Guide.txt'}
SHIFT = 29                              # the shifted font's characters are this far below the letters
SHIFTED_FIRST, SHIFTED_LAST = 33, 93    # the codes the shifted font uses for printable characters
FIRST_PRINTABLE = 32


def unshift(t):
    u = ''.join(chr(ord(c) + SHIFT) if SHIFTED_FIRST <= ord(c) <= SHIFTED_LAST else c for c in t)
    return ''.join(' ' if ord(c) < FIRST_PRINTABLE else c for c in u)   # the font's space is a control code


def load(path):
    page, out = 1, []
    with open(path, errors='replace') as f:
        for n, line in enumerate(f, 1):
            page += line.count('\f')
            t = line.rstrip('\n').replace('\f', '')
            out.append((n, page, t, unshift(t)))
    return out


def options(args):
    """(context lines, document filter, all-mode, the regexes) from the command line"""
    ctx, doc, all_mode = 0, '', False
    while args and args[0].startswith('-'):
        o = args.pop(0)
        if o in ('-C', '-d') and not args:
            sys.exit(__doc__)
        if o == '-C':
            ctx = int(args.pop(0))
        elif o == '-d':
            doc = args.pop(0)
        elif o == '-a':
            all_mode = True
    if not args:
        sys.exit(__doc__)
    # a space in a query matches any (or no) whitespace: shifted-font headings have none
    return ctx, doc, all_mode, [re.compile(p.replace(' ', r'\s*'), re.I) for p in args]


def search_pages(name, lines, pats):
    """-a: the matching lines of each page that matches every regex"""
    pages = {}
    for n, p, t, u in lines:
        pages.setdefault(p, []).append((n, t, u))
    for p, ls in pages.items():
        if not all(any(r.search(t) or r.search(u) for _, t, u in ls) for r in pats):
            continue
        for n, t, u in ls:
            if any(r.search(t) for r in pats):
                print('%s  p.%d  L%d: %s' % (name[:-4], p, n, t.strip()))
            elif any(r.search(u) for r in pats):
                print('%s  p.%d  L%d: [shifted] %s' % (name[:-4], p, n, u.strip()))


def search_lines(name, lines, pats, ctx):
    """Every line that matches any regex, with ctx lines around it"""
    for i, (_, _, t, u) in enumerate(lines):
        hit = any(r.search(t) for r in pats)
        if not hit and not any(r.search(u) for r in pats):
            continue
        for j in range(max(0, i - ctx), min(len(lines), i + ctx + 1)):
            nn, pp, tt, uu = lines[j]
            shown = tt if (j != i or hit) else '[shifted] ' + uu
            print('%s  p.%d  L%d%s %s' % (name[:-4], pp, nn, ':' if j == i else '-', shown.strip()))
        if ctx:
            print('--')


def main():
    ctx, doc, all_mode, pats = options(sys.argv[1:])
    for name in sorted(os.listdir(DOCS)):
        if not name.endswith('.txt') or name in SKIP or doc.lower() not in name.lower():
            continue
        lines = load(os.path.join(DOCS, name))
        if all_mode:
            search_pages(name, lines, pats)
        else:
            search_lines(name, lines, pats, ctx)


if __name__ == '__main__':
    main()
