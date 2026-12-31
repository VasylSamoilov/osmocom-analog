#!/usr/bin/env python3
"""Fill Elaine's inbox (spool/inbox/<MAN>/) with test mails for the emulated Palm VIIx's iMessenger.

usage: mkmail.py -m MAN case ...       ('all': every case; without arguments: list them)

A mail with a text of your own: mbxmail.py send. Each file is 'From: ...\\nSubject: ...\\n\\nbody' (UTF-8).
Elaine delivers the inbox in file name order at the next Check & Send: at most 50 messages and
5000 bytes of CML text per reply, then flags bit 0 ("more waiting"). What each case should do,
by the format rules in docs/mobitex/10-ctp.md section 9, is in CASES below and printed when it is made.
All cases checked on the emulated Palm VIIx (2026-12-15): every one shows as expected.
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SPOOL = os.environ.get('ELAINE_SPOOL', os.path.join(HERE, 'spool'))
LINE_MAX = 60                 # characters of a generated body line

WORDS = ('the quick brown fox jumps over the lazy dog while the base station sends '
         'another block to the palm and waits for its ack ').split()


def text_of(n):
    """About n characters of lower-case words in lines of up to 60 characters (LF)."""
    out, line = [], ''
    i = 0
    while sum(map(len, out)) + len(out) + len(line) < n:
        w = WORDS[i % len(WORDS)]
        i += 1
        if len(line) + 1 + len(w) > LINE_MAX:
            out.append(line)
            line = w
        else:
            line = (line + ' ' + w).strip()
    out.append(line)
    return '\n'.join(out)[:n]


def mail(subject, body, sender='test@mobitex.local'):
    return 'From: %s\nSubject: %s\n\n%s\n' % (sender, subject, body)


# name: (explanation, [(file name, content)])
CASES = {
    'empty': (
        'Empty body. Elaine sends the body field as one space (mailstore.read_mail), so the NewMsg '
        'record still has f, s and b fields and dataLen > 0 (with dataLen 0 iMessenger fails with '
        '"Invalid Params", 10-ctp 9.2). Expect: the message with From and Subj and an empty body.',
        [('empty', mail('empty body', ''))]),
    'oneline': (
        'One line. The plain case: one NewMsg record, total = characters of f+s+b, cursor 0 '
        '(complete). Expect: the line as the body.',
        [('oneline', mail('one line', 'Hello from the Mobitex base.'))]),
    'long': (
        'Body of about 6000 characters. The length of a value is 16 bits, so it fits, and '
        'the reply is one CTP response split into RMP datagrams of 512 bytes. Lower-case text codes '
        'to about 5 bits a character, so ~3800 bytes of CML text: under the 5000 bytes Elaine puts '
        'in one reply. iMessenger has a text for a 5000-character truncation done by the server [inf], and '
        'Get More asks for at most 6000 characters, so 6000 characters is past what Palm.Net would '
        'have sent whole. Elaine sends it whole with cursor 0 (complete). Expect: the whole body, '
        'no "more" marker. Seen: all 6000 characters, then <Message Complete>.',
        [('long', mail('about 6000 characters', text_of(6000)))]),
    'longline': (
        'A 400-character line without spaces. Nothing in the format limits a line; CR cannot '
        'occur in a value (it ends the field), LF is the line break. Expect: the field wraps it '
        'by characters across many screen lines.',
        [('longline', mail('long line without spaces',
                           ''.join('abcdefghijklmnopqrstuvwxyz0123456789'[i % 36] for i in range(400))))]),
    'lines': (
        'Many short lines (100 lines "line NN"). Each line break is LF 0x0A in the value (a CR '
        'would end the field); LF is not a 5-bit code, so it goes as an 8-bit character (code 2). '
        'Expect: 100 separate lines.',
        [('lines', mail('many short lines', '\n'.join('line %02d' % i for i in range(1, 101))))]),
    'latin1': (
        'Latin-1 accented characters. Values are Palm Latin-1 bytes [inf]; Elaine encodes them to '
        'Latin-1 and the CML text carries them as 8-bit characters (code 2, or a 0x70 run for 4 '
        'and more in a row). Expect: the accents as typed, '
        'in Subject and body.',
        [('latin1', mail('Grüße à la française',
                         'café crème brûlée, naïve señor, Ångström, '
                         'æøå ÆØÅ, ½ ¼ © ® ° £ '
                         '«»\nÀÉÎÕÜ àéîõü ÿß'))]),
    'subject': (
        'Subject of 200 characters. The format has no subject limit; notes bit 2 would say the '
        'server truncated it (shown with an ellipsis), and Elaine sends notes 0. '
        'Expect: the list shows the start of it, the message view all 200 characters, unless '
        'iMessenger cuts the field itself.',
        [('subject', mail(('S' + ''.join('%03d ' % i for i in range(4, 1000, 4)))[:200],
                          'subject of 200 characters'))]),
    'ten': (
        '10 mails at once: one reply with count 10 and 10 NewMsg records (count must equal the '
        'records sent, or iMessenger reports "Received %d ... although %d messages were sent"). '
        'Expect: ten in the Inbox, each with its own message id.',
        [('ten-%02d' % i, mail('ten %02d of 10' % i, 'mail %d of 10' % i)) for i in range(1, 11)]),
    'sixty': (
        '60 mails at once. Elaine puts at most 50 in a reply (the Palm takes at most 50 per check) '
        'and sets flags bit 0 (more waiting). Expect: 50 messages, then the text "...more messages '
        'that will be retrieved at the next Check & Send"; iMessenger sets resume, and '
        'the next Check & Send echoes the last message id (10-ctp 9.3) and gets the other 10. Seen: '
        '"50 Messages have been retrieved. This is the maximum amount able to be received at one '
        'time. You have more messages that will be retrieved at the next Check & Send."; its Check & '
        'Send asked with the last id and got 51-60.',
        [('sixty-%02d' % i, mail('sixty %02d of 60' % i, 'mail %d of 60' % i)) for i in range(1, 61)]),
}


def main():
    args = sys.argv[1:]
    if not args:
        print(__doc__)
        for k, (why, files) in CASES.items():
            print('%-8s %2d file(s)  %s' % (k, len(files), why.split('.')[0]))
        return
    if args[0] != '-m' or not args[2:] or not re.fullmatch('[0-9A-Fa-f]{6}', args[1]):
        sys.exit('usage: mkmail.py -m MAN case ...')
    man, args = args[1].upper(), args[2:]
    if args == ['all']:
        args = list(CASES)
    inbox = os.path.join(SPOOL, 'inbox', man)
    os.makedirs(inbox, exist_ok=True)
    for k in args:
        why, files = CASES[k]
        for name, content in files:
            path = os.path.join(inbox, '%s-%s.txt' % (list(CASES).index(k), name))
            with open(path, 'w', encoding='utf-8') as f:
                f.write(content)
        print('%s: %d file(s) in %s\n  %s\n' % (k, len(files), inbox, why))


if __name__ == '__main__':
    main()
