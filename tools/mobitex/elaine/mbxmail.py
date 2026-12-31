#!/usr/bin/env python3
"""Mail for the Palms on our Mobitex network: send a mail, see what became of it. Works on Elaine's spool
(ELAINE_SPOOL, ELAINE_DOMAIN and ELAINE_MAIL_ACCOUNTS as for elaine.py); only 'announce' needs Elaine
running."""
import argparse
import os
import sys
import time

import internet
import mailfetch
import mailfile
import mailstore
import mmgateway
import settings

LATE_S = 120                  # the Palm fetches a mail about 45 s after a single notice
ANNOUNCE_WAIT_S = 6.0         # Elaine looks for requests every 2 s
ANNOUNCE_STEP_S = 0.2
MINUTE_S = 60


def clock(seconds):
    """A time as HH:MM, with the date when it is not today's"""
    then = time.localtime(seconds)
    today = time.strftime('%Y-%m-%d') == time.strftime('%Y-%m-%d', then)
    return time.strftime('%H:%M' if today else '%Y-%m-%d %H:%M', then)


def duration(seconds):
    return '%d s' % seconds if seconds < LATE_S else '%d min' % (seconds // MINUTE_S)


def not_fetched(entry):
    return 'announced' in entry and 'fetched' not in entry and 'confirmed' not in entry


def late(mails, uid):
    """Whether a mail was fetched late after a notice that was the only one at that time: the Palm fetches the
    mails of several notices one after the other"""
    announced, fetched = mails[uid]['announced'], mails[uid]['fetched']
    others = [e['announced'] for i, e in mails.items() if i != uid and 'announced' in e]
    return fetched - announced > LATE_S and not any(announced - LATE_S <= x <= fetched for x in others)


def mail_state(mails, uid):
    """What happened to one mail, for example 'announced 10:13, fetched 10:14 (45 s)'"""
    entry, words = mails[uid], []
    if 'announced' in entry:
        words.append('announced ' + clock(entry['announced']))
    if 'fetched' in entry:
        text = 'fetched ' + clock(entry['fetched'])
        if 'announced' in entry:
            text += ' (%s)' % duration(entry['fetched'] - entry['announced'])
            text += ', late' if late(mails, uid) else ''
        words.append(text)
    elif 'confirmed' in entry:
        words.append('on the Palm ' + clock(entry['confirmed']))
    else:
        words.append('not fetched')
    return ', '.join(words)


def status():
    palms = sorted(mailstore.palms())
    if not palms:
        print('No Palm is known yet: none was activated here or has asked for mail.')
        return
    states = {man: mmgateway.load(man)['mails'] for man in palms}
    names = {man: mailstore.user_name(man) if mailstore.account_of(man) else '-' for man in palms}
    row = '%%-6s  %%-%ds  %%-12s  %%-16s  %%-7s  %%s' % max(4, *map(len, names.values()))
    print(row % ('MAN', 'User', 'Mail program', 'Last request', 'Waiting', 'Not fetched'))
    multimail = mmgateway.units()
    for man in palms:
        last = mailstore.last_request(man)
        program = last.get('program') or ('MultiMail' if man in multimail else '-')
        print(row % ('%06X' % man, names[man], program, clock(last['time']) if last else '-',
                     len(os.listdir(mailstore.inbox(man))), sum(map(not_fetched, states[man].values()))))
    lines = ['%06X id %-3d %s' % (man, uid, mail_state(states[man], uid))
             for man in palms for uid in sorted(states[man])]
    for more in (lines, internet_state(palms)):
        if more:
            print('\n' + '\n'.join(more))


def internet_state(palms):
    """Lines on the last look at each Internet account and on the mails that wait to be sent"""
    lines = []
    for man in palms:
        look = mailfetch.last_look(man)
        if look:
            lines.append('%06X Internet mail: last look %s, %s'
                         % (man, clock(look['time']), look['error'] or 'ok'))
    for _, data in internet.waiting():
        state = 'is being sent'
        if data['error']:
            state = 'not sent yet, next try %s: %s' % (clock(data['next']), data['error'])
        lines.append('%06X to %s: %s' % (data['man'], ', '.join(data['recipients'] or data['failed']), state))
    return lines


def smtp_check(man):
    """Logs in to the server a Palm sends with; the outcome in words"""
    try:
        account = internet.smtp_account(man)
        if account is None:
            return 'none'
        with internet.smtp_connection(account[0]):
            return 'ok, as ' + account[1]
    except (OSError, ValueError, internet.ConfigError) as error:
        return 'failed: %s' % error


def check(arguments):
    """Tries the Internet accounts: a login to send, a look for new mail"""
    if not settings.MAIL_ACCOUNTS:
        sys.exit('ELAINE_MAIL_ACCOUNTS is not set.')
    bad = False
    for man in [target(arguments.user)] if arguments.user else sorted(mailstore.palms()):
        sending = smtp_check(man)
        taken, error = mailfetch.try_fetch(man)
        fetching = 'none' if error is None else 'failed: ' + error if error else 'ok, %d new' % taken
        print('%06X %s\n  sending: %s\n  fetching: %s' % (man, mailstore.user_name(man), sending, fetching))
        bad = bad or 'failed' in (sending[:len('failed')], fetching[:len('failed')])
    sys.exit(1 if bad else 0)


def target(name):
    """The MAN for a user name, an address or a MAN; without one the program ends with the list of users"""
    man = mailstore.local_man(name)
    if man is None:
        known = ['  %06X  %s' % (m, mailstore.user_name(m)) for m in sorted(mailstore.palms())]
        sys.exit('\n'.join(['Unknown user: ' + name, 'Known:' if known else 'No Palm is known yet.'] + known))
    return man


def put(man, content, origin):
    mailstore.put(man, content, origin)
    print('Mail for %s (%06X) is in the inbox.' % (mailstore.user_name(man), man))


def send(arguments):
    sender = arguments.sender or 'postmaster@' + settings.DOMAIN
    headers = [('From', sender), ('Subject', arguments.subject)]
    put(target(arguments.to), mailfile.compose(headers, arguments.text), 'send')


def deliver(arguments):
    man = target(arguments.to)
    content = sys.stdin.buffer.read()
    if not content.strip():
        sys.exit('No mail on the standard input.')
    put(man, content, 'deliver')


def announce(arguments):
    man = target(arguments.to)
    mails = mmgateway.load(man)['mails']
    if arguments.id not in mails:
        sys.exit('%06X has no mail with id %d (see mbxmail.py status).' % (man, arguments.id))
    if 'confirmed' in mails[arguments.id]:
        sys.exit('%06X id %d is on the Palm already.' % (man, arguments.id))
    path = mmgateway.request_path(man, arguments.id)
    with open(path, 'w'):
        pass
    end = time.monotonic() + ANNOUNCE_WAIT_S
    while os.path.exists(path) and time.monotonic() < end:
        time.sleep(ANNOUNCE_STEP_S)
    try:
        os.unlink(path)
    except FileNotFoundError:
        if arguments.id not in mmgateway.load(man)['mails']:
            sys.exit('Not announced: the mail could not be read (see failed/ in the spool).')
        print('%06X id %d announced again.' % (man, arguments.id))
        return
    sys.exit('Not announced: Elaine does not run with ELAINE_BASE_FIFO, or no base reads that FIFO.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True, metavar='command')
    commands.add_parser('status', help='the Palms and the state of their mails')
    command = commands.add_parser('send', help='send a short mail')
    command.add_argument('to', help='user name, address or MAN')
    command.add_argument('text')
    command.add_argument('-s', dest='subject', default=mailstore.NO_SUBJECT, help='subject')
    command.add_argument('-f', dest='sender', help='sender (default: postmaster of our domain)')
    command = commands.add_parser('deliver', help='deliver a complete mail from the standard input')
    command.add_argument('to', help='user name, address or MAN')
    command = commands.add_parser('announce', help='announce a mail again to a Palm i705')
    command.add_argument('to', help='user name, address or MAN')
    command.add_argument('id', type=int, help='the id shown by status')
    command = commands.add_parser('check', help='try the Internet mail accounts and fetch new mail now')
    command.add_argument('user', nargs='?', help='user name, address or MAN (default: all)')
    arguments = parser.parse_args()
    if arguments.command == 'status':
        status()
    else:
        {'send': send, 'deliver': deliver, 'announce': announce, 'check': check}[arguments.command](arguments)


if __name__ == '__main__':
    main()
