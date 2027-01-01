#!/usr/bin/env python3
"""Backup, organizer data, clock, applications and file system of a BlackBerry 950 or 957.

The handheld stands in its serial cradle. Commands that change it say what they will do and need --yes.
"""
import argparse
import contextlib
import getpass
import sys

import desktop_commands as desktop
import loader_commands as loader
from console import Refused
from contentlines import FormatError
from desktop_link import BAUD_RATES, DEFAULT_BAUD
from dll import DllError
from filesystem import DumpError
from ipd import IpdError
from organizer import KINDS
from transport import LinkError, SerialLine, hex_trace

PROBLEMS = (Refused, LinkError, DumpError, DllError, IpdError, FormatError, ValueError, OSError)


def add_yes(parser):
    parser.add_argument('--yes', action='store_true', help='really change the handheld')


def add_backup(parser):
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--backup', metavar='FILE', help='save the old data to this new file first')
    group.add_argument('--no-backup', action='store_true', help='go without a backup')


def add_desktop_commands(commands):
    """Commands for the running handheld software."""
    def add(name, function, text):
        parser = commands.add_parser(name, help=text, description=text)
        parser.set_defaults(function=function)
        return parser

    add('info', desktop.info, 'software version, clock, free memory (read only)')
    add('list', desktop.list_databases, 'the databases with their number of records (read only)')
    add('clock', desktop.clock, 'show the clock (read only)')
    parser = add('backup', desktop.backup, 'save databases to a new IPD file (read only)')
    parser.add_argument('file')
    parser.add_argument('--database', action='append', metavar='NAME', help='only this one; can be repeated')
    parser = add('export', desktop.export, 'write organizer data to a new file (read only)')
    add_organizer_arguments(parser)
    parser = add('import', desktop.import_items, 'add organizer data from a file')
    add_organizer_arguments(parser)
    add_yes(parser)
    parser = add('restore', desktop.restore, 'replace databases by those in an IPD file')
    parser.add_argument('file')
    parser.add_argument('--database', action='append', metavar='NAME', required=True,
                        help='the database to replace; can be repeated')
    add_backup(parser)
    add_yes(parser)
    parser = add('set-clock', desktop.set_clock, 'set the clock to the time of this computer')
    parser.add_argument('--zone', help='also set this time zone, for example Europe/Berlin')
    add_yes(parser)


def add_organizer_arguments(parser):
    parser.add_argument('kind', choices=KINDS)
    parser.add_argument('file', help='contacts: .vcf or .csv, memos: .txt or .csv, calendar: .ics, '
                                     'autotext: .csv')
    parser.add_argument('--zone', help='time zone for appointments that have none')


def add_loader_commands(commands):
    """Commands for the flash. Each of them restarts the handheld."""
    def add(name, function, text):
        parser = commands.add_parser(name, help=text, description=text + '. The handheld restarts.')
        parser.set_defaults(function=function)
        return parser

    add('hardware', loader.hardware, 'model and memory sizes (read only)')
    parser = add('dir', loader.directory, 'the applications with version and size (read only)')
    parser.add_argument('-v', '--verbose', action='store_true', help='also the libraries each one needs')
    add('map', loader.memory_map, 'what is where in flash and RAM (read only)')
    parser = add('save-files', loader.save_files, 'save the whole file system to a new file (read only)')
    parser.add_argument('file')
    parser.add_argument('--no-check', action='store_true', help='do not compare it with the handheld')
    parser = add('load', loader.load, 'load applications (DLL files) as one group')
    parser.add_argument('files', nargs='+', metavar='FILE')
    parser.add_argument('--join', action='store_true', help='put them into the last group of the handheld')
    add_yes(parser)
    parser = add('erase', loader.erase, 'erase applications')
    parser.add_argument('names', nargs='+', metavar='NAME')
    add_yes(parser)
    parser = add('repair', loader.repair, 'finish an interrupted load or erase')
    add_yes(parser)
    parser = add('load-files', loader.load_files, 'replace the whole file system by a saved one')
    parser.add_argument('file')
    parser.add_argument('--model', help='where a file without a .json file came from: 957, or its number')
    add_backup(parser)
    add_yes(parser)
    parser = add('wipe-files', loader.wipe_files, 'erase the whole file system')
    add_backup(parser)
    add_yes(parser)


def parse_arguments(argv):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('-p', '--port', required=True, help='serial port of the cradle')
    parser.add_argument('-b', '--baud', type=int, choices=BAUD_RATES, default=DEFAULT_BAUD)
    parser.add_argument('--ask-password', action='store_true',
                        help='ask for the password of the handheld; 10 wrong ones erase all its data')
    parser.add_argument('--no-modem-lines', action='store_true',
                        help='the port is a pseudo terminal, without DTR and DSR')
    parser.add_argument('--trace', metavar='FILE', help='write all bytes of the session to this file')
    commands = parser.add_subparsers(title='commands', required=True, metavar='COMMAND')
    add_desktop_commands(commands)
    add_loader_commands(commands)
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_arguments(argv)
    # asked for before the port is opened, so that the handheld does not wait for the typing
    secret = getpass.getpass('Password of the handheld: ') if args.ask_password else None
    args.password = lambda: secret
    with contextlib.ExitStack() as stack:
        trace = None
        try:
            if args.trace:
                trace = hex_trace(stack.enter_context(open(args.trace, 'w', encoding='ascii')))
            args.open_line = lambda: contextlib.closing(
                SerialLine(args.port, not args.no_modem_lines, trace))
            args.function(args)
        except PROBLEMS as error:
            print(error, file=sys.stderr)
            return 1
        except KeyboardInterrupt:
            print('stopped', file=sys.stderr)
            return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
