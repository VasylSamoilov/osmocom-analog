"""What the commands share: messages, the progress line and the question of --yes."""
import sys


class Refused(Exception):
    """The command stops before it has changed anything."""


def confirm(args, plan):
    """Print what a command will change, and stop here without --yes."""
    print(plan)
    if not args.yes:
        raise Refused('nothing was changed: add --yes to do it')


def need_backup(args):
    """Commands that destroy data take --backup FILE or --no-backup."""
    if not args.backup and not args.no_backup:
        raise Refused('give --backup FILE to save the old data first, or --no-backup to go without')


def progress(what, done, total):
    """One line that is written over, only on a terminal."""
    if sys.stderr.isatty():
        print(f'\r{what} {done}/{total} ', end='\n' if done == total else '', file=sys.stderr, flush=True)
