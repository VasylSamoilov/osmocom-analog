"""The commands that talk to the running handheld software: databases, organizer and clock."""
import contextlib
import datetime
import os
import time
import zoneinfo

import icalendar
import tables
import vcard
from console import Refused, confirm, need_backup, progress
from databases import Databases
from desktop_link import DesktopError, DesktopLink
from ipd import read_ipd, write_ipd
from organizer import KINDS, Appointment, Contact, Memo, Phrase
from zones import zone_number

HOUR = datetime.timedelta(hours=1)
CLOCK_SETTLE = 3.0  # time after which the handheld has applied its rule for summer time (s)
CLOCK_ERROR = datetime.timedelta(minutes=2)


@contextlib.contextmanager
def connected(args):
    with args.open_line() as line, DesktopLink(line, args.baud, args.password()) as link:
        yield Databases(link)


def info(args):
    with connected(args) as databases:
        login = databases.link.login
        flash, ram = databases.free_space()
        print(f'software      {".".join(str(part) for part in login.version)}')
        print(f'password      {"yes" if login.locked else "no"}')
        print(f'clock         {databases.clock()}')
        print(f'free          {flash} bytes for data, {ram} bytes of RAM')
        print(f'services      {", ".join(databases.link.channels)}')


def list_databases(args):
    with connected(args) as databases:
        print(f'{"records":>7} {"bytes":>8}  name')
        for database in databases.list():
            print(f'{database.count:>7} {database.size:>8}  {database.name}')


def _chosen(databases, names):
    return [databases.find(name) for name in names] if names else databases.list()


def _save_ipd(databases, chosen, path):
    """Write the chosen databases to a new file, and read the file again to check it."""
    found = []
    for count, database in enumerate(chosen, 1):
        found.append((database.name, databases.read(database)))
        progress('reading', count, len(chosen))
    with open(path, 'xb') as out:
        write_ipd(out, found)
    with open(path, 'rb') as stream:
        written = read_ipd(stream.read())
    if [(name, len(records)) for name, records in written] != [(name, len(part)) for name, part in found]:
        raise DesktopError(f'{path} does not hold what was read')
    return sum(len(records) for _, records in found)


def backup(args):
    with connected(args) as databases:
        count = _save_ipd(databases, _chosen(databases, args.database), args.file)
    print(f'{count} records written to {args.file}')


def _replace(databases, database, records):
    databases.clear(database)
    for count, record in enumerate(records, 1):
        databases.add(database, record)
        progress(f'writing {database.name}', count, len(records))


def restore(args):
    with open(args.file, 'rb') as stream:
        saved = {name.lower(): (name, records) for name, records in read_ipd(stream.read())}
    need_backup(args)
    wanted = [name.lower() for name in args.database]
    missing = [name for name in wanted if name not in saved]
    if missing:
        raise Refused(f'not in {args.file}: {", ".join(missing)}')
    chosen = [saved[name] for name in wanted]
    confirm(args, 'This replaces all records of: '
            + ', '.join(f'{name} ({len(records)} from the file)' for name, records in chosen))
    with connected(args) as databases:
        targets = [databases.find(name) for name, _ in chosen]
        if args.backup:
            _save_ipd(databases, databases.list(), args.backup)
        with databases.changes():
            for target, (_, records) in zip(targets, chosen, strict=True):
                _replace(databases, target, records)
        for target, (name, records) in zip(targets, chosen, strict=True):
            count = len(databases.read(target))
            print(f'{name}: {count} records in the handheld, {len(records)} in the file')


def _home_zone(args):
    """The zone of times that have none: --zone, or the one of this computer."""
    if args.zone:
        return zoneinfo.ZoneInfo(args.zone)
    link = os.path.realpath('/etc/localtime')
    _, found, name = link.partition('/zoneinfo/')
    if not found:
        raise Refused('the time zone of this computer is not known: give it with --zone')
    return zoneinfo.ZoneInfo(name)


def _format(args):
    """The file format, from the end of the file name."""
    kind = KINDS[args.kind]
    ending = os.path.splitext(args.file)[1].lower()
    allowed = {Contact: ('.vcf', '.csv'), Memo: ('.txt', '.csv'), Phrase: ('.csv',)}.get(kind, ('.ics',))
    if ending not in allowed:
        raise Refused(f'the file name for {args.kind} must end in {" or ".join(allowed)}')
    return kind, ending


def export(args):
    kind, ending = _format(args)
    items, damaged = [], []
    with connected(args) as databases:
        for record in databases.read(databases.find(kind.database)):
            try:
                items.append(kind.from_record(record))
            except ValueError as error:
                damaged.append(f'record {record.uid:08x} left out: {error}')
    if ending == '.csv':
        content = tables.dump_csv(items, kind)
    elif ending == '.ics':
        content = icalendar.dump(items, _home_zone(args))
    else:
        content = vcard.dump(items) if kind is Contact else tables.dump_text(items)
    with open(args.file, 'x', encoding='utf-8', newline='') as out:
        out.write(content)
    for line in damaged:
        print(line)
    print(f'{len(items)} {args.kind} written to {args.file}')


def _read_items(args):
    """Return the entries of the file and texts about those that were left out."""
    kind, ending = _format(args)
    with open(args.file, encoding='utf-8-sig', newline='') as stream:
        content = stream.read()
    if ending == '.csv':
        return tables.load_csv(content, kind), []
    if ending == '.ics':
        return icalendar.load(content, _home_zone(args))
    return (vcard.load(content) if kind is Contact else tables.load_text(content)), []


def import_items(args):
    """Add entries; those that are in the handheld already with the same content are left out."""
    items, skipped = _read_items(args)
    for line in skipped:
        print('left out:', line)
    database_name = KINDS[args.kind].database
    confirm(args, f'This adds up to {len(items)} {args.kind} to "{database_name}".')
    with connected(args) as databases:
        database = databases.find(database_name)
        kind = KINDS[args.kind]
        present = [_content(kind, record) for record in databases.read(database)]
        records = [record for record in (item.to_record() for item in items)
                   if _content(kind, record) not in present]
        with databases.changes():
            for count, record in enumerate(records, 1):
                databases.add(database, record)
                progress('writing', count, len(records))
    print(f'{len(records)} added, {len(items) - len(records)} were there already')


def _content(kind, record):
    """What a record says, for the comparison; the time zone does not count, all times are in UTC."""
    try:
        item = kind.from_record(record)
    except ValueError:
        return None
    if kind is Appointment:
        item.zone = None
    return item


def clock(args):
    with connected(args) as databases:
        print(databases.clock())


def set_clock(args):
    """Set the clock to the time of this computer.

    The handheld moves the time by an hour when the summer time flag does not fit its own rule for the
    date; then the time is sent again with the other flag.
    """
    number = zone_number(args.zone) if args.zone else None
    zone = zoneinfo.ZoneInfo(args.zone) if args.zone else None
    place = args.zone or 'the local time of this computer; the time zone in the handheld stays'
    confirm(args, f'This sets the clock of the handheld to {place}.')
    with connected(args) as databases:
        now = datetime.datetime.now().astimezone(zone)
        summer = bool(now.dst()) if zone else time.localtime().tm_isdst > 0
        for flag in (summer, not summer):
            databases.set_clock(datetime.datetime.now().astimezone(zone), flag, number)
            time.sleep(CLOCK_SETTLE)
            found = databases.clock()
            error = abs(found - datetime.datetime.now().astimezone(zone).replace(tzinfo=None))
            if error < CLOCK_ERROR:
                print(f'the handheld shows {found}')
                return
            if abs(error - HOUR) > CLOCK_ERROR:
                break
    raise DesktopError(f'the handheld shows {found}')
