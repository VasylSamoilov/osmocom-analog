"""The commands that use the loader: applications and the file system in the flash."""
import contextlib

import filesystem
from apps import Change
from console import Refused, confirm, need_backup, progress
from dll import Dll
from flash import APPS_END, HEADER, SECTOR, Flash
from loader import Loader

MODELS = {'957': 0x01010400}
KIB = 1024


@contextlib.contextmanager
def connected(args):
    """A loader session. The handheld leaves its software for it and restarts at the end."""
    with args.open_line() as line, Loader(line, args.baud, args.password()) as loader:
        loader.read_hardware()
        loader.read_ram_size()
        yield Flash(loader)


def model_number(value):
    """The number of a model, from its name or as a hexadecimal number."""
    return MODELS[value] if value in MODELS else int(value, 16)


def hardware(args):
    with connected(args) as flash:
        loader = flash.loader
        print(f'model         {loader.hardware_name or "(not told)"}, number 0x{loader.hardware_id:08x}')
        print(f'boot code     {".".join(str(int(digit, 16)) for digit in f"{loader.boot_version:04x}")}')
        print(f'flash         {flash.size // KIB} KiB, type 0x{loader.flash_id:04x}')
        print(f'RAM           {loader.ram_size // KIB} KiB')
        print(f'file system   {(flash.files_end - flash.base) // KIB} KiB')


def _applications(flash):
    return [(number, app) for number, group in enumerate(flash.groups()) for app in group]


def directory(args):
    """Applications with version and size; with -v also the libraries each one needs."""
    with connected(args) as flash:
        for number, app in _applications(flash):
            if app.erased:
                continue
            print(f'{app.name:<20} {app.version:<12} {app.size:>8}  group {number}')
            if args.verbose:
                print(f'{"":<20} needs {", ".join(app.imports) or "nothing"}')
        if flash.interrupted:
            print('The last change of the applications was not finished: use the command repair.')


def memory_map(args):
    with connected(args) as flash:
        print('flash')
        lowest = APPS_END
        for number, app in _applications(flash):
            if app.size:
                name = '(erased)' if app.erased else app.name
                print(f'  {app.base:07x}-{app.base + app.size - 1:07x} {app.size:>8}  {name}  group {number}')
                lowest = app.base
            else:
                lowest = app.header + HEADER.size - SECTOR
                print(f'  {lowest:07x}-{lowest + SECTOR - 1:07x} {SECTOR:>8}  (erased, free for a new group)')
        if lowest > flash.apps_start:
            print(f'  {flash.apps_start:07x}-{lowest - 1:07x} {lowest - flash.apps_start:>8}  (free)')
        print(f'  {flash.base:07x}-{flash.files_end - 1:07x} {flash.files_end - flash.base:>8}  file system')
        print('RAM')
        for _, app in _applications(flash):
            if not app.erased:
                start, size = app.ram
                print(f'  {start:07x}-{start + size - 1:07x} {size:>8}  {app.name}')


def save_files(args):
    with connected(args) as flash:
        filesystem.save(flash, args.file, progress)
        if not args.no_check:
            filesystem.compare(flash, filesystem.read_dump(args.file)[0], progress)
    print(f'{args.file} and {args.file}{filesystem.SIDE_FILE} written')


def wipe_files(args):
    need_backup(args)
    confirm(args, 'This erases the whole file system of the handheld: mail, organizer, service books, '
                  'settings. The operating system and the applications stay.')
    with connected(args) as flash:
        if args.backup:
            filesystem.back_up(flash, args.backup, progress)
        filesystem.erase(flash, progress)
    print('the file system is erased')


def load_files(args):
    data, side = filesystem.read_dump(args.file)
    need_backup(args)
    confirm(args, f'This replaces the whole file system of the handheld with {args.file}.')
    model = model_number(args.model) if args.model else None
    with connected(args) as flash:
        filesystem.check_dump(flash, data, side, model)
        if args.backup:
            filesystem.back_up(flash, args.backup, progress)
        filesystem.load(flash, data, progress)
    print('the file system is written and checked')


def erase(args):
    with connected(args) as flash:
        change = Change(flash)
        change.erase(args.names)
        change.prepare()
        confirm(args, f'This erases: {", ".join(app.name for app in change.gone)}')
        change.commit(progress)
    print('done')


def repair(args):
    """Finish an interrupted change: whatever is complete stays, and gets a new jump table."""
    with connected(args) as flash:
        if not flash.interrupted:
            raise Refused('there is nothing to repair')
        change = Change(flash)
        change.prepare()
        names = ', '.join(app.name for app in change.staying())
        confirm(args, f'This makes the handheld work again with: {names}')
        change.commit(progress)
    print('done')


def load(args):
    dlls = []
    for name in args.files:
        with open(name, 'rb') as stream:
            dlls.append(Dll(stream.read()))
    with connected(args) as flash:
        change = Change(flash)
        change.load(dlls, args.join)
        change.prepare()
        plan = [f'This loads: {", ".join(app.name for app in change.linked)}']
        if change.gone:
            plan.append(f'and replaces: {", ".join(app.name for app in change.gone)}')
        confirm(args, '\n'.join(plan))
        change.commit(progress)
    print('done')
