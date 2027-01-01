#!/usr/bin/env python3
"""Copies the complete flash of a BlackBerry 957 (Mobitex) over its serial cradle, and checks the copy.

    flashdump.py copy --port DEVICE IMAGE       copy the flash into the new file IMAGE
    flashdump.py check IMAGE [...]              compare the copy with other files
    flashdump.py modules IMAGE [--extract DIR]  list and save the installed programs

An image holds everything the handheld stores, its mail included. Keep it private.
"""
import argparse
import contextlib
import datetime
import hashlib
import json
import os
import re
import signal
import sys
import time
import zlib

import flash
import links
from flash import FLASH_END, FLASH_START, SECTOR, Image, crc32_raw

CHECK_PASSES = 3                #!< rounds of comparing the checksums and reading bad sectors again
PRIVATE = 0o600                 #!< image files are readable for their owner only
MINUTE = 60


class Copy:
    """A copy in progress: IMAGE.part with the data and IMAGE.part.json with the finished sectors."""

    def __init__(self, path, start=FLASH_START, end=FLASH_END):
        self.path = path
        self.part = path + '.part'
        self.state_path = self.part + '.json'
        self.manifest = path + '.json'
        self.start, self.end = start, end
        self.done = set()
        self.holes = {}         #!< sector address: refused blocks as [address, length]
        self.stop = False       #!< set to end the copy after the current block
        for existing in (path, self.manifest):
            if os.path.lexists(existing):
                raise FileExistsError(f'{existing} exists and is not overwritten')
        if os.path.exists(self.state_path):
            self._resume()
        elif os.path.lexists(self.part):
            raise FileExistsError(f'{self.part} exists without {self.state_path}')
        else:
            self._create()

    def _create(self):
        flags = os.O_RDWR | os.O_CREAT | os.O_EXCL
        self.file = os.fdopen(os.open(self.part, flags, PRIVATE), 'r+b')
        self.file.truncate(self.end - self.start)
        self._save()

    def _resume(self):
        with open(self.state_path) as f:
            state = json.load(f)
        if (state['start'], state['end']) != (self.start, self.end):
            raise ValueError(f'{self.part} was begun with --range {state["start"]:x}-{state["end"]:x}')
        if os.path.getsize(self.part) != self.end - self.start:
            raise ValueError(f'{self.part} has the wrong size')
        self.done = set(state['done'])
        self.file = open(self.part, 'r+b')
        print(f'going on: {len(self.done)} of {len(self.sectors())} sectors are there')

    def _save(self):
        self.file.flush()
        os.fsync(self.file.fileno())
        new = self.state_path + '.new'
        with os.fdopen(os.open(new, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, PRIVATE), 'w') as f:
            json.dump({'start': self.start, 'end': self.end, 'done': sorted(self.done)}, f)
        os.replace(new, self.state_path)

    def sectors(self):
        """Start and length of each sector of the range."""
        return [(address, min(SECTOR, self.end - address)) for address in range(self.start, self.end, SECTOR)]

    def _read_sector(self, link, address, length, progress):
        """Copy one sector. Returns False when the user stops."""
        holes = []
        offset = 0
        while offset < length:
            if self.stop:
                return False
            count = min(link.BLOCK, length - offset)
            try:
                data = link.read_block(address + offset, count)
            except links.Refused:
                holes.append([address + offset, count])
            else:
                self.file.seek(address + offset - self.start)
                self.file.write(data)
            offset += count
            if progress:
                progress(address + offset)
        self.holes.pop(address, None)
        if holes:
            self.holes[address] = holes
        else:
            self.done.add(address)
        self._save()
        return True

    def fetch(self, link, progress=None):
        """Copy the sectors that are still missing. Returns False when the user stops."""
        return all(self._read_sector(link, address, length, progress)
                   for address, length in self.sectors() if address not in self.done)

    def _differing(self, link):
        """The finished sectors whose checksum is another one on the handheld, None without checksums."""
        bad = []
        for address, length in self.sectors():
            if self.stop:
                return None
            if address not in self.done:
                continue
            wanted = link.checksum(address, length)
            if wanted is None:
                return None
            self.file.seek(address - self.start)
            if crc32_raw(self.file.read(length)) != wanted:
                bad.append(address)
        return bad

    def verify(self, link):
        """Compare each sector with the checksum the handheld computes, and read bad ones again.

        Returns the addresses that still differ, or None when the handheld computes no checksums or the
        user stops.
        """
        bad = self._differing(link)
        for _ in range(CHECK_PASSES):
            if not bad:
                break
            print('different, read again: ' + ' '.join(hex(address) for address in bad))
            self.done.difference_update(bad)
            if not self.fetch(link):
                return None
            bad = self._differing(link)
        return bad

    def finish(self, details):
        """Give the complete copy its name and write the manifest."""
        self.file.seek(0)
        data = self.file.read()
        self.file.close()
        manifest = {
            'range': [hex(self.start), hex(self.end)], 'size': len(data),
            'sha256': hashlib.sha256(data).hexdigest(), 'crc32': f'{zlib.crc32(data):08x}',
            'made': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        } | details
        manifest['regions'] = [{
            'name': name, 'start': hex(start), 'end': hex(end),
            'sha256': hashlib.sha256(data[start - self.start:end - self.start]).hexdigest(),
        } for name, start, end in regions_of(data, self.start, self.end)]
        with os.fdopen(os.open(self.manifest, os.O_WRONLY | os.O_CREAT | os.O_EXCL, PRIVATE), 'w') as f:
            json.dump(manifest, f, indent=2)
            f.write('\n')
        if os.path.lexists(self.path):
            raise FileExistsError(f'{self.path} exists and is not overwritten')
        os.rename(self.part, self.path)
        os.remove(self.state_path)
        return manifest


def regions_of(data, start, end):
    if (start, end) == (FLASH_START, FLASH_END):
        return Image(data).regions()
    return [('range', start, end)]


def make_progress(copy):
    """A function that prints the position, the rate and the time left."""
    begin = time.monotonic()
    missing = sum(length for address, length in copy.sectors() if address not in copy.done)
    screen = sys.stdout.isatty()
    got = 0
    last = None

    def show(address):
        nonlocal got, last
        # Steps over sectors that are already there do not count
        got += address - last if last is not None and 0 < address - last < SECTOR else 0
        last = address
        if not screen and address % SECTOR:
            return
        rate = max(got, 1) / max(time.monotonic() - begin, 0.001)
        percent = 100 * (address - copy.start) // (copy.end - copy.start)
        print(('\r' if screen else '') + f'0x{address:x} {percent:3d} %  {rate / 1000:5.1f} kB/s  '
              f'{max(missing - got, 0) / rate / MINUTE:4.1f} min left ',
              end='' if screen else '\n', flush=True)
    return show


def parse_range(text):
    """START-END in hexadecimal, on borders of 8 KiB inside the flash."""
    match = re.fullmatch(r'(?:0x)?([0-9a-fA-F]+)-(?:0x)?([0-9a-fA-F]+)', text)
    if not match:
        raise argparse.ArgumentTypeError('wanted: START-END in hexadecimal')
    start, end = (int(part, 16) for part in match.groups())
    if not FLASH_START <= start < end <= FLASH_END or (start | end) % flash.SMALL_SECTOR:
        raise argparse.ArgumentTypeError(f'must be in {FLASH_START:x}-{FLASH_END:x}, in steps of 2000')
    return start, end


@contextlib.contextmanager
def stop_on_interrupt(copy):
    """The first Ctrl-C ends the copy between two blocks, the second one at once."""
    def handler(*_):
        copy.stop = True
        signal.signal(signal.SIGINT, signal.default_int_handler)
        print('\nstopping')
    previous = signal.signal(signal.SIGINT, handler)
    try:
        yield
    finally:
        signal.signal(signal.SIGINT, previous)


def read_flash(copy, args):
    """Connect, copy and compare. Returns the link and the result of Copy.verify()."""
    line = links.SerialLine(args.port)
    try:
        with links.LINKS[args.link](line, args.baud) as link:
            print(', '.join(f'{key} {value}' for key, value in link.about.items()))
            complete = copy.fetch(link, make_progress(copy))
            print()
            different = None
            if complete and not args.no_checksum:
                print('comparing checksums')
                different = copy.verify(link)
    finally:
        line.close()
    return link, different


def command_copy(args):
    copy = Copy(args.image, *args.range)
    begin = time.monotonic()
    with stop_on_interrupt(copy):
        link, different = read_flash(copy, args)
    print(f'{(time.monotonic() - begin) / MINUTE:.1f} min, {link.repeats} blocks repeated')
    for holes in copy.holes.values():
        end = sum(holes[-1])
        print(f'refused: 0x{holes[0][0]:x} to 0x{end:x}, {len(holes)} blocks')
    if copy.stop or copy.holes or different:
        if different:
            print('the checksums still differ: ' + ' '.join(hex(address) for address in different))
        print(f'unfinished. The same command goes on with {copy.part}')
        return 1
    details = {'link': args.link, 'checked by the handheld': different == [], 'blocks repeated': link.repeats}
    manifest = copy.finish(details | link.about)
    print(f'{args.image}: {manifest["size"]} bytes, SHA-256 {manifest["sha256"]}')
    if different is None:
        print('The handheld did not compute checksums. Make a second copy and compare the two.')
    return 0


def compare_ranges(image, other, ranges):
    """Print how many bytes differ in each range. Returns the sum."""
    total = 0
    for name, start, end in ranges:
        ours, theirs = image.read(start, end - start), other.read(start, end - start)
        count = 0 if ours == theirs else sum(a != b for a, b in zip(ours, theirs, strict=True))
        print(f'  {name:12} 0x{start:x}-0x{end:x}  ' + (f'{count} bytes differ' if count else 'identical'))
        total += count
    return total


def sdk_files(directories):
    """Module files of the SDK by lower-case name without extension."""
    found = {}
    for directory in directories:
        for folder, _, names in os.walk(directory):
            for name in sorted(names):
                stem, extension = os.path.splitext(name.lower())
                if extension in ('.dll', '.bin'):
                    found.setdefault(stem, []).append(os.path.join(folder, name))
    return found


def compare_sdk(image, directories):
    files = sdk_files(directories)
    for module in image.modules():
        stem = os.path.splitext(module.name.lower())[0]
        data = image.read(module.start, module.end - module.start)
        for path in files.get(stem, []):
            with open(path, 'rb') as f:
                reference = f.read()
            if reference.endswith(flash.SCRAMBLE_MARK):
                print(f'  {module.name:20} not compared, scrambled file: {path}')
            else:
                part = flash.shared_part(data, reference)
                print(f'  {module.name:20} {100 * part:5.1f} % in common with {path}')


def command_check(args):
    image = Image.load(args.image)
    good = image.allocation() is not None
    print('allocation log: ' + ('valid' if good else 'NO VALID ENTRY'))
    print(f'boot code: version {image.boot_version()}')
    modules = image.modules()
    broken = [module.name for module in modules if not module.intact]
    print(f'modules: {len(modules)}, wrong checksum: {", ".join(broken) or "none"}')
    good = good and bool(modules) and not broken
    if args.savefs:
        # A SAVEFS file holds only these two areas, the rest of it is 0xFF
        saved = [region for region in image.regions() if region[0] in ('files', 'allocation')]
        print(f'compared with {args.savefs}:')
        good &= compare_ranges(image, Image.load(args.savefs), saved) == 0
    if args.second:
        print(f'compared with {args.second}:')
        good &= compare_ranges(image, Image.load(args.second), image.regions()) == 0
    if args.sdk:
        print('compared with the SDK:')
        compare_sdk(image, args.sdk)
    return 0 if good else 1


def command_modules(args):
    image = Image.load(args.image)
    modules = image.modules()
    print('name                 version        start      size  checksum')
    for module in modules:
        print(f'{module.name:20} {module.version:14} 0x{module.start:x} {module.end - module.start:7}  '
              + ('good' if module.intact else 'WRONG'))
    if args.extract:
        os.makedirs(args.extract, mode=0o700, exist_ok=True)
        for module in modules:
            name = re.sub(r'[^A-Za-z0-9_.-]', '_', module.name)
            path = os.path.join(args.extract, f'{module.start:x}-{name}.flash')
            with open(path, 'xb') as f:
                f.write(image.read(module.start, module.end - module.start))
        print(f'{len(modules)} files in {args.extract}')
    return 0


def arguments(argv):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(required=True)
    copy = commands.add_parser('copy', help='copy the flash of the handheld')
    copy.add_argument('image', help='new file; an unfinished copy is continued')
    copy.add_argument('--port', required=True, help='serial port of the cradle')
    copy.add_argument('--link', choices=links.LINKS, default=links.LoaderLink.NAME,
                      help='loader: nothing is installed (default). program: uses flashcopy.dll')
    copy.add_argument('--baud', type=int, default=links.DEFAULT_BAUD)
    copy.add_argument('--range', type=parse_range, default=(FLASH_START, FLASH_END), metavar='START-END',
                      help='copy only this part, hexadecimal')
    copy.add_argument('--no-checksum', action='store_true', help='do not ask the handheld for checksums')
    copy.set_defaults(run=command_copy)
    check = commands.add_parser('check', help='compare an image with other files')
    check.add_argument('image')
    check.add_argument('--savefs', help='file written by Programmer SAVEFS')
    check.add_argument('--second', help='second copy of the same handheld')
    check.add_argument('--sdk', nargs='+', metavar='DIR', help='directories with .dll files of the SDK')
    check.set_defaults(run=command_check)
    modules = commands.add_parser('modules', help='list the installed programs')
    modules.add_argument('image')
    modules.add_argument('--extract', metavar='DIR', help='save each one as it stands in the flash')
    modules.set_defaults(run=command_modules)
    return parser.parse_args(argv)


def main(argv=None):
    args = arguments(argv)
    try:
        return args.run(args)
    except (links.LinkError, flash.FlashError, OSError, ValueError) as error:
        print(f'\n{error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
