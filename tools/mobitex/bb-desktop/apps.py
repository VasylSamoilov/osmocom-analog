"""Erasing and loading applications.

An application is erased by clearing the address of its start block in its header; its place stays
occupied until its whole group is gone. Then the sectors of the group are erased, and when other
groups follow, each of these sectors gets a header that marks it as erased.

A new group starts at the next border of 64 KiB below all others, or takes erased sectors. The jump
table of all applications is written anew with each change. The release number in front of it is
written last: as long as it is missing, the change counts as not finished.
"""
import struct

from flash import (ENTRY_WORD, ERASED_GROUP, ERASED_HEADER, HEADER, NEXT_WORD, SECTOR, SMALL_SECTOR,
                   TABLE_SIZE, TABLE_START)
from linker import Linker
from loader import LoaderError

RELEASE_CHANGED = -2  # release number of a set that was changed by hand
TABLE_WORD = struct.Struct('<I')
TABLES = TABLE_START + TABLE_WORD.size
SYSTEM_LIBRARY = 'rimos.exe'  # the name under which applications use the operating system
MISSING_FUNCTION = 'RimCatastrophicAPIFailure'  # stands in for functions that an older system lacks


def first_fit(used, size, start, end, what):
    """The lowest free place of the given size; used is a list of (address, size)."""
    at = start
    for other, length in sorted(used):
        if at + size <= other:
            break
        at = max(at, other + length)
    if at + size > end:
        raise LoaderError(f'not enough {what}')
    return at


class Change:
    """A change of the applications: plan it with erase or load, prepare it, then commit it.

    Without erase and load it only writes the jump table anew, which repairs an interrupted change.
    """

    def __init__(self, flash):
        self.flash = flash
        self.loader = flash.loader
        self.groups = flash.groups()
        if not self.groups or self.groups[0][0].erased:
            raise LoaderError('there is no operating system in the handheld')
        self.system = self.groups[0][0]
        self.gone = []
        self.new = []  # Linker objects, highest address first
        self.replaced = set()
        self.last = None  # the application that the new ones follow in its group
        self.reused = []  # erased sectors that the new group takes
        self.words = {}  # headers of erased applications by address
        self.linked = []
        self.tables = []

    def staying(self):
        """All applications that are neither erased nor about to be, with the operating system."""
        return [app for group in self.groups for app in group if not app.erased and app not in self.gone]

    def erase(self, names):
        present = {app.name.lower(): app for app in self.staying() if app is not self.system}
        for name in names:
            if name.lower() not in present:
                raise LoaderError(f'{name} is not among the applications that can be erased')
            if present[name.lower()] not in self.gone:
                self._mark_erased(present[name.lower()])

    def _mark_erased(self, app):
        self.gone.append(app)
        self.words[app.header] = list(app.words)
        self.words[app.header][ENTRY_WORD] = 0

    def load(self, dlls, with_last=False):
        """Load DLLs as one group, or together with the last group of the handheld."""
        linkers = [Linker(dll) for dll in dlls]
        names = {dll.name.lower() for dll in dlls}
        if len(names) != len(dlls):
            raise LoaderError('the same application is given twice')
        for app in self.staying():
            if app.name.lower() in names:
                if app is self.system:
                    raise LoaderError('the operating system cannot be loaded')
                self._mark_erased(app)
                self.replaced.add(app.name.lower())
        if with_last:
            self._join(linkers)
        else:
            self._place(linkers, self._place_for_group(sum(linker.size for linker in linkers)))
        self.new = linkers

    def _join(self, linkers):
        last = self.groups[-1][-1]
        if len(self.groups) == 1 or last.base == ERASED_GROUP or self.groups[-1] in self.empty_groups():
            raise LoaderError('there is no group to load the applications into')
        self.last = last
        self._place(linkers, last.base)

    def _place_for_group(self, size):
        """Top of the first row of erased sectors that is large enough, or of the free flash."""
        count = -(-size // SECTOR)
        row = []
        for group in self.groups:
            if group[0].base != ERASED_GROUP:
                row = []
                continue
            row.append(group[0].header + HEADER.size)
            if len(row) == count:
                self.reused = [top - SECTOR for top in row]
                return row[0]
        lowest = self.groups[-1][-1]
        if lowest.base == ERASED_GROUP:
            return lowest.header + HEADER.size - SECTOR
        return lowest.base // SECTOR * SECTOR

    def _place(self, linkers, top):
        stay = self.staying()
        ram = [app.ram for app in stay if app is not self.system]
        tables = [(app.table, app.table_size) for app in stay if app.table]
        ram_start, ram_end = self.system.words[1], self.system.ram[0]
        for linker in linkers:
            if top - linker.size < self.flash.apps_start:
                raise LoaderError('not enough flash for the applications')
            variables = first_fit(ram, linker.ram_size, ram_start, ram_end, 'RAM')
            table = first_fit(tables, linker.table_size, TABLES, TABLE_START + TABLE_SIZE,
                              'room in the jump table')
            ram.append((variables, linker.ram_size))
            tables.append((table, linker.table_size))
            linker.place(top, variables, table)
            top = linker.base

    def empty_groups(self):
        """The groups that lose their last application."""
        return [group for group in self.groups[1:]
                if group[0].base != ERASED_GROUP and all(app.erased or app in self.gone for app in group)]

    def prepare(self):
        """Work out everything that will be written, so that a problem shows before the first change."""
        self._check_libraries()
        offers = {linker.dll.name.lower(): linker.find for linker in self.new}
        for app in self.staying():
            offers[app.name.lower()] = app.exports.find
        offers[SYSTEM_LIBRARY] = self.system.exports.find

        def resolve(library, function):
            return offers[library.lower()](function)

        self.linked = [linker.link(resolve) for linker in self.new]
        for upper, lower in zip(self.linked, self.linked[1:], strict=False):
            upper.words[NEXT_WORD] = lower.header
        self.tables = [(app.table, self._table(app, resolve)) for app in self.staying() if app.table]
        if self.last:
            self._check_room()

    def _check_libraries(self):
        names = {app.name.lower() for app in self.staying()} | {SYSTEM_LIBRARY}
        names |= {linker.dll.name.lower() for linker in self.new}
        users = [(app.name, app.imports) for app in self.staying()]
        users += [(linker.dll.name, [library.name for library in linker.dll.libraries])
                  for linker in self.new]
        for user, libraries in users:
            for library in libraries:
                if library.lower() not in names:
                    raise LoaderError(f'{user} needs {library}')

    def _check_room(self):
        """The rest of the last group has to be blank, or hold the same data from an interrupted load."""
        for app in self.linked:
            size = len(app.data)
            if not self.loader.is_blank(app.base, size):
                old = self.loader.read(app.base, size)
                if any(before & after != after for before, after in zip(old, app.data, strict=True)):
                    raise LoaderError('the rest of the last group is not blank: load without --join')

    def _table(self, app, resolve):
        """The jump table of an application that stays.

        What is there now is kept, except for functions of a replaced library. After an interrupted
        change nothing of it can be trusted, and all of it is worked out again.
        """
        table = bytearray(self.loader.read(app.table, app.table_size))
        for library, address, functions in app.libraries:
            at = address - app.table
            if library.lower() in self.replaced or self.flash.interrupted:
                targets = [self._target(app, library, function, resolve) for function in functions]
                # a zero ends the addresses of each library
                struct.pack_into(f'<{len(targets) + 1}I', table, at, *targets, 0)
        return bytes(table)

    def _target(self, app, library, function, resolve):
        target = resolve(library, function)
        if target is None and library.lower() == SYSTEM_LIBRARY:
            target = resolve(SYSTEM_LIBRARY, MISSING_FUNCTION)
        if target is None:
            raise LoaderError(f'{app.name} needs function {function} of {library}')
        return target

    def commit(self, progress):
        """Write the prepared change."""
        for address in range(TABLE_START, TABLE_START + TABLE_SIZE, SMALL_SECTOR):
            self.loader.erase_sector(address)
        self._erase_groups()
        self._clear_new_sectors()
        for address, words in self.words.items():
            self.loader.write(address, HEADER.pack(*words))
        for address, table in self.tables:
            self.loader.write(address, table)
        for count, app in enumerate(self.linked, 1):
            self._write(app)
            progress('writing', count, len(self.linked))
        if self.last:
            words = self.words.get(self.last.header, list(self.last.words))
            words[NEXT_WORD] = self.linked[0].header
            self.loader.write(self.last.header, HEADER.pack(*words))
        self.loader.write(TABLE_START, struct.pack('<i', RELEASE_CHANGED))

    def _erase_groups(self):
        last = self.staying()[-1].header
        for group in self.groups:
            if group[0].unmarked:
                self._clear_sector(group[0].header + HEADER.size - SECTOR)
                self.loader.write(group[0].header, HEADER.pack(*group[0].words))
        for group in self.empty_groups():
            top = group[0].header + HEADER.size
            for app in group:
                self.words.pop(app.header, None)
            for sector in range(top - SECTOR, group[-1].base // SECTOR * SECTOR - 1, -SECTOR):
                self.loader.erase_sector(sector)
                if last < sector or self.linked:
                    header = sector + SECTOR - HEADER.size
                    self.loader.write(header, HEADER.pack(*ERASED_HEADER, header))

    def _clear_sector(self, sector):
        if sector < self.flash.apps_start:
            raise LoaderError('the applications do not start at the border of a sector')
        if not self.loader.is_blank(sector, SECTOR):
            self.loader.erase_sector(sector)

    def _clear_new_sectors(self):
        """The sectors of a new group; an interrupted load can have left something in them."""
        for sector in self.reused:
            self._clear_sector(sector)
        if self.linked and not self.last and not self.reused:
            top = self.linked[0].header + HEADER.size
            for sector in range(top - SECTOR, self.linked[-1].base // SECTOR * SECTOR - 1, -SECTOR):
                self._clear_sector(sector)

    def _write(self, app):
        self.loader.write(app.base, app.data)
        if app.table[1]:
            self.loader.write(*app.table)
        if not self.loader.holds(app.base, app.data):
            raise LoaderError(f'{app.name} is not in the flash as it was written')
        self.loader.write(app.header, HEADER.pack(*app.words))
