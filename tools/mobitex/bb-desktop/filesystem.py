"""Reading, writing and wiping the file system of the handheld.

A dump has the size of the whole flash. Only the file system and the allocation log in it are real;
the rest is filled with FF. A file with the same name and ".json" tells which model it came from.
"""
import hashlib
import json

from flash import (FLASH_END, LOG_BLOCK, LOG_ENTRIES, LOG_ENTRY, LOG_START, SECTOR, SMALL_SECTOR,
                   find_log_entry)
from loader import LoaderError

SIDE_FILE = '.json'
BLANK_BLOCK = b'\xff' * SMALL_SECTOR


class DumpError(Exception):
    """The dump does not fit this handheld."""


def save(flash, path, progress):
    """Read the file system into a new file and describe it in the side file."""
    loader = flash.loader
    blocks = [*range(flash.base, flash.files_end, SMALL_SECTOR), LOG_BLOCK]
    data = bytearray(b'\xff' * flash.size)
    for count, address in enumerate(blocks, 1):
        if not loader.is_blank(address, SMALL_SECTOR):
            start = address - flash.base
            data[start:start + SMALL_SECTOR] = loader.read(address, SMALL_SECTOR)
        progress('reading', count, len(blocks))
    with open(path, 'xb') as out:
        out.write(data)
    side = {'hardware_id': loader.hardware_id, 'hardware_name': loader.hardware_name,
            'flash_id': loader.flash_id, 'files_end': flash.files_end, 'size': len(data),
            'sha256': hashlib.sha256(data).hexdigest()}
    with open(path + SIDE_FILE, 'x', encoding='ascii') as out:
        json.dump(side, out, indent=1)
    return data


def read_dump(path):
    """Return the dump and its side file, or None in place of a missing side file."""
    with open(path, 'rb') as stream:
        data = stream.read()
    try:
        with open(path + SIDE_FILE, encoding='ascii') as stream:
            side = json.load(stream)
    except FileNotFoundError:
        return data, None
    if side.get('sha256') != hashlib.sha256(data).hexdigest():
        raise DumpError(f'{path} is not the file that {path}{SIDE_FILE} describes')
    return data, side


def check_dump(flash, data, side, hardware_id=None):
    """Compare a dump with the handheld. hardware_id is the user's word for a dump without a side file."""
    if len(data) != flash.size:
        raise DumpError(f'the dump has {len(data)} bytes, this handheld has {flash.size} bytes of flash')
    claimed = side['hardware_id'] if side else hardware_id
    if claimed is None:
        raise DumpError('there is no side file that tells the model of the dump: tell it with --model')
    if claimed != flash.loader.hardware_id:
        raise DumpError(f'the dump is of model 0x{claimed:08x}, this is 0x{flash.loader.hardware_id:08x}')
    start = LOG_START - FLASH_END + len(data)
    entry = find_log_entry(data[start:start + LOG_ENTRIES * LOG_ENTRY.size])
    if (entry is None) != (flash.log_entry is None) or entry and entry[3] != flash.files_end:
        raise DumpError('the file system of the dump has another size than that of the handheld')
    rest = data[flash.files_end - flash.base:LOG_BLOCK - flash.base]
    if rest.count(0xFF) != len(rest):
        raise DumpError('the dump holds data behind the end of the file system')


def erase(flash, progress):
    """Erase the sectors of the file system that are not blank."""
    sectors = flash.file_sectors()
    for count, address in enumerate(sectors, 1):
        if not flash.loader.is_blank(address, SECTOR):
            flash.loader.erase_sector(address)
        progress('erasing', count, len(sectors))


def load(flash, data, progress):
    """Write a dump that check_dump has accepted, and compare the result."""
    erase(flash, progress)
    blocks = range(flash.base, flash.files_end, SMALL_SECTOR)
    for count, address in enumerate(blocks, 1):
        part = data[address - flash.base:address - flash.base + SMALL_SECTOR]
        if part != BLANK_BLOCK:
            flash.loader.write(address, part)
        progress('writing', count, len(blocks))
    compare(flash, data, progress)


def compare(flash, data, progress):
    """Compare the file system in the handheld with a dump."""
    sectors = flash.file_sectors()
    for count, address in enumerate(sectors, 1):
        if not flash.loader.holds(address, data[address - flash.base:address - flash.base + SECTOR]):
            raise LoaderError(f'the sector at 0x{address:x} differs between the handheld and the dump')
        progress('checking', count, len(sectors))


def back_up(flash, path, progress):
    """Save the file system, then check the file against the handheld."""
    save(flash, path, progress)
    data, _ = read_dump(path)
    compare(flash, data, progress)
