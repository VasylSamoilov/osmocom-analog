#!/usr/bin/env python3
"""The Primer1 dictionary of Palm OS 4.1 web clipping, kept as a JSON file (ELAINE_LZ77_PRIMER).

The Web Library code in Clipper expands a page sent with CompressedWith 5 (ctpConvLZ77Primer1) with the
Lz77 library, the expanded Primer1 in its ring (docs/mobitex/11-cml-clipper.md section 1, LZ77). Primer1 is
resource tbin 0x300D of Clipper_enUS: a 16-bit length, then that many bytes of LZ77 (lz77.py) that expand
to the 2019 bytes of the dictionary. It comes from a unit's ROM: make the file from a ROM extract of your
own and keep it out of the repository.

JSON file  {"name": "Primer1", "source": text, "length": bytes, "sha256": hex of the expanded bytes,
            "primer": base64 of the expanded bytes}

python3 palmprimer.py extract FILE   the JSON file on stdout; FILE: the tbin resource, or a .prc/.pdb
                                     resource database that holds it (Clipper_enUS)
python3 palmprimer.py show FILE      checks a JSON file and prints its name, source, length and sha256
"""
import base64
import hashlib
import json
import sys

import lz77

PRIMER_TYPE = b'tbin'
PRIMER_ID = 0x300D
LENGTH_BYTES = 2              # the resource: a 16-bit length, then that many bytes of LZ77
PDB_HEADER = 78               # bytes of a Palm database header before its record list
PDB_RECORDS = 76              # offset of the 16-bit number of records in the header
RESOURCE_ENTRY = 10           # type (4), id (2), offset (4)


class PrimerError(ValueError):
    pass


def resource_from_database(data, kind=PRIMER_TYPE, number=PRIMER_ID):
    """A resource of a .prc/.pdb resource database"""
    count = int.from_bytes(data[PDB_RECORDS:PDB_HEADER], 'big')
    entries = []
    for i in range(count):
        entry = data[PDB_HEADER + i * RESOURCE_ENTRY:PDB_HEADER + (i + 1) * RESOURCE_ENTRY]
        entries.append((entry[0:4], int.from_bytes(entry[4:6], 'big'), int.from_bytes(entry[6:10], 'big')))
    for i, (entry_kind, entry_id, offset) in enumerate(entries):
        if entry_kind == kind and entry_id == number:
            end = entries[i + 1][2] if i + 1 < count else len(data)
            return data[offset:end]
    raise PrimerError('no resource %s 0x%04X' % (kind.decode(), number))


def expand_resource(resource):
    """The expanded dictionary of the tbin resource"""
    length = int.from_bytes(resource[:LENGTH_BYTES], 'big')
    if len(resource) < LENGTH_BYTES or length > len(resource) - LENGTH_BYTES:
        raise PrimerError('not a primer resource')
    primer = lz77.expand(resource[LENGTH_BYTES:LENGTH_BYTES + length], limit=0)
    if not 0 < len(primer) < lz77.WINDOW:
        raise PrimerError('expands to %d bytes' % len(primer))
    return primer


def record(primer, source):
    return {'name': 'Primer1', 'source': source, 'length': len(primer),
            'sha256': hashlib.sha256(primer).hexdigest(), 'primer': base64.b64encode(primer).decode()}


def extract(path):
    """The JSON record of a tbin resource file or a resource database"""
    with open(path, 'rb') as file:
        data = file.read()
    length = int.from_bytes(data[:LENGTH_BYTES], 'big')
    if length == len(data) - LENGTH_BYTES:
        return record(expand_resource(data), 'Clipper_enUS tbin 0x300D')
    return record(expand_resource(resource_from_database(data)), 'Clipper_enUS tbin 0x300D')


def load(path):
    """The expanded dictionary of a JSON file; PrimerError when its length or sha256 does not match"""
    try:
        with open(path, encoding='ascii') as file:
            item = json.load(file)
        primer = base64.b64decode(item['primer'], validate=True)
    except (OSError, ValueError, KeyError, TypeError) as error:
        raise PrimerError('not readable: %s' % error) from None
    if len(primer) != item.get('length'):
        raise PrimerError('%d bytes, the file says %s' % (len(primer), item.get('length')))
    if hashlib.sha256(primer).hexdigest() != item.get('sha256'):
        raise PrimerError('sha256 does not match')
    if len(primer) >= lz77.WINDOW:
        raise PrimerError('longer than the LZ77 ring')
    return primer


def main(argv):
    command, args = (argv[1], argv[2:]) if len(argv) > 1 else ('', [])
    try:
        if command == 'extract' and len(args) == 1:
            json.dump(extract(args[0]), sys.stdout, indent=1)
            sys.stdout.write('\n')
            return 0
        if command == 'show' and len(args) == 1:
            primer = load(args[0])
            with open(args[0], encoding='ascii') as file:
                item = json.load(file)
            print('%s from %s: %d bytes, sha256 %s' % (item.get('name'), item.get('source'), len(primer),
                                                     item['sha256']))
            return 0
    except (OSError, PrimerError, lz77.Lz77Error) as error:
        print('palmprimer: %s' % error, file=sys.stderr)
        return 1
    print(__doc__.split('\n\n')[-1], file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv))
