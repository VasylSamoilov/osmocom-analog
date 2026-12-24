#!/usr/bin/env python3
"""mbx-memos.py BACKUP: prints the MbxTest memos (../palm-test/memo.c) in the Memo Pad database of an
emulator backup (the zip file the emulator command save-backup writes), in the order they were made.
Each memo starts with its line "MbxTest <date> <time> <test> <part>/<parts>". Exits with 1 when the
backup has no Memo Pad database."""
import itertools
import struct
import sys
import zipfile

MEMO_DB = 'MemoDB.pdb'
MEMO_HEADER = b'MbxTest '
# Palm database layout: the record count at byte 76, then 8 bytes for each record, its offset first.
RECORD_COUNT_AT = 76
RECORD_LIST_AT = 78
RECORD_ENTRY_SIZE = 8


def memos(pdb):
    count = struct.unpack_from('>H', pdb, RECORD_COUNT_AT)[0]
    offsets = [struct.unpack_from('>I', pdb, RECORD_LIST_AT + RECORD_ENTRY_SIZE * i)[0] for i in range(count)]
    offsets.append(len(pdb))
    for start, end in itertools.pairwise(offsets):
        yield pdb[start:end].split(b'\0')[0]


def main():
    with zipfile.ZipFile(sys.argv[1]) as backup:
        if MEMO_DB not in backup.namelist():
            sys.exit('%s: no %s' % (sys.argv[1], MEMO_DB))
        pdb = backup.read(MEMO_DB)
    for memo in memos(pdb):
        if memo.startswith(MEMO_HEADER):
            text = memo.decode('latin-1')
            sys.stdout.write(text if text.endswith('\n') else text + '\n')


if __name__ == '__main__':
    main()
