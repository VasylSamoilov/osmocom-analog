"""Files for the Palms: http://test.mobitex/files lists the files of the folder ELAINE_FILES, each with the
link the asking Palm understands.

Palm OS 4.1 (i705), databases: palm:PLMR.appl?http://test.mobitex/files?file=NAME&size=KB starts the
ROM's Download application. It adds &offset=N, takes pieces of 4096 bytes and ends at a shorter piece.
Palm OS 4.1, other files: an ordinary link; the reply names its content type.
Palm OS 3.5 (VIIx): a link with cml.LINK_BINARY to http://test.mobitex/files/NAME. The Palm asks with
ctpConvNone and hands the reply to its exchange library, which refuses it with error Exg 1502: it does not
start while the radio is on (bit 0 of commActivityFlags, 2FBh), and the Palm hands the file over before it
closes the connection.
Palm OS 3.2 (VII): cannot receive files. Its requests for a page are the same as those of the VIIx, but
it ignores LINK_BINARY and asks for the file as CML, so a page answers it."""
import logging
import os
import struct
from typing import NamedTuple, Optional
from urllib.parse import parse_qs, unquote

import activation
import cml
import ctp
import mailsetup
import pages
import settings

PATH = 'files'
URL = pages.TEST + PATH
DOWNLOADER = 'palm:PLMR.appl?'
FILE_MAX = 65535              # bytes: the Download application keeps the length in 16 bits
KB = 1024
DATABASE_TYPE = 'application/vnd.palm'
TYPES = {'.prc': ('program', DATABASE_TYPE), '.pdb': ('database', DATABASE_TYPE),
         '.pqa': ('web clipping application', DATABASE_TYPE), '.vcf': ('address', 'text/x-vcard'),
         '.vcs': ('date book entry', 'text/x-vcalendar'), '.txt': ('memo', 'text/plain')}

DATABASE_HEADER = struct.calcsize(mailsetup.HEADER)
DATABASE_NAME = 32            # bytes of the name, its zero byte included
RECORD_ENTRY = '>I4x'         # offset of the record, attributes and id
NO_FILES = 'A Palm VII cannot receive files, a Palm i705 can.\n'

log = logging.getLogger('elaine')


class File(NamedTuple):
    name: str
    path: str
    size: int
    kind: str
    mime: str
    refusal: Optional[str]    # why it is listed without a link, None: it can be fetched


def database_fault(data):
    """What is wrong with a PRC, PDB or PQA, None if its header and the index of its parts are sound"""
    if len(data) < DATABASE_HEADER:
        return 'shorter than a database header'
    name, attributes, *_, count = struct.unpack_from(mailsetup.HEADER, data)
    if b'\0' not in name[1:DATABASE_NAME] or name[0] == 0:
        return 'no database name ending with a zero byte'
    entry = activation.PRC_ENTRY if attributes & activation.PRC_ATTRIBUTES else RECORD_ENTRY
    first = DATABASE_HEADER + count * struct.calcsize(entry)
    if first > len(data):
        return 'the index of %d parts is cut' % count
    offsets = [struct.unpack_from(entry, data, at)[-1]
               for at in range(DATABASE_HEADER, first, struct.calcsize(entry))]
    if offsets != sorted(offsets) or (offsets and (offsets[0] < first or offsets[-1] > len(data))):
        return 'the offsets of its parts are out of order or outside the file'
    return None


def _refusal(name, size):
    if size > FILE_MAX:
        return 'too large, at most %d bytes' % FILE_MAX
    # the Palm takes the text after the first dot of the URL's path as the file type
    if name.count('.') != 1 or not name.replace('.', '').replace('-', '').replace('_', '').isalnum() \
            or not name.isascii():
        return 'name must be letters, digits, - and _ with one dot'
    return None


def _file(root, name):
    """The File of a name in the folder, None for what is not offered"""
    path = os.path.realpath(os.path.join(root, name))
    kind, mime = TYPES.get(os.path.splitext(name)[1].lower(), (None, None))
    if kind is None or not path.startswith(root + os.sep) or not os.path.isfile(path):
        return None
    try:
        size = os.path.getsize(path)
        refusal = _refusal(name, size)
        fault = database_fault(_read(path)) if mime == DATABASE_TYPE and refusal is None else None
    except OSError as error:
        fault = str(error)
    if fault:
        log.warning('  file %s left out: %s', name, fault)
        return None
    return File(name, path, size, kind, mime, refusal)


def _read(path):
    with open(path, 'rb') as content:
        return content.read()


def _names(root):
    try:
        return sorted(os.listdir(root), key=str.lower)
    except OSError:
        return []


def files():
    """The files of the folder, sorted by name"""
    root = os.path.realpath(settings.FILES)
    return [file for file in (_file(root, name) for name in _names(root)) if file]


def _requested(url):
    """(name, offset) of the file a URL names, the offset None for the whole file; None for other URLs"""
    host, path = pages.split_url(url)
    if host != pages.TEST_HOST:
        return None
    if path.startswith(PATH + '/') and path != PATH + '/':
        return unquote(path[len(PATH) + 1:]), None
    query = parse_qs(url.partition('?')[2])
    if path != PATH or 'file' not in query:
        return None
    offset = query.get('offset', ['0'])[0]
    return query['file'][0], int(offset) if offset.isdecimal() else 0


def _find(name):
    """The file of that name if it can be fetched. Only names found in the folder are used in a path"""
    root = os.path.realpath(settings.FILES)
    file = _file(root, name) if name in _names(root) else None
    return file if file and file.refusal is None else None


def file_response(url, extensions=()):
    """The reply with a file as it is, or with the piece at the offset the URL names (empty at the end of
    the file); None if the URL is not one of a file"""
    requested = _requested(url)
    if requested is None:
        return None
    name, offset = requested
    file = _find(name)
    if file is None:
        return pages.not_found(url).response
    data = _read(file.path)
    if offset is not None:
        data = data[offset:offset + activation.DOWNLOAD_CHUNK]
    log.info('  file %s, %d of %d bytes from offset %d', name, len(data), file.size, offset or 0)
    return ctp.native_page(data, [*extensions, (ctp.EXT_CONTENT_TYPE, file.mime.encode())],
                           url=url if offset is None else None)


def unasked_file(url, conversion, os41):
    """The reply with a file to a request for a page: Palm OS 4.1 stores it. None for other URLs and Palms"""
    if not os41:
        return None
    # after conversion 4 Palm OS 4.1 needs CompressedWith
    return file_response(url, [(ctp.EXT_COMPRESSED_WITH, bytes([ctp.CONV_NONE]))]
                         if conversion == ctp.CONV_BEST else [])


def _link(page, file, os41):
    if os41 and file.mime == DATABASE_TYPE:
        size = (file.size + KB - 1) // KB
        page.link(href='%s%s?file=%s&size=%d' % (DOWNLOADER, URL, file.name, size))
    else:
        page.link(href='%s/%s' % (URL, file.name), binary=not os41)
    page.text(file.name)
    page.end()


def _list_page(os41):
    page = cml.CML('Files')
    if not os41:
        page.text('Only a Palm i705 can store files. A Palm VIIx gets them and refuses them (Exg 1502).\n')
    offered = files()
    for file in offered:
        if file.refusal:
            page.text(file.name)
        else:
            _link(page, file, os41)
        page.text('\n%s, %d bytes\n' % (file.kind, file.size))
        if file.refusal:
            page.text('Not offered: %s\n' % file.refusal)
    if not offered:
        page.text('No files.\n')
    return page.finish()


def page(url, os41):
    """The list of files, or what a Palm that cannot store a file gets for it; None for other URLs"""
    if _requested(url) is not None:
        answer = cml.CML('Files')
        answer.text(NO_FILES)
        answer.link(href=URL)
        answer.text('List of files')
        answer.end()
        return pages.Page(answer.finish())
    host, path = pages.split_url(url)
    if host == pages.TEST_HOST and path.rstrip('/') == PATH:
        return pages.Page(_list_page(os41))
    return None
