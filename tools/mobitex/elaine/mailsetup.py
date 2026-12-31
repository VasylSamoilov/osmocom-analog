"""The mail settings of a Palm i705, as a database the Palm downloads and MultiMail imports.

MultiMail looks for the database __MMDevice each time it starts, stores its records as account settings and
deletes it. Records 0 to 2 are the e-mail address, user name and password of the Palm.com account, records 3
to 5 the address, user name and password of the Business account; each is a string ending in a zero byte. An
empty record empties its setting. The passwords are empty: only their MD5 is known here, and MultiMail gives
them to our gateway alone (mmgateway.py), which knows the Palm by its MAN."""
import struct

import ctp
import mailstore
import mmgateway
import settings

PATH = 'mmdevice.pdb'                       # on the test host; the Palm takes the file type from the name
CONTENT_TYPE = b'application/vnd.palm'
NAME = b'__MMDevice'
TYPE = CREATOR = b'asc3'                    # MultiMail
VERSION = 0x400                             # MultiMail deletes any other version unread
BUSINESS_HOST = 'business.'                 # in front of our domain: the domain of the Business mailboxes
# name, attributes, version, dates, ids, type, creator, seeds, number of records
HEADER = '>32sHHIIIIII4s4sIIH'
DATE = 3092515200                           # creation and modification: 2001-12-29, in seconds since 1904
RECORD_DIRTY = 0x40


def palm_database(name, attributes, version, db_type, creator, records):
    """The image of a Palm record database"""
    head = struct.pack(HEADER, name, attributes, version, DATE, DATE, 0, 0, 0, 0, db_type, creator, 0, 0,
                       len(records))
    index, body = b'', b''
    start = len(head) + 8 * len(records) + 2    # 8 bytes of index per record, then 2 bytes of padding
    for number, record in enumerate(records, 1):
        index += struct.pack('>IB3s', start + len(body), RECORD_DIRTY, number.to_bytes(3, 'big'))
        body += record
    return head + index + b'\0\0' + body


def database(user, domain):
    """The Palm database file with the e-mail address and the user name of both accounts, in the form Palm's
    own setup program writes them. Without a user name the Palm does not fetch the mail of a new mail
    notice."""
    texts = []
    for each in (domain, BUSINESS_HOST + domain):
        texts += ['%s@%s' % (user, each), '%s//%s' % (user, each), '']
    records = [text.encode('latin-1') + b'\0' for text in texts]
    return palm_database(NAME, 0, VERSION, TYPE, CREATOR, records)


def answer(man, conversion):
    """The reply to a request for the settings of the unit with this MAN"""
    account = mailstore.account_of(man)
    if not account:
        return ctp.url_error('This unit has no account here.')
    mmgateway.add_unit(man)
    # after conversion 4 Palm OS 4.1 needs CompressedWith; older versions cannot skip it
    extensions = [(ctp.EXT_COMPRESSED_WITH, bytes([ctp.CONV_NONE]))] if conversion == ctp.CONV_BEST else []
    extensions.append((ctp.EXT_CONTENT_TYPE, CONTENT_TYPE))
    return ctp.native_page(database(account['user'], settings.DOMAIN), extensions)
