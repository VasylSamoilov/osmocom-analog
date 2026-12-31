#!/usr/bin/env python3
"""Activation server next to Elaine: gives a Palm VII/VIIx that has no MAN yet its MAN and a user name,
the way the Palm's own Activate application asks for them.

Two steps:
1. A request as HPDATA (HPID 0x7F) from a temporary MAN (0x20..0x2F) to the activation MAN (0x000015),
   passed on by the base's gateway as is (gateway.c, datagrams starting 0x40). It carries the device
   identity, encrypted with the activation key (DES, ELAINE_ACT_KEY), and the registration data
   (contact, billing, three user names, a password), encrypted like an https request (palmsec.py, our
   key in ELAINE_KEYS). The answer grants a MAN or gives a reason (grant status) why not.
2. The Palm, now on its new MAN, opens https://.../cgi-bin/activation.cgi?man=<MAN>&pw=<password>&app=...
   through the proxy (Elaine). The page links to palmcall:<app>?usrnm=<user name>&, which hands the
   user name back to Activate.

Accounts: spool/accounts.json, by device identity: MAN, user name, MD5 of the password (what the
Palm sends with its mail requests). The same device gets the same MAN again.
Test: spool/grant-test.txt makes the next requests get chosen answers (see _test_entry).
Env: ELAINE_ACT_KEY (hex, 8 bytes; default: the Palm VIIx's built-in activation key), ELAINE_MAN_FIRST
(first MAN handed out, default 0x01B001).
Command: activation.py prc MAN USER DOMAIN FILE writes the application a Palm i705 downloads as a file.
"""
import dataclasses
import hashlib
import json
import os
import struct
import sys
import time
from dataclasses import dataclass
from typing import List, Optional
from urllib.parse import parse_qs

ACT_MAN = 0x000015
HPID = 0x7F
REQUEST, REPLY = 2, 3
GW_ACTIVATION = 0x40          # a gateway datagram of the activation MAN, both ways
GW_RETURN = 0x41              # to the base: give the request back to the Palm as not delivered
GW_HEADER = 7                 # type, sender (3), addressee (3)
MAN_BYTES = 3

# The HPDATA payload, counted from its time octets
TIME_OCTETS = 3
AT_HPID, AT_TYPE = 3, 4
AT_HEAD = 5                   # the request's header, sent back in the answer
AT_PREACTIVATED = 0x1A        # 1: the unit is pre-activated
AT_DEV = 0x1B                 # 2 bytes
AT_IDENT = 0x1D               # the identity block, DES-encrypted
IDENT_LEN = 24
REQUEST_MIN = AT_IDENT + IDENT_LEN
PREACTIVATED_EXTRA = 0x40     # a pre-activated unit's request has this much more before the registration
REG_HEADER = 8                # the registration data's header
REG_TYPE_AT = 0               # its type (2 bytes)
REG_LENGTH_AT = 2             # its length (2 bytes), the header included
# Type of the registration data of a Palm i705 (Palm OS 4.1) activated with the key from the web
# registration: a fixed block with no fields (the user registered on the web).
REG_KEY_ACTIVATED = 3
KEY_USER_FORMAT = 'palm%06x'  # user name of a unit activated with a key, from its MAN
# The identity block, decrypted
ID_LEN, PROVIDER_LEN, TAIL_LEN = 7, 10, 3
REPLY_PLAIN_LEN = 40          # the answer's DES block: identity, provider, tail, grant status, MAN, zeros
STATUS_BYTES = 3
DEACT_ZEROS = 24              # a deactivation order: zeros up to the identity at packet byte 0x25
DEACT_ANSWER_IDENT = 8        # the identity block of the unit's answer to it

# The registration fields, '^'-separated: ... three user names, the password, one more
FIELDS_MIN = 9
FIELD_PREACTIVATED = 4        # "1" here: the "Pre-activated" path (Activate's Options menu)
PASSWORD_MIN = 4

# Grant status (3 bytes in the answer) and what Activate shows for it, as seen on the emulated Palm VIIx
# (docs/mobitex/activation-test-states.md). decide() sends 0, 4, 5 and 6; all can be sent for tests
# (spool/grant-test.txt). "Actv 20xx": the error number the Palm shows, then "Activation Failed".
GRANTED = 0             # takes the MAN, moves to it, opens the account page
                        # (MAN 0: "Invalid device ID", Actv 2011)
UNABLE = 4              # "Unable to Activate" (Check Info / Try Again / Cancel)
DUPLICATE_USER = 5      # "Duplicate Username": three new names, sends again
NOT_REGISTERED = 6      # "Need To Register", back to the Welcome screen
INVALID_CORP_ACCOUNT = 7    # "Invalid Corp Acct Number", back to the billing entries
UNABLE_2 = 8            # "Unable to Activate", as 4
FAILED = 9              # "cannot be activated because it has the same ID as another handheld" (Actv 2006)
CARD_REFUSED = 10       # "Credit Card Verification Failure", back to the billing entries
FAILED_11 = 11          # "The device has never been registered" (Actv 2008)
NEW_KEY = 41            # a new server key follows, signed with a key we do not have; ours is refused:
                        # "The security key could not be updated" (Actv 2012)
FAILED_42 = 42          # "Security Error" (Actv 200A)
INVALID_PROMOTION = 60  # "Invalid Promotion Name", back to the billing entries
INVALID_PROMOTION_2 = 61    # as 60
FAILED_9999 = 9999      # "Developer Alert Error" (Actv 200D)
# any other value: "Invalid Registration Response" (Actv 201C)
GRANT_TEXT = {GRANTED: 'granted', UNABLE: 'Unable to Activate', DUPLICATE_USER: 'Duplicate Username',
              NOT_REGISTERED: 'Need To Register', INVALID_CORP_ACCOUNT: 'Invalid Corp Acct Number',
              UNABLE_2: 'Unable to Activate', FAILED: 'Activation Failed',
              CARD_REFUSED: 'Credit Card Verification Failure', FAILED_11: 'Activation Failed',
              NEW_KEY: 'new security key follows', FAILED_42: 'Activation Failed',
              INVALID_PROMOTION: 'Invalid Promotion Name', INVALID_PROMOTION_2: 'Invalid Promotion Name',
              FAILED_9999: 'Activation Failed'}
RETURN_STATE_DEFAULT = 3      # the traffic state of a request given back for "return" (grant-test.txt)
DUMMY_KEY = b'Key2' + bytes(60)

MAN_FIRST = int(os.environ.get('ELAINE_MAN_FIRST', '0x01B001'), 0)
# The DES key (ECB) the Palm VIIx (Palm OS 3.5) encrypts the identity block of its activation request with,
# and decrypts our answer with. The same in every unit.
ACT_KEY = '4032a0bd15b7f561'
ACT_KEY_HEX_LEN = 16


@dataclass
class Request:
    """An activation request"""
    preactivated: bool
    dev: bytes                  # 2 bytes of the header
    head: bytes                 # the header, sent back in the answer
    id: bytes = b''             # the device identity (7 bytes)
    provider: bytes = b''
    tail: bytes = b''
    fields: Optional[List[str]] = None  # the registration data; None when the request has none
    key_activated: bool = False         # a Palm i705 that was given its activation key on the web


def _des():
    from Crypto.Cipher import DES
    k = os.environ.get('ELAINE_ACT_KEY') or ACT_KEY
    if len(k) != ACT_KEY_HEX_LEN:
        return None
    return DES.new(bytes.fromhex(k), DES.MODE_ECB)


def _accounts_file(spool):
    return os.path.join(spool, 'accounts.json')


def load_accounts(spool):
    try:
        with open(_accounts_file(spool)) as f:
            return json.load(f)
    except FileNotFoundError:
        return {}


def save_accounts(spool, acc):
    os.makedirs(spool, exist_ok=True)
    tmp = _accounts_file(spool) + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(acc, f, indent=1, sort_keys=True)
    os.replace(tmp, _accounts_file(spool))


def _registration(pl, at, keys):
    """The registration fields at offset at of the payload (opened with our key)"""
    n = int.from_bytes(pl[at + REG_LENGTH_AT:at + REG_LENGTH_AT + 2], 'big') - REG_HEADER
    sealed = pl[at + REG_HEADER:at + REG_HEADER + n]
    if not keys:
        raise ValueError('registration data, but no key of ours (ELAINE_KEYS)')
    import palmsec
    _, plain = palmsec.open_request(keys, sealed)
    return plain.rstrip(b'\0').decode('latin-1').split('^')


def parse_request(pl, keys):
    """pl: the HPDATA payload from its time octets. Returns a Request, or raises ValueError."""
    des = _des()
    if des is None:
        raise ValueError('no activation key (ELAINE_ACT_KEY)')
    if len(pl) < REQUEST_MIN or pl[AT_HPID] != HPID or pl[AT_TYPE] != REQUEST:
        raise ValueError('not an activation request (HPID %d, type %d)'
                         % (pl[AT_HPID], pl[AT_TYPE] if len(pl) > AT_TYPE else -1))
    r = Request(preactivated=pl[AT_PREACTIVATED] == 1, dev=pl[AT_DEV:AT_IDENT], head=pl[AT_HEAD:AT_IDENT])
    ident = des.decrypt(pl[AT_IDENT:AT_IDENT + IDENT_LEN])
    r.id = ident[0:ID_LEN]
    r.provider = ident[ID_LEN:ID_LEN + PROVIDER_LEN]
    r.tail = ident[ID_LEN + PROVIDER_LEN:ID_LEN + PROVIDER_LEN + TAIL_LEN]
    at = REQUEST_MIN + (PREACTIVATED_EXTRA if r.preactivated else 0)
    if len(pl) >= at + REG_HEADER and int.from_bytes(pl[at + REG_TYPE_AT:at + REG_TYPE_AT + 2], 'big') \
            == REG_KEY_ACTIVATED:
        r.key_activated = True
    elif len(pl) >= at + REG_HEADER:
        r.fields = _registration(pl, at, keys)
        # the "Pre-activated" path sends only 4 fields and "1" in the fifth
        if len(r.fields) > FIELD_PREACTIVATED and r.fields[FIELD_PREACTIVATED] == '1':
            r.preactivated = True
    return r


def build_reply(req, status, man):
    """The answer as an HPDATA payload from its time octets."""
    des = _des()
    plain = req.id + req.provider + req.tail + status.to_bytes(STATUS_BYTES, 'big') \
        + man.to_bytes(MAN_BYTES, 'big')
    plain += bytes(REPLY_PLAIN_LEN - len(plain))
    return bytes(TIME_OCTETS) + bytes([HPID, REPLY]) + req.head + des.encrypt(plain)


def _new_man(acc):
    """The first MAN from MAN_FIRST that no account has"""
    used = {a['man'] for a in acc.values()}
    man = MAN_FIRST
    while man in used:
        man += 1
    return man


def decide(req, spool):
    """(grant status, MAN, account) for a request; updates the accounts."""
    acc = load_accounts(spool)
    dev = req.id.hex()
    mine = acc.get(dev)
    f = req.fields
    if req.key_activated:
        # the key proves the web registration: a new unit gets a MAN and a user name made from it
        if not mine:
            man = _new_man(acc)
            mine = {'man': man, 'user': KEY_USER_FORMAT % man, 'pw_md5': None, 'activated': None,
                    'requested': time.strftime('%Y-%m-%d %H:%M:%S')}
            acc[dev] = mine
            save_accounts(spool, acc)
        return GRANTED, mine['man'], mine
    if req.preactivated or f is None or len(f) < FIELDS_MIN:
        # pre-activated: only a unit we already know
        if mine:
            return GRANTED, mine['man'], mine
        return NOT_REGISTERED, 0, None
    names = [n for n in (x.strip().lower() for x in f[-5:-2]) if n]
    pw = f[-2]
    taken = {a['user'] for d, a in acc.items() if d != dev}
    user = next((n for n in names if n not in taken), None)
    if user is None:
        return DUPLICATE_USER, 0, None
    if len(pw) < PASSWORD_MIN:
        return UNABLE, 0, None
    man = mine['man'] if mine else _new_man(acc)
    mine = {'man': man, 'user': user, 'pw_md5': hashlib.md5(pw.encode('latin-1')).hexdigest(),
            'activated': None, 'requested': time.strftime('%Y-%m-%d %H:%M:%S')}
    acc[dev] = mine
    save_accounts(spool, acc)
    return GRANTED, man, mine


def _entries(path):
    """The lines of a spool file that are not empty or comments; [] when there is none"""
    try:
        with open(path) as f:
            return [line.strip() for line in f if line.strip() and not line.startswith('#')]
    except FileNotFoundError:
        return []


def _test_entry(spool):
    """Test hook: spool/grant-test.txt, one entry a line, each request takes the first one:
      N          answer with grant status N (0 with the MAN of the real decision)
      man0       grant status 0 with MAN 0
      none       no answer at all (the Palm times out after 90 s)
      baddev     an answer for another device (the Palm ignores it and times out)
      return T   the base returns the request to the Palm with traffic state T (2..7), as the network
                 does with an MPAK it cannot deliver
    Missing or empty file: the real decision."""
    path = os.path.join(spool, 'grant-test.txt')
    lines = _entries(path)
    if not lines:
        return None
    with open(path, 'w') as out:
        out.write(''.join(line + '\n' for line in lines[1:]))
    return lines[0].split()


DEACT = 4               # the network's order to deactivate a unit (HPID 0x7F, type 4)


def deactivation(dev_id):
    """The HPDATA payload (from its time octets) that deactivates the unit with this 7-byte identity:
    type 4, the identity DES-encrypted with the activation key at packet byte 0x25."""
    return bytes(TIME_OCTETS) + bytes([HPID, DEACT]) + bytes(DEACT_ZEROS) + _des().encrypt(dev_id + b'\0')


def _matches(account, entry):
    """A deactivate.txt line names this account: its user name or its MAN (hex)"""
    return account.get('user', '').lower() == entry.lower() \
        or ('%06X' % account['man']).lower() == entry.lower().lstrip('0x').zfill(MAN_BYTES * 2)


def deactivate_requests(spool):
    """spool/deactivate.txt: one MAN (hex) or user name a line, each sent once. Returns
    [(MAN, payload)]; the file is emptied."""
    path = os.path.join(spool, 'deactivate.txt')
    lines = _entries(path)
    if not lines:
        return []
    with open(path, 'w'):
        pass
    acc, out = load_accounts(spool), []
    for x in lines:
        hit = [(d, a) for d, a in acc.items() if _matches(a, x)]
        if not hit:
            print('%s deactivate %r: no such account' % (time.strftime('%H:%M:%S'), x), flush=True)
            continue
        d, a = hit[0]
        print('%s deactivate %s (MAN %06X, device %s): order sent'
              % (time.strftime('%H:%M:%S'), a['user'], a['man'], d), flush=True)
        out.append((a['man'], deactivation(bytes.fromhex(d))))
    return out


def deactivated(sender, pl, spool):
    """The unit's answer to a deactivation (type 2, shorter than a request): mark its account."""
    end = AT_IDENT + DEACT_ANSWER_IDENT
    ident = _des().decrypt(pl[AT_IDENT:end]) if len(pl) >= end and _des() else b''
    acc = load_accounts(spool)
    for d, a in acc.items():
        if ident[:ID_LEN] == bytes.fromhex(d):
            a['deactivated'] = time.strftime('%Y-%m-%d %H:%M:%S')
            save_accounts(spool, acc)
            print('  unit %s (MAN %06X) confirms: deactivated' % (a['user'], a['man']), flush=True)
            return
    print('  deactivation answer from MAN %06X for an unknown device %s' % (sender, ident.hex()), flush=True)


def _apply_test(test, req, status, man):
    """A grant-test.txt entry over the real decision: (request, status, MAN)"""
    if test[0] == 'man0':
        return req, GRANTED, 0
    if test[0] == 'baddev':
        return dataclasses.replace(req, id=bytes(b ^ 0xFF for b in req.id)), status, man
    status = int(test[0], 0)
    return req, status, man if status == GRANTED else 0


def handle(data, keys, spool):
    """A gateway datagram 0x40 | sender (3) | addressee (3) | payload. Returns the datagram to send back
    (0x40 | addressee (3) | sender (3) | payload) or None."""
    sender = int.from_bytes(data[1:1 + MAN_BYTES], 'big')
    dest = int.from_bytes(data[1 + MAN_BYTES:GW_HEADER], 'big')
    pl = data[GW_HEADER:]
    print('%s activation request from MAN=%06X to MAN=%06X, %d bytes: %s' % (
        time.strftime('%H:%M:%S'), sender, dest, len(pl), pl.hex()), flush=True)
    if dest != ACT_MAN:
        return None
    if len(pl) > AT_TYPE and pl[AT_HPID] == HPID and pl[AT_TYPE] == REQUEST and len(pl) < REQUEST_MIN:
        deactivated(sender, pl, spool)
        return None
    try:
        req = parse_request(pl, keys)
    except ValueError as e:
        print('  not answered: %s' % e, flush=True)
        return None
    print('  device %s, provider %r, pre-activated %s' % (req.id.hex(), req.provider, req.preactivated),
          flush=True)
    if req.fields is not None:
        print('  %d fields, user names %s' % (len(req.fields), req.fields[-5:-2]), flush=True)
    status, man, a = decide(req, spool)
    test = _test_entry(spool)
    if test:
        print('  TEST from grant-test.txt: %s (instead of grant status %d)' % (' '.join(test), status),
              flush=True)
        if test[0] == 'none':
            return None
        if test[0] == 'return':
            state = int(test[1], 0) if len(test) > 1 else RETURN_STATE_DEFAULT
            return bytes([GW_RETURN]) + sender.to_bytes(MAN_BYTES, 'big') + dest.to_bytes(MAN_BYTES, 'big') \
                + bytes([state]) + pl
        req, status, man = _apply_test(test, req, status, man)
    print('  grant status %d (%s), MAN %06X%s' % (status, GRANT_TEXT.get(status, 'Activation Failed'), man,
          ', user %s' % a['user'] if a else ''), flush=True)
    rsp = build_reply(req, status, man)
    if status == NEW_KEY:
        rsp += new_key_payload(keys)
    return bytes([GW_ACTIVATION]) + sender.to_bytes(MAN_BYTES, 'big') + ACT_MAN.to_bytes(MAN_BYTES, 'big') \
        + rsp


def new_key_payload(_keys):
    """The grant-41 trailer: a pre-signed server-key payload (ELAINE_SIGNED_KEY), a 90-byte blob produced
    offline by `palmsign.py presign` with our auth private key. A unit provisioned with our auth public
    key accepts it over the air. Pre-signing it keeps the auth private key off the running proxy. Without the
    blob, send the dummy the Palm rejects (over-the-air key change then needs HotSync)."""
    path = os.environ.get('ELAINE_SIGNED_KEY')
    if path and os.path.exists(path):
        with open(path, 'rb') as f:
            payload = f.read()
        print('  grant status 41: pushing pre-signed server key (%d bytes from %s)' % (len(payload), path),
              flush=True)
        return payload
    print('  grant status 41 with a dummy key: the Palm cannot accept it (no ELAINE_SIGNED_KEY)', flush=True)
    return DUMMY_KEY


def _password_page(c, url, man, app, user, pw):
    """A unit that comes back to finish (Complete Registration) sends no password: ask for it"""
    print('  activation page: MAN %06X, %s password' % (man, 'wrong' if pw else 'no'), flush=True)
    c.text(('Wrong password.\n' if pw else '') + 'Please enter the password you chose for user %s.\n' % user)
    c.form(url.split('?', 1)[0])
    c.hidden('man', str(man))
    c.hidden('app', app)
    # a plain text field: a password field crashes the Palm inside Activate (Fatal Alert, NULL handle)
    c.input_text('pw', size=12, maxlength=31)
    c.br()
    c.submit('Continue')
    c.end()
    return c.finish()


def page(url, spool):
    """The activation page (step 2): CML, or None when the URL is not one of ours."""
    import cml
    q = parse_qs(url.split('?', 1)[1] if '?' in url else '', keep_blank_values=True)
    try:
        man = int(q.get('man', ['0'])[0] or 0)
    except ValueError:
        man = 0
    pw = q.get('pw', [''])[0]
    app = q.get('app', ['actv.appl'])[0]
    acc = load_accounts(spool)
    account = next((x for x in acc.values() if x['man'] == man), None)
    c = cml.CML('Activation')
    if account is None:
        print('  activation page: no account for MAN %06X' % man, flush=True)
        c.text('This unit is not known here (MAN %d). Please run Activate again.\n' % man)
        return c.finish()
    if account['pw_md5'] != hashlib.md5(pw.encode('latin-1')).hexdigest():
        return _password_page(c, url, man, app, account['user'], pw)
    account['activated'] = time.strftime('%Y-%m-%d %H:%M:%S')
    save_accounts(spool, acc)
    print('  activation page: MAN %06X, user %s' % (man, account['user']), flush=True)
    c.text('Your unit is activated.\n\nUser name: %s\nMAN: %d\n\n' % (account['user'], man))
    # palmcall: runs the application with the parameters (sysAppLaunchCmdURLParams) while Activate's
    # own screen stays up; Activate takes the user name up to the '&' and then closes itself.
    c.link(href='palmcall:%s?usrnm=%s&' % (app, account['user']))
    c.text('Finish')
    c.end()
    c.br()
    return c.finish()


# Palm i705, after the grant: Activate downloads "additional activation components" from
# http://<host>/PrcDL?...&offset=<bytes so far> (conversion 3), expands the whole download with LZ77
# (at most 50000 bytes expanded, under 64 KB compressed), installs it as one database and runs the
# application of type 'appl', creator 'gafu', in it with launch code 0x8007 and no globals, then
# deletes it. The parameter block holds at +8 a pointer to a 1024-byte buffer. The application writes
# "<user id>\n<e-mail address>\n" into it (both line ends within the first 512 bytes) and returns 0;
# further lines are ignored. Activate pads the user id (at most 17 characters) to 16 digits and
# stores its two 8-digit decimal halves as the two longs of NV preference 'sofp' 'SP' (both 0 is an
# error), and the address as 'skyw' 'EM'; the unit is then activated. Return 1 cancels, any other
# value is an error.
DOWNLOAD_PATH = 'PrcDL'
DOWNLOAD_CHUNK = 4096         # a response of exactly this many bytes makes Activate ask for the next one
DOWNLOAD_OFFSET_MASK = 0xFFFF # the offset is a signed 16-bit count on the Palm
DOWNLOAD_NAME = 'Activation Download'
DOWNLOAD_LAUNCH = 0x8007
DOWNLOAD_CODE_BYTES = 178     # the application's code, before its text and the databases
PRC_ATTRIBUTES = 0x0001       # dmHdrAttrResDB
PRC_VERSION = 1
PRC_DATE = 0xB0000000         # seconds since 1904, any date
PRC_HEADER = '>32sHHIIIIII4s4sIIH'
PRC_ENTRY = '>4sHI'
PRC_ENTRY_BYTES = 10
PRC_GAP = 2                   # the two bytes after the resource list

# After the application has returned 0, Activate launches the Wireless panel with code 0x8007: the panel takes
# its settings from the database WirelessPanelSetup, if there is one, and switches the radio accordingly.
WIRELESS_NAME = b'WirelessPanelSetup'
WIRELESS_TYPE, WIRELESS_CREATOR = b'WLSP', b'wlsp'
WIRELESS_ATTRIBUTES = 0x0008  # dmHdrAttrBackup, as the panel itself sets it
WIRELESS_RECORD = '>HHBBBB84x'    # version, mode, start hour and minute, end hour and minute of "Scheduled"
WIRELESS_ALWAYS_ON = 1        # mode: 0 Always Off, 1 Always On, 2 Scheduled


def _download_code(user_id, email, databases):
    """68000 code of the downloaded application, entered with no arguments: it takes its launch code
    and parameter block from SysAppStartup, and SysAppExit closes its database. On DOWNLOAD_LAUNCH it
    copies the text after the code (NUL included) to the buffer the parameter block points to at +8 and
    installs each of databases, a list of database images, in place of a database of that name. It returns 0
    also when a database could not be installed."""
    text = ('%s\n%s\n' % (user_id, email)).encode('latin-1') + b'\0'
    text += bytes(len(text) % 2)          # what follows has to start at an even address
    # after the text, for each database: its length (2 bytes), its image, a zero byte if the length is odd;
    # a length of 0 ends the list
    images = b''.join(struct.pack('>H', len(image)) + image + bytes(len(image) % 2) for image in databases)
    # an image is copied to a memory chunk of its own: its last record is as long as the chunk's end allows
    # a pc-relative offset counts from the instruction's second word, at 60 where the list is used
    return bytes.fromhex(
        '4E56FFF4'                        # link   a6, #-12
        + '486EFFF4'                      # pea    -12(a6): the globals
        + '486EFFF8'                      # pea    -8(a6): the globals of the caller
        + '486EFFFC'                      # pea    -4(a6): SysAppInfoType
        + '4E4FA08F'                      # trap   #15, SysAppStartup
        + '4FEF000C'                      # lea    12(a7), a7
        + '4A40'                          # tst.w  d0
        + '66000092'                      # bne.w  the end: it could not start
        + '206EFFFC'                      # movea.l -4(a6), a0
        + '0C50%04X' % DOWNLOAD_LAUNCH    # cmpi.w #launch, (a0): the launch code
        + '6670'                          # bne.b  the exit
        + '20680002'                      # movea.l 2(a0), a0: the parameter block
        + '22680008'                      # movea.l 8(a0), a1: the buffer
        + '41FA0080'                      # lea    text(pc), a0
        + '12D8'                          # move.b (a0)+, (a1)+
        + '66FC'                          # bne.b  back, up to the NUL
        + '2F0A'                          # move.l a2, -(a7)
        + '45FA%04X' % (DOWNLOAD_CODE_BYTES + len(text) - 60)  # lea list(pc), a2
        + '4A5A'                          # tst.w  (a2)+: the next database, a2 at its image
        + '6754'                          # beq.b  the end of the list
        + '2F0A'                          # move.l a2, -(a7): the image starts with the database's name
        + '4267'                          # clr.w  -(a7): card 0
        + '4E4FA045'                      # trap   #15, DmFindDatabase
        + '5C8F'                          # addq.l #6, a7
        + '4A80'                          # tst.l  d0
        + '670A'                          # beq.b  over the deletion
        + '2F00'                          # move.l d0, -(a7)
        + '4267'                          # clr.w  -(a7)
        + '4E4FA042'                      # trap   #15, DmDeleteDatabase
        + '5C8F'                          # addq.l #6, a7
        + '3F2AFFFE'                      # move.w -2(a2), -(a7): the length, low word
        + '4267'                          # clr.w  -(a7): high word
        + '4E4FA013'                      # trap   #15, MemPtrNew
        + '588F'                          # addq.l #4, a7
        + '2008'                          # move.l a0, d0
        + '671E'                          # beq.b  over the installation: no memory
        + '2F08'                          # move.l a0, -(a7): the chunk, for the last two calls
        + '3F2AFFFE'                      # move.w -2(a2), -(a7): the length, low word
        + '4267'                          # clr.w  -(a7): high word
        + '2F0A'                          # move.l a2, -(a7)
        + '2F08'                          # move.l a0, -(a7)
        + '4E4FA026'                      # trap   #15, MemMove
        + '4FEF000C'                      # lea    12(a7), a7
        + '4E4FA07F'                      # trap   #15, DmCreateDatabaseFromImage
        + '4E4FA012'                      # trap   #15, MemChunkFree
        + '588F'                          # addq.l #4, a7
        + '302AFFFE'                      # move.w -2(a2), d0
        + '5240'                          # addq.w #1, d0
        + '0240FFFE'                      # andi.w #-2, d0: the length, rounded up to an even number
        + 'D4C0'                          # adda.w d0, a2
        + '60A8'                          # bra.b  to the next database
        + '245F'                          # movea.l (a7)+, a2: the end of the list
        + '2F2EFFF4'                      # move.l -12(a6), -(a7): the exit
        + '2F2EFFF8'                      # move.l -8(a6), -(a7)
        + '2F2EFFFC'                      # move.l -4(a6), -(a7)
        + '4E4FA090'                      # trap   #15, SysAppExit
        + '4FEF000C'                      # lea    12(a7), a7
        + '7000'                          # moveq  #0, d0
        + '4E5E'                          # unlk   a6: the end
        + '4E75') + text + images + bytes(2)  # rts


def _prc(name, db_type, creator, resources):
    """A resource database image: header, resource list, then the resources' bytes"""
    head = struct.pack(PRC_HEADER, name.encode('latin-1'), PRC_ATTRIBUTES, PRC_VERSION,
                                     PRC_DATE, PRC_DATE, 0, 0, 0, 0, db_type, creator, 0, 0, len(resources))
    offset = len(head) + PRC_ENTRY_BYTES * len(resources) + PRC_GAP
    entries, data = b'', b''
    for rtype, rid, body in resources:
        entries += struct.pack(PRC_ENTRY, rtype, rid, offset + len(data))
        data += body
    return head + entries + bytes(PRC_GAP) + data


def wireless_settings():
    """The settings of the Wireless panel, as a database image: Always On, with the panel's default times"""
    import mailsetup
    record = struct.pack(WIRELESS_RECORD, 1, WIRELESS_ALWAYS_ON, 8, 0, 20, 0)
    return mailsetup.palm_database(WIRELESS_NAME, WIRELESS_ATTRIBUTES, 0, WIRELESS_TYPE, WIRELESS_CREATOR,
                                   [record])


def download_application(man, user, domain):
    """The application (a PRC file image) a Palm i705 with this MAN downloads and runs"""
    import mailsetup
    databases = [mailsetup.database(user, domain), wireless_settings()]
    code = _download_code(man, '%s@%s' % (user, domain), databases)
    return _prc(DOWNLOAD_NAME, b'appl', b'gafu', [(b'code', 1, code)])


def download(man, url, spool, domain):
    """The part of the i705 download that url asks for (its offset), or None when MAN man has no
    account here. The user id is the MAN in decimal, the address <user name>@domain; the mail settings
    (mailsetup.py) and the setting Always On of the radio come with it."""
    import lz77
    import mmgateway
    account = next((a for a in load_accounts(spool).values() if a['man'] == man), None)
    if account is None:
        print('  activation download: no account for MAN %06X' % man, flush=True)
        return None
    q = parse_qs(url.split('?', 1)[1] if '?' in url else '')
    try:
        offset = int(q.get('offset', ['0'])[0]) & DOWNLOAD_OFFSET_MASK
    except ValueError:
        offset = 0
    email = '%s@%s' % (account['user'], domain)
    mmgateway.add_unit(man)
    blob = lz77.compress(download_application(man, account['user'], domain))
    print('  activation download: MAN %06X, user id %d, %s, %d bytes from offset %d'
          % (man, man, email, len(blob), offset), flush=True)
    return blob[offset:offset + DOWNLOAD_CHUNK]


def main(arguments):
    try:
        command, man, user, domain, path = arguments
    except ValueError:
        command = None
    if command != 'prc':
        sys.exit('usage: activation.py prc MAN USER DOMAIN FILE')
    with open(path, 'wb') as out:
        out.write(download_application(int(man, 16), user, domain))


if __name__ == '__main__':
    main(sys.argv[1:])
