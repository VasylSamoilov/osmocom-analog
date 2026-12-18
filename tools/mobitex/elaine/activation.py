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
"""
import hashlib, json, os, time

ACT_MAN = 0x000015
HPID = 0x7F
REQUEST, REPLY = 2, 3

# Grant status (3 bytes in the answer) and what Activate shows for it, as seen on the emulated Palm VIIx
# (docs/mobitex/activation-test-states.md). decide() sends 0, 4, 5 and 6; all can be sent for tests
# (spool/grant-test.txt). "Actv 20xx": the error number the Palm shows, then "Activation Failed".
GRANTED = 0             # takes the MAN, moves to it, opens the account page (MAN 0: "Invalid device ID", Actv 2011)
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

MAN_FIRST = int(os.environ.get('ELAINE_MAN_FIRST', '0x01B001'), 0)
# The DES key (ECB) the Palm VIIx (Palm OS 3.5) encrypts the identity block of its activation request with,
# and decrypts our answer with. The same in every unit.
ACT_KEY = '4032a0bd15b7f561'


def _des():
    from Crypto.Cipher import DES
    k = os.environ.get('ELAINE_ACT_KEY') or ACT_KEY
    if len(k) != 16:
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


def parse_request(pl, keys):
    """pl: the HPDATA payload from its time octets. Returns a dict, or raises ValueError."""
    des = _des()
    if des is None:
        raise ValueError('no activation key (ELAINE_ACT_KEY)')
    if len(pl) < 0x1D + 24 or pl[3] != HPID or pl[4] != REQUEST:
        raise ValueError('not an activation request (HPID %d, type %d)' % (pl[3], pl[4] if len(pl) > 4 else -1))
    r = {'preactivated': pl[0x1A] == 1, 'dev': pl[0x1B:0x1D], 'head': pl[5:0x1D]}
    ident = des.decrypt(pl[0x1D:0x1D + 24])
    r['id'] = ident[0:7]
    r['provider'] = ident[7:17]
    r['tail'] = ident[17:20]
    p = 0x1D + 24 + (0x40 if r['preactivated'] else 0)
    r['fields'] = None
    if len(pl) >= p + 8:
        n = int.from_bytes(pl[p + 2:p + 4], 'big') - 8
        sealed = pl[p + 8:p + 8 + n]
        if not keys:
            raise ValueError('registration data, but no key of ours (ELAINE_KEYS)')
        import palmsec
        _, plain = palmsec.open_request(keys, sealed)
        r['fields'] = plain.rstrip(b'\0').decode('latin-1').split('^')
        # the "Pre-activated" path (Activate's Options menu) sends only 4 fields and "1" in the fifth
        if len(r['fields']) >= 5 and r['fields'][4] == '1':
            r['preactivated'] = True
    return r


def build_reply(req, status, man):
    """The answer as an HPDATA payload from its time octets."""
    des = _des()
    plain = req['id'] + req['provider'] + req['tail'] + status.to_bytes(3, 'big') + man.to_bytes(3, 'big')
    plain += bytes(40 - len(plain))
    return bytes(3) + bytes([HPID, REPLY]) + req['head'] + des.encrypt(plain)


def decide(req, spool):
    """(grant status, MAN, account) for a request; updates the accounts."""
    acc = load_accounts(spool)
    dev = req['id'].hex()
    mine = acc.get(dev)
    f = req['fields']
    if req['preactivated'] or f is None or len(f) < 9:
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
    if len(pw) < 4:
        return UNABLE, 0, None
    if mine:
        man = mine['man']
    else:
        used = {a['man'] for a in acc.values()}
        man = MAN_FIRST
        while man in used:
            man += 1
    mine = {'man': man, 'user': user, 'pw_md5': hashlib.md5(pw.encode('latin-1')).hexdigest(),
            'activated': None, 'requested': time.strftime('%Y-%m-%d %H:%M:%S')}
    acc[dev] = mine
    save_accounts(spool, acc)
    return GRANTED, man, mine


def _test_entry(spool):
    """Test hook: spool/grant-test.txt, one entry a line, each request takes the first one:
      N          answer with grant status N (0 with the MAN of the real decision)
      man0       grant status 0 with MAN 0
      none       no answer at all (the Palm times out after 90 s)
      baddev     an answer for another device (the Palm ignores it and times out)
      return T   the base returns the request to the Palm with traffic state T (2..7), as the network
                 does with an MPAK it cannot deliver
    Missing or empty file: the real decision."""
    f = os.path.join(spool, 'grant-test.txt')
    try:
        lines = [l.strip() for l in open(f) if l.strip() and not l.startswith('#')]
    except FileNotFoundError:
        return None
    if not lines:
        return None
    with open(f, 'w') as out:
        out.write(''.join(l + '\n' for l in lines[1:]))
    return lines[0].split()


DEACT = 4               # the network's order to deactivate a unit (HPID 0x7F, type 4)


def deactivation(dev_id):
    """The HPDATA payload (from its time octets) that deactivates the unit with this 7-byte identity:
    type 4, the identity DES-encrypted with the activation key at packet byte 0x25."""
    return bytes(3) + bytes([HPID, DEACT]) + bytes(24) + _des().encrypt(dev_id + b'\0')


def deactivate_requests(spool):
    """spool/deactivate.txt: one MAN (hex) or user name a line, each sent once. Returns
    [(MAN, payload)]; the file is emptied."""
    f = os.path.join(spool, 'deactivate.txt')
    try:
        lines = [l.strip() for l in open(f) if l.strip() and not l.startswith('#')]
    except FileNotFoundError:
        return []
    if not lines:
        return []
    open(f, 'w').close()
    acc, out = load_accounts(spool), []
    for x in lines:
        hit = [(d, a) for d, a in acc.items()
               if a.get('user', '').lower() == x.lower() or ('%06X' % a['man']).lower() == x.lower().lstrip('0x').zfill(6)]
        if not hit:
            print('%s deactivate %r: no such account' % (time.strftime('%H:%M:%S'), x), flush=True)
            continue
        d, a = hit[0]
        print('%s deactivate %s (MAN %06X, device %s): order sent' % (time.strftime('%H:%M:%S'), a['user'], a['man'], d),
              flush=True)
        out.append((a['man'], deactivation(bytes.fromhex(d))))
    return out


def deactivated(sender, pl, spool):
    """The unit's answer to a deactivation (type 2, shorter than a request): mark its account."""
    ident = _des().decrypt(pl[0x1D:0x1D + 8]) if len(pl) >= 0x1D + 8 and _des() else b''
    acc = load_accounts(spool)
    for d, a in acc.items():
        if ident[:7] == bytes.fromhex(d):
            a['deactivated'] = time.strftime('%Y-%m-%d %H:%M:%S')
            save_accounts(spool, acc)
            print('  unit %s (MAN %06X) confirms: deactivated' % (a['user'], a['man']), flush=True)
            return
    print('  deactivation answer from MAN %06X for an unknown device %s' % (sender, ident.hex()), flush=True)


def handle(data, keys, spool):
    """A gateway datagram 0x40 | sender (3) | addressee (3) | payload. Returns the datagram to send back
    (0x40 | addressee (3) | sender (3) | payload) or None."""
    sender = int.from_bytes(data[1:4], 'big')
    dest = int.from_bytes(data[4:7], 'big')
    pl = data[7:]
    print('%s activation request from MAN=%06X to MAN=%06X, %d bytes: %s' % (
        time.strftime('%H:%M:%S'), sender, dest, len(pl), pl.hex()), flush=True)
    if dest != ACT_MAN:
        return None
    if len(pl) >= 5 and pl[3] == HPID and pl[4] == REQUEST and len(pl) < 0x1D + 24:
        deactivated(sender, pl, spool)
        return None
    try:
        req = parse_request(pl, keys)
    except ValueError as e:
        print('  not answered: %s' % e, flush=True)
        return None
    print('  device %s, provider %r, pre-activated %s' % (req['id'].hex(), req['provider'], req['preactivated']),
          flush=True)
    if req['fields'] is not None:
        f = req['fields']
        print('  %d fields, user names %s' % (len(f), f[-5:-2]), flush=True)
    status, man, a = decide(req, spool)
    t = _test_entry(spool)
    if t:
        print('  TEST from grant-test.txt: %s (instead of grant status %d)' % (' '.join(t), status), flush=True)
        if t[0] == 'none':
            return None
        if t[0] == 'return':
            ts = int(t[1], 0) if len(t) > 1 else 3
            return bytes([0x41]) + sender.to_bytes(3, 'big') + dest.to_bytes(3, 'big') + bytes([ts]) + pl
        if t[0] == 'man0':
            status, man = GRANTED, 0
        elif t[0] == 'baddev':
            req = dict(req, id=bytes(b ^ 0xFF for b in req['id']))
        else:
            status = int(t[0], 0)
            man = man if status == GRANTED else 0
    print('  grant status %d (%s), MAN %06X%s' % (status, GRANT_TEXT.get(status, 'Activation Failed'), man,
          ', user %s' % a['user'] if a else ''), flush=True)
    rsp = build_reply(req, status, man)
    if status == NEW_KEY:
        rsp += new_key_payload(keys)
    return bytes([0x40]) + sender.to_bytes(3, 'big') + ACT_MAN.to_bytes(3, 'big') + rsp


def new_key_payload(keys):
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
    return b'Key2' + bytes(60)


def page(url, spool):
    """The activation page (step 2): CML, or None when the URL is not one of ours."""
    import cml
    from urllib.parse import parse_qs
    q = parse_qs(url.split('?', 1)[1] if '?' in url else '', keep_blank_values=True)
    try:
        man = int(q.get('man', ['0'])[0] or 0)
    except ValueError:
        man = 0
    pw = q.get('pw', [''])[0]
    app = q.get('app', ['actv.appl'])[0]
    acc = load_accounts(spool)
    a = next(((d, x) for d, x in acc.items() if x['man'] == man), None)
    c = cml.CML('Activation')
    if a is None:
        print('  activation page: no account for MAN %06X' % man, flush=True)
        c.text('This unit is not known here (MAN %d). Please run Activate again.\n' % man)
        return c.finish()
    if a[1]['pw_md5'] != hashlib.md5(pw.encode('latin-1')).hexdigest():
        # a unit that comes back to finish (Complete Registration) sends no password: ask for it
        print('  activation page: MAN %06X, %s password' % (man, 'wrong' if pw else 'no'), flush=True)
        c.text(('Wrong password.\n' if pw else '') + 'Please enter the password you chose for user %s.\n' % a[1]['user'])
        c.form(url.split('?', 1)[0])
        c.hidden('man', str(man)); c.hidden('app', app)
        # a plain text field: a password field crashes the Palm inside Activate (Fatal Alert, NULL handle)
        c.input_text('pw', size=12, maxlength=31); c.br()
        c.submit('Continue')
        c.end()
        return c.finish()
    d, x = a
    x['activated'] = time.strftime('%Y-%m-%d %H:%M:%S')
    save_accounts(spool, acc)
    print('  activation page: MAN %06X, user %s' % (man, x['user']), flush=True)
    c.text('Your unit is activated.\n\nUser name: %s\nMAN: %d\n\n' % (x['user'], man))
    # palmcall: runs the application with the parameters (sysAppLaunchCmdURLParams) while Activate's
    # own screen stays up; Activate takes the user name up to the '&' and then closes itself.
    c.link(href='palmcall:%s?usrnm=%s&' % (app, x['user'])); c.text('Finish'); c.end(); c.br()
    return c.finish()
