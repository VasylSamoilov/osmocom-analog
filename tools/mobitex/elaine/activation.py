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
Env: ELAINE_ACT_KEY (hex, 8 bytes; default: the Palm VIIx's built-in activation key), ELAINE_MAN_FIRST
(first MAN handed out, default 0x01B001).
"""
import hashlib, json, os, time

ACT_MAN = 0x000015
HPID = 0x7F
REQUEST, REPLY = 2, 3

# grant status (3 bytes) and what the Palm shows for it
GRANTED = 0
UNABLE = 4              # "Unable to Activate" (check the entries, try again)
DUPLICATE_USER = 5      # "Duplicate Username": the Palm suggests three new names and sends again
NOT_REGISTERED = 6      # "Need To Register" (a pre-activated unit we do not know)
FAILED = 9              # "Activation Failed"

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
    if f is None or len(f) < 9:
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
    print('  grant status %d, MAN %06X%s' % (status, man, ', user %s' % a['user'] if a else ''), flush=True)
    rsp = build_reply(req, status, man)
    return bytes([0x40]) + sender.to_bytes(3, 'big') + ACT_MAN.to_bytes(3, 'big') + rsp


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
