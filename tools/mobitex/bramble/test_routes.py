#!/usr/bin/env python3
"""Stand-in test of the recipients that are not e-mail: hooks (TAP:, PHN:, ...) and IAP:.

Runs bramble.py on its own port and spool, plays the base on 127.0.0.1 (hello 0x5F, the handhelds'
DATA MPAKs as 0x50 datagrams) and checks what Bramble answers:

  - TAP: with a hook that takes the message (exit 0): 0xFB, the hook got number, subject and text
  - PHN: with a hook that refuses (exit 1): 0xFE 0x23 with the hook's error line
  - FAX: without a hook: 0xFB, the outbox file only
  - IAP:<MAN of another handheld of ours>: 0xFB to the sender; the other handheld gets the mail
    from <sender MAN>@bramble.local
  - IAP: of a handheld Bramble never heard from: 0xFE 0x23
  - a message by PIN: passed on unchanged with the sender's PIN
  - contacts both ways, attached texts, the notification level, the address book search by mail
  - a mail with files forwarded: the files added for an e-mail address, named for another handheld
  - a handheld with a key: its service record carries it, its mail is enciphered both ways (with
    pycryptodome installed)
  - after a restart of Bramble mail goes out without a hello from the base

  python3 test_routes.py                  # stand-in hooks
  python3 test_routes.py --hooks DIR      # the hooks of DIR instead (e.g. hooks/, with POCSAG_ARGS
                                          # to write the page to a file); the pager result shown
"""

import email.message
import importlib.util
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time

import contacts
import rimproto as rp

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = 4099
GW = 0x0186BF
REG_PORT = 3                    # MDP port of the registration
SERVICES = 3                    # service records of a handheld: mail, lookup, web
A = 1000001         # the sender (MAN 0F4241)
B = 1234567         # another handheld of ours (MAN 12D687)
NOBODY = 7654321
C = 2345678         # a handheld with a key and an address of its own (MAN 23CACE)
C_ADDRESS = 'carol@example.net'
KEYS = {C: bytes.fromhex('00112233445566778899aabbccddeeff')}


MPAK = 0x50                 # an MPAK datagram between the base and Bramble
MPAK_HEADER = 11            # type, MAN, sender, class/type, 3 bytes, then the MDP part
DATAGRAM_MAX = 4096
INVALID_ADDRESS = 0x23      # the error code of a refused recipient
ORIGINAL_NOT_FOUND = 0x31   # the error code of a forward whose original is gone


def answer(content):
    """('confirm', (ref, addresses)), ('error', (ref, code, text)) or ('mail', text) of a CMIME content"""
    r = rp.Reader(content[1:])
    if content[0] == rp.CMD_CONFIRM:
        ref, addrs = rp.read_int30(r), []
        while r.left() and r.u8() == ord('@'):
            addrs.append(r.vstr().decode('latin-1'))
        return 'confirm', (ref, addrs)
    if content[0] == rp.CMD_ERROR:
        ref, code = rp.read_int30(r), rp.read_int30(r)
        text = r.vstr().decode('latin-1') if r.left() and r.u8() == ord('@') else ''
        return 'error', (ref, code, text)
    return 'mail', rp.mail_text(rp.mail_parse(content))


class Base:
    """The base's side of Bramble's socket, with handhelds that acknowledge what they get."""

    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(('127.0.0.1', 0))
        self.s.settimeout(0.2)
        self.asm = {}
        self.acknowledge = True
        self.got = []           # (MAN, kind, value)
        self.did = {}
        self.records = {}       # MAN -> service records it got
        self.routes = []        # (MAN, answer to its registration request)
        self.notices = []       # (MAN, text) of the mails about new or changed services
        self.contacts = []      # (name, text) of the contacts attached to mails
        self.pins = []          # (MAN, envelope fields, content) of the messages by PIN

    def send(self, data):
        self.s.sendto(data, ('127.0.0.1', PORT))

    def mpak(self, man, part):
        self.send(bytes([MPAK]) + man.to_bytes(3, 'big') + GW.to_bytes(3, 'big') + b'\x02\0\0\0' + part)

    def mail(self, man, to, subject, text, ref, plain=False, cards=(), extra=()):  # noqa: PLR0913
        """A mail from a handheld, enciphered if it has a key, unless plain"""
        key = None if plain else KEYS.get(man)
        c = rp.mail_build(str(man), to, subject, text, command=1,
                          extra=[(0xF1, ref.to_bytes(4, 'big')), *extra], contacts=cards)
        g = rp.gme_build(ref, rp.container_build(c, key=key, key_name=b'B+1+1'),
                         [(0x20, b'G101102' if key else b'G101101')])
        self.did[man] = self.did.get(man, 0) % 127 + 1
        for part in rp.mdp_build(self.did[man], g, ack=True):
            self.mpak(man, part)

    def receive(self):
        """(MAN, datagram) of a whole datagram from Bramble, acknowledged if it asks; else None"""
        try:
            d, _ = self.s.recvfrom(DATAGRAM_MAX)
        except socket.timeout:
            return None
        if d[0] != MPAK:
            return None
        man = int.from_bytes(d[1:4], 'big')
        p = rp.mdp_parse(d[MPAK_HEADER:])
        if p.kind != 'data':
            return None
        dg = self.asm.setdefault(man, rp.MdpAssembler()).add(p)
        if not dg:
            return None
        if dg.ack and self.acknowledge:
            self.mpak(man, bytes([dg.id]))
        return man, dg

    def poll(self, until):
        while time.time() < until:
            got = self.receive()
            if not got:
                continue
            man, dg = got
            if dg.dport == REG_PORT:
                self.routes.append((man, dg.data))
                continue
            g = rp.gme_parse(dg.data)
            if g.command != rp.GME_DATA or g.ctype != b'CMIME':
                if g.ctype == b'SERVICE_BOOK':
                    self.records.setdefault(man, []).append(rp.container_parse(g.content)[0])
                continue
            if g.fields[0][1].isdigit():
                self.pins.append((man, g.fields, g.content))
                continue
            content, meta = rp.container_parse(g.content, KEYS.get(man))
            if b'Services updated' in content:
                assert not meta['coding'] & rp.CIPHER_MASK, 'readable without the key'
                self.notices.append((man, answer(content)[1]))
                continue
            assert bool(meta['coding'] & rp.CIPHER_MASK) == (man in KEYS), 'mail enciphered only with a key'
            assert g.fields == [(rp.GME_TAG_GATEWAY, b'G101102' if man in KEYS else b'G101101')]
            self.got.append((man,) + answer(content))
            if content[0] == rp.CMD_MESSAGE:
                self.contacts += [(p.type.removeprefix(rp.DEVICE_TYPE), p.data)
                                  for p in rp.mail_parse(content).parts if p.is_contact()]

    def wait_any(self, man, ref, timeout=15):
        end = time.time() + timeout
        while time.time() < end:
            for i, (m, k, v) in enumerate(self.got):
                if m == man and k in ('confirm', 'error') and v[0] == ref:
                    return self.got.pop(i)[1:]
            self.poll(time.time() + 0.3)
        raise AssertionError('no answer for MAN %06X ref %d; got %s' % (man, ref, self.got))

    def wait(self, man, kind, ref=None, timeout=15):
        end = time.time() + timeout
        while time.time() < end:
            for i, (m, k, v) in enumerate(self.got):
                if m == man and k == kind and (ref is None or v[0] == ref):
                    return self.got.pop(i)[2]
            self.poll(time.time() + 0.3)
        raise AssertionError('no %s for MAN %06X (ref %s); got %s' % (kind, man, ref, self.got))


def standin_hooks(d):
    os.makedirs(d)
    with open(os.path.join(d, 'pager'), 'w') as f:
        f.write('#!/bin/sh\n{ echo "number=$1 from=$BRAMBLE_FROM man=$BRAMBLE_MAN subject=$BRAMBLE_SUBJECT"; '
                'cat; } > "$BRAMBLE_SPOOL/pager.out"\n')
    with open(os.path.join(d, 'phone'), 'w') as f:
        f.write('#!/bin/sh\necho "no SMS gateway for $1" >&2\necho "second line" >&2\nexit 1\n')
    with open(os.path.join(d, 'voice'), 'w') as f:     # never ends: the timeout ends it
        f.write('#!/bin/sh\nsleep 97.25\n')
    for n in ('pager', 'phone', 'voice'):
        os.chmod(os.path.join(d, n), 0o755)


def write_key(d):
    """The key directory d with C's key; returns d"""
    os.makedirs(d)
    with open(os.path.join(d, '%06X.key' % C), 'w') as f:
        f.write('%s %s\n' % (KEYS[C].hex(), C_ADDRESS))
    return d


def check_hooks(b, spool, hooks, standin):
    """TAP: taken by its hook, PHN: refused by its hook, FAX: with or without one"""
    b.mail(A, 'TAP:5550100', 'Lunch', 'At noon, table 5.\n', 1)
    c = b.wait_any(A, 1, timeout=60)
    print('TAP:  ', c)
    assert not standin or c == ('confirm', (1, ['TAP:5550100']))
    if os.path.exists(os.path.join(spool, 'pager.out')):
        with open(os.path.join(spool, 'pager.out')) as f:
            print('       hook got:', f.read().replace('\n', ' | '))

    b.mail(A, 'PHN:5551234', 'Call', 'Please call me back.\n', 2)
    e = b.wait_any(A, 2)
    print('PHN:  ', e)
    assert not standin or e == ('error', (2, INVALID_ADDRESS, 'no SMS gateway for 5551234'))

    b.mail(A, 'FAX:5559876\0Office', 'Fax', 'Page 1.\n', 3)
    if os.path.exists(os.path.join(hooks, 'fax')):
        print('FAX:  ', b.wait(A, 'confirm', 3), '(hook)')
    else:
        assert b.wait(A, 'confirm', 3) == (3, ['FAX:5559876'])
        print('FAX:   confirmed, no hook (outbox only)')


def check_iap(b):
    """IAP: to B and the reply to <A>@bramble.local; IAP: to a handheld never heard from"""
    b.mail(A, 'IAP:%d' % B, 'Meet', 'See you at the gate.\n', 4)
    assert b.wait(A, 'confirm', 4) == (4, ['IAP:%d' % B])
    mail = b.wait(B, 'mail')
    print('IAP:   confirmed; handheld %d got:\n      ' % B + mail.replace('\n', '\n      '))
    assert 'From: %d@bramble.local' % A in mail and 'Subject: Meet' in mail and 'See you at the gate.' in mail

    # B answers at the address the mail came from: <A>@bramble.local reaches handheld A
    b.mail(B, '%d@bramble.local' % A, 'Re: Meet', 'On my way.\n', 9)
    assert b.wait(B, 'confirm', 9) == (9, ['%d@bramble.local' % A])
    reply = b.wait(A, 'mail')
    assert 'From: %d@bramble.local' % B in reply and 'On my way.' in reply, reply
    print('reply to <MAN>@bramble.local: handheld %d got it' % A)

    b.mail(A, 'IAP:%d' % NOBODY, 'x', 'y\n', 5)
    e = b.wait(A, 'error', 5)
    print('IAP unknown:', e)
    assert e[1] == INVALID_ADDRESS


CARD = [('Name', 'Dora'), ('Name', 'Sample'), ('Email', 'dora@example.net'), ('Work #', '5550123')]


def inbox(spool, man, name, mail):
    """A mail for a handheld, as a mail server would put it there"""
    d = os.path.join(spool, 'inbox', '%06X' % man)
    os.makedirs(d, exist_ok=True)
    path = os.path.join(d, name)
    with open(path + '.new', 'w', encoding='latin-1') as f:
        f.write(mail)
    os.replace(path + '.new', path)


def outbox_files(spool, man, ending):
    d = os.path.join(spool, 'outbox', '%06X' % man)
    return [os.path.join(d, n) for n in sorted(os.listdir(d)) if n.endswith(ending)]


def check_contacts(b, spool):
    """A contact attached on A: kept as a vCard, and passed on to B as a contact; a vCard in a mail to A
    arrives as a contact"""
    data = contacts.build(CARD)
    b.mail(A, ['IAP:%d' % B, 'joe@example.org'], 'Card', 'See the card.\n', 30, cards=[('Dora Sample', data)])
    assert b.wait(A, 'confirm', 30)[1] == ['IAP:%d' % B, 'joe@example.org']
    vcards = outbox_files(spool, A, '.vcf')
    assert len(vcards) == 1, vcards
    with open(vcards[0], encoding='utf-8', newline='') as f:
        text = f.read()
    assert contacts.from_vcards(text) == [CARD], text
    with open(vcards[0].replace('-1-Dora_Sample.vcf', '.eml')) as f:
        assert 'X-Bramble-File: ' + os.path.basename(vcards[0]) in f.read()
    assert 'See the card.' in b.wait(B, 'mail') and b.contacts.pop() == ('Address Book:Dora Sample', data)
    inbox(spool, A, 'card.txt', 'From: eve@example.net\nSubject: Card\nContent-Type: text/vcard\n\n' + text)
    b.wait(A, 'mail')
    assert b.contacts.pop() == ('Address Book:Dora Sample', data)
    print('contacts: from a handheld kept as a vCard and passed on, to a handheld from a vCard')


def check_attached_text(b, spool):
    """Attached texts stand below the mail's text, other files are listed; the notification level"""
    msg = email.message.EmailMessage()
    msg['From'], msg['Subject'], msg['X-Priority'] = 'eve@example.net', 'Grüße', '1'
    msg.set_content('Two files.\n')
    msg.add_attachment('first;second\n', filename='table.csv')
    msg.add_attachment('<head><title>no</title></head><p>Hello <b>page</b><p>End', 'html',
                       filename='page.html')
    msg.add_attachment(b'1234567', 'image', 'png', filename='dot.png')
    inbox(spool, A, 'files.txt', msg.as_string())
    mail = b.wait(A, 'mail')
    files = '----- table.csv -----\nfirst;second\n\n\n----- page.html -----\nHello page\nEnd\n'
    assert 'Two files.\n\n\n' + files in mail, mail
    assert 'X-RIM-Attachment: dot.png' in mail and 'Subject: Grüße' in mail, mail
    assert 'X-Bramble-Level: 1' in mail, 'an urgent mail'
    for name, header, level in (('a.txt', '', 2), ('b.txt', 'X-Bramble-Level: 7\n', 7)):
        inbox(spool, A, name, 'From: eve@example.net\nSubject: x\n%s\ny\n' % header)
        assert 'X-Bramble-Level: %d' % level in b.wait(A, 'mail')
    print('attached texts below the mail, other files listed; notification levels 1, 2 and 7')


def last_ref(spool, man):
    """The reference id of the last mail with attachments to a handheld"""
    with open(os.path.join(spool, 'state', '%06X.json' % man)) as f:
        return max(int(ref) for ref, mail in json.load(f)['sent'].items() if 'mail' in mail)


def check_forward(b, spool):
    """A mail with files forwarded from A to B and to an e-mail address, and by B to an e-mail address: B sees
    the name of the ZIP file, the outbox has the file. A reply takes no files along, and a forward of a mail
    that is no longer in the spool is refused."""
    data = bytes(range(256)) * 8
    msg = email.message.EmailMessage()
    msg['From'], msg['Subject'] = 'eve@example.net', 'Archive'
    msg.set_content('Three files.\n')
    msg.add_attachment(data, 'application', 'zip', filename='my files.zip')
    msg.add_attachment('first;second\n', filename='list.csv')
    msg.add_attachment(contacts.to_vcard(CARD).encode(), 'text', 'vcard', filename='dora.vcf')
    inbox(spool, A, 'archive.txt', msg.as_string())
    assert 'X-RIM-Attachment: my files.zip' in b.wait(A, 'mail')
    b.poll(time.time() + 1)
    b.contacts.clear()

    def send(man, to, ref, kind, cards=()):
        extra = [(rp.TAG_ORIGINAL_REF, last_ref(spool, man).to_bytes(4, 'big')), (rp.TAG_KIND, bytes([kind]))]
        before = set(os.listdir(os.path.join(spool, 'outbox', '%06X' % man)))
        b.mail(man, to, 'Fw: Archive', 'See below.\n', ref, extra=extra, cards=cards)
        answer = b.wait_any(man, ref)
        new = set(os.listdir(os.path.join(spool, 'outbox', '%06X' % man))) - before
        return answer, sorted(n.split('-', 3)[3] for n in new if not n.endswith('.eml')), sorted(new)

    answer, names, new = send(A, ['IAP:%d' % B, 'joe@example.org'], 40, 4)
    assert answer[0] == 'confirm' and names == ['1-my_files.zip', '2-list.csv', '3-dora.vcf'], (answer, names)
    archive = next(n for n in new if n.endswith('.zip'))
    with open(os.path.join(spool, 'outbox', '%06X' % A, archive), 'rb') as f:
        assert f.read() == data
    mail = b.wait(B, 'mail')
    assert mail.count('X-RIM-Attachment: my files.zip') == 1, mail
    assert 'list.csv' not in mail.partition('\n\n')[0], mail
    assert mail.count('first;second') == 1 and 'Three files.' in mail, mail
    assert b.contacts == [('Address Book:Dora Sample', contacts.build(CARD))], b.contacts
    b.contacts.clear()
    b.poll(time.time() + 1)

    answer, names, _ = send(B, 'joe@example.org', 41, 4, cards=[('Dora Sample', contacts.build(CARD))])
    assert answer[0] == 'confirm' and names == ['1-Dora_Sample.vcf', '2-my_files.zip'], (answer, names)
    assert send(A, 'joe@example.org', 42, 2)[1] == [], 'a reply'
    os.remove(os.path.join(spool, 'delivered', '%06X' % A, 'archive.txt'))
    answer, names, new = send(A, 'joe@example.org', 43, 4)
    assert answer == ('error', (43, ORIGINAL_NOT_FOUND, '')) and not new, (answer, new)
    print('forward: files of the original added for an e-mail address, named for another handheld')


def check_find(b, spool):
    """The address book searched by mail"""
    with open(os.path.join(spool, 'addressbook.txt'), 'w', encoding='utf-8') as f:
        f.write('Dora Sample;dora@example.net;5550123;;;;Example Ltd\nJoe Miller;joe@example.org;;;;;Mill\n')
    for ref, subject, body, expected in ((31, 'dora example', 'x\n', '1 found for "dora example"'),
                                         (32, '', 'mill\n', 'Joe Miller\nEmail: joe@example.org'),
                                         (33, 'nobody', 'x\n', 'Nothing found for "nobody"'),
                                         (34, '', '\n', 'Write the name')):
        b.mail(A, 'Find@bramble.local', subject, body, ref)
        assert b.wait(A, 'confirm', ref) == (ref, ['Find@bramble.local'])
        mail = b.wait(A, 'mail')
        assert expected in mail and 'From: find@bramble.local' in mail, mail
    b.mail(A, 'find@x@bramble.local', 'dora', 'x\n', 35)
    assert b.wait(A, 'error', 35)[1] == INVALID_ADDRESS, 'an address with two @'
    assert [name for name, _ in b.contacts] == ['Address Book:Dora Sample', 'Address Book:Joe Miller']
    b.contacts.clear()
    print('search by mail: entries found by name, company and e-mail, each as a contact')


def check_pin(b):
    """A message by PIN passes unchanged, with either tag for the addressee; the receiver gets the
    sender's PIN"""
    for tag in (rp.GME_TAG_SERVICE, rp.GME_TAG_SERVICE_2):
        content = bytes([0, 0, tag]) * 20
        b.did[A] = b.did.get(A, 0) % 127 + 1
        g = rp.gme_build(tag, content, [(tag, str(B).encode())])
        for part in rp.mdp_build(b.did[A], g, ack=True):
            b.mpak(A, part)
        b.poll(time.time() + 1)
        assert b.pins.pop() == (B, [(rp.GME_TAG_GATEWAY, str(A).encode())], content)
    print('PIN:   relayed with the sender\'s PIN')


def key_in_use(spool):
    """What the state file of C says about its key"""
    with open(os.path.join(spool, 'state', '%06X.json' % C)) as f:
        return json.load(f).get('key_in_use')


def check_key(b, spool):
    """A handheld with a key: the record with the key before any mail, a mail that is not enciphered
    noticed, then mail both ways"""
    b.mpak(C, b'\x00')
    b.poll(time.time() + 1)
    record = b'\x14' + rp.vstr(b'\x01B+1+1\0' + KEYS[C])
    assert [record in r for r in b.records[C]] == [True, False, False], 'the key in the mail record only'
    assert all(C_ADDRESS.encode() in r for r in b.records[C])
    assert [b'Bramble secure' in r for r in b.records[C]] == [True, False, False]
    assert not [r for man in (A, B) for r in b.records.get(man, [])
                if b'B+1+1' in r or b'Bramble secure' in r]
    b.mail(C, 'frank@example.org', 'Open', 'Not enciphered.\n', 19, plain=True)
    assert b.wait(C, 'confirm', 19) == (19, ['frank@example.org'])
    assert key_in_use(spool) is False
    b.mail(C, 'IAP:%d' % B, 'Secret', 'Under the mat.\n', 20)
    assert b.wait(C, 'confirm', 20) == (20, ['IAP:%d' % B])
    assert key_in_use(spool) is True
    mail = b.wait(B, 'mail')
    assert 'From: ' + C_ADDRESS in mail and 'Under the mat.' in mail, mail
    b.mail(B, C_ADDRESS, 'Re: Secret', 'Found it.\n', 21)
    assert b.wait(B, 'confirm', 21) == (21, [C_ADDRESS])
    reply = b.wait(C, 'mail')
    assert 'Found it.' in reply, reply
    print('key:   service record with the key, enciphered mail from and to handheld %d' % C)


def check_registration(b):
    """A service book is given once; after a registration request the route is answered and the same
    records are sent again"""
    first = list(b.records[B])
    b.mpak(B, b'\x00')
    b.poll(time.time() + 1)
    assert b.records[B] == first, 'the records are not repeated without a request'
    assert not b.notices, 'no notice about the first set of records'
    b.did[B] = b.did.get(B, 0) % 127 + 1
    for part in rp.mdp_build(b.did[B], b'\x22\x07', sport=REG_PORT, dport=REG_PORT):
        b.mpak(B, part)
    b.poll(time.time() + 1)
    assert b.routes == [(B, rp.registration_reply(GW))], b.routes
    b.mpak(B, b'\x00')
    b.poll(time.time() + 1)
    assert b.records[B] == first * 2, 'the records are sent again after the request'
    assert [man for man, _ in b.notices] == [B], 'one notice about them'
    print('registration: route answered, the %d service records sent again' % len(first))


def services_of(spool, man, drop=False):
    """The status of a handheld's services; drop: take it out of the state file"""
    path = os.path.join(spool, 'state', '%06X.json' % man)
    with open(path) as f:
        state = json.load(f)
    services = state.pop('services')
    if drop:
        with open(path, 'w') as f:
            json.dump(state, f)
    return services


def start(env, log):
    """Bramble and a base that has said hello to it"""
    br = subprocess.Popen([sys.executable, os.path.join(HERE, 'bramble.py')], env=env, stdout=log,
                          stderr=subprocess.STDOUT)
    time.sleep(0.8)
    b = Base()
    b.send(b'\x5F')
    return br, b


def stop(br):
    br.terminate()
    br.wait()


def after_restart(env, log, man, acknowledge=True):
    """(records, notices) that a handheld gets when it is heard after a start of Bramble"""
    br, b = start(env, log)
    try:
        b.acknowledge = acknowledge
        b.mpak(man, b'\x00')
        b.poll(time.time() + 1.5)
    finally:
        stop(br)
    return b.records.get(man, []), b.notices


def check_base_known(b, env, log, spool):
    """After a start of Bramble, with a base that goes on running and says nothing, mail goes out"""
    br = subprocess.Popen([sys.executable, os.path.join(HERE, 'bramble.py')], env=env, stdout=log,
                          stderr=subprocess.STDOUT)
    try:
        inbox(spool, A, 'restart.txt', 'From: eve@example.net\nSubject: After the restart\n\nx\n')
        assert 'After the restart' in b.wait(A, 'mail')
        b.poll(time.time() + 0.5)
    finally:
        stop(br)
    print('restart of Bramble: mail goes out to the base it knew')


def check_versions(env, log, spool):
    """A state file without versions counts as up to date; a changed record is sent with its flags reset,
    then acknowledged and announced in one notice; records that have not changed are not sent"""
    services_of(spool, B, drop=True)
    assert after_restart(env, log, B) == ([], []), 'nothing changed'
    assert all('version' in e for e in services_of(spool, B).values())
    changed = dict(env, BRAMBLE_DOMAIN='changed.local')
    records, notices = after_restart(changed, log, B, acknowledge=False)
    assert len(records) == SERVICES and not notices, 'no notice before the records are acknowledged'
    assert all(e['sent'] and e['notify'] and not e['received'] and not e['notified']
               for e in services_of(spool, B).values()), 'the flags are reset'
    records, notices = after_restart(changed, log, B)
    assert len(records) == SERVICES and len(notices) == 1, 'changed records are sent, with one notice'
    assert 'Bramble, Bramble lookup, Bramble web' in notices[0][1], notices
    assert all(e['received'] and e['notified'] and e['notice_received']
               for e in services_of(spool, B).values())
    assert after_restart(changed, log, B) == ([], []), 'sent once'
    records, notices = after_restart(dict(changed, BRAMBLE_ADDRESS_TYPES='0x041E'), log, B)
    assert len(records) == 1 and 'handheld: Bramble.' in notices[0][1], 'only the mail record has changed'
    status = subprocess.run([sys.executable, os.path.join(HERE, 'service_book.py')], env=env, check=True,
                            stdout=subprocess.PIPE, text=True).stdout
    assert 'handheld %06X' % B in status and 'notice received 20' in status, status
    print('versions: a changed service is sent again, its flags reset, acknowledged, and announced once')


def check_hook_hangs(b):
    """A hook that hangs: Bramble goes on (the e-mail after it is confirmed first), the hook is ended
    after the timeout and the recipient refused"""
    hang_ref = 7
    b.mail(A, 'IVR:5550199', 'Hang', 'z\n', hang_ref)
    b.mail(A, 'joe@example.org', 'after', 'z\n', 8)
    assert b.wait(A, 'confirm', 8, timeout=2) == (8, ['joe@example.org'])
    assert not [g for g in b.got if g[2][0] == hang_ref]
    e = b.wait(A, 'error', hang_ref, timeout=8)
    print('IVR (hook hangs):', e, '- the e-mail sent after it was confirmed first')
    assert e[1] == INVALID_ADDRESS and 'timeout' in e[2]
    left = subprocess.run(['ps', '-C', 'sleep', '-o', 'args='], stdout=subprocess.PIPE, check=False).stdout
    assert b'97.25' not in left, 'the hook outlived its timeout'


def check_last(b, spool):
    """IAP: with a number too short; the IAP mail to B acknowledged and moved to delivered/"""
    b.mail(A, 'IAP:12', 'x', 'y\n', 6)
    assert b.wait(A, 'error', 6)[1] == INVALID_ADDRESS
    b.poll(time.time() + 1)
    delivered = os.listdir(os.path.join(spool, 'delivered', '%06X' % B))
    assert any('-iap-' in n for n in delivered), delivered
    print('IAP mail acknowledged, moved to delivered/%06X/' % B)


def run_checks(b, spool, hooks, standin):
    check_hooks(b, spool, hooks, standin)
    check_iap(b)
    check_pin(b)
    check_contacts(b, spool)
    check_attached_text(b, spool)
    check_forward(b, spool)
    check_find(b, spool)
    check_registration(b)
    if importlib.util.find_spec('Crypto'):
        check_key(b, spool)
    else:
        print('key:   not tested, pycryptodome is not installed')
    if standin:
        check_hook_hangs(b)
    check_last(b, spool)


def main():
    hooks = sys.argv[sys.argv.index('--hooks') + 1] if '--hooks' in sys.argv else None
    standin = not hooks
    tmp = tempfile.mkdtemp(prefix='bramble-routes-')
    spool = os.path.join(tmp, 'spool')
    if not hooks:
        hooks = os.path.join(tmp, 'hooks')
        standin_hooks(hooks)
    os.makedirs(spool)
    with open(os.path.join(spool, 'pagers.txt'), 'w') as f:
        f.write('5550100;1234567\n')
    env = dict(os.environ, BRAMBLE_LISTEN='127.0.0.1:%d' % PORT, BRAMBLE_SPOOL=spool, BRAMBLE_WEB='0',
               BRAMBLE_KEYS=write_key(os.path.join(tmp, 'keys')), BRAMBLE_HOOKS=os.path.abspath(hooks),
               PYTHONDONTWRITEBYTECODE='1', BRAMBLE_HOOK_TIMEOUT='3' if standin else '60')
    log = open(os.path.join(tmp, 'bramble.log'), 'w')
    br, b = start(env, log)
    ok = False
    try:
        # B is heard from first (a mail of its own), so it is a handheld of ours
        b.mail(B, 'frank@example.org', 'hi', 'B is here.\n', 100)
        assert b.wait(B, 'confirm', 100) == (100, ['frank@example.org'])
        run_checks(b, spool, hooks, standin)
        stop(br)
        check_base_known(b, env, log, spool)
        check_versions(env, log, spool)
        ok = True
    finally:
        stop(br)
        log.close()
        if ok:
            shutil.rmtree(tmp)
        else:
            print('kept:', tmp)
    print('routes test passed')


if __name__ == '__main__':
    main()
