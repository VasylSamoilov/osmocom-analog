#!/usr/bin/env python3
"""The PC side of the Business account with servers on localhost: python3 -m unittest test_desklink

ROM_... are bodies made by the Palm i705's own MultiMail 1.0 with the test key; REPLY, FORWARD and DELETE name
the mails that content(1) and content(2) make."""
import base64
import contextlib
import email
import email.message
import email.policy
import io
import json
import logging
import os
import re
import sys
import time
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import desklink  # noqa: E402
import desklink_mail  # noqa: E402
import internet  # noqa: E402
import mailcipher  # noqa: E402
import mailfetch  # noqa: E402
import mailfile  # noqa: E402
import mailservers  # noqa: E402
import test_internet  # noqa: E402

MAN, ME = test_internet.MAN, mailservers.USER
KEY, NEW_KEY = bytes(range(3, 35)), bytes(range(40, 72))
BOB, EVE = test_internet.BOB, test_internet.EVE
content = test_internet.content
UNIT, HEAD_MAX = 5128, 506            # characters of a full unit and of the longest head
CONTROL = '???%s-1    Director Message - Do Not Delete'
CONTROL_2 = '???%s-2    Desktop Link Message - Do Not Delete'
ROM_SEND = (b'AIDuuns8rR7h5PAkW90GIxwVFUbQ35O9DUT8cRRreN1FKS5hzTZ2jOoDm5EHkgqB02Tl9E\r\n'
            b'msnhf96392x9wRb9MQcTN+LffFHOCdss1KXfSSVesH0G15akuotAdrHKOy5g4ZZGaLbkIk\r\n'
            b'HBfRmmsr8M0COORVXy9jXFPxRIaJLue2CA==\r\n')
ROM_REPLY = (b'AHPuuns8rR7h5B9UgNNrFwpIlKvPKnkygZArmYuov5vackhTMOvhDxV1NSM4lfm6b6kBIh\r\n'
             b'U1KoN7nQWVGaZwqLyoR5xV/bdMItNCL2WZaoUmKW6oKmeIfJlpsuuubSd/esMgRKB8mAvi\r\n'
             b'78i/fzoQhUYpl5HEwRV6GOg=\r\n')
ROM_FORWARD = (b'AHTuuns8rR7h5B9UgNNrFwpIlKvPKnkygZArmYuov5vacgXRps42SIEJbogsZsU9I7a0LG\r\n'
               b'WD2jfW92GUNT/YnFLuwNKEvULLsStrZZP4a3Co/PjmzEILwRBxjg6juShpwJwr2oHRUQHR\r\n'
               b'X9XaLZvXx1sU+hALvBZ+rsw=\r\n')
ROM_DELETE = (b'AEnY8xJZAHQKGSjYlPTq9Ka2zijyCPKPrPeUHeL2CLUMkWdRzc5r7kRW2ueikepMdEbY1L\r\n'
              b'm1+IyvCxBCDGwKFniBs9wWdH6jCUOpyY95ph+KWQ==\r\n')
ROM_FILTERS = (b'AFIff9yrSmrJ3IFckRNEH8tBySGoVAACG36yFjT//7v4fxFsya72KZbqswakRqBpfmQfEQ\r\n'
               b'a1v9Z95+4cHR5XS/NVpWsdmfnb1rfSEbOanXBbcPJ42b82N7x8\r\n')


class Imap(mailservers.Imap):
    """With folders: .folders is {name: mails}, .uses {name: flag}; .open is the one selected"""

    def __init__(self, contents, trash='Trash'):
        self.open = 'INBOX'
        self.folders = {name: [] for name in ('INBOX', 'Gesendet', trash) if name}
        self.uses = {'Gesendet': r'\Sent', 'Trash': r'\Trash'}
        self.move = False         # knows MOVE, RFC 6851
        self.down = False         # no login is accepted
        super().__init__(contents)

    @property
    def mails(self):
        return self.folders[self.open]

    @mails.setter
    def mails(self, mails):
        self.folders[self.open] = mails

    def add(self, content):
        self.open = 'INBOX'
        super().add(content)

    def renumber(self):
        self.open = 'INBOX'
        super().renumber()

    def _uid(self, argument):
        verb, uids, rest = (argument + ' ').split(' ', 2)
        rest = rest.strip()
        if verb == 'SEARCH' and uids == 'HEADER':
            wanted = rest.split('"')[1].encode()
            found = [str(mail[0]) for mail in self.mails if wanted in mail[1].partition(b'\r\n\r\n')[0]]
            return mailservers.lines('* SEARCH ' + ' '.join(found))
        if verb in ('COPY', 'MOVE'):
            found = self._found(uids)
            self.folders[rest.strip('"')] += [[*mail[:2], set(mail[2])] for mail in found]
            if verb == 'MOVE':
                self.mails = [mail for mail in self.mails if mail not in found]
            return b''
        if verb == 'FETCH' and rest == '(FLAGS)':
            return mailservers.lines(*('* 1 FETCH (UID %d FLAGS (%s))' % (mail[0], ' '.join(mail[2]))
                                       for mail in self._found(uids)))
        if verb == 'STORE' and rest.startswith('-'):
            for mail in self._found(uids):
                mail[2].discard(rest.split('(')[1].strip(')'))
            return b''
        return super()._uid(argument)

    def _append(self, stream, argument):
        folder, size = re.match(r'"?(\w+)"? .*\{(\d+)\}$', argument).groups()
        stream.write(mailservers.lines('+ go on'))
        mail = stream.read(int(size))
        while len(mail) < int(size):
            mail += stream.read(int(size) - len(mail))
        stream.readline()
        flags = set(re.findall(r'\\\w+', argument))
        self.folders[folder].append([self.next_uid, mail, flags])
        self.next_uid += 1

    def _reply(self, stream, verb, argument):
        if verb == 'CAPABILITY':
            more = ' UIDPLUS' * self.uidplus + ' MOVE' * self.move
            return mailservers.lines('* CAPABILITY IMAP4rev1' + more)
        if verb in ('SELECT', 'EXAMINE'):
            self.open = argument.strip('"')
            return mailservers.lines('* %d EXISTS' % len(self.mails), '* OK [UIDVALIDITY %d]' % self.validity)
        if verb == 'LIST':
            form = r'* LIST (\HasNoChildren %s) "/" "%s"'
            return mailservers.lines(*(form % (self.uses.get(name, ''), name) for name in self.folders))
        if verb == 'APPEND':
            self._append(stream, argument)
        return self._uid(argument) if verb == 'UID' else b''

    def handle(self, stream):
        stream.write(mailservers.lines('* OK test'))
        while (command := self.read(stream)) is not None:
            tag, verb, argument = (command + '  ').split(' ', 2)
            if verb == 'LOGIN' and self.down:
                stream.write(mailservers.lines(tag + ' NO not now'))
                continue
            stream.write(self._reply(stream, verb, argument.strip()) + mailservers.lines(tag + ' OK done'))


class Received:
    """A mail for the Palm, taken apart as the Palm does it"""

    def __init__(self, data, key=KEY):
        self.message = email.message_from_bytes(data)
        parts = [x for x in self.message.walk() if not x.is_multipart()]
        text = parts[0].get_payload(decode=True)
        self.size = int(text[:4])
        head, rest = text[6:6 + self.size], text[6 + self.size:]
        form = rb'(?s)X-PALM-FROM: (\S+)\r\nX-PALM-ENTID: (\S+)\r\nX-PALM-SOURCE: (\S+)\r\n(.*)'
        found = re.fullmatch(form, head)
        self.sender = mailcipher.decrypt(key, found[1])
        self.ident = found[2].decode()
        self.head = mailcipher.decrypt(key, found[4]).decode('latin-1')
        self.units = [rest[at:at + UNIT] for at in range(0, len(rest), UNIT)]
        self.clear = [mailcipher.decrypt(key, unit) for unit in self.units]
        self.text = b''.join(x[:-1] for x in self.clear).decode('latin-1')
        self.subject = mailcipher.decrypt(key, self.message['Subject'].encode())
        self.files = [(mailcipher.decrypt(key, x.get_filename().encode()), x.get_payload(decode=True))
                      for x in parts[1:]]

    def line(self, name):
        found = re.search('^%s: (.*)\r$' % name, self.head, re.MULTILINE)
        return found and found[1]


class Desk(test_internet.Accounts):
    """A mailbox, an SMTP server, a key file and the folder of the Palm"""
    CONTENTS = ()
    TRASH = 'Trash'

    def setUp(self):
        super().setUp()
        self.imap = self.start(Imap(self.CONTENTS, self.TRASH))
        self.smtp = self.start(mailservers.Smtp())
        self.key_file = os.path.join(self.spool, 'business.key')
        self.write_accounts()
        self.write_key(KEY)
        self.link = desklink.Link(self.file, self.key_file)
        logging.disable(logging.CRITICAL)
        self.addCleanup(logging.disable, logging.NOTSET)

    def write_accounts(self, **more):
        login = {'host': '127.0.0.1', 'security': 'none', 'user': ME, 'password': mailservers.PASSWORD}
        entry = {'email': ME, 'smtp': {**login, 'port': self.smtp.port},
                 'fetch': {**login, 'port': self.imap.port, 'protocol': 'imap', 'initial': 10}, **more}
        with open(os.open(self.file, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), 'w') as f:
            json.dump({'01b001': entry}, f)

    def write_key(self, key):
        data = {'man': '01B001', 'key': base64.b64encode(key).decode(), 'mailbox': '', 'address': ME,
                'name': 'Business', 'created': 1}
        with open(os.open(self.key_file, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), 'w') as f:
            json.dump(data, f)

    def folder(self, side):
        path = os.path.join(self.spool, 'business', '%06X' % MAN, side)
        os.makedirs(path, exist_ok=True)
        return path

    def mails(self, key=KEY, take=True):
        """The mails in in/, which the gateway takes unless take is false"""
        found = []
        for name in sorted(os.listdir(self.folder('in'))):
            self.assertTrue(name.endswith('.eml'), name)
            path = os.path.join(self.folder('in'), name)
            with open(path, 'rb') as f:
                found.append(Received(f.read(), key))
            if take:
                os.unlink(path)
        return found

    def look(self, key=KEY):
        """One look at the mailbox: the mails for the Palm without the welcome mail"""
        self.link.step(look=True)
        return [x for x in self.mails(key) if not x.subject.startswith(b'???')]

    def order(self, kind, body, files=(), subject=CONTROL, name='1000-01.eml'):
        """A control mail from the Palm, as the gateway writes it"""
        head = 'From: 1b001@mobitex.local\r\nTo: x@mobitex.local\r\nSubject: %s\r\nMIME-Version: 1.0\r\n'
        data = (head % (subject % kind)).encode()
        if files:
            data += b'Content-Type: multipart/mixed; boundary="b"\r\n\r\n--b\r\n'
            data += b'Content-Type: text/plain\r\n\r\n'
            for file_name, file_content in files:
                body += b'\r\n--b\r\nContent-Type: text/plain\r\nContent-Disposition: attachment; filename="'
                body += file_name + b'"\r\n\r\n' + file_content
            data += body + b'\r\n--b--\r\n'
        else:
            data += b'Content-Type: text/plain\r\n\r\n' + body
        with open(os.path.join(self.folder('out'), name), 'wb') as f:
            f.write(data)

    def orders(self):
        return os.listdir(self.folder('out'))

    def due(self):
        """The time of the next try has come"""
        later = time.time() + 2 * internet.RETRY_S
        with mock.patch.object(desklink.time, 'time', lambda: later):
            self.link.step()

    def state(self):
        with open(self.key_file + '.state') as f:
            return json.load(f)


def sealed(text):
    return mailcipher.encrypt(KEY, text.encode('latin-1') + b'\0', lines=True)


def subjects(mails):
    """Of the mails in a folder of the IMAP server"""
    return [email.message_from_bytes(mail[1])['Subject'] for mail in mails]


def mail_of(**more):
    """An EmailMessage"""
    message = email.message.EmailMessage(policy=email.policy.SMTP)
    for name, value in {'From': 'Bob <%s>' % BOB, 'To': ME, 'Subject': 'Hi', 'Message_ID': '<9@example.net>',
                        'Date': 'Thu, 31 Dec 2026 10:00:00 +0200', **more}.items():
        message[name.replace('_', '-')] = value
    message.set_content('text')
    return message


class ToPalm(Desk):
    def test_welcome(self):
        """At the first start and on request, with the user's own address"""
        self.link.step()
        self.link.step()
        first, = self.mails()
        self.assertEqual(first.subject, (CONTROL % 'C-H').encode() + b'\0')
        self.assertEqual((first.line('Reply-To'), first.line('Subject')), (ME, CONTROL % 'C-H'))
        self.link.step(greet=True)
        self.assertEqual(len(self.mails()), 1)

    def test_form(self):
        self.imap.add(content(1, '0123456789' * 900))
        mail, = self.look()
        self.assertEqual([len(x) for x in mail.units[:-1]], [UNIT, UNIT])
        self.assertTrue(all(x.endswith(b'\0') and x.count(b'\0') == 1 for x in mail.clear))
        self.assertEqual(mail.text, '0123456789' * 900)
        self.assertEqual((mail.sender, mail.subject), (b'a@example.net\0', b'mail 1\0'))
        self.assertEqual((mail.line('From'), mail.line('Subject')), ('a@example.net', 'mail 1'))
        self.assertTrue(mail.head.endswith('\r\n\r\n'))

    def test_once(self):
        self.imap.add(content(1))
        self.assertEqual([x.text for x in self.look()], ['text'])
        self.assertEqual(self.look(), [])
        self.link = desklink.Link(self.file, self.key_file)
        self.imap.add(content(2))
        self.imap.add(content(1))
        self.assertEqual([x.subject for x in self.look()], [b'mail 2\0'])
        self.imap.renumber()
        self.assertEqual(self.look(), [])
        self.assertEqual([m[2] for m in self.imap.folders['INBOX']], [set()] * 3)

    def test_characters_and_html(self):
        message = mail_of(Subject='Caf\xe9')
        message.set_content('<p>\xc4rger</p><p>\u201cok\u201d</p>', subtype='html')
        self.imap.add(message.as_bytes())
        mail, = self.look()
        self.assertEqual((mail.subject, mail.text), (b'Caf\xe9\0', '\xc4rger\n\n\x93ok\x94'))

    def test_no_text(self):
        """The mark A0h in the head, no body"""
        message = mail_of()
        message.set_content('')
        self.imap.add(message.as_bytes())
        mail, = self.look()
        self.assertTrue(mail.head.endswith('\r\n\r\n\xa0'))
        self.assertEqual(mail.units, [])

    def test_long_head(self):
        """Fits, keeps the address for an answer, and the text says that recipients are missing"""
        many = ', '.join('Person Number %d <p%d@example.net>' % (n, n) for n in range(40))
        long = mail_of(Subject='S' * 400, To=many, Cc=ME, Reply_To='Bob Long Name <%s>' % EVE)
        self.imap.add(long.as_bytes())
        mail, = self.look()
        self.assertLessEqual(mail.size, HEAD_MAX)
        self.assertEqual([mail.line(x) for x in ('To', 'Cc', 'Reply-To')], ['p0@example.net', None, EVE])
        self.assertTrue(mail.line('Subject').endswith('...'))
        self.assertEqual(mail.text, desklink_mail.TRUNCATED % 'Cc' + 'text')

    def test_long_text(self):
        self.imap.add(content(1, '\r\n'.join(['x' * 70] * 1000)))
        mail, = self.look()
        self.assertEqual((len(mail.text), mail.text[-3:]), (desklink_mail.TEXT_MAX, '...'))

    def test_attachments(self):
        """Bytes in units without a final 00h; too large, empty and more than ten are named in the text"""
        blob = bytes(range(256)) * 20
        message = mail_of()
        for name, data in (('\xe4.bin', blob), ('big', bytes(desklink_mail.FILE_MAX + 1)), ('none', b''),
                           *(('f%d' % n, b'x') for n in range(10))):
            message.add_attachment(data, maintype='application', subtype='octet-stream', filename=name)
        self.imap.add(message.as_bytes())
        mail, = self.look()
        self.assertEqual([x[0] for x in mail.files], [b'\xe4.bin\0', *(b'f%d\0' % n for n in range(9))])
        data = mail.files[0][1]
        self.assertEqual(mailcipher.decrypt(KEY, data[:UNIT]) + mailcipher.decrypt(KEY, data[UNIT:]), blob)
        self.assertRegex(mail.text, r'(?s)^text\n\n-Attachments Omitted-\n.*big.*none.*f9')

    def test_attachments_off(self):
        self.write_accounts(business={'attachments': False})
        message = mail_of()
        message.add_attachment(b'x', maintype='application', subtype='pdf', filename='a.pdf')
        self.imap.add(message.as_bytes())
        mail, = self.look()
        self.assertEqual(mail.files, [])
        self.assertIn('-Attachment Omitted-\n[attachment a.pdf', mail.text)

    def test_interrupted(self):
        """An end at any point of handing over: each mail comes once"""
        self.link.step(look=True)
        self.mails()
        store, state = desklink.desklink_store.Store, desklink.State
        for number, (owner, name) in enumerate(((store, 'prepare'), (state, 'save'), (store, 'commit')), 1):
            for after in (False, True):
                with self.subTest(name=name, after=after):
                    self.imap.add(content(10 * number + after))
                    original = getattr(owner, name)

                    def ending(*arguments, original=original, after=after):
                        if after:
                            original(*arguments)
                        raise KeyboardInterrupt
                    self.link.next_look = 0.0
                    with mock.patch.object(owner, name, ending), self.assertRaises(KeyboardInterrupt):
                        self.link.step(look=True)
                    self.link = desklink.Link(self.file, self.key_file)
                    self.assertEqual([x.subject for x in self.look()], [b'mail %d\0' % (10 * number + after)])

    def test_disk_full(self):
        """An error while a mail is handed over: it comes at the next look"""
        self.link.step()
        self.mails()
        self.imap.add(content(1))
        with mock.patch.object(desklink.desklink_store.Store, 'prepare', side_effect=OSError('disk full')), \
                self.assertRaises(OSError):
            self.link.step(look=True)
        self.assertEqual(len(self.look()), 1)

    def test_damaged_mail(self):
        """Left out after some looks, with a report"""
        self.imap.add(content(1))
        self.imap.add(content(2))
        real = desklink.desklink_box.Mailbox.content

        def broken(box, uid, header_only=False):
            if uid == 1:
                raise mailfetch.FetchError('damaged')
            return real(box, uid, header_only)
        with mock.patch.object(desklink.desklink_box.Mailbox, 'content', broken):
            for _ in range(mailfetch.TROUBLE_LOOKS - 1):
                with self.assertRaises(mailfetch.FetchError):
                    self.link.step(look=True)
            subjects = [x.subject for x in self.look()] + [x.subject for x in self.look()]
        self.assertEqual(subjects, [b'mail 2\0', b'A mail could not be fetched\0'])


class NewKey(Desk):
    def test_new_key(self):
        """Unread mails and those the gateway had not taken come with the new key, read ones do not"""
        self.imap.add(content(1))
        self.imap.add(content(2))
        self.assertEqual(len(self.look()), 2)
        self.imap.add(content(3))
        self.link.step(look=True)
        inbox = self.imap.folders['INBOX']
        inbox[0][2].add(r'\Seen')
        inbox[2][2].add(r'\Seen')
        self.write_key(NEW_KEY)
        self.link.step()
        subjects = [x.subject for x in self.mails(NEW_KEY)]
        self.assertEqual(subjects, [(CONTROL % 'C-H').encode() + b'\0', b'mail 2\0', b'mail 3\0'])
        self.assertEqual(self.look(NEW_KEY), [])

    def test_server_away(self):
        """The unread mails come when the server is there again"""
        self.imap.add(content(1))
        self.look()
        self.write_key(NEW_KEY)
        self.imap.down = True
        with self.assertRaises(desklink.TROUBLES):
            self.link.step()
        self.imap.down = False
        self.assertEqual([x.subject for x in self.look(NEW_KEY)], [b'mail 1\0'])


class Sending(Desk):
    def sent(self):
        """(recipients, message) of the mails sent"""
        return [(to, email.message_from_bytes(data, policy=email.policy.default))
                for _, to, data in self.smtp.mails]

    def test_send(self):
        self.order('E-N', ROM_SEND, [(mailcipher.encrypt(KEY, b'a.bin\0'),
                                      mailcipher.encrypt(KEY, b'\0\1\2\0', lines=True))])
        self.link.step()
        (recipients, message), = self.sent()
        self.assertEqual(recipients, [BOB, EVE, 'c@example.org', 'd@example.org'])
        self.assertEqual([message[x] for x in ('From', 'To', 'Cc', 'Subject', 'Bcc')],
                         [ME, '%s, %s' % (BOB, EVE), 'c@example.org', 'Caf\xe9', None])
        text, attached = message.iter_parts()
        self.assertEqual(text.get_content().replace('\r\n', '\n'), 'one\nprice 5 \u20ac\nend\n')
        self.assertEqual((attached.get_filename(), attached.get_content()), ('a.bin', b'\0\1\2'))
        (_, copy, flags), = self.imap.folders['Gesendet']
        self.assertEqual(flags, {r'\Seen'})
        self.assertIn(b'Bcc: d@example.org', copy)
        self.assertEqual(self.orders(), [])

    def test_attachment_in_base64(self):
        """As MultiMail 1.0 sends a text file: base64 in lines, the file followed by 00h"""
        coded = base64.encodebytes(b'Notes\r\n' * 20 + b'\0').replace(b'\n', b'\r\n') + b'\0'
        self.order('E-N', ROM_SEND, [(mailcipher.encrypt(KEY, b'a.txt\0'),
                                      mailcipher.encrypt(KEY, coded, lines=True))])
        self.link.step()
        (_, message), = self.sent()
        attached, = message.iter_attachments()
        self.assertEqual(attached.get_payload(decode=True), b'Notes\r\n' * 20)

    def test_forward_with_the_file_of_the_palm(self):
        """The file of the original goes out once, not the copy that the Palm changed"""
        original = mail_of(Message_ID='<1@example.net>')
        original.add_attachment(b'%PDF', maintype='application', subtype='pdf', filename='a.pdf')
        self.imap.add(original.as_bytes())
        self.look()
        files = [(mailcipher.encrypt(KEY, name), mailcipher.encrypt(KEY, b'JVBERg0KAA==\0', lines=True))
                 for name in (b'A.pdf\0', b'b.pdf\0')]
        self.order('E-N', ROM_FORWARD, files)
        self.link.step()
        (_, message), = self.sent()
        self.assertEqual([(x.get_filename(), x.get_content()) for x in message.iter_attachments()],
                         [('a.pdf', b'%PDF'), ('b.pdf', b'%PDF\r\n')])

    def test_reply(self):
        self.imap.add(content(1).replace(b'\r\n\r\n', b'\r\nReferences: <0@example.net>\r\n\r\n', 1))
        self.look()
        self.order('E-N', ROM_REPLY)
        self.link.step()
        (_, message), = self.sent()
        self.assertEqual((message['Subject'], message['In-Reply-To']), ('re: mail 1', '<1@example.net>'))
        self.assertEqual(message['References'], '<0@example.net> <1@example.net>')
        self.assertEqual(list(message.iter_attachments()), [])

    def test_forward(self):
        """With the attachments of the original"""
        original = mail_of(Message_ID='<1@example.net>')
        original.add_attachment(b'%PDF', maintype='application', subtype='pdf', filename='a.pdf')
        self.imap.add(original.as_bytes())
        self.look()
        self.order('E-N', ROM_FORWARD)
        self.link.step()
        (_, message), = self.sent()
        self.assertEqual([(x.get_filename(), x.get_content()) for x in message.iter_attachments()],
                         [('a.pdf', b'%PDF')])
        self.assertEqual((message['In-Reply-To'], message['References']), (None, '<1@example.net>'))

    def test_refused(self):
        """One recipient refused: the others have the mail once, a report comes past the filters"""
        self.order('C-F', sealed('ActiveFilter0;2;0;never;1\r\n'), name='0999-01.eml')
        self.smtp.refuse = {EVE: '550 no such user'}
        self.order('E-N', ROM_SEND)
        report, = self.look()
        self.assertEqual(report.subject, b'Non-Delivery Report\0')
        self.assertIn('sent to: %s \nfor the following reason: 550 no such user' % EVE, report.text)
        self.assertEqual([to for to, _ in self.sent()], [[BOB, 'c@example.org', 'd@example.org']])
        self.assertEqual((self.orders(), self.look()), ([], []))

    def test_later(self):
        """Refused for now: only that recipient is tried again, one copy in the folder"""
        self.smtp.refuse = {EVE: '451 later'}
        self.order('E-N', ROM_SEND)
        self.link.step()
        self.smtp.refuse = {}
        self.link.step()
        self.assertEqual((len(self.smtp.mails), len(self.orders())), (1, 1))
        self.due()
        self.assertEqual(self.sent()[1][0], [EVE])
        self.assertEqual(self.sent()[0][1]['Message-ID'], self.sent()[1][1]['Message-ID'])
        self.assertEqual((self.orders(), len(self.imap.folders['Gesendet'])), ([], 1))

    def test_copy_later(self):
        """The mailbox is away: the mail is sent once, the copy comes later"""
        self.link.step(look=True)
        self.imap.down = True
        self.order('E-N', ROM_SEND)
        self.link.step()
        self.assertEqual((len(self.smtp.mails), len(self.orders())), (1, 1))
        self.imap.down = False
        self.due()
        self.assertEqual((len(self.smtp.mails), self.orders()), (1, []))
        self.assertEqual(len(self.imap.folders['Gesendet']), 1)

    def test_copy_by_the_server(self):
        """A server that keeps a copy of what it sends: no second one"""
        original = desklink.Link._transmit

        def transmit(link, name, message, job):
            original(link, name, message, job)
            self.imap.folders['Gesendet'].append([99, message.as_bytes(), set()])
        self.order('E-N', ROM_SEND)
        with mock.patch.object(desklink.Link, '_transmit', transmit):
            self.link.step()
        self.assertEqual((len(self.imap.folders['Gesendet']), self.orders()), (1, []))

    def test_cannot_be_made(self):
        """A report, and the next order is carried out"""
        self.order('E-N', ROM_SEND)
        self.order('C-F', ROM_FILTERS, name='1001-01.eml')
        with mock.patch.object(desklink.Link, '_compose', side_effect=ValueError):
            report, = self.look()
        self.assertIn('the mail could not be made', report.text)
        self.assertEqual((self.orders(), len(self.state()['filters'])), ([], 3))

    def test_attachment_not_whole(self):
        self.order('E-N', ROM_SEND, [(mailcipher.encrypt(KEY, b'a\0'), b'AAAA')])
        report, = self.look()
        self.assertIn('an attachment did not arrive whole', report.text)
        self.assertEqual(self.smtp.mails, [])


class Orders(Desk):
    CONTENTS = tuple(content(n) for n in (1, 2, 3))

    def inbox(self, _man=MAN):
        return subjects(self.imap.folders['INBOX'])

    def test_delete(self):
        self.look()
        self.imap.renumber()
        self.order('C-D', ROM_DELETE)
        self.link.step()
        self.assertEqual((self.inbox(), self.orders()), (['mail 3'], []))
        self.assertEqual(subjects(self.imap.folders['Trash']), ['mail 1', 'mail 2'])

    def test_delete_by_move(self):
        """A server with MOVE, and with folders known by their names only"""
        self.imap.move, self.imap.uidplus, self.imap.uses = True, False, {}
        self.look()
        self.order('C-D', ROM_DELETE)
        self.link.step()
        self.assertEqual((len(self.inbox()), len(self.imap.folders['Trash'])), (1, 2))

    def test_delete_unknown(self):
        """An id that was never given: nothing happens"""
        self.order('C-D', ROM_DELETE)
        self.link.step()
        self.assertEqual((len(self.inbox()), self.orders()), (3, []))

    def test_other_key(self):
        """Nothing is done, the mail is gone"""
        self.look()
        self.write_key(NEW_KEY)
        self.order('C-D', ROM_DELETE)
        self.order('E-N', ROM_SEND, name='1001-01.eml')
        self.link.step()
        self.assertEqual((len(self.inbox()), self.smtp.mails, self.orders()), (3, [], []))

    def test_filters(self):
        self.look()
        self.order('C-F', ROM_FILTERS)
        self.link.step()
        stored = [x[1:] for x in self.state()['filters']]
        self.assertEqual(stored, [[1, 0, 'Bob;x'], [2, 1, 'caf\xe9'], [5, 0, '20']])
        self.imap.add(content(4))
        self.imap.add(content(5, 'x' * 21000))
        self.imap.add(mail_of(Subject='Caf\xc9 today').as_bytes())
        self.assertEqual([x.subject for x in self.look()], [b'mail 5\0', b'Caf\xc9 today\0'])
        self.order('C-F', sealed('ActiveFilter0;1;0\r\n'))
        self.link.step()
        self.assertEqual(len(self.state()['filters']), 3)
        self.order('C-F', sealed('No filters present'))
        self.link.step()
        self.assertEqual(self.state()['filters'], [])

    def test_read_marks(self):
        first, second, _ = self.look()
        self.imap.folders['INBOX'][1][2].add(r'\Seen')
        self.order('C-C', sealed('X-PALM-ENTID: <1:%s>\r\nX-PALM-ENTID: <0:%s>\r\nX-PALM-ENTID: <%s>\r\n'
                                 % (first.ident, second.ident, first.ident)), subject=CONTROL_2)
        self.link.step()
        self.assertEqual([m[2] for m in self.imap.folders['INBOX']], [set(), set()])
        self.assertEqual(self.imap.folders['Trash'][0][2], {r'\Seen'})
        self.link.step(greet=True)
        self.assertEqual(self.mails()[0].subject, (CONTROL_2 % 'C-H').encode() + b'\0')

    def test_pause(self):
        """Mails that come during a pause come after it; mails from the Palm are sent"""
        self.look()
        self.order('S-P', sealed('???S-P-1'))
        self.link.step()
        self.imap.add(content(4))
        self.order('E-N', ROM_SEND)
        self.assertEqual((self.look(), len(self.smtp.mails)), ([], 1))
        self.order('S-T', sealed('no'))
        self.assertEqual(self.look(), [])
        self.order('S-T', sealed('???S-T-1'))
        self.link.step()
        self.assertEqual([x.subject for x in self.mails()], [b'mail 4\0'])

    def test_stop(self):
        self.order('S-D', sealed('???S-D-1'))
        with mock.patch.object(desklink.time, 'sleep', side_effect=AssertionError):
            desklink.run(self.link)
        self.assertEqual(self.orders(), [])


class NoTrash(Desk):
    CONTENTS = (content(1), content(2), content(3))
    TRASH = None

    def test_delete(self):
        self.look()
        self.order('C-D', ROM_DELETE)
        self.link.step()
        self.assertEqual(subjects(self.imap.folders['INBOX']), ['mail 3'])


class Program(Desk):
    def run_program(self, *arguments):
        out, command = io.StringIO(), ['desklink.py', '-a', self.file, '-k', self.key_file, *arguments]
        with mock.patch.object(sys, 'argv', command), contextlib.redirect_stdout(out):
            desklink.main()
        return out.getvalue()

    def test_commands(self):
        self.imap.add(content(1))
        self.run_program('once')
        self.run_program('welcome')
        self.assertEqual(len(self.mails(take=False)), 3)
        out = self.run_program('status')
        self.assertIn('01B001 ' + ME, out)
        self.assertIn('1 given, 3 not taken', out)

    def test_open_to_others(self):
        for path in (self.file, self.key_file):
            os.chmod(path, 0o640)
            with self.subTest(path=path), self.assertRaisesRegex(SystemExit, 'chmod 600'):
                self.run_program('once')
            os.chmod(path, 0o600)
        self.run_program('once')
        self.assertEqual(os.stat(self.key_file + '.state').st_mode & 0o777, 0o600)

    def test_log(self):
        """Neither key, password, address, subject nor text"""
        logging.disable(logging.NOTSET)
        self.smtp.refuse = {EVE: '550 no ' + EVE}
        self.imap.add(mail_of(Subject='Topic').as_bytes())
        self.order('E-N', ROM_SEND)
        self.order('C-D', b'AAAA', name='1001-01.eml')
        with self.assertLogs('desklink', 'DEBUG') as logs:
            self.link.step(look=True)
        text = '\n'.join(logs.output)
        for hidden in (mailservers.PASSWORD, base64.b64encode(KEY).decode(), BOB, EVE, ME, 'Topic', 'Caf'):
            self.assertNotIn(hidden, text)


class Text(unittest.TestCase):
    def test_apple_attachment(self):
        """An attachment inside multipart/alternative is found"""
        message = mailfile.parse(b'Content-Type: multipart/alternative; boundary=a\n\n--a\n\nplain\n--a\n'
                                 b'Content-Type: multipart/mixed; boundary=b\n\n--b\n'
                                 b'Content-Type: text/html\n\n<p>html</p>\n--b\n'
                                 b'Content-Type: application/pdf; name=a.pdf\n\nPDF\n--b--\n--a--\n')
        contents = desklink_mail.Contents(message)
        self.assertEqual((contents.texts, [x[:2] for x in contents.files]), (['plain'], [('a.pdf', b'PDF')]))

    def test_filter_rules(self):
        message = mailfile.parse(mail_of(Subject='Hello World').as_bytes())
        cases = ((2, 0, 'WORLD', True), (2, 1, 'world', False), (2, 1, 'hello', True), (2, 2, 'world', False),
                 (1, 1, BOB, True), (1, 1, '', False), (0, 0, ME, True), (3, 2, 'x', True),
                 (5, 0, '1', False), (5, 1, '1', True), (4, 0, '0', False), (4, 1, '1', True))
        now = desklink_mail.date_of(message).timestamp() - 1
        with mock.patch.object(desklink_mail.time, 'time', lambda: now):
            for what, rule, wanted, expected in cases:
                with self.subTest(what=what, rule=rule, wanted=wanted):
                    passes = desklink_mail.passes(message, 500, [['f', what, rule, wanted]])
                    self.assertEqual(passes, expected)


if __name__ == '__main__':
    unittest.main()
