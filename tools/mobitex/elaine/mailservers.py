"""Small SMTP, POP3 and IMAP servers on localhost for test_internet.py: one user, no TLS"""
import contextlib
import re
import socket
import threading

USER, PASSWORD = 'user1@example.org', 'secret'


class Server:
    """Accepts connections on a free port; handle(stream) serves one"""

    def __init__(self):
        self.commands = []
        self.socket = socket.create_server(('127.0.0.1', 0))
        self.port = self.socket.getsockname()[1]
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                connection, _ = self.socket.accept()
            except OSError:
                return
            threading.Thread(target=self._run, args=(connection,), daemon=True).start()

    def _run(self, connection):
        with connection, connection.makefile('rwb', buffering=0) as stream:
            try:
                self.handle(stream)
            except OSError:
                pass

    def handle(self, stream):
        raise NotImplementedError

    def close(self):
        with contextlib.suppress(OSError):
            self.socket.shutdown(socket.SHUT_RDWR)
        self.socket.close()

    def read(self, stream):
        """The next command, None at the end"""
        line = stream.readline()
        if not line:
            return None
        self.commands.append(line.decode().strip())
        return self.commands[-1]


def lines(*texts):
    return b''.join(text.encode() + b'\r\n' for text in texts)


class Smtp(Server):
    """Keeps the mails in .mails as (sender, recipients, content); .refuse is {recipient: reply}, .login the
    reply to a login"""

    def __init__(self):
        self.mails, self.refuse, self.login = [], {}, '235 ok'
        super().__init__()

    def handle(self, stream):
        stream.write(lines('220 test'))
        sender, recipients = '', []
        while (command := self.read(stream)) is not None:
            verb = command[:4].upper()
            address = (re.findall('<(.*?)>', command) or [''])[0]
            reply = '250 ok'
            if verb == 'EHLO':
                reply = '250-test\r\n250 AUTH PLAIN'
            elif verb == 'AUTH':
                reply = self.login
            elif verb == 'MAIL':
                sender, recipients = address, []
            elif verb == 'RCPT':
                reply = self.refuse.get(address, reply)
                recipients += [] if address in self.refuse else [address]
            elif verb == 'DATA':
                stream.write(lines('354 go on'))
                content = b''
                while (line := stream.readline()) not in (b'.\r\n', b''):
                    content += line
                self.mails.append((sender, recipients, content))
            stream.write(lines(reply))


class Mailbox(Server):
    """A server with mails, .mails being [[UID, content, flags]]"""

    def __init__(self, contents):
        self.mails = []
        self.next_uid = 1
        for content in contents:
            self.add(content)
        super().__init__()

    def add(self, content):
        self.mails.append([self.next_uid, content, set()])
        self.next_uid += 1


class Pop3(Mailbox):
    def handle(self, stream):
        stream.write(lines('+OK test'))
        mails, deleted = list(self.mails), []
        while (command := self.read(stream)) is not None:
            verb, _, argument = command.partition(' ')
            reply = lines('+OK')
            if verb == 'PASS' and argument != PASSWORD:
                reply = lines('-ERR wrong password')
            elif verb == 'CAPA':
                reply += lines('USER', 'UIDL', '.')
            elif verb == 'UIDL':
                reply += lines(*('%d id%d' % (n, mail[0]) for n, mail in enumerate(mails, 1)), '.')
            elif verb == 'RETR':
                reply += mails[int(argument) - 1][1].replace(b'\r\n.', b'\r\n..') + lines('.')
            elif verb == 'DELE':
                deleted.append(mails[int(argument) - 1])
            elif verb == 'QUIT':
                self.mails = [mail for mail in self.mails if mail not in deleted]
            stream.write(reply)


class Imap(Mailbox):
    validity = 7

    def renumber(self):
        """New UIDs for all mails, as after the folder was made anew"""
        self.validity += 1
        for mail in self.mails:
            mail[0] += 100
        self.next_uid += 100

    def _found(self, uids):
        """The mails of a UID set 'n' or 'n:*'; '*' is the last mail even when n is higher"""
        first, _, last = uids.partition(':')
        if not last:
            return [mail for mail in self.mails if mail[0] == int(first)]
        return [mail for mail in self.mails if mail[0] >= int(first)] or self.mails[-1:]

    def _uid(self, argument):
        verb, _, rest = argument.partition(' ')
        if verb == 'SEARCH':
            found = self.mails if rest == 'ALL' else self._found(rest.split()[1])
            return lines('* SEARCH ' + ' '.join(str(mail[0]) for mail in found))
        uids, _, what = rest.partition(' ')
        reply = b''
        for mail in self._found(uids):
            if verb == 'STORE':
                mail[2].add(what.split('(')[1].strip(')'))
                continue
            content = mail[1].partition(b'\r\n\r\n')[0] + b'\r\n\r\n' if 'HEADER' in what else mail[1]
            reply += b'* 1 FETCH (UID %d BODY[] {%d}\r\n%s)\r\n' % (mail[0], len(content), content)
        return reply

    def handle(self, stream):
        stream.write(lines('* OK test'))
        while (command := self.read(stream)) is not None:
            tag, verb, argument = (command + '  ').split(' ', 2)
            argument = argument.strip()
            reply, result = b'', 'OK done'
            if verb == 'CAPABILITY':
                reply = lines('* CAPABILITY IMAP4rev1')
            elif verb == 'LOGIN' and PASSWORD not in argument:
                result = 'NO wrong password'
            elif verb in ('SELECT', 'EXAMINE'):
                reply = lines('* %d EXISTS' % len(self.mails), '* OK [UIDVALIDITY %d]' % self.validity)
            elif verb == 'UID':
                reply = self._uid(argument)
            elif verb == 'EXPUNGE':
                self.mails = [mail for mail in self.mails if r'\Deleted' not in mail[2]]
            stream.write(reply + lines('%s %s' % (tag, result)))
