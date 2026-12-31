#!/usr/bin/env python3
"""Minimal Palm.Net "Elaine" (CTP proxy) behind osmocom's Mobitex gateway (--gateway 127.0.0.1:4061).

Datagrams from the base:  MAN (4, BE) | Palm UDP port (2) | server port (2, 0 = not sent) | CTP request
Datagrams to the base:    MAN (4, BE) | Palm UDP port (2) | server port (2) | RMP + CTP response
Returned by the base:     0x80 | 0x08 POSACK | traffic state (1) | MAN (3) | Palm port | server port | the
                          datagram's payload: one of ours the network returned (not delivered, put in the
                          mailbox, or delivered with POSACK; osmocom gateway.c). Logged.
CTP layout: docs/mobitex/10-ctp.md and the SDK's CTP.h (ctp.py). Requests are decoded and logged.
Mail both ways (mail.py, spool/: inbox/<MAN>/ to the Palm, sent/ from it; nothing lost with a lost
reply, 10-ctp 9.3); web clipping (pages.py): test pages at http://test.mobitex/, other hosts from
pages/<host>/ (HTML subset -> CML); https with our own key (ELAINE_KEYS, palmsec.py), else an error
reply, as for unknown commands (13-errors.md).
Activation (activation.py): datagrams 0x40 | sender (3) | addressee (3) | HPDATA payload, both ways, for the
activation MAN; returned ones 0xC0 | ...; and the activation page .../cgi-bin/activation.cgi.
New mail notices for the Palm i705 (mmgateway.py): with ELAINE_BASE_FIFO, the base's --fifo.
Mail contents and datagrams in hex, the passwords in them included, are logged only with ELAINE_DEBUG=1.
"""
import logging
import os
import socket
import sys
from typing import NamedTuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import activation  # noqa: E402
import clips_match  # noqa: E402
import ctp  # noqa: E402
import internet  # noqa: E402
import mail  # noqa: E402
import mailfetch  # noqa: E402
import mailsetup  # noqa: E402
import mailstore  # noqa: E402
import mmgateway  # noqa: E402
import pages  # noqa: E402
import rmp  # noqa: E402
import settings  # noqa: E402
from bitstream import BitReader, EndOfData  # noqa: E402

DATAGRAM_MAX = 4096
RECEIVE_TIMEOUT_S = 2.0       # how often a deactivation waiting in the spool is looked for
HEADER_BYTES = 8              # MAN, Palm port, server port
TYPE_ACTIVATION = 0x40        # HPDATA for the activation MAN (gateway.c), passed on as it is
TYPE_RETURNED = 0x80          # one of our datagrams the network returned
RETURNED_POSACK = 0x08
RETURNED_STATE = 0x07
ACTIVATION_HEADER_BYTES = 7   # type, sender, addressee
STRANGERS_LOGGED = 100        # addresses logged at most when datagrams come from others than the base
MSGGEN_MAX = 8192
EMPTY_URLS = ('http:///', 'http://')
DOWNLOAD_TYPE = b'application/octet-stream'   # content type of the i705 activation download
MMGATEWAY_TYPE = b'text/plain'                # content type of the i705 mail gateway's answers
TRAFFIC_STATES = ('OK', 'FROM_MAIL', 'IN_MAIL', 'NO_TRANSFER', 'ILLEGAL', 'CONGEST', 'ERROR', 'BUSY')
TEST_COMMAND_NAMES = {ctp.CMD_ECHO: 'echo', ctp.CMD_MSGGEN: 'message generation', ctp.CMD_DISCARD: 'discard'}

log = logging.getLogger('elaine')


class Keys:
    """The https keys of ELAINE_KEYS (palmsec.py genkey files), by key version; read when first needed"""

    def __init__(self):
        self.by_version = None

    def get(self):
        if self.by_version is None:
            import palmsec
            by_version = {}
            for file in settings.KEY_FILES:
                key = palmsec.Key.load(file)
                by_version[key.version] = key
                log.info('elaine: https key version %d from %s', key.version, file)
            self.by_version = by_version
        return self.by_version


KEYS = Keys()


def hex_text(data):
    """Bytes in hex for the end of a log line, only with ELAINE_DEBUG"""
    return ': ' + data.hex() if settings.DEBUG else ''


def test_command(request):
    """Echo: the request's data back; MsgGen: dataSize bytes 0, 1, 2, ...; Discard: no data"""
    size = request.test.data_size
    if request.cmd == ctp.CMD_ECHO:
        data = request.test.data
    elif request.cmd == ctp.CMD_MSGGEN:
        data = bytes(i & 0xFF for i in range(min(size, MSGGEN_MAX)))
    else:
        data = b''
    log.info('  CTP %s: %d bytes', TEST_COMMAND_NAMES[request.cmd], size)
    return ctp.data_response(data)


def secure_answer(request):
    """The reply to an encrypted request: errors in the clear (the Palm reads them before any
    decryption), a page as U rspSize, U result 0, ALIGN, then the sealed head and content"""
    import palmsec
    keys = KEYS.get()
    if not keys:
        return ctp.url_error('Secure pages are not served by this proxy.')
    if request.cmd != ctp.CMD_URL:
        return ctp.url_error('CTP command %d is not served by this proxy.' % request.cmd)
    try:
        # the CTP key index names the encryption scheme; command 5 is refused, so a Palm OS 4.1 unit
        # mixes 8 zero bytes into its session key (palmsec.py)
        session, plain = palmsec.open_request(keys, request.sealed, request.key_index or palmsec.SCHEME_PLAIN)
    except ValueError as e:
        log.info('  https request not decrypted: %s', e)
        return ctp.url_error('Secure request not readable here: %s.' % e)
    log.info('  https, key version %d, seq %d%s', session.version, session.seq, hex_text(plain))
    try:
        body = ctp.decode_url_body(BitReader(plain))
    except EndOfData:
        log.info('  https request too short to decode')
        return ctp.url_error('Secure request not readable here: too short.')
    if settings.DEBUG:
        log.info('  %s', ' '.join('%s=%s' % item for item in vars(body).items() if item[1] is not None))
    else:
        log.info('  url=%s', body.url.partition('?')[0])
    result = pages.url_result(body.url, body.post)
    if isinstance(result, pages.ErrorReply):
        return result.response
    head = ctp.secure_head(compressed_with(body))
    content = pages.converted(result, conversion_of(body), from_os41(body)).content
    return ctp.data_response(palmsec.seal_response(session, head + content))


def conversion_of(url):
    """The conversion a URL request asks for (ctpExtConvertTo), 5-bit CML without it"""
    extensions = dict(url.extensions or [])
    return extensions[ctp.EXT_CONVERT_TO][0] if extensions.get(ctp.EXT_CONVERT_TO) else ctp.CONV_CML


def from_os41(url):
    """A URL request from Palm OS 4.1: only its INet library writes request extensions above
    ctpExtConvertTo; the requests of Palm OS 3.2 and 3.5 are the same"""
    return max((ext_id for ext_id, _ in url.extensions or []), default=0) > ctp.EXT_CONVERT_TO


def compressed_with(url):
    """The response extensions a URL request needs: compressed-with 5-bit CML after conversion 4"""
    extensions = dict(url.extensions or [])
    if extensions.get(ctp.EXT_CONVERT_TO) and extensions[ctp.EXT_CONVERT_TO][0] == ctp.CONV_BEST:
        return [(ctp.EXT_COMPRESSED_WITH, bytes([ctp.CONV_CML]))]
    return []


def url_answer(url, man):
    """The reply to a URL request in the clear from MAN man"""
    if url.url in EMPTY_URLS:
        # The INet library sends this empty URL when a request of more than one datagram found no
        # "multi-packet address" yet (netErrStaleMultiPktAddr): it learns the address from the source of
        # any reply, reads a few bytes and closes the socket (the application then sends the request
        # again). Anything more than one datagram would only be lost: the smallest page.
        log.info('  empty URL (multi-datagram address probe): the smallest page')
        return ctp.url_page(pages.TEST_PAGES['min']())
    extensions = dict(url.extensions or [])
    conversion = conversion_of(url)
    if pages.split_url(url.url) == (pages.TEST_HOST, mailsetup.PATH):
        log.info('  mail settings for MultiMail')
        return mailsetup.answer(man, conversion)
    if conversion == ctp.CONV_NONE and pages.split_url(url.url)[1] == activation.DOWNLOAD_PATH:
        body = activation.download(man, url.url, settings.SPOOL, settings.DOMAIN)
        if body is None:
            return ctp.url_error('This unit is not activated here.')
        return ctp.native_page(body, [(ctp.EXT_CONTENT_TYPE, DOWNLOAD_TYPE)])
    if conversion == ctp.CONV_NONE and pages.split_url(url.url)[0].split(':')[0] == mmgateway.HOST:
        if ctp.EXT_INC_HTTP_RESPONSE in extensions:
            log.info('  MultiMail asked for the HTTP header, which is not sent')
        return ctp.native_page(mmgateway.answer(man, url.post), [(ctp.EXT_CONTENT_TYPE, MMGATEWAY_TYPE)])
    if conversion in (ctp.CONV_NONE, ctp.CONV_NONE_LZ77):
        return pages.native_response(url.url, url.post, conversion, ctp.EXT_INC_HTTP_RESPONSE in extensions,
                                     url.max_kb, url.part)
    supported = (extensions.get(ctp.EXT_COMPRESS_SUPPORTED) or b'\0')[0]
    takes_primer1 = conversion == ctp.CONV_BEST and supported & ctp.COMPRESS_LZ77_PRIMER1
    primer = pages.primer1() if takes_primer1 else None
    return pages.url_response(url.url, url.post, compressed_with(url), conversion, primer, from_os41(url))


def ctp_answer(man, request):
    """The CTP response to a decoded request"""
    if request.encrypted:
        return secure_answer(request)
    if request.cmd == ctp.CMD_MAIL:
        refusal = mail.authentication_error(man, request.mail)
        if refusal:
            return ctp.mail_error(mail.error_text(request.mail, refusal), mail.ERR_AUTHENTICATION)
        return mail.answer(man, request.mail)
    if request.cmd in ctp.TEST_COMMANDS:
        return test_command(request)
    if request.cmd == ctp.CMD_URL:
        return url_answer(request.url, man)
    return ctp.url_error('CTP command %d is not served by this proxy.' % request.cmd)


def answer(man, request_bytes):
    """(server port, RMP datagrams) for a request, or None (no answer)"""
    try:
        request = ctp.decode_request(request_bytes)
    except EndOfData:
        log.info('  request too short to decode')
        return None
    if settings.DEBUG:
        log.info('  %s', request.describe())
    elif request.url:
        log.info('  url=%s', clips_match.logged_url(request.url.url))
    if request.version != ctp.VERSION:
        return None
    return settings.CTP_PORT, rmp.split(ctp_answer(man, request))


class Datagram(NamedTuple):
    """A request from the base"""
    man: int
    palm_port: int
    server_port: int
    payload: bytes


def parse_datagram(data):
    return Datagram(int.from_bytes(data[0:4], 'big'), int.from_bytes(data[4:6], 'big'),
                    int.from_bytes(data[6:8], 'big'), data[HEADER_BYTES:])


def log_returned(data):
    """One of our datagrams the network returned (gateway.c): logged"""
    state = TRAFFIC_STATES[data[0] & RETURNED_STATE]
    posack = ' (positive acknowledgement)' if data[0] & RETURNED_POSACK else ''
    if data[0] & TYPE_ACTIVATION:
        log.info('returned: activation reply to MAN=%06X, traffic state %s%s',
                 int.from_bytes(data[1:4], 'big'), state, posack)
    else:
        log.info('returned: MAN=%06X port %d, traffic state %s%s, %d bytes',
                 int.from_bytes(data[1:4], 'big'), int.from_bytes(data[4:6], 'big'), state, posack,
                 len(data) - HEADER_BYTES)


class Server:
    """The UDP side: requests from the base, replies and the network's own orders to it"""

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(settings.LISTEN)
        self.sock.settimeout(RECEIVE_TIMEOUT_S)
        self.gateway = settings.GATEWAY
        self.reassembly = rmp.Reassembly()
        self.waiting_told = False
        self.fifo_told = False
        self.strangers = set()      # addresses whose datagrams were dropped, for logging each once
        log.info('elaine: listening on %s:%d', *settings.LISTEN)

    def send_deactivations(self):
        """Deactivations written into the spool, to the base once it is known"""
        if self.gateway:
            for man, payload in activation.deactivate_requests(settings.SPOOL):
                self.sock.sendto(bytes([TYPE_ACTIVATION]) + man.to_bytes(3, 'big')
                                 + activation.ACT_MAN.to_bytes(3, 'big') + payload, self.gateway)
            return
        path = os.path.join(settings.SPOOL, 'deactivate.txt')
        if not self.waiting_told and os.path.exists(path) and os.path.getsize(path):
            log.info('elaine: a deactivation waits until the base is known '
                     '(ELAINE_GATEWAY or its first datagram)')
            self.waiting_told = True

    def send_notices(self):
        """A notice for each mail waiting for a Palm that uses MultiMail and those mbxmail.py asks for, as
        lines to the base's FIFO. Without a base that reads it the mail stays in the inbox."""
        waiting = [(man, name) for man in mmgateway.units() for name in mailstore.settled(man)]
        again = mmgateway.requests()
        if not waiting and not again:
            return
        try:
            fifo = os.open(settings.BASE_FIFO, os.O_WRONLY | os.O_NONBLOCK)
            try:
                def send(man, text):
                    os.write(fifo, b'TEXTHEX %06X %s\n' % (man, text.hex().encode()))
                for man, name in waiting:
                    mmgateway.announce(man, name, send)
                for man, uid in again:
                    mmgateway.announce_again(man, uid, send)
            finally:
                os.close(fifo)
            self.fifo_told = False
        except OSError as e:
            if not self.fifo_told:
                log.info('elaine: mail waits, no new mail notice: %s', e)
                self.fifo_told = True

    def activation(self, data, peer):
        reply = activation.handle(data, KEYS.get(), settings.SPOOL)
        if reply is not None:
            self.sock.sendto(reply, peer)
            log.info('  activation reply, %d bytes%s', len(reply) - ACTIVATION_HEADER_BYTES,
                     hex_text(reply[ACTIVATION_HEADER_BYTES:]))

    def request(self, data, peer):
        datagram = parse_datagram(data)
        log.info('request MAN=%06X port %d -> %d, %d bytes%s', datagram.man, datagram.palm_port,
                 datagram.server_port, len(datagram.payload), hex_text(datagram.payload))
        try:
            whole = self.reassembly.collect(datagram.man, datagram.palm_port, datagram.payload)
        except EndOfData:
            log.info('  request too short to decode')
            return
        if whole is None:
            return
        reply = answer(datagram.man, whole)
        if reply is None:
            return
        server_port, datagrams = reply
        for part in datagrams:
            self.sock.sendto(data[0:6] + server_port.to_bytes(2, 'big') + part, peer)
            log.info('  response from port %d, %d bytes%s', server_port, len(part), hex_text(part))

    def receive(self, data, peer):
        """One datagram from the base; one from another address is dropped, logged once per address"""
        if peer[0] != settings.BASE_HOST or settings.BASE_PORT is not None and peer[1] != settings.BASE_PORT:
            if peer not in self.strangers and len(self.strangers) < STRANGERS_LOGGED:
                self.strangers.add(peer)
                log.info('datagram from %s:%d dropped: not the base (ELAINE_BASE)', *peer)
            return
        self.gateway = peer
        if len(data) < HEADER_BYTES:
            return
        if data[0] == TYPE_ACTIVATION:
            self.activation(data, peer)
        elif data[0] & TYPE_RETURNED:
            log_returned(data)
        else:
            self.request(data, peer)

    def attempt(self, what, step, *arguments):
        """One step of the server: an error in it is logged with its trace and costs only this step"""
        try:
            step(*arguments)
        except Exception:  # noqa: BLE001
            log.exception('elaine: %s failed', what)

    def run(self):
        while True:
            self.attempt('deactivation', self.send_deactivations)
            if settings.BASE_FIFO:
                self.attempt('new mail notice', self.send_notices)
            try:
                data, peer = self.sock.recvfrom(DATAGRAM_MAX)
            except socket.timeout:
                continue
            self.attempt('request', self.receive, data, peer)


def start_internet_mail():
    """Sending and receiving through the mail accounts of ELAINE_MAIL_ACCOUNTS"""
    internet.warn_readable()
    internet.repeat(internet.send_queue, internet.QUEUE_STEP_S)
    internet.repeat(mailfetch.Poller().step, mailfetch.STEP_S)


def main():
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s', datefmt='%H:%M:%S',
                        stream=sys.stdout)
    if settings.MAIL_ACCOUNTS:
        start_internet_mail()
    Server().run()


if __name__ == '__main__':
    sys.exit(main())
