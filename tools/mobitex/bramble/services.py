"""The handheld's other services: registration, the web browser (IPPP), messages by PIN, the address
lookup (ALP)"""
import os
import threading

import ippp
import rimproto as rp
from settings import ALP_SERVICE, IPPP_SERVICE, MAN, REG_MAN, REG_PORT, SPOOL, STORED, WEB, WEB_IDLE_S, log

ADDRESS_BOOK_KEYS = ('name', 'email', 'phone', 'fax', 'pager', 'pin', 'company')
LOOKUP_KEYS = ('name', 'email', 'company')
WEB_OFF = 503
WEB_FAILED = 502


class Services:
    """Registration, browser, PIN messages, lookup (a part of Bramble)"""

    def registration(self, h, dg):
        """A handheld's registration request (to the registration MAN, port 3): answer from
        that MAN with a host routing table of one record, our gateway MAN as the default. The
        request comes from a handheld without a gateway, such as a wiped one, and from its menu
        item Register Now: its service book is sent again with its next message to the gateway."""
        log('MAN %06X: registration request %s' % (h.man, rp.registration_text(dg.data)))
        did = h.new_datagram_id()
        for part in rp.mdp_build(did, rp.registration_reply(MAN), sport=REG_PORT, dport=REG_PORT):
            self.send_mpak(h.man, part, sender=REG_MAN)
        log('MAN %06X: registered, gateway %06X' % (h.man, MAN))
        h.state['registered'] = MAN
        h.forget_service_book()
        h.save()

    def browser(self, h, content):
        """A datagram of the handheld's web browser (IPPP): collect the request; when it is
        complete fetch it in the background and send the answer back."""
        try:
            dg = ippp.decode_datagram(content)
        except ValueError as e:
            log('MAN %06X: browser datagram not decoded (%s): %s' % (h.man, e, content.hex()))
            return
        conn = h.web.setdefault(dg.conn_id, ippp.Connection(dg.conn_id))
        state = conn.feed(dg)
        if state == 'closed':
            log('MAN %06X: browser connection %d closed' % (h.man, dg.conn_id))
            h.web.pop(dg.conn_id, None)
        elif state == 'request':
            req = conn.request()
            log('MAN %06X: browser %s %s (host %s:%s)' % (h.man, req.method, req.path, conn.host, conn.port))
            if not WEB:
                self.done.put((h, conn, ippp.error_response(WEB_OFF, 'The web gateway is off.', req=req)))
                return

            def work():
                try:
                    ans = ippp.fetch(req, conn.host, conn.port)
                except Exception as e:  # noqa: BLE001  any failure becomes an answer, never a lost request
                    ans = ippp.error_response(WEB_FAILED, 'Bramble: %s' % e, req=req)
                self.done.put((h, conn, ans))
            threading.Thread(target=work, daemon=True).start()

    def browser_answers(self):
        while not self.done.empty():
            h, conn, ans = self.done.get_nowait()
            dgs = conn.response_datagrams(ans)
            log('MAN %06X: browser answer, %d datagrams' % (h.man, len(dgs)))
            for d in dgs:
                g = rp.gme_build(h.new_txid(), rp.container_build(d.encode(), STORED),
                                 [(rp.GME_TAG_GATEWAY, IPPP_SERVICE)], ctype=b'IPPP')
                self.send_datagram(h, g, 'browser datagram %d' % d.seq)
            h.web.pop(conn.conn_id, None)

    def expire_browser(self, h, now):
        """Browser connections without a datagram for WEB_IDLE_S: their request will not complete"""
        for cid, conn in list(h.web.items()):
            if now - conn.last > WEB_IDLE_S:
                del h.web[cid]
                log('MAN %06X: browser connection %d idle, dropped' % (h.man, cid))

    def relay_pin(self, h, g, pin):
        """A message from one handheld to another by PIN comes to the gateway (encrypted with
        the handhelds' PIN key): pass it on unchanged to the MAN = PIN, the destination field
        (0x20) replaced by the sender's PIN (0x10)."""
        to = self.handheld(int(pin))
        fields = [(rp.GME_TAG_GATEWAY, str(h.man).encode()) if t == rp.GME_TAG_SERVICE else (t, v)
                  for t, v in g.fields]
        g2 = rp.gme_build(g.txid, g.content, fields, ctype=g.ctype)
        log('MAN %06X: PIN message to %s (MAN %06X), relayed' % (h.man, pin, to.man))
        self.send_datagram(to, g2, 'PIN message from %d' % h.man, 'pin:%d' % h.man)

    def lookup(self, h, content):
        """An address lookup from the handheld: search spool/addressbook.txt (lines
        name;email;phone;fax;pager;pin;company) in name, e-mail and company."""
        try:
            q = rp.alp_parse_request(content)
        except ValueError as e:
            log('MAN %06X: lookup not decoded (%s): %s' % (h.man, e, content.hex()))
            return
        found = address_book_search(q.query if q.query is not None else '')
        count = q.count or rp.ALP_COUNT_DEFAULT
        page = found[q.offset:q.offset + count]
        log('MAN %06X: lookup %r: %d found, %d sent from %d'
            % (h.man, q.query, len(found), len(page), q.offset))
        answer = rp.container_build(rp.alp_build_results(q.id, page, len(found)), STORED)
        g = rp.gme_build(h.new_txid(), answer, [(rp.GME_TAG_GATEWAY, ALP_SERVICE)], ctype=b'ALP')
        self.send_datagram(h, g, 'lookup answer')


def address_book_search(query):
    """The entries of spool/addressbook.txt whose name, e-mail and company hold every word of the query,
    each as [(field, value)]"""
    found = []
    try:
        with open(os.path.join(SPOOL, 'addressbook.txt'), encoding='utf-8') as f:
            for line in f:
                if not line.strip() or line.startswith('#'):
                    continue
                values = [x.strip() for x in line.rstrip('\n').split(';')]
                rec = dict(zip(ADDRESS_BOOK_KEYS, values))  # noqa: B905  a line may hold fewer fields
                hay = ' '.join(rec.get(k, '') for k in LOOKUP_KEYS).lower()
                if all(w in hay for w in query.lower().split()):
                    found.append([(k, rec.get(k, '')) for k in ADDRESS_BOOK_KEYS])
    except OSError:
        pass
    return found
