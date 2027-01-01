#!/usr/bin/env python3
"""The service book of a handheld: its service records sent, sent again when they change, and a mail that
tells the user about it. Run as a program it prints the status of every handheld's services:

  BRAMBLE_SPOOL=<spool> python3 service_book.py

The state file of a handheld has under "services", for each service id (UID):
  name, version            what was sent last; the version is a checksum of the whole record
  sent, received           time of sending, and of the handheld's acknowledgement (null: none yet)
  notify                   true: the user is to be told about this record
  notified, notice_received   the same two times for the mail that tells the user
A new or changed record starts again with the last four empty.
"""
import hashlib
import json
import os
import sys
import time

import rimproto as rp
from handheld import load_state
from settings import (ADDRESS_TYPES, ALP_SERVICE, IPPP_SERVICE, KEY_NAME, KEY_SERVICE, KEYS, MAN, SERVICE,
                      SERVICE_BOOK_AGAIN_S, SPOOL, STORED, address_of, log)

RECORD_PATH = 'sb:'             # what an Outgoing datagram carries: 'sb:<UID>', a record
NOTICE_PATH = 'sbnote:'         # 'sbnote:<UID>,<UID>...', the mail about these records
VERSION_DIGITS = 8
NOTICE_SUBJECT = 'Services updated'
NOTICE_TEXT = ('New or changed on this handheld: %s.\n\n'
               'Open Options > Service Book. If an entry is bold, open it and choose Accept.\n')


def _clock(seconds):
    return time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(seconds)) if seconds else 'no'


def service_records(man):
    """(UID, name, record) of each service a handheld is to have: mail (CMIME), address lookup (ALP) and
    the web browser (IPPP)"""
    key = KEYS.get(man)
    mail_uid, mail_name = (KEY_SERVICE, 'Bramble secure') if key else (SERVICE, 'Bramble')
    for cid, uid, name, desc, types in (
            ('CMIME', mail_uid.decode(), mail_name, 'Bramble gateway', ADDRESS_TYPES),
            ('ALP', ALP_SERVICE.decode(), 'Bramble lookup', 'Bramble address lookup', None),
            ('IPPP', IPPP_SERVICE.decode(), 'Bramble web', 'Bramble web gateway', None)):
        yield uid, name, rp.service_book_build(uid, MAN, name=name, address=address_of(man), cid=cid,
                                               description=desc, address_types=types,
                                               key=key if cid == 'CMIME' else None, key_name=KEY_NAME)


class ServiceBook:
    """The service records of the handhelds (a part of Bramble)"""

    def ensure_service_book(self, h):
        """The handheld's programs have no service without a service record. Send each record that the
        handheld has not acknowledged in its present version; one that came back or is not acknowledged
        within two minutes is sent again. The user is told about all but the first set of records."""
        have = set(h.state.get('service_books', []))
        if h.state.get('service_book'):
            have.add(h.state['service_book'])
        services = h.state.setdefault('services', {})
        first = not have and not services
        now = time.time()
        for uid, name, record in service_records(h.man):
            version = hashlib.sha256(record).hexdigest()[:VERSION_DIGITS]
            entry = services.get(uid)
            if uid in have and entry is None:   # a state file without versions: taken as up to date
                services[uid] = {'name': name, 'version': version}
                h.save()
                continue
            waiting = now - h.sb_sent.get(uid, 0) < SERVICE_BOOK_AGAIN_S
            if uid in have and entry['version'] == version or waiting:
                continue
            again = entry and entry['version'] == version and entry.get('sent') and not entry['received']
            services[uid] = {'name': name, 'version': version, 'sent': int(now), 'received': None,
                             'notify': entry['notify'] if again else not first, 'notified': None,
                             'notice_received': None}
            h.state['service_books'] = sorted(set(h.state.get('service_books', [])) - {uid})
            h.save()
            h.sb_sent[uid] = now
            self.send_datagram(h, rp.service_book_gme(h.new_txid(), record),
                               'service book %s (%s, version %s)' % (uid, name, version), RECORD_PATH + uid)
        self.notify_services(h)

    def notify_services(self, h):
        """One mail about all new or changed records, once the handheld has acknowledged them. It is not
        enciphered, so that it can be read before a record with a new key is accepted."""
        due = {uid: e for uid, e in h.state.get('services', {}).items()
               if e.get('notify') and e.get('received') and not e.get('notice_received')}
        now = time.time()
        if not due or h.sb_sent or now - h.sb_notice < SERVICE_BOOK_AGAIN_S:
            return
        text = NOTICE_TEXT % ', '.join(e['name'] for e in due.values())
        head = {'From': 'Bramble <%s>' % address_of(MAN), 'Subject': NOTICE_SUBJECT}
        ref = self.keep_sent(h, head, text)
        content = rp.mail_build(head['From'], str(h.man), NOTICE_SUBJECT, text.encode('latin-1', 'replace'),
                                ref=ref)
        for e in due.values():
            e['notified'] = int(now)
        h.save()
        h.sb_notice = now
        self.send_datagram(h, rp.gme_build(h.new_txid(), rp.container_build(content, STORED),
                                           [(rp.GME_TAG_GATEWAY, SERVICE)]),
                           'notice about services %s' % ','.join(due), NOTICE_PATH + ','.join(due))

    def service_acknowledged(self, h, path):
        """The handheld has a record, or the mail about some"""
        services = h.state.setdefault('services', {})
        if path.startswith(NOTICE_PATH):
            h.sb_notice = 0
            for uid in path[len(NOTICE_PATH):].split(','):
                if services.get(uid, {}).get('notified'):
                    services[uid]['notice_received'] = int(time.time())
        else:
            uid = path[len(RECORD_PATH):]
            if h.sb_sent.pop(uid, None) is None:    # forgotten meanwhile, it is sent again
                return
            services[uid]['received'] = int(time.time())
            h.state['service_books'] = sorted(set(h.state.get('service_books', [])) | {uid})
        h.save()
        self.notify_services(h)

    def service_lost(self, h, path):
        """A record or the mail about some did not reach the handheld: it goes again with the next mail
        or contact"""
        if path.startswith(NOTICE_PATH):
            h.sb_notice = 0
        else:
            h.sb_sent.pop(path[len(RECORD_PATH):], None)
        log('MAN %06X: %s not delivered, sent again later' % (h.man, path))


def print_status():
    names = sorted(os.listdir(os.path.join(SPOOL, 'state')))
    for man in [int(n[:-len('.json')], 16) for n in names if n.endswith('.json')]:
        state = load_state(man)
        print('handheld %06X (%d)' % (man, man))
        for uid, e in sorted(state.get('services', {}).items()):
            print('  %s  %-16s version %s' % (uid, e['name'], e['version']))
            if 'sent' not in e:
                print('      given before versions were kept')
                continue
            print('      sent %s, received %s' % (_clock(e['sent']), _clock(e['received'])))
            if e['notify']:
                print('      user notified %s, notice received %s'
                      % (_clock(e['notified']), _clock(e['notice_received'])))
        if 'key_in_use' in state:
            print('  last mail from it encrypted: %s' % json.dumps(state['key_in_use']))


if __name__ == '__main__':
    print_status()
    sys.exit(0)
