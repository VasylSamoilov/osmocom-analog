"""The registration page http://mymail.palm.com/MobileReg of the Palm i705. The program behind the mail
notification settings asks for it, and Palm's installer on the PC; the fields are in the query or in the body:

  func=i705-Notify&HSN=<serial number>&MAN=<decimal>&Op=A                       the Business account is in use
  func=i705-MailstoreNotify&HSN=...&MAN=...&Mailbox=<E or C>&Enable=<Y or N>    new mail notices on or off
  func=i705-NotifyFilter&HSN=...&MAN=...&Version=1.0, body Filter=...           rules for the notices

Mailbox E is the Business account, C the Palm.com account. The answer to all of them is the line 'OK': the
Palm looks for 'OK' CR LF, the installer for a text that begins with 'ok' in any case. For an error the Palm
shows the second line, and the installer looks for a number other than 0 and 606 at the start.
state/<MAN>.notify.json keeps {mailbox: false} for notices that are switched off. The rules are not used."""
import logging
from urllib.parse import parse_qs

import mailstore

HOST, PATH = 'mymail.palm.com', 'MobileReg'
MAILBOX_BUSINESS, MAILBOX_PALM = 'E', 'C'
MAILBOXES = (MAILBOX_BUSINESS, MAILBOX_PALM)
SWITCH = {'Y': True, 'N': False}
MAN_MAX = 0xFFFFFF
STATE = 'notify.json'
ANSWER_OK = b'OK\r\n'
ANSWER_ERROR = b'600\r\nThis request is not known here.\r\n'
CONTENT_TYPE = 'text/plain'

log = logging.getLogger('elaine')


def wanted(man, mailbox):
    """Whether the Palm wants notices of new mail in this mailbox; it does until it says otherwise"""
    return mailstore.load_json(mailstore.state_path(man, STATE)).get(mailbox, True)


def _switch(man, mailbox, enable):
    path = mailstore.state_path(man, STATE)
    mailstore.save_json(path, {**mailstore.load_json(path), mailbox: enable})
    log.info('  MobileReg: MAN %06X, notices for mailbox %s %s', man, mailbox, 'on' if enable else 'off')


def _fields(url, post):
    query = url.partition('?')[2] + '&' + (post or b'').decode('latin-1')
    return {name: values[0] for name, values in parse_qs(query).items()}


def answer(url, post=None):
    """(bytes, MIME type) of the answer to a request for this page"""
    fields = _fields(url, post)
    function, man = fields.get('func', ''), fields.get('MAN', '')
    known = man.isascii() and man.isdigit() and int(man) <= MAN_MAX and int(man) in mailstore.palms()
    mailbox, enable = fields.get('Mailbox'), SWITCH.get(fields.get('Enable'))
    if known and function == 'i705-MailstoreNotify' and mailbox in MAILBOXES and enable is not None:
        _switch(int(man), mailbox, enable)
    elif known and function in ('i705-Notify', 'i705-NotifyFilter'):
        log.info('  MobileReg: MAN %06X, %s', int(man), function)
    else:
        log.info('  MobileReg: refused')
        return ANSWER_ERROR, CONTENT_TYPE
    return ANSWER_OK, CONTENT_TYPE
