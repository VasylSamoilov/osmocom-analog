"""iMessenger's mail exchange (docs/mobitex/10-ctp.md section 9): each request carries the Palm's outgoing
mails and asks for what waits; nothing is lost with a lost reply (9.3)."""
import functools
import logging
import os
import time
from typing import NamedTuple

import ctp
import internet
import mailfile
import mailstore
import mailtext
import settings

REPLY_MAILS_MAX = 50          # new mails in one reply
REPLY_TEXT_MAX = 5000         # bytes of mail text in one reply
ERR_UNKNOWN_RECIPIENT = 0x02260309     # docs/mobitex/13-errors.md 3.4 variant: the mail stays in the Outbox
ERR_TOO_BIG = 0x02280808               # 13-errors.md 3.5: "Request too big"
REFUSED_RECIPIENT, REFUSED_SIZE = 'recipient', 'size'
REFUSAL_CODES = {REFUSED_RECIPIENT: ERR_UNKNOWN_RECIPIENT, REFUSED_SIZE: ERR_TOO_BIG}
ERR_MESSAGE_UNAVAILABLE = 0x01F40006   # class 6: "Message Unavailable" (13-errors.md)
ERR_AUTHENTICATION = 0x02260503        # 13-errors.md 3.4
GET_NEXT, GET_REST = 0, 1     # GetMore.choice; any other value: that many characters
FLAG_MORE = 1                 # mail_response flags: more mails wait
FLAG_DROP_HELD = 4            # the Palm drops ids it already holds, for the mails sent again
COMPLETE = (0, 1)             # the request's message id when the last reply arrived whole
NO_CHECK = (0, 0)             # the same of a request that only sends or gets more of a mail
DAY_S = 86400
# The request's message id (0, this number) after the out of sync dialog: how many days back the mails are
# sent again. "All Msgs" (2) is limited to 30 days, the time iMessenger's texts give for mails in the mailbox.
OUT_OF_SYNC_DAYS = {5: 3, 9: 7, 16: 14, 2: 30}
ERROR_TEXT_MAX = 200          # characters

log = logging.getLogger('elaine')


class Outgoing(NamedTuple):
    """A mail to the Palm, as it goes into a reply"""
    data: bytes
    record: ctp.NewMail
    fields: list


def _confirmed(man, state, msgid_word, msgid_long):
    """Drops from the state the mails the Palm confirms; the mails to send again: those not confirmed and,
    after the out of sync dialog, all of the time chosen there"""
    if (msgid_word, msgid_long) == COMPLETE:
        state.pending = [e for e in state.pending if e.message_id > state.last_max]
        state.again = []
    elif msgid_word:
        state.pending = [e for e in state.pending if e.message_id > msgid_word]
        state.again = [e for e in state.again if e.message_id > msgid_word]
    elif msgid_long:
        days = OUT_OF_SYNC_DAYS.get(msgid_long, 0)
        state.again = mailstore.delivered_since(man, time.time() - days * DAY_S)
    resend = sorted({*state.pending, *state.again}) if (msgid_word or msgid_long > 1) else []
    if resend:
        log.info('  last reply not complete (request id %d/%d): %d mails again',
                 msgid_word, msgid_long, len(resend))
    return resend


def _unreachable(man, recipients):
    return [x for x in recipients if mailstore.local_man(x) is None and not internet.can_send(man, x)]


def refusal(man, text, recipients):
    """Why a mail from the Palm of this MAN is not accepted: REFUSED_RECIPIENT, REFUSED_SIZE, or None. One
    recipient that cannot be reached refuses the whole mail: it stays on the Palm, and nobody gets it twice
    when it is sent again."""
    unknown = _unreachable(man, recipients)
    if unknown or not recipients:
        log.info('  mail from the Palm refused: unknown recipient %s', ', '.join(unknown) or '(none)')
        return REFUSED_RECIPIENT
    if len(text) > settings.SEND_MAX:
        log.info('  mail from the Palm refused: %d characters, more than %d', len(text), settings.SEND_MAX)
        return REFUSED_SIZE
    return None


def _valid_reply_to(text):
    """Whether a Reply-To from the Palm is one address: of one of our users or on the Internet"""
    addresses = mailstore.recipients(text)
    return len(addresses) == 1 and (mailstore.local_man(addresses[0]) is not None
                                    or internet.is_outside(addresses[0]))


def _refusal_ack(man, values, recipients):
    """The ack for a mail from the Palm that is not accepted, or None"""
    refused = refusal(man, values.get('b', ''), recipients)
    if refused == REFUSED_RECIPIENT:
        text = 'Cannot deliver to: %s' % (', '.join(_unreachable(man, recipients)) or '(no recipient)')
    elif refused == REFUSED_SIZE:
        text = 'The mail has %d characters, at most %d are accepted.' % (len(values['b']), settings.SEND_MAX)
    elif values.get('r') and not _valid_reply_to(values['r']):
        log.info('  mail from the Palm refused: Reply-To %r', values['r'])
        refused, text = REFUSED_RECIPIENT, 'Not a valid Reply To Address: %s' % values['r']
    else:
        return None
    return ctp.MailAck(REFUSAL_CODES[refused], text=text)


def _reply_to_headers(values):
    """The Reply-To header of a mail to our users, as [(name, value)], [] without one. A user name alone gets
    our domain."""
    addresses = mailstore.recipients(values.get('r', ''))
    return [('Reply-To', x if '@' in x else '%s@%s' % (x, settings.DOMAIN)) for x in addresses]


def store(man, number, values, recipients):
    """An accepted mail from a Palm, its fields as received: into the inbox of each of our users, into
    outbound/ for the others, and into sent/"""
    subject, text = (mailfile.from_palm(values.get(tag, '')) for tag in 'sb')
    reply_to = _reply_to_headers(values)
    content = mailfile.compose([('From', '%s@%s' % (mailstore.user_name(man), settings.DOMAIN)),
                                *reply_to, ('Subject', subject)], text)
    origin = '%06X-%d' % (man, number)
    targets = {x: mailstore.local_man(x) for x in recipients}
    for target, recipient in {man_: x for x, man_ in targets.items() if man_ is not None}.items():
        mailstore.put(target, content, 'from-' + origin)
        log.info('  mail to our user %s: into the inbox of MAN %06X', recipient, target)
    addresses = [x for x, target in targets.items() if target is None]
    if addresses:
        internet.queue(man, origin, values, addresses)
    headers = [('From', '%06X@%s' % (man, settings.DOMAIN)), ('To', ', '.join(recipients)),
               *reply_to, ('Subject', subject)]
    name = mailstore.put_sent(mailfile.compose(headers, text), origin)
    log.info('  mail from the Palm stored: %s%s', name, mailstore.contents(list(values.items())))


def _take_sends(man, sends, repeats):
    """The Palm's outgoing mails: stored once each, one ack each in order; (acks, hashes of the accepted)"""
    acks, accepted = [], []
    for number, cml_text in enumerate(sends):
        values = dict(mailtext.fields(mailtext.decode(cml_text)))
        digest = mailstore.mail_hash(cml_text)
        if digest in repeats:
            accepted.append(digest)
            log.info('  mail from the Palm again (our ack was lost): acked, not stored twice')
        else:
            recipients = mailstore.recipients(values.get('t', ''))
            refused = _refusal_ack(man, values, recipients)
            if refused:
                acks.append(refused)
                continue
            store(man, number, values, recipients)
            accepted.append(digest)
        acks.append(ctp.MailAck(0))
    return acks, accepted


def _get_more(man, request):
    """The records answering one Get More"""
    server_data = dict(mailtext.fields(mailtext.decode(request.server_data))).get('z', '') \
        if request.server_data else ''
    path = os.path.join(mailstore.delivered(man), os.path.basename(server_data)) if server_data else ''
    fields = mailstore.usable(man, path, mailstore.read_mail) if os.path.isfile(path) else None
    if fields is None:
        log.info('  Get More for id %d/%d at %d: no such message (server data %r)',
                 request.id_word, request.id_long, request.cursor, server_data)
        return [ctp.MailAck(ERR_MESSAGE_UNAVAILABLE, ctp.ACK_GET_MORE,
                            'Message %d is not on the server.' % request.id_word)]
    body = dict(fields)['b']
    cursor, choice = request.cursor, request.choice
    if choice == GET_NEXT:
        end = cursor + settings.BODY_MAX
    elif choice == GET_REST:
        end = len(body)
    else:
        end = cursor + choice
    part = body[cursor:end]
    following = cursor + len(part) if cursor + len(part) < len(body) else 0
    fields = [('b', part)] + ([('z', server_data)] if following else [])
    log.info('  Get More for %s (id %d/%d): chars %d..%d of %d%s', server_data, request.id_word,
             request.id_long, cursor, cursor + len(part), len(body),
             ', more left' if following else ', complete')
    data = mailtext.encode(mailtext.join(fields))
    return [ctp.MailAck(0, ctp.ACK_GET_MORE),
            ctp.MailUpdate(request.id_word, request.id_long, following, data)]


def _outgoing(message_id, name, path):
    """The mail in the file path as a reply carries it. A body longer than BODY_MAX goes in parts: the first
    now, the rest on Get More; the cursor says how much was sent, 'z' (server data, sent back with Get More)
    is the file's name in delivered/. The total is that of every field the Palm gets, the whole body and 'z'
    included: the Palm counts what it holds against it."""
    cursor = 0
    fields = mailstore.read_mail(path)
    total = sum(len(v) for _, v in fields)
    if len(dict(fields)['b']) > settings.BODY_MAX:
        fields = [(t, v[:settings.BODY_MAX] if t == 'b' else v) for t, v in fields] + [('z', name)]
        cursor = settings.BODY_MAX
        total += len(name)
    data = mailtext.encode(mailtext.join(fields))
    date = mailstore.palm_seconds(mailstore.mail_date(path))
    return Outgoing(data, ctp.NewMail(message_id, 1, date, total, data, cursor), fields)


def _reply_full(count, size, data):
    return count == REPLY_MAILS_MAX or (count and size + len(data) > REPLY_TEXT_MAX)


def _deliver(man, resend):
    """The mails for this reply: those to send again, then new ones from the inbox while they fit; (records,
    a Pending for each, the ids of those to send again that are lost, whether more wait)"""
    records, sent, lost, size = [], [], [], 0
    for message_id, name in resend:
        path = os.path.join(mailstore.delivered(man), name)
        out = mailstore.usable(man, path, functools.partial(_outgoing, message_id, name))
        if out is None:
            lost.append(message_id)
            continue
        if _reply_full(len(records), size, out.data):
            break
        records.append(out.record)
        size += len(out.data)
        sent.append(mailstore.Pending(message_id, name))
        log.info('  mail to the Palm again: %s id %d', name, message_id)
    left = len(resend) - len(sent) - len(lost)
    inbox = mailstore.inbox(man)
    for name in sorted(os.listdir(inbox)) if not left else []:
        message_id = mailstore.next_message_id(man)
        path = os.path.join(inbox, name)
        out = mailstore.usable(man, path, functools.partial(_outgoing, message_id,
                                                            mailstore.delivered_name(name, message_id)))
        if out is None:
            continue
        if _reply_full(len(records), size, out.data):
            break
        records.append(out.record)
        size += len(out.data)
        sent.append(mailstore.Pending(message_id, mailstore.deliver(man, name, message_id)))
        log.info('  mail to the Palm: %s id %d%s', name, message_id, mailstore.contents(out.fields))
    return records, sent, lost, bool(left or os.listdir(inbox))


def error_text(request, text):
    """The text of an error for the Palm: '' unless its user has switched on verbose errors, because the Palm
    shows every text it gets"""
    verbose = (request.server_flags or 0) & ctp.SERVER_FLAG_VERBOSE
    return text[:ERROR_TEXT_MAX] if verbose else ''


def _with_text(request, record):
    if not isinstance(record, ctp.MailAck):
        return record
    return record._replace(text=error_text(request, record.text))


def answer(man, request):
    """The reply to a mail request: the Palm's mails stored and acked (one ack each, in order), the
    Get More parts, the mails waiting. What a reply carries is pending until the Palm confirms it;
    older unconfirmed mails not sent again this time stay pending too. A request without a mail check gets
    no mail: it would hide from the Palm that others are still to be sent again."""
    mailstore.note_request(man, 'iMessenger')
    state = mailstore.load_state(man)
    message_id = (request.msgid_word, request.msgid_long)
    complete = message_id == COMPLETE
    resend = _confirmed(man, state, request.msgid_word, request.msgid_long)
    acks, accepted = _take_sends(man, request.sends, set(state.last_sends) if not complete else set())
    for get_more in request.get_more:
        acks += _get_more(man, get_more)
    acks = [_with_text(request, record) for record in acks]
    new, sent, lost, more = _deliver(man, resend) if message_id != NO_CHECK else ([], [], [], False)
    first_sent = [e for e in sent if e not in resend]
    state.pending = sorted([e for e in state.pending if e.message_id not in lost] + first_sent)
    state.again = [e for e in state.again if e.message_id not in lost]
    state.last_max = max(e.message_id for e in sent) if sent else state.last_max
    state.last_sends = accepted
    mailstore.save_state(man, state)
    sent_again = len(sent) > len(first_sent)
    flags = (FLAG_MORE if more else 0) | (FLAG_DROP_HELD if sent_again else 0)
    return ctp.mail_response(acks + new, count=len(new), flags=flags)


def authentication_error(man, request):
    """None when the mail request may go on, else the text for an Authentication Error (13-errors.md
    3.4). The accounts are those our activation made: when the Palm sends a user name and password
    (iMessenger does when both are set), they must be the account's. ELAINE_MAIL_AUTH=strict also
    refuses a MAN without an account."""
    account = mailstore.account_of(man)
    strict = settings.MAIL_AUTH == 'strict'
    if account is None:
        if strict:
            log.info('  mail: MAN %06X has no account: Authentication Error', man)
            return 'No account for this handheld.'
        return None
    if request.user is not None and request.user.lower() != account['user'].lower():
        log.info('  mail: MAN %06X sent user %r, the account is %r: Authentication Error', man, request.user,
                 account['user'])
        return 'Wrong user name.'
    if request.pw_md5 is not None and request.pw_md5 != account.get('pw_md5'):
        log.info('  mail: MAN %06X sent a wrong password: Authentication Error', man)
        return 'Wrong password.'
    if strict and request.pw_md5 is None:
        log.info('  mail: MAN %06X sent no password: Authentication Error', man)
        return 'No password sent.'
    return None
