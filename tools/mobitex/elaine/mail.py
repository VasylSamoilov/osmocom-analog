"""iMessenger's mail exchange (docs/mobitex/10-ctp.md section 9): each request carries the Palm's outgoing
mails and asks for what waits; nothing is lost with a lost reply (9.3)."""
import datetime
import logging
import os
import time
from typing import NamedTuple

import ctp
import mailstore
import mailtext
import settings

REPLY_MAILS_MAX = 50          # new mails in one reply
REPLY_TEXT_MAX = 5000         # bytes of mail text in one reply
ERR_UNKNOWN_RECIPIENT = 0x02260309     # docs/mobitex/13-errors.md 3.4 variant: the mail stays in the Outbox
ERR_TOO_BIG = 0x02280808               # 13-errors.md 3.5: "Request too big"
ERR_MESSAGE_UNAVAILABLE = 0x01F40006   # class 6: "Message Unavailable" (13-errors.md)
ERR_AUTHENTICATION = 0x02260503        # 13-errors.md 3.4
GET_NEXT, GET_REST = 0, 1     # GetMore.choice; any other value: that many characters
FLAG_MORE = 1                 # mail_response flags: more mails wait
FLAG_DROP_HELD = 4            # the Palm drops ids it already holds, for the mails sent again
COMPLETE = (0, 1)             # the request's message id when the last reply arrived whole

log = logging.getLogger('elaine')


class Outgoing(NamedTuple):
    """A mail to the Palm, as it goes into a reply"""
    data: bytes
    record: ctp.NewMail


def _confirmed(state, msgid_word, msgid_long):
    """Drops from the pending mails those the Palm confirms; the mails of the last reply to send again"""
    if (msgid_word, msgid_long) == COMPLETE:
        state.pending = [e for e in state.pending if e.message_id > state.last_max]
    elif msgid_word:
        state.pending = [e for e in state.pending if e.message_id > msgid_word]
    resend = state.pending if (msgid_word or msgid_long > 1) else []
    if resend:
        log.info('  last reply not complete (request id %d/%d): %d mails again',
                 msgid_word, msgid_long, len(resend))
    return resend


def _store_for_user(man, number, values, recipients):
    """A mail to one of our users: into that Palm's inbox"""
    for recipient in recipients:
        target = mailstore.local_man(recipient)
        if target is None:
            continue
        name = time.strftime('%Y%m%d-%H%M%S') + '-from-%06X-%d.txt' % (man, number)
        account = mailstore.account_of(man)
        sender = account['user'] if account else '%06X' % man
        with open(os.path.join(mailstore.inbox(target), name), 'w') as mail:
            mail.write('From: %s@%s\nSubject: %s\n\n%s\n' % (sender, settings.DOMAIN, values.get('s', ''),
                                                            values.get('b', '')))
        log.info('  mail to our user %s: into the inbox of MAN %06X', recipient.strip(), target)


def _store_sent(man, number, fields):
    values = dict(fields)
    name = time.strftime('%Y%m%d-%H%M%S') + '-%06X-%d.txt' % (man, number)
    with open(os.path.join(mailstore.directory('sent'), name), 'w') as mail:
        mail.write('From: %06X@%s\nTo: %s\nSubject: %s\n\n%s\n' % (
            man, settings.DOMAIN, values.get('t', '').replace('\n', ', '), values.get('s', ''),
            values.get('b', '')))
    log.info('  mail from the Palm stored: %s  %s', name, fields)


def _refusal(values):
    """The error code for an outgoing mail that is refused, else None"""
    recipients = [x for x in values.get('t', '').replace(',', '\n').split('\n') if x.strip()]
    unknown = [x for x in recipients if '@' not in x and mailstore.local_man(x) is None]
    if not recipients or unknown:
        log.info('  mail from the Palm refused: unknown recipient %r', unknown or recipients)
        return ERR_UNKNOWN_RECIPIENT
    if len(values.get('b', '')) > settings.SEND_MAX:
        log.info('  mail from the Palm refused: %d characters, more than %d', len(values.get('b', '')),
                 settings.SEND_MAX)
        return ERR_TOO_BIG
    return None


def _take_sends(man, sends, repeats):
    """The Palm's outgoing mails: stored once each, one ack each in order; (acks, hashes of the accepted)"""
    acks, accepted = [], []
    for number, cml_text in enumerate(sends):
        fields = mailtext.fields(mailtext.decode(cml_text))
        values = dict(fields)
        digest = mailstore.mail_hash(cml_text)
        if digest in repeats:
            accepted.append(digest)
            log.info('  mail from the Palm again (our ack was lost): acked, not stored twice')
        else:
            code = _refusal(values)
            if code is not None:
                acks.append(ctp.MailAck(code))
                continue
            recipients = [x for x in values.get('t', '').replace(',', '\n').split('\n') if x.strip()]
            _store_for_user(man, number, values, recipients)
            _store_sent(man, number, fields)
            accepted.append(digest)
        acks.append(ctp.MailAck(0))
    return acks, accepted


def _get_more(man, request):
    """The records answering one Get More"""
    server_data = dict(mailtext.fields(mailtext.decode(request.server_data))).get('z', '') \
        if request.server_data else ''
    path = os.path.join(mailstore.delivered(man), os.path.basename(server_data)) if server_data else ''
    if not server_data or not os.path.isfile(path):
        log.info('  Get More for id %d/%d at %d: no such message (server data %r)',
                 request.id_word, request.id_long, request.cursor, server_data)
        return [ctp.MailAck(ERR_MESSAGE_UNAVAILABLE, ctp.ACK_GET_MORE)]
    body = dict(mailstore.read_mail(path)).get('b', '')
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


def _outgoing(message_id, fields, name=None, path=None):
    """A mail as a reply carries it. A body longer than BODY_MAX goes in parts: the first now, the rest on
    Get More; the cursor says how much was sent, 'z' (server data, sent back with Get More) names the
    file. The total is that of every field the Palm gets, the whole body and 'z' included: the Palm
    counts what it holds against it."""
    cursor = 0
    body = dict(fields).get('b', '')
    total = sum(len(v) for _, v in fields)
    if name and len(body) > settings.BODY_MAX:
        fields = [(t, v[:settings.BODY_MAX] if t == 'b' else v) for t, v in fields] + [('z', name)]
        cursor = settings.BODY_MAX
        total += len(name)
    data = mailtext.encode(mailtext.join(fields))
    date = mailstore.mail_date(path) if path else datetime.datetime.now()
    return Outgoing(data, ctp.NewMail(message_id, 1, mailstore.palm_seconds(date), total, data, cursor))


def _reply_full(count, size, data):
    return count == REPLY_MAILS_MAX or (count and size + len(data) > REPLY_TEXT_MAX)


def _deliver(man, resend):
    """The mails for this reply: those of the last reply again, then new ones from the inbox while they
    fit; (records, a Pending for each, whether more wait)"""
    records, sent, size = [], [], 0
    delivered = mailstore.delivered(man)
    for message_id, name in resend:
        out = _outgoing(message_id, mailstore.read_mail(os.path.join(delivered, name)), name,
                        os.path.join(delivered, name))
        if _reply_full(len(records), size, out.data):
            break
        records.append(out.record)
        size += len(out.data)
        sent.append(mailstore.Pending(message_id, name))
        log.info('  mail to the Palm again: %s id %d', name, message_id)
    left = len(resend) - len(sent)
    inbox = mailstore.inbox(man)
    for name in sorted(os.listdir(inbox)) if not left else []:
        fields = mailstore.read_mail(os.path.join(inbox, name))
        if _reply_full(len(records), size, _outgoing(0, fields).data):
            break
        message_id = mailstore.next_message_id(man)
        out = _outgoing(message_id, fields, name, os.path.join(inbox, name))
        records.append(out.record)
        size += len(out.data)
        sent.append(mailstore.Pending(message_id, name))
        os.replace(os.path.join(inbox, name), os.path.join(delivered, name))
        log.info('  mail to the Palm: %s id %d  %s', name, message_id, fields)
    return records, sent, bool(left or os.listdir(inbox))


def answer(man, request):
    """The reply to a mail request: the Palm's mails stored and acked (one ack each, in order), the
    Get More parts, the mails waiting. What a reply carries is pending until the Palm confirms it;
    older unconfirmed mails not sent again this time stay pending too."""
    state = mailstore.load_state(man)
    complete = (request.msgid_word, request.msgid_long) == COMPLETE
    resend = _confirmed(state, request.msgid_word, request.msgid_long)
    acks, accepted = _take_sends(man, request.sends, set(state.last_sends) if not complete else set())
    for get_more in request.get_more:
        acks += _get_more(man, get_more)
    new, sent, more = _deliver(man, resend)
    sent_ids = {e.message_id for e in sent}
    state.pending = sorted([e for e in state.pending if e.message_id not in sent_ids] + sent)
    state.last_max = max(sent_ids) if sent_ids else state.last_max
    state.last_sends = accepted
    mailstore.save_state(man, state)
    flags = (FLAG_MORE if more else 0) | (FLAG_DROP_HELD if resend else 0)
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
