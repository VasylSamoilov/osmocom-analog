"""Appointments as iCalendar (RFC 5545).

A single appointment is written in UTC. One that repeats is written in the local time of its zone, so
that it stays at the same time of day in summer.
"""
import datetime
import re
from zoneinfo import ZoneInfo

from contentlines import FormatError, escape, fold, read_components, unescape
from organizer import (DAILY, MONTHLY_DATE, MONTHLY_DAY, WEEKLY, YEARLY_DATE, YEARLY_DAY, Appointment,
                       Repeat)
from zones import NUMBERS, ZONES

DAY_NAMES = ('SU', 'MO', 'TU', 'WE', 'TH', 'FR', 'SA')
LAST_WEEK = 5
DATE, LOCAL_TIME, UTC_TIME = '%Y%m%d', '%Y%m%dT%H%M%S', '%Y%m%dT%H%M%SZ'
ONE_DAY = datetime.timedelta(days=1)
DURATION = re.compile(r'([+-]?)P(?:(\d+)W)?(?:(\d+)D)?(?:T(?:(\d+)H)?(?:(\d+)M)?(?:(\d+)S)?)?$')
RULE_PARTS = {'FREQ', 'INTERVAL', 'UNTIL', 'BYDAY', 'BYMONTHDAY', 'BYMONTH', 'WKST'}


def _rule(repeat, zone, all_day):
    """The RRULE value. The end of an all-day repetition is a date in the given zone."""
    week = -1 if repeat.week == LAST_WEEK else repeat.week
    parts = {
        DAILY: ['FREQ=DAILY'],
        WEEKLY: ['FREQ=WEEKLY', 'BYDAY=' + ','.join(name for number, name in enumerate(DAY_NAMES)
                                                     if repeat.days >> number & 1)],
        MONTHLY_DATE: ['FREQ=MONTHLY', f'BYMONTHDAY={repeat.day}'],
        MONTHLY_DAY: ['FREQ=MONTHLY', f'BYDAY={week}{DAY_NAMES[repeat.weekday % 7]}'],
        YEARLY_DATE: ['FREQ=YEARLY', f'BYMONTH={repeat.month}', f'BYMONTHDAY={repeat.day}'],
        YEARLY_DAY: ['FREQ=YEARLY', f'BYMONTH={repeat.month}',
                     f'BYDAY={week}{DAY_NAMES[repeat.weekday % 7]}'],
    }[repeat.kind]
    if repeat.interval > 1:
        parts.append(f'INTERVAL={repeat.interval}')
    if repeat.until and all_day:
        parts.append('UNTIL=' + repeat.until.astimezone(zone).strftime(DATE))
    elif repeat.until:
        parts.append('UNTIL=' + repeat.until.strftime(UTC_TIME))
    return ';'.join(parts)


def _event(number, item, home):
    zone = ZoneInfo(ZONES[item.zone]) if item.zone in ZONES else home
    start, end = item.start.astimezone(zone), item.end.astimezone(zone)
    yield 'UID', f'{number}-{item.start.strftime(UTC_TIME)}@bb-desktop'
    yield 'DTSTAMP', item.start.strftime(UTC_TIME)
    if item.all_day:
        last = max(end.date(), start.date() + ONE_DAY)
        yield 'DTSTART;VALUE=DATE', start.strftime(DATE)
        yield 'DTEND;VALUE=DATE', last.strftime(DATE)
    elif item.repeat:
        yield f'DTSTART;TZID={zone.key}', start.strftime(LOCAL_TIME)
        yield f'DTEND;TZID={zone.key}', end.strftime(LOCAL_TIME)
    else:
        yield 'DTSTART', item.start.strftime(UTC_TIME)
        yield 'DTEND', item.end.strftime(UTC_TIME)
    if item.repeat:
        yield 'RRULE', _rule(item.repeat, zone, item.all_day)
    for name, value in (('SUMMARY', item.subject), ('LOCATION', item.location), ('DESCRIPTION', item.notes)):
        if value:
            yield name, escape(value)
    if item.reminder:
        before = int((item.start - item.reminder).total_seconds()) // 60
        yield 'BEGIN', 'VALARM'
        yield 'ACTION', 'DISPLAY'
        yield 'DESCRIPTION', escape(item.subject)
        yield 'TRIGGER', f'{"-" if before >= 0 else ""}PT{abs(before)}M'
        yield 'END', 'VALARM'


def dump(items, home):
    """home is the time zone for appointments whose own zone is not known."""
    text = 'BEGIN:VCALENDAR\r\nVERSION:2.0\r\nPRODID:-//osmocom-analog//bb-desktop//EN\r\n'
    for number, item in enumerate(items, 1):
        text += 'BEGIN:VEVENT\r\n'
        text += ''.join(fold(f'{name}:{value}') for name, value in _event(number, item, home))
        text += 'END:VEVENT\r\n'
    return text + 'END:VCALENDAR\r\n'


def _time(parameters, value, home):
    """Return the time in UTC, its zone and whether it is only a date."""
    zone = home
    if 'TZID' in parameters:
        try:
            zone = ZoneInfo(parameters['TZID'][0])
        except (KeyError, ValueError) as error:
            raise FormatError(f'unknown time zone {parameters["TZID"][0]}') from error
    if 'T' not in value:
        when = datetime.datetime.strptime(value, DATE)
        return when.replace(tzinfo=zone).astimezone(datetime.UTC), zone, True
    if value.endswith('Z'):
        return datetime.datetime.strptime(value, UTC_TIME).replace(tzinfo=datetime.UTC), zone, False
    when = datetime.datetime.strptime(value, LOCAL_TIME).replace(tzinfo=zone)
    return when.astimezone(datetime.UTC), zone, False


def _duration(value):
    match = DURATION.match(value)
    if not match:
        raise FormatError(f'not a duration: {value}')
    weeks, days, hours, mins, seconds = (int(part or 0) for part in match.groups()[1:])
    length = datetime.timedelta(weeks=weeks, days=days, hours=hours, minutes=mins, seconds=seconds)
    return -length if match[1] == '-' else length


def _by_day(value):
    """Return week and weekday of a value such as 2TU or -1FR."""
    match = re.match(r'([+-]?\d+)(SU|MO|TU|WE|TH|FR|SA)$', value)
    week = int(match[1]) if match else 0
    if week == -1:
        week = LAST_WEEK
    if not 1 <= week <= LAST_WEEK:
        raise FormatError(f'the handheld cannot repeat on BYDAY={value}')
    return week, DAY_NAMES.index(match[2])


def _repeat(value, start, home):
    """Turn a RRULE into what the handheld knows; start is the local start time."""
    rule = dict(part.split('=', 1) for part in value.upper().split(';') if part)
    if rule.keys() - RULE_PARTS:
        raise FormatError(f'the handheld cannot repeat with {value}')
    repeat = Repeat(DAILY, int(rule.get('INTERVAL', 1)), day=start.day, month=start.month)
    if 'UNTIL' in rule:
        when, _, only_date = _time({}, rule['UNTIL'], home)
        repeat.until = when + ONE_DAY - datetime.timedelta(minutes=1) if only_date else when
    _check_rule(rule, start)
    by_day = rule.get('BYDAY')
    if rule.get('FREQ') == 'WEEKLY':
        repeat.kind = WEEKLY
        names = by_day.split(',') if by_day else [DAY_NAMES[start.isoweekday() % 7]]
        repeat.days = sum(1 << DAY_NAMES.index(name) for name in set(names))
    elif rule.get('FREQ') in ('MONTHLY', 'YEARLY'):
        monthly = rule['FREQ'] == 'MONTHLY'
        repeat.kind = MONTHLY_DATE if monthly else YEARLY_DATE
        if by_day:
            repeat.kind = MONTHLY_DAY if monthly else YEARLY_DAY
            repeat.week, repeat.weekday = _by_day(by_day)
    elif rule.get('FREQ') != 'DAILY' or by_day:
        raise FormatError(f'the handheld cannot repeat with {value}')
    return repeat


def _check_rule(rule, start):
    """The day and the month in the rule must be those of the first appointment."""
    for name, number in (('BYMONTHDAY', start.day), ('BYMONTH', start.month)):
        if rule.get(name, str(number)) != str(number):
            raise FormatError(f'the handheld cannot repeat with {name}={rule[name]}')


def _appointment(lines, home):
    values = {}
    for name, parameters, value in lines:
        values.setdefault(name, (parameters, value))
    if values.keys() & {'RDATE', 'EXDATE', 'RECURRENCE-ID'}:
        raise FormatError('the handheld has no single changes in a repetition')
    if 'DTSTART' not in values:
        raise FormatError('no start time')
    start, zone, all_day = _time(*values['DTSTART'], home)
    if 'DTEND' in values:
        end = _time(*values['DTEND'], home)[0]
    elif 'DURATION' in values:
        end = start + _duration(values['DURATION'][1])
    else:
        end = start + (ONE_DAY if all_day else datetime.timedelta())
    texts = {key: unescape(values[name][1]) for name, key in
             (('SUMMARY', 'subject'), ('LOCATION', 'location'), ('DESCRIPTION', 'notes')) if name in values}
    item = Appointment(texts.pop('subject', ''), start, end, **texts, zone=NUMBERS.get(zone.key),
                       all_day=all_day)
    if 'VALARM.TRIGGER' in values:
        item.reminder = _reminder(*values['VALARM.TRIGGER'], start, home)
    if 'RRULE' in values:
        item.repeat = _repeat(values['RRULE'][1], start.astimezone(zone), zone)
    return item


def _reminder(parameters, value, start, home):
    if 'P' in value:
        return start + _duration(value)
    return _time(parameters, value, home)[0]


def load(text, home):
    """Return the appointments and a list of texts about those the handheld cannot hold."""
    items, skipped = [], []
    for lines in read_components(text, 'VEVENT'):
        try:
            items.append(_appointment(lines, home))
        except ValueError as error:
            title = next((unescape(value) for name, _, value in lines if name == 'SUMMARY'), '(no title)')
            skipped.append(f'{title}: {error}')
    return items, skipped
