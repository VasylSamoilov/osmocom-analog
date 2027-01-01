"""The records of the address book, the memos, the calendar and AutoText.

Each class turns the fields of a record into named values and back. Text is in the Windows Latin-1
character set (code page 1252); what it does not contain becomes a question mark.
"""
import datetime
import struct
from dataclasses import dataclass

from databases import Record

CHARSET = 'cp1252'
EPOCH = datetime.datetime(1900, 1, 1, tzinfo=datetime.UTC)  # times are minutes since then, in UTC
NEVER = 0xFFFFFFFF
ALL_LANGUAGES = 0xFFFFFFFF


def text(data):
    return data.split(b'\0')[0].decode(CHARSET, 'replace').replace('\r\n', '\n').replace('\r', '\n')


def raw(value):
    return value.replace('\r\n', '\n').encode(CHARSET, 'replace') + b'\0'


def minutes(when):
    return int((when - EPOCH).total_seconds()) // 60


def moment(value):
    return EPOCH + datetime.timedelta(minutes=value)


NAME_FIELD = 32  # stands twice: first name, last name
CONTACT_FIELDS = {
    55: 'prefix', 33: 'company', 42: 'title', 1: 'email', 10: 'pin',
    6: 'work_phone', 16: 'work_phone_2', 7: 'home_phone', 17: 'home_phone_2', 8: 'mobile', 9: 'pager',
    3: 'fax', 2: 'phone', 18: 'other_phone',
    35: 'work_address_1', 36: 'work_address_2', 37: 'work_address_3', 38: 'work_city',
    39: 'work_province', 40: 'work_postal_code', 41: 'work_country',
    61: 'home_address_1', 62: 'home_address_2', 63: 'home_address_3', 69: 'home_city',
    70: 'home_province', 71: 'home_postal_code', 72: 'home_country',
    54: 'url', 64: 'notes', 65: 'user_1', 66: 'user_2', 67: 'user_3', 68: 'user_4',
}
CONTACT_NAMES = ['first_name', 'last_name', *CONTACT_FIELDS.values()]
CONTACT_NUMBERS = {name: number for number, name in CONTACT_FIELDS.items()}


@dataclass
class Contact:
    """One entry of the address book; values holds text by the names in CONTACT_NAMES."""
    database = 'Address Book'
    version = 0
    values: dict

    def __post_init__(self):
        self.values = {name: value for name, value in self.values.items() if value}
        if not any(self.values.get(name) for name in ('first_name', 'last_name', 'company')):
            raise ValueError('a contact needs a name or a company')

    @classmethod
    def from_record(cls, record):
        values, names = {}, []
        for kind, data in record.fields:
            if kind == NAME_FIELD:
                names.append(text(data))
            elif kind in CONTACT_FIELDS:
                name = CONTACT_FIELDS[kind]
                values[name] = '\n'.join(filter(None, [values.get(name), text(data)]))
        values.update(zip(('first_name', 'last_name'), names, strict=False))
        return cls(values)

    def to_record(self):
        fields = []
        if 'first_name' in self.values or 'last_name' in self.values:
            fields += [(NAME_FIELD, raw(self.values.get(name, ''))) for name in ('first_name', 'last_name')]
        for name, value in self.values.items():
            if name in CONTACT_NUMBERS:
                parts = value.split('\n') if name == 'email' else [value]
                fields += [(CONTACT_NUMBERS[name], raw(part)) for part in parts]
        return Record(self.version, fields=fields)


@dataclass
class Memo:
    database = 'Memos'
    version = 0
    title: str
    body: str

    @classmethod
    def from_record(cls, record):
        values = {kind: text(data) for kind, data in record.fields}
        return cls(values.get(1, ''), values.get(2, ''))

    def to_record(self):
        return Record(self.version, fields=[(1, raw(self.title)), (2, raw(self.body))])


@dataclass
class Phrase:
    """One AutoText entry: typing source gives target."""
    database = 'AutoText'
    version = 2
    source: str
    target: str
    language: int = ALL_LANGUAGES

    @classmethod
    def from_record(cls, record):
        values = dict(record.fields)
        language = struct.unpack('<I', values.get(4, b'\xff' * 4))[0]
        return cls(text(values.get(1, b'')), text(values.get(2, b'')), language)

    def to_record(self):
        return Record(self.version, fields=[(1, raw(self.source)), (2, raw(self.target)),
                                            (4, struct.pack('<I', self.language))])


DAILY, MONTHLY_DATE, MONTHLY_DAY, YEARLY_DATE, YEARLY_DAY, WEEKLY = 1, 3, 4, 5, 6, 12
REPEAT_HEAD = struct.Struct('<BBHII')  # kind, 1, interval, first time, last time
REPEAT_SIZE = REPEAT_HEAD.size + 6


@dataclass
class Repeat:
    """How an appointment repeats.

    weekday counts from Sunday = 0. week is 1 to 5, and 5 is the last one of the month. days has one
    bit for each weekday, Sunday = 1.
    """
    kind: int
    interval: int = 1
    until: datetime.datetime | None = None
    day: int = 0
    month: int = 0
    weekday: int = 0
    week: int = 0
    days: int = 0

    LAYOUT = {DAILY: (), MONTHLY_DATE: ('day',), MONTHLY_DAY: ('weekday', 'week'),
              YEARLY_DATE: ('day', None, 'month'), YEARLY_DAY: ('weekday', 'week', 'month'),
              WEEKLY: ('days',)}

    @classmethod
    def from_bytes(cls, data):
        kind, _, interval, _, last = REPEAT_HEAD.unpack_from(data)
        if kind not in cls.LAYOUT:
            raise ValueError(f'unknown repetition {kind}')
        repeat = cls(kind, interval, None if last == NEVER else moment(last))
        for name, value in zip(cls.LAYOUT[kind], data[REPEAT_HEAD.size:], strict=False):
            if name:
                setattr(repeat, name, value)
        return repeat

    def to_bytes(self, start):
        last = NEVER if self.until is None else minutes(self.until)
        data = REPEAT_HEAD.pack(self.kind, 1, self.interval, minutes(start), last)
        data += bytes(getattr(self, name) if name else 0 for name in self.LAYOUT[self.kind])
        return data.ljust(REPEAT_SIZE, b'\0')


SINGLE, REPEATED = b'a', b'*'
NUMBER_FIELDS = {5: 'reminder', 6: 'start', 7: 'end'}
REPEAT_FIELD, REMINDER_COPY, ZONE_FIELD, ALL_DAY_FIELD = 0x0C, 0x1A, 0x1E, 0xFF


@dataclass
class Appointment:
    """One appointment; start, end, reminder and the end of the repetition have a time zone."""
    database = 'Calendar'
    version = 5
    subject: str
    start: datetime.datetime
    end: datetime.datetime
    location: str = ''
    notes: str = ''
    reminder: datetime.datetime | None = None
    zone: int | None = None
    all_day: bool = False
    repeat: Repeat | None = None
    TEXTS = {2: 'subject', 3: 'notes', 4: 'location'}

    @classmethod
    def from_record(cls, record):
        values = {'subject': ''}
        for kind, data in record.fields:
            if kind in cls.TEXTS:
                values[cls.TEXTS[kind]] = text(data)
            elif kind in NUMBER_FIELDS:
                number = struct.unpack('<I', data[:4])[0]
                values[NUMBER_FIELDS[kind]] = None if number == NEVER else moment(number)
            elif kind == ZONE_FIELD:
                values['zone'] = struct.unpack('<H', data[:2])[0]
            elif kind == ALL_DAY_FIELD:
                values['all_day'] = data[:1] == b'\1'
            elif kind == REPEAT_FIELD:
                values['repeat'] = Repeat.from_bytes(data)
        if values.get('start') is None or values.get('end') is None:
            raise ValueError('an appointment without a time')
        return cls(**values)

    def to_record(self):
        fields = [(1, REPEATED if self.repeat else SINGLE)]
        fields += [(kind, raw(getattr(self, name))) for kind, name in self.TEXTS.items()
                   if getattr(self, name)]
        if self.zone is not None:
            fields.append((ZONE_FIELD, struct.pack('<H', self.zone)))
        reminder = NEVER if self.reminder is None else minutes(self.reminder)
        for kind, number in ((6, minutes(self.start)), (7, minutes(self.end)), (5, reminder),
                             (REMINDER_COPY, reminder)):
            fields.append((kind, struct.pack('<I', number)))
        fields.append((ALL_DAY_FIELD, bytes([self.all_day])))
        if self.repeat:
            fields.append((REPEAT_FIELD,self.repeat.to_bytes(self.start)))
        return Record(self.version, fields=fields)


KINDS = {'contacts': Contact, 'memos': Memo, 'calendar': Appointment, 'autotext': Phrase}
