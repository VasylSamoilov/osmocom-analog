"""Time zone numbers of the handheld and the matching names of the IANA time zone database."""

ZONES = {
    0x00: 'Pacific/Kwajalein', 0x01: 'Pacific/Midway', 0x02: 'Pacific/Honolulu', 0x03: 'America/Anchorage',
    0x04: 'America/Los_Angeles', 0x0A: 'America/Denver', 0x0D: 'America/Chihuahua', 0x0F: 'America/Phoenix',
    0x14: 'America/Chicago', 0x19: 'America/Regina', 0x1E: 'America/Mexico_City',
    0x21: 'America/Guatemala', 0x23: 'America/New_York', 0x28: 'America/Indiana/Indianapolis',
    0x2D: 'America/Bogota', 0x32: 'America/Halifax', 0x37: 'America/Caracas', 0x38: 'America/Santiago',
    0x3C: 'America/St_Johns', 0x41: 'America/Sao_Paulo', 0x46: 'America/Argentina/Buenos_Aires',
    0x49: 'America/Nuuk', 0x4B: 'Atlantic/South_Georgia', 0x50: 'Atlantic/Azores',
    0x53: 'Atlantic/Cape_Verde', 0x55: 'Europe/London', 0x5A: 'Africa/Casablanca',
    0x5F: 'Europe/Belgrade', 0x64: 'Europe/Warsaw', 0x69: 'Europe/Paris', 0x6E: 'Europe/Berlin',
    0x71: 'Africa/Lagos', 0x73: 'Europe/Bucharest', 0x78: 'Africa/Cairo', 0x7D: 'Europe/Helsinki',
    0x82: 'Europe/Athens', 0x87: 'Asia/Jerusalem', 0x8C: 'Africa/Johannesburg', 0x91: 'Europe/Moscow',
    0x96: 'Asia/Riyadh', 0x9B: 'Africa/Nairobi', 0x9E: 'Asia/Baghdad', 0xA0: 'Asia/Tehran',
    0xA5: 'Asia/Dubai', 0xAA: 'Asia/Baku', 0xAF: 'Asia/Kabul', 0xB4: 'Asia/Yekaterinburg',
    0xB9: 'Asia/Karachi', 0xBE: 'Asia/Kolkata', 0xC1: 'Asia/Kathmandu', 0xC3: 'Asia/Dhaka',
    0xC8: 'Asia/Colombo', 0xC9: 'Asia/Novosibirsk', 0xCB: 'Asia/Yangon', 0xCD: 'Asia/Bangkok',
    0xCF: 'Asia/Krasnoyarsk', 0xD2: 'Asia/Shanghai', 0xD7: 'Asia/Singapore', 0xDC: 'Asia/Taipei',
    0xE1: 'Australia/Perth', 0xE3: 'Asia/Irkutsk', 0xE6: 'Asia/Seoul', 0xEB: 'Asia/Tokyo',
    0xF0: 'Asia/Yakutsk', 0xF5: 'Australia/Darwin', 0xFA: 'Australia/Adelaide', 0xFF: 'Australia/Sydney',
    0x104: 'Australia/Brisbane', 0x109: 'Australia/Hobart', 0x10E: 'Asia/Vladivostok',
    0x113: 'Pacific/Guam', 0x118: 'Asia/Magadan', 0x11D: 'Pacific/Fiji', 0x122: 'Pacific/Auckland',
    0x12C: 'Pacific/Tongatapu',
}
NUMBERS = {name: number for number, name in ZONES.items()}


def zone_number(text):
    """The number of a zone given by its IANA name or as a number."""
    if text in NUMBERS:
        return NUMBERS[text]
    number = int(text, 0)
    if number not in ZONES:
        raise ValueError(f'no time zone {text}')
    return number
