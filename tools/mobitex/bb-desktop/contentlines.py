"""The text lines that vCard (RFC 2426) and iCalendar (RFC 5545) files are made of.

A line is a name, parameters, a colon and a value. Long lines go on in the next line after a space.
"""
import re

MAX_LINE = 75  # bytes in a line before it has to be folded
ESCAPES = {'\\': '\\\\', '\n': '\\n', ',': '\\,', ';': '\\;'}
PARAMETER = re.compile(r';([^=;:]+)(?:=((?:"[^"]*"|[^";:])*))?')


class FormatError(ValueError):
    """The file is not in the format that was expected."""


def escape(value):
    return ''.join(ESCAPES.get(char, char) for char in value)


def unescape(value):
    return re.sub(r'\\(.)', lambda match: '\n' if match[1] in 'nN' else match[1], value)


def split_value(value, separator=';'):
    """Split at separators that have no backslash in front, and remove the backslashes."""
    return [unescape(part) for part in re.findall(rf'(?:^|{separator})((?:\\.|[^\\{separator}])*)', value)]


def fold(line):
    """Break a line so that no part of it is longer than MAX_LINE bytes."""
    parts, size = [''], 0
    for char in line:
        length = len(char.encode())
        if size + length > MAX_LINE:
            parts.append(' ')
            size = 1
        parts[-1] += char
        size += length
    return '\r\n'.join(parts) + '\r\n'


def read_lines(text):
    """Yield (name, parameters, value) of each line; parameters is a dictionary of lists."""
    for line in re.sub(r'\r?\n[ \t]', '', text).splitlines():
        if not line.strip():
            continue
        match = re.match(r'(?:[\w-]+\.)?([\w-]+)((?:;(?:"[^"]*"|[^":])*)?):(.*)', line, re.DOTALL)
        if not match:
            raise FormatError(f'not understood: {line[:40]}')
        parameters = {}
        for name, value in PARAMETER.findall(match[2]):
            # version 2.1 of vCard has types without "TYPE="
            key, values = (name.upper(), value) if value else ('TYPE', name)
            parameters.setdefault(key, []).extend(part.strip('"') for part in values.split(','))
        yield match[1].upper(), parameters, match[3]


def read_components(text, wanted):
    """Lists of the lines between BEGIN and END of each component with the wanted name.

    Lines of components inside it have the name of the inner component in front: "VALARM.TRIGGER".
    """
    found, stack = [], []
    for name, parameters, value in read_lines(text):
        if name == 'BEGIN':
            stack.append(value.strip().upper())
            if stack[-1] == wanted:
                found.append([])
        elif name == 'END':
            if not stack or stack.pop() != value.strip().upper():
                raise FormatError('BEGIN and END do not match')
        elif wanted in stack:
            inner = stack[stack.index(wanted) + 1:]
            found[-1].append(('.'.join([*inner, name]), parameters, value))
    if stack:
        raise FormatError(f'no end of {stack[-1]}')
    return found
