#!/usr/bin/env python3
"""MbxTest remote: commands to MbxTest over the Palm's cradle serial port, its output back live.

  mbxremote.py [-p PORT] [-l LOG] ping | ctr | status | stop | run <test> | run idle [<seconds>] | watch

MbxTest must be open with Options > Remote on. Tests: TCP10, TCP, UDP, PING10, PING, CTP, WEB, MAIL (All's
tests), INFO, ALL, IDLE (the network open, a ping, a UDP echo and the counters every minute). Each line
received is printed with the PC's time in front; -l appends them to a file too.
run waits for the run's END line; Ctrl+C during a run sends STOP and waits for the end (a second one quits).
watch prints what MbxTest sends until Ctrl+C (runs started with the Palm's buttons, too).

Exit codes: 0 the command was taken (run: PASS, or DONE for a run without a check), 1 refused (ERR) or the
run FAILed or was STOPPED, 2 no answer or the port cannot be opened.
The protocol is described in README.md and remote.c.
"""
import argparse
import sys
import time

import serial

DEFAULT_PORT = '/dev/ttyUSB0'
BAUD = 57600                    # remote.c REMOTE_BAUD
ACK_TIMEOUT_S = 15              # the Palm reads the port between its blocking network calls
RUN_TIMEOUT_S = 3600
IDLE_DEFAULT_S = 600            # main.c IDLE_DEFAULT_S
IDLE_END_MARGIN_S = 300         # waited past an idle run's length: the network open, the last snapshot
READ_TIMEOUT_S = 0.2
EXIT_OK, EXIT_FAILED, EXIT_NO_ANSWER = 0, 1, 2
END_FIELDS = 3                  # after END's ticks: the test (may hold spaces), the verdict, passed/ran
COMMANDS = ('PING', 'CTR', 'STATUS', 'STOP', 'WATCH')  # the commands without an argument


class Remote:
    def __init__(self, port, log):
        self.port = serial.Serial(port, BAUD, timeout=READ_TIMEOUT_S, rtscts=False, xonxoff=False,
                                  dsrdtr=False)
        self.port.reset_input_buffer()
        self.log = open(log, 'a', encoding='ascii', errors='replace') if log else None
        self.partial = b''

    def send(self, command):
        self.port.write(command.encode('ascii') + b'\r\n')
        self.port.flush()

    def line(self, timeout):
        """The next line from the Palm, printed and logged; None when none came within timeout seconds"""
        end = time.monotonic() + timeout
        while b'\n' not in self.partial:
            if time.monotonic() >= end:
                return None
            self.partial += self.port.read(self.port.in_waiting or 1)
        raw, self.partial = self.partial.split(b'\n', 1)
        text = raw.decode('ascii', errors='replace').rstrip('\r')
        now = time.time()
        stamped = f'{time.strftime("%H:%M:%S", time.localtime(now))}.{int(now % 1 * 1000):03d} {text}'
        print(stamped, flush=True)
        if self.log:
            self.log.write(stamped + '\n')
            self.log.flush()
        return text


def fields(text):
    """tag, ticks and the rest of a line from the Palm"""
    tag, _, rest = text.partition(' ')
    ticks, _, rest = rest.partition(' ')
    return tag, ticks, rest


def wait_answer(remote, command, timeout):
    """OK or ERR for command; None when no answer came"""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        text = remote.line(end - time.monotonic())
        if text is None:
            break
        tag, _, rest = fields(text)
        if tag == 'OK' and rest.upper() == command.upper():
            return 'OK'
        if tag == 'ERR' and rest.upper().startswith(command.upper() + ':'):
            return 'ERR'
    return None


def wait_end(remote, timeout):
    """The verdict of the END line of the run (PASS, FAIL, STOPPED, DONE); None when none came"""
    end = time.monotonic() + timeout
    stop_sent = False
    while time.monotonic() < end:
        try:
            text = remote.line(min(1.0, end - time.monotonic()))
        except KeyboardInterrupt:
            if stop_sent:
                raise
            print('-- sending STOP (Ctrl+C again to quit)', file=sys.stderr)
            remote.send('STOP')
            stop_sent = True
            continue
        if text is None:
            continue
        tag, _, rest = fields(text)
        if tag == 'END':
            parts = rest.rsplit(' ', END_FIELDS - 1)
            return parts[1] if len(parts) == END_FIELDS else None
    return None


def parse_args():
    """The options and the command line to send, upper case"""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('-p', '--port', default=DEFAULT_PORT, help='serial port (default %(default)s)')
    parser.add_argument('-l', '--log', help='append every line received to this file')
    parser.add_argument('-a', '--ack-timeout', type=float, default=ACK_TIMEOUT_S,
                        help='seconds to wait for OK or ERR (default %(default)s)')
    parser.add_argument('-t', '--run-timeout', type=float, default=RUN_TIMEOUT_S,
                        help='seconds to wait for the end of a run (default %(default)s)')
    parser.add_argument('command', help='ping, ctr, status, stop, run or watch')
    parser.add_argument('test', nargs='?', help='for run: TCP10, TCP, UDP, PING10, PING, CTP, WEB, MAIL, '
                        'INFO, ALL or IDLE')
    parser.add_argument('seconds', nargs='?', type=int,
                        help='for run idle: how long the network stays open and idle '
                        f'(default {IDLE_DEFAULT_S})')
    args = parser.parse_args()
    name = args.command.upper()
    if name == 'RUN' and args.test and args.test.upper() == 'IDLE':
        seconds = IDLE_DEFAULT_S if args.seconds is None else args.seconds
        args.run_timeout = max(args.run_timeout, seconds + IDLE_END_MARGIN_S)
        return args, f'RUN IDLE {seconds}'
    if name == 'RUN' and args.test and args.seconds is None:
        return args, 'RUN ' + args.test.upper()
    if name in COMMANDS and not args.test:
        return args, name
    return parser.error('commands: ping, ctr, status, stop, run <test>, run idle [<seconds>], watch')


def watch(remote):
    try:
        while True:
            remote.line(1.0)
    except KeyboardInterrupt:
        return EXIT_OK


def main():
    args, command = parse_args()
    try:
        remote = Remote(args.port, args.log)
    except (serial.SerialException, OSError) as e:
        print(f'-- {e}', file=sys.stderr)
        return EXIT_NO_ANSWER
    if command == 'WATCH':
        return watch(remote)

    remote.send(command)
    answer = wait_answer(remote, command, args.ack_timeout)
    if answer is None:
        print('-- no answer: is MbxTest open with Options > Remote on, and the Palm in its cradle?',
              file=sys.stderr)
        return EXIT_NO_ANSWER
    if answer == 'ERR':
        return EXIT_FAILED
    if not command.startswith('RUN '):
        return EXIT_OK
    try:
        verdict = wait_end(remote, args.run_timeout)
    except KeyboardInterrupt:
        return EXIT_FAILED
    if verdict is None:
        print(f'-- the run did not end within {args.run_timeout:g} s', file=sys.stderr)
        return EXIT_NO_ANSWER
    return EXIT_OK if verdict in ('PASS', 'DONE') else EXIT_FAILED


if __name__ == '__main__':
    sys.exit(main())
