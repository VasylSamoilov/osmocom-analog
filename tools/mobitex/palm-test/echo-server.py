#!/usr/bin/env python3
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
"""The host side of MbxTest: echoes TCP and UDP on one port (default 7007), on all addresses.

Each TCP line and each UDP datagram comes back with "echo: " in front. A UDP datagram from port 0 (an
unbound Palm socket) is logged but not answered. Pings need nothing here: the host's kernel answers them.

    python3 echo-server.py [port]

With the base's --gateway-tun mbx0 and mbx0 holding 10.255.255.254 and 172.31.255.254 (docs/mobitex/
ip-routing.md), MbxTest reaches it at either address: TCP to both, UDP to 172.31.255.254 (UDP to a 10/8
address loses its destination port on the Palm).
"""

import socket
import sys
import threading
import time

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 7007


def log(*a):
    print(time.strftime('%H:%M:%S'), *a, flush=True)


def tcp_client(c, a):
    log('TCP connect from %s:%d' % a)
    try:
        while True:
            d = c.recv(1024)
            if not d:
                break
            log('TCP from %s:%d: %r' % (a + (d,)))
            c.sendall(b'echo: ' + d)
    finally:
        log('TCP closed %s:%d' % a)
        c.close()


def tcp():
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(('0.0.0.0', PORT))
    s.listen(5)
    while True:
        c, a = s.accept()
        threading.Thread(target=tcp_client, args=(c, a), daemon=True).start()


def udp():
    u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    u.bind(('0.0.0.0', PORT))
    while True:
        d, a = u.recvfrom(2048)
        log('UDP from %s:%d: %r' % (a + (d,)))
        if a[1]:
            u.sendto(b'echo: ' + d, a)
        else:
            log('  from port 0: not answered (bind the socket on the Palm)')


if __name__ == '__main__':
    log('echo server on TCP and UDP port %d' % PORT)
    threading.Thread(target=tcp, daemon=True).start()
    udp()
