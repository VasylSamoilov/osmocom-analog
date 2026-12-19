#!/usr/bin/env python3
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
"""The host side of MbxTest: echoes TCP and UDP on one port (default 7007), on all addresses.

Each TCP line and each UDP datagram comes back with "echo: " in front. A UDP datagram from port 0 (an
unbound Palm socket) is logged but not answered. A UDP answer leaves from the address the datagram was sent
to. Pings need nothing here: the host's kernel answers them.

    python3 echo-server.py [port]

With the base's --gateway-tun mbx0 and mbx0 holding 10.255.255.254 and 172.31.255.254 (docs/mobitex/
ip-routing.md), MbxTest reaches it at either address: TCP to both, UDP to 172.31.255.254 (UDP to a 10/8
address loses its destination port on the Palm).
"""

import socket
import struct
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
    u.setsockopt(socket.IPPROTO_IP, socket.IP_PKTINFO, 1)
    u.bind(('0.0.0.0', PORT))
    while True:
        d, anc, _, a = u.recvmsg(2048, socket.CMSG_SPACE(12))
        # struct in_pktinfo: interface index, local address, destination address of the datagram
        dst = next((x[2][8:12] for x in anc if x[:2] == (socket.IPPROTO_IP, socket.IP_PKTINFO)), None)
        log('UDP from %s:%d to %s: %r' % (a + (socket.inet_ntoa(dst) if dst else '?', d)))
        if a[1]:
            # The answer leaves from the address the datagram was sent to.
            pi = [(socket.IPPROTO_IP, socket.IP_PKTINFO, struct.pack('=I4s4s', 0, dst, bytes(4)))] if dst else []
            u.sendmsg([b'echo: ' + d], pi, 0, a)
        else:
            log('  from port 0: not answered (bind the socket on the Palm)')


if __name__ == '__main__':
    log('echo server on TCP and UDP port %d' % PORT)
    threading.Thread(target=tcp, daemon=True).start()
    udp()
