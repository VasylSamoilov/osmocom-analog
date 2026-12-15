# MbxTest: plain sockets over the Mobitex radio

A Palm OS test application for the IP routing of the base (`--gateway-tun`, see
`docs/mobitex/ip-routing.md`). It opens the Net Library on the handheld's default configuration (on a Palm
VII/VIIx: the radio) and tries:

- **TCP**: connects to host:port, sends a line, shows the answer;
- **UDP**: sends a datagram from a bound port, shows the answer;
- **Ping**: an ICMP echo through a raw IP socket bound to the handheld's own address;
- **Idle**: shows the Mobitex interface's inactivity timeout and close-wait time;
- **CTP**: CTP's test commands Echo, MsgGen and Discard to the proxy (10.1.134.165, UDP 5002), answered by Elaine.

While it runs it holds one UDP socket open, which keeps the Palm's radio up (with no socket open the Palm
sends INACTIVE about a second after each exchange).

## Build

prc-tools-remix and pilrc (Debian packages from https://github.com/jichu4n/prc-tools-remix/releases and
https://github.com/jichu4n/pilrc/releases), with the Palm OS 3.5 SDK headers as `/opt/palmdev/sdk-3.5`
(`sudo palmdev-prep` after linking it there):

```
make            # MbxTest.prc
```

## On the emulator

```
EMU_CMDS='install /path/to/MbxTest.prc;launch MbxTest' BASE_ARGS='--gateway-tun mbx0' python3 mbxbridge.py ...
```

An echo server on the host (TCP and UDP port 7007) answers the tests: host 10.255.255.254 for TCP,
172.31.255.254 for UDP (UDP to a 10/8 address loses its destination port on the Palm).
