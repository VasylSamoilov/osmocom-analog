# IP routing: TCP, UDP and ICMP from a Palm VIIx to the host (`--gateway-tun`)

The Palm.Net design (Palm's patent US 2001/0032254 A1, "Header compression" and "Tunneling support") lets
the wireless network carry any IP packet, not only CTP to the proxy. The Palm's Mobitex interface sends IP in
two forms:

| destination | form | what is in the MPAK |
|---|---|---|
| 10/8 (the proxy 10.1.134.165 and any other 10.x.y.z) | **C-UDP** to MAN = the low 24 bits of the address | a flags octet and only the IP/UDP fields that differ from the defaults. UDP is always sent in the short proxy form: the Palm's own port only, **the destination port is left out** (taken to be the proxy's 5002) |
| anything else | **raw IP** (HPDATA HPID 5) to the IP gateway MAN 0x018AA0 | the whole IPv4 datagram, ports and all |

TCP and ICMP keep their own headers in both forms. A Palm's own address is 10.<its MAN>, e.g. MAN 0x01ABCD =
10.1.171.205.

The Palm OS documentation says applications "cannot directly use the net library to make wireless
connections" and should use INetLib (CTP through the proxy). On the VIIx the Net Library works over the radio all
the same, as the tests below show.

## Overview: what goes where

**How the Palm sends IP, and what the base does with it** (base with `--gateway` and `--gateway-tun`):

| path | the Palm uses it for | in the MPAK | to Elaine | to the host (TUN) |
|---|---|---|---|---|
| C-UDP, short form (flags 0x80) | UDP to any 10.x.y.z | the Palm's source port only; the destination port is left out (taken as 5002) | to the proxy MAN 0x0186A5 (10.1.134.165): all CTP | to another 10.x MAN: rebuilt with destination port 5002, so **generic UDP to 10/8 does not work** |
| C-UDP, full form (protocol and other fields) | TCP, ICMP, anything not UDP, to 10.x.y.z | the fields that differ from the defaults, then the TCP/ICMP header as it is | ICMP echo to the proxy: **answered by the base** (Diagnostics System Test) | everything else, rebuilt to IPv4 |
| raw IP (HPDATA HPID 5 to MAN 0x018AA0) | any destination outside 10/8 | the whole IPv4 datagram | UDP to port 5002 (CTP with the proxy set to such an address) | everything else: TCP, UDP, ICMP |
| activation (HPDATA HPID 0x7F to MAN 0x000015) | Activate; the network's deactivation order | the activation request or answer | always (activation server) | – |

From the host to the Palm: a source in 10/8 goes as C-UDP from the MAN of that address, any other source as raw
IP from MAN 0x018AA0.

**What Elaine answers** (details in `web-clipping-and-mail.md` and `10-ctp.md`):

| CTP | Elaine | used by |
|---|---|---|
| URL request, http | CML pages, forms (GET, POST), 404, requests of several datagrams, Get More | Clipper, web clipping applications |
| URL request, https | yes, when the Palm has our key (`palm-ident.py set-key`) | Clipper's secure pages |
| mail | check, send, Get Next / Get Rest, accounts and passwords, delivery between local Palms, error codes | iMessenger |
| Echo, MsgGen, Discard (2, 3, 4) | yes | test tools (MbxTest's CTP button) |
| ConvertTo CML (0), CML 8-bit (1) | CML | Clipper |
| ConvertTo none (3) | the bytes as they are, ContentType, the HTTP header if asked, cut to the client's maximum | INetLib applications (INetLow) |
| ConvertTo none with LZ77 (2) | Palm's LZ77 format, ContentEncoding `lz77` | INetLib applications that expand it themselves: with the add-on Lz77lib.prc (INetLow sample; the VII and VIIx ROMs have no LZ77 decoder) or their own expander (MbxTest, `palm-test/web.c`: tests our compressor and expander over the air, not ROM support) |
| request extensions | mail user, password and server flags used; ConvertTo and the HTTP header honoured; network ID, user ID, locale ignored | |
| response extensions | ContentType, ContentEncoding, UntruncatedSize | INetLib applications |
| RMP re-transmit request (Palm's design) | never sent: the VIIx does not implement it | – |
| activation, deactivation | activation server, every grant code, `spool/deactivate.txt` | Activate, the operator |

**Plain sockets in a Palm application** (Net Library over the radio):

| socket | works | what the application must do |
|---|---|---|
| TCP | yes, to any address | keep a socket open while the link should stay up, or the last ACK and FIN wait for the next use of the radio |
| UDP | yes, to an address **outside 10/8** (e.g. 172.31.255.254) | bind a local port (unbound it sends from port 0); not to 10.x.y.z (the port is lost) |
| ICMP (ping) | yes | raw INET socket with protocol IPRAW, **bound to the handheld's own address**, IP header built by the application |
| the radio | the Palm sends INACTIVE about a second after its last socket closes | hold a socket open for as long as the link should stay up |
| opening the network | `NetLibOpen` opens the configuration `.Default`. On a fresh Palm VII (OS 3.2) that alias points to nothing (`NetLibConfigAliasGet`: 0xFFFF), so `NetLibOpen` fails with netErrNoInterfaces (0x120C) | open the wireless configuration by name, as the Palm's Diagnostics does: `NetLibConfigIndexFromName(".CTPWireless")`, then `NetLibOpenConfig`. Clipper and iMessenger open it through the INet library. (After Diagnostics has run, NetLib stays open with the radio up for a while, which is why a plain `NetLibOpen` then works.) A real Palm VII's memory shows the same table: `.Default` unset (0xFFFF), `.CTPWireless` an alias of `_RAMCTP`, the radio configuration |

In short: 10.1.134.165 port 5002 is the proxy (CTP only); other 10.x.y.z addresses are fine for TCP and ICMP
but not UDP; anything outside 10/8 carries full IP.

## Setting up

The base passes the Palm's IP to a TUN device of the host, and what the host routes back to 10/8 through it
to the Palm. CTP to the proxy and activation still go to Elaine (`--gateway`).

```
sudo ip tuntap add dev mbx0 mode tun user $USER
sudo ip addr add 10.255.255.254 peer 10.0.0.0/8 dev mbx0
sudo ip addr add 172.31.255.254/32 dev mbx0          # a host address outside 10/8, for UDP (see below)
sudo ip link set mbx0 mtu 512 up
mobitex ... --gateway 127.0.0.1:4061 --gateway-tun mbx0
```

- The MTU of 512 keeps each datagram in one MPAK.
- To reach other networks, enable forwarding and NAT for 10.0.0.0/8 on the host (left to you; off by default).
- Raw IP UDP to port 5002 stays with Elaine (the proxy's CTP); everything else goes to the TUN device.
- C-UDP to a MAN that is no subscriber here goes to the TUN device. To a subscriber it is switched to that Palm
  as before.
- From the host: a source in 10/8 goes to the Palm as C-UDP from the MAN of that address, any other source as
  raw IP from the IP gateway MAN. A datagram the host resends while the same one still waits for the radio is
  not queued twice.

## What works (emulated Palm VIIx, test app MbxTest)

| test | path | result |
|---|---|---|
| TCP to 10.255.255.254:7007 (echo) | C-UDP, flags 0x10 (protocol) | connects, sends, gets the echo |
| UDP to 172.31.255.254:7007 (echo) | raw IP both ways | the echo arrives |
| UDP to 10.255.255.254:7007 | C-UDP short form | **does not work**: the destination port is not sent; use an address outside 10/8 for UDP |
| ICMP echo to 172.31.255.254 (raw IP socket) | raw IP both ways | the echo reply arrives |

A UDP socket must be bound to a local port (`NetLibSocketBind`): unbound, NetLib sends from port 0, which no
host can answer. An INET raw socket takes only TCP, UDP or IPRAW as its protocol and must be bound to the
handheld's own address (Palm OS Reference, NetLibSocketOpen); the sender builds the IP header. Unbound, NetLib
takes the packet and sends nothing.

## The radio goes inactive when no socket is open

About a second after an application closes its last socket the Palm brings its Mobitex interface down and
sends INACTIVE; iMessenger and Clipper do this after every request. The base then returns what the host sends
with NO_TRANSFER until the Palm sends again (ACTIVE). For TCP this means the Palm's last ACK and its FIN go out
only at the next use of the radio (the close took about two and a half minutes in a test).

**An application keeps the radio up by keeping a socket open.** MbxTest holds one idle UDP socket from the
moment it opens the network until it exits: no INACTIVE comes, and a whole TCP exchange including the close
took 7 seconds. The SDK's per-interface inactivity timeout is not offered by the Mobitex interface
(`netErrUnknownSetting`).

## MbxTest

`tools/mobitex/palm-test/`: a Palm OS application (prc-tools-remix, Palm OS 3.5 SDK) that uses the radio in
every way above, TCP, UDP, ping, CTP's test commands and INetLib raw data (with the header, LZ77, POST), each
with a changing payload that is checked when it comes back, plus Info (address, MAN, radio state and signal).
`echo-server.py` there is the host side. Its README has the build, the install (emulator or HotSync) and what
you see.
