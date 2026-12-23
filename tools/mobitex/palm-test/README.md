# MbxTest: every way to use the Palm VII/VIIx radio, and its host side

`MbxTest` is a Palm OS application that exercises every way an application can use the Mobitex radio
through our base and proxy. Every send carries a payload that changes each time (a sequence number, the tick
count and random text of random length), and every answer is checked against what was sent: **OK** or
**FAILED**. `echo-server.py` is its counterpart on the host.

| | |
|---|---|
| ![](../../../docs/mobitex/inetlib/mbxtest-all.png) All: the summary (this screenshot from before the Mail test: 7 of 7). | ![](../../../docs/mobitex/inetlib/mbxtest-info.png) Info: address, MAN, proxy, radio. |

| button | what it does | payload, check | answered by |
|---|---|---|---|
| **TCP** | connects to Host:Port, sends a line, reads the answer, closes | the line comes back as `echo: <line>` | `echo-server.py` |
| **UDP** | a datagram from a bound local port to Host:Port | comes back as `echo: <datagram>` | `echo-server.py` |
| **Ping** | ICMP echo to Host through a raw IP socket bound to the handheld's own address | random data, sequence number: the reply has the same | the host's kernel |
| **CTP** | CTP's Echo, MsgGen and Discard to the proxy (10.1.134.165, UDP 5002) | echo: the data back; msggen: a random number of bytes 0, 1, 2 ...; discard: an empty answer | Elaine |
| **Web** | INetLib (CTP through the proxy) in raw-data mode, the URL field; **Header**: with the HTTP response header, **LZ77**: compressed (the app expands it itself), **POST**: a changing POST body | shows the answer | Elaine |
| **Mail** | INetLib's mail socket, as iMessenger uses it: one request checks for new mail and sends a message (To = the handheld's own address `<MAN hex>@mobitex.local`, a changing body) | the send is acknowledged, and the same message comes back as new mail (Elaine delivers between its users); shows each new message's size, note and time stamp | Elaine |
| **All** | Info, then TCP to 10.255.255.254 and to Host, UDP to Host, Ping to both, CTP, and Web: raw (an echo URL with a changing query), POST, with the header, LZ77 (a page of random size checked byte by byte), and Mail | a summary: `8 of 8 passed` | all of the above |
| **Info** | the handheld's IP and MAN, the proxy, and what NetLib reports of the radio: state, signal (dBm, %), base, radio ID, battery, network load, packets sent and waiting | – | the Palm |
| **Idle** (menu Options > Idle 10 min, or the remote's `RUN IDLE <seconds>`) | opens the network and keeps it open, 10 minutes or the seconds given; every 60 s the radio check (section 4: `radio power: 1`, or the charge state and a power-up; while a charge runs `idle <n>: radio unavailable: charging` instead of the ping and the echo), one ping to Host (`idle ping <n>: OK <ms>` or `FAILED`, the time to the reply or to the failure), one UDP echo to Host at Port (`idle udp <n>: OK|FAILED <ms>`) and a `ctr idle` snapshot of the radio counters, nothing else sent; the `ctr end` snapshot and `ctr delta` at the end; the network stays open after it, as after every test | the ping's echo reply, the datagram back | the host's kernel, `echo-server.py` |
| **Clear** | clears the output; while a test runs the button reads **Stop** and ends the test (All: after the test that runs, the summary lists those that ran) | – | – |

A test can be left at any time: **Stop**, or **Home** (or an application button), which also quits MbxTest. While a
test waits for an answer, the output scrolls (scroll bar, the up and down buttons). The output keeps the last 16 KB;
it follows the newest line unless it is scrolled up.

Each test run, finished, stopped or left with Home, is copied into Memo Pad: one memo of up to 4000 characters
(more: several, split at line ends), its first line `MbxTest <date> <time> <test> <i>/<n>`. HotSync brings
them to the PC (`pilot-xfer -b` backs up `MemoDB.pdb`).

Each test run also prints the radio layer's own counters, read from the Mobitex interface's globals
(`NetLibIFSettingGet` with `netIFSettingGlobalsPtr`, read only): at the start (the network open), after each of
All's tests, and at the end, followed by what changed since the start. A missed downlink frame the base sent
again can so be matched to the counter that took it. On Palm OS 4 (the Palm i705) the interface's globals are
laid out otherwise: MbxTest prints `radio counters: n/a` once instead. Each snapshot is three lines:

```
ctr <step> <ticks>: drop E88 <n> E8C <n> EA8 <n> frq <applied>/<undone> off 0x<offset> sig <signal> temp <code>/<ref>
 rx hdr <n> blk <n> bad <n> crc <n> EDA <n> MRM <n> t2 <n> FRI <n> SVP <n>
 tx cmd <n> ok <n> to <n> rssi <n> pre <n> nicd <n> q <n> gu <n>
ctr delta: EA8 +<n> EDA +<n> crc +<n> E88 +<n> E8C +<n> MRM +<n>
 tx ok +<n> to +<n> rssi +<n> pre +<n> nicd +<n> q +<n>
```

`<step>` is `start`, All's test name, `idle` (the Idle test, every 60 s) or `end`; `<ticks>` is `TimGetTicks()`
(100 a second). The counters, by their offset in the globals (Palm OS 3.2; the meanings come from the radio
layer's code):

| field | offset | what it counts |
|---|---|---|
| drop E88 | 0xE88 | received frames dropped: the mailbox to the radio task was full |
| drop E8C | 0xE8C | received frames dropped: no buffer |
| drop EA8 | 0xEA8 | received frames dropped while the host waited for the MAC |
| frq | 0xF68, 0xF6A | frequency corrections applied, undone |
| off | 0x1574 | the frequency error the receiver measured (raw word, 3584 counts = 1000 Hz; the radio steers it to 0x1922, see docs/mobitex/palm-vii-frequency.md) |
| sig | 0x1578 | the received signal (dBµV) |
| temp | 0x1584, 0x1926 | the radio's last temperature reading (byte, raw 5-bit code: the low 5 bits; unit not known) and the code at which the radio may adjust its frequency (word; 0x13 = 19 on the units seen) |
| rx hdr, blk | 0xE94, 0xE98 | header and block messages from the receiver |
| rx bad | 0xE90 | received blocks that failed their check |
| rx crc, EDA | 0x14FE, 0xEDA | blocks with a bad CRC; frames whose first block failed its CRC |
| rx MRM, t2, FRI, SVP | 0x1502 + 4 × type | frames received of type 1 (MRM), 2, 14 (FRI) and 15 (SVP) |
| tx cmd | 0xE9C | transmit commands to the modem |
| tx ok, to, rssi, pre, nicd, q | 0xF4A + 4 × result | each send's result: sent; no slot within the slot timeout; refused, signal too low; slot wait pre-empted; refused, NiCd too low; refused, header quality too poor |
| tx gu | 0xF91 | transactions given up after the last repeat |

When the interface does not give its globals the run says `radio counters: not available (err 0x....)` once and
goes on. The globals live only while the network is open; the counters count from the moment it opened (on the
emulator they read 0 right after the first open).

Host and Port default to 172.31.255.254 and 7007. While the app runs it holds one UDP socket open, which keeps
the radio up (with no socket open the Palm sends INACTIVE about a second after each exchange). Once INetLib is
open the Palm's signal-strength bars show in the title bar.

## 1. Build

Once, the toolchain: the Debian/Ubuntu packages of prc-tools-remix and pilrc
(https://github.com/jichu4n/prc-tools-remix/releases, https://github.com/jichu4n/pilrc/releases; the package for
your release, e.g. `trixie`) and the Palm OS 3.5 SDK headers:

```
sudo dpkg -i prc-tools-remix_2.3.6.trixie_amd64.deb pilrc_3.2.91.trixie_amd64.deb
sudo mkdir -p /opt/palmdev
sudo ln -s /path/to/palm-os-sdk/sdk-3.5 /opt/palmdev/sdk-3.5
sudo palmdev-prep
```

Then:

```
cd tools/mobitex/palm-test
make                    # -> MbxTest.prc
```

## 2. The host side

The TUN device for the base, once per boot (`docs/mobitex/ip-routing.md`):

```
sudo ip tuntap add dev mbx0 mode tun user $USER
sudo ip addr add 10.255.255.254 peer 10.0.0.0/8 dev mbx0
sudo ip addr add 172.31.255.254/32 dev mbx0
sudo ip link set mbx0 mtu 512 up
```

Then, each in its own terminal:

```
python3 tools/mobitex/palm-test/echo-server.py              # TCP and UDP echo on port 7007
cd tools/mobitex/elaine && python3 elaine.py                # the proxy, 127.0.0.1:4061
OUT_DIR=~/mobitex-runs TXGAIN=45 RXGAIN=25 PPM=<measured> \
  tools/mobitex/sdr/base-run.sh --gateway 127.0.0.1:4061 --gateway-tun mbx0     # the base on air (B210)
```

`PPM` is the B210's crystal error from `recalibrate`; the gains are for a Palm next to the antenna
(`docs/mobitex/quick-start.md`).

On the emulator the bridge starts the base (next section); the echo server and Elaine are the same.

## 3. Install and start

**Emulated Palm VIIx** (CloudPilot with `tools/mobitex/emu/cloudpilot-palmviix-mobitex.patch`). The bridge
starts the emulator and the base, installs the app through the emulator's command line and launches it:

```
cd tools/mobitex/bridge
PALM_DIR=/path/to/cloudpilot BASE_ARGS='--gateway-tun mbx0' \
  EMU_CMDS='install /path/to/tools/mobitex/palm-test/MbxTest.prc;launch MbxTest' \
  python3 mbxbridge.py 1200 palm-viix.img
```

The image must be an activated unit (a MAN of its own: `docs/mobitex/activation-workflow.md`). With an emulator
started by hand: `emu.sh cmd 'install /path/to/MbxTest.prc'`, then `emu.sh cmd 'launch MbxTest'`.

**Real Palm VII/VIIx**: over HotSync with pilot-link (`docs/mobitex/real-palm-dlp-tools.md`), then tap the
MbxTest icon in the launcher (category All):

```
pl/bin/pilot-xfer -p /dev/ttyUSB0 -i tools/mobitex/palm-test/MbxTest.prc     # press HotSync when it asks
```

## 4. What you see

Press **All** (a few minutes over the radio). Each test prints what it sends and its result; parts of runs on
the emulated Palm VIIx (some tests left out):

```
TCP 10.255.255.254:7007, 42 bytes
echo: MbxTest #1 t=9535 kbcbpqjqonxifwvj
TCP: OK
UDP 172.31.255.254:7007, 55 bytes
UDP: OK
ping 10.255.255.254, seq 4, 21 data bytes
ping: OK
CTP msggen, 28 bytes asked for
CTP msggen: OK
Web LZ77, 5785 bytes
LZ77: 764 bytes received, 5785 expanded
Web LZ77: OK
---- summary ----
8 of 8 passed
```

and **Info** (pressed right after the start, before the Palm had a channel):

```
my IP 10.1.171.205, MAN 109517 (0x0001ABCD)
proxy 10.1.134.165 port 5002
radio: on, scanning
signal: -113 dBm
signal: 0 %
radio ID: 0B1C21D1 0001ABCD
```

`echo-server.py` logs each TCP connection and datagram with the Palm's address (10.<its MAN>); Elaine logs the
CTP and Web requests; the base logs each IP packet (`IP protocol 6/17/1 ... to the host`).

Things to know:

- **UDP to a 10.x.y.z host does not work**: the Palm sends UDP to any 10/8 address in the proxy's short form,
  without the destination port. Use 172.31.255.254 (or any address outside 10/8). TCP and Ping work to both.
- **The Palm i705 (Palm OS 4.1) reaches only 10/8**: its Mobitex interface has the subnet mask 255.0.0.0, and
  its Net Library adds the default route at an interface's start for any interface but `ram_` (the Mobitex
  one) and `loop`, whatever `netSettingDefaultRouter` says. IP to any other address is dropped before the
  interface sees it (TCP connect: 0x1212 timeout). MbxTest reports its TCP, UDP and Ping tests to such a Host
  as `n/a` there, and All counts only the tests that apply ("5 of 5 passed").
- **The network is opened by name** (`.CTPWireless`, the configuration the Palm's Diagnostics opens): on a
  fresh Palm VII (OS 3.2) the default configuration points to nothing and `NetLibOpen` fails with 0x120C. Info
  shows which configuration was opened, all configurations, and what `.Default` stands for.
- **The radio is switched on once per network open, and checked at each test.** The first test opens the
  network and then the held UDP socket; the Net Library powers the radio up when its first socket opens
  (if the power then reads 0 without a reason, MbxTest powers it up itself as below). At every later test
  (each of All's tests, and every minute of Idle) MbxTest reads `netIFSettingPowerUp`: 1 gives
  `radio power: 1`; 0 makes it bring the interface up (`NetLibConnectionRefresh`) and set the setting to 1
  once, as the Palm's Diagnostics does: `radio power: 0, interface up|down`, `radio power: refresh
  0x0000/0x0000`, `radio power: set 1: 0x0000`. Before each power-up it prints the transmitter charge state
  from `HwrBattery` (selector 6): `radio: charging, at most <n> min left` (the 70-minute charge limit; the
  charge usually ends earlier), `radio: charging, paused for another load`, `radio: charge suspended, AAA
  low`, `radio: charge scheduled <hh:mm>, in <n> min`, `radio: not charging, last charge <hh:mm>: <how it
  ended>` or `radio: charge state not available (0x....)`. While a charge runs the radio refuses to power
  up, so MbxTest does not try: the test fails with `radio unavailable: charging, ...` (Info and Idle still
  run). One second after a power-up it prints `radio power: <0|1>, no reason` or `radio power: 0, reason
  0x126B charging` (the interface's last radio error, setting 0x800A, cleared when read: 0x126B charging,
  0x1271 charge suspended (AAA low), 0x1266 NiCd low, 0x1270 NiCd sag, 0x1269 refused (AAA would sag),
  0x126A antenna down, 0x126C antenna went down). A real Palm VII after a hard reset stayed silent on the
  radio until Diagnostics set it.
- **Ping needs the socket bound** to the handheld's own address; unbound, NetLib takes the packet and sends
  nothing.
- **Info** shows what the VIIx's radio stack reports; on the emulator the signal stays at its floor and battery
  and network load are not offered (`-`).
- Each test waits up to 90 seconds for an answer; Stop and Home end that wait at once (NetLib: `NetLibSelect`
  with the pen and keys, `sysFileDescStdIn`; INetLib: `INetLibGetEvent` until the socket's
  `inetSockReadyEvent`, then the read). Calls that are one blocking call are not cut short: opening the
  network, a TCP connect, the NetLib sends and the mail request.

## 5. Remote control from the PC (cradle serial port)

With the Palm in its cradle, a PC on the cradle's serial port can start the tests, stop them and read the
radio counters, and receives every line of the output as it is written. Remote is on at every start of
MbxTest; the output says `remote: on, cradle serial 57600 8N1`. **Options > Remote off** (Graffiti: command
stroke, O) closes the port, **Remote on** (command stroke, R) opens it again.

On the PC (`pyserial`; HotSync, pilot-link and any other program on the port closed first):

```
python3 tools/mobitex/palm-test/mbxremote.py ping              # OK: MbxTest answers
python3 tools/mobitex/palm-test/mbxremote.py run all -l all.log  # All, live, to the screen and all.log
python3 tools/mobitex/palm-test/mbxremote.py run idle 1800 -l idle.log  # 30 min idle: ping, UDP, counters every minute
python3 tools/mobitex/palm-test/mbxremote.py ctr               # a snapshot of the radio counters
python3 tools/mobitex/palm-test/mbxremote.py status            # radio state, signal, base, counters
python3 tools/mobitex/palm-test/mbxremote.py stop              # stops the running test
python3 tools/mobitex/palm-test/mbxremote.py watch             # prints what MbxTest sends (also button runs)
```

`-p` gives the port (default `/dev/ttyUSB0`). Each line received is printed with the PC's time in front.
`run` waits for the end of the run; Ctrl+C sends STOP and waits for the end. `-a` sets how long it waits for
the answer to a command (default 15 s); during a blocking call (below) a command is answered only after it,
up to 90 s later. Exit codes: 0 the command was taken and, for `run`, the run passed (or ended, for a run
without a check: INFO, IDLE); 1 refused, failed or stopped; 2 no answer (MbxTest not open, Remote off, the
Palm off or not in its cradle) or the port cannot be opened. `run idle` waits up to 5 minutes past the seconds
asked for.

The protocol, plain ASCII lines at 57600 bit/s, 8N1, no flow control. The PC sends one command a line (CR,
LF or both end it; upper or lower case):

| command | what MbxTest does |
|---|---|
| `PING` | answers OK |
| `RUN <test>` | starts a test run; `<test>`: `TCP10` (TCP to 10.255.255.254), `TCP` (TCP to Host), `UDP`, `PING10` (ping 10.255.255.254), `PING` (ping Host), `CTP`, `WEB` (All's Web: raw, POST, header, LZ77, checked), `MAIL`, `INFO`, `ALL`, `IDLE`; Host and Port are the form's fields |
| `RUN IDLE <seconds>` | the Idle test for 1 to 86400 seconds (`RUN IDLE` alone: 600): the network open, every 60 s the radio check (section 4), one ping to Host (`idle ping <n>: OK|FAILED <ms>`), one UDP echo to Host at Port (`idle udp <n>: OK|FAILED <ms>`) and a `ctr idle <ticks>: ...` snapshot, the end snapshot and `ctr delta`; it ends `DONE`, or `STOPPED` by `STOP`, Stop or Home |
| `STOP` | stops the running test, as the Stop button does |
| `CTR` | a snapshot of the radio counters, as `ctr remote <ticks>: ...` (the network must be open) |
| `STATUS` | the radio's state without a test (also **Options > Status**, command stroke T): the charge line (as above, e.g. `radio: charging, at most 42 min left`) and `batteries: NiCd <n>, AAA <n> (mV, unit inferred)` (`HwrBattery` selectors 3 and 2; -1: not given) always; with the network open also `radio: on, scanning` or `on, has a channel`, `signal: <dBm> dBm`, `signal: <n> %`, `base: 0x...`, `radio ID`, battery, network load, packets sent and waiting (`-`: not given), `interface: up|down`, `power-up setting: 0|1`, and a counter snapshot `ctr status <ticks>: ...` with the temperature; with the network closed the answer is `ERR ... the network is not open` after the first two lines |

`STATUS` does not open the network: the Mobitex interface answers every one of its settings from its globals,
which exist only while the interface is up (with the network closed it returns nothing). MbxTest keeps the
network open from its first test until it quits, so after any test (or an `IDLE`) `STATUS` works. The channel
and whether the base has the unit as active are not among the interface's settings and are not shown.

Each line MbxTest sends starts with a tag and `TimGetTicks()` (100 a second), the same clock as the `ctr`
lines:

| line | meaning |
|---|---|
| `HELLO <ticks> MbxTest remote` | the port was opened |
| `OK <ticks> <command>` | the command was taken (for `CTR`: after its lines) |
| `ERR <ticks> <command>: <reason>` | it was not: unknown command or test, `a test runs`, `no test runs`, `the network is not open` |
| `RUN <ticks> <test>` | a run starts, from the PC or from a button (the name as in its memo) |
| `L <ticks> <text>` | a line of the output, as it is written; unprintable characters as `.` |
| `END <ticks> <test> <verdict> <passed>/<ran>` | the run ended: `PASS`, `FAIL`, `STOPPED` (Stop, Home or `STOP`), or `DONE` for a run without a check (Info, the Web button) |
| `BYE <ticks>` | the port closes (Remote off, or MbxTest ends) |

A `RUN` while a test runs is refused (`ERR ... a test runs`), not queued. MbxTest reads the port every 0.2 s,
also while a test waits for an answer; the calls that block (opening the network, a TCP connect, the NetLib
sends, the mail request) delay a command until they return. While Remote is on the Palm does not switch
itself off. Lines MbxTest writes before Remote on are not sent.

HotSync: the HotSync button quits MbxTest, which closes the port before HotSync opens it; on the PC the
remote tool must be closed first, since HotSync's program needs the same port.

## Files

| file | what |
|---|---|
| `main.c` (the form, All), `ui.c` (the output field), `wait.c` (waiting while Stop, Home and scrolling work), `remote.c` (the PC's commands and the output over the cradle serial port), `memo.c` (each run in Memo Pad), `ctr.c` (the radio counters), `payload.c`, `net.c` (the Net Library), `info.c`, `ip.c` (TCP, UDP, ping), `bits.c`, `ctp.c`, `web.c`, `mail.c`; `app.h` (their declarations); `mbxtest.h`, `mbxtest.rcp` | the application (C, resources) |
| `Makefile` | build with prc-tools-remix and pilrc |
| `echo-server.py` | the host side: TCP and UDP echo, logs every exchange |
| `mbxremote.py` | the PC side of the remote control (section 5) |
