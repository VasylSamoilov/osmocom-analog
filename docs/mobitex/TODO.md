# Mobitex: to do

Open work for the base (`src/mobitex/`), Elaine and the tools, in the order it should be done. The state of the
standard against the base is in `15-standard-conformance.md` / `16-gaps.md`; what works now is summarised in
`ip-routing.md` (overview) and `web-clipping-and-mail.md`.

## 1. Other Mobitex terminals (parked 2026-12-15)

Goal: the base serves standard Mobitex devices, not only the Palm VII/VIIx: Ericsson / Sony Ericsson radio
modems (Mobidem, M2190, M3000, M3090, driven over MASC from a PC), RIM BlackBerry 950/957 and RIM 802D/902M
modems, host applications over a standard host interface, and anything that follows the MIS.

The base decodes a real Palm VII's uplink on air since 2026-12-19 (section 5). For the other terminals every step is
tested with the emulated Palm wherever its firmware handles the frame (an independent implementation) and with
synthetic terminals otherwise; results from synthetic terminals only prove consistency with our own reading of
the standard and are marked so in the docs.

Build order:

1. **Subscriber table** (one file, like Elaine's `accounts.json`): MAN, ESN, kind (radio or host), groups,
   personal subscriptions with password, mailbox on/off. Today groups and personal subscriptions come from the `--group` and `--subscription` options.
   Refuse MANs that collide with the gateway MANs (0x0186A5, 0x018AA0, 0x000015) and the temporary MANs
   0x20–0x2F. Decide what "subscriber" means for the C-UDP → TUN rule (today: "no such mobile here").
2. **Guards before anything that can send them**: an ILLEGAL return (the Palm offers deactivation) only with an
   explicit per-MAN opt-in. Done: DIE goes out only with `MOBITEX_ALLOW_DIE=1` in the
   environment, an AREALIST that allows no area never.
3. **What MASC specifies** (MASC guide, MIS). Done: SENDLIST fan-out; MAILBOX_F on LIVE, GROUPLIST and
   AREALIST; the network DTESERV MPAKs (TIME, INFOREQ, ESNREQ, ROAMORD, AREALIST, LIVE, DIE, LOGOUTORD,
   FLEXLIST) from the message FIFO; TIME to all terminals at each full hour (`--time-hourly`) and to a terminal
   that registers (`--time-on-register`), both off by default; groups other than 7 (`--group`)
   in the members' GROUPLIST and sent to every member; personal subscriptions (`--subscription`): LOGINREQ
   checked, LOGINREF for an unknown MAN or a wrong password (the MIS returns the LOGINREQ ILLEGAL), last login
   wins with LOGOUTORD to the old terminal, FLEXLIST after each change and on FLEXREQ, at most 7 per terminal
   (the MIS value; an operator's customer documents, Mobile Tracking Systems, say 6 or 7), MPAKs to a
   subscription logged in nowhere kept in the mailbox until login; UNKNOWN_F returns back to the original
   sender with NO_TRANSFER; POSACK copies to mobile senders (never mailboxed, none for group traffic).
   Open: repeat a LOGOUTORD the old terminal did not receive when it next sends (MIS L18639–18641); an MPAK
   from a terminal to a subscription logged in nowhere still goes back NO_TRANSFER instead of to the mailbox;
   the other returns to mobile senders (CONGEST, MAX_REP, IN_MAIL, mailbox expiry) are only logged.
   ESN allow-list (low priority: this is a test network, not an operator's): a registration with an ESN not on
   the list is ignored (logged, not answered); the base does not send DIE for it.
4. **Host interface**: a fixed terminal is a subscriber whose link is TCP: fixed-terminal MASC (MIS L20148–20366,
   MASC L500–810, L1179–1465), on the same queues and return path as radio subscribers, so traffic states,
   mailbox and POSACK behave the same. Tests: MbxTest UDP to 10.<host MAN> (Palm → host); a TEXT MPAK from the
   host to the Palm.
5. **Network presets** from the operators' modem configurations (mobitex.com archive, its `config` downloads): frame
   sync, channel plan, duplex spacing, e.g. Cingular US B433 (3601–3990, 39 MHz), Rogers C4D7, Transcomm UK A2F7
   (two sub-bands), Mowic 3B48. A real Ericsson or RIM unit only looks at its configured network.
6. **R14N terminals (RIM, M3000)**: REVISION INFO ≥ 1 with SBF_ACK, LOWPOWER and SKIPNUM. Off by default. Do
   not build SBF_ACK from the inferred layout (`14-sbf-ack-and-voice.md`) alone. The CML CMX909B datasheet
   (D/909B/2, 2008, sections 5.3.2 and 5.5) gives the on-air form of the short block frame of the extended
   battery-saving protocol: the frame head, then exactly one **Short Data Block** of 4 data bytes + 2 CRC bytes
   (the same CRC-CCITT), 4 FEC bits a byte, 72 bits interleaved as 6 rows x 12 columns read column by column,
   then scrambled (the scrambler restarts once per frame). It does not say when a short block frame is sent or
   how a receiver tells it from a normal frame (the host chooses; presumably from the control bytes). Check 14
   against it, and read the M3000 integrator's manual and the BlackBerry Radio API
   (found in the mobitex.com archive and in RIM's BlackBerry SDK 2.5) first. Cheap evidence: run the emulated
   VIIx with REVISION INFO 1 and see what it transmits; check that the bridge forwards short frames.
7. **BlackBerry (started 2026-12-16):** the base passes the BlackBerry gateway MANs' MPAKs to a server
   (`--gateway-term`; 0x0186BF mail, 0x018C0A registration) and `tools/mobitex/bramble` is the gateway:
   registration, service book, mail with compression, every mail command ("More", confirmations, errors,
   notices, phone/fax/pager recipients, replies/forwards, read receipts), encrypted mail, PIN messages,
   contacts as attachments, address book search by mail; format in `blackberry.md`. The base
   has what a RIM 950 needs on the air: FRI CFlags 4, the free-cycle window, the SBF_ACK (`--revision-info`),
   the SVP6 list length both terminals read (`--svp6-count both`, the default). Tested with RIM's SDK 2.5
   simulator (957) through a directory bridge, and on air with a real 957, which registers and exchanges mail
   both ways, plain and encrypted. The 2.5 browser (IPPP), the address lookup (ALP) and the Go.Web
   browser of software 2.1 are in Bramble (`services.py`, `goweb.py`, `blackberry.md`). Open work is
   in section 7.

Test harness: first check whether osmocom's mobile mode can do a whole ABD → ATD → MRM → ACK exchange against
the base through the bridge; if not, grow the bridge's synthetic mobiles (`FAKE_MANS`) into a scripted terminal
(registration, TEXT/DATA/STATUS/HPDATA both ways, login, groups). After each step re-run the Palm checks: web,
mail, activation, MbxTest **All**.

## 2. Smaller items for the base and Elaine

- NAT for the Palms' IP through `mbx0` to the Internet: a documented `iptables` line and a helper script (off by
  default).
- Elaine: log the request extensions it ignores (network ID, user ID, locale); a wireline path (CTP over TCP to
  port 5002, as POSE and a Palm on a serial cable use it; the network and user ID extensions exist for it).
- BKD (channel change) and TST (silence order): known from the Palm's code, never seen to act. Two BKDs injected
  into an idle emulated VIIx (`dl_inject.fifo`) changed nothing visible; find out in which state the Palm acts on
  them (probably during an access) before the base sends them. Needs a second channel to be of use.
- Control flags bits 2 and 3 of the frame head: no source gives their meaning.

## 3. Multi-channel base station

Today one `mobitex` process is a base station with one channel pair (one `mobitex_t`). A Mobitex base station
serves several; the protocol already counts on it (SVP3 neighbour lists, SVP2 channel orders, BKD channel
changes).

- Options: several channel pairs on one SDR, as the other osmocom-analog networks take several channels; base ID,
  area ID and base MAN once for the base station.
- State, per channel: the sweep, the link queues and the uplink timeline (`mobitex_t`), the SVP5 poll position.
  Per base station: which channel each mobile is on, the gateways (one per process; their state is file-level
  today, B56 in the cleanup list), the message FIFO.
- Traffic: the downlink goes out on the channel the mobile was last heard on; channel orders (SVP2, BKD) to move
  mobiles; spreading the load over the channels.
- Tests: two channels with an emulated Palm on each, and a mobile moved from one to the other.

## 4. Palm side

- Palm VII (Palm OS 3.2): the emulator, the C-UDP path, Activate 3.2, our key on 3.2; run every test on it.
- Over-the-air key updates signed by us need a change to the Palm's ROM (later; HotSync with
  `palm-ident.py set-key` until then).

## 5. Real hardware (B210, a real Palm VII)

Done 2026-12-19/20 (`real-palm-run-2026-12-19.md`): the base decodes the real Palm VII's uplink live; activation,
web clipping, https, mail and MbxTest All (8 of 8) work on air, with base/area 1/1, the grant → MRM → ACK exchange and
the base sending the default battery-saving sweep (whether the Palm stands by was not checked); MbxTest's Info, counters and charge state read on the real unit. Open:

- One first-exchange MRM repeat per base session; the first downlink sequence number after a base restart.
- What refused the radio's power-up from 03:25 to 10:16 on 2026-12-20 (`palm-vii-charging.md` §10).
- Whether the Palm's 1.2 ppm offset from the base (`palm-vii-frequency.md` §4.6) is the Palm's or ours (accepted for
  now).
- `palm-ident.py` against a real unit: the sample server key was installed over HotSync on 2026-12-19; which tool
  did it is not recorded here.

## 6. Real hardware (BlackBerry 957)

Low priority:

- Network clock (`tools/mobitex/bb-clock`): tested in the simulator only. Load it on a real 957, send
  `TIME <MAN>` once and see whether the handheld passes the packet to the program and the clock is set. Then
  `--time-on-register 1` for everyday use. Each load into the free rest of a program group costs about 2 KB of flash
  for good.
- Flash of removed programs: it is given back only when the whole group is erased. Getting it back means
  erasing a 64 KB sector and writing it again without the removed program; no tool does this yet.
- After the radio repair (`blackberry-radio-repair.md`): whether the radio comes back by itself after a restart, and the
  cause of "Device Error 109".
- `tools/mobitex/bb-desktop` with a real handheld, beginning with its `list` command.

## 7. Bramble (BlackBerry gateway)

Tested in the simulator only, to be tried on a real 957 (software 2.1):

- Go.Web: set both gateway MANs to the mail gateway's and "Encryption Method" to "Type I" in its preferences, open
  the start page, a link, a form, a page with pictures.
- Contacts both ways, address book search by mail, attached texts and file names, forwarding with files, PIN messages
  between two handhelds, the notification level.

To build:

- Calendar over the air (CICAL). The handheld software 2.7 has programs for it that could show in the simulator what the
  handheld expects.
- Handheld mail to the Internet: it ends in `spool/outbox` now; hand it to an SMTP server.
- Attached e-mails (message/rfc822) are dropped without a note to the reader.
- Text of PDF and Word attachments, pictures in mail. Software 2.7 has a document viewer; 2.1 and 2.5 show text only.
- Mail text in other alphabets: it goes out as Latin-1, so Cyrillic becomes "?".
- Go.Web: a readable answer for a handheld set to "Type II" (only logged now), which would otherwise wait without a
  message.
- Fax, phone, pager and voice recipients without a hook are confirmed although nothing was sent: answer with an error
  instead?
- An address book for the live spool, from a `.vcf` or `.csv` file.
