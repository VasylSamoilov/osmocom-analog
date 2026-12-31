# Activating a Palm VIIx on an osmocom Mobitex network

Step by step: from a Palm VIIx that has never been activated (or was activated on Palm.Net) to a unit with a MAN and a
user name from **our** network, using the Palm's own **Activate** application over the air.
Tested end to end on the emulated Palm VIIx (Palm OS 3.5, unmodified ROM); every screenshot below is from that run.
A real Palm VII (Palm OS 3.2) was activated the same way over the air on 2026-12-19
(`real-palm-run-2026-12-19.md`); its screens are not shown here.

## 1. How it works, in short

Activate does two things over the air:

1. **The MAN request.** The Palm, still without a MAN of its own, takes a temporary MAN (0x20..0x2F) and sends a request
   to MAN 0x000015. It carries the device identity and the registration data: contact, billing, three user names and a
   password. The answer grants a MAN (or gives a reason why not: user names taken, ...).
2. **The account page.** On its new MAN the Palm opens `https://myaccount.palm.net/cgi-bin/activation.cgi?man=...&pw=...`
   through the Palm.Net proxy address. Our page's **Finish** link hands the user name back to Activate, which stores it:
   the unit is activated.

Both parts are encrypted to the **server key** the Palm holds (`'SECU','PK'`). Out of the box that is Palm.Net's key,
which nobody can use any more. So our own key has to go onto the Palm **before** Activate runs: that is the HotSync step.
(It is a public key, not a certificate: the Palm takes it as it is, there is no signature.)

```
 Palm VIIx ──radio──> osmocom mobitex base ──UDP──> Elaine (proxy) + activation.py
   'SECU','PK' = our key       --gateway 127.0.0.1:4061      ELAINE_KEYS = our key (private part)
                               --gateway-act-man 0x15        the Palm's activation key (built in)
```

## 2. The tools

| tool | where | what it does |
|---|---|---|
| `mobitex` | `src/mobitex/` | the base station. `--gateway HOST:PORT` passes the Palm's IP traffic and the activation MAN's traffic (`--gateway-act-man`, default 0x15) to the server. |
| `elaine.py` | `tools/mobitex/elaine/` | the Palm.Net proxy ("Elaine"): web clipping, mail, https. |
| `activation.py` | `tools/mobitex/elaine/` | the activation server inside Elaine: grants MANs and user names, keeps the accounts (`spool/accounts.json`), serves the activation page. |
| `palmsec.py` | `tools/mobitex/elaine/` | makes our key pair (`genkey`), prints the Palm's part (`pub`). |
| `palm-ident.py` | `tools/mobitex/palm-dlp/` | **talks to the Palm over HotSync** (see below): reads the identity, battery and key, installs or removes our key. |
| `palm-ident.c` | `tools/mobitex/palm-dlp/` | the same in C, on top of pilot-link. |
| `pilot-xfer` | pilot-link | backup of the Palm's databases. |
| `mbxbridge.py`, the emulator patch | `tools/mobitex/bridge/`, `tools/mobitex/emu/` | the whole run without radio, on an emulated Palm VIIx (section 9). |

### palm-ident.py

A HotSync client in plain Python (standard library only; no pilot-link, nothing installed on the Palm). It speaks the
HotSync serial protocol (SLP framing, PADP, CMP, DLP) itself and uses DLP RPC to run the Palm's own system calls
(`HwrNVPrefGet`, `HwrNVPrefSet`, `HwrGetROMToken`, `HwrBattery`, `MemMove`; trap numbers from the Palm OS SDK). The Palm
keeps its radio identity, proxy address, user name and server key in non-volatile preferences, which these calls read
and write.

```
palm-ident.py [-p /dev/ttyUSB0 | -p usb] [-b 57600] [-d] COMMAND
  info                everything: ROM version, HotSync user, ROM tokens (snum, mbtx), identity, key, batteries
  read                radio identity ('rdio' #3: MAN, network id), 'inet' IP / UN / it; i705: also the user number,
                      the address and the activation key
  read-key            the server key 'SECU' 'PK'
  set-key HEX|FILE    install our key (Key2 record as hex, or the palmsec.py key file); clears the key cache
  del-key             remove it: back to the built-in Palm.Net key; clears the key cache
  activate MAN [USER] VII, VIIx: write a MAN directly, without Activate (test shortcut)
  activate MAN ADDRESS
                      i705: the MAN, the user number ('sofp' 'SP', the MAN in 16 digits) and the address
                      ('skyw' 'EM')
  deactivate          MAN 0 and no user name, on the i705 also no user number and no address: the unit counts as
                      not activated again
  restore FILE        write back an activation saved by activate or deactivate
  del-download        i705: delete the "Activation Download" database an interrupted activation leaves
                      ("Download Error" in Activate). The Palm opens it at each soft reset and then cannot
                      delete it: hold the scroll-up button during a reset, run this, then soft-reset
  battery             transmitter (NiCd) and AAA voltages
  clock               the Palm's date and time, the difference to this computer's, and its time zone
  set-clock [TIME [ZONE]]
                      set them. TIME: now (default) or "2026-12-31 16:20"; ZONE: Europe/Kyiv or GMT+02:00
                      (default: this computer's). Palm OS 3 keeps no time zone: only the date and time are set
  business show       i705: the Business mail account of MultiMail and the state of its key
  business set [ADDRESS]
                      write the key and the user's address to the Palm; makes business-key-<MAN>.json for desklink.py
  business new-key    another key: mail made with the old one can no longer be read
  business remove --yes
                      delete the key on the Palm
```
The `business` commands need the Python package `pycryptodome` and have run against a simulated Palm only; what they
overwrite is saved into `business-saved-<MAN>-<time>.json` for `restore`. How the account is used:
`web-clipping-and-mail.md`, "Palm i705: the Business account".
Every command waits for the HotSync button and ends the session itself. `-d` prints every packet.
`activate` and `deactivate` first save the unit's records into `activation-<MAN>-<time>.json` in the current
directory; `restore` accepts the file only on the same unit (ROM serial number). Soft-reset the Palm afterwards.
On a real i705 `read`, `set-key`, `deactivate`, `clock` and `set-clock` work
(2026-12-31); `activate` and `restore` are tested against a simulated Palm only.

`set-key` and `activate` also set the clock and time zone to this computer's. A Palm whose battery was empty starts
with a wrong date. On a real i705 with its clock in December 1999 the Clock alarm did not ring, and pushed mail, which
MMNotify fetches from a 40 s alarm, was fetched minutes late or only after a program that sets an alarm was opened.
With the date and time set, three mails in a row were fetched 43 or 44 s after the notice, the last one after
`set-clock` (2026-12-31). Why the alarms failed before is not known: on the emulated i705 they run in 1999 too.

The Palm turns its alarm notifications off when a HotSync starts and on again when it ends or the Palm has given up
the link.
The tool ends it also after an error and after Ctrl-C (it finishes the request it is at), and says so when the Palm did
not confirm the end: then cancel the HotSync on the Palm.

The time is set with DLP SetSysDateTime (0x14), whose handler calls `TimSetSeconds` as the Date & Time panel does; the
time zone with `PrefSetPreference`, preferences 43 (minutes east of GMT) and 44 (minutes of summer time).

## 3. What you need

- Palm VIIx, charged AAA cells, transmitter battery charged (Diagnostics → Details → Transmitter Charge).
- HotSync cradle or cable (RS-232) + USB-serial adapter → `/dev/ttyUSB0` (user in `dialout`).
- The base: USRP B210 (`tools/mobitex/sdr/base-run.sh`) and a licence for the band. Transmit only with the operator's OK.
- `python3`, pycryptodome (`palmsec.py`, `activation.py`).
- Nothing else secret: the identity block of the request is encrypted with a DES key that is the same in every
  Palm VIIx, `40 32 a0 bd 15 b7 f5 61`. `activation.py` uses it by default (`ELAINE_ACT_KEY` overrides it).

## 4. Make our key (once)

```
python3 tools/mobitex/elaine/palmsec.py genkey ~/osmocom-key.json      # private: mode 600, never in the repo
python3 tools/mobitex/elaine/palmsec.py pub ~/osmocom-key.json         # the Palm's part: 54-byte Key2 record (hex)
```

## 5. HotSync: back up, look, install the key

1. **Back up** the Palm first: `pilot-xfer -p /dev/ttyUSB0 -b palm-backup/` (press HotSync).
2. **Look at it**: `python3 tools/mobitex/palm-dlp/palm-ident.py -p /dev/ttyUSB0 info`
   - `MAN 0x0000xx: temporary MAN: not activated` → ready for Activate.
   - an activated MAN (≥ 0x30) and a user name → it was activated before (on Palm.Net or here). To run Activate again:
     `palm-ident.py deactivate`, then soft-reset.
   - Note the transmitter voltage: if Diagnostics says the charge is low, let it charge first.
3. **Install our key**: `python3 tools/mobitex/palm-dlp/palm-ident.py -p /dev/ttyUSB0 set-key ~/osmocom-key.json`
   It writes `'SECU','PK'` and deletes "Local Security Database", the RAM database where the Palm keeps the key it used
   last (otherwise it would go on with the old one). It also sets the Palm's clock and time zone.
   Check: `palm-ident.py read-key` shows `Key2 record, key version 100`.
4. Leave the proxy address at the default 10.1.134.165 (`'inet','IP'`; Prefs → Wireless → Proxy → Default): our
   network answers on it.

Undo at any time: `palm-ident.py del-key` (Palm.Net's key again).

## 6. Start the network

Each in its own terminal, from the top of the tree:

```
cd tools/mobitex/elaine && ELAINE_KEYS=~/osmocom-key.json python3 elaine.py      # listens on 127.0.0.1:4061
OUT_DIR=~/mobitex-runs TXGAIN=45 RXGAIN=25 PPM=<measured> \
  tools/mobitex/sdr/base-run.sh --gateway 127.0.0.1:4061 --gateway-tun mbx0     # the base on air (B210)
```
`PPM` is the B210's crystal error from `recalibrate`, TX 45 and RX 25 dB the gains for a Palm next to the antenna,
`--gateway-tun mbx0` needs the TUN device (`ip-routing.md`, "Setting up"); the log is `run-<date>-<time>/base.log`
under `OUT_DIR`. All of it, step by step: `quick-start.md`.
`ELAINE_MAN_FIRST` (default 0x01B001) is the first MAN handed out. Elaine logs every request: device, user names,
grant, the activation page.

**State of the radio path (2026-12-19):** a real Palm VII was activated over the air through the B210 base
(`real-palm-run-2026-12-19.md`). The base must sit on the Palm's frequency (`palm-vii-frequency.md`), and the Palm's
"Activation request" must show up in the base log as `HPDATA ... to MAN=000015`.

## 7. Activate, screen by screen

Raise the antenna, then Launcher → **Activate**. Contact and billing entries are not checked by our server: any values
will do (the card number must look like one, e.g. 4111 1111 1111 1111).

| | |
|---|---|
| ![](activation/01-launcher.png) Launcher → Activate. | ![](activation/02-diag-before.png) Before: Diagnostics → Details says *Service Activated No*, MAN = the temporary one. |
| ![](activation/10-welcome.png) Welcome: **Activate**. | ![](activation/11-security.png) Security note: **Next**. |
| ![](activation/12-billing-intro.png) Billing intro: **Next**. | ![](activation/13-terms.png) Terms of Service: **I accept**. |
| ![](activation/15-name.png) 1 of 6: name. | ![](activation/17-address.png) 2 of 6: address. |
| ![](activation/19-contact.png) 3 of 6: phone, e-mail. | ![](activation/20-service-intro.png) Service & billing intro: **Next**. |
| ![](activation/23-billing.png) 4 of 6: service, card, expiry. | ![](activation/24-username-intro.png) User name intro: **Next**. |
| ![](activation/25-username-empty.png) 5 of 6: three suggested user names (type over them)... | ![](activation/26-username.png) ...and a password (at least 4 characters). |
| ![](activation/27-confirm.png) 6 of 6: confirm, **Next** sends. | ![](activation/28-sending.png) The request goes out (antenna up). |

### If the user names are taken

The server answers "user names taken"; Activate asks for three new ones and sends again by itself.

| | |
|---|---|
| ![](activation/29-after-send.png) *Duplicate Username*: **OK**. | ![](activation/30-new-names.png) Three new suggestions, change them if you like: **OK**. |
| ![](activation/31-after-ok.png) Confirm again: **Next**. | ![](activation/33-progress.png) Sent again. |

### The MAN, the page, Finish

| | |
|---|---|
| ![](activation/34-page.png) The MAN is granted; the Palm moves to it and shows our activation page: tap **Finish**. | ![](activation/36-diag-after.png) After: *Service Activated Yes*, the new MAN. |
| ![](activation/38-web-page.png) Web clipping works on the new MAN (Elaine's test index). | |

**Finish** stores the user name on the Palm and closes Activate. If Activate is left before that, it shows
*Complete Registration* next time: tapping it opens the page again; if the password is no longer known, the page asks
for it.

## 8. Check, and what else can happen

Every answer the network can give, and how to produce each one for tests: `activation-test-states.md`.


- `palm-ident.py read`: the new MAN in `'rdio' #3`, the user name in `'inet','UN'`. `spool/accounts.json` on the server
  has the same (MD5 of the password only). The same unit gets the same MAN if it activates again.
- **Transaction Timed Out** (after 90 s): the answer did not come. Base log: did the request reach the gateway, did the
  answer go out and get acknowledged? *Activate* on that screen tries again with the next temporary MAN.
- **Activation Failed / Unable to Activate**: the server refused (see Elaine's log: `grant status`). "Need To Register"
  comes for a pre-activated unit the server does not know.
- **No answer although the request arrived** (Elaine logs `not answered: ...`, the Palm then times out): the Palm
  encrypts to another key (step 5.3 not done, or Elaine started without `ELAINE_KEYS`).
- Wrong key in the Palm after a key change: delete "Local Security Database" (`set-key` does it).
- Back to Palm.Net state: `palm-ident.py del-key`, `palm-ident.py deactivate`, or restore the backup.

## 9. Rehearse it on the emulator (no radio)

The emulated Palm VIIx (`tools/mobitex/emu/`, CloudPilot with our patch) keeps its NV preferences in a file and gets the
key from `PALM_SECU_PK`, so no HotSync is needed:

```
cd tools/mobitex
ELAINE_KEYS=~/osmocom-key.json python3 elaine/elaine.py &
PALM_SECU_PK=$(python3 elaine/palmsec.py pub ~/osmocom-key.json) PALM_MAN=0x20 PALM_USER= \
PALM_NVPREFS=/tmp/nv.txt PALM_DIR=<palm dir> EMU_CMDS=reset-hard python3 bridge/mbxbridge.py 1800 <image copy>
```
- `reset-hard` gives a factory-fresh unit (as a new Palm): confirm "Erase all data?" with the rocker up (Ctrl+Shift+Up
  in the emulator window), then the Setup screens (pen calibration), then Activate as in section 7.
- Screen: `emu/emu.sh shot FILE.png`, `emu/emu.sh tap X Y` (Xvfb :79; Palm screen x 160..640, y 120..600, scale 3);
  `xdotool type` types into the field that has the focus.
- Afterwards `/tmp/nv.txt` holds the new identity, `'inet','UN'` and the server index.
- Use a fresh unit (`reset-hard`) for activation runs: an emulator image saved with another MAN keeps that MAN's IP
  address in its network settings, and the answers to the new MAN are then dropped without a word.

## 10. Palm i705 (Palm OS 4.1): the activation download

The i705 checks its activation key on the unit and sends a request without registration fields (type 3); after
the grant its Activate downloads "additional activation components" and **runs** them. This section is read from
the ROM's code, and the download was run on the emulated i705. On a real i705 the whole activation works over the
air (2026-12-31): `deactivate` over USB, soft-reset, Activate with the key, a new MAN from the server, the download;
the Palm then says that it is activated and sends its new user id with its requests.

**The activation key.** Five digits, a check number over the radio serial number and its extension (the last two
longs of the ROM token `'mbtx'`); it does not depend on the MAN. `palm-ident.py read` shows it. Checked on the
emulated i705: the same value as the ROM's `PrvGetVerificationKeyValue`.

**A unit activated before.** `palm-ident.py deactivate`, soft-reset, then Activate with the key. The server knows
a unit by serial number and extension: an account with the same identity in `spool/accounts.json` gets its MAN
again, a new unit gets the next free MAN and the user name `palm<MAN>`.

**The download.** `http://<host>/PrcDL?...&offset=<bytes so far>` (conversion 3), in responses of 4096 bytes:
a response of exactly 4096 bytes makes Activate ask for the next one, any other length ends the download.
The offset is a signed 16-bit count: from 32 KB on the Palm sends negative offsets, past 64 KB it wraps, so the
compressed download stays under 64 KB. Activate expands it with LZ77 into at most 50000 bytes
(min(8 x compressed, 50000); 49646 bytes worked, 50646 gave "Download Error"), installs it as **one** database
(an older database of that name is deleted first) and looks for the application of type `appl`, creator `gafu`
in it.

**Inputs of the application.** One sub-launch with launch code 0x8007 and no globals, on Activate's 6 KB stack.
Its parameter block:

| offset | size | value |
|---|---|---|
| +0 | 2 | 1 (meaning not known) |
| +2 | 2 | 2 (meaning not known) |
| +4 | 4 | `'gafd'` |
| +8 | 4 | pointer to a 1024-byte text buffer, not cleared |
| +0xC | 4 | 0 |
| +0x10 | 1 | 0 |

The application may call system traps: an NV preference write and creating a database work; NetLib is not tested.

**Mail settings.** Our application also creates the database `__MMDevice` with the mail settings (`mailsetup.py`).
Activate then shows "To apply your email settings, the MultiMail Deluxe email application will now be run" and the
button Run MultiMail; MultiMail takes the settings over when it starts. Tested on the emulated i705: a mail was sent
after the activation with no settings entered. `DmCreateDatabaseFromImage` gets a memory chunk of its own: called with
an address inside the application's code it ended in a Fatal Exception. The settings are in RAM: after a loss of power
fetch them again from `http://setup.mobitex/`.

**Radio Always On.** The application also creates the database `WirelessPanelSetup` with the mode Always On (type
`WLSP`, creator `wlsp`, one record of 0x5C bytes: version 1, mode 1, 8:00 to 20:00 for "Scheduled", then zeros).
It does not switch the radio itself: after it has returned 0 and the user id is stored, the ROM's activation program
launches the Wireless panel with code 0x8007, and the panel copies the record into its own database `WirelessPanel`
and switches the radio on. The user sets nothing; a mode chosen before the activation is replaced. If the database
cannot be created, the activation still succeeds and the radio keeps its old mode. The setting is in RAM: after a
loss of power choose Always On in Preferences, Wireless. Tested on the emulated i705, not yet on a real one.

**New mail notices** (push) need a unit that has these settings: `web-clipping-and-mail.md`, "Palm i705: new mail
notices".

**Outputs.**

| output | effect |
|---|---|
| return 0 | success |
| return 1 / 3 / other | "Activation Cancelled" / "Unable To Transmit" / "Internal Error" |
| buffer line 1 | the user id, at most 17 characters: padded to 16 digits, its two 8-digit decimal halves become the two longs of NV preference `'sofp','SP'` ("1200000034" gives 0000000C 00000022); both 0 is an error. The same two longs go to the INetLib user id |
| buffer line 2 | the e-mail address, NV preference `'skyw','EM'`; Wireless Details shows up to 127 characters |
| further lines | ignored |

Both line ends must lie within the buffer's first 512 bytes. Activate reads nothing else after the launch. It
deletes the `gafu` application afterwards; a downloaded database of another type stays installed. Our download
(`activation.py`, `download`) is one `gafu` code resource that returns the MAN in decimal as the user id and
`<user name>@<domain>` as the address. `tools/mobitex/elaine/activation-download.prc` is that application for
MAN 01B001, `palm01b001@mobitex.local`; the server builds one for each unit. To write one to a file:
`python3 activation.py prc MAN USER DOMAIN FILE`. Its 68000 code is in `_download_code`, instruction by instruction.
