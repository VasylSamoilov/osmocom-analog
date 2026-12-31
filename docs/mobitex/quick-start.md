# Quick start: a real Palm VII on our Mobitex base

From a built tree and a USRP B210 to an activated Palm doing web clipping, mail and IP tests. Each step points to the
document with the details. On air this has been done with a real Palm VII (Palm OS 3.2,
`real-palm-run-2026-12-19.md`) and a real Palm i705 (Palm OS 4.1, section 4a); the Palm VIIx has so far run only in
the patched emulator. The steps are the same for a real VIIx, but that is not tested.

Transmit only with the operator's OK and a licence for the band.

Paths are relative to the top of the tree. Run each long-running program in its own terminal, from the top of the
tree unless a step says otherwise.

## 0. Prerequisites

The tree built as in the top `README` (Installation), with UHD found by configure (`libuhd-dev uhd-host`), so that
`src/mobitex/mobitex` and `src/recalibrate/recalibrate` exist. Elaine needs Python 3, Pillow and PyCryptodome;
web pages also want `python3-readability`; MbxTest needs prc-tools-remix and pilrc, `mbxremote.py` needs
`python3-serial`. The full list: `tools/mobitex/README.md`, "Prerequisites". For the Palm: a HotSync cradle or
serial cable and a USB-serial adapter (`/dev/ttyUSB0`, your user in `dialout`), and pilot-link for `pilot-xfer`
(build notes in `real-palm-dlp-tools.md`).

## 1. Once per PC

**The server key.** The Palm encrypts activation and https to it; Elaine holds the private part.

```
python3 tools/mobitex/elaine/palmsec.py genkey ~/osmocom-key.json     # private: mode 600, keep it out of the repo
```

For a first test, `tools/mobitex/elaine/sample-key.json` (version 100) can be used in place of your own key. Its
private part is public in the repository: test only. Details: `server-key.md` §6.

**The TUN device `mbx0`** for the Palm's IP (TCP, UDP, ping to the host). It does not survive a reboot: once per
boot (`ip-routing.md`, "Setting up"):

```
sudo ip tuntap add dev mbx0 mode tun user $USER
sudo ip addr add 10.255.255.254 peer 10.0.0.0/8 dev mbx0
sudo ip addr add 172.31.255.254/32 dev mbx0
sudo ip link set mbx0 mtu 512 up
```

**The B210's crystal error**, measured against GSM-900 towers (antenna on RX2; let the B210 run 15 to 30 minutes
first, a crystal drifts while it warms up):

```
src/recalibrate/recalibrate --sdr-uhd --band 900 --sdr-rx-gain 50 --sdr-rx-antenna RX2
```

It ends with `To apply this correction:` and `--sdr-ppm <value>`; that value is `PPM=` below. Ours was about
+4.4 ppm (positive means a slow crystal). `recalibrate` also writes the result to the device's calibration store,
but `base-run.sh` always passes `--sdr-ppm` (0 when `PPM` is not set), which overrides the store: give `PPM`
every time. Details: `docs/SDR-CLOCK-CALIBRATION.md`, `palm-vii-frequency.md` §2.

## 2. Once per Palm

### Batteries and power

The Palm VII runs on two AAA cells and charges its internal rechargeable transmitter pack from them itself; the
transmitter runs from that pack. The Palm's own readings call it NiCd. Possibly four 1/3 AAA cells in series
(4.8 V nominal), not confirmed. Normal ranges from the Palm's help text: pack 5.0 to 6.0 V, AAA 2.0 to 3.0 V. The
readings are taken as millivolts (inferred), and the AAA reading saturates at about 3.04 V. Thresholds that matter
(`palm-vii-charging.md` §1, §5, §7):

| reading | what happens |
|---|---|
| AAA below 1.95 V | the radio is refused |
| AAA below 2.2 V when a charge starts | the charge is entered suspended |
| AAA at or above 2.6 V | a suspended charge resumes (only when the unit is touched, §5) |
| pack at rest below 4.32 V | no transmission, a charge starts at once |
| pack outside 3.5 to 6.9 V while charging | the charge ends in a fault |

While a charge runs or is suspended, the radio does not power up at all. Diagnostics → Details shows the charge
state and both voltages; so do `palm-ident.py battery` (over HotSync) and MbxTest's `STATUS`.

These units are more than 20 years old. In the user's experience the internal rechargeable transmitter pack is dead
in nearly every unit by now: expect it to be. Weak AAA cells or a worn pack are the usual cause of a refused radio or
of no transmissions. What to do:

- Fit fresh AAA cells first (`palm-vii-charging.md` §10 advises them: cells that read 3.04 V at rest fell below
  1.75 V under the charger).
- Replace the internal pack, or power its position from a DC supply: about 5.2 V worked on our bench (user-reported;
  it lies in the 5.0-6.0 V range above). The wiring is not documented here.
- Our Palm VII's pack showed the signs of wear: a charge ended in a fault after 180 s, the pack rising
  5899 → 6922 mV, above the 6900 limit (`palm-vii-charging.md` §10).

For the Palm VIIx the documents say only: charged AAA cells and a charged transmitter battery (Diagnostics → Details
→ Transmitter Charge; `activation-workflow.md` §3). Its thresholds are not documented.

### Key and identity over HotSync

Each command waits for the HotSync button. Ctrl-C ends the HotSync properly; do not pull the Palm from the cradle
while a command runs. If the tool says that the Palm did not confirm the end, cancel the HotSync on the Palm.
Details: `activation-workflow.md` §5, `server-key.md` §7.

```
pilot-xfer -p /dev/ttyUSB0 -b palm-backup/                                        # back up first
python3 tools/mobitex/palm-dlp/palm-ident.py -p /dev/ttyUSB0 info                 # ROM, identity, key, batteries
python3 tools/mobitex/palm-dlp/palm-ident.py -p /dev/ttyUSB0 set-key ~/osmocom-key.json
python3 tools/mobitex/palm-dlp/palm-ident.py -p /dev/ttyUSB0 read-key             # Key2 record, key version 100
```

- `info` shows `temporary MAN: not activated` for a unit ready for Activate. A unit activated before (MAN 0x30 or
  more and a user name) needs `palm-ident.py deactivate` and a soft reset first.
- `set-key` also deletes "Local Security Database", the Palm's cache of the key it used last, and sets the Palm's
  clock and time zone to this computer's. `clock` shows them, `set-clock` sets them alone. Set the clock of a Palm
  that lost power: with a wrong date its alarms and pushed mail can stall.
- Leave the proxy address at the default, 10.1.134.165 (Prefs → Wireless → Proxy → Default): our network answers
  on it.
- `pilot-xfer` is pilot-link's; if you built it as in `real-palm-dlp-tools.md`, it is `pl/bin/pilot-xfer` there.

### Frequency

The base sends on downlink channel 3981 = 939.7625 MHz and listens on uplink channel 861 = 900.7625 MHz (FBI 4,
uplink = downlink − 39 MHz): `base-run.sh`'s default, `DL_CH=3981`. The Palm VII accepts downlink channels 3601 to
3990 (935.0125 to 939.875 MHz). Which channels it scans in what order, and how it finds 3981, is not checked here.
Another channel: `DL_CH=<3601..3990>`, the uplink follows. Details: `palm-vii-frequency.md` §1.

## 3. Start the network

Three programs, each in its own terminal.

**Elaine**, the proxy: web clipping, mail, https and activation. It listens on 127.0.0.1:4061.

```
cd tools/mobitex/elaine
ELAINE_KEYS=~/osmocom-key.json ELAINE_BASE_FIFO=~/mobitex-text.fifo python3 elaine.py
```

`ELAINE_BASE_FIFO` is for a Palm i705 only: new mail notices go to the base through this FIFO (its `--fifo` below).

Elaine fetches pages it does not have from the Internet and has a Web section in its test index; set
`ELAINE_WEB=0` for Elaine's own pages only (`web-clipping-pages.md`, "Pages from the web"). At start it logs
`elaine: https key version 100 from ...`; it logs to the terminal. Mail spool and accounts: `tools/mobitex/elaine/spool/`.

**The echo server** for MbxTest's TCP and UDP tests: echoes on port 7007 on all addresses; MbxTest's Host and Port
default to 172.31.255.254 and 7007 (`tools/mobitex/palm-test/README.md`).

```
python3 tools/mobitex/palm-test/echo-server.py
```

**The base** on air:

```
OUT_DIR=~/mobitex-runs TXGAIN=45 RXGAIN=25 PPM=<measured> \
  tools/mobitex/sdr/base-run.sh --gateway 127.0.0.1:4061 --gateway-tun mbx0 \
  --fifo ~/mobitex-text.fifo
```

- `TXGAIN=45 RXGAIN=25`: B210 gains in dB, the values we use with the Palm next to the antenna (the script's
  defaults are 40 and 40).
- `PPM`: the value from `recalibrate`. It is a starting point: the Palm corrects its own frequency against the base.
  To set it for a given Palm, read the `RX burst offset` lines and aim at about −1.1 kHz (`palm-vii-frequency.md`
  §5.1).
- `--gateway` passes the Palm's CTP and activation traffic to Elaine, `--gateway-tun` its other IP to `mbx0`. More
  options of `mobitex` can be added at the end.
- The terminal shows one line (`DL 3981 UL 861 TX 45dB RX 25dB ppm ... -> <dir>`). Everything else goes to
  `run-<date>-<time>/base.log` under `OUT_DIR` (default: the current directory). The same folder gets
  `uplink-iq.wav`, the uplink IQ recording, which grows for as long as the base runs: delete old run folders.

**How to see it working.** `base.log` carries terminal colour codes; strip them to read it:

```
tail -f ~/mobitex-runs/run-*/base.log | sed -u 's/\x1b\[[0-9;]*m//g' | grep -E 'RX Frame|RX burst offset|ACTIVE from|Gateway:'
```

- `RX Frame: ABD ...`, `RX Frame: MRM ...`: frames from the Palm (access request, data); `FEC=0` when clean.
- `RX burst offset <Hz>, MAN=<MAN>`: the Palm's frequency against the base, once per frame.
- `ACTIVE from MAN=<MAN> -- mobile is present.`: the Palm is on the network.
- `Gateway: HPDATA of <n> bytes from MAN=<MAN> to MAN=000015 (HPID 127) to the server.`: an activation request.
- `Gateway: IP protocol <n>, <n> bytes from MAN=<MAN> to <address>, to the host.`: IP to `mbx0`.

Elaine logs every request (pages, mail, https, activation: device, user names, grant); the echo server logs every
TCP connection and datagram with the Palm's address (10.<its MAN>).

## 4. On the Palm

1. Raise the antenna. Diagnostics → Details should show the signal and Base Station "1 1" (the base runs base 1,
   area 1).
2. **Activate** (Launcher → Activate) and go through its screens: `activation-workflow.md` §7 (screenshots from the
   emulated VIIx). Contact and billing entries are not checked; the card number must look like one, e.g.
   4111 1111 1111 1111. After **Finish**, Diagnostics → Details says *Service Activated Yes* with the new MAN (the
   first one Elaine grants is 0x01B001).
3. **Web clipping:** open any built-in application's page (e.g. ABCNEWS → Science). It shows a demo page, "Demo, not
   from ABCNEWS.com"; tap **Test pages** at its end for the test index, "Mobitex tests". It has the test pages, the
   sample applications, "secure page (https)" (shows "Secure test" with our key), "files for the Palm" (i705 only),
   "Original clippings" (a demo page for every link of the built-in applications) and, unless `ELAINE_WEB=0`, the Web
   section at its end (links, Open URL, Wikipedia search). With `ELAINE_EMULATE_PALM_CLIPS=0` there are no demo pages
   and ABCNEWS opens the test index at once. Details: `web-clipping-pages.md`, `web-clipping-and-mail.md`.
4. **Mail:** send one to the Palm by its user name or MAN, then iMessenger → Check & Send:

   ```
   python3 tools/mobitex/elaine/mbxmail.py send 01B001 -s "Lunch" "At one?"
   python3 tools/mobitex/elaine/mbxmail.py status
   ```

   `status` shows the Palms and what became of their mails. From the Palm mail goes to the users of our network;
   for Internet addresses set up a mail account (`web-clipping-and-mail.md`, "Internet mail"), else such a mail stays
   in the Outbox with an error. A copy of each sent mail is in
   `tools/mobitex/elaine/spool/sent/`. Test mails: `mkmail.py -m 01B001 <case>` (without arguments: lists them).
   Details: `web-clipping-and-mail.md`.
5. **MbxTest** (TCP, UDP, ping, CTP, web, mail): build it (`cd tools/mobitex/palm-test && make`, toolchain in its
   README §1), install it over HotSync, then tap its icon and **All** (a few minutes; `8 of 8 passed`):

   ```
   pilot-xfer -p /dev/ttyUSB0 -i tools/mobitex/palm-test/MbxTest.prc
   ```

   With the Palm in its cradle it can also be driven from the PC: `python3 tools/mobitex/palm-test/mbxremote.py run
   all -l all.log` (`tools/mobitex/palm-test/README.md` §5).

## 4a. Palm i705

It connects over USB: `palm-ident.py -p usb`, then the HotSync button on the cradle.

1. `palm-ident.py -p usb read` shows the activation key, five digits. Then `set-key ~/osmocom-key.json` (it also
   sets the clock and time zone). A unit activated before: `deactivate`.
2. Soft-reset the Palm.
3. Activate on the Palm, with that key. It gets a MAN, downloads a small application from Elaine with its user id,
   address and mail settings, and offers **Run MultiMail**: tap it, MultiMail takes the settings over.
   The activation also sets the radio to Always On.
4. Mail: a new mail (`mbxmail.py send`) is announced to the Palm, which fetches it by itself about 45 s later; Get
   Mail in MultiMail fetches what waits.
5. Files: put programs (`.prc`, `.pdb`, `.pqa`), memos (`.txt`), addresses (`.vcf`) or dates (`.vcs`) into
   `tools/mobitex/elaine/files/` and open "files for the Palm" in the test index.
6. A second, encrypted mail account for your own mailbox (MultiMail's "Business"): `palm-ident.py -p usb business set
   ADDRESS` in the cradle, then `desklink.py` on the PC. Steps: `web-clipping-and-mail.md`, "Palm i705: the Business
   account". Its HotSync part has not run with a real i705 yet.

After a loss of power: `set-clock`, the radio Always On again (Preferences, Wireless), and the mail settings again from
`http://setup.mobitex/`. "Download Error" in
Activate: `del-download`. Details: `activation-workflow.md` §2 and §10, `web-clipping-and-mail.md`.

## 5. Stopping

Ctrl-C in each terminal, or `kill <PID>` (the base's PID: `pgrep -x mobitex`). Stop the base, and so the
transmitter, as soon as the tests are done. Delete `mbx0` if you like: `sudo ip link del mbx0`.

## 6. Troubleshooting

| what you see | where to look |
|---|---|
| The Palm finds no coverage, or no `RX Frame` lines from it | the base's frequency: `PPM` and the channel, `palm-vii-frequency.md` §5; the batteries (section 2): a refused radio sends nothing |
| Activation: Transaction Timed Out, or Elaine logs `not answered: ...` | the key: Elaine started with `ELAINE_KEYS`, the Palm holds the same key (`read-key`): `server-key.md` §13, `activation-workflow.md` §8 |
| The radio does not power up, MbxTest says `radio unavailable: charging` | a transmitter charge runs or is suspended; wait, or see section 2: `palm-vii-charging.md` §7, §8 |
| "Page not found. (404)" | a missing page on a host Elaine serves (`test.mobitex`, `pages/<host>/`). The built-in applications' hosts get demo pages, any other host is fetched from the web, or gets the test index with `ELAINE_WEB=0`: `web-clipping-and-mail.md`, "Missing pages" |
| i705: new mail comes only with Get Mail | the Palm's date and time (`palm-ident.py -p usb clock`), the radio Always On, `ELAINE_BASE_FIFO` and `--fifo` on the same path: `web-clipping-and-mail.md`, "Palm i705: new mail notices" |
| www.google.com or www.amazon.com shows a demo page | they are hosts of built-in applications: `ELAINE_EMULATE_PALM_CLIPS=0` turns the demo pages off |
| Palm VIIx: *Exg 1502* at a file | its ROM refuses files over the radio, no setting helps: `13-errors.md` §1.4 |
| UDP fails to a 10.x.y.z host | expected: use 172.31.255.254 (`ip-routing.md`) |
| You want to try it without a radio | the emulator path: `tools/mobitex/README.md`, the end-to-end check under "Prerequisites"; activation on the emulator: `activation-workflow.md` §9 |
