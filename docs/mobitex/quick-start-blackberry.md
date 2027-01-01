# Quick start: a real BlackBerry 950/957 on our Mobitex base

From a built tree and a USRP B210 to a RIM BlackBerry handheld that registers, receives and sends
mail through our gateway. Each step points to the document with the details. The Palm VII quick
start is separate (`quick-start.md`); this one is for the RIM 950/957 (handheld software 2.x) and
its gateway, Bramble.

Transmit only with the operator's OK and a licence for the band.

Paths are relative to the top of the tree. Run each long-running program in its own terminal, from
the top of the tree unless a step says otherwise.

## 0. Prerequisites

The tree built as in the top `README` (Installation), with UHD found by configure
(`libuhd-dev uhd-host`), so that `src/mobitex/mobitex` and `src/recalibrate/recalibrate` exist.
Bramble is Python 3; encrypted mail needs `pycryptodome`, the browser gateway wants
`python3-readability` for web pages. The full list: `tools/mobitex/README.md`, "Prerequisites".

No HotSync cradle, TUN device or server key is needed: unlike the Palm, the BlackBerry does not
activate to a proxy and does not carry IP. Mail and the browser go through Bramble over a UDP
socket.

## 1. Once per PC

**The B210's crystal error**, measured against GSM-900 towers (antenna on RX2; let the B210 run
15 to 30 minutes first, a crystal drifts while it warms up):

```
src/recalibrate/recalibrate --sdr-uhd --band 900 --sdr-rx-gain 50 --sdr-rx-antenna RX2
```

It ends with `--sdr-ppm <value>`; that value is `PPM=` below. Details:
`docs/SDR-CLOCK-CALIBRATION.md`.

## 2. Frequency

The base sends on downlink channel 3981 = 939.7625 MHz and listens on uplink channel 861 =
900.7625 MHz (FBI 4, uplink = downlink − 39 MHz): `base-run.sh`'s default, `DL_CH=3981`. Another
channel: `DL_CH=<n>`, the uplink follows. A handheld that does not yet know the channel scans for
it; announcing neighbours with `--svp3-channel` helps it settle.

## 3. Start the gateway and the base

Two programs, each in its own terminal.

**Bramble**, the mail gateway. It listens on 127.0.0.1:4062 and keeps its mail under `./spool`.

```
cd tools/mobitex/bramble
python3 bramble.py
```

Settings are environment variables (`tools/mobitex/bramble/README.md`): `BRAMBLE_LISTEN`,
`BRAMBLE_SPOOL`, `BRAMBLE_MAN` (the gateway MAN the handheld writes to), `BRAMBLE_KEYS` (encrypted
mail, below), `BRAMBLE_WEB` (the browser). The base says hello to Bramble when it starts, so mail
can go to a handheld that has not sent anything yet.

**The base** on air, with its gateway pointed at Bramble:

```
OUT_DIR=~/mobitex-runs TXGAIN=45 RXGAIN=25 PPM=<measured> \
  tools/mobitex/sdr/base-run.sh --svp3-channel 3996,876 \
  --gateway-term 127.0.0.1:4062 --gateway-term-man <gateway MAN> --gateway-term-man <registration MAN>
```

- The base announces its uplink channel with `--upfreq`, which it needs to transmit. `base-run.sh`
  gives it as downlink − 3120 (861 for `DL_CH=3981`); an `--upfreq <channel>` of your own replaces
  it. Without the announcement the 957 we tried showed full signal but never transmitted.
- `--gateway-term <host:port>` passes the handheld's DATA MPAKs to Bramble and its mail back.
- `--gateway-term-man <MAN>` lists each MAN the base routes to Bramble: the gateway MAN and, so a
  new handheld can register, the registration MAN. Give `--gateway-term-man` once per MAN. Use the
  same gateway MAN as `BRAMBLE_MAN`.
- `TXGAIN`/`RXGAIN`: B210 gains in dB; `PPM`: the value from `recalibrate`.
- The base sends its SVP sweep on the network clock's grid and a free cycle (FRI) between sweeps,
  the cadence a real Mobitex network sends (`15-standard-conformance.md`, idle cadence). This keeps
  a battery-saving handheld in sync; nothing extra is needed for it.
- Everything beyond the one status line goes to `run-<date>-<time>/base.log` under `OUT_DIR`, with
  `uplink-iq.wav` (it grows while the base runs: delete old run folders).

**How to see it working.** `base.log` carries terminal colour codes; strip them:

```
tail -f ~/mobitex-runs/run-*/base.log | sed -u 's/\x1b\[[0-9;]*m//g' \
  | grep -E 'BORN|ROAM|ACTIVE|DATA MPAK|Gateway'
```

- `ROAM from MAN=<MAN>`: a handheld that was on another base registers here.
- `BORN from MAN=<MAN>`: a handheld never activated before registers; the base answers LIVE and a
  group list.
- `ACTIVE from MAN=<MAN>`: the handheld is present (also its answer to the base's SVP5 poll).
- `INACTIVE from MAN=<MAN>`: the handheld leaves the network.
- `DATA MPAK ... to MAN=<gateway>`: mail or a browser request on its way to Bramble.

Bramble logs every datagram, each mail in and out, and the service books it sends.

## 4. On the handheld

1. **Coverage.** With the radio on, the handheld should show the network and a signal. Out of
   coverage it may skip wake windows for up to five minutes before it tries again, so after a base
   restart give it a few minutes.
2. **Register.** A handheld with no gateway sends a registration request to the registration MAN;
   Bramble answers it with the gateway MAN as the default gateway. A handheld already set for a
   gateway MAN needs that MAN routed to Bramble (`--gateway-term-man`).
3. **Service book.** Before the first mail Bramble sends the handheld its e-mail service record
   (the gateway route). To get the records again after a change, choose Register Now on the handheld
   (Options → Network Settings) and accept a bold entry in Options → Service Book.
4. **Mail to the handheld:** drop a file in the inbox and it goes out once the base has said hello:

   ```
   spool/inbox/<MAN in hex>/<name>.txt
   ```

   with `From:`, `To:`, `Subject:` header lines, an empty line, then the body. When the handheld
   acknowledges it the file moves to `spool/delivered/<MAN>/`.
5. **Mail from the handheld:** a mail written on the handheld arrives as
   `spool/outbox/<MAN>/<time>-<id>.eml`. Replies and forwards get the original text back; the
   handheld can fetch a long body in parts ("More").

## 5. Encrypted mail (Enterprise Edition)

A handheld whose mail service uses a master key gets every mail Triple-DES encrypted both ways.
Put the key in a directory named by `BRAMBLE_KEYS`, one file per handheld:

```
BRAMBLE_KEYS=<dir>   # <dir>/<MAN in hex>.key: 32 hex digits (the master key),
                     # then optionally a space and the handheld's e-mail address
```

Such a handheld gets a mail service record of its own (`BRAMBLE_KEY_SERVICE`) carrying the key; its
mail waits until it has acknowledged that record, and is encrypted from then on. The record itself
is sent in clear, so whoever receives that downlink has the key: send it once, on a trusted
channel. Needs `pycryptodome`. Details: `tools/mobitex/bramble/README.md`, "Encrypted mail".

## 6. More services

- **Address lookup** (software 2.5): the handheld searches `spool/addressbook.txt`
  (`name;email;phone;fax;pager;pin;company`). Bramble sends the lookup service record with the mail
  record.
- **Web browser** (software 2.5): the handheld's browser reaches the web through Bramble, which
  turns pages into WML cards. `BRAMBLE_WEB=0` turns it off. Details: `blackberry.md`, "Web browser".
- **Other recipients** (phone, fax, pager, voice) and handheld-to-handheld mail (`IAP:`/`PIN:`):
  `tools/mobitex/bramble/README.md`, hook programs and `IAP:`.
- **Network time** is sent on registration with `--time-on-register 1`, but the 957 does not act on
  it (its clock is set on the unit); see `blackberry.md`, "Radio link to the base".

## 7. Without a radio

The whole path can be exercised without the B210: RIM's BlackBerry SDK simulator (957, under Wine)
exchanges whole MPAKs through a shared directory, bridged to Bramble's socket, and a recorded
uplink burst can be played into the base (`tools/mobitex/bridge`). See
`tools/mobitex/bramble/README.md`, "Tested".

## 8. Stopping

Ctrl-C in each terminal, or `kill <PID>`. Stop the base, and so the transmitter, as soon as you are
done.

## 9. Troubleshooting

| what you see | where to look |
|---|---|
| The handheld finds no coverage, or no frames from it in `base.log` | the base's frequency (`PPM`, the channel); give it a few minutes after a restart (step 4.1) |
| The home screen has no Radio icon and the radio is off after every restart | the handheld was once erased after too many wrong passwords: `blackberry-radio-repair.md` |
| Mail to the handheld does not arrive | the inbox path (`spool/inbox/<MAN in hex>/`), that the base said hello to Bramble, that the gateway MAN is routed (`--gateway-term-man`) |
| A new service book does not take | open the bold entry on the handheld (Options → Service Book) and choose Accept; if there is none, Register Now (Options → Network Settings) |
| Encrypted mail does not arrive | the key file (`<MAN in hex>.key`), that the handheld acknowledged the keyed mail record, `pycryptodome` installed |
| The handheld replies through the wrong (plain) mail record | the keyed record is not accepted yet: open the bold entry in the handheld's service book (View Entry) and choose Accept (`provisioning-blackberry.md`) |
