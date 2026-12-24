# Headless apps, operations outside (proposal)

Status: proposal, 2026-11-22. Step 1 (`--headless`) is done. Decided
2026-12-03: headless becomes the default, and operations move into a
standalone console app that works through the control API (see "Decided").

## Three domains

Each app (nmt, amps, pocsag, ...) mixes three things today:

| domain | what | where it lives now | configured by |
|---|---|---|---|
| radio | SDR or sound card, frequencies, rates, gains, ppm, rpitx | `libsdr`, `libsound`, `sender.c` | `--sdr-*`, `-a`, `-s`, ... |
| protocol | the network: channels, channel types, traffic area, timers, the state machines | each app (`src/nmt`, `src/amps`, ...) | the app's own options |
| operations | everything a person does with a running network: calls, pages, watching, testing | `libmobile/console.c`, the main loop in `libmobile/main_mobile.c`, `libdisplay` | partly options, partly keys pressed at run time |

Radio and protocol are already set on the command line or in
`~/.osmocom/analog/<app>.conf`, once, at start. Operations is the part that
does not fit: it is interactive, needs a terminal, has its own libraries
(ALSA call device, resampler, jitter buffer, test music, echo analysis), and
it is one fixed operator panel inside every app.

## What operations is made of

| part | today | needs a terminal | can go outside through |
|---|---|---|---|
| call phone: dial a mobile, answer, headset audio | `console.c`, `-c hw:..` | yes (keys) | Osmo-CC (exists) |
| paging input: send a page | console dialling, `--fifo`/`--fifo-file`, caller ID text in an Osmo-CC setup | no | Osmo-CC or the fifo (exists) |
| test peer: echo test `-e`, echo analysis, test tone to the mobile | `console.c`, refused with `-o` | no | missing |
| status: call states, who registered (`console_inscription`), measurements | `libdisplay` keys `c`, `m`; the console line | yes | missing |
| internal tools: wave, IQ and spectrum views (`w`, `q`, `s`), info and scheduler dumps (`i`, `z`), bias calibration (`b`) | main loop hot keys | yes | missing |
| terminal handling: raw mode, banner, scroll window for the log | main loop | yes | goes away when headless |

The protocols touch operations at one point only: `console_inscription()`
(nmt, amps, cnetz, r2000, mpt1327, fuvst) tells the console which phone
registered, so a call to it can be dialled. Everything else already goes
through Osmo-CC: the console is just the built-in peer of the app's Osmo-CC
endpoint (`console_msg` given to `osmo_cc_new` in `call.c`). With `-o` that
peer is replaced by the socket.

## What it costs

Not CPU; the cost is use and upkeep:

- it needs the terminal: under `timeout`, a service or a script without
  `--foreground` the app is stopped (SIGTTOU) and never sends;
- the operator panel is the same for paging and for telephone networks,
  where dialling and headset make no sense for a pager;
- echo test, echo analysis and test tone are tied to the console, so they
  are lost as soon as the app is run with `-o` (loopback `-l` is on the
  radio side, in `sender.c`, and stays);
- the panel's code and libraries are in every app.

## Upstream already has a standalone call phone

`osmo-cc-alsa-endpoint` (gitea.osmocom.org/cc/osmo-cc-alsa-endpoint): headset
on ALSA (`-a`, optional), number on the command line and `d` to dial, caller
ID (`-I`), auto alerting / answer, early audio, loopback, Osmo-CC socket.
That is the call phone part of our console, as a program of its own.

Tried on the x86 mock (2026-11-22): it builds against libosmo-cc 3.2.0, and
without any sound device it sent a page to a headless POCSAG, the caller ID
as the text:

```sh
pocsag -k 466.230 ... --network --headless -o -y alpha   # -o: pagers open no socket without it
osmo-cc-alsa-endpoint -I 'HELLO FROM EP' --cc 'local 127.0.0.1:4201' \
        --cc 'remote 127.0.0.1:4200' 1234567          # then press d
# decoded: POCSAG1200: Address: 1234567  Function: 0  Alpha: HELLO FROM EP
```

Not there against our console (from reading its code, not tried): the number
length check per network, the registered phone's number to dial back, test
music towards the mobile.

## Steps

1. **`--headless`** (done, 88a679c). No keyboard, banner, displays, terminal
   left as it is; implies `-o` (or works with `-x`). Tested on the x86 mock in
   a pseudo terminal: plain `timeout` stops the normal app (state T, nothing
   sent), the headless one runs, sends a page from `--fifo-file` (decoded)
   and stops cleanly. Not for IQ-file batch runs: those are already without
   terminal, and `-o` turns batch timing off.
   Pagers (pocsag, flex, golay) have no calls: there `--headless` does not
   imply `-o`. They keep the internal call control without its terminal
   line and open no socket; `-o` still offers it (paging by a call from a
   PBX). Headless stays real time on IQ files, as before.
2. **Test peer outside.** Echo, echo analysis, loopback and the test music
   (`testton.c`; silence or a speech file as test switches) as an Osmo-CC
   endpoint of their own (a small program, or a mode of the call phone), so a
   headless app can be tested the same way as with a real call. The
   alternative is keeping them inside the app (`call.c`) as an answer mode.
   This is for the cellular networks only: pagers have no call and no audio
   peer, their test functions stay inside the app as a special mode.
3. **Call phone outside**, as part of the standalone console (step 5): calls
   over Osmo-CC, everything else over the control API. Whether it reuses
   `osmo-cc-alsa-endpoint` is open. After that the built-in console can be
   left out of builds.
4. **Status and control interface.** A local socket (lines of JSON, one
   event or command per line): channels and their state, registrations
   (what `console_inscription` reports), call states, measurements; commands
   for the internal tools (info dump, scheduler dump, bias calibration). This
   is what a TUI, web page or GUI would use; the IQ/spectrum/wave views would
   stay terminal-only or get raw data later. The socket is there with the
   SDR on it, the client is `osmo-ctl` (docs/CONTROL.md); channels, calls and
   registrations are open.
5. **The console, a standalone app.** It uses only the control API (the
   status/control socket of step 4, settings / status / actions as every
   component defines them), no private hooks into the apps; one console can
   serve several apps (NMT and POCSAG on one Pi). Designed anew, not today's
   built-in panel moved out: a design proposal comes first.

## Real-time priority (headless servers too)

A headless app often shares its machine with other work. Every app that talks to a live radio checks its priority at the start and logs one line: what it got, and if that is less than real-time, how to allow it. The way to allow it is the group `usrp` (`sudo groupadd usrp; sudo usermod -aG usrp $USER`, then log in again), or `sudo setcap cap_sys_nice+ep <program>` after each build.

The TX feed must not be delayed; decoding may lag, because it buffers. On 2026-11-28 a main-loop stall of 82 ms under build load underran the TX, and a pager missed a group call. The reasons, the measurements and the thread map are in `docs/SDR-BACKEND.md`, "Real-time priority".

## Exit codes (ERMES)

A supervisor (systemd, a script) can tell from the exit code why `ermes` ended; `--help` lists the
same. `flexpager`, `golay` and `pocsag` also end with 2 when the start failed.

| Code | Meaning |
|---|---|
| 0 | A normal end: quit, the end of a `--fifo-file`, or after `-h` or a list (`-k list`, `--charset list`). |
| 1 | A bad option, or options that can't work together (e.g. `--network-version` with an `--ssi` test mode, two channels on one frequency, no `-k`): nothing was started. |
| 2 | The start failed: the FIFO, a channel, the audio or the SDR could not be opened or started (the log says why). |
| 3 | The SDR's transmit path broke while running: stopped, the device left as it is for investigation (`docs/SDR-BACKEND.md`). |

## Decided

- Status interface (2026-12-01): its own socket, never over Osmo-CC.
  Osmo-CC carries calls only; the panel's data is not calls.
- Headless is the default (2026-12-03). The built-in console stays only
  until the standalone console replaces it.
- The console is a standalone app working through the control API, with a
  new design (2026-12-03).
- Pagers keep their test functions inside the app as a special mode
  (2026-12-03).

## Open decisions

- Test peer for the cellular networks: own program, or an answer mode
  inside the app (step 2)?
- Call phone: reuse `osmo-cc-alsa-endpoint` (upstream) inside the console,
  or our own code?
- Several apps on one machine: with default ports the apps pair with each
  other. Tried: two headless POCSAG apps took 4200 and 4201 and attached to
  each other as peers, so NMT next to POCSAG would hand its calls to the
  pager. Each app needs its own ports (`--cc "local ..." --cc "remote ..."`)
  pointing at its operations peer; the front end needs the list.
- Without a peer, `-o` logs `OsmoCC-Socket failed` every two seconds or so
  (7 times in 14 s). Pagers no longer open the socket when headless (no
  `-o`), so a pager with only `--fifo` input logs nothing of it.

## Keeping upstream merges easy

Every step adds a switch or a new file; `console.c` and the main loop stay
in place until the outside parts can replace them. Upstream has not changed
`console.c` or `main_mobile.c` since 2025-12-06.
