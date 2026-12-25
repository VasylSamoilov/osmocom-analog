# osmoradio - FM Radio Receiver/Transmitter

osmoradio is an SDR-based FM broadcast radio application supporting stereo, RDS decoding, and integration with XDR-GTK.

## Quick Start

### Basic FM Reception (Mono)
```bash
osmoradio -f 103600000 --rx -M fm --sdr-soapy --sdr-rx-gain 30
```

### Stereo FM with RDS
```bash
osmoradio -f 103600000 --rx -M fm --rds --stereo --sdr-soapy --sdr-rx-gain 30 -a plughw:0,0
```

### High-Quality Reception with UHD (USRP)
```bash
osmoradio -f 103600000 --rx -M fm --rds --stereo --channelizer \
  --sdr-uhd --sdr-rx-gain 35 --sdr-rx-antenna RX2 \
  --samplerate 2000000 -a plughw:0,0
```

### With XDR-GTK Remote Control
```bash
osmoradio -f 103600000 --rx -M fm --rds --stereo --channelizer \
  --sdr-uhd --sdr-rx-gain 35 --sdr-rx-antenna RX2 \
  --xdr-gtk-server 0.0.0.0:7373 --xdr-gtk-password mypassword \
  --samplerate 2000000 -a plughw:0,0
```

## Audio Output Setup

### Using ALSA Loopback for Stereo

The ALSA loopback device defaults to mono. For stereo FM reception, configure it properly:

1. Stop PipeWire/PulseAudio:
```bash
systemctl --user stop pipewire pipewire-pulse wireplumber
```

2. Reload loopback module with stereo support:
```bash
sudo modprobe -r snd-aloop
sudo modprobe snd-aloop pcm_substreams=2 enable=1,1 index=2
```

3. Restart audio services:
```bash
systemctl --user start pipewire pipewire-pulse wireplumber
```

4. Use the loopback device:
```bash
osmoradio -f 103600000 --rx -M fm --stereo -a hw:Loopback,0,0 ...
```

### Permanent Loopback Configuration

Create `/etc/modprobe.d/snd-aloop.conf`:
```
options snd-aloop pcm_substreams=2 enable=1,1
```

Then reboot or reload the module.

### Alternative: Use plughw

If you can't reconfigure the loopback, use `plughw:` prefix for automatic format conversion:
```bash
osmoradio -f 103600000 --rx -M fm --stereo -a plughw:Loopback,0,0 ...
```

### Recording to WAV File

For testing or recording:
```bash
osmoradio -f 103600000 --rx -M fm --stereo --rds -W /tmp/recording.wav ...
```

## Transmitting: keying, batches, files, schedules

The transmitter is off until there is something to send. Then it sends a
batch: the carrier on, the audio, the tail (CTCSS reverse burst or DCS
turn-off code, if one is sent) and the carrier off. Time is counted in samples
sent, so a run into an IQ file gives the same batches at any speed.

- **Live keying:** rigctl `T 1` sends the audio source (`-r`, `-a`, the test
  tone or signal) for one batch from that moment. Another `T 1` before the
  batch closes moves its end to that moment plus one batch again. `T 0` ends
  it now (tail, carrier off). The batch length is the time-out.
- **A file once:** `--tx-play <file>` or rigctl `\tx_play <file>`. It must be
  at the transmitter's audio rate (`-r`'s; 48000 Hz with `-a`). Queued files
  share a batch while they fit. One that doesn't fit waits for the next batch.
  A file longer than a whole batch is cut at the batch end (`long=trim`), or
  the batch lasts as long as the file (`long=extend`).
- **A schedule:** `--tx-schedule <when>,<seconds>[,<file>]` or rigctl
  `\tx_schedule <when> <seconds> [<file>]`. `<when>` is one of:
  - `+<seconds>` (from now);
  - `HH:MM[:SS]` (the next one, local time);
  - `YYYY-MM-DDTHH:MM[:SS]`;
  - `@<unix seconds>`.
- **All the time (the old behaviour):** `--tx-always`. Live:
  `\set_tx always on`; `T 0` turns it off.

Settings (`--tx-control name=value,...`, live: `\set_tx <name> <value>`,
`\get_tx [<name>]`):

| Setting | Default | Meaning |
|---|---|---|
| `always` | off | the carrier on all the time with the live audio |
| `batch` | 10 s | a batch's length (1 to 3600 s) |
| `gap` | 0 s | the pause between batches (0: back to back) |
| `long` | trim | a file longer than a batch: `trim` or `extend` |

Other rigctl commands:

| Command | What it does |
|---|---|
| `t` | 1 while the carrier is on |
| `\tx_status` | one line: state, keyed, since, what plays, time left, queued, counters |
| `\tx_clear` | empties the queue |
| `\tx_reset` | carrier off now, no tail, queue emptied |
| `\tx_reset_counters` | sets the counters to zero |

Example: a 4 s message every time `T 1` comes, CTCSS 88.5 Hz, the audio from
a sound card:

```bash
osmoradio -f 446006250 -M fm -D 2500 -B 3000 -a hw:1,0 --ctcss 88.5 \
  --tx-control batch=4 --rigctl-server 127.0.0.1:4532 ...
```

## Received messages (FM, CTCSS / DCS squelch)

`--rx-record on[,dir=...,keep=...,min=...,max=...]` saves each received
message, from the squelch opening to its closing, as two files: a WAV and a
JSON file. The JSON holds:

- the start and end time (UTC) and the duration;
- the frequency, modulation, deviation and squelch;
- the CTCSS tone heard and its error, or the DCS code;
- its deviation;
- the CNR, when it is measured.

Files are named `<time>-<number>.wav` / `.json` (the time in seconds since
1970, to the ms, e.g. `1796139012.345-000001.wav`), and only complete
messages appear. Defaults:

| Setting | Default | Meaning |
|---|---|---|
| `dir` | `~/.local/share/osmocom/messages` | where the files go |
| `keep` | 100 | the newest kept, older ones deleted |
| `min` | 0 s | a shorter message is deleted |
| `max` | 600 s | a longer one goes on in a new part |

In an IQ file read fast, times are the file's (its start time plus samples).
It needs `--ctcss`, `--dcs` or `--rx-subaudible`. A carrier squelch is planned.

Live control over rigctl:

- `U RECORD 1|0` turns recording on or off; `u RECORD` reads it.
- `\set_rx_record <name> <value>` and `\get_rx_record` change and read the
  settings.
- `\rx_record_status` gives the current state.

## Noise squelch (FM, mono)

`--squelch <SINAD dB> | off`, or `--rx-squelch mode=noise,open=<dB>,close=<dB>`.
Live over rigctl: `\set_squelch <name> <value>` and `\get_squelch` (which also
returns the SINAD now and whether it is open). Off by default.

It works like a two-way receiver's squelch:
- The discriminator's noise falls as a carrier comes up. The squelch measures
  it in a band between the transmitters' audio edge (`-B` + 800 Hz) and the flat
  part of the channel filter (3.8–4.95 kHz for 2.5 kHz deviation, 3 kHz audio).
- With FM's noise shape and the receiver's de-emphasis, that gives the SINAD of
  the received audio for the standard test modulation. So the thresholds are in
  the standard's own unit. TIA-603-E 3.1.13: threshold below 8 dB, preset below
  12 dB, tight above 15 dB.
- No input (I/Q of zeros) counts as closed.
- With CTCSS/DCS set, their gate decides alone, so they still open below 8 / 10
  dB SINAD (TIA-603-E 3.4.1). When the carrier goes, their decoder starts anew.
- `--rx-record` cuts messages by the squelch when no tone is set.

Measured (IQ files, NFM 2.5 kHz / 3 kHz):

| Check | Result |
|---|---|
| SINAD estimate against SINAD measured on the output | within 0.5 dB from 33 down to 11 dB, with or without 50 µs emphasis; below that (FM threshold) it reads high |
| Attack, signal 12 dB above reference sensitivity | 49–69 ms (limit 150) |
| Closing | 89–109 ms (limit 250) |
| Noise alone, 30 min, open at 10 or 6 dB | no openings. Noise alone reads up to 6.4 dB, so keep the threshold at 8 dB or above |
| Near the threshold, 10 s | no chatter |
| Squelch blocking (tight, 300–3000 Hz at rated deviation) | no drop (limit 10 dB) |
| CTCSS opening with the squelch on | unchanged (0.19–0.21 s) |

## Carrier squelch (AM)

`--squelch <dB>` also sets the AM carrier squelch on AM (DSB) stations; there
the number is the carrier-to-noise in the channel. `--rx-am-squelch
mode=carrier,open=<dB>,close=<dB>` sets it by settings. Off by default.

- The carrier is the channel's I/Q low-passed to 100 Hz. The noise is taken
  from the quietest of up to four 1 kHz bands just outside the audio band,
  averaged over 200 ms.
- It opens after 30 ms above the threshold. It closes after 60 ms below the
  closing threshold (a fade), or at once when the carrier falls 20 dB below its
  level (a transmitter unkeying). The envelope demodulator divides by the
  carrier, so without that it would blow the noise up to full scale.
- No input (I/Q of zeros) counts as closed.
- AM output is muted for its first 50 ms while the carrier estimate settles.

Measured:

| Check | Result |
|---|---|
| Synthetic estimate against known carrier-to-noise | within 0.9 dB from 30 to 0 dB |
| Attack | 35 ms |
| Closing at a carrier drop | 15 ms |
| Closing in a 30 dB/s fade | 540 ms |
| Real airband recording (sigidwiki AM IQ, 64 kS/s, 8-bit) | carrier-to-noise 40–45 dB; its 2.5 s carrier gap silent (full scale before); clipped samples 0 (868 before); the start no longer full scale |

## Received level

Levels in dBFS count from a carrier that fills the IQ samples (amplitude 1.0):
it reads 0 dBFS. The receiver measures a station in two ways:

- **In its spectrum** (broadcast FM, the station's IQ rate 240 kS/s): the
  power inside ±20 kHz around the station. White noise reads its power in
  these 40 kHz: noise of −40 dBFS over 480 kS/s reads −50.8 dBFS. The noise
  floor is the lowest such 40 kHz beside the station (steps of 100 kHz), so
  it may lie on the slope of the station's channel filter.
- **Over its whole band** (the IQ samples after the channel filter).

| Where | What it shows |
|---|---|
| rigctl `l STRENGTH` | dBFS: the power in the spectrum's 40 kHz; in AM (IQ rate 15 kS/s, no spectrum) the power of the whole band |
| rigctl `\get_dcd` | 1 while `l STRENGTH` is above `L SQL` (dBFS, −150 at the start) |
| control socket `sdr/rx/ch<n>/receiver` | `level`: the power of the whole band (dBFS); `snr`: the station above the noise floor (dB) |
| XDR-GTK signal (`S`) | FM: an estimate in dBf from the whole band's power and the carrier to noise ratio, not from the spectrum |
| XDR-GTK scan (`U`) | per point: the power in 40 kHz above the lowest point within ±1 MHz (dB) |

## Audio levels

`--audio-level auto | two-way | full-scale` (default auto).

**Two-way** is the default for walkie-talkie modes: NFM (deviation below 15 kHz,
no stereo/RDS/SCA), AM with up to 3.5 kHz audio, and SSB. It uses the same
telephone level as the network programs (`libsample`: 0 dBm0 = −3 dBFS), in
both directions:

| In the WAV / sound card | Deviation or modulation |
|---|---|
| 1 kHz at −19 dBFS (−16 dBm0, the reference) | 60 % of the rated deviation, or 60 % AM (TIA-603-E standard test modulation) |
| −14.6 dBFS | the rated deviation / 100 % AM (the limit) |

- A received message's WAV played again goes out at the deviation it was
  received at (measured: within 0.1 dB at the 99.9 % level).
- Live audio and files pass a look-ahead scaler at the signal rate. It is a
  smooth gain: it goes down before a peak would pass the limit and comes back
  up in 1.5 s, never above 1. Nothing is clipped. Audio that fits passes
  unchanged.
- Measured clean: 48 FM runs of ITU P.862 speech (8 and 48 kHz, CTCSS/DCS,
  with and without pre-emphasis), plus AM and USB. The clipper and the
  multiplex limit counted 0 samples (the exit log line
  `TX two-way: scaler ...`).
- At 1 kHz the pre-emphasis and de-emphasis, the AM band limit and the AM
  demodulator are each taken out, so the reference comes back at −19.0 dBFS.
- SSB has no carrier to set the level, so the receiver uses an AGC. It takes
  the received peak envelope as the rated level (instant attack, 1 s hold,
  then 10 dB/s back up). Speech comes back about as it was sent, at any
  receive level. A steady tone comes back at the rated level, not at 60 %.
  With no signal at all, the noise comes up to the rated level; keeping that
  quiet is a squelch's job.
- In two-way FM the receiver passes only the audio band (`-B`, 8th order).
  Above it, the discriminator's noise rises with frequency.

**AM broadcast** is the default for AM wider than 3.5 kHz audio
(`--audio-level am-broadcast`). No standard maps dBFS to modulation depth, so
it joins two standard anchors:

| In the WAV | Modulation | Source |
|---|---|---|
| 1 kHz at −18 dBFS (the alignment level) | 30 % (the reference modulation) | EBU R68; NRSC-1-C 8.6.4, IEC 60315-3 |
| −9 dBFS (the permitted maximum level) | 84 % | ITU-R BS.645 |
| −7.5 dBFS | 100 % | |
| −5.6 dBFS | US positive peaks, 125 % | 47 CFR 73.1570 |

- The mapping is the same in both directions.
- The scaler holds negative peaks at 100 %. Positive peaks are held at 100 %,
  or up to 125 % with `--am-positive-peak 125`; then the carrier is set lower,
  so the peak envelope stays in range.
- Measured:
  - the reference: 29.9 % sent, back at −18.00 dBFS (also at `-I 0.8`);
  - full-scale music and loud speech: negative peaks to −98 %, positive to 98 %
    or 122.5 %, nothing clipped;
  - a real US station (1390 kHz, Zenodo 3893374, positive peaks to 108 %),
    8 minutes received: peaks around −4 dBFS, RMS −17 dBFS, nothing clipped
    except 7 samples where a static impulse reached about +490 % (a noise
    blanker's job). With 0 dBFS = 100 % it clipped 0.44 % of the samples.

**Full scale** is the default for FM broadcast (its own calibration). Transmit:
0 dBFS = the rated deviation or 100 % AM. Receive: FM at −6 dBFS, AM at 0 dBFS.

## SCA subcarriers (FM)

An SCA subcarrier is a narrow FM channel inside the multiplex, above the
stereo and RDS bands (67 kHz and 92 kHz in practice). osmoradio sends and
receives up to 4, each with its own audio:

```
# TX: stereo + RDS, a 67 kHz subcarrier from a WAV file
osmoradio --sdr-uhd -f 98500000 -M fm -T --tx-always -S --rds -a hw:0,0 \
    --sca 67k,tx-file=reading.wav

# RX: two subcarriers on one sound card, 67k left, 92k right
osmoradio --sdr-uhd -f 98500000 -M fm -R \
    --sca 67k,rx-dev=hw:Loopback,0,0,rx-ch=left \
    --sca 92k,rx-dev=hw:Loopback,0,0,rx-ch=right
```

`--sca <67k|92k|Hz>[,<name>=<value>...]` (`--sca-67k` and `--sca-92k` are the
same as `--sca 67k` and `--sca 92k`). `osmoradio -h` lists all settings. The
main ones:

| Setting | Default | |
|---|---|---|
| `dev` | 67k ±6 kHz (±4 kHz beside RDS), 92k ±5 kHz | rated deviation = 0 dBFS |
| `inj` | 10 % | injection, % of the main deviation (`-D`, 75 kHz by default) (live) |
| `bw` | 5000 Hz | audio bandwidth |
| `emph` | 0 (flat) | pre- / de-emphasis in µs. There is no standard: real stations measured flat to about 150 µs |
| `tx-dev`, `tx-ch` | none, mono | TX audio from a sound card: its left, right, or both mixed |
| `tx-file` | none | TX audio from a WAV file, in a loop |
| `rx-dev`, `rx-ch` | none, mono | RX audio to a sound card: left, right, or both |
| `rx-file` | none | RX audio to a WAV file |

- **Sound cards.** Each subcarrier may have its own card and channel. Two
  subcarriers may share a card (one left, one right). The card given with
  `-a` cannot be used. Each card is opened once and has its own resampler for
  clock drift, as the main audio has. Card names may contain commas
  (`rx-dev=hw:Loopback,0,0,rx-ch=left`).
- **Levels.** As the main programme: 0 dBFS = the rated deviation on TX,
  received at −6 dBFS.
- **Beside RDS.** A 67k at ±6 kHz puts its upper half onto RDS (57 kHz ±2.4)
  and RDS's upper half falls inside the 67k channel: 67k SINAD 16.5 dB. With
  `--rds` the 67k default is therefore ±4 kHz: 47 dB, RDS without errors.
  `dev=` overrides it (with a notice).
- **The rules.** `--sca-standard fcc|itu` (default fcc).
  - fcc (47 CFR 73.319): 20–99 kHz without stereo, 53–99 kHz with it;
    30 % / 20 % injection together; above 75 kHz at most 10 %.
  - itu (BS.450): 53–76 kHz, 10 % together.
  - The injection is taken from the main programme's share of the 100 %.
  - `--sca-overmod` (FCC 73.1570(b)(2)): the total may rise 0.5 % per 1 % of
    subcarrier injection, to 110 %. Not with itu.
- **Settings apart from `--sca`.** `--sca-set <n>.<name>=<value>[,<name>=<value>...]`
  sets them for the subcarrier that the `--sca` number `<n>` has started (the
  first is 0, as in `\set_sca`): `--sca-set 0.inj=8`. It is read after all
  `--sca`, so it also changes what `--sca` gave (a `freq` moves the
  subcarrier). `config.save` of the control socket writes the changed settings
  of a subcarrier as such lines (`sca-set 0.inj=8`) into the config file. For
  a subcarrier that the station does not have it is not used (a notice).
- **Live, over rigctl.**
  - `\set_sca <n> <name> <value>` and `\get_sca <n> [name]` change and read
    the settings. Rules are checked again; the total injection cannot rise above
    the start's. Sound cards and files are fixed at start.
  - `\sca_status <n>` gives the RX readings over the last second:
    `disc_mean`, `disc_rms`, `disc_peak` (the discriminator in Hz, before
    de-emphasis and the audio low-pass, scaled by `dev`: right only when `dev`
    matches the station; the mean includes the audio's own DC) and `chan_level`
    (the level in the channel filter, % of the main deviation: the subcarrier plus any noise
    in the channel). These are plain readings, not calibrated measurements of
    the station's deviation or injection. There is no squelch (neither 73.319 nor BS.450 defines one): the
    receiver always plays.
  - `\sca_reset_counters <n>` resets its counters.

Measured quality, wideband PESQ (P.862.2, 1 to 4.5, male / female EBU SQAM
speech). Without noise the 5 kHz audio bandwidth sets the limit: a 5 kHz
low-pass alone gives 4.27 / 3.57.

TX → IQ file with white noise at a CNR (in 200 kHz) → RX:

| CNR | 67k beside stereo + RDS (±4 kHz) | 67k / 92k, mono |
|---|---|---|
| no noise | 4.08 / 3.17 | 4.34 / 3.70 (both) |
| 60 dB | 2.85 / 2.14 | 3.19 / 2.34, 2.83 / 2.12 |
| 50 dB | 1.94 / 1.63 | 2.26 / 1.84, 1.91 / 1.61 |
| 40 dB | 1.30 / 1.16 | 1.48 / 1.29, 1.28 / 1.15 |
| 30 dB | 1.08 / 1.05 | 1.12 / 1.07, 1.08 / 1.05 |

- A 10 % subcarrier has its own carrier-to-noise about 14 dB below the
  station's (46 dB at a CNR of 60), and its noise falls 10 dB per 10 dB of CNR. Good subcarrier
  speech needs a strong signal: CNR 50–60 dB or more.
- **A real programme, synthetic RF.** Four real broadcast multiplex
  recordings (192 kHz) were FM-modulated again, with our 67k and 92k speech
  added.
  - osmoradio scores the same as an ideal FM demodulator, to within 0.01.
  - 67k and 92k: as without the programme (4.33 / 3.69).
- **B210, TX looped to RX by cable** (TX gain 40, RX 10, one osmoradio doing
  TX and RX): CNR 34–36 dB, SINAD 24–30 dB, injection received 9.9 %, PESQ as
  in the table at that CNR. RDS: 1363 blocks, none bad, beside the 67k.
- **The CNR meter** (soft mute, stereo blend) measures noise in bands where
  subcarriers may sit. It takes the cleanest of five (45, 63.5, 79.5, 100,
  106.5 kHz), so subcarriers, our own or a station's we do not decode, do not
  lower it: within 0.5 dB from 10 to 60 dB.

## The multiplex as a file (FM)

The multiplex is the demodulated FM signal before the stereo decoder: the
main programme, the pilot, the stereo subband, RDS and subcarriers. osmoradio
reads it from a file instead of an SDR, and writes what it receives or sends:

```
# RX from a multiplex recording: stereo, RDS, a 67 kHz subcarrier
osmoradio -R -f 98500000 -M fm -S --rds --mpx-in mpx.flac \
    --sca 67k,rx-file=sca67.wav -w audio.wav --sdr-file-pace fast

# write the received multiplex (192 kHz, float) while listening
osmoradio --sdr-uhd -f 98500000 -M fm -R -S --rds \
    --write-rx-mpx rx_mpx.wav --mpx-rate 192000
```

| Option | |
|---|---|
| `--mpx-in <file>` | the input: WAV, FLAC, a list (`.m3u`, `@file`, a glob), or raw samples (`--sdr-file-format`, `--sdr-samplerate`) |
| `--mpx-channel <n>` | its channel, default 1 |
| `--mpx-scale <Hz>` | the deviation a full-scale sample stands for, in and out (default 75000) |
| `--write-rx-mpx <file>` | the received multiplex, after the discriminator |
| `--write-tx-mpx <file>` | the sent multiplex, as the modulator takes it |
| `--mpx-rate <Hz>` | the written files' rate (default the signal rate) |

- **Input.** The file is read at its own rate, which must hold everything
  decoded: stereo needs more than 2 × 53 kHz, RDS 2 × 60 kHz, a 92k
  subcarrier 2 × 102 kHz (192 kHz files cannot carry it). `--sdr-file-pace`,
  `--sdr-file-loop` and `--sdr-file-seconds` apply, as for an IQ file. The end
  of the file ends the run, after the IQ file's drain (0.5 s of zeros and the
  buffers, for the filters' delay): outputs are that much longer.
- **What is off.** The channel filter, the FM demodulator, the noise squelch
  and AFC (they need I/Q); one station, RX only. Soft mute is off and stereo is
  full unless `--rx-stereo` / `--rx-soft-mute` are given: the CNR meter sees
  the file's noise at the level `--mpx-scale` gives it.
- **The level.** A recording's full scale is often not 75 kHz. The pilot is
  logged every second (`Multiplex file: pilot 9.0 %`): stations send 8–10 %,
  so this shows whether `--mpx-scale` is right. Subcarriers and RDS do not
  depend on it, the audio level and stereo detection do.
- **Output.** One-channel float WAV, full scale = `--mpx-scale`; peaks above it
  are kept, not clipped. The recording carries the station's frequency and the
  time of its first sample (an IQ file's time when one is read), so a file
  written from a recording and read back keeps that recording's time stamps.
- **Two-channel recordings.** Some SDR programs record the multiplex as a
  two-channel "IQ" file with the multiplex in the second channel:
  `--mpx-channel 2`.

Measured:

- **Round trip.** IQ file → RX, writing the multiplex → that file with
  `--mpx-in`: audio and 67k subcarrier identical to the last bit of the 16-bit
  outputs (118 / 106 dB below the signal), RDS groups identical, time stamps
  within 1 ms.
- **Against libsca alone** on the same multiplex: the 67k output identical to
  1 LSB, on our clean signal and on a real recording whose 67k is near the FM
  threshold (there 7 clicks beyond full scale, which osmoradio clips).
- **Public multiplex test files.** `mpx-testfile-yksi.flac`: PI 0x6201, PTY Serious
  classical, PS, 5 whole groups (another decoder: 2 whole of 7). `rds2-minirds-192k.flac`:
  stream 0 as that decoder's measured groups, pilot 4.5 %. RDS2 streams 1–3 are not
  decoded (osmoradio has no RDS2 receiver).
- **Another decoder on our files.** RX multiplex at 480 kHz and at 192 kHz: 147 / 148
  groups from a 14 s recording (osmoradio's own decoder: 146), the TX
  multiplex 92 groups in 8 s; only the first and last incomplete.
- **A real recording** at 192 kHz (two-channel, the multiplex in channel 2):
  pilot 1.7 % at the default scale, not locked; with `--mpx-scale 385000`
  9.5 %, stereo locked, RDS decoded.
- Without these options the RX and TX output is unchanged (byte for byte).

## Config file

`~/.osmocom/analog/radio.conf` (or `--config <file>`) is read before the command
line: one option per line, without the dashes. Its lines are defaults for all
stations. A line `station <n> <option> [<value>]` is for one station only, the
one that the `-f` number `<n>` starts (1: the first, also when no `-f` is given):

```
rx-soft-mute 20
station 2 rx-soft-mute 12
station 2 rds-set "ps=RADIO 2"
station 2 sca-set 0.inj=8
```

It is read when that `-f` is read: after the lines for all stations and the
options before the first `-f`, before the options after its `-f`. Only station
options can stand there (not `frequency`, not the options of the program and of
the SDR). Lines of a station that is not started are not used (a notice).
`osmo-ctl <socket> do config.save` writes the settings changed while the program
runs into this file (docs/CONTROL.md): with several stations as such lines.

## Key Options

| Option | Description |
|--------|-------------|
| `-f FREQ` | Frequency in Hz (e.g., 103600000 for 103.6 MHz) |
| `--rx` | Receive mode |
| `--tx` | Transmit mode |
| `-M fm` | FM modulation |
| `--stereo` | Enable stereo decoding |
| `--rds` | Enable RDS decoding |
| `--channelizer` | Use polyphase channelizer (better quality) |
| `-a DEVICE` | ALSA audio device |
| `-W FILE` | Write audio to WAV file |
| `--sdr-soapy` | Use SoapySDR backend |
| `--sdr-uhd` | Use UHD (USRP) backend |
| `--sdr-rx-gain N` | RX gain in dB |
| `--sdr-rx-antenna ANT` | RX antenna (e.g., RX2) |
| `--samplerate N` | SDR sample rate |
| `--xdr-gtk-server HOST:PORT` | Enable XDR-GTK protocol server |
| `--xdr-gtk-password PASS` | XDR-GTK authentication password |
| `-v N` | Volume adjustment |

## Debugging Audio Quality

Enable debug output to monitor signal levels through the processing chain:
```bash
osmoradio ... -d DRADIO:INFO
```

This shows periodic reports of:
- SDR raw IQ levels
- FM demodulator output
- Stereo decoder levels
- De-emphasis filter output
- Resampler statistics
- Final audio output levels

Look for:
- Clipping (samples >= 1.0)
- Discontinuities (sudden jumps)
- Resampler ratio errors
- Sample gaps

## Troubleshooting

### "Sound card only supports 1 channel"
Your audio device doesn't support stereo. Either:
- Use `plughw:` prefix instead of `hw:`
- Configure ALSA loopback for stereo (see above)
- Use a different audio device

### Buffer underruns
Increase latency or use real-time scheduling:
```bash
sudo chrt -f 50 osmoradio ...
```

### Poor stereo separation
- Check pilot lock status in debug output
- Ensure sufficient signal strength
- Try adjusting `--sdr-rx-gain`
