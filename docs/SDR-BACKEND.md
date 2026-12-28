# SDR backend with registered channels (design, for review)

Status 2026-11-24: steps 1, 2 and 3 built (filter banks, the engine in the
device threads, `osmo-sdr-backend` with `--sdr-backend <socket>` in the
programs). 2026-11-25: two networks (NMT and POCSAG) and broadcast FM
(osmoradio, on the per-channel chain) on one B210 through the backend.
Open: phones on the engine path, the Pi 4.

## Which path to use (for a new program or tool)

Never call `uhd_*` / `soapy_*` directly: open the radio with `sdr_open()`, then:

| You want | Use | What you get |
|---|---|---|
| FM / AM channels (a network, a pager, a radio) | `sdr_open(..., channels = N, ...)`, `sdr_read()` / `sdr_write()` | demodulated audio per channel; with 2+ channels the filter bank is used on its own (`--sdr-filter-bank auto`) |
| the whole band as IQ (DCF77, TV, a scanner) | `sdr_open(..., channels = 0, ...)`, `sdr_read(..., 0, NULL)` | interleaved float IQ at the DSP rate; DSP rate = SDR rate passes unchanged (no shift, no stage) |
| many channels as **complex IQ** (a calibrator, a monitor, a multi-channel decoder) | the band as above, then `sdr_engine_init()` + `sdr_engine_group_add()` (offsets per channel) + `sdr_engine_rx_feed()` + `sdr_engine_group_read()` (`libsdr/sdr_engine.h`) | complex IQ at 0 Hz per channel from the polyphase bank: cost almost independent of the channel count; `sdr_engine_bins()` says whether a bank fits (sub-bands wider than the DSP rate) |
| one to three channels, IQ, or a rate no bank fits | the same engine calls with `sdr_engine_init(e, rate, 0, 0, 0, max_block)` (`max_dsp` 0: no bank, every channel a channelizer on the per-channel chain, at most `SDR_ENGINE_MAX_CHAIN`) | cheaper than a bank below about 4 channels (GSM, DSP 500 k, measured: 8 MS/s chain 7.3 % of a core per channel, bank 10.5 % + 4.5 % per channel; 16 MS/s 13.4 % vs 15 % + 6.5 %); each chain channel costs the full SDR rate |

The rate of a band receiver: `sdr_rx_widest_rate(base, max_wanted, &info)`
(after `sdr_configure()`, before `sdr_open()`) gives the widest the device
has (80 % of its top) within half of what its USB link carries, with the
limits and the bus load; keep channels inside the device's usable part of
the stream (`docs/SDR-FRONTENDS.md`).

Retuning RX while running (a scanner, a calibrator): `sdr_set_rx_frequency()`,
then `sdr_rx_settle(sdr, seconds)`, which drops the ring's backlog and
everything up to that time after the retune (the B210 delivers zeros while a
retune runs: 3 ms within a band, 100-120 ms to another band), so the next
`sdr_read()` is from the new frequency only.

You get libsdr's read thread (the device is drained while the program
works), timestamps and gap filling, the device options (antenna, clock,
`--sdr-ppm`, upconverter), status and displays. Example: recalibrate had
its own `uhd_receive()` and a channelizer per ARFCN, which caused RX
overflows during its setup pauses and grew linearly in CPU; it moved to
`sdr_open` (80145d8) and the bank (2026-11-27).

## Device drivers and their options

Each driver's options exist only when the program is built with it (configure
`--with-uhd`, `--with-soapy`, `--with-rpitx`, `--with-rtlsdr`, each by default
"check").

| Driver | Unified (one device) | Split mode (TX and RX devices) | Built with |
|---|---|---|---|
| UHD (`uhd.c`) | `--sdr-uhd` | `--sdr-tx-uhd`, `--sdr-rx-uhd` | libuhd (pkg-config) |
| SoapySDR (`soapy.c`) | `--sdr-soapy` | `--sdr-tx-soapy`, `--sdr-rx-soapy` | SoapySDR (pkg-config) |
| rpitx (`rpitx.c`), TX only | `--sdr-rpitx` (kept for old command lines) | `--sdr-tx-rpitx` | librpitx (Raspberry Pi) |
| RTL-SDR on librtlsdr (`rtl.c`), RX only | - | `--sdr-rx-rtl` | dlopen() only: `librtlsdr.so.0` is loaded at run time, no -dev package needed |
| IQ file (`sdr_file.c`) | `--sdr-rx-file`, `--sdr-tx-file` (one file per direction, or both) | with a live device for the other direction | always (libwave) |

**One-directional devices.**
- `--sdr-rx-rtl` alone is an RX-only SDR; `--sdr-tx-rpitx` alone is a TX-only one. `sdr_configure()` sets `--sdr-rx-only` / `--sdr-tx-only` for them and runs them as the unified device.
- With a device for the other direction they form the split pair: e.g. `--sdr-tx-uhd --sdr-rx-rtl` on a PC, `--sdr-tx-rpitx --sdr-rx-rtl` on a Pi.

**`--sdr-rx-rtl` parameters.** The per-direction options apply as for every RX device:
- **Device:** `--sdr-rx-device-args index=<n>` or `serial=<serial>` (default: the first stick). Alone, `--sdr-device-args` works as well.
- **Gain:** `--sdr-rx-gain` in dB (manual). Not given or 0: the tuner's automatic gain. The RTL2832's digital AGC is always off.
- **Rate:** libsdr's rate selection, from the RTL2832U's exact rates: 0.96, 1.024, 1.152, 1.2, 1.44, 1.536, 1.6, 1.8, 1.92, 2.048, 2.304, 2.4, 2.56 MS/s (2.88 and 3.2 are exact but above the stick's 80 % limit). A rate whose read-back (whole Hz) differs is refused. A given `--sdr-samplerate` such as 1 MS/s still runs 0.027 ppm off; the selection offers only exact ones.
- **Bandwidth:** `--sdr-rx-bandwidth`, or the rate. It selects the R820T's IF filter and the IF.
- **Correction:** `--sdr-rtl-correction 0|1`: the stream's centre is moved back by its computed error (`rtl_centre.c`, `docs/SDR-CLOCK-CALIBRATION.md` E). The same option acts on an RTL via SoapySDR.
  - Only the R820T and the RTL-SDR Blog V4's R828D with osmocom librtlsdr 2.0.2 or later are corrected. Anything else (the Blog's own library, older osmocom, another R828D) is left as it is, with a NOTICE, even with `1`.
  - Not given, it depends on the library's version, read from the real file name of the librtlsdr loaded (`dladdr()` + `realpath()`, e.g. `librtlsdr.so.2.0.3`):
    - up to 2.0.3, the version the quarter step was measured with: on;
    - newer or unknown: off, with a WARNING. Upstream may correct the offset itself, and it would then be corrected twice. Check with recalibrate (carrier against frame timing) and give `--sdr-rtl-correction 1` if needed.
- **Bias tee:** `--sdr-rtl-bias-tee 0|1` (default 0). `rtlsdr_set_bias_tee()` is called with it at every open, so the port is off unless asked for. Measure 0 V on the antenna port before cabling it to another device. The Linux DVB driver must be blacklisted, because it switches the bias tee on itself (section E, "Prerequisite").
- **HF:** `--sdr-rtl-direct-sampling 1|2` for sticks with the direct-sampling input. The tuner is off and there is no correction. The Blog V4 upconverts HF itself (from 0.5 MHz).
- **LO offset:** not possible (no tuning stage after the LO). One given is reported and not used; the channel placement keeps the DC off the channels, as for Soapy devices without one.
- **`--sdr-ppm`:** scales the frequency asked for, as with SoapySDR. `rtlsdr_set_freq_correction()` is not used.
- **Lost samples:** the async reader's ring is 8 M samples. Samples lost when it is full are handed over as a gap and zero-filled, so the time line stays.

Why not SoapySDR for the RTL: the same librtlsdr calls (section E), less CPU (no second ring and conversion thread in SoapyRTLSDR), and libsdr knows exactly what was set. `--sdr-rx-soapy` / `--sdr-soapy driver=rtlsdr` keep working, with the same centre correction.

### IQ file device (`--sdr-rx-file`, `--sdr-tx-file`)

The file is the device, as SDRangel's FileInput / FileOutput: every program (osmoradio with one or several stations, the libmobile apps, recalibrate, osmo-sdr-backend, osmoconvert `-i sdr`) runs on recordings without hardware. The channel side does not know whether the device is live or a file: the channels are offsets from the file's centre, anywhere in its band, through the same per-channel chains and filter bank.

- **Centre frequency (RX):** from the file (WAV/RF64 `auxi`, SDRangel `.sdriq` header, SigMF `captures[0]` `core:frequency`); else from its name, exact patterns only: SDR# `SDRSharp_<date>_<time>Z_<f>kHz_IQ.wav` (and `<f>Hz`), HDSDR `HDSDR_<date>_<time>Z_<f>kHz_RF.wav`, SDR++ `baseband_<f>Hz_<HH-mm-ss>_<dd-MM-yyyy>.wav` (its default template), GQRX `gqrx_<date>_<time>_<f>_<rate>_fc.raw` (also the rate and cf32); else `--sdr-file-centre <Hz>`; none of these: an error, never a guess. `--sdr-file-centre` wins over the file's (logged with both). Of a list (glob, `.m3u`) the first file's name. `--sdr-ppm` (`--sdr-rx-ppm`): the recorder's uncorrected crystal error, the centre scaled by it.
- **Band:** a channel must fit in centre ± rate / 2, else an error naming the band's edges; the outer 10 % (the recorder's filter) and a channel over the file's DC (the recorder's LO, a spike on rtl_sdr and SDR# recordings) are noticed. No LO offset plan and no DC avoidance for a file.
- **Rate:** the file's (a raw file: `--sdr-file-format <type>` and `--sdr-samplerate`, or a GQRX name). `--sdr-samplerate` that differs is an error. The TX file: the RX file's rate, else `--sdr-samplerate`, else the DSP rate.
- **Containers:** what libwave reads (WAV, RF64, BW64, AIFF, `.sdriq`, SigMF, raw `sample_raw` types; not FLAC: libwave's FLAC is for audio only, an IQ file or recording named `.flac` is refused); a list (the option more than once, a glob in quotes, `.m3u`, `@file`) is read without gaps, each entry with the same rate and centre (another centre ends the stream, exit 1; `--read-skip-bad` leaves bad entries out). The TX file by its extension: `.wav` 16 bit with `auxi` (`--sdr-file-format cf32`: float), `.sigmf-data` (and `-meta`), `.sdriq`, raw `.cs16`, `.cf32`, `.cu8` ...
- **TX:** each channel modulated and shifted to its offset, the sum scaled as the engine does (it does not clip), written with its centre (the middle of the channels; several osmoradio stations on an RX file: the RX file's centre) and the start time.
- **Pacing:** `--sdr-file-pace real` (default): the samples at their rate, as from a device. `fast`: as fast as the channels take them (the RX thread waits for room in the rings, the TX thread for rows the program made: nothing dropped, no silence put in); the program's clock follows the samples (libmobile's sample clock, from the file's start time unless `--start-time`). Not with a live device.
- **End:** the RX file played out, zeros for the filters' delay (0.5 s and the rings), then the program stops with exit 0 (`sdr_finished()`). `--sdr-file-loop`: the file or list again, gapless. `--sdr-file-seconds <time>`: only that much (a TX file without an RX file: that much written, then the end).
- **Other direction:** none (the RX file alone: what is sent is not made; the TX file alone: nothing received), a file too, or live in split mode (`--sdr-rx-file` with `--sdr-tx-uhd` / `--sdr-tx-soapy` / `--sdr-tx-rpitx`, or `--sdr-tx-file` with `--sdr-rx-uhd` / `--sdr-rx-soapy` / `--sdr-rx-rtl`; the live device's rate `--sdr-tx/rx-samplerate`, else `--sdr-samplerate`, else the DSP rate, not queried; not tested on hardware yet).
- **Device options** (gain, antenna, bandwidth, LO offset, the RTL's, upconverter, time stamps) are noticed and ignored for a file.
- **Recording a live device:** `--write-iq-rx-wave` / `--write-iq-tx-wave` write the device's centre and start time (container by the name), so `--sdr-rx-file` reads them back. To send a file on a live device: `osmoconvert -i <file> -o sdr`. The old `--read-iq-rx-wave` (a live device's samples replaced, the offsets from the device's planned centre, not the file's) and `--read-iq-tx-wave` are gone.

## Real-time priority (`--sdr-realtime rt|nice|off`)

**Why.** On 2026-11-28 the ERMES network was on air on the B210 while parallel builds ran on the same PC. During a group call ("G5 run2", a 499-character text), one pass of the main loop took 82 ms; before the scheduler rework it was at most 3.6 ms. The TX buffer is only about 48 ms (UHD), so it ran dry: "SDR TX underrun (30.8 ms behind)". The underrun hit exactly the batches that carried the group call's initial address and pointer, and the NEC pager missed the call.

Two things delayed that pass:
- The main loop waited for the disk: the subscriber book's `fsync()` (now in a thread of its own, `book.c`).
- The main loop waited for a CPU: under load, a pass ran much longer than the CPU time it used.

The rule that follows: **TX must not be delayed; decoding may lag, because it buffers.** Everything that feeds TX has to keep up with the device: the main loop that makes the TX samples, libsdr's TX thread and the driver's streaming. The RX device must still be drained in time. The decoding behind it can wait: libsdr's RX ring holds about 0.8 s. This is best effort, not a real-time system. The aim is that ordinary load, such as a parallel build, does not delay the TX feed.

**Measured** on the B210 loopback (ERMES channel 9, the G5 run2 lines three times, 60 s per run). The load was 16 compilers at once (98 % CPU, load average 7-15). The figures are the longest main loop pass, and the number of passes over 5 ms:

| Binary | Rights | Idle | Under load |
|---|---|---|---|
| 6a5e8f4 (before) | none | 9.2 ms, 4 (all book saves) | 12.6 ms, 46 |
| now | none (normal priority) | 3.6 ms, 0 | 9.6 ms, 28 |
| now | CAP_SYS_NICE (SCHED_FIFO 10) | - | 4.6 ms, 0 |

None of these runs had a TX underrun: that load wrote no files, and the old binary still had the book save in its loop. The on-air 82 ms needed both at once. Without the right, other load still stretches the passes; with it, a loaded PC runs as an idle one does.

**The check at every start.** Every process that talks to a live radio checks its priority at the start and logs one line saying what it got:
- **Through `sdr_open()`:** every driver (UHD, SoapySDR, RTL-SDR, rpitx) and a backend client. The check runs in the main thread before the device is opened, so the driver's threads and libsdr's TX and RX threads inherit the priority.
- **The sound card path:** `main_mobile_loop()`, before the sound card is opened.
- **A run that transmits** is raised as `--sdr-realtime` asks and as far as the process may.
- **An RX-only run** (recalibrate, a receiver) stays at normal priority and says why. Its RX buffer holds the samples, and recalibrate analyses in its main thread for seconds at a time.
- **Less than real-time:** the line gives the recommendation (below).
- **A missing right never stops the start.**

The modes of `--sdr-realtime` (default `rt`; the sound card path always tries `rt`):
- **`rt`:** SCHED_FIFO priority 10. That is above every normal thread and below the kernel's interrupt threads (50) and PipeWire (about 88). The process needs CAP_SYS_NICE or an rtprio limit; with a lower rtprio limit, that limit is used. If neither is there, it falls back to `nice`.
- **`nice`:** nice -10 (or down to what RLIMIT_NICE allows). If that is not allowed either, the priority stays normal.
- **`off`:** normal priority.

**The streaming threads sit two above the base** (SCHED_FIFO 12 with the default): the device driver's reader (RTL-SDR: the thread running `rtlsdr_read_async()`), libsdr's RX and TX threads, and a program's sample pump (osmo-trx's `SdrDevice`). Equals under SCHED_FIFO do not preempt each other, so a DSP thread computing for 100 ms at the base priority would hold the core and delay a delivery by that much. With the streaming threads above, when a sample is delivered or taken does not depend on the DSP's load. Heavy auxiliary work (osmo-trx's loopback correlation, ~0.1 s of CPU a reading on a Pi 4) runs at normal priority (`radio_priority_normal()`), and must not hold a lock the streaming threads take while it computes.

**How to grant the right** (what the log line recommends):
1. **The group (preferred):** `sudo groupadd usrp; sudo usermod -aG usrp $USER`, then log in again. UHD's package ships `/etc/security/limits.d/uhd.conf` with `@usrp - rtprio 99`, but does not create the group. Without UHD installed, add the line `@usrp - rtprio 20` to `/etc/security/limits.d/osmocom-analog.conf`.
2. **The capability:** `sudo setcap cap_sys_nice+ep <program>`. Do it again after every build: the file is replaced. A program with a capability ignores `LD_LIBRARY_PATH`.

**What each thread gets**, in order of importance:

| Thread | Priority | Why |
|---|---|---|
| libsdr's TX thread (`sdr_write_child`), and the driver's TX streaming (UHD's libusb / transport threads, SoapySDR's) | radio (inherited) | The device's buffer must never run dry. It blocks in `send()` or sleeps 50-200 µs when the ring is empty. |
| main loop: TX first, then RX | radio (the main thread) | Each pass makes the TX samples first: the scheduler, the batch build, modulation, the TX channelizer. Only then does it read RX and decode up to one buffer (`process_sender_audio()`). A long RX decode therefore never comes before the TX of its pass. A pass shorter than 100 µs sleeps for the rest of it; a pass with nothing to do takes microseconds. With an SDR the loop never runs as a batch (unpaced), so it does not spin. The kernel's RT throttling (95 % per second) is the last guard. |
| libsdr's RX thread (`sdr_read_child`), the driver's RX streaming, librtlsdr's async reader (`rtl.c`) | radio (inherited) | The device must be drained in time (no overflows). Decoding may lag: libsdr's RX ring (about 0.8 s) holds the samples meanwhile. |
| UHD control thread (`uhd_ctl_main`: sensors, device time) | normal (`sdr_priority_normal()`) | Auxiliary. Its locks are priority-inheriting: `uhd_ctl_lock` (a retune from the radio path that waits for one USB read lifts the holder meanwhile; streaming does not take it) and `uhd_status_lock` (the RX read thread puts its time stamps there once a second; held only for a copy). |
| wave file threads (`libwave`: `--write-*-wave`, `--read-*-wave`) | normal (`radio_priority_normal()`) | Auxiliary: a file, not the radio. |
| backend control thread (`sdr_backend.c`: register, retune) | normal | Auxiliary. The samples go through the shared rings, not through this thread. |
| NTP helper (`clock_ntp.c`) | SCHED_IDLE, nice 10 | Auxiliary. It runs `timedatectl` (its children inherit the priority). |
| ERMES book save (`book.c`) | normal | Writes the book. Its `fsync()` used to wait for the disk in the main loop: 6-11 ms on the B210 loopback, up to 20 ms while files were being written. It is most likely what made the 82 ms pass seen on air during parallel builds. |

Seen with SCHED_FIFO on the B210 (UHD 4.8, `ps -L -o cls,rtprio`): the main thread, libsdr's TX and RX threads, UHD's `libusb_event` and `uhd_log` at FIFO 10, inherited. Two unnamed UHD threads at RR 50: UHD raises them itself (`set_thread_priority_safe()`) once the process may. `uhd_ctl` stays at TS (normal), the NTP helper at IDLE.

The code: `src/libmobile/radio_priority.h` (the check and its log line, used by both paths), `src/libsdr/sdr_priority.c` (the SDR's call: once per run, and once more if a TX open follows RX-only ones - raised then, for the threads created after it).

To do (on air): check the priority-inheriting `uhd_status_lock`, the lowered wave file threads and the raise of a TX open after an RX one on the B210 (`ps -L -o cls,rtprio`, a run under build load); built and tested offline only (2026-11-28).

The old `-r/--realtime <prio>` (libmobile, SCHED_RR for the main thread from the start of the loop) still applies on top of this when it is given.

## Goal

One radio, many networks: an SDR backend owns the device; the programs (nmt,
amps, osmoradio, ...) register their RX and TX channels on it. 10, 20, even
100 narrow FM channels and broadcast FM in one SDR stream. A program can still
open its own radio (the same engine inside the program).

## Parts

```
 device (UHD, Soapy, ...)                       programs
   |  SDR rate IQ                                 nmt   amps   osmoradio
 engine (libchannels + libsdr)                     ^ |   ^ |    ^ |
   RX: analysis filter bank -> per channel tail ---+ |   | |    | |   DSP rate,
   TX: per channel tail -> synthesis filter bank <---+   | |    | |   0 Hz,
   registry of channels, levels, status                  | |    | |   per channel
 transport: in the program (direct calls)  or  backend process (shared memory)
```

- **Engine.** Device threads, the filter banks, the channel registry. The
  same code runs inside a program (as today, one network) or in the backend
  process (several programs).
- **Filter bank** (per direction, per width class): 2x oversampled
  polyphase FFT bank, in-tree FFT (`fftc.c`), cost independent of the
  channel count. Width classes: narrow FM (NMT, AMPS, ...) and wide
  (broadcast FM) get their own bank, or the per-channel path when it is
  cheaper (one or two channels at a low SDR rate).
- **Per channel tail**, the same guarantee as the per-channel chain (flat to
  0.4 of the DSP rate, nothing else in the whole DSP band):
  RX: fine NCO at the bin rate, a wide resampler bin rate -> 2 x DSP rate
  (keeps +-DSP/2), a sharp 2:1 stage (pass 0.4, stop 0.5 of the DSP rate).
  TX the mirror: 1:2 (pass 0.4, stop 0.5: nothing beyond +-DSP/2 enters the
  bank, else it would be sent), wide resampler to the bin rate, fine NCO.
  The bank keeps +-DSP/2 around every channel clean, so its sub-band spacing
  must be more than the DSP rate (at 48 k: 156 kHz, M = 64 at 10 MS/s).
- **Modulation stays in the program.** fm_mod / fm_demod, AM, levels, the
  protocol: the program exchanges complex samples at its DSP rate with the
  channel at 0 Hz, as `sdr_read()` / `sdr_write()` do today.

## Measured (prototypes, this PC, -O2, in-tree FFT)

10 MS/s, DSP rate 48 k (the default), M = 64 (156 kHz sub-bands), every
channel clean over the whole DSP band:

| | bank (all channels) | per channel | 100 channels |
|---|---|---|---|
| RX | 10 % of a core | 0.47 % | 67 % |
| TX | 10 % of a core | 0.47 % | 62 % |
| today's per-channel chain | - | ~10 % per direction (measured at DSP 200 k) | - |

RX: bank exact against the direct formula (8e-14), random block borders bit
identical; channel level error 0.0001 dB at the right frequency; 211 tones
over the SDR band and 18 critical ones (the neighbours at 25 and 30 kHz, the
DSP band edge, the bank's alias points): nothing above -115.8 dB anywhere in
the DSP band.
TX: bank exact (2.5e-7, float output); two tones 0.0000 / 0.0001 dB,
everything else in the whole SDR band <= -114.3 dBc; a tone at 0.42 of the
DSP rate sent at -0.18 dB, its images <= -104.3 dBc; two FM channels 25 kHz
apart in one sub-band: nothing outside them above -115.6 dB.
Not yet: through the real demodulator against today's chain, the Pi.

## In the programs (step 2, done: `--sdr-filter-bank auto|on|off`)

B210 cable loopback (NMT -l 2), same build, bank vs per-channel chain, 15 s,
DSP 48k; quality and level as NMT measures each received frame (through
the FM demodulator and the decoder), CPU per thread from /proc:

| setup | frames (15 s) | quality avg / min | events | CPU total (main) |
|---|---|---|---|---|
| 2 ch, 1.92 MS/s, bank | 218, 0 invalid | 91.0 / 91 % | 0 | 17 % (12 %) |
| 2 ch, 1.92 MS/s, chain | 218, 0 invalid | 91.5 / 91 % | 0 | 17 % (12 %) |
| 2 ch, 10 MS/s, bank | 216, 0 invalid | 91.1 / 91 % | 0 | 61 % (34 %) |
| 2 ch, 10 MS/s, chain | 216, 0 invalid | 91.1 / 91 % | 0 | 64 % (38 %) |
| 10 ch, 10 MS/s, bank | 1090, 0 invalid | 91.0 / 91 % | 0 | 73 % (46 %) |
| 10 ch, 10 MS/s, chain | 0 (main thread at 100 %) | 53 / 43 % (24 frames) | 412 overflows | 115 % (100 %) |

The device threads (TX ~11 %, RX ~10 % at 10 MS/s) are the UHD transfer,
the same for both. In the main thread ~7 % at 10 MS/s are the ADC/DAC
status counters over every SDR sample (to move into the device threads).

## Engine in the device threads (step 3a, done)

`libsdr/sdr_engine.c`: the banks, the channel groups and their DSP rate
rings; the device RX thread runs the RX bank and the tails, the TX thread
pulls the TX rings through the tails and the TX bank. A group is one
program's channels; a row holds one sample of every channel. Groups are
built by the caller and adopted / dropped by each device thread at a block
border (trylock); a group that falls behind gets silence on TX and loses
rows on RX, counted, the others untouched. TX pulled with
`pfb_chan_tx_need()` / `pfb_chan_tx_pull()` (exact frame counts).

`test_sdr_engine` (null device, TX looped to RX): tones back at 0.000 dB,
the other channel -173 dB, 0 missing / dropped rows; RX: group A bit
identical while B joins and leaves; TX: A within -142.6 dB while B joins,
stalls, transmits and leaves; B's stall counted on B only.

In sdr.c (same B210 loopback as above, DSP 48k, 15 s):

| setup | frames | quality | CPU total | main thread | RX thread | TX thread |
|---|---|---|---|---|---|---|
| 2 ch, 1.92 MS/s | 218, 0 invalid | 91.0 % | 17 % | 5 % (was 12) | 5 % | 6 % |
| 2 ch, 10 MS/s | 216, 0 invalid | 91.3 % | 56 % (was 61) | 8 % (was 34) | 21 % | 21 % |
| 10 ch, 10 MS/s | 1090, 0 invalid | 91.0 % | 71 % (was 73) | 13 % (was 46) | 26 % | 26 % |

10 ch at 10 MS/s for 120 s: 8670 frames, 0 invalid, no device events, no
missing / dropped rows (logged once a second when they change).

Latency, on one clock (time a sample is written -> time it is read back;
noise as TX audio, B210 loopback, NMT 2 ch, DSP 48k, 1.92 MS/s): engine
50.5 ms (49.6..51.2), per-channel chain 52.2 ms (51.2..53.1). The device is
kept a few blocks ahead (>= 5 ms), the group's ring holds the rest of the
buffer.

Split mode (NMT, B210 TX + RTL-SDR RX via Soapy) on the engine: 228 frames,
0 invalid, as the chain. FLEX 2 channels (931.9375 / 931.9625 MHz), TX-only
B210 and RX-only RTL-SDR, engine on both: the TX IQ recorded and decoded
from file: 1472 / 1472 codewords clean on both channels, as with the chain;
one over-the-air recording decoded with the RX bank and with the chain: the
same, all clean, all 5 pages with good checksums. Over the air some runs had
errors on 931.9375 MHz with either path: the RTL-SDR is about -7 ppm off
the B210 (-6.6 kHz at 932 MHz, it drifts), next to where the channel 25 kHz
from its neighbour fails (6..8 kHz: the neighbour gets into its
demodulator; proven by an offset sweep, over the air and from file). Fixed
with --sdr-ppm (it had no effect on Soapy, 43349f5) and the FLEX AFC
(741764e).

(The quality figure is NMT's FSK decoder measure of how close the tone
frequency is to ideal at each bit, averaged over a frame; 91 % is its
ceiling on a clean cable path for every build, old ones included.)

Over the air with phones, B210, filter bank active (2026-11-23):

- NMT 2 channels (90 CC/TC, 92 TC), DSP 48k, SDR 1.92 MS/s, 8 sub-bands:
  call between two phones set up and cleared normally; 48 frames from the
  phones, RX level 93 %, quality 86 % on average (one frame 46 %);
  supervisory tone 87..95. Audio: "the same" as before (user).
- AMPS 354 CC/PC, 375 VC, 396 VC (offsets -315, +315, +945 kHz; the layout
  that failed with the old code), DSP 96k, SDR 3.84 MS/s, 16 sub-bands:
  both phones registered, call alerted with caller ID, answered, voice on
  both voice channels, release confirmed by the mobile. RTL-SDR: the control
  channel at 880.620 MHz, nothing else came up in 880.4..882.1 MHz.
  Audio: "seems also good" (user).

## Rules

1. **Nothing changes under a running channel.** SDR rate, centre frequency,
   gains and the banks are fixed when the backend starts. Registering picks a
   bin and adds a tail, or is refused with the reason: outside the RX or TX
   band (the backend has one of each), wider than 0.8 of its DSP rate, no
   channel left. A DSP rate above what the bank's sub-bands carry (the
   spacing must be more than the DSP rate; the bank's DSP rate is set at
   start, `--dsp-rate`) gets the per-channel chain on the SDR stream instead
   (broadcast FM), at most `SDR_ENGINE_MAX_CHAIN` (4) channels per direction
   in all: each works at the SDR rate in the device threads. Beyond that it
   is refused with the reason; the backend logs which groups are on the
   chain. (The limit is a constant for now; an option for it is open.)
2. **TX level is fixed per channel.** The backend starts with the most
   channels it carries (N max); each channel's carrier has 1/N max of full
   scale, so the sum never clips and a channel's power never changes when
   others come or go. Fewer channels: the DAC runs below full scale by
   20 log(N max / N) dB. Inside its channel the program sets its own
   level as today (deviation, speech level).
3. **The device threads never wait for a program.** A program that falls
   behind: its TX channel is sent without carrier (zeros), its RX samples are
   dropped; the other channels are not touched. It is logged.
4. **Equal sample counts.** All channels of one program get the same number
   of samples per call (tails started on a common phase), as the programs
   expect today.
5. **SDR rate things are in the backend:** device options, IQ recording at
   the SDR rate, spectrum / IQ displays, ADC clipping and DC status.

## Transport (backend process): local only

- Control: a Unix socket (SOCK_SEQPACKET, `@name` = abstract namespace),
  `libsdr/sdr_backend.c`. One request per connection: the program's
  channels by frequency, its DSP rate, ring length and TX target. Answer:
  accepted (a memfd, sealed against resizing, passed with SCM_RIGHTS; the
  TX scale; the centres) or refused (the reason).
- Samples: the group's view (`sdr_view_t`) in that shared memory: one RX
  and one TX ring per program (a row holds a sample of every channel, so
  all its channels stay in step), single producer, single consumer, lock
  free, complex float at the DSP rate; the counters. No pointers in it;
  each side keeps its own ring sizes, the device threads range-check every
  index the program writes (out of range: nothing in, silence out,
  counted). Latency: one ring fill, set by the program as its buffer.
- A program ending or crashing frees its channels (connection closed); a
  backend ending ends its programs (they see the connection close).
- Programs: `--sdr-backend <socket>` (`libsdr/sdr_client.c`, `sdr.c`
  client mode, the same port code as the engine in-process). Backend:
  `osmo-sdr-backend --tx <MHz> --rx <MHz> --dsp-rate <Hz> --channels <n>`
  with the usual device options.

Tests: `test_sdr_backend` (null device, TX looped to RX, programs as
processes: own channels back, the others' <= -173 dB; a killed program
removed; a bad index counted, nobody else affected; refusal with reason;
the backend going). End to end: RTL-SDR RX only as the clock with the
POCSAG test transmission as RX IQ, `pocsag --sdr-backend`: 6/6 messages;
the client ends within 1 s when the backend stops.

## Several programs on one frequency

Any program may send anything on any frequency; the backend adds every TX
channel and sends the sum, whatever it is, overlapping or not (decided
2026-12-03). Nothing is refused for sharing a frequency.

RX: every program that registers a frequency gets its own channel of the
same signal. Tried offline (2026-12-03): one recording with a POCSAG, a
Golay and a FLEX burst one after another on 466.230 MHz, the backend playing
it as its RX device (960 kS/s; 240 kS/s is too low for its filter bank),
`pocsag -R`, `flexpager -R` and `golay -R` registered at once: each decoded
its own test page in every run checked (5), none decoded the other
protocols' bursts as pages. Extras vary from run to run, with and without
air time alike: `pocsag` two tone pages to RIC 7 (BER 3 %) where its burst
ends and the recording falls silent, in 4 of 6 runs with air time and 1 of
3 before it (alone on the file directly: none); `golay` a second, partial
copy in 2 of 9 runs (alone directly: also).

## Air time

Who may send on a TX frequency, so that the programs can take turns. It is
cooperative: the backend still sends everything; it keeps the claims and
grants, and logs and counts who sends without the grant and who sends at
the same time as another. Nothing is muted.

| message | from | what |
|---|---|---|
| claim | a program or a tool | air time on a frequency, for a length in ms or until released; free: granted at once, else queued (first come, first served) |
| grant | backend | to the first queued: one holder per frequency; a length running out ends it (ended) and the next one gets it |
| release | the holder, or one queued | the grant or the place in the queue given back |
| force release | anyone (the operator) | the holder's grant taken away (revoked, with who did it), the next one gets it |
| status | anyone | per frequency: holder, length, queue, programs with TX on it, who sends now, counters |

- Frequencies within 100 Hz are the same. A program that ends or crashes
  loses its grants and its place in the queues.
- Messages (`sdr_air_msg_t`, `libsdr/sdr_backend.h`) go both ways on the
  program's registration connection, or on a connection of their own (a
  tool, `sdr_air_connect()`); a program built for another protocol
  version is refused. A program that uses both kinds of messages on its
  registration connection has to read them in one place.
- Watched: a TX channel on a frequency that two or more programs send on,
  or that has a grant or a claim. The TX thread then notes whether a block
  of it is not silent (read only: the samples out are bit identical,
  tested); the control thread looks every 20 ms and runs the grants'
  lengths. Sending without the grant and sending at once are decided and
  counted only on blocks seen (the time since the last one seen: a device
  block may be longer than a tick), so a holder that stops and releases is
  not blamed afterwards; "sending" in the status and the stop line hold
  100 ms after the last block. A program alone on its frequency without
  claims is not watched: no check, no tick, no log.
- Grants run on the backend's clock; a program's samples go on air one ring
  later (its TX target plus the device's advance). A holder releases after
  its ring has drained (else its last samples count as sent without the
  grant); a timed claim includes that latency.
- Log: a grant, its end (released, ran out, force released, holder left);
  a program sending without the grant (start, then how long, when it stops
  or leaves); two or more sending at once (start, how long).
- Programs register with their own name (`pocsag/1`: name and slot).

The same state is on the backend's control socket (`osmo-ctl osmo-sdr-backend get airtime`,
docs/CONTROL.md).

`osmo-sdr-airtime [--socket <name>] [--name <name>] status | claim <MHz> [<ms>] | force-release <MHz>`:
the claim waits for the grant and holds it for the length or until CTRL+c,
then releases it (exit 3 when revoked).

Tests: `test_sdr_backend` (claim, queue, refusals, release to the next,
force release, a length running out at 0.161 s for 150 ms with the 20 ms
tick; A then B each sending in its grant, the release 50 ms after the last
samples (the ring holds 20 ms): nothing counted (the first version, which
decided on the 100 ms hold, counted 0.072 s here); sending without the
grant and at once counted while the other's tone still arrives in full,
the holder leaving, a lone program not watched, the check bit identical on
blocks with bursts and silences). Offline with the programs (IQ file device): `pocsag`
once alone, then the tool holding 466.230 MHz while two `pocsag` sent
0.3 s apart: both logged as sending without air time, 2.29 s counted, 1.00 s
at once, the force release logged; the backend's TX file: the lone page
decoded, the two that overlapped not (sent, collided).

Open: the programs do not claim yet (pagers would claim per burst, and
release when their ring has drained); FLEX's fixed frames (a repeating
grant), grants in air time (device samples) instead of the backend's
clock, priorities, claims for a later time, and enforcement are not there;
the operator's force release goes over the control API when it exists.

## Front end requests

Gain, analog bandwidth, antenna and ppm belong to the backend's device (protocol 3, `sdr_front_msg_t`):

- The backend sends the state of each direction to every registered program after its registration and
  whenever it has changed. A program reads it without waiting (`sdr_client_front()`).
- A program may ask for a change (`sdr_client_set_front()`, it waits at most the time given). The backend's
  main loop sets the device, as for its own control socket, and answers after the new state.
- It is granted only if no other process has channels on the backend; several registrations of one process
  count as one program. Otherwise the answer is `EBUSY` with the names of the others.

### Frequency requests

A program may ask for another frequency of one of its channels while it runs (protocol 4, `sdr_client_tune()`;
`sdr_set_rx_frequency()` and `sdr_set_tx_frequency()` use it for a program with one channel in that direction). Each
direction is asked for on its own. The backend decides:

- `client.tune` off (`--client-tune no`): every request is refused with `EPERM`. It is on by default.
- Within the usable part of the band only the channels of this program in that direction are made anew; the device and the other
  programs are not touched. The device thread takes the new filters between two blocks.
- Beyond it the device is tuned, only if no other process has channels on it (`EBUSY` with their names) and it is not
  an IQ file (`ERANGE` with the band). No channel is put on the middle of the band, where the DC of the
  receiver or the carrier leakage of the transmitter is, as far as the band has room.
- A program that registers with channels beyond the band is treated the same way before it gets its answer, so it
  starts wherever the device was. Its channels have to fit into the band together.

For a receive channel the answer has the first row of the program's ring from the new frequency; the rows before are dropped. The filters
begin with silence, so a strong signal near the new channel is heard for less than 0.5 ms at its start.

A transmit channel goes over to the new frequency between two blocks, also while it sends. Its air time on the
frequency before ends: a grant is released, a claim that waits is taken back.

## Steps

1. TX and RX banks into libchannels (then libchannelizer) with tests in `test_channelizer`
   (exactness, block borders, levels, rejection over the whole band, CPU).
2. Engine in-process: `sdr.c` uses the banks and tails for its channels
   (the per-channel path stays for small setups), the cheapest chosen by
   measurement. Verify: loopback on the B210 with an RTL-SDR beside it, then
   phones (NMT, AMPS with wide channel spacing).
3. Backend process and the client driver behind `sdr_open` / `sdr_read` /
   `sdr_write` (`--sdr-backend <socket>`). Verify: two programs in one band
   on one B210 (NMT at 465 MHz and POCSAG at 466.23 MHz; NMT and AMPS are
   too far apart for one SDR stream), then broadcast FM next to them.
4. Pi 4 measurements.

Over the air (B210 cable loopback, NMT `-l 2`, DSP 48k, SDR 1.92 MS/s,
TX 60 / RX 40, 15 s, 2026-11-24):

| setup | frames | invalid | quality | CPU |
|---|---|---|---|---|
| in-process filter bank, NMT 90/92 | 216 | 0 | 91.0 % | 20 % |
| backend `--channels 2`, NMT 90/92 | 216 | 0 | 91.0 % | nmt 5 % + backend 13 % |
| backend `--channels 4`, NMT 90/92 and a second NMT 96/98 | 218 / 216 | 0 / 0 | 91.2 / 91.0 % | 5 % + 5 % + backend 15 % |

TX and RX on one device clock: the TX time stamps count on sample by
sample from the RX time at the start plus the device advance (5 ms), so
TX stays locked to RX without drift; each program's RX -> TX delay is the
advance plus its ring target. (Two nmt programs: give each its own
`--sms-deliver`, `--sms-submit` and `--cmd-fifo` paths.)

Two networks on one B210 (2026-11-25, RF loopback, no phones; backend
centre 465.70 MHz TX and RX, `--channels 4`, 1.92 MS/s, DSP 48k, TX 60 /
RX 40, 30 s): nmt 90/92 `-l 2` and `pocsag -k 466.230 -T -R -B 1200`,
six alpha pages from its FIFO, 4 s apart, during the run:

| program | result | CPU |
|---|---|---|
| nmt 90/92 | 434 frames, 0 invalid, quality 91.1 % (min 91 %) | 4 % |
| pocsag 466.230 | 6 / 6 pages received, 0 corrected, 0 uncorrectable | 3 % |
| backend | | 14 % |

NMT as with NMT alone (216 frames per 15 s, 91 %); the pages did not
disturb it.

The backend drains its raw SDR rate ring (`sdr_server_poll()` from its
main loop, every half `--buffer`): RX overflow and ADC clipping are
reported there (the programs only see their channels). Clipping is logged
when it starts, every 10 s while it lasts and when it ends; the counters
follow `--sdr-iq-status`. B210 cable loopback above (TX 60), raw RX
recorded and analysed: at RX 20 the own carriers are -9 dBFS rms (peak
0.68); at RX 30 and up the ADC is full (rms -1 dBFS, 25 - 46 % of the
samples clipped, intermod at +100 / -900 / -950 kHz). The RX 40 numbers
in these tables were taken with the ADC clipping; NMT and POCSAG decoded
the same at RX 0 to 76 (434 frames 91 %, 6 / 6 pages): quality and
frame counts do not show it, they are pass / fail, not a margin. Cable
loopback at TX 60: use RX 10 (about -19 dBFS); there the same 434 frames,
91.2 %, 6 / 6 pages, no clipping. Backend CPU with the counters on / off
16 / 14 % and 15 / 15 % (two pairs of runs): within the run spread.

## Broadcast FM next to the narrow channels (measured offline, 2026-11-25)

Broadcast FM (75 kHz deviation) needs a DSP rate of 240 k (mono, osmoradio
picks SDR rate / 2^k >= 2.67 x (75 k + 15 k)) to 480 k (stereo, RDS) against
48 k for NFM. Three ways, bench `~/.cache/sdrangel-rp-rates/bench/
bench_wide.c` (no device, one thread, this PC, % of a core RX / TX; NFM
channels 25 kHz apart, the wide channel 0.8 - 4 MHz away from them):

- a: one bank made for the wide rate, NFM groups at 48 k on it (the engine
  today with `--dsp-rate` 240 k);
- b: two banks, one for 48 k and one for the wide rate;
- c: the 48 k bank for NFM, the per-channel chain (channelizer) for the
  wide channel.

| SDR | wide | NFM | a | b | c |
|---|---|---|---|---|---|
| 1.92 M | 240 k | 4 | - (no bank: 8 bins minimum) | - | 5.7 / 5.8 |
| 3.84 M | 240 k | 4 | 10.4 / 11.3 | 13.1 / 13.6 | 9.8 / 10.0 |
| 3.84 M | 240 k | 16 | 27.1 / 23.1 | 17.2 / 18.4 | 14.4 / 15.0 |
| 9.6 M | 240 k | 4 | 17.2 / 16.9 | 23.9 / 25.0 | 20.6 / 20.7 |
| 9.6 M | 240 k | 16 | 36.0 / 31.8 | 29.4 / 29.3 | 26.0 / 25.8 |
| 9.6 M | 480 k | 4 | 23.7 / 25.0 | 27.0 / 28.5 | 22.1 / 22.0 |
| 9.6 M | 480 k | 16 | 44.5 / 44.4 | 42.6 / 41.7 | 27.3 / 26.9 |

Quality the same on all three: NFM SINAD 30.5 dB alone and with the wide
carrier +20 dB; wide SINAD 40.6 dB (240 k) / 43.4 dB (480 k) alone and
with the NFM channels on; the wide TX in the NFM channels -122 dBc (c) to
-180 dBc (a, b). Choice: c (cheapest but one case, the only one at
1.92 MS/s, and the gap grows with the NFM channels). In the engine: a
group with a DSP rate above the bank's gets the chain on the SDR stream
in the device threads, beside the bank (221facb; test_sdr_engine 4: NFM
48 k + wide 240 k at 1.92 MS/s looped, levels exact, the other group
-144 dB, rows exact, ASan clean).

A program that takes the band (channels = 0, osmoradio: its own
modulation, IQ at its rate) gets one channel at its frequency on the
backend; its TX IQ is scaled to the channel level (1 / N max) like every
channel. Its DSP rate is what it picks for the SDR rate it is told
(`--sdr-samplerate` of the backend: 240 k at 1.92 MS/s for mono FM).

B210 cable loopback (2026-11-25, `backend_wide.sh`, centre 465.70 MHz,
`--channels 4`, TX 60 / RX 10, 30 s, no phones): nmt 90/92, pocsag
466.230 (six pages), osmoradio TX FM 75 kHz at 465.10 MHz (a 1 kHz tone
from a wave file) and a second osmoradio RX of it, all four on the
backend:

| | NMT | POCSAG | FM received | CPU |
|---|---|---|---|---|
| without the FM programs | 434 frames, 91.1 % | 6 / 6 | - | backend 15 % |
| with TX + RX of broadcast FM | 434 frames, 91.2 % | 6 / 6 | 1 kHz at -9.7 dBFS, SINAD 61.0 dB (5, 15, 25 s) | backend 19 %, osmoradio TX 4 %, RX 3 % |

No ADC clipping, no rows missing or dropped. NMT and POCSAG decode the
same with the FM programs (frames and quality are pass / fail, not a
margin; the margin is the bench below). Reference without the backend:
one osmoradio TX + RX in-process on the B210, same tone, TX 60 / RX 10:
SINAD 61.1 dB (backend 61.0 dB); both likely limited by the audio path,
so this shows no loss, not a margin. Once at start osmoradio logged
`signal_num > signal_buffer_size (7210 > 7200), capping`: its first
tosend is the whole buffer (7200), and radio_tx() sizes the signal buffer
as audio x factor + 10 (linear resampler; + 16 polyphase), a safety
estimate. On the linear path (the default) that capped value is not used:
the count is then taken exactly (samplerate_upsample_output_num), here
1440 audio x 5 (48 k wave, 240 k signal) = 7200, so nothing lost, a false
alarm. Measured offline (`~/.cache/sdrangel-rp-rates/upcount/up.c`: the
same count and upsample calls, tosend = the buffer every call, 20000
calls): 48 k -> 240 k never above tosend; 44.1 k -> 240 k, 32 k -> 240 k
and 48 k -> 480 k (stereo / RDS) one sample above on the first call only
(7201, 14401). There radio_tx() writes one IQ sample past sendbuff
(main.c, buffer_size x 2 floats): a heap overrun of 8 bytes once at
start. Fixed: radio_tx() takes exactly the audio the resampler needs for
the requested signal count from its state (linear:
samplerate_upsample_input_num(); polyphase: the new
polyphase_input_exact(), output limit = the request) and returns exactly
the request; the estimate and its cap are gone. Harness
`~/.cache/sdrangel-rp-rates/txfix` (the real radio.c, no SDR, ASan +
UBSan, sendbuff exactly buffer_size x 2 as in main.c; waves 48 / 44.1 /
32 k to 240 k, 48 k to 480 k stereo; requests full buffer, random, 1 - 12):
before, ASan heap-buffer-overflow on sendbuff at 44.1 k, 32 k and 480 k;
the polyphase path gave more than asked on every call that was not the
whole buffer and, at the whole buffer, dropped 2 audio samples per call
(the stream depends on how it is asked for). After: no ASan report, never
more than asked, the same stream for full, random and 1 - 12 sample
requests on both paths. Linear path with the test tone: bit-identical to
before (full and random, 240 k and 480 k). A wave file is read ahead by a
thread, so harness runs faster than real time are not repeatable: the
A/B uses the test tone.

The shipped engine path in the bench (path e: the 48 k bank and the wide
group on its chain, `bench_wide.c`, `KINDS=ce`): CPU as path c (1.92 M /
240 k / 4 NFM 5.7 / 5.8 %, 9.6 M / 480 k / 16 NFM 27.6 / 27.3 %), the same
SINAD, the wide TX in the NFM channels -130 to -180 dBc. Close spacing as
on the radio (2 NFM at -450 kHz, the wide carrier at -600 kHz, +20 dB,
137.5 kHz from the nearer NFM channel): NFM SINAD 30.5 dB with and
without it.

osmoradio on the backend takes its IQ rate from `--sdr-samplerate` (the
backend's SDR rate) or `--channelizer-rate`; without them it is `-s`
(100 k), too narrow for 75 kHz FM: it says so at start. Its IQ is at most
1 (FM 1, AM bias + gain <= 1), so the 1 / N scaling keeps the sum in range.

## Several broadcast stations (multi-station osmoradio, 2026-11-25)

Today one osmoradio is one band channel; several stations are several
osmoradio processes on the backend (each its own group at its rate, the
wide ones on the chain, at most 4 chain channels per direction on the
whole backend). One osmoradio with several stations (FM wide, AM, NFM:
different rates) was postponed; it needs several groups per program
(sdr_client_open and sdr_engine_group_add take one rate) and an
in-process path with N IQ channels through the engine (channels = 0
bypasses it today).

The chain cost is per channel; for several wide channels a bank made for
the wide rate. Bench `~/.cache/sdrangel-rp-rates/bench/bench_nwide.c`
(CPU only, no device, one thread, this PC, % of a core RX / TX; channels
400 kHz apart; quality as in bench_wide, the same primitives):

| SDR | wide | stations | chain (one per station) | one bank for the wide rate |
|---|---|---|---|---|
| 9.6 M | 240 k | 1 | 8.9 / 8.8 | 12.2 / 13.8 |
| 9.6 M | 240 k | 2 | 18.1 / 18.0 | 15.7 / 17.4 |
| 9.6 M | 240 k | 4 | 36.4 / 36.3 | 19.0 / 18.4 |
| 9.6 M | 240 k | 8 | 72.9 / 74.8 | 28.5 / 27.3 |
| 9.6 M | 480 k | 1 | 10.1 / 10.7 | 15.0 / 17.1 |
| 9.6 M | 480 k | 2 | 20.2 / 20.5 | 19.1 / 21.0 |
| 9.6 M | 480 k | 4 | 40.5 / 42.0 | 29.2 / 30.2 |
| 9.6 M | 480 k | 8 | 82.2 / 85.4 | 49.0 / 46.6 |
| 3.84 M | 240 k | 1 | 3.5 / 3.7 | 6.4 / 7.4 |
| 3.84 M | 240 k | 2 | 7.2 / 7.9 | 8.5 / 9.5 |
| 3.84 M | 240 k | 4 | 15.7 / 15.8 | 12.8 / 13.3 |

The chain is linear (about 9 % per station at 9.6 MS/s); the bank wins
from 2 (240 k at 9.6 M) to 3 stations.

**Re-measured 2026-11-29** (`bench_nwide2.c`, the same bench plus the
shared first stage of 15fbdb4 and a spacing; results in `nwide2.txt`). The
chain's RX is cheaper now than in the table above (5.5 % for one station
at 9.6 MS/s, 240 k); TX is unchanged:

| SDR | wide | stations | chain | wide bank | shared stage (RX only) |
|---|---|---|---|---|---|
| 9.6 M | 240 k | 1 | 5.5 / 8.9 | 12.0 / 13.1 | 5.9 |
| 9.6 M | 240 k | 2 | 13.5 / 17.9 | 15.5 / 16.1 | 9.6 |
| 9.6 M | 240 k | 3 | 19.3 / 26.7 | 16.4 / 16.2 | 14.0 |
| 9.6 M | 240 k | 4 | 28.3 / 35.9 | 18.8 / 18.3 | 16.5 |
| 9.6 M | 240 k | 8 | 57.8 / 72.8 | 27.5 / 26.1 | refused |
| 9.6 M | 480 k | 3 | 22.9 / 30.9 | 23.2 / 24.6 | 15.9 |
| 4.8 M | 240 k | 3 | 11.3 / 15.2 | 11.7 / 11.9 | 10.3 |
| 4.8 M | 480 k | 3 | 13.3 / 18.1 | 20.9 / 20.7 | 12.0 |
| 3.84 M | 240 k | 3 | 7.7 / 11.0 | 9.6 / 10.8 | 7.0 |
| 3.84 M | 240 k | 4 | 10.9 / 14.6 | 11.1 / 12.8 | 8.8 |

Stations 400 kHz apart. With 1 MHz spacing the shared stage costs more:
22.9 for 4 stations, so the bank wins there.

**What osmoradio does (slice 6, docs/RADIO-STATIONS.md):** one bank made
for the widest station carries every station, the narrow ones through
their resampler. NFM keeps its quality on it (bench_wide path a: SINAD
30.5 dB on both). It is used when there are at least 3 wide stations in
one direction and the SDR rate is at least 20 times the widest station's
rate. It is also used with more wide stations than the chain takes (4 per
direction), if a bank fits. Otherwise the 48 k bank plus the chain, as
before. A second bank beside the 48 k one (path b) costs more than one
wide bank with few narrow stations (bench_wide), so it is not built. The
shared stage is left to recalibrate: it is receive only, and saves a few
% only for stations close together. On the backend the operator gives the
same with `osmo-sdr-backend --dsp-rate 480000`.

## Open

- The backend has no IQ / spectrum display (no terminal UI); a status
  interface would carry them (docs/HEADLESS.md step 4).
- The backend's centres are the operator's: a client warns when a
  channel covers one (DC, LO leakage).

- Paging channel (NMT, ...): a second TX channel of the same program that
  carries the switched channel; registered as an ordinary TX channel.
- rpitx stays outside (makes its own carrier).
- Names: `osmo-sdr-backend`? Option names.
