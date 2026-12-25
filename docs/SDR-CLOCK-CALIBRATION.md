# SDR clock and calibration: what we know, what to do

Written 2026-11-27 so the research survives. Two topics:
- **A. Calibration**: recalibrate, GSM and LTE towers as the frequency reference.
- **B. Time and clock monitoring**: the clock status, the drift measurement, and correction.

Afterwards, A and B get merged, then the `ermes` branch goes back to the osmocom-refactor session.

Repo: `~/projects/osmocom-analog-ermes`, branch `ermes`. Build: `~/.cache/sdrangel-rp-ermes/build`.

## Data points (B210 serial 30AA038, USB 3, UHD 4.8, RX2, warm)

### Against GSM towers (the real reference)

| Measurement | Internal TCXO | External ref ("built-in GPS") | RTL-SDR (R820T TCXO) |
|---|---|---|---|
| kalibrate-uhd/-rtl, GSM-900 ch 76 | +4.168 kHz = 4.39 ppm slow (±6 Hz) | +14.023 kHz = 14.76 ppm slow | +312 Hz = -0.33 ppm |
| recalibrate (af61683), ch 76 / 103 / 49 | 4.392 / 4.389 / 4.471 ppm | 14.761 ppm (ch 76) | not run |
| recalibrate, GSM-1800 ch 715 | 4.403 ppm | - | - |
| recalibrate --band 900, 2026-12-19 17:47 (log ~/.cache/sdrangel-rp-mobitex/calib/b210-1747.log, rtl-1748.log) | 4.364 ppm (2 towers agree: 4.366 / 4.362; a third 4.077, not stored) | - | -0.76 / -1.00 ppm on 2 towers, disagree, no value (cold RTL) |
| Error at 169.625 MHz (ERMES ch 9) | ≈ -745 Hz (the standard allows ±200 Hz) | ≈ -2.5 kHz | ≈ -56 Hz |

- **Towers, all confirmed by their decoded ID:**

  | Band | Channel | BSIC | Operator | LAC / CI |
  |---|---|---|---|---|
  | GSM-900 | 76 | b1 | A | L1 / C1 |
  | GSM-900 | 103 | b2 | B | L2 / C2 |
  | GSM-900 | 49 (weak, σ 11 Hz) | b3 | C | L3 / C3 |
  | GSM-1800 | 715 | b4 | A | L1 / C4 |

  - Identities are masked here (they locate the bench): operators A/B/C, LAC L1–L3, cell IDs C1–C4, BSIC b1–b4. Equal labels mean equal values.
  - Ch 100 (+36 kHz, σ 375 Hz) is no cell, and is rejected automatically.
  - One country, three operators; all agree.
- **LTE (own decoder, intermediate result, 2026-11-27 23:30; B210 internal, 0.15 s captures at 30.72 MS/s):**
  - **Cells, all MIB-confirmed** (12–15 good decodes each, SFN consistent):
    - band 8: 3575, 3676;
    - band 3: 1275, 1500;
    - band 1: 125, 499;
    - band 40: 39300;
    - band 7: 3025.
  - **They give +4.420 to +4.423 ppm.** GSM gives 4.39–4.405, so 0.02–0.03 ppm apart, within the towers' tolerance.
  - **39498** (band 40, the same PCI p4 as 39300, SINR -2.6 dB, +4.4675 ppm) is suspect as a duplicate or edge alias; it's being checked.
  - **Band 20** (780/806) is empty here.
  - The RTL CellSearch missed the band 8 cells.
  - **CPU** is 51–105 % of real time per EARFCN offline: too high, to come down via the bank.
  - Files: `~/.cache/sdrangel-rp-ermes/lte/scan/`.
- **The external reference is the bad one.** It runs 14.8 ppm slow, against 4.4 ppm for the internal oscillator, even though `ref_locked` = 1: the PLL follows its input, which says nothing about whether the input is right.
  - UHD sees no GPSDO: the only sensor is `ref_locked`, with no `gps_locked`.
  - Debug folder: `~/projects/b210-ref-debug/` (README, evidence, and `fpga/` for the user's code).

### Device time against the PC clocks (ERMES, 5 min runs, TX running)

| Run | Reference | vs CLOCK_MONOTONIC_RAW | vs NTP UTC (timesyncd) |
|---|---|---|---|
| 1 | internal | +40.16 ppm | -4.79 ppm |
| 2 | external | +29.78 ppm | -15.08 ppm |
| 3 | internal | +40.18 ppm | -5.30 ppm |

- **NTP vs the towers:** they agree within 0.3–0.9 ppm after only 5 min. NTP is a usable long-term yardstick, but not a precise one.
- **The PC crystal** is about 45 ppm off; that's raw vs NTP.
- **The internal-to-external difference** is 10.2–10.4 ppm by all three methods. The methods are consistent.
- **The temperature dependence is unknown.** All values are from a warm device; a cold-start series is still to do.

### Tools

| Tool | What it does | Notes |
|---|---|---|
| `~/.cache/sdrangel-rp-kal/kalibrate-uhd/src/kal` | GSM offset with the B210 | `-s GSM900 -g 85 -A 1` to scan, `-c 76 -b GSM900 -g 85 -A 1 [-x]` to measure. Slow, several minutes per band |
| `~/.cache/sdrangel-rp-kal/kalibrate-rtl/src/kal` | GSM offset with the RTL | `-c 76 -b GSM900 -g 40` |
| `~/.cache/sdrangel-rp-kal/LTE-Cell-Scanner-jx/build/src/CellSearch` | LTE cell search, RTL | AGPL-3, so don't copy its code |
| recalibrate | our own, about 12 s per tower | `--sdr-uhd --band 900 --arfcn 76 --sdr-rx-gain 50 --sdr-rx-antenna RX2` |

## A. Calibration (recalibrate): plan and state

### Done

- **af61683, `src/libcalibrate/gsm_sch.c`:** our own SCH/BCCH decoder, no libraries.
  - A tower is confirmed by 2 or more SCH decodes with the same BSIC and frame numbers that advance correctly, plus SI3.
  - The decoder costs about 0.6 % of a core.
  - The confidence metric was fixed, and the trimmed-mean pairing bug too.

### Problems in the old frame

The old frame is to be rewritten; the measurement modules stay.
- **It bypasses libsdr:** direct `uhd_open`/`uhd_receive`/`soapy_*` calls. That causes an RX overflow (about 25 ms) at the start and at each phase-2 reader start, and libsdr's options and gap handling are skipped.
- **Two channelizer paths:** `channelizer_rx_init` per ARFCN, plus a separate polyphase path (`--channelizer`).
- **Fixed 1 MHz rate,** GSM only, no CPU measurement.
- **Slow scan:** a full GSM-900 scan takes 40 s, because it probes 53 channels one after another.
- **Dead code:** `calibrate_sdr.c` is not built.

### Decision (advisor)

Rewrite the frame and keep the proven modules: `fcch_detect.c`, `gsm_sch.c`, `gsm_bands.c` and the offset statistics. Do it in slices, each compared old vs new on ARFCN 76, 103 and 715.

1. **I/O swap only**: `sdr_open(channels = 0)`, `sdr_read`, `sdr_set_rx_frequency`. Delete `calibrate_sdr.c`. **DONE, 80145d8.**
   - **Result:** ppm within 0.003 of old on all runs. 76: 4.395, 103: 4.392, 715: 4.404, external: 14.765, `--sdr-ppm 4.4` residual 0.011.
   - **Overflow/gap lines:** 0 new vs 2–4 per old run. Logs in `~/.cache/sdrangel-rp-ermes/calib-runs/`; old binary at `~/.cache/sdrangel-rp-ermes/recalibrate.old`.
   - **Overflow cause:** recalibrate's own pauses with nothing read: 84–88 ms of filter and channel setup at the start of phase 2 (`calibrate.c` about 1712–1751), and 121 ms from start to the first read on 1800. The B210 buffers about 60 ms, so the excess was lost. libsdr's read thread drains the device meanwhile (0.8 s ring). **Not a libsdr or refactor bug.**
   - **CPU +20–25 %** (1.46 → 1.80 s per 11 s run). Cause not measured; the read thread copies, and the band channelizer runs with no stage. Slice 2 must find and remove it (perf), per [[cpu-budget-perf]].
   - **Open for slice 2:**
     - The flush after a retune: the backlog is now kept in the ring, so after a band change (121 ms) the first samples may be from before the LO settled. Drop by device time, or by a count from the retune.
     - ARFCN 103 reads +2.4 Hz vs old, consistently (0.003 ppm, unexplained).
   - **RTL via Soapy:** old 0 of 50 measurements; new -0.401 ppm in 71 s, confirmed (kalibrate-rtl -0.33). One run only.
   - Pass: ppm within 0.02 of the old binary, and **zero** RX overflow or gap lines.
   - If the overflow stays, it's a libsdr bug (read thread / `uhd_receive`), to fix in libsdr. Until this slice proves otherwise, don't claim it is "not the refactor".
   - Check that the upconverter is applied exactly once.
   - `--sdr-ppm` must not leak into the measurement: measure the raw error, or report the result as a residual.
   - The band's shift off DC must not bias the offset.
2. **New scan and selection, auto mode.**
   - **Rate:** the SDR layer picks it (device rates, USB with margin).
   - **Channels:** as many per window as the CPU budget allows (default half a core, with the cost per channel measured in the first second). Windows one after another over the reachable bands.
   - **Order:** FFT power rank, then FCCH on the top N, with SCH as the arbiter.
   - **Stop:** after 3 agreeing confirmed towers.
   - **Options:** `--band all|list`, `--channels auto|N`, `--cpu %`, `--sdr-samplerate`, `--towers N`, `--full`.
   - **Delete:** the polyphase path and the debug-family code. The SCH confirmation replaces most of the pre-validation heuristics.
   - **Output:** the ppm result, plus per tower its ID, offset, and level in dBFS (no fake dBm unless the gain is calibrated) with SNR. No confidence percentage: confirmed IDs plus agreeing towers are the confidence. On disagreement, show the spread.
   - **Measure** time to a confirmed result and CPU, old vs new.
   - **DONE 2026-11-28:** commits e51b83a, d098423, f29423b, 24b38ff, ef00f4e, f2b73d4, 7f2b980, 64e4346. Work files are in `~/.cache/sdrangel-rp-ermes/s2/`: `stats.txt`, `runs/`, `bench/`, and the patches.
   - **CPU of slice 1, the cause (perf, old vs s1):** s1 had +0.85 G cycles per run on ARFCN 76.
     - The band channelizer with nothing to do (NCO, copies): about 0.19 s.
     - The read thread's per-sample ring copy with a modulo: about 0.10 s.
     - The IQ level counters: about 0.05 s.
     - calibrate.c's own second ring and reader thread (iqringbuf).
   - **The fix, and what each part saves** (instructions / cycles, mean of 2):
     - libsdr passes the band through (sdr_rate = dsp_rate, no shift): -0.36 G / -0.13 G.
     - The ring copy as memcpy: -0.31 G / -0.26 G.
     - The IQ counters off in recalibrate (`--sdr-iq-status on` turns them back on): -0.47 G / -0.12 G.
     - libchannelizer skips the NCO for a centred channel (bit-exact, tested): -0.06 G / about 0.
     - No second ring.
     - **Total:** 5.95 G / 3.58 G old, 7.02 / 4.43 s1, 5.46 / 3.41 new.
     - getrusage CPU is not a usable yardstick here: the same binary gave 0.9 s and 1.8 s, because the clock went between 1.9 and 4 GHz (`powersave`). Compare cycles and instructions.
   - **Flush after a retune:** `sdr_rx_settle()` in libsdr. It drops the ring until 50 ms after the retune returned.
     - Measured on the B210 (`s2/retune_latency_trace.log`): a retune within a band takes 3 ms, to another band 100–120 ms. For as long as the call takes, the B210 delivers exact zeros (no gap reported). The new frequency is in the ring 1–3 ms after the return, and settles in 2.5 ms.
   - **Auto mode:**
     - **Rate:** `sdr_rx_widest_rate()` (device range, USB speed of that device from sysfs, half of the practical throughput), no wider than the band, and a per-device table entry in main.c. The B210 gets at most 8 MS/s for the CPU: at 16 MS/s the reading took 17–20 % and one channel 17 %, so only 1 channel per window fitted.
     - **Usable part per device** (SDR-FRONTENDS.md): B210 ±0.40, RTL ±0.85 MHz, Lime ±0.30, unknown ±0.35. The window centre is on the half-channel grid, so no carrier is within 100 kHz of the DC.
     - **Channels:** separated by libsdr's engine: the bank from 4 channels, the chain below (chain-only engine added to libsdr). The cost per channel and of the reading is measured in the first second. The budget (`--cpu`, 50 %) covers the whole program with 15 % kept free.
     - **Stop:** 3 confirmed towers within 0.1 ppm of the median.
     - **Output:** one line per carrier. JSON has the same fields.
     - **Deleted:** the polyphase path and the pre-validation and family code.
   - **Bench (one 10 s capture, 16 MS/s, offline), CPU of the separation:**
     - Chain at 16 MS/s: 13.4 % per channel.
     - Bank at 16 MS/s: 15 % plus 6.5 % per channel (1 / 5 / 10 / 20 channels: 21 / 45 / 82 / 151 % vs 13 / 67 / 135 / 286 %).
     - At 8 MS/s: chain 7.3 % per channel, bank 10.5 % plus 4.5 % per channel.
     - Offsets bank vs chain on 76 / 103: within 0.0005 ppm.
     - In the bank, the tail's rational resampler costs 27 % of a band-900 run (`resamp_process`), the bank 21 %, the FCCH detectors 12 %, and SCH/BCCH below 1 %.
   - **Results:** one interleaved loop, old, s1 and HEAD f2b73d4. B210, RX2, gain 50, auto rate (8 MS/s for bands, 1 MS/s for one ARFCN). 0 overflow/gap lines in every HEAD run, also under `perf record`. Time: to the result. CPU: getrusage, with cycles from `perf stat`.

     | Run | old ppm, time, CPU, cycles | s1 ppm, time, CPU, cycles | HEAD ppm, time, CPU, cycles |
     |---|---|---|---|
     | ARFCN 76 | 4.397, 10.9 s, 1.56 s, 3.55 G | 4.398, 11.1 s, 1.99 s, 4.48 G | 4.396, 4.9 s, 1.38 s, 3.06 G |
     | ARFCN 103 | 4.387, 10.9 s, 1.58 s, 3.52 G | 4.388, 11.4 s, 2.00 s, 4.63 G | 4.391, 5.0 s, 1.45 s, 3.11 G |
     | ARFCN 715 | 4.409, 23.5 s, 2.98 s, 5.67 G | 4.409, 23.7 s, 3.84 s, 7.43 G | 4.409, 5.4 s, 1.47 s, 3.18 G |
     | --band 900 | 4.397 (1 carrier), 15.1 s, 2.59 s, 5.32 G | 4.396, 26.2 s, 6.62 s, 12.5 G | 4.394 (3 towers agree), 5.3 s, 2.90 s, 10.9 G |
     | --band 1800 | 4.419 (1 carrier), 54.5 s, 7.40 s, 16.4 G | 4.407, 33.4 s, 6.69 s, 12.8 G | 4.413 (2 agree, "only 2 of 3"), 47.0 s, 17.0 s, 68.2 G |
     | --band 900 --full | – | – | 4.402 (5 agree, 49 flagged), 32.9 s, 13.0 s, 52.7 G |
     | --band 900 -j | – | – | valid JSON, 18.9 s |
     | RTL ARFCN 76, now | – | -0.895, 11.4 s | -1.082 (1.024 MS/s, 5.5 s); -0.975 (1 MS/s, 4.9 s) |

   - **Band scans cost more CPU than old** (decided, see the user's go below). One ARFCN is faster and cheaper. A band gets 3 towers instead of 1, about 3× faster on 900, at 2× (900) to 4× (1800) the cycles.
     - On 1800 most of it goes to weak carriers without a BCCH, 1–2 per window on the chain (`perf`: chain channelizer 50 %, FCCH 9 %).
     - The budget at 50 % of a core including the reading gives 3 channels per window at 8 MS/s.

   - **ARFCN 49** (operator C, BSIC b3, LAC L3, CI C3) reads 4.42–5.43 ppm through the day, the same in every window position (tested at -3.1, -2.5, -0.1 and +3.1 MHz). The tower itself is off and drifting, and is flagged as disagreeing. A channelizer test with a synthetic tone at -3.1 MHz is exact.
   - **ARFCN 103, +2.4 Hz vs old:** this channel's FCCH offsets have σ 4–9 Hz and an outlier family about -1.6 kHz off (the bench: plain mean 4087 Hz, trimmed 4197 Hz). 2.4 Hz is about 1.6 standard errors, and new runs among themselves spread ±3 Hz. That is estimator noise on a noisy channel, not a tuning error. Both paths tune exactly to 955.600000 MHz (UHD log).
   - **Overflows at 16 and 32 MS/s** (instrumented, then the instrumentation removed; patch in `s2/overflow_trace.patch`):
     1. The read thread's idle sleep was the `sdr_open` interval of 1 ms. UHD's receive buffer, computed from UHD's B200 defaults (not read back), is 16 × 2040 samples: 2.0 ms at 16 MS/s, 1.0 ms at 32 MS/s. **Fixed:** recalibrate passes half a packet as the interval.
     2. At 32 MS/s a single `uhd_receive()` (timeout 0) sometimes blocks 1.12–1.16 ms inside UHD:
        - The ring was nearly empty, there were no page faults, and only a few involuntary switches.
        - The next call reports the overflow.
        - Seen only with the processing running: 1, 3 and 1 overflows in three `--band 1800` runs of 40–109 s.
        - Not seen reading only (2 × 20 s), and not under `perf record`.
        - At 16 MS/s the 2 ms buffer covers it: 0 overflows in every run after fix 1.
        - **Not explained:** one forced 32 MS/s ARFCN 76 run with fix 1 (`a3_rate32000000`, untraced) had 329 overflow/gap lines; the traced binary did not reproduce it. A candidate is processing slower than real time, the ring filling up; that is not shown.
     - **DONE (user's go, 7f2b980):** `num_recv_frames` for 100 ms at the rate, at most 1024, only from 32 on, RX only, user device args win.
       - **RX latency** (device time now minus the device time of the last sample received, every 0.2 s): unchanged.
         - ARFCN 76 at 1 MS/s: 0.76–1.05 ms mean with 16 frames, 0.76–0.93 ms with 50.
         - ERMES on air (`-k 9`, 960 kS/s, 45 s, TX+RX loopback): 0.70 ms with 16 frames, 0.67 ms with 48.
       - **TX advance:** 47.9 ms in both. 54 and 55 batches decoded, no fault lines.
       - The read-thread interval rule stays per program (recalibrate passes its own). libsdr is unchanged there: at ERMES's 960 kS/s the rule gives the same 1 ms, and above 1 MS/s it would add wakeups not measured for the other programs.
       - Priority and pinning: not done.
   - **Band-scan CPU, the user's go (7f2b980, 64e4346):**
     - **Bank tail:** a halfband instead of the rational resampler where the bin rate is 4 × the DSP rate. Same band edges, 105 dB. Worst alias -122/-116 dB against -106/-104 dB with the resampler. Separation at 10 channels, 8 MS/s: 55.4 → 49.7 % of a core. Other rates keep the resampler, and `test_sdr_engine` output is identical.
     - **Weak carriers:** a carrier ends when its first 5 FCCH have a mean SNR below 10 dB (confirmed ones: 12.7–14 dB, carriers without a BCCH: 6.5–8.4 dB). After 8 carriers in a row without a confirmed one, the band's weaker rest is left out; `--full` measures all. A carrier with 20 offsets after 6 s ends.
     - **Rate:** no fixed cap. The SDR opens at the widest rate the device and bus carry, and the first window is a 1 s probe that measures the reading, separation and detection apart. Then the widest rate getting at least 3/4 of the most carriers per window is chosen, and the SDR is reopened at it (about 3 s on the B210). The B210 opens at 16 MS/s (900) or 32 MS/s (1800) and chooses 8 MS/s.
     - **Windows** are centred for the strongest carriers not yet measured.
     - **Results** (ppm / time / cycles), old → HEAD 64e4346:

       | Run | old | HEAD 64e4346 |
       |---|---|---|
       | ARFCN 76 | 4.397 / 10.9 s / 3.5 G | 4.392 / 4.9 s / 3.1 G |
       | ARFCN 103 | 4.387 / 10.9 s / 3.5 G | 4.374 / 5.2 s / 3.2 G |
       | ARFCN 715 | 4.409 / 23.5 s / 5.7 G | 4.402 / 5.1 s / 3.2 G |
       | `--band 900` | 4.397 (1 carrier) / 15.1 s / 5.3 G | 4.389 and 4.387 (4 and 3 towers) / 16.6 and 11.0 s / 25 and 17 G |
       | `--band 1800` | 4.419 (1 carrier) / 54.5 s / 16.4 G | 4.405 (2 towers) / 38.6 and 26.5 s / 62 and 40 G |
       | `--band 900 --full` | – | 5 towers / 53 s / 78 G |

       0 overflow/gap lines throughout.
   - **Open:**
     - Band scans still cost 3–4× old's cycles, for 2–4 towers instead of 1. The 900 start costs about 5 s: the scan, a 1 s probe at 16 MS/s, and the reopen of about 3 s. Changing the rate without a reopen would need a libsdr rate call.
     - **A per-channel DSP rate below 500 k: tried 2026-11-28, does not pay, not committed.**
       - **Method:** offline, one 12 s capture at 8 MS/s around 952.5 MHz with ARFCNs 76, 99 and 103 (the capture is deleted). `s2/bench/bench_rate.c` runs libsdr's engine plus fcch_detect and gsm_sch as recalibrate does.

         | DSP rate | Chain, 3 channels: separation / detection per channel | Bank, 4 channels: separation | 76 / 99 / 103 ppm (sd Hz) | SCH good / BCCH good |
         |---|---|---|---|---|
         | 500 k | 22.9 % / 2.5 % | 23.9 % | 4.4140 / 4.4100 / 4.4052 (1.8 / 2.9 / 9.3) | 240–249 / 48–50, all confirmed |
         | 400 k | 25.1 % / 2.4 % | 22.9 % | 4.4193 / 4.4137 / 4.4127 (2.3 / 3.6 / 10.1) | 244–249 / 49–50 |
         | 320 k | 23.8 % / 2.4 % | 21.0 % | 4.4185 / 4.4066 / 4.4076 (2.2 / 6.6 / 12.9) | 249 / 50 |
         | 300 k | 23.2 % / 2.3 % | – | 103 breaks: 1.15 ppm, sd 4.4 kHz | 233 / 47 |
         | 280 k | 22.9 % / 2.1 % | – | 103 not decoded at all | 0 / 0 |

       - **Cycles of the whole bench**, 500 k → 320 k: bank 18.9 → 17.1 G (-10 %), chain 17.9 → 17.9 G (0 %).
       - **Why it does not pay:**
         - The cost is at the SDR rate (the NCO and first halfbands, and the bank), not at the DSP rate.
         - Detection barely changes (2.5 → 2.1 % per channel).
         - recalibrate mostly runs the chain with 3 channels.
         - The spread grows (99: sd 3.0 → 6.6 Hz at 320 k), and below 320 k 103 fails.
     - **RTL is mostly drift:** s1 read -0.40 yesterday and -0.895 today; HEAD reads -0.975 to -1.08 today, 0.1–0.2 ppm from s1 (one run each). The confirmed offset is not verified against kalibrate-rtl today.
     - The generic-code inventory (what moves to libsdr) is in the slice 2 report.
3. + 4. **DONE 2026-11-28 (99ebf58; CPU 32e12f8; candidate fix 910f166).** Work files are in `~/.cache/sdrangel-rp-ermes/s3/`: `stats.txt`, `runs/`, `bench/`, `fake/`, and the prototypes `p6.py` and `pssw.py`.
   - **Bands:**
     - GSM from TS 45.005 Table 2-2: 450, 480, 750, 850, P-, E- and R-900, 1800 and 1900. The old E-GSM mapping put ARFCN 975 at 925.0 MHz; it is 925.2. GSM 750 has no fixed numbering, so it uses 438–511.
     - LTE: every band in `lte_bands`.
     - `--band` takes a comma list: `900,lte3`, `gsm`, `lte`, `all`.
     - **Reach** comes from `sdr_query_caps` plus the upconverter:
       - A band given by name that is out of reach is refused with both ranges, e.g. RTL `--band 1900`: "PCS-1900 (1930.2-1989.8 MHz) is out of reach: the device receives 24.0-1764.0 MHz"; `lte7` the same.
       - `all` skips such bands and logs each one ("34 bands ... skipped" on the RTL).
       - A band partly in reach is cut to the part in reach.
       - No usable rate (one GSM channel needs ±300 kHz, one LTE carrier ±600 kHz) is an error.
   - **One spectrum per run.**
     - 25 kHz cells, each from the scan step nearest to it, with the DC strip (±10 kHz) left out.
     - At least 20 ms averaged per step (for PSS/SSS/PBCH).
     - Step centres sit 50 kHz off the 100 kHz raster.
     - Overlapping bands, and GSM and LTE, scan it once.
   - **LTE candidates.**
     - **Rank:** the median of the centre 6 RB cells per EARFCN. A median, so a GSM carrier doesn't lift it. Then the local peaks (±5 EARFCNs, at least 2 dB above the 10th-percentile floor), plus the middle of any flat top wider than 2 MHz (loaded carriers).
     - **Measure** (910f166): each peak with 4 EARFCNs: the peak, its two neighbours, and the one 2 off on the side the top extends to. On a loaded carrier the peak lands up to 2 EARFCNs from the centre (band 3: peak 1498, cell 1500). The chain holds 4, and no bank fits 1.92 MS/s channels (`sdr_engine_bins` 0 at 3.84–15.36 MS/s).
     - **Rule from the captures:** an idle cell shows up as a 1 MHz block (its centre 6 RB), a loaded one as a flat block.
     - **Rejected:** a DC-subcarrier notch detector (false dips, missed the weak cells) and a wideband differential PSS. A ZC sequence differentiates to a pure tone, so that detector has no frequency selectivity and missed 5 of 9 cells.
   - **LTE windows.**
     - One peak's EARFCNs are cut out at 1.92 MS/s on libsdr's engine, one `lte_cell` each.
     - The LO sits 750 kHz off the carrier where the rate allows. On the RTL it sits on the carrier's empty DC subcarrier.
     - Channel starts are staggered by 30 ms, so searches don't coincide.
     - A cell counts when its MIB confirms it.
     - Once any tower is confirmed, the search is ±(1.5 ppm + 2 kHz) around its ppm; before that, ±20 ppm (at most 40 kHz). An empty window then takes 0.2 s.
     - A cell with `cfo_alias_margin` < 3 counts 0.25 in the mean and not as a tower.
     - A band ends after 16 peaks in a row without a confirmed cell (910f166; 6 before). The power rank is weak: UMTS and loaded carriers outrank idle cells, and it moves run to run with the traffic. 1500 came 4th in one run and 10th in another; on the RTL, 3575 came 7th.
     - An EARFCN is searched once per run, even where bands overlap (1 in 65, 7 in 41).
   - **Rates.**
     - With LTE in the run, rates are 1.92 MS/s × 2^k, so LTE needs no resampler. Separation at 7.68 MS/s costs 2.79 G cycles per 10 s of signal, against 5.07 G at 8 MS/s. GSM then runs at 480 kS/s per channel.
     - The RTL runs at 1.92 MS/s.
     - An LTE-only run scans at the widest rate (30.72 MS/s on the B210), then reopens at ≤ 8 MS/s.
   - **RTL:** the result is the LTE frame-timing ppm, marked "(timing)" and explained in the output (section E). `--sdr-ppm` is subtracted from it, because it is a whole-crystal figure.
   - **Output:** one line per LTE cell: band, EARFCN, MHz, PCI, FDD/TDD, bandwidth, ports, offset Hz, ppm, RSRP dBFS / RSRQ / SINR. JSON has the same fields, plus `system`, `ppm_from`, `carrier_ppm`, `timing_ppm`, `alias_margin` and `weight`.
   - **Results** (B210 RX2 gain 50 internal, RTL gain 40; cycles from `perf stat`; 0 overflow/gap lines in every run):

     | Run | Result | Time / CPU / cycles |
     |---|---|---|
     | Run (binary) | Result | Time / CPU / cycles |
     |---|---|---|
     | B210 `--band all --towers 20` (32e12f8: 3 EARFCNs per peak, cut 6) | 4.421 ppm, **11 towers within 0.024**: GSM 76, 1018 (E-GSM), 122, 99 at 4.410–4.412; DCS 715, 868, 514 at 4.420–4.435; LTE 3/1500, 1/250 (new: PCI p7, 10 MHz), 8/3575, 8/3676, all four at 4.427 | 200 s / 85 s (42.7 %) / 343 G; 406 LTE windows. Not rerun with 910f166 (more windows per band) |
     | B210 `--band lte3` (910f166) | 4.425 ppm, EARFCN 1500 PCI p4, 100 RB, alias margin 6.5 | 12.4 s / 9.4 s (**76 %**) / 38.0 G. The 32e12f8 binary missed it (peak 1498, cut 6) |
     | B210 `--band lte1,lte7,lte40 --full` (32e12f8) | 4.426 ppm: only EARFCN 125 (PCI p5, 15 MHz) | 31.8 s / 25.8 s (81 %) / 110 G |
     | B210 `--band 1900` (32e12f8) | clean "no confirmed tower": 6 carriers above the floor, none with FCCH | 17.5 s / 6.9 s / 25.2 G |
     | B210 `--band 900 --arfcn 76` (32e12f8) | 4.403 ppm | 4.6 s / 2.0 s / 4.4 G |
     | B210 `--band 900,lte8 -j` (32e12f8) | valid JSON; 3 GSM towers 4.393–4.407 (stops at 3) | 10.9 s / 18.8 G |
     | RTL `--band lte8` (99ebf58, 2.56 MS/s) | -0.995 ppm (timing ± 0.020), 3575; carrier -1.081 | 8.2 s / 3.6 s / 13.2 G |
     | RTL `--band lte8` (910f166, 1.92 MS/s) | -0.403 ppm (timing), 3575; carrier -0.455 | 13.3 s / 6.0 s / 23.8 G |
     | RTL, about 10 min later: `--arfcn 76`; `lte8` at 2.56 MS/s | GSM 76 carrier -0.591; LTE 3575 / 3676 timing -0.299 / -0.301 (± 0.020 / 0.009), carrier -0.465 / -0.389 | 5.4 s; 12.6 s |
     | RTL `--band 1900`, `--band lte7` | refused, 1.3 s; `--band all`: "34 bands out of the device's reach (24.0-1764.0 MHz) skipped", each listed | – |

     - **The RTL moved by about 0.6 ppm within about 1.5 h:** timing -1.0 → -0.3/-0.4, and GSM 76 carrier -0.98 → -0.59, all together. That is the device (a warm-up or temperature drift), not the method: carrier and timing move together. Between runs minutes apart the timing differs by 0.1 ppm, against a stated ± 0.02. The timing standard error understates the run-to-run spread on the RTL.
     - **LTE windows ignore `--cpu`:** 72–81 % of a core in LTE-only runs. That covers the 30.72 MS/s scan, 4 chains at 7.68 MS/s, and searches without a prior (±20 ppm). GSM runs stay at 33–48 %.

     - Against the earlier data: LTE 4.427 today vs 4.4235–4.4251 on 2026-11-27; GSM 4.410–4.435 vs 4.39–4.41. The whole set drifted up about 0.005–0.02 ppm since then (warm), and they agree with each other to 0.024 ppm.
   - **CPU cut (the user's extra task), 32e12f8:**
     - **perf on `--band 900`:** halfband 27 %, NCO 13 %, FCCH 9 %, channelizer glue 8 %, USB kernel 7 %.
     - **(a) a narrower SDR rate per window, (b) one shared first decimation: not built, not measured.**
       - Windows with 3 carriers span about ±2.9 MHz at 8 MS/s; there the band can't be halved before the channels split.
       - But 3 of the 5 windows on 1800 held only 1–2 carriers, where a narrower rate would pay.
       - (a) needs a rate change without a reopen (a libsdr call; today a reopen costs about 3 s).
       - (b) needs a shared stage in the engine, opt-in so other programs stay bit-exact.
     - **(c), bit-exact, in libchannelizer:**
       - The decimating halfband splits the block by parity and computes two outputs at a time (vector extension), summing in the same order as before.
       - The RX NCO converts the float IQ in its own pass.
       - The NCO itself is the serial phasor chain, latency-bound at about 8 cycles per sample per channel. It can't get faster without changing its numbers, so it is left alone.
     - **Cycles per 10 s of signal, one channel** (`s3/bench/bench_chan.c`, output checksums equal):

       | Separation | Before | After | Change |
       |---|---|---|---|
       | 8 MS/s → 500 k | 3.36 G | 2.71 G | -19 % |
       | 16 MS/s → 500 k | 6.19 G | 5.22 G | -16 % |
       | 7.68 → 1.92 MS/s | 3.78 G | 2.79 G | -26 % |
       | 8 → 1.92 MS/s | 5.81 G | 5.07 G | -13 % |

     - **Checks:** `test_channelizer` and `test_sdr_engine` give the same output. The fake-SDR osmoradio suite (`s3/fake/`) has 0 cases differing.
     - **Whole runs, old → before (64e4346) → after** (towers vary run to run, so per tower):

       | Run | old | before (64e4346) | after |
       |---|---|---|---|
       | `--band 900` | 5.3 G (1 tower) | 14.8 G, 3 towers: 4.9 G per tower, 10.0 s | 22.0 G, 4 towers: 5.5 G per tower, 16.4 s (one window more) |
       | `--band 1800` | 16.4 G | 37.9 G, 2 towers: 19 G per tower, 27.6 s | 25.3 G, 2 towers: 12.6 G per tower, 21.4 s |

       - "After" is 32e12f8: it includes 99ebf58's new scan, which picks a different carrier list (25 vs 20 on 900, 8 vs 12 on 1800). So these whole runs mostly show the scan change, not the libchannelizer change; `--band 900` looks worse per tower for that reason.
       - The bench is the clean figure. A clean whole-run pair (99ebf58 against `s3/fake/old/libchannelizer_old.a`) was not run.
   - **Open:**
     - **Missed LTE cells (the main open point).** Of the 9 known cells, these were not found:
       - band 1 / 499 (also not found with `--full` on 32e12f8);
       - band 7 / 3025 (SINR -2 dB);
       - band 40 / 39300 and 39498 (-2 dB);
       - band 3 / 1275 (-3 dB).

       Band 1 / 125 was found with `--full`, and 1/250 is new.
       - The weak ones sit 2–4 dB above the floor in the 20 ms spectrum. Band 7's windows went to 2646.0 / 2646.3, 1.5 MHz from 2647.5.
       - The 6 RB power rank is the weak link. A sharper rank would help: longer averaging, the 1.08 MHz block's edges, or a cheap PSS pre-check. The `pssw.py` prototype (differential PSS) has no frequency selectivity, so it is not that.
       - `--band all` was not rerun with 910f166's candidate set.
     - **`--band all` takes 200 s:** 406 LTE windows over 69 bands, most of them empty or noise peaks.
     - **Junk in GSM bands:** 450/480/750 are empty here, but each still measures its noise carriers until 8 in a row fail.
     - **The default `--towers 3` stops inside the first band** that gives 3 (GSM-900). So `--band all` reaches LTE only with a higher `--towers` or `--full`.
     - **RTL:** GSM carrier ppm (PLL step) and LTE timing ppm differ by up to about 0.5 ppm, so mixed GSM+LTE runs on the RTL may not agree within 0.1. The GSM side should also use timing (TDMA frame drift); not done.
     - **SIB1/PLMN for LTE:** not done.
     - **The sign of `--sdr-ppm` subtracted from the timing ppm** follows the carrier convention; it is unverified (B.4 is still open).
     - **Halfband work buffers** grow to the block size (50 ms at the SDR rate), allocated in the feeding thread on the first block.
5. **DONE 2026-11-28 (the user's order).** Commits: 15fbdb4 (libsdr), 3f53012 and 9424726 (recalibrate). Work files in `~/.cache/sdrangel-rp-ermes/s3/`: `ab_out.txt`, `gt/`, `coh_c.py`, `fake/rate/`, `bench/bench_shared.c`.
   - **libsdr `sdr_set_rx_rate()`, no reopen.**
     - Scope: a band receiver whose band passes unchanged (channels = 0, DSP rate = SDR rate, no LO offset), RX only, at most the rate it was opened at. Its buffers and UHD's `num_recv_frames` are sized for that rate.
     - Steps: the read thread is stopped, then the stream is stopped and drained. Rate and analog bandwidth are set. On UHD the frequency is set again (the master clock may move); on Soapy, time stamps stay only where ns per sample is an integer. The stream starts again and the ring is emptied; `sdr_rx_settle()` counts from the change.
     - Anything else gets `-ENOTSUP` with the reason.
     - **Time on the B210:** 16 → 8 MS/s 461 ms, 30.72 ↔ 3.84 MS/s 388–461 ms, against about 3 s for a reopen.
     - **Fake-driver test** (`s3/fake/rate/`: the real `sdr.c`, fake UHD and Soapy): 7.68 → 3.84 → 1.92 → 4 → 7.68 MS/s. The tone stays at +300 kHz, its phase is continuous in every read (worst step error 7e-8 rad), the rates and bandwidths come out as set, and a rate above the open's is refused. PASSED for UHD and Soapy.
   - **Engine `sdr_engine_group_add_shared()`, opt-in.**
     - The RX chain channels share the NCO to their middle and the halfbands down to the narrowest rate that holds all of them. Without room it falls back to the plain chain; a bug there (offsets kept relative to the middle) is fixed.
     - **Bench:** 3 GSM channels within ±0.5 MHz at 7.68 MS/s cost 18.3 → 11.7 % of a core, with the same levels and residual.
     - **Checks:** `test_sdr_engine` gives the same output, and the fake-SDR osmoradio suite (engine before vs after) has 0 cases differing.
   - **Window stages, one build, interleaved** (`--window-stage`, cycles; 0 overflow/gap lines in all 12 runs):

     | Run | none | rate | shared |
     |---|---|---|---|
     | `--band 900` | 16.1 / 15.8 G (3 towers, 8.0 s) | 16.4 / 21.6 G | 17.3 / 16.0 G |
     | `--band 1800` | 21.1 / 33.9 G (2 towers) | 13.1 / 57.3 G (the second run: 3 towers, 47 s, another carrier list) | 32.5 / 22.1 G |

     - ppm 4.388–4.399 (900) and 4.410–4.417 (1800); the same towers.
     - On 900 neither stage pays: the windows span the whole usable band.
     - On 1800, rate cut the like-for-like pair by 38 %. The spread between runs is the carrier list, not the stage.
     - **Default: `rate`.** The rate chosen after the cost probe is also changed without a reopen now.
   - **LTE candidates from the 10 ms repetition.**
     - **How:** per scan step, 40 ms more of IQ gives the coherence of X(t) and X(t + 10 ms) per 25 kHz cell. CRS, PSS and SSS repeat every frame across the carrier's occupied width; the centre 6 RB repeat less, because the PBCH changes every frame.
     - **Rules:**
       - Blocks, and block pairs across that centre dip, of an LTE width (15–100 RB, tolerance 0.4–1.1 MHz) give their middle, plus both edges if they are wider than that width.
       - Other blocks give their middle and edges.
       - The power peaks follow.
     - **Two detectors failed first:**
       - Differential PSS: no frequency selectivity.
       - PSS repetition at 5 ms: cells 3575 and 1500 send the PSS alternately, coherence 0.40 at 5 ms against 0.97 at 10 ms.
     - **Today's ground truth** (blind scan, `lte_cell` on every EARFCN of 17 captures of 0.2 s, bands 1/3/7/8/40, at 08:30 EET; captures deleted): 125, 250, 499, 1275, 1500, 3025, 3575, 3676, 39498.
       - Absent against yesterday 23:00: 39300 (but recalibrate found it at 08:37 and 08:45).
       - New: 250 (PCI p7, 10 MHz).
     - **Offline** (`coh_c.py`, the same rules, on the same captures): the coherence alone gives 250, 499, 1500, 3025, 3575, 3676 (6 of 9). 125 (SINR 2.7 dB), 1275 (0 dB) and 39498 (-4.6 dB) barely repeat above the noise.
     - **On air, `--band lte1,lte3,lte7,lte8,lte40 --full`:**
       - 08:37 (3f53012): 9 cells, 8 of the ground truth (not 250) plus 39300. 73.7 s, 76 % of a core (before the CPU limit), 146 windows.
       - 08:45 (9424726): 8 cells, 7 of the ground truth (not 125, 1275) plus 39300. 100.7 s, 51 %, 176 windows.
       - **No false cell:** every cell is MIB-confirmed with the ground truth's PCI.
       - The weak ones (SINR ≤ 3 dB) come and go between runs.
       - 39498 read 4.592 (alias margin 1.8, low weight) and was flagged as disagreeing.
     - **`--band lte3`:** 1500 found, 12.9 s.
   - **LTE inside `--cpu`:** between LTE windows the band idles (ring drained) while its CPU share is above the budget. `--full` LTE went from 76 % to 51 %; `--band lte3` used 61 %, because the 30.72 MS/s scan and the rate changes are not counted.
   - **GSM frame timing** (`gsm_sch`: SCH burst position against frame number, a regression). `--ppm-from carrier|timing`, timing by default on the RTL; in timing mode the SCH runs until 0.02 ppm (10 s at most).
     - **B210:** GSM timing 4.404–4.426 (± 0.02, 101–125 SCH) against carrier 4.406–4.411; LTE 8 timing 4.401. The method holds.
     - **RTL, mixed `--band 900,lte8`:** GSM timing -1.08 / -0.99 against LTE timing -0.62. Alternating runs a minute apart read GSM -0.85, LTE -0.68, then LTE -0.47.
     - So the RTL crystal drifts about 0.2 ppm a minute while it is in use (warm-up). Agreement on the RTL can't be shown until it has settled.
   - **Both kinds of towers:** with GSM and LTE both asked for, a result needs agreeing towers of both kinds. Once enough GSM towers agree, the other GSM bands are skipped. `--band all` with the default `--towers 3`: GSM 1018, 76, 122 plus LTE 1/499; 4.413 ppm, 4 towers within 0.021, 21.8 s, 28 % of a core.
   - **Open:**
     - Weak LTE cells (SINR ≤ 3 dB) are found in some runs and not others.
     - The LTE CPU limit doesn't count the scan.
     - The RTL drifts during use.
     - The rate stage doesn't help when a window spans its whole band (900).
     - The shared stage is kept as an opt-in.
   - **The plan as written before (3: bands; 4: LTE below):**
   - GSM (45.005): 450, 480, 750, 850, P/E/R-900, 1800, 1900.
   - LTE (36.101): all FDD and TDD bands with EARFCN.
   - Reach comes from `sdr_query_caps` plus the upconverter: "you never know which SDR or upconverter tomorrow".
   - **Refusal:**
     - A band asked for explicitly that's out of reach is refused at start, with the numbers.
     - `all` scans only what's reachable and lists the skipped bands.
     - No band reachable, or no usable rate: error.
4. **LTE.**
   - PSS/SSS give the PCI and the CFO.
   - The MIB (PBCH, CRC-16 with the antenna-port mask, SFN advancing) is the proof of a real cell.
   - PLMN (MCC/MNC) would need SIB1: PDCCH plus turbo-coded PDSCH. Big, so optional and later.
   - Quality: RSRP, RSRQ, SINR.
   - LTE-Cell-Scanner and srsRAN are AGPL-3: reimplement from 3GPP TS 36.211/36.212, using the scanner's logic as a guide.
   - Not tested yet: Soapy, the RTL (reference -0.33 ppm), and the `--channelizer` path.
   - **LTE results (2026-11-27, commit 1d63033, module only, not yet in recalibrate):**
     - **Code:** `src/libcalibrate/lte_cell.c/.h` (search, tracking, MIB, offset, quality), `lte_phy.c/.h` (PSS, SSS, CRS, Gold, CRC-16, tail-biting Viterbi, rate matching, MIB fields), `lte_bands.c/.h` (36.101 Table 5.7.3-1, all bands), `src/test/test_lte_cell.c` (self test plus captures).
       - Written from the 3GPP texts in `~/.cache/sdrangel-rp-ermes/lte/spec/`. No library code.
       - Input: one carrier at 1.92 MS/s from the SDR layer (sdr_engine or libchannelizer). No radio access, no resampler.
     - **Confirmation:** two or more MIBs whose CRC passes with the antenna-port mask, whose re-encoded bits agree with the received ones (≥ 0.35), and whose SFN advances by the elapsed frames, with the same bandwidth, PHICH and ports.
     - **Cells found** (B210 RX2, gain 50; RSRP in dBFS at gain 50):

       | EARFCN | MHz | PCI | Type | Ports / BW | RSRP / RSRQ / SINR |
       |---|---|---|---|---|---|
       | 3575 | 937.5 | p1 | FDD | 4 / 25 RB | -37 / -9 / 7 dB |
       | 3676 | 947.6 | p2 | FDD | 2 / 25 RB | -45 / -7 / 18 dB |
       | 1275 | 1812.5 | p3 | FDD | 2 / 75 RB | -59 / -11 / -3 dB |
       | 1500 | 1835.0 | p4 | FDD | 4 / 100 RB | -57 / -9 / 5 dB |
       | 125 | 2122.5 | p5 | FDD | 1 / 75 RB | -53 / -8 / 5 dB |
       | 499 | 2159.9 | p6 | FDD | 4 / 100 RB | -57 / -10 / 5 dB |
       | 39300 | 2365.0 | p4 | TDD | 4 / 100 RB | -65 / -10 / -2 dB |
       | 39498 | 2384.8 | p4 | TDD | 4 / 100 RB | -66 / -11 / -2 dB |
       | 3025 | 2647.5 | p4 | FDD | 4 / 75 RB | -68 / -11 / -2 dB |

       PCIs masked as p1–p7 (equal label = equal PCI).

       - **Band 8 does have LTE** (3575, 3676): the "no LTE in band 8" line above is wrong.
       - Bands 20, 28 and 38 had no cell.
       - **39498 is a second carrier, not a fold.** In one capture centred at 2375 MHz both carriers decode, with the same SFN and frame starts 0.03 µs apart (one synchronised TDD site). The spectrum is flat from 2361 to 2387 MHz (two contiguous 20 MHz carriers, 19.8 MHz apart), and RSRP and SINR differ. Its earlier +0.047 ppm was the 100 Hz alias bug, fixed before the commit; centred on it, it reads 4.4241 ppm.
     - **Agreement** (2 s captures at 7.68 MS/s, LO 2 MHz off the carrier, EARFCN cut out by libchannelizer; GSM ch 76 with `recalibrate.old` in the same session, before and after):

       | Clock | GSM ch 76 | LTE (5 cells / 4 bands, internal; 3 cells, external) | Frame timing drift |
       |---|---|---|---|
       | B210 internal | 4.405 / 4.402 | 4.4235 .. 4.4251 | 4.401 .. 4.448 |
       | B210 external | 14.769 / 14.768 | 14.787 .. 14.788 | 14.777 .. 14.788 |
       | RTL (R820T), 1.92 MS/s | -0.934 (own FCCH fit), kalibrate-rtl 0.886 abs. | -1.226 / -1.128 | -1.034 / -1.007 |

       - **B210:** the LTE cells agree within 0.002 ppm of each other. They sit 0.02 ppm above GSM ch 76 with both clocks, so that is the GSM tower's own offset (both are inside the ±0.05 ppm base station tolerance).
       - **RTL:** now about -1.0 ppm, not the -0.33 in the table above (it moved, or the old number is stale). Its carrier offset carries the R820T PLL tuning step (about 440 Hz, so up to ±0.2 ppm at 950 MHz, different per frequency). The frame timing drift (crystal only) is the clean RTL figure. A ppm tool on the RTL should take the timing ppm, or correct for the tuning step.
     - **Carrier offset method.** The CRS phase of port 0 is measured over three baselines, each resolving the ambiguity of the next:
       - 0.5 ms slot to slot (±1 kHz, coarse);
       - 5 ms subframe 0 to 5 (±100 Hz);
       - 10 ms frame to frame (±50 Hz, the finest).

       The timing drift is the same oscillator as the LO, so it joins the coarse stage when the carrier frequency is known. Receiver spurs on CRS positions are masked (more than 2× the median power).
       - Why: B210 spurs inside the channel (e.g. +424 kHz, 34 dB above the floor at LO 2649.5 MHz) pulled the slot-to-slot stage 70–80 Hz and made band 7 read 4.461 or 14.862 ppm (a 100 or 200 Hz alias).
       - **`cfo_alias_margin`** (in standard errors) says how safe the alias choice is. Band 7 at SINR -2 dB still has only 1σ (right now, thanks to the timing). The caller should down-weight cells below about 3, or ask for agreement between cells.
       - Precision once settled: ±0.02 Hz in 2 s.
     - **Negative control:** a blind scan of 3919 EARFCNs in 17 survey captures (0.15 s at 30.72 MS/s; bands 1, 3, 7, 8, 20, 28, 38, 40) confirmed exactly the 9 cells above and no false cell. Noise-only and weak (-8 dB) synthetic signals also gave no cell.
     - **CPU** (this PC):
       - The search is about 0.10 s per carrier, once, at ±40 kHz: 13 offset hypotheses at 7.5 kHz steps × 3 N_ID2 × 4 half-frames. At ±10 kHz it is about 0.045 s.
       - Tracking with a MIB every frame: about 0.5 % of a core.
       - An empty EARFCN: about 0.19 s (two searches of 20 ms each).
       - The channel extraction is not counted: it is libchannelizer or the bank.
       - For a band scan, pick candidates by power first (as for GSM), and use a ppm prior (from GSM or the first cell) to narrow `cfo_max`.
     - **Not done:**
       - SIB1 / PLMN.
       - Integration into recalibrate (slice 2 owns `calibrate.c`).
       - Soapy and the sdr_engine path (the module takes the same IQ).
       - The slot-to-slot bias source on weak cells (10–20 Hz) is not understood; the 5 ms stage makes it harmless.
       - libcalibrate.a did not build at commit time, because of the other agent's `calibrate.c` work in progress. The lte objects and test_lte_cell build without warnings through automake.
     - **Captures and tools:** `~/.cache/sdrangel-rp-ermes/lte/`: `cap/`, `xcheck.sh`, `extra.sh`, `scan2/`.

**Part A closed 2026-11-28.** Commits:
- af61683, 80145d8, e51b83a, d098423, f29423b, 24b38ff, ef00f4e, f2b73d4, 7f2b980, 64e4346: GSM, slice 1–2, the RX buffer;
- 1d63033: the LTE module;
- 99ebf58, 32e12f8, 910f166, 15fbdb4, 3f53012, 9424726: all bands, LTE in recalibrate, the rate change without reopen, the shared stage, window rates.

Accepted limits:
- Weak LTE cells (SINR ≤ 3 dB) come and go between runs.
- The LTE pre-scan isn't counted in `--cpu`.
- Window rates don't help on GSM-900.
- The RTL drifts about 0.2 ppm/min while in use: warm it up before calibrating. That's input for B.

Parked: PLMN (SIB1), other SDRs (section E).

## B. Time and clock monitoring: plan and state

**Part B done 2026-11-28** (commits 316a654, 8e51667, 92cad9d on top of 9424726). Work files: `~/.cache/sdrangel-rp-ermes/clk/`.

### Done

- **Before (6274aeb, 0c001f5):** `sdr_clock_status_t`, `sdr_clock_poll()` in the main loop, `uhd_clock_poll()`, and the ERMES NTP check. The uncommitted `device_drift()` experiment gave the device-time table above. It is removed; the diff is in `clk/device_drift_experiment.diff`.
- **316a654, libmobile.** At the end, one line: the main loop's passes, the longest, and how many took over 1, 2 and 5 ms (the first 5 s left out).
- **8e51667, libsdr: the control thread (`uhd.c`).**
  - **Locks.** `uhd_ctl_lock` is held around every control call while the device is open: the thread's reads, and `uhd_set_rx_frequency`, `uhd_set_tx_frequency`, `uhd_set_rx_rate` and the new `uhd_set_tx_ppm` from any thread. It is held for one call at a time, so a retune waits for one read at most.
  - **Results** go to a cache under a second lock, `uhd_status_lock`, which is held only for a struct copy. The main loop (`sdr_clock_poll()`, once a second) only copies, so it never waits on USB.
  - **Lifecycle.** The thread starts at the success exits of `uhd_open()`: after the TX probe, also after the USB-reset reopen, and for RX-only opens (recalibrate) too. It is stopped and joined first thing in `uhd_close()`, which is also the exit-3 path. It is stopped at the start of a second `uhd_open()`. It waits on a condition variable, so the join is immediate, and it leaves the device alone once TX is dead. All signals are blocked in it.
  - **What it reads.** `ref_locked` every 1 s. Every 10 s: `gps_locked`, the temperature and the device time (bracketed by REALTIME and RAW). The temperature is the `temp` sensor of the RX or TX frontend or the motherboard, whichever exists; on the B210 that is the AD9361, 37–40 °C here. Without a sensor it is NAN.
  - **Lock changes** are counted in the thread. The main loop logs one line when the counters change, at most once a second.
  - **RX time stamps.** `uhd_receive()` reads RAW and REALTIME after every recv (two vDSO calls). Each second, the packet end with the least delay goes to the status as a pair (no control call). The status carries both pairs; the monitor prefers the RX one while it is fresh (under 5 s old).
  - **`sdr_set_tx_trim()`.** The trim, added to `--sdr-tx-ppm`; UHD only (others give -ENOTSUP). The correction itself changes with `sdr_set_ppm()` (also RX, also SoapySDR and RTL-SDR; on the control socket `sdr/tx.ppm`, `sdr/rx.ppm`): the trim then starts anew from it. The trim tunes with the RF LO of the last tune kept (MANUAL policy) and the DSP taking the change. `tune_result` is now logged at debug level at the open (section E).
  - **No runtime gain setter exists** in libsdr, so there was nothing to lock there.
- **92cad9d, libmobile: the clock monitor** (`clock_drift.c/.h` is pure and has no I/O; `clock_monitor.c/.h`). It is started by `main_mobile_loop()` for every program on an SDR, with the program name and the first TX frequency.
  - **History.** A point every 10 s, a ring of 2048 (5.7 h).
  - **Fits.** Least squares against RAW (all points) and against UTC (only the newest run of NTP-synchronised points).
    - The UTC run restarts when sync is lost or the PC clock steps (more than 600 ppm × Δt + 1 ms between points).
    - The whole history restarts on a device-time jump.
  - **The bound against UTC** = 3 standard errors + 2·eps/span. eps is the kernel's esterror (at least 0.5 ms). For timesyncd, which gives the kernel none, the 5 ms first assumed here is replaced by the bound it measured (see "The NTP helper" below).
  - **The needs table:**
    - ERMES: carrier ±200 Hz, cycles ±2 ms of UTC (§12.4);
    - NMT (carrier ≥ 800 MHz): ±0.26 ppm.

    Other programs get the status but no needs.
  - **The start line** (one line): reference, lock, time source, temperature, NTP state, the needs, `--sdr-ppm`, the trim mode. It adds a hint where needed:
    - no `--sdr-ppm`: recalibrate gives one;
    - a need NTP can never confirm in 5.7 h (NMT's 0.26 ppm): calibrate against towers.
  - **Warnings** (NOTICE, once each) only when certainly violated:
    - **Carrier:** |error| − bound > need.
    - **Cycle timing:** |rate| − bound > 0. It says after how many minutes the cycles pass ±2 ms, and what keeps them (a GPS-disciplined 10 MHz + PPS). `--sdr-ppm` is carrier only.
  - **At most one line of its own per 10 min.**
  - **On demand:** SIGUSR1 (`kill -USR1 <pid>`; the pid is in the start line). One line goes out at the end too.
  - **`--sdr-clock-log <file>`** writes one line per point (both pairs, NTP, temperature, lock) for offline analysis.
  - **The trim, `--sdr-clock-trim off|dry|on`** (off by default). It is open loop: residual = measured rate + `--sdr-ppm` + the trim so far.
    - A step is at most 0.1 ppm, at least 10 min after the last.
    - It needs a UTC run of 30 min or more, and |residual| − bound > |step|/2, i.e. certain to help.
    - Against the last direction it needs twice the bound.
    - `dry` logs "would trim by X ppm (… Hz) to Y"; `on` calls `sdr_set_tx_trim()`.
  - **ERMES** uses the shared NTP state (now the NTP helper's copy, below).
  - **`--sdr-ppm` help fixed:** positive means a slow crystal, the value recalibrate prints (see the sign check below).
  - **`src/test/test_clock_drift`:** synthetic cases, `--ntp <recorded series>` and `--replay <clock log>`.
- **The NTP helper (2026-11-28, `clock_ntp.c/.h`, `clock_ntp_parse.c/.h`; work files `~/.cache/sdrangel-rp-ermes/ntp/`).** The 5 ms assumed for timesyncd is gone; timesyncd's own numbers replace it.
  - **What timesyncd gives here** (systemd 257, `2.debian.pool.ntp.org`, stratum 1, poll 34 min 8 s). The kernel stays `STA_UNSYNC` (status 0x2041, esterror 0) all the time, also across a poll, so the kernel path never takes a timesyncd clock (no flapping). `timedatectl show-timesync` gives NTPMessage (Leap, Stratum, Precision, RootDelay, RootDispersion, the four timestamps, Ignored, PacketCount, Jitter), PollIntervalUSec, ServerName/Address and Frequency (2^-16 ppm). Its timestamps print as dates to the second only (no option gives more without D-Bus), so offset and delay come from `timedatectl timesync-status`, which prints them to the µs (computed from the same timestamps). The destination timestamp gives the exchange's age; PacketCount in both says the two outputs are of one exchange.

    | Poll (UTC) | Offset | Delay | Root (delay/2 + dispersion) | Jitter | Bound |
    |---|---|---|---|---|---|
    | 17:45:54 (packet 10) | +3.196 ms | 19.322 ms | 0 + 1.037 ms | 29.1 ms | 13.9 ms |
    | 18:20:02 (packet 11) | +0.098 ms | 21.794 ms | 0 + 1.037 ms | 29.7 ms | 12.0 ms |

  - **The bound** eps = |offset| + delay/2 + root distance: NTP's error of the clock at the exchange (half the round trip, since an asymmetric path looks like an offset). The bound uses eps at both ends of a span, each end the bound that was in force at its time (kept with the point, not today's value): 3 SE + (eps_first + eps_last) / span. The bound in force is the largest value in force within the last hour, and at least the last two values (`clock_eps_bound()`, `CLOCK_EPS_WINDOW_S` in `clock_drift.h`), the same for both sources (timesyncd's eps, the kernel's esterror from chrony/ntpd; at least 0.5 ms). Why a period: timesyncd's jitter (29 ms) says a small offset can follow a large one, so one good poll must not hide a bad one of shortly before; why not the whole run (as first built): a large error of hours ago says nothing about the clock now and would inflate the bound for good. One hour covers at least two timesyncd polls (34 min here); with a longer poll interval the last two values count anyway. A value is one exchange (timesyncd: its destination time; the kernel: each new read of the helper) and is in force until the next one; the period is time only (a restarted UTC run does not clear it). One consequence: a bad poll that comes just after a span's start does not raise that start's bound (it was not in force then). That also covers the drift between polls (each exchange's offset is what the clock ran off since the last), so no frequency × time term is added: timesyncd reports no error of its frequency to multiply. No usable value (no offset, the server unsynchronised (leap 3, stratum 0/16), the exchange older than 3 polls + 2 min, the outputs of two exchanges, timedatectl missing or failing with no good exchange before): NOT synchronised, no UTC fit, no trim, no re-lock, said in the start line or once on the change. Nothing is assumed anywhere.
  - **The thread** (all NTP reads; nothing on the main loop): at the start, then every 10 min. nice 10 and SCHED_IDLE, all signals blocked, no logging, stdio or allocation (fixed 8 KiB buffers), nothing shared with libsdr's control thread. It publishes a copy under its own lock; every reader (the clock monitor once a second, ERMES's check) only tries the lock (busy: the copy it has). timedatectl runs via `posix_spawn()` with a fixed argv (`/usr/bin/timedatectl --no-pager show-timesync`, `… timesync-status`) and environment (`LC_ALL=C TZ=UTC`), its own process group, stdin/stderr /dev/null, no other descriptor (closefrom 3: the SDR's not inherited), signals at their defaults and unblocked; stdout through a pipe, 2 s at most. A timeout, more than 8 KiB or a read error: SIGKILL to its group, then reaped (bounded; the exit seen with WNOWAIT first, so a group is never killed after its pid can be reused). A failed run keeps the last good exchange while it is not too old. Only when the kernel is unsynchronised and `/run/systemd/timesync/synchronized` exists is anything spawned - and once at the start for the capability check below.
  - **The first read is a capability check** (user, 2026-11-28): can this PC's NTP state be read at all? Yes: the kernel's clock synchronised (chrony, ntpd), or timedatectl there and both its commands run (exit 0, in time; timesyncd's values may still be unusable - read again every 10 min). No: `ntp_adjtime()` fails, or the kernel's clock is unsynchronised and timedatectl is missing, fails, hangs or floods (no timesyncd, no permission). Then one line, "WARNING: NTP unavailable: <why>. Off for this run (not asked again): no NTP state, no drift of the device against UTC, no carrier trim, no UTC re-lock.", the thread ends (no more reads or spawns), NTP shows as "unknown (NTP unavailable: …)".
  - **Watchdog and exit.** The readers see the thread's busy flag and start time (atomics): busy over 15 s (its own worst is 2 × 2 s + reaping), the helper is disabled for the run, its child's group killed, "NTP helper disabled: …" said once; NTP is unknown from then on and transmitting goes on. The stop (after the main loop, also the exit-3 path) wakes it through a pipe and joins for 1 s at most, else leaves it detached.
  - **Start and status lines.** The start line waits for the first result (10 s at most; the transmission doesn't wait), e.g. "the PC's clock: NTP systemd-timesyncd 2.debian.pool.ntp.org (194.146.251.100), error bound 13.9 ms (offset 3.2, delay 19.3, root 1.0), poll 34 min, jitter 29.1 ms". The SIGUSR1 and end lines carry the same NTP text (and "the bound uses the largest of the last hour, … ms" when that is larger than the newest). ERMES's "System clock" line says the same once the first result is in (it is retried at each batch until then). With 13.9 ms the ERMES start line now has the hint "NTP (±14 ms) can't confirm ±1.18 ppm: calibrate against towers": 2·13.9 ms over the history's 5.7 h is 1.36 ppm, more than the ±200 Hz need at 169.625 MHz.
  - **`clock_ntp_state()`** is gone (removed with the user's OK; it had no caller): the clock monitor and ERMES read the helper's copy, the helper reads the kernel itself (with maxerror) and the timesyncd file.
  - **Tests.** `src/test/test_clock_ntp` (make check): the parser on two real captures of this PC (`src/test/clock_ntp/real_*`, one in the local zone, whose dates are not taken) and synthetic cases (missing fields, n/a, leap 3, stratum 0/16, two exchanges mixed, a bad date, CR LF, empty, garbage, binary, very long lines). `test_clock_ntp_hooks --helper <case> <dir>` (a build with `TEST_NTP_HOOKS`): the thread against fake timedatectl programs. All pass:
    - good: synchronised, 7.0 ms as computed; hang: "timedatectl timed out" after 2 s, the child gone; flood: "too much output", the child gone; garbage (exit 0): NOT synchronised with the reason; since the capability check hang, flood, fail, fds and missing at the first read give "NTP unavailable: …" (unknown, said once), and once (a failing timedatectl, a read asked every second): run once in 4 s, never again; stall (the thread asleep 60 s in its first read): "NTP helper disabled" at 15 s, unknown, the stop 1.0 s (detached). The longest `clock_ntp_get()` 0.8–13 µs (89 µs once while niced under the on-air test's load); the stop otherwise 0.000 s.
    - fds: the child has only 0, 1, 2 (and the shell's own 10, 11; descriptors 7 and 9 opened in the parent are not there), SigBlk and SigIgn 0, its own process group, the environment PATH, LC_ALL=C, TZ=UTC, SYSTEMD_COLORS=0.
  - **The program on the fake SDR** (`ntp/fake/`: ERMES ch 9 on `fake_sdr_rt.c`, paced by `sdr_get_tosend()` without sleeping, with a TX timing count: how far the samples sent are ahead of the air, and how often behind; `fake_clock.c`; 3 min each). The production build, the helper off (`TEST_NTP_OFF`), real timedatectl every 5 s, a hanging and a flooding one every 5 s, a stalled thread:

    | Run | Passes | Longest | Over 2 ms | Over 5 ms | TX ahead at least | Behind | NTP at the end |
    |---|---|---|---|---|---|---|---|
    | prod1 (a `make check` ran alongside) | 1098860 | 12.67 ms | 234 | 44 | 33.5 ms | 0 | timesyncd, 12.0 ms |
    | prod2 | 1133346 | 4.93 ms | 233 | 0 | 43.2 ms | 0 | timesyncd, 12.0 ms |
    | off1 | 1116750 | 7.59 ms | 233 | 35 | 42.4 ms | 0 | unknown (no NTP helper) |
    | off2 | 1116592 | 4.83 ms | 233 | 0 | 45.2 ms | 0 | unknown |
    | busy (every 5 s) | 1114108 | 8.23 ms | 234 | 2 | 41.8 ms | 0 | timesyncd, 12.0 ms |
    | hang (every 5 s) | 1115615 | 4.34 ms | 233 | 0 | 45.7 ms | 0 | NOT synchronised (timed out) |
    | flood (every 5 s) | 1127150 | 5.48 ms | 233 | 1 | 28.6 ms | 0 | NOT synchronised (too much output) |
    | stall | 1128916 | 5.80 ms | 233 | 1 | 44.2 ms | 0 | unknown (NTP helper disabled) |

    - The 233 passes over 2 ms are ERMES building its batches, in every run, with and without the helper. No TX underflow in any run, all exit 0, no child left after the series.
    - **Not a clean timing comparison:** prod1 shared the CPU with a `make check`, and from the busy run on the series ran at nice 19 beside an on-air ERMES test on the B210. The longest passes (4.3–12.7 ms) scatter with that load in both arms (off1 7.6 ms without any helper). Within that, the helper shows no effect: off 4.83 / 7.59 ms, prod2 4.93 ms, hang 4.34 ms. The clean series below settles it.
    - **The clean series (2026-11-29, 7cba154, `ntp/fake/series2.sh 180`, idle PC, nothing else running):** 3 × production and 3 × no helper, interleaved, then the stress cases, 180 s each. Output in `ntp/fake/series2-7cba154.out`.

      | Run | Passes | Longest | Over 2 ms | Over 5 ms | Ahead of the air (min) | Underflows |
      |---|---|---|---|---|---|---|
      | prod1 | 1120294 | 8.87 ms | 234 | 141 | 41.12 ms | 0 |
      | off1 | 1119407 | 7.47 ms | 234 | 120 | 42.53 ms | 0 |
      | prod2 | 1118151 | 8.81 ms | 234 | 117 | 41.17 ms | 0 |
      | off2 | 1119925 | 8.75 ms | 234 | 119 | 41.23 ms | 0 |
      | prod3 | 1119361 | 8.72 ms | 234 | 75 | 41.27 ms | 0 |
      | off3 | 1117219 | 8.87 ms | 234 | 92 | 41.12 ms | 0 |
      | busy (every 5 s) | 1118148 | 8.81 ms | 234 | 118 | 41.18 ms | 0 |
      | hang (every 5 s) | 1118852 | 8.92 ms | 234 | 100 | 41.07 ms | 0 |
      | flood (every 5 s) | 1121845 | 7.69 ms | 234 | 145 | 42.31 ms | 0 |
      | stall | 1121632 | 8.83 ms | 234 | 125 | 41.15 ms | 0 |

      The helper has no measurable effect. Production: longest 8.72-8.87 ms, 75-141 passes over 5 ms. No helper: 7.47-8.87 ms, 92-120. The two ranges overlap, and the stress cases fall within them too. No underflow, no child left behind.
    - **Strace (40 s, the same binary):** the main thread makes one `clone3` (it starts the helper) and nothing else. `clock_adjtime`, the `clone3` of the spawns and `wait4`/`waitid` are all in the helper thread. The two `execve` are its `timedatectl` children.
    - **No NTP call on the main loop** in the source: `ntp_adjtime`, `access()` of the timesyncd file and the spawns are only in `clock_ntp.c`'s thread (grep); the monitor and ERMES call only `clock_ntp_get()` (an atomic check and a trylock).

### Results (B210 30AA038, internal reference, ERMES ch 9 169.625 MHz, TX gain 50 into the RX loop, RX gain 10)

- **Main loop, 5 min runs:**

  | Run | Passes | Longest | Over 1 ms | Over 2 ms | Over 5 ms |
  |---|---|---|---|---|---|
  | base1 (316a654, old poll) | 1857102 | 3.59 ms | - | - | 0 |
  | base2 (316a654, old poll) | 1855992 | 3.69 ms | 389 | 389 | 0 |
  | new1 (thread) | 1855586 | 3.64 ms | - | - | 0 |
  | new2 (thread) | 1856772 | 3.61 ms | 389 | 389 | 0 |
  | new3 (thread) | 1856878 | 3.61 ms | 389 | 389 | 0 |

  - **A null result here.** The 389 long passes (about 1.3 per second, 3.6 ms) are ERMES building a batch (16 per 12 s), in both builds. The old poll never took 1 ms in these baseline runs, so it doesn't show in the pass statistics.
  - **On the thread's side,** a whole tick of reads (ref + GPS + temperature + time) took at most 3.5 / 4.6 / 4.0 ms. Those are the round trips that used to sit in the loop: 7.4 ms in the clk runs, 16 ms seen before. They are off the loop now, but this machine didn't show them in the baseline.
- **TX errors and clean exits:**
  - No TX write failure, underflow, RX gap or overflow line in any of the 5 runs.
  - All 394 looped-back batches per run decoded with 0 codewords in error, before and after.
  - Every run exited 0 on SIGINT.
- **Exit-3 path** (`-DTEST_TX_FAIL=1` build, sends fail from 5 s): "TX writes failed for 2 s … exit code 3". The main loop quits, the thread is joined, and the process exits 3 without hanging; the radio is off.
- **Retune and rate change with the thread running:**
  - `recalibrate --band all`: 46 retunes and RX rate changes. Each rate change took 52.8–54.5 ms, against 54.1–54.8 ms before.
  - No overflow or gap.
  - Result 4.371 ppm, 5 towers agree (spread 0.028).
  - 30 s and 38 % CPU, against 21.8 s and 28 % in the earlier note. That's more towers and bands scanned this time (GSM-450/750 energy, 5 towers), not the thread: the per-change cost is the same.
- **Fake-SDR suite** (`s3/fake/suite.sh`, osmoradio on fake_sdr.c with the new uhd.o): all 12 cases the same, 0 sanitizer errors. `test_sdr_lo/engine/bands/backend` pass.
- **`8e51667` builds on its own** (no warnings).
- **Drift, 3 × 5 min (RX time stamps):**
  - **Against RAW:** +40.05 / +40.10 / +40.16 ppm, each ± 0.4–0.6.
  - **Against UTC:** -4.43 / -5.14 / -5.44 ppm (statistically ± 0.4–0.6, but NTP's bound after 5 min is ± 35).
  - **The monitor's own end lines:** -4.35 / -5.11 / -5.35 ppm, the carrier -738 / -867 / -908 Hz "not known yet", the cycles -1.27 / -1.47 / -1.55 ms from UTC after 290 s.
  - **Matches the table above** (+40.16, -4.8 / -5.3).
  - **Scatter:** RX time stamps 0.07–0.09 ms, the device time reads 0.02–0.03 ms. The read is less noisy; the RX pair costs no control call. Both are far below NTP's error.
  - **No slope comparison between the two.** The read's raw time was not logged in these runs (it is now, `--sdr-clock-log` column 11).
- **Warnings in 5 min runs: none, as designed.** With timesyncd's measured bound (13.9 ms, the NTP helper below), 4.4 ppm becomes certain after about 105 min (2·13.9 ms / 4.4 ppm = 6300 s; the 3 SE term is 0.01 ppm by then). Only then would the cycle-timing warning come; the carrier warning (uncalibrated, need ±1.18 ppm: bound < 3.2 ppm) at about 2.4 h. With the 5 ms first assumed it was about 35 min and 1.3 h.
- **The dry run, offline** (`test_clock_drift`, synthetic NTP: a 2 ms swing of 34 min plus 0.5 ms white; then the recorded NTP series of this PC, 1.1 h, repeated):
  - **Uncalibrated -4.4 ppm:** the first step after 0.66–0.74 h, then 0.1 ppm per 10 min (29 steps in 5.5 h, 39 in 8 h, the ring wrapping). Never past 0, no reversal.
  - **No step at all for:**
    - calibrated (`--sdr-ppm 4.4`);
    - a 0.3 ppm residual;
    - NTP's error as a ramp of ±5 ms over the run (the worst case of the bound);
    - an NTP step of 100 ms (seen once, the UTC run restarts);
    - a device-time jump (seen once);
    - 8 h calibrated.
  - **Other cases:**
    - NTP lost for an hour: no step until 30 min after it is back.
    - A ramp of 1 ppm over the run, 14.8 ppm (the external reference) and a fast +3 ppm clock: slow steps, the right direction, no reversal.
    - A kink (-4.4 → -1.0 ppm at 2 h, after `--sdr-ppm 4.0`): the fit over the whole history lags; the steps start at 3.5 h, no reversal.
  - **The recorded NTP:** what is left after its line (the PC crystal, +44.8 ppm against NTP) is only 0.18 ms rms, 0.41 ms peak in 1.1 h. The 5 ms then assumed was very conservative against that scatter; the bound timesyncd now gives (13.9 ms) is more so, since NTP can't tell a path asymmetry from an offset: half the 19–22 ms round trip is in it. It costs time, not correctness.
  - **With the measured 13.9 ms** (case "uncalibrated, timesyncd 13.9 ms", synthetic NTP): the first step after 1.86 h (0.74 h with 5 ms), 22 steps in 5.5 h (29), no reversal, never past 0. The other cases keep their 5 ms (they test the decision, not the PC).
- **Sign of `--sdr-ppm` (B.4) on the air.**
  - **The RTL:** warmed 10 min at 169.5 MHz. GSM ch 76 frame timing read +0.498 ppm before and +0.520 after (recalibrate's sign).
  - **The ERMES carrier:** 20 s RTL captures. The four nominal levels (±1562.5 / ±4687.5 Hz) fitted to the FM histogram; the plain mean is biased by the idle symbol mix.

    | Run | Carrier (RTL raw) | RTL's 0.50–0.52 ppm taken out |
    |---|---|---|
    | A1, no `--sdr-ppm` | -702 Hz | about -788 Hz (-4.64 ppm) |
    | B, `--sdr-ppm 4.4` | +38 Hz | about -48 Hz (-0.28 ppm) |
    | A2, no `--sdr-ppm` | -702 Hz | about -788 Hz |

  - **The sign is right:** `--sdr-ppm +4.4` raises the carrier by 740 Hz (745 by the plain mean), against 746 expected, and the error goes from about -790 to about -50 Hz. A1 and A2 repeat to 0.1 Hz.
  - **So positive `--sdr-ppm` means a slow crystal,** as recalibrate prints it. The code (`f × (1 + ppm)`, the same in uhd.c, soapy.c and rpitx) was right; the help text was reversed and is fixed. Only UHD was measured on the air.
  - **The absolute value** is 45 Hz further off than recalibrate's 4.371 ppm (-741 Hz) predicts. That is the RTL: its R820T PLL step at 169.5 MHz is unknown (section E), and its timing ppm moved 0.02 during the test.
  - Files: `clk/sign.sh`, `cap_*.u8`, `sign_levels.txt`, `rtlcal_*.log`.
- **The real trim on the B210 (2026-11-28, `rest/trim1.log`).** A build with `-DTEST_TRIM_EVERY_S=3` (test hook in `clock_monitor.c`, and in `ermes.c` a line per received batch with the levels' DC in Hz). Quiet for 60 s, then 39 calls of `sdr_set_tx_ppm()` 3 s apart in 0.1 ppm steps, a triangle between -0.5 and +0.5 ppm, during ERMES TX into the RX loop, 3 min.
  - **The step lands, in the DSP only:** UHD's `tune_result` gives the DSP frequency moving 16.96–16.97 Hz per step and the RF LO the same in all 39 (169090974.941 Hz; no "moved the RF LO" line).
  - **Seen on the air:** the received carrier offset (the DC of the FM levels) per trim value, mean over the batches:

    | Trim (ppm) | none | -0.5 | -0.4 | -0.3 | -0.2 | -0.1 | 0 | +0.1 | +0.2 | +0.3 | +0.4 | +0.5 |
    |---|---|---|---|---|---|---|---|---|---|---|---|---|
    | DC (Hz) | -1.6 | -86.1 | -70.1 | -52.2 | -34.7 | -18.4 | -1.9 | +15.2 | +33.0 | +49.1 | +65.2 | +82.8 |

    16.9 Hz per 0.1 ppm, against 16.96 expected; the scatter in a batch is 0.3 Hz (2.2 where a step falls inside a batch).
- **The ERMES cycle re-lock (C.19), `--utc-relock off|dry|on` (off by default).**
  - **The standard** (ETS 300 133-4 §12.4, p.37): "the start of transmissions of each of their cycles is within ±2 ms of the common time reference (UTC)". Nothing on how a network corrects it.
  - **How.** `clock_grid_decide()` in `clock_drift.c` (pure), fed by `clock_monitor_utc()`. The rate used is `--sdr-ppm`'s (the device rate = -ppm, the towers' calibration), plus only the part of NTP's evidence against it that is beyond the fit's bound, so a step never moves the grid past UTC. It is replaced only by an estimate with a smaller bound, so a restarted UTC run doesn't undo the steps. The target is that rate × the time since the grid was set (a constant rate assumed). The scheduler decides once per batch boundary, the same step for every channel. `ermes.c` applies it before the batch's first symbol through the premodulation's sub-sample phase (a quarter sample, the fraction carried on), at most 30 µs a batch (0.1 symbol, 40 ppm of slew). Never inside a batch; not for wave runs.
  - **What it can guarantee.** With a calibrated `--sdr-ppm`: the calibration's accuracy (0.03 ppm against towers, 0.6 ms in 5.5 h). Without one: only NTP. The bound's (eps_first + eps_last)/span term (2·eps/span with a steady eps) leaves the grid off by NTP's error at both ends: about 28 ms with timesyncd's measured 13.9 ms (about 10 ms with the 5 ms first assumed; never past UTC), within ±2 ms with a 0.5 ms NTP (chrony). NTP alone can't certify ±2 ms with timesyncd.
  - **Offline** (`test_clock_drift`, the same synthetic and recorded NTP cases as the trim; `rest/test_clock_drift_relock.out`):

    | Case | Uncorrected after 5.5 h | With the re-lock |
    |---|---|---|
    | Calibrated (`--sdr-ppm 4.4`), with the NTP step, the device jump, the NTP ramp, 8 h | 87 ms | 0.00 ms all the time |
    | Uncalibrated -4.4 ppm, timesyncd (5 ms, the former assumption) | 87 ms | ≤ 12.7 ms, 10.6 at the end, never past UTC |
    | Uncalibrated -4.4 ppm, timesyncd as measured (13.9 ms) | 87 ms | ≤ 29.4 ms, 28.3 at the end, never past UTC |
    | Uncalibrated -4.4 ppm, chrony-like (0.5 ms, 0.1 ms white) | 87 ms | within ±2 ms from 0.17 h on, worst 2.6 ms |
    | `--sdr-ppm` 0.3 off | 6 ms | 5.9 ms (NTP can't confirm 0.3 ppm) |
    | Kink: `--sdr-ppm 4.0`, then the clock changes to -1.0 ppm at 2 h | - | past UTC up to 12 ms: a constant rate is assumed, a stale calibration misleads it |

  - **On the B210** (`rest/relockA/B.log`, 8 min each, ERMES ch 9 into the loop). A test build (`-DTEST_RELOCK_SKEW_PPM=20`) makes every batch late by 20 ppm on top of the device's -4.4 ppm (a real skew of the TX timing, through the same sub-sample phase), and adds the 20 ppm to the re-lock's prior. `--sdr-ppm 4.4`. The observer is independent of the controller: the PC's UTC when each looped-back batch is decoded, against the end of its slot in the UTC grid (the receive path's delay is in it; its drift is the cycles'). Median per minute:

    | Minute | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
    |---|---|---|---|---|---|---|---|---|
    | dry (uncorrected) | -0.54 | +0.99 | +2.34 | +3.85 | +5.30 | +6.88 | +8.27 | +9.72 ms |
    | on | -1.42 | -1.44 | -1.54 | -1.64 | -1.65 | -1.51 | -1.42 | -1.57 ms |

    - Uncorrected: 1.46 ms/min = 24.3 ppm, the 24.4 expected. Corrected: flat within 0.25 ms. The constant (-0.5 / -1.4 ms) is the start's lock, where the receive delay sits; it varies per run.
    - All 635 / 634 batches with 0 codewords in error (the steps sit at batch starts). The main loop's longest pass 3.64 / 3.65 ms, as without.
- **The NMT need (fake SDR; `rest/nmtfake/`).** No NMT-900 run on the B210: the radio rule allows TX on ERMES ch 9 only. So `nmt -N 900 -k 100` ran on `fake_sdr.c` with `fake_clock.c`, a device clock running -50 ppm against the PC's UTC (fast to show the warning), 6 min.
  - **The start line:** "NMT-900 needs the carrier within ±0.26 ppm … NTP (±5 ms) can't confirm ±0.26 ppm: calibrate against towers (recalibrate gives the --sdr-ppm)".
  - **SIGUSR1 at 3 min:** -50.00 ppm ± 58.8 over 170 s, "not known yet".
  - **At 4 min the warning:** "the NMT-900 carrier is -46876 Hz off (-50.00 ppm ± 47.62 against NTP's UTC over 4 min), beyond the ±244 Hz it needs. Calibrate … or use a disciplined reference". The end line: "NOT within the need".
  - **With the real -4.4 ppm** the same warning needs |rate| - bound > 0.26, i.e. about 40 min with the 5 ms then assumed, about 1.9 h with timesyncd's measured 13.9 ms (2·13.9 ms / 4.14 ppm). The start line now says "NTP (±14 ms) can't confirm …".
  - **No disturbance:** all 234 looped-back batches with 0 codewords in error and sync 0 bits off, also the batches during a step. No underflow, late or error line. The main loop's longest pass 3.80 ms (3.6–3.7 before; the same batch building). Each call took 0.06–0.08 ms.
  - **So no AD9361 relock and no TX gap:** a MANUAL-RF tune to the same LO changes only the FPGA's DUC frequency. The steps need no restriction to batch boundaries. `--sdr-clock-trim on` is safe to use; it stays off by default (the user's rule), and its decisions remain those proven offline.

### Open

- **Untested:**
  - the lock-change line (no lock change happened in any run);
  - a control call hanging on a really broken transport (TEST_TX_FAIL only fails the sends; the join would wait for UHD's own control timeout);
  - the NMT need on a real NMT-900 TX (only on the fake SDR; no NMT-900 TX on the bench).
- **The re-lock without calibration** is only as good as NTP (about 28 ms with timesyncd's measured bound here).
- **The NTP helper:** the clean timing series and the strace run done (2026-11-29, no effect, all NTP work in the helper thread; section B); no run on the B210 with it; a non-glibc or glibc < 2.34 build has no closefrom (the child then inherits the descriptors until it exits). A better time source (chrony to a near server, GPS PPS) or the calibrated `--sdr-ppm` is what keeps ±2 ms.
- **The RX time-stamp pair** is the least-delay packet of each second. Its scatter (0.08 ms) is 3–4 × the bracketed read's. It could take a longer window with the trend removed, but that's not needed while NTP's bound dominates.
- **Longer recordings:**
  - The NTP series covers 1.1 h (2 timesyncd polls of 34 min). A longer one would show timesyncd's frequency steps.
  - The kernel's frequency estimate (+44.36 ppm here) against the device vs RAW (+40.16) gives the device against UTC (-4.2 ppm) at once, close to the towers' 4.37. It is not used, since its error isn't known.
- **The kink case:** the fit over the whole history reacts slowly to a real rate change. That's acceptable for "very slow" steering; a windowed fit would follow faster.

### Requirements (user)

- **Lab, best effort, save CPU.**
- **Warn**, for example when a protocol needs precision and the clock is the PC's, and propose what to do.
- **Lock changes** are counted and logged at most once a second, only when they change.
- **Logging:** rare, and on demand; don't scare the user or pollute the log.
- **Corrections** only after a dry run that proves them with stats. Very slow and careful long-term steering, no oscillation; correct only if it's mathematically certain to help.
- **Common for all protocols.** Each protocol declares what it needs: ERMES ±2 ms cycle timing to UTC (§12.4), carrier ±200 Hz; NMT-900 ±0.26 ppm; and so on.
- **Temperature:** read for reference only.
- **Short-term PC instability** (jumps, phase noise) is not steered.

### Plan (as approved; all done, see Done and Results above)

1. **Control thread in libsdr** (the refactor session's 4 conditions):
   - One mutex around every control call: the thread's reads and the main thread's set_freq and set_gain.
   - Start after open, probe and reopen; stop and join first thing in `uhd_close`, including the exit-3 path.
   - Safe cache handover: the main loop only copies the cached status under the lock.
   - Proof runs: 3 × 5 min plus a retune. Report the main loop's longest pass, TX errors and a clean exit.
   - Reads: `ref_locked` every 1 s; GPS lock, temperature and device time every 10 s. Prefer RX time stamps for the drift if available.
2. **Shared clock monitor in libmobile.**
   - A small history, and drift fitted against RAW and NTP (only while NTP is synchronised).
   - One status line at the start, and a warning only when a protocol need can't be met.
3. **Correction, approved 2026-11-27: "maybe it can but after some time".**
   - Only after 30 min or more, with NTP synchronised and the offset well beyond its uncertainty.
   - A carrier trim (`--sdr-ppm`-like) of at most 0.1 ppm per step.
   - **Dry run by default** ("would trim by X ppm"); an option turns on the real trim.
   - Calibration (part A) gives the once-off value per device and reference; the monitor watches that it still holds.
   - `--sdr-ppm` corrects only the carrier, not the symbol rate. A 4.4 ppm symbol-rate error doesn't matter to ERMES pagers.
4. **Sign convention of `--sdr-ppm`.** The audit flagged it as possibly reversed. Check it on the air: the RTL (-0.33 ppm) measures the ERMES carrier on the internal reference, about -745 Hz expected. Then set `--sdr-ppm` and check that the error goes toward 0.
5. **Then:** send the refactor session the commit hash and the fast-forward range.

## E. True LO and exact rates per SDR (partly done 2026-11-28: see "libsdr fixes done"; the risky points 1–5 below are fixed, 6 (RTL) fixed and on (see "RTL: why the NCO did not close"), 7 open)

**Principle (user, 2026-11-27).** Tune the hardware coarsely, to frequencies its synthesizer hits exactly, or compute its real LO. Do the rest with libsdr's NCO. Allow only clean sample rates. Measure the clock from timing (LTE frame / GSM TDMA), which doesn't depend on the tuning step, and check it against the carrier offset at several frequencies. Apply `--sdr-ppm` in one place, libsdr: carrier through the tuning or NCO, rate through the resampler.

### Evidence so far

**RTL-SDR (R820T, TCXO 28.8 MHz).** The tuning step is not in the result:

| Method | Result |
|---|---|
| kalibrate-rtl, ch 76 (carrier) | -0.33 ppm (+312 Hz) |
| recalibrate, ch 76, via Soapy (carrier) | -0.40 ppm |
| own FCCH fit (carrier) | -0.93 ppm |
| LTE carrier | -1.23 / -1.13 ppm |
| LTE frame timing (crystal only) | -1.03 / -1.01 ppm |

- **Cause:** the R820T fractional-N PLL lands about 440 Hz off, differently per frequency, so up to ±0.2 ppm at 950 MHz. The driver doesn't report the real LO.
- **The rate:** the RTL2832U resampler is exact only for integer divisions of 28.8 MHz (2.4 = /12, 1.92 = /15, 1.2 = /24 MS/s); above 2.4 MS/s it drops samples.
- **In progress:** the PLL formula, the IF/DDC register and `set_freq_correction` (PLL vs resampler) are with the research agent (`docs/SDR-FRONTENDS.md`).

**USRP B210 (AD9361, internal TCXO / external ref):**

| Clock | LTE carrier | LTE timing |
|---|---|---|
| Internal | 5 cells from 937 to 2647 MHz: 4.4235–4.4251 ppm, within 0.002 ppm of each other | 4.401–4.448 ppm (noisier, 2 s captures) |
| External | 14.787–14.788 ppm | 14.777–14.788 ppm |

- **No frequency-dependent tuning step visible** at the 0.002 ppm level, i.e. about 2–5 Hz.
- **GSM ch 76** (950 MHz) reads 0.02 ppm lower with both clocks: that's the tower's own offset, not the B210.
- **Still to check:**
  - UHD's `tune_result` (`actual_rf_freq`, `actual_dsp_freq`) isn't logged by `uhd.c`. Log it once per tune at debug level, to have the real RF LO on record.
  - The AD9361 RF PLL resolution, from the datasheet (research agent).
  - The master clock and decimation for the chosen rate, so it's exact (rate = MCR / 2^k).

### Front-end research (2026-11-28)

The full text is `osmocom-analog-ermes/docs/SDR-FRONTENDS.md` (untracked, to commit). Scripts are in `~/.cache/sdrangel-rp-frontends/`.

**Usable part of the stream:**

| Device | Usable | Notes |
|---|---|---|
| B210, decimation a power of 2, ≥ 4 | flat within 0.6 dB to ±0.40 Fs; 64 dB alias-free to ±0.417 Fs | -24 dB at 0.45, -7 dB at the edge |
| B210, odd decimation | about 21 dB | avoid |
| LMS7002M | 75 dB to ±0.30 Fs, 60 dB to ±0.32 Fs | |
| Pluto | about 59 dB to ±0.40 Fs | USB 2: about 4–6 MS/s |
| RTL | ±0.85 MHz absolute at every rate | its FIR runs at 28.8 MHz |
| HackRF | no digital alias filter; analog filter 0.75 × Fs | |

**RTL tuning:**
- **PLL step:** 878.9 Hz / mix divider, i.e. 439.5 Hz (885–1770 MHz) and 219.7 Hz (442–885 MHz). The error is up to half a step, 0.24–0.49 ppm at 900 MHz.
- **True centre:** computable from librtlsdr's integer formulas. So tune on the PLL grid and put the rest in our NCO.
- **DDC:** the IF register has 6.87 Hz steps and truncates.
- **Exact rates:** 2.048, 2.4, 2.56, 1.92 and 3.2 MS/s.
- **`set_freq_correction`:** whole ppm only, and it acts on both PLL and resampler. Keep `--sdr-ppm` in libsdr.

**Risky in libsdr today (to fix, separate change after slice 2):**
1. **Soapy with an LO offset** (Lime, a B210 via SoapyUHD): `soapy.c:307-321` passes the offset, but `lo_applies` (`sdr.c:485-488`) is UHD only, so `lo_bandwidth()` (`sdr.c:268`) never widens the analog filter. That's the tilt that cost 21 dB at the far edge on the B210 before. Read from the code; check on a LimeSDR.
2. **B210 above 15.36 MS/s** (1 RX) or 7.68 MS/s (2 RX): the master clock equals the rate, with no FPGA decimation, and the automatic offset can't fit. The open would fail at `uhd.c:762` (traced, not run). `sdr_lo.c:43` doesn't look at the master clock.
3. **The automatic offset at -0.54 Fs** (`sdr_lo.c:29-31`) sits in the halfband's transition band: LO leakage only about 20 dB down, at +0.46 Fs. -0.60 Fs would give 66 dB, landing at +0.40.
4. **One 75 % usable fraction for every device** (`sdr.c:64`, `sdr_config.c:1153`, `sdr_lo.c:25`, `calibrate.c:603`, `radio/main.c:2507`). Needs a per-device table: B210 0.40, Lime 0.30, Pluto 0.40 (to measure), RTL ±0.85 MHz, HackRF 0.30, Airspy 0.40, unknown 0.35.
5. **The analog bandwidth defaults to the rate** (`sdr_config.c:893`). On the HackRF it must be 0.75 × Fs. On the B210: 1.5 × Fs with the LO at the centre, Fs + 2·|offset| with it outside. On the Lime: span × 1.2, at least 1.4 MHz.
6. **The RTL's true centre is unknown:** see the PLL point above.
7. **Minor:**
   - `sdr.c:886-888` moves a single channel off the DC when the LO is outside anyway.
   - The fallback in `sdr_calculate_optimal_rate()` (`sdr.c:1303`) may return a rate that doesn't divide the master clock.
   - Rate selection has no "as wide as possible" rule and doesn't prefer master clock / 2^k.

**Decision (user, 2026-11-28): above MCR/4, LO in the middle.**
- Up to 15.36 MS/s (1 RX) or 7.68 MS/s (2 RX), with MCR ≥ 4 × rate: the automatic LO offset as now.
- Above that: the LO in the middle of the band; our own digital shifts per channel; a strip around DC (a few tens of kHz, to measure) blocked for channels; analog bandwidth 1.5 × Fs.
- Usable at 20 MS/s: about ±8 MHz minus the DC strip, against ±6.1 MHz at 15.36 MS/s with offset.
- Open: the IQ mirror level (a strong +f leaves a weak -f; no AD9361 figure published). Measure it on the loopback cable together with the DC strip width and the edges. Replaces today's refusal (risky point 2).

**Tests from the research:**
- the coefficient model as a unit test of the per-device table;
- recalibrate at two centres 0.2 Fs apart, to tell aliases from real carriers;
- a B210 loopback tone sweep across ±0.7 Fs (decimation, offset, analog bandwidth);
- one B210 run at 20 MS/s with the automatic offset, to confirm point 2;
- the same sweep with the RTL and a Lime as receiver.

**Gaps:** no published roll-off measurements for the B210, Pluto or Lime; the MAX2837 filter shape and the Pluto default FIR are unconfirmed; no AD9361 RX image-rejection figure.

### libsdr fixes done (2026-11-28)

Commits: 0c34b92 (`tune_result` log), 19a34c3 (the device table and the LO plan), 969a0e5 (the RTL centre and NCO), then the follow-up (the NCO off, the Soapy rule for a wide bandwidth given, the NOTICE). Work files: `~/.cache/sdrangel-rp-ermes/rest/sweep/` (the sweep: `sweep.py`, `summ.py`, `all.sh`, `leak.sh`, `dc20.sh`, one `.csv` per run) and `rest/rtl/`.

**What changed:**
- **`tune_result` at debug, once per tune:** the RX open (TX already had it), every retune and the rate change's retune: the RF LO and the DSP shift UHD really set.
- **A per-device table in libsdr** (`sdr_lo.c`: `sdr_device_rule()`, `sdr_usable_half()`, `sdr_device_bandwidth()`; `sdr_config_device_rule(tx)` picks it by the API and the device args). The one 75 % is gone from:
  - `sdr.c`: the TX/RX range checks;
  - `sdr_config.c`: the rate selection, now bandwidth / (2 × fraction);
  - `sdr_lo.c`: the band's room;
  - `radio/main.c`: several stations on one SDR;
  - recalibrate: its own usable-part table moved here; it keeps only the rate and ppm rules.

  | Device (match) | Usable each side | Analog bandwidth, LO at the centre |
  |---|---|---|
  | UHD B200/B210, and `driver=uhd` via Soapy | 0.40 | 1.5 × Fs |
  | `rtlsdr` | 0.40, at most 0.85 MHz | as configured (the rate) |
  | `lime` | 0.30 | span × 1.2, at least 1.4 MHz |
  | `plutosdr` | 0.40 | as configured |
  | `hackrf` | 0.30 | 0.75 × Fs |
  | `airspy` | 0.40 | as configured |
  | rpitx | 0.375 (as before) | - |
  | anything else | 0.35 | as configured |

  With the LO outside the stream the bandwidth stays the rate + 2 |offset|; a bandwidth given is used as given; a backend's port keeps 0.375.
- **The automatic LO offset is -0.60 × Fs** (was -0.54). The analog bandwidth with it is 2.2 × Fs.
- **Above MCR / 4 on UHD** (above 15.36 MS/s, `sdr_uhd_lo_fits()`): no automatic offset. The LO is in the middle and the channels are kept off its DC by the existing placement, with a NOTICE. Analog bandwidth 1.5 × Fs (UHD took 30 MHz at 20 MS/s; it did not cap it at the master clock). An offset given is still used as given.
- **Soapy:** the automatic offset is handed over only where a bandwidth given is wide enough for it (rate + 2 × 0.6 × rate). That keeps the `--limesdr` presets as they were: 5 MS/s with 15 MHz, offset -3 MHz. Otherwise it is not handed over: only at open is it known whether the device applies it, and the filter was not widened with it. An offset given is handed over and taken as applied, so the filter is widened for it.
  - **Edge case left:** an offset given, on a device without a tuning stage, with a band program. `soapy.c` drops the offset (and says so), but the plan took it as applied, so the band is not shifted off the DC.
- **LO in the middle (above MCR / 4):** `sdr.c`'s placement moves a program's own channels off the DC (one channel bandwidth), and a band program's band too. A backend's clients and osmoradio's stations are not moved. The NOTICE says so: keep them off the centre by a few kHz, and expect the IQ mirror about 42 dB down.
- **RTL true centre** (`sdr_rtl_centre()`, librtlsdr 2.0.3 / RTL-SDR Blog formulas: the tuner IF from the bandwidth, the PLL's `vco_div`, the DDC register truncated). `soapy.c` computes the stream's real centre at every RX tune, rate change and bandwidth, only for SoapyRTLSDR's hardware key "R820T".
  - **Update (evening, commits f44ba01, f69c420, 630a13e): the NCO is on by default now** (`OSMO_RTL_NCO=0` turned it off; since the RTL driver commit it is `--sdr-rtl-correction 0`). The GSM check did not close because the R820T's LO sits a quarter SDM step above the driver's formula; see "RTL: why the NCO did not close" below. The two points under "To do before turning the NCO on":
    1. Libraries without the Hz formula are refused, with a NOTICE, by what they export (93f4207); tested only against the installed library:
       - the Blog's (it exports `rtlsdr_check_dongle_model()`, declared `RTLSDR_API` in its header);
       - osmocom 2.0.0/2.0.1 (soname .so.2);
       - osmocom 0.6.0 and older (no `rtlsdr_set_bias_tee_gpio()`).
    2. Checked warm at mix dividers 2 and 16, one RTL unit; 4–8 not reachable here.
  - **(Before the update) The NCO that would move the stream back is built but off** (`RTL_NCO 0`): the GSM check below did not close. The computed error is logged at debug.
  - **The two drivers differ (checked 2026-11-28).** Neither compensates the PLL rounding, and neither reports the real frequency.
    - **osmocom librtlsdr** (installed: the nightly 2.0.3 of 2026-11-18, with the Blog V4 support merged): `r82xx_set_pll()` rounds in Hz, `vco_div = (ref + 65536·vco) / (2·ref)`. That's what `sdr_rtl_centre()` implements (`sdr_lo.c:184`).
    - **RTL-SDR Blog's own driver** (`rtlsdrblog/rtl-sdr-blog`, aed0ea1 2026-03-22): the old "sdm calculator", a successive approximation in **kHz** that truncates. A different LO for the same request.
    - **Consequence:** with the Blog driver installed, `sdr_rtl_centre()` would be wrong.
    - **To do before turning the NCO on:**
      1. tell the two apart at run time (library strings or a version check), and implement the Blog formula too, or refuse the correction for an unknown driver;
      2. redo the check with a warmed-up RTL, at frequencies where the two formulas differ, and in both PLL ranges (below and above 885 MHz).

**Measurements (B210 30AA038, cable loopback, TX tone on ch 9 169.625 MHz, TX gain 40, RX gain 10; levels against the tone at +0.1 Fs).** Each RX setting is swept with the tone at -0.7..+0.7 Fs in 0.02 steps. Points where the TX's own LO leakage or IQ image falls on the position read are left out.

| Run | D | Flat, 0.02..0.45 Fs | Alias into ±0.40 | IQ mirror, median | RX LO leakage |
|---|---|---|---|---|---|
| 1.92 MS/s, offset -0.54, bw Fs + 2·off (old) | 32 | -1.1..+1.1 dB | -56.9 dB | -66.9 dB | -68.2 dB at +0.46 |
| 1.92 MS/s, offset -0.60, bw Fs + 2·off (new) | 32 | -1.1..+1.1 | -57.1 | -67.9 | -67.4 at +0.40 |
| 1.92 MS/s, offset -0.54, bw = Fs (the old Soapy case) | 32 | **-8.9..+3.8** | -60.9 | -65.1 | - |
| 1.92 MS/s, LO centred, bw 1.5 Fs (new Soapy case) | 32 | -0.9..+0.8 (DC: -71) | -56.8 | -44.5 | -61.4 at 0 |
| 1.92 MS/s, LO centred, bw Fs | 32 | -1.1..+0.8 | -57.9 | -44.6 | -62.3 at 0 |
| 15.36 MS/s, offset -0.54 (old) | 4 | -0.5..+0.9 | -56.0 | -61.0 | -59.0 at +0.46 |
| 15.36 MS/s, offset -0.60 (new) | 4 | -0.7..+0.9 | -58.3 | -59.9 | -59.1 at +0.40 |
| 15.36 MS/s, LO centred, bw 1.5 Fs | 4 | -0.5..+1.6 | -50.6 | -46.1 | -41.0 at 0 |
| 20 MS/s, LO centred, bw 1.5 Fs (new rule) | 1 | -0.6..+0.9 | -57.1 | -42.2 | -42.3 at 0 |
| 20 MS/s, offset -0.60 (the old automatic rule) | 1 | broken: the DSP shift wrapped to +8 MHz, the tone 58 dB down | | | |

- **Aliases near the edge** (1.92 and 15.36 MS/s alike): a tone at 0.52 / 0.54 / 0.56 / 0.58 Fs lands at -11 / -21 / -31 / -53 dB. Beyond 0.58 Fs everything is at the floor (-56..-68 dB, the TX's own spurs and noise). This is the hb47 model's ±0.417 edge; the 64 dB the model gives is below what this setup can see.
- **-0.54 → -0.60:** no difference seen on the B210. The RX LO leakage is at the floor at both positions (-68 dB at 1.92 MS/s, -59 at 15.36), because the AD9361's own DC correction removes it. The predicted 20 against 66 dB is not visible here; the change costs nothing (passband, aliases the same).
- **The old Soapy case** (an offset applied, bw = Fs) tilts the band by 12.7 dB (-8.9..+3.8). The new rule (no offset, 1.5 Fs) is flat within ±0.9 dB.
- **20 MS/s with the LO in the middle:**
  - **The DC strip:** a 1 kHz sweep (±10 kHz) loses the tone only at the DC bin itself (-52 dB); at ±1 kHz it is full level. So the notch is under 2 kHz wide, and the existing placement (one channel bandwidth off the centre) keeps every channel off it.
  - **The IQ mirror** is about -42 dB (median, 90 % at -40). Two channels mirror-symmetric around the centre with 40 dB of level difference would see each other.
- **ERMES at 20 MS/s on the B210** (`rest/sweep/ermes20_*.log`, 30 s): the old libsdr fails the open ("Given TX frequency 169609375 Hz is not supported, try 149609375 Hz", one master clock off, as traced). The new one opens with the LO centred, bw 30 MHz; 34 batches, 0 codewords in error; the main loop's longest pass 5.0 ms.
- **ERMES via SoapyUHD at 960 kS/s** (`ermes_soapy_*.log`, 30 s): old: "RX LO offset -518400 Hz applied by the device", bw 960 kHz (the tilt above). New: offset 0, bw 1.44 MHz. Both 36 batches, 0 codewords in error.
- **The RTL formula against the air** (`rest/rtl/rtlgrid.py`, `grid1.csv`):
  - **Setup.** The B210 sends a tone at 169.625 MHz; the RTL (R820T, 2.048 MS/s, bw = the rate) receives it at 12 centres 7.9 kHz apart, 4 s each. At 169 MHz the PLL step is 55 Hz (mix divider 16), and the predicted centre errors are -18..+30 Hz.
  - **Result.**
    - The tone's apparent offset, with a linear trend taken out (the RTL warming, +5.5 Hz per centre): 16.8 Hz rms, worst 29 Hz.
    - With the predicted error added: 3.6 Hz rms, worst 7.7 Hz.
    - Both 46 Hz jumps of the prediction show in the measurement.
- **recalibrate on the RTL, carrier against frame timing, with the NCO (on in that build) and without** (`rest/rtl/t*_*.log`, `--ppm-from timing`, 105–129 SCH each, timing ± 0.02 ppm; GSM-900, tuner bandwidth 1.024 MHz):

  | ARFCN (window centre, computed error) | Run | Carrier - timing |
  |---|---|---|
  | 76 (950.1 MHz, +100.7 Hz = +0.106 ppm) | NCO / none / NCO | -0.084 / -0.171 / -0.125 ppm |
  | 99 (954.7 MHz, -143.4 Hz = -0.150 ppm) | NCO / none / NCO | -0.171 / -0.001 / -0.077 ppm |
  | 103 | - | not confirmed (no SCH) |

  - **The NCO moves the carrier by about the computed amount** (+0.07 and -0.12 ppm, against +0.106 and -0.150). But it does not close carrier against timing: better at 76, worse at 99.
  - **Repeated runs scatter by ±0.05 ppm:** the RTL warms during them, and its timing moved -1.30 → -1.02 ppm in 1 min.
  - **So the formula is not verified at 950 MHz with a 1.024 MHz tuner bandwidth,** although the 169 MHz tone grid (2.048 MHz) agrees. Possible causes, not checked:
    - SoapyRTLSDR not passing the bandwidth as assumed (the IF depends on it);
    - another PLL path at mix divider 2;
    - drift within the runs.
  - **Hence the NCO stays off.** Open: the tone grid at 900 MHz needs a source other than the B210 (its TX is only on ch 9), or recalibrate at a fixed warm temperature, several runs per ARFCN.
  - LTE band 20 was not received with the RTL's antenna; ARFCN 122/103 were not confirmed.
- **ERMES at 960 kS/s on UHD with the new build** (`rest/uhd960new.log`, 30 s): LO offset -576000 Hz (-0.60 × the rate), analog bandwidth 2.112 MHz, 34 batches with 0 codewords in error.
- **osmoradio stereo with different tones in L and R** (400 / 1300 Hz from a wave file, `-S --polyphase-resampler`, TX and RX on the fake SDR): the old and the new build give the same per-channel result. But in this setup both tones come out in both channels in both builds (no separation in the harness), so a swapped channel would not show here. The code hands L as I and R as Q and takes them back in that order.
- **Radio note:** at 15.36 and 20 MS/s the sweep's TX centre was 165.017 / 163.625 MHz (the tone at +0.3 Fs, on ch 9), so the TX LO and its image sat 4.6–12 MHz below ch 9, into the cable. For reruns: the tone at +100 kHz from the TX centre.
- **"UHD did not cap the bandwidth at the master clock"** rests on UHD's read-back (`get_rx_bandwidth` 30 MHz at 20 MS/s) only.
- **Other programs:** the fake-SDR suite is the same in all 12 cases (it runs osmoradio on `fake_sdr.c`, so it does not see `sdr.c`'s plan). `test_sdr_lo` gains the new decisions, the device table and the RTL error bounds (±225 Hz at LO 885–1770 MHz, ±115 Hz at 442–885); `test_sdr_engine/_bands/_backend` and `test_channelizer` pass, the same apart from timing lines.

**Not done here:**
- Rate selection preferring MCR / 2^k or "as wide as possible";
- the fallback in `sdr_calculate_optimal_rate()`;
- `sdr.c` moving a single channel off the DC when the LO is outside anyway (minor);
- a LimeSDR, HackRF or Pluto check (none on the bench).
- Also found: `uhd_set_rx_frequency()` / `uhd_set_tx_frequency()` (retunes, recalibrate) tune with the AUTO policy, so a retune drops the LO offset and puts the LO at the centre. Left as it is; to look at with the rate rules.

### RTL: why the NCO did not close, and the fix (2026-11-28, evening)

Work files: `~/.cache/sdrangel-rp-ermes/rtl/` (`gsmgrid.py`, `tone169.py`, `tone2.py`, `rtlpred.py` = `sdr_rtl_centre()` in Python, `cmp.sh` / `parse.py` / `final.sh`, logs `cmp1`, `cmp2`, `cmp4`, `old/`). Driver sources: `~/.cache/sdrangel-rp-kal/src-installed/` (rtl-sdr), `src-soapyrtl/` (SoapyRTLSDR). Cell identities are labels only here.

**Prerequisite for any RTL work: the Linux DVB driver blacklisted (2026-11-28).**
- **The incident.** With the RTL-SDR Blog V4 the antenna port had 5 V on it although nothing of ours enables the bias tee:
  - SoapyRTLSDR only on `biastee=true`;
  - `rtl_direct.c` and librtlsdr's `rtlsdr_open()` never;
  - the EEPROM "Bias Tee always on: no", checked with the Blog tool.
- **The cause.** The kernel's DVB driver (`dvb_usb_rtl28xxu`) set GPIO 0 high, the bias tee, whenever it initialised the stick:
  - on plug-in;
  - on every "Reattached kernel driver" after a librtlsdr program closed.
- **Fix (user approved).** `/etc/modprobe.d/blacklist-rtl-sdr.conf` with `dvb_usb_rtl28xxu`, `rtl2832`, `rtl2832_sdr`, the modules unloaded, the stick replugged. The LED is off.
- **Check before every RTL session:** `lsmod | grep -E 'rtl28|dvb_usb'` prints nothing. `rtl_biast -b 0` before and after is harmless.
- **Before cabling an RTL's antenna port to another device** (the B210's TX, an attenuator, a splitter): measure 0 V DC on the port first, with the stick plugged in and after a program has closed it. 5 V into a TX output or a loopback can damage it.
- Not the bias tee: on the V4, librtlsdr itself switches GPIO 5 (the upconverter input) at the HF/VHF edges.

**The driver in use.**
- `librtlsdr0` 2.0.3.0.202611181800 (osmocom nightly). The version string means 0 commits past tag 2.0.3: git `797f814` (Release 2.0.3, 2026-08-12) of gitea.osmocom.org/sdr/rtl-sdr. The nightly feed's current source (202611271800) has the same `src/` and `include/`.
- `soapysdr0.8-module-rtlsdr` 0.3.3 (read: tag `soapy-rtl-sdr-0.3.3` upstream; Debian patches not checked, sources.debian.org gave no patch list).
- How SoapyRTLSDR calls librtlsdr:
  - `setFrequency("RF")`: `rtlsdr_set_center_freq((uint32_t)f)`, nothing else.
  - SoapySDR's generic setFrequency hands the remainder (under 1 Hz) to "CORR": `rtlsdr_set_freq_correction((int)0)`, which returns -2 (unchanged).
  - `setSampleRate`: `rtlsdr_set_sample_rate()`, then reads back `rtlsdr_get_sample_rate()`, the real rate truncated to whole Hz.
  - `setBandwidth`: `rtlsdr_set_tuner_bandwidth()`.
  - No offset tuning, no direct sampling, no `set_if_freq` (it is internal) unless asked by device args.
  - Both `set_sample_rate` and `set_tuner_bandwidth` call `r82xx_set_bandwidth()` (the IF from `dev->bw`, or the rate when 0), then `rtlsdr_set_if_freq()`, then retune.

**Line by line against `sdr_rtl_centre()`: no mismatch.**
- `r82xx_set_freq`: LO = f + `int_freq`. The V4 28.8 MHz upconversion applies only to the Blog V4/V4L below 28.8 MHz, not to the R820T.
- `r82xx_set_pll`:
  - `freq_khz = (LO + 500) / 1000`;
  - mix_div: the first power of 2 from 2 up with the VCO in [1.77, 3.54) GHz;
  - `vco_div = (ref + 65536·vco) / (2·ref)`, with `ref = (uint32)(28.8 MHz × (1 + corr/1e6))` and corr = 0.
  - The `vco_fine_tune` / `div_num` step changes only a register, not the formula.
- `r82xx_set_bandwidth`: the same table and the same high-pass steps.
- `rtlsdr_set_if_freq`: `(int32)(-(IF × 2^22 / xtal))` truncates toward 0, the same as ours. The spectrum is inverted (reg 0x15 = 1), so centre = LO - IF_real.
- Rate: `rsamp_ratio = (xtal × 2^22 / Fs) & ~3`, real = `xtal × 2^22 / ratio`.
  - Exact: 1.024, 1.536, 1.92, 2.048, 2.4, 2.56, 2.88 and 3.2 MS/s.
  - Not exact: 1.0 MS/s (+0.027 ppm), 1.792 (+0.017), 2.16 (+0.024), 0.25 (+0.002).
  - `soapy.c` accepts a 1 Hz read-back difference, which is 1 ppm at 1 MS/s. The rates libsdr picks today are all exact.

**What the formula did not know: a quarter SDM step.**
- **GSM tower grid at 950 MHz** (mix divider 2), 10 centres spread over -217..+223 Hz of computed error, back and forth: measured + computed = constant to 4.4 Hz rms, slope 1.028.
- **Tuner bandwidth (IF) sweep**, alternating IF 1.7 / 2.125 / 4.57 MHz: each point against its neighbours +0.7 / +0.5 / -1.7 Hz (± 0.7..1.2). The grid and the IF/DDC terms are right.
- **But carrier against frame timing at 950 MHz** (`cmp1`, NCO on, 4 cells × 4 runs): -0.120 / -0.121 / -0.133 / -0.136 ppm, the same at every cell. A differential test cannot see such a constant.
- **Constant in Hz or in ppm?** `tone169.py`: the B210 measures the tower and sends a tone at 169.625 MHz. The RTL error at 169 minus at 950: +0.079 ppm. A constant in Hz would give 0.6; one ppm for both would give 0.
- **Tuner against sample clock directly** (`tone2.py`): the B210 sends two tones ±300 kHz around 169.625 MHz. Their spacing gives the RTL's sample clock (e_s), their mean its tuner (e_c), both against the B210, whose own error is measured on the tower in the same session.
  - **e_c - e_s = +0.0805 ± 0.0001 ppm** in 6 rounds = 13.65 Hz.
  - That is a quarter of the SDM step at mix divider 16 (878.9 / 16 / 4 = 13.73 Hz).
  - At mix divider 2 the same quarter is 109.9 Hz = 0.116 ppm at 950 MHz, against the 0.12–0.14 found there.
- **Fix (f44ba01):** `lo_real = 2·xtal·(vco_div + 0.25)/65536/mix_div` when sdm ≠ 0. With sdm = 0 the SDM is off; that case is not measured and gets nothing added.

**The comparison** (`cmp2` + `cmp4`, the fixed formula). Same warm RTL, arms interleaved ABCD / DCBA per round, recalibrate `--ppm-from timing`:
- GSM-900 ARFCN 76 at 1.024 MS/s;
- LTE band 8, two cells (3575, 3676) at 1.92 MS/s;
- ARFCN 99 did not confirm in these runs;
- 2 outliers left out: a 15-SCH timing (±0.69) and an LTE carrier 1.3 ppm off (alias).

| Arm | Carrier - timing, pooled | Per cell (cmp2 / cmp4) | Wall, CPU per run (GSM / LTE) | Overflows logged |
|---|---|---|---|---|
| A: Soapy, no correction (as before) | -0.103 ± 0.029 / -0.208 ± 0.029 | -0.03 .. -0.26, depends on where the windows land | 8.7–13 s, 0.8–1.3 s / 16.5 s, 4.3–4.9 s | 0 |
| B: Soapy + NCO (fixed formula) | -0.018 ± 0.007 / -0.005 ± 0.009 | -0.034 .. +0.028 | 8.5–9.4 s, 0.7–1.1 s / 16.8 s, 4.9–5.2 s | 0 |
| C: librtlsdr direct + NCO | +0.006 ± 0.006 / +0.001 ± 0.008 | -0.023 .. +0.019 | 9.0–9.4 s, 0.6–0.7 s / 16.0–17.0 s, 4.5–4.6 s | 0 |
| D: librtlsdr direct, no correction | - / -0.192 ± 0.034 | -0.15 .. -0.23 | 8.9 s, 0.6 s / 16.9 s, 4.3 s | 0 |
| Before the fix (`cmp1`), B / C | -0.128 ± 0.006 / -0.133 ± 0.008 | all -0.12 .. -0.14 | | 0 |

- **Overflows** are counted from the logs:
  - `sdr.c`'s "SDR RX overflow!" (ERROR, printed by `sdr_read()`, which recalibrate uses);
  - SoapyRTLSDR's "O";
  - the direct path's gap, which sets the same flag.

  None appeared in any run.
- **169 MHz with the fix** (`tone2q.txt`, new session): e_c - e_s = -0.0004 ppm in 4 rounds.
- **ARFCN 76 against the 0.02 line:**
  - Soapy + NCO reads -0.034 / -0.025 (cmp2 / cmp4), -0.024 and -0.019 (single runs), +0.025 ± 0.010 (`ctl/`, 3 runs). That is a session-to-session scatter of about ±0.03; the RTL drifts up to 0.09 ppm/min.
  - The B210 interleaved with those last 3 runs (`ctl/b210_*.log`) reads -0.013 ± 0.011 at the same cell: the tower or the FCCH estimator, also on the reference device.
  - The LTE cells are within 0.02 in every session.
  - So the 0.02 line holds against the reference device, not in every single session at ARFCN 76.
- **Soapy and direct give the same LO** (A ≈ D, B ≈ C). Direct uses 0.1–0.4 s less CPU per GSM run (about 10–35 %; SoapyRTLSDR's own ring and conversion thread are skipped). Time to result is the same. The B-C difference (0.017 ± 0.008 ppm) is within 2 σ.
- **Rate side** (`old/`, default band 900 scan, the same warm RTL):

  | Binary | Rate | Result | Time to result |
  |---|---|---|---|
  | `recalibrate.old` | 1.0 MS/s (not exact, +0.027 ppm) | carrier 0.491 ppm | 27.4 s |
  | `recalibrate.s1` | 1.0 MS/s (not exact, +0.027 ppm) | carrier 0.497 ppm | 26.1 s |
  | new, no NCO | 2.56 MS/s (exact) | timing 0.443 ppm; its carrier 0.347 | 12.6 s |
  | new, NCO | 2.56 MS/s (exact) | timing 0.457 ppm; its carrier 0.438 | 12.7 s |

  - No regression: now an exact rate, half the time, no overflows logged.
  - The old binaries' carrier (+0.05 over the timing) is the uncorrected PLL step at their window.

**RTL-SDR Blog V4 (R828D), the second stick** (`v4.sh`, logs `v4grid.txt`, `v4tone2.txt`, `v4cmp/`; 5 min warm-up, DVB driver blacklisted, bias tee off before and after).
- **What the driver does differently** (librtlsdr 2.0.3):
  - the PLL reference stays at 28.8 MHz for the Blog V4; another R828D gets 16 MHz;
  - the same `r82xx_set_pll` (only `vco_power_ref` 1, which moves the `nint` limit), the same IF table, the same DDC;
  - below 28.8 MHz it tunes f + 28.8 MHz through the board's upconverter;
  - notch filters and input switching, plus GPIO 5 at the band edges, are registers only.
- **So `sdr_rtl_centre()` applies unchanged.** a7e01af allows the V4 by its EEPROM strings ("RTLSDRBlog" / "Blog V4"). Another R828D is refused, and the V4 below 28.8 MHz is not corrected.
- **Grid at 950 MHz** (mix divider 2, prediction without the quarter): 143.6 → 3.42 Hz rms, slope 1.024.
- **Tone pair at 169 MHz** (mix divider 16, without the quarter): e_c - e_s = **+0.0805 ppm in 6 rounds**, the same as the R820T: 13.65 Hz against 13.73 predicted. The quarter step holds on the R828D.
- **Quarter step per divider on the V4.**
  - Tone pair, prediction without the quarter, B210 TX gain 20 by cable, 3 rounds each, `rtl/q*.log`. The measurements outside ch 9 were authorised by the user and run by the coordinator.
  - Expected: a quarter step = 878.9 Hz / mix divider / 4.

  | RTL centre | Mix divider | sdm | Expected | Measured e_c - e_s | In Hz |
  |---|---|---|---|---|---|
  | 950 MHz (GSM / LTE) | 2 | ≠ 0 | 109.9 Hz | carrier = timing within ±0.015 ppm with it (recalibrate above) | about 110 ± 14 |
  | 452.000 MHz | 4 | 41734 | 54.93 Hz (0.1215 ppm) | +0.1124 ± 0.0034 ppm (rounds 0.1195 / 0.1124 / 0.1053, falling) | 50.8 |
  | 300.000 MHz | 8 | 59164 | 27.47 Hz (0.0916 ppm) | +0.0910 ± 0.0001 ppm | 27.3 |
  | 169.628 MHz | 16 | ≠ 0 | 13.73 Hz (0.0809 ppm) | +0.0805 ± 0.0000 ppm | 13.65 |
  | 459.100 MHz | 4 | **0** (integer-N, LO 460.8 MHz = 32 × 14.4 MHz) | 0, if the SDM adds it | -0.0010 ± 0.0002 ppm | -0.5 |
  | 459.150 MHz | 4 | 228 (0.35 % above integer-N) | 54.93 Hz | unusable: -1.46 ± 0.15 ppm, drifting 0.3 ppm per round; the two tones disagree by 30–40 Hz | - |

- **Verdict:**
  - The quarter step holds at every divider measured: 2, 4, 8, 16.
  - It is absent with the SDM off (sdm = 0), so `rtl_centre.c` adding it only for sdm ≠ 0 is right. No code change.
  - The 452 MHz rounds fall (0.1195 → 0.1053) although e_c - e_s should not depend on the crystal's drift. The first round matches the prediction; the cause is not known, and it is one point.
- **Just above integer-N** (sdm 228 of 65536, one point): the LO is not steady. The common phase wanders, so each tone's fitted frequency differs and the mean moves by about 0.3 ppm per 20 s. Seen once only.
  - Likely the SDM's fractional spurs or an unsteady lock close to an integer.
  - Not handled in code. Such a centre (sdm within a few hundred of 0 or 65536) would be worth avoiding for calibration; whether it hurts reception is not checked.
- **recalibrate**, 4 rounds interleaved, carrier - timing:

  | Cell | NCO off (`OSMO_RTL_NCO=0`) | NCO on (default) |
  |---|---|---|
  | GSM ARFCN 76 | -0.226 ± 0.009 | +0.004 ± 0.005 |
  | LTE 3575 | -0.081 ± 0.012 | -0.001 ± 0.008 |
  | LTE 3676 | -0.213 ± 0.017 | -0.014 ± 0.017 |

  - Within 0.02 ppm at every cell with the correction. No overflows logged; GSM run 8 s / 1.0 s CPU, LTE 16.7 s / 5.3 s.

**The correction by librtlsdr version (user's decision).** The quarter step is reported upstream; a fixed librtlsdr would be corrected twice.
- **Rule** (`sdr_rtl_correction_on()`, `rtl_centre_version()`, both paths):
  - without `--sdr-rtl-correction`, the correction is on only for librtlsdr up to 2.0.3, the version it was measured with;
  - a newer or unknown version: off, with one WARNING at open saying to check with recalibrate and give `--sdr-rtl-correction 1`;
  - `1` forces it with any version; the Blog-library and pre-2.0.2 refusals stay.
- **The version** comes from the real file name of the library loaded: `dladdr()` on `rtlsdr_open`, then `realpath()`, e.g. `/usr/lib/x86_64-linux-gnu/librtlsdr.so.2.0.3`. A name without three numbers counts as unknown.
- **Checked:**
  - `test_sdr_lo` covers the name parsing and the decision table;
  - on the V4 with 2.0.3, both paths log "librtlsdr 2.0.3" and correct;
  - a copy of the library named `librtlsdr.so.2.0.4` (via `LD_LIBRARY_PATH`) gives the WARNING and no correction, and corrects with `--sdr-rtl-correction 1`.

**The RTL as a libsdr driver: `--sdr-rx-rtl` (user's decision; options instead of the environment switches).**
- **What changed:**
  - The prototype became `rtl.c`, the backend on librtlsdr (`docs/SDR-BACKEND.md`, "Device drivers and their options").
  - The correction moved to `rtl_centre.c`, shared with `soapy.c`.
  - `OSMO_RTL_NCO` is replaced by `--sdr-rtl-correction 0|1`, which acts on both paths. `OSMO_RTL=direct` is replaced by `--sdr-rx-rtl`.
  - The bias tee is switched off at every open (`--sdr-rtl-bias-tee`).
  - Configure has `--with-rtlsdr`: it needs only dlopen(), the library is loaded at run time.
- **Comparison on the V4** (`rtl/optcmp/`, 4 rounds interleaved, correction on, carrier - timing in ppm):

  | Cell | `--sdr-rx-rtl` | Soapy (`--sdr-soapy driver=rtlsdr`) |
  |---|---|---|
  | GSM ARFCN 76 | -0.016 ± 0.015 (0.96 MS/s, 6.7 s, 0.80 s CPU) | -0.018 ± 0.007 (1.024 MS/s, 8.1 s, 0.99 s CPU) |
  | LTE 3575 | +0.007 ± 0.007 | +0.016 ± 0.015 |
  | LTE 3676 | +0.035 ± 0.018 | -0.026 ± 0.022 |
  | LTE run (1.92 MS/s both) | 14.6 s, 4.8 s CPU | 15.6 s, 4.7 s CPU |

  - The same within the run-to-run noise. Overflows logged: none in either.
  - The GSM CPU saving is partly the rate: the RTL driver's list has the exact 0.96 MS/s, which Soapy's list doesn't. At the same 1.92 MS/s (LTE) the CPU is the same. The decoders dominate there.
- **Split pair** `ermes -k 9 --sdr-tx-uhd --sdr-rx-rtl --sdr-samplerate 960000` (`rtl/ermes_split.log`, 40 s; today it needs `-T -R` to receive as then):
  - the B210 sent into its loopback, the V4 received by antenna;
  - 46 batches received, 0 codewords in error, no overflow;
  - the main loop's longest pass 3.6 ms.
- **Checked as well:**
  - `--sdr-rx-device-args serial=...`;
  - the automatic gain (no `--sdr-rx-gain`);
  - `--sdr-rtl-correction 0` on both paths (carrier - timing back to -0.23 / -0.26 at ARFCN 76).
- **Builds:**
  - `--without-rtlsdr`: compiles, 0 warnings; `--sdr-rx-rtl` is not an option there.
  - `--without-soapy --without-uhd`: compiles after guarding two `soapy_select_bandwidth()` calls, which never built without SoapySDR. 11 unused-variable warnings of that configuration remain, in `sdr.c` / `sdr_config.c`.
  - rpitx: not buildable here (no librpitx); to check on the Pi.

**Remaining:**
- the quarter step is measured on two units: one R820T (mix dividers 2 and 16) and one R828D Blog V4 (2, 4, 8 and 16, and sdm = 0: none);
- dividers 32 and 64 (below about 55 MHz of LO) are not measured;
- the near-integer instability is one point only;
- another R828D (16 MHz reference) and the V4 below 28.8 MHz: not corrected;
- recalibrate still says "its carrier offset carries the tuner's PLL step", which is now wrong in the default case (follow-up outside libsdr). Its `--ppm-from timing` default on an RTL stays right in every case. The line is right only with `OSMO_RTL_NCO=0` or a refused driver.

### Tests to do

1. **B210, now possible.**
   - LTE timing vs carrier, longer captures (30 s) at 3 or more frequencies per band, internal and external. Expect the carrier equal at every frequency to 0.002 ppm, and timing equal to carrier within its uncertainty.
   - With `tune_result` logged: check that the requested and actual RF LO differ only by what UHD reports.
2. **RTL:**
   - The same LTE test, tuned the old way vs the "PLL on a clean grid, the rest by NCO" method. Expect the new carrier ppm to equal the timing ppm (about -1.0) at every frequency.
   - Only clean rates.
   - Repeat kalibrate-rtl on 3 channels: does its -0.33 move with the channel?
3. **Other SDRs** (LimeSDR, HackRF, Pluto, Airspy; the user adds them later): the same test matrix, with the method from the research doc per device. Each gets a row in the evidence tables above.

## D. DSP library cleanup (after slice 2)

Rule (user): the refactor's point is one shared SDR path for all components. Guide: `docs/SDR-BACKEND.md`, "Which path to use".

| Library | Used by (2026-11-27) | Plan |
|---|---|---|
| libchannels, named libchannelizer until 2026-11-28 (pfb bank, halfband, resamp, fftc, channelizer) | libsdr for every program, osmoradio's resampler | **Keep, it's the core.** **Renamed to `libchannels` 2026-11-28** (user 2026-11-27), its own commit: directory, Makefiles, includes, comments, docs; no code change. Older entries in this file keep the old name. |
| libiqringbuf | nobody | **deleted 2026-11-28** |
| libfastmath | nobody (libcalibrate's old NCO is gone) | **deleted 2026-11-28** |
| libpolyphase | radio (osmoradio `--polyphase-resampler`) | **Moved and deleted 2026-11-28.** osmoradio now uses `libchannels/resamp.c` (flat to 15 kHz, 80 dB from half the lower rate; both audio channels in one complex resampler; outputs beyond a call carried over). See the measurements below. |
| libfft vs `libchannels/fftc.c` | old: all programs and displays; new: the bank | **Measured 2026-11-28: fftc is 4.6–10× faster; both kept for now** (15 call sites with their own conventions, calibration to re-validate). See below. |
| libsamplerate | all programs (audio ↔ DSP rate) | keep; later check whether `resamp.c` covers it |

**osmoradio: libpolyphase → resamp (2026-11-28; `~/.cache/sdrangel-rp-ermes/rest/bench/resbench.c`, `rest/cpu/`).**
- **Component.** CPU per second of stereo signal; the passband at 1/10/15 kHz is 0.00 dB for both:

  | Rates | libpolyphase | resamp (both channels in one) | Worst alias / image, old → new |
  |---|---|---|---|
  | 48 k → 240 k (TX FM) | 21.6 ms | 1.9 ms | -77 → -82 dB |
  | 240 k → 48 k (RX FM) | 30.8 ms | 2.3 ms | -50 → -83 dB |
  | 48 k → 96 k | 8.6 ms | 0.9 ms | -74 → -89 dB |
  | 96 k → 48 k | 11.1 ms | 1.0 ms | -50 → -85 dB |
  | 44.1 k → 240 k | 21.9 ms | 2.8 ms | -82 → -78 dB |

  The bench ran at 70 dB of stop band; the port uses 80. libpolyphase's cutoff sits at the lower rate's Nyquist, hence its -50 dB aliases when downsampling.
- **The whole program** (fake SDR, 9.6 M samples at 1.92 MS/s, `--polyphase-resampler`, 3 runs each), user CPU:
  - FM stereo TX: 1.35–1.37 s → 0.48–0.49 s;
  - AM TX: 1.06–1.43 s → 0.28–0.33 s.
- **Audio, end to end:**
  - **FM stereo** (old and new TX IQ through the same receiver): the test tones and every product down to -70 dB are the same (-60.6 dB at 3 kHz in both).
  - **AM, through the old and the new `--polyphase-resampler` receiver:** the tone and the products to -68 dB are the same. The new receiver's aliases at 14–19 kHz fall from -81 / -92 dB to about -100 dB.
- **Fake-SDR suite:** the 10 other cases are the same. `am_polyphase` and `fm_polyphase` differ in the IQ by design, with the same number of samples.

**libfft vs fftc (2026-11-28, `rest/bench/fftbench.c`):**
- **Speed:** fftc is 4.6–6.2× faster at 2^7..2^14 and 10× at 2^16. The results agree to 1e-11 relative, apart from libfft's 1/N scaling of the forward transform.
- **Decision: both kept for now.** libfft has 15 call sites in 9 files: displays, `sdr_status`, osmoradio's RDS scan, `ssbfilt`, `fcch_detect`, `lte_cell`, recalibrate. They pass a size per call (`m`) and rely on its sign and 1/N conventions, so each would need its own plan object, or a cache of plans in a wrapper (a thread-safety question for the displays and the status thread).
- **What switching would save:** CPU only where the FFT is a real share of the work (recalibrate's scans, the LTE search). Elsewhere a few µs per display frame.
- **The risk:** every calibration result (FCCH, LTE CFO/timing) would need re-validating on the air.
- **Next step, if wanted:** move the heavy users (`calibrate.c` scan, `lte_cell.c`) to fftc with their own plans, measured as for the resampler, then retire libfft.

**Generic pieces proposed by the LTE agent** (proposal; all still in the `lte_*` files):
1. A receiver spur finder (long FFT, peaks against the local median), so FCCH and LTE positions can be masked. B210 spurs (e.g. +424 kHz, 34 dB above the floor) pulled the LTE offset 70–80 Hz. Into libsdr or libcalibrate.
2. Phase-based offset over several spans (0.5 / 5 / 10 ms), resolving the alias and fused with the timing. Into libcalibrate.
3. Sample-clock ppm from frame-timing drift (a regression with its standard error): the clean ppm on the RTL. Shared, and for GSM too.
4. An FFT matched-filter search over offset hypotheses: later perhaps `fft_xcorr` in libfft.
5. Share one band power ranking between GSM and LTE.

Check before every merge: `grep -rlE "uhd_open|uhd_receive|soapy_open|soapy_receive|channelizer_rx_init" src --include=*.c` must show nothing outside libsdr, libchannels and test. The generic-parts proposals from the slice 2 and LTE agents go here too.

## C. ERMES: fixes and work still to do

The audit (`docs/audit/SUMMARY.md`, 19 defects) is fixed except for the items below. Fixed in:
- **4242cb8:** decoder items 1–8;
- **f375f24, d328b34, 0cf8fc1:** item 9 (control characters);
- **ba8e4f2:** items 10–13, 15 and 16.

The details for each test are in `TEST_BACKLOG.md`.

### Still open from the audit

- **14. The character-set indication** (AIT 100 AIN 0010): **done** (item 1 of 2026-11-28): sent for an alphanumeric page in a set with indicator ≠ 00000 (-4 Table 15, Fig.13 p.22), after the OPID with EB = 1; the standard set sends none.
- **17. Carrier accuracy** (±200 Hz = ±1.18 ppm). The B210 is -4.4 ppm, i.e. -745 Hz at ch 9. Fix: `--sdr-ppm` from calibration (A) after the sign check (B.4), and document it in ERMES.md. Also measure the Pi/rpitx.
- **18. Symbol rate** ±1 ppm follows the SDR clock; `--sdr-ppm` doesn't correct it. The B210 at 4.4 ppm is out of spec, though pagers don't care. rpitx is far off (192027 for 192000 S/s). A resampler trim would be the fix (later, measured CPU).
- **19. UTC grid** ±2 ms (§12.4). Locked once at the start, then counted in samples: it drifts past 2 ms after about 8 min at 4.4 ppm. **Re-lock done:** `--utc-relock dry|on` (off by default), see B, Results. It follows the device's rate; a stall of the stream (samples lost) is not seen by it and still slips the grid for good.
- **The audit's doc items:** an rpitx/accuracy section in ERMES.md, and documenting LF/CR as escapes (check after f375f24).

### Missing features, by usefulness (audit)

- **M1.** Long messages §10.4 (submessages, link counter): **done** (item 3): `submessage=` / `--submessage` (off by default), one submessage per batch of the receiver, one number, other messages between them since 2026-11-28 (`--long-exclusive`: nothing else to it meanwhile), spacing limit logged; decoder reassembly with complete/INCOMPLETE (first missing, gap by link counter, new message, 61 min time-out). Open: on-air L1 (the NEC may be edition 1: AIT 001 only).
- **M2.** Optional character sets with the indicator: **00101 Cyrillic incl. Ukrainian done** (-2 Table B.13 p.62, `generic-generic-cyrillic`, encoder and decoder). Open: 00001..00100 (Tables B.5..B.12), on-air K1.
- **M3.** A per-receiver profile in the book: type, max length, alert, priority. **Done** with M6 (42dc552). HNL and ENL were done before; SM (subsequence mask) is not in the book.
- **M4.** Automatic lastnum at low traffic (backlog N4): **done** (item 4): book `lastnum=1`, `--lastnum-interval` (default 3600 s). Reworked (user's design): low traffic = a batch's spare room (ours: -3 p.41 leaves it to the operator) - a filler after the real traffic, only if its initial address costs no codeblock (Table 1: not at J = 1) and its header and delimiter fit; also in a group call's batch and in place of a PAD (2026-11-28, -5 Fig.4: a PAD only occupies the address partition), never with a run-on, never to a member of a running group call (dropped, the pointer carries a number) or a CTA; the longest overdue first; pending up to `--lastnum-ttl` (default 600 s) from its first chance, then dropped until the next interval; cancelled by a page to the receiver waiting. The old "queue empty, priority 3" path is gone. On-air N4 open. Still open: deferred delivery, message store and retrieval.
- **M5.** -6 test-signal mode (fixed dibits, PRBS): **done** (item 5): `--test-signal <name>|list`, the streams of -6 §6.2.1, 6.2.2, 6.3.1, 6.3.2, 6.4; PRBS 2^20-1 with our generator x^20+x^3+1 (-6 names none; period tested). Bench measurement T1 open (no pager needed, needs the radio).
- **M6.** Book: saving `--book-save delayed|exit|off` (default delayed: at most every 10 s when changed, and at exit), written atomically (temp file + rename); then the profile of -3 p.153 (receiver type, max length, alert, allowed priority), used by the network (user, 2026-11-28). **Done** (item 6): `--book-save`; profile keys `type maxlen alert priority priorities umi charsets` (-3 Table 62), refused / changed with a notice per -2 §4.2, §4.4.3 and -3 p.33, p.38.
- **M7.** Per-page FIFO keys for fine-tuned network operation, as `opid=` and FLEX's keys: placement (batch / subsequence / cycle, last in batch), scheduling (send at a time), bits the standard leaves to the network (RSVD, BAI), each checked against the standard and refused with a reason. **No** error injection and **no** decoder identity mode (user, 2026-11-28). **Done** (item 7): `cycle= ssn= last= at=` (individual pages) and `--bai`; not built: RSVD (-4 p.9: zero, no information), the message in a later batch than its initial address (a `delay=` key; allowed by §10.2 "the same or subsequent batches" within the 12 s search - open, more scheduler work). Our limit, not the standard's: long messages and these keys are refused for group calls (§10.1 allows a long message as a group call).
- **M8.** JSON control-socket API: not now; an API for all components comes after the merge (user, 2026-11-28).
- Lower priority: transparent data TX, remote programming, barring/diversion, time-divided operation.

### On-air tests still open (TEST_BACKLOG.md)

| Group | Tests |
|---|---|
| Group calls | G1 (GC, long text over two batches), G2 (GA again), G3 (`--group-fig16`), G4 (page to a member right after its group text), G5 (group text sharing a batch), G6 (two calls back to back, the NEC in both / in one) |
| Long messages, interleaved | L2 (a page and a group call between the submessages; `--long-exclusive` the fallback) |
| lastnum | N1–N3; N4 (automatic lastnum as batch filler, reworked 2026-11-28) |
| Character sets | K1 (indication and the Cyrillic set 00101 on the NEC) |
| Long messages | L1 (§10.4 submessages; the NEC may be edition 1, AIT 001 only) |
| FIFO keys, BAI | F1 (`last=1`, `ssn=`, `at=` on the NEC), F2 (pages with `--bai 1`) |
| Bench, no pager | T1 (-6 test signals: carrier, symbol spacing and rate, shaping, spectrum) |
| Visitors on the NEC | X1–X4 (external bit with a foreign OPID or its home OPID, ETI = 1, NEC as a visitor). The user can test the NEC on its home network and as a visitor. |
| Order | O1, O2 |
| Two channels | C1 (group across channels), C2 (inverted polarity) |
| Receiver | R1 (a real foreign signal, weak signal), R2 (CPU) |
| PDW | D1: PDW and the decoder on every new feature |

### Group calls with other traffic (2026-11-28)

- **Done:** the "nothing else while a group call is on" was a debugging leftover (user): now each batch takes the stages first, then the pages to non-members by priority, then the lastnum fillers. A stage is never displaced: a page that does not fit waits, and while a call is on (or its text runs on) no other message runs on (`page.whole`). (Superseded by the parallel design below: a call may start in a batch whose rest ends there; earlier pages to its members no longer hold it - its entries come first.) Members: no page, no lastnum from the call's start until the batch after their text ends. The §10.8.2 12 s counted in batches (16 = a subsequence): pointer and text begin within +1..+15 of the initial address's batch, the CTAP free from +16 after the last member's (`code.h` `ermes_group_searching`, `ermes_ctap_reusable`, batch index across the hour).
- **Open:** on air G5 (NEC with other messages in its stage batches; its own stage 1 batch now may hold messages to other addresses). Decoder fixed (2026-11-28): a group text's members are counted at the batch where it commences (§10.8.2), so a text beginning at +15 and running on into +16 has them all.
- **Done (approved design 2026-11-28):** the 16 CTAPs one table for the network, up to 16 calls at once on one or several channels (the 17th waits); a CTAP free from the 16th batch after the last member's initial address on any channel (no early reallocation); members bound to one channel each, the text once per channel after its pointers, by +15 there. Admission (ours): the worst-case stages of all calls on a channel fit one batch, a text too long for a batch alone on its channel. Best effort for busy members (user): a call starts with one free member; a busy one (its run-on rest, an earlier call, with `--long-exclusive` its long message) gets its entries when free if the text can still be by +15, else dropped with one "bad luck" line. Long messages: other messages now go between submessages (§10.4 sets only order and one number; decoder counts the number once); `--long-exclusive` restores the old hold. Offline: 16 calls at once and the 17th at +16, a busy member in time and dropped, a carried rest before a stage 1 in one batch, two calls over two channels freed after both, a page and a group call between submessages. Run-on during a call (user, 2026-11-28): no channel-wide ban; a message to a non-member may run on if its rest leaves the next batch room for the calls' worst-case entries (`page.rest_max`), a longer one waits that batch; a member with open entries never runs on. Simplified (user, 2026-11-28): when a call starts its members take no new messages, what runs to them finishes, then only their group entries until the text is out; group entries go before every new message, only a rest already running comes before them; the window starts with the first initial address on the air (one that does not fit behind a rest waits). Removed: the start check for a rest in the start batch (31c904f) and the one-batch run-on block while a call waits to start; `page.rest_max` keeps a new run-on from getting ahead of a waiting entry. Offline: a stream of long run-ons (X ends where Y would start): the call starts during X, its first initial address goes in the batch where X ends, before Y, all members get the text.
- **Open:** on air G6 (two calls back to back, the NEC in both / in one) and L2 (a page and a group call between the submessages of a long message on the NEC).

### To do: scheduler verification (user, 2026-11-28)

Scheduling (group calls, run-on messages, long messages, lastnum fillers, channels, cycles) has become too complex to check by hand or with a few runs. Plan, differential testing:

1. **Rules document:** every scheduling rule, the standard with clause and page plus the user's decisions (group slots, the group queue, per-capcode hold, best effort, run-on rules, lastnum filler, long messages interleaved). Written from the standard and the decisions only, **not** from the C code.
2. **Independent reference model** (Python), built only from the rules document by someone who doesn't read `scheduler.c`. Abstract level: batches with codeword capacity, IAs/APT/PAD, pages, run-ons, group calls with slots, submessages, lastnum, cycles (HNL/ENL), channels (FSN).
3. **Deterministic C harness:** our real scheduler with a fake clock and a settable start time, plus a dump of every batch (IAs, messages, sizes). That also replaces the clock-dependent retry in `grp/check.sh` (scenario c).
4. **Scenario generator:** exhaustive for small cases (2–3 pagers, 1–2 calls, all offsets and lengths), randomized for large traffic mixes.
5. **Comparison** of model vs code per pager (what, in which batch), plus an **invariant checker** on the real output:
   - IAs descending, messages ascending;
   - group text start ≤ +15, slot reuse ≥ +16;
   - pointer before text, the same number for submessages, submessage spacing;
   - stages never displaced, no starvation.

   A difference is either a code bug or a hole in the rules; both go to the user.

**State 2026-11-28:** done - the deterministic harness `src/test/test_ermes_sched.c` (time as time
slots through `ermes_time_source`, one time slot <-> time conversion `ermes_batch_cw`), the trace
format `docs/ERMES-TRACE.md`, the invariant checker `src/test/ermes_sched/check_trace.py` with 14
hand scenarios, three seeded bugs (all caught) and 30 trace mutations (all caught), `make check` in
src/test (grp scenario c, which needed a retry on the wall clock, is group_text15_runon); the gap list
`docs/ERMES-COVERAGE.md` (the known-facts list is kept outside the repo). User decisions done: the +15
counts per channel (checker), `priority=1` with `at=` refused, the submessage spacing kept
(`long_due`), the -5 §7.1.2 Fig.4 citation, SI/SSI/ETI/BAI in the trace and checked. Fuzzing
(`src/test/ermes_sched/FUZZ.md`, 1000 scenarios): no crash or non-determinism; seven classes of
findings A-G listed in ERMES-COVERAGE.md "Fuzzing" (code bugs: the lastnum `break`, a member page on
another channel in its text's time slot, two last=1 pages, long_due ignoring cycle=/ssn=; rule
questions) - not fixed, for the user. Open: the reference model (2.) and the comparison (5.).

### Other

- **`device_drift()`** (the uncommitted experiment in `src/ermes/scheduler.c`) is gone: replaced by part B's clock monitor (92cad9d). The diff is kept in `~/.cache/sdrangel-rp-ermes/clk/device_drift_experiment.diff`.
- **Parked side bug (2026-11-28):** `--headless` with `-a none --write-tx-wave --fifo-file` runs unpaced but does not end when all pages are sent (libmobile: headless is not batch mode); the wave grew 590 MB in 3 min. Offline runs: leave `--headless` out.
- **Parked side bugs**, other protocols: FLEX/RDS wall clock, AMPS REGID, FuVSt Q = 1, C-Netz help.

## F. Calibration store and calibrating transmitters (plan agreed 2026-12-01)

The user's idea: "recalibrate rtl-sdr, save calibration data and history that osmocom can pick up,
then transmit with rpitx so recalibrate can pick it up and calibrate rpitx; some signal good for
calibration across multiple frequencies; calibration curve?", and: "pi is a good tx example but can
be used for any transmitter that doesn't have a receiver or range or some pairs".

### Slice 1: the store (recalibrate writes, every program reads)

- **One file per device**, `~/.config/osmocom/calibration/<driver>-<id>`. Under `sudo` (rpitx) the
  invoking user's home, not root's.
- **Plain text, one line per measurement, appended** (the history stays): time (seconds since 1970), ppm,
  method (GSM/LTE carrier or timing, TX loop), frequency, uncertainty, temperature if known. No
  JSON: nothing in the tree reads it, and lines are as easy for SDRangel to read later.
- **The clock source** that the device ran on is stored with it (`clock=internal`, `external`, `gpsdo`), as the
  ppm is the error of that clock: on another one the correction is not used, and the log tells why. A line
  without it counts as `internal`. A device with its own crystal only is `internal`.
- **The absolute ppm** is stored (the measurement plus what was already applied), with the sign of
  `--sdr-ppm` (positive = slow crystal, see B): a second run does not add onto the first.
- **At start** the newest entry is shown: its value, age, method and the option that gives it. It
  is used (as the default `--sdr-ppm`) only with `--sdr-calibration-apply` (088a888, user's
  decision 2026-12-04: a stored value may be stale, or measured against another of our own
  devices; applied without asking it moved a transmitter kHz off). A warning when older than 30
  days. **Tuning only:** it never narrows a filter or tolerance
  (bdbe093, the user's rule). `--sdr-ppm` given wins; `--sdr-no-calibration` ignores the store.
- **Device identity** (user: serial first, no guessing):
  - the serial when it is unique (B210, SoapySDR devices; rpitx: the Pi's board serial);
  - a generic serial (RTL `00000001`, empty): the USB port path (e.g. `3-2.1`), with one log line
    that the calibration is tied to that port and how to give the stick a serial
    (`rtl_eeprom -s <name>`); two sticks with the same generic serial: no store, say why;
  - `--sdr-calibration-id <name>` always wins.
- The identity is found before the device is opened (enumeration, sysfs), because the drivers
  apply the ppm when they tune, right after opening.
- Tests: unit test of the store (write, read, sign, history, precedence, sudo home); on the B210:
  recalibrate -> file -> osmoradio picks it up (since 088a888 with `--sdr-calibration-apply`).
- **History limit:** the newest 100 entries per device; older ones dropped when one is added
  (rewritten beside the file and renamed over it). Comments stay.
- **Default bands:** `recalibrate` searches every GSM and LTE band the SDR reaches (`--band all`;
  a user need not know their bands); with `--arfcn` GSM-900. It stops after 3 agreeing towers.

**Done and measured (2026-12-01), RTL-SDR (R820T, generic serial) on the Pi 4, GSM-900, gain 40:**

- Identity: the generic serial `00000001` -> USB port `1-1.4`, file `rtl-usb-1-1.4`, the notice
  how to give it a serial. The Pi's kernel DVB driver held the stick: unloaded and blacklisted
  (`/etc/modprobe.d/blacklist-rtl-dvb.conf`, as on the PC).
- The store applied and composed right: run 1 (nothing stored) -1.682 ppm, stored; run 2 applied
  -1.682 and measured a residual of +0.178 -> -1.504 absolute (not doubled), not stored (a tower
  disagreed); run 3 residual +0.377 -> -1.305, stored.
- **Warm-up drift:** the stick, plugged in cold, went -1.68 -> -1.50 -> -1.31 -> ~-0.2 -> +0.17 ppm
  in 15 minutes (1.85 ppm); runs during the fastest drift had towers disagree and were not stored
  (the check does what it is for). Calibrate an RTL after 15 - 30 minutes of running.
- Time: GSM-900 alone 20 s; `--band all` (34 bands out of the RTL's 24 - 1766 MHz skipped, GSM
  first, then LTE) 92 s to 4 agreeing towers (spread 0.062 ppm), but 588 s once: GSM agreed after
  33 s, then 322 LTE tries (mostly on GSM carriers and narrow peaks, "0 confirmed") because
  towers of both kinds were wanted, and the one LTE tower disagreed (the stick drifting).
- **So (user: "no signal - move along"):** without `--band` (every band) enough agreeing towers
  of any kind end the run; both kinds only when bands of both are named. LTE candidates on a
  confirmed GSM carrier are tried last (GSM and LTE share bands but not frequencies, except
  GSM-LTE spectrum sharing). A progress line per band at the default verbosity (towers so far,
  absolute ppm, time). Default run: Pi + RTL 38 s (was 92 - 588 s); B210 18 s, 4 towers at
  +4.416 ppm (stored +4.446, residual -0.030).
- **B210 `--full`:** +4.446 ppm, 26 towers agree within 0.072 ppm over GSM-900 and LTE bands 1, 3,
  7, 8, 40 (0.9 - 2.6 GHz: flat, the crystal), 467 s; stored as `uhd-30AA038`.
- **Check of the composition (RTL, one tower, back to back):** nothing applied +0.198, stored
  +0.272 applied -> +0.211 absolute, nothing applied +0.194: within 0.015 ppm.

### Slice 2: transmitters calibrated by a calibrated receiver

**Step 1 measured (2026-12-01): the Pi (rpitx, drive 1, NTP running) against the B210 (gain 25,
its stored +4.446 ppm applied; sample clock corrected in the analysis).** Test signal (FM, no
pre-emphasis, 29.4 s, a WAV through `osmoradio -T --sdr-tx-rpitx -r`): 5 s silence (the carrier),
5 s 1 kHz at 50 % deviation, tones 100 Hz - 15 kHz 1.2 s each, 11 s of a 127-chip m-sequence
(127 chips/s, the 1 s period). Scripts `~/.cache/sdrangel-rp-rds/txcal/` (gen.py, ana.py, lvl.py).

| MHz | carrier ppm (+ = slow) | wander, 0.5 s means | sample clock ppm (PN) | deviation | response 100 Hz - 15 kHz |
|---|---|---|---|---|---|
| 90.2 (run 1 / 2) | +0.244 / +0.014 | 0.137 / 0.133 | +0.01 / -0.07 | 50.0 % | +-0.04 dB |
| 169.625 | -0.035 | 0.007 | -0.12 | 50.0 % | +-0.03 dB |
| 433.92 | +0.023 | 0.008 | -0.12 | 50.0 % | +-0.04 dB |
| 463.000 | +0.020 | 0.008 | -0.12 | 50.0 % | +-0.04 dB |

- The carrier is right within the reference's own uncertainty: librpitx corrects it from NTP
  (systemd-timesyncd: frequency -11.8 ppm, so the crystal is ~12 ppm off). The sample clock is
  corrected too, to -0.12 ppm. Without NTP both would be ~12 ppm off: then a stored value matters.
- 90.2 MHz: the carrier wanders 20x more (0.13 ppm within 0.5 s) with 2 - 5x the FM noise
  (740 - 790 Hz rms), twice: rpitx's synthesis there (to confirm with a second receiver).
- Deviation and response exact: rpitx FM itself is accurate.
- PN timing: residual 0.0 - 1.1 us rms over 9 periods (the precise sample clock figure).
- Drive (169.625 MHz carrier, not compressed): 0 = -16.1 dB, 1 = -10.1 dB vs 7.
- Harmonics at drive 1 (approximate, antenna response): 2f -23 dBc, 3f -20 dBc: a band filter
  before any antenna.

**State (2026-12-01, user: stop here):** with NTP the Pi's carrier is already right (librpitx
corrects it), and so are the hosts here; a stored TX correction matters only without NTP, rarely.
Done: point 4 (e623e11: the host's crystal and NTP's correction in every recalibrate run; PC
+44.51 +- 0.63 ppm against NTP's +44.379, Pi -11.22 +- 2.31 against -11.778) and the generator of
points 1 - 2 (`--tx-test-signal`, libcalibrate/testsig.c, test_testsig; unit-tested, not yet on
the air in its live form). Not built: the analyser (point 3); the analysis is the Python scripts in
`~/.cache/sdrangel-rp-rds/txcal/` (they read the earlier WAV signal: its PN period was 0.99748 s,
the generator's is 1 s).

**Step 2 design (agreed 2026-12-01):**

1. **Test signal definition** in libcalibrate (generator and analyser share it): silence,
   1 kHz, a tone sweep, PN keying, and a short data frame about once a second with the sender's
   clocks (CLOCK_MONOTONIC_RAW, CLOCK_REALTIME, NTP's frequency and offset from adjtimex). From
   them: the sender's raw crystal and NTP's correction, its absolute time error against the
   receiver's NTP time, the delay from software to antenna, gaps (underruns).
2. **Generator in osmoradio** (a test-signal source, live, so the clock frames are current): any
   TX device osmoradio drives (rpitx under sudo, B210, SoapySDR). FM first.
3. **Analyser in recalibrate** (a TX measure mode, e.g. `--measure-tx <freq,...> --store-as <id>`):
   receive-only, the receiver calibrated by towers (its stored value); reports all of the table
   above, harmonics on request; stores the carrier ppm under the sender's identity (method
   tx-carrier, per frequency when it depends on it) only when meaningful.
4. **Host clock in every recalibrate run** (free): the SDR's sample count against
   CLOCK_MONOTONIC_RAW gives the host crystal's ppm, adjtimex gives NTP's correction. On a Pi
   the same crystal drives rpitx: it predicts rpitx's error before anything is sent.

Earlier plan text:

For any transmitter that cannot calibrate itself: TX-only devices (rpitx), a device whose RX does
not cover its TX frequency, separate TX/RX devices (`--sdr-tx-*` + `--sdr-rx-*`, two clocks). The
TX sends a known signal (a carrier with slow known keying: carrier and timing ppm) stepping over
several frequencies; a calibrated receiver measures it with recalibrate and stores the result under
the TX device's entry (for the Pi: measured on the PC, the file copied to the Pi). Gives its ppm
(rpitx: C.17 / C.18) and a curve over frequency (flat = crystal; slope or steps = PLL / fractional
divider); the history gives it over time and temperature (RTL warm-up ~0.2 ppm/min).

### Slice 3: recalibrate the RTL

With the E quirks (PLL grid + NCO, clean rates, DVB driver blacklist check, measure after warm-up).
Waits for the SDRangel session's audio tests, which use the RTL.

## State 2026-11-28

- A and B are done on `ermes`. 78c70c7 commits SDR-FRONTENDS.md.
- Handover sent to the osmocom-refactor session: fast-forward master 18c9be9 → ermes 78c70c7 (91 commits), not pushed.
- **Later on 2026-11-28, done** (345c15c … 3f315f8):
  - **B leftovers:** the real trim on the B210, the ERMES cycle re-lock (`--utc-relock`), the NMT need on the fake SDR.
  - **E libsdr fixes:** the device table, -0.60 offset, LO centred above MCR / 4, Soapy offset rule, RTL true centre computed (its NCO off: not verified at 950 MHz), `tune_result` log.
  - **D:** libiqringbuf, libfastmath and libpolyphase deleted; osmoradio on resamp; libfft kept next to fftc; libchannelizer renamed libchannels.
- **Open from these:**
  - RTL carrier against frame timing at 3 frequencies (needs longer runs or a better antenna; E);
  - rate selection preferring MCR / 2^k (E);
  - moving the heavy libfft users to fftc (D);
  - C ERMES items.

## Order (user, 2026-11-27)

1. Finish A (the slices).
2. Finish B.
3. Merge both.
4. Merge `ermes` back to the osmocom-refactor agent.
