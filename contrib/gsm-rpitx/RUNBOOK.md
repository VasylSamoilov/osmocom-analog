# GSM C0 over rpitx — feasibility bench (step 1)

Can a Raspberry Pi drive a GSM BCCH carrier (C0) through `librpitx` on GPIO4,
received and decoded by an SDR? This is the first, cheapest measurement toward
making osmo-trx talk to an rpitx transmitter.

GSM downlink is GMSK: constant-envelope FM, which is exactly what the
osmocom-analog rpitx backend sends (the instantaneous frequency of the IQ, one
carrier, always on for C0 — no amplitude, no keying). The open questions are
all physical: does the Pi PLL slew +/-67.7 kHz every ~4 us cleanly, does the
DMA hold the sample rate, and does an SDR recover FCCH + SCH off the air.

## RESULT: yes, confirmed on hardware (2026-12-03)

Pi 4 -> GPIO4 -> cable/attenuator/shielded -> USRP B210, carrier 937.0 MHz
(ARFCN 10), drive level 0 (the weakest). Decoded with `recalibrate`:

| TX rate | result | BSIC | SNR | carrier offset | SCH in 10 s |
|---|---|---|---|---|---|
| 250000 S/s | **CELL CONFIRMED** | 43 (= 0x2b, as encoded) | 14.8 dB | +6046 Hz (6.45 ppm), stddev 6.1 Hz | 104 |
| 270833 S/s (native, 1 sps) | **CELL CONFIRMED** | 43 | 14.7 dB | +6066 Hz (6.47 ppm), stddev 4.6 Hz | 90 |

- FCCH detected and SCH decoded off the air; the BSIC matches what the
  generator encoded, so the whole chain (coding -> GMSK -> rpitx -> air -> SDR
  -> decode) is correct.
- The Pi 4 held 270833 S/s (541666 DMA control blocks/s) with no underruns.
- The carrier is stable (stddev ~5 Hz) but offset ~6.5 ppm: the Pi's GPCLK
  crystal vs the B210. A camping phone would need the Pi disciplined (next step).
- GPIO4 returns to input (carrier off) cleanly when the transmit ends.
- `recalibrate` says "frame timing not settled": the bench's simplified
  1250-symbol frame timing is not GSM-rigid. It still confirms on FCCH +
  consistent SCH; a real BTS timing path is a later step.

## What is here

- `gsm_c0_gen.c` — generates a GSM C0 downlink (FCCH + SCH + dummy bursts,
  real GSM channel coding) as GMSK IQ, and **self-verifies** it by decoding it
  back through osmocom-analog's own `fcch_detect` and `gsm_sch`
  (`src/libcalibrate`). If it prints `CELL CONFIRMED: YES`, the file is a valid
  cell for any receiver. `make` here (after the main tree is built).
- `--decode-os M` runs the self-test through the on-air frequency staircase
  (one frequency held per TX sample, as rpitx emits), to predict decode at a
  given TX sample rate before touching hardware.

### Self-test results (software, no hardware)

| TX rate | TX sps | FCCH | SCH good / consistent | cell |
|---|---|---|---|---|
| 1083333 (4 sps reference) | 4.0 | 40 | 31 / 31 | CONFIRMED |
| 541666 | 2.0 | 40 | 31 / 31 | CONFIRMED |
| 270833 (native GSM rate) | 1.0 | 40 | 31 / 31 | CONFIRMED |
| 250000 (current rpitx cap) | 0.92 | 40 | 37 / 37 | CONFIRMED |

The waveform and channel coding are correct, and the SCH survives even when the
TX sample rate is at or below the GSM symbol rate. This does **not** include DMA
jitter, PLL slew, square-wave harmonics or RX noise — that is what the hardware
test below measures.

## The rig

- **TX**: Raspberry Pi 4 (`pi4`), GPIO4 -> cable -> attenuator -> shielded box.
  `librpitx` installed, `force_turbo=1`, `gpu_freq=250`.
- **RX**: USRP B210 on the dev host (serial 30AA038), inside the same shielded
  path. (An RTL-SDR works too: `--sdr-rx-rtl`.)
- **Carrier**: ARFCN 10 = **937.0 MHz** (GSM-900 downlink, 8 MHz clear of the
  Pi 4's 945 MHz PLL integer step). Filter the GPIO output: it is a square wave
  with strong odd harmonics. Keep it in the shielded/cabled path — GSM-900 is
  licensed spectrum.

## Phase A — first light at 250 kHz (no source change)

The current backend caps the sample rate at 250000 S/s (`RPITX_MAX_RATE` in
`src/libsdr/rpitx.c`). 250000 is allowed as-is and decodes in simulation.

Transmit (on the Pi, as root for DMA/PLL/GPIO):

    # file generated on the dev host at the native GSM rate, resampled to 250 kHz by osmoconvert
    sudo ~/projects/osmocom-analog/src/osmoconvert/osmoconvert \
        -i ~/gsm_c0_tx.cu8 -t cu8 -r 270833 \
        -o sdr -f 937000000 \
        --sdr-tx-rpitx --sdr-samplerate 250000 --sdr-rpitx-drive 0

Receive + decode (on the dev host, B210):

    ~/projects/osmocom-analog/src/recalibrate/recalibrate \
        --sdr-uhd --band 900 --arfcn 10 \
        --sdr-rx-gain 40 --sdr-no-calibration -j

Result (measured): FCCH detected, SCH decodes, **BSIC 43 (NCC 5, BCC 3)**,
offset +6046 Hz (6.45 ppm), SNR 14.8 dB, level -13.9 dBFS at RX gain 50.

`pinctrl get 4` on the Pi shows the carrier: `a0` = on, `ip` = off.

Note: `osmoconvert` output to rpitx is enabled by a one-line change to its
guard (`src/osmoconvert/main.c`): rpitx sends only the phase of the IQ, which
is exact for a constant-envelope signal like GMSK, so it is allowed with a
notice instead of refused.

## Phase B — native 270.833 kHz (raise the cap)

To transmit at the true GSM symbol rate (1 sample/symbol), raise the cap:

    # src/libsdr/rpitx.c
    -#define RPITX_MAX_RATE   250000
    +#define RPITX_MAX_RATE   300000   /* GSM C0 needs 270833 (1 sps); C0 is always on, no keying */

Rebuild (`make -C src/libsdr && make -C src/osmoconvert`) and transmit with
`--sdr-samplerate 270833`. Measured: the Pi 4 held 270833 S/s (541666 control
blocks/s, 2 per sample) with no underruns, same SNR as 250 kHz. 2 samples/symbol
(541666 S/s) would be ideal GMSK but needs ~1.08 M blocks/s — not yet tried.

## Caveats / what this is not

- Not a BTS: no uplink, no real System Information, frames are exactly 1250
  symbols. It proves the **physical downlink path** (carrier, FCCH, SCH), not a
  camping phone. A phone needs correct BCCH/SI and a stable, accurate clock.
- The Pi clock is a few ppm off; a phone wants the downlink within ~0.1 ppm, so
  a real cell would need the Pi disciplined (GPS/NTP + `--sdr-tx-ppm`) — a later
  step, measured here first.
- osmo-trx integration proper: add a `RadioDevice` backend, or (cleaner) run a
  small libsdr-rpitx + librtlsdr process behind osmo-trx's `device/ipc`. Decide
  after this bench says the RF path is good enough.
