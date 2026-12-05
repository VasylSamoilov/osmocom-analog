# The clocks of a GSM cell on libsdr: why the calls dropped, what holds them

Written 2026-12-05 after the first call that held on the Pi cell (rpitx TX
at 937 MHz, RTL-SDR RX at 892 MHz, osmo-trx-sdr at 1 sample per symbol,
osmo-bts-trx on a Raspberry Pi 4). Seven minutes until hung up; before, every
call dropped 10 to 15 seconds in.

## The problem, measured

A GSM phone takes its timebase from the carrier it locks to. It expects the
bursts on the air to come at exactly 1625000/6 symbols per second of that
carrier's clock, because in a real base station carrier and symbol clock come
from one reference. The phone re-tracks the downlink burst timing only slowly;
the handset measured corrected in half-symbol steps about every 1.9 s, which
covers at most 0.7 ppm of mismatch.

Our cell put the symbol clock about 2 ppm off its own carrier. Two parts:

- osmo-trx's Transceiver emits exactly `GSM_SYMBOL_RATE * sps` samples per
  second of GSM time, but the device ran at the integer `dsp_rate =
  (int)(GSM_SYMBOL_RATE * sps)`: 270833 instead of 270833.333 at 1 sps, which
  is 1.23 ppm by itself, one symbol every 3 seconds.
- The TX servo took its rate from the ratio of the two libsdr timelines, RX
  and TX. The RTL-SDR's timeline is fitted to USB delivery times and its rate
  estimate is noisy by 0.3 ppm per window (range measured -1.65 .. +0.38 ppm).
  The TX followed that noise on the air.

What that does to a call (B210 recording of the downlink, the BTS's uplink
measurements, the BSC's measurement reports of the phone, all of one dropped
call): the phone's uplink arrival walked -0.6 symbols per second; the BTS's
timing-advance control corrects one step per interval and could not keep up;
after about 14 s the phone reported downlink quality 7 (worst) because its
receive window had walked off our bursts; at -7 symbols the uplink left the
BTS's detection window; radio link timeout.

The B210 measures this directly as frame-timing ppm minus carrier ppm, both
against its own clock: the old live cell -1.6 ppm, rpitx playing a file with
the exact symbol rate (gsm_c0_gen) -0.26 ppm, the new live cell +0.33 ppm.

## What was implemented (osmo-trx `Transceiver52M/device/libsdr/SdrDevice`)

Three rules, all in the libsdr backend of osmo-trx, none in libsdr or rpitx:

1. **The TX rate is a constant.** The TX ring is consumed at `tx_base =
   GSM_SYMBOL_RATE * sps / dsp_rate` osmo-trx samples per device sample
   (1.00000123 at 1 sps). The device clocks its samples out at `dsp_rate` of
   its own oscillator; the carrier comes from the same oscillator; so the
   symbol clock on the air is exactly 1625000/6 of the carrier's clock. No
   servo touches this rate once the timelines are full.

2. **The RX is resampled onto the GSM clock.** The RX device has its own
   crystal (the RTL-SDR). Its stream is resampled by `rx_step = dsp_rate /
   (GSM_SYMBOL_RATE * sps) * (1 - ratio)`, where `ratio` is the RX clock
   against ours in ppm. The ratio is measured at startup while the RX listens
   to our own TX: first from the frequency it hears our carrier at (a proxy
   good to 0.3 ppm), then from the slope of the loopback lag over 10 s medians
   (the lag drifts until the ratio is right; a loop with gain 0.6 converges in
   two or three steps to within 0.1 ppm). Without the startup measurement the
   AFC trim serves as the proxy. At 1 sample per symbol the resampler takes
   the nearer sample: a line between the IQ points, or between magnitude and
   phase, bends the GMSK trajectory and every uplink burst came out
   undecodable (894 and 1374 access bursts detected, none with positive C/I).
   At more samples per symbol a line between neighbours is fine.

3. **The TX position is set once and held.** The startup measurement puts
   our TX where the RX hears it on its stamps. The host-time model of the two
   timelines disagrees with that by 12 to 19 samples and refits by a few
   samples; the servo absorbs the model's bias once and from then on holds the
   measured position. A position error that lasts moves the RX clock ratio
   (over 300 s, at most 1 ppm), never the TX rate: the crystals warm by about
   0.45 ppm in 8 minutes, and that is what the slow correction is for.

Also found on the way: the RX frequency trim must be applied from the
startup measurement (the phones lock to our carrier; 600 Hz off made the
normal bursts undecodable while the access bursts still correlated), and the
trim's later changes must not steer the clock ratio directly (a phone with a
poor AFC, the software phone, dragged the trim by 0.84 ppm).

Result of the call: uplink within +-0.3 symbols for seven minutes, timing
advance steady, 0.03 % bit errors, no bursts lost between setup and release.

## Who benefits

**Every osmo-trx-sdr configuration**, same clock or split:

- Same-device TX and RX (B210, LimeSDR, PlutoSDR) share one reference, so
  the carrier and the sample clock already agree; but the integer `dsp_rate`
  still made the symbol clock 1.23 ppm off the carrier (0.31 ppm at 4 sps),
  and the TX servo followed the timelines' noise. Rule 1 fixes both for them
  too. The RX ratio measures as about 0 there and the resampler reduces to
  the exact GSM clock.
- Split devices (rpitx + RTL-SDR, or any TX with an RX on another crystal):
  rules 2 and 3 are what make them work at all.
- A TX whose sample pacing and carrier come from different oscillators would
  not be helped by rule 1; none of libsdr's devices does that.

**libsdr** needed no change for this. Its timeline API (when a sample is at
the antenna, per device, with the clock rate estimate) is what the startup
measurement and the position hold are built on; the loopback measurement is
the generic tool. The lesson transfers to any band-mode user of libsdr whose
application counts in a clock of its own: pace the TX by a constant ratio to
the device rate and resample the RX, do not servo the TX to an RX timeline.
osmocom-analog's analog networks are not sensitive to this (their receivers
track symbol timing continuously and the tolerances are tens of ppm). The
loopback measurement's lag-slope method could move into libsdr as "the RX
clock against the TX clock" for any two-device setup; it is osmo-trx-side
code today.

**rpitx** needed no change either, and this is the positive finding: librpitx
derives the carrier PLL and the DMA sample pacing from the same clock and
corrects both by NTP's frequency estimate at start. Measured coherent to
0.26 .. 0.33 ppm, which is within what a phone tracks. Still to check: when
libsdr follows later NTP estimates (sdr_follow, 0.002 ppm/s), whether rpitx
moves the carrier and the pacing alike or the carrier alone, which would
reopen a slow version of the same gap.

## Open

- The slow servo still judges the position against the host-time timeline
  model and wandered 0.1 ppm during the call. The right long-term signal is
  the uplink arrival time the BTS measures, or the loopback lag; either keeps
  the RX ratio on the phones' clock instead of on the model.
- Downlink quality is now the weak side; see the next section.

## The downlink quality: what the phone hears, and why

During the call that held, the phone reported downlink RXQUAL 5 to 6 at a
strong level (-47 to -58 dBm); the speech was intelligible but garbled at
times. RXQUAL is the phone's estimate of the raw bit error rate, before the
channel decoder:

| RXQUAL | raw bit errors |
|---|---|
| 0 | under 0.2 % |
| 1 | 0.2 to 0.4 % |
| 2 | 0.4 to 0.8 % |
| 3 | 0.8 to 1.6 % |
| 4 | 1.6 to 3.2 % |
| 5 | 3.2 to 6.4 % |
| 6 | 6.4 to 12.8 % |
| 7 | over 12.8 % |

So 5 to 9 % of the bits arrived wrong; the software phone (B210, osmocom-bb)
measured 5.2 % on the same cell. Networks hand a call over at about 4 to 5.
At 5 the speech codec's protected bits mostly survive; at 6 whole speech
frames fail their check and are replaced or muted: the garbling.

This is inherited from rpitx, which is a clock generator whose PLL divider
is rewritten once per sample, not a modulator. rpitx playing a generated
file, without osmo-trx, shows the same damage as the live cell:

- Phase error 14.8 degrees RMS while modulating, 3 % of the windows above
  25 degrees, random in time, no slips, flat frequency response. GSM allows
  5 degrees RMS and 20 degrees peak.
- It is not the noise floor: the in-channel SNR is 21.6 dB, and an ideal
  waveform with that noise added has 2 % of its SCH bad where rpitx has 11
  to 16 % (gsm_dl_verify). The damage is the phase error.
- The unmodulated carrier measures 8.6 degrees: a part of the error is the
  PLL's own, a part comes with the modulation.

What may be gained is the part that comes with the modulation. At one
sample per symbol the PLL jumps in frequency once per symbol with nothing
shaping the phase in between; two samples per symbol (541666 S/s, above
rpitx.c's RPITX_MAX_RATE of 300000) was started as an experiment and
reverted without a result. Whether it helps is not established. The 8.6
degrees of the bare carrier are a floor software does not remove: RXQUAL 3
to 4 is the most to expect from this hardware, not 0.

## Tools

- `contrib/gsm-rpitx/gsm_dl_verify <file> <rate> [cf32|cs16] [interval s]`:
  SCH and BCCH blocks good and bad per interval, residual SNR, the frame
  timing of the recording's clock against the cell.
- `contrib/gsm-rpitx/gsm_c0_gen`: an exact-rate C0 for rpitx, the reference
  that showed rpitx itself is coherent.
- osmo-trx-sdr options: `--trx-startup-measure` (the measurement above),
  `--trx-afc <Hz>`, `--trx-no-rx-resample` (debug, RX 1:1).
