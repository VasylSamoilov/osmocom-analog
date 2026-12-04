# osmo-trx on libsdr: TODO

- [x] **recalibrate does not confirm a real osmo-bts cell** (osmo-trx-sdr TX
  file, ARFCN 10, BSIC 43). `gsm_sch` + `fcch_detect` alone decode the same file
  cleanly (39/39 SCH consistent, BSIC 43), the FCCH is exact (-0.5 Hz +- 0.4 Hz
  with --full), but recalibrate reports FCCH SNR 9.3 dB (the gsm_c0_gen file:
  17.3 dB), ~67 FCCH detections in 2 s where ~43 are expected, and 0 SCH:
  "too weak to confirm" / "frame timing not settled". So the fault is in
  recalibrate's per-channel chain / FCCH gating with a real BTS signal (dummy
  bursts and real CCCH content around the FCCH), not in the decoders.
  Repro: decode a TX file of osmo-trx-sdr with --sdr-tx-file (see the runbook).
  **Root cause found:** fcch_detect also reports a recurring false FCCH at a
  -16939 Hz offset (a tone at +50.77 kHz), SNR 6.9 dB, in most chunks; the
  true ones are -0.6 Hz at 17.3 dB. Most likely the standard dummy burst on
  the idle timeslots 1-7 (gsm_c0_gen fills with random bits, so its control
  file passes). calibrate.c averages both: -12 kHz, mean SNR 9.9 dB, "too
  weak", and SCH gets the wrong offset (0 decoded). Fix: in calibrate.c, keep
  per channel only the FCCH within a few dB of the strongest (start again when
  a much stronger one comes), and/or make fcch_detect reject the dummy burst's
  tone (its length / the frame pattern).
  **Fixed 2026-12-04:** fcch_detect rejects a tone that is there a timeslot
  before or after at the same frequency (FCCH_REPEAT_MAX: the dummy burst on
  every idle slot, a spur), so scanning goes on to the real FCCH; calibrate.c
  uses only the strongest FCCH group per channel (dominant_offset()) for the
  SCH search and the result. The osmo-trx 4 sps TX stream: 48 of 50 FCCH
  true, -0.67 Hz, confirmed (before: 1 true, 4 false, -13551 Hz, not
  confirmed); over-the-air and 1 sps recordings unchanged. Live B210 against
  real towers: 5 confirmed (255-01, 255-03) agree at +4.398 ppm (spread 0.007).
- [x] UHD / SoapySDR TX timeline (2026-12-04): UHD stamped from the device
  clock; every UHD/SoapySDR TX paced by send() (no time stamps, splits)
  from when the sends return (late only, the device's buffer a fixed delay,
  restarted on an underflow; sdr_timeline_t same_clock, delay_unknown).
  Unstamped UHD is paced by send() now (it ran dry ~80/s). UHD time stamps
  at the rate the device runs (a B210 runs 0.003 ppm under 1083333: stamped
  TX moved 0.2 samples a minute). The loop back searches +-25 ms and tells
  slot and frame (a multiframe). B210 numbers in the commits.
  Open:
  - [x] A split of two devices (2026-12-04): B210 TX + an RTL-SDR RX on its
    own crystal (RX clock +46 ppm against the TX's +40), loop back through
    the air: 13492, 13502, 13481 samples at 3 restarts (p5..p95 +-20),
    every reading unique, no underflow, no late, no resync; startup
    measurement: -16.5 after (UHD TX), +2.5 (SoapySDR TX). The two lines'
    rates are fitted apart (no same_clock), so it is noisier than one
    device (+-20 against +-7): a longer rate fit would help.
  - [x] SoapySDR (driver=uhd) TX measured -5038 samples, UHD +13505 (same
    B210; SoapyUHD calls UHD's send() as it is). The send() calls' times: UHD
    took 63290 samples before it blocked, SoapySDR 44734 - the difference,
    18556, is the offset's. libsdr sent SoapySDR 1 ms chunks (1083), UHD
    its MTU (2040): UHD sends a packet a call and the B210 holds packets,
    so smaller ones held 17 ms less. SoapySDR gets its MTU now as well:
    13508, as UHD.
  - [x] After --trx-startup-measure the send() line settled 20..45 samples
    off 0: measured while the timelines filled. It waits for them now.
  - [ ] A split (two crystals) still wanders after the startup measurement:
    +4 median, -6..+21 (B210 TX, RTL-SDR RX, 5 min). The ratio of two
    lines' rates, each fitted to host times.
  - [ ] Channel-mode SoapySDR sends MTU-sized TX chunks now: ERMES via
    SoapySDR on a B210, 150 s: no TX events, 192 of 194 of its own batches
    clean (2 with a codeword in error, TX gain 0 over the air; via UHD 0 of
    259). Other SoapySDR devices (larger MTUs, capped by the ring) untried.
  - [x] The send() line's alignment was noisy by about +-10 samples at 4 sps
    (p5..p95; stamped +-0.01). SdrDevice follows it over 30 s now (was
    10), and the startup measurement waits for full timelines (~39 s).
    After it (5 min, one run each): UHD unstamped +0.3 (-1.1..+2.2),
    SoapySDR +0.4 (-2.5..+2.8).
  - [x] SdrDevice at an SDR rate with no small ratio to the DSP rate (B210
    1083333 at 1 sps): the resampler's design (1083333 phases: 69 million
    taps, 5 s and 1.1 GB a direction) outlasted osmo-bts' wait, the cell
    stopped. libsdr's open refuses more than 4096 phases now, naming a rate
    that does (1083332); osmoconvert (offline) still converts them.
  - [x] Channel mode with unstamped UHD (paced by send() now): ERMES on a
    B210, --sdr-timestamps 0, 200 s: no TX device events (underflow, seq,
    time), its own 259 batches decoded off the air without a codeword in
    error; latency the 50 ms ring and the B210's 12.5 ms.
  - [x] cnetz -M on a B210: Clock RX=-6.2 TX=-6.1 ppm (4 min), the monitor
    -4.8 ppm against UTC (hours, earlier): both slow. -C takes -M's value as
    it is: with -C -6.2,-6.1 it read -1.6 (towards 0; -M needs hours to
    settle). The monitor named -S (C-Netz's --sysinfo): -C now.
- [ ] libsdr log categories registered with osmo-trx's logging.
- [ ] RX gain / TX power from osmo-trx at run time.
- [ ] **Persistent calibration can hurt operations.** libsdr loads
  `~/.config/osmocom/calibration/<device>` silently at every open. On
  2026-12-03, recalibrate measured the Pi rpitx cell with the B210 and stored
  the *Pi's* error (+6.474 ppm, "gsm-carrier") as the B210's calibration; every
  later B210 user (osmo-trx-sdr) was then tuned ~6 kHz off without asking.
  It hit the RTL too: a stale -0.524 ppm was applied while the stick is
  really +5.18 ppm fast, so the uplink came in 4.6 kHz low and no RACH was
  detected.
  **Decision (user): a stored calibration is never applied automatically; it
  is only printed to the user** (value, source, age, and the option to apply
  it, e.g. "--sdr-rx-ppm -5.18"). Applying it takes the explicit option.
  Workaround until then: --sdr-no-calibration in dev-args.
- [x] **rpitx follows the Pi's crystal, measured against NTP's time** (2026-12-04).
  librpitx sets the PLL once, at open, from the kernel's NTP frequency (0 when
  NTP is not synchronized). That frequency is NTP's control loop, not a
  measurement: systemd-timesyncd restarted moved it from -10.4 to -3.8 ppm on
  the Pi (the crystal had not moved) and it crept back over hours; with it the
  DL was 0.77 ppm off the real towers (B210 cross-check). Now libsdr:
  - logs the NTP state at open (an error when not synchronized);
  - measures the crystal itself, CLOCK_MONOTONIC_RAW against CLOCK_REALTIME
    (sdr_crystal.c: a point every 10 s, a fit over 1-4 h, restarted at lost
    sync or a step; a worst-case bound from the kernel's estimated error);
  - follows it once certain to +-1 ppm (timesyncd: ~35 min, chrony with its
    0.84 ms: ~28 min), slowly (sdr_follow.c: 0.002 ppm/s, ~1.9 Hz/s at
    937 MHz, never a step), a change over 1 ppm held until it stays 10 min,
    within 30 ppm of the PLL's setting (clear of the PLL's step);
  - sdr_tx_freq_error(): our carrier's error against that measurement;
    SdrDevice turns the RX by its changes since the startup measurement (the
    phones follow our carrier), through the same slow follower.
  Fuzzed in simulation (contrib/osmo-trx/fuzz_crystal.c: the real rpitx.c,
  sdr_crystal.c, sdr_follow.c; DMA, NTP, clocks faked; build line in the file):
  carrier and RX turn never faster than the slew, nothing invalid followed;
  after 4 h the carrier is 0.19 ppm off the truth with timesyncd-like NTP
  (following its frequency: 3.5 ppm), 0.021 ppm with chrony-like NTP (0.11).
  The Pi runs chrony now (installed 2026-12-04, replaces timesyncd).
- [x] **The crystal measurement after the first night** (2026-12-04). Overnight
  (7.5 h, chrony) two things showed:
  - At 03:16 chrony slewed a bad sample in: the kernel's frequency -9.25,
    +0.78, -6.16, -8.00, -9.35 ppm, two minutes each, the time ~1.7 ms off
    the line and kept there. The bound grew, the carrier held (following the
    kernel's frequency would have jumped ~10 kHz), but the straight fit
    through that level shift was 0.4 ppm off for hours.
  - chrony's estimated error (its offset SD, reference.c: offset_sd +
    elapsed * frequency_sd) grew to 8 ms at poll 1024 (its sources disagree:
    +3.5..+4 ms and one at -15 ms): over 4 h that alone is 1.1 ppm, so the
    measurement was not certain any more and the carrier held for good.
  Now:
  - sdr_crystal.c: while the time's rate over 60 s is off the line by more
    than 5x its usual scatter (1 ppm at least), NTP is slewing: those points
    are left out, the points after them a new segment; one slope through all
    segments, each its own level; the bound weighs each segment's ends.
    Slewing for longer than 30 min: the crystal moved, start again. Fits over
    1, 4 and 8 h, the most certain one. But NTP that runs the time at a wrong
    frequency and slews it back at each poll (a sawtooth: timesyncd started
    again) would make each tooth a segment, their slope the wrong frequency:
    with 3 segments or more that disagree with one level through them, that
    one level (the sim's sawtooth world: 4.7 ppm off without it, 0.08 with).
  - rpitx.c: certain at 1.0 ppm, not certain any more only past 1.5. Not
    certain, a carrier outside the bound moves to its edge (towards the
    truth, not past it as far as the bound, i.e. NTP's own error estimate,
    holds): NTP not synchronized at the start (the PLL not
    corrected at all, 20 ppm off) no longer stays off for hours.
  - sdr_tx_freq_error(): the carrier's moves since the start minus the
    crystal's, the latter only between certain fits one after the other (an
    estimate that is revised is not the crystal moving: the turn was 1061 Hz
    while the carrier moved 750 Hz).
  - fuzz_crystal.c: worlds like chrony at poll 1024 (8 ms, a slew now and
    then) and a sawtooth, seeds that start right with a steady crystal
    (following must not spoil them), the carrier's error counted always (it was only while followed),
    "never worse than holding" asserted; and a replay mode for real points
    (a logger: raw, realtime, ntp_adjtime's freq, esterror, maxerror,
    status, state, every 10 s). The Pi's real points: a scatter of 0.001
    ppm; the 03:16 slew put into them is found at once, 37 points left out,
    the slope unchanged (a straight fit: ~1 ppm off).
  NTP is the user's, whatever servers it has (the Pi's: one 15-20 ms off the
  others, chrony's estimate 8 ms): nothing is excluded or changed, it is
  estimated. libsdr logs NTP's estimated error at the start and when it
  changes much, with how long the crystal takes to be known at it (8 ms:
  4.5 h; until then the carrier moves only to the bound's edge), and above
  2 ms a recommendation (servers that agree and are near: one on the LAN, a
  GPS reference; 'chronyc sourcestats' shows how they disagree); timesyncd,
  which does not say its error, is told so (1 ms assumed).
- [ ] **libsdr: follow every device's drift in the long run (planned).** Today
  only rpitx follows (NTP), and the RTL's drift is followed by osmo-trx's GSM
  AFC (SdrDevice). In libsdr, for any device, RX or TX, with or without time
  stamps, one device or split TX/RX:
  - signal free: a device whose LO and sample clock share one crystal (RTL,
    most SDRs) shows its crystal error in its sample timeline (sdr_timeline:
    the rate against CLOCK_MONOTONIC_RAW) once the host clock's own error is
    taken out (NTP's frequency, libmobile/clock_monitor). Follow it slowly
    (sdr_follow), per device, logged; the RX by an NCO turn or a retune, the
    TX by the device's frequency.
  - signal based: an API for the application's estimates (GSM bursts, the
    pager AFC in libmobile/afc.c): sdr_rx_freq_trim(), applied in libsdr, so
    SdrDevice's own rotation moves there and every program shares it.
  - the TX error (sdr_tx_freq_error) for every TX device, not only rpitx.
  - the startup loopback (our TX heard by our RX) stays in the program: it
    needs our TX.
- [x] Before upstreaming: remove the SDRDEV_DUMP and RPITX_PLL_LOOP debug hooks (2026-12-04).
