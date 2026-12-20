# Palm VII and the base: frequency, crystal, AFC and the Palm's own correction

For anyone running our Mobitex base (`tools/mobitex/sdr/base-run.sh`, USRP B210) with a real Palm VII (Palm OS 3.2).
It covers the channel plan, the base's crystal and `--sdr-ppm`, the base's uplink AFC, and how the Palm corrects its own
reference oscillator ("aging"). It ends with how to set the base for a given Palm and what is still open.

Marks: **[std]** the MIS text (line numbers of `mis_open.txt`, see `01-mis-spec.md`), **[code]** the Palm OS 3.2 NetIF
(Mobitex radio layer) at the given file offset, **[meas]** measured on air with our base and the real unit, **[inf]**
inferred, **[open]** not known. `g` is the NetIF's globals block (`g = *(UInt32 *)0x2F2`); `g+0x1574` is a word in it.
r = base frequency minus Palm frequency, in ppm (the same on both links: each end derives both from one reference).

## 1. Channels and frequencies

| | value | source |
|---|---|---|
| Formula, FBI 4 (900 MHz, 8 kb/s) | f = 890 MHz + ch × 12.5 kHz | [std] L9406, L9484 |
| Pairing | base TX = mobile TX + 39 MHz = mobile channel + 3120 | [std] L9457-9461, tables L9527-9716 |
| Our pair (Table 4.3, block T) | mobile 861 = 900.7625 MHz, base 3981 = 939.7625 MHz | [std] L9707 |
| Downlink channels the Palm accepts | 3601..3990 (0xE11..0xF96), 935.0125-939.875 MHz | [code] PrvChannelInRange (`05-palm-firmware-findings.md`) |

How the Palm tunes [code]:
- The synthesizer word (0xA406): f = ch × 125 + 0x87CDA0 in units of 100 Hz. 0x87CDA0 = 8 900 000 = 890.0000 MHz, so
  this is the MIS formula. The 100 kHz comparison frequency and a 0..7 fraction give the 12.5 kHz steps.
- TX (0xA37C) uses the TX channel unchanged. MobitexSetChannel (0x489E) sets TX = RX − 0xC30 (3120 channels, 39 MHz).
- RX (0xA386) subtracts 0xE10 (3600 channels, 45 MHz) first: the first LO is 45 MHz below the downlink.
- Nothing in the TX chain reads a received frequency error. The Palm has no AFC on transmit: its uplink is
  (890 MHz + ch × 12.5 kHz) × (1 + error of its own reference oscillator). Only the aging of section 4 moves it.

1 ppm is 900.8 Hz on the uplink and 939.8 Hz on the downlink of our pair.

## 2. The base's crystal and `--sdr-ppm`

- `--sdr-ppm` scales the carrier only (TX and RX of the base), not the symbol rate. **Positive means a slow crystal**,
  the value `recalibrate` prints; checked on air (`docs/SDR-CLOCK-CALIBRATION.md`, "Sign of `--sdr-ppm` (B.4) on the air").
- Our B210: **+4.364 ppm** puts it on frequency (recalibrate against GSM towers, 2026-12-19). Earlier tower runs gave
  4.37-4.47 ppm (same document).
- The base's own frequency error is then about (`--sdr-ppm` − 4.364) ppm.
- `base-run.sh` takes it as `PPM=<value>` (default 0, i.e. the B210 about 4.4 ppm low).

The Palm VII unit on our bench, 2026-12-19 [meas]: about **−5.2 ppm**, its uplink about 4.7 kHz below 900.7625 MHz.
`--sdr-ppm -0.8` puts the base on the Palm (−0.8 − 4.364 = −5.16 ppm). The base then read the Palm's bursts at
−50..−70 Hz, r = +0.07 ppm. That is why the base was run with `--sdr-ppm -0.8`. Section 4 shows that this setting
makes the Palm step its own frequency down. Use section 5 instead.

## 3. The base's uplink AFC (commit e686a49d2)

The uplink receiver uses the pager receivers' AFC (`src/libmobile/afc.c`, `src/mobitex/dsp.c`):
- While it searches for the sync, each bit goes into the AFC's history. When the mean of the last 32 bits is more than
  half a deviation (1 kHz) off, the slicer is centred on it.
- At the sync, the matched bits (the last 8 of the bit sync and the frame sync) are fitted by least squares to their
  levels. The DC is the burst's offset. A fit whose deviation is not 0.6 to 1.6 of the GMSK's sync level is taken as noise.
- A burst more than 1 kHz off is sliced around its offset. The demodulator is trimmed onto its carrier (at most 6 kHz,
  `RX_AFC_RANGE_HZ`). The channel filter is narrowed from 20 kHz (Carson, kept for hunting) to 16 kHz for the frame.
- At the end of the frame the trim is cleared and the hunting filter set again. The hunt centre stays at 0
  (`afc_set_each_reception()`), so one mobile's offset never carries over to the next burst.
- Measured offline (438 frames of a real mobile, moved in frequency): 437 or 438 frames decoded from −8.8 to +9.3 kHz,
  with 0 or 1 bad block; 431 at −10.8 kHz. Each logged offset was within 140 Hz of the moved carrier.

Once per frame, at INFO (`-v 6`, as `base-run.sh` runs it), with the MAN when the first block gives it:

```
RX burst offset -1867 Hz, MAN=01B001 (deviation 1393 Hz).
```

The offset is the Palm's TX minus the base's own idea of the uplink channel. It is relative to the base: it already
contains the base's crystal error. With the base at error e_b and the Palm at e_p (ppm):
offset ≈ (e_p − e_b) × 900.8 Hz = −r × 900.8 Hz. Raising `--sdr-ppm` by 1 lowers the offset by about 901 Hz.
`base.log` carries terminal colour codes; strip them before parsing (`sed 's/\x1b\[[0-9;]*m//g'`).

## 4. The Palm's own frequency correction ("aging")

The Palm steers its reference oscillator (a VCTCXO, tuned by a DAC) so that the frequency error it measures on the
downlink reaches a factory set point. All addresses are NetIF file offsets [code] unless marked.

### 4.1 The measurement: g+0x1574
- The DSP reports a frequency error word with every frame header: DSP message 4 (header-only frame, 0xAD3E) and
  message 5 (header of a frame with blocks, 0xAD80), second word, into g+0x1574. Signed 16 bit.
- The ROM token `mbtx` (copied to g+0x18FE at net up) scales it: 3584 counts = 1000 Hz (token +0x00/+0x06, ComputeAging
  0x9C10). On air it fits about −3190 counts per ppm of r, −3.4 counts/Hz at 937 MHz [meas].
- **A higher base gives a lower word** [meas].
- The set point is 0xDF00 (token +0x24, g+0x1922), the dead band ±0x059A counts (token +0x26, g+0x1924), about ±400 Hz.

### 4.2 When it requests a step
A frame counts as a request (0xB07E, called after the last block at 0xAE3E and 0xAEB0) only if all hold:
- it carries at least one data block (header-only frames never count). Any frame type does: FRI, SVP, ACK, MRM.
- the Palm is in normal listening mode, MAC mode 1 (`cmpi.b #1,$12EF`);
- every block of the frame was good (g+0x12F0 = 0);
- the signal of the last block is at least 23 dBµV (g+0x1578 ≥ 0x17);
- |g+0x1574 − 0xDF00| ≥ 0x059A.

Every third request (task case 11, 0x20BC, count g+0x82C) is one attempt, PrvProcessAgingRequest (0xD4). The three
requests need not be consecutive. The attempt goes on only if:
- no earlier step is still being judged (g+0x16D4 = 0; otherwise the three requests are thrown away);
- the temperature code read now equals 0x13 (19) exactly (0x100..0x10E, `cmp.l` against g+0x1926, token +0x28).
  The code is 5 bits (g+0x1584 & 0x1F) from a sensor read through the DSP (0xA154). Its unit is [open]. There is no
  window: 18 or 20 does nothing. (Transmitting is allowed from 14 to 25, 0x98D0; that reading is separate.)

### 4.3 The step
- The median of the three requests is the error (0x168..0x16E).
- ComputeAging (0x9C10): correction = −error × 1000 / 3584 Hz. The target DAC comes from the token's table: DAC 98 / 133 / 174
  for −4290 / +165 / +4882 Hz.
- The step is clamped to **±3 DAC counts** (0x9C4C..0x9C68). One count is about 120 Hz at 937 MHz, so a step is about
  0.38 ppm (about 346 Hz on our uplink). Any error over about 1300 counts already gives the full 3.
- **Higher DAC = higher frequency** ([code] table; [meas] steps below).
- The rule: median word above 0xE49A (0xDF00 + 0x059A) → DAC −3, the Palm goes **down**. Below 0xD966 (0xDF00 − 0x059A)
  → DAC +3, the Palm goes **up**. In between nothing happens.
- ApplyAging (0x9CBA) halts the DSP, writes the two DACs over the DSP's serial bus (device 0x38: channel 1 = g+0x1972, the
  oscillator DAC; channel 0 = g+0x1974), updates g+0x1976 (DSP parameter block) and g+0x1978 (position in Hz), and
  restarts reception. The applied counter g+0xF68 goes up by one.

### 4.4 Judging, undo, cancel
- Judging (PrvProcessAgingInProgress 0x1C6) takes the next three headers of SVP, FRI or own frames. It compares the median
  distance from 0xDF00 with the error before the step. Strictly smaller keeps the step. Otherwise UndoAging (0x9D22)
  restores all four values. **This undo is not counted anywhere.**
- MobitexTestAndRestoreFreqCorrection (0x49D0) cancels a step that is still being judged, and clears the request count.
  It runs at net down and at battery-save sleep (both through MacDeinit 0x472E), and at the start of a channel scan
  (QuickScan, 0x7AA4). **Only this counts as "undone"** (g+0xF6A).
- So a whole cycle (3 requests, the temperature match, 3 judging frames) must fit in one awake period.

### 4.5 Where it is stored
- The NV preference `'ram_'` #1 (28 bytes; +0x14..+0x1B = g+0x1972, 0x1974, 0x1976, 0x1978) is loaded at net up.
- It is written to flash at every net down (PrvMobitexDown, 0x9C6..0x9D0), at MobitexEnterGman (0x77EE) and at NetLib
  setting 0x8001. A step is lost if the Palm loses power before the next net down.
- Factory values from the token (+0x2A..+0x31): DAC 0x83 (131). The unit's NV log shows the DAC as 0x83 → 0x80 → 0x83 →
  0x80 → 0x83 before our tests: earlier −3 steps that later returned.
- `'ram2'` #1 (0x60 bytes) would replace the whole token, including 0xDF00, 0x059A and 0x13. This unit has none.
- No network command, NetLib setting or DSP command starts a calibration or writes the DAC. Only received frames do.

### 4.6 The set point is not zero offset
0xDF00 is reached with the **base about 1.2-1.3 ppm above the Palm** on our bench, not with the base on the Palm [inf from
the measured slope and the steps below]. A base exactly on the Palm reads about 0xEE70, above 0xE49A, so the Palm steps
down. In terms of the base's AFC line:

| AFC offset of the Palm's bursts | r (base above Palm) | the Palm does (temperature code 19) |
|---|---|---|
| above about −0.7 kHz | below about 0.8 ppm | steps down, 0.38 ppm a step |
| about −0.7 to −1.5 kHz | about 0.8 to 1.7 ppm | nothing (quiet band) |
| below about −1.5 kHz | above about 1.7 ppm | steps up, 0.38 ppm a step |

The band edges come from the word, which scatters by about ±650 counts (±0.2 ppm) per header. Near an edge, some frames
request and some do not: a step was seen at −809 Hz, and none during long stretches at −1117..−1165 Hz.

### 4.7 On-air evidence, 2026-12-19/20 [meas]
The base's AFC line (in `base.log` of each run), and MbxTest's counters (`ctr` lines: frq applied/undone, off word, temp
code/reference). The walk set `--sdr-ppm` to one value after another, with two MbxTest All runs at each, and ended at
00:28 on 2026-12-20 at +4.4 (the second table). "At −0.4" re-scales each offset to `--sdr-ppm -0.4`:
offset + (ppm + 0.4) × 900.8 Hz. It is the Palm's own frequency in a fixed frame.

| time | `--sdr-ppm` | AFC offset (Hz) | at −0.4 | frq | off word | temp | what happened |
|---|---|---|---|---|---|---|---|
| before the walk | −0.8 | −50..−70 | about −420 | | | | base on the Palm |
| 23:28:56 | −0.4 | −432 | −432 | 0/0 | 0xEA5E | | start: word above 0xE49A |
| 23:30:32 → 23:30:36 | −0.4 | −401 → −782 | | | | | **step down** |
| 23:31:55 → 23:32:00 | −0.4 | −809 → −1129 | | 2/0 | 0xDDA9 | | **step down** (word now in the band) |
| 23:33 .. 23:39 | 0.0 | | | 3/1 | | | one applied and one cancelled (the network closed for an MbxTest install [inf]); no net change (−1134 before, −1128 after, at −0.4) |
| 23:40:45 | 0.0 | −1488 | −1128 | 3/1 | 0xDAA7 | 18/19 | on the lower edge |
| 23:43:53 → 23:43:56 | 0.0 | −1482 → −1154 | | 4/1 | 0xDE76 | 19/19 | **step up** |
| 23:56:01 | −0.6 | −621 | −801 | 4/1 | 0xE7D1 | 18/19 | word above 0xE49A (0xE683 at 23:57:49) |
| 23:59:57 → 00:00:04 | −0.6 | −600 → −965 | | 5/1 | 0xE0A9 | 19/19 | **step down** |
| 00:01:29 | +0.4 | −1867 | −1147 | 5/1 | 0xD3FB | 18/19 | word below 0xD966 |
| 00:02:20 → 00:02:22 | +0.4 | −1830 → −1511 → −1138 | | 7/1 | 0xD400 → 0xDE09 | 18 → 19 | **two steps up** |
| 00:02:22 .. 00:06:13 | +0.4 | −1117..−1164 (median −1155) | about −434 | 7/1 | 0xDDB0..0xDE2C | 19/19 | quiet |

What this shows:
- Each step was about 320-390 Hz on the uplink, 0.36-0.43 ppm: the 3 DAC counts of section 4.3.
- Each step brought the word toward 0xDF00, down when it was above 0xE49A and up when below 0xD966. Where the counters
  show the temperature, the snapshot after each step read 19; it read 18 much of the rest of the time.
- The quiet band held at −1117..−1165 Hz for minutes, with the word at 0xDDA9..0xDE76.
- After three steps down and three up, the Palm's frequency at −0.4 is back at its start value: −432 Hz, now about −434 Hz
  [inf: the DAC itself was not read].

The rest of the walk, one step of 1 ppm every two All runs (median AFC offset of the Palm's frames over the step; `frq`,
`off` and `temp` from the last snapshot of the step):

| from | `--sdr-ppm` | AFC offset median (Hz) | frq | off word | temp | MRM sends / repeats |
|---|---|---|---|---|---|---|
| 00:06 | +1.4 | −1321 | 10/2 | 0xDAF9 | 19/19 | 53 / 2 |
| 00:12 | +2.4 | −1175 | 15/4 | 0xDCFB | 19/19 | 53 / 3 |
| 00:17 | +3.4 | −1050 | 21/7 | 0xDEA5 | 19/19 | 57 / 2 |
| 00:22 | +4.4 | −1245 | 26/10 | 0xDE51 | 19/19 | 58 / 3 |

- The Palm followed the base up by about 4 ppm in 20 minutes: at each step the offset first fell below the quiet band
  and the Palm stepped up until it was back in it (−1050 to −1321 Hz medians) [inf from the medians and the applied
  count, which rose from 7 to 26; the steps were not logged one by one].
- With the base on frequency (+4.4) the Palm now sits about 1.2-1.4 ppm below it, i.e. about −1.4 ppm absolute
  against about −5.2 ppm on 2026-12-19. Four more All runs at +4.4 (to 00:38) applied no further step (frq stayed 26/10).
- Every All run of the walk that MbxTest answered passed 8 of 8 (one at 0.0 got no answer during an MbxTest install).
  From then on the base ran at +4.4 (`real-palm-run-2026-12-19.md`).

Run directories: `osmo-test/run-20261219-232747`, `-233936`, `-235528`, `run-20261220-000050` in the mobitex
project (base.log and MbxTest's remote logs).

## 5. Practical guidance

### 5.1 Setting `--sdr-ppm` for a given Palm
1. Start the base with `PPM=4.364` (the base on frequency). For this unit, after the walk of section 4.7, `PPM=4.4` is
   a quiet setting: it held a median of −1245 Hz on 2026-12-20 (at 00:01, in the middle of the walk, `PPM=0.4` was).
   Let the Palm
   register and send (MbxTest All, or any traffic).
2. Read `RX burst offset` for the Palm's MAN in `base.log`. Take the median of a few frames.
3. Aim for about **−1.1 kHz**, the middle of the quiet band:
   new `--sdr-ppm` ≈ old + (offset + 1100) / 901.
   Example: offset −60 Hz at −0.8 gives about +0.35.
4. Check with MbxTest: the `off` word stays between 0xD966 and 0xE49A, and `frq` applied does not grow over a long run.
5. The band is for this unit on this bench (its cause is open, section 6). For another Palm, use the word rather than
   the kHz figures.
- A base exactly on the Palm (offset near 0) pulls the Palm down by 0.38 ppm per attempt, until the offset is about
  −0.7 kHz or lower.
- Each step is saved to flash at the next net down. The Palm then keeps the new frequency on any network.
- The base's receiver decoded recordings within about ±9 kHz (section 3), so a few ppm off do not stop the base from
  hearing the Palm. How far off the Palm still receives the downlink is not known.

### 5.2 Reading the Palm's counters (MbxTest, `tools/mobitex/palm-test/README.md`)
`RUN ALL`, `RUN IDLE <seconds>`, `CTR` and `STATUS` over the cradle serial port (`mbxremote.py`) print:

```
ctr <step> <ticks>: drop E88 <n> E8C <n> EA8 <n> frq <applied>/<undone> off 0x<word> sig <dBµV> temp <code>/<ref>
```

| field | globals | meaning |
|---|---|---|
| `frq a/u` | g+0xF68 / g+0xF6A | steps applied (each attempt that passed the temperature test) / cancelled by sleep, net down or scan. A step undone by judging is in neither. The direction is not shown: compare the AFC offset before and after. |
| `off` | g+0x1574 | the last header's error word. Above 0xE49A: the Palm will step down. Below 0xD966: up. 0xDF00 = the set point |
| `temp c/r` | g+0x1584 & 0x1F, g+0x1926 | the last temperature code and the one aging needs (19). A step can only happen at c = r. |
| `sig` | g+0x1578 | signal in dBµV; requests need 23 or more |

- `RUN IDLE <seconds>` keeps the network open and prints a snapshot every 60 s: a long watch without traffic.
- `STATUS` reads them without a test, once the network is open.
- The counters live in the interface globals while the network is up. Whether they are cleared at net up is [open].

### 5.3 What not to do
- **Do not use the factory application MACUtil** (hidden in ROM) **for TOKEN WRITE or FLASH**. They rewrite the
  boot-sector token `mbtx` (all frequency, RSSI and power calibration): a wrong write can leave the unit unusable.
  MACUtil also replaces the NetIF while it runs. Its AGING, DAC and NVPREF WRITE commands change the calibration directly.
- Do not write `'ram2'` #1: it replaces the whole token at the next net up.
- To move the Palm, move the base: put the offset outside the quiet band on the side you want, and wait for steps at
  temperature code 19. Bring it back into the band once the Palm is where you want it.

## 6. Open questions
- **Why 0xDF00 sits about 1.2 ppm off zero.** Three causes fit equally:
  - the Palm's discriminator or factory reference has moved;
  - our downlink modulator has a mean or DC bias that the Palm's DSP sees as a carrier offset;
  - the Palm's TX burst is not centred on its reference-scaled channel, so our AFC reading is not pure r.
  Only the first would make this unit also settle about 1.2 ppm low on a real network. Which part of the frame the DSP
  averages is not visible from the NetIF.
- **Where the Palm's DAC now stands against the factory 0x83.** After the walk the Palm sits about 3.8 ppm higher than on
  2026-12-19 (section 4.7), but the DAC (g+0x1972) was not read, and the DAC before 2026-12-19 is only known from the NV
  log (0x83).
- Whether the DSP passes frames for other MANs with blocks (they would request too).
- The unit of the temperature code.
- What the second conversion of the receiver does to the sign: measured, not derived.

## Sources
- MIS open version: `mis_open.txt` L9395-9419 (FBI), L9452-9484 (channel plan, formula), L9527-9716 (Table 4.3, row L9707).
- Palm OS 3.2 NetIF (`neti_0000.bin`) and ROM token `mbtx` (ROM offset 0x602C, 0x60 bytes): offsets above. The notes on
  it are `palm-vii-frequency.md`, `palm-vii-calibration-conditions.md`, `palm-vii-aging-sign.md` and
  `palm-vii-tx-refused.md` in the reverse-engineering notes. Where they differ, the aging-sign note wins: set point
  1.2-1.3 ppm, the loop steers to 0xDF00.
- `05-palm-firmware-findings.md` of the mobitex catalog (channel range, synthesizer).
- `docs/SDR-CLOCK-CALIBRATION.md` (sign of `--sdr-ppm`, earlier B210 calibrations); commit e686a49d2 (uplink AFC).
- `tools/mobitex/palm-test/README.md` (MbxTest counters and remote commands).
