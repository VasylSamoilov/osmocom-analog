# Palm VII uplink timing and timer values

How the Palm VII (and, where marked, the Palm VIIx) times its uplink, which timers it runs, and what that asks of the base.
Marks: **[std]** stated by the standard text, **[log]** seen in a bridge log, **[inf]** inferred, not proven. Unmarked statements
describe the Palm's behaviour.

## 1. Time bases
- Slot and transmit timing is in **ms**.
- The Palm's network timers (§7) count in **10 ms ticks** [inf: Palm OS 3.x, 100 ticks/s], at most 60000 ticks.

## 2. FRI → slot schedule
- An FRI is accepted only if block byte 3 bit 5 = 1 and the priority/mask check passes (07 §1: byte 4 bits 7–5 ≤ own priority; byte 4 bits 4–0 = mask length; own MAN masked compare).
- Taken from the FRI: byte 6 = **number of slots used for TX (MobyMon "RAND_SLOTS")**, byte 7 (stored), **byte 8 = MAX_ACCESS**, **byte 9 = slot length**, byte 0x11 = extended-protocol flag.
- **Each FRI re-opens the free cycle** and resets the slot index to 0.
- **Slot length S = byte 9 × 4 ms** (default 17 → 68 ms). The first slot timer runs **S − 13 ms**.
- If a TX is waiting: **slot = pseudo-random value mod byte 6**. **Slot 0 → transmit at once**.
- ⇒ TX slot k ≥ 1 begins **k·S − 13 ms after the FRI is processed**; slot 0 begins immediately. The 13 ms is the keying lead **[inf]**.
- The free cycle is withdrawn by any received header with **CFlags bit 0** and by a TST/Silence frame (id 0x10) **[inf: TST]**. While it is withdrawn the Palm does not transmit in a slot until the next FRI.

## 3. Transmission sequence
Which frames wait for a slot and which checks apply: 06 §2. In short:
- **ABD or MRM, first try:** next slot, with signal, battery, priority and temperature checks.
- **ABD/MRM retries:** random slot, all checks, power from the signal.
- **MRM after a grant, ACK, REB, RES:** no slot wait, transmitted at once.

Sequence:
1. Checks (06 §2). If the frame waits for a slot: choose the slot, **wait up to 2000 ms** for it. An expected response arriving meanwhile aborts the attempt; no slot within 2 s → failure.
2. Keying: radio setup (about 250 µs), power ramp (06 §6), about 3000 µs.
3. Frame: **7 + 30 × blocks ms** (56-bit head = 7 ms, 240-bit block = 30 ms at 8 kb/s). The Palm waits at most that + 30 ms for the radio to finish.
4. After the frame, the transmitter battery is read (§4).

Failure reasons: no slot in 2 s; signal too low; aborted; **transmitter battery low**; priority/FFG not allowed; temperature out of range; keying failure.

## 4. Transmitter battery (NiCd) and temperature checks **[units inf]**
- If there is no battery reading since the last charge or reset, the Palm reads the battery now and requires **> 4320** (4.32 V); otherwise the last reading, taken after a transmission, must be **> 4000** (4.00 V). Otherwise → **transmitter battery low**.
- Units are **mV** **[inf]**: the battery layer scales the ADC to its calibrated full scale, and Diagnostics' normal ranges fit (`palm-vii-charging.md` §1). The reading is refreshed after each transmission, i.e. under/after load.
- ⇒ A rested battery must be **> 4.32 V** for the first transmission; after that each reading must stay **> 4.00 V**. The user's unit showed 4.28 V: below the 4.32 V start threshold **[inf: only if there was no reading at that moment]**.
- Transmitter battery low → the "transmitter battery" warning to the user, **packet dropped, current channel put on the invalid list, rescan** (§6).
- After a transmission the Palm marks the battery as needing a charge when the reading is below **4150** (4.15 V), or when the predicted sag of a transmission would take it there.
- At the next radio shutdown it asks for a charge **at once** when the last reading is below 4.00 V or a rested reading is below 4.32 V; otherwise, below 4.15 V, for **10:00 the same day (hours 0 to 5) or 02:00 the next day (hours 6 to 23)**. While a charge runs or is suspended the radio does not power up at all. How the charge runs and ends, and the power-up refusal: `palm-vii-charging.md`.
- Temperature: the radio's temperature must be within **−5 … +6** of a stored reference, else "temperature out of range" (as on the VIIx).

## 5. PA power selection **[meaning inf]**
- Level from the received signal (dBµV): with "power from the signal" `(dBµV − 15) / 5` clamped 0…4; otherwise `(dBµV − 10) / 5` clamped 0…5. Level 0 is raised to 1 if a battery reading is ≥ 5400. Each level maps to a PA setting from a table.
- When SVP1 TXPOW (byte 7) is nonzero and `(signal − 10) / 5 < TXPOW`, the fixed level `min(TXPOW, 5)` is used.

## 6. Retries, backoff and errors
- On each FRI with a message pending, the Palm counts the FRIs since its last send. It gives up when **MRM tries > MAX_REP** or **ABD tries > MAX_REP** (MAX_REP = SVP1 byte 11), or the message is INACTIVE (0xC8), or the net is down.
- Otherwise it resends only when the FRI count > backoff(tries).
- **Backoff(n):** a random number r is drawn once per transaction (at n == 1); `d = n − (r mod 2)`; if d > 5 × MAX_REP → 0; if the last attempt failed for "signal too low" or "aborted" → 0; **returns d + 1** ⇒ after the n-th try the Palm waits n or n+1 further FRIs.
- So the base's **grant (frame 9) or ACK (frame 2) must arrive before the next 1–2 FRIs**; there is no ms timeout for them — the "timeout" is counted in FRIs.
- Transmit errors:
  - MAX_REP exceeded, no slot in 2 s, signal too low, and **aborted** (a frame to its own MAN arrived during the slot wait, result 3) → transmit timer **2 s**, the packet is kept, and the roaming logic re-checks the channel;
  - priority/FFG not allowed → packet error to the application;
  - transmitter battery low and others → the application is notified, **the pending packet is dropped**, **the current channel is added to the invalid list** (5 entries, timed), the Palm retunes and rescans if the net is up.
  (Note: "MAX_REP exceeded" gives the 2 s retry timer, not a drop **[intent inf]**.)

## 7. Network timers (10 ms ticks)
| timer | duration (ticks) | ≈ time | source params |
|---|---|---|---|
| transaction | SVP6 byte 9 × 25 | **TRANSACTION_TIME × 250 ms** | SVP6 byte 9 (default 40 → 10 s) |
| sync | battery mode: TTN × 75 + 500; normal mode: TTN × 300 + 500 | battery mode TTN × 0.75 s + 5 s (3 × cycle + 5 s, with the cycle = TTN × 250 ms); normal mode TTN × 3 s + 5 s | TTN = SVP6 byte 8 / SVP1 byte 10 (default 39) |
| leave-current | TTN × 100 − 1 − SCAN_TIME × 10 (× 20 if own MAN is odd) | | |
| scan | SCAN_TIME × 10 − 10 | **SCAN_TIME × 100 ms − 100 ms** | SVP1 byte 13 (default 12 → 1.1 s) |
| transmit | n × 100 | **n s** (transmit errors use 2 s) | |
| access channel | BKD byte 0xC × 100 | BKD byte 0xC s | |

(The sync timer factors are those of the Palm VII; the VIIx uses TTN × 50 + 500 in battery mode, §11.2.)

## 8. Parameter sources and defaults
- **SVP1/SVP3:** block bytes 7–17 are stored (TXPOW, RSSI_PROC, RSSI_PERIOD, TIME_TO_NEXT, **MAX_REP**, BASEST, **SCAN_TIME**, BAD_BASE, **GOOD_BASE (initial-scan RSSI threshold)**, BETTER_BASE, byte 17 = extended-protocol flag) — names per MobyMon's byte order **[inf]**. In battery mode byte 10 (TIME_TO_NEXT) is kept from SVP6. Zero defaults: RSSI_PERIOD = 5, SCAN_TIME = 12, BAD_BASE = 1.
- **SVP6** (only in battery mode): byte 7 (stored), **byte 8 = TIME_TO_NEXT, which the Palm also uses as the cycle**, **byte 9 = TRANSACTION_TIME**, bytes 10 and 11 (stored), byte 13 >> 4 = SKIP_TRANS counter. Zero defaults: TIME_TO_NEXT = 39, byte 7 = TIME_TO_NEXT, TRANSACTION_TIME = 40.
- **FRI defaults** before any FRI: byte 6 = 5, byte 7 = 5, **MAX_ACCESS = 1**, **slot length = 17 (68 ms)**.
- The Palm's saved preferences also hold default values (12, 40 and 39 among them). Their mapping to these parameters is **[unverified]**.

## 9. Consequences for the base (osmocom)
1. Send FRIs regularly; each FRI re-opens the free cycle and starts a slot schedule of byte 6 slots × (byte 9 × 4 ms). Keep **no CFlags-bit-0 header** inside that window.
2. Expect the Palm's burst at **k·S − 13 ms** after the FRI (k = 0…byte6−1), lasting **7 + 30 × blocks ms** (ABD/1-block MRM ≈ 37 ms of data plus preamble; the on-air bursts were 54–55 ms incl. ramp/preamble).
3. Answer ABD with **frame 9 (grant)** and MRM with **frame 2 (ACK, same seq)** before the Palm's next resend, which comes after 1–2 more FRIs (backoff), at most MAX_REP (SVP1 byte 11) times.
4. A Palm with a weak transmitter NiCd refuses to key and **blacklists the channel** — after such an event it will scan away from our base until the invalid-list entry expires (duration unknown). During a transmitter charge it does not power its radio up at all and the base hears nothing from it (`palm-vii-charging.md`).
5. What the base does on its timeline today, and the on-air evidence for it: §12.

## 10. Two timing layers: do not mix them (2026-12-15)
### 10a. Inside the handset
- Timing between the Palm's processor and its radio matters only for the emulator's radio shim. It is not part of the air protocol and is not covered here.
- These are **not** air-protocol deadlines; the base never sees them.
### 10b. Over the air (Palm ↔ base) — what osmocom must meet
- Grant/ACK deadlines are counted in **FRIs** (§6): resend at the 2nd/3rd FRI after the send. No ms timeout.
  The VIIx uses the same backoff, except that the cap is 5, not 5 × MAX_REP, and d = 0 when the last send failed; the Palm resends when the FRIs since its send exceed d + 1.
- **TRANSACTION_TIME** (MASC Guide p.107, PA07): the modem stays in the operating state that long after receiving or transmitting an `<ACK>`; Palm: SVP6 byte 9 × 250 ms (default 10 s, §7).
- **Battery saving** (MASC Guide §7.2, p.211–215): wake-up counted from the first bit of the frame head of the **base's own `<SVP6>`** (TIME_TO_NEXT, CYCLE_TIME, SKIPNUM with SVP6NUM 0..15, `((MAN div 4) − SVP6NUM) mod SKIPNUM = 0`); the modem stays operating only if its MAN (or a group MAN) is in the SVP6 traffic list (ADDRESSED flags f0–f30 = MAN mod 31, G7); an SVP5 listing it makes it send ACTIVE instead (07 §8). The base can schedule this on its own TX timeline: RX latency does not enter.
- **REVISION INFO** (MASC Guide p.211, p.213–214): a base announces the extended battery saving protocol with REVISION INFO ≥ 1 in `<FRI>`/`<SVP3>`. Only then does the modem use MPAK **LOWPOWER** (p.176: it replaces ACTIVE, BORN, ESNINFO, INFO, MODE, ROAM — the Palm's **0xDF form**) and may send **`<SBF_ACK>`** (p.213, "must not be used if the extended battery saving protocol is not supported" — the Palm's short ACK built by its radio is the candidate) [inf]. This is the Palm's FRI byte 0x11 / SVP1 byte 17 flag. osmocom keeps it 0: the `<SBF_ACK>` on-air layout is not documented in any source we have.
- **Multiple `<ACK>`/`<ATD>`** (MASC Guide p.213): the base may send several; the modem takes the first ACK and ignores the rest; a second ATD makes it repeat its MRM. A documented tool against a missed receive window; not implemented (nothing measured needs it, and a second ATD costs a repeated MRM).
### 10c. Measured latency tolerance (bridge, emulated VIIx ↔ osmocom over pipes, extra delay in memory, half each way)
| extra round trip | uplinks in 60 s | result |
|---|---|---|
| 0 / 200 / 400 / 800 ms | 4 (BORN, ACK, ACK, MODE) | registered, no repeats (first sweep; 0 ms rerun on the committed build: same) |
| 1600 ms | 4–5 | marginal: one of two reruns repeated MODE and the base resent an MRM once |
| 3200 / 4800 ms | 12–14 | broken: BORN repeated, every base MRM resent, the Palm ACKs each twice |
- What fails first is the base's own downlink-MRM ACK timer (osmocom's choice, not from the Palm; 2 s then, now at least 1.5 s, `LINK_ACK_TIMEOUT_S`, longer when the measured answer delay is): above ~1.6 s round trip it fires before the Palm's ACK arrives. A real SDR is far from this: on the B210 at 240 kS/s the Palm's answers came 68–72 ms after the end of the base's frame (§12.5).
- Covers registration only (DTESERV seq 15 + base-initiated MRMs). The ABD → grant → MRM data path (FRI-counted backoff) is **not yet measured**: needs an app sending data in the emulator.
- osmocom: replies pre-empt SVP/FRI at the next frame boundary (mobitex.c `mobitex_tx_idle_tick`); a repeated uplink MRM (same seq) is re-ACKed and not delivered twice (the Palm's duplicate rule, 06 §4).

## 11. Sweep schedule audit (2026-12-15)
Compares osmocom's sweep (`mobitex.c` `mobitex_tx_svp`, `mobitex_tx_idle_tick`; `main.c` defaults) with the MIS/MASC text and with what the Palm VII and VIIx do with it.
Docs: `docs-txt/MASC_Guide.txt` (MASC) and `docs-txt/mis_open.txt` (MIS), line numbers. Marks: **[std]** stated by the standard text, **[log]** seen in a bridge log, **[inf]** inferred.
Frame lengths at 8 kbit/s with osmocom's 16-bit preamble: header-only 56 bits = 7 ms, 1 block 296 bits = 37 ms, 2 blocks 67 ms, 3 blocks 97 ms.

### 11.1 What the standard asks for
- **Units and reference point** [std]. PA07 (MASC L5098–5131):
  - CYCLE_TIME = "the time between the start of the operated states", × 250 ms.
  - TIME_TO_NEXT = "measured from the first bit of the frame head of the received <SVP6> to the time the radio modem should enter the Operating state", × 250 ms.
  - TRANSACTION_TIME = time in the operating state after receiving or sending an <ACK>, × 250 ms. EVAL_CURRENT is in s, EVAL_OTHERS in RSSI periods.
  - The PA07 example bytes are `28 27 30 3C 03`: CYCLE 10 s, TTN 9.75 s, TRANSACTION 12 s, EVAL_CURRENT 60 s, EVAL_OTHERS 3. PA07 is the MASC command order, not the air layout. On air, byte 8 = TIME_TO_NEXT and byte 9 = TRANSACTION_TIME are settled by the Palm's use of them. That byte 7 = CYCLE_TIME and bytes 10/11 = EVAL_CURRENT/EVAL_OTHERS, in the same order as PA07, is [inf]: the Palm stores them and never uses them.
- **Typical values** [std]. MIS table (L8213–8260, and the Cingular copy L10459–10489):
  - SVP6 TIME_TO_NEXT "normally 38 or 39" (L8230); CYCLE_TIME 10 s; TRANSACTION_TIME 12 s; EVALUATE_CURRENT 60 s; EVALUATE_OTHERS 3; DEEP SLEEP INHIBIT 5 (0–15 SVP6 frames);
  - SVP3 PERIOD 5 (1–15); SVP5 PERIOD 3 (1–15, odd);
  - roam signal "sent by the network at least twice per second";
  - SVP1 TIME_TO_NEXT (MOB): "normally 38 or 39 [250 ms]" in one table (L8229) but "10 sec, 0–255 sec" in the Cingular table (L10475). See 11.8 for which unit the Palm uses.
- **So the base sends an SVP6 every CYCLE_TIME, and TIME_TO_NEXT < CYCLE_TIME** [inf from the definitions and the 40/39 example]. A modem then wakes (CYCLE − TTN) × 250 ms, i.e. 250 ms with 40/39, before the next SVP6 head.
- **Extended protocol** (MASC §7.2, L10527–10771) [std]:
  - SVP6NUM: each SVP6 is labelled 0..15, counting up and wrapping (L10698–10702). A modem with SKIPNUM ∈ {1, 2, 4, 8, 16} monitors an SVP6 when `((MAN div 4) − SVP6NUM) mod SKIPNUM = 0` (L10703–10706). It then hears "every SKIPNUMth <SVP3> and <SVP4> and <SVP5>" (L10545–10548).
  - SKIP_TRANS ("broadcasted in the <SVP6>", L10565–10576): after a transaction the modem listens to every SVP6 for that many SVP6s.
  - The MANs in SVP5/SVP6 are sorted alternately descending and ascending (L10583–10592). ADDRESSED f0–f30 (MAN mod 31) and **G7** (SVP6 only) (L10597–10617).
  - "<SVP3> and <SVP5> periodicity must be an odd number. When needed <SVP4> and <SVP5> frames will be sent before the <SVP6> frame" (L10733–10735). The figure caption reads "Sweep Period × <SVP3> Periodicity × SKIPNUM".
  - TLeaveCurrentBase = SKIPNUM × EVALUATE_CURRENT (L10680–10690).
  - Only after an FRI/SVP3 with REVISION INFO ≥ 1 (L10528–10536).

### 11.2 What the Palm does with an SVP6 (battery mode)
1. Sync timer:
   - The VIIx re-arms the sync timer on every SVP and clears it on an SVP6.
   - The VII arms it only on wake-up and clears it on an SVP6.
   - The length in battery mode is TTN × 0.5 s + 5 s on the VIIx and TTN × 0.75 s + 5 s on the VII.
   - If it expires with no transaction timer running, the Palm drops the channel and loads a new one.
2. If its MAN was in the list → transaction timer: stay awake byte 9 × 250 ms. The same step copies byte 13 >> 4 into the SKIP_TRANS counter.
3. **Stand-by timer = TTN × 250 ms − 1.5 s**, measured from when the SVP6 is **processed**, i.e. after its last block plus the radio's delivery delay, not from the frame head.
   - Not extended (FRI byte 0x11 = SVP3 byte 17 = 0, osmocom today): as above.
   - Extended: × SKIPNUM when this SVP6 is "its own", otherwise × 1.
     - SKIPNUM = `1 << n`, n = the terminal's own setting from the MASC mode command (< 5), reported in MODE/LOWPOWER.
     - It is forced to 1 while the SKIP_TRANS counter > 0, which counts down one per SVP6.
     - **SVP6NUM = byte 0xD & 0x0F**; the high nibble is SKIP_TRANS / DEEP SLEEP INHIBIT (07 §8.4).
   - **A timer value ≤ 0 is refused. With TTN ≤ 6 the Palm sets no stand-by timer at all.**
4. If the SVP3 channel-list count is < 2 it clears the timer and keeps receiving. Otherwise:
   - The count is 1 + entries, + 1 more when that is > 1. It is set from a good 2-block SVP3; other sources of it are not known. osmocom's 1-entry list gives 3.
   - With weak signal (≤ 38 dBµV), SCAN_TIME ≠ 0, not listed, no transaction and no pending packet, the Palm **scans the other channels** first (tunes away). Otherwise it goes on to stand-by (step 5).
5. **Stand-by** needs:
   - a handset-side precondition that is not identified;
   - no transaction timer, no pending uplink, not scanning, not listed;
   - VII: no sync timer running;
   - MAN > 0x2F;
   - **a stand-by timer set** (step 3).
   Then the radio is switched off. When the stand-by timer fires, the Palm re-initialises the radio, recalls the channel, turns the receiver on, starts the sync timer and waits for the next SVP6.
6. **CYCLE_TIME (byte 7), EVAL_CURRENT and EVAL_OTHERS (bytes 10, 11) are stored but never used.** The Palm times everything from byte 8 alone.
7. ⇒ A Palm that heard SVP6 n (head at t_n) is back on air at about t_n + (frame + processing) + TTN × 250 ms − 1.5 s.
   - It then listens until SVP6 n+1, at most the sync timer later.
   - With CYCLE 40 / TTN 39 it wakes ≈1.75 s before the next SVP6. That window must hold everything a sleeper has to hear (SVP3/4/5).
   - **Early is fatal for that SVP6** (its list is missed). Late costs only battery, up to the sync timer (39: 24.5 s on the VIIx, 34 s on the VII).

### 11.3 What osmocom did on 2026-12-15

Since then the base follows §11.4: SVP6s on a fixed sweep grid (`mobitex.c:mobitex_tx_sweep`), the values of
`--battery-saving` (default medium: CYCLE 40, TTN 39, TRANSACTION 40), EVAL 60/3, DEEP SLEEP INHIBIT 0,
SVP6NUM the sweep count, an awake-until time per mobile and the SVP6 traffic list (`link.c`). The rest of
this section and the values in 11.5 to 11.8 describe the code of that day.

- **Rotation.** SVP1, SVP6, SVP3, SVP2-or-SVP1, one step per `--svp-interval`. The SVP5 is put directly before the SVP6. Each SVP is followed by an FRI and the free-cycle window (rand_slots × slot = 340 ms of CFlags-2 silence frames).
  - The default `svp_interval` is **0.5 s** (`svp_interval` in main.c), not 1 s.
  - **The countdown stops while the FRI is pending, during the free-cycle window and whenever `link_tx` sends a frame.** `mobitex_tx_idle_tick` returns before `tx_svp_timer -= elapsed`, and that elapsed time is lost.
  - So one step ≈ 0.88 s measured (0.91 s after a 2-block SVP3): 0.5 s + SVP 37 ms + the 340 ms free-cycle timer, which starts when the FRI is queued, so the FRI's own 37 ms lies inside it (0.877 s). That gives **one SVP6 every ≈3.55–3.77 s idle, stretching to 6–8.8 s under traffic** [log: bridge-20261215-132258/-132059/-131612 `TX SVP: type=6` intervals 3.55/3.77 s ×200, plus 4.0, 5.9, 6.6, 6.8, 7.3, 7.5, 8.8 s]. 3.55 s before the Palm registered, 3.77 s after; the cause of the difference is untraced.
- **Announced values.** SVP6 byte 7 CYCLE_TIME = 1 (0.25 s), byte 8 TTN = 5 (1.25 s), byte 9 TRANSACTION = 15 (3.75 s), byte 10 EVAL_CURRENT 1, byte 11 EVAL_OTHERS 5, byte 12 = 0 (no list), byte 13 = 6 << 4 (SVP6NUM always 0).
  - **None matches the actual cadence.** Announced cycle 0.25 s, announced next 1.25 s, actual 3.6–8.8 s.
- **Consequences:**
  - TTN 5 → 5 × 250 ms − 1.5 s < 0 → no stand-by timer → **the Palm never stands by**. Its receiver runs continuously, and frames reach it at any time except when it tunes away to scan.
    - [log] bridge-20261215-132258: the emulator log shows the radio initialised only at 40.7 s (power-up) and 254.2 s (after the INACTIVE at 98 s). Injections run at a steady ~11/s from 41 to 98 s.
    - In bridge-20261215-132059 the "receiver not running" gaps after 30 s come without a radio re-initialisation. Each one starts ≈0.25 s after an SVP6, with a retune, and ends ≈0.4 s later with a retune and the receiver restarted (e.g. 51.145 → 51.543 s, 54.918 → 55.306 s, 58.697 → 59.098 s). 0.4 s = the scan timer, SCAN_TIME 5 × 100 ms − 100 ms (§7). These are other-channel scans (11.2 step 4, weak signal), not stand-by. The Palm's "receive windows" seen in the bridge are the complement of these 0.4 s scan gaps.
    - The SVP6 values in these runs are osmocom's defaults: base.log lists the command line, and there is no --time-to-next/--cycle-time.
    - The current setup works because of this, not by design.
  - Raising TTN to the standard 39 **without** changing the schedule:
    - The Palm sleeps 8.25 s after each SVP6 and misses the next one or two (3.6 s apart), with their lists.
    - Worse, it misses the SVP3, which comes one step (0.88 s) *after* the SVP6, when the Palm has just gone to stand-by. Whether it catches one later depends on the wake phase, which drifts against the 3.6 s rotation. A battery-mode Palm takes MAX_REP, SCAN_TIME etc. only from SVP3 (it ignores SVP1).
    - The schedule and TTN must therefore change together.
  - Palm VII: battery-mode sync timer with TTN 5 = 8.75 s, cleared only by SVP6. The measured 8.8 s SVP6 gap under traffic can make a Palm VII drop the channel [inf].

### 11.4 Required relation (base side)
- **SVP6 heads on a fixed grid** t_n = t_0 + n × CYCLE_TIME × 250 ms, counted on the TX sample clock (`tx_clock`), which is what goes on air.
  - The Palm times from one *received* SVP6 to the next. A constant SDR/TX latency shifts both equally and cancels. No RX latency enters, and no slack is needed for it.
  - Only TX jitter (underruns) matters [inf].
- **TTN ≤ CYCLE − 1** [std 40/39]. Then the modem is on (CYCLE − TTN) × 250 ms before t_{n+1}, and the Palm 1.5 s earlier still.
  - Never send an SVP6 early. Late by < 1 step is harmless.
- **Pre-SVP6 burst.** SVP4 (when needed), SVP5 (when due), SVP3 (when due), then the SVP6, back to back and ending at t_n.
  - Worst case 37 + 97 + 67 ms ≈ 200 ms. That fits the 250 ms a standard modem has with 40/39 and the ≈1.7 s a Palm has.
  - SVP3 in this burst is [inf]: the standard says "before the <SVP6>" only for SVP4/SVP5. It follows from "every SKIPNUMth <SVP3>" being tied to the monitored SVP6, and from the Palm being asleep at any other time.
  - Then the FRI (MIS idle cadence <SVP><FRI>, L3295–3300). A Palm woken by the list or the SVP5 can answer in that free cycle.
- **No other frame may overlap** [t_n − burst, t_n + 37 ms + list blocks × 30 ms].
  - `link_tx` must not start a frame that would end after t_n − burst. The longest MRM is 32 blocks ≈ 1 s.
  - The FRI before it may be skipped if its free cycle would run into the burst. The uplink is a different frequency, so only the Palm's own half-duplex TX could collide [inf].
- **The base now starts the group at t_n** (the grid lies on the multiples of CYCLE_TIME of the PC's clock): SVP3, SVP5, SVP6, SVP1, SVP2, then the FRI. The SVP6 comes up to 0.2 s after t_n.
- **Between SVP6s:** FRIs only. A terminal can time its sleep by the first SVP after a pause of more than 2 s, so an SVP1 between two groups (`--svp-interval`) can make it miss the next SVP6. The SVP1 after each SVP6 serves the normal-mode mobiles: a Palm VII needs one within 32 s.
- **Option bounds**, so that no value makes the network inoperable:
  - 1 ≤ TTN ≤ CYCLE − 1;
  - CYCLE × 250 ms ≥ burst + SVP6 + FRI + free cycle (≈ 0.6 s), so CYCLE ≥ 3 (the base refuses a cycle below 8 and a transaction time below 12);
  - warn when TTN < 7 (a Palm will never stand by; harmless);
  - warn when TTN × 0.5 s + 5 s < CYCLE × 0.25 s (sync timer shorter than the cycle; cannot happen with TTN = CYCLE − 1).
  - For short bench cycles: CYCLE 12 / TTN 11 (3 s, Palm off for 1.25 s); CYCLE 8 / TTN 7 is the smallest with stand-by.

### 11.5 Periods, SKIPNUM, SVP6NUM
- **PERIOD counts sweep periods (SVP6s)** [std figure caption L10733ff; inf].
  - SVP3 goes before every PERIOD3-th SVP6, SVP5 before every PERIOD5-th SVP6.
  - Odd, because a modem with SKIPNUM = 2^k monitors one SVP6 in 2^k. gcd(odd, 2^k) = 1, so every phase class sees an SVP3/SVP5 every PERIOD × SKIPNUM sweeps. With an even period some modems would never see one.
  - osmocom's sweep counter (`sweep_count`, incremented per SVP6) counts this way.
  - For SVP3, **PERIOD 1** (every sweep) is legal (1–15) and gives the battery Palm its MAX_REP at the first wake. The MIS operator value is 5.
    - With PERIOD 5 and CYCLE 40, a Palm that just entered battery mode or roamed in waits up to 50 s for MAX_REP. Until then it uses its zero-default, which gives up after the first try (mobitex.c SVP3 comment).
    - So: PERIOD 1. An extra SVP3 between SVP6s does not help a sleeper.
- **Palm VII first acquisition** [inf, open risk]. Its battery-mode sync timer uses whatever TIME_TO_NEXT it holds before the first SVP6. That value is written only by SVP1/3 byte 10 (normal mode) and SVP6 byte 8, and is probably also loaded from the saved preferences (mapping unverified, §8).
  - With SVP1 byte 10 = 9 that is 9 × 0.75 s + 5 s = 11.75 s, so the first SVP6 must come within 11.75 s of the switch to battery mode.
  - CYCLE 40 (10 s) fits; do not go above ≈44 while SVP1 byte 10 is 9. The VIIx re-arms on every SVP and is not affected.
- **SVP6NUM**: byte 0xD low nibble = n mod 16, one step per SVP6 sent [std L10698–10706; the Palm reads it, 11.2].
  - Today it is always 0. It matters only once REVISION INFO ≥ 1, but it costs nothing.
  - High nibble: DEEP SLEEP INHIBIT / SKIP_TRANS, MIS typical **5** (osmocom 6).
- **SKIPNUM** belongs to the mobile (MASC mode command; MODE / LOWPOWER SSS field, MASC L8705–8730). The base learns it from LOWPOWER.
  - While REVISION INFO = 0 the Palm ignores it (non-extended branch). The base may then treat every battery mobile as SKIPNUM 1.
  - Listing a MAN in *every* SVP6 while its traffic waits is correct for any SKIPNUM. It only delays delivery to the mobile's own SVP6.

### 11.6 SVP6 traffic list and the downlink to a sleeping Palm
- **Layout** (as the Palm reads it, 07 §8.4):
  - byte 0xC = the length of the list: the Palm VII reads it as the number of list blocks n; a
    dedicated Mobitex modem and a RIM 950 read it as the number of MANs, which
    makes the number of MANs the usual reading and the Palm the exception. By default the base
    sends n MANs in n list blocks, which all of them read right (`--svp6-count both`,
    blackberry.md);
  - blocks 1..n hold 6 MANs × 3 bytes, big-endian, no count, no end marker;
  - byte 5 = 1 + n; byte 4 must stay **0x18** (the priority/mask filter, 07 §1; same trap as SVP3/SVP5, 07 §8.5);
  - bytes 0xE–0x11 = ADDRESSED (bit n for MAN mod 31 = n), byte 0xE bit 7 = **G7**.
- **Not extended (today): the list is scanned ungated.** A bad list block counts as a hit (stays awake).
- **Extended:** gated by ADDRESSED / G7, sort-based early stop, and byte 7 = 1 selects the single-MAN form.
  - Because byte 7 is also CYCLE_TIME, **`--cycle-time 1` would turn every extended SVP6 into a single-MAN list**. Another reason for 40.
- **What to send** [inf, to the Palm's reading and MASC]:
  - MANs sorted **descending**: the Palm's "ascending" test needs MAN[0] == MAN[1], so ascending lists longer than one block are mis-scanned in the gated form (07 §8.4);
  - unused entries padded with the last MAN, not 000000;
  - ADDRESSED bits for every listed MAN;
  - G7 (and MAN 000007 in the list) for All-Terminals group traffic.
- **When the Palm stays awake:** after a list hit (TRANSACTION_TIME, byte 9 × 250 ms), after an SVP5 hit, while it has uplink pending, and after receiving frames that arm the transaction timer (11.11b). The MASC PA07 definition also names sending/receiving an ACK; the Palm does not arm its timer on a received ACK (11.11b).
- **What the base lacks:** `mobitex_mobile_t` (mobitex.h:283) has no mode, SKIPNUM or awake-until field, and SVP6 byte 0xC is always 0.
  - A downlink MRM to a battery Palm goes out at once.
  - If the Palm is asleep it is lost, then repeated every `ack_timeout` 1.5 s while the Palm sleeps on.
  - Then come the failure count → AKT → inactivation → SVP5 path, for a mobile that was fine.
  - Hidden today only because the Palm never sleeps (11.3).

### 11.7 Roam signal
- The MIS says only "Roam signal: sent by the network at least twice per second" (L8214, L10459). Radio modems "shall not roam to a base station if no roam signal has been detected" (L8413).
- The System Presentation calls it the **roam flag** whose "transmission on the system channel will be disabled" under load (mobitex_syspres L1306–1318).
- The encoding is not in our texts. That it is **frame-header CFlags bit 1** is [inf]: the real base's header-only frames carry CFlags = 2, and the Palm counts headers with that bit before it accepts a channel in its initial scan (the Palm VII needs ≥ 2, the VIIx ≥ 1).
- SVP/FRI/MRM headers carry CFlags 0 and are not the roam signal [inf].
- Read from the Palm VII's code: it keeps header bit 1 with the signal reading and adds it to a roam count in the channel's record. Its initial scan takes a channel only with that count ≥ 2 before its scan timer ends (SCAN_TIME × 100 ms − 100 ms). The scan that looks for a better neighbour moves to one only if that neighbour's roam count is not 0.
- osmocom sends the roam signal as a header-only frame (CFlags 2) when none was sent for min(0.5 s, (SCAN_TIME × 100 ms − 100 ms) / 3), less one header-only frame (`mobitex.c:mobitex_tx_roam_signal`): with the default SCAN_TIME 5 about every 133 ms, 7.2 a second. Three periods per scan leave two roam signals in every scan when a frame in progress delays one. Between frames it sends the bits 1010... (`--idle-fill alternate`, the default) or unmodulated carrier (`--idle-fill carrier`).
- Idle, offline run: gaps 128–188 ms, every 400 ms window holds 2 to 4. A long chain of data frames delays it longer.
- The Palm's 4 s coverage rule is not served by the roam signal: what that rule uses is set only for received entries of kinds 5 and 2, never for a header-only frame (kind 3).

### 11.8 Other SVP fields
| field | osmocom | standard / real | Palm use | verdict |
|---|---|---|---|---|
| SVP6 b7 CYCLE_TIME [inf: byte position] | 1 | 40 (MIS L8231, PA07 0x28) | stored, unused | → 40 = the grid period [std value] |
| SVP6 b8 TIME_TO_NEXT | 5 | 38/39 (MIS L8230); Palm zero-default 0x27 | stand-by = TTN×250 ms − 1.5 s; sync timer | → CYCLE − 1, with the grid [std] |
| SVP6 b9 TRANSACTION_TIME | 15 (3.75 s) | 48 = 12 s (MIS L8251) | awake time after list hit / SVP5 / received MRM | → 40 = 10 s: the real network's value and the Palm's own default (`--battery-saving medium`) |
| SVP6 b10 EVAL_CURRENT [inf: byte position] | 1 s | 60 s (MIS L8254) | unused | → 60 [std value] |
| SVP6 b11 EVAL_OTHERS [inf: byte position] | 5 | 3 (MIS L8257) | unused | → 3 [std value] |
| SVP6 b12 list blocks | 0 | — | list scan | n when traffic waits (11.6) |
| SVP6 b13 | 6 << 4 \| 0 | DEEP SLEEP INHIBIT 5; SVP6NUM 0..15 | SKIP_TRANS counter; SVP6NUM in extended mode | → 0 << 4 \| (n & 15), as the real network |
| SVP1 b10 TIME_TO_NEXT | 9 | real RAM capture 9; Cingular "10 sec" (L10475) | normal mode: sync timer TTN × 2 s + 5 s (VIIx; VII × 3 s), leave-current TTN × 1 s − SCAN_TIME → **seconds** | keep 9; do **not** copy 38/39 here (units trap) |
| SVP3 b10 | 9 | not in the tables | ignored in battery mode (the SVP6 value is kept) | harmless |
| SVP1 b11 MAX_REP | 3 | real 3; MIS MOB 4 | retry limit | keep [real capture] |
| SVP3 b13 SCAN_TIME | 5 (= SVP1) | MIS PORT 1.2 s = 12 (L8228) | battery mode: scan / leave-current timer | optional separate SVP3 value 12 [std; effect inf] |
| SVP1/3 GOOD/BAD | 9/9 | real 9/9; MIS 5/1; MASC L10658–10661 "should not be used" | initial-scan threshold | keep |
| SVP1/3 b17 (REVISION INFO / short ACK) | 0 | real FRI 0x11 = 1 | switches the Palm to the extended branch, LOWPOWER 0xDF, short ACK | keep 0 until SBF_ACK is known. Before 1: SVP6NUM, ADDRESSED/G7, descending lists, b7 ≠ 1 |
| SVP byte 4 | 0x18 | real 0x18 | priority/mask filter (07 §1) | keep it 0x18 in every multi-block SVP (SVP6 with list too) |
| SVP2 | every 4th sweep, our own channel pair | "when needed" | normal mode only; cmd 1 = go to channel | keep: it announces the uplink channel, which a BlackBerry takes from the base |
| SVP4 | never | before SVP6, when needed (L10735) | battery mode channel order | none needed today |

### 11.9 Corrections to earlier readings
- SVP6NUM is byte 0xD low nibble; only the high nibble is SKIP_TRANS (07 §8.4 now says so).
- SVP6 bytes 8 = TTN and 9 = TRANSACTION are settled by the Palm's use. Byte 7 = CYCLE follows the PA07 order [inf] (11.1).
- "The Palm wakes regularly" (bridge run 2026-12-15): with osmocom's TTN 5 it never stands by (11.3). The receive gaps seen are 0.4 s other-channel scans after each SVP6 (11.3).
- osmocom sends CFlags 2 only in its roam signal, at the rate in 11.7.
- SVP6 byte 8 is TIME_TO_NEXT. The Palm uses it both as the cycle (stand-by and sync timers) and in the leave-current timer (§8).

### 11.10 How to check on the emulated VIIx [inf: procedures, not run]
1. **Cadence:** base.log `TX SVP: type=6` gaps = CYCLE × 250 ms ± 1 ms, idle and under traffic (downlink MRMs from the gateway).
2. **Stand-by:** with CYCLE 12 / TTN 11, the emulator log shows the radio re-initialised and the receiver started once per cycle, ≈1.25 s after each SVP6 inject, and bridge.log shows "receiver not running" between. Every SVP6 inject must land after the receiver start.
   - Preconditions: the handset-side precondition of 11.2 step 5 holds, the Palm has an SVP3 channel list (count ≥ 2), and the signal is > 38 dBµV or SCAN_TIME is 0.
   - If that precondition does not hold, the Palm will not stand by whatever the base sends.
3. **SVP3 in the window:** after several cycles the Palm works with the base's MAX_REP and SCAN_TIME (e.g. scan gaps of SCAN_TIME × 100 ms − 100 ms, §7), not its defaults. Negative: the old rotation with TTN 11 leaves it on the defaults.
4. **Traffic list:** queue an MPAK for the Palm while it is in stand-by. Expected:
   - the next SVP6 carries byte 0xC = 1 and the MAN;
   - the Palm does not stand by after that SVP6;
   - the MRM goes out after the SVP6 and is ACKed on the first try, with no 1.5 s repeats in base.log.
   - Negative: without the list, the MRM sent in stand-by gets no ACK.
5. **Roam flag under load:** decode tx.cf32 (`tools/mobitex/bridge/dldecode.py`) and check that no 500 ms window lacks a CFlags-2 header.

### 11.11 Mode, transaction timer and unknown mobiles (2026-12-15)
The Palm keeps two values: its **mode** (0 normal / 1 battery) and **the mode the network has ACKed**. Both are kept in its saved preferences, restored at net-up and saved at net-down. The Palm VII and VIIx behave the same unless noted.

#### a. What the Palm sends that carries its mode
- **MODE (0xD8) is 9 octets, octet 9 = the mode.** Sent:
  1. **After its BORN is ACKed** (also in 0xDF form, subtype 6). This is MIS table 4.6 "B&M" (L7913–7949).
  2. **On a mode command** from the handset: it sets the mode (only 0 or 1) and SKIPNUM (< 5). It **always** sends MODE, even when the mode is unchanged.
     - The mode changes at once, before any ACK.
     - Which app/panel issues the command is not known.
  3. **At contact** (the first FRI after net-up), after BORN and ROAM as needed:
     - MODE if the ACKed mode ≠ the mode, i.e. an earlier MODE never got its ACK;
     - else MODE if SKIPNUM changed.
- **The ACKed mode is set only when the MODE is ACKed.**
- **Not sent:** on SVP5/SVP6, per transaction, or after an ACTIVE.
- **ACTIVE (0xC7) never carries the mode.** It is **12 octets with the ESN** on both models.
  - An ACTIVE requested by an application is also 12 octets with the ESN.
  - MIS 8:45 (L15986): "Length of the packet: 12 octets", octets 9–12 ESN.
  - [log] bridge-20261215-141527 30.21 s: uplink `01ABCD 000001 00 C7 0B1EAE5E`.
  - **Earlier versions of 09's MPAK table ("MPAK 8 = mode, len 9"), 07 §8.5 ("0xC7, length 9, byte 8 = mode") and the `mobitex_decode_dteserv_active` comment were wrong.**
  - ACTIVE goes at contact if the channel differs from the last ACKed one (that is cleared at net-up) and after an SVP5 hit.
    - The VIIx adds the MIS L5689 rule: no ACTIVE on the same channel in battery mode.
- **Extended protocol only** (FRI byte 0x11 / SVP1/3 byte 17 ≠ 0; 09 §9, 14): BORN, ACTIVE, ROAM, INFO, ESN INFO and MODE go out as 0xDF.
  - Byte 6 = SSS | subtype, with **SSS = SKIPNUM index (0–4) in battery mode, 111 in normal**.
  - Then every status MPAK, and the answers to ROAMING ORDER, INFOREQ and ESN REQUEST, would tell the base the mode.
  - With REVISION INFO 0 (osmocom), **MODE is the only uplink that carries it.**
- **Defaults:** the mode is battery **and the ACKed mode is battery too**.
  - A fresh Palm is in battery mode and counts that mode as already known to the network. It reports it only through the BORN → MODE chain.
  - At net-up the Palm can force battery mode (when a saved copy of the mode disagrees). The ACKed mode then differs, so a MODE follows at contact.
  - The standard's reset value is NORMAL MODE (MASC L4977, MIS L24645, L5822, L8155). The Palm differs.
- **So:**
  - The Palm never changes mode without sending MODE.
  - Until that MODE is ACKed, the base's view is stale; it already sleeps.
  - A MODE that fails is repeated only at the next net-up.
  - **A base that lost its state (restart) is never told again**: the ACKed mode sits in the Palm's preferences. Only a new BORN, a user mode change or a radio off/on after a failed MODE produce one.
  - DIE → BORN → MODE would provoke it, but a DIE more than about 43 min after the last data deactivates the Palm (07 §6). Not usable.

#### b. What starts the transaction timer
The timer is SVP6 byte 9 × 250 ms. The default byte 9 is 0x28 (10 s). A timer of 0 is refused, so byte 9 = 0 means no timer.
| # | trigger | gate |
|---|---|---|
| 1 | net-up, before the radio is initialised | none (also normal mode) |
| 2 | SVP5 lists its MAN; then ACTIVE | none |
| 3 | SVP6 list hit | in battery mode (SVP6 is ignored in normal mode) |
| 4 | **a new uplink packet is taken** (app data and every status MPAK) | battery mode and **no packet pending** |
| 5 | **MRM received** to its own/group MAN: before the RE/seq/bad-block tests, so also duplicates, group MRMs and MRMs with bad blocks | battery mode |
| 6 | BKD (frame 0xC) received | battery mode |
| 7 | AKT received (then ACK) | battery mode |
- **Never started by:**
  - ACK/NACK/REB received;
  - RES received;
  - access grant (9);
  - FRI;
  - the Palm's own MRM/ABD attempts and repeats;
  - the ACK it sends (the start is the MRM receipt before it).
- **Ends:** expiry. The only early clear is on the net-shutdown path. INACTIVE leads there.
- **Expiry does not send the Palm to stand-by.** Stand-by is decided only right after an SVP6 (11.2):
  - straight after the SVP6;
  - or at the end of an other-channel scan that itself followed an SVP6.
  - In normal mode there is no stand-by.
  - Stand-by then also needs: no transaction timer, no sync timer, **no pending uplink**, not listed, not scanning, the handset-side precondition, MAN > 0x2F and a stand-by timer (11.2 step 5).
- **The assumptions in link.c `link_awake_heard()` and `link_awake_timer()`, checked:**
  - "listens TT after an SVP6 lists it": **right** (#3), from when the SVP6 is processed; the base's send time is earlier, so it is safe.
  - "after it receives an ACK": **wrong.** No start. It listens after our ACK only because stand-by waits for the next SVP6.
  - "after it sends any frame": **wrong as stated.**
    - Its own MRM/ABD/ABL/status MPAK started the timer when the packet was queued (#4), before the first attempt and unknown to the base. Repeats do not restart it.
    - An ACK/REB/NACK it sends answers a receipt that started it (#5, #7) at the end of our frame, earlier than we hear the answer. Without the short ACK (REVISION 0) the ACK can wait for a slot.
    - A long access (ABD, grant, repeats) plus our TT counted from the last frame heard can run past the Palm's own end.
- **How long it still receives** [the SVP6 grid as §11.4]:
  - A battery Palm that transmits or is otherwise awake at t keeps receiving at least until the **next SVP6** it processes. The exception is the 0.4 s other-channel scan right after an SVP6 at ≤ 38 dBµV (§11.2 step 4).
  - It then stands by after the **first SVP6 it processes after its timer expired** (start time + byte 9 × 250 ms), provided nothing else holds it.
  - So after its last ACK, or after our ACK of its MRM, it can receive until max(next SVP6, first SVP6 after the start + TT). It is asleep after that SVP6 for TTN × 250 ms − 1.5 s.

#### c. Normal-mode Palm and SVP5/SVP6
- In normal mode the whole SVP6 is ignored: list, TIME_TO_NEXT, byte 9 and byte 13 alike.
- No stand-by exists in normal mode, so its receiver runs except during channel scans.
- **Listing a normal-mode mobile in SVP6 is harmless.** A frame sent after the SVP6 reaches it as it reaches a battery mobile.
- An SVP5 hit makes it send ACTIVE in either mode (#2 has no gate). That is also harmless.

#### d. Standard: unknown terminals [std]
- The network "registers the operating mode" from MODE. A battery mobile is "addressed in the TRAFFIC LIST when traffic is pending", a normal one gets traffic at once (MIS 8:75 L17304–17310, MASC L8607).
- Mode is per terminal, kept by the network (distributed database, syspres §9). A base restart in a real network does not lose it. The Palm relies on that (a).
- Inactive only by INACTIVE or by network inactivation; then "regarded as inactive … until it receives any packet from the terminal" (MASC L6337, MIS L13359). There is no rule that a terminal not heard yet is inactive. A real network routes only to the base the terminal last registered with (ACTIVE/ROAM/BORN), so the case does not arise there.
- Terminal reset default: NORMAL MODE, first message BORN (MASC L4977–4981); at birth BORN + MODE (MIS table 4.6). The Palm's default is battery (a).
- MASC also calls power saving "the normal operating mode" (L8612).

#### e. Consequences for link.c [inf from a–d]
1. **Mode becomes three-valued: unknown (the default in `link_mobile_get`), normal, battery.**
   - Learn it from MODE octet 9 only; at REVISION ≥ 1 also from 0xDF SSS (111 = normal).
   - Not from ACTIVE (ESN). Correct the ACTIVE decoder comment.
2. **Unknown is scheduled like battery:** `link_listens()` needs a known window, and `link_svp6_list()` lists it.
   - Safe for both modes (c).
   - The cost to a normal-mode mobile is at most one CYCLE of delay for traffic it did not ask for.
   - Answers to its own traffic still fall in the window of item 4.
3. ~~Keep the per-MAN mode across base restarts~~ — **not done**, see f: a saved *normal* can be stale (a mode change while the base was down sends a MODE that fails and is repeated only at power-on), and the base would then send to a sleeping Palm and count failures up to inactivation; a saved *battery* is no better than unknown. A Palm born before a restart stays unknown, which item 2 makes safe.
4. **Awake windows from what really starts the Palm's timer:**
   - (i) An answer (ACK/REB/NACK) to our MRM, or the ACK to our AKT/BKD, proves receipt. Credit TT from **the end of that frame as we sent it**, not from when the answer is heard.
   - (ii) SVP6 list and SVP5 hit: credit TT from the SVP6/SVP5, as now.
   - (iii) Any other frame heard (its MRM, ABD, ABL, status MPAK, repeats), and our ACK to it: credit only until the **next SVP6 head minus the burst**, not TT. It is awake now, cannot stand by before that SVP6, and is listed there if traffic waits.
   - `link_mode(battery)` and `link_heard()` then use (iii).
   - Optional: a TT window may be extended to the first SVP6 at or after its end (b).
5. **The 2 s "surely awake" skip in `link_svp6_list()` stays valid** once windows are lower bounds of the Palm's timer (4 i/ii only). A (iii) window ends before the SVP6 and never suppresses the listing.
6. **No answer from a battery or unknown mobile:** an attempt counts toward MAX_REP / AKT / INACTIVATION only if it was sent inside a window from 4 (i/ii) or after an SVP6 that listed the mobile. Otherwise list it in the next SVP6 and repeat after it, without counting the attempt.
   - (a) never heard since start: unknown, listed while traffic waits; delivered after the SVP6.
   - (b) heard without MODE: unknown, plus the (iii) window from what was heard.
   - (c) unanswered while unknown: treated as battery as above. A normal-mode mobile that is really out of reach then fails on the counted, post-SVP6 attempts.

#### f. What osmocom does (link.c, 2026-12-15)
- `mobitex_mobile_t.mode`: `MOBITEX_MODE_UNKNOWN` (default), `NORMAL`, `BATTERY`, set only by MODE (`link_mode`). ACTIVE is decoded as the ESN.
- `link_listens()`: normal mode always; every mobile while no SVP6 goes (no TX frequency: no sweep, so nobody stands by); else only before `awake_until`, with the frame, the shift and the slack.
- `awake_until` (a lower bound of when it listens):
  - any frame heard (`link_heard`, which runs for MODE too): the next SVP6 head (e iii);
  - an answer to our MRM (ACK, NACK, REB with its seq) or the ACK to our AKT: the first SVP6 head at or after (end of our frame + TT − 0.5 s) (e i, with the optional extension);
  - an SVP6 that lists it: the same from the SVP6 (e ii);
  - ACTIVE (or any frame) from a polled mobile within TT of the SVP5: the same from the end of the SVP5 (e ii).
- Unknown and battery are listed in SVP6 while traffic waits; normal is not.
- Item 6 holds by construction: a frame goes to a battery or unknown mobile only inside such a window, so every unanswered attempt counts.
- A normal-mode mobile whose MPAK fails becomes unknown again (its MODE may have been lost), so later traffic is listed in SVP6 [policy, no source].
- Not done: 0xDF SSS (extended protocol, REVISION INFO stays 0; 14).

## 12. The base's timeline with a real Palm VII (2026-12-19/20)

What the base sends between frames and when it sends to a mobile, as on master since the commits named below, with
the evidence for each rule. The on-air runs (B210 base, the real Palm VII, MbxTest over the cradle port) and their
tables are in `real-palm-run-2026-12-19.md`. Constants are in `src/mobitex/link.c`. Marks as at the top; **[meas]**
measured on air or on the base's own TX IQ.

### 12.1 Between frames: idle fill and roam signal (33dc5f8f7, d8888c382, 2add43662)
- Before: with nothing to send the base sent header-only frames back to back, about 130 a second.
- Now: between frames the base sends the bits 1010... (`--idle-fill alternate`, the default) or unmodulated carrier
  (`--idle-fill carrier`, which a real base's downlink capture shows). It chooses the next frame in steps of one
  header-only frame's length. Every frame starts with its full bit sync 0xCCCC.
- The roam signal (a header-only frame with CFlags 2) comes at least every min(0.5 s, scan timer / 3), about every
  133 ms with SCAN_TIME 5 (§11.7). The free cycle has only the fill and the roam signal.
- [meas] Offline TX IQ: 7.3 header-only frames a second instead of 128, at least two in every 400 ms; every frame
  after the fill starts with 0xCCCC 0xB433.
- [meas] On air all MbxTest runs passed with the alternating fill as with carrier. The extra-MRM runs of that night
  were not caused by the fill (12.6). A share of the fill in first-exchange losses is not excluded: only one first run
  without it exists.

### 12.2 Modulation (e6b8227a0)
GMSK with BT 0.3 (`src/libfsk/gmsk.c`), deviation 2 kHz on a long run, 90° of phase per bit. Before: 2-level FSK with
half-cosine ramps, adjacent channels −28 dBc. [meas] Offline TX IQ: frequency within 3.9 Hz RMS of ideal GMSK inside
frames, adjacent channels −42.3 dBc (ideal GMSK of the same levels −42.5 dBc), 0 bit errors in our receiver. On
master since 2026-12-19; the on-air runs of 2026-12-20 used it. No on-air A/B against
the old modulator is recorded.

### 12.3 No downlink frame in the free cycle's slots (af1f8bdf1)
- No MRM, group MRM, RES or AKT starts before the end of the last slot of the FRI's free cycle (FRI end + slots ×
  slot length, TX time). ACKs, ATDs and REBs still go in it, as in the MIS figure of the free cycle.
- Reason: any mobile with traffic may send its access request in a slot (MIS L3167–3180), and a mobile that sends
  does not receive.
- [meas] On air, 3 of 17 missed MRMs started 315 ms after the FRI's end while the Palm was still sending an ABD in the
  last slot (from 271 ms). On the emulated Palm VIIx: 22 of 40 MRMs inside the slots before, 0 of 40 after.

### 12.4 The mobile's turn after our ACK (535c434fd, 82873c829)
- After the base's ACK of a mobile's MRM, the base sends that mobile no MRM, RES or AKT until the free cycle of an FRI
  that started at least `LINK_PACKET_START_S` (60 ms) after the ACK's end has been received. `--turn-cycles n` (1..4,
  default 1) keeps the turn open until the n-th such FRI. No FRI starts within those 60 ms. Other mobiles are not
  held.
- Reason, read from the code of the Palm VII's radio layer: a Palm VII with its next packet waiting starts it when our ACK arrives. It halts its receiver
  to set the channel (up to 20 ms) and reads its transmitter temperature twice (up to 20 ms each) before it waits for
  a slot. A frame arriving in that time is lost; one arriving in the slot wait is taken but aborts the Palm's send.
- [meas] An MRM right behind the ACK was lost in 13 of 25 cases, against 1 of 43 when the Palm had no packet of its
  own in the next free cycle. After an FRI right behind our ACK the Palm never sent its next packet in that free cycle
  (0 of 33). A real base (downlink capture, another network) follows each ACK of a granted MRM with an FRI or another
  mobile's frame; its MRMs to the mobile it had ACKed came 0.9 and 1.6 s later, after two and four FRIs.
- `--turn-cycles 2` against 1, on air 2026-12-20: repeats too few to separate them; with 2 the Palm received fewer
  downlink MRMs in an All run (20 to 22 against 25) but All took longer (117 to 160 s against 81 to 153 s). The
  default stays 1.
- [meas, analysis of the on-air copies] A copy sent at the end of the turn (about 0.6 s after the ACK) whose Palm
  uplink start followed 0.3 to 0.6 s later was missed in 24 of 212 cases (11 %), against 2.6 % for the other copies
  (p = 2e-6). That is the case a second free cycle would cover, at about 0.5 s per uplink MRM.
- **Not supported:** holding the downlink after the Palm's own ACK of our MRM. The same analysis found no higher miss
  rate there (5.5 % against 4.6 %, p = 0.32); a 63 ms hold after the Palm's ACK in an earlier on-air run did not
  lower the miss rate either.

### 12.5 Uplink answer windows: start values and release (c40a01767, f8b9b83e3)
- The base keeps an uplink window for each answer it asks for: the MRM after an ATD, the ACK/NACK/REB after a downlink
  MRM, the RES after a REB, the ACK after an AKT. The shift from the end of our frame to the answer, and the slack
  around it, are measured per mobile from three answers on; before that the start values hold.
- **Start values.** With the SDR's latency known (libsdr `sdr_path_latency()`): TX latency + RX latency + 8 ms
  turnaround + 5 ms margin, slack 60 ms. On the B210 at 240 kS/s the base logs "73 ms (SDR latency 50.0 + 9.5 ms,
  turnaround 8 ms, margin 5 ms), slack 60 ms". Without a known latency (IQ file or pipe, an SDR backend process, TX
  without time stamps, a device reached over the network): 300 ms and 150 ms as before. `--ul-delay` and `--ul-slack`
  given override both.
- **Release.** A window ends as soon as its expected frame has come complete. A frame still arriving, refused after
  its first block, or not come keeps the window. The MIS lets the base send downlink traffic at any time except while
  it knows the mobile is sending (MIS L3245–3248); once the answer is in, it knows that the mobile is not.
- [meas] 1177 answers in 9 runs: mean 68 to 72 ms, 14 to 79 ms, one outlier of 715 ms. The Palm's turnaround from
  the end of our frame to the start of its answer: at least 5 ms, median 6 to 7 ms, at most 22 ms.
- Effect: 12.6.

### 12.6 The slow first exchange of a new base process
- [meas] In some MbxTest All runs the Palm received 40 to 45 downlink MRMs instead of 24 to 28, all extra in "TCP
  host" and "UDP host".
  They were new IP packets, not link repeats: a slow first TCP handshake made the host's TCP resend SYN-ACKs, data and
  ACKs, the base's FIFO downlink queue held datagrams for 6 to 13 s, and each test's tail counted in the next.
- Trigger: the first exchange of a **new base process** (8 of 9 first runs after a base start: a first TCP handshake
  of 2.7 to 5.9 s instead of 1.5 to 1.7 s), not a freshly opened
  Palm network as first thought (every fresh-Palm run was also a base-first run). With the start values 300/150 ms and
  the grant window never released, the FRI after our ACK waited until ATD + 0.58 s, so the first SYN-ACK left 0.97 s
  after the SYN instead of 0.61 s. The host's second SYN-ACK then pre-empted the Palm's next packet, or our copy fell
  into the start of the Palm's own SYN retransmission. The base missed no access request (171 of 171 bursts decoded).
- Fixed by 12.5 and 12.7; the A/B tables are in `real-palm-run-2026-12-19.md` section 4.

### 12.7 Gateway: no second copy of a host datagram (56d505dc5)
A datagram from the TUN device is dropped, with one INFO line, while an identical one for the same MAN still waits in
the gateway or in the base's queue, the one being sent and not yet acknowledged included. Identical means the HPDATA
payload apart from its time stamp, and for raw IP that is not a fragment, apart from the IP identification and header
checksum. Once that copy is acknowledged or has failed, the next identical one goes out again.

### 12.8 Access requests and MRM length (fe187b93f)
An uplink MRM whose link control claims more blocks than the mobile's pending or granted access request asked for is
dropped at its first block, neither acknowledged nor delivered. An MRM of up to MAX_ACCESS blocks, or shorter than
the request, is taken; without a request any length is still taken. [meas] A Palm VII sends such frames after a
network close and reopen with a request unacknowledged: 22-block frames claiming 86 blocks for a 2-block request,
filled with stale buffer content, and an MPAK from MAN 000000.

### 12.9 Uplink AFC (e686a49d2)
The uplink receiver centres its slicer and trims its demodulator onto each burst's carrier: `palm-vii-frequency.md`
section 3.
