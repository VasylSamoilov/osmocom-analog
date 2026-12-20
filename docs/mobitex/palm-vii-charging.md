# Palm VII: transmitter battery, charging and radio power-up (Palm OS 3.2)

The Palm VII powers its transmitter from a NiCd pack that it charges itself from the AAA cells. While a charge runs,
or is suspended, the radio does not power up. This note gives the voltages and thresholds, how a charge starts and
ends, how the radio is powered up and refused, what Diagnostics and MbxTest do, and what was seen on the real unit.

Marks: **[code]** read in the Palm OS 3.2 ROM (the battery layer, HwrBattery) or in the Mobitex radio layer (NetIF,
`neti_0000.bin`) at the given offset, **[meas]** seen on the real unit, **[inf]** inferred, **[open]** not known.
`g` is the NetIF's globals block, `b` the battery layer's globals block (0x94 bytes). The notes behind this are
`palm-vii-radio-powerup.md` and `palm-vii-charge-conditions.md` in the reverse-engineering notes; where they differ,
the second wins (it corrects section 5b of the first).

## 1. Voltages and thresholds

HwrBattery selector 2 (AAA cells) and selector 3 (NiCd) return a scaled value, not ADC counts [code]:
value = (raw × cal + 0x800) >> 12, with raw the 12-bit ADC result and cal the full-scale value from the ROM tokens
`calk` (AAA) and `cncd` (NiCd). On this unit calk = 3041 and cncd = 7187, so one count is 0.74 mV (AAA) and 1.75 mV
(NiCd). **The AAA reading saturates at about 3040**: 3040 means "about 3.04 V or more".

The unit is millivolts [inf: the full-scale values and the help text's normal ranges, NiCd 5.0 to 6.0 V and AAA 2.0
to 3.0 V, fit; not confirmed by a second source]. All values below are in mV on that reading.

| value | where | meaning |
|---|---|---|
| 4320 (0x10E0) | NetIF | NiCd at rest below this: no transmission, immediate charge |
| 4150 (0x1036) | NetIF | NiCd after a transmission below this (or predicted to fall below it): a charge at the next charge hour |
| 4000 (0xFA0) | NetIF, HwrBattery | NiCd under load below this: no transmission, immediate charge; idle NiCd at or below this: charge now |
| 1950 (0x79E) | NetIF | AAA below this: the radio is refused |
| 5100 (0x13EC) | HwrBattery | NiCd at or below this after a reset: charge now |
| 2200 (0x898) | HwrBattery | AAA below this when a charge starts: the charge is entered suspended |
| 1750 (0x6D6) | HwrBattery | AAA with the charger on below this: suspend (or end, after 1200 s of charging) |
| 2600 (0xA28) | HwrBattery | AAA at or above this: a suspended charge resumes |
| 3500 / 6900 (0xDAC / 0x1AF4) | HwrBattery | NiCd with the charger on outside these: the charge ends in a fault |
| 2500 (0x9C4) | Diagnostics | AAA above this before Diagnostics retries a radio refused for the AAA load |

The transmit checks against 4320 and 4000 are in `08-palm-vii-timing.md` section 4.

## 2. HwrBattery selectors

| selector | what it does [code] | used by |
|---|---|---|
| 0 | set up the battery globals, the calibration and the load table | system start |
| 1 | start the charge state machine (only with radio hardware) | system start |
| 2, 3 | AAA, NiCd: {UInt16 mV, UInt16 raw >> 4} | NetIF, Diagnostics |
| 4 | charge request {UInt32 time, UInt16 reason} | NetIF |
| 5 | stop a charge, no result code | the factory test application only |
| 6 | the charge information block (0x24 bytes, section 6) | Diagnostics, the battery alert, applications |
| 8 | set the calibration | the factory test application |
| 9 | update the AAA percentage | the system timer |
| 0xA | suspend a running charge | sleep |
| 0xB | power-load request (section 3) | NetIF, backlight, infrared |
| 0xC | power-load release | NetIF, backlight, infrared |
| 0xD | wake check: alert, and re-evaluate a suspended charge | key and power interrupts |
| 0xE | clear the alert flag | the battery alert |

The charge state machine is an alarm procedure. It runs every 30 minutes when idle, every 30 seconds during a
charge, after 2 seconds for a maintenance pulse, and on the commands of the selectors above.

## 3. The power-load request (selector 0xB)

Selector 0xB is not a state query. It asks for a load: {UInt8 load id, UInt16 amount, UInt8 result} [code]. The
radio is load id 6. Other ids: 1 backlight, 2 infrared, 4 the charger itself. The result:

| result | meaning | what the NetIF makes of it |
|---|---|---|
| 0 | granted | the radio may start |
| 3 | already granted | the radio may start |
| 1 | refused: the AAA cells would sag below 1.70 V under the total load | 0x1269 (AAA cannot carry the radio) |
| 5 | refused: a charge is running | 0x126B (transmitter charging) |
| 6 | refused: a charge is suspended (AAA low) | 0x1271 (charge suspended) |

Selector 0xC releases a load (result 4: it was not held). The NetIF asks for its load in MobitexOperatingState(1),
at the start of the radio, and releases it at every radio shutdown, just before it hands the charge request over
(section 4).

## 4. When a charge starts

**From the NetIF, at every radio shutdown** (MobitexDeinitComplete → MobitexStartNiCdCharge 0x72DC) [code]. In order:
1. the NiCd reading taken during the last transmission is below 4000: charge now;
2. the NiCd reading taken at the radio start is below 4320: charge now;
3. the NiCd-low flag is set (a transmission was refused for the NiCd): charge now;
4. the reading during transmission is below 4150, or a transmission's predicted sag reaches it: **a scheduled charge,
   at 10:00 the same day if the hour is 0 to 5, else at 02:00 the next day** (literal reading of 0x72A4..0x72BC);
5. otherwise none.
Then HwrBattery(4) gets {time, reason}. A request made while a charge runs is ignored; of two scheduled requests the
earlier time wins.

**From the battery layer itself** [code]:
- at each idle alarm (every 30 min): NiCd at or below 4000 → charge now;
- at the system start after a reset with memory erased [inf: the meaning of that reset flag]: NiCd at or below 5100 →
  charge now.

**Deferral.** A charge does not start while another load (radio, backlight, infrared) is granted: a due start is
moved on by 300 s at a time. The NetIF releases the radio's load before its request, so an immediate request starts
at once unless the backlight or infrared holds a load.

**Maintenance pulse.** While idle, with no load and AAA above 1750, the charger is switched on for 2 s at each
30-minute alarm. Its purpose (a trickle top-off) is inferred.

## 5. During a charge, and how it ends

At the start: AAA at or above 2200 → the charger is switched on; below 2200 → the charge is entered suspended
(result 5) and the alert flag is set. Every 30 s the state machine checks, in this order [code]:

1. paused because another load was granted during the charge: no other test;
2. suspended: AAA at or above 2600 → resume; otherwise charger off, and after 1200 s of charger-on time → end
   (result 6);
3. AAA with the charger on below 1750: charger off; after 1200 s of charger-on time → end (result 6), else suspend
   and set the alert;
4. NiCd below 3500 or above 6900 → end in a fault (result 7);
5. charger-on time at or above 4200 s (70 min) → end (result 3);
6. less than 60 s of charging: no sample;
7. −ΔV: the NiCd sample is compared with the one 9 ticks (270 s) earlier; any drop ends the charge (result 2, or 1
   if it happens at the first comparison).

| result | meaning |
|---|---|
| 0 | normal start (also after a stop by selector 5) |
| 1 | −ΔV at the first comparison (the pack was already full) [inf: name] |
| 2 | −ΔV, the normal end |
| 3 | 70 minutes of charger-on time |
| 5 | AAA below 2200 at the start: suspended |
| 6 | AAA too low with the charger on after at least 1200 s |
| 7 | NiCd outside 3500..6900 with the charger on: fault |

There is no temperature check and no end on a voltage peak. After the end nothing is scheduled; the idle cycle
starts again, and the NetIF's requests are taken again at its next radio shutdown.

**A suspended charge sets no alarm** [code 0x1507C]. It resumes only on a key or power interrupt (selector 0xD), when
the last other load is released, or on a clock change. A charge suspended for low AAA cells at night therefore
stays suspended, and keeps refusing the radio, until the unit is touched.

**Notification.** A normal end (results 1, 2, 3, 6) tells nobody. Results 5 and 7 and the AAA suspension set the
alert flag; the system then shows "Charging was interrupted. The transmitter power source may need to be replaced."
for result 7, or the AAA-too-low alert otherwise, and clears the flag. Applications have to poll selector 6.

## 6. The charge information block (selector 6)

The caller sets the first word to 0x24 [code]:

| offset | content |
|---|---|
| +2 | NiCd at the last alarm |
| +4 | flags: bit 0 charging, bit 2 paused for another load, bit 3 another load granted, bit 4 suspended (AAA low), bit 5 alert pending, bits 8..10 result, bits 12..14 reason |
| +6 | scheduled start (seconds since 1904), 0 = none |
| +0xA, +0xE | start and end of the last charge |
| +0x12, +0x14 | highest and last NiCd during the charge |
| +0x16 | next alarm |
| +0x1A | load total |
| +0x1C | seconds left: 4200 − charger-on time while charging (meaningless while suspended) |
| +0x20, +0x22 | maintenance pulses done / skipped |

Diagnostics shows from it "Charging", "Suspended" or the AAA text, "Scheduled Charge" (Today / Tomorrow, time) and
"Charge Finish (approx.)": now + the seconds left during a charge, or the scheduled time + 50 minutes. The real end
is usually earlier (−ΔV).

## 7. Radio power-up and its refusal

An application, or the Net Library when its first socket opens, sets the interface setting
`netIFSettingPowerUp` (0x21) to 1 [code]:
- The NetIF's handler only posts a message to its task and **always returns 0**.
- The task sets the power byte (g+0x1859) to 1 and calls MobitexOperatingState(1): the power-load request (section 3),
  the antenna, NiCd at or above 4320 and AAA at or above 1950.
- On an error it stores the reason in g+0x85E and runs the shutdown path, which clears the power byte again.

So **during a charge every power-up is refused: the Set returns 0, the setting reads 1 for a moment and then 0**.
Reading setting 0x800A (2 bytes) returns the stored reason and clears it:

| reason | meaning |
|---|---|
| 0x126B | transmitter charging |
| 0x1271 | charge suspended, AAA low |
| 0x1269 | refused: the AAA cells would sag under the radio |
| 0x1266, 0x1270 | NiCd low, NiCd sag under transmission |
| 0x126A, 0x126C | antenna down, antenna went down |

Other ways to the same symptom [code]:
- **The interface is down** (sleep or the last close): the Set is posted nowhere; netIFSettingUp (1) reads 0. The
  interface comes up again with `NetLibConnectionRefresh` (or `NetLibIFUp`).
- **The 1 s tick** checks the antenna and both batteries (not the load request): a battery that falls low while the
  radio runs drops it. A charge that starts while the radio runs is not seen; it cannot start then anyway (section 4).
- **A "no buffer" event** (received frame dropped for lack of a buffer, counter g+0xE8C) frees the pending packets,
  queues INACTIVE and clears the power byte: the radio stops receiving and the signal reads −113 dBm until the next
  power-up. Seen on air on 2026-12-20 (`real-palm-run-2026-12-19.md` section 6).

Nothing in the NetIF powers the radio up again after a charge or such a shutdown. Each refused attempt runs the
shutdown path again, which hands a new charge request over each time.

## 8. How Diagnostics powers up

Diagnostics opens `.CTPWireless` and a raw socket (the first socket makes the Net Library set 0x21 = 1) [code]. At
every display update it checks, in order: charging (selector 6, bit 0), the antenna, setting 0x800A; with none of
them it reads 0x21 and, if 0, sets it to 1 and waits 4 s before judging. On a refusal it waits until the cause is gone
(no longer charging, the antenna up, AAA above 2500), then calls `NetLibConnectionRefresh(ref, true)` and sets 0x21 to
1 once. Opening Diagnostics after another application has closed the Net Library also restarts the radio this way.

What an application should do, in short: read selector 6 and netIFSettingUp first; if charging, report it and wait;
if the interface is down, refresh it; then one Set; read 0x21 and 0x800A after the task has run (Diagnostics waits
4 s).

## 9. What MbxTest does

MbxTest (`tools/mobitex/palm-test/README.md`, section 4; commit 7290a60c0) follows section 8:
- it powers the radio up once per network open and checks the power setting at every test (each of All's tests,
  every minute of Idle);
- before a power-up it prints the charge state from selector 6, e.g. `radio: charging, at most <n> min left`,
  `radio: charge suspended, AAA low`, `radio: charge scheduled <hh:mm>, in <n> min` or `radio: not charging, last
  charge <hh:mm>: <how it ended>`;
- while a charge runs it does not try: the test fails with `radio unavailable: charging, ...`;
- one second after a power-up it prints `radio power: <0|1>, no reason` or the 0x800A reason;
- `STATUS` (remote, or Options > Status) prints the charge line and `batteries: NiCd <n>, AAA <n> (mV, unit
  inferred)` also with the network closed.

## 10. On the real unit

**RAM dump of 2026-12-14** [meas, read from the dump]: the last charge was the after-reset charge (reason 4). It
started at the default clock 1999-01-01 13:00:02 and ended 180 s later with result 7 (fault): the NiCd rose 5899 →
6273 → 6543 → 6768 → 6922 over 30 s ticks, above 6900. The alert flag was clear, so the fault alert had been shown and
acknowledged. [inf: about 300 mV per 30 s under charge points to a high internal resistance of the NiCd pack, i.e. a
worn pack.]

**2026-12-19**, before the activation runs [meas]: transmitter NiCd 5.19 V, AAA 3.04 V.

**2026-12-20** [meas]:
- From about 03:25 to 10:16 the radio did not come up: at 03:30 MbxTest found the network open with the signal at
  −113 dBm; at 09:59 (MbxTest 7f8391cc9) the Set of 0x21 to 1 returned 0 and the setting stayed 0, with no uplink
  frame on air. MbxTest did not yet read the charge state or 0x800A then.
- After a reset at 10:16 the radio worked again.
- MbxTest 7290a60c0 at 11:22: `radio: not charging, last charge 3:00: AAA low`, then `radio power: 1, no reason`
  and a ping that passed. Its battery readings at that time were NiCd 5187 and AAA 3040 (the saturated AAA value of
  section 1); the log of the ping run is kept, the battery line only in the session notes.

Reading: MbxTest prints "AAA low" for result 6 and the time of the charge's end (block +0xE), so a charge ended at
03:00 because the AAA cells sagged below 1750 with the charger on after at least 1200 s of charging [code]; a 02:00
start fits the scheduled hour of section 4 [inf]. What refused the radio after
03:00 was not read at the time [open]: the code allows a new suspended or running
charge, or result 1 (AAA cannot carry the radio, 0x1269). Why the reset ended it is not known either. Cells that read 3040 at
rest and fall below 1750 under the charger have a high internal resistance: fresh AAA cells are advised.

## Open

- The unit mV is inferred, not confirmed from a second source.
- What refused the radio from 03:25 to 10:16 on 2026-12-20 (section 10): read selector 6 and 0x800A when it happens
  again (MbxTest now prints both).
- The charge state machine's start (selector 1) clears the state flags and times at system start, yet the 03:00 end
  time was read at 11:22, after the reset at 10:16. Which kind of reset that was, and what survives it, is not known.
- The meaning of the reset flag that triggers the after-reset charge, and of load ids 0, 3, 5 and 7.
- Whether a low-battery interrupt without a suspension can end a charge with result 3 at once (a literal reading of
  the code, not observed).
