# Real Palm VII vs osmocom base, 2026-12-19/20

On-air runs with the B210 base (`tools/mobitex/sdr/base-run.sh`, downlink channel 3981 = 939.7625 MHz, uplink 861 =
900.7625 MHz, base 1 area 1) and the real Palm VII (Palm OS 3.2), Elaine and `echo-server.py` on the host, MbxTest
driven over the cradle serial port (`tools/mobitex/palm-test/README.md`). Run folders (base.log, remote logs, the
host's TUN capture, uplink IQ) are under `osmo-test/` in the mobitex project. What the base does now, rule by rule,
is in `08-palm-vii-timing.md` §12; this note keeps the runs and the numbers.

Marks: **[meas]** measured, **[inf]** inferred, **[open]** not known. "Palm MRMs" in sections 3 to 5 are the
downlink MRMs the Palm received, from the difference of its MRM counter (MbxTest's `rx ... MRM`) over a test or a
run; the base's own repeats are counted separately.

## 1. What works on air

From 2026-12-19 [meas]:
- the base decodes the Palm's uplink live (FEC 0 in its log);
- the Palm VII was activated on our network over the air (MAN 0x01B001, with our sample server key, version 100, installed over HotSync;
  `activation-workflow.md`, `server-key.md`);
- web clipping, Elaine's secure (https) page and mail (5 test mails and Get More) work;
- MbxTest All passes 8 of 8 (TCP to 10/8 and to the host, UDP, ping both ways, CTP, Web, Mail).

The base must sit on the Palm's frequency: with `--sdr-ppm` far from it the Palm finds no coverage, or decodes our
frames and sends nothing that reaches us. How to set it, and the Palm's own frequency correction:
`palm-vii-frequency.md`. From 18:12 on 2026-12-19 the base ran at `--sdr-ppm -0.8`, then stepped through the walk
of that document; from 00:28 on 2026-12-20 it ran at +4.4 (the base on frequency), where the Palm had followed.

## 2. Missed downlink MRMs

The base repeated some downlink MRMs because the Palm sent no ACK [meas]:

| run | base | MRM sends | repeated |
|---|---|---|---|
| 13:27 (both directions recorded) | first on-air base | 23 | 6 |
| 15:34 | after two scheduler trials, later dropped | 80 | 13 |
| 19:41 | master, `--sdr-ppm -0.8`, RX gain 25 | 66 | 17 |
| 19:52 | free-cycle hold alone | 51 | 17 |
| 20:30-21:05 | carrier between frames + free-cycle hold + turn after our ACK | 102 | 2 |

- Not RF: an RTL-SDR next to the Palm decoded every missed copy clean (runs at TX gain 40 and 50), and the Palm's own
  readings were −63 to −51 dBm with 8 of 8 tests passed. Not tied to the frame content, the position in the sweep or
  the SVP6 cycle.
- Cause [inf from the Palm's code, consistent with the timing]: our MRM arrived while the Palm's receiver was off, when
  it set its channel at the start of its next packet right after our ACK or while it sent, or during its transmitter
  temperature wait. The rules that came out of it are `08-palm-vii-timing.md` §12.3 and §12.4.
- In the 20:30 runs the Palm's "dropped while the host waited" counter (EA8) rose by 58 to 74 per All run, against
  1449 in the 19:41 baseline; CRC errors 0.

## 3. Extra MRMs in TCP host and UDP host

Palm MRMs per MbxTest test (the difference of its MRM counter) in the All runs of 2026-12-19 [meas]:

| run | idle fill | Palm MRM at start | TCP 10/8 | TCP host | UDP host | All |
|---|---|---|---|---|---|---|
| 20:29 r1 | carrier | 0 | 4 | 8 | 6 | - |
| 20:29 r3, r4 | carrier | 50, 74 | 4, 5 | 6, 5 | 3, 4 | 24, 26 |
| 21:31 r1, r2 | carrier | 100, 124 | 4, 4 | 7, 6 | 2, 3 | 24, 26 |
| 21:40 r1 to r4 | carrier | 162 to 241 | 7, 4, 5, 5 | 6, 6, 5, 5 | 4, 3, 4, 4 | 28, 25, 26, 27 |
| 22:45 r1 | 1010 | 0 | 5 | 17 | 11 | 44 |
| 23:12 r1, r2 | 1010 | 0, 45 | 6, 4 | 19, 7 | 8, 3 | 45, - |
| 23:27 r1, r2 | 1010 | 0, 37 | 7, 5 | 13, 5 | 6, 3 | 37, 24 |
| 23:39 r1, r2 | 1010 | 0, 34 | 6, 4 | 11, 6 | 6, 3 | 34, 23 |

- The extra MRMs were new IP packets, not link repeats: the host's SYN-ACK timer copies, ACKs answering the Palm's
  repeated stale ACK (every 1.52 s while it waits), data and FIN repeats, and the previous test's tail still in the
  base's FIFO queue (datagrams waited 6 to 13 s in the high runs, 0.2 to 4.5 s otherwise).
- What started it: a slow first TCP handshake (TCP 10/8) of 2.7 to 5.9 s instead of 1.5 to 1.7 s; the TCP host
  handshake that followed then took 5.5 to 11.3 s in the high runs.
- First reading: a freshly opened Palm network (all high runs started at Palm MRM 0). Corrected: the trigger is the
  first exchange of a **new base process**, 8 of 9 first runs after a base start, including runs with the Palm's
  network already open; every fresh-Palm run was also a base-first run. Mechanism: `08-palm-vii-timing.md` §12.6.
- The base missed no access request: every one of 171 uplink bursts in the first-exchange windows was decoded. An
  "attempt 1" access request was the Palm's own try that our duplicate SYN-ACK had pre-empted (the Palm's pre-emption
  counter matches 23 of 25 such tries).
- The host's TCP amplified it after a reboot (no cached round-trip time: a 3 s first retransmission), but did not
  start it [inf from the timings].

## 4. A/B of the fixes (2026-12-20, `--sdr-ppm 4.4`, 1010 fill, a new base process per session)

Palm MRMs in TCP host and UDP host, the base's MRM repeats and the Palm's access retries per session [meas]. There
is no control arm of the same night: the comparison is with the runs of 2026-12-19, where normal runs had 5 to 7 and
2 to 4 and the high runs (all first runs after a base start) 8 to 19 and 6 to 11. Every session passed 8 of 8.

| base | TCP host | UDP host | MRM repeats | access retries |
|---|---|---|---|---|
| `--ul-delay 70 --ul-slack 50`, no code change | 9 / 12 / 6 / 6 | 6 / 5 / 4 / 3 | 2 / 2 / 2 / 0 | 2 / 3 / 1 / 0 |
| windows released on arrival, start values from the SDR latency (73 / 60 ms) | 9 / 7 / 8 / 8 | 2 / 2 / 2 / 2 | 1 / 1 / 1 / 1 | 3 / 0 / 1 / 1 |
| the same + gateway duplicate drop | 5 / 6 / 6 / 6 | 2 / 3 / 3 / 3 | 0 / 1 / 1 / 1 | 1 / 1 / 0 / 0 |

- The arm with the old defaults (300 / 150 ms) completed one session, a normal one (TCP host 5, UDP host 3), before
  the Palm's receiver stopped (section 6); the A/B went on with the new arms only.
- The cascade is gone with the second arm; the duplicate drop takes TCP host back into the normal range. The second
  and third arms are on master (f8b9b83e3, c40a01767, 56d505dc5).
- [open] One first-exchange repeat per session remains.

## 5. `--turn-cycles` 1 against 2 (2026-12-20 10:16-10:51)

| | sessions | MRM repeats | access retries | Palm MRMs in All | Palm MRMs in TCP host | All took |
|---|---|---|---|---|---|---|
| `--turn-cycles 1` | 4 (one more invalid: the echo server stopped) | 2 / 0 / 0 / 0 | 2 / 1 / 1 / 1 | 25 / 25 / 25 / - | 7 / 6 / 5 / - | 81 to 153 s |
| `--turn-cycles 2` | 5 | 0 / 0 / 0 / 1 / 0 | 1 / 0 / 0 / 0 / 0 | 22 / 20 / 20 / 21 / 22 | 5 / 4 / 4 / 4 / 4 | 117 to 160 s |

Too few repeats to tell the two apart. On master (82873c829) with the default 1; a default of 2 would need more
sessions.

## 6. The Palm's receiver stopped (2026-12-20 00:46:58 and 00:58:26)

- [meas] The Palm's frame counters froze, MbxTest's Info said "radio: on, has a channel", the signal read −113 dBm,
  while the base and the downlink were fine (RTL-SDR). Just before: the Palm's "no buffer" drop counter went from 0
  to 1 (the second time 1 to 6), 19 slot-wait timeouts, two downlink MRMs unanswered. Opening and closing Diagnostics
  restarted it (−75 dBm, ACTIVE at 00:56:08).
- Cause, read from the ROM's code: a "no buffer" event frees the pending packets, queues INACTIVE and clears the
  radio's power byte; only a new power-up brings the radio back (`palm-vii-charging.md` §7). MbxTest now powers it up at every network open.
- Before both events the Palm's TCP had stopped taking packets (both TCP host tests failed): the Net Library holding
  its buffers [inf]. The base can only lower the risk, by not sending duplicate host datagrams (the gateway duplicate
  drop; run 2 had 5 copies of one SYN-ACK in 9 s).

## 7. The radio refused to power up (2026-12-20 03:25-10:16)

The Palm's radio did not come up until a reset; MbxTest later read "last charge 3:00: AAA low". The transmitter
charging and the power-up refusal are described, with this observation, in `palm-vii-charging.md` §10.

## 8. Open

- One first-exchange MRM repeat per base session (section 4).
- The first downlink sequence number after a base restart: a Palm drops an MRM whose sequence number equals the last
  one it got, also across temporary MANs, so a new base process starting at seq 1 can lose its first MRM (seen once,
  at the first activation try); what the standard wants for the first seq after a restart is not checked.
- What refused the radio from 03:25 to 10:16 (section 7).
- The Palm settles about 1.2 ppm below the base (`palm-vii-frequency.md` §4.6); accepted, not pursued.
