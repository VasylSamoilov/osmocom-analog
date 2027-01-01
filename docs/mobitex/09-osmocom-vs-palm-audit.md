# osmocom Mobitex base vs Palm VII — bit-level audit

Code: `<osmocom-analog>/src/mobitex/` as it was before the changes below (line numbers refer to that tree).
Palm behaviour: 06 (TX), 07 (RX), 08 (timing).
**Update 2026-12-15:** the downlink delivery items are done in `src/mobitex/link.c` (commit "mobitex: link layer after the MIS"): ACKs are matched to the outstanding MRM (per-mobile seq 1..14, repetitions up to MAX_REP, NACK), a REB is answered with a RES of the asked blocks, the base sends REB/takes RES for uplink MRMs with bad blocks, and the Palm's AKT answer is used. Rows below marked so; the rest of the audit is as of its HEAD.
**Update 2026-12-15, later:** every item of "Required changes" at the end is done; each is marked there. The tables below are left as the audit found the code, with the old line numbers. What osmocom does now is in the comments at the functions and constants of `link.c` (link layer), `gateway.c` (datagrams) and `mobitex.h` (frame and field layouts). Two readings of this audit were corrected later:
- Type 31 (0xDF) is the MASC **LOWPOWER** MPAK (MASC 5.3.24, extended battery saving protocol): byte 6 = SSS (bits 7–5, MODE/SKIPNUM; 111 = normal mobile mode) | TTTTT (bits 4–0, the subtype = the type it replaces). "Not LOW POWER" in §5 and item 7 is wrong; the decoding (type from byte 6 & 0x1F) is right.
- The SVP3 channel list is read only when every block of the SVP is good, not "only if MAN = 0" (07 §8.4).
- Receive side, 2026-12-15: BKD is parsed as the Palm reads it (flags word bytes 6–7; bit 3 uplink channel bytes 8–9, downlink +3120; bit 4 downlink bytes 0xA–0xB, uplink −3120; byte 0xC × 1 s), checked with a synthetic BKD; channel numbers shown with the band of `--fbi` (no frame carries the FBI; the unused `sweep.fbi`, always 0, is gone); link frames other than MRMs show `MAN=… (sender|addressee)` instead of a `DestMAN` that was the sender on the uplink.

**Update 2026-12-20:** after on-air runs with a real Palm VII the base no longer sends filler or silence frames between frames (§1): it sends the bits 1010... or carrier, with a header-only frame (CFlags 2) as the roam signal about every 133 ms with the default SCAN_TIME; the downlink is GMSK BT 0.3; an uplink MRM longer than its access request is dropped. These and the timeline rules (free cycle, the mobile's turn after our ACK, answer windows) are in 08 §12.

Status: **OK**, **WRONG** (Palm needs another value/layout), **MISSING**, **UNKNOWN** (neither the Palm's behaviour nor a capture settles it), **NAME** (value right, osmocom's name or comment wrong).

## 0. Layers common to every frame

| field | osmocom | Palm / real network | status |
|---|---|---|---|
| bit sync | base 0xCCCC, mobile 0x3333, 16 bits, 1 repetition (`MOBITEX_TX_PREAMBLE_REPS`) | The Palm's radio builds the sync itself, and the real bursts start 0x3333 → B433 | OK |
| frame sync | 0xB433 (index 1) | network id 0xB433, from the Palm's identity record | OK |
| header 24 bits | `[cb1 8][cb2 8][p1 4][p2 4]`: cb1 = base(6)<<2 \| area>>4, cb2 = area&0xF<<4 \| CFlags | Palm header word: base = bits 15–10, area = 9–4, CFlags = 3–0. Five real bursts decode with the same layout | OK |
| CFlags bit 0 | — | **cancels the free cycle**: no TX slot until the next FRI (08 §2) | OK (osmocom sends it nowhere) |
| CFlags bit 1 | 2 on fillers, silence and header-only SVP | **roam flag**, counted per channel; the initial scan needs ≥ 2 (08 §11.7) | OK |
| CFlags bits 2–3 | dsp.c: `(cflags & 0x06) != 0` = no data blocks (RAMnet) | not used by the Palm VII; its radio decides header-only vs data | UNKNOWN (keep 0) |
| block coding | 18 data + CRC16 (SR 0xF8E7 / CR 0x2A5D, poly 0x0811), (12,8) Hamming, 20×12 column interleave, scrambler 9-bit seed 0x1E started after the header and run through all blocks | the Palm's radio does all of it; the real bursts check out with exactly this (tools/burstdec) | OK |
| link control byte 3 | `frame_id & 0x1F \| (bytes_last bit4) << 5`; **bit 7 never set** | bit 7 = **RE, response required** (Palm MRM always 0x81 \| bl4<<1); bits 6–5 = bytes-last bits 5–4 for MRM (bl = (b3 & 0x60)>>1 \| b4>>4, 06 §5) and FFG for FRI | **WRONG** for downlink MRM (§6) |
| link control byte 4 | `seq & 0xF \| (bytes_last & 0xF) << 4` | same for MRM/ACK/NACK/REB/RES; for ABD = **requested block count**; for FRI/SVP/TST = priority (bits 7–5) / mask (4–0) | OK for TX; **NAME** on RX of ABD |
| link control bytes 0–2 | named `dest_man` everywhere | downlink: addressee (own/group MAN; FRI/SVP/TST use the mask instead); **uplink: the Palm's own MAN (sender)** (06 §1) | NAME on RX (value used correctly as reply address) |
| bytes-in-last-block | see each frame | = bytes of the **frame data** (link control + MPAK + payload as one stream) used in the last 18-byte block, 1–18. The payload length is 18·n − 24 + bl. | **WRONG** in all MRM builders (§6) |

## 1. Filler / silence / header-only SVP (`mobitex_tx_filler` 1320, `mobitex_tx_silence` 1285, `tx_svp` type 0)

| field | osmocom | Palm | status |
|---|---|---|---|
| header base/area | --base-id/--area-id (default 0/0) | stored; the Palm VII does not reject 0. The real Palm locked onto 1/1 | UNKNOWN for 0 (use 1/1) |
| CFlags | 2 | bit 1 roam, bit 0 must be 0 | OK |
| blocks | none | header-only → counted as a header (roaming/scan logic) | OK |

## 2. FRI (`mobitex_tx_fri` 1576) — Palm reading 07 §1

| byte | osmocom | Palm reads | status |
|---|---|---|---|
| hdr CFlags | 0 | 0 (data follows) | OK |
| 0–2 | 000000 | with mask 24 any MAN passes | OK |
| 3 | 0x6E (id 0x0E, bit 6, bit 5) | bits 7–5 kept. **Bit 5 = 1 required** (else header only), and checked again before an uplink (06 §2) | OK |
| 4 | 0x18 | priority 0 (bits 7–5) ≤ the Palm's; mask 24 = all mobiles | OK |
| 5 | 1 | block count | OK |
| 6 | `tx_rand_slots` (5) "RAND_SLOTS" | **number of slots the random slot is drawn from and counted to** (08 §2) | OK (name = MobyMon RAND_SLOTS) |
| 7 | `tx_free_slots` (5) "FREE_SLOTS" | stored, not used for slot choice on the Palm VII | OK |
| 8 | `tx_max_access` (1) | **MAX_ACCESS** | OK (real 1) |
| 9 | `tx_slot_length` (17) | slot = ×4 ms; first slot at S − 13 ms | OK (real 0x11) |
| 10 | max_speech 0 | not read | OK |
| 11 | 0 "TIMEOUT" | not read | OK |
| 12 | tx_prio 0 | not read | OK |
| 13–16 | 0 | not read | OK |
| 17 (0x11) | 0 (since 2553b47f8) | ≠ 0 → short ACKs and 0xDF-form status MPAKs | OK (real network 1; see §9) |
| osmocom free-cycle window | `tx_free_slots × slot` (2035) | the Palm counts **byte 6** slots | **WRONG** (name): use `tx_rand_slots` |

## 3. SVP (`mobitex_tx_svp` 1368) — Palm reading 07 §5

Common block bytes 0–5: MAN 0, byte 3 = 0x0F (bl = 1 → bit 5 = 0), byte 4 = 0x18 (priority 0, mask 24), byte 5 = 1 (2 with a channel list). **OK.** Byte 6 = sweep type. OK.

SVP1 / SVP3 (bytes 7–17 stored; type 1 ignored in battery mode, type 3 ignored in normal mode):

| byte | osmocom | Palm name (MobyMon) and use | real SVP1 | status |
|---|---|---|---|---|
| 7 | txpow 0 | TXPOW (power reduction, 06 §2) | 0 | OK |
| 8 | rssi_proc 1 | RSSI_PROC (scan mode test == 1) | 1 | OK |
| 9 | rssi_period 5 | RSSI_PERIOD ×20 ms | 5 | OK |
| 10 | 9 (fixed) | TIME_TO_NEXT (also SVP6 byte 8; sync/leave timers) | 9 | OK |
| 11 | max_rep 3 | **MAX_REP** (attempt limit) | 3 | OK |
| 12 | 0 | BASEST | 0 | OK |
| 13 | scan_time 5 | SCAN_TIME ×100 ms (scan timer, 08 §7) | 5 | OK |
| 14 | bad_base 9 | BAD_BASE | 9 | OK |
| 15 | good_base 9 | **GOOD_BASE** = initial-scan dBµV threshold | 9 | OK |
| 16 | better_base 5 | BETTER_BASE | 5 | OK |
| 17 | tx_prio 0 | ≠ 0 → short ACKs / 0xDF MPAKs | 0 | OK |
| channel list (SVP3, 2nd block) | blk1[0] = count 1, [2..3] UPFREQ, [4..5] DOFREQ | count = frame byte 0x12 (blk1[0]) ≤ 0x1F, entries 4 bytes from frame byte 0x16 (blk1[4]), channel = b0<<8 \| b1; only if MAN = 0 | OK by coincidence (entry 0 = DOFREQ); blk1[2..3] ignored by the Palm. Receive side (mobile mode) fixed 2026-12-15: parses count + 4-byte entries from frame byte 0x16 when every block is good, the length from the block count (an SVP's byte 4 is priority/mask, not bytes-last); checked by decoding the base's own SVP3 (`Channels=1 current Ch3981=939.7625MHz`) |
| receive-side comment 857 | lists byte 7 MAX_REP, 8 SLOT_LENGTH … | the real order is the table above | **WRONG** (comment / RX decoder labels; does not affect TX) |

SVP2 / SVP4 (only acted on when activated; 2 ignored in battery mode, 4 in normal mode):

| byte | osmocom | Palm | status |
|---|---|---|---|
| 7 | 1 "local system channel opened" | command: 1 → go to that channel (an order) + sync timer; 3 → back to the normal channel; 4 → store the channel; 5 → clear it | UNKNOWN effect of repeated cmd 1 on the own channel |
| 8–9 | UPFREQ | not read | — |
| 10–11 | DOFREQ | channel | OK |
| main.c 494 | DOFREQ defaults to the TX channel → **an SVP2 goes out every 4th SVP** | an activated Palm is ordered to its current channel each time | **WRONG**: send SVP2 only when --dofreq/--upfreq is given |

SVP6 (battery mode only):

| byte | osmocom name (value) | Palm use (08) | status |
|---|---|---|---|
| 7 | cycle_time (1) | stored | NAME |
| 8 | time_to_next (5) | **the cycle**: sync timer TTN × 75 + 500 ticks, leave-current TTN × 100 − 1 − SCAN_TIME × 10 ticks; zero → 39 | NAME; value UNKNOWN (real network value not captured) |
| 9 | transaction_time (15) | TRANSACTION_TIME ×250 ms (3.75 s); zero → 40 (10 s) | OK |
| 10 | eval_current (1) | stored | UNKNOWN |
| 11 | eval_others (5) | stored | UNKNOWN |
| 12 | 0 | not read | OK |
| 13 bits 7–4 | deep_sleep_inhibit (6) | SKIP_TRANS counter | UNKNOWN |
| main.c 56–64 comment saying the Palm stores these as roaming parameters | — | contradicted by the Palm VII's use (08 §8) | **WRONG** comment |

## 4. ACK / NACK / ATD (`mobitex_tx_response_now` 1769, now queued)

| byte | osmocom | Palm | status |
|---|---|---|---|
| hdr CFlags | 0 | 0 | OK |
| 0–2 | MAN from the received frame (= Palm's own MAN) | must be own or group MAN | OK |
| 3 | id (2 / 3 / 9), bit 5 = 0, RE = 0 | id only | OK |
| 4 | seq (ACK/NACK = MRM's seq; ATD 0) \| bl 1<<4 | ACK/NACK/REB: seq must be the Palm's own MRM seq or 0xF (06 §4). ATD: nothing read | OK |
| 5 | 1 | — | OK |
| 6–17 | 0 | NACK: nothing; REB would read bytes 6–9 bitmap | OK |
| ATD id | 0x09 (since 2553b47f8) | 9 = grant; 8 dropped | OK |

## 5. What the Palm sends, as osmocom parses it

| frame | Palm layout (06) | osmocom | status |
|---|---|---|---|
| ABD (6) | 0–2 own MAN, 3 = 0x06, **4 = requested blocks (≤ 32)**, 5 = 1, **6 = attempt counter**, 7–17 = 0 | parsed as seq = byte4 & 0xF, bytes_last = byte4 >> 4; byte 6 ignored | **NAME/MISSING**: log `blocks = byte4`, `try = byte6` (both bursts: 14 blocks) |
| MRM (1) | 3 = 0x80 \| (bl & 0x10)<<1 \| 1; 4 = (bl & 0xF)<<4 \| seq (1–14, status 0xF); 5 = n | bytes_last bit 4 from bit 5 ✓; RE ignored (harmless); seq ✓ | OK |
| MPAK in MRM | starts at block 0 byte 6: 0–2 sender (own MAN), 3–5 addressee, 6 flags, 7 type, **8… payload continues into block 1** | header bytes 6–13 ✓; **payload readers start at block 1** (`mobitex_assemble_message` 663, INFO 526, flexlist/arealist 549, svp 994) and drop block-0 bytes 14–17 | **WRONG** |
| raw IP uplink | addressee = gateway MAN **0x018AA0**, byte 6 = 0, **7 = 0x04 (class 0 HPDATA)**, 8–10 = 0 (time), **11 = 5 (HPID)**, **12–13 = 08 00** (IPv4 ethertype), **14… IP datagram**; length = IP + 14 | HPDATA: time ✓, HPID = blk0[17] ✓; data from blk1 → includes `08 00` and is treated as a C string (truncated at the first 0) | **WRONG** |
| CUDP uplink, when the IP destination starts with 10. | MAN = low 24 bits of 10.x.y.z | not decoded specially | MISSING (low) |
| BORN (0xC6), ROAM (0xCC), ESN INFO (0xD7) | MPAK 8–11 = **4-byte coded ESN** (top 14 bits plain; low 18 = two 9-bit halves rotated left by ((esn>>24)&3)+3 and ((esn>>18)&3)+4, XOR 0x2AAAA); len 12 | ESN = 3 bytes from blk0[14..16], not decoded | **WRONG**: 4 bytes blk0[14..17] + decode. Check: this unit 0x0B09C861 → 0x0B0892E6 on air; the VIIx emulator's `0b1eae5e` decodes to its MSN 0x0B1C21D1 |
| ACTIVE (0xC7) | always 12 octets, 9–12 the 4-byte coded ESN (Palm VII and VIIx; MIS 8:45); no mode byte (an earlier version of this table said len 9 with the mode; 08 §11.11a) | decoded as the ESN; MODE (0xD8) is the only mode source | OK (fixed) |
| INACTIVE (0xC8) | len 8, no payload | no payload | OK |
| MODE (0xD8) | MPAK 8 = mode (0 normal / 1 battery-saving) | blk0[14] | OK |
| INFO (0xD3) | len 0x2C: MPAK 8 = 0, … +0x23 = 4, +0x24 = 2, +0x25 = 2, +0x26 = 0x14, +0x27 = 4, +0x28 = the Palm's priority, +0x2B = 4 | hex from block 1 | **WRONG** offset (start at blk0[14]) |
| 0xDF (extended form, when SVP byte 17 / FRI byte 0x11 ≠ 0) | byte 7 = 0xDF, **byte 6 = (SKIPNUM index << 5, or 0xE0 in normal mode) \| real type** | decoded as type 31 "LOW POWER" | **WRONG**: if type 31, take the type from byte 6 & 0x1F, level from byte 6 >> 5 |
| ACK to a downlink MRM | 0–2 own MAN, 3 = 2, 4 = received seq, 6–17 = 0; or the short ACK when SVP byte 17 / FRI byte 0x11 ≠ 0 | logged only | done (link.c): matched by MAN and seq, repetitions, NACK |
| REB (4) to a downlink MRM | 4 = that MRM's seq, 6–9 = missing-block mask | logged only | done (link.c): RES with those blocks (07 §7) |
| AKT reply | ACK seq 0 | osmocom never sends AKT | done (link.c): AKT substitution after failures |

## 6. Downlink MRM builders (`mobitex_tx_dteserv_mpak` 1825 + LIVE/GROUPLIST, `mobitex_tx_logingra` 1667, `mobitex_tx_frame` 2097)

| field | osmocom | Palm (07 §3, §6; 06 §5) | status |
|---|---|---|---|
| 0–2 | mobile MAN | own/group MAN | OK |
| 3 bit 7 RE | 0 | set → the Palm ACKs (with the seq) or sends REB; clear → it delivers without an answer | **WRONG** (set 0x80, then expect the ACK) |
| 4 seq | DTESERV/LOGINGRA 0; `tx_frame` cycles **0..15** (2142) | 1..14 new; 0 resets the duplicate check; 0xF = unnumbered; same seq as the last one = duplicate (dropped) | **WRONG** in tx_frame: cycle 1..14 |
| bytes-last / blocks | DTESERV: no payload → bl = 1 (1849); payload → bl = payload % 18 with payload in **separate blocks**; tx_frame likewise | n = ceil((6 + 8 + payload)/18), bl = (6 + 8 + payload) − 18(n − 1); data is **one stream**: MPAK at blk0[6..13], payload from **blk0[14]** on | **WRONG**: e.g. LIVE needs bl = 14 (bl = 1 gives length −5); GROUPLIST count lands in blk1[0] where the Palm reads blk0[14] (it sees 0 groups) |
| MPAK sender | `tx_base_man` (default 1) | DTESERV accepted only from **MAN 1** | OK while --base-man = 1 (document/enforce) |
| MPAK byte 7 | class 3 \| type | 0xC0 \| type | OK |
| MPAK byte 11 | `hpid` = 0 written at blk0[17] by `build_mpak_header`, which also zeroes blk0[14..16] | for DTESERV these are payload bytes 8–11 | WRONG with the stream layout (only HPDATA uses 11 as HPID) |
| `mobitex_msg_send` (2215, the 'd' key) | MRM to MAN 0 from MAN 0, class DTESERV type 0; `tx_frame` writes the TX buffer at once (2258) and the msg stays in `msg_list` | the Palm drops MAN 0 (no broadcast) and DTESERV not from MAN 1. In base mode `msg_list` never empties → **SVP/FRI stop for good** (2019) | **WRONG** |
| `tx_frame` (2097) | writes the TX buffer directly | — | **WRONG** (same cut-off bug as fixed for responses) |
| `tx_mrm_repeat` (154) | "send twice (seq, seq+1)" — unused | a second copy with another seq would be delivered twice | remove |
| BORN → LIVE + GROUPLIST (≈767) | LIVE: clears the "dead" state; GROUPLIST: count ≤ 15 at MPAK 8, MANs at 9 + 3i, marks the Palm as born (stops BORN on contact) | flow OK; payload placement WRONG (above) |

## 7. Mobile-mode builders (osmocom as a terminal; not used with the Palm)

| frame | osmocom | Palm practice | status |
|---|---|---|---|
| ABD/ABL (1032) | MAN = message destination, byte 4 = 0, byte 6 = 0 | MAN = **own** MAN, byte 4 = requested blocks, byte 6 = attempt | WRONG (low priority) |

## 8. main.c defaults vs Palm / real network

| option | default | Palm default / real | status |
|---|---|---|---|
| --max-access | 1 | real FRI 1; Palm default 1 | OK |
| --max-rep | 3 | real SVP1 3 | OK |
| --slot-length | 17 | real 0x11; Palm default 17 | OK |
| --rand-slots / --free-slots | 5 / 5 | real 5 / 5; Palm 5 / 5 | OK |
| --good-base / --bad-base / --better-base | 9 / 9 / 5 | real 9 / 9 / 5; Palm zero-defaults GOOD 5, BAD 1 | OK |
| --scan-time | 5 | real 5; Palm zero-default 12 | OK |
| --rssi-period | 5 | real 5 | OK |
| SVP1 byte 10 TIME_TO_NEXT | 9 (fixed) | real 9 | OK |
| --cycle-time / --time-to-next / --transaction-time | 1 / 5 / 15 | bytes 7 / 8 / 9 = stored / the cycle / TRANSACTION_TIME (zero-defaults 39 for byte 8, 40 for byte 9) | names wrong; values UNKNOWN |
| --base-id / --area-id | 0 / 0 | Palm locked onto 1 / 1 on air | UNKNOWN for 0; use 1 / 1 |
| --base-man | 1 | must be 1 for DTESERV | OK |
| --deviation | 2000 Hz | Palm uplink measured ±2.5 kHz; its RX accepted 2000 | OK |
| SVP rotation | 1, 6, 3, 2/1 | SVP3 needed in battery mode | OK (SVP2: see §3) |

## 9. Not settled
- On-air form of the short ACK built by the Palm's radio (06 §1). Until it is known, FRI byte 0x11 and SVP1 byte 17 must stay 0, although the real network sends FRI byte 0x11 = 1.
- CFlags bits 2–3; header base/area 0; the effect of SVP2 command 1 on the own channel; the SVP6 field values of the real network.
- How long a channel stays on the invalid list after a transmit refused for a low transmitter battery.

## Required changes (priority order)

Status: items 1–11 are all **done**. 1–2 and 4: `mobitex_mrm_stream()`, `mobitex_mpak_build()`, `rx_stream`/`PL()`; RE, seq and ACK handling in `link.c`. 3: base mode queues through `link_mpak_queue()`, MAN 0 refused. 5: `mobitex_esn_decode()`, ACTIVE by length. 6: superseded, the base always sends SVP2 with its own channel pair, as a BlackBerry takes its uplink channel from the base. 7: decoded as LOWPOWER, type from byte 6. 8, 11: logged and built as the Palm does. 9: `tx_rand_slots`. 10: comments fixed, `tx_mrm_repeat` removed; the SVP6 option names (`--cycle-time` …) are kept, their help gives the byte and the Palm's use.

1. **Downlink MRM layout** (`mobitex_tx_dteserv_mpak` 1825–1910, `mobitex_tx_logingra` 1667, `mobitex_tx_frame` 2097–2200): build the frame data as one stream = 6 link-control bytes + 8 MPAK bytes + payload. Split it into 18-byte blocks; n = ceil(len/18), bl = len − 18(n−1). Put the payload at blk0[14] onward; write the HPID at MPAK byte 11 only for HPDATA. Example: LIVE → n = 1, bl = 14; GROUPLIST {1, 00 00 07} → len 18, n = 1, bl = 18.
2. **RE bit and seq for downlink MRMs**: set byte 3 bit 7 (`block20[3] |= 0x80`) in those builders; seq 1..14 cycling (2142: `seq = seq % 14 + 1`), never 0 or 15 for new data; keep the frame until the Palm's ACK (frame 2, same seq) arrives; resend on NACK or after the timeout; answer REB with RES.
3. **`mobitex_msg_send` / `msg_list` in base mode** (2215–2258, 2019): do not write the TX buffer at once (queue it like responses); remove the message once sent or ACKed, so SVP/FRI keep running; require a real MAN, not 0.
4. **MRM payload readers** (`mobitex_assemble_message` 654–676, INFO 522, flexlist/arealist 549, SVP RX 994): read the stream from blk0[6], skip the 8 MPAK bytes, and stop at 18n − 24 + bl. Output binary as hex (HPDATA = `00 00 00 | 05 | 08 00 | IP…`).
5. **ESN** (`mobitex_decode_dteserv_born/active/roam/esninfo` 290–455): 4 bytes blk0[14..17], decode with the inverse of the coding in §5: y = x ^ 0x2AAAA (low 18 bits); hi = rotr9(y>>9, ((x>>24)&3)+3); lo = rotr9(y & 0x1FF, ((x>>18)&3)+4); esn = (x & 0xFFFC0000) \| hi<<9 \| lo. Show the MSN as (esn>>24) / ((esn>>18)&0x3F … as Diagnostics). ACTIVE: by length, mode byte (len 9) or ESN (len 12).
6. **SVP2 only when configured**: main.c 494 — do not default DOFREQ to the TX channel, or keep `tx_dofreq` only for SVP3's list and gate SVP2 on an explicit option.
7. **0xDF extended DTESERV**: in the decoder, type 31 with class 3 → real type = MPAK byte 6 & 0x1F, level = byte 6 >> 5; don't call it LOW POWER.
8. **ABD logging**: name byte 4 "requested blocks" and byte 6 "attempt"; call link-control bytes 0–2 "sender MAN" on uplink frames.
9. **Free-cycle window**: `tx_silence_timer = tx_rand_slots × slot` (2035) — the Palm counts FRI byte 6.
10. **Names/comments**: SVP RX layout comment (857–875) → the real byte order of §3; SVP6 names (main.c 56–64, mobitex.c 1476–1482) → byte 7 stored, byte 8 cycle/TIME_TO_NEXT, byte 9 TRANSACTION_TIME, 10/11/13 unnamed; remove `tx_mrm_repeat`.
11. **Mobile-mode ABD** (1071–1075): own MAN in bytes 0–2, byte 4 = blocks, byte 6 = attempt.
