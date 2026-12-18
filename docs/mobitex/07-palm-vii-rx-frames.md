# Palm VII: how downlink frames are received and answered

What the Palm VII (and, where marked, the Palm VIIx) does with each downlink frame, and what it sends back.
"Uncertain" marks interpretation that is not settled. Uplink/downlink frame byte numbers are **block bytes**
(first data block of the frame, after descrambling/FEC).

## 1. Which downlink frames the Palm takes

General:
- A frame of up to 32 blocks is received. Each block that arrives bad is marked in a bad-block bitmap (§7.1).
- **A frame whose primary block (block 0) is bad is dropped.**
- A **header-only frame** updates the base/area, the signal reading and the CFlags. **CFlags bit 0** withdraws the free cycle: no uplink slot until the next FRI.
- Frame id = byte 3 & 0x1F; MAN = bytes 0–2; **seq = byte 4 & 0x0F**. Frame id 0 or > 0x15 → dropped.
- While the Palm is still scanning for a channel (not operating on one), every frame counts only as a header.

On an operating channel, by frame id:

| frame id | filter | what the Palm reads |
|---|---|---|
| 1 MRM | own/group MAN | the whole frame; byte 3 bit 7 "RE" |
| 2 ACK | own/group MAN | seq |
| 3 NACK | own/group MAN | seq |
| 4 REB | own/group MAN | seq; **bytes 6–9 = bad-block bitmap** |
| 5 RES | own/group MAN | seq; the blocks |
| 9 (access grant) | own/group MAN | nothing beyond the MAN |
| 0xC BKD | own/group MAN | bytes 6–7 (flags word), 8–9, 0xA–0xB, 0xC |
| 0xE FRI | priority/mask | FRI parameters (below) |
| 0xF SVP | priority/mask | the whole frame (§5) |
| 0x10 TST/Silence | priority/mask | free cycle withdrawn, no uplink slot until the next FRI |
| 0x11 AKT | own/group MAN | nothing beyond the MAN |
| **0, 6, 7, 8, 0xA, 0xB, 0xD, 0x12–0x15** | — | **dropped** |

Filters:
- **Own/group MAN:** MAN == own MAN, or equal to one of the group MANs from GROUPLIST. **No broadcast**: MAN 0 is accepted only if it is in the group list. A frame that does not match counts only as a header, i.e. it is ignored as data.
- **Priority/mask (FRI/SVP/TST):** priority = byte 4 bits 7–5 must be ≤ the Palm's own priority. Mask = byte 4 bits 4–0: 0 → exact own/group MAN check; n ≠ 0 → compare (own MAN & (0xFFFFFF >> n)) with (frame MAN & (0xFFFFFF >> n)); n ≥ 24 matches everyone. Real FRI/SVP byte 4 = 0x18 → priority 0, mask 24 = all mobiles.
- While an uplink transmission is pending, the arrival of certain frames ends the wait for a slot (uncertain: "expected response arrived, stop TX/retry").

### FRI
- **Byte 3 bit 5 = 0 → FRI treated as header only (no parameters, no slot)**. Byte 3 bits 7–5 and byte 4 bits 7–5 (priority) are kept for the transmit checks (06 §2).
- Priority/mask filter as above.
- byte 6 = **number of slots the random slot is drawn from**; byte 7 is stored; **byte 8 = MAX_ACCESS**; byte 9 = slot length; byte 0x11 = the extended-protocol flag (06 §5).
- Each FRI re-opens the free cycle and restarts the slot count. Slot time = byte 9 × 4 ms; the first slot starts (slot time − 13 ms) after the FRI.
- If a transmission is waiting: random slot = pseudo-random value mod byte 6. **Slot 0 → transmit at once**; otherwise the Palm transmits when the slot count reaches its slot, unless the free cycle was withdrawn meanwhile (CFlags bit 0 or TST). Slots beyond byte 6 are not counted.
- Defaults before any FRI: byte 6 = 5, byte 7 = 5, byte 8 = 1, byte 9 = 0x11 (17 → 68 ms).

## 2. Contact, sweeps and headers
| frame | path |
|---|---|
| frame for the Palm (§1) | signal reading updated; if it is an FRI, the Palm is waiting for contact (after net-up or a channel change) and no MRM attempt is pending → **contact**: BORN, ROAM, MODE or ACTIVE as needed (06 §5, 08 §11.11a); else the frame goes to §3 |
| SVP | signal reading updated; roaming and sweep processing (§5) |
| header only | signal reading updated; roaming and scan logic |

## 3. Reaction per frame id

- **1 MRM:** the bad-block bitmap of the frame is read; a block repair in progress ends (§7.4).
  - byte 3 bit 7 (**RE, response required**) set:
    - all blocks good: duplicate check (§3.1) new → **send ACK** (frame 2, seq = received seq, at once) and deliver the packet (§6). Duplicate → ACK again, packet dropped.
    - some blocks bad and seq new: keep the packet, remember the seq as the repair seq, **send REB** (frame 4, seq, at once) asking for the bad blocks. Duplicate → ACK + drop.
  - RE clear: deliver if all good and seq new, else drop; no ACK.
- **5 RES:** only during a repair and with seq == the repair seq: if good → ACK, merge the repeated blocks, deliver the completed MRM; else drop. Outside a repair → ACK + drop.
- **2 ACK / 3 NACK / 4 REB:** only while an own MRM is outstanding and the seq passes the duplicate check (must equal the MRM's seq):
  - 2 ACK → attempts cleared, the message counts as sent, the pending packet is released.
  - 3 NACK → the whole MRM is sent again (frame 1, at once).
  - 4 REB → **send RES** (frame 5) with the requested blocks (at once).
- **9 access grant:** with a pending message → send the MRM (frame 1, at once). Fields of frame 9 beyond the MAN are not read.
- **12 BKD:** byte 0xC = timeout; flags word (bytes 6–7): bit 3 → uplink channel = bytes 8–9, downlink = uplink + 3120 (0xC30); bit 4 → downlink = bytes 0xA–0xB, uplink = downlink − 3120. The Palm tunes to the downlink and starts a timer of byte 0xC × 1 s [inf: 10 ms ticks], after which it returns to the normal channel. (Uncertain: "go to this access channel".)
- **14 FRI:** with a message pending, the FRI is counted. Give up when the MRM or ABD attempts exceed MAX_REP (SVP1 byte 11), or the MPAK type is 0xC8, or the net is down. If the message needs more blocks than MAX_ACCESS (FRI byte 8): backoff on the ABD attempts and, when the FRI count exceeds the backoff, **send ABD** (frame 6, block count, random slot); else backoff on the MRM attempts and **send MRM** (frame 1, random slot).
- **17 AKT:** **answer with ACK** (frame 2, seq 0, at once). AKT is the activity check (BH Table 1 "Activity check"; MIS `<AKT> SUBSTITUTION`: the base tests a mobile that failed before sending it more).
- 0, 6–8, 10, 11, 13, 15, 16: nothing (15/16 never reach here: SVP goes to §5, TST only withdraws the free cycle).
- When the BKD timer expires: back to the normal channel, attempt counters cleared, a held repair packet freed.

The first send of a new application packet: blocks = ceil((len + 6)/18); more than MAX_ACCESS → ABD (frame 6) in the next slot, else an MRM in the next slot (06 §3).

### 3.1 Duplicate detection
Inputs: frame id, seq, MAN (rules also in 06 §4).
- seq **0xF** → always OK (unnumbered).
- id 5 (RES): OK only if seq == the repair seq (the MRM under repair).
- id 2–4 (ACK/NACK/REB): OK only if seq == the seq of the Palm's own last MRM.
- otherwise (MRM): MAN == own: seq 0 → OK and resets the last seq; seq == last seq → **duplicate**; else OK and stored as the last seq. Group MAN i: the same with the last seq of group i.

## 4. What the Palm transmits (details in 06 §1)
Block bytes 0–2 = **own MAN** (always the sender, also on ACK), byte 3 = frame id, byte 4 = seq & 0xF, byte 5 = 1 (blocks):
- MRM (1): seq = **0xF for DTESERV status MPAKs** (MPAK type byte 0xCC ROAM, 0xC7 ACTIVE, 0xC8 INACTIVE, 0xC6 BORN, 0xD8 MODE, 0xDF LOWPOWER in some sub-cases); otherwise the own counter cycling **1..14** (kept on retries). byte 3 = 0x81 | (bytes-in-last-block high bit) → **RE always set**, byte 4 |= bytes-in-last-block << 4, byte 5 = blocks.
- ABD (6): byte 4 = **requested block count (≤ 32, else no ABD)**, byte 6 = retry count. Seen on air: `00002B 06 0E 01 00` → 14 blocks, first try.
- REB (4): bytes 6–9 = bad-block bitmap. RES (5): seq = own MRM seq, byte 5 = number of blocks, the blocks of the REB bitmap.
- ACK (2): the short form built by the radio when SVP byte 17 or FRI byte 0x11 is set; otherwise a normal frame. (Uncertain: the short form = an ACK right after the received frame, without waiting for an FRI slot.)
- TX power: if SVP byte 7 ≠ 0 and the signal is > 10 dBµV, a power-reduction step min(5, ...) is used (06 §2).

## 5. SVP processing, SVP type = block byte 6
| type | when | effect |
|---|---|---|
| 1 / 3 | 1 ignored in battery mode, 3 ignored in normal mode | **11 bytes, block bytes 7–17, stored** (byte 10 kept in battery mode). Zero defaults: byte 9 → 5, byte 13 → 0xC, byte 14 → 1, byte 15 → 5. If the frame has > 1 block and **no block is bad**: **channel list** from block 2: count = byte 0x12 (≤ 0x1F), entries 4 bytes from byte 0x16, channel = (b0 << 8) \| b1 (entry 0 = current channel) |
| 2 / 4 | only if activated (MAN ≥ 0x30); 2 ignored in battery mode, 4 in normal mode | command byte 7, channel = bytes 0xA–0xB: 1 → go to that channel (an order) and start the sync timer; 3 → back to the normal channel; 4 → store the channel (MobyMon: "Access channel opened"); 5 → clear it ("Access channel closed") |
| 5 | — | MAN list; own or group MAN found → stay awake and send ACTIVE. Details in §8 (no ranges; byte 7 = list-block count or single-MAN form; SVP5 = re-activation poll) |
| 6 | battery mode only | byte 7, 0xA, 0xB stored; byte 8 = TIME_TO_NEXT (default 0x27 if 0); byte 9 = TRANSACTION_TIME; byte 0xD high nibble → SKIP_TRANS counter; traffic list (§8.4, 08 §11.6) |

SVP1/3 bytes 7–17, names after MobyMon (catalog/03 C11) and their use by the Palm:
| byte | MobyMon | use |
|---|---|---|
| 7 | TXPOW | TX power reduction |
| 8 | RSSI_PROC | scan mode test (== 1) |
| 9 | RSSI_PERIOD ×20 ms | default 5 |
| 10 | TIME_TO_NEXT | the same value as SVP6 byte 8 |
| 11 | **MAX_REP** | MRM/ABD attempt limit (§3, FRI) |
| 12 | BASEST | |
| 13 | SCAN_TIME ×100 ms | default 0xC |
| 14 | BAD_BASE | default 1 |
| 15 | GOOD_BASE | default 5; the initial scan accepts a channel with dBµV ≥ this |
| 16 | BETTER_BASE | |
| 17 | — | ≠ 0: short ACKs and 0xDF-form MPAKs (06 §5) |

## 6. Received MPAKs: what reaches an application
MPAK (start of the MRM data): bytes 0–2 **sender MAN**, 3–5 **addressee MAN**, 6 flags (bits 7–5 traffic state, bit 1), 7 **type** (bits 7–6 class).
- Class bits (byte 7 & 0xC0) must be **0x00 or 0xC0**; 0x40/0x80 dropped.
- Byte 6 traffic state ≥ 2 (returned/undeliverable packets) is accepted only if the sender is the own MAN; the application gets an error for each such state. One of them drops the packet, the others still deliver it.
- **Class 0 (data)**: addressee must be the own MAN or a group MAN. A deactivation packet is tested first (HPDATA, HPID 0x7F, type 4, the device identity DES-encrypted with the activation key at packet byte 0x25; tested on the emulated VIIx, `activation-test-states.md` §6). Then:
  - **type byte 7 == 4 (HPDATA)**: from the gateway MAN **0x018AA0** (stored in the Palm's identity record) → the first **14 bytes are stripped** and the rest is delivered to the IP stack as is; from any other sender → converted from a CUDP MPAK to IP and delivered.
  - other class-0 types → dropped; with a raw Mobitex socket open, everything goes to that socket.
- **Class 3 = DTESERV (0xC0)**: **sender must be MAN 1**, addressee own/group MAN. Type byte 7:

  | byte 7 | osmocom name | Palm reaction |
  |---|---|---|
  | 0xC9 | DIE | if data was received less than about 43 min ago [inf: 259200 ticks of 10 ms] → reply BORN (0xC6); else the Palm is marked dead, **deactivates** (back to a temporary MAN) and reports an error to the application. In both cases it is then marked as not born (BORN at the next contact) |
  | 0xCA | LIVE | clears the "dead" state |
  | 0xCB | ROAMING ORDER | reply ROAM (0xCC) |
  | 0xCF | GROUPLIST | byte 8 = count (≤ 15), MANs at 9 + 3·i → the group list; marks the Palm as born (no more BORN at contact) |
  | 0xD2 | INFOREQ | reply INFO (0xD3) |
  | 0xD5 | AREALIST | bytes 8–11 and 12–15 = allowed-area bitmaps; byte 0x10 ≠ 0 → all allowed; current area not allowed → leave the base |
  | 0xD6 | ESN REQUEST | reply ESN INFO (0xD7) |
  | 0xD0 | FLEXREQ | reply FLEXLIST (0xD1), only with a raw socket open |

  Types 0xC9, 0xCA, 0xCF, 0xD4, 0xD5 are also passed to a raw socket. (Uncertain: the names come from osmocom's table, not from the Palm.)

### A downlink data MRM the Palm will deliver to an app
1. Frame: header CFlags 0, base/area of the current base; first block bytes 0–2 = **the Palm's MAN** (its temporary GMAN 0x20–0x2F before activation), byte 3 = 0x01 (MRM) with bit 7 set to get an ACK, byte 4 = seq 1..14 (not equal to the last one; 0 resets, 0xF unnumbered) | bytes-in-last-block << 4, byte 5 = block count; all blocks CRC-good (else the Palm sends REB).
2. MPAK in the MRM data: sender MAN (gateway 0x018AA0 for raw IP), addressee = the Palm's MAN, byte 6 traffic state 0, byte 7 = 0x04 (HPDATA).
3. With sender 0x018AA0: 14-byte header, then an IP datagram. (Uncertain: exact content of the 14 bytes — MPAK 8 bytes + HPDATA header; compare with the uplink raw IP layout, 09 §5.)
4. The Palm answers with ACK (frame 2, its own MAN, the same seq).

## 7. Selective block retransmission (REB/RES)

Sections 1–6 and this one describe the Palm VII. The Palm VIIx follows the same logic; the differences are listed in 7.6.

### 7.1 Block bitmap: bit order
- The Palm keeps a 32-bit bad-block bitmap per received frame. **Bit 31 = block 0 (the primary block, with link control), bit 30 = block 1, … bit 31−i = block i**, so at most 32 blocks.
- **A frame whose primary block is bad is dropped.** A held MRM therefore never has bit 31 set. Its REB has bit 31 = 0, and the requested blocks are counted from bit 30.
- TX uses the same order: the blocks are sent MSB first by the mask.
- On air (REB bytes 6–9, big-endian long): **block i = byte 6 + i/8, bit 7 − (i mod 8)**. Block 1 = byte 6 bit 6 (0x40), block 8
  = byte 7 bit 7 (0x80). This fits the MIS REPMAP text "code 0F = 15th bit = block 15", with the bits counted from the MSB [inf].
- osmocom's `rx_bad_blocks` (dsp.c, `1u << block`) is LSB-first, so on-air bitmap = `link_reb_bitmap(rx_bad_blocks)` (link.c).

### 7.2 REB (frame id 4), one block
Palm → base:
| byte | value |
|---|---|
| 0–2 | Palm's own MAN |
| 3 | 0x04 (RE not set) |
| 4 | seq of the MRM being repaired (= received byte 4 & 0xF), bytes_last nibble 0 |
| 5 | 1 |
| 6–9 | bitmap of the held MRM, bit 31 always 0 |
| 10–17 | 0 |

Sent with **no slot wait**, so it goes out right after the MRM, like an ACK. It goes out once for each MRM reception that has bad blocks (see 7.4).

Base → Palm (what the Palm accepts):
- bytes 0–2 = the Palm's MAN (or one of its group MANs); byte 3 & 0x1F = 4. Other bits of byte 3 and byte 5 are not read.
- byte 4 & 0xF = the seq of the Palm's last MRM, or 0xF (always accepted).
- bytes 6–9 = bitmap.
- The Palm acts only while an own MRM attempt is outstanding (at least one MRM, not only an ABD, was sent) and a
  pending packet exists.

### 7.3 RES (frame id 5): primary block, then only the requested blocks
Palm → base:
- The blocks are exactly the MRM's original blocks (block 0 = 6 link-control bytes + MPAK bytes 0..11, block i = the next 18-byte slices).
- The mask is the REB bitmap with bit 31 forced on, so the primary block always goes out and the base cannot request it.
  The result is the **primary block, then the requested blocks in ascending original index**, packed together with no gaps.

| byte (primary block) | value |
|---|---|
| 0–2 | own MAN |
| 3 | 0x05 (no RE bit, no bytes_last bit 4) |
| 4 | the seq of the Palm's current numbered MRM, **bytes_last nibble 0** |
| 5 | **1 + popcount(bitmap bits 30..0)**: counts the primary block |
| 6–17 | **Palm VII: 0. Palm VIIx: MPAK bytes 0–11 unchanged** |

- The Palm does not check the mask against its block count. A base bit for block ≥ n makes it send whatever follows the packet in
  its memory. **Request only blocks 1..n−1.**
- Status MPAKs (ROAM/ACTIVE/…) go out with seq 0xF, but they do not change the own MRM seq. A REB with seq 0xF is accepted,
  and the RES then carries the last numbered seq, not 0xF. The base should match such a RES by MAN [inf; not seen on air].
- **No slot wait**, so **the RES follows the REB at once**. There is no FRI or grant in between. Sending any frame other than
  ACK/NACK/REB restarts the Palm's FRI count, so after a RES the backoff for a full MRM retry starts again. RES does not count as
  an MRM attempt, so MAX_REP is not consumed. **Each accepted REB produces one RES**. There is no counter.

Base → Palm (what the Palm accepts):
- bytes 0–2 the Palm's MAN; byte 3 & 0x1F = 5 (RE not checked); byte 4 & 0xF = the seq of the MRM under repair (or 0xF).
  Byte 5 = 1 + k: the Palm itself does not read it, but its radio needs it as the frame length (bridge: dldecode.py takes nblocks
  from byte 5) [inf for the real radio]. bytes_last and bytes 6–17 of the primary block are **ignored**: the Palm takes
  byte 3/4 and the primary block from the **held** MRM. Send byte 4 = seq only, bytes 6–17 = 0.
- Then **exactly the blocks of the Palm's REB bitmap, ascending, each one unchanged from the original MRM** (18 bytes, including
  the original padding in the last block). The Palm places them by its own saved bitmap, not by RES byte 5. A missing,
  extra or reordered block is copied into the wrong place without any check, and the MRM is delivered corrupted.

**Scrambler/block coding position [inf, strong]:** the Palm hands its radio only the 18 data bytes of each block, with no block
index, and the repair bitmap never reaches the radio. The radio can only code a RES like any other frame, so a repeated block is
scrambled at **its position in the RES frame** (the primary block = 0, the first repeated block = 1, …), not at its original
index. osmocom's `mobitex_tx_mrm_frame` (scrambler reset per frame, running across blocks, `mobitex_tx_blocks()`) and the bridge
(`coding.block_decode(bits, index)` with the block's index in the frame, `coding.frame_bits` for uplink) already work this way.
So a RES is encoded as a normal k+1-block frame. Not confirmed on air.

### 7.4 Palm as receiver: MRM with bad blocks, REB, RES, merge
1. **MRM, RE set, bitmap ≠ 0:** duplicate check. If new (which stores the seq as the last seq): the Palm holds this MRM
   (including its bad blocks) and its bitmap, remembers the seq as the repair seq, and **sends REB** (7.2).
   If duplicate: ACK + drop. **RE clear with bad blocks: dropped silently, no REB.**
2. **Any MRM for the own or a group MAN during a repair** (before the RE test) ends the repair: the held packet
   is freed, and **the last seq of the own MAN and of all group MANs is cleared**. The new MRM is then handled normally. So a
   **whole-MRM resend with the same seq is accepted** and ACKed or REBed again. But any other MRM to that MAN or its groups
   between REB and RES throws the repair away.
3. **RES:**
   - repair open, seq == repair seq, all RES blocks good → **ACK** (frame 2, seq, at once), the repeated blocks are merged,
     the completed MRM is delivered, the repair ends.
   - repair open, seq OK, **RES has a bad block**: RES dropped. **No ACK, no new REB, no NACK.** The repair stays open with
     the same bitmap. Nothing from a partly good RES is kept. Only another RES (all requested blocks again) or a whole-MRM resend helps.
   - repair open and seq ≠ repair seq, or no repair open: **ACK (with the RES's seq) + drop**. A RES repeated after its
     ACK was lost is therefore ACKed again. This is harmless.
4. **Merge:** walking the held bitmap from bit 31 down, each set bit takes the next RES block (RES blocks from 1) into that
   position of the held MRM. There is no CRC check (the RES had to be all good), no check of RES byte 5, and no length check.
5. **Held packet freed** by: a good RES (delivered), the next MRM (2), the BKD access-channel timer (§3), and any
   channel, scan or net change. **There is no repair timer of its own.**
   After 5 the seq stays as the last seq, so a later whole-MRM resend with the same seq is **ACKed and dropped** as a duplicate,
   and a RES is ACKed and dropped. The base takes that ACK as delivery, but the message is lost [inf: rare, it needs a scan or
   roam during the repair].
6. There is no limit on repairs in the Palm. Every MRM reception with bad blocks gives a REB. The base must limit them (MIS:
   "MAXIMUM ATD/REB REPETITIONS", section 01).

### 7.5 Palm as sender: base REB → Palm RES
- Conditions: an own MRM attempt outstanding, REB seq == own MRM seq or 0xF, and a pending packet. Then the Palm sends RES (7.3)
  at once (no slot wait; transmit checks as in 06 §2).
- The Palm keeps its MRM pending until ACK (then the packet is released) or until its own retry logic gives up: whole MRM
  on later FRIs after the backoff (MAX_REP), its transmit timer, or a channel/scan/net change. The base must
  therefore ACK a good RES (or a good full resend) before the Palm's next backoff retry, or it receives the whole MRM again (same seq:
  the base's duplicate check must ACK and drop it).
- A NACK makes the Palm resend the whole MRM at once.

### 7.6 Palm VII vs VIIx
| | Palm VII | Palm VIIx |
|---|---|---|
| transmit checks for REB / RES / ACK (06 §2) | battery + temperature / battery + temperature / battery + temperature + power from the signal | battery / battery + power from the signal / battery + power from the signal |
| RES primary bytes 6–17 | zeroed | MPAK bytes 0–11 |

### 7.7 What the base needs (osmocom src/mobitex)
Done in `src/mobitex/link.c`, as listed here; its header comment describes the result.
MAXIMUM ATD/REB REPETITIONS (default 1) limits the RES repeats, MAX_REP BAS the whole MRMs.

Downlink (base MRM → Palm REB → base RES):
1. Keep each unACKed MRM as its coded blocks (stream of n·18 bytes) with its seq. Send downlink MRMs with RE set (byte 3 bit 7).
2. On a REB from the Palm (bytes 0–2 = its MAN, byte 4 = the MRM's seq): bitmap = big-endian bytes 6–9. Ignore bit 31. If the bitmap has
   bits for blocks ≥ n or none: send the whole MRM again. Otherwise send RES: primary block {MAN, 0x05, seq, 1+k, 0×12}, then
   original blocks i (ascending) for each set bit 31−i, coded as a normal k+1-block frame (scrambler from the RES primary
   block). Send it promptly as a downlink frame. Do not send any other MRM to that MAN or its groups until the repair ends.
3. Wait for the ACK (frame 2, same seq) like for an MRM. With no ACK within the response time: resend the **same** RES (the Palm keeps
   the repair open and expects all requested blocks again). After a limit (MAX REB repetitions; e.g. 2–3) send the whole
   MRM again: this starts a new repair or delivers it. Overall limit as now for MRMs.
4. A REB answering an MRM whose RE bit was clear never comes (the Palm drops such MRMs silently).

Uplink (Palm MRM with bad blocks → base REB → Palm RES), instead of the NACK osmocom sent before:
1. Keep the received blocks (good and bad), the bitmap, the MAN and the seq. The seq is **not** yet marked as received.
2. Send REB at once (like the ACK): {Palm MAN, 0x04, seq, 1, link_reb_bitmap(rx_bad_blocks) big-endian, 0×8}. Bit 31 (primary) can never be set
   here (a bad primary block loses the frame).
3. The Palm answers at once (no FRI) with RES: byte 5 = 1 + k, blocks in ascending order of the requested bits. RES byte 4 =
   the Palm's own MRM seq, which is the MRM's seq for numbered MRMs (for seq-0xF status MPAKs see 7.3). If all its blocks are good:
   copy them into the held MRM in bitmap order, take bytes_last and the primary block from the **original** MRM, deliver, and
   **ACK with the seq**. If the RES has bad blocks: merge the good ones (the base may, the Palm resends all requested blocks
   anyway) and send REB again for the rest, or NACK (→ whole MRM). The Palm answers every REB, so limit this.
4. If the Palm's whole MRM arrives again (its FRI retry) while the repair is open, replace the held one: it is a new reception.
5. Bridge/emulator test note: `dldecode.py` reports the bad blocks of a frame, the bridge forwards the frame and marks them
   with `!` on the `mbx` command, and the emulator shim delivers them as bad blocks; so the emulated Palm sends a REB. Bad blocks are
   injected with `DL_BAD` / `UL_BAD` or a `loss.fifo` rule `dl|ul bad blocks=…` (tools/mobitex/README.md). Both halves have
   run this way.

## 8. SVP5 (re-activation poll)

Docs: MASC Guide §7.2 (docs-txt/MASC_Guide.txt L10527–10771), MIS open (mis_open.txt L7920–8000, L8233–8250, L10480–10495) and
System Presentation (mobitex_syspres.txt L1189–1199). Nothing else found describes the SVP5 octets:
- MobyMon knows only SVP types 1 and 2.
- MASC_Driver and MobiOne have no SVP strings.
- docs/mobitex-index, docs/mirrors and docs/radio have no hit for SVP5/ADDRESSED/SVP6NUM.
- Two web searches found nothing.

The Palm VII and VIIx handle SVP5 and SVP6 the same way. Only the parts of the frame that the Palm reads are known. What the
standard defines beyond that is marked [inf].

### 8.1 What SVP5 is for: re-activation poll, not wake-for-traffic
- **SVP6 carries the battery-saving traffic list.** The MIS describes it as a "dedicated Sweep frame (<SVP6>) containing a traffic list"
  (L3312–3333), and MODE says "the radio modem is addressed in the TRAFFIC LIST when traffic is pending" (L17306). A hit in the SVP6 list
  makes the Palm stay awake (transaction timer, 08 §11.11b). **It sends nothing.**
- **An SVP5 hit makes the Palm send ACTIVE.** The hit starts the transaction timer, then the Palm builds an ACTIVE (0xC7). In extended
  form (FRI byte 0x11 / SVP3 byte 17 ≠ 0) that becomes 0xDF with subtype 7.
  - MIS Table 4.6 (L7933): "After a radio modem is addressed in a SVP5 frame" → **A** (immediate ACTIVE), in both battery-saving and express mode.
  - MASC §7.2.10 (L10758–10763): reply MPAK **LOWPOWER subtype ACTIVE** if the base supports the extended protocol, else MPAK ACTIVE.
  - MIS L7996–8000: answering the SVP5 cancels BIC_TIME.
- **Who is listed** [inf, assembled from the texts]:
  - The network deactivates a terminal "if the network repeatedly fails to reach the terminal with traffic". From then on its traffic goes to the
    mailbox or back to the sender "until it receives any packet from the terminal" (MASC L6334–6340).
  - "Portable radio modems in battery-saving mode that have been inactivated by the network because of a number of unsuccessful down-link packet
    transactions are automatically activated when radio contact is re-established" (syspres L1196–1199).
  - SVP5 is the means for this: the base lists the MANs it has inactivated, and each listed modem that hears its MAN answers ACTIVE, which
    re-activates it. The mailbox can then be delivered.
- **Parameters** (MIS L8233–8250 / L10480–10485; table values only, the meanings below are [inf]):

  | parameter | default | range | meaning [inf] |
  |---|---|---|---|
  | `<SVP5> Enable` | Yes | | |
  | `PERIOD` | 3 | 1–15, odd | send it every 3rd sweep period |
  | `TIMEOUT` | 240 min | 5–1440 | how long a MAN stays in the list |
  | `INACTIVATION THRESHOLD` | 5 | 1–99 | "number of unsuccessfully transmitted packets" before the MAN is network-inactivated and listed |
  | `REDUCTION PERIODICITY` | 40 min | 1–1440 | after this, the MAN is listed less often |

  The same tables also list a separate `INACTIVATION THRESHOLD 6 (1–99 MPAKs)` (L8271, L10495). Its relation to the SVP5 one is unknown.
- **Placement** (MASC L10733–10735):
  - "<SVP3> and <SVP5> periodicity must be an odd number. When needed <SVP4> and <SVP5> frames will be sent before the <SVP6> frame."
  - With SKIPNUM, a modem listens only to every SKIPNUMth SVP6 "and hence every SKIPNUMth <SVP3> and <SVP4> and <SVP5>" (L10545–10548).
  - So SVP5 goes in the wake window, directly before the SVP6.
  - After an early stand-by during an SVP5, the modem "must be back in reception mode in time to receive the following <SVP6>" (L10591, L10622).
- **Mobiles that sent INACTIVE themselves** [inf]: such a terminal returns with its own ACTIVE (power-on, buffer space; MASC L6343–6352).
  - The Palm sends INACTIVE (0xC8) only when the net goes down or after freeing all packets. Both are shutdown paths [inf], after which
    the radio is off and cannot hear an SVP5.
  - The SVP5 target is the network-inactivated modem that is still in coverage and listening.

### 8.2 Primary block (block 0, 18 bytes) as the Palm reads it
| byte | content |
|---|---|
| 0–2 | MAN; not read for SVP5. Send 000000 like the other SVPs [inf] |
| 3 | frame id: `& 0x1F` = 0x0F. Bits 7–5 are FFG/RE/bytes_last high bit; keep them 0 [inf] |
| 4 | **must pass the priority/mask filter** (§1) before any SVP is processed: bits 7–5 = priority ≤ the Palm's, bits 4–0 = mask length; ≥ 24 = all mobiles. **Use 0x18**, like real SVPs. osmocom's link-control encoder puts seq \| bytes_last << 4 here, so any bytes_last other than 1 breaks it (see 8.5) |
| 5 | number of blocks (1 + list blocks), used by the receiver. **Not read for SVP5**: the list length comes only from byte 7 |
| 6 | sweep type = **5** |
| 7 | **1 = single-MAN form**: only the MAN at bytes 0x12–0x14 is compared. **Otherwise = number of list blocks** scanned (blocks 1..n); 0 = no list |
| 8–0xD | not read in SVP5 [content per the standard unknown] |
| 0xE–0x11 | **ADDRESSED**: big-endian long, see 8.3 |

### 8.3 ADDRESSED (bytes 0xE–0x11)
- MASC L10596–10617: 31 flags f0–f30. "Flag fn is set if any of the MANs in the list satisfies MAN modulo 31 = n."
- Palm: `long & 0x7FFFFFFF & hash`; zero → the frame is ignored. The hash has bit `MAN mod 31` set for the own MAN and for each group
  MAN (from GROUPLIST).
- So **fn = bit n of the long**:

  | byte | bits |
  |---|---|
  | 0x11 | f0 (bit 0) … f7 |
  | 0x10 | f8–f15 |
  | 0x0F | f16–f23 |
  | 0x0E | bits 6..0 = f30..f24 |

  The bit for MAN m is byte `0x11 − (m mod 31)/8`, bit `(m mod 31) mod 8`.
- **Byte 0xE bit 7** is masked off in SVP5. In SVP6 it is **G7** (byte 0xE & 0x80 alone also passes the gate).
- **In SVP5 the gate always applies**, whatever REVISION INFO is. A base that leaves ADDRESSED 0 is never heard by a Palm. In SVP6 the gate
  (ADDRESSED or G7) applies only when SVP1/3 byte 17 or FRI byte 0x11 is set. Otherwise SVP6 scans its list ungated.
- MASC note: if none of G7 and the flags of the own and group MANs "except group 7" are set, the modem may sleep at once.

### 8.4 MAN list (blocks 1..n)
- **Layout.** Block i (i ≥ 1) is data bytes 0x12·i … 0x12·i+17: **6 MANs × 3 bytes, big-endian** (offset `0x12·i + 3·j`, j = 0..5).
- **No count, no end marker, no ranges.**
  - All 6 entries of every counted block are compared with the own MAN and each group MAN.
  - Nothing is coded as a range.
- **Bad blocks.** A list block received bad is skipped (bit 31−i of the bad-block bitmap, as in §7.1).
  - The same bitmap gates the SVP1/3 channel list (§5): it is read **only when every block is good**.
- **Sort order.** MASC §7.2.4 (L10583–10592): the MANs are sorted alternately descending and ascending. The modem may tell which by comparing the
  first and second MAN and may stop early. Older bases do not sort.
  - The Palm takes **any two different first MANs as "descending"**; "ascending" needs MAN[0] == MAN[1].
  - After each block without a hit, with "descending": stop if own MAN > the block's last entry.
  - With "ascending": stop if own MAN < the last entry.
  - Only the own MAN is used in this test, not the group MANs. A group MAN in a later block can therefore also be missed when the own MAN
    stops the scan.
  - Consequence: **an ascending list longer than one block can miss a MAN in block 2 or later.** The Palm handles descending lists correctly
    [that this is a defect in the Palm and not the standard's intent is inf].
- **Single form.** Byte 7 = 1: one MAN at bytes 0x12–0x14.
  - A base that puts 2–6 MANs into one block **and** sets byte 7 = 1 (if byte 7 were the block count) is heard only for the first MAN.
  - If byte 7 were a MAN count, the Palm would scan n blocks, past the frame for n > blocks.
  - **The standard's meaning of byte 7 (MAN count or block count) is unknown.** The Palm behaviour above is certain.
- **On a hit:**
  - stay awake SVP6 byte 9 × 250 ms, default 10 s (the transaction timer);
  - send ACTIVE.
- **Where processed.** SVP5 is processed in both modes while the Palm is on a current base, not during the initial channel scan.
- **SVP6 list.** Same layout. Block count = **byte 0xC**.
  - **Unlike SVP5, a bad SVP6 list block counts as a hit**, so the Palm stays awake rather than risk missing traffic. In the gated
    (extended) form, byte 7 = 1 also selects the single-MAN form, although SVP6 byte 7 is also stored as a parameter.
  - The sort-based early stop applies only in the gated form; ungated scans all blocks.
  - Other SVP6 fields: byte 8 = TIME_TO_NEXT (default 0x27 = PA07 example), byte 9 = TRANSACTION_TIME (default 40).
    Byte 0xD: low nibble = SVP6NUM, high nibble = SKIP_TRANS / DEEP SLEEP INHIBIT (08 §11.2). The order of PA07's CYCLE_TIME vs
    byte 7 is [inf] (08 §11.1).

### 8.5 What osmocom should send [inf, built to the Palm's reading]
1. Header as for the other SVPs (CFlags 0). Block 0:
   - MAN 000000, byte 3 = 0x0F;
   - **byte 4 = 0x18**, written directly, not through `mobitex_build_link_control` with bytes_last ≠ 1;
   - byte 5 = 1 + n, byte 6 = 5, bytes 8–0xD = 0, byte 17 = 0.

   The same trap was in osmocom's two-block SVP3 path. It set bytes_last = 6, so byte 4 = 0x68: priority 3 and mask 8, which compares
   the low 16 bits of MAN 000000 with the own MAN. The Palm probably dropped that SVP3 [inf from the filter in §1]. Fixed in osmocom (bytes_last 1).
2. ADDRESSED: OR in `1 << (MAN mod 31)` for every listed MAN, big-endian into bytes 0xE–0x11. Byte 0xE bit 7 = 0.
3. **One MAN:** byte 7 = 1, the MAN at bytes 0x12–0x14 (one list block, the rest 0). This is valid whichever meaning byte 7 has in the
   standard. **The simplest robust scheme is one MAN per SVP5, rotating over the listed MANs.**
4. **Several MANs:**
   - sort **descending**;
   - n = max(2, ceil(count/6)) list blocks, so that byte 7 ≠ 1; byte 7 = n;
   - pad the unused entries by **repeating the last (smallest) MAN**. A 000000 pad could match a group entry that holds 0: after the
     net goes down the Palm's group list keeps one entry, whose content is not known.
   - Never let the first two entries be equal.
5. Send it every PERIOD-th sweep (odd, default 3), directly before the SVP6, so that a sleeping modem hears it in its wake window. A Palm in normal mode
   processes it at any time.
   - **Window:** the SVP5 has to start after the modem wakes (TIME_TO_NEXT after the SVP6 it monitored) and end before the next SVP6.
   - With CYCLE_TIME 40 and TIME_TO_NEXT 39 (× 250 ms) that leaves about 250 ms, shared with SVP3/SVP4. A frame with 2 list blocks lasts about
     7 + 3 × 30 = 97 ms plus preamble.
   - The Palm's exact wake lead (sync timer versus receiver on) is not known.
   - With real SDR latency, put the SVP5 late in the window, just before the SVP6, and keep the TX scheduling relative to the base's own SVP6
     TX time.
6. Expect an ACTIVE MRM to MAN 1, seq 0xF:
   - REVISION INFO 0 (osmocom's default: FRI byte 0x11 and SVP1/SVP3 byte 17 are 0, `--revision-info`): MPAK type **0xC7**, length 12, octets 9–12 the coded ESN (no mode; 08 §11.11a);
   - extended: **0xDF** (MASC LOWPOWER), subtype 7.

   Clear the MAN from the list and treat it as active.

   osmocom sends the single-MAN form (3.) for one network-inactivated MAN at a time, round robin, before every
   `--svp5-period`-th SVP6 and for `--svp5-timeout`. The several-MAN form (4.) is not sent: the meaning of byte 7 in the standard
   is not settled (8.4).

### 8.6 Testing with the emulated Palm VIIx
- **Both modes process SVP5.** The emulator's radio shim (`EmSPISlaveMobitex`) delivers a frame only while the Palm's receiver runs. In express
  mode (normal mode) the receiver is on continuously, so an SVP5 can be sent at any time.
- **The bridge Palm is in battery-saving mode.** It sends MODE 01 and then receives FRI/SVP (bridge run 2026-12-15; with osmocom's
  TIME_TO_NEXT 5 it never actually stands by, 08 §11.3). For a sleeping Palm the SVP5 must fall in the wake window, i.e. just before the
  SVP6, which the base already schedules.
- **Reply:** the Palm builds the ACTIVE without any battery-mode condition. It builds nothing when it is not activated (own MAN < 0x30), when
  the net is not up [inf], or in two further conditions that are not known. The extended (0xDF) form is chosen as in 06 §5.
- **Preconditions:**
  - activated MAN, net up;
  - the Palm's hash (8.3) contains bit `MAN mod 31` for its own MAN. It is set during network start-up [uncertain when]; a GROUPLIST that
    contains the own MAN also sets it.
- **Test:** inject with `mbx` (header + block 0 + one list block) or send through osmocom and the bridge.
- **Pass:**
  - the uplink ACTIVE (0xC7, seq 0xF, to MAN 1);
  - the Palm stays awake for TRANSACTION_TIME (10 s) after it.
- **Negative tests:** ADDRESSED bit cleared → no reply; own MAN in block 2 of an ascending list → missed.
- **Not testable here:** a Palm that has sent INACTIVE. Its radio is off, so nothing is delivered, and per the standard it is not an SVP5 target.
