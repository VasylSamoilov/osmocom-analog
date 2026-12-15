# Palm VII — frames it transmits

What the Palm VII (and, where marked, the Palm VIIx) sends on the uplink: the block bytes of each frame, and when each frame is sent.
Byte numbers are **block bytes** (first data block of the frame, after descrambling and FEC).
"Uncertain" marks readings that are not settled.

## 1. Link control of every uplink frame

Block 0 holds the 6 link-control bytes, then the start of the MPAK (or type-specific bytes, or zeros).

| byte | value |
|---|---|
| 0–2 | **own MAN**, for every frame type: uplink frames carry the sender, not a destination |
| 3 | frame id (bits 4–0); for MRM also flags (see below) |
| 4 | seq (low nibble) by default; type-specific for MRM/RES/ABD |
| 5 | number of blocks in this frame, default 1 |
| 6–17 | MPAK bytes 0–11 for MRM; type-specific or 0 otherwise |

Per frame id:

- **1 MRM**
  - **seq** (byte 4 low nibble) = **0xF** for network-status messages: MPAK byte 7 ∈ {0xCC, 0xC7, 0xC8, 0xC6, 0xD8}, or 0xDF with subtype (MPAK byte 6 & 0x1F) ∈ {0x0C, 6, 7, 0x18}.
  - Otherwise seq is the Palm's own MRM counter, incremented before each new MRM and wrapping 14 → 1 (values 1..14). A retry keeps the same seq.
  - **blocks** n = ceil((len + 6) / 18), where len = MPAK length.
  - **bytes-in-last-block** bl = 18 − (18·n − (len + 6)).
  - **byte 3** = `0x80 | ((bl & 0x10) << 1) | 0x01`, i.e. RE ("requires response") + bl bit 4 + id 1.
  - **byte 4** = `(bl & 0x0F) << 4 | seq`.
  - **byte 5** = n.
  - Further blocks are the packet's following 18-byte slices.
- **2 ACK**
  - Byte 4 = seq of the received frame; bytes 6–17 = 0.
  - Sent for a received MRM (new or duplicate) and for AKT (id 17, seq 0).
  - **Short form:** when SVP1 byte 17 or FRI byte 0x11 is set, the ACK is not built as a normal frame. The Palm hands the MAN and the seq to its radio, which forms a short frame itself (about 14 ms). Uncertain: the exact on-air bytes of this form.
- **4 REB** (repeat request)
  - Sent when a received MRM with the RE bit has bad blocks; byte 4 = that MRM's seq.
  - Bytes 6–9 = the **bad-block bitmap**, big-endian, bit 31 − i = block i, bit 31
    (primary block) always 0 (07 §7.1–§7.2).
- **5 RES** (repeated blocks)
  - Answer to a base REB: byte 4 = own seq; byte 5 = **1 + the number of set bits** of the REB bitmap (bits 30..0: the
    primary block is counted); bytes 6–17 = 0 on the Palm VII (07 §7.3).
  - The blocks sent are the primary block, then the requested blocks in ascending order.
- **6 ABD** (access request, data)
  - More than 0x20 blocks needed → no ABD is sent (error).
  - **byte 4 = number of blocks requested**; byte 5 = 1; **byte 6 = attempt counter** (0 on a first try, +1 on each retry); bytes 7–17 = 0.
  - byte 3 = 0x06 (no RE bit).

### The on-air ABD `00 00 2B 06 0E 01 00 00 …` (osmo-test/bursts, 2026-12-15)

| bytes | value | meaning |
|---|---|---|
| 0–2 | `00 00 2B` | own (temporary) MAN 0x2B |
| 3 | `06` | flags 0, id 6 = ABD |
| 4 | `0E` | **14 blocks requested**: MPAK length + 6 ∈ 235..252, i.e. Activate's message is 229–246 bytes |
| 5 | `01` | one block in this frame |
| 6 | `00` / `01` | attempt counter: first try / second try (the CRC-valid burst 1199.613 has 01) |
| 7–17 | 0 | |

## 2. Transmit conditions

Before it keys, the Palm checks some of the following, depending on the frame (table below). A failed check means no transmission.

| check | condition |
|---|---|
| slot wait | wait for a free-cycle slot after an FRI: the **next** slot, or a pseudo-random slot among FRI byte 6 slots. No slot while the free cycle is withdrawn (header CFlags bit 0 or TST, 08 §2). No slot within 2 s → no send |
| signal | received signal at or above a threshold |
| transmitter battery | the transmitter battery must be above about 4.32 V (rested) or 4.00 V (after a transmission); otherwise the "transmitter battery" warning (08 §4) |
| FRI priority | FRI priority (byte 4 >> 5) ≤ the Palm's own priority, and FRI byte 3 bit 5 set |
| temperature | radio temperature within −5..+6 of a stored reference |

Transmit power:
- "Power from the signal" (table below): (dBµV − 15) / 5, capped at 4. Otherwise (dBµV − 10) / 5, capped at 5.
- When SVP1 TXPOW (byte 7) ≠ 0 and the signal is above 10 dBµV, a fixed power step min(TXPOW, 5) is used.

Which frame uses which checks:

| frame | slot | checks |
|---|---|---|
| first ABD / MRM straight after a message is queued | next slot | signal, battery, FRI priority, temperature |
| ABD / MRM retries on later FRIs | random slot | all; power from the signal |
| ACK; the MRM right after an access grant (id 9) on the first try | none, sent at once | battery, temperature; power from the signal |
| MRM after a grant on later tries, REB, RES | none, sent at once | battery, temperature |

## 3. When each frame is sent

- **New outgoing message:** n blocks.
  - If n > MAX_ACCESS (FRI byte 8): **ABD** (next slot).
  - Otherwise: **MRM** (next slot).
- **FRI received**, message pending:
  - Give up when the MRM or ABD attempts exceed MAX_REP (SVP1 byte 11), or when the message is INACTIVE (0xC8), or when the net is down.
  - Otherwise the backoff (08 §6) decides. When enough FRIs have passed: ABD retry or MRM retry, in a random slot.
- **Grant, id 9:** pending message → **MRM** at once.
- **MRM received:** duplicate check (§4); ACK; REB if blocks are missing.
- **REB received:** **RES** with the requested blocks, at once.
- **AKT received:** ACK seq 0.

## 4. Sequence numbers

The Palm keeps:

| value | role |
|---|---|
| own MRM seq | 1..14; 15 = status messages |
| last seq received from the own MAN | duplicate check |
| last seq received per group MAN | duplicate check, one per group |
| repair seq | seq of the MRM a REB was sent for |

Acceptance rules:

| received | accepted when |
|---|---|
| seq 15 | always (never deduplicated) |
| RES (5) | seq == the repair seq |
| ACK/NACK/REB (2..4) | seq == own MRM seq, i.e. the base must echo the MRM's seq |
| MRM to own MAN | seq 0 resets the last seq and is accepted; seq == last seq is a duplicate (ACKed, dropped); otherwise accepted and stored. Same for group MANs, each with its own last seq |

## 5. DTESERV MPAKs built by the Palm

- Only when activated (MAN above the temporary GMAN range) and the net is up. INACTIVE (0xC8) is allowed even with an error pending.

| MPAK byte | content |
|---|---|
| 0–2 | sender = own MAN |
| 3–5 | addressee = **1** (network) |
| 6 | 0 |
| 7 | type byte: `0xC0 \| DTESERV type` (class 3) |

**Extended form** (when SVP1/SVP3 byte 17 or FRI byte 0x11 is set) for C6/C7/CC/D3/D7/D8: byte 7 = **0xDF**, byte 6 = `SSS << 5 | (type & 0x1F)`, with SSS = the SKIPNUM index (0–4) in battery mode and 111 (0xE0) in normal mode.
This is the MASC **LOWPOWER** MPAK (MASC 5.3.24, packet type 31, extended battery saving protocol), which replaces ACTIVE, BORN, ESNINFO, INFO, MODE and ROAM: byte 6 bits 7–5 = SSS (MODE/SKIPNUM: 000..100 = battery saving with SKIPNUM 1..16, 111 = normal mobile mode), bits 4–0 = TTTTT, the subtype (the type it replaces).

Payload by type (types named per osmocom's MIS table):

| byte 7 | DTESERV | payload from MPAK byte 8 | total len | sent |
|---|---|---|---|---|
| C6 | 6 BORN | 4 bytes (coded ESN) | 0x0C | at contact while the Palm is not yet born (no GROUPLIST since birth or DIE) |
| C7 | 7 ACTIVE | coded ESN (4) | 0x0C | at contact on a channel other than the last ACKed one; after an SVP5 hit (08 §11.11a) |
| C8 | 8 INACTIVE | — | 8 | going down |
| CC | 12 ROAMING MESSAGE | coded ESN (4) | 0x0C | at contact on a new base |
| D1 | 17 FLEXLIST | 0x16 zero bytes | 0x1E | answer to FLEXREQ (07 §6; uncertain) |
| D3 | 19 INFO | fixed bytes, as offsets in the frame data (the MPAK starts at +6): +0x23 = 4, +0x24 = 2, +0x25 = 2, +0x26 = 0x14, +0x27 = 4, +0x28 = the Palm's priority, +0x2B = 4 | 0x2C | answer to INFOREQ (07 §6; uncertain) |
| D7 | 23 ESN INFO | coded ESN (4) | 0x0C | after an ESN REQUEST, with the next sent message |
| D8 | 24 MODE | byte 8 = mode (0 normal, 1 battery saving) | 9 | after BORN is ACKed, on a mode change, at contact when the last MODE was not ACKed or SKIPNUM changed (08 §11.11a) |

An ACTIVE requested by an application has the same form (12 octets with the ESN).

Comparison: the VIIx emulator uplink `0186a5 a1 2f 01 | 0186a5 000001 06 df`.
- Link control: RE + bl 18 + MRM, seq 0xF, 1 block. The rules of §1 reproduce it exactly.
- MPAK: byte 6 = 0x06 and byte 7 = 0xDF. That is the **extended form of BORN (type 6)**: in MASC terms MPAK LOWPOWER (0x1F) with subtype BORN and SSS 000 (battery saving, SKIPNUM 1). That the VIIx builds it by the same rules as the VII is unverified.
- **Consequence for the base:** SVP1 byte 17 and FRI byte 0x11 switch the Palm to 0xDF-form MPAKs and to short ACKs built by its radio.

On receive, the Palm takes bytes-in-last-block as `((byte 3 & 0x60) >> 1) | (byte 4 >> 4)`, shortens the packet by 18 − bl and strips the 6 link-control bytes.

## 6. Transmission on air

- **Frame duration** = 7 + 30·blocks ms (header 56 bits = 7 ms, block 240 bits = 30 ms at 8 kb/s).
- The Palm's radio adds bit sync, frame sync, header, FEC, interleaving, scrambling and CRC. Header base/area and the network id are those of the current base.
- **Power ramp:** the transmitter is ramped up in three steps (about 2.7, 1.7 and 0.7 ms), and the frame starts about 3 ms later. After the frame it ramps down step by step. The on-air bursts of a one-block frame were 54–55 ms including ramp and preamble (08 §9).

Slot timing:
- Slot length = FRI byte 9 × 4 ms. The first slot starts (slot length − 13 ms) after the FRI is processed.
- Slots are counted up to FRI byte 6. The Palm transmits in the slot it chose.
- Uncertain: the exact reference point (end of the FRI frame) and the meaning of the 13 ms offset.
