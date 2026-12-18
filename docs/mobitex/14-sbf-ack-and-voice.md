# 14 — `<SBF_ACK>` (extended battery saving short ACK) and the voice / line-connection frames

Status: research only. Nothing here changes the base.
**REVISION INFO (FRI byte 0x11, SVP1/SVP3 byte 17) stays 0** until a real Palm's short ACK has been decoded once (A.6).

What is known:
- **The on-air `<SBF_ACK>` layout is the one the Ericsson M3000 modem (MASC R2A) sends** (A.3, A.4) [inf].
- The Palm VII's short ACK carries exactly the same 4 bytes. That it goes on air in the same form is [inf].

Marks:
- [inf] = inferred, not stated in a document or seen on air;
- "open" = not settled.

## Sources

| prefix | what | where / how read |
|---|---|---|
| `masc:` | MASC/MPAK Protocol Description, 2/198 17-KRD 102 303 Uen Rev B, 2002-02-27 | text version (pdftotext -layout), line numbers |
| `mis:` | MIS, open version | text version (pdftotext -layout), line numbers |
| `bh:` | Olle B., "Mobitex security issues", BH US 2008 | PDF p.3 (the grey rows are visible only in the PDF) |

### Searched without result


## Part A — `<SBF_ACK>`

### A.1 What the standard text says (complete)

- masc:L10527–10536: REVISION INFO ≥ 1 in `<FRI>`/`<SVP3>` = base supports the extended battery saving protocol, and only then may the modem use it.
- masc:L10644–10653 (§7.2.7):
  - "A new, shorter frame, the `<SBF_ACK>` frame is introduced to improve the radio base station's ability to correctly receive and acknowledge frames from the radio modem under poor radio conditions."
  - "Two new `<SBF_ACK>` frames should be sent instead of one `<ACK>` frame (however to conserve battery the radio modem may choose to send only one `<SBF_ACK>` frame if the signal strength is considered sufficient)."
  - "must not be used if the extended battery saving protocol is not supported."
- masc:L10625–10641 (§7.2.6, base → modem):
  - The base may send several `<ACK>` or `<ATD>` "when the radio link is poor".
  - The modem ends the uplink session on the first `<ACK>` and ignores later ones.
  - On a second `<ATD>` after its `<ABD>`, it repeats the `<MRM>`.
- masc:L9013–9015: frames the modem generates itself "will not be described in this manual".
- mis: no `SBF`, no REVISION INFO.

No document gives the layout. "SBF" fits "short block frame" (A.3) [inf].

### A.2 The Palm

Palm VII (OS 3.2): an ACK (frame id 2) takes the short form when the base's REVISION INFO is ≠ 0 (FRI byte 0x11 or SVP1 byte 17, 06 §1). The VIIx (3.5) does the same; that it tests the same two fields is [inf].

The short ACK's bytes are **MAN₂ MAN₁ MAN₀ (seq | 0x20)**, the same 4 bytes as the M3000's (A.3). A normal ACK is one full 18-byte block.

How many copies the Palm sends (the MASC allows one or two) is open.
- One short frame is 128 bits = 16 ms (A.4); two copies would be 32 ms.

### A.3 The M3000's `<SBF_ACK>` [inf]

**Link layer:**
- When the extended battery saving protocol is on (that the flag is REVISION INFO is [inf]) and the frame to send is an ACK (type 2), the M3000 replaces it with a short frame:
  - byte 3 = **(byte 4 & 0x0F) + 0x20** (seq);
  - the data are the frame's bytes 0–3: **MAN + `0x20 | seq`**.
- Otherwise it sends the normal 18-byte block.

The same mode also turns on LOWPOWER MPAKs:
- MPAK types C6/C7/CC/D3/D7/D8 become byte 6 = `SSS << 5 | type & 0x1F`, byte 7 = **0xDF**;
- SSS = 7, or the SKIPNUM code.

That is the same set and form as the Palm's (06 §5). So MASC R2A implements the extended battery saving protocol, and **the M3000's short ACK carries the same 4 bytes as the Palm's: MAN + `0x20 | seq`.**

**On air:**
- The short frame is sent **twice, back to back** (bit sync, header, block for each copy; one ramp-up before the first, one ramp-down after the last).
- Header: base << 10 | area << 4 | the mobile's normal uplink CFlags, **with bit 0 set** for the short block; Hamming parity as usual.
- Block: data + 2 CRC bytes = **6 codewords**.
  - CRC-16, polynomial 0x8408 (reflected CCITT), init 0xFFFF, final XOR 0xFFFF, over the data bytes; high byte first, then low byte.
  - Each byte becomes the codeword `byte << 4 | hamming[byte]`.
  - Sent **column-wise**, MSB first, as a normal block: a normal block's 20 × 12 interleave becomes **12 columns × 6 rows**.
  - Each symbol is XORed with the PRBS9 whitener, reset to 0x1FF at the block start.

The CRC and FEC are identical to a normal block's; only the length differs. The short block is uplink only: the modem does not receive one [inf].

### A.4 Layout of `<SBF_ACK>`

Every row is the M3000's form (A.3) [inf]; for the Palm it is [inf] as well.

| part | bits | content |
|---|---|---|
| bit sync + frame sync | 32 | as in every uplink frame |
| control | 16 + 8 FEC | base (6) / area (6) / CFlags = the mobile's normal uplink CFlags **with bit 0 set**; Hamming parity as usual |
| block | 72 | 6 codewords (byte << 4 \| Hamming), sent column-wise (12 columns MSB-first × 6 rows), PRBS9 whitened from 0x1FF, as a normal block |
| block data | 4 + 2 bytes | **MAN₂ MAN₁ MAN₀, `0x20 \| seq`** (seq = byte 4 & 0x0F of the ACK), CRC-16 as in a normal block |
| copies | — | **M3000: always 2, back to back** (one ramp-up, one ramp-down) |

128 bits = 16 ms per copy at 8 kb/s; two copies 32 ms.

How it differs from the normal ACK:

| | normal `<ACK>` | `<SBF_ACK>` |
|---|---|---|
| shape | header + 1 full block | header + 1 short block |
| air time | 7 + 30 = 37 ms | 16 ms per copy |
| CFlags bit 0 | 0 | 1 |
| block 0 bytes 0–2 | MAN | MAN |
| block 0 byte 3 | 0x02 (flags 0, type ACK) | `0x20 \| seq` |
| block 0 byte 4 | seq | — |
| block 0 byte 5 | block count 1 | — |
| block 0 bytes 6–17 | 0 | — |

How a base recognises it [inf]: CFlags bit 0 in an uplink header followed by 72 bits.
- Byte 3 alone is not enough. In an MRM, bit 5 of byte 3 is bit 4 of the bytes-in-last-block count (06 §1), so 0x21 occurs in normal blocks too.
- The block length and the CRC decide.

On the downlink, CFlags bit 0 means "free cycle withdrawn" to the Palm (07 §1, 09). The uplink use is separate, and the base must not echo it.

### A.5 Base-side expectations (masc §7.2.6–7.2.7)

- One uplink session may bring 1 or 2 `<SBF_ACK>` copies for the same seq; the second is a duplicate.
- The base may send multiple `<ACK>`/`<ATD>`. After a repeated `<ATD>` the mobile repeats its `<MRM>` with the same seq, and the base must treat it as a duplicate.

### A.6 Verdict and what remains

**Layout: the M3000's (A.3, A.4) [inf]; for the Palm: same 4 bytes, on-air form [inf].**

Still open for the Palm:
- whether it sets the same CFlags bit, uses the same CRC and whitening, and how many copies it sends.
- Only a capture can settle this: the emulator's DSP is our own shim.

Recommended:
1. **Passive decoder now** (no risk). After an uplink header with CFlags bit 0, decode a 6 × 12 block (PRBS9, Hamming, CRC-16), and log MAN, byte 3 and the CRC result. Also log raw bits for any short uplink burst, so that a different Palm form would still show.
2. **One supervised real-Palm test.**
   - Add a test-only REVISION INFO switch (default 0) and send the Palm one downlink MRM.
   - With the decoder from step 1, a CRC-valid short block holding the Palm's MAN + `0x2s` confirms the layout bit for bit.
   - Only then use REVISION INFO = 1 in normal operation. It also switches the Palm to LOWPOWER (0xDF) MPAKs, SKIPNUM and the SVP6 rules (08 §8).
3. Until then, keep REVISION INFO = 0 (the real network sends 1).

## Part B — voice / line connection (ABT 0x07, ATT 0x0A, BKT 0x0D, NAT 0x12, BBT 0x13, MAX_SPEECH)

### B.1 What the sources say

| source | content |
|---|---|
| bh: Table 1 | Type values: ABT 0x07 "Access request for voice traffic", ATT 0x0A "granted, voice", ATL 0x0B "granted, **emergency**", BKT 0x0D "Change channel for voice", NAT 0x12 "Access not granted for voice", BBT 0x13 "Change base station for voice". Rows **greyed = "deprecated values associated with features present in the original (1200 baud) Mobitex"** (p.3): **ABT, ATT, BKD, BKT, NAT, BBT**. ABL/ATL (emergency) are not grey. No layouts. |
| masc:L4027–4029 / mis:L23816 | MAX_SPEECH (`<FRI>`, 1 octet): "the number of blocks that may be sent in a line connection request without using access request". Example value 0 (masc:L4145, mis:L23907; real FRI byte 10 = 0). |
| masc:L4061 / mis:L23848 | QPOS (`<VKT>`, 1 octet): "current position in the queue, waiting for speech". `<VKT>` has no type code in any source. |
| masc:L5372 | channel orders `<BKD>`, `<BKT>`, `<BBT>` are overridden by the KA test commands (names only). |
| masc:L4935, L4996 / mis:L24665 | NUMRET is carried in "access frames such as `<ABD>`, `<ABT>` and `<ABL>`" (no offset). |
| masc:L5528 / mis:L23231 | MASC error 0x11 "Returned command during SPEECH mode" (modem state, no frames). |
| mis:L5591, L7825, L9921 | "All H commands are considered as speech-related (or manual radio mode) commands and shall be ignored." |
| mis:L10206 | the US operator "does not support the BUSY traffic state, as it relates to voice traffic". |
| mis "Specification of Line Connection" (§3.4, body at L9085) | **not voice**: it is about connecting fixed terminals (FSTs) by leased line or Frame Relay. Do not cite it as the radio line-connection procedure. |

The voice line-connection procedure (request ABT, queue `<VKT>`/QPOS, grant ATT, channel/base change BKT/BBT, refusal NAT) is not specified in any source: no layouts, timers or frame order.

### B.2 Devices

**Palm VII 3.2 and VIIx 3.5:**
- Frame ids 0, 6, 7, 8, 0xA, 0xB, 0xD, 0x12–0x15 are dropped (07 §1).
- Its uplink frames include no voice ids (06 §1), and MAX_SPEECH plays no part (09).
- The Palm neither sends nor reacts to any voice frame.

**M3000 (MASC R2A) [inf]:**
- Types 1, 0xC, **0xD, 0x13** may also be addressed to a group MAN.
- It treats **0xC (BKD), 0xD (BKT) and 0x13 (BBT)** as channel orders, but acts on BKD only.
- 7, 0xA and 0x12 (ABT, ATT, NAT) are not used.

So the M3000 recognises BKT/BBT as channel-order frames like BKD, but (as far as known) does not act on them. It does not use ABT/ATT/NAT.

**MobiOne / MASC driver:** no voice or extended battery saving in their documentation.

### B.3 Verdict

**Not implementable from our sources, and not needed.**
- The layouts and the procedure are unknown (BKT/BBT may share BKD's layout [inf], but nothing shows it).
- The frames are deprecated features of 1200-baud Mobitex (bh).
- The Palm drops them, and the M3000 ignores BKT/BBT and has no ABT/ATT/NAT.

The base should go on:
- sending MAX_SPEECH = 0 (as the real network does);
- never sending ATT/BKT/NAT/BBT;
- logging an uplink ABT (0x07) as an unsupported access request without answering it.

ABL 0x08 / ATL 0x0B (emergency) are a separate, non-deprecated pair (see 06 for ABL).

## Next steps

1. Keep REVISION INFO = 0.
2. Add the passive SBF decoder (A.6 step 1).
3. Add a test-only REVISION INFO switch and make one supervised real-Palm capture. Switch the default only once a CRC-valid Palm `<SBF_ACK>` has been decoded.
4. Base side of masc §7.2.6 (independent of SBF): a repeated MRM after a repeated ATD has the same seq and is a duplicate.

## What osmocom does (2026-12-15)

- **REVISION INFO is 0 by default** (`--revision-info`; FRI byte 0x11, SVP1/SVP3 byte 17), so no mobile should send `<SBF_ACK>` or 0xDF MPAKs.
- **Passive `<SBF_ACK>` decoder (A.6 step 1):**
  - after an uplink header with CFlags bit 0, the first 72 bits of block 0 are tried as a short block (`mobitex_decode_short_block`, frame.c: 6 codewords, column-wise 12 × 6, the receive scrambler not advanced, CRC-16 over 4 bytes);
  - CRC good and byte 3 = `0x2s`: logged "SBF_ACK(seq=s) from MAN=…", taken as an ACK of that seq (`link_rx_answer`) and as a frame heard; a second copy within 0.5 s is dropped (A.5);
  - CRC bad: the bits go on as a normal block (on the downlink, in mobile mode, CFlags bit 0 is not looked at).
  - Checked offline with `tools/mobitex/burstdec/mkup.py out.cf32 born sbfack3 abd14` (the M3000 form, two copies): BORN, one SBF_ACK(seq=3) from MAN 00002A, its copy dropped, then the ABD; a BORN with CFlags bit 0 still decodes as a normal frame.
  - This checks the decoder against the M3000 form only. That the Palm sends the same is [inf] until a real Palm is captured with REVISION INFO ≠ 0 (step 3 of the next steps; on air, with the operator's licence). The switch is `--revision-info` (default 0).
- **Step 4** is already done: the uplink duplicate check (same seq and bytes within 30 s, `link_rx_mrm`) drops an MRM repeated after a repeated ATD.
- **Voice (part B):** MAX_SPEECH 0; ATT, BKT, NAT and BBT are never sent; an uplink ABT, ATT or BKT is logged as "voice / line connection, not supported, not answered". BKT is no longer parsed with BKD's layout (that was a guess); NAT and BBT are only shown.
