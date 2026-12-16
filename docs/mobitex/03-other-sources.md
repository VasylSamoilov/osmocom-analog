# 03 — Other sources: catalog (overview papers, Ericsson docs, hobbyist decoders, team notes)

Goal of this catalog: record **what each source says**, with its location, about the
Mobitex air interface. It is aimed at the question "why does a real Palm VIIx
(US 900 MHz, RAM/BellSouth network, 8 kbps) see our home-made base station but never
transmit?" It does **not** propose fixes.

Line numbers refer to the files as they are on disk:

- `docs-txt/*.txt` = `<mobitex project>/docs-txt/` (pdftotext -layout)
- `MOBITEX.TXT` = `<mobitex project>/mobitex/MOBITEX.TXT`
- `MobyMon/*` = `<projects>/MobyMon/`

Each source is tagged with its evidence class:

- **[SPEC]**: official Ericsson / Mobitex documentation.
- **[PAPER]**: operator or engineering paper.
- **[THIRD-PARTY]**: published third-party analysis or decoder, validated against real traffic.
- **[REAL BYTES]**: raw bytes from a real base-station capture.
- **[UNVERIFIED TEAM]**: the team's own interpretation. It is not ground truth.

Several bit-level checks were re-run for this catalog. Each one is marked **(verified here)**.

---

## 0. Cross-source summary (read this first)

### 0.1 Facts on which sources AGREE

| Fact | Sources (location) |
|---|---|
| 8000 bit/s GMSK, 12.5 kHz channels | Parsa L145-148, L205-210 (fd = 2 kHz, BT 0.3); MOBITEX.TXT L72-73, L768; BH L45; syspres L321-325 |
| Frame head = 16-bit bit sync + 16-bit frame sync + 24-bit header (two control bytes + one FEC byte) = 56 bits | Parsa L178-183; MOBITEX.TXT L82, L142-151, L1110-1124 |
| Bit sync 0xCCCC = base→mobile, 0x3333 = mobile→base | MOBITEX.TXT L143-144, L642-647, L767 |
| US/RAM frame sync ("network ID") = **0xB433** (Canada 0xC4D7) | MOBITEX.TXT L146, L640, L766; also Palm OS SDK `palm/palm-os-sdk/sdk-5r4/include/Libraries/INet/INetMgr.h:62` ("mobitexNetworkIdUS and mobitexNetworkIdCanada (0xb433 and 0xc4d7)") |
| Header: base id 6 bits + area id 6 bits + 4 control flags, protected by (12,8) Hamming. Frame sync and bit sync carry no parity. | Parsa L180-183 ("checksum field (8 bits)"); BH L46-48 ("base station ID and 4 flag bits encoded as two octets with a (12,8) hamming code"); MOBITEX.TXT L147-151, L1121-1125 |
| Real IQ header bytes 0x0A 0x8x + FEC byte satisfy MOBITEX.TXT's Hamming matrix, and decode to base=2, area=40, flags=0/2/4 **(verified here)** | MOBITEX.TXT L871 matrix vs team IQ CW1=0A8, CW2=0CE/2C8/4C7 (IQ analysis L14-17). Re-split as ctrl1=0x0A, ctrl2=0x80/0x82/0x84, FEC=0xCE/0xC8/0xC7: all FEC nibbles match. |
| Data block = 18 data bytes + 16-bit CRC = 20 bytes. Each byte is (12,8) Hamming coded, giving a 20×12 matrix that is sent column-wise (240 bits) and then scrambled. | Parsa L150-172; MOBITEX.TXT L83-91, L184, L1002-1011; BH L50-51; syspres L1417-1421 |
| Scrambler: 9-stage LFSR, taps 5 and 9, seed 0x1E. Started at the first data block of a frame and **not** reset between blocks (header is not scrambled). | MOBITEX.TXT L125-127, L944-960, L1147 (reset only after header), L1153 |
| Scrambler sequence: MobyMon (all-ones seed, output stage 9, fb 5^9) is bit-identical to MOBITEX.TXT `bs()` seed 0x1E **(verified here)** | MobyMon L1286-1311; MOBITEX.TXT L944-960 |
| Hamming parity matrix identical (0xEC/0xD3/0xBA/0x75) | MOBITEX.TXT L871; MobyMon L1314-1390 (0xEC8/0xD34/0xBA2/0x751) |
| US frame sync 0xB433 = "RAM (USA)"; UK 0xA2F7; Telenor 0xEB90 | MobyMon L805-809 |
| DTESERV codes: BORN 6, ACTIVE 7, INACTIVE 8, DIE 9, ROAM 12, ESNREQ 22, ESNINFO 23 | MobyMon L1228-1249 (others give names only) |
| CRC: MOBITEX.TXT's routine reproduces the CRC of the example block `…A73B` at L178 **(verified here)** | MOBITEX.TXT L969-985, L1016-1029, L178 |
| ROSI first-block layout: bytes 0-2 = destination MAN; byte 3 = flags(3) + type(5); byte 4 = type-specific (normally bytes-in-last-block + seq #; different for SVP/FRI/TST); byte 5 = block count | BH L54-59, Fig. 1 L68-76; MOBITEX.TXT L205-211 (calls them "Frame ID, Sequence number, Number of data blocks"); real IQ bytes (IQ analysis L173, L186, L201, L222) |
| ROSI type codes: MRM 0x01, ACK 0x02, NACK 0x03, ABD 0x06, ATD 0x09, FRI 0x0E, SVP 0x0F, TST 0x10, AKT 0x11 … | BH Table 1 L81-103; real IQ byte 3 low 5 bits: FRI 0x6E→0x0E, SVP 0x0F, MRM 0x81→0x01, ACK 0x02, NACK 0x03 |
| Channel access is (reservation) slotted ALOHA. FRI announces the number and length of random/free slots. ABD reserves time for a long frame. The base grants access one by one. TST (silence) revokes the free state. | Parsa L207-224; BH L106-113; MOBITEX.TXT L69-70, L112-115 |
| The terminal makes the roaming decision, then sends ROAM to the new base. The base forwards it to the network. | Parsa L70-73, L119-129, L138-139; syspres L1224-1241 |
| ACTIVE / INACTIVE / ROAM are DTESERV MPAKs. ESN is sent in DTESERV (ACTIVE, ROAM, ESNINFO). An invalid ESN, or no answer to an ESN query, leads to DIE. | Parsa L47-48, L84-96; BH L187-194; syspres L1189-1202, L1266-1273; MOBITEX.TXT L230-233 |

### 0.2 CONFLICTS and ambiguities

| # | Topic | Source A | Source B | Notes |
|---|---|---|---|---|
| C1 | **Meaning of header control flags** | MOBITEX.TXT L149-150, L1141-1145: "When Bits 1 and 2 of the second control byte are zero then data blocks will follow". The code mask `(cb2 & 0x60)==0` on the 12-bit codeword is data bits 0x02 and 0x04 (0-based numbering). | **Real IQ bytes** (IQ analysis L14-17, L170-180): flags=**4** header **is followed by a valid FRI data block**, and flags=2 is header-only. BH L47-50: "If **bit 2** in the flag field is set, then the frame header is a 'roaming header' transmitted by base stations as a channel marker … not followed by an actual ROSI frame." | Under MOBITEX.TXT's rule, the real FRI (flags=4) would be treated as header-only, which contradicts the capture. BH's "bit 2" fits flags=2 (header-only) if bits are numbered from 1 with LSB = bit 1, the Ericsson convention (MTP/1 L2688-2689: "bits … numbered from 1 to 8, where 1 is the least significant bit"). The bit numbering is unresolved; the observed values are fact. |
| C2 | **What a header-only flags=2 frame is** | Team (IQ analysis L17, L25; TX_IMPROVEMENTS L12, L125-142) calls it "**Silence** signal". | BH L47-50 calls a header-only frame a **"roaming header" (channel marker)**. BH L100 and L109 say silence is a separate **ROSI frame type TST 0x10**. syspres L1306-1319: the base transmits a "**roam flag** on the system channel". When it is disabled, "This will prevent further mobile terminals from roaming into the radio base station". | This is the conflict most directly relevant to "terminal sees base but never transmits": per syspres + BH, a terminal may need the **roam flag / roaming header** before it will roam in (and send ROAM/ACTIVE). The team's "Silence" label is an interpretation. |
| C3 | Type code 0x09 | BH Table 1 L93: 0x09 = **ATD**, "Access granted for data traffic". 0x0B = ATL (emergency). | Team IQ analysis L41, L182-196 labels byte3=0x09 frames "**ATL** — Access Grant Alarm". | The raw byte 0x09 is real. The team's label conflicts with BH. The Palm VII takes 9 as the access grant (07 §1): ATD. |
| C4 | Byte 4 / byte 3 bit 5 semantics | BH L56-59: byte 4 = BILB + Seq#, except SVP, FRI and TST, which "use byte 4 for other purposes". Byte 3 = 3-bit flags + 5-bit type. | Team TX_IMPROVEMENTS L42-55 (citing PDW): BytesLast = (byte4>>4) \| (byte3 bit5 << 4), and Seq = byte4 & 0x0F. Under this reading, FRI 0x6E/0x18 means BytesLast=17, while SVP 0x0F/0x18 means BytesLast=1. Team speculates "seq=8, byteslast=17 convention for broadcast". | BH treats the top 3 bits of byte 3 as **flags**, not as a BytesLast extension. FRI byte 3 = 0x6E sets flags 0b011, and MRM 0x81 sets flags 0b100. Whether byte 4 = 0x18 means anything "BILB/seq" in FRI/SVP is uncertain per BH. Resolved by the Palm VII's reading (07 §1): for FRI/SVP/TST byte 4 is priority (bits 7–5) / mask length (bits 4–0, 24 = all mobiles); byte 3 bit 5 is the bytes-in-last-block bit 4 on MRMs and must be 1 on an FRI. |
| C5 | Header bit allocation | Parsa L180-182: bit sync 16, frame sync 16, base id 6, area id 6, flags 4, checksum 8. | MOBITEX.TXT L147-150: "first part gives system ID, the latter part is a status". BH L47: "base station ID and 4 flag bits". | These agree once 6+6+4 = 16 bits is read as "base/area ID + flags". The real header 0x0A 0x8x decodes as base=2, area=40 **(verified here)**. |
| C6 | Max blocks per frame | MOBITEX.TXT L85 (quoting RAM white paper): "up to 20 data blocks". | Parsa L204: "packet length … between 1-32 blocks (37 to 960 ms)". | Unresolved. |
| C7 | First-block payload after byte 6 | MOBITEX.TXT L215-218 ("RAM network layer"): bytes 7-9 sender MAN, 10-12 addressee MAN, 13 "State Flag", 14-18 "Packet ID" (1-based). | MTP/1 Fig 14 L2649-2677: MPAK bytes 1-3 sender, 4-6 addressee, 7(-8) flags (traffic state + mailbox), 8 class/type, 9-12 time, 13 = start of HPDATA data (protocol id). BH L130-131: MPAK header = sender, dest, 8 bits flags, 8 bits class+type = 8 bytes. Real MRM (IQ analysis L222, L233-239): `30D464 30DA59 00 02 B5CA8B 4D …`. | MOBITEX.TXT's "State flag / Packet ID" naming is cruder than the MPAK header the others describe. The real bytes fit BH and MTP/1: flags=00, class/type byte=02, then a 3-byte time `B5CA8B`, then `4D`. The team calls 0x02 "PSUBCOM DATA" yet parses an HPID (0x4D=77) from it. In MTP/1 the protocol id belongs to **HPDATA**-type MPAKs (L2641, L2676). The class/type bit split is not given in these sources. Check it against MIS (mis_open.txt, not covered here). |
| C8 | Network of the IQ capture | MOBITEX.TXT L262-265: US RAM channels are in **935-940 MHz (base) / 896-901 MHz (mobile)**. syspres L700-701 example: ch 602/3722 = 897.525/936.525 MHz, i.e. f = 890.000 MHz + N × 12.5 kHz, 39 MHz duplex. | Team IQ analysis L158-164 maps the SVP3 neighbour channels 2624/3184… to **412.8/419.8 MHz** (that is, a 400 MHz network). The capture's frame sync is given only as "index 6" (L5). | The capture may **not** be a US/RAM network. Its frame *structure* is evidence, but its parameter *values* (frame sync, channels, timers) may not be RAM's. The channel→MHz map is operator-specific (syspres L703-707), so the team's 412 MHz figure is itself an assumption. Under the syspres example formula, 2624 would be 922.8 MHz. |
| C10 | **FRI parameter order** | MobyMon L3317-3376: byte 6 RAND_SLOTS, 7 FREE_SLOTS, 8 MAX_ACCESS, 9 SLOT_LENGTH, 10 MAX_SPEECH. Applied to the real FRI `…05 05 01 11 00`: RAND=5, FREE=5, MAX_ACCESS=1, SLOT_LENGTH=0x11=17, MAX_SPEECH=0. | Team IQ analysis L175-178: byte 6 SlotLength=5, byte 7 FreeSlots=5, byte 8 RandSlots=1, byte 9 "0x11 timeout or combined". | The field order differs, and the team's labels are unverified. Slot length (17 vs 5) is directly relevant to when a terminal may transmit. |
| C11 | **SVP type 1 parameter order** | MobyMon L3554-4169: byte 7 TXPOW, 8 RSSI_PROC, 9 RSSI_PERIOD × 20 ms, 10 TIME_TO_NEXT, 11 MAX_REP, 12 BASEST, 13 SCAN_TIME × 100 ms, 14-16 BAD/GOOD/BETTER_BASE. Real SVP1 `01 00 01 05 09 03 00 05 09 09 05 00` gives TXPOW=0, RSSI_PROC=1, RSSI_PERIOD=100 ms, TTN=9, MAX_REP=3, BASEST=0, SCAN=500 ms, BAD=9, GOOD=9, BETTER=5. | Team IQ analysis L135-146: MaxRep, SlotLength, FreeSlots, RssiPeriod, Timeout, RandSlots, MaxSpeech, MaxAccess, TxPow, Prio. | The two layouts are entirely different. MobyMon has no SVP subtypes 3 or 6, so the team's SVP3/SVP6 semantics have no support in the sources catalogued here. MobyMon's SVP type 2 = channel open/close orders, including "Access channel opened/closed" (L4186-4190), which is absent from team notes. |
| C12 | Byte 3 top bits | MobyMon: bit 7 = **RE** ("requires a response"). Bits 6..5 = FFG for FRI, or the high bits of the last-block byte count for MRM. Byte 4 bits 7..5 = priority group for FRI/SVP/TST. | BH: "3-bit flag field". Team: byte 3 bit 5 = BytesLast high bit for every frame, giving FRI BytesLast=17. | Under MobyMon, real FRI 0x6E has FFG=3 (Alert+Speech+Data) and RE=0. Real MRM 0x81 has RE=1. FRI/SVP byte 4 = 0x18 means priority group 0 (1N) plus an undecoded low "mask" 0x18. This supports BH's "byte 4 used for other purposes" and conflicts with the team's seq/BytesLast reading. |
| C13 | MPAK class/type and HPID | MobyMon L1124-1135: byte 13 b7..6 = class, b5 = EXTERN_F, b4..0 = type. An HPDATA (type 4) protocol id sits at byte 17. | Team: real byte 13 = 0x02 read as "PSUBCOM DATA" **and** HPID=0x4D read from byte 17. | Per MobyMon, 0x02 = PSUBCOM DATA, which has no protocol id. 0x4D is ordinary data after the timestamp. |
| C14 | Header flags nibble | MobyMon reads but never decodes b3 bits 3..0 (the 4 control flags). | MOBITEX.TXT / BH / IQ (C1, C2) | MobyMon gives no evidence on flag semantics. |
| C9 | Internal inconsistency in team IQ notes | Timeline L24-89 | Detail sections L116-117, L133, L186-195 | The SVP6/SVP1 instances at t=2.11/2.16 s and the ATL at t=18.70, 21.40, 22.28, 25.21, 27.22 s do not appear in the timeline. The raw log `/tmp/mobitex_raw_full.log` (L271) no longer exists. |

### 0.3 Preconditions for a terminal to transmit (as stated by the sources)

1. **Correct physical framing**, so the terminal can decode anything at all:
   - bit sync CCCC;
   - frame sync = the network ID the terminal is provisioned for (US = B433, per MOBITEX.TXT and the Palm SDK);
   - a header that passes Hamming FEC;
   - scrambled, interleaved, CRC-valid blocks.
2. **A base worth roaming to:**
   - The terminal samples RSSI 1000 times/s over 10 s. It changes base if the new one is stronger by a specified amount. After "listening to this new channel to determine the base station ID, the mobile will then send a roam/registration packet" (Parsa L120-129).
   - The base's channel must be in the terminal's channel list. Neighbour lists are broadcast by SVP (BH L117-118; Parsa L170-172). syspres L751 lists "Radio frequencies" as subscription data stored about the terminal.
3. **Roam flag present:** syspres L1306-1319 says that if roam-flag transmission on the system channel is disabled, mobiles will not roam in. BH L47-50 describes a header flag bit for a "roaming header".
4. **Channel open for random access:**
   - The terminal may only send in random slots announced by FRI (Parsa L211-224; BH L106-110).
   - TST silences the channel (BH L109-110).
   - The radio is half duplex with a 30 ms RX→TX switching time (Parsa L200-201).
5. **Registration content:** ROAM/ACTIVE DTESERV MPAKs carry the ESN. An ESN mismatch leads to DIE (BH L187-194; syspres L1266-1273). This step comes *after* the first transmission, so it cannot explain zero transmissions. A DIE received earlier, however, would make the terminal "immediately go off the air" (BH L192-193).
6. **Channel/access open orders:** MobyMon decodes SVP type 2 CHATYP "Access channel opened/closed" and "Local system channel opened/closed" (L4186-4190), and the FRI fields RAND_SLOTS, FREE_SLOTS, MAX_ACCESS and SLOT_LENGTH (L3317-3376). An AREALIST with command 0 and no valid areas means "Mobile must not operate in any area or roam to any base station" (L7675-7690). MobyMon's INFO packet carries a terminal "switch time" (cf. the 30 ms RX→TX switch time, Parsa L200-201).
7. **Load balancing:** after a certain traffic level the base stops ACKing some messages to force the mobile to roam away. Mobiles roam after three unsuccessful retries (Parsa L99-104).

---

## 1. Parsa, "The Mobitex Packet-Switched Radio Data System" — [PAPER]

File: `docs-txt/k-parsa-the-mobitex-packet-switched-radio-data-system.txt` (296 lines, IEEE 1992, 5 pages: pp. 534-538, "16.4.1-16.4.5"). Author is from RAM Mobile Data, so it is **US-network specific**. The text is two-column: the left column is at character offset ~0, the right column at ~66 or later. Lines below are file lines.

### Section map

| Lines | Page | Content |
|---|---|---|
| 1-25 | 534 | Abstract (left), intro outline (right) |
| 26-48 | 534 | Introduction (RAM licences); system architecture (right col) |
| 50-106 | 534-535 | Hierarchy (NCC, IXC, switches, BAS, FEP); routing; congestion (left col L99-104) |
| 66-105 (right) | 535 | **Mobitex network protocol**: MPAK classes PSUBCOM / DTESERV, traffic states |
| 107-153 | 535-536 | **RF system design**, roaming algorithm (right col L119-129), RF parameters |
| 150-172 (right) | 536 | **Block coding / interleave / scrambling** |
| 155-172 (left) | 536 | MCU design, roaming, neighbour monitoring |
| 178-190 | 537 | **Frame head (56 bits)**, selective-repeat ARQ |
| 192-232 | 537 | **GMSK mod/demod** |
| 196-241 (right) | 537-538 | **Radio protocol design**: half-duplex, modified slotted ALOHA, FRI |
| 243-251 | 538 | Low-power (battery-saving) protocol |
| 253-296 | 538 | Cellular vs Mobitex, conclusion, references |

### Facts

- **US licences:** RAM got 10-30 channel pairs per top-50 US metro in the **900 MHz SMR band** (L28-30). RAM is a BellSouth + RAM Broadcasting venture (L52-53). Networks went live 1 Oct 1990 (L33-34).
- **Activation:** "All subscriptions (except for group subscriptions) are activated by the terminals sending an 'active' message to the system" (L46-48).
- **Roaming:**
  - "The mobiles send 'roam' signals to register with a new base station" (L70-71).
  - The decision is made by the mobile (L120-121).
  - RSSI sampling: 1000 samples/s over 10 s; change if the neighbour is stronger "by a specified amount". Then the mobile listens "to this new channel to determine the base station ID" and sends a "roam/registration packet" (L120-129).
  - The base choice is reviewed every 10 s (L138-139).
  - The neighbour list comes from the base's system channel (L170-172, continuing to L119-120).
- **Congestion:** mobiles start roaming after **three unsuccessful retries**. Above a traffic level the base will "not acknowledge some of the mobile's messages, forcing them to roam" (L99-104).
- **MPAK** (L66-101): destination, source, administration (type, state), user info.
  - DTESERV packets: ACTIVE, INACTIVE, ROAM, LOGINREQ, LOGOUT, DIE, LIVE, GROUPLIST, FLEXREQ, FLEXLIST, INFOREQ, INFO, AREALIST, **ESNREQ, ESNINFO** (L84-96).
  - The traffic state is 3 bits: OK, FROM-MAIL, IN-MAIL, NO-TRANSFER, ILLEGAL, CONGEST, ERROR (L98-101).
  - When an outbound message cannot be delivered, the subscriber is made "inactive" until it sends ACTIVE (L72-74).
- **RF:** reuse N=7; mobile sensitivity −113 dBm; base sensitivity −105/−113/−115 dBm; C/I 18/14 dB; FM capture 6 dB (L144-149). Simple power control exists (L126-128).
- **Physical layer** (right col):
  - Non-coherent GMSK (L145-148).
  - "A sequence of logic 0s or 1s should yield a maximum frequency deviation of fd = 2 kHz" (L205-206).
  - Gaussian LPF 3 dB at 2.4 kHz, **BT = 0.3** (L207-209).
  - 1.3 b/s/Hz (L209).
  - Receiver IF 455 kHz, limiter-discriminator (L216-228).
  - (No bit rate number appears in this paper; the 8 kbps figure comes from the other sources.)
- **Block coding:**
  - 18-byte blocks plus a "CCITT standard 16 bit CRC" (L150-153).
  - The 20×8 block is encoded with a "shortened [12,8] Hamming code", giving 20×12 (L155-158).
  - Interleaved "by reading the matrix columnwise" so that a 20-bit burst is spread out (L160-166).
  - Then XORed with a scrambling code (L168-172).
- **Frame head (56 bits)** (L178-183):
  - bit sync 16, frame sync 16 ("word boundary recovery **and network identification**"), Base id 6, Area id 6, control flags 4, checksum 8.
  - "Frame synch and the Bit synch bytes are not added with parity bits."
- **ARQ:** selective repeat, only bad blocks are resent (L186-190).
- **Radio protocol** (L198-224):
  - **Half-duplex mobile with a 30 ms RX→TX switch time.** The base is full duplex.
  - Packets are 1-32 blocks (37-960 ms).
  - Access is "modified Slotted ALOHA and Reservation TDMA".
  - The base sends "free signals containing the number and length of random and free slots in the free cycle".
  - "Mobile traffic initiated before the beginning of the free cycle is distributed at random with the mobile selecting one of the random slots."
  - "The base station sends a 'free' (FRI) signal which indicates the number of available random slots and the slot length. Each mobile picks one of the slots randomly and sends a short packet or an access request … At the end of random slots, the base grants permission to mobiles one by one and eventually another FRI signal is issued."
  - Throughput is 55 % (L238-241).
- **Battery saving:** portables wake every 10-20 s to listen for base signals with "timing and roaming" information and a list of terminals with pending messages (L243-251).

---

## 2. Ericsson "Mobitex System Presentation" — [SPEC, high level]

File: `docs-txt/mobitex_syspres.txt` (2084 lines, 50 pages). Doc 1/1551-CSH 103 02 Uen Rev T, 2004-06-11, Mobitex Technology AB. Page footers sit at form-feeds; for example, page 7 = L329, 16 = L686, 26 = L1091, 29 = L1208, 31 = L1302.

The document is a marketing/system overview. It contains **no** bit-level radio details: it says the licensed MIS has "additional details about the radio protocol" (L341-343). Radio link details are deferred to MIS CSH 109 08 (L1103, L1412).

### Section map

| Lines | Section |
|---|---|
| 1-110 | Contents |
| 121-276 | 1 Introduction / technology / architecture / cost |
| 280-375 | 2 Mobile data communication; **2.2 Radio communication** (L319-370) |
| 380-438 | 3 Network structure (BAS, MOX, MHX, NCC) |
| 443-537 | 4 NCC |
| 538-620 | 5 Switches |
| 621-724 | **6 Radio base stations** (BRU3 L635, BRU1 L661, **6.3 Frequency plan L690-715**) |
| 725-931 | 7 Subscription types (7.1.2 Mobile terminal L808-864) |
| 932-1166 | 8 Services (mailbox L1015, positive ack L1052, BIC L1069, **battery saving L1095**, MLUT L1123, **OAA L1137-1157**) |
| 1167-1328 | **9 Network functionality**: 9.1 Activation L1189; 9.3 Roaming L1224; 9.3.1 Prioritized roaming L1251; **9.4 ESN L1266**; 9.6 Base groups L1288; **9.7 Traffic-controlled roam flag L1306-1319** |
| 1329-1477 | 10 Interfaces (**10.2 Mobile terminal interface/ROSI L1407-1430**) |
| 1478-1571 | 11 Network config, redundancy |
| 1572-1869 | 12 OA&M (autonomous BAS L1790-1793) |
| 1870-2014 | 13-15 Availability, add-ons, gateways |
| 2015-2084 | 16 Terminology |

### Facts

- **Bands and rate:** 400, 800 and 900 MHz bands, all at 8 kbps (L321-322). Channels are 12.5 kHz (L324-325).
- **Frequency plan** (L692-707):
  - There are no fixed duplex spacing or sub-band restrictions.
  - A channel is specified by **band (0-7) + channel number (0-8191)** on a 12.5 kHz raster. A duplex channel needs two channel numbers.
  - Example: **900 MHz band ch 602/3722 = 897.5250/936.5250 MHz**. Derived: f = 890.000 MHz + N × 12.5 kHz, duplex spacing 39 MHz = 3120 channels. This is arithmetic from the example, not a stated formula.
  - "channel numbering and frequency plan … unique for each operator … only meaningful within the Mobitex network".
  - Minimum 7 pairs, 15 recommended (L709-715).
- **Base stations:**
  - BRU3 is available for 400/800/900 MHz and supports up to 2500 terminals (L637-641).
  - BRU1 is a 1 W single-channel 900 MHz base (L663-665).
  - A base with a lost link to the MOX runs in autonomous mode (L1790-1793).
- **Terminal power:** 10 W vehicle, 2 W handheld (L818-820).
- **Subscription data** held about a terminal includes "Radio frequencies" and "Low power capability" (L750-752). Dynamic data: roaming info, subscriber status (L757-760).
- **Activation/inactivation** (L1189-1202):
  - Terminals send an inactivation packet when switched off and an activation packet when switched on.
  - "If a mobile terminal loses radio contact with the network, it automatically sends an activation packet when radio contact is re-established."
  - Battery-saving modems inactivated by the network are automatically reactivated.
- **Roaming** (L1224-1241):
  - "the ROAM packet is sent from the mobile to the new radio base station. This signal initiates a roaming and authentication procedure."
  - The mobile, not the network, initiates roaming.
  - A device "automatically locks on to the nearest base station" (L367-370).
- **Prioritized roaming** (L1251-1262): "When a mobile terminal roams into a new radio base station, it receives a list of neighboring base stations." Selection is by signal strength (plus priority if supported).
- **ESN** (L1266-1273): the ESN is stored in the terminal *and* in the base it has roamed into. The network compares them, and an illegal ESN means the terminal "is blocked".
- **Traffic Controlled Roam Flag** (L1306-1319): "When the traffic load increases to a predefined level … the **roam flag transmission on the system channel** will be disabled. This will prevent further mobile terminals from roaming into the radio base station, while mobile terminals already roamed in still have access." This is direct Ericsson evidence that a broadcast roam flag gates roam-in. See C2.
- **Base groups:** up to 8 co-located bases per group (L1288-1296).
- **Positive ack for MOB:** generated by the base once a link-layer ACK is received (L1063-1065). **BIC** pings use link-layer frames (L1084-1085).
- **OAA:** a terminal can obtain a MAN over the air and activate itself (L1137-1157).
- **ROSI:** Hamming + CRC, interleaving, soft decision at the base, selective ARQ (L1409-1430). MPAKs go over ROSI; MASC is the terminal serial protocol (L345-350).

---

## 3. Ericsson "Mobitex Transport Protocol 1 (MTP/1)" — [SPEC, layer 4]

File: `docs-txt/MTP_1_Rev_A.txt` (7242 lines, 159 pages). Doc 1914-FAY 107 417 Uen Rev A, 2002-12-17. This is an **end-to-end transport protocol carried inside HPDATA MPAKs**. It has **no physical, link, roaming or registration content**, so it is of low relevance to the "never transmits" symptom. Page N footers can be found with `grep -n "^N (159)"` for even pages (e.g. 56 = L2634, 64 = L3058).

### Section map

| Lines | Section |
|---|---|
| 1-147 | Contents, copyright |
| 148-197 | 1 Introduction |
| 198-414 | 2 Terminology (MAN = "Mobitex subscription number" L257) |
| 415-1567 | 3 Transport service definition (connectionless L598, connection mode L913) |
| 1568-1692 | 4.1-4.2 Protocol general; interface to lower layer: N-DATA, N-COM-STATUS, N-ERROR, **N-DATA-RET (returned MPAK)** L1674-1683 |
| 1693-2637 | 4.3 Procedures (TPDUs L1695, **network time L1753**, timers L1761, connection establishment L1889, release L2075, data transfer L2225) |
| 2638-3061 | **4.4 TPDU encoding; 4.4.1 location in MPAK L2640-2677**; fields L2726; structures L2900 |
| 3062-3084 | 5 Recommended timers (8k network): TWBAK 30 s, TWBDTR 75 s, TI 250 s, N=3, window 8 |
| 3085-4025 | 6 State tables |
| 4026-6770 | Appendix A test suite |
| 6771-7242 | Appendix B/C PICS |

### Facts relevant to the radio project

- **MPAK layout** (Fig 14, L2641-2677):
  - Bytes 1-3 = sender MAN, 4-6 = addressee MAN, 7 = flags (traffic state and mailbox flag are "included in the flag field"), 8 = class/type (per the figure's column labels), 9-12 = time (the figure labels "9 … 12" and "protocol id"; the time field "is set when the packet reaches the first node in the network", L1754-1756), 13 = start of data.
  - "A TPDU is sent as an HPDATA-type MPAK … in the data section of the MPAK, starting at byte 13."
  - HPDATA protocol id for MTP/1 = **003** (L2676).
  - The exact column boundaries in the figure are garbled by pdftotext. Read with BH L130-132 (8-byte header).
- **Bit numbering convention:** "The bits of each byte are numbered from 1 to 8, where 1 is the least significant bit" (L2688-2689). This is relevant to interpreting "bit 2" in BH (C1).
- A returned MPAK carries a traffic state other than OK (L2667-2668).

---

## 4. olleB, "Mobitex security issues" (Black Hat USA 2008) — [THIRD-PARTY]

File: `docs-txt/BH_US_08_OlleB_Mobitex_security_issues.txt` (270 lines, 7 pages, toolcrypt.org v1.1 2008/06). It builds on the 1997 Usenet post, which is the MOBITEX.TXT source (L27-33, L250-251), and documents ROSI layer 2. The author also wrote a sound-card Mobitex monitor (L174-179, L263). See also MobyMon below; its authorship is not asserted here.

### Section map

| Lines | Page | Section |
|---|---|---|
| 1-25 | 1 | Title, introduction |
| 27-36 | 1 | Previous work |
| 38-51 | 1 | Stack; **Layer 1** |
| 53-103 | 1-2 | **Layer 2 (ROSI)**: Fig. 1 first block (L68-76), **Table 1 frame types (L81-103)** |
| 106-120 | 3 | **Access mechanism (FRI/TST/ABD), ACK/NACK, REB/RES, SVP, AKT** |
| 122-143 | 3 | Layer 3 MPAK; PSUBCOM table |
| 149-179 | 4 | Confidentiality |
| 181-210 | 4-5 | **Integrity/authentication: ESN, DIE** |
| 212-226 | 5 | Availability |
| 228-243 | 5 | Conclusions; future work (SDR base station) |
| 245-270 | 6 | Bibliography |

### Facts

- **Layer 1** (L45-51):
  - 8 kbaud GMSK with bit scrambling.
  - Each frame is preceded by a frame header containing "the base station ID and 4 flag bits encoded as two octets with a (12,8) hamming code".
  - "**If bit 2 in the flag field is set, then the frame header is a 'roaming header' transmitted by base stations as a channel marker to aid mobile stations searching for an active channel. This 'roaming header' is not followed by an actual ROSI frame.**"
  - Frames are "one or more blocks of 18 data bytes + 16 bit CRC encoded using a (12,8) hamming code and interleaved".
- **ROSI first block** (L54-63, Fig. 1 L68-76):
  - Bytes 0-2 = destination MAN (or group).
  - Byte 3 = **3-bit flag field + 5-bit frame type**.
  - Byte 4 = "BILB" (bytes in last block) + sequence number, which is "type specific … Exceptions to this are the **SVP, FRI and TST** channel management frames which use byte 4 for other purposes".
  - Byte 5 = block count. Bytes 6-17 = type-dependent payload.
  - The figure's nibble split for byte 4 (BILB vs Seq) is not given numerically in the text.
- **Table 1 ROSI frame types** (L81-103):

| Type | Value | Description |
|---|---|---|
| MRM | 0x01 | Mobitex packet (MPAK) |
| ACK | 0x02 | Acknowledgement |
| NACK | 0x03 | Negative ack |
| REB | 0x04 | Request re-send of selected blocks |
| RES | 0x05 | Re-send of selected blocks |
| **ABD** | **0x06** | **Access request for data traffic** |
| ABT | 0x07 | Access request, voice (deprecated, from 1200 baud Mobitex) |
| ABL | 0x08 | Access request, emergency |
| **ATD** | **0x09** | **Access granted for data traffic** |
| ATT | 0x0a | Access granted, voice |
| ATL | 0x0b | Access granted, emergency |
| BKD | 0x0c | Change channel for data |
| BKT | 0x0d | Change channel for voice |
| **FRI** | **0x0e** | **Channel free marker** |
| **SVP** | **0x0f** | **Sweep frame (network parameters)** |
| **TST** | **0x10** | **Silence order (channel reservation)** |
| AKT | 0x11 | Activity check |
| NAT | 0x12 | Access not granted, voice |
| BBT | 0x13 | Change base station, voice |

  (The colour coding of deprecated entries was lost in the text conversion.)

- **Access** (L106-120):
  - "reserve-slotted ALOHA … the base station sends a FRI frame indicating it is ready to receive traffic from mobile stations in a number of time slots. Mobile stations can then choose a time slot at random and send a frame upstream. The base station can revoke the FRI status at any time by sending a silence order (TST) frame … Should a mobile station need to send a large frame … it can reserve time … by sending an access request (ABD) frame with information about the size."
  - SVP broadcasts "network parameters such as adjacent channels and signal threshold values".
  - AKT is the base checking whether a mobile is active; the mobile answers with ACK.
- **MPAK header** (L130-133): sender MAN, destination MAN, 8 bits flags, packet class + type in 8 bits = 8 bytes. A SENDLIST flag (bit 3) inserts a 22-byte address list.
- **ESN / registration** (L187-194):
  - "The MAN address of a particular subscriber is tied to the ESN of the mobile terminal … the ESN is … just sent in DTESERV packets (**ACTIVE, ROAM, ESNINFO**, etc.) as an authenticating token. No protections against replay … If the base station receives an invalid authentication token or the mobile station doesn't respond to ESN queries, the base station will send a 'DIE' DTESERV packet to the mobile station. The mobile station should then immediately go off the air."
  - Personal subscriptions use an 8-character clear-text password.
- **Spoofing:** a spoofed base can make a terminal "choose" your channel (L221-223). Future work suggests an SDR (USRP) base station (L236-238).

---

## 5. MOBITEX.TXT — 1997 Usenet post plus DOS C decoder — [THIRD-PARTY]

File: `<mobitex project>/mobitex/MOBITEX.TXT` (1367 lines). Anonymous rec.radio.scanner post (BH ref [2], 14 Mar 1997). It contains prose (L1-740) and a C program (L745-1365). The decoder targets **base→mobile, RAM US network** by default.

### Section map

| Lines | Content |
|---|---|
| 1-55 | TOC, intro |
| 56-109 | Section 2: quote of RAM white paper (ROSI: 8000 bps GMSK, 56-bit header, 20-byte blocks, 12×20 interleave, scramble) |
| 110-158 | Glossary: ALOHA, GMSK, **scrambler (L122-140)**, **frame header (L142-158)** |
| 160-190 | Data block processing; example block (L178) |
| 191-241 | Pointers (MX909, Khan SPIE 1995); **first-block layout L202-220**; ESN (L230-233) |
| 251-288 | **Section 3: US RAM frequencies** |
| 289-419 | Rants (no technical content) |
| 420-586 | Scanner interface; L433-481 non-Mobitex Motorola trunking (ignore) |
| 587-740 | Program usage and options (frame sync, bit sync, RN mode L671-677) |
| 745-783 | Globals / defaults (**L766-772**) |
| 785-863 | DOS ISR / UART / timer |
| 865-934 | **Hamming (12,8) FEC: matrix L871, `blert()` L902-934** |
| 936-960 | **Scrambler `bs()`** |
| 962-985 | **CRC `crc()`** |
| 988-1074 | **Block decode `barfrog()`**: deinterleave, FEC, CRC |
| 1076-1169 | **Frame sync / header `frame_sync()`** |
| 1171-1204 | Clock tracking |
| 1206-1365 | Help text, main |

### Physical layer facts

- **Bit rate:** 8000 baud (L72, L492, L768). GMSK (L117-120).
- **Bit sync:** "first two bytes are bit sync: **CCCC for the base and 3333 for the mobiles**" (L143-144, L642-647). Default `btsync=0xCCCC` (L767).
- **Frame sync:** "next two bytes are a system specific frame sync. **For RAM this will be B433**" (L145-146). Default `frsync=0xB433` (L766, L640).
- **Header** (L147-151):
  - Two control bytes plus one FEC byte. "FOR ram the first part gives system ID, the latter part is a status. When Bits 1 and 2 of the second control byte are zero then data blocks will follow."
  - Code (L1110-1125): after 32 sync bits matched (≤1 bit error with CFS, L1099-1103), 24 more bits are taken. Order on air: **ctrl1(8) ctrl2(8) FEC1(4) FEC2(4)**, MSB first. Each control byte is checked as a 12-bit (data<<4 \| fec) word.
  - RAM data-follows test: `if ((cb2 & 0x60) == 0) nbc = 1440;` (L1144). This is data mask 0x06 of control byte 2. See C1.
  - "The frame sync is not necessarily followed by any data" (L158).
- **Hamming (12,8):** parity masks `h3=0xEC, h2=0xD3, h1=0xBA, h0=0x75` (L871). fec bit k = parity(data & hk); the syndrome locates a single error (L908-930). The authors warn the FEC check alone is unreliable (L899-901).
- **Interleave** (L1004-1011): received bit index `k = j*20 + i` maps to codeword i (0..19), codeword bit j (0..11, MSB first). The first 20 bits on air are the MSBs of all 20 codewords.
- **Scrambler** (L944-960):
  - `rs = 0x1E` at reset. Each bit: `ud = (rs&1) ^ ((rs>>4)&1); rs >>= 1; if (ud) rs ^= 0x100;`. The output bit `ud` is XORed with the received bit.
  - It is reset once after each frame header (L1147) and runs continuously over all following blocks (L1153).
  - It is applied **before** deinterleaving, on the raw on-air bit order.
  - Prose: "9 stage shift register … taps on the fifth and ninth stages initialized at the start of the first data block" (L125-127).
- **CRC** (L962-985, L1016-1029):
  - Data bytes 0-17 are fed LSB first. State `sr` starts at 0xF8E7, and the accumulator `cr` starts at 0x2A5D. For each 1-bit, `cr ^= sr`. Then `sr = (sr<<1) ^ (sr&0x8000 ? 0x0811 : 0)`.
  - The received CRC is bytes 18-19, big-endian (`crcc = (crcc<<8) ^ byte`).
  - **Verified here:** this reproduces `A73B` for the example block at L178.
  - A block is accepted if the CRC matches **or** FEC errors < 15 (L1042).
- **Block length:** 240 bits. After a good block the decoder keeps looking for more (L1156-1159). The frame length is not read from byte 5.
- **Polarity:** this depends on the receiver (`/BI` option, L666-669, L576-577). There is no absolute mark/space polarity statement.

### Link / network facts

- **First block** (L202-220, from Khan SPIE 1995, numbered 1-based):
  - Bytes 1-3 = destination MAN; 4 = "Frame ID"; 5 = sequence number; 6 = number of data blocks. "The above 6 bytes are part of the Mobitex standard."
  - "Specific to the RAM network layer": 7-9 sender MAN, 10-12 addressee MAN, 13 "State Flag", 14-18 "Packet ID", 19-20 CRC. See C7.
- "Status message will appear as single data blocks (at least for the RAM network)" (L188-189).
- **ESN:** "each device that works on the RAM network has its own serial number in addition its mobitex access number. This serial number is verified every time the mobile logs on to RAM" (L230-233).
- ALOHA, as the post describes it: a mobile expects an ACK; if none arrives, it waits a random period and retries (L112-115).

### US network facts

- RAM holds "at least one block of 10 individual frequencies somewhere in the **935-940 MHz (Base) / 896-901 MHz (Portable)** band (with **12.5 kHz** channel spacing)" (L262-265). This implies a 39 MHz duplex offset, consistent with syspres L700-701.
- Idle channel: "The transmitter is always on. When the channel is idle there will be a background information burst transmitted roughly every half second or second … Between packets the carrier will be unmodulated" (L267-273).
  - This conflicts with team TX_IMPROVEMENTS L10 ("0x55 idle fill" from the IQ capture). The two may be different networks or different eras, or a scanner discriminator may make an alternating-bit carrier sound "unmodulated". Unresolved.

---

## 6. MobyMon (third-party live decoder, Windows MFC) — [THIRD-PARTY]

**What it is:** "MobyMon" is a Visual C++ (MFC) live decoder from about 1997-98 (`readme.md:1-5`; help file `mobymon.rtf`, ©1998).
- It drives an external 8751-microcontroller modem (Ian Wraith's firmware, **not in the repo**) fed from a scanner discriminator.
- **Bit sync, frame-sync search and head extraction happen in the modem firmware.** The PC receives bytes over RS-232 at 19200 8N1 (`mobymonView.cpp:497-505`).
- There are therefore **no CCCC/3333 constants in the code**. The help file only says the base and mobile bit syncs differ.
- It was written against real networks: RAM UK, RAM USA and Telenor. Its site table is Telenor's.
- Line numbers below are from `mobymon.cpp` unless stated otherwise. A dedicated pass produced the catalog. The key cites were spot-checked here: L805-809, L1105-1145, L1214-1249, L1286-1311, L3317-3330, L3690-3694, L4184-4191.

### File and function map

| File / lines | Content |
|---|---|
| `mobymon.cpp` (15201 lines), class `moby` | All decoding |
| 470-518, 659-697 | Modem link: "TUMBLER"/"VALID" handshake; 0xA0 = head follows, 0xB0 = frame follows (L688-690) |
| 700-956 | `head()`: frame head, Hamming check, network table (L805-809), Telenor site table (L812-941) |
| 959-1283 | `mpak()`: link header plus MPAK header, frame-type dispatch (L1252-1282), packet dispatch (L1186-1249) |
| 1286-1311 | `scramble_sequence()` |
| 1314-1390 / 1394-1782 / 1785-1869 | Hamming syndrome / per-block check of 18 codewords / single-bit correction |
| 1872-2688 | `block()`: reads 1-70 blocks; block count from byte 5 (L1881) |
| 2691-3010 | `scramble()`: descramble then deinterleave |
| 3043-3201 | `display_stub()`: MAN, special addresses, traffic state, RE flag |
| 3257-3283 | `small_frame()`: ACK/NAK/RES/ATD/ATT/ATL/AKT/AAT |
| 3286-3406 | `fri()` |
| 3409-3515 | `bkd()` |
| 3518-4256 | `svp()`: types 1 and 2 |
| 4259-4333 / 4336-4386 / 4389-4427 | `reb()` / `abx()` (ABD, ABL) / `tst()` |
| 5149-5421, 6798-8825 | DTESERV handlers (ESNREQ, ESNINFO, INFO, LOGINREQ … FLEXLIST) |
| 15195-15202 | `euro_calc`: f = 380.0 + ch × 0.0125 MHz (European 400 MHz plan) |
| `mobymonView.cpp` 447-612 | Connect: sends `'B'` (monitor base) or `'M'` (monitor mobiles), L550-559 |

### Physical layer

- **Frame head** = 0xA0 followed by 5 bytes (L700-794):
  - b0-b1 = the 16-bit "system" word, which is the frame sync / network ID. It has **no FEC**.
  - b2 bits 7..2 = **base** (6 bits).
  - b2 bits 1..0 plus b3 bits 7..4 = **area** (6 bits).
  - b3 bits 3..0 = **not decoded** (these are the 4 control flags).
  - b4 = Hamming parity: high nibble for b2, low nibble for b3 (L713-741).
  - This agrees with Parsa, BH and the real IQ header (base 2, area 40).
- **Network IDs** (L805-809, verified): 41719 = **0xA2F7 "RAM (UK)"**; 46131 = **0xB433 "RAM (USA)"**; 60304 = **0xEB90 "Telenor Mobil"**. This independently confirms MOBITEX.TXT's B433 for the US.
- **Hamming:** syndrome masks 0xEC8, 0xD34, 0xBA2, 0x751 (L1314-1390), the same parity matrix as MOBITEX.TXT (0xEC/0xD3/0xBA/0x75). The correction table in `fec_correct` is bit-reversed relative to the syndrome (subagent finding; correction is off by default, L289).
- **Scrambler** (L1286-1311, verified):
  - A 9-stage LFSR with all-ones seed. Output `stage[9]`, feedback `stage[5]^stage[9]`, period 511.
  - It restarts at each frame (L1876) and runs continuously across that frame's blocks (L2970-2980). Blocks only, never the head.
  - **Verified here: it yields the bit-identical sequence to MOBITEX.TXT's `bs()` with seed 0x1E** (first bits `111111111000001111011111000101…`, offset 0). AGREE.
- **Interleave:** 20 codewords × 12 bits. Bit k of all 20 codewords is sent consecutively, and descrambling comes before deinterleaving (L2982-3008). This agrees with MOBITEX.TXT.
- **CRC: not implemented.** The "bad CRC" strings (L2669, L5546) actually report Hamming failures. MobyMon gives no CRC evidence.

### Link frame header (block 0, bytes 0-5; L976-1106)

| Byte | Bits | MobyMon field |
|---|---|---|
| 0-2 | | MAN (special values: 1 = "the Network", 2-6 and 8-20 = external networks, 7 = "All Terminals"; L3051-3056) |
| 3 | 7 | **RE**, "requires a response to this link layer frame" (help; L3101) |
| 3 | 6..5 | MRM: high bits of "valid bytes in last octet". **FRI: FFG** (0 Alert, 1 Alert+Data, 2 Alert+Speech, 3 Alert+Speech+Data) |
| 3 | 4..0 | Frame type |
| 4 | 7..4 | MRM: low bits of the last-octet byte count. FRI/SVP/TST: bits 7..5 = **priority group** (0 = 1N, 1 = 1R, 2 = 2N, … 7 = 4R; L3306-3313) |
| 4 | 3..0 | Sequence number (L1099-1104) |
| 5 | | Block count (ABD/ABL also read it as NUMRET) |

**Frame types handled** (L1252-1282): 1 MRM, 2 ACK, 3 NAK, 4 REB, 5 RES, 6 ABD, 8 ABL, 9 ATD, 10 ATT, 11 ATL, 12 BKD, 14 FRI, 15 SVP, 16 TST, 17 AKT, 21 AAT.
- This matches BH Table 1. AAT = 21 is an extra, not in BH.
- ATD, ATT, ATL, AKT and AAT are header-only, with no fields decoded.

### Per-frame layouts

- **FRI (14), L3286-3406.** Byte 6 RAND_SLOTS, byte 7 FREE_SLOTS, byte 8 MAX_ACCESS, byte 9 SLOT_LENGTH, byte 10 MAX_SPEECH. Raw values, with no units. Byte 4 b4..0 is a "mask" that is never decoded (L3315).
- **SVP (15), L3518-4256.** The subtype is byte 6.
  - **Type 1:** byte 7 TXPOW (dB); byte 8 bit 0 RSSI_PROC (1 = continuous, 0 = frame); byte 9 RSSI_PERIOD × 20 ms; byte 10 TIME_TO_NEXT; byte 11 MAX_REP; byte 12 BASEST; byte 13 SCAN_TIME × 100 ms; bytes 14/15/16 BAD/GOOD/BETTER_BASE (dBµV); byte 17 not decoded.
  - Type 1 channel list: blk1 byte 0 = channel count, blk1 byte 1 not decoded, then 16-bit UPFREQ/DOFREQ pairs (4 per block).
  - The neighbour list is **not used when system = B433**: "Don't do this if in the USA as they use the 900 MHz band" (L3692-3693).
  - **Type 2:** byte 7 CHATYP. 1 = "Local system channel opened", 2 = "Not used", 3 = "Local system channel closed", **4 = "Access channel opened", 5 = "Access channel closed"** (L4186-4190). Bytes 8-9 UPFREQ, bytes 10-11 DOFREQ.
  - **Only types 1 and 2 are known to MobyMon.**
- **BKD (12):** bytes 6-7 BKDFL, 8-9 UPFREQ, 10-11 DOFREQ, 12 TIMEOUT (L3409-3515).
- **REB (4):** bytes 6-17 form a block bitmap (L4259-4333).
- **ABD (6) / ABL (8):** byte 4 = BLOCK N (all 8 bits), byte 5 = NUMRET (L4336-4386).
- **TST (16):** only the priority group is decoded (L4389-4427).

### MPAK header (block 0 from byte 6; L1031-1145, verified)

| Block byte | Field |
|---|---|
| 6-8 | Sender MAN |
| 9-11 | Addressee MAN |
| 12 b7..5 | Traffic state (0 OK, 1 FROM_MAIL, 2 IN_MAIL, 3 NO_TRANSFER, 4 ILLEGAL, 5 CONGEST, 6 ERROR, 7 BUSY) |
| 12 b4 | If set, the MRM is dropped (meaning unknown) |
| 12 b2 | Multi-address list follows |
| 13 b7..6 | **Class**: 0 PSUBCOM, 1 PSOSCOM, 2 CSUBCOM, 3 DTESERV |
| 13 b5 | EXTERN_F |
| 13 b4..0 | **Type** |
| 14-16 | 24-bit timestamp (minutes since 1984) for many types |

- **PSUBCOM:** 1 TEXT, 2 DATA, 3 STATUS, **4 HPDATA, whose protocol id is at byte 17** (3 = MTP/1, 4 = Messaging, 127 = RNM; L4470-4486).
- **DTESERV type codes** (L1228-1249, verified):

| Code | Name | Fields |
|---|---|---|
| 1 | LOGINREQ | MAN at bytes 14-16; 8 × 7-bit password characters |
| 2 | LOGINGRA | |
| 3 | LOGINREF | |
| 4 | LOGOUT | |
| 5 | LOGOUTORD | |
| **6** | **BORN** | 32-bit value at bytes 14-17 |
| **7** | **ACTIVE** | 32-bit value at bytes 14-17 |
| 8 | INACTIVE | |
| **9** | **DIE** | |
| 10 | LIVE | |
| 11 | ROAMORD | |
| **12** | **ROAM** | 32-bit value at bytes 14-17 |
| 13 | VICESOSRX | |
| 14 | SOSRX | |
| 15 | GROUPLIST | |
| 16 | FLEXREQ | |
| 17 | FLEXLIST | |
| 18 | INFOREQ | |
| 19 | INFO | terminal type, duplex/simplex, power, **switch time**, channel class, duplex spacing |
| 20 | TIME | |
| 21 | **AREALIST** | 64-bit area bitmap. Command 0 with no valid areas = "Mobile must not operate in any area or roam to any base station" (L7675-7690) |
| 22 | ESNREQ | |
| **23** | **ESNINFO** | 32-bit ESN at bytes 14-17 |

  The 32-bit field in BORN/ACTIVE/ROAM is printed as hex. BH L187-190 says the ESN travels in ACTIVE/ROAM, so this field is plausibly the ESN, though MobyMon does not name it.

### Timing and direction

- There is no slot length, ALOHA algorithm or response-delay logic.
- Direction is set only by the modem mode (`'B'`/`'M'`). The same parser handles both directions.
- No US frequency mapping exists (`euro_calc` is skipped for B433).

---

## 7. Team notes — **[UNVERIFIED TEAM]** (listed, not analysed in depth)

These are the team's own documents. Their **interpretations are not ground truth**. Only the raw byte dumps in the IQ analysis count as real evidence, and even those come from the team's own decoder.

### 7.1 `<mobitex project>/MOBITEX_IQ_DECODE_ANALYSIS.md` (270 lines)

This is a decode of `captures/Mobitex-8000 LQ IQ.wav` (48 kHz IQ, 27.3 s, single downlink frequency).

| Lines | Content |
|---|---|
| 1-17 | Decoder params (8000 Bd, dev 2000 Hz, scrambling on, "FrameSync index 6", BitSync CCCC); header codewords CW1=0A8, CW2=0CE/4C7/2C8 |
| 19-90 | Frame timeline |
| 92-104 | Inter-frame fill: "alternating 01010101 (0x55) idle fill — proven by raw bit dump", then CCCC |
| 106-112 | Counts: FRI 33, flags=2 18, data 46 |
| 113-128 | SVP6 raw: `00 00 00 0F 18 01 06 28 27 28 3C 03 00 0F/01 00 00 00 00` |
| 130-147 | SVP1 raw: `00 00 00 0F 18 01 01 00 01 05 09 03 00 05 09 09 05 00` |
| 149-168 | SVP3 raw, 3 blocks (neighbour channel pairs 0A40/0C70 …) |
| 170-180 | **FRI raw: `00 00 00 6E 18 01 05 05 01 11 00 00 00 00 00 00 00 01`** |
| 182-196 | byte3=0x09 frames: `<MAN> 09 00 01 00…` (team label "ATL") |
| 198-214 | ACK `<MAN> 02 xx 01`, NACK `<MAN> 03 0C 01` |
| 216-252 | MRM raw: `30 DA 59 81 60 02 \| 30 D4 64 30 DA 59 00 02 B5 CA 8B 4D 27 00 01 00 5A 01` |
| 254-271 | CRC-failed frames; raw log path (now missing) |

**What the raw bytes show:**

- **Header:** base 2 / area 40 with flags 0, 2 and 4. The Hamming check against MOBITEX.TXT passes (verified here).
- **Frame type codes** match BH Table 1: 0x0E FRI, 0x0F SVP, 0x01 MRM, 0x02 ACK, 0x03 NACK, 0x09 ATD.
- **Destination MAN:** all-zero for broadcast FRI/SVP frames.
- **Byte 3 top bits:** set in FRI (0x6E) and MRM (0x81).
- **Byte 4:** 0x18 in all FRI/SVP frames.
- **Byte 5:** the block count (1 for FRI and single-block frames, 3 for SVP3, 2 for MRM).

The team's field names (SlotLength, FreeSlots, RandSlots, CycleTime, etc.) are **interpretations**, partly attributed to "PDW". Caveats C3, C4, C7, C8 and C9 apply.

### 7.2 `<mobitex project>/MOBITEX_TX_IMPROVEMENTS.md` (197 lines)

This is the team's to-do list comparing their TX (`mobitex.c`/`dsp.c`) with the IQ capture.

- L6-12: "already fixed" (0x55 idle fill, FRI flags=4, "Silence" flags=2).
- L14-170: ten items, covering preamble length, FRI fields (citing PDW `GetLinkControlInfo`, L34-58), FRI layout, SVP1/SVP3/SVP6, silence timing (L125-144), MRM retransmit, ATL duplicate, ACK seq.
- L172-197: priorities and "what our TX gets right".
- **Unverified.** In particular, the "Silence" naming of flags=2 headers (see C2) and the BytesLast/seq split (see C4).

---

## 8. Not covered here

These files in `docs-txt/` belong to other catalog files: `mis_open.txt` (MIS open version), `MASC_Guide.txt` / `MOBITEX_MASC_Guide.txt`, and `MobiOne_userguide_revB.txt`. Several open questions above should be checked against MIS: the class/type bit split (C7), DTESERV codes, and battery-saving SVP fields.

## MX909A GMSK modem datasheet (MX-COM, 2001, doc 20480134.005) — [SPEC, chip vendor]

`docs/MX909A.pdf`. The data pump that does Mobitex framing in hardware; its section 4.3.2 and 4.5 are the only
published statement of the block coding we have found. All of it agrees with the base (checked 2026-12-15):

| item | datasheet | the base |
|---|---|---|
| frame head | 2 bytes bit sync (1100110011001100 from the base, 0011001100110011 from a mobile), 2 bytes frame sync (system specific), 2 control bytes, 1 byte FEC (4 bits per control byte); MSB first; not interleaved, not scrambled | same |
| data block | 18 data bytes, 2 CRC bytes, 4 FEC bits per byte: 240 bits, interleaved then scrambled; 0 to 32 blocks | same |
| CRC | x^16 + x^12 + x^5 + 1 (CRC-CCITT, X.25): register all 1s, octet by octet from the least significant bit, inverted, sent MSB first | `frame.c` computes exactly this (equal on 200 random blocks) |
| FEC | H matrix rows 11101100, 11010011, 10111010, 01110101 plus identity; even parity; example 00101100 -> 1000 | same rows (`MOBITEX_FEC_H3..H0`), same example result |
| interleaving | the 20 x 12 bit matrix read column by column (Figure 13) | `interleave()` in frame.c |
| scrambler | 9-bit shift register, outputs of stages 5 and 9 XORed and fed back (511-bit sequence), initialised at the start of the first data block of every frame | same register; the sequence starts with nine 1s |

It says nothing about the meaning of the control bytes (the base ID, area ID and control flags).
