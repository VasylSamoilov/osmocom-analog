# 01 - MIS (Mobitex Interface Specification, Open version), catalog

Source: `<mobitex project>/mobitex/mis_open.txt` (26,648 lines; it is the `pdftotext -layout` output of
`mis_open.pdf`, 690 pages, and line numbers match the PDF text extraction one-to-one). Ericsson, (c) 2002, mostly Rev B, dated 2002-06-04.

The facts below come only from this document, with line numbers (`L1234`). Quotes are verbatim, except that
words in the shifted font have been decoded (chr(ord(c)+29)). **Decoding traps found while reading** (for anyone re-checking):

- In the shifted font, `127` = **NOT** ("shall 127 apply" = "shall NOT apply", e.g. L10791, L10823, L10893, L10902, L21376), `02;` = MOX, `50` = RM.
- In the Table 4.6 legend (L10114-10120), `$` = A, `'$` = DA, `;` = X, `% 0` = B M, `5` = R.
- The text mixes shifted digits with plain ones. A mechanical pass printed every cited line that contains a digit from the raw file and compared it with this catalog. The PA01 example and the section 9.2 figures were also checked against the PDF page images (PDF pp. 622, 90-93).

---

## 0. THE MOST IMPORTANT FINDING: the radio protocol is NOT in this document

- L742-746: "Open Version: This is a subset of the full version mainly intended for application developers. **The radio
  protocol specific parts have been omitted in this version.**"
- The parts that are missing, as named by the document itself (L845-854): "**Mobile Terminal Requirements**: The link layer and physical
  layer of the radio protocol for mobile terminals are defined in this part. Descriptions of the frame structures,
  dialogue sequences, roaming, modulation and coding can be found here. Requirements for radio transceivers ... plus
  additional requirements for battery saving functions."
- The file holds 19 "Document Number" title pages. They cover chapters 1-9, 11-13, 22, 23 and 24. Chapter 10 and chapters 14-21 are absent
  (the jump from ch.13 at L20148 to ch.22 at L20367). The PDF has the same content (690 pages, same 19 title pages).
- **Consequences.** This file does NOT contain the following:
  - the octet/bit layouts of `<SVP1..6>`, `<FRI>`, `<ABD>`/`<ATD>`/`<ABT>`/`<ABL>`, `<ACK>`, NACK, `<REB>`, `<MRM>`, `<BKD>` or Silence;
  - the full frame-head layout, bit sync, FEC/interleaving/scrambling, CRC or modulation;
  - the repetition algorithm (factor "f"), the roaming algorithm (normal/quick scan rules), the battery-saving protocol (SVP6 timing), or transceiver timing.
  It only gives fragments of these (listed in sections 2-4 and 9) and refers to the missing chapters many times (dangling refs in section 11).

---

## (a) Document map (line ranges in mis_open.txt)

| Lines | Chapter / part | One-line summary |
|---|---|---|
| 1-637 | Front matter and combined table of contents | TOC of all parts (L1-620). |
| 638-1313 | 1. MIS Overview (1551-CNH160 013) | MIS organisation, Full vs Open version (L736-746), description of parts (L776-877), reader's guide (L1046-1290). |
| 1314-1607 | 2. Terminology (0033-CNH160 011) | Mobile/portable terminal, radio modem, system terms, abbreviations (BAS, MOB, MOX, MHX, NCC...). |
| 1608-1805 | 3. References (1551-CNH160 012) | CCITT, other international standards, national radio regulations (titles only). |
| 1806-3376 | 4. Mobitex System Description (1551-CNH160 014) | Subscriptions, services, ESN (L2294), inter-network traffic and frame sync (L2309-2324), traffic areas (L2334-2366), network hierarchy, routing, activate/inactivate (L2658-2675), radio terminals (L2818-2952), **9. Radio path: frequencies, channel usage, frame structure, basic rules, message repetitions, slotted ALOHA, Silence, fleet division, system signalling, battery saving (L2962-3354)**. |
| 3377-4758 | 5. Application Services (1551-CNH160 015) | Addressing, status, POSACK, personal subscriptions, network messages, manual activation (L4059-4078), flow control, Network ID number (L4105-4132), Area ID (L4142-4173), channel lists (L4183-4202), BIC (L4205-4281), mobile location, HGA, OAA (L4510-4678), HP-data (L4679+). |
| 4759-6932 | 6. Network Operator Info: **Mobitex 400 networks** (1551-COH201 111) | Generic 400 MHz operator requirements: Network ID table of 18 sync patterns (L5261-5301), names (L5311-5332), area ID, ESN, FBI=5, activation **delay** 30-45 s (L5660-5695), storage, scanning. Appendices A-G per operator (L6151-6850). |
| 6933-8642 | 6. Network Operator Info: **Mobitex 800 networks** (1551-COH901 160): China (BSN), Hong Kong (TDL) | Same structure. Sync table (L7445-7484), FBI=0 (L7624), activation table 4.5 (L7913-7953), BIC_TIME (L7989-8002), **typical parameter table 4.6 incl. `<FRI>` defaults (L8211-8285)**, lists of channels, FBI roaming. Appendices A (BSN, L8489) and B (TDL, L8578). |
| 8643-8698 | 6. Mobitex 900: Asia, South Korea (1551-COH201 113) | Contact address only. |
| 8699-12276 | 6. **Mobitex 900: North America, USA (Cingular Wireless; the Cantel appendix calls the B433 network "Bell South Wireless Data, U.S.", L11578) + Canada (Cantel appendix)** (1551-COH201 110) | **Most relevant chapter.** Network ID B433 (L9116-9160), operator name RMDUS, joint traffic, area ID, ESN/MSN (L9289-9377), FBI=4, TTI 3/4, channel plan and tables (L9453-9744), output power and TXPOW (L9779-9834), MASC error codes (L9996-10064), **activation table 4.6 / BIC_TIME (L10074-10167)**, parameter storage (L10218-10372), **typical network parameter table 4.7 (L10453-10507)**, channel lists (L10517-10573), TX-inhibit roaming (L10598-10613), roam signal rule (L10623-10635), FBI priority roaming (L10638-10960), design/env requirements, OAA, Mobile Location Code. Cantel appendix: L11495-12276 (Network ID table A.2 L11570-11581, params L11912-12056). |
| 12277-12400 | 6. Mobitex 900: South America (Brazil, Chile, Venezuela) (1551-COH201 112) | Contact addresses only. |
| 12401-14162 | 7. Network Layer, General (1056-CNH160 017) | MAN plan (L12584-12597), packet classes, DTESERV list (L12682-12754), **MPAK structure and common component bit layout (L12778-13282)**, protocol, **activation/inactivation (L13341-13385)**, mailbox, POSACK, traffic states, buffers, **ESN check (L13935-13957)**, **switching network (L13970-13994)**, packets a mobile must handle (L14004-14059), parameters stored at power-off (L14069-14122), parameters passed to link layer (L14132-14139). |
| 14163-17862 | 8. Network Layer, Packet Formats (1056-CNH160 018) | Common fields (MAN, protocol id, time, L14302-14420), PSUBCOM formats (L14439-15376), **DTESERV formats: LOGIN* (L15380-15802), BORN L15803, ACTIVE L15942, INACTIVE L16042, DIE L16115, LIVE L16209, ROAMORD L16283, ROAM L16338, GROUPLIST L16426, FLEXREQ L16529, FLEXLIST L16595, INFOREQ L16697, INFO L16752, TIME L16930, AREALIST L17003, ESNREQ L17142, ESNINFO L17197, MODE L17277, APPLICATION OPTIONS L17367, LOWPOWER L17468-17850**. |
| 17863-19098 | 9. Network Layer, Dialogues (1056-CNH160 019) | Dialogues: activation 7.x (L18651-18718), inactivation (L18728), DIE/LIVE (L18757-18801), roaming (L18811-18850), GROUPLIST (L18860), etc. |
| 19099-19848 | 11. Fixed Terminal Link Layer, MDOT | Not radio-relevant. |
| 19849-20147 | 12. Fixed Terminal Link Layer, X.25 | Not radio-relevant. |
| 20148-20366 | 13. Fixed Terminal Link Layer, MASC | Not radio-relevant. |
| 20367-25245 | 22. MASC Commands (1056-CNH160 036) | DTE-modem commands. Relevant items: FA (RSSI/roam value, FBI params L21232-21391), FB (L21400), FF/FG contact (L21407-21422), FM TX on/off (L21506-21530), FR change Net ID (TX and RX separately, L21621-21640), FY battery mode (L22014-22068), F01 contact status (L22236-22274), QA02 roaming params (L22487-22553), QA03 channel lock (L22563-22686), F! MODE/SKIPNUM (L22689-22800), loss of contact (L23331-23414). **Type-test appendix: P, PA01 (FRI/SVP params), PA02, PA03 (channel lists), PA04 (power), PA05 (RVs), PA06, PA07 (SVP6 params), PA09 (INVALID_LIST), PA10, PA11 (SVP6 sleep), K/KA (L23653-25230)**. |
| 25246-25812 | 23. MASC 1 (1056-CNH160 037) | MASC1 framing (DTE serial link). |
| 25813-26648 | 24. Device Interfaces (1056-CNH160 039) | DTE physical/terminal protocols. |
| (absent) | 10, 14-21: Fixed Terminal Requirements (part), **Mobile Terminal Requirements (General, Physical Layer, Link Layer, Battery Saving Protocol, Transceiver Equipment, Measurement Methods, Logical description)** | Omitted from the Open version (L742-746). |

---

## (b) Per-topic facts

### 1. Physical layer / frame head (fragments only)

- **General frame structure.** L3061-3063: "A message is sent in a frame with the following general structure: Frame header | Primary block | Following block #n".
- **Contents of the frame header.** L3069-3072: "The frame header is included in the frame by the physical layer in order to establish synchronization. It includes the network identification (i.e the frame synchronization), the base identification number, the area identification code and a set of control flags."
- **Blocks.** L3074-3080: "the frames are divided into blocks where each block is coded. The primary block contains control information and the address of the mobile terminal. The network layer information is put in the following blocks".
- **Bit rate.** L3055: "8000 bps radio data transmission speed is used".
- **Network ID = frame sync.** It is 16 bits, at **bits 17-32 of the frame head**.
  - L9118-9121: "specified in a 16-bit frame synchronization pattern (also called the network identification number) in the frame head in the physical layer of the radio protocol (bits 17 - 32)".
  - The same statement appears at L5177-5180 (400 MHz) and L7359-7362 (800 MHz).
- **Area ID is at bits 39-44 of the frame head.**
  - L9249-9251: "The area identification number is a part of the frame head in the physical layer (bits 39-44)". Same at L5337-5338.
  - It is 6 bits, so there are 64 areas (L2352-2354).
- **Base ID.** Its bit position in the frame head is NOT given in this document. Its width can be inferred only from the MASC encodings in section 9 (6 bits: bits 6-11 of CURRENT_BASE).
- **Frame-head bits 1-16, bits 33-38 and bits 45 onward** are not described anywhere in this file.
- **Base selection.** L3106-3110: "The radio base station is only addressed in the frame header, using the base identification number. The mobile unit determines itself which radio base station is to be addressed when a call is sent. The choice of radio base station is made by monitoring the received signal strength".
- **Frame sync and network selection.** L2311-2324: "The link layer frames ... contain a frame synchronization pattern which also serves as a network identification code ... (no automatic change of network is allowed) ... mobile terminals can only receive roaming signals and other traffic from the network currently selected ... base stations belonging to different networks transmit different frame synchronization patterns."
- **Separate TX and RX Network IDs.** The modem keeps them separately. MASC FR has parameters `XXXX,YYYY`: "XXXX = is new network_ID for mobile tx", "YYYY = is new network_ID for mobile rx" (L21625-21632). All tables list a MOB and a BASE pattern (L9156-9160), identical in every case shown.
- **Scrambling.** PA06 function 11 "Start transmission of scrambling sequence (or pseudo-random sequence pattern as defined in chapter 'Mobile Terminal Requirements, Physical Layer')" (L24614-24617, L24678-24685). The sequence itself is not given.
- **Switch times.** L10238: "Radio transmit/receive switch time (≤ 20 msec)".
  - L10243-10247: "Receive to transmit switching time: The elapsed time from the end of an incoming frame with the response flag set (the last bit reaches the receiver) to the start of data modulation of the reply on the transmitter."
  - This implies a "response flag" exists in some frame. Its position is not given.
  - Cantel: "(20 msec)" (L12011).
- **Receiver sensitivity.** -115 dBm static and -103 dBm fading, for 1% BER or 10% BLER (L11018-11024). L9791: "minimal receiver sensitivity of -115 dBm".

### 2. Network IDs / frame sync patterns (all lists in the doc)

**USA (Cingular Wireless; also called "Bell South Wireless Data, U.S." at L11567-11581), Table 4.1, L9151-9160** (bits 17..32 of the frame head):

| Network | Originator | Bits 17..32 | Hex |
|---|---|---|---|
| Cingular Wireless, U.S. | MOB | 1011010000110011 | **B433** |
| | BASE | 1011010000110011 | **B433** |
| CANTEL, Canada | MOB | 1100010011010111 | C4D7 |
| | BASE | 1100010011010111 | C4D7 |

- The Cantel appendix Table A.2 (L11570-11581) has NID 1 = C4D7 Cantel and NID 2 = B433 "Bell South Wireless Data, U.S.".
- Operator name for the US: **"RMDUS"** (L9174-9175, L10277). The name is an ASCII string of max 8 characters, and "The combination of the operator name and Network ID shall invoke the specific pre-stored DEFAULT_LIST" (L9165-9172).
- Default "Selected network ID (= B433)" (L10323). "minimum number = 4" Network IDs must be stored (L9202, L10276).
- Network IDs are "assigned and administered by MOA" (L9136-9137).

**MOA master list (400 MHz Table 4.1, L5261-5301, and 800 MHz Table 4.1, L7445-7484). The patterns and hex values are identical in both tables. The operator column and the "reserved by MOA" notes appear only in the 400 MHz table; the 800 MHz table names only Beijing Sky Networks (7) and Telecom Digital Ltd. (10).**

| ID | Sync pattern | Hex | Operator (400 table / 800 table) |
|---|---|---|---|
| 1 | 1100010011010111 | C4D7 | ST Mobile Data |
| 2 | 1011010000110011 | B433 | (none listed) |
| 3 | 1010001011110111 | A2F7 | Transcomm, ADT Wireless |
| 4 | 1110101110010000 | EB90 | BASE, RAM Mobile Data Netherlands |
| 5 | 1110111000010110 | EE16 | "(Max 6w output)" |
| 6 | 0100101111001100 | 4BCC | SuperOnline Mobicom |
| 7 | 0011101101001000 | 3B48 | Mowic AB / Beijing Sky Networks |
| 8 | 0101110100001000 | 5D08 | |
| 9 | 0001010001101111 | 146F | |
| 10 | 0001000111101001 | 11E9 | / Telecom Digital Ltd. |
| 11 | 1110101100100011 | EB23 | reserved by MOA |
| 12 | 1110111101000101 | EF45 | reserved by MOA |
| 13 | 0000100111010111 | 09D7 | reserved by MOA |
| 14 | 0110100001110111 | 6877 | reserved by MOA |
| 15 | 0001010011011100 | 14DC | reserved by MOA |
| 16 | 0001000010111010 | 10BA | reserved by MOA |
| 17 | 1111011000101000 | F628 | reserved by MOA |
| 18 | 1001011110001000 | 9788 | reserved by MOA |

**Per-operator appendices (Network Operator Information):**

| Operator / line | Net ID | FBI | RSSI proc / period | Scan time | Max_Rep | TxAdj | Rej. timer / Max rej | f | Cycle time | Delay after loss | Prio | Nominal power N/BS | Good/Bad/Better (Normal; BS) | Power-on delay |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| RAM Belgium/NL (L6151-6205) | "EB90" hex, **but the bin line is 1100010011010111 (=C4D7)** (L6167-6168) | 5 | Cont / 100 ms | 1500 ms | 3 | 25 | 6 (x5 min) / 3 | 1 | "38 or 39" (x250 ms) | 30 s | 1 | 10 W / 3 W | 4/1/6; 11/8/6 | 30/30 s |
| Transcomm UK "RAM U.K." (L6268-6322) | A2F7 | 5 | Cont / 100 | 1500 | mob 6, base 3 | 25 | 6 / 3 | 10 | 10,000 ms | 30 | 2 | 10 / 3 | 6/1/10; 8/1/10 | 30/30 |
| ST Mobile Data, Singapore (L6395-6448) | C4D7 | 5 | Cont / 100 | 600 | 3 | 25 | - | 1 | 1 (x250 ms) | 30 | 0 | 10 / 2 | 9/7/12; 12/10/6 | 30/30 |
| ADT Wireless "United", Australia (L6507-6560) | A2F7 | 5 | Cont / 100 | 1500 | 3 | 25 | 18 / 3 | 1 | 10,000 ms | 30 | 2 | 10 / 3 | 9/5/7; 16/12/7 | 30/30 |
| Mowic AB, Sweden (L6618-6671) | 3B48 | 5 | Cont / 100 | 500 | 3 | 25 | 18 / 3 | 1 | 10,000 ms | 30 | 2 | - | 0/0/5; 9/9/5 | 30/30 |
| SuperOnline Mobicom, Turkey (L6709-6763) | 4BCC | (blank) | (blank) | | | | | | | | | | | |
| DATASEL, Indonesia (L6786-6839) | 4BCC | 5 | Cont / 100 | 600 | 3 | 25 | - | 1 | 1 | 30 | 0 | 10 / 2 | 9/7/12; 12/10/6 | 30/30 |
| Beijing Sky Networks BSN (L8489-8517) | 3B48 | 0 | | | | | | | | | | | | |
| Telecom Digital TDL, HK (L8578-8604) | 11E9 | 0 | | | | | | | | | | | | |
| Cantel, Canada (L11998-12046) | "C47D" (L12019) | 4 | (Table A.5) | | MOB 8 / BAS 5 | 25 | 6 (30 min) / 3 | 1 | | 40±5 s | | 10 W mob / 4 W port | 12/(blank)/6 | **45±15 s** |

Frequency formulas:

- US: "Frequency in MHz = 890 + 0.0125 x channel number" (L9484).
- 400 MHz: "380+ (0.0125 x channel number)" (L5464).
- 800 MHz: "819+ (0.00625 x channel number)" (L7670).

### 3. US channel plan (Cingular), L9453-9744

- Mobile TX 896-901 MHz and base TX 935-940 MHz. "each mobile transmit channel is paired with a base station transmit channel exactly 39 MHz higher" (L9457-9461).
- Example: base 936.2625 MHz = ch 3701 (first channel of group F), and mobile 897.2625 MHz = ch 581 (L9462-9465).
- 20 groups (A..T) of 10 channels, spaced 12.5 kHz (L9467-9481). Mobile channel N pairs with base channel N+3120:
  - A 481-490 / 3601-3610, B 501-510 / 3621-3630, C 521-530 / 3641-3650, D 541-550 / 3661-3670, E 561-570 / 3681-3690;
  - F 581-590 / 3701-3710, G 601-610 / 3721-3730, H 621-630 / 3741-3750, I 641-650 / 3761-3770, J 661-670 / 3781-3790;
  - K 681-690 / 3801-3810, L 701-710 / 3821-3830, M 721-730 / 3841-3850, N 741-750 / 3861-3870, O 761-770 / 3881-3890;
  - P 781-790 / 3901-3910, Q 801-810 / 3921-3930, R 821-830 / 3941-3950, S 841-850 / 3961-3970, T 861-870 / 3981-3990.
  - Source: tables L9527-9716.
- The B433 default list also includes 553/3673, 556/3676, 908-916/4028-4036 ("total 211 channel pairs") (L9718-9744).
- Max consecutive channel pairs to recognise: 400 (L9492-9493). Must tune 896-902 / 935-941 MHz (L9514-9516).
- Channel numbers are "Mobitex Channel Numbers" and do NOT correspond to FCC numbers (L9486-9491).
- Block F covers ~40% of the market. F, H, D and O cover ~70% (L10436-10439).
- Max list sizes:
  - CURRENT (neighbour) list: 32 (L10582, L10539-10540);
  - permanent DEFAULT_LIST: 256 per Network ID (L10584-10585);
  - TEMPORARY DEFAULT_LIST: 64 (L10586-10588).
- A TEMPORARY_DEFAULT_LIST is mandatory in the US (L10571-10573).
- FBI (L9395-9419):
  - "FBI = 4, which corresponds to 900 MHz and 8-Kbps". "when the FBI has a value of zero (0), the network can operate on any frequency band. Therefore, all radio modems must operate normally when the FBI is set to zero."
  - "radio modems shall interpret an FBI setting only in the UPFREQ channel."
- TTI = 3 for an 8 kbps modem without battery saving. TTI = 4 for one that supports it (L9429-9443).

### 4. Link layer: what this file says about frame types and fields

**Frame mnemonics mentioned:**

- `<SVP>`, `<SVP1>`..`<SVP6>`, `<FRI>`, `<ACK>`, `<ABD>`, `<ABT>`, `<ABL>`, `<REB>`, `<MRM>`, `<BKD>`, `<BKT>`, `<BBT>`, `<VKT>`, `<TST>`, `<AKT>`, "Silence".
- `<ATD>` appears only as "ATD/REB" in "MAXIMUM ATD/REB REPETITIONS" (L10490, L8261).
- No octet layout is given for any of them. The fragments below are all that the file contains.

**Field-to-frame mapping and units (PA01 type-test table, L23797-23880, plus parameter tables):**

| Field | Source frame (per PA01) | Size | Definition / unit (verbatim-ish) |
|---|---|---|---|
| TIMEOUT | `<BKD>` | 1 octet | "When attempting to access a traffic channel, the original channel if no ACK is received within TIMEOUT seconds. Value is 1-255 seconds" |
| SLOT_LENGTH | `<FRI>` | 1 octet | "The length of each slot in a <FRI> cycle. Value is (32/bitrate)x SLOT_LENGTH". This gives 4 ms units at 8 kbps; tables say "1 - 255 [4 msec]", default 68 ms (L10501) |
| FREE_SLOTS | `<FRI>` | 1 octet | "The total number of slots available in a <FRI> cycle." Default 5, range 1-255 |
| RAND_SLOTS | `<FRI>` | 1 octet | "The total number of random slots available in a <FRI> cycle." Default 5, range 1-255 |
| MAX_REP | `<FRI>` (PA01, L23809). The tables list it under `<SVP1>` (L10469), and L3122-3124 says "stated in the Sweep frame" | 1 octet | "The maximum number of retransmissions before a packet is considered failed. If no acknowledgment is received after MAX_REP retransmissions, the radio modem starts evaluating other base stations." US: BAS 3, MOB 4, range 0-8 |
| MAX_ACCESS | `<FRI>` | 1 octet | "The number of blocks that may be sent in an <MRM> without using access request." Default 1, range 0-96 |
| MAX_SPEECH | `<FRI>` | 1 octet | "number of blocks that may be sent in a line connection request without using access request" |
| PRIO | `<FRI>`, `<SVP>`, `<TST>` | 3 bits | "Used to give access only to mobile terminals above a stated priority level. A radio modem belongs to one of four priority groups. Each group will be either in a normal or raised state. The sending radio modem will change to a raised state when MAX_REP is exceeded." (L23856-23862) |
| TXPOW | `<SVP>` (`<SVP1>` and `<SVP3>`) | 1 octet | "The decrease in output power (0-255 dB below nominal level) to be used by the mobile. 0 is used until the signal is received." Default 0 |
| RSSI_PROC | `<SVP>` (`<SVP1>`) | 1 octet | "0 = FRAME; 1 = Continuous." US default 1 |
| RSSI_PERIOD | `<SVP>` (`<SVP1>`) | 1 octet | "(0-225x20ms)" (sic; Table 4.7 says 0-255). Default 100 ms; PA01 example value 05 |
| SCAN_TIME | `<SVP>` (`<SVP1>` mobile, `<SVP3>` portable) | 1 octet | "(0-225x100ms)" (sic; Table 4.7 says 0-255). Defaults 1.5 s mobile, 1.2 s portable (L10472-10473) |
| BAD_BASE | `<SVP>` (`<SVP1>` mobile, `<SVP3>` portable) | 1 octet | "the lowest signal strength from the current base station that is considered usable". 1 dBµV |
| GOOD_BASE | `<SVP>` (`<SVP1>`/`<SVP3>`) | 1 octet | "when a base station signal is acceptable as a current base". 5 dBµV |
| BETTER_BASE | `<SVP>` (`<SVP1>`/`<SVP3>`) | 1 octet | "the signal strength improvement above which the radio modem should switch to a new current base". 6 dB |
| UPFREQ | `<SVP>` | 2 octets | "Channel on which the base station is receiving." (carries the FBI bits, see section 9) |
| DOFREQ | `<SVP>` | 2 octets | "Channel on which the base station is transmitting." |
| ACCESS_CHANNEL_UPFREQ/DOFREQ | `<BKD>` | 2 octets each | Channel the base receives/transmits on after a change-channel order |
| NETWORK_ID (TX) / (RX) | "<SVP>", "Derived from the frame head of a ROSI frame sent from the base" | 2 octets each | |
| Area ID | "<SVP>", derived from the frame head | 1 octet | |
| CURRENT_BASE | derived from the frame head | 2 octets | "Bits 0-5=AREA_ID, bits 6-11=BASE_ID, bits 12-15=0" (L23849-23853) |
| QPOS | `<VKT>` | 1 octet | queue position for speech |
| NUMRET | `<ABD>`, `<ABT>`, `<ABL>` | ? | "the number of re transmission attempts completed when accessing a channel, and is always set to zero at the initial attempt" (L24663-24667) |
| REPMAP | `<REB>` | bitmap | "code '0F' indicates that the 15th bit is set in REPMAP and represents a re transmission request for block 15" (L24654-24661) |
| FBI offset delta | `<SVP1>`/`<SVP3>` block #1 / octet 2, bits 0-3 | 4 bits | see section 8. Bits 4-7 unsupported. "currently not defined and filled with all 0's" (L10687-10698) |
| CURRENT_LIST | `<SVP>` (`<SVP1>`, `<SVP3>` per L10659) | max 32 channels | "system channels used by neighboring radio base stations and, optionally, the CURRENT_SYSTEM_CHANNEL" (L10533-10540) |
| traffic list | `<SVP6>` | | "list presents the units that are about to receive down link traffic" (L3320-3327) |
| SVP6NUM | `<SVP6>` | | "values 0 through 15" (L25030-25032) |
| TIME_TO_NEXT, CYCLE_TIME, TRANSACTION_TIME, EVALUATE_CURRENT, EVALUATE_OTHERS | `<SVP6>` (TIME_TO_NEXT mobile is listed under `<SVP1>`) | 1 octet each | see section 7 |
| `<SVP3>` PERIOD; `<SVP5>` Enable, PERIOD, TIMEOUT, INACTIVATION THRESHOLD, REDUCTION PERIODICITY | `<SVP3>`, `<SVP5>` | | Table values only (L10479-10485); meaning not defined here |
| fleet division address/mask | `<FRI>` and `<SVP>` (`<SVP2>`, `<SVP4>`) | | "The address and mask fields in a Free frame (or a Sweep frame) are used for a binary division (1, 2, 4, 8 etc) of the mobile fleet." (L3264-3265). QA03 calls `<SVP2>` and `<SVP4>` "fleet division orders" (L22575-22576) |
| traffic type | `<FRI>` | | "the traffic type parameter can give access for messages of the following traffic types: alert, data" (L3267-3269) |

**Sweep subtypes and their order.** PA11 (L24943-24954, L25038-25040) reports the "SVP frames received ... i.e., sub type numbers, 01, (02 or 04), 03, 05, and 06". The example ("SVP1, 3, and 6 were received: 01,00,03,00,06") shows the five reported positions in the order 1, 2|4, 3, 5, 6.

### 5. Channel access (slotted ALOHA) and system signalling: L3083-3354

- L3085-3091: "A mobile terminal with no traffic to send, monitors the system channel ... A mobile terminal with traffic to send awaits a Free frame indicating which terminals have access to the channel."
- L3167-3171: "**Spontaneous transmission from a mobile unit must only be made during a free cycle.** The base station indicates the start of a free cycle by transmitting a free frame (<FRI>). The free cycle is divided into slots of equal length. The total number of slots (Free slots) and the length of a single slot is stated in the free frame (<FRI>)."
- L3173-3180: "Mobile traffic initiated by the user before the start of the free cycle is distributed at random. A random number generator selects one of the random slots defined in the free frame. Transmission begins at the start of the selected random slot. Mobile traffic initiated during the free cycle is sent at the beginning of the next free slot. If the traffic is initiated during the final slot of a free cycle, it shall be sent at the beginning of the first slot of the next free cycle."
- Figures L3181-3239 (checked on PDF pp. 90-91):
  - The arrows show "free cycle" spanning from `<FRI>` to the next `<FRI>`. Inside it, "free slots" start right after `<FRI>`, and "random slots" are the first part of the free slots.
  - BASE line: `<FRI>`, `ACK1`, `ACK2`, `MSG3`, `<FRI>`. MOB 1 sends MSG1 in the first slot and MOB 2 sends MSG2 a few slots later; the base ACKs each in the following slot. MOB 2 sends `ACK3` for the downlink MSG3.
  - Collision figure: MSG1 and MSG2 collide and get no ACK. Both retry after the next `<FRI>`, in different slots.
  - Silence figure: `<FRI>` `Silence` (sent when the long MSG1 starts) `ACK1` `<FRI>` `ACK2` `<FRI>`.
- L3207-3210: on collision "no acknowledgement will be transmitted. When a new Free frame is sent the mobile units which sent the colliding frames will renew their attempts, once again individually choosing a random slot."
- L3224-3229: "The base station may permit mobile units to send messages longer than the length of one free slot. To prevent such a message from being disturbed ... the base station can transmit a silence signal (Silence) when it detects the start of a message. By sending the silence signal the base station withdraws permission to start transmitting in the following slots."
- Message repetitions (L3113-3125): "A mobile terminal that has sent an uplink message and has not received a response prior to the reception of a new Free frame, will repeat the entire message (or the access request). The time between repeated access attempts are calculated using a defined algorithm (see MOBILE TERMINAL REQUIREMENTS, Link Layer). The algorithm specifies the number of Free frames that are discarded between each repetition. Every repetition follows the same access rules as the first attempt. The maximum number of repetitions ... is stated in the Sweep frame". The algorithm is not in this file. Its parameter is "Message repetition factor, 'f' (= 1)" (L10286).
- Fleet division (L3258-3275): access in the free cycle can be given to subsets via the Free frame. Address/mask give a binary division. Sweep frames can send part of the fleet to local system channels.
- Downlink (L3245-3248): sent "at any time except for cases where the base station knows that the mobile terminal is sending".
- Selective ARQ (L3134-3142) and sequence numbers 0-15 (L3152-3158). PA02: "SEQ_NUM_UP ... (0-14). This number is incremented by one for each new <MRM> frame transmitted." The down sequence numbers are kept per terminal MAN and per each of the 15 group MANs (L24009-24016).
- System signalling (L3285-3300): "Periodic sweep signalling is used on all system channels to set up system parameters, such as the interval between Sweep frames (<SVP>)". The figures (PDF p. 93) show `<SVP> <FRI>` ... "< 20 s" ... `<SVP> <FRI>` in idle mode. In transmitting mode they show `<SVP> <FRI>` "sending to BASE" `<FRI>`, and in receiving mode `<SVP>` "receiving from BASE" `<FRI>`. In each case an `<FRI>` immediately follows the `<SVP>` or the transfer. Related value: `<SVP1> TIME_TO_NEXT MOB 10 sec` (L10475).
- "Roam signal: Sent by the network at least twice per second" (L10459-10460; same at L8214, L11932). **The frame that constitutes the "roam signal" is not defined in this file.**
- L10625-10635: "the base station may prevent new mobile terminals from roaming onto it by refraining from sending the roam signal ... **Radio modems shall not roam to a base station if no roam signal has been detected.**"
- Channel types (L2992-3033): national system channel (1200 bps), system channel (8 kbps), local system channel, traffic channel. "One or more of the channels are used as system channel(s) ... both for system messages ... and for handling data traffic."

### 6. Roaming / network contact (operator-level text; the algorithm itself is omitted)

- Lists (L10517-10563):
  - CURRENT_BASE: "The base station channel with which the mobile terminal is communicating at present, or the one with which it was last in contact ... retained ... at power off".
  - CURRENT_LIST: from `<SVP>`, max 32.
  - DEFAULT_LIST: permanent.
  - TEMPORARY DEFAULT_LIST: retained at power off, changed by MASC FT.
- L10560-10563: "the radio modem shall refrain from normal channel monitoring during the period when cell change is performed and the new CURRENT_LIST has not yet been received from the new base station." The 400 MHz version makes this optional (L5902-5907).
- Scanning categories are "normal scanning and quick scanning", described in "Mobile Terminal Requirements, Link Layer" (L10406-10412, missing). US recommendation: scan horizontally across blocks (A1, B1, C1, ...) (L10420-10433).
- Thresholds (L10327-10330, L10461-10473):
  - GOOD_BASE 5 dBµV emf and BAD_BASE 1 dBµV emf (both mobile and portable). BETTER_BASE 6 dB.
  - RSSI_PROC = 1 (continuous). RSSI_PERIOD 100 ms (continuous mode), 2960 ms (frame mode). SCAN_TIME 3 s (L10338) vs 1.5/1.2 s in Table 4.7.
- RSSI offset: "= 10 log(2W/Pmax)" is added to GOOD_BASE/BAD_BASE for modems below 2 W (L9809-9815, L10281-10282).
- L10369-10372: "New radio modems are not required to implement GOOD_BASE and BAD_BASE since they may have receive sensitivities that allow them to effectively operate at signal levels well below those set by these parameters."
- Repetitive-roaming prevention:
  - MAXREJ = 3, "maximum number of failed attempts to roam to a base station" (L10288-10289).
  - REJTIME = 6 (= 30 min), "elapsed time for a marked channel in the INVALID_LIST" (L10290-10291).
  - PA09 (L24813-24862): a base is identified "by the channel number in CONTINOUS mode and by the base ID in FRAME mode".
- Area restriction: "During the roaming procedure, the terminal will primarily evaluate the roaming signals from bases belonging to the listed traffic areas ... If the terminal lacks a list of area IDs, the roaming procedure will evaluate all roaming signals." (L2356-2361)
- Network contact as seen by the DTE:
  - FF = "The radio modem is in contact with the MOBITEX network" (L21407-21414).
  - FG = "no contact ... and is trying to establish contact again (roaming procedure started)" (L21417-21422).
  - F01 reply: "1: No contact, 2: Contact" plus "1: Die, 2: Live" (L22252-22274).
  - **The criteria the modem uses to declare "contact" are not given in this file.**
- QA02 (L22521-22540) reports, in order: "Frame sync, mobile rx (2 bytes); RSSI_PROC; RSSI_PERIOD; SCAN_TIME; Number of bases in table; Current base_id; Current area_id; roaming_value; List: Base_id/Area_id (if Frame mode) or Dofreq (if CONTINUOS mode), roaming value dBµVemf".
- QA03 lock (L22566-22576): "The radio modems shall listen for the base and area IDs in ROAM frames on the specified down-link frequency, and then send a ROAM packet if the newly locked channels are different from the original ones."
- Transmitter-inhibit roaming (L10598-10613, MASC FM L21506-21530):
  - "the radio modem shall not transmit either ROAM or ACTIVE packets, or any other packets, when a cell change is performed with transmit inhibit in effect ... Upon receipt of a packet, the radio modem, with transmitter inhibited, shall not transmit <ACK> frames".
  - "**The state of the transmitter shall be stored at power down**" (L21529-21530). "State of transmitter (enabled or disabled; = enabled)" is in the dynamic parameters (L10343).

### 7. Battery saving (SVP6), from the fragments present

- L3312-3333: "The portable terminal is set to a standby mode in which only time keeping functions are in operation. Periodically, the terminal is alerted and enters the normal mode. This is done in synchronism with a dedicated Sweep frame (<SVP6>) ... awaits ... this special Sweep frame containing a traffic list ... If the unit is not included in the list, it returns to the standby mode ... **A portable terminal is free to enter the normal operation mode at any time to send messages to the base station.**"
- **Cingular note (L10382-10387):** "all Cingular Wireless base stations transmit <SVP6> frames at all times. When operating in battery savings mode, radio modems are required to automatically revert to fallback normal power mode when <SVP6> frames are not present." Frame Mode is not used by Cingular but is recommended (L10389-10393).
- PA07 definitions (L24745-24764):
  - CYCLE_TIME: "time between the start of the operated states ... 0-255 x 250 ms".
  - TIME_TO_NEXT: "measured from the first bit of the frame head of the received <SVP6> to the time the radio modem should enter the Operating state ... 0-255 x 250 ms".
  - TRANSACTION_TIME: "stay in the Operating state after receiving or transmitting an <ACK> ... x 250 ms".
  - EVAL_CURRENT in seconds. EVAL_OTHERS in RSSI periods.
  - Example (L24771-24803): raw `PA07 28 ,27 ,30 ,3C ,03` = CYCLE_TIME 0x28 (10 s), TIME_TO_NEXT 0x27 (9.75 s), TRANSACTION_TIME 0x30 (12 s), EVAL_CURRENT 0x3C (60 s), EVAL_OTHERS 3.
- US values (L10475-10489): TIME_TO_NEXT 10 s, CYCLE_TIME 10 s, TRANSACTION_TIME 12 s, EVALUATE_CURRENT 60 s, EVALUATE_OTHERS 3 RSSI periods, DEEP SLEEP INHIBIT 5 ("number of <SVP6> frames"). The 800 table gives TIME_TO_NEXT "normally 38 or 39" (x250 ms) (L8229-8230).
- SKIPNUM: "(= 1 or 20; wakes up every 10 seconds)" (L10336).
  - LOWPOWER SSS field: 000 -> 1, 001 -> 2, 010 -> 4, 011 -> 8, 100 -> 16, 111 = Normal Mobile Mode (L17537-17552).
  - F! sets SKIPNUM = 2^n, n = 0..4 (L22749-22755).
- PA11 (L24928-25086): the modem reports "SVP6NUM from the most recent SVP6 frame received (0-15)", SKIPNUM, actual sleep time in 100 ms units, and SVP subtypes received after wake-up. It stays awake "due to TRANSACTION_TIME and SKIP_TRANS".
- MODE MPAK (L17277-17357): it is sent when a portable changes mode. "If the radio modem is using the battery-saving protocol, the radio modem is addressed in the TRAFFIC LIST when traffic is pending." Mode identifier 0 = NORMAL MOBILE MODE, 1 = BATTERY-SAVING MODE.
- Battery-saving protocol details (SVP6 timing and traffic list format) are in "Mobile Terminal Requirements, Battery Saving Protocol", which is missing. The MASC Guide §7.2 covers them (catalog 02; SVP5/SVP6 octets as the Palm VII uses them: 07 §8).

### 8. FBI priority roaming (US), L10638-10960

- "The FBI bits of the UPFREQ channels in the SVP1 and SVP3 frames (i.e., CURRENT_LIST) will be set to values 0 - 7" (L10659-10660).
- "Actual RV + (FBI-4)*Δ = ADJ RV" (L10682-10683).
- Δ comes from "SVP1/SVP3 block #1/ octet 2, bits 0 - 3".
- "If '0', then use a default FBI offset delta (Δ) equal to 6 dB, or maintain the current FBI offset delta" (L10694-10698).
- Example: octet = 0000 0101 gives Δ = 5 dB (L10717-10735).
- A priority base lists its own CURRENT_BASE channel in the CURRENT_LIST. If it does not, its FBI is taken as 0 (L10741-10747).
- "When a radio modem powers up and attempts to establish contact with its stored CURRENT_SYSTEM_CHANNEL ..., it shall NOT apply the FBI offset delta when comparing the CURRENT_BASE actual RV to BAD_BASE. Under this circumstance, a CURRENT_LIST evaluation is not required. If no CURRENT_BASE is stored, the quick channel monitoring rules shall apply." (L10789-10795)
- No-offset conditions 1-4 (L10821-10837), including "actual RV's less than 15 RSSI".
- Comparable priority bases are those within "(d) +6-dB of Best base" (L10800; the same "(d)" glyph appears where the PDF uses ≤, cf. L10238 vs L5745 "£ 20 msec").

### 9. Encodings given by MASC worked examples (the only numeric evidence for SVP/FRI values)

All raw lines below were re-read and are not shifted.

- **UPFREQ with FBI (L10874-10876, L23949-23953, L24261-24265):** "for UPFREQ channel 481, FBI = 4, the channel display shall be '81E1'". 0x81E1 = FBI 4 in the top 3 bits and channel 0x1E1 = 481 in the low 13 bits. The bit split is inferred from this one example.
  - QA03 channel range "0001-1FFF (decimal 0001-8191)" (L22607-22614) is consistent with a 13-bit channel number.
  - PA09: "channel number is presented with the FBI bits excluded ... i.e. the FBI bits are set to zero" (L24849-24851).
- **CURRENT_BASE / CURRENT_BASE_ID (L23849-23853, L24429-24437):** bits 15-12 = 0, bits 11-6 = BASE_ID, bits 5-0 = AREA_ID. Example `00CF` = "BASE3, AREA 15" (L23897).
- **PA01 example, raw (L23892, L23929):** `PA01 0A ,11 ,05 ,05 ,08 ,01 ,00 ,00 ,01 ,05 ,0F ,01 ,05 ,06 ,00 ,00CF ,03 ,00 ,02FB ,0F2B` / `,01E2 ,0E12 ,BF33 ,B433 ,0F`.
  - The labels give: TIMEOUT = 10 s, SLOT_LENGTH = 68 ms (0x11 = 17 x 4 ms), FREE_SLOTS = 5, RAND_SLOTS = 5, MAX_REP = 8, MAX_ACCESS = 1, MAX_SPEECH = 0, TXPOW = 0 dB, RSSI_PROC = Continuous, RSSI_PERIOD = 100 ms (05 x 20 ms), SCAN_TIME = 1.5 s (0F), BAD_BASE = 1, GOOD_BASE = 5, BETTER_BASE = 6, QPOS = 0, CURRENT_BASE = 00CF, CHOSEN_SLOT = 3, PRIORITY = 0, UPFREQ = channel 763 (02FB), DOFREQ = channel 3883 (0F2B), ACCESS_CHANNEL_UPFREQ = 482 (01E2), ACCESS_CHANNEL_DOFREQ = 3602 (0E12).
  - The Network ID fields are labelled "NETWORK ID (TX)=RMDUS" and "NETWORK ID (RX)=RMDUS" but read **BF33** and **B433**. Area ID = 15.
  - The order of the PA01 field list differs from the P-command list (L23722-23752).
- **PA03 example (L24166, L24217), raw:** `PA03 ,02 ,0005 ,05 ,021D ,08 ,0E4D ,021E ,0E4D ,021F ,0E4F ,0220 ,0E50 ,0221 ,0E51`. The labels are CHANNEL_LIST = 02 (CURRENT_LIST), 5 channels, 5 in this frame, and CH1..CH5 UPFREQ 541..545 / DOFREQ 3661..3665. The raw string contains a stray `,08` and repeats 0E4D, so the example is internally inconsistent. The trailer is `,01E2 ,0E12 ,BF33 ,B133 ,0F` (**B133** here).
- **PA04 example (L24324-24341):** Pmax 30 dBm (2 W), RSSI_OFFSET 3 dB, ROAM_VALUE 23 dBµV, GOOD_BASE 21 dBµV (shown as "includes the RSSI_OFFSET correction"), TXADJ 25 dB, TXPOW 0, Pout 30 dBm.
- **Roaming value unit.** FA02: "Actual RSSI average value, as an ASCII coded hex number. 00-FF in dB µV emf units" (L21299-21301).

### 10. Activation rules: BORN / ACTIVE / ROAM / INACTIVE (US chapter is authoritative for RAM/BellSouth)

**Table 4.6, "Conditions Requiring Radio Modem to Send ACTIVE, BORN & ROAM" (US, L10088-10120). The 800 MHz Table 4.5 at L7913-7953 is identical except for wording.**

| Condition | Battery-savings mode | Express mode |
|---|---|---|
| Power on: in the Unborn state (new device, after change of network, after hard reset, after receiving a DIE) | B&M | B&M |
| Power on: subsequent to Born process, when a CURRENT base is chosen | DA / A | DA / A |
| Seamless roam: new base | R | R |
| Seamless roam: same base, different frequency (Frequency Translating Repeater) | A | A |
| After loss of network contact: back to same base, same frequency | **X / DA** | DA / A |
| After loss of network contact: back to different base | R | R |
| After loss of network contact: back to same base, different frequency | A | A |
| "After a radio frequency is addressed in a SVP5 frame." (800 MHz text: "After a radio modem is addressed in a SVP5 frame") | A | A |
| Return from Manual Mode (MASC FB) | A | A |
| Transmitter on (FM 1), still on the same base as at FM 0 | A | A |
| Transmitter on (FM 1), device roamed after FM 0 | R | R |

Legend (L10114-10120): "A = ACTIVE packet (No delay)", "DA = Delayed ACTIVE packet (MIS Ver. R3A)", "DA / A = Delayed ACTIVE - MIS Ver. R3A, ACTIVE - MIS Ver. R4A", "X = Send nothing", "X / DA = Send nothing - MIS Ver. R3A, BIC Delayed ACTIVE - MIS Ver. R4A", "B M = Send BORN & MODE packets", "R = Send ROAM packet."

**Other activation rules:**

- US L10083-10084: "Upon power-on, all radio modems shall activate itself by sending an ACTIVE packet **immediately after making network contact**."
- BIC_TIME (L10128-10167):
  - "The portable radio modem starts the BIC_TIME timer (default setting = 10 minutes) when it first loses network contact. The radio shall send the ACTIVE packet when the timer expires. If the radio is out-of-coverage when the BIC_TIME timer expires, the ACTIVE packet shall be sent immediately when the radio re-establishes network contact (same base, same frequency)."
  - "The portable radio modem shall cancel the BIC_TIME timer, and refrain from transmitting the ACTIVE packet, if it sends, or receives and acknowledges, a message before the BIC_TIME period expires. For example, the radio modem responding to the <SVP5> frame shall cancel its BIC_TIME timer."
  - "the portable radio modem must send ROAM to the network whenever it has re-established contact with a different base station."
  - Repeater/donor roaming: ACTIVE is sent immediately in either mode (L10139-10142).
  - BIC_TIME = 10 min is also listed as permanently stored (L10292-10293).
- **400 MHz networks differ:**
  - "The delay time, after power-on or return from manual mode, but before the mobile terminal sends an ACTIVE packet, shall have a value in a range of 30-45 seconds" (L5662-5665).
  - The same 30-45 s applies after loss of contact (L5681-5684).
  - "The portable radio modem in battery-saving mode shall not send an ACTIVE packet when contact with the current base station is re-established" (L5689-5691).
  - "The radio modem shall reset the activation delay timer and refrain from transmitting the ACTIVE packet when it has other packets to send during the delay period" (L5693-5695).
  - Cantel: "Power on delay (= 45 ± 15 sec)", "Delay after loss of contact (= 40 ± 5 sec)" (L12025-12027).
- Network layer, General (L13371-13385): ACTIVE is sent
  - "1. When it is switched on.",
  - "2. When the terminal's message buffer has space for at least 6 messages of maximum length.",
  - "3. When the data link layer ... has lost contact with the radio base station, and the contact is re-established with the same base station again (while in express mode). Also in all cases when a mobile terminal roams to or from a donor base station and its corresponding Frequency Translation Repeater."
- INACTIVE (L13347-13369): sent before power off and when the buffer is full. "If contact is already lost when INACTIVE is to be sent, no transmission at all is attempted." Application Services: wait 15-20 s for its acknowledgement before switching off (L4075-4078).
- **UNBORN/DIE gating (US, L9329-9360):**
  - "radio modems failing ESN checking will be send a DIE message automatically ... it shall revert to the UNBORN state. The radio modem in the DIE and UNBORN state shall be prevented from sending any user traffic, and shall send a BORN packet, instead of ACTIVE or ROAM, when communications with the network is needed ... When a subsequent ESN checking (on the BORN packet) is successful, the network will automatically send LIVE and GROUPLIST packets".
  - "An 'unborn' radio modem, which has not received a GROUPLIST packet from the network, shall be prohibited from transmitting any user traffic until both the LIVE and GROUPLIST packets have been received ... error code 'FD' ... The unborn radio modem shall continue to send the BORN packet (in lieu of ACTIVE and ROAM packets) until both the LIVE and GROUPLIST are received."
  - Same rule at L13987-13994, L15873-15880 and L16457-16464.
- Switching network (L13972-13985): "The radio modem shall then send an INACTIVE packet to the network and change the frame synchronisation pattern (net ID). After synchronising with the new network, the mobile terminal shall register in the new network by sending a MPAK BORN. The network will respond with a LIVE, GROUPLIST, and possibly an AREALIST and/or a FLEXLIST."
- Lethal injection (L9258-9266, L17124-17128): "When a null AREA_LIST (no area allowed, or 'Lethal Injection') is received from the network, the radio modem shall render itself inoperable ... shall turn off its radio transceiver". Bitmap = 0 and Command = 0 means "not allowed to operate any traffic area and roam into any base station".
- Low battery (L11166-11182): the modem "should send an INACTIVE packet to the network, logically inhibit the transmitter" until recharged. It then sends FK F1 and a delayed ACTIVE.
- Power-on checksum (L14088-14093): "if the mobile terminal is in the unborn-state ... a BORN packet should be sent". BORN criteria (L15819-15832): "unborn" when powered for the first time, switched network, or any stored network-layer parameter (DIE/LIVE state, GROUPLIST, FLEXLIST, AREALIST) is lost.
- **Over the Air Activation (Application Services L4510-4668).** Cingular "requires all radio modems to comply with the OAA functionality" (L11352).
  - A terminal without a unique MAN uses a generic MAN: "A mobile terminal which uses GMAN shall pick the GMAN by random from the range 33-127. For each new transmission using GMAN, a new number shall be selected." (L4518-4520)
  - Activation Request = MPAK HPDATA: octets 1-3 sender (UMAN or GMAN), 4-6 addressee = 21 ("The public OAA Host MAN is 21"), octet 7 = 0x00, octet 8 = 0x04 (HPDATA), 9-11 time, octet 12 = 0x7F (protocol id 127, SYSTEM HPDATA), octet 13 = 0x02 (Activation Request), 14-29 network routing info ("Always set by Mobitex network"), 30-31 activation protocol, 32+ up to 493 octets (L4559-4589).
  - Response: octet 13 = 0x03, octets 32-34 New MAN (L4599-4631). De-activation: octet 13 = 0x04 (L4636-4660).
  - The doc does not say whether OAA traffic is subject to the UNBORN/LIVE/GROUPLIST gating.
- **MPAK returned by the link layer (L13814-13837):** "The reason for this could be that the link layer has lost contact with the network ... Returned packets from the link layer should be considered as 'not transmitted'" (this applies to PSUBCOM, LOGINREQ/LOGOUT and ACTIVE/INACTIVE).
- DIE alternative handling for stationary modems (L16155-16178): switch off, wait an operator-specified delay, power on (BORN), and stop if DIE comes again. Cingular asks for shutdown on FK01 (L9362-9370).
- Dynamic defaults at first power-up, reset or DIE (L10309-10356):
  - Group list (= 7), Current list (= null), Die/Live (= LIVE), MAX_REP (= 4), Selected network ID (= B433);
  - Current base and area ID (= null), Current system channel (= null), GOOD_BASE 5 / BAD_BASE 1 dBµV emf;
  - Frame sequence numbers up & down (= 0), AREALIST all allowed, mode = normal, SKIPNUM 1 or 20, RSSI_PROC = 1, SCAN_TIME 3 s;
  - RSSI_PERIOD 100 ms / 2960 ms, CYCLE_TIME 10 s, transmitter enabled, TXPOW = 0, FBI offset delta 6 dB.
- Permanent (L10224-10293):
  - ESN, TTI (3 mobile / 4 portable), channel class (= 4), working method (= 2), nominal power 2 W, switch time ≤ 20 ms;
  - MAN, Network IDs, RMDUS, FBI = 4, default list, priority, RSSI offset, TXADJ = 25 dB, f = 1, MAXREJ = 3, REJTIME = 6, BIC_TIME = 10 min.

### 11. MPAK formats (network layer), the bits that go into the uplink

**Common component (L12808-12831, L12947-13239).** Bits are numbered 7..0 within an octet. Transmission order is deferred to the missing "Mobile Terminal Requirements - General":

| Octet | Content |
|---|---|
| 1-3 | Sender MAN, 24-bit binary (e.g. 12345678 = BC 61 4E, L14313-14322) |
| 4-6 | Addressee MAN. "the MOBITEX network" = MAN 1 (L12590, L11431 "Man=1") |
| 7 | bits 7-5 traffic state (0 OK, 1 FROM_MAIL, 2 IN_MAIL, 3 NO_TRANSFER, 4 ILLEGAL, 5 CONGEST, 6 ERROR; L12996-13073, decoded from raw; the list gives only the values 0-6, L12998-13001. A BUSY state for voice traffic is named in L10206 and L13752 but has no value here; the BlackBerry radio API lists TS_DESTINATION_BUSY after the seven MIS states, i.e. as 7, sdk-blackberry-radio-api-mobitex-2.5 L264-271); bit 4 RESERV_F = 0; bit 3 UNKNOWN_F; bit 2 SENDLIST_F; bit 1 POSACK_F; bit 0 MAILBOX_F |
| 8 | bits 7-6 packet class (0 = PSUBCOM, 3 = DTESERV); bit 5 EXTERN_F; bits 4-0 packet type |

- An address list, if present, occupies octets 9-30 (22 octets: count + 7 x 3-octet MAN), and the type-dependent part then starts at octet 31 (L13249-13279).
- MAN usage (L12588-12597): 0 not used, 1 = the Mobitex network, 2-6 external networks, **7 = all terminal group**, 8-20 external networks, 21-99,999 reserved, 100,000-16,777,216 subscriptions and groups (L12595; L14309 gives the MAN range 0-16,777,215).

**DTESERV types (L13211-13237) and the octet 7/8 values as printed in each format figure:**

| Packet | Dir | Type | Octet 7 | Octet 8 | Length | Type-dependent part |
|---|---|---|---|---|---|---|
| BORN (L15803-15932) | MOB to net | 6 | 0x00 | 0xC6 | 12 | octets 9-12 ESN |
| ACTIVE (L15942-16032) | MOB to net | 7 | 0x00 | 0xC7 | 12 | octets 9-12 ESN |
| INACTIVE (L16042-16105) | MOB to net | 8 | 0x00 | 0xC8 | 8 | none |
| DIE (L16115-16199) | net to MOB | 9 | 0x00 | 0xC9 | 8 | none |
| LIVE (L16209-16273) | net to MOB | 10 | 0x01 (MAILBOX_F) | 0xCA | 8 | none |
| ROAMORD (L16283-16330) | net to MOB/group | 11 | 0x01 (the text says "No raised flags") | 0xCB | 8 | none |
| ROAM (L16338-16416) | MOB to net | 12 | 0x00 | 0xCC | 12 | octets 9-12 ESN |
| GROUPLIST (L16426-16519) | net to MOB | 15 | 0x01 | 0xCF | 54 | octet 9 = number of MANs; octets 10-12 MAN 1 (All Terminals Group) ... octets 52-54 MAN 15 |
| INFOREQ (L16697-16744) | net to MOB | 18 | 0x00 | 0xD2 | 8 | none |
| INFO (L16752-16920) | MOB to net | 19 | 0x00 | 0xD3 | 44-46 | octet 9 = count; 10-30 = 7 personal MANs; 31-44 = technical info: 31 generate conn., 32 receive conn., 33 present text, 34 partially active in MBX, 35 superv. sign. loop, 36 terminal type (TTI), 37 working method, 38 output power (W), 39 rx/tx switch time (ms), 40 FBI, 41 priority (1-4), 42-43 spare 0, 44 channel class (4 or 5); 45-46 duplex spacing in channels (class 5 only) |
| TIME (L16930-16991) | net to MOB | 20 | 0x00 | 0xD4 | 11 | octets 9-11 Mobitex minute since 1985-01-01 00:00 |
| AREALIST (L17003-17132) | net to MOB | 21 | 0x00 (although MAILBOX_F is listed as raised) | 0xD5 | 17 | octets 9-16 bitmap (octet 9 bit 7 = a63 ... octet 16 bit 0 = a0); octet 17 Command (0 = invalid areas must not be used, 1 = may be used at a different fee) |
| ESNREQ (L17142-17189) | net to MOB | 22 | 0x00 | 0xD6 | 8 | none |
| ESNINFO (L17197-17267) | MOB to net | 23 | 0x00 | 0xD7 | 12 | octets 9-12 ESN |
| MODE (L17277-17357) | MOB to net | 24 | 0x00 | 0xD8 | 9 | octet 9 mode id (0 normal, 1 battery saving, 2-255 reserved) |
| APPLICATION OPTIONS (L17367-17465, L11424-11465) | host to net | 30 | 0x00 | 0xDE | | octet 9 bit 0 = Mobile Location Code enable |
| LOWPOWER (L17468-17850) | portable to net | 31 | SSS TTTTT | 0xDF | | Replaces ACTIVE/BORN/ESNINFO/INFO/MODE/ROAM "if the radio base station supports the extended battery saving protocol"; "must not be used if the extended battery saving protocol is not supported" |

- LOWPOWER octet 7 = SSS (MODE/SKIPNUM) plus TTTTT (subtype = the replaced type's code: 00111 ACTIVE, 00110 BORN, 10111 ESNINFO, 10011 INFO, 11000 MODE, 01100 ROAM) (L17507-17566).
- The subtype ROAM figure numbers the ESN as "octet 8..11" (L17827-17832). The other subtypes use octets 9-12.
- **ESN.**
  - The ESN is in octets 9-12 of BORN, ACTIVE and ROAM. "The MSB ... of the ESN is bit 8 of octet 9, and the LSB ... is bit 1 of octet 12" (L9318-9321). Note the 1-based bit numbering here vs 7..0 in the figures.
  - MSN = 8-bit manufacturer code, 6-bit model, 18-bit ID (L9304-9314). The ESN is derived from the MSN by an MOA algorithm that is not given (L9299-9301, L9325-9327).
  - Fixed terminals put 0 (L13955-13957).
- Packets a mobile must handle (L14014-14029): BORN, ACTIVE, INACTIVE, DIE, LIVE, ROAMORD, ROAM, GROUPLIST, INFOREQ, INFO, TIME, AREALIST, ESNREQ, ESNINFO.
- Network responses:
  - BORN gets LIVE then GROUPLIST if the ESN check is OK, otherwise DIE "(if the BAS DIE flag is set to automatic)" (L15864-15867).
  - ACTIVE leads to a mailbox flush and an ESN check (L15978-15980).
  - ROAM: "The network registers 'roaming' ... also checks the ESN" (L16360-16361).
  - The US network "does not support the automatic AREA_LIST response after a BORN" (L9277-9279).
- Dialogues (L18651-18850): ACTIVE (1) gets no reply in 7.1, or mailbox TEXT packets in 7.2 and 7.3. ROAM is spontaneous (10.1) or follows ROAMORD (10.2).
- DIE/LIVE rule: "When the terminal receives DIE it is not allowed to send any user traffic ... The terminal may send DTESERV packets." (L18762-18765)

### 12. Output power / TXPOW / dynamic power control (US)

- L9781-9799: "The radio modems must be capable of operating at various transmitter output power levels as a function of RSSI and as directed by the system in the TXPOW parameter in the <SVP> frame".
  - At minimum four 6 dB steps (0, -6, -12, -18 dB). Eight 3 dB steps are recommended.
  - Nominal 2 W, tolerance ±1.00 dB.
- Table 4.4 (L9822-9834): 0 dB = 2.00 W (33 dBm), -3 = 1.00 W (30), -6 = 0.50 W (27), -9 = 0.25 W (24), -12 = 0.125 W (21), -15 = 62.50 mW (18), -18 = 31.25 mW (15), -21 = 15.63 mW (12).
- TXADJ = 25 dB, "threshold for the dynamic power control" (L10283-10285). The algorithm is in the missing Link Layer chapter.
- Protection against false transmission (L9837-9849): an RF detector is checked every 5 s. Shut down if RF is detected while unkeyed, or if the synthesiser is unlocked.

---

## (c) Open questions / things this document leaves unspecified

1. **All radio-link octet layouts are absent** (Open version, L742-746). This covers `<SVP1..6>`, `<FRI>`, `<ABD>`/`<ATD>`/`<ABT>`/`<ABL>`, `<ACK>`, NACK, Silence, `<REB>`, `<MRM>` and `<BKD>`, plus the primary-block layout, block coding/CRC/interleaving, bit sync and modulation. They cannot be checked bit-for-bit against this document.
2. **Frame head:** only bits 17-32 (Network ID) and 39-44 (Area ID) are located. The position of the base ID and of the control flags, bits 1-16, bits 33-38 and anything after bit 44 are not given. CURRENT_BASE (2 octets) packs BASE_ID 6 bits + AREA_ID 6 bits, but that is a MASC display format, not the air format.
3. **What the "roam signal" is** ("sent by the network at least twice per second", L10459; "shall not roam to a base station if no roam signal has been detected", L10634). It is not defined. QA03 mentions "ROAM frames" (L22570).
4. **What the modem requires to declare "network contact"** (to emit FF and send ACTIVE "immediately after making network contact"). The quick/normal scanning, GOOD_BASE/BAD_BASE evaluation, SCAN_TIME/RSSI_PERIOD usage and area-ID filtering logic are all in "Mobile Terminal Requirements, Link Layer", which is missing.
5. **Which sweep subtype carries which field.** Only the parameter tables' `<SVP1>`/`<SVP3>`/`<SVP5>`/`<SVP6>` prefixes and PA01's "<SVP>" are available. `<SVP2>`/`<SVP4>` = "fleet division orders" (L22575). The PA11 order is 1, 2|4, 3, 5, 6.
6. **MAX_REP source conflict:** `<FRI>` (PA01, L23809) vs `<SVP1>` (L10469) vs "Sweep frame" (L3122-3124). Value conflict: 4 (US MOB default) vs 8 (PA01 example) vs Cantel MOB 8.
7. **Network ID inconsistencies to keep in mind (verbatim):**
   - Cantel is C4D7 (L9159, L11575) vs "C47D" (L12019).
   - RAM Belgium/NL: hex "EB90" next to binary 1100010011010111 (= C4D7) (L6167-6168). The master table says EB90 = 1110101110010000 (L5272).
   - The PA01 example lists TX ID `BF33` and RX `B433` (L23929). The PA03 example lists `BF33` and `B133` (L24217). Both are labelled RMDUS, while Table 4.1 gives MOB = BASE = B433.
   - Bit order and MSB-first transmission of the 16-bit pattern within bits 17-32 are not stated beyond the "17 ... 32" column heading (L9155). The left-most printed bit is under "17".
8. **Activation delay conflict:** US/800 say ACTIVE is sent "immediately after making network contact" on power-on, with "DA / A" (delayed in R3A, immediate in R4A). The 400 MHz chapter says 30-45 s delay, and Cantel says 45±15 s. The meaning of "network contact" is undefined, as in item 4.
9. **The X / DA row** (battery-saving modem, back to same base and same frequency after loss of contact: send nothing in R3A, BIC-delayed ACTIVE in R4A, BIC_TIME 10 min). It means a portable may legitimately transmit nothing for up to 10 minutes in that case (L10099, L10154-10159).
10. **The repetition algorithm** (how many Free frames to skip; factor f = 1) and its relation to MAX_REP and PRIO "raised state" are not given.
11. **Slot timing:** SLOT_LENGTH unit = 32 bits (4 ms at 8 kbps). The doc does not say where slot 0 starts relative to the end of `<FRI>`, or how random slots and free slots overlap (the figure L3181-3189 shows "random slots" as a subset of "free slots").
12. **LOWPOWER substitution:** it is mandatory when "the radio base station supports the extended battery saving protocol". How a base signals that support is not stated here.
13. **ROAMORD/AREALIST flag bits**: the figure octet-7 values contradict the "Raised flags" text (ROAMORD 0x01 vs "No raised flags"; AREALIST 0x00 vs MAILBOX_F).
14a. **Sequence-number range conflict:** "(0-15)" (L3155) vs PA02 SEQ_NUM_UP "(0-14)" (L24011). PA01 also gives RSSI_PERIOD/SCAN_TIME ranges as "0-225" (L23825, L23827) vs "0-255" in Table 4.7.
14. **Transmission order of MPAK octets and bits** is deferred to "Mobile Terminal Requirements - General" (L12773-12775, L14290-14292), which is missing.
15. **Dangling references to missing chapters** (where the answers would be):
    - "Mobile Terminal Requirements, Physical Layer" (L9135, L21627-21628, L24680);
    - "... Link Layer" (L3118-3119, L9784, L9814, L10283-10287, L10411, L10421, L10610, L10752, L10763, L10776, L10785, L10790, L10803, L22543, L23755, L24281);
    - "... Battery Saving Protocol" (L8789-8790, L9426, L10135, L10293, L17471-17472, L24930);
    - "... Transceiver Equipment" (L10247, L10253, L10257);
    - "... General" (Data representation and transmission order, L12773-12775; ESN, L2305-2306, L9316);
    - "... Frames" (FBI, L25199-25200).
