# 02 — MASC/MPAK Protocol Description + MobiOne User's Guide: catalog

Scope: what these two documents say. No interpretation of the Palm VIIx problem, no fixes.

Sources:
- **MASC** = `docs-txt/MASC_Guide.txt` (Ericsson "MASC/MPAK Protocol Description", 2/198 17-KRD 102 303 Uen, Rev B, 2002-02-27, 217 pp.; PDF `MASC_Guide.pdf`; `mobitex/MOBITEX_MASC_Guide.pdf` and `docs-txt/MOBITEX_MASC_Guide.txt` are byte-identical). `L1234` = line in the .txt; `p.N` = printed page "N (217)", which matches the PDF page number.
- **MOG** = `docs-txt/MobiOne_userguide_revB.txt` (Ericsson "MobiOne User's Guide", 198 17-CRH 102 12 Uen, Rev B, 2002-12-16, 18 pp.; PDF `MobiOne_userguide_revB.pdf`).
- Headings in the .txt files use a font shifted by 29 (decode: `chr(ord(c)+29)`). Digits in that font often disappear in extraction. Headings below are decoded. Command strings are quoted from plain-ASCII lines.
- Extraction caveats: some figure contents (bit tables, examples) are garbled or missing in the .txt. Where it mattered I checked the rendered PDF page, and say so.

---

## (a) Document maps

### A.1 MASC_Guide (10 827 lines)

| Lines | Page | Section | Summary |
|---|---|---|---|
| 1–245 | 1–5 | Title, TOC | TOC at L6–237 |
| 250–357 | 6–8 | 1 Introduction (1.1 Radio Modem L262, 1.2 Mobitex L276, 1.3 Data Terminal L302, 1.4 OSI layers L310, 1.4.1–1.4.3 L335–352) | The document covers the PC↔radio-modem interface (MASC frames + MPAKs) only |
| 362–444 | 9–10 | 2 Physical Interface: 2.1 rate/format L373, 2.2 signals L384, 2.3 power L425 (2.3.1 Power On L431, 2.3.2 Power Off L436) | RS232/V.24; 1200/2400/4800/9600 bps, 7E1. DTR raises power, DSR = modem on, RTS/CTS, RI. Power off is done with F O |
| 449–499 | 11 | 3 MASC Protocol Description; 3.1 Link Layer L456; 3.1.1 Protocol L485 | Frame-based, full duplex, each info frame must be ACKed before the next one |
| 500–674 | 12–15 | 3.2 Frame Structure (3.2.1 L507, 3.2.2 unknown frames L520, 3.2.3 control frames L526, 3.2.4 info frames L556, 3.2.5 field descriptions L574) | `^`, 4-hex length, text (1–256), `:`, hex data (0–1120 chars), 2-hex XOR check, CR |
| 675–810 | 15–18 | 3.3 Control frames: ACK L681, NACK L719, RACK L751, SENS L767, SACK L796 | Type chars `*` `?` `!` `#` `&`. 10 s timers |
| 811–949 | 18–20 | 3.4 Information frames: master table L818–941 | List of all command letters (see section b) |
| 960–1023 | 21–22 | 3.4.1 B-command | MASC-1 link parameters (max frame len, inter-frame interval); first frame after start-up |
| 1024–1132 | 23–25 | 3.4.2 D-command | Route received MPAK types per MAN to output ports |
| 1133–1178 | 26 | 3.4.3 E-command | Command not supported / parameters not accepted |
| 1179–1270 | 27–28 | 3.4.4 M-command | Send/receive MPAK; optional sequ-id → F H |
| 1271–1375 | 29–31 | 3.4.5 N-command | MPAK not sent (with optional err-code, sequ-id) |
| 1376–1472 | 31–33 | 3.4.6 R-command | Incorrect MPAK returned |
| 1473–1552 | 33–34 | 3.4.7 S-command | MPAK to output port |
| 1553–1575 | 35 | 3.4.8 F-commands general | `F SP <func> [params]` |
| 1576–1722 | 35–38 | 3.4.9 F A | Power-save info, **roaming value (RSSI)**, battery |
| 1723–1761 | 38–39 | 3.4.10 F B | **Change to Mobitex mode: modem sends ACTIVE** |
| 1762–1794 | 39–40 | 3.4.11 F F | **Contact with network** (unsolicited) |
| 1795–1828 | 40–41 | 3.4.12 F G | **No contact; roaming started** (unsolicited) |
| 1829–1878 | 41–42 | 3.4.13 F H | MPAK sent by radio to the network |
| 1879–1928 | 42–43 | 3.4.14 F I | Cancel transmission |
| 1929–1966 | 43–44 | 3.4.15 F J | Print MANs |
| 1967–2009 | 44–45 | 3.4.16 F K | **Error/status code** (see section c) |
| 2010–2038 | 45 | 3.4.17 F L | External call indication (horn) |
| 2039–2101 | 45–47 | 3.4.18 F M | **Transmitter on/off; state stored at power down** |
| 2102–2138 | 47–48 | 3.4.19 F N | Change to MANUAL RADIO mode (sends INACTIVE) |
| 2139–2225 | 48–50 | 3.4.20 F O | Prepare close down |
| 2226–2299 | 50–52 | 3.4.21 F P | Terminal MAN request/answer (start-up trigger) |
| 2300–2338 | 52–53 | 3.4.22 F Q | MASC device identity (MCU/MOX) |
| 2339–2386 | 53–54 | 3.4.23 F R | **Change network ID (tx, rx)** |
| 2387–2470 | 54–56 | 3.4.24 F S | **Traffic-area change indication** |
| 2471–2594 | 56–59 | 3.4.25 F T | **TEMP_DEFAULT_LIST (channel pairs)** |
| 2595–2690 | 59–61 | 3.4.26 F U | Separate transceiver power (ACTIVE/INACTIVE on on/off) |
| 2691–2759 | 61–63 | 3.4.27 F W | **DCD (RLSD) configured to follow network coverage** |
| 2760–2892 | 63–65 | 3.4.28 F X | MASC bit rate negotiation |
| 2893–2976 | 65–67 | 3.4.29 F Y | Battery-saving mode control |
| 2977–3115 | 67–70 | 3.4.30 F Z | Product info: SW id, version, serial number, radio info |
| 3116–3158 | 70–71 | 3.4.31 F # | Short number list |
| 3159–3210 | 71–72 | 3.4.32 F 01 | **Network contact + DIE/LIVE status ("allowed to send")** |
| 3211–3266 | 72–73 | 3.4.33 F 02 | Subscription info (TMAN, flexlist, grouplist) |
| 3267–3356 | 73–75 | 3.4.34 F 03 | **Change/read network (NID BASE→MOB + operator name)** |
| 3357–3436 | 75–77 | 3.4.35 F 04 | TIME packet filter |
| 3437–3495 | 77–78 | 3.4.36 QA01 | **AREALIST** (8 kbps only) |
| 3496–3582 | 78–80 | 3.4.37 QA02 | **Roaming parameters, current base/area, per-base RSSI** (8 kbps only) |
| 3583–3733 | 80–83 | 3.4.38 QA03 | **Lock to an up/down channel pair; reply status + RSSI** |
| 3734–3863 | 83–86 | 3.4.39 F ! | MODE/SKIPNUM, Report flag (send MODE/LOWPOWER) |
| 3864–3950 | 86–88 | 3.4.40 P | Type-test parameter dump (FRI params, current base, freqs) |
| 3951–4181 | 88–91 | 3.4.41 PA01 | **Radio parameters from FRI/SVP/BKD: network IDs, area, base, channels, thresholds** |
| 4182–4335 | 91–94 | 3.4.42 PA02 | Identity: TMAN, ESN, flex/group lists, link seq numbers |
| 4336–4578 | 94–97 | 3.4.43 PA03 | **Channel lists: DEFAULT/CURRENT/TEMP_DEFAULT** |
| 4579–4678 | 97–99 | 3.4.44 PA04 | **Power control: Pmax, RSSI_OFFSET, ROAM_VALUE, GOOD_BASE, TXADJ, TXPOW, Pout** |
| 4679–4841 | 99–102 | 3.4.45 PA05 | **Roaming: current base id, RSSI of current + scanned channels** |
| 4842–5051 | 102–106 | 3.4.46 PA06 | **Test functions: base lock, clear dynamic params (→UNBORN), REPMAP, NUMRET, scrambling TX** |
| 5052–5147 | 106–108 | 3.4.47 PA07 | Battery-saving protocol parameters (from SVP6) |
| 5148–5266 | 108–110 | 3.4.48 PA09 | **INVALID_LIST (repetitive-roaming prevention)** |
| 5267–5293 | 110 | 3.4.49 PA10 | Read MODE/SKIPNUM |
| 5294–5363 | 110–112 | 3.4.50 K (KM/KS) | Set rx/tx frequency number |
| 5364–5460 | 112–113 | 3.4.51 KA (KAB/KAM/KAS) | **Force FBI / DOFREQ / UPFREQ for test; overrides roaming** |
| 5461–5662 | 113–116 | 3.4.52 Network Status and Error Messages | **F K error code table** |
| 5663–5806 | 117–119 | 4 MPAK General: 4.1 Network Layer L5670, 4.1.1 MPAK L5680 (direction table L5686–5760), 4.1.2 classes L5764, 4.1.3 PSUBCOM L5783, 4.1.4 DTESERV L5798 | Which MPAKs exist and their direction |
| 5807–6204 | 119–126 | 4.2 Description of MPAKs (4.2.1 L5809, 4.2.2 length L5815, 4.2.3 components L5826, 4.2.4 MAN L5895, 4.2.5 common components L5918) | 8-byte header: sender, addressee, flags/traffic state, class/ext/type. Type codes L6137–6177 |
| 6205–6242 | 127 | 4.3 Address List, 4.3.1 L6233 | 22-byte address list, bytes 9–30 |
| 6243–6581 | 127–133 | 4.4 Protocol: 4.4.1 L6268, **4.4.2 Activation/Inactivation L6323**, 4.4.3 mailbox L6369, 4.4.4 L6391, 4.4.5 L6448, 4.4.6 L6460, 4.4.7 L6466, **4.4.8 returned by link layer L6517**, **4.4.9 stop user traffic L6531**, 4.4.10 buffers L6545 | When ACTIVE/INACTIVE are sent; packets returned when contact is lost |
| 6582–6635 | 134–135 | 4.5 Text/Data/HP-data/Status | 512-byte payload limits |
| 6636–6776 | 136–138 | 5 Packet formats; 5.1 common fields: MAN L6655, Time L6689, Protocol id L6754 | Time = Mobitex minutes "since 12.31.1984 at 12:00 midnight" |
| 6777–7292 | 139–148 | 5.2 PSUBCOM (5.2.1–5.2.9 at L6817, 6867, 6918, 6968, 7019, 7068, 7119, 7172, 7226) | TEXT/DATA/STATUS/HPDATA ± address list, EXTPAK |
| 7293–8959 | 149–181 | 5.3 DTESERV: General L7300, LOGINREQ L7315, LOGINGRA L7405, LOGINREF L7459, LOGOUT L7504, LOGOUTORD L7549, **BORN L7597**, **ACTIVE L7665**, INACTIVE L7726, **DIE L7774**, **LIVE L7825**, ROAMORD L7878, **ROAM L7919**, GROUPLIST L7959, FLEXREQ L8031, FLEXLIST L8073, INFOREQ L8156, **INFO L8198**, TIME L8331, **AREALIST L8384**, ESNREQ L8495, ESNINFO L8537, MODE L8582, **LOWPOWER L8661** | Per-packet criteria, length and bit layout |
| 8960–8980 | 182 | 5.4 Converted Packets | DIE/LIVE are turned into F K01/F K02 |
| 8981–9731 | 183–196 | 6.1 Signal flow RM↔PC: 6.1.1 L8991, 6.1.2 MPAKs L9010 (start sequence L9049–9191), 6.1.3 control-frame flow L9194, 6.1.4 info-frame flow L9471 (send/cancel/buffer-full/power-off L9508–9728) | Start-up sequence INIT → F P → F Q → GROUPLIST/FLEXLIST |
| 9732–10461 | 196–209 | 6.2 Dialogues terminal↔network: 6.2.1–6.2.15 (Activation L10260, Deactivation L10308, Inhibit L10330, Resume L10354, Grouplist L10383, Mode L10401, Time L10417) | Message sequence charts |
| 10462–10771 | 210–215 | 7 Important functions: 7.1 subscriptions L10469; **7.2 Extended Battery Saving Protocol L10527** (7.2.1 Protocol Revision L10529 … 7.2.7 SBF_ACK L10644, **7.2.8 Roaming Criteria L10656**, 7.2.9 sync L10695, **7.2.10 response to SVP5 L10758**) | REVISION INFO in FRI/SVP3; LOWPOWER; SVP6 sync |
| 10772–10827 | 216–217 | 8 Glossary | Network ID: "A radio modem user may subscribe to up to four different networks" (L10796–10798) |

### A.2 MobiOne User's Guide (517 lines)

| Lines | Page | Section | Summary |
|---|---|---|---|
| 1–53 | 1–2 | Title, TOC, copyright | |
| 58–96 | 3 | 1 Introduction (1.1 L73, 1.2 L80, 1.3 Terminology L87) | Tool downloads firmware, Java byte code and configuration data to Ericsson modems M10x0, M20x0, M21x0, M30x0, M40x0 (L60–63) |
| 102–127 | 4 | 2 System Requirements | Win95/98/NT/2000; PC Card or serial |
| 133–185 | 5 | 3 Installation | File list (Binprotocol.dll = "32-bit Device Driver DLL for M30x0 serial radio modems", L147) |
| 191–199 | 6 | 4 Uninstallation | |
| 205–225 | 7 | 5 Application Versions (5.1 L212, 5.2 L219) | Security Level 1 can set MAN; Level 2 cannot |
| 231–270 | 8–9 | 6 GUI | Modem-connected indicator, port list, Prepare/Retry, Select configuration/firmware, MAN box |
| 276–368 | 10–13 | 7 Use Cases; 7.1 Connecting Radio Modem L287 | Detect/boot/prepare. M30x0 firmware vs configuration download mode (pin 26) |
| 369–415 | 13–14 | 7.2 Download Configuration Data | Select file, check MAN, Download, warning, "Writing configuration" |
| 416–452 | 15–16 | 7.3 Download Firmware | "Erasing flash memory" → "Writing firmware" |
| 453–494 | 16–17 | 7.4 Download Java Byte Code | *.jar |
| 500–517 | 18 | 8 Error Messages | Pop-up dialogs (example: COM port busy) |

---

## (b) MASC command catalog

### B.1 Frame format (MASC L556–674)

- Info frame: `^` + 4 hex length (whole frame including `^` and CR) + text (1–256 chars, SP..`}` excluding `:` and `^`) + `:` (always present) + data (hex pairs, ≤1120 chars) + 2-hex XOR checksum (from `^` up to the char before check) + CR (L578–634). Serial format 7 data bits, even parity, 1 stop (L475).
- Control frames are `^` + type + [sequ] + CR: ACK `*` with sequ `0`/`1`/`-`; NACK `?`; RACK `!`; SENS `#`; SACK `&` (L636–642, 703, 731, 757, 773, 802).
- Timers: RACK if no ACK within 10 s; repeated every 10 s; higher layer notified after 30 s (L762, L9217–9225). SENS no more often than every 10 s; two unanswered SENS → link broken → INIT (L778–786).
- INIT/IACK frames are mentioned (L786, 1381, 2788, 9055, 9079, 9288 `<INIT (len,int)>`) but their format is not defined separately. The start-sequence figures write `<INIT [B]>` (L9079), and the B-command is "the first frame sent after start-up" (L1000–1001).
- Unknown frames from the modem must be ACKed, then may be ignored (L521–523).

### B.2 Command table

Dir: PC→RM, RM→PC, or both. "Unsol." = the modem can send it without a request.

| Cmd | Name | Dir | Text-field format / parameters | Response / notes | Loc |
|---|---|---|---|---|---|
| B | MASC-1 parameters | both | `B SP len,int`: len = 3 hex (always 47E = 1150), int = 4 hex min inter-frame time ×10 ms (default 0) | Should be the first frame after start-up; triggers start_of_line | L960–1014, p.21 |
| D | Route MPAKs to output | PC→RM | `D SP MAN,UTG,TYP,SET`: UTG 0 default,1 printer,3 alert,4–9 terminal devices; TYP 0 none,1 text,2 data,3 status,5 alert,6 all-but-alert,7 extpak,8 hpdata,9 dteserv; SET 0 set/1 reset | Only for multi-port modems. "All MPAK:DTESERV are routed to output, where terminal MAN is located" | L1024–1123 |
| E | Error | both | `E` (data = optional free-format info) | "previously received command or function cannot be executed (… not implemented … or included parameters are not accepted)" | L1133–1169 |
| M | Send/receive MPAK | both | `M` or `M SP sequ-id` (0–9); data = MPAK hex | PC→RM: send via radio. With sequ-id the modem answers `F H<id>`. RM→PC: received MPAK, no sequ-id | L1179–1261 |
| N | MPAK not sent | RM→PC (unsol.) | `N` or `N SP err-code,sequ-id` (2 hex code); data = returned MPAK | "communication failure or transmission interrupted by F O- or F I-command" (L1329–1330). Without sequ-id: `F K<code>` first, then `N`. Examples: Figure 22 `M` → `F KE0` + `N` (L1319–1325); `N ,3`; `N 13,8` | L1271–1373 |
| R | Incorrect MPAK returned | RM→PC | `R` / `R SP err-code,sequ-id`; data = MPAK | MPAK "does not comply with the format and the rules set by the network and link layers". Example `F K55` then `R`; `R 18,8` | L1376–1465 |
| S | MPAK to output port | PC→RM | `S SP UTG` (F = printer without MPAK head) | multi-port only | L1473–1543 |
| F | System control, general | both | `F SP <func> [params]`; data only for F T and F # | Only one-character functions follow F directly (`F P123456`) | L1553–1573, L3148 |
| F A | Power-save / roaming value / battery | both | PC: `F A01` power-save info; `F A02` roaming value; `F A03` modem battery; `F A04` external battery; `F A05` transceiver battery | RM: `F A<func>,<param>`: A01 01 = normal/02 = power save; **A02 = RSSI average 00–FF "in dBµV emf units"**; A03–05 00–64 = 0–100 %. Unsol.: "F A01 indication whenever the radio has changed operating mode". Examples `F A01,01`, `F A02,03`, `F A03,4B` | L1576–1720 |
| F B | Change to Mobitex operation mode | PC→RM (direction line not printed; figure shows PC→RM) | `F B` | "**The radio modem sends an ACTIVE packet to the network.** … used to activate a radio modem when changing from manual radio mode to the Mobitex network" | L1723–1752 |
| F F | Contact with network | RM→PC (unsol.) | `F F` | "The radio modem is in contact with the Mobitex network." | L1762–1785 |
| F G | No contact | RM→PC (unsol.) | `F G` | "no contact with the Mobitex network and is trying to establish contact again (roaming procedure started)" | L1795–1819 |
| F H | MPAK sent | RM→PC | `F H` / `F H<sequ_id>` | "MPAK has been sent to the network" | L1829–1869 |
| F I | Cancel transmission | PC→RM | `F I` | Returns MPAK in N (example `F K62` + `N`). If already sent: N (not ACKed by network) or F H (accepted). Empty buffer → F H | L1879–1919 |
| F J | Print MANs | PC→RM | `F J` | Prints TMAN, grouplist, flexlist on printer | L1929–1957 |
| F K | Error/status message | RM→PC (unsol. or as response) | `F K<code>` (2 hex) | Code table in section c. "used when it is not possible to return the error code in the N-command" | L1967–2000, L5461–5653 |
| F L | External call indication | PC→RM | `F L` | Horn for 2 s | L2010–2035 |
| F M | **Transmitter on/off** | PC→RM | Figure: `F SP M x`, x is 1 char. Function table: `01` = off, `02` = on. Example figure: `F M0` (the table is confirmed on rendered p.45, the example on p.46). **The document is inconsistent about the width of x** | See section d for the full note (no ROAM/ACTIVE while off, N with F8, ACTIVE/ROAM on re-enable, **state stored at power down**) | L2039–2092, p.45–46 |
| F N | Change to MANUAL RADIO mode | PC→RM | `F N` | "**The radio modem sends an INACTIVE packet** … to deactivate a radio modem in the Mobitex network when changing to an other radio mode." | L2102–2129 |
| F O | Prepare close down | both | `F O` | PC→RM: finish current MPAK, return others by N (`N 62,x`), store DIE/LIVE, GROUPLIST, FLEXLIST, AREALIST, send INACTIVE, then RM→PC `F O` = buffers empty, powered down | L2139–2216 |
| F P | Terminal MAN | both | PC: `F P`; RM: `F P<6 hex MAN>` (e.g. `F P019968`) | During initialization, F P makes the modem return F Q, GROUPLIST and FLEXLIST | L2226–2290 |
| F Q | MASC device identity | RM→PC | `F Q<xxx>` with xxx = `MCU` or `MOX` | Information to other units on the interface | L2300–2329 |
| F R | Change network ID | PC→RM | `F R<xxxx>,<yyyy>`: xxxx = network_ID for mobile tx, yyyy = mobile rx (hex). Example `F R0123,4567` | If the ID is unknown or ambiguous: "invoke a standard list of parameters and channels if available", otherwise the last set is used | L2339–2377 |
| F S | Traffic-area change | RM→PC (unsol.) | `F S<outside>,<command>` | 0,0 / 0,1 / 1,0 / 1,1 (subscribed area entered/none available × command flag from AREALIST). Sent at start-up and on area-status change; "No F S indication will be sent when the modem goes in or out of coverage on the same base station". "The PC cannot request the status". Default 1 | L2387–2461 |
| F T | TEMP_DEFAULT_LIST | PC→RM | `F T<tnum>,<num>,<M>` + data = channel pairs (4 hex up, 4 hex down each). M: 0 end/activate, 2 replace default list, 3 add to default list. tnum = 0 deletes | Examples `F T03,03,2:01E60E1601E70E1701E80E18`, `F T,03,00,0`, `F T,00,00,0` (also `F TA0,10,1`, `F T00,00,0` in figures). Error F K61 = list incorrect | L2471–2585 |
| F U | Separate transceiver power | both | PC: `F U` (query), `F U01` on, `F U02` off/standby; RM: `F U01`/`F U02` | Non-integrated products only. INACTIVE before off; ACTIVE after on | L2595–2681 |
| F W | DCD/RLSD configuration | both | PC: `F W` (query) or `F W<type>`; 00 = always asserted, **01 = asserted only when in network coverage** | E-frame if not implemented | L2691–2750 |
| F X | MASC bit rate | both | `F X01,<rate>` 01 = 1200 … 04 = 9600 | Negotiation; M-frames suspended; not saved over power off | L2760–2890 |
| F Y | Battery-saving mode | both | `F Y<mode>` 00 = normal, 01 = battery saving | Sends a Mode packet to the network; reply may be delayed; E if unsupported | L2893–2967 |
| F Z | Product information | both | `F Z01` SW id, `F Z02` SW version, `F Z03` serial number, `F Z04` radio info | `F Z<func>,<text 1–20>`; serial `F Z03xxx/yy/zzzzzz` (`F Z031/2/3`); example `F Z02,R1A` | L2977–3106 |
| F # | Short number list | both | `F#` / `F#XX` + data list | multi-port only | L3116–3146 |
| F 01 | **Network contact status** | both | PC: `F 01`; RM: `F 01<netcont>,<DIE/LIVE>` | netcont 1 = no contact, 2 = contact; 1 = Die, 2 = Live. Figure 95 gives the DIE/LIVE field a width of 2, but the example `F 012,2` uses 1 character (checked on rendered p.71). Purpose: "information … concerning network contact and **whether the modem is allowed to send a message or not**" | L3159–3203 |
| F 02 | Subscription info | both | PC `F 02`; RM `F 02 <TMAN>,<flexlist 21 B>,<grouplist 45 B>` | Missing parameters are omitted | L3211–3258 |
| F 03 | **Change/read network** | both | Request: `F SP 03` (Figure 100, empty in .txt, confirmed on rendered p.73). Answer and set: `F 03<NID BASE 4 hex><operator name 1–8>`. Example `F 03B433RAMUS` | Changes NID + associated prestored params; selects the operator DEFAULT LIST. Name not stored or NID/name mismatch → error (recommended **F K66** Illegal Network ID), stays on current network. "network ID's are administrated by MOA" | L3267–3347, p.73–75 |
| F 04 | TIME packet filter | both | `F 040<0/1>` set; `F 041` query; reply `F 042<0/1>` | Example `F 041` → `F 0420` | L3357–3427 |
| QA01 | **AREALIST** (8 kbps only) | both | PC `QA01`; RM `QA01 <arealist 8 B>,<command 1 B>` | | L3437–3486 |
| QA02 | **Roaming parameters** (8 kbps only) | both | PC `QA02`; RM `QA02 ` + list | Order: Frame sync mobile rx (2), RSSI_PROC (0 frame/1 continuous), RSSI_PERIOD (100 ms), SCAN_TIME (1200 ms), number of bases in table, **Current base_id, Current area_id, roaming_value**, then a list of [Base_id + Area_id (frame mode) or Dofreq (continuous mode), roaming value dBµVemf] | L3496–3573 |
| QA03 | **Lock to channel pair** | both | Lock: `QA03 SP <UP_FREQ 4 hex>,<DO_FREQ 4 hex>` (0001–1FFF); unlock: `QA03` | Reply `QA03 <STATUS_CODE>,<RSSI>`: 00 both invalid, 01 DO invalid, 10 UP invalid, 11 locked OK (+RSSI). "An invalid parameter indicates … not a valid Mobitex channel, or a low RSSI value prevents the radio modem from locking onto the base (in case of invalid DO_FREQ), or **unsuccessful transmission on the specified UP_FREQ**." Example `QA03 0F45 0315` → `QA 03 00`. When locked: listens for base/area IDs in ROAM frames, sends a ROAM packet if the channels differ; "The radio modem in locking state must not be reset during a power-cycle"; F F/F G still sent | L3583–3724 |
| F ! | Change operation mode | both | `F !<Report><MODE><SKIPNUM>` (1 char each). Report 0 = do not send MODE ("only used for test purposes"), 1 = send MODE/LOWPOWER-MODE. MODE 0 normal/1 battery saving. SKIPNUM = 2^n, n 0–4 | Example in text `F !113` (rendered p.83; the .txt shows only `)` at L3745); figure `F !000` ↔ `F !000`. E on illegal values | L3734–3854 |
| P | Type-test parameter list | both | PC `P`; RM `P SP <list>` | "type test functions … should only be used during type testing and must be disabled for normal use". Order: Slot_length, Timeout_short, Timeout_long, Free_slots, Rand_slots, Current_base(2), Chosen_slot, Max_access, Max_rep, Priority, Seq no up, Seq nos down (16), Upfreq(2), Dofreq(2), Flexlist(21), Grouplist(45) | L3864–3941 |
| PA01 | **Radio parameters** | both | PC `PA01`; RM `PA01 <list>` | See B.3. Unavailable → zeros or blank | L3951–4178 |
| PA02 | Identity parameters | both | `PA02` → TMAN(3), **ESN(4)**, FLEXLIST(21), GROUPLIST(45), SEQ_NUM_UP(1, 0–14, +1 per `<MRM>`), SEQ_NUM_DO1–15(16) | ESN = 8-bit manufacturer code, 6-bit model, 18-bit security number "displayed using an algorithm". Example `PA02 F42EA1 ,8DE66B00 ,…` | L4182–4326 |
| PA03 | **Channel lists** | both | `PA03` → CHANNEL_LIST (01 DEFAULT, 02 CURRENT, 03 TEMP_DEFAULT; "responds with the list it is currently evaluating"), NO_CHAN_IN_LIST(2), NO_CHAN_IN_COM(1), CHn_UPFREQ/CHn_DOFREQ pairs | CURRENT_LIST is "Received by the mobile terminal in the `<SVP>` frame … neighbouring base radio stations … in signal strength order". Examples L4485, L4559, L4575 | L4336–4576 |
| PA04 | **Power control** | both | `PA04` → Pmax dBm, RSSI_OFFSET, ROAM_VALUE (dBµV of CURRENT_BASE), GOOD_BASE (incl. offset), TXADJ, TXPOW (from `<SVP>`), Pout dBm | Example `PA04 ,1E ,03 ,17 ,15 ,19 ,00 ,1E` = 30 dBm, 3 dB, 23 dBµV, 21 dBµV, 25 dB, 0 dB, 30 dBm | L4579–4669 |
| PA05 | **Roaming parameters** | both | `PA05` → NO_BASE_IN_LIST, CURRENT_BASE_ID (bits 0–5 area, 6–11 base), ROAMING_VALUE_CURRENT, then DO_FREQ_CHn + ROAMING_VALUE_CHn in descending order | Example `PA05 0F ,00CF ,30 ,0E4E ,19 ,…` (current base 3, area 15, 48 dB) | L4679–4837 |
| PA06 | **Test functions** | both | `PA06 <func 2 dec>[,params]` | 01 request current_base (reply 2 B); 02 set current_base (lock); 03 disable base_search_mode; 04 enable it; **05 clear all dynamic Mobitex parameters**; 06/07 enable/disable REPMAP copy (unsol. `PA06 06,…` per `<REB>`); 08/09 loudspeaker; **10 request NUMRET** (reply `PA06 10,<n>`); **11/12 start/stop scrambling-sequence transmission**. Examples `PA06 01 ,00CF`, `PA06 06 ,0F ,0F ,14`, `PA06 10 ,05` | L4842–5042 |
| PA07 | Battery-saving params | both | `PA07` → CYCLE_TIME, TIME_TO_NEXT, TRANSACTION_TIME (×250 ms), EVAL_CURRENT (s), EVAL_OTHERS (RSSI periods) | Example `PA07 28 ,27 ,30 ,3C ,03` | L5052–5138 |
| PA09 | **INVALID_LIST** | both | `PA09` → MAXREJ, REJTIME (×5 min), RSSI_PROC, COUNT, then [base ID/CH (2), REPCOUNT, REPTIME] × N | "INVALID_LIST parameter used in the repetitive roaming prevention algorithm"; MAXREJ = "maximum number of rejections on a channel or a base station before it is marked". Example `PA09 03 ,06 ,01 ,02 ,OF29 ,01 ,00 ,OF31 ,03 ,02` (letter O as printed; read as 0F29/0F31 = 3881/3889 per the labels) | L5148–5257 |
| PA10 | MODE/SKIPNUM read | both | `PA10` → MODE (1 normal, 2 battery saving), SKIPNUM n | Note: different encoding from F A01, F Y and F ! | L5267–5291 |
| K (KM, KS) | Rx/tx frequency number | PC→RM | `KM SP <3 hex>` receive; `KS SP <3 hex>` transmit; range 001–617 hex (1–1559) | "used to set up the frequency pair". E if not implemented | L5294–5354 |
| KA (KAB, KAM, KAS) | **Force FBI / DOFREQ / UPFREQ** | PC→RM | `KAB <FBI 1 B>`, `KAM <DOFREQ 2 B>`, `KAS <UPFREQ 2 B>` (figure label for KAS reads "FBI" but the example gives an UPFREQ) | "for test purposes … overrides and disables the roaming algorithm, and link layer channel orders, such as `<BKD>`, `<BKT>` and `<BBT>`. … locked … until it is powered down". FBI in INFO MPAK not affected. Example `KAB 04` "FBI=4 (900 MHz, 8Kbit/s", `KAM 0E4D` (3661), `KAS 021D` (541) | L5364–5457 |

### B.3 Parameters exposed from received radio frames (item c: last received SVP/FRI etc.)

PA01 (L3984–4178) is the only command that labels each value with the radio frame it comes from:

| Parameter | Source frame | Meaning (doc) |
|---|---|---|
| TIMEOUT | `<BKD>` | traffic-channel access: return to original channel if no ACK in TIMEOUT s |
| SLOT_LENGTH | `<FRI>` | (32/bitrate) × SLOT_LENGTH |
| FREE_SLOTS, RAND_SLOTS | `<FRI>` | slots per FRI cycle |
| MAX_REP | `<FRI>` | "maximum number of retransmissions before a packet is considered failed. If no acknowledgement is received after MAX_REP retransmissions, the radio modem starts evaluating other base stations." |
| MAX_ACCESS, MAX_SPEECH | `<FRI>` | blocks allowed without access request |
| TXPOW | `<SVP>` | power decrease 0–255 dB; "0 is used until the signal is received" |
| RSSI_PROC, RSSI_PERIOD, SCAN_TIME, BAD_BASE, GOOD_BASE, BETTER_BASE | `<SVP>` | roaming algorithm parameters |
| QPOS | `<VKT>` | speech queue position |
| CURRENT_BASE (2 B) | `<SVP>` | "Base and Area ID … Derived from the frame head of a ROSI frame" (bits 0–5 AREA_ID, 6–11 BASE_ID) |
| CHOSEN_SLOT | internal | random slot |
| PRIO | `<FRI>` `<SVP>` `<TST>` | "give access only to mobile terminals above a stated priority level … four priority groups … normal or raised state. The sending radio modem will change to a raised state when MAX_REP is exceeded." |
| UPFREQ, DOFREQ | `<SVP>` | current channels |
| ACCESS_CHANNEL_UPFREQ/DOFREQ | `<BKD>` | channel after change-channel order |
| NETWORK ID (TX), NETWORK ID (RX) | `<SVP>` | "derived from the frame head of a ROSI frame sent from the base" |
| Area ID | `<SVP>` | ditto |

PA01 parameter order. The header line (L3984–3986) lists TIMEOUT, SLOT-LENGTH, FREE-SLOTS, RAND-SLOTS, MAX-ACCESS, MAX-SPEECH, TXPOWQ, RSSI-PROC, RSSI-PERIOD, SCAN-TIME, BAD-BASE, GOOD-BASE, BETTER-BASE, QPOS, CURRENT-BASE (no MAX_REP). The example (Figure 125, p.91, checked on the rendered page) has 25 values, and its labels give this order:
`PA01 0A ,11 ,05 ,05 ,08 ,01 ,00 ,00 ,01 ,05 ,0F ,01 ,05 ,06 ,00 ,00CF ,03 ,00 ,02FB ,0F2B ,01E2 ,0E12 ,BF33 ,B433 ,0F` =
TIME_OUT 10 s, SLOT_LENGTH 68 ms, FREE_SLOTS 5, RAND_SLOTS 5, **MAX_REP 8**, MAX_ACCESS 1, MAX_SPEECH 0, TXPOW 0 dB, RSSI_PROC continuous, RSSI_PERIOD 100 ms, SCAN_TIME 1.5 s, BAD_BASE 1 dB, GOOD_BASE 5 dB, BETTER_BASE 6 dB, QPOS 0, CURRENT_BASE base 3/area 15, CHOSEN_SLOT 3, PRIORITY 0, UPFREQ 763, DOFREQ 3883, ACCESS_CHANNEL_UPFREQ 482, ACCESS_CHANNEL_DOFREQ 3602, NETWORK ID (TX) BF33 "=RMDUS", NETWORK ID (RX) B433 "=RMDUS", AREA ID 15. (This order is taken from the example, not from the header.)

Other "received-from-network" values:
- QA02 current base_id, area_id, roaming_value, frame sync mobile rx (L3547–3573).
- PA03 CURRENT_LIST from `<SVP>` (L4422–4428).
- PA04 TXPOW "power reduction order sent from the base station in the `<SVP>` frames" (L4637).
- PA07 timings from `<SVP6>` (L5103–5117).
- PA06 10 NUMRET from `<ABD>`, `<ABT>`, `<ABL>` access frames (L4994–4999).
- F 03 answer gives NID BASE + operator name.

No command returns a raw dump of the last FRI/SVP frame.

### B.4 Example values printed in the document (document examples, not Palm/VIIx values)

- F 03 example: `F 03B433RAMUS` (NID BASE B433, operator "RAMUS") (L3344).
- PA01 example NETWORK ID TX = BF33, RX = B433, both labelled "RMDUS" (p.91).
- F R example `F R0123,4567` (L2368).
- KA example: FBI=4 "(900 MHz, 8Kbit/s", DOFREQ 3661 (0E4D), UPFREQ 541 (021D) (L5441–5452).
- Channel pair examples: PA03 CURRENT_LIST pairs 021D/0E4D … 0221/0E51 (541/3661 … 545/3665) (L4485); DEFAULT_LIST pairs 01E1/0E11 … (L4559); F T example pairs 01E6/0E16, 01E7/0E17, 01E8/0E18 (L2579). QA03 example `0F45 0315` (L3632). K-command range 001–617 hex (L5350); QA03 range 0001–1FFF (L3645).

---

## (c) Status / error codes

### C.1 F K / N / R error codes (MASC 3.4.52, L5461–5653, p.113–116)

The table text says unsolicited codes are marked "1" (idle) and "2" (other states, e.g. buffer full) (L5470–5472), but the table itself uses `*` = "may be received by the PC during any state" and `#` = "during specific states like buffer full conditions but not directly as a response to a packet" (L5648–5653). Codes 00–4F have reserved meanings; 50–FF are free except those listed (L5475–5476). Markers are copied exactly below.

| Code | Mark | Description (doc) |
|---|---|---|
| 01 | * | DIE mode. Ordered from the network. |
| 02 | * | LIVE mode. Ordered from the network. |
| 03 | | (blank in document) |
| 04 | | MANUAL mode. The radio modem is in manual mode and not in contact with the Mobitex network. |
| 05–09 | | Reserved |
| 0A | * | Transmit buffer space upper limit reached … cannot receive more MPAKs from the network. |
| 0B | * | Buffer/memory free. |
| 0C | | Receiver buffers for data from PC are full. |
| 0D | # | Receiver buffers for data from PC are free. |
| 0E, 0F | | Reserved |
| 10 | | Returned command during DIE mode. |
| 11 | | Returned command during SPEECH mode. |
| 12 | | Returned command during MANUAL mode. |
| 13 | | MPAK returned … transmit memory space buffer full. |
| 14, 15 | | Reserved |
| 16 | | Login request denied, MAN already exists in the FLEXLIST. |
| 17 | | Login request denied. The FLEXLIST is full. |
| 18 | | MPAK sender MAN is not the TMAN nor in the FLEXLIST. |
| 19–1D, 1F | | Reserved (1E is not listed) |
| 20–4F | | Reserved |
| 51 | | Illegal MPAK type, must not be transmitted. |
| 52 | | Illegal MPAK state. |
| 53 | | Illegal MPAK flags. |
| 54 | | Illegal sendlist. |
| 55 | | Illegal MPAK length. |
| 56 | | Illegal addressee in MPAK. |
| 61 | | TEMP_DEFAULT_LIST received from PC is incorrect. |
| 62 | | MPAK returned on command (frame FI or FO). |
| 63 | | User tries to change into already ACTIVE mode (normal/battery saving mode). |
| 64 | | (blank in document) |
| 65 | | Mode change already in progress. |
| 66 | | Invalid network ID. |
| A0 | | Transmit buffer full (not enough memory for max-length MPAK). |
| **E0** | | **Unsuccessful radio transmission.** |
| F0 | | Transmit buffer full (number of MPAKs exceeded). |
| F1 | * | Modem battery OK. |
| **F8** | | **The radio modem's transmitter has been turned off.** |
| F9 | * | Incompatible radio transceiver module (non-integrated only). |
| FA | * | Radio transceiver low battery. |
| FB | * | Modem battery low. |
| **FC** | * | **Fatal radio error (unrecoverable fault in the radio transceiver).** |
| **FD** | * | **Other error. The radio modem is not able to transmit any MPAKs.** |

Other code usages in the text: `F KA0` = transmission buffer full (L6575, L9620). Note that A0 is in the table, and the text writes "F KA0" / "F KA 0". "F K66 - Illegal Network ID" is recommended for F 03 (L3291). `F K62` appears with F I/F O (L1903, L2162). `F K01`/`F K02` are converted DIE/LIVE (L8969–8970, L10336, L10357). The network "stop sending user traffic" and "resume user traffic" orders reach the PC as F K frames (L6532–6542).

### C.2 Unsolicited modem→PC indications (collected)

| Frame | When (doc) | Loc |
|---|---|---|
| `F F` | modem is in contact with the network. Also sent when going into coverage while QA03-locked | L1766, L3599 |
| `F G` | no contact, roaming started | L1799–1800 |
| `F S o,c` | at start-up, and on traffic-area status change. F S1,x "each time the radio modem sends an F F-command, or does a seamless roaming into a new traffic area" | L2413–2458 |
| `F A01,xx` | whenever the radio changes operating mode | L1678–1679 |
| `F K<code>` | codes marked * / # (C.1); DIE → F K01, LIVE → F K02 | L5468–5473, L8969 |
| `F H[id]` | MPAK sent | L1868 |
| `N …` / `R …` | MPAK not sent / rejected | L1271ff, L1376ff |
| `F O` | buffers empty, powering down | L2212 |
| `F P`, `F Q`, GROUPLIST, FLEXLIST (as M) | start-up after the F P request; "may spontaneously inform … MASC device identity, GROUPLIST, FLEXLIST etc." | L2288–2290, L9058–9064 |
| `PA06 06,…` | per `<REB>` when REPMAP copy enabled | L4917–4923 |
| DCD line | when `F W01` is set: asserted only in coverage | L2730–2733 |
| RI line | modem has data and RTS is inactive | L407–409 |

### C.3 MPAK traffic states (byte 7 bits 6–8; L6028–6135)

0 OK, 1 FROM_MAIL, 2 IN_MAIL, 3 NO_TRANSFER, 4 ILLEGAL, 5 CONGEST, 6 ERROR. The numbers are confirmed by the dialogue text: L6381, L9894–9897, L9948–9958. "must always be set to zero when a packet is to be sent" (L6032). The text says "seven different states" (L6029–6030) and "one of the following eight states" (L6045).

---

## (d) Transmit-related statements (verbatim or near-verbatim, with locations)

### D.1 When the modem transmits on its own

- Power-on: "Power is turned on by raising the DTR-signal" (L432). The modem "should activate itself by automatically transmitting an ACTIVE packet … When it is switched on; When the terminal's buffer has space for at least 6 messages …; When the data link layer … indicates that the terminal should activate itself … lost contact … and the contact is re-established with the same base station again (while in express mode). Also in all cases when a mobile terminal roams to or from a donor base station and its corresponding Frequency Translation Repeater." (L6347–6366)
- ACTIVE criteria (5.3.8): turned on; reception buffer emptied; "When contact with the network is re-established after having been broken"; generated by PC. "**The transmission of ACTIVE may be delayed**, see … Activation/Inactivation" (L7674–7682). Bytes 9–12 = ESN, "must be set to 0 (zero) by the application … The electronic serial number will be set by the radio modem" (L7722–7723).
- **BORN** (5.3.7): "The radio modem is in the unborn state … when it is powered for the first time, switched to operate on another Mobitex network or when any of its stored network layer parameters (that is DIE/LIVE state, GROUPLIST, FLIEXLIST, AREALIST) have been lost. If any of the stored network parameters are lost, BORN replaces ACTIVE or ROAM until GROUPLIST is received." Checksum failure at power-up → unborn → BORN sent. Network checks ESN: success → LIVE then GROUPLIST; failure → no LIVE/GROUPLIST, "but may send a DIE instead (depending on the network configuration)" (L7605–7630).
- **ROAM** (5.3.13): "decided to send ROAM according to the roaming algorithm procedure in the mobile terminal link layer or … received ROAMORD"; the network "registers roaming … also checks the ESN" (L7927–7933).
- **LOWPOWER** replaces ACTIVE, BORN, ESNINFO, INFO, MODE, ROAM "when a portable radio modem uses the extended battery saving protocol", only if the base supports it (L8662–8674). The base signals support with "REVISION INFO" in `<FRI>`/`<SVP3>`: "set to 1 or higher … supports …; if set to 0 … not supported. … must only be used … when it has received a `<FRI>` or `<SVP3>` frame with the REVISION INFO field set to 1 or higher." (L10530–10536). With REVISION INFO ≥ 1, "the SKIPNUM value must be sent … in one of the subtypes of … LOWPOWER" (L10676–10678).
- Response to `<SVP5>`: "If the base radio station supports the new functionality the radio modem shall respond with an MPAK LOWPOWER, subtype ACTIVE. If … does not support … MPAK ACTIVE." (L10759–10762)
- `<SBF_ACK>`: two sent instead of one `<ACK>` under poor conditions; "must not be used if the extended battery saving protocol is not supported" (L10645–10653).
- Multiple `<ATD>`: after sending `<ABD>`, on `<ATD>` → `<MRM>`; a second `<ATD>` → `<MRM>` repeated (L10639–10641).
- F B: "The radio modem sends an ACTIVE packet to the network." (L1724). F U on: ACTIVE after the transceiver is turned on (L2679–2681). F M re-enable: "it will transmit either an ACTIVE or ROAM packet" (L2089–2091). QA03 lock: "send a ROAM packet if the newly locked channels are different" (L3590–3592).
- INACTIVE: before power-off, when the reception buffer is full, or when the PC generates it (L7735–7738). F N and F O also send it (L2106, L2209). "If contact is lost during an attempt to transmit the INACTIVE packet no further attempts are made. If contact is already lost … no transmission at all is attempted." (L6343–6345)
- Modem-generated MPAKs "are used for radio communication purposes only, and will not be described in this manual" (L9013–9015). Radio-control packets are "handled entirely within the radio modem. No information will be sent to the PC." (L9023–9024)

### D.2 Things the documents say block or inhibit transmission

- **F M transmitter off**: "the radio modem will not attempt to transmit either ROAM or ACTIVE, or any other packets, when a cell change is performed. … Packets received from the PC during transmitter off has to be returned … in an N-frame with the error code set to F8. … **The state of the transmitter will be stored at power down.**" (L2077–2092, p.46)
- **DIE**: "the terminal must not send any user traffic (PSUBCOM, PSOSCOM). Only DTESERV packets are permitted until a LIVE packet has been received." (L7787–7790). DIE/LIVE state is stored at power-off (L2207–2208) and is reported by F 01 (L3190–3192). Error 10 = "Returned command during DIE mode" (L5526).
- **MANUAL mode**: F K04 "manual mode and not in contact with the Mobitex network" (L5497). F K12 = returned command during MANUAL mode (L5530). "In manual mode MPAKs should be returned by the N-command." (L1304). F N enters manual radio mode (L2106); F B leaves it (L1724–1726).
- **No contact**: "If the link layer in the radio modem has lost contact with the Mobitex network, and a data packet is sent from the PC, the packets will be returned." (L6518–6519). F O with no contact: MPAKs returned by N (L2206).
- **Network stop-user-traffic order**: "When the radio modem enters this state, no data packets will be transmitted … until the radio modem receives a 'resume user traffic' order" (L6532–6538).
- **AREALIST**: bitmap of valid area IDs 0–63 is passed to the link layer roaming algorithm; Command 0 = "invalid area IDs must not be used", 1 = may be used at different fee. "If both the Bitmap and the Command is set to zero (0), this means that the mobile terminal is not allowed to operate any traffic area and roam into any base station." On a local network change the terminal resets AREALIST to all-valid (L8439–8492). F S1,0 / F S1,1 = no subscribed traffic area available (L2423–2429). PA06 05 resets AREA LIST to ALL AREAS (L4956).
- **PRIO**: "Used to give access only to mobile terminals above a stated priority level" (source `<FRI>`/`<SVP>`/`<TST>`) (L4085–4091).
- **MAX_REP**: after MAX_REP retransmissions without ACK the modem "starts evaluating other base stations" (L4017–4021).
- **INVALID_LIST**: channels/bases marked after MAXREJ rejections, for REJTIME × 5 min ("repetitive roaming prevention algorithm") (L5153–5171).
- **QA03 abort**: one reason given is "unsuccessful transmission on the specified UP_FREQ" (L3699–3703).
- **KA lock** "overrides and disables the roaming algorithm, and link layer channel orders" until power-down (L5370–5373). PA06 03 (disable base_search_mode): "lock on to a specific base station as currently defined in CURRENT_BASE and not to roam to other base stations. The lock state is maintained until a 'PA06 04' command is issued or the radio modem is powered down" (footnote 2, L4947–4950). PA06 02 (set current_base): "The CURRENT_BASE is not permanently set and may be changed by the base evaluation process in the roaming algorithm" (footnote 1, L4944–4945).
- **Transmit buffer full**: N with 13 (L9654–9675), F KA0 (L6575), A0/F0 (L5601–5611).
- **F 03 / F R**: unknown NID or name → F K66 and stays on the current network (L3289–3292). F R with an unknown ID → standard list if available, otherwise last set (L2372–2377).
- **FD**: "Other error. The radio modem is not able to transmit any MPAKs." **FC**: fatal radio error. **E0**: unsuccessful radio transmission (L5604–5644). The document's own example of a transmit failure without sequ-id (Figure 22, L1319–1325, p.29) is PC `M` → RM `F KE0` then `N`.
- Roaming criteria: "The criteria for evaluating other base radio stations and when to roam into another base radio station are **not defined in this document**. However, the parameters GOODBASE and BADBASE should not be used, since the radio modems in paging-like applications may work at lower signal levels than specified in these parameters." (L10657–10660). On roaming in, the modem checks REVISION INFO in `<FRI>`/`<SVP3>` (L10662–10667). If `<SVP6>` frames are lost within TLeaveCurrentBase = SKIPNUM × EVALUATE_CURRENT … "it should begin quick channel monitoring (roaming)" (L10682–10692). SVP6 monitoring rule `((MAN div 4) - SVP6NUM) mod SKIPNUM = 0` (L10706).

### D.3 Things that force or test transmission (as described)

| Means | Effect described | Loc |
|---|---|---|
| `F B` | modem sends ACTIVE | L1724 |
| `F M` on (after off) | sends ACTIVE or ROAM | L2089–2091 |
| `F U01` (non-integrated) | ACTIVE after transceiver on | L2679–2681 |
| `F !1xx` | sends MODE / LOWPOWER-MODE; report 0 "only used for test purposes" | L3775–3782 |
| `F Y` | involves "sending a Mode packet to the network" | L2902–2903 |
| M-frame with ACTIVE MPAK built by PC | "An ACTIVE packet is generated by the PC" (bytes 9–12 = 0) | L7679, L7722 |
| QA03 lock | ROAM if channels differ; reports UP_FREQ transmission failure as status | L3590–3592, L3699–3703 |
| PA06 05 | clear dynamic params: AREA LIST all, NETID first per operator config, TEMP_DEFAULT/CURRENT lists empty, frame seq 1/1, NORMAL MODE, **BORN/UNBORN = UNBORN ("The first message that will be sent to the network is BORN")**, buffers erased. Non-dynamic (ESN, TTI, FBI, TXADJ, channel class) → manufacturer/operator values | L4914–4985 |
| PA06 11 / 12 | "continuously transmit the scrambling sequence (or pseudo-random sequence pattern)" until PA06 12 or power-down; "only … in a test environment. A radio modem's transmitter may be damaged if … tested for a prolong period" | L4937–5005 |
| PA06 10 | NUMRET = "number of retransmission attempts completed when accessing a channel" | L4931–4999 |
| PA06 06/07 | REPMAP copy for every `<REB>` received or sent | L4917–4992 |
| KAB/KAM/KAS, KM/KS | force FBI and channels "for test purposes" | L5294–5375 |
| P | type-test dump; "must be disabled for normal use" | L3865–3869 |

### D.4 Power-on / start-up sequence (MASC)

- DTR raises power (L432); DSR = on (L399).
- Link: INIT/B exchange → PC sends `F P` (MANREQ) → modem sends `F P<TMAN>`, then `F QMCU`, then M(GROUPLIST), M(FLEXLIST). Queued MPAKs may come first (L9055–9191, L9479–9499).
- Stored at power-off: DIE/LIVE state, GROUPLIST, FLEXLIST, AREALIST (L2207–2208). Transmitter state (L2092). QA03 lock "must not be reset during a power-cycle" (L3594). The F X bit rate is not stored (L2791–2793).
- F S indication required at start-up (L2413–2414).
- "At power up it is recommended that the information stored in the network layer is checked against the checksum …" → BORN (L7616–7620).

### D.5 MPAK format (item 3)

- Max 560 bytes (L5816). Header 8 bytes (Figure 156, L5931–5960):
  - bytes 1–3 sender MAN; bytes 4–6 addressee MAN (binary, never swapped in returns, L5976–5978).
  - byte 7: bits 1–4 subscription flags (b1 MAILBOX_F, b2 POSACK_F, b3 SENDLIST_F, b4 UNKNOWN_F), b5 reserve = 0, b6–8 traffic state (L5991–6032).
  - byte 8: bits 1–5 packet type, b6 EXTERN_F, b7–8 packet class (0 PSUBCOM, 3 DTESERV; PSOSCOM not described) (L6137–6195, L5770–5773).
- Address list bytes 9–30 (1 count + 7×3) when SENDLIST_F (L6205–6230).
- MAN reservations: 0 unused, 1 network, 2–6 external, 7 All-Terminals Group, 8–20 external, 21–99 999 future, 100 000–16 777 216 subscriptions (L5898–5906).
- Time field: 3 bytes, Mobitex minutes since 12.31.1984 midnight; set to 0 by the PC (L6689–6751).
- Packet types (L6140–6177). PSUBCOM: 1 TEXT, 2 DATA, 3 STATUS, 4 HPDATA; EXTERN_F = 1 type 1 EXTPAK. DTESERV: 1 LOGINREQ, 2 LOGINGRA, 3 LOGINREF, 4 LOGOUT, 5 LOGOUTORD, **6 BORN, 7 ACTIVE, 8 INACTIVE, 9 DIE, 10 LIVE, 11 ROAMORD, 12 ROAM**, 15 GROUPLIST, 16 FLEXREQ, 17 FLEXLIST, 18 INFOREQ, 19 INFO, 20 TIME, 21 AREALIST, 22 ESNREQ, 23 ESNINFO, 24 MODE, 31 LOWPOWER.

DTESERV packets relevant to registration, with the byte-7/byte-8 bit figures as printed (bit 8 … bit 1):

| Packet | Dir | Len | byte 7 | byte 8 | Body | Loc |
|---|---|---|---|---|---|---|
| BORN | T→N | 12 | 00000000 | 11000110 | bytes 9–12 ESN | L7597–7661 |
| ACTIVE | T→N | 12 | 00000000 | 11000111 | bytes 9–12 ESN (PC sets 0) | L7665–7723 |
| INACTIVE | T→N | 8 | 00000000 | 11001000 | none | L7726–7770 |
| DIE | N→T | 8 | 00000000 | 11001001 | none | L7774–7821 |
| LIVE | N→T | 8 | 00000001 (MAILBOX_F) | 11001010 | none | L7825–7874 |
| ROAMORD | N→T | 8 | 00000000 | 11001011 | none | L7878–7909 |
| ROAM | T→N | 12 | 00000000 | 11001100 (L7945) | bytes 9–12 ESN | L7919–7955 |
| GROUPLIST | N→T | 54 | 0000000x | 11001111 | byte 9 count, 15×3 MAN; MAN 1 = All-Terminals Group | L7959–8021 |
| FLEXREQ / FLEXLIST | N→T / both | 8 / 30 | 00000000 | 11010000 / 11010001 | FLEXLIST: count + 7 MANs | L8031–8146 |
| INFOREQ / INFO | N→T / T→N | 8 / 44–46 | 00000000 | 11010010 / 11010011 | INFO: count + 7 MANs (bytes 9–30), technical info bytes 31–44 (incl. byte 40 "radio: FBI", byte 44 channel class 4/5), bytes 45–46 duplex spacing (class 5) | L8156–8328 |
| TIME | N→T | 11 | 00000000 | 11010100 | bytes 9–11 time | L8331–8380 |
| AREALIST | N→T | 17 | 00000000 (MAILBOX_F raised per text) | 11010101 | bytes 9–16 bitmap a64..a1, byte 17 command | L8384–8492 |
| ESNREQ / ESNINFO | N→T / T→N | 8 / 12 | 00000000 | 11010110 / 11010111 | ESNINFO bytes 9–12 ESN | L8495–8572 |
| MODE | T→N | 9 | 00000000 | 11011000 | byte 9: 0 EXPRESS, 1 POWER SAVING | L8582–8657 |
| LOWPOWER | T→N | — | SSS TTTTT (SKIPNUM/MODE + subtype) | 11011111 (Fig.194) | subtype body = body of the replaced MPAK | L8661–8950 |

LOWPOWER details: SSS 000/001/010/011/100 = battery saving with SKIPNUM 1/2/4/8/16; 111 = normal mobile mode. TTTTT subtype = type code of the replaced MPAK: 00111 ACTIVE, 00110 BORN, 10111 ESNINFO, 10011 INFO, 11000 MODE, 01100 ROAM (L8712–8760).

Discrepancies in the document's own figures (recorded, not resolved):
- LOGINREF byte 8 printed `11000111` (type 7) while the table gives type 3 (L7483 vs L6150; confirmed on rendered p.153).
- EXTPAK byte 8 printed `11000011` (class 3) with body "personal subscription MAN", while the text gives PSUBCOM + EXTERN_F type 1 (L7271–7279 vs L6144; confirmed on rendered p.149).
- LOWPOWER subtype ACTIVE: byte 8 printed `11011100` on p.178 (checked on the rendered page). The other subtypes and Fig.194 show `11011111`.
- LOWPOWER subtype ROAM shows ESN as "bytes 9 to 11" (L8946); the others show 9–12.
- MODE figure is captioned "MODE generated by the network" though the sender is the terminal (L8655).
- INFO technical-info note refers to "byte 8" for output power, but the table puts it at byte 38 (L8327 vs L8278).
- Mode encodings differ: F A01 (01 normal / 02 power save), F Y (00 / 01), F ! (0 / 1), PA10 (1 normal / 2 battery saving), MODE MPAK (0 EXPRESS / 1 POWER SAVING).

---

## (e) MobiOne capabilities (MOG)

- Purpose: "handles downloading of firmware files and Java byte code as well as configuration data, for Ericsson developed radio modems … M10x0, M20x0, M21x0 M30x0 and M40x0." (L60–63). Three use cases only: configuration download, firmware download, Java byte code download (L278–281).
- GUI (L231–248, p.8):
  - Modem row: red cross "No modem connected" / green tick "Serial modem connected" or "Serial modem M30x0 connected".
  - Port list COM1–4 / PC-Card.
  - "Prepare/Retry new modem" button.
  - Select configuration / Select firmware buttons.
  - MAN number box: default 0, except M30x0 "where the actual MAN is presented". It is editable only in Security Level 1 (L66–67, L214, L221, L348–350).
- Progress states: "Detecting modem", "Booting modem", "Preparing modem", "Finished" (L293–294); "Writing configuration" (L400–401); "Erasing flash memory", "Writing firmware", "Writing Java Code", "Finish" (L437–440, L482–485).
- M30x0 modes (only in the Figure 4/5 dialog images on PDF p.11, not in the .txt): firmware download mode vs configuration download mode, selected at power-on by **system connector pin 26**: "floating or a logical 1" = configuration download mode; "ground (logical 0)" = firmware download mode. Then press "Prepeare/Retry new modem" (sic).
- Installed files include Binprotocol.dll ("32-bit Device Driver DLL for M30x0 serial radio modems"), Bootser.ram, Bootpcm.ram, Dsystser, Dsystpcm, Flashload.axf, M21drv32.dll, M21vdd95.vxd, Mobitex.inf (L146–174).
- Error messages are pop-up dialogs (example: COM port busy) (L502–512).
- **Negative finding:** the guide does not describe any radio or network status display (no RSSI, coverage, base, channel, network ID or registration state), any test/diagnostic function, or any MASC command. It does not say which protocol it uses to talk to the modem. The guide does not mention the file name `MobiOne_lv2_r3a.exe`.

---

## (f) Open questions (gaps in the documents)

1. The roaming algorithm (when the modem decides a base is usable or roams, and what it needs from FRI/SVP before transmitting) is explicitly "not defined in this document" (L10657–10658). Only parameter names and sources are given (PA01 table).
2. MPAKs and radio frames generated by the modem itself "will not be described in this manual" (L9013–9015). No air-interface frame formats (FRI, SVP*, ROSI, MRM, ABD, ATD, ACK, BKD, REB, SBF_ACK, …) are defined. They are only named.
3. "The transmission of ACTIVE may be delayed" (L7681). The referenced section 4.4.2 gives the triggers but not the delay conditions.
4. F M parameter width is inconsistent (1-char field, 01/02 table, `F M0` example). There is no read-back command for transmitter state, and the only state-related code is F8 on returned packets.
5. There is no command to read BORN/UNBORN state directly. F 01 gives only contact + DIE/LIVE, and PA06 05 can force UNBORN.
6. INIT/IACK frame formats are not defined (only referenced).
7. F K codes 03 and 64 are blank; 1E is absent; the "1"/"2" vs `*`/`#` marking is inconsistent.
8. There is no statement about how the modem reacts to a base with an unknown or mismatched network ID beyond F R/F 03 behaviour (standard list / F K66), and none about how NID TX/RX relate to the "Frame sync, mobile rx" in QA02.
9. Neither document mentions the Palm VIIx, its radio, or whether the Palm VIIx radio exposes a MASC interface or any of these commands. MASC applies to "radio modems" (Mobidem, M1000 mentioned L8597); MobiOne lists only Ericsson M10x0–M40x0.
10. PA01 header order vs example order differ (MAX_REP missing from the header). Section B.3 uses the example order.
11. "8 kbps only" applies to QA01/QA02. FBI=4 is described as "900 MHz, 8Kbit/s" in the KA example only. No other band/FBI table is given.
