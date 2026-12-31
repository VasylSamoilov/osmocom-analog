# 15 — Standard conformance: what MIS and MASC specify, and what the base does

What the Mobitex standard asks of a base and network, and whether osmocom's base (`src/mobitex/`) does it.
Code read: the tree of 2026-12-15; the rows on traffic states, the time stamp, LOGINREF, MODE and LOWPOWER checked again on 2026-12-18, and the rows on TIME, personal subscriptions and login, groups, UNKNOWN_F and POSACK_F after the changes of that day; the rows on modulation, the free cycle, the uplink timeline, MAX_ACCESS, switching and the gateway after the changes of 2026-12-19/20 (08 §12).
Each "Implemented" was checked in the code, not only in the docs.

## 0. How to read this

**Scope.** Base mode only (`--direction base`). A decoder or builder that only the mobile mode uses does not count as Implemented for the base. Mobile-terminal requirements (roaming algorithm, BIC_TIME, MASC commands of the modem) are listed as Not applicable.

**Status** (exactly one per row):
- **Implemented**: the code does what the source says.
- **Partial**: part of it, or with a different value or a narrower case.
- **Not implemented**: the code does not do it.
- **Not applicable**: a mobile-side rule, hardware, or something that needs more than one base.

**Sources.**
- `MIS Lnnnn` = the text version (pdftotext -layout) of the MIS open version `mis_open`, `MASC Lnnnn` = `…/MASC_Guide.txt`, `syspres Lnnnn` = `…/mobitex_syspres.txt` (line numbers). Search them with `tools/mobitex/docsearch.py`.
- `01`…`14` = the other files in this folder (they give Palm VII behaviour and captures).
- [inf] = inferred, not read directly in a source.

**The radio chapters are missing.** MIS Open leaves out the physical and link layers: "The radio protocol specific parts have been omitted in this version" (MIS L742–746, L845–854). MASC names the radio frames but "will not be described in this manual" (MASC L9013–9015). So for every radio and link-layer row, the layout comes from other sources: Palm VII behaviour (06–08), real captures, BH 2008, MobyMon and the M3000 (03, 14). These rows name that other source and mark the layout [inf]. "Implemented" there means "as the Palm and the captures have it", not "checked against MIS".

**Code references** are `file:function`. "Logged" means decoded and shown, nothing else.

## 1. Radio / physical layer

| Feature | Standard (source) | Code (where, how) | Status | Why (if not) | Can be implemented? |
|---|---|---|---|---|---|
| Bit rate 8000 bit/s | MIS L3055 | `dsp.c:dsp_init_sender` (baud rate 8000), `mobitex.c:mobitex_frame_seconds` | Implemented | | |
| Modulation: GMSK, 12.5 kHz channels | MIS Open: omitted. Parsa: GMSK, BT 0.3, fd 2 kHz (03 §0.1) | GMSK with a Gaussian filter of BT 0.3, 2 kHz on a long run, 90° per bit (`libfsk/gmsk.c`, `dsp.c`), `--deviation` 2000 Hz; the fill between frames goes through the same filter. Offline on the base's TX IQ: adjacent channels −42.3 dBc, as ideal GMSK (08 §12.2) | Implemented [inf] | The parameters come from Parsa, not the MIS. The real Palm VII works with it on air (real-palm-run-2026-12-19.md) | |
| Channel numbers and FBI bands | MIS L9395–9419 (FBI), L9484 (US: 890 + 0.0125 × n MHz), L5464 (400 MHz), L7670 (800 MHz) | `frame.c:mobitex_fbi_to_freq` (FBI 0, 3, 4, 5), `main.c` `--rx-channel`/`--tx-channel`/`--fbi` | Implemented | | |
| FBI bits in UPFREQ (top 3 bits of the 16-bit channel) | MIS L10659–10660, L10874–10876 ("channel 481, FBI = 4 … '81E1'") | The SVP3 list and SVP2 carry plain channel numbers (`mobitex.c:mobitex_tx_svp`) | Not implemented | The SVP3 entry puts UPFREQ where the Palm does not read (next row); whether the Palm masks FBI bits is not known [inf] | Yes, after the SVP3 entry layout is fixed: OR `fbi << 13` into UPFREQ. Check on the emulated Palm first |
| Mobitex 1200 bit/s (national system channel) | MIS L2992–3033 | Removed: the base runs at 8000 bit/s only, there is no `--baud` option | Not implemented | No source gives its frame format or coding (§1.1). The Palm is 8 kbit/s only | No: needs a 1200 frame specification and a 1200 terminal |
| Bit sync: base 0xCCCC, mobile 0x3333, 16 bits | MIS Open: omitted. MOBITEX.TXT (03 §0.1) | Sends: `mobitex.c:mobitex_tx_head`, one repetition. Receives: `dsp.c:rx_sync_search` hunts for the last 8 bits of either bit sync followed by a known frame sync | Implemented [inf] | | |
| Frame sync = network ID, bits 17–32, the 18 MOA patterns | MIS L9118–9121, L5261–5301, L9151–9160 (B433) | `frame.c` `mobitex_frsyncs[18]` (the MIS table), `frame.c:mobitex_match_frsync` (also inverted polarity), `--frsync` default 1 = 0xB433 | Implemented | | |
| Separate TX and RX network IDs | MIS L21625–21632 (the FR command), L9156–9160 (MOB and BASE columns) | One `--frsync` for both directions | Partial | Every MIS table gives MOB = BASE | Yes, trivially (two options); no use known |
| Frame header: base ID 6 bits, area ID at bits 39–44, 4 control flags, (12,8) Hamming | MIS L3069–3072, L9249–9251 (area position only). Layout: BH, Palm (09 §0) | `frame.c:mobitex_encode_header`, `frame.c:mobitex_decode_header`. Base ID lands on bits 33–38, area on 39–44, flags on 45–48: consistent with MIS | Implemented [inf] | | |
| Base ID / area ID values | MIS L2352–2354 (64 areas); MASC L4075–4080 (CURRENT_BASE) | `--base-id`/`--area-id`, default 0/0 (`main.c`) | Implemented | The real Palm locked onto 1/1 on air; whether 0 is valid is open (09 §1) | |
| Roam signal "at least twice per second" | MIS L10459–10460, L10625–10635; syspres L1306–1318 ("roam flag"). Encoding: header CFlags bit 1 [inf] (08 §11.7) | A header-only frame with CFlags 2 at least every min(0.5 s, (SCAN_TIME × 100 ms − 100 ms) / 3) (`mobitex.c:mobitex_tx_roam_signal`); between frames the bits 1010... by default, unmodulated carrier with `--idle-fill carrier` (a real base's capture shows carrier) | Implemented [inf] | A frame in progress delays it; back-to-back MRMs (≤ 1 s each) can leave a gap longer than 0.5 s | Yes: send it between chained frames (small) |
| Withholding the roam signal to keep new mobiles off | MIS L10625–10635 | Always sent | Not implemented | One base, no load control | Yes: suppress CFlags bit 1 while the queues are full. Little use with one base |
| Data block: 18 bytes + CRC-16, (12,8) Hamming per byte, 20 × 12 interleave | MIS L3074–3080 ("each block is coded"); layout omitted. MOBITEX.TXT, BH, Palm (03 §0.1, 09 §0) | `frame.c:mobitex_encode_block`, `frame.c:mobitex_decode_block`, `frame.c:mobitex_fec_encode`, `frame.c:mobitex_crc_bit`, `frame.c:interleave` | Implemented [inf] | | |
| Scrambling: 9-bit LFSR, seed 0x1E, run on through all blocks of a frame | MIS L24614–24617 (PA06 11 names the "scrambling sequence", not its form) | `frame.c:mobitex_scrambler_bit`; reset once per frame in `mobitex.c:mobitex_tx_blocks` | Implemented [inf] | | |
| Blocks per frame: up to 32 | MIS Open: omitted. Parsa 1–32 (03 C6); the Palm takes 32 (mobitex.h) | `MOBITEX_MAX_BLOCKS` 32 | Implemented [inf] | | |
| Mobile RX→TX switch time ≤ 20 ms after a frame with the response flag | MIS L10238–10247 | The base measures each mobile's answer delay instead of assuming one (`link.c:link_measure`) | Not applicable | A mobile requirement; the base tolerates any turnaround | |
| Receiver sensitivity, mobile TX power steps, false-transmission protection | MIS L11018–11024, L9781–9849 | — | Not applicable | Mobile and hardware requirements | |

### 1.1 Mobitex 1200: what is known, and why the base does not have it

The original Mobitex ran at 1200 bit/s. What the documents say about it:

- **MIS** (L2992–3033): one line, "National System channel: 1200 bps system". No frame format, no coding. Its other 1200s are serial-port rates.
- **CML's company history** (mobitexcom-mobitexorg-cml_moa2001, p.9–11): 1200 baud FFSK, made with the FX409 modem, which uses tones of 1200 and 1800 Hz.
- **Parsa** (k-parsa-the-mobitex-packet-switched-radio-data-system, p.4): FFSK.
- **The 2008 Black Hat talk** (BH_US_08_OlleB_Mobitex_security_issues, p.3): some frame types are "deprecated values associated with features present in the original (1200baud) Mobitex".
- **Fraser and Popovski** (fraser-popovski-Mobitex, p.4): mention a 1200 bps system, without detail.

No document gives the frame format or the coding of Mobitex 1200.

**Unverified.** The base had a `--baud 1200` mode. It sent the 8000 baud frames at 1200 bit/s as 2-level FSK straight on the carrier (deviation 600 Hz, highest modulating frequency 2100 Hz), not as FFSK tones. It carried these values for Mobitex 1200, which were removed with the mode:

- bit sync: 8 bits, 0xAA from the base, 0x55 from a mobile;
- frame sync: 10 bits;
- base ID: 10 bits;
- data blocks: 6 bytes;
- CRC: 21 bits, polynomial 0x3B9FB5;
- FFSK centre 1500 Hz, shift 600 Hz.

These values were searched for, without finding a source, in the MIS, the MASC Guide, the Black Hat talk, Parsa, CML's history and MOBITEX.TXT (a hobbyist decoder's notes, which cover 8000 baud only). The captures in `old-mobitex/mobitex_iq` are all 8000 baud. Building the mode again needs a frame specification and a 1200 terminal to test against.

## 2. Link layer: the frames, one by one

MIS Open names the frames (`<MRM>`, `<ACK>`, NACK, `<REB>`, `<ABD>`, `<ABL>`, `<ATD>`, `<AKT>`, `<FRI>`, `<SVP1..6>`, `<BKD>`, `<TST>` …; 01 §4) and gives some of their parameters, but no layouts. Type codes: BH Table 1, confirmed by the Palm (mobitex.h).

| Feature | Standard (source) | Code (where, how) | Status | Why (if not) | Can be implemented? |
|---|---|---|---|---|---|
| Link control, primary block bytes 0–5 (MAN, RE bit, type, bytes-in-last-block, seq, block count) | MIS Open: omitted. BH, MobyMon, Palm (mobitex.h, 09 §0) | `frame.c:mobitex_build_link_control`, `mobitex.c:mobitex_mrm_stream`, `frame.c:mobitex_parse_link_control` | Implemented [inf] | | |
| `<MRM>` downlink: one data stream over the blocks, RE bit set, seq per mobile | MIS L3152–3158 (seq 0–15; a repeat with the same seq is deleted); MIS L3127–3131 | `mobitex.c:mobitex_mrm_stream` (RE = 0x80), `link.c:link_dl_seq_new` (seq 1..14 per mobile, kept for repeats) | Implemented | Seq 0 and 15 are left out: the Palm treats 0 as a reset and 15 as unnumbered (07 §3) | |
| `<MRM>` uplink: receive, duplicate check, ACK | MIS L3154–3158 | `mobitex.c:mobitex_rx_mrm_complete`, `link.c:link_rx_seq_new` (same seq and same bytes within 30 s = repeat; ACKed again, not delivered twice) | Implemented | | |
| `<ACK>` | MIS L3181–3239 (figure: the base ACKs in the next slot) | Sends: `link.c:link_ack`, `link.c:link_tx_ack` (first in `link.c:link_tx`). Receives: `link.c:link_rx_answer` | Implemented [inf] | | |
| Several `<ACK>`s on a poor link | MASC L10626–10635 | One ACK per MRM; a repeated MRM is ACKed again | Partial | Optional in MASC | Yes: send the ACK twice when the uplink was weak. Needs a per-frame signal level |
| NACK | MIS Open: omitted. Palm (07 §3) | Receives: `link.c:link_rx_answer` (the whole MRM again). Sends: `link.c:link_tx_ul_answer`, when the repair of an uplink MRM fails | Implemented [inf] | | |
| `<REB>`/`<RES>` selective block repeat, both directions | MIS L3134–3142; MASC L4917–4923 (REPMAP). Layout: Palm (07 §7) | Downlink: `link.c:link_rx_answer` (REB), `link.c:link_tx_res` (RES of the asked blocks). Uplink: `link.c:link_rx_mrm_bad` holds the MRM, `link.c:link_tx_ul_answer` sends the REB, `link.c:link_rx_res` merges | Implemented [inf] | | |
| `<ABD>` → `<ATD>` (access request and grant, data) | MIS L3083ff; MASC L10637–10641 (a second ATD makes the mobile repeat its MRM) | `link.c:link_rx_access_request`, `link.c:link_tx_grant` (one grant at a time, in arrival order, the ATD repeated up to MAXIMUM ATD/REB REPETITIONS) | Implemented [inf] | | |
| `<ABL>` → `<ATL>` (alarm access) | MIS names `<ABL>` (01 §4); BH Table 1 | The same path as ABD, answered with ATL (`mobitex.c:mobitex_rx_frame_complete`) | Implemented [inf] | ABL byte 4 is taken as the block count, as in ABD [inf]. No priority over data: no source asks for one | |
| NUMRET (attempt count in the access request) | MASC L4994–4999 | Byte 6 logged (`mobitex.c:mobitex_rx_frame_complete`) | Implemented | | |
| `<AKT>` activity test | MIS L10491–10493 (`<AKT>` SUBSTITUTION) | `link.c:link_tx_akt`; the ACK with seq 0 is the answer (`link.c:link_rx_answer`) | Implemented [inf] | | |
| `<FRI>` free frame | MIS L3167–3171; fields MASC L3997–4029 | `mobitex.c:mobitex_tx_fri`: RAND_SLOTS, FREE_SLOTS, MAX_ACCESS, SLOT_LENGTH, MAX_SPEECH 0, PRIO 0, byte 0x11 = REVISION INFO (`--revision-info`, default 0) | Implemented [inf] | Byte order from MobyMon and the Palm | |
| `<SVP1>` (mobile link and roaming parameters) | MIS L10459–10489 (values); byte order: Palm, MobyMon (09 §3) | `mobitex.c:mobitex_tx_svp` case 1, every `--svp-interval` (`mobitex.c:mobitex_tx_idle_tick`) | Implemented [inf] | | |
| `<SVP2>` (channel order, local system channel) | MIS L3271–3275; MIS L22575–22576 (SVP2/SVP4 = "fleet division orders") | `mobitex.c:mobitex_tx_svp` case 2, command 1 only, every 4th SVP1 slot and only with `--dofreq`/`--upfreq` (`mobitex_svp2_orders`) | Partial | One channel: there is nowhere to send a mobile. Commands 3/4/5 are known only from the Palm | Yes, with a second channel (a second SDR channel). Layout from the Palm [inf] |
| `<SVP3>` (portable parameters, CURRENT_LIST) | MIS L10459–10473 (PORT values), L10533–10540 (CURRENT_LIST, ≤ 32 channels) | `mobitex.c:mobitex_tx_svp` case 3, in the burst before every `--svp3-period`-th SVP6 (`mobitex.c:mobitex_tx_sweep`); the list holds our own channel, then up to 30 neighbours given with `--svp3-channel` (`mobitex.c:mobitex_svp3_channel_list`): count in block 1 byte 0, UPFREQ at bytes 2–3, DOFREQ at 4–5; empty when this base has no channel numbers set | Partial | The PORT values are not separate (SVP3 sends the SVP1 values). The Palm reads 4-byte entries from frame byte 0x16 (block 1 byte 4), the channel first, so the one entry is read right only by coincidence (DOFREQ sits there; 09 §3) | Yes: separate PORT values (section 10). More entries need the entry layout changed to the Palm's first, and more bases |
| `<SVP4>` | MASC L10546–10547, L10734–10735 ("when needed", before the SVP6) | Never sent | Not implemented | No channel order is ever needed with one channel | Yes, together with SVP2 |
| `<SVP5>` re-activation poll | MIS L10088–10120 (table 4.6, "after … addressed in a SVP5 frame"); MASC L10758–10762 | `mobitex.c:mobitex_tx_sweep`, `mobitex.c:mobitex_tx_svp` case 5, `link.c:link_svp5_target` (round robin) | Partial | One MAN per SVP5 (byte 7 = 1). The list form is not used | Yes: the list form, layout as the Palm VII reads it (07 §8.4) [inf] |
| `<SVP6>` battery-saving sweep with traffic list | MIS L3312–3333; MASC L10695–10735 | `mobitex.c:mobitex_tx_sweep` (fixed grid), `mobitex.c:mobitex_tx_svp` case 6 (bytes 7–13, list blocks, ADDRESSED, G7, SVP6NUM) | Implemented [inf] | The air positions of CYCLE_TIME, EVAL_CURRENT and EVAL_OTHERS are [inf] (08 §11.1) | |
| `<BKD>` channel change (traffic channel) | MASC L3992–3995 (TIMEOUT), L4099–4106 (ACCESS_CHANNEL_UPFREQ/DOFREQ), L5372 | Never sent. A received BKD is parsed and logged (`mobitex.c:mobitex_rx_channel_change`, of use in mobile mode) | Not implemented | One channel: no traffic channel to send a mobile to | Yes, with a second channel. Layout as the Palm VII reads it (09, 07 §3) [inf] |
| `<TST>` silence order | BH Table 1 (0x10); MASC L4085–4087 (PRIO is read from `<TST>`). Palm: a TST that passes the priority/mask filter withdraws the free cycle until the next FRI (07 §1) | Never sent; a received TST is logged | Not implemented | Only the type code, the priority/mask byte and the Palm's reaction are known; the other bytes are not read by the Palm | Yes [inf]: MAN 000000, type 0x10, byte 4 0x18, one block. Test on the emulated Palm; the real layout needs a capture |
| Silence when a long uplink message starts | MIS L3224–3229, figure L3232 | Not done. The free cycle has the fill between frames (the bits 1010... by default, `--idle-fill`) and the roam signal only | Not implemented | The encoding of this "Silence" is not given. On the Palm both a TST and a header with CFlags bit 0 withdraw the free cycle (07 §1) [inf: that one of them is the MIS Silence]. MAX_ACCESS 1 sends every longer uplink MRM through ABD/ATD anyway | Yes [inf]: a CFlags bit 0 header (or a TST) when an uplink frame starts. The base would have to detect the start within a few ms |
| `<SBF_ACK>` short ACK | MASC L10644–10653. Layout as the M3000 sends it (14 A.4) [inf] | Received only: `dsp.c:rx_short_block` tries a 72-bit short block after an uplink header with CFlags bit 0, `frame.c:mobitex_decode_short_block`, `mobitex.c:mobitex_rx_sbf_ack` (a second copy dropped) | Partial | It is never asked for: REVISION INFO stays 0 (section 4). That the Palm sends the M3000 form is [inf] | Yes, after one supervised real-Palm capture with REVISION INFO 1 (14 A.6) |
| Voice / line connection: ABT, ATT, BKT, NAT, BBT, `<VKT>`/QPOS, MAX_SPEECH | MASC L4027–4029 (MAX_SPEECH), L4061 (QPOS) | Logged, never answered; MAX_SPEECH 0 (`mobitex.c:mobitex_rx_frame_complete`, `mobitex.c:mobitex_tx_fri`) | Not implemented | Deprecated 1200-baud features; no layouts or procedure in any source (14 B.3) | No |

## 3. Channel access, link timers and operator parameters

The parameter rows follow the MIS table of typical network parameter values (MIS L10455–10503; the 800 MHz copy at MIS L8211–8285).

| Feature | Standard (source) | Code (where, how) | Status | Why (if not) | Can be implemented? |
|---|---|---|---|---|---|
| Spontaneous uplink only in the free cycle after an `<FRI>` | MIS L3167–3171 | An FRI follows every SVP (`tx_fri_pending`). The free cycle is kept clear of base frames that make a mobile answer (`link.c:link_reserve`, `link.c:link_uplink_free`), and no MRM, group MRM, RES or AKT starts before its last slot ends, since a mobile that sends in a slot does not receive (`link.c:link_tx_downlink`, 08 §12.3); ACKs, ATDs and REBs still go in it | Implemented | | |
| Idle cadence `<SVP><FRI>`, SVPs less than 20 s apart | MIS L3285–3300 | SVP1 + FRI every `--svp-interval` (0.5 s), SVP6 + FRI every cycle (`mobitex.c:mobitex_tx_idle_tick`, `mobitex.c:mobitex_tx_sweep`) | Implemented | | |
| Free slots, random slots, slot length (32/bit rate units) | MIS L3173–3180; MASC L3997–4015 | FRI bytes 6, 7, 9. The free-cycle window and the uplink reservation are the larger of RAND_SLOTS and FREE_SLOTS × SLOT_LENGTH, plus a lead, so a terminal that counts either is served (`mobitex.c:mobitex_tx_fri_due`) | Implemented | MIS makes the random slots a part of the free slots (figure L3181–3189); the Palm counts byte 6 | |
| Random slot choice, traffic started in the cycle goes in the next free slot | MIS L3173–3180 | — | Not applicable | Mobile side. (osmocom's mobile mode uses a random 0.1–1 s backoff, not slots) | |
| Collisions: no ACK, both mobiles retry | MIS L3207–3210 | A collided frame decodes badly and gets no ACK | Implemented | | |
| No downlink to a mobile while it sends | MIS L3245–3248 | Uplink timeline: `link.c:link_uplink_free`, `link.c:link_mobile_listens`, `link.c:link_reserve_for`. A window for an expected answer starts from the SDR path's latency (`--ul-delay`, `--ul-slack`) and ends when the answer has arrived. After the base's ACK of its MRM a mobile gets the next free cycle it can hear for its next packet: no MRM, RES or AKT to it until then (`--turn-cycles`) (08 §12.4, §12.5) | Implemented | | |
| Base repeats an unanswered downlink MRM "within a certain time limit", MAX_REP BAS 3 | MIS L3127–3131, L10469 | `link.c:link_timers`, `--base-max-rep` 3; the time limit from the measured answer delay plus slack, `--ack-timeout` as a floor (`link.c:link_answer_timeout`) | Implemented | MIS leaves the time to the operator | |
| MAX_REP MOB broadcast | MIS L3122–3124, L10469–10470 (MOB 4) | SVP1/SVP3 byte 11 = `--max-rep` 3 | Implemented | Value 3, as the real SVP1 (section 10) | |
| Repetition algorithm (factor f), PRIO raised state | MIS L3118–3120, L10286; MASC L4085–4091 | — | Not applicable | Mobile side; the algorithm is in the missing chapter | |
| MAX_ACCESS | MASC L4023–4025; MIS L10500 | FRI byte 8 = `--max-access` 1. An uplink MRM longer than that without an ABD is accepted all the same; one longer than the mobile's own pending or granted access request is dropped at its first block, not acknowledged (`link.c:link_mrm_too_long`, 08 §12.8) | Partial | Nothing breaks by accepting it | Yes, small; little value |
| Access requests granted one at a time; MAXIMUM ATD/REB REPETITIONS 1 | MIS L10490 | `link.c:link_tx_grant`, `--max-atd-rep` (also for REB and RES) | Implemented | | |
| PRIO in FRI/SVP/TST | MASC L4085–4091 | Always 0: FRI byte 12, and byte 4 bits 7–5 of FRI and SVP | Partial | The field's position is from Palm VII behaviour only [inf] | Yes: an option for the priority bits. Low value |
| Fleet division: address and mask in FRI/SVP | MIS L3258–3275 | MAN 000000, mask 24 (= all mobiles) in every FRI and SVP | Not implemented | A fleet small enough for one free cycle | Yes: address in bytes 0–2, mask length in byte 4 bits 4–0, as the Palm VII filters [inf]. Test on the emulated Palm |
| FRI traffic types (alert, data) | MIS L3267–3269 | FRI byte 3 = 0x6E as the real FRI; bit 6 set, meaning not known (`mobitex.c:mobitex_tx_fri`) | Partial | The FFG bit meanings are [inf] | No: needs a source for the bits |
| `<AKT>` SUBSTITUTION ENABLE, THRESHOLD 2 | MIS L10491–10493 | `--akt-threshold` (0 = off; must be below the inactivation threshold, checked in `main.c`), `link.c:link_akt_due` | Implemented | | |
| EXTENDED AKT SUBSTITUTION TIME 60 min | MIS L10494 | — | Not implemented | Its meaning is not given in any of our sources | No |
| INACTIVATION THRESHOLD 6 | MIS L10495; MASC L6334–6337 | `link.c:link_mpak_failed` → `link.c:link_set_inactive` | Implemented | | |
| `<SVP5>` INACTIVATION THRESHOLD 5 | MIS L10483–10484 | No separate value: the one INACTIVATION THRESHOLD both inactivates and starts the SVP5 polling | Partial | How it differs from the other threshold is not explained [inf] | Yes, once its meaning is settled. Low value |
| `<SVP5>` Enable, PERIOD 3 (odd), TIMEOUT 240 min | MIS L10480–10482 | `--svp5-period` (odd, checked in `main.c`), `--svp5-timeout`, `link.c:link_svp5_target`. Always enabled | Implemented | | |
| `<SVP5>` REDUCTION PERIODICITY 40 min | MIS L10485 | — | Not implemented | Meaning not given (probably: poll less often after that time [inf]) | Only on that guess |
| BLOCK STORAGE ENABLE | MIS L10496 | The good blocks of an uplink MRM are kept for its RES (`link.c:link_rx_mrm_bad`) | Implemented [inf] | That this is what the parameter means is [inf] | |
| BASE STATION PENDING QUEUE 100, INDIVIDUAL MOBILE QUEUE 16 | MIS L10502–10503 | `--pending-queue`, `--mobile-queue`; beyond them the MPAK goes back with CONGEST (`link.c:link_mpak_queue`); the gateway holds its datagrams back instead (`gateway.c:gw_backlog_put`) | Implemented | | |
| MAX NUMBER OF SUBSCRIBERS IN BASE STATION | MIS L10504–10507 | No limit (a list of mobiles) | Not applicable | | |

## 4. Battery saving

| Feature | Standard (source) | Code (where, how) | Status | Why (if not) | Can be implemented? |
|---|---|---|---|---|---|
| Stand-by synchronised with `<SVP6>`; a portable listed in the traffic list stays awake | MIS L3312–3333 | `mobitex.c:mobitex_tx_sweep` (SVP6 heads on a fixed grid of the TX clock, never early); `link.c:link_svp6_list`, `link.c:link_svp6_sent`; a frame goes to a sleeper only while it listens (`link.c:link_listens`), else it waits for the next SVP6 | Implemented | | |
| SVP6 sent at all times | MIS L10382–10387 (Cingular) | The sweep runs whenever the base transmits (`tx_svp_auto`) | Implemented | | |
| CYCLE_TIME 10 s, TIME_TO_NEXT 38/39, TRANSACTION_TIME 12 s, EVALUATE_CURRENT 60 s, EVALUATE_OTHERS 3 | MIS L8229–8257, L10475–10489; MASC L5098–5131 (PA07) | `--battery-saving` presets of CYCLE / TIME_TO_NEXT / TRANSACTION_TIME: fast 8 / 6 / 40, light 16 / 15 / 40, medium 40 / 39 / 40 (the default), max 80 / 79 / 40; EVALUATE 60 / 3 (`main.c`); bounds checked (`--cycle-time` 8–255, `--time-to-next` < cycle, `--transaction-time` ≥ 12) | Implemented [inf] | Byte positions of CYCLE_TIME, EVALUATE_CURRENT, EVALUATE_OTHERS are [inf] (08 §11.1) | |
| TRANSACTION_TIME per mobile: when the base may reach it | MASC L5098–5131 (PA07 definition) | `link.c:link_awake_timer` (from our MRM/AKT that it answered, an SVP6 that listed it, an SVP5 that polled it), `link.c:link_awake_heard` (any frame: until the next SVP6) | Implemented [inf] | When the Palm starts its timer is Palm VII behaviour (08 §11.11b) [inf] | |
| MODE MPAK: the network registers the mode | MIS L17277–17357 (L17304–17310); MASC L8582–8657 | `link.c:link_mode`, from a MODE MPAK (`mobitex.c:mobitex_rx_mode`) or the SSS of a LOWPOWER MPAK (`mobitex.c:mobitex_rx_lowpower`). Mode unknown until one comes, and scheduled like battery saving | Implemented | Not kept across a base restart, on purpose (08 §11.11f). The default for unknown is a policy, no source | |
| DEEP SLEEP INHIBIT 5 / SKIP_TRANS | MIS L10489; MASC L10567–10579 | Sent in SVP6 byte 13 bits 7–4 (`--deep-sleep-inhibit`, 0 as on air); the base does not use it | Partial | It matters only with SKIPNUM > 1, i.e. with the extended protocol | Yes, with the extended protocol |
| SVP6NUM 0..15 | MASC L10699–10701 | SVP6 byte 13 bits 3–0 = SVP6s sent, mod 16 (`mobitex.c:mobitex_tx_sweep`) | Implemented | | |
| ADDRESSED (MAN mod 31) and G7 | MASC L10597–10612 | `mobitex.c:mobitex_tx_svp` cases 5 and 6 | Implemented | | |
| MANs in SVP5/SVP6 sorted alternately descending and ascending | MASC L10583–10589 (footnote L10613: bases without the extended protocol do not sort) | Always descending (`link.c:link_svp6_list`) | Partial | The Palm's gated parse misreads ascending lists of more than one block (08 §11.6) [inf]. At REVISION INFO 0 any order is allowed | Yes, together with the extended protocol, after checking the Palm parse |
| SKIPNUM and the monitoring rule `((MAN div 4) − SVP6NUM) mod SKIPNUM = 0` | MASC L10541–10548, L10703–10706 | Not used: a mobile with traffic waiting is listed in every SVP6 | Partial | Correct for any SKIPNUM, only slower (08 §11.5). SKIPNUM reaches the base only in LOWPOWER, where it is shown but not kept | Yes, with the extended protocol: take SKIPNUM from LOWPOWER SSS, send in the mobile's own SVP6 |
| REVISION INFO in `<FRI>` and `<SVP3>` (extended battery saving protocol) | MASC L10530–10536, L10662–10667 | FRI byte 17 and SVP1/SVP3 byte 17 = `tx_revision_info`, from `--revision-info` (default 0) (`mobitex.c:mobitex_tx_fri`, `mobitex_tx_svp`); a short ACK (`<SBF_ACK>`) is decoded (`frame.c`, `dsp.c`); LOWPOWER is decoded and its SSS sets the mode (section 6) | Partial | The Palm's `<SBF_ACK>` on-air form is not confirmed (14 A.6), so the default stays 0 | Yes: SKIPNUM, sort order, SKIP_TRANS |
| EXTENDED LOW POWER MODE (Yes) | MIS L10497 | Off (REVISION INFO 0) | Not implemented | As above | As above |
| `<SVP3>` and `<SVP5>` periods odd; SVP4/SVP5 (and SVP3 [inf]) right before the SVP6 | MASC L10733–10735; MIS L10479–10481 | Burst before the SVP6 (`mobitex.c:mobitex_tx_sweep`), periods odd (checked in `main.c`) | Implemented | | |
| Answer to SVP5: LOWPOWER-ACTIVE or ACTIVE | MASC L10758–10762 | Either is taken: LOWPOWER is decoded as its subtype; any frame from the mobile makes it active (`link.c:link_heard`) | Implemented | | |
| TLeaveCurrentBase, BIC_TIME, low battery, activation delays | MASC L10682–10692; MIS L10128–10167, L11166–11182, L5662–5695 | — | Not applicable | Mobile side | |

## 5. Network layer: the MPAK

| Feature | Standard (source) | Code (where, how) | Status | Why (if not) | Can be implemented? |
|---|---|---|---|---|---|
| Common component, octets 1–8 (sender, addressee, flags, class/type) | MIS L12808–12831; MASC L5931–5960 | `frame.c:mobitex_parse_mpak_header`, `mobitex.c:mobitex_mpak_build`; on air from stream byte 6 (`mobitex.c:mobitex_mrm_stream`) | Implemented | | |
| Maximum MPAK length 560 bytes; 512-byte data | MASC L5816, L6582–6635 | Bounded by 32 blocks (570 bytes of MPAK): `link.c:link_mpak_queue` refuses longer | Partial | 561–570 bytes are not refused | Yes, trivial |
| MAN plan: 1 = the network, 7 = All Terminals group, 21 = OAA host, ≥ 100 000 subscriptions | MIS L12584–12597; MASC L5898–5906 | DTESERV from MAN 1 (`--base-man`); group MAN 7 (`MOBITEX_ALL_TERMINALS_GROUP`); MAN 0 refused (`mobitex.c:mobitex_msg_send`) | Implemented | | |
| Packet classes PSUBCOM (0) and DTESERV (3) | MIS L12682–12754; MASC L5764–5800 | Both decoded and built (`mobitex.c:mobitex_rx_process_mrm`) | Implemented | PSOSCOM is not described in MASC (L5770–5773) | |
| Traffic states set by the network when it returns an MPAK | MASC L6028–6135, L6270–6275; MIS L12996–13001 (values 0–6), L10206, L13752 (BUSY) | `link.c:link_mpak_return`: NO_TRANSFER, CONGEST, IN_MAIL; FROM_MAIL when the mailbox is released (`link.c:link_heard`). A received state 7 is shown as BUSY (`mobitex.c:mobitex_traffic_state_name`): the MIS names BUSY, for voice traffic, but its state list stops at 6; the value 7 follows the BlackBerry radio API, which lists TS_DESTINATION_BUSY after the seven MIS states (sdk-blackberry-radio-api-mobitex-2.5 L264–271) | Partial | ILLEGAL, ERROR and BUSY are never set: switching returns NO_TRANSFER, because a terminal may take ILLEGAL for the order to deactivate it (`link.c:link_switch_mpak`); for the same reason a refused login is answered with LOGINREF, not with the LOGINREQ returned ILLEGAL (section 6); nothing checks MPAKs for errors | Yes, with checks of the MPAKs |
| Time field: inserted by the network at the first node, Mobitex minutes since 1984-12-31 | MASC L6689–6707; MIS L14362–14369 (3 octets, minutes since 1985-01-01 00:00) | User data (PSUBCOM) the base queues is stamped with the minutes of local time since 1985-01-01 when its sender left the field 0 (`link.c:link_mpak_stamp_time`, from `link.c:link_mpak_queue`). The 24-bit count runs out in November 2016, so with `--retro-time` (on by default) a date after 2015 is moved to the latest year up to 2015 that has the same calendar (leap year and weekday of 1 January); off, the minutes are cut to their low 24 bits | Implemented | Whether the Palm reads the field is not known [inf] | |
| MAILBOX_F | MASC L6369–6390, L6422–6426 | `link.c:link_mpak_undeliverable`; FIFO text sets it (`mobitex.c:mobitex_msg_send`), gateway HPDATA does not; a terminal's MPAK keeps the flag it set. An MPAK from the FIFO, the gateway or a terminal with the flag to a personal subscription logged in nowhere is kept until it logs in (`link.c:link_mpak_at_rest`, `link.c:link_psub_login`), and a terminal's to a terminal not heard yet until that one is heard (`link.c:link_switch_mailbox`) | Implemented | Needs `--mailbox`, but for the network's LIVE, GROUPLIST and AREALIST (section 6) | |
| POSACK_F (positive acknowledgement) | MASC L6280–6320; MIS L12560–12570, L13646–13649 | On the ACK of a downlink MRM with POSACK_F the copy goes back (`link.c:link_rx_ack`): to the gateway as a return datagram (`link.c:link_mpak_return`), or, for an MPAK a mobile sent, as an identical copy with POSACK_F and the traffic state (OK or FROM_MAIL) kept, queued to that mobile or to the terminal a personal subscription sender is logged in at (`link.c:link_posack_to_mobile`, `link.c:link_mpak_enqueue`). A copy that cannot reach its sender (queue full, sender inactive or logged in nowhere, MAX_REP) is discarded, never put in the mailbox nor returned (`link.c:link_posack_discard`, MASC L6316–6320); its own ACK makes no other copy. An MPAK a mobile sent that went through the mailbox gets its copy FROM_MAIL when it is delivered from there (MIS dialogue 10.3, L18701–18710). An address list gives one copy per addressee (MASC L6314–6315). Group MRMs are not acknowledged and get none (MIS L12567–12570). The FIFO and the gateway never set the flag | Implemented | The documents make POSACK a subscription option (MASC L6289); the base gives it to every sender | |
| SENDLIST_F and the address list (octets 9–30) | MIS L13249–13279; MASC L6205–6230, L6314–6315 | The address list is decoded: shown in the log and in `--explain`, and the time and data are read after it (`mobitex.c:mobitex_fmt_sendlist`, `explain.c:explain_psubcom`). Switching sends one copy to each listed addressee, SENDLIST_F cleared, the list left out and that MAN as addressee, each switched (returns, POSACK) as any MPAK (`link.c:link_switch_sendlist`) | Implemented | A list the base cannot unpack (count outside 1–7, cut short, a type that takes none) goes back whole with NO_TRANSFER: the documents name no state for it, and ILLEGAL is avoided as for other returns. Duplicates in the list each get a copy (the documents are silent) | |
| UNKNOWN_F (a mobile returns a packet for a MAN it does not hold) | MASC L6433–6437, L6497–6503; MIS L13120–13130, L13545–13550, L13729–13733, L13795–13804 | An MPAK a mobile returns with the flag goes to `link.c:link_switch_unknown` whatever its addressee (`mobitex.c:mobitex_rx_psubcom_route`). With traffic state OK or FROM_MAIL it goes back to its original sender with NO_TRANSFER and UNKNOWN_F cleared: to the gateway, to a personal subscription as any MPAK to it, or to a mobile this base knows; one from the network, a group or an unknown MAN is only logged. One that already carries a traffic state the network set was a return to the terminal, whose last sender is the network, and is discarded | Implemented | The documents say only that it goes back to the last sender (MASC L6433–6437); the traffic state NO_TRANSFER and clearing the flag are the base's choice | |
| EXTERN_F, EXTPAK | MASC L6144, L7226–7292 | Logged | Not applicable | No external network | |
| RESERV_F = 0 | MASC L6441–6442 | Always 0 in what the base builds | Implemented | | |

## 6. DTESERV and PSUBCOM MPAKs, one by one

Layouts: MIS chapter 8 (MIS L15380–17850) and MASC 5.3 (MASC L7293–8959). Which ones a mobile must handle: MIS L14014–14029.

The operator sends network DTESERV MPAKs through the message FIFO (`--fifo`, `--fifo-file`), one line each, the type's MIS name, the addressee's MAN and the arguments, all in hex and separated by spaces (`main.c:msg_dteserv_command` → `mobitex.c:mobitex_dteserv_send`). On its own the base sends only TIME, and only when asked for (`--time-hourly`, `--time-on-register`, TIME row below), and, with `--subscription`, LOGOUTORD and FLEXLIST as the logins change (login row below). They go from the base MAN (`--base-man`); a Palm takes DTESERV only from MAN 1 (07 §6). The flags byte is 0 for all of them, as for LIVE and GROUPLIST.

| Line | Payload | MIS | Answer of the mobile |
|---|---|---|---|
| `TIME <MAN>` | the network time, 3 bytes, as the time stamps, `--retro-time` included (`link.c:link_time_stamp`) | L16930–16991 | none; the Palm passes it only to a raw socket |
| `ROAMORD <MAN>` | none | L16283–16330 | ROAM |
| `INFOREQ <MAN>` | none | L16697–16744 | INFO |
| `ESNREQ <MAN>` | none | L17142–17189 | ESNINFO |
| `LIVE <MAN>` | none | L16209–16273 | none; the mobile may send user traffic again |
| `DIE <MAN>` | none | L16115–16199 | BORN at the next contact. **Emulated Palm only:** a Palm VII that has received no data for a while clears its own MAN in flash and needs a new activation (07 §6) |
| `LOGOUTORD <MAN> <subscription MAN>` | the subscription MAN | L15723–15793 | none; the subscription is logged out |
| `FLEXLIST <MAN> [<subscription MAN> ...]` | the count and 7 MAN slots, the unused ones 0 (30 octets) | L16595–16689 | none; the list replaces the mobile's |
| `AREALIST <MAN> <bitmap> <command>` | the 64-bit bitmap (16 hex digits, bit n = area ID n), then the command, 0 or 1 | L17003–17132 | none. The Palm leaves a base whose area ID (`--area-id`) is not valid under command 0 (07 §6). Bitmap 0 with command 0 is refused: it disables a mobile for good (MIS L9258–9266) |

Only TIME and ROAMORD may go to the All Terminals group (MAN 7, MIS L16938, L16291); the base refuses the others to it and to every `--group` MAN. With REVISION INFO not 0 a mobile may answer ROAM, INFO and ESNINFO as LOWPOWER of that subtype (MIS L17468–17568).

| Feature | Standard (source) | Code (where, how) | Status | Why (if not) | Can be implemented? |
|---|---|---|---|---|---|
| LOGINREQ → LOGINGRA / LOGINREF; LOGOUT, LOGOUTORD; FLEXREQ / FLEXLIST (personal subscriptions) | MIS L15380–15802, L16529–16595; MASC L7315–7596, L8031–8146 | With `--subscription <MAN>:<password>` (up to 64, `psub.c:psub_option`): a LOGINREQ for a known MAN with its password (filled with leading spaces to 8) is granted, and the subscription is logged in at the sending terminal, at most 7 per terminal (MIS L2035; `psub.c:psub_login`). The terminal it was logged in at before gets LOGOUTORD and its new FLEXLIST (MIS L15723–15793, dialogue L18616–18641; `mobitex.c:mobitex_tx_logoutord`), then the new terminal gets LOGINGRA, its FLEXLIST and the MPAKs the mailbox kept for the subscription (`mobitex.c:mobitex_tx_login_granted`, `link.c:link_psub_login`). An unknown MAN, a wrong or cut-short password or a full terminal is refused with LOGINREF (`mobitex.c:mobitex_rx_loginreq_psub`, `mobitex.c:mobitex_tx_loginref`). LOGOUT logs the subscription out and the terminal gets its FLEXLIST (`mobitex.c:mobitex_rx_logout`); BORN logs out every subscription of the terminal (BORN row). A FLEXREQ from a terminal is answered with its FLEXLIST (`mobitex.c:mobitex_rx_flexreq`). Without `--subscription` every LOGINREQ is granted with the terminal's own MAN in the LOGINGRA. A received LOGINREF is decoded as the subscription MAN only, 11 octets as MIS L15573–15633 give it (`mobitex.c:mobitex_decode_dteserv_sub_man`) | Partial | A LOGOUTORD the old terminal did not receive is not repeated at its next message (MIS L18639–18641). The network never sends FLEXREQ. Choices of the base: the MIS returns the LOGINREQ of an unknown subscription with traffic state ILLEGAL (MIS L18570–18572; MASC L10211); the base sends LOGINREF for every refusal (MIS L15589, "the network does not permit the requested log-in"), as a terminal may take ILLEGAL for the order to deactivate it. LOGOUT is taken with the subscription and the terminal MAN either way round (MIS L15680–15700 has the subscription as sender). The MIS has only the network send FLEXREQ (MIS L16529–16562); a terminal's FLEXREQ is answered all the same. The operators' customer documents give 6 or 7 subscriptions per terminal; the base takes the MIS value 7 | Yes: repeat the LOGOUTORD when the old terminal next sends |
| BORN → LIVE + GROUPLIST, or DIE on a failed ESN check | MIS L15803–15932, L15864–15867; MASC L7605–7630 | LIVE then GROUPLIST, always (`mobitex.c:mobitex_rx_born` → `mobitex.c:mobitex_tx_live`, `mobitex.c:mobitex_tx_grouplist`). A terminal that sends BORN has cleared its FLEXLIST (MIS L15826–15837), so the subscriptions logged in at it are logged out and, when there were any, a FLEXLIST follows the GROUPLIST (`mobitex.c:mobitex_logout_terminal`); then the network time with `--time-on-register` (TIME row). The ESN is decoded (`mobitex.c:mobitex_esn_decode`) but not checked | Partial | No ESN register | Yes: an ESN allow-list; DIE if it fails |
| ACTIVE | MIS L15942–16032, L13371–13385 | Decoded (ESN); the mobile becomes active and its mailbox goes out (`link.c:link_heard`). An ACTIVE that registers gets the network time with `--time-on-register`; one that answers an SVP5 poll does not (`link.c:link_registered`, `mobitex.c:mobitex_rx_active`) | Partial | No ESN check ("The network checks the ESN", MIS L15978–15980) | Yes, with the ESN check (BORN row) |
| INACTIVE | MIS L16042–16105, L13347–13369 | `link.c:link_inactive`: inactive, traffic to the mailbox or back, not polled by SVP5 | Implemented | | |
| DIE | MIS L16115–16199, L9329–9360; MASC L7774–7821 | Sent only from the FIFO, `DIE <MAN>` (above). Not kept in the mailbox: the MIS raises no flag on it (L16124) and its dialogue keeps only LIVE (L18799); MASC L10373 keeps both, the base follows the MIS | Partial | No ESN check | Yes, with the ESN check. **Only on the emulated Palm**: a Palm VII that has sent no data for a while answers DIE by clearing its MAN and writing that to flash (07 §6); a real Palm would need re-activation. MIS: UNBORN until LIVE and GROUPLIST (MIS L9329–9360) |
| LIVE | MIS L16209–16273, dialogue L18799–18801; MASC L7825–7874 (raised flag MAILBOX_F, L7834) | Sent after BORN and from the FIFO, `LIVE <MAN>`, with MAILBOX_F as the MIS raises it (`mobitex.c:mobitex_dteserv_flags`). One for a terminal that is inactive, or that fails MAX_REP (also one not heard yet, e.g. after a restart of the base), is kept in the mailbox even with `--mailbox 0` ("even though MAILBOX is not included in the subscription", MIS L16221–16224; so are GROUPLIST and AREALIST, L16438–16441, L17015–17018) and goes out FROM_MAIL with the next frame from the terminal (`link.c:link_mailbox_takes`, `link.c:link_heard`); `tools/mobitex/test/synth.sh live`. An ACTIVE gets no LIVE (MIS dialogue "Activation by ACTIVE or ROAM", L19027–19033): a terminal in the DIE state sends BORN, not ACTIVE (MIS L4003–4009, L16139–16146) | Implemented | The Palm accepts it with or without the flag | |
| ROAMORD | MIS L16283–16330; MASC L7878–7909 | Sent from the FIFO, `ROAMORD <MAN>` (above). The Palm answers it with ROAM (07 §6), so it is a cheap reachability probe even with one base | Implemented | | |
| ROAM | MIS L16338–16416; MASC L7919–7955 | Decoded and logged; the mobile is registered for the sweep timing (`link.c:link_registered`) and gets the network time with `--time-on-register` (`mobitex.c:mobitex_rx_roam`); no ESN check; no routing change | Partial | One base | With more bases |
| GROUPLIST | MIS L16426–16519; MASC L7959–8021 (raised flag MAILBOX_F, L7976) | Sent after BORN: MAN 7, then the mobile's `--group` groups (count 1 + n, at most 15), in all 54 octets (15 slots, the unused ones 0), with MAILBOX_F (`mobitex.c:mobitex_tx_grouplist`) | Implemented | | |
| INFOREQ / INFO | MIS L16697–16920; MASC L8156–8328 | INFO decoded field by field: the subscription MANs, the technical information and the duplex spacing (`mobitex.c:mobitex_info_text`); INFOREQ sent from the FIFO, `INFOREQ <MAN>`; the emulated Palm VIIx answers INFO | Implemented | The MIS leaves out the note on the meaning of "partially active" and "supervision loop" other than 0: shown as numbers | |
| TIME | MIS L16930–16991; MASC L8331–8380 | The network time as the time stamps give it (`link.c:link_time_stamp`), sent from the FIFO, `TIME <MAN>` (above), and on its own: with `--time-hourly` (off by default) to the All Terminals group at each full hour of the local clock, waiting while other MPAKs are queued at the base, at most 5 minutes, and never while the last one is still being repeated (`mobitex.c:mobitex_time_tick`); with `--time-on-register` (off by default) to a terminal that registers with BORN (after LIVE and GROUPLIST), ACTIVE or ROAM, but not to an ACTIVE that answers an SVP5 poll (`mobitex.c:mobitex_tx_time_registered`). The test bridge leaves both off, so its summaries count only the run's own MRMs (`tools/mobitex/bridge/mbxbridge.py`). The Palm passes it only to a raw socket (07 §6) | Implemented | The MIS says only "when traffic load permits" (MIS L16946–16947; MASC L8340–8341); the hourly and on-registration times are the base's choice | |
| AREALIST | MIS L17003–17132, L9277–9279 (US: not sent after BORN); MASC L8384–8492 | Sent from the FIFO, `AREALIST <MAN> <bitmap> <command>` (above); bitmap 0 with command 0 refused, as that disables a modem for good ("lethal injection", MIS L9258–9266). The Palm reads the bitmap and the command byte and leaves the base if its current area is not allowed (07 §6) | Partial | Not sent after BORN; one area | Yes: an area list option, sent after BORN |
| ESNREQ / ESNINFO | MIS L17142–17267 | ESNINFO decoded (ESN); ESNREQ sent from the FIFO, `ESNREQ <MAN>` (the Palm answers ESNINFO, 07 §6) | Partial | No ESN check | Yes, with the ESN check |
| MODE | MIS L17277–17357 (2–255 reserved, L17354–17357) | `link.c:link_mode` (section 4). A reserved value 2–255 is shown as reserved and leaves the mobile's mode unchanged (`mobitex.c:mobitex_rx_mode`) | Implemented | | |
| APPLICATION OPTIONS (Mobile Location Code) | MIS L17367–17465, L11424–11465 | Logged, not acted on | Not implemented | No location service | Yes, but nothing would use it |
| LOWPOWER (0xDF) | MIS L17468–17850 (SSS L17537–17553, subtypes L17560–17568); MASC L8661–8950 | Decoded as the type in byte 6 bits 4–0 (`mobitex.c:mobitex_rx_lowpower`); the subtype (an undefined one named as such), the mode and SKIPNUM from SSS are shown, also in `--explain` (`mobitex.c:mobitex_lowpower_text`). SSS 0–4 sets the mobile's mode to battery saving and 7 to normal, as a MODE MPAK would; the spare values 5 and 6 leave it unchanged. SKIPNUM is not kept | Partial | REVISION INFO 0, so a conforming mobile never sends it | Yes, with the extended protocol (section 4) |
| TEXT | MASC L6817–6917 | Decoded; sent from the base MAN through `--fifo` with MAILBOX_F (`mobitex.c:mobitex_msg_send`), as `<MAN>,<text>` or, for any bytes, `TEXTHEX <MAN> <hex>` (`main.c:msg_texthex_command`) | Implemented | | |
| DATA, STATUS | MASC L6918–7118 | Decoded; the base cannot originate them | Partial | No interface asks for it | Yes, trivial |
| HPDATA (protocol id) | MASC L6754–6759, L7119–7225 | Both directions through the gateway (`gateway.c`); other addressees logged | Implemented | | |
| Over-the-air activation (OAA): HPDATA protocol id 127 to host MAN 21, generic MAN 33–127 | MIS L4510–4678, L11352 (Cingular requires it) | The base passes HPDATA to the activation MAN 0x000015 to the server (`--gateway-act-man`, `gateway.c`); Elaine answers it, grants a MAN and sends de-activation orders (`tools/mobitex/elaine/activation.py`, `activation-workflow.md`) | Implemented | The Palm uses a GMAN of 0x20–0x2F when not activated (MIS: 33–127) | |

## 7. Network services

Positive acknowledgement (POSACK_F), the ESN check with DIE, and login are rows of sections 5 and 6; the time stamp is in section 5.

| Feature | Standard (source) | Code (where, how) | Status | Why (if not) | Can be implemented? |
|---|---|---|---|---|---|
| Switching: an MPAK from a mobile to another subscriber is delivered, or returned with its traffic state | MIS L12560–12573; MASC L6243–6275, dialogues L9732ff | An MPAK to a MAN this base knows as active is queued to it; one to a terminal known as inactive, to a personal subscription logged in nowhere, or with MAILBOX_F (not with `--mailbox 0`) to a MAN not heard yet (an inactive entry, never polled, released at its first frame: `link.c:link_switch_mailbox`), goes to the mailbox as the network's own MPAKs do, or back to its sender (`link.c:link_switch_one` → `link.c:link_mpak_queue`); one to any other MAN not known here goes back to its sender with NO_TRANSFER (`link.c:link_switch_mpak`), only when that sender is known here (the gateway, a personal subscription, a mobile heard; MIS page 7:31 allows only the terminal and the subscriptions logged in at it as sender), else it is logged and discarded (`link.c:link_sender_known`); one to a personal subscription goes, its addressee kept, to the terminal the subscription is logged in at (`link.c:link_queue_man`, `link.c:link_switch_one`); HPDATA to the gateway MANs goes to the gateway. Address lists, POSACK_F and UNKNOWN_F returns: section 5 | Implemented | | |
| Negative acknowledgement: undelivered MPAKs back to the sender | MASC L6270–6275, L9888–9913; MIS L13398–13419 | To the gateway every return: NO_TRANSFER, CONGEST, IN_MAIL (`link.c:link_mpak_return`, `gateway.c:mobitex_gw_returned`). To a mobile or personal subscription sender every return as a copy with the traffic state, queued as a return (`link.c:link_return_queue`): the returns made when its MPAK is switched (NO_TRANSFER), the UNKNOWN_F returns (`link.c:link_switch_unknown`), the gateway's refusals, and the later ones, CONGEST at a full queue, NO_TRANSFER after MAX_REP, the IN_MAIL copy and NO_TRANSFER at mailbox expiry. A return that cannot reach its sender goes to the sender's mailbox (MIS L13411–13413) or is discarded, never returned again; its ACK makes no positive acknowledgement even with POSACK_F raised (`link.c:link_mailbox_takes`, `link.c:link_return_lost`). Only MPAKs the mobile sent on the uplink come back to it: one the TUN device builds from a datagram with the mobile's address as source is only logged; `tools/mobitex/test/synth.sh mailbox` | Implemented | | |
| Network mailbox: store with MAILBOX_F and subscription, IN_MAIL copy, FROM_MAIL on release | MASC L6369–6390 | `--mailbox <0\|1>` (default 1; one subscription flag for all mobiles), `--mailbox-time`, `--mailbox-size`; `link.c:link_mpak_undeliverable`, `link.c:link_heard`, `link.c:link_timers`. The network's LIVE, GROUPLIST and AREALIST are kept with `--mailbox 0` too (LIVE row, `link.c:link_mailbox_takes`). The mailbox goes out at the next frame from the terminal, also when it was never counted inactive (an MPAK that failed MAX_REP below the inactivation threshold). For a personal subscription logged in nowhere the mailbox keeps the MPAK until it logs in (next row) | Implemented | | |
| Personal subscriptions: one terminal at a time, MPAKs delivered at the terminal they are logged in at, the mailbox while logged out | MIS L2030–2040, L2274–2278; MASC L6497–6503 | `--subscription` (`psub.c`); login and logout as in section 6. An MPAK to a subscription goes into the queue of the terminal it is logged in at (`link.c:link_queue_man`). One from the FIFO, the gateway or a terminal to a subscription logged in nowhere is kept in the mailbox with MAILBOX_F (`link.c:link_mpak_at_rest`), its sender told IN_MAIL, and at the login goes to the terminal with FROM_MAIL (`link.c:link_psub_login`); without them it goes back NO_TRANSFER. A `--subscription` MAN that is the network's, MAN 7 or a gateway MAN is refused at start-up (`main.c:subscriptions_check`) | Partial | Host groups are not implemented | |
| Group messages: not acknowledged, repeated by the base | MIS L12568–12571; syspres L1002–1005 | MAN 7 and the groups of `--group <group MAN>:<member MAN>,...` (`main.c:option_group`; refused at start-up when a group MAN is 0, 1, 7, the base MAN, a gateway MAN, a `--subscription` MAN or a member's MAN, or a member has more than 14 groups: `main.c:groups_check`). A group message from the FIFO, the gateway or a mobile (also from an address list) is sent `--group-reps` times with one seq and without the answer request bit (`link.c:link_tx_group_mrm`; `link.c:link_mobile_get` marks group MANs, `link.c:link_switch_one` knows every `--group` MAN). The SVP6 lists the group MAN (G7 for MAN 7 only) and, when there is room, each member the base knows that is active, not in normal mode and may be asleep (`link.c:link_svp6_list`). DTESERV other than TIME and ROAMORD to any group MAN is refused | Implemented | | |
| Activation, inactivation, network inactivation after repeated failures | MASC L6323–6366; MIS L13341–13385 | `link.c:link_heard`, `link.c:link_inactive`, `link.c:link_mpak_failed` | Implemented | | |
| Traffic to an inactive subscriber goes to the mailbox or back at once | MASC L6337–6340 | `link.c:link_mpak_queue` → `link.c:link_mpak_undeliverable` | Implemented | | |
| Inactive until any packet comes from the terminal | MASC L6336–6337; MIS L13359 | `link.c:link_heard` (any frame with its MAN) | Implemented | | |
| Re-activation poll (SVP5) of a mobile the network inactivated | MIS L10088–10120 (table 4.6), L10479–10485 | `link.c:link_svp5_target`, `mobitex.c:mobitex_tx_sweep` | Implemented | | |
| Reception buffer full: the terminal sends INACTIVE, later ACTIVE | MASC L6545–6581 | Handled as any INACTIVE / ACTIVE | Implemented | | |
| Stop / resume user traffic (DIE / LIVE inhibit dialogue) | MASC L6531–6542, L10330–10380; MIS L18759–18801 | DIE and LIVE on the operator's order from the FIFO (section 6); LIVE kept in the mailbox while the terminal cannot be reached and sent when it is heard again (LIVE row); DIE not kept (DIE row) | Partial | MASC L10373 keeps DIE in the mailbox too; the base follows the MIS, which keeps only LIVE (L18799) and raises no flag on DIE (L16124) | Yes, if the MASC rule is wanted: keep DIE as LIVE |
| Traffic areas and AREALIST restrictions | MIS L2334–2366, L17003–17132 | One area; no AREALIST | Not implemented | One base | Yes (section 6) |
| Roaming between bases, ROAM registration, ROAMORD, load balancing | MIS L3106–3110, L10598–10635; syspres L1224–1241, L1306–1318 | ROAM logged | Not applicable | One base | Needs a network of bases |
| Network ID change, frequency translating repeaters | MIS L13970–13994, L10088–10120 | — | Not applicable | Mobile side, or more than one base | |

## 8. Host interface (fixed terminals) and the gateway

| Feature | Standard (source) | Code (where, how) | Status | Why (if not) | Can be implemented? |
|---|---|---|---|---|---|
| Fixed terminal link layers: MDOT, X.25, MASC | MIS L19099–19848 (MDOT), L19849–20147 (X.25), L20148–20366 (MASC for fixed terminals: ACK, NACK, RACK, SENS, SACK, info frames carrying MPAKs) | `gateway.c` speaks its own UDP datagram format (MAN, ports, payload; layout in its header comment), not any of these | Not implemented | The Palm.Net proxy needed UDP only | Yes: MASC over TCP for one fixed terminal. Framing from MASC L500–810 (frames, ACK/NACK/RACK/SENS/SACK, 10 s timers) and the M/N/R info frames (MASC L1179–1465). Medium effort; it would let standard Mobitex host software attach |
| HPDATA to and from a host MAN | MASC L6754–6759 | Uplink HPDATA to `--gateway-man` (Palm CUDP form) or `--gateway-ip-man` (raw IPv4, HPID 5) goes to the server; datagrams from the server go back as HPDATA (`gateway.c:mobitex_gw_uplink`, `gateway.c:mobitex_gw_uplink_ip`, `gateway.c:gw_read`) | Implemented | The CUDP and raw-IP payload forms are Palm practice, not MIS (10) | |
| HPDATA from a mobile to a MAN not known here, with `--gateway-tun` | MASC L9944–9958 (transfer not possible: the MPAK goes back); the CUDP encoder of the Palm's Mobitex interface (ip-routing.md) | Goes to the host's TUN device as IPv4 only in the CUDP form the Palm builds (`gateway.c:cudp_form_valid`): the short form 0x80 alone, or field flags 0x40/0x20/0x10/0x08/0x04 and no other bit, each flag only with a field value that differs from its default (the version octet with header length 5), the destination address only with 0x40 and with the MPAK's addressee in its low 24 bits. Any other higher protocol ID (e.g. 2, 3, 4, 12, 98, 147, and 64 with a header length other than 5) and the Palm's raw form with bit 0 (a datagram with IP options) go back NO_TRANSFER as any MPAK to an unknown MAN (`link.c:link_switch_cudp`, `link.c:link_switch_back`); `tools/mobitex/test/synth.sh hpid` | Partial | The flags share their octet with the higher protocol ID: HPIDs that are also valid flag sets (8, 16, 24, 32, 40, 48, 56, 128, and those with 64 whose version octet is not 0x45 but has header length 5) with a header that parses still go to the host. The raw form with bit 0 is not routed | Only by the addressee: a host MAN list for the TUN device instead of "any MAN not known" |
| Returned MPAKs to the host (negative acknowledgement, IN_MAIL, POSACK) | MASC L6270–6320 | `gateway.c:mobitex_gw_returned`: a return datagram with the traffic state (and a POSACK bit no source can set today) | Implemented | | |
| Host traffic held to the base's queue limits | MIS L10502–10503 | `gateway.c:gw_backlog_put`, `gateway.c:mobitex_gw_drain` (instead of CONGEST). A host datagram identical to one still waiting for the same mobile is not queued again (08 §12.7) | Implemented | | |
| MASC radio-modem commands (F, P, PA, QA, K …) | MASC L811–5662 | — | Not applicable | They run between a terminal and its own radio modem | |
| MTP/1 transport protocol | MTP/1 Rev A (03 §3) | HPDATA passes through untouched | Not applicable | End-to-end, between terminal and host | |

## 9. In the standard, not mentioned by the code

Rows above already cover OAA, APPLICATION OPTIONS, TIME, AREALIST, fleet division, TST and the fixed-terminal links. Also:

| Feature | Standard (source) | Code (where, how) | Status | Why (if not) | Can be implemented? |
|---|---|---|---|---|---|
| Dynamic power control: TXPOW in the sweep, threshold TXADJ 25 dB | MIS L9781–9799, L10283–10285 | A fixed `--txpow` (0) in SVP1/SVP3 | Partial | The algorithm is in the missing link-layer chapter; TXPOW is one value for all mobiles of a base | Only by guess: lower TXPOW when every mobile is heard strongly [inf]. Low value |
| Network parameter storage, DEFAULT/CURRENT/TEMPORARY lists, INVALID_LIST, BIC_TIME, scanning | MIS L10218–10372, L10517–10573; MASC L5148–5266 (PA09) | — | Not applicable | Mobile side | |
| Mobile Location Code | MIS L11424–11465 | — | Not implemented | No location service | Yes; nothing would use it |
| Area ID list for roaming decisions | MIS L2356–2361 | — | Not applicable | Mobile side | |
| Typical subscriber limits, BAS hierarchy, NCC | MIS L10504–10507; MIS ch. 4 (L1806–3376) | — | Not applicable | One base, no network | |

## 10. Defaults that follow the real network or the Palm, not the MIS typical value

MIS calls its table "typical" and "subject to change without notice" (MIS L10455). Where a real capture or the Palm disagreed, the code follows them. Each value is an option.

| Parameter | MIS typical (source) | osmocom default | Why |
|---|---|---|---|
| `<SVP1>` MAX_REP MOB | 4 (MIS L10470) | 3 (`--max-rep`) | The real SVP1 carries 3 (09 §3) |
| GOOD_BASE / BAD_BASE | 5 / 1 dBµV (MIS L10463–10466) | 9 / 9 | Real SVP1. MASC L10657–10660: these "should not be used" by battery-saving modems |
| BETTER_BASE | 6 dB (MIS L10467–10468) | 5 | Real SVP1 |
| SCAN_TIME MOB / PORT | 1.5 s / 1.2 s (MIS L10471–10473) | 0.5 s in both SVP1 and SVP3 | Real SVP1; SVP3 has no value of its own |
| `<SVP1>` TIME_TO_NEXT | 10 s (MIS L10475); "38 or 39 [250 ms]" in the 800 MHz table (MIS L8229) | 9 (fixed in `mobitex.c:mobitex_tx_svp`) | Real SVP1; the Palm reads it in seconds (08 §11.8) |
| `<SVP3>` PERIOD | 5 (MIS L10479) | 1 (`--svp3-period`) | A battery-saving Palm gets MAX_REP at its first wake (08 §11.5) |
| REVISION INFO | real FRI byte 0x11 = 1 (09 §2) | 0 | Section 4 |
| MRM seq | 0–15 (MIS L3155); PA02 SEQ_NUM_UP 0–14 (MIS L24011) | 1–14 | The Palm takes 0 as a reset and 15 as unnumbered (07 §3) |
| Base ID / area ID | no value | 0 / 0 | The real Palm locked onto 1 / 1 (09 §1) |
| SVP interval | `<SVP>` interval < 20 s (MIS L3295–3300) | 0.5 s (`--svp-interval`) | Keeps the roam signal and the free cycles frequent |
| TRANSACTION_TIME | 12 s (MIS L10489) | 10 s (`--battery-saving medium`) | The real downlink capture sends 10 s, and it is the terminals' own value until they receive an SVP6 |
| DEEP SLEEP INHIBIT | 5 (MIS L10489) | 0 (`--deep-sleep-inhibit`) | The real downlink capture sends 0 |

Values equal to the MIS table: RSSI_PROC 1, RSSI_PERIOD 100 ms, TXPOW 0, CYCLE_TIME 10 s, `<SVP6>` TIME_TO_NEXT 39, EVALUATE_CURRENT 60 s, EVALUATE_OTHERS 3, `<SVP5>` PERIOD 3, TIMEOUT 240 min, MAXIMUM ATD/REB REPETITIONS 1, AKT threshold 2, INACTIVATION THRESHOLD 6, RAND/FREE_SLOTS 5/5, MAX_ACCESS 1, SLOT_LENGTH 68 ms, MAX_REP BAS 3, queues 100/16.

## 11. Counts

136 rows in sections 1–9 (section 10 is a list of values, not counted):

| Status | Rows |
|---|---|
| Implemented | 77 (many [inf]: the layout is from the Palm or captures, MIS Open has none) |
| Partial | 29 |
| Not implemented | 16 |
| Not applicable | 14 |

Short version: the radio layer, the link-layer frames the Palm uses, channel access, the battery-saving sweep and the link layer's delivery rules (MAX_REP, AKT, inactivation, SVP5, mailbox, queues), switching between the subscribers of this base with address lists, POSACK_F and UNKNOWN_F returns, the mailbox and every return for a terminal's MPAKs, groups other than 7, personal subscriptions with login, the time stamp, the network time (hourly and at registration) and over-the-air activation are done. Not done: the ESN check, the repeat of a LOGOUTORD the old terminal missed, and a standard host interface. AREALIST, DIE and the other network DTESERV MPAKs are sent only on the operator's order from the FIFO.

## 12. What could be implemented next

Sorted by the evidence first, then by value. Effort: S = hours, M = a day or two, L = more.

**A. The layout is in the MIS/MASC text; only code is missing.**

1. **Time stamp**: done (`link.c:link_mpak_stamp_time`).
2. **MAILBOX_F on LIVE, GROUPLIST and AREALIST**: done (`mobitex.c:mobitex_dteserv_flags`).
3. **Switching between subscribers**: done (`link.c:link_switch_mpak`), with SENDLIST fan-out (`link.c:link_switch_sendlist`), POSACK_F copies to mobile senders (`link.c:link_rx_ack`) and UNKNOWN_F returns (`link.c:link_switch_unknown`); the mailbox for a terminal's MPAKs and the later returns to it (CONGEST, MAX_REP, IN_MAIL, mailbox expiry): done (section 7). Evidence: MASC L6243–6320, L6433–6437, L6497–6503; MIS L12560–12573, L13249–13279.
4. **ESN check** (S–M, low priority: a test network): an ESN allow-list option; BORN/ACTIVE/ROAM with an unknown ESN are ignored (logged, not answered), not answered with DIE (DIE and ESNREQ are sent from the FIFO only, section 6). Evidence: MIS L13935–13957, L15864–15867, L16115–16199, L17142–17267; MASC L7627–7630. Send DIE only to the emulated Palm: a Palm VII without recent data answers it by clearing its own MAN in flash (07 §6), so a real one would need re-activation. MIS: UNBORN until LIVE and GROUPLIST come (MIS L9329–9360).
5. **ROAMORD, INFOREQ, ESNREQ, TIME, AREALIST, DIE, LIVE, LOGOUTORD, FLEXLIST from the FIFO**: done (section 6). TIME also hourly and at registration: done (`mobitex.c:mobitex_time_tick`, `mobitex.c:mobitex_tx_time_registered`).
6. **Groups other than 7**: done (`--group`, `main.c:option_group`, `link.c:link_tx_group_mrm`).
7. **Personal subscriptions**: done (`--subscription`, `psub.c`, `mobitex.c:mobitex_rx_loginreq_psub`, `link.c:link_psub_login`). The mailbox for an MPAK from a terminal to a subscription logged in nowhere: done (section 7). Still open (S): the LOGOUTORD repeat when the old terminal next sends (MIS L18639–18641).
8. **Separate SVP3 PORT values** (S): SCAN_TIME 1.2 s and its own GOOD/BAD/BETTER. Evidence: MIS L10459–10473. Effect on the Palm in battery mode [inf] (08 §11.8).
9. **MASC fixed-terminal host interface** over TCP (M–L), beside the UDP gateway. Evidence: MIS L20148–20366, MASC L500–810 and L1179–1465.

**B. The layout comes only from Palm VII behaviour [inf]; check on the emulated Palm.**

10. **SVP5 list form** (S): several MANs per SVP5. Evidence: 07 §8.4.
11. **SVP3 list entries in the Palm's layout, then the FBI bits in UPFREQ** (S): 4-byte entries from frame byte 0x16, channel first (07 §5, 09 §3). Evidence: MIS L10659–10660, L10874–10876; whether the Palm masks them is [inf].
12. **Fleet division** (S code, M test): address and mask in FRI/SVP. Evidence: MIS L3258–3275; field position from Palm VII behaviour [inf].
13. **TST and the MIS Silence** (S code, M test): a TST, or a header with CFlags bit 0, when an uplink frame starts; the Palm withdraws its free cycle until the next FRI (07 §1). Evidence: MIS L3224–3229; Palm VII behaviour (07 §1). Which of the two the MIS means is [inf].

**C. Blocked on a supervised real-Palm capture.**

14. **REVISION INFO ≥ 1** and with it `<SBF_ACK>`, SKIPNUM-timed delivery (LOWPOWER and its SSS are already decoded), alternating sort order, SKIP_TRANS (M). Evidence: MASC L10527–10762; SBF_ACK layout from the M3000 (14 A.4). One capture of a real Palm's SBF_ACK settles it (14 A.6).

**D. Needs a second channel (two SDR channels).**

15. **BKD, SVP2 commands, SVP4**: traffic channel and local system channel orders (M). Layout as the Palm VII reads it [inf].

**E. No source; not worth doing without one.**

Voice frames and MAX_SPEECH (14 B.3), Mobitex 1200 (no frame format known; the base's unverified 1200 mode is removed, §1.1), EXTENDED AKT SUBSTITUTION TIME, `<SVP5>` REDUCTION PERIODICITY, the separate `<SVP5>` INACTIVATION THRESHOLD.
