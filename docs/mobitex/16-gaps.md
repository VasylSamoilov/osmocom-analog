# 16 — Gaps: what the base does not do yet, and what can be done

The plan for what comes next is in `TODO.md`.

Summary of the conformance table in `15-standard-conformance.md` (2026-12-18, the radio and timeline rows 2026-12-20): what the standard (MIS, MASC) specifies against what osmocom's base does. Details, sources and code references are in 15.

## Counts (15, sections 1–9)

| Status | Rows |
|---|---|
| Implemented | 77 |
| Partial | 29 |
| Not implemented | 16 |
| Not applicable | 14 |

Many "Implemented" rows on the radio and link layers are [inf]: MIS Open leaves out the radio chapters (MIS L742–746) and MASC does not describe the frames (MASC L9013–9015). Those layouts come from Palm VII behaviour, real captures, BH, MobyMon or the M3000; each row in 15 names its source.

## Done

- The radio layer, with GMSK BT 0.3 and an uplink AFC.
- Every link-layer frame the Palm uses, both ways: MRM, ACK, NACK, REB/RES, ABD/ATD, ABL/ATL, AKT, FRI, SVP1/3/5/6.
- Channel access and the half-duplex uplink timeline, checked on air with a real Palm VII (08 §12).
- The SVP6 battery-saving sweep with traffic list, ADDRESSED, G7 and SVP6NUM; mode unknown until MODE (08 §11.11).
- MAX_REP, the AKT threshold, inactivation, SVP5 polling, the mailbox and both queue limits.
- The HPDATA gateway.

## Gaps

- ~~No switching between subscribers~~: done (an MPAK to another subscriber is switched to it, else returned with NO_TRANSFER).
- ~~No network time stamp~~: done (minutes since 1985-01-01, on downlink PSUBCOM MPAKs). The 24-bit count runs out in November 2016; `--retro-time` (on by default) moves the date to the latest year up to 2015 with the same calendar.
- **No ESN check:** DIE, AREALIST, ESNREQ, INFOREQ, ROAMORD and LIVE are sent only on the operator's order from the message FIFO (15 §6); DIE only to the emulated Palm.
- **A terminal that kept a DIE state:** the MIS has it send BORN, which gets LIVE and GROUPLIST. One that sends ACTIVE instead gets no LIVE (the MIS answers ACTIVE with nothing) unless the operator orders `LIVE <MAN>`; that LIVE waits in the mailbox, without `--mailbox` too, until the terminal is heard (15 §6). DIE is not kept in the mailbox (MIS; MASC L10373 would keep it).
- ~~No network time~~: done. TIME goes to the All Terminals group at each full hour (`--time-hourly`) and to a terminal that registers with BORN, ACTIVE or ROAM (`--time-on-register`); the MIS says only "when traffic load permits". Both are off by default.
- ~~LOGINREQ is always granted~~: done with `--subscription` (password checked, LOGINREF instead of the MIS's ILLEGAL return, LOGOUTORD to the old terminal, FLEXLIST after each change and on FLEXREQ, at most 7 per terminal). Still open: a LOGOUTORD the old terminal missed is not repeated (MIS L18639–18641). ~~An MPAK from a terminal to a subscription logged in nowhere goes back NO_TRANSFER~~: done (the mailbox, with MAILBOX_F and `--mailbox`).
- ~~Only group 7~~: done (`--group`).
- ~~UNKNOWN_F is not handled~~: done (back to the original sender NO_TRANSFER, the flag cleared). ~~No POSACK for mobile senders~~: done (the delivered copy goes back; never mailboxed; none for group traffic).
- ~~Later returns to a mobile sender are only logged~~: done (CONGEST, NO_TRANSFER after MAX_REP, the IN_MAIL copy and the mailbox expiry go back to the sending terminal; a return that cannot reach it goes to its mailbox or is lost). ~~No mailbox for a terminal's MPAKs~~: done (to an inactive terminal, one not heard yet, a subscription logged in nowhere; POSACK FROM_MAIL after the mailbox).
- **No standard host interface:** `gateway.c` uses its own UDP format, not MDOT, X.25 or fixed-terminal MASC.
- **HPDATA to a MAN not known here with `--gateway-tun`:** only the Palm's CUDP form goes to the TUN device, other higher protocol IDs go back NO_TRANSFER; but an HPID that is also a valid flag set (8, 16, 24, 32, 40, 48, 56, 128 …) with a header that parses still goes to the host, and the Palm's raw form with IP options (bit 0) is not routed (15 §8).
- **REVISION INFO defaults to 0** (`--revision-info`): the short ACK (SBF_ACK) is decoded when a terminal uses it; LOWPOWER is decoded and its SSS sets the mobile's mode, but the SKIPNUM it carries is not used (14).
- **The SVP3 channel list** is read correctly by the Palm only by coincidence (09 §3).
- **Defaults** that follow the real capture or the Palm instead of the MIS typical value (15 §10): MAX_REP MOB 3 vs 4, GOOD/BAD 9/9 vs 5/1, SCAN_TIME, SVP3 PERIOD 1 vs 5, seq 1–14, REVISION INFO 0.

## Can be implemented next (the MIS/MASC text gives the layout)

| # | Item | Effort | Source |
|---|---|---|---|
| 1 | ~~Network time stamp~~: done | | MASC L6689–6707 |
| 2 | ~~MAILBOX_F on LIVE, GROUPLIST and AREALIST~~: done | | MIS "Raised flags" |
| 3 | ~~Switching between subscribers~~: done, with SENDLIST fan-out, POSACK for mobile senders, UNKNOWN_F, the mailbox for a terminal's MPAKs and the later returns to it (CONGEST, MAX_REP, IN_MAIL, mailbox expiry) | | MASC L6243–6320 |
| 4 | ESN allow-list, low priority (a test network): a registration with an unknown ESN is ignored, not answered with DIE. DIE and ESNREQ are sent from the FIFO only; DIE only to the emulated Palm: a real Palm VII with no recent data answers DIE by clearing its own MAN in flash (07 §6) | S–M | 15 §6 |
| 5 | ~~ROAMORD, INFOREQ, ESNREQ, TIME, AREALIST from the message FIFO~~: done, with DIE, LIVE, LOGOUTORD and FLEXLIST. The Palm answers ROAMORD with ROAM, INFOREQ with INFO, ESNREQ with ESNINFO: cheap probes. TIME also hourly and at registration: done | | 15 §6 |
| 6 | ~~Configurable groups~~: done; ~~personal subscriptions and login~~: done, still open the LOGOUTORD repeat (S); separate SVP3 portable values (S); fixed-terminal MASC host interface over TCP (M–L) | S–L | 15 §6–8 |

## Needs more than the text

- **Layouts known only from Palm VII behaviour [inf], testable on the emulated Palm:** the SVP5 list form, the SVP3 entry layout and FBI bits, fleet division, TST / the MIS Silence.
- **One supervised real-Palm capture (on air, with the operator's licence):** REVISION INFO ≥ 1, with SBF_ACK, LOWPOWER, SKIPNUM, sort order and SKIP_TRANS (14).
- **A second channel:** BKD and the SVP2/SVP4 orders.
- **No source at all:** the voice frames (14 part B), 1200 baud, EXTENDED AKT SUBSTITUTION TIME, SVP5 REDUCTION PERIODICITY, the separate SVP5 inactivation threshold.
