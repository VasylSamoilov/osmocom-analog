# Mobitex notes (Palm VII / VIIx, US 900 MHz RAM network)

Findings for osmocom's `mobitex` base, each with its source: official documents (MIS open version, MASC guide,
Palm OS SDK headers), captures, emulator observations and the observed behaviour of the Palm VII / VIIx.
Marked [inf] where inferred.

What the base does now is described in the header comments of `src/mobitex/link.c` (link layer: per-mobile
seq, repetitions, mailbox, AKT, inactivation, SVP5 poll, uplink timeline, REB/RES) and `src/mobitex/gateway.c`
(datagrams to and from the server), and in `src/mobitex/mobitex.h` (frame and field layouts).

| file | what |
|---|---|
| `quick-start.md` | **Start here for a real Palm**: from a built tree and a USRP B210 to an activated Palm doing web clipping, mail and MbxTest (key, TUN, crystal, batteries and power, HotSync, the network, Activate, troubleshooting) |
| `quick-start-blackberry.md` | **Start here for a real BlackBerry (RIM 950/957)**: from a built tree and a USRP B210 to a handheld registering and doing mail through Bramble (crystal, frequency, the gateway and base, register, mail both ways, encrypted mail, address lookup, browser, the no-radio path, troubleshooting) |
| `01-mis-spec.md` | MIS (Mobitex Interface Specification, open version): catalog of what it says, with line numbers |
| `02-masc-mobione.md` | MASC/MPAK Protocol Description and MobiOne User's Guide: catalog |
| `03-other-sources.md` | other sources (BH 2008 paper, Ericsson documents, hobbyist decoders, team notes) and where they conflict |
| `06-palm-vii-tx-frames.md` | Palm VII: every frame it transmits, TX flags, sequence numbers, DTESERV MPAKs |
| `07-palm-vii-rx-frames.md` | Palm VII: how downlink frames are received and answered; §7 REB/RES selective repeat, §8 SVP5 (re-activation poll) and the SVP6 list |
| `08-palm-vii-timing.md` | uplink timing and timer values (air time, latency), the transmitter battery checks, the battery-saving sweep; §12 **what the base does on its timeline with a real Palm VII**: idle fill and roam signal, GMSK, no downlink in the free cycle's slots, the mobile's turn after our ACK (`--turn-cycles`), uplink answer windows from the SDR latency and released on arrival, the gateway's duplicate drop, the access-request length check, each with its evidence |
| `09-osmocom-vs-palm-audit.md` | bit-level audit of osmocom against the Palm VII (all required changes done; later changes in 08 §12) |
| `10-ctp.md` | CTP and RMP between the Palm and the Palm.Net proxy ("Elaine"); §9 mail |
| `11-cml-clipper.md` | Web Clipping: URL request and response, CML, https; §5 response size, page cache, the " !!" mark |
| `13-errors.md` | error replies and the exact texts Clipper and iMessenger show |
| `14-sbf-ack-and-voice.md` | `<SBF_ACK>` on-air layout as the M3000 sends it [inf]; Palm conformance not yet captured. The deprecated voice frames |
| `15-standard-conformance.md` | what MIS and MASC specify against what the base does, area by area: status, why not, and what can still be implemented (prioritised) |
| `palm-vii-32-results.md` | **The whole test set on the emulated Palm VII (Palm OS 3.2)**: activation and every answer, deactivation, web, mail, Diagnostics, MbxTest; differences from the VIIx; screenshots in `palm-vii/` |
| `TODO.md` | **what comes next**: other Mobitex terminals (Ericsson, RIM, host interface, the MIS) in build order, smaller items, Palm VII, real hardware |
| `16-gaps.md` | the gap list: what the base does not do yet, what can be implemented next and on what evidence (summary of 15) |
| `real-palm-run-2026-12-15.md` | B210 base and a real Palm VII: its first bursts, before the base decoded them |
| `real-palm-run-2026-12-19.md` | **B210 base and a real Palm VII on air, 2026-12-19/20**: what works (activation, web, https, mail, MbxTest 8 of 8), the missed downlink MRMs and their fixes, the extra MRMs after a new base process, the A/B tables (answer windows, duplicate drop, `--turn-cycles`), the Palm's receiver stopping, the refused power-up |
| `palm-vii-charging.md` | **Palm VII transmitter battery and charging**: voltages and thresholds (mV, inferred), the battery layer's selectors and power-load request, when a charge starts and ends, suspended charges, why the radio refuses to power up during a charge and how to read the reason, what Diagnostics and MbxTest do, the real unit's readings |
| `palm-vii-frequency.md` | **Frequency with a real Palm VII**: channel formula, the B210's `--sdr-ppm`, the base's uplink AFC line, the Palm's own frequency correction (aging) and its quiet band, how to set `--sdr-ppm` for a Palm, the counters to watch |
| `real-palm-dlp-tools.md` | pilot-link build and identity tools for a real Palm |
| `activation-workflow.md` | **Activating a Palm VIIx on our network, step by step** (key over HotSync with `palm-ident.py`, the network, every Activate screen, troubleshooting, emulator rehearsal) |
| `server-key.md` | **Our own https server key: manual** (protocol, algorithms, make, install over HotSync or in the emulator, proxy, key change, troubleshooting, limits) |
| `activation-test-states.md` | Producing every activation answer from the osmocom side (grant codes, returned request, no answer, cancel, pre-activated), with screenshots |
| `web-clipping-and-mail.md` | **Guide to Elaine's services**: your own pages, demo pages for the built-in web clipping applications, files for the i705, mail to and from the Palms, Internet mail, the i705's own POP3/IMAP accounts, its Business account and new mail notices; page cache, forms, missing pages, long requests and mails |
| `web-clipping-pages.md` | **What a page can show on the Palm VII (Palm OS 3.2)**: every Web Clipping feature with its source and how the Palm VII draws it, 4-level grey pictures, %zipcode and %deviceid; Elaine's sample applications (weather, news, quotes, ... bank, photo) that use them all; screenshots in `palm-vii/`; pages from the web (feeds, reader mode, Wikipedia, pagination, pictures, settings) |
| `ip-routing.md` | **Overview of what goes where**: the Palm's IP forms (C-UDP, raw IP), what the base passes to Elaine or the host, what Elaine answers, plain TCP/UDP/ICMP sockets in an application; the TUN set-up (`--gateway-tun`), MbxTest, keeping the radio up |
| `palm-i705-battery-saving.md` | The Palm i705's radio between transactions: its sleep after each SVP6 (from the ROM), what it means for requests and answers, and its channel scans (commands 0x19, 0x36, 0x41-0x43, 0x4B and what the radio library reads from their answers) |
| `provisioning-blackberry.md` | **Provisioning a BlackBerry 957**: what the handheld, the base and Bramble send each other, in order: joining the network, getting the gateway MAN, the service records, accepting the encrypted mail record; a complete run with times, and what to check when it stops |
| `blackberry-radio-repair.md` | **BlackBerry 957 without a Radio icon**: how to recognise the fault, build, load, use and remove the repair program `tools/mobitex/bb-radiofix`, and how the handheld keeps the mark that blocks its radio |
| `blackberry.md` | **BlackBerry (RIM 950/957) mail over Mobitex**: MDP, the gateway envelope, the container, the mail; address lookup and the web browser (software 2.5); the 2002 capture decoded byte by byte; the radio link and idle cadence the base sends; our gateway `tools/mobitex/bramble` (`--gateway-term`). Getting started: `quick-start-blackberry.md` |

Tools: `tools/mobitex/` (its README lists them). MbxTest, the Palm test application (every way to use the radio, the
radio counters, the transmitter charge state, the radio power-up at each test, remote control over the cradle serial
port, on by default): `tools/mobitex/palm-test/README.md`.
