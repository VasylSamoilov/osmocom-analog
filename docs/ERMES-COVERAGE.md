# ERMES coverage: what the encoder supports and what the scheduler verifier checks

The gap list of the scheduler verification (docs/SDR-CLOCK-CALIBRATION.md section C). One row per
feature or rule of the standard, with clause and PDF page (read from the page images in
`~/projects/ermes/docs/ermes-index/pages/`; "(p. from toc)": the page image was not opened). The
trace in `ERMES-TRACE.md`; the checker's
rules in `src/test/ermes_sched/check_trace.py --rules`.

Status:
- **S-enc**: supported by the encoder; **S-dec**: by the decoder (`rx.c`).
- **NS**: not supported.
- **N/A**: a network or subscriber feature of other software (noted only).

Checked: the checker rule(s) and the scenarios (`src/test/ermes_sched/*.scn`) that exercise the row;
"not checked" says why (most often: not in the trace, which shows the batch layout, not the bits).

## ETS 300 133-4 (air interface)

| Feature / rule | Clause, page | Status | Where / why | Checked |
|---|---|---|---|---|
| Sequence of 60 cycles on the UTC hour; cycle = UTC minute | §4.1 p.10 | S-enc, S-dec | `scheduler.c` start_time, one grid for all channels | hour_wrap (cycle 59 -> 0 under HNL, CTAP, NUM, SUB-SPACING); the UTC lock itself not (the harness has no clock) |
| 16 batches a subsequence; slots 0-14 154 codewords, slot 15 190 | §4.1 p.10, §4.5 p.14, Table 1 p.13 | S-enc, S-dec | `code.c` ermes_batch_length(slot) | SLOT-LEN, all scenarios |
| Shortened subsequences; time-divided networks (Fig.17) | §4.5 p.14, §9.1 p.29 | NS | the transmitter is continuous | - |
| Batch type of each slot per channel (Fig.3) | §4.1 p.10, Fig.3 p.11 | S-enc, S-dec | `code.c` ermes_channel_batch | CH-BATCH (channels 1, 2, 9, 11) |
| Batch structure I/J/K (Table 1, Fig.4) | §4.4 p.12-13 | S-enc, S-dec | `code.c`, `frame.c` | CAPACITY (5+I+J+9K = length, J formula, K bound, partition sum), all scenarios; plain_pages fills a batch (31 IAs, J=1, K=13) |
| Version compatibility, IVR1 | §4.6 p.14 | S-enc, S-dec | default an I1 01.00 network (no version sent); `--network-version` (>= 02.01) sends it as SSIT 0010, needed for alpha2/numeric2; the decoder logs it | SSI-VERSION; edition2.scn, options.scn (alpha2 refused without it) |
| Sync partition PR, SW1 | §5.2 p.15 | S-enc, S-dec | `frame.c` | not checked (bits; test_ermes_code) |
| SI words: country, operator, PA, ETI, BAI, FSI, cycle, SSN, batch | §5.3.1 p.15-16 | S-enc, S-dec | `frame.c` | SI-NET (FSI, BAI, PA as configured), ETI; cycle/SSN/batch as the trace's time slot; country/operator not checked; idle_hour, all scenarios |
| SSI 0000 / 0001; cycling of all 13 SSIT values ("shall") | §5.3.2 p.16-17 | S-enc | default `--ssi hold` sends only 0000/0001 (our choice fe19b69, captures: an I1 01.00 network); the 13 values with `--network-version` (an edition 2 network, SSIT 0010 the version, §4.6.1 p.14, Fig.9 p.17) or `--ssi cycle` | SSI-HOLD (the hold schedule), SSI-VERSION (the 13-value cycle and the version, edition2.scn), SSI-TIME (hour, day; weekday, month: Fig.7-8 p.17) |
| Zone in the SSI at least once an hour to every pager | §5.3.1.1 p.16 | S-enc | hold: 0000 in every batch of even subsequences | ZONE-HOURLY (every batch type of every channel within 3600 s); idle_hour (87 min) |
| Address partition: own batch type only, highest IA first, descending; <= 140 codewords; APT always | §5.4 p.18 | S-enc, S-dec | `frame.c` sorts the IAs | IA-DESC (non-increasing: one IA per message), IA-TYPE, CAPACITY |
| PAD in a batch with message codewords and no IA | -5 §7.1.2 Fig.4 p.17, §7.8 Fig.16 p.23 (receiver tests); OBS NEC 2026-11-27 | S-enc | `frame.c`; our choice 2289309/ba98a15 | PAD (only then, never next to an IA, never in an idle batch) |
| Message header LA 22, MN 5, EB 1, AII 1, VIF 7 | §5.5.1 Fig.10 p.18 | S-enc, S-dec | `frame.c` ermes_header_words | kind and number only (trace); the bits by test_ermes_code |
| VIF with AII 0: category, UMI, alert | §5.5.1.1 Table 9 p.19 | S-enc, S-dec | | plain_pages sends tone/numeric/alpha, urgent, alert 0..7; the fields not checked (not in the trace) |
| AIT 000/001 long message; AIF category + link counter (ed.2 form: alpha2/numeric2; ed.1 form AIT 001 in all, -4 ed.1 §11.4 p.30: alpha/numeric) | §5.5.1.2.1 p.20, §10.4 p.33-34 | S-enc, S-dec | `queue.c` submessage=, only to receivers with book `long=1` (-5 §6.5.1 p.16: optional), `frame.c` | SUB (first flag, AIT by form, link chain to 0), NUM (one number), IA-PER-MSG; long_interleaved, long_receivers (long=0 and not in the book: run on; submessage= refused), edition2, hour_wrap, ctap17, mixed_load |
| AIT 110/101 long message with a character set | §5.5.1.2.1 p.20 | S-enc (alpha2), S-dec | | edition2 (Cyrillic); the AIT is in the trace (`ait`) |
| AIT 010 remote programming (Tables 12-14) | §5.5.1.2.2 p.21, §10.7 p.34 | S-enc, S-dec | FIFO type `remote` (item, F, values); the decoder shows F and the item's fields, with the ed.1 differences (p.18-19) | options (queued, numbered, visitor; SM 00000 and a group refused); file to file both ways against kobby-ng, all five items (2026-12-08) |
| AIT 100 AIN 0001 latest number again | Table 15 p.22, -2 §4.3.1.3.3 p.20 | S-enc, S-dec | FIFO `lastnum`, automatic filler | NUM (carries the latest), LASTNUM-AUTO, MEMBER-EXCL; lastnum_filler, options, mixed_load |
| AIT 100 AIN 0010 character set (Fig.13) | §5.5.1.2.3 p.22 | S-enc (alpha2), S-dec | only for a set other than 00000 | edition2 (Cyrillic); options (an optional set on alpha refused); the AIF not in the trace |
| AIT 111 CTAP pointer; CTA = 18 ones + AIN | §5.5.1.2.4 Table 16 p.22 | S-enc, S-dec | | PTR-AFTER-IA, SAME-CTA, TEXT-NUM0; all group scenarios |
| EB 1: 13-bit OPID after the header | §5.5.2 p.22, Table 8 p.19 | S-enc, S-dec | `opid=` | HNL with ENL (options, hour_wrap); the OPID bits not in the trace |
| Data packing, termination and fill (alpha EOM, numeric space, transparent) | §5.5.4 p.22-23 | S-enc, S-dec | transparent: the data, a 1 bit, zeros (Fig.14); decoded up to the last 1 bit | codewords per message only; options (transparent bits and hex queued); file to file both ways against kobby-ng (2026-12-08) |
| MD before, between and after messages; idle codeblocks of MDs | §5.5.5-5.5.7 p.23 | S-enc, S-dec | | CAPACITY (message codewords + idle + leading MD = 9K), REST (no MD before a rest) |
| BCH(30,18), interleaving 9 x 30, modulation | §6-§8 (p. from toc) | S-enc, S-dec | `code.c`, `dsp.c` | N/A for the scheduler (test_ermes_code) |
| FSI/FSN (Fig.18) | §9.2 p.29-30 | S-enc | `code.c` ermes_fsi_has_fsn, book `fsn=` | FSN; group_two_channels, group_spread_channels, mixed_load, options (FSN 12 on FSI 28: refused) |
| BAI | §9.3 p.30, §9.5.2 p.31; -4 ed.1 §10.3 p.27 | S-enc, S-dec | `--bai` per network; OBS NEC 2026-11-28: BAI 1 no lock, no pages (ed.1: home receivers "should not lock") | SI-NET (as configured); idle_hour (BAI 1) |
| ETI = 1 exactly with an external receiver's IA in the batch | §9.4 p.30 | S-enc, S-dec | `frame.c` | ETI; idle_hour, options, hour_wrap |
| Individual call: IA in its own batch, message in the same or a later batch (+0..+15), one IA per message | §10.2 p.31, §10.8.1 p.34 | S-enc, S-dec | the encoder always uses the IA's batch (our choice C4) | IA-PER-MSG, IA-ORPHAN, IA-TYPE |
| Message number + 1 from the previous one, 1..31 | §10.2 p.31, -2 §4.3.1.3 p.18 | S-enc, S-dec | `numbers.c`, book | NUM (31 -> 1 in plain_pages and mixed_load) |
| Group call: 3 stages, CTA, number 00000 | §10.3 p.32-33 | S-enc, S-dec | `scheduler.c` group_* | PTR-AFTER-IA, TEXT-AFTER-PTR, TEXT-NUM0, SAME-CTA; group_* scenarios, ctap17, lastnum_filler, hour_wrap, mixed_load |
| Group text within 12 s of the first member's IA | §10.8.2 p.35; -5 §7.8 p.23 | S-enc, S-dec | the encoder counts per channel (+1..+15 from that channel's first IA) | TEXT-15-MEMBER (every member); TEXT-15-FIRST per channel (user decision 2026-11-28, -5 §7.8 p.23; the literal -4 reading, group-wide, would flag group_spread_channels); group_text15_runon (text at +15 running on into +16) |
| CTAP reuse: no new text before last IA + 12 s; reallocation allowed after the text commenced | §10.8.2 p.35, Fig.22 | S-enc | stricter: no reallocation until +16 (our choice C8) | CTAP-REUSE, CTAP-REALLOC; ctap17 (16 + 1 calls) |
| Long message as a group call, remote programming of a group | §10.1 p.31 | NS | refused (our choice) | - |
| Long messages: in order, one number, each initially addressed | §10.4 p.33 | S-enc, S-dec | other messages may go between (our choice C12) | SUB, NUM, IA-PER-MSG; long_interleaved (a page between: n, n+1, n) |
| Time between submessages <= active-cycle period + 1 min | §10.4 p.34 | S-enc | kept: a submessage is due one chance early, its last chance kept free (an error logged if ever exceeded) | SUB-SPACING; long_spacing, long_spacing_hol, long_spacing_text, long_interleaved (HNL 1), hour_wrap, mixed_load (HNL 1) |
| Run-on into further batches, rest first after the address partition, no MD | §10.5 p.34 | S-enc, S-dec | `frame.c` carry | REST, RUNON-LAST; runon (3 batches), group_busy, plain_pages, mixed_load |
| Continuation into the next subsequence; a gap of a subsequence or more must use §10.4 | §10.6 p.34 | S-enc | a rest always continues in the next slot | REST (the next slot, never a gap); runon crosses slot 15 -> slot 0 |
| Search termination 12 s / PA change | §10.8.1 p.34, §10.8.2 p.35 | S-dec (12 s) | | IA-PER-MSG / PTR-AFTER-IA / TEXT-15 use +15 |
| Battery saving, batch level (high RIC) | §11.1 p.35 | S-enc | IA order | IA-DESC |
| Subsequence mask SM | §11.3 p.35 | S-enc | book `sm=` (home) / `esm=` (visitor), default 11111; every initial address; `ssn=` outside it refused | SM (every IA); sm (pages, visitor, group stage 1, long submessages, ssn= refused) |
| HNL/ENL active cycles (Table 19; defaults 000/010) | §11.4 p.36 | S-enc | book `hnl=`/`enl=` | HNL (every IA, stage 1 and fillers included); hour_wrap (HNL 2, 5; ENL 1), options (ENL default 2), long_interleaved, mixed_load |
| Cycles within ±2 ms of UTC | §12.4 p.37 | S-enc | `--utc-relock` off by default | N/A for the harness (no clock) |

## ETS 300 133-2 (services)

| Feature / rule | Clause, page | Status | Where / why | Checked |
|---|---|---|---|---|
| Tone-only, numeric (Table B.1), alphanumeric (Table B.3) | §4.2.1-4.2.3 p.11-12 | S-enc, S-dec | the network's maximum, default the system's (9000 alphanumeric, 16000 numeric, -2 §4.2.2-4.2.3; `--max-alpha`, `--max-numeric`), also the whole of a long message, run on over the batches; sent and decoded whole at the maxima file to file (2026-12-08) | plain_pages (codewords, capacity); long_receivers (too long refused) |
| Transparent data | §4.2.4 p.13 | S-enc, S-dec | type `transparent`, bits or 0x hex, one message (run on; no long message: §10.4 does not place the closing 1 bit in a first or intermediate submessage) | options (queued; transparent2 and bad data REFUSED) |
| Calls above the subscription, too long for the receiver | §4.2 p.11-12 | S-enc | book `type=`, `maxlen=` | not checked (no scenario yet) |
| One counter 1..31 per RIC; dummy 00000 | §4.3.1.3 p.18 | S-enc | numbering always on | NUM, TEXT-NUM0 |
| Repetition with the same number within an operator interval | §4.3.1.3.1 p.18 | S-enc | `retransmit=`, `retransmit_window=`, spread evenly (our choice C15) | NUM (same number), DONE (count); options, mixed_load; the spacing not checked |
| Repetition per subscriber (registration) | §4.3.1.3.1 p.18 | NS | per page only | - |
| Message storing and retrieval | §4.3.1.3.2 p.19-20 | N/A | PNC | - |
| Automatic retransmission of the last number at low traffic | §4.3.1.3.3 p.20 | S-enc | book `lastnum=1`, filler in spare room (our choice C14) | LASTNUM-AUTO, NUM, MEMBER-EXCL; lastnum_filler (call members, a FIFO lastnum, one to a receiver never paged: dropped with a reason), mixed_load; the TTL drop is not reached by a scenario yet |
| Priority levels 1/2/3, queue order | §4.3.2 p.21-22 | S-enc | `priority=`, book | PRIO (the room to the higher priority first: a message left out would not fit without the lower ones), PACK, DUE; plain_pages (1/2/3 in one batch), mixed_load, due_aging |
| Level 1 within 1 min | §4.3.2.1 p.21 | NS | best effort | DONE bound only |
| Level 1 becomes 2 for a visitor | §4.3.2.1 p.21 | S-enc | `opid=` page | VISITOR-PRIO; options, hour_wrap |
| No priority 1 with deferred delivery | §4.3.2.1 p.22, §4.3.6.2 p.32 | S-enc | `priority=1 at=` refused; a book priority 1 becomes 2 | DEFERRED-PRIO, REFUSED; options |
| Group calls with individual RICs; processed even if some AdCs are not valid | §4.3.3.2.2 p.25 | S-enc | unreachable members left out | DONE (every member gets a pointer or a logged reason) |
| Group calls with a common RIC | §4.3.3.2.1 p.24 | NS | only the CTA procedure | - |
| Urgent message indication | §4.3.6.1 p.31 | S-enc, S-dec | `urgent=` | plain_pages sends it; the bit not in the trace |
| Deferred delivery, not before the time | §4.3.6.2 p.32 | S-enc | `at=HH:MM[:SS]` (harness: `atb=`) | KEYS; options, group_overlap |
| Closed user group, charging, barring, standard texts, bureau, security | §4.3.x, §4.4 | N/A | | - |
| Character sets B.3 and B.13 (Cyrillic) | Annex B p.47, p.62 | S-enc, S-dec | B.13 only as type alpha2 (ed.2, with `--network-version`, to `edition=2`); other optional sets NS | edition2 sends B.13 |

## ETS 300 133-5 (receiver tests): batch layouts the encoder can make

| Layout | Clause, page | Status | Checked |
|---|---|---|---|
| Message first in the partition | §7.1.1 Fig.3 p.17 | S-enc | every page scenario |
| Message last, behind 3 PADs and FILL | §7.1.2 Fig.4 p.17 | NS (one PAD, only with I = 0) | PAD |
| Continued in the next batch | §7.1.3 Fig.5 p.18 | S-enc | REST; runon |
| Message in the last available batch (+15) | §7.1.4 Fig.6 p.18 | S-enc for group texts only (individual pages always in the IA batch, C4) | TEXT-15-MEMBER; group_fig16 (text at +15) |
| Two messages for one IA | §7.1.6 Fig.8 p.19 | S-enc | IA-PER-MSG, IA-DESC; plain_pages (three to 0x10000A in one batch) |
| Continued in the next subsequence | §7.1.7 Fig.9 p.19 | S-enc | REST; runon |
| Repeated call indication | §7.7 p.23 | S-enc | NUM; options |
| Group call, IA + pointer in one batch, text later | §7.8 Fig.16 p.23 | S-enc (`--group-fig16`, one PAD not 4) | PTR-AFTER-IA (0 allowed with fig16); group_fig16 |
| Tenure tests (+16 must not be received) | §7.1.5 Fig.7 p.19, §7.9 Fig.17 p.24 | N/A (negative receiver tests) | the +15 rules make sure the encoder never makes them; seed_text16 shows the checker catching +16 |

## Results on the real scheduler (2026-11-28, e1b1fa2 + the harness)

- 17 scenarios (14 hand scenarios and the 3 seed scenarios), each run twice with identical traces;
  every rule a scenario names in its `# Rules:` line must have examined something (else the run
  fails: the scenario does not do what it says). All pass every rule. The one difference found
  (group_spread_channels: a call over two channels counts the +15 per channel, the literal -4 §10.8.2
  p.35 sentence from the whole group's first member) was decided by the user (2026-11-28): per
  channel, as -5 §7.8 p.23 words it ("before the next addressing opportunity on that channel");
  TEXT-15-FIRST now counts per channel.
- Seeded bugs (builds of their own): text at +16 caught by TEXT-15-FIRST/-MEMBER (seed_text16), a new
  page ahead of a waiting group entry by ENTRY-FIRST (seed_page_first), the old channel-wide run-on ban
  by RUNON-ALLOWED (seed_channel_ban).
- Every rule is also shown to fire: `mutate_check.py` changes a real trace (or its scenario) to break
  one rule at a time (30 mutations: capacity, slot length, batch type, IA order, message order, rest,
  run-on last, IA per message, orphan IA, pointer after IA, text after pointer, +15, number 0, one CTA,
  CTAP reuse and reallocation, numbers of pages and submessages, link counter, submessage spacing,
  HNL, FSN, PAD, FIFO keys, lastnum interval, member exclusion, priority, visitor priority, refusals,
  completion); each is caught.
- The time conversion is checked both ways over two hours (`test_ermes_sched --selftest`).

Limits of these results:
- The checker was written after reading `scheduler.c` (the brief forbade deriving it from the code,
  but the author had read it). RUNON-ALLOWED reproduces the documented worst-case room rule of
  docs/ERMES.md, so it can't catch an error in that rule itself; the independent reference model
  (section C, step 2) is meant for that.
- MEMBER-ONE-CALL was narrowed after its first run: a member dropped from a waiting call before its
  initial address is not "in" that call (group_busy).
- RUNON-ALLOWED looks at the head of the line only (our choice C5); PRIO, PACK, DUE and NO-STARVE at
  every message left out (since the packing, 2026-11-28).

## Fuzzing (2026-11-28, src/test/ermes_sched/FUZZ.md)

1000 random scenarios (seeds 1-1000: 660 h of air time, 1-3 channels, up to 80 min each), 197 s with
8 workers niced (5 scenarios/s; harness 0.9 s, checker 0.08 s of CPU per scenario): no crash, no
hang, no non-determinism. Violations, shrunk and classified (not fixed, for the user):

| Class | What | Rule, scenarios of 1000 | Kind |
|---|---|---|---|
| A | A FIFO `lastnum` to a receiver never sent a number is dropped with `break`: the rest of that priority's pages miss the batch (a page waits a subsequence; a lower priority goes ahead) | RUNON-ALLOWED (shrunk seeds 1, 3, 7), PRIO (143, 169); RUNON-ALLOWED 614 scenarios in all, A or E | code bug |
| B | Several channels, a member with no FSN in the book: its page goes on another channel in the same time slot as its group text (the channel built first ends the member's exclusion) - the receiver can't hear both | MEMBER-EXCL, 280 | code bug |
| C | Two `last=1` pages in one batch: only one can be last | KEYS, 88 | code bug or rule question |
| D | `long_due` ignores a long message's `cycle=`/`ssn=` keys: it thinks the next chance is 12 s away when it is a cycle period later | SUB-SPACING (seed 107: 480 s, limit 300 s) | code bug |
| E | The room kept for a call's entries in the next batch is also kept in the batch where its text goes out (or its rest ends): a non-member message that could run on waits one batch | RUNON-ALLOWED (seeds 10, 11, 12) | code (conservative) or rule question |
| F | A due submessage still comes after the group entries and a group text that runs on and fills the batch: the spacing limit can be exceeded (132 s, limit 120 s) | SUB-SPACING (seeds 154, 338) | rule question |
| G | A receiver with no FSN in a several-channel network gets its pages on any channel with room, in number order across channels it can't follow | (seen in shrinking, no rule) | rule question |

**Fixed (user decisions, 2026-11-28):** A (the lastnum to a receiver without a number skips only
itself), B and G (with several channels a receiver needs `fsn=`: pages, lastnums and group
memberships without it are refused or left out, -4 §9.2 p.29-30), C (not a bug: `last=1` is a
batch-wide key, several share the end of a batch ascending; KEYS fixed in the checker), D
(`long_due` takes the message's `cycle=`/`ssn=` into account), E (no room kept for a call in the
batch where its text goes out), F (earliest deadline first between a due submessage and group
entries with slack). Also found and fixed on the way: a call's text was taken as still running
while another message's rest ran on behind it (since E), keeping its members excluded longer.
The checker learned retransmissions, long messages, last=1 pages and never-sent pages as heads of
the line. After the fixes, 300 scenarios (193 h of air time, 57 s): one violation left:

F' and H were then fixed as well (user, 2026-11-28): a submessage is due one chance early, its
last chance is kept free (a rest that would run on into it is limited, a group text that would run
on into it waits a batch while it has slack); a call claims its CTAP only with a member free and
awake, and the room kept for a call is only for its entries due in the next batch. Scenarios
long_spacing_hol, long_spacing_text, group_asleep. 300 scenarios after that: 3 RUNON-ALLOWED left
(seeds 131, 223, 254: a waiting long message among many group calls with --group-fig16, not yet
shrunk to a cause); member drops rose (5643 calls with a drop, was 3724: a call now starts with one
member awake and a sleeping member is dropped when it wakes too late), group waits fell (p90 85
time slots, was 212). The two findings as they were:

| Class | What | Kind |
|---|---|---|
| F' | A submessage nearing its limit sits behind the head of the line (a page waiting for run-on room) in its earlier chances, and its last chance is taken by a group text's rest (§10.5: a rest comes first): 132 s against 120 s (seeds 154, 51, 228). EDF can't move a rest; making a submessage due one chance earlier when a rest may block it would. | rule question |
| H | A call claimed while its members are busy or not listening (HNL 3: up to 8 min) holds its CTAP and the room kept for its entries on the channel for minutes; a long page that needs run-on room waits all that time at the head of the line (seen while shrinking). | rule question |

Statistics: refusals all from the generator's own choices (maxlen/type profile, cycle= outside
the HNL, priority=1 with at=, groups spread over more than 14 batch types); member drops ("bad
luck") 2 % of members in 2-member calls, 7 % in 11-20-member calls (heavy overlapping group
traffic); waits from eligible to the first transmission median 10-12 time slots, p99 about 1400-1700
(3-3.5 min), max about 5500 (receivers with HNL 5 and overload bursts); DONE bound hits 33 098 in 931
scenarios (the bound is a note under overload, not a fault).

## Gaps of the verifier (not checked yet)

- The bit fields of headers and AIFs are not in the trace (test_ermes_code checks them).
- Retransmission spacing, book `type=`/`maxlen=` refusals.
- The run-time paths no scenario reaches yet: a lastnum cancelled while pending and the TTL drop
  (a full batch is needed). (`--long-exclusive`: rule LONG-EXCL, long_exclusive.scn and the fuzz
  since the review of 2026-11-28.)
- The DONE bound (80 x active-cycle period + 64 time slots) is loose: a page delayed less than that
  for no reason passes; RUNON-ALLOWED covers the head-of-line page only.
- A group entry left out of a batch by `group_drop_unfit()` (0f2bd64) is not in the trace: an entry
  left out though it would have fitted is invisible to ENTRY-FIRST. Checked once by hand (review of
  2026-11-28: the builder took every entry left in the list in fuzz seeds 1-600 and 1000-1200,
  except where a rest filled the batch). A trace event for it and a rule would close this.
- Head of the line: a page that neither fits nor may run on (e.g. a submessage behind a message to a
  higher address) held back the smaller pages behind it in that batch (fuzz seed 1070, time slot
  2764: 44 codewords waiting, a 3-codeword page behind it, 26 free). Decided (user, 2026-11-28):
  such a message steps aside, due messages first, aging (docs/ERMES.md "Filling a batch"); rules
  PACK, DUE, NO-STARVE, PRIO restated; head_of_line.scn, due_aging.scn.
- To do (not fixed): a `--retransmit` default refuses every long message ("A long message is not
  retransmitted"), also the ones to long=1 receivers that `--submessage` would split.
- To do: `group_drop_unfit()` leaves no trace event (above): ENTRY-FIRST can't see an entry left
  out that would have fitted.
- To do: `group_rest_room()` keeps room in the next batch for group entries and submessages at their
  last chance, not for a message at its delivery deadline or aged there: a rest may push it a
  batch (then traced as due-pushed, an overload).

## Open (2026-11-29, at 7cba154)

Closed: the 3 RUNON-ALLOWED violations of seeds 131, 223 and 254 (a waiting long message among many
group calls with `--group-fig16`). They are gone since 0f2bd64 (`group_drop_unfit()`) and the
checker corrections a27e8e0 / 9501326. Rerun on 7cba154: no violations. Fuzz seeds 1-600 and
1000-1200: no violations (FUZZ.md).

Code and tests:
- The to-dos of "Gaps of the verifier" above: `--retransmit` refusing long messages,
  `group_drop_unfit()` without a trace event, no room kept for a message at its delivery deadline.
- The 28 offline group checks (`grp/check.sh`) live only in `~/.cache/sdrangel-rp-ermes/grp/`, not in
  the repo. Two of their expectations (i2, e1) were adjusted to the "no room held ahead" rule
  (41d8ab8). To move into `src/test/ermes_sched/`.
- Decoder: an orphan edition 1 AIT 001 part can give false gaps. Closing it needs a heuristic, which
  the strict standard does not give.
- Book changes through the FIFO are not checked again against the messages already queued.
- `fuzz.py --shrink-file` leaves the last tested candidate behind, not the smallest failing one.
- "Too long" is told to the calling party only in the log, until an API exists for all components.
- Member drops rose with "start as soon as one member is awake" (5643 calls with a drop against 3724
  before, 300 seeds). Accepted as the best-effort price (user), to watch in the NEC tests.

On air and hardware:
- B210: check the real-time priority (517f5f5, the UHD status lock, libwave) and an ERMES run with
  the NTP helper on. Needs the user in the group `usrp` (README, "Real-time priority").
- NTP: the clean timing series is done (2026-11-29: no effect, SDR-CLOCK-CALIBRATION.md section B).
  The probe for an unsynchronised kernel without the timesyncd mark is untested.
  glibc older than 2.34 has no `closefrom()`.
- rpitx on the Pi: `--sdr-tx-rpitx` alone (TX only) and the rpitx-only build are not tried with
  librpitx. `--with-rpitx` builds without rpitx and says nothing when librpitx is missing.
- Remaining NEC PA3E6-1A tests (`~/projects/ermes/docs/TEST_BACKLOG.md`, Open): G1-G4, N1-N3, T1,
  X1-X4, O1-O2, C1-C2, R1-R2, D1, and F1 again (`last=1` behind a higher alpha page).
- B210 with an external 10 MHz reference that is known to be good.

Carried over:
- The review of decisions C1-C19 (ERMES-FACTS is in `~/projects/ermes/docs`, outside the repo).
- One FFT for all, section E edge cases (SDR-CLOCK-CALIBRATION.md), an API for all components.
- RTL: the post to the osmocom-sdr list (held for moderation) and the rtl-sdr-blog GitHub issue
  (`~/projects/rtl-sdr-notes/`). The V4 below 28.8 MHz is out of scope.
- The 5 G5 test addresses in the real book: remove only with the user's OK.
