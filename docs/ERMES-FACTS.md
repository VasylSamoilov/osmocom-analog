# ERMES scheduler: known facts

What we know about message order, batch composition, group calls, long messages, numbers, battery
saving and several channels, from the standard, from the NEC pager, from PDW and from our own
decisions (collected 2026-11-28 at e1b1fa2 for the scheduler verification, section C of
SDR-CLOCK-CALIBRATION.md). STANDARD and OBSERVED facts are rules of the checker
(`src/test/ermes_sched/check_trace.py`); OUR CHOICE entries are listed at the end for the user.
Coverage and results: `ERMES-COVERAGE.md`.

Facts and checker rules: F1 CAPACITY; F2 SLOT-LEN; F5 IA-DESC; F6 IA-TYPE; F7 CAPACITY (partition
sum), REST; F9 PAD; F12 MSG-ASC; F13, F17 IA-PER-MSG; F14, F15 REST, RUNON-LAST; F19 PTR-AFTER-IA,
TEXT-AFTER-PTR, TEXT-NUM0; F20 SAME-CTA; F22 TEXT-15-FIRST; F23 CTAP-REUSE, CTAP-REALLOC; F24
PTR-AFTER-IA; F25 TEXT-15-MEMBER; F28, F29 SUB; F31 SUB-SPACING; F34-F36 NUM; F38 (not a rule: the
code differs, for the user); F39 HNL; F41 FSN; F42 CH-BATCH; F43 not checked (ETI not in the trace).
Our choices C1 MSG-ASC exemptions, C9 TEXT-15-MEMBER per channel, C10 ENTRY-FIRST and RUNON-ALLOWED,
C11 MEMBER-EXCL and MEMBER-ONE-CALL, C14 LASTNUM-AUTO.

Source classes:
- **STANDARD**: the clause and PDF page, wording read from the page image (`~/projects/ermes/docs/ermes-index/pages/<doc>-page-NNN.png`).
- **OBSERVED-NEC**: seen on the NEC PA3E6-1A (label C63900, batch A, FSN 8, ch 9), with the date.
- **OBSERVED-PDW**: how PDW's decoder `~/projects/ermes/PDW/ermes.cpp` behaves.
- **OUR CHOICE**: a decision of ours, with the commit that holds the current rule. These are listed in the last section.

"Check" gives a test you can run on a per-batch trace. A trace is one record per batch: channel, cycle/ssn/slot, batch letter, I, J, K, the PAD flag, the IA list, and the message list.
- An IA on the air is 18 bits with no owner, so the trace must record each IA with its owner: local address, opid, and kind (page, stage 1, lastnum filler, PAD), in air order.
- Each message is recorded in air order with its address, opid, number, kind (page, pointer, CTA text, submessage + AIT, lastnum, carried rest), codewords and run-on flag.

Doc keys: -2 = ETS 300 133-2 (services), -4 = ETS 300 133-4 (air interface), -5 = ETS 300 133-5 (receiver conformance). All three are the November 1997 edition.

---

## 1. Batch structure and composition

**F1 (STANDARD).** A batch is laid out as PR, SYN, SI, SI, SSI, I x IA, J x APT, K x CODEBLOCK. The limits are 0 <= I <= 139 and J = 9 - MOD(4+I, 9). K <= (149 - I - J)/9 in the first 15 batches of a subsequence and K <= (185 - I - J)/9 in the last one. Typical values: I=0 gives J=5, K=16; I=4 gives J=1, K=16; I=5 gives J=9, K=15. In the last batch, I=0 gives J=5, K=20. Source: -4 §4.4 Fig.4 and Table 1 notes 1-2, p.13.
- Check: J == 9-((4+I)%9). The batch has 5+I+J+9K codewords, which is 154 in slots 0..14 and 190 in slot 15. K is the maximum allowed. Count the PAD in I.

**F2 (STANDARD).** The first fifteen batches of every subsequence are 154 codewords long and "the final batch in every subsequence shall have length 190 codewords". The long one is the last **time slot**, not batch type P. Source: -4 §4.1 p.10; Table 1 note 2 p.13 ("last batch of a subsequence").
- OBSERVED-NEC 2026-11-26: on ch 9, P is slot 3 and A is slot 4. The pager received every page, which confirms the long batch is the last time slot. (SPEC_MAP.md said "batch P = 190 codewords"; corrected 2026-11-28.)
- OBSERVED-PDW: PDW keys the long batch to batch number 15 (`batch == 15` sets `batch_len = 21`, ermes.cpp:456-458). It does not key it to the slot.
- Check: length 190 if and only if slot == 15, whatever the letter.

**F3 (STANDARD).** A subsequence is 12 s and 2500 codewords. -4 §4.5 p.14.
- Check: 15*154 + 190 = 2500.

**F4 (STANDARD).** The address partition holds at most 140 codewords. Its minimum content is no addresses and five APTs, and it always ends with an APT. -4 §5.4 p.18.
- Check: I+J <= 140 and J >= 1.

**F5 (STANDARD).** "The highest initial address is sent first and others sent in descending order." -4 §5.4 p.18. An IA is sent once for each message, so equal IAs are legal: -4 §10.2 p.31, and §4.1 p.10 says "An initial address may be transmitted more than once in the same batch".
- Check: the IAs (PAD included) are **non-increasing** in air order. Do not require strictly descending.

**F6 (STANDARD).** A receiver is initially addressed only in its own batch type. The type is the 4 LSBs of its RIC (local address). -4 §4.1 p.10, §5.4 p.18, §10.2 p.31.
- Check: every IA except the PAD satisfies (its owner's local address & 0xF) == the batch letter of the batch it is in, and the IA equals the owner's local address >> 4.

**F7 (STANDARD).** Unused codewords in the message partition are message delimiters (MD). Every message is preceded and terminated by an MD, and a single MD separates two messages. -4 §5.5.5-5.5.7 p.23.
- Check: the partition starts with an MD, unless it starts with a carried rest (F14). There is exactly one MD between two messages, and everything after the last one is MD.

**F8 (STANDARD).** Each message has a 36-bit header: local address 22, number 5, EB 1, AII 1, VIF 7. -4 §5.5.1 Fig.10 p.18, Table 8 p.19.

**F9 (OBSERVED-NEC, 2026-11-27; see also OUR CHOICE C3).** A batch whose address partition holds no IA is skipped by the receiver.
- Without a PAD, the NEC lost group texts and continued messages in batches with I = 0.
- PDW skips the message partition of a batch with no IA (`!nadd` sets `done = 1`, ermes.cpp:548-555).
- The PAD itself comes from the receiver test transmissions, not from a network rule. -5 §7.1.2 Fig.4 p.17 defines it: "PAD: an Initial Address, higher than the receiver under test, used to occupy start of address partition". -5 §7.8 Fig.16 p.23 and §7.9 Fig.17 p.24 use "3*PAD IA APT" and "4*PAD APT".
- Check: any batch with message codewords (a new message or a carried rest) and no real IA has exactly one PAD, the IA 0x3FFFF (eighteen ones).

**F10 (OBSERVED-PDW).** PDW decodes messages only in batches with 1 to 4 IAs. With 5 or more it misreads the address partition as codeblocks. It never decodes the tail of a 190-codeword batch, and a tone-only message ends decoding of the batch. Source: `~/projects/ermes/docs/pdw-ermes-analysis.md` §4-5, ermes.cpp:548-555, 616.
- Use this only as a limit of PDW, not as a rule for the trace.

## 2. Order of messages in a batch

**F11 (STANDARD).** -4 §5.5 p.18 sets **no** order for the messages in the message partition.

**F12 (OBSERVED-NEC, 2026-11-27 18:00-18:40).** The NEC stops searching at the first message to a higher local address than its own.
- Its message behind messages to higher addresses was lost (3 to 35 IAs, tone or alpha).
- Behind messages to lower addresses it arrived, also as message 18 of 35.
- Source: SPEC_MAP.md, TEST_BACKLOG "Done", commit a5baa58.
- The ascending order in the code is our rule (C1).

**F13 (OBSERVED-NEC, 2026-11-27).** Four messages to the NEC in one batch arrived, twice. -4 §10.2 p.31 allows more than one message to one receiver in a batch, with the IA sent once for each.
- Check: the number of IAs equal to X's IA is at least the number of messages to X that start in this batch with their own IA.

**F14 (STANDARD).** A message may continue into further batches. There is no MD between the parts, and the rest goes "immediately after the address partition" of the next batch. "A message may span several batches." -4 §10.5 p.34.
- Check: a batch with a carried rest has the rest's codewords as the first codewords of its message partition, with no leading MD.

**F15 (STANDARD).** A message may continue into the next subsequence by the same procedure. Continuation "to another subsequence separated by a period of time equal to one or more subsequences" **shall** use the long-message procedure. -4 §10.6 p.34. -5 §7.1.7 Fig.9 p.19 tests the continuation from the last batch of one subsequence into the first batch of the next.
- Check: a run-on rest always continues in the next time slot on the same channel, and never skips a batch.

**F16 (STANDARD).** A receiver may switch off when it sees an IA lower than its own in its batch type. -4 §11.1 p.35.
- This is why the IA order matters (F5).

## 3. Placement and timing of a message relative to its IA

**F17 (STANDARD).** After its IA, a receiver searches the current and subsequent batches. The message may be in the same batch, a later batch of the same subsequence, or the next subsequence. -4 §4.1 p.10, §10.2 p.31.
- Search ends 12 s after the start of the batch with the IA, or when the paging area code changes. -4 §10.8.1 p.34.
- In batches: -5 §7.1.4 Fig.6 p.18 has the message 15 batches after the IA batch ("any batch before the next addressing opportunity"), and it must be received. -5 §7.1.5 Fig.7 p.19 delays it by 16 batches, and it must NOT be received.
- So a message must begin at batch offset +0..+15 from its IA's batch. For a group member it is +1..+15 (F25).
- Check: for each message, (batch index of its start) - (batch index of its IA) is in 0..15, counted across subsequences, cycles and the hour.

**F18.** Moved to C4. The code starts an individual message only in its IA's batch, which is narrower than F17.

## 4. Group calls

**F19 (STANDARD).** A group call has three stages. -4 §10.3 p.32.
1. Each member's IA in its own batch. The member then searches "in subsequent batches", not in the current one.
2. An individual message to each member's local address with its own message number, AII=1, AIT=111, AIN=CTAP. It is "of two codewords length".
3. The text sent once to the CTA (eighteen ones plus the 4 AIN bits) with dummy message number 00000. "Receivers shall allocate to this message the appropriate message number transferred in the second stage."

Fig.20 p.32 shows the headers. Fig.21 p.33 is an example on a channel with other traffic: stage 1 in A and B, stage 2 in F and I, stage 3 in K. The CTA values are in -4 Table 16 p.22, and the pointer's AIF has zero length.
- Check: a pointer is a header with AII=1, AIT=111, the member's next number, and no data. The CTA text has address 0x3FFFF0|CTAP and number 0.

**F20 (STANDARD).** "The common temporary address shall be used ... only for a single group call. All receivers of a group shall receive the same CTA." -4 §10.3 p.32.
- Check: one CTAP per call on every channel the call uses. Two calls never have overlapping CTAP lifetimes (F23).

**F21 (STANDARD).** The text is sent once; the clause says "only once". -4 §10.3 p.32.
- Sending it once per channel that carries members is our reading for several channels (C9).

**F22 (STANDARD).** "Group messages should commence within 12 seconds from the start of the batch containing the initial address to the first member of the group." -4 §10.8.2 p.35.
- In batches, -5 §7.8 Fig.16 p.23 has the group message 15 batches after the IA+pointer batch, and it must be received. -5 §7.9 Fig.17 p.24 has it 16 batches after, and it must NOT be received.
- Check: (batch of the CTA text's start) - (batch of the channel's first member IA) is in 1..15. The code measures this per channel (C9).

**F23 (STANDARD).** On reuse of a CTAP, -4 §10.8.2 p.35 and Fig.22 p.35 say: "Further group messages re-using the same CTAP should not be started within 12 seconds of the transmission of the beginning of the batch containing the initial address of the last member of the previous group using the CTAP. The group address can be reallocated after transmission of the group message has commenced but ... the group message with duplicate group address does not commence until all previous timers have expired."
- Fig.22 marks "CTAP may be reused from here" at first IA + 12 s.
- So the standard allows pointers of a new call earlier. Only the new **text** must wait until last IA + 12 s.
- The code holds the CTAP until +16 after the last IA (C8).
- Standard-level check: a CTA text for CTAP c begins at least 16 batches after the last member IA of the previous call on c.

**F24 (STANDARD).** A pointer is a message to a member. It must begin within the member's 12 s search (F17), and the member searches only in **subsequent** batches (§10.3).
- Check: pointer batch - member IA batch is in 1..15. It is 0 only with `--group-fig16`, where the IA and the pointer share a batch as in -5 Fig.16.

**F25 (STANDARD).** Each member searches for its own CTA text from its own IA. The text must be at +1..+15 from every member's IA on that channel. The first member's limit binds (F22).
- Check: for each member m, text batch - IA(m) batch is in 1..15.

**F26 (OBSERVED-NEC, 2026-11-27).** These layouts were received:
- one stage per batch (2fb7ef8);
- the IA and pointer together (Fig.16 layout, `--group-fig16`, 054d67f);
- group texts of 40, 70 and 152 characters with one or two members, after the PAD fix (2289309, ba98a15).

These are not yet tried on the NEC (TEST_BACKLOG):
- G5: other messages in its stage batches;
- G6: two calls at once or back to back;
- G1: a text that runs on.

**F27 (OBSERVED-PDW).** Before the PAD, PDW showed no group message. With the PAD it shows the pointers and the full texts. PDW has no CTA or EOM handling of its own (SPEC_MAP 2026-11-27).

## 5. Long messages (submessages)

**F28 (STANDARD).** A long message is split into submessages. They are "sent in order", "all shall have the same message number", and each is "initially and locally addressed", like a message. -4 §10.4 p.33.
- The first submessage has AII=1, AIT=000 (or 110 with an additional character set). The others have AIT=001 (or 101).
- The alert type is the same for all submessages, and AIN gives urgent/alert (Table 11 p.20).
- Check: every submessage has its own IA in a batch of the receiver's type and the same number n. The first is AIT 000/110 and the rest 001/101, with the same AIN.

**F29 (STANDARD).** The AIF is 2 bits of paging category and a 16-bit link counter. With an additional character set it adds 5 bits of set and 2 reserved bits. The link counter is "the number of bits of the message that remain to be transmitted", and the current submessage is included: -4 p.34 example, 10000 / 8000 / 3000. Source: -4 §5.5.1.2.1 p.20, §10.4 p.33-34.
- Check: the first link counter equals the total bits. Each next one equals the previous minus the bits sent in the previous submessage. The last equals that submessage's bits.

**F30 (STANDARD).** Each submessage is terminated as a message and followed by an MD. Alphanumeric ones end in EOM plus fill. Numeric first and intermediate submessages carry **no** filler; only the last one is filled. -4 §10.4 p.33, §5.5.4 p.23.

**F31 (STANDARD).** "The maximum time between the transmission of submessages shall not exceed the time between the start of an active cycle and the start of the next active cycle, defined by HNL or ENL, plus one minute." -4 §10.4 p.34, and the same in -5 §6.5.1 p.16.
- Check: the gap between consecutive submessages is at most (active-cycle period of that receiver) + 60 s.
- The code only logs an error if this is exceeded; it does not enforce it (see the list for the user).

**F32 (STANDARD).** §10.4 sets order, one number, and each submessage addressed as a message. It says nothing for or against other messages to the same receiver between submessages. -4 §10.4 p.33.
- With messages in between, the numbers on the air are n, n+1, n (C12).
- NEC behaviour is unknown (TEST_BACKLOG L1, L2). ERMES.md "Long messages" says edition 1 (1992, p.18) has only AIT 001; the -4 ed.1 page was not opened (2026-11-28).

**F33 (STANDARD).** -4 §10.1 p.31 puts no restriction on combining procedures, "for example, sending a long message as a group call". The code refuses long messages in group calls (C13).

## 6. Message numbers and lastnum

**F34 (STANDARD).** One counter per RIC. Numbers 1..31 are allocated "sequentially in increasing order" (modulo 32; 0 is not used). Dummy 00000 is used when no number is provided and for group texts. Source: -2 §4.3.1.3 p.18; -4 Table 8 p.19 (initial value 00001, group 00000). -4 §10.2 p.31: "incremented by one from the previously transmitted message number".
- OBSERVED-NEC 2026-11-27: 31 wraps to 1 with no "missing".
- Check: per receiver, the number of each **new** message in air order is the previous number + 1 (31 wraps to 1). Exempt from this:
  - retransmissions, which keep their number (F36);
  - submessages after the first, which keep n;
  - lastnum, which repeats the latest number;
  - CTA texts, which use 0.

  A group pointer takes the next number.

**F35 (STANDARD).** Lastnum is AII=1, AIT=100, AIN=0001, with a zero-length AIF. The header carries the most recent message number. -4 Table 15 p.22.
- The automatic service "is assumed to take place during low traffic time", is optional, is on a registration basis, and "can only be activated when the message number is provided". -2 §4.3.1.3.3 p.20.
- OBSERVED-NEC 2026-11-27: book set 3 to 5 and lastnum 5 gave "missing 04-05".
- Check: a lastnum carries the receiver's latest number sent before it, and none goes to a receiver that has never been sent a number. It is not sent to a CTA.

**F36 (STANDARD).** Repetitions keep the original number. They are sent within an operator interval from the first transmission, 5 min by default, and the count is the operator's. -2 §4.3.1.3.1 p.18.
- OBSERVED-NEC 2026-11-27: a repeat with the same number gave one stored message and two alerts.
- Check: every transmission of a retransmitted page has the same number. Repeat k (of n) goes out no earlier than first + k*window/n (C15), in the receiver's first eligible batch after that.
  - It can land a little past the window. That is the code's behaviour, not a standard limit the code enforces.

## 7. Priorities, deferred delivery

**F37 (STANDARD).** Priority level 1 goes before lower priorities and level 2 before level 3. Level 2 is the default. Priority is queue order only; nothing about it is sent on the air. -2 §4.3.2 p.21, §4.3.2.1 p.21, §4.3.2.2 p.22.
- Level 1 routed to a visited network becomes level 2. -2 p.21; p.18 says level 1 cannot be used outside the home network.
- OBSERVED-NEC 2026-11-27 12:14: pages queued low, normal, high went out high, normal, low in one batch A and were numbered in that order.

**F38 (STANDARD).** "When deferred delivery is activated, priority 1 service cannot be activated." Sources: -2 §4.3.6.2 p.32 and §4.3.2.1 p.22. Delivery should be "as close as possible to the specified date and time, but not before".
- **Code differs:** `at=` together with `priority=1` is accepted. Nothing in `queue.c` refuses it or lowers it.

## 8. Battery saving (cycles)

**F39 (STANDARD).** An active cycle is one where the LSBs of the cycle number equal the LSBs of the receiver's **initial address**. HNL is the number of bits at home and ENL outside; each is 0..5. -4 §11.4 Table 19 p.36.
- Table 19: 0 = all cycles, 1 = every 2nd, 2 = every 4th, 3 = every 8th, 4 = every 16th, 5 = every 32nd.
- For HNL 5, addresses ending 00000..11011 are active twice in 60 cycles and 11100..11111 once.
- Defaults: HNL 000, ENL 010.
- The rule covers where **initial addresses** may be sent: "the cycle may carry initial addresses for the receiver".
- The code uses (local_address >> 4) & mask, which is the IA LSBs (book.c:190-201).
- Check (needs the IA owner from the trace): every IA of receiver X (stage 1 and lastnum fillers included) is in a cycle where (cycle & (2^L - 1)) == (IA & (2^L - 1)), with L = HNL for home and ENL for visitors.
- Pointers, CTA texts and run-on rests may fall in an inactive cycle, because the receiver is searching. Do not flag those.

**F40 (STANDARD).** The subsequence mask SM is 5 bits; its MSB is SSN 4 and its LSB is SSN 0. The default is 11111. -4 §11.3 p.35.
- SM is not in the book: the code assumes all subsequences are active.

## 9. Multi-channel

**F41 (STANDARD).** Each FSN 0..15 lies in five FSIs. Each FSI is a subset of FSNs (Fig.18). A single-channel network sends FSI 30, and a two-channel network sends 28 and 29. -4 §9.2 p.29-30, Fig.18 p.30.
- Example on p.30: FSI 27 carries FSN 12..15, and FSN 12 looks on FSI 12, 22, 27, 29 or 30.
- OBSERVED-NEC 2026-11-27 15:18: FSI 29 lock, 28 none, 27 none, 21 none, 9 none, 8 lock. So FSN 8, and the pager checks the FSI.
- Check: every IA on channel c belongs to a receiver whose FSN is in FSI(c), or whose FSN is unknown.

**F42 (STANDARD).** The batch sequence on each channel is shifted by one batch per channel. Fig.3 has channel 01 starting with A, 03 with P, 05 with O, ..., 09 with M, ..., 02 with B. -4 §4.1 p.10, Fig.3 p.11.
- On channel 9 the type-A receiver's batch is slot 4.
- OBSERVED-NEC 2026-11-26: received on ch 9 (169.625) at slot 4.
- Check: letter(slot, ch) = (slot - rank(ch)) mod 16, with rank from the order 01,03,...,15,16,14,...,02.

**F43 (STANDARD).** ETI = 1 means one or several IAs of external receivers are in this batch. ETI = 0 means none, and it is valid per batch. -4 §9.4 p.30, Table 3 p.15.
- Check: ETI == (some IA in the batch belongs to an EB=1 message).

**F44 (STANDARD).** BAI = 1: home receivers should not lock to this channel unless a message or part of a long message is pending. A locking receiver locks only if the BAI is 0 in all subsequences. -4 §9.3 p.30, §9.5.2 p.31.

**F45 (STANDARD).** Cycles must be within ±2 ms of UTC. The cycle number is the UTC minute, and SSN 0 comes first after the minute marker. -4 §4.1 p.10, §12.4 p.37.
- `--utc-relock` is off by default, so the grid drifts at the SDR clock rate (see section C of SDR-CLOCK-CALIBRATION).

## 10. SSI

**F46 (STANDARD).** The PNC-T "shall cycle on each channel all the 13 allowed SSIT values", the next one (mod 13) at each batch. -4 §5.3.2.1 p.16. The zone is sent in the SSI "at least once per hour to every pager". -4 §5.3.1.1 p.16.
- A PNC-T with IVR1 <= 01.01 does not send IVR1. -4 §4.6.2 p.14.
- The default `--ssi hold` sends only 0000 and 0001, alternating per subsequence. It matches the Swiss 1997 and Dutch 2014 captures (OUR CHOICE, fe19b69).
- OBSERVED-NEC, 2026-11-26 (SPEC_MAP "Confirmed on air"): with the 13-type `cycle` mode it took neither time value.
- OBSERVED-NEC, 2026-11-28: with `hold` it takes both time words after power-on, the second minutes later (1246095, b403f4e).
- docs/SSI_TIME_RULES.md F4 quotes -4 §5.3.2.1 p.17: "The pager shall be able to update the values when listening to the SSI field of its own batch regardless of its subsequence mask ENL and HNL." -4 p.17 was not opened (2026-11-28).

---

## Our choices (for the user)

Each entry gives the commit that holds the current rule; superseded commits are named.

**C1. Messages in ascending local address.** Commit a5baa58, refined in frame.c `goes_after`. The reason is F12. Exemptions, which a checker rule must allow:
- (a) a carried rest from the batch before comes first (§10.5);
- (b) a `last=1` page goes after everything, including CTA texts (a980663);
- (c) CTA texts (0x3FFFF0+CTAP) sort as the highest addresses, so they go last, by CTAP;
- (d) a new message that runs on must be the last one. It runs on only if no higher address is placed in the batch; otherwise it waits for the receiver's next batch;
- (e) several messages to one address keep the order of their numbers.

Check: excluding (a) and (b), the local addresses are non-decreasing.

**C2. After a `last=1` page, nothing more to that receiver in the batch.** Commit 23d3039. Its number would otherwise go on the air after a higher one.

**C3. A PAD (IA = eighteen ones) in every batch with message codewords and no real IA.** Commits 2289309 (group stages) and ba98a15 (all batches, rests too). It costs no room: I=0 and I=1 give the same I+J = 5.
- A real IA (a page or a lastnum filler) replaces the PAD, so there is never a PAD alongside a real IA. Commit 379c3f4.

**C4. An individual message always starts in its own IA's batch.** Since 7382151. A later-batch placement (`delay=`) was not built; it is open in section C, M7. The standard allows +0..+15 (F17).
- Check: every individual message (page, submessage, lastnum) that has its own IA starts in the batch carrying that IA.
- Count check: I = (messages with their own IA starting here) + (stage-1 IAs) + PAD.

**C5. Head-of-line packing.** The builder takes pages in priority order, then arrival order, and **stops at the first page that does not fit**. A later, smaller page does not jump ahead; it waits. Lastnum fillers are the only exception (C14).
- History: the run-on block dates from 899d3b3 and a5baa58 (`frame.c` builder loop: run on or `break`). 379c3f4 states it as a rule for group stages ("the builder stops at the first page that does not fit"). For the user: is "a later page would have fit but was not sent" expected (the checker accepts it: RUNON-ALLOWED and PRIO look only at the head of the line) or a bug?

**C6. Priority and numbering.** Commit 5492a52. A number is given when the page is sent, not when it is queued, so numbers rise on the air whatever the priorities. Within a priority the order is head of line (-3 §13.5.5.2, cited in code; page not opened).

**C7. Group stages one per batch** (2fb7ef8). The pointer goes in a batch after the IA, the next one if possible. The text goes in a batch after the channel's last pointer.
- With `--group-fig16` (054d67f) the IA and the pointer share a batch, and the text follows.
- The text is planned 2 batches after the last IA (1 with fig16).
- A group whose member batch types span more than 14 batches in a row is refused (`GROUP_SPAN_MAX`, queue.c).

**C8. The CTAP is held until +16 batches after the last member's IA**, with no early reallocation (cd5ebb1). The standard allows reallocation from first IA + 12 s, so this is stricter than F23.
- The 16 CTAPs are one network-wide table, so up to 16 calls can run at once; a 17th waits.
- The next free CTAP is taken round-robin (`ctap_next`).
- Superseded: b6a6931 (per channel, one call per channel).

**C9. Multi-channel group calls** (cd5ebb1).
- Each member is bound to the first channel carrying its FSN. An unknown FSN means any channel.
- The text is sent once on each channel that has members.
- The +15 window is counted from that channel's first IA.
- A member that no channel carries is dropped with a notice (-2 p.25: "processed even if some of the AdCs are not valid").

**C10. Group admission and the place of group entries in a batch.** The current rule is e1b1fa2; superseded are 379c3f4, cd5ebb1, a7d6f57 and 31c904f.
- A batch is filled in this order: the carried rest; the group entries, older call first; other pages by priority; lastnum fillers.
- No new message is placed ahead of a waiting group entry.
- A call starts when:
  - at least one member is free;
  - the window fits (each free member's stage-1 batch is in its active cycle);
  - the worst-case stages of all running calls on the channel fit one short batch (`group_admits`). A text that cannot fit whole in a batch is "alone on its channel".
- An IA that does not fit behind a running rest waits. The window starts at the first IA on the air.
- A new message to a non-member may run on only if its rest leaves the next batch room for the calls' worst-case entries (`rest_max`, a7d6f57). Otherwise it waits, for that batch only.
- A member with open entries never runs on.

**C11. Members, busy members and best effort** (cd5ebb1, e1b1fa2).
- From the call's start until the batch after its text has gone out on the member's channel, a member gets no other page and no automatic lastnum. The lastnum is dropped, not kept pending.
- A member busy at the start may still be served later: its entries go out when it is free, if the pointer and the text can still begin by +15. Busy means:
  - a rest to it is running on;
  - an earlier call's entries are open;
  - an earlier call is waiting for it;
  - with `--long-exclusive`, its long message is under way.
- Otherwise it is dropped with a "bad luck" log line.
- A receiver is in one call at a time.
- Superseded: 0330d73 and 2fb7ef8.

**C12. Other messages between the submessages of a long message**, with numbers n, n+1, n (cd5ebb1; the decoder side is 728c9c5).
- `--long-exclusive` restores the hold (superseded rule 4572d05).
- One submessage per batch of the receiver's type, so at most one per 12 s and only in active cycles.
- The split size is the operator's choice: `submessage=`, off by default (fa1e76f).
- Numeric parts are rounded down to a multiple of 9 digits.

**C13. Refused combinations.** Long messages are refused with `retransmit=` and in group calls (fa1e76f). `retransmit=` is refused for group calls (b6a6931). `cycle=`, `ssn=`, `last=` and `at=` are refused for group calls (a980663). A group has at most 32 members. `opid=` is refused in group calls.

**C14. Automatic lastnum as a batch filler.** The rule is ccd125a, extended by 379c3f4.
- "Low traffic" means spare room in a batch.
- A filler goes in only if its IA costs no codeblock, i.e. not when J=1 before it.
- Its header and MD must fit in the free codewords.
- Fillers are allowed in group-stage batches and in place of a PAD.
- None goes in a batch where a message runs on, or where a real page was left out.
- The longest-overdue receiver goes first.
- `--lastnum-interval` defaults to 3600 s and `--lastnum-ttl` to 600 s.
- A waiting page to the receiver cancels it; pages held by `at=`, `cycle=` or `ssn=` do not (23d3039).
- None goes to a CTA, or to a member during its call.
- TEST_BACKLOG N4 still says "Not in group call or PAD batches", which is stale against 379c3f4.

**C15. Retransmissions are spread evenly over `retransmit_window`.** Commit ba8e4f2: with 2 repeats in 300 s they go at +150 s and +300 s. `retransmit` is at most 15 and the window is 1..3600 s, default 300.

**C16. One queue, one UTC grid for all channels** (5e57cd8).
- A page goes on the first channel whose FSI carries the receiver's FSN.
- FSI defaults are 30 for one channel and 29/28 for two; more channels need `--fsi`.
- Channels with overlapping subsets are refused.

**C17. Default SSI schedule `hold`.** Commit fe19b69. The SSI sends 0000 for a whole subsequence, then 0001, by turns, as an I1 01.00 network. This is not the 13-value cycle of F46.

**C18. Message text limit 1023 bytes** (899d3b3; the -2 floor is 400 alphanumeric characters, §4.2.3 p.12). A long message is limited to 1023 bytes too, so the -2 system maximum of 9000 characters is not reached. Group calls take at most 32 members (b6a6931).

**C19. `submessage` spacing (F31) is checked after the fact and logged, not enforced.** Commit fa1e76f.

---

## Unverified citations

- The -3 citations in the repo (p.41, p.153, p.174-175, p.247) and TBR 7 p.27 were **not** opened (2026-11-28). Treat them as unverified.
- The repo's "-5 §7.8 Fig.4 p.17" was a mix-up, corrected 2026-11-28: Fig.4 is §7.1.2 (p.17), Fig.16 is §7.8 (p.23).
- SPEC_MAP.md's "batch P = 190 codewords" and TEST_BACKLOG N4's "not in group call or PAD batches" were corrected 2026-11-28.
