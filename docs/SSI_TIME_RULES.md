# ERMES: rules for date/time in the Supplementary System Information (SSI)

Question: what do the ERMES documents say about how or when a receiver reads its time and date
from the SSI, and what a network must send so that a receiver gets both SSIT 0000
(zone/hour/date) and SSIT 0001 (day/month/year)?

Background: the test pager is an NEC PA3E6-1A, built to the 1992 edition.

**Update 2026-11-28 (on air, the default hold schedule, real time):** after power-on it takes the
first SSI time word it sees, whichever type, and the other type minutes later (roughly 5 to 20
minutes, not measured); then it shows the full time and date. That is the TR 101 037 behaviour (F9): it searches until it has all the
data. The "one word only" below came from the short tests of 2026-11-26/27, which ended before the
second word was taken. Still open: how long until the second word, and whether it re-reads the
time once it has both.

As first observed (2026-11-26/27, short tests): with SSIT 0000 first it showed the hour and
Monday; with 0001 first the weekday and hour 0. With the 13-value cycle of edition 2 it takes
neither. It takes the minute from the cycle number.

Method: I searched the text layer of every document in `ermes-index` (SSI, SSIT, supplementary,
zone, hour, date, day of week, UTC, local time, summer, clock, time reference, time stamp, minute,
once per hour, battery saving, HNL/ENL). I checked every passage quoted below against the page
image (`pages/<key>-page-NNN.png`). Page numbers are PDF page numbers.

**Short answer: no document gives a rule for when or how a receiver reads the time or date from
the SSI.** None requires an order of 0000 and 0001. None ties the time to a particular cycle,
subsequence or batch, and none has a validity rule or a flag. No receiver conformance test (ETS
300 133-5, TBR 7) checks the date/time display. TR 101 037 (1997) says plainly that the SSI
schedule is "not well specified". Only two rules bear on it: the zone must reach every pager at
least once per hour, and in edition 2 the pager must be able to update the SSI values from its
own batch.

---

## Findings from the documents

### F1. The zone must be sent in the SSI "at least once per hour to every pager" (both editions)

- **ets300133-4-ed1, 6.3.1.1, PDF p.15** (1992, the pager's edition):
  > "The first digit (zone number) shall be coded with 3 binary bits and sent as supplementary
  > system information at least once per hour to every pager (see also Clause 12)."
- **ets300133-4, 5.3.1.1, PDF p.16** (1997): the same text, "(see also clause 11)".

Clause 12 (ed1) / 11 (ed2) is "Battery saving techniques". The zone is carried only in SSIT 0000
(next finding), so this is the only rate requirement on SSIT 0000 in the whole standard. It is a
rule about the zone. It says nothing about the hour or the date, and nothing at all about 0001.

What it means for the network (inference): "to every pager", together with the reference to
battery saving, means SSIT 0000 has to appear at least once per hour in a batch the pager
actually decodes: its own batch type (A-P), in a cycle its HNL/ENL makes active, in a subsequence
its SM makes active. A receiver built to this rule therefore needs to read SSI words for the zone
check at least hourly, which gives a reason to look for a re-read of the time every hour.

### F2. Layout of the SSI fields (both editions); the time is local time, the minute is not in the SSI

- **ets300133-4-ed1, 6.3.2 / 6.3.2.1, PDF p.15**:
  > "SSIT - supplementary system information type. 0000 zone/hour/date. 0001 day/month/year. All
  > other values of SSIT shall be reserved for future definition"
  > "Zone - zone number ... Hour - Local hour. Hours shall be numbered from zero (00000) to 23
  > (10111). Date - Local date. Day of the month shall be numbered from one (00001) to 31 (11111).
  > RSVD - Reserved for future definition"
- **ets300133-4-ed1, 6.3.2.2, PDF p.16**:
  > "Day - Local day of week. Days shall be numbered 1 to 7. Day 1 (001) shall be Monday.
  > Month - ... Month 1 (0001) shall be January. Year - Year zero (0000000) shall be 1990."
- **ets300133-4, 5.3.2.2 / 5.3.2.3, Tables 5 and 6, PDF p.17**: the same fields and the same
  wording.
- **etr050, Figure 4, PDF p.23**: "Cycle No. - 0 to 59 covers exactly 1 hour." and "SSIT ...
  0000 zone/hour/date/RSVD (3, 5, 5 bits) 0001 day/month/year (3, 4, 7 bits) others reserved for
  future."

What it means: no SSIT carries the minute, so the cycle number is the only source of the minute,
which matches what the pager does. The hour and the date are **local**, while the cycles and the
sequence are UTC (F3). No document says anything about summer time or local-time offset; I
searched for "summer", "daylight" and "local time" and found nothing. In ed1 only 0000 and 0001
exist. Every other SSIT value is "reserved", and ed1 gives no rule for what a receiver should do
when it gets one.

### F3. The cycle and sequence are locked to UTC; SSN 0 comes first after the UTC minute

- **ets300133-4-ed1, 5.1, PDF p.9**:
  > "A sequence of 60 minutes total duration and comprising 60 cycles shall be provided. Sequences
  > shall be co-ordinated with the UTC so that on the hour a new sequence commences."
  > "Receivers may listen to one or a few cycles in a sequence in order to reduce battery
  > consumption (see Clause 12)."
- **ets300133-4-ed1, 5.1, PDF p.10**:
  > "To allow co-ordination between networks the SSN=0 subsequence shall always be transmitted
  > first after the UTC minute marker."

What it means (inference): cycle 0 is the start of the hour. If the receiver re-reads the hour
at a fixed point, the natural point is the sequence start (cycle 0, SSN 0). The documents do
not say that it does. Because the SSI hour is local and the sequence is UTC, a receiver that
counts the hour from cycle wraps stays consistent as long as the local offset is a whole number
of hours.

### F4. Edition 2 adds a schedule (the 13-value cycle) and a receiver rule (own batch, regardless of SM/HNL/ENL)

- **ets300133-4, Table 4, PDF p.16**: SSIT 0000, 0001, 0010 (PNC-T IVR1 number); 1101/1110/1111
  "Not to be used and not transmitted".
- **ets300133-4, 5.3.2.1 "Transmission of different SSIT values on a channel", PDF p.16**:
  > "The PNC-T shall cycle on each channel all the 13 allowed SSIT values, transmitting at each
  > batch the SSIT value following (modulo 13) the SSIT value transmitted at the previous
  > transmitted batch on the same channel."
  > "The SSIT value next to 1100 is 0000."
  > "On a time divided network, the PNC-T shall ignore the inactive subsequence and consider the
  > active subsequence as being adjacent. ..."
  > "A pager needing to get all SSIT values of a network on a channel may listen to all batches of
  > a subsequences of this channel."
- **ets300133-4, 5.3.2.1 (continued), PDF p.17**:
  > "The pager shall be able to update the values when listening to the SSI field of its own batch
  > regardless of its subsequence mask ENL and HNL."

What it means: this is the only text anywhere about *when a pager reads* SSI. Edition 2 expects
the pager to keep updating the SSI values from its own batch in whatever subsequence or cycle it
happens to listen to. The 13-value cycle is an **edition 2 network rule (1997)**. Under it,
SSIT values 0011-1100 (reserved in ed1) go out in 10 of every 13 batches, and a 1992 receiver
was never specified to expect them.

Inference about the edition-2 schedule: 16 batches per subsequence and 16 mod 13 = 3, so the
SSIT in the pager's own batch moves on by 3 every subsequence. The own batch gets 0000 once and
0001 once in every 13 subsequences (2.6 minutes). If the pager takes the first SSI word it sees
after power-on, whatever its type, then 10 times out of 13 it gets a reserved value. That fits
"with the cycle it takes neither".

### F5. Version compatibility: a 01.xx pager cannot decode SSIT 0010

- **ets300133-4, 4.6.2, PDF p.14**:
  > "Pagers having IVR1 equal to 01.00 or 01.01 cannot decode the IVR1 number transmitted in the
  > SSIF. However the PNC-T, using an IVR1 >= 02.01 will encode the messages in the pagers IVR1."

What it means: edition 2 admits that older pagers do not understand the newer SSIT values. It
says nothing about how they behave when they receive one. That is a reason to avoid the 13-value
cycle with the NEC (the observed result agrees).

### F6. The network side only carries the SSI; it never schedules it

- **ets300133-3, 11.6.4.2 Page request transaction, PDF p.138**:
  > "The page request operation is used by the PAC to transmit one or several batches containing
  > addresses and/or messages and to update the System Information (SI)/Supplementary System
  > Information (SSI) in the batch headers of the I1 interface."
  > "If there are no addresses or messages to be sent an empty page request may be sent to update
  > the fixed part of the SI/SSI in the batch header."
  > "Only the information part (first 18 bits) of each codeword of system information, SSI,
  > initial addresses and messages shall be sent via the I2 interface."
- **ets300133-3, 11.6.4.2.1 (SYD field), PDF p.139** (text layer, same clause): "This field
  contains the SI and SSI as described in ETS 300 133-4 [2], subclause 5.3. The field shall be
  repeated for each batch in the page request."
- **ets300133-3, 12.7 Universal time reference, PDF p.164**:
  > "The universal time shall be used as a reference. The absolute time accuracy of a PNC shall be
  > maintained at better than ± 1 second."
  > (The reason given is deferred delivery and similar services, not the receiver clock.)
- **ets300133-3, 11.6.4.3 BS time reference transaction, PDF p.141** (text layer): "The BS time
  reference operation may be used to initiate the synchronization process of BSs transmission
  time ... The contents of the TRD field shall be made known and agreed upon by both the PAC and
  BS." This is BS transmit timing only, with an operator-defined format.
- **ets300133-7, 9.1.1.1 d), PDF p.39** (O&M, PAC-OS):
  > "accomplish the internal configuration changes decided by the OMC, e.g. set and update: - the
  > system information and the supplementary system information to be sent to the air interface;
  > ... - the channels, cycles and subsequences schemes."

What it means: the PAC fills in SI/SSI for every batch. Which SSIT goes into which batch is left
to the operator's configuration. Part 3 contains no SSI time-generation algorithm and no SSIT
schedule, so a 1994/95 operator's SSI schedule cannot be recovered from the standard.

### F7. Services: the date/time indication is an optional receiver feature with no rule for reading the SSI

- **ets300133-2, 5.4.9 Date/time indication, PDF p.40**:
  > "Receivers may be able to generate date/time information which may be stored together with the
  > received message. The capability can be given to the mobile subscriber to have this
  > information shown on the display on request."
- **ets300133-2, Table (Annex A), PDF p.70** (text layer): "Date/time indication O O O O"
  (optional for tone, numeric, alpha and transparent).

What it means: the feature is optional and the receiver "generates" the date/time, which means
it runs its own clock. The time stamp is taken on message receipt from that internal clock.
Nothing says that receiving a message makes the receiver read the SSI.

### F8. Conformance tests use the SSI only for the zone check; nothing tests the date/time

- **ets300133-5, 7.2.2 Recognition of zone code, PDF p.20**:
  > "A transmission shall be constructed which contains a message to a home receiver with the same
  > local address as the receiver under test. The zone code in the Supplementary System
  > Information (SSI) word shall be different from the home zone of the receiver. The receiver
  > shall not receive the message."
- **tbr007, 8.8 Recognition of zone code, PDF p.29** (Nov 1994, the regulatory receiver test of
  the pager's era):
  > "The test transmission shall be as follows: a message to a home receiver with the same local
  > address as the receiver under test. The zone code in the SSI word shall be different from the
  > home zone of the receiver."
- tbr007 4.6.20 (text layer): "When the zone code is not the same as the home zone code, the
  receiver shall not present messages transmitted to a home receiver."

A search of ets300133-5 and tbr007 for date, clock, hour and time indication finds nothing else.
No conformance test checks the date/time display.

What it means (inference): the receiver must act on the zone in an SSI word (SSIT 0000) that
comes with, or before, the message. A compliant TBR 7 receiver therefore reads SSIT 0000 zone
values during normal operation, not only at power-on. The test does not say where the 0000 word
must be (same batch or earlier). A receiver can do this and still not re-copy the hour and date
into its clock.

### F9. TR 101 037 (1997): the SSI rate and sequence are "not well specified"; the expected pager behaviour is "look until found, then battery save"

- **tr101037, 7.2, PDF p.17**:
  > "The rate and frequency of the SSI transmission sequences is not well specified in the
  > standard and should be tightened up."
  > "A precise sequence for transmission of the different SSIT needs to be defined. On the mobile
  > side, it is assumed that until the mobile receives all the necessary data, it will examine each
  > sub-.sequence and/or batch for the SSIT until it has found all the data. It will then enter its
  > normal battery economy mode."
  > "... For instance the SSIT 0001 can only change every 24 hours, and therefore once a pager has
  > determined the time it is not necessary for the SSIT to be received again. In addition its
  > reception is not critical to data transmission,, only to the setting up of the mobile clock.
  > Thus this SSIT can be transmitted at a low priority."

What it means: ETSI itself says no schedule was defined. The expected design is a pager that
acquires the SSI data once after power-on, scanning subsequences and batches until it has the
data, and then stops reading it for the clock. The NEC does exactly that: it takes both words, one
after the other, and then has the full time (2026-11-28). The earlier reading "it stops after
one word" was wrong (the tests were too short). This is a two-way paging proposal, not a
normative rule.

### Searched, nothing found

There is no text on: an order 0001 before 0000; a "both in the same subsequence/cycle" validity
rule; a time flag; cycle 0 or SSN 0 as the place for time; a link between SSI time and home
network, PA or BAI; summer time; SSI time stamps on messages. ETR 050 shows only the field layout
(F2). Its battery-saving text (6.4.6, PDF p.23-25) covers channel scanning and clock drift
against "system time" and says nothing about SSI. ets300133-6 (BS conformance) does not mention
SSI time.

---

## What this means for the pager (inference, not from the documents)

1. The standard leaves when the receiver reads the SSI to the manufacturer (F6, F9). The NEC
   reads after power-on until it has both words (0000 and 0001), as TR 101 037 expects; a schedule
   that sends both types (the default hold schedule) gives it the full time, just not at once.
2. Open: how long until the second word (a battery-saving receiver may look only in some
   subsequences), and whether it re-reads later: at the hourly zone check (F1/F8), at the hour
   rollover (cycle 0, F3), on a channel or network re-lock, or on message receipt (F7).
3. The 13-value cycle (F4) is edition 2. It gives a 1992 pager reserved SSIT values most of the
   time (F5), which explains why it takes neither. Do not use it with this pager.
4. Since the minute comes from the cycle number and the hour is local (F2/F3), the pager may
   advance its own hour at each cycle 59 to 0 wrap, and its date at midnight, without reading the
   SSI again. Hour 0 and weekday Monday are then just power-on defaults.

## Network-side tests worth running (one change per test)

Ranked by how strongly the documents support them. Keep everything else fixed: home
country/operator/PA, HNL/SM as programmed, a correct cycle number, a 1992-only SSIT set (0000 and
0001 only).

1. **Own-batch SSI, kept on past an hour boundary** (F1 ed1 "at least once per hour to every
   pager", F4 "own batch regardless of SM/HNL/ENL", F3 sequence on the hour). Power on with
   **only SSIT 0001** in every batch, so the pager shows the weekday and hour 0. Then switch every
   batch to **only SSIT 0000** and leave the pager on through at least one full sequence,
   including cycle 59 to 0. Watch whether the hour appears, and when: at once, at a later
   own-batch active cycle, or at cycle 0. This is the most direct test of a re-read tied to the
   hourly zone rule.
2. **Same as 1, with the roles swapped**: power on with only 0000 (hour shown, weekday Monday),
   then send only 0001 through an hour boundary. Watch the weekday.
3. **Is the clock free-running?** Power on with a correct 0000 (hour H), then hold the SSI on 0000
   with the hour frozen at H while the cycle number passes 59 to 0. If the display goes to H+1,
   the pager counts the hour itself from the cycle wrap and ignores the SSI hour after power-on.
   If it stays at H or follows the SSI, it re-reads. (This follows from F2/F3; no document states
   either behaviour.)
4. **Zone check as the trigger** (F8, TBR 7 8.8): after a power-on that captured only 0001, send a
   message to the pager in a batch whose own SSI word is SSIT 0000 with the home zone. See whether
   the hour is taken when it accepts a message. (F7 says only that the receiver's own date/time is
   stored with a message. This test checks whether receiving a message triggers a re-read; the
   documents do not say it does.)
5. **One-word-at-acquisition model check** (F9, F4 inference): power on while the pager's own
   batch, in the first subsequence it will decode, carries a known SSIT. Repeat with 0000 there
   and with 0001 there, and the other value in all other batches. If the result always follows
   the own-batch word of the first decoded subsequence, the "first own-batch SSI after lock" model
   is confirmed, and tests 1 to 4 show whether a second read ever happens.
6. **Re-acquisition** (no direct document support): after a power-on with only 0001, stop the
   transmitter for longer than the pager's sync timeout, then resume with only 0000. See whether
   losing and regaining lock makes the pager read the SSI again without a power cycle.

If none of 1, 2, 4 or 6 makes the pager take the second word, the documents give nothing more to
try on the network side. Getting both values at once would then need a firmware change, or a
later NEC model with the "Auto Time Adjuster" option seen in the ERM26EUR map (see
`~/projects/nec pager/NEC/OTA_special_messages.md`; that is not from the standard).
