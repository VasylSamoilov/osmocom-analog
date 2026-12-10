# selcall: selective calling

`selcall` sends and receives selective calls on an FM channel: the
sequential tone sets (one tone per digit), the German BOS 5-Ton-Folge
with its siren functions, and two-tone sequential paging (Motorola Quick
Call I and II, GE Type 99, NEC, Reach, Plectron). It replaces
`5-ton-folge` (src/fuenf).

## Use

Send a call of a tone set (TX is the default; -T, -R or both):

    selcall -k 101 -Y ccir1 12345

Receive: without `-Y` the receiver listens to every tone set and to BOS
at once and reports each call with the sets that read it:

    selcall -k 101 -R

    Received call '33417' (zvei1, pzvei); or '3F417' (zvei2, zvei2-tait, zvei3-tait); ...

Readings are ordered: fewer special tones first (a call is mostly digits),
then the order of `-Y list` (the more common set first). Sets that share
their tones cannot be told apart by one call; sets with the same tones and
different tone periods are (CCIR-1 100 ms, CCIR-2 70 ms, EEA 40 ms).

`-Y list` shows every set with its tones, timing and sources. `-Y <set>`
sends and receives that set only. Without `-Y` the program sends the BOS
5-Ton-Folge with the function of `-F`, as 5-ton-folge did.

A call is the digits dialed (and the set's special tones A-D, F); the
second of two equal digits is sent as the repeat tone (E). After the
tones the channel stays open and the caller talks to the called radio
(as after a BOS 'Ruf'); hanging up ends it. `-S` scans a range of calls
(tones only). A call has the set's length (5 digits; MODAT 7, EURO 6);
`--digits <n>` (2..16) takes calls of another length (Swissphone pagers
take 0..6 tones, Zetron 5/6): dialed with n digits, and the receiver
reports sequences of n or more (internal loopback of 2, 3, 6, 7, 12 and
16 digits read).

`--tone-period <ms>` (20..100) sends and reads the set's tones at another
period: radios offer any set at 20, 33, 40, 50, 60, 70 or 100 ms (Orca
manual p.71; Kenwood's receive gap "1.5 times the duration per tone",
KPG-28D p.46). The encoder's timing tolerance keeps its part of the
period (zvei1 70 +-10 ms at 100: +-14 ms); the frequency windows stay.
Through IQ files (8 cases): zvei1 at 100 and 40 ms, ccir1 at 70, 50, 33
and 20 ms, eea at 100 ms, dzvei at 60 ms are read with the same
`--tone-period`; with the set's own period they are not, except dzvei's
60 ms, inside its own 70 +-15 ms.

## PTT-ID (ANI)

`--ani <ID>` sends the caller's own ID when the caller hangs up, before
the transmitter goes off (the trailing ANI). Motorola MaxTrac (RSS 4 features,
pp. 50-52): "The ID of the radio can be transmitted at the beginning of
the transmission, at the end of a transmission, or at both times"; DTMF ID
one to eight digits (here up to 16, as Kenwood TK-8180's PTT-ID); "Pretime is the delay between the time that the
operator pushes PTT to the time that the ID is transmitted ... default 0.5
seconds" (0.1-4.2 s); tone 101.4 ms, interval 50.7 ms. Tait T2000
Programming Application (2002) pp. 35-37: the selcall "ANI Sequence ...
transmitted whenever the PTT is pressed", as long as the call ("must match
the length of the R burst"); "Leading ANI ... sent whenever the PTT is
pressed, after the specified Lead In Delay"; "Trailing ANI ... sent after
release of the PTT ... There is no Lead In Delay for trailing ANI".

- `-Y dtmf`: the ID as DTMF, when the caller hangs up, at once.
- A tone set (`-Y zvei1`, `ccir1`, `modat` (Motorola's 7-tone ANI set) ...):
  the ID in the set's tones, a call's length, when the caller hangs up.

    selcall -k 101 -Y ccir1 --ani 67890 12345
    selcall -k 101 -Y dtmf --ani 5678 1234

No leading ID: every transmission of this program begins with a selective
call, and in both documents the leading PTT-ID belongs to the operator's
own voice transmissions ("whenever the PTT is pressed"), while the
selective call is its own message (MaxTrac's Call Alert with acknowledge
and retries). No document gives an order for a call and a PTT-ID in one
transmission; sent after the call, a DTMF receiver with MaxTrac's 2.5 s
reset read both as one string ('12345678'). Not with the other
formats (two-tone, BOS, maritime, 5/6-tone paging): no PTT-ID is
documented for them (MaxTrac's Quik-Call II has none; its MDC-1200 and STAR
IDs are data). The Tait "ANI Beep" (tone 6 of the set, 500 ms) is not
taken.

## Called radio (selective squelch)

With `-R --address <code>` the receiver is the called radio: a call to
its code opens the squelch and the received audio goes to the listener
(the console, or the call interface) as an incoming call. It closes on a
call to a `--close` code, after `--open-time` seconds (default 30), or
when the listener hangs up. This is the radios' behaviour as their
manuals describe it: Motorola GM300 Selling Guide sec. 13.1 ("Start Auto
Reset decode starts the auto reset timer and opens the squelch so that
voice messages are heard. Stop Auto Reset decode ('Cleardown' or 'Remote
Close') ends the auto reset timer and returns the radio to the 'Receive
Squelch'"), Tait T2000 "Radio Monitor Reset sequence". The timer is
programmable there; 30 s is TR BOS's speaker time (C 5.4.1). No source
makes one special tone the reset for all sets, so none is assumed.

    selcall -k 101 -R -Y ccir1 --address 12345 --close 99999 --open-time 20

A `*` in a tone set's, 5/6-tone paging or maritime `--address` or
`--close` is any symbol there (wildcard: Vertex VX-4500 "*", Tait "*",
Orca "V", Swissphone "K"; not with DTMF, where `*` is a key): `123**`
opens on 12300 .. 123FF. Group calls with group tones in some positions
(Motorola GM300 Selling Guide sec. 12: ID 12345 with group positions
"---GG" answers 12345, 1234G, 123GG; Kenwood KPG-28D pp.39-40: A or 0 per
position) are the codes listed, the group tone as dialed (A):
`--address 12345 --address 1234A --address 123AA`. Through IQ: zvei1
'12345' opened `123**`, `1****` and `123**` without `-Y` (ZVEI-1), not
`124**`; '123AA' opened the GM300 list, not `--address 12345` alone;
eia-paging '12345' opened `12***`, not `13***`.

The code is read in the set of `-Y` only (without `-Y` as ZVEI-1, BOS):
in another set the same tones are another code. Listen only: the program
does not transmit while open.

With an SDR (or an IQ file) the timer waits while the carrier is there
and runs from its end (TR BOS C 5.4.1: the speaker off 30 s + 5 s after
the carrier ends, breaks under 1 s not counted): the carrier is the FM
noise squelch of libfmsql (TIA-603-E: opens at 10 dB, closes below 7 dB
SINAD), between the audio edge and the channel filter's flat part. Audio
input carries no carrier information: there the timer runs from the
call. Tested (IQ, 3 s timer): a 0.5 s break does not close, the squelch
closes 3.0 s after the carrier ends, with the end as no signal or as
noise at 20 and 6 dB CNR. While there is no carrier the listener gets
silence, not the FM noise (it came at 10..15 times the speech's power;
the timer runs on). The noise squelch tells the carrier's end about 80 ms
late (60 ms under its close SINAD over a 20 ms window): the audio toward
the listener is held back 80 ms, and what was held when the end was found
is silence too (the listener hears the audio 80 ms later, from the call
on). Checked with gdb on the frames going to the call (call_up_audio, 20 ms
each; IQ at 10 dB CNR, a DTMF ID and 2 s of 1 kHz, the carrier's end at
7.105 s): before (2026-12-09), after the tone 4 frames of FM noise
(70..80 ms, 10..13 dB above the tone) reached the listener, then silence
until the timer closed; with the hold-back none: the tone to its last
frame, part of which is silent (-8.7, -9.7 dB instead of -7.7: under
10 ms of the carrier's last audio cut; a 100 ms hold-back cut 20..30 ms),
then silence (real-time pacing; with the file read fast, 50 ms blocks,
2 frames of the tone's end are cut). On the 20 dB, 6 dB and no
signal ends (a CCIR call, a 0.5 s break, the end) no frame of noise either,
the timer as before (closes 3 s after the end). The pager's IQ (Quick Call
II 542, then a tone, the carrier's end at 11.9975 s as noise): before 3
noise frames (+1.8..+4.8 dB, the tone -1.8 dB), now none, the tone heard to
about 11.99 s. Audio input (a sound card, a WAV) tells no carrier: nothing
is held back (a 48 kHz WAV with `--address 12345`: the frames start at the
call as before).

## Maritime (ITU-R M.257-3)

`-Y m257`: a call is the ship's code (5 figures), sent twice, 900 ms
apart (Annex 1 1.1.10, Fig. 1); or the code and 4 figures of additional
information, the coast station or 00 and the VHF channel to reply on
(2.1, 2.2), sent code, 350 ms, information, 350 ms, code, 350 ms,
information (2.4, Fig. 2); or `*`, the all ships call: the eleven tones
in turn, 17 ms each, 5.2 s (3, Fig. 3). Tones of Table 1 (CCIR's), 1 s
after keying (Fig. 1); each pulse of a code or information 100 ms and 3 ms
apart, both between the half amplitude points (1.1.6, 1.1.7), rising and
decaying in 1.5 ms from 10 to 90 % (1.1.8; a raised cosine of 2.54 ms): a
code is 512 ms (Fig. 1 shows 500 ms, five pulses of 100 ms), the intervals
from half amplitude to half amplitude. The all ships call's pulses are
not shaped (sec. 3 asks 1.1.3..1.1.5 and 1.1.9 of it only, at most 1 ms
between them).

    selcall -k 101 -Y m257 121330016

The receiver names the code, its repetition and the information:

    Maritime call '12133' (frequency error 0.1 %).
    Maritime call '12133': reply on VHF channel 16.
    Maritime call '12133': repetition.

The all ships call is too fast for the digit detector: over a 200 ms
window (one turn of the eleven tones) they hold nearly all the energy,
each about an eleventh (src/selcall/m257.c). It is reported after 2 s
(sec. 8: a ship tells it by "the multiple actuation" of its decoder) and
its length at its end. The called ship (`--address`) opens on its code
(tested: '12133' opens it, another code not). A code read again within
2 s is its repetition (M.257 allows up to 1.55 s: 900 +-100 ms and five
110 ms tones; the same ship is called again only after 5 s). `-S` scans
5-figure codes.

## 5/6-tone paging

`-Y eia-paging | ccir-paging | zvei-paging | eea-paging`: the 5-digit
address of a set, framed for pagers (Zetron 15P Table 7-7, "5/6-Tone
Format" p. 7-5; Motorola R2001D Fig. 1-2 and Midian agree for EIA): with
`--preamble` a preamble digit first (690 ms, then a 65 ms gap, EEA 100 ms:
the pagers' battery save), then the 5 tones, then for the second address
the X tone (EIA 2010 Hz 65 ms, CCIR 2247 Hz 100 ms, ZVEI 2796 Hz 70 ms,
EEA 1055 Hz 40 ms). A call is dialed as Zetron's capcode: [p]xxxxx[e], e
1 = first address (no X), 2 = second address (X sent).

    selcall -k 101 -Y eia-paging --preamble 2197562

`-Y eia-paging-motorola` is Motorola's own timing of the same paging
(Decimal Digital, Metro-Page: TLE-79 Fig. 3 p.3; KeyNote "5/6 Tone
Decimal Digital"): a 45 ms gap after the preamble and a 52 ms X tone
(Zetron: 65 and 65 ms). Through IQ (preamble, second address '2197562';
measured in the IQ: gap 44 ms, tones 32 ms, X 50 ms with the ramps): each
format reads and opens on its own page; a page with the X tone of the
other timing is not read (52 and 65 ms fall outside each other's X
window); first-address pages without preamble read in both.

The receiver reads it as [p]xxxxx and '2' when the X tone followed
(R2001D's example '2-19756', second address: '2197562'). `--address` takes
the capcode as dialed; one ending in 1 (first address) matches the reading
without it. Tested by dialing, TX to IQ and RX: `--address 197561` opens
on a first-address page, `197562` only on the second, `2197562` with
`--preamble`.

`--dual-address` is Zetron's "Dual addressing" (15P p.7-5: "sends single
address tones for even numbered pager entries and sends the extra dual
address tone for odd numbered pager entries. The actual address sent is
always even, however. With this option all of the user's pagers are
required to be even numbered"): a call is the number alone, [p]xxxxx; an
even one is sent as it is, an odd one as the even pager's address below it
(this program's reading of "always even": the odd entry is the even
pager's second address) and the X tone. The receiver then reports an even
address with the X tone as the odd number, an odd address without it (no
number of dual addressing) as [p]xxxxx1 (Zetron's first-address form, so
that `--address` of that odd number does not open), and `--address`
takes the number as dialed:

    selcall -k 101 -Y eia-paging --dual-address 19757     (19756 and X)

The preamble
digit 690 +-24 ms (R2001D) and the X tone by their own lengths. Without
`-Y` the sets read the address as an ordinary call (the X tone as a 6th
symbol where it is as long as the digits).

## Two-tone paging

A two-tone page is tone A, then tone B; the pager opens when it hears its
A followed by its B. A 1000-call code plan maps the hundreds digit of the
3-digit pager number to a first and a second tone group; the tens digit
picks A in the first group, the units digit B in the second (Zetron 15P
p. 7-3: plan B, pager 542 = block 5 groups 1+3, A 410.8 Hz, B 296.5 Hz).

    selcall -k 101 -Y qc2 542                 (plan B, the default)
    selcall -k 101 -Y ge99 123                (plan GE: 787.5 + 802.5 Hz)
    selcall -k 101 -Y qc1 --code-plan Z 90AB  (Quick Call I, series Z)
    selcall -k 101 -R -Y qc2 --address 542    (the pager: opens on 542)

`-Y list` shows the formats, the plans and the tone groups.

| -Y | A | gap | B | group call | Source |
|---|---|---|---|---|---|
| qc2 | 1.0 s | 0 | 3.0 s | 8 s | Zetron 15P Tbl 7-3; GE LBI-38653 p. 5 |
| qc2-tone | 0.4 s | 0 | 0.8 s | 8 s | Zetron 15P Tbl 7-3 |
| qc2-bs | 2.7 s | 0 | 0.8 s | - | Midian p. 6 (secondary) |
| ge99 | 1.0 s | 0 | 3.0 s | 8 s | GE LBI-38653 p. 5 (Midian: B 1.5 s) |
| nec-a | 1.0 s | 0.3 s | 3.0 s | 6 s | Zetron 15P Tbl 7-3 (Midian: gap 0.25 s) |
| nec-b, -c, -m, -l, -d | 1.0/1.0/0.4/0.5/0.4 s | 0 | 3.0/1.0/0.8/0.5/0.4 s | 6/4/4/3/3 s | Zetron 15P Tbl 7-3 |
| reach-fast, -slow | 0.2/2.0 s | 0 | 0.2/0.7 s | 1.4/4.5 s | Zetron 15P Tbl 7-13 |
| plectron-fast, -slow | 0.75/3.0 s | 0 | 0.25 s | 3 s | Midian p. 6 (secondary) |
| qc1 | 1.25 s (a pair) | 0 | 1.0 s (a pair) | 5 s | Zetron 25 p. 8-6 (Midian: 1 s, 0.2 s, 1 s) |

Tone groups: Motorola 1-6, 10, 11, A, B, Z and GE A, B, C (Zetron 15P
Tables 7-1, 7-2; GE LBI-38653 Table 4), Reach Z1-Z5 (Zetron 15P Table
7-11, named R1-R5 here). Code plans (`--code-plan`): Motorola B..W, Y, MT
(Zetron 15P Tables 7-4..7-6), GE (LBI-38653 Table 3), REACH (Zetron 15P
Table 7-12; tens and units swap in every second block, Zetron 25 p. 8-4;
000, 011 .. 099 are its group calls, one long Z1 tone). Default plan: GE
for ge99, REACH for reach-*, series A for qc1, else B. Where the plan
gives the same tone twice, the group's diagonal tone is sent as A (Zetron
15P: "Diagonal Tone Placement: First Tone or Second Tone"; the first is
this program's choice); without a diagonal that call does not exist.

Group call: in a block whose two groups are the same, a call with equal
last digits (the same tone twice) is the group call, the tone alone for
the format's group call length (qc2 8 s): TLE-79 p.9 (code type: "B465/255",
the group call 255 is tone 5 of group 2, 746.8 Hz, the individual 465's
tone B; "C111"; Metro-Page: "1234/1244 ... the same tone is to be generated
for Tone A and Tone B making it a group call and extended the duration of
this tone to 8 seconds"), Fig. 2 p.2 ("Group call ... Tone B 8.0 sec");
Zetron 15P pp. 5-8, 5-9 (the "diAG" prompt; diagonal disabled: "any 100 call block of this code plan
that uses the same tone group for both tones, group call paging will be
supported", its length "dur"); GE LBI-38653 p.5 (Motorola format: "Super
Group Call Format 8 sec Tone B"). `--diagonal off | on` chooses the group
call or the diagonal (Zetron's "diAG" setting); default off in Motorola's
own plans GENERAL, MODGEN, METRO, MET, MP-* (TLE-79 has no diagonal), on in the
others (Zetron's and GE's tables give one). Reach: 000, 011 .. 099 (above).
LBI-38653 p.6 Tables 6, 7 number the General plan's group calls with two
digits (07 = 832.5 Hz, 98 = 496.8 Hz): the same tones as GENERAL 277 and
488, not taken as another way to dial them.

    selcall -k 101 -Y qc2 --code-plan METRO 1244             (8 s of 707.3 Hz)
    selcall -k 101 -Y qc2 --diagonal off 255                 (plan B: 8 s of 746.8 Hz)
    selcall -k 101 -R -Y qc2 --diagonal off --address 465 --address 255

The receiver names a long tone's group calls: the formats whose group call
length it fits (25 %, as the pages) and the plans' calls of its tone:

    Received long tone 746.8 Hz 8.08 s (group call: qc2, qc2-tone, ge99): B255, C255, D255, E255, M255, N255 and 9 more.

Speech right after the long tone is no tone B: a tone of 1.2 s or more and
one shorter than any format's B (under 0.2 s, Reach fast's B) that
together fit no format's timing are the long tone alone (through IQ,
audio right after a 3 s group call read as 0.16 s of 350 Hz and made it
a page of no plan's call).

A pager (`--address`) opens on its group call only when the tone is as
long as the format's group call (25 %): the group's tone is the other
pagers' tone B (TLE-79: "only pagers with the same Tone B filter are
grouped"), and 3 s of it alone (a page whose A was lost) is no group call.
GE's own group and super group calls (LBI-38653 p.5: tone A, 200 ms, tone
D 742.5 Hz; tone C, tone D) are two-tone pages ending in the diagonal
tone; no document read numbers them, so they are not dialed (received as a
page of their two tones).

Free tones (radios' user tones: Minitor III/IV 280..3400 Hz, Unication G1
280..3500 Hz, BTECH 300..3000 Hz): a page of any two tones, dialed as 5
digits per tone in 0.1 Hz (`1006511990`: 1006.5 + 1199.0 Hz), a long tone
as 5 digits (`03490`: 349.0 Hz), in the format's timing; `--address` and
`--close` take them that way or as `1006.5+1199` and `349.0` (one tone
needs the point: `349` is a plan's call). 280..3500 Hz, the two at least
1.55 % apart (Minitor programming help "ToneSpacing": 2 * (bandwidth *
0.2 % + 0.1 %) + 0.15 % at its default bandwidth 3; the G1 the same);
not in the subaudible format. A pager opens within the plans' 0.3 %:
through IQ, a qc2 page 1006.5 + 1199.0 Hz opened `--address 1006.5+1199`
and `1006511990`, not `1006.5+1210`; an 8 s long tone 349.0 Hz opened
`349.0` (and `03500`, 350.0 Hz: 0.29 %), not `352.0`. Calls out of the
limits are refused when dialed.

Quick Call I sends two tones at once per step, a call is 4 tones of a
series (0-9, A, B); the same pair twice is its group call, one 5 s pair.
Federal Signal's tones F1..F20 (643.0 .. 2856.0 Hz: Motorola Minitor II
product manual App. A cross-reference, Federal column; F2 printed 692.9 in
the 692.0 row; the MT2000/MCS2000 Quik-Call "Federal" code set, defaults
F1 643.0, F10 1299.0, F16 2084.0, F20 2856.0) have no plan either: the
receiver names them ("; Federal F5+F12", a long tone "; Federal F16"),
and they are sent as free tones (`0877015200`, `20840`). Through IQ both
were read with their names; on the real recordings one long tone (877.3
Hz) now also reads "Federal F5", nothing else changed.

Plectron has no plan (Midian: "random selection only"); `--code-plan
PLECTRON` is GAI-Tronics' encoder mapping (IPE2500A pp. 29-30: 4 digits,
the first two pick groups P1-P6 of Plectron's tones; P1-P4 are the tones
of Plectron's own R-19 Chief manual, whose receivers need A at least
600 ms, B at least 250 ms, at most 10 ms between). Motorola's own plans
(TLE-79 "Paging Products Code Plan Guide", 1979, read from its page
images; its groups agree with Zetron's value for value): GENERAL (Table
2, with a block A = groups 3/3), MODGEN (Table 2A, encoders under 100
calls: block n = group n twice), GENALT (Table 8, alternate pagers: tone
A fixed 953.7 or 979.9 Hz, the 2nd digit equals the 3rd), METRO (Table 5,
Metro-Page, 4 digits), MET (Table 14 column MET, 4 digits, group 10 with
groups 3-6). Each sends and reads the guide's worked example (635 ->
669.9 + 433.7 Hz; MODGEN 635 -> 1217.8 + 1285.8; GENALT 355 -> 979.9 +
746.8; METRO 1645 -> 707.3 + 433.7).

High Capacity Alternate (TLE-79 Table 9, printed p.15, read from the page
image): `B-ALT` .. `W-ALT`, the alternate pagers of code types B .. W. The
guide writes such a pager's code with the code type's letter ("B355");
here the letter is the plan (`--code-plan B-ALT`, dial 355). The first
digit picks tone A, one of three tones ("S20 = 1500 Hz, CQ = 1550 Hz, S22 =
1600 Hz"), and the group of tone B; the 2nd digit equals the 3rd, the
3rd is tone B's number (p.10: B355 -> 1500 + 953.7 Hz). Each column's
tone B groups are those of the same code type in Zetron's plans (checked
in the test, all 20 columns).

Metro-Page 1, 2 & S terminals (TLE-79 Table 14, printed p.16; text
p.12): `MP-BW`, `MP-CV`, `MP-DU`, `MP-ET`, `MP-FS`, `MP-GR`, `MP-HQ`, `MP-JP`,
`MP-KN`, `MP-LM` (the paired code plan ROMs) and MET. A call is 4 digits,
the prefix (2) picks the groups: 00-09 the pair's first plan's blocks,
10-19 the second's ("Code Plan ROM B/W contains code plan B for prefixes
00 through 09, prefixes 10 through 19 are used to access code plan W";
equal to Zetron's plans, checked in the test), 20-49 the same in every
ROM, 60-68 GE codes (G1, G2, G3: GE groups A, B, C of Table 12, which makes
60-68 the GE plan's blocks 0-8; "GE codes do not include diagonal tones"),
71-79 subaudible (groups 17-19, below; `-Y subaudible`). MET has 20-26,
31-49, 60-68 and 71-79 too, not 27-30 (its column there is empty; MET 20
was missing here before). Group call: "Paging group call is generated whenever
the last two digits of a pure tone group (1st and 2nd tone from the same
group) are the same ... 0533 ... 8 seconds of tone 3 from tone group 5"
(p.12). Fig. 4's examples (plans D/U) send and read: 0579 -> 810.2 +
903.2, 0632 -> 669.9 + 368.5, 1528 -> 296.5 + 1395.0, 1957 -> 1285.8 +
470.5, 6425 -> 772.5 + 907.5 Hz, 0533 -> 8 s of 651.9 Hz.

Subaudible (`-Y subaudible`, TLE-79 read from the page images): the
tones of Table 7 (printed p.14), groups 7, 8, 9 and 17, 18, 19 ("Tone
groups 17, 18, 19 replaced tone groups 7, 8 & 9 because tone 6B & 2B were
too close to harmonics of 60 Hz"; group 18 tone 0, reed 1A, is printed
103.3 Hz, the same reed is 103.5 in group 8: 103.5 taken; 19 equals 9 in
value), plans Z (groups 7, 8, 9) and AZ (17, 18, 9) of Table 6, the
default Z, and Metro-Page prefixes 71-79. Timing: Fig. 2 p.2 and the p.7
table, A 1.0 s, B 3.0 s, interpage gap 3.0 s; group call 8 s (p.7). Fig. 2
draws the tones at +-1 kHz deviation under the channel's own voice
(+-4 kHz); p.12 lists "Sub-audible, two-tone, tone-only (7-second call
rate)": the program sends the tones alone at 1 kHz deviation (measured in
the IQ: 1000 Hz at 100 and 132 Hz, 1007 Hz at 67 Hz), then the caller
talks. The receiver measures 55..230 Hz only, a tone's part of that band's
energy (the voice above it does not count), single tones; as the other
receiver, 128 ms FFT, the frequency from the phase advance (the closest
tones, 67.0 and 69.3 Hz, are 2.3 Hz apart). With `-Y subaudible` only:
beside the other sets every CTCSS tone would be a long tone.

    selcall -k 101 -Y subaudible --code-plan AZ 404      (67.0 + 69.3 Hz)

The program warns at start with `-Y subaudible`. TLE-79 p.4:
"Sub-audible cannot be used in any system that uses PL"
(there also: subaudible paging is "used to superimpose radio paging on an
RF channel which is simultaneously serving other communications"): on
real channels the receiver reports their CTCSS tones as long tones, and a
CTCSS tone of a table frequency held 6..8 s as a group call (e.g. 107.2 Hz
7.86 s: Z899's group); a pager (`--address`) of that group call opens on
it.

The receiver measures any tone or pair of tones (one FFT every 20 ms,
128 ms window, the frequency from the phase advance of the tone's bin, to
a fraction of a Hz) and reports a page by its tones and lengths, the
formats whose timing it fits (25 %: GE gives +-20 % for A) and every
plan's call with those tones (a measured tone matches a table tone within
+-0.3 %: no source gives a decoder window; the closest tones of Motorola's
groups and series are 0.7 % apart, 349.0 and 346.7 Hz; the alternate
plans' 1600 Hz is 0.13 % from group 10's 1598.0 Hz, 1550 Hz 0.19 % from
Reach's 1553, 1500 Hz is one of Reach's: such a tone names the calls of
both):

    Received two-tone page 410.9 Hz 1.00 s + 296.5 Hz 2.98 s (qc2, ge99, nec-a, nec-b): B542, F242, G242, H242.

Pages whose two tones are both Plectron's (Midian p. 4, secondary) say
"Plectron tones": many US fire pages use them. Also: long tones (group
calls; over 1.2 s) and 1750 Hz tone bursts (repeater access, IARU Region
1 VHF Managers Handbook FM.24; +-25 Hz, secondary), of any length.
Without `-Y` it runs beside the tone sets and reports: a page of A 0.75
to 4 s and B at least 1.5 s (real pages use tones of no table read, and
B 2..3 s; no format's A is over 3 s), a shorter page only when it is a
call in a format's timing of the same family (Reach's timing with the
Reach plan, Plectron's with Plectron's tones, the others with the
Motorola and GE plans) with both tones at least 0.18 s (the alert beeps
after a page, siren steps of 0.16..0.18 s, drifting tones, a microwave
beacon's 0.2 s tone pairs fitting Reach fast's timing and the MET plan,
an HF recording's 0.32 s pair fitting NEC D's timing and Plectron's tones,
are tone pairs too), a long tone of the tables of at least 2.5 s (group
calls 3..8 s; Morse and courtesy tones of 1.4..2.1 s often fall within
0.3 % of one of the ~200 table tones), a Quick Call I call, a 1750 Hz
burst. With a two-tone `-Y` it reports every page by its frequencies. A page ends 0.6 s after
its last tone (twice NEC-A's gap) or when another tone has lasted 0.15 s
(the voice after a tone-and-voice page). The pager (`--address`) opens on
its own number of the plan, as in "Called radio" above.

## DTMF

`-Y dtmf`: a call is 1 to 16 DTMF digits (0-9, A-D, *, #; an ID of one to
eight digits: Motorola MaxTrac DTMF system; PTT-IDs up to 16: Kenwood
TK-8180 field programming sec. 6.10, Baofeng DM-32UV; the receiver holds
32, a call and a trailing ID joined by the 2.5 s reset: through IQ, call
'12' with `--ani 9876543210ABCD*#` read '129876543210ABCD*#', a 16-digit
call opened its 16-digit `--address`), the tones of ITU-T Q.23,
sent with MaxTrac's defaults: 0.5 s pretime, 101.4 ms tones, 50.7 ms
interval, each tone at the level of a selcall tone.

    selcall -k 101 -Y dtmf 1234
    selcall -k 101 -R -Y dtmf --address 1234

The receiver (src/selcall/dtmfrx.c, with and without `-Y`) has the level
window and margin of the repeater `jolly`'s libdtmf: -30..+6 dB level
window, 3 % frequency margin (ITU-T Q.24: operate within 1.5..1.8 %,
not beyond 3..3.5 %), twist up to 10 dB either way (Q.24 Annex A: the
widest administration's figure, Australian; libdtmf's own is 8 dB: real
radio encoder clips have the high tone 7.7..9.2 dB under the low one).
It reads digits of 30 ms and longer; `--dtmf-min <ms>` (with `-Y dtmf`,
10..40) sets that length, 25 or less for fast encoders (20..50 ms digits
5..20 ms apart). Every 1 ms the
last 13.75 ms are correlated with the eight tones (a rectangular window:
72.7 Hz bins, the closest tones 73 Hz apart fall on each other's zero); a
key is a step whose best tone of each group stands 6 dB above the others
of its group, the two holding at least 0.4 of the window's energy (at
least 0.7 at the digit's best step); a digit is a run of one key as long as
`--dtmf-min` at half its amplitude, its tones within the 3 % margin (their
phase advance over the run) and the 10 dB twist (the run's mean: one
step's twist beats by +-1.5 dB, the other group's tone leaking into the
bins), the same level window. A digit ends when another key, none or
under half its amplitude lasts a quarter of `--dtmf-min`. libdtmf's own
amplitude beats too (its high group's band ends at 1209 Hz): with the
high tone 9 dB under, its twist test flickers and short digits are lost.
A 20 ms digit is 13..18 ms long at half amplitude in the 13.75 ms window:
`--dtmf-min 12` reads it. With `-Y dtmf` digits make one call until 2.5 s
pass without one (MaxTrac's decoder "Reset Duration" default), and the
called radio (`--address`) opens on its ID as soon as its last digit is
read (unless a longer ID or close code begins with it). Without `-Y` it runs beside
the other sets and reports only bursts: 3 or more digits, each within
0.5 s of the one before, none held over 0.25 s (a held key with dropouts
reads as '555'). Speech makes single digits seconds apart
(talk-off), an ID sent at key-up (PTT-ID) a digit every ~125 ms (real
recordings below).

## BOS (German 5-Ton-Folge)

Without `-Y` a call is a BOS call (TR BOS "Geraete fuer die
Funkalarmierung", 03/2000, A 4, A 7, A 8, Anlage 1): 600 ms after keying,
the 5 ZVEI-1 digits (70 ms each), 600 ms, the digits again, 600 ms, then

- `-F ruf` (or a 6th dialed digit 0): the channel-busy tone, 2600 Hz,
  5 x 0.8 s with 0.3 s pauses (5.2 s; "5 s +-250 ms intermittierend,
  z. B. 0,8 s Ton und 0,3 s Pause"), then the caller speaks;
- a siren tone: two tones at once for 5 s;

and 70 ms. Every tone has the digits' level (A 6.1: within 2 dB).

Siren tones (`-F list`), named only where a document gives them:

| Digit | -F | German plan | Austrian plan |
|---|---|---|---|
| 1 | feuer | 675+1240 Hz Feueralarm (TR BOS) | 675+1240 Hz Feuer |
| 2 | probe | 675+1860 Hz Probealarm (Swissphone, PSE) | 675+1860 Hz Probe |
| 3 | warnung | 675+825 Hz Warnung der Bevoelkerung (TR BOS) | 675+2280 Hz Warnung |
| 4 | entwarnung | 675+1010 Hz Entwarnung (PSE FSE160) | 675+1010 Hz Entwarnung |
| 5 | alarm | - | 675+825 Hz Alarm |

Austrian plan: utility model AT 8097 U2 (Stranner, 2005) p.2. German
Entwarnung: PSE FSE160 data sheets (2021, 2024; a German BOS receiver:
"Entwarnung: 675 / 1010 Hz"). Any other
pair is sent with `-F <f1>+<f2>` (e.g. 1240+1860: some German receivers
take it as ABC-Alarm, but no document says so; the trail of ABC-Alarm,
Entwarnung 825+1860 and Katastrophenalarm 825+1240 ends at one receiver
tested by a hobbyist in 2005). `--plan at` chooses the Austrian plan.
`--scan-single`: a scan sends each call once with nothing after it, a
test tool to find a receiver's address, in no standard.

The receiver reads the call with the ZVEI-1 set and then listens 8 s
(TR BOS C 4.6: 6 s + 2 s) for a siren tone, both tones together for 2 s
(675 +-6, 825 +-6, 1240 +-10 Hz: C 4.6; the others +-10 Hz), or 1 s of
the channel-busy tone:

    BOS call '12345': siren tone 675+1240 Hz, Feueralarm (DE), Feuer (AT).

## Tone sets

| Set | Tones | Period | Sources |
|---|---|---|---|
| zvei1 | 0..9 2400, 1060..2200; E 2600 | 70 ms | TR BOS 03/2000 A 3; CMX7141, CMX813, Tait T2000 (A-F) |
| zvei2 | ZVEI digits; E 970 | 70 ms | CMX7141, CMX813, Midian |
| zvei2-tait | as zvei2, B 825 | 70 ms | Tait T2000 |
| zvei2-wavecom | lowered digits; E 2400 | 70 ms | Wavecom decoder help (secondary) |
| zvei3-tait | ZVEI digits; E 970 | 70 ms | Tait T2000 |
| pzvei | ZVEI digits; E 2600 | 70 ms | CMX813, Tait T2000, Midian |
| dzvei (ZVEI3 of CML) | lowered digits 2200, 970..2000; E 2400 | 70 ms | CMX813, Tait T2000, Midian |
| zvei3 | DZVEI digits; A 885, E 2400 (no B, C, D, F) | 70 ms | Midian "ZVEI3"; Unication G1 PPS, BTECH/Wouxun CPS "ZVEI3" |
| modified-zvei | DZVEI digits; A 885, B 810, C 2600, D 2800, E 2400, F 930 | 70 ms | Motorola R-2600 Tbl B-6 "ZVEI MOD" (digits also R2001D) |
| zvei-french | ZVEI digits; A 885, B 810, C 2600, D 2800, E 970, F 930 | 70 ms | Motorola R-2600 Tbl B-6 "ZVEI FRENCH" |
| ap369 | 980, 1190..2820; A 770, B 740, E 2960 | 70 ms | Kenwood KPG-28D/32D App. C (Denmark, Sweden) |
| pdzvei | DZVEI digits; A 825, B 886, C 2600, D 856, E 2400, F 680 | 70 ms | Midian, Wavecom (F: Wavecom only) |
| dzvei-kenwood | DZVEI digits; A 2600, B 2800, C 886, D 810, E 2400 | 70 ms | Kenwood KPG-28D/32D App. C |
| pdzvei-kenwood | DZVEI digits; A 825, B 886, C 2600, D 2800, E 2400 | 70 ms | Kenwood KPG-28D/32D App. C |
| zvei2-kenwood | ZVEI digits; A 886, B 810, C 2600, D 2800, E 970 | 70 ms | Kenwood KPG-28D/32D App. C |
| kenwood | 815, 882 .. 1657; A 1939, B 2270, C 2098, D 2457, E 1792 | 70 ms | Kenwood KPG-28D/32D App. C ("Kenw", the default of its programmable set, sec. 6.7.5) |
| ccir1 (ccir) | 1981, 1124..1860; E 2110 | 100 ms | ITU-R M.257-3; CMX7141, CMX813, Tait (A-F) |
| ccirh, ccirh4 | CCIR digits; A 2400, E 2110 | 20 ms, 40 ms | IFR COM-120C p. 6-11, FM/AM-1200S p. 5-15a (ccirh: with `-Y` only) |
| pccir | CCIR digits; A 1050, C 2400 | 100 ms | Midian, Wavecom |
| ccir2 | as ccir1 | 70 ms | Midian, Connect, Motorola R2001D |
| eea | CCIR digits; C 2247, F 2400 | 40 ms | CMX7141, CMX813 |
| eea-tait | CCIR digits; C 2400, F 2247 | 40 ms | Tait T2000, Midian |
| eia | 600, 741..1869; E 459 | 33 ms | CMX7141, CMX813, Motorola R2001D |
| eia-tait | as eia, B 2433, D 2292, F 1091 | 33 ms | Tait T2000, Midian (also en.wikipedia "Selcall") |
| ericsson-c700 | CCIR (Q, T, D, S, R = A-E) | 100 ms, first tone 700 ms (RX 0.3..3 s) | Ericsson C700 Kodningsbeskrivning (1997) 15.1.1, 15.1.2 |
| natel | 1633, 631..1477; E 1805; A-D, F | 70 ms | Tait T2000, Midian, Connect |
| modat | 637.5 + 150 n; E 487.5 (7 digits) | 40 ms | Connect, Midian |
| euro | 979.8..470.8; E 1062.9 (6 digits) | 100 ms | Connect, Midian (the network: program eurosignal) |
| ccitt | 400, 697..1800; A-D 1900..2200, E 2300 | 100 ms | Wavecom only (secondary, no ITU-T document) |

Vendors' other special tones of the same digits (with `-Y` only: without
`-Y` the base set reads their calls; timing as the base set):

| Set | Differs from | Source |
|---|---|---|
| zvei1-motorola | zvei1: F 930 (not 680) | Motorola R-2600 Tbl B-6 "ZVEI STD" |
| ccir1-motorola, ccir2-motorola | ccir1, ccir2: F 873 (not 1055) | R-2600 Tbl B-6 "CCIR STD", "CCIR 70MS" |
| eea-motorola | eea: F 873 (not 2400) | R-2600 Tbl B-6 "EEAA" |
| pccir-kenwood | pccir: A 1055 (not 1050) | Kenwood KPG-28D/32D App. C; Simoco SRP8000 Tbl 1.3 |
| natel-kenwood | natel: B 600, C 1995, D 2205, no A, F | Kenwood KPG-28D/32D App. C (its A 1633 is digit 0's tone: left out) |

Simoco's ST-500 CCIR (A 1055, C 2400, E 2110) is not a set: its manual
gives no tone period. A zvei1-motorola '1234F' through IQ: read by
`-Y zvei1-motorola`, not by `-Y zvei1` (F 680); without `-Y` as
zvei-french (F 930 too). The 148 recordings without `-Y` read as before.
| vdew | 2280, 370..1860; E 2400 | 100 ms | Wavecom only (secondary; its D 2300 is 0.9 % from digit 0, so A-D not taken) |

Where documents differ, each version is its own set, named by its source.
MODAT and EURO have digits and the repeat tone only: their special tones
are given by one secondary source only. NATEL's special tones are Tait's
and Midian's (they agree; Wavecom's differ). dzvei is CML's "ZVEI3/DZVEI"
(CMX813); Midian's own ZVEI3 column differs (A 885 Hz, B-F blank).
Kenwood's table (KPG-28D/32D programming manual App. C p.108: A group,
C remote close, E repeat, no F) is taken where its tones differ from a set
above by more than a decoder's tolerance (`*-kenwood`, `kenwood`). Not
taken: its ZVEI and PZVEI (D 886 Hz, the others 885), PCCIR (A 1055 Hz,
Midian and Wavecom 1050: 0.5 %, inside the 1 % window), CCIR, EEA and EIA
(as ccir1, eea, eia-tait without F); its NATEL specials (A 1633, B 600, C
1995, D 2205, E 1805, as Wavecom's) because its A is digit 0's tone (1633
Hz): a set cannot hold one tone for two symbols. The
tables were checked value by value against the documents (2026-12-09).

Documents:

- ITU-R M.257-3 (10/95): https://www.itu.int/dms_pubrec/itu-r/rec/m/R-REC-M.257-3-199510-W!!PDF-E.pdf
- TR BOS "Geraete fuer die Funkalarmierung" (03/2000): https://dhpol.de/microsite/pti/medien/downloads/richtlinien/richtlinien/tr-bos-digitale-funkalarm/Analoge_Funkalarmierung_002.pdf
- CML CMX7131/CMX7141 datasheet (2013): https://www.cmlmicro.com/Content/Downloads/CMX7131_7141_FI8_ds.pdf
- MX-COM CMX813 (2000), CML CMX881 (2002), CML FX203 (1998) datasheets
- Tait T2000 Programming Application User's Manual (2002), Table 2: https://manuals.repeater-builder.com/2004/T2000/T2000%20programming%20manual/T2000%20Programming%20Application%20User's%20Manual.pdf
- Midian "Tone signaling charts": https://www.sigidwiki.com/images/f/f3/Tone-signaling-charts.pdf
- Connect Systems paging terminal Programming Manual (2003): https://www.sigidwiki.com/images/a/a4/Programming_Manual.pdf
- Motorola R2001D maintenance manual 68P81060E20, Table 1-2, Fig. 1-2
- Wavecom decoder online help (zvei2-wavecom only; secondary)

## Receiver

The receiver does not depend on the signal level: every few ms it looks at
the last window of audio (8 kHz) and takes a tone when it holds at least
half the window's energy and stands four times above the set's other tones.
The tone's frequency is measured from its phase advance between two steps,
averaged over a window's length of steps (windows that do not overlap:
their noise is independent; fewer at a tone's start), and must be within
the set's tolerance (ZVEI-1 +-2 %: TR BOS B 5.1; the
other ZVEI sets +-1.5 %, CCIR and EEA +-1 %, EIA +-16 Hz: Midian, FX203;
MODAT, EURO and NATEL have none in their sources, 1 % and 1.5 % are
used). A run of one tone is a digit when its length fits the set's tone
period with the encoder's tolerance and 10 ms for the measurement; for
ZVEI-1 that is TR BOS's decoder window, not under 50 or over 90 ms. The
window is long enough to tell the set's closest tones apart and at most
0.6 of the tone; the step at most a twelfth of the tone. The same tone
twice in a row is no call: encoders send the repeat tone for the second
of two equal digits (a steady tone at the edge of a set's window is cut
into pieces of a digit's length where the measurement crosses the edge).
Nor is a sequence whose every tone moved the same way by half the
tolerance or more over its run (a line through the steps' frequencies):
an encoder's tone is steady, a whistle or voice sliding through the set's
tones moves by one to two tolerances in each.

Tones too short for such a window (CCIR at 20 ms: 12 ms cannot part
73 Hz by energy) are read by the frequency alone: the strongest tone's
phase advance, the nearest tone of the set within its tolerance. Such a
set listens with `-Y` only: beside the others, flutter and warbles on
real recordings read as calls of 20 ms digits ('99899999', '33333').

What follows a ZVEI-1 call (BOS) is read as above (src/selcall/bos.c).

## Tests (2026-12-09)

- Dialing: each form above typed into the console and dialed, sent to an
  IQ file, received from it: m257 '*' (all ships 5.2 s), '12133' (code,
  repetition), '121330016' (and channel 16); qc2 '542' (B542); ge99 '123'
  (GE123); qc1 '1234' and series Z '90AB' (tones 0+9, A+B: a pair's two
  tones sound at once, their order is not heard); dtmf '*#ABCD';
  eia-paging '2197562' (--preamble), '19756'; ccir-paging '197561'
  (read '19756'); ccir1 '12345'; ccir1 --digits 3 '103'. m257 -S 12133
  12134: both sent and read.

- Every set: calls with all its tones, repeats and neighbouring tones,
  encoder to decoder, at 0.5 % frequency error: all decoded at 20 dB SNR
  (0-4 kHz band); at 6 dB all of every set but AP-369 (2 of 4) and CCIRH
  (3 of 4). Before the frequency was averaged over a window's length of
  steps (2026-12-09) EIA read 3, MODAT 0, CCITT 3 and VDEW 0 of 4 at 6 dB:
  one step's phase advance spread by more than the tolerance of their low
  tones (VDEW digit 1 is 370 Hz, its 1 % 3.7 Hz; MODAT 637.5 Hz +-6.4 Hz).
  Calls read of 40 (4 calls, 10 noise seeds), before / after, 10, 6, 3 dB:
  EIA 37/40, 33/40, 24/31; EIA-Tait 40/40, 40/40, 35/38; MODAT 16/40,
  3/38, 0/18; CCITT 40/40, 40/40, 20/37; VDEW 26/40, 5/39, 0/31; CCIR-2
  3 dB 39/40; all other sets the same at every SNR; at 0 dB none but
  CCIRH 3/3 (frequency only, not averaged). The
  tolerances are unchanged (VDEW's and MODAT's 1 % are still the program's
  choice: their sources give none). The 116 readings of the 19 recordings,
  DTMF and two-tone unchanged (reported frequency errors differ by up to
  0.1 %), no calls from 120 s of noise; CPU of the tone detectors
  unchanged (540 s tape, all sets: 21.2 s both).
- A 16 min HF recording of 2009 (archive.org "Shortwave Snippets 3",
  public domain: number stations, SSB): its 40 Hz-spaced 100 ms tone
  groups (375..815 Hz) are XPA, a 17-tone MFSK numbers mode (10 Bd), not
  selective calling; its X06 call (02:54, '463125', six 333 ms tones of
  815..990 Hz, priyom.org) is an HF/SSB format this program does not read
  (parked). Without `-Y` nothing is
  reported (before the family rule and the 4 s limit on A: a 0.32 s
  pair as NEC D with Plectron's tones, and a 9.9 s + 2.4 s tone pair).
- Third search (2026-12-09, local only): a German fire brigade's radio
  alarm (feuerwehr-naisa.de, unsquelched FM hiss): BOS call '63890', Ruf
  (channel-busy tone), twice. A CCIR call with a 710 ms first tone
  (scanner.nu, 2006): '1305545', read by the Ericsson C700 set only (first
  tone 700 ms). Scheveningen Radio coast station (Wikimedia Commons, a
  1985 radio report): its tones 3.3 % low (the tape's speed): not read as
  it is; played 3.4 % faster, maritime call '14515' and four repetitions
  (sent five times; M.257 says twice), its tones then 120 ms.
- New tone sets (Motorola R-2600, IFR, Kenwood): each read at 20 dB in
  test_selcall_tone (ccirh 3 of 4 at 6 dB, ap369 2 of 4) and dialed, sent
  to IQ, received; beside the other sets the 19 recordings' 116 readings
  are unchanged (the new sets only add their names to them).
- sigidwiki DTMF clips of real encoders (all tones ~1.2 % low: the uploads
  look pitch-shifted): Motorola '1646347904' (250 ms rate) read
  '164634904' by libdtmf (`-Y dtmf`), whole with `--dtmf-min` (the 7 is
  in the signal: 260 ms, 841.8 + 1194.5 Hz, twist -3.4 dB, both groups
  30 dB above their other tones; libdtmf's high group ends at 1209 Hz); a
  "DTMF page" 50/50 read '*C#4D34**' (a tone scanner: '*C#4D3**'; the
  name's S00P0501P99 is no plain DTMF). Fast encoders (2026-12-09; each
  clip's tone bursts keyed by a 25 ms Hann window in their middle: Genave
  "superfast" 20/20 and 20/05 '1646347904', 25 ms bursts at the envelope,
  twist -3.5..-7.9 dB; Whelen 40/20 '461####333', 45..50 ms, twist
  -5..-9 dB): before, libdtmf with --dtmf-min 18 read Whelen '1##', the
  Genaves '1' and nothing (with --dtmf-min 10 '166390', '13646390',
  '61###333'). The short digits' detector with --dtmf-min 18: Whelen
  '461####333', the Genaves '1704', '13790'; with --dtmf-min 12: all three
  whole; the "DTMF page", Motorola and the 78 s DTMF file (codes such as
  '*006144378265', '#89042337744') read the same as with `-Y dtmf`
  alone. test_selcall_dtmf: the 16 keys as 20 ms digits 5 and 20 ms
  apart (-9 dB twist, -1.2 %, 20 dB SNR, --dtmf-min 12), 45 ms digits at
  -9 and +9 dB twist (+-1.2 %, 18), MaxTrac's timing (25), a key twice, a
  held key: all read; 20 ms digits with 25, 4 % off, -12 dB twist: none;
  at 10 dB SNR 8 of 10 calls of 20 ms digits whole, 10 of 10 of 45 ms;
  none from 120 s of noise; internal loopback of the 16 keys with 18 and
  10 read; the called radio (dtmf_hi, dtmf_lo IQ) opens on '1234', not
  '1235'. On all real recordings (8 kHz copies of the 19, and the 8 kHz
  tapes; DTMF IDs, a DTMF jamming tape, 'D' tones of a fire channel and
  speech), digits read by libdtmf with time_detect at --dtmf-min / by the
  new detector: 25 ms 244 / 300 (a fire channel's 'D' tones: 0 / 15, at
  18 ms 13 / 17), 18 ms 419 / 434, 10 ms 1238 / 706 (a siren tape 79 / 1, the
  coast station tape 26 / 1). `-Y dtmf` without `--dtmf-min` and the
  receiver without `-Y` were libdtmf then. The 10 dB twist on all 44 real
  recordings without `-Y`: no new digit from speech; Herkimer's '1011' now
  '10116' (a fifth digit at -7.1 dB twist, 125 ms after the fourth, as a
  tone scanner shows).
- One DTMF detector (2026-12-09): dtmfrx.c replaces libdtmf in every mode,
  shortest digit 30 ms. All 148 real recordings, libdtmf / dtmfrx 25 ms /
  dtmfrx 30 ms: without `-Y` 32 / 27 / 27 readings (Herkimer '040' now
  '0403', Whelen '461####333' now read, 6 false 3..5-digit bursts on a
  numbers-station tape gone, nothing else changed); with `-Y dtmf` single
  digits (the talk-off signature) 163 / 184 / 116, 2..3 digits 22 / 26 /
  20, 4 and more 31 / 30 / 29. At 30 ms every real ID and code still
  reads (Herkimer's IDs, TV cue tones '908#' '908*', Whelen, Motorola
  '1646347904', the EchoLink '1353#'); the fire channel's 'D' tones (25..30
  ms) need `--dtmf-min 25` (13 read; libdtmf read none). Offline, MaxTrac
  timing, 5 x 16 keys, at 25 and 30 ms: at the sent level and 20 dB under
  it all read down to 3 dB SNR (libdtmf: 4 of 5 at 6 dB, none whole at 3
  dB, 20 dB under), 25 dB under none (the level window); the called radio
  (dtmf_hi, dtmf_lo IQ) opens on '1234', not '1235'.
- sigidwiki 5-tone clips (CCIR, EEA, EIA, NATEL, ZVEI-2 ... '91672'): not
  off air (60..80 dB between tones, off-air ones 24..31 dB; no hiss above
  3.4 kHz; 0.0 % frequency error), maybe real equipment recorded from its
  output; origin not stated.
- More real recordings (second search, 2026-12-09; local only): 1750 Hz
  repeater bursts (Wikimedia Commons, DB0BHV 2016: 1750.0 Hz, 1.5 s and
  0.35 s merged to 1.90 s; a US video: 1736.1 Hz, 0.8 % low, 1.82 s): read
  as bursts. The EchoLink DTMF command '1353#' after it (manually keyed,
  digits 0.24..0.46 s, 0.7 s apart): read with `-Y dtmf`, not without
  (not a burst). Broadcast cue tones '908#', '908*' (Commons): read. US
  fire pages (freesound CC0 scanner tape, two Louisiana tapes): read (A
  cut short by the recordings reported with `-Y` only); long tones
  1153.4 Hz 4.2 and 7.4 s (Motorola group 6). A Minitor page heard through
  the pager (Wikipedia): A 1179.4 Hz, then the pager's own 2360 Hz alert
  cut B (948 Hz, 0.15 s): reported as 1179.4 + 2360.4 Hz. Off-air held
  DTMF keys (1980s tape over HF): single digits with `-Y dtmf`, nothing
  without. Without `-Y` two false readings were left on these, both gone
  now (2026-12-09). An EEA '21ADB' on the DTMF tape (170.7 s) was a slide
  from 1230 to 915 Hz in 0.25 s, through EEA's 1197, 1124,
  1055, 991, 930 Hz: each tone's frequency moved by 0.88..1.72 of the
  tolerance over its run (the same way in all); in the 591 readings of
  every set on all real recordings a tone moved at most 0.36, all tones of
  a reading the same way at most 0.04 (0.13 once the frequency is averaged
  over a window's length of steps, below). A reading whose tones all move the
  same way by 0.5 or more is dropped: it removed the '21ADB' (EEA,
  EEA-Tait) only (the 116 readings, DTMF, two-tone unchanged);
  test_selcall_tone: the slide read as '21ADB' before, no call now; the
  6 dB results of every set unchanged. (These moves were measured before
  the frequency was averaged over a window's length of steps, below; with
  it the tape's slide and the same slide made up are no longer read even
  without this rule, nor the NATEL tone below without its rule; but the
  slide upward (EEA 'BDA12') and one through ZVEI-1's digits in 1 s
  ('23456') are, and this rule drops them: test_selcall_tone. Without the
  same-tone rule the averaged detector still reads 11 readings of one tone
  in pieces on the real recordings, e.g. EIA '00000', DZVEI '11111'.) A
  NATEL '22222' on the
  EMT tape: it was a
  steady 707.3 Hz tone (the two-tone receiver's long tone of 2.66 s), NATEL
  digit 2 (697 Hz) +1.45 %, at the edge of the 1.5 % window: the
  measurement crossed the edge and cut it into five runs of digit 2, no E
  between them. The same symbol twice in a row now drops the sequence: of
  the 607 readings of every set on its own (as with `-Y`) over all real
  recordings it removed 15, each one tone in pieces ('22222', 'DDDDD',
  'FFFFF', '00000' ...), none a call; without `-Y` only the '22222' (the
  rest were dropped already); the 19 recordings' 116 readings, the DTMF
  and two-tone results unchanged.
  test_selcall_tone: a 707.2 Hz tone at 15 dB, 2.6 s, ten times through
  NATEL: read 4 times as '22222' before, none now.
  Before the rules above, without `-Y`: siren steps, a drifting tone pair,
  Morse/courtesy tones as long tones and the held key '555' were reported.
- Maritime: internal loopback of '121330016' read (code, VHF channel 16,
  repetition, channel again). A code sent twice and a 6 s all ships call
  at 10 dB SNR: code, repetition, all ships call (6.0 s). The all ships
  detector offline: 6 s read down to 3 dB SNR (4.8 s at 3 dB), none at
  0 dB; nothing from a CCIR call twice or 120 s of noise. `-Y m257` on the
  real recordings (off-air ZVEI, CCIR clips, two fire tapes, the DTMF
  jamming tape, a 1988 repeater tape, ~1.5 h): no all ships call; the
  CCIR clip's '91672' as a code with its repetitions. Pulse shaping
  (2026-12-09), measured on the TX IQ of '12133' and '121330016' (FM
  discriminator, its envelope): every pulse 100.00 ms between the half
  amplitude points, 3.00 ms apart, rise and decay 1.50 ms (10..90 %), the
  intervals 900.00 and 350.00 ms (before: the tones followed each other, a
  code one block of 500 ms); RX of that IQ: code, repetition, VHF channel
  16; internal loopback the same; '*' 5.2 s read as before.
- 5/6-tone paging (test_selcall_tone): every framing with and without
  the preamble and the X tone, an address with a repeat ('19956'), at 20
  and 6 dB: all read; internal loopback of each read as '197562' and
  '2197562'.
- Alert warbles on the US fire tapes (two tones alternating, one a set's
  repeat tone) read as 'FFFFFFFFF', 'FFFFF', 'DDDDD' (PDZVEI) and '2222222'
  (NATEL) without `-Y`: such readings (no digit, or one symbol over more
  than the set's call) are dropped; the 19 other recordings' 116 readings
  are unchanged.
- PDZVEI, CCITT, VDEW: the sigidwiki clips (generated, not off air) read
  as their set alone ('91672' for CCITT and VDEW); the CCIR clip 'A12345'
  also reads as PCCIR 'C12345' (PCCIR's C is CCIR's A).
- No calls from 600 s of white noise through all sets, nor from two
  recorded dispatch channels (speech, tones).
- Real recordings: an off-air ZVEI call (467.55 MHz, sigidwiki): 27 calls
  '12345' (the old BOS decoder: none, the tones were too weak for its level
  threshold and digit 1, 1060 Hz, below its band); a ZVEI-1 call with
  siren tone (Wikimedia Commons): '88022' twice (old: none); a CCIR
  baseband clip: 'A12345'.
- BOS: every function sent and received (ruf, the siren tones of both
  plans, a pair by frequencies); the recordings of 5-ton-folge's eight
  functions read (its ABC, Entwarnung and Katastrophe pairs by their
  frequencies). Noise ladder (5 seeds): call and function read in every
  run down to 3 dB CNR, none at 0 dB; 5-ton-folge's decoder read none
  already at 20 dB.
- A Wikimedia Commons recording ('Sirenenalarm', ZVEI-1 57253 with
  675+1240 Hz) is not read: its fifth tone is 105..135 ms long, and TR BOS
  B 5.1 forbids a receiver to take a tone over 90 ms (5-ton-folge did not
  read it either). The sigidwiki EURO clip repeats 5 tones without a gap
  (synthetic, no call).
- Two-tone (test_selcall_twotone): 19 pages of every format (plans B, C,
  GE, M, W, T, Y, MT, REACH with a group call, Quick Call I series A, Z
  with a group call), +-0.1 % frequency error, at 20, 10, 6 and 3 dB SNR,
  in both receiver modes: all read with their tones, but Reach fast
  (0.2 s tones) without `-Y` at 3 dB (they read under 0.18 s). Every page
  with a 1 kHz tone straight after B (speech, an alert): the page read
  first, in both modes. No page from 120 s
  of noise. Internal loopback of every format: read with its plan's call
  and its format. The 19 real recordings above (5-tone, BOS, dispatch
  speech): no two-tone report without `-Y` (before the strict mode: a
  dropout split one tone in two, and a 1.36 s tone of the C700 clip).
  A pager (`-Y qc2 --address 542`, FM IQ at 10 dB CNR): B544 does not
  open it, B542 does, 0.15 s into what follows; closes 3.0 s after the
  carrier ends. CPU (50 s recording, one core): two-tone alone 0.08 s
  (0.15 %), DTMF alone 0.06 s, one tone set (zvei1) 0.15 s, without `-Y`
  (22 sets, BOS, two-tone, DTMF) 1.84 s (3.7 %). With the four Kenwood
  sets the whole program without `-Y` on that recording (48 kHz input,
  user time, the same build with and without them, six runs each, the
  machine under load): 3.45 -> 3.86 s, +12 %.
- CPU, the tone sets' detector (2026-12-09; perf: 92 % of the time was
  the detector's per-step DFT): the rotation of each tone at each sample
  of the window is computed once at start (the same recursion), the
  windowed samples once per step, the tones summed in one pass over all
  16 slots (a constant count: vector code at -O2). The whole program
  without `-Y` on the 50 s recording (perf stat, 3 runs): 2.50 s -> 0.68 s
  task clock (3.7x), 26.7 -> 10.6 G instructions. Results bit-identical: every reading and frequency error on all
  recordings and the three test programs' output byte for byte.
- Two-tone, real recordings (13 US fire dispatch scanner tapes,
  archive.org, 2016-2020, and a Wikimedia Commons test page, Saline County
  KS 2011; ~6 h; local test only, the tapes are CC BY-ND): every page found
  by a separate tone scan is read with its two tones, about 80 pages, A
  0.9..1.1 s, B 3.0 s (one system 2.0 s), frequencies within 0.1 % of the
  tables (e.g. 1286.3 + 1123.0 Hz, groups 6/3 and 3/0; Plectron 992.0 +
  1598.0 Hz; GE A 803.1 + 682.9 Hz = GE030), 8 s long tones (349.0 Hz group
  1, 2363.0 Hz Plectron). One system (Herkimer NY, 14 pages) uses tones of
  no table read (603.3, 648.0, 916.1 Hz ...): read by frequency. A 0.24 s
  blip before a page took tone A's place (B came out as a long tone):
  fixed: when a third tone comes, a first tone under 0.35 of the second
  is dropped if the two fit no format's timing (A 1 s and B 3 s, 0.33,
  do: the first version of this fix dropped A when speech followed B at
  once, and the pager stayed shut; caught by a review, now in the test).
  Speech after a group call (2026-12-10): a dialed NEC L REACH 044 (3 s)
  through IQ, the sender's call audio right after it (osmocom's test
  music without `-c`), read as 2437 Hz 3.08 s + 350.6 Hz 0.16 s, no plan's
  call, with and without `-Y`; now the group call REACH044 in both. A
  first rule (second tone under 0.35 of the first) also changed pages on
  three real tapes (1.4 s + 0.34..0.6 s pairs, a 3 s tone + 0.3 s at a
  clip's end); with the 0.2 s rule all 148 recordings read as before
  (two-tone counts with and without `-Y`, 5-tone, DTMF).
  test_selcall_twotone: three group calls with 0.16 s of 350 Hz after
  them, strict and not (all six failed before).
  Without `-Y`: every page with both tones whole is kept, the alert beeps
  after them dropped; a page whose A the recording cut to 0.48 s
  (Corcoran CA) is reported only with a two-tone `-Y`; a B whose A the
  feed cut away (Erving MA, 1301 s) as a long tone (1232 Hz, Plectron). No
  report from the 19 non-two-tone recordings. A synthetic Commons page
  (code 415) with a gap over 0.6 s is not paired.
- Group calls (test_selcall_twotone): the documents' examples give their
  tones (METRO 1244 707.3 Hz, GENERAL 277 832.5 and 488 496.8 Hz as
  LBI-38653's 07 and 98, MET 0111 1513.5 Hz, B255 746.8 Hz and C111
  349.0 Hz with `--diagonal off`, REACH 044 2437.0 Hz; with the diagonal B111
  569.1 + 349.0, METRO 1244 979.9 + 707.3, GE 055 742.5 + 892.5 Hz; B465 is
  a page in either), each read at 20, 10, 6 and 3 dB SNR in both receiver
  modes as one tone of the format's group call length; groups 10 and 11
  have no diagonal (MET 0111 with `--diagonal on`: no call). Dialed, sent
  to IQ, received: METRO 1244 and B255 (`--diagonal off`) as 8.08 s long
  tones of 707.3 and 746.8 Hz with their group calls named; `--address
  1244` and `--address 465 --address 255` open on them; B465's page opens
  `465`, not `--address 255` alone. A 3 s tone alone is no qc2 group call
  (unit test); 8 kHz WAVs of 746.8 Hz alone to `-Y qc2 --diagonal off
  --address 255`: 3 s is reported as a long tone and does not open, 8 s
  opens. Through IQ, nec-l's 3 s group call 255 was read as a page of it
  and a 350 Hz 0.18 s tone: in the received audio a burst (about 350 Hz,
  0.5 rms against the tone's 0.21) begins 0.15 s after the tone and lasts
  to the IQ file's end; master does the same (nec-l REACH 044, 3 s of
  2437 Hz: the same audio, value for value, and the same reading): an
  existing behaviour of the IQ path after a page, not yet explained
  (parked). Without `-Y` the real recordings' long tones now
  name their group calls (1153.4 Hz 7.38 s: qc2, ge99 ...; E611 ...), the
  report counts of all two-tone recordings and the 19 recordings' 116
  readings are unchanged.
- TLE-79 Tables 9 and 14 (test_selcall_twotone): the guide's examples
  above give their tones; every call of the ten Metro-Page ROMs' prefixes
  00-19 (2000 per ROM) equals the paired plans' call, and every alternate
  plan's tone B group that of its code type (all 20 columns); B-ALT 355,
  W-ALT 699, MP-DU 0579 and 6425 read at 20..3 dB SNR in both modes.
  Dialed, sent to IQ, received: B-ALT 355 (1500.0 + 953.7 Hz), W-ALT 699
  (1600.1 + 1433.4 Hz), MP-DU 6425 (772.6 + 907.5 Hz, also GE425), MP-DU
  0533 (8.08 s of 651.9 Hz); each opens `--address` of its code. Report
  counts of all two-tone recordings and the 19 recordings' 116 readings
  unchanged.
- Subaudible (test_selcall_twotone): AZ 404 and MP-BW 7404 (67.0 + 69.3
  Hz), Z 290, Z 123, AZ 617, MP-DU 7613 (TLE-79 Fig. 4: 19/1 + 18/3 = 100.0
  + 131.8 Hz) give their tables' tones and are read with them at 20, 10,
  6 and 3 dB SNR (noise against the tone) at +-0.1 %, the tones at a
  quarter of voice of 300..3000 Hz through the whole page (Fig. 2's 1 and
  4 kHz deviation); no page from 120 s of that voice and noise. A call of
  the other band is no call: qc2 with Z 123, MP-DU 7613, AZ 404;
  subaudible with B 542, MP-DU 0579, REACH 044. Dialed,
  sent to IQ, received: AZ 404 (67.0 + 69.3 Hz), Z 123 (192.9 + 131.8),
  MP-DU 7613 (100.1 + 131.8), each opens `--address` of its code. On 114
  real recordings (8 kHz dirs) `-Y subaudible` reports no plan's call as a
  page; their CTCSS tones as long tones (e.g. 123.1, 114.8, 107.2 Hz), six
  of 6..8 s as group calls (107.2 Hz 7.86 s opens `--address 899`), and
  short low pairs (hum, speech: 0.16..0.5 s, "no plan's call"). Two-tone
  counts and the 19 recordings' readings unchanged.
- Kenwood sets (dzvei-kenwood, pdzvei-kenwood, zvei2-kenwood, kenwood):
  each read at 20 and 6 dB in test_selcall_tone (4 of 4); dialed, sent to
  IQ, received ('1A2CD', '1D2B3', '12C4D', '1A3B5'). Without `-Y` on all
  recordings (the 19, two-tone and the other dirs, ~6 h): the same 116
  readings, the new sets only add their names; no new reading.
- Dual addressing (test_selcall_tone): numbers and pages map both ways
  (12345 -> 12344 + X, 19759 -> 19758 + X, 219757 -> 2 19756 + X, even
  ones unchanged; an odd address with X is no dual page and stays as
  read; an odd one without X reads '123451'). A plain eia-paging page to
  19757 (no dual addressing) is read '197571' by a `--dual-address`
  receiver and does not open its `--address 19757`. Dialed, sent to IQ, received: eia-paging '19757' read '19757' and
  opens `--address 19757`, '19756' does not; ccir-paging `--preamble`
  '219757' opens `--address 219757`; the same page without
  `--dual-address` reads '2197562'.
- PTT-ID (test_selcall_tone): a call, 0.3 s, the ID (zvei1, ccir1, modat,
  eia) read as two calls at 20 and 10 dB.
- PTT-ID: dialed on the console, talked 2..7 s, hung up ('h'), sent to IQ,
  received (while the ID was also sent after the call, until it was
  dropped): ccir1 '12345' with the ID at both ends: '12345', '67890',
  '67890'; zvei1 at the end: '12345', then '67890', which opens `--address
  67890`; dtmf `--ani 5678` at the end: '1234', '5678' (opens `--address
  5678`); dtmf with the ID after the call too, 6 s of speech: '12345678'
  (call and ID within the 2.5 s reset), '5678'; with 3 s: one string
  '123456785678' - the reason the ID after the call was dropped. Now
  (trailing ID only): dtmf '1234' with `--ani 5678`, 6 s talk: '1234',
  '5678'; hung up 2 s after the call: '12345678' (within MaxTrac's 2.5 s
  reset, as such a decoder would read it too); ccir1 '12345' with `--ani
  67890`, 3 s: '12345', '67890'.
  Readings without `-Y` and two-tone counts unchanged.
- DTMF: internal loopback of all 16 keys read. Offline (libdtmf with these
  settings, MaxTrac timing, 5 x 16 keys): at the TX level all read down to
  3 dB SNR; at -20 dB level 4 of 5 at 6 dB, none complete at 3 dB; no
  digit from 120 s of noise. Real recordings without `-Y`: the Herkimer NY
  tape holds PTT-IDs (60-70 ms tones every 125 ms): '1011', '0403' twice,
  '040', '25516', '0540' read; before the burst rule speech gave single
  digits and pairs ('9#', '55', '99', '98') on three tapes, now none
  (all 19 + 25 recordings). Called radio (`-Y dtmf --address 1234`, FM IQ
  at 10 dB CNR, tones at 1.2 and at 0.3 kHz deviation each): '1235' does
  not open it, '1234' opens it at its last digit; it closes 3.0 s after
  the carrier ends.

## Limits

- The one real Ericsson recording (Wikimedia Commons, "repeater opening")
  also holds 3380, 3600 and 3820 Hz tones that are in no document read;
  its CCIR reading cannot be checked against it.
- Not yet done: REACH 5/6-tone (Midian only). Maritime: no real recording. 5/6-tone paging: no real
  recording.
- Two-tone: no real Quick Call I, Reach or 1750 Hz burst recording found
  yet; gaps over 0.6 s between A and B (Zetron's custom two-tone allows
  up to 10 s) split a page. Not done:
  Bramco and Ledex groups (only an equivalence table: they are Quick Call
  I's A, B, Z), GE's group and super group calls as dialed calls (no
  numbering found), Reach's own A-E plan (Midian; it differs from
  Zetron's), the Quick Call II transpond (acknowledge) tone.
- DTMF: the receiver needs each tone above -30 dB of the signal
  deviation (its level window; 24 dB under the sent tones); 20 dB under
  the sent tones it reads at 3 dB SNR, 25 dB under nothing. No real DTMF selcall (as
  opposed to PTT-ID) recording tested yet.
