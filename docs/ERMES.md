# ERMES

`ermes` is an ERMES paging network (ETS 300 133): batches locked to UTC, the
system information with the time and date, individual pages (tone, numeric,
alphanumeric), group calls, message numbers, urgent pages, alert types,
priorities, retransmission and long messages over several batches. One or
more channels (`-k`) form one network with one queue. With `-R` a channel
receives and decodes what is on its frequency ("Receiving").

Status: tested on air with an edition 1 pager, the NEC PA3E6-1A (2026-11-28).
What is covered and checked, and what is still open:
`docs/ERMES-COVERAGE.md` ("Open").

References below are to ETS 300 133-4 (air interface, edition 2, 1997) unless
another part is named.

The band: 169.4-169.8125 MHz is no longer a paging band in Europe. It is now
used by short-range devices, social alarms and hearing aids among them.
Transmit only what a pager on the desk needs: the lowest TX gain that works,
no antenna (a dummy load or an attenuator), the pager next to the
transmitter. Local regulations apply. (The note is kobby-ng's, README "Safety
and the law".)

## Running

```
ermes -k 9 --sdr-uhd --sdr-samplerate 960000 -s 48000 --sdr-tx-gain 50
```

Channel numbers are those of the 1997 edition, 1..16 (169.400 + n * 0.025
MHz). Pagers and documents of the 1992 edition count from 0: their channel 8
is `-k 9` (169.625 MHz).

The network identity defaults to zone 2, country 1, operator 2, paging area 0:
the factory setting of NEC ERMES pagers. A pager locks only to its home
network (`--zone`, `--country`, `--operator`, `--pa`).

Pages come from the FIFO (`--fifo`), a file (`--fifo-file`) or `--page`, one
per line, as flex and pocsag:

```
address,type,options,message
nec-C63900,alpha,priority=1 urgent=1,Call home
```

`ermes -h` lists all options. The type defaults to tone (`-y`), and a tone
page drops its text: give `alpha` or `numeric` for a page with text.

Options can also go in `~/.osmocom/analog/ermes.conf`, one per line, as for
the other programs.

### Real-time priority

At the start the program logs its priority, for example `Radio priority (SDR): normal - the process may not raise it ...`. Below real-time, grant the right once:

```
sudo groupadd usrp; sudo usermod -aG usrp $USER     # then log in again
```

UHD's `/etc/security/limits.d/uhd.conf` gives the group `usrp` rtprio 99. Without UHD installed, add `@usrp - rtprio 20` to `/etc/security/limits.d/osmocom-analog.conf`. The other way is `sudo setcap cap_sys_nice+ep $(which ermes)`, again after every build.

Why it matters: the TX buffer is about 48 ms. On 2026-11-28, other load on the PC stalled the main loop for 82 ms, the TX underran, and the NEC missed a group call. With real-time priority, a loaded PC ran as an idle one does. `--sdr-realtime off` turns it off. The details, the measurements and what each thread gets are in `docs/SDR-BACKEND.md`, "Real-time priority".

## Paging a pager: the short way

1. Find the pager's address: the code on its label (NEC: `CODE C63900`).
2. Find its channel: the frequency it is programmed for (see Channels). A
   pager programmed for "channel 8" in the 1992 numbering is `-k 9`.
3. Find its home network: zone, country, operator. NEC pagers leave the
   factory with 2-1-2, the default here.
4. Start the network and wait until the pager shows the network lock.
5. Send a page:

```
echo 'nec-C63900,alpha,,Hello' > $XDG_RUNTIME_DIR/osmocom/ermes_msg_send
```

If the pager does not lock, the network or the channel is wrong, or its FSN
is not carried (see Several channels).

## Addresses

A pager is called by its 22-bit local address (ETS 300 133-4 §3.1). The
address can be given three ways; all three below are the same pager:

| Form          | Example      | Meaning                                    |
|---------------|--------------|--------------------------------------------|
| decimal       | `3247680`    | the local address, 0..4194303              |
| hex           | `0x318E40`   | the local address, 0x0..0x3FFFFF           |
| NEC label     | `nec-C63900` | NEC "Tokyo hex": the local address * 4     |

NEC pagers show and program the address in "Tokyo hex", the local address
shifted left by two bits. The code on the label is this value. A `nec-` code
must be a multiple of 4 (its two lowest bits zero) and at most `FFFFFC`:
`nec-C63901` is refused.

A decimal address may have leading zeros (`0000083` is 83, as the console
dials 7 digits); hex needs `0x`.

The parts of a local address:

| Bits | Part            | What it does                                      |
|------|-----------------|---------------------------------------------------|
| 18   | initial address | sent in the address partition of the batch (§5.4) |
| 4    | batch type      | the lowest 4 bits, 0..15 = batch A..P             |

The pager wakes only in its own batch (§4.1): its initial address is sent
only there. The message header then carries the full 22-bit local address
(§5.5.1 Fig.10).

The radio identity code (RIC, §3.1 Fig.1) is the full identity of a receiver,
35 bits: zone (3), country (7), operator (3), initial address (18), batch
number (4). It is never sent as one word: zone, country and operator are
the network (system information), the initial address goes in the address
partition, the batch number is the batch the page is sent in.

Worked example, the NEC label `C63900`, computed by the program
(`ermes_parse_address`, `ermes_print_address`):

| Step                              | Value                                  |
|-----------------------------------|----------------------------------------|
| label (Tokyo hex)                 | `C63900`                               |
| local address = label / 4         | `0x318E40` = 3247680                   |
| batch = lowest 4 bits             | `0x0` = batch A                        |
| initial address = upper 18 bits   | `0x318E4` = 202980                     |
| RIC with network 2-1-2            | `010 0000001 010 110001100011100100 0000` |

The log shows every address as `0x318E40 (NEC C63900), batch A`.

## Network

The network identity is sent in every batch (§5.3.1, Fig.5). A pager locks
only to its home network: the zone, country and operator it was programmed
with must match.

| Option       | Bits | Range | Default | Sent in                               |
|--------------|------|-------|---------|---------------------------------------|
| `--zone`     | 3    | 0..7  | 2       | SSI type 0000 (zone/hour/date)        |
| `--country`  | 7    | 0..127| 1       | system information, every batch       |
| `--operator` | 3    | 0..7  | 2       | system information, every batch       |
| `--pa`       | 6    | 0..63 | 0       | system information (paging area)      |
| `--fsi`      | 5    | 0..30 | 30 (one channel) | system information (see Several channels) |
| `--bai`      | 1    | 0..1  | 0       | system information: border area indicator (Table 3, §9.3), 1 = a border area |

Zone and country together are the 3-digit country number of ITU-T E.212
annex A: the first digit is the zone, the last two the country (§5.3.1.1).
The defaults, 2-1-2 and paging area 0, are the factory setting of NEC ERMES
pagers, so a pager as delivered locks without options. The values may be
given in decimal or 0x hex.

The border area indicator (BAI) is the paging area's, the same in every
batch (`--bai`); what a receiver does with it is §9.3, and a locking
receiver locks to a channel only with BAI 0 in all subsequences (§9.5.2
p.31), so with 1 it acts as a non-locking one. The external
traffic indicator (ETI, §9.4) is 1 in a batch with a visitor's initial
address (see Visiting receivers), else 0.

Observed with an NEC PA3E6-1A: no lock with country 4 (2-4-2), lock with its
home 2-1-2 (again on air 2026-11-28: lock, and the lock check page arrived).
With `--bai 1` (on air 2026-11-28, F2) it did not lock and took no pages:
edition 1's rule, "When BAI=1 home receivers should not lock to this
channel" (-4 ed.1 §10.3 p.27). Keep `--bai 0` (the default) for it.

## Channels

Channels are numbered as in the 1997 edition (§8.2): channel n is
169.400 + n * 0.025 MHz, n = 1..16. The 1992 edition and early pagers count
from 0 at 169.425 MHz: their channel n is `-k n+1` here. `ermes -k list`
prints the table.

The batches are shifted from channel to channel (§4.1 Fig.3), so the time
slot of a batch type depends on the channel. The program does this.

| `-k` | Frequency (MHz) | 1992 number | First batch in a subsequence |
|------|-----------------|-------------|------------------------------|
| 1    | 169.425         | 0           | A                            |
| 2    | 169.450         | 1           | B                            |
| 3    | 169.475         | 2           | P                            |
| 4    | 169.500         | 3           | C                            |
| 5    | 169.525         | 4           | O                            |
| 6    | 169.550         | 5           | D                            |
| 7    | 169.575         | 6           | N                            |
| 8    | 169.600         | 7           | E                            |
| 9    | 169.625         | 8           | M                            |
| 10   | 169.650         | 9           | F                            |
| 11   | 169.675         | 10          | L                            |
| 12   | 169.700         | 11          | G                            |
| 13   | 169.725         | 12          | K                            |
| 14   | 169.750         | 13          | H                            |
| 15   | 169.775         | 14          | J                            |
| 16   | 169.800         | 15          | I                            |

Observed: the NEC PA3E6-1A with home channel 8 received on 169.625 MHz
(`-k 9`), not on 169.600 MHz (`-k 8`).

## Sending messages

Pages come from four sources:

| Source             | How                                                        |
|--------------------|------------------------------------------------------------|
| FIFO               | a named pipe, `$XDG_RUNTIME_DIR/osmocom/ermes_msg_send` by default (`--fifo <path>`); write one line per page |
| `--fifo-file <f>`  | the lines of a file instead of the FIFO; the program ends when all are sent |
| `--page <line>`    | one page, queued `--page-delay` seconds after start (default 30), so the pager can find the channel first; up to 16 |
| call control       | the console (type the 7-digit local address, then `d`) or the Osmo-CC socket (`-o`) |

A line has four fields, separated by commas:

```
address,type,options,message
```

- `address`: as in Addresses (`3247680`, `0x318E40`, `nec-C63900`).
- `type`: `tone`, `numeric` or `alpha` (or `t`, `n`, `a`): edition 1
  payloads, safe for every pager; `numeric2` or `alpha2`: the same message
  with edition 2 payloads, only with `--network-version` and to receivers
  with `edition=2` in the book
  (see Editions 1 and 2). Empty: `-y`.
  Two more types are commands, not pages: `lastnum` (the latest message
  number again, see Message numbers) and `book` (change the receiver's book
  entry, see Subscriber book).
- `options`: space-separated `key=value` pairs, may be empty.
- `message`: the rest of the line, commas included. Missing: `-M`.

Only the address is required. Empty lines are skipped.

Options of a line, and the command-line option that sets the default for
lines without them:

| Key                   | Range | Default | Command line                 | What it does |
|-----------------------|-------|---------|------------------------------|--------------|
| `priority`            | 1..3  | 2       | `--priority`                 | queue order: 1 before 2 before 3, arrival order within one priority (ETS 300 133-2 §4.3.2); nothing on the air |
| `urgent`              | 0..1  | 0       | `--urgent` (sets 1)          | urgent message indicator, UMI (§5.5.1.1 Table 9) |
| `alert`               | 0..7  | 0       | `--alert`                    | alert type (Table 9); what each type sounds like is up to the pager |
| `charset`             | a codepage name | `--charset` | `--charset`       | codepage of an alphanumeric message (see Codepages; `alpha`, `alpha2` only, an optional set of the standard **(ed.2)** `alpha2` only) |
| `retransmit`          | 0..15 | 0       | `--retransmit`               | times the page is sent again after the first, with the same number (ETS 300 133-2 §4.3.1.3.1) |
| `retransmit_window`   | 1..3600 | 300   | `--retransmit-window`        | seconds from the first to the last transmission; the repeats are spread evenly over it (ETS 300 133-2 §4.3.1.3.1, default 5 min) |
| `cycle`               | 0..59 | any     | -                            | only in this cycle (minute of the hour); refused if the receiver does not listen in it (its HNL/ENL, -4 §11.4) |
| `ssn`                 | 0..4  | any     | -                            | only in this subsequence of a cycle |
| `last`                | 0..1  | 0       | -                            | 1: the message goes last in its batch, behind messages to higher local addresses (the standard sets no order, §5.5; a receiver that stops searching at a higher address misses it - the NEC PA3E6-1A did); a batch-wide placement key: several `last=1` pages to different receivers share the end of a batch, ascending among themselves; nothing more to that receiver after it in the batch |
| `at`                  | HH:MM[:SS] | now | -                            | deferred delivery (ETS 300 133-3 §6.1.2.7): not before this local time of the network clock (the next one, today or tomorrow); the number is given when it is sent; not with `priority=1` (refused: "priority 1 service cannot be activated", ETS 300 133-2 §4.3.6.2 p.32), a book priority 1 becomes 2 |
| `submessage`          | 0..1023 | 0     | `--submessage`               | a longer text is sent as a long message in submessages of this many characters (see Long messages: `alpha`/`numeric` in the form of edition 1, `alpha2`/`numeric2` in that of edition 2), only to receivers with `long=1` in the book (to others `submessage=` is refused and `--submessage` does not apply); 0 = off |
| `opid`                | zone-country-operator | none | -              | the page is for a visiting receiver of that home operator (see Visiting receivers) |

`cycle`, `ssn`, `last` and `at` are for individual pages (a group call
refuses them). Tested on air 2026-11-28 with the NEC PA3E6-1A (F1): `last=1`,
`ssn=` and `at=` worked as described. Not offered as keys: the RSVD bits (the standard: "set to a
default value of zero and not used to convey information", -4 p.9), the
initial address in another batch than the receiver's own (§4.1), and BAI,
which belongs to the batch, not to a page (`--bai`).

Other command-line defaults: `-y` the type (default tone), `-M` the text
(default empty). A command-line default applies to every page that does not
set the key itself, whatever its type.

A line with an error (bad address, type, option or a character without a
code) is not queued; the log says why.

Examples:

```
nec-C63900,alpha,,Call home
nec-C63900,numeric,,0123 456-789
nec-C63900,tone
nec-C63900,tone,urgent=1 alert=3
0x318E40,alpha,priority=1 urgent=1,Meeting at 10, room 2
3247680,alpha,retransmit=2 retransmit_window=60,Sent three times within a minute, one number
```

Write to the FIFO from a shell:

```
echo 'nec-C63900,alpha,,Hello' > $XDG_RUNTIME_DIR/osmocom/ermes_msg_send
```

or put the lines in a file and run with `--fifo-file pages.txt`.

Call control: the console dials exactly 7 digits, the local address in
decimal; it pages with type `-y` and the text `-M`. Addresses below 1000000
are dialled with leading zeros (`0000083`). Over the Osmo-CC socket the
called number is the address and the caller ID, if any, is the text.

### Message numbers

Every page to an address gets the next message number, 1..31, then 1 again
(ETS 300 133-2 §4.3.1.3; §5.5.1 Table 8). The pager checks the sequence and
reports a missing number. The number is given when the page is first sent,
not when it is queued: the numbers of an address go up on the air whatever
the priorities. A retransmission keeps its number. The last number of every
address is kept in the subscriber book across runs. **(ed.2)** A receiver
with `numbering=0` in the book (and `edition=2`, on a network with
`--network-version`) has its numbering deactivated: everything to it
carries the dummy number 00000 (-4 Table 8 p.19), and it gets no lastnum.

`nec-C63900,lastnum` sends the receiver its latest message number again: a
header only, AII 1, AIT 100, AIN 0001 (ETS 300 133-2 §4.3.1.3.3, -4 Table
15), taking no number. The pager compares it with the number of its last
correct message and reports the ones it missed. One receiver, no
`retransmit`; a receiver that never got a message has no number to repeat
(refused). Observed with the NEC PA3E6-1A: its last message was 3, the book
was set to 5, `lastnum` sent 5, and it showed "missing 04-05". On air
2026-11-28 its numbers ran 1..31 and wrapped to 1.

Automatic: a receiver with `lastnum=1` in the book gets the same `lastnum`
page from the network by itself (ETS 300 133-2 §4.3.1.3.3 p.20, an optional
service "assumed to take place during low traffic time"; -3 §6.1.3.12 p.41:
a flag in the receiver's record, interval and low traffic set by the
operator; -3 Table E.8 Note 6 p.247: not for group calls). Ours: low
traffic = the room a batch has spare. Each batch is made of the real
traffic first, as always (pages, group call stages, run-on messages, PAD);
then, as filler, a lastnum goes in for each receiver that is due and fits:

- due: `lastnum=1`, a number given ("only when the message number is
  provided"), and `--lastnum-interval` seconds (default 3600, 60..86400)
  since its last page or lastnum (counted from the start for one not paged
  since);
- this batch is its batch type, on a channel of its frequency subset, in a
  cycle it listens in (HNL/ENL): the same checks as its pages;
- it fits: its initial address must not cost a codeblock (-4 Table 1 p.13:
  one more initial address replaces an APT, free while J > 1; with J = 1, at
  4, 13, ... initial addresses, it would take a codeblock: no), and its
  header (with the OPID for a visitor) and delimiter must fit in the free
  codewords of the message partition;
- also in a batch with a group call's stages (stage 2 and 3 are messages of
  the individual form, -4 §10.3 p.32) and in a batch that would get a PAD
  (a stage 2 or 3, or the rest of a message, with no initial address): the
  lastnum's initial address takes the PAD's place - the PAD only occupies
  the address partition (-5 §7.1.2 Fig.4 p.17 has PADs next to a real
  initial address), a real one does the same; not when a message runs on
  into the next batch or a page did not fit;
- never to a member of a group call from the call's start until its text is
  sent (-3 Table E.8 Note 6 p.247: not for group calls): it is dropped, not
  kept pending - the pointer carries a number and starts the interval
  again; never to a common temporary address.

Several may go in one batch, the longest overdue first; on the air they
take their places as any message (initial addresses descending, messages
ascending, a `last=1` page still last). One that does not fit stays
pending; `--lastnum-ttl` seconds (default 600, 10..86400) after its first
chance (a batch it could have gone in) it is dropped with one log line and
tried again after the next interval. A page to the receiver waiting (also a
retransmission waiting for its time, or a group call it is in) cancels it:
the page carries the number; a page held by `at=`, `cycle=` or `ssn=` does
not. The log says `Automatic lastnum sent to ...` (or `... dropped`).

Observed with the NEC PA3E6-1A (on air 2026-11-28, N4): the automatic
lastnum works; a gap it reveals is reported by the pager as missing
numbers, with no message shown for the lastnum itself.

### Messages over several batches

(This is §10.5, one message continued; for the long-message procedure of
§10.4 see Long messages below.) A message holds up to the network's maximum
(Message length, below: 9000 alphanumeric characters, 16000 digits, 65535
bits of transparent data by default). When it does not fit in its batch, it runs on into the
next batches, right after their address partition (§10.5). One batch in time
slots 0..14 holds about 359 alphanumeric characters, the long last slot 451
(computed by the batch builder, one address in the batch).

Observed with the NEC PA3E6-1A: 500 characters over two batches and 1000
characters over three arrived whole.

### Long messages

A long message (ETS 300 133-4 §10.4 p.33-34) is a message split into
submessages, each sent as a message of its own: initially addressed in a
batch of the receiver's type, with the same message number, and a link
counter in its AIF, the bits of the message still to be sent (§5.5.1.2.1
p.20: AII 1; AIN = urgent and alert type; AIF = category 2 bits, link
counter 16 bits, with a character set 5 bits and 2 reserved). The AIT
depends on the edition:

| Type | Form | AIT | Source |
|---|---|---|---|
| `alpha`, `numeric` | edition 1 | 001 in every submessage, the first included | -4 ed.1 §6.5.1.2.1 p.18, §11.4 p.30-31 (the same 10000 bit example, AIT 001 three times, the same AIF) |
| `alpha2`, `numeric2` | edition 2 | 000 the first, 001 the others; 110 / 101 with an optional character set | -4 ed.2 Table 10 p.20, §10.4 p.33-34 |

The link counter is the same in both (ed.1 p.30: "the number of bits of the
message that remain to be transmitted"). On the NEC PA3E6-1A (edition 1, on
air 2026-11-28) the edition 2 form lost its first part (AIT 000 is reserved
in edition 1) and every AIT 001 part showed as a message of its own; the
edition 1 form (test E1, the same day) showed the same: each part a message
of its own. The NEC does not handle long messages at all - in either form.
That is allowed: a receiver "may be capable of handling long messages"
(ETS 300 133-5 §6.5.1 p.16), it need not be. So long messages go only to
receivers with `long=1` in the book (see below). An alphanumeric submessage ends with EOM and its fill; a numeric
one ends on a codeword without filler, except the last (§5.5.4 p.23). The
receiver counts the bits (no EOM, no fill): zero left and the first
submessage seen = complete.

How a network splits is the operator's choice (ETS 300 133-3 p.175), so it
is off by default. `submessage=<n>` on a line (or `--submessage <n>` for
lines without it) sends a numeric or alphanumeric message longer than `n`
characters as a long message, in parts of `n` characters (numeric: digits,
rounded down to a multiple of 9 = two codewords) - only to a receiver with
`long=1` in the book (default 0, also for one not in the book):

- `long=1`: long messages as above (`alpha`, `numeric`: the edition 1
  form; `alpha2`, `numeric2`: the edition 2 form, with `--network-version`).
- `long=0`: never a long message. The text goes as one message, run on
  over the batches (§10.5; into the next subsequence when it starts late,
  §10.6 p.34: "the same procedure ... may be used" for adjacent ones), up to
  the network's maximum, or the receiver's `maxlen`. `--submessage`
  does not apply to it; `submessage=` on its line is refused ("does not
  handle long messages ... submessage= refused"). A longer text is refused
  as too long, with the limit: "Messages longer than the maximum message
  length that a specific receiver can accept shall not be delivered. The
  calling party shall be informed that the message is too long" (ETS 300
  133-2 §4.2.2-4.2.3 p.12). The calling party here is the log (the FIFO
  has no way back).
- A group call is never a long message: its text goes once to the common
  temporary address with the dummy number 00000 (§10.3 p.32), and the
  members search for it only 12 s (§10.8.2), while submessages are minutes
  apart and the long message procedure ties them by their message number
  (§10.4). `--submessage` leaves a group call's text whole (run on);
  `submessage=` on a group line is refused. So no member is left out for
  `long=0`.

#### Message length

"The maximum message length that the ERMES system can support is 16 000
numeric characters" / "9 000 alphanumeric characters"; "The network operators
shall provide for a maximum message length between 20 and 16 000" / "between
400 and 9 000" (-2 §4.2.2-4.2.3 p.12); transparent data up to the link
counter's 65535 bits (-4 §10.4 p.33; -2 §4.2.4 p.13: "64 kbits"). The
network's maximum: `--max-alpha 400..9000`, `--max-numeric 20..16000`,
`--max-transparent 1..65535`, the system maximum by default; a longer message
is refused with the limit ("not queued"). It holds for one message run on
over the batches and for the whole of a long message alike. A receiver's
own smaller limit is `maxlen=` in the book.

One batch takes about 359 alphanumeric characters (the last slot 451): 9000
characters run on over about 25 batches, more than a subsequence (§10.6:
continued into the next one right away). Checked file to file (2026-12-08):
9000 characters, 16000 digits and 65532 bits of transparent data were sent
and decoded whole (3503, 3558 and 3643 codewords over 25-26 batches), and the
scheduler (scenario maxlen) runs them with a long message of 9000 characters
and a page between within its time budget. The NEC PA3E6-1A took 500 and
1000 characters whole; kobby-ng's PA3E6-1B took 1000, and 3300 sent four
times overflowed its memory (NEC pagers: what kobby-ng found). The monitor
logs a received text longer than about 3500 bytes in parts ("part 1 of about
3"): the log cuts a line at about 4 KiB.

#### Submessages

One submessage goes in each batch of the receiver's type, that is every 12 s in the cycles it
listens to. §10.4 p.33 asks only that they are "sent in order" and "all
shall have the same message number", each "treated in the same way as a
message": other messages to the receiver go between them with their own
numbers (n, n+1, n), also a group call's entries. Not tried on a pager: the
NEC PA3E6-1A handles no long messages (long=0), so it can't show it;
`--long-exclusive` is the fallback for a long=1 receiver that can't take it:
while a long message is under way its receiver gets nothing else (its pages
wait, a group call gets it only after the last submessage, if in time). Our
decoder counts a long message's number once, at its first submessage. The
standard's limit between two submessages, the
receiver's active-cycle period plus one minute (§10.4 p.34), is kept: when
the chance after the next one for the next submessage (its receiver's batch in an
active cycle, and in the message's `cycle=`/`ssn=` if given) would be too late,
it is due one chance early and goes in this batch ahead of the new pages
of every priority (only a rest running on and the group entries come before
it; group entries with time to spare wait for it); its last chance is kept
free: no new message runs on into it beyond the room it needs, and a group
text that would run on into it waits a batch if it can; an error is still
logged if the limit is ever exceeded. Not with `retransmit` and not for group calls
(refused). With `cycle=` each submessage waits for that cycle, so they are an
hour apart: refused unless the receiver listens in one cycle an hour (HNL/ENL 5
where the hour has one active cycle for it; `ssn=` is fine). The whole long
message keeps to the network's maximum (Message length).

```
0x123450,alpha,submessage=40,A text of 120 characters goes in three submessages of 40 ...
```

(with `0x123450 long=1` in the book; not to the NEC, which shows each part
as a message of its own).

The receiver puts the submessages together per receiver and message
number: several long messages to one receiver may be under way at once,
their submessages alternating (on air 2026-11-28, test L1: an alphanumeric
long message number 11 and a numeric one number 12 to the same pager, in the
edition 2 form; the decoder of then, one at a time per receiver, reported
both INCOMPLETE), and a message of another number ends none of them; up to 8
are put together at a time (one more ends the oldest, INCOMPLETE "too many
long messages at once"). It logs the whole message once more as `long
message of N submessages, B bits; complete`, or INCOMPLETE with why: one in
between not received (its link counter does not follow on; `<..>` where it
is missing), a new message of the same number before the end (a new first
submessage, or a link counter higher than the bits left), the first of a
message with an optional set (AIT 110) not received, or no further
submessage in 61 min (the longest active-cycle period, HNL/ENL 5, plus one
minute; the receiver does not know the pager's HNL). Both forms are decoded, always: an AIT 000
or 110 part begins an edition 2 message; an AIT 001 part continues the one
of its receiver and number under way, else it begins one in the edition 1
form (logged `edition 1 form (AIT 001 in all)`). The one case the two can't
be told apart: an edition 2 message whose first part (AIT 000) was lost
shows as a complete edition 1 message from its second part on.
PDW does not decode long messages (it shows the AIF as text).

### Several messages to one pager

The standard allows any number of messages to one receiver in a batch, one
initial address each (§10.2); a batch has room for about 35 tone pages or 15
short texts. The network sends as many to the same receiver in one batch as
fit, numbered in order; the rest follow in its next batches, 12 s apart.
Observed with the NEC PA3E6-1A: 4 in one batch all arrived.

### Group calls

One message to several pagers, as flex (a space-separated address list):

```
tempgroup:nec-C63900 0x00001C 0x000127,alpha,,Meeting at 10
```

The message is sent once per channel (ETS 300 133-4 §10.3 p.32), in three
stages:

1. each member's initial address alone, in its own batch; a group member then
   searches "in subsequent batches" (§10.3), unlike an individual call, which
   also looks in the current one (§10.2);
2. in a later batch (the next one if it can), a short header to it: its own
   next message number and a pointer (CTAP 0..15) to a common temporary
   address (CTA, eighteen ones and the pointer);
3. after the last pointer on that channel, in a later batch, the text once to
   the CTA, with message number 0, ended as any message; every member files it
   under the number it was given.

With `--group-fig16` stage 2 goes with stage 1: the pointer with the member's
initial address in its own batch, as the receiver test of group calls has it
(ETS 300 133-5 §7.8 Fig.16), and the text in a batch after the last member.
Observed with the NEC PA3E6-1A: the group text arrived with both layouts.

**Pointers.** The 16 CTAPs are one table for the network. A call takes a
free one when it starts and keeps it on every channel that carries its
members: "All receivers of a group shall receive the same CTA", "used ...
only for a single group call" (§10.3). It is free again from the 16th batch
after the start of the batch with the last member's initial address (the last
one that got it): "Further group messages re-using the same CTAP should not be
started within 12 seconds of the transmission of the beginning of the batch
containing the initial address of the last member of the previous group"
(§10.8.2 p.35; no earlier reallocation here). With all 16 in use a call
waits. So up to 16 calls run at once, on one channel or several. Each CTAP
goes free, addressing (pointers or a text to send), message (a text runs on),
hold (all texts out, the members may still search), free; the log shows every
change with its time slot.

**The 12 s.** The members search 12 s from the start of the batch with their
initial address (§10.8.2), counted in batches: 16 batches are a subsequence,
exactly 12 s (batch P is longer than the others, but any 16 in a row hold
each type once). A message for a member (its pointer, the text) must begin in
one of the 15 batches after its initial address's batch (+16 begins at 12 s:
too late); the text on a channel within 15 batches of the first initial
address there. A call starts at a time slot from which its stages fit that
way; a group whose members' batch types are spread over more than 14 batches
in a row is refused (split it). For one pager in batch A: A, B, C. Members in
A and N: the text goes at +15 from A, the last batch the A member still
searches.

**Channels.** Each member is bound at the start to the channel that
carries its FSN; its stages go there, and the text once on each channel
with members. A member no channel carries, or with several channels one
without `fsn=` in the book, is left out with a notice, the call goes to the
others (ETS 300 133-2 p.25). A submessage of a long message at its last
chance before its spacing limit and a group entry compete for room by
earliest deadline: an entry that can still go in the next batch within its
+15 waits for it, an initial address or an entry at its last chance stays
ahead. In the batch where a call's text goes out (or its rest ends) nothing
of the call follows on that channel, so no room is kept for it: another
message may run on there. At most 32 members (a limit of this
program, not of the standard); `retransmit=` is refused for group calls.

**With other traffic.** Other messages go on during calls, as in the
standard's example (-4 §10.3 Fig.21 p.33: the stages in batches F, I, K of a
channel in use). A batch takes: the rest of a message running on from the
batch before (§10.5: what has started finishes first), then the group entries
(the older call first), then the pages to other receivers by priority in the
room left, then the automatic lastnums in what is still spare. Only a rest
already running comes before the group entries; no new message gets ahead
of them. A call starts only when the stages of all calls on each of its
channels fit in one batch even in the worst case (ours, on top of the
standard; a text too long for one batch runs on and is alone on its channel).
A call may start while the rest of another message is running on: an initial
address that does not fit behind it waits, and the members' window starts
with the first initial address on the air. A page that does not fit waits
for a later batch; a new message to another receiver may run on into the
next batch while a call is on, but only with a rest short enough that the
next batch keeps room for the group entries due in it - the initial
addresses of free members of its type listening then, the pointers of members
already addressed, the text once its last pointer is out - and for a
submessage whose last chance it is (a rest comes first in a batch and could
push a pointer or text past +15); a longer one waits, in that batch only; a
member with open entries never runs on. No room is kept ahead for entries
that are not due in the next batch.

**Members.** When a call starts its members take no new messages; whatever
is already running to them finishes; then they get only their group entries.
From the call's start until the batch after the one where the text has gone
out on its channel (also when it runs on) a member gets no other page and no
automatic lastnum (dropped; the pointer carries a number). A receiver is in
one call at a time: in a second call it waits for the first. A call starts
(claims its CTAP) when at least one member is free and awake (its next batch
is in a cycle it listens in, HNL/ENL); a member busy or asleep then (the rest of a message
to it running on, an earlier call's entries, an earlier waiting call; with
`--long-exclusive` also its long message) gets its initial address and
pointer when it is free, if its pointer and then the text can still begin by
+15 on its channel; otherwise it is dropped from the call with one log line
("bad luck"), no other try, the call goes on for the others (user decision,
best effort). A long message under way to a member goes on between the
entries (see Long messages).

On the air the messages stay in ascending local address (see Order of
messages): a member's pointer goes among the others by its own address, the
texts to the CTAs (eighteen ones and the pointer: the highest) after all of
them, by CTAP, before only a `last=1` page. A member searching for its address
or the CTA stops only at a higher one, so it reaches both; that this holds for
the NEC PA3E6-1A was tested on air 2026-11-28: a group text with other
messages in its stage batches (G5) and two group calls back to back (G6)
arrived. (A first G5 run was missed through a TX underrun under build load,
see Real-time priority.)

A batch that carries a pointer (stage 2), the text (stage 3) or the rest of a
long message continued from the batch before (§10.5) has no initial address
of its own; when no other initial address is in the batch (a page or an
automatic lastnum to another receiver), it gets a PAD in
its address partition: the group initial address, eighteen ones, the highest
of all and nobody's own. The receiver test of group calls has these batches
occupied the same way (ETS 300 133-5 §7.8 Fig.16, TBR 7 §8.15: "PAD: an
initial address, higher than the receiver under test, used to occupy start
of address partition"). Receivers skip a batch whose address partition holds
no initial address: without the PAD the NEC PA3E6-1A lost the end of longer
group texts (or all of them) and then missed its own pages for minutes, and
PDW's decoder showed no group message at all. With it both get the full text
(tested with 40 and 70 characters, one and two members).

### Remote programming

"Suitably equipped receivers may be remotely programmed via the air
interface" (-4 §10.7 p.34): type `remote`, the message says what to change
(-4 §5.5.1.2.2 Tables 12-14 p.21):

```
0x318E40,remote,,ia add 0x0C639              another initial address (Table 12 AIN 0001)
0x318E40,remote,,pa add 17                   a paging area (AIN 0010)
0x318E40,remote,,opid add 2-8-3              an associated operator (AIN 0100)
0x318E40,remote,,home replace 10101 2        subsequence set at home: SM, HNL (AIN 1000)
0x318E40,remote,opid=2-1-3,away replace 01000 1   outside the home network: SM, ENL (AIN 0111)
0x318E40,remote,,ia remove 0x0C639           F 01: remove
0x318E40,remote,,ia default                  F 10: restore the defaults
```

- The function F (Table 13): `add` (F 00; for the subsequence sets
  `replace`, note 1 - `add` is taken there too), `remove` (F 01),
  `default` (F 10).
- `ia` and `pa` are sent with a zone, country and operator: ours unless
  given after the value (`pa add 17 2-8-3`). An ed.2 receiver ignores
  them (Table 14 note 1); in ed.1 they are part of the RIC added (p.19).
- The initial address is the 18 bits (0..0x3FFFE; all ones is the common
  temporary address, refused). The receiver's own batch type goes with it:
  "Further RICs used by this receiver shall be of the same batch type" (-4
  §4.1 p.10). `0x318E40,remote,,ia add 0x0C639` adds the local address
  0x0C6390 (batch A, as 0x318E40); the log says which address to page. SM is five binary digits, subsequence 4
  first (§11.3); 00000 is refused (the receiver would never be addressed).
- It is a numbered message (the next number, like a page), to one
  receiver: `tempgroup:` and `submessage=` are refused. A visitor's (`opid=`)
  has the OPID before the AIF (§5.5.2).
- Notices, the message is sent: `remove` of a subsequence set ("meaningless
  ... ignored by the receiver", note 2); to an edition 1 receiver (book, or
  not in it) `default`, which there means "remove all additional data stored
  in pager", and F 00 of a set, which there means "add" (ed.1 p.19).
- The book is not changed: the network can't know the receiver took it.
  After a `home`/`away` change that the receiver has taken, set its book
  line (`sm=`, `hnl=` / `esm=`, `enl=`) so its pages go in the cycles and
  subsequences it then listens in; the log says so.
- "The basic RIC shall be protected from erasure and corruption" (§10.7):
  that is the receiver's part.

Checked file to file: all items and functions decoded the same by ours and by
kobby-ng (`tools/ermes_rx.py`), 2026-12-08. Not tried on a pager.

## Order of messages in a batch

The initial addresses go highest first (§5.4). For the messages the standard
sets no order, but receivers expect them **lowest local address first**: the
NEC PA3E6-1A stops searching at the first message to a higher address than
its own. Tested on air: its message behind messages to higher addresses was
lost (with 3 to 35 addresses in the batch, tone or alpha), behind messages
to lower addresses it arrived (also as number 18 of 35). So the messages of
a batch go out in ascending order of local address; several to one receiver
keep the order of their numbers. A message that does not fit and runs on into
the next batch must be the last one, so it runs on only when no higher
address follows; otherwise it waits for the receiver's next batch. A batch
takes up to 139 initial addresses (Table 1), as many as fit.

## Filling a batch

Which messages go in a batch (user, 2026-11-28: "what should go in this
batch goes there"); the order on the air stays as above.

1. The rest of a message running on (§10.5).
2. The group entries without slack: initial addresses (stage 1), and a
   pointer or text whose 12 s window (§10.8.2) ends if it waits a batch more.
3. The messages DUE in this batch, a submessage at its spacing limit first
   (an air-interface limit, as the group window: -4 §10.4 p.34; due one
   chance early), then by priority, then as they came:
   - a first transmission at its delivery deadline (-2 §6.2.6 p.42): priority
     1 within 1 minute when shorter than 2 800 bits (a visitor's or a longer
     one: 2.5 minutes), priority 2 within 2.5 minutes, 3 within 24 hours, counted
     from the first batch it may go in (after `at=`). Due when its next chance
     (a batch of its type in a cycle it listens in, in its `cycle=`/`ssn=`)
     begins after the deadline, or the deadline is past (a receiver with HNL 2
     may have no chance within a minute: then at its first one). Retransmissions
     and later submessages have no deadline.
   One due whose number is given now makes the earlier ones to its receiver due
   too (their numbers come first).
4. The group entries with slack (they wait a batch when the due messages need
   their room: `entry-deferred`).
5. The other messages by priority class, in a class the aged ones first, then
   as they came. Aging (user, 2026-11-29): a message left out of 4 batches of
   its type it could have gone in (counted once per time slot over the
   channels; 48 s at HNL 0, less than the priority 2 deadline) goes up one
   priority class (3 -> 2 -> 1), again after 4 more. No jump to the front: fresh
   priority 1 traffic is passed only by one that has climbed to class 1, and
   then only as an aged one of that class. A large message is not starved by a
   stream of small ones of its class, and a lower class does not wait for ever
   behind a higher one.
6. The automatic lastnums, in the room left (fillers).

A message that does not fit (nor may run on) steps aside: the ones after it
still go if they fit. The later ones to its receiver wait with it (their
numbers follow its), as after a `last=1` page or a submessage under
`--long-exclusive`. A message that runs on is the last one: the batch is full.
A due message that does not fit even so is an overload: said once per message
("Overload: ... did not fit in batch X, it waits"), traced as `due-pushed`.

The priority classes (-2 §4.3.2 p.21: "sent before or after other messages in
a queuing situation"; §4.3.2.2 p.22) give the room to the higher priority
first; a lower one may fill room a higher one can't use (it did not fit).
-3 §13.5.5.2 p.174 illustrates a network's queue served head of the line in
each priority class (an example procedure of the PNC, not the air interface):
the packing departs from it where a message can't go.

The checker (`src/test/ermes_sched/check_trace.py`) holds the scheduler to
it: a message left out must not fit even with every one of a lower rank in
that batch taken out (PACK, PRIO, DUE, NO-STARVE).

## Message formats

The paging category is sent in the message header (§5.5.1.1 Table 9).

| Type      | Data                                 | Ends with |
|-----------|--------------------------------------|-----------|
| `tone`    | none: an alert only; a text is dropped | - |
| `numeric` | 4 bits a character (ETS 300 133-2 Table B.1) | spaces fill the last codeword |
| `alpha`   | 7 bits a character (Table B.3, or `--charset`) | EOM (DC1) and EOM fill (§5.5.4) |
| `transparent` | the bits given (`0110...` or `0x6A...`) | a single 1 bit, then zeros fill the codeword (§5.5.4 Fig.14) |
| `numeric2`, `alpha2` | **(ed.2)** as `numeric`, `alpha`, with the edition 2 payloads: an optional character set with its indication, long messages with AIT 000/110 first (see Editions 1 and 2); only with `--network-version` and to receivers with `edition=2` | as above |

Numeric characters, the 16 codes of Table B.1:

```
0 1 2 3 4 5 6 7 8 9 / space U - . %
```

A lowercase `u` is sent as `U`. Any other character refuses the page.

Transparent data (category 11, -2 §4.2.4 p.13: "an arbitrary data
stream") is type `transparent`. The message is the bits, `0110100101`, or hex,
`0x6A5` (4 bits a digit, MSB first); spaces are ignored, anything else refuses
the page. On the air the data is followed by a single 1 bit, and binary zeros
fill the codeword (-4 §5.5.4 p.23 Fig.14, the same in ed.1 §6.5.3 p.20), so
there is no `transparent2`. It goes as one message, run on over the batches
(at most `--max-transparent`, 65535 bits by default).
`submessage=` is not used for it, with a notice: §10.4 allows a long
transparent message (65535 bits) but does not say where the closing 1 bit goes
in a first or intermediate submessage. The decoder shows the data the same
way: hex when the bits fill whole digits, else bits, and how many there are
("10 data bits"); the end is the last 1 bit, so a codeword in error after the
data makes it INCOMPLETE. Checked both ways against kobby-ng (`--data`), file
to file, 2026-12-08.

Limits: the network's maximum message length (Message length, above), numeric characters only in
numeric pages, codepage characters only in alphanumeric pages.

## Editions 1 and 2

ETS 300 133-4 has two editions: 1 (July 1992) and 2 (November 1997). Older
pagers, the NEC PA3E6-1A among them, are built to edition 1 and take some
edition 2 payloads wrongly (on air 2026-11-28: the first part of an edition
2 long message lost, the rest shown as separate messages; an edition 2
character set indication dropped and the pager hung). (The edition 1 long
message form fared no better: the NEC handles no long messages, see Long
messages.) So the encoder sends
edition 2 payloads only as their own message types, `alpha2` and
`numeric2`, only in a network that announces its version
(`--network-version`, 02.01 or later, see Time and date) and only to
receivers with `edition=2` in the book; without the version they are
refused. `tone`, `numeric` and `alpha` are edition 1 payloads, safe for
every pager. The decoder reads both editions always, as a monitor.

What differs (page numbers are the PDF pages of the two editions):

| Feature | Edition 1 (1992) | Edition 2 (1997) | Sent (TX) | Decoded (RX) |
|---|---|---|---|---|
| Long message, the first submessage's AIT | 001, as all the others (§6.5.1.2.1 p.18, §11.4 p.30-31) | 000 first, 001 the others (Table 10 p.20, §10.4 p.33) | `alpha`/`numeric`: 001 in all; `alpha2`/`numeric2`: 000 first | both, always |
| Long message with an optional character set (AIT 110 / 101) | none (110, 101 reserved, p.18) | Table 10 p.20, AIF + set 5 + 2 reserved | **(ed.2)** `alpha2` with an optional set only | always |
| Character set indication (AIT 100 AIN 0010) | AIF of 5 bits, the sets "for future definition" (§6.5.1.2.3 p.19) | AIF of 11 bits: UMI, alert, set, category (Table 15, Fig.13 p.22) | **(ed.2)** `alpha2` with an optional set only | the 11 bit form, always |
| Optional character sets (-2 Annex B, e.g. Cyrillic 00101) | none defined in -4 (p.19); -2 of 1992 is not in our index | -2 ed.2 Tables B.5..B.14 (Cyrillic B.13 p.62) | **(ed.2)** `alpha2` only | always |
| SSI version, SSIT 0010, and the 13 SSIT values in turn | only 0000 and 0001, the rest reserved (§6.3.2 p.15) | Table 4 p.16, §5.3.2.1 p.16, version compatibility §4.6 p.14 | **(ed.2)** `--network-version MM.SS` (>= 02.01; the 13-type cycle, needed for `alpha2`/`numeric2`) or the test mode `--ssi cycle`; default: 0000/0001 only (an I1 01.00 network) | always; the version is logged |
| Numeric long message: fill in the first and middle submessages | spaces fill every message (§6.5.3 p.20) | no fill there, only in the last (§5.5.4 p.23) | the same bits in both: those submessages end on a codeword (9 digits each), nothing to fill | both |
| Time between submessages | no limit | active-cycle period plus one minute (§10.4 p.34) | kept for both forms (stricter is safe) | 61 min time-out for both |
| OPID then AIF | "preceded by the OPID" (§6.5.2 p.20) | "immediately follow" (§5.5.2 p.22) | the same bits | - |
| Message number 00000 with numbering off | group calls only (§6.5.1 p.17) | also "when the message numbering is deactivated" (Table 8 p.19) | **(ed.2)** book `numbering=0` with `--network-version` and `edition=2` (else its pages are refused) | number 00000 on an individual message: no missing-number check |
| Remote programming (AIT 010), F = 10 | "remove all additional data" (p.19) | "restore default values" (Table 13 p.21) | `remote ... default`; a notice to an edition 1 receiver | decoded, both meanings named |
| Remote programming, F = 00 on a subsequence set | "add" (p.19) | "replace" (Table 13 note 1) | `remote home/away replace`; a notice to an edition 1 receiver | decoded, both named |
| Remote programming, zone, country, operator with an initial address or paging area | part of the RIC (p.19) | ignored by the receiver (Table 14 note 1) | ours, or the one given | decoded |
| Channel numbers | n = 0..15 from 169.425 MHz (§9.2 p.23) | n = 1..16 from 169.400 MHz (§8.2 p.25): the same frequencies | `-k` counts as edition 2 | - |

The same in both editions (checked on the pages): the batch structure,
preamble and SW1, the system information (country, operator, PA, ETI, BAI,
FSI, cycle, subsequence, batch), the address partition (descending
initial addresses, APT), BCH(30,18) and interleaving, the modulation, the
message header and its VIF (category, UMI, alert), the retransmission of
the latest message number (AIT 100 AIN 0001), group calls through CTAPs
(AIT 111, the three stages), EB and the OPID, messages continued in
further batches, HNL/ENL battery saving, the 12 s search time-out and the
SSI types 0000 and 0001.

## Codepages

Alphanumeric pages are coded with a codepage of 128 characters (7 bits).
There are two kinds:

- the standard's sets (ETS 300 133-2 Annex B), each with its indicator: the
  basic set 00000, sent without an indication (editions 1 and 2, types
  `alpha` and `alpha2`), and the optional sets, sent with the 11 bit
  indication of edition 2 - **(ed.2)**, type `alpha2` only;
- pager codepages: a pager's own glyphs for the 7 bit codes (national or
  vendor variants, as in POCSAG and FLEX), no indication on the air: types
  `alpha` and `alpha2`, edition 1 safe. None is built yet.

| Name                         | Kind | Use |
|------------------------------|------|-----|
| `generic-generic-standard`   | the standard's basic set, editions 1 and 2 | ETS 300 133-2 Table B.3: the default (indicator 00000) |
| `generic-generic-cyrillic`   | **(ed.2)** the standard's optional set, `alpha2` only | ETS 300 133-2 Table B.13 p.62 (indicator 00101): Russian, Ukrainian (Є І Ї Ґ), Byelorussian (Ў), Serbian/Macedonian letters, digits and signs; no Latin letters, no `$ & @` |

A codepage is for alphanumeric pages only: `charset=` on `numeric`,
`numeric2` or `tone` is refused, and an optional set on `alpha` is refused
(send it as `alpha2`). `--charset` with an optional set applies to `alpha2`;
`alpha` pages then keep to the basic set.

Numeric pages have no codepage: numeric is a message type with one fixed set
of 16 characters (Table B.1, see Message formats), as in the other paging
protocols.

- `--charset list` lists them.
- `--charset-print <name>` prints a table, e.g.
  `ermes --charset-print generic-generic-standard`.
- `--charset <name>` sets the codepage of alphanumeric pages.
- `charset=<name>` in a line sets it for that page.

Every codepage has its character set indicator (ETS 300 133-2 Annex B, 5 bits).
An alphanumeric page in an additional set (not 00000) is sent with the
indication: AII 1, AIT 100, AIN 0010 in the header, and the AIF of -4 Fig.13
p.22 (UMI 1, alert 3, indicator 5, category 2 bits, zeros to a codeword) after
it; for a visiting receiver right after its 13-bit OPID (§5.5.2). A page in
the standard set (00000) has no indication: every alphanumeric receiver has
it (-2 B.2 p.46), and the header stays the plain one of Fig.11.

Example: `nec-C63900,alpha2,charset=generic-generic-cyrillic,Привіт, Ґалю!`
(with `--network-version` and `edition=2` in the receiver's book line). A pager without the optional
set may show it wrong or not at all: the standard does not say what such a
receiver does. An edition 1 pager takes the indication wrongly: edition 1
has a 5 bit AIF for AIN 0010 and no sets ("for future definition", -4 ed.1
§6.5.1.2.3 p.19); the NEC PA3E6-1A dropped two such pages and then hung
until it was recovered by hand (on air 2026-11-28, K1). The other optional sets of
Annex B (00001..00100, Tables B.5..B.12) are not built yet.

The receiver decodes the text of a message with an indication in the set it
names (00000 = Table B.3, 00101 = B.13), whatever `--charset` says; a set it
has no table for shows every code as `<0xNN>`. The log line says
`character set N`. It reads AIN 0010 always in the 11 bit form of edition 2
(no edition 1 network sends the 5 bit form meaningfully: it had no sets).

The standard table has ASCII letters, digits and most signs, LF and CR, and
`@ £ $ ¥ è é ù ì ò ç Ø ø Å å Δ Φ Γ Λ Ω Π ψ Σ θ Ξ Æ æ ß É ¤ ¡ Ä Ö Ñ Ü § ¿ ä ö
ñ ü à`. It has no `~`, `{`, `}`, `[`, `]`, `\`, `^`, `_`, `` ` `` or `|`, and no
Cyrillic. A page with a character that is not in its codepage is refused.

## Time and date

The network sends the time in the supplementary system information (SSI,
§5.3.2): type 0000 zone/hour/date and type 0001 day/month/year (Fig.7,
Fig.8). Hour and date are local time; the zone is `--zone`. The batches
are locked to UTC: the cycle number (0..59) is the UTC minute, a
subsequence starts every 12 s (§4.1).

| Option | Default | What it does |
|--------|---------|--------------|
| `--ssi hold` | hold | the network schedule: the hour starts with 0000 in every batch of its first subsequence, 0001 in the next, and so on by turns. This is what the Swiss (1997) and Dutch (2014) networks sent. |
| `--ssi-hold <n>` | 1 | subsequences each type is held (5 = one minute, for tests) |
| `--year-from <year>` | the real year | send the year moved by 28-year steps into `<year>`..`<year>+27`, for pagers whose calendar ends early; weekday and date stay right. Range 1990..2090. E.g. 1995: 2026 is sent as 1998. |
| `--clock "YYYY-MM-DD HH:MM:SS"` | the system clock | run the network clock from this local time |
| `--tx-latency <ms>` | the DSP buffer, `-b` (50 ms) | time from making a sample to sending it, so the batches are on time on the air |
| `--utc-relock off\|dry\|on` | off | keep the cycles within ±2 ms of UTC (ETS 300 133-4 §12.4) while the SDR's clock drifts: before each batch (never inside one) the timing moves by at most 30 µs. The rate is `--sdr-ppm`'s (calibrate with recalibrate) plus only what the clock monitor finds certain against NTP. `dry` logs what it would do. SDR only. |

The other `--ssi` modes (`alternate`, `strict`, `pairs`, `cycle`,
`zone-hour-date`, `day-month-year`) are for receiver tests only, not for a
network. `cycle` **(ed.2)** sends the 13 SSI types of edition 2 with the
version (SSIT 0010: `--network-version`, else 02.01; it does not allow
`alpha2`/`numeric2`, only `--network-version` does); edition 1 pagers cannot use it (edition 1 has only
0000 and 0001, -4 ed.1 §6.3.2 p.15). It is a test mode, never the default.

More test settings, to see what a receiver makes of the system information:
`--ssi list:0,5,1,15` sends these SSI types (0..15) in turn, one a batch;
`--ssi-field 5=0x1ABC` sends a fixed 14 bit field for that type instead of
its value (more than once for several types; with any `--ssi` mode);
`--eti-always` sets ETI in every batch, not only in those with a visitor's
initial address (§9.4). Checked file to file with kobby-ng's decoder
(2026-12-08): `list:0,5,1,15` with fields 5=0x1ABC and 0=7 read back as SSIT
5 0x1ABC, 1 (the date), 15 0x0000, 0 0x0007, ETI 1 in every batch.

By default the network is an I1 version 01.00 network (§4.6): only SSI
types 0000 and 0001, no version (0010). An edition 2 pager decodes such a
network's messages as version 01.01 (§4.6.2 p.14), so the edition 2
payloads (`alpha2`, `numeric2`) are refused there, with why.

`--network-version MM.SS` **(ed.2)** makes it an edition 2 network of that
I1 version: 02.01 or later (§4.6.1 p.14: "transmitted ... for PNC-T using
IVR1 >= 02.01"; 01.01 and lower are not transmitted, §4.6.2; 02.00 was
never published, Table 2 note), MVR1 and SVR1 7 bits each (§5.3.2.4 Fig.9,
Table 7 p.17: 02.01 = 0000010 0000001). It is sent as SSIT 0010 in the
schedule such a network has: "the PNC-T shall cycle on each channel all the
13 allowed SSIT values, transmitting at each batch the SSIT value following
(modulo 13)" (§5.3.2.1 p.16), so it replaces `--ssi hold` (the other test
modes are refused with it); the reserved types go with zeros. Only then are
`alpha2`/`numeric2` sent, to receivers with `edition=2` (§4.6.1: "encoded
according to the IVR1 number of the pager"). An edition 1 pager on such a
network sees SSI types it does not know: the NEC PA3E6-1A got no time and
date from the 13-type cycle (see below). The decoder logs the version a
network announces, once and when it changes: `Network 1-2 announces I1
version 02.01 (SSIT 0010 ...)`.

What the NEC PA3E6-1A does with the time, as observed on the air (the
standard sets no rule; ETSI TR 101 037 §7.2 expects a receiver to look until
it has all the data, see `docs/SSI_TIME_RULES.md`):

- Before the first lock it shows `--:--`.
- At acquisition it takes the minute from the cycle number and the first
  SSI time word it sees: 0000 gives the hour (the weekday stays Mo), 0001
  the weekday (the hour stays 0).
- Minutes later (roughly 5 to 20, not measured) it takes the other type
  too and then shows the full time and date (2026-11-28, the default
  `hold` schedule, real time). Its
  own clock then runs on. Earlier short tests ended before the second word
  and looked like "one word only"; three earlier cases where the hour came
  complete only after a while fit this.
- Not yet measured: how long the second word takes, and whether it reads
  the time again once it has both.
- The 13-type `cycle` gave it neither value.

## Subscriber book

`~/.osmocom/analog/ermes_book` (`--book`) keeps per receiver what the network
must know, one line each:

```
0x318E40 number=26 fsn=8
```

The network keeps it in memory and writes it as `--book-save` says:
`delayed` (default) at most every 10 s when it changed (a number given, a
`book` line) and at exit; `exit` only at exit; `off` never (the numbers of
the run are lost). It is written to `<book>.tmp` and renamed over the book,
so a crash or a full disk leaves the old one whole. The delayed save is
written by a thread of its own at normal priority: its `fsync()` waits for
the disk, and the main loop, which feeds the TX, must not (see Real-time
priority); a failed write is logged and tried again later. A book edited by hand
while the network runs is overwritten at its next save: stop it first, or
use the FIFO `book` command.

- `number`: the last message number sent (1..31). The pager checks the
  sequence and reports missing messages, so it is kept across runs.
- `fsn`: the receiver's frequency subset number (0..15, below). Without it:
  fine on a single channel (FSI 30); with several channels a page, lastnum or
  group membership for it is refused ("FSN unknown in a multi-channel network:
  set fsn= in the book"; -4 §9.2 p.29-30: every receiver has an FSN and looks
  only on the channels whose FSI covers it).
- `hnl` (ours) / `enl` (a visitor's line), 0..5: battery saving at sequence
  level (ETS 300 133-4 §11.4 Table 19): the receiver listens only in the
  cycles (minutes) whose number ends in the same last `hnl`/`enl` bits as its
  initial address; its pages wait for such a minute. Missing: the defaults
  of the standard, HNL 0 (every minute) and ENL 2 (every 4th minute).
  With HNL or ENL 5 an initial address ending in 00000..11011 is active in
  two cycles of 60, one ending in 11100..11111 in only one (-4 §11.4 p.36:
  the cycles are 0..59, so cycle 32 + n exists only for n < 28). Only the
  cycle whose number equals the initial address modulo 32 is active at every
  HNL/ENL (0..5): the minute to use when a receiver's HNL is not known
  (derived from Table 19).
- `sm` (ours) / `esm` (a visitor's line), five binary digits, subsequence 4
  first: battery saving at cycle level (-4 §11.3 p.35, "The MSB of SM
  corresponds to subsequence number 4, the LSB to subsequence number 0"):
  the receiver is initially addressed only in the subsequences whose bit is
  1, with its HNL (`sm`) or ENL (`esm`) as the pair of Table 14 (remote
  programming AIN 1000 / 0111). `sm=00100`: subsequence 2 only. 00000 is
  refused (never addressed). Missing: 11111, the default of the standard. It
  gates every initial address (pages, submessages of a long message, a
  group call's stage 1, the lastnum filler); a message that runs on, a
  group pointer and text are not initial addresses. `ssn=` outside the mask
  is refused. (§11.3: "may not be appropriate for certain arrangements of
  time divided networks".)
- `lastnum=1`: the receiver is subscribed to the automatic retransmission
  of the last message number (see Message numbers). Missing: 0.

The receiver's profile, from the MS AdC records database of ETS 300 133-3
Table 62 p.153; a key not given = no restriction:

| Key | Values | What the network does |
|---|---|---|
| `type` | `tone` `numeric` `alpha` `transparent` | type of receiver: a page of a higher category is not delivered (numeric paging is in numeric and alphanumeric receivers, alphanumeric in alphanumeric ones, -2 §4.2 p.12) |
| `maxlen` | 1..65535 characters | subscribed message length: a longer numeric or alphanumeric message (the whole of a long message) is not delivered and the log says it is too long (-2 §4.2.2-4.2.3 p.12). Missing: the network's maximum (`--max-alpha`, `--max-numeric`; see Message length) |
| `long` | 0..1 | 1: the receiver handles long messages (-5 §6.5.1 p.16: optional); missing, and for a receiver not in the book: 0 - a text goes as one message, `submessage=` is refused, `--submessage` does not apply (see Long messages). The NEC PA3E6-1A: 0 (tested) |
| `alert` | 0..7 | alert function: the alert type of pages without `alert=` |
| `priority` | 1..3 | the receiver's priority: pages without `priority=` |
| `priorities` | e.g. `23` | the priorities a calling party may choose for it (-2 §4.4.3 p.35: 1 and 3 on registration); another one is not valid and the page goes with `priority` (or 2), with a notice (-3 p.33: a call is processed even if a requested service is not valid) |
| `umi` | 0..1 | urgent message indication subscribed (-3 §6.1.2.6 p.38): with 0 an urgent page is sent not urgent, with a notice |
| `charsets` | e.g. `5` or `1,5` | the additional character sets it has: an alphanumeric page in another one is not delivered; the basic set 00000 always goes |
| `edition` | 1..2 | the edition of ETS 300 133-4 the receiver is built to: `alpha2`/`numeric2` (edition 2 payloads) go only to `edition=2`; missing, and for a receiver not in the book: 1 (an edition 2 page to it is refused, with why) |
| `numbering` | 0..1 | **(ed.2)** 0: its message numbering is deactivated, every message to it (pages, submessages, its group call pointers) carries the dummy number 00000 and its `number` stays; no lastnum, automatic or by FIFO (nothing to retransmit). Edition 2 only: "the reserved dummy value may also be used when the message numbering is deactivated" (-4 Table 8 p.19); edition 1 keeps 00000 for group calls (-4 ed.1 §6.5.1 p.17). With `numbering=0` but no `--network-version`, or not `edition=2`, its pages are refused, with why. Missing: 1 |

A group call leaves out the members that can't take its message (type,
length, character set, edition) and goes on for the others; its alert and priority
are the call's own. A visitor's line has its own profile.

While the network runs, the FIFO type `book` changes an entry, with the same
`key=value` pairs in the options field (saved as `--book-save` says):

```
nec-C63900,book,number=5 fsn=8
nec-C63900,book
```

The second line only logs the entry. A bad value changes nothing. (Setting
`number` ahead of the pager makes it see a gap: with `lastnum`, a way to test
its missing-message report.)

A visiting receiver (below) has its own line, with `opid=`:
`0x318E40 opid=2-1-3 number=22`; the FIFO `book` command picks it the same
way (`nec-C63900,book,opid=2-1-3 number=20`).

## Visiting receivers

A pager of another operator can visit our network (roaming, ETS 300 133-4
Table 8, §5.5.2, §9.4). Local addresses are unique only within an operator,
so a visitor is told apart by its home operator's identity (OPID, 13 bits:
zone, country, operator - the same three numbers as our network's `--zone
--country --operator`). The page option `opid=2-1-3` sends a page to the
visitor with that home operator:

- the message header has the external bit EB = 1;
- right after the header comes one codeword with the OPID (13 bits, then
  zeros), then the text;
- the batch's system information has ETI = 1 (a visitor's initial address
  is in this batch), so visitors may sleep through batches with ETI = 0.

A visitor is another receiver than ours with the same local address: it has
its own message numbers (a book line with `opid=`), and our pager with that
address does not take its pages. `lastnum` works for visitors too. Group
calls go to our own receivers only (`opid` refused there). Priority 1 is not
used for a visitor: it becomes 2 (ETS 300 133-2 p.18). A visitor listens
only every 4th minute by default (ENL 2, see Subscriber book): its pages wait
for its minutes.

```
nec-C63900,alpha,opid=2-1-3,For the visitor from 2-1-3
```

Not tested on a pager yet: the NEC locks only to its home network. PDW
does not parse the external bit (it shows the OPID codeword as text).

## Test signals

`--test-signal <name>` makes the transmitter send one of the data streams
of the base station test methods (ETS 300 133-6 §6 p.9-10) instead of
batches, for measurements on the bench; `--test-signal list` lists them.
No batches, no UTC grid, no pages (refused): a pager can't synchronise to
it.

| Name | Stream | For (-6) |
|---|---|---|
| `10` `11` `01` `00` | the symbol repeated | §6.3.2 signalling frequencies A (highest, +4687.5 Hz) .. D (lowest, -4687.5 Hz); B and C ±1562.5 Hz |
| `1011` `1001` `1000` `1101` `1100` `0100` | the two symbols alternating | §6.2.1 symbol transition shaping (88 µs ± 2 µs, 10-90 %); `1000` also §6.3.1 centre frequency and §6.4 symbol rate (the demodulated signal at 1562.5 Hz, half the symbol rate) |
| `shaping` | 00 01 01 11 01 00 10 10 01 10 00 11 11 10 11 00 repeated | §6.2.1, all transitions in one stream |
| `prbs` | binary pseudo random sequence of length 2^20 - 1 | §6.2.2 in-channel RF spectrum (Table 1 mask, analyser settings Table 2: span 50 kHz, RBW 100 Hz, VBW 3 Hz) |

-6 gives only the length of the PRBS; the generator is ours,
x^20 + x^3 + 1 from all ones (maximal length: the test checks its period
2^20 - 1). Offline the levels are exact: `10` +1.000, `11`
+0.333, `01` -0.333, `00` -1.000 of the outer deviation (Table 17 of -4).

## Receiving

With `-R` every channel receives: what the SDR hears on its frequency (our
own transmission, or another network) is decoded and logged. It is a monitor,
not a pager: every batch and every message, whatever its address. `-T`
transmits; neither gives the transmitter only, `-T -R` both (loopback: both);
`-R` alone takes no pages.

```
(chan 9) Received in batch A: message to 0x318E40 number 7, alpha "R1 receiver check one", not urgent, alert 0; complete
(chan 9) Received in batch E: message to common temporary address CTAP 0 number 0, alpha "R1 group END", not urgent, alert 0, group of 2: 0x318E40/8 0x000022/1; complete
```

- Messages at log level notice (`-v 5` and up), each batch at info
  (`-v 6`): system information (with ETI, BAI, SSIT), initial addresses,
  codeblocks, bits corrected, codewords in error, runs without a header,
  headers nobody was addressed for, how far the sync was off.
- The batch's carrier offset (`carrier -965 Hz`): the mean over its symbols
  of the level offset the decoder tracks, times the outer deviation (4687.5
  Hz), with the sign of the carrier; only for a batch found by its sync. A
  measurement, nothing is corrected by it (no AFC). Checked on our own
  signal read with the file centre moved: 0, +500, -1000 Hz read +17, +513,
  -977 Hz (a bias of about +17 Hz); an RTL recording of the B210 read about
  -960 Hz (2026-12-08).
- A message counts when its receiver's initial address was sent in the 12 s
  before, from the start of that batch (ETS 300 133-4 §10.8): in the same
  batch, or earlier (a group pointer, a message delayed or after the
  address partition of the next batch). Other runs between delimiters are
  fill and only counted.
- Group calls: the pointers are kept per CTAP; the text to the common
  temporary address is shown with the members whose 12 s search still runs,
  and their numbers.
- Visitors (EB, OPID), `lastnum`, long-message parts (category, link
  counter, character set) are named as such.
- Remote programming (AIT 010, -4 §5.5.1.2.2 p.21, §10.7 p.34) is shown
  with its fields: the function F and the item, e.g. `remote programming of
  0x318E40 number 2: add initial address 0x0C639 (with operator 2-8-5: ...)`
  or `replace subsequence set in the home network, SM 10101 (subsequences 4
  2 0), HNL 2`. Where the editions differ it says so: F 00 is "add" for all
  items in ed.1 (p.19) and "replace" for the subsequence sets in ed.2
  (Table 13 note 1); F 10 "restore default values" was "remove all
  additional data" in ed.1; the zone, country and operator are ignored by an
  ed.2 receiver (Table 14 note 1) but part of the RIC added in ed.1. A
  reserved AIN shows F and the AIN. It is a numbered message (its number is
  counted like any other). Checked against kobby-ng's `remote` (all five
  items, add, remove, default), file to file, 2026-12-08.
- Text: LF, CR, ESC as ␊ ␍ ␛, other codes without a glyph as `<0xNN>`, so a
  line stays one line. The end of message is not shown; if what follows it
  is not the fill, it is shown apart with a WARNING. A character from a
  codeword in error is `?` and the text goes on (a monitor, not a pager:
  pagers stop, -5 §7.5/§7.6); each character keeps its state (ok,
  corrected, bad).
- Status of each text: `complete` (n characters corrected, if any),
  `DAMAGED (n of m characters bad)`, `INCOMPLETE` (the rest not received -
  `<..>` where it is missing, when the lock was lost while it ran on - or no
  end of message); a message over several batches says so.
- Per receiver: a number seen again (`REPEAT`, same or another text) and
  numbers skipped (`numbers 12..13 missing`), also from `lastnum`.
- Noted, not acted on: messages not in ascending address order (pagers rely
  on it).
- The channel's `-P` polarity applies to receiving too; the long batch
  follows the channel number.

Decode a recording: `--read-rx-wave x.wav` (FM demodulated, full scale =
outer deviation, as `--write-tx-wave` writes it). On the B210 the network
decodes its own transmission (`--sdr-rx-gain 10`): checked with all 74
batches clean and every page, the group text with its members. During the
on-air tests of 2026-11-28: 0 codewords in error in about 3300 batches.

## Several channels

```
ermes -k 9 -k 12 ...                  # FSI 29 and 28, as the standard says
ermes -k 3 --fsi 25 -k 9 --fsi 26 ... # more channels: give an FSI each
```

Every channel sends a frequency subset indicator (FSI, §9.2 Fig.18): the
receivers it carries, by their frequency subset number (FSN 0..15) stored in
the pager:

| FSI    | FSNs carried                 |
|--------|------------------------------|
| 30     | all (single channel network) |
| 28, 29 | 0-7, 8-15                    |
| 24..27 | four each: 0-3 ... 12-15     |
| 16..23 | two each: 0-1 ... 14-15      |
| 0..15  | that one FSN                 |

A pager locks to a channel only if its FSI carries the pager's FSN (§9.5.2).
The channels' subsets must not overlap. `-P` (polarity) is given once, or
once per channel.

## NEC pagers: what kobby-ng found

kobby-ng (github.com/Emagip/kobby-ng: a Python ERMES network for the NEC
PA3E6-1B "Kobby", and NEC's programming port) found these; they are its
authors' results, not tested here. Its `RESEARCH.md`,
`docs/NEC_PA3E6-1B_CODEPLUG.md` and `docs/PA3E6-1B_SETTINGS.md` have the
details.

- **The Kobby network:** Infomobile (France), opened 1994, shut down
  2005-06-30; no ERMES network has been on the air in France since. The
  network identity read from a pager (zone, country, operator: in kobby-ng's
  `RESEARCH.md`), paging area check off, home channel 8, FSN 8, all
  subsequences, HNL 0.
- **The label address may not be the programmed one:** on their unit the
  pager answered to another address, set by the operator; only a memory read
  showed it. Hours of sweeps to the label address got nothing displayed, but
  the pager's clock set itself from the SSI time: it heard and decoded the
  network.
- **On their PA3E6-1B:** a 1000-character message over three batches
  arrived whole; a 3300-character message sent four times overflowed its
  memory (scrambled order, a truncated copy, error messages); a repeated
  number is dropped (repeating a short page is safe, a long one is not); a
  group call to both of its addresses was filed once, under address 2; a
  page whose text is `--01` .. `--10` shows preformed message 1-10 (off as
  delivered); 24 s of network-only batches before a page helped a pager
  that had been off the network for years. Not known: long messages,
  remote programming (its memory has a "REMOTE" area), the receive-inhibit
  message format.
- **NEC's codeplug settings that change what a transmitter sees** (NEC's
  names and labels from its UCP v6.71 map `ERM1BV2.ROM`, shared by the -1A
  and -1B; NEC's defaults):

| Setting | NEC's label | Default | What it does to our pages |
|---|---|---|---|
| `HOMPA` | PA CODE USED | No | Yes: the pager also checks the paging area (`1PA`, 0..63); No: any PA (also why a remote `pa` change shows nothing) |
| `LOCK`, `HOC` | HOME CHANNEL LOCK, HOME CHANNEL SET | None, 8 | with the lock, only the home channel. Home channel 8 is 169.625 MHz, `-k 9` (observed with the PA3E6-1A, Channels above); kobby-ng only guessed HOC 0..15 = channels 1..16 |
| `CTAF` | GROUP CALL FUNCTION | Yes | No: group calls (CTAP pointers) ignored |
| `LMF` | LOST CALL INDICATION | Yes | shows a gap in the message numbers (the PA3E6-1A showed "missing 01-02", Message numbers) |
| `ERPF` | ERMES REPEAT CALL INDICATION | Yes | how a message sent again with its number (`retransmit=`) is shown |
| `SYK` | SYNCHRONIZATION RECOVERY | 5 (1..15) | not documented; probably the batches it waits to get sync back |
| `UNUEND` | Unusual End | Accept | not documented; probably whether a message ending without its proper end is kept |
| `ATADJE` | Auto Time Adjuster | On | only in NEC's later map for the PA3E6-26B (`ERM26EUR.ROM`, 1996): the clock from our SSI time, switchable; the -1A/-1B map has none (their clock follows the SSI anyway) |
| `MCF`, `LANG` | receiving language, system language | ERMES (STD) | byte 0x00: ERMES standard, English (UK), Spanish, German, French, Swedish, Norwegian, Italian, Optional 1 / 2 - probably the pager's display and character tables; a lead for pager codepages (none built here) |

More of kobby-ng's notes on the -1B:

- It took the antenna icon, the minutes and the weekday from a network of any
  operator code, and ignored the hour of SSIT 0000.
- Its memory's "REMOTE" area (0x2C-0x37, own checksum `RCKS`) held a whole
  address block, in the same batch type as address 1 and the same as the
  second ("INF") address: perhaps added over the air by the operator (not
  confirmed). Their programmer can't write that area back, so remote
  programming was not tried; kobby-ng's advice for such a pager: a new
  initial address, undo with `remove` (not `default`, which removes every
  added address, an operator's service among them), read the pager before
  and after.
- Labels: the PA3E6-1A (NEC's default address) reads `CODE C63900`, the
  first address in NEC's "Tokyo hex" (the local address times 4, 6 hex
  digits; see Addresses). The -1B they read had a red/white sticker with 6
  hex digits and `*` (the local address in hex) and an engraved `C` + 6
  decimal digits + 1 hex digit (the initial address in decimal, then the
  batch) - not Tokyo hex. On their unit neither was the programmed address.

**Receive inhibition (NEC's feature, not ERMES; a guess, not tested).** The
map has `RCVINH` "RECEIVING INHIBITION CONTROL" (off on the unit read) and
five one-byte "RIH codes", ERMES defaults SOH 0x0D, HED 0x68, INH 0x68, CAN
0x51, STX 0x1B; an inside sticker "68" matches HED/INH. kobby-ng reads it as an
over-the-air lock for unpaid accounts. Their guess from the names: lock =
SOH HED INH STX, release = SOH HED CAN STX, as the text of a message to the
pager's own address (with the defaults `CR h h ESC` and `CR h Q ESC`); `RIN2..1`
(0x38) would be the latched state of addresses 1 and 2. NEC's POCSAG maps
have the same codes with other defaults (SOH 0x01, STX 0x02), `RINCHA`
(sent as control or printable characters) and `RIN` "RIH Format" (Standard /
Option). Our encoder could send that text as an alphanumeric page (the
codes with a glyph or as `<0xNN>`); nobody has tried.

## Scenario: finding a pager's FSN

The FSN is set when the pager is programmed and is often not printed on it.
The pager tells it by locking or not: run one channel with one FSI at a time,
reset the pager (battery out and in) and see whether it shows the network
lock. Halve the range each time, as a binary search over Fig.18:

1. `--fsi 29` (FSN 8-15). Lock: the FSN is 8-15, else 0-7 (check with
   `--fsi 28`).
2. Within the half: the FSI of the upper four (`27` for 12-15, `25` for
   4-7). Lock: those four, else the lower four.
3. The FSI of the upper two of the four (16..23), then the single FSN
   (0..15).
4. Confirm: the single FSN must lock.

Each step:

```
ermes -k 9 --fsi <FSI> --sdr-uhd --sdr-samplerate 960000 -s 48000 --sdr-tx-gain 50
```

Give each step about a minute after the reset; a pager whose FSN is carried
locks within seconds. If it locks with 28 and 29 alike, the pager does not
check the FSI.

Example, NEC PA3E6-1A (2026-11-27): FSI 29 lock, 28 none, 27 none, 21 none,
9 none, 8 lock: FSN 8. Then in the book: `0x318E40 fsn=8`.
