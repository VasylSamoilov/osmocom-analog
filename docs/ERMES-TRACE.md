# ERMES scheduler trace

The scheduler verification harness (`src/test/test_ermes_sched.c`) runs the real scheduler and
batch builder (`scheduler.c`, `frame.c`, `queue.c`, `book.c`, `numbers.c`, `ssi.c`) on a scenario,
with time given as time slots: no DSP, no SDR, no wall clock, no clock trim, no UTC re-lock. It writes
one JSON object per line. The invariant checker (`src/test/ermes_sched/check_trace.py`) reads only
this trace and the scenario. The same scenario gives the same trace, byte for byte.

All numbers are integers; addresses are hex strings `"0x123450"` (22-bit local address) or, for
initial addresses, the 18-bit value `"0x12345"` (the local address without its 4 batch type bits).
Keys come in the order shown; a key that does not apply is left out.

## Time

- `b`: the time slot counted on from slot 0 of cycle 0 of the hour the run started in, never
  wrapping (`ermes->batch_abs`); the same on every channel. `rel`: `b` minus the first time slot of
  the run. A scenario's `@N` is `rel` N.
- Slot 15 of every subsequence is the 190-codeword batch, slots 0–14 have 154 codewords (ETS 300
  133-4 Table 1 p.13, §4.1 p.10). On channel 1 slot 15 carries batch type P, on another channel
  another type (`ermes_channel_batch`).
- Time in seconds (lastnum interval and TTL, `at=`, retransmission window) converts only through
  `ermes_batch_cw()` (code.h): the codewords from the start of the hour to a time slot, 2500 a
  subsequence (12 s). The scheduler's network time is `ermes_batch_time(b)` on top of it; the harness
  converts a scenario's `atb=N` with the same function.

## Lines

### `start`

```json
{"type":"start","b":3,"cycle":0,"ssn":0,"slot":3,"channels":[{"ch":9,"fsi":30,"first":"A"}]}
```

The first time slot and the channels in the order they are built (the order of `sender_head`):
channel number, FSI, the batch type of slot 0 on it.

### `queued`

```json
{"type":"queued","rel":0,"b":3,"id":1,"line":12,"kind":"group","la":"0x123450","members":["0x123450","0x234561"],"cat":"alpha","cw":9,"bits":0,"ptr_cw":3,"subs":0,"prio":2,"at_b":-1,"cycle":-1,"ssn":-1,"last":0,"retransmit":0,"ext":0}
```

A scenario line was queued before time slot `b`. `id`: the queue entry (`ermes_msg_t.id`, in the
order queued); every batch message and event names it. `kind`: `page`, `long` (sent as
submessages, `subs` of them), `lastnum` (a FIFO lastnum), `group` (`members`). `cw`: codewords of
the whole message in the message partition, header to its closing delimiter (`ermes_message_words`;
for a group the text to a CTA, `ptr_cw` a pointer; for a long message the first submessage).
`bits`: the message's bits (its delivery deadline, -2 §6.2.6 p.42: priority 1 under 2 800; 0 for a
group).
`at_b`: the time slot of `atb=` (-1 none), `cycle`/`ssn`: the FIFO keys (-1 any), `last`: last=1,
`retransmit`: further transmissions, `ext`: a visitor (EB = 1).

### `refused`

```json
{"type":"refused","rel":0,"b":3,"line":14,"text":"0x000501,transparent,,0101","why":"Bad type \"transparent\": tone, numeric, alpha, numeric2, alpha2 (edition 2) or lastnum (transparent is not supported)."}
```

`ermes_msg_send` did not queue the line; `why` is the program's last error log line. A scenario
marks the lines it expects refused with `@N!` (checker rule REFUSED).

### `batch`

One per time slot per channel, in the order built:

```json
{"type":"batch","b":5,"rel":2,"ch":9,"cycle":0,"ssn":0,"slot":5,"bt":"F","len":154,
 "eti":0,"bai":0,"pa":0,"fsi":30,"ssit":0,"ssif":9016,
 "ia":[{"ia":"0x23456","la":"0x234561","for":"stage1","id":1,"ctap":0}],
 "pad":0,"apt":4,"k":16,"idle":131,
 "msgs":[{"kind":"rest","id":4,"la":"0x110000","cw":12,"ends":1},
         {"kind":"pointer","id":1,"la":"0x123450","num":3,"cw":3,"runs_on":0,"ctap":0},
         {"kind":"page","id":2,"la":"0x210001","num":1,"cw":7,"runs_on":0,"cat":"alpha","prio":2}]}
```

- `bt`: batch type A–P; `len`: codewords of the batch (154 or 190).
- `eti`, `bai`, `pa`, `fsi`: the system information sent (-4 Fig.5 p.15); `ssit`, `ssif`: the
  supplementary system information (Fig.6-9 p.16-17), the field as its 14-bit value.
- An initial address of a visitor (EB 1) has `"ext":1`.
- `ia`: the initial addresses in air order (the address partition, §5.4 p.18), each with its local
  address and what it is for: `page`, `long` (a submessage), `lastnum` (FIFO), `filler` (the
  automatic lastnum), `stage1` (a group member's initial address alone, §10.3 p.32) or `fig16`
  (with its pointer, -5 Fig.16). `id`: the queue entry (0 for a filler), `ctap` for group entries.
- `pad`: 1 if a PAD (an initial address of eighteen ones, -5 §7.1.2 Fig.4 p.17, §7.8 Fig.16
  p.23) occupies the address
  partition; `apt`: J; `k`: K codeblocks. 5 + I + PAD + J + 9 K = `len`.
- `idle`: codewords of the message partition filled with idle delimiters.
- `msgs`: the message partition in air order. `kind`:
  - `rest`: the rest of a message from the batch before (§10.5 p.34), always first; `ends` 1 if it
    ends here (its closing delimiter counted in `cw`).
  - `page`: an individual message (AII 0, or AIT 100 AIN 0010 with a character set);
  - `pointer`: group stage 2 (AII 1, AIT 111, AIN = `ctap`);
  - `text`: group stage 3, the message to the CTA of `ctap`, number 0;
  - `sub`: a submessage of a long message (AII 1; §10.4 p.33), with `first` 1/0, `link` (the
    link counter: bits still to send, this one's included), `bits` (the message bits it
    carries), `ed2` (1: the form of edition 2, types alpha2/numeric2, AIT 000/110 first and
    001/101 the others; 0: that of edition 1, types alpha/numeric, AIT 001 in all, -4 ed.1
    §11.4 p.30) and `ait` (the AIT in its header);
  - `lastnum`: AII 1, AIT 100, AIN 0001 (-2 §4.3.1.3.3), `auto` 1 for the automatic filler.
  - `num`: the message number in the header; `cw`: codewords in this batch (header to its closing
    delimiter; one that runs on: to the end of the partition); `runs_on`: 1 if it continues in the
    next batch of this channel; `ext`: 1 for a visitor (EB = 1); `last`: 1 for last=1.

### `event`

```json
{"type":"event","b":20,"rel":17,"ch":9,"what":"member-dropped","id":5,"ctap":1,"la":"0x234561","why":"bad luck: ..."}
```

A decision of the scheduler with its reason, logged by it while building time slot `b` on channel
`ch`:

| what | when |
|---|---|
| `ctap` | a CTAP changes state; `why` = `free -> addressing: ...` (claimed), `... -> free: ...` (freed) |
| `member-left-out` | a member no channel carries (its FSN) |
| `member-dropped` | a member busy or not listening until too late for the text (best effort) |
| `entry-waits` | a group entry (initial address, pointer, text) did not fit in this batch |
| `entry-deferred` | a group entry with slack waits a batch for a message due now (DEFER-EDF) |
| `due-pushed` | a message due now did not fit even so: an overload (DUE, NO-STARVE; docs/ERMES.md "Filling a batch") |
| `lastnum-cancelled` | a due automatic lastnum: a page to the receiver is waiting |
| `lastnum-dropped` | a due automatic lastnum found no room for `--lastnum-ttl` |
| `dropped` | a queue entry removed without being sent (`why`) |

### `end`

```json
{"type":"end","b":403,"rel":400,"queue":[7,9]}
```

After the last time slot: the queue entries still queued.

## Use

```
test_ermes_sched <scenario.scn>            # trace on stdout, the program's log on stderr
test_ermes_sched --size "<FIFO line>"      # codewords of the message (ermes_message_words)
test_ermes_sched --selftest                # the time slot <-> time conversion both ways
check_trace.py <scenario.scn> <trace> [--stats <file>]   # violations, one per line; items per rule
check_trace.py --rules                     # the rules with their sources
ermes_sched/run.sh <build dir> <scenario dir> [out dir]  # all of it (make check in src/test)
```

The scenario format is described at the top of `src/test/test_ermes_sched.c`.
