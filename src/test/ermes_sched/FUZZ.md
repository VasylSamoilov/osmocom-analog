# Fuzzing the ERMES scheduler

`gen_scenario.py <seed>` makes a random scenario for `test_ermes_sched` (the same seed gives the same
scenario):
- a book with HNL/ENL, FSN, lastnum, a few profile limits (type, maxlen, priority) and visitors;
- 1 to 3 channels with disjoint FSIs;
- runs of 800 to 6000 time slots (up to 80 minutes), 40 % of them across the hour;
- traffic in segments, idle or bursty, of every kind: tone, numeric and alphanumeric pages of 1 to
  1000 characters (run-on), long messages (`submessage=`), FIFO lastnums, group calls of 2 to 20
  members, which overlap, priorities, `urgent`/`alert`, `atb=`/`cycle=`/`ssn=`/`last=1`,
  retransmissions, visitors;
- options: lastnum interval and TTL, `--group-fig16`, `--long-exclusive`, BAI;
- seeds 1000 and up: an edition 2 network (`network-version=02.01`..`02.05`, the 13 SSI types in
  turn, rule SSI-VERSION), about 40 % of the receivers `edition=2` and part of the alpha/numeric
  pages to them as alpha2/numeric2. Drawn from an RNG of their own after the rest: the seeds below
  1000 keep their scenarios.

2026-11-28: seeds 1-600 and 1000-2000 without violations (after the scheduler fix of group entries
that do not fit, `group_unfit.scn`, the refusal of a long message with `cycle=`, and four checker
corrections: a submessage's last chance from its real next chance (HNL, `cycle=`/`ssn=`), the
pointer with a `--group-fig16` initial address, a member's own long message during its call, and
`--long-exclusive` holding only the other messages).

2026-11-28, review: seeds 1-600 and 1000-1200 without violations with the rules LONG-EXCL, PACK,
DUE, NO-STARVE and the restated PRIO, ENTRY-FIRST, DEFER-EDF, after the scheduler's filling of a
batch (step aside, due first; docs/ERMES.md "Filling a batch"). First fit decreasing was tried and
taken out (it gained nothing over the arrival order: p90 a few time slots worse, bound notes 10706
-> 10966). 2026-11-29, with aging one class up per 4 batches left out (no jump to the front): the
wait from eligible to the first transmission against before the packing (seeds 1-600, p90 in time
slots): page p2 180 -> 162, page p3 222 -> 191, long p2 163 -> 149, long p3 177 -> 159, lastnum 135
-> 110, page p1 118 -> 117; medians the same within one time slot (page p1 11 -> 12), maxima the
same or lower; DONE bound notes 13331 -> 10730; member drops unchanged.

`fuzz.py <test_ermes_sched> <out dir> --seeds A-B --jobs N` runs the seeds in parallel (niced to 10),
each through the harness and the checker (`check_trace.check`, in the worker; refusals are counted,
not violations), every 10th scenario twice (the traces must be identical), and prints:
- throughput (scenarios per second, harness and checker time per scenario);
- crashes, hangs (120 s), non-determinism;
- violations per rule with the seeds that have them;
- refusals by reason, member drops ("bad luck") per call size, lastnum drops and cancels;
- the wait from eligible to the first transmission (time slots) per kind and priority;
- the largest queue per scenario, the DONE bound hits (notes, not violations);
- how many items each rule examined.

`--shrink K` shrinks up to K failing seeds per rule; `--shrink-file <scenario> <rule>` shrinks one
scenario: the book and traffic lines are cut down (ddmin) while the rule still fails, and the
smallest scenario is printed. Failing scenarios stay in the out dir as `seed<N>.scn`;
`results.jsonl` has one line per run.

Mind the CPU of other work on the machine (real-time SDR runs): keep `--jobs` well below the
number of cores.
