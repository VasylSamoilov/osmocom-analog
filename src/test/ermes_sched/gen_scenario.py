#!/usr/bin/env python3
# Random scenarios for test_ermes_sched (fuzzing, fuzz.py): a seed gives one scenario, always the
# same. Books (HNL/ENL/FSN/visitors/lastnum/profile), 1-3 channels, traffic over time in bursts and
# idle stretches (every message type and size, run-on and long messages, group calls of 2-20 members
# that overlap, at=/cycle=/ssn=/last=, retransmissions, visitors, priorities), runs up to an hour and a
# half, often across the hour.
#
# usage: gen_scenario.py <seed> [> scenario.scn]

import random
import sys

CHANNEL_SETS = [
    [(9, 30)], [(1, 30)], [(11, 30)],
    [(9, 28), (11, 29)], [(1, 29), (2, 28)],
    [(9, 24), (11, 25), (13, 29)], [(1, 24), (3, 25), (5, 29)],
]
FSI_FSNS = {30: range(16), 28: range(8), 29: range(8, 16), 24: range(4), 25: range(4, 8)}


def text(rng, n, numeric):
    if numeric:
        return "".join(rng.choice("0123456789 -U.") for _ in range(n)).strip() or "0"
    return "".join(rng.choice("abcdefghijklmnopqrstuvwxyz ABC.,!?0123456789") for _ in range(n)).strip() or "x"


def size(rng):
    """message length in characters: mostly short, a heavy tail up to the 1023-byte limit"""
    r = rng.random()
    if r < 0.5:
        return rng.randint(1, 40)
    if r < 0.85:
        return rng.randint(40, 300)
    return rng.randint(300, 1000)


def generate(seed):
    rng = random.Random(seed)
    out = [f"# fuzz scenario, seed {seed} (gen_scenario.py)"]
    chans = rng.choice(CHANNEL_SETS)
    hour_wrap = rng.random() < 0.4
    mm = rng.randint(40, 59) if hour_wrap else rng.randint(0, 59)
    out.append(f"start 12:{mm:02d}:{rng.randint(0, 59):02d}")
    opts = [f"lastnum-interval={rng.choice([60, 120, 300, 600])}", f"lastnum-ttl={rng.choice([10, 60, 600])}"]
    if rng.random() < 0.15:
        opts.append("group-fig16=1")
    if rng.random() < 0.15:
        opts.append("long-exclusive=1")
    if rng.random() < 0.2:
        opts.append("bai=1")
    out.append("opt " + " ".join(opts))
    for ch, fsi in chans:
        out.append(f"channel {ch} fsi={fsi}")
    run = rng.choice([800, 1600, 2400, 4800, 6000])
    out.append(f"run {run}")

    # receivers: own ones and a few visitors
    n = rng.randint(15, 80)
    own, visitors = [], []
    seen = set()
    while len(own) < n:
        la = rng.randrange(0, 1 << 22)
        if (la >> 4) == 0x3FFFF or la in seen:
            continue
        seen.add(la)
        own.append(la)
    for _ in range(rng.randint(0, 4)):
        la = rng.randrange(0, 1 << 22)
        if (la >> 4) != 0x3FFFF:
            visitors.append(la)
    fsns = sorted({f for _, fsi in chans for f in FSI_FSNS[fsi]})
    multi = len(chans) > 1
    for la in own:
        # (several channels: every receiver needs its FSN, -4 §9.2; a few are left without one, to
        # see them refused)
        if rng.random() < 0.6 or (multi and rng.random() < 0.97):
            kv = [f"number={rng.randint(0, 31)}"]
            if rng.random() < 0.3:
                kv.append(f"hnl={rng.choices([1, 2, 3, 5], [4, 3, 2, 1])[0]}")
            if (multi and rng.random() < 0.97) or (not multi and rng.random() < 0.7):
                kv.append(f"fsn={rng.choice(fsns)}")
            if rng.random() < 0.3:
                kv.append("lastnum=1")
            if rng.random() < 0.05:
                kv.append(f"priority={rng.randint(1, 3)}")
            if rng.random() < 0.03:
                kv.append(f"maxlen={rng.randint(20, 200)}")
            if rng.random() < 0.03:
                kv.append(f"type={rng.choice(['tone', 'numeric'])}")
            out.append(f"book 0x{la:06X} " + " ".join(kv))
    for la in visitors:
        out.append(f"book 0x{la:06X} opid=2-1-3 enl={rng.randint(0, 3)} fsn={rng.choice(fsns)}")

    # traffic: segments of bursts and idle stretches
    t = 0
    while t < run - 50:
        # items per time slot (a batch carries pages of one batch type only: a few per time slot
        # fill the network; the bursts above that are short)
        rate = rng.choice([0.0, 0.0, 0.02, 0.05, 0.1, 0.3, 0.8, 2.0])
        seg = rng.randint(30, 600) if rate < 0.5 else rng.randint(10, 120)
        for s in range(t, min(t + seg, run - 50)):
            k = rng.random() < rate - int(rate) and 1 or 0
            for _ in range(int(rate) + k):
                out.append(f"@{s} " + item(rng, own, visitors, s, run))
        t += seg
    # (group members made near another one's batch type are new receivers: with several channels
    # they get an FSN too, nearly all of them)
    if multi:
        booked = {int(l.split()[1], 16) for l in out if l.startswith("book ")}
        extra = set()
        for l in out:
            if l.startswith("@") and "tempgroup:" in l:
                for a in l.split("tempgroup:")[1].split(",")[0].split():
                    la = int(a, 16)
                    if la not in booked and la not in extra and rng.random() < 0.97:
                        extra.add(la)
                        out.append(f"book 0x{la:06X} fsn={rng.choice(fsns)}")
    # long messages only to receivers that handle them (book long=1, -5 §6.5.1 p.16: optional);
    # a book line changes nothing else (no rng: the seeds stay the same)
    longs = []
    for l in out:
        if l.startswith("@") and "submessage=" in l and "tempgroup:" not in l:
            f = l.split(" ", 1)[1].split(",")
            opid = next((o for o in f[2].split() if o.startswith("opid=")), "")
            key = (f[0], opid)
            if key not in longs:
                longs.append(key)
    for la, opid in longs:
        out.append(f"book {la} {opid + ' ' if opid else ''}long=1")
    if seed >= ED2_FROM:
        edition2(seed, out)
    return "\n".join(out) + "\n"


# Seeds from ED2_FROM on are edition 2 networks (-4 ed.2 §4.6 p.14): a network version (the 13 SSI
# types in turn, SSIT 0010 the version, §5.3.2.1 p.16 - rule SSI-VERSION), a part of the receivers
# edition=2 and a part of the alpha/numeric pages to them as alpha2/numeric2. Drawn from an RNG of
# their own after the rest, so the seeds below keep their scenarios.
ED2_FROM = 1000


def edition2(seed, out):
    rng = random.Random(seed * 7919 + 2)
    i = next(k for k, l in enumerate(out) if l.startswith("opt "))
    out[i] += f" network-version=02.{rng.randint(1, 5):02d}"
    ed2 = set()
    for k, l in enumerate(out):
        if l.startswith("book ") and "opid=" not in l and rng.random() < 0.4:
            out[k] += " edition=2"
            ed2.add(l.split()[1].upper().replace("0X", "0x"))
    for k, l in enumerate(out):
        if not l.startswith("@") or "tempgroup:" in l:
            continue
        f = l.split(" ", 1)[1].split(",", 3)
        if f[0] in ed2 and f[1] in ("alpha", "numeric") and rng.random() < 0.6:
            f[1] += "2"
            out[k] = l.split(" ", 1)[0] + " " + ",".join(f)


def item(rng, own, visitors, s, run):
    r = rng.random()
    opts = []
    if rng.random() < 0.3:
        opts.append(f"priority={rng.choices([1, 2, 3], [2, 5, 3])[0]}")
    if rng.random() < 0.05:
        opts.append(f"urgent=1 alert={rng.randint(0, 7)}")
    if r < 0.12:
        # a group call
        k = min(len(own), rng.choices([2, 3, 5, 10, 20], [5, 4, 3, 2, 1])[0])
        members = rng.sample(own, k)
        if rng.random() < 0.3:     # members of nearby batch types (a group that fits)
            base = rng.randrange(16)
            members = [(la & ~0xF) | ((base + rng.randint(0, 5)) % 16) for la in members]
            members = list(dict.fromkeys(members))
        o = " ".join(x for x in opts if not x.startswith("urgent"))
        return "tempgroup:" + " ".join(f"0x{la:06X}" for la in members) + f",alpha,{o},{text(rng, size(rng), False)}"
    visitor = visitors and rng.random() < 0.08
    la = rng.choice(visitors) if visitor else rng.choice(own)
    if visitor:
        opts.append("opid=2-1-3")
    if r < 0.15:
        return f"0x{la:06X},lastnum,,"
    if rng.random() < 0.08:
        opts.append(f"atb={min(run - 1, s + rng.randint(1, 400))}")
    if rng.random() < 0.03:
        opts.append(f"cycle={rng.randint(0, 59)}")
    if rng.random() < 0.03:
        opts.append(f"ssn={rng.randint(0, 4)}")
    if rng.random() < 0.03:
        opts.append("last=1")
    long = rng.random() < 0.1
    if long:
        opts.append(f"submessage={rng.choice([9, 20, 50, 100])}")
    elif rng.random() < 0.08:
        opts.append(f"retransmit={rng.randint(1, 3)} retransmit_window={rng.choice([30, 60, 300])}")
    kind = rng.choices(["tone", "numeric", "alpha"], [2, 3, 5])[0]
    if kind == "tone":
        return f"0x{la:06X},tone,{' '.join(opts)},"
    return f"0x{la:06X},{kind},{' '.join(opts)},{text(rng, size(rng), kind == 'numeric')}"


if __name__ == "__main__":
    sys.stdout.write(generate(int(sys.argv[1])))
