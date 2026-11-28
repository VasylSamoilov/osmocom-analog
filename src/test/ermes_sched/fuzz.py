#!/usr/bin/env python3
# Fuzzing the ERMES scheduler with test_ermes_sched: random scenarios (gen_scenario.py), each through
# the harness and the invariant checker (check_trace.py, in this process); statistics over all runs;
# the violations shrunk to small failing scenarios. See FUZZ.md.
#
# usage: fuzz.py <test_ermes_sched> <out dir> [--seeds A-B] [--jobs N] [--shrink K] [--repeat-every N]
#        fuzz.py <test_ermes_sched> <out dir> --shrink-file <scenario> <rule>

import argparse
import collections
import json
import multiprocessing
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import check_trace          # noqa: E402
import gen_scenario         # noqa: E402

TIMEOUT = 120


def run_harness(harness, scn_path):
    t = time.monotonic()
    try:
        p = subprocess.run([harness, scn_path], capture_output=True, timeout=TIMEOUT)
    except subprocess.TimeoutExpired:
        return None, "hang", time.monotonic() - t
    if p.returncode != 0:
        return p.stdout, f"exit {p.returncode}", time.monotonic() - t
    return p.stdout, None, time.monotonic() - t


def norm_reason(s):
    s = re.sub(r"0x[0-9A-Fa-f]+ \(NEC [0-9A-F]+\), batch [A-P]", "X", s)
    s = re.sub(r"0x[0-9A-Fa-f]+", "X", s)
    return re.sub(r"\d+", "N", s)


def stats_of(lines):
    """what a fuzz run reports per scenario, from its trace"""
    st = {"refused": collections.Counter(), "drops_per_call": [], "lastnum_dropped": 0, "lastnum_cancelled": 0,
          "wait": collections.defaultdict(list), "max_queue": 0, "items": 0, "batches": 0}
    queued = {o["id"]: o for o in lines if o["type"] == "queued"}
    first, last = {}, {}
    drops = collections.Counter()
    for o in lines:
        t = o["type"]
        if t == "refused":
            st["refused"][norm_reason(o.get("why", "?"))] += 1
        elif t == "event":
            if o["what"] == "member-dropped":
                drops[o["id"]] += 1
            elif o["what"] == "lastnum-dropped":
                st["lastnum_dropped"] += 1
            elif o["what"] == "lastnum-cancelled":
                st["lastnum_cancelled"] += 1
        elif t == "batch":
            st["batches"] += 1
            for m in o["msgs"]:
                if m["id"]:
                    first.setdefault(m["id"], o["b"])
                    last[m["id"]] = o["b"]
    for cid, q in queued.items():
        st["items"] += 1
        if q["kind"] == "group":
            st["drops_per_call"].append((len(q["members"]), drops[cid]))
        if cid in first:
            elig = max(q["b"], q["at_b"])
            st["wait"][f"{q['kind']}/p{q['prio']}"].append(first[cid] - elig)
    # queue length over time: queued until its last message (or the end)
    end_b = next((o["b"] for o in lines if o["type"] == "end"), 0)
    delta = collections.Counter()
    for cid, q in queued.items():
        delta[q["b"]] += 1
        delta[last.get(cid, end_b) + 1] -= 1
    n = 0
    for b in sorted(delta):
        n += delta[b]
        st["max_queue"] = max(st["max_queue"], n)
    return st


def one(args):
    harness, out, seed, repeat = args
    scn = gen_scenario.generate(seed)
    path = os.path.join(out, f"seed{seed}.scn")
    with open(path, "w") as f:
        f.write(scn)
    raw, err, th = run_harness(harness, path)
    res = {"seed": seed, "err": err, "t_harness": th, "nondet": False}
    if raw is None or err:
        return res
    if repeat:
        raw2, _, _ = run_harness(harness, path)
        res["nondet"] = raw2 != raw
    t = time.monotonic()
    lines = [json.loads(l) for l in raw.splitlines() if l.strip()]
    sc = check_trace.Scenario(path)
    viol, ex, notes = check_trace.check(sc, lines, allow_refused=True)
    res["t_check"] = time.monotonic() - t
    res["bound_hits"] = len(notes)
    res["viol"] = collections.Counter(v[0] for v in viol)
    res["viol_text"] = [f"{v[0]} b={v[1]} ch={v[2]} {v[3]}" for v in viol[:20]]
    res["ex"] = ex
    res["stats"] = stats_of(lines)
    res["slots"] = next((o["rel"] for o in lines if o["type"] == "end"), 0)
    if not viol:
        os.remove(path)
    return res


def fails(harness, scn_text, rule, path):
    with open(path, "w") as f:
        f.write(scn_text)
    raw, err, _ = run_harness(harness, path)
    if raw is None or err:
        return rule == "CRASH"
    lines = [json.loads(l) for l in raw.splitlines() if l.strip()]
    viol, _, _ = check_trace.check(check_trace.Scenario(path), lines, allow_refused=True)
    return any(v[0] == rule for v in viol)


def shrink(harness, scn_text, rule, path):
    """ddmin over the traffic and book lines, keeping the header: the smallest scenario that still
    breaks the rule"""
    lines = scn_text.splitlines()
    head = [l for l in lines if not (l.startswith("@") or l.startswith("book "))]
    body = [l for l in lines if l.startswith("@") or l.startswith("book ")]
    n = 2
    while len(body) >= 2:
        chunk = max(1, len(body) // n)
        done = False
        for i in range(0, len(body), chunk):
            cand = body[:i] + body[i + chunk:]
            if fails(harness, "\n".join(head + cand) + "\n", rule, path):
                body = cand
                n = max(n - 1, 2)
                done = True
                break
        if not done:
            if chunk == 1:
                break
            n = min(n * 2, len(body))
    # (a shorter run as well)
    text = "\n".join(head + body) + "\n"
    return text


def summarize(results, wall, jobs):
    ok = [r for r in results if not r["err"]]
    tot_h = sum(r["t_harness"] for r in results)
    tot_c = sum(r.get("t_check", 0) for r in ok)
    slots = sum(r.get("slots", 0) for r in ok)
    print(f"runs {len(results)}, {wall:.0f} s wall with {jobs} workers: {len(results) / wall:.1f} scenarios/s, "
          f"{slots} time slots ({slots / 4800:.1f} h of air time)")
    print(f"per scenario: harness {tot_h / max(1, len(results)):.2f} s, checker {tot_c / max(1, len(ok)):.2f} s (cpu)")
    crashes = [r for r in results if r["err"]]
    print(f"crashes/hangs: {len(crashes)} {[(r['seed'], r['err']) for r in crashes[:10]]}")
    nd = [r["seed"] for r in ok if r["nondet"]]
    print(f"non-deterministic: {len(nd)} {nd[:10]}")
    vio = collections.Counter()
    seeds_by_rule = collections.defaultdict(list)
    for r in ok:
        for k, n in r["viol"].items():
            vio[k] += n
            seeds_by_rule[k].append(r["seed"])
    print("violations (rule: count, scenarios, first seeds):")
    for k, n in vio.most_common():
        print(f"  {k}: {n} in {len(seeds_by_rule[k])} scenarios, seeds {seeds_by_rule[k][:8]}")
    ref = collections.Counter()
    for r in ok:
        ref.update(r["stats"]["refused"])
    print("refusals by reason:")
    for k, n in ref.most_common():
        print(f"  {n:6d}  {k[:150]}")
    calls = [x for r in ok for x in r["stats"]["drops_per_call"]]
    dropped_calls = [x for x in calls if x[1]]
    print(f"group calls: {len(calls)}, with member drops: {len(dropped_calls)}; drops/members by size: ", end="")
    by = collections.defaultdict(lambda: [0, 0, 0])
    for size_, d in calls:
        k = "2" if size_ <= 2 else "3-5" if size_ <= 5 else "6-10" if size_ <= 10 else "11-20"
        by[k][0] += 1
        by[k][1] += d
        by[k][2] += size_
    print(", ".join(f"{k}: {v[1]}/{v[2]} in {v[0]} calls" for k, v in sorted(by.items())))
    print(f"lastnum dropped (TTL): {sum(r['stats']['lastnum_dropped'] for r in ok)}, "
          f"cancelled: {sum(r['stats']['lastnum_cancelled'] for r in ok)}")
    waits = collections.defaultdict(list)
    for r in ok:
        for k, v in r["stats"]["wait"].items():
            waits[k].extend(v)
    print("wait from eligible to the first transmission (time slots): kind/priority n median p90 p99 max")
    for k in sorted(waits):
        w = sorted(waits[k])
        q = lambda f: w[min(len(w) - 1, int(f * len(w)))]
        print(f"  {k:12s} {len(w):7d} {q(0.5):6d} {q(0.9):6d} {q(0.99):6d} {w[-1]:6d}")
    bh = [r["bound_hits"] for r in ok]
    print(f"starvation bound hits (DONE notes): {sum(bh)} in {sum(1 for x in bh if x)} scenarios")
    mq = sorted(r["stats"]["max_queue"] for r in ok)
    if mq:
        print(f"max queue length per scenario: median {mq[len(mq) // 2]}, max {mq[-1]}")
    ex = collections.Counter()
    for r in ok:
        ex.update(r["ex"])
    print("rule coverage (items examined over all runs):")
    print("  " + ", ".join(f"{k} {ex.get(k, 0)}" for k in check_trace.RULES))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("harness")
    ap.add_argument("out")
    ap.add_argument("--seeds", default="1-200")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--shrink", type=int, default=0, help="shrink up to K failing seeds per rule")
    ap.add_argument("--repeat-every", type=int, default=10, help="run every N-th scenario twice")
    ap.add_argument("--shrink-file", nargs=2, metavar=("SCENARIO", "RULE"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    try:
        os.nice(10)
    except OSError:
        pass
    if a.shrink_file:
        text = shrink(a.harness, open(a.shrink_file[0]).read(), a.shrink_file[1], os.path.join(a.out, "shrink.scn"))
        sys.stdout.write(text)
        return 0
    lo, hi = (int(x) for x in a.seeds.split("-"))
    tasks = [(a.harness, a.out, s, (s % a.repeat_every) == 0) for s in range(lo, hi + 1)]
    t = time.monotonic()
    with multiprocessing.Pool(a.jobs) as pool:
        results = list(pool.imap_unordered(one, tasks, chunksize=4))
    wall = time.monotonic() - t
    results.sort(key=lambda r: r["seed"])
    with open(os.path.join(a.out, "results.jsonl"), "w") as f:
        for r in results:
            f.write(json.dumps({k: v for k, v in r.items() if k != "stats"}, default=list) + "\n")
    summarize(results, wall, a.jobs)
    if a.shrink:
        by_rule = collections.defaultdict(list)
        for r in results:
            for k in r.get("viol", {}):
                by_rule[k].append(r["seed"])
        for rule, seeds in sorted(by_rule.items()):
            for s in seeds[:a.shrink]:
                path = os.path.join(a.out, f"shrink_{rule}_{s}.scn")
                text = shrink(a.harness, gen_scenario.generate(s), rule, path)
                with open(path, "w") as f:
                    f.write(text)
                print(f"shrunk {rule} seed {s}: {sum(1 for l in text.splitlines() if l.startswith(('@', 'book')))} lines -> {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
