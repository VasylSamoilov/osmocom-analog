#!/usr/bin/env python3
# The checker can fail: traces of the real scheduler (or their scenarios) changed so that each one
# breaks one rule; check_trace.py must report that rule. Seeded bugs in the scheduler itself are in
# run.sh (test_ermes_sched_seed_*).
#
# usage: mutate_check.py <test_ermes_sched> <scenario dir> <out dir>

import copy
import json
import os
import subprocess
import sys

H, S, O = sys.argv[1], sys.argv[2], sys.argv[3]
CHECK = os.path.join(S, "check_trace.py")
traces = {}


def trace(name):
    if name not in traces:
        out = subprocess.run([H, os.path.join(S, name + ".scn")], capture_output=True, text=True).stdout
        traces[name] = [json.loads(l) for l in out.splitlines() if l.strip()]
    return copy.deepcopy(traces[name])


def batches(t):
    return [o for o in t if o["type"] == "batch"]


def batch(t, b, ch=None):
    return next(o for o in batches(t) if o["b"] == b and (ch is None or o["ch"] == ch))


def move_msg(t, src, m, dst, with_ia=None):
    src["msgs"].remove(m)
    src["idle"] += m["cw"]
    dst["msgs"].append(m)
    dst["idle"] -= m["cw"]
    if with_ia:
        src["ia"].remove(with_ia)
        dst["ia"].append(with_ia)


def run(name, rule, t, scn_text=None):
    scn = os.path.join(S, name + ".scn")
    if scn_text is not None:
        scn = os.path.join(O, "mut_" + name + ".scn")
        open(scn, "w").write(scn_text)
    path = os.path.join(O, "mut_" + rule + ".jsonl")
    with open(path, "w") as f:
        for o in t:
            f.write(json.dumps(o) + "\n")
    out = subprocess.run([sys.executable, CHECK, scn, path], capture_output=True, text=True).stdout
    rules = {l.split()[0] for l in out.splitlines() if l.strip()}
    ok = rule in rules
    print(f"{'ok  ' if ok else 'FAIL'} mutation {rule}: {'caught' if ok else 'NOT caught'} ({' '.join(sorted(rules)) or 'nothing'})")
    return ok


def first(t, pred):
    for bt in batches(t):
        for m in bt["msgs"]:
            if pred(bt, m):
                return bt, m
    raise SystemExit("mutate_check: no item for a mutation")


fails = 0


def mut(name, rule, f, scn_edit=None):
    global fails
    t = trace(name)
    f(t)
    text = None
    if scn_edit:
        text = scn_edit(open(os.path.join(S, name + ".scn")).read())
    fails += not run(name, rule, t, text)


# Table 1: one codeblock less
mut("plain_pages", "CAPACITY", lambda t: batches(t)[0].update(k=batches(t)[0]["k"] - 1))
# slot 15 with 154 codewords
mut("plain_pages", "SLOT-LEN", lambda t: next(b for b in batches(t) if b["slot"] == 15).update(len=154))
# another batch type in a slot (Fig.3)
mut("plain_pages", "CH-BATCH", lambda t: batches(t)[3].update(bt="A" if batches(t)[3]["bt"] != "A" else "B"))
# initial addresses ascending
mut("group_overlap", "IA-DESC", lambda t: next(b for b in batches(t) if len({x["ia"] for x in b["ia"]}) > 1)["ia"].reverse())
# messages descending
mut("group_overlap", "MSG-ASC", lambda t: next(b for b in batches(t) if len([m for m in b["msgs"] if m["kind"] == "page"]) > 1)["msgs"].reverse())


def no_rest(t):
    bt, m = first(t, lambda b, m: m["kind"] == "rest")
    bt["msgs"].remove(m)
    bt["idle"] += m["cw"]


mut("runon", "REST", no_rest)


def runon_not_last(t):
    bt = next(b for b in batches(t) if len([m for m in b["msgs"] if m["kind"] == "page"]) > 1)
    bt["msgs"][0]["runs_on"] = 1


mut("plain_pages", "RUNON-LAST", runon_not_last)


def page_without_ia(t):
    bt, m = first(t, lambda b, m: m["kind"] == "page" and len(b["ia"]) > 1)
    bt["ia"] = [x for x in bt["ia"] if x["id"] != m["id"]]


mut("plain_pages", "IA-PER-MSG", page_without_ia)


def drop_page(t):
    bt, m = first(t, lambda b, m: m["kind"] == "page")
    bt["msgs"].remove(m)
    bt["idle"] += m["cw"]


mut("plain_pages", "IA-ORPHAN", drop_page)
mut("plain_pages", "DONE", drop_page)


def pointer_without_ia(t):
    bt, m = first(t, lambda b, m: m["kind"] == "pointer")
    for b in batches(t):
        b["ia"] = [x for x in b["ia"] if not (x["for"] == "stage1" and x["la"] == m["la"] and x["id"] == m["id"])]


mut("group_overlap", "PTR-AFTER-IA", pointer_without_ia)


def text_before_pointer(t):
    # a call with pointers in several batches: its text into the batch of the first pointer
    ptr = {}
    for b in batches(t):
        for m in b["msgs"]:
            if m["kind"] == "pointer":
                ptr.setdefault(m["id"], []).append(b)
    cid = next(c for c, bl in ptr.items() if len({b["b"] for b in bl}) > 1)
    src, m = first(t, lambda b, m: m["kind"] == "text" and m["id"] == cid)
    move_msg(t, src, m, ptr[cid][0])


mut("group_overlap", "TEXT-AFTER-PTR", text_before_pointer)


def text_late(t):
    src, m = first(t, lambda b, m: m["kind"] == "text")
    move_msg(t, src, m, batch(t, src["b"] + 20, src["ch"]))


mut("group_overlap", "TEXT-15-MEMBER", text_late)
mut("group_overlap", "TEXT-NUM0", lambda t: first(t, lambda b, m: m["kind"] == "text")[1].update(num=5))
mut("group_overlap", "SAME-CTA", lambda t: first(t, lambda b, m: m["kind"] == "pointer")[1].update(ctap=9))


def ctap_clash(t, need_ptr):
    # two calls: the later one's CTAP set to the earlier one's while its members still search
    calls = {}
    for b in batches(t):
        for x in b["ia"]:
            if x["for"] == "stage1":
                calls.setdefault(x["id"], {"ia": [], "text": None, "ptr": []})["ia"].append(b["b"])
        for m in b["msgs"]:
            if m["kind"] == "text":
                calls.setdefault(m["id"], {"ia": [], "text": None, "ptr": []})["text"] = b["b"]
            if m["kind"] == "pointer":
                calls.setdefault(m["id"], {"ia": [], "text": None, "ptr": []})["ptr"].append(b["b"])
    ids = sorted((c for c in calls if calls[c]["text"] is not None and calls[c]["ia"]), key=lambda c: calls[c]["text"])
    for a in ids:
        for bb in ids:
            if bb == a or calls[bb]["text"] < calls[a]["text"]:
                continue
            if calls[bb]["text"] < max(calls[a]["ia"]) + 16 and (not need_ptr or min(calls[bb]["ptr"]) < calls[a]["text"]):
                ca = next(m["ctap"] for b in batches(t) for m in b["msgs"] if m["kind"] == "text" and m["id"] == a)
                for b in batches(t):
                    for m in b["msgs"]:
                        if m["id"] == bb and m["kind"] in ("text", "pointer"):
                            m["ctap"] = ca
                return
    raise SystemExit("mutate_check: no two calls for a CTAP clash")


mut("ctap17", "CTAP-REUSE", lambda t: ctap_clash(t, False))
mut("ctap17", "CTAP-REALLOC", lambda t: ctap_clash(t, True))
mut("plain_pages", "NUM", lambda t: first(t, lambda b, m: m["kind"] == "page")[1].update(num=7))


def sub_number(t):
    seen = set()
    for b in batches(t):
        for m in b["msgs"]:
            if m["kind"] == "sub":
                if m["id"] in seen:
                    m["num"] = m["num"] % 31 + 1
                    return
                seen.add(m["id"])


mut("long_interleaved", "NUM", sub_number)


def sub_link(t):
    seen = set()
    for b in batches(t):
        for m in b["msgs"]:
            if m["kind"] == "sub":
                if m["id"] in seen:
                    m["link"] += 7
                    return
                seen.add(m["id"])


mut("long_interleaved", "SUB", sub_link)


def sub_late(t):
    # the last submessage of the HNL 1 receiver four minutes later (same slot and channel)
    src, m = None, None
    for b in batches(t):
        for x in b["msgs"]:
            if x["kind"] == "sub" and x["la"] == "0x222225":
                src, m = b, x
    ia = next(x for x in src["ia"] if x["id"] == m["id"])
    move_msg(t, src, m, batch(t, src["b"] + 16 * 5 * 4, src["ch"]), ia)


mut("long_interleaved", "SUB-SPACING", sub_late)


def inactive_cycle(t):
    bt = next(b for b in batches(t) if any(x["la"] == "0x00000E" for x in b["ia"]))
    bt["cycle"] = 1


mut("hour_wrap", "HNL", inactive_cycle)


def inactive_subsequence(t):
    bt = next(b for b in batches(t) if any(x["la"] == "0x000101" for x in b["ia"]))
    bt["ssn"] = 1


mut("sm", "SM", inactive_subsequence)
# (the checker is told channel 9 carries FSN 8-15: the receivers of FSN 0-7 it carried are wrong there)
mut("group_two_channels", "FSN", lambda t: None, lambda s: s.replace("channel 9 fsi=28", "channel 9 fsi=29"))
mut("group_overlap", "PAD", lambda t: next(b for b in batches(t) if b["pad"]).update(pad=0, apt=5))
mut("options", "KEYS", lambda t: next(o for o in t if o["type"] == "queued" and o["at_b"] >= 0).update(at_b=10 ** 6))
mut("lastnum_filler", "LASTNUM-AUTO", lambda t: None, lambda s: s.replace("lastnum-interval=60", "lastnum-interval=600"))


def member_page(t):
    # a page to a non-member during a call becomes one to a member of that call
    claims = {e["id"]: e["b"] for e in t if e["type"] == "event" and e["what"] == "ctap" and e["why"].startswith("free -> addressing")}
    members = {o["id"]: o["members"] for o in t if o["type"] == "queued" and o["kind"] == "group"}
    for b in batches(t):
        for m in b["msgs"]:
            if m["kind"] != "page":
                continue
            for cid, cb in claims.items():
                if cb <= b["b"] <= cb + 8 and m["la"] not in members[cid]:
                    m["la"] = members[cid][0]
                    return
    raise SystemExit("mutate_check: no page during a call")


mut("group_overlap", "MEMBER-EXCL", member_page)


def member_sub_runs_on(t):
    # every submessage runs on: one of them is a member's during its call (its long message begun
    # before the call goes on between the entries, but must not run on)
    for b in batches(t):
        for m in b["msgs"]:
            if m["kind"] == "sub":
                m["runs_on"] = 1


mut("edition2", "MEMBER-EXCL", member_sub_runs_on)
# the trace without --long-exclusive (a page between the submessages to the receiver) checked as
# one with it
mut("long_interleaved", "LONG-EXCL", lambda t: None, lambda s: s.replace("channel 1\n", "opt long-exclusive=1\nchannel 1\n", 1))


def prio_late(t):
    # the priority 1 page of the batch with priorities 1, 2, 3 one subsequence later
    q = next(o for o in t if o["type"] == "queued" and o["prio"] == 1 and o["la"] == "0x00002B")
    src, m = first(t, lambda b, x: x["id"] == q["id"])
    ia = next(x for x in src["ia"] if x["id"] == m["id"])
    move_msg(t, src, m, batch(t, src["b"] + 16, src["ch"]), ia)
    # (and its room taken - by the lower priorities, as far as the trace tells: none left unused.
    # Room left unused is PACK; this one fits only without the lower ones)
    src["idle"] = 0


mut("plain_pages", "PRIO", prio_late)


def pack_left_out(t):
    # a page that fitted moved to the next batch of its type: left out with the room unused
    src, m = first(t, lambda b, x: x["kind"] == "page" and b["idle"] > x["cw"] + 9)
    ia = next(x for x in src["ia"] if x["id"] == m["id"])
    move_msg(t, src, m, batch(t, src["b"] + 16, src["ch"]), ia)


mut("plain_pages", "PACK", pack_left_out)


def move_id_on(qid, room_to=None):
    # the message qid one subsequence later (the next batch of its type); room_to: its room given
    # to that message of the batch (none left unused: not PACK)
    def f(t):
        src, m = first(t, lambda b, x: x["id"] == qid and x["kind"] in ("page", "sub"))
        ia = next(x for x in src["ia"] if x["id"] == m["id"])
        move_msg(t, src, m, batch(t, src["b"] + 16, src["ch"]), ia)
        if room_to is not None:
            o = next(x for x in src["msgs"] if x["id"] == room_to)
            o["cw"] += src["idle"]
            src["idle"] = 0
    return f


# the aged priority 2 page (id 1, in class 1 by then) left out where it was to go, its room taken
# by a fresh priority 1 page (id 19, running on); the priority 1 page at its delivery deadline
# (id 18) left out
mut("due_aging", "NO-STARVE", move_id_on(1, 19))
mut("due_aging", "DUE", move_id_on(18))
mut("options", "VISITOR-PRIO", lambda t: next(o for o in t if o["type"] == "queued" and o["ext"]).update(prio=1))
mut("idle_hour", "ETI", lambda t: next(b for b in batches(t) if b["eti"]).update(eti=0))
mut("idle_hour", "SI-NET", lambda t: batches(t)[5].update(bai=0))
mut("idle_hour", "SSI-HOLD", lambda t: batches(t)[7].update(ssit=1 - batches(t)[7]["ssit"]))
mut("idle_hour", "SSI-TIME", lambda t: next(b for b in batches(t) if b["ssit"] == 0).update(ssif=next(b for b in batches(t) if b["ssit"] == 0)["ssif"] ^ (1 << 6)))


def no_zone(t):
    # one batch type of one channel never gets SSIT 0000
    bl = [b for b in batches(t) if b["ch"] == batches(t)[0]["ch"] and b["bt"] == "C"]
    for b in bl:
        b["ssit"] = 1


mut("idle_hour", "ZONE-HOURLY", no_zone)
mut("options", "DEFERRED-PRIO", lambda t: next(o for o in t if o["type"] == "queued" and o["at_b"] >= 0).update(prio=1))
mut("plain_pages", "REFUSED", lambda t: t.insert(1, {"type": "refused", "rel": 0, "b": t[0]["b"], "line": 1, "text": "x", "why": "test"}))

sys.exit(1 if fails else 0)
