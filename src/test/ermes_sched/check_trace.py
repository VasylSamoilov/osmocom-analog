#!/usr/bin/env python3
# ERMES scheduler invariant checker: reads a scenario and the trace of test_ermes_sched
# (docs/ERMES-TRACE.md) and checks the rules below. Written from the standard (ETS 300 133-2/-4/-5,
# page images) and the user's decisions in docs/ERMES.md, not from scheduler.c.
#
# usage: check_trace.py <scenario.scn> <trace.jsonl> [--rules]
# Prints one line per violation: "<rule> b=<time slot> ch=<channel> <text>"; exit 1 if any.
#
# Rule classes: STD = the standard (clause, page of the PNG), OBS = observed on a real receiver,
# USER = a decision of the user (docs/ERMES.md), recorded as rules for the scheduler.

import json
import sys

RULES = {
    # --- STD ---
    "CAPACITY": "STD -4 Table 1 p.13, Fig.4: 5 + I + J + 9K = batch length; J = 9 - MOD(4+I, 9); "
                "K <= (149|185 - I - J)/9; I <= 139; the message partition is K whole codeblocks (§5.5 p.18)",
    "CH-BATCH": "STD -4 §4.1 p.10, Fig.3 p.11: the batch type of a time slot on each channel (channel 01 slot 0 = A, "
                "03 = P, 05 = O, ..., 15, 16, 14, ..., 02 = B)",
    "SLOT-LEN": "STD -4 Table 1 note 2 p.13: the last batch of a subsequence (slot 15) 190 codewords, the others 154",
    "IA-DESC": "STD -4 §5.4 p.18: highest initial address first, the others in descending order",
    "IA-TYPE": "STD -4 §5.4 p.18, §10.2 p.31: an initial address only in its own batch type",
    "IA-PER-MSG": "STD -4 §10.2 p.31: the initial address once for each message, the message in the same or a "
                  "subsequent batch; §10.8.1 p.34: within 12 s (+0..+15 batches) of its initial address batch",
    "IA-ORPHAN": "STD -4 §10.2 p.31, §10.3 p.32: an initial address is followed by its message (an individual "
                 "message or, for a group member, its pointer)",
    "REST": "STD -4 §10.5 p.34: a message that commences in one batch continues in the next immediately after "
            "the address partition (first in the message partition), no delimiter between; only after a run-on",
    "RUNON-LAST": "STD -4 §10.5 p.34: a message that runs on fills its batch to the end (the last one, no idle "
                  "codewords after it)",
    "PTR-AFTER-IA": "STD -4 §10.3 p.32: stage 2 (the pointer) after stage 1 in a subsequent batch (with "
                    "--group-fig16 the same batch, -5 §7.8 Fig.16), within the member's 12 s (§10.8.2 p.35: +1..+15)",
    "TEXT-AFTER-PTR": "STD -4 §10.3 p.32: stage 3 (the text to the CTA) after the member's stage 2",
    "TEXT-NUM0": "STD -4 §10.3 p.32: the text to the CTA with the dummy message number 00000",
    "SAME-CTA": "STD -4 §10.3 p.32: all receivers of a group receive the same CTA (one CTAP per call)",
    "TEXT-15-MEMBER": "STD -4 §10.8.2 p.35: a member ceases its search 12 s from the start of its initial address "
                      "batch: the text commences within +15 batches of each member's initial address",
    "TEXT-15-FIRST": "STD -5 §7.8 p.23 ('a group message which appears in any batch before the next addressing "
                     "opportunity on that channel') and the purpose of -4 §10.8.2 p.35 (each member within its own "
                     "12 s): per channel, the text commences within +15 batches of the first member's initial "
                     "address on that channel (user decision 2026-11-28; the literal -4 §10.8.2 sentence counts "
                     "from the first member of the whole group, which over several channels can be earlier)",
    "CTAP-REUSE": "STD -4 §10.8.2 p.35, Fig.22: a text to a CTA commences only when every member of the previous "
                  "group on that CTAP has timed out (+16 from the batch of its last member's initial address)",
    "CTAP-REALLOC": "STD -4 §10.8.2 p.35: the group address can be reallocated after the transmission of the "
                    "previous group message has commenced (a pointer to a CTAP before that is a violation)",
    "NUM": "STD -2 §4.3.1.3 p.18, -4 §10.2 p.31: per receiver the message number goes up by one (1..31); "
           "retransmission keeps it (-2 §4.3.1.3.1 p.18); the lastnum carries the latest (-2 §4.3.1.3.3 p.20); "
           "all submessages one number (-4 §10.4 p.33); a receiver with its numbering deactivated (book "
           "numbering=0, edition=2, an edition 2 network) gets 00000 on all and no lastnum (-4 Table 8 p.19)",
    "SUB": "STD -4 §10.4 p.33: submessages in order, the link counter the bits still to send, down to the last; "
           "AIT 000/110 on the first only in the form of edition 2 (alpha2, numeric2), 001 in all in that of "
           "edition 1 (alpha, numeric; -4 ed.1 §11.4 p.30)",
    "SUB-SPACING": "STD -4 §10.4 p.34: the time between submessages not more than from the start of an active "
                   "cycle to the start of the next (HNL/ENL) plus one minute",
    "HNL": "STD -4 §11.4 p.36 Table 19: initial addresses only in the receiver's active cycles (the HNL (home) / "
           "ENL (visitor, EB 1) LSBs of the cycle number and of the initial address match; defaults 000, 010)",
    "SM": "STD -4 §11.3 p.35: initial addresses only in the subsequences of the receiver's subsequence mask "
          "(book sm= at home, esm= a visitor, EB 1; MSB = subsequence 4; default 11111)",
    "FSN": "STD -4 §9.2 p.29-30 Fig.18: a receiver's messages only on a channel whose FSI subset has its FSN",
    # --- OBS ---
    "MSG-ASC": "OBS NEC PA3E6-1A 2026-11-27 (docs/ERMES.md 'Order of messages in a batch'): messages in ascending "
               "order of local address, last=1 pages after all",
    "PAD": "OBS NEC PA3E6-1A 2026-11-27 and PDW (docs/ERMES.md Group calls; the PAD of the receiver tests, "
           "-5 §7.1.2 Fig.4 p.17, §7.8 Fig.16 p.23): a batch with a "
           "message partition in use but no initial address gets a PAD; a PAD only then",
    # --- USER ---
    "MEMBER-EXCL": "USER (docs/ERMES.md Group calls, Members): from the call's start until the batch after the "
                   "text has gone out on its channel a member gets no other page and no lastnum (a rest already "
                   "running and the submessages of a long message under way go on, but such a submessage never "
                   "runs on: docs/SDR-CLOCK-CALIBRATION.md 'a member with open entries never runs on')",
    "LONG-EXCL": "USER (--long-exclusive, docs/ERMES.md Long messages): after a long message's first submessage "
                 "until its last its receiver gets nothing else - no page, lastnum, other long message's "
                 "submessage, nor a group call's initial address or pointer",
    "MEMBER-ONE-CALL": "USER (docs/ERMES.md Members): a receiver is in one call at a time: its initial address for "
                       "a second call only after the first call's text has gone out on its channel",
    "ENTRY-FIRST": "USER (docs/ERMES.md With other traffic): only a rest already running comes before the group "
                   "entries; no new message gets ahead of them (an entry that waits in a batch where a new "
                   "message commenced, and would have fitted without the new ones; the messages due go before "
                   "the entries with slack: DEFER-EDF)",
    "DEFER-EDF": "USER (2026-11-28, earliest deadline first): a group entry is deferred ('entry-deferred') only "
                 "for a message due (DUE), which commences in that batch or was pushed there (an overload), "
                 "or, for a text that would run on, a submessage in the next one, its last chance; the entry's "
                 "own +15 is then checked by TEXT-15-* and PTR-AFTER-IA",
    "RUNON-ALLOWED": "USER (docs/ERMES.md With other traffic; a7d6f57, 2026-11-28): a page to another receiver may "
                     "run on if its rest leaves the next batch room for what is due in it - the group entries "
                     "due there (initial addresses, pointers, a text) and the submessages whose last chance it "
                     "is; otherwise any rest. A page at the head of the line that could have commenced (whole, or "
                     "running on so) did not",
    "ETI": "STD -4 §9.4 p.30: ETI = 1 exactly when an initial address of an external receiver (EB 1) is in the "
           "batch ('When the ETI is set to 1, one or several initial addresses of external receivers shall be "
           "sent in the batch'; valid for that batch only)",
    "SI-NET": "STD -4 §5.3.1 Fig.5 p.15, §9.2 p.29-30, §9.3 p.30: the SI carries the channel's FSI and the "
              "network's paging area and BAI as configured (scenario: channel fsi=, opt pa= bai=)",
    "SSI-HOLD": "USER (our choice fe19b69, docs/SSI_TIME_RULES.md; the standard sets no schedule for an I1 01.00 "
                "network): SSIT 0000 in every batch of an even subsequence of the hour (5 x cycle + subsequence), "
                "0001 in the odd ones",
    "SSI-VERSION": "STD -4 ed.2 §5.3.2.1 p.16, §5.3.2.4 Fig.9 p.17, §4.6.1 p.14: with a network version (opt "
                   "network-version=, >= 02.01) the 13 SSI types in turn, one a batch, SSIT 0010 the version "
                   "(MVR1 7, SVR1 7 bits), the reserved ones zero",
    "SSI-TIME": "STD -4 §5.3.2.2-5.3.2.3 Fig.7-8 p.17: SSIT 0000 carries the local hour and day of the month, 0001 "
                "the weekday (1 = Monday) and month (the harness runs on 2026-11-28 in UTC)",
    "ZONE-HOURLY": "STD -4 §5.3.1.1 p.16: the zone is sent in the SSI at least once per hour to every pager (every "
                   "batch type of every channel gets SSIT 0000 within any 3600 s)",
    "PRIO":"STD -2 §4.3.2 p.21 ('enables certain messages to be sent before or after other messages in a "
            "queuing situation'), §4.3.2.1 p.21, §4.3.2.2 p.22: level 1 sent on the radio path before traffic of "
            "lower priority (level 2 before 3). Since the packing (user 2026-11-28) read as: the room goes to the "
            "higher priority first - a message left out would not have fitted even with every one of a lower "
            "priority in that batch taken out (one that can't go steps aside; a lower one may fill the room it "
            "can't use)",
    "PACK": "USER (2026-11-28, docs/ERMES.md 'Filling a batch'): no eligible message that would have fitted in "
            "the room a batch left unused is left out (as one per receiver in order, last=1, --long-exclusive, "
            "a message running on last in the air order)",
    "DUE": "USER (2026-11-28, 'what should go in this batch goes there'): a message due in a batch - a "
           "submessage one chance before its spacing limit (-4 §10.4 p.34), a first transmission at its "
           "delivery deadline (-2 §6.2.6 p.42: priority 1 1 min under 2 800 bits, else 2.5 min; 3 24 h) - is "
           "left out only when it would not fit even with every message of a lower rank taken out (the "
           "rest running on, the group entries without slack, due ones of a higher place: spacing, then "
           "priority), and then the scheduler says so (due-pushed)",
    "NO-STARVE": "USER (2026-11-29, aging): a message left out of 4 batches of its type it could go in "
                 "(scheduler.c ERMES_AGED_STEP) goes up one priority class (3 -> 2 -> 1), again after 4 more; "
                 "in a class the aged ones before the fresh ones: an aged message left out would not have "
                 "fitted even without the messages below it (fresh ones of its class now, lower classes)",
    "VISITOR-PRIO": "STD -2 §4.3.2.1 p.21: level 1 traffic receives level 2 when routed to a visited network "
                    "(a visitor, EB 1, is never queued with priority 1)",
    "DEFERRED-PRIO": "STD -2 §4.3.6.2 p.32, §4.3.2.1 p.22: when deferred delivery is activated, priority 1 "
                     "cannot be activated (no page with at= is queued with priority 1)",
    "REFUSED":"USER (harness): a scenario line is refused only where the scenario says so (@N!), with the "
               "program's reason",
    "KEYS": "STD -2 §4.3.6.2 p.32: deferred delivery not before the time given (at=); USER (FIFO keys, "
            "docs/ERMES.md): cycle= / ssn= only in that cycle / subsequence; last=1 a batch-wide placement key: "
            "behind every message without it (several last=1 pages to different receivers share the end of "
            "a batch, ascending; user 2026-11-28)",
    "LASTNUM-AUTO": "USER/operator (-2 §4.3.1.3.3 p.20: optional, 'assumed to take place during low traffic "
                    "time', on a registration basis, only when the message number is provided; the interval is "
                    "ours, docs/ERMES.md; -3 §6.1.3.12 cited in the code, page not opened): an automatic lastnum only to a "
                    "book receiver with lastnum=1 and a number, --lastnum-interval after its last message or lastnum",
    "DONE": "USER (best effort, no starvation): every queued item is sent completely (every member a pointer "
            "or a logged drop reason, the text on each of their channels, every retransmission) or dropped "
            "with a logged reason. A first transmission later than 80 x P + 64 time slots after it became "
            "eligible (P = the longest active cycle period of its receivers, in cycles), or an item still "
            "queued that long at the end, is a note (BOUND), not a violation: under heavy traffic it is no "
            "fault; RUNON-ALLOWED and PRIO say whether the head of the line could have gone",
}

CW_S = 30.0 / 6250.0


def seconds(b):
    """Start of time slot b in seconds from slot 0 of the hour (-4 Table 1 p.13: 154 codewords, the
    last of each subsequence 190; 2500 codewords = 12 s, §4.5 p.14). The checker's own conversion."""
    return (b // 16) * 12.0 + (b % 16) * 154 * CW_S


CH_ORDER = [1, 3, 5, 7, 9, 11, 13, 15, 16, 14, 12, 10, 8, 6, 4, 2]    # -4 Fig.3 p.11, top to bottom


def batch_letter(ch, slot):
    return chr(ord("A") + (slot - CH_ORDER.index(ch)) % 16)


def apt(i):
    return 9 - ((4 + i) % 9)


def kmax(slot, i):
    return ((185 if slot == 15 else 149) - i - apt(i)) // 9


def fsi_subset(fsi):
    """-4 Fig.18 p.30: the FSNs of an FSI"""
    if fsi <= 15:
        return {fsi}
    if fsi <= 23:
        lo = (fsi - 16) * 2
        return {lo, lo + 1}
    if fsi <= 27:
        lo = (fsi - 24) * 4
        return set(range(lo, lo + 4))
    if fsi <= 29:
        lo = (fsi - 28) * 8
        return set(range(lo, lo + 8))
    return set(range(16))


def active_cycle(ia, n, cycle):
    """-4 §11.4 p.36 Table 19"""
    m = (1 << n) - 1
    return (cycle & m) == (ia & m)


def cycle_gap_max(ia, n):
    """the longest time between the starts of two active cycles, in cycles"""
    act = [c for c in range(120) if active_cycle(ia, n, c % 60)]
    return max(b - a for a, b in zip(act, act[1:]))


BOOK_DEFAULT = {"number": 0, "hnl": -1, "enl": -1, "sm": 0b11111, "esm": 0b11111, "fsn": -1, "lastnum": 0,
                "numbering": 1, "edition": 1}


class Scenario:
    def __init__(self, path):
        self.channels = []
        self.book = {}
        self.opt = {"lastnum-interval": 3600.0, "lastnum-ttl": 600.0, "group-fig16": 0, "long-exclusive": 0}
        self.refuse = set()     # line numbers of "@N! ..." lines: to be refused
        self.start_hour = 12    # (start-slot: hour 12 of 2026-11-28, UTC)
        with open(path) as f:
            for lineno, line in enumerate(f, 1):
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                w = line.split()
                if w[0].startswith("@") and w[0].endswith("!"):
                    self.refuse.add(lineno)
                if w[0] == "start":
                    self.start_hour = int(w[1].split(":")[0])
                if w[0] == "channel":
                    fsi = 30
                    for t in w[2:]:
                        if t.startswith("fsi="):
                            fsi = int(t[4:])
                    self.channels.append((int(w[1]), fsi))
                elif w[0] == "book":
                    la = int(w[1], 0)
                    e = self.book.setdefault(la, dict(BOOK_DEFAULT))
                    for t in w[2:]:
                        k, v = t.split("=", 1)
                        if k in ("number", "hnl", "enl", "fsn", "lastnum", "numbering", "edition"):
                            e[k] = int(v)
                        elif k in ("sm", "esm"):
                            e[k] = int(v, 2)
                elif w[0] == "opt":
                    for t in w[1:]:
                        k, v = t.split("=", 1)
                        self.opt[k] = v if k == "network-version" else float(v)
        if not self.channels:
            self.channels = [(1, 30)]

    def entry(self, la):
        return self.book.get(la, BOOK_DEFAULT)

    def numbering_off(self, la):
        """book numbering=0 honoured: edition=2 on an edition 2 network (-4 Table 8 p.19)"""
        e = self.entry(la)
        return not e["numbering"] and e["edition"] >= 2 and "network-version" in self.opt

    def level(self, la, ext):
        e = self.entry(la)
        if ext:
            return 2 if e["enl"] < 0 else e["enl"]
        return 0 if e["hnl"] < 0 else e["hnl"]

    def sm_ok(self, la, ext, ssn):
        """-4 §11.3 p.35: bit n of the SM = subsequence n"""
        e = self.entry(la)
        return bool((e["esm" if ext else "sm"] >> ssn) & 1)

    def fsn_ok(self, la, ch):
        fsn = self.entry(la)["fsn"]
        if fsn < 0:
            return True
        return fsn in fsi_subset(dict(self.channels)[ch])

    def member_channel(self, la):
        for ch, _ in self.channels:
            if self.fsn_ok(la, ch):
                return ch
        return None


def nextnum(n):
    return n % 31 + 1


def main():
    if len(sys.argv) >= 2 and sys.argv[1] == "--rules":
        for k, v in RULES.items():
            print(f"{k}: {v}")
        return 0
    stats = None
    if len(sys.argv) == 5 and sys.argv[3] == "--stats":
        stats = sys.argv[4]
    elif len(sys.argv) != 3:
        print("usage: check_trace.py <scenario.scn> <trace.jsonl> [--stats <file>] | --rules", file=sys.stderr)
        return 2
    sc = Scenario(sys.argv[1])
    lines = [json.loads(l) for l in open(sys.argv[2]) if l.strip()]
    viol, ex, notes = check(sc, lines)
    for rule, b, ch, text in sorted(viol, key=lambda x: (x[1], x[0])):
        print(f"{rule} b={b} ch={ch} {text}")
    for rule, b, ch, text in notes:
        print(f"note: {rule} b={b} ch={ch} {text}", file=sys.stderr)
    if stats:
        with open(stats, "w") as f:
            for r in RULES:
                f.write(f"{r} {ex.get(r, 0)}\n")
    return 1 if viol else 0


def check(sc, lines, allow_refused=False):
    """the rules on a trace (a list of its JSON objects): (violations, items examined per rule, notes:
    waits past the DONE bound - under heavy traffic they are not a fault, the head-of-the-line rules
    say whether a page could have gone; the fuzzer counts them);
    allow_refused: refusals are not violations (the fuzzer counts them instead)"""
    viol = []
    notes = []
    ex = {}         # rule -> items it examined (--stats; run.sh: a rule a scenario names must examine some)

    def v(rule, b, ch, text):
        viol.append((rule, b, ch, text))

    def c(*rules):
        for r in rules:
            ex[r] = ex.get(r, 0) + 1

    queued = {}
    events = []
    batches = []
    end = None
    for o in lines:
        t = o["type"]
        if t == "queued":
            queued[o["id"]] = o
        elif t == "event":
            events.append(o)
        elif t == "batch":
            batches.append(o)
        elif t == "end":
            end = o
    by_ch = {}
    for bt in batches:
        by_ch.setdefault(bt["ch"], []).append(bt)
    la_ext = {}
    for q in queued.values():
        la_ext[int(q["la"], 16)] = q["ext"]

    # ---- per batch structure ----
    zone_seen = {}
    for ch, bl in by_ch.items():
        prev = None
        for bt in bl:
            b, slot, n = bt["b"], bt["slot"], len(bt["ia"])
            ip = n + bt["pad"]
            c("CH-BATCH", "SLOT-LEN", "CAPACITY")
            if n >= 2:
                c("IA-DESC")
            if bt["pad"] or (not n and bt["msgs"]):
                c("PAD")
            if len([m for m in bt["msgs"] if m["kind"] != "rest"]) >= 2:
                c("MSG-ASC")
            if any(m.get("runs_on") for m in bt["msgs"]):
                c("RUNON-LAST")
            if any(m["kind"] == "rest" for m in bt["msgs"]):
                c("REST")
            # system information
            c("ETI", "SI-NET", "SSI-HOLD", "SSI-TIME")
            eti = int(any(x.get("ext") for x in bt["ia"]))
            if bt["eti"] != eti:
                v("ETI", b, ch, f"ETI {bt['eti']}, external initial addresses: {eti}")
            if bt["fsi"] != dict(sc.channels)[ch] or bt["bai"] != int(sc.opt.get("bai", 0)) \
               or bt["pa"] != int(sc.opt.get("pa", 0)):
                v("SI-NET", b, ch, f"FSI {bt['fsi']} BAI {bt['bai']} PA {bt['pa']}")
            if "network-version" in sc.opt:
                # an edition 2 network: the 13 SSI types in turn, one a batch, and SSIT 0010 the
                # version, MVR1 7 + SVR1 7 bits
                c("SSI-VERSION")
                mvr, svr = (int(x) for x in sc.opt["network-version"].split("."))
                if prev is not None and bt["ssit"] != (prev["ssit"] + 1) % 13:
                    v("SSI-VERSION", b, ch, f"SSIT {bt['ssit']} after {prev['ssit']}, not the next of the 13")
                if bt["ssit"] == 2 and bt["ssif"] != (mvr << 7 | svr):
                    v("SSI-VERSION", b, ch, f"SSIT 0010 {bt['ssif'] >> 7}.{bt['ssif'] & 127}, the network's {mvr}.{svr}")
                if bt["ssit"] > 2 and bt["ssif"]:
                    v("SSI-VERSION", b, ch, f"reserved SSIT {bt['ssit']} with {bt['ssif']}, not zero")
            else:
                want = ((bt["cycle"] * 5 + bt["ssn"]) & 1)
                if bt["ssit"] != want:
                    v("SSI-HOLD", b, ch, f"SSIT {bt['ssit']} in subsequence {bt['cycle'] * 5 + bt['ssn']} of the hour")
            hours = sc.start_hour + b // 4800
            hour, day = hours % 24, 28 + hours // 24
            wday = (5 + hours // 24) % 7 + 1        # 2026-11-28 is a Saturday (6, Monday = 1)
            month = 11 if day <= 30 else 12
            day = day if day <= 30 else day - 30
            f = bt["ssif"]
            if bt["ssit"] == 0 and ((f >> 6) & 31, (f >> 1) & 31) != (hour, day):
                v("SSI-TIME", b, ch, f"SSIT 0000 hour {(f >> 6) & 31} day {(f >> 1) & 31}, network time {hour} h day {day}")
            if bt["ssit"] == 1 and ((f >> 11) & 7, (f >> 7) & 15) != (wday, month):
                v("SSI-TIME", b, ch, f"SSIT 0001 weekday {(f >> 11) & 7} month {(f >> 7) & 15}, network time {wday}/{month}")
            if bt["ssit"] == 0:
                zone_last = zone_seen.get((ch, bt["bt"]))
                start_s = seconds(bl[0]["b"])
                gap = seconds(b) - (seconds(zone_last) if zone_last is not None else start_s)
                c("ZONE-HOURLY")
                if gap > 3600:
                    v("ZONE-HOURLY", b, ch, f"batch {bt['bt']}: SSIT 0000 {gap:.0f} s after the one before")
                zone_seen[(ch, bt["bt"])] = b
            if bt["bt"] != batch_letter(ch, slot):
                v("CH-BATCH", b, ch, f"slot {slot} carries batch {bt['bt']}, Fig.3: {batch_letter(ch, slot)}")
            if bt["len"] != (190 if slot == 15 else 154):
                v("SLOT-LEN", b, ch, f"slot {slot} has {bt['len']} codewords")
            if ip > 139 or bt["apt"] != apt(ip) or bt["k"] > kmax(slot, ip) \
               or 5 + ip + bt["apt"] + 9 * bt["k"] != bt["len"]:
                v("CAPACITY", b, ch, f"I={n} PAD={bt['pad']} J={bt['apt']} K={bt['k']} len={bt['len']}")
            used = sum(m["cw"] for m in bt["msgs"]) + bt["idle"]
            if not (bt["msgs"] and bt["msgs"][0]["kind"] == "rest"):
                used += 1
            if used != 9 * bt["k"]:
                v("CAPACITY", b, ch, f"message partition {used} codewords, K={bt['k']}")
            ias = [int(x["ia"], 16) for x in bt["ia"]]
            if any(ias[i] < ias[i + 1] for i in range(len(ias) - 1)):
                v("IA-DESC", b, ch, f"initial addresses {[hex(x) for x in ias]}")
            for x in bt["ia"]:
                la = int(x["la"], 16)
                c("IA-TYPE", "HNL", "SM", "FSN")
                if (la & 0xF) != ord(bt["bt"]) - ord("A") or int(x["ia"], 16) != la >> 4:
                    v("IA-TYPE", b, ch, f"{x['la']} in batch {bt['bt']}")
                if not active_cycle(la >> 4, sc.level(la, la_ext.get(la, 0)), bt["cycle"]):
                    v("HNL", b, ch, f"{x['la']} initially addressed in cycle {bt['cycle']}")
                if not sc.sm_ok(la, la_ext.get(la, 0), bt["ssn"]):
                    v("SM", b, ch, f"{x['la']} initially addressed in subsequence {bt['ssn']}")
                if not sc.fsn_ok(la, ch):
                    v("FSN", b, ch, f"{x['la']} on channel {ch}")
            newm = [m for m in bt["msgs"] if m["kind"] != "rest"]
            if bt["pad"] and n:
                v("PAD", b, ch, "a PAD next to initial addresses")
            if not n and bt["msgs"] and not bt["pad"]:
                v("PAD", b, ch, "a message partition in use, no initial address, no PAD")
            if bt["pad"] and not bt["msgs"]:
                v("PAD", b, ch, "a PAD in an idle batch")
            # order on the air
            for i in range(len(newm) - 1):
                a, d = newm[i], newm[i + 1]
                ka = (a.get("last", 0), int(a["la"], 16))
                kd = (d.get("last", 0), int(d["la"], 16))
                if ka > kd and not a["runs_on"]:
                    v("MSG-ASC", b, ch, f"{a['la']} before {d['la']}")
            # rest
            ran_on = prev and prev["msgs"] and prev["msgs"][-1].get("runs_on") or \
                (prev and prev["msgs"] and prev["msgs"][-1]["kind"] == "rest" and not prev["msgs"][-1]["ends"])
            for i, m in enumerate(bt["msgs"]):
                if m["kind"] == "rest" and (i != 0 or not ran_on):
                    v("REST", b, ch, f"a rest of {m['id']} not first or not after a run-on")
                if m.get("runs_on") and (i != len(bt["msgs"]) - 1 or bt["idle"]):
                    v("RUNON-LAST", b, ch, f"{m['la']} runs on but is not last or the batch has idle room")
            if ran_on:
                if not bt["msgs"] or bt["msgs"][0]["kind"] != "rest":
                    v("REST", b, ch, "the message of the batch before does not continue here")
                else:
                    r = bt["msgs"][0]
                    if not r["ends"] and (len(bt["msgs"]) != 1 or bt["idle"]):
                        v("REST", b, ch, "a rest that does not end shares its batch")
                    pm = prev["msgs"][-1]
                    if r["id"] != pm["id"]:
                        v("REST", b, ch, f"the rest of {r['id']}, but {pm['id']} ran on")
            prev = bt
        # (and to the end of the run: a batch type that got no SSIT 0000 for an hour)
        end_s = seconds(bl[-1]["b"])
        for btype in {x["bt"] for x in bl}:
            last = zone_seen.get((ch, btype))
            gap = end_s - (seconds(last) if last is not None else seconds(bl[0]["b"]))
            if gap > 3600:
                v("ZONE-HOURLY", bl[-1]["b"], ch, f"batch {btype}: no SSIT 0000 in the last {gap:.0f} s of the run")

    # ---- initial address per message (per channel), stage order ----
    ia_pool = {}                    # ch -> list of [b, la, for, id, used]
    ptr_at = {}                     # (id, la) -> (b, ch, ctap)
    stage1_at = {}                  # (id, la) -> b
    stage1_ch = {}                  # (id, la) -> channel
    text_start = {}                 # (id, ch) -> b
    text_end = {}                   # (id, ch) -> b
    text_ctap = {}                  # id -> ctap
    call_ptr_ctaps = {}             # id -> set
    first_tx = {}                   # id -> b of its first message
    sub_seen = {}                   # id -> list of subs
    page_tx = {}                    # id -> list of (b, num)
    msg_order = []                  # (b, chidx, i, ch, m)
    ch_index = {c: i for i, (c, _) in enumerate(sc.channels)}
    for bt in batches:
        for i, m in enumerate(bt["msgs"]):
            msg_order.append((bt["b"], ch_index.get(bt["ch"], 0), i, bt["ch"], m, bt))
    msg_order.sort(key=lambda x: (x[0], x[1], x[2]))
    ia_by = {}                      # (ch, la) -> the pool's entries of that receiver
    for bt in batches:
        for x in bt["ia"]:
            e = [bt["b"], int(x["la"], 16), x["for"], x["id"], False]
            ia_pool.setdefault(bt["ch"], []).append(e)
            ia_by.setdefault((bt["ch"], e[1]), []).append(e)
            if x["for"] in ("stage1", "fig16"):
                stage1_at[(x["id"], int(x["la"], 16))] = bt["b"]
                stage1_ch[(x["id"], int(x["la"], 16))] = bt["ch"]

    def take_ia(ch, la, b, lo, hi):
        best = None
        for e in ia_by.get((ch, la), []):
            if e[4]:
                continue
            d = b - e[0]
            if lo <= d <= hi and (best is None or e[0] < best[0]):
                best = e
        if best:
            best[4] = True
        return best

    fig16 = int(sc.opt.get("group-fig16", 0))
    for b, _, i, ch, m, bt in msg_order:
        la = int(m["la"], 16)
        k = m["kind"]
        if k == "rest":
            if m["ends"]:
                if (m["id"], ch) in text_start:
                    text_end[(m["id"], ch)] = b
            continue
        first_tx.setdefault(m["id"], b)
        if k == "text":
            c("TEXT-NUM0")
            text_start[(m["id"], ch)] = b
            text_ctap[m["id"]] = m["ctap"]
            if not m["runs_on"]:
                text_end[(m["id"], ch)] = b
            if m["num"] != 0:
                v("TEXT-NUM0", b, ch, f"text of {m['id']} number {m['num']}")
            continue
        if k == "pointer":
            c("PTR-AFTER-IA")
            e = take_ia(ch, la, b, 0 if fig16 else 1, 15)
            if not e:
                v("PTR-AFTER-IA", b, ch, f"pointer to {m['la']} without its initial address in +1..+15")
            ptr_at[(m["id"], la)] = (b, ch, m["ctap"])
            call_ptr_ctaps.setdefault(m["id"], set()).add(m["ctap"])
            continue
        if m["id"] or k in ("page", "sub", "lastnum"):
            c("IA-PER-MSG")
            if not take_ia(ch, la, b, 0, 15):
                v("IA-PER-MSG", b, ch, f"{k} to {m['la']} (id {m['id']}) without its own initial address in +0..+15")
        if k == "sub":
            sub_seen.setdefault(m["id"], []).append((b, m))
        if k == "page":
            page_tx.setdefault(m["id"], []).append((b, m["num"]))
    for ch, pool in ia_pool.items():
        last_b = by_ch[ch][-1]["b"]
        for e in pool:
            if e[0] > last_b - 16:
                continue    # (its message may come after the end of the run)
            c("IA-ORPHAN")
            if not e[4]:
                v("IA-ORPHAN", e[0], ch, f"initial address of {hex(e[1])} ({e[2]}, id {e[3]}) with no message")

    # ---- group calls ----
    claims = {}     # id -> b
    drops = {}      # (id, la) -> b
    for e in events:
        if e["what"] == "ctap" and e["why"].startswith("free -> addressing"):
            claims[e["id"]] = e["b"]
        if e["what"] in ("member-dropped", "member-left-out"):
            drops[(e["id"], int(e["la"], 16))] = e["b"]
    for cid, cts in call_ptr_ctaps.items():
        c("SAME-CTA")
        if len(cts) > 1 or (cid in text_ctap and text_ctap[cid] not in cts):
            v("SAME-CTA", first_tx.get(cid, 0), 0, f"call {cid}: CTAPs {sorted(cts)} text {text_ctap.get(cid)}")
    for (cid, ch), tb in text_start.items():
        q = queued.get(cid)
        if not q:
            continue
        members = [int(x, 16) for x in q["members"]]
        ias = [stage1_at[(cid, la)] for la in members if stage1_ch.get((cid, la)) == ch]
        if ias:
            c("TEXT-15-FIRST")
        if ias and tb - min(ias) > 15:
            v("TEXT-15-FIRST", tb, ch, f"call {cid}: text {tb - min(ias)} batches after the first member's initial address on channel {ch}")
        for la in members:
            p = ptr_at.get((cid, la))
            if not p or p[1] != ch:
                continue
            s1 = stage1_at.get((cid, la))
            c("TEXT-15-MEMBER", "TEXT-AFTER-PTR")
            if s1 is not None and tb - s1 > 15:
                v("TEXT-15-MEMBER", tb, ch, f"call {cid}: text {tb - s1} batches after {hex(la)}'s initial address")
            if p[0] > tb:
                v("TEXT-AFTER-PTR", tb, ch, f"call {cid}: text before the pointer to {hex(la)}")
    # CTAP reuse: calls in the order of their texts per CTAP
    by_ctap = {}
    for cid, cp in text_ctap.items():
        by_ctap.setdefault(cp, []).append(cid)
    first_text, last_ia_of, first_ptr = {}, {}, {}
    for (i, _), tb in text_start.items():
        first_text[i] = min(tb, first_text.get(i, tb))
    for (i, _), b in stage1_at.items():
        last_ia_of[i] = max(b, last_ia_of.get(i, b))
    for (i, _), p in ptr_at.items():
        first_ptr[i] = min(p[0], first_ptr.get(i, p[0]))
    for cp, cids in by_ctap.items():
        cids.sort(key=lambda x: first_text[x])
        for a, nxt in zip(cids, cids[1:]):
            c("CTAP-REUSE", "CTAP-REALLOC")
            last_ia = last_ia_of.get(a, 0)
            first_text_a = first_text[a]
            nt = first_text[nxt]
            if nt < last_ia + 16:
                v("CTAP-REUSE", nt, 0, f"CTAP {cp}: text of call {nxt} {nt - last_ia} batches after call {a}'s last initial address")
            ptrs = [first_ptr[nxt]] if nxt in first_ptr else []
            if ptrs and min(ptrs) < first_text_a:
                v("CTAP-REALLOC", min(ptrs), 0, f"CTAP {cp}: pointer of call {nxt} before call {a}'s text commenced")

    # member windows: [claim, end] on the member's channel
    windows = {}    # la -> list of (from, to, cid)
    for cid, cb in claims.items():
        q = queued.get(cid)
        if not q:
            continue
        for x in q["members"]:
            la = int(x, 16)
            p = ptr_at.get((cid, la))
            if p:
                te = text_end.get((cid, p[1]))
                to = te if te is not None else 1 << 60
            elif (cid, la) in drops:
                to = drops[(cid, la)] - 1
            else:
                to = 1 << 60
            windows.setdefault(la, []).append((cb, to, cid))
    long_started = {}
    for cid, subs in sub_seen.items():
        long_started[cid] = subs[0][0]
    for b, _, i, ch, m, bt in msg_order:
        la = int(m["la"], 16)
        if m["kind"] not in ("page", "lastnum", "sub"):
            continue
        for (fr, to, cid) in windows.get(la, []):
            c("MEMBER-EXCL")
            if fr <= b <= to:
                if m["kind"] == "sub" and long_started.get(m["id"], b) < fr:
                    # (its long message goes on between the entries, but never runs on: it would
                    # be busy past its entries - RUNON-ALLOWED excuses it on that ground)
                    if m.get("runs_on"):
                        v("MEMBER-EXCL", b, ch, f"submessage to {m['la']} (id {m['id']}) runs on during call "
                          f"{cid} ({fr}..{to})")
                    continue
                v("MEMBER-EXCL", b, ch, f"{m['kind']} to {m['la']} (id {m['id']}) during call {cid} ({fr}..{to})")
    # ---- LONG-EXCL: with --long-exclusive nothing else to a receiver while its long message is
    # under way (after its first submessage until its last; RUNON-ALLOWED and DONE excuse the
    # waits on that ground) ----
    if int(sc.opt.get("long-exclusive", 0)):
        lspan = {}      # la -> [(first, last, id)]
        for cid, subs in sub_seen.items():
            q = queued.get(cid)
            if not q:
                continue
            last = subs[-1][0] if not (end and cid in end["queue"]) else 1 << 60
            lspan.setdefault(int(q["la"], 16), []).append((subs[0][0], last, cid))
        for b, _, i, ch, m, bt in msg_order:
            la = int(m["la"], 16)
            if m["kind"] not in ("page", "lastnum", "sub", "pointer"):
                continue
            for f, t, cid in lspan.get(la, []):
                if m["id"] == cid:
                    continue
                c("LONG-EXCL")
                # (in the batch of the first submessage: one after it in the air order, the
                # number after it)
                if b == f:
                    k = next((j for j, x in enumerate(bt["msgs"]) if x["kind"] == "sub" and x["id"] == cid), None)
                    if k is not None and i > k:
                        v("LONG-EXCL", b, ch, f"{m['kind']} to {m['la']} (id {m['id']}) after the first submessage "
                          f"of long message {cid} in its batch")
                if f < b <= t:
                    v("LONG-EXCL", b, ch, f"{m['kind']} to {m['la']} (id {m['id']}) while long message {cid} "
                      f"is under way ({f}..{t})")
        for bt in batches:
            for x in bt["ia"]:
                if x["for"] not in ("stage1", "fig16"):
                    continue
                for f, t, cid in lspan.get(int(x["la"], 16), []):
                    c("LONG-EXCL")
                    if f < bt["b"] <= t:
                        v("LONG-EXCL", bt["b"], bt["ch"], f"group call {x['id']}'s initial address to {x['la']} "
                          f"while long message {cid} is under way ({f}..{t})")
    for la, ws in windows.items():
        # (only the calls it got its initial address in: a member dropped before that was never
        # addressed in that call)
        ws = sorted((stage1_at[(cc, la)], f, t, cc) for f, t, cc in ws if (cc, la) in stage1_at)
        for (s1, f1, t1, c1), (s2, f2, t2, c2) in zip(ws, ws[1:]):
            c("MEMBER-ONE-CALL")
            if s2 <= t1:
                v("MEMBER-ONE-CALL", s2, 0, f"{hex(la)}: initial address for call {c2} before call {c1}'s text ended ({t1})")

    # ENTRY-FIRST
    bmap = {(bt["b"], bt["ch"]): bt for bt in batches}
    for e in events:
        if e["what"] != "entry-waits":
            continue
        bt = bmap.get((e["b"], e["ch"]))
        if not bt:
            continue
        c("ENTRY-FIRST")
        # (a message that does not fit steps aside: a new one after it is no fault if the entry
        # did not fit even without the new ones)
        new = [m for m in bt["msgs"] if m["kind"] in ("page", "sub", "lastnum")]
        if not new:
            continue
        ids = {(m["id"], m["la"]) for m in new}
        rem_ia = sum(1 for x in bt["ia"] if x["for"] in ("page", "long", "lastnum", "filler") and (x["id"], x["la"]) in ids)
        q = queued.get(e["id"], {})
        need = 0 if "initial address" in e["why"] else q.get("cw", 0) if "text" in e["why"] else q.get("ptr_cw", 3)
        nia = len(bt["ia"]) - rem_ia + (1 if "initial address" in e["why"] else 0)
        room = 9 * kmax(bt["slot"], max(nia, 1)) - (9 * bt["k"] - bt["idle"] - sum(m["cw"] for m in new))
        if need <= room:
            v("ENTRY-FIRST", e["b"], e["ch"], f"group entry for {e['la']} waits, new {new[0]['kind']} to {new[0]['la']} "
              f"commenced (it would have fitted without them)")

    # (DEFER-EDF: after the filling of the batches, below - it needs the messages due)

    # ---- numbers ----
    latest = {}
    first_num = {}
    for b, _, i, ch, m, bt in msg_order:
        k = m["kind"]
        if k in ("rest", "text"):
            continue
        la = int(m["la"], 16)
        c("NUM")
        key = (la, m.get("ext", 0))
        cur = latest.get(key, sc.entry(la)["number"])
        if sc.numbering_off(la):
            # numbering deactivated: the dummy 00000 on everything, no lastnum
            if k == "lastnum" or m["num"] != 0:
                v("NUM", b, ch, f"{k} to {m['la']} number {m['num']}: its numbering is deactivated (00000)")
            continue
        if k == "lastnum":
            if m["num"] != cur:
                v("NUM", b, ch, f"lastnum to {m['la']} number {m['num']}, the latest is {cur}")
            continue
        if k == "sub" and not m.get("first", 0):
            if m["id"] in first_num and m["num"] != first_num[m["id"]]:
                v("NUM", b, ch, f"submessage of {m['id']} number {m['num']}, the first had {first_num[m['id']]}")
            continue
        if k == "page" and m["id"] in first_num:
            if m["num"] != first_num[m["id"]]:
                v("NUM", b, ch, f"retransmission of {m['id']} number {m['num']}, first {first_num[m['id']]}")
            continue
        if m["num"] != nextnum(cur):
            v("NUM", b, ch, f"{k} to {m['la']} number {m['num']}, expected {nextnum(cur)}")
        latest[key] = m["num"]
        if k in ("page", "sub"):
            first_num[m["id"]] = m["num"]

    # ---- FIFO keys ----
    for b, _, i, ch, m, bt in msg_order:
        q = queued.get(m["id"])
        if not q or q["kind"] == "group" or m["kind"] == "rest":
            continue
        if q["at_b"] >= 0 or q["cycle"] >= 0 or q["ssn"] >= 0 or q["last"]:
            c("KEYS")
        if b < q["at_b"]:
            v("KEYS", b, ch, f"{m['kind']} {m['id']} before its at= time slot {q['at_b']}")
        if (q["cycle"] >= 0 and bt["cycle"] != q["cycle"]) or (q["ssn"] >= 0 and bt["ssn"] != q["ssn"]):
            v("KEYS", b, ch, f"{m['kind']} {m['id']} in cycle {bt['cycle']} subsequence {bt['ssn']}, asked {q['cycle']}/{q['ssn']}")
        # (last=1 is a batch-wide placement key: several to different receivers may share a batch,
        # ascending among themselves behind all others - MSG-ASC checks their order; user 2026-11-28)
        if q["last"] and any(not x.get("last") for x in bt["msgs"][i + 1:]):
            v("KEYS", b, ch, f"last=1 page {m['id']} with a message without last=1 after it")

    # ---- automatic lastnum ----
    start_b = next(o["b"] for o in lines if o["type"] == "start")
    interval = float(sc.opt.get("lastnum-interval", 3600.0))
    last_s = {}
    resets = sorted((e["b"], int(e["la"], 16)) for e in events if e["what"] == "lastnum-dropped")
    ri = 0
    given = {}
    for b, _, i, ch, m, bt in msg_order:
        while ri < len(resets) and resets[ri][0] <= b:
            last_s[resets[ri][1]] = seconds(resets[ri][0])
            ri += 1
        if m["kind"] in ("rest", "text"):
            continue
        la = int(m["la"], 16)
        if m["kind"] == "lastnum" and m.get("auto"):
            c("LASTNUM-AUTO")
            e = sc.entry(la)
            since = seconds(b) - last_s.get(la, seconds(start_b))
            if not e["lastnum"] or not (e["number"] or given.get(la)):
                v("LASTNUM-AUTO", b, ch, f"automatic lastnum to {m['la']}: not subscribed (book lastnum=1) or no number")
            elif since < interval - 1e-6:
                v("LASTNUM-AUTO", b, ch, f"automatic lastnum to {m['la']} {since:.1f} s after its last, interval {interval:.0f} s")
        last_s[la] = seconds(b)
        given[la] = 1

    # ---- long messages ----
    for cid, subs in sub_seen.items():
        la = int(subs[0][1]["la"], 16)
        exp = None
        for j, (b, m) in enumerate(subs):
            c("SUB")
            if j:
                c("SUB-SPACING")
            if m["first"] != (1 if j == 0 else 0):
                v("SUB", b, 0, f"long {cid}: submessage {j + 1} first={m['first']}")
            # the AIT by the form: edition 1 (alpha, numeric) 001 in all (-4 ed.1 §11.4 p.30);
            # edition 2 (alpha2, numeric2) 000 / 110 first, 001 / 101 the others (Table 10 p.20)
            if "ait" in m:
                ok = ({0, 6} if j == 0 else {1, 5}) if m.get("ed2") else {1}
                if m["ait"] not in ok:
                    v("SUB", b, 0, f"long {cid}: submessage {j + 1} AIT {m['ait']:03b}, edition {2 if m.get('ed2') else 1} form")
            if exp is not None and m["link"] != exp:
                v("SUB", b, 0, f"long {cid}: link counter {m['link']}, expected {exp}")
            exp = m["link"] - m["bits"]
            if j:
                gap = seconds(b) - seconds(subs[j - 1][0])
                n = sc.level(la, m.get("ext", 0))
                limit = cycle_gap_max(la >> 4, n) * 60 + 60
                if gap > limit:
                    v("SUB-SPACING", b, 0, f"long {cid}: {gap:.1f} s after the submessage before, limit {limit} s")
        if exp != 0 and not (end and cid in end["queue"]):
            v("SUB", subs[-1][0], 0, f"long {cid}: {exp} bits never sent")

    # ---- RUNON-ALLOWED: the head-of-line page that could have commenced ----
    sent_first = {}
    last_tx = {}
    for b, _, i, ch, m, bt in msg_order:
        last_tx[m["id"]] = b
        if m["kind"] in ("page", "sub", "lastnum", "pointer", "text"):
            sent_first.setdefault(m["id"], b)
    pending_by_la = {}
    for q in queued.values():
        if q["kind"] != "group":    # (a group's "la" is only its first member)
            pending_by_la.setdefault(int(q["la"], 16), []).append(q["id"])
    calls = [q for q in queued.values() if q["kind"] == "group"]
    long_excl = int(sc.opt.get("long-exclusive", 0))
    long_span = {cid: (subs[0][0], subs[-1][0] if not (end and cid in end["queue"]) else 1 << 60)
                 for cid, subs in sub_seen.items()}
    # the pages by batch type, each with the time slots it waits in: queued .. first sent, and for a
    # retransmission (-2 §4.3.1.3.1 p.18) each repeat from its due time (the window spread evenly
    # from the first transmission, our choice C15) .. sent
    by_type = {}
    by_la_wait = {}
    dropped_ids = {e["id"] for e in events if e["what"] == "dropped"}
    for q in queued.values():
        if q["kind"] not in ("page", "long", "lastnum") or q["id"] in dropped_ids:
            continue
        # (a page never sent waits to the end: it is still the head of the line). Each wait with
        # its kind: the first transmission (its number given then, its delivery deadline), a
        # submessage after the first (from the one before: its spacing), a retransmission
        waits = [(q["b"], sent_first.get(q["id"], 1 << 60), ("first",))]
        if q["kind"] == "long":
            # each submessage waits from the one before (§10.4: in order) until it is sent
            stx = [b for b, _ in sub_seen.get(q["id"], [])]
            for k in range(1, q["subs"]):
                if k - 1 >= len(stx):
                    break
                waits.append((stx[k - 1] + 1, stx[k] if k < len(stx) else 1 << 60, ("sub", stx[k - 1])))
        tx = [b for b, _ in page_tx.get(q["id"], [])]
        for k in range(1, q["retransmit"] + 1 if tx else 1):
            due_s = seconds(tx[0]) + q.get("rt_window", 300) * k / q["retransmit"]
            due_b = tx[0]
            while seconds(due_b) < due_s - 1e-6:
                due_b += 1
            if k - 1 < len(tx):
                due_b = max(due_b, tx[k - 1] + 1)     # (after the transmission before)
            else:
                break
            waits.append((due_b, tx[k] if k < len(tx) else 1 << 60, ("rt",)))
        for f, t, wk in waits:
            e = (q, f, t, wk)
            by_type.setdefault(int(q["la"], 16) & 0xF, []).append(e)
            by_la_wait.setdefault(int(q["la"], 16), []).append(e)
    for lst in by_type.values():
        lst.sort(key=lambda e: e[1])

    def eligible(q, b, bt, ch):
        la = int(q["la"], 16)
        return not ((la & 0xF) != ord(bt["bt"]) - ord("A") or q["at_b"] > b
                    or (q["cycle"] >= 0 and q["cycle"] != bt["cycle"]) or (q["ssn"] >= 0 and q["ssn"] != bt["ssn"])
                    or not active_cycle(la >> 4, sc.level(la, q["ext"]), bt["cycle"])
                    or not sc.sm_ok(la, q["ext"], bt["ssn"]) or not sc.fsn_ok(la, ch)
                    # (a member's call holds it, but not the next submessage of a long message
                    # begun before the call: as MEMBER-EXCL)
                    or any(f <= b <= t and not (q["kind"] == "long" and long_started.get(q["id"], b) < f)
                           for f, t, _ in windows.get(la, [])))

    # ---- filling a batch (docs/ERMES.md "Filling a batch", user 2026-11-28): what is DUE in a
    # batch goes there, a message that does not fit steps aside, aging ----
    # The rank of what may be in a batch, highest first: the rest of a message running on, the
    # group entries without slack (stage 1, a pointer or text at the end of its +15 window), the
    # messages DUE (a submessage at its spacing limit first, then by priority), the group entries
    # with slack, the other messages by priority class (aging: up one class per 4 batches left out;
    # in a class the aged ones first), the automatic lastnums (fillers). A message left out that
    # would have fitted, with every message of a lower rank in that batch taken out (K counted again
    # for the initial addresses), is a violation: PACK (it fitted in the room left unused), PRIO (a
    # lower priority took its room), NO-STARVE (an aged one: the fresh ones of its class or lower
    # took its room), DUE (one due took no precedence).
    N_AGED = 4      # left out of so many batches of its type: up one class (scheduler.c ERMES_AGED_STEP)
    first_ia_ch = {}    # (call, ch) -> b of its first initial address there
    for (cid, xla), s1 in stage1_at.items():
        key = (cid, stage1_ch[(cid, xla)])
        first_ia_ch[key] = min(first_ia_ch.get(key, 1 << 60), s1)
    pushed = {(e["id"], e["b"]) for e in events if e["what"] == "due-pushed"}
    pushed_ch = {(e["b"], e["ch"]) for e in events if e["what"] == "due-pushed"}

    def q_chance(q, x):
        qla = int(q["la"], 16)
        return (active_cycle(qla >> 4, sc.level(qla, q["ext"]), (x // 80) % 60)
                and sc.sm_ok(qla, q["ext"], (x // 16) % 5)
                and (q["cycle"] < 0 or (x // 80) % 60 == q["cycle"])
                and (q["ssn"] < 0 or (x // 16) % 5 == q["ssn"]))

    def next_chance(q, x):
        n = x + 16
        while n < x + 4800 and not q_chance(q, n):
            n += 16
        return n

    def deadline(q):
        """-2 §6.2.6 p.42 from the first batch it may go in (at=)"""
        base = seconds(max(q["b"], q["at_b"]))
        if q["prio"] == 1:
            d = 60.0 if not q["ext"] and q.get("bits", 0) < 2800 else 150.0
        elif q["prio"] == 2:
            d = 150.0
        else:
            d = 86400.0
        return base + d

    aged = {}       # (id, wait start) -> batches left out
    aged_b = {}

    def own_due(e, b):
        """(due, at its spacing limit, -)"""
        q, f, t, wk = e
        if wk[0] == "sub":
            qla = int(q["la"], 16)
            lim = cycle_gap_max(qla >> 4, sc.level(qla, q["ext"])) * 60 + 60
            # due one chance early: the chance after the next one would be too late (user)
            if seconds(next_chance(q, next_chance(q, b))) - seconds(wk[1]) > lim:
                return (True, True, False)
        if wk[0] == "first" and seconds(next_chance(q, b)) > deadline(q):
            return (True, False, False)
        return (False, False, False)

    TOP, SLACK, FILLER = (-1,), (0, 2), (2,)
    ia_kinds = ("page", "long", "lastnum", "filler")
    due_sent = set()    # (b, ch) where a due message commenced
    all_bts = sorted(batches, key=lambda x: (x["b"], ch_index.get(x["ch"], 0)))
    nxt = {}        # (channel, batch type) -> index of the next wait in by_type to take in
    active = {}     # (channel, batch type) -> waits begun and not yet over
    for bt in all_bts:
        b = bt["b"]
        ch = bt["ch"]
        ty = ord(bt["bt"]) - ord("A")
        lst = by_type.get(ty, [])
        i = nxt.get((ch, ty), 0)
        act = active.setdefault((ch, ty), [])
        while i < len(lst) and lst[i][1] <= b:
            act.append(lst[i])
            i += 1
        nxt[(ch, ty)] = i
        act[:] = [e for e in act if e[2] > b]
        if bt["msgs"] and bt["msgs"][0]["kind"] == "rest" and not bt["msgs"][0]["ends"]:
            continue

        # --long-exclusive: nothing else to a receiver with a long message under way (another
        # one's: its own next submessage goes on, as the scheduler's long_busy())
        def long_held(q):
            return long_excl and any(long_span[o][0] <= b <= long_span[o][1]
                                     for o in pending_by_la.get(int(q["la"], 16), [])
                                     if o in long_span and o != q["id"])

        # the waits that may go now and the ones that went here, each with its due state; one due
        # whose number is given now makes the earlier ones to its receiver due (its number follows
        # theirs)
        # (--long-exclusive: a receiver busy with a long message begun in an earlier batch is not
        # a candidate at all, as the scheduler's long_busy(); in the batch of its first submessage
        # the others to it are held after it - long_held below)
        def long_busy(q):
            return long_excl and any(long_span[o][0] < b <= long_span[o][1]
                                     for o in pending_by_la.get(int(q["la"], 16), [])
                                     if o in long_span and o != q["id"])

        elig = [e for e in act if eligible(e[0], b, bt, ch) and not long_busy(e[0])]
        here = []
        for m in bt["msgs"]:
            if m["kind"] in ("page", "sub", "lastnum") and m["id"] and m["id"] in queued:
                here += [e for e in by_la_wait.get(int(m["la"], 16), []) if e[0]["id"] == m["id"] and e[2] == b]
        ds = {}
        for e in elig + here:
            ds[id(e)] = list(own_due(e, b))
        for e in elig + here:
            if not ds[id(e)][0] or e[3][0] != "first":
                continue
            for o in elig + here:
                if (not ds[id(o)][0] and o[0]["la"] == e[0]["la"]
                        and (o[0]["prio"], o[0]["id"]) < (e[0]["prio"], e[0]["id"])):
                    ds[id(o)] = [True, False, False]

        def steps(e):
            """aging: the classes it went up"""
            return aged.get((e[0]["id"], e[1]), 0) // N_AGED

        def rank(e):
            d = ds[id(e)]
            return (0 if d[0] else 1, 0 if d[1] else 1, max(1, e[0]["prio"] - steps(e)), -steps(e), e[0]["id"])

        cands = []
        for e in elig:
            q = e[0]
            la = int(q["la"], 16)
            # one of a higher rank to the receiver, waiting and eligible now, goes first (one
            # number sequence per receiver, -2 §4.3.1.3 p.18): the scheduler holds the later ones
            # after it - unless --long-exclusive holds it
            if any(o[0]["la"] == q["la"] and o is not e and rank(o) < rank(e) and not long_held(o[0]) for o in elig):
                continue
            # after a last=1 message to the receiver nothing more to it in the batch (our choice
            # C2, 23d3039: its number would go on the air after a higher one)
            if any(m.get("last") and m["la"] == q["la"] for m in bt["msgs"]):
                continue
            # (nor after one to it that runs on: it is the last one, and their numbers follow)
            if any(m.get("runs_on") and m["la"] == q["la"] for m in bt["msgs"]):
                continue
            if long_held(q):
                continue
            cands.append(e)

        # the rank of each message in the batch
        mrank = []
        for m in bt["msgs"]:
            k = m["kind"]
            if k == "rest":
                r = TOP
            elif k == "lastnum" and m.get("auto"):
                r = FILLER
            elif k in ("pointer", "text"):
                fia = first_ia_ch.get((m["id"], ch), b)
                with_ia = any(x["id"] == m["id"] and x["la"] == m["la"] and x["for"] == "fig16" for x in bt["ia"])
                if k == "pointer" and not with_ia:
                    r = SLACK if 1 <= b + 2 - fia <= 15 else TOP
                elif k == "text":
                    r = SLACK if 1 <= b + 1 - fia <= 15 else TOP
                else:
                    r = TOP
            else:
                ws = [e for e in here if e[0]["id"] == m["id"]]
                r = rank(ws[0]) if ws else (1, 1, m.get("prio", 2), 0, m["id"])
                if r[0] == 0:
                    due_sent.add((b, ch))
            mrank.append(r)

        def lower(x, qr):
            """x is of a lower rank than a left-out message of rank qr"""
            if x in (TOP, SLACK) and qr[0] == 1:
                return False
            if x == TOP:
                return False
            if x == FILLER:
                return True
            if qr[0] == 0:
                return x == SLACK or x[0] == 1 or (x[1], x[2], x[3]) > (qr[1], qr[2], qr[3])
            # (a lower class now, or its class with fewer steps of aging)
            return x[0] == 1 and (x[2], x[3]) > (qr[2], qr[3])

        usedw = 9 * bt["k"] - bt["idle"]
        for e in cands:
            q = e[0]
            qla = int(q["la"], 16)
            qr = rank(e)
            d = ds[id(e)]
            rule = "DUE" if d[0] else None
            c(rule or "PACK")
            if not d[0]:
                c("NO-STARVE" if steps(e) else "PRIO")
            best = None
            for removing in (False, True):
                gone = [m for m, r in zip(bt["msgs"], mrank) if removing and lower(r, qr)]
                gone_ids = {(m["id"], m["la"]) for m in gone}
                rem_ia = sum(1 for x in bt["ia"] if x["for"] in ia_kinds and (x["id"], x["la"]) in gone_ids)
                kept = [m for m in bt["msgs"] if (m["id"], m["la"]) not in gone_ids or m["kind"] == "rest"]
                n_kept = len(bt["ia"]) - rem_ia
                if n_kept + 1 > 139:
                    continue
                # (a message that runs on is the last one in the air order: none placed after it -
                # also not one to its own receiver, whose number follows)
                if any(m.get("runs_on") and (q["last"], qla) >= (m.get("last", 0), int(m["la"], 16)) for m in kept):
                    continue
                room = 9 * kmax(bt["slot"], n_kept + 1) - (usedw - sum(m["cw"] for m in gone if m["kind"] != "rest"))
                if q["cw"] <= room:
                    best = (removing, room, gone)
                    break
            if best:
                removing, room, gone = best
                if rule:
                    v(rule, b, ch, f"{q['kind']} {q['id']} to {q['la']} due now ({q['cw']} codewords) left out, "
                      f"{room} free" + (f" without {len(gone)} of a lower rank" if removing else ""))
                elif removing and steps(e):
                    v("NO-STARVE", b, ch, f"{q['kind']} {q['id']} to {q['la']} (priority {q['prio']}, aged to {qr[2]}, "
                      f"{q['cw']} codewords) left out, {room} free without {len(gone)} below it")
                elif removing:
                    v("PRIO", b, ch, f"{q['kind']} {q['id']} to {q['la']} (priority {q['prio']}, {q['cw']} codewords) "
                      f"left out, {room} free without {len(gone)} of a lower priority")
                else:
                    v("PACK", b, ch, f"{q['kind']} {q['id']} to {q['la']} ({q['cw']} codewords) left out, {room} free")
            elif rule and (q["id"], b) not in pushed:
                v(rule, b, ch, f"{q['kind']} {q['id']} to {q['la']} due now, left out (the batch full of a higher rank) "
                  f"and not said (no due-pushed)")
        # aging: each left out once per time slot
        for e in cands:
            key = (e[0]["id"], e[1])
            if aged_b.get(key) != b:
                aged_b[key] = b
                aged[key] = aged.get(key, 0) + 1

        if not cands:
            continue
        c("RUNON-ALLOWED")
        q = min(cands, key=rank)[0]
        la = int(q["la"], 16)
        n = len(bt["ia"])
        ip = n + bt["pad"]
        ip2 = ip if bt["pad"] else ip + 1
        room = 9 * kmax(bt["slot"], ip2) - usedw
        if q["cw"] <= room:
            v("RUNON-ALLOWED", b, ch, f"page {q['id']} to {q['la']} ({q['cw']} codewords) waited, {room} free")
            continue
        newm = [m for m in bt["msgs"] if m["kind"] != "rest"]
        # (a message that runs on is the last one: none after it in the air order, last=1 pages at
        # the end ascending)
        if room < 3 or any((m.get("last", 0), int(m["la"], 16)) > (q["last"], la) for m in newm):
            continue
        # (a member with its call's entries open - the next submessage of its long message going
        # on between them - never runs on: it would be busy past its entries)
        if any(f <= b <= t for f, t, _ in windows.get(la, [])):
            continue
        # the room the next batch keeps (user, 2026-11-28): only the group entries due in it -
        # initial addresses of members of its type not yet addressed (busy ones counted too: the
        # trace can't tell), pointers of members addressed by now, the text when every remaining
        # member has its pointer by now - and the submessages whose last chance it is
        ia_tot, words, anyc = 0, 0, False
        nslot = (bt["slot"] + 1) % 16
        ntype = ord(batch_letter(ch, nslot)) - ord("A")
        for cl in calls:
            cb = claims.get(cl["id"])
            if cb is None or cb > b:
                continue
            mem = [int(x, 16) for x in cl["members"] if sc.member_channel(int(x, 16)) == ch
                   and (cl["id"], int(x, 16)) not in drops]
            if not mem:
                continue
            te = text_end.get((cl["id"], ch))
            if te is not None and te <= b:
                continue
            if text_start.get((cl["id"], ch), 1 << 60) <= b:
                continue    # (its text went out here, or runs on: nothing of it follows / a rest)
            waiting = 0
            for x in mem:
                pt = ptr_at.get((cl["id"], x))
                if pt is not None and pt[0] <= b:
                    continue
                waiting += 1
                s1 = stage1_at.get((cl["id"], x))
                if s1 is not None and s1 <= b:
                    anyc = True
                    words += cl["ptr_cw"]
                elif (x & 0xF) == ntype:
                    anyc = True
                    ia_tot += 1
                    # with --group-fig16 its pointer goes with the initial address, a message in
                    # that batch (-5 §7.8 Fig.16 p.23 "IA APT MD MESSAGE 1")
                    if fig16:
                        words += cl["ptr_cw"]
            if not waiting:
                anyc = True
                words += cl["cw"]
        for cid, subs in sub_seen.items():
            ql = queued[cid]
            lla = int(ql["la"], 16)
            if (lla & 0xF) != ntype or not sc.fsn_ok(lla, ch):
                continue
            prev = [sb for sb, _ in subs if sb <= b]
            if not prev or len(prev) == len(subs) and not (end and cid in end["queue"]):
                continue
            lim = cycle_gap_max(lla >> 4, sc.level(lla, ql["ext"])) * 60 + 60
            # the next batch is its last chance when the chance after it comes too late (-4 §10.4
            # p.34): a chance is a batch of its type in an active cycle (HNL/ENL) and in its
            # cycle= / ssn= - not simply the next subsequence (with ssn= or HNL >= 1 the next one is
            # minutes later)
            if not q_chance(ql, b + 1):
                continue
            if seconds(next_chance(ql, b + 1)) - seconds(prev[-1]) > lim:
                anyc = True
                ia_tot += 1
                words += ql["cw"]
        rest = q["cw"] - room
        if not anyc or rest <= 9 * kmax(nslot, min(ia_tot, 139)) - words:
            v("RUNON-ALLOWED", b, ch, f"page {q['id']} to {q['la']} could run on (rest {rest}) but waited")

    # DEFER-EDF: a group entry deferred for a due message only where one commenced (or a
    # submessage in the next batch: a text that would run on into its last chance), or one due was
    # pushed there (an overload, said)
    for e in events:
        if e["what"] != "entry-deferred":
            continue
        c("DEFER-EDF")
        bts = [x for x in (bmap.get((e["b"], e["ch"])), bmap.get((e["b"] + 1, e["ch"]))) if x]
        if ((e["b"], e["ch"]) not in due_sent and not any(m["kind"] == "sub" for x in bts for m in x["msgs"])
                and (e["b"], e["ch"]) not in pushed_ch):
            v("DEFER-EDF", e["b"], e["ch"], f"group entry for {e['la']} deferred, no message due in the batch")

    # ---- DONE ----
    dropped = {e["id"] for e in events if e["what"] == "dropped"}
    left = set(end["queue"]) if end else set()
    for cid, q in queued.items():
        c("DONE")
        if q["kind"] != "group":
            c("VISITOR-PRIO")
            if q["ext"] and q["prio"] == 1:
                v("VISITOR-PRIO", q["b"], 0, f"page {cid} to visitor {q['la']} queued with priority 1")
            if q["at_b"] >= 0:
                c("DEFERRED-PRIO")
                if q["prio"] == 1:
                    v("DEFERRED-PRIO", q["b"], 0, f"page {cid} with at= queued with priority 1")
        if q["line"] in sc.refuse:
            v("REFUSED", q["b"], 0, f"line {q['line']} was to be refused, queued as {cid}")
        if cid in dropped:
            continue
        la = int(q["la"], 16)
        elig = max(q["b"], q["at_b"])
        # (--long-exclusive: a page waits for the end of a long message under way to its receiver)
        if long_excl and q["kind"] != "group":
            for o in pending_by_la.get(la, []):
                if o != cid and o in long_span and long_span[o][0] <= elig <= long_span[o][1]:
                    elig = max(elig, long_span[o][1])
        # the bound: 80 time slots (a minute) per cycle of the longest active-cycle period among its
        # receivers, plus 64; a retransmission's window on top
        p = max(1 << sc.level(int(x, 16), q["ext"]) for x in (q["members"] or [q["la"]]))
        bound = 80 * p + 64 + (q["retransmit"] and 300 * 6250 // 30 // 154 or 0)
        fb = sent_first.get(cid)
        if cid in left:
            # (still queued: a violation only if nothing happened to it for longer than the bound)
            act = max(elig, last_tx.get(cid, elig))
            if end["b"] - act > bound:
                notes.append(("BOUND", end["b"], 0, f"{q['kind']} {cid} to {q['la']} still queued at the end, "
                              f"{end['b'] - act} time slots after it was last eligible or sent"))
            continue
        if q["kind"] == "group":
            members = [int(x, 16) for x in q["members"]]
            for m in members:
                if (cid, m) not in ptr_at and (cid, m) not in drops:
                    v("DONE", elig, 0, f"group {cid}: {hex(m)} got no pointer and no drop reason")
            chans = {ptr_at[(cid, m)][1] for m in members if (cid, m) in ptr_at}
            for ch in chans:
                if (cid, ch) not in text_end:
                    v("DONE", elig, ch, f"group {cid}: text not (completely) sent on channel {ch}")
        elif fb is None:
            v("DONE", elig, 0, f"{q['kind']} {cid} to {q['la']} never sent")
            continue
        elif q["kind"] == "page" and q["retransmit"] and len(page_tx.get(cid, [])) != q["retransmit"] + 1:
            v("DONE", elig, 0, f"page {cid}: {len(page_tx.get(cid, []))} transmissions, {q['retransmit'] + 1} asked")
        if fb is not None and fb - elig > bound:
            notes.append(("BOUND", fb, 0, f"{q['kind']} {cid}: first transmission {fb - elig} time slots after it became eligible"))

    for o in lines:
        if o["type"] == "refused":
            c("REFUSED")
            if o["line"] not in sc.refuse and not allow_refused:
                v("REFUSED", o["b"], 0, f"line {o['line']} refused: {o.get('why', '?')}")
    return viol, ex, notes


if __name__ == "__main__":
    sys.exit(main())
