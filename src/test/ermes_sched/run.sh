#!/bin/sh
# run.sh <dir of the test_ermes_sched builds> <dir of the scenarios> [out dir]: every scenario through
# the real scheduler (twice: the trace must be the same) and the invariant checker; each seeded-bug
# build on its scenario, where the checker must report the rule it breaks (docs/ERMES-TRACE.md)
B=$1
S=$2
O=${3:-$B/ermes_sched_out}
mkdir -p "$O"
fail=0
command -v python3 > /dev/null || { echo "ermes_sched: no python3, checker skipped"; exit 0; }
# the one time slot <-> time conversion, both ways
"$B/test_ermes_sched" --selftest || fail=1
# the checker itself: each rule fires on a trace changed to break it
python3 "$S/mutate_check.py" "$B/test_ermes_sched" "$S" "$O" || fail=1
# the time of a batch (scheduler and batch build, CPU time): in the program it is one main loop pass
# and the TX buffer ~48 ms; a batch over the budget fails (exit 3; before cb1bfd5 long texts were
# coded again at every size check: up to 7 ms CPU per batch in fuzz scenarios, 2.6 ms here)
budget=${ERMES_SCHED_BUDGET_MS:-2}
for scn in "$S"/*.scn; do
	n=$(basename "$scn" .scn)
	ERMES_SCHED_BUDGET_MS=$budget "$B/test_ermes_sched" "$scn" > "$O/$n.jsonl" 2> "$O/$n.log"
	rc=$?
	if [ $rc -eq 3 ]; then
		echo "FAIL $n: $(grep '^batch time:' "$O/$n.log") - over the budget of $budget ms"
		fail=1
	elif [ $rc -ne 0 ]; then
		echo "FAIL $n: the harness did not run it, see $O/$n.log"
		fail=1
		continue
	fi
	"$B/test_ermes_sched" "$scn" > "$O/$n.2.jsonl" 2> /dev/null
	if ! cmp -s "$O/$n.jsonl" "$O/$n.2.jsonl"; then
		echo "FAIL $n: two runs give different traces"
		fail=1
	fi
	rm -f "$O/$n.2.jsonl"
	# a scenario may name the rules it is known to break ("# expect: RULE ..."), a difference
	# between the code and a reading of the standard kept for the user
	expect=$(sed -n 's/^# expect: //p' "$scn" | tr ' ' '\n' | sort -u | tr '\n' ' ')
	rm -f "$O/$n.stats"
	python3 "$S/check_trace.py" "$scn" "$O/$n.jsonl" --stats "$O/$n.stats" > "$O/$n.check"
	if [ ! -s "$O/$n.stats" ]; then
		echo "FAIL $n: the checker did not finish"
		fail=1
		continue
	fi
	# the rules the scenario is for ("# Rules: ...") must each have examined something
	for rule in $(sed -n 's/^# Rules: //p' "$scn"); do
		[ "$rule" = all ] && continue
		cnt=$(awk -v r="$rule" '$1 == r { print $2 }' "$O/$n.stats")
		if [ -z "$cnt" ]; then
			echo "FAIL $n: no rule $rule"
			fail=1
		elif [ "$cnt" -eq 0 ]; then
			echo "FAIL $n: rule $rule examined nothing - the scenario does not do what it says"
			fail=1
		fi
	done
	got=$(cut -d' ' -f1 "$O/$n.check" | sort -u | tr '\n' ' ')
	if [ -n "$expect" ] && [ "$got" = "$expect" ]; then
		echo "ok   $n (known: $expect)"
	elif [ -z "$got" ] && [ -z "$expect" ]; then
		echo "ok   $n"
	else
		echo "FAIL $n: $(wc -l < "$O/$n.check") violation(s), see $O/$n.check"
		sed 's/^/     /' "$O/$n.check" | head -20
		fail=1
	fi
done
# each seeded bug must be caught
for pair in text16:TEXT-15 page_first:ENTRY-FIRST channel_ban:RUNON-ALLOWED; do
	s=${pair%%:*}
	rule=${pair#*:}
	"$B/test_ermes_sched_seed_$s" "$S/seed_$s.scn" > "$O/seed_$s.seeded.jsonl" 2> /dev/null
	python3 "$S/check_trace.py" "$S/seed_$s.scn" "$O/seed_$s.seeded.jsonl" > "$O/seed_$s.seeded.check"
	if grep -q "^$rule" "$O/seed_$s.seeded.check"; then
		echo "ok   seeded bug $s caught: $(grep "^$rule" "$O/seed_$s.seeded.check" | head -1)"
	else
		echo "FAIL seeded bug $s not caught ($rule)"
		fail=1
	fi
done
exit $fail
