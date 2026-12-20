#!/bin/bash
# mbx-sum.sh RUN_DIR TAG SUMMARY: the summary part of an MbxTest run (mbx.sh), run by check.sh as APP_SUM.
# Adds to SUMMARY:
#   tun:   the base's IP routing through the TUN device: protocol, direction, address, CUDP or raw IP
#   echo:  what echo-server.py answered (TCP connect, data and close, UDP), from ECHO_LOG
#   app:   MbxTest's results, read from its memos in the emulator's backup RUN_DIR/backup.zip (check.sh's
#          SAVE_BACKUP): All's "N of M passed" when it is there, otherwise each "NAME: OK",
#          "NAME: FAILED" or "NAME: n/a" (a test to an address the handheld does not route)
# and removes the changing parts of Elaine's page addresses and mails. The memos are kept in
# SUMMARY.memos, every result line read in SUMMARY.app. Lines matching MBX_IGNORE (extended regular
# expression) are moved to SUMMARY.ignored and not compared.
# Exits with 1, after printing why, when a test failed (other than one MBX_IGNORE allows), when All's
# count is not 8 less those, or when no result was read at all (MbxTest writes its memo when a test run
# ends, so a run still going on at the end has none).
. "$(dirname "$0")/lib.sh"

RUN_DIR=$1
SUMMARY=$3
APP=$SUMMARY.app
MEMOS=$SUMMARY.memos
IGNORED=$SUMMARY.ignored
COUNT_PATTERN='^app: [0-9]+ of [0-9]+ passed$'
RESULT_PATTERN='^([A-Za-z0-9/ ]+: (OK|FAILED|n/a)|[0-9]+ of [0-9]+ passed)$'
# The eight results All lists above its count; the other result lines are the single steps of a test.
ALL_FAILED_PATTERN='^app: (TCP 10/8|TCP host|UDP host|ping 10/8|ping host|CTP|Web|Mail): FAILED$'

# Page addresses carry a random query (r=...), sizes and counts; mails carry their changing text.
normalise_elaine() {
	sed -i -E '/^url=/{s/([?&]r=)[^&]*/\1R/; s/=[0-9]+/=N/g; s#/size/[0-9]+#/size/N#}; /^mail /s/ +\[\(.*$//' "$SUMMARY"
}

tun_events() {
	strip_colours < "$RUN_DIR/base.log" | grep -a -o -E 'Gateway: (IP protocol|CUDP flags|IP to and from).*' | sed -E '
		s/^Gateway: IP protocol ([0-9]+), [0-9]+ bytes from MAN=[0-9A-F]+ to ([0-9.]+), to the host\./tun: IP protocol \1 to the host \2/
		s/^Gateway: IP protocol ([0-9]+), [0-9]+ bytes from the host \(([0-9.]+)\) for MAN=[0-9A-F]+ as (.*)\./tun: IP protocol \1 from the host \2 as \3/
		s/^Gateway: CUDP flags (0x[0-9A-F]+) from .* protocol ([0-9]+)\./tun: CUDP flags \1 protocol \2/
		s/^Gateway: IP to and from the host through TUN device ([a-z0-9]+).*/tun: open \1/' | sort -u
}

echo_events() {
	[ -f "$ECHO_LOG" ] || return 0
	grep -o -E 'TCP connect|TCP from|TCP closed|UDP from|from port 0: not answered' "$ECHO_LOG" | sort -u \
		| sed 's/^/echo: /'
}

# The result lines in the memos.
app_results() {
	grep -E "$RESULT_PATTERN" "$MEMOS" | sort -u | sed 's/^/app: /'
}

ignore_lines() {
	rm -f "$IGNORED"
	[ -n "$MBX_IGNORE" ] || return 0
	grep -E "$MBX_IGNORE" "$SUMMARY" > "$IGNORED"
	sed -i -E "/$MBX_IGNORE/d" "$SUMMARY"
}

# Prints why the results are not a pass, nothing when they are.
verdict() {
	local failed ignored=0 ignored_in_count=0 count numbers
	failed=$(grep -c ': FAILED$' "$APP")
	if [ -n "$MBX_IGNORE" ]; then
		ignored=$(grep ': FAILED$' "$APP" | grep -c -E "$MBX_IGNORE")
		ignored_in_count=$(grep -E "$ALL_FAILED_PATTERN" "$APP" | grep -c -E "$MBX_IGNORE")
	fi
	if [ "$failed" -gt "$ignored" ]; then
		echo "a test FAILED"
		return
	fi
	count=$(grep -E "$COUNT_PATTERN" "$APP")
	if [ -n "$count" ]; then
		[ "$(wc -l <<< "$count")" = 1 ] || { echo "the count was read differently: ${count//$'\n'/, }"; return; }
		mapfile -t numbers < <(grep -o -E '[0-9]+' <<< "$count")
		[ $((numbers[0] + ignored_in_count)) = "${numbers[1]}" ] || echo "${count#app: }"
	elif ! grep -q ': OK$' "$APP"; then
		if [ ! -f "$RUN_DIR/backup.zip" ]; then
			echo "no result read: the emulator saved no backup"
		elif [ ! -s "$MEMOS" ]; then
			echo "no result read: no MbxTest memo in the backup"
		else
			echo "no result read"
		fi
	fi
}

: > "$MEMOS"
[ -f "$RUN_DIR/backup.zip" ] && "$TEST_DIR/mbx-memos.py" "$RUN_DIR/backup.zip" > "$MEMOS"
normalise_elaine
tun_events >> "$SUMMARY"
echo_events >> "$SUMMARY"
app_results > "$APP"
if grep -q -E "$COUNT_PATTERN" "$APP"; then
	grep -E "$COUNT_PATTERN" "$APP" >> "$SUMMARY"
else
	cat "$APP" >> "$SUMMARY"
fi
ignore_lines
[ -s "$IGNORED" ] && echo "not compared (MBX_IGNORE): $(tr '\n' ';' < "$IGNORED")"
reason=$(verdict)
if [ -n "$reason" ]; then
	echo "MbxTest: $reason; results read: $(tr '\n' ';' < "$APP")"
	exit 1
fi
exit 0
