#!/bin/bash
# Settings and helpers shared by the emulator test scripts; sourced, not run.
# Settings come from the environment; see README.md for each variable.

TEST_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
TOOLS_DIR=$(cd "$TEST_DIR/.." && pwd)
REPO_DIR=$(cd "$TOOLS_DIR/../.." && pwd)
export TEST_DIR TOOLS_DIR REPO_DIR

export MOBITEX_BIN=${MOBITEX_BIN:-$REPO_DIR/src/mobitex/mobitex}
export MBX_BASELINES=${MBX_BASELINES:-$TEST_DIR/baselines}
if [ -z "$MBX_TEST_OUT" ]; then
	MBX_TEST_OUT=$(mktemp -d "${TMPDIR:-/tmp}/mbx-test.XXXXXX")
fi
export MBX_TEST_OUT

# Activation key of the units (DES, 8 bytes in hex).
DEFAULT_ACT_KEY=4032a0bd15b7f561
export MBX_ACT_KEY=${MBX_ACT_KEY:-$DEFAULT_ACT_KEY}

# A slot is one run's set of X display, gateway ports and directories; slots run side by side.
DEFAULT_FIRST_DISPLAY=79
FIRST_DISPLAY=${MBX_DISPLAY_BASE:-$DEFAULT_FIRST_DISPLAY}
FIRST_BIND_PORT=4060
PORTS_PER_SLOT=2

# Screenshots are cut to the emulated device's skin: width x height + left + top, in X display pixels.
SKIN_CROP=480x660+160+120
XDOTOOL_TIMEOUT_S=15
SCREENSHOT_TIMEOUT_S=10
XVFB_ANSWER_TIMEOUT_S=3
XVFB_START_TRIES=30
XVFB_START_STEP_S=0.1
# The bridge tries the emulator twice, waiting up to 4 + 20 s for each.
EMU_UP_TIMEOUT_S=60

die() { echo "$*" >&2; exit 1; }

require_var() {
	local name=$1
	[ -n "${!name}" ] || die "$name is not set (see tools/mobitex/test/README.md)"
}

# Sets DISP, GW_PORT and BIND_PORT for slot $1.
slot_setup() {
	local slot=$1
	DISP=:$((FIRST_DISPLAY + slot))
	BIND_PORT=$((FIRST_BIND_PORT + PORTS_PER_SLOT * slot))
	GW_PORT=$((BIND_PORT + 1))
	export DISP GW_PORT BIND_PORT
}

# xdotool with a time limit: a hung X display must not hang the run.
xdo() { timeout "$XDOTOOL_TIMEOUT_S" xdotool "$@"; }

display_answers() { DISPLAY=$1 timeout "$XVFB_ANSWER_TIMEOUT_S" xdpyinfo > /dev/null 2>&1; }

# Starts an Xvfb on display $1 unless one answers there. /dev/dri is hidden from it, because with
# some GPU drivers a plain Xvfb blocks in the kernel. The server keeps running after the test.
xvfb_up() {
	local disp=$1 number=${1#:} i
	display_answers "$disp" && return 0
	[ -e "/tmp/.X11-unix/X$number" ] && die "display $disp exists but does not answer; use another slot or MBX_DISPLAY_BASE"
	__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json \
		unshare -rm sh -c 'mount -t tmpfs none /dev/dri && exec "$@"' sh \
		Xvfb "$disp" -screen 0 800x900x24 -nolisten tcp > "$MBX_TEST_OUT/xvfb-$number.log" 2>&1 &
	echo $! > "$MBX_TEST_OUT/xvfb-$number.pid"
	for ((i = 0; i < XVFB_START_TRIES; i++)); do
		[ -e "/tmp/.X11-unix/X$number" ] && return 0
		sleep "$XVFB_START_STEP_S"
	done
	die "Xvfb $disp did not start (log: $MBX_TEST_OUT/xvfb-$number.log)"
}

# Screenshot of display $1: the whole screen as $2/full-$3.png, the device's part as $2/$3.png.
screenshot() {
	local disp=$1 dir=$2 name=$3
	DISPLAY=$disp timeout "$SCREENSHOT_TIMEOUT_S" import -window root "$dir/full-$name.png"
	convert "$dir/full-$name.png" -crop "$SKIN_CROP" +repage "$dir/$name.png"
}

descendants() {
	local pid
	for pid in $(pgrep -P "$1"); do
		echo "$pid"
		descendants "$pid"
	done
}

# Stops the given processes and all their descendants: TERM, then KILL.
stop_tree() {
	local pids=() pid
	for pid in "$@"; do
		[ -n "$pid" ] || continue
		pids+=("$pid")
		mapfile -t -O "${#pids[@]}" pids < <(descendants "$pid")
	done
	[ ${#pids[@]} -gt 0 ] || return 0
	kill "${pids[@]}" 2> /dev/null
	sleep 2
	kill -9 "${pids[@]}" 2> /dev/null
	return 0
}

# Removes the terminal colour codes from the log lines on standard input.
strip_colours() { sed 's/\x1b\[[0-9;]*m//g'; }

# The Palm-side public key record (hex) for the gateway key file MBX_KEYS.
public_key() { python3 "$TOOLS_DIR/elaine/palmsec.py" pub "$MBX_KEYS"; }

# Starts Elaine in the background with the spool $1 and the log $2, on this slot's ports; its PID goes
# into the file $3. More ELAINE_* settings may be given in the environment. Its pages from files are
# those in MBX_PAGES, else none, so that the test index has the same rows in every run.
start_elaine() {
	local spool=$1 log=$2 pid_file=$3 pages=${MBX_PAGES:-$MBX_TEST_OUT/no-pages}
	mkdir -p "$pages"
	(cd "$TOOLS_DIR/elaine" && ELAINE_SPOOL=$spool ELAINE_KEYS=$MBX_KEYS ELAINE_PAGES=$pages \
		ELAINE_WEB=0 ELAINE_EMULATE_PALM_CLIPS=${ELAINE_EMULATE_PALM_CLIPS:-0} \
		ELAINE_LISTEN=127.0.0.1:$GW_PORT ELAINE_GATEWAY=127.0.0.1:$BIND_PORT \
		exec python3 elaine.py) > "$log" 2>&1 &
	echo $! > "$pid_file"
}

# Starts the bridge (base and emulator) in the background on this slot: run time $1 s, session image $2,
# log $3, run directories in $4; its PID goes into the file $5. The emulator settings (EMU_*, PALM_*)
# come from the environment.
start_bridge() {
	local secs=$1 image=$2 log=$3 out=$4 pid_file=$5 key
	key=$(public_key) || die "cannot read the key file MBX_KEYS"
	(cd "$TOOLS_DIR/bridge" && EMU_DISPLAY=$DISP GATEWAY=127.0.0.1:$GW_PORT GATEWAY_BIND=127.0.0.1:$BIND_PORT \
		PALM_SECU_PK=$key BRIDGE_OUT_DIR=$out exec python3 mbxbridge.py "$secs" "$image") > "$log" 2>&1 &
	echo $! > "$pid_file"
}

# Waits until the bridge with log $1 and PID file $2 has its emulator running; a run whose emulator
# did not start is reported as that, not as a failure of the base.
wait_emulator_up() {
	local log=$1 pid_file=$2 i
	for ((i = 0; i < EMU_UP_TIMEOUT_S * 10; i++)); do
		grep -q 'emulator up' "$log" 2> /dev/null && return 0
		grep -q 'emulator did not start' "$log" 2> /dev/null && break
		kill -0 "$(cat "$pid_file")" 2> /dev/null || break
		sleep 0.1
	done
	die "the emulator did not start (bridge log: $log)"
}

# Stops the processes whose PIDs are in the given files, with all their descendants.
stop_from_files() {
	local file pids=()
	for file in "$@"; do
		[ -f "$file" ] && pids+=("$(cat "$file")")
	done
	stop_tree "${pids[@]}"
}

# Compares the summary $1 with the baseline $2 and prints PASS or FAIL (with the difference) for $3.
# Without a baseline the run fails, unless MBX_STORE_BASELINE is set: then the summary is stored as
# the baseline.
compare_baseline() {
	local summary=$1 baseline=$2 name=$3
	if [ ! -f "$baseline" ]; then
		if [ -z "$MBX_STORE_BASELINE" ]; then
			echo "$name: FAIL, no baseline $baseline (set MBX_STORE_BASELINE=1 to store this run's summary)"
			return 1
		fi
		cat "$summary" > "$baseline"
		echo "$name: baseline stored as $baseline"
	elif diff -q "$baseline" "$summary" > /dev/null; then
		echo "$name: PASS"
	else
		echo "$name: FAIL"
		diff "$baseline" "$summary"
		return 1
	fi
}
