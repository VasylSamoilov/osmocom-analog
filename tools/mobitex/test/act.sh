#!/bin/bash
# act.sh SLOT STEP...: over-the-air activation of a never-activated Palm VIIx on slot SLOT.
# Steps, run in order:
#   full    the whole test: start, setup, activation, deactivation order, stop; PASS or FAIL against
#           $MBX_BASELINES/activation.txt
#   start   start Elaine (with the activation key) and the bridge; the unit is erased (hard reset)
#   wait    wait WAIT seconds (default 30)
#   fresh   after the hard reset: confirm the erase and go through Setup to the launcher
#   fill    from the Activate welcome screen through the entries to the confirmation page
#   shot    screenshot SHOTNAME (default s)
#   tap     tap at TX,TY
#   stop    stop what start started
# Settings: SECS (bridge run time, default 540), EMU_CMDS (default reset-hard), ACT_PW (the account password).
. "$(dirname "$0")/lib.sh"

SLOT=$1
[ -n "$SLOT" ] || die "usage: act.sh SLOT STEP..."
shift
slot_setup "$SLOT"
export DISPLAY=$DISP
RUN=$MBX_TEST_OUT/act-$SLOT
SPOOL=$RUN/spool

DEFAULT_SECS=540
START_WAIT_S=30
TAP_WAIT_S=3
FILL_FOCUS_WAIT_S=0.5
FILL_TYPE_DELAY_MS=80
KEY_HOLD_S=0.3
ERASE_WAIT_S=10
CONFIRM_TRIES=60
CONFIRM_STEP_S=2
UNIT_IMAGE=palm-viix-man01ABCD.img
UNIT_MAN=0x20				# the MAN of a unit before activation
USER_NAME=tosmocom			# the account name the activation gives the unit

tap() { xdo mousemove "$1" "$2" click 1; sleep "${3:-$TAP_WAIT_S}"; }
fill_type() { xdo mousemove "$1" "$2" click 1; sleep "$FILL_FOCUS_WAIT_S"; xdo type --delay "$FILL_TYPE_DELAY_MS" "$3"; }

start() {
	require_var MBX_KEYS
	require_var PALM_DIR
	export PALM_DIR
	rm -rf "$RUN"
	mkdir -p "$SPOOL"
	: > "$RUN/nv.txt"
	cp "$PALM_DIR/$UNIT_IMAGE" "$RUN/act.img"
	xvfb_up "$DISP"
	ELAINE_ACT_KEY=$MBX_ACT_KEY start_elaine "$SPOOL" "$RUN/elaine.txt" "$RUN/elaine.pid"
	EMU_DEVICE=PalmVIIx PALM_MAN=$UNIT_MAN PALM_USER='' PALM_NVPREFS=$RUN/nv.txt EMU_CMDS=${EMU_CMDS:-reset-hard} \
		start_bridge "${SECS:-$DEFAULT_SECS}" "$RUN/act.img" "$RUN/bridge.txt" "$RUN" "$RUN/bridge.pid"
	wait_emulator_up "$RUN/bridge.txt" "$RUN/bridge.pid"
}

stop() {
	stop_from_files "$RUN/bridge.pid" "$RUN/elaine.pid"
}

# After a hard reset: the erase is confirmed with the up key held with ctrl and shift, then Setup:
# pen calibration, then through its pages to the launcher.
fresh() {
	xdo keydown ctrl keydown shift keydown Up
	sleep "$KEY_HOLD_S"
	xdo keyup Up keyup shift keyup ctrl
	sleep "$ERASE_WAIT_S"
	tap 400 400; tap 400 400; tap 190 150 2; tap 609 569; tap 398 300; tap 348 578; tap 348 578; tap 450 578 4
}

# From the Activate welcome screen to the confirmation page, with made-up entries.
fill() {
	tap 245 569; tap 375 569; tap 375 569; tap 367 569	# Activate, Security, Billing, Terms: I accept
	fill_type 380 228 "Test"; fill_type 600 228 "Q"; fill_type 440 264 "Osmocom"; tap 372 569
	fill_type 440 192 "1 Main St"; fill_type 440 264 "Springfield"; fill_type 295 300 "CA"; fill_type 445 300 "94000"
	tap 372 569
	fill_type 322 250 "555"; fill_type 422 255 "555"; fill_type 517 255 "0100"; fill_type 450 290 "test@example.org"
	tap 372 569
	tap 375 569
	fill_type 365 270 "4111"; fill_type 440 270 "1111"; fill_type 510 270 "1111"; fill_type 580 270 "1111"
	tap 437 308 2; tap 462 388 0.5; tap 462 388 0.5; tap 580 494 0.5; tap 232 560 2
	tap 372 569; tap 375 569
	fill_type 520 305 "${ACT_PW:-secret1}"; tap 372 569
}

wait_for_deactivation() {
	local i
	for ((i = 0; i < CONFIRM_TRIES; i++)); do
		grep -q -a 'confirms: deactivated' "$RUN/elaine.txt" && return 0
		sleep "$CONFIRM_STEP_S"
	done
	return 1
}

# Elaine's activation and deactivation lines, without times and device ids.
summarise() {
	strip_colours < "$RUN/elaine.txt" | grep -a -E 'activation page|deactivate|confirms' \
		| sed -E 's/^[0-9:]+ //; s/\(MAN [0-9A-F]+, device [0-9a-f]+\)/(MAN, device)/' | sort -u
}

# Fresh unit, activation over the air, then a deactivation order from Elaine.
full() {
	local summary=$MBX_TEST_OUT/summary-activation.txt result
	start
	trap 'stop; exit 1' EXIT TERM INT
	sleep "$START_WAIT_S"
	fresh
	tap 390 260 8							# Activate icon, then its Welcome screen
	fill
	tap 372 569 45							# Next at the confirmation page
	screenshot "$DISP" "$RUN" activated
	tap 200 302 6; tap 385 540 8; tap 225 578 3; tap 235 560 2	# Finish, Diagnostics, Details, Done
	echo "$USER_NAME" > "$SPOOL/deactivate.txt"
	wait_for_deactivation
	tap 225 578 4
	screenshot "$DISP" "$RUN" deactivated
	stop
	trap - EXIT TERM INT
	summarise > "$summary"
	compare_baseline "$summary" "$MBX_BASELINES/activation.txt" activation
	result=$?
	cat "$summary"
	return $result
}

for step in "$@"; do
	case $step in
	full)  full ;;
	start) start ;;
	wait)  sleep "${WAIT:-$START_WAIT_S}" ;;
	fresh) fresh ;;
	fill)  fill ;;
	shot)  screenshot "$DISP" "$RUN" "${SHOTNAME:-s}" ;;
	tap)   tap "$TX" "$TY" ;;
	stop)  stop ;;
	*)     die "unknown step $step" ;;
	esac
done
