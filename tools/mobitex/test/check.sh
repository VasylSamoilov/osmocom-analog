#!/bin/bash
# check.sh SLOT TAG [SECS] [DEVICE]: one emulator run (Elaine, bridge, base, emulated Palm) on slot SLOT,
# summarised and compared with a baseline.
#   DEVICE   PalmVII (Palm OS 3.2, activated), PalmVIIx or PalmI705 (Palm OS 4.1); default PalmVII
#   SECS     run time in seconds, default 100
# The summary lists what the base sent and received and what Elaine did; it is compared with
# $MBX_BASELINES/$EXPECT_TAG.txt (EXPECT_TAG defaults to DEVICE). The default run opens Diagnostics
# (the Palm i705: only the reset, its radio is always on).
# Optional settings in the environment:
#   CMDS       emulator commands, ';'-separated (default: soft reset, then Diagnostics)
#   TAPS       user actions, space-separated, each waits DELAY seconds and then does one thing:
#              DELAY:X,Y           tap the screen at X,Y (X display pixels)
#              DELAY:t=X,Y,TEXT    tap a field and type TEXT ('~' is a space)
#              DELAY:k=KEY         press a key
#              DELAY:p=X,Y         hold the pen down at X,Y for PRESS_S (a plain tap can be too short for
#                                  a scroll bar)
#   SHOTS      non-empty: a screenshot after each action
#   MAILS      mail files put into Elaine's inbox for the unit before the run
#   SETS       non-empty: the summary lists which events happened, not how often, and leaves out the CRC
#              failures (retries and the end of the run make the counts vary)
#   SUM_EXTRA  more base log patterns (extended regular expression) for the summary
#   KEEP_SPOOL non-empty: Elaine's spool of the slot is kept from the run before
#   SAVE_BACKUP non-empty: at the last screenshot the emulator saves a backup of the Palm's databases
#              as backup.zip in the run directory (the bridge-<time> directory APP_SUM is given)
#   APP_SUM    a command run before the comparison with the run directory, TAG and the summary file; it
#              may add to the summary, and its failure fails the run without storing a baseline
. "$(dirname "$0")/lib.sh"

SLOT=$1
TAG=$2
SECS=${3:-100}
DEVICE=${4:-PalmVII}
[ -n "$SLOT" ] && [ -n "$TAG" ] || die "usage: check.sh SLOT TAG [SECS] [DEVICE]"
require_var MBX_KEYS
require_var PALM_DIR
export PALM_DIR

FINAL_SHOT_BEFORE_END_S=5	# the last screenshot is taken this long before the bridge stops
END_WAIT_S=10			# after the last screenshot, until the bridge has stopped
TAP_SHOT_WAIT_S=2
FIELD_FOCUS_S=1
TYPE_DELAY_MS=200
PRESS_S=0.15
EMU_FIFO_TIMEOUT_S=3		# writing a command to the bridge's emu.fifo
BACKUP_WAIT_S=4			# until the backup file is complete; the bridge stops about 5 s after the last screenshot

BASE_PATTERN='RX Frame: [A-Z]+|TX (MRM|ACK|NACK|REB|ATD|ATL|LIVE|GROUPLIST|BORN|AKT|BKD)\b|Access request [A-Z]+|acknowledged|no ACK|short ACK|bad blocks|CRC (error|fail)|Gateway: [A-Za-z]+'
SETS_PATTERN='RX Frame: [A-Z]+|TX (MRM|ACK|NACK|REB|RES|ATD|ATL|LIVE|GROUPLIST|BORN|AKT|BKD)\b|Access request [A-Z]+|acknowledged|short ACK|Gateway: [A-Za-z]+'
ELAINE_PATTERN='mail (to|from)|GET |url='
export ELAINE_DEBUG=1		# the summary has the contents of the mails

slot_setup "$SLOT"
RUN=$MBX_TEST_OUT/run-$SLOT
SPOOL=$MBX_TEST_OUT/spool-$SLOT
SHOTS_DIR=$MBX_TEST_OUT/shots
mkdir -p "$RUN" "$SHOTS_DIR"
[ -n "$KEEP_SPOOL" ] || rm -rf "$SPOOL"
mkdir -p "$SPOOL"

# Device settings: session image (in PALM_DIR), the unit's MAN and the default emulator commands.
# The Palm VII starts from the NV preferences of an activated unit; Palm OS 3.2 names Diagnostics rfdiag.
case $DEVICE in
PalmVII)
	IMAGE=palm-vii-32-setupdone.img
	UNIT_MAN=01B001
	[ -r "$MBX_VII_NV" ] || die "MBX_VII_NV must name the NV preferences of an activated Palm VII"
	cat "$MBX_VII_NV" > "$RUN/nv.txt"
	export PALM_NVPREFS=$RUN/nv.txt
	DEFAULT_CMDS='reset-soft;launch rfdiag'
	;;
PalmVIIx)
	IMAGE=palm-viix-man01ABCD.img
	UNIT_MAN=01ABCD
	unset PALM_NVPREFS
	DEFAULT_CMDS='reset-soft;launch Diagnostics'
	;;
# The Palm i705 (Palm OS 4.1) has no Diagnostics: its image has the radio set to Always On, so it
# registers by itself after the reset.
PalmI705)
	IMAGE=palm-i705-man01C705.img
	UNIT_MAN=01C705
	[ -r "$MBX_I705_NV" ] || die "MBX_I705_NV must name the NV preferences of the activated Palm i705"
	cat "$MBX_I705_NV" > "$RUN/nv.txt"
	export PALM_NVPREFS=$RUN/nv.txt
	DEFAULT_CMDS='reset-soft'
	;;
*)
	die "unknown device $DEVICE"
	;;
esac
export EMU_DEVICE=$DEVICE EMU_CMDS=${CMDS:-$DEFAULT_CMDS}
EXPECT_TAG=${EXPECT_TAG:-$DEVICE}
# With --revision-info 1 in BASE_ARGS the Palm answers an MRM with short ACKs instead of an ACK
# frame: its runs have their own baselines, <tag>-rev1.
case " $BASE_ARGS " in
*" --revision-info 1 "*) EXPECT_TAG=$EXPECT_TAG-rev1 ;;
esac

read -ra mail_files <<< "$MAILS"
for mail in "${mail_files[@]}"; do
	mkdir -p "$SPOOL/inbox/$UNIT_MAN"
	cp "$mail" "$SPOOL/inbox/$UNIT_MAN/"
done

latest_run_dir() {
	local dirs=("$RUN"/bridge-2*)
	[ -e "${dirs[0]}" ] && echo "${dirs[-1]}"
}

# One user action, as described at the top.
do_action() {
	local action=$1 field x y text
	case $action in
	t=*)
		field=${action#t=}
		x=${field%%,*}
		field=${field#*,}
		y=${field%%,*}
		text=${field#*,}
		DISPLAY=$DISP xdo mousemove "$x" "$y" click 1
		sleep "$FIELD_FOCUS_S"
		DISPLAY=$DISP xdo type --delay "$TYPE_DELAY_MS" "${text//\~/ }"
		;;
	k=*)
		DISPLAY=$DISP xdo key "${action#k=}"
		;;
	p=*)
		field=${action#p=}
		DISPLAY=$DISP xdo mousemove "${field%,*}" "${field#*,}" mousedown 1 sleep "$PRESS_S" mouseup 1
		;;
	*)
		DISPLAY=$DISP xdo mousemove "${action%,*}" "${action#*,}" click 1
		;;
	esac
}

# Runs the actions of TAPS; prints the seconds spent. Returns 1 when an app launch has hung the
# emulator.
launch_hung() {
	grep -q 'emulator: launch hung' "$RUN/bridge-$TAG.txt" 2> /dev/null
}

# Sleeps $1 whole seconds; returns 1 as soon as an app launch has hung the emulator.
nap() {
	local end=$((SECONDS + $1))
	while ((SECONDS < end)); do
		launch_hung && return 1
		sleep 1
	done
	! launch_hung
}

do_actions() {
	local steps step delay start=$SECONDS n=0
	read -ra steps <<< "$TAPS"
	for step in "${steps[@]}"; do
		delay=${step%%:*}
		nap "$delay" || return 1
		n=$((n + 1))
		do_action "${step#*:}"
		if [ -n "$SHOTS" ]; then
			sleep "$TAP_SHOT_WAIT_S"
			screenshot "$DISP" "$SHOTS_DIR" "$TAG-$n" >&2
		fi
	done
	echo $((SECONDS - start))
}

# Has the emulator of the running bridge, whose directory is $1, save a backup of the Palm's databases as
# $1/backup.zip, and waits until the file is a complete zip file. Returns 1 when it is not there in time.
save_backup() {
	local run_dir=$1 i
	timeout "$EMU_FIFO_TIMEOUT_S" sh -c 'echo "save-backup $1" > "$2"' sh "$run_dir/backup.zip" "$run_dir/emu.fifo" \
		|| return 1
	for ((i = 0; i < BACKUP_WAIT_S * 10; i++)); do
		unzip -tqq "$run_dir/backup.zip" > /dev/null 2>&1 && return 0
		sleep 0.1
	done
	return 1
}

count_events() {
	if [ -n "$SETS" ]; then
		sort | uniq
	else
		sort | uniq -c | sed -E 's/^ +//'
	fi
}

# The base's events and Elaine's mail and pages, without ids and times.
summarise() {
	local run_dir=$1 pattern=$BASE_PATTERN
	[ -n "$SETS" ] && pattern=$SETS_PATTERN
	[ -n "$SUM_EXTRA" ] && pattern="$pattern|$SUM_EXTRA"
	strip_colours < "$run_dir/base.log" | grep -o -E "$pattern" | count_events
	strip_colours < "$RUN/elaine-$TAG.txt" | grep -E "$ELAINE_PATTERN" \
		| sed -E 's/^.*(url=[^ ]*).*$/\1/; s/^[0-9:. -]+//; s/id [0-9]+/id N/; s/[0-9a-f]{8,}/H/g; s/H-[0-9]+-/H-T-/' \
		| count_events
}

xvfb_up "$DISP"
before=$(latest_run_dir)
PID_FILES=("$RUN/bridge.pid" "$RUN/elaine.pid")
start_elaine "$SPOOL" "$RUN/elaine-$TAG.txt" "$RUN/elaine.pid"
start_bridge "$SECS" "$IMAGE" "$RUN/bridge-$TAG.txt" "$RUN" "$RUN/bridge.pid"
trap 'stop_from_files "${PID_FILES[@]}"; exit 1' EXIT TERM INT
wait_emulator_up "$RUN/bridge-$TAG.txt" "$RUN/bridge.pid"

if waited=$(do_actions) && nap $((SECS - FINAL_SHOT_BEFORE_END_S - waited)); then
	screenshot "$DISP" "$SHOTS_DIR" "$TAG"
	if [ -n "$SAVE_BACKUP" ] && ! save_backup "$(latest_run_dir)"; then
		echo "$TAG: the emulator saved no backup"
	fi
	sleep "$END_WAIT_S"
fi
stop_from_files "${PID_FILES[@]}"
rm -f "${PID_FILES[@]}"
trap - EXIT TERM INT

# An app launch that hung the emulator leaves the Palm without its app: the run says nothing about
# the base, so it is stopped at once and made once more.
if launch_hung; then
	[ -z "$MBX_LAUNCH_RETRY" ] || die "$TAG: the emulator hung on the app launch twice"
	echo "$TAG: the emulator hung on the app launch, running again"
	MBX_LAUNCH_RETRY=1 exec "$0" "$@"
fi

run_dir=$(latest_run_dir)
[ -n "$run_dir" ] && [ "$run_dir" != "$before" ] || die "$TAG: no new run directory"
SUMMARY=$MBX_TEST_OUT/summary-$TAG.txt
summarise "$run_dir" > "$SUMMARY"
if [ -n "$APP_SUM" ] && ! "$APP_SUM" "$run_dir" "$TAG" "$SUMMARY"; then
	echo "$TAG ($DEVICE): FAIL, the application's own results (above)"
	result=1
else
	compare_baseline "$SUMMARY" "$MBX_BASELINES/$EXPECT_TAG.txt" "$TAG ($DEVICE)"
	result=$?
fi
tr '\n' ';' < "$SUMMARY"
echo
echo "$TAG screen: $SHOTS_DIR/$TAG.png ($run_dir)"
exit $result
