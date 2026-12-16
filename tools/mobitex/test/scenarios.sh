#!/bin/bash
# scenarios.sh NAME [SLOT]   one scenario on slot SLOT (default 0); PASS or FAIL against $MBX_BASELINES/NAME.txt
# scenarios.sh all [SLOT]    the activation and the repeatable scenarios at once, on SLOT (default 4) and the
#                            slots after it; the results are printed when all have ended
# scenarios.sh list          the scenario names
# Each scenario is a check.sh run with its own user actions; its summary lists the events seen, not
# their counts. The loss scenarios (LOSS_LIST) do not give the same summary on every run, so they are
# not part of 'all'.
. "$(dirname "$0")/lib.sh"
export SETS=1 SHOTS=1

DEFAULT_ALL_SLOT=4
REPEATABLE_LIST="vii-imsg viix-web viix-pages"
LOSS_LIST="vii-ulbad viix-dlbad viix-drop"

LONG_TEXT="The~quick~brown~fox~jumps~over~the~lazy~dog.~Pack~my~box~with~five~dozen~liquor~jugs.~How~vexingly~quick~daft~zebras~jump!~Sphinx~of~black~quartz,~judge~my~vow.~The~five~boxing~wizards~jump~quickly.~Amazingly~few~discotheques~provide~jukeboxes."
# Palm VII iMessenger: Check & Send (the mail from the spool arrives), then New: To, Subject, Body, Check & Send.
VII_MAIL="35:393,578 25:215,578 3:t=300,192,bob@example.org 2:t=300,225,Test~subject 2:t=300,260,Short~body~from~the~Palm 2:260,578"
VII_LONG_MAIL="35:215,578 3:t=300,192,bob@example.org 2:t=300,225,Long~mail 2:t=300,260,$LONG_TEXT 2:260,578"
# Palm VIIx: Launcher, ABCNEWS, US (the test index).
VIIX_INDEX="35:232,225 25:212,332"
# Scroll the index down, open the secure page, then a page that does not exist.
VIIX_WEB="$VIIX_INDEX 15:627,553 2:627,553 2:627,553 2:627,553 2:627,553 2:270,543 20:237,560 3:260,578"
# Open each test page of the index in turn, going back to the index after each.
VIIX_PAGES="$VIIX_INDEX 15:220,316 15:472,140 6:220,449 15:472,140 6:220,482 20:472,140 6:220,515 20:472,140 6:220,548 15:472,140 6:220,581 15:472,140"

MAIL_CMDS='reset-soft;launch WMessaging'
LAUNCHER_CMDS='reset-soft;launch Launcher'

# Runs scenario $1 on slot $2. A subshell, so the settings of one scenario do not reach the next.
run_scenario() (
	local name=$1 slot=$2 secs device
	unset MAILS UL_BAD DL_BAD UL_DROP DL_DROP LOSS_SEED SUM_EXTRA
	case $name in
	vii-imsg)
		MAILS=$TEST_DIR/data/spool1.txt CMDS=$MAIL_CMDS TAPS=$VII_MAIL secs=130 device=PalmVII ;;
	viix-web)
		CMDS=$LAUNCHER_CMDS TAPS=$VIIX_WEB secs=150 device=PalmVIIx ;;
	viix-pages)
		CMDS=$LAUNCHER_CMDS TAPS=$VIIX_PAGES secs=270 device=PalmVIIx ;;
	vii-ulbad)
		UL_BAD=0.4 LOSS_SEED=5 SUM_EXTRA='Base: sending (REB|NACK)|RES from MAN|REB again'
		CMDS=$MAIL_CMDS TAPS=$VII_LONG_MAIL secs=150 device=PalmVII ;;
	viix-dlbad)
		DL_BAD=0.1 LOSS_SEED=3 SUM_EXTRA='repaired by RES' CMDS=$LAUNCHER_CMDS TAPS=$VIIX_INDEX secs=130 device=PalmVIIx ;;
	viix-drop)
		DL_DROP=0.3 LOSS_SEED=2 SUM_EXTRA='no answer, sending it again' CMDS=$LAUNCHER_CMDS TAPS=$VIIX_INDEX \
			secs=150 device=PalmVIIx ;;
	*)
		die "unknown scenario $name" ;;
	esac
	export MAILS UL_BAD DL_BAD DL_DROP LOSS_SEED SUM_EXTRA CMDS TAPS EXPECT_TAG=$name
	"$TEST_DIR/check.sh" "$slot" "$name" "$secs" "$device"
)

run_all() {
	local slot=$1 name names
	read -ra names <<< "$REPEATABLE_LIST"
	"$TEST_DIR/act.sh" "$slot" full > "$MBX_TEST_OUT/result-activation.txt" 2>&1 &
	for name in "${names[@]}"; do
		slot=$((slot + 1))
		run_scenario "$name" "$slot" > "$MBX_TEST_OUT/result-$name.txt" 2>&1 &
	done
	wait
	for name in activation "${names[@]}"; do
		head -1 "$MBX_TEST_OUT/result-$name.txt"
	done
	echo "details: $MBX_TEST_OUT/result-*.txt"
}

case $1 in
list)       echo "$REPEATABLE_LIST activation $LOSS_LIST" ;;
activation) "$TEST_DIR/act.sh" "${2:-0}" full ;;
all)        run_all "${2:-$DEFAULT_ALL_SLOT}" ;;
"")         die "usage: scenarios.sh NAME [SLOT] | all [SLOT] | list" ;;
*)          run_scenario "$1" "${2:-0}" ;;
esac
