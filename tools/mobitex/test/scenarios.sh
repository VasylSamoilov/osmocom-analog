#!/bin/bash
# scenarios.sh NAME [SLOT]   one scenario on slot SLOT (default 0); PASS or FAIL against $MBX_BASELINES/NAME.txt
# scenarios.sh all [SLOT]    the activation and the repeatable scenarios at once, on SLOT (default 4) and the
#                            slots after it; the results are printed when all have ended
# scenarios.sh mbx [S1 S2 S3] the MbxTest scenarios (MBX_LIST), three at a time on slots S1 to S3 (default
#                            12, 13 and 14)
# scenarios.sh list          the scenario names
# 'all' and 'mbx' exit with 1 when a scenario did not pass (or store a baseline).
# Each scenario is a check.sh run with its own user actions; its summary lists the events seen, not
# their counts. The loss scenarios (LOSS_LIST) do not give the same summary on every run, so they are
# not part of 'all'.
. "$(dirname "$0")/lib.sh"
export SETS=1 SHOTS=1

DEFAULT_ALL_SLOT=4
REPEATABLE_LIST="vii-imsg viix-web viix-pages vii-apps"
LOSS_LIST="vii-ulbad viix-dlbad viix-drop"
# The Palm i705 scenarios (the activated image of MBX_I705_NV), run one by one.
I705_LIST="i705-web i705-pages i705-mail"

LONG_TEXT="The~quick~brown~fox~jumps~over~the~lazy~dog.~Pack~my~box~with~five~dozen~liquor~jugs.~How~vexingly~quick~daft~zebras~jump!~Sphinx~of~black~quartz,~judge~my~vow.~The~five~boxing~wizards~jump~quickly.~Amazingly~few~discotheques~provide~jukeboxes."
# Palm VII iMessenger: Check & Send (the mail from the spool arrives), then New: To, Subject, Body, Check & Send.
VII_MAIL="35:393,578 25:215,578 3:t=300,192,bob@example.org 2:t=300,225,Test~subject 2:t=300,260,Short~body~from~the~Palm 2:260,578"
VII_LONG_MAIL="35:215,578 3:t=300,192,bob@example.org 2:t=300,225,Long~mail 2:t=300,260,$LONG_TEXT 2:260,578"
# Palm VIIx: Launcher, ABCNEWS, US (the test index).
VIIX_INDEX="35:232,225 25:212,332"
# Scroll the index to its end, open the missing page, OK on its error, then the secure page (the two rows
# above the last one, "sample applications").
VIIX_WEB="$VIIX_INDEX 15:627,553 2:627,553 2:627,553 2:627,553 2:627,553 2:270,510 20:237,560 3:260,545"
# Palm VII: Launcher, ABCNEWS, US (the test index), scroll to its end, the sample applications, Weather,
# Back, scroll the applications down, Photo.
VII_DOWN=$(printf '1:626,553 %.0s' {1..7})
VII_APPS="35:242,232 5:215,337 24:626,553 $VII_DOWN 1:251,571 30:236,301 30:464,139 3:626,553 $VII_DOWN 1:392,490"
# Open each test page of the index in turn, going back to the index once it has arrived: a 512-byte
# MPAK takes about 1.4 s on air, the 4 KB page 9 of them and the 8 KB page 17.
VIIX_PAGES="$VIIX_INDEX 15:220,316 15:472,140 6:220,449 25:472,140 6:220,482 35:472,140 6:220,515 12:472,140 6:220,548 15:472,140 6:220,581 15:472,140"

# Palm i705: MyPalm, OK on its reminder, News (the test index).
I705_INDEX="22:233,560 3:265,395"
# Page the index down to its end (the pen held on the scroll bar below its thumb), open the missing
# page, OK on its error, then the secure page.
I705_WEB="$I705_INDEX 25:p=627,530 3:260,503 25:233,560 3:260,536"
# Open test pages of the index in turn (minimal, 1024, 4096 and 8192 bytes, images, error reply),
# going back to the index after each; OK on the error reply.
I705_PAGES="$I705_INDEX 25:220,251 25:472,138 6:220,383 25:472,138 6:220,449 30:472,138 6:220,482 40:472,138 6:220,515 45:472,138 6:220,548 25:233,560"
# MultiMail: Get Mail, Messages (not only the subjects), OK.
I705_MAIL="35:350,578 3:505,495 2:232,563"
# MultiMail: OK on the end of Get Mail; Options, Servers..., Server..., the e-mail address and name of the
# outgoing mail, More... (the gateway it goes to), OK on the three forms.
I705_SMTP="35:385,566 3:200,730 3:398,140 3:400,180 4:352,566 4:t=400,405,user@example.org 2:t=490,510,Test~User 2:348,566 4:225,566 3:225,566 3:222,566"
# MultiMail: New, To, Subject, body, Send; then the Sent folder.
I705_SEND="3:208,578 4:t=400,190,bob@example.org 2:t=400,308,Test~from~the~i705 2:t=380,400,Short~body~from~the~Palm~i705 2:210,578 20:580,138 2:480,275"

MAIL_CMDS='reset-soft;launch WMessaging'
LAUNCHER_CMDS='reset-soft;launch Launcher'
# The launch about 10 s after the reset (see MBX_CMDS).
I705_CMDS='reset-soft;debug-info;debug-info;debug-info;launch MyPalm'
I705_MAIL_CMDS='reset-soft;debug-info;debug-info;debug-info;launch MultiMail'

# MbxTest (../palm-test) through the base's IP gateway, each run by mbx.sh.
MBX_LIST="mbx-tcp mbx-udp mbx-ping mbx-ctp mbx-all mbx-all-vii mbx-all-i705"
DEFAULT_MBX_SLOTS=(12 13 14)
# Install, soft reset, and the launch about 10 s after the reset: an install or launch given while the
# Palm is still starting up may never complete. The emulator command debug-info only prints the debugger
# state; the bridge waits 2 s after each command.
MBX_CMDS="install $TOOLS_DIR/palm-test/MbxTest.prc;reset-soft;debug-info;debug-info;debug-info;debug-info;launch MbxTest"
# MbxTest's buttons TCP, UDP, Ping, CTP and All on the X display.
MBX_TCP=208,228
MBX_UDP=301,228
MBX_PING=394,228
MBX_CTP=487,228
MBX_ALL=226,270
MBX_START_S=45		# MbxTest has opened the network by then
# The Host field changed to 10.255.255.254 (follows a delay): tap the end of the field, erase its 14
# characters, type the address.
MBX_HOST_10="460,186 $(printf '0:k=BackSpace %.0s' {1..14})1:t=460,186,10.255.255.254"

# Runs scenario $1 on slot $2. A subshell, so the settings of one scenario do not reach the next.
run_scenario() (
	local name=$1 slot=$2 secs device runner=$TEST_DIR/check.sh
	unset MAILS UL_BAD DL_BAD UL_DROP DL_DROP LOSS_SEED SUM_EXTRA MBX_IGNORE
	case $name in
	mbx-tcp)
		runner=$TEST_DIR/mbx.sh CMDS=$MBX_CMDS TAPS="$MBX_START_S:$MBX_TCP 25:$MBX_HOST_10 3:$MBX_TCP" \
			secs=110 device=PalmVIIx ;;
	mbx-udp)
		runner=$TEST_DIR/mbx.sh CMDS=$MBX_CMDS TAPS="$MBX_START_S:$MBX_UDP" secs=80 device=PalmVIIx ;;
	mbx-ping)
		runner=$TEST_DIR/mbx.sh CMDS=$MBX_CMDS TAPS="$MBX_START_S:$MBX_PING 20:$MBX_HOST_10 3:$MBX_PING" \
			secs=110 device=PalmVIIx ;;
	mbx-ctp)
		runner=$TEST_DIR/mbx.sh CMDS=$MBX_CMDS TAPS="$MBX_START_S:$MBX_CTP" secs=100 device=PalmVIIx ;;
	mbx-all)
		runner=$TEST_DIR/mbx.sh CMDS=$MBX_CMDS TAPS="$MBX_START_S:$MBX_ALL" secs=290 device=PalmVIIx ;;
	mbx-all-vii)
		runner=$TEST_DIR/mbx.sh CMDS=$MBX_CMDS TAPS="$MBX_START_S:$MBX_ALL" secs=290 device=PalmVII ;;
	mbx-all-i705)
		runner=$TEST_DIR/mbx.sh CMDS=$MBX_CMDS TAPS="$MBX_START_S:$MBX_ALL" secs=180 device=PalmI705 ;;
	i705-web)
		CMDS=$I705_CMDS TAPS=$I705_WEB secs=130 device=PalmI705 ;;
	i705-pages)
		CMDS=$I705_CMDS TAPS=$I705_PAGES secs=340 device=PalmI705 ;;
	i705-mail)
		MAILS=$TEST_DIR/data/spool1.txt CMDS=$I705_MAIL_CMDS TAPS="$I705_MAIL $I705_SMTP $I705_SEND" \
			secs=230 device=PalmI705 ;;
	vii-imsg)
		MAILS=$TEST_DIR/data/spool1.txt CMDS=$MAIL_CMDS TAPS=$VII_MAIL secs=130 device=PalmVII ;;
	viix-web)
		CMDS=$LAUNCHER_CMDS TAPS=$VIIX_WEB secs=150 device=PalmVIIx ;;
	viix-pages)
		CMDS=$LAUNCHER_CMDS TAPS=$VIIX_PAGES secs=270 device=PalmVIIx ;;
	vii-apps)
		CMDS=$LAUNCHER_CMDS TAPS=$VII_APPS secs=270 device=PalmVII ;;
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
	export MAILS UL_BAD DL_BAD DL_DROP LOSS_SEED SUM_EXTRA MBX_IGNORE CMDS TAPS EXPECT_TAG=$name
	"$runner" "$slot" "$name" "$secs" "$device"
)

# The MbxTest scenarios, three at a time on the slots given (default 12, 13 and 14).
run_mbx() {
	local slots=("$@") names name i=0
	[ ${#slots[@]} = 3 ] || slots=("${DEFAULT_MBX_SLOTS[@]}")
	read -ra names <<< "$MBX_LIST"
	for name in "${names[@]}"; do
		run_scenario "$name" "${slots[$((i % 3))]}" > "$MBX_TEST_OUT/result-$name.txt" 2>&1 &
		i=$((i + 1))
		[ $((i % 3)) = 0 ] && wait
	done
	wait
	print_results "${names[@]}"
}

# Prints the result line of each scenario named; returns 1 unless every one passed or stored a baseline.
print_results() {
	local name line status=0
	for name in "$@"; do
		if line=$(grep -m 1 -E "^${name}[: ].*(PASS|FAIL|baseline stored)" "$MBX_TEST_OUT/result-$name.txt"); then
			echo "$line"
			[[ $line == *FAIL* ]] && status=1
		else
			echo "$name: no result ($MBX_TEST_OUT/result-$name.txt)"
			status=1
		fi
	done
	echo "details: $MBX_TEST_OUT/result-*.txt"
	return $status
}

run_all() {
	local slot=$1 name names
	read -ra names <<< "$REPEATABLE_LIST"
	"$TEST_DIR/act.sh" "$slot" full > "$MBX_TEST_OUT/result-activation.txt" 2>&1 &
	for name in "${names[@]}"; do
		slot=$((slot + 1))
		run_scenario "$name" "$slot" > "$MBX_TEST_OUT/result-$name.txt" 2>&1 &
	done
	wait
	print_results activation "${names[@]}"
}

# Builds MbxTest.prc from the sources of this tree, or brings it up to date; the emulator cannot
# launch an application whose install failed.
build_mbxtest() {
	make -s -C "$TOOLS_DIR/palm-test" || die "cannot build MbxTest in $TOOLS_DIR/palm-test"
}

case $1 in
list)       echo "$REPEATABLE_LIST activation $LOSS_LIST $I705_LIST $MBX_LIST" ;;
activation) "$TEST_DIR/act.sh" "${2:-0}" full ;;
all)        run_all "${2:-$DEFAULT_ALL_SLOT}" ;;
mbx)        shift; build_mbxtest; run_mbx "$@" ;;
mbx-*)      build_mbxtest; run_scenario "$1" "${2:-0}" ;;
"")         die "usage: scenarios.sh NAME [SLOT] | all [SLOT] | mbx [SLOT SLOT SLOT] | list" ;;
*)          run_scenario "$1" "${2:-0}" ;;
esac
