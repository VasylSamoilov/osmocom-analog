#!/bin/bash
# mbx.sh SLOT TAG SECS DEVICE: one run of the MbxTest Palm application (../palm-test), called by
# scenarios.sh with CMDS and TAPS set. The base routes the Palm's IP through a TUN device
# (--gateway-tun mbx0) to echo-server.py, which answers TCP and UDP. MbxTest copies each test run's
# output into Memo Pad; the emulator's backup at the end of the run brings those memos out, and
# mbx-sum.sh (check.sh's APP_SUM) reads the results from them. A screenshot is taken every few seconds
# to look at the run.
# The run has a network namespace of its own (unshare -rn, no root needed) with its own mbx0, set up
# as in ../palm-test/README.md, so runs on several slots at once do not meet.
# More settings in the environment:
#   MBX_IGNORE  summary lines not compared (extended regular expression, see mbx-sum.sh)
#   MBX_GCOV    a directory for the counters of a coverage build of the base (GCOV_PREFIX)
. "$(dirname "$0")/lib.sh"

SLOT=$1
TAG=$2
SECS=$3
DEVICE=$4
[ -n "$DEVICE" ] || die "usage: mbx.sh SLOT TAG SECS DEVICE"

SHOT_INTERVAL_S=3
TUN=mbx0
TUN_MTU=512
# The host's side of the TUN device: the address the Palm reaches inside 10/8 and the one outside it.
TUN_PEER_ADDR=10.255.255.254
TUN_PALM_NET=10.0.0.0/8
TUN_HOST_ADDR=172.31.255.254/32

if [ -z "$MBX_IN_NAMESPACE" ]; then
	slot_setup "$SLOT"
	xvfb_up "$DISP"
	MBX_IN_NAMESPACE=1 unshare -rn "$0" "$@" &
	inner=$!
	trap 'kill "$inner" 2> /dev/null; wait "$inner"; exit 1' TERM INT
	wait "$inner"
	exit $?
fi

tun_up() {
	ip link set lo up && ip tuntap add dev "$TUN" mode tun \
		&& ip addr add "$TUN_PEER_ADDR" peer "$TUN_PALM_NET" dev "$TUN" \
		&& ip addr add "$TUN_HOST_ADDR" dev "$TUN" && ip link set "$TUN" mtu "$TUN_MTU" up
}
tun_up || die "$TAG: cannot set up $TUN in the network namespace"

slot_setup "$SLOT"
RUN=$MBX_TEST_OUT/run-$SLOT
RUN_SHOTS_DIR=$MBX_TEST_OUT/shots/$TAG-run
export ECHO_LOG=$RUN/echo-$TAG.txt APP_SUM=$TEST_DIR/mbx-sum.sh SAVE_BACKUP=1
export BASE_ARGS="--gateway-tun $TUN $BASE_ARGS" SHOTS=
[ -n "$MBX_GCOV" ] && export GCOV_PREFIX=$MBX_GCOV
mkdir -p "$RUN"
rm -rf "$RUN_SHOTS_DIR"
mkdir -p "$RUN_SHOTS_DIR"

python3 -u "$TOOLS_DIR/palm-test/echo-server.py" > "$ECHO_LOG" 2>&1 &
echo_server=$!
(
	n=0
	while sleep "$SHOT_INTERVAL_S"; do
		n=$((n + 1))
		DISPLAY=$DISP timeout "$SCREENSHOT_TIMEOUT_S" import -window root "$RUN_SHOTS_DIR/$(printf %04d "$n").png"
	done
) &
shooter=$!
check=
trap 'kill "$shooter" "$echo_server" 2> /dev/null; [ -n "$check" ] && kill "$check" 2> /dev/null && wait "$check"; exit 1' TERM INT
"$TEST_DIR/check.sh" "$SLOT" "$TAG" "$SECS" "$DEVICE" &
check=$!
wait "$check"
result=$?
check=
kill "$shooter" "$echo_server" 2> /dev/null
exit "$result"
