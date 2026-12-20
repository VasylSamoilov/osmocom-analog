#!/bin/bash
# synth.sh SCENARIO...: synth.py scenarios (the base against scripted synthetic terminals, no
# emulator), one after the other, each in a network namespace of its own (unshare -rn, no root
# needed) with its own TUN device for --gateway-tun, so runs side by side and the host's devices do not
# meet. `synth.sh all` runs every scenario. Logs in MBX_TEST_OUT/synth/<scenario>/. Exit 0 when all pass.
. "$(dirname "$0")/lib.sh"

TUN=mbxs0
RUN_TIMEOUT_S=600

if [ -z "$MBX_IN_NAMESPACE" ]; then
	[ $# -gt 0 ] || die "usage: synth.sh SCENARIO... | all ($(python3 "$TEST_DIR/synth.py" list | sed 's/.*scenarios: //'))"
	MBX_IN_NAMESPACE=1 unshare -rn "$0" "$@" &
	inner=$!
	trap 'kill "$inner" 2> /dev/null; wait "$inner"; exit 1' TERM INT
	wait "$inner"
	exit $?
fi

tun_up() {
	ip link set lo up && ip tuntap add dev "$TUN" mode tun && ip addr add 10.255.255.254 peer 10.0.0.0/8 dev "$TUN" \
		&& ip link set "$TUN" mtu 512 up
}
tun_up || die "cannot set up $TUN in the network namespace"

if [ "$1" = all ]; then
	read -ra scenarios <<< "$(python3 "$TEST_DIR/synth.py" list | sed 's/.*scenarios: //')"
else
	scenarios=("$@")
fi
failed=0
for scenario in "${scenarios[@]}"; do
	SYNTH_TUN=$TUN timeout "$RUN_TIMEOUT_S" python3 -u "$TEST_DIR/synth.py" "$scenario" "$MBX_TEST_OUT/synth"
	result=$?
	[ "$result" -eq 0 ] || { echo "$scenario: exit $result"; failed=1; }
done
exit "$failed"
