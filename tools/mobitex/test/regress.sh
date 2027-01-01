#!/bin/bash
# regress.sh: the base's receiver on seven uplink recordings of a real Palm VII.
# MBX_RECORDINGS is the directory with the recordings (unsigned 8-bit IQ, *.cu8). Each is converted for
# the base's file input, and what the base decoded from it (frame sync, header, frame type, MAN, FEC
# corrections, access request, MPAK header, refused MRMs, ACKs, returns) is compared with
# $MBX_BASELINES/recordings.txt. u130106-536.117 has an access request for 2 blocks followed by an MRM claiming
# 86, which the base does not answer. u130106-569.164 has one followed by an MRM whose MPAK sender is MAN 000000,
# not known here: the base acknowledges it and discards the MPAK.
# logout.cf32 is synthetic (../burstdec/mkup.py): a BORN, then a LOGOUT from subscription 0F0001, which is not
# logged in. It runs with 0F0001 defined and with no subscriptions: the base acknowledges the LOGOUT and logs it.
. "$(dirname "$0")/lib.sh"
require_var MBX_RECORDINGS

RECORDINGS="b339.074.cu8 b586.072.cu8 b1112.593.cu8 b1196.098.cu8 b1199.613.cu8 u130106-536.117.cu8 u130106-569.164.cu8"
BASE_TIMEOUT_S=60
DOWNLINK_CHANNEL=3981
UPLINK_CHANNEL=861
UPLINK_CENTRE_HZ=900762500
SAMPLE_RATE_HZ=240000
DEBUG_LEVEL=6
PATTERN='Sync found|Header:|RX Frame|Access request|Frame complete|CRC|bad|MRM: SenderMAN|MRM from MAN|sending ACK|MPAK from MAN|LOGOUT from'
LOGOUT_SUBSCRIPTION=0F0001:secret

CONVERTED=$MBX_TEST_OUT/recordings
mkdir -p "$CONVERTED"

# Runs the base on the converted recording $1, with the further options after it, and prints its decoded
# lines, each with the file name.
decode() {
	local name=$1
	shift
	timeout "$BASE_TIMEOUT_S" "$MOBITEX_BIN" --no-config --headless "$@" \
		--tx-channel "$DOWNLINK_CHANNEL" --rx-channel "$UPLINK_CHANNEL" --upfreq "$UPLINK_CHANNEL" \
		--fbi 4 --base-id 1 --area-id 1 \
		--sdr-rx-file "$CONVERTED/$name" --sdr-file-format cf32 --sdr-samplerate "$SAMPLE_RATE_HZ" \
		--sdr-file-centre "$UPLINK_CENTRE_HZ" --sdr-file-pace fast --sdr-tx-file /dev/null -v "$DEBUG_LEVEL" 2>&1 \
		| strip_colours | grep -E "$PATTERN" \
		| sed -E 's/^.*\(chan mobitex\) //; s/^[0-9:.]+ //' | sed "s/^/$name: /"
}

read -ra recordings <<< "$RECORDINGS"
SUMMARY=$MBX_TEST_OUT/summary-recordings.txt
for recording in "${recordings[@]}"; do
	name=$recording.cf32
	if [ ! -f "$CONVERTED/$name" ]; then
		python3 "$TEST_DIR/cu8-to-cf32.py" "$MBX_RECORDINGS/$recording" "$CONVERTED/$name" || die "cannot convert $recording"
	fi
	decode "$name"
done > "$SUMMARY"
python3 "$TEST_DIR/../burstdec/mkup.py" "$CONVERTED/logout.cf32" born logout > /dev/null || die "cannot synthesize logout.cf32"
{
	decode logout.cf32 --subscription "$LOGOUT_SUBSCRIPTION"
	decode logout.cf32
} >> "$SUMMARY"
compare_baseline "$SUMMARY" "$MBX_BASELINES/recordings.txt" recordings
