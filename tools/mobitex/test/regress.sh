#!/bin/bash
# regress.sh: the base's receiver on five uplink recordings of a real Palm VII.
# MBX_RECORDINGS is the directory with the recordings (unsigned 8-bit IQ, *.cu8). Each is converted for
# the base's file input, and what the base decoded from it (frame sync, header, frame type, MAN, FEC
# corrections, access request) is compared with $MBX_BASELINES/recordings.txt.
. "$(dirname "$0")/lib.sh"
require_var MBX_RECORDINGS

RECORDINGS="b339.074.cu8 b586.072.cu8 b1112.593.cu8 b1196.098.cu8 b1199.613.cu8"
BASE_TIMEOUT_S=60
DOWNLINK_CHANNEL=3981
UPLINK_CHANNEL=861
UPLINK_CENTRE_HZ=900762500
SAMPLE_RATE_HZ=240000
DEBUG_LEVEL=6
PATTERN='Sync found|Header:|RX Frame|Access request|Frame complete|CRC|bad'

CONVERTED=$MBX_TEST_OUT/recordings
mkdir -p "$CONVERTED"

# Runs the base on the converted recording $1 and prints its decoded lines, each with the file name.
decode() {
	local name=$1
	timeout "$BASE_TIMEOUT_S" "$MOBITEX_BIN" --no-config --headless -T -R \
		--tx-channel "$DOWNLINK_CHANNEL" --rx-channel "$UPLINK_CHANNEL" --fbi 4 --base-id 1 --area-id 1 \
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
compare_baseline "$SUMMARY" "$MBX_BASELINES/recordings.txt" recordings
