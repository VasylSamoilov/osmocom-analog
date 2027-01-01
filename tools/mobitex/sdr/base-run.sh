#!/bin/bash
# Mobitex base station for the Palm VII test: USRP B210, TX downlink / RX uplink (FBI 4, uplink = downlink - 39 MHz).
# Records the uplink IQ for later decoding.  Stop with Ctrl-C (or kill its PID, pgrep -x mobitex).
#   DL_CH   downlink channel 3601..3990 (Palm range), default 3981 = 939.7625 MHz (uplink 861 = 900.7625 MHz)
#   TXGAIN  B210 TX gain dB (default 40: low, Palm is next to the antenna)
#   RXGAIN  B210 RX gain dB (default 40)
#   PPM     crystal correction for the B210 (default 0)
set -e
M=${MOBITEX_BIN:-$(cd "$(dirname "$0")/../../.." && pwd)/src/mobitex/mobitex}
DL_CH=${DL_CH:-3981}; UL_CH=$((DL_CH-3120))
TXGAIN=${TXGAIN:-40}; RXGAIN=${RXGAIN:-40}; PPM=${PPM:-0}
OUT=${OUT_DIR:-.}/run-$(date +%Y%m%d-%H%M%S)
mkdir -p "$OUT"; cd "$OUT"
echo "DL $DL_CH UL $UL_CH TX ${TXGAIN}dB RX ${RXGAIN}dB ppm $PPM -> $OUT"
exec "$M" --no-config --headless --tx-channel "$DL_CH" --rx-channel "$UL_CH" --upfreq "$UL_CH" --fbi 4 \
  --base-id 1 --area-id 1 \
  --sdr-uhd --sdr-samplerate 240000 --sdr-tx-gain "$TXGAIN" --sdr-rx-gain "$RXGAIN" --sdr-ppm "$PPM" \
  --write-iq-rx-wave uplink-iq.wav -v 6 "$@" > base.log 2>&1
