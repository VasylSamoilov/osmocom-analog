#!/bin/bash
# Independent uplink monitor on the RTL-SDR: records IQ around the uplink channel and a power log,
# so a Palm burst is seen even if osmocom's demodulator misses it.
#   DL_CH (default 3981) -> uplink 900.7625 MHz; PPM (RTL crystal error, default 4)
DL_CH=${DL_CH:-3981}; PPM=${PPM:-4}
F=$(python3 -c "print(int((890+($DL_CH-3120)*0.0125)*1e6))")
OUT=${OUT_DIR:-.}/rtl-$(date +%Y%m%d-%H%M%S); mkdir -p "$OUT"
echo "uplink $F Hz ppm $PPM -> $OUT"
exec rtl_sdr -f "$F" -s 1024000 -p "$PPM" -g 30 "$OUT/uplink-${F}-1024k.cu8"
