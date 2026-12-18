#!/bin/bash
# Headless CloudPilot (Palm VIIx) on a private Xvfb display.
#   ./emu.sh start [image]   start Xvfb :79 (NVIDIA-safe) + emulator, default image = saved post-Setup session
#   ./emu.sh cmd 'launch Diagnostics'   send a CLI command (launch, save-image FILE, dump-memory ...)
#   ./emu.sh shot FILE.png   screenshot
#   ./emu.sh tap X Y         click at screen coordinates
#   ./emu.sh log             tail DSP/stderr log
#   ./emu.sh stop            stop emulator (Xvfb is kept)
#   ./emu.sh xvfb            only bring up the Xvfb display (for tools that start the emulator themselves)
set -e
# PALM_DIR: cloudpilot-bin and the session images (default: this directory)
cd "${PALM_DIR:-$(dirname "$0")}"
D=~/.cache/palm-emu; mkdir -p "$D"
DISP=:79
IMG_DEFAULT=palm-viix-activated.img
# Emulated activation: the patched emulator keeps the NV prefs (PALM_NVPREFS=<file> across runs);
# these give their factory state: rdio#3 MAN, inet IP, inet UN.
export PALM_MAN=${PALM_MAN:-0x0186A5} PALM_USER=${PALM_USER:-palmuser}

xvfb_up() {
    [ -e /tmp/.X11-unix/X79 ] && DISPLAY=$DISP timeout 3 xdpyinfo >/dev/null 2>&1 && return
    # hide /dev/dri: with the NVIDIA driver a plain Xvfb wedges in the kernel
    __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json \
        unshare -rm sh -c 'mount -t tmpfs none /dev/dri && exec "$@"' sh \
        Xvfb $DISP -screen 0 800x900x24 -nolisten tcp > "$D/xvfb.log" 2>&1 &
    echo $! > "$D/xvfb.pid"
    for _ in $(seq 1 30); do [ -e /tmp/.X11-unix/X79 ] && break; sleep 0.1; done
}

case "$1" in
start)
    xvfb_up
    IMG=${2:-$IMG_DEFAULT}
    rm -f "$D/cmd.fifo"; mkfifo "$D/cmd.fifo"
    setsid sh -c "exec 3<>'$D/cmd.fifo'; DISPLAY=$DISP SDL_AUDIODRIVER=dummy exec ./cloudpilot-bin '$IMG' -d PalmVIIx $EMU_ARGS <&3 > '$D/cp.out' 2> '$D/cp.err'" &
    echo $! > "$D/cp.pid"; sleep 3; echo "started $IMG pid $(cat $D/cp.pid)";;
cmd)  echo "$2" > "$D/cmd.fifo"; sleep 2; tail -3 "$D/cp.out";;
shot) DISPLAY=$DISP timeout 10 import -window root "$2"; echo "$2";;
tap)  DISPLAY=$DISP xdotool mousemove "$2" "$3" click 1;;
log)  grep -v 'portD READ' "$D/cp.err" | tail -n "${2:-40}";;
xvfb) xvfb_up; echo "Xvfb $DISP up";;
stop) kill "$(cat "$D/cp.pid")" 2>/dev/null || true; echo stopped;;
*) sed -n 2,9p "$0";;
esac
