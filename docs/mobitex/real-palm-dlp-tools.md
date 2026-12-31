# Real Palm VIIx: back up, read identity, activate (pilot-link and palm-ident.c)

Not run with a real VIIx. `palm-ident.py` does the same without pilot-link, knows the Palm i705 and USB, and sets the
clock: `activation-workflow.md` §2. It has run with a real i705.

## Hardware
Palm VIIx serial cradle or HotSync cable (DB9 RS-232) → USB-RS232 adapter (FTDI/PL2303/CH340) → `/dev/ttyUSB0`.
The user is in `dialout`. Check with `dmesg | tail` after plugging in.

## Tools (BUILT 2026-12-14: `tools/pl/bin/pilot-*`, `tools/palm-ident`)
Source fixes needed for GCC 14 (pilot-link as cloned does not build):
- `libpisock/linuxusb.c`: u_write/u_read return `ssize_t` (u_write takes `const unsigned char*`); add `#include <sys/socket.h>` (for recv).
- `src/pilot-read-{notepad,palmpix,screenshot,veo}.c`: `png_voidp_NULL` / `png_error_ptr_NULL` → `NULL` (removed from libpng).
- `src/pilot-read-todos.c`: `pi_file_read_record` takes `size_t*`; read into a temp instead of `&int`.
- `src/Makefile`: `RL_LIBS = -lreadline` (configure left it empty; pilot-dlpsh failed to link).

- pilot-link (maintained fork) cloned to `tools/pilot-link`, built into `tools/pl`:
  `cd tools/pilot-link && ./configure --prefix=$PWD/../pl --without-perl --without-python --without-tcl --without-java --without-png --without-readline && make -j8 && make install`
- `palm-ident.c` (`tools/mobitex/palm-dlp/`, copied next to `pl`): reads and sets the Mobitex identity over DLP RPC. Build:
  `cd tools && gcc -o palm-ident palm-ident.c -I pl/include -L pl/lib -lpisock -Wl,-rpath,$PWD/pl/lib`

All of these use DLP RPC (Palm OS 3.5 supports it; OS 5 does not), so nothing has to be installed on the Palm.
Every command waits for the HotSync button on the cradle. `palm-ident.c` always ends the HotSync, also when a command
fails; Ctrl-C takes effect after the end.

## Procedure (back up and read before writing anything)
1. **All databases**: `pl/bin/pilot-xfer -p /dev/ttyUSB0 -b palm-backup/`
2. **Identity**: `./palm-ident -p /dev/ttyUSB0 read`
   - MAN ≥ 0x30 → activated. MAN 0x20..0x2E or 0 → not activated (the stack never sends BORN/ACTIVE/LOWPOWER on its own).
   - 'inet' 'IP' 10.x.y.z gives the unit's old MAN (e.g. 10.1.134.165 → 0x0186A5 = 100005).
3. **Activate** (only after 1–2):
   `./palm-ident -p /dev/ttyUSB0 set-man 0x0186A5 palmuser`
   This sets the MAN through the Palm's own system call over DLP RPC; the Palm keeps it in its non-volatile preferences.
   Then soft-reset, run Activate once (it should say "Handheld Already Activated"), and check Diagnostics → Details: Service Activated Yes, MAN Number 100005.
   Undo: set-man with the old value from step 2 (the database backup does not hold the MAN).

## What the emulator showed
With MAN set, and the base sending CFlags-2 "roam" headers plus SVP/FRI, the Palm transmits an MRM to MAN 1 (LOWPOWER) in an FRI slot.
On the real device, after step 3, watch the uplink (downlink − 39 MHz) for that burst.
