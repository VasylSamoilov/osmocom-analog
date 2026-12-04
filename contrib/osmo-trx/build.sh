#!/bin/sh
# Build osmo-trx-sdr (osmo-trx on libsdr, contrib/osmo-trx/osmo-trx) against
# this tree's libsdr. Build osmocom-analog first (src/libsdr/libsdr.a).
#
#   contrib/osmo-trx/build.sh [--build-dir DIR] [configure options ...]
#
# The sources are copied into DIR (default ~/.cache/osmocom-analog-osmo-trx)
# and built there, so the tree stays clean; a second run copies what changed
# and builds incrementally. configure runs once, or again when the options
# differ. Niced (nice -n 19). The program: DIR/Transceiver52M/osmo-trx-sdr.
#
# osmo-trx's own needs: libosmocore, libosmovty, libosmoctrl, libosmocoding,
# fftw3; plus what libsdr links (UHD, SoapySDR, librtlsdr; librpitx on a Pi).
# Configurations that ran: contrib/osmo-trx/examples/.
#
# The subtree: ~/projects/osmo-trx (branch rpitx-rtlsdr-backend) is the
# working repo; bring its changes in from the top of this tree with
#   git subtree pull --prefix=contrib/osmo-trx/osmo-trx ~/projects/osmo-trx rpitx-rtlsdr-backend --squash
set -e

here=$(cd "$(dirname "$0")" && pwd)
top=$(cd "$here/../.." && pwd)
build="$HOME/.cache/osmocom-analog-osmo-trx"
if [ "$1" = "--build-dir" ]; then
	build=$2
	shift 2
fi

if [ ! -f "$top/src/libsdr/libsdr.a" ]; then
	echo "No $top/src/libsdr/libsdr.a: build osmocom-analog first." >&2
	exit 1
fi

mkdir -p "$build"
# the sources; build products in DIR are kept (incremental)
(cd "$here/osmo-trx" && tar -cf - .) | (cd "$build" && tar -xf - --keep-newer-files 2>/dev/null || true)
# no git in the copy: the version from the subtree's commit
echo "0.0.0-osmocom-analog-$(git -C "$top" log -1 --format=%h -- contrib/osmo-trx/osmo-trx 2>/dev/null || echo unknown)" > "$build/.tarball-version"

opts="--with-libsdr=$top $*"
cd "$build"
if [ ! -f Makefile ] || [ "$(cat .build-sh-options 2>/dev/null)" != "$opts" ]; then
	nice -n 19 autoreconf -fi
	# shellcheck disable=SC2086
	nice -n 19 ./configure $opts
	echo "$opts" > .build-sh-options
fi
nice -n 19 make -j"$(nproc)"
echo "Built: $build/Transceiver52M/osmo-trx-sdr"
