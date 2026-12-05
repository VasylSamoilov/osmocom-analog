#!/bin/sh
# Build osmo-trx-sdr (osmo-trx on libsdr) against this tree's libsdr. Build
# osmocom-analog first (src/libsdr/libsdr.a).
#
#   contrib/osmo-trx/build.sh [--build-dir DIR] [--osmo-trx DIR|URL] [--branch B] [configure options ...]
#
# osmo-trx on libsdr lives in its own repository, a fork of osmocom/osmo-trx
# whose master is upstream's: https://github.com/VasylSamoilov/osmo-trx,
# branch libsdr (known good with this tree: osmo-trx dada622 with
# osmocom-analog d6bd4d5, 2026-12-05).
#
# By default the branch is cloned into DIR (default
# ~/.cache/osmocom-analog-osmo-trx), and fetched and checked out again on the
# next run. --osmo-trx URL takes another repository, --branch another branch.
# --osmo-trx DIR takes a local checkout as it is (uncommitted changes too):
# it is copied into DIR, which then must not be a clone, so the checkout stays
# clean; a second run copies what changed and builds incrementally.
#
# configure runs once, or again when the options differ. Niced (nice -n 19).
# The program: DIR/Transceiver52M/osmo-trx-sdr.
#
# osmo-trx's own needs: libosmocore, libosmovty, libosmoctrl, libosmocoding,
# fftw3; plus what libsdr links (UHD, SoapySDR, librtlsdr; librpitx on a Pi).
# Configurations that ran: contrib/osmo-trx/examples/.
set -e

here=$(cd "$(dirname "$0")" && pwd)
top=$(cd "$here/../.." && pwd)
build="$HOME/.cache/osmocom-analog-osmo-trx"
src="https://github.com/VasylSamoilov/osmo-trx.git"
branch="libsdr"
while :; do
	case "$1" in
	--build-dir) build=$2; shift 2 ;;
	--osmo-trx) src=$2; shift 2 ;;
	--branch) branch=$2; shift 2 ;;
	*) break ;;
	esac
done

if [ ! -f "$top/src/libsdr/libsdr.a" ]; then
	echo "No $top/src/libsdr/libsdr.a: build osmocom-analog first." >&2
	exit 1
fi

if [ -d "$src" ]; then
	# a local checkout: copied, build products in DIR are kept (incremental)
	src=$(cd "$src" && pwd)
	if [ -d "$build/.git" ]; then
		echo "$build is a clone; give another --build-dir for a local checkout." >&2
		exit 1
	fi
	mkdir -p "$build"
	(cd "$src" && git ls-files -z --cached --others --exclude-standard | tar --null -T - -cf -) | (cd "$build" && tar -xf - --keep-newer-files 2>/dev/null || true)
	# no git in the copy: the version from the checkout's commit
	echo "0.0.0-osmocom-analog-$(git -C "$src" describe --always --dirty 2>/dev/null || echo unknown)" > "$build/.tarball-version"
elif [ -d "$build/.git" ]; then
	git -C "$build" fetch -q "$src" "$branch"
	git -C "$build" checkout -q --detach FETCH_HEAD
elif [ -e "$build" ] && [ -n "$(ls -A "$build")" ]; then
	echo "$build exists and is not a clone (an older copy?): remove it or give another --build-dir." >&2
	exit 1
else
	git clone -q -b "$branch" "$src" "$build"
fi
echo "osmo-trx: $src ${branch:+($branch)} at $( [ -d "$build/.git" ] && git -C "$build" log -1 --format=%h || cat "$build/.tarball-version")"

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
