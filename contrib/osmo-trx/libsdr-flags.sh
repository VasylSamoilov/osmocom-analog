#!/bin/sh
# Compiler and linker flags for a program outside this tree that links libsdr
# (osmo-trx's --with-libsdr=DIR). Run from anywhere; the tree must be built.
top=$(cd "$(dirname "$0")/../.." && pwd)
var() { sed -n "s/^$1 = //p" "$top/Makefile" | head -n 1; }
case "$1" in
--cflags)
	echo "-I$top/src"
	;;
--libs)
	s="$top/src"
	echo "$s/libsdr/libsdr.a $s/libfm/libfm.a $s/libam/libam.a $s/libfilter/libfilter.a" \
	     "$s/libdisplay/libdisplay.a $s/libfft/libfft.a $s/liboptions/liboptions.a" \
	     "$s/libwave/libwave.a $s/libchannels/libchannels.a $s/libsample/libsample.a" \
	     "$s/liblogging/liblogging.a $s/libtime/libtime.a" \
	     "$(var UHD_LIBS) $(var SOAPY_LIBS) $(var RPITX_LIBS) $(var LIBOSMOCORE_LIBS) -ldl -lpthread -lm"
	;;
*)
	echo "usage: $0 --cflags | --libs" >&2
	exit 1
	;;
esac
