dnl Process this file with autoconf to produce a configure script
AC_INIT([abcnetz],[m4_esyscmd(./git-version-gen .tarball-version)],[jolly@eversberg.eu])

AM_INIT_AUTOMAKE([dist-bzip2 subdir-objects])

AC_CONFIG_MACRO_DIR([m4])

dnl kernel style compile messages
m4_ifdef([AM_SILENT_RULES], [AM_SILENT_RULES([yes])])

dnl checks for programs
AC_PROG_MAKE_SET
AC_PROG_CC
AC_PROG_CXX
AC_PROG_INSTALL
AC_PROG_RANLIB

dnl Checks for typedefs, structures and compiler characteristics

AC_CANONICAL_HOST

AC_CHECK_LIB([m], [main], [], [echo "Failed to find lib!" ; exit -1])
AC_CHECK_LIB([pthread], [main], [], [echo "Failed to find lib!" ; exit -1])

PKG_CHECK_MODULES(LIBOSMOCORE, libosmocore >= 1.6.0)
dnl 3.2.0: telephone-event as a codec (default format, no channels)
PKG_CHECK_MODULES(LIBOSMOCC, libosmocc >= 3.2.0)

with_sdr=no
soapy_0_8_0_or_higher=
AC_ARG_WITH([alsa], [AS_HELP_STRING([--with-alsa], [compile with Alsa driver @<:@default=check@:>@]) ], [], [with_alsa="check"])
AC_ARG_WITH([uhd], [AS_HELP_STRING([--with-uhd], [compile with UHD driver @<:@default=check@:>@]) ], [], [with_uhd="check"])
AC_ARG_WITH([soapy], [AS_HELP_STRING([--with-soapy], [compile with SoapySDR driver @<:@default=check@:>@]) ], [], [with_soapy="check"])
AC_ARG_WITH([rpitx], [AS_HELP_STRING([--with-rpitx], [compile with rpitx driver for Raspberry Pi GPIO TX @<:@default=check@:>@]) ], [], [with_rpitx="check"])
AC_ARG_WITH([rtlsdr], [AS_HELP_STRING([--with-rtlsdr], [compile with the RTL-SDR RX driver (--sdr-rx-rtl); librtlsdr.so.0 is loaded at run time, the build needs only dlopen() @<:@default=check@:>@]) ], [], [with_rtlsdr="check"])
AC_ARG_WITH([flac], [AS_HELP_STRING([--with-flac], [read and write FLAC files (libwave); libFLAC is loaded at run time, the build needs only dlopen() @<:@default=check@:>@]) ], [], [with_flac="check"])
AC_ARG_WITH([imagemagick], [AS_HELP_STRING([--with-imagemagick], [compile with ImageMagick support @<:@default=check@:>@]) ], [], [with_imagemagick="check"])
AC_ARG_WITH([fuse], [AS_HELP_STRING([--with-fuse], [compile with FUSE support @<:@default=check@:>@]) ], [], [with_fuse="check"])
AC_ARG_WITH([gnutls], [AS_HELP_STRING([--with-gnutls], [compile osmo-web with HTTPS by GnuTLS @<:@default=check@:>@]) ], [], [with_gnutls="check"])
AS_IF([test "x$with_alsa" != xno], [PKG_CHECK_MODULES(ALSA, alsa >= 1.0, with_alsa=yes, with_alsa=no)])
AS_IF([test "x$with_uhd" != xno], [PKG_CHECK_MODULES(UHD, uhd >= 3.0.0, with_sdr=yes with_uhd=yes, with_uhd=no)])
AS_IF([test "x$with_soapy" != xno], [PKG_CHECK_MODULES(SOAPY, SoapySDR >= 0.8.0, soapy_0_8_0_or_higher="-DSOAPY_0_8_0_OR_HIGHER", soapy_0_8_0_or_higher=)])
AS_IF([test "x$with_soapy" != xno], [PKG_CHECK_MODULES(SOAPY, SoapySDR >= 0.5.0, with_sdr=yes with_soapy=yes, with_soapy=no)])
AS_IF([test "x$with_rpitx" != xno], [AC_CHECK_LIB([rpitx], [main], [with_sdr=yes with_rpitx=yes RPITX_LIBS="-lrpitx -lstdc++"], [with_rpitx=no])])
dnl dlopen(): the RTL-SDR driver, and the RTL centre correction via SoapySDR (librtlsdr's symbols)
AC_SEARCH_LIBS([dlopen], [dl], [have_dlopen=yes], [have_dlopen=no])
AS_IF([test "x$with_rtlsdr" != xno -a "x$have_dlopen" == xyes], [with_sdr=yes with_rtlsdr=yes], [with_rtlsdr=no])
AS_IF([test "x$with_flac" != xno -a "x$have_dlopen" == xyes], [with_flac=yes], [with_flac=no])
AS_IF([test "x$with_imagemagick" != xno], [PKG_CHECK_MODULES(IMAGEMAGICK6, ImageMagick >= 6.0.0, with_imagemagick6=yes, with_imagemagick6=no)])
AS_IF([test "x$with_imagemagick" != xno], [PKG_CHECK_MODULES(IMAGEMAGICK7, ImageMagick >= 7.0.0, with_imagemagick7=yes with_imagemagick6=no, with_imagemagick7=no)])
AS_IF([test "x$with_fuse" != xno], with_fuse=check)
AS_IF([test "x$with_fuse" == xcheck], [PKG_CHECK_MODULES(FUSE, fuse3 >= 0.30.0, with_fuse=yes, with_fuse=check)])
AS_IF([test "x$with_fuse" == xcheck], [PKG_CHECK_MODULES(FUSE, fuse2 >= 0.29.0, with_fuse=yes, with_fuse=check)])
AS_IF([test "x$with_fuse" == xcheck], [PKG_CHECK_MODULES(FUSE, fuse >= 0.29.0, with_fuse=yes, with_fuse=check)])
AS_IF([test "x$with_fuse" == xcheck], with_fuse=no)
dnl 3.6.5: TLS 1.3
AS_IF([test "x$with_gnutls" != xno], [PKG_CHECK_MODULES(GNUTLS, gnutls >= 3.6.5, with_gnutls=yes, with_gnutls=no)])
AM_CONDITIONAL(HAVE_ALSA, test "x$with_alsa" == "xyes" )
AM_CONDITIONAL(HAVE_UHD, test "x$with_uhd" == "xyes" )
AM_CONDITIONAL(HAVE_SOAPY, test "x$with_soapy" == "xyes" )
AM_CONDITIONAL(HAVE_RPITX, test "x$with_rpitx" == "xyes" )
AM_CONDITIONAL(HAVE_RTLSDR, test "x$with_rtlsdr" == "xyes" )
AM_CONDITIONAL(HAVE_FLAC, test "x$with_flac" == "xyes" )
AM_CONDITIONAL(HAVE_SDR, test "x$with_sdr" == "xyes" )
AM_CONDITIONAL(HAVE_MAGICK6, test "x$with_imagemagick6" == "xyes" )
AM_CONDITIONAL(HAVE_MAGICK7, test "x$with_imagemagick7" == "xyes" )
AM_CONDITIONAL(HAVE_FUSE, test "x$with_fuse" == "xyes" )
AM_CONDITIONAL(HAVE_GNUTLS, test "x$with_gnutls" == "xyes" )
dnl FUSE requires 64-bit off_t, add flag for 32-bit systems
AC_CHECK_SIZEOF([void *])
AS_IF([test "x$with_fuse" == "xyes" -a "$ac_cv_sizeof_void_p" = "4"],[FUSE_CFLAGS="$FUSE_CFLAGS -D_FILE_OFFSET_BITS=64"])
AS_IF([test "x$with_alsa" == "xyes"],[AC_MSG_NOTICE( Compiling with Alsa support )], [AC_MSG_NOTICE( Alsa sound card not supported. Consider adjusting the PKG_CONFIG_PATH environment variable if you installed software in a non-standard prefix. )])
AS_IF([test "x$with_uhd" == "xyes"],[AC_MSG_NOTICE( Compiling with UHD SDR support )], [AC_MSG_NOTICE( UHD SDR not supported. Consider adjusting the PKG_CONFIG_PATH environment variable if you installed software in a non-standard prefix. )])
AS_IF([test "x$with_soapy" == "xyes"],[AC_MSG_NOTICE( Compiling with SoapySDR support )], [AC_MSG_NOTICE( SoapySDR not supported. Consider adjusting the PKG_CONFIG_PATH environment variable if you installed software in a non-standard prefix. )])
AS_IF([test "x$with_rpitx" == "xyes"],[AC_MSG_NOTICE( Compiling with rpitx support for Raspberry Pi GPIO TX )], [AC_MSG_NOTICE( rpitx not found. Install librpitx for Raspberry Pi GPIO transmitter support. )])
AS_IF([test "x$with_rtlsdr" == "xyes"],[AC_MSG_NOTICE( Compiling with the RTL-SDR RX driver: librtlsdr.so.0 loaded at run time )], [AC_MSG_NOTICE( RTL-SDR RX driver not compiled in (--without-rtlsdr or no dlopen). )])
AS_IF([test "x$with_flac" == "xyes"],[AC_MSG_NOTICE( Compiling with FLAC files: libFLAC loaded at run time )], [AC_MSG_NOTICE( FLAC files not supported (--without-flac or no dlopen). )])
AS_IF([test "x$with_imagemagick6" == "xyes" || test "x$with_imagemagick7" == "xyes"],[AC_MSG_NOTICE( Compiling with ImageMagick )],[AC_MSG_NOTICE( ImageMagick not supported. Consider adjusting the PKG_CONFIG_PATH environment variable if you installed software in a non-standard prefix. )])
AS_IF([test "x$with_fuse" == "xyes"],[AC_MSG_NOTICE( Compiling with FUSE )],[AC_MSG_NOTICE( FUSE not supported. There will be no analog modem support. Consider adjusting the PKG_CONFIG_PATH environment variable if you installed software in a non-standard prefix. )])
AS_IF([test "x$with_gnutls" == "xyes"],[AC_MSG_NOTICE( Compiling osmo-web with HTTPS by GnuTLS )],[AC_MSG_NOTICE( GnuTLS not supported: osmo-web has no HTTPS. Consider adjusting the PKG_CONFIG_PATH environment variable if you installed software in a non-standard prefix. )])

AS_IF([test "x$with_alsa" != "xyes" -a "x$with_sdr" != "xyes"],[AC_MSG_NOTICE( Without sound nor SDR support this project does not make sense. Please support sound card for analog transceivers or better SDR!" )],[])

SOAPY_CFLAGS="$soapy_0_8_0_or_higher"

AM_CONDITIONAL(HAVE_MOBILE, true)

dnl Code checks, run by the build where the tools are installed
AC_PATH_PROG([CLANG_TIDY], [clang-tidy])
AC_PATH_PROG([RUFF], [ruff], [], [$PATH:$HOME/.local/bin])
AC_PATH_PROG([CPPCHECK], [cppcheck])
AC_PATH_PROG([SHELLCHECK], [shellcheck], [], [$PATH:$HOME/.local/bin])
AM_CONDITIONAL(HAVE_SHELLCHECK, test -n "$SHELLCHECK")
AS_IF([test -n "$SHELLCHECK"],[AC_MSG_NOTICE( shell scripts checked with shellcheck )],[AC_MSG_NOTICE( shellcheck not found: shell scripts are not checked )])
AM_CONDITIONAL(HAVE_CLANG_TIDY, test -n "$CLANG_TIDY")
AM_CONDITIONAL(HAVE_CPPCHECK, test -n "$CPPCHECK")
AM_CONDITIONAL(HAVE_RUFF, test -n "$RUFF")
AS_IF([test -n "$CLANG_TIDY"],[AC_MSG_NOTICE( C code checked with clang-tidy )],[AC_MSG_NOTICE( clang-tidy not found: C code is not checked )])
AS_IF([test -n "$RUFF"],[AC_MSG_NOTICE( Python tools checked with ruff )],[AC_MSG_NOTICE( ruff not found: Python tools are not checked )])
AS_IF([test -n "$CPPCHECK"],[AC_MSG_NOTICE( C code checked with cppcheck )],[AC_MSG_NOTICE( cppcheck not found: unused functions are not found )])

AC_SUBST([ARFLAGS], [rc])
AC_SUBST([RPITX_LIBS])

AC_CONFIG_FILES([src/liblogging/Makefile
    src/liboptions/Makefile
    src/libtime/Makefile
    src/libmobile/Makefile
    src/libecho/Makefile
    src/libdisplay/Makefile
    src/libimage/Makefile
    src/libsendevolumenregler/Makefile
    src/libcompandor/Makefile
    src/libgoertzel/Makefile
    src/libjitter/Makefile
    src/libsquelch/Makefile
    src/libhagelbarger/Makefile
    src/libdtmf/Makefile
    src/libsamplerate/Makefile
    src/libscrambler/Makefile
    src/libemphasis/Makefile
    src/libfsk/Makefile
    src/libfsk_pll/Makefile
    src/libam/Makefile
    src/libfm/Makefile
    src/libmf/Makefile
    src/libfilter/Makefile
    src/libpll/Makefile
    src/libchannels/Makefile
    src/libwave/Makefile
    src/libfft/Makefile
    src/libsound/Makefile
    src/libsdr/Makefile
    src/libsample/Makefile
    src/libclipper/Makefile
    src/libserial/Makefile
    src/libv27/Makefile
    src/libmtp/Makefile
    src/libaaimage/Makefile
    src/libtones/Makefile
    src/libpagercharset/Makefile
    src/anetz/Makefile
    src/bnetz/Makefile
    src/cnetz/Makefile
    src/nmt/Makefile
    src/amps/Makefile
    src/r2000/Makefile
    src/imts/Makefile
    src/mpt1327/Makefile
    src/rtms/Makefile
    src/jolly/Makefile
    src/eurosignal/Makefile
    src/pocsag/Makefile
    src/flex/Makefile
    src/ermes/Makefile
    src/golay/Makefile
    src/mobitex/Makefile
    src/selcall/Makefile
    src/tv/Makefile
    src/radio/Makefile
    src/datenklo/Makefile
    src/zeitansage/Makefile
    src/sim/Makefile
    src/magnetic/Makefile
    src/fuvst/Makefile
    src/dcf77/Makefile
    src/mate/Makefile
    src/libcalibrate/Makefile
    src/libsubaudible/Makefile
    src/libsettings/Makefile
    src/libcontrol/Makefile
    src/libconsole/Makefile
    src/libtxctl/Makefile
    src/libmsgrec/Makefile
    src/libfmsql/Makefile
    src/libamsql/Makefile
    src/libsca/Makefile
    src/recalibrate/Makefile
    src/osmoconvert/Makefile
    src/osmoctl/Makefile
    src/osmoconsole/Makefile
    src/osmophone/Makefile
    src/osmosound/Makefile
    src/osmoweb/Makefile
    src/sdrbackend/Makefile
    src/test/Makefile
    src/Makefile
    extra/cnetz_memory_card/Makefile
    extra/mb45_unlock/Makefile
    extra/Makefile
    Makefile])
AC_OUTPUT


