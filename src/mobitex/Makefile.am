AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes)

bin_PROGRAMS = \
	mobitex

mobitex_SOURCES = \
	mobitex.c \
	frame.c \
	dsp.c \
	image.c \
	main.c \
	gateway.c \
	link.c \
	psub.c \
	explain.c
mobitex_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
mobitex_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)

endif

if HAVE_SDR
mobitex_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

if HAVE_ALSA
AM_CPPFLAGS += -DHAVE_ALSA
endif

# Every build checks the code with four tools:
#   clang-tidy  each C file of the base (rules in .clang-tidy)
#   cppcheck    the C files together; it finds functions nobody calls (the framework's
#               callbacks are listed in cppcheck-suppressions.xml)
#   ruff        the Python tools (rules in tools/mobitex/ruff.toml)
#   shellcheck  the shell scripts of the tools
# A finding of ruff or shellcheck fails the build; make RUFF_FLAGS=--exit-zero SHELLCHECK_IGNORE=-
# makes them warnings. Those of the C checks are warnings, because clang-tidy counts the nesting inside
# the log macros as the function's own. To make them fail the build too, run:
#   make CLANG_TIDY_FLAGS=--warnings-as-errors='*' CPPCHECK_FLAGS=--error-exitcode=1
mobitex_headers = mobitex.h frame.h dsp.h gateway.h explain.h psub.h
mobitex_tools = $(top_srcdir)/tools/mobitex
CLANG_TIDY_FLAGS =
CPPCHECK_FLAGS =
RUFF_FLAGS =
SHELLCHECK_FLAGS =
mobitex_shell = $(mobitex_tools)/emu/emu.sh $(mobitex_tools)/sdr/base-run.sh \
	$(mobitex_tools)/sdr/uplink-monitor.sh $(mobitex_tools)/bramble/hooks/phone \
	$(mobitex_tools)/test/lib.sh $(mobitex_tools)/test/check.sh $(mobitex_tools)/test/scenarios.sh \
	$(mobitex_tools)/test/act.sh $(mobitex_tools)/test/regress.sh $(mobitex_tools)/test/mbx-ocr.sh \
	$(mobitex_tools)/test/mbx.sh $(mobitex_tools)/test/mbx-sum.sh $(mobitex_tools)/test/synth.sh
# Python scripts without a .py name, which ruff would not find in the directory by itself
mobitex_python_scripts = $(mobitex_tools)/bramble/hooks/pager

all-local: lint-c.stamp lint-cppcheck.stamp lint-python lint-shell.stamp

if HAVE_SHELLCHECK
SHELLCHECK_IGNORE =
lint-shell.stamp: $(mobitex_shell)
	$(SHELLCHECK_IGNORE)$(SHELLCHECK) $(SHELLCHECK_FLAGS) $(mobitex_shell)
	touch $@
else
lint-shell.stamp:
	touch $@
endif

if HAVE_CPPCHECK
# cppcheck also runs again only when the code or its suppressions have changed.
lint-cppcheck.stamp: $(mobitex_SOURCES) $(mobitex_headers) cppcheck-suppressions.xml
	$(CPPCHECK) --quiet --std=c11 --enable=warning,style,performance,portability,unusedFunction \
		--suppress-xml=$(srcdir)/cppcheck-suppressions.xml $(CPPCHECK_FLAGS) -I$(srcdir) \
		$(addprefix $(srcdir)/,$(mobitex_SOURCES))
	touch $@
else
lint-cppcheck.stamp:
	touch $@
endif

if HAVE_CLANG_TIDY
# clang-tidy runs again only when the code or its rules have changed, because it is slow.
lint-c.stamp: $(mobitex_SOURCES) $(mobitex_headers) .clang-tidy
	$(CLANG_TIDY) --quiet $(CLANG_TIDY_FLAGS) --header-filter='.*/src/mobitex/[^/]*\.h' \
		$(addprefix $(srcdir)/,$(mobitex_SOURCES)) -- \
		$(DEFS) $(DEFAULT_INCLUDES) $(INCLUDES) $(AM_CPPFLAGS) $(CPPFLAGS)
	touch $@
else
lint-c.stamp:
	touch $@
endif

if HAVE_RUFF
lint-python:
	$(RUFF) check --no-cache --output-format=concise $(RUFF_FLAGS) \
		--config $(mobitex_tools)/ruff.toml $(mobitex_tools) $(mobitex_python_scripts)
else
lint-python:
endif

CLEANFILES = lint-c.stamp lint-cppcheck.stamp lint-shell.stamp
.PHONY: lint-python
