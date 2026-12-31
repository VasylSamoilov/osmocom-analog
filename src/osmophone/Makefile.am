AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes)

bin_PROGRAMS = osmo-phone

osmo_phone_SOURCES = main.c phone.c microphone.c

noinst_HEADERS = phone.h microphone.h

osmo_phone_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm
