AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes)

bin_PROGRAMS = osmo-sound

osmo_sound_SOURCES = main.c sound.c source.c voice.c card.c

noinst_HEADERS = sound.h source.h voice.h card.h

osmo_sound_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libconsole/libconsole.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	$(ALSA_LIBS) \
	-lpthread \
	-lm
