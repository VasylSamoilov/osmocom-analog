AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes)

noinst_LIBRARIES = libwave.a

libwave_a_SOURCES = \
	wave.c \
	wave_rec.c \
	wave_sdriq.c \
	wave_sigmf.c \
	wave_space.c \
	wave_list.c

# FLAC through libFLAC loaded at run time (dlopen): built with --with-flac (default: when dlopen is there)
if HAVE_FLAC
AM_CPPFLAGS += -DHAVE_FLAC
libwave_a_SOURCES += wave_flac.c
endif
