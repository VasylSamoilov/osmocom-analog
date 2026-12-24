AM_CPPFLAGS = -Wall -Wextra -g $(all_includes) \
	$(SOAPY_CFLAGS)

# C only (rpitx_dma.cpp is C++)
AM_CFLAGS = -Wmissing-prototypes

noinst_LIBRARIES = libsdr.a

libsdr_a_SOURCES = \
	sdr_config.c \
	sdr.c \
	sdr_engine.c \
	sdr_backend.c \
	sdr_client.c \
	sdr_bands.c \
	sdr_lo.c \
	sdr_status.c \
	sdr_control.c \
	sdr_spectrum.c \
	sdr_priority.c \
	sdr_file.c \
	sdr_cal.c \
	sdr_timeline.c \
	sdr_follow.c \
	sdr_crystal.c \
	rtl_centre.c

AM_CPPFLAGS += -DHAVE_SDR

if HAVE_UHD
AM_CPPFLAGS += -DHAVE_UHD

libsdr_a_SOURCES += \
	uhd.c
endif

if HAVE_SOAPY
AM_CPPFLAGS += -DHAVE_SOAPY

libsdr_a_SOURCES += \
	soapy.c
endif

if HAVE_RTLSDR
AM_CPPFLAGS += -DHAVE_RTLSDR

libsdr_a_SOURCES += \
	rtl.c
endif

if HAVE_RPITX
AM_CPPFLAGS += -DHAVE_RPITX

libsdr_a_SOURCES += \
	rpitx.c \
	rpitx_dma.cpp
endif

