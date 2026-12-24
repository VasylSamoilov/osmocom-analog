AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes)

noinst_LIBRARIES = libmobile.a

libmobile_a_SOURCES = \
	sender.c \
	call.c \
	legs.c \
	telephone_event.c \
	console.c \
	testton.c \
	cause.c \
	main_mobile.c \
	iq_wave.c \
	audio_none.c \
	msg_fifo.c \
	afc.c \
	rx_offset.c \
	clock_drift.c \
	clock_ntp_parse.c \
	clock_ntp.c \
	clock_monitor.c \
	channels_control.c \
	calls_control.c \
	subscribers.c \
	pages.c

if HAVE_ALSA
AM_CPPFLAGS += -DHAVE_ALSA
endif

if HAVE_SDR
AM_CPPFLAGS += -DHAVE_SDR
endif

