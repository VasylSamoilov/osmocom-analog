AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes) \
	$(SOAPY_CFLAGS) \
	$(UHD_CFLAGS) \
	$(GNUTLS_CFLAGS) \
	-DWEB_ROOT=\"$(pkgdatadir)/www\"

bin_PROGRAMS = osmo-web osmo-sdr-list

noinst_LIBRARIES = libosmoweb.a

libosmoweb_a_SOURCES = \
	http.c \
	ws.c \
	tls.c \
	sha1.c \
	sdr_form.c

noinst_HEADERS = \
	web.h \
	http.h \
	ws.h \
	tls.h \
	sha1.h \
	sdr_form.h \
	store.h

osmo_web_SOURCES = \
	main.c \
	client.c \
	upstream.c \
	bridge.c \
	store.c

osmo_web_LDADD = \
	libosmoweb.a \
	$(top_builddir)/src/libconsole/libconsole.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	-lm

osmo_sdr_list_SOURCES = sdr_list.c

osmo_sdr_list_LDADD = \
	libosmoweb.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	-lm

if HAVE_GNUTLS
AM_CPPFLAGS += -DHAVE_GNUTLS
osmo_web_LDADD += $(GNUTLS_LIBS)
endif

if HAVE_SOAPY
AM_CPPFLAGS += -DHAVE_SOAPY
osmo_sdr_list_LDADD += $(SOAPY_LIBS)
endif

if HAVE_UHD
AM_CPPFLAGS += -DHAVE_UHD
osmo_sdr_list_LDADD += $(UHD_LIBS)
endif

if HAVE_RTLSDR
AM_CPPFLAGS += -DHAVE_RTLSDR
endif

wwwdir = $(pkgdatadir)/www

dist_www_DATA = \
	www/index.html \
	www/style.css \
	www/app.js \
	www/forms.js \
	www/radios.js \
	www/check.js \
	www/use.js \
	www/radio.js \
	www/pager.js \
	www/phones.js \
	www/operator.js \
	www/sound.js \
	www/microphone.js \
	www/overview.js \
	www/values.js \
	www/home.js \
	www/start.js
