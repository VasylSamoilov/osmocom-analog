AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes) \
	$(SOAPY_CFLAGS) \
	-DWEB_ROOT=\"$(pkgdatadir)/www\"

bin_PROGRAMS = osmo-web osmo-sdr-list

noinst_LIBRARIES = libosmoweb.a

libosmoweb_a_SOURCES = \
	http.c \
	ws.c \
	sha1.c

noinst_HEADERS = \
	web.h \
	child.h \
	http.h \
	ws.h \
	sha1.h

osmo_web_SOURCES = \
	main.c \
	buffer.c \
	client.c \
	upstream.c \
	bridge.c \
	child.c

osmo_web_LDADD = \
	libosmoweb.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	-lm

osmo_sdr_list_SOURCES = sdr_list.c

osmo_sdr_list_LDADD = \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	-lm

if HAVE_SOAPY
AM_CPPFLAGS += -DHAVE_SOAPY
osmo_sdr_list_LDADD += $(SOAPY_LIBS)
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
	www/overview.js \
	www/values.js \
	www/start.js
