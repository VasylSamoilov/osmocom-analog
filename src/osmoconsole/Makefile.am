AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes)

bin_PROGRAMS = osmo-console

noinst_LIBRARIES = libosmoconsole.a

libosmoconsole_a_SOURCES = \
	answer.c \
	app.c \
	choose.c \
	dialog.c \
	dialog_draw.c \
	doc.c \
	draw.c \
	form.c \
	hear.c \
	help.c \
	input.c \
	items.c \
	link.c \
	links.c \
	model.c \
	overview.c \
	path.c \
	lists.c \
	network.c \
	pager.c \
	program.c \
	radio.c \
	radios.c \
	show.c \
	telephone.c \
	start.c \
	start_keys.c

noinst_HEADERS = \
	app.h \
	doc.h \
	hear.h \
	input.h \
	items.h \
	link.h \
	links.h \
	lists.h \
	model.h \
	radios.h \
	show.h \
	start.h

osmo_console_SOURCES = main.c

osmo_console_LDADD = \
	libosmoconsole.a \
	$(top_builddir)/src/libconsole/libconsole.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	-lm
