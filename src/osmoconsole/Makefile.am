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
	help.c \
	input.c \
	items.c \
	link.c \
	links.c \
	model.c \
	overview.c \
	path.c \
	program.c \
	show.c

noinst_HEADERS = \
	app.h \
	doc.h \
	input.h \
	items.h \
	link.h \
	links.h \
	model.h \
	show.h

osmo_console_SOURCES = main.c

osmo_console_LDADD = \
	libosmoconsole.a \
	$(top_builddir)/src/libconsole/libconsole.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	-lm
