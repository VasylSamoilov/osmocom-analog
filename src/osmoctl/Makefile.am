AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes)

bin_PROGRAMS = osmo-ctl

osmo_ctl_SOURCES = main.c samples.c

noinst_HEADERS = samples.h

osmo_ctl_LDADD = \
	$(top_builddir)/src/libconsole/libconsole.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	-lm
