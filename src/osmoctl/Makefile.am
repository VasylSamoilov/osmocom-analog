AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes)

bin_PROGRAMS = osmo-ctl

osmo_ctl_SOURCES = main.c

osmo_ctl_LDADD = \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	-lm
