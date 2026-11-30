AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes)

# The program's clock: the wall clock, or the sample clock (time = the samples
# processed, from the file's start time) when every sample comes from or goes
# to a file. Every program and decoder takes its time here.
noinst_LIBRARIES = libtime.a

libtime_a_SOURCES = \
	get_time.c
