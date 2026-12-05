# Build the GSM C0 generator / self-verifier and the downlink verifier against
# osmocom-analog's own FCCH detector and SCH/BCCH decoder. Run `make` from
# this directory after the main tree has been built (so the .o / .a files
# exist). The tree's .gitignore ignores generated Makefiles: this one is
# tracked by force (git add -f).

SRCDIR  = ../../src
CAL     = $(SRCDIR)/libcalibrate
CFLAGS  = -Wall -Wextra -O2 -g
# liblogging wants osmo_cc_set_log_cat (a weak stub in each program covers it
# without libosmocc); gsm_sch may want libosmocore's logging, when present
LDLIBS  = $(SRCDIR)/liblogging/liblogging.a \
	  $(shell pkg-config --libs libosmocc libosmocore 2>/dev/null) -lm

OBJS    = $(CAL)/fcch_detect.o $(CAL)/gsm_sch.o $(SRCDIR)/libfft/libfft.a

all: gsm_c0_gen gsm_dl_verify

gsm_c0_gen: gsm_c0_gen.c $(OBJS)
	$(CC) $(CFLAGS) -o $@ gsm_c0_gen.c $(OBJS) $(LDLIBS)

# decode a recording of a downlink: SCH and BCCH blocks good / bad per interval
gsm_dl_verify: gsm_dl_verify.c $(OBJS)
	$(CC) $(CFLAGS) -o $@ gsm_dl_verify.c $(OBJS) $(LDLIBS)

clean:
	rm -f gsm_c0_gen gsm_dl_verify *.cf32 *.cu8

.PHONY: all clean
