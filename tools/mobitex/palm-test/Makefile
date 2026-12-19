# MbxTest: Palm OS test client (prc-tools-remix + Palm OS 3.5 SDK)
CC = m68k-palmos-gcc
CFLAGS = -O2 -Wall -palmos3.5

SOURCES = main.c ui.c wait.c remote.c memo.c ctr.c payload.c net.c info.c ip.c bits.c ctp.c web.c mail.c

all: MbxTest.prc

mbxtest: $(SOURCES) app.h mbxtest.h
	$(CC) $(CFLAGS) -o $@ $(SOURCES) -lNetSocket

bin.stamp: mbxtest.rcp mbxtest.h
	pilrc -q mbxtest.rcp
	touch $@

MbxTest.prc: mbxtest bin.stamp
	build-prc -o $@ -n MbxTest -c MbxT mbxtest *.bin

clean:
	rm -f mbxtest *.bin bin.stamp MbxTest.prc
