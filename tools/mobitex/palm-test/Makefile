# MbxTest: Palm OS test client (prc-tools-remix + Palm OS 3.5 SDK)
CC = m68k-palmos-gcc
CFLAGS = -O2 -Wall -palmos3.5

all: MbxTest.prc

mbxtest: mbxtest.c mbxtest.h
	$(CC) $(CFLAGS) -o $@ mbxtest.c -lNetSocket

bin.stamp: mbxtest.rcp mbxtest.h
	pilrc -q mbxtest.rcp
	touch $@

MbxTest.prc: mbxtest bin.stamp
	build-prc -o $@ -n MbxTest -c MbxT mbxtest *.bin

clean:
	rm -f mbxtest *.bin bin.stamp MbxTest.prc
