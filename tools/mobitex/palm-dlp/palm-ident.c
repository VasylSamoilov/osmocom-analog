/*
 * palm-ident: read / set the Palm VII(x) Mobitex identity over HotSync (DLP RPC).
 *
 *   palm-ident -p /dev/ttyUSB0 read
 *   palm-ident -p /dev/ttyUSB0 set-man 0x0186A5 [username]
 *   palm-ident -p /dev/ttyUSB0 read-key
 *   palm-ident -p /dev/ttyUSB0 set-key HEX     (the Key2 record of palmsec.py pub, 54 bytes)
 *   palm-ident -p /dev/ttyUSB0 del-key         (back to the Palm's built-in Palm.Net key)
 *
 * Uses DLP RPC to call the Palm's own system calls (Palm OS < 5 only):
 *   HwrNVPrefGet 0xA35F (UInt32 creator, UInt16 id, void* buf, UInt16* sizeP)
 *   HwrNVPrefSet 0xA35E (UInt32 creator, UInt16 id, void* buf, UInt16 size)
 *   HwrGetROMToken 0xA340 (UInt16 cardNo, UInt32 token, UInt8** dataP, UInt16* sizeP)
 * Records:
 *   'rdio' #3 (18 B): +0 0x20, +4 0x2F, +8 MAN, +C 0x18AA0, +10 network ID (0xB433)
 *   'inet' 'IP' (4 B): 0x0A000000 | MAN        'inet' 'UN' (<=0x41 B): Palm.Net username
 *   'SECU' 'PK' (54 B): the https / activation server key, a Key2 record (palmsec.py)
 * The Palm only re-reads 'rdio' #3 when its radio stack starts: soft-reset after set-man.
 * The Security Library keeps the key it last used in the RAM database "Local Security
 * Database" and prefers it to 'SECU' 'PK': set-key and del-key delete that database
 * (it is made again, with the new key, at the next secure request).
 *
 * Build (after pilot-link is built into ../pl):
 *   gcc -o palm-ident palm-ident.c -I pl/include -L pl/lib -lpisock -Wl,-rpath,$PWD/pl/lib
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <arpa/inet.h>

#include "pi-source.h"
#include "pi-socket.h"
#include "pi-dlp.h"
#include "pi-syspkt.h"

#define FOURCC(a, b, c, d) (((unsigned long)(a) << 24) | ((b) << 16) | ((c) << 8) | (d))

static int nvpref_get(int sd, unsigned long creator, int id, unsigned char *buf, int cap)
{
	struct RPC_params p;
	unsigned long err = 0;
	unsigned short size = (unsigned short)cap;

	memset(buf, 0, cap);
	PackRPC(&p, 0xA35F, RPC_IntReply, RPC_Long(creator), RPC_Short(id),
		RPC_Ptr(buf, cap), RPC_ShortRef(size), RPC_End);
	if (dlp_RPC(sd, &p, &err) < 0) {
		fprintf(stderr, "RPC HwrNVPrefGet failed\n");
		return -1;
	}
	if (err != 0) {
		printf("  '%c%c%c%c' #%d: err 0x%04lx (not present)\n", (int)(creator >> 24) & 0xff,
		       (int)(creator >> 16) & 0xff, (int)(creator >> 8) & 0xff, (int)creator & 0xff,
		       id, err & 0xffff);
		return -1;
	}
	return size;
}

static int nvpref_set(int sd, unsigned long creator, int id, unsigned char *buf, int len)
{
	struct RPC_params p;
	unsigned long err = 0;

	PackRPC(&p, 0xA35E, RPC_IntReply, RPC_Long(creator), RPC_Short(id),
		RPC_Ptr(buf, len), RPC_Short(len), RPC_End);
	if (dlp_RPC(sd, &p, &err) < 0 || err != 0) {
		fprintf(stderr, "HwrNVPrefSet failed: err 0x%04lx\n", err & 0xffff);
		return -1;
	}
	return 0;
}

static void hexdump(const char *label, const unsigned char *b, int n)
{
	int i;
	printf("  %s:", label);
	for (i = 0; i < n; i++)
		printf(" %02x", b[i]);
	printf("\n");
}

static unsigned long be32(const unsigned char *b)
{
	return ((unsigned long)b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
}

static int do_read(int sd)
{
	unsigned char buf[96];
	int n;

	printf("Radio identity 'rdio' #3:\n");
	n = nvpref_get(sd, FOURCC('r', 'd', 'i', 'o'), 3, buf, 18);
	if (n > 0) {
		hexdump("raw", buf, n);
		if (n >= 18) {
			unsigned long man = be32(buf + 8);
			printf("  MAN = 0x%06lx (%lu) %s\n", man, man,
			       man >= 0x30 ? "-> activated MAN" :
			       (man >= 0x20 ? "-> temporary GMAN (NOT activated)" : "-> none (NOT activated)"));
			printf("  network ID = 0x%04x\n", (buf[16] << 8) | buf[17]);
		}
	}
	printf("Radio 'rdio' #2:\n");
	if ((n = nvpref_get(sd, FOURCC('r', 'd', 'i', 'o'), 2, buf, 8)) > 0)
		hexdump("raw", buf, n);
	printf("Radio calibration 'rdio' #1:\n");
	if ((n = nvpref_get(sd, FOURCC('r', 'd', 'i', 'o'), 1, buf, 96)) > 0)
		hexdump("raw", buf, n);
	printf("INet 'IP':\n");
	if ((n = nvpref_get(sd, FOURCC('i', 'n', 'e', 't'), 0x4950, buf, 4)) == 4)
		printf("  %d.%d.%d.%d (MAN from IP = 0x%06lx)\n", buf[0], buf[1], buf[2], buf[3],
		       be32(buf) & 0xffffff);
	printf("INet 'UN' (username):\n");
	if ((n = nvpref_get(sd, FOURCC('i', 'n', 'e', 't'), 0x554E, buf, 0x41)) > 0)
		printf("  '%.*s'\n", n, buf);
	return 0;
}

static int do_set_man(int sd, unsigned long man, const char *user)
{
	unsigned char rec[18];
	unsigned char cur[18];
	int n;

	if (man < 0x30 || man > 0xffffff) {
		fprintf(stderr, "MAN must be 0x30..0xFFFFFF\n");
		return -1;
	}
	/* keep the device's own fields, replace only the MAN */
	n = nvpref_get(sd, FOURCC('r', 'd', 'i', 'o'), 3, cur, 18);
	if (n == 18) {
		memcpy(rec, cur, 18);
	} else {
		/* the Palm's defaults */
		memset(rec, 0, 18);
		rec[3] = 0x20; rec[7] = 0x2f;
		rec[13] = 0x01; rec[14] = 0x8a; rec[15] = 0xa0;
		rec[16] = 0xb4; rec[17] = 0x33;
	}
	rec[8] = 0; rec[9] = (man >> 16) & 0xff; rec[10] = (man >> 8) & 0xff; rec[11] = man & 0xff;
	hexdump("writing 'rdio' #3", rec, 18);
	if (nvpref_set(sd, FOURCC('r', 'd', 'i', 'o'), 3, rec, 18) < 0)
		return -1;
	if (user) {
		unsigned char ip[4] = {0x0a, (man >> 16) & 0xff, (man >> 8) & 0xff, man & 0xff};
		if (nvpref_set(sd, FOURCC('i', 'n', 'e', 't'), 0x4950, ip, 4) < 0)
			return -1;
		if (nvpref_set(sd, FOURCC('i', 'n', 'e', 't'), 0x554E, (unsigned char *)user,
			       (int)strlen(user) + 1) < 0)
			return -1;
	}
	printf("done: soft-reset the Palm, run Activate once, then Diagnostics -> Details\n");
	return 0;
}

static int unhex(const char *h, unsigned char *out, int cap)
{
	int n = 0;

	while (h[0] && h[1] && n < cap) {
		char b[3] = {h[0], h[1], 0};
		char *end;

		out[n++] = (unsigned char)strtoul(b, &end, 16);
		if (*end)
			return -1;
		h += 2;
	}
	return *h ? -1 : n;
}

static void drop_key_cache(int sd)
{
	if (dlp_DeleteDB(sd, 0, "Local Security Database") < 0)
		printf("  \"Local Security Database\": not there (nothing cached)\n");
	else
		printf("  \"Local Security Database\" deleted\n");
}

static int do_read_key(int sd)
{
	unsigned char buf[64];
	int n;

	printf("Server key 'SECU' 'PK':\n");
	n = nvpref_get(sd, FOURCC('S', 'E', 'C', 'U'), 0x504B, buf, sizeof(buf));
	if (n <= 0) {
		printf("  none: the Palm uses its built-in Palm.Net key\n");
		return 0;
	}
	hexdump("raw", buf, n);
	if (n >= 8 && !memcmp(buf, "Key2", 4))
		printf("  Key2 record, key version %d\n", (buf[6] << 8) | buf[7]);
	return 0;
}

static int do_set_key(int sd, const char *hex)
{
	unsigned char rec[64];
	int n = unhex(hex, rec, sizeof(rec));

	if (n != 54 || memcmp(rec, "Key2", 4)) {
		fprintf(stderr, "the key must be the 54-byte Key2 record (hex) that palmsec.py pub prints\n");
		return -1;
	}
	printf("writing 'SECU' 'PK', key version %d\n", (rec[6] << 8) | rec[7]);
	if (nvpref_set(sd, FOURCC('S', 'E', 'C', 'U'), 0x504B, rec, n) < 0)
		return -1;
	drop_key_cache(sd);
	printf("done\n");
	return 0;
}

static int do_del_key(int sd)
{
	printf("deleting 'SECU' 'PK'\n");
	if (nvpref_set(sd, FOURCC('S', 'E', 'C', 'U'), 0x504B, (unsigned char *)"", 0) < 0)
		return -1;
	drop_key_cache(sd);
	printf("done: the Palm uses its built-in Palm.Net key again\n");
	return 0;
}

int main(int argc, char **argv)
{
	const char *port = "/dev/ttyUSB0";
	int sd, i = 1, rc;

	if (argc > 2 && !strcmp(argv[1], "-p")) {
		port = argv[2];
		i = 3;
	}
	if (i >= argc) {
		fprintf(stderr, "usage: %s [-p port] read | set-man MAN [username] | read-key | set-key HEX | del-key\n",
			argv[0]);
		return 1;
	}
	printf("Press HotSync on the cradle (port %s)...\n", port);
	sd = pi_socket(PI_AF_PILOT, PI_SOCK_STREAM, PI_PF_DLP);
	if (sd < 0 || pi_bind(sd, port) < 0 || pi_listen(sd, 1) < 0) {
		fprintf(stderr, "cannot open %s\n", port);
		return 1;
	}
	sd = pi_accept(sd, 0, 0);
	if (sd < 0) {
		fprintf(stderr, "no HotSync connection\n");
		return 1;
	}
	dlp_OpenConduit(sd);
	if (!strcmp(argv[i], "read"))
		rc = do_read(sd);
	else if (!strcmp(argv[i], "set-man") && i + 1 < argc)
		rc = do_set_man(sd, strtoul(argv[i + 1], 0, 0), i + 2 < argc ? argv[i + 2] : NULL);
	else if (!strcmp(argv[i], "read-key"))
		rc = do_read_key(sd);
	else if (!strcmp(argv[i], "set-key") && i + 1 < argc)
		rc = do_set_key(sd, argv[i + 1]);
	else if (!strcmp(argv[i], "del-key"))
		rc = do_del_key(sd);
	else {
		fprintf(stderr, "unknown command\n");
		rc = -1;
	}
	dlp_EndOfSync(sd, 0);
	pi_close(sd);
	return rc < 0 ? 1 : 0;
}
