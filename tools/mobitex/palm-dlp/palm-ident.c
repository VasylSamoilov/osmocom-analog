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
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <arpa/inet.h>

#include "pi-source.h"
#include "pi-socket.h"
#include "pi-dlp.h"
#include "pi-syspkt.h"

#define FOURCC(a, b, c, d) (((unsigned long)(a) << 24) | ((b) << 16) | ((c) << 8) | (d))

#define TRAP_NVPREF_SET		0xA35E	/* HwrNVPrefSet */
#define TRAP_NVPREF_GET		0xA35F	/* HwrNVPrefGet */
#define ERR_MASK		0xffff	/* a Palm OS error code */

/* 'rdio' #3, the radio identity (18 bytes) */
#define RDIO_IDENTITY		3
#define RDIO_LEN		18
#define RDIO_MAN		8	/* 4 bytes, big endian: 0, then the 24-bit MAN */
#define RDIO_NETWORK_ID		16	/* 2 bytes */
#define RDIO_2_LEN		8	/* 'rdio' #2 */
#define RDIO_CALIBRATION	1	/* 'rdio' #1 */
#define RDIO_CALIBRATION_LEN	96
/* the Palm's own 'rdio' #3 when it has none: temporary GMANs 0x20..0x2F, 0x18AA0, network ID 0xB433 */
static const unsigned char rdio_default[RDIO_LEN] = {
	0, 0, 0, 0x20, 0, 0, 0, 0x2f, 0, 0, 0, 0, 0, 0x01, 0x8a, 0xa0, 0xb4, 0x33
};

#define INET_IP			0x4950	/* 'IP': 4 bytes, 0x0A000000 | MAN */
#define INET_IP_LEN		4
#define INET_UN			0x554E	/* 'UN': the Palm.Net user name */
#define INET_UN_LEN		0x41
#define MAN_MASK		0xffffff
#define MAN_ACTIVATED		0x30	/* MANs from here on are activated ones */
#define MAN_TEMPORARY		0x20	/* 0x20..0x2F: a temporary GMAN */

#define SECU_PK			0x504B	/* 'SECU' 'PK': the server key, a Key2 record */
#define KEY2_LEN		54
#define KEY2_TAG_LEN		4	/* "Key2" */
#define KEY2_VERSION		6	/* 2 bytes */
#define KEY2_HEADER_LEN		8
#define KEY_BUF_LEN		64

static unsigned int be16(const unsigned char *b)
{
	return ((unsigned int)b[0] << 8) | b[1];
}

static int nvpref_get(int sd, unsigned long creator, int id, unsigned char *buf, int cap)
{
	struct RPC_params p;
	unsigned long err = 0;
	unsigned short size = (unsigned short)cap;

	memset(buf, 0, cap);
	PackRPC(&p, TRAP_NVPREF_GET, RPC_IntReply, RPC_Long(creator), RPC_Short(id),
		RPC_Ptr(buf, cap), RPC_ShortRef(size), RPC_End);
	if (dlp_RPC(sd, &p, &err) < 0) {
		fprintf(stderr, "RPC HwrNVPrefGet failed\n");
		return -1;
	}
	if (err != 0) {
		printf("  '%c%c%c%c' #%d: err 0x%04lx (not present)\n", (int)(creator >> 24) & 0xff,
		       (int)(creator >> 16) & 0xff, (int)(creator >> 8) & 0xff, (int)creator & 0xff,
		       id, err & ERR_MASK);
		return -1;
	}
	return size;
}

static int nvpref_set(int sd, unsigned long creator, int id, unsigned char *buf, int len)
{
	struct RPC_params p;
	unsigned long err = 0;

	PackRPC(&p, TRAP_NVPREF_SET, RPC_IntReply, RPC_Long(creator), RPC_Short(id),
		RPC_Ptr(buf, len), RPC_Short(len), RPC_End);
	if (dlp_RPC(sd, &p, &err) < 0 || err != 0) {
		fprintf(stderr, "HwrNVPrefSet failed: err 0x%04lx\n", err & ERR_MASK);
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
	unsigned char buf[RDIO_CALIBRATION_LEN];
	int n;

	printf("Radio identity 'rdio' #3:\n");
	n = nvpref_get(sd, FOURCC('r', 'd', 'i', 'o'), RDIO_IDENTITY, buf, RDIO_LEN);
	if (n > 0) {
		hexdump("raw", buf, n);
		if (n >= RDIO_LEN) {
			unsigned long man = be32(buf + RDIO_MAN);
			printf("  MAN = 0x%06lx (%lu) %s\n", man, man,
			       man >= MAN_ACTIVATED ? "-> activated MAN" :
			       (man >= MAN_TEMPORARY ? "-> temporary GMAN (NOT activated)" : "-> none (NOT activated)"));
			printf("  network ID = 0x%04x\n", be16(buf + RDIO_NETWORK_ID));
		}
	}
	printf("Radio 'rdio' #2:\n");
	if ((n = nvpref_get(sd, FOURCC('r', 'd', 'i', 'o'), 2, buf, RDIO_2_LEN)) > 0)
		hexdump("raw", buf, n);
	printf("Radio calibration 'rdio' #1:\n");
	if ((n = nvpref_get(sd, FOURCC('r', 'd', 'i', 'o'), RDIO_CALIBRATION, buf, RDIO_CALIBRATION_LEN)) > 0)
		hexdump("raw", buf, n);
	printf("INet 'IP':\n");
	if ((n = nvpref_get(sd, FOURCC('i', 'n', 'e', 't'), INET_IP, buf, INET_IP_LEN)) == INET_IP_LEN)
		printf("  %d.%d.%d.%d (MAN from IP = 0x%06lx)\n", buf[0], buf[1], buf[2], buf[3],
		       be32(buf) & MAN_MASK);
	printf("INet 'UN' (username):\n");
	if ((n = nvpref_get(sd, FOURCC('i', 'n', 'e', 't'), INET_UN, buf, INET_UN_LEN)) > 0)
		printf("  '%.*s'\n", n, buf);
	return 0;
}

static int do_set_man(int sd, unsigned long man, const char *user)
{
	unsigned char rec[RDIO_LEN];
	unsigned char cur[RDIO_LEN];
	int n;

	if (man < MAN_ACTIVATED || man > MAN_MASK) {
		fprintf(stderr, "MAN must be 0x30..0xFFFFFF\n");
		return -1;
	}
	/* keep the device's own fields, replace only the MAN */
	n = nvpref_get(sd, FOURCC('r', 'd', 'i', 'o'), RDIO_IDENTITY, cur, RDIO_LEN);
	if (n == RDIO_LEN)
		memcpy(rec, cur, RDIO_LEN);
	else
		memcpy(rec, rdio_default, RDIO_LEN);
	rec[RDIO_MAN] = 0;
	rec[RDIO_MAN + 1] = (man >> 16) & 0xff;
	rec[RDIO_MAN + 2] = (man >> 8) & 0xff;
	rec[RDIO_MAN + 3] = man & 0xff;
	hexdump("writing 'rdio' #3", rec, RDIO_LEN);
	if (nvpref_set(sd, FOURCC('r', 'd', 'i', 'o'), RDIO_IDENTITY, rec, RDIO_LEN) < 0)
		return -1;
	/* 'inet' 'IP' is the proxy address, not the unit's: left alone */
	if (user && nvpref_set(sd, FOURCC('i', 'n', 'e', 't'), INET_UN, (unsigned char *)user,
			       (int)strlen(user) + 1) < 0)
		return -1;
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
	unsigned char buf[KEY_BUF_LEN];
	int n;

	printf("Server key 'SECU' 'PK':\n");
	n = nvpref_get(sd, FOURCC('S', 'E', 'C', 'U'), SECU_PK, buf, sizeof(buf));
	if (n <= 0) {
		printf("  none: the Palm uses its built-in Palm.Net key\n");
		return 0;
	}
	hexdump("raw", buf, n);
	if (n >= KEY2_HEADER_LEN && !memcmp(buf, "Key2", KEY2_TAG_LEN))
		printf("  Key2 record, key version %d\n", be16(buf + KEY2_VERSION));
	return 0;
}

static int do_set_key(int sd, const char *hex)
{
	unsigned char rec[KEY_BUF_LEN];
	int n = unhex(hex, rec, sizeof(rec));

	if (n != KEY2_LEN || memcmp(rec, "Key2", KEY2_TAG_LEN)) {
		fprintf(stderr, "the key must be the 54-byte Key2 record (hex) that palmsec.py pub prints\n");
		return -1;
	}
	printf("writing 'SECU' 'PK', key version %d\n", be16(rec + KEY2_VERSION));
	if (nvpref_set(sd, FOURCC('S', 'E', 'C', 'U'), SECU_PK, rec, n) < 0)
		return -1;
	drop_key_cache(sd);
	printf("done\n");
	return 0;
}

static int do_del_key(int sd)
{
	printf("deleting 'SECU' 'PK'\n");
	if (nvpref_set(sd, FOURCC('S', 'E', 'C', 'U'), SECU_PK, (unsigned char *)"", 0) < 0)
		return -1;
	drop_key_cache(sd);
	printf("done: the Palm uses its built-in Palm.Net key again\n");
	return 0;
}

int main(int argc, char **argv)
{
	const char *port = "/dev/ttyUSB0";
	int sd, i = 1, rc;
	sigset_t stops;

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
	/* Ctrl-C and kill wait until the session has ended: the Palm keeps its alarm notifications off until then */
	sigemptyset(&stops);
	sigaddset(&stops, SIGINT);
	sigaddset(&stops, SIGTERM);
	sigaddset(&stops, SIGHUP);
	sigprocmask(SIG_BLOCK, &stops, NULL);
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
	if (dlp_EndOfSync(sd, rc < 0 ? dlpEndCodeOther : dlpEndCodeNormal) < 0) {
		fprintf(stderr, "the Palm did not confirm the end of the HotSync: "
			"if it still shows HotSync, cancel it there\n");
		rc = -1;
	}
	pi_close(sd);
	return rc < 0 ? 1 : 0;
}
