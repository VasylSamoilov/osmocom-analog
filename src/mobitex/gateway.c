/* Mobitex base: gateway between the Palm's CUDP MPAKs and a local server
 *
 * A Palm VIIx sends its UDP/IP packets as HPDATA MPAKs in a compressed form
 * (CUDP). The MPAK addressee is the low 24 bits of the destination IP (10.x.y.z),
 * for INet requests the Palm.Net proxy 10.1.134.165 = MAN 0x0186A5 (Palm OS SDK INetMgr.h).
 * HPDATA payload (after the 8-byte MPAK header):
 *   0-2   time (0)
 *   3     flags (the HPID octet): bit 0 set = not CUDP;
 *         0x80 = IPv4, header length 5, no fragment, UDP, both IPs in 10/8:
 *              then only the UDP port of the Palm (uplink: source, downlink:
 *              destination; the other port 0 on the Palm's side);
 *         else 0x40 version/TOS/TTL (3 bytes), 0x20 id + fragment (2 + 2),
 *              0x10 protocol (1), 0x08 source IP (4), 0x04 destination IP (4);
 *              for UDP (or no 0x10) source and destination port (2 + 2)
 *   then  the UDP payload
 *
 * For a destination outside 10/8 the Palm uses the other form (raw IP): HPDATA to the
 * IP gateway MAN (default 0x018AA0, from the Palm's identity record), payload time 0,
 * HPID 5, 08 00, then the IPv4 datagram; downlink HPDATA from that MAN has its first
 * 14 bytes (MPAK 8 + these 6) stripped and the datagram goes to the IP stack as is.
 * Its UDP goes to the same server, and the answers come back in the form the Palm used
 * last (IP: a real IPv4/UDP datagram). Seen on the emulated Palm VIIx with its proxy
 * address set to 192.168.1.1: iMessenger's mail check went this way, answered.
 *
 * The base answers for the gateway MAN: an uplink HPDATA MPAK addressed to it
 * goes to the server as one UDP datagram, and each datagram from the server
 * comes back as an HPDATA MPAK in the 0x80 form. Datagrams to and from the server:
 *   uplink:   MAN (4, big endian) | Palm port (2) | server port (2, 0 if not sent) | payload
 *   downlink: MAN (4, big endian) | Palm port (2) | server port (2) | payload
 *             server port 0: the 0x80 form (the Palm sees source port 0); else flags 0
 *             with both ports (source = server port), as the Palm reads it
 *   returned: byte 0 = 0x80 | 0x08 (POSACK: delivered) | traffic state (bits 2-0, MASC/MPAK:
 *             3 NO_TRANSFER, 5 CONGEST, 2 IN_MAIL ...), then MAN (3, big endian) | Palm port
 *             (2) | server port (2, 0 for the 0x80 form) | payload of the downlink datagram it
 *             was. Sent when the network returns one of ours (not delivered, put in the
 *             mailbox, or delivered with POSACK_F). Bit 7 tells it from a request (whose MAN
 *             byte 0 is 0). When one was not delivered, the datagrams still waiting in the
 *             gateway for that mobile are dropped.
 *   Datagrams the base cannot pass to a mobile yet (its queue is full) wait in the
 *   gateway, in order, until there is room.
 *
 * The activation MAN (default 0x000015) is passed on as plain HPDATA, not as UDP: a
 * Palm VII/VIIx that has no MAN of its own yet takes a temporary one (0x000020 ..
 * 0x00002F) and sends its activation request there as HPDATA with HPID 0x7F; the
 * answer comes from that MAN. Datagrams for it:
 *   uplink:   0x40 | sender MAN (3) | addressee MAN (3) | HPDATA payload from its time octets
 *   downlink: 0x40 | addressee MAN (3) | sender MAN (3, the activation MAN) | HPDATA payload
 *             from its time octets
 *   returned: 0xC0 | 0x08 (POSACK) | traffic state (bits 2-0), then as the downlink datagram
 *   refused:  0x41 | sender MAN (3) | addressee MAN (3, the activation MAN) | traffic state (1) |
 *             HPDATA payload: the server has the base return the mobile's request to it, as the
 *             network does with an MPAK it cannot deliver (the traffic state says why)
 *
 * The terminal gateway (--gateway-term) is a second socket, to a server for terminals that
 * are no Palm (a BlackBerry's gateway, "Bramble"). Every PSUBCOM MPAK addressed to one of its
 * MANs (default 0x0186BF, the BlackBerry mail gateway, and 0x018C0A, where a BlackBerry sends
 * its registration) goes to that server whole, with its class/type octet, and the server
 * sends MPAKs from those MANs:
 *   uplink:   0x50 | sender MAN (3) | addressee MAN (3) | class/type (1) | payload from the
 *             time octets
 *   downlink: 0x50 | addressee MAN (3) | sender MAN (3, one of the terminal gateway MANs) |
 *             class/type (1) | payload from the time octets
 *   returned: 0xD0 | 0x08 (POSACK) | traffic state (bits 2-0), then as the downlink datagram
 *   refused:  0x51 | sender MAN (3) | addressee MAN (3, a terminal gateway MAN) | traffic
 *             state (1) | class/type (1) | payload: returned to the mobile that sent it
 *   hello:    0x5F (1 byte), sent once at start-up
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <netdb.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <osmocom/core/select.h>
#include "../liblogging/logging.h"
#include "gateway.h"

static struct {
	int			open;
	struct osmo_fd		ofd;
	struct sockaddr_storage	server;
	socklen_t		server_len;
	uint32_t		man;
	uint32_t		ip_man;
	uint32_t		act_man;
	/* per mobile: the form it used last and, for raw IP, its addresses */
	struct gw_peer {
		uint32_t	man;
		int		raw_ip;
		uint32_t	palm_ip, server_ip;
		uint16_t	palm_port, server_port;
	}			peer[32];
	int			peer_next;
	/* Datagrams from the server waiting for room in the base's queue for
	 * their mobile (BASE STATION INDIVIDUAL MOBILE QUEUE): the gateway is
	 * their sender and holds them back instead of having them returned
	 * with CONGEST. In arrival order. */
	struct gw_item {
		struct gw_item	*next;
		uint32_t	sender;		/* gw.man (CUDP), gw.ip_man (raw IP), gw.act_man or term.man */
		uint32_t	man;
		uint8_t		ct;		/* MPAK class/type octet */
		int		len;
		uint8_t		payload[];
	}			*backlog;
} gw;

#define GW_BACKLOG_MAX	1024	/* datagrams per mobile */
#define CT_HPDATA	0x04	/* PSUBCOM HPDATA */
#define TERM_MANS	8	/* MANs the terminal gateway answers for */

static struct {
	int			open;
	struct osmo_fd		ofd;
	struct sockaddr_storage	server;
	socklen_t		server_len;
	uint32_t		man[TERM_MANS];
	int			mans;
} term;

static void term_to_server(const uint8_t *data, int len);

/* Pass what fits into the base's queues, oldest first. */
void mobitex_gw_drain(void)
{
	struct gw_item **ip = &gw.backlog, *it;

	while ((it = *ip)) {
		if (!mobitex_hpdata_room(it->man)) {
			ip = &it->next;
			continue;
		}
		*ip = it->next;
		mobitex_mpak_send(it->sender, it->man, it->ct, it->payload, it->len);
		free(it);
	}
}

static void gw_to_server_raw(const uint8_t *data, int len);

/* An MPAK of ours to a mobile came back from the network (MASC/MPAK: negative
 * acknowledgement; or a copy put in the mailbox, or a positive one): tell the
 * server with a return datagram (layout at the top), and when it was not
 * delivered drop what still waits for that mobile (the rest of a response
 * without one of its datagrams is no use). mpak: MPAK header + HPDATA
 * payload as we sent it; ts: the traffic state. */
void mobitex_gw_returned(const uint8_t *mpak, int len, int ts, int posack)
{
	uint32_t sender, man;
	const uint8_t *pl = mpak + 8, *data;
	uint8_t out[2048];
	int pport, sport, dlen;
	struct gw_item **ip = &gw.backlog, *it;
	int n = 0;

	if (len < 8 + 4)
		return;
	sender = (uint32_t)mpak[0] << 16 | mpak[1] << 8 | mpak[2];
	man = (uint32_t)mpak[3] << 16 | mpak[4] << 8 | mpak[5];
	if (mobitex_gw_is_term_man(sender)) {
		dlen = len - 8;
		if (dlen > (int)sizeof(out) - 8)
			dlen = sizeof(out) - 8;
		out[0] = 0xD0 | (posack ? 0x08 : 0) | (ts & 7);
		out[1] = man >> 16;
		out[2] = man >> 8;
		out[3] = man;
		out[4] = sender >> 16;
		out[5] = sender >> 8;
		out[6] = sender;
		out[7] = mpak[7];
		memcpy(out + 8, pl, dlen);
		term_to_server(out, 8 + dlen);
		LOGP(DDSP, LOGL_INFO, "Terminal gateway: returned MPAK for MAN=%06X (traffic state %d%s) to the server.\n",
		     man, ts, posack ? ", positive acknowledgement" : "");
		return;
	}
	if (!gw.open)
		return;
	if (sender == gw.act_man) {
		dlen = len - 8;
		if (dlen > (int)sizeof(out) - 7)
			dlen = sizeof(out) - 7;
		out[0] = 0xC0 | (posack ? 0x08 : 0) | (ts & 7);
		out[1] = man >> 16;
		out[2] = man >> 8;
		out[3] = man;
		out[4] = sender >> 16;
		out[5] = sender >> 8;
		out[6] = sender;
		memcpy(out + 7, pl, dlen);
		gw_to_server_raw(out, 7 + dlen);
		LOGP(DDSP, LOGL_INFO, "Gateway: returned HPDATA for MAN=%06X from MAN=%06X (traffic state %d%s) to the server.\n",
		     man, sender, ts, posack ? ", positive acknowledgement" : "");
		return;
	}
	if (len < 8 + 6)
		return;
	if (sender == gw.ip_man && pl[3] == 5 && len >= 8 + 6 + 28) {
		const uint8_t *ipd = pl + 6;	/* raw IP: our IPv4/UDP datagram */

		sport = ipd[20] << 8 | ipd[21];
		pport = ipd[22] << 8 | ipd[23];
		data = ipd + 28;
		dlen = len - 8 - 6 - 28;
	} else if (pl[3] == 0x80) {
		pport = pl[4] << 8 | pl[5];
		sport = 0;
		data = pl + 6;
		dlen = len - 8 - 6;
	} else if (len >= 8 + 8) {
		sport = pl[4] << 8 | pl[5];
		pport = pl[6] << 8 | pl[7];
		data = pl + 8;
		dlen = len - 8 - 8;
	} else
		return;
	if (dlen > (int)sizeof(out) - 8)
		dlen = sizeof(out) - 8;
	out[0] = 0x80 | (posack ? 0x08 : 0) | (ts & 7);
	out[1] = man >> 16;
	out[2] = man >> 8;
	out[3] = man;
	out[4] = pport >> 8;
	out[5] = pport;
	out[6] = sport >> 8;
	out[7] = sport;
	memcpy(out + 8, data, dlen);
	gw_to_server_raw(out, 8 + dlen);
	LOGP(DDSP, LOGL_INFO, "Gateway: returned datagram for MAN=%06X port %d (traffic state %d%s) to the server.\n",
	     man, pport, ts, posack ? ", positive acknowledgement" : "");
	if (posack || ts == 2 /* IN_MAIL: stored, not lost */)
		return;

	while ((it = *ip)) {
		if (it->man != man) {
			ip = &it->next;
			continue;
		}
		*ip = it->next;
		free(it);
		n++;
	}
	if (n)
		LOGP(DDSP, LOGL_NOTICE, "Gateway: %d datagrams for MAN=%06X dropped, an earlier one was not delivered.\n", n, man);
}

static void gw_backlog_put(uint32_t sender, uint32_t man, uint8_t ct, const uint8_t *payload, int len)
{
	struct gw_item **ip = &gw.backlog, *it;
	int n = 0;

	for (; *ip; ip = &(*ip)->next)
		n += (*ip)->man == man;
	if (n >= GW_BACKLOG_MAX) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: %d datagrams for MAN=%06X waiting, one more dropped.\n", n, man);
		return;
	}
	it = malloc(sizeof(*it) + len);
	if (!it)
		return;
	it->next = NULL;
	it->sender = sender;
	it->man = man;
	it->ct = ct;
	it->len = len;
	memcpy(it->payload, payload, len);
	*ip = it;
}

static struct gw_peer *gw_peer(uint32_t man, int create)
{
	int i;

	for (i = 0; i < 32; i++)
		if (gw.peer[i].man == man)
			return &gw.peer[i];
	if (!create)
		return NULL;
	i = gw.peer_next;
	gw.peer_next = (gw.peer_next + 1) % 32;
	memset(&gw.peer[i], 0, sizeof(gw.peer[i]));
	gw.peer[i].man = man;
	return &gw.peer[i];
}

static uint16_t ip_checksum(const uint8_t *p, int len)
{
	uint32_t sum = 0;
	int i;

	for (i = 0; i + 1 < len; i += 2)
		sum += p[i] << 8 | p[i + 1];
	if (len & 1)
		sum += p[len - 1] << 8;
	while (sum >> 16)
		sum = (sum & 0xFFFF) + (sum >> 16);
	return ~sum & 0xFFFF;
}

/* a server datagram as a raw IPv4/UDP HPDATA from the IP gateway MAN */
static void gw_send_raw_ip(struct gw_peer *pe, uint32_t man, int sport, const uint8_t *data, int len)
{
	uint8_t payload[2048], *ip;
	int tot = 20 + 8 + len;

	if (6 + tot > (int)sizeof(payload))
		return;
	payload[0] = payload[1] = payload[2] = 0;	/* time */
	payload[3] = 5;					/* HPID 5: TCP/IP packet driver */
	payload[4] = 0x08;				/* IPv4 */
	payload[5] = 0x00;
	ip = payload + 6;
	memset(ip, 0, 28);
	ip[0] = 0x45;
	ip[2] = tot >> 8;
	ip[3] = tot;
	ip[8] = 0xFA;					/* TTL, as the Palm's own */
	ip[9] = 0x11;
	ip[12] = pe->server_ip >> 24; ip[13] = pe->server_ip >> 16; ip[14] = pe->server_ip >> 8; ip[15] = pe->server_ip;
	ip[16] = pe->palm_ip >> 24; ip[17] = pe->palm_ip >> 16; ip[18] = pe->palm_ip >> 8; ip[19] = pe->palm_ip;
	{
		uint16_t c = ip_checksum(ip, 20);
		ip[10] = c >> 8;
		ip[11] = c;
	}
	if (!sport)
		sport = pe->server_port;
	ip[20] = sport >> 8;
	ip[21] = sport;
	ip[22] = pe->palm_port >> 8;
	ip[23] = pe->palm_port;
	ip[24] = (8 + len) >> 8;
	ip[25] = 8 + len;				/* UDP checksum 0: none */
	memcpy(ip + 28, data, len);
	gw_backlog_put(gw.ip_man, man, CT_HPDATA, payload, 6 + tot);
	mobitex_gw_drain();
}

static int resolve(const char *addr, struct sockaddr_storage *ss, socklen_t *len, int passive)
{
	char host[256];
	const char *colon = strrchr(addr, ':');
	struct addrinfo hints, *res;
	int rc;

	if (!colon || colon == addr || (size_t)(colon - addr) >= sizeof(host))
		return -EINVAL;
	memcpy(host, addr, colon - addr);
	host[colon - addr] = '\0';
	memset(&hints, 0, sizeof(hints));
	hints.ai_family = AF_UNSPEC;
	hints.ai_socktype = SOCK_DGRAM;
	if (passive)
		hints.ai_flags = AI_PASSIVE;
	rc = getaddrinfo(host, colon + 1, &hints, &res);
	if (rc)
		return -EINVAL;
	memcpy(ss, res->ai_addr, res->ai_addrlen);
	*len = res->ai_addrlen;
	freeaddrinfo(res);
	return 0;
}

/* a datagram from the server: back to the Palm as CUDP */
static int gw_read(struct osmo_fd *ofd, unsigned int what)
{
	uint8_t buf[2048], payload[2048];
	uint32_t man;
	int sport, h;
	ssize_t n;

	(void)what;
	n = recv(ofd->fd, buf, sizeof(buf), 0);
	if (n < 8) {
		if (n >= 0)
			LOGP(DDSP, LOGL_NOTICE, "Gateway: datagram of %d bytes from the server, too short.\n", (int)n);
		return 0;
	}
	if (buf[0] == 0x41 && n >= 8 + 4) {
		uint32_t to = (uint32_t)buf[4] << 16 | buf[5] << 8 | buf[6];

		man = (uint32_t)buf[1] << 16 | buf[2] << 8 | buf[3];
		if (to != gw.act_man) {
			LOGP(DDSP, LOGL_NOTICE, "Gateway: return of an MPAK to MAN=%06X refused, only the activation MAN's are returned.\n", to);
			return 0;
		}
		mobitex_hpdata_return(man, to, buf[7], buf + 8, (int)n - 8);
		return 0;
	}
	if (buf[0] == 0x40) {
		uint32_t from = (uint32_t)buf[4] << 16 | buf[5] << 8 | buf[6];

		man = (uint32_t)buf[1] << 16 | buf[2] << 8 | buf[3];
		if (from != gw.act_man || n < 7 + 4) {
			LOGP(DDSP, LOGL_NOTICE, "Gateway: HPDATA datagram from MAN=%06X (%d bytes), only the activation MAN %06X is passed.\n",
			     from, (int)n, gw.act_man);
			return 0;
		}
		LOGP(DDSP, LOGL_INFO, "Gateway: HPDATA of %d bytes for MAN=%06X from MAN=%06X (HPID %d).\n", (int)n - 7, man, from, buf[10]);
		gw_backlog_put(from, man, CT_HPDATA, buf + 7, (int)n - 7);
		mobitex_gw_drain();
		return 0;
	}
	man = ((uint32_t)buf[0] << 24 | buf[1] << 16 | buf[2] << 8 | buf[3]) & 0xFFFFFF;
	sport = buf[6] << 8 | buf[7];
	{
		struct gw_peer *pe = gw_peer(man, 0);

		if (pe && pe->raw_ip) {
			LOGP(DDSP, LOGL_INFO, "Gateway: %d bytes for MAN=%06X as raw IP (from port %d).\n", (int)n - 8, man, sport);
			gw_send_raw_ip(pe, man, sport, buf + 8, (int)(n - 8));
			return 0;
		}
	}
	memset(payload, 0, 3);		/* time */
	if (!sport) {
		payload[3] = 0x80;	/* only the Palm's (destination) port */
		payload[4] = buf[4];
		payload[5] = buf[5];
		h = 6;
	} else {
		payload[3] = 0x00;	/* UDP, 10/8: source port, destination port */
		payload[4] = buf[6];
		payload[5] = buf[7];
		payload[6] = buf[4];
		payload[7] = buf[5];
		h = 8;
	}
	memcpy(payload + h, buf + 8, n - 8);
	LOGP(DDSP, LOGL_INFO, "Gateway: %d bytes for MAN=%06X port %d (from port %d).\n", (int)n - 8, man,
	     buf[4] << 8 | buf[5], sport);
	gw_backlog_put(gw.man, man, CT_HPDATA, payload, h + (int)(n - 8));
	mobitex_gw_drain();
	return 0;
}

int mobitex_gw_init(const char *server, const char *bind_addr, uint32_t man, uint32_t ip_man, uint32_t act_man)
{
	struct sockaddr_storage local;
	socklen_t local_len;
	int fd;

	if (resolve(server, &gw.server, &gw.server_len, 0) < 0) {
		LOGP(DDSP, LOGL_ERROR, "Gateway: server '%s' is not host:port.\n", server);
		return -EINVAL;
	}
	fd = socket(gw.server.ss_family, SOCK_DGRAM, 0);
	if (fd < 0)
		return -errno;
	if (bind_addr) {
		if (resolve(bind_addr, &local, &local_len, 1) < 0 || bind(fd, (struct sockaddr *)&local, local_len) < 0) {
			LOGP(DDSP, LOGL_ERROR, "Gateway: cannot bind to '%s'.\n", bind_addr);
			close(fd);
			return -EINVAL;
		}
	}
	osmo_fd_setup(&gw.ofd, fd, OSMO_FD_READ, gw_read, NULL, 0);
	if (osmo_fd_register(&gw.ofd) < 0) {
		close(fd);
		return -EIO;
	}
	gw.man = man & 0xFFFFFF;
	gw.ip_man = ip_man & 0xFFFFFF;
	gw.act_man = act_man & 0xFFFFFF;
	gw.open = 1;
	LOGP(DDSP, LOGL_NOTICE, "Gateway: MAN %06X (CUDP), %06X (raw IP) and %06X (activation) <-> server %s.\n",
	     gw.man, gw.ip_man, gw.act_man, server);
	return 0;
}

void mobitex_gw_exit(void)
{
	if (!gw.open)
		return;
	osmo_fd_unregister(&gw.ofd);
	close(gw.ofd.fd);
	gw.open = 0;
	while (gw.backlog) {
		struct gw_item *it = gw.backlog;

		gw.backlog = it->next;
		free(it);
	}
}

uint32_t mobitex_gw_man(void)
{
	return gw.open ? gw.man : 0xFFFFFFFF;
}

static struct { int open; struct osmo_fd ofd; uint32_t ip_man; int logged_fields; } tun;

uint32_t mobitex_gw_ip_man(void)
{
	return gw.open ? gw.ip_man : tun.open ? tun.ip_man : 0xFFFFFFFF;
}

uint32_t mobitex_gw_act_man(void)
{
	return gw.open && gw.act_man ? gw.act_man : 0xFFFFFFFF;
}

/* Is this MAN one the gateway sends from? */
int mobitex_gw_is_sender(uint32_t man)
{
	return (gw.open && (man == gw.man || man == gw.ip_man || (gw.act_man && man == gw.act_man)))
	    || mobitex_gw_is_term_man(man);
}

/* ---- terminal gateway (--gateway-term; layouts at the top) ---- */

/* Is this one of the terminal gateway's MANs? */
int mobitex_gw_is_term_man(uint32_t man)
{
	int i;

	for (i = 0; term.open && i < term.mans; i++)
		if (term.man[i] == man)
			return 1;
	return 0;
}

static void term_to_server(const uint8_t *out, int len)
{
	if (sendto(term.ofd.fd, out, len, 0, (struct sockaddr *)&term.server, term.server_len) < 0)
		LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: send to the server failed (%s).\n", strerror(errno));
}

/* An MPAK addressed to the terminal gateway MAN (class/type octet, payload from the
 * time octets): to its server. Returns 1 when it went there. */
int mobitex_gw_term_uplink(uint32_t sender_man, uint32_t dest_man, uint8_t ct, const uint8_t *pl, int plen)
{
	uint8_t out[2048];

	if (!term.open || plen < 3 || 8 + plen > (int)sizeof(out))
		return 0;
	out[0] = 0x50;
	out[1] = sender_man >> 16;
	out[2] = sender_man >> 8;
	out[3] = sender_man;
	out[4] = dest_man >> 16;
	out[5] = dest_man >> 8;
	out[6] = dest_man;
	out[7] = ct;
	memcpy(out + 8, pl, plen);
	LOGP(DDSP, LOGL_INFO, "Terminal gateway: MPAK (class/type 0x%02X) of %d bytes from MAN=%06X to the server.\n",
	     ct, plen, sender_man);
	term_to_server(out, 8 + plen);
	return 1;
}

static int term_read(struct osmo_fd *ofd, unsigned int what)
{
	uint8_t buf[2048];
	uint32_t man, other;
	ssize_t n;

	(void)what;
	n = recv(ofd->fd, buf, sizeof(buf), 0);
	if (n < 8 + 3) {
		if (n >= 0)
			LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: datagram of %d bytes from the server, too short.\n", (int)n);
		return 0;
	}
	man = (uint32_t)buf[1] << 16 | buf[2] << 8 | buf[3];
	other = (uint32_t)buf[4] << 16 | buf[5] << 8 | buf[6];
	if (!mobitex_gw_is_term_man(other)) {
		LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: datagram from MAN %06X, which is none of the terminal gateway's.\n",
		     other);
		return 0;
	}
	if (buf[0] == 0x51 && n >= 9 + 3) {
		mobitex_mpak_return(man, other, buf[8], buf[7], buf + 9, (int)n - 9);
		return 0;
	}
	if (buf[0] != 0x50) {
		LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: unknown datagram 0x%02X from the server.\n", buf[0]);
		return 0;
	}
	LOGP(DDSP, LOGL_INFO, "Terminal gateway: MPAK (class/type 0x%02X) of %d bytes for MAN=%06X.\n", buf[7], (int)n - 8, man);
	gw_backlog_put(other, man, buf[7], buf + 8, (int)n - 8);
	mobitex_gw_drain();
	return 0;
}

int mobitex_gw_term_init(const char *server, const uint32_t *mans, int n)
{
	int fd;

	if (resolve(server, &term.server, &term.server_len, 0) < 0) {
		LOGP(DDSP, LOGL_ERROR, "Terminal gateway: server '%s' is not host:port.\n", server);
		return -EINVAL;
	}
	fd = socket(term.server.ss_family, SOCK_DGRAM, 0);
	if (fd < 0)
		return -errno;
	osmo_fd_setup(&term.ofd, fd, OSMO_FD_READ, term_read, NULL, 0);
	if (osmo_fd_register(&term.ofd) < 0) {
		close(fd);
		return -EIO;
	}
	for (term.mans = 0; term.mans < n && term.mans < TERM_MANS; term.mans++) {
		term.man[term.mans] = mans[term.mans] & 0xFFFFFF;
		LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: MAN %06X <-> server %s.\n", term.man[term.mans], server);
	}
	term.open = 1;
	/* hello: the server learns where we are and can send to mobiles before any has
	 * sent to it */
	{
		static const uint8_t hello = 0x5F;

		term_to_server(&hello, 1);
	}
	return 0;
}

void mobitex_gw_term_exit(void)
{
	if (!term.open)
		return;
	osmo_fd_unregister(&term.ofd);
	close(term.ofd.fd);
	term.open = 0;
}

static void gw_to_server_raw(const uint8_t *out, int len)
{
	if (sendto(gw.ofd.fd, out, len, 0, (struct sockaddr *)&gw.server, gw.server_len) < 0)
		LOGP(DDSP, LOGL_NOTICE, "Gateway: send to the server failed (%s).\n", strerror(errno));
}

static void gw_to_server(uint32_t man, int sport, int dport, const uint8_t *data, int len)
{
	uint8_t out[2048];

	if (8 + len > (int)sizeof(out))
		return;
	out[0] = 0;
	out[1] = man >> 16;
	out[2] = man >> 8;
	out[3] = man;
	out[4] = sport >> 8;
	out[5] = sport;
	out[6] = dport >> 8;
	out[7] = dport;
	memcpy(out + 8, data, len);
	if (sendto(gw.ofd.fd, out, 8 + len, 0, (struct sockaddr *)&gw.server, gw.server_len) < 0)
		LOGP(DDSP, LOGL_NOTICE, "Gateway: send to the server failed (%s).\n", strerror(errno));
}

/* An HPDATA MPAK's payload addressed to the IP gateway MAN: time, HPID 5, 08 00, IPv4.
 * Returns 1 when its UDP went to the server. */
int mobitex_gw_uplink_ip(uint32_t sender_man, const uint8_t *pl, int plen)
{
	const uint8_t *ip;
	int ihl, tot, sport, dport;
	struct gw_peer *pe;

	if (!gw.open || plen < 6 + 28)
		return 0;
	if (pl[3] != 5 || pl[4] != 0x08 || pl[5] != 0x00) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: HPDATA from MAN=%06X to the IP gateway with HPID %d / %02X %02X, not IPv4, dropped.\n",
		     sender_man, pl[3], pl[4], pl[5]);
		return 0;
	}
	ip = pl + 6;
	ihl = (ip[0] & 0x0F) * 4;
	tot = ip[2] << 8 | ip[3];
	if ((ip[0] >> 4) != 4 || ihl < 20 || tot > plen - 6 || tot < ihl + 8) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: bad IPv4 datagram from MAN=%06X, dropped.\n", sender_man);
		return 0;
	}
	if (ip[9] != 0x11) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: IP protocol %d from MAN=%06X, only UDP is passed.\n", ip[9], sender_man);
		return 0;
	}
	sport = ip[ihl] << 8 | ip[ihl + 1];
	dport = ip[ihl + 2] << 8 | ip[ihl + 3];
	pe = gw_peer(sender_man, 1);
	pe->raw_ip = 1;
	pe->palm_ip = (uint32_t)ip[12] << 24 | ip[13] << 16 | ip[14] << 8 | ip[15];
	pe->server_ip = (uint32_t)ip[16] << 24 | ip[17] << 16 | ip[18] << 8 | ip[19];
	pe->palm_port = sport;
	pe->server_port = dport;
	LOGP(DDSP, LOGL_INFO, "Gateway: %d bytes raw IP/UDP from MAN=%06X %d.%d.%d.%d:%d to %d.%d.%d.%d:%d.\n",
	     tot - ihl - 8, sender_man, ip[12], ip[13], ip[14], ip[15], sport, ip[16], ip[17], ip[18], ip[19], dport);
	gw_to_server(sender_man, sport, dport, ip + ihl + 8, tot - ihl - 8);
	return 1;
}

/* An HPDATA MPAK's payload (from its time octets) addressed to the gateway MAN.
 * Returns 1 when it went to the server. */
int mobitex_gw_uplink(uint32_t sender_man, const uint8_t *pl, int plen)
{
	int p = 4, sport = 0, dport = 0, proto = 0x11;
	uint8_t f;

	if (!gw.open || plen < 4)
		return 0;
	f = pl[3];
	if (f & 0x01) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: HPDATA from MAN=%06X flags 0x%02X is not CUDP, dropped.\n", sender_man, f);
		return 0;
	}
	if (f & 0x80) {
		if (plen < 6)
			return 0;
		sport = pl[4] << 8 | pl[5];
		p = 6;
	} else {
		if (f & 0x40)
			p += 3;		/* version, TOS, TTL */
		if (f & 0x20)
			p += 4;		/* id, fragment */
		if (f & 0x10) {
			if (p >= plen)
				return 0;
			proto = pl[p++];
		}
		if (f & 0x08)
			p += 4;		/* source IP */
		if (f & 0x04)
			p += 4;		/* destination IP */
		if (proto == 0x11) {
			if (p + 4 > plen)
				return 0;
			sport = pl[p] << 8 | pl[p + 1];
			dport = pl[p + 2] << 8 | pl[p + 3];
			p += 4;
		}
	}
	if (proto == 0x01 && p + 8 <= plen && pl[p] == 8) {
		/* ICMP echo request (ping) to the proxy address: the gateway answers it
		 * (the Palm's Diagnostics "System Test" pings the proxy). The reply is
		 * the request in the same CUDP form, source and destination swapped,
		 * ICMP type 0 with a new checksum. */
		uint8_t rsp[2048];
		int i;

		if (plen > (int)sizeof(rsp))
			return 0;
		memcpy(rsp, pl, plen);
		rsp[0] = rsp[1] = rsp[2] = 0;	/* time */
		if ((f & 0x0C) == 0x0C) {	/* both addresses present: swap them */
			int sa = 4 + ((f & 0x40) ? 3 : 0) + ((f & 0x20) ? 4 : 0) + 1;

			memcpy(rsp + sa, pl + sa + 4, 4);
			memcpy(rsp + sa + 4, pl + sa, 4);
		}
		rsp[p] = 0;			/* echo reply */
		rsp[p + 2] = rsp[p + 3] = 0;
		{
			uint32_t sum = 0;

			for (i = p; i + 1 < plen; i += 2)
				sum += rsp[i] << 8 | rsp[i + 1];
			if ((plen - p) & 1)
				sum += rsp[plen - 1] << 8;
			while (sum >> 16)
				sum = (sum & 0xFFFF) + (sum >> 16);
			sum = ~sum & 0xFFFF;
			rsp[p + 2] = sum >> 8;
			rsp[p + 3] = sum;
		}
		LOGP(DDSP, LOGL_INFO, "Gateway: ICMP echo request from MAN=%06X (flags 0x%02X, %d bytes), answered.\n",
		     sender_man, f, plen - p);
		gw_backlog_put(gw.man, sender_man, CT_HPDATA, rsp, plen);
		mobitex_gw_drain();
		return 1;
	}
	if (proto != 0x11) {
		if (mobitex_gw_tun_cudp(sender_man, gw.man, pl, plen))
			return 1;
		LOGP(DDSP, LOGL_NOTICE, "Gateway: IP protocol %d from MAN=%06X, only UDP is passed (and pings answered).\n",
		     proto, sender_man);
		return 0;
	}
	if (p > plen)
		return 0;
	gw_peer(sender_man, 1)->raw_ip = 0;
	LOGP(DDSP, LOGL_INFO, "Gateway: %d bytes from MAN=%06X port %d to the server (flags 0x%02X).\n",
	     plen - p, sender_man, sport, f);
	gw_to_server(sender_man, sport, dport, pl + p, plen - p);
	return 1;
}

/* An HPDATA MPAK's payload (from its time octets) addressed to the activation MAN:
 * to the server as it is. Returns 1 when it went there. */
int mobitex_gw_uplink_hpdata(uint32_t sender_man, uint32_t dest_man, const uint8_t *pl, int plen)
{
	uint8_t out[2048];

	if (!gw.open || plen < 4 || 7 + plen > (int)sizeof(out))
		return 0;
	out[0] = 0x40;
	out[1] = sender_man >> 16;
	out[2] = sender_man >> 8;
	out[3] = sender_man;
	out[4] = dest_man >> 16;
	out[5] = dest_man >> 8;
	out[6] = dest_man;
	memcpy(out + 7, pl, plen);
	LOGP(DDSP, LOGL_INFO, "Gateway: HPDATA of %d bytes from MAN=%06X to MAN=%06X (HPID %d) to the server.\n",
	     plen, sender_man, dest_man, pl[3]);
	gw_to_server_raw(out, 7 + plen);
	return 1;
}

/* ---- IP routing through a TUN device (--gateway-tun) ----
 *
 * Everything the Palm sends as IP that is not for the proxy server goes to a
 * TUN device of the host, as a whole IPv4 datagram, and what the host routes
 * to 10/8 through it comes back to the Palm with the MAN in the low 24 bits:
 *   uplink:   raw IP to the IP gateway MAN (except UDP to the CTP port, which
 *             is the proxy's), and CUDP to a MAN that is no subscriber here,
 *             rebuilt to IPv4 (missing fields: version 4, TTL 64, no
 *             fragment, UDP, source 10.<sender MAN>, destination 10.<addressee>)
 *   downlink: a source in 10/8: CUDP from MAN <source & 0xFFFFFF> (UDP: both
 *             ports; else the protocol and the rest as it is); else raw IP
 *             from the IP gateway MAN.
 * The device is one that exists and the user may open (ip tuntap add ... user
 * NAME); give it an MTU that fits one MPAK (512). */

#include <fcntl.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/if_tun.h>

#define CTP_PORT	5002


static uint16_t sum16(uint32_t sum, const uint8_t *p, int len)
{
	int i;

	for (i = 0; i + 1 < len; i += 2)
		sum += p[i] << 8 | p[i + 1];
	if (len & 1)
		sum += p[len - 1] << 8;
	while (sum >> 16)
		sum = (sum & 0xFFFF) + (sum >> 16);
	return sum;
}

/* UDP checksum over the pseudo header; ip: a whole IPv4/UDP datagram */
static void udp_checksum(uint8_t *ip, int ihl, int tot)
{
	uint8_t ph[12];
	uint16_t c;

	memcpy(ph, ip + 12, 8);
	ph[8] = 0;
	ph[9] = 17;
	ph[10] = (tot - ihl) >> 8;
	ph[11] = tot - ihl;
	ip[ihl + 6] = ip[ihl + 7] = 0;
	c = ~sum16(sum16(0, ph, 12), ip + ihl, tot - ihl) & 0xFFFF;
	if (!c)
		c = 0xFFFF;
	ip[ihl + 6] = c >> 8;
	ip[ihl + 7] = c;
}

static void tun_write(uint32_t sender, const uint8_t *ip, int len)
{
	LOGP(DDSP, LOGL_INFO, "Gateway: IP protocol %d, %d bytes from MAN=%06X to %d.%d.%d.%d, to the host.\n",
	     ip[9], len, sender, ip[16], ip[17], ip[18], ip[19]);
	if (write(tun.ofd.fd, ip, len) < 0)
		LOGP(DDSP, LOGL_NOTICE, "Gateway: write to the TUN device failed (%s).\n", strerror(errno));
}

int mobitex_gw_tun_is_open(void)
{
	return tun.open;
}

/* A raw IP datagram from the Palm (pl from its time octets: time, HPID 5, 08 00, IPv4).
 * Returns 1 when it went to the host. UDP to the CTP port stays with the proxy server. */
int mobitex_gw_tun_raw(uint32_t sender, const uint8_t *pl, int plen)
{
	const uint8_t *ip = pl + 6;
	int ihl, tot;

	if (!tun.open || plen < 6 + 20 || pl[3] != 5 || pl[4] != 0x08 || pl[5] != 0x00)
		return 0;
	ihl = (ip[0] & 0x0F) * 4;
	tot = ip[2] << 8 | ip[3];
	if ((ip[0] >> 4) != 4 || ihl < 20 || tot > plen - 6 || tot < ihl)
		return 0;
	if (ip[9] == 17 && tot >= ihl + 8 && (ip[ihl + 2] << 8 | ip[ihl + 3]) == CTP_PORT && gw.open)
		return 0;
	tun_write(sender, ip, tot);
	return 1;
}

/* A CUDP datagram from the Palm to a MAN that is not a subscriber (pl from the time
 * octets). Returns 1 when it went to the host. */
int mobitex_gw_tun_cudp(uint32_t sender, uint32_t dest, const uint8_t *pl, int plen)
{
	uint8_t ip[2048];
	int p = 4, f, ihl = 20, tot, proto = 17;
	uint32_t src = 0x0A000000 | sender, dst = 0x0A000000 | dest;
	int sport = 0, dport = CTP_PORT;
	uint16_t c;

	if (!tun.open || plen < 4 || (pl[3] & 0x01))
		return 0;
	f = pl[3];
	memset(ip, 0, 28);
	ip[0] = 0x45;
	ip[8] = 64;
	if (f & 0x80) {
		if (plen < 6)
			return 0;
		sport = pl[4] << 8 | pl[5];	/* only the Palm's port; the other is the CTP port */
		p = 6;
	} else {
		if (f & 0x40) {
			if (p + 3 > plen)
				return 0;
			if ((pl[p] >> 4) == 4)
				ip[0] = pl[p];
			ip[1] = pl[p + 1];
			ip[8] = pl[p + 2];
			p += 3;
		}
		if (f & 0x20) {
			if (p + 4 > plen)
				return 0;
			memcpy(ip + 4, pl + p, 4);
			p += 4;
		}
		if (f & 0x10) {
			if (p + 1 > plen)
				return 0;
			proto = pl[p++];
		}
		if (f & 0x08) {
			if (p + 4 > plen)
				return 0;
			src = (uint32_t)pl[p] << 24 | pl[p + 1] << 16 | pl[p + 2] << 8 | pl[p + 3];
			p += 4;
		}
		if (f & 0x04) {
			if (p + 4 > plen)
				return 0;
			dst = (uint32_t)pl[p] << 24 | pl[p + 1] << 16 | pl[p + 2] << 8 | pl[p + 3];
			p += 4;
		}
		if (proto == 17) {
			if (p + 4 > plen)
				return 0;
			sport = pl[p] << 8 | pl[p + 1];
			dport = pl[p + 2] << 8 | pl[p + 3];
			p += 4;
		}
		if (tun.logged_fields++ < 5)
			LOGP(DDSP, LOGL_INFO, "Gateway: CUDP flags 0x%02X from MAN=%06X: version/TOS/TTL %02X %02X %02X, id/fragment %02X%02X %02X%02X, protocol %d.\n",
			     f, sender, ip[0], ip[1], ip[8], ip[4], ip[5], ip[6], ip[7], proto);
	}
	ip[0] = 0x45;			/* the Palm's options are not carried */
	ip[9] = proto;
	ip[12] = src >> 24; ip[13] = src >> 16; ip[14] = src >> 8; ip[15] = src;
	ip[16] = dst >> 24; ip[17] = dst >> 16; ip[18] = dst >> 8; ip[19] = dst;
	if (proto == 17) {
		tot = ihl + 8 + plen - p;
		if (tot > (int)sizeof(ip))
			return 0;
		ip[ihl] = sport >> 8; ip[ihl + 1] = sport;
		ip[ihl + 2] = dport >> 8; ip[ihl + 3] = dport;
		ip[ihl + 4] = (tot - ihl) >> 8; ip[ihl + 5] = tot - ihl;
		memcpy(ip + ihl + 8, pl + p, plen - p);
	} else {
		tot = ihl + plen - p;
		if (tot > (int)sizeof(ip))
			return 0;
		memcpy(ip + ihl, pl + p, plen - p);
	}
	ip[2] = tot >> 8;
	ip[3] = tot;
	if (proto == 17)
		udp_checksum(ip, ihl, tot);
	c = ~sum16(0, ip, ihl) & 0xFFFF;
	ip[10] = c >> 8;
	ip[11] = c;
	tun_write(sender, ip, tot);
	return 1;
}

/* Queue for a mobile unless the same datagram already waits (a resent TCP segment
 * from the host while the radio is slower than its timer). */
static void tun_put(uint32_t sender, uint32_t man, const uint8_t *payload, int len)
{
	struct gw_item *it;

	for (it = gw.backlog; it; it = it->next) {
		if (it->man == man && it->sender == sender && it->len == len && !memcmp(it->payload, payload, len)) {
			LOGP(DDSP, LOGL_DEBUG, "Gateway: the same datagram for MAN=%06X already waits, not queued again.\n", man);
			return;
		}
	}
	gw_backlog_put(sender, man, CT_HPDATA, payload, len);
	mobitex_gw_drain();
}

/* A datagram the host routed into the TUN device: to its Palm. */
static int tun_read(struct osmo_fd *ofd, unsigned int what)
{
	uint8_t ip[2048], payload[2048 + 8];
	int n, ihl, tot, h;
	uint32_t src, dst, man;

	(void)what;
	n = read(ofd->fd, ip, sizeof(ip));
	if (n < 20 || (ip[0] >> 4) != 4)
		return 0;
	ihl = (ip[0] & 0x0F) * 4;
	tot = ip[2] << 8 | ip[3];
	if (ihl < 20 || tot > n || tot < ihl)
		return 0;
	src = (uint32_t)ip[12] << 24 | ip[13] << 16 | ip[14] << 8 | ip[15];
	dst = (uint32_t)ip[16] << 24 | ip[17] << 16 | ip[18] << 8 | ip[19];
	man = dst & 0xFFFFFF;
	if ((dst >> 24) != 10 || !man)
		return 0;
	if ((src >> 24) == 10 && (src & 0xFFFFFF)) {
		/* CUDP from the source's MAN; the Palm rebuilds both addresses from the MANs */
		memset(payload, 0, 3);
		if (ip[9] == 17 && ihl == 20 && !((ip[6] & 0x3F) | ip[7]) && tot >= ihl + 8) {
			payload[3] = 0x00;	/* UDP, 10/8: source port, destination port */
			memcpy(payload + 4, ip + ihl, 4);
			h = 8;
			memcpy(payload + h, ip + ihl + 8, tot - ihl - 8);
			h += tot - ihl - 8;
		} else {
			payload[3] = 0x10 | (((ip[6] & 0x3F) | ip[7]) ? 0x20 : 0);
			h = 4;
			if (payload[3] & 0x20) {
				memcpy(payload + h, ip + 4, 4);
				h += 4;
			}
			payload[h++] = ip[9];
			memcpy(payload + h, ip + ihl, tot - ihl);
			h += tot - ihl;
		}
		LOGP(DDSP, LOGL_INFO, "Gateway: IP protocol %d, %d bytes from the host (%d.%d.%d.%d) for MAN=%06X as CUDP.\n",
		     ip[9], tot, ip[12], ip[13], ip[14], ip[15], man);
		tun_put(src & 0xFFFFFF, man, payload, h);
		return 0;
	}
	payload[0] = payload[1] = payload[2] = 0;
	payload[3] = 5;
	payload[4] = 0x08;
	payload[5] = 0x00;
	memcpy(payload + 6, ip, tot);
	LOGP(DDSP, LOGL_INFO, "Gateway: IP protocol %d, %d bytes from the host (%d.%d.%d.%d) for MAN=%06X as raw IP.\n",
	     ip[9], tot, ip[12], ip[13], ip[14], ip[15], man);
	tun_put(tun.ip_man, man, payload, 6 + tot);
	return 0;
}

int mobitex_gw_tun_init(const char *name, uint32_t ip_man)
{
	struct ifreq ifr;
	int fd;

	fd = open("/dev/net/tun", O_RDWR);
	if (fd < 0) {
		LOGP(DDSP, LOGL_ERROR, "Gateway: cannot open /dev/net/tun (%s).\n", strerror(errno));
		return -errno;
	}
	memset(&ifr, 0, sizeof(ifr));
	ifr.ifr_flags = IFF_TUN | IFF_NO_PI;
	strncpy(ifr.ifr_name, name, IFNAMSIZ - 1);
	if (ioctl(fd, TUNSETIFF, &ifr) < 0) {
		LOGP(DDSP, LOGL_ERROR, "Gateway: cannot attach to TUN device '%s' (%s). Create it first: "
		     "sudo ip tuntap add dev %s mode tun user $USER\n", name, strerror(errno), name);
		close(fd);
		return -EIO;
	}
	osmo_fd_setup(&tun.ofd, fd, OSMO_FD_READ, tun_read, NULL, 0);
	if (osmo_fd_register(&tun.ofd) < 0) {
		close(fd);
		return -EIO;
	}
	tun.ip_man = ip_man & 0xFFFFFF;
	tun.open = 1;
	LOGP(DDSP, LOGL_NOTICE, "Gateway: IP to and from the host through TUN device %s (raw IP from MAN %06X).\n",
	     ifr.ifr_name, tun.ip_man);
	return 0;
}

void mobitex_gw_tun_exit(void)
{
	if (!tun.open)
		return;
	osmo_fd_unregister(&tun.ofd);
	close(tun.ofd.fd);
	tun.open = 0;
}
