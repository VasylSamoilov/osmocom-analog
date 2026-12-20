/* Mobitex base: the gateway between the mobiles and the outside. HPDATA MPAKs addressed to the
 * gateway's MANs go to a local UDP server (--gateway), and its datagrams come back to the mobiles
 * as MPAKs. MPAKs addressed to the terminal gateway's MANs go to a second server
 * (--gateway-term). IP to and from the host goes through a TUN device (--gateway-tun). The
 * layouts of the payloads and of the datagrams are described with their constants below.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <netdb.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <netinet/in.h>
#include <netinet/ip_icmp.h>
#include <arpa/inet.h>
#include <linux/if_tun.h>
#include <osmocom/core/bit16gen.h>
#include <osmocom/core/bit32gen.h>
#include <osmocom/core/logging.h>
#include <osmocom/core/select.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "mobitex.h"
#include "gateway.h"

/* The longest datagram the gateway receives or builds, from or to a server or the TUN device */
#define GW_PACKET_MAX_BYTES	2048
/* Datagrams that wait for room in the base's queue for one mobile */
#define GW_BACKLOG_MAX		1024
/* Mobiles whose last uplink form (CUDP or raw IP) and addresses are kept */
#define GW_PEERS		32
/* The MANs the terminal gateway answers for */
#define TERM_MANS		8
/* A MAN is 24 bits long */
#define GW_MAN_MASK		0xFFFFFF
/* The class and type octet of an HPDATA MPAK */
#define CT_HPDATA		((MPAK_CLASS_PSUBCOM << MPAK_CLASS_SHIFT) | MPAK_PSUB_HPDATA)
/* The UDP port of the web proxy's protocol: it stays with the server when the TUN device is open */
#define CTP_PORT		5002
/* The TTL of a raw IP datagram built from a server datagram, the one the mobile uses itself */
#define GW_RAW_IP_TTL		0xFA
/* The TTL of an IP datagram built from a CUDP payload that does not carry one */
#define TUN_DEFAULT_TTL		64
/* How many CUDP payloads have their IP fields logged */
#define TUN_FIELD_LOGS		5
/* The longest host name of a server address, with its terminating 0 */
#define GW_HOST_MAX_BYTES	256

/* A datagram to or from a server starts with its kind and the mobile's MAN (3 bytes). For UDP of
 * a mobile (kind 0) the mobile's UDP port, the server's UDP port and the UDP payload follow.
 * Server port 0 stands for the short CUDP form; in a downlink any other port is the source port of
 * the full form. A downlink datagram of a kind not listed below is dropped. */
#define GW_DGRAM_KIND		0
#define GW_DGRAM_MOBILE_MAN	1
#define GW_DGRAM_MOBILE_PORT	4
#define GW_DGRAM_SERVER_PORT	6
#define GW_DGRAM_UDP_PAYLOAD	8
/* HPDATA to or from the activation MAN, and MPAKs to or from a terminal gateway MAN: after the
 * mobile's MAN come the gateway MAN, for the terminal gateway the MPAK's class and type octet, and
 * the MPAK payload from its time stamp. A refusal (the server has the base return the mobile's
 * MPAK) carries the traffic state after the two MANs. */
#define GW_DGRAM_GATEWAY_MAN	4
#define GW_DGRAM_RELAY_FIELDS	7	/* where the octets after the two MANs start */
enum gw_dgram_kind {
	GW_KIND_UDP		= 0x00,
	GW_KIND_HPDATA		= 0x40,
	GW_KIND_HPDATA_REFUSED	= 0x41,
	GW_KIND_TERM		= 0x50,
	GW_KIND_TERM_REFUSED	= 0x51,
	GW_KIND_TERM_HELLO	= 0x5F,	/* one octet, sent once at start-up */
};
/* The return of one of our MPAKs (not delivered, put in the mailbox, or delivered with POSACK_F)
 * is the downlink datagram it was, with these bits in its kind octet. When an MPAK was not
 * delivered, what still waits in the gateway for that mobile is dropped. */
#define GW_RETURNED		0x80
#define GW_RETURNED_POSACK	0x08
#define GW_RETURNED_TS_MASK	0x07

/* A CUDP payload: an HPDATA payload with IPv4 and UDP in a compressed form. The time stamp, the
 * flags in the place of the higher protocol ID, the IP and UDP header fields the flags name, then
 * the data. The short form is IPv4 UDP with header length 5 and no fragment between two
 * addresses in 10/8; only the mobile's UDP port follows (in an uplink its source port, in a
 * downlink its destination port), and the other port is 0 for the mobile. Otherwise each flag
 * adds its field, in the order of the flags, and for UDP (the protocol when its field is absent)
 * the source and destination ports follow. */
#define CUDP_FLAGS		MPAK_PSUB_HPID
#define CUDP_FIELDS		MPAK_PSUB_HPDATA
#define CUDP_SHORT		0x80	/* the short form */
#define CUDP_VERSION_TOS_TTL	0x40	/* the version and header length octet, TOS and TTL */
#define CUDP_ID_FRAGMENT	0x20	/* the identification and the fragment field */
#define CUDP_PROTOCOL		0x10	/* the protocol */
#define CUDP_SOURCE		0x08	/* the source address */
#define CUDP_DESTINATION	0x04	/* the destination address */
#define CUDP_NOT_CUDP		0x01	/* set: the payload is not CUDP */
#define CUDP_FIELD_FLAGS	(CUDP_VERSION_TOS_TTL | CUDP_ID_FRAGMENT | CUDP_PROTOCOL | CUDP_SOURCE | CUDP_DESTINATION)
#define CUDP_VERSION_TOS_TTL_BYTES	3
#define CUDP_ID_FRAGMENT_BYTES	4
#define CUDP_FRAGMENT		(IPV4_FRAGMENT - IPV4_ID)	/* the fragment field within those 4 bytes */
#define CUDP_ADDRESS_BYTES	IPV4_ADDRESS_BYTES
#define CUDP_PORT_BYTES		2
#define CUDP_SHORT_HEADER_BYTES	(CUDP_FIELDS + CUDP_PORT_BYTES)
#define CUDP_UDP_HEADER_BYTES	(CUDP_FIELDS + 2 * CUDP_PORT_BYTES)

/* Raw IP: an HPDATA payload of the time stamp, the higher protocol ID 5, the type 0x0800 and the
 * IPv4 datagram. */
#define HPID_RAW_IP		5
#define RAW_IP_TYPE		MPAK_PSUB_HPDATA
#define RAW_IP_TYPE_IPV4	0x0800
#define RAW_IP_DATAGRAM		(RAW_IP_TYPE + 2)

/* IPv4 (RFC 791) */
#define IPV4_VERSION		4
#define IPV4_VERSION_SHIFT	4
#define IPV4_IHL_MASK		0x0F
#define IPV4_IHL_UNIT_BYTES	4
#define IPV4_HEADER_BYTES	20	/* without options */
#define IPV4_ADDRESS_BYTES	4
#define IPV4_FRAGMENT_MASK	0x3FFF	/* the more-fragments flag and the fragment offset */
#define IPV4_NET10		0x0A000000	/* 10/8: these addresses have a MAN in their low 24 bits */
enum ipv4_offset {
	IPV4_VERSION_IHL	= 0,
	IPV4_TOS		= 1,
	IPV4_TOTAL_LENGTH	= 2,
	IPV4_ID			= 4,
	IPV4_FRAGMENT		= 6,
	IPV4_TTL		= 8,
	IPV4_PROTOCOL		= 9,
	IPV4_CHECKSUM		= 10,
	IPV4_SOURCE		= 12,
	IPV4_DESTINATION	= 16,
};

/* UDP (RFC 768) */
#define UDP_HEADER_BYTES	8
#define UDP_CHECKSUM_NONE	0
#define UDP_CHECKSUM_ZERO	0xFFFF	/* how a computed checksum of 0 is sent */
enum udp_offset {
	UDP_SOURCE_PORT		= 0,
	UDP_DESTINATION_PORT	= 2,
	UDP_LENGTH		= 4,
	UDP_CHECKSUM		= 6,
};
/* The pseudo header the UDP checksum covers: source, destination, 0, protocol, UDP length */
#define UDP_PSEUDO_HEADER_BYTES	12
#define UDP_PSEUDO_ZERO		8
#define UDP_PSEUDO_PROTOCOL	9
#define UDP_PSEUDO_LENGTH	10

/* The Internet checksum (RFC 1071) adds 16-bit words */
#define INET_SUM_BITS		16
#define INET_SUM_MASK		0xFFFF

/* ICMP (RFC 792): the type, the code, the checksum, then for an echo the identifier and the
 * sequence number */
#define ICMP_TYPE		0
#define ICMP_CHECKSUM		2
#define ICMP_HEADER_BYTES	8

/* the fields of an IPv4 header */
struct ipv4_header {
	uint8_t		tos;
	uint8_t		ttl;
	uint8_t		protocol;
	int		header_bytes;
	int		total_bytes;
	uint16_t	id;
	uint16_t	fragment;	/* the flags and the fragment offset */
	uint32_t	source;
	uint32_t	destination;
};

/* the fields of a UDP header */
struct udp_header {
	uint16_t	source_port;
	uint16_t	destination_port;
	uint16_t	length;
	uint16_t	checksum;
};

/* the fields of a CUDP payload header; those the flags do not name keep the values the caller
 * set */
struct cudp_header {
	uint8_t		flags;
	uint16_t	mobile_port;		/* the short form's port */
	uint8_t		version_ihl;
	uint8_t		tos;
	uint8_t		ttl;
	uint16_t	id;
	uint16_t	fragment;
	uint8_t		protocol;
	uint32_t	source;
	uint32_t	destination;
	uint16_t	source_port;
	uint16_t	destination_port;
	int		source_offset;		/* where the source address is, when present */
	int		data_offset;		/* where the data starts */
};

/* A mobile's last uplink to the server: the form it used and, for raw IP, its addresses */
struct gw_peer {
	uint32_t	man;
	int		raw_ip;
	uint32_t	mobile_ip, server_ip;
	uint16_t	mobile_port, server_port;
};

/* A datagram from a server waiting for room in the base's queue for its mobile (BASE STATION
 * INDIVIDUAL MOBILE QUEUE): the gateway holds it back instead of having it returned with
 * CONGEST. */
struct gw_item {
	struct gw_item	*next;
	uint32_t	sender;		/* the gateway MAN it comes from */
	uint32_t	man;		/* the mobile */
	uint8_t		class_type;
	int		len;
	uint8_t		payload[];
};

static struct {
	int			open;
	struct osmo_fd		ofd;
	struct sockaddr_storage	server;
	socklen_t		server_len;
	uint32_t		man;		/* CUDP */
	uint32_t		ip_man;		/* raw IP */
	uint32_t		act_man;	/* activation */
	struct gw_peer		peer[GW_PEERS];
	int			peer_next;
	struct gw_item		*backlog;	/* in arrival order */
} gw;

static struct {
	int			open;
	struct osmo_fd		ofd;
	struct sockaddr_storage	server;
	socklen_t		server_len;
	uint32_t		man[TERM_MANS];
	int			mans;
} term;

static struct {
	int		open;
	struct osmo_fd	ofd;
	uint32_t	ip_man;
	int		logged_fields;
} tun;

/* ---- the headers of IPv4, UDP and CUDP ---- */

/* The ones' complement sum of 16-bit big-endian words (RFC 1071) added to sum, folded to 16 bits;
 * an odd last byte counts as the high byte of a word. */
static uint16_t inet_sum(uint32_t sum, const uint8_t *data, int len)
{
	int i;

	for (i = 0; i + 1 < len; i += 2)
		sum += osmo_load16be(data + i);
	if (len & 1) {
		const uint8_t last[2] = { data[len - 1], 0 };

		sum += osmo_load16be(last);
	}
	while (sum >> INET_SUM_BITS)
		sum = (sum & INET_SUM_MASK) + (sum >> INET_SUM_BITS);
	return (uint16_t)sum;
}

/* The Internet checksum of data: the ones' complement of its sum */
static uint16_t inet_checksum(const uint8_t *data, int len)
{
	return (uint16_t)~inet_sum(0, data, len);
}

static int ipv4_in_net10(uint32_t address)
{
	return (address & ~(uint32_t)GW_MAN_MASK) == IPV4_NET10;
}

static void ipv4_text(uint32_t address, char *text, socklen_t size)
{
	struct in_addr in = { .s_addr = htonl(address) };

	inet_ntop(AF_INET, &in, text, size);
}

/* Decodes the IPv4 header of a datagram of len bytes. Returns 0, or -1 when the datagram is
 * shorter than a header, is not version 4, or its header length or total length do not fit. */
static int ipv4_header_read(const uint8_t *datagram, int len, struct ipv4_header *ip)
{
	if (len < IPV4_HEADER_BYTES || (datagram[IPV4_VERSION_IHL] >> IPV4_VERSION_SHIFT) != IPV4_VERSION)
		return -1;
	ip->header_bytes = (datagram[IPV4_VERSION_IHL] & IPV4_IHL_MASK) * IPV4_IHL_UNIT_BYTES;
	ip->total_bytes = osmo_load16be(datagram + IPV4_TOTAL_LENGTH);
	if (ip->header_bytes < IPV4_HEADER_BYTES || ip->total_bytes > len || ip->total_bytes < ip->header_bytes)
		return -1;
	ip->tos = datagram[IPV4_TOS];
	ip->id = osmo_load16be(datagram + IPV4_ID);
	ip->fragment = osmo_load16be(datagram + IPV4_FRAGMENT);
	ip->ttl = datagram[IPV4_TTL];
	ip->protocol = datagram[IPV4_PROTOCOL];
	ip->source = osmo_load32be(datagram + IPV4_SOURCE);
	ip->destination = osmo_load32be(datagram + IPV4_DESTINATION);
	return 0;
}

/* Writes an IPv4 header without options, with its checksum. */
static void ipv4_header_write(const struct ipv4_header *ip, uint8_t *out)
{
	out[IPV4_VERSION_IHL] = IPV4_VERSION << IPV4_VERSION_SHIFT | IPV4_HEADER_BYTES / IPV4_IHL_UNIT_BYTES;
	out[IPV4_TOS] = ip->tos;
	osmo_store16be((uint16_t)ip->total_bytes, out + IPV4_TOTAL_LENGTH);
	osmo_store16be(ip->id, out + IPV4_ID);
	osmo_store16be(ip->fragment, out + IPV4_FRAGMENT);
	out[IPV4_TTL] = ip->ttl;
	out[IPV4_PROTOCOL] = ip->protocol;
	osmo_store16be(0, out + IPV4_CHECKSUM);
	osmo_store32be(ip->source, out + IPV4_SOURCE);
	osmo_store32be(ip->destination, out + IPV4_DESTINATION);
	osmo_store16be(inet_checksum(out, IPV4_HEADER_BYTES), out + IPV4_CHECKSUM);
}

static void udp_header_read(const uint8_t *segment, struct udp_header *udp)
{
	udp->source_port = osmo_load16be(segment + UDP_SOURCE_PORT);
	udp->destination_port = osmo_load16be(segment + UDP_DESTINATION_PORT);
	udp->length = osmo_load16be(segment + UDP_LENGTH);
	udp->checksum = osmo_load16be(segment + UDP_CHECKSUM);
}

static void udp_header_write(const struct udp_header *udp, uint8_t *out)
{
	osmo_store16be(udp->source_port, out + UDP_SOURCE_PORT);
	osmo_store16be(udp->destination_port, out + UDP_DESTINATION_PORT);
	osmo_store16be(udp->length, out + UDP_LENGTH);
	osmo_store16be(udp->checksum, out + UDP_CHECKSUM);
}

/* Sets the checksum of a UDP segment (header and data) carried in the IPv4 datagram ip. */
static void udp_checksum_set(const struct ipv4_header *ip, uint8_t *segment, int len)
{
	uint8_t pseudo[UDP_PSEUDO_HEADER_BYTES];
	uint16_t sum;

	osmo_store32be(ip->source, pseudo);
	osmo_store32be(ip->destination, pseudo + IPV4_ADDRESS_BYTES);
	pseudo[UDP_PSEUDO_ZERO] = 0;
	pseudo[UDP_PSEUDO_PROTOCOL] = ip->protocol;
	osmo_store16be((uint16_t)len, pseudo + UDP_PSEUDO_LENGTH);
	osmo_store16be(UDP_CHECKSUM_NONE, segment + UDP_CHECKSUM);
	sum = inet_sum(inet_sum(0, pseudo, sizeof(pseudo)), segment, len);
	osmo_store16be(sum == INET_SUM_MASK ? UDP_CHECKSUM_ZERO : (uint16_t)~sum, segment + UDP_CHECKSUM);
}

/* Decodes the header of a CUDP payload of len bytes (at least up to its flags) into cudp. Fields
 * the flags do not name keep their values; so does the protocol when its field is cut off.
 * Returns 0, or -1 when a field the flags name does not fit into len. */
static int cudp_header_read(const uint8_t *payload, int len, struct cudp_header *cudp)
{
	int pos = CUDP_FIELDS;

	cudp->flags = payload[CUDP_FLAGS];
	if (cudp->flags & CUDP_SHORT) {
		if (len < CUDP_SHORT_HEADER_BYTES)
			return -1;
		cudp->mobile_port = osmo_load16be(payload + CUDP_FIELDS);
		cudp->data_offset = CUDP_SHORT_HEADER_BYTES;
		return 0;
	}
	if (cudp->flags & CUDP_VERSION_TOS_TTL) {
		if (pos + CUDP_VERSION_TOS_TTL_BYTES > len)
			return -1;
		cudp->version_ihl = payload[pos++];
		cudp->tos = payload[pos++];
		cudp->ttl = payload[pos++];
	}
	if (cudp->flags & CUDP_ID_FRAGMENT) {
		if (pos + CUDP_ID_FRAGMENT_BYTES > len)
			return -1;
		cudp->id = osmo_load16be(payload + pos);
		cudp->fragment = osmo_load16be(payload + pos + CUDP_FRAGMENT);
		pos += CUDP_ID_FRAGMENT_BYTES;
	}
	if (cudp->flags & CUDP_PROTOCOL) {
		if (pos + 1 > len)
			return -1;
		cudp->protocol = payload[pos++];
	}
	cudp->source_offset = pos;
	if (cudp->flags & CUDP_SOURCE) {
		if (pos + CUDP_ADDRESS_BYTES > len)
			return -1;
		cudp->source = osmo_load32be(payload + pos);
		pos += CUDP_ADDRESS_BYTES;
	}
	if (cudp->flags & CUDP_DESTINATION) {
		if (pos + CUDP_ADDRESS_BYTES > len)
			return -1;
		cudp->destination = osmo_load32be(payload + pos);
		pos += CUDP_ADDRESS_BYTES;
	}
	if (cudp->protocol == IPPROTO_UDP) {
		if (pos + 2 * CUDP_PORT_BYTES > len)
			return -1;
		cudp->source_port = osmo_load16be(payload + pos);
		cudp->destination_port = osmo_load16be(payload + pos + CUDP_PORT_BYTES);
		pos += 2 * CUDP_PORT_BYTES;
	}
	cudp->data_offset = pos;
	return 0;
}

/* Writes the header of a CUDP payload: the time stamp 0, the flags, and the short form's port or
 * the identification and fragment field and the protocol. The ports follow in the full form
 * without a protocol field; with one, the transport header is part of the data. Returns its
 * length. */
static int cudp_header_write(const struct cudp_header *cudp, uint8_t *out)
{
	int pos = CUDP_FIELDS;

	memset(out, 0, MPAK_TIME_BYTES);
	out[CUDP_FLAGS] = cudp->flags;
	if (cudp->flags & CUDP_SHORT) {
		osmo_store16be(cudp->mobile_port, out + pos);
		return pos + CUDP_PORT_BYTES;
	}
	if (cudp->flags & CUDP_ID_FRAGMENT) {
		osmo_store16be(cudp->id, out + pos);
		osmo_store16be(cudp->fragment, out + pos + CUDP_FRAGMENT);
		pos += CUDP_ID_FRAGMENT_BYTES;
	}
	if (cudp->flags & CUDP_PROTOCOL) {
		out[pos++] = cudp->protocol;
		return pos;
	}
	osmo_store16be(cudp->source_port, out + pos);
	osmo_store16be(cudp->destination_port, out + pos + CUDP_PORT_BYTES);
	return pos + 2 * CUDP_PORT_BYTES;
}

static int raw_ip_is_ipv4(const uint8_t *payload)
{
	return payload[MPAK_PSUB_HPID] == HPID_RAW_IP && osmo_load16be(payload + RAW_IP_TYPE) == RAW_IP_TYPE_IPV4;
}

/* Writes the start of a raw IP payload: the time stamp 0, the higher protocol ID and the type. */
static void raw_ip_prefix_write(uint8_t *out)
{
	memset(out, 0, MPAK_TIME_BYTES);
	out[MPAK_PSUB_HPID] = HPID_RAW_IP;
	osmo_store16be(RAW_IP_TYPE_IPV4, out + RAW_IP_TYPE);
}

/* ---- the datagrams waiting for the base ---- */

/* Pass what fits into the base's queues, oldest first. */
void mobitex_gw_drain(void)
{
	struct gw_item **link = &gw.backlog, *item;

	while ((item = *link)) {
		if (!mobitex_hpdata_room(item->man)) {
			link = &item->next;
			continue;
		}
		*link = item->next;
		mobitex_mpak_send(item->sender, item->man, item->class_type, item->payload, item->len);
		free(item);
	}
}

/* The end of the backlog, with the number of datagrams waiting for the mobile in waiting */
static struct gw_item **gw_backlog_end(uint32_t man, int *waiting)
{
	struct gw_item **link = &gw.backlog;

	*waiting = 0;
	for (; *link; link = &(*link)->next)
		*waiting += (*link)->man == man;
	return link;
}

static void gw_backlog_put(uint32_t sender, uint32_t man, uint8_t class_type, const uint8_t *payload, int len)
{
	struct gw_item **link, *item;
	int waiting;

	link = gw_backlog_end(man, &waiting);
	if (waiting >= GW_BACKLOG_MAX) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: %d datagrams for MAN=%06X waiting, one more dropped.\n", waiting,
		     man);
		return;
	}
	item = malloc(sizeof(*item) + (size_t)len);
	if (!item) {
		LOGP(DDSP, LOGL_ERROR, "Gateway: no memory to keep a datagram of %d bytes for MAN=%06X, dropped.\n",
		     len, man);
		return;
	}
	item->next = NULL;
	item->sender = sender;
	item->man = man;
	item->class_type = class_type;
	item->len = len;
	memcpy(item->payload, payload, (size_t)len);
	*link = item;
}

/* Queue an HPDATA payload for a mobile and pass on what fits. */
static void gw_backlog_send(uint32_t sender, uint32_t man, const uint8_t *payload, int len)
{
	gw_backlog_put(sender, man, CT_HPDATA, payload, len);
	mobitex_gw_drain();
}

/* Drop the datagrams waiting for a mobile; returns how many. */
static int gw_backlog_drop(uint32_t man)
{
	struct gw_item **link = &gw.backlog, *item;
	int dropped = 0;

	while ((item = *link)) {
		if (item->man != man) {
			link = &item->next;
			continue;
		}
		*link = item->next;
		free(item);
		dropped++;
	}
	return dropped;
}

static void gw_backlog_free(void)
{
	while (gw.backlog) {
		struct gw_item *item = gw.backlog;

		gw.backlog = item->next;
		free(item);
	}
}

static struct gw_peer *gw_peer(uint32_t man, int create)
{
	int i;

	for (i = 0; i < GW_PEERS; i++)
		if (gw.peer[i].man == man)
			return &gw.peer[i];
	if (!create)
		return NULL;
	i = gw.peer_next;
	gw.peer_next = (gw.peer_next + 1) % GW_PEERS;
	memset(&gw.peer[i], 0, sizeof(gw.peer[i]));
	gw.peer[i].man = man;
	return &gw.peer[i];
}

/* ---- the sockets to the servers ---- */

static int resolve(const char *addr, struct sockaddr_storage *ss, socklen_t *len, int passive)
{
	char host[GW_HOST_MAX_BYTES];
	const char *colon = strrchr(addr, ':');
	struct addrinfo hints, *res;
	int rc;

	if (!colon || colon == addr || (size_t)(colon - addr) >= sizeof(host))
		return -EINVAL;
	memcpy(host, addr, (size_t)(colon - addr));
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

/* Binds the socket to bind_addr (host:port). On failure it is logged, the socket closed and -EINVAL
 * returned. */
static int gw_socket_bind(const char *who, int fd, const char *bind_addr)
{
	struct sockaddr_storage local;
	socklen_t local_len;

	if (resolve(bind_addr, &local, &local_len, 1) < 0 || bind(fd, (struct sockaddr *)&local, local_len) < 0) {
		LOGP(DDSP, LOGL_ERROR, "%s: cannot bind to '%s'.\n", who, bind_addr);
		close(fd);
		return -EINVAL;
	}
	return 0;
}

/* Opens a UDP socket to the server at host:port, bound to bind_addr if given, and registers it
 * with read_cb. who names the gateway in the log. Returns 0 or a negative error. */
static int gw_socket_open(const char *who, const char *server, const char *bind_addr, struct sockaddr_storage *ss,
			  socklen_t *ss_len, struct osmo_fd *ofd, int (*read_cb)(struct osmo_fd *, unsigned int))
{
	int fd;

	if (resolve(server, ss, ss_len, 0) < 0) {
		LOGP(DDSP, LOGL_ERROR, "%s: server '%s' is not host:port.\n", who, server);
		return -EINVAL;
	}
	fd = socket(ss->ss_family, SOCK_DGRAM, 0);
	if (fd < 0)
		return -errno;
	if (bind_addr && gw_socket_bind(who, fd, bind_addr) < 0)
		return -EINVAL;
	osmo_fd_setup(ofd, fd, OSMO_FD_READ, read_cb, NULL, 0);
	if (osmo_fd_register(ofd) < 0) {
		close(fd);
		return -EIO;
	}
	return 0;
}

static void gw_send(const uint8_t *out, int len)
{
	if (sendto(gw.ofd.fd, out, (size_t)len, 0, (struct sockaddr *)&gw.server, gw.server_len) < 0)
		LOGP(DDSP, LOGL_NOTICE, "Gateway: send to the server failed (%s).\n", strerror(errno));
}

static void term_send(const uint8_t *out, int len)
{
	if (sendto(term.ofd.fd, out, (size_t)len, 0, (struct sockaddr *)&term.server, term.server_len) < 0)
		LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: send to the server failed (%s).\n", strerror(errno));
}

/* Writes the start of a UDP datagram to the server, or of the return of one with the kind octet
 * given; returns its length. */
static int gw_dgram_udp_write(uint8_t *out, uint8_t kind, uint32_t man, int mobile_port, int server_port)
{
	out[GW_DGRAM_KIND] = kind;
	osmo_store32be_ext(man, out + GW_DGRAM_MOBILE_MAN, MOBITEX_MAN_BYTES);
	osmo_store16be((uint16_t)mobile_port, out + GW_DGRAM_MOBILE_PORT);
	osmo_store16be((uint16_t)server_port, out + GW_DGRAM_SERVER_PORT);
	return GW_DGRAM_UDP_PAYLOAD;
}

/* Writes the kind and the two MANs of a relayed MPAK's datagram; returns their length. */
static int gw_dgram_relay_write(uint8_t *out, uint8_t kind, uint32_t mobile_man, uint32_t gateway_man)
{
	out[GW_DGRAM_KIND] = kind;
	osmo_store32be_ext(mobile_man, out + GW_DGRAM_MOBILE_MAN, MOBITEX_MAN_BYTES);
	osmo_store32be_ext(gateway_man, out + GW_DGRAM_GATEWAY_MAN, MOBITEX_MAN_BYTES);
	return GW_DGRAM_RELAY_FIELDS;
}

static uint8_t gw_returned_kind(uint8_t kind, int traffic_state, int posack)
{
	return (uint8_t)(GW_RETURNED | kind | (posack ? GW_RETURNED_POSACK : 0)
			 | (traffic_state & GW_RETURNED_TS_MASK));
}

static void gw_to_server(uint32_t man, int mobile_port, int server_port, const uint8_t *data, int len)
{
	uint8_t out[GW_PACKET_MAX_BYTES];
	int pos;

	if (GW_DGRAM_UDP_PAYLOAD + len > (int)sizeof(out)) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: UDP of %d bytes from MAN=%06X too long for a datagram, dropped.\n",
		     len, man);
		return;
	}
	pos = gw_dgram_udp_write(out, GW_KIND_UDP, man, mobile_port, server_port);
	memcpy(out + pos, data, (size_t)len);
	gw_send(out, pos + len);
}

/* ---- datagrams from the server ---- */

/* A server datagram for a mobile that used raw IP last: back to it as a raw IPv4/UDP datagram
 * from the IP gateway MAN. A server port of 0 is the one the mobile sent to. */
static void gw_send_raw_ip(const struct gw_peer *peer, uint32_t man, int server_port, const uint8_t *data, int len)
{
	uint8_t payload[GW_PACKET_MAX_BYTES];
	uint8_t *datagram = payload + RAW_IP_DATAGRAM, *segment = datagram + IPV4_HEADER_BYTES;
	struct ipv4_header ip = {
		.ttl = GW_RAW_IP_TTL,
		.protocol = IPPROTO_UDP,
		.total_bytes = IPV4_HEADER_BYTES + UDP_HEADER_BYTES + len,
		.source = peer->server_ip,
		.destination = peer->mobile_ip,
	};
	struct udp_header udp = {
		.source_port = (uint16_t)(server_port ? server_port : peer->server_port),
		.destination_port = peer->mobile_port,
		.length = (uint16_t)(UDP_HEADER_BYTES + len),
		.checksum = UDP_CHECKSUM_NONE,
	};

	if (RAW_IP_DATAGRAM + ip.total_bytes > (int)sizeof(payload)) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: IP datagram of %d bytes for MAN=%06X too long for an MPAK, "
		     "dropped.\n", ip.total_bytes, man);
		return;
	}
	raw_ip_prefix_write(payload);
	ipv4_header_write(&ip, datagram);
	udp_header_write(&udp, segment);
	memcpy(segment + UDP_HEADER_BYTES, data, (size_t)len);
	gw_backlog_send(gw.ip_man, man, payload, RAW_IP_DATAGRAM + ip.total_bytes);
}

/* The server has the base return a mobile's HPDATA to the activation MAN to the mobile. */
static void gw_rx_hpdata_refused(const uint8_t *buf, int len)
{
	uint32_t man = osmo_load32be_ext_2(buf + GW_DGRAM_MOBILE_MAN, MOBITEX_MAN_BYTES);
	uint32_t to = osmo_load32be_ext_2(buf + GW_DGRAM_GATEWAY_MAN, MOBITEX_MAN_BYTES);
	int pos = GW_DGRAM_RELAY_FIELDS;
	int traffic_state = buf[pos++];

	if (to != gw.act_man) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: return of an MPAK to MAN=%06X refused, only the activation MAN's "
		     "are returned.\n", to);
		return;
	}
	mobitex_hpdata_return(man, to, traffic_state, buf + pos, len - pos);
}

/* HPDATA from the activation MAN to a mobile */
static void gw_rx_hpdata(const uint8_t *buf, int len)
{
	uint32_t man = osmo_load32be_ext_2(buf + GW_DGRAM_MOBILE_MAN, MOBITEX_MAN_BYTES);
	uint32_t from = osmo_load32be_ext_2(buf + GW_DGRAM_GATEWAY_MAN, MOBITEX_MAN_BYTES);
	const uint8_t *payload = buf + GW_DGRAM_RELAY_FIELDS;

	if (from != gw.act_man || len < GW_DGRAM_RELAY_FIELDS + MPAK_PSUB_HPDATA) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: HPDATA datagram from MAN=%06X (%d bytes), only the activation "
		     "MAN %06X is passed.\n", from, len, gw.act_man);
		return;
	}
	LOGP(DDSP, LOGL_INFO, "Gateway: HPDATA of %d bytes for MAN=%06X from MAN=%06X (HPID %d).\n",
	     len - GW_DGRAM_RELAY_FIELDS, man, from, payload[MPAK_PSUB_HPID]);
	gw_backlog_send(from, man, payload, len - GW_DGRAM_RELAY_FIELDS);
}

/* The ports of a CUDP header for a mobile: the short form for server port 0, else both ports */
static void gw_cudp_ports(struct cudp_header *cudp, int mobile_port, int server_port)
{
	if (!server_port) {
		cudp->flags = CUDP_SHORT;
		cudp->mobile_port = (uint16_t)mobile_port;
	} else {
		cudp->source_port = (uint16_t)server_port;
		cudp->destination_port = (uint16_t)mobile_port;
	}
}

/* UDP for a mobile: as CUDP, or as raw IP when the mobile used raw IP last */
static void gw_rx_udp(const uint8_t *buf, int len)
{
	uint8_t payload[CUDP_UDP_HEADER_BYTES + GW_PACKET_MAX_BYTES - GW_DGRAM_UDP_PAYLOAD];
	uint32_t man = osmo_load32be_ext_2(buf + GW_DGRAM_MOBILE_MAN, MOBITEX_MAN_BYTES);
	int mobile_port = osmo_load16be(buf + GW_DGRAM_MOBILE_PORT);
	int server_port = osmo_load16be(buf + GW_DGRAM_SERVER_PORT);
	const uint8_t *data = buf + GW_DGRAM_UDP_PAYLOAD;
	int data_len = len - GW_DGRAM_UDP_PAYLOAD;
	const struct gw_peer *peer = gw_peer(man, 0);
	struct cudp_header cudp = { 0 };
	int header_len;

	if (peer && peer->raw_ip) {
		LOGP(DDSP, LOGL_INFO, "Gateway: %d bytes for MAN=%06X as raw IP (from port %d).\n", data_len, man,
		     server_port);
		gw_send_raw_ip(peer, man, server_port, data, data_len);
		return;
	}
	gw_cudp_ports(&cudp, mobile_port, server_port);
	header_len = cudp_header_write(&cudp, payload);
	memcpy(payload + header_len, data, (size_t)data_len);
	LOGP(DDSP, LOGL_INFO, "Gateway: %d bytes for MAN=%06X port %d (from port %d).\n", data_len, man, mobile_port,
	     server_port);
	gw_backlog_send(gw.man, man, payload, header_len + data_len);
}

static int gw_read(struct osmo_fd *ofd, unsigned int what)
{
	uint8_t buf[GW_PACKET_MAX_BYTES];
	ssize_t received;
	int len;

	(void)what;
	received = recv(ofd->fd, buf, sizeof(buf), 0);
	if (received < GW_DGRAM_UDP_PAYLOAD) {
		if (received >= 0)
			LOGP(DDSP, LOGL_NOTICE, "Gateway: datagram of %d bytes from the server, too short.\n",
			     (int)received);
		return 0;
	}
	len = (int)received;
	switch (buf[GW_DGRAM_KIND]) {
	case GW_KIND_UDP:
		gw_rx_udp(buf, len);
		break;
	case GW_KIND_HPDATA:
		gw_rx_hpdata(buf, len);
		break;
	case GW_KIND_HPDATA_REFUSED:
		if (len >= GW_DGRAM_RELAY_FIELDS + 1 + MPAK_PSUB_HPDATA)
			gw_rx_hpdata_refused(buf, len);
		else
			LOGP(DDSP, LOGL_NOTICE, "Gateway: refusal of %d bytes from the server, too short.\n", len);
		break;
	default:
		LOGP(DDSP, LOGL_NOTICE, "Gateway: datagram of kind 0x%02X from the server, unknown, dropped.\n",
		     buf[GW_DGRAM_KIND]);
		break;
	}
	return 0;
}

int mobitex_gw_init(const char *server, const char *bind_addr, uint32_t man, uint32_t ip_man, uint32_t act_man)
{
	int rc = gw_socket_open("Gateway", server, bind_addr, &gw.server, &gw.server_len, &gw.ofd, gw_read);

	if (rc < 0)
		return rc;
	gw.man = man & GW_MAN_MASK;
	gw.ip_man = ip_man & GW_MAN_MASK;
	gw.act_man = act_man & GW_MAN_MASK;
	gw.open = 1;
	LOGP(DDSP, LOGL_NOTICE, "Gateway: MAN %06X (CUDP), %06X (raw IP) and %06X (activation) <-> server %s.\n",
	     gw.man, gw.ip_man, gw.act_man, server);
	return 0;
}

void mobitex_gw_exit(void)
{
	gw_backlog_free();	/* datagrams from the TUN device wait here also without a server */
	if (!gw.open)
		return;
	osmo_fd_unregister(&gw.ofd);
	close(gw.ofd.fd);
	gw.open = 0;
}

uint32_t mobitex_gw_man(void)
{
	return gw.open ? gw.man : MOBITEX_GW_NO_MAN;
}

uint32_t mobitex_gw_ip_man(void)
{
	if (gw.open)
		return gw.ip_man;
	return tun.open ? tun.ip_man : MOBITEX_GW_NO_MAN;
}

uint32_t mobitex_gw_act_man(void)
{
	return gw.open && gw.act_man ? gw.act_man : MOBITEX_GW_NO_MAN;
}

/* Is this MAN one the gateway sends from? */
int mobitex_gw_is_sender(uint32_t man)
{
	return (gw.open && (man == gw.man || man == gw.ip_man || (gw.act_man && man == gw.act_man)))
	    || mobitex_gw_is_term_man(man);
}

/* ---- uplinks to the server ---- */

/* The IPv4 header of a raw IP payload from a mobile, into ip. Returns 1 for an IPv4/UDP datagram;
 * any other is logged and dropped (0). */
static int gw_uplink_ip_read(uint32_t sender_man, const uint8_t *payload, int len, struct ipv4_header *ip)
{
	if (!raw_ip_is_ipv4(payload)) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: HPDATA from MAN=%06X to the IP gateway with HPID %d / %02X %02X, "
		     "not IPv4, dropped.\n", sender_man, payload[MPAK_PSUB_HPID], payload[RAW_IP_TYPE],
		     payload[RAW_IP_TYPE + 1]);
		return 0;
	}
	if (ipv4_header_read(payload + RAW_IP_DATAGRAM, len - RAW_IP_DATAGRAM, ip) < 0
	 || ip->total_bytes < ip->header_bytes + UDP_HEADER_BYTES) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: bad IPv4 datagram from MAN=%06X, dropped.\n", sender_man);
		return 0;
	}
	if (ip->protocol != IPPROTO_UDP) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: IP protocol %d from MAN=%06X, only UDP is passed.\n", ip->protocol,
		     sender_man);
		return 0;
	}
	return 1;
}

/* The mobile uses raw IP: the server's answers go to it so, from and to these addresses and ports */
static void gw_peer_raw_ip(uint32_t sender_man, const struct ipv4_header *ip, const struct udp_header *udp)
{
	struct gw_peer *peer = gw_peer(sender_man, 1);

	peer->raw_ip = 1;
	peer->mobile_ip = ip->source;
	peer->server_ip = ip->destination;
	peer->mobile_port = udp->source_port;
	peer->server_port = udp->destination_port;
}

static void gw_log_raw_ip(uint32_t sender_man, const struct ipv4_header *ip, const struct udp_header *udp,
			  int data_len)
{
	char source[INET_ADDRSTRLEN], destination[INET_ADDRSTRLEN];

	ipv4_text(ip->source, source, sizeof(source));
	ipv4_text(ip->destination, destination, sizeof(destination));
	LOGP(DDSP, LOGL_INFO, "Gateway: %d bytes raw IP/UDP from MAN=%06X %s:%d to %s:%d.\n", data_len, sender_man,
	     source, udp->source_port, destination, udp->destination_port);
}

/* An HPDATA MPAK's payload addressed to the IP gateway MAN: time, HPID 5, the type, IPv4.
 * Returns 1 when its UDP went to the server. */
int mobitex_gw_uplink_ip(uint32_t sender_man, const uint8_t *payload, int len)
{
	const uint8_t *datagram = payload + RAW_IP_DATAGRAM;
	struct ipv4_header ip;
	struct udp_header udp;
	int data_len;

	if (!gw.open || len < RAW_IP_DATAGRAM + IPV4_HEADER_BYTES + UDP_HEADER_BYTES)
		return 0;
	if (!gw_uplink_ip_read(sender_man, payload, len, &ip))
		return 0;
	udp_header_read(datagram + ip.header_bytes, &udp);
	gw_peer_raw_ip(sender_man, &ip, &udp);
	data_len = ip.total_bytes - ip.header_bytes - UDP_HEADER_BYTES;
	gw_log_raw_ip(sender_man, &ip, &udp, data_len);
	gw_to_server(sender_man, udp.source_port, udp.destination_port,
		     datagram + ip.header_bytes + UDP_HEADER_BYTES, data_len);
	return 1;
}

/* An ICMP echo request in a CUDP payload to the proxy address: the gateway answers it with the
 * request in the same form, the addresses swapped, ICMP type echo reply with a new checksum.
 * Returns 1 when it answered. */
static int gw_echo_reply(uint32_t sender_man, const struct cudp_header *cudp, const uint8_t *payload, int len)
{
	uint8_t reply[GW_PACKET_MAX_BYTES];
	uint8_t *icmp = reply + cudp->data_offset;
	int icmp_len = len - cudp->data_offset;

	if (len > (int)sizeof(reply)) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: echo request of %d bytes too long to answer, dropped.\n", len);
		return 0;
	}
	memcpy(reply, payload, (size_t)len);
	memset(reply, 0, MPAK_TIME_BYTES);
	if ((cudp->flags & (CUDP_SOURCE | CUDP_DESTINATION)) == (CUDP_SOURCE | CUDP_DESTINATION)) {
		osmo_store32be(cudp->destination, reply + cudp->source_offset);
		osmo_store32be(cudp->source, reply + cudp->source_offset + CUDP_ADDRESS_BYTES);
	}
	icmp[ICMP_TYPE] = ICMP_ECHOREPLY;
	osmo_store16be(0, icmp + ICMP_CHECKSUM);
	osmo_store16be(inet_checksum(icmp, icmp_len), icmp + ICMP_CHECKSUM);
	LOGP(DDSP, LOGL_INFO, "Gateway: ICMP echo request from MAN=%06X (flags 0x%02X, %d bytes), answered.\n",
	     sender_man, cudp->flags, icmp_len);
	gw_backlog_send(gw.man, sender_man, reply, len);
	return 1;
}

/* Is the complete CUDP payload an ICMP echo request? */
static int gw_is_echo_request(const struct cudp_header *cudp, const uint8_t *payload, int len)
{
	return cudp->protocol == IPPROTO_ICMP && cudp->data_offset + ICMP_HEADER_BYTES <= len
	    && payload[cudp->data_offset + ICMP_TYPE] == ICMP_ECHO;
}

/* A CUDP payload to the gateway MAN with another protocol than UDP: to the TUN device, else
 * dropped. Returns 1 when it went there. */
static int gw_uplink_other(uint32_t sender_man, const struct cudp_header *cudp, const uint8_t *payload, int len)
{
	if (mobitex_gw_tun_cudp(sender_man, gw.man, payload, len))
		return 1;
	LOGP(DDSP, LOGL_NOTICE, "Gateway: IP protocol %d from MAN=%06X, only UDP is passed (and pings answered).\n",
	     cudp->protocol, sender_man);
	return 0;
}

/* The server port of a UDP CUDP payload, 0 in the short form (the server's default); in the short
 * form the mobile's port becomes the source port */
static int gw_cudp_server_port(struct cudp_header *cudp)
{
	if (cudp->flags & CUDP_SHORT) {
		cudp->source_port = cudp->mobile_port;
		return 0;
	}
	return cudp->destination_port;
}

/* An HPDATA MPAK's payload (from its time octets) addressed to the gateway MAN: UDP goes to the
 * server, an echo request is answered, other protocols go to the TUN device. Returns 1 when it
 * went to one of them. */
int mobitex_gw_uplink(uint32_t sender_man, const uint8_t *payload, int len)
{
	struct cudp_header cudp = { .protocol = IPPROTO_UDP };
	int complete, server_port;

	if (!gw.open || len < CUDP_FIELDS)
		return 0;
	if (payload[CUDP_FLAGS] & CUDP_NOT_CUDP) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: HPDATA from MAN=%06X flags 0x%02X is not CUDP, dropped.\n",
		     sender_man, payload[CUDP_FLAGS]);
		return 0;
	}
	complete = cudp_header_read(payload, len, &cudp) == 0;
	if (complete && gw_is_echo_request(&cudp, payload, len))
		return gw_echo_reply(sender_man, &cudp, payload, len);
	if (cudp.protocol != IPPROTO_UDP)
		return gw_uplink_other(sender_man, &cudp, payload, len);
	if (!complete)
		return 0;
	server_port = gw_cudp_server_port(&cudp);
	gw_peer(sender_man, 1)->raw_ip = 0;
	LOGP(DDSP, LOGL_INFO, "Gateway: %d bytes from MAN=%06X port %d to the server (flags 0x%02X).\n",
	     len - cudp.data_offset, sender_man, cudp.source_port, cudp.flags);
	gw_to_server(sender_man, cudp.source_port, server_port, payload + cudp.data_offset, len - cudp.data_offset);
	return 1;
}

/* An HPDATA MPAK's payload (from its time octets) addressed to the activation MAN:
 * to the server as it is. Returns 1 when it went there. */
int mobitex_gw_uplink_hpdata(uint32_t sender_man, uint32_t dest_man, const uint8_t *payload, int len)
{
	uint8_t out[GW_PACKET_MAX_BYTES];
	int pos;

	if (!gw.open || len < MPAK_PSUB_HPDATA)
		return 0;
	if (GW_DGRAM_RELAY_FIELDS + len > (int)sizeof(out)) {
		LOGP(DDSP, LOGL_NOTICE, "Gateway: HPDATA of %d bytes from MAN=%06X too long for a datagram, dropped.\n",
		     len, sender_man);
		return 0;
	}
	pos = gw_dgram_relay_write(out, GW_KIND_HPDATA, sender_man, dest_man);
	memcpy(out + pos, payload, (size_t)len);
	LOGP(DDSP, LOGL_INFO, "Gateway: HPDATA of %d bytes from MAN=%06X to MAN=%06X (HPID %d) to the server.\n",
	     len, sender_man, dest_man, payload[MPAK_PSUB_HPID]);
	gw_send(out, pos + len);
	return 1;
}

/* ---- returns of our MPAKs ---- */

/* The length of a returned payload of len bytes that fits in room: cut to room, with a log line
 * starting with what, when it is longer */
static int gw_return_cut(const char *what, int len, int room)
{
	if (len <= room)
		return len;
	LOGP(DDSP, LOGL_NOTICE, "%s of %d bytes cut to %d.\n", what, len, room);
	return room;
}

/* The ports and the data of the UDP datagram in the raw IP payload of the IP gateway MAN, or NULL
 * for any other datagram (another protocol, a fragment, IP options) */
static const uint8_t *gw_return_raw_ip_ports(const uint8_t *payload, int payload_len, int *mobile_port,
					     int *server_port)
{
	const uint8_t *datagram = payload + RAW_IP_DATAGRAM;
	struct ipv4_header ip;
	struct udp_header udp;

	if (ipv4_header_read(datagram, payload_len - RAW_IP_DATAGRAM, &ip) < 0 || ip.protocol != IPPROTO_UDP
	 || ip.header_bytes != IPV4_HEADER_BYTES || (ip.fragment & IPV4_FRAGMENT_MASK)
	 || ip.total_bytes < IPV4_HEADER_BYTES + UDP_HEADER_BYTES)
		return NULL;
	udp_header_read(datagram + IPV4_HEADER_BYTES, &udp);
	*server_port = udp.source_port;
	*mobile_port = udp.destination_port;
	return datagram + IPV4_HEADER_BYTES + UDP_HEADER_BYTES;
}

/* The ports and the data of the return of a UDP datagram from the server: from the raw IP form
 * when the IP gateway MAN sent it, else from the short or the full CUDP form. Returns the data, or
 * NULL when the payload is no UDP datagram (an echo reply, a datagram from the TUN device of
 * another protocol or a fragment) or too short for its form. */
static const uint8_t *gw_return_udp_ports(const uint8_t *mpak, int len, uint32_t sender, int *mobile_port,
					  int *server_port)
{
	const uint8_t *payload = mpak + MPAK_HEADER_BYTES;
	int payload_len = len - MPAK_HEADER_BYTES;
	struct cudp_header cudp = { .protocol = IPPROTO_UDP };

	if (sender == gw.ip_man && payload[MPAK_PSUB_HPID] == HPID_RAW_IP)
		return gw_return_raw_ip_ports(payload, payload_len, mobile_port, server_port);
	if (cudp_header_read(payload, payload_len, &cudp) < 0 || cudp.protocol != IPPROTO_UDP
	 || (cudp.flags & (CUDP_NOT_CUDP | CUDP_ID_FRAGMENT)))
		return NULL;
	if (cudp.flags & CUDP_SHORT) {
		*mobile_port = cudp.mobile_port;
		*server_port = 0;
	} else {
		*server_port = cudp.source_port;
		*mobile_port = cudp.destination_port;
	}
	return payload + cudp.data_offset;
}

/* A datagram for the mobile was not delivered: what still waits for it is dropped. */
static void gw_backlog_drop_undelivered(uint32_t man)
{
	int dropped = gw_backlog_drop(man);

	if (dropped)
		LOGP(DDSP, LOGL_NOTICE, "Gateway: %d datagrams for MAN=%06X dropped, an earlier one was not "
		     "delivered.\n", dropped, man);
}

/* the return of an MPAK from a terminal gateway MAN, to its server */
static void gw_return_term(const uint8_t *mpak, int len, uint32_t sender, uint32_t man, int traffic_state, int posack)
{
	uint8_t out[GW_PACKET_MAX_BYTES];
	int pos = gw_dgram_relay_write(out, gw_returned_kind(GW_KIND_TERM, traffic_state, posack), man, sender);
	int payload_len = len - MPAK_HEADER_BYTES;

	out[pos++] = mpak[MPAK_CLASS_TYPE];
	payload_len = gw_return_cut("Terminal gateway: returned MPAK", payload_len, (int)sizeof(out) - pos);
	memcpy(out + pos, mpak + MPAK_HEADER_BYTES, (size_t)payload_len);
	term_send(out, pos + payload_len);
	LOGP(DDSP, LOGL_INFO, "Terminal gateway: returned MPAK for MAN=%06X (traffic state %d%s) to the server.\n",
	     man, traffic_state, posack ? ", positive acknowledgement" : "");
}

/* the return of an HPDATA MPAK from the activation MAN */
static void gw_return_hpdata(const uint8_t *mpak, int len, uint32_t sender, uint32_t man, int traffic_state,
			     int posack)
{
	uint8_t out[GW_PACKET_MAX_BYTES];
	int pos = gw_dgram_relay_write(out, gw_returned_kind(GW_KIND_HPDATA, traffic_state, posack), man, sender);
	int payload_len = len - MPAK_HEADER_BYTES;

	payload_len = gw_return_cut("Gateway: returned HPDATA", payload_len, (int)sizeof(out) - pos);
	memcpy(out + pos, mpak + MPAK_HEADER_BYTES, (size_t)payload_len);
	gw_send(out, pos + payload_len);
	LOGP(DDSP, LOGL_INFO, "Gateway: returned HPDATA for MAN=%06X from MAN=%06X (traffic state %d%s) to the "
	     "server.\n", man, sender, traffic_state, posack ? ", positive acknowledgement" : "");
}

/* the return of a UDP datagram from the server, sent as raw IP, in the short or in the full CUDP
 * form; when it was not delivered, what still waits for that mobile is dropped */
static void gw_return_udp(const uint8_t *mpak, int len, uint32_t sender, uint32_t man, int traffic_state, int posack)
{
	uint8_t out[GW_PACKET_MAX_BYTES];
	const uint8_t *data;
	int mobile_port, server_port, data_len, pos;

	data = gw_return_udp_ports(mpak, len, sender, &mobile_port, &server_port);
	if (!data) {
		LOGP(DDSP, LOGL_INFO, "Gateway: returned MPAK for MAN=%06X from MAN=%06X is no UDP of the server, "
		     "not passed on.\n", man, sender);
		if (!posack && traffic_state != MPAK_TS_IN_MAIL)
			gw_backlog_drop_undelivered(man);
		return;
	}
	data_len = gw_return_cut("Gateway: returned UDP", (int)(mpak + len - data),
				 (int)sizeof(out) - GW_DGRAM_UDP_PAYLOAD);
	pos = gw_dgram_udp_write(out, gw_returned_kind(GW_KIND_UDP, traffic_state, posack), man, mobile_port,
				 server_port);
	memcpy(out + pos, data, (size_t)data_len);
	gw_send(out, pos + data_len);
	LOGP(DDSP, LOGL_INFO, "Gateway: returned datagram for MAN=%06X port %d (traffic state %d%s) to the server.\n",
	     man, mobile_port, traffic_state, posack ? ", positive acknowledgement" : "");
	if (posack || traffic_state == MPAK_TS_IN_MAIL)
		return;
	gw_backlog_drop_undelivered(man);
}

/* An MPAK of ours to a mobile came back from the network (MASC/MPAK: not delivered, a copy put in
 * the mailbox, or a positive acknowledgement): the server that sent it gets a return datagram.
 * mpak: the MPAK header and payload as we sent it. */
void mobitex_gw_returned(const uint8_t *mpak, int len, int traffic_state, int posack)
{
	uint32_t sender, man;

	if (len < MPAK_HEADER_BYTES + MPAK_PSUB_HPDATA)
		return;
	sender = osmo_load32be_ext_2(mpak + MPAK_SENDER, MOBITEX_MAN_BYTES);
	man = osmo_load32be_ext_2(mpak + MPAK_ADDRESSEE, MOBITEX_MAN_BYTES);
	if (mobitex_gw_is_term_man(sender)) {
		gw_return_term(mpak, len, sender, man, traffic_state, posack);
		return;
	}
	if (!gw.open)
		return;
	if (sender == gw.act_man) {
		gw_return_hpdata(mpak, len, sender, man, traffic_state, posack);
		return;
	}
	if (len < MPAK_HEADER_BYTES + CUDP_SHORT_HEADER_BYTES)
		return;
	gw_return_udp(mpak, len, sender, man, traffic_state, posack);
}

/* ---- the terminal gateway (--gateway-term) ---- */

/* Is this one of the terminal gateway's MANs? */
int mobitex_gw_is_term_man(uint32_t man)
{
	int i;

	for (i = 0; term.open && i < term.mans; i++)
		if (term.man[i] == man)
			return 1;
	return 0;
}

/* An MPAK addressed to a terminal gateway MAN (class/type octet, payload from the time octets):
 * to its server. Returns 1 when it went there. */
int mobitex_gw_term_uplink(uint32_t sender_man, uint32_t dest_man, uint8_t class_type, const uint8_t *payload, int len)
{
	uint8_t out[GW_PACKET_MAX_BYTES];
	int pos;

	if (!term.open || len < MPAK_TIME_BYTES)
		return 0;
	if (GW_DGRAM_RELAY_FIELDS + 1 + len > (int)sizeof(out)) {
		LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: MPAK of %d bytes from MAN=%06X too long for a datagram, "
		     "dropped.\n", len, sender_man);
		return 0;
	}
	pos = gw_dgram_relay_write(out, GW_KIND_TERM, sender_man, dest_man);
	out[pos++] = class_type;
	memcpy(out + pos, payload, (size_t)len);
	LOGP(DDSP, LOGL_INFO, "Terminal gateway: MPAK (class/type 0x%02X) of %d bytes from MAN=%06X to the server.\n",
	     class_type, len, sender_man);
	term_send(out, pos + len);
	return 1;
}

/* The server refuses an MPAK a mobile sent to the terminal gateway MAN other: back to the mobile
 * with the traffic state and the class/type of the datagram */
static void term_rx_refused(const uint8_t *buf, int len, uint32_t man, uint32_t other)
{
	int pos = GW_DGRAM_RELAY_FIELDS;
	int traffic_state = buf[pos++];
	uint8_t class_type = buf[pos++];

	mobitex_mpak_return(man, other, class_type, traffic_state, buf + pos, len - pos);
}

/* A datagram from the terminal gateway's server: an MPAK for a mobile, or the refusal of one of
 * its MPAKs. */
static void term_rx(const uint8_t *buf, int len)
{
	uint32_t man = osmo_load32be_ext_2(buf + GW_DGRAM_MOBILE_MAN, MOBITEX_MAN_BYTES);
	uint32_t other = osmo_load32be_ext_2(buf + GW_DGRAM_GATEWAY_MAN, MOBITEX_MAN_BYTES);
	int pos = GW_DGRAM_RELAY_FIELDS;

	if (!mobitex_gw_is_term_man(other)) {
		LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: datagram from MAN %06X, which is none of the terminal "
		     "gateway's.\n", other);
		return;
	}
	if (buf[GW_DGRAM_KIND] == GW_KIND_TERM_REFUSED) {
		if (len >= pos + 2 + MPAK_TIME_BYTES)
			term_rx_refused(buf, len, man, other);
		else
			LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: refusal of %d bytes from the server, too short.\n",
			     len);
		return;
	}
	if (buf[GW_DGRAM_KIND] != GW_KIND_TERM) {
		LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: unknown datagram 0x%02X from the server.\n",
		     buf[GW_DGRAM_KIND]);
		return;
	}
	LOGP(DDSP, LOGL_INFO, "Terminal gateway: MPAK (class/type 0x%02X) of %d bytes for MAN=%06X.\n", buf[pos],
	     len - pos - 1, man);
	gw_backlog_put(other, man, buf[pos], buf + pos + 1, len - pos - 1);
	mobitex_gw_drain();
}

static int term_read(struct osmo_fd *ofd, unsigned int what)
{
	uint8_t buf[GW_PACKET_MAX_BYTES];
	ssize_t received;

	(void)what;
	received = recv(ofd->fd, buf, sizeof(buf), 0);
	if (received < GW_DGRAM_RELAY_FIELDS + 1 + MPAK_TIME_BYTES) {
		if (received >= 0)
			LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: datagram of %d bytes from the server, too short.\n",
			     (int)received);
		return 0;
	}
	term_rx(buf, (int)received);
	return 0;
}

int mobitex_gw_term_init(const char *server, const uint32_t *mans, int n)
{
	static const uint8_t hello = GW_KIND_TERM_HELLO;
	int rc = gw_socket_open("Terminal gateway", server, NULL, &term.server, &term.server_len, &term.ofd, term_read);

	if (rc < 0)
		return rc;
	for (term.mans = 0; term.mans < n && term.mans < TERM_MANS; term.mans++) {
		term.man[term.mans] = mans[term.mans] & GW_MAN_MASK;
		LOGP(DDSP, LOGL_NOTICE, "Terminal gateway: MAN %06X <-> server %s.\n", term.man[term.mans], server);
	}
	term.open = 1;
	/* the server learns where we are and can send to mobiles before any has sent to it */
	term_send(&hello, sizeof(hello));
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

/* ---- IP routing through a TUN device (--gateway-tun) ----
 *
 * IP a mobile sends that is not for the server goes to the host's TUN device as whole IPv4
 * datagrams, and what the host routes to 10/8 through the device goes to the mobile whose MAN is
 * in the destination's low 24 bits. The device must exist and the user must be allowed to open
 * it; an MTU of 512 keeps each datagram in one MPAK. */

static void tun_write(uint32_t sender, const struct ipv4_header *ip, const uint8_t *datagram)
{
	char destination[INET_ADDRSTRLEN];

	ipv4_text(ip->destination, destination, sizeof(destination));
	LOGP(DDSP, LOGL_INFO, "Gateway: IP protocol %d, %d bytes from MAN=%06X to %s, to the host.\n",
	     ip->protocol, ip->total_bytes, sender, destination);
	if (write(tun.ofd.fd, datagram, (size_t)ip->total_bytes) < 0)
		LOGP(DDSP, LOGL_NOTICE, "Gateway: write to the TUN device failed (%s).\n", strerror(errno));
}

/* A raw IP datagram from a mobile (payload from its time octets: time, HPID 5, the type, IPv4).
 * Returns 1 when it went to the host. UDP to the CTP port stays with the server. */
int mobitex_gw_tun_raw(uint32_t sender, const uint8_t *payload, int len)
{
	const uint8_t *datagram = payload + RAW_IP_DATAGRAM;
	struct ipv4_header ip;

	if (!tun.open || len < RAW_IP_DATAGRAM + IPV4_HEADER_BYTES || !raw_ip_is_ipv4(payload))
		return 0;
	if (ipv4_header_read(datagram, len - RAW_IP_DATAGRAM, &ip) < 0)
		return 0;
	if (ip.protocol == IPPROTO_UDP && ip.total_bytes >= ip.header_bytes + UDP_HEADER_BYTES
	 && osmo_load16be(datagram + ip.header_bytes + UDP_DESTINATION_PORT) == CTP_PORT && gw.open)
		return 0;
	tun_write(sender, &ip, datagram);
	return 1;
}

static void tun_log_fields(uint32_t sender, const struct cudp_header *cudp)
{
	uint8_t version_ihl = cudp->version_ihl;

	if (tun.logged_fields++ >= TUN_FIELD_LOGS)
		return;
	if ((version_ihl >> IPV4_VERSION_SHIFT) != IPV4_VERSION)
		version_ihl = IPV4_VERSION << IPV4_VERSION_SHIFT | IPV4_HEADER_BYTES / IPV4_IHL_UNIT_BYTES;
	LOGP(DDSP, LOGL_INFO, "Gateway: CUDP flags 0x%02X from MAN=%06X: version/TOS/TTL %02X %02X %02X, "
	     "id/fragment %04X %04X, protocol %d.\n", cudp->flags, sender, version_ihl, cudp->tos, cudp->ttl, cudp->id,
	     cudp->fragment, cudp->protocol);
}

/* Whether a decoded CUDP header to the MAN dest has a form a mobile builds: the short form alone, or
 * field flags only, each with a field that differs from the default it replaces (a version octet
 * with header length 5), and the destination address only with the version octet and with dest in
 * its low 24 bits. */
static int cudp_form_valid(const struct cudp_header *cudp, uint32_t dest)
{
	uint8_t flags = cudp->flags;

	if (flags == CUDP_SHORT)
		return 1;
	if (!flags || (flags & ~CUDP_FIELD_FLAGS))
		return 0;
	if ((flags & CUDP_VERSION_TOS_TTL)
	 && (cudp->version_ihl == (IPV4_VERSION << IPV4_VERSION_SHIFT | IPV4_HEADER_BYTES / IPV4_IHL_UNIT_BYTES)
	  || (cudp->version_ihl & IPV4_IHL_MASK) != IPV4_HEADER_BYTES / IPV4_IHL_UNIT_BYTES))
		return 0;
	if ((flags & CUDP_ID_FRAGMENT) && !cudp->fragment)
		return 0;
	if ((flags & CUDP_PROTOCOL) && cudp->protocol == IPPROTO_UDP)
		return 0;
	if ((flags & CUDP_SOURCE) && ipv4_in_net10(cudp->source))
		return 0;
	if (flags & CUDP_DESTINATION)
		return (flags & CUDP_VERSION_TOS_TTL) && !ipv4_in_net10(cudp->destination)
		    && (cudp->destination & GW_MAN_MASK) == dest;
	return 1;
}

/* A CUDP payload (from the time octets) from a mobile to a MAN that is not a subscriber: to the
 * host as IPv4, header length 5. Fields the payload does not carry are TTL 64, no fragment, UDP,
 * the source and destination in 10/8 with the sender's and the addressee's MAN, and in the short
 * form the CTP port as the destination port. Returns 1 when it went there. */
int mobitex_gw_tun_cudp(uint32_t sender, uint32_t dest, const uint8_t *payload, int len)
{
	uint8_t datagram[GW_PACKET_MAX_BYTES];
	struct cudp_header cudp = {
		.version_ihl = IPV4_VERSION << IPV4_VERSION_SHIFT | IPV4_HEADER_BYTES / IPV4_IHL_UNIT_BYTES,
		.ttl = TUN_DEFAULT_TTL,
		.protocol = IPPROTO_UDP,
		.source = IPV4_NET10 | sender,
		.destination = IPV4_NET10 | dest,
		.destination_port = CTP_PORT,
	};
	struct ipv4_header ip;
	int data_len, segment_len;

	if (!tun.open || len < CUDP_FIELDS)
		return 0;
	if (cudp_header_read(payload, len, &cudp) < 0 || !cudp_form_valid(&cudp, dest))
		return 0;
	if (cudp.flags & CUDP_SHORT)
		cudp.source_port = cudp.mobile_port;
	else
		tun_log_fields(sender, &cudp);
	data_len = len - cudp.data_offset;
	segment_len = (cudp.protocol == IPPROTO_UDP ? UDP_HEADER_BYTES : 0) + data_len;
	if (IPV4_HEADER_BYTES + segment_len > (int)sizeof(datagram))
		return 0;
	ip = (struct ipv4_header) {
		.tos = cudp.tos,
		.ttl = cudp.ttl,
		.protocol = cudp.protocol,
		.total_bytes = IPV4_HEADER_BYTES + segment_len,
		.id = cudp.id,
		.fragment = cudp.fragment,
		.source = cudp.source,
		.destination = cudp.destination,
	};
	ipv4_header_write(&ip, datagram);
	memcpy(datagram + ip.total_bytes - data_len, payload + cudp.data_offset, (size_t)data_len);
	if (cudp.protocol == IPPROTO_UDP) {
		struct udp_header udp = {
			.source_port = cudp.source_port,
			.destination_port = cudp.destination_port,
			.length = (uint16_t)segment_len,
		};

		udp_header_write(&udp, datagram + IPV4_HEADER_BYTES);
		udp_checksum_set(&ip, datagram + IPV4_HEADER_BYTES, segment_len);
	}
	tun_write(sender, &ip, datagram);
	return 1;
}

/* An HPDATA payload (from the time stamp) from the host on its way to a mobile */
struct tun_dgram {
	uint32_t	sender;
	uint32_t	man;
	const uint8_t	*payload;
	int		len;
};

/* Whether two HPDATA payloads of len bytes carry the same datagram. The time stamps are not
 * compared, and in a raw IP datagram that is not a fragment neither are the identification and the
 * header checksum: the host gives a segment it sends again a new identification. */
static int tun_same_payload(const uint8_t *one, const uint8_t *other, int len)
{
	const uint8_t *ip_one = one + RAW_IP_DATAGRAM, *ip_other = other + RAW_IP_DATAGRAM;

	if (len < RAW_IP_DATAGRAM + IPV4_HEADER_BYTES || !raw_ip_is_ipv4(one)
	 || (osmo_load16be(ip_one + IPV4_FRAGMENT) & IPV4_FRAGMENT_MASK))
		return !memcmp(one + MPAK_TIME_BYTES, other + MPAK_TIME_BYTES, (size_t)(len - MPAK_TIME_BYTES));
	return !memcmp(one + MPAK_TIME_BYTES, other + MPAK_TIME_BYTES, RAW_IP_DATAGRAM - MPAK_TIME_BYTES + IPV4_ID)
	    && !memcmp(ip_one + IPV4_FRAGMENT, ip_other + IPV4_FRAGMENT, IPV4_CHECKSUM - IPV4_FRAGMENT)
	    && !memcmp(ip_one + IPV4_SOURCE, ip_other + IPV4_SOURCE, (size_t)(len - RAW_IP_DATAGRAM - IPV4_SOURCE));
}

/* Whether a queued MPAK (header and payload) carries the datagram arg */
static int tun_same_mpak(const uint8_t *mpak, int len, const void *arg)
{
	const struct tun_dgram *dgram = arg;

	return len == MPAK_HEADER_BYTES + dgram->len && mpak[MPAK_CLASS_TYPE] == CT_HPDATA
	    && osmo_load32be_ext_2(mpak + MPAK_SENDER, MOBITEX_MAN_BYTES) == dgram->sender
	    && osmo_load32be_ext_2(mpak + MPAK_ADDRESSEE, MOBITEX_MAN_BYTES) == dgram->man
	    && tun_same_payload(mpak + MPAK_HEADER_BYTES, dgram->payload, dgram->len);
}

/* Whether the same datagram for the mobile still waits in the gateway or at the base, or is being
 * sent to it and not yet acknowledged */
static int tun_waiting(const struct tun_dgram *dgram)
{
	const struct gw_item *item;

	for (item = gw.backlog; item; item = item->next) {
		if (item->man == dgram->man && item->sender == dgram->sender && item->class_type == CT_HPDATA
		 && item->len == dgram->len && tun_same_payload(item->payload, dgram->payload, dgram->len))
			return 1;
	}
	return mobitex_mpak_waiting(dgram->man, tun_same_mpak, dgram);
}

static const char *tun_protocol_name(uint8_t protocol, char *text, size_t size)
{
	switch (protocol) {
	case IPPROTO_TCP:
		return "TCP";
	case IPPROTO_UDP:
		return "UDP";
	case IPPROTO_ICMP:
		return "ICMP";
	default:
		snprintf(text, size, "IP protocol %d", protocol);
		return text;
	}
}

/* Queue a datagram from the host for a mobile, in the form named by form, unless the same datagram
 * still waits for it or is being sent to it: that copy reaches the mobile anyway. */
static void tun_put(const struct ipv4_header *ip, const char *form, uint32_t sender, uint32_t man,
		    const uint8_t *payload, int len)
{
	const struct tun_dgram dgram = { .sender = sender, .man = man, .payload = payload, .len = len };
	char source[INET_ADDRSTRLEN], protocol[sizeof("IP protocol 255")];

	if (tun_waiting(&dgram)) {
		LOGP(DDSP, LOGL_INFO, "Gateway: %s packet to MAN=%06X (%s, %d bytes) identical to one still queued, "
		     "not sent again.\n", tun_protocol_name(ip->protocol, protocol, sizeof(protocol)), man, form,
		     ip->total_bytes);
		return;
	}
	ipv4_text(ip->source, source, sizeof(source));
	LOGP(DDSP, LOGL_INFO, "Gateway: IP protocol %d, %d bytes from the host (%s) for MAN=%06X as %s.\n",
	     ip->protocol, ip->total_bytes, source, man, form);
	gw_backlog_send(sender, man, payload, len);
}

/* A datagram from the host from a source in 10/8: to the mobile as CUDP from the source's MAN; the
 * mobile rebuilds both addresses from the MANs. */
static void tun_rx_cudp(const struct ipv4_header *ip, const uint8_t *datagram, uint32_t man)
{
	uint8_t payload[CUDP_UDP_HEADER_BYTES + GW_PACKET_MAX_BYTES];
	struct cudp_header cudp = { 0 };
	const uint8_t *data = datagram + ip->header_bytes;
	int data_len = ip->total_bytes - ip->header_bytes, header_len;
	int fragmented = (ip->fragment & IPV4_FRAGMENT_MASK) != 0;

	if (ip->protocol == IPPROTO_UDP && ip->header_bytes == IPV4_HEADER_BYTES && !fragmented
	 && data_len >= UDP_HEADER_BYTES) {
		struct udp_header udp;

		udp_header_read(data, &udp);
		cudp.source_port = udp.source_port;
		cudp.destination_port = udp.destination_port;
		data += UDP_HEADER_BYTES;
		data_len -= UDP_HEADER_BYTES;
	} else {
		cudp.flags = CUDP_PROTOCOL | (fragmented ? CUDP_ID_FRAGMENT : 0);
		cudp.id = ip->id;
		cudp.fragment = ip->fragment;
		cudp.protocol = ip->protocol;
	}
	header_len = cudp_header_write(&cudp, payload);
	memcpy(payload + header_len, data, (size_t)data_len);
	tun_put(ip, "CUDP", ip->source & GW_MAN_MASK, man, payload, header_len + data_len);
}

/* A datagram from the host from any other source: to the mobile as raw IP from the IP gateway
 * MAN. */
static void tun_rx_raw(const struct ipv4_header *ip, const uint8_t *datagram, uint32_t man)
{
	uint8_t payload[RAW_IP_DATAGRAM + GW_PACKET_MAX_BYTES];

	raw_ip_prefix_write(payload);
	memcpy(payload + RAW_IP_DATAGRAM, datagram, (size_t)ip->total_bytes);
	tun_put(ip, "raw IP", tun.ip_man, man, payload, RAW_IP_DATAGRAM + ip->total_bytes);
}

/* A datagram the host routed into the TUN device: to its mobile. */
static int tun_read(struct osmo_fd *ofd, unsigned int what)
{
	uint8_t datagram[GW_PACKET_MAX_BYTES];
	struct ipv4_header ip;
	ssize_t received;
	uint32_t man;

	(void)what;
	received = read(ofd->fd, datagram, sizeof(datagram));
	if (received < 0 || ipv4_header_read(datagram, (int)received, &ip) < 0)
		return 0;
	man = ip.destination & GW_MAN_MASK;
	if (!ipv4_in_net10(ip.destination) || !man)
		return 0;
	if (ipv4_in_net10(ip.source) && (ip.source & GW_MAN_MASK))
		tun_rx_cudp(&ip, datagram, man);
	else
		tun_rx_raw(&ip, datagram, man);
	return 0;
}

/* Opens the TUN device name, its name as attached in ifr. Returns its file descriptor, or a
 * negative error (logged). */
static int tun_open(const char *name, struct ifreq *ifr)
{
	int fd = open("/dev/net/tun", O_RDWR);

	if (fd < 0) {
		int err = errno;

		LOGP(DDSP, LOGL_ERROR, "Gateway: cannot open /dev/net/tun (%s).\n", strerror(err));
		return -err;
	}
	memset(ifr, 0, sizeof(*ifr));
	ifr->ifr_flags = IFF_TUN | IFF_NO_PI;
	strncpy(ifr->ifr_name, name, IFNAMSIZ - 1);
	if (ioctl(fd, TUNSETIFF, ifr) < 0) {
		LOGP(DDSP, LOGL_ERROR, "Gateway: cannot attach to TUN device '%s' (%s). Create it first: "
		     "sudo ip tuntap add dev %s mode tun user $USER\n", name, strerror(errno), name);
		close(fd);
		return -EIO;
	}
	return fd;
}

int mobitex_gw_tun_init(const char *name, uint32_t ip_man)
{
	struct ifreq ifr;
	int fd;

	fd = tun_open(name, &ifr);
	if (fd < 0)
		return fd;
	osmo_fd_setup(&tun.ofd, fd, OSMO_FD_READ, tun_read, NULL, 0);
	if (osmo_fd_register(&tun.ofd) < 0) {
		close(fd);
		return -EIO;
	}
	tun.ip_man = ip_man & GW_MAN_MASK;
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
