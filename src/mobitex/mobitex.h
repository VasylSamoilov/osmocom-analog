#ifndef MOBITEX_H
#define MOBITEX_H

#include <stdint.h>
#include <time.h>
#include "../libmobile/sender.h"
#include "../libmobile/afc.h"
#include "../libfsk/gmsk.h"

/* Units */
#define MOBITEX_MS_PER_S	1000.0
#define MOBITEX_S_PER_MINUTE	60

/* The hourly TIME waits for the MPAKs queued at the base at most this long (s) */
#define MOBITEX_TIME_WAIT_MAX_S		300.0

/* The uplink slack is this many mean deviations of the measured answer time */
#define MOBITEX_LINK_SLACK_PER_DEV	3.0

/* ---- Protocol Constants ---- */

/* Bit sync patterns, 16 bits */
#define MOBITEX_BITSYNC_BASE    0xCCCC  /* Base station -> mobile */
#define MOBITEX_BITSYNC_MOBILE  0x3333  /* Mobile -> base station */

/* The bit rate (baud), and the highest modulating frequency the radio passes (Hz) */
#define MOBITEX_BAUD                8000
#define MOBITEX_MAX_MODULATION_HZ   8000.0

/* GMSK: the Gaussian filter's 3 dB bandwidth is 2.4 kHz, BT 0.3 at 8000 bit/s (Mobitex radio
 * interface: non-coherent GMSK, a long run of 0s or 1s at 2 kHz deviation) */
#define MOBITEX_GMSK_BT             0.3

/* Block coding as the MX909A GMSK modem datasheet (MX-COM, doc 20480134.005, section 4.5)
 * specifies it for Mobitex data blocks; each was checked against it:
 *   FEC: a 4-bit code per byte, the H matrix rows below (its example: 0x2C -> 1000);
 *   CRC: g(x) = x^16 + x^12 + x^5 + 1 (CRC-CCITT, X.25): register all 1s, each byte from its
 *        least significant bit, the result inverted. The shift-register form below gives exactly
 *        that value (checked on random blocks);
 *   interleaving: the 20 12-bit words column by column (bit 7 of byte 0 first);
 *   scrambler: a 9-bit register, stages 5 and 9 fed back (period 511), restarted at the first
 *        data block of each frame; the frame head is neither interleaved nor scrambled. */

/* FEC (12,8) Hamming matrix constants */
#define MOBITEX_FEC_H3  0xEC
#define MOBITEX_FEC_H2  0xD3
#define MOBITEX_FEC_H1  0xBA
#define MOBITEX_FEC_H0  0x75

/* CRC-16 of a data block's 18 bytes, computed bit by bit in a shift register. The start values
 * are chosen so the result equals the X.25 FCS below. */
#define MOBITEX_CRC_POLY    0x0811
#define MOBITEX_CRC_SR_INIT 0xF8E7
#define MOBITEX_CRC_CR_INIT 0x2A5D
#define MOBITEX_CRC_SR_TOP  0x8000	/* the highest bit of the shift register */
/* The same CRC for any number of bytes (the X.25 FCS), each byte taken least significant bit
 * first. The register starts with all ones and the result is inverted. */
#define MOBITEX_CRC_X25_INIT	0xFFFF
#define MOBITEX_CRC_X25_POLY	0x8408	/* x^16 + x^12 + x^5 + 1, with its bits in reverse order */

/* Scrambler parameters */
#define MOBITEX_SCRAMBLER_INIT  0x1E  /* 9-bit LFSR initial value: the output starts with nine 1s */
#define MOBITEX_SCRAMBLER_TAP1  4     /* Bit position 5 (0-indexed = 4) */
#define MOBITEX_SCRAMBLER_TAP2  8     /* Bit position 9 (0-indexed = 8) */

/* Data block dimensions */
#define MOBITEX_BLOCK_BYTES     20    /* Bytes per block (after FEC) */
#define MOBITEX_BLOCK_BITS      240   /* Bits per block (20 x 12) */
#define MOBITEX_DATA_BYTES      18    /* User data bytes per block */
#define MOBITEX_CRC_BYTES       2     /* CRC bytes per block */
#define MOBITEX_FEC_BITS        12    /* Bits per FEC codeword */
#define MOBITEX_FEC_PARITY_BITS 4     /* a codeword is the data byte followed by 4 parity bits */
#define MOBITEX_CODEWORDS       20    /* codewords per block: 18 data bytes, then 2 CRC bytes */
/* The short block of an extended battery saving short ACK (SBF_ACK): 4 data bytes and a
 * 2-byte CRC, coded and interleaved like a data block. */
#define MOBITEX_SHORT_DATA_BYTES 4
#define MOBITEX_SHORT_CODEWORDS  (MOBITEX_SHORT_DATA_BYTES + MOBITEX_CRC_BYTES)
#define MOBITEX_SHORT_BITS       (MOBITEX_SHORT_CODEWORDS * MOBITEX_FEC_BITS)
/* The most data blocks in a frame, and the most an access request asks for. A 512-byte datagram
 * in one MPAK needs 30. */
#define MOBITEX_MAX_BLOCKS      32
/* The data bytes of the longest frame: link control, MPAK header and payload. */
#define MOBITEX_FRAME_DATA_BYTES (MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES)
#define MOBITEX_MAX_FEC_ERRORS  10    /* Max FEC errors before block discard */

/* The frame header carries the base ID (6 bits), the area ID (6 bits) and the control flags
 * (4 bits) in two bytes. Each byte has its 4 parity bits; both bytes are sent first, then
 * both parities. */
#define MOBITEX_HEADER_BITS     24    /* 2 control bytes x 12 FEC bits */
#define MOBITEX_BASE_ID_BITS    6
#define MOBITEX_AREA_ID_BITS    6
#define MOBITEX_CFLAGS_BITS     4
#define MOBITEX_BITSYNC_BITS    16
#define MOBITEX_FRSYNC_BITS     16
#define MOBITEX_FRSYNC_COUNT    18    /* number of known frame sync words, one per network ID */
/* The frame sync word sent when the receiver takes any word (frame sync index -1): 0xB433 */
#define MOBITEX_FRSYNC_DEFAULT  1

/* Control flags of the frame header. Bit 0 on the uplink: a short block (SBF_ACK) may follow
 * the header instead of data blocks; on the downlink: no data blocks follow and the free cycle
 * is withdrawn. Bit 1 in both directions: no data blocks follow; a mobile also counts these
 * headers before it accepts a channel. Bit 2 on the downlink: the frame opens the free cycle;
 * data blocks follow. */
#define MOBITEX_CFLAGS_SHORT_BLOCK  0x01
#define MOBITEX_CFLAGS_HEADER_ONLY  0x02
#define MOBITEX_CFLAGS_FREE_CYCLE   0x04

/* What the receiver does with the next bit (mobitex_t fsk_rx_state) */
enum mobitex_rx_state {
	MOBITEX_RX_HUNT = 0,	/* searching for the bit sync and frame sync */
	MOBITEX_RX_HEADER,	/* collecting the frame header */
	MOBITEX_RX_BLOCKS,	/* collecting the data blocks */
};

/* ---- Enums ---- */

/* Frame types, link control byte 3 bits 4-0, numbered as in "Mobitex security issues" (2008),
 * table 1; the access grant 0x09 is also seen on air. The names are Swedish abbreviations
 * (Tal = voice, Larm = alarm). */
enum mobitex_frametype {
	MOBITEX_FT_MRM  = 0x01,  /* Message data (MPAK); byte 3 bit 7 RE: the receiver answers ACK/NACK/REB */
	MOBITEX_FT_ACK  = 0x02,  /* Acknowledgement, byte 4 = the seq of the MRM (or 0 to an AKT) */
	MOBITEX_FT_NACK = 0x03,  /* Negative acknowledgement: the whole MRM again */
	MOBITEX_FT_REB  = 0x04,  /* Repeat request: bytes 6-9 the bad-block bitmap, big endian, bit 31 - i = block i */
	MOBITEX_FT_RES  = 0x05,  /* Repeated blocks: primary block, then the asked blocks in ascending order */
	MOBITEX_FT_ABD  = 0x06,  /* Access request, data (Accessbegäran Data); byte 4 = blocks wanted, byte 6 = attempt */
	MOBITEX_FT_ABT  = 0x07,  /* Access request, voice (Tal) */
	MOBITEX_FT_ABL  = 0x08,  /* Access request, alarm/emergency traffic (Larm) */
	MOBITEX_FT_ATD  = 0x09,  /* Access granted, data (Accesstillstånd Data): the mobile sends its MRM at once */
	MOBITEX_FT_ATT  = 0x0A,  /* Access granted, voice */
	MOBITEX_FT_ATL  = 0x0B,  /* Access granted, alarm (Larm): the grant to an ABL */
	MOBITEX_FT_BKD  = 0x0C,  /* Channel change order, data */
	MOBITEX_FT_BKT  = 0x0D,  /* Channel change order, voice */
	MOBITEX_FT_FRI  = 0x0E,  /* Free: opens the free cycle (random access slots) */
	MOBITEX_FT_SVP  = 0x0F,  /* Sweep: byte 6 = sweep type 1..6 (struct mobitex_sweep) */
	MOBITEX_FT_TST  = 0x10,  /* Silence order (channel reservation): withdraws the free cycle */
	MOBITEX_FT_AKT  = 0x11,  /* Activity check (test): the mobile answers with an ACK, seq 0 */
	MOBITEX_FT_NAT  = 0x12,  /* Access not granted, voice */
	MOBITEX_FT_BBT  = 0x13,  /* Change base station, voice */
};

/* A MAN (Mobitex Access Number, a subscriber's address) is 3 bytes long, most significant byte
 * first (MIS L4922). */
#define MOBITEX_MAN_BYTES	3

/* The link control: the first 6 bytes of the first block of a frame. On the downlink the MAN is
 * the addressee's own or group MAN, or 000000 in a frame for every mobile; on the uplink it is
 * the sending mobile's own MAN. */
#define MOBITEX_LC_BYTES	6
enum mobitex_link_control_offset {
	MOBITEX_LC_MAN		= 0,	/* the MAN, 3 bytes */
	MOBITEX_LC_TYPE		= 3,	/* the frame type and one bit of the last block's length */
	MOBITEX_LC_SEQ		= 4,	/* the sequence number and the rest of that length */
	MOBITEX_LC_BLOCKS	= 5,	/* the number of blocks in the frame */
};

/* Byte 3 holds the frame type in its low 5 bits. Bit 5 is the highest bit of the number of
 * bytes used in the last block. Bit 7 asks the receiver to answer with ACK, NACK or REB. Bit 6
 * is set in every FRI on air; its meaning is not known. A mobile takes an FRI without bit 5 as
 * header only. */
#define MOBITEX_LC_TYPE_MASK		0x1F
#define MOBITEX_LC_BYTES_LAST_HIGH	0x20
#define MOBITEX_LC_FRI_FLAG		0x40
#define MOBITEX_LC_RESPONSE_REQUIRED	0x80

/* Byte 4 holds the sequence number in its low 4 bits and the lower 4 bits of the number of
 * bytes used in the last block in its high 4 bits. Sequence numbers run from 1 to 14. */
#define MOBITEX_LC_NIBBLE_BITS		4
#define MOBITEX_LC_NIBBLE_MASK		0x0F
#define MOBITEX_LC_SEQ_MAX		14
/* Sequence number 15 marks an unnumbered MRM, which is never taken as a repeat */
#define MOBITEX_LC_SEQ_UNNUMBERED	15

/* In a frame for every mobile (SVP, FRI, TST), byte 4 holds instead a priority in its top 3
 * bits and a mask length in its low 5 bits. Priority 0 with the mask length 24 addresses every
 * mobile; a mobile drops a sweep with other values. */
#define MOBITEX_LC_MASK_ALL		24

/* In an access request (ABD, ABL), byte 4 holds instead the number of blocks the mobile wants to
 * send, and byte 6 counts its attempts from 0. */
#define MOBITEX_ABD_BLOCKS		MOBITEX_LC_SEQ
#define MOBITEX_ABD_ATTEMPT		6

/* In a repeat request (REB), bytes 6 to 9 hold the bad-block bitmap, big endian: bit 31 - i is
 * set when block i is to be sent again. */
#define MOBITEX_REB_BITMAP		6
/* The bit of block 0 in that bitmap; block i has this bit shifted right by i */
#define MOBITEX_REB_BLOCK0		0x80000000U

/* A channel change order (BKD), as a mobile reads it: a flags word in bytes 6 and 7; with the
 * uplink flag the uplink
 * channel number is in bytes 8 and 9 and the downlink channel is MOBITEX_DUPLEX_CHANNELS above
 * it; with the downlink flag the downlink channel number is in bytes 10 and 11 and the uplink
 * channel is that far below it. Byte 12 says how long the mobile stays on the channel, in units
 * of 100 ticks. */
enum mobitex_bkd_offset {
	MOBITEX_BKD_FLAGS		= 6,
	MOBITEX_BKD_UPLINK		= 8,
	MOBITEX_BKD_DOWNLINK		= 10,
	MOBITEX_BKD_DURATION		= 12,
};
#define MOBITEX_BKD_FLAG_UPLINK		0x0008
#define MOBITEX_BKD_FLAG_DOWNLINK	0x0010
/* The distance between the uplink and the downlink channel number of a channel pair */
#define MOBITEX_DUPLEX_CHANNELS		3120

/* The short ACK (SBF_ACK) of the extended battery saving protocol (MASC 7.2.7), the 4 bytes of a
 * short block. Its layout is inferred, not taken from a specification (docs/mobitex 14 A.4): the
 * mobile's MAN, then a byte with the tag in its high 4 bits and the sequence number of the
 * acknowledged MRM in its low 4 bits. */
#define MOBITEX_SBF_ACK_MAN		0
#define MOBITEX_SBF_ACK_SEQ		3
#define MOBITEX_SBF_ACK_TAG		0x20
#define MOBITEX_SBF_ACK_TAG_MASK	0xF0

/* The MPAK header (MIS octets 1-8): the sender's and the addressee's MAN, the flags byte and the
 * class and type byte. In a frame it follows the link control. The payload of an HPDATA or a
 * text MPAK starts with a 3-byte time stamp. */
#define MPAK_HEADER_BYTES	8
#define MPAK_TIME_BYTES		3
/* The longest MPAK that fits into one frame, its longest payload, and the longest text of a text
 * MPAK, which follows the time stamp */
#define MOBITEX_MPAK_MAX_BYTES	(MOBITEX_FRAME_DATA_BYTES - MOBITEX_LC_BYTES)
#define MPAK_PAYLOAD_MAX_BYTES	(MOBITEX_MPAK_MAX_BYTES - MPAK_HEADER_BYTES)
#define MOBITEX_TEXT_MAX_BYTES	(MPAK_PAYLOAD_MAX_BYTES - MPAK_TIME_BYTES)
/* The time stamp counts minutes of local time from 1985-01-01 00:00, which is this many seconds
 * after 1970-01-01 00:00 */
#define MOBITEX_TIME_EPOCH_S	473385600
/* Room for a time stamp shown as a date by mobitex_time_text() */
#define MOBITEX_TIME_TEXT_BYTES	20
enum mobitex_mpak_header_offset {
	MPAK_SENDER		= 0,	/* the sender's MAN, 3 bytes */
	MPAK_ADDRESSEE		= 3,	/* the addressee's MAN, 3 bytes */
	MPAK_FLAGS		= 6,	/* the traffic state and the flags below */
	MPAK_CLASS_TYPE		= 7,	/* the packet class, the external flag and the packet type */
};

/* The same fields by their position in the first block of a frame. */
enum mobitex_mpak_offset {
	MOBITEX_MPAK_SENDER	= MOBITEX_LC_BYTES + MPAK_SENDER,
	MOBITEX_MPAK_ADDRESSEE	= MOBITEX_LC_BYTES + MPAK_ADDRESSEE,
	MOBITEX_MPAK_FLAGS	= MOBITEX_LC_BYTES + MPAK_FLAGS,
	MOBITEX_MPAK_CLASS_TYPE	= MOBITEX_LC_BYTES + MPAK_CLASS_TYPE,
	/* the higher protocol ID; only an HPDATA packet has one, after its time stamp */
	MOBITEX_MPAK_HPID	= MOBITEX_LC_BYTES + MPAK_HEADER_BYTES + MPAK_TIME_BYTES,
};

/* The flags byte: the traffic state in the top 3 bits, then one bit per flag. */
#define MPAK_TRAFFIC_STATE_SHIFT	5
#define MPAK_TRAFFIC_STATE_MASK		0x07
/* Flag meanings as the MASC Guide (p.123) gives them: */
#define MPAK_FLAG_RESERVE		0x10	/* RESERV_F: reserved, always 0 */
#define MPAK_FLAG_UNKNOWN		0x08	/* UNKNOWN_F: the subscriber is not here */
#define MPAK_FLAG_SENDLIST		0x04	/* SENDLIST_F: an address list is included */
#define MPAK_FLAG_POSACK		0x02	/* POSACK_F: a positive acknowledgement is requested */
#define MPAK_FLAG_MAILBOX		0x01	/* MAILBOX_F: the message may be placed in the network mailbox */

/* The class/type byte: the packet class in the top 2 bits, the external flag, then the
 * packet type in the low 5 bits. */
#define MPAK_CLASS_SHIFT		6
#define MPAK_CLASS_MASK			0x03
#define MPAK_FLAG_EXTERN		0x20	/* EXTERN_F: external traffic (MASC Guide p.126) */
#define MPAK_TYPE_MASK			0x1F

/* MPAK classes (MIS octet 8, bits 7-6) */
enum mobitex_mpak_class {
	MPAK_CLASS_PSUBCOM  = 0,
	MPAK_CLASS_1        = 1,
	MPAK_CLASS_2        = 2,
	MPAK_CLASS_DTESERV  = 3,
};

/* MPAK traffic states (MIS octet 7, bits 7-5): set by the network when it
 * returns an MPAK to its sender (MASC/MPAK Traffic Handling Principles) */
enum mobitex_traffic_state {
	MPAK_TS_OK          = 0,  /* No problems during switching */
	MPAK_TS_FROM_MAIL   = 1,  /* Message comes from network mailbox */
	MPAK_TS_IN_MAIL     = 2,  /* Placed in network mailbox */
	MPAK_TS_NO_TRANSFER = 3,  /* Addressee cannot be reached */
	MPAK_TS_ILLEGAL     = 4,  /* Could not be switched by network */
	MPAK_TS_CONGEST     = 5,  /* Network congested */
	MPAK_TS_ERROR       = 6,  /* Technical error in network */
	MPAK_TS_BUSY        = 7,  /* Destination busy (voice traffic; not in the MIS state list) */
};

/* PSUBCOM packet types (MIS octet 8, bits 4-0, class 0) */
enum mobitex_psubcom_type {
	MPAK_PSUB_TEXT      = 1,  /* Text message */
	MPAK_PSUB_DATA      = 2,  /* Data message */
	MPAK_PSUB_STATUS    = 3,  /* Status message */
	MPAK_PSUB_HPDATA    = 4,  /* Data with Higher Protocol ID */
	MPAK_PSUB_EXTPAK    = 1,  /* External packet (EXTERN_F=1) */
};

/* DTESERV packet types (MIS octet 8, bits 4-0, class 3), with the MIS pages that define them */
enum mobitex_dteserv_type {
	MPAK_DTE_LOGINREQ   = 1,   /* MIS 8:31 */
	MPAK_DTE_LOGINGRA   = 2,   /* MIS 8:34 */
	MPAK_DTE_LOGINREF   = 3,   /* MIS 8:36 */
	MPAK_DTE_LOGOUT     = 4,   /* MIS 8:38 */
	MPAK_DTE_LOGOUTORD  = 5,   /* MIS 8:40 */
	MPAK_DTE_BORN       = 6,   /* MIS 8:42 */
	MPAK_DTE_ACTIVE     = 7,   /* MIS 8:45 */
	MPAK_DTE_INACTIVE   = 8,
	MPAK_DTE_DIE        = 9,
	MPAK_DTE_LIVE       = 10,
	MPAK_DTE_ROAMORD    = 11,  /* MIS 8:53 */
	MPAK_DTE_ROAM       = 12,  /* MIS 8:54 */
	MPAK_DTE_GROUPLIST  = 15,  /* MIS 8:56 */
	MPAK_DTE_FLEXREQ    = 16,  /* MIS 8:58 */
	MPAK_DTE_FLEXLIST   = 17,  /* MIS 8:60 */
	MPAK_DTE_INFOREQ    = 18,  /* MIS 8:62 */
	MPAK_DTE_INFO       = 19,  /* MIS 8:63 */
	MPAK_DTE_TIME       = 20,  /* MIS 8:67 */
	MPAK_DTE_AREALIST   = 21,  /* MIS 8:69 */
	MPAK_DTE_ESNREQ     = 22,  /* MIS 8:72 */
	MPAK_DTE_ESNINFO    = 23,  /* MIS 8:73 */
	MPAK_DTE_MODE       = 24,  /* MIS 8:75 */
	MPAK_DTE_APPOPTS    = 30,  /* MIS 8:77 */
	MPAK_DTE_LOWPOWER   = 31,  /* LOWPOWER (MASC 5.3.24), see below */
};
#define MPAK_TYPE_COUNT		32	/* packet types 0 to 31 in each class */

/* LOWPOWER (class/type byte 0xDF), of the extended battery saving protocol, stands for ACTIVE,
 * BORN, ESNINFO, INFO, MODE or ROAM. Its flags byte holds instead the mode or SKIPNUM in the top
 * 3 bits and, in the low 5 bits, the type it stands for. */
#define MPAK_LOWPOWER_MODE_SHIFT	5
#define MPAK_LOWPOWER_TYPE_MASK		0x1F
/* SSS (MIS 8:80): 0 to 4 battery saving with SKIPNUM 1, 2, 4, 8 or 16 (2 to the power SSS), 7
 * normal, 5 and 6 spare */
#define MPAK_LOWPOWER_SSS_BATTERY_MAX	4
#define MPAK_LOWPOWER_SSS_NORMAL	7
/* Room for mobitex_lowpower_text() */
#define MOBITEX_LOWPOWER_TEXT_BYTES	80
/* Room for mobitex_dteserv_text(): a list of up to 255 MANs, or a payload of up to 562 bytes as
 * hex */
#define MOBITEX_DTESERV_TEXT_BYTES	4096

/* Byte positions in the payload of a DTESERV MPAK, by type. LOGINREQ, LOGINGRA, LOGINREF and
 * LOGOUTORD start with the subscription MAN; LOGINREQ has an 8-byte password after it. LOGOUT
 * carries the terminal MAN, its sender being the subscription (MIS 8:38).
 * GROUPLIST and FLEXLIST are a count byte and that many MANs. TIME is 3
 * bytes. MODE is one byte, 0 normal, 1 battery saving. BORN, ACTIVE, ROAM and ESN INFO carry the
 * coded ESN, 4 bytes. AREALIST (MIS 8:69) is a 64-bit bitmap of the valid area IDs, the first
 * byte holding areas 63 to 56 from bit 7 down and the last byte areas 7 to 0, then a command
 * byte that says how the terminal treats the areas not valid. */
/* The AREALIST command byte; the other values are not defined */
#define MPAK_AREALIST_CMD_NOT_USED	0	/* areas not valid must not be used */
#define MPAK_AREALIST_CMD_OTHER_FEE	1	/* areas not valid may be used, charged at a different fee */
/* APPLICATION OPTIONS (MIS 8:77-8:78, L17367-17460, and L11389-11460), sent by a fixed terminal
 * or host group to the network: one option byte. Bit 0 set asks the network to put the mobile
 * location code instead of the time into the time stamp field of the PSUBCOM MPAKs it delivers;
 * clear, the default, keeps the time. The location code has bit 7 of its first byte clear, an
 * operator ID in bits 6 to 1 and the entry node in the 17 bits after. Bits 1 to 7 of the option
 * byte are reserved and sent as 0. */
#define MPAK_APPOPTS_LOCATION_CODE	0x01
#define MPAK_APPOPTS_RESERVED_MASK	0xFE
#define MPAK_DTE_APPOPTS_BYTES		(MPAK_DTE_AT_APPOPTS + 1)
/* The MODE MPAK's byte (MIS 8:75); 2 to 255 are reserved */
#define MPAK_MODE_NORMAL	0
#define MPAK_MODE_BATTERY	1
/* INFO (MIS 8:63-8:66, L16752-16920), the terminal's answer to INFOREQ, 36 to 38 payload bytes:
 * the number of personal subscription MANs, room for 7 MANs of which that many are used
 * (L16809-16831), then 14 bytes of technical information (L16852-16872): whether the terminal can
 * generate connections, receive connections and present text (0 no, 1 yes), whether it is partially
 * active in the network and has a supervision signal loop (0 no), the terminal type (TTI), the
 * working method, the output power in watts, the receive to transmit switch time in milliseconds,
 * the frequency band information (FBI), the priority (1 to 4), 2 spare bytes of 0 and the channel
 * class. Channel class 5 adds the duplex spacing as a channel difference in 2 bytes; class 4 adds
 * nothing (L16891-16915). */
#define MPAK_INFO_MAN_SLOTS		7
#define MPAK_INFO_DUPLEX_SPACING_BYTES	2
#define MPAK_INFO_WORKING_DUPLEX	1	/* one duplex frequency pair */
#define MPAK_INFO_WORKING_SIMPLEX	2	/* two-frequency simplex */
#define MPAK_INFO_CLASS_INDEPENDENT	4	/* independent receive and transmit channels */
#define MPAK_INFO_CLASS_DUPLEX		5	/* fixed duplex spacing */

enum mobitex_dteserv_offset {
	MPAK_DTE_AT_SUB_MAN		= 0,
	MPAK_DTE_AT_PASSWORD		= 3,
	MPAK_DTE_AT_TERMINAL_MAN	= 0,
	MPAK_DTE_AT_LIST_COUNT		= 0,
	MPAK_DTE_AT_LIST_MANS		= 1,
	MPAK_DTE_AT_TIME		= 0,
	MPAK_DTE_AT_MODE		= 0,
	MPAK_DTE_AT_APPOPTS		= 0,
	MPAK_DTE_AT_AREA_BITMAP		= 0,
	MPAK_DTE_AT_AREA_COMMAND	= 8,
	MPAK_DTE_AT_ESN			= 0,
	MPAK_DTE_AT_INFO_MAN_COUNT	= 0,	/* MPAK octet 9 */
	MPAK_DTE_AT_INFO_MANS		= 1,
	MPAK_DTE_AT_INFO_GENERATE	= 22,	/* MPAK octet 31 */
	MPAK_DTE_AT_INFO_RECEIVE	= 23,
	MPAK_DTE_AT_INFO_TEXT		= 24,
	MPAK_DTE_AT_INFO_PARTIAL	= 25,
	MPAK_DTE_AT_INFO_SUPERVISION	= 26,
	MPAK_DTE_AT_INFO_TTI		= 27,
	MPAK_DTE_AT_INFO_WORKING	= 28,
	MPAK_DTE_AT_INFO_POWER		= 29,
	MPAK_DTE_AT_INFO_SWITCH_TIME	= 30,
	MPAK_DTE_AT_INFO_FBI		= 31,
	MPAK_DTE_AT_INFO_PRIORITY	= 32,
	MPAK_DTE_AT_INFO_SPARE		= 33,
	MPAK_DTE_AT_INFO_CHANNEL_CLASS	= 35,	/* MPAK octet 44 */
	MPAK_DTE_AT_INFO_DUPLEX_SPACING	= 36,	/* MPAK octets 45 and 46, channel class 5 only */
};
#define MPAK_DTE_PASSWORD_BYTES		8
/* A FLEXLIST has room for this many subscription MANs; the unused ones are 0 (MIS 8:60, 30 octets) */
#define MPAK_FLEXLIST_SLOTS		7
/* The fixed part of INFO, up to and with the channel class */
#define MPAK_DTE_INFO_BYTES		(MPAK_DTE_AT_INFO_CHANNEL_CLASS + 1)

/* The payload of a PSUBCOM MPAK starts with the 3-byte time stamp. A STATUS MPAK then has its
 * status code, an HPDATA MPAK its higher protocol ID and then the data. */
#define MPAK_PSUB_STATUS_CODE		MPAK_TIME_BYTES
#define MPAK_PSUB_HPID			MPAK_TIME_BYTES
#define MPAK_PSUB_HPDATA		(MPAK_TIME_BYTES + 1)

/* The address list of a PSUBCOM MPAK with SENDLIST_F set (MIS 7:15 and 7:24, text lines 12880-12913
 * and 13251-13279; MASC Guide p.127, lines 6217-6235): octets 9 to 30, between the MPAK header and
 * the type-dependent part, which then starts at octet 31. It holds the number of valid addressees,
 * then 7 fields of 3 bytes, each the MAN of an addressee; unused fields are zero. The list is 22
 * bytes long whatever the number of addressees. */
#define MPAK_SENDLIST_BYTES		22
#define MPAK_SENDLIST_MAX_ADDRESSEES	7
#define MPAK_SENDLIST_COUNT		0
#define MPAK_SENDLIST_MANS		1

/* The ESN (electronic serial number) as a terminal sends it: the top 14 bits plain, the low 18
 * bits as two 9-bit halves, each rotated left and then XORed with 0x2AAAA. The upper half is
 * rotated by 3 plus bits 25-24 of the ESN, the lower half by 4 plus bits 19-18. A terminal shows
 * the ESN as three numbers: bits 31-24, bits 23-18 and bits 17-0. */
#define MOBITEX_ESN_CODED_MASK		0x3FFFF
#define MOBITEX_ESN_CODED_XOR		0x2AAAA
#define MOBITEX_ESN_HALF_BITS		9
#define MOBITEX_ESN_HALF_MASK		0x1FF
#define MOBITEX_ESN_ROTATE_MASK		0x03
#define MOBITEX_ESN_HIGH_ROTATE_SHIFT	24
#define MOBITEX_ESN_HIGH_ROTATE_BASE	3
#define MOBITEX_ESN_LOW_ROTATE_SHIFT	18
#define MOBITEX_ESN_LOW_ROTATE_BASE	4
#define MOBITEX_ESN_FIRST_SHIFT		24
#define MOBITEX_ESN_SECOND_SHIFT	18
#define MOBITEX_ESN_SECOND_MASK		0x3F
#define MOBITEX_ESN_BYTES		4

/* ---- Structs ---- */

/* Frame header (extracted from 24-bit over-the-air header) */
typedef struct mobitex_frame_header {
	uint8_t  base_id;       /* 6-bit Base ID */
	uint8_t  area_id;       /* 6-bit Area ID */
	uint8_t  cflags;        /* 4-bit Control Flags */
} mobitex_frame_header_t;

/* Link control (bytes 0-5 of the primary block, layout above) */
typedef struct mobitex_link_control {
	uint32_t man;           /* 24-bit MAN (bytes 0-2): downlink the addressee, uplink the sender's own MAN */
	uint8_t  frame_id;      /* 5-bit frame type (byte 3 bits 4-0) */
	uint8_t  seq_num;       /* 4-bit sequence number (byte 4 bits 3-0) */
	uint8_t  block_length;  /* number of blocks (byte 5) */
	uint8_t  bytes_last;    /* 5-bit bytes in the last block, 1..18 (byte 3 bit 5 = bit 4, byte 4 bits 7-4 = bits 3-0) */
} mobitex_link_control_t;

/* MPAK header (stream bytes 6-13 = MPAK bytes 0-7, and the HPID at stream byte 17) */
typedef struct mobitex_mpak_header {
	uint32_t sender_man;    /* 24-bit Sender MAN (bytes 6-8) */
	uint32_t dest_man;      /* 24-bit addressee MAN (bytes 9-11) */
	uint8_t  traffic_state; /* 3-bit Traffic State (octet 7, bits 7-5) */
	uint8_t  mailbox_f;     /* MAILBOX_F (octet 7, bit 0) */
	uint8_t  posack_f;      /* POSACK_F (octet 7, bit 1) */
	uint8_t  sendlist_f;    /* SENDLIST_F (octet 7, bit 2): a list of addressees follows */
	uint8_t  unknown_f;     /* UNKNOWN_F (octet 7, bit 3) */
	uint8_t  reserve_f;     /* Reserve flag (octet 7, bit 4) */
	uint8_t  extern_f;      /* EXTERN_F (octet 8, bit 5) */
	uint8_t  mpak_type;     /* 5-bit MPAK Type (octet 8, bits 0-4) */
	uint8_t  mpak_class;    /* 2-bit MPAK Class (octet 8, bits 7-6) */
	uint8_t  hpid;          /* 8-bit Higher Protocol ID (stream byte 17 = MPAK byte 11, HPDATA only) */
} mobitex_mpak_header_t;

/* A sweep (SVP) frame: the link control (MAN 000000, priority 0, mask length 24), the sweep type
 * in byte 6, then the parameters of that type. Mobiles in normal mode take SVP1 and SVP2, mobiles
 * in battery saving mode SVP3, SVP4 and SVP6, both SVP5. */
enum mobitex_sweep_type {
	MOBITEX_SVP1 = 1,	/* link and roaming parameters, normal mode */
	MOBITEX_SVP2,		/* channel order, normal mode */
	MOBITEX_SVP3,		/* link and roaming parameters and channel list, battery saving mode */
	MOBITEX_SVP4,		/* channel order, battery saving mode */
	MOBITEX_SVP5,		/* poll of inactive mobiles */
	MOBITEX_SVP6,		/* battery saving parameters and traffic list */
};

/* Byte positions in the first block of a sweep */
enum mobitex_svp_offset {
	MOBITEX_SVP_TYPE		= 6,	/* the sweep type, 1 to 6 */
	/* SVP1 and SVP3: the link and roaming parameters */
	MOBITEX_SVP_TXPOW		= 7,	/* power reduction of the mobile's transmitter (dB) */
	MOBITEX_SVP_RSSI_PROC		= 8,	/* signal measurement: 1 continuous, 0 per frame */
	MOBITEX_SVP_RSSI_PERIOD		= 9,	/* period of the roaming algorithm (x 20 ms) */
	MOBITEX_SVP_TIME_TO_NEXT	= 10,	/* as SVP6 byte 8 */
	MOBITEX_SVP_MAX_REP		= 11,	/* the mobile's attempts at an MRM or access request */
	MOBITEX_SVP_BASEST		= 12,	/* meaning not known */
	MOBITEX_SVP_SCAN_TIME		= 13,	/* scan of the other channels (x 100 ms) */
	MOBITEX_SVP_BAD_BASE		= 14,	/* lowest usable signal of this base (dBuV) */
	MOBITEX_SVP_GOOD_BASE		= 15,	/* signal good enough to stay (dBuV) */
	MOBITEX_SVP_BETTER_BASE		= 16,	/* how much stronger another base must be to roam (dB) */
	MOBITEX_SVP_REVISION_INFO	= 17,	/* REVISION INFO: 1 or more turns on the extended
						 * battery saving protocol (short ACKs, LOWPOWER MPAKs) */
	/* SVP2 and SVP4: a channel order, taken only by an activated mobile */
	MOBITEX_SVP_ORDER		= 7,	/* the command, MOBITEX_SVP_ORDER_* */
	MOBITEX_SVP_UPFREQ		= 8,	/* the uplink channel number, 2 bytes */
	MOBITEX_SVP_DOFREQ		= 10,	/* the downlink channel number, 2 bytes */
	/* SVP5: the poll of mobiles the network has made inactive; a listed mobile answers ACTIVE
	 * (MIS table 4.6, MASC 7.2.10) */
	MOBITEX_SVP5_LIST		= 7,	/* 1: one MAN, in block 1; more: the number of list
						 * blocks of 6 MANs each, sorted descending */
	/* SVP6: the battery saving parameters (MIS 24:104) and the traffic list, the MANs with
	 * downlink traffic waiting, in the blocks after the first */
	MOBITEX_SVP6_CYCLE_TIME		= 7,	/* time between two SVP6 (x 250 ms) */
	MOBITEX_SVP6_TIME_TO_NEXT	= 8,	/* from this SVP6 to the next wake-up (x 250 ms) */
	MOBITEX_SVP6_TRANSACTION_TIME	= 9,	/* how long a listed mobile stays awake (x 250 ms) */
	MOBITEX_SVP6_EVAL_CURRENT	= 10,	/* evaluation of the current channel (s) */
	MOBITEX_SVP6_EVAL_OTHERS	= 11,	/* evaluation of the other channels (RSSI periods) */
	MOBITEX_SVP6_LIST_LENGTH	= 12,	/* the traffic list's length, in blocks or in MANs */
	MOBITEX_SVP6_NUM		= 13,	/* deep sleep inhibit in the high 4 bits, the SVP6
						 * counter SVP6NUM (MASC 7.2) in the low 4 */
	/* SVP5 and SVP6 */
	MOBITEX_SVP_ADDRESSED		= 14,	/* 4 bytes, big endian: bit n is set when a listed
						 * MAN modulo 31 is n; a mobile drops the sweep
						 * unless the bit of its own or a group MAN is set */
};
#define MOBITEX_SVP_ADDRESSED_MOD	31
#define MOBITEX_SVP6_G7			0x80000000u	/* ADDRESSED bit 31: traffic for the
							 * All Terminals group */
#define MOBITEX_SVP6_NUM_MASK		0x0F
#define MOBITEX_SVP6_INHIBIT_SHIFT	4
/* Channel order commands: go to the channel, back to the normal channel, set or clear the
 * access channel. */
#define MOBITEX_SVP_ORDER_GO		1
#define MOBITEX_SVP_ORDER_BACK		3
#define MOBITEX_SVP_ORDER_SET		4
#define MOBITEX_SVP_ORDER_CLEAR		5
/* The SVP3 channel list, in the blocks after the first: the number of entries in byte 0, the
 * entries from byte 2, each the uplink and the downlink channel number of 2 bytes. Entry 0 is
 * this base's channel. A mobile reads the list only when every block of the frame is good, and
 * scans those downlink channels first. */
#define MOBITEX_SVP3_LIST_COUNT		0
#define MOBITEX_SVP3_LIST_ENTRIES	2
#define MOBITEX_SVP3_ENTRY_BYTES	4
#define MOBITEX_SVP3_ENTRY_DOWN		2	/* the downlink channel's position in an entry */
#define MOBITEX_SVP3_NEIGHBOURS		30	/* the most channels listed after our own */
#define MOBITEX_SVP3_LIST_MAX		31	/* the most entries a mobile reads */
/* The unit of the SVP6 times CYCLE_TIME, TIME_TO_NEXT and TRANSACTION_TIME (s) */
#define MOBITEX_SVP6_TIME_UNIT_S	0.25
/* MAN lists (SVP5, SVP6): 6 MANs of 3 bytes in each block after the first. */
#define MOBITEX_SVP_LIST_MANS		(MOBITEX_DATA_BYTES / MOBITEX_MAN_BYTES)
/* The longest sweep: the first block and the longest SVP3 channel list. */
#define MOBITEX_SVP_MAX_BLOCKS		(1 + (MOBITEX_SVP3_LIST_ENTRIES + (1 + MOBITEX_SVP3_NEIGHBOURS) \
					      * MOBITEX_SVP3_ENTRY_BYTES + MOBITEX_DATA_BYTES - 1) / MOBITEX_DATA_BYTES)

/* An FRI frame opens the free cycle, the slots in which mobiles may send without a grant. Byte
 * positions in its first block, after the link control: */
enum mobitex_fri_offset {
	MOBITEX_FRI_RAND_SLOTS		= 6,	/* the slots a mobile draws its random slot from */
	MOBITEX_FRI_FREE_SLOTS		= 7,	/* the slots of the free cycle */
	MOBITEX_FRI_MAX_ACCESS		= 8,	/* the most blocks of an MRM sent without an access request */
	MOBITEX_FRI_SLOT_LENGTH		= 9,	/* in units of MOBITEX_SLOT_UNIT_MS */
	MOBITEX_FRI_MAX_SPEECH		= 10,	/* the most blocks of a line connection request sent
						 * without an access request (MASC L4027) */
	MOBITEX_FRI_TIMEOUT		= 11,	/* access timeout (s) */
	MOBITEX_FRI_PRIO		= 12,	/* the priority group */
	MOBITEX_FRI_REVISION_INFO	= 17,	/* as SVP byte 17 */
};
/* A slot length unit: 32 bits at 8000 bit/s. */
#define MOBITEX_SLOT_UNIT_MS		4.0

/* The parameters of the last SVP and FRI received (mobile mode). */
typedef struct mobitex_sweep {
	uint8_t  type;          /* Sweep type (1-6) */
	uint8_t  channels;      /* Entries of the last SVP1/SVP3 channel list, the current channel first */
	int      has_channel_list;

	/* SVP1/SVP3 byte 11, and FRI parameters (bytes 6-11 of the FRI) */
	uint8_t  max_rep;       /* SVP1/SVP3 byte 11 MAX_REP: the mobile's MRM/ABD attempts */
	uint8_t  slot_length;   /* FRI byte 9: slot length (units of 32/bitrate = 4 ms) */
	uint8_t  free_slots;    /* FRI byte 7: FREE_SLOTS */
	uint8_t  rand_slots;    /* FRI byte 6: slots the mobile draws its random slot from */
	uint8_t  max_access;    /* FRI byte 8: max blocks in an MRM without access request */
	uint8_t  max_speech;    /* FRI byte 10: max blocks in a line connection request without access request */
	uint8_t  timeout;       /* FRI byte 11: access timeout in seconds */
	uint8_t  txpow;         /* SVP1/SVP3 byte 7: TX power reduction (0-255 dB below nominal) */

	/* SVP1/SVP3 roaming parameters (MIS <SVP1> source, PA01 command) */
	uint8_t  rssi_proc;     /* RSSI measurement method: 0=FRAME, 1=Continuous */
	uint8_t  rssi_period;   /* Roaming algorithm time (0-255 × 20ms) */
	uint8_t  scan_time;     /* Scan time for surrounding channels (0-255 × 100ms) */
	uint8_t  bad_base;      /* Lowest usable signal from current base (dBµV) */
	uint8_t  good_base;     /* Acceptable signal threshold (dBµV) */
	uint8_t  better_base;   /* Signal improvement threshold for roaming (dB) */
	/* (SVP1/SVP3 byte 10 TIME_TO_NEXT, byte 12 BASEST, byte 17 are logged, not kept) */

	/* SVP6 parameters (battery saving) */
	uint8_t  cycle_time;        /* byte 7: Time between operated states (0-255 × 250ms) */
	uint8_t  time_to_next;      /* byte 8: Time from SVP6 to next operating state (0-255 × 250ms) */
	uint8_t  transaction_time;  /* Time in operating state after ACK (0-255 × 250ms) */
	uint8_t  eval_current;      /* Time to evaluate current channel (0-255 sec) */
	uint8_t  eval_others;       /* Time to evaluate other channels (0-255 RSSI periods) */
	uint8_t  deep_sleep_inhibit; /* Deep sleep inhibit count (0-15 SVP6 frames) */

	/* SVP2/SVP4 channel info */
	uint16_t upfreq;        /* Uplink channel number */
	uint16_t dofreq;        /* Downlink channel number */
} mobitex_sweep_t;

/* Mobile mode: the attempts at an access request before the message is dropped */
#define MOBITEX_ACCESS_MAX_RETRIES 3

/* Outgoing message of the mobile mode (sent after an access request and its
 * grant; the base mode queues MPAKs in link.c instead) */
typedef struct mobitex_msg {
	struct mobitex_msg *next;
	struct mobitex     *mobitex;
	int                callref;
	uint32_t           dest_man;
	uint32_t           sender_man;
	uint8_t            frame_type;
	uint8_t            mpak_type;
	uint8_t            mpak_class;
	char               data[MPAK_PAYLOAD_MAX_BYTES]; /* the MPAK's payload */
	int                data_length;
} mobitex_msg_t;

/* SVP6 traffic list: at most this many blocks of 6 MANs */
#define MOBITEX_SVP6_LIST_BLOCKS 4
#define MOBITEX_SVP6_LIST_MANS   (MOBITEX_SVP_LIST_MANS * MOBITEX_SVP6_LIST_BLOCKS)

/* The All Terminals Group: every mobile listens for it (the base puts it in
 * the GROUPLIST it sends after BORN) */
#define MOBITEX_ALL_TERMINALS_GROUP 0x000007

/* A GROUPLIST has room for this many group MANs, the first the All Terminals group; the unused
 * ones are 0 (MIS 8:56, 54 octets) */
#define MOBITEX_GROUPLIST_SLOTS		15
/* The most groups other than the All Terminals group one mobile can be a member of */
#define MOBITEX_MEMBER_GROUPS_MAX	(MOBITEX_GROUPLIST_SLOTS - 1)
/* The most groups other than the All Terminals group (--group), and the most members of one */
#define MOBITEX_GROUPS_MAX		32
#define MOBITEX_GROUP_MEMBERS_MAX	64

/* A group other than the All Terminals group: its MAN and the MANs of its members */
typedef struct mobitex_group {
	uint32_t man;
	int      members;
	uint32_t member[MOBITEX_GROUP_MEMBERS_MAX];
} mobitex_group_t;

/* What a downlink MPAK at the base is */
enum mobitex_mrm_kind {
	MOBITEX_MRM_MPAK = 0,   /* an MPAK of the network or the gateway on its way to its addressee */
	MOBITEX_MRM_SWITCHED,   /* an MPAK a mobile sent, on its way to its addressee */
	MOBITEX_MRM_POSACK,     /* a positive acknowledgement on its way back to the sender */
	MOBITEX_MRM_RETURN,     /* a copy returned to the sender with a traffic state */
};

/* A downlink MPAK at the base (queue or mailbox) */
typedef struct mobitex_mrm {
	struct mobitex_mrm *next;
	uint8_t  data[MOBITEX_FRAME_DATA_BYTES]; /* the MPAK: header and payload */
	int      len;
	uint8_t  seq;           /* MRM sequence number while it is being sent (1 to 14), 0 = not yet */
	int      tries;         /* transmissions so far */
	double   stored;        /* link_now when put in the mailbox */
	enum mobitex_mrm_kind kind;
} mobitex_mrm_t;

enum mobitex_link_tx {
	LINK_IDLE = 0,          /* nothing on its way to the mobile */
	LINK_MRM_SENT,          /* the queue head was sent, waiting for ACK/NACK/REB */
	LINK_AKT_SENT,          /* an AKT (activity test) was sent, waiting for the ACK */
};

/* A mobile's mode as the base knows it from its MODE MPAK (MIS 8:75). It is unknown until a MODE
 * comes: a mobile may send one only after BORN, after a mode change, and at power-on when its
 * last one was not acknowledged; ACTIVE carries none. An unknown mode is scheduled as battery
 * saving, which reaches a mobile in either mode. */
enum mobitex_mode {
	MOBITEX_MODE_UNKNOWN = 0,
	MOBITEX_MODE_NORMAL,
	MOBITEX_MODE_BATTERY,
};

/* What the base keeps per mobile */
typedef struct mobitex_mobile {
	struct mobitex_mobile *next;
	uint32_t man;
	int      inactive;      /* sent INACTIVE, or reached INACTIVATION THRESHOLD */
	int      polled;        /* inactivated by the network: polled with SVP5 */
	enum mobitex_mode mode; /* from its MODE MPAK only */
	double   awake_until;   /* link_now until which it surely listens (not normal mode) */
	int      before_svp6;   /* registered, and no SVP6 sent since: its timer has the terminal's own length */
	double   poll_answer_at; /* link_now when it last answered an SVP5 poll, 0 = never */
	int      heard;         /* a frame of its own was received */
	double   recover_at;    /* link_now of its last uplink MPAK, recovery poll or first frame */
	double   dl_end;        /* end of our last MRM, RES or AKT to it (it starts its timer at it) */
	double   svp5_at;       /* end of the last SVP5 that polled it, 0 = none */
	double   inactive_at;   /* link_now when it became inactive */
	int      failures;      /* MPAKs in a row not delivered */
	int      akt_ok;        /* answered an AKT since the last failure */
	enum mobitex_link_tx tx; /* what the base waits for from it */
	double   timer;         /* seconds left for the answer */
	int      akt_tries;     /* AKTs sent since the last one it answered */
	uint8_t  dl_seq;        /* sequence number of the last MRM sent to it, 1 to 14 (its duplicate check) */
	mobitex_mrm_t *queue;   /* first in, first out; the head is the one being sent */
	int      queued;        /* MPAKs in the queue */
	mobitex_mrm_t *mailbox; /* first in, first out; held while it is inactive */
	int      mailboxed;     /* MPAKs in the mailbox */
	/* uplink: the last MRM taken from it, for the duplicate check */
	int      ul_used;       /* 1 once an MRM was taken */
	uint8_t  ul_seq;        /* its sequence number */
	uint32_t ul_sum;        /* the hash of its bytes */
	double   ul_time;       /* link_now when it came */
	/* downlink repair: the mobile's REB for the queue head, with the bitmap as sent on the air
	 * (bit 31 - i for block i), answered with a RES */
	uint32_t dl_reb;
	int      res_tries;     /* RESs for it that went unanswered */
	/* uplink repair: an MRM from it with bad blocks, held for its RES */
	uint8_t  ul_hold[MOBITEX_FRAME_DATA_BYTES];
	int      ul_hold_blocks;    /* 0 = none */
	int      ul_hold_bytes_last; /* bytes used in its last block */
	uint8_t  ul_hold_seq;
	uint32_t ul_hold_bad;       /* bit n set: block n bad */
	int      ul_hold_tries;     /* REBs sent for it */
	int      ul_due;            /* answer to send: MOBITEX_FT_REB or MOBITEX_FT_NACK, 0 = none */
	/* uplink: an access request (ABD/ABL) waiting for the grant */
	int      abd_blocks;    /* 0 = none */
	uint8_t  abd_grant;     /* the grant to send: ATD (to ABD) or ATL (to ABL) */
	uint32_t abd_order;     /* when the request came, counted in link_order */
	/* half duplex: when it is expected to be sending, as seen on the base's uplink (link_now),
	 * both 0 when not */
	double   tx_from, tx_to;
	/* when its answer to the base's last frame is expected (link_now of the end of that frame,
	 * and the answer's air time), to measure the round trip */
	double   expect_from, expect_len;
	/* its own measured shift (from the end of the base's frame to the start of its answer) and
	 * mean deviation, used from LINK_EST_MIN samples on */
	double   shift, dev;
	int      est_n;
	/* the ACK we owe it for its MRM */
	int      ack_due;
	uint8_t  ack_seq;
	/* link_now from which an FRI gives it the turn after our last ACK (0 = no turn open) */
	double   turn_from;
	/* FRIs that started at or after turn_from */
	int      turn_fris;
	/* a group MAN (MIS: group messages are not acknowledged, but repeated) */
	int      group;
} mobitex_mobile_t;

/* Operator parameters of the link layer (MIS Network Operator Information,
 * table of typical network parameter values) */
typedef struct mobitex_link_params {
	int      base_max_rep;      /* MAX_REP BAS: repetitions of a downlink MPAK (3) */
	double   ack_timeout;       /* s after the end of a frame without an answer */
	int      pending_queue;     /* BASE STATION PENDING QUEUE (100 MPAKs) */
	int      mobile_queue;      /* BASE STATION INDIVIDUAL MOBILE QUEUE (16 MPAKs) */
	int      akt_threshold;     /* <AKT> SUBSTITUTION THRESHOLD (2), 0 = off */
	int      inactivation;      /* INACTIVATION THRESHOLD (6 MPAKs) */
	int      max_atd_rep;       /* MAXIMUM ATD/REB REPETITIONS (1) */
	int      mailbox;           /* mobiles subscribe to the network mailbox */
	double   mailbox_time;      /* s a mailbox MPAK is kept */
	int      mailbox_size;      /* MPAKs kept per mobile */
	double   ul_delay;          /* s from the end of a frame to the start of the mobile's answer on the
				     * uplink (round trip + turnaround): the start value of the measured shift */
	double   ul_slack;          /* s: the start value and the floor of the margin around it */
	int      ul_delay_given;    /* --ul-delay given: used as it is, not the SDR's latency */
	int      ul_slack_given;    /* --ul-slack given: used as it is */
	int      group_reps;        /* transmissions of a group message */
	int      svp5_period;       /* <SVP5> PERIOD: an SVP5 before every n-th SVP6 (3, odd) */
	int      svp3_period;       /* <SVP3> PERIOD: an SVP3 before every n-th SVP6 (1, odd) */
	double   svp5_timeout;      /* <SVP5> TIMEOUT: s a network-inactivated mobile is polled (240 min) */
	double   svp5_recover;      /* s: a mobile that may stand by and sent no MPAK for this long is polled
				     * with SVP5; its answer restarts a send queue left stuck (0 = off) */
	int      retro_time;        /* time stamps after 2015 carry the date in the latest year up to 2015 with
				     * the same calendar, so that the 24-bit minutes do not wrap */
	int      time_hourly;       /* a TIME MPAK to the All Terminals group at each full hour */
	int      time_on_register;  /* a TIME MPAK to a terminal that registered (BORN, ACTIVE, ROAM) */
	int      turn_cycles;       /* free cycles after our ACK in which the mobile may start its next packet */
} mobitex_link_params_t;

/* Where the sweep is between two SVP6 */
enum mobitex_sweep_state {
	MOBITEX_SWEEP_BETWEEN = 0,	/* other frames may be sent until the burst before the SVP6 */
	MOBITEX_SWEEP_BURST,		/* the burst (SVP5, SVP3) and the SVP6 are being sent */
};

/* Top-level transceiver instance */
typedef struct mobitex {
	sender_t            sender;             /* MUST be first member (for casting) */

	/* configuration */
	int                 tx;                 /* TX enabled */
	int                 rx;                 /* RX enabled */
	int                 scrambling;         /* Bit scrambling enabled */
	int                 ramnet;             /* RAMnet CFlags checking */
	uint16_t            bitsync;            /* Expected bit sync (0xCCCC or 0x3333) */
	int                 frsync_index;       /* Expected frame sync index (-1=any) */

	/* protocol state */
	mobitex_frame_header_t frame_header;
	mobitex_link_control_t link_control;
	mobitex_mpak_header_t  mpak_header;
	mobitex_sweep_t     sweep;

	/* RX state */
	uint64_t            rx_samples;         /* samples received since the receiver started */
	double              rx_frame_s;         /* start of the current frame's bit sync (s since the receiver started) */
	double              rx_explain_end;     /* end of the last frame --explain showed (s), 0 = none yet */
	int                 rx_frsync_index;    /* Frame sync index detected on RX (-1=none) */
	int                 rx_block_number;    /* Current block being received */
	uint8_t             rx_block_buf[MOBITEX_BLOCK_BITS]; /* Raw bits for current data block */
	int                 rx_block_pos;       /* Position in block buffer */
	int                 rx_data_blocks[MOBITEX_MAX_BLOCKS][MOBITEX_BLOCK_BYTES]; /* Decoded blocks */
	int                 rx_fec_errors_total; /* Total FEC errors across all blocks in frame */
	uint32_t            rx_bad_blocks;      /* Blocks of the current frame that failed CRC/FEC (bit n = block n) */
	/* The frame's data as one stream: the link control, the MPAK header and the payload, running
	 * on across the blocks; its length is 18 bytes for each block before the last, and the bytes
	 * used in the last block. */
	uint8_t             rx_stream[MOBITEX_FRAME_DATA_BYTES];
	int                 rx_stream_len;

	/* TX state */
	mobitex_msg_t      *msg_list;

	/* Default TX: periodic SVP sweep when idle */
	uint8_t             tx_base_id;         /* 6-bit Base ID for TX frame headers */
	uint8_t             tx_area_id;         /* 6-bit Area ID for TX frame headers */
	uint32_t            tx_base_man;        /* the network's MAN: sender of DTESERV and text MPAKs (a mobile takes DTESERV only from MAN 1) */
	uint8_t             tx_fbi;             /* FBI for TX SVP frames */
	double              tx_svp_interval;    /* SVP interval in seconds (default 1.0) */
	int                 tx_svp_auto;        /* Auto-transmit SVP when idle */
	int                 tx_svp_seq;         /* sweeps between the SVP6s while channel orders are on; every 4th is an SVP2 */
	uint32_t            tx_svp5_man;        /* the MAN the SVP5 polls */
	uint32_t            svp5_last_man;      /* the MAN polled last: the next SVP5 polls the next higher one */
	/* The sweep: an SVP6 frame head every CYCLE_TIME on a fixed grid
	 * (link_now), a burst (SVP5, SVP3) right before it, an FRI after it;
	 * SVP1 + FRI between at --svp-interval */
	double              sweep_next;         /* link_now of the next SVP6 head, 0 = not started */
	enum mobitex_sweep_state sweep_state;
	int                 sweep_count;        /* SVP6s sent (SVP3/SVP5 periods, SVP6NUM) */
	int                 sweep_svp5, sweep_svp3; /* still to send in this burst */
	double              sweep_svp1_next;    /* link_now of the next SVP1 */
	double              link_tx_until;      /* no frame may end after this (the burst) */
	time_t              time_checked;       /* wall clock second of the last look for a new hour, 0 = none yet */
	int                 time_hour;          /* local hour of that look */
	double              time_due;           /* link_now since when the hourly TIME is due, 0 = not due */
	uint8_t             tx_svp6_num;        /* SVP6NUM 0..15 of the SVP6 being sent */
	uint32_t            tx_svp6_list[MOBITEX_SVP6_LIST_MANS]; /* its traffic list */
	int                 tx_svp6_n;
	int                 tx_svp6_g7;
	uint8_t             tx_mrm_seq;         /* mobile mode: last seq of our own MRMs, 1..14 */
	/* Link-layer traffic to and from the mobiles (link.c) */
	struct mobitex_mobile *mobiles;         /* every mobile heard or addressed */
	uint32_t            link_rr_man;        /* the mobile served last (round robin) */
	uint8_t             link_dl_seq_last;   /* sequence number of the last MRM sent to one mobile */
	uint32_t            link_dl_seq_last_man; /* the MAN it went to */
	int                 link_pending;       /* MPAKs queued at this base, all mobiles */
	double              link_now;           /* seconds, advanced by the TX clock */
/* The most expected uplink transmissions kept at a time */
#define LINK_UL_SLOTS 64
	struct {
		double from, to;                /* link_now, as the answer appears on the uplink */
	}                   link_ul[LINK_UL_SLOTS]; /* expected uplink transmissions, 0/0 = free */
	double              link_shift;         /* measured: end of our frame -> start of the answer */
	double              link_dev;           /* measured: mean deviation of that */
	int                 link_est_n;         /* answers measured, all mobiles */
	int                 link_start_set;     /* the start values of the shift and slack are set */
	double              link_turn_fri_from; /* link_now before which no FRI starts (after an ACK) */
	uint32_t            link_grant_man;     /* mobile granted the uplink (0 = none) */
	int                 link_grant_tries;   /* ATDs sent for that grant */
	double              link_grant_timer;   /* link_now when the granted MRM is overdue */
	double              link_last_fri;      /* link_now of the last FRI */
	double              link_free_cycle_end; /* link_now when its free cycle has been received */
	double              link_free_slots_end; /* link_now when the last slot of its free cycle ends */
	uint32_t            sbf_man;            /* last <SBF_ACK> heard (its second copy is dropped) */
	uint8_t             sbf_seq;
	double              sbf_time;
	uint32_t            link_order;         /* arrival order of access requests */
	mobitex_link_params_t link;             /* operator parameters */

	/* TX SVP1/SVP3 parameters (roaming + link, broadcast to mobiles) */
	uint8_t             tx_txpow;           /* TX power reduction for mobiles (dB) */
	uint8_t             tx_rssi_proc;       /* RSSI method: 0=FRAME, 1=Continuous */
	uint8_t             tx_rssi_period;     /* Roaming time (×20ms) */
	uint8_t             tx_scan_time;       /* Scan time (×100ms) */
	uint8_t             tx_bad_base;        /* Bad base threshold (dBµV) */
	uint8_t             tx_good_base;       /* Good base threshold (dBµV) */
	uint8_t             tx_better_base;     /* Better base threshold (dB) */
	uint16_t            tx_upfreq;          /* Uplink channel number */
	uint16_t            tx_dofreq;          /* Downlink channel number */

	/* TX SVP6 parameters (battery-saving, PA07 command) */
	uint8_t             tx_cycle_time;          /* Time between operated states (×250ms) */
	uint8_t             tx_time_to_next;        /* Time from SVP6 to operating state (×250ms) */
	uint8_t             tx_transaction_time;    /* Time in operating state after ACK (×250ms) */
	uint8_t             tx_eval_current;        /* Evaluate current channel (sec) */
	uint8_t             tx_eval_others;         /* Evaluate other channels (RSSI periods) */
	uint8_t             tx_deep_sleep_inhibit;  /* Deep sleep inhibit (SVP6 frames) */

	/* TX FRI parameters (base station free cycle) */
	uint8_t             tx_slot_length;     /* FRI slot length */
	uint8_t             tx_free_slots;      /* FRI byte 7 FREE_SLOTS */
	uint8_t             tx_rand_slots;      /* FRI byte 6: slots the random slot is drawn from (and the free cycle) */
	uint8_t             tx_max_rep;         /* SVP1/SVP3 byte 11 MAX_REP: the mobile's MRM/ABD attempts */
	uint8_t             tx_max_access;      /* Max blocks without access request */
	uint8_t             tx_max_speech;      /* Max blocks for line connection */
	uint8_t             tx_timeout;         /* Access timeout (seconds; not sent, FRI byte 11 is 0) */
	uint8_t             tx_fri_prio;        /* FRI byte 12: PRIO (0) */
	uint8_t             tx_revision_info;   /* SVP1/SVP3 byte 17 REVISION INFO (FRI byte 0x11 the same): >= 1 turns on
						 * the extended battery saving protocol (short ACKs, LOWPOWER 0xDF MPAKs,
						 * gated SVP5/SVP6 lists); --revision-info, default 0 */
	double              tx_fri_interval;    /* longest time between FRIs while downlink frames wait (s) */
	int                 tx_fri_pending;     /* 1 = FRI should follow the SVP just sent */
	int                 tx_silence_pending; /* 1 = free-cycle window open, no SVP1 starts */
	uint64_t            tx_roam_clock;      /* tx_clock at the last roam signal */
	double              tx_silence_timer;   /* countdown of the free-cycle window (rand_slots × slot_length × 4ms) */

	/* Channel access (Slotted Aloha) retry state */
	int                 tx_access_retries;      /* Current retry count */
	int                 tx_access_max_retries;  /* Max retries (default 3) */
	double              tx_access_backoff;      /* Current backoff timer (seconds) */

	/* DSP state */
	double              fsk_deviation;
	double              fsk_polarity;
	double              fsk_rx_dc;          /* DC of the demodulated signal from the centre, sliced against */
	double              fsk_rx_centre;      /* the centre of the slicer's range (1.0 = the deviation) */
	double              fsk_rx_bit_sum;     /* the sum of the bit's samples from a quarter bit before its middle */
	int                 fsk_rx_bit_n;
	afc_t               fsk_rx_afc;         /* the bits' values while searching, the fit at the sync, the trim */
	double              rx_offset_hz;       /* carrier offset of the frame being received (Hz) */
	double              rx_offset_dev_hz;   /* the deviation its sync bits fitted at (Hz) */
	int                 rx_offset_logged;   /* the frame's offset was logged */
	double              fsk_bitduration;
	double              fsk_bitstep;
	gmsk_mod_t          fsk_mod;                /* TX symbols */
	sample_t           *fsk_tx_buffer;
	int                 fsk_tx_buffer_size;
	int                 fsk_tx_buffer_length;
	int                 fsk_tx_buffer_pos;
	uint64_t            tx_clock;           /* TX samples sent so far (the TX time base) */
	uint64_t            tx_clock_tick;      /* tx_clock at the last mobitex_tx_idle_tick() */
	double              fsk_rx_phase;
	uint8_t             fsk_rx_lastbit;
	uint32_t            fsk_rx_word;        /* 32-bit shift register for sync detection */
	enum mobitex_rx_state fsk_rx_state;     /* what the receiver does with the next bit */
	int                 fsk_rx_index;       /* Bit index within current block */
	int                 samplerate;

	/* Scrambler state (separate for TX and RX to avoid loopback corruption) */
	uint16_t            scrambler_tx_sr;    /* 9-bit LFSR state for TX */
	uint16_t            scrambler_rx_sr;    /* 9-bit LFSR state for RX */
} mobitex_t;

/* ---- Public API (mobitex.c) ---- */
extern int mobitex_revision_info;
/* SVP6 byte 12, the traffic list's length (--svp6-count) */
enum mobitex_svp6_count {
	MOBITEX_SVP6_COUNT_BLOCKS,	/* in list blocks */
	MOBITEX_SVP6_COUNT_MANS,	/* in MANs */
	MOBITEX_SVP6_COUNT_BOTH,	/* in MANs, with as many list blocks as MANs: right in either reading */
};
extern enum mobitex_svp6_count mobitex_svp6_count;
/* What a base sends between frames (--idle-fill) */
enum mobitex_idle_fill {
	MOBITEX_IDLE_FILL_CARRIER,	/* unmodulated carrier */
	MOBITEX_IDLE_FILL_ALTERNATE,	/* the bits 1010... */
};
extern enum mobitex_idle_fill mobitex_idle_fill;
int  mobitex_create(const char *kanal, double rx_frequency, double tx_frequency,
                    const char *device, int use_sdr, int samplerate,
                    double rx_gain, double tx_gain,
                    int tx, int rx,
                    double deviation, double polarity,
                    int scrambling, int ramnet,
                    uint16_t bitsync, int frsync_index,
                    int base_id, int area_id, uint32_t base_man,
                    double svp_interval, int fbi,
                    uint8_t txpow, uint8_t rssi_proc, uint8_t rssi_period,
                    uint8_t scan_time, uint8_t bad_base, uint8_t good_base,
                    uint8_t better_base, uint16_t upfreq, uint16_t dofreq,
                    uint8_t cycle_time, uint8_t time_to_next,
                    uint8_t transaction_time, uint8_t eval_current,
                    uint8_t eval_others, uint8_t deep_sleep_inhibit,
                    uint8_t slot_length, uint8_t free_slots, uint8_t rand_slots,
                    uint8_t max_rep, uint8_t max_access, uint8_t timeout,
                    double fri_interval,
                    const char *write_rx_wave, const char *write_tx_wave,
                    const char *read_rx_wave, const char *read_tx_wave,
                    int loopback);
void mobitex_destroy(sender_t *sender);
void mobitex_msg_send(uint32_t dest_man, const char *text, int length);
void mobitex_dteserv_send(uint32_t dest_man, uint8_t mpak_type, const uint8_t *payload, int payload_len);
extern int mobitex_svp2_orders;
struct mobitex_svp3_chan { uint16_t up, down; };
extern struct mobitex_svp3_chan mobitex_svp3_list[MOBITEX_SVP3_NEIGHBOURS];
extern int mobitex_svp3_list_n;

void mobitex_rx_frame_complete(mobitex_t *mobitex);
int  mobitex_rx_first_block_refused(mobitex_t *mobitex);
void mobitex_rx_sbf_ack(mobitex_t *mobitex, const uint8_t data[MOBITEX_SHORT_DATA_BYTES]);
void mobitex_tx_idle_tick(mobitex_t *mobitex);
/* frame builders used by link.c (into the empty TX buffer) */
void mobitex_tx_mrm_frame(mobitex_t *mobitex, uint32_t lc_man, uint8_t seq, const uint8_t *mpak, int mpak_len, int re);
void mobitex_tx_response_now(mobitex_t *mobitex, uint8_t frame_type, uint32_t dest_man, uint8_t seq_num);
double mobitex_frame_seconds(const mobitex_t *mobitex, int blocks);
void mobitex_time_text(const uint8_t *stamp, char *buf, int bufsize);
void mobitex_info_text(const uint8_t *data, int len, char *buf, int bufsize);
/* link.c */
extern mobitex_link_params_t mobitex_link_defaults;
extern mobitex_group_t mobitex_groups[MOBITEX_GROUPS_MAX];
extern int mobitex_groups_n;
const mobitex_group_t *link_group_find(uint32_t man);
int  link_is_group(uint32_t man);
int  link_group_has_member(const mobitex_group_t *group, uint32_t man);
int  link_groups_of(uint32_t member, uint32_t *groups, int max);
void link_mpak_queue(mobitex_t *mobitex, uint32_t dest_man, const uint8_t *mpak, int mpak_len);
void link_return_queue(mobitex_t *mobitex, uint32_t sender, const uint8_t *back, int mpak_len);
void link_time_stamp(const mobitex_t *mobitex, uint8_t *stamp);
void link_switch_mpak(mobitex_t *mobitex, const uint8_t *mpak, int mpak_len);
int  link_mpak_room(mobitex_t *mobitex, uint32_t man);
int  link_mpak_queued(mobitex_t *mobitex, uint32_t man);
int  link_mpak_waiting(mobitex_t *mobitex, uint32_t man, int (*same)(const uint8_t *mpak, int len, const void *arg),
		       const void *arg);
int  link_psub_login(mobitex_t *mobitex, uint32_t man, uint32_t terminal);
void link_heard(mobitex_t *mobitex, uint32_t man);
void link_inactive(mobitex_t *mobitex, uint32_t man);
int  link_rx_seq_new(mobitex_t *mobitex, uint32_t man, uint8_t seq, const uint8_t *data, int len);
void link_rx_answer(mobitex_t *mobitex, uint8_t frame_type, uint32_t man, uint8_t seq, uint32_t reb_bitmap);
void link_rx_mrm_bad(mobitex_t *mobitex, uint32_t man, uint8_t seq, int blocks, int bytes_last,
		     const int data[][MOBITEX_BLOCK_BYTES], uint32_t bad);
int  link_rx_res(mobitex_t *mobitex, uint32_t man, int blocks, const int data[][MOBITEX_BLOCK_BYTES], uint32_t bad,
		 uint8_t *seq, int *mrm_blocks, int *bytes_last, int out[][MOBITEX_BLOCK_BYTES]);
int  mobitex_mrm_stream(uint8_t *stream, uint32_t lc_man, uint8_t seq, const uint8_t *mpak, int mpak_len, int *bytes_last, int re);
void mobitex_tx_blocks(mobitex_t *mobitex, const uint8_t *stream, int blocks);
void link_rx_access_request(mobitex_t *mobitex, uint32_t man, int blocks, uint8_t grant);
void link_ack(mobitex_t *mobitex, uint32_t man, uint8_t seq);
void link_rx_mrm(mobitex_t *mobitex, uint32_t man, int good);
int  link_mrm_too_long(mobitex_t *mobitex, uint32_t man, int blocks);
void link_reserve(mobitex_t *mobitex, double frame_s, double answer_s);
int  link_free_cycle_heard(const mobitex_t *mobitex);
int  link_uplink_free(const mobitex_t *mobitex, const struct mobitex_mobile *mo, double frame_s, double answer_s);
int  link_grant_pending(const mobitex_t *mobitex);
int  link_downlink_waiting(const mobitex_t *mobitex);
int  link_fri_heard_after_ack(const mobitex_t *mobitex);
int  link_tx(mobitex_t *mobitex, int fri_due);
void link_timers(mobitex_t *mobitex, double elapsed);
void link_start_values(mobitex_t *mobitex);
void link_destroy(mobitex_t *mobitex);
void link_mode(mobitex_t *mobitex, uint32_t man, int battery);
void link_svp5_sent(mobitex_t *mobitex, uint32_t man, double frame_s);
int  link_svp6_list(const mobitex_t *mobitex, uint32_t *list, int max, int *g7);
void link_svp6_sent(mobitex_t *mobitex, const uint32_t *list, int n);
int  link_registered(mobitex_t *mobitex, uint32_t man);
const char *mobitex_traffic_state_name(int traffic_state);
const char *mobitex_psubcom_name(uint8_t mpak_type, uint8_t extern_f);
const char *mobitex_dteserv_name(uint8_t mpak_type);
int  mobitex_dteserv_text(uint8_t mpak_type, const uint8_t *data, int len, char *buf, int bufsize);
void mobitex_lowpower_text(uint8_t flags, char *buf, int bufsize);
int  mobitex_lowpower_subtype_defined(int subtype);
void mobitex_appopts_text(const uint8_t *data, int len, char *buf, int bufsize);
int  link_fits(const mobitex_t *mobitex, double frame_s);
uint32_t link_svp5_target(mobitex_t *mobitex, int svp5_slot);
void mobitex_tx_roam_signal(mobitex_t *mobitex);
int  mobitex_is_mobile_mode(const mobitex_t *mobitex);
const char *mobitex_hpid_name(uint8_t hpid);

int msg_receive(const char *text);

#endif /* MOBITEX_H */
