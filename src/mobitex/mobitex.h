#ifndef MOBITEX_H
#define MOBITEX_H

#include "../libmobile/sender.h"
#include "../libfsk/fsk_nrz.h"

/* ---- Protocol Constants ---- */

/* Bit sync patterns, 16 bits */
#define MOBITEX_BITSYNC_BASE    0xCCCC  /* Base station -> mobile */
#define MOBITEX_BITSYNC_MOBILE  0x3333  /* Mobile -> base station */

/* The bit rate (baud), and the highest modulating frequency the radio passes (Hz) */
#define MOBITEX_BAUD                8000
#define MOBITEX_MAX_MODULATION_HZ   8000.0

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
/* Max data blocks per frame: the Palm VII takes at most 32 blocks in a frame
 * and its ABD asks for at most 32 (catalog 07). A full RMP datagram
 * (512 bytes) as CUDP needs 30. */
#define MOBITEX_MAX_BLOCKS      32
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

/* Control flags of the frame header. Bit 0 on the uplink: a short block (SBF_ACK) may follow
 * the header instead of data blocks; on the downlink: no data blocks follow and the free cycle
 * is withdrawn. Bit 1 in both directions: no data blocks follow. */
#define MOBITEX_CFLAGS_SHORT_BLOCK  0x01
#define MOBITEX_CFLAGS_HEADER_ONLY  0x02

/* What the receiver does with the next bit (mobitex_t fsk_rx_sync) */
enum mobitex_rx_state {
	MOBITEX_RX_HUNT = 0,	/* searching for the bit sync and frame sync */
	MOBITEX_RX_HEADER,	/* collecting the frame header */
	MOBITEX_RX_BLOCKS,	/* collecting the data blocks */
};

/* ---- Enums ---- */

/* Mobitex (ROSI) frame types, link control byte 3 bits 4-0: BH 2008
 * "Mobitex security issues" Table 1, confirmed by the Palm VII, which takes
 * 0x09 as the access grant and drops 0x06-0x08, 0x0A, 0x0B, 0x0D, 0x12, 0x13
 * when received; real captures carry 0x09 too. PDW's numbering (ABL 7, ATD 8, ATL 9) was off by
 * one: a grant sent as 8 was never seen. Names are Swedish (Larm = alarm). */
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

/* Link control, bytes 0-5 of the primary block (frame.c, mobitex_mrm_stream()):
 *   bytes 0-2  MAN: downlink the addressee (own or group MAN; FRI/SVP/TST
 *              000000), uplink the sending mobile's own MAN
 *   byte 3     bit 7 RE (response required), bit 6 (FRI: FFG [inf]), bit 5
 *              bytes-in-last-block bit 4 (FRI: must be 1), bits 4-0 type
 *   byte 4     bytes-in-last-block bits 3-0 << 4 | seq (bits 3-0); but for
 *              SVP/FRI/TST priority (bits 7-5) / mask length (bits 4-0, 24 =
 *              all mobiles), for ABD the blocks wanted
 *   byte 5     number of blocks of the frame */
/* A MAN (Mobitex Access Number, a subscriber's address) is 3 bytes long, most significant byte
 * first (MIS L4922). */
#define MOBITEX_MAN_BYTES	3

/* Byte positions of the link control fields in the first block of a frame. */
enum mobitex_link_control_offset {
	MOBITEX_LC_MAN		= 0,	/* the MAN, 3 bytes */
	MOBITEX_LC_TYPE		= 3,	/* the frame type and one bit of the last block's length */
	MOBITEX_LC_SEQ		= 4,	/* the sequence number and the rest of that length */
	MOBITEX_LC_BLOCKS	= 5,	/* the number of blocks in the frame */
};

/* Byte 3 holds the frame type in its low 5 bits. Bit 5 is the highest bit of the number of
 * bytes used in the last block. */
#define MOBITEX_LC_TYPE_MASK		0x1F
#define MOBITEX_LC_BYTES_LAST_HIGH	0x20

/* Byte 4 holds the sequence number in its low 4 bits and the lower 4 bits of the number of
 * bytes used in the last block in its high 4 bits. */
#define MOBITEX_LC_NIBBLE_BITS		4
#define MOBITEX_LC_NIBBLE_MASK		0x0F

/* Protocol state */
enum mobitex_state {
	MOBITEX_IDLE = 0,       /* Waiting for message to send / next SVP interval */
	MOBITEX_TX_FRAME,       /* Transmitting a queued message frame */
	MOBITEX_TX_SVP,         /* Transmitting periodic SVP sweep frame */
};

/* MPAK common component (MPAK bytes 0-7 = MIS octets 1-8, at stream bytes
 * 6-13): sender MAN, addressee MAN, flags byte, class/type byte.
 * Flags byte (MPAK byte 6, MIS octet 7): bits 7-5 traffic state, bit 4
 * reserve, bit 3 UNKNOWN_F, bit 2 SENDLIST_F, bit 1 POSACK_F, bit 0
 * MAILBOX_F. Class/type byte (MPAK byte 7, MIS octet 8): bits 7-6 class,
 * bit 5 EXTERN_F, bits 4-0 type. */
/* Byte positions of the MPAK header in the first block of a frame, after the link control. */
enum mobitex_mpak_offset {
	MOBITEX_MPAK_SENDER	= 6,	/* the sender's MAN, 3 bytes */
	MOBITEX_MPAK_ADDRESSEE	= 9,	/* the addressee's MAN, 3 bytes */
	MOBITEX_MPAK_FLAGS	= 12,	/* the traffic state and the flags below */
	MOBITEX_MPAK_CLASS_TYPE	= 13,	/* the packet class, the external flag and the packet type */
	MOBITEX_MPAK_HPID	= 17,	/* the higher protocol ID; only an HPDATA packet has one,
					 * after its 3-byte time stamp */
};

/* The flags byte: the traffic state in the top 3 bits, then one bit per flag. */
#define MPAK_TRAFFIC_STATE_SHIFT	5
#define MPAK_TRAFFIC_STATE_MASK		0x07
/* Flag meanings as the MASC Guide (p.123) gives them: */
#define MPAK_FLAG_RESERVE		0x10	/* reserved */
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
};

/* PSUBCOM packet types (MIS octet 8, bits 4-0, class 0) */
enum mobitex_psubcom_type {
	MPAK_PSUB_TEXT      = 1,  /* Text message */
	MPAK_PSUB_DATA      = 2,  /* Data message */
	MPAK_PSUB_STATUS    = 3,  /* Status message */
	MPAK_PSUB_HPDATA    = 4,  /* Data with Higher Protocol ID */
	MPAK_PSUB_EXTPAK    = 1,  /* External packet (EXTERN_F=1) */
};

/* DTESERV packet types (MIS octet 8, bits 4-0, class 3) */
enum mobitex_dteserv_type {
	MPAK_DTE_LOGINREQ   = 1,
	MPAK_DTE_LOGINGRA   = 2,
	MPAK_DTE_LOGINREF   = 3,
	MPAK_DTE_LOGOUT     = 4,
	MPAK_DTE_LOGOUTORD  = 5,
	MPAK_DTE_BORN       = 6,
	MPAK_DTE_ACTIVE     = 7,
	MPAK_DTE_INACTIVE   = 8,
	MPAK_DTE_DIE        = 9,
	MPAK_DTE_LIVE       = 10,
	MPAK_DTE_ROAMORD    = 11,
	MPAK_DTE_ROAM       = 12,
	MPAK_DTE_GROUPLIST  = 15,
	MPAK_DTE_FLEXREQ    = 16,
	MPAK_DTE_FLEXLIST   = 17,
	MPAK_DTE_INFOREQ    = 18,
	MPAK_DTE_INFO       = 19,
	MPAK_DTE_TIME       = 20,
	MPAK_DTE_AREALIST   = 21,
	MPAK_DTE_ESNREQ     = 22,
	MPAK_DTE_ESNINFO    = 23,
	MPAK_DTE_MODE       = 24,
	MPAK_DTE_APPOPTS    = 30,
	MPAK_DTE_LOWPOWER   = 31,  /* 0xDF: LOWPOWER (MASC 5.3.24, extended battery saving protocol): it replaces
				    * ACTIVE, BORN, ESNINFO, INFO, MODE, ROAM; MPAK byte 6 = SSS (bits 7-5,
				    * MODE/SKIPNUM) | TTTTT (bits 4-0, the subtype = the type it stands for) */
};

/* ---- Structs ---- */

/* Frame header (extracted from 24-bit over-the-air header) */
typedef struct mobitex_frame_header {
	uint8_t  base_id;       /* 6-bit Base ID */
	uint8_t  area_id;       /* 6-bit Area ID */
	uint8_t  cflags;        /* 4-bit Control Flags */
	uint8_t  parity;        /* 8-bit Parity */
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
	uint8_t  sendlist_f;    /* SENDLIST_F (octet 7, bit 2) = address_list */
	uint8_t  unknown_f;     /* UNKNOWN_F (octet 7, bit 3) */
	uint8_t  reserve_f;     /* Reserve flag (octet 7, bit 4) */
	uint8_t  extern_f;      /* EXTERN_F (octet 8, bit 5) */
	uint8_t  mpak_type;     /* 5-bit MPAK Type (octet 8, bits 0-4) */
	uint8_t  mpak_class;    /* 2-bit MPAK Class (octet 8, bits 7-6) */
	uint8_t  address_list;  /* Alias for sendlist_f (backward compat) */
	uint8_t  hpid;          /* 8-bit Higher Protocol ID (stream byte 17 = MPAK byte 11, HPDATA only) */
} mobitex_mpak_header_t;

/* Sweep frame info (SVP parameters from PA01/PA07 / MIS spec)
 *
 * Block 0 bytes 0-5 link control (MAN 000000, byte 3 = 0x0F, byte 4 = 0x18:
 * priority 0 / mask 24 = all mobiles), byte 6 the sweep type. The Palm
 * takes SVP1/SVP2 in mode 0 (express),
 * SVP3/SVP4/SVP6 in mode 1 (battery saving), SVP5 in both.
 *
 * SVP1/SVP3 carry the link + roaming parameters in bytes 7-17, as the
 * Palm VII takes them (names after MobyMon):
 *   byte 7:  TXPOW          byte 13: SCAN_TIME (x100 ms)
 *   byte 8:  RSSI_PROC      byte 14: BAD_BASE
 *   byte 9:  RSSI_PERIOD    byte 15: GOOD_BASE
 *   byte 10: TIME_TO_NEXT   byte 16: BETTER_BASE
 *   byte 11: MAX_REP        byte 17: != 0 -> short ACKs / 0xDF MPAKs
 *   byte 12: BASEST
 *   SVP3 block 2: channel list (count at frame byte 0x12, 4-byte entries
 *   from 0x16, channel = first 2 bytes; read only when every block is
 *   good). FRI parameters (slots, MAX_ACCESS, slot length) come in the
 *   FRI, not here.
 *
 * SVP6 carries the battery-saving parameters (PA07 command, MIS 24:104)
 * and the traffic list (the MANs with downlink traffic pending):
 *   byte 7, byte 8 (the cycle), byte 10, byte 11, byte 13 upper nibble:
 *            battery-saving parameters
 *   byte 9:  TRANSACTION_TIME (x250 ms)  byte 12: traffic-list blocks
 *   bytes 0xE-0x11: ADDRESSED (as SVP5; bit 31 = G7)
 *   (osmocom names: CYCLE_TIME, TIME_TO_NEXT, TRANSACTION_TIME,
 *   EVAL_CURRENT, EVAL_OTHERS, DEEP_SLEEP_INHIBIT)
 *
 * SVP2/SVP4 carry a channel order (acted on only by an activated Palm):
 *   byte 7:  command (Palm VII: 1 go to the channel, 3 back, 4 set, 5 clear)
 *   bytes 8-9: UPFREQ (not read by the Palm), bytes 10-11: DOFREQ
 *
 * SVP5 is the re-activation poll (MIS table 4.6, MASC 7.2.10; catalog 07
 * section 8): a listed mobile the network inactivated answers ACTIVE.
 *   byte 7:  1 = one MAN, at frame bytes 0x12-0x14 (block 1); else the
 *            number of list blocks (6 MANs of 3 bytes each, sorted
 *            descending; no count, no ranges)
 *   bytes 0xE-0x11: ADDRESSED, big endian, bit n set for every listed MAN
 *            with MAN mod 31 = n (the Palm ignores the SVP5 unless the bit
 *            of its own or a group MAN is set)
 *
 * Byte layout from the PA01/PA07 commands and the MIS, checked against the
 * Palm VII.
 */
typedef struct mobitex_sweep {
	uint8_t  type;          /* Sweep type (1-6; 0 = header only on TX) */
	uint8_t  channels;      /* Number of neighbour channels */
	int      has_channel_list;

	/* SVP1/SVP3 byte 11, and FRI parameters (bytes 6-11 of the FRI) */
	uint8_t  max_rep;       /* SVP1/SVP3 byte 11 MAX_REP: the mobile's MRM/ABD attempts */
	uint8_t  slot_length;   /* FRI byte 9: slot length (units of 32/bitrate = 4 ms) */
	uint8_t  free_slots;    /* FRI byte 7: FREE_SLOTS (not used by the Palm) */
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

	/* SVP6 parameters (battery-saving, PA07 command; names as PA07, the
	 * Palm's use of bytes 7, 8 in the comment above) */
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
	char               data[5000];
	int                data_length;
} mobitex_msg_t;

/* SVP6 traffic list: at most this many blocks of 6 MANs */
#define MOBITEX_SVP6_LIST_BLOCKS 4

/* The All Terminals Group: every mobile listens for it (the base puts it in
 * the GROUPLIST it sends after BORN) */
#define MOBITEX_ALL_TERMINALS_GROUP 0x000007

/* A downlink MPAK at the base (queue or mailbox) */
typedef struct mobitex_mrm {
	struct mobitex_mrm *next;
	uint8_t  data[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES]; /* MPAK header + payload */
	int      len;
	uint8_t  seq;           /* MRM seq while it is being sent (1..14), 0 = not yet */
	int      tries;         /* transmissions so far */
	double   stored;        /* link_now when put in the mailbox */
} mobitex_mrm_t;

enum mobitex_link_tx {
	LINK_IDLE = 0,          /* nothing on its way to the mobile */
	LINK_MRM_SENT,          /* the queue head was sent, waiting for ACK/NACK/REB */
	LINK_AKT_SENT,          /* an AKT (activity test) was sent, waiting for the ACK */
};

/* What the base keeps per mobile */
/* A mobile's mode as the base knows it (MIS 8:75 MODE; 08 section 11.11).
 * Unknown until its MODE: never heard since the base started, or heard
 * without a MODE (the Palm sends one only after BORN, on a mode command and
 * at power-on after an unacknowledged one; ACTIVE carries none). Unknown is
 * scheduled as battery saving, which reaches a mobile in either mode. */
enum mobitex_mode {
	MOBITEX_MODE_UNKNOWN = 0,
	MOBITEX_MODE_NORMAL,
	MOBITEX_MODE_BATTERY,
};

typedef struct mobitex_mobile {
	struct mobitex_mobile *next;
	uint32_t man;
	int      inactive;      /* sent INACTIVE, or reached INACTIVATION THRESHOLD */
	int      polled;        /* inactivated by the network: polled with SVP5 */
	int      mode;          /* MOBITEX_MODE_*, from its MODE MPAK only */
	double   awake_until;   /* link_now until which it surely listens (not normal mode) */
	double   dl_end;        /* end of our last MRM/AKT to it (it starts its timer at it) */
	double   svp5_at;       /* end of the last SVP5 that polled it, 0 = none */
	double   inactive_at;   /* link_now when it became inactive */
	int      failures;      /* MPAKs in a row not delivered */
	int      akt_ok;        /* answered an AKT since the last failure */
	enum mobitex_link_tx tx;
	double   timer;         /* seconds left for the answer */
	int      akt_tries;
	uint8_t  dl_seq;        /* seq of the last MRM sent to it, 1..14 (its duplicate check) */
	mobitex_mrm_t *queue;   /* FIFO, the head is the one being sent */
	int      queued;
	mobitex_mrm_t *mailbox; /* FIFO, held while it is inactive */
	int      mailboxed;
	/* uplink: the last seq taken from it (duplicate check) */
	int      ul_used;
	uint8_t  ul_seq;
	uint32_t ul_sum;
	double   ul_time;
	/* downlink repair: the Palm's REB for the queue head (on-air bitmap,
	 * bit 31 - i = block i), answered with a RES */
	uint32_t dl_reb;
	int      res_tries;
	/* uplink repair: an MRM from it with bad blocks, held for its RES */
	uint8_t  ul_hold[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES];
	int      ul_hold_blocks;    /* 0 = none */
	int      ul_hold_bytes_last;
	uint8_t  ul_hold_seq;
	uint32_t ul_hold_bad;       /* bit n = block n bad */
	int      ul_hold_tries;     /* REBs sent for it */
	int      ul_due;            /* answer to send: MOBITEX_FT_REB or MOBITEX_FT_NACK, 0 = none */
	/* uplink: an access request (ABD/ABL) waiting for the grant */
	int      abd_blocks;    /* 0 = none */
	uint8_t  abd_grant;     /* the grant to send: ATD (to ABD) or ATL (to ABL) */
	uint32_t abd_order;
	/* half duplex: when it is (expected to be) sending, as seen on the
	 * base's uplink (link_now), 0/0 = not */
	double   tx_from, tx_to;
	/* when its answer to our last frame is expected (link_now of the end of
	 * that frame, and the answer's air time), to measure the round trip */
	double   expect_from, expect_len;
	/* its own measured shift (end of our frame -> start of its answer) and
	 * mean deviation, used from LINK_EST_MIN samples on */
	double   shift, dev;
	int      est_n;
	/* the ACK we owe it for its MRM */
	int      ack_due;
	uint8_t  ack_seq;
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
	int      group_reps;        /* transmissions of a group message */
	int      svp5_period;       /* <SVP5> PERIOD: an SVP5 before every n-th SVP6 (3, odd) */
	int      svp3_period;       /* <SVP3> PERIOD: an SVP3 before every n-th SVP6 (1, odd) */
	double   svp5_timeout;      /* <SVP5> TIMEOUT: s a network-inactivated mobile is polled (240 min) */
} mobitex_link_params_t;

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
	enum mobitex_state  state;
	mobitex_frame_header_t frame_header;
	mobitex_link_control_t link_control;
	mobitex_mpak_header_t  mpak_header;
	mobitex_sweep_t     sweep;

	/* RX state */
	int                 rx_frsync_index;    /* Frame sync index detected on RX (-1=none) */
	int                 rx_block_number;    /* Current block being received */
	int                 rx_bit_count;       /* Bits remaining in current frame */
	uint8_t             rx_block_buf[240];  /* Raw bits for current data block */
	int                 rx_block_pos;       /* Position in block buffer */
	int                 rx_data_blocks[MOBITEX_MAX_BLOCKS][20]; /* Decoded blocks */
	char                rx_msg_buf[5000];   /* Assembled message text */
	int                 rx_msg_len;         /* Message length */
	int                 rx_fec_errors;      /* FEC error count for current block */
	int                 rx_fec_errors_total; /* Total FEC errors across all blocks in frame */
	uint32_t            rx_bad_blocks;      /* Blocks of the current frame that failed CRC/FEC (bit n = block n) */
	/* The frame's data as one stream, as the Palm builds and reads it:
	 * bytes 0-5 link control, 6-13 MPAK header, 14.. payload, running on across blocks;
	 * length = 18 * (blocks - 1) + bytes-in-last-block. */
	uint8_t             rx_stream[MOBITEX_MAX_BLOCKS * MOBITEX_DATA_BYTES];
	int                 rx_stream_len;

	/* TX state */
	enum mobitex_state  tx_state;
	mobitex_msg_t      *current_msg;
	mobitex_msg_t      *msg_list;

	/* Default TX: periodic SVP sweep when idle */
	uint8_t             tx_base_id;         /* 6-bit Base ID for TX frame headers */
	uint8_t             tx_area_id;         /* 6-bit Area ID for TX frame headers */
	uint32_t            tx_base_man;        /* the network's MAN: sender of DTESERV and text MPAKs (the Palm takes DTESERV only from MAN 1) */
	uint8_t             tx_svp_type;        /* Sweep type for next TX (rotated automatically) */
	uint8_t             tx_fbi;             /* FBI for TX SVP frames */
	double              tx_svp_interval;    /* SVP interval in seconds (default 1.0) */
	double              tx_svp_timer;       /* Countdown to next SVP transmission */
	int                 tx_svp_auto;        /* Auto-transmit SVP when idle */
	int                 tx_svp_seq;         /* Rotation counter for SVP type cycling */
	uint32_t            tx_svp5_man;        /* the MAN the SVP5 polls */
	/* The sweep: an SVP6 frame head every CYCLE_TIME on a fixed grid
	 * (link_now), a burst (SVP5, SVP3) right before it, an FRI after it;
	 * SVP1 + FRI between at --svp-interval (08 §11) */
	double              sweep_next;         /* link_now of the next SVP6 head, 0 = not started */
	int                 sweep_state;        /* 0 between, 1 in the burst before the SVP6 */
	int                 sweep_count;        /* SVP6s sent (SVP3/SVP5 periods, SVP6NUM) */
	int                 sweep_svp5, sweep_svp3; /* still to send in this burst */
	double              sweep_svp1_next;    /* link_now of the next SVP1 */
	double              link_tx_until;      /* no frame may end after this (the burst) */
	uint8_t             tx_svp6_num;        /* SVP6NUM 0..15 of the SVP6 being sent */
	uint32_t            tx_svp6_list[6 * MOBITEX_SVP6_LIST_BLOCKS]; /* its traffic list */
	int                 tx_svp6_n;
	int                 tx_svp6_g7;
	uint8_t             tx_mrm_seq;         /* mobile mode: last seq of our own MRMs, 1..14 */
	/* Link-layer traffic to and from the mobiles (link.c) */
	struct mobitex_mobile *mobiles;         /* every mobile heard or addressed */
	uint32_t            link_rr_man;        /* the mobile served last (round robin) */
	uint8_t  link_dl_seq_last;	/* seq of the last individual MRM sent, to any MAN */
	uint32_t link_dl_seq_last_man;	/* ... and its MAN */
	int                 link_pending;       /* MPAKs queued at this base, all mobiles */
	double              link_now;           /* seconds, advanced by the TX clock */
#define LINK_UL_SLOTS 64
	struct {
		double from, to;                /* link_now, as the answer appears on the uplink */
	}                   link_ul[LINK_UL_SLOTS]; /* expected uplink transmissions, 0/0 = free */
	double              link_shift;         /* measured: end of our frame -> start of the answer */
	double              link_dev;           /* measured: mean deviation of that */
	int                 link_est_n;         /* answers measured, all mobiles */
	uint32_t            link_grant_man;     /* mobile granted the uplink (0 = none) */
	int                 link_grant_tries;   /* ATDs sent for that grant */
	double              link_grant_timer;   /* link_now when the granted MRM is overdue */
	double              link_last_fri;      /* link_now of the last FRI */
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
	uint8_t             tx_free_slots;      /* FRI byte 7 FREE_SLOTS (not used by the Palm) */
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
	double              tx_fri_timer;       /* (unused, FRI now follows SVP directly) */
	int                 tx_fri_pending;     /* 1 = FRI should follow the SVP just sent */
	int                 tx_silence_pending; /* 1 = free-cycle window open, silence frame due */
	double              tx_silence_timer;   /* countdown of the free-cycle window (rand_slots × slot_length × 4ms) */

	/* Channel access (Slotted Aloha) retry state */
	int                 tx_access_retries;      /* Current retry count */
	int                 tx_access_max_retries;  /* Max retries (default 3) */
	double              tx_access_backoff;      /* Current backoff timer (seconds) */

	/* DSP state */
	double              fsk_deviation;
	double              fsk_polarity;
	double              fsk_rx_dc;          /* DC of the demodulated signal (carrier offset), sliced against */
	double              fsk_bitduration;
	double              fsk_bitstep;
	fsk_nrz_mod_t       fsk_mod;                /* TX symbols */
	sample_t           *fsk_tx_buffer;
	int                 fsk_tx_buffer_size;
	int                 fsk_tx_buffer_length;
	int                 fsk_tx_buffer_pos;
	uint64_t            tx_clock;           /* TX samples sent so far (the TX time base) */
	uint64_t            tx_clock_tick;      /* tx_clock at the last mobitex_tx_idle_tick() */
	double              fsk_rx_phase;
	uint8_t             fsk_rx_lastbit;
	uint32_t            fsk_rx_word;        /* 32-bit shift register for sync detection */
	int                 fsk_rx_sync;        /* Nonzero when synced to data blocks */
	int                 fsk_rx_index;       /* Bit index within current block */
	int                 samplerate;

	/* Scrambler state (separate for TX and RX to avoid loopback corruption) */
	uint16_t            scrambler_tx_sr;    /* 9-bit LFSR state for TX */
	uint16_t            scrambler_rx_sr;    /* 9-bit LFSR state for RX */
} mobitex_t;

/* ---- Public API (mobitex.c) ---- */
extern int mobitex_revision_info;
extern int mobitex_svp6_count_mans;
int  mobitex_create(const char *kanal, double rx_frequency, double tx_frequency,
                    const char *device, int use_sdr, int samplerate,
                    double rx_gain, double tx_gain,
                    int tx, int rx,
                    double deviation, double polarity,
                    int scrambling, int ramnet,
                    uint16_t bitsync, int frsync_index,
                    int base_id, int area_id, uint32_t base_man,
                    double svp_interval, int svp_type, int fbi,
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
extern int mobitex_svp2_orders;
struct mobitex_svp3_chan { uint16_t up, down; };
extern struct mobitex_svp3_chan mobitex_svp3_list[30];
extern int mobitex_svp3_list_n;
/* Show a received frame: for an MRM dest_man/sender_man are the MPAK's
 * addressee and sender; for any other frame dest_man is the link-control
 * MAN and sender_man != 0 means it is the sender's (uplink, base mode) */
void mobitex_msg_receive(const char *channel, const char *base_id,
                         uint8_t frame_type, uint32_t dest_man,
                         uint32_t sender_man, const char *message);

void mobitex_rx_frame_complete(mobitex_t *mobitex);
void mobitex_rx_sbf_ack(mobitex_t *mobitex, const uint8_t data[4]);
void mobitex_tx_idle_tick(mobitex_t *mobitex);
/* frame builders used by link.c (into the empty TX buffer) */
void mobitex_tx_mrm_frame(mobitex_t *mobitex, uint32_t lc_man, uint8_t seq, const uint8_t *mpak, int mpak_len, int re);
void mobitex_tx_response_now(mobitex_t *mobitex, uint8_t frame_type, uint32_t dest_man, uint8_t seq_num);
double mobitex_frame_seconds(mobitex_t *mobitex, int blocks);
/* link.c */
extern mobitex_link_params_t mobitex_link_defaults;
void link_mpak_queue(mobitex_t *mobitex, uint32_t dest_man, const uint8_t *mpak, int mpak_len);
void link_switch_mpak(mobitex_t *mobitex, const uint8_t *mpak, int mpak_len);
int  link_mpak_room(mobitex_t *mobitex, uint32_t man);
void link_heard(mobitex_t *mobitex, uint32_t man);
void link_inactive(mobitex_t *mobitex, uint32_t man);
int  link_rx_seq_new(mobitex_t *mobitex, uint32_t man, uint8_t seq, const uint8_t *data, int len);
void link_rx_answer(mobitex_t *mobitex, uint8_t frame_type, uint32_t man, uint8_t seq, uint32_t reb_bitmap);
void link_rx_mrm_bad(mobitex_t *mobitex, uint32_t man, uint8_t seq, int blocks, int bytes_last,
		     const int data[][20], uint32_t bad);
int  link_rx_res(mobitex_t *mobitex, uint32_t man, int blocks, const int data[][20], uint32_t bad,
		 uint8_t *seq, int *mrm_blocks, int *bytes_last, int out[][20]);
int  mobitex_mrm_stream(uint8_t *stream, uint32_t lc_man, uint8_t seq, const uint8_t *mpak, int mpak_len, int *bytes_last, int re);
void mobitex_tx_blocks(mobitex_t *mobitex, const uint8_t *stream, int blocks);
void link_rx_access_request(mobitex_t *mobitex, uint32_t man, int blocks, uint8_t grant);
void link_ack(mobitex_t *mobitex, uint32_t man, uint8_t seq);
void link_rx_mrm(mobitex_t *mobitex, uint32_t man, int good);
void link_reserve(mobitex_t *mobitex, double frame_s, double answer_s);
int  link_uplink_free(mobitex_t *mobitex, struct mobitex_mobile *mo, double frame_s, double answer_s);
int  link_grant_pending(mobitex_t *mobitex);
int  link_downlink_waiting(mobitex_t *mobitex);
int  link_tx(mobitex_t *mobitex, int fri_due);
void link_timers(mobitex_t *mobitex, double elapsed);
void link_destroy(mobitex_t *mobitex);
void link_mode(mobitex_t *mobitex, uint32_t man, int battery);
void link_svp5_sent(mobitex_t *mobitex, uint32_t man, double frame_s);
int  link_svp6_list(mobitex_t *mobitex, uint32_t *list, int max, int *g7);
void link_svp6_sent(mobitex_t *mobitex, const uint32_t *list, int n);
int  link_fits(mobitex_t *mobitex, double frame_s);
uint32_t link_svp5_target(mobitex_t *mobitex);
void mobitex_tx_filler(mobitex_t *mobitex);
int  mobitex_is_mobile_mode(mobitex_t *mobitex);

int msg_receive(const char *text);

#endif /* MOBITEX_H */
