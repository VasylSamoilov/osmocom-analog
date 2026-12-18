/* Mobitex frame processing
 *
 * Frame-level FEC, CRC, interleaving, scrambling, and header/block processing.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>
#include <osmocom/core/bit32gen.h>
#include "../libsample/sample.h"
#include "mobitex.h"
#include "frame.h"

/* Frame sync words, one per network ID. A receiver with reversed polarity sees each word inverted. */
const uint16_t mobitex_frsyncs[MOBITEX_FRSYNC_COUNT] = {
	0xC4D7, 0xB433, 0xA2F7, 0xEB90, 0xEE16, 0x4BCC, 0x3B48, 0x5D08, 0x146F,
	0x11E9, 0xEB23, 0xEF45, 0x09D7, 0x6877, 0x14DC, 0x10BA, 0xF628, 0x9788
};

/* ---- Bit Scrambler ---- */

void mobitex_scrambler_reset(uint16_t *sr)
{
	*sr = MOBITEX_SCRAMBLER_INIT;
}

static int mobitex_scrambler_bit(uint16_t *sr, int scrambling)
{
	int output;

	if (!scrambling)
		return 0;

	/* XOR taps at bit positions 0 and 4 (positions 1 and 5, 1-indexed) */
	output = (*sr & 1) ^ ((*sr >> MOBITEX_SCRAMBLER_TAP1) & 1);

	/* Shift right and feed output into MSB (bit 8) */
	*sr >>= 1;
	*sr |= (output << MOBITEX_SCRAMBLER_TAP2);

	return output;
}

/* ---- FEC (12,8) Hamming ---- */

#define FEC_CODEWORD_MASK	((1 << MOBITEX_FEC_BITS) - 1)
#define FEC_PARITY_MASK		((1 << MOBITEX_FEC_PARITY_BITS) - 1)

/* The data byte of a codeword (its upper 8 bits) */
static uint8_t fec_data(int codeword)
{
	return (uint8_t)(codeword >> MOBITEX_FEC_PARITY_BITS);
}

/* Compute the 4 parity bits of a data byte, one per row of the H matrix (H3 first). */
static int fec_parity(uint8_t data_byte)
{
	static const uint8_t h_rows[MOBITEX_FEC_PARITY_BITS] = {
		MOBITEX_FEC_H3, MOBITEX_FEC_H2, MOBITEX_FEC_H1, MOBITEX_FEC_H0
	};
	int parity = 0;
	int row;

	for (row = 0; row < MOBITEX_FEC_PARITY_BITS; row++)
		parity = (parity << 1) | __builtin_parity(data_byte & h_rows[row]);
	return parity;
}

/* The syndrome that a wrong bit at this position produces. */
static int fec_syndrome_of_bit(int position)
{
	if (position < MOBITEX_FEC_PARITY_BITS)
		return 1 << position;
	return fec_parity((uint8_t)(1 << (position - MOBITEX_FEC_PARITY_BITS)));
}

static int mobitex_fec_encode(int data_byte)
{
	uint8_t data = (uint8_t)data_byte;

	return (data << MOBITEX_FEC_PARITY_BITS) | fec_parity(data);
}

/* Correct a single wrong bit in the codeword.
 * Returns 0 if it was correct, 1 if one bit was corrected, -1 if it cannot be corrected. */
static int mobitex_fec_decode(int *codeword)
{
	int received = *codeword & FEC_CODEWORD_MASK;
	int syndrome = fec_parity(fec_data(received)) ^ (received & FEC_PARITY_MASK);
	int position;

	if (syndrome == 0)
		return 0;
	for (position = MOBITEX_FEC_BITS - 1; position >= 0; position--) {
		if (fec_syndrome_of_bit(position) == syndrome) {
			*codeword = received ^ (1 << position);
			return 1;
		}
	}
	return -1;
}

/* ---- CRC-16 ---- */

static void mobitex_crc_reset(uint16_t *sr, uint16_t *cr)
{
	*sr = MOBITEX_CRC_SR_INIT;
	*cr = MOBITEX_CRC_CR_INIT;
}

static void mobitex_crc_bit(uint16_t *sr, uint16_t *cr, int bit)
{
	if (bit & 1)
		*cr ^= *sr;
	if (*sr & MOBITEX_CRC_SR_TOP)
		*sr = (*sr << 1) ^ MOBITEX_CRC_POLY;
	else
		*sr = (*sr << 1);
}

/* Compute the CRC of a data block's 18 bytes. */
static uint16_t block_crc(const uint8_t data[MOBITEX_DATA_BYTES])
{
	uint16_t crc_sr, crc_cr;
	int i, bit;

	mobitex_crc_reset(&crc_sr, &crc_cr);
	for (i = 0; i < MOBITEX_DATA_BYTES; i++) {
		for (bit = 0; bit < CHAR_BIT; bit++)
			mobitex_crc_bit(&crc_sr, &crc_cr, data[i] >> bit);
	}
	return crc_cr;
}

/* Compute the CRC of any number of bytes (the X.25 FCS). For 18 bytes it equals block_crc(). */
static uint16_t mobitex_crc_bytes(const uint8_t *data, int n)
{
	uint16_t crc = MOBITEX_CRC_X25_INIT;
	int i, bit;

	for (i = 0; i < n; i++) {
		crc ^= data[i];
		for (bit = 0; bit < CHAR_BIT; bit++)
			crc = (crc & 1) ? (crc >> 1) ^ MOBITEX_CRC_X25_POLY : crc >> 1;
	}
	return crc ^ MOBITEX_CRC_X25_INIT;
}

/* ---- Interleaving ---- */

/* Interleave the codewords: send bit j of every codeword, then bit j+1, starting with the
 * most significant bit. A data block has 20 codewords, a short block 6. */
static void interleave(const uint16_t *codewords, int count, uint8_t *bits)
{
	int i, j;

	for (i = 0; i < count; i++) {
		for (j = 0; j < MOBITEX_FEC_BITS; j++)
			bits[(size_t)j * count + i] = (codewords[i] >> (MOBITEX_FEC_BITS - 1 - j)) & 1;
	}
}

static void deinterleave(const uint8_t *bits, int count, uint16_t *codewords)
{
	int i, j;

	for (i = 0; i < count; i++) {
		uint16_t codeword = 0;

		for (j = 0; j < MOBITEX_FEC_BITS; j++)
			codeword = (codeword << 1) | (bits[(size_t)j * count + i] & 1);
		codewords[i] = codeword;
	}
}

/* ---- Data Block Processing ---- */

/* An uncorrectable codeword counts as this many bit errors */
#define FEC_UNCORRECTABLE_WEIGHT	2

/* Scramble (or descramble) n bits. The scrambler continues across the blocks of a frame. */
static void scramble(uint16_t *sr, int scrambling, uint8_t *bits, int n)
{
	int i;

	for (i = 0; i < n; i++)
		bits[i] ^= mobitex_scrambler_bit(sr, scrambling);
}

/* Correct every codeword and return the number of bit errors found. */
static int fec_decode_all(uint16_t *codewords, int count)
{
	int errors = 0, i;

	for (i = 0; i < count; i++) {
		int codeword = codewords[i];
		int rc = mobitex_fec_decode(&codeword);

		errors += rc < 0 ? FEC_UNCORRECTABLE_WEIGHT : rc;
		codewords[i] = codeword;
	}
	return errors;
}

/* Read the CRC from its two codewords (high byte first). */
static uint16_t crc_from_codewords(const uint16_t codewords[MOBITEX_CRC_BYTES])
{
	return (uint16_t)(fec_data(codewords[0]) << CHAR_BIT | fec_data(codewords[1]));
}

/* Encode a data block. Reset the scrambler before the first block of a frame. */
int mobitex_encode_block(mobitex_t *mobitex, const uint8_t data[MOBITEX_DATA_BYTES],
                         uint8_t bits_out[MOBITEX_BLOCK_BITS])
{
	uint16_t codewords[MOBITEX_CODEWORDS];
	uint16_t crc = block_crc(data);
	int i;

	for (i = 0; i < MOBITEX_DATA_BYTES; i++)
		codewords[i] = mobitex_fec_encode(data[i]);
	codewords[MOBITEX_DATA_BYTES] = mobitex_fec_encode((uint8_t)(crc >> CHAR_BIT));
	codewords[MOBITEX_DATA_BYTES + 1] = mobitex_fec_encode((uint8_t)crc);
	interleave(codewords, MOBITEX_CODEWORDS, bits_out);
	scramble(&mobitex->scrambler_tx_sr, mobitex->scrambling, bits_out, MOBITEX_BLOCK_BITS);
	return 0;
}

/* Decode a data block. Reset the scrambler before the first block of a frame.
 * Returns 0, or -1 if the CRC does not match; *fec_errors is set to the bit errors corrected. */
int mobitex_decode_block(mobitex_t *mobitex, const uint8_t bits_in[MOBITEX_BLOCK_BITS],
                         uint8_t data_out[MOBITEX_DATA_BYTES], int *fec_errors)
{
	uint8_t bits[MOBITEX_BLOCK_BITS];
	uint16_t codewords[MOBITEX_CODEWORDS];
	int i;

	memcpy(bits, bits_in, sizeof(bits));
	scramble(&mobitex->scrambler_rx_sr, mobitex->scrambling, bits, MOBITEX_BLOCK_BITS);
	deinterleave(bits, MOBITEX_CODEWORDS, codewords);
	*fec_errors = fec_decode_all(codewords, MOBITEX_CODEWORDS);
	for (i = 0; i < MOBITEX_DATA_BYTES; i++)
		data_out[i] = fec_data(codewords[i]);
	if (block_crc(data_out) != crc_from_codewords(&codewords[MOBITEX_DATA_BYTES]))
		return -1;
	return 0;
}

/* Decode the short block of an extended battery saving short ACK (SBF_ACK): 4 data bytes and
 * a 2-byte CRC, coded like a data block. The receive scrambler is not advanced.
 * (docs/mobitex/14-sbf-ack-and-voice.md A.4) */
int mobitex_decode_short_block(const mobitex_t *mobitex, const uint8_t bits_in[MOBITEX_SHORT_BITS],
			       uint8_t data_out[MOBITEX_SHORT_DATA_BYTES], int *fec_errors)
{
	uint16_t sr = mobitex->scrambler_rx_sr;
	uint16_t codewords[MOBITEX_SHORT_CODEWORDS];
	uint8_t bits[MOBITEX_SHORT_BITS];
	int i;

	memcpy(bits, bits_in, sizeof(bits));
	scramble(&sr, mobitex->scrambling, bits, MOBITEX_SHORT_BITS);
	deinterleave(bits, MOBITEX_SHORT_CODEWORDS, codewords);
	*fec_errors = fec_decode_all(codewords, MOBITEX_SHORT_CODEWORDS);
	for (i = 0; i < MOBITEX_SHORT_DATA_BYTES; i++)
		data_out[i] = fec_data(codewords[i]);
	if (mobitex_crc_bytes(data_out, MOBITEX_SHORT_DATA_BYTES)
	    != crc_from_codewords(&codewords[MOBITEX_SHORT_DATA_BYTES]))
		return -1;
	return 0;
}

/* ---- Frame Header ---- */

/* The area ID is split over the two control bytes of the header. */
#define FIELD_MASK(bits)	((1 << (bits)) - 1)
#define AREA_LOW_BITS		(CHAR_BIT - MOBITEX_CFLAGS_BITS)	/* in control byte 2 */
#define AREA_HIGH_BITS		(MOBITEX_AREA_ID_BITS - AREA_LOW_BITS)	/* in control byte 1 */

/* Positions of the header's parts within its 24 bits */
enum header_position {
	HEADER_CONTROL1	= 0,
	HEADER_CONTROL2	= CHAR_BIT,
	HEADER_PARITY1	= 2 * CHAR_BIT,
	HEADER_PARITY2	= HEADER_PARITY1 + MOBITEX_FEC_PARITY_BITS,
};

/* Write n bits of a value, most significant bit first. */
static void put_bits(uint8_t *bits, unsigned int value, int n)
{
	int i;

	for (i = 0; i < n; i++)
		bits[i] = (value >> (n - 1 - i)) & 1;
}

/* Read n bits as a value, most significant bit first. */
static unsigned int get_bits(const uint8_t *bits, int n)
{
	unsigned int value = 0;
	int i;

	for (i = 0; i < n; i++)
		value = (value << 1) | (bits[i] & 1);
	return value;
}

/* Encode the frame header. Control byte 1 holds the base ID and the high bits of the area ID,
 * control byte 2 the low bits of the area ID and the CFlags. Both bytes are sent first,
 * then their two 4-bit parities. */
void mobitex_encode_header(const mobitex_frame_header_t *hdr,
                           uint8_t bits_out[MOBITEX_HEADER_BITS])
{
	uint8_t control1 = (uint8_t)((hdr->base_id & FIELD_MASK(MOBITEX_BASE_ID_BITS)) << AREA_HIGH_BITS
				     | ((hdr->area_id >> AREA_LOW_BITS) & FIELD_MASK(AREA_HIGH_BITS)));
	uint8_t control2 = (uint8_t)((hdr->area_id & FIELD_MASK(AREA_LOW_BITS)) << MOBITEX_CFLAGS_BITS
				     | (hdr->cflags & FIELD_MASK(MOBITEX_CFLAGS_BITS)));

	put_bits(bits_out + HEADER_CONTROL1, control1, CHAR_BIT);
	put_bits(bits_out + HEADER_CONTROL2, control2, CHAR_BIT);
	put_bits(bits_out + HEADER_PARITY1, fec_parity(control1), MOBITEX_FEC_PARITY_BITS);
	put_bits(bits_out + HEADER_PARITY2, fec_parity(control2), MOBITEX_FEC_PARITY_BITS);
}

/* Decode the frame header. Returns 0, or -1 if a control byte cannot be corrected
 * (the header is then left unchanged). */
int mobitex_decode_header(const uint8_t bits_in[MOBITEX_HEADER_BITS],
                          mobitex_frame_header_t *hdr)
{
	int codeword1 = (int)(get_bits(bits_in + HEADER_CONTROL1, CHAR_BIT) << MOBITEX_FEC_PARITY_BITS
			      | get_bits(bits_in + HEADER_PARITY1, MOBITEX_FEC_PARITY_BITS));
	int codeword2 = (int)(get_bits(bits_in + HEADER_CONTROL2, CHAR_BIT) << MOBITEX_FEC_PARITY_BITS
			      | get_bits(bits_in + HEADER_PARITY2, MOBITEX_FEC_PARITY_BITS));
	uint8_t control1, control2;

	if (mobitex_fec_decode(&codeword1) < 0 || mobitex_fec_decode(&codeword2) < 0)
		return -1;
	control1 = fec_data(codeword1);
	control2 = fec_data(codeword2);
	hdr->base_id = control1 >> AREA_HIGH_BITS;
	hdr->area_id = (uint8_t)((control1 & FIELD_MASK(AREA_HIGH_BITS)) << AREA_LOW_BITS
				 | control2 >> MOBITEX_CFLAGS_BITS);
	hdr->cflags  = control2 & FIELD_MASK(MOBITEX_CFLAGS_BITS);
	return 0;
}

/* ---- Link Control ----
 * The link control is the first 6 bytes of a frame's first block: the MAN, the frame type, the
 * sequence number, the number of bytes used in the last block and the number of blocks. In FRI,
 * SVP and TST frames byte 4 means something else (priority and address mask): their senders
 * pick a sequence number of 8 and a last-block length of 1 or 17, which gives the byte 0x18
 * (priority 0, all mobiles). In an access request (ABD) byte 4 is the number of blocks the mobile
 * wants to send. Sent by a mobile, the MAN is its own. */

void mobitex_parse_link_control(const uint8_t block[MOBITEX_BLOCK_BYTES],
                                mobitex_link_control_t *lc)
{
	uint8_t type = block[MOBITEX_LC_TYPE], seq = block[MOBITEX_LC_SEQ];

	lc->man          = osmo_load32be_ext_2(block + MOBITEX_LC_MAN, MOBITEX_MAN_BYTES);
	lc->frame_id     = type & MOBITEX_LC_TYPE_MASK;
	lc->seq_num      = seq & MOBITEX_LC_NIBBLE_MASK;
	lc->bytes_last   = ((type & MOBITEX_LC_BYTES_LAST_HIGH) ? 1 << MOBITEX_LC_NIBBLE_BITS : 0)
			 | seq >> MOBITEX_LC_NIBBLE_BITS;
	lc->block_length = block[MOBITEX_LC_BLOCKS];
}

void mobitex_build_link_control(const mobitex_link_control_t *lc,
                                uint8_t block[MOBITEX_BLOCK_BYTES])
{
	osmo_store32be_ext(lc->man, block + MOBITEX_LC_MAN, MOBITEX_MAN_BYTES);
	block[MOBITEX_LC_TYPE]   = (lc->frame_id & MOBITEX_LC_TYPE_MASK)
				 | ((lc->bytes_last >> MOBITEX_LC_NIBBLE_BITS) & 1 ? MOBITEX_LC_BYTES_LAST_HIGH : 0);
	block[MOBITEX_LC_SEQ]    = (lc->seq_num & MOBITEX_LC_NIBBLE_MASK)
				 | (lc->bytes_last & MOBITEX_LC_NIBBLE_MASK) << MOBITEX_LC_NIBBLE_BITS;
	block[MOBITEX_LC_BLOCKS] = lc->block_length;
}

/* ---- MPAK Header ---- */

/* Parse the MPAK header: sender, addressee, flags, class and type (MIS octets 1-8).
 * The HPID is only valid for HPDATA; for other types that byte is payload. */
void mobitex_parse_mpak_header(const uint8_t block[MOBITEX_BLOCK_BYTES],
                               mobitex_mpak_header_t *mpak)
{
	uint8_t flags = block[MOBITEX_MPAK_FLAGS], class_type = block[MOBITEX_MPAK_CLASS_TYPE];

	mpak->sender_man    = osmo_load32be_ext_2(block + MOBITEX_MPAK_SENDER, MOBITEX_MAN_BYTES);
	mpak->dest_man      = osmo_load32be_ext_2(block + MOBITEX_MPAK_ADDRESSEE, MOBITEX_MAN_BYTES);
	mpak->traffic_state = (flags >> MPAK_TRAFFIC_STATE_SHIFT) & MPAK_TRAFFIC_STATE_MASK;
	mpak->reserve_f     = !!(flags & MPAK_FLAG_RESERVE);
	mpak->unknown_f     = !!(flags & MPAK_FLAG_UNKNOWN);
	mpak->sendlist_f    = !!(flags & MPAK_FLAG_SENDLIST);
	mpak->posack_f      = !!(flags & MPAK_FLAG_POSACK);
	mpak->mailbox_f     = !!(flags & MPAK_FLAG_MAILBOX);
	mpak->mpak_class    = (class_type >> MPAK_CLASS_SHIFT) & MPAK_CLASS_MASK;
	mpak->extern_f      = !!(class_type & MPAK_FLAG_EXTERN);
	mpak->mpak_type     = class_type & MPAK_TYPE_MASK;
	mpak->hpid          = block[MOBITEX_MPAK_HPID];
}

/* ---- Frame Sync ---- */

/* Find the network whose frame sync word matches: only the wanted network's word, or any network's
 * with wanted -1. Half of the words are the inverses of others, so a word of such a pair is taken
 * for the wanted network in either polarity; with any network, for the lower index of the pair.
 * Returns 1 for normal polarity, -1 for reversed polarity, or 0 if no word matches. */
int mobitex_match_frsync(uint16_t word, int wanted, int *index)
{
	int i;

	for (i = 0; i < MOBITEX_FRSYNC_COUNT; i++) {
		if (wanted >= 0 && i != wanted)
			continue;
		if (word == mobitex_frsyncs[i]) {
			*index = i;
			return 1;
		}
		if (word == (uint16_t)~mobitex_frsyncs[i]) {
			*index = i;
			return -1;
		}
	}
	return 0;
}

/* ---- Frequency Mapping ---- */

typedef struct mobitex_fbi_entry {
	int    fbi;             /* FBI code */
	double base_freq_mhz;  /* Base frequency in MHz */
	double spacing_mhz;    /* Channel spacing in MHz */
} mobitex_fbi_entry_t;

static const mobitex_fbi_entry_t mobitex_fbi_table[] = {
	{ 0, 819.0,  0.00625 },  /* 800 MHz band, 6.25 kHz spacing */
	{ 3, 380.0,  0.0125  },  /* 400 MHz band, 12.5 kHz spacing (same as FBI 5) */
	{ 4, 890.0,  0.0125  },  /* 900 MHz band, 12.5 kHz spacing */
	{ 5, 380.0,  0.0125  },  /* 400 MHz band, 12.5 kHz spacing */
};

double mobitex_fbi_to_freq(int fbi, int channel_number)
{
	size_t i;

	for (i = 0; i < sizeof(mobitex_fbi_table) / sizeof(mobitex_fbi_table[0]); i++) {
		if (mobitex_fbi_table[i].fbi == fbi)
			return mobitex_fbi_table[i].base_freq_mhz + channel_number * mobitex_fbi_table[i].spacing_mhz;
	}

	return -1.0;
}
