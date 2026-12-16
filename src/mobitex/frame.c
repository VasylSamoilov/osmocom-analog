/* Mobitex frame processing
 *
 * Frame-level FEC, CRC, interleaving, scrambling, and header/block processing.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <limits.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "mobitex.h"
#include "frame.h"

/* Frame sync patterns (18 known network IDs) */
const uint16_t mobitex_frsyncs[18] = {
	0xC4D7, 0xB433, 0xA2F7, 0xEB90, 0xEE16, 0x4BCC, 0x3B48, 0x5D08, 0x146F,
	0x11E9, 0xEB23, 0xEF45, 0x09D7, 0x6877, 0x14DC, 0x10BA, 0xF628, 0x9788
};

/* Reversed polarity frame sync patterns */
const uint16_t mobitex_frevsyncs[18] = {
	0x3B28, 0x4BCC, 0x5D08, 0x146F, 0x11E9, 0xB433, 0xC4B7, 0xA2F7, 0xEB90,
	0xEE16, 0x14DC, 0x10BA, 0xF628, 0x9788, 0xEB23, 0xEF45, 0x09D7, 0x6877
};

/* ---- Bit Scrambler ---- */

void mobitex_scrambler_reset(uint16_t *sr)
{
	*sr = MOBITEX_SCRAMBLER_INIT;
}

int mobitex_scrambler_bit(uint16_t *sr, int scrambling)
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

/* The 4 parity bits of a data byte: from the most significant down, the parity
 * of the byte under each row of the H matrix */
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

/* The syndrome of a codeword with only bit 'position' wrong: a data bit gives
 * its column of the H matrix, a parity bit itself */
static int fec_syndrome_of_bit(int position)
{
	if (position < MOBITEX_FEC_PARITY_BITS)
		return 1 << position;
	return fec_parity((uint8_t)(1 << (position - MOBITEX_FEC_PARITY_BITS)));
}

int mobitex_fec_encode(int data_byte)
{
	uint8_t data = (uint8_t)data_byte;

	return (data << MOBITEX_FEC_PARITY_BITS) | fec_parity(data);
}

/* Corrects a single wrong bit in *codeword. Returns 0 (no error), 1 (one bit
 * corrected) or -1 (more than one bit wrong: not correctable). */
int mobitex_fec_decode(int *codeword)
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

void mobitex_crc_reset(uint16_t *sr, uint16_t *cr)
{
	*sr = MOBITEX_CRC_SR_INIT;
	*cr = MOBITEX_CRC_CR_INIT;
}

void mobitex_crc_bit(uint16_t *sr, uint16_t *cr, int bit)
{
	if (bit & 1)
		*cr ^= *sr;
	if (*sr & MOBITEX_CRC_SR_TOP)
		*sr = (*sr << 1) ^ MOBITEX_CRC_POLY;
	else
		*sr = (*sr << 1);
}

/* The CRC of a data block's bytes, in the shift-register form above */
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

/* The CRC of n bytes: the X.25 FCS. For the 18 bytes of a data block it equals
 * the shift-register form above (whose start values stand for the all-ones start
 * over 144 bits); a short block's 4 bytes need this one. Checked against a RIM
 * 950's coding. */
uint16_t mobitex_crc_bytes(const uint8_t *data, int n)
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

/* The codewords go out column by column: bit j (from the most significant) of
 * codeword i at position j * count + i. A data block has 20 columns, a short
 * block 6. */
static void interleave(const uint16_t *codewords, int count, uint8_t *bits)
{
	int i, j;

	for (i = 0; i < count; i++) {
		for (j = 0; j < MOBITEX_FEC_BITS; j++)
			bits[j * count + i] = (codewords[i] >> (MOBITEX_FEC_BITS - 1 - j)) & 1;
	}
}

static void deinterleave(const uint8_t *bits, int count, uint16_t *codewords)
{
	int i, j;

	for (i = 0; i < count; i++) {
		uint16_t codeword = 0;

		for (j = 0; j < MOBITEX_FEC_BITS; j++)
			codeword = (codeword << 1) | (bits[j * count + i] & 1);
		codewords[i] = codeword;
	}
}

void mobitex_interleave(const uint16_t codewords[MOBITEX_CODEWORDS], uint8_t bits[MOBITEX_BLOCK_BITS])
{
	interleave(codewords, MOBITEX_CODEWORDS, bits);
}

void mobitex_deinterleave(const uint8_t bits[MOBITEX_BLOCK_BITS], uint16_t codewords[MOBITEX_CODEWORDS])
{
	deinterleave(bits, MOBITEX_CODEWORDS, codewords);
}

/* ---- Data Block Processing ---- */

/* An uncorrectable codeword counts as this many bit errors */
#define FEC_UNCORRECTABLE_WEIGHT	2

/* XOR n bits with the scrambler; it runs on across the blocks of a frame */
static void scramble(uint16_t *sr, int scrambling, uint8_t *bits, int n)
{
	int i;

	for (i = 0; i < n; i++)
		bits[i] ^= mobitex_scrambler_bit(sr, scrambling);
}

/* Corrects each codeword; returns the number of bit errors found */
static int fec_decode_all(uint16_t *codewords, int count)
{
	int errors = 0, i, rc;

	for (i = 0; i < count; i++) {
		int codeword = codewords[i];

		rc = mobitex_fec_decode(&codeword);
		errors += rc < 0 ? FEC_UNCORRECTABLE_WEIGHT : rc;
		codewords[i] = codeword;
	}
	return errors;
}

/* A CRC sent as two codewords, the high byte first */
static uint16_t crc_from_codewords(const uint16_t codewords[MOBITEX_CRC_BYTES])
{
	return (uint16_t)(fec_data(codewords[0]) << CHAR_BIT | fec_data(codewords[1]));
}

/* The scrambler must be reset before the first block of a frame */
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

/* The scrambler must be reset before the first block of a frame. Returns 0, or
 * -1 when the CRC does not match; *fec_errors: the bit errors corrected. */
int mobitex_decode_block(mobitex_t *mobitex, const uint8_t bits_in[MOBITEX_BLOCK_BITS],
                         uint8_t data_out[MOBITEX_DATA_BYTES], int *fec_errors)
{
	uint8_t bits[MOBITEX_BLOCK_BITS];
	uint16_t codewords[MOBITEX_CODEWORDS];
	int i;

	memcpy(bits, bits_in, MOBITEX_BLOCK_BITS);
	scramble(&mobitex->scrambler_rx_sr, mobitex->scrambling, bits, MOBITEX_BLOCK_BITS);
	deinterleave(bits, MOBITEX_CODEWORDS, codewords);
	*fec_errors = fec_decode_all(codewords, MOBITEX_CODEWORDS);
	for (i = 0; i < MOBITEX_DATA_BYTES; i++)
		data_out[i] = fec_data(codewords[i]);
	if (block_crc(data_out) != crc_from_codewords(&codewords[MOBITEX_DATA_BYTES]))
		return -1;
	return 0;
}

/*
 * Decode the short block of an extended battery saving short ACK, <SBF_ACK>
 * (docs/mobitex/14-sbf-ack-and-voice.md A.4): 4 data bytes + CRC-16 (the X.25
 * FCS of the 4 bytes, high byte first) as 6 Hamming codewords, interleaved
 * column-wise and whitened as a data block; a RIM 950's: its MAN and 0x20 | seq.
 * The receive scrambler is not advanced (the bits may turn out to be the start of
 * a data block).
 */
int mobitex_decode_short_block(mobitex_t *mobitex, const uint8_t bits_in[MOBITEX_SHORT_BITS],
			       uint8_t data_out[MOBITEX_SHORT_DATA_BYTES], int *fec_errors)
{
	uint16_t sr = mobitex->scrambler_rx_sr;
	uint16_t codewords[MOBITEX_SHORT_CODEWORDS];
	uint8_t bits[MOBITEX_SHORT_BITS];
	int i;

	memcpy(bits, bits_in, MOBITEX_SHORT_BITS);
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

/*
 * Encode a frame header into 24 over-the-air bits.
 *
 * 24-bit layout (matching PDW's shift-register extraction):
 *   bits 0-7:   CB1 data (8 bits, MSB first)
 *   bits 8-15:  CB2 data (8 bits, MSB first)
 *   bits 16-19: CB1 FEC parity (4 bits, MSB first)
 *   bits 20-23: CB2 FEC parity (4 bits, MSB first)
 *
 * PDW's frame_sync() sets bc=25 then immediately decrements to 24,
 * so it collects exactly 24 bits after the framesync match. No spare bit.
 *
 * Control byte 1 data packing:
 *   bits 7-2: Base ID (6 bits)
 *   bits 1-0: upper 2 bits of Area ID
 *
 * Control byte 2 data packing:
 *   bits 7-4: lower 4 bits of Area ID
 *   bits 3-0: CFlags (4 bits)
 */
void mobitex_encode_header(const mobitex_frame_header_t *hdr,
                           uint8_t bits_out[MOBITEX_HEADER_BITS])
{
	uint8_t cb1_data, cb2_data;
	int cb1_codeword, cb2_codeword;
	int i;

	/* Pack fields into two control byte data values */
	cb1_data = ((hdr->base_id & 0x3F) << 2) | ((hdr->area_id >> 4) & 0x03);
	cb2_data = ((hdr->area_id & 0x0F) << 4) | (hdr->cflags & 0x0F);

	/* FEC-encode each control byte (8-bit data → 12-bit codeword) */
	cb1_codeword = mobitex_fec_encode(cb1_data);
	cb2_codeword = mobitex_fec_encode(cb2_data);

	/* 24-bit layout matching PDW's shift-register extraction:
	 *   bits 0-7:   CB1 data (MSB first)
	 *   bits 8-15:  CB2 data (MSB first)
	 *   bits 16-19: CB1 FEC parity (MSB first)
	 *   bits 20-23: CB2 FEC parity (MSB first)
	 *
	 * PDW's frame_sync() sets bc=25 then immediately decrements to 24,
	 * so it collects exactly 24 bits after the framesync match. There is
	 * no spare bit — the 24 bits are two 12-bit FEC codewords laid out
	 * as [data1(8)][data2(8)][parity1(4)][parity2(4)]. */

	/* Bits 0-7: CB1 data (MSB first) */
	for (i = 0; i < 8; i++)
		bits_out[i] = (cb1_data >> (7 - i)) & 1;

	/* Bits 8-15: CB2 data (MSB first) */
	for (i = 0; i < 8; i++)
		bits_out[8 + i] = (cb2_data >> (7 - i)) & 1;

	/* Bits 16-19: CB1 FEC parity (MSB first) */
	for (i = 0; i < 4; i++)
		bits_out[16 + i] = ((cb1_codeword & 0x0F) >> (3 - i)) & 1;

	/* Bits 20-23: CB2 FEC parity (MSB first) */
	for (i = 0; i < 4; i++)
		bits_out[20 + i] = ((cb2_codeword & 0x0F) >> (3 - i)) & 1;
}

/*
 * Decode a frame header from 24 over-the-air bits.
 *
 * 24-bit layout (no spare bit, matching PDW's actual extraction):
 *   bits 0-7:   CB1 data (8 bits, MSB first)
 *   bits 8-15:  CB2 data (8 bits, MSB first)
 *   bits 16-19: CB1 FEC parity (4 bits, MSB first)
 *   bits 20-23: CB2 FEC parity (4 bits, MSB first)
 *
 * Reconstructs the two 12-bit FEC codewords, FEC-decodes each, and
 * extracts the header fields.
 *
 * On FEC failure, retains the previous Base ID in hdr (per PDW behavior).
 *
 * Returns 0 on success, -1 on FEC failure.
 */
int mobitex_decode_header(const uint8_t bits_in[MOBITEX_HEADER_BITS],
                          mobitex_frame_header_t *hdr)
{
	int cb1_codeword, cb2_codeword;
	int cb1_data_bits, cb2_data_bits;
	int cb1_parity, cb2_parity;
	int fec1, fec2;
	uint8_t prev_base_id;
	int i;

	/* Extract CB1 data (8 bits) from bits 0-7 */
	cb1_data_bits = 0;
	for (i = 0; i < 8; i++)
		cb1_data_bits = (cb1_data_bits << 1) | (bits_in[i] & 1);

	/* Extract CB2 data (8 bits) from bits 8-15 */
	cb2_data_bits = 0;
	for (i = 0; i < 8; i++)
		cb2_data_bits = (cb2_data_bits << 1) | (bits_in[8 + i] & 1);

	/* Extract CB1 parity (4 bits) from bits 16-19 */
	cb1_parity = 0;
	for (i = 0; i < 4; i++)
		cb1_parity = (cb1_parity << 1) | (bits_in[16 + i] & 1);

	/* Extract CB2 parity (4 bits) from bits 20-23 */
	cb2_parity = 0;
	for (i = 0; i < 4; i++)
		cb2_parity = (cb2_parity << 1) | (bits_in[20 + i] & 1);

	/* Reconstruct 12-bit FEC codewords: [data(8) << 4 | parity(4)] */
	cb1_codeword = (cb1_data_bits << 4) | cb1_parity;
	cb2_codeword = (cb2_data_bits << 4) | cb2_parity;

	/* Save previous Base ID in case FEC fails */
	prev_base_id = hdr->base_id;

	/* FEC-decode each control byte */
	fec1 = mobitex_fec_decode(&cb1_codeword);
	fec2 = mobitex_fec_decode(&cb2_codeword);

	if (fec1 < 0 || fec2 < 0) {
		/* Uncorrectable FEC error: retain previous Base ID */
		hdr->base_id = prev_base_id;
		return -1;
	}

	/* Extract corrected data bytes */
	cb1_data_bits = (cb1_codeword >> 4) & 0xFF;
	cb2_data_bits = (cb2_codeword >> 4) & 0xFF;

	/* Unpack header fields */
	hdr->base_id = (cb1_data_bits >> 2) & 0x3F;
	hdr->area_id = ((cb1_data_bits & 0x03) << 4) | ((cb2_data_bits >> 4) & 0x0F);
	hdr->cflags  = cb2_data_bits & 0x0F;
	hdr->parity  = (cb1_codeword & 0x0F) << 4 | (cb2_codeword & 0x0F);

	return 0;
}

/* ---- Link Control ----
 * Bytes 0-5 of the primary block (layout in mobitex.h). These helpers code
 * byte 4 as bytes_last << 4 | seq; FRI/SVP/TST read it as priority (bits
 * 7-5) / mask (bits 4-0) instead, so their builders choose seq 8 and
 * bytes_last 1 or 17 to get 0x18 (priority 0, all mobiles). Uplink, the
 * MAN is the sender's; ABD byte 4 is the number of blocks wanted. */

void mobitex_parse_link_control(const uint8_t block[20],
                                mobitex_link_control_t *lc)
{
	lc->man          = ((uint32_t)block[0] << 16) | ((uint32_t)block[1] << 8) | block[2];
	lc->frame_id     = block[3] & 0x1F;
	lc->seq_num      = block[4] & 0x0F;
	lc->bytes_last   = (((block[3] >> 5) & 0x01) << 4) | ((block[4] >> 4) & 0x0F);
	lc->block_length = block[5];
}

void mobitex_build_link_control(const mobitex_link_control_t *lc,
                                uint8_t block[20])
{
	block[0] = (lc->man >> 16) & 0xFF;
	block[1] = (lc->man >> 8) & 0xFF;
	block[2] = lc->man & 0xFF;
	block[3] = (lc->frame_id & 0x1F) | (((lc->bytes_last >> 4) & 0x01) << 5);
	block[4] = (lc->seq_num & 0x0F) | ((lc->bytes_last & 0x0F) << 4);
	block[5] = lc->block_length;
}

/* ---- MPAK Header ---- */

void mobitex_parse_mpak_header(const uint8_t block[20],
                               mobitex_mpak_header_t *mpak)
{
	/* Bytes 6-8: Sender MAN (24 bits) — MIS octets 1-3 */
	mpak->sender_man   = ((uint32_t)block[6] << 16) | ((uint32_t)block[7] << 8) | block[8];
	/* Bytes 9-11: addressee MAN (24 bits) — MIS octets 4-6 */
	mpak->dest_man     = ((uint32_t)block[9] << 16) | ((uint32_t)block[10] << 8) | block[11];

	/* Byte 12: MIS octet 7 — subscription flags + traffic state
	 *   bits 7-5: traffic state (3 bits, values 0-6)
	 *   bit 4:    reserve flag (0)
	 *   bit 3:    UNKNOWN_F
	 *   bit 2:    SENDLIST_F (address list included)
	 *   bit 1:    POSACK_F (positive acknowledgement requested)
	 *   bit 0:    MAILBOX_F (may be placed in network mailbox) */
	mpak->traffic_state = (block[12] >> 5) & 0x07;
	mpak->reserve_f     = (block[12] >> 4) & 0x01;
	mpak->unknown_f     = (block[12] >> 3) & 0x01;
	mpak->sendlist_f    = (block[12] >> 2) & 0x01;
	mpak->posack_f      = (block[12] >> 1) & 0x01;
	mpak->mailbox_f     = (block[12] >> 0) & 0x01;
	mpak->address_list  = mpak->sendlist_f; /* backward compat alias */

	/* Byte 13: MIS octet 8 — packet class, external flag, packet type
	 *   bits 7-6: packet class (2 bits: 0=PSUBCOM, 3=DTESERV)
	 *   bit 5:    EXTERN_F (external network traffic)
	 *   bits 4-0: packet type (5 bits) */
	mpak->mpak_class   = (block[13] >> 6) & 0x03;
	mpak->extern_f     = (block[13] >> 5) & 0x01;
	mpak->mpak_type    = block[13] & 0x1F;

	/* Byte 17 (MPAK byte 11): Higher Protocol ID, for HPDATA only (for other
	 * types it is a payload byte) */
	mpak->hpid         = block[17];
}

/* Not used by the base, which builds MPAKs as one stream (mobitex_mpak_build()
 * in mobitex.c): this writes the HPDATA layout, bytes 14-16 zero and the HPID
 * at byte 17, which for any other type would overwrite payload bytes. */
void mobitex_build_mpak_header(const mobitex_mpak_header_t *mpak,
                               uint8_t block[20])
{
	/* Bytes 6-8: Sender MAN (24 bits) — MIS octets 1-3 */
	block[6]  = (mpak->sender_man >> 16) & 0xFF;
	block[7]  = (mpak->sender_man >> 8) & 0xFF;
	block[8]  = mpak->sender_man & 0xFF;
	/* Bytes 9-11: addressee MAN (24 bits) — MIS octets 4-6 */
	block[9]  = (mpak->dest_man >> 16) & 0xFF;
	block[10] = (mpak->dest_man >> 8) & 0xFF;
	block[11] = mpak->dest_man & 0xFF;

	/* Byte 12: MIS octet 7 — traffic state (bits 7-5) + flags (bits 4-0) */
	block[12] = ((mpak->traffic_state & 0x07) << 5)
	          | ((mpak->reserve_f & 0x01) << 4)
	          | ((mpak->unknown_f & 0x01) << 3)
	          | ((mpak->sendlist_f & 0x01) << 2)
	          | ((mpak->posack_f & 0x01) << 1)
	          | ((mpak->mailbox_f & 0x01) << 0);

	/* Byte 13: MIS octet 8 — class (bits 7-6) + EXTERN_F (bit 5) + type (bits 4-0) */
	block[13] = ((mpak->mpak_class & 0x03) << 6)
	          | ((mpak->extern_f & 0x01) << 5)
	          | (mpak->mpak_type & 0x1F);

	block[14] = 0; /* MPAK bytes 8-10: the first payload bytes (HPDATA: time) */
	block[15] = 0;
	block[16] = 0;
	block[17] = mpak->hpid;
}

/* ---- Frame Sync ---- */

int mobitex_match_frsync(uint16_t word, int *index)
{
	int i;

	for (i = 0; i < 18; i++) {
		if (word == mobitex_frsyncs[i]) {
			*index = i;
			return 1;
		}
		if (word == mobitex_frevsyncs[i]) {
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
