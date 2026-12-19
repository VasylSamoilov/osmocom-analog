/* Mobitex signal processing
 *
 * The transmitter turns bits into 2-level FSK with cosine ramps between the levels. The receiver
 * demodulates the FM signal into bits with a DC tracker and a bit clock, searches the bit stream
 * for the bit sync and frame sync, and collects the frame header and the data blocks.
 */

#define CHAN mobitex->sender.kanal

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <osmocom/core/logging.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libfsk/fsk_nrz.h"
#include "mobitex.h"
#include "frame.h"
#include "dsp.h"
#include "explain.h"

/* The modulator's deviation and the receiver's limit: the nominal deviation is 1.0. */
#define DSP_DEVIATION		1.0

/* The transmit buffer holds the longest frame: 200 bits of room for the bit sync, frame sync and
 * header, then MOBITEX_MAX_BLOCKS data blocks, the ramp from the carrier, and 10 samples to spare. */
#define TX_HEAD_BITS		200
#define TX_SPARE_SAMPLES	10

/* Between frames the carrier is sent without modulation, in steps of the length of a header-only
 * frame, after each of which the next frame is chosen. The deviation goes from the last level of a
 * frame to the centre, and from the centre back to it before the next frame, in a cosine ramp of
 * one bit. */
#define TX_CARRIER_STEP_BITS	(MOBITEX_BITSYNC_BITS + MOBITEX_FRSYNC_BITS + MOBITEX_HEADER_BITS)
#define TX_RAMP_BITS		1

/* The modulator takes a word of bits, the first bit in the most significant bit. */
#define TX_FIRST_BIT		0x80000000U

/* DC tracking of the demodulated signal, as a time constant in bits: fast while searching for
 * the sync (the bit sync is balanced), slow inside a frame (the blocks are scrambled). */
#define RX_DC_HUNT_BITS		16.0
#define RX_DC_FRAME_BITS	64.0

/* The bit clock: a phase from 0 to 1 per bit. A bit edge is at phase 0.5, the bit is sampled
 * when the phase wraps (mid-bit). Each transition pulls the phase towards the edge by the gain. */
#define RX_EDGE_PHASE		0.5
#define RX_DPLL_GAIN		0.35

/* The sync search requires only the last 8 bits of the bit sync before the frame sync: the first
 * bits of a burst go into the settling of the DC tracker and the bit clock. */
#define RX_BITSYNC_MATCH_BITS	8
#define RX_BITSYNC_MATCH_MASK	((1U << RX_BITSYNC_MATCH_BITS) - 1)
#define RX_FRSYNC_MASK		((1U << MOBITEX_FRSYNC_BITS) - 1)

/* Init transceiver instance. */
int dsp_init_sender(mobitex_t *mobitex, int samplerate, double deviation, double polarity)
{
	LOGP_CHAN(DDSP, LOGL_DEBUG, "Init DSP for transceiver.\n");

	sender_set_fm(&mobitex->sender, deviation, MOBITEX_MAX_MODULATION_HZ,
		      deviation, MOBITEX_MAX_MODULATION_HZ);

	mobitex->fsk_bitduration = (double)samplerate / (double)MOBITEX_BAUD;
	mobitex->fsk_bitstep = 1.0 / mobitex->fsk_bitduration;
	LOGP_CHAN(DDSP, LOGL_DEBUG, "Use %.4f samples for one bit duration @ %d.\n", mobitex->fsk_bitduration,
		  mobitex->sender.samplerate);

	mobitex->fsk_tx_buffer_size = (int)(mobitex->fsk_bitduration
					    * (TX_HEAD_BITS + MOBITEX_MAX_BLOCKS * MOBITEX_BLOCK_BITS + TX_RAMP_BITS)
					    + TX_SPARE_SAMPLES);
	mobitex->fsk_tx_buffer = calloc(mobitex->fsk_tx_buffer_size, sizeof(sample_t));
	if (!mobitex->fsk_tx_buffer) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "No memory!\n");
		dsp_cleanup_sender(mobitex);
		return -ENOMEM;
	}

	mobitex->fsk_deviation = DSP_DEVIATION;
	mobitex->fsk_polarity = polarity;
	fsk_nrz_mod_init(&mobitex->fsk_mod, samplerate, (double)MOBITEX_BAUD, mobitex->fsk_deviation, polarity);

	mobitex->fsk_rx_phase = 0;
	mobitex->fsk_rx_lastbit = 0;
	mobitex->fsk_rx_word = 0;
	mobitex->fsk_rx_state = MOBITEX_RX_HUNT;
	mobitex->fsk_rx_index = 0;

	mobitex->samplerate = samplerate;

	return 0;
}

/* Cleanup transceiver instance. */
void dsp_cleanup_sender(mobitex_t *mobitex)
{
	LOGP_CHAN(DDSP, LOGL_DEBUG, "Cleanup DSP for transceiver.\n");

	if (mobitex->fsk_tx_buffer) {
		free(mobitex->fsk_tx_buffer);
		mobitex->fsk_tx_buffer = NULL;
	}
}

/* A cosine ramp of the deviation over one bit, from the level from to the level to. Returns the
 * number of samples written. */
static int tx_ramp(const mobitex_t *mobitex, sample_t from, sample_t to, sample_t *spl)
{
	int samples = (int)lround(mobitex->fsk_bitduration * TX_RAMP_BITS);
	int i;

	/* the weight of from goes from 1 to 0 as cos², sampled in the middle of each sample */
	for (i = 0; i < samples; i++) {
		double weight = cos(M_PI_2 * (double)(2 * i + 1) / (double)(2 * samples));

		spl[i] = to + (from - to) * weight * weight;
	}
	return samples;
}

/* Encode an array of individual bits into FSK samples in fsk_tx_buffer, after the carrier first
 * the ramp to the level the modulator ends its last symbol at. Returns number of samples written. */
int fsk_encode_bits(mobitex_t *mobitex, const uint8_t *bits, int nbits)
{
	int i, count = 0;

	if (mobitex->fsk_tx_carrier) {
		count = tx_ramp(mobitex, 0.0, mobitex->fsk_mod.last, mobitex->fsk_tx_buffer);
		mobitex->fsk_tx_carrier = 0;
	}
	for (i = 0; i < nbits; i++)
		count += fsk_nrz_mod_bits(&mobitex->fsk_mod, (bits[i] & 1) ? TX_FIRST_BIT : 0, 1,
					  mobitex->fsk_tx_buffer + count);

	return count;
}

/* Unmodulated carrier from the modulator's state: count samples into spl, after a frame first the
 * ramp to the centre. */
static void tx_carrier_samples(mobitex_t *mobitex, sample_t *spl, int count)
{
	int pos = 0;

	if (!mobitex->fsk_tx_carrier) {
		pos = tx_ramp(mobitex, mobitex->fsk_mod.last, 0.0, spl);
		mobitex->fsk_tx_carrier = 1;
	}
	memset(spl + pos, 0, sizeof(*spl) * (count - pos));
}

/* One step of unmodulated carrier into fsk_tx_buffer. */
static void tx_carrier(mobitex_t *mobitex)
{
	int length = (int)lround(mobitex->fsk_bitduration * TX_CARRIER_STEP_BITS);

	tx_carrier_samples(mobitex, mobitex->fsk_tx_buffer, length);
	mobitex->fsk_tx_buffer_length = length;
	mobitex->fsk_tx_buffer_pos = 0;
}

void sender_send(sender_t *sender, sample_t *samples, uint8_t *power, int count)
{
	mobitex_t *mobitex = (mobitex_t *)sender;

	/* with the transmitter off: silence and the carrier off */
	if (!mobitex->tx) {
		memset(samples, 0, sizeof(*samples) * count);
		memset(power, 0, count);
		return;
	}

again:
	/* with nothing to send: the timers of the periodic frames, a base's roam signal when due,
	 * otherwise the carrier */
	if (!mobitex->fsk_tx_buffer_length) {
		mobitex_tx_idle_tick(mobitex);
	}
	if (!mobitex->fsk_tx_buffer_length && !mobitex_is_mobile_mode(mobitex)) {
		mobitex_tx_roam_signal(mobitex);
	}
	if (!mobitex->fsk_tx_buffer_length) {
		tx_carrier(mobitex);
	}

	while (count) {
		*power++ = 1;
		*samples++ = mobitex->fsk_tx_buffer[mobitex->fsk_tx_buffer_pos++];
		count--;
		mobitex->tx_clock++;
		if (mobitex->fsk_tx_buffer_pos == mobitex->fsk_tx_buffer_length) {
			mobitex->fsk_tx_buffer_length = 0;
			break;
		}
	}

	/* the output not yet full: the next frame */
	if (count)
		goto again;
}

/* Demodulates one sample. Returns 1 when the bit clock samples a bit, which is then in *bit. */
static int rx_demodulate(mobitex_t *mobitex, sample_t sample, uint8_t *bit)
{
	double level = sample;
	double dc_rate;
	uint8_t high;

	/* The carrier offset between the mobile and the base shifts the demodulated signal, so the
	 * bits are sliced against its DC. The signal is limited to the nominal deviation first: the
	 * FM noise between bursts is far larger and would drag the DC away just before a burst. */
	if (level > DSP_DEVIATION)
		level = DSP_DEVIATION;
	else if (level < -DSP_DEVIATION)
		level = -DSP_DEVIATION;
	dc_rate = (mobitex->fsk_rx_state == MOBITEX_RX_HUNT) ? mobitex->fsk_bitstep / RX_DC_HUNT_BITS
							     : mobitex->fsk_bitstep / RX_DC_FRAME_BITS;
	mobitex->fsk_rx_dc += (level - mobitex->fsk_rx_dc) * dc_rate;
	level -= mobitex->fsk_rx_dc;

	high = (level * mobitex->fsk_polarity > 0.0);
	if (high != (mobitex->fsk_rx_lastbit != 0)) {
		mobitex->fsk_rx_lastbit = high;
		mobitex->fsk_rx_phase += (RX_EDGE_PHASE - mobitex->fsk_rx_phase) * RX_DPLL_GAIN;
	}
	mobitex->fsk_rx_phase += mobitex->fsk_bitstep;
	if (mobitex->fsk_rx_phase < 1.0)
		return 0;
	mobitex->fsk_rx_phase -= 1.0;
	*bit = mobitex->fsk_rx_lastbit;
	return 1;
}

/* Whether the last bits of a bit sync are the own bit sync or the one of the other direction:
 * a base also receives the frames of other bases, a mobile those of other mobiles. */
static int rx_bitsync_matches(const mobitex_t *mobitex, uint32_t received)
{
	uint32_t own = mobitex->bitsync & RX_BITSYNC_MATCH_MASK;
	uint32_t other = ((mobitex->bitsync == MOBITEX_BITSYNC_BASE) ? MOBITEX_BITSYNC_MOBILE
								    : MOBITEX_BITSYNC_BASE) & RX_BITSYNC_MATCH_MASK;

	received &= RX_BITSYNC_MATCH_MASK;
	return received == own || received == other;
}

/* Searches the bits for the bit sync and frame sync; on both, the frame header comes next. */
static void rx_sync_search(mobitex_t *mobitex, uint8_t bit)
{
	int frsync_index;
	int frsync_polarity;

	mobitex->fsk_rx_word = (mobitex->fsk_rx_word << 1) | bit;
	if (!rx_bitsync_matches(mobitex, mobitex->fsk_rx_word >> MOBITEX_FRSYNC_BITS))
		return;
	frsync_polarity = mobitex_match_frsync(mobitex->fsk_rx_word & RX_FRSYNC_MASK, mobitex->frsync_index,
					       &frsync_index);
	if (frsync_polarity == 0)
		return;

	if (frsync_polarity < 0) {
		mobitex->fsk_polarity = -mobitex->fsk_polarity;
		LOGP_CHAN(DDSP, LOGL_INFO, "Inverted polarity detected, flipping.\n");
	}
	LOGP_CHAN(DDSP, LOGL_INFO, "Sync found: frsync index %d.\n", frsync_index);
	mobitex->rx_frame_s = ((double)mobitex->rx_samples
			       - (MOBITEX_BITSYNC_BITS + MOBITEX_FRSYNC_BITS) * mobitex->fsk_bitduration)
			      / mobitex->samplerate;
	mobitex->rx_frsync_index = frsync_index;
	mobitex->fsk_rx_state = MOBITEX_RX_HEADER;
	mobitex->fsk_rx_index = 0;
}

/* The control flags that mean a header without data blocks (with RAMnet checking). */
static uint8_t rx_header_only_flags(mobitex_t *mobitex)
{
	if (mobitex_is_mobile_mode(mobitex))
		return MOBITEX_CFLAGS_SHORT_BLOCK | MOBITEX_CFLAGS_HEADER_ONLY;
	return MOBITEX_CFLAGS_HEADER_ONLY;
}

/* The data blocks of a frame start: the block state is reset and the scrambler restarts. */
static void rx_frame_start(mobitex_t *mobitex)
{
	mobitex->fsk_rx_state = MOBITEX_RX_BLOCKS;
	mobitex->fsk_rx_index = 0;
	mobitex->rx_block_number = 0;
	mobitex->rx_block_pos = 0;
	mobitex->rx_fec_errors_total = 0;
	mobitex->rx_bad_blocks = 0;
	memset(&mobitex->link_control, 0, sizeof(mobitex->link_control));
	mobitex_scrambler_reset(&mobitex->scrambler_rx_sr);
}

/* Collects the frame header; a header that fails its FEC, or one without data blocks, ends the
 * frame. */
static void rx_header(mobitex_t *mobitex, uint8_t bit)
{
	mobitex_frame_header_t header;

	mobitex->rx_block_buf[mobitex->fsk_rx_index++] = bit;
	if (mobitex->fsk_rx_index < MOBITEX_HEADER_BITS)
		return;

	memset(&header, 0, sizeof(header));
	if (mobitex_decode_header(mobitex->rx_block_buf, &header) < 0) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Header FEC failure, returning to HUNT.\n");
		mobitex->fsk_rx_state = MOBITEX_RX_HUNT;
		return;
	}
	mobitex->frame_header = header;
	LOGP_CHAN(DDSP, LOGL_INFO, "Header: BaseID=%d AreaID=%d CFlags=%d\n",
		  header.base_id, header.area_id, header.cflags);

	if (mobitex->ramnet && (header.cflags & rx_header_only_flags(mobitex)) != 0) {
		LOGP_CHAN(DDSP, LOGL_DEBUG, "RAMnet: CFlags!=0, no data blocks.\n");
		mobitex_explain_header_only(mobitex, "header only");
		mobitex->fsk_rx_state = MOBITEX_RX_HUNT;
		return;
	}
	rx_frame_start(mobitex);
}

/* At the length of a short block in the first block of an uplink frame with control flag bit 0:
 * if it decodes as a short block (SBF_ACK, docs/mobitex 14 A.4), it is passed on and the frame
 * ends (returns 1). Otherwise a normal block goes on (returns 0). */
static int rx_short_block(mobitex_t *mobitex)
{
	uint8_t data[MOBITEX_SHORT_DATA_BYTES];
	int fec_errors = 0;

	if (mobitex->rx_block_number != 0 || mobitex->rx_block_pos != MOBITEX_SHORT_BITS
	 || !(mobitex->frame_header.cflags & MOBITEX_CFLAGS_SHORT_BLOCK) || mobitex_is_mobile_mode(mobitex))
		return 0;

	if (mobitex_decode_short_block(mobitex, mobitex->rx_block_buf, data, &fec_errors) == 0
	 && fec_errors <= MOBITEX_MAX_FEC_ERRORS) {
		mobitex_explain_short_block(mobitex, data, fec_errors);
		mobitex_rx_sbf_ack(mobitex, data);
		mobitex->fsk_rx_state = MOBITEX_RX_HUNT;
		return 1;
	}
	LOGP_CHAN(DDSP, LOGL_INFO, "Uplink CFlags bit 0, no short block (FEC %d): a normal block.\n", fec_errors);
	return 0;
}

/* Stores a good block; the first block's link control gives the number of blocks. */
static void rx_block_good(mobitex_t *mobitex, const uint8_t data[MOBITEX_DATA_BYTES])
{
	uint8_t block[MOBITEX_BLOCK_BYTES] = { 0 };
	int k;

	for (k = 0; k < MOBITEX_DATA_BYTES; k++)
		mobitex->rx_data_blocks[mobitex->rx_block_number][k] = data[k];
	if (mobitex->rx_block_number != 0)
		return;

	memcpy(block, data, MOBITEX_DATA_BYTES);
	mobitex_parse_link_control(block, &mobitex->link_control);
	LOGP_CHAN(DDSP, LOGL_INFO, "Link Control: MAN=%06X FrameID=%02X BlkLen=%d\n",
		  mobitex->link_control.man,
		  mobitex->link_control.frame_id,
		  mobitex->link_control.block_length);
}

/* Marks a block that failed its CRC or had too many FEC errors. The bitmap has bit n for block n;
 * the bitmap sent on the air in a repeat request is its bit reverse. */
static void rx_block_bad(mobitex_t *mobitex, int rc, int fec_errors)
{
	if (mobitex->rx_block_number < (int)(sizeof(mobitex->rx_bad_blocks) * CHAR_BIT))
		mobitex->rx_bad_blocks |= 1U << mobitex->rx_block_number;
	LOGP_CHAN(DDSP, LOGL_NOTICE, "Block %d: %s (FEC errors: %d)\n",
		  mobitex->rx_block_number,
		  (rc < 0) ? "CRC failure" : "too many FEC errors",
		  fec_errors);
}

/* Decodes a complete block; after the last block of the frame, or the most a frame can have,
 * the frame ends. A bad first block ends the frame at once. */
static void rx_block_end(mobitex_t *mobitex)
{
	uint8_t data[MOBITEX_DATA_BYTES];
	int fec_errors = 0;
	int rc;

	rc = mobitex_decode_block(mobitex, mobitex->rx_block_buf, data, &fec_errors);
	mobitex->rx_fec_errors_total += fec_errors;
	if (rc == 0 && fec_errors <= MOBITEX_MAX_FEC_ERRORS)
		rx_block_good(mobitex, data);
	else
		rx_block_bad(mobitex, rc, fec_errors);

	/* The first block's link control holds the number of blocks and the address. Without it the
	 * frame can be neither received to its end nor answered, so it is dropped, and the receiver
	 * searches for the next frame. */
	if (mobitex->rx_block_number == 0 && (mobitex->rx_bad_blocks & 1)) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "First block bad, frame dropped, returning to HUNT.\n");
		mobitex_explain_header_only(mobitex, "first block bad (frame dropped)");
		mobitex->fsk_rx_state = MOBITEX_RX_HUNT;
		return;
	}
	if (mobitex->rx_block_number == 0 && mobitex_rx_first_block_refused(mobitex)) {
		mobitex->fsk_rx_state = MOBITEX_RX_HUNT;
		return;
	}

	mobitex->rx_block_number++;
	mobitex->rx_block_pos = 0;

	if (mobitex->rx_block_number > 0 &&
	    mobitex->link_control.block_length > 0 &&
	    mobitex->rx_block_number >= mobitex->link_control.block_length) {
		LOGP_CHAN(DDSP, LOGL_INFO, "Frame complete: %d blocks received.\n",
			  mobitex->rx_block_number);
		mobitex_rx_frame_complete(mobitex);
		mobitex->fsk_rx_state = MOBITEX_RX_HUNT;
	}
	if (mobitex->rx_block_number >= MOBITEX_MAX_BLOCKS) {
		LOGP_CHAN(DDSP, LOGL_NOTICE, "Max blocks reached, returning to HUNT.\n");
		mobitex->fsk_rx_state = MOBITEX_RX_HUNT;
	}
}

/* Collects the bits of a data block (or of a short block). */
static void rx_block(mobitex_t *mobitex, uint8_t bit)
{
	mobitex->rx_block_buf[mobitex->rx_block_pos++] = bit;
	if (rx_short_block(mobitex))
		return;
	if (mobitex->rx_block_pos >= MOBITEX_BLOCK_BITS)
		rx_block_end(mobitex);
}

/* Passes a received bit to the step of the receiver it is in. */
static void rx_bit(mobitex_t *mobitex, uint8_t bit)
{
	switch (mobitex->fsk_rx_state) {
	case MOBITEX_RX_HUNT:
		rx_sync_search(mobitex, bit);
		break;
	case MOBITEX_RX_HEADER:
		rx_header(mobitex, bit);
		break;
	case MOBITEX_RX_BLOCKS:
		rx_block(mobitex, bit);
		break;
	}
}

/* Process received audio stream from radio unit. */
void sender_receive(sender_t *sender, sample_t *samples, int count, double rf_level_db)
{
	mobitex_t *mobitex = (mobitex_t *)sender;
	uint8_t bit;
	int i;
	(void)rf_level_db;

	if (!mobitex->rx)
		return;

	for (i = 0; i < count; i++) {
		mobitex->rx_samples++;
		if (rx_demodulate(mobitex, samples[i], &bit))
			rx_bit(mobitex, bit);
	}
}
