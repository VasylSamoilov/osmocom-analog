/* GSC signal processing
 *
 * (C) 2022 by Andreas Eversberg <jolly@eversberg.eu>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#define CHAN gsc->sender.kanal

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>
#include <osmocom/core/timer.h>
#include <sys/param.h>
#include <sys/stat.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "golay.h"
#include "dsp.h"

#define MAX_DISPLAY	1.4	/* something above speech level, no emphasis */
/* Voice band: 300..3000 Hz (land mobile practice; the GSC documents give
 * none). Butterworth: high-pass order 2 at 300 Hz (also the DC block),
 * low-pass order 8 at 3300 Hz (-0.9 dB at 3000 Hz, -84 dB at 11 kHz). */
#define VOICE_HIGHPASS	300.0
#define VOICE_LOWPASS	3300.0
#define VOICE_LP_ORDER	8
/* Voice levels (the GSC documents give none): the 1 kHz reference tone at
 * SPEECH_LEVEL (-16 dBFS) is 2.5 kHz deviation, in the TX file and in the
 * recording alike (round trip 0 dB). Normal speech (-26 dBFS active level)
 * peaks at about -10 dBFS: just under 5 kHz, below the limiter. Loud
 * speech may go a little over the data's 4.5 kHz: the limiter holds the
 * peaks at 5.0 kHz by its gain (look-ahead, no clipping). */
#define VOICE_SPEECH_DEVIATION	2500.0
#define VOICE_MAX_DEVIATION	5000.0
#define VOICE_FULL_SCALE	(VOICE_SPEECH_DEVIATION / SPEECH_LEVEL)	/* 15.8 kHz */
#define VOICE_LIMIT_LOOKAHEAD	0.002	/* s */
#define VOICE_LIMIT_RELEASE	0.050	/* s */
/* Voice timeout in seconds: the longest documented pager timeout (OPTRX, 50 s;
 * DIMENSION 1000 has 20 s, Motorola GSC manual, Code Word Automatic Reset) */
#define VOICE_TIMEOUT	50
/* Recording starts this much (s) before the 2 s alert time ends: the voice
 * start is never cut, the carrier before it is quiet */
#define VOICE_EARLY	0.06	/* measured late by up to 51 ms without it */
/* Recorded (s) of the signal that ends the voice when it is detected:
 * dropped from the recording */
#define VOICE_DROP_TURNOFF	0.20
#define VOICE_DROP_PREAMBLE	0.30

/* The polarity of the message sent (it may differ from the instance's); the
 * level on the air stays, the next bit starts from it */
void dsp_set_tx_polarity(gsc_t *gsc, double polarity)
{
	fsk_nrz_mod_set_polarity(&gsc->fsk_mod, polarity);
}

/* Init transceiver instance. */
int dsp_init_sender(gsc_t *gsc, int samplerate, double deviation, double polarity)
{
	int rc;

	LOGP_CHAN(DDSP, LOGL_DEBUG, "Init DSP for transceiver.\n");

	/* set modulation parameters */
	// NOTE: baudrate equals modulation, because we have a raised cosine ramp of beta = 0.5
	sender_set_fm(&gsc->sender, deviation, 600.0, deviation, MAX_DISPLAY);
	/* AFC: a sample value of 1.0 is the deviation (Hz) */
	afc_init(&gsc->afc, &gsc->sender, golay_afc_range, deviation);
	/* GSC receives with offset room each side of Carson, hunting and
	 * receiving (SDRangel's GSC leg): its few known patterns may place
	 * the carrier that far off at a low signal to noise ratio */
	afc_set_filter(&gsc->afc, 2.0 * (deviation + 600.0 + AFC_OFFSET_ROOM), 2.0 * (deviation + 600.0 + AFC_OFFSET_ROOM), -1.0);

	gsc->fsk_bitduration = (double)samplerate / 600.0;
	gsc->fsk_bitstep = 1.0 / gsc->fsk_bitduration;
	LOGP_CHAN(DDSP, LOGL_DEBUG, "Use %.4f samples for one bit duration @ %d.\n", gsc->fsk_bitduration, gsc->sender.samplerate);

	gsc->fsk_tx_buffer_size = gsc->fsk_bitduration + 10; /* 1 bit, add some extra to prevent short buffer due to rounding */
	gsc->fsk_tx_buffer = calloc(gsc->fsk_tx_buffer_size, sizeof(sample_t));
	if (!gsc->fsk_tx_buffer) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "No memory!\n");
		rc = -ENOMEM;
		goto error;
	}

	/* create deviation and the modulator */
	gsc->fsk_deviation = 1.0; // equals what we set at sender_set_fm()
	gsc->fsk_polarity = polarity;
	fsk_nrz_mod_init(&gsc->fsk_mod, samplerate, 600.0, gsc->fsk_deviation, polarity);

	/* initialize RX DSP state for zero-crossing bit recovery */
	gsc->fsk_rx_phase = 0.0;
	gsc->fsk_rx_last_sample = 0.0;
	gsc->fsk_rx_last_bit = 0;
	LOGP_CHAN(DDSP, LOGL_DEBUG, "RX DSP initialized: %.1f baud, polarity %s.\n", 600.0, polarity < 0 ? "inverted" : "normal");

	return 0;

error:
        dsp_cleanup_sender(gsc);

        return -rc;

}

/* Cleanup transceiver instance. */
void dsp_cleanup_sender(gsc_t *gsc)
{
	LOGP_CHAN(DDSP, LOGL_DEBUG, "Cleanup DSP for transceiver.\n");

	if (gsc->fsk_tx_buffer) {
		free(gsc->fsk_tx_buffer);
		gsc->fsk_tx_buffer = NULL;
	}
}


/* encode one bit into samples
 * input: bit
 * output: samples
 * return number of samples */
static int fsk_bit_encode(gsc_t *gsc, uint8_t bit)
{
	int count = fsk_nrz_mod_bits(&gsc->fsk_mod, (bit) ? 0x80000000 : 0, 1, gsc->fsk_tx_buffer);

	return count;
}

/* Resolve the 46-bit shift register into a 23-bit Golay codeword.
 * Each bit is transmitted twice (duplicate encoding), so 46 bits = 23 pairs.
 * When the pair disagrees, prefer the first bit. */
static uint32_t resolve_shift_register(const uint8_t *shift)
{
	uint32_t codeword = 0;
	int i;

	for (i = 0; i < 23; i++) {
		uint8_t bit1 = shift[i * 2];
		uint8_t bit2 = shift[i * 2 + 1];
		uint8_t resolved = (bit1 == bit2) ? bit1 : bit1;
		codeword |= ((uint32_t)resolved << i);
	}

	return codeword;
}

/* Check if a decoded Golay value matches any of the 10 preamble values.
 * Returns the preamble index (0-9) on match, or -1 if no match. */
static int match_preamble(uint16_t value)
{
	/* preamble_values[] is defined in golay.c; we access it via
	 * decode_golay + comparison against known constants. Instead,
	 * replicate the table here to avoid exposing it. */
	static const uint16_t preamble_vals[10] = {
		2030, 1628, 3198,  647,  191, 3315, 1949, 2540, 1560, 2335,
	};
	int i;

	for (i = 0; i < 10; i++) {
		if (value == preamble_vals[i])
			return i;
	}

	return -1;
}

/* Number of consecutive matching preamble codewords required before
 * committing to a preamble lock. A single codeword match can happen
 * on noise; requiring multiple consecutive matches dramatically reduces
 * false locks while still locking quickly on real signals (3 codewords
 * = 138 bits = 0.23 seconds at 600 baud, well within the 18-codeword
 * preamble window). */
#define PREAMBLE_LOCK_THRESHOLD	3

/* Restart the search for the NBS 75 Hz pattern. */
static void rx_nbs_reset(gsc_t *gsc)
{
	gsc->rx_nbs_reg = 0;
	gsc->rx_nbs_bits = 0;
	memset(gsc->rx_nbs_miss, 0, sizeof(gsc->rx_nbs_miss));
	gsc->rx_nbs_miss_pos = 0;
	gsc->rx_nbs_miss_fill = 0;
	gsc->rx_nbs_miss_count = 0;
	gsc->rx_nbs_pattern = 0;
	gsc->rx_nbs_run = 0;
	gsc->rx_nbs_off = 0;
}

/* Feed one bit to the NBS 75 Hz pattern search (see GSC_NBS_LOCK_BITS).
 * Returns 1 when a locked pattern has ended: its last bits are the newest
 * GSC_NBS_HANDOVER bits of rx_nbs_reg. */
static int rx_nbs_bit(gsc_t *gsc, uint8_t bit)
{
	uint32_t reg;
	int on;

	gsc->rx_nbs_reg = (gsc->rx_nbs_reg << 1) | (bit & 1);
	if (gsc->rx_nbs_bits < 32)
		gsc->rx_nbs_bits++;
	if (gsc->rx_nbs_bits < 5)
		return 0;

	reg = gsc->rx_nbs_reg;
	/* 1,1,1,1,0,0,0,0 at 600 baud: the newest bit is opposite to the one
	 * 4 before it and the last 5 bits change once */
	on = (((reg ^ (reg >> 4)) & 1) == 1) && __builtin_popcount((reg ^ (reg >> 1)) & 0xf) == 1;

	if (!gsc->rx_nbs_pattern) {
		/* Locked on the last GSC_NBS_LOCK_BITS bits with few bit errors */
		if (gsc->rx_nbs_miss_fill == GSC_NBS_LOCK_BITS)
			gsc->rx_nbs_miss_count -= gsc->rx_nbs_miss[gsc->rx_nbs_miss_pos];
		else
			gsc->rx_nbs_miss_fill++;
		gsc->rx_nbs_miss[gsc->rx_nbs_miss_pos] = !on;
		gsc->rx_nbs_miss_count += !on;
		gsc->rx_nbs_miss_pos = (gsc->rx_nbs_miss_pos + 1) % GSC_NBS_LOCK_BITS;

		if (gsc->rx_nbs_miss_fill == GSC_NBS_LOCK_BITS && gsc->rx_nbs_miss_count <= GSC_NBS_LOCK_MISSES) {
			gsc->rx_nbs_pattern = 1;
			gsc->rx_nbs_run = GSC_NBS_LOCK_BITS;
			gsc->rx_nbs_off = 0;
		}
		return 0;
	}

	if (on) {
		gsc->rx_nbs_run++;
		gsc->rx_nbs_off = 0;
		return 0;
	}

	/* A bit error within the pattern, or its end */
	if (++gsc->rx_nbs_off < GSC_NBS_END_BITS) {
		gsc->rx_nbs_run++;
		return 0;
	}

	return 1;
}

/* Reset the receiver to idle state, clearing all RX buffers. */
/*
 * AFC (libmobile/afc.c, as SDRangel), only with --afc-range > 0: a matched
 * preamble codeword is 46 known symbols (23 bits, least significant first,
 * each sent twice; inverted if it was matched inverted): its levels are
 * fitted by least squares, the slicer takes the fitted DC (held until idle)
 * and the offset moves the channel's demodulator.
 */
double golay_afc_range = 5000.0;	/* --afc-range (Hz), 0 = off */

static void golay_afc_preamble(gsc_t *gsc, uint16_t value, int inverted)
{
	uint32_t cw = golay_encode(value) ^ (inverted ? 0x7FFFFF : 0);
	double levels[46], dc, dev, hunt_dc, hunt_dev;
	int i;

	if (gsc->afc.range <= 0.0)
		return;
	for (i = 0; i < 23; i++) {
		/* a bit 1 is a positive value of sample * polarity */
		double l = (((cw >> i) & 1) ? 1.0 : -1.0) * gsc->fsk_polarity;

		levels[2 * i] = l;
		levels[2 * i + 1] = l;
	}
	/* the deviation hunted (mean distance from the mean of the last 64) */
	if (!afc_hunt(&gsc->afc, AFC_HUNT_WINDOW, &hunt_dc, &hunt_dev))
		return;
	if (!afc_fit(&gsc->afc, levels, 46, 0, hunt_dev, &dc, &dev)) {
		LOGP_CHAN(DDSP, LOGL_INFO, "AFC: preamble codeword levels do not fit (hunted deviation %.2f), not used.\n", hunt_dev);
		return;
	}
	LOGP_CHAN(DDSP, LOGL_INFO, "AFC: carrier %+.0f Hz off the demodulator, trim %+.0f Hz -> %+.0f Hz (deviation %.2f).\n",
		  dc * gsc->afc.dev_hz, gsc->afc.trim_block, gsc->afc.trim_block + dc * gsc->afc.dev_hz, fabs(dev));
	gsc->rx_dc = dc;
	gsc->rx_dc_held = 1;
	afc_measured(&gsc->afc, dc);
}

/* AFC on the NBS 75 Hz pattern (1,1,1,1,0,0,0,0 at 600 baud; SDRangel fits
 * it too), once when it ended: its last symbols, up to GSC_NBS_FIT_SYMBOLS,
 * ended symbols_ago symbols before the newest. The phase is the one the
 * decided bits (rx_nbs_reg) match best; inverted is the same pattern 4
 * symbols on, so the polarity does not matter. */
static void golay_afc_nbs(gsc_t *gsc, int symbols_ago)
{
	double levels[GSC_NBS_FIT_SYMBOLS], dc, dev, hunt_dc, hunt_dev;
	int n = gsc->rx_nbs_run - symbols_ago, best = -1, best_p = 0, p, a, i;

	if (gsc->afc.range <= 0.0 || symbols_ago >= 32)
		return;
	if (n > GSC_NBS_FIT_SYMBOLS)
		n = GSC_NBS_FIT_SYMBOLS;
	if (n > AFC_HIST - symbols_ago)
		n = AFC_HIST - symbols_ago;
	if (n < 32)
		return;
	/* the phase from the bits that are still in the register */
	for (p = 0; p < 8; p++) {
		int match = 0;

		for (a = symbols_ago; a < 32; a++)
			match += (((gsc->rx_nbs_reg >> a) & 1) == (((a + p) & 7) < 4));
		if (match > best) {
			best = match;
			best_p = p;
		}
	}
	/* levels[0] is the oldest, symbols_ago + n - 1 symbols ago */
	for (i = 0; i < n; i++) {
		a = symbols_ago + n - 1 - i;
		levels[i] = ((((a + best_p) & 7) < 4) ? 1.0 : -1.0) * gsc->fsk_polarity;
	}
	if (!afc_hunt(&gsc->afc, AFC_HUNT_WINDOW, &hunt_dc, &hunt_dev))
		return;
	if (!afc_fit(&gsc->afc, levels, n, symbols_ago, hunt_dev, &dc, &dev)) {
		LOGP_CHAN(DDSP, LOGL_INFO, "AFC: NBS pattern levels do not fit (hunted deviation %.2f), not used.\n", hunt_dev);
		return;
	}
	LOGP_CHAN(DDSP, LOGL_INFO, "AFC (NBS pattern, %d symbols): carrier %+.0f Hz off the demodulator, trim %+.0f Hz -> %+.0f Hz (deviation %.2f).\n",
		  n, dc * gsc->afc.dev_hz, gsc->afc.trim_block, gsc->afc.trim_block + dc * gsc->afc.dev_hz, fabs(dev));
	gsc->rx_dc = dc;
	gsc->rx_dc_held = 1;
	afc_measured(&gsc->afc, dc);
}

/* Voice TX limiter: peaks at VOICE_MAX_DEVIATION by the gain, no clipping */
static void voice_tx_limit_init(gsc_t *gsc)
{
	int i, L = (int)(VOICE_LIMIT_LOOKAHEAD * gsc->sender.samplerate + 0.5);

	if (L < 1)
		L = 1;
	if (L > GSC_LIMIT_MAX)
		L = GSC_LIMIT_MAX;
	gsc->lim_len = L;
	/* sample value 1.0 is the deviation given to sender_set_fm() */
	gsc->lim_limit = VOICE_MAX_DEVIATION / gsc->sender.max_deviation;
	for (i = 0; i <= L; i++)
		gsc->lim_env[i] = 1.0;
	for (i = 0; i < L; i++) {
		gsc->lim_min[i] = 1.0;
		gsc->lim_delay[i] = 0.0;
	}
	gsc->lim_sum = L;
	gsc->lim_gain_env = 1.0;
	gsc->lim_release = 1.0 - exp(-1.0 / (VOICE_LIMIT_RELEASE * gsc->sender.samplerate));
	gsc->lim_pos = gsc->lim_epos = 0;
	gsc->lim_hits = 0;
	gsc->lim_samples = 0;
}

static void voice_tx_limit(gsc_t *gsc, sample_t *samples, int length)
{
	int L = gsc->lim_len, s, k;

	for (s = 0; s < length; s++) {
		double x = samples[s], a = fabs(x), need, env, m, g;

		/* the gain this sample needs, recovering with the release */
		need = (a > gsc->lim_limit) ? gsc->lim_limit / a : 1.0;
		env = gsc->lim_gain_env + (1.0 - gsc->lim_gain_env) * gsc->lim_release;
		if (need < env)
			env = need;
		gsc->lim_gain_env = env;
		/* its minimum over the last L + 1 samples ... */
		gsc->lim_env[gsc->lim_epos] = env;
		gsc->lim_epos = (gsc->lim_epos + 1) % (L + 1);
		m = 1.0;
		for (k = 0; k <= L; k++) {
			if (gsc->lim_env[k] < m)
				m = gsc->lim_env[k];
		}
		/* ... averaged over L: the gain of the sample L before */
		gsc->lim_sum += m - gsc->lim_min[gsc->lim_pos];
		gsc->lim_min[gsc->lim_pos] = m;
		g = gsc->lim_sum / L;
		if (g > 1.0)
			g = 1.0;
		if (g < 0.9999)
			gsc->lim_hits++;
		gsc->lim_samples++;
		samples[s] = gsc->lim_delay[gsc->lim_pos] * g;
		gsc->lim_delay[gsc->lim_pos] = x;
		gsc->lim_pos = (gsc->lim_pos + 1) % L;
	}
}

/* Record voice samples: they reach the file GSC_VOICE_HOLD samples later */
static void voice_rec_write(gsc_t *gsc, sample_t *s, int n)
{
	int over = gsc->voice_rec_hold_len + n - GSC_VOICE_HOLD;

	if (over > 0) {
		int from_hold = (over < gsc->voice_rec_hold_len) ? over : gsc->voice_rec_hold_len;

		if (from_hold) {
			sample_t *p[1] = { gsc->voice_rec_hold };

			wave_write(&gsc->voice_rec, p, from_hold);
			memmove(gsc->voice_rec_hold, gsc->voice_rec_hold + from_hold, (gsc->voice_rec_hold_len - from_hold) * sizeof(sample_t));
			gsc->voice_rec_hold_len -= from_hold;
		}
		if (over > from_hold) {
			sample_t *p[1] = { s };

			wave_write(&gsc->voice_rec, p, over - from_hold);
			s += over - from_hold;
			n -= over - from_hold;
		}
	}
	memcpy(gsc->voice_rec_hold + gsc->voice_rec_hold_len, s, n * sizeof(sample_t));
	gsc->voice_rec_hold_len += n;
}

/* Close the voice recording: the last drop seconds held back are not
 * written (the signal that ended the voice), the rest fades out in 10 ms.
 * Returns the recorded duration. */
static double voice_rec_close(gsc_t *gsc, double drop)
{
	int keep = gsc->voice_rec_hold_len - (int)(drop * gsc->voice_rec_rate);
	double dur;

	if (keep < 0)
		keep = 0;
	if (drop > 0.0) {
		int f = gsc->voice_rec_rate / 100, i;

		if (f > keep)
			f = keep;
		for (i = 0; i < f; i++)
			gsc->voice_rec_hold[keep - f + i] *= (double)(f - i) / (double)f;
	}
	if (keep) {
		sample_t *p[1] = { gsc->voice_rec_hold };

		wave_write(&gsc->voice_rec, p, keep);
	}
	gsc->voice_rec_hold_len = 0;
	dur =(gsc->voice_rec.samplerate > 0) ? (double)gsc->voice_rec.written / gsc->voice_rec.samplerate : 0.0;
	wave_destroy_record(&gsc->voice_rec);
	gsc->voice_recording = 0;
	return dur;
}

static void rx_reset_idle(gsc_t *gsc)
{
	/* the AFC's reception ends (confirmed by a message or two fits) */
	afc_release(&gsc->afc, gsc->afc_decoded);
	gsc->afc_decoded = 0;
	gsc->rx_dc_held = 0;
	if (gsc->rx_state != RX_IDLE) {
		/* (no log — this fires constantly on noise) */
	}

	/* Stop any in-progress voice recording */
	if (gsc->voice_recording) {
		{
			double dur = voice_rec_close(gsc, 0.0);

			LOGP_CHAN(DDSP, LOGL_NOTICE, "Voice page ended for address '%s' (%.1fs), saved: %s\n",
				gsc->voice_address, dur, gsc->voice_filename);
		}
	}

	gsc->rx_state = RX_IDLE;
	gsc->rx_bit_num = 0;
	gsc->rx_shift_count = 0;
	gsc->rx_no_transition = 0;
	gsc->rx_confirm_index = -1;
	gsc->rx_confirm_count = 0;
	gsc->rx_confirm_bit_count = 0;
	gsc->rx_polarity_inverted = 0;
	gsc->rx_batch_candidate = 0;
	gsc->rx_batch_mode = 0;
	rx_nbs_reset(gsc);
	gsc->rx_nbs_locked = 0;
	gsc->rx_nbs_polarity_pending = 0;
}

/* A data message that is one of the last messages of its address (with the
 * address number) and polarity, received within the window, is a duplicate:
 * a pager stores one copy.  A message that is not is remembered: the oldest
 * of its own is replaced when the address has GSC_RX_HISTORY_BACKLOG, else a
 * free entry, else the oldest of all. */
static int rx_duplicate(gsc_t *gsc, const gsc_rx_msg_t *msg)
{
	struct timeval tv;
	double now, oldest = 1e18, own_oldest_time = 1e18;
	int i, own = 0, own_oldest = -1, best = -1;

	if (gsc->rx_dedup_window <= 0.0 || msg->alpha_code_count <= 0 ||
	    (msg->type != TYPE_ALPHA && msg->type != TYPE_NUMERIC))
		return 0;

	osmo_gettimeofday(&tv, NULL);
	now = (double)tv.tv_sec + tv.tv_usec / 1e6;

	for (i = 0; i < GSC_RX_HISTORY_MAX; i++) {
		struct gsc_rx_history_entry *he = &gsc->rx_history[i];

		if (!he->active || strcmp(he->address, msg->address) ||
		    he->polarity_inverted != msg->polarity_inverted)
			continue;
		if (now - he->timestamp > gsc->rx_dedup_window) {
			he->active = 0;
			continue;
		}
		if (he->type == msg->type && he->code_count == msg->alpha_code_count &&
		    !memcmp(he->codes, msg->alpha_codes, msg->alpha_code_count)) {
			LOGP_CHAN(DDSP, LOGL_INFO, "RX: duplicate of address '%s' suppressed (polarity=%s).\n",
				  msg->address, msg->polarity_inverted ? "-" : "+");
			return 1;
		}
		own++;
		if (he->timestamp < own_oldest_time) {
			own_oldest_time = he->timestamp;
			own_oldest = i;
		}
	}

	if (own >= GSC_RX_HISTORY_BACKLOG)
		best = own_oldest;
	for (i = 0; best < 0 && i < GSC_RX_HISTORY_MAX; i++) {
		if (!gsc->rx_history[i].active)
			best = i;
	}
	for (i = 0; best < 0 && i < GSC_RX_HISTORY_MAX; i++) {
		if (gsc->rx_history[i].timestamp < oldest)
			oldest = gsc->rx_history[i].timestamp;
	}
	for (i = 0; best < 0 && i < GSC_RX_HISTORY_MAX; i++) {
		if (gsc->rx_history[i].timestamp == oldest)
			best = i;
	}

	if (best >= 0) {
		struct gsc_rx_history_entry *he = &gsc->rx_history[best];

		memcpy(he->address, msg->address, sizeof(he->address));
		he->polarity_inverted = msg->polarity_inverted;
		he->type = msg->type;
		memcpy(he->codes, msg->alpha_codes, msg->alpha_code_count);
		he->code_count = msg->alpha_code_count;
		he->timestamp = now;
		he->active = 1;
	}

	return 0;
}

/* Report what decode_batch() decoded, in the order received: the message it
 * returned, then the further messages of the batch.  Duplicates are left out. */
static void rx_report(gsc_t *gsc, gsc_rx_msg_t *msg)
{
	int i;

	gsc->afc_decoded = 1;	/* confirms the AFC's reception */
	msg->polarity_inverted = gsc->rx_polarity_inverted;
	if (!rx_duplicate(gsc, msg))
		golay_msg_receive(gsc, msg);
	for (i = 0; i < gsc->rx_batch_out_count; i++) {
		gsc->rx_batch_out[i].polarity_inverted = gsc->rx_polarity_inverted;
		if (!rx_duplicate(gsc, &gsc->rx_batch_out[i]))
			golay_msg_receive(gsc, &gsc->rx_batch_out[i]);
	}
	gsc->rx_batch_out_count = 0;
}

/* NBS has no coded preamble or start code to tell the polarity by. With
 * auto-polarity it is taken from the 121 bits after the first address: a
 * data block or an activation code decodes in the right polarity only. A
 * tone-only page has no such block and is taken in normal polarity, as is
 * the stream if no address is found. Returns 1 once decided, 0 if more bits
 * are needed (unless force). */
static int rx_nbs_polarity(gsc_t *gsc, int force)
{
	uint8_t inverted[121];
	gsc_rx_msg_t probe;
	int scan, i, normal_ok, inverted_ok;

	for (scan = 0; scan < GSC_NBS_ADDRESS_SCAN; scan++) {
		if (scan + 121 > gsc->rx_bit_num)
			return force;
		if (gsc_decode_tone_address(gsc->rx_bit + scan, -1, &probe) == 0)
			break;
	}
	if (scan == GSC_NBS_ADDRESS_SCAN)
		return 1;
	if (scan + 2 * 121 > gsc->rx_bit_num)
		return force;

	normal_ok = gsc_is_message_block(gsc->rx_bit + scan + 121);
	for (i = 0; i < 121; i++)
		inverted[i] = !gsc->rx_bit[scan + 121 + i];
	inverted_ok = gsc_is_message_block(inverted);

	if (inverted_ok && !normal_ok) {
		for (i = 0; i < gsc->rx_bit_num; i++)
			gsc->rx_bit[i] = !gsc->rx_bit[i];
		gsc->rx_polarity_inverted = 1;
		LOGP_CHAN(DDSP, LOGL_INFO, "RX: auto-polarity: NBS negative polarity (message block after the first address).\n");
	}

	return 1;
}

/* Enter voice recording state after a voice message is decoded.
 * Sets up the 2-second alert wait, then recording begins in sender_receive(). */
static void rx_enter_voice(gsc_t *gsc, const gsc_rx_msg_t *msg)
{
	int rc;

	/* Save address for filename and logging */
	memcpy(gsc->voice_address, msg->address, sizeof(gsc->voice_address));
	gsc->voice_filename[0] = '\0';

	LOGP_CHAN(DDSP, LOGL_NOTICE, "Voice page started for address '%s'.\n", msg->address);

	/* 2-second alert pause: pager beeps during this time, audio is not voice yet */
	gsc->voice_alert_wait = gsc->sender.samplerate * 2;
	/* counted from the end of the activation code (as the transmitter
	 * does), not from this decode, which comes bits later */
	if (msg->voice_ac_end > 0 && msg->voice_ac_end <= gsc->rx_bit_num) {
		int late = (gsc->rx_bit_num - msg->voice_ac_end) * gsc->fsk_bitduration
			 + gsc->sender.samplerate * VOICE_EARLY;

		gsc->voice_alert_wait = (late < gsc->voice_alert_wait) ? gsc->voice_alert_wait - late : 0;
	}

	/* Voice timeout, if neither the turn-off word nor a new preamble comes */
	gsc->voice_timeout = gsc->sender.samplerate * VOICE_TIMEOUT;

	/* Reset the scanners for stop detection during voice */
	gsc->rx_shift_count = 0;
	gsc->rx_no_transition = 0;
	gsc->rx_bit_num = 0;
	gsc->voice_window_count = 0;
	memset(gsc->voice_hits, -1, sizeof(gsc->voice_hits));
	gsc->voice_hit_pos = 0;
	gsc->voice_bits = 0;
	gsc->voice_hold = 0;
	gsc->voice_preamble_index = msg->preamble_index;

	/* Open WAV file if voice_dir is configured */
	if (gsc->voice_dir) {
		/* Ensure output directory exists */
		mkdir(gsc->voice_dir, 0755);

		/* the address is its digits; the '/' is only for printing */
		{
			char digits[sizeof(msg->address)];
			const char *a;
			int n = 0;

			for (a = msg->address; *a && n < (int)sizeof(digits) - 1; a++) {
				if (*a >= '0' && *a <= '9')
					digits[n++] = *a;
			}
			digits[n] = '\0';
			snprintf(gsc->voice_filename, sizeof(gsc->voice_filename), "%s/golay_voice_page_%ld_%s.wav",
				gsc->voice_dir, (long)time(NULL), digits);
		}

		/* the recording rate: the DSP rate divided by an integer, so no
		 * interpolation (48 kHz: 16 kHz) */
		gsc->voice_dec = (gsc->sender.samplerate + GSC_VOICE_REC_RATE / 2) / GSC_VOICE_REC_RATE;
		if (gsc->voice_dec < 1)
			gsc->voice_dec = 1;
		while (gsc->sender.samplerate / gsc->voice_dec > 32000)
			gsc->voice_dec++;
		gsc->voice_rec_rate = gsc->sender.samplerate / gsc->voice_dec;
		gsc->voice_dec_phase = 0;
		iir_butterworth_highpass_init(gsc->voice_rx_hp, VOICE_HIGHPASS, gsc->sender.samplerate, 2);
		iir_butterworth_lowpass_init(gsc->voice_rx_lp, VOICE_LOWPASS, gsc->sender.samplerate, VOICE_LP_ORDER);
		gsc->voice_rec_hold_len = 0;
		rc = wave_create_record(&gsc->voice_rec, gsc->voice_filename, gsc->voice_rec_rate, 1, VOICE_FULL_SCALE / gsc->sender.max_deviation);
		if (rc < 0) {
			LOGP_CHAN(DDSP, LOGL_ERROR, "Failed to create voice recording '%s'.\n", gsc->voice_filename);
			gsc->voice_recording = 0;
			gsc->voice_filename[0] = '\0';
		} else {
			gsc->voice_recording = 1;
			LOGP_CHAN(DDSP, LOGL_INFO, "Voice recording opened: '%s' (waiting 2 sec alert).\n", gsc->voice_filename);
		}
	} else {
		gsc->voice_recording = 0;
		LOGP_CHAN(DDSP, LOGL_INFO, "Voice message for '%s': no voice-dir configured, skipping recording.\n", msg->address);
	}

	gsc->rx_state = RX_VOICE;
}

/* Feed a recovered bit into the RX state machine.
 *
 * Three-phase approach to avoid false preamble locks on noise:
 *
 * RX_IDLE: Bits are shifted into a 46-bit register. After each bit,
 *   the register is resolved as a duplicate Golay codeword and decoded.
 *   If the decoded value matches a known preamble, we save the raw bits
 *   and transition to RX_PREAMBLE for confirmation.
 *
 * RX_PREAMBLE: We accumulate bits 46 at a time. Each complete 46-bit
 *   group is decoded and checked against the candidate preamble index.
 *   After PREAMBLE_LOCK_THRESHOLD consecutive matches, we lock: the
 *   saved raw bits are copied into rx_bit[] (with a 28-bit comma
 *   placeholder) and we transition to RX_DATA.
 *   A mismatch resets back to RX_IDLE.
 *
 * RX_DATA: Bits accumulate in rx_bit[] until end-of-transmission is
 *   detected (48+ consecutive same-value bits), then decode_batch()
 *   is called. On success or failure, we return to RX_IDLE. */
static void fsk_receive_bit(gsc_t *gsc, uint8_t bit)
{
	gsc_rx_msg_t msg;
	int min_batch_bits;
	int rc;

	memset(&msg, 0, sizeof(msg));
	/* BCH blocks read from rx_bit[] soft decoded by the reliabilities */
	gsc_soft_bits(gsc->rx_bit, gsc->rx_bit_mag, (int)sizeof(gsc->rx_bit));

	/* ---- Phase 1: RX_IDLE — scan for first preamble codeword ---- */
	if (gsc->rx_state == RX_IDLE) {
		/* ---- NBS preamble detection (§2.5) ----
		 * Only active when --nbs flag is set.
		 * The 75 Hz preamble is a 1,1,0,0 repeating pattern at 300 bit/s
		 * (1,1,1,1,0,0,0,0 at 600 baud),
		 * in either polarity. It locks on GSC_NBS_LOCK_BITS bits with at
		 * most GSC_NBS_LOCK_MISSES bits off the pattern, and ends after
		 * GSC_NBS_END_BITS consecutive bits off it: bit errors within the
		 * pattern neither prevent the lock nor end it. Once it ended, the
		 * last GSC_NBS_HANDOVER bits go to RX_DATA, where decode_batch()
		 * searches them for the comma and the first address. */
		if (gsc->nbs && rx_nbs_bit(gsc, bit)) {
			int b;

			LOGP_CHAN(DDSP, LOGL_INFO, "RX state: IDLE -> DATA (NBS preamble locked, %d bits).\n",
				gsc->rx_nbs_run);
			/* AFC: the pattern before the bits off it that ended it */
			golay_afc_nbs(gsc, gsc->rx_nbs_off);

			gsc->rx_bit_num = 0;
			gsc->rx_nbs_locked = 1;
			gsc->rx_nbs_polarity_pending = gsc->rx_auto_polarity;
			gsc->rx_preamble_index = -1; /* unknown in NBS mode */
			gsc->rx_no_transition = 0;
			gsc->rx_shift_count = 0;
			gsc->rx_state = RX_DATA;

			for (b = GSC_NBS_HANDOVER - 1; b >= 0; b--) {
				gsc->rx_bit_mag[gsc->rx_bit_num] = 1e6;	/* not kept: never a soft candidate */
				gsc->rx_bit[gsc->rx_bit_num++] = (gsc->rx_nbs_reg >> b) & 1;
			}

			rx_nbs_reset(gsc);
			return;
		}

		/* Shift new bit into the 46-bit register */
		if (gsc->rx_shift_count < 46) {
			gsc->rx_shift[gsc->rx_shift_count++] = bit;
		} else {
			memmove(gsc->rx_shift, gsc->rx_shift + 1, 45);
			gsc->rx_shift[45] = bit;
		}

		/* Need a full 46-bit window before we can try decoding */
		if (gsc->rx_shift_count < 46)
			return;

		/* Try to decode the shift register as a dup Golay codeword */
		{
			uint32_t codeword = resolve_shift_register(gsc->rx_shift);
			uint16_t decoded;
			int inverted = 0;

			if (decode_golay(codeword, &decoded) == 0) {
				int idx = match_preamble(decoded);
				if (idx >= 0)
					goto preamble_candidate;
			}

			/* Normal polarity didn't match — try inverted if auto-detecting */
			if (gsc->rx_auto_polarity) {
				if (decode_golay(codeword ^ 0x7FFFFF, &decoded) == 0) {
					int idx = match_preamble(decoded);
					if (idx >= 0) {
						inverted = 1;
						goto preamble_candidate;
					}
				}
			}
			goto idle_done;

		preamble_candidate:
			{
				int idx = match_preamble(decoded);
				/* Candidate preamble — save raw bits and
				 * enter confirmation phase.
				 *
				 * Auto-polarity disambiguation: when an inverted
				 * preamble is detected, we don't yet know if it's
				 * batch mode (only preamble inverted) or whole-signal
				 * inversion (everything inverted). Set batch_candidate
				 * instead of polarity_inverted; the start code check
				 * after preamble lock will disambiguate. */
				/* AFC: the levels of this codeword */
				golay_afc_preamble(gsc, decoded, inverted);
				gsc->rx_confirm_index = idx;
				gsc->rx_confirm_count = 1;
				if (inverted) {
					gsc->rx_batch_candidate = 1;
					gsc->rx_polarity_inverted = 0;
				} else {
					gsc->rx_batch_candidate = 0;
					gsc->rx_polarity_inverted = 0;
				}
				memcpy(gsc->rx_confirm_bits, gsc->rx_shift, 46);
				gsc->rx_confirm_bit_count = 0;
				gsc->rx_shift_count = 0;
				gsc->rx_state = RX_PREAMBLE;
			}
		idle_done: ;
		}
		return;
	}

	/* ---- Phase 2: RX_PREAMBLE — confirm consecutive matches ---- */
	if (gsc->rx_state == RX_PREAMBLE) {
		/* Accumulate bits into the shift register, 46 at a time */
		gsc->rx_shift[gsc->rx_confirm_bit_count++] = bit;

		if (gsc->rx_confirm_bit_count < 46)
			return;

		/* We have a complete 46-bit group — decode and verify */
		{
			uint32_t codeword = resolve_shift_register(gsc->rx_shift);
			uint16_t decoded;
			int idx;

			gsc->rx_confirm_bit_count = 0;

			/* Apply same inversion as detected in IDLE.
			 * Both batch_candidate (inverted preamble, unknown if
			 * batch or whole-signal) and polarity_inverted (confirmed
			 * whole-signal) require XOR to decode preamble codewords. */
			if (gsc->rx_polarity_inverted || gsc->rx_batch_candidate)
				codeword ^= 0x7FFFFF;

			if (decode_golay(codeword, &decoded) != 0) {
				/* Decode failed — not a real preamble */
				rx_reset_idle(gsc);
				return;
			}

			idx = match_preamble(decoded);
			if (idx != gsc->rx_confirm_index) {
				/* Different preamble index or not a preamble at all */
				rx_reset_idle(gsc);
				return;
			}

			/* AFC: the levels of this codeword */
			golay_afc_preamble(gsc, decoded, gsc->rx_polarity_inverted || gsc->rx_batch_candidate);

			/* Save the raw bits from this confirmed codeword */
			memcpy(gsc->rx_confirm_bits + gsc->rx_confirm_count * 46,
			       gsc->rx_shift, 46);
			gsc->rx_confirm_count++;

			if (gsc->rx_confirm_count < PREAMBLE_LOCK_THRESHOLD) {
				LOGP_CHAN(DDSP, LOGL_DEBUG, "Preamble confirmation %d/%d (index %d).\n",
					gsc->rx_confirm_count, PREAMBLE_LOCK_THRESHOLD, idx);
				return;
			}

			/* Lock achieved — reconstruct rx_bit[] buffer.
			 * Prepend 28-bit comma placeholder, then copy all
			 * confirmed preamble codeword bits. */
			LOGP_CHAN(DDSP, LOGL_INFO, "RX state: PREAMBLE -> DATA (locked, index %d, %d codewords, %s).\n",
				gsc->rx_confirm_index, gsc->rx_confirm_count,
				gsc->rx_batch_candidate ? "batch candidate" :
				gsc->rx_polarity_inverted ? "inverted" : "normal");

			/* Start rx_bit[] empty — don't copy preamble bits.
			 * The preamble index is already known from confirmation.
			 * DATA state will fill rx_bit[] starting from the first
			 * post-confirmation bit. decode_batch() will scan for
			 * the start code in this buffer. */
			gsc->rx_bit_num = 0;

			gsc->rx_preamble_index = gsc->rx_confirm_index;
			gsc->rx_preamble_count = gsc->rx_confirm_count;
			gsc->rx_no_transition = 0;
			gsc->rx_state = RX_DATA;
		}
		return;
	}

	/* ---- Phase 3a: RX_VOICE — scan for new preamble as stop condition ---- */
	if (gsc->rx_state == RX_VOICE) {
		/* During voice recording, the FSK demodulator still runs on
		 * the audio. The demodulated bits are used to detect the end
		 * of the voice message and tone-only addresses interleaved in
		 * the alert time (Motorola GSC manual, Figure 6-1 and Code Word
		 * Automatic Reset). The actual audio sample capture happens in
		 * sender_receive().
		 *
		 * The voice audio gives random bits, so a single Golay word is
		 * not enough (any 46 bits decode to a given word with 3 errors
		 * at a rate of 2.4e-4), and a word is only taken where its bit
		 * pairs agree (at most GSC_MAX_SPLIT_PAIRS split pairs: every
		 * bit of a word is sent twice). The voice message ends on:
		 *   - the turn-off word: the activation code after a 28-bit comma
		 *     (at most 2 bit errors), on Word 1 or its complement on Word 2
		 *   - a new preamble: PREAMBLE_LOCK_THRESHOLD consecutive words of
		 *     the same preamble, 46 bits apart (as in RX_IDLE)
		 *   - silence (loopback), or the timeout in sender_receive(). */
		uint8_t *w = gsc->voice_window;
		int n;

		if (gsc->voice_window_count < 121) {
			w[gsc->voice_window_count++] = bit;
		} else {
			memmove(w, w + 1, 120);
			w[120] = bit;
		}
		n = gsc->voice_window_count;
		gsc->voice_bits++;

		/* Track consecutive same-value bits for silence detection.
		 * No silence detection during the 2-second alert wait — the TX
		 * may send silence during this period (pager is alerting). */
		if (n >= 2 && w[n - 1] == w[n - 2])
			gsc->rx_no_transition++;
		else
			gsc->rx_no_transition = 0;

		/* No end on bits without a transition: speech pauses, quiet
		 * speech and tones at multiples of 600 Hz give them. The voice
		 * ends by the turn-off word, a new preamble or the timeout (as
		 * the pager: guide p6, code word automatic reset). */

		/* New preamble: the last 46 bits are a preamble word, and so were
		 * the 46 bits before them and the 46 before those */
		{
			int hit = -1;
			int p1, p2;

			if (n >= 46 && gsc_split_pairs(w + n - 46) <= GSC_MAX_SPLIT_PAIRS) {
				uint32_t codeword = resolve_shift_register(w + n - 46);
				uint16_t decoded;
				int idx;

				if (decode_golay(codeword, &decoded) == 0 && (idx = match_preamble(decoded)) >= 0)
					hit = idx * 2;
				else if (decode_golay(codeword ^ 0x7FFFFF, &decoded) == 0 && (idx = match_preamble(decoded)) >= 0)
					hit = idx * 2 + 1;
			}

			gsc->voice_hit_pos = (gsc->voice_hit_pos + 1) % 93;
			gsc->voice_hits[gsc->voice_hit_pos] = hit;
			p1 = (gsc->voice_hit_pos + 93 - 46) % 93;
			p2 = (gsc->voice_hit_pos + 93 - 92) % 93;

			if (hit >= 0 && gsc->voice_hits[p1] == hit && gsc->voice_hits[p2] == hit) {
				int idx = hit >> 1;
				int new_inverted = hit & 1;

				LOGP_CHAN(DDSP, LOGL_INFO, "RX: new preamble (index %d) detected during voice, stopping recording.\n", idx);

				/* Stop recording */
				if (gsc->voice_recording) {
					/* the comma and 3 preamble words: 166 bits, 0.28 s */
					double dur = voice_rec_close(gsc, VOICE_DROP_PREAMBLE + (double)gsc->rx_block_left / gsc->sender.samplerate);

					LOGP_CHAN(DDSP, LOGL_NOTICE, "Voice page ended by a new transmission for address '%s' (%.1fs), saved: %s\n", gsc->voice_address, dur, gsc->voice_filename);
				} else {
					LOGP_CHAN(DDSP, LOGL_NOTICE, "Voice page ended by a new transmission for address '%s' (not recorded).\n", gsc->voice_address);
				}

				/* Confirm the new preamble on its next word, as when a
				 * preamble is found during RX_DATA */
				gsc->rx_state = RX_PREAMBLE;
				gsc->rx_confirm_index = idx;
				gsc->rx_confirm_count = PREAMBLE_LOCK_THRESHOLD;
				gsc->rx_batch_candidate = new_inverted;
				gsc->rx_polarity_inverted = 0;
				memcpy(gsc->rx_confirm_bits, w + n - 46, 46);
				gsc->rx_confirm_bit_count = 0;
				gsc->rx_bit_num = 0;
				gsc->rx_no_transition = 0;

				LOGP_CHAN(DDSP, LOGL_INFO, "RX state: VOICE -> PREAMBLE (new candidate index %d, polarity %s).\n",
					idx, new_inverted ? "inverted" : "normal");
				return;
			}
		}

		if (gsc->voice_hold > 0) {
			gsc->voice_hold--;
			return;
		}
		if (n < 121)
			return;

		{
			int errors = 0, i, pos;
			uint32_t codeword;
			uint16_t decoded;
			int is_activation = 0;
			gsc_rx_msg_t tone;

			/* A word pair needs its 28-bit comma */
			for (i = 1; i < 28; i++) {
				if (w[i] == w[i - 1])
					errors++;
			}
			if (errors > 2)
				return;

			pos = 28;
			codeword = resolve_shift_register(w + pos);
			if (gsc_split_pairs(w + pos) <= GSC_MAX_SPLIT_PAIRS && decode_golay(codeword, &decoded) == 0 && decoded == activation_code)
				is_activation = 1;
			pos = 28 + 46 + 1;
			codeword = resolve_shift_register(w + pos);
			if (gsc_split_pairs(w + pos) <= GSC_MAX_SPLIT_PAIRS && decode_golay(codeword ^ 0x7FFFFF, &decoded) == 0 && decoded == activation_code)
				is_activation = 1;

			/* Tone-only addresses interleaved in the 2 s alert time */
			if (!is_activation) {
				if (gsc->voice_bits <= 1200 + 121 && gsc_decode_tone_address(w, gsc->voice_preamble_index, &tone) == 0) {
					tone.polarity_inverted = gsc->rx_polarity_inverted;
					LOGP_CHAN(DDSP, LOGL_INFO, "RX: tone-only address '%s' interleaved in the voice alert time.\n", tone.address);
					golay_msg_receive(gsc, &tone);
					gsc->voice_hold = 120;
				}
				return;
			}

			{
				/* Activation code again = turn-off word, end of the voice message */
				LOGP_CHAN(DDSP, LOGL_INFO, "RX: turn-off word (activation code) detected during voice, stopping recording.\n");
				if (gsc->voice_recording) {
					/* the turn-off word: 121 bits, 0.2 s, and the detection */
					double dur = voice_rec_close(gsc, VOICE_DROP_TURNOFF + (double)gsc->rx_block_left / gsc->sender.samplerate);

					LOGP_CHAN(DDSP, LOGL_NOTICE, "Voice page ended by the turn-off word for address '%s' (%.1fs), saved: %s\n", gsc->voice_address, dur, gsc->voice_filename);
				} else {
					LOGP_CHAN(DDSP, LOGL_NOTICE, "Voice page ended by the turn-off word for address '%s' (not recorded).\n", gsc->voice_address);
				}
				rx_reset_idle(gsc);
				return;
			}
		}
	}

	/* ---- Phase 3b: RX_DATA — buffer bits until end of transmission ---- */
	if (gsc->rx_bit_num >= (int)sizeof(gsc->rx_bit)) {
		LOGP_CHAN(DDSP, LOGL_INFO, "RX: bit buffer overflow (%d bits), lost lock.\n", gsc->rx_bit_num);
		rx_reset_idle(gsc);
		return;
	}

	/* Buffer the incoming bit.
	 * - If rx_batch_candidate is set, we don't yet know if this is batch
	 *   mode or whole-signal inversion, so buffer WITHOUT inversion.
	 *   The disambiguation check below will resolve this.
	 * - If rx_polarity_inverted is set (confirmed whole-signal inversion),
	 *   flip the bit as before.
	 * - Otherwise, buffer the bit as-is. */
	gsc->rx_bit_mag[gsc->rx_bit_num] = gsc->rx_cur_mag;
	if (gsc->rx_batch_candidate)
		gsc->rx_bit[gsc->rx_bit_num++] = bit;
	else
		gsc->rx_bit[gsc->rx_bit_num++] = gsc->rx_polarity_inverted ? !bit : bit;

	/* ---- Auto-polarity disambiguation for batch candidate ----
	 *
	 * After preamble lock with rx_batch_candidate set, we need to
	 * determine if this is batch mode (only preamble inverted) or
	 * whole-signal inversion (everything inverted).
	 *
	 * Strategy: once we have enough bits for the start code region
	 * (preamble = 856 bits, start code = 121 bits = 977 total),
	 * extract the first dup Golay codeword of the start code and
	 * try to decode it:
	 *   - If it decodes to start_code (713) without inversion → BATCH MODE
	 *   - If it fails without inversion but succeeds with inversion → WHOLE-SIGNAL INVERSION
	 *   - If both fail → reset to idle (corrupted signal)
	 *
	 * Scan for start code in the buffer. The buffer starts from the
	 * first post-confirmation bit, so the remaining preamble codewords
	 * and start code are at the beginning. */
	if (gsc->rx_batch_candidate && gsc->rx_bit_num >= 28 + 46) {
		uint32_t sc_codeword;
		uint16_t sc_decoded;
		int sc_found = 0;
		int scan_end = gsc->rx_bit_num - 28 - 46;
		int scan;

		/* Limit scan range — start code should be within first ~800 bits */
		if (scan_end > 800)
			scan_end = 800;

		for (scan = 0; scan <= scan_end && !sc_found; scan++) {
			int try_pos = scan + 28; /* skip comma */
			if (try_pos + 46 > gsc->rx_bit_num)
				break;

			sc_codeword = resolve_shift_register(gsc->rx_bit + try_pos);

			if (decode_golay(sc_codeword, &sc_decoded) == 0 && sc_decoded == 713) {
				gsc->rx_batch_mode = 1;
				gsc->rx_batch_candidate = 0;
				gsc->rx_polarity_inverted = 0;
				sc_found = 1;
				LOGP_CHAN(DDSP, LOGL_INFO, "RX: auto-polarity: batch mode confirmed (start code at bit %d).\n", try_pos);
			} else if (decode_golay(sc_codeword ^ 0x7FFFFF, &sc_decoded) == 0 && sc_decoded == 713) {
				gsc->rx_polarity_inverted = 1;
				gsc->rx_batch_candidate = 0;
				gsc->rx_batch_mode = 0;
				sc_found = 1;
				LOGP_CHAN(DDSP, LOGL_INFO, "RX: auto-polarity: negative polarity confirmed (start code at bit %d).\n", try_pos);
				{
					int b;
					for (b = scan; b < gsc->rx_bit_num; b++)
						gsc->rx_bit[b] = !gsc->rx_bit[b];
				}
			}
		}

		if (!sc_found) {
			if (gsc->rx_bit_num < 800) {
				/* Not enough bits yet */
				return;
			}
			LOGP_CHAN(DDSP, LOGL_INFO, "RX: auto-polarity: disambiguation failed, lost lock.\n");
			rx_reset_idle(gsc);
			return;
		}
	}

	/* Track consecutive same-value bits for end-of-transmission detection.
	 * In loopback or clean signals, the PLL freewheels on silence and
	 * produces long runs of the same bit. A run of 48+ identical bits
	 * is well beyond any valid GSC pattern. */
	if (gsc->rx_bit_num >= 2 && gsc->rx_bit[gsc->rx_bit_num - 1] == gsc->rx_bit[gsc->rx_bit_num - 2])
		gsc->rx_no_transition++;
	else
		gsc->rx_no_transition = 0;

	/* Scan for new preamble in parallel with data accumulation.
	 * Requires PREAMBLE_LOCK_THRESHOLD consecutive matches (same as
	 * the IDLE path) to avoid false-triggering on data content that
	 * accidentally matches a preamble codeword. */
	if (gsc->rx_bit_num > 856) {
		gsc->rx_shift[gsc->rx_shift_count % 46] = bit;
		gsc->rx_shift_count++;

		if (gsc->rx_shift_count >= 46) {
			uint32_t codeword = resolve_shift_register(gsc->rx_shift);
			uint16_t decoded;
			int new_idx = -1;
			int new_inverted = 0;

			gsc->rx_shift_count = 0;

			if (decode_golay(codeword, &decoded) == 0)
				new_idx = match_preamble(decoded);
			if (new_idx < 0 && decode_golay(codeword ^ 0x7FFFFF, &decoded) == 0) {
				new_idx = match_preamble(decoded);
				if (new_idx >= 0)
					new_inverted = 1;
			}

			if (new_idx >= 0 && new_idx == gsc->rx_data_preamble_idx) {
				gsc->rx_data_preamble_count++;
			} else if (new_idx >= 0) {
				gsc->rx_data_preamble_idx = new_idx;
				gsc->rx_data_preamble_inv = new_inverted;
				gsc->rx_data_preamble_count = 1;
			} else {
				gsc->rx_data_preamble_count = 0;
			}

			if (gsc->rx_data_preamble_count >= PREAMBLE_LOCK_THRESHOLD) {
				int idx = gsc->rx_data_preamble_idx;
				int inv = gsc->rx_data_preamble_inv;
				int old_bits = gsc->rx_bit_num - gsc->rx_data_preamble_count * 46;

				LOGP_CHAN(DDSP, LOGL_INFO, "RX: new preamble (index %d, %s) confirmed during DATA (%d matches), force-decoding old batch (%d bits).\n",
					idx, inv ? "inverted" : "normal", gsc->rx_data_preamble_count, old_bits);

				if (old_bits >= 242) { /* start(121) + address(121) minimum */
					int saved_rx_num = gsc->rx_bit_num;
					gsc->rx_bit_num = old_bits;
					if (decode_batch(gsc, &msg, 1) == 0)
						rx_report(gsc, &msg);
					gsc->rx_bit_num = saved_rx_num;
				}

				gsc->rx_state = RX_PREAMBLE;
				gsc->rx_confirm_index = idx;
				gsc->rx_confirm_count = gsc->rx_data_preamble_count;
				if (inv) {
					gsc->rx_batch_candidate = 1;
					gsc->rx_polarity_inverted = 0;
				} else {
					gsc->rx_batch_candidate = 0;
					gsc->rx_polarity_inverted = 0;
				}
				memcpy(gsc->rx_confirm_bits, gsc->rx_shift, 46);
				gsc->rx_confirm_bit_count = 0;
				gsc->rx_bit_num = 0;
				gsc->rx_no_transition = 0;
				gsc->rx_data_preamble_count = 0;
				return;
			}
		}
	}

	/* NBS with auto-polarity: nothing is decoded before the polarity is known */
	if (gsc->rx_nbs_locked && gsc->rx_nbs_polarity_pending) {
		int end = (gsc->rx_no_transition >= 48) || (gsc->rx_bit_num >= 4096);

		if (!rx_nbs_polarity(gsc, end))
			return;
		gsc->rx_nbs_polarity_pending = 0;
	}

	/* Minimum bits for a valid message:
	 * GSC: start(121) + address(121) = 242 bits minimum (preamble not in buffer).
	 * NBS: address(121) only (no preamble or start code). */
	min_batch_bits = gsc->rx_nbs_locked ? 121 : 242;

	if (gsc->rx_bit_num < min_batch_bits)
		return;

	/* End-of-transmission detection.
	 *
	 * Three triggers, whichever fires first:
	 *
	 * 1) No-transition: 48+ consecutive same-value bits. Works in
	 *    loopback and clean signals where the PLL freewheels on
	 *    silence producing a constant bit value.
	 *
	 * 2) Periodic decode attempt: on a real radio, after TX stops the
	 *    demodulator output becomes noise with frequent zero crossings,
	 *    so the PLL produces random bits and the no-transition threshold
	 *    never fires. Instead, we attempt decode_batch() every 46 bits
	 *    (one codeword period) once we have enough data. If it succeeds,
	 *    we're done. This keeps latency low — we decode as soon as the
	 *    complete message is in the buffer, with at most 46 bits of
	 *    trailing noise.
	 *
	 * 3) Maximum batch duration: if we've buffered more bits than the
	 *    longest possible GSC batch without a successful decode, the
	 *    signal is garbage — give up and return to idle. This prevents
	 *    sitting in RX_DATA indefinitely on bad reception.
	 *    Max batch: preamble(856) + start(121) + 2 * [address(121)
	 *    + 32*alpha(3872)] = ~8962 bits for a 2-address batch.
	 *    Use 4096 as a practical limit for individual transmissions.
	 *    Batch transmissions with multiple addresses are handled by
	 *    decode_batch's batch continuation logic. */
	{
		/* A batch is decoded only once it has ended (decode_batch()
		 * returns -1 until then), so it may fill the whole buffer; so may
		 * an NBS transmission: its pages follow each other after the one
		 * preamble (at 4096 bits, about 7 s, its last pages were lost) */
		const int max_batch_bits = (gsc->rx_batch_mode || gsc->rx_nbs_locked) ? (int)sizeof(gsc->rx_bit) - 46 : 4096;
		int do_decode = 0;
		int trim_trailing = 0;
		int force_reset = 0;

		if (gsc->rx_no_transition >= 48) {
			/* Clean end-of-TX: trim trailing same-value bits */
			trim_trailing = 1;
			do_decode = 1;
			LOGP_CHAN(DDSP, LOGL_INFO, "RX: end-of-transmission detected (no-transition, %d bits buffered).\n", gsc->rx_bit_num);
		} else if (gsc->rx_bit_num >= max_batch_bits) {
			/* Exceeded maximum possible batch length — give up */
			force_reset = 1;
			do_decode = 1;
			LOGP_CHAN(DDSP, LOGL_INFO, "RX: max batch duration reached (%d bits), forcing final decode.\n", gsc->rx_bit_num);
		} else if ((gsc->rx_bit_num % 46) == 0) {
			/* Try decode every 46 bits (one codeword period).
			 * This is cheap — decode_batch() just parses a buffer
			 * and returns quickly on structural mismatch. */
			do_decode = 1;
		}

		if (do_decode) {
			int nbits = gsc->rx_bit_num;
			int force = (trim_trailing || force_reset);

			if (trim_trailing) {
				nbits -= gsc->rx_no_transition;
				if (nbits < min_batch_bits)
					nbits = min_batch_bits;
			}

			/* decode_batch reads directly from rx_bit/rx_bit_num
			 * to avoid clobbering the TX bit[] buffer. */
			int saved_rx_num = gsc->rx_bit_num;

			/* At the end of the transmission the run of equal bits is
			 * kept first: it may have begun inside the last codeword or
			 * data block (their last bits may equal the silence after
			 * them). The run is shorter than a data block, so it is not
			 * taken for data. Failing that, without the run. */
			rc = decode_batch(gsc, &msg, force);

			if (rc != 0 && trim_trailing && nbits < saved_rx_num) {
				gsc->rx_bit_num = nbits;
				rc = decode_batch(gsc, &msg, force);
			}

			gsc->rx_bit_num = saved_rx_num;

			if (rc == 0) {
				rx_report(gsc, &msg);
				if (msg.type == TYPE_VOICE) {
					rx_enter_voice(gsc, &msg);
				} else {
					rx_reset_idle(gsc);
				}
			} else if (force) {
				/* Signal is gone or buffer exhausted —
				 * no point continuing, return to idle. */
				LOGP_CHAN(DDSP, LOGL_INFO, "RX: decode failed (%s), lost lock.\n",
					force_reset ? "max duration" : "end-of-TX");
				rx_reset_idle(gsc);
			}
			/* Otherwise keep buffering — message may not be
			 * complete yet (more data blocks to come). */
		}
	}
}

/* Process received audio stream from radio unit.
 *
 * Samples are already FM-demodulated by the sender framework:
 * positive values = positive deviation, negative = negative deviation.
 * We use a zero-crossing detector with PLL bit clock recovery at 600 baud,
 * matching the POCSAG demodulator pattern used elsewhere in this project. */
void sender_receive(sender_t *sender, sample_t *samples, int length, double __attribute__((unused)) rf_level_db)
{
	gsc_t *gsc = (gsc_t *) sender;
	double polarity;
	int i;

	if (!gsc->rx)
		return;

	/* Voice recording: capture raw audio samples during RX_VOICE state.
	 * This runs BEFORE the FSK demodulator so we capture the full buffer,
	 * even if fsk_receive_bit transitions out of RX_VOICE mid-buffer. */
	if (gsc->rx_state == RX_VOICE) {
		int rec_offset = 0;

		/* Handle 2-second alert wait */
		if (gsc->voice_alert_wait > 0) {
			int skip = (gsc->voice_alert_wait < length) ? gsc->voice_alert_wait : length;
			gsc->voice_alert_wait -= skip;
			rec_offset = skip;
			if (gsc->voice_alert_wait == 0)
				LOGP_CHAN(DDSP, LOGL_INFO, "Voice alert wait complete, recording started for '%s'.\n", gsc->voice_address);
		}

		/* Voice band filters from the voice page on (settled when the
		 * recording starts), decimated into the WAV file after the alert */
		if (gsc->voice_recording) {
			sample_t buf[length];
			int i, n = 0;

			memcpy(buf, samples, length * sizeof(sample_t));
			iir_butterworth_process(gsc->voice_rx_hp, 2, buf, length);
			iir_butterworth_process(gsc->voice_rx_lp, VOICE_LP_ORDER, buf, length);
			if (gsc->voice_alert_wait == 0) {
				for (i = rec_offset; i < length; i++) {
					if (gsc->voice_dec_phase-- == 0) {
						gsc->voice_dec_phase = gsc->voice_dec - 1;
						buf[n++] = buf[i];
					}
				}
				voice_rec_write(gsc, buf, n);
			}
		}

		/* Voice timeout: decrement by buffer length */
		gsc->voice_timeout -= length;
		if (gsc->voice_timeout <= 0) {
			LOGP_CHAN(DDSP, LOGL_INFO, "Voice page ended by the timeout (%d s) for '%s'.\n", VOICE_TIMEOUT, gsc->voice_address);
			rx_reset_idle(gsc);
			return;
		}
	}

	polarity = gsc->fsk_polarity;

	/* AFC: a trim set while the last block was decoded turns the
	 * demodulator from this block on: the slicer level follows it here */
	if (gsc->afc.range > 0.0) {
		double p = afc_block(&gsc->afc, length, gsc->sender.samplerate);

		gsc->rx_dc += p;
		/* the bit in progress: its samples so far as from this block */
		gsc->rx_bit_sum += p * gsc->rx_bit_n;
	}

	for (i = 0; i < length; i++) {
		double level = (gsc->afc.range > 0.0) ? gsc->rx_dc : 0.0;

		/* AFC: the bit's value, DC included. The PLL below holds the
		 * transitions at phase 0.5 and decides the bit at the wrap (its
		 * centre): the quarter bit before the wrap, inside the bit */
		if (gsc->afc.range > 0.0 && gsc->fsk_rx_phase >= 0.75) {
			gsc->rx_bit_sum += samples[i];
			gsc->rx_bit_n++;
		}

		/* Soft PLL bit clock recovery (same approach as multimon-ng).
		 * Sample the demodulated signal, track transitions with a
		 * gradual phase correction instead of hard resets. */
		gsc->fsk_rx_dcd_shreg <<= 1;
		gsc->fsk_rx_dcd_shreg |= (((samples[i] - level) * polarity) > 0.0) ? 1 : 0;

		/* Check for transition */
		if ((gsc->fsk_rx_dcd_shreg ^ (gsc->fsk_rx_dcd_shreg >> 1)) & 1) {
			if (gsc->fsk_rx_phase < 0.5)
				gsc->fsk_rx_phase += gsc->fsk_bitstep / 8.0;
			else
				gsc->fsk_rx_phase -= gsc->fsk_bitstep / 8.0;
		}

		/* the bit decided from its mean over the whole bit, from
		 * transition (phase 0.5) to transition (SDRangel's matched
		 * filter), not from the one sample at the wrap */
		gsc->rx_sym_sum += (samples[i] - level) * polarity;
		gsc->rx_sym_n++;

		gsc->fsk_rx_phase += gsc->fsk_bitstep;
		if (gsc->rx_sym_pending && gsc->fsk_rx_phase >= 0.5 && gsc->fsk_rx_phase < 1.0) {
			gsc->rx_sym_pending = 0;
			gsc->rx_cur_mag = (gsc->rx_sym_n > 0) ? fabs(gsc->rx_sym_sum / gsc->rx_sym_n) : 0.0;
			/* the block's samples after this bit, already recorded */
			gsc->rx_block_left = length - 1 - i;
			fsk_receive_bit(gsc, (gsc->rx_sym_sum > 0.0) ? 1 : 0);
			gsc->rx_sym_sum = 0.0;
			gsc->rx_sym_n = 0;
		}
		if (gsc->fsk_rx_phase >= 1.0) {
			gsc->fsk_rx_phase -= 1.0;
			if (gsc->afc.range > 0.0) {
				double hunt_dc, hunt_dev;

				/* the bit's value into the AFC; while hunting the
				 * slicer level is the mean of the last 64 bits */
				afc_symbol(&gsc->afc, (gsc->rx_bit_n > 0) ? gsc->rx_bit_sum / gsc->rx_bit_n : samples[i]);
				gsc->rx_bit_sum = 0.0;
				gsc->rx_bit_n = 0;
				if (!gsc->rx_dc_held && afc_hunt(&gsc->afc, AFC_HUNT_WINDOW, &hunt_dc, &hunt_dev))
					gsc->rx_dc = hunt_dc;
			}
			/* the bit's centre: decided at its end (phase 0.5) */
			gsc->rx_sym_pending = 1;
		}
	}
}

/* Provide stream of audio toward radio unit */
void sender_send(sender_t *sender, sample_t *samples, uint8_t *power, int length)
{
	gsc_t *gsc = (gsc_t *) sender;
	int rc;

again:
	/* play 2 seconds of pause */
	if (gsc->wait_2_sec) {
		int tosend = MIN(length, gsc->wait_2_sec);
		memset(power, 1, tosend);
		memset(samples, 0, sizeof(*samples) * tosend);
		power += tosend;
		samples += tosend;
		length -= tosend;
		gsc->wait_2_sec -= tosend;
		if (!length)
			return;
	}

	/* play wave file, if open */
	if (gsc->wave_tx_play.left) {
		int wave_num, s;
		wave_num = samplerate_upsample_input_num(&gsc->wave_tx_upsample, length);
		sample_t buffer[wave_num * 2], *wave_samples[2] = { buffer, buffer + wave_num };
		wave_read(&gsc->wave_tx_play, wave_samples, wave_num);
		if (gsc->wave_tx_channels == 2) {
			/* the mean of both: full scale stays the deviation */
			for (s = 0; s < wave_num; s++) {
				wave_samples[0][s] = (wave_samples[0][s] + wave_samples[1][s]) * 0.5;
			}
		}
		samplerate_upsample(&gsc->wave_tx_upsample, wave_samples[0], wave_num, samples, length);
		/* 2:1 syllabic compression, unchanged at the reference level:
		 * quiet speech modulates harder (the pager does not expand) */
		if (gsc->voice_compress) {
			for (s = 0; s < length; s++)
				samples[s] *= gsc->sender.max_deviation / VOICE_SPEECH_DEVIATION;
			compress_audio(&gsc->voice_comp, samples, length);
			for (s = 0; s < length; s++)
				samples[s] *= VOICE_SPEECH_DEVIATION / gsc->sender.max_deviation;
		}
		/* voice band (also the compressor's products), twice for a steep
		 * edge, then the peaks held at the maximum deviation by the
		 * limiter's gain (slow: its products stay near the voice band) */
		iir_butterworth_process(gsc->voice_tx_lp, VOICE_LP_ORDER, samples, length);
		iir_butterworth_process(gsc->voice_tx_lp2, VOICE_LP_ORDER, samples, length);
		voice_tx_limit(gsc, samples, length);
		/* the carrier is on during the voice (was left to the buffer) */
		memset(power, 1, length);
		if (!gsc->wave_tx_play.left) {
			LOGP_CHAN(DDSP, LOGL_INFO, "Voice message sent (limiter reduced %.2f %% of it).\n",
				(gsc->lim_samples) ? 100.0 * gsc->lim_hits / gsc->lim_samples : 0.0);
			wave_destroy_playback(&gsc->wave_tx_play);
			return;
		}
		return;
	}


	/* get FSK bits or start playing wave file */
	if (!gsc->fsk_tx_buffer_length) {
		int8_t bit = get_bit(gsc);

		/* bit == 2 means voice transmission. */
		if (bit == 2) {
			if (gsc->wave_tx_filename[0]) {
				gsc->wave_tx_samplerate = gsc->wave_tx_channels = 0;
				rc = wave_create_playback(&gsc->wave_tx_play, gsc->wave_tx_filename, &gsc->wave_tx_samplerate, &gsc->wave_tx_channels, VOICE_FULL_SCALE / gsc->sender.max_deviation);
				if (rc < 0) {
					gsc->wave_tx_play.left = 0;
					LOGP_CHAN(DDSP, LOGL_ERROR, "Failed to open wave file '%s' for voice message.\n", gsc->wave_tx_filename);
				} else {
					LOGP_CHAN(DDSP, LOGL_INFO, "Sending wave file '%s' for voice message after 2 seconds.\n", gsc->wave_tx_filename);
					/* no filter in the resampler: the voice band follows */
					init_samplerate(&gsc->wave_tx_upsample, gsc->wave_tx_samplerate, gsc->sender.samplerate, 0);
					iir_butterworth_lowpass_init(gsc->voice_tx_lp, VOICE_LOWPASS, gsc->sender.samplerate, VOICE_LP_ORDER);
					iir_butterworth_lowpass_init(gsc->voice_tx_lp2, VOICE_LOWPASS, gsc->sender.samplerate, VOICE_LP_ORDER);
					voice_tx_limit_init(gsc);
					if (gsc->voice_compress) {
						/* attack and recovery as NMT and AMPS */
						compandor_init();
						setup_compandor(&gsc->voice_comp, gsc->sender.samplerate, 3.0, 13.5);
					}
				}
			}
			/* the 2 s alert time counts from the AC: the tone-only
			 * addresses interleaved after it are inside it (Motorola
			 * GSC manual, Figure 6-1), the pause is the rest */
			{
				double pause = 2.0 - gsc->voice_alert_bits / 600.0;

				gsc->wait_2_sec = (pause > 0.0) ? gsc->sender.samplerate * pause : 0;
				gsc->voice_alert_bits = 0;
			}
			/* the pause and the voice: the bits after them start anew */
			fsk_nrz_mod_silence(&gsc->fsk_mod);
			goto again;
		}

		/* no message, power is off */
		if (bit < 0) {
			/* Append one extra bit duration of the last FSK level
			 * as a guard before going silent.  This prevents the
			 * receiver PLL from drifting into silence during the
			 * last symbol's vote window, which can cause decode
			 * errors in one-shot operation.
			 *
			 * fsk_tx_buffer_length is already 0 (cleared by the
			 * output loop), but fsk_tx_buffer_pos still equals the
			 * old length and the sample data is still in the buffer. */
			if (gsc->fsk_tx_buffer_pos > 0 &&
			    !gsc->msg_list &&
			    gsc->priority_count == 0 &&
			    gsc->normal_count == 0 &&
			    gsc->scan_from >= gsc->scan_to &&
			    !gsc->sender.loopback) {
				int gi = fsk_nrz_mod_guard(&gsc->fsk_mod, samples, length);
				LOGP_CHAN(DDSP, LOGL_NOTICE,
					  "TX guard: %d samples (last_val=%.3f) -- no more bits\n",
					  gi, gsc->fsk_mod.last);
				memset(power, 1, gi);
				samples += gi;
				power += gi;
				length -= gi;
			}
			gsc->fsk_tx_buffer_pos = 0;
			if (length > 0) {
				memset(samples, 0, sizeof(*samples) * length);
				memset(power, 0, length);
			}
			/* the next bit starts a new transmission */
			fsk_nrz_mod_silence(&gsc->fsk_mod);
			return;
		}

		/* encode */
		gsc->fsk_tx_buffer_length = fsk_bit_encode(gsc, bit);
		gsc->fsk_tx_buffer_pos = 0;
	}

	/* send encoded bit until end of source or destination buffer is reached */
	while (length) {
		*power++ = 1;
		*samples++ = gsc->fsk_tx_buffer[gsc->fsk_tx_buffer_pos++];
		length--;
		if (gsc->fsk_tx_buffer_pos == gsc->fsk_tx_buffer_length) {
			gsc->fsk_tx_buffer_length = 0;
			break;
		}
	}

	/* do again, if destination buffer is not yet full */
	if (length)
		goto again;
}

