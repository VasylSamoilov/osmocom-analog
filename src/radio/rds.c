/*
 * RDS (Radio Data System) encoder and decoder
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * Implements IEC 62106 / NRSC-4-B RDS encoding and decoding
 * - 57 kHz BPSK subcarrier (3 x 19 kHz pilot)
 * - 1187.5 bps data rate
 * - Differential encoding with CRC-10 per block
 * - Basic groups: 0A (PS), 2A (RT), 4A (CT)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stddef.h>
#include <unistd.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <errno.h>
#include <sys/time.h>
#include "rds.h"
#include "rds_tables.h"
#include "../liblogging/logging.h"
#include "../libfm/fm.h"
#include "../libmobile/mcc.h"
#include "../libtime/get_time.h"	/* the times of RDS data: the sample clock from a file */


/* Forward declaration for encoder loopback verification */

static void rds_decode_group(rds_decoder_t *rds);
static void rds_changed(rds_decoder_t *rds, enum rds_change what);

/* Forward declaration for dynamic PS cycle tracking */
void rds_dps_on_ps_cycle_complete(rds_encoder_t *rds);

/* A complete PS cycle (4 segments of 0A / 0B) is sent: to the content
 * sources that follow the PS on air - Dynamic PS advances on it */
static void rds_ps_cycle_sent(rds_encoder_t *rds)
{
	rds_dps_on_ps_cycle_complete(rds);
}

/* Forward declaration for TX file input */
static int rds_generate_group_from_file(rds_encoder_t *rds);


/* ============================================================
 * Shaped biphase symbol (IEC 62106-1 4.9)
 * ============================================================
 * A source bit is a pair of impulses of opposite sign, half a bit
 * period apart (equations 1 and 2), shaped by the transmit filter
 * H(f) = cos(pi f td / 4) up to f = 2 / td, where td is the bit
 * period (equation 3).
 * ============================================================ */

/* Impulse response of the shaping filter of IEC 62106-1 equation (3), the inverse Fourier
 * transform of H(f): g(u) = (4 / pi) cos(pi u / 2) / (1 - u^2), where u is the time in
 * eighths of the bit period. At u = 1 and u = -1 the value is the limit 1. */
static double rds_shaping_response(double u)
{
	double d = 1.0 - u * u;

	if (fabs(d) < 1e-9)
		return 1.0;
	return (4.0 / M_PI) * cos(M_PI * u / 2.0) / d;
}

/* The shaped symbol of a logic 1, RDS_FILTER_LENGTH samples long with the middle of the
 * impulse pair at its centre. Peak scaled by 1 / 2.5.
 * Returns 0, or -1 when no memory is left. */
static int rds_generate_biphase_waveform(float **waveform_out)
{
	const double eighth = RDS_SAMPLES_PER_SYMBOL / 8.0; /* samples in an eighth of the bit period */
	const int centre = RDS_FILTER_LENGTH / 2;
	const int quarter = RDS_SAMPLES_PER_SYMBOL / 4;     /* each impulse is a quarter bit period from the centre */
	const double scale = 1.0 / 2.5;
	float *waveform;
	int i;

	waveform = malloc(RDS_FILTER_LENGTH * sizeof(float));
	if (!waveform)
		return -1;
	for (i = 0; i < RDS_FILTER_LENGTH; i++) {
		double first = rds_shaping_response((i - centre + quarter) / eighth);
		double second = rds_shaping_response((i - centre - quarter) / eighth);

		waveform[i] = (float)((first - second) * scale);
	}
	*waveform_out = waveform;
	return 0;
}



/* rds_calc_syndrome and rds_calc_crc are now in rdsframe.c as:
 * - rds_syndrome_calc()
 * - rds_crc_calc()
 */

/* Build a complete 26-bit block with CRC and Offset Word
 * Wrapper around rds_block_encode() for compatibility */
static uint32_t rds_build_block(uint16_t data, uint16_t offset_word)
{
	/* Use shared implementation from rdsframe.c (no debug output) */
	return rds_block_encode(data, offset_word, 0);
}


/* ============================================================
 * AF Method A Helper Functions (IEC 62106 S3.2.1.6.3)
 * ============================================================ */

/**
 * Parse a human-readable AF frequency string into an rds_af_method_a_t struct.
 *
 * Format: "91.0, 102.5, 104.8, LF225, MF1008"
 *   - VHF frequencies in MHz (87.6-107.9)
 *   - LFxxx for LF band in kHz (153-279)
 *   - MFxxx for MF band in kHz (531-1602 RDS, 540-1700 RBDS)
 *
 * LF/MF frequencies count as 2 slots each (transmitted as 250+code pair).
 * Maximum 25 total slots allowed.
 *
 * @param input  Comma-separated frequency string
 * @param out    Output structure (cleared on entry)
 * @return       0 on success, -1 on error (slot count exceeded, invalid freq)
 */
int rds_af_method_a_parse(const char *input, rds_af_method_a_t *out)
{
	if (!input || !out)
		return -1;
	
	memset(out, 0, sizeof(*out));
	
	char buf[256];
	strncpy(buf, input, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';
	
	char *saveptr = NULL;
	char *token = strtok_r(buf, ", \t", &saveptr);
	
	while (token) {
		/* Skip empty tokens */
		while (*token == ' ' || *token == '\t')
			token++;
		
		if (*token == '\0') {
			token = strtok_r(NULL, ", \t", &saveptr);
			continue;
		}
		
		/* Check for LF/MF prefix */
		if (strncasecmp(token, "LF", 2) == 0) {
			/* LF frequency (153-279 kHz) */
			int freq_khz = atoi(token + 2);
			if (freq_khz < 153 || freq_khz > 279) {
				LOGP(DRADIO, LOGL_ERROR, "AF Method A: Invalid LF frequency %d kHz (valid: 153-279)\n", freq_khz);
				return -1;
			}
			
			/* LF/MF uses 2 codes, but counts as 1 frequency */
			if (out->slot_count + 1 > 25) {
				LOGP(DRADIO, LOGL_ERROR, "AF Method A: Frequency limit exceeded (max 25)\n");
				return -1;
			}
			
			if (out->lf_mf_count >= 12) {
				LOGP(DRADIO, LOGL_ERROR, "AF Method A: Max 12 LF/MF frequencies\n");
				return -1;
			}
			
			out->lf_mf_freq[out->lf_mf_count] = freq_khz;
			out->lf_mf_type[out->lf_mf_count] = RDS_AF_FREQ_LF;
			out->lf_mf_count++;
			out->slot_count++;  /* 1 frequency (uses 2 codes) */
			
		} else if (strncasecmp(token, "MF", 2) == 0) {
			/* MF frequency (531-1602 kHz RDS, 540-1700 kHz RBDS) */
			int freq_khz = atoi(token + 2);
			if (freq_khz < 531 || freq_khz > 1700) {
				LOGP(DRADIO, LOGL_ERROR, "AF Method A: Invalid MF frequency %d kHz (valid: 531-1700)\n", freq_khz);
				return -1;
			}
			
			/* LF/MF uses 2 codes, but counts as 1 frequency */
			if (out->slot_count + 1 > 25) {
				LOGP(DRADIO, LOGL_ERROR, "AF Method A: Frequency limit exceeded (max 25)\n");
				return -1;
			}
			
			if (out->lf_mf_count >= 12) {
				LOGP(DRADIO, LOGL_ERROR, "AF Method A: Max 12 LF/MF frequencies\n");
				return -1;
			}
			
			out->lf_mf_freq[out->lf_mf_count] = freq_khz;
			out->lf_mf_type[out->lf_mf_count] = RDS_AF_FREQ_MF;
			/* Region 2 (RBDS) uses a 10 kHz MF grid from 540 kHz; region 1/3
			 * (RDS) uses 9 kHz from 531 kHz. A frequency on the 10 kHz grid
			 * that is NOT on the 9 kHz grid (e.g. 540,550,1700) is region 2. */
			if ((freq_khz - 540) % 10 == 0 && (freq_khz - 531) % 9 != 0)
				out->mf_region2 = 1;
			out->lf_mf_count++;
			out->slot_count++;  /* 1 frequency (uses 2 codes) */
			
		} else {
			/* VHF frequency. Valid AF codes are 1..204 = 87.6..107.9 MHz
			 * (code 0 reserved, 205+ are special). Reject band edges that
			 * have no AF code so the transmitted count matches what is sent. */
			double freq_mhz = atof(token);
			if (freq_mhz < 87.6 || freq_mhz > 107.9) {
				LOGP(DRADIO, LOGL_ERROR, "AF Method A: Invalid VHF frequency %.1f MHz (valid: 87.6-107.9)\n", freq_mhz);
				return -1;
			}
			
			/* VHF uses 1 slot */
			if (out->slot_count + 1 > 25) {
				LOGP(DRADIO, LOGL_ERROR, "AF Method A: Slot limit exceeded (max 25)\n");
				return -1;
			}
			
			if (out->vhf_count >= 25) {
				LOGP(DRADIO, LOGL_ERROR, "AF Method A: Max 25 VHF frequencies\n");
				return -1;
			}
			
			out->vhf_freq[out->vhf_count] = (uint16_t)(freq_mhz * 10 + 0.5);  /* Store as 0.1 MHz */
			out->vhf_count++;
			out->slot_count++;
		}
		
		token = strtok_r(NULL, ", \t", &saveptr);
	}
	
	/* Debug: AF Method A parse result (shown when log level includes DEBUG) */
	LOGP(DRADIO, LOGL_DEBUG, "AF Method A: Parsed %d VHF + %d LF/MF = %d slots\n",
	     out->vhf_count, out->lf_mf_count, out->slot_count);
	
	return 0;
}

/**
 * Build AF code sequence for Method A transmission.
 * 
 * Generates the raw 8-bit AF codes in transmission order:
 *   [count_code, AF1, AF2, ..., AFn, (filler)]
 * 
 * For LF/MF: inserts [250, LF/MF_code] pair per EN 50067 S3.2.1.6.3.
 * Adds filler (205) if total codes is odd (pairs must be complete).
 * 
 * EN 50067 Example C (3 VHF + 1 LF/MF):
 *   [#4, AF1] [AF2, AF3] [250, AF4]
 *   The [250, AF4] pair naturally aligns when VHF count is odd.
 * 
 * @param af         Input AF structure
 * @param codes      Output buffer for AF codes
 * @param max_codes  Maximum codes buffer can hold
 * @return           Number of codes generated, or -1 on error
 */
int rds_af_method_a_build_codes(const rds_af_method_a_t *af, uint8_t *codes, int max_codes)
{
	if (!af || !codes || max_codes < 2)
		return -1;
	
	int idx = 0;
	
	/* First code: count (224-249) */
	if (af->slot_count == 0)
		return 0;  /* No AFs to transmit */
	
	codes[idx++] = RDS_AF_NO_AF + af->slot_count;  /* 224 + slot_count */
	
	/* Add VHF frequencies */
	for (int i = 0; i < af->vhf_count && idx < max_codes; i++) {
		/* Code = freq_0.1MHz - 875 (87.5 MHz = code 0, but 0 is reserved, so 87.6 = code 1) */
		uint16_t freq_01mhz = af->vhf_freq[i];
		if (freq_01mhz >= 876 && freq_01mhz <= 1079) {
			codes[idx++] = (uint8_t)(freq_01mhz - 875);
		}
	}
	
	/* Add LF/MF frequencies (each uses 2 codes: 250 + freq_code) */
	for (int i = 0; i < af->lf_mf_count && idx + 1 < max_codes; i++) {
		codes[idx++] = RDS_AF_LF_MF_FOLLOWS;  /* 250 */
		
		if (af->lf_mf_type[i] == RDS_AF_FREQ_LF) {
			/* LF: code 1-15 for 153-279 kHz (9 kHz spacing) */
			codes[idx++] = (uint8_t)((af->lf_mf_freq[i] - 144) / 9);
		} else if (af->mf_region2) {
			/* MF region 2 (RBDS): code 17-133 for 540-1700 kHz, 10 kHz grid */
			codes[idx++] = (uint8_t)(17 + (af->lf_mf_freq[i] - 540) / 10);
		} else {
			/* MF region 1/3 (RDS): code 16-135 for 531-1602 kHz (9 kHz) */
			codes[idx++] = (uint8_t)(16 + (af->lf_mf_freq[i] - 531) / 9);
		}
	}
	
	/* Add filler if odd count (pairs must be complete for Block C) */
	if ((idx % 2) == 1 && idx < max_codes) {
		codes[idx++] = RDS_AF_FILLER;  /* 205 */
	}
	
	return idx;
}

/* ============================================================
 * AF METHOD B Helper Functions (IEC 62106 S3.2.1.6.4)
 * ============================================================ */

/**
 * Parse AF Method B string into structure.
 * 
 * Format: "T89.3, 99.5, 88.8, R102.6, R89.0"
 *   T prefix = tuning frequency (required, must be first)
 *   R prefix = regional variant (transmitted with F1 > F2)
 *   No prefix = same programme (transmitted with F1 < F2)
 * 
 * @return 0 on success, -1 on error
 */
int rds_af_method_b_parse(const char *input, rds_af_method_b_list_t *out)
{
	if (!input || !out)
		return -1;
	
	memset(out, 0, sizeof(*out));
	
	char buf[256];
	strncpy(buf, input, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';
	
	char *saveptr = NULL;
	char *token = strtok_r(buf, ", \t", &saveptr);
	int first = 1;
	
	while (token) {
		/* Skip whitespace */
		while (*token == ' ' || *token == '\t')
			token++;
		
		if (*token == '\0') {
			token = strtok_r(NULL, ", \t", &saveptr);
			continue;
		}
		
		int is_tuning = 0;
		int is_regional = 0;
		
		/* Check for T (tuning) or R (regional) prefix */
		if (*token == 'T' || *token == 't') {
			is_tuning = 1;
			token++;
		} else if (*token == 'R' || *token == 'r') {
			is_regional = 1;
			token++;
		}
		
		/* Parse frequency. Valid AF codes 1..204 = 87.6..107.9 MHz. */
		double freq_mhz = atof(token);
		if (freq_mhz < 87.6 || freq_mhz > 107.9) {
			LOGP(DRADIO, LOGL_ERROR, "AF Method B: Invalid frequency %.1f MHz (valid: 87.6-107.9)\n", freq_mhz);
			return -1;
		}
		
		uint16_t freq_01mhz = (uint16_t)(freq_mhz * 10 + 0.5);
		
		if (first) {
			/* First element must be tuning frequency */
			if (!is_tuning) {
				LOGP(DRADIO, LOGL_ERROR, "AF Method B: First element must be tuning frequency (T prefix)\n");
				return -1;
			}
			out->tuning_freq = freq_01mhz;
			first = 0;
		} else {
			/* Subsequent elements are AFs */
			if (out->af_count >= RDS_AF_METHOD_B_MAX_AFS) {
				LOGP(DRADIO, LOGL_ERROR, "AF Method B: Max 12 AFs per list\n");
				return -1;
			}
			out->af_freq[out->af_count] = freq_01mhz;
			out->af_is_regional[out->af_count] = is_regional;
			out->af_count++;
		}
		
		token = strtok_r(NULL, ", \t", &saveptr);
	}
	
	if (out->tuning_freq == 0) {
		LOGP(DRADIO, LOGL_ERROR, "AF Method B: No tuning frequency specified\n");
		return -1;
	}
	
	/* Debug: AF Method B parse result (shown when log level includes DEBUG) */
	LOGP(DRADIO, LOGL_DEBUG, "AF Method B: Parsed tuning=%.1f, %d AFs\n",
	     out->tuning_freq / 10.0, out->af_count);
	
	return 0;
}

/**
 * Build AF code sequence for Method B transmission.
 * 
 * Generates: [count_code, tuning_freq], then pairs [F1, F2]
 * 
 * Pair ordering follows specification:
 *   Same programme: F1 < F2 (ascending)
 *   Regional:       F1 > F2 (descending)
 * 
 * Tuning frequency can appear in either F1 or F2 position.
 * 
 * @return Number of codes generated, or -1 on error
 */
int rds_af_method_b_build_codes(const rds_af_method_b_list_t *list, uint8_t *codes, int max_codes)
{
	if (!list || !codes || max_codes < 4)
		return -1;
	
	if (list->af_count == 0 || list->tuning_freq == 0)
		return 0;
	
	int idx = 0;
	uint8_t tuning_code = (uint8_t)(list->tuning_freq - 875);
	
	/* Header: [count_code, tuning_freq]
	 * Count = 1 (tuning) + 2 x af_count (each pair has 2 frequencies)
	 * Method B count is ALWAYS ODD (1 + even number) */
	uint8_t count = 1 + 2 * list->af_count;
	if (count > 25) count = 25;  /* Max per spec */
	codes[idx++] = RDS_AF_NO_AF + count;  /* 224 + count */
	codes[idx++] = tuning_code;
	
	/* AF pairs: [F1, F2] with ordering based on regional flag
	 * Same programme: F1 < F2 (ascending order)
	 * Regional:       F1 > F2 (descending order) */
	for (int i = 0; i < list->af_count && idx + 1 < max_codes; i++) {
		uint8_t af_code = (uint8_t)(list->af_freq[i] - 875);
		
		if (list->af_is_regional[i]) {
			/* Regional: F1 > F2 (descending) */
			if (tuning_code > af_code) {
				codes[idx++] = tuning_code;
				codes[idx++] = af_code;
			} else {
				codes[idx++] = af_code;
				codes[idx++] = tuning_code;
			}
		} else {
			/* Same programme: F1 < F2 (ascending) */
			if (tuning_code < af_code) {
				codes[idx++] = tuning_code;
				codes[idx++] = af_code;
			} else {
				codes[idx++] = af_code;
				codes[idx++] = tuning_code;
			}
		}
	}
	
	return idx;
}

/* ============================================================
 * AF METHOD B Decoder Helper Functions (IEC 62106 S3.2.1.6.4)
 * ============================================================ */


/**
 * Compare two Method B history entries for equality.
 * @return 1 if equal, 0 if different
 */
static int rds_af_method_b_lists_equal(rds_af_method_b_history_t *a, 
                                        rds_af_method_b_dec_t *b)
{
	if (a->pi != b->pi || a->tuning_freq != b->tuning_freq)
		return 0;
	if (a->received_count != b->received_count)
		return 0;
	
	for (int i = 0; i < a->received_count; i++) {
		if (a->af_freq[i] != b->af_freq[i] ||
		    a->af_is_regional[i] != b->af_is_regional[i])
			return 0;
	}
	return 1;
}

/**
 * Add current Method B list to history.
 * If identical entry exists, move to top. Otherwise insert new.
 */
static void rds_af_method_b_add_to_history(rds_decoder_t *rds)
{
	rds_af_method_b_dec_t *dec = &rds->af_method_b_dec;
	
	/* Check if identical entry exists */
	for (int i = 0; i < dec->history_count; i++) {
		if (rds_af_method_b_lists_equal(&dec->history[i], dec)) {
			/* Move to top */
			rds_af_method_b_history_t tmp = dec->history[i];
			memmove(&dec->history[1], &dec->history[0], 
			        i * sizeof(rds_af_method_b_history_t));
			dec->history[0] = tmp;
			dec->history[0].timestamp = get_time_t();
			return;
		}
	}
	
	/* Insert new entry at top, shift others down */
	if (dec->history_count < RDS_AF_METHOD_B_HISTORY_MAX)
		dec->history_count++;
	memmove(&dec->history[1], &dec->history[0],
	        (dec->history_count - 1) * sizeof(rds_af_method_b_history_t));
	
	/* Copy current state to history[0] */
	dec->history[0].pi = dec->pi;
	dec->history[0].tuning_freq = dec->tuning_freq;
	dec->history[0].expected_count = dec->expected_count;
	dec->history[0].received_count = dec->received_count;
	memcpy(dec->history[0].af_freq, dec->af_freq, sizeof(dec->af_freq));
	memcpy(dec->history[0].af_is_regional, dec->af_is_regional, 
	       sizeof(dec->af_is_regional));
	memcpy(dec->history[0].af_status, dec->af_status, sizeof(dec->af_status));
	dec->history[0].timestamp = get_time_t();
	dec->history[0].complete = 1;
}

/**
 * Analyze completed AF collector and decode as Method A or B.
 * Called when expected AF count has been received.
 */
static void rds_af_decode_complete(rds_decoder_t *rds)
{
	rds_af_collector_t *col = &rds->af_collector;
	
	/* Check if count < 3 OR count is even: immediate Method A
	 * Method B count is always odd (1 + 2*N pairs) and >= 3 */
	if (col->expected_count < 3 || (col->expected_count % 2) == 0) {
		/* Decode as Method A */
		rds_af_method_a_dec_t *afd = &rds->af_method_a_dec;
		afd->complete = 1;
		
		/* Check if all received with good/corrected status - save as last_good */
		int all_good = 1;
		for (int i = 0; i < afd->received_count; i++) {
			if (afd->status[i] > RDS_STATUS_CORRECTED) {
				all_good = 0;
				break;
			}
		}
		if (all_good && afd->received_count > 0) {
			afd->last_good_pi = rds->pi;
			afd->last_good_tuning = 0;  /* Tuned frequency not tracked for Method A */
			afd->last_good_count = afd->received_count;
			memcpy(afd->last_good_freq, afd->freq, sizeof(afd->freq));
			memcpy(afd->last_good_type, afd->type, sizeof(afd->type));
			afd->last_good_time = get_time_t();
			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 0A: AF Method A complete, %d freqs saved as last good\n",
				     afd->received_count);
		} else if (rds->verbose) {
			LOGP(DRADIO, LOGL_INFO, "RDS 0A: AF list complete (Method A), %d frequencies\n",
			     afd->received_count);
		}
		col->header_received = 0;
		return;
	}
	
	/* Check for all good/corrected status */
	for (int i = 0; i < col->received_pairs * 2; i++) {
		if (col->status[i] > RDS_STATUS_CORRECTED) {
			/* Bad status - cannot reliably determine method */
			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 0A: AF list has errors, using Method A\n");
			rds->af_method_a_dec.complete = 1;
			col->header_received = 0;
			return;
		}
	}
	
	/* Check Method B pattern: tuning_freq in all pairs after header */
	uint8_t tuning_code = col->codes[1];
	int is_method_b = 1;
	
	for (int i = 2; i < col->received_pairs * 2; i += 2) {
		uint8_t f1 = col->codes[i];
		uint8_t f2 = col->codes[i + 1];
		
		/* Skip filler codes */
		if (f1 == RDS_AF_FILLER || f2 == RDS_AF_FILLER)
			continue;
		
		/* Tuning freq must be in position 1 OR position 2 */
		if (f1 != tuning_code && f2 != tuning_code) {
			is_method_b = 0;
			break;
		}
	}
	
	if (is_method_b) {
		/* Decode as Method B */
		rds_af_method_b_dec_t *dec = &rds->af_method_b_dec;
		
		dec->pi = col->pi;
		dec->tuning_freq = RDS_AF_FM_BASE + tuning_code;
		dec->expected_count = col->expected_count;
		dec->received_count = 0;
		
		/* Extract AF pairs with regional detection */
		for (int i = 2; i < col->received_pairs * 2 && dec->received_count < RDS_AF_METHOD_B_MAX_AFS; i += 2) {
			uint8_t f1 = col->codes[i];
			uint8_t f2 = col->codes[i + 1];
			
			if (f1 == RDS_AF_FILLER || f2 == RDS_AF_FILLER)
				continue;
			
			int idx = dec->received_count;
			
			/* Identify AF (the one that's NOT tuning_freq) */
			uint8_t af_code = (f1 == tuning_code) ? f2 : f1;
			dec->af_freq[idx] = RDS_AF_FM_BASE + af_code;
			
			/* Regional detection: F1 > F2 = regional, F1 < F2 = same */
			dec->af_is_regional[idx] = (f1 > f2);
			
			dec->af_status[idx] = (col->status[i] == RDS_STATUS_VALID && 
			                       col->status[i+1] == RDS_STATUS_VALID) ?
			                      RDS_STATUS_VALID : RDS_STATUS_CORRECTED;
			dec->received_count++;
		}
		
		/* Add to history */
		rds_af_method_b_add_to_history(rds);
		
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 0A: AF Method B decoded, tuning=%.1f, %d AFs\n",
			     dec->tuning_freq / 10.0, dec->received_count);
	} else {
		/* Method A - already decoded during collection */
		rds_af_method_a_dec_t *afd = &rds->af_method_a_dec;
		afd->complete = 1;
		
		/* Check if all received with good/corrected status - save as last_good */
		int all_good = 1;
		for (int i = 0; i < afd->received_count; i++) {
			if (afd->status[i] > RDS_STATUS_CORRECTED) {
				all_good = 0;
				break;
			}
		}
		if (all_good && afd->received_count > 0) {
			afd->last_good_pi = rds->pi;
			afd->last_good_tuning = 0;
			afd->last_good_count = afd->received_count;
			memcpy(afd->last_good_freq, afd->freq, sizeof(afd->freq));
			memcpy(afd->last_good_type, afd->type, sizeof(afd->type));
			afd->last_good_time = get_time_t();
			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 0A: AF Method A complete, %d freqs saved as last good\n",
				     afd->received_count);
		} else if (rds->verbose) {
			LOGP(DRADIO, LOGL_INFO, "RDS 0A: AF list complete (Method A), %d frequencies\n",
			     afd->received_count);
		}
	}
	
	/* Reset collector */
	col->header_received = 0;
}


/* ============================================================
 * Build Group 0A: Basic Tuning and Switching Information
 * IEC 62106 S6.1.5.1 - MANDATORY group for RDS transmission
 *
 * Group 0A provides essential tuning information including the
 * Programme Service name (PS) and Alternative Frequencies (AF).
 *
 * Block Structure:
 *   Block A [16 bits]: PI code
 *   Block B [16 bits]:
 *     - Bits 15-12: Group type (0000)
 *     - Bit 11:     Version (0 = A)
 *     - Bit 10:     TP (Traffic Programme)
 *     - Bits 9-5:   PTY (Programme Type)
 *     - Bit 4:      TA (Traffic Announcement)
 *     - Bit 3:      M/S (Music=1 / Speech=0)
 *     - Bit 2:      DI (Decoder Info, segment-dependent)
 *     - Bits 1-0:   PS segment address (0-3)
 *   Block C [16 bits]: AF1 (8 bits) + AF2 (8 bits)
 *   Block D [16 bits]: PS chars (2 per group)
 *
 * Complete PS name (8 chars) requires 4 groups (segments 0-3).
 * ============================================================ */

/* ============================================================
 * PAGING BCD AND ADDRESS UTILITIES (EN 50067 Annex M)
 * ============================================================ */

/* Encode digit string to BCD nibbles.
 * '0'-'9' -> 0x0-0x9, ' ' -> 0xA.
 * Returns number of nibbles written. */
int rds_paging_bcd_encode(const char *digits, int len, uint8_t *nibbles, int max_nibbles)
{
	int i, count = 0;

	for (i = 0; i < len && count < max_nibbles; i++) {
		if (digits[i] >= '0' && digits[i] <= '9')
			nibbles[count++] = digits[i] - '0';
		else if (digits[i] == ' ')
			nibbles[count++] = RDS_PAGING_BCD_SPACE;
	}
	return count;
}

/* Encode functions-message characters to hex nibbles (EN 50067 M.3.5.6).
 * Functions use the full 0-F range (0xA is a literal hex digit here, not the
 * BCD space); a literal space maps to 0xA as in the numeric convention. */
int rds_paging_hex_encode(const char *digits, int len, uint8_t *nibbles, int max_nibbles)
{
	int i, count = 0;

	for (i = 0; i < len && count < max_nibbles; i++) {
		char c = digits[i];
		if (c >= '0' && c <= '9')
			nibbles[count++] = c - '0';
		else if (c >= 'A' && c <= 'F')
			nibbles[count++] = 10 + (c - 'A');
		else if (c >= 'a' && c <= 'f')
			nibbles[count++] = 10 + (c - 'a');
		else if (c == ' ')
			nibbles[count++] = RDS_PAGING_BCD_SPACE;
	}
	return count;
}

/* Decode BCD nibbles to digit string.
 * 0x0-0x9 -> '0'-'9', 0xA -> ' '.
 * Nibbles 0xB-0xF treated as space with warning.
 * Returns string length (not including NUL). */
int rds_paging_bcd_decode(const uint8_t *nibbles, int count, char *digits, int max_len)
{
	int i, len = 0;

	for (i = 0; i < count && len < max_len - 1; i++) {
		if (nibbles[i] <= RDS_PAGING_BCD_MAX)
			digits[len++] = '0' + nibbles[i];
		else if (nibbles[i] == RDS_PAGING_BCD_SPACE)
			digits[len++] = ' ';
		else {
			LOGP(DRADIO, LOGL_DEBUG, "RDS Paging: invalid BCD nibble 0x%X, treating as space\n", nibbles[i]);
			digits[len++] = ' ';
		}
	}
	digits[len] = '\0';
	return len;
}

/* Decode functions-message nibbles to a hex string (EN 50067 M.3.5.6).
 * 0x0-0x9 -> '0'-'9', 0xA-0xF -> 'A'-'F' (full hex range, no space mapping). */
int rds_paging_hex_decode(const uint8_t *nibbles, int count, char *digits, int max_len)
{
	int i, len = 0;

	for (i = 0; i < count && len < max_len - 1; i++) {
		uint8_t n = nibbles[i] & 0x0F;
		digits[len++] = (n < 10) ? ('0' + n) : ('A' + (n - 10));
	}
	digits[len] = '\0';
	return len;
}

/* Decode a variable-length data group's nibbles by message type: functions
 * use the full hex 0-F alphabet, numeric uses BCD (0-9 with 0xA = space). */
static int rds_paging_vdata_decode(enum rds_paging_msg_type type,
				   const uint8_t *nibbles, int count,
				   char *digits, int max_len)
{
	if (type == RDS_PAGING_FUNCTIONS)
		return rds_paging_hex_decode(nibbles, count, digits, max_len);
	return rds_paging_bcd_decode(nibbles, count, digits, max_len);
}

/* Check that n more characters fit the reassembly buffer. A message longer
 * than RDS_PAGING_MSG_MAX is cut there, the cut is logged once per message. */
static int rds_paging_dec_room(rds_paging_dec_t *pd, int n)
{
	if (pd->msg_len + n <= (int)sizeof(pd->msg_buf) - 1)
		return 1;
	if (!pd->overflow_logged) {
		pd->overflow_logged = 1;
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: addr=%02u-%04u message longer than %d, rest dropped\n",
		     pd->address / 10000, pd->address % 10000, RDS_PAGING_MSG_MAX);
	}
	return 0;
}

/* Warn when a received alpha, vnum or functions message is longer than the
 * recommended maximum of EN 50067 (M.2.1.6.4, M.3.5.4 to M.3.5.7). */
static void rds_paging_dec_check_len(const rds_paging_dec_t *pd)
{
	int max;

	if (pd->msg_type == RDS_PAGING_ALPHA)
		max = pd->last_ni ? RDS_PAGING_ALPHA_INTL_MAX : RDS_PAGING_ALPHA_MAX;
	else
		max = pd->last_ni ? RDS_PAGING_VNUM_INTL_MAX : RDS_PAGING_VNUM_MAX;
	if (pd->msg_len > max)
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: warning: addr=%02u-%04u message of %d is longer than the recommended maximum of %d\n",
		     pd->address / 10000, pd->address % 10000, pd->msg_len, max);
}

/* Human-readable helpers for paging log fields */
const char *rds_paging_type_name(enum rds_paging_msg_type type)
{
	switch (type) {
	case RDS_PAGING_TONE:  return "TONE";
	case RDS_PAGING_NUM10: return "NUM10";
	case RDS_PAGING_NUM18: return "NUM18";
	case RDS_PAGING_ALPHA: return "ALPHA";
	case RDS_PAGING_VNUM:  return "VNUM";
	case RDS_PAGING_FUNCTIONS: return "FUNC";
	case RDS_PAGING_INTL15: return "INTL15";
	case RDS_PAGING_INTLFUNC: return "INTLFUNC";
	default:               return "?";
	}
}

/* Pack 6-digit address into Block C (16 bits) and Block D upper byte (8 bits).
 * address = Y1Y2Z1Z2Z3Z4 as integer (e.g. 100466).
 * Block C: Y1(4) Y2(4) Z1(4) Z2(4)
 * Block D upper: Z3(4) Z4(4) */
void rds_paging_addr_pack(uint32_t address, uint16_t *block_c, uint8_t *block_d_hi)
{
	uint8_t d[6];

	/* Extract 6 digits from integer */
	d[0] = (address / 100000) % 10;	/* Y1 */
	d[1] = (address / 10000) % 10;	/* Y2 */
	d[2] = (address / 1000) % 10;	/* Z1 */
	d[3] = (address / 100) % 10;	/* Z2 */
	d[4] = (address / 10) % 10;	/* Z3 */
	d[5] = address % 10;		/* Z4 */

	*block_c = (d[0] << 12) | (d[1] << 8) | (d[2] << 4) | d[3];
	*block_d_hi = (d[4] << 4) | d[5];
}

/* Unpack address from Block C and Block D upper byte.
 * Returns 6-digit integer. */
uint32_t rds_paging_addr_unpack(uint16_t block_c, uint8_t block_d_hi)
{
	uint32_t addr;

	addr  = ((block_c >> 12) & 0xF) * 100000;
	addr += ((block_c >> 8) & 0xF) * 10000;
	addr += ((block_c >> 4) & 0xF) * 1000;
	addr += (block_c & 0xF) * 100;
	addr += ((block_d_hi >> 4) & 0xF) * 10;
	addr += block_d_hi & 0xF;

	return addr;
}

/* ============================================================
 * PAGING MESSAGE QUEUE AND API
 * ============================================================ */

/* Forward declarations */
static void rds_paging_precompute(rds_paging_frames_t *fr, const rds_paging_msg_t *msg);

/* Per-address call counter (EN 50067 M.3.5, P3-P0).
 * Returns next counter value (1-15) for the given address.
 * Counter wraps from 15 back to 1. */
static uint8_t rds_paging_next_counter(rds_paging_enc_t *pag, uint32_t address)
{
	int slot = address % RDS_PAGING_ADDR_HASH_SIZE;
	/* Simple linear probe -- if slot is occupied by a different address,
	 * scan forward. For typical paging loads this is fine. */
	int i;
	for (i = 0; i < RDS_PAGING_ADDR_HASH_SIZE; i++) {
		int idx = (slot + i) % RDS_PAGING_ADDR_HASH_SIZE;
		if (pag->call_counters[idx].counter == 0 ||
		    pag->call_counters[idx].address == address) {
			pag->call_counters[idx].address = address;
			uint8_t c = pag->call_counters[idx].counter;
			c = (c >= RDS_PAGING_COUNTER_MAX) ? 1 : c + 1;
			pag->call_counters[idx].counter = c;
			return c;
		}
	}
	/* Table full -- return 1 (best effort) */
	return 1;
}

/* Build enhanced paging control byte (block D lower byte).
 * EN 50067 M.3.5, Table M.12.
 * Only applies to tone-only and alpha address groups.
 * Basic 10/18-digit numeric uses a different format where the
 * lower byte carries message digits, not a control byte. */
static uint8_t rds_paging_build_ctrl(const rds_paging_msg_t *msg)
{
	uint8_t ctrl = 0;

	ctrl |= (msg->call_counter & 0x0F);		/* P3-P0: bits 3-0 */
	ctrl |= (msg->is_repeat ? 1 : 0) << RDS_PAGING_CTRL_R_BIT;	/* R: bit 4 */

	switch (msg->type) {
	case RDS_PAGING_TONE:
		/* E2 E1 E0 R P3 P2 P1 P0 */
		ctrl |= (msg->tonetype & 0x07) << RDS_PAGING_CTRL_E_SHIFT;
		break;
	case RDS_PAGING_ALPHA:
		/* 0 0 NI R P3 P2 P1 P0 */
		ctrl |= (msg->ni & 1) << RDS_PAGING_CTRL_NI_BIT;
		ctrl |= (RDS_PAGING_CTRL_MT_ALPHA << RDS_PAGING_CTRL_MT_SHIFT);
		break;
	case RDS_PAGING_NUM10:
	case RDS_PAGING_NUM18:
	case RDS_PAGING_INTL15:
	case RDS_PAGING_INTLFUNC:
		/* Basic / international basic formats: no control byte (the block D
		 * lower byte carries message digits or country-code digits). */
		break;
	case RDS_PAGING_VNUM:
		/* 0 1 NI R P3 P2 P1 P0 */
		ctrl |= (msg->ni & 1) << RDS_PAGING_CTRL_NI_BIT;
		ctrl |= (RDS_PAGING_CTRL_MT_NUMERIC << RDS_PAGING_CTRL_MT_SHIFT);
		break;
	case RDS_PAGING_FUNCTIONS:
		/* 1 1 NI R P3 P2 P1 P0 */
		ctrl |= (msg->ni & 1) << RDS_PAGING_CTRL_NI_BIT;
		ctrl |= (RDS_PAGING_CTRL_MT_FUNCTIONS << RDS_PAGING_CTRL_MT_SHIFT);
		break;
	}

	return ctrl;
}

static rds_paging_msg_t *rds_paging_msg_alloc(enum rds_paging_msg_type type,
					       uint32_t address, const char *data,
					       int data_len, int repeats, double interval)
{
	rds_paging_msg_t *msg = calloc(1, sizeof(*msg));
	if (!msg)
		return NULL;
	msg->type = type;
	msg->address = address;
	if (data && data_len > 0) {
		if (data_len > (int)sizeof(msg->data) - 1)
			data_len = sizeof(msg->data) - 1;
		memcpy(msg->data, data, data_len);
	}
	msg->data_len = data_len;
	msg->repeats_left = repeats;
	msg->sends_total = repeats + 1;
	msg->repeat_interval = interval;
	msg->next_send_time = 0;
	msg->next = NULL;
	return msg;
}

static void rds_paging_msg_free(rds_paging_msg_t *msg)
{
	pages_remove(&msg->page);
	free(msg);
}

/* the queue (application) */
static void rds_paging_enqueue(rds_paging_queue_t *q, rds_paging_msg_t *msg)
{
	rds_paging_msg_t **at = &q->queue_head;

	if (msg->priority && !msg->is_repeat) {
		while (*at && (*at)->priority && !(*at)->is_repeat)
			at = &(*at)->next;
		msg->next = *at;
		*at = msg;
		if (!msg->next)
			q->queue_tail = msg;
		q->queue_count++;
		return;
	}
	msg->next = NULL;
	if (q->queue_tail)
		q->queue_tail->next = msg;
	else
		q->queue_head = msg;
	q->queue_tail = msg;
	q->queue_count++;
}

static rds_paging_msg_t *rds_paging_dequeue(rds_paging_queue_t *q)
{
	rds_paging_msg_t *msg = q->queue_head;
	if (!msg)
		return NULL;
	q->queue_head = msg->next;
	if (!q->queue_head)
		q->queue_tail = NULL;
	msg->next = NULL;
	q->queue_count--;
	return msg;
}

/* the queue emptied, the scan stopped (application) */
static void rds_paging_queue_clear(rds_paging_queue_t *q)
{
	rds_paging_msg_t *msg;
	while ((msg = rds_paging_dequeue(q)) != NULL)
		rds_paging_msg_free(msg);
	q->scan_active = 0;
}

/* the queue emptied (application) and the call on air dropped (protocol) */
static void rds_paging_queue_destroy(rds_paging_enc_t *pag)
{
	if (pag->q)
		rds_paging_queue_clear(pag->q);
	if (pag->tx_msg) {
		rds_paging_msg_free(pag->tx_msg);
		pag->tx_msg = NULL;
	}
	pag->tx_active = 0;
}

/* per-message TX logs drop to INFO during a scan; the 60 s progress line stays at NOTICE */

/* The paging group clock (clk_groups, groups since the last 4A) drives the 1A
 * interval sync bits and the reduced 1A/7A schedule during a scan and with
 * battery saving. */
#define RDS_PAGING_TIMED(pag)	((pag)->enabled && ((pag)->scan_schedule || (pag)->battery_saving))

#define RDS_PAGING_SCAN_QUEUE	32	/* kept queued during a scan, rest is free for the FIFO */
#define RDS_PAGING_SCAN_ELIGIBLE 32	/* battery saving: calls kept queued that can be sent now */
#define RDS_PAGING_SCAN_QUEUE_BS (RDS_PAGING_QUEUE_MAX * 3 / 4) /* battery saving: queue limit */
/* Type 0 groups per second in the timed schedule. EN 50067 3.1.3: four
 * for PS; the rate may be reduced when capacity is needed for other
 * applications, but not below two. A scan uses the minimum. */
#define RDS_PAGING_0A_RATE(pag)	((pag)->scan_schedule ? RDS_PAGING_0A_PER_SEC_SCAN : RDS_PAGING_0A_PER_SEC)
/* Share of groups left for 7A in the timed schedule. Per 6 s interval
 * (~68.5 groups): 13 x 1A and 6 x RDS_PAGING_0A_RATE x 0A. */
#define RDS_PAGING_GROUPS_6S	(6000000.0 / RDS_PAGING_GROUP_US)
#define RDS_PAGING_7A_PERCENT(pag) (100.0 * (RDS_PAGING_GROUPS_6S - 13 - 6 * RDS_PAGING_0A_RATE(pag)) / RDS_PAGING_GROUPS_6S)

/* Interval number (0-9) and position in it (ms) from the paging group clock. */
static void rds_paging_clock(const rds_paging_enc_t *pag, unsigned *interval, unsigned *pos_ms)
{
	uint64_t ms = (uint64_t)pag->clk_groups * RDS_PAGING_GROUP_US / 1000;

	if (ms > 59999)
		ms = 59999;
	*interval = (unsigned)(ms / 6000);
	*pos_ms = (unsigned)(ms % 6000);
}

/* First marker of an interval (1A #1, or 4A in interval 0): with enhanced
 * paging, 13A sub type 0 (25 bits, one group) or 1+2 (50 bits, two groups)
 * follow it (EN 50067 M.3.4.1.1). */
static void rds_paging_marker(rds_paging_enc_t *pag)
{
	pag->pending_13a = pag->enhanced ? (pag->notify_50bit ? 2 : 1) : 0;
	pag->notify_sty = 0;	/* 50 bits: STY 001 first, then STY 010 */
}

/* Returns 1 if the paging group clock is at a new 1A slot of the interval
 * layout (EN 50067 M.2.1.3): slot 0 at the interval start, slot 1 one second
 * later, then RDS_PAGING_SCAN_SLOTS equally spaced slots. Sets the interval
 * number and the 1A number within the interval for the sync bits. */
static int rds_paging_1a_slot(rds_paging_enc_t *pag)
{
	unsigned interval, pos, slot;
	uint32_t key;

	rds_paging_clock(pag, &interval, &pos);
	slot = (pos < 1000) ? 0 : 1 + (pos - 1000) * RDS_PAGING_SCAN_SLOTS / 5000;
	key = interval * 16 + slot;
	if (key == pag->clk_last_key)
		return 0;
	pag->clk_last_key = key;
	pag->clk_interval = interval;
	pag->clk_1a_n = (slot < 5) ? slot + 1 : 6;
	if (slot == 0)
		rds_paging_marker(pag);
	return 1;
}

/* Align the group clock to the wall clock minute, so interval 0 starts at the
 * next 4A. The startup 4A is skipped, the next 4A is the real minute edge. */
static void rds_paging_clock_sync(rds_encoder_t *rds)
{
	rds_paging_enc_t *pag = &rds->paging;
	struct timespec ts;
	time_t now;
	uint64_t ms;

	get_realtime(&ts);
	now = ts.tv_sec + rds->ct_correction;
	ms = (uint64_t)(now % 60) * 1000 + ts.tv_nsec / 1000000;
	pag->clk_groups = ms * 1000 / RDS_PAGING_GROUP_US;
	pag->clk_last_key = 0xffffffff;
	pag->clk_last_0a = 0xffffffff;
	rds->last_ct_minute = now;
}

/* EN 50067 M.2.1.3: a pager belongs to the interval of the last digit d of its
 * address; paging calls are placed in interval d or in the two intervals
 * following it. A pager leaves battery saving at the start of the third
 * interval after its own (M.2.1.3) and treats a call outside the window as
 * loss of interval sync, so a call must also end inside the window.
 *
 * Returns 1 if a call of 'groups' groups fits into the rest of the window of
 * 'address' now. *k_out = number of intervals left after the current one
 * (0..2), the call with the smallest k expires first and is sent first. */
static int rds_paging_slot_ok(const rds_paging_enc_t *pag, uint32_t address, int groups, int *k_out)
{
	unsigned interval, pos, d = address % 10, off;
	int k;
	double left_ms, avail;

	rds_paging_clock(pag, &interval, &pos);
	off = (interval + 10 - d) % 10;
	if (off > 2)
		return 0;
	k = 2 - (int)off;
	left_ms = (double)(6000 - pos) + 6000.0 * k;
	/* groups of 7A that fit in the rest of the window; one group of margin */
	avail = left_ms * RDS_PAGING_7A_PERCENT(pag) / 100.0 / (RDS_PAGING_GROUP_US / 1000.0) - 1.0;
	if (k_out)
		*k_out = k;
	return avail >= groups;
}

/* Number of groups a queued message takes on air, from the same encoder that
 * builds it - into frames on the stack, so the call on air is never
 * touched. */
static int rds_paging_msg_groups(rds_paging_msg_t *msg)
{
	if (!msg->ngroups) {
		rds_paging_frames_t count;

		memset(&count, 0, sizeof(count));
		rds_paging_precompute(&count, msg);
		msg->ngroups = (uint8_t)count.tx_total_groups;
	}
	return msg->ngroups;
}

/* The protocol's answers to the queue (rds_paging_queue_ops_t), arg = the
 * paging encoder */
static int rds_paging_op_battery_saving(void *arg)
{
	return ((const rds_paging_enc_t *)arg)->battery_saving;
}

static int rds_paging_op_fits(void *arg, uint32_t address, int groups, int *k_out)
{
	return rds_paging_slot_ok(arg, address, groups, k_out);
}

static double rds_paging_op_capacity(void *arg)
{
	const rds_paging_enc_t *pag = arg;

	return 3 * 6000.0 * RDS_PAGING_7A_PERCENT(pag) / 100.0 / (RDS_PAGING_GROUP_US / 1000.0) - 1.0;
}

static int rds_paging_op_groups(void *arg, rds_paging_msg_t *msg)
{
	(void)arg;
	return rds_paging_msg_groups(msg);
}

static void rds_paging_op_clock(void *arg, unsigned *interval, unsigned *pos_ms)
{
	rds_paging_clock(arg, interval, pos_ms);
}

/* The queue the paging protocol takes its calls from (NULL: none), and its
 * questions answered by this protocol */
static void rds_paging_attach_queue(rds_paging_enc_t *pag, rds_paging_queue_t *q)
{
	pag->q = q;
	if (!q)
		return;
	q->ops.battery_saving = rds_paging_op_battery_saving;
	q->ops.fits = rds_paging_op_fits;
	q->ops.capacity = rds_paging_op_capacity;
	q->ops.groups = rds_paging_op_groups;
	q->ops.clock = rds_paging_op_clock;
	q->ops.arg = pag;
}

/* number of groups a scan message takes on air */
static int rds_paging_scan_groups(const rds_paging_queue_t *q)
{
	switch (q->scan_type) {
	case RDS_PAGING_TONE:
		return 1;
	case RDS_PAGING_NUM10:
		return 2;	/* address + 2 digits, then 8 digits */
	default:
		/* alpha: address group + one data group per 4 characters */
		return 1 + (q->scan_alpha_chars + 3) / 4;
	}
}

/* the address of every queued call, in queue order (the protocol's 13A
 * notification of pending calls) */
static void rds_paging_queue_addresses(const rds_paging_queue_t *q,
				       void (*fn)(uint32_t address, void *arg), void *arg)
{
	const rds_paging_msg_t *m;

	for (m = q->queue_head; m; m = m->next)
		fn(m->address, arg);
}

/* remove msg from the queue, prev is its predecessor (NULL for the head) */
static void rds_paging_unlink(rds_paging_queue_t *q, rds_paging_msg_t *prev, rds_paging_msg_t *msg)
{
	if (prev)
		prev->next = msg->next;
	else
		q->queue_head = msg->next;
	if (q->queue_tail == msg)
		q->queue_tail = prev;
	msg->next = NULL;
	q->queue_count--;
}

/* With battery saving a call has to fit the three interval windows of its
 * address. A longer call never does, it is dropped instead of waiting in the
 * queue for ever. */
static void rds_paging_bs_drop_unfit(rds_paging_queue_t *q)
{
	/* the protocol's window capacity */
	double max_groups = q->ops.capacity(q->ops.arg);
	rds_paging_msg_t *m, *prev = NULL, *next;

	for (m = q->queue_head; m; m = next) {
		int groups = q->ops.groups(q->ops.arg, m);

		next = m->next;
		if (groups > max_groups) {
			LOGP(DRADIO, LOGL_ERROR, "RDS Paging: addr=%02u-%04u needs %d groups, battery saving windows hold %d, dropped\n",
			     m->address / 10000, m->address % 10000, groups, (int)max_groups);
			rds_paging_unlink(q, prev, m);
			rds_paging_msg_free(m);
			continue;
		}
		prev = m;
	}
}

/* Keep the queue filled from the scan range (application); end the scan
 * when the last address has been transmitted - returns 1 then. The address
 * is carried in the payload (6 digits) so the pager that responded can be
 * identified. The protocol tells which calls fit their window now; on_air:
 * a call is on air (the scan is not complete before it is sent). */
static int rds_paging_queue_scan(rds_paging_queue_t *q, int on_air)
{
	int groups = rds_paging_scan_groups(q);
	int eligible = 0;
	int bs;

	if (!q->scan_active)
		return 0;

	bs = q->ops.battery_saving(q->ops.arg);

	/* With battery saving the scheduler holds back calls outside their
	 * interval window, so the queue is filled until enough calls can be
	 * sent now, not until it is full of calls that must wait. */
	if (bs) {
		rds_paging_msg_t *m;

		for (m = q->queue_head; m; m = m->next)
			if (m->next_send_time <= get_time() &&
			    q->ops.fits(q->ops.arg, m->address, m->ngroups ? m->ngroups : groups, NULL))
				eligible++;
	}

	while (q->scan_next < q->scan_end) {
		char text[8] = "";
		int len = 0;
		rds_paging_msg_t *msg;

		if (bs) {
			if (eligible >= RDS_PAGING_SCAN_ELIGIBLE || q->queue_count >= RDS_PAGING_SCAN_QUEUE_BS)
				break;
		} else if (q->queue_count >= RDS_PAGING_SCAN_QUEUE) {
			break;
		}

		if (q->scan_type == RDS_PAGING_ALPHA && q->scan_alpha_chars == 4)
			len = snprintf(text, sizeof(text), "%04u", (unsigned)(q->scan_next % 10000));
		else if (q->scan_type != RDS_PAGING_TONE)
			len = snprintf(text, sizeof(text), "%06u", (unsigned)q->scan_next);
		msg = rds_paging_msg_alloc(q->scan_type, q->scan_next, text, len, 0, 0);
		if (!msg)
			break;
		if (bs && q->ops.fits(q->ops.arg, q->scan_next, groups, NULL))
			eligible++;
		rds_paging_enqueue(q, msg);
		q->scan_next++;
	}

	/* Progress every 60 s: addresses completed (not merely queued) */
	{
		time_t now = get_time_t();

		if (now - q->scan_log_time >= 60) {
			uint32_t total = q->scan_end - q->scan_from;
			uint32_t done = q->scan_next - q->scan_from;
			double elapsed = difftime(now, q->scan_start_time);
			double rate, eta;

			done = (done > (uint32_t)q->queue_count) ? done - q->queue_count : 0;
			rate = (elapsed > 0) ? done / elapsed : 0;
			eta = (rate > 0) ? (total - done) / rate : 0;
			char extra[48] = "";

			q->scan_log_time = now;
			if (bs)
				snprintf(extra, sizeof(extra), ", %lu calls held for their interval", q->bs_deferred);
			LOGP(DRADIO, LOGL_NOTICE, "RDS Paging scan: %u of %u addresses sent (%.1f%%), queued up to %06u, %.2f addr/s, ETA %uh%02um%s\n",
			     (unsigned)done, (unsigned)total, 100.0 * done / total,
			     (unsigned)q->scan_next, rate,
			     (unsigned)(eta / 3600), (unsigned)(eta / 60) % 60, extra);
		}
	}

	/* complete: all queued and sent, nothing on air */
	if (q->scan_next >= q->scan_end && !q->queue_head && !on_air) {
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging scan: complete\n");
		q->scan_active = 0;
		return 1;
	}
	return 0;
}

/* the scan keeps the queue filled; when it is complete the protocol goes
 * back to its normal schedule */
static void rds_paging_scan_service(rds_encoder_t *rds)
{
	rds_paging_enc_t *pag = &rds->paging;

	if (pag->q && rds_paging_queue_scan(pag->q, pag->tx_active || pag->tx_msg)) {
		pag->scan_schedule = 0;
		rds_enc_scheduler_update(rds);
	}
}

/* Try to start transmitting the next queued message */
/* Display of a sent call: its log lines (a call of the address scan at INFO) */
static void rds_paging_tx_log(const rds_paging_tx_call_t *c)
{
	int lvl = c->scan ? LOGL_INFO : LOGL_NOTICE;
	uint32_t a = c->address;

	if (c->complete) {
		LOGP(DRADIO, lvl, "RDS Paging TX: %s addr=%02u-%04u complete (%d grp)\n",
		     rds_paging_type_name(c->type), a / 10000, a % 10000, c->groups);
		return;
	}
	if (c->type == RDS_PAGING_TONE)
		LOGP(DRADIO, lvl, "RDS Paging TX: %s addr=%02u-%04u grp=%d flag=%s tone=%d tx=%s cnt=%d repeat=%d/%d\n",
		     rds_paging_type_name(c->type), a / 10000, a % 10000,
		     c->groups, PAG_AB(c->ab_flag),
		     c->tonetype, PAG_R(c->is_repeat), c->call_counter, c->send_n, c->send_total);
	else {
		LOGP(DRADIO, lvl, "RDS Paging TX: %s addr=%02u-%04u len=%d grp=%d flag=%s %s tx=%s cnt=%d repeat=%d/%d msg=\"%.*s\"\n",
		     rds_paging_type_name(c->type), a / 10000, a % 10000,
		     c->data_len, c->groups, PAG_AB(c->ab_flag),
		     PAG_NI(c->ni), PAG_R(c->is_repeat), c->call_counter, c->send_n, c->send_total,
		     c->data_len, c->data);
		if (c->ni && c->country_code) {
			const char *cname = mcc_name(c->country_code);
			/* basic intl15/intlfunc (M.2.1.6.5/6) carry no OPC */
			if (c->type == RDS_PAGING_INTL15 || c->type == RDS_PAGING_INTLFUNC)
				LOGP(DRADIO, lvl, "RDS Paging TX:   international: MCC=%d (%s)\n",
				     c->country_code, cname ? cname : "unknown");
			else
				LOGP(DRADIO, lvl, "RDS Paging TX:   international: MCC=%d (%s) OPC=%d\n",
				     c->country_code, cname ? cname : "unknown", c->opc);
		}
	}
	if (c->battery_saving) {
		unsigned d = a % 10;

		LOGP(DRADIO, lvl, "RDS Paging TX:   interval I%u (%.1fs in), window of the address I%u-I%u\n",
		     c->interval, c->interval_pos_ms / 1000.0, d, (d + 2) % 10);
	}
}

/* A call starts (complete 0) or its last group is sent (complete 1): as a
 * record to the display and to the consumer */
static void rds_paging_sent(rds_encoder_t *rds, int complete)
{
	const rds_paging_enc_t *pag = &rds->paging;
	const rds_paging_msg_t *msg = pag->tx_msg;
	rds_paging_tx_call_t c;

	memset(&c, 0, sizeof(c));
	c.complete = complete;
	c.type = msg->type;
	c.address = msg->address;
	c.data = msg->data;
	c.data_len = msg->data_len;
	c.groups = pag->fr.tx_total_groups;
	c.ab_flag = pag->ab_flag;
	c.tonetype = msg->tonetype;
	c.ni = msg->ni;
	c.is_repeat = msg->is_repeat;
	c.call_counter = msg->call_counter;
	c.country_code = msg->country_code;
	c.opc = msg->opc;
	/* repeats_left counts down after each send (the completion) */
	c.send_n = msg->sends_total - msg->repeats_left;
	c.send_total = msg->sends_total;
	c.scan = pag->scan_schedule;
	if (!complete && pag->battery_saving) {
		c.battery_saving = 1;
		rds_paging_clock(pag, &c.interval, &c.interval_pos_ms);
	}

	if (rds->sink.paging)
		rds->sink.paging(rds->sink.arg, &c);
}

/* The queue's choice of the next call that may start now (application: the
 * send times, the order), asking the protocol (pag, read only) whether a
 * call fits the interval window of its address: without battery saving the
 * head of the queue when it is due; with it, after dropping calls that fit
 * no window, the due call whose window ends first, the rest keeps its
 * order. NULL: none now. */
static rds_paging_msg_t *rds_paging_queue_take(rds_paging_queue_t *q)
{
	rds_paging_msg_t *msg = q->queue_head;
	double now = get_time();

	if (!msg)
		return NULL;

	if (q->ops.battery_saving(q->ops.arg)) {
		/* Battery saving: only start a call inside the interval window
		 * of its address (see rds_paging_slot_ok()). Calls outside it
		 * stay queued, the one whose window ends first goes first,
		 * the rest keeps its queue order. */
		rds_paging_msg_t *best = NULL, *best_prev = NULL, *prev = NULL, *m;
		int best_k = 3;

		rds_paging_bs_drop_unfit(q);

		for (m = q->queue_head; m; prev = m, m = m->next) {
			int k;

			if (m->next_send_time > now)
				continue;
			if (!q->ops.fits(q->ops.arg, m->address, q->ops.groups(q->ops.arg, m), &k)) {
				if (!m->defer_logged) {
					unsigned iv, pos, d = m->address % 10;

					q->ops.clock(q->ops.arg, &iv, &pos);
					m->defer_logged = 1;
					q->bs_deferred++;
					LOGP(DRADIO, LOGL_INFO, "RDS Paging: addr=%02u-%04u held for its interval window I%u-I%u (now I%u, %.1fs into it)\n",
					     m->address / 10000, m->address % 10000, d, (d + 2) % 10, iv, pos / 1000.0);
				}
				continue;
			}
			if (k < best_k) {
				best = m;
				best_prev = prev;
				best_k = k;
			}
		}
		if (!best)
			return NULL;
		rds_paging_unlink(q, best_prev, best);
		return best;
	}
	if (msg->next_send_time > now)
		return NULL;	/* Head not ready yet, wait */
	return rds_paging_dequeue(q);
}

static void rds_paging_queue_done(rds_paging_queue_t *q, rds_paging_msg_t *msg);

static void rds_paging_start_next(rds_encoder_t *rds)
{
	rds_paging_enc_t *pag = &rds->paging;
	rds_paging_msg_t *msg;

	if (pag->tx_active || pag->off_air)
		return;

	/* A call sent but not yet completed (a call queued from the 'sent'
	 * callback, before the group's end completes it): back to the queue
	 * for its repeat, as the completion does - freeing it lost the repeat */
	if (pag->tx_msg) {
		rds_paging_msg_t *done = pag->tx_msg;

		pag->tx_msg = NULL;
		rds_paging_queue_done(pag->q, done);
	}
	if (!pag->q)
		return;

	rds_paging_scan_service(rds);

	/* the next call that may start now (the queue's choice) */
	msg = rds_paging_queue_take(pag->q);
	if (!msg)
		return;

	/* the protocol starts it */
	pag->tx_msg = msg;
	pag->ab_flag ^= 1;  /* Toggle A/B flag */

	/* Assign call counter and R flag (EN 50067 M.3.5).
	 * Original send: R=0, P3-P0 = next counter for address.
	 * Repeat: R=1, P3-P0 = same counter as original. */
	if (!msg->is_repeat && !msg->call_counter) {
		msg->call_counter = rds_paging_next_counter(pag, msg->address);
		msg->is_repeat = 0;
	}
	/* is_repeat and call_counter are preserved on re-enqueue */

	rds_paging_precompute(&pag->fr, msg);
	pag->tx_group_idx = 0;
	pag->tx_active = 1;
	rds_paging_sent(rds, 0);
}

/* A call is sent (application): queued again for its next repeat (R=1, after
 * its repeat interval) or freed */
static void rds_paging_queue_done(rds_paging_queue_t *q, rds_paging_msg_t *msg)
{
	pages_sent(&msg->page);
	if (q && msg->repeats_left > 0) {
		/* Re-enqueue for retransmission */
		msg->repeats_left--;
		msg->is_repeat = 1;  /* R=1 for subsequent transmissions */
		msg->next_send_time = get_time() + msg->repeat_interval;
		rds_paging_enqueue(q, msg);
	} else {
		rds_paging_msg_free(msg);
	}
}

/* Called when a message transmission completes (tx_active becomes 0) */
static void rds_paging_tx_complete(rds_encoder_t *rds)
{
	rds_paging_enc_t *pag = &rds->paging;
	rds_paging_msg_t *msg = pag->tx_msg;

	if (!msg)
		return;

	/* the call back to the queue, the protocol starts the next */
	pag->tx_msg = NULL;
	rds_paging_queue_done(pag->q, msg);
	rds_paging_start_next(rds);
}

/* Check a message length against the limit of its format. Returns -1 and the
 * reason when the message is refused.
 * hard=1: the standard gives a maximum, longer messages are refused.
 * hard=0: the standard gives a recommended maximum. Longer messages are
 * accepted with a warning up to RDS_PAGING_RECOMMENDED_FACTOR times that
 * value, beyond it they are refused. */
static int rds_paging_check_len(int len, int max, int hard, const char *what, char *why, size_t size)
{
	if (hard) {
		if (len > max) {
			snprintf(why, size, "%s message of %d is longer than the maximum of %d (EN 50067)", what, len, max);
			return -1;
		}
		return 0;
	}
	if (len > max * RDS_PAGING_RECOMMENDED_FACTOR) {
		snprintf(why, size, "%s message of %d is longer than %d times the recommended maximum of %d",
			 what, len, RDS_PAGING_RECOMMENDED_FACTOR, max);
		return -1;
	}
	if (len > max)
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging: warning: %s message of %d is longer than the recommended maximum of %d (EN 50067), a pager may not accept it\n",
		     what, len, max);
	return 0;
}

/* Check the characters of a numeric or functions message. Numeric messages
 * (basic, international 15 digit, variable length) carry BCD digits 0-9 and
 * the space (hex A). Functions messages carry hex digits 0-9 A-F (EN 50067
 * M.2.1.6.3, M.2.1.6.5, M.2.1.6.6, M.3.5.5, M.3.5.6). Returns -1 and the
 * reason at the first other character. */
static int rds_paging_check_chars(const char *s, int hex, const char *what, char *why, size_t size)
{
	int i;

	for (i = 0; s[i]; i++) {
		char c = s[i];

		if ((c >= '0' && c <= '9') || c == ' ')
			continue;
		if (hex && ((c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f')))
			continue;
		snprintf(why, size, "%s message has invalid character 0x%02X at position %d, valid are %s",
			 what, (unsigned char)c, i + 1, hex ? "0-9 A-F and space" : "0-9 and space");
		return -1;
	}
	return 0;
}

/* Public API: the protocol starts the next call now if one may start */
void rds_enc_paging_kick(rds_encoder_t *rds)
{
	rds_paging_start_next(rds);
}

/* Public API: the station transmits or not */
void rds_enc_paging_set_on_air(rds_encoder_t *rds, int on)
{
	rds_paging_enc_t *pag = &rds->paging;
	rds_paging_msg_t *msg = pag->tx_msg;

	if (pag->off_air == !on)
		return;
	pag->off_air = !on;
	if (on) {
		rds_paging_start_next(rds);
		return;
	}
	if (!pag->tx_active || !msg || !pag->q)
		return;
	LOGP(DRADIO, LOGL_NOTICE, "RDS Paging TX: %s addr=%02u-%04u not sent to its end (%d of %d grp), it waits for the carrier\n",
	     rds_paging_type_name(msg->type), msg->address / 10000, msg->address % 10000, pag->tx_group_idx, pag->fr.tx_total_groups);
	pag->tx_active = 0;
	pag->tx_msg = NULL;
	msg->next = pag->q->queue_head;
	pag->q->queue_head = msg;
	if (!pag->q->queue_tail)
		pag->q->queue_tail = msg;
	pag->q->queue_count++;
}

/* Public API: check a call and queue it */
int rds_tx_app_page(rds_tx_app_t *app, const rds_page_t *page, char *why, size_t size)
{
	enum rds_paging_msg_type type = page->type;
	const char *text = (type != RDS_PAGING_TONE && page->text) ? page->text : "";
	int len = strlen(text), ni = page->ni, sends = page->sends;
	double interval = page->interval;
	uint16_t country_code = page->country_code;
	uint8_t opc = page->opc;
	rds_paging_queue_t *q = &app->paging_queue;
	rds_paging_msg_t *msg;
	char shown[RDS_PAGING_DISP_SIZE];
	int rc = 0, intl, groups;

	if (!app->enc) {
		snprintf(why, size, "this station does not send (no --tx)");
		return -ENODEV;
	}
	if (!rds_enc_paging_get_enabled(app->enc)) {
		snprintf(why, size, "RDS paging is not enabled (--rds-paging)");
		return -ENODEV;
	}
	if (page->address > RDS_PAGING_ADDR_MAX) {
		snprintf(why, size, "address %u is out of range (max %d)", (unsigned)page->address, RDS_PAGING_ADDR_MAX);
		return -ERANGE;
	}
	if (ni) {
		if (type == RDS_PAGING_TONE) {
			snprintf(why, size, "tone-only has no NI bit (EN 50067 M.3.5.2)");
			return -EINVAL;
		}
		if (type == RDS_PAGING_NUM10 || type == RDS_PAGING_NUM18) {
			snprintf(why, size, "basic numeric (10/18) has no NI bit; use vnum for international numeric");
			return -EINVAL;
		}
		if (!country_code)
			country_code = rds_enc_paging_get_cc(app->enc);
		if (!opc)
			opc = rds_enc_paging_get_opc(app->enc);
		if (!country_code || !opc) {
			snprintf(why, size, "ni=1 requires cc=NNN and opc=N (per message or --rds-paging-cc/--rds-paging-opc)");
			return -EINVAL;
		}
		if (!mcc_valid(country_code)) {
			snprintf(why, size, "invalid MCC %d (must be 200-999)", country_code);
			return -EINVAL;
		}
	}
	if (type != RDS_PAGING_TONE && !len) {
		snprintf(why, size, "a message of this type requires a text");
		return -EINVAL;
	}

	intl = ni && country_code > 0;
	switch (type) {
	case RDS_PAGING_TONE:
		break;
	case RDS_PAGING_NUM10:
	case RDS_PAGING_NUM18:
		type = (len <= RDS_PAGING_NUM10_DIGITS) ? RDS_PAGING_NUM10 : RDS_PAGING_NUM18;
		rc = rds_paging_check_len(len, RDS_PAGING_NUM18_DIGITS, 1, "numeric", why, size);
		if (rc == 0)
			rc = rds_paging_check_chars(text, 0, "numeric", why, size);
		break;
	case RDS_PAGING_ALPHA:
		/* National alpha is basic paging with a maximum (M.2.1.6.4), international
		 * alpha is enhanced paging with a recommended maximum (M.3.5.7). */
		if (intl)
			rc = rds_paging_check_len(len, RDS_PAGING_ALPHA_INTL_MAX, 0, "international alpha", why, size);
		else
			rc = rds_paging_check_len(len, RDS_PAGING_ALPHA_MAX, 1, "alpha", why, size);
		break;
	case RDS_PAGING_VNUM:
		rc = rds_paging_check_len(len, intl ? RDS_PAGING_VNUM_INTL_MAX : RDS_PAGING_VNUM_MAX, 0,
					  intl ? "international vnum" : "vnum", why, size);
		if (rc == 0)
			rc = rds_paging_check_chars(text, 0, "vnum", why, size);
		break;
	case RDS_PAGING_FUNCTIONS:
		rc = rds_paging_check_len(len, intl ? RDS_PAGING_VNUM_INTL_MAX : RDS_PAGING_VNUM_MAX, 0,
					  intl ? "international functions" : "functions", why, size);
		if (rc == 0)
			rc = rds_paging_check_chars(text, 1, "functions", why, size);
		break;
	case RDS_PAGING_INTL15:
	case RDS_PAGING_INTLFUNC:
		if (!country_code) {
			snprintf(why, size, "a message of this type requires cc=NNN");
			return -EINVAL;
		}
		ni = 1;
		opc = 0;	/* not part of these formats */
		if (type == RDS_PAGING_INTL15) {
			rc = rds_paging_check_len(len, RDS_PAGING_INTL15_DIGITS, 1, "intl15", why, size);
			if (rc == 0)
				rc = rds_paging_check_chars(text, 0, "intl15", why, size);
		} else {
			rc = rds_paging_check_len(len, RDS_PAGING_INTLFUNC_DIGITS, 1, "intlfunc", why, size);
			if (rc == 0)
				rc = rds_paging_check_chars(text, 1, "intlfunc", why, size);
		}
		break;
	}
	if (rc < 0)
		return -EINVAL;

	if (q->queue_count >= RDS_PAGING_QUEUE_MAX) {
		snprintf(why, size, "the queue is full (%d messages)", q->queue_count);
		return -ENOSPC;
	}
	if (sends <= 0) sends = RDS_PAGING_DEFAULT_REPEATS;
	if (sends > RDS_PAGING_COUNTER_MAX) sends = RDS_PAGING_COUNTER_MAX;
	if (interval <= 0) interval = RDS_PAGING_DEFAULT_INTERVAL;

	msg = rds_paging_msg_alloc(type, page->address, text, len, sends - 1, interval);
	if (!msg) {
		snprintf(why, size, "out of memory");
		return -ENOMEM;
	}
	if (type == RDS_PAGING_TONE)
		msg->tonetype = (page->tonetype > 7) ? 0 : page->tonetype;
	if (type == RDS_PAGING_ALPHA || type == RDS_PAGING_VNUM || type == RDS_PAGING_FUNCTIONS
	 || type == RDS_PAGING_INTL15 || type == RDS_PAGING_INTLFUNC) {
		msg->ni = ni;
		msg->country_code = country_code;
		msg->opc = opc;
	}
	if (app->enc->paging.battery_saving) {
		groups = rds_paging_msg_groups(msg);
		if (groups > rds_paging_op_capacity(&app->enc->paging)) {
			snprintf(why, size, "it needs %d groups, the battery saving windows of a pager hold %d",
				 groups, (int)rds_paging_op_capacity(&app->enc->paging));
			free(msg);
			return -EINVAL;
		}
	}
	msg->app = app;
	msg->priority = page->priority;
	rc = pages_queue_add(&app->pages, &msg->page, msg);
	if (page->shown) {
		pages_text(&msg->page, page->shown, -1);
	} else if (type == RDS_PAGING_ALPHA) {
		rds_text_to_display((const uint8_t *)text, len, shown, sizeof(shown));
		pages_text(&msg->page, shown, -1);
	} else {
		pages_text(&msg->page, text, len);
	}
	rds_paging_enqueue(q, msg);
	rds_enc_paging_kick(app->enc);
	return rc;
}

static void rds_get_page(const void *obj, page_info_t *info)
{
	const rds_paging_msg_t *msg = obj;

	snprintf(info->address, sizeof(info->address), "%06u", (unsigned)msg->address);
	snprintf(info->type, sizeof(info->type), "%s", rds_paging_type_name(msg->type));
	if (msg->app->enc && msg->app->enc->paging.tx_msg == msg)
		info->state = PAGE_SENDING;
	else
		info->state = (msg->app->enc && msg->app->enc->paging.off_air) ? PAGE_NO_CARRIER : PAGE_WAITING;
	info->sent = msg->sends_total - msg->repeats_left - 1;
	info->repeat = msg->sends_total - 1;
	if (msg->next_send_time > get_time())
		info->due_at = msg->next_send_time;
}

static int rds_cancel_page(void *obj, char *why, size_t len)
{
	rds_paging_msg_t *msg = obj, *m, *prev = NULL;
	rds_paging_queue_t *q = &msg->app->paging_queue;

	for (m = q->queue_head; m && m != msg; m = m->next)
		prev = m;
	if (!m) {
		snprintf(why, len, "it is being sent");
		return -EBUSY;
	}
	rds_paging_unlink(q, prev, msg);
	rds_paging_msg_free(msg);
	return 0;
}

const pages_ops_t rds_pages = { .get = rds_get_page, .cancel = rds_cancel_page };

/* Public API: scan addresses from..to (inclusive) with one message each.
 * type: RDS_PAGING_TONE, RDS_PAGING_NUM10 or RDS_PAGING_ALPHA. */
/* the queue's scan of [from, to] (application; range and type checked by the
 * caller) */
static void rds_paging_queue_scan_start(rds_paging_queue_t *q, uint32_t from, uint32_t to,
					enum rds_paging_msg_type type)
{
	q->scan_from = from;
	q->scan_next = from;
	q->scan_end = to + 1;
	q->scan_start_time = get_time_t();
	q->scan_log_time = q->scan_start_time;
	q->scan_type = type;
	/* Alpha: 4 characters fit one data group (EN 50067 M.2.1.6.4, Fig. M.5:
	 * 4 characters per 7A group, segment 1111 carries the last four). If all
	 * scanned addresses share the group code Y1Y2, the individual code
	 * Z1..Z4 identifies the address. */
	q->scan_alpha_chars = (from / 10000 == to / 10000) ? 4 : 6;
	if (type == RDS_PAGING_ALPHA)
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging scan: alpha payload %s (%d groups per call)\n",
		     q->scan_alpha_chars == 4 ? "last 4 digits, group code is fixed by the range" :
					      "6 digits, range spans more than one group code",
		     rds_paging_scan_groups(q));
	q->scan_active = 1;
}

/* Public API: the scan's schedule on (the protocol half of a scan start) */
void rds_enc_paging_scan_schedule(rds_encoder_t *rds)
{
	/* the scan's schedule, the 4A minute marker pagers need for interval
	 * sync, the interval clock */
	rds->paging.scan_schedule = 1;
	rds_enc_set_ct_enabled(rds, 1);
	rds_paging_clock_sync(rds);
	rds_enc_scheduler_update(rds);
	rds_paging_start_next(rds);
}

/* Public API (application): the address scan */
int rds_tx_app_paging_scan_start(rds_tx_app_t *app, uint32_t from, uint32_t to,
				 enum rds_paging_msg_type type)
{
	if (!app->enc || !rds_enc_paging_get_enabled(app->enc) || from > to || to > RDS_PAGING_ADDR_MAX)
		return -1;
	if (type != RDS_PAGING_TONE && type != RDS_PAGING_NUM10 && type != RDS_PAGING_ALPHA)
		return -1;

	rds_paging_queue_scan_start(&app->paging_queue, from, to, type);
	rds_enc_paging_scan_schedule(app->enc);
	return 0;
}

/* Public API: battery saving (EN 50067 M.2.1.3). Pagers that use battery
 * saving sleep outside their interval, so the group clock drives the 1A
 * interval sync bits and the scheduler only starts a call inside the window
 * of its address (interval of its last digit and the two following). */
void rds_enc_paging_set_battery_saving(rds_encoder_t *rds, int enable)
{
	rds->paging.battery_saving = enable ? 1 : 0;
	if (enable) {
		/* pagers need the 4A minute marker for interval sync */
		rds_enc_set_ct_enabled(rds, 1);
		rds_paging_clock_sync(rds);
	}
	rds_enc_scheduler_update(rds);
}

/* Public API: enable/disable paging */
void rds_enc_paging_set_enabled(rds_encoder_t *rds, int enable)
{
	rds->paging.enabled = enable;
	if (!enable) {
		rds->paging.scan_schedule = 0;
		rds_paging_queue_destroy(&rds->paging);
	} else {
		/* Paging needs 4A at each minute and 1A once per second at the
		 * interval layout, driven by the paging group clock (M.2.1.1). */
		rds_enc_set_ct_enabled(rds, 1);
		rds_paging_clock_sync(rds);
	}
	rds_enc_scheduler_update(rds);
}

/* Public API: set RPC value for Group 1A */
void rds_enc_paging_set_rpc(rds_encoder_t *rds, uint8_t rpc)
{
	rds->paging.rpc = rpc & 0x1F;
}

/* Public API: enable/disable 13A address notification groups */
void rds_enc_paging_set_13a_notify(rds_encoder_t *rds, int enable)
{
	rds->paging.enhanced = enable;
	rds_enc_scheduler_update(rds);
}

/* Public API: set OPC for Group 1A (0=no enhanced paging, 1-15=operator) */
void rds_enc_paging_set_opc(rds_encoder_t *rds, uint8_t opc)
{
	rds->paging.intl_opc = opc & 0x0F;
}

/* Public API: set PAC for Group 1A variant 2 (0=all areas, 1-63=area code) */
void rds_enc_paging_set_pac(rds_encoder_t *rds, uint8_t pac)
{
	rds->paging.pac = pac & 0x3F;
}

/* Public API: set default E.212 MCC for international paging */
void rds_enc_paging_set_cc(rds_encoder_t *rds, uint16_t cc)
{
	rds->paging.intl_country_code = cc;
}

/* Public API: encoder getters */
int rds_enc_paging_get_enabled(const rds_encoder_t *rds)
{
	return rds->paging.enabled;
}

uint8_t rds_enc_paging_get_rpc(const rds_encoder_t *rds)
{
	return rds->paging.rpc;
}

int rds_enc_paging_get_13a_notify(const rds_encoder_t *rds)
{
	return rds->paging.enhanced;
}

uint8_t rds_enc_paging_get_opc(const rds_encoder_t *rds)
{
	return rds->paging.intl_opc;
}

uint8_t rds_enc_paging_get_pac(const rds_encoder_t *rds)
{
	return rds->paging.pac;
}

uint16_t rds_enc_paging_get_cc(const rds_encoder_t *rds)
{
	return rds->paging.intl_country_code;
}

/* Public API: decoder paging getters */
uint8_t rds_dec_paging_get_rpc(const rds_decoder_t *rds, int *valid)
{
	if (valid) *valid = rds->paging_dec.rpc_valid;
	return rds->paging_dec.rpc;
}

uint8_t rds_dec_paging_get_opc(const rds_decoder_t *rds, int *valid)
{
	if (valid) *valid = rds->paging_dec.opc_valid;
	return rds->paging_dec.opc;
}

uint8_t rds_dec_paging_get_pac(const rds_decoder_t *rds, int *valid)
{
	if (valid) *valid = rds->paging_dec.pac_valid;
	return rds->paging_dec.pac;
}

int rds_dec_paging_get_last_msg(const rds_decoder_t *rds,
				uint32_t *address, char *msg, int max_len,
				int *msg_len, int *type)
{
	const rds_paging_dec_t *pd = &rds->paging_dec;
	if (!pd->msg_valid)
		return 0;
	if (address) *address = pd->last_address;
	if (type) *type = (int)pd->last_type;
	if (msg_len) *msg_len = pd->last_msg_len;
	if (msg && max_len > 0) {
		int copy = pd->last_msg_len;
		if (copy >= max_len) copy = max_len - 1;
		memcpy(msg, pd->last_msg, copy);
		msg[copy] = '\0';
	}
	return 1;
}

/* ============================================================
 * GROUP BUILDERS
 * ============================================================
 *
 * Group 0A: Basic Tuning and Switching (PS + AF)
 * ============================================================ */

static void rds_build_group_0a(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2, b3;
	int seg = rds->ps_segment;
	
	/* The segment address C1C0 selects the DI bit sent (EN 50067:1998 3.2.1.5):
	 *   seg 0 = dynamic PTY (bit d3, IEC 62106-2 7.4), seg 1 = compressed,
	 *   seg 2 = artificial head, seg 3 = stereo. */
	uint8_t di_flags[4] = {
		rds->di_dynamic_pty,     /* seg 0 */
		rds->di_compressed,      /* seg 1 */
		rds->di_artificial_head, /* seg 2 */
		rds->di_stereo           /* seg 3 */
	};
	uint8_t di = di_flags[seg & 3] ? 1 : 0;
	
	/* Block A: PI code */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	
	/* Block B: Group type 0A + PTY + TP + TA + M/S + DI + segment */
	b2 = (RDS_GROUP_0A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     (rds->ta << RDS_0A_TA_BIT) |
	     (rds->ms << RDS_0A_MS_BIT) |
	     (di << RDS_0A_DI_BIT) |
	     seg;
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
	
	/* Block C: Alternative Frequencies (Method A or Method B)
	 * Method A: Transmit pairs from pre-computed af_codes[] buffer.
	 * Method B: Generate pairs dynamically from af_method_b lists. */
	if (rds->use_method_b && rds->af_method_b.list_count > 0) {
		/* Method B: paired frequencies from lists */
		rds_af_method_b_list_t *list = &rds->af_method_b.lists[rds->af_method_b_list_idx];
		int pair_idx = rds->af_method_b_pair_idx;
		
		uint8_t tuning_code = (uint8_t)(list->tuning_freq - 875);
		
		if (pair_idx == 0) {
			/* Header: [count_code, tuning_freq]
			 * Count = 1 (tuning) + 2 x af_count (each pair has 2 frequencies)
			 * Example: 5 AFs = 1 + 10 = 11 (always odd for Method B) */
			uint8_t count = 1 + 2 * list->af_count;
			b3 = ((RDS_AF_NO_AF + count) << 8) | tuning_code;
			
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 0A: Method B header: count=%d tuning=%.1f\n",
				     count, list->tuning_freq / 10.0);
		} else {
			/* AF pair: order by same/regional flag */
			int af_idx = pair_idx - 1;
			if (af_idx < list->af_count) {
				uint8_t af_code = (uint8_t)(list->af_freq[af_idx] - 875);
				
				if (list->af_is_regional[af_idx]) {
					/* Regional: F1 > F2 (descending) */
					if (tuning_code > af_code) {
						b3 = (tuning_code << 8) | af_code;
					} else {
						b3 = (af_code << 8) | tuning_code;
					}
				} else {
					/* Same programme: F1 < F2 (ascending) */
					if (tuning_code < af_code) {
						b3 = (tuning_code << 8) | af_code;
					} else {
						b3 = (af_code << 8) | tuning_code;
					}
				}
				
				if (rds->debug)
					LOGP(DRADIO, LOGL_DEBUG, "RDS 0A: Method B pair[%d]: [%02X, %02X] %s\n",
					     af_idx, (b3 >> 8) & 0xFF, b3 & 0xFF,
					     list->af_is_regional[af_idx] ? "regional" : "same");
			} else {
				b3 = RDS_AF_NO_AF_PAIR;
			}
		}
		
		/* Advance: header, then pairs, then next list */
		rds->af_method_b_pair_idx++;
		if (rds->af_method_b_pair_idx > list->af_count) {
			rds->af_method_b_pair_idx = 0;
			rds->af_method_b_list_idx = (rds->af_method_b_list_idx + 1) % rds->af_method_b.list_count;
		}
	} else if (rds->af_code_count >= 2) {
		/* Method A: from pre-computed af_codes[] buffer */
		/* Each segment = 2 codes (one pair) */
		int pair_idx = rds->af_method_a_segment * 2;
		
		if (pair_idx < rds->af_code_count) {
			uint8_t af1 = rds->af_codes[pair_idx];
			uint8_t af2 = (pair_idx + 1 < rds->af_code_count) 
			              ? rds->af_codes[pair_idx + 1] 
			              : RDS_AF_FILLER;
			b3 = (af1 << 8) | af2;
			
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 0A: AF pair %d: [%02X, %02X]\n",
				     rds->af_method_a_segment, af1, af2);
		} else {
			/* All pairs sent - use NO_AF_PAIR for remaining groups */
			b3 = RDS_AF_NO_AF_PAIR;
		}
		
		/* Advance to next pair, wrap to start after all pairs sent */
		rds->af_method_a_segment++;
		int num_pairs = (rds->af_code_count + 1) / 2;
		if (rds->af_method_a_segment >= num_pairs)
			rds->af_method_a_segment = 0;
	} else {
		/* No AF data */
		b3 = RDS_AF_NO_AF_PAIR;
	}

	blocks[2] = rds_build_block(b3, RDS_OFFSET_C);
	
	/* Block D: PS name (2 characters per group) */
	uint16_t ps_chars = ((uint8_t)rds->ps[seg*2] << 8) | (uint8_t)rds->ps[seg*2+1];
	blocks[3] = rds_build_block(ps_chars, RDS_OFFSET_D);
	
	/* Pack into bytes using shared function */
	rds_group_pack(blocks, group, 0);
	
	rds->ps_segment = (seg + 1) & RDS_PS_SEG_MASK;

	/* a complete PS cycle sent (segment wrapped from 3 to 0) */
	if (rds->ps_segment == 0)
		rds_ps_cycle_sent(rds);
}

/* ============================================================
 * Build Group 0B: Basic Tuning (PI repeat, no AF)
 * IEC 62106 S6.1.5.1 - Version B for faster station identification
 *
 * Group 0B is used when:
 *   - No Alternative Frequencies exist (single-transmitter station)
 *   - Better mobile reception needed (PI repeat in Block C)
 *
 * Trade-off vs 0A:
 *   - 0A: Has AF data for seamless frequency switching
 *   - 0B: PI repeat improves station identification in weak signals
 *
 * Block Structure:
 *   Block A [16 bits]: PI code
 *   Block B [16 bits]: Same as 0A (TP, PTY, TA, M/S, DI, segment)
 *   Block C [16 bits]: PI code repeat (offset C')
 *   Block D [16 bits]: PS chars (2 per group)
 * ============================================================ */
static void rds_build_group_0b(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2;
	int seg = rds->ps_segment;
	
	/* DI flag depends on segment address (same mapping as 0A,
	 * EN 50067:1998 3.2.1.5):
	 * seg 0=dynamic PTY, 1=compressed, 2=artificial head, 3=stereo. */
	uint8_t di_flags[4] = {
		rds->di_dynamic_pty,     /* seg 0 */
		rds->di_compressed,      /* seg 1 */
		rds->di_artificial_head, /* seg 2 */
		rds->di_stereo           /* seg 3 */
	};
	uint8_t di = di_flags[seg & 3] ? 1 : 0;
	
	/* Block A: PI code */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	
	/* Block B: Group type 0B + PTY + TP + TA + M/S + DI + segment */
	b2 = (RDS_GROUP_0B << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     (rds->ta << RDS_0A_TA_BIT) |
	     (rds->ms << RDS_0A_MS_BIT) |
	     (di << RDS_0A_DI_BIT) |
	     seg;
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
	
	/* Block C: PI code repeat (Type B groups use C' offset) */
	blocks[2] = rds_build_block(rds->pi, RDS_OFFSET_Cp);
	
	/* Block D: PS name (2 characters per group) */
	uint16_t ps_chars = ((uint8_t)rds->ps[seg*2] << 8) | (uint8_t)rds->ps[seg*2+1];
	blocks[3] = rds_build_block(ps_chars, RDS_OFFSET_D);
	
	/* Pack into bytes using shared function */
	rds_group_pack(blocks, group, 0);

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX 0B: seg=%d PS='%s%s'\n",
		     seg, rds_char_to_display((uint8_t)rds->ps[seg*2]),
		     rds_char_to_display((uint8_t)rds->ps[seg*2+1]));
	
	rds->ps_segment = (seg + 1) & RDS_PS_SEG_MASK;

	/* a complete PS cycle sent (segment wrapped from 3 to 0) */
	if (rds->ps_segment == 0)
		rds_ps_cycle_sent(rds);
}


/* Build Group 2A: RadioText */
static void rds_build_group_2a(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2;
	int seg = rds->rt_segment;
	int pos = seg * 4;
	
	/* IEC 62106: Switching from 2B to 2A without toggling A/B flag causes
	 * problematic receiver behavior. Auto-toggle when version changes. */
	if (rds->rt_last_version == 1) {
		rds->rt_ab = !rds->rt_ab;
		rds->rt_segment = 0;  /* Restart from segment 0 */
		seg = 0;
		pos = 0;
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS TX: Switched 2B->2A, toggled A/B to %c\n",
			     rds->rt_ab ? 'B' : 'A');
	}
	rds->rt_last_version = 0;
	
	/* Block A: PI code */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	
	/* Block B: Group type + PTY + TP + A/B flag + segment */
	b2 = (RDS_GROUP_2A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     (rds->rt_ab << RDS_2A_AB_BIT) |
	     seg;
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
	
	/* Block C: RT chars 0-1 */
	uint16_t rt_chars1 = ((uint8_t)rds->rt[pos] << 8) | (uint8_t)rds->rt[pos+1];
	blocks[2] = rds_build_block(rt_chars1, RDS_OFFSET_C);
	
	/* Block D: RT chars 2-3 */
	uint16_t rt_chars2 = ((uint8_t)rds->rt[pos+2] << 8) | (uint8_t)rds->rt[pos+3];
	blocks[3] = rds_build_block(rt_chars2, RDS_OFFSET_D);
	
	/* Debug: Log transmitted segment using proper RDS char display */
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX 2A: seg=%d pos=%d-%d AB=%c chars='%s%s%s%s'\n",
		     seg, pos, pos+3, rds->rt_ab ? 'B' : 'A',
		     rds_char_to_display((uint8_t)rds->rt[pos]),
		     rds_char_to_display((uint8_t)rds->rt[pos+1]),
		     rds_char_to_display((uint8_t)rds->rt[pos+2]),
		     rds_char_to_display((uint8_t)rds->rt[pos+3]));
	
	/* Pack into bytes using shared function */
	rds_group_pack(blocks, group, 0);
	
	/* Advance segment.
	 * EN 50067: "each message should be ended by the code 0D (Hex) -
	 * carriage return - if the current message requires less than 16
	 * segment addresses."
	 * Once we transmit a segment containing the first 0x0D terminator,
	 * wrap back to segment 0 -- no need to keep transmitting padding.
	 * This reduces unnecessary air time and matches standard behavior. */
	int next_seg = seg + 1;
	int has_cr = (rds->rt[pos] == '\r' || rds->rt[pos+1] == '\r' ||
		      rds->rt[pos+2] == '\r' || rds->rt[pos+3] == '\r');
	if (has_cr || next_seg >= 16) {
		rds->rt_segment = 0;
		rds->rt_complete_count++;
	} else {
		rds->rt_segment = next_seg;
	}
}

/* Build Group 2B: RadioText (32 chars, PI repeat in Block C)
 * IEC 62106 S6.1.5.3 - Version B for improved mobile reception
 * Block C contains PI repeat; Block D contains 2 RT chars per segment
 * 
 * EN 50067: Group 2B uses 2 chars per segment, max 32 chars total.
 * Segment 0-15 = chars 0-31 (positions 0-31 in rt[] buffer).
 * Characters beyond position 31 are NOT transmitted in 2B. */
static void rds_build_group_2b(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2;
	int seg = rds->rt_segment;
	int pos = seg * 2;  /* 2 chars per segment for 2B */
	
	/* IEC 62106: Switching from 2A to 2B without toggling A/B flag causes
	 * problematic receiver behavior. Auto-toggle when version changes. */
	if (rds->rt_last_version == 0) {
		rds->rt_ab = !rds->rt_ab;
		rds->rt_segment = 0;  /* Restart from segment 0 */
		seg = 0;
		pos = 0;
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS TX: Switched 2A->2B, toggled A/B to %c\n",
			     rds->rt_ab ? 'B' : 'A');
	}
	rds->rt_last_version = 1;
	
	/* Safety: 2B only accesses positions 0-31 */
	if (pos > 30) {
		pos = 0;
		seg = 0;
		rds->rt_segment = 0;
	}
	
	/* Block A: PI code */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	
	/* Block B: Group type 2B + PTY + TP + A/B flag + segment */
	b2 = (RDS_GROUP_2B << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     (rds->rt_ab << RDS_2A_AB_BIT) |
	     seg;
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
	
	/* Block C: PI repeat (offset C' for B-version groups) */
	blocks[2] = rds_build_block(rds->pi, RDS_OFFSET_Cp);
	
	/* Block D: RT chars (2 per segment, positions 0-31 only for 2B) */
	uint16_t rt_chars = ((uint8_t)rds->rt[pos] << 8) | (uint8_t)rds->rt[pos+1];
	blocks[3] = rds_build_block(rt_chars, RDS_OFFSET_D);
	
	/* Debug: Log transmitted segment using proper RDS char display */
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX 2B: seg=%d pos=%d-%d AB=%c chars='%s%s'\n",
		     seg, pos, pos+1, rds->rt_ab ? 'B' : 'A',
		     rds_char_to_display((uint8_t)rds->rt[pos]),
		     rds_char_to_display((uint8_t)rds->rt[pos+1]));
	
	/* Pack into bytes using shared function */
	rds_group_pack(blocks, group, 0);
	
	/* Advance segment. Reset to 0 once we hit the first 0x0D terminator
	 * in the current segment -- no need to transmit padding beyond that.
	 * EN 50067: message ended by 0x0D if fewer than 16 segments needed. */
	int next_seg = seg + 1;
	int has_cr = (rds->rt[pos] == '\r' || rds->rt[pos+1] == '\r');
	if (has_cr || next_seg >= 16) {
		rds->rt_segment = 0;
		rds->rt_complete_count++;
	} else {
		rds->rt_segment = next_seg;
	}
}

/* Build Group 1A: Extended Country Code, Language, and Programme Item Number (PIN)
 *
 * NOTE ON PIN (Programme Item Number) - IEC 62106 S6.1.5.2:
 *   Group 1A PIN identifies a specific programme occurrence in time for THIS SERVICE.
 *   It is the authoritative source for timer-controlled actions like:
 *     - Wake-up timers
 *     - Automatic recording
 *     - Programme reminders
 *
 *   This is DISTINCT from Group 14A PIN (variant 14), which transmits PIN for a
 *   LINKED service via EON (Enhanced Other Networks). The two PINs:
 *     - May have different values (usually do)
 *     - Apply to different PI codes (Group 1A = this PI, Group 14A = linked PI)
 *     - Are complementary, not redundant
 *
 *   Most receivers only implement Group 1A PIN and ignore Group 14A PIN entirely.
 */
/* Battery saving interval sync bits B1/B0 of a paging 1A group
 * (EN 50067 M.2.1.3). Each minute has ten 6 s intervals I0..I9; k is the
 * number of this 1A in its interval:
 *   k:  1  2  3  4  5  6+ (excessive 1A groups)
 *   B1: 1  1  0  0  0  0
 *   B0: 0  J3 J2 J1 J0 1     (J3..J0 = BCD interval number)
 * In I0 the 1A with k=1 is replaced by the 4A group. k and the interval
 * are set by the scan group scheduler. Returns B1B0 and k. */
static uint8_t rds_paging_1a_sync(const rds_encoder_t *rds, int *k_out)
{
	unsigned interval = rds->paging.clk_interval;
	int k = rds->paging.clk_1a_n;
	uint8_t b1, b0;

	switch (k) {
	case 1:  b1 = 1; b0 = 0; break;
	case 2:  b1 = 1; b0 = (interval >> 3) & 1; break;
	case 3:  b1 = 0; b0 = (interval >> 2) & 1; break;
	case 4:  b1 = 0; b0 = (interval >> 1) & 1; break;
	case 5:  b1 = 0; b0 = interval & 1; break;
	default: b1 = 0; b0 = 1; break;
	}
	*k_out = k;
	return (uint8_t)((b1 << 1) | b0);
}

static void rds_build_group_1a(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2, b3, b4;
	uint8_t rpc = rds->paging.rpc & 0x1F;
	int sync_k = 0;
	
	/* Build dynamic SLC variant sequence from shared API */
	int slc_variants[RDS_1A_VARIANT_MAX];
	int slc_variant_count = rds_enc_get_slc_variants(rds, slc_variants, RDS_1A_VARIANT_MAX);
	
	int variant = slc_variants[rds->slc_variant % slc_variant_count];
	int pin_valid = (rds->pin_day != 0);	/* day 0: no valid PIN (M.3.2.4.3) */
	int other_variants = 0;			/* 1A variants other than 0 and 2 in use */
	int i;

	for (i = 0; i < slc_variant_count; i++)
		if (slc_variants[i] != RDS_1A_VARIANT_ECC && slc_variants[i] != RDS_1A_VARIANT_PAGER)
			other_variants = 1;

	/* Paging: interval sync bits from the paging group clock replace the
	 * static sync field (M.2.1.3), and the variant follows EN 50067
	 * M.3.2.5.2:
	 *  - no other 1A variants (M.3.2.5.2.1 / .2): every 1A is variant 2
	 *    (M.3.2.5.1 recommends variant 2 when no other 1A application);
	 *  - other variants in use (M.3.2.5.2.3 / .4): the 1st marker of an
	 *    interval is variant 0 sub type 0, and in interval 0 (1st marker is
	 *    4A) the 2nd marker as well (general remark 2); the other 1A rotate
	 *    through the configured variants. */
	if (rds->paging.enabled) {
		rpc = (rpc & 0x1C) | rds_paging_1a_sync(rds, &sync_k);
		if (!other_variants)
			variant = RDS_1A_VARIANT_PAGER;
		else if (sync_k == 1 || (sync_k == 2 && rds->paging.clk_interval == 0))
			variant = RDS_1A_VARIANT_ECC;
	}
	
	/* Block A: PI */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	
	/* Block B: Group 1A + TP + PTY
	 * Bits 4-0: Radio Paging Codes (RPC) - EN 50067 Annex M
	 * When paging enabled: bits 4-2 = group designation, bits 1-0 = battery saving sync
	 * When paging not enabled: bits 4-0 = 0 (modern standard behavior) */
	b2 = (RDS_GROUP_1A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT);
	if (rds->paging.enabled)
		b2 |= rpc;
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
	
	/* Block C: LA + Variant + Payload (IEC 62106 Table 9)
	 * Bits 15:    LA (Linkage Actuator)
	 * Bits 14-12: Variant code (0-7)
	 * Bits 11-0:  Variant-specific payload */
	switch (variant) {
	case RDS_1A_VARIANT_ECC:
		/* Variant 0: Extended Country Code (IEC 62106 Table 9)
		 * Bits 11-8: OPC (EN 50067 M.3.2.4.1, 0=no enhanced paging)
		 * Bits 7-0:  ECC value */
		b3 = ((rds->linkage_actuator ? 1 : 0) << RDS_1A_LA_BIT) |
		     (RDS_1A_VARIANT_ECC << RDS_1A_VARIANT_SHIFT) |
		     ((rds->paging.enabled ? rds->paging.intl_opc & 0xF : 0) << 8) |
		     (rds->ecc & 0xFF);
		break;
		
	case RDS_1A_VARIANT_TMC_ID:
		/* Variant 1: TMC identification
		 * Bits 11-0: TMC ID for traffic message channel */
		b3 = ((rds->linkage_actuator ? 1 : 0) << RDS_1A_LA_BIT) |
		     (RDS_1A_VARIANT_TMC_ID << RDS_1A_VARIANT_SHIFT) |
		     (rds->tmc_id & RDS_1A_PAYLOAD_MASK);
		break;
		
	case RDS_1A_VARIANT_PAGER:
		/* Variant 2: Paging identification (EN 50067 M.3.2.4.2)
		 * Bits 11-8: OPC (0=no enhanced paging, 1-15=operator)
		 * Bits 7-6:  reserved (zero)
		 * Bits 5-0:  PAC (Paging Area Code, 0=all areas) */
		b3 = ((rds->linkage_actuator ? 1 : 0) << RDS_1A_LA_BIT) |
		     (RDS_1A_VARIANT_PAGER << RDS_1A_VARIANT_SHIFT) |
		     ((rds->paging.intl_opc & 0xF) << 8) |
		     (rds->paging.pac & 0x3F);
		break;
		
	case RDS_1A_VARIANT_LANGUAGE:
		/* Variant 3: Language Identification Code (LIC)
		 * Bits 7-0: Language code (0-127, IEC 62106 Annex J) */
		b3 = ((rds->linkage_actuator ? 1 : 0) << RDS_1A_LA_BIT) |
		     (RDS_1A_VARIANT_LANGUAGE << RDS_1A_VARIANT_SHIFT) |
		     (rds->language & 0xFF);
		break;
		
	case RDS_1A_VARIANT_BCAST:
		/* Variant 6: Broadcaster use
		 * Bits 11-0: Broadcaster-defined data */
		b3 = ((rds->linkage_actuator ? 1 : 0) << RDS_1A_LA_BIT) |
		     (RDS_1A_VARIANT_BCAST << RDS_1A_VARIANT_SHIFT) |
		     (rds->slc_broadcaster & RDS_1A_PAYLOAD_MASK);
		break;
		
	case RDS_1A_VARIANT_EWS:
		/* Variant 7: Emergency Warning System channel ID
		 * Bits 11-0: EWS channel number */
		b3 = ((rds->linkage_actuator ? 1 : 0) << RDS_1A_LA_BIT) |
		     (RDS_1A_VARIANT_EWS << RDS_1A_VARIANT_SHIFT) |
		     (rds->ews_channel & RDS_1A_PAYLOAD_MASK);
		break;
		
	default:
		/* Fallback to ECC if unknown variant somehow selected */
		b3 = ((rds->linkage_actuator ? 1 : 0) << RDS_1A_LA_BIT) |
		     (RDS_1A_VARIANT_ECC << RDS_1A_VARIANT_SHIFT) |
		     (rds->ecc & 0xFF);
		break;
	}
	blocks[2] = rds_build_block(b3, RDS_OFFSET_C);
	
	/* Block D: PIN (Programme Item Number) - for THIS service (current PI)
	 * IEC 62106:2015 S6.1.5.2
	 * Format: Day (5 bits) | Hour (5 bits) | Minute (6 bits)
	 * Day = day of month 1-31 (0 = PIN not used), receiver uses CT for month */
	b4 = ((rds->pin_day & (RDS_PIN_DAY_MASK >> RDS_PIN_DAY_SHIFT)) << RDS_PIN_DAY_SHIFT) |
	     ((rds->pin_hour & (RDS_PIN_HOUR_MASK >> RDS_PIN_HOUR_SHIFT)) << RDS_PIN_HOUR_SHIFT) |
	     (rds->pin_minute & RDS_PIN_MINUTE_MASK);

	/* Paging: block D carries the paging System Information instead of
	 * PIN (EN 50067 M.3.2.4.3, Fig. M.10a/b). Day bits 15-11 = 0, bit 10 =
	 * sub type:
	 *   sub type 0: bits 9-4 PAC, bits 3-0 OPC
	 *   sub type 1: bits 9-8 usage (00 = ECC, Table M.7), bits 7-0 ECC
	 * Selection (M.3.2.5.2):
	 *   variant 2: sub type 1 with ECC (.1, .3 note 3); with a valid PIN
	 *     the 1st marker sends sub type 1, the others the PIN (.2);
	 *   variant 0: sub type 0 (1st/2nd marker, .3 / .4); with a valid PIN
	 *     and no marker the PIN (.4);
	 *   other variants: sub type 0 (.3 note 1, .4). */
	if (rds->paging.enabled) {
		uint16_t sty0 = (uint16_t)(((rds->paging.pac & 0x3F) << 4) | (rds->paging.intl_opc & 0x0F));
		uint16_t sty1 = (uint16_t)((1 << 10) | (0 << 8) | (rds->ecc & 0xFF));
		int marker = (sync_k == 1 || (sync_k == 2 && rds->paging.clk_interval == 0));

		switch (variant) {
		case RDS_1A_VARIANT_PAGER:
			if (!pin_valid || marker)
				b4 = sty1;
			break;
		case RDS_1A_VARIANT_ECC:
			if (!pin_valid || marker)
				b4 = sty0;
			break;
		default:
			b4 = sty0;
			break;
		}
	}
	blocks[3] = rds_build_block(b4, RDS_OFFSET_D);
	
	/* Pack into bytes using shared function */
	rds_group_pack(blocks, group, 0);

	if (rds->debug) {
		const char *vname;
		switch (variant) {
		case RDS_1A_VARIANT_ECC:      vname = "ECC"; break;
		case RDS_1A_VARIANT_TMC_ID:   vname = "TMC"; break;
		case RDS_1A_VARIANT_PAGER:    vname = "Pager"; break;
		case RDS_1A_VARIANT_LANGUAGE: vname = "Lang"; break;
		case RDS_1A_VARIANT_BCAST:    vname = "Bcast"; break;
		case RDS_1A_VARIANT_EWS:      vname = "EWS"; break;
		default:                      vname = "?"; break;
		}
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX 1A: var=%d(%s) RPC=%d C=%04X D=%04X\n",
		     variant, vname,
		     rds->paging.enabled ? (rds->paging.rpc & 0x1F) : 0,
		     b3, b4);
	}
	
	/* Advance to next variant for next call */
	rds->slc_variant = (rds->slc_variant + 1) % slc_variant_count;
}


/* Build Group 1B: PIN only (PI repeat in Block C, no SLC data)
 * IEC 62106 S6.1.5.2 - Version B for faster PIN transmission
 *
 * Use when:
 *   - Only PIN needed (no ECC/Language codes required)
 *   - Better mobile reception needed (PI repeat in Block C)
 *
 * Trade-off vs 1A:
 *   - 1A: ECC + Language + PIN (full slow labelling data)
 *   - 1B: PIN only, but with PI repeat for mobile reception
 *
 * Block structure:
 *   Block A: PI code
 *   Block B: Group 1B + TP + PTY + Spare bits (0)
 *   Block C: PI repeat (offset C')
 *   Block D: PIN (Day/Hour/Minute)
 */
static void rds_build_group_1b(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2, b4;
	
	/* Block A: PI code */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	
	/* Block B: Group 1B + TP + PTY
	 * Bits 4-0: Spare (always 0 for 1B, Radio Paging only applies to 1A) */
	b2 = (RDS_GROUP_1B << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT);
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
	
	/* Block C: PI repeat (offset C' for B-version groups) */
	blocks[2] = rds_build_block(rds->pi, RDS_OFFSET_Cp);
	
	/* Block D: PIN (Programme Item Number) - for THIS service
	 * Same format as Group 1A Block D */
	b4 = ((rds->pin_day & (RDS_PIN_DAY_MASK >> RDS_PIN_DAY_SHIFT)) << RDS_PIN_DAY_SHIFT) |
	     ((rds->pin_hour & (RDS_PIN_HOUR_MASK >> RDS_PIN_HOUR_SHIFT)) << RDS_PIN_HOUR_SHIFT) |
	     (rds->pin_minute & RDS_PIN_MINUTE_MASK);
	blocks[3] = rds_build_block(b4, RDS_OFFSET_D);
	
	/* Pack into bytes using shared function */
	rds_group_pack(blocks, group, 0);
}

/* ============================================================
 * RT+ (RadioText Plus) Encoder
 * IEC 62106-6: Content-type tagging for RadioText
 * ============================================================ */

/* Build RT+ ODA group (typically Group 11A)
 * Encodes RT+ tags into ODA carrier group
 */
static void rds_build_rtplus_group(rds_encoder_t *rds, rds_rtplus_encoder_t *rtplus,
                                   uint16_t *b2, uint16_t *b3, uint16_t *b4)
{
	uint16_t b2_base = (rds->tp << RDS_B2_TP_BIT) | (rds->pty << RDS_B2_PTY_SHIFT);
	
	/* Block B: toggle, item_running, tag1 content_type[5:3] */
	*b2 = b2_base;
	*b2 |= (rtplus->toggle << RDS_RTPLUS_TOGGLE_BIT);
	*b2 |= (rtplus->item_running << RDS_RTPLUS_ITEM_RUNNING_BIT);
	if (rtplus->tag_count > 0) {
		*b2 |= ((rtplus->tags[0].content_type >> RDS_RTPLUS_TAG1_CT_HIGH_SHIFT) & RDS_RTPLUS_TAG1_CT_HIGH_MASK);
	}
	
	/* Block C: tag1 content_type[2:0], start, length-1, tag2 content_type[5] */
	*b3 = 0;
	if (rtplus->tag_count > 0) {
		rds_rtplus_tag_t *tag1 = &rtplus->tags[0];
		*b3 |= ((tag1->content_type & 0x07) << RDS_RTPLUS_TAG1_CT_LOW_SHIFT);  /* bits 15-13 */
		*b3 |= ((tag1->start & 0x3F) << RDS_RTPLUS_TAG1_START_SHIFT);          /* bits 12-7 */
		*b3 |= (((tag1->length - 1) & 0x3F) << RDS_RTPLUS_TAG1_LEN_SHIFT);   /* bits 6-1 (length-1) */
		
		if (rtplus->tag_count > 1) {
			/* Tag2 content_type[5] goes in B3 bit 0 (1 bit) */
			*b3 |= ((rtplus->tags[1].content_type >> RDS_RTPLUS_TAG2_CT_HIGH_SHIFT) & RDS_RTPLUS_TAG2_CT_HIGH_MASK);
		}
	}
	
	/* Block D: tag2 content_type[4:0], start, length-1, spare */
	*b4 = 0;
	if (rtplus->tag_count > 1) {
		rds_rtplus_tag_t *tag2 = &rtplus->tags[1];
		/* Tag2 content_type: extract bits 4:0 from the 6-bit value */
		*b4 |= ((tag2->content_type & 0x1F) << RDS_RTPLUS_TAG2_CT_LOW_SHIFT);  /* bits 15-11 */
		*b4 |= ((tag2->start & 0x3F) << RDS_RTPLUS_TAG2_START_SHIFT);         /* bits 10-5 */
		*b4 |= (((tag2->length - 1) & 0x1F) << RDS_RTPLUS_TAG2_LEN_SHIFT);  /* bits 4-0 (length-1, max 31) */
	}
	
	if (rds->debug) {
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX RT+: toggle=%d running=%d tags=%d B2=0x%04X B3=0x%04X B4=0x%04X\n",
		     rtplus->toggle, rtplus->item_running, rtplus->tag_count, *b2, *b3, *b4);
		if (rtplus->tag_count > 0) {
			LOGP(DRADIO, LOGL_DEBUG, "  Tag1: type=%d start=%d len=%d\n",
			     rtplus->tags[0].content_type, rtplus->tags[0].start, rtplus->tags[0].length);
		}
		if (rtplus->tag_count > 1) {
			LOGP(DRADIO, LOGL_DEBUG, "  Tag2: type=%d start=%d len=%d\n",
			     rtplus->tags[1].content_type, rtplus->tags[1].start, rtplus->tags[1].length);
		}
	}
}

/* ============================================================
 * eRT (Enhanced RadioText) Encoder
 * RDS2 / IEC 62106-2: 128-byte RadioText with UTF-8/UCS-2
 * ============================================================ */

/* Build eRT ODA group (configurable ODA group)
 * Similar to Group 2A but for 128-byte eRT text
 */
static void rds_build_ert_group(rds_encoder_t *rds, uint16_t *b2, uint16_t *b3, uint16_t *b4)
{
	rds_ert_encoder_t *ert = &rds->ert;
	int seg = ert->segment;
	int pos = seg * RDS_ERT_BYTES_PER_SEGMENT;
	
	/* Calculate how many segments are needed for the text (including terminator) */
	int segments_needed = (ert->length + RDS_ERT_BYTES_PER_SEGMENT - 1) / RDS_ERT_BYTES_PER_SEGMENT;
	if (segments_needed < 1) segments_needed = 1;
	if (segments_needed > RDS_ERT_SEGMENTS) segments_needed = RDS_ERT_SEGMENTS;
	
	/* Wrap segment if past the needed segments */
	if (seg >= segments_needed) {
		seg = 0;
		pos = 0;
		ert->segment = 0;
	}
	
	/* Block B: segment address (0-31) */
	*b2 = (rds->tp << RDS_B2_TP_BIT) | (rds->pty << RDS_B2_PTY_SHIFT);
	*b2 |= (seg & RDS_ERT_SEGMENT_MASK);
	
	/* Block C: eRT bytes [pos] and [pos+1]
	 * The bytes left in the last segment are carriage returns (IEC 62106-6 C.2.3).
	 * Note: ert->length includes the CR terminator, so we only transmit up to that point. */
	uint8_t byte0 = (pos < ert->length) ? ert->ert[pos] : RDS_ERT_PADDING_BYTE;
	uint8_t byte1 = (pos + 1 < ert->length) ? ert->ert[pos + 1] : RDS_ERT_PADDING_BYTE;
	*b3 = ((uint16_t)byte0 << 8) | (uint16_t)byte1;
	
	/* Block D: eRT bytes [pos+2] and [pos+3]
	 * Note: ert->length includes the CR terminator, so we only transmit up to that point. */
	uint8_t byte2 = (pos + 2 < ert->length) ? ert->ert[pos + 2] : RDS_ERT_PADDING_BYTE;
	uint8_t byte3 = (pos + 3 < ert->length) ? ert->ert[pos + 3] : RDS_ERT_PADDING_BYTE;
	*b4 = ((uint16_t)byte2 << 8) | (uint16_t)byte3;
	
	if (rds->debug) {
		char char_display[5] = {0};
		for (int i = 0; i < 4 && pos + i < RDS_ERT_LENGTH; i++) {
			const char *disp = rds_char_to_display(ert->ert[pos + i]);
			if (disp && strlen(disp) == 1) {
				char_display[i] = disp[0];
			} else {
				char_display[i] = '.';
			}
		}
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX eRT: seg=%d/%d pos=%d-%d encoding=%s "
		     "chars='%s'\n",
		     seg, segments_needed, pos, pos + 3,
		     ert->encoding == RDS_ERT_ENCODING_UTF8 ? "UTF-8" : "UCS-2",
		     char_display);
	}
	
	/* DEBUG: Log segment transmission details for UTF-8 if debug enabled */
	if (rds->debug && ert->encoding == RDS_ERT_ENCODING_UTF8) {
		LOGP(DRADIO, LOGL_DEBUG, "RDS eRT TX DEBUG: seg=%d/%d pos=%d length=%u bytes: "
		     "[%02X %02X %02X %02X] -> B3=0x%04X B4=0x%04X\n",
		     seg, segments_needed, pos, ert->length,
		     (unsigned int)byte0, (unsigned int)byte1, (unsigned int)byte2, (unsigned int)byte3, 
		     *b3, *b4);
		
		/* Show what's actually in the buffer at this position */
		LOGP(DRADIO, LOGL_DEBUG, "RDS eRT TX DEBUG: Buffer at pos %d-%d: [%02X %02X %02X %02X] "
		     "(length=%u, padding=%s)\n",
		     pos, pos + 3,
		     (unsigned int)(pos < ert->length ? ert->ert[pos] : 0xFF),
		     (unsigned int)(pos + 1 < ert->length ? ert->ert[pos + 1] : 0xFF),
		     (unsigned int)(pos + 2 < ert->length ? ert->ert[pos + 2] : 0xFF),
		     (unsigned int)(pos + 3 < ert->length ? ert->ert[pos + 3] : 0xFF),
		     ert->length,
		     (pos >= ert->length) ? "YES" : "NO");
		
		/* Check if we're transmitting beyond the CR terminator */
		if (pos < ert->length && ert->ert[pos] == 0x0D) {
			LOGP(DRADIO, LOGL_DEBUG, "RDS eRT TX DEBUG: Segment %d contains CR terminator at pos %d\n",
			     seg, pos);
		}
		if (pos + 1 < ert->length && ert->ert[pos + 1] == 0x0D) {
			LOGP(DRADIO, LOGL_DEBUG, "RDS eRT TX DEBUG: Segment %d contains CR terminator at pos %d\n",
			     seg, pos + 1);
		}
		if (pos + 2 < ert->length && ert->ert[pos + 2] == 0x0D) {
			LOGP(DRADIO, LOGL_DEBUG, "RDS eRT TX DEBUG: Segment %d contains CR terminator at pos %d\n",
			     seg, pos + 2);
		}
		if (pos + 3 < ert->length && ert->ert[pos + 3] == 0x0D) {
			LOGP(DRADIO, LOGL_DEBUG, "RDS eRT TX DEBUG: Segment %d contains CR terminator at pos %d\n",
			     seg, pos + 3);
		}
	}
		
		/* Check for incomplete UTF-8 sequences in this segment */
		if (ert->encoding == RDS_ERT_ENCODING_UTF8) {
			for (int i = 0; i < 4; i++) {
				int byte_pos = pos + i;
				if (byte_pos >= ert->length) break;
				uint8_t b = ert->ert[byte_pos];
				if ((b & 0x80) == 0) {
					/* ASCII, OK */
				} else if ((b & 0xE0) == 0xC0) {
					/* 2-byte sequence start */
					if (byte_pos + 1 >= ert->length) {
						LOGP(DRADIO, LOGL_ERROR, "RDS eRT TX DEBUG: INCOMPLETE UTF-8 at seg=%d pos=%d: "
						     "2-byte start 0x%02X but no continuation byte!\n",
						     seg, byte_pos, (unsigned int)b);
					} else if ((ert->ert[byte_pos + 1] & 0xC0) != 0x80) {
						LOGP(DRADIO, LOGL_ERROR, "RDS eRT TX DEBUG: INVALID UTF-8 at seg=%d pos=%d: "
						     "2-byte start 0x%02X but invalid continuation 0x%02X!\n",
						     seg, byte_pos, (unsigned int)b, (unsigned int)ert->ert[byte_pos + 1]);
					}
				} else if ((b & 0xF0) == 0xE0) {
					/* 3-byte sequence start */
					if (byte_pos + 2 >= ert->length) {
						LOGP(DRADIO, LOGL_ERROR, "RDS eRT TX DEBUG: INCOMPLETE UTF-8 at seg=%d pos=%d: "
						     "3-byte start 0x%02X but missing continuation bytes!\n",
						     seg, byte_pos, (unsigned int)b);
					}
				} else if ((b & 0xF8) == 0xF0) {
					/* 4-byte sequence start */
					if (byte_pos + 3 >= ert->length) {
						LOGP(DRADIO, LOGL_ERROR, "RDS eRT TX DEBUG: INCOMPLETE UTF-8 at seg=%d pos=%d: "
						     "4-byte start 0x%02X but missing continuation bytes!\n",
						     seg, byte_pos, (unsigned int)b);
					}
				}
			}
		}

	
	/* Advance segment, wrapping at segments_needed (not fixed 32) */
	ert->segment = (seg + 1) % segments_needed;
}

/* The enhanced radio text has characters; without any its message is the end mark alone */
static int rds_has_ert(const rds_encoder_t *rds)
{
	int i;

	for (i = 0; i < rds->oda_count; i++) {
		if (rds->oda[i].aid == RDS_ODA_AID_ERT && rds->oda[i].enabled)
			return rds->ert.length > 1;
	}
	return 0;
}

/* Build Group 3A: ODA Identification (IEC 62106 S6.1.5.5)
 *
 * Group 3A announces which group type carries a specific ODA application.
 * Receivers use this to build a map of active ODAs.
 *
 * Block B bits 4-0: Application Group Type Code
 *   - Indicates which group (0A-15B) carries this ODA's data
 *   - Format: [group_number(4 bits)][version(1 bit)] -> 0=0A, 1=0B, ..., 31=15B
 *
 * Block C: ODA-specific message (application-dependent, 16 bits)
 *   - RT+: CB flag, SCB, template number
 *   - eRT: encoding, direction, character table
 *   - TMC: system info
 *
 * Block D: Application Identification (AID) - 16-bit registered code
 *   - 0x4BD7 = RT+, 0x6552 = eRT, 0xCD46/CD47 = TMC, etc.
 *
 * Cycling: When multiple ODAs are configured, this function cycles through
 * them, transmitting one 3A group per call with the next ODA in sequence.
 */
static void rds_build_group_3a(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2, b3, b4;
	
	/* Get current ODA configuration to transmit */
	if (rds->oda_count == 0) {
		/* No ODAs configured - should not be called, but handle gracefully */
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS TX 3A: No ODA configured, skipping\n");
		return;
	}
	
	/* Cycle through configured ODAs */
	int idx = rds->oda_cycle_idx % rds->oda_count;
	/* RT+ is announced only while RT is sent */
	if (rds->oda[idx].aid == RDS_ODA_AID_RT_PLUS && rds_has_ert(rds))
		idx = (idx + 1) % rds->oda_count;
	rds_oda_config_t *oda = &rds->oda[idx];
	
	/* Block A: PI code */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	
	/* Block B: Group type (3A) + PTY + TP + App Group Type Code (bits 4-0) */
	b2 = (RDS_GROUP_3A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     (oda->carrier_group & RDS_3A_APP_GROUP_MASK);
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
	
	/* Block C: ODA-specific message */
	b3 = oda->message;
	blocks[2] = rds_build_block(b3, RDS_OFFSET_C);
	
	/* Block D: Application ID (AID) */
	b4 = oda->aid;
	blocks[3] = rds_build_block(b4, RDS_OFFSET_D);
	
	/* Debug logging */
	if (rds->debug) {
		const char *oda_name = "Unknown";
		switch (oda->aid) {
		case RDS_ODA_AID_RT_PLUS:     oda_name = "RT+"; break;
		case RDS_ODA_AID_ERT:         oda_name = "eRT"; break;
		case RDS_ODA_AID_ERT_PLUS:    oda_name = "eRT+"; break;
		case RDS_ODA_AID_DAB_XREF:    oda_name = "DAB"; break;
		case RDS_ODA_AID_TMC_ALERT:
		case RDS_ODA_AID_TMC_ALERT2:  oda_name = "TMC"; break;
		case RDS_ODA_AID_STATION_LOGO: oda_name = "Logo"; break;
		}
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX 3A: ODA[%d/%d] AID=0x%04X (%s) "
		     "carrier=%d%c B2=0x%04X msg=0x%04X\n",
		     idx + 1, rds->oda_count, oda->aid, oda_name,
		     oda->carrier_group >> 1,
		     (oda->carrier_group & 1) ? 'B' : 'A',
		     b2, oda->message);
	}
	
	/* Pack into bytes */
	rds_group_pack(blocks, group, 0);
	
	/* Advance to next ODA for cycling */
	rds->oda_cycle_idx = (idx + 1) % rds->oda_count;
}

/* ============================================================
 * Modified Julian Date (MJD) Conversion Utilities
 * IEC 62106 Annex G
 * ============================================================
 * MJD is a continuous day count starting from midnight November 17, 1858.
 * RDS uses MJD because it provides a compact 17-bit representation of dates
 * from 1900 to ~2199, avoiding complex calendar calculations in receivers.
 *
 * The magic constants come from astronomical conventions:
 *   14956 = MJD of March 1, 1900 (epoch reference)
 *   365.25 = average days per year (accounts for leap years)
 *   30.6001 = average days per month (slight offset avoids rounding errors)
 * ============================================================ */

/*
 * Convert Gregorian date to Modified Julian Date
 *
 * Formula:
 *   L = 1 if M <= 2, else 0  (January/February adjustment)
 *   MJD = 14956 + D + floor((Y - L - 1900) * 365.25) + floor((M + 1 + L*12) * 30.6001)
 */
static int mjd_from_date(int year, int month, int day)
{
	int L = (month <= 2) ? 1 : 0;
	return 14956 + day + (int)((year - L - 1900) * 365.25) + (int)((month + 1 + L * 12) * 30.6001);
}

/*
 * Convert Modified Julian Date to Gregorian date
 *
 * This is the inverse of mjd_from_date(). We compute:
 *   y' = provisional year offset from 1900
 *   m' = provisional month (March=3 to February=14)
 *   k  = correction for Jan/Feb (they're months 13-14 of prev year)
 *
 * NOTE: valid only for mjd >= RDS_VALID_MJD (15079 = 1900-02-01). Below that,
 * near the epoch edge, the (MJD - 15078.2) term yields an early provisional
 * year and the result is off by a day or two. All CT groups are gated by
 * RDS_VALID_MJD(mjd) before this is called, so no valid RDS stream is affected.
 *
 * Formulas:
 *   y' = floor((MJD - 15078.2) / 365.25)
 *   m' = floor((MJD - 14956.1 - floor(y' * 365.25)) / 30.6001)
 *   D  = MJD - 14956 - floor(y' * 365.25) - floor(m' * 30.6001)
 *   k  = 1 if m' = 14 or 15, else 0
 *   Y  = 1900 + y' + k
 *   M  = m' - 1 - k * 12
 */
static void mjd_to_date(int mjd, int *year, int *month, int *day)
{
	int yp = (int)((mjd - 15078.2) / 365.25);
	int mp = (int)((mjd - 14956.1 - (int)(yp * 365.25)) / 30.6001);
	int k = (mp == 14 || mp == 15) ? 1 : 0;
	
	*day = mjd - 14956 - (int)(yp * 365.25) - (int)(mp * 30.6001);
	*year = 1900 + yp + k;
	*month = mp - 1 - k * 12;
}

/* Build Group 4A: Clock-Time */
static void rds_build_group_4a(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2, b3, b4;
	time_t now = get_time_t() + rds->ct_correction;
	struct tm *t = gmtime(&now);
	
	/* Calculate MJD using helper function */
	int mjd = mjd_from_date(t->tm_year + 1900, t->tm_mon + 1, t->tm_mday);
	
	int hour = t->tm_hour;
	int min = t->tm_min;
	int offset_half_hours = rds->local_offset;
	
#if defined(__GLIBC__) || defined(__linux__)
	/* Debug Log */
	if (rds->debug) {
		float off_h = offset_half_hours / 2.0;
		int l_h = t->tm_hour + (int)off_h;
		int l_m = t->tm_min + (int)((off_h - (int)off_h) * 60);
		while (l_m >= 60) { l_m -= 60; l_h++; }
		while (l_h >= 24) l_h -= 24;
		while (l_h < 0) l_h += 24;
		LOGP(DRADIO, LOGL_DEBUG, "RDS 4A: CT Encoding - UTC: %04d-%02d-%02d %02d:%02d, Offset: %+.1f hours, Local: %02d:%02d\n",
		     t->tm_year+1900, t->tm_mon+1, t->tm_mday, t->tm_hour, t->tm_min, off_h, l_h, l_m);
	}
#endif
	
	/* Block A: PI */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	
	/* Block B: Group 4A + MJD bits 16-15 */
	b2 = (RDS_GROUP_4A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     ((mjd >> 15) & 0x03);
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
	
	/* Block C: MJD bits 14-0 + Hour bit 4 */
	b3 = ((mjd & 0x7FFF) << 1) | ((hour >> 4) & 1);
	blocks[2] = rds_build_block(b3, RDS_OFFSET_C);
	
	/* Block D: Hour 3-0, Min, Offset (sign+magnitude encoding) */
	int tz_encoded;
	if (offset_half_hours < 0)
		tz_encoded = 0x20 | ((-offset_half_hours) & 0x1F);
	else
		tz_encoded = offset_half_hours & 0x1F;
	b4 = ((hour & 0x0F) << 12) | (min << 6) | tz_encoded;
	blocks[3] = rds_build_block(b4, RDS_OFFSET_D);
	
	/* Pack into bytes using shared function */
	rds_group_pack(blocks, group, 0);

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX 1B: PIN=%04X\n", b4);
}


/* Build Group 10A: PTYN */
static void rds_build_group_10a(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2, b3, b4;
	int seg = rds->ptyn_segment;
	int pos = seg * 4;
	
	/* Block A: PI */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	
	/* Block B: Group 10A + A/B flag + segment */
	b2 = (RDS_GROUP_10A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     (rds->ptyn_ab << RDS_10A_AB_FLAG_BIT) |
	     (seg << RDS_10A_SEGMENT_BIT);
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
	
	/* Block C: PTYN chars 0-1 */
	b3 = ((uint8_t)rds->ptyn[pos] << 8) | (uint8_t)rds->ptyn[pos+1];
	blocks[2] = rds_build_block(b3, RDS_OFFSET_C);
	
	/* Block D: PTYN chars 2-3 */
	b4 = ((uint8_t)rds->ptyn[pos+2] << 8) | (uint8_t)rds->ptyn[pos+3];
	blocks[3] = rds_build_block(b4, RDS_OFFSET_D);
	
	/* Pack into bytes using shared function */
	rds_group_pack(blocks, group, 0);

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX 10A: seg=%d AB=%c PTYN='%s%s%s%s'\n",
		     seg, rds->ptyn_ab ? 'B' : 'A',
		     rds_char_to_display((uint8_t)rds->ptyn[pos]),
		     rds_char_to_display((uint8_t)rds->ptyn[pos+1]),
		     rds_char_to_display((uint8_t)rds->ptyn[pos+2]),
		     rds_char_to_display((uint8_t)rds->ptyn[pos+3]));
	
	rds->ptyn_segment = (seg + 1) % 2;
}


/* Find EON entry by PI (internal helper) */
static rds_eon_entry_t *eon_find_by_pi(rds_encoder_t *rds, uint16_t pi)
{
	for (int i = 0; i < rds->eon_tx_count; i++) {
		if (rds->eon_tx[i].pi == pi)
			return &rds->eon_tx[i];
	}
	return NULL;
}

/* Name of another network from UTF-8 */
static void eon_set_name(rds_eon_entry_t *eon, const char *ps)
{
	memset(eon->ps, ' ', 8);
	eon->ps[8] = '\0';
	if (ps && ps[0]) {
		rds_validate_text(ps, "EON PS");
		rds_encode_text(ps, (uint8_t *)eon->ps, 8, NULL);
	}
}

/* AF list of another network as AF codes (method A, IEC 62106-2 7.5.2.2) */
static int rds_eon_af_codes(const rds_eon_entry_t *eon, int region2, uint8_t *codes, int max_codes)
{
	rds_af_method_a_t af;
	int i, khz;

	memset(&af, 0, sizeof(af));
	af.mf_region2 = region2;
	for (i = 0; i < eon->af_count; i++) {
		if (eon->af_type[i] == RDS_AF_FREQ_VHF)
			af.vhf_freq[af.vhf_count++] = eon->af[i];
		else if (af.lf_mf_count < (int)(sizeof(af.lf_mf_freq) / sizeof(af.lf_mf_freq[0]))) {
			khz = eon->af[i];
			if (eon->af_type[i] == RDS_AF_FREQ_MF && khz % 10 == 0 && (khz - 531) % 9)
				af.mf_region2 = 1;
			af.lf_mf_type[af.lf_mf_count] = eon->af_type[i];
			af.lf_mf_freq[af.lf_mf_count++] = khz;
		}
	}
	af.slot_count = af.vhf_count + af.lf_mf_count;
	return rds_af_method_a_build_codes(&af, codes, max_codes);
}

/* Variant for a mapped pair: the first to fourth FM frequency for the same tuned one are 5 to 8. 0: a fifth */
static int rds_eon_mapped_variant(const rds_eon_entry_t *eon, int index)
{
	const rds_mapped_af_t *pair = &eon->mapped_af[index];
	int i, variant = RDS_14A_VARIANT_MAP_5;

	if (pair->kind == RDS_MAPPED_LF_MF)
		return RDS_14A_VARIANT_MAP_9;
	if (pair->kind == RDS_MAPPED_OTHER_FM)
		return RDS_14A_VARIANT_MAP_10;
	for (i = 0; i < index; i++) {
		if (eon->mapped_af[i].kind == RDS_MAPPED_FM && eon->mapped_af[i].tuned_af == pair->tuned_af)
			variant++;
	}
	return (variant <= RDS_14A_VARIANT_MAP_8) ? variant : 0;
}

/* Block C of group 14A variant 13: PTY(ON) and TA(ON) */
static uint16_t rds_eon_info(const rds_eon_entry_t *eon)
{
	return ((eon->pty & 0x1F) << RDS_14A_INFO_PTY_SHIFT) | ((eon->ta ? 1 : 0) << RDS_14A_INFO_TA_BIT);
}

/* The AF list or the mapped AFs of another network: variant and block C of each group. Returns their number. */
static int rds_eon_af_groups(const rds_encoder_t *rds, const rds_eon_entry_t *eon, uint8_t *variant, uint16_t *block_c)
{
	uint8_t codes[64];
	int n = 0, i, count, v;

	if (eon->af_count) {
		count = rds_eon_af_codes(eon, RDS_IS_ITU_REGION2(rds->ecc), codes, sizeof(codes));
		for (i = 0; i + 1 < count; i += 2) {
			variant[n] = RDS_14A_VARIANT_AF;
			block_c[n++] = (codes[i] << 8) | codes[i + 1];
		}
		return n;
	}
	for (i = 0; i < eon->mapped_af_count; i++) {
		v = rds_eon_mapped_variant(eon, i);
		if (!v)
			continue;
		variant[n] = v;
		block_c[n++] = (eon->mapped_af[i].tuned_af << 8) | eon->mapped_af[i].on_af;
	}
	return n;
}

/* One round of 14A groups for another network: variant and block C of each. Returns their number (at
 * most RDS_EON_MAX_GROUPS). What is not known of the network is left out. */
static int rds_eon_round(const rds_encoder_t *rds, const rds_eon_entry_t *eon, uint8_t *variant, uint16_t *block_c)
{
	uint8_t known = rds_enc_eon_build_enable_flags(eon) | RDS_EON_FLAG_PTY;
	int n = 0, i;

	if (eon->enable_set)
		known &= eon->enable_flags;
	if (known & RDS_EON_FLAG_PS) {
		for (i = 0; i < 4; i++) {
			variant[n] = RDS_14A_VARIANT_PS_0 + i;
			block_c[n++] = ((uint8_t)eon->ps[i * 2] << 8) | (uint8_t)eon->ps[i * 2 + 1];
		}
	}
	if (known & RDS_EON_FLAG_AF)
		n += rds_eon_af_groups(rds, eon, variant + n, block_c + n);
	if (known & RDS_EON_FLAG_LINK) {
		/* b15=LA, b14=EG, b13=0, b12=ILS, b11..b0=LSN */
		variant[n] = RDS_14A_VARIANT_LINK;
		block_c[n++] = ((eon->linkage_la ? 1 : 0) << RDS_14A_LINK_LA_BIT) |
			       ((eon->linkage_eg ? 1 : 0) << RDS_14A_LINK_EG_BIT) |
			       ((eon->linkage_ils ? 1 : 0) << RDS_14A_LINK_ILS_BIT) |
			       (eon->linkage_lsn & RDS_14A_LINK_LSN_MASK);
	}
	if (known & RDS_EON_FLAG_PTY) {
		variant[n] = RDS_14A_VARIANT_INFO;
		block_c[n++] = rds_eon_info(eon);
	}
	if (known & RDS_EON_FLAG_PIN) {
		variant[n] = RDS_14A_VARIANT_PIN;
		block_c[n++] = ((eon->pin_day & (RDS_PIN_DAY_MASK >> RDS_PIN_DAY_SHIFT)) << RDS_PIN_DAY_SHIFT) |
			       ((eon->pin_hour & (RDS_PIN_HOUR_MASK >> RDS_PIN_HOUR_SHIFT)) << RDS_PIN_HOUR_SHIFT) |
			       (eon->pin_minute & RDS_PIN_MINUTE_MASK);
	}
	if (known & RDS_EON_FLAG_BCAST) {
		variant[n] = RDS_14A_VARIANT_BCAST;
		block_c[n++] = eon->broadcaster_data;
	}
	return n;
}

static void rds_send_group_14a(rds_encoder_t *rds, uint8_t *group, const rds_eon_entry_t *eon, int variant, uint16_t block_c)
{
	uint32_t blocks[4] = {0};

	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	blocks[1] = rds_build_block((RDS_GROUP_14A << RDS_B2_GROUP_SHIFT) |
				    (rds->tp << RDS_B2_TP_BIT) |
				    (rds->pty << RDS_B2_PTY_SHIFT) |
				    ((eon->tp ? 1 : 0) << RDS_14A_TP_ON_BIT) |
				    (variant & RDS_14A_USAGE_MASK), RDS_OFFSET_B);
	blocks[2] = rds_build_block(block_c, RDS_OFFSET_C);
	blocks[3] = rds_build_block(eon->pi, RDS_OFFSET_D);
	rds_group_pack(blocks, group, 0);

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX 14A: ON-PI=%04X var=%d TP=%d C=%04X\n",
		     eon->pi, variant, eon->tp ? 1 : 0, block_c);
}

/* Build Group 14A: Enhanced Other Networks (EON)
 * One group of the round of one network, then the round of the next one.
 * Returns 0 if there is nothing to send.
 */
static int rds_build_group_14a(rds_encoder_t *rds, uint8_t *group)
{
	uint8_t variant[RDS_EON_MAX_GROUPS];
	uint16_t block_c[RDS_EON_MAX_GROUPS];
	const rds_eon_entry_t *eon;
	int i, n, step;

	for (i = 0; i <= rds->eon_tx_count; i++) {
		if (rds->eon_tx_index >= rds->eon_tx_count) {
			rds->eon_tx_index = 0;
			rds->eon_tx_step = 0;
		}
		eon = &rds->eon_tx[rds->eon_tx_index];
		n = (rds->eon_tx_count) ? rds_eon_round(rds, eon, variant, block_c) : 0;
		step = rds->eon_tx_step++;
		if (step < n) {
			rds_send_group_14a(rds, group, eon, variant[step], block_c[step]);
			return 1;
		}
		rds->eon_tx_index++;
		rds->eon_tx_step = 0;
	}
	return 0;
}


/* Build Group 14B: TP and TA of another network, makes receivers switch to its announcement */
static void rds_build_group_14b(rds_encoder_t *rds, uint8_t *group, const rds_eon_entry_t *eon)
{
	uint32_t blocks[4] = {0};

	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	blocks[1] = rds_build_block((RDS_GROUP_14B << RDS_B2_GROUP_SHIFT) |
				    (rds->tp << RDS_B2_TP_BIT) |
				    (rds->pty << RDS_B2_PTY_SHIFT) |
				    ((eon->tp ? 1 : 0) << RDS_14A_TP_ON_BIT) |
				    ((eon->ta ? 1 : 0) << RDS_14B_TA_BIT), RDS_OFFSET_B);
	blocks[2] = rds_build_block(rds->pi, RDS_OFFSET_Cp);
	blocks[3] = rds_build_block(eon->pi, RDS_OFFSET_D);
	rds_group_pack(blocks, group, 0);

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX 14B: ON-PI=%04X TP=%d TA=%d\n",
		     eon->pi, eon->tp ? 1 : 0, eon->ta ? 1 : 0);
}

/* Is a flag of this network sent at all? */
static int rds_eon_sent(const rds_eon_entry_t *eon, uint8_t flag)
{
	return !eon->enable_set || (eon->enable_flags & flag);
}

/* 14B groups for the TA the network has now */
static int rds_eon_ta_groups(const rds_encoder_t *rds, const rds_eon_entry_t *eon)
{
	if (!eon->tp || !rds_eon_sent(eon, RDS_EON_FLAG_TA))
		return 0;
	return (eon->ta) ? rds->eon_ta_on : rds->eon_ta_off;
}

/* The next group of a burst if it is its turn. Returns 0 if not. */
static int rds_eon_burst(rds_encoder_t *rds, uint8_t *group)
{
	rds_eon_burst_t *ta = &rds->eon_ta_burst, *pty = &rds->eon_pty_burst;
	rds_eon_entry_t *eon;
	int i;

	ta->since_start++;
	ta->since_last++;
	pty->since_last++;
	if (!rds->eon_enabled)
		return 0;

	for (i = 0; !ta->left && ta->since_start >= RDS_EON_TA_START && i < rds->eon_tx_count; i++) {
		eon = &rds->eon_tx[i];
		if (!eon->ta_changed)
			continue;
		eon->ta_changed = 0;
		ta->left = rds_eon_ta_groups(rds, eon);
		if (ta->left) {
			ta->pi = eon->pi;
			ta->since_start = 0;
			ta->since_last = rds->eon_ta_gap + 1;
		}
	}
	if (ta->left && ta->since_last > (uint32_t)rds->eon_ta_gap) {
		eon = eon_find_by_pi(rds, ta->pi);
		if (!eon)
			ta->left = 0;
		else {
			if (ta->left != RDS_EON_TA_UNTIL)
				ta->left--;
			ta->since_last = 0;
			rds_build_group_14b(rds, group, eon);
			return 1;
		}
	}

	for (i = 0; !pty->left && i < rds->eon_tx_count; i++) {
		eon = &rds->eon_tx[i];
		if (!eon->pty_changed)
			continue;
		eon->pty_changed = 0;
		if (rds_eon_sent(eon, RDS_EON_FLAG_PTY)) {
			pty->pi = eon->pi;
			pty->left = RDS_EON_PTY_GROUPS;
			pty->since_last = RDS_EON_PTY_GAP + 1;
		}
	}
	if (pty->left && pty->since_last > RDS_EON_PTY_GAP) {
		eon = eon_find_by_pi(rds, pty->pi);
		if (!eon)
			pty->left = 0;
		else {
			pty->left--;
			pty->since_last = 0;
			rds_send_group_14a(rds, group, eon, RDS_14A_VARIANT_INFO, rds_eon_info(eon));
			return 1;
		}
	}
	return 0;
}

/* ============================================================
 * Group 15B: Fast basic tuning and switching
 * EN 50067:1998 S.3.1.5.21, Figure 39 (p.39)
 *
 * Transmits TP/PTY/TA/MS/DI flags at a fast repetition rate without
 * carrying AF or PS text. Both block B and block D carry identical
 * payloads for robustness; block C = PI repeat (offset C').
 *
 * Block B (and D) b15..b0:
 *   b15-b11 = group type code 1111 (15) + version 1 (B)
 *   b10     = TP
 *   b9-b5   = PTY
 *   b4      = TA  (bit 4, same as 0A/0B)
 *   b3      = M/S (bit 3)
 *   b2      = DI  (one DI bit, located by segment)
 *   b1-b0   = segment (DI segment address C1C0)
 * Block C: PI code, offset C' (version-B rule)
 * ============================================================ */
static void rds_build_group_15b(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2;
	int seg = rds->ps_segment & 0x03;  /* cycle segments 0-3 same as 0A */
	uint8_t di_flags[4] = {
		rds->di_dynamic_pty,     /* seg 0 */
		rds->di_compressed,      /* seg 1 */
		rds->di_artificial_head, /* seg 2 */
		rds->di_stereo           /* seg 3 */
	};
	uint8_t di = di_flags[seg] ? 1 : 0;

	/* Block A: PI */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);

	/* Block B: 15B + TP + PTY + TA + M/S + DI + segment */
	b2 = (RDS_GROUP_15B << RDS_B2_GROUP_SHIFT) |
	     (rds->tp  << RDS_B2_TP_BIT)        |
	     (rds->pty << RDS_B2_PTY_SHIFT)      |
	     (rds->ta  << RDS_15B_TA_BIT)        |  /* bit 4 */
	     (rds->ms  << RDS_15B_MS_BIT)        |  /* bit 3 */
	     (di       << RDS_15B_DI_BIT)        |  /* bit 2 */
	     seg;                                    /* bits 1-0 */
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);

	/* Block C: PI repeat (offset C' -- version-B group) */
	blocks[2] = rds_build_block(rds->pi, RDS_OFFSET_Cp);

	/* Block D: block B again, the group type code included (Fig 39: group
	 * type code, B0, TP, PTY, TA, M/S, DI, segment), offset D */
	blocks[3] = rds_build_block(b2, RDS_OFFSET_D);

	rds_group_pack(blocks, group, 0);

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX 15B: TP=%d TA=%d M/S=%s DI[%d]=%d\n",
		     rds->tp, rds->ta, rds->ms ? "Music" : "Speech", seg, di);
}


/* ============================================================
 * GROUP 7A: RADIO PAGING (EN 50067 Annex M)
 * ============================================================ */

/* The 7A groups of a 10 digit message: address group with two digits, one data group */
static void rds_paging_frames_num10(rds_paging_frames_t *fr, const rds_paging_msg_t *msg, uint16_t addr_c, uint8_t addr_d_hi)
{
	/* 2 groups: address+2 digits, then 8 digits */
	uint8_t nibbles[RDS_PAGING_NUM10_DIGITS];
	int ncount;
	char padded[RDS_PAGING_NUM10_DIGITS + 1];
	int i, plen = msg->data_len;

	if (plen > RDS_PAGING_NUM10_DIGITS)
		plen = RDS_PAGING_NUM10_DIGITS;
	memcpy(padded, msg->data, plen);
	for (i = plen; i < RDS_PAGING_NUM10_DIGITS; i++)
		padded[i] = ' ';
	ncount = rds_paging_bcd_encode(padded, RDS_PAGING_NUM10_DIGITS, nibbles, RDS_PAGING_NUM10_DIGITS);
	(void)ncount;

	/* Group 0: address + first 2 digits */
	fr->tx_psac_seq[0] = RDS_7A_PSAC_NUM10_ADDR;
	fr->tx_blocks_c[0] = addr_c;
	fr->tx_blocks_d[0] = (addr_d_hi << 8) | (nibbles[0] << 4) | nibbles[1];

	/* Group 1: remaining 8 digits */
	fr->tx_psac_seq[1] = RDS_7A_PSAC_NUM10_DATA;
	fr->tx_blocks_c[1] = (nibbles[2] << 12) | (nibbles[3] << 8) | (nibbles[4] << 4) | nibbles[5];
	fr->tx_blocks_d[1] = (nibbles[6] << 12) | (nibbles[7] << 8) | (nibbles[8] << 4) | nibbles[9];

	fr->tx_total_groups = 2;
}

/* The 7A groups of an 18 digit message: address group with two digits, two data groups */
static void rds_paging_frames_num18(rds_paging_frames_t *fr, const rds_paging_msg_t *msg, uint16_t addr_c, uint8_t addr_d_hi)
{
	/* 3 groups: address+2 digits, 8 digits, 8 digits */
	uint8_t nibbles[RDS_PAGING_NUM18_DIGITS];
	char padded[RDS_PAGING_NUM18_DIGITS + 1];
	int i, plen = msg->data_len;

	if (plen > RDS_PAGING_NUM18_DIGITS)
		plen = RDS_PAGING_NUM18_DIGITS;
	memcpy(padded, msg->data, plen);
	for (i = plen; i < RDS_PAGING_NUM18_DIGITS; i++)
		padded[i] = ' ';
	rds_paging_bcd_encode(padded, RDS_PAGING_NUM18_DIGITS, nibbles, RDS_PAGING_NUM18_DIGITS);

	/* Group 0: address + first 2 digits */
	fr->tx_psac_seq[0] = RDS_7A_PSAC_NUM18_ADDR;
	fr->tx_blocks_c[0] = addr_c;
	fr->tx_blocks_d[0] = (addr_d_hi << 8) | (nibbles[0] << 4) | nibbles[1];

	/* Group 1: digits 3-10 */
	fr->tx_psac_seq[1] = RDS_7A_PSAC_NUM18_DATA1;
	fr->tx_blocks_c[1] = (nibbles[2] << 12) | (nibbles[3] << 8) | (nibbles[4] << 4) | nibbles[5];
	fr->tx_blocks_d[1] = (nibbles[6] << 12) | (nibbles[7] << 8) | (nibbles[8] << 4) | nibbles[9];

	/* Group 2: digits 11-18 */
	fr->tx_psac_seq[2] = RDS_7A_PSAC_NUM18_DATA2;
	fr->tx_blocks_c[2] = (nibbles[10] << 12) | (nibbles[11] << 8) | (nibbles[12] << 4) | nibbles[13];
	fr->tx_blocks_d[2] = (nibbles[14] << 12) | (nibbles[15] << 8) | (nibbles[16] << 4) | nibbles[17];

	fr->tx_total_groups = 3;
}

/* The 7A groups of an alphanumeric message: address group, data groups of four characters */
static void rds_paging_frames_alpha(rds_paging_frames_t *fr, const rds_paging_msg_t *msg, uint16_t addr_c, uint8_t addr_d_hi, uint8_t ctrl)
{
	int idx = 0;
	/* Variable groups: address, data groups (4 chars each), end marker.
	 * International (NI=1, EN 50067 M.3.5.7): first data group's
	 * Block C carries E.212 country code + OPC instead of 2 chars.
	 * Block D of that group still carries 2 chars. The length was
	 * checked when the message was queued. */
	int len = msg->data_len;
	int intl = msg->ni;
	int padded_len, ngroups, i, ci;

	/* Group 0: address + control byte */
	fr->tx_psac_seq[0] = RDS_7A_PSAC_ALPHA_ADDR;
	fr->tx_blocks_c[0] = addr_c;
	fr->tx_blocks_d[0] = (addr_d_hi << 8) | ctrl;
	idx = 1;

	if (intl) {
		/* International: first data group (PSAC=9)
		 * Block C = I1I2I3(12 bits) | OPC(4 bits)
		 * Block D = first 2 message characters */
		uint16_t cc = msg->country_code;
		uint8_t i1 = (cc / 100) & 0xF;
		uint8_t i2 = (cc / 10) % 10;
		uint8_t i3 = cc % 10;
		uint8_t c0 = (0 < len) ? (uint8_t)msg->data[0] : 0x20;
		uint8_t c1 = (1 < len) ? (uint8_t)msg->data[1] : 0x20;

		fr->tx_psac_seq[idx] = RDS_7A_PSAC_ALPHA_DATA_FIRST;
		fr->tx_blocks_c[idx] = (i1 << 12) | (i2 << 8) | (i3 << 4) | (msg->opc & 0xF);
		fr->tx_blocks_d[idx] = (c0 << 8) | c1;
		idx++;
		ci = 2; /* message offset: 2 chars consumed */
	} else {
		ci = 0;
	}

	/* Remaining data groups: 4 chars each, PSAC cycles 9-14.
	 * Per EN 50067 Table M.4, the LAST data group uses PSAC=1111 (0xF)
	 * which means "end of alphanumeric message: last four or fewer
	 * message characters".  PSAC 0xF is NOT an empty sentinel -- it
	 * carries the final characters. */
	{
		int remaining = len - ci;
		if (remaining < 0) remaining = 0;
		padded_len = ((remaining + 3) / 4) * 4;
		ngroups = padded_len / 4;
		if (ngroups == 0) ngroups = 1; /* at least one end group */
	}

	for (i = 0; i < ngroups; i++) {
		int oi = ci + i * 4;
		uint8_t c0 = (oi < len) ? (uint8_t)msg->data[oi] : 0x20;
		uint8_t c1 = (oi + 1 < len) ? (uint8_t)msg->data[oi + 1] : 0x20;
		uint8_t c2 = (oi + 2 < len) ? (uint8_t)msg->data[oi + 2] : 0x20;
		uint8_t c3 = (oi + 3 < len) ? (uint8_t)msg->data[oi + 3] : 0x20;
		int psac_offset = intl ? (i + 1) : i; /* intl: PSAC=9 already used */

		if (i == ngroups - 1)
			fr->tx_psac_seq[idx] = RDS_7A_PSAC_ALPHA_END;
		else
			fr->tx_psac_seq[idx] = RDS_7A_PSAC_ALPHA_DATA_FIRST + (psac_offset % 6);
		fr->tx_blocks_c[idx] = (c0 << 8) | c1;
		fr->tx_blocks_d[idx] = (c2 << 8) | c3;
		idx++;
	}

	fr->tx_total_groups = idx;
}

/* The 7A groups of a numeric or functions message of variable length: address group, data groups of eight digits */
static void rds_paging_frames_variable(rds_paging_frames_t *fr, const rds_paging_msg_t *msg, uint16_t addr_c, uint8_t addr_d_hi, uint8_t ctrl)
{
	int idx = 0;
	/* Variable-length numeric (M.3.5.5, Fig M.15) and functions (M.3.5.6,
	 * Fig M.16) paging. Both use the SAME PSAC space as alphanumeric
	 * (1000 addr, 1001..1110 cyclic, 1111 end) and 8 nibbles per data
	 * group; they differ only in the control-byte MT field (01 numeric /
	 * 11 functions, set by build_ctrl) and the digit alphabet: numeric is
	 * BCD 0-9 (hex A = space), functions is full hex 0-F.
	 * Up to 160 digits national / 156 international.
	 * International M.3.5.7: second group carries country code + OPC in block C. */
	int len = msg->data_len;
	int intl = msg->ni;
	int padded_len, ngroups, i, di;
	/* room for the padding of the last data group */
	uint8_t nibbles[RDS_PAGING_MSG_MAX + 8];

	/* Encode digits to nibbles (hex 0-F for functions, BCD 0-9 otherwise) */
	if (msg->type == RDS_PAGING_FUNCTIONS)
		rds_paging_hex_encode(msg->data, len, nibbles, len);
	else
		rds_paging_bcd_encode(msg->data, len, nibbles, len);

	/* Group 0: address + control byte (ctrl has MT=01 set by build_ctrl) */
	fr->tx_psac_seq[0] = RDS_7A_PSAC_ALPHA_ADDR;   /* 0x8 per M.3.5.5 */
	fr->tx_blocks_c[0] = addr_c;
	fr->tx_blocks_d[0] = (addr_d_hi << 8) | ctrl;
	idx = 1;

	if (intl) {
		/* International (NI=1, M.3.5.7): second group block C carries
		 * E.212 country code (3 BCD digits I1I2I3) + OPC (4 bits).
		 * Block D carries first 4 BCD digits. */
		uint16_t cc = msg->country_code;
		uint8_t i1 = (cc / 100) & 0xF;
		uint8_t i2 = (cc / 10) % 10;
		uint8_t i3 = cc % 10;
		uint8_t n0 = (0 < len) ? nibbles[0] : RDS_PAGING_BCD_SPACE;
		uint8_t n1 = (1 < len) ? nibbles[1] : RDS_PAGING_BCD_SPACE;
		uint8_t n2 = (2 < len) ? nibbles[2] : RDS_PAGING_BCD_SPACE;
		uint8_t n3 = (3 < len) ? nibbles[3] : RDS_PAGING_BCD_SPACE;

		fr->tx_psac_seq[idx] = RDS_7A_PSAC_ALPHA_DATA_FIRST;  /* 0x9 */
		fr->tx_blocks_c[idx] = (i1 << 12) | (i2 << 8) | (i3 << 4) | (msg->opc & 0xF);
		fr->tx_blocks_d[idx] = (n0 << 12) | (n1 << 8) | (n2 << 4) | n3;
		idx++;
		di = 4; /* nibble offset: 4 digits already sent in the intl header */
	} else {
		di = 0;
	}

	/* Remaining data groups: 8 nibbles each, PSAC cycles 0x9..0xE, end 0xF.
	 * The end group carries "the last eight or fewer digits" (Table M.15/
	 * M.16); unused trailing nibbles are not message data. Pad numeric with
	 * the BCD space 0xA (its documented space marker); functions have no
	 * space marker (full 0-F alphabet), so pad with 0x0 -- 0xA would be a
	 * literal 'A' digit. */
	{
		int remaining = len - di;
		uint8_t pad = (msg->type == RDS_PAGING_FUNCTIONS) ? 0x0 : RDS_PAGING_BCD_SPACE;
		if (remaining < 0) remaining = 0;
		padded_len = ((remaining + 7) / 8) * 8;
		/* at least one end group: all fill when the digits are all
		 * gone already (international, 4 or fewer in the header) */
		if (padded_len == 0)
			padded_len = 8;
		for (i = len; i < di + padded_len; i++)
			nibbles[i] = pad;
		ngroups = padded_len / 8;
	}

	for (i = 0; i < ngroups; i++) {
		int ni_off = di + i * 8;
		int psac_offset = intl ? (i + 1) : i; /* intl: PSAC=9 already used */

		if (i == ngroups - 1)
			fr->tx_psac_seq[idx] = RDS_7A_PSAC_ALPHA_END;
		else
			fr->tx_psac_seq[idx] = RDS_7A_PSAC_ALPHA_DATA_FIRST + (psac_offset % 6);
		fr->tx_blocks_c[idx] = (nibbles[ni_off] << 12) | (nibbles[ni_off+1] << 8) |
					 (nibbles[ni_off+2] << 4) | nibbles[ni_off+3];
		fr->tx_blocks_d[idx] = (nibbles[ni_off+4] << 12) | (nibbles[ni_off+5] << 8) |
					 (nibbles[ni_off+6] << 4) | nibbles[ni_off+7];
		idx++;
	}

	fr->tx_total_groups = idx;
}

/* The 7A groups of an international 15 digit message */
static void rds_paging_frames_intl15(rds_paging_frames_t *fr, const rds_paging_msg_t *msg, uint16_t addr_c, uint8_t addr_d_hi)
{
	/* International 15-digit numeric (EN 50067 M.2.1.6.5, Fig M.6, Table
	 * M.5). Fixed 3-group sequence PSAC 7 -> 5 -> 6, no control byte.
	 * Country code X1X2X3 split: X1X2 in group 1 block D low byte, X3 in
	 * group 2 block C high nibble. 15 BCD digits A1..A15. */
	uint8_t nib[RDS_PAGING_NUM18_DIGITS];
	char padded[16];
	uint16_t cc = msg->country_code;
	uint8_t x1 = (cc / 100) & 0xF, x2 = (cc / 10) % 10, x3 = cc % 10;
	int i, plen = msg->data_len;

	if (plen > 15)
		plen = 15;
	memcpy(padded, msg->data, plen);
	for (i = plen; i < 15; i++)
		padded[i] = ' ';
	rds_paging_bcd_encode(padded, 15, nib, 15);

	/* Group 0 (PSAC 7): address + country digits X1 X2 */
	fr->tx_psac_seq[0] = RDS_7A_PSAC_INTL15;
	fr->tx_blocks_c[0] = addr_c;
	fr->tx_blocks_d[0] = (addr_d_hi << 8) | (x1 << 4) | x2;
	/* Group 1 (PSAC 5): X3 + digits A1..A7 */
	fr->tx_psac_seq[1] = RDS_7A_PSAC_NUM18_DATA1;
	fr->tx_blocks_c[1] = (x3 << 12) | (nib[0] << 8) | (nib[1] << 4) | nib[2];
	fr->tx_blocks_d[1] = (nib[3] << 12) | (nib[4] << 8) | (nib[5] << 4) | nib[6];
	/* Group 2 (PSAC 6): digits A8..A15 */
	fr->tx_psac_seq[2] = RDS_7A_PSAC_NUM18_DATA2;
	fr->tx_blocks_c[2] = (nib[7] << 12) | (nib[8] << 8) | (nib[9] << 4) | nib[10];
	fr->tx_blocks_d[2] = (nib[11] << 12) | (nib[12] << 8) | (nib[13] << 4) | nib[14];
	fr->tx_total_groups = 3;
}

/* The 7A groups of an international functions message */
static void rds_paging_frames_intlfunc(rds_paging_frames_t *fr, const rds_paging_msg_t *msg, uint16_t addr_c, uint8_t addr_d_hi)
{
	/* International functions message (EN 50067 M.2.1.6.6, Fig M.7, Table
	 * M.6). Fixed 2-group sequence PSAC 1 -> 3, no control byte. Country
	 * code X1X2X3 (X1X2 in group 1 block D low byte, X3 in group 2 block C
	 * high nibble), then 7 hex functions digits F1..F7. */
	uint8_t nib[8];
	char padded[8];
	uint16_t cc = msg->country_code;
	uint8_t x1 = (cc / 100) & 0xF, x2 = (cc / 10) % 10, x3 = cc % 10;
	int i, plen = msg->data_len;

	if (plen > 7)
		plen = 7;
	memcpy(padded, msg->data, plen);
	rds_paging_hex_encode(padded, plen, nib, plen);
	/* Functions have no space marker; pad unused trailing nibbles with 0x0
	 * (0xA would be a literal hex 'A'). End group carries "fewer" digits. */
	for (i = plen; i < 7; i++)
		nib[i] = 0x0;

	/* Group 0 (PSAC 1): address + country digits X1 X2 */
	fr->tx_psac_seq[0] = RDS_7A_PSAC_FUNC_ADDR;
	fr->tx_blocks_c[0] = addr_c;
	fr->tx_blocks_d[0] = (addr_d_hi << 8) | (x1 << 4) | x2;
	/* Group 1 (PSAC 3): X3 + functions digits F1..F7 */
	fr->tx_psac_seq[1] = RDS_7A_PSAC_NUM10_DATA;
	fr->tx_blocks_c[1] = (x3 << 12) | (nib[0] << 8) | (nib[1] << 4) | nib[2];
	fr->tx_blocks_d[1] = (nib[3] << 12) | (nib[4] << 8) | (nib[5] << 4) | nib[6];
	fr->tx_total_groups = 2;
}

/* Pre-compute block C/D values and PSAC sequence for a paging message.
 * Called when a new message starts transmission. */
static void rds_paging_precompute(rds_paging_frames_t *fr, const rds_paging_msg_t *msg)
{
	uint16_t addr_c;
	uint8_t addr_d_hi;
	uint8_t ctrl;

	rds_paging_addr_pack(msg->address, &addr_c, &addr_d_hi);
	ctrl = rds_paging_build_ctrl(msg);

	switch (msg->type) {
	case RDS_PAGING_TONE:
		/* 1 group: PSAC=0, address + control byte */
		fr->tx_psac_seq[0] = RDS_7A_PSAC_TONE;
		fr->tx_blocks_c[0] = addr_c;
		fr->tx_blocks_d[0] = (addr_d_hi << 8) | ctrl;
		fr->tx_total_groups = 1;
		break;

	case RDS_PAGING_NUM10:
		rds_paging_frames_num10(fr, msg, addr_c, addr_d_hi);
		break;

	case RDS_PAGING_NUM18:
		rds_paging_frames_num18(fr, msg, addr_c, addr_d_hi);
		break;

	case RDS_PAGING_ALPHA:
		rds_paging_frames_alpha(fr, msg, addr_c, addr_d_hi, ctrl);
		break;

	case RDS_PAGING_VNUM:
	case RDS_PAGING_FUNCTIONS:
		rds_paging_frames_variable(fr, msg, addr_c, addr_d_hi, ctrl);
		break;

	case RDS_PAGING_INTL15:
		rds_paging_frames_intl15(fr, msg, addr_c, addr_d_hi);
		break;

	case RDS_PAGING_INTLFUNC:
		rds_paging_frames_intlfunc(fr, msg, addr_c, addr_d_hi);
		break;
	}
}

/* Build one Group 7A frame from current paging transmission state.
 * Called by rds_generate_group() when scheduler selects RDS_GROUP_7A. */
static void rds_build_group_7a(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2;
	rds_paging_enc_t *pag = &rds->paging;
	const rds_paging_frames_t *fr = &pag->fr;
	int gi = pag->tx_group_idx;

	/* Block A: PI */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);

	/* Block B: Group 7A + TP + PTY + A/B flag + PSAC */
	b2 = (RDS_GROUP_7A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     ((pag->ab_flag & 1) << RDS_7A_AB_FLAG_BIT) |
	     (fr->tx_psac_seq[gi] & RDS_7A_PSAC_MASK);
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);

	/* Block C and D: pre-computed data */
	blocks[2] = rds_build_block(fr->tx_blocks_c[gi], RDS_OFFSET_C);
	blocks[3] = rds_build_block(fr->tx_blocks_d[gi], RDS_OFFSET_D);

	rds_group_pack(blocks, group, 0);

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX: Group 7A [%d/%d] PSAC=%d AB=%d C=%04X D=%04X\n",
		     gi + 1, fr->tx_total_groups, fr->tx_psac_seq[gi],
		     pag->ab_flag, fr->tx_blocks_c[gi], fr->tx_blocks_d[gi]);

	/* Advance to next group */
	pag->tx_group_idx++;
	if (pag->tx_group_idx >= fr->tx_total_groups) {
		/* Message transmission complete */
		pag->tx_active = 0;
		rds_paging_sent(rds, 1);
	}
}

/* Compute 25-bit notification bit index for an address (EN 50067 M.3.6, Table M.18).
 * Address = Y1Y2Z1Z2Z3Z4. Z2Z3 determines the sub-group (hex-coded, 0x00-0xFF).
 * For BCD addresses (our case), Z2 and Z3 are 0-9, so Z2Z3_hex = Z2*16 + Z3.
 * 25-bit formula (EN 50067 Table M.18, p.123): replace Z2Z3 by INT(Z2Z3/2)
 * in the 50-bit formula: bit = INT(INT(Z2Z3_hex/2) * 50 / 256).
 * Example: Z2Z3=0x9E=158 -> INT(79*50/256) = INT(15.43) = 15 (ok) */
static int rds_paging_notify_bit_25(uint32_t address)
{
	uint8_t z2 = (address / 100) % 10;
	uint8_t z3 = (address / 10) % 10;
	uint8_t z2z3_hex = (z2 << 4) | z3;

	return ((z2z3_hex / 2) * 50) / 256;
}

/* Compute 50-bit notification bit index for an address (EN 50067 M.3.6, Table M.17).
 * 50-bit formula: rows 0-7 = floor(Z2Z3_hex * 25 / 128),
 *                 rows 8-F = 25 + floor((Z2Z3_hex - 128) * 25 / 128). */
static int rds_paging_notify_bit_50(uint32_t address)
{
	uint8_t z2 = (address / 100) % 10;
	uint8_t z3 = (address / 10) % 10;
	uint8_t z2z3_hex = (z2 << 4) | z3;

	if (z2z3_hex < 128)
		return (z2z3_hex * 25) / 128;
	else
		return 25 + ((z2z3_hex - 128) * 25) / 128;
}

/* Compute interval number from address Z4 digit (EN 50067 M.2.1.6.2). */
static uint8_t rds_paging_interval_from_addr(uint32_t address)
{
	return address % 10;
}

/* the notification bits of one interval, collected over the queued calls */
struct rds_paging_notify_acc {
	unsigned	interval;
	int		use_50;
	uint64_t	bits;
};

static void rds_paging_notify_add(uint32_t address, void *arg)
{
	struct rds_paging_notify_acc *acc = arg;
	int bit;

	if (rds_paging_interval_from_addr(address) != acc->interval)
		return;
	bit = acc->use_50 ? rds_paging_notify_bit_50(address)
			  : rds_paging_notify_bit_25(address);
	acc->bits |= (1ULL << bit);
}

/* Recompute notify_bits from queue + active TX message.
 * Called each time a 13A group is built. */
static void rds_paging_update_notify(rds_paging_enc_t *pag, unsigned interval)
{
	uint64_t bits = 0;
	int use_50 = pag->notify_50bit;
	struct rds_paging_notify_acc acc = { interval, use_50, 0 };

	/* The bits tell the pagers of this interval (last digit Z4 = interval,
	 * EN 50067 M.3.4.1.2) whether a message for their sub group Z2Z3 is
	 * pending; messages for pagers of other intervals are not counted. */

	/* Currently transmitting message */
	if (pag->tx_active && pag->tx_msg && rds_paging_interval_from_addr(pag->tx_msg->address) == interval) {
		int bit = use_50 ? rds_paging_notify_bit_50(pag->tx_msg->address)
				 : rds_paging_notify_bit_25(pag->tx_msg->address);
		bits |= (1ULL << bit);
	}

	/* Queued messages (the queue's addresses, in queue order) */
	if (pag->q)
		rds_paging_queue_addresses(pag->q, rds_paging_notify_add, &acc);
	bits |= acc.bits;

	pag->notify_bits = bits;
}

/* Build Group 13A for enhanced paging address notification.
 * EN 50067 M.3.4.1: transmitted at start of each interval, tells pagers
 * whether there are pending messages for their sub-group.
 * 25-bit mode (STY=000): 1 group, bits 24-0.
 * 50-bit mode: alternates STY=001 (bits 49-25) and STY=010 (bits 24-0). */
static void rds_build_group_13a_paging(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2, b3, b4;
	rds_paging_enc_t *pag = &rds->paging;
	uint8_t interval;
	uint8_t sty;
	uint32_t notify_word; /* 25 bits to encode in this group */

	/* 13A follows the first marker of the interval (M.3.4.1.1): IT is the
	 * current interval of the paging group clock */
	interval = pag->clk_interval;

	/* Recompute notification bits from current queue state */
	rds_paging_update_notify(pag, interval);

	if (pag->notify_50bit) {
		/* 50-bit mode: alternate between STY=001 (high) and STY=010 (low).
		 * Use notify_sty to track which half to send next. */
		if (pag->notify_sty != 1) {
			sty = 1; /* STY=001: bits 49-25 */
			notify_word = (uint32_t)((pag->notify_bits >> 25) & 0x1FFFFFF);
			pag->notify_sty = 1;
		} else {
			sty = 2; /* STY=010: bits 24-0 */
			notify_word = (uint32_t)(pag->notify_bits & 0x1FFFFFF);
			pag->notify_sty = 2;
		}
	} else {
		sty = 0; /* STY=000: 25-bit mode */
		notify_word = (uint32_t)(pag->notify_bits & 0x1FFFFFF);
	}

	/* Block A: PI */
	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);

	/* Block B: Group 13A + TP + PTY + CS(b4:3) + STY(b2:0)
	 * EN 50067 Fig M.11a: B payload = CS[1:0] at bits 4-3, STY=S2S1S0 at bits 2-0 */
	b2 = (RDS_GROUP_13A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     ((pag->cycle_selection & 0x03) << RDS_13A_CS_SHIFT) |
	     ((sty & 0x07) << RDS_13A_STY_SHIFT);
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);

	/* Block C: IT(b15:12) + S1(b11) + S2(b10) + X=0(b9) + notify[24:16](b8:0)
	 * EN 50067 Fig M.11a: C = IT(4) | S1 | S2 | X | notify_hi(9 bits) */
	b3 = ((interval & 0x0F) << RDS_13A_IT_SHIFT) |
	     /* S1=0, S2=0 (not sorted) -- set when needed */
	     /* X=0 (reserved) */
	     ((notify_word >> 16) & RDS_13A_NOTIFY_HI_MASK);
	blocks[2] = rds_build_block(b3, RDS_OFFSET_C);

	/* Block D: notify[15:0] (16 bits) -- EN 50067 Fig M.11a */
	b4 = (uint16_t)(notify_word & RDS_13A_NOTIFY_LO_MASK);
	blocks[3] = rds_build_block(b4, RDS_OFFSET_D);

	rds_group_pack(blocks, group, 0);

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS TX 13A: STY=%d CS=%d IT=%d notify=0x%07X C=%04X D=%04X\n",
		     sty, pag->cycle_selection & 0x3, interval, notify_word, b3, b4);
}


/* ============================================================
 * RDS GROUP SCHEDULER (Fixed Cyclic Sequence)
 * ============================================================
 * 
 * Implements a configurable fixed group sequence as recommended by
 * professional encoder manufacturers (2wcom, Pira.cz, etc.).
 *
 * The sequence is rebuilt whenever configuration changes (e.g. new RT).
 * It ensures:
 *   - High repetition of Group 0 (PS/AF/TA)
 *   - Adequate repetition of optional groups (RT, 1A, etc.)
 *   - Consistent timing structure
 *
 * Group 4A (CT) remains a high-priority interrupt at minute boundaries.
 * ============================================================ */

/* 14A groups of one round of all other networks */
static int rds_eon_groups(const rds_encoder_t *rds)
{
	uint8_t variant[RDS_EON_MAX_GROUPS];
	uint16_t block_c[RDS_EON_MAX_GROUPS];
	int i, n = 0;

	for (i = 0; i < rds->eon_tx_count; i++)
		n += rds_eon_round(rds, &rds->eon_tx[i], variant, block_c);
	return n;
}

static int rds_eon_slots(const rds_encoder_t *rds)
{
	int i, n = 0;

	for (i = 0; i < rds->group_sched_len; i++)
		n += (rds->group_sched_buffer[i] == RDS_GROUP_14A);
	return n;
}

double rds_enc_eon_cycle(const rds_encoder_t *rds)
{
	int slots = rds_eon_slots(rds);

	return (slots) ? (double)rds_eon_groups(rds) * rds->group_sched_len / slots / RDS_GROUPS_PER_SECOND : 0.0;
}

/* The part of the sequence that the enhanced radio text needs. Out of turn come the time
 * and, with paging, 13 groups 1A in each interval of 6 s and the notices in 13A. */
static double rds_ert_share(const rds_encoder_t *rds)
{
	const rds_paging_enc_t *pag = &rds->paging;
	double in_turn = 0.99 * RDS_GROUPS_PER_SECOND;

	if (pag->enabled)
		in_turn -= (13 + (pag->enhanced ? (pag->notify_50bit ? 2 : 1) : 0)) / 6.0;
	return rds_has_ert(rds) ? RDS_ERT_GROUPS_MIN / in_turn : 0.0;
}

/* The sequence has one 14A: spread more over it until all networks are sent in time, up to a third of all groups */
static void rds_eon_schedule(rds_encoder_t *rds)
{
	/* 10 % less for the groups that are sent out of turn */
	double most = 0.9 * RDS_EON_CYCLE_MAX * RDS_GROUPS_PER_SECOND * (1.0 - rds_ert_share(rds));
	int base = rds->group_sched_len, groups = rds_eon_groups(rds), slots = 1, i, at;

	if (!rds_eon_slots(rds))
		return;
	while (groups * (double)(base + slots - 1) / slots > most && 3 * (slots + 1) <= base + slots && base + slots <= RDS_SCHEDULER_MAX_BASE)
		slots++;
	/* from the end, so the places before stay */
	for (i = slots - 1; i > 0; i--) {
		at = base * i / slots;
		memmove(&rds->group_sched_buffer[at + 1], &rds->group_sched_buffer[at], (rds->group_sched_len - at) * sizeof(rds->group_sched_buffer[0]));
		rds->group_sched_buffer[at] = RDS_GROUP_14A;
		rds->group_sched_len++;
	}
}

/* Spread the groups of the enhanced radio text over the sequence, as many as it needs each second */
static void rds_ert_schedule(rds_encoder_t *rds)
{
	double share = rds_ert_share(rds);
	int base = rds->group_sched_len, slots = ceil(base * share / (1.0 - share)), i, at;
	enum rds_group_type type = RDS_GROUP_12A;

	if (share == 0.0)
		return;
	for (i = 0; i < rds->oda_count; i++) {
		if (rds->oda[i].aid == RDS_ODA_AID_ERT)
			type = (enum rds_group_type)rds->oda[i].carrier_group;
	}
	if (slots > RDS_SCHEDULER_MAX_LEN - base)
		slots = RDS_SCHEDULER_MAX_LEN - base;
	/* from the end, so the places before stay */
	for (i = slots; i > 0; i--) {
		at = base * i / slots;
		memmove(&rds->group_sched_buffer[at + 1], &rds->group_sched_buffer[at], (rds->group_sched_len - at) * sizeof(rds->group_sched_buffer[0]));
		rds->group_sched_buffer[at] = type;
		rds->group_sched_len++;
	}
}

void rds_enc_scheduler_update(rds_encoder_t *rds)
{
	enum rds_group_type before[RDS_SCHEDULER_MAX_LEN];
	int len_before = rds->group_sched_len, index_before = rds->group_sched_index;

	memcpy(before, rds->group_sched_buffer, sizeof(before));
	rds->group_sched_len = 0;
	rds->group_sched_index = 0;
	
	int use_0b = rds->use_0b;
	/* RT is active if string is not empty/space (check first char).
	 * Stream 0 carries either RT or eRT, not both (IEC 62106-6 C.3). */
	int has_ert = rds_has_ert(rds);
	int has_rt = (!has_ert && rds->rt[0] != ' ' && rds->rt[0] != '\0' && rds->rt[0] != '\r');
	int has_slc = (rds->ecc != 0 || rds->language != 0 || rds->pin_day > 0);
	int has_ptyn = (rds->ptyn[0] != ' ' && rds->ptyn[0] != '\0');
	int has_eon = (rds->eon_enabled && rds->eon_tx_count > 0);
	
	/* Use Group 2B if configured, else 2A */
	enum rds_group_type g2 = rds->use_2b ? RDS_GROUP_2B : RDS_GROUP_2A;
	enum rds_group_type g0 = use_0b ? RDS_GROUP_0B : RDS_GROUP_0A;
	enum rds_group_type g1 = rds->use_1b ? RDS_GROUP_1B : RDS_GROUP_1A;
	
	/* Helper to add group to sequence */
	#define ADD_GRP(g) do { \
		if(rds->group_sched_len < RDS_SCHEDULER_MAX_LEN) \
			rds->group_sched_buffer[rds->group_sched_len++] = (g); \
	} while(0)
	
	/* Address scan: only the announcement EN 50067 M.4 requires for basic
	 * paging (one 1A per second, 4A at each minute is a separate interrupt)
	 * and all remaining groups carry paging. */
	if (RDS_PAGING_TIMED(&rds->paging)) {
		/* 1A slots are inserted by rds_generate_group() */
		ADD_GRP(RDS_GROUP_7A);
		LOGP(DRADIO, LOGL_INFO, "RDS Scheduler: paging %s, 13 x 1A per 6 s interval, %d x %s per second, 7A otherwise\n",
		     rds->paging.scan_schedule ? "scan" : "battery saving",
		     RDS_PAGING_0A_RATE(&rds->paging), rds->use_0b ? "0B" : "0A");
		return;
	}

	/* 
	 * BUILD SEQUENCE
	 * Pattern based on Pira.cz and 2wcom recommendations for "Full Features"
	 * Aim: ~50% Group 0, ~25% RT, ~25% Others
	 */

	/* Block 1: 0, 0 (High priority PS/AF) */
	ADD_GRP(g0);
	ADD_GRP(g0);
	
	/* Block 2: RT or 0 */
	if (has_rt) {
		ADD_GRP(g2);
		ADD_GRP(g2);
	} else {
		ADD_GRP(g0);
	}
	
	/* Block 3: 0, 0 */
	ADD_GRP(g0);
	ADD_GRP(g0);

	/* Block 4: SLC (1A) or RT or 0 */
	if (has_slc) {
		ADD_GRP(g1);
	} else if (has_rt) {
		ADD_GRP(g2);
	} else {
		ADD_GRP(g0);
	}
	
	/* Block 5: RT or 0
	 * Extra RT slot to match KCRC-like ~30% RT bandwidth.
	 * Without this, RT only gets ~17% (2/12) vs KCRC's 30%.
	 * Full 64-char RT takes ~6.8s at 17% but ~3.8s at 30%. */
	if (has_rt) {
		ADD_GRP(g2);
		ADD_GRP(g2);
	} else {
		ADD_GRP(g0);
		ADD_GRP(g0);
	}
	
	/* Block 6: 0 */
	ADD_GRP(g0);
	
	/* Block 7: PTYN (10A) or RT or 0 */
	if (has_ptyn) {
		ADD_GRP(RDS_GROUP_10A);
	} else if (has_rt) {
		ADD_GRP(g2);
	} else {
		ADD_GRP(g0);
	}
	
	/* Block 7: EON (14A) - optional append */
	if (has_eon) {
		ADD_GRP(RDS_GROUP_14A);
	}

	/* Block 7b: Paging (7A) - always present when paging enabled.
	 * The 7A builder handles idle state internally (pulls from queue
	 * on demand or falls back to 0A/0B when nothing to send). */
	if (rds->paging.enabled) {
		ADD_GRP(RDS_GROUP_7A);
		ADD_GRP(RDS_GROUP_7A);
	}

	/* 13A address notification is not in the cyclic schedule: it is
	 * inserted by rds_generate_group() right after the first marker of
	 * each interval (EN 50067 M.3.4.1.1). */

	/* Block 7d: TDC (5A/5B) -- one slot per active channel per cycle.
	 * EN 50067 S.3.1.5.8: data rate depends on how many channel
	 * slots are present; one per scheduler cycle suffices for low-rate data. */
	{
		int tdc_any = 0;
		for (int ch = 0; ch < RDS_TDC_MAX_CHANNELS; ch++) {
			if (rds->tdc_ch[ch].len > 0) { tdc_any = 1; break; }
		}
		if (tdc_any) {
			ADD_GRP(rds->tdc_use_5b ? RDS_GROUP_5B : RDS_GROUP_5A);
		}
	}

	/* Block 7e: IH (6A/6B) -- one slot per cycle when active.
	 * EN 50067 S.3.1.5.9: in-house use groups are infrequently transmitted. */
	if (rds->ih.active) {
		ADD_GRP(rds->ih.use_6b ? RDS_GROUP_6B : RDS_GROUP_6A);
	}

	/* Block 7f: TMC (8A) -- one slot per cycle when a message is queued.
	 * EN 50067 S.3.1.5.12: TMC messages interleave with the normal stream.
	 * The 8A builder handles multi-group sequencing internally. */
	if (rds->tmc.active) {
		ADD_GRP(RDS_GROUP_8A);
	}

	/* Block 7g: EWS (9A) -- transmitted very infrequently unless an
	 * emergency is active. EN 50067 S.3.1.5.13: one slot per cycle. */
	if (rds->ews_9a_active) {
		ADD_GRP(RDS_GROUP_9A);
	}

	/* Block 7h: Long PS (15A, RBDS) and 15B (fast basic tuning).
	 * 15A cycles through 8 segments per activation; the builder
	 * advances the segment counter internally.
	 * 15B is always transmitted alongside Group 0A in RBDS mode. */
	if (rds->long_ps_active) {
		ADD_GRP(RDS_GROUP_15A);
	}
	/* 15B fast basic tuning: transmit one slot per cycle.
	 * The builder falls back to Group 0A when no specific 15B data. */
	ADD_GRP(RDS_GROUP_15B);
	
	/* Block 8: ODA identification (3A) + RT+ ODA group pair
	 *
	 * IEC 62106-6 S.A.6: "3A type groups shall be transmitted at least every
	 * 10 s" and RT+ app groups "with a minimum frequency of 0.5 groups per
	 * second". Per S.A.7 the receiver uses 3A to register the ODA before
	 * decoding RT+ tags, so we place 3A immediately before the RT+ carrier
	 * group to minimize the gap between announcement and data.
	 *
	 * For non-RT+ ODAs (eRT, TMC, etc.), 3A cycles through all registered
	 * ODAs, so they still get announced. But the RT+ ODA gets its own
	 * dedicated 3A+data pair for reliable receiver acquisition.
	 */
	
	/* Determine if RT+ ODA is active */
	int has_rtplus_oda = 0;
	enum rds_group_type rtplus_carrier = RDS_GROUP_11A;
	for (int i = 0; i < rds->oda_count; i++) {
		if (rds->oda[i].aid == RDS_ODA_AID_RT_PLUS && rds->oda[i].enabled && !has_ert) {
			has_rtplus_oda = 1;
			rtplus_carrier = (enum rds_group_type)rds->oda[i].carrier_group;
			break;
		}
	}
	
	/* 3A for ODAs that don't have their own dedicated 3A+carrier pair.
	 * RT+ and eRT+ each get a dedicated 3A immediately before their
	 * carrier group (Blocks 8 and 9), so exclude them here to avoid
	 * double-announcing via the generic 3A slot. */
	int non_rtplus_oda_count = 0;
	for (int i = 0; i < rds->oda_count; i++) {
		if (rds->oda[i].aid != RDS_ODA_AID_RT_PLUS &&
		    rds->oda[i].aid != RDS_ODA_AID_ERT_PLUS &&
		    rds->oda[i].enabled)
			non_rtplus_oda_count++;
	}
	if (non_rtplus_oda_count > 0) {
		ADD_GRP(RDS_GROUP_3A);
	}
	
	/* RT+ pair: 3A then RT+ carrier group.
	 * IEC 62106-6 S.A.6: 3A at least every 10s, RT+ app group at
	 * least 0.5 groups/sec. One pair per cycle at ~11.4 groups/sec
	 * satisfies both requirements. 3A immediately before carrier
	 * ensures receiver sees registration before tag data. */
	if (has_rtplus_oda) {
		ADD_GRP(RDS_GROUP_3A);
		ADD_GRP(rtplus_carrier);
	}
	
	/* Block 9: eRT+ ODA group (if configured); without tags it tells receivers
	 * that the text has none */
	for (int i = 0; i < rds->oda_count; i++) {
		if (rds->oda[i].aid == RDS_ODA_AID_ERT_PLUS && rds->oda[i].enabled) {
			ADD_GRP(RDS_GROUP_3A);
			ADD_GRP((enum rds_group_type)rds->oda[i].carrier_group);
			break;
		}
	}
	
	/* Block 10: the end mark alone, that clears an eRT at the receivers, one group per cycle.
	 * A text gets its groups from rds_ert_schedule(). */
	for (int i = 0; i < rds->oda_count && !has_ert; i++) {
		if (rds->oda[i].aid == RDS_ODA_AID_ERT && rds->oda[i].enabled) {
			if (rds->ert.length > 0) {
				enum rds_group_type ert_group = (enum rds_group_type)rds->oda[i].carrier_group;
				ADD_GRP(ert_group);
			}
			break;
		}
	}

	rds_eon_schedule(rds);
	rds_ert_schedule(rds);
	if (rds_enc_eon_cycle(rds) > RDS_EON_CYCLE_MAX)
		LOGP(DRADIO, LOGL_NOTICE, "RDS: a round of all other networks takes %.0f s, the standard allows %.0f s\n", rds_enc_eon_cycle(rds), RDS_EON_CYCLE_MAX);

	/* the same sequence goes on where it is */
	if (rds->group_sched_len == len_before && !memcmp(before, rds->group_sched_buffer, len_before * sizeof(before[0]))) {
		rds->group_sched_index = index_before;
		return;
	}

	/* Log the new sequence */
	{
		char seq_str[512] = {0};
		int pos = 0;
		for (int i = 0; i < rds->group_sched_len; i++) {
			const char *n = rds_group_name(rds->group_sched_buffer[i]);
			pos += snprintf(seq_str + pos, sizeof(seq_str) - pos, "%s ", n ? n : "??");
			if (pos >= (int)sizeof(seq_str) - 8) break;
		}
		LOGP(DRADIO, LOGL_INFO, "RDS Scheduler: %d groups: %s\n", rds->group_sched_len, seq_str);
	}
}

/* Forward declarations for builders defined later (after the scheduler) */
static void rds_build_group_5a(rds_encoder_t *rds, uint8_t *group);
static void rds_build_group_5b(rds_encoder_t *rds, uint8_t *group);
static void rds_build_group_6 (rds_encoder_t *rds, uint8_t *group);
static void rds_build_group_8a(rds_encoder_t *rds, uint8_t *group);
static void rds_build_group_9a(rds_encoder_t *rds, uint8_t *group);
static void rds_build_group_15a(rds_encoder_t *rds, uint8_t *group);

/* Group 4A in the first group after a change of the minute. Returns 1 when it was built */
static int rds_generate_clock_time(rds_encoder_t *rds)
{
	time_t now = get_time_t() + rds->ct_correction;
	struct tm t_now_buf, t_last_buf;

	/* gmtime gives one static result: each is copied before the next call */

	struct tm *ptr = gmtime(&now);
	if (ptr) memcpy(&t_now_buf, ptr, sizeof(struct tm));
	else memset(&t_now_buf, 0, sizeof(struct tm));

	ptr = gmtime(&rds->last_ct_minute);
	if (ptr) memcpy(&t_last_buf, ptr, sizeof(struct tm));
	else memset(&t_last_buf, 0, sizeof(struct tm));

	if (t_now_buf.tm_min != t_last_buf.tm_min) {
		rds_build_group_4a(rds, rds->group_buffer);
		rds->last_ct_minute = now;
		/* 4A is the first marker of interval 0 and anchors the
		 * paging scan group clock */
		rds->paging.clk_groups = 0;
		rds->paging.clk_last_key = 0;
		rds->paging.clk_last_0a = 0xffffffff;
		/* 4A is the first marker of interval 0 */
		rds->paging.clk_interval = 0;
		rds->paging.clk_1a_n = 1;
		if (rds->paging.enabled)
			rds_paging_marker(&rds->paging);
		rds->group_sequence++;
		rds->group_bit_pos = 0;
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS TX 4A: CT interrupt\n");
		return 1;
	}
	return 0;
}

/* A group of an open data application: that of the application registered for the group type, else 0A or 0B */
static void rds_build_oda_group(rds_encoder_t *rds, enum rds_group_type type)
{
	int carrier_code = (int)type;
	int is_version_b = (carrier_code & 1); /* odd = version B */
	uint32_t blocks[4] = {0};
	uint16_t b2, b3, b4;
	int found = 0;

	/* Check if this carrier has an active ODA */
	for (int i = 0; i < rds->oda_count; i++) {
		if (rds->oda[i].carrier_group == carrier_code && rds->oda[i].enabled) {
			uint16_t aid = rds->oda[i].aid;

			/* Block A: PI code */
			blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);

			if (aid == RDS_ODA_AID_RT_PLUS) {
				/* RT+ group -- always transmit tags alongside 3A. */
				rds_build_rtplus_group(rds, &rds->rtplus, &b2, &b3, &b4);
				b2 |= (type << RDS_B2_GROUP_SHIFT);
				blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
				/* Version-B: block 3 = PI repeat at offset C' (EN 50067 S.3.1.3) */
				if (is_version_b) {
					blocks[2] = rds_build_block(rds->pi, RDS_OFFSET_Cp);
				} else {
					blocks[2] = rds_build_block(b3, RDS_OFFSET_C);
				}
				blocks[3] = rds_build_block(b4, RDS_OFFSET_D);
				found = 1;
				break;
			} else if (aid == RDS_ODA_AID_ERT_PLUS) {
				/* eRT+ group (same format as RT+) */
				rds_build_rtplus_group(rds, &rds->ert_plus, &b2, &b3, &b4);
				b2 |= (type << RDS_B2_GROUP_SHIFT);
				blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
				if (is_version_b) {
					blocks[2] = rds_build_block(rds->pi, RDS_OFFSET_Cp);
				} else {
					blocks[2] = rds_build_block(b3, RDS_OFFSET_C);
				}
				blocks[3] = rds_build_block(b4, RDS_OFFSET_D);
				found = 1;
				break;
			} else if (aid == RDS_ODA_AID_ERT) {
				/* eRT group */
				rds_build_ert_group(rds, &b2, &b3, &b4);
				b2 |= (type << RDS_B2_GROUP_SHIFT);
				blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
				if (is_version_b) {
					blocks[2] = rds_build_block(rds->pi, RDS_OFFSET_Cp);
				} else {
					blocks[2] = rds_build_block(b3, RDS_OFFSET_C);
				}
				blocks[3] = rds_build_block(b4, RDS_OFFSET_D);
				found = 1;
				break;
			}
		}
	}

	if (found) {
		rds_group_pack(blocks, rds->group_buffer, 0);
	} else {
		/* No ODA configured for this group - fallback to 0A/0B */
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS TX: ODA group %d%c not configured, using %s\n",
			     carrier_code >> 1, (carrier_code & 1) ? 'B' : 'A',
			     rds->use_0b ? "0B" : "0A");
		if (rds->use_0b)
			rds_build_group_0b(rds, rds->group_buffer);
		else
			rds_build_group_0a(rds, rds->group_buffer);
	}
}

/* The group of a type of the cyclic sequence; a type that has nothing to send gives 0A or 0B */
static void rds_build_scheduled_group(rds_encoder_t *rds, enum rds_group_type type)
{
	switch (type) {
	case RDS_GROUP_0A:
		rds_build_group_0a(rds, rds->group_buffer);
		break;
	case RDS_GROUP_0B:
		rds_build_group_0b(rds, rds->group_buffer);
		break;
	case RDS_GROUP_1A:
		rds_build_group_1a(rds, rds->group_buffer);
		break;
	case RDS_GROUP_1B:
		rds_build_group_1b(rds, rds->group_buffer);
		break;
	case RDS_GROUP_2A:
		rds_build_group_2a(rds, rds->group_buffer);
		break;
	case RDS_GROUP_2B:
		rds_build_group_2b(rds, rds->group_buffer);
		break;
	case RDS_GROUP_3A:
		rds_build_group_3a(rds, rds->group_buffer);
		break;
	case RDS_GROUP_10A:
		rds_build_group_10a(rds, rds->group_buffer);
		break;
	case RDS_GROUP_14A:
		if (!rds_build_group_14a(rds, rds->group_buffer)) {
			if (rds->use_0b)
				rds_build_group_0b(rds, rds->group_buffer);
			else
				rds_build_group_0a(rds, rds->group_buffer);
		}
		break;
	case RDS_GROUP_15B:
		rds_build_group_15b(rds, rds->group_buffer);
		break;
	case RDS_GROUP_15A:
		if (rds->long_ps_active) {
			rds_build_group_15a(rds, rds->group_buffer);
		} else {
			rds_build_group_0a(rds, rds->group_buffer);
		}
		break;
	/* Group 5: Transparent Data Channels */
	case RDS_GROUP_5A:
		rds_build_group_5a(rds, rds->group_buffer);
		break;
	case RDS_GROUP_5B:
		rds_build_group_5b(rds, rds->group_buffer);
		break;
	/* Group 6: In-House applications */
	case RDS_GROUP_6A:
	case RDS_GROUP_6B:
		if (rds->ih.active) {
			rds_build_group_6(rds, rds->group_buffer);
		} else {
			rds_build_group_0a(rds, rds->group_buffer);
		}
		break;
	/* Group 8: Traffic Message Channel (TMC) */
	case RDS_GROUP_8A:
		if (rds->tmc.active) {
			rds_build_group_8a(rds, rds->group_buffer);
		} else {
			rds_build_group_0a(rds, rds->group_buffer);
		}
		break;
	/* Group 9A: Emergency Warning System (EWS)
	 * EN 50067 S.3.1.5.13, Figure 29.
	 * 36 country-defined bits: B[3:0] + block C + block D. */
	case RDS_GROUP_9A:
		if (rds->ews_9a_active) {
			rds_build_group_9a(rds, rds->group_buffer);
		} else {
			rds_build_group_0a(rds, rds->group_buffer);
		}
		break;
	/* Group 7A: Radio Paging or ODA */
	case RDS_GROUP_7A:
		if (rds->paging.enabled) {
			/* Try to start a queued message if nothing active */
			if (!rds->paging.tx_active)
				rds_paging_start_next(rds);
			if (rds->paging.tx_active) {
				rds_build_group_7a(rds, rds->group_buffer);
				break;
			}
			/* Nothing to send -- fall back to 0A/0B */
			if (rds->use_0b)
				rds_build_group_0b(rds, rds->group_buffer);
			else
				rds_build_group_0a(rds, rds->group_buffer);
			break;
		}
		/* An ODA group when paging is not enabled */
		rds_build_oda_group(rds, type);
		break;
	/* Group 13A: Enhanced Radio Paging or ODA */
	case RDS_GROUP_13A:
		if (rds->paging.enabled && rds->paging.enhanced) {
			rds_build_group_13a_paging(rds, rds->group_buffer);
			break;
		}
		/* An ODA group when 13A notify is not active */
		rds_build_oda_group(rds, type);
		break;
	/* ODA groups (11A-13B, etc.) - route to specific ODA builders */
	case RDS_GROUP_11A:
	case RDS_GROUP_11B:
	case RDS_GROUP_12A:
	case RDS_GROUP_12B:
	case RDS_GROUP_13B:
		rds_build_oda_group(rds, type);
		break;
	default:
		/* Fallback for unhandled types in sequence */
		if (rds->use_0b)
			rds_build_group_0b(rds, rds->group_buffer);
		else
			rds_build_group_0a(rds, rds->group_buffer);
		break;
	}
}

static void rds_generate_group(rds_encoder_t *rds)
{
	if (rds->paging.enabled)
		rds->paging.clk_groups++;

	/* ============================================================
	 * PRIORITY 0: TX File Input (bypasses ALL other generation)
	 * ============================================================
	 * When a TX file is configured, read groups from file instead of
	 * generating them. This completely bypasses the encoder logic,
	 * including CT, warmup, and the normal carousel. The file is
	 * the sole source of RDS data. */
	if (rds->tx_file_mode != 0) {
		/* For hexrds mode, read and transmit from file.
		 * For bitstream mode, bits are read directly in rds_get_next_bit.
		 * Only fall through on read error (empty file, etc.) */
		if (rds->tx_file_mode == 1) {
			if (rds_generate_group_from_file(rds))
				return;
			/* File read failed - log once and continue with file */
			LOGP(DRADIO, LOGL_ERROR, "RDS TX: hexrds file read error, retrying\n");
			return;  /* Don't fall through to encoder */
		}
		/* Bitstream mode (tx_file_mode == 2) - bits handled elsewhere */
		return;
	}
	
	/* ============================================================
	 * DEBUG TEST MODE: Minimal Group 0A Cycle
	 * ============================================================
	 * When enabled, transmits ONLY Group 0A in a simple 4-group cycle
	 * (segments 0,1,2,3) with fixed known values. No CT, no RT, no PTYN.
	 * 
	 * Expected output (PI=1234, PS="TEST1234", no AF):
	 *   1234 0008 E0E0 5445   | PS[0]='TE'
	 *   1234 0009 E0E0 5354   | PS[1]='ST'
	 *   1234 000A E0E0 3132   | PS[2]='12'
	 *   1234 000F E0E0 3334   | PS[3]='34'
	 *   (repeat)
	 * ============================================================ */
	
	/* ============================================================
	 * PRIORITY 1: Time-Triggered Group 4A (Clock-Time)
	 * ============================================================
	 * IEC 62106 S6.1.5.4: CT transmitted at minute boundaries.
	 * EN 50067 S.3.1.5.6 Note 4: the minute edge should occur within +/-0.1 s
	 * of the END of the CT group.
	 * Software TX limitation: rds_generate_group() is called at fixed group
	 * boundaries locked to the audio sample clock.  A group slot cannot be
	 * moved forward in time without breaking stream sync.  We fire the 4A on
	 * the first group slot AFTER the UTC minute changes -- this places the group
	 * ~0..87.6 ms AFTER the edge, not centred on it.  Tighter compliance with
	 * Note 4 requires hardware-level timing (SDR sample counter aligned to GPS
	 * PPS or an RTC interrupt), which is outside the scope of software TX.
	 * Rate: 1 group per minute. */
	if (rds->ct_enabled && rds_generate_clock_time(rds))
		return;
	
	/* ============================================================
	 * PRIORITY 2: Warmup Mode (First ~4 seconds after start/preset)
	 * ============================================================
	 * Transmit ONLY Group 0 (PS + PI) to help receivers acquire quickly. */
	if (rds->warmup_countdown > 0) {
		rds->warmup_countdown--;
		/* paging: the 1A interval layout continues during warmup */
		if (rds->paging.enabled && rds_paging_1a_slot(&rds->paging)) {
			rds_build_group_1a(rds, rds->group_buffer);
		} else if (rds->paging.enabled && rds->paging.pending_13a) {
			rds->paging.pending_13a--;
			rds_build_group_13a_paging(rds, rds->group_buffer);
		} else if (rds->use_0b)
			rds_build_group_0b(rds, rds->group_buffer);
		else
			rds_build_group_0a(rds, rds->group_buffer);
		rds->group_sequence++;
		rds->group_bit_pos = 0;
		return;
	}
	
	/* ============================================================
	 * PRIORITY 3: Fixed Cyclic Sequence
	 * ============================================================ */
	
	/* Safety check: if sequence empty, fallback to 0A/0B */
	if (rds->group_sched_len == 0) {
		rds_enc_scheduler_update(rds);
		if (rds->group_sched_len == 0) { // Should not happen
			if (rds->use_0b)
				rds_build_group_0b(rds, rds->group_buffer);
			else
				rds_build_group_0a(rds, rds->group_buffer);
			rds->group_bit_pos = 0;
			return;
		}
	}
	
	/* Get next group from sequence */
	enum rds_group_type type = rds->group_sched_buffer[rds->group_sched_index];

	/* Paging scan / battery saving: 1A at the slots of the interval layout,
	 * type 0 (PS) RDS_PAGING_0A_RATE times per second (EN 50067 3.1.3: four
	 * per second, two in a scan), 7A otherwise. A 1A slot has priority; a 0A that
	 * meets a 1A follows in the next group. */
	int keep_sched_index = 0;

	/* Normal paging schedule: 1A only from the paging clock, inserted
	 * over the cyclic schedule (EN 50067 3.1.5.2 / M.2.1.3: 1A regularly
	 * once per second in the interval layout). The cyclic group is sent
	 * next; a cyclic 1A/1B slot would add a 1A outside the layout and
	 * shift the 1A count of the interval, so it is sent as 0A/0B. */
	if (rds->paging.enabled && !RDS_PAGING_TIMED(&rds->paging)) {
		if (rds_paging_1a_slot(&rds->paging)) {
			type = RDS_GROUP_1A;
			keep_sched_index = 1;
		} else if (rds->paging.pending_13a) {
			/* 13A right after the first marker (M.3.4.1.1) */
			rds->paging.pending_13a--;
			type = RDS_GROUP_13A;
			keep_sched_index = 1;
		} else if (type == RDS_GROUP_1A || type == RDS_GROUP_1B) {
			type = rds->use_0b ? RDS_GROUP_0B : RDS_GROUP_0A;
		}
	}

	/* Bursts for other networks, over the cyclic schedule like the paging groups, which come first */
	if (!RDS_PAGING_TIMED(&rds->paging) && !keep_sched_index && rds_eon_burst(rds, rds->group_buffer)) {
		rds->group_sequence++;
		rds->group_bit_pos = 0;
		return;
	}

	if (RDS_PAGING_TIMED(&rds->paging)) {
		rds_paging_enc_t *pag = &rds->paging;
		uint64_t ms = (uint64_t)pag->clk_groups * RDS_PAGING_GROUP_US / 1000;
		uint32_t key_0a;

		if (ms > 59999)
			ms = 59999;
		key_0a = (uint32_t)(ms * RDS_PAGING_0A_RATE(pag) / 1000);
		if (rds_paging_1a_slot(pag)) {
			type = RDS_GROUP_1A;
		} else if (pag->pending_13a) {
			/* 13A right after the first marker (M.3.4.1.1) */
			pag->pending_13a--;
			type = RDS_GROUP_13A;
		} else if (key_0a != pag->clk_last_0a) {
			pag->clk_last_0a = key_0a;
			type = rds->use_0b ? RDS_GROUP_0B : RDS_GROUP_0A;
		} else {
			type = RDS_GROUP_7A;
		}
	}

	rds_build_scheduled_group(rds, type);

	
	/* Advance index (not for an inserted paging 1A: the cyclic group follows) */
	if (!keep_sched_index)
		rds->group_sched_index++;
	if (rds->group_sched_index >= rds->group_sched_len) {
		rds->group_sched_index = 0;
	}
	
	/* Check if paging message transmission just completed */
	if (rds->paging.enabled && !rds->paging.tx_active && rds->paging.tx_msg)
		rds_paging_tx_complete(rds);
	
	// /* Debug: Log every group generated in RDS Spy format */
	// {
	// 	/* 
	// 	 * The group_buffer is 13 bytes of packed 104 bits (4 x 26-bit blocks).
	// 	 * To extract the 16-bit DATA portion of each block, we need to unpack
	// 	 * from the 26-bit block positions, NOT just read byte pairs.
	// 	 * 
	// 	 * Block structure (26 bits each):
	// 	 *   Block A: bits 103-78 -> data in bits 103-88 (16 bits)
	// 	 *   Block B: bits  77-52 -> data in bits  77-62 (16 bits)
	// 	 *   Block C: bits  51-26 -> data in bits  51-36 (16 bits)
	// 	 *   Block D: bits  25-0  -> data in bits  25-10 (16 bits)
	// 	 *
	// 	 * Repacking from byte buffer:
	// 	 */
	// 	uint32_t all_bits[4];  /* Full 26-bit blocks */
		
	// 	/* Unpack 104 bits from 13 bytes back to 4 x 26-bit blocks */
	// 	all_bits[0] = ((uint32_t)rds->group_buffer[0] << 18) |
	// 	              ((uint32_t)rds->group_buffer[1] << 10) |
	// 	              ((uint32_t)rds->group_buffer[2] << 2) |
	// 	              ((uint32_t)rds->group_buffer[3] >> 6);
		
	// 	all_bits[1] = (((uint32_t)rds->group_buffer[3] & 0x3F) << 20) |
	// 	              ((uint32_t)rds->group_buffer[4] << 12) |
	// 	              ((uint32_t)rds->group_buffer[5] << 4) |
	// 	              ((uint32_t)rds->group_buffer[6] >> 4);
		
	// 	all_bits[2] = (((uint32_t)rds->group_buffer[6] & 0x0F) << 22) |
	// 	              ((uint32_t)rds->group_buffer[7] << 14) |
	// 	              ((uint32_t)rds->group_buffer[8] << 6) |
	// 	              ((uint32_t)rds->group_buffer[9] >> 2);
		
	// 	all_bits[3] = (((uint32_t)rds->group_buffer[9] & 0x03) << 24) |
	// 	              ((uint32_t)rds->group_buffer[10] << 16) |
	// 	              ((uint32_t)rds->group_buffer[11] << 8) |
	// 	              ((uint32_t)rds->group_buffer[12]);
		
	// 	/* Extract 16-bit data from 26-bit blocks (upper 16 bits) */
	// 	uint16_t blk_a = (all_bits[0] >> 10) & 0xFFFF;
	// 	uint16_t blk_b = (all_bits[1] >> 10) & 0xFFFF;
	// 	uint16_t blk_c = (all_bits[2] >> 10) & 0xFFFF;
	// 	uint16_t blk_d = (all_bits[3] >> 10) & 0xFFFF;
		
	// 	/* Log in RDS Spy format: PI BLKB BLKC BLKD */
	// 	LOGP(DRADIO, LOGL_DEBUG, "RDS TX [%s] seq=%lu: %04X %04X %04X %04X",
	// 	     group_name, (unsigned long)rds->group_sequence, 
	// 	     blk_a, blk_b, blk_c, blk_d);
		
	// 	/* Add extra info for specific group types */
	// 	if (type == RDS_GROUP_0A || type == RDS_GROUP_0B) {
	// 		int seg = blk_b & 0x03;
	// 		char c1 = (blk_d >> 8) & 0xFF;
	// 		char c2 = blk_d & 0xFF;
	// 		LOGP(DRADIO, LOGL_DEBUG, " | PS[%d]='%c%c'", seg, 
	// 		     (c1 >= 32 && c1 < 127) ? c1 : '?',
	// 		     (c2 >= 32 && c2 < 127) ? c2 : '?');
	// 	} else if (type == RDS_GROUP_2A || type == RDS_GROUP_2B) {
	// 		int seg = blk_b & 0x0F;
	// 		LOGP(DRADIO, LOGL_DEBUG, " | RT[%d]", seg);
	// 	} else if (type == RDS_GROUP_10A) {
	// 		int seg = blk_b & 0x01;
	// 		LOGP(DRADIO, LOGL_DEBUG, " | PTYN[%d]", seg);
	// 	}
	// 	LOGP(DRADIO, LOGL_DEBUG, "\n");
	// }
	
	rds->group_sequence++;
	rds->group_bit_pos = 0;
}

/* Forward declaration for bitstream bit reader */
static int rds_tx_read_bitstream_bit(rds_encoder_t *rds);

/* A group is about to be sent (group_buffer: 4 x 26 bits, data + check
 * word): the one place that sees every generated group - its data words
 * to the sink (the station's TX monitor) */
static void rds_group_sent(rds_encoder_t *rds)
{
	uint16_t blocks[4];
	int i, b;

	if (!rds->sink.group)
		return;
	for (i = 0; i < 4; i++) {
		uint32_t v = 0;

		for (b = 0; b < 26; b++) {
			int pos = i * 26 + b;

			v = (v << 1) | ((rds->group_buffer[pos / 8] >> (7 - pos % 8)) & 1);
		}
		blocks[i] = (v >> 10) & 0xFFFF;
	}
	rds->sink.group(rds->sink.arg, blocks);
}

void rds_encoder_set_sink(rds_encoder_t *rds, const rds_encoder_sink_t *sink)
{
	if (sink)
		rds->sink = *sink;
	else
		memset(&rds->sink, 0, sizeof(rds->sink));
}

/* Get next bit from current group (or directly from bitstream file) */
static int rds_get_next_bit(rds_encoder_t *rds)
{
	/* For bitstream file mode, read bits directly - no group parsing needed.
	 * This completely bypasses group generation - file is sole source. */
	if (rds->tx_file_mode == 2 && rds->tx_bitstream_file) {
		int bit = rds_tx_read_bitstream_bit(rds);
		if (bit >= 0)
			return bit;
		/* File read error - return 0 but don't fall through to encoder */
		return 0;
	}
	
	/* Check if we need to generate a new group BEFORE calculating indices */
	if (rds->group_bit_pos >= 104) {
		rds_generate_group(rds);
		/* a new group (every source resets the bit position) */
		if (rds->group_bit_pos == 0)
			rds_group_sent(rds);
	}
	
	int byte_pos = rds->group_bit_pos / 8;
	int bit_pos = 7 - (rds->group_bit_pos % 8);
	int bit;
	
	if (byte_pos >= 13) {
		// Should not happen if generate_group resets pos to 0
		return 0;
	}
	
	bit = (rds->group_buffer[byte_pos] >> bit_pos) & 1;
	rds->group_bit_pos++;
	
	return bit;
}

int rds_encoder_init(rds_encoder_t *rds, double samplerate, uint16_t pi,
		     const char *ps, const char *rt, uint8_t pty, const char *ptyn)
{
	memset(rds, 0, sizeof(*rds));
	
	/* Initialize eRT chartable to default value */
	rds->ert.chartable = RDS_ERT_CHARTABLE_DEFAULT;
	rds->eon_ta_on = RDS_EON_TA_ON;
	rds->eon_ta_off = RDS_EON_TA_OFF;
	rds->eon_ta_gap = RDS_EON_TA_GAP;
	rds->eon_ta_burst.since_start = RDS_EON_TA_START;
	
	rds->samplerate = samplerate;
	rds->pi = pi;
	rds->pty = pty & 0x1F;
	rds->tp = 0;
	rds->ta = 0;
	rds->ms = 1;  /* Music */
	
	/* Detect system timezone offset and set default local_offset */
	time_t t_init = get_time_t();
	struct tm *lt_init = localtime(&t_init);
#if defined(__GLIBC__) || defined(__linux__)
	rds->local_offset = lt_init->tm_gmtoff / 1800; /* Seconds / 1800 = half-hours */
#else
	rds->local_offset = 0; /* Fallback: Assume UTC if unknown */
#endif
	
	/* Set PS name (pad with spaces) */
	memset(rds->ps, ' ', 8);
	rds->ps[8] = '\0';
	if (ps) {
		int len = strlen(ps);
		if (len > 8) len = 8;
		memcpy(rds->ps, ps, len);
	}
	memcpy(rds->ps_dyn_static_ps, rds->ps, sizeof(rds->ps_dyn_static_ps));
	
	/* Set RadioText (pad with spaces to fill full 64 chars) */
	memset(rds->rt, ' ', 64);
	rds->rt[64] = '\0';
	if (rt) {
		int len = strlen(rt);
		if (len > 64) len = 64;
		memcpy(rds->rt, rt, len);
		/* Positions after message remain as CR from memset above */
	}
	rds->rt_last_version = 0xFF;  /* No version used yet */
	
	/* Calculate phase steps */
	rds->phasestep = 2.0 * M_PI * RDS_SUBCARRIER / samplerate;
	rds->bit_phasestep = RDS_BITRATE / samplerate;
	
	/* Initialize differential encoder */
	rds->last_diff_bit = 0;
	/* Initialize bit history to valid bipolar values (not zeros!) to ensure
	 * proper pulse shaping from the first bit. Zeros cause malformed symbols
	 * at startup because the RRC filter convolves with these invalid values.
	 * Values must be +1 or -1 to match the bipolar NRZ encoding used later. */
	rds->bit_history[0] = 1;  /* Matches last_diff_bit=0 -> +1 */
	rds->bit_history[1] = 1;
	rds->bit_history[2] = 1;
	
	/* Initialize PTYN with default or override */
	memset(rds->ptyn, ' ', 8);
	rds->ptyn[8] = '\0';
	
	const char *final_ptyn = NULL;
	if (ptyn) {
		final_ptyn = ptyn;
	} else {
		/* Default to standard PTY name - detect RBDS from encoder's ECC */
		final_ptyn = rds_get_pty_name(rds->pty, RDS_IS_RBDS(rds->ecc));
	}

	if (final_ptyn) {
		int len = strlen(final_ptyn);
		if (len > 8) len = 8;
		memcpy(rds->ptyn, final_ptyn, len);
	}
	
	/* Default CT enabled */
	rds->ct_enabled = 1;
	
	/* Start warmup mode: Group 0 only for ~5 seconds (57 groups @ 11.4/sec) */
	rds->warmup_countdown = 57;

	/* Generate RRC biphase waveform at runtime */
	if (rds_generate_biphase_waveform(&rds->waveform_biphase) < 0) {
		LOGP(DRADIO, LOGL_ERROR, "Failed to generate RDS biphase waveform\n");
		return -1;
	}
	

	
	/* Initialize Group Scheduler */
	rds_enc_scheduler_update(rds);

	/* Generate first group */
	rds_generate_group(rds);
	
	LOGP(DRADIO, LOGL_INFO, "RDS encoder initialized: PI=%04X PS=\"%s\" RT=\"%s\" PTY=%d\n",
	     pi, ps ? ps : "", rt ? rt : "", pty);
	LOGP(DRADIO, LOGL_INFO, "RDS Config: CT=%d, Offset=%+.1fh (%s), ECC=%02X, PIN=%02d/%02d:%02d, PTYN=\"%.8s\"\n",
	     rds->ct_enabled, rds->local_offset/2.0, (rds->local_offset == 0) ? "UTC" : "Local",
	     rds->ecc, rds->pin_day, rds->pin_hour, rds->pin_minute, rds->ptyn);
	LOGP(DRADIO, LOGL_INFO, "RDS Groups: 0A (PS), 2A (RT), 1A (ECC), 10A (PTYN), 4A (CT)\n");

	return 0;
}

void rds_encoder_process(rds_encoder_t *rds, sample_t *samples, int num,
			 double pilot_phase, double pilot_phasestep)
{
	int i;
	double phase = pilot_phase;
	double max_injection = 0.0;

	/* Bit consumption tracking for diagnostics */
	int bits_this_call = 0;

	for (i = 0; i < num; i++) {
		/* Advance bit timing */
		rds->bit_phase += rds->bit_phasestep;
		while (rds->bit_phase >= 1.0) {
			rds->bit_phase -= 1.0;
			bits_this_call++;
			
			/* Shift bit history */
			rds->bit_history[2] = rds->bit_history[1];
			rds->bit_history[1] = rds->bit_history[0];
			
			/* Get next bit, apply differential encoding, and store as signed impulse */
			int data_bit = rds_get_next_bit(rds);
			if (data_bit)
				rds->last_diff_bit = !rds->last_diff_bit;
			
			/* 
			 * Convert to bipolar NRZ for pulse shaping.
			 * EN 50067 1.6 (differential coding) and 1.7 (biphase symbols): +/-1 levels.
			 * Polarity choice is arbitrary (either works due to differential encoding).
			 */
			rds->bit_history[0] = rds->last_diff_bit ? -1 : 1;
		}

		
		/* 
		 * Convolve bit history with RRC/Biphase waveform.
		 * Waveform table spans 3 bit periods (0..576 samples).
		 * 
		 * Current bit (history[0]) is at phase 0..1 -> Table index 0..192
		 * Previous bit (history[1]) is at phase 1..2 -> Table index 192..384
		 * Pre-prev bit (history[2]) is at phase 2..3 -> Table index 384..576
		 */
		double sample_val = 0.0;
		int k;
		
		for (k = 0; k < 3; k++) {
			/* Phase for this bit's contribution */
			double p = rds->bit_phase + k; 
			
			/* Map to table index (0..576) */
			double table_idx = p * 192.0;
			
			/* Linear interpolation */
			int idx0 = (int)table_idx;
			int idx1 = idx0 + 1;
			if (idx0 >= 575) idx0 = 575;
			if (idx1 >= 575) idx1 = 575;
			
			double frac = table_idx - idx0;
			double val = rds->waveform_biphase[idx0] * (1.0 - frac) + rds->waveform_biphase[idx1] * frac;
			
			sample_val += rds->bit_history[k] * val;
		}
		
		/* Generate RDS signal */
		/* Signal is AM modulated on 57 kHz suppressed carrier (BPSK) */
		/* Ideally: signal * sin(57k_t) */
		
		/* 3x pilot phase */
		double rds_phase = phase * 3.0;
		
		/* Modulate */
		double subcarrier;
		if (fm_fast_math_enabled()) {
			double sc_sin, sc_cos;
			fm_fast_sincos(rds_phase * (65536.0 / (2.0 * M_PI)), &sc_sin, &sc_cos);
			subcarrier = sample_val * sc_sin;
		} else {
			subcarrier = sample_val * sin(rds_phase);
		}
		double injection = subcarrier * RDS_INJECTION * -2.0; /* Scale factor; polarity is arbitrary per IEC 62106 DBPSK */
		/* Note: waveform values are small (~0.5 max), so we need gain to reach 5% injection */
		
		/* Track max injection for debug */
		if (fabs(injection) > max_injection)
			max_injection = fabs(injection);
		
		/* Add to samples with injection level */
		samples[i] += injection;
		
		/* Advance pilot phase (same as stereo loop) */
		phase += pilot_phasestep;
		if (phase >= 2.0 * M_PI)
			phase -= 2.0 * M_PI;
	}
	
	/* Update totals (this encoder's: one per station) */
	rds->dbg_bits += bits_this_call;
	rds->dbg_samples += num;

	/* Debug: log bit consumption for diagnostics */
	if (rds->debug) {
		if (rds->dbg_samples - rds->dbg_report_samples >= rds->samplerate) {
			double elapsed_sec = (rds->dbg_samples - rds->dbg_report_samples) / rds->samplerate;
			double bit_rate = (rds->dbg_bits - rds->dbg_report_bits) / elapsed_sec;
			LOGP(DRADIO, LOGL_DEBUG, "RDS ENC TIMING: bit_phase=%.6f bit_phasestep=%.9f | "
			     "bits=%lu (%.2f bps, expect 1187.5) | samples=%lu\n",
			     rds->bit_phase, rds->bit_phasestep,
			     rds->dbg_bits - rds->dbg_report_bits, bit_rate,
			     rds->dbg_samples - rds->dbg_report_samples);
			rds->dbg_report_samples = rds->dbg_samples;
			rds->dbg_report_bits = rds->dbg_bits;
		}
	}
	(void)max_injection;
	(void)pilot_phasestep;

	/* Save phase state */
	rds->phase = phase;
}

/* Set RadioText buffer and toggle A/B without clearing tags or
 * rebuilding the scheduler. Used by atomic RT+ functions and preset
 * application that need to set tags before the scheduler sees the
 * new A/B state.
 *
 * Per IEC 62106-6 S.A.6: "The RT+ tag information for the application
 * group shall be sent to the RDS encoder immediately after the new
 * RadioText." This means tags must be ready BEFORE the scheduler
 * starts transmitting with the new A/B flag.
 *
 * Returns encoded length, or -1 on error. */

/* ============================================================
 * Group 5: Transparent Data Channels (TDC)
 * EN 50067 S.3.1.5.8, Figure 22 (5A) and Figure 23 (5B), S.3.2.4.
 *
 * 5A: Block B b4..b0 = channel (0-31); Block C = bytes 0-1; Block D = bytes 2-3.
 * 5B: Block B b4..b0 = channel (0-31); Block C = PI@C'; Block D = bytes 0-1.
 * The channel number is a 5-bit address identifying the data stream (0-31).
 * Content is operator-defined; the standard specifies only the framing.
 * ============================================================ */
static void rds_build_group_5a(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2;
	/* Find the next channel with pending data (round-robin) */
	int ch = -1;
	for (int i = 0; i < RDS_TDC_MAX_CHANNELS; i++) {
		int c = (rds->tdc_next_ch + i) % RDS_TDC_MAX_CHANNELS;
		if (rds->tdc_ch[c].len >= 4) { ch = c; break; }
	}
	if (ch < 0) { rds_build_group_0a(rds, group); return; }

	uint8_t *buf = rds->tdc_ch[ch].buf;
	int pos = rds->tdc_ch[ch].pos;

	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	/* Block B: 5A + TP + PTY + channel (b4:0) */
	b2 = (RDS_GROUP_5A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     (ch & 0x1F);
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
	/* Block C: bytes 0-1, offset C */
	blocks[2] = rds_build_block(((uint16_t)buf[(pos+0)%RDS_TDC_CHANNEL_BUF] << 8) |
				    buf[(pos+1)%RDS_TDC_CHANNEL_BUF], RDS_OFFSET_C);
	/* Block D: bytes 2-3, offset D */
	blocks[3] = rds_build_block(((uint16_t)buf[(pos+2)%RDS_TDC_CHANNEL_BUF] << 8) |
				    buf[(pos+3)%RDS_TDC_CHANNEL_BUF], RDS_OFFSET_D);

	rds->tdc_ch[ch].pos = (pos + 4) % RDS_TDC_CHANNEL_BUF;
	rds->tdc_ch[ch].len -= 4;
	if (rds->tdc_ch[ch].len < 0) rds->tdc_ch[ch].len = 0;
	rds->tdc_next_ch = (ch + 1) % RDS_TDC_MAX_CHANNELS;
	rds_group_pack(blocks, group, 0);
}

static void rds_build_group_5b(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2;
	int ch = -1;
	for (int i = 0; i < RDS_TDC_MAX_CHANNELS; i++) {
		int c = (rds->tdc_next_ch + i) % RDS_TDC_MAX_CHANNELS;
		if (rds->tdc_ch[c].len >= 2) { ch = c; break; }
	}
	if (ch < 0) { rds_build_group_0b(rds, group); return; }

	uint8_t *buf = rds->tdc_ch[ch].buf;
	int pos = rds->tdc_ch[ch].pos;

	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	/* Block B: 5B + TP + PTY + channel (b4:0) */
	b2 = (RDS_GROUP_5B << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     (ch & 0x1F);
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);
	/* Block C: PI repeat (version-B), offset C' */
	blocks[2] = rds_build_block(rds->pi, RDS_OFFSET_Cp);
	/* Block D: bytes 0-1, offset D */
	blocks[3] = rds_build_block(((uint16_t)buf[(pos+0)%RDS_TDC_CHANNEL_BUF] << 8) |
				    buf[(pos+1)%RDS_TDC_CHANNEL_BUF], RDS_OFFSET_D);

	rds->tdc_ch[ch].pos = (pos + 2) % RDS_TDC_CHANNEL_BUF;
	rds->tdc_ch[ch].len -= 2;
	if (rds->tdc_ch[ch].len < 0) rds->tdc_ch[ch].len = 0;
	rds->tdc_next_ch = (ch + 1) % RDS_TDC_MAX_CHANNELS;
	rds_group_pack(blocks, group, 0);
}

/* TDC encoder API */
void rds_enc_tdc_set_channel(rds_encoder_t *rds, int ch, const uint8_t *data, int len)
{
	if (!rds || ch < 0 || ch >= RDS_TDC_MAX_CHANNELS || !data || len <= 0) return;
	if (len > RDS_TDC_CHANNEL_BUF) len = RDS_TDC_CHANNEL_BUF;
	memcpy(rds->tdc_ch[ch].buf, data, len);
	rds->tdc_ch[ch].len = len;
	rds->tdc_ch[ch].pos = 0;
}
void rds_enc_tdc_clear_channel(rds_encoder_t *rds, int ch)
{
	if (!rds || ch < 0 || ch >= RDS_TDC_MAX_CHANNELS) return;
	rds->tdc_ch[ch].len = 0;
	rds->tdc_ch[ch].pos = 0;
}
void rds_enc_tdc_set_version(rds_encoder_t *rds, int use_5b)
{
	if (rds) rds->tdc_use_5b = use_5b ? 1 : 0;
}

/* ============================================================
 * Group 8A: Traffic Message Channel (TMC / ALERT-C)
 * EN 50067 S.3.1.5.12, Figure 27; ISO 14819-1 clause 7.
 *
 * TX: single-group user messages only.  Announce via a 3A group with
 *     AID=0xCD46 and a 1A group with variant 1 (TMC ID) before enabling.
 * RX: single-group messages and messages of several groups are decoded
 *     and each new one is delivered via callback.
 * ============================================================ */

static void rds_build_group_8a(rds_encoder_t *rds, uint8_t *group)
{
	const rds_tmc_msg_t *m = &rds->tmc.msg;
	uint32_t blocks[4] = {0};
	uint16_t b2, b3, b4;

	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);

	/* Block B: 8A + TP + PTY + T=0(user) + F=1(single) + DP(2:0) */
	b2 = (RDS_GROUP_8A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp  << RDS_B2_TP_BIT)  |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     /* T=0 (user message), F=1 (single-group) */
	     (1 << 3) |                             /* F=1: single-group */
	     (m->dp & 0x07);                        /* DP bits 2:0 */
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);

	/* Block C: D[15]=diversion, direction[14], extent[13:11], event[10:0] */
	b3 = ((m->diversion ? 1 : 0)       << 15) |
	     ((m->direction  ? 1 : 0)       << 14) |
	     ((m->extent     & 0x07)        << 11) |
	     (m->event       & 0x07FF);
	blocks[2] = rds_build_block(b3, RDS_OFFSET_C);

	/* Block D: location code (16-bit) */
	b4 = m->location;
	blocks[3] = rds_build_block(b4, RDS_OFFSET_D);

	rds_group_pack(blocks, group, 0);

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG,
		     "RDS TX 8A TMC: event=%u loc=%u dir=%s ext=%u div=%d DP=%u\n",
		     m->event, m->location,
		     m->direction ? "neg" : "pos",
		     m->extent, m->diversion, m->dp);
}

/* TMC encoder API */
int rds_enc_tmc_set_msg(rds_encoder_t *rds, const rds_tmc_msg_t *msg)
{
	if (!rds || !msg)
		return -EINVAL;
	if (msg->dp > 7 || msg->extent > 7 || msg->event > 0x7FF || msg->item_count || msg->foreign)
		return -EINVAL;
	rds->tmc.msg    = *msg;
	rds->tmc.active = 1;
	return 0;
}
void rds_enc_tmc_clear(rds_encoder_t *rds)
{
	if (rds) rds->tmc.active = 0;
}

uint8_t rds_dec_get_tmc_ltn(const rds_decoder_t *rds)
{
	return (rds && rds->tmc_system[0].known) ? (rds->tmc_system[0].value >> 6) & 0x3F : 0;
}

/* TMC encoder query */
int rds_enc_tmc_get_active(const rds_encoder_t *rds)
{
	return rds ? rds->tmc.active : 0;
}
void rds_enc_tmc_get_msg(const rds_encoder_t *rds, rds_tmc_msg_t *msg_out)
{
	if (!rds || !msg_out) return;
	*msg_out = rds->tmc.msg;
}
/* ============================================================
 * Group 9A: Emergency Warning System (EWS)
 * EN 50067 S.3.1.5.13, Figure 29.
 *
 * Block B: [gt4..gt0=10010][B0=0][TP][PTY4..PTY0][b_lo3..b_lo0]
 *   -- b_lo (B[3:0]) = 4 country-defined bits
 * Block C: data_c (16 bits, country-defined)
 * Block D: data_d (16 bits, country-defined)
 * Total EWS payload: 36 bits (B[3:0] + C + D).
 *
 * "Format and application of these EWS message bits may be
 *  assigned unilaterally by each country." (EN 50067 Fig 29 note)
 *
 * 9B is an ODA group (handled by the ODA eligibility mechanism).
 * ============================================================ */
static void rds_build_group_9a(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2;

	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);

	/* Block B: Group 9A + TP + PTY + B[3:0] (country-defined) */
	b2 = (RDS_GROUP_9A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp  << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     (rds->ews_9a_b_lo & 0x0F);
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);

	/* Block C: country-defined EWS data (16 bits) */
	blocks[2] = rds_build_block(rds->ews_9a_data_c, RDS_OFFSET_C);

	/* Block D: country-defined EWS data (16 bits) */
	blocks[3] = rds_build_block(rds->ews_9a_data_d, RDS_OFFSET_D);

	rds_group_pack(blocks, group, 0);

	if (rds->verbose)
		LOGP(DRADIO, LOGL_INFO,
		     "RDS TX 9A EWS: b_lo=0x%X c=0x%04X d=0x%04X\n",
		     rds->ews_9a_b_lo, rds->ews_9a_data_c, rds->ews_9a_data_d);
}

/* Group 9A EWS TX setters/getters */
void rds_enc_set_ews_9a(rds_encoder_t *rds, uint8_t b_lo,
                        uint16_t data_c, uint16_t data_d)
{
	if (!rds) return;
	rds->ews_9a_b_lo   = b_lo & 0x0F;
	rds->ews_9a_data_c = data_c;
	rds->ews_9a_data_d = data_d;
	rds->ews_9a_active = 1;
	rds_enc_scheduler_update(rds);
	LOGP(DRADIO, LOGL_INFO,
	     "RDS: EWS 9A set: b_lo=0x%X c=0x%04X d=0x%04X\n",
	     rds->ews_9a_b_lo, data_c, data_d);
}

void rds_enc_clear_ews_9a(rds_encoder_t *rds)
{
	if (!rds) return;
	if (rds->ews_9a_active) {
		rds->ews_9a_active = 0;
		rds_enc_scheduler_update(rds);
		LOGP(DRADIO, LOGL_INFO, "RDS: EWS 9A cleared\n");
	}
}

int rds_enc_get_ews_9a_active(const rds_encoder_t *rds)
{
	return rds ? rds->ews_9a_active : 0;
}

/* Group 9A EWS RX getter */
uint8_t rds_dec_get_ews_9a(const rds_decoder_t *rds,
                            uint8_t *b_lo, uint16_t *data_c, uint16_t *data_d)
{
	if (!rds) return 0;
	if (b_lo)   *b_lo   = rds->ews_9a_b_lo;
	if (data_c) *data_c = rds->ews_9a_data_c;
	if (data_d) *data_d = rds->ews_9a_data_d;
	return rds->ews_9a_status;
}

/* TDC state queries */
int rds_enc_tdc_get_active(const rds_encoder_t *rds, int channel)
{
	if (!rds || channel < 0 || channel >= RDS_TDC_MAX_CHANNELS) return 0;
	return rds->tdc_ch[channel].len > 0 ? 1 : 0;
}
int rds_enc_tdc_get_pending(const rds_encoder_t *rds, int channel)
{
	if (!rds || channel < 0 || channel >= RDS_TDC_MAX_CHANNELS) return 0;
	return rds->tdc_ch[channel].len;
}

/* Long PS state queries */
int rds_enc_get_long_ps_active(const rds_encoder_t *rds)
{
	return rds ? rds->long_ps_active : 0;
}
int rds_dec_get_long_ps_complete(const rds_decoder_t *rds)
{
	return rds ? (rds->long_ps_segments == 0xFF) : 0;
}

/* ============================================================
 * TMC event list (optional table read at start)
 * A text file like docs/rds/tmc_events.csv: one event per line, the
 * fields separated by semicolons, the first line naming the columns.
 * The first column is the event code, the second its description.
 * The columns named N (nature) and T (duration type) of ISO 14819-2
 * tell how a duration code of the event is read.
 * ============================================================ */
#define TMC_EVENT_TABLE_SIZE 2048
#define TMC_EVENT_FIELDS     12
static char *tmc_event_table[TMC_EVENT_TABLE_SIZE]; /* NULL until loaded */
static char  tmc_event_nature[TMC_EVENT_TABLE_SIZE]; /* 'F' forecast, 'S' silent, 0 information */
static char  tmc_event_dtype[TMC_EVENT_TABLE_SIZE];  /* 'D' dynamic, 'L' longer lasting, 'd' and 'l' the same in brackets (duration not presented), 0 none */
static int   tmc_events_loaded = 0;

/* splits a line of the event list at the semicolons; returns the number of fields */
static int rds_tmc_split_fields(char *line, char *field[TMC_EVENT_FIELDS])
{
	int n = 0;
	char *p = line;

	p[strcspn(p, "\r\n")] = '\0';
	while (n < TMC_EVENT_FIELDS) {
		field[n++] = p;
		p = strchr(p, ';');
		if (!p)
			break;
		*p++ = '\0';
	}
	return n;
}

int rds_tmc_load_events(const char *csv_path)
{
	FILE *f = fopen(csv_path, "r");
	if (!f) {
		LOGP(DRADIO, LOGL_ERROR, "RDS TMC: cannot open event table '%s'\n", csv_path);
		return -1;
	}
	rds_tmc_unload_events(); /* free any previous table */

	char line[512];
	char *field[TMC_EVENT_FIELDS];
	int  loaded = 0;
	int  lineno = 0;
	int  col_nature = -1, col_dtype = -1;

	while (fgets(line, sizeof(line), f)) {
		int n = rds_tmc_split_fields(line, field);

		lineno++;
		if (lineno == 1) {
			for (int i = 2; i < n; i++) {
				if (!strcmp(field[i], "N"))
					col_nature = i;
				if (!strcmp(field[i], "T"))
					col_dtype = i;
			}
			continue;
		}
		if (n < 2) continue;

		int code = atoi(field[0]);
		if (code <= 0 || code >= TMC_EVENT_TABLE_SIZE) continue;
		if (!*field[1]) continue;

		free(tmc_event_table[code]);
		tmc_event_table[code] = strdup(field[1]);
		if (tmc_event_table[code]) loaded++;
		tmc_event_nature[code] = (col_nature >= 0 && col_nature < n) ? field[col_nature][0] : 0;
		tmc_event_dtype[code] = 0;
		if (col_dtype >= 0 && col_dtype < n) {
			const char *t = field[col_dtype];

			if (t[0] == 'D' || t[0] == 'L')
				tmc_event_dtype[code] = t[0];
			else if (t[0] == '(' && (t[1] == 'D' || t[1] == 'L'))
				tmc_event_dtype[code] = (char)(t[1] + ('a' - 'A'));
		}
	}

	fclose(f);
	tmc_events_loaded = 1;
	LOGP(DRADIO, LOGL_INFO, "RDS TMC: loaded %d event descriptions from '%s'\n",
	     loaded, csv_path);
	return loaded;
}

const char *rds_tmc_event_desc(uint16_t code)
{
	if (!tmc_events_loaded || code >= TMC_EVENT_TABLE_SIZE) return NULL;
	return tmc_event_table[code]; /* may be NULL if not in table */
}

void rds_tmc_unload_events(void)
{
	for (int i = 0; i < TMC_EVENT_TABLE_SIZE; i++) {
		free(tmc_event_table[i]);
		tmc_event_table[i] = NULL;
		tmc_event_nature[i] = 0;
		tmc_event_dtype[i] = 0;
	}
	tmc_events_loaded = 0;
}

/* meaning of a duration code for an event (ISO 14819-1 5.3.5): the event list gives the event's
 * nature and duration type; swap_type and swap_spoken are the control codes 3 and 4 of a message.
 * Returns NULL when no duration is presented for the event or the event list is not loaded. */
static const char *rds_tmc_duration_text(uint16_t event, int code, int swap_type, int swap_spoken)
{
	static const char * const dynamic_information[8] = {
		"no explicit duration", "for at least the next 15 minutes",
		"for at least the next 30 minutes", "for at least the next 1 hour",
		"for at least the next 2 hours", "for at least the next 3 hours",
		"for at least the next 4 hours", "for the rest of the day"
	};
	static const char * const dynamic_forecast[8] = {
		"no explicit start time", "within the next 15 minutes",
		"within the next 30 minutes", "within the next 1 hour",
		"within the next 2 hours", "within the next 3 hours",
		"within the next 4 hours", "later today"
	};
	static const char * const longer_information[8] = {
		"no explicit duration", "for the next few hours",
		"for the rest of the day", "until tomorrow evening",
		"for the rest of the week", "until the end of next week",
		"until the end of the month", "for a long period"
	};
	static const char * const longer_forecast[8] = {
		"no explicit time horizon", "within the next few hours",
		"later today", "tomorrow", "the day after tomorrow",
		"this weekend", "later this week", "next week"
	};
	char type, nature;
	int presented, dynamic;

	if (!tmc_events_loaded || event >= TMC_EVENT_TABLE_SIZE)
		return NULL;
	type = tmc_event_dtype[event];
	nature = tmc_event_nature[event];
	if (!type || nature == 'S')
		return NULL;
	presented = (type == 'D' || type == 'L');
	if (swap_spoken)
		presented = !presented;
	if (!presented)
		return NULL;
	dynamic = (type == 'D' || type == 'd');
	if (swap_type)
		dynamic = !dynamic;
	if (nature == 'F')
		return dynamic ? dynamic_forecast[code & 7] : longer_forecast[code & 7];
	return dynamic ? dynamic_information[code & 7] : longer_information[code & 7];
}

/* ============================================================
 * TMC Location Table lookup (ISO 14819-3 LCL, read-only)
 *
 * Loader reads a standard LCL directory (NAMES.DAT + ROADS.DAT),
 * or a plain two-column CSV file (LCD;Name).
 *
 * Standard LCL format (semicolon-delimited, header row):
 *   NAMES.DAT:   NID;NAME;...
 *   ROADS.DAT:   LCD;ROADNUMBER;RNID;...
 *
 * Road name lookup: LCD -> ROADS.DAT (roadnumber + rnid) ->
 *   NAMES.DAT[rnid] -> "ROADNUMBER - road_name"
 *
 * Plain CSV format (auto-detected when no ROADS.DAT columns):
 *   LCD;Name   (no header required, or "Code;Name" header)
 *
 * The exchange files and their columns: ISO 14819-3 annex C.
 * ============================================================ */

/* LCD codes are 16-bit (0..65535). Sparse table: NULL = not loaded. */
#define TMC_LOC_TABLE_SIZE 65536

static char *tmc_loc_table[TMC_LOC_TABLE_SIZE]; /* NULL until loaded */
static int   tmc_locs_loaded = 0;

/* Internal: load NAMES.DAT into a temporary NID->name map.
 * names[] must be TMC_LOC_TABLE_SIZE entries, caller frees. */
static int tmc_load_names(const char *path, char **names)
{
	FILE *f = fopen(path, "r");
	if (!f) return -1;

	char line[1024];
	int  loaded = 0;
	int  col_nid = 0, col_name = 1;  /* defaults for simple NID;NAME format */
	int  lineno  = 0;

	while (fgets(line, sizeof(line), f)) {
		lineno++;

		/* Strip UTF-8 BOM (EF BB BF) on first line */
		char *p = line;
		if (lineno == 1 && (unsigned char)p[0] == 0xEF &&
		    (unsigned char)p[1] == 0xBB && (unsigned char)p[2] == 0xBF)
			p += 3;

		/* Parse header row: discover NID and NAME column positions */
		if (lineno == 1) {
			int col = 0;
			char *h = p;
			while (*h) {
				char *token = h;
				while (*h && *h != ';' && *h != '\n' && *h != '\r') h++;
				char sep = *h;
				*h = '\0';
				if (strcmp(token, "NID") == 0)  col_nid  = col;
				if (strcmp(token, "NAME") == 0) col_name = col;
				if (!sep || sep == '\n' || sep == '\r') break;
				h++;
				col++;
			}
			continue;
		}

		/* Data row: extract NID and NAME by column index */
		char *fields[32];
		int   nfields = 0;
		char *q = p;
		fields[nfields++] = q;
		while (*q && nfields < 32) {
			if (*q == ';') {
				*q = '\0';
				fields[nfields++] = q + 1;
			} else if (*q == '\n' || *q == '\r') {
				*q = '\0';
				break;
			}
			q++;
		}
		if (nfields <= col_nid || nfields <= col_name) continue;

		int nid = atoi(fields[col_nid]);
		const char *name = fields[col_name];
		/* Skip trailing whitespace from name */
		char name_buf[256];
		int  nlen = 0;
		while (*name && *name != '\n' && *name != '\r' && nlen < 255)
			name_buf[nlen++] = *name++;
		name_buf[nlen] = '\0';

		if (nid <= 0 || nid >= TMC_LOC_TABLE_SIZE) continue;
		if (!name_buf[0]) continue;

		free(names[nid]);
		names[nid] = strdup(name_buf);
		if (names[nid]) loaded++;
	}

	fclose(f);
	return loaded;
}

int rds_tmc_load_locations(const char *lcl_dir_or_csv)
{
	if (!lcl_dir_or_csv || !*lcl_dir_or_csv) return -1;

	rds_tmc_unload_locations();

	/* Detect mode: if ROADS.DAT exists inside the path, treat as an LCL
	 * directory (ISO 14819-3 LTEF format); otherwise treat as a flat
	 * LCD;Name CSV. The LCL loader is header-driven and handles any column
	 * order plus UTF-8 BOM (as produced by BASt LCL 22.0 and other national
	 * tables). */
	char roads_path[512], names_path[512];
	snprintf(roads_path, sizeof(roads_path), "%s/ROADS.DAT", lcl_dir_or_csv);
	snprintf(names_path, sizeof(names_path), "%s/NAMES.DAT", lcl_dir_or_csv);

	FILE *roads_f = fopen(roads_path, "r");

	if (!roads_f) {
		/* Plain LCD;Name CSV (single file).
		 * First line may be a "LCD;Name" header (skipped) or a data row. */
		FILE *f = fopen(lcl_dir_or_csv, "r");
		if (!f) {
			LOGP(DRADIO, LOGL_ERROR,
			     "RDS TMC: cannot open location table '%s'\n",
			     lcl_dir_or_csv);
			return -1;
		}

		char line[512];
		int  loaded = 0, lineno = 0;

		while (fgets(line, sizeof(line), f)) {
			lineno++;
			char *p = line;
			/* Strip UTF-8 BOM */
			if (lineno == 1 && (unsigned char)p[0] == 0xEF &&
			    (unsigned char)p[1] == 0xBB && (unsigned char)p[2] == 0xBF)
				p += 3;

			char *lcd_s = p;
			while (*p && *p != ';') p++;
			if (!*p) continue;
			*p++ = '\0';

			/* Skip non-numeric header */
			if (!(*lcd_s >= '0' && *lcd_s <= '9')) continue;

			char *name_s = p;
			while (*p && *p != ';' && *p != '\n' && *p != '\r') p++;
			*p = '\0';

			int lcd = atoi(lcd_s);
			if (lcd <= 0 || lcd >= TMC_LOC_TABLE_SIZE) continue;
			if (!*name_s) continue;

			free(tmc_loc_table[lcd]);
			tmc_loc_table[lcd] = strdup(name_s);
			if (tmc_loc_table[lcd]) loaded++;
		}

		fclose(f);
		tmc_locs_loaded = 1;
		LOGP(DRADIO, LOGL_INFO,
		     "RDS TMC: loaded %d location entries from '%s'\n",
		     loaded, lcl_dir_or_csv);
		return loaded;
	}

	/* Standard LCL directory (NAMES.DAT + ROADS.DAT).
	 * Header-driven: discovers column positions from the header row.
	 * Handles real national LCL files from BASt, Highways England, etc.
	 * Format (from BASt LCL 22.0, ISO 14819-3 LTEF):
	 *   NAMES.DAT: CID;LID;NID;NAME;NCOMMENT;OFFICIALNAME
	 *   ROADS.DAT: CID;TABCD;LCD;CLASS;TCD;STCD;ROADNUMBER;RNID;... */
	char **names = calloc(TMC_LOC_TABLE_SIZE, sizeof(char *));
	if (!names) { fclose(roads_f); return -1; }

	tmc_load_names(names_path, names);

	/* Parse ROADS.DAT: header-driven column discovery */
	char line[1024];
	int  loaded = 0, lineno = 0;
	int  col_lcd = 2, col_roadnum = 6, col_rnid = 7; /* BASt LCL22 defaults */

	while (fgets(line, sizeof(line), roads_f)) {
		lineno++;

		char *p = line;
		/* Strip UTF-8 BOM */
		if (lineno == 1 && (unsigned char)p[0] == 0xEF &&
		    (unsigned char)p[1] == 0xBB && (unsigned char)p[2] == 0xBF)
			p += 3;

		if (lineno == 1) {
			/* Discover LCD, ROADNUMBER, RNID column indices from header */
			int col = 0;
			char *h = p;
			while (*h) {
				char *token = h;
				while (*h && *h != ';' && *h != '\n' && *h != '\r') h++;
				char sep = *h;
				*h = '\0';
				if (strcmp(token, "LCD") == 0)        col_lcd     = col;
				if (strcmp(token, "ROADNUMBER") == 0) col_roadnum = col;
				if (strcmp(token, "RNID") == 0)       col_rnid    = col;
				if (!sep || sep == '\n' || sep == '\r') break;
				h++;
				col++;
			}
			continue;
		}

		/* Data row: extract fields by column index */
		char *fields[32];
		int   nfields = 0;
		char *q = p;
		fields[nfields++] = q;
		while (*q && nfields < 32) {
			if (*q == ';') {
				*q = '\0';
				fields[nfields++] = q + 1;
			} else if (*q == '\n' || *q == '\r') {
				*q = '\0';
				break;
			}
			q++;
		}
		int need = col_lcd > col_roadnum ? col_lcd : col_roadnum;
		if (col_rnid > need) need = col_rnid;
		if (nfields <= need) continue;

		int lcd  = atoi(fields[col_lcd]);
		const char *roadnum = fields[col_roadnum];
		int rnid = atoi(fields[col_rnid]);
		if (lcd <= 0 || lcd >= TMC_LOC_TABLE_SIZE) continue;

		const char *road_name = (rnid > 0 && rnid < TMC_LOC_TABLE_SIZE)
		                        ? names[rnid] : NULL;

		char buf[256];
		if (*roadnum && road_name)
			snprintf(buf, sizeof(buf), "%s - %s", roadnum, road_name);
		else if (*roadnum)
			snprintf(buf, sizeof(buf), "%s", roadnum);
		else if (road_name)
			snprintf(buf, sizeof(buf), "%s", road_name);
		else
			continue; /* no useful data for this LCD */

		free(tmc_loc_table[lcd]);
		tmc_loc_table[lcd] = strdup(buf);
		if (tmc_loc_table[lcd]) loaded++;
	}

	fclose(roads_f);

	for (int i = 0; i < TMC_LOC_TABLE_SIZE; i++)
		free(names[i]);
	free(names);

	tmc_locs_loaded = 1;
	LOGP(DRADIO, LOGL_INFO,
	     "RDS TMC: loaded %d road locations from LCL directory '%s'\n",
	     loaded, lcl_dir_or_csv);
	return loaded;
}

const char *rds_tmc_location_desc(uint16_t lcd)
{
	if (!tmc_locs_loaded || lcd == 0) return NULL;
	return tmc_loc_table[lcd]; /* may be NULL if not in table */
}

void rds_tmc_unload_locations(void)
{
	for (int i = 0; i < TMC_LOC_TABLE_SIZE; i++) {
		free(tmc_loc_table[i]);
		tmc_loc_table[i] = NULL;
	}
	tmc_locs_loaded = 0;
}

/* ============================================================
 * Group 15A: Long PS name (IEC 62106-2 6.8, figure 15)
 *
 * 8 segments (3-bit addr in B[2:0]); each segment = 4 bytes of UTF-8 text:
 *   Block C (offset C): bytes[seg*4+0] and bytes[seg*4+1]
 *   Block D (offset D): bytes[seg*4+2] and bytes[seg*4+3]
 * Group type code 11110 (15, version A). No B0=1, so block C uses
 * offset C (not C').
 *
 * NOTE (NRSC-4-B): not compatible with pre-2008 RBDS receivers.
 * ============================================================ */
static void rds_build_group_15a(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2;
	int seg = rds->long_ps_segment & 0x07;
	int pos = seg * 4;

	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);

	/* Block B: 15A + TP + PTY + segment (b2:0) */
	b2 = (RDS_GROUP_15A << RDS_B2_GROUP_SHIFT) |
	     (rds->tp  << RDS_B2_TP_BIT)           |
	     (rds->pty << RDS_B2_PTY_SHIFT)         |
	     (seg & 0x07);
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);

	/* Block C (offset C): chars[pos] and chars[pos+1] */
	blocks[2] = rds_build_block(
		((uint16_t)(uint8_t)rds->long_ps[pos]   << 8) |
		 (uint8_t)rds->long_ps[pos + 1], RDS_OFFSET_C);

	/* Block D (offset D): chars[pos+2] and chars[pos+3] */
	blocks[3] = rds_build_block(
		((uint16_t)(uint8_t)rds->long_ps[pos + 2] << 8) |
		 (uint8_t)rds->long_ps[pos + 3], RDS_OFFSET_D);

	rds_group_pack(blocks, group, 0);

	rds->long_ps_segment = (seg + 1) & 0x07;

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG,
		     "RDS TX 15A: Long PS seg=%d \"%c%c%c%c\"\n",
		     seg,
		     rds->long_ps[pos]   >= 0x20 ? rds->long_ps[pos]   : '.',
		     rds->long_ps[pos+1] >= 0x20 ? rds->long_ps[pos+1] : '.',
		     rds->long_ps[pos+2] >= 0x20 ? rds->long_ps[pos+2] : '.',
		     rds->long_ps[pos+3] >= 0x20 ? rds->long_ps[pos+3] : '.');
}

/* Long PS encoder API */
void rds_enc_set_long_ps(rds_encoder_t *rds, const char *text)
{
	if (!rds || !text) return;
	memset(rds->long_ps, ' ', RDS_LONG_PS_LEN);
	rds->long_ps[RDS_LONG_PS_LEN] = '\0';
	size_t len = strlen(text);
	if (len > RDS_LONG_PS_LEN) len = RDS_LONG_PS_LEN;
	memcpy(rds->long_ps, text, len);
	rds->long_ps_segment = 0;
	rds->long_ps_active  = 1;
}
void rds_enc_clear_long_ps(rds_encoder_t *rds)
{
	if (rds) rds->long_ps_active = 0;
}

/* Long PS decoder API */
void rds_dec_get_long_ps(const rds_decoder_t *rds, char *text, size_t max_len)
{
	if (!rds || !text || max_len == 0) return;
	size_t n = (max_len - 1 < RDS_LONG_PS_LEN) ? max_len - 1 : RDS_LONG_PS_LEN;
	memcpy(text, rds->long_ps, n);
	text[n] = '\0';
}
/* ============================================================
 * Group 6: In-House applications (IH)
 * EN 50067 S.3.1.5.9, Figure 24 (6A and 6B), S.3.2.5.
 * Content is entirely operator-defined; the standard only defines
 * the bit allocation. Consumer receivers should ignore IH groups.
 *
 * 6A: Block B b4..b0 = IH bits; Block C = 16-bit IH data (offset C); Block D = 16-bit IH data.
 * 6B: Block B b4..b0 = IH bits; Block C = PI repeat (offset C'); Block D = 16-bit IH data.
 * ============================================================ */
static void rds_build_group_6(rds_encoder_t *rds, uint8_t *group)
{
	uint32_t blocks[4] = {0};
	uint16_t b2;
	int is_6b = rds->ih.use_6b;

	blocks[0] = rds_build_block(rds->pi, RDS_OFFSET_A);
	b2 = ((is_6b ? RDS_GROUP_6B : RDS_GROUP_6A) << RDS_B2_GROUP_SHIFT) |
	     (rds->tp << RDS_B2_TP_BIT) |
	     (rds->pty << RDS_B2_PTY_SHIFT) |
	     (rds->ih.b_payload & 0x1F);
	blocks[1] = rds_build_block(b2, RDS_OFFSET_B);

	if (is_6b) {
		/* 6B: Block C = PI repeat (offset C') */
		blocks[2] = rds_build_block(rds->pi, RDS_OFFSET_Cp);
	} else {
		/* 6A: Block C = 16-bit IH data (offset C) */
		blocks[2] = rds_build_block(rds->ih.c_data, RDS_OFFSET_C);
	}
	blocks[3] = rds_build_block(rds->ih.d_data, RDS_OFFSET_D);
	rds_group_pack(blocks, group, 0);
}

/* IH encoder API */
void rds_enc_ih_set_6a(rds_encoder_t *rds, uint8_t b_payload, uint16_t c_data, uint16_t d_data)
{
	if (!rds) return;
	rds->ih.b_payload = b_payload & 0x1F;
	rds->ih.c_data    = c_data;
	rds->ih.d_data    = d_data;
	rds->ih.use_6b    = 0;
	rds->ih.active    = 1;
}
void rds_enc_ih_set_6b(rds_encoder_t *rds, uint8_t b_payload, uint16_t d_data)
{
	if (!rds) return;
	rds->ih.b_payload = b_payload & 0x1F;
	rds->ih.d_data    = d_data;
	rds->ih.use_6b    = 1;
	rds->ih.active    = 1;
}
void rds_enc_ih_clear(rds_encoder_t *rds)
{
	if (rds) rds->ih.active = 0;
}

void rds_enc_set_rt(rds_encoder_t *rds, const char *rt)
{
	if (!rt) return;
	
	/* Validate input text and warn about unencodable characters */
	rds_validate_text(rt, "RadioText");
	
	/* Clear buffer with 0x0D (carriage return) per EN 50067:
	 * "each message should be ended by the code 0D (Hex) - carriage
	 * return - if the current message requires less than 16 segment
	 * addresses." */
	memset(rds->rt, '\r', 64);
	
	/* Convert UTF-8 to RDS encoding */
	int warn = 0;
	int len = rds_encode_text(rt, (uint8_t *)rds->rt, 64, &warn);
	
	/* Positions from len onwards remain as 0x0D from memset above */
	rds->rt[64] = '\0';
	
	/* Toggle A/B flag to trigger receivers to clear display
	 * EN 50067: "If the receiver detects a change in the flag...
	 * then the whole RadioText display should be cleared" */
	uint8_t old_ab = rds->rt_ab;
	rds->rt_ab = !rds->rt_ab;
	rds->rt_segment = 0;
	rds->rt_complete_count = 0;
	
	/* Warn if RT is shorter than the full group capacity or contains an
	 * embedded 0x0D -- both cause early termination per EN 50067. */
	int full_len = rds->use_2b ? 32 : 64;
	int cr_pos = -1;
	for (int i = 0; i < len; i++) {
		if (rds->rt[i] == '\r') { cr_pos = i; break; }
	}
	if (len < full_len || cr_pos >= 0) {
		char cr_info[48] = "";
		if (cr_pos >= 0)
			snprintf(cr_info, sizeof(cr_info), ", has 0x0D at position %d", cr_pos);
		LOGP(DRADIO, LOGL_NOTICE, "RDS: RadioText is %d/%d chars (%s)%s, "
		     "space-pad to full length for better receiver compatibility\n",
		     len, full_len, rds->use_2b ? "2B" : "2A", cr_info);
	}

	/* Log RT change with new A/B flag */
	LOGP(DRADIO, LOGL_INFO, "RDS: RadioText set (%d chars), A/B flag toggled %c->%c\n",
	     len, old_ab ? 'B' : 'A', rds->rt_ab ? 'B' : 'A');
	if (rds->debug) {
		char rt_display[257];
		rds_text_to_display((uint8_t *)rds->rt, 64, rt_display, sizeof(rt_display));
		LOGP(DRADIO, LOGL_DEBUG, "RDS: RT content: \"%s\"\n", rt_display);
	}
	
	/* Update scheduler sequence (RT presence may have changed) */
	rds_enc_scheduler_update(rds);
}

void rds_enc_clear_rt(rds_encoder_t *rds)
{
	/* Set RT to 64 x 0x0D (carriage return) per EN 50067 */
	memset(rds->rt, '\r', 64);
	rds->rt[64] = '\0';
	rds->rt_segment = 0;
	
	/* Update scheduler (RT presence may have changed) */
	rds_enc_scheduler_update(rds);
	
	LOGP(DRADIO, LOGL_INFO, "RDS: RadioText cleared\n");
}

void rds_enc_get_rt(const rds_encoder_t *rds, char *rt, size_t len)
{
	if (!rt || len == 0) return;
	
	size_t copy_len = (len - 1 < 64) ? len - 1 : 64;
	memcpy(rt, rds->rt, copy_len);
	rt[copy_len] = '\0';
}

uint8_t rds_enc_get_rt_ab(const rds_encoder_t *rds)
{
	return rds->rt_ab;
}

void rds_enc_set_ta(rds_encoder_t *rds, int ta)
{
	rds->ta = ta ? 1 : 0;
}

int rds_enc_get_ta(const rds_encoder_t *rds)
{
	return rds->ta;
}

/* ============================================================
 * Dynamic RDS Configuration API - Phase 1: Core Fields
 * ============================================================ */

void rds_enc_set_pi(rds_encoder_t *rds, uint16_t pi)
{
	uint16_t old_pi = rds->pi;
	rds->pi = pi;
	
	if (old_pi != pi) {
		LOGP(DRADIO, LOGL_INFO, "RDS: PI set to 0x%04X\n", pi);
	}
}

uint16_t rds_enc_get_pi(const rds_encoder_t *rds)
{
	return rds->pi;
}

void rds_enc_set_ps(rds_encoder_t *rds, const char *ps)
{
	if (!ps) return;
	
	/* Validate input text and warn about unencodable characters */
	rds_validate_text(ps, "PS");
	
	/* Clear buffer with spaces */
	memset(rds->ps, ' ', 8);
	rds->ps[8] = '\0';
	
	/* Convert UTF-8 to RDS encoding */
	int warn = 0;
	rds_encode_text(ps, (uint8_t *)rds->ps, 8, &warn);
	memcpy(rds->ps_dyn_static_ps, rds->ps, sizeof(rds->ps_dyn_static_ps));
	
	/* Reset PS segment for fresh transmission */
	rds->ps_segment = 0;
	
	/* Convert RDS-encoded PS to Unicode for logging */
	char ps_display[33];  /* 8 chars * 4 bytes UTF-8 max + 1 */
	rds_text_to_display((uint8_t *)rds->ps, 8, ps_display, sizeof(ps_display));
	LOGP(DRADIO, LOGL_INFO, "RDS: PS set to \"%s\"\n", ps_display);
}

void rds_enc_clear_ps(rds_encoder_t *rds)
{
	memset(rds->ps, ' ', 8);
	rds->ps[8] = '\0';
	memcpy(rds->ps_dyn_static_ps, rds->ps, sizeof(rds->ps_dyn_static_ps));
	rds->ps_segment = 0;
	
	LOGP(DRADIO, LOGL_INFO, "RDS: PS cleared\n");
}

void rds_enc_get_ps(const rds_encoder_t *rds, char *ps, size_t len)
{
	if (!ps || len == 0) return;
	
	size_t copy_len = (len - 1 < 8) ? len - 1 : 8;
	memcpy(ps, rds->ps, copy_len);
	ps[copy_len] = '\0';
}

/* ============================================================
 * Dynamic PS (Scrolling Programme Service Name) Implementation
 * ============================================================
 *
 * ARCHITECTURE:
 *   Dynamic PS works by hooking into the Group 0A/0B builder.
 *   Each time a complete PS cycle finishes (all 4 segments 0-3
 *   transmitted), we increment ps_dyn_ps_cycles. When the cycle
 *   count reaches ps_dyn_repeat, we advance the scroll position
 *   and load the next 8-character window into rds->ps[].
 *
 *   The advance is triggered from rds_build_group_0a/0b when
 *   ps_segment wraps from 3 back to 0 (a full cycle completed).
 *
 * TIMING ANALYSIS:
 *   RDS data rate: 1187.5 bps
 *   Group size: 104 bits -> ~11.4 groups/second
 *   Group 0 allocation: ~50% of groups -> ~5.7 Group 0/sec
 *   Full PS cycle: 4 Group 0 -> ~0.7 seconds
 *
 *   With repeat=1: advance every ~0.7s (FAST - flicker risk)
 *   With repeat=3: advance every ~2.1s (NORMAL - recommended)
 *   With repeat=5: advance every ~3.5s (SAFE - all receivers)
 *
 *   Full message cycle time = steps * repeat * 0.7s
 *   Example: 20-char message in SCROLL mode:
 *     Steps = 20 + 8 - 1 = 27 (with padding)
 *     At repeat=3: 27 * 2.1s = ~57s full cycle
 *
 * RECEIVER COMPATIBILITY NOTES:
 *   - Early Philips/Blaupunkt tuners have PS stability timers
 *     of 1-2 seconds. They require at least 2 identical PS
 *     decodes before updating the display.
 *   - Automotive receivers often have PS debounce filters that
 *     ignore rapid PS changes.
 *   - Some car radios cache the first stable PS and only update
 *     after signal loss/reacquisition.
 *   - Using repeat >= 3 ensures compatibility with these receivers.
 *   - Trailing spaces (instead of wraparound jumps) reduce the
 *     visual jarring effect on displays.
 * ============================================================ */

/**
 * Internal: Load the current scroll window into rds->ps[].
 * Called when the scroll position changes.
 */
static void rds_dps_load_current_window(rds_encoder_t *rds)
{
	/* Clear PS buffer with spaces */
	memset(rds->ps, ' ', 8);
	rds->ps[8] = '\0';
	
	switch (rds->ps_dyn_mode) {
	case RDS_DPS_SCROLL: {
		/*
		 * Window shift mode: extract 8 characters starting at scroll_pos
		 * from the padded text buffer.
		 *
		 * The text is pre-padded with leading and trailing spaces so that
		 * the message smoothly enters and exits the 8-char display:
		 *
		 *   Padded: "        NOW PLAYING        "
		 *   pos=0:  "        "  (all spaces)
		 *   pos=1:  "       N"
		 *   pos=8:  "NOW PLAY"
		 *   pos=9:  "OW PLAYI"
		 *   ...
		 *   pos=N:  "        "  (all spaces, end)
		 */
		int pos = rds->ps_dyn_scroll_pos;
		for (int i = 0; i < 8; i++) {
			int src_idx = pos + i;
			if (src_idx >= 0 && src_idx < rds->ps_dyn_text_len)
				rds->ps[i] = rds->ps_dyn_text[src_idx];
			else
				rds->ps[i] = ' ';
		}
		break;
	}
	case RDS_DPS_WORD:
		/*
		 * Word-step mode: load the pre-computed word page at current index.
		 * Each page is an 8-char window aligned to word boundaries.
		 */
		if (rds->ps_dyn_word_index < rds->ps_dyn_word_count) {
			int offset = rds->ps_dyn_word_offsets[rds->ps_dyn_word_index];
			int next = (rds->ps_dyn_word_index + 1 < rds->ps_dyn_word_count)
				 ? rds->ps_dyn_word_offsets[rds->ps_dyn_word_index + 1] : rds->ps_dyn_text_len;
			for (int i = 0; i < 8; i++) {
				int src_idx = offset + i;
				if (src_idx >= 0 && src_idx < next)
					rds->ps[i] = rds->ps_dyn_text[src_idx];
				else
					rds->ps[i] = ' ';
			}
		}
		break;
		
	case RDS_DPS_PAGE:
		/*
		 * Page mode: load the pre-split page at current index.
		 * Pages were split on '|' delimiter during setup.
		 */
		if (rds->ps_dyn_page_index < rds->ps_dyn_page_count) {
			memcpy(rds->ps, rds->ps_dyn_pages[rds->ps_dyn_page_index], 8);
		}
		break;
	}
	
	rds->ps[8] = '\0';
	
	if (rds->debug) {
		char ps_display[33];
		rds_text_to_display((uint8_t *)rds->ps, 8, ps_display, sizeof(ps_display));
		LOGP(DRADIO, LOGL_DEBUG, "RDS DPS: Window [%d] = \"%s\"\n",
		     rds->ps_dyn_scroll_pos, ps_display);
	}
}

/**
 * Internal: Advance the dynamic PS to the next scroll position.
 * Called when enough PS cycles have been transmitted.
 */
static void rds_dps_advance(rds_encoder_t *rds)
{
	switch (rds->ps_dyn_mode) {
	case RDS_DPS_SCROLL:
		rds->ps_dyn_scroll_pos++;
		/* Wrap around when we've scrolled past the padded text */
		if (rds->ps_dyn_scroll_pos >= rds->ps_dyn_text_len - 7) {
			rds->ps_dyn_scroll_pos = 0;
		}
		break;
		
	case RDS_DPS_WORD:
		rds->ps_dyn_word_index++;
		if (rds->ps_dyn_word_index >= rds->ps_dyn_word_count) {
			rds->ps_dyn_word_index = 0;
		}
		break;
		
	case RDS_DPS_PAGE:
		rds->ps_dyn_page_index++;
		if (rds->ps_dyn_page_index >= rds->ps_dyn_page_count) {
			rds->ps_dyn_page_index = 0;
		}
		break;
	}
	
	rds_dps_load_current_window(rds);
}

/**
 * Internal: Called from rds_build_group_0a/0b when a complete PS cycle
 * finishes (ps_segment wraps from 3 to 0). Manages the repeat counter
 * and triggers scroll advancement when ready.
 *
 * This is the core timing mechanism for dynamic PS. It ensures that
 * each PS value is transmitted the configured number of times before
 * the display advances, giving receivers time to latch the value.
 */
void rds_dps_on_ps_cycle_complete(rds_encoder_t *rds)
{
	if (!rds->ps_dyn_enabled)
		return;
	
	rds->ps_dyn_ps_cycles++;
	
	if (rds->ps_dyn_ps_cycles >= rds->ps_dyn_repeat) {
		rds->ps_dyn_ps_cycles = 0;
		rds_dps_advance(rds);
	}
}

/**
 * Internal: Compute word boundaries for RDS_DPS_WORD mode.
 *
 * Splits the text into 8-character pages aligned to word boundaries.
 * Words that don't fit in the remaining space of a page start a new page.
 * Short pages are right-padded with spaces.
 *
 * Example: "NOW PLAYING SONG" ->
 *   Page 0: "NOW     " (offset 0, "NOW" + padding)
 *   Page 1: "PLAYING " (offset 4, "PLAYING" + padding)
 *   Page 2: "SONG    " (offset 12, "SONG" + padding)
 */
static void rds_dps_compute_word_pages(rds_encoder_t *rds)
{
	const char *text = rds->ps_dyn_text;
	int len = rds->ps_dyn_text_len;
	int pos = 0;
	
	rds->ps_dyn_word_count = 0;
	
	/* Skip leading spaces */
	while (pos < len && text[pos] == ' ')
		pos++;
	
	while (pos < len && rds->ps_dyn_word_count < 32) {
		/* Record this word page starting position */
		rds->ps_dyn_word_offsets[rds->ps_dyn_word_count] = pos;
		rds->ps_dyn_word_count++;
		
		/* Find how much text fits in 8 characters from this position.
		 * Try to break at a word boundary. */
		int end = pos + 8;
		if (end >= len) {
			/* Remaining text fits in one page */
			break;
		}
		
		/* Find the last space within the 8-char window or right after it to break at */
		int break_pos = -1;
		for (int i = end; i > pos; i--) {
			if (text[i] == ' ') {
				break_pos = i;
				break;
			}
		}
		
		if (break_pos > pos) {
			/* Break at word boundary, skip spaces */
			pos = break_pos;
			while (pos < len && text[pos] == ' ')
				pos++;
		} else {
			/* No space found - hard break at 8 chars */
			pos = end;
		}
	}
	
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS DPS WORD: Computed %d word pages\n",
		     rds->ps_dyn_word_count);
}

/**
 * Internal: Split text on configurable delimiter for RDS_DPS_PAGE mode.
 * Each segment is trimmed/padded to exactly 8 characters.
 * Uses rds->ps_dyn_delimiter (set by rds_enc_set_dynamic_ps before calling).
 */
static void rds_dps_split_pages(rds_encoder_t *rds, const char *text)
{
	char buf[256];
	strncpy(buf, text, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';
	
	rds->ps_dyn_page_count = 0;
	
	char delim_str[2] = { rds->ps_dyn_delimiter ? rds->ps_dyn_delimiter : '|', '\0' };
	char *saveptr = NULL;
	char *token = strtok_r(buf, delim_str, &saveptr);
	
	while (token && rds->ps_dyn_page_count < 32) {
		/* Trim leading spaces */
		while (*token == ' ')
			token++;
		
		/* Pad/truncate to 8 chars */
		memset(rds->ps_dyn_pages[rds->ps_dyn_page_count], ' ', 8);
		rds->ps_dyn_pages[rds->ps_dyn_page_count][8] = '\0';
		
		int len = strlen(token);
		/* Trim trailing spaces from token */
		while (len > 0 && token[len - 1] == ' ')
			len--;
		if (len > 8) len = 8;
		
		/* Convert to RDS charset */
		int warn = 0;
		rds_encode_text(token, (uint8_t *)rds->ps_dyn_pages[rds->ps_dyn_page_count], 8, &warn);
		
		rds->ps_dyn_page_count++;
		token = strtok_r(NULL, delim_str, &saveptr);
	}
	
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS DPS PAGE: Split into %d pages\n",
		     rds->ps_dyn_page_count);
}

/**
 * Internal: Compute the approximate wall-clock time for one full PS cycle
 * (4 Group 0 transmissions) based on the current scheduler configuration.
 *
 * This examines the actual group_sched_buffer[] to count how many Group 0
 * slots exist per scheduler cycle, then calculates:
 *
 *   groups_per_second = 1187.5 bps / 104 bits = ~11.4 groups/sec
 *   scheduler_cycle_time = group_sched_len / groups_per_second
 *   group0_per_cycle = count of 0A/0B in scheduler
 *   ps_cycles_per_sched_cycle = group0_per_cycle / 4  (4 segments per PS)
 *   ps_cycle_time = scheduler_cycle_time / ps_cycles_per_sched_cycle
 *
 * Returns approximate seconds per one full PS transmission.
 * Falls back to 0.7s if scheduler is empty or has no Group 0.
 */
static double rds_dps_estimate_ps_cycle_time(const rds_encoder_t *rds)
{
	const double groups_per_second = RDS_BITRATE / (double)RDS_GROUP_BITS;  /* ~11.4 */
	
	if (rds->group_sched_len == 0)
		return 4.0 / (groups_per_second * 0.5);  /* Fallback: assume 50% Group 0 */
	
	/* Count Group 0A/0B slots in the scheduler */
	int group0_count = 0;
	for (int i = 0; i < rds->group_sched_len; i++) {
		if (rds->group_sched_buffer[i] == RDS_GROUP_0A ||
		    rds->group_sched_buffer[i] == RDS_GROUP_0B)
			group0_count++;
	}
	
	if (group0_count == 0)
		return 4.0 / (groups_per_second * 0.5);  /* Fallback */
	
	/*
	 * Time for one full scheduler cycle:
	 *   sched_cycle_time = group_sched_len / groups_per_second
	 *
	 * Number of complete PS transmissions per scheduler cycle:
	 *   ps_per_sched = group0_count / 4
	 *
	 * Time per PS transmission:
	 *   ps_time = sched_cycle_time / ps_per_sched
	 *           = (group_sched_len / groups_per_second) / (group0_count / 4)
	 *           = (group_sched_len * 4) / (group0_count * groups_per_second)
	 */
	return (rds->group_sched_len * 4.0) / (group0_count * groups_per_second);
}

/* The notices for a repeat count of 1 or 2 */
static void rds_dps_warn_repeat(rds_encoder_t *rds, int repeat, double ps_cycle_secs, int group0_count, double step_time)
{
	if (repeat == 1) {
		LOGP(DRADIO, LOGL_NOTICE,
		     "RDS DPS: WARNING - repeat=1 is the fastest possible setting!\n"
		     "  Each PS value will be transmitted only ONCE (~%.2fs based on current\n"
		     "  scheduler: %d Group 0 slots out of %d total) before advancing.\n"
		     "  This WILL cause display flicker on many receivers, especially:\n"
		     "    - Early Philips/Blaupunkt tuners (PS stability timer 1-2s)\n"
		     "    - Automotive head units with PS debounce filters\n"
		     "    - Receivers that require 2 identical PS decodes before display update\n"
		     "  Recommended settings:\n"
		     "    repeat=3 (~%.1fs/step) - compatible with most receivers\n"
		     "    repeat=5 (~%.1fs/step) - safe for all known receivers\n",
		     ps_cycle_secs, group0_count, rds->group_sched_len,
		     3 * ps_cycle_secs, 5 * ps_cycle_secs);
	} else if (repeat == 2) {
		LOGP(DRADIO, LOGL_NOTICE,
		     "RDS DPS: repeat=2 (~%.1fs/step) is aggressive. Some receivers with\n"
		     "  PS stability timers may miss updates. Recommended: 3 or higher.\n",
		     step_time);
	}
}

/* Page mode: the pages of the text between the delimiters, shown one after the other */
static void rds_dps_set_pages(rds_encoder_t *rds, const char *text, int repeat, double ps_cycle_secs, int group0_count, double step_time)
{
	rds_dps_split_pages(rds, text);
	
	if (rds->ps_dyn_page_count < 2) {
		LOGP(DRADIO, LOGL_NOTICE,
		     "RDS DPS PAGE: Only %d page(s) found. Use '%c' to separate pages.\n"
		     "  Example: \"RADIO 1 %cHOT HITS%c98.5 FM \"\n"
		     "  Falling back to static PS.\n", rds->ps_dyn_page_count,
		     rds->ps_dyn_delimiter, rds->ps_dyn_delimiter, rds->ps_dyn_delimiter);
		if (rds->ps_dyn_page_count == 1) {
			/* Single page - just set as static PS */
			memcpy(rds->ps, rds->ps_dyn_pages[0], 8);
			rds->ps[8] = '\0';
			memcpy(rds->ps_dyn_static_ps, rds->ps, sizeof(rds->ps_dyn_static_ps));
		}
		return;
	}
	
	rds->ps_dyn_enabled = 1;
	rds->ps_dyn_mode = RDS_DPS_PAGE;
	rds->ps_dyn_repeat = repeat;
	rds->ps_dyn_repeat_count = 0;
	rds->ps_dyn_ps_cycles = 0;
	rds->ps_dyn_page_index = 0;
	
	/* Load first page */
	rds_dps_load_current_window(rds);
	rds->ps_segment = 0;
	
	double full_cycle = rds->ps_dyn_page_count * step_time;
	LOGP(DRADIO, LOGL_INFO,
	     "RDS DPS: Page mode enabled, %d pages, repeat=%d\n"
	     "  Timing (from scheduler: %d Group 0 / %d total groups):\n"
	     "    1 PS transmission ~ %.2fs, step interval ~ %.1fs, full cycle ~ %.0fs\n",
	     rds->ps_dyn_page_count, repeat,
	     group0_count, rds->group_sched_len,
	     ps_cycle_secs, step_time, full_cycle);
	
	/* Log the EBU warning about dynamic PS */
	LOGP(DRADIO, LOGL_NOTICE,
	     "RDS DPS: NOTE - Dynamic PS is NOT part of the RDS standard (IEC 62106).\n"
	     "  The EBU discourages its use. RadioText (Group 2A) is the proper\n"
	     "  mechanism for dynamic text display. Use --rt for standard-compliant\n"
	     "  dynamic text.\n");
}

/* Scroll mode: the text between 8 spaces on each side, moved one character at a time */
static void rds_dps_set_scroll(rds_encoder_t *rds, const char *text, int repeat, double ps_cycle_secs, int group0_count, double step_time)
{
	/* 8 spaces before and after the text: it enters and leaves the 8 character
	 * window; scroll positions = text length + 16 - 7 */
	memset(rds->ps_dyn_text, ' ', 8);  /* 8 leading spaces */
	int warn = 0;
	int encoded_len = rds_encode_text(text, (uint8_t *)(rds->ps_dyn_text + 8),
	                                  sizeof(rds->ps_dyn_text) - 17, &warn);
	/* 8 trailing spaces */
	memset(rds->ps_dyn_text + 8 + encoded_len, ' ', 8);
	rds->ps_dyn_text_len = 8 + encoded_len + 8;
	rds->ps_dyn_text[rds->ps_dyn_text_len] = '\0';
	
	rds->ps_dyn_scroll_pos = 0;
	
	int total_steps = rds->ps_dyn_text_len - 7;
	double full_cycle = total_steps * step_time;
	
	LOGP(DRADIO, LOGL_INFO,
	     "RDS DPS: Scroll mode enabled, %d chars, %d scroll steps, repeat=%d\n"
	     "  Timing (from scheduler: %d Group 0 / %d total groups):\n"
	     "    1 PS transmission ~ %.2fs, step interval ~ %.1fs, full cycle ~ %.0fs\n",
	     encoded_len, total_steps, repeat,
	     group0_count, rds->group_sched_len,
	     ps_cycle_secs, step_time, full_cycle);
}

/* Word mode: the text in pages that end at word ends. Returns 0 when it fits one page (static PS) */
static int rds_dps_set_words(rds_encoder_t *rds, const char *text, int repeat, double ps_cycle_secs, int group0_count, double step_time)
{
	/*
	 * WORD mode: Encode text without padding, then compute word-aligned
	 * page boundaries.
	 */
	int warn = 0;
	int encoded_len = rds_encode_text(text, (uint8_t *)rds->ps_dyn_text,
	                                  sizeof(rds->ps_dyn_text) - 1, &warn);
	rds->ps_dyn_text_len = encoded_len;
	rds->ps_dyn_text[encoded_len] = '\0';
	
	rds_dps_compute_word_pages(rds);
	rds->ps_dyn_word_index = 0;
	
	if (rds->ps_dyn_word_count < 2) {
		LOGP(DRADIO, LOGL_INFO,
		     "RDS DPS: Text fits in one word page, using static PS.\n");
		rds_enc_set_ps(rds, text);
		return 0;
	}
	
	double full_cycle = rds->ps_dyn_word_count * step_time;
	
	LOGP(DRADIO, LOGL_INFO,
	     "RDS DPS: Word mode enabled, %d word pages, repeat=%d\n"
	     "  Timing (from scheduler: %d Group 0 / %d total groups):\n"
	     "    1 PS transmission ~ %.2fs, step interval ~ %.1fs, full cycle ~ %.0fs\n",
	     rds->ps_dyn_word_count, repeat,
	     group0_count, rds->group_sched_len,
	     ps_cycle_secs, step_time, full_cycle);

	return 1;
}

void rds_enc_set_dynamic_ps(rds_encoder_t *rds, const char *text,
                            rds_dynamic_ps_mode_t mode, int repeat,
                            char delimiter)
{
	if (!rds || !text || !text[0])
		return;
	
	rds->ps_dyn_enabled = 0;
	snprintf(rds->ps_dyn_source, sizeof(rds->ps_dyn_source), "%s", text);
	
	/* Store the delimiter (default to '|' if unset) */
	rds->ps_dyn_delimiter = delimiter ? delimiter : '|';
	
	/* ============================================================
	 * TIMING ESTIMATION FROM CURRENT SCHEDULER
	 * ============================================================
	 * We compute the approximate wall-clock time per PS cycle from
	 * the actual scheduler configuration, rather than assuming a
	 * fixed 50% Group 0 allocation. This gives accurate timing
	 * estimates in the log output regardless of how many RT, PTYN,
	 * EON, ODA, etc. groups are configured.
	 * ============================================================ */
	double ps_cycle_secs = rds_dps_estimate_ps_cycle_time(rds);
	
	/* Count Group 0 slots for the log */
	int group0_count = 0;
	for (int i = 0; i < rds->group_sched_len; i++) {
		if (rds->group_sched_buffer[i] == RDS_GROUP_0A ||
		    rds->group_sched_buffer[i] == RDS_GROUP_0B)
			group0_count++;
	}
	
	/* ============================================================
	 * INPUT VALIDATION AND WARNINGS
	 * ============================================================ */
	
	/* Clamp repeat to minimum of 1 */
	if (repeat < 1) {
		LOGP(DRADIO, LOGL_NOTICE,
		     "RDS DPS: repeat=%d is invalid, clamping to 1. "
		     "Recommended: 3 (normal) or 5 (safe for all receivers).\n", repeat);
		repeat = 1;
	}
	
	/* Warn about fast repeat settings that may cause receiver issues.
	 * Use the actual scheduler-derived timing for accurate warnings. */
	double step_time = repeat * ps_cycle_secs;
	
	rds_dps_warn_repeat(rds, repeat, ps_cycle_secs, group0_count, step_time);

	/* For PAGE mode, handle delimited input */
	if (mode == RDS_DPS_PAGE) {
		rds_dps_set_pages(rds, text, repeat, ps_cycle_secs, group0_count, step_time);
		return;
	}
	
	/* For SCROLL and WORD modes, convert text to RDS charset first */
	
	/* Validate input */
	rds_validate_text(text, "Dynamic PS");
	
	int input_len = strlen(text);
	
	/* If text fits in 8 chars, just use static PS */
	if (input_len <= 8 && mode != RDS_DPS_PAGE) {
		LOGP(DRADIO, LOGL_INFO,
		     "RDS DPS: Text \"%s\" fits in 8 chars, using static PS.\n", text);
		rds_enc_set_ps(rds, text);
		return;
	}
	
	/* Build the padded/encoded text buffer */
	if (mode == RDS_DPS_SCROLL) {
		rds_dps_set_scroll(rds, text, repeat, ps_cycle_secs, group0_count, step_time);
	} else if (mode == RDS_DPS_WORD) {
		if (!rds_dps_set_words(rds, text, repeat, ps_cycle_secs, group0_count, step_time))
			return;
	}
	
	/* Activate dynamic PS */
	rds->ps_dyn_enabled = 1;
	rds->ps_dyn_mode = mode;
	rds->ps_dyn_repeat = repeat;
	rds->ps_dyn_repeat_count = 0;
	rds->ps_dyn_ps_cycles = 0;
	
	/* Load the first window */
	rds_dps_load_current_window(rds);
	rds->ps_segment = 0;
	
	/* Log the EBU warning about dynamic PS */
	LOGP(DRADIO, LOGL_NOTICE,
	     "RDS DPS: NOTE - Dynamic PS is NOT part of the RDS standard (IEC 62106).\n"
	     "  The EBU discourages its use. RadioText (Group 2A) is the proper\n"
	     "  mechanism for dynamic text display. Use --rt for standard-compliant\n"
	     "  dynamic text.\n");
}

void rds_enc_clear_dynamic_ps(rds_encoder_t *rds)
{
	if (!rds)
		return;
	
	if (rds->ps_dyn_enabled) {
		rds->ps_dyn_enabled = 0;
		LOGP(DRADIO, LOGL_INFO, "RDS DPS: Dynamic PS stopped. Current PS frozen.\n");
	}
}

void rds_enc_end_dynamic_ps(rds_encoder_t *rds)
{
	if (!rds->ps_dyn_enabled)
		return;
	rds_enc_clear_dynamic_ps(rds);
	memcpy(rds->ps, rds->ps_dyn_static_ps, sizeof(rds->ps));
	rds->ps_segment = 0;
}

void rds_enc_get_static_ps(const rds_encoder_t *rds, char *ps, size_t len)
{
	snprintf(ps, len, "%s", rds->ps_dyn_static_ps);
}

int rds_enc_get_dynamic_ps_active(const rds_encoder_t *rds)
{
	return rds ? rds->ps_dyn_enabled : 0;
}

void rds_enc_get_dynamic_ps_text(const rds_encoder_t *rds, char *text, size_t len)
{
	if (!rds || !text || len == 0)
		return;
	
	if (!rds->ps_dyn_enabled) {
		text[0] = '\0';
		return;
	}
	
	snprintf(text, len, "%s", rds->ps_dyn_source);
}

/* ============================================================
 * RT+ (RadioText Plus) Encoder API Implementation
 * ============================================================ */

/* Set RT+ tags for current RadioText.
 *
 * IEC 62106-6 state machine (encoder perspective):
 *   - Tags reference character positions within the CURRENT RadioText string.
 *   - item_toggle and item_running are independent signals (A.5.3 note 2)
 *     and are NOT modified here. Use rds_enc_rtplus_set_item_running() and
 *     rds_enc_rtplus_set_toggle() to control them separately.
 *   - RT and RT+ are independent: setting RT does NOT clear or modify tags.
 *     The UECP source (or caller) manages RT and RT+ separately.
 */
int rds_enc_rtplus_set_tags(rds_encoder_t *rds,
                            uint8_t ct1, uint8_t start1, uint8_t len1,
                            uint8_t ct2, uint8_t start2, uint8_t len2)
{
	rds_rtplus_encoder_t *rtplus = &rds->rtplus;
	
	/* Check if this is a "no tags" call (both tags are dummy_class with len=0)
	 * Per RT+ spec, content_type=0 is dummy_class meaning "no tag" */
	int has_tag1 = (ct1 != 0 || len1 != 0);
	int has_tag2 = (len2 > 0);
	
	if (!has_tag1 && !has_tag2) {
		/* No valid tags - clear tags. Do NOT touch toggle/running;
		 * those are independent signals per IEC 62106-6 A.5.3 note 2 */
		rtplus->tag_count = 0;
		LOGP(DRADIO, LOGL_INFO, "RDS RT+: Tags cleared (dummy), toggle=%d running=%d\n",
		     rtplus->toggle, rtplus->item_running);
		return 0;
	}
	
	/* Validate tag1 (required if not dummy) */
	if (has_tag1) {
		if (ct1 > 63) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS RT+: Invalid tag1 content_type %d (max 63)\n", ct1);
			return -1;
		}
		if (start1 > RDS_RTPLUS_MAX_START) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS RT+: Invalid tag1 start %d (max %d)\n",
			     start1, RDS_RTPLUS_MAX_START);
			return -1;
		}
		if (len1 == 0 || len1 > RDS_RTPLUS_MAX_LEN_TAG1) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS RT+: Invalid tag1 length %d (1-%d)\n",
			     len1, RDS_RTPLUS_MAX_LEN_TAG1);
			return -1;
		}
	}
	
	if (has_tag2) {
		if (ct2 > 63) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS RT+: Invalid tag2 content_type %d (max 63)\n", ct2);
			return -1;
		}
		if (start2 > RDS_RTPLUS_MAX_START) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS RT+: Invalid tag2 start %d (max %d)\n",
			     start2, RDS_RTPLUS_MAX_START);
			return -1;
		}
		if (len2 > RDS_RTPLUS_MAX_LEN_TAG2) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS RT+: Invalid tag2 length %d (1-%d)\n",
			     len2, RDS_RTPLUS_MAX_LEN_TAG2);
			return -1;
		}
	}
	
	/* Set tag1 */
	rtplus->tags[0].content_type = ct1;
	rtplus->tags[0].start = start1;
	rtplus->tags[0].length = len1;
	
	/* Set tag2 if provided */
	if (has_tag2) {
		rtplus->tags[1].content_type = ct2;
		rtplus->tags[1].start = start2;
		rtplus->tags[1].length = len2;
		rtplus->tag_count = 2;
	} else {
		rtplus->tag_count = 1;
	}
	
	/* item_toggle and item_running are NOT modified here.
	 * They are independent signals (IEC 62106-6 A.5.3 note 2).
	 * Use rds_enc_rtplus_set_toggle() and rds_enc_rtplus_set_item_running()
	 * to control them separately. */
	
	const char *ct1_name = rds_get_rtplus_content_type(ct1);
	if (has_tag2) {
		const char *ct2_name = rds_get_rtplus_content_type(ct2);
		LOGP(DRADIO, LOGL_INFO, "RDS RT+: Set tag1=%d(%s) @%d+%d, tag2=%d(%s) @%d+%d, toggle=%d running=%d\n",
		     ct1, ct1_name ? ct1_name : "?", start1, len1,
		     ct2, ct2_name ? ct2_name : "?", start2, len2,
		     rtplus->toggle, rtplus->item_running);
	} else {
		LOGP(DRADIO, LOGL_INFO, "RDS RT+: Set tag1=%d(%s) @%d+%d, toggle=%d running=%d\n",
		     ct1, ct1_name ? ct1_name : "?", start1, len1,
		     rtplus->toggle, rtplus->item_running);
	}
	
	return 0;
}

void rds_enc_rtplus_clear_tags(rds_encoder_t *rds)
{
	rds->rtplus.tag_count = 0;
	rds->rtplus.item_running = 0;
	rds->rtplus.toggle = !rds->rtplus.toggle;
	LOGP(DRADIO, LOGL_INFO, "RDS RT+: Tags cleared, toggle=%d running=%d\n",
	     rds->rtplus.toggle, rds->rtplus.item_running);
}

void rds_enc_rtplus_set_toggle(rds_encoder_t *rds, int toggle)
{
	int old = rds->rtplus.toggle;
	rds->rtplus.toggle = (toggle != 0) ? 1 : 0;
	if (rds->rtplus.toggle != old)
		LOGP(DRADIO, LOGL_INFO, "RDS RT+: toggle changed %d->%d\n", old, rds->rtplus.toggle);
}

void rds_enc_rtplus_set_item_running(rds_encoder_t *rds, int running)
{
	int old = rds->rtplus.item_running;
	rds->rtplus.item_running = (running != 0) ? 1 : 0;
	if (rds->rtplus.item_running != old)
		LOGP(DRADIO, LOGL_INFO, "RDS RT+: item_running changed %d->%d\n", old, rds->rtplus.item_running);
}

void rds_enc_flip_rt_ab(rds_encoder_t *rds)
{
	rds->rt_ab = !rds->rt_ab;
	rds->rt_segment = 0;
	rds->rt_complete_count = 0;
	LOGP(DRADIO, LOGL_INFO, "RDS: RT A/B flag flipped -> %c\n",
	     rds->rt_ab ? 'B' : 'A');
}

void rds_enc_flip_rtplus_item_running(rds_encoder_t *rds)
{
	rds->rtplus.item_running = !rds->rtplus.item_running;
	LOGP(DRADIO, LOGL_INFO, "RDS RT+: item_running flipped -> %d\n",
	     rds->rtplus.item_running);
}

void rds_enc_flip_rtplus_toggle(rds_encoder_t *rds)
{
	rds->rtplus.toggle = !rds->rtplus.toggle;
	LOGP(DRADIO, LOGL_INFO, "RDS RT+: item_toggle flipped -> %d\n",
	     rds->rtplus.toggle);
}

int rds_enc_rtplus_get_tag_count(const rds_encoder_t *rds)
{
	return rds->rtplus.tag_count;
}

int rds_enc_rtplus_get_tag(const rds_encoder_t *rds, int index,
                            uint8_t *content_type, uint8_t *start, uint8_t *length)
{
	if (index < 0 || index >= rds->rtplus.tag_count) {
		return -1;
	}
	
	if (content_type) *content_type = rds->rtplus.tags[index].content_type;
	if (start) *start = rds->rtplus.tags[index].start;
	if (length) *length = rds->rtplus.tags[index].length;
	
	return 0;
}

/* eRT+ API (same as RT+ but for eRT) */
int rds_enc_ertplus_set_tags(rds_encoder_t *rds,
                              uint8_t ct1, uint8_t start1, uint8_t len1,
                              uint8_t ct2, uint8_t start2, uint8_t len2)
{
	rds_rtplus_encoder_t *ert_plus = &rds->ert_plus;
	
	/* Check if this is a "no tags" call (both tags are dummy_class with len=0)
	 * Per RT+ spec, content_type=0 is dummy_class meaning "no tag" */
	int has_tag1 = (ct1 != 0 || len1 != 0);
	int has_tag2 = (len2 > 0);
	
	if (!has_tag1 && !has_tag2) {
		/* No valid tags - set running=0, toggle, clear tags */
		ert_plus->toggle = !ert_plus->toggle;
		ert_plus->item_running = 0;
		ert_plus->tag_count = 0;
		LOGP(DRADIO, LOGL_INFO, "RDS eRT+: No tags (dummy), toggle=%d running=%d\n",
		     ert_plus->toggle, ert_plus->item_running);
		return 0;
	}
	
	/* Validate tag1 (required if not dummy) */
	if (has_tag1) {
		if (ct1 > 63) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS eRT+: Invalid tag1 content_type %d (max 63)\n", ct1);
			return -1;
		}
		/* counted in characters, not bytes (IEC 62106-6 annex B) */
		if (start1 > RDS_RTPLUS_MAX_START) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS eRT+: Invalid tag1 start %d (max %d)\n", start1, RDS_RTPLUS_MAX_START);
			return -1;
		}
		if (len1 == 0 || len1 > RDS_RTPLUS_MAX_LEN_TAG1) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS eRT+: Invalid tag1 length %d (1-%d)\n",
			     len1, RDS_RTPLUS_MAX_LEN_TAG1);
			return -1;
		}
	}
	
	if (has_tag2) {
		if (ct2 > 63) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS eRT+: Invalid tag2 content_type %d (max 63)\n", ct2);
			return -1;
		}
		if (start2 > RDS_RTPLUS_MAX_START) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS eRT+: Invalid tag2 start %d (max %d)\n", start2, RDS_RTPLUS_MAX_START);
			return -1;
		}
		if (len2 > RDS_RTPLUS_MAX_LEN_TAG2) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS eRT+: Invalid tag2 length %d (1-%d)\n",
			     len2, RDS_RTPLUS_MAX_LEN_TAG2);
			return -1;
		}
	}
	
	/* Toggle the toggle bit (per RT+ spec, toggle changes when tags change) */
	ert_plus->toggle = !ert_plus->toggle;
	
	/* Set tag1 */
	ert_plus->tags[0].content_type = ct1;
	ert_plus->tags[0].start = start1;
	ert_plus->tags[0].length = len1;
	
	/* Set tag2 if provided */
	if (has_tag2) {
		ert_plus->tags[1].content_type = ct2;
		ert_plus->tags[1].start = start2;
		ert_plus->tags[1].length = len2;
		ert_plus->tag_count = 2;
	} else {
		ert_plus->tag_count = 1;
	}
	
	/* Set item_running = 1 when valid tags are set */
	ert_plus->item_running = 1;
	
	const char *ct1_name = rds_get_rtplus_content_type(ct1);
	if (has_tag2) {
		const char *ct2_name = rds_get_rtplus_content_type(ct2);
		LOGP(DRADIO, LOGL_INFO, "RDS eRT+: Set tag1=%d(%s) @%d+%d, tag2=%d(%s) @%d+%d, toggle=%d running=%d\n",
		     ct1, ct1_name ? ct1_name : "?", start1, len1,
		     ct2, ct2_name ? ct2_name : "?", start2, len2,
		     ert_plus->toggle, ert_plus->item_running);
	} else {
		LOGP(DRADIO, LOGL_INFO, "RDS eRT+: Set tag1=%d(%s) @%d+%d, toggle=%d running=%d\n",
		     ct1, ct1_name ? ct1_name : "?", start1, len1,
		     ert_plus->toggle, ert_plus->item_running);
	}
	
	return 0;
}

void rds_enc_ertplus_clear_tags(rds_encoder_t *rds)
{
	rds->ert_plus.tag_count = 0;
	rds->ert_plus.item_running = 0;
	rds->ert_plus.toggle = !rds->ert_plus.toggle;
	LOGP(DRADIO, LOGL_INFO, "RDS eRT+: Tags cleared, toggle=%d running=%d\n",
	     rds->ert_plus.toggle, rds->ert_plus.item_running);
}

void rds_enc_ertplus_set_toggle(rds_encoder_t *rds, int toggle)
{
	int old = rds->ert_plus.toggle;
	rds->ert_plus.toggle = toggle ? 1 : 0;
	if (rds->ert_plus.toggle != old)
		LOGP(DRADIO, LOGL_INFO, "RDS eRT+: toggle changed %d->%d\n", old, rds->ert_plus.toggle);
}

void rds_enc_ertplus_set_item_running(rds_encoder_t *rds, int running)
{
	int old = rds->ert_plus.item_running;
	rds->ert_plus.item_running = running ? 1 : 0;
	if (rds->ert_plus.item_running != old)
		LOGP(DRADIO, LOGL_INFO, "RDS eRT+: item_running changed %d->%d\n", old, rds->ert_plus.item_running);
}

int rds_enc_ertplus_get_tag_count(const rds_encoder_t *rds)
{
	return rds->ert_plus.tag_count;
}

int rds_enc_ertplus_get_tag(const rds_encoder_t *rds, int index,
                              uint8_t *content_type, uint8_t *start, uint8_t *length)
{
	if (index < 0 || index >= rds->ert_plus.tag_count) {
		return -1;
	}
	
	if (content_type) *content_type = rds->ert_plus.tags[index].content_type;
	if (start) *start = rds->ert_plus.tags[index].start;
	if (length) *length = rds->ert_plus.tags[index].length;
	
	return 0;
}

/* ============================================================
 * eRT (Enhanced RadioText) Encoder API Implementation
 * ============================================================ */

/* ========== UTF-8 Helper Functions ========== */

/* Get length of UTF-8 character starting at byte_start.
 * Returns 0 on error (invalid/incomplete sequence).
 */
size_t rds_utf8_charlen(const char *str, size_t len, size_t byte_start)
{
	if (byte_start >= len)
		return 0;

	uint8_t b = (uint8_t)str[byte_start];

	/* ASCII (0xxxxxxx) */
	if ((b & 0x80) == 0x00)
		return 1;

	/* Continuation byte at start (invalid) */
	if ((b & 0xC0) == 0x80)
		return 0;

	/* 2-byte (110xxxxx) */
	if ((b & 0xE0) == 0xC0)
		return (byte_start + 2 <= len) ? 2 : 0;

	/* 3-byte (1110xxxx) */
	if ((b & 0xF0) == 0xE0)
		return (byte_start + 3 <= len) ? 3 : 0;

	/* 4-byte (11110xxx) */
	if ((b & 0xF8) == 0xF0)
		return (byte_start + 4 <= len) ? 4 : 0;

	return 0;  /* Invalid */
}

/* Convert character position to byte position in UTF-8 string.
 * Returns byte offset, or len if char_pos exceeds string length.
 */
static size_t rds_utf8_char_to_byte(const char *str, size_t len, size_t char_pos)
{
	size_t byte_pos = 0;
	for (size_t i = 0; i < char_pos; i++) {
		size_t clen = rds_utf8_charlen(str, len, byte_pos);
		if (clen == 0)
			return len;  /* Error - return end */
		byte_pos += clen;
		if (byte_pos >= len)
			return len;
	}
	return byte_pos;
}

/* Sanitize UTF-8 string - replaces invalid/incomplete sequences with '?'.
 * Returns number of bytes written to dst (excluding NUL).
 * This is for display only - does not modify the source buffer.
 */
size_t rds_sanitize_utf8(const char *src, size_t src_len, char *dst, size_t dst_size)
{
	size_t i = 0, j = 0;

	while (i < src_len && j < dst_size - 1) {
		uint8_t b = (uint8_t)src[i];
		size_t seq_len = 0;

		if ((b & 0x80) == 0x00) {
			seq_len = 1;       /* ASCII */
		} else if ((b & 0xE0) == 0xC0) {
			seq_len = 2;       /* 2-byte */
		} else if ((b & 0xF0) == 0xE0) {
			seq_len = 3;       /* 3-byte */
		} else if ((b & 0xF8) == 0xF0) {
			seq_len = 4;       /* 4-byte */
		} else {
			/* Invalid start byte (continuation or >= 0xF8) */
			dst[j++] = '?';
			i++;
			continue;
		}

		/* Check if we have enough bytes remaining */
		if (i + seq_len > src_len) {
			/* Incomplete sequence at end */
			dst[j++] = '?';
			i++;
			continue;
		}

		/* Validate continuation bytes (must be 10xxxxxx) */
		int valid = 1;
		for (size_t k = 1; k < seq_len; k++) {
			if (((uint8_t)src[i + k] & 0xC0) != 0x80) {
				valid = 0;
				break;
			}
		}

		if (valid && j + seq_len < dst_size) {
			memcpy(dst + j, src + i, seq_len);
			j += seq_len;
			i += seq_len;
		} else {
			dst[j++] = '?';
			i++;
		}
	}

	dst[j] = '\0';
	return j;
}

/* ========== UCS-2 Conversion Functions ========== */

/* Convert UCS-2 big-endian to UTF-8 (for decoder display).
 * Returns number of bytes written to dst (excluding NUL).
 * Note: Characters outside BMP (emoji etc.) cannot be represented in UCS-2
 * and should already be handled as replacement chars by the encoder.
 */
size_t rds_ucs2_to_utf8(const uint8_t *ucs2, size_t ucs2_len, char *utf8, size_t utf8_size)
{
	size_t j = 0;
	for (size_t i = 0; i + 1 < ucs2_len && j < utf8_size - 4; i += 2) {
		uint16_t code = ((uint16_t)ucs2[i] << 8) | ucs2[i + 1];  /* Big-endian */
		
		if (code == 0x000D) {
			/* CR terminator - stop conversion */
			break;
		} else if (code < 0x80) {
			utf8[j++] = (char)code;
		} else if (code < 0x800) {
			utf8[j++] = (char)(0xC0 | (code >> 6));
			utf8[j++] = (char)(0x80 | (code & 0x3F));
		} else {
			utf8[j++] = (char)(0xE0 | (code >> 12));
			utf8[j++] = (char)(0x80 | ((code >> 6) & 0x3F));
			utf8[j++] = (char)(0x80 | (code & 0x3F));
		}
	}
	utf8[j] = '\0';
	return j;
}

/* Convert UTF-8 to UCS-2 big-endian (for encoder).
 * Returns number of bytes written to ucs2 buffer.
 * Note: 4-byte UTF-8 (emoji etc.) are replaced with U+FFFD as UCS-2 is limited to BMP.
 */
size_t rds_utf8_to_ucs2(const char *utf8, size_t utf8_len, uint8_t *ucs2, size_t ucs2_size)
{
	size_t i = 0, j = 0;
	
	while (i < utf8_len && j < ucs2_size - 2) {
		uint8_t b = (uint8_t)utf8[i];
		uint16_t code;
		
		if ((b & 0x80) == 0) {
			/* ASCII */
			code = b;
			i++;
		} else if ((b & 0xE0) == 0xC0 && i + 1 < utf8_len) {
			/* 2-byte sequence */
			code = ((b & 0x1F) << 6) | (utf8[i + 1] & 0x3F);
			i += 2;
		} else if ((b & 0xF0) == 0xE0 && i + 2 < utf8_len) {
			/* 3-byte sequence */
			code = ((b & 0x0F) << 12) | ((utf8[i + 1] & 0x3F) << 6) | (utf8[i + 2] & 0x3F);
			i += 3;
		} else if ((b & 0xF8) == 0xF0) {
			/* 4-byte sequence - outside BMP, use replacement char */
			code = 0xFFFD;
			i += (i + 3 < utf8_len) ? 4 : 1;  /* Skip 4 bytes or just 1 if incomplete */
		} else {
			/* Invalid - replacement char */
			code = 0xFFFD;
			i++;
		}
		
		ucs2[j++] = (code >> 8) & 0xFF;  /* Big-endian high byte */
		ucs2[j++] = code & 0xFF;         /* Big-endian low byte */
	}
	
	return j;
}

/* ========== UTF-8 Truncation ========== */

/* Find the last valid UTF-8 character boundary before max_len bytes.
 * Returns the byte position of the last complete UTF-8 character,
 * or max_len if the entire string fits within max_len.
 * This prevents truncating in the middle of a multi-byte UTF-8 sequence. */
static size_t utf8_truncate_safe(const uint8_t *text, size_t len, size_t max_len)
{
	if (len <= max_len)
		return len;
	
	size_t pos = 0;
	const uint8_t *p = text;
	
	/* Decode UTF-8 characters until we would exceed max_len */
	while (pos < max_len && p < text + len) {
		size_t char_len;
		
		/* Decode one UTF-8 character */
		if ((*p & 0x80) == 0) {
			/* ASCII: 1 byte */
			char_len = 1;
			p += 1;
		} else if ((*p & 0xE0) == 0xC0) {
			/* 2-byte sequence */
			if (p + 1 >= text + len) break; /* Incomplete */
			char_len = 2;
			p += 2;
		} else if ((*p & 0xF0) == 0xE0) {
			/* 3-byte sequence */
			if (p + 2 >= text + len) break; /* Incomplete */
			char_len = 3;
			p += 3;
		} else if ((*p & 0xF8) == 0xF0) {
			/* 4-byte sequence */
			if (p + 3 >= text + len) break; /* Incomplete */
			char_len = 4;
			p += 4;
		} else {
			/* Invalid UTF-8 start byte - treat as single byte */
			char_len = 1;
			p += 1;
		}
		
		/* Check if this character would exceed max_len */
		if (pos + char_len > max_len) {
			/* This character doesn't fit - return position before it */
			return pos;
		}
		
		pos += char_len;
	}
	
	return pos;
}

void rds_enc_set_ert(rds_encoder_t *rds, const uint8_t *text, size_t len)
{
	rds_ert_encoder_t *ert = &rds->ert;
	
	if (!text) {
		rds_enc_clear_ert(rds);
		return;
	}
	
	/* Auto-flip A/B flag to signal content change to receivers */
	ert->ab = !ert->ab;
	
	/* Validate and limit to 128 bytes, ensuring we don't split multi-byte sequences */
	size_t original_len = len;
	
	/* Determine encoding - use UTF-8 if not set (default) */
	int is_utf8 = (ert->encoding == RDS_ERT_ENCODING_UTF8 || ert->encoding == 0);
	
	if (is_utf8) {
		/* UTF-8: Validate string and truncate at valid character boundary
		 * Critical: Don't encode character if it will cross 128-byte boundary */
		
		/* First, validate UTF-8 encoding */
		for (size_t i = 0; i < len; ) {
			size_t char_len = rds_utf8_charlen((const char *)text, len, i);
			if (char_len == 0) {
				/* Invalid UTF-8 sequence - truncate at this point */
				if (rds->verbose || rds->debug) {
					LOGP(DRADIO, LOGL_NOTICE, "RDS eRT: Invalid UTF-8 sequence at byte %zu, truncating\n", i);
				}
				len = i;
				break;
			}
			i += char_len;
		}
		
		/* Truncate at 128-byte boundary, ensuring no incomplete characters */
		if (len > RDS_ERT_LENGTH) {
			len = utf8_truncate_safe(text, len, RDS_ERT_LENGTH);
			if (len < original_len) {
				LOGP(DRADIO, LOGL_NOTICE, "RDS eRT: Text truncated to %zu bytes at UTF-8 character boundary (was %zu bytes)\n",
				     len, original_len);
			}
		}
		
		/* Final check: ensure last character doesn't cross 128-byte boundary */
		if (len > 0) {

			/* Find start of last character */
			for (size_t i = len; i > 0 && i > len - 4; i--) {
				uint8_t b = text[i - 1];
				if ((b & 0x80) == 0) {
					/* ASCII - complete */
					break;
				} else if ((b & 0xC0) == 0x80) {
					/* Continuation byte - keep going back */
					continue;
				} else {
					/* Start byte found */
					size_t char_len = rds_utf8_charlen((const char *)text, len, i - 1);
					if (char_len > 0 && (i - 1 + char_len) > RDS_ERT_LENGTH) {
						/* Last character would cross boundary - truncate before it */
						len = i - 1;
						if (rds->debug) {
							LOGP(DRADIO, LOGL_DEBUG, "RDS eRT: Truncated to %zu bytes to prevent incomplete character at boundary\n", len);
						}
					}
					break;
				}
			}
		}
	} else {
		/* UCS-2: truncate at 2-byte boundary (even byte count) */
		if (len > RDS_ERT_LENGTH) {
			len = RDS_ERT_LENGTH;
			if (len & 1) len--; /* Ensure even byte count for UCS-2 */
			if (len < original_len) {
				LOGP(DRADIO, LOGL_NOTICE, "RDS eRT: Text truncated to %zu bytes (UCS-2, was %zu bytes)\n",
				     len, original_len);
			}
		}
	}
	
	memset(ert->ert, 0, RDS_ERT_LENGTH + 1);
	memcpy(ert->ert, text, len);
	
	/* Add CR terminator (0x0D) if text is shorter than 128 bytes.
	 * This signals to receivers that the text is complete.
	 * Full 128-byte text doesn't need terminator - receivers know it's
	 * complete when all bytes are received.
	 * 
	 * Note: At this point, len is already validated to not have incomplete
	 * UTF-8 characters at the boundary, so we can safely add CR. */
	if (len < RDS_ERT_LENGTH) {
		ert->ert[len] = 0x0D;  /* CR = string terminator in RDS */
		ert->length = len + 1; /* Include terminator in transmitted length */
	} else {
		ert->length = len;     /* Full 128 bytes, no terminator needed */
	}
	ert->segment = 0;  /* Reset segment for fresh transmission */
	
	/* Log the text - use sanitize_utf8 for display to handle any edge cases */
	if (rds->verbose || rds->debug) {
		char ert_display[513];  /* 128 bytes * 4 bytes UTF-8 max + 1 */
		size_t display_len = 0;
		
		if (is_utf8) {
			/* UTF-8: sanitize for display (replaces invalid/incomplete sequences with ?) */
			display_len = rds_sanitize_utf8((const char *)ert->ert, ert->length, ert_display, sizeof(ert_display));
			LOGP(DRADIO, LOGL_INFO, "RDS eRT: Set %u bytes (encoding=UTF-8, length=%u): \"%.*s\"\n",
			     (unsigned int)len, (unsigned int)ert->length, (int)display_len, ert_display);
		} else {
			/* UCS-2: convert to UTF-8 for display */
			display_len = rds_ucs2_to_utf8(ert->ert, ert->length, ert_display, sizeof(ert_display));
			LOGP(DRADIO, LOGL_INFO, "RDS eRT: Set %u bytes (encoding=UCS-2, length=%u): \"%.*s\"\n",
			     (unsigned int)len, (unsigned int)ert->length, (int)display_len, ert_display);
		}
		
		/* DEBUG: Hex dump of the entire ERT buffer including terminator */
		if (rds->debug) {
			char hex_dump[512];
			size_t hex_pos = 0;
			for (size_t i = 0; i < ert->length && i < 128 && hex_pos < sizeof(hex_dump) - 3; i++) {
				hex_pos += snprintf(hex_dump + hex_pos, sizeof(hex_dump) - hex_pos, "%02X ", (unsigned int)ert->ert[i]);
				if ((i + 1) % 16 == 0 && hex_pos < sizeof(hex_dump) - 1) {
					hex_dump[hex_pos++] = '\n';
					hex_dump[hex_pos] = '\0';
				}
			}
			LOGP(DRADIO, LOGL_DEBUG, "RDS eRT DEBUG: length=%u, hex dump (first 128 bytes):\n%s\n",
			     (unsigned int)ert->length, hex_dump);
		}
	}
}

void rds_enc_clear_ert(rds_encoder_t *rds)
{
	rds_ert_encoder_t *ert = &rds->ert;
	memset(ert->ert, 0, RDS_ERT_LENGTH + 1);
	ert->length = 0;
	ert->segment = 0;
	LOGP(DRADIO, LOGL_INFO, "RDS eRT: Cleared\n");
}

void rds_enc_get_ert(const rds_encoder_t *rds, uint8_t *text, size_t *len, size_t max_len)
{
	if (!text || !len) return;
	
	const rds_ert_encoder_t *ert = &rds->ert;
	size_t copy_len = (max_len < ert->length) ? max_len : ert->length;
	memcpy(text, ert->ert, copy_len);
	*len = copy_len;
}

/* Set eRT text with explicit A/B flag control
 * ab_flag: -1 = auto-flip, 0 = force A, 1 = force B
 */
void rds_enc_set_ert_and_ab(rds_encoder_t *rds, const uint8_t *text, size_t len, int ab_flag)
{
	if (ab_flag < 0) {
		/* Auto-flip handled by rds_enc_set_ert */
		rds_enc_set_ert(rds, text, len);
	} else {
		/* Explicit A/B flag - set first, then set text without auto-flip */
		rds->ert.ab = ab_flag ? 1 : 0;
		
		/* Need to call set_ert but prevent double flip - temporarily mark as set */
		uint8_t old_ab = rds->ert.ab;
		rds_enc_set_ert(rds, text, len);
		rds->ert.ab = old_ab;  /* Restore explicit value */
	}
}

void rds_enc_set_ert_ab(rds_encoder_t *rds, int ab)
{
	rds->ert.ab = ab ? 1 : 0;
}

/* The RadioText A/B flag (rds_enc_flip_rt_ab toggles it for a new text) */
void rds_enc_set_rt_ab(rds_encoder_t *rds, int ab)
{
	rds->rt_ab = ab ? 1 : 0;
}

int rds_enc_get_ert_ab(const rds_encoder_t *rds)
{
	return rds->ert.ab;
}

int rds_enc_get_ert_chartable(const rds_encoder_t *rds)
{
	return rds->ert.chartable;
}

void rds_enc_set_ert_chartable(rds_encoder_t *rds, uint8_t chartable)
{
	if (chartable > RDS_ERT_CHARTABLE_MAX) {
		LOGP(DRADIO, LOGL_ERROR, "RDS eRT: Invalid chartable value %d (max %d)\n", 
		     chartable, RDS_ERT_CHARTABLE_MAX);
		return;
	}
	
	rds->ert.chartable = chartable;
	
	/* Log warning if non-zero chartable value is set
	 * Note: Chartable is not used for character mapping for now */
	if (chartable != RDS_ERT_CHARTABLE_E3) {
		LOGP(DRADIO, LOGL_NOTICE, "RDS eRT: Chartable value set to %d (expected %d=E3, others reserved). "
		     "Character mapping not implemented for non-zero chartable values.\n", 
		     chartable, RDS_ERT_CHARTABLE_E3);
	}
}

/* ============================================================
 * eRT Tag Extraction with Character Position Addressing
 * ============================================================ */

/* Extract substring from eRT text using CHARACTER positions (not byte positions)
 * 
 * This is required for eRT+ tags which specify start/length in characters.
 * eRT+ tags address character position in string, not byte position!
 * This is critical for UTF-8 where multi-byte characters exist.
 * 
 * Example: "Cafe" = 4 characters, 5 bytes (e = 2 bytes UTF-8)
 *   Tag with start=3, length=1 should extract "e" (2 bytes), not byte 3.
 * 
 * Returns bytes written to out (excluding NUL), or 0 on error.
 */
size_t rds_ert_extract_tag_text(const rds_ert_decoder_t *ert, 
                                 size_t char_start, size_t char_len,
                                 char *out, size_t out_size)
{
	if (!ert || !out || out_size == 0)
		return 0;
	
	const char *text = (const char *)ert->ert;
	
	/* Find actual text length (up to CR terminator or 128 bytes) */
	size_t text_len = RDS_ERT_LENGTH;
	for (size_t i = 0; i < RDS_ERT_LENGTH; i++) {
		if (ert->ert[i] == 0x0D) {
			text_len = i;
			break;
		}
	}
	
	/* Find byte offset of start position (character to byte conversion) */
	size_t byte_start = rds_utf8_char_to_byte(text, text_len, char_start);
	if (byte_start >= text_len) {
		out[0] = '\0';
		return 0;
	}
	
	/* Find byte offset of end position (character to byte conversion) */
	size_t byte_end = rds_utf8_char_to_byte(text, text_len, char_start + char_len);
	
	size_t byte_len = byte_end - byte_start;
	if (byte_len >= out_size)
		byte_len = out_size - 1;
	
	memcpy(out, text + byte_start, byte_len);
	out[byte_len] = '\0';
	return byte_len;
}

/* ============================================================
 * RT+ and eRT Decoder API Implementation
 * ============================================================ */


int rds_dec_rtplus_get_tag_count(const rds_decoder_t *rds)
{
	return rds->rtplus.tag_count;
}

int rds_dec_rtplus_get_tag(const rds_decoder_t *rds, int index,
                            uint8_t *content_type, uint8_t *start, uint8_t *length)
{
	if (index < 0 || index >= rds->rtplus.tag_count) {
		return -1;
	}
	
	if (content_type) *content_type = rds->rtplus.tags[index].content_type;
	if (start) *start = rds->rtplus.tags[index].start;
	if (length) *length = rds->rtplus.tags[index].length;
	
	return 0;
}

int rds_dec_rtplus_get_toggle(const rds_decoder_t *rds)
{
	return rds->rtplus.toggle;
}

int rds_dec_rtplus_get_item_running(const rds_decoder_t *rds)
{
	return rds->rtplus.item_running;
}

int rds_dec_ertplus_get_tag_count(const rds_decoder_t *rds)
{
	return rds->ert_plus.tag_count;
}

int rds_dec_ertplus_get_tag(const rds_decoder_t *rds, int index,
                              uint8_t *content_type, uint8_t *start, uint8_t *length)
{
	if (index < 0 || index >= rds->ert_plus.tag_count) {
		return -1;
	}
	
	if (content_type) *content_type = rds->ert_plus.tags[index].content_type;
	if (start) *start = rds->ert_plus.tags[index].start;
	if (length) *length = rds->ert_plus.tags[index].length;
	
	return 0;
}

int rds_dec_ertplus_get_toggle(const rds_decoder_t *rds)
{
	return rds->ert_plus.toggle;
}

int rds_dec_ertplus_get_item_running(const rds_decoder_t *rds)
{
	return rds->ert_plus.item_running;
}

int rds_dec_get_ert_ab(const rds_decoder_t *rds)
{
	return rds->ert_ab;
}

void rds_dec_get_ert(const rds_decoder_t *rds, uint8_t *text, size_t *len, size_t max_len)
{
	if (!text || !len) return;
	
	/* Use complete buffer if available, otherwise use current (partial) buffer */
	const rds_ert_decoder_t *ert = rds->ert_has_complete ? &rds->ert_dec_complete : &rds->ert_dec;
	
	/* Find actual text length (up to CR terminator or 128 bytes) */
	size_t text_len = RDS_ERT_LENGTH;
	for (size_t i = 0; i < RDS_ERT_LENGTH; i++) {
		if (ert->ert[i] == 0x0D) {
			text_len = i;
			break;
		}
	}
	
	size_t copy_len = (max_len < text_len) ? max_len : text_len;
	memcpy(text, ert->ert, copy_len);
	*len = copy_len;
}

int rds_dec_get_ert_encoding(const rds_decoder_t *rds)
{
	return rds->ert_dec.encoding;
}

int rds_dec_get_ert_direction(const rds_decoder_t *rds)
{
	return rds->ert_dec.direction;
}

int rds_dec_get_ert_chartable(const rds_decoder_t *rds)
{
	return rds->ert_dec.chartable;
}

/* Decoder getters -- basic fields */
uint8_t rds_dec_get_pty(const rds_decoder_t *rds)
{
	return rds ? rds->pty : 0;
}

uint8_t rds_dec_get_tp(const rds_decoder_t *rds)
{
	return rds ? rds->tp : 0;
}

uint8_t rds_dec_get_ta(const rds_decoder_t *rds)
{
	return rds ? rds->ta : 0;
}

uint8_t rds_dec_get_ms(const rds_decoder_t *rds)
{
	return rds ? rds->ms : 0;
}

void rds_dec_get_di(const rds_decoder_t *rds, int *stereo, int *artificial, int *compressed, int *dynamic_pty)
{
	if (!rds) {
		if (stereo) *stereo = 0;
		if (artificial) *artificial = 0;
		if (compressed) *compressed = 0;
		if (dynamic_pty) *dynamic_pty = 0;
		return;
	}
	if (stereo) *stereo = rds->di_stereo;
	if (artificial) *artificial = rds->di_artificial_head;
	if (compressed) *compressed = rds->di_compressed;
	if (dynamic_pty) *dynamic_pty = rds->di_dynamic_pty;
}

void rds_dec_get_ptyn(const rds_decoder_t *rds, char *ptyn, size_t len)
{
	if (!ptyn || !len) return;
	if (!rds) { ptyn[0] = '\0'; return; }
	strncpy(ptyn, rds->ptyn, len - 1);
	ptyn[len - 1] = '\0';
}

uint8_t rds_dec_get_ptyn_ab(const rds_decoder_t *rds)
{
	return rds ? rds->ptyn_ab : 0;
}

void rds_dec_get_pin(const rds_decoder_t *rds, uint8_t *day, uint8_t *hour, uint8_t *minute)
{
	if (day) *day = rds ? rds->pin_day : 0;
	if (hour) *hour = rds ? rds->pin_hour : 0;
	if (minute) *minute = rds ? rds->pin_minute : 0;
}

int rds_dec_get_ct(const rds_decoder_t *rds, time_t *timestamp, int8_t *local_offset, int32_t *delta)
{
	if (!rds || !rds->ct_valid) return 0;
	if (timestamp) *timestamp = rds->ct_utc_timestamp;
	if (local_offset) *local_offset = rds->ct_offset;
	if (delta) *delta = (int32_t)(rds->ct_utc_timestamp - rds->ct_rx_sys_time);
	return 1;
}

int rds_dec_get_af_a_count(const rds_decoder_t *rds)
{
	if (!rds) return 0;
	return rds->af_method_a_dec.last_good_count;
}

int rds_dec_get_af_a_freq(const rds_decoder_t *rds, int index, uint16_t *freq, uint8_t *type)
{
	if (!rds || index < 0 || index >= rds->af_method_a_dec.last_good_count)
		return -1;
	if (freq) *freq = rds->af_method_a_dec.last_good_freq[index];
	if (type) *type = rds->af_method_a_dec.last_good_type[index];
	return 0;
}

int rds_dec_get_af_b_list_count(const rds_decoder_t *rds)
{
	if (!rds) return 0;
	return rds->af_method_b_dec.history_count;
}

int rds_dec_get_af_b_list(const rds_decoder_t *rds, int index,
			  uint16_t *pi, uint16_t *tuning_freq,
			  int *af_count, int *complete)
{
	if (!rds || index < 0 || index >= rds->af_method_b_dec.history_count)
		return -1;
	const rds_af_method_b_history_t *h = &rds->af_method_b_dec.history[index];
	if (pi) *pi = h->pi;
	if (tuning_freq) *tuning_freq = h->tuning_freq;
	if (af_count) *af_count = h->received_count;
	if (complete) *complete = h->complete;
	return 0;
}

int rds_dec_get_af_b_freq(const rds_decoder_t *rds, int list_index,
			  int af_index, uint16_t *freq, uint8_t *is_regional)
{
	if (!rds || list_index < 0 || list_index >= rds->af_method_b_dec.history_count)
		return -1;
	const rds_af_method_b_history_t *h = &rds->af_method_b_dec.history[list_index];
	if (af_index < 0 || af_index >= h->received_count)
		return -1;
	if (freq) *freq = h->af_freq[af_index];
	if (is_regional) *is_regional = h->af_is_regional[af_index];
	return 0;
}

int rds_dec_get_eon_count(const rds_decoder_t *rds)
{
	return rds ? rds->eon_count : 0;
}

const rds_eon_entry_t *rds_dec_get_eon_entry(const rds_decoder_t *rds, int index)
{
	if (!rds || index < 0 || index >= rds->eon_count) return NULL;
	return &rds->eon[index];
}

const rds_eon_entry_t *rds_dec_get_eon_by_pi(const rds_decoder_t *rds, uint16_t pi)
{
	if (!rds) return NULL;
	for (int i = 0; i < rds->eon_count; i++) {
		if (rds->eon[i].pi == pi)
			return &rds->eon[i];
	}
	return NULL;
}

int rds_dec_get_oda_count(const rds_decoder_t *rds)
{
	return rds ? rds->oda_app_count : 0;
}

int rds_dec_get_oda(const rds_decoder_t *rds, int index, uint8_t *carrier_group, uint16_t *aid, uint16_t *message)
{
	if (!rds || index < 0 || index >= rds->oda_app_count) return -1;
	if (carrier_group) *carrier_group = rds->oda_apps[index].carrier_group;
	if (aid) *aid = rds->oda_apps[index].aid;
	if (message) *message = rds->oda_apps[index].message;
	return 0;
}

void rds_enc_set_pty(rds_encoder_t *rds, uint8_t pty)
{
	if (!RDS_VALID_PTY(pty)) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid PTY %d (must be 0-31)\n", pty);
		return;
	}
	
	uint8_t old_pty = rds->pty;
	rds->pty = pty & 0x1F;
	
	if (old_pty != rds->pty) {
		LOGP(DRADIO, LOGL_INFO, "RDS: PTY set to %d\n", rds->pty);
	}
}

uint8_t rds_enc_get_pty(const rds_encoder_t *rds)
{
	return rds->pty;
}

void rds_enc_set_ptyn(rds_encoder_t *rds, const char *ptyn)
{
	if (!ptyn) return;
	
	/* Validate input text and warn about unencodable characters */
	rds_validate_text(ptyn, "PTYN");
	
	/* Clear buffer with spaces */
	memset(rds->ptyn, ' ', 8);
	rds->ptyn[8] = '\0';
	
	/* Convert UTF-8 to RDS encoding */
	int warn = 0;
	rds_encode_text(ptyn, (uint8_t *)rds->ptyn, 8, &warn);
	
	/* EN 50067 Figure 31 Note 1: toggle A/B flag on every PTYN change so
	 * receivers can detect that a new PTYN is being transmitted. */
	rds->ptyn_ab ^= 1;

	/* Reset PTYN segment for fresh transmission */
	rds->ptyn_segment = 0;
	
	/* Update scheduler (PTYN presence may have changed) */
	rds_enc_scheduler_update(rds);
	
	/* Convert RDS-encoded PTYN to Unicode for logging */
	char ptyn_display[33];  /* 8 chars * 4 bytes UTF-8 max + 1 */
	rds_text_to_display((uint8_t *)rds->ptyn, 8, ptyn_display, sizeof(ptyn_display));
	LOGP(DRADIO, LOGL_INFO, "RDS: PTYN set to \"%s\" (A/B=%c)\n",
	     ptyn_display, rds->ptyn_ab ? 'B' : 'A');
}

void rds_enc_clear_ptyn(rds_encoder_t *rds)
{
	memset(rds->ptyn, ' ', 8);
	rds->ptyn[8] = '\0';
	rds->ptyn_segment = 0;
	
	/* Update scheduler (PTYN presence may have changed) */
	rds_enc_scheduler_update(rds);
	
	LOGP(DRADIO, LOGL_INFO, "RDS: PTYN cleared\n");
}

void rds_enc_get_ptyn(const rds_encoder_t *rds, char *ptyn, size_t len)
{
	if (!ptyn || len == 0) return;
	
	size_t copy_len = (len - 1 < 8) ? len - 1 : 8;
	memcpy(ptyn, rds->ptyn, copy_len);
	ptyn[copy_len] = '\0';
}

uint8_t rds_enc_get_ptyn_ab(const rds_encoder_t *rds)
{
	return rds->ptyn_ab;
}

void rds_enc_set_tp(rds_encoder_t *rds, int tp)
{
	int old_tp = rds->tp;
	rds->tp = tp ? 1 : 0;
	
	if (old_tp != rds->tp) {
		LOGP(DRADIO, LOGL_INFO, "RDS: TP set to %d\n", rds->tp);
	}
}

int rds_enc_get_tp(const rds_encoder_t *rds)
{
	return rds->tp;
}

void rds_enc_set_ms(rds_encoder_t *rds, int ms)
{
	int old_ms = rds->ms;
	rds->ms = ms ? 1 : 0;
	
	if (old_ms != rds->ms) {
		LOGP(DRADIO, LOGL_INFO, "RDS: MS set to %d (%s)\n", 
		     rds->ms, rds->ms ? "Music" : "Speech");
	}
}

int rds_enc_get_ms(const rds_encoder_t *rds)
{
	return rds->ms;
}

/* ============================================================
 * Dynamic RDS Configuration API - Phase 2: Extended Info
 * ============================================================ */

void rds_enc_set_ecc(rds_encoder_t *rds, uint8_t ecc)
{
	uint8_t old_ecc = rds->ecc;
	rds->ecc = ecc;
	
	if (old_ecc != ecc) {
		LOGP(DRADIO, LOGL_INFO, "RDS: SLC variant 0 (ECC) set to 0x%02X (%s)\n",
		     ecc, rds_get_ecc_name(ecc));
		/* Update scheduler (ECC presence affects Group 1A scheduling) */
		rds_enc_scheduler_update(rds);
	}
}

void rds_enc_clear_ecc(rds_encoder_t *rds)
{
	if (rds->ecc != 0) {
		rds->ecc = 0;
		LOGP(DRADIO, LOGL_INFO, "RDS: SLC variant 0 (ECC) cleared\n");
		/* Update scheduler (ECC presence affects Group 1A scheduling) */
		rds_enc_scheduler_update(rds);
	}
}

uint8_t rds_enc_get_ecc(const rds_encoder_t *rds)
{
	return rds->ecc;
}

void rds_enc_set_language(rds_encoder_t *rds, uint8_t lang)
{
	if (lang > 127) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid language code %d (must be 0-127)\n", lang);
		return;
	}
	
	uint8_t old_lang = rds->language;
	rds->language = lang;
	
	if (old_lang != lang) {
		LOGP(DRADIO, LOGL_INFO, "RDS: SLC variant 3 (Language) set to %d (%s)\n",
		     lang, rds_get_language_name(lang));
		/* Update scheduler (language presence affects Group 1A scheduling) */
		rds_enc_scheduler_update(rds);
	}
}

void rds_enc_clear_language(rds_encoder_t *rds)
{
	if (rds->language != 0) {
		rds->language = 0;
		LOGP(DRADIO, LOGL_INFO, "RDS: SLC variant 3 (Language) cleared\n");
		/* Update scheduler (language presence affects Group 1A scheduling) */
		rds_enc_scheduler_update(rds);
	}
}

uint8_t rds_enc_get_language(const rds_encoder_t *rds)
{
	return rds->language;
}

/* Build the active SLC variant sequence from encoder state.
 * This is the single source of truth used by both the Group 1A builder
 * and the UECP Group Variant request handler.
 * Returns number of variants written to variants[]. */
int rds_enc_get_slc_variants(const rds_encoder_t *rds, int *variants, int max)
{
	int count = 0;

	if (max < 1)
		return 0;

	/* Variant 0 (ECC) always included -- carries LA flag */
	variants[count++] = RDS_1A_VARIANT_ECC;

	if (count < max && rds->tmc_id != 0)
		variants[count++] = RDS_1A_VARIANT_TMC_ID;
	if (count < max && rds->paging.enabled)
		variants[count++] = RDS_1A_VARIANT_PAGER;
	if (count < max && rds->language != 0)
		variants[count++] = RDS_1A_VARIANT_LANGUAGE;
	if (count < max && rds->slc_broadcaster != 0)
		variants[count++] = RDS_1A_VARIANT_BCAST;
	if (count < max && rds->ews_channel != 0)
		variants[count++] = RDS_1A_VARIANT_EWS;

	return count;
}

void rds_enc_set_linkage_actuator(rds_encoder_t *rds, int la)
{
	uint8_t old = rds->linkage_actuator;
	rds->linkage_actuator = la ? 1 : 0;
	if (old != rds->linkage_actuator)
		LOGP(DRADIO, LOGL_INFO, "RDS: Linkage Actuator set to %d\n",
		     rds->linkage_actuator);
}

int rds_enc_get_linkage_actuator(const rds_encoder_t *rds)
{
	return rds->linkage_actuator;
}

void rds_enc_set_tmc_id(rds_encoder_t *rds, uint16_t tmc_id)
{
	uint16_t old = rds->tmc_id;
	rds->tmc_id = tmc_id & RDS_1A_PAYLOAD_MASK;
	if (old != rds->tmc_id) {
		LOGP(DRADIO, LOGL_INFO, "RDS: SLC variant 1 (TMC) set to 0x%03X (%d)\n",
		     rds->tmc_id, rds->tmc_id);
		rds_enc_scheduler_update(rds);
	}
}

void rds_enc_clear_tmc_id(rds_encoder_t *rds)
{
	if (rds->tmc_id != 0) {
		rds->tmc_id = 0;
		LOGP(DRADIO, LOGL_INFO, "RDS: SLC variant 1 (TMC) cleared\n");
		rds_enc_scheduler_update(rds);
	}
}

uint16_t rds_enc_get_tmc_id(const rds_encoder_t *rds)
{
	return rds->tmc_id;
}

void rds_enc_set_ews_channel(rds_encoder_t *rds, uint16_t ews)
{
	uint16_t old = rds->ews_channel;
	rds->ews_channel = ews & RDS_1A_PAYLOAD_MASK;
	if (old != rds->ews_channel) {
		LOGP(DRADIO, LOGL_INFO, "RDS: SLC variant 7 (EWS) set to %d (0x%03X)\n",
		     rds->ews_channel, rds->ews_channel);
		rds_enc_scheduler_update(rds);
	}
}

void rds_enc_clear_ews_channel(rds_encoder_t *rds)
{
	if (rds->ews_channel != 0) {
		rds->ews_channel = 0;
		LOGP(DRADIO, LOGL_INFO, "RDS: SLC variant 7 (EWS) cleared\n");
		rds_enc_scheduler_update(rds);
	}
}

uint16_t rds_enc_get_ews_channel(const rds_encoder_t *rds)
{
	return rds->ews_channel;
}

void rds_enc_set_slc_broadcaster(rds_encoder_t *rds, uint16_t data)
{
	uint16_t old = rds->slc_broadcaster;
	rds->slc_broadcaster = data & RDS_1A_PAYLOAD_MASK;
	if (old != rds->slc_broadcaster) {
		LOGP(DRADIO, LOGL_INFO, "RDS: SLC variant 6 (Broadcaster) set to 0x%03X\n",
		     rds->slc_broadcaster);
		rds_enc_scheduler_update(rds);
	}
}

void rds_enc_clear_slc_broadcaster(rds_encoder_t *rds)
{
	if (rds->slc_broadcaster != 0) {
		rds->slc_broadcaster = 0;
		LOGP(DRADIO, LOGL_INFO, "RDS: SLC variant 6 (Broadcaster) cleared\n");
		rds_enc_scheduler_update(rds);
	}
}

uint16_t rds_enc_get_slc_broadcaster(const rds_encoder_t *rds)
{
	return rds->slc_broadcaster;
}

void rds_enc_set_pin(rds_encoder_t *rds, uint8_t day, uint8_t hour, uint8_t minute)
{
	/* Validation */
	if (day > 31) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid PIN day %d (must be 0-31)\n", day);
		return;
	}
	if (hour > 24) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid PIN hour %d (must be 0-24)\n", hour);
		return;
	}
	if (minute > 59) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid PIN minute %d (must be 0-59)\n", minute);
		return;
	}
	
	uint8_t old_day = rds->pin_day;
	rds->pin_day = day;
	rds->pin_hour = hour;
	rds->pin_minute = minute;
	
	if (old_day != day || rds->pin_hour != hour || rds->pin_minute != minute) {
		LOGP(DRADIO, LOGL_INFO, "RDS: PIN set to day=%d, %02d:%02d\n", 
		     day, hour, minute);
		/* Update scheduler (PIN presence affects Group 1A scheduling) */
		rds_enc_scheduler_update(rds);
	}
}

void rds_enc_clear_pin(rds_encoder_t *rds)
{
	if (rds->pin_day != 0 || rds->pin_hour != 0 || rds->pin_minute != 0) {
		rds->pin_day = 0;
		rds->pin_hour = 0;
		rds->pin_minute = 0;
		LOGP(DRADIO, LOGL_INFO, "RDS: PIN cleared\n");
		/* Update scheduler (PIN presence affects Group 1A scheduling) */
		rds_enc_scheduler_update(rds);
	}
}

void rds_enc_get_pin(const rds_encoder_t *rds, uint8_t *day, uint8_t *hour, uint8_t *minute)
{
	if (day) *day = rds->pin_day;
	if (hour) *hour = rds->pin_hour;
	if (minute) *minute = rds->pin_minute;
}

/* CT (Clock-Time) encoder API */
void rds_enc_set_ct_enabled(rds_encoder_t *rds, int enabled)
{
	if (rds) rds->ct_enabled = enabled ? 1 : 0;
}

int rds_enc_get_ct_enabled(const rds_encoder_t *rds)
{
	return rds ? rds->ct_enabled : 0;
}

void rds_enc_set_ct_local_offset(rds_encoder_t *rds, int8_t half_hours)
{
	if (!rds) return;
	if (half_hours < -24 || half_hours > 24) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid CT local offset %d (must be -24..+24 half-hours)\n", half_hours);
		return;
	}
	rds->local_offset = half_hours;
}

int8_t rds_enc_get_ct_local_offset(const rds_encoder_t *rds)
{
	return rds ? rds->local_offset : 0;
}

void rds_enc_set_ct_correction(rds_encoder_t *rds, time_t seconds)
{
	if (!rds) return;
	time_t result = get_time_t() + seconds;
	if (result < 0) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: CT correction %ld would produce negative unix timestamp\n", (long)seconds);
		return;
	}
	rds->ct_correction = seconds;
}

time_t rds_enc_get_ct_correction(const rds_encoder_t *rds)
{
	return rds ? rds->ct_correction : 0;
}

/* The encoder's own logging: debug (raw codes), verbose (interpretation) */
void rds_enc_set_logging(rds_encoder_t *rds, int debug, int verbose)
{
	rds->debug = debug;
	rds->verbose = verbose;
}

/* The DI flags at the start, before anything is sent (no log line, unlike
 * rds_enc_set_di) */
void rds_enc_init_di(rds_encoder_t *rds, int stereo, int artificial, int compressed, int dynamic_pty)
{
	rds->di_stereo = stereo ? 1 : 0;
	rds->di_artificial_head = artificial;
	rds->di_compressed = compressed;
	rds->di_dynamic_pty = dynamic_pty;
}

/* The DI stereo flag alone (the broadcast's stereo / mono) */
void rds_enc_set_di_stereo(rds_encoder_t *rds, int stereo)
{
	rds->di_stereo = stereo ? 1 : 0;
}

/* Which version of groups 0, 1 and 2 to send (B: 0B PI repeat / no AF,
 * 1B PIN only, 2B 32-character RadioText) */
void rds_enc_set_group_versions(rds_encoder_t *rds, int use_0b, int use_1b, int use_2b)
{
	rds->use_0b = use_0b;
	rds->use_1b = use_1b;
	rds->use_2b = use_2b;
}

int rds_enc_get_group_version_b(const rds_encoder_t *rds, int group)
{
	switch (group) {
	case 0: return rds->use_0b;
	case 1: return rds->use_1b;
	case 2: return rds->use_2b;
	}
	return 0;
}

/* A new programme (preset): the PS and the eRT from their first segment,
 * group 0 only for the warmup (~5 s, 57 groups @ 11.4/s) */
void rds_enc_restart(rds_encoder_t *rds)
{
	rds->ps_segment = 0;
	rds->warmup_countdown = 57;
	rds->ert.segment = 0;
}

/* EON (14A) sent at all (UECP EON enable flags of the main PSN) */
void rds_enc_eon_set_enabled(rds_encoder_t *rds, int enabled)
{
	rds->eon_enabled = enabled ? 1 : 0;
	rds_enc_scheduler_update(rds);
}

int rds_enc_eon_get_enabled(const rds_encoder_t *rds)
{
	return rds->eon_enabled;
}

/* The EON entries from the first one, variant 0 */
void rds_enc_eon_restart(rds_encoder_t *rds)
{
	rds->eon_tx_index = 0;
	rds->eon_tx_step = 0;
	rds_enc_scheduler_update(rds);
}

void rds_enc_set_di(rds_encoder_t *rds, int stereo, int artificial, int compressed, int dynamic_pty)
{
	/* Validation: each flag must be 0 or 1 */
	if (stereo != 0 && stereo != 1) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid DI stereo flag %d (must be 0 or 1)\n", stereo);
		return;
	}
	if (artificial != 0 && artificial != 1) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid DI artificial flag %d (must be 0 or 1)\n", artificial);
		return;
	}
	if (compressed != 0 && compressed != 1) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid DI compressed flag %d (must be 0 or 1)\n", compressed);
		return;
	}
	if (dynamic_pty != 0 && dynamic_pty != 1) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid DI dynamic_pty flag %d (must be 0 or 1)\n", dynamic_pty);
		return;
	}
	
	int old_stereo = rds->di_stereo;
	int old_artificial = rds->di_artificial_head;
	int old_compressed = rds->di_compressed;
	int old_dynamic_pty = rds->di_dynamic_pty;
	
	rds->di_stereo = stereo ? 1 : 0;
	rds->di_artificial_head = artificial ? 1 : 0;
	rds->di_compressed = compressed ? 1 : 0;
	rds->di_dynamic_pty = dynamic_pty ? 1 : 0;
	
	if (old_stereo != rds->di_stereo || old_artificial != rds->di_artificial_head ||
	    old_compressed != rds->di_compressed || old_dynamic_pty != rds->di_dynamic_pty) {
		LOGP(DRADIO, LOGL_INFO, "RDS: DI set to stereo=%d, artificial=%d, compressed=%d, dynamic_pty=%d\n",
		     rds->di_stereo, rds->di_artificial_head, rds->di_compressed, rds->di_dynamic_pty);
	}
}

void rds_enc_get_di(const rds_encoder_t *rds, int *stereo, int *artificial, int *compressed, int *dynamic_pty)
{
	if (stereo) *stereo = rds->di_stereo;
	if (artificial) *artificial = rds->di_artificial_head;
	if (compressed) *compressed = rds->di_compressed;
	if (dynamic_pty) *dynamic_pty = rds->di_dynamic_pty;
}

/* ============================================================
 * Dynamic RDS Configuration API - Phase 3: Alternative Frequencies
 * ============================================================ */

int rds_enc_af_set_method_a(rds_encoder_t *rds, const char *af_string)
{
	if (!af_string || af_string[0] == '\0') {
		rds_enc_af_clear(rds);
		return 0;
	}
	
	/* Parse Method A string; the list on air stays if it is wrong */
	rds_af_method_a_t list;
	if (rds_af_method_a_parse(af_string, &list) != 0 || !list.slot_count) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Failed to parse AF Method A string: %s\n", af_string);
		return -1;
	}
	rds->af_method_a = list;
	
	/* Clear Method B if active */
	rds->use_method_b = 0;
	memset(&rds->af_method_b, 0, sizeof(rds->af_method_b));
	
	/* Build pre-computed code sequence for transmission */
	rds->af_code_count = rds_af_method_a_build_codes(
		&rds->af_method_a, rds->af_codes, sizeof(rds->af_codes));
	
	if (rds->af_code_count > 0) {
		LOGP(DRADIO, LOGL_INFO, "RDS: AF Method A set: %d codes (%d VHF + %d LF/MF = %d frequencies)\n",
		     rds->af_code_count, rds->af_method_a.vhf_count, rds->af_method_a.lf_mf_count,
		     rds->af_method_a.slot_count);
		rds->af_method_a_segment = 0;
		/* Update scheduler (AF presence affects Group 0 version) */
		rds->use_0b = 0;  /* Method A requires Group 0A */
		rds_enc_scheduler_update(rds);
		return 0;
	}
	
	return -1;
}

int rds_enc_af_get_method_a_count(const rds_encoder_t *rds)
{
	if (rds->use_method_b || rds->af_code_count == 0)
		return 0;
	return rds->af_method_a.vhf_count;
}

int rds_enc_af_method_b_add(rds_encoder_t *rds, const char *af_string)
{
	if (!af_string || af_string[0] == '\0') {
		return -1;
	}
	
	/* Check if array is full */
	if (rds->af_method_b.list_count >= RDS_AF_METHOD_B_MAX_LISTS) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Cannot add AF Method B list - max %d lists reached\n",
		     RDS_AF_METHOD_B_MAX_LISTS);
		return -1;
	}
	
	/* Parse Method B string */
	rds_af_method_b_list_t new_list;
	if (rds_af_method_b_parse(af_string, &new_list) != 0) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Failed to parse AF Method B string: %s\n", af_string);
		return -1;
	}
	
	/* Add to array */
	int idx = rds->af_method_b.list_count;
	rds->af_method_b.lists[idx] = new_list;
	rds->af_method_b.list_count++;
	
	/* Enable Method B */
	rds->use_method_b = 1;
	rds->af_method_b_list_idx = 0;
	rds->af_method_b_pair_idx = 0;
	
	/* Clear Method A */
	memset(&rds->af_method_a, 0, sizeof(rds->af_method_a));
	rds->af_code_count = 0;
	
	LOGP(DRADIO, LOGL_INFO, "RDS: AF Method B list[%d] added: tuning=%.1f, %d AFs\n",
	     idx, new_list.tuning_freq / 10.0, new_list.af_count);
	
	/* Update scheduler (AF presence affects Group 0 version) */
	rds->use_0b = 0;  /* Method B requires Group 0A */
	rds_enc_scheduler_update(rds);
	
	return 0;
}

int rds_enc_af_method_b_add_list(rds_encoder_t *rds, uint16_t tuning_freq, const uint16_t *af_freqs, const uint8_t *af_is_regional, uint8_t af_count)
{
	/* Validation */
	if (tuning_freq < 876 || tuning_freq > 1079) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid tuning frequency %d (must be 876-1079 for 87.6-107.9 MHz)\n", tuning_freq);
		return -1;
	}
	if (af_count == 0 || af_count > RDS_AF_METHOD_B_MAX_AFS) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid AF count %d (must be 1-%d)\n", af_count, RDS_AF_METHOD_B_MAX_AFS);
		return -1;
	}
	if (!af_freqs || !af_is_regional) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: NULL pointer for AF frequencies or regional flags\n");
		return -1;
	}
	
	/* Validate AF frequencies */
	for (int i = 0; i < af_count; i++) {
		if (af_freqs[i] < 876 || af_freqs[i] > 1079) {
			LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid AF frequency %d at index %d (must be 876-1079)\n", af_freqs[i], i);
			return -1;
		}
		if (af_is_regional[i] != 0 && af_is_regional[i] != 1) {
			LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid regional flag %d at index %d (must be 0 or 1)\n", af_is_regional[i], i);
			return -1;
		}
	}
	
	/* Check if array is full */
	if (rds->af_method_b.list_count >= RDS_AF_METHOD_B_MAX_LISTS) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Cannot add AF Method B list - max %d lists reached\n",
		     RDS_AF_METHOD_B_MAX_LISTS);
		return -1;
	}
	
	/* Add to array */
	int idx = rds->af_method_b.list_count;
	rds_af_method_b_list_t *list = &rds->af_method_b.lists[idx];
	list->tuning_freq = tuning_freq;
	list->af_count = af_count;
	memcpy(list->af_freq, af_freqs, af_count * sizeof(uint16_t));
	memcpy(list->af_is_regional, af_is_regional, af_count * sizeof(uint8_t));
	rds->af_method_b.list_count++;
	
	/* Enable Method B */
	rds->use_method_b = 1;
	rds->af_method_b_list_idx = 0;
	rds->af_method_b_pair_idx = 0;
	
	/* Clear Method A */
	memset(&rds->af_method_a, 0, sizeof(rds->af_method_a));
	rds->af_code_count = 0;
	
	LOGP(DRADIO, LOGL_INFO, "RDS: AF Method B list[%d] added: tuning=%.1f, %d AFs\n",
	     idx, tuning_freq / 10.0, af_count);
	
	/* Update scheduler (AF presence affects Group 0 version) */
	rds->use_0b = 0;  /* Method B requires Group 0A */
	rds_enc_scheduler_update(rds);
	
	return 0;
}

int rds_enc_af_method_b_remove_list(rds_encoder_t *rds, uint16_t tuning_freq)
{
	for (int i = 0; i < rds->af_method_b.list_count; i++) {
		if (rds->af_method_b.lists[i].tuning_freq == tuning_freq) {
			/* Shift remaining lists */
			for (int j = i; j < rds->af_method_b.list_count - 1; j++) {
				rds->af_method_b.lists[j] = rds->af_method_b.lists[j + 1];
			}
			rds->af_method_b.list_count--;
			
			/* Reset indices if needed */
			if (rds->af_method_b_list_idx >= rds->af_method_b.list_count) {
				rds->af_method_b_list_idx = 0;
				rds->af_method_b_pair_idx = 0;
			}
			
			/* Disable Method B if no lists remain */
			if (rds->af_method_b.list_count == 0) {
				rds->use_method_b = 0;
				rds->use_0b = 1;  /* No AF -> use Group 0B */
			}
			
			LOGP(DRADIO, LOGL_INFO, "RDS: AF Method B list removed: tuning=%.1f\n", tuning_freq / 10.0);
			rds_enc_scheduler_update(rds);
			return 0;
		}
	}
	
	return -1;  /* Not found */
}

int rds_enc_af_method_b_remove_list_by_index(rds_encoder_t *rds, int index)
{
	if (index < 0 || index >= rds->af_method_b.list_count) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid AF Method B list index %d (must be 0-%d)\n",
		     index, rds->af_method_b.list_count - 1);
		return -1;
	}
	
	uint16_t tuning_freq = rds->af_method_b.lists[index].tuning_freq;
	
	/* Shift remaining lists */
	for (int j = index; j < rds->af_method_b.list_count - 1; j++) {
		rds->af_method_b.lists[j] = rds->af_method_b.lists[j + 1];
	}
	rds->af_method_b.list_count--;
	
	/* Reset indices if needed */
	if (rds->af_method_b_list_idx >= rds->af_method_b.list_count) {
		rds->af_method_b_list_idx = 0;
		rds->af_method_b_pair_idx = 0;
	} else if (rds->af_method_b_list_idx > index) {
		rds->af_method_b_list_idx--;
	}
	
	/* Disable Method B if no lists remain */
	if (rds->af_method_b.list_count == 0) {
		rds->use_method_b = 0;
		rds->use_0b = 1;  /* No AF -> use Group 0B */
	}
	
	LOGP(DRADIO, LOGL_INFO, "RDS: AF Method B list[%d] removed: tuning=%.1f\n", index, tuning_freq / 10.0);
	rds_enc_scheduler_update(rds);
	return 0;
}

int rds_enc_af_method_b_add_entry(rds_encoder_t *rds, uint16_t tuning_freq, uint16_t af_freq, int is_regional)
{
	/* Validation */
	if (af_freq < 876 || af_freq > 1079) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid AF frequency %d (must be 876-1079 for 87.6-107.9 MHz)\n", af_freq);
		return -1;
	}
	if (is_regional != 0 && is_regional != 1) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid regional flag %d (must be 0 or 1)\n", is_regional);
		return -1;
	}
	
	/* Find list with matching tuning frequency */
	for (int i = 0; i < rds->af_method_b.list_count; i++) {
		if (rds->af_method_b.lists[i].tuning_freq == tuning_freq) {
			rds_af_method_b_list_t *list = &rds->af_method_b.lists[i];
			
			/* Check if list is full */
			if (list->af_count >= RDS_AF_METHOD_B_MAX_AFS) {
				LOGP(DRADIO, LOGL_ERROR, "RDS: AF Method B list is full (max %d AFs)\n",
				     RDS_AF_METHOD_B_MAX_AFS);
				return -1;
			}
			
			/* Check for duplicate */
			for (int j = 0; j < list->af_count; j++) {
				if (list->af_freq[j] == af_freq) {
					LOGP(DRADIO, LOGL_NOTICE, "RDS: AF frequency %.1f already exists in list\n", af_freq / 10.0);
					return -1;
				}
			}
			
			/* Add entry */
			list->af_freq[list->af_count] = af_freq;
			list->af_is_regional[list->af_count] = is_regional ? 1 : 0;
			list->af_count++;
			
			LOGP(DRADIO, LOGL_INFO, "RDS: AF Method B entry added: tuning=%.1f, AF=%.1f, regional=%d\n",
			     tuning_freq / 10.0, af_freq / 10.0, is_regional);
			return 0;
		}
	}
	
	LOGP(DRADIO, LOGL_ERROR, "RDS: AF Method B list not found for tuning frequency %.1f\n", tuning_freq / 10.0);
	return -1;
}

int rds_enc_af_method_b_remove_entry(rds_encoder_t *rds, uint16_t tuning_freq, uint16_t af_freq)
{
	/* Find list with matching tuning frequency */
	for (int i = 0; i < rds->af_method_b.list_count; i++) {
		if (rds->af_method_b.lists[i].tuning_freq == tuning_freq) {
			rds_af_method_b_list_t *list = &rds->af_method_b.lists[i];
			
			/* Find entry with matching AF frequency */
			for (int j = 0; j < list->af_count; j++) {
				if (list->af_freq[j] == af_freq) {
					/* Shift remaining entries */
					for (int k = j; k < list->af_count - 1; k++) {
						list->af_freq[k] = list->af_freq[k + 1];
						list->af_is_regional[k] = list->af_is_regional[k + 1];
					}
					list->af_count--;
					
					LOGP(DRADIO, LOGL_INFO, "RDS: AF Method B entry removed: tuning=%.1f, AF=%.1f\n",
					     tuning_freq / 10.0, af_freq / 10.0);
					return 0;
				}
			}
			
			LOGP(DRADIO, LOGL_ERROR, "RDS: AF frequency %.1f not found in list\n", af_freq / 10.0);
			return -1;
		}
	}
	
	LOGP(DRADIO, LOGL_ERROR, "RDS: AF Method B list not found for tuning frequency %.1f\n", tuning_freq / 10.0);
	return -1;
}

int rds_enc_af_method_b_remove_entry_by_index(rds_encoder_t *rds, uint16_t tuning_freq, int af_index)
{
	/* Find list with matching tuning frequency */
	for (int i = 0; i < rds->af_method_b.list_count; i++) {
		if (rds->af_method_b.lists[i].tuning_freq == tuning_freq) {
			rds_af_method_b_list_t *list = &rds->af_method_b.lists[i];
			
			if (af_index < 0 || af_index >= list->af_count) {
				LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid AF index %d (must be 0-%d)\n",
				     af_index, list->af_count - 1);
				return -1;
			}
			
			uint16_t af_freq = list->af_freq[af_index];
			
			/* Shift remaining entries */
			for (int j = af_index; j < list->af_count - 1; j++) {
				list->af_freq[j] = list->af_freq[j + 1];
				list->af_is_regional[j] = list->af_is_regional[j + 1];
			}
			list->af_count--;
			
			LOGP(DRADIO, LOGL_INFO, "RDS: AF Method B entry[%d] removed: tuning=%.1f, AF=%.1f\n",
			     af_index, tuning_freq / 10.0, af_freq / 10.0);
			return 0;
		}
	}
	
	LOGP(DRADIO, LOGL_ERROR, "RDS: AF Method B list not found for tuning frequency %.1f\n", tuning_freq / 10.0);
	return -1;
}

void rds_enc_af_clear(rds_encoder_t *rds)
{
	/* Clear Method A */
	memset(&rds->af_method_a, 0, sizeof(rds->af_method_a));
	rds->af_code_count = 0;
	rds->af_method_a_segment = 0;
	
	/* Clear Method B */
	memset(&rds->af_method_b, 0, sizeof(rds->af_method_b));
	rds->af_method_b_list_idx = 0;
	rds->af_method_b_pair_idx = 0;
	rds->use_method_b = 0;
	
	/* Clear pre-computed codes */
	memset(rds->af_codes, 0, sizeof(rds->af_codes));
	
	/* Switch to Group 0B (no AF) */
	rds->use_0b = 1;
	
	LOGP(DRADIO, LOGL_INFO, "RDS: AF cleared (both Method A and B)\n");
	rds_enc_scheduler_update(rds);
}

int rds_enc_af_get_method(const rds_encoder_t *rds)
{
	if (rds->use_method_b && rds->af_method_b.list_count > 0)
		return 2;  /* Method B */
	if (rds->af_code_count > 0)
		return 1;  /* Method A */
	return 0;  /* No AF */
}

int rds_enc_af_method_b_get_list_count(const rds_encoder_t *rds)
{
	return rds->af_method_b.list_count;
}

int rds_enc_af_method_b_get_list(const rds_encoder_t *rds, int index, uint16_t *tuning_freq, uint16_t *af_freqs, uint8_t *af_is_regional, uint8_t *af_count, size_t max_afs)
{
	if (index < 0 || index >= rds->af_method_b.list_count) {
		return -1;
	}
	
	const rds_af_method_b_list_t *list = &rds->af_method_b.lists[index];
	
	if (tuning_freq) *tuning_freq = list->tuning_freq;
	if (af_count) *af_count = list->af_count;
	
	if (af_freqs && af_is_regional && max_afs > 0) {
		size_t copy_count = (list->af_count < max_afs) ? list->af_count : max_afs;
		memcpy(af_freqs, list->af_freq, copy_count * sizeof(uint16_t));
		memcpy(af_is_regional, list->af_is_regional, copy_count * sizeof(uint8_t));
	}
	
	return 0;
}

/* ============================================================
 * Dynamic RDS Configuration API - Phase 5: EON
 * ============================================================ */

int rds_enc_eon_add(rds_encoder_t *rds, uint16_t pi, const char *ps, uint8_t pty, uint8_t tp)
{
	/* Validation */
	if (pi == 0) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid EON PI 0x0000\n");
		return -1;
	}
	if (!RDS_VALID_PTY(pty)) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid EON PTY %d (must be 0-31)\n", pty);
		return -1;
	}
	if (tp != 0 && tp != 1) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid EON TP %d (must be 0 or 1)\n", tp);
		return -1;
	}
	
	/* Check if array is full */
	if (rds->eon_tx_count >= RDS_EON_MAX_ENTRIES) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Cannot add EON entry - max %d entries reached\n",
		     RDS_EON_MAX_ENTRIES);
		return -1;
	}
	
	/* Check for duplicate PI */
	for (int i = 0; i < rds->eon_tx_count; i++) {
		if (rds->eon_tx[i].pi == pi) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS: EON entry with PI 0x%04X already exists, updating\n", pi);
			/* Update existing entry */
			rds_eon_entry_t *eon = &rds->eon_tx[i];
			eon_set_name(eon, ps);
			if (eon->pty != pty)
				eon->pty_changed = 1;
			eon->pty = pty;
			eon->tp = tp;
			rds_enc_scheduler_update(rds);
			return 0;
		}
	}
	
	/* Add new entry */
	rds_eon_entry_t *eon = &rds->eon_tx[rds->eon_tx_count];
	memset(eon, 0, sizeof(*eon));
	eon->pi = pi;
	eon_set_name(eon, ps);
	eon->pty = pty;
	eon->tp = tp;
	rds->eon_tx_count++;
	rds->eon_enabled = 1;
	
	/* Convert RDS-encoded EON PS to Unicode for logging */
	char eon_ps_display[33];  /* 8 chars * 4 bytes UTF-8 max + 1 */
	rds_text_to_display((uint8_t *)eon->ps, 8, eon_ps_display, sizeof(eon_ps_display));
	LOGP(DRADIO, LOGL_INFO, "RDS: EON entry added: PI=0x%04X, PS=\"%s\", PTY=%d, TP=%d\n",
	     pi, eon_ps_display, pty, tp);
	
	rds_enc_scheduler_update(rds);
	return 0;
}

int rds_enc_eon_set_ta(rds_encoder_t *rds, uint16_t pi, int ta)
{
	if (ta != 0 && ta != 1) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid EON TA %d (must be 0 or 1)\n", ta);
		return -1;
	}
	
	/* Find EON entry with matching PI */
	for (int i = 0; i < rds->eon_tx_count; i++) {
		if (rds->eon_tx[i].pi == pi) {
			if (rds->eon_tx[i].ta != ta) {
				rds->eon_tx[i].ta = ta;
				rds->eon_tx[i].ta_changed = 1;
				/* groups of the state before are not sent any more */
				if (rds->eon_ta_burst.pi == pi)
					rds->eon_ta_burst.left = 0;
			}
			LOGP(DRADIO, LOGL_INFO, "RDS: EON TA set: PI=0x%04X, TA=%d\n", pi, rds->eon_tx[i].ta);
			return 0;
		}
	}
	
	LOGP(DRADIO, LOGL_ERROR, "RDS: EON entry not found for PI 0x%04X\n", pi);
	return -1;
}

int rds_enc_eon_set_ta_burst(rds_encoder_t *rds, int on, int off, int gap)
{
	if (on < 0 || on > RDS_EON_TA_UNTIL || off < 0 || off > RDS_EON_TA_UNTIL || gap < 0 || gap > 8)
		return -1;
	rds->eon_ta_on = on;
	rds->eon_ta_off = off;
	rds->eon_ta_gap = gap;
	return 0;
}

int rds_enc_eon_remove(rds_encoder_t *rds, uint16_t pi)
{
	/* Find EON entry with matching PI */
	for (int i = 0; i < rds->eon_tx_count; i++) {
		if (rds->eon_tx[i].pi == pi) {
			/* Shift remaining entries */
			for (int j = i; j < rds->eon_tx_count - 1; j++) {
				rds->eon_tx[j] = rds->eon_tx[j + 1];
			}
			rds->eon_tx_count--;
			
			/* Disable EON if no entries remain */
			if (rds->eon_tx_count == 0) {
				rds->eon_enabled = 0;
			}
			
			/* Reset indices if needed */
			if (rds->eon_tx_index >= rds->eon_tx_count) {
				rds->eon_tx_index = 0;
				rds->eon_tx_step = 0;
			}
			
			LOGP(DRADIO, LOGL_INFO, "RDS: EON entry removed: PI=0x%04X\n", pi);
			rds_enc_scheduler_update(rds);
			return 0;
		}
	}
	
	LOGP(DRADIO, LOGL_ERROR, "RDS: EON entry not found for PI 0x%04X\n", pi);
	return -1;
}

void rds_enc_eon_clear(rds_encoder_t *rds)
{
	if (rds->eon_tx_count > 0) {
		memset(rds->eon_tx, 0, sizeof(rds->eon_tx));
		rds->eon_tx_count = 0;
		rds->eon_enabled = 0;
		rds->eon_tx_index = 0;
		rds->eon_tx_step = 0;
		
		LOGP(DRADIO, LOGL_INFO, "RDS: EON cleared\n");
		rds_enc_scheduler_update(rds);
	}
}

int rds_enc_eon_get_count(const rds_encoder_t *rds)
{
	return rds->eon_tx_count;
}

int rds_enc_eon_get_entry(const rds_encoder_t *rds, int index, uint16_t *pi, char *ps, size_t ps_len, uint8_t *pty, uint8_t *tp, uint8_t *ta)
{
	if (index < 0 || index >= rds->eon_tx_count) {
		return -1;
	}
	
	const rds_eon_entry_t *eon = &rds->eon_tx[index];
	
	if (pi) *pi = eon->pi;
	if (ps && ps_len > 0) {
		size_t copy_len = (ps_len - 1 < 8) ? ps_len - 1 : 8;
		memcpy(ps, eon->ps, copy_len);
		ps[copy_len] = '\0';
	}
	if (pty) *pty = eon->pty;
	if (tp) *tp = eon->tp;
	if (ta) *ta = eon->ta;
	
	return 0;
}

/* ============================================================
 * EON Field Setters and AF Management
 * ============================================================ */

rds_eon_entry_t *rds_enc_eon_ensure(rds_encoder_t *rds, uint16_t pi)
{
	rds_eon_entry_t *eon = eon_find_by_pi(rds, pi);
	if (eon)
		return eon;

	/* Create new entry */
	if (rds->eon_tx_count >= RDS_EON_MAX_ENTRIES) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Cannot add EON entry - max %d reached\n",
		     RDS_EON_MAX_ENTRIES);
		return NULL;
	}

	eon = &rds->eon_tx[rds->eon_tx_count];
	memset(eon, 0, sizeof(*eon));
	eon->pi = pi;
	memset(eon->ps, ' ', 8);
	eon->ps[8] = '\0';
	if (!rds->eon_tx_count++)
		rds->eon_enabled = 1;

	LOGP(DRADIO, LOGL_INFO, "RDS: EON entry created: PI=0x%04X (index %d)\n",
	     pi, rds->eon_tx_count - 1);
	rds_enc_scheduler_update(rds);
	return eon;
}

const rds_eon_entry_t *rds_enc_eon_get_by_index(const rds_encoder_t *rds, int index)
{
	if (index < 0 || index >= rds->eon_tx_count)
		return NULL;
	return &rds->eon_tx[index];
}

void rds_enc_eon_set_enable_flags(rds_encoder_t *rds, uint16_t pi, uint8_t flags)
{
	rds_eon_entry_t *eon = eon_find_by_pi(rds, pi);
	if (!eon)
		return;
	eon->enable_flags = flags & 0x7F;
	eon->enable_set = 1;
	rds_enc_scheduler_update(rds);
	LOGP(DRADIO, LOGL_INFO, "RDS: EON PI=0x%04X enable flags set to 0x%02X\n",
	     pi, eon->enable_flags);
}

uint8_t rds_enc_eon_get_enable_flags(const rds_encoder_t *rds, uint16_t pi)
{
	for (int i = 0; i < rds->eon_tx_count; i++) {
		if (rds->eon_tx[i].pi == pi)
			return rds->eon_tx[i].enable_flags;
	}
	return 0;
}

uint8_t rds_enc_eon_build_enable_flags(const rds_eon_entry_t *eon)
{
	uint8_t flags = 0;
	if (!eon || eon->pi == 0)
		return 0;

	/* PS: non-blank PS name */
	for (int i = 0; i < 8; i++) {
		if (eon->ps[i] != ' ' && eon->ps[i] != '\0') {
			flags |= RDS_EON_FLAG_PS;
			break;
		}
	}

	/* AF: has at least one AF */
	if (eon->af_count > 0 || eon->mapped_af_count > 0)
		flags |= RDS_EON_FLAG_AF;

	/* Linkage: has LSN configured */
	if (eon->linkage_lsn != 0 || eon->linkage_la)
		flags |= RDS_EON_FLAG_LINK;

	/* PTY: non-zero PTY */
	if (eon->pty != 0)
		flags |= RDS_EON_FLAG_PTY;

	/* PIN: has PIN day set */
	if (eon->pin_day != 0)
		flags |= RDS_EON_FLAG_PIN;

	/* Broadcaster data: non-zero */
	if (eon->broadcaster_data != 0)
		flags |= RDS_EON_FLAG_BCAST;

	/* TA: TP flag set (can do TA switching) */
	if (eon->tp)
		flags |= RDS_EON_FLAG_TA;

	return flags;
}

int rds_enc_eon_set_pi_by_index(rds_encoder_t *rds, int index, uint16_t new_pi)
{
	if (index < 0 || index >= rds->eon_tx_count)
		return -1;
	if (new_pi == 0) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid EON PI 0x0000\n");
		return -1;
	}
	rds->eon_tx[index].pi = new_pi;
	LOGP(DRADIO, LOGL_INFO, "RDS: EON[%d] PI set to 0x%04X\n", index, new_pi);
	return 0;
}

int rds_enc_eon_set_ps(rds_encoder_t *rds, uint16_t pi, const char *ps)
{
	rds_eon_entry_t *eon = eon_find_by_pi(rds, pi);
	if (!eon)
		return -1;
	eon_set_name(eon, ps);
	rds_enc_scheduler_update(rds);
	LOGP(DRADIO, LOGL_INFO, "RDS: EON PI=0x%04X PS set to \"%s\"\n", pi, ps ? ps : "");
	return 0;
}

int rds_enc_eon_set_pty(rds_encoder_t *rds, uint16_t pi, uint8_t pty)
{
	rds_eon_entry_t *eon = eon_find_by_pi(rds, pi);
	if (!eon)
		return -1;
	if (!RDS_VALID_PTY(pty)) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid EON PTY %d\n", pty);
		return -1;
	}
	if (eon->pty != pty)
		eon->pty_changed = 1;
	eon->pty = pty;
	LOGP(DRADIO, LOGL_INFO, "RDS: EON PI=0x%04X PTY set to %d\n", pi, pty);
	return 0;
}

int rds_enc_eon_set_tp(rds_encoder_t *rds, uint16_t pi, uint8_t tp)
{
	rds_eon_entry_t *eon = eon_find_by_pi(rds, pi);
	if (!eon)
		return -1;
	eon->tp = tp ? 1 : 0;
	LOGP(DRADIO, LOGL_INFO, "RDS: EON PI=0x%04X TP set to %d\n", pi, eon->tp);
	return 0;
}

int rds_enc_eon_af_add(rds_encoder_t *rds, uint16_t pi, uint16_t freq_01mhz)
{
	rds_eon_entry_t *eon = eon_find_by_pi(rds, pi);
	if (!eon)
		return -1;
	if (freq_01mhz < 876 || freq_01mhz > 1079) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Invalid EON AF frequency %d\n", freq_01mhz);
		return -1;
	}
	/* Check for duplicate */
	for (int i = 0; i < eon->af_count; i++) {
		if (eon->af[i] == freq_01mhz && eon->af_type[i] == RDS_AF_FREQ_VHF)
			return 0; /* already present */
	}
	if (eon->af_count >= RDS_EON_MAX_AF) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: EON AF list full (max %d)\n", RDS_EON_MAX_AF);
		return -1;
	}
	eon->af_type[eon->af_count] = RDS_AF_FREQ_VHF;
	eon->af[eon->af_count++] = freq_01mhz;
	rds_enc_scheduler_update(rds);
	LOGP(DRADIO, LOGL_DEBUG, "RDS: EON PI=0x%04X AF added: %.1f MHz (%d total)\n",
	     pi, freq_01mhz / 10.0, eon->af_count);
	return 0;
}

int rds_enc_eon_get_af_data(const rds_encoder_t *rds, const rds_eon_entry_t *eon, uint8_t *data, int max)
{
	uint8_t variant[RDS_EON_MAX_GROUPS];
	uint16_t block_c[RDS_EON_MAX_GROUPS];
	int n = rds_eon_af_groups(rds, eon, variant, block_c), i, len = 0;

	for (i = 0; i < n && len + 3 <= max; i++) {
		data[len++] = variant[i];
		data[len++] = block_c[i] >> 8;
		data[len++] = block_c[i] & 0xFF;
	}
	return len;
}

static void eon_af_put(rds_eon_entry_t *eon, uint16_t freq, uint8_t type)
{
	if (eon->af_count < RDS_EON_MAX_AF) {
		eon->af_type[eon->af_count] = type;
		eon->af[eon->af_count++] = freq;
	}
}

void rds_enc_eon_set_af_data(rds_encoder_t *rds, uint16_t pi, const uint8_t *data, int len)
{
	rds_eon_entry_t *eon = eon_find_by_pi(rds, pi);
	int i, c, khz, lf_mf_follows = 0;

	if (!eon)
		return;
	eon->af_count = 0;
	eon->mapped_af_count = 0;
	for (i = 0; i + 3 <= len && data[i]; i += 3) {
		if (data[i] >= RDS_14A_VARIANT_MAP_5 && data[i] <= RDS_14A_VARIANT_MAP_10) {
			if (eon->mapped_af_count < RDS_EON_MAX_MAPPED_AF) {
				rds_mapped_af_t *pair = &eon->mapped_af[eon->mapped_af_count++];

				pair->tuned_af = data[i + 1];
				pair->on_af = data[i + 2];
				pair->kind = (data[i] == RDS_14A_VARIANT_MAP_9) ? RDS_MAPPED_LF_MF :
					     (data[i] == RDS_14A_VARIANT_MAP_10) ? RDS_MAPPED_OTHER_FM : RDS_MAPPED_FM;
			}
			continue;
		}
		if (data[i] != RDS_14A_VARIANT_AF)
			continue;
		for (c = 1; c <= 2; c++) {
			uint8_t code = data[i + c];

			if (lf_mf_follows) {
				lf_mf_follows = 0;
				khz = rds_lf_mf_code_to_freq(code, RDS_IS_ITU_REGION2(rds->ecc));
				if (khz)
					eon_af_put(eon, khz, (code <= 15) ? RDS_AF_FREQ_LF : RDS_AF_FREQ_MF);
			} else if (code == RDS_AF_LF_MF_FOLLOWS)
				lf_mf_follows = 1;
			else if (RDS_VALID_AF_CODE(code))
				eon_af_put(eon, RDS_AF_FM_BASE + code, RDS_AF_FREQ_VHF);
		}
	}
	rds_enc_scheduler_update(rds);
}

void rds_enc_eon_af_clear(rds_encoder_t *rds, uint16_t pi)
{
	rds_eon_entry_t *eon = eon_find_by_pi(rds, pi);
	if (!eon)
		return;
	eon->af_count = 0;
	memset(eon->af, 0, sizeof(eon->af));
	rds_enc_scheduler_update(rds);
	LOGP(DRADIO, LOGL_DEBUG, "RDS: EON PI=0x%04X AFs cleared\n", pi);
}

int rds_enc_eon_af_get(const rds_encoder_t *rds, uint16_t pi, uint16_t *freqs, int max, int *count)
{
	for (int i = 0; i < rds->eon_tx_count; i++) {
		if (rds->eon_tx[i].pi == pi) {
			const rds_eon_entry_t *eon = &rds->eon_tx[i];
			int n = (eon->af_count < max) ? eon->af_count : max;
			if (freqs && n > 0)
				memcpy(freqs, eon->af, n * sizeof(uint16_t));
			if (count)
				*count = eon->af_count;
			return 0;
		}
	}
	return -1;
}

/* ============================================================
 * ODA (Open Data Application) Configuration API
 * ============================================================ */

int rds_enc_oda_add(rds_encoder_t *rds, uint8_t carrier_group, uint16_t aid, uint16_t message)
{
	/* IEC 62106-6 A.5.1: "Only type A groups can be used for the application group"
	 * for RT+ and eRT+. Odd carrier_group values indicate B-type groups. */
	if ((aid == RDS_ODA_AID_RT_PLUS || aid == RDS_ODA_AID_ERT_PLUS) && (carrier_group & 1)) {
		LOGP(DRADIO, LOGL_ERROR, "RDS ODA: RT+/eRT+ requires type A group, "
		     "but carrier_group %d is type B (%d%c)\n",
		     carrier_group, carrier_group >> 1, 'B');
		return -1;
	}
	
	/* Check for duplicates (same AID already configured) */
	for (int i = 0; i < rds->oda_count; i++) {
		if (rds->oda[i].aid == aid) {
			/* Update existing entry */
			rds->oda[i].carrier_group = carrier_group;
			rds->oda[i].message = message;
			rds->oda[i].enabled = 1;
			
			/* Parse eRT-specific message bits if applicable */
			if (aid == RDS_ODA_AID_ERT) {
				/* Validate message bits and log if unexpected (but store as received) */
				uint16_t rfu_bits = message & RDS_ERT_3A_RFU_MASK;
				uint8_t direction = (message & RDS_ERT_3A_DIRECTION_MASK) >> RDS_ERT_3A_DIRECTION_BIT;
				uint8_t chartable = (message & RDS_ERT_3A_CHARTABLE_MASK) >> RDS_ERT_3A_CHARTABLE_SHIFT;
				
				if (rfu_bits != 0 || direction != 0 || chartable != RDS_ERT_CHARTABLE_E3) {
					if (rds->verbose || rds->debug) {
						LOGP(DRADIO, LOGL_NOTICE, "RDS eRT ODA: Unexpected marker bits in message 0x%04X: "
						     "direction=%d (expected 0), chartable=%d (expected %d=E3), RFU=0x%04X (expected 0x0000)\n",
						     message, direction, chartable, RDS_ERT_CHARTABLE_E3, rfu_bits);
					}
				}
				
				rds->ert.encoding = (message & RDS_ERT_3A_ENCODING_MASK) >> RDS_ERT_3A_ENCODING_BIT;
				rds->ert.direction = direction;  /* Store as received */
				rds->ert.chartable = chartable;  /* Store raw value as received */
				rds->ert.carrier_group = carrier_group;
			}
			
			rds_enc_scheduler_update(rds);
			return 0;
		}
	}
	
	/* Add new entry */
	if (rds->oda_count >= RDS_ODA_MAX_CONFIGS) {
		LOGP(DRADIO, LOGL_ERROR, "RDS ODA: Cannot add - max %d ODAs reached\n",
		     RDS_ODA_MAX_CONFIGS);
		return -1;
	}
	
	rds->oda[rds->oda_count].carrier_group = carrier_group;
	rds->oda[rds->oda_count].aid = aid;
	rds->oda[rds->oda_count].message = message;
	rds->oda[rds->oda_count].enabled = 1;
	rds->oda_count++;
	
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS ODA: Added AID=0x%04X on Group %d%c\n",
		     aid, carrier_group >> 1, (carrier_group & 1) ? 'B' : 'A');
	
	/* Parse ODA-specific message bits into encoder config (mirrors decoder logic) */
	if (aid == RDS_ODA_AID_ERT) {
		/* Parse eRT-specific message bits (IEC 62106-6)
		 * Validate marker bits and log if unexpected (but store as received):
		 * b0: encoding (0=UCS-2, 1=UTF-8)
		 * b1: direction (expected 0=LTR per spec)
		 * b2-b5: chartable (expected RDS_ERT_CHARTABLE_E3 for backwards compatibility)
		 * b6-b15: RFU (expected 0)
		 */
		uint16_t rfu_bits = message & RDS_ERT_3A_RFU_MASK;
		uint8_t direction = (message & RDS_ERT_3A_DIRECTION_MASK) >> RDS_ERT_3A_DIRECTION_BIT;
		uint8_t chartable = (message & RDS_ERT_3A_CHARTABLE_MASK) >> RDS_ERT_3A_CHARTABLE_SHIFT;
		
		if (rfu_bits != 0 || direction != 0 || chartable != RDS_ERT_CHARTABLE_E3) {
			if (rds->verbose || rds->debug) {
				LOGP(DRADIO, LOGL_NOTICE, "RDS eRT ODA: Unexpected marker bits in message 0x%04X: "
				     "direction=%d (expected 0), chartable=%d (expected %d=E3), RFU=0x%04X (expected 0x0000)\n",
				     message, direction, chartable, RDS_ERT_CHARTABLE_E3, rfu_bits);
			}
			if (rds->debug) {
				LOGP(DRADIO, LOGL_DEBUG, "RDS eRT ODA: Marker bit validation - "
				     "b0=%d, b1=%d, b2-b5=%d, b6-b15=0x%04X\n",
				     (message & RDS_ERT_3A_ENCODING_MASK) >> RDS_ERT_3A_ENCODING_BIT,
				     direction, chartable, rfu_bits);
			}
		}
		
		rds->ert.encoding = (message & RDS_ERT_3A_ENCODING_MASK) >> RDS_ERT_3A_ENCODING_BIT;
		rds->ert.direction = direction;  /* Store as received */
		rds->ert.chartable = chartable;  /* Store raw value as received */
		rds->ert.carrier_group = carrier_group;
		
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS eRT ODA: encoding=%s direction=%s chartable=%d carrier=%d%c msg=0x%04X\n",
			     rds->ert.encoding == RDS_ERT_ENCODING_UTF8 ? "UTF-8" : "UCS-2",
			     direction == RDS_ERT_DIR_RTL ? "RTL" : "LTR",
			     chartable,
			     carrier_group >> 1, (carrier_group & 1) ? 'B' : 'A', message);
	}
	
	rds_enc_scheduler_update(rds);
	return 0;
}

int rds_enc_oda_remove(rds_encoder_t *rds, uint16_t aid)
{
	for (int i = 0; i < rds->oda_count; i++) {
		if (rds->oda[i].aid == aid) {
			/* Shift remaining entries down */
			for (int j = i; j < rds->oda_count - 1; j++) {
				rds->oda[j] = rds->oda[j + 1];
			}
			rds->oda_count--;
			
			/* Reset cycling index if needed */
			if (rds->oda_cycle_idx >= rds->oda_count)
				rds->oda_cycle_idx = 0;
			
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS ODA: Removed AID=0x%04X\n", aid);
			
			rds_enc_scheduler_update(rds);
			return 0;
		}
	}
	return -1;  /* Not found */
}

void rds_enc_oda_clear(rds_encoder_t *rds)
{
	rds->oda_count = 0;
	rds->oda_cycle_idx = 0;
	memset(rds->oda, 0, sizeof(rds->oda));
	
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS ODA: Cleared all ODAs\n");
	
	rds_enc_scheduler_update(rds);
}

void rds_encoder_exit(rds_encoder_t *rds)
{
	/* the call on air (the queue is the TX application's, its exit) */
	if (rds->paging.tx_msg)
		rds_paging_msg_free(rds->paging.tx_msg);
	rds->paging.tx_msg = NULL;
	rds->paging.tx_active = 0;
	if (rds->waveform_biphase) {
		free(rds->waveform_biphase);
		rds->waveform_biphase = NULL;
	}
	/* Close TX file input if open */
	rds_enc_close_tx_file(rds);
}

/* ============================================================
 * TX FILE INPUT IMPLEMENTATION
 * ============================================================
 * Allows transmitting RDS data from pre-recorded files instead of
 * generating groups dynamically. Supports two formats:
 *
 * 1. hexrds format: Text file with "XXXX XXXX XXXX XXXX" per line
 *    (same format as RDS Spy, compatible with --rds-hexrds-file output)
 *
 * 2. bitstream format: Raw binary bits packed MSB first
 *    (same format as .rds files, compatible with --rds-bitstream-file output)
 *
 * File is looped continuously. Transmitted groups are decoded and
 * logged using the decoder for verification.
 * ============================================================ */

/* Close any open TX file */
void rds_enc_close_tx_file(rds_encoder_t *rds)
{
	if (rds->tx_hexrds_file) {
		fclose(rds->tx_hexrds_file);
		rds->tx_hexrds_file = NULL;
	}
	if (rds->tx_bitstream_file) {
		fclose(rds->tx_bitstream_file);
		rds->tx_bitstream_file = NULL;
	}
	rds->tx_file_mode = 0;
	rds->tx_bitstream_byte = 0;
	rds->tx_bitstream_bit_pos = 0;
}

/* Set TX input file for hexrds format */
int rds_enc_set_tx_hexrds_file(rds_encoder_t *rds, const char *filename)
{
	/* Close any existing TX file */
	rds_enc_close_tx_file(rds);
	
	if (!filename)
		return 0;
	
	rds->tx_hexrds_file = fopen(filename, "r");
	if (!rds->tx_hexrds_file) {
		LOGP(DRADIO, LOGL_ERROR, "RDS TX: Cannot open hexrds input file '%s': %s\n",
		     filename, strerror(errno));
		return -1;
	}
	
	/* Get file size for loop detection */
	fseek(rds->tx_hexrds_file, 0, SEEK_END);
	rds->tx_file_size = ftell(rds->tx_hexrds_file);
	fseek(rds->tx_hexrds_file, 0, SEEK_SET);
	
	rds->tx_file_mode = 1;  /* hexrds mode */
	rds->tx_file_eof_logged = 0;
	rds->tx_file_groups_sent = 0;
	
	
	LOGP(DRADIO, LOGL_NOTICE, "RDS TX: Reading hexrds input from '%s' (%ld bytes), looping\n",
	     filename, rds->tx_file_size);
	return 0;
}

/* Set TX input file for bitstream format */
int rds_enc_set_tx_bitstream_file(rds_encoder_t *rds, const char *filename)
{
	/* Close any existing TX file */
	rds_enc_close_tx_file(rds);
	
	if (!filename)
		return 0;
	
	rds->tx_bitstream_file = fopen(filename, "rb");
	if (!rds->tx_bitstream_file) {
		LOGP(DRADIO, LOGL_ERROR, "RDS TX: Cannot open bitstream input file '%s': %s\n",
		     filename, strerror(errno));
		return -1;
	}
	
	/* Get file size for loop detection */
	fseek(rds->tx_bitstream_file, 0, SEEK_END);
	rds->tx_file_size = ftell(rds->tx_bitstream_file);
	fseek(rds->tx_bitstream_file, 0, SEEK_SET);
	
	rds->tx_file_mode = 2;  /* bitstream mode */
	rds->tx_bitstream_byte = 0;
	rds->tx_bitstream_bit_pos = 0;
	rds->tx_file_eof_logged = 0;
	rds->tx_file_groups_sent = 0;
	
	
	LOGP(DRADIO, LOGL_NOTICE, "RDS TX: Reading bitstream input from '%s' (%ld bytes), looping\n",
	     filename, rds->tx_file_size);
	return 0;
}

/* Read next group from hexrds file.
 * Returns 1 if group read successfully, 0 on EOF (will loop), -1 on error.
 * Populates blocks[4] with the 16-bit data words. */
static int rds_tx_read_hexrds_group(rds_encoder_t *rds, uint16_t blocks[4])
{
	char line[256];
	
	if (!rds->tx_hexrds_file)
		return -1;
	
	/* Read next line */
	if (!fgets(line, sizeof(line), rds->tx_hexrds_file)) {
		/* EOF - loop back to start */
		fseek(rds->tx_hexrds_file, 0, SEEK_SET);
		if (!rds->tx_file_eof_logged) {
			LOGP(DRADIO, LOGL_INFO, "RDS TX: hexrds file EOF, looping (%lu groups sent)\n",
			     (unsigned long)rds->tx_file_groups_sent);
			rds->tx_file_eof_logged = 1;
		}
		if (!fgets(line, sizeof(line), rds->tx_hexrds_file))
			return -1;  /* Empty file */
	}
	
	/* Parse "XXXX XXXX XXXX XXXX" format (ignore timestamp if present) */
	char b0[8], b1[8], b2[8], b3[8];
	if (sscanf(line, "%4s %4s %4s %4s", b0, b1, b2, b3) != 4) {
		/* Skip malformed lines */
		return 0;
	}
	
	/* Parse hex values (---- means missing block, use 0) */
	blocks[0] = (strcmp(b0, "----") == 0) ? 0 : (uint16_t)strtoul(b0, NULL, 16);
	blocks[1] = (strcmp(b1, "----") == 0) ? 0 : (uint16_t)strtoul(b1, NULL, 16);
	blocks[2] = (strcmp(b2, "----") == 0) ? 0 : (uint16_t)strtoul(b2, NULL, 16);
	blocks[3] = (strcmp(b3, "----") == 0) ? 0 : (uint16_t)strtoul(b3, NULL, 16);
	
	rds->tx_file_groups_sent++;
	rds->tx_file_eof_logged = 0;
	
	return 1;
}

/* Read next bit from bitstream file.
 * Returns 0 or 1 for the bit, -1 on error. */
static int rds_tx_read_bitstream_bit(rds_encoder_t *rds)
{
	if (!rds->tx_bitstream_file)
		return -1;
	
	/* Need to read a new byte? */
	if (rds->tx_bitstream_bit_pos == 0) {
		int c = fgetc(rds->tx_bitstream_file);
		if (c == EOF) {
			/* EOF - loop back to start */
			fseek(rds->tx_bitstream_file, 0, SEEK_SET);
			if (!rds->tx_file_eof_logged) {
				LOGP(DRADIO, LOGL_INFO, "RDS TX: bitstream file EOF, looping (%lu groups sent)\n",
				     (unsigned long)rds->tx_file_groups_sent);
				rds->tx_file_eof_logged = 1;
			}
			c = fgetc(rds->tx_bitstream_file);
			if (c == EOF)
				return -1;  /* Empty file */
		}
		rds->tx_bitstream_byte = (uint8_t)c;
		rds->tx_bitstream_bit_pos = 8;
	}
	
	/* Extract MSB first */
	rds->tx_bitstream_bit_pos--;
	int bit = (rds->tx_bitstream_byte >> rds->tx_bitstream_bit_pos) & 1;
	
	return bit;
}

/* Generate group from TX file input.
 * Called by rds_generate_group when tx_file_mode is active.
 * Returns 1 if group generated from file, 0 if should fall back to normal generation.
 * NOTE: Bitstream mode (tx_file_mode==2) reads bits directly in rds_get_next_bit,
 *       so this function only handles hexrds mode (tx_file_mode==1). */
static int rds_generate_group_from_file(rds_encoder_t *rds)
{
	uint16_t blocks[4];
	uint32_t encoded_blocks[4];
	int rc;
	
	/* Bitstream mode reads bits directly - don't use this path */
	if (rds->tx_file_mode != 1)
		return 0;
	
	/* hexrds format - read and re-encode */
	rc = rds_tx_read_hexrds_group(rds, blocks);
	
	if (rc <= 0)
		return 0;  /* Error or skip, fall back to normal generation */

	/* (the TX log decoder sees it in rds_group_sent) */

	/* Encode blocks with CRC and offset words */
	encoded_blocks[0] = rds_block_encode(blocks[0], RDS_OFFSET_A, 0);
	encoded_blocks[1] = rds_block_encode(blocks[1], RDS_OFFSET_B, 0);
	/* Block C offset depends on version (A or B) */
	int version = (blocks[1] >> 11) & 1;
	encoded_blocks[2] = rds_block_encode(blocks[2], version ? RDS_OFFSET_Cp : RDS_OFFSET_C, 0);
	encoded_blocks[3] = rds_block_encode(blocks[3], RDS_OFFSET_D, 0);
	
	/* Pack into group buffer */
	rds_group_pack(encoded_blocks, rds->group_buffer, 0);
	
	rds->group_sequence++;
	rds->group_bit_pos = 0;
	
	return 1;
}


/* ==================== RDS2 ENCODER (PLACEHOLDER) ====================
 *
 * RDS2 (IEC 62106-2:2021) extends RDS with 3 additional BPSK subcarriers:
 *
 *   Stream 1:  57.0 kHz   (original RDS, 3 x 19 kHz pilot, phase-locked)
 *   Stream 2:  66.5 kHz   (NOT a pilot harmonic, free-running)
 *   Stream 3:  71.25 kHz  (NOT a pilot harmonic, free-running)
 *   Stream 4:  76.0 kHz   (4 x 19 kHz pilot, can be phase-locked)
 *
 * IMPLEMENTATION NOTES:
 * ---------------------
 * 1. Each stream runs at 1187.5 bps (same as original RDS)
 * 2. Combined bitrate: 4 x 1187.5 = 4750 bps
 * 3. Streams 2 & 3 frequencies are NOT harmonics of pilot:
 *    - 66.5 kHz = 19 kHz x 3.5   (fractional)
 *    - 71.25 kHz = 19 kHz x 3.75 (fractional)
 *    Therefore, they cannot be derived from pilot phase multiplication.
 *    They require independent NCOs (Numerically Controlled Oscillators).
 * 
 * 4. Stream 4 at 76 kHz = 4 x 19 kHz CAN be pilot-locked.
 *
 * GROUP TYPE C:
 * -------------
 * RDS2 streams 2-4 use a new "Group Type C" structure optimized for:
 * - Extended RadioText (eRT): 128 bytes UTF-8
 * - Long PS names via Group 15A
 * - RDS2 File Transfer (RFT): up to 163 KB files
 * - IPv6 address transmission for hybrid FM/IP linking
 *
 * INJECTION LEVELS:
 * -----------------
 * Each additional RDS2 stream typically uses same injection as original:
 * - IEC recommends +/-2.0 kHz per stream (~2.7% of +/-75 kHz)
 * - Total RDS2 deviation: up to +/-8 kHz (all 4 streams)
 *
 * REAL-WORLD NOTES:
 * -----------------
 * - RDS2 receiver adoption is very limited (as of 2024)
 * - Most car radios don't decode streams 2-4
 * - Mainly useful for future-proofing or specific ODA applications
 *
 * TODO: Implement rds2_encoder_t with:
 *       - 3 additional BPSK modulators
 *       - Group Type C data structures
 *       - UTF-8 RadioText/PS encoding
 *       - RFT file transfer protocol
 * ===================================================================== */

#if 0  /* RDS2 encoder stub - enable when implementing */

typedef struct rds2_encoder {
	/* Stream 2-4 oscillator phases (66.5, 71.25, 76 kHz) */
	double		stream2_phase;
	double		stream2_phasestep;
	double		stream3_phase;
	double		stream3_phasestep;
	double		stream4_phase;
	double		stream4_phasestep;
	
	/* Extended RadioText (UTF-8, 128 bytes) */
	char		ert[129];
	int		ert_segment;
	
	/* Group Type C data buffers */
	uint8_t		group_c_buffer[13];
	int		group_c_bit_pos;
} rds2_encoder_t;

int rds2_encoder_init(rds2_encoder_t *rds2, double samplerate)
{
	memset(rds2, 0, sizeof(*rds2));
	
	/* Initialize oscillators for non-harmonic frequencies */
	rds2->stream2_phasestep = 2.0 * M_PI * RDS2_STREAM2_FREQ / samplerate;
	rds2->stream3_phasestep = 2.0 * M_PI * RDS2_STREAM3_FREQ / samplerate;
	rds2->stream4_phasestep = 2.0 * M_PI * RDS2_STREAM4_FREQ / samplerate;
	
	return 0;
}

void rds2_encoder_process(rds2_encoder_t *rds2, sample_t *samples, int num,
			  double pilot_phase, double pilot_phasestep)
{
	/* 
	 * For each sample:
	 * 1. Generate BPSK for stream 2 at 66.5 kHz (free-running)
	 * 2. Generate BPSK for stream 3 at 71.25 kHz (free-running)
	 * 3. Generate BPSK for stream 4 at 76 kHz (4 x pilot_phase)
	 * 4. Sum all three with appropriate injection levels
	 */
	(void)rds2;
	(void)samples;
	(void)num;
	(void)pilot_phase;
	(void)pilot_phasestep;
}

#endif /* RDS2 encoder stub */

/* ==================== RDS DECODER ==================== */

/* Forward Error Correction (FEC) per IEC 62106 Annex B */
/* Offset words (Table B.1) - index 0=A, 1=B, 2=C, 3=D, 4=C' (type-B block 3).
 * C (0x168) and C' (0x350) have DIFFERENT offset words and therefore different
 * syndromes, so C' needs its own FEC table - it is NOT covered by C. */
static const uint16_t RDS_OFFSET_WORDS[5] = {
	0x0FC, /* A  - index 0 */
	0x198, /* B  - index 1 */
	0x168, /* C  - index 2 */
	0x1B4, /* D  - index 3 */
	0x350  /* C' - index 4 (block 3 of version-B groups) */
};

/* FEC Lookup Table Entry */
typedef struct {
	uint16_t syndrome;
	uint32_t error_vector;
} rds_fec_entry_t;

/* Pre-computed FEC lookup tables (one per offset) */
/* Each table contains syndromes for 1-bit and 2-bit burst errors.
 * The shortened cyclic code could correct bursts up to 5 bits, but correction
 * is DELIBERATELY restricted to spans <=2 bits per the IEC 62106 / EN 50067
 * receiver recommendation (Kopitz & Marks, "RDS: The Radio Data System", p.224):
 * longer-burst correction causes mis-framing on noisy mobile reception.
 * Do not widen without reason. */
#define FEC_TABLE_SIZE 52  /* 26 * 2 patterns (1-bit + 2-bit) */
#define FEC_OFFSET_COUNT 5 /* A, B, C, D, C' */
static rds_fec_entry_t rds_fec_table[FEC_OFFSET_COUNT][FEC_TABLE_SIZE];
static int rds_fec_table_initialized = 0;

/* Initialize FEC lookup tables */
static void rds_fec_init(void)
{
	if (rds_fec_table_initialized) return;
	
	for (int offset_idx = 0; offset_idx < FEC_OFFSET_COUNT; offset_idx++) {
		int entry = 0;
		uint16_t offset_word = RDS_OFFSET_WORDS[offset_idx];
		
		/* 1-bit errors */
		for (int shift = 0; shift < 26; shift++) {
			uint32_t error_vector = (1U << shift);
			uint32_t test_block = error_vector ^ offset_word;
			uint16_t syndrome = rds_syndrome_calc(test_block);
			
			rds_fec_table[offset_idx][entry].syndrome = syndrome;
			rds_fec_table[offset_idx][entry].error_vector = error_vector;
			entry++;
		}
		
		/* 2-bit burst errors (adjacent bits) */
		for (int shift = 0; shift < 26; shift++) {
			uint32_t error_vector = (3U << shift) & 0x3FFFFFF;
			uint32_t test_block = error_vector ^ offset_word;
			uint16_t syndrome = rds_syndrome_calc(test_block);
			
			rds_fec_table[offset_idx][entry].syndrome = syndrome;
			rds_fec_table[offset_idx][entry].error_vector = error_vector;
			entry++;
		}
	}
	
	rds_fec_table_initialized = 1;
	LOGP(DRADIO, LOGL_DEBUG, "RDS FEC: Lookup tables initialized\n");
}

/* Try to correct 1-2 bit burst errors in a block */
/* Returns 1 if correction succeeded, 0 otherwise */
static int rds_correct_errors(uint32_t block, int expected_offset, uint32_t *corrected_out)
{
	if (!rds_fec_table_initialized) rds_fec_init();
	
	uint16_t syndrome = rds_syndrome_calc(block);
	
	/* Search for matching syndrome in the table for expected offset */
	for (int i = 0; i < FEC_TABLE_SIZE; i++) {
		if (rds_fec_table[expected_offset][i].syndrome == syndrome) {
			/* Found! XOR with error vector to correct */
			*corrected_out = block ^ rds_fec_table[expected_offset][i].error_vector;
			return 1;
		}
	}
	
	return 0; /* No correction found */
}


/* Soft correction of the block just received (rds->bit_time its last bit):
 * a wrong symbol flips two adjacent bits (differential decoding), symbol j
 * (0 the one before the block's first bit, 26 its last) the bits j - 1 and
 * j of the block (counted from its first). Up to two of the block's
 * weakest symbols are flipped, the result must have exactly the syndrome
 * of the expected offset; not when many symbols are weak (noise, not an
 * error burst), when a flipped symbol is not weak, or when another
 * candidate is about as likely. *flip_last: symbol 26 flipped, so the next
 * block's first bit is flipped too. */
#define rds_soft_k		7	/* the weakest symbols tried */
#define rds_soft_max_rel	0.8	/* a flipped symbol below this (of the mean strength) */
#define rds_soft_gate_rel	0.35	/* a weak symbol for the gate ... */
#define rds_soft_gate_n		8	/* ... and at most this many in the block */
#define rds_soft_margin		0.15	/* the second candidate this much less likely (sum of strengths) */

static int rds_soft_correct(rds_decoder_t *rds, uint32_t block, uint16_t want, uint32_t *out, int *flip_last)
{
	static uint32_t mask[27];
	static uint16_t syn[27];
	static int init;
	int idx[27], n = 0, weak = 0, k, a, b;
	float rel[27];
	uint16_t s0 = rds_syndrome_calc(block) ^ want;
	double best = 1e9, second = 1e9;
	uint32_t best_mask = 0;
	int best_last = 0;

	if (!init) {
		for (int j = 0; j < 27; j++) {
			/* bit j - 1 and j of the block, bit i from its first at register bit 25 - i */
			uint32_t m = 0;
			if (j >= 1) m |= 1U << (26 - j);
			if (j <= 25) m |= 1U << (25 - j);
			mask[j] = m;
			syn[j] = rds_syndrome_calc(m);
		}
		init = 1;
	}
	for (int j = 0; j < 27; j++) {
		rel[j] = rds->sym_rel[(rds->bit_time - 26 + j) & 63];
		if (rel[j] < rds_soft_gate_rel)
			weak++;
		idx[n++] = j;
	}
	if (weak > rds_soft_gate_n)
		return 0;
	/* the k weakest */
	k = (int)rds_soft_k;
	for (a = 0; a < k; a++)
		for (b = a + 1; b < 27; b++)
			if (rel[idx[b]] < rel[idx[a]]) {
				int t = idx[a]; idx[a] = idx[b]; idx[b] = t;
			}
	for (a = 0; a < k; a++) {
		if (rel[idx[a]] > rds_soft_max_rel)
			break;
		for (b = a; b < k; b++) {
			uint16_t s;
			double cost;

			if (b > a && rel[idx[b]] > rds_soft_max_rel)
				break;
			s = syn[idx[a]] ^ ((b > a) ? syn[idx[b]] : 0);
			if (s != s0)
				continue;
			cost = rel[idx[a]] + ((b > a) ? rel[idx[b]] : 0.0);
			if (cost < best) {
				second = best;
				best = cost;
				best_mask = mask[idx[a]] ^ ((b > a) ? mask[idx[b]] : 0);
				best_last = (idx[a] == 26) || (b > a && idx[b] == 26);
			} else if (cost < second)
				second = cost;
		}
	}
	if (best >= 1e9 || second - best < rds_soft_margin)
		return 0;
	*out = block ^ best_mask;
	*flip_last = best_last;
	return 1;
}

/* Check syndrome for block offset detection */
static int rds_check_syndrome(uint32_t block, uint16_t *offset_out)
{
	uint16_t syndrome = rds_syndrome_calc(block);
	
	/* Check against known syndromes */
	if (syndrome == RDS_SYNDROME_A) { *offset_out = 0; return 1; }
	if (syndrome == RDS_SYNDROME_B) { *offset_out = 1; return 1; }
	if (syndrome == RDS_SYNDROME_C) { *offset_out = 2; return 1; }
	if (syndrome == RDS_SYNDROME_Cp) { *offset_out = 2; return 1; } /* C' */
	if (syndrome == RDS_SYNDROME_D) { *offset_out = 3; return 1; }
	
	return 0; /* No valid offset */
}

/* ============================================================
 * RT+ (RadioText Plus) Decoder
 * IEC 62106-6: Content-type tagging for RadioText
 * ============================================================ */

static int rds_block_received(uint8_t status)
{
	return status == RDS_STATUS_VALID || status == RDS_STATUS_CORRECTED;
}

/* Decode RT+ ODA group (IEC 62106-6 A.5.3, A.7)
 *
 * Receiver state machine:
 *   - item_toggle change -> new Item started. Archive/discard old Item-category
 *     tags, begin collecting for new Item (A.5.3 note 3).
 *   - item_running 1->0 -> Item ended (e.g. news break, jingle).
 *   - item_running 0->1 -> Item started.
 *   - RT A/B flag change is handled in Group 2A/2B decoder, which invalidates
 *     old tags (they reference positions in the old RadioText).
 *   - toggle and running are independent from tag content (A.5.3 note 2).
 */
static void rds_decode_rtplus(rds_decoder_t *rds, const uint16_t *blocks,
                               const uint8_t *status, rds_rtplus_decoder_t *rtplus,
                               const rds_oda_app_t *oda)
{
	uint16_t b2 = blocks[1];
	uint16_t b3 = blocks[2];
	uint16_t b4 = blocks[3];
	
	rds_rtplus_tag_t before[2];
	
	/* Extract toggle and item_running from Block B */
	uint8_t toggle = (b2 & RDS_RTPLUS_TOGGLE_MASK) >> RDS_RTPLUS_TOGGLE_BIT;
	uint8_t item_running = (b2 & RDS_RTPLUS_ITEM_RUNNING_MASK) >> RDS_RTPLUS_ITEM_RUNNING_BIT;
	
	/* Update registration info from 3A message if available */
	if (oda) {
		rtplus->cb = (oda->message & RDS_RTPLUS_3A_CB_MASK) >> RDS_RTPLUS_3A_CB_BIT;
		rtplus->scb = (oda->message & RDS_RTPLUS_3A_SCB_MASK) >> RDS_RTPLUS_3A_SCB_SHIFT;
		rtplus->template_num = oda->message & RDS_RTPLUS_3A_TEMPLATE_MASK;
		rtplus->carrier_group = oda->carrier_group;
		rtplus->registered = 1;
	}
	
	/* Log state transitions per IEC 62106-6 A.5.3 */
	if (toggle != rtplus->toggle) {
		/* item_toggle changed -> new Item (A.5.3 note 3:
		 * "group all RT content types of category Item sent for one item") */
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS RT+: item_toggle changed %d->%d (new Item)\n",
			     rtplus->toggle, toggle);
		rtplus->toggle = toggle;
	}
	if (item_running != rtplus->item_running) {
		/* item_running changed independently from tags (A.5.3 note 2) */
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS RT+: item_running changed %d->%d\n",
			     rtplus->item_running, item_running);
		rtplus->item_running = item_running;
	}
	
	/* Extract tags from this group */
	memcpy(before, rtplus->tags, sizeof(before));
	rtplus->tag_count = 0;
	
	/* Extract tag1 if Block C is valid */
	if (rds_block_received(status[2])) {
		rds_rtplus_tag_t *tag1 = &rtplus->tags[0];
		
		/* Tag1 content_type: 6 bits split across B2[2:0] and B3[15:13] */
		uint8_t ct_high = (b2 & RDS_RTPLUS_TAG1_CT_HIGH_MASK) >> RDS_RTPLUS_TAG1_CT_HIGH_BITS;
		uint8_t ct_low = (b3 & RDS_RTPLUS_TAG1_CT_LOW_MASK) >> RDS_RTPLUS_TAG1_CT_LOW_SHIFT;
		tag1->content_type = (ct_high << RDS_RTPLUS_TAG1_CT_HIGH_SHIFT) | ct_low;
		
		/* Tag1 start: 6 bits from B3[12:7] */
		tag1->start = (b3 & RDS_RTPLUS_TAG1_START_MASK) >> RDS_RTPLUS_TAG1_START_SHIFT;
		
		/* Tag1 length: 6 bits from B3[6:1], stored as length-1 */
		tag1->length = ((b3 & RDS_RTPLUS_TAG1_LEN_MASK) >> RDS_RTPLUS_TAG1_LEN_SHIFT) + 1;
		
		rtplus->tag_count = 1;
		
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS RT+: Tag1 type=%d start=%d len=%d\n",
			     tag1->content_type, tag1->start, tag1->length);
		
		/* Extract tag2 if Block D is valid */
		if (rds_block_received(status[3])) {
			rds_rtplus_tag_t *tag2 = &rtplus->tags[1];
			
			/* Tag2 content_type: 6 bits from B3[0] (high bit) + B4[15:11] (low 5 bits) */
			uint32_t combined = ((uint32_t)b3 << 16) | b4;
			tag2->content_type = (combined >> 11) & 0x3F;  /* 6 bits starting at bit 11 */
			
			/* Tag2 start: 6 bits from B4[10:5] */
			tag2->start = (b4 & RDS_RTPLUS_TAG2_START_MASK) >> RDS_RTPLUS_TAG2_START_SHIFT;
			
			/* Tag2 length: 5 bits from B4[4:0], stored as length-1 */
			tag2->length = ((b4 & RDS_RTPLUS_TAG2_LEN_MASK) >> RDS_RTPLUS_TAG2_LEN_SHIFT) + 1;
			
			rtplus->tag_count = 2;
			
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS RT+: Tag2 type=%d start=%d len=%d\n",
				     tag2->content_type, tag2->start, tag2->length);
		}
	}
	
	if (rtplus->tag_count == 2) {
		if (memcmp(before, rtplus->tags, sizeof(before))) {
			rtplus->repeats = 0;
			rtplus->text_segments = 0;
		}
		if (rtplus->repeats < 2)
			rtplus->repeats++;
		/* RT: the first ones after its A/B flag has changed; later ones when they
		 * come again, else they are those of the next text */
		if (rtplus == &rds->rtplus && (!rtplus->text_tag_count || rtplus->repeats == 2)) {
			memcpy(rtplus->text_tags, rtplus->tags, sizeof(rtplus->text_tags));
			rtplus->text_tag_count = 2;
		}
	}

	rtplus->timestamp = get_time_t();
	
	if (rds->verbose && rtplus->tag_count > 0) {
		const char *oda_name = (oda && oda->aid == RDS_ODA_AID_ERT_PLUS) ? "eRT+" : "RT+";
		LOGP(DRADIO, LOGL_INFO, "RDS %s: toggle=%d running=%d tags=%d\n",
		     oda_name, rtplus->toggle, rtplus->item_running, rtplus->tag_count);
		for (int i = 0; i < rtplus->tag_count; i++) {
			const char *ct_name = rds_get_rtplus_content_type(rtplus->tags[i].content_type);
			LOGP(DRADIO, LOGL_INFO, "  Tag%d: type=%d (%s) start=%d len=%d\n",
			     i + 1, rtplus->tags[i].content_type, ct_name ? ct_name : "Unknown",
			     rtplus->tags[i].start, rtplus->tags[i].length);
		}
	}
}

/* ============================================================
 * eRT (Enhanced RadioText) Decoder
 * RDS2 / IEC 62106-2: 128-byte RadioText with UTF-8/UCS-2
 * ============================================================ */

/* Decode eRT ODA group
 * Decodes 128-byte eRT text segments (32 segments x 4 bytes)
 */
/* The settings of the text from its registration in group 3A: encoding, direction, character table, carrier group */
static void rds_ert_registration(rds_decoder_t *rds, rds_ert_decoder_t *ert, const rds_oda_app_t *oda)
{
	uint16_t msg = oda->message;
	
	/* Validate marker bits according to IEC 62106-6 spec:
	 * b0: encoding (0=UCS-2, 1=UTF-8) - valid values: 0 or 1
	 * b1: direction (0=LTR) - must be 0 per spec
	 * b2-b5: chartable - must be RDS_ERT_CHARTABLE_E3 for backwards compatibility
	 * b6-b15: RFU - must be 0
	 */
	uint16_t rfu_bits = msg & RDS_ERT_3A_RFU_MASK;
	uint8_t direction = (msg & RDS_ERT_3A_DIRECTION_MASK) >> RDS_ERT_3A_DIRECTION_BIT;
	uint8_t chartable = (msg & RDS_ERT_3A_CHARTABLE_MASK) >> RDS_ERT_3A_CHARTABLE_SHIFT;
	
	if (rfu_bits != 0 || direction != 0 || chartable != RDS_ERT_CHARTABLE_E3) {
		if (rds->verbose || rds->debug) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS eRT: Unexpected marker bits in 3A message 0x%04X: "
			     "direction=%d (expected 0), chartable=%d (expected %d=E3), RFU=0x%04X (expected 0x0000)\n",
			     msg, direction, chartable, RDS_ERT_CHARTABLE_E3, rfu_bits);
		}
		if (rds->debug) {
			LOGP(DRADIO, LOGL_DEBUG, "RDS eRT: Marker bit validation - "
			     "b0=%d, b1=%d, b2-b5=%d, b6-b15=0x%04X\n",
			     (msg & RDS_ERT_3A_ENCODING_MASK) >> RDS_ERT_3A_ENCODING_BIT,
			     direction, chartable, rfu_bits);
			if (chartable != RDS_ERT_CHARTABLE_E3) {
				LOGP(DRADIO, LOGL_DEBUG, "RDS eRT: Non-zero chartable value %d received "
				     "(expected %d=E3). Character mapping not implemented for non-zero chartable values.\n",
				     chartable, RDS_ERT_CHARTABLE_E3);
			}
		}
	}
	
	ert->encoding = (msg & RDS_ERT_3A_ENCODING_MASK) >> RDS_ERT_3A_ENCODING_BIT;
	ert->direction = direction;  /* Should be 0, but decode what we receive */
	ert->chartable = chartable;  /* Store raw value as received */
	ert->carrier_group = oda->carrier_group;
	ert->registered = 1;
}

/* The end of the text: a carriage return with all segments up to it, or all 32 segments.
 * Returns 1 when the text is complete; *text_len is its length in bytes (0: no carriage return yet) */
static int rds_ert_text_end(const rds_ert_decoder_t *ert, int segments_count, size_t *text_len)
{
	/* Detect eRT completion - either received CR terminator or all 32 segments */
	int ert_complete = 0;
	
	/* Find CR terminator position */
	for (size_t i = 0; i < RDS_ERT_LENGTH; i++) {
		if (ert->ert[i] == 0x0D) {
			*text_len = i;
			/* Check if we have all segments up to and including the CR */
			int needed_segments = (*text_len + RDS_ERT_BYTES_PER_SEGMENT) / RDS_ERT_BYTES_PER_SEGMENT;
			int have_all = 1;
			for (int s = 0; s < needed_segments && s < RDS_ERT_SEGMENTS; s++) {
				if (!(ert->segments_received & (1U << s))) {
					have_all = 0;
					break;
				}
			}
			if (have_all) {
				ert_complete = 1;
			}
			break;
		}
	}
	
	/* Also complete if all 32 segments received without CR */
	if (!ert_complete && segments_count == RDS_ERT_SEGMENTS) {
		ert_complete = 1;
		*text_len = RDS_ERT_LENGTH;
	}

	return ert_complete;
}

/* A complete text kept as the last good one, and its tags taken when all of the text came after them */
static void rds_ert_keep_complete(rds_decoder_t *rds, rds_ert_decoder_t *ert, int ert_complete, size_t text_len, int segments_count)
{
	/* Save last-known-good state when complete */
	if (ert_complete && (!rds->ert_has_complete || rds->ert_dec_complete.encoding != ert->encoding
	 || memcmp(rds->ert_dec_complete.ert, ert->ert, sizeof(ert->ert)))) {
		memcpy(&rds->ert_dec_complete, ert, sizeof(rds_ert_decoder_t));
		rds->ert_has_complete = 1;
		rds->ert_plus.text_tag_count = 0;
		
		/* Also save eRT+ tags if available */
		if (rds->ert_plus.tag_count > 0) {
			memcpy(&rds->ert_plus_complete, &rds->ert_plus, sizeof(rds_rtplus_decoder_t));
			rds->ert_plus_has_complete = 1;
		}
		
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS eRT: Complete reception saved (len=%zu, %d segments)\n",
			     text_len, segments_count);
	}
	
	/* the tags belong to the text when all of it has come after them */
	if (ert_complete && rds->ert_plus.tag_count == 2) {
		uint32_t needed = 0xFFFFFFFFU >> (RDS_ERT_SEGMENTS - 1 - ((text_len < RDS_ERT_LENGTH) ? text_len / RDS_ERT_BYTES_PER_SEGMENT : RDS_ERT_SEGMENTS - 1));

		if ((rds->ert_plus.text_segments & needed) == needed) {
			memcpy(rds->ert_plus.text_tags, rds->ert_plus.tags, sizeof(rds->ert_plus.text_tags));
			rds->ert_plus.text_tag_count = 2;
		}
	}
}

/* The log line of the text as far as it is received */
static void rds_ert_log(rds_decoder_t *rds, const rds_ert_decoder_t *ert, int ert_complete, size_t text_len, int segments_count)
{
	char ert_display[513];  /* 128 bytes * 4 bytes UTF-8 max + 1 */
	size_t display_len = 0;
	const char *status_str = ert_complete ? "COMPLETE" : "INCOMPLETE";
	
	/* Convert eRT to display-safe UTF-8 with sanitization
	 * Use sanitize_utf8 to replace invalid/incomplete sequences with ? */
	if (ert->encoding == RDS_ERT_ENCODING_UTF8) {
		/* UTF-8: sanitize to replace invalid/incomplete sequences */
		display_len = rds_sanitize_utf8((const char *)ert->ert, 
		                                 ert_complete ? text_len : RDS_ERT_LENGTH,
		                                 ert_display, sizeof(ert_display));
	} else {
		/* UCS-2: convert to UTF-8 for display */
		display_len = rds_ucs2_to_utf8(ert->ert, 
		                                ert_complete ? text_len : RDS_ERT_LENGTH,
		                                ert_display, sizeof(ert_display));
	}
	
	LOGP(DRADIO, LOGL_INFO, "RDS eRT: seg=%d/%d encoding=%s direction=%s status=%s "
	     "text_len=%zu text=\"%.*s\"\n",
	     segments_count, RDS_ERT_SEGMENTS,
	     ert->encoding == RDS_ERT_ENCODING_UTF8 ? "UTF-8" : "UCS-2",
	     ert->direction == RDS_ERT_DIR_RTL ? "RTL" : "LTR",
	     status_str, text_len, (int)display_len, ert_display);
	
	/* Debug: Show incomplete reception details */
	if (rds->debug && !ert_complete) {
		LOGP(DRADIO, LOGL_DEBUG, "RDS eRT: Incomplete reception - %d/%d segments received, "
		     "CR terminator: %s\n",
		     segments_count, RDS_ERT_SEGMENTS,
		     text_len > 0 ? "found" : "not found");
	}
}

static void rds_decode_ert(rds_decoder_t *rds, const uint16_t *blocks,
                            const uint8_t *status, const rds_oda_app_t *oda)
{
	rds_ert_decoder_t *ert = &rds->ert_dec;
	uint16_t b2 = blocks[1];
	uint16_t b3 = blocks[2];
	uint16_t b4 = blocks[3];
	int c_received = rds_block_received(status[2]), d_received = rds_block_received(status[3]);
	
	/* Update registration info from 3A message if available */
	if (oda)
		rds_ert_registration(rds, ert, oda);
	
	/* Extract segment address (0-31) from Block B */
	int seg = b2 & RDS_ERT_SEGMENT_MASK;
	int pos = seg * RDS_ERT_BYTES_PER_SEGMENT;
	
	if (pos >= RDS_ERT_LENGTH) {
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS eRT: Invalid segment %d (max %d)\n",
			     seg, RDS_ERT_SEGMENTS - 1);
		return;
	}
	
	/* a segment with other bytes than before belongs to a new text, there is no flag for it */
	if ((c_received && ert->ert_status[pos] != RDS_STATUS_NONE && ((ert->ert[pos] << 8) | ert->ert[pos + 1]) != b3)
	 || (d_received && ert->ert_status[pos + 2] != RDS_STATUS_NONE && ((ert->ert[pos + 2] << 8) | ert->ert[pos + 3]) != b4)) {
		memset(ert->ert, 0, sizeof(ert->ert));
		memset(ert->ert_status, RDS_STATUS_NONE, sizeof(ert->ert_status));
		ert->segments_received = 0;
		rds->ert_plus.text_segments = 0;
	}

	/* Update eRT bytes if blocks are valid */
	if (c_received) {
		ert->ert[pos] = (b3 >> 8) & 0xFF;
		ert->ert[pos + 1] = b3 & 0xFF;
		ert->ert_status[pos] = status[2];
		ert->ert_status[pos + 1] = status[2];
	}
	
	if (d_received) {
		ert->ert[pos + 2] = (b4 >> 8) & 0xFF;
		ert->ert[pos + 3] = b4 & 0xFF;
		ert->ert_status[pos + 2] = status[3];
		ert->ert_status[pos + 3] = status[3];
	}
	
	if (ert->ert_status[pos] != RDS_STATUS_NONE && ert->ert_status[pos + 2] != RDS_STATUS_NONE)
		ert->segments_received |= (1U << seg);
	if (c_received && d_received)
		rds->ert_plus.text_segments |= (1U << seg);

	/* Add NUL terminator */
	ert->ert[RDS_ERT_LENGTH] = '\0';
	ert->timestamp = get_time_t();
	
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS eRT: seg=%d pos=%d-%d encoding=%s direction=%s\n",
		     seg, pos, pos + 3,
		     ert->encoding == RDS_ERT_ENCODING_UTF8 ? "UTF-8" : "UCS-2",
		     ert->direction == RDS_ERT_DIR_RTL ? "RTL" : "LTR");
	
	/* Check if all segments received */
	int segments_count = 0;
	for (int i = 0; i < RDS_ERT_SEGMENTS; i++) {
		if (ert->segments_received & (1U << i))
			segments_count++;
	}
	
	size_t text_len = 0;
	int ert_complete = rds_ert_text_end(ert, segments_count, &text_len);

	rds_ert_keep_complete(rds, ert, ert_complete, text_len, segments_count);

	/* Display eRT status and text (verbose/debug logging) */
	if (rds->verbose || rds->debug)
		rds_ert_log(rds, ert, ert_complete, text_len, segments_count);
}

/* Decode a complete group */
/* Helper to write a 16-bit value as 4 hex chars */
static void write_hex16(FILE *f, uint16_t val)
{
	static const char hex[] = "0123456789ABCDEF";
	fputc(hex[(val >> 12) & 0xF], f);
	fputc(hex[(val >> 8) & 0xF], f);
	fputc(hex[(val >> 4) & 0xF], f);
	fputc(hex[val & 0xF], f);
}

/* Battery saving interval sync from 1A block B bits B1/B0 (EN 50067 M.2.1.3):
 *   1A number:  1  2   3   4   5   6+
 *   B1:         1  1   0   0   0   0
 *   B0:         0  J3  J2  J1  J0  1   (J3..J0 = BCD interval number)
 * In interval 0 the first 1A is replaced by 4A, so a B1=1 that follows a
 * 4A is 1A number 2. A receiver is out of sync when the interval marking
 * is not the one expected. */
static void rds_paging_dec_interval_sync(rds_decoder_t *rds, uint8_t b1b0)
{
	rds_paging_dec_t *pd = &rds->paging_dec;
	uint8_t b1 = (b1b0 >> 1) & 1, b0 = b1b0 & 1;

	if (b1) {
		if (pd->sync_prev_b1 && pd->sync_k == 1) {
			pd->sync_k = 2;		/* 2nd marker after 1A #1 */
		} else if (pd->sync_after_4a) {
			pd->sync_k = 2;		/* 2nd marker of interval 0, 1st was 4A */
		} else {
			pd->sync_k = 1;		/* 1st marker */
			if (b0 && rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 1A: 1st interval marker with B0=1 (expected 0)\n");
		}
		if (pd->sync_k == 2)
			pd->sync_j = b0;	/* J3 */
	} else if (pd->sync_k >= 2 && pd->sync_k <= 4) {
		pd->sync_k++;
		pd->sync_j = (pd->sync_j << 1) | b0;	/* J2, J1, J0 */
		if (pd->sync_k == 5) {
			uint8_t iv = pd->sync_j & 0x0F;

			if (iv > 9) {
				LOGP(DRADIO, LOGL_NOTICE, "RDS 1A: invalid interval marking J=%X\n", iv);
				pd->sync_ivalid = 0;
			} else {
				if (pd->sync_ivalid && iv != (pd->sync_interval + 1) % 10)
					LOGP(DRADIO, LOGL_NOTICE, "RDS 1A: interval I%u, expected I%u: interval sync lost\n",
					     iv, (pd->sync_interval + 1) % 10);
				else if (!pd->sync_ivalid)
					LOGP(DRADIO, LOGL_NOTICE, "RDS 1A: interval sync: I%u\n", iv);
				else if (rds->verbose)
					LOGP(DRADIO, LOGL_INFO, "RDS 1A: interval I%u\n", iv);
				pd->sync_interval = iv;
				pd->sync_ivalid = 1;
			}
		}
	} else if (pd->sync_k >= 5) {
		if (pd->sync_k < 255)
			pd->sync_k++;
		if (!b0 && rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 1A: excess 1A with B0=0 (expected 1)\n");
	} else {
		pd->sync_k = 0;	/* B1=0 without a marker before: wait for the next interval */
	}
	pd->sync_prev_b1 = b1;
	pd->sync_after_4a = 0;
}

/* Receiver paging auto: does the station signal paging? Each good 1A tells:
 *   basic paging:    the transmitter network group designation, RPC bits
 *                    4-2 in block B, is not 0 (EN 50067 M.2.1.1.2, Table M.1:
 *                    "000 = No basic paging on channel")
 *   enhanced paging: the OPC in block C of variant 0 or 2 is not 0 (M.3.2.2:
 *                    "zero ... means that enhanced paging protocol is not
 *                    implemented on the channel"); an enhanced-only network
 *                    sends designation 0 (M.3.2)
 * A 1A with either signals paging; one with designation 0 and an OPC of 0 in
 * its block C signals none; others (designation 0, no variant 0 / 2 block C)
 * tell nothing. One signalling 1A from a block without correction, or
 * RDS_RX_PAGING_CONFIRM in a row, start the decode; RDS_RX_PAGING_CONFIRM
 * signalling none in a row end it. */
static void rds_paging_dec_detect(rds_decoder_t *rds, uint8_t rpc, uint16_t b3)
{
	int desig_ok = rds->block_status[1] <= RDS_STATUS_CORRECTED;
	int variant = (b3 & RDS_1A_VARIANT_MASK) >> RDS_1A_VARIANT_SHIFT;
	int opc_ok = (rds->group_mask & (1<<2)) && rds->block_status[2] <= RDS_STATUS_CORRECTED &&
		     (variant == RDS_1A_VARIANT_ECC || variant == RDS_1A_VARIANT_PAGER);
	uint8_t desig = RDS_PAGING_RPC_DESIG(rpc), opc = (b3 >> 8) & 0x0F;
	int signals;

	if (rds->paging_mode != RDS_RX_PAGING_AUTO)
		return;
	if ((desig_ok && desig) || (opc_ok && opc))
		signals = 1;
	else if (desig_ok && opc_ok)
		signals = 0;
	else
		return;		/* tells nothing */
	if (signals) {
		/* from a block without correction at once: the first call follows
		 * the first 1A by a few groups (France Culture capture) */
		int clean = (desig_ok && desig && rds->block_status[1] == RDS_STATUS_VALID) ||
			    (opc_ok && opc && rds->block_status[2] == RDS_STATUS_VALID);

		rds->paging_seen = (rds->paging_seen > 0) ? rds->paging_seen + 1 : 1;
		if (clean)
			rds->paging_seen = RDS_RX_PAGING_CONFIRM;
		if (rds->paging_seen >= RDS_RX_PAGING_CONFIRM && !rds->paging_enabled) {
			rds->paging_enabled = 1;
			rds->paging_detect_desig = desig;
			rds->paging_detect_opc = opc_ok ? (opc ? 1 : 0) : -1;
			rds_changed(rds, RDS_CHANGE_PAGING_DETECTED);
		}
	} else {
		rds->paging_seen = (rds->paging_seen < 0) ? rds->paging_seen - 1 : -1;
		if (-rds->paging_seen >= RDS_RX_PAGING_CONFIRM && rds->paging_enabled) {
			rds->paging_enabled = 0;
			rds->paging_dec.rpc_valid = 0;
			rds->paging_dec.opc_valid = 0;
			rds_changed(rds, RDS_CHANGE_PAGING_LOST);
		}
	}
	if (rds->paging_seen > RDS_RX_PAGING_CONFIRM)
		rds->paging_seen = RDS_RX_PAGING_CONFIRM;
	if (rds->paging_seen < -RDS_RX_PAGING_CONFIRM)
		rds->paging_seen = -RDS_RX_PAGING_CONFIRM;
}

/* The option that would decode paging the receiver does not decode now */
static const char *rds_paging_hint(const rds_decoder_t *rds)
{
	return (rds->paging_mode == RDS_RX_PAGING_AUTO) ? "--rds-rx-paging on" : "--rds-rx-paging on|auto";
}

/* 7A / 13A as paging. On: always (as before). Auto: paging signalled and the
 * group type not assigned to an ODA by 3A (EN 50067 Table 6: "Available when
 * not used for RP"; AID 0000 = the group's normal feature, 3.1.5.4). */
static int rds_paging_group(rds_decoder_t *rds, int group_code)
{
	const rds_oda_app_t *oda = &rds->oda_apps[group_code];

	if (!rds->paging_enabled)
		return 0;
	if (rds->paging_mode == RDS_RX_PAGING_ON)
		return 1;
	return !(oda->registered && oda->aid != 0x0000);
}

/*
 * What the decoder gives out goes to its sink (rds_decoder_set_sink) - the
 * codec (rds_decoder_bit, rds_decoder_feed_group) gives every bit and every
 * group, the decode the received fields and messages.
 */

/* A received bit */
static void rds_bit_received(rds_decoder_t *rds, int bit)
{
	if (rds->sink.bit)
		rds->sink.bit(rds->sink.arg, bit);
}

/* A received group: to the field decode (rds_decode_group), then to the
 * sink as received (the status says which blocks are bad) - also a group
 * without block B, whose type is unknown. */
static void rds_group_received(rds_decoder_t *rds)
{
	rds_decode_group(rds);

	if (rds->sink.group)
		rds->sink.group(rds->sink.arg, rds->blocks, rds->block_status, rds->group_mask);

	rds->groups_received++;
}

void rds_decoder_set_sink(rds_decoder_t *rds, const rds_decoder_sink_t *sink)
{
	if (sink)
		rds->sink = *sink;
	else
		memset(&rds->sink, 0, sizeof(rds->sink));
}

/* The display for a new station: nothing shown yet (init, reset) */
static void rds_display_new_station(struct rds_display_shown *shown)
{
	shown->pty = 0xFF;	/* fire INFO on first PTY */
	shown->ct_hour = 0xFF;
	shown->ct_minute = 0xFF;
	shown->ecc_mismatch = 0;
}

/* The display of a received field: shown when it differs from what was shown
 * last (a PTY once per new value, the clock time once per minute) */
static void rds_display_changed(const rds_decoder_t *rds, struct rds_display_shown *shown, enum rds_change what)
{
	switch (what) {
	case RDS_CHANGE_PTY:
		if (rds->pty != shown->pty) {
			LOGP(DRADIO, LOGL_INFO, "RDS PTY: %d (%s)\n",
			     rds->pty, rds_get_pty_name(rds->pty,
			         rds->force_rbds || RDS_IS_RBDS(rds->ecc)));
			shown->pty = rds->pty;
		}
		break;
	case RDS_CHANGE_CT:
#if defined(__GLIBC__) || defined(__linux__)
		/* the received time against the system's, every 4A (DEBUG) */
		{
			double delta = difftime(rds->ct_utc_timestamp, rds->ct_rx_sys_time);

			LOGP(DRADIO, LOGL_DEBUG, "RDS 4A: Time Delta: RX (UTC) is %.0f seconds %s system time\n",
			     fabs(delta), (delta >= 0) ? "ahead of" : "behind");
		}
		/* the user-readable report only when the displayed minute changes
		 * -- avoids one INFO line per 4A group (dozens/hour) */
		if (rds->ct_hour != shown->ct_hour || rds->ct_minute != shown->ct_minute) {
			int year, month, day;
			int tz_offset = rds->ct_offset;
			int local_hour = rds->ct_hour + (tz_offset / 2);
			int local_minute = rds->ct_minute + (tz_offset % 2) * 30;
			double delta = difftime(rds->ct_utc_timestamp, rds->ct_rx_sys_time);

			mjd_to_date(rds->ct_mjd, &year, &month, &day);
			if (local_minute >= 60) { local_minute -= 60; local_hour++; }
			if (local_minute < 0) { local_minute += 60; local_hour--; }
			if (local_hour >= 24) local_hour -= 24;
			if (local_hour < 0) local_hour += 24;
			LOGP(DRADIO, LOGL_INFO,
			     "RDS CT: %04d-%02d-%02dT%02d:%02dZ  Offset=%+.1fh"
			     "  Local=%02d:%02d  (Delta=%+.0fs)\n",
			     year, month, day, rds->ct_hour, rds->ct_minute,
			     tz_offset / 2.0,
			     local_hour, local_minute, delta);
			shown->ct_hour = rds->ct_hour;
			shown->ct_minute = rds->ct_minute;
		}
#endif
		break;
	case RDS_CHANGE_PS: {
		char ps_display[64];

		rds_text_to_display((const uint8_t *)rds->ps, 8, ps_display, sizeof(ps_display));
		/* INFO: always visible */
		LOGP(DRADIO, LOGL_INFO, "RDS PS: \"%s\" (#%d)\n", ps_display, rds->ps_changes);
		/* NOTICE: gated by --rds-verbose */
		if (rds->verbose)
			LOGP(DRADIO, LOGL_NOTICE, "RDS PS changed:   \"%s\" (#%d)\n", ps_display, rds->ps_changes);
		break;
	}
	case RDS_CHANGE_LPS: {
		/* Always at INFO (not gated on verbose) -- the Long PS
		 * equivalent of the PS INFO line */
		char display[RDS_LONG_PS_LEN + 1];

		rds_text_to_display((const uint8_t *)rds->long_ps, RDS_LONG_PS_LEN, display, sizeof(display));
		LOGP(DRADIO, LOGL_INFO, "RDS LPS: \"%s\"\n", display);
		break;
	}
	case RDS_CHANGE_RT_2A_END:
		/* the completed RT about to be replaced (if any) */
		if (rds->rt_2a[0] != ' ' && rds->rt_2a[0] != '\0') {
			char rt_disp[256];

			rds_text_to_display((const uint8_t *)rds->rt_2a, 64, rt_disp, sizeof(rt_disp));
			LOGP(DRADIO, LOGL_INFO, "RDS RT: \"%s\" (2A, A/B=%c)\n",
			     rt_disp, rds->rt_2a_ab ? 'B' : 'A');
		}
		break;
	case RDS_CHANGE_PAGING_DETECTED:
		LOGP(DRADIO, LOGL_NOTICE, "RDS 1A: station signals paging (designation %d, OPC %s), 7A / 13A decoded as paging\n",
		     rds->paging_detect_desig,
		     (rds->paging_detect_opc < 0) ? "not seen" : (rds->paging_detect_opc ? "set" : "0"));
		break;
	case RDS_CHANGE_PAGING_LOST:
		LOGP(DRADIO, LOGL_NOTICE, "RDS 1A: station no longer signals paging (designation 0, OPC 0)\n");
		break;
	case RDS_CHANGE_PAGING_RPC: {
		char rpc_buf[80];

		LOGP(DRADIO, LOGL_NOTICE, "RDS 1A: Paging detected: %s\n",
		     rds_paging_rpc_desc(rds->paging_dec.rpc, rpc_buf, sizeof(rpc_buf)));
		break;
	}
	case RDS_CHANGE_PAGING_SI0:
		LOGP(DRADIO, LOGL_NOTICE, "RDS 1A: block D SI sub type 0: PAC=%u%s OPC=%u%s\n",
		     rds->paging_dec.si_pac, rds->paging_dec.si_pac ? "" : " (all areas)",
		     rds->paging_dec.si_opc, rds->paging_dec.si_opc ? "" : " (no enhanced paging)");
		break;
	case RDS_CHANGE_PAGING_SI1:
		LOGP(DRADIO, LOGL_NOTICE, "RDS 1A: block D SI sub type 1: ECC=0x%02X (%s)\n",
		     rds->paging_dec.si_ecc, rds_get_ecc_name(rds->paging_dec.si_ecc));
		break;
	case RDS_CHANGE_PAGING_OPC:
		if (rds->paging_dec.opc != 0)
			LOGP(DRADIO, LOGL_NOTICE, "RDS 1A: Enhanced paging detected: OPC=%d\n", rds->paging_dec.opc);
		else
			LOGP(DRADIO, LOGL_NOTICE, "RDS 1A: No enhanced paging (OPC=0)\n");
		break;
	case RDS_CHANGE_PAGING_PAC:
		LOGP(DRADIO, LOGL_NOTICE, "RDS 1A: Paging area: PAC=%d%s\n",
		     rds->paging_dec.pac, rds->paging_dec.pac ? "" : " (all areas)");
		break;
	case RDS_CHANGE_ECC:
		/* ECC vs mode mismatch (once, only for valid ECCs) */
		if (!shown->ecc_mismatch && rds_is_valid_ecc(rds->ecc)) {
			int ecc_is_rbds = rds_ecc_is_rbds(rds->ecc);
			if (rds->force_rbds && !ecc_is_rbds) {
				LOGP(DRADIO, LOGL_NOTICE, "RDS: --rbds forced but ECC=0x%02X (%s) "
				     "is not US/Canada/Mexico. Received stream is likely RDS.\n",
				     rds->ecc, rds_get_ecc_name(rds->ecc));
				shown->ecc_mismatch = 1;
			} else if (!rds->force_rbds && ecc_is_rbds) {
				LOGP(DRADIO, LOGL_NOTICE, "RDS: ECC=0x%02X (%s) indicates RBDS. "
				     "Use --rbds for US PTY names and callsign decoding.\n",
				     rds->ecc, rds_get_ecc_name(rds->ecc));
				shown->ecc_mismatch = 1;
			}
		}
		break;
	}
}

/* The decoder received a field: to the display, then to the consumer */
static void rds_changed(rds_decoder_t *rds, enum rds_change what)
{
	if (rds->sink.changed)
		rds->sink.changed(rds->sink.arg, rds, what);
}

/* Display of a received paging message: its log line(s) */
static void rds_paging_rx_log(const rds_paging_rx_msg_t *m)
{
	uint32_t a = m->address;
	const char *cname = mcc_name(m->country_code);

	switch (m->type) {
	case RDS_PAGING_TONE:
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: TONE addr=%02u-%04u flag=%s tone=%d tx=%s cnt=%d\n",
		     a / 10000, a % 10000, PAG_AB(m->ab_flag),
		     m->tonetype, PAG_R(m->r_flag), m->call_counter);
		break;
	case RDS_PAGING_NUM10:
	case RDS_PAGING_NUM18:
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: %s addr=%02u-%04u len=%d msg=\"%s\"\n",
		     (m->type == RDS_PAGING_NUM10) ? "NUM10" : "NUM18",
		     a / 10000, a % 10000, m->len, m->text);
		break;
	case RDS_PAGING_INTL15:
	case RDS_PAGING_INTLFUNC:
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: %s addr=%02u-%04u MCC=%d(%s) msg=\"%s\"\n",
		     (m->type == RDS_PAGING_INTL15) ? "INTL15" : "INTLFUNC",
		     a / 10000, a % 10000, m->country_code, cname ? cname : "?", m->text);
		break;
	default: {	/* ALPHA, VNUM, FUNCTIONS */
		char alpha_disp[RDS_PAGING_DISP_SIZE];
		const char *text = m->text;

		if (m->type == RDS_PAGING_ALPHA) {
			rds_text_to_display((const uint8_t *)m->text, m->len, alpha_disp, sizeof(alpha_disp));
			text = alpha_disp;
		}
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: %s addr=%02u-%04u len=%d %s tx=%s cnt=%d msg=\"%s\"\n",
		     rds_paging_type_name(m->type),
		     a / 10000, a % 10000, m->len,
		     PAG_NI(m->ni), PAG_R(m->r_flag), m->call_counter, text);
		if (m->ni && m->country_code)
			LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX:   international: MCC=%d (%s) OPC=%d\n",
			     m->country_code, cname ? cname : "unknown", m->opc);
	}
	}
}

/* A paging message is complete (pd->last_*): as a message to the display
 * and to the consumer (rds_decoder_set_paging_callback) */
static void rds_paging_received(rds_decoder_t *rds, uint8_t ab_flag)
{
	const rds_paging_dec_t *pd = &rds->paging_dec;
	rds_paging_rx_msg_t m;

	memset(&m, 0, sizeof(m));
	m.type = pd->last_type;
	m.address = pd->last_address;
	memcpy(m.text, pd->last_msg, sizeof(m.text));
	m.len = pd->last_msg_len;
	m.ab_flag = ab_flag;
	m.tonetype = pd->last_tonetype;
	m.ni = pd->last_ni;
	m.r_flag = pd->last_r_flag;
	m.call_counter = pd->last_call_counter;
	m.country_code = pd->last_country_code;
	m.opc = pd->last_opc;

	if (rds->sink.paging)
		rds->sink.paging(rds->sink.arg, &m);
}

/* Store a frequency (0.1 MHz) in the AF list of another network, once */
static void eon_af_store(rds_eon_entry_t *eon, uint16_t freq, uint8_t type)
{
	int i;

	for (i = 0; i < eon->af_count; i++) {
		if (eon->af[i] == freq && eon->af_type[i] == type)
			return;
	}
	eon_af_put(eon, freq, type);
}

/* A mapped pair: the variants 5 to 8 are the first to fourth FM frequency for one tuned frequency */
static void eon_mapped_store(rds_decoder_t *rds, rds_eon_entry_t *eon, int variant, uint8_t tuned_af, uint8_t on_af)
{
	int kind = (variant == RDS_14A_VARIANT_MAP_9) ? RDS_MAPPED_LF_MF : (variant == RDS_14A_VARIANT_MAP_10) ? RDS_MAPPED_OTHER_FM : RDS_MAPPED_FM;
	int nth = (kind == RDS_MAPPED_FM) ? variant - RDS_14A_VARIANT_MAP_5 : 0, i;
	double mhz;
	int khz;

	if (!RDS_VALID_AF_CODE(tuned_af) || !on_af || (kind == RDS_MAPPED_FM && !RDS_VALID_AF_CODE(on_af)))
		return;
	khz = (kind == RDS_MAPPED_LF_MF) ? rds_lf_mf_code_to_freq(on_af, rds->force_rbds || RDS_IS_ITU_REGION2(rds->ecc)) : 0;
	if (kind == RDS_MAPPED_LF_MF && !khz)
		return;
	mhz = (kind == RDS_MAPPED_OTHER_FM) ? 64.0 + on_af / 10.0 : 87.5 + on_af / 10.0;
	if (rds->verbose && khz)
		LOGP(DRADIO, LOGL_INFO, "RDS 14A: ON (PI=%04X) Mapped AF: %.1f MHz -> %d kHz\n", eon->pi, 87.5 + tuned_af / 10.0, khz);
	else if (rds->verbose)
		LOGP(DRADIO, LOGL_INFO, "RDS 14A: ON (PI=%04X) Mapped AF: %.1f MHz -> %.1f MHz\n", eon->pi, 87.5 + tuned_af / 10.0, mhz);

	for (i = 0; i < eon->mapped_af_count; i++) {
		if (eon->mapped_af[i].kind != kind || eon->mapped_af[i].tuned_af != tuned_af)
			continue;
		if (eon->mapped_af[i].on_af == on_af)
			return;
		if (nth-- == 0) {
			eon->mapped_af[i].on_af = on_af;
			return;
		}
	}
	if (eon->mapped_af_count < RDS_EON_MAX_MAPPED_AF)
		eon->mapped_af[eon->mapped_af_count++] = (rds_mapped_af_t){ .tuned_af = tuned_af, .on_af = on_af, .kind = kind };
}

/* Forget what the station before has sent; the name and the alternative frequencies are kept with their own PI */
static void rds_clear_station(rds_decoder_t *rds)
{
	uint8_t chartable = rds->ert_dec.chartable;

	memset(rds->rt_2a, 0, sizeof(rds->rt_2a));
	memset(rds->rt_2a_status, RDS_STATUS_NONE, sizeof(rds->rt_2a_status));
	rds->rt_2a_segments = 0;
	memset(rds->rt_2b, 0, sizeof(rds->rt_2b));
	memset(rds->rt_2b_status, RDS_STATUS_NONE, sizeof(rds->rt_2b_status));
	rds->rt_2b_segments = 0;
	memset(rds->rt, 0, sizeof(rds->rt));
	memset(rds->rt_status, RDS_STATUS_NONE, sizeof(rds->rt_status));
	rds->rt_segments = 0;
	rds->rt_display_version = 0xFF;

	memset(rds->oda_apps, 0, sizeof(rds->oda_apps));
	rds->oda_app_count = 0;
	memset(&rds->rtplus, 0, sizeof(rds->rtplus));
	memset(&rds->ert_plus, 0, sizeof(rds->ert_plus));
	memset(&rds->ert_dec, 0, sizeof(rds->ert_dec));
	rds->ert_dec.chartable = chartable;
	rds->ert_has_complete = 0;
	rds->ert_plus_has_complete = 0;

	memset(rds->ptyn, ' ', 8);
	memset(rds->ptyn_status, RDS_STATUS_NONE, sizeof(rds->ptyn_status));
	rds->ptyn_segments = 0;
	rds->ecc = 0;
	rds->ecc_status = RDS_STATUS_NONE;
	rds->language_code = 0;
	rds->language_status = RDS_STATUS_NONE;
	rds->pin = 0;
	rds->pin_day = rds->pin_hour = rds->pin_minute = 0;
	rds->pin_status = RDS_STATUS_NONE;
	rds->ct_valid = 0;
	rds->ct_status = RDS_STATUS_NONE;
	rds->eon_count = 0;
	rds->tmc_asm.pending = 0;
	rds->tmc_known_count = 0;
	memset(rds->tmc_system, 0, sizeof(rds->tmc_system));
	memset(&rds->tmc_admin, 0, sizeof(rds->tmc_admin));
	rds->tmc_provider_segments = 0;
}

/* Another station on this frequency: two groups have to name it, as a block A with an error that the check word does not show looks like one too */
static void rds_check_station(rds_decoder_t *rds)
{
	if (rds->pi == rds->station_pi) {
		rds->station_pi_next = 0;
	} else if (rds->station_pi && rds->pi != rds->station_pi_next) {
		rds->station_pi_next = rds->pi;
	} else {
		if (rds->station_pi)
			rds_clear_station(rds);
		rds->station_pi = rds->pi;
		rds->station_pi_next = 0;
	}
}

/* groups 0A and 0B, block D: two characters of the programme service name */
static void rds_group0_ps(rds_decoder_t *rds, int version, int tp, int pty)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b4 = rds->blocks[3];
	int ta = (b2 & RDS_0A_TA_MASK) >> RDS_0A_TA_BIT;
	int ms = (b2 & RDS_0A_MS_MASK) >> RDS_0A_MS_BIT;
	int di = (b2 & RDS_0A_DI_MASK) >> RDS_0A_DI_BIT;
	int seg = b2 & RDS_0A_SEG_MASK;

	uint8_t c0 = (b4 >> 8) & 0xFF;
	uint8_t c1 = b4 & 0xFF;

	/* Detect partial PS update: segment chars differ from previous */
	if (rds->ps_prev[seg*2] != (char)c0 || rds->ps_prev[seg*2+1] != (char)c1) {
		if (rds->verbose) {
			/* Show full PS string with this segment updated */
			char ps_tmp[9];
			char ps_display[64];
			memcpy(ps_tmp, rds->ps_prev, 9);
			ps_tmp[seg*2] = c0;
			ps_tmp[seg*2+1] = c1;
			ps_tmp[8] = '\0';
			rds_text_to_display((uint8_t *)ps_tmp, 8, ps_display, sizeof(ps_display));
			LOGP(DRADIO, LOGL_NOTICE, "RDS PS[%d] update: \"%s\"\n",
			     seg, ps_display);
		}
		rds->ps_prev[seg*2] = c0;
		rds->ps_prev[seg*2+1] = c1;
	}

	/* a name has the segments of one station */
	if (rds->ps_pi != rds->pi) {
		rds->ps_pi = rds->pi;
		rds->ps_segments = 0;
	}
	rds->ps[seg*2] = c0;
	rds->ps[seg*2+1] = c1;
	rds->ps_status[seg*2] = rds->block_status[3];
	rds->ps_status[seg*2+1] = rds->block_status[3];
	rds->ps_segments |= (1 << seg);

	/* On full decode (all 4 segments received), compare against previous successful full decode */
	if (rds->ps_segments == 0x0F) {
		rds->ps[8] = '\0';
		rds->ps_successful_pi = rds->pi;
		if (memcmp(rds->ps, rds->ps_prev_successful, 8) != 0) {
			rds->ps_changes++;
			rds_changed(rds, RDS_CHANGE_PS);
			memcpy(rds->ps_prev_successful, rds->ps, 9);
			memcpy(rds->ps_prev, rds->ps, 9);
		}
		/* Log complete DI summary once we have all segments
		 * DI flag names from rds_tables.h: d0=dynamic_pty, d1=compressed, 
		 * d2=artificial_head, d3=stereo (mapped to segments 3,2,1,0) */
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 0%c: Decoder Info: %s=%s, %s=%s, %s=%s, %s=%s\n",
			     version ? 'B' : 'A',
			     rds_get_di_name(3), rds_get_di_value_name(3, rds->di_stereo),
			     rds_get_di_name(2), rds_get_di_value_name(2, rds->di_artificial_head),
			     rds_get_di_name(1), rds_get_di_value_name(1, rds->di_compressed),
			     rds_get_di_name(0), rds_get_di_value_name(0, rds->di_dynamic_pty));
		/* Reset segments so next full decode requires all 4 fresh */
		rds->ps_segments = 0;
	}

	/* Verbose: Log Group 0 basic tuning info and PS segment
	 * DI segment mapping: seg 0->d3, seg 1->d2, seg 2->d1, seg 3->d0 */
	if (rds->verbose)
		LOGP(DRADIO, LOGL_INFO, "RDS 0%c: PTY=%d (%s), TP=%d, TA=%d (%s), "
		     "M/S=%s, %s=%s, PS[%d]=\"%c%c\"\n",
		     version ? 'B' : 'A', pty, rds_get_pty_name(pty, rds->force_rbds || RDS_IS_RBDS(rds->ecc)),
		     tp, ta, rds_get_tp_ta_description(tp, ta),
		     rds_get_ms_name(ms),
		     rds_get_di_name(seg), rds_get_di_value_name(seg, di),
		     seg,
		     (rds->ps[seg*2] >= 0x20 && rds->ps[seg*2] <= 0x7E) ? rds->ps[seg*2] : '.',
		     (rds->ps[seg*2+1] >= 0x20 && rds->ps[seg*2+1] <= 0x7E) ? rds->ps[seg*2+1] : '.');
}

/* group 0A, block C: two codes of the list of alternative frequencies */
static void rds_0a_af(rds_decoder_t *rds)
{
	uint16_t b3 = rds->blocks[2];

	rds_af_method_a_dec_t *afd = &rds->af_method_a_dec;

	/* PI-change detection: clear list if PI changed */
	if (rds->pi != afd->pi) {
		if (afd->pi != 0 && rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 0A: PI changed %04X -> %04X, clearing AF list\n",
			     afd->pi, rds->pi);
		memset(afd, 0, sizeof(*afd));
		afd->pi = rds->pi;
	}

	/* Only process if Block C was decoded OK or corrected */
	uint8_t block_status = rds->block_status[2];
	if (block_status <= RDS_STATUS_CORRECTED && rds->pi != 0) {
		uint8_t codes[2];
		codes[0] = (b3 >> 8) & 0xFF;
		codes[1] = b3 & 0xFF;

		int start_idx = 0;

		/* Check for Count Code (Start of new list) */
		if (codes[0] >= 224 && codes[0] <= 249) {
			afd->expected_count = codes[0] - 224;
			afd->received_count = 0;
			afd->complete = 0;
			afd->lf_mf_follows = 0;
			memset(afd->freq, 0, sizeof(afd->freq));
			memset(afd->type, 0, sizeof(afd->type));
			memset(afd->status, RDS_STATUS_NONE, sizeof(afd->status));

			/* Also init collector for Method B detection */
			rds_af_collector_t *col = &rds->af_collector;
			col->pi = rds->pi;
			col->expected_count = codes[0] - 224;
			col->received_pairs = 1;
			col->tuning_freq = RDS_AF_FM_BASE + codes[1];
			col->header_received = 1;
			col->codes[0] = codes[0];
			col->codes[1] = codes[1];
			col->status[0] = block_status;
			col->status[1] = block_status;

			/* Log count code - special case for 224 (no AF) */
		if (afd->expected_count == 0) {
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 0A: AF code 224 (No AF exists)\n");
			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 0A: No AF (count 0)\n");
		} else if (rds->debug) {
			LOGP(DRADIO, LOGL_DEBUG, "RDS 0A: AF list start, expecting %d frequencies\n",
			     afd->expected_count);
		}

			/* Count code consumes first byte */
			start_idx = 1;
		} else if (rds->af_collector.header_received) {
			/* Store pair in collector for Method B analysis */
			rds_af_collector_t *col = &rds->af_collector;
			if (col->received_pairs < 26) {
				int idx = col->received_pairs * 2;
				col->codes[idx] = codes[0];
				col->codes[idx + 1] = codes[1];
				col->status[idx] = block_status;
				col->status[idx + 1] = block_status;
				col->received_pairs++;
			}
		}

		/* Process 1 or 2 items based on start_idx */
		int is_us = rds->force_rbds || RDS_IS_ITU_REGION2(rds->ecc);

		for (int i = start_idx; i < 2; i++) {
			uint8_t code = codes[i];

			if (afd->lf_mf_follows) {
				/* Previous byte was 250 -> this is LF/MF code */
				uint16_t freq_khz = 0;
				rds_af_freq_type_t ftype = RDS_AF_FREQ_MF;

				if (code >= 1 && code <= 15) {
					/* LF: 153-279 kHz */
					freq_khz = 144 + code * 9;
					ftype = RDS_AF_FREQ_LF;
				} else if (code >= 16 && code <= 135) {
					/* MF: 531-1602 kHz (RDS) or 540-1700 kHz (RBDS) */
					if (is_us)
						freq_khz = 540 + (code - 17) * 10;
					else
						freq_khz = 531 + (code - 16) * 9;
					ftype = RDS_AF_FREQ_MF;
				}

				if (freq_khz && afd->received_count < RDS_AF_MAX_METHOD_A && 
				    afd->received_count < afd->expected_count) {
					afd->freq[afd->received_count] = freq_khz;
					afd->type[afd->received_count] = ftype;
					afd->status[afd->received_count] = block_status;
					afd->received_count++;

					if (rds->verbose)
						LOGP(DRADIO, LOGL_INFO, "RDS 0A: %s AF %d kHz\n",
						     ftype == RDS_AF_FREQ_LF ? "LF" : "MF", freq_khz);
				}
				afd->lf_mf_follows = 0;

			} else if (code == RDS_AF_LF_MF_FOLLOWS) {
				/* Marker (250) -> next code is LF/MF */
				afd->lf_mf_follows = 1;

			} else if (RDS_VALID_AF_CODE(code)) {
				/* VHF Frequency (1-204) */
				if (afd->received_count < RDS_AF_MAX_METHOD_A && 
				    afd->received_count < afd->expected_count) {
					afd->freq[afd->received_count] = RDS_AF_FM_BASE + code;
					afd->type[afd->received_count] = RDS_AF_FREQ_VHF;
					afd->status[afd->received_count] = block_status;
					afd->received_count++;
				}
			} else {
				/* Log reserved/invalid AF codes per IEC 62106 Table 11 */
				if (code == 0) {
					if (rds->verbose)
						LOGP(DRADIO, LOGL_INFO, "RDS 0A: AF code 0 (not to be used)\n");
				} else if (code >= RDS_AF_RESERVED1_MIN && code <= RDS_AF_RESERVED1_MAX) {
					if (rds->verbose)
						LOGP(DRADIO, LOGL_INFO, "RDS 0A: AF code %d (reserved 206-223)\n", code);
				} else if (code >= RDS_AF_RESERVED2_MIN) {
					if (rds->verbose)
						LOGP(DRADIO, LOGL_INFO, "RDS 0A: AF code %d (reserved 251-255)\n", code);
				}
			}
		}

		/* Check completion */
		if (afd->received_count >= afd->expected_count && afd->expected_count > 0) {
			/* Analyze collected data for Method B pattern */
			rds_af_decode_complete(rds);
		}
	}
}

/* groups 0A and 0B: basic tuning and switching information */
static void rds_group_basic_tuning(rds_decoder_t *rds, int version, int tp, int pty)
{
	uint16_t pi = rds->blocks[0];
	uint16_t b2 = rds->blocks[1];

	/* Group 0A/0B - see RDS_0A_* macros in rds.h */
	int ta = (b2 & RDS_0A_TA_MASK) >> RDS_0A_TA_BIT;
	int ms = (b2 & RDS_0A_MS_MASK) >> RDS_0A_MS_BIT;
	int di = (b2 & RDS_0A_DI_MASK) >> RDS_0A_DI_BIT;
	int seg = b2 & RDS_0A_SEG_MASK;
	rds->ta = ta;
	rds->ta_status = rds->block_status[1];
	rds->ms = ms;
	rds->ms_status = rds->block_status[1];
	
	/* DI flags are transmitted per segment.
	 * IEC 62106 Table 9: seg 0->d3, seg 1->d2, seg 2->d1, seg 3->d0
	 * IEC 62106 Table 10: d0=stereo, d1=artificial head, d2=compressed, d3=dynamic PTY
	 * Combined: seg 0->dynamic PTY, seg 1->compressed, seg 2->artificial head, seg 3->stereo */
	switch (seg) {
	case 0: rds->di_dynamic_pty = di; break;
	case 1: rds->di_compressed = di; break;
	case 2: rds->di_artificial_head = di; break;
	case 3: rds->di_stereo = di; break;
	}
	rds->di_status = rds->block_status[1];
	
	/* The list of alternative frequencies of method A: cleared when the
	 * station changes, filled only from a valid or corrected block C */
	if (version == 0 && (rds->group_mask & (1<<2)))
		rds_0a_af(rds);
	

	
	/* DEBUG: Compact codes */
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS 0%c: PI=%04X PTY=%d TP=%d TA=%d M/S=%c DI[%d]=%d seg=%d\n",
		     version ? 'B' : 'A', pi, pty, tp, ta, ms ? 'M' : 'S', seg, di, seg);
	
	/* Only update PS if block D is valid (in group_mask) */
	if (rds->group_mask & (1<<3))
		rds_group0_ps(rds, version, tp, pty);
}

/* group 1A, block C: linkage actuator and the slow labelling code of the variant */
static void rds_1a_slow_labelling(rds_decoder_t *rds)
{
	uint16_t pi = rds->blocks[0];
	uint16_t b3 = rds->blocks[2];

	rds->linkage_actuator = (b3 & RDS_1A_LA_MASK) >> RDS_1A_LA_BIT;
	int variant = (b3 & RDS_1A_VARIANT_MASK) >> RDS_1A_VARIANT_SHIFT;
	int payload = b3 & RDS_1A_PAYLOAD_MASK;
	uint8_t cc = (pi >> 12) & 0x0F;  /* Country code from PI */

	switch (variant) {
	case RDS_1A_VARIANT_ECC:
		/* Variant 0: Extended Country Code + OPC (EN 50067 M.3.2.4.1)
		 * Bits 11-8: OPC (0=no enhanced paging, 1-15=operator)
		 * Bits 7-0:  Extended Country Code */
		rds->ecc = payload & 0xFF;
		rds->ecc_status = rds->block_status[2];
		{
			uint8_t opc_val = (payload >> 8) & 0x0F;
			/* EN 50067 Table D.1: Valid ECCs are E0-E4, A0-A6, D0-D3, F0-F2.
			 * Any other value is not defined in the standard. */
			if (!rds_is_valid_ecc(rds->ecc) && rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 1A: ECC=0x%02X -- "
				     "not defined in EN 50067\n", rds->ecc);
			/* Track OPC state (EN 50067 M.3.2.2) */
			if (rds->paging_enabled) {
				rds_paging_dec_t *pd = &rds->paging_dec;
				if (!pd->opc_valid || pd->opc != opc_val) {
					pd->opc = opc_val;
					pd->opc_valid = 1;
					rds_changed(rds, RDS_CHANGE_PAGING_OPC);
				}
			}
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 1A: ECC=0x%02X OPC=%d CC=%d LA=%d\n",
				     rds->ecc, opc_val, cc, rds->linkage_actuator);
			else if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 1A: ECC=0x%02X (%s), OPC=%d, LA=%d. "
				     "Country=\"%s\", Linkage=%s\n",
				     rds->ecc, rds_get_ecc_name(rds->ecc),
				     opc_val, rds->linkage_actuator,
				     rds_get_country_code(cc, rds->ecc),
				     rds->linkage_actuator ? "Yes" : "No");
		}
		rds_changed(rds, RDS_CHANGE_ECC);
		break;
	case RDS_1A_VARIANT_LANGUAGE:
		/* Language code */
		rds->language_code = payload & 0xFF;
		rds->language_status = rds->block_status[2];
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 1A: Language=%d LA=%d\n",
			     rds->language_code, rds->linkage_actuator);
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 1A: Language Code=%d, "
			     "Linkage Actuator=%d. "
			     "Summary: Language=\"%s\", Programme Linkage=%s\n",
			     rds->language_code, rds->linkage_actuator,
			     rds_get_language_name(rds->language_code),
			     rds->linkage_actuator ? "Yes" : "No");
		break;
		case RDS_1A_VARIANT_TMC_ID:
		/* TMC identification (IEC 62106 Table 9)
		 * Bits 11-0: TMC ID for traffic message channel
		 * Used with Group 8A for TMC data */
		rds->tmc_id = payload & RDS_1A_PAYLOAD_MASK;
		rds->tmc_id_status = rds->block_status[2];
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 1A: TMC ID=0x%03X LA=%d\n",
			     rds->tmc_id, rds->linkage_actuator);
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 1A: TMC ID=0x%03X (%d), "
			     "Linkage Actuator=%d\n",
			     rds->tmc_id, rds->tmc_id, rds->linkage_actuator);
		break;
	case RDS_1A_VARIANT_PAGER:
		/* Paging identification (EN 50067 M.3.2.4.2)
		 * Bits 11-8: OPC (0=no enhanced paging, 1-15=operator)
		 * Bits 7-6:  reserved (zero)
		 * Bits 5-0:  PAC (Paging Area Code, 0=all areas) */
		if (rds->paging_enabled) {
			rds_paging_dec_t *pd = &rds->paging_dec;
			uint8_t opc_val = (payload >> 8) & 0xF;
			uint8_t pac_val = payload & 0x3F;
			rds->paging_id = payload & RDS_1A_PAYLOAD_MASK;
			rds->paging_id_status = rds->block_status[2];
			/* Track OPC state change */
			if (!pd->opc_valid || pd->opc != opc_val) {
				pd->opc = opc_val;
				pd->opc_valid = 1;
				rds_changed(rds, RDS_CHANGE_PAGING_OPC);
			}
			/* Track PAC state change */
			if (!pd->pac_valid || pd->pac != pac_val) {
				pd->pac = pac_val;
				pd->pac_valid = 1;
				rds_changed(rds, RDS_CHANGE_PAGING_PAC);
			}
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 1A: Paging OPC=%d PAC=%d LA=%d\n",
				     opc_val, pac_val, rds->linkage_actuator);
			else if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 1A: Paging OPC=%d, PAC=%d%s, LA=%d\n",
				     opc_val, pac_val,
				     pac_val ? "" : " (all areas)",
				     rds->linkage_actuator);
		} else if (rds->verbose) {
			LOGP(DRADIO, LOGL_INFO, "RDS 1A: Paging ID=0x%03X (ignored, "
			     "%s to decode)\n",
			     payload & RDS_1A_PAYLOAD_MASK, rds_paging_hint(rds));
		}
		break;
	case RDS_1A_VARIANT_BCAST:
		/* Broadcaster use (IEC 62106 Table 9)
		 * Bits 11-0: Broadcaster-defined data */
		rds->slc_broadcaster = payload & RDS_1A_PAYLOAD_MASK;
		rds->slc_broadcaster_status = rds->block_status[2];
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 1A: Broadcaster=0x%03X LA=%d\n",
			     rds->slc_broadcaster, rds->linkage_actuator);
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 1A: Broadcaster data=0x%03X, "
			     "Linkage Actuator=%d\n",
			     rds->slc_broadcaster, rds->linkage_actuator);
		break;
	case RDS_1A_VARIANT_EWS:
		/* EWS channel ID (IEC 62106 Table 9)
		 * Bits 11-0: Emergency Warning System channel number */
		rds->ews_channel = payload & RDS_1A_PAYLOAD_MASK;
		rds->ews_channel_status = rds->block_status[2];
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 1A: EWS channel=%d LA=%d\n",
			     rds->ews_channel, rds->linkage_actuator);
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 1A: EWS Channel ID=%d, "
			     "Linkage Actuator=%d\n",
			     rds->ews_channel, rds->linkage_actuator);
		break;
	default:
		/* Variants 4-5: Not assigned (IEC 62106 Table 9) */
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 1A: Unassigned variant %d, LA=%d, "
			     "data=0x%03X\n", variant, rds->linkage_actuator,
			     payload & RDS_1A_PAYLOAD_MASK);
		break;
	}
}

/* groups 1A and 1B, block D: programme item number, or system information of a paging service */
static void rds_group1_item_number(rds_decoder_t *rds, int version)
{
	uint16_t b4 = rds->blocks[3];

	rds->pin = b4;
	rds->pin_status = rds->block_status[3];
	rds->pin_day = (b4 & RDS_PIN_DAY_MASK) >> RDS_PIN_DAY_SHIFT;
	rds->pin_hour = (b4 & RDS_PIN_HOUR_MASK) >> RDS_PIN_HOUR_SHIFT;
	rds->pin_minute = b4 & RDS_PIN_MINUTE_MASK;

	/* Validate PIN fields.
	 * Hour 0-23 = start time; hour 24 = programme end time
	 * (EN 50067 S.3.1.5.2 Note 2 p.24) -- accept both. */
	int pin_valid = RDS_VALID_PIN_DAY(rds->pin_day) &&
	                RDS_VALID_PIN_HOUR(rds->pin_hour) &&
	                RDS_VALID_MINUTE(rds->pin_minute);

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS 1%c: PIN=0x%04X day=%d hour=%d min=%d%s\n",
		     version ? 'B' : 'A', rds->pin, rds->pin_day, rds->pin_hour, rds->pin_minute,
		     pin_valid ? "" : " [INVALID]");

	/* Paging 1A without valid PIN (day bits 0): block D carries the
	 * paging system information (EN 50067 M.3.2.4.3, Fig. M.10a/b):
	 *   bit 10 = 0: sub type 0, PAC bits 9-4, OPC bits 3-0
	 *   bit 10 = 1: sub type 1, usage bits 9-8 (Table M.7):
	 *     00 ECC bits 7-0, 11 CCF bits 7-0, 01/10 reserved */
	if (version == 0 && rds->paging_enabled && rds->pin_day == 0 &&
	    rds->block_status[3] <= RDS_STATUS_CORRECTED) {
		rds_paging_dec_t *pd = &rds->paging_dec;

		if (!(b4 & (1 << 10))) {
			uint8_t pac = (b4 >> 4) & 0x3F, opc = b4 & 0x0F;
			int changed = !(pd->si_valid & 1) || pd->si_pac != pac || pd->si_opc != opc;

			pd->si_pac = pac;
			pd->si_opc = opc;
			pd->si_valid |= 1;
			if (changed)
				rds_changed(rds, RDS_CHANGE_PAGING_SI0);
			/* OPC in block 4 as in blocks 3 of variants 0/2 (M.3.2.5.2) */
			pd->opc = opc;
			pd->opc_valid = 1;
		} else {
			uint8_t usage = (b4 >> 8) & 0x03, val = b4 & 0xFF;

			if (usage == 0) {
				int changed = !(pd->si_valid & 2) || pd->si_ecc != val;

				pd->si_ecc = val;
				pd->si_valid |= 2;
				if (changed)
					rds_changed(rds, RDS_CHANGE_PAGING_SI1);
				/* same ECC as 1A variant 0 (M.3.2.5.2.1: ECC in block 4) */
				rds->ecc = val;
				rds->ecc_status = rds->block_status[3];
			} else if (usage == 3) {
				if (rds->verbose)
					LOGP(DRADIO, LOGL_INFO, "RDS 1A: block D SI sub type 1: CCF=%u\n", val);
			} else if (rds->debug) {
				LOGP(DRADIO, LOGL_DEBUG, "RDS 1A: block D SI sub type 1: reserved usage %u\n", usage);
			}
		}
		pin_valid = 0;	/* not a PIN */
	}

	if (rds->verbose && pin_valid) {
		if (rds->pin_day != 0) {
			if (rds->pin_hour == 24) {
				LOGP(DRADIO, LOGL_INFO, "RDS 1%c: Programme Item Number - "
				     "Programme end time: Day %d of month at %02d:%02d\n",
				     version ? 'B' : 'A', rds->pin_day, 0, rds->pin_minute);
			} else {
				LOGP(DRADIO, LOGL_INFO, "RDS 1%c: Programme Item Number - "
				     "Scheduled broadcast: Day %d of month, %02d:%02d\n",
				     version ? 'B' : 'A', rds->pin_day, rds->pin_hour, rds->pin_minute);
			}
		} else {
			LOGP(DRADIO, LOGL_INFO, "RDS 1%c: Programme Item Number - "
			     "No scheduled broadcast time (day=0)\n",
			     version ? 'B' : 'A');
		}
	}
}

/* group 1B, block C: the repeated PI code */
static void rds_1b_pi_repeat(rds_decoder_t *rds)
{
	uint16_t pi = rds->blocks[0];
	uint16_t b3 = rds->blocks[2];

	uint16_t pi_repeat = b3;
	/* Validate PI repeat against Block A PI */
	if (rds->group_mask & (1<<0)) {
		if (pi_repeat != pi && rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 1B: PI mismatch A=%04X C=%04X\n",
			     pi, pi_repeat);
	}
	/* Use PI repeat if Block A was missing/bad */
	if (!(rds->group_mask & (1<<0)) || rds->block_status[0] > RDS_STATUS_CORRECTED) {
		if (rds->block_status[2] <= RDS_STATUS_CORRECTED) {
			rds->pi = pi_repeat;
			rds->pi_status = rds->block_status[2];
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 1B: Using PI from Block C: %04X\n",
				     pi_repeat);
		}
	}
}

/* groups 1A and 1B, last five bits of block B: radio paging codes in 1A, else spare */
static void rds_group1_block_b(rds_decoder_t *rds, int version, int b2_payload)
{
	uint16_t b3 = rds->blocks[2];

	if (version == 0) {
		rds_paging_dec_detect(rds, b2_payload, b3);
		if (b2_payload != 0 && rds->paging_enabled) {
			/* 1A: Decode as Radio Paging Codes (EN 50067 Annex M) */
			rds_paging_dec_t *pd = &rds->paging_dec;
			uint8_t old_desig = pd->rpc_group_desig;
			uint8_t was_valid = pd->rpc_valid;
			pd->rpc = b2_payload & 0x1F;
			pd->rpc_group_desig = RDS_PAGING_RPC_DESIG(pd->rpc);
			pd->rpc_batt_sync = RDS_PAGING_RPC_SYNC(pd->rpc);
			pd->rpc_valid = 1;
			/* B1/B0 change from 1A to 1A (interval sync), so only a
			 * change of the group designation is reported */
			if (!was_valid || old_desig != pd->rpc_group_desig)
				rds_changed(rds, RDS_CHANGE_PAGING_RPC);
			else if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 1A: RPC=%d B1=%d B0=%d\n", pd->rpc,
				     (pd->rpc_batt_sync >> 1) & 1, pd->rpc_batt_sync & 1);
			if (rds->block_status[1] <= RDS_STATUS_CORRECTED)
				rds_paging_dec_interval_sync(rds, pd->rpc_batt_sync);
		} else if (b2_payload != 0) {
			/* 1A without paging: bits 4-0 are spare per IEC 62106:2018 */
			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 1A: Spare bits=%d (likely RPC -- %s to decode)\n",
				     b2_payload, rds_paging_hint(rds));
			else if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 1A: Spare bits (B2[4:0])=%d (expected 0)\n",
				     b2_payload);
		}
	} else {
		/* 1B: Spare bits (should be 0) */
		if (b2_payload != 0) {
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 1B: Spare bits (B2[4:0])=%d (expected 0)\n",
				     b2_payload);
			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 1B: Spare bits=%d (expected 0, bits 4-0)\n",
				     b2_payload);
		}
	}
}

/* groups 1A and 1B: programme item number and slow labelling codes */
static void rds_group_slow_labelling(rds_decoder_t *rds, int version)
{
	uint16_t b2 = rds->blocks[1];

	/* Group 1A/1B: Programme Item Number and slow labeling codes
	 * See RDS_1A_* and RDS_PIN_* macros in rds.h for bit field definitions
	 * Block B bits 4-0: Radio Paging (1A, deprecated) or Spare (1B)
	 */
	int b2_payload = b2 & RDS_B2_PAYLOAD_MASK;  /* Block B bits 4-0 */
	
	/* Group 1A: Radio Paging codes (EN 50067 Annex M)
	 * Bits 4-2: transmitter network group designation
	 * Bits 1-0: battery saving interval synchronization
	 * IEC 62106:2018 removed paging; bits 4-0 are spare (should be 0).
	 * Group 1B: Spare bits (should be 0) */
	rds_group1_block_b(rds, version, b2_payload);
	
	/* Group 1B: Block C contains PI repeat (for fast station ID) */
	if (version == 1 && (rds->group_mask & (1<<2)))
		rds_1b_pi_repeat(rds);
	/* Decode PIN from Block D (both 1A and 1B) */
	if (rds->group_mask & (1<<3))
		rds_group1_item_number(rds, version);
	
	/* Group 1A: Slow Labeling Codes in Block C */
	if (version == 0 && (rds->group_mask & (1<<2)))
		rds_1a_slow_labelling(rds);
}

/* groups 2A and 2B: radiotext */
static void rds_group_radiotext(rds_decoder_t *rds, int version)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* Group 2A/2B: RadioText (IEC 62106 S6.1.5.3)
	 * 
	 * EN 50067: "A mixture of type 2A and type 2B groups must not be used
	 * when transmitting any one given message."
	 * 
	 * We maintain separate buffers for 2A (64 chars) and 2B (32 chars).
	 * The A/B flag is tracked independently for each version.
	 * The display buffer (rt[]) is updated with whichever was last received.
	 */
	int ab_flag = (b2 & RDS_2A_AB_MASK) >> RDS_2A_AB_BIT;
	int seg = b2 & RDS_2A_SEG_MASK;
	
	/* DEBUG: Compact codes */
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS 2%c: AB=%d seg=%d\n",
		     version ? 'B' : 'A', ab_flag, seg);
	
	if (version == 0) {
		/* Group 2A: 64 chars (4 chars per segment, 16 segments) */
		
		/* Check A/B flag change for 2A buffer */
		if (ab_flag != rds->rt_2a_ab) {
			/* A/B flip = new RadioText message starting: the one
			 * received so far is done (still in rt_2a) */
			rds_changed(rds, RDS_CHANGE_RT_2A_END);
			rds->rt_2a_ab = ab_flag;
			rds->rtplus.text_tag_count = 0;
			rds->rt_2a_segments = 0;
			memset(rds->rt_2a, ' ', 64);
			rds->rt_2a[64] = '\0';
			memset(rds->rt_2a_status, RDS_STATUS_NONE, 64);
			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 2A: A/B flag toggled to %c "
				     "(clearing 2A buffer)\n", ab_flag ? 'B' : 'A');
			/* IEC 62106-6 A.7: "When the receiver detects a change
			 * in the RadioText A/B flag (indicating a new message)
			 * RadioText decoding and decoding of RT+ tags may start
			 * simultaneously." Old RT+ tags reference positions in
			 * the old RadioText and are now stale. */
			if (rds->rtplus.tag_count > 0) {
				rds->rtplus.tag_count = 0;
				if (rds->verbose)
					LOGP(DRADIO, LOGL_INFO, "RDS RT+: Tags invalidated "
					     "by RT A/B change\n");
			}
		}
		
		int pos = seg * 4;
		if (pos <= 60) {
			rds->rt_2a[pos] = (b3 >> 8) & 0xFF;
			rds->rt_2a[pos+1] = b3 & 0xFF;
			rds->rt_2a[pos+2] = (b4 >> 8) & 0xFF;
			rds->rt_2a[pos+3] = b4 & 0xFF;
			rds->rt_2a_status[pos] = rds->block_status[2];
			rds->rt_2a_status[pos+1] = rds->block_status[2];
			rds->rt_2a_status[pos+2] = rds->block_status[3];
			rds->rt_2a_status[pos+3] = rds->block_status[3];
			rds->rt_2a_segments |= (1 << seg);
			
			if (rds->verbose) {
				LOGP(DRADIO, LOGL_INFO, "RDS RX 2A: seg=%d pos=%d-%d AB=%c "
				     "chars='%s%s%s%s'\n", seg, pos, pos+3, ab_flag ? 'B' : 'A',
				     rds_char_to_display((uint8_t)rds->rt_2a[pos]),
				     rds_char_to_display((uint8_t)rds->rt_2a[pos+1]),
				     rds_char_to_display((uint8_t)rds->rt_2a[pos+2]),
				     rds_char_to_display((uint8_t)rds->rt_2a[pos+3]));
			}
		}
		
		/* Update display buffer with 2A content
		 * IEC 62106: "If no change in flag, segments should be written into
		 * the existing displayed message." We follow spec literally.
		 * Version and A/B flag tracked for status display. */
		if (rds->rt_display_version == 1 && rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS: Now receiving 2A (was 2B)\n");
		memcpy(rds->rt, rds->rt_2a, 65);
		memcpy(rds->rt_status, rds->rt_2a_status, 64);
		rds->rt_ab = rds->rt_2a_ab;
		rds->rt_version = 0;
		rds->rt_display_version = 0;
		rds->rt_segments = rds->rt_2a_segments;
		
	} else {
		/* Group 2B: 32 chars (2 chars per segment, 16 segments) */
		
		/* Check A/B flag change for 2B buffer */
		if (ab_flag != rds->rt_2b_ab) {
			rds->rt_2b_ab = ab_flag;
			rds->rtplus.text_tag_count = 0;
			rds->rt_2b_segments = 0;
			memset(rds->rt_2b, ' ', 32);
			rds->rt_2b[32] = '\0';
			memset(rds->rt_2b_status, RDS_STATUS_NONE, 32);
			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 2B: A/B flag toggled to %c "
				     "(clearing 2B buffer)\n", ab_flag ? 'B' : 'A');
		}
		
		/* Validate PI repeat in Block C (b3) */
		if (b3 != rds->pi) {
			if (rds->verbose)
				LOGP(DRADIO, LOGL_NOTICE, "RDS 2B: PI mismatch in Block C (got %04X, expected %04X)\n",
				     b3, rds->pi);
			/* A mismatch is only logged, the group is used */
		}
		
		int pos = seg * 2;
		if (pos <= 30) {
			rds->rt_2b[pos] = (b4 >> 8) & 0xFF;
			rds->rt_2b[pos+1] = b4 & 0xFF;
			rds->rt_2b_status[pos] = rds->block_status[3];
			rds->rt_2b_status[pos+1] = rds->block_status[3];
			rds->rt_2b_segments |= (1 << seg);
			
			if (rds->verbose) {
				LOGP(DRADIO, LOGL_INFO, "RDS RX 2B: seg=%d pos=%d-%d AB=%c "
				     "chars='%s%s'\n", seg, pos, pos+1, ab_flag ? 'B' : 'A',
				     rds_char_to_display((uint8_t)rds->rt_2b[pos]),
				     rds_char_to_display((uint8_t)rds->rt_2b[pos+1]));
			}
		}
		
		/* Update display buffer with 2B content (padded to 64 for display)
		 * IEC 62106: "If no change in flag, segments should be written into
		 * the existing displayed message." We follow spec literally.
		 * Version and A/B flag tracked for status display. */
		if (rds->rt_display_version == 0 && rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS: Now receiving 2B (was 2A)\n");
		memset(rds->rt, ' ', 64);
		memcpy(rds->rt, rds->rt_2b, 32);
		rds->rt[64] = '\0';
		memset(rds->rt_status, RDS_STATUS_NONE, 64);
		memcpy(rds->rt_status, rds->rt_2b_status, 32);
		rds->rt_ab = rds->rt_2b_ab;
		rds->rt_version = 1;
		rds->rt_display_version = 1;
		rds->rt_segments = rds->rt_2b_segments;
	}
}

/* group 4A: clock time and date */
static void rds_group_clock_time(rds_decoder_t *rds)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* Paging: 4A replaces the first 1A of interval 0 (EN 50067 M.2.1.3) */
	if (rds->paging_enabled)
		rds->paging_dec.sync_after_4a = 1;

	/* Group 4A: Clock-Time and Date (IEC 62106 S6.1.5.4)
	 * See RDS_4A_* macros in rds.h for bit field definitions
	 * Requires all 4 blocks for complete CT decode */
	
	if ((rds->group_mask & 0x0F) == 0x0F) {
		/*
		 * Extract MJD (17 bits spanning Block B and Block C)
		 *
		 * Modified Julian Date is a compact day number used in RDS
		 * to represent calendar dates without complex encoding.
		 * MJD 15079 = January 1, 1900; current dates are ~60000+.
		 */
		uint32_t mjd = ((b2 & RDS_4A_MJD_B2_MASK) << 15) |
		               ((b3 & RDS_4A_MJD_B3_MASK) >> RDS_4A_MJD_B3_SHIFT);
		
		/* Extract hour (5 bits spanning B3 and B4) */
		int hour = ((b3 & 0x0001) << 4) |
		           ((b4 & RDS_4A_HOUR_B4_MASK) >> RDS_4A_HOUR_B4_SHIFT);
		
		/* Extract minute (6 bits in B4) */
		int minute = (b4 & RDS_4A_MINUTE_MASK) >> RDS_4A_MINUTE_SHIFT;
		
		/* Extract timezone offset */
		int tz_sign = (b4 & RDS_4A_TZ_SIGN_MASK) ? -1 : 1;
		int tz_offset = (b4 & RDS_4A_TZ_OFFSET_MASK) * tz_sign;
		
		/* Validate before storing (use RDS_VALID_* macros) */
		if (RDS_VALID_MJD(mjd) && RDS_VALID_HOUR(hour) && RDS_VALID_MINUTE(minute)) {
			rds->ct_mjd = mjd;
			rds->ct_hour = hour;
			rds->ct_minute = minute;
			rds->ct_offset = tz_offset;
			rds->ct_valid = 1;
			/* CT status = worst of all 4 blocks */
			rds->ct_status = rds->block_status[0];
			if (rds->block_status[1] > rds->ct_status) rds->ct_status = rds->block_status[1];
			if (rds->block_status[2] > rds->ct_status) rds->ct_status = rds->block_status[2];
			if (rds->block_status[3] > rds->ct_status) rds->ct_status = rds->block_status[3];
			
			/* Convert MJD to Gregorian date using helper function */
			int year, month, day;
			mjd_to_date(mjd, &year, &month, &day);
			
			/* Store original UTC date/time for delta calculation before modifying for local display */
			int utc_year = year, utc_month = month, utc_day = day;
			int utc_hour = hour, utc_minute = minute;
			
			/* Apply timezone offset to get local time (for display only) */
			int local_day = day;
			int local_hour = hour + (tz_offset / 2);
			int local_minute = minute + (tz_offset % 2) * 30;
			if (local_minute >= 60) { local_minute -= 60; local_hour++; }
			if (local_minute < 0) { local_minute += 60; local_hour--; }
			if (local_hour >= 24) { local_hour -= 24; local_day++; }
			if (local_hour < 0) { local_hour += 24; local_day--; }
			
			/* DEBUG: Compact codes */
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 4A: MJD=%u hour=%d min=%d tz=%+d\n",
				     mjd, hour, minute, tz_offset);
			
			/* Verbose: Log decoded Clock-Time with UTC, offset, and local time */
			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 4A: Clock-Time received. "
				     "UTC=%04d-%02d-%02d %02d:%02d, "
				     "Timezone offset=%+.1f hours. "
				     "Local time=%02d:%02d\n",
				     utc_year, utc_month, utc_day, utc_hour, utc_minute,
				     tz_offset / 2.0,
				     local_hour, local_minute);
			
			/* Calculate delta from system time using original UTC values */
			struct tm tm_rx = {0};
			tm_rx.tm_year = utc_year - 1900;
			tm_rx.tm_mon = utc_month - 1;  /* mjd_to_date returns 1-12, tm_mon expects 0-11 */
			tm_rx.tm_mday = utc_day;
			tm_rx.tm_hour = utc_hour;
			tm_rx.tm_min = utc_minute;
			tm_rx.tm_sec = 0;
			tm_rx.tm_isdst = -1;
			/* We need UTC timestamp. timegm is non-standard but common on Linux */
#if defined(__GLIBC__) || defined(__linux__)
			time_t rx_utc = timegm(&tm_rx);
#else
			/* Portable fallback: temporarily set TZ to UTC */
			char *old_tz = getenv("TZ");
			setenv("TZ", "UTC", 1);
			tzset();
			time_t rx_utc = mktime(&tm_rx);
			if (old_tz) setenv("TZ", old_tz, 1);
			else unsetenv("TZ");
			tzset();
#endif
			time_t sys_now = get_time_t();
			rds->ct_utc_timestamp = rx_utc;
			rds->ct_rx_sys_time = sys_now;

			/* (the time delta to the system: the display's) */
			rds_changed(rds, RDS_CHANGE_CT);
		} else {
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 4A: Invalid CT data "
				     "(MJD=%u hour=%d min=%d)\n", mjd, hour, minute);
		}
	}
}

/* group 9A: emergency warning system */
static void rds_group_ews(rds_decoder_t *rds)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* Group 9A: Emergency Warning System (EWS)
	 * EN 50067 S.3.1.5.13, Figure 29.
	 * B[3:0] = 4 country-defined bits; C = 16-bit data; D = 16-bit data.
	 * Format assigned unilaterally per country -- we store raw bits. */
	uint8_t ews_b_lo = b2 & 0x0F;
	rds->ews_9a_b_lo   = ews_b_lo;
	rds->ews_9a_data_c = b3;
	rds->ews_9a_data_d = b4;
	rds->ews_9a_status = RDS_STATUS_VALID;
	if (rds->verbose)
		LOGP(DRADIO, LOGL_INFO,
		     "RDS 9A EWS: b_lo=0x%X c=0x%04X d=0x%04X\n",
		     ews_b_lo, b3, b4);
}

/* group 10A: programme type name */
static void rds_group_ptyn(rds_decoder_t *rds)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* Group 10A: Programme Type Name (IEC 62106 S6.1.5.8)
	 * PTYN (8 chars) transmitted in Blocks C and D */
	
	int ab = (b2 >> RDS_10A_AB_FLAG_BIT) & 1;
	int seg = (b2 >> RDS_10A_SEGMENT_BIT) & 1;
	
	/* Block B defines context */
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS 10A: AB=%d seg=%d\n", ab, seg);

	/* Handle A/B flag change (PTYN changed) */
	if (ab != rds->ptyn_ab) {
		rds->ptyn_ab = ab;
		rds->ptyn_segments = 0;
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 10A: PTYN Change Flag toggled "
			     "(new PTY Name starting)\n");
	}
	
	int pos = seg * 4;
	
	/* Decode Block C (Chars 1-2 or 5-6) */
	if (rds->group_mask & (1<<2)) {
		rds->ptyn[pos]   = (b3 >> 8) & 0xFF;
		rds->ptyn[pos+1] = b3 & 0xFF;
		rds->ptyn_status[pos]   = rds->block_status[2];
		rds->ptyn_status[pos+1] = rds->block_status[2];
	}
	
	/* Decode Block D (Chars 3-4 or 7-8) */
	if (rds->group_mask & (1<<3)) {
		rds->ptyn[pos+2] = (b4 >> 8) & 0xFF;
		rds->ptyn[pos+3] = b4 & 0xFF;
		rds->ptyn_status[pos+2] = rds->block_status[3];
		rds->ptyn_status[pos+3] = rds->block_status[3];
	}
	
	rds->ptyn_segments |= (1 << seg);
	
	/* Full PTYN received or updated */
	if (rds->verbose && (rds->group_mask & 0x0C)) {
		/* Sanitize for display */
		char ptyn_disp[9];
		int i;
		memcpy(ptyn_disp, rds->ptyn, 8);
		for (i=0; i<8; i++) 
			if (ptyn_disp[i] < 0x20 || ptyn_disp[i] > 0x7E) ptyn_disp[i] = ' ';
		ptyn_disp[8] = '\0';
		
		LOGP(DRADIO, LOGL_INFO, "RDS 10A: PTYN segment %d/2 received. "
		     "Current PTYN=\"%s\"\n", seg + 1, ptyn_disp);
	}
}

/* paging, address group of an international functions message */
static void rds_page_functions_address(rds_decoder_t *rds, uint8_t ab_flag)
{
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];
	rds_paging_dec_t *pd = &rds->paging_dec;

	/* PSAC 1: international functions address group (M.2.1.6.6).
	 * Address in C + D high byte; D low byte = country digits X1 X2. */
	uint32_t addr = rds_paging_addr_unpack(b3, (b4 >> 8) & 0xFF);
	pd->address = addr;
	pd->msg_type = RDS_PAGING_INTLFUNC;
	pd->assembling = 1;
	pd->assembly_start = get_time_t();
	pd->msg_len = 0;
	pd->last_ni = 1;
	pd->last_country_code = ((b4 >> 4) & 0xF) * 100 + (b4 & 0xF) * 10;
	pd->expected_psac = RDS_7A_PSAC_NUM10_DATA;
	if (rds->verbose)
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: INTLFUNC addr=%02u-%04u flag=%s (assembling)\n",
		     addr / 10000, addr % 10000, PAG_AB(ab_flag));
}

/* paging, address group of an international 15 digit message */
static void rds_page_intl15_address(rds_decoder_t *rds, uint8_t ab_flag)
{
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];
	rds_paging_dec_t *pd = &rds->paging_dec;

	/* PSAC 7: international 15-digit numeric address group (M.2.1.6.5).
	 * Address in C + D high byte; D low byte = country digits X1 X2. */
	uint32_t addr = rds_paging_addr_unpack(b3, (b4 >> 8) & 0xFF);
	pd->address = addr;
	pd->msg_type = RDS_PAGING_INTL15;
	pd->assembling = 1;
	pd->assembly_start = get_time_t();
	pd->msg_len = 0;
	pd->last_ni = 1;
	pd->last_country_code = ((b4 >> 4) & 0xF) * 100 + (b4 & 0xF) * 10;
	pd->expected_psac = RDS_7A_PSAC_NUM18_DATA1;
	if (rds->verbose)
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: INTL15 addr=%02u-%04u flag=%s (assembling)\n",
		     addr / 10000, addr % 10000, PAG_AB(ab_flag));
}

/* paging, a tone only call: one group */
static void rds_page_tone(rds_decoder_t *rds, uint8_t ab_flag)
{
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];
	rds_paging_dec_t *pd = &rds->paging_dec;

	/* Tone-only: single group, address in C+D upper, ctrl in D lower */
	uint32_t addr = rds_paging_addr_unpack(b3, (b4 >> 8) & 0xFF);
	uint8_t ctrl = b4 & 0xFF;
	pd->address = addr;
	pd->msg_type = RDS_PAGING_TONE;
	pd->msg_valid = 1;
	pd->last_type = RDS_PAGING_TONE;
	pd->last_address = addr;
	pd->last_msg[0] = '\0';
	pd->last_msg_len = 0;
	/* Enhanced control byte: E2E1E0 R P3P2P1P0 */
	pd->last_ctrl = ctrl;
	pd->last_tonetype = (ctrl >> RDS_PAGING_CTRL_E_SHIFT) & 0x07;
	pd->last_r_flag = (ctrl >> RDS_PAGING_CTRL_R_BIT) & 1;
	pd->last_call_counter = ctrl & 0x0F;
	pd->last_ni = 0;
	rds_paging_received(rds, ab_flag);
}

/* paging, address group of a 10 digit message */
static void rds_page_num10_address(rds_decoder_t *rds, uint8_t ab_flag)
{
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];
	rds_paging_dec_t *pd = &rds->paging_dec;

	/* 10-digit numeric: address group */
	uint32_t addr = rds_paging_addr_unpack(b3, (b4 >> 8) & 0xFF);
	uint8_t nib[2] = { (b4 >> 4) & 0xF, b4 & 0xF };
	pd->address = addr;
	pd->msg_type = RDS_PAGING_NUM10;
	pd->assembling = 1;
	pd->assembly_start = get_time_t();
	pd->msg_len = 0;
	rds_paging_bcd_decode(nib, 2, pd->msg_buf, sizeof(pd->msg_buf));
	pd->msg_len = 2;
	pd->expected_psac = RDS_7A_PSAC_NUM10_DATA;
	if (rds->verbose) {
		char prog[RDS_PAGING_NUM10_DIGITS + 1];
		int k;
		for (k = 0; k < RDS_PAGING_NUM10_DIGITS; k++)
			prog[k] = (k < pd->msg_len) ? pd->msg_buf[k] : '_';
		prog[RDS_PAGING_NUM10_DIGITS] = '\0';
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: NUM10 addr=%02u-%04u flag=%s (assembling: \"%s\")\n",
		     addr / 10000, addr % 10000, PAG_AB(ab_flag), prog);
	}
}

/* paging, data group of a 10 digit or of an international functions message */
static void rds_page_num10_data(rds_decoder_t *rds, uint8_t ab_flag)
{
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];
	rds_paging_dec_t *pd = &rds->paging_dec;

	/* PSAC 3: 10-digit numeric data group, OR the international
	 * functions data group (X3 + F1..F7 hex). */
	if (pd->assembling && pd->msg_type == RDS_PAGING_INTLFUNC) {
		/* Block C: X3 (hi nibble) completes country code; F1 F2 F3.
		 * Block D: F4 F5 F6 F7. Functions use full hex 0-F. */
		uint8_t x3 = (b3 >> 12) & 0xF;
		pd->last_country_code += x3;
		uint8_t nib[7] = {
			(b3 >> 8) & 0xF, (b3 >> 4) & 0xF, b3 & 0xF,
			(b4 >> 12) & 0xF, (b4 >> 8) & 0xF, (b4 >> 4) & 0xF, b4 & 0xF
		};
		char tmp[8];
		int n = rds_paging_hex_decode(nib, 7, tmp, sizeof(tmp));
		memcpy(pd->msg_buf + pd->msg_len, tmp, n);
		pd->msg_len += n;
		pd->msg_buf[pd->msg_len] = '\0';
		pd->assembling = 0;
		pd->msg_valid = 1;
		pd->last_type = RDS_PAGING_INTLFUNC;
		pd->last_address = pd->address;
		memcpy(pd->last_msg, pd->msg_buf, pd->msg_len + 1);
		pd->last_msg_len = pd->msg_len;
		rds_paging_received(rds, ab_flag);
		return;
	}
	/* 10-digit numeric: data group (8 digits) */
	if (!pd->assembling || pd->msg_type != RDS_PAGING_NUM10) {
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 7A: NUM10 data without address, ignoring\n");
		return;
	}
	uint8_t nib[8] = {
		(b3 >> 12) & 0xF, (b3 >> 8) & 0xF, (b3 >> 4) & 0xF, b3 & 0xF,
		(b4 >> 12) & 0xF, (b4 >> 8) & 0xF, (b4 >> 4) & 0xF, b4 & 0xF
	};
	char tmp[9];
	rds_paging_bcd_decode(nib, 8, tmp, sizeof(tmp));
	memcpy(pd->msg_buf + pd->msg_len, tmp, 8);
	pd->msg_len += 8;
	pd->msg_buf[pd->msg_len] = '\0';
	pd->assembling = 0;
	pd->msg_valid = 1;
	pd->last_type = RDS_PAGING_NUM10;
	pd->last_address = pd->address;
	memcpy(pd->last_msg, pd->msg_buf, pd->msg_len + 1);
	pd->last_msg_len = pd->msg_len;
	rds_paging_received(rds, ab_flag);
}

/* paging, address group of an 18 digit message */
static void rds_page_num18_address(rds_decoder_t *rds, uint8_t ab_flag)
{
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];
	rds_paging_dec_t *pd = &rds->paging_dec;

	/* 18-digit numeric: address group */
	uint32_t addr = rds_paging_addr_unpack(b3, (b4 >> 8) & 0xFF);
	uint8_t nib[2] = { (b4 >> 4) & 0xF, b4 & 0xF };
	pd->address = addr;
	pd->msg_type = RDS_PAGING_NUM18;
	pd->assembling = 1;
	pd->assembly_start = get_time_t();
	pd->msg_len = 0;
	rds_paging_bcd_decode(nib, 2, pd->msg_buf, sizeof(pd->msg_buf));
	pd->msg_len = 2;
	pd->expected_psac = RDS_7A_PSAC_NUM18_DATA1;
	if (rds->verbose) {
		char prog[RDS_PAGING_NUM18_DIGITS + 1];
		int k;
		for (k = 0; k < RDS_PAGING_NUM18_DIGITS; k++)
			prog[k] = (k < pd->msg_len) ? pd->msg_buf[k] : '_';
		prog[RDS_PAGING_NUM18_DIGITS] = '\0';
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: NUM18 addr=%02u-%04u flag=%s (assembling: \"%s\")\n",
		     addr / 10000, addr % 10000, PAG_AB(ab_flag), prog);
	}
}

/* paging, one of the two data groups of an 18 digit or of an international 15 digit message */
static void rds_page_num18_data(rds_decoder_t *rds, uint8_t psac, uint8_t ab_flag)
{
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];
	rds_paging_dec_t *pd = &rds->paging_dec;

	/* PSAC 5/6: 18-digit national data groups, OR 15-digit
	 * international data groups (M.2.1.6.5). */
	if (pd->assembling && pd->msg_type == RDS_PAGING_INTL15) {
		if (psac == RDS_7A_PSAC_NUM18_DATA1) {
			/* Group 2: X3 (block C hi nibble) completes country
			 * code, then A1 A2 A3 (C) + A4 A5 A6 A7 (D). */
			uint8_t x3 = (b3 >> 12) & 0xF;
			pd->last_country_code += x3;
			uint8_t nib[7] = {
				(b3 >> 8) & 0xF, (b3 >> 4) & 0xF, b3 & 0xF,
				(b4 >> 12) & 0xF, (b4 >> 8) & 0xF, (b4 >> 4) & 0xF, b4 & 0xF
			};
			char tmp[8];
			int n = rds_paging_bcd_decode(nib, 7, tmp, sizeof(tmp));
			memcpy(pd->msg_buf + pd->msg_len, tmp, n);
			pd->msg_len += n;
			pd->expected_psac = RDS_7A_PSAC_NUM18_DATA2;
		} else {
			/* Group 3: A8..A15 (8 digits across C and D). */
			uint8_t nib[8] = {
				(b3 >> 12) & 0xF, (b3 >> 8) & 0xF, (b3 >> 4) & 0xF, b3 & 0xF,
				(b4 >> 12) & 0xF, (b4 >> 8) & 0xF, (b4 >> 4) & 0xF, b4 & 0xF
			};
			char tmp[9];
			int n = rds_paging_bcd_decode(nib, 8, tmp, sizeof(tmp));
			memcpy(pd->msg_buf + pd->msg_len, tmp, n);
			pd->msg_len += n;
			pd->msg_buf[pd->msg_len] = '\0';
			pd->assembling = 0;
			pd->msg_valid = 1;
			pd->last_type = RDS_PAGING_INTL15;
			pd->last_address = pd->address;
			memcpy(pd->last_msg, pd->msg_buf, pd->msg_len + 1);
			pd->last_msg_len = pd->msg_len;
			rds_paging_received(rds, ab_flag);
		}
		return;
	}
	/* 18-digit numeric: data groups */
	if (!pd->assembling || pd->msg_type != RDS_PAGING_NUM18) {
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 7A: NUM18 data without address, ignoring\n");
		return;
	}
	if (psac != pd->expected_psac) {
		if (rds->verbose)
			LOGP(DRADIO, LOGL_NOTICE, "RDS 7A: NUM18 PSAC out of sequence (got %d, expected %d)\n",
			     psac, pd->expected_psac);
		return;
	}
	uint8_t nib[8] = {
		(b3 >> 12) & 0xF, (b3 >> 8) & 0xF, (b3 >> 4) & 0xF, b3 & 0xF,
		(b4 >> 12) & 0xF, (b4 >> 8) & 0xF, (b4 >> 4) & 0xF, b4 & 0xF
	};
	char tmp[9];
	rds_paging_bcd_decode(nib, 8, tmp, sizeof(tmp));
	memcpy(pd->msg_buf + pd->msg_len, tmp, 8);
	pd->msg_len += 8;
	pd->msg_buf[pd->msg_len] = '\0';

	if (psac == RDS_7A_PSAC_NUM18_DATA2) {
		/* Complete */
		pd->assembling = 0;
		pd->msg_valid = 1;
		pd->last_type = RDS_PAGING_NUM18;
		pd->last_address = pd->address;
		memcpy(pd->last_msg, pd->msg_buf, pd->msg_len + 1);
		pd->last_msg_len = pd->msg_len;
		rds_paging_received(rds, ab_flag);
	} else {
		pd->expected_psac = RDS_7A_PSAC_NUM18_DATA2;
		if (rds->verbose) {
			char prog[RDS_PAGING_NUM18_DIGITS + 1];
			int k;
			for (k = 0; k < RDS_PAGING_NUM18_DIGITS; k++)
				prog[k] = (k < pd->msg_len) ? pd->msg_buf[k] : '_';
			prog[RDS_PAGING_NUM18_DIGITS] = '\0';
			LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: NUM18 addr=%02u-%04u (assembling: \"%s\")\n",
			     pd->address / 10000, pd->address % 10000, prog);
		}
	}
}

/* paging, address group of a message of variable length: alphanumeric, numeric or functions */
static void rds_page_variable_address(rds_decoder_t *rds, uint8_t ab_flag)
{
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];
	rds_paging_dec_t *pd = &rds->paging_dec;

	/* PSAC=8: address group for alpha or enhanced variable-length.
	 * Control byte in D lower byte determines message type via MT.
	 * Only ALPHA and VNUM use this -- tone/basic numeric do not. */
	uint32_t addr = rds_paging_addr_unpack(b3, (b4 >> 8) & 0xFF);
	uint8_t ctrl = b4 & 0xFF;
	uint8_t mt = (ctrl >> RDS_PAGING_CTRL_MT_SHIFT) & 0x03;
	pd->address = addr;
	pd->assembling = 1;
	pd->assembly_start = get_time_t();
	pd->msg_len = 0;
	pd->overflow_logged = 0;
	pd->expected_psac = RDS_7A_PSAC_ALPHA_DATA_FIRST;
	/* Enhanced control byte: MT1 MT0 NI R P3P2P1P0 */
	pd->last_ctrl = ctrl;
	pd->last_tonetype = 0;
	pd->assembly_mt = mt;
	pd->last_ni = (ctrl >> RDS_PAGING_CTRL_NI_BIT) & 1;
	pd->last_r_flag = (ctrl >> RDS_PAGING_CTRL_R_BIT) & 1;
	pd->last_call_counter = ctrl & 0x0F;
	pd->last_country_code = 0;
	pd->last_opc = 0;
	pd->intl_pending = pd->last_ni; /* expect country code in next group */
	pd->msg_type = (mt == RDS_PAGING_CTRL_MT_NUMERIC)   ? RDS_PAGING_VNUM
		       : (mt == RDS_PAGING_CTRL_MT_FUNCTIONS) ? RDS_PAGING_FUNCTIONS
							      : RDS_PAGING_ALPHA;
	if (rds->verbose)
		LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: %s addr=%02u-%04u flag=%s %s tx=%s cnt=%d ctrl=0x%02X (assembling)\n",
		     rds_paging_type_name(pd->msg_type),
		     addr / 10000, addr % 10000, PAG_AB(ab_flag),
		     PAG_NI(pd->last_ni), PAG_R(pd->last_r_flag),
		     pd->last_call_counter, ctrl);
}

/* paging, last data group of a message of variable length */
static void rds_page_variable_end(rds_decoder_t *rds, uint8_t ab_flag)
{
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];
	rds_paging_dec_t *pd = &rds->paging_dec;

	/* PSAC=0xF: end-of-message for alpha or vnum.
	 * This group carries the final data, not an empty sentinel. */
	if (!pd->assembling ||
	    (pd->msg_type != RDS_PAGING_ALPHA && pd->msg_type != RDS_PAGING_VNUM &&
	     pd->msg_type != RDS_PAGING_FUNCTIONS)) {
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 7A: end (PSAC=F) without address, ignoring\n");
		return;
	}
	if (pd->msg_type != RDS_PAGING_ALPHA) {
		/* VNUM / FUNCTIONS: extract 8 nibbles from blocks C and D */
		uint8_t nib[8] = {
			(b3 >> 12) & 0xF, (b3 >> 8) & 0xF, (b3 >> 4) & 0xF, b3 & 0xF,
			(b4 >> 12) & 0xF, (b4 >> 8) & 0xF, (b4 >> 4) & 0xF, b4 & 0xF
		};
		char tmp[9];
		int n = rds_paging_vdata_decode(pd->msg_type, nib, 8, tmp, sizeof(tmp));
		if (rds_paging_dec_room(pd, n)) {
			memcpy(pd->msg_buf + pd->msg_len, tmp, n);
			pd->msg_len += n;
		}
		/* Strip trailing BCD spaces (numeric only; functions has none) */
		if (pd->msg_type == RDS_PAGING_VNUM)
			while (pd->msg_len > 0 && pd->msg_buf[pd->msg_len - 1] == ' ')
				pd->msg_len--;
		rds_paging_dec_check_len(pd);
		pd->assembling = 0;
		pd->msg_buf[pd->msg_len] = '\0';
		pd->msg_valid = 1;
		pd->last_type = pd->msg_type;
		pd->last_address = pd->address;
		memcpy(pd->last_msg, pd->msg_buf, pd->msg_len + 1);
		pd->last_msg_len = pd->msg_len;
		rds_paging_received(rds, ab_flag);
	} else {
		/* Alpha: extract up to 4 characters from blocks C and D */
		if (rds_paging_dec_room(pd, 4)) {
			pd->msg_buf[pd->msg_len++] = (b3 >> 8) & 0xFF;
			pd->msg_buf[pd->msg_len++] = b3 & 0xFF;
			pd->msg_buf[pd->msg_len++] = (b4 >> 8) & 0xFF;
			pd->msg_buf[pd->msg_len++] = b4 & 0xFF;
		}
		/* Strip trailing padding (spaces 0x20) from final group */
		while (pd->msg_len > 0 && pd->msg_buf[pd->msg_len - 1] == 0x20)
			pd->msg_len--;
		rds_paging_dec_check_len(pd);
		pd->assembling = 0;
		pd->msg_buf[pd->msg_len] = '\0';
		pd->msg_valid = 1;
		pd->last_type = RDS_PAGING_ALPHA;
		pd->last_address = pd->address;
		memcpy(pd->last_msg, pd->msg_buf, pd->msg_len + 1);
		pd->last_msg_len = pd->msg_len;
		rds_paging_received(rds, ab_flag);
	}
}

/* paging, data group of a message of variable length */
static void rds_page_variable_data(rds_decoder_t *rds, uint8_t psac)
{
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];
	rds_paging_dec_t *pd = &rds->paging_dec;

	if (!pd->assembling ||
	    (pd->msg_type != RDS_PAGING_ALPHA && pd->msg_type != RDS_PAGING_VNUM &&
	     pd->msg_type != RDS_PAGING_FUNCTIONS)) {
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 7A: data (PSAC=%d) without address, ignoring\n", psac);
		return;
	}
	/* International mode (EN 50067 M.3.5.7): first data group
	 * has Block C = I1I2I3(12) + OPC(4), Block D = message data.
	 * Extract country code, then process Block D only. */
	if (pd->intl_pending) {
		pd->intl_pending = 0;
		uint8_t i1 = (b3 >> 12) & 0xF;
		uint8_t i2 = (b3 >> 8) & 0xF;
		uint8_t i3 = (b3 >> 4) & 0xF;
		pd->last_country_code = i1 * 100 + i2 * 10 + i3;
		pd->last_opc = b3 & 0xF;
		if (rds->verbose) {
			const char *cname = mcc_name(pd->last_country_code);
			LOGP(DRADIO, LOGL_NOTICE, "RDS Paging RX: %s addr=%02u-%04u international: MCC=%d (%s) OPC=%d\n",
			     rds_paging_type_name(pd->msg_type),
			     pd->address / 10000, pd->address % 10000,
			     pd->last_country_code,
			     cname ? cname : "unknown",
			     pd->last_opc);
		}
		/* Block D carries partial message data */
		if (pd->msg_type != RDS_PAGING_ALPHA) {
			uint8_t nib[4] = {
				(b4 >> 12) & 0xF, (b4 >> 8) & 0xF,
				(b4 >> 4) & 0xF, b4 & 0xF
			};
			char tmp[5];
			int n = rds_paging_vdata_decode(pd->msg_type, nib, 4, tmp, sizeof(tmp));
			if (rds_paging_dec_room(pd, n)) {
				memcpy(pd->msg_buf + pd->msg_len, tmp, n);
				pd->msg_len += n;
			}
		} else {
			/* Alpha: 2 chars from Block D */
			if (rds_paging_dec_room(pd, 2)) {
				pd->msg_buf[pd->msg_len++] = (b4 >> 8) & 0xFF;
				pd->msg_buf[pd->msg_len++] = b4 & 0xFF;
			}
		}
	} else if (pd->msg_type != RDS_PAGING_ALPHA) {
		/* VNUM / FUNCTIONS: 8 nibbles per group */
		uint8_t nib[8] = {
			(b3 >> 12) & 0xF, (b3 >> 8) & 0xF, (b3 >> 4) & 0xF, b3 & 0xF,
			(b4 >> 12) & 0xF, (b4 >> 8) & 0xF, (b4 >> 4) & 0xF, b4 & 0xF
		};
		char tmp[9];
		int n = rds_paging_vdata_decode(pd->msg_type, nib, 8, tmp, sizeof(tmp));
		if (rds_paging_dec_room(pd, n)) {
			memcpy(pd->msg_buf + pd->msg_len, tmp, n);
			pd->msg_len += n;
		}
	} else {
		/* 4 alpha characters per group */
		if (rds_paging_dec_room(pd, 4)) {
			pd->msg_buf[pd->msg_len++] = (b3 >> 8) & 0xFF;
			pd->msg_buf[pd->msg_len++] = b3 & 0xFF;
			pd->msg_buf[pd->msg_len++] = (b4 >> 8) & 0xFF;
			pd->msg_buf[pd->msg_len++] = b4 & 0xFF;
		}
	}
	/* Update expected PSAC (cycles 9-14) */
	pd->expected_psac = (psac < RDS_7A_PSAC_ALPHA_DATA_LAST) ? psac + 1 : RDS_7A_PSAC_ALPHA_DATA_FIRST;
	if (rds->verbose) {
		pd->msg_buf[pd->msg_len] = '\0';
		if (pd->msg_type == RDS_PAGING_VNUM) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS 7A: VNUM data PSAC=%d addr=%02u-%04u (assembling: \"%s...\")\n",
			     psac, pd->address / 10000, pd->address % 10000, pd->msg_buf);
		} else {
			char alpha_partial[RDS_PAGING_DISP_SIZE];
			rds_text_to_display((uint8_t *)pd->msg_buf, pd->msg_len, alpha_partial, sizeof(alpha_partial));
			LOGP(DRADIO, LOGL_NOTICE, "RDS 7A: ALPHA data PSAC=%d addr=%02u-%04u (assembling: \"%s...\")\n",
			     psac, pd->address / 10000, pd->address % 10000, alpha_partial);
		}
	}
}

/* group 7A: radio paging */
static void rds_group_paging(rds_decoder_t *rds)
{
	uint16_t b2 = rds->blocks[1];

	/* Group 7A: Radio Paging (EN 50067 Annex M)
	 * Block B bit 4: A/B flag, bits 3-0: PSAC */
	uint8_t ab_flag = (b2 >> RDS_7A_AB_FLAG_BIT) & 1;
	uint8_t psac = b2 & RDS_7A_PSAC_MASK;
	rds_paging_dec_t *pd = &rds->paging_dec;

	/* Check for A/B flag change -> new message */
	if (pd->assembling && ab_flag != pd->ab_flag) {
		if (rds->verbose)
			LOGP(DRADIO, LOGL_NOTICE, "RDS 7A: A/B flag changed (%d->%d), resetting reassembly\n",
			     pd->ab_flag, ab_flag);
		pd->assembling = 0;
		pd->msg_len = 0;
	}
	pd->ab_flag = ab_flag;

	/* Check timeout on partial messages */
	if (pd->assembling && pd->timeout_sec > 0) {
		time_t now = get_time_t();
		if (now - pd->assembly_start > pd->timeout_sec) {
			if (rds->verbose)
				LOGP(DRADIO, LOGL_NOTICE, "RDS 7A: reassembly timeout, discarding partial message\n");
			pd->assembling = 0;
			pd->msg_len = 0;
		}
	}

	switch (psac) {
	case RDS_7A_PSAC_FUNC_ADDR:
		rds_page_functions_address(rds, ab_flag);
		break;
	case RDS_7A_PSAC_INTL15:
		rds_page_intl15_address(rds, ab_flag);
		break;
	case RDS_7A_PSAC_TONE:
		rds_page_tone(rds, ab_flag);
		break;
	case RDS_7A_PSAC_NUM10_ADDR:
		rds_page_num10_address(rds, ab_flag);
		break;
	case RDS_7A_PSAC_NUM10_DATA:
		rds_page_num10_data(rds, ab_flag);
		break;
	case RDS_7A_PSAC_NUM18_ADDR:
		rds_page_num18_address(rds, ab_flag);
		break;
	case RDS_7A_PSAC_NUM18_DATA1:
	case RDS_7A_PSAC_NUM18_DATA2:
		rds_page_num18_data(rds, psac, ab_flag);
		break;
	case RDS_7A_PSAC_ALPHA_ADDR:
		rds_page_variable_address(rds, ab_flag);
		break;
	case RDS_7A_PSAC_ALPHA_END:
		rds_page_variable_end(rds, ab_flag);
		break;
	default:
		/* PSAC 9-14: data groups for alpha, vnum or functions */
		if (psac >= RDS_7A_PSAC_ALPHA_DATA_FIRST && psac <= RDS_7A_PSAC_ALPHA_DATA_LAST)
			rds_page_variable_data(rds, psac);
		else if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 7A: unknown PSAC=%d\n", psac);
		break;
	}
}

/* group 13A: enhanced radio paging */
static void rds_group_enhanced_paging(rds_decoder_t *rds)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* Group 13A: Enhanced Radio Paging (EN 50067 M.3.4)
	 * Address notification for battery saving.
	 * Only decoded as paging when enhanced paging is active (OPC 0).
	 * Per EN 50067: "13A groups are optional" and available for ODA
	 * when not used for paging. If OPC=0 or not yet received,
	 * this condition is false and falls through to ODA routing. */
	rds_paging_dec_t *pd = &rds->paging_dec;
	/* Block B bits 4-3: CS, bits 2-0: STY -- per EN 50067 Fig M.11a */
	uint8_t sty = (b2 >> RDS_13A_STY_SHIFT) & 0x07;

	if (sty == 0) {
		/* Sub-type 000: 25-bit address notification (one 13A group)
		 * Block B: CS[4:3], STY=000[2:0]
		 * Block C: IT[15:12], S1[11], S2[10], X[9], notify[24:16][8:0]
		 * Block D: notify[15:0] */
		static const char * const cs_desc[] = {
			"1-min cycle", "reserved", "2-min even", "2-min odd"
		};
		pd->cycle_selection = (b2 >> RDS_13A_CS_SHIFT) & 0x03;
		pd->interval_num    = (b3 >> RDS_13A_IT_SHIFT) & 0x0F;
		uint8_t  s1        = (b3 >> RDS_13A_S1_BIT) & 1;
		uint8_t  s2        = (b3 >> RDS_13A_S2_BIT) & 1;
		uint32_t notify_hi = b3 & RDS_13A_NOTIFY_HI_MASK;           /* bits 8:0 = notify[24:16] */
		uint32_t notify_lo = b4 & RDS_13A_NOTIFY_LO_MASK;           /* bits 15:0 = notify[15:0] */
		uint32_t word      = (notify_hi << 16) | notify_lo;
		pd->notify_bits    = word;
		pd->notify_50bit   = 0;
		pd->notify_sty     = sty;
		pd->enhanced_valid = 1;

		/* Count active notification bits */
		int active = 0;
		uint32_t tmp = word;
		while (tmp) { active += tmp & 1; tmp >>= 1; }

		LOGP(DRADIO, LOGL_NOTICE, "RDS 13A: notify STY=000 (25-bit) CS=%d (%s) "
		     "IT=%d notify=0x%07X (%d/25 sub-groups active) S1=%d S2=%d\n",
		     pd->cycle_selection, cs_desc[pd->cycle_selection],
		     pd->interval_num, word, active, s1, s2);
	} else if (sty == 1) {
		/* Sub-type 001: 50-bit notification, high half (bits 49-25)
		 * Block B: CS[4:3], STY=001[2:0]
		 * Block C: IT[15:12], S1[11], S2[10], X[9], notify[49:41][8:0]
		 * Block D: notify[40:25] (16 bits) */
		static const char * const cs_desc[] = {
			"1-min cycle", "reserved", "2-min even", "2-min odd"
		};
		pd->cycle_selection = (b2 >> RDS_13A_CS_SHIFT) & 0x03;
		pd->interval_num    = (b3 >> RDS_13A_IT_SHIFT) & 0x0F;
		uint32_t notify_hi  = b3 & RDS_13A_NOTIFY_HI_MASK;
		uint32_t notify_lo  = b4 & RDS_13A_NOTIFY_LO_MASK;
		pd->notify_bits_hi  = (notify_hi << 16) | notify_lo;
		pd->notify_50bit    = 1;
		pd->notify_sty      = sty;
		pd->enhanced_valid  = 1;

		LOGP(DRADIO, LOGL_NOTICE, "RDS 13A: notify STY=001 (50-bit high) CS=%d (%s) "
		     "IT=%d bits_49_25=0x%07X\n",
		     pd->cycle_selection, cs_desc[pd->cycle_selection],
		     pd->interval_num, pd->notify_bits_hi);
	} else if (sty == 2) {
		/* Sub-type 010: 50-bit notification, low half (bits 24-0)
		 * Block C: IT[15:12], S1[11], S2[10], X[9], notify[24:16][8:0]
		 * Block D: notify[15:0] */
		uint32_t notify_hi  = b3 & RDS_13A_NOTIFY_HI_MASK;
		uint32_t notify_lo  = b4 & RDS_13A_NOTIFY_LO_MASK;
		pd->notify_bits_lo  = (notify_hi << 16) | notify_lo;
		pd->notify_sty      = sty;

		/* Combine with previously received high half */
		pd->notify_bits = ((uint64_t)pd->notify_bits_hi << 25) | pd->notify_bits_lo;

		int active = 0;
		uint64_t tmp = pd->notify_bits;
		while (tmp) { active += tmp & 1; tmp >>= 1; }

		LOGP(DRADIO, LOGL_NOTICE, "RDS 13A: notify STY=010 (50-bit low) "
		     "bits_24_0=0x%07X combined=0x%013llX (%d/50 sub-groups active)\n",
		     pd->notify_bits_lo,
		     (unsigned long long)pd->notify_bits, active);
	} else if (sty == 3) {
		LOGP(DRADIO, LOGL_NOTICE, "RDS 13A: VAS (Value Added Services) "
		     "STY=011 C=0x%04X D=0x%04X\n", b3, b4);
	} else {
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 13A: STY=%d (reserved)\n", sty);
	}
}

/* group 14A: the information about the other network carried by the variant */
static void rds_14a_variant(rds_decoder_t *rds, rds_eon_entry_t *eon, uint16_t on_pi, int tp_on)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];

	int usage = b2 & RDS_14A_USAGE_MASK;

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS 14A: ON-PI=%04X Usage=%d TP=%d\n", 
		     on_pi, usage, tp_on);

	if (usage <= 3) {
		/* Variants 0-3: ON-PS Characters (IEC 62106 Table 17) */
		int pos = usage * 2;
		if (rds->group_mask & (1<<2)) { /* Block C valid */
			eon->ps[pos]   = (b3 >> 8) & 0xFF;
			eon->ps[pos+1] = b3 & 0xFF;
			eon->ps_segments |= (1 << usage);

			/* The same of the other network received last */
			rds->on_ps[pos]   = eon->ps[pos];
			rds->on_ps[pos+1] = eon->ps[pos+1];
			rds->on_ps_segments = eon->ps_segments;

			if (rds->verbose) {
				char on_ps_disp[9];
				memcpy(on_ps_disp, eon->ps, 8);
				for (int i = 0; i < 8; i++)
					if (on_ps_disp[i] < 0x20 || on_ps_disp[i] > 0x7E) 
						on_ps_disp[i] = ' ';
				on_ps_disp[8] = '\0';
				LOGP(DRADIO, LOGL_INFO, "RDS 14A: ON-PS segment %d/4. "
				     "Other Network (PI=%04X) Name=\"%s\"\n", 
				     usage+1, on_pi, on_ps_disp);
			}
		}
	}
	else if (usage == RDS_14A_VARIANT_AF) {
		/* Variant 4: AF Method A for ON */
		if (rds->group_mask & (1<<2)) {
			uint8_t code[2] = { (b3 >> 8) & 0xFF, b3 & 0xFF };

			/* an LF or MF code looks like an FM one: read a list from its count on */
			if (code[0] >= RDS_AF_COUNT_MIN && code[0] <= RDS_AF_COUNT_MAX) {
				eon->af_uncounted = 0;
				eon->af_counted = 1;
				eon->af_lf_mf_follows = 0;
			} else if (!eon->af_counted && eon->af_uncounted < RDS_EON_AF_UNCOUNTED)
				eon->af_uncounted++;

			for (int i = 0; i < 2; i++) {
				if (!eon->af_counted && eon->af_uncounted < RDS_EON_AF_UNCOUNTED)
					break;
				if (eon->af_lf_mf_follows) {
					int khz = rds_lf_mf_code_to_freq(code[i], rds->force_rbds || RDS_IS_ITU_REGION2(rds->ecc));

					eon->af_lf_mf_follows = 0;
					if (khz)
						eon_af_store(eon, khz, (code[i] <= 15) ? RDS_AF_FREQ_LF : RDS_AF_FREQ_MF);
				} else if (code[i] == RDS_AF_LF_MF_FOLLOWS)
					eon->af_lf_mf_follows = 1;
				else if (RDS_VALID_AF_CODE(code[i]))
					eon_af_store(eon, RDS_AF_FM_BASE + code[i], RDS_AF_FREQ_VHF);
			}

			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 14A: ON (PI=%04X) AFs: %d, %d "
				     "(count=%d)\n", on_pi, code[0], code[1], eon->af_count);
		} else {
			eon->af_lf_mf_follows = 0;
			eon->af_counted = 0;
		}
	}
	else if (usage >= RDS_14A_VARIANT_MAP_5 && usage <= RDS_14A_VARIANT_MAP_10) {
		/* Variants 5-10: Mapped AF */
		if (rds->group_mask & (1<<2))
			eon_mapped_store(rds, eon, usage, (b3 >> 8) & 0xFF, b3 & 0xFF);
	}
	else if (usage == 11) {
		if ((rds->group_mask & (1<<2)) && rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 14A: ON (PI=%04X) Unassigned "
			     "usage variant %d, data=0x%04X\n", on_pi, usage, b3);
	}
	else if (usage == RDS_14A_VARIANT_LINK) {
		/* Variant 12: Linkage Information (EN 50067 S.3.2.1.8, Fig 41/42)
		 * Block C (b15..b0):
		 *   b15 = LA (Linkage Actuator)
		 *   b14 = EG (Extended Generic): 0=national/ODA, 1=international/extended
		 *   b13 = X  (unassigned)
		 *   b12 = ILS (International Linkage Set): 0=national flat LSN, 1=CI+LI
		 *   b11..b0 = LSN (Linkage Set Number)
		 *     When ILS=0: flat 12-bit national LSN
		 *     When ILS=1: bits 11-8 = CI (Country Identifier), bits 7-0 = LI
		 */
		if (rds->group_mask & (1<<2)) {
			int la  = (b3 >> RDS_14A_LINK_LA_BIT)  & 1;
			int eg  = (b3 >> RDS_14A_LINK_EG_BIT)  & 1;
			int ils = (b3 >> RDS_14A_LINK_ILS_BIT) & 1;
			uint16_t lsn = b3 & RDS_14A_LINK_LSN_MASK;

			eon->linkage_la  = la;
			eon->linkage_eg  = eg;
			eon->linkage_ils = ils;
			eon->linkage_lsn = lsn;

			if (rds->verbose) {
				if (ils) {
					uint8_t ci = (lsn >> RDS_14A_LINK_CI_SHIFT) & 0x0F;
					uint8_t li = lsn & RDS_14A_LINK_LI_MASK;
					LOGP(DRADIO, LOGL_INFO, "RDS 14A: ON (PI=%04X) Linkage: "
					     "LA=%d EG=%d ILS=1 CI=0x%X LI=0x%02X\n",
					     on_pi, la, eg, ci, li);
				} else {
					LOGP(DRADIO, LOGL_INFO, "RDS 14A: ON (PI=%04X) Linkage: "
					     "LA=%d EG=%d ILS=0 LSN=0x%03X\n",
					     on_pi, la, eg, lsn);
				}
			}
		}
	}
	else if (usage == 13) {
		/* Variant 13: ON-PTY and ON-TA (IEC 62106 S6.1.5.14) */
		if (rds->group_mask & (1<<2)) {
			int on_pty = (b3 >> RDS_14A_INFO_PTY_SHIFT) & 0x1F;
			int on_ta  = b3 & RDS_14A_INFO_TA_MASK;

			eon->pty = on_pty;
			eon->ta = on_ta;
			eon->enable_flags |= RDS_EON_FLAG_PTY;

			/* The same of the other network received last */
			rds->on_pty = on_pty;
			rds->on_ta = on_ta;

			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 14A: ON (PI=%04X) Info: "
				     "PTY=%d (%s), TA=%s\n",
				     on_pi, on_pty, rds_get_pty_name(on_pty, rds->force_rbds || RDS_IS_RBDS(rds->ecc)),
				     on_ta ? "Yes" : "No");
		}
	}
	else if (usage == 14) {
		/* Variant 14: ON-PIN (IEC 62106 S6.1.5.14) */
		if (rds->group_mask & (1<<2)) {
			eon->pin = b3;
			eon->pin_day = (b3 >> 11) & 0x1F;
			eon->pin_hour = (b3 >> 6) & 0x1F;
			eon->pin_minute = b3 & 0x3F;

			/* The same of the other network received last */
			rds->on_pin = b3;

			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 14A: ON (PI=%04X) PIN: "
				     "Day %d, %02d:%02d\n", 
				     on_pi, eon->pin_day, eon->pin_hour, eon->pin_minute);
		}
	}
	else if (usage == 15) {
		/* Variant 15: Broadcaster Data (reserved) */
		if (rds->group_mask & (1<<2)) {
			eon->broadcaster_data = b3;

			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS 14A: ON (PI=%04X) Broadcaster: "
				     "0x%04X\n", on_pi, b3);
		}
	}
}

/* groups 14A and 14B: enhanced other networks */
static void rds_group_eon(rds_decoder_t *rds, int version)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b4 = rds->blocks[3];

	/* Group 14A/14B: Enhanced Other Networks (EON) - IEC 62106 S6.1.5.14 */
	/* Block D contains ON-PI (PI of the Other Network) */
	uint16_t on_pi = b4;
	int tp_on = (b2 >> RDS_14A_TP_ON_BIT) & 1;  /* TP flag for ON */
	
	/* Ignore if Block D is missing */
	if (!(rds->group_mask & (1<<3)))
		goto group14_done;
	

	/* a group of another station, or a wrong PI */
	if (rds->pi != rds->station_pi)
		goto group14_done;

	/* Find or create EON entry for this PI */
	rds_eon_entry_t *eon = NULL;
	int eon_idx = -1;
	
	/* Search existing entries */
	for (int i = 0; i < rds->eon_count; i++) {
		if (rds->eon[i].pi == on_pi) {
			eon = &rds->eon[i];
			eon_idx = i;
			break;
		}
	}
	
	/* Create new entry if not found and space available */
	if (!eon && rds->eon_count < RDS_EON_MAX_ENTRIES) {
		eon_idx = rds->eon_count++;
		eon = &rds->eon[eon_idx];
		memset(eon, 0, sizeof(*eon));
		eon->pi = on_pi;
		memset(eon->ps, ' ', 8);
		eon->ps[8] = '\0';
	}
	
	if (!eon) {
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 14A: EON database full, ignoring PI=%04X\n", on_pi);
		goto group14_done;
	}
	
	/* Update TP for this network */
	eon->tp = tp_on;
	eon->last_update = rds->groups_received;
	eon->groups++;
	
	/* The other network received last */
	rds->on_pi = on_pi;
	rds->on_tp = tp_on;

	if (version == 0) { /* 14A */
		rds_14a_variant(rds, eon, on_pi, tp_on);
	} else { /* 14B */
		/* Group 14B: TA Switch (IEC 62106 S6.1.5.14) */
		int ta_on = (b2 >> 3) & 1;  /* Block B bit 3 is TA for ON */
		
		eon->ta = ta_on;
		rds->on_ta = ta_on;
		
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 14B: ON (PI=%04X) TA Switch: TA=%s\n",
			     on_pi, ta_on ? "Yes" : "No");
	}
	
group14_done:
	; /* Empty statement for label */
}

/* least number of other groups between two groups 8A by the gap parameter (ISO 14819-1 7.5.2.5, table 6) */
static const int rds_tmc_gap[4] = { 3, 5, 8, 11 };

/* 1 when the value is another one than before */
static int rds_tmc_repeated(rds_tmc_repeated_t *r, uint32_t value)
{
	int changed = !r->known || (value != r->value && value == r->next);

	r->next = value;
	if (changed) {
		r->value = value;
		r->known = 1;
	}
	return changed;
}

/* The location table that the location codes belong to: a service that encrypts them gives number 0 in the system
 * information and the real number in the encryption administration group (ISO 14819-6 8.3.3). 0: not known */
static int rds_tmc_table(const rds_decoder_t *rds)
{
	int table = rds_dec_get_tmc_ltn(rds);

	if (!table && rds->tmc_admin.known)
		table = (rds->tmc_admin.value >> 10) & 0x3F;
	return table;
}

/* The country code of the location table, 0: not told. With the mode bit of variant 0 set (enhanced mode,
 * withdrawn by ISO 14819-1 7.5.2.6) its bits have another use. */
static int rds_tmc_country(const rds_decoder_t *rds)
{
	return (rds->tmc_system[0].value & 0x10) ? 0 : rds->tmc_system[1].value & 0x0F;
}

/* 1 when the service encrypts its location codes, 0 when not, -1 when that is not known yet. Location table
 * number 0 stands for encryption (ISO 14819-6 6.2.1); the test bits 0 of the encryption administration
 * group mean that the codes are sent in clear nevertheless (8.4.1). */
static int rds_tmc_encrypted(const rds_decoder_t *rds)
{
	if (rds->tmc_system[0].known && rds_dec_get_tmc_ltn(rds))
		return 0;
	if (rds->tmc_admin.known)
		return ((rds->tmc_admin.value >> 27) & 3) != 0;
	return rds->tmc_system[0].known ? 1 : -1;
}

void rds_dec_get_tmc_service(const rds_decoder_t *rds, rds_tmc_service_t *service)
{
	const rds_tmc_repeated_t *system = rds->tmc_system, *admin = &rds->tmc_admin;
	size_t len;

	*service = (rds_tmc_service_t){ .table = -1, .country = -1, .extended_country = -1, .service = -1, .scope = -1,
					.all_frequencies = -1, .gap = -1, .encryption_id = -1 };
	if (rds_tmc_table(rds))
		service->table = rds_tmc_table(rds);
	if (rds_tmc_country(rds))
		service->country = rds_tmc_country(rds);
	service->encrypted = rds_tmc_encrypted(rds);
	if (system[0].known) {
		service->scope = system[0].value & 0x0F;
		service->all_frequencies = (system[0].value >> 5) & 1;
	}
	if (system[1].known) {
		service->service = (system[1].value >> 6) & 0x3F;
		service->gap = rds_tmc_gap[(system[1].value >> 12) & 3];
	}
	if (system[2].known)
		service->extended_country = system[2].value & 0xFF;
	if (admin->known && service->encrypted == 1) {
		service->encryption_id = (admin->value >> 16) & 0x1F;
		if (!system[1].known)
			service->service = (admin->value >> 21) & 0x3F;
	}
	if (rds->tmc_provider_segments == 3)
		rds_text_to_display(rds->tmc_provider, 8, service->provider, sizeof(service->provider));
	for (len = strlen(service->provider); len && service->provider[len - 1] == ' '; len--)
		service->provider[len - 1] = '\0';
}

/* Location codes of another table, or encrypted in another way, have nothing to do with those before */
static void rds_tmc_service_changed(rds_decoder_t *rds, int table, int encrypted)
{
	if (table == rds_tmc_table(rds) && encrypted == rds_tmc_encrypted(rds))
		return;
	rds->tmc_known_count = 0;
	rds->tmc_asm.pending = 0;
}

/* System information of the traffic message channel: block 3 of the group 3A that announces
 * it (ISO 14819-1 7.5.2.2, figure 4). Y15-Y14 give the variant.
 * Variant 0: Y11-Y6 location table number (0: the location codes are encrypted, ISO 14819-6),
 *   Y5 the other frequencies of the programme carry the service too, Y4 mode of transmission,
 *   Y3-Y0 message geographical scope: international, national, regional, urban.
 * Variant 1: Y13-Y12 gap parameter, Y11-Y6 service identifier, Y3-Y0 location table country code.
 * Variant 2: Y7-Y0 extended country code of the location table. */
static void rds_tmc_system_info(rds_decoder_t *rds, uint16_t y)
{
	int table = rds_tmc_table(rds), encrypted = rds_tmc_encrypted(rds);

	if (y >> 14 < 3 && rds_tmc_repeated(&rds->tmc_system[y >> 14], y))
		rds_tmc_service_changed(rds, table, encrypted);

	switch (y >> 14) {
	case 0:
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO,
			     "RDS 3A TMC sys-info v0: LTN=%u%s AFI=%d M=%d scope=%c%c%c%c\n",
			     (y >> 6) & 0x3F, ((y >> 6) & 0x3F) ? "" : " (encrypted)", (y >> 5) & 1, (y >> 4) & 1,
			     (y & 8) ? 'I' : '-', (y & 4) ? 'N' : '-', (y & 2) ? 'R' : '-', (y & 1) ? 'U' : '-');
		break;
	case 1:
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO,
			     "RDS 3A TMC sys-info v1: SID=%u gap=%d groups LTCC=%u\n",
			     (y >> 6) & 0x3F, rds_tmc_gap[(y >> 12) & 0x3], y & 0xF);
		break;
	case 2:
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 3A TMC sys-info v2: LTECC=%02X\n", y & 0xFF);
		break;
	default:
		break;
	}
}

/* group 3A: application identification for open data */
static void rds_group_oda_announcement(rds_decoder_t *rds)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* Group 3A: Open Data Application Identification (IEC 62106 S6.1.5.5)
	 * Block B bits 4-0: Application Group Type code
	 * Block C: Application-specific message (ODA-dependent)
	 * Block D: Application Identification (AID) - 16-bit registered code
	 */
	int app_group = b2 & RDS_3A_APP_GROUP_MASK;
	uint16_t oda_message = b3;
	uint16_t aid = b4;
	
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS 3A: AppGroup=%d%c AID=%04X msg=%04X\n",
		     app_group >> 1, (app_group & 1) ? 'B' : 'A', aid, oda_message);
	
	/* Store ODA registration in oda_apps[] indexed by carrier group type
	 * This allows the decoder to later identify ODA data on other groups.
	 * EN 50067 S.3.1.5.4: code 0x00 = "not currently carried in associated
	 * group"; code 0x1F = "temporary data fault". These are encoder-status
	 * indicators, not real carrier-group assignments -- do not register them. */
	if ((rds->group_mask & (1<<3))) {  /* Block D (AID) valid */
		if (app_group == 0x00 || app_group == 0x1F) {
			/* Status indication only */
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS 3A: status code 0x%02X "
				     "(%s) AID=0x%04X -- not a carrier assignment\n",
				     app_group,
				     app_group == 0x00 ? "not carried" : "data fault",
				     aid);
		} else {
		rds_oda_app_t *oda = &rds->oda_apps[app_group];
		
		/* Check if this is a new or updated registration */
		int is_new = !oda->registered || oda->aid != aid;
		
		oda->carrier_group = app_group;
		oda->aid = aid;
		oda->message = oda_message;
		oda->registered = 1;
		oda->timestamp = get_time_t();
		
		if (is_new && rds->oda_app_count < 32)
			rds->oda_app_count++;
		
		if (rds->verbose) {
			const char *oda_name = "Unknown";
			/* Common ODA AIDs (EBU ODA Registry) */
			switch (aid) {
			case RDS_ODA_AID_DAB_XREF:    oda_name = "DAB Cross-Reference"; break;
			case RDS_ODA_AID_RT_PLUS:    oda_name = "RadioText Plus (RT+)"; break;
			case RDS_ODA_AID_ERT_PLUS:   oda_name = "RT+ for eRT"; break;
			case RDS_ODA_AID_ERT:        oda_name = "Enhanced RadioText (eRT)"; break;
			case RDS_ODA_AID_TMC_ALERT:
			case RDS_ODA_AID_TMC_ALERT2: oda_name = "TMC Alert-C"; break;
			case RDS_ODA_AID_STATION_LOGO: oda_name = "Station Logo"; break;
			}
			LOGP(DRADIO, LOGL_INFO, "RDS 3A: ODA %s - "
			     "AID=0x%04X (%s), carrier=Group %d%c, msg=0x%04X\n",
			     is_new ? "Registered" : "Updated",
			     aid, oda_name,
			     app_group >> 1, (app_group & 1) ? 'B' : 'A',
			     oda_message);
		}
		if ((aid == RDS_ODA_AID_TMC_ALERT || aid == RDS_ODA_AID_TMC_ALERT2)
		 && (rds->group_mask & (1<<2)))
			rds_tmc_system_info(rds, oda_message);
		} /* else: valid carrier assignment */
	}
}

/* group 3B: open data */
static void rds_group_3b(rds_decoder_t *rds)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* Group 3B: ODA-only (IEC 62106 S6.1.5.5)
	 * No standard meaning - entirely ODA application dependent.
	 * Block C: PI repeat (standard for all version B groups)
	 * Block D: ODA-specific payload
	 */
	int oda_payload_b = b2 & RDS_3B_PAYLOAD_MASK;
	uint16_t pi_repeat = b3;  /* Block C */
	uint16_t oda_data = b4;   /* Block D */
	
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS 3B: ODA-only payload=%02X PI=%04X data=%04X\n",
		     oda_payload_b, pi_repeat, oda_data);
	
	/* Check if an ODA is registered for group 3B (code 7 = 3<<1 | 1) */
	if (rds->oda_apps[7].registered) {
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 3B: ODA data for AID=0x%04X, "
			     "payload=%02X data=%04X\n",
			     rds->oda_apps[7].aid, oda_payload_b, oda_data);
	} else {
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS 3B: ODA data (no 3A registration yet)\n");
	}
}

/* groups 5A and 5B: transparent data channels */
static void rds_group_tdc(rds_decoder_t *rds, int version)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* Group 5: Transparent Data Channels (TDC) or ODA
	 * EN 50067 S.3.1.5.8, Fig 22 (5A) / Fig 23 (5B).
	 * Block B b4:0 = channel number (0-31).
	 * 5A: Block C + Block D = 4 data bytes (offsets C/D).
	 * 5B: Block C = PI repeat (offset C'), Block D = 2 data bytes. */
	uint8_t channel = b2 & 0x1F;
	uint8_t data[4];
	int len = 0;

	if (version == 0 && (rds->group_mask & (1<<2)) && (rds->group_mask & (1<<3))) {
		/* 5A: 4 bytes from blocks C and D */
		data[0] = (b3 >> 8) & 0xFF;
		data[1] =  b3       & 0xFF;
		data[2] = (b4 >> 8) & 0xFF;
		data[3] =  b4       & 0xFF;
		len = 4;
	} else if (version == 1 && (rds->group_mask & (1<<3))) {
		/* 5B: 2 bytes from block D; block C = PI repeat */
		data[0] = (b4 >> 8) & 0xFF;
		data[1] =  b4       & 0xFF;
		len = 2;
	}

	if (len > 0) {
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 5%c: TDC ch=%d %d bytes\n",
			     version ? 'B' : 'A', channel, len);
		if (rds->sink.tdc)
			rds->sink.tdc(rds->sink.arg, channel, data, len);
	}
}

/* groups 6A and 6B: in-house applications */
static void rds_group_in_house(rds_decoder_t *rds, int version)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* Group 6: In-House applications (IH) or ODA
	 * EN 50067 S.3.1.5.9, Fig 24.
	 * Block B b4:0 = operator-defined IH bits.
	 * 6A: Block C = 16-bit IH data (offset C), Block D = 16-bit IH data.
	 * 6B: Block C = PI repeat (offset C'), Block D = 16-bit IH data. */
	uint8_t b_payload = b2 & 0x1F;
	uint16_t c_data   = (rds->group_mask & (1<<2)) ? b3 : 0;
	uint16_t d_data   = (rds->group_mask & (1<<3)) ? b4 : 0;

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS 6%c: IH b_payload=%02X c=%04X d=%04X\n",
		     version ? 'B' : 'A', b_payload, c_data, d_data);
	if (rds->sink.ih)
		rds->sink.ih(rds->sink.arg, b_payload, version, c_data, d_data);
}

/* group 15A: long programme service name */
static void rds_group_long_ps(rds_decoder_t *rds)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* Group 15A: Long PS name (IEC 62106-2 6.8, figure 15)
	 * 8 segments x 4 bytes = 32 bytes of UTF-8 long programme service name.
	 * Block B[2:0] = segment (0-7); Block C+D = 4 bytes. */
	int seg = b2 & 0x07;
	int pos = seg * 4;

	if ((rds->group_mask & (1<<2)) && pos < RDS_LONG_PS_LEN - 1) {
		rds->long_ps[pos]     = (b3 >> 8) & 0xFF;
		rds->long_ps[pos + 1] =  b3       & 0xFF;
		rds->long_ps_status[pos]     = rds->block_status[2];
		rds->long_ps_status[pos + 1] = rds->block_status[2];
	}
	if ((rds->group_mask & (1<<3)) && pos + 2 < RDS_LONG_PS_LEN - 1) {
		rds->long_ps[pos + 2] = (b4 >> 8) & 0xFF;
		rds->long_ps[pos + 3] =  b4       & 0xFF;
		rds->long_ps_status[pos + 2] = rds->block_status[3];
		rds->long_ps_status[pos + 3] = rds->block_status[3];
	}
	rds->long_ps_segments |= (1 << seg);

	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS 15A: Long PS seg=%d\n", seg);

	/* all 8 segments received: the long PS is complete */
	if (rds->long_ps_segments == 0xFF)
		rds_changed(rds, RDS_CHANGE_LPS);
}

/* group 15B: fast basic tuning and switching information */
static void rds_group_fast_tuning(rds_decoder_t *rds)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b4 = rds->blocks[3];

	/* Group 15B: Fast Basic Tuning and Switching (EN 50067 S.3.1.5.21, Fig 39;
	 * IEC 62106-2 6.9, figure 16)
	 * Blocks 2 and 4 carry identical flag sets (TA/MS/DI/segment) for
	 * robustness -- if one block is lost the other still carries the update.
	 * Block 3 = PI repeat (offset C').
	 *
	 * Use block 2 when available; fall back to block 4 when block 2 is
	 * missing/uncorrectable. */
	uint16_t bflags;
	uint8_t  bflags_status;
	if (rds->group_mask & (1<<1)) {
		/* Block 2 (B) present */
		bflags        = b2;
		bflags_status = rds->block_status[1];
	} else {
		/* Block 2 absent but block 4 (D) may carry the same data */
		bflags        = b4;
		bflags_status = rds->block_status[3];
	}

	int ta  = (bflags & RDS_15B_TA_MASK)  >> RDS_15B_TA_BIT;
	int ms  = (bflags & RDS_15B_MS_MASK)  >> RDS_15B_MS_BIT;
	int di  = (bflags & RDS_15B_DI_MASK)  >> RDS_15B_DI_BIT;
	int seg =  bflags & RDS_15B_SEG_MASK;

	/* Update TA and M/S */
	rds->ta        = ta;
	rds->ta_status = bflags_status;
	rds->ms        = ms;
	rds->ms_status = bflags_status;

	/* Store DI bit into the appropriate decoder flag field, exactly as
	 * the 0A/0B path does (EN 50067 Table 9: seg0->d3=dynamic_pty   seg3->d0=stereo) */
	switch (seg) {
	case 0: rds->di_dynamic_pty    = di; break;
	case 1: rds->di_compressed     = di; break;
	case 2: rds->di_artificial_head= di; break;
	case 3: rds->di_stereo         = di; break;
	}
	rds->di_status = bflags_status;
	
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS 15B: TA=%d M/S=%d DI=%d seg=%d\n",
		     ta, ms, di, seg);
	
	if (rds->verbose)
		LOGP(DRADIO, LOGL_INFO, "RDS 15B: Fast Switching - "
		     "TA=%s, M/S=%s, DI[%d]=%d\n",
		     ta ? "Yes" : "No",
		     ms ? "Music" : "Speech",
		     seg, di);
}

/* a group type without a decoder of its own: logged, an open data group is noted */
static void rds_group_other(rds_decoder_t *rds, int group_type, int version)
{
	/* Unhandled group type -- check if ODA-eligible.
	 * Per IEC 62106, groups that can carry ODA data when
	 * announced via Group 3A:
	 *   5A/5B, 6A/6B, 7A, 8A, 9A, 11A/11B, 12A/12B, 13A, 13B
	 * Non-ODA unhandled:
	 *   4B:  Clock-Time (version B, no standard use)
	 *   15A: Fast Basic Tuning (RBDS only, long form)
	 */
	int gc = (group_type << 1) | version;
	int is_oda_eligible = (group_type == 5 || group_type == 6 ||
			       (group_type == 7 && version == 0) ||
			       group_type == 8 ||
			       (group_type == 9 && version == 0) ||
			       group_type == 11 || group_type == 12 ||
			       group_type == 13);
	if (is_oda_eligible && rds->oda_apps[gc].registered) {
		/* ODA registered -- handled by ODA routing below */
	} else if (is_oda_eligible) {
		if (rds->verbose) {
			int hint = !rds->paging_enabled &&
				   ((group_type == 7 && version == 0) || (group_type == 13 && version == 0));
			LOGP(DRADIO, LOGL_INFO, "RDS %d%c: ODA-eligible group (no 3A registration yet)%s%s%s\n",
			     group_type, version ? 'B' : 'A', hint ? " (" : "",
			     hint ? rds_paging_hint(rds) : "", hint ? " to decode as Radio Paging)" : "");
		}
	} else {
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS %d%c: Not decoded (no built-in handler)\n",
			     group_type, version ? 'B' : 'A');
	}
}

/* Group 8A: Traffic Message Channel (ALERT-C), ISO 14819-1 clause 7.
 * Block 2 bits 4-0 are X4-X0, block 3 is Y15-Y0, block 4 is Z15-Z0.
 * X4 = 1: tuning information. X4 = 0: a user message; X3 = 1 marks a
 * message of one group, X3 = 0 one group of a message of up to five. */

/* bits of optional content in one subsequent group of a message: Y11-Y0 and Z15-Z0 (ISO 14819-1 7.6.2) */
#define TMC_FREE_BITS		28
/* 15 seconds in bits at 1187.5 bit/s: the time within which the groups of one message are linked (ISO 14819-1 7.6) */
#define TMC_LINK_BITS		17812
/* 15 minutes in bits: the shortest time that a message stays valid after it was last received
 * (ISO 14819-1 6.5.2); one that comes later is a new message */
#define TMC_KNOWN_BITS		1068750
/* location codes of a first group that name a foreign location table (ISO 14819-1 6.7.2) */
#define TMC_FOREIGN_FIRST	64512
#define TMC_FOREIGN_LAST	65532
/* the location code for all locations (ISO 14819-1 6.5.5) */
#define TMC_ALL_LOCATIONS	65535

/* an alternative frequency code of the tuning information as text: codes 1 to 204 are
 * 87.6 to 107.9 MHz in steps of 100 kHz, 205 is the filler code */
static void rds_tmc_af_text(uint8_t code, char *text, size_t size)
{
	int freq = rds_af_code_to_freq(code);

	if (freq)
		snprintf(text, size, "%d.%d MHz", freq / 10, freq % 10);
	else if (code == 205)
		snprintf(text, size, "filler");
	else
		snprintf(text, size, "code %u", code);
}

/* four of the eight characters of the service provider's name (ISO 14819-1 7.5.3.2) */
static void rds_tmc_provider_name(rds_decoder_t *rds, int half)
{
	uint8_t *c = rds->tmc_provider + 4 * half;
	char text[33];

	c[0] = rds->blocks[2] >> 8;
	c[1] = rds->blocks[2] & 0xFF;
	c[2] = rds->blocks[3] >> 8;
	c[3] = rds->blocks[3] & 0xFF;
	rds->tmc_provider_segments |= 1 << half;
	if (rds->verbose) {
		rds_text_to_display(c, 4, text, sizeof(text));
		LOGP(DRADIO, LOGL_INFO, "RDS 8A TMC tuning: provider name v%d = \"%s\"\n", 4 + half, text);
	}
}

/* group 8A with T = 1: tuning information of the traffic message channel */
static void rds_tmc_tuning_info(rds_decoder_t *rds)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* X3-X0 give the variant; 4 to 9 are defined (ISO 14819-1 7.5.3.2, figure 5) */
	int variant = b2 & 0x0F;
	char af1[24], af2[24];

	if ((rds->group_mask & 0x0C) != 0x0C)
		return;
	switch (variant) {
	case 4: /* characters 1-4 of the service provider name */
	case 5: /* characters 5-8 of the service provider name */
		rds_tmc_provider_name(rds, variant - 4);
		break;
	case 6: /* two frequencies of the same service on another network, whose PI code is in block 4 */
		if (rds->verbose) {
			rds_tmc_af_text(b3 >> 8, af1, sizeof(af1));
			rds_tmc_af_text(b3 & 0xFF, af2, sizeof(af2));
			LOGP(DRADIO, LOGL_INFO,
			     "RDS 8A TMC tuning: ON PI=%04X AF %s, %s\n",
			     b4, af1, af2);
		}
		break;
	case 7: /* a frequency of the other network that is used only while tuned to the given frequency */
		if (rds->verbose) {
			rds_tmc_af_text(b3 >> 8, af1, sizeof(af1));
			rds_tmc_af_text(b3 & 0xFF, af2, sizeof(af2));
			LOGP(DRADIO, LOGL_INFO,
			     "RDS 8A TMC tuning: ON PI=%04X tuned %s mapped %s\n",
			     b4, af1, af2);
		}
		break;
	case 8: /* PI codes of two other networks that carry the same service */
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO,
			     "RDS 8A TMC tuning: ON PI1=%04X PI2=%04X\n",
			     b3, b4);
		break;
	case 9: /* another network with another service: Y15-Y10 location table number,
		 * Y9-Y6 message geographical scope, Y5-Y0 service identifier, block 4 its PI code */
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO,
			     "RDS 8A TMC tuning: ON PI=%04X service SID=%u MGS=%u LTN=%u\n",
			     b4, b3 & 0x3F, (b3>>6)&0xF, (b3>>10)&0x3F);
		break;
	default:
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG,
			     "RDS 8A TMC tuning: v%d C=%04X D=%04X\n",
			     variant, b3, b4);
		break;
	}
}

/* a field of the optional content of a message, the most significant bit first; pos counts
 * the bits from Y11 of the second group of the message */
static int rds_tmc_bits(const uint32_t *group, int pos, int count)
{
	int value = 0;

	for (int i = pos; i < pos + count; i++)
		value = (value << 1) | (int)((group[i / TMC_FREE_BITS] >> (TMC_FREE_BITS - 1 - i % TMC_FREE_BITS)) & 1);
	return value;
}

/* a start or stop time code as text (ISO 14819-1 5.5.8) */
static void rds_tmc_time_text(int code, char *text, size_t size)
{
	static const char * const month[12] = {
		"January", "February", "March", "April", "May", "June", "July",
		"August", "September", "October", "November", "December"
	};

	if (code <= 95)
		snprintf(text, size, "%02d:%02d", code / 4, (code % 4) * 15);
	else if (code <= 200)
		snprintf(text, size, "%02d:00 on day %d after the day of reception",
			 (code - 96) % 24, (code - 96) / 24 + 1);
	else if (code <= 231)
		snprintf(text, size, "day %d of the month", code - 200);
	else
		snprintf(text, size, "%s %s", ((code - 232) & 1) ? "end of" : "mid", month[(code - 232) / 2]);
}

const char *rds_tmc_item_name(const rds_tmc_item_t *item)
{
	static const char * const names[16] = {
		"duration", "control", "length", "speed_limit", "quantifier", "quantifier", "supplementary",
		"start_time", "stop_time", "event", "diversion", "destination", "precise_location",
		"cross_linkage", "separator", "other"
	};

	if (item->label == RDS_TMC_OTHER && (item->value == 1 || item->value == 2))
		return "telephone";
	return names[item->label & 15];
}

/* The meaning of the data field (ISO 14819-1 5.5.3 to 5.5.16) */
int rds_tmc_item_text(const rds_tmc_msg_t *msg, const rds_tmc_item_t *item, char *text, size_t size)
{
	static const char * const control[8] = {
		"urgency increased", "urgency reduced", "directionality changed",
		"duration type changed", "spoken duration changed", "diversion",
		"extent +8", "extent +16"
	};
	static const char * const accuracy[4] = { "100 m", "500 m", "1 km", "over 1 km" };
	static const char * const dynamics[4] = { "static", "approaching", "receding", "movement unknown" };
	int value = item->value;

	text[0] = '\0';
	switch (item->label) {
	case RDS_TMC_CONTROL:
		snprintf(text, size, "%s", control[value & 7]);
		break;
	case RDS_TMC_LENGTH:
		if (value == 0)
			snprintf(text, size, "over 100 km");
		else
			snprintf(text, size, "%d km",
				 value <= 10 ? value : value <= 15 ? 10 + 2 * (value - 10) : 20 + 5 * (value - 15));
		break;
	case RDS_TMC_SPEED_LIMIT:
		if (value >= 1 && value <= 26)
			snprintf(text, size, "%d km/h", 5 * value);
		break;
	case RDS_TMC_PRECISE_LOCATION:
		/* bits 10-0: distance from the primary location in steps of 100 m, bits 12-11:
		 * accuracy, bit 13: approximate, bits 15-14: movement of the hazard point */
		snprintf(text, size, "%d m, accuracy %s, %s, %s",
			 (value & 0x7FF) * 100, accuracy[(value >> 11) & 3],
			 (value & 0x2000) ? "approximate" : "reliable", dynamics[(value >> 14) & 3]);
		break;
	case RDS_TMC_OTHER:
		snprintf(text, size, "%s", msg->telephone);
		break;
	}
	return (int)strlen(text);
}

/* an item for the log, event and location codes with their names if a table is loaded */
static void rds_tmc_item_log(const rds_tmc_msg_t *msg, const rds_tmc_item_t *item, char *line, size_t size)
{
	const char *name = NULL;
	char text[160];

	rds_tmc_item_text(msg, item, text, sizeof(text));
	switch (item->label) {
	case RDS_TMC_START_TIME:
	case RDS_TMC_STOP_TIME:
		rds_tmc_time_text(item->value, text, sizeof(text));
		break;
	case RDS_TMC_EVENT:
		name = rds_tmc_event_desc(item->value);
		break;
	case RDS_TMC_DIVERSION:
	case RDS_TMC_DESTINATION:
	case RDS_TMC_CROSS_LINKAGE:
		name = (msg->foreign || msg->encrypted) ? NULL : rds_tmc_location_desc(item->value);
		break;
	case RDS_TMC_SEPARATOR:
		snprintf(line, size, "; separator");
		return;
	}
	if (name)
		snprintf(text, sizeof(text), "%s", name);
	snprintf(line, size, "; %s=%d%s%s%s", rds_tmc_item_name(item), item->value,
		 text[0] ? " (" : "", text, text[0] ? ")" : "");
}

/* the location code of the first group of a message of several groups when it names a foreign
 * location table (ISO 14819-1 6.7.2), else 0 */
static uint16_t rds_tmc_foreign_table(const rds_decoder_t *rds, uint16_t location)
{
	if (rds_tmc_encrypted(rds) || location < TMC_FOREIGN_FIRST || location > TMC_FOREIGN_LAST)
		return 0;
	return location;
}

/* event, location, direction and extent of a message as text; located is 0 while the location
 * code of a message with a foreign location table is not yet known. */
static void rds_tmc_basic_text(const rds_tmc_msg_t *msg, int located, char *text, size_t size)
{
	const char *desc = rds_tmc_event_desc(msg->event);
	const char *name = (msg->foreign || msg->encrypted) ? NULL : rds_tmc_location_desc(msg->location);

	snprintf(text, size, "event=%u%s%s%s", msg->event, desc ? " (" : "", desc ? desc : "", desc ? ")" : "");
	if (located)
		snprintf(text + strlen(text), size - strlen(text), " loc=%u%s%s%s",
			 msg->location, name ? " (" : "", name ? name : "", name ? ")" : "");
	if (msg->encrypted)
		snprintf(text + strlen(text), size - strlen(text), " (encrypted)");
	if (msg->foreign)
		snprintf(text + strlen(text), size - strlen(text), " (location table %u of country %X)",
			 msg->table, msg->country);
	snprintf(text + strlen(text), size - strlen(text), " dir=%s extent=%u",
		 msg->direction ? "neg" : "pos", msg->extent);
}

/* the next bits of the optional content, -1 when so many have not arrived */
static int rds_tmc_take(const rds_tmc_raw_t *raw, int *pos, int count)
{
	int value;

	if (*pos + count > raw->n_groups * TMC_FREE_BITS)
		return -1;
	value = rds_tmc_bits(raw->free_fmt, *pos, count);
	*pos += count;
	return value;
}

/* A telephone service (ISO 14819-1 5.5.16): digits of 4 bits, or after code 13 characters of 5 bits,
 * up to an end code; then the cost of a call: its unit of time, the number of decimals, the
 * amount, the place of the currency symbol and the numeric code of the currency (ISO 4217). */
static void rds_tmc_telephone(const rds_tmc_raw_t *raw, int pos, char *text, size_t size)
{
	static const char digits[] = "0123456789+#*";
	static const char * const unit[8] = {
		"free", "per second", "per minute", "per hour", "per call", "per day", "variable cost", ""
	};
	int letters = 0, code, per, decimals, cost, currency;
	size_t len = 0;

	text[0] = '\0';
	while ((code = rds_tmc_take(raw, &pos, letters ? 5 : 4)) != (letters ? 31 : 15)) {
		char c = '\0';

		if (code < 0)
			return;
		if (letters ? (code == 29 || code == 30) : (code == 14))
			len += snprintf(text + len, size - len, " option ");
		else if (letters)
			c = (code >= 1 && code <= 26) ? 'A' + code - 1 : (code == 27) ? ' ' : (code == 28) ? '-' : '\0';
		else if (code < 13)
			c = digits[code];
		if (letters ? (code == 0 || code == 30) : (code == 13))
			letters = !letters;
		if (c)
			len += snprintf(text + len, size - len, "%c", c);
		if (len >= size)
			return;
	}
	per = rds_tmc_take(raw, &pos, 3);
	if (per < 0 || per == 7)
		return;
	if (per == 0 || per == 6) {
		snprintf(text + len, size - len, ", %s", unit[per]);
		return;
	}
	decimals = rds_tmc_take(raw, &pos, 2);
	cost = rds_tmc_take(raw, &pos, 14);
	rds_tmc_take(raw, &pos, 1);
	currency = rds_tmc_take(raw, &pos, 8);
	if (cost >= 0 && currency >= 0)
		snprintf(text + len, size - len, ", %.*f %s, currency %03d", decimals, cost / pow(10.0, decimals), unit[per], currency);
}

/* The fields that a message of one group and the first group of several have in common (ISO 14819-1 7.4, 7.6.1) */
static void rds_tmc_first_fields(const rds_decoder_t *rds, const rds_tmc_raw_t *raw, rds_tmc_msg_t *msg)
{
	uint16_t flt = raw->x ? 0 : rds_tmc_foreign_table(rds, raw->d);

	msg->f         = (raw->x >> 3) & 1;
	msg->dp        = raw->x & 7;
	msg->diversion = msg->f ? (raw->c >> 15) & 1 : 0;
	msg->direction = (raw->c >> 14) & 1;
	msg->extent    = (raw->c >> 11) & 7;
	msg->event     = raw->c & 0x07FF;
	msg->location  = raw->d;
	msg->complete  = raw->complete;
	msg->encrypted = rds_tmc_encrypted(rds) == 1;
	msg->foreign   = (flt != 0);
	msg->table     = flt ? flt & 0x3F : rds_tmc_table(rds);
	msg->country   = flt ? (flt >> 6) & 0x0F : rds_tmc_country(rds);
}

/* The optional content is one bit stream over the subsequent groups: a 4 bit label, then a data
 * field whose length the label gives (ISO 14819-1 5.5.1, 7.6.2). Zeros after the last label read
 * as label 0 with the code 0, which is no duration. */
static void rds_tmc_read_items(const rds_tmc_raw_t *raw, rds_tmc_msg_t *msg)
{
	static const uint8_t width[16] = { 3, 3, 5, 5, 5, 8, 8, 8, 8, 11, 16, 16, 16, 16, 0, 6 };
	int pos = 0, label, value, control = 0;

	if (msg->foreign)
		msg->location = (uint16_t)rds_tmc_take(raw, &pos, 16);
	while (msg->item_count < RDS_TMC_ITEMS_MAX) {
		label = rds_tmc_take(raw, &pos, 4);
		value = (label < 0) ? -1 : rds_tmc_take(raw, &pos, width[label]);
		if (value < 0 || (label == RDS_TMC_DURATION && value == 0))
			break;
		msg->items[msg->item_count++] = (rds_tmc_item_t){ .label = label, .value = value };
		if (label == RDS_TMC_DURATION)
			msg->dp = value;
		if (label == RDS_TMC_CONTROL)
			control |= 1 << value;
		if (label == RDS_TMC_OTHER) {
			if (value == 1 || value == 2)
				rds_tmc_telephone(raw, pos, msg->telephone, sizeof(msg->telephone));
			break;
		}
	}
	/* a diversion route at the end of a message that lacks its last groups may be cut short (7.6) */
	while (!raw->complete && msg->item_count && msg->items[msg->item_count - 1].label == RDS_TMC_DIVERSION)
		msg->item_count--;
	if (control & (1 << 5))
		msg->diversion = 1;
	if (control & (1 << 6))
		msg->extent += 8;
	if (control & (1 << 7))
		msg->extent += 16;
}

/* Whether a message cancels another one or takes its place. The standard compares the update classes of the
 * events, which are in the event list (ISO 14819-1 6.4); without the list only the same event counts. */
static int rds_tmc_replaces(const rds_tmc_msg_t *msg, const rds_tmc_raw_t *raw, const rds_tmc_raw_t *old, uint16_t old_location)
{
	int same_place = (old->d == raw->d && old_location == msg->location);

	if (!msg->complete)
		return 0;
	if (msg->event != RDS_TMC_EVENT_NULL)
		return same_place && !((old->c ^ raw->c) & 0x47FF);
	if (msg->location == TMC_ALL_LOCATIONS && !msg->encrypted)
		return !msg->foreign || old->d == raw->d;
	return same_place;
}

/* Whether a message with the same first group as a known one tells nothing new. One without its last groups
 * is a repetition when the groups that have arrived are the same. */
static int rds_tmc_repeats(const rds_tmc_raw_t *raw, const rds_tmc_raw_t *old)
{
	if (raw->complete && (!old->complete || old->n_groups != raw->n_groups))
		return 0;
	return old->n_groups >= raw->n_groups && !memcmp(old->free_fmt, raw->free_fmt, raw->n_groups * sizeof(raw->free_fmt[0]));
}

/* Remember a message; 0 when it is a repetition */
static int rds_tmc_is_new(rds_decoder_t *rds, const rds_tmc_raw_t *raw, const rds_tmc_msg_t *msg)
{
	int i, oldest = 0;

	for (i = 0; i < rds->tmc_known_count; i++) {
		const rds_tmc_raw_t *old = &rds->tmc_known[i].raw;
		int same = (old->x == raw->x && old->c == raw->c && old->d == raw->d && rds->tmc_known[i].location == msg->location);
		int expired = (rds->bit_time - rds->tmc_known[i].time > TMC_KNOWN_BITS);

		if (same && !expired && rds_tmc_repeats(raw, old)) {
			rds->tmc_known[i].time = rds->bit_time;
			return 0;
		}
		if ((same && (expired || !old->complete)) || rds_tmc_replaces(msg, raw, old, rds->tmc_known[i].location))
			rds->tmc_known[i--] = rds->tmc_known[--rds->tmc_known_count];
	}
	for (i = 1; i < rds->tmc_known_count; i++) {
		if (rds->tmc_known[i].time < rds->tmc_known[oldest].time)
			oldest = i;
	}
	i = (rds->tmc_known_count < RDS_TMC_KNOWN_MAX) ? rds->tmc_known_count++ : oldest;
	rds->tmc_known[i].raw = *raw;
	rds->tmc_known[i].location = msg->location;
	rds->tmc_known[i].time = rds->bit_time;
	return 1;
}

static void rds_tmc_log(const rds_decoder_t *rds, const rds_tmc_msg_t *msg, int is_new)
{
	uint16_t event = msg->event, duration_event = msg->event;
	char basic[400], line[1024] = "", dp[100] = "";
	int i, control = 0;
	const char *duration;

	/* a duration belongs to the event before it (ISO 14819-1 5.5.9) */
	for (i = 0; i < msg->item_count; i++) {
		const rds_tmc_item_t *item = &msg->items[i];

		if (item->label == RDS_TMC_EVENT)
			event = item->value;
		if (item->label == RDS_TMC_CONTROL)
			control |= 1 << item->value;
		if (item->label == RDS_TMC_DURATION)
			duration_event = event;
		else
			rds_tmc_item_log(msg, item, line + strlen(line), sizeof(line) - strlen(line));
	}
	rds_tmc_basic_text(msg, 1, basic, sizeof(basic));
	duration = rds_tmc_duration_text(duration_event, msg->dp, (control >> 3) & 1, (control >> 4) & 1);
	if (msg->f || msg->dp)
		snprintf(dp, sizeof(dp), " duration=%u%s%s%s", msg->dp,
			 duration ? " (" : "", duration ? duration : "", duration ? ")" : "");
	LOGP(DRADIO, rds->verbose ? LOGL_INFO : LOGL_DEBUG, "RDS 8A TMC message%s%s: %s%s%s%s\n",
	     is_new ? "" : " (repeated)", msg->complete ? "" : " (last groups missing)", basic,
	     msg->diversion ? " (diversion)" : "", dp, line);
}

/* All groups of a message have arrived, or no more will come */
static void rds_tmc_message(rds_decoder_t *rds, const rds_tmc_raw_t *raw)
{
	rds_tmc_msg_t msg = {0};
	int is_new;

	rds_tmc_first_fields(rds, raw, &msg);
	/* the location of another table is in the second group */
	if (msg.foreign && !raw->n_groups)
		return;
	rds_tmc_read_items(raw, &msg);
	is_new = rds_tmc_is_new(rds, raw, &msg);
	if (rds->verbose || rds->debug)
		rds_tmc_log(rds, &msg, is_new);
	if (is_new && rds->sink.tmc)
		rds->sink.tmc(rds->sink.arg, &msg);
}

/* The open message of several groups ends. complete is 0 when its last groups are missing; what the
 * linked groups hold whole is still reported (ISO 14819-1 7.6). */
static void rds_tmc_message_end(rds_decoder_t *rds, int complete)
{
	rds->tmc_asm.pending = 0;
	rds->tmc_asm.raw.complete = complete;
	rds_tmc_message(rds, &rds->tmc_asm.raw);
}

/* a message of one group (ISO 14819-1 7.4) */
static void rds_tmc_single_group(rds_decoder_t *rds)
{
	rds_tmc_raw_t raw = { .x = rds->blocks[1] & 0x0F, .c = rds->blocks[2], .d = rds->blocks[3], .complete = 1 };

	rds_tmc_message(rds, &raw);
}

/* the first group of a message of several groups (ISO 14819-1 7.6.1): event, location,
 * direction and extent; X2-X0 is the continuity index that links the groups */
static void rds_tmc_first_group(rds_decoder_t *rds)
{
	rds_tmc_raw_t raw = { .c = rds->blocks[2], .d = rds->blocks[3] };
	uint8_t ci = rds->blocks[1] & 0x07;
	rds_tmc_msg_t msg = {0};

	/* each group is sent at least twice in succession (7.3) */
	if (rds->tmc_asm.pending && ci == rds->tmc_asm.ci && raw.c == rds->tmc_asm.raw.c && raw.d == rds->tmc_asm.raw.d)
		return;
	if (rds->tmc_asm.pending)
		rds_tmc_message_end(rds, 0);
	rds->tmc_asm.pending    = 1;
	rds->tmc_asm.ci         = ci;
	rds->tmc_asm.first_time = rds->bit_time;
	rds->tmc_asm.raw        = raw;

	rds_tmc_first_fields(rds, &raw, &msg);
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG,
		     "RDS 8A TMC multi-first: event=%u loc=%u dir=%s ext=%u CI=%u\n",
		     msg.event, msg.location, msg.direction ? "neg" : "pos", msg.extent, ci);
	if (rds->verbose) {
		char basic[400];

		rds_tmc_basic_text(&msg, !msg.foreign, basic, sizeof(basic));
		LOGP(DRADIO, LOGL_INFO, "RDS 8A TMC first group: %s\n", basic);
	}
}

/* a subsequent group of a message of several groups (ISO 14819-1 7.6.2): Y14 marks the second
 * group, Y13-Y12 count down to 0 in the last group, Y11-Z0 carry the optional content */
static void rds_tmc_subsequent_group(rds_decoder_t *rds)
{
	uint16_t b3 = rds->blocks[2];
	uint8_t ci = rds->blocks[1] & 0x07;
	int second = (b3 >> 14) & 1;
	int gsi = (b3 >> 12) & 0x3;
	uint32_t free_format = ((uint32_t)(b3 & 0x0FFF) << 16) | rds->blocks[3];
	int n = rds->tmc_asm.raw.n_groups;
	/* its place among the subsequent groups; the second group tells how many follow it */
	int place = second ? 0 : rds->tmc_asm.second_gsi - gsi;
	const char *refused = NULL;
	int in_sequence = 1;

	if (n > 0 && ci == rds->tmc_asm.ci && place >= 0 && place < n && second == (place == 0)
	 && gsi == rds->tmc_asm.second_gsi - place && free_format == rds->tmc_asm.raw.free_fmt[place]) {
		refused = " repeated";
	} else if (!rds->tmc_asm.pending || ci != rds->tmc_asm.ci) {
		refused = " not linked to a first group";
	} else if (place != n || (n == 0 && !second)) {
		refused = " out of sequence";
		in_sequence = 0;
	}
	if (rds->debug)
		LOGP(DRADIO, LOGL_DEBUG,
		     "RDS 8A TMC multi-follow: CI=%u SG=%d GSI=%d ff=0x%07X%s\n",
		     ci, second, gsi, free_format, refused ? refused : "");
	if (!in_sequence)
		rds_tmc_message_end(rds, 0);
	if (refused)
		return;
	if (second)
		rds->tmc_asm.second_gsi = (uint8_t)gsi;
	rds->tmc_asm.raw.free_fmt[n] = free_format;
	rds->tmc_asm.raw.n_groups = n + 1;
	if (gsi == 0)
		rds_tmc_message_end(rds, 1);
}

/* 8A groups with X4-X0 = 0: Y15-Y13 = 0 is the encryption administration group (ISO 14819-6 8.3): Y12-Y11 test
 * bits, Y10-Y5 service identifier, Y4-Y0 encryption identifier, Z15-Z10 location table number before
 * encryption (1-63). It counts when it has come twice: a single one may be a damaged group. */
static void rds_tmc_admin_group(rds_decoder_t *rds)
{
	uint16_t b3 = rds->blocks[2], b4 = rds->blocks[3];
	uint32_t value = ((uint32_t)b3 << 16) | b4;
	int table = rds_tmc_table(rds), encrypted = rds_tmc_encrypted(rds);

	if ((b3 >> 13) || !(b4 >> 10)) {
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 8A TMC: X=0 is no message group, C=%04X D=%04X\n", b3, b4);
		return;
	}
	if (!rds->tmc_admin.known && value != rds->tmc_admin.next) {
		rds->tmc_admin.next = value;
		return;
	}
	if (rds_tmc_repeated(&rds->tmc_admin, value))
		rds_tmc_service_changed(rds, table, encrypted);
	if (rds->verbose)
		LOGP(DRADIO, LOGL_INFO, "RDS 8A TMC encryption: test=%d%d SID=%u ENCID=%u LTNBE=%u\n",
		     (b3 >> 12) & 1, (b3 >> 11) & 1, (b3 >> 5) & 0x3F, b3 & 0x1F, b4 >> 10);
}

/* group 8A with T = 0: a traffic message of one group, or one group of a longer message */
static void rds_tmc_user_message(rds_decoder_t *rds)
{
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];

	/* blocks 3 and 4 both carry message bits */
	if ((rds->group_mask & 0x0C) != 0x0C)
		return;
	if ((b2 & 0x0F) == 0) {
		rds_tmc_admin_group(rds);
		return;
	}
	/* Before the system information it is not known whether the location codes are encrypted
	 * and to which table they belong */
	if (rds_tmc_encrypted(rds) < 0) {
		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS 8A TMC: X=%u before the system information, C=%04X D=%04X\n",
			     b2 & 0x0F, b3, rds->blocks[3]);
		return;
	}
	if (rds->tmc_asm.pending && rds->bit_time - rds->tmc_asm.first_time > TMC_LINK_BITS)
		rds_tmc_message_end(rds, 0);
	/* continuity index 7 is reserved (ISO 14819-1 7.6) and is read like 1 to 6, as transmissions
	 * use it for messages */
	if (b2 & 0x08)
		rds_tmc_single_group(rds);
	else if (b3 & 0x8000)
		rds_tmc_first_group(rds);
	else
		rds_tmc_subsequent_group(rds);
}

static void rds_decode_group(rds_decoder_t *rds)
{
	uint16_t pi = rds->blocks[0];
	uint16_t b2 = rds->blocks[1];
	uint16_t b3 = rds->blocks[2];
	uint16_t b4 = rds->blocks[3];

	/* The fields of the group by the field definition tables, into a frame */
	rds_frame_t frame;
	rds_group_decode(rds->blocks, rds->block_status, &frame, rds->debug, 0);
	
	/* Extract common fields from frame (table-driven extraction) */
	int group_type = (frame.group_type >> 1) & 0x0F;
	int version = frame.group_type & 1;
	int tp = frame.tp;
	int pty = frame.pty;
	
	/* PI comes from Block A - only update if reliably decoded
	 * Keep last known good PI for AF processing */
	if ((rds->group_mask & (1<<0)) && rds->block_status[0] <= 1) {
		rds->pi = frame.pi;
		rds->pi_status = rds->block_status[0];
		rds_check_station(rds);
	}
	
	/* PTY and TP come from Block B */
	if (rds->group_mask & (1<<1)) {
		rds->tp = tp;
		rds->tp_status = rds->block_status[1];
		rds->pty = pty;
		rds->pty_status = rds->block_status[1];
		rds_changed(rds, RDS_CHANGE_PTY);
	}
	
	/* Log every group type for consistent grep-ability.
	 * All groups get "RDS RX %d%c:" so you can grep for group cadence. */
	if ((rds->group_mask & (1<<1)) && rds->debug)
		LOGP(DRADIO, LOGL_DEBUG, "RDS RX %d%c: PI=%04X B2=%04X B3=%04X B4=%04X\n",
		     group_type, version ? 'B' : 'A', pi, b2, b3, b4);
	
	/* Per-group block quality (always log at DEBUG when debug enabled) */
	if (rds->debug) {
		LOGP(DRADIO, LOGL_DEBUG, "RDS QUALITY: blocks=[%c%c%c%c] status=[%s%s%s%s] mask=0x%X\n",
		     (rds->group_mask & (1<<0)) ? 'A' : '-',
		     (rds->group_mask & (1<<1)) ? 'B' : '-',
		     (rds->group_mask & (1<<2)) ? 'C' : '-',
		     (rds->group_mask & (1<<3)) ? 'D' : '-',
		     rds->block_status[0] == RDS_STATUS_VALID ? "ok" :
		       rds->block_status[0] == RDS_STATUS_CORRECTED ? "fec" : "BAD",
		     rds->block_status[1] == RDS_STATUS_VALID ? " ok" :
		       rds->block_status[1] == RDS_STATUS_CORRECTED ? " fec" : " BAD",
		     rds->block_status[2] == RDS_STATUS_VALID ? " ok" :
		       rds->block_status[2] == RDS_STATUS_CORRECTED ? " fec" : " BAD",
		     rds->block_status[3] == RDS_STATUS_VALID ? " ok" :
		       rds->block_status[3] == RDS_STATUS_CORRECTED ? " fec" : " BAD",
		     rds->group_mask);
	}
	
	/* REQUIRE Valid Block B for Group/Segment info.
	 * Block B carries group type, TP, PTY -- without it we cannot
	 * determine what kind of group this is (EN 50067 sec.3.1.2). */
	if (!(rds->group_mask & (1<<1))) {
		rds->groups_skipped_no_block_b++;
		if (rds->verbose)
			LOGP(DRADIO, LOGL_INFO, "RDS: Group skipped -- Block B missing "
			     "(cannot determine group type). PI=%04X Blocks=[%c%c%c%c]\n",
			     pi,
			     (rds->group_mask & (1<<0)) ? '+' : '-',
			     (rds->group_mask & (1<<1)) ? '+' : '-',
			     (rds->group_mask & (1<<2)) ? '+' : '-',
			     (rds->group_mask & (1<<3)) ? '+' : '-');
		/* the servers still get it (rds_group_received) */
		return;
	}
	
	/* Count this group type for distribution stats */
	int group_code_stat = (group_type << 1) | version;
	if (group_code_stat >= 0 && group_code_stat < 32)
		rds->group_type_counts[group_code_stat]++;
	
	if (group_type == 0)
		rds_group_basic_tuning(rds, version, tp, pty);
	else if (group_type == 1)
		rds_group_slow_labelling(rds, version);
	else if (group_type == 2)
		rds_group_radiotext(rds, version);
	else if (group_type == 4 && version == 0)
		rds_group_clock_time(rds);
	else if (group_type == 9 && version == 0)
		rds_group_ews(rds);
	else if (group_type == 10 && version == 0)
		rds_group_ptyn(rds);
	else if (group_type == 7 && version == 0 && rds_paging_group(rds, 14))
		rds_group_paging(rds);
	else if (group_type == 13 && version == 0 && rds_paging_group(rds, 26)
		 && rds->paging_dec.opc_valid && rds->paging_dec.opc != 0)
		rds_group_enhanced_paging(rds);
	else if (group_type == 14)
		rds_group_eon(rds, version);
	else if (group_type == 3 && version == 0)
		rds_group_oda_announcement(rds);
	else if (group_type == 3 && version == 1)
		rds_group_3b(rds);
	else if (group_type == 5)
		rds_group_tdc(rds, version);
	else if (group_type == 6)
		rds_group_in_house(rds, version);
	else if (group_type == 15 && version == 0)
		rds_group_long_ps(rds);
	else if (group_type == 15 && version == 1)
		rds_group_fast_tuning(rds);
	else
		rds_group_other(rds, group_type, version);
	
	/* Check for ODA groups that need routing to specific decoders */
	int group_code = (group_type << 1) | version;
	if (rds->oda_apps[group_code].registered) {
		rds_oda_app_t *oda = &rds->oda_apps[group_code];
		uint16_t aid = oda->aid;

		/* AID 0000: the group type has its normal feature (EN 50067 3.1.5.4), that of group 8A is TMC */
		if (aid == 0x0000 && group_code == RDS_GROUP_8A)
			aid = RDS_ODA_AID_TMC_ALERT;
		switch (aid) {
		case RDS_ODA_AID_RT_PLUS:
			rds_decode_rtplus(rds, rds->blocks, rds->block_status, &rds->rtplus, oda);
			break;
		case RDS_ODA_AID_ERT_PLUS:
			rds_decode_rtplus(rds, rds->blocks, rds->block_status, &rds->ert_plus, oda);
			break;
		case RDS_ODA_AID_ERT:
			rds_decode_ert(rds, rds->blocks, rds->block_status, oda);
			break;
		case RDS_ODA_AID_TMC_ALERT:
		case RDS_ODA_AID_TMC_ALERT2:
			if (version == 0 && (rds->group_mask & (1<<1)) &&
			    ((b2 >> 4) & 1))
				rds_tmc_tuning_info(rds);
			else if (version == 0 && (rds->group_mask & (1<<1)))
				rds_tmc_user_message(rds);
			break;
		default:
			/* ODA registered but no specific decoder -- log the raw data */
			if (rds->verbose)
				LOGP(DRADIO, LOGL_INFO, "RDS %d%c: ODA data for AID=0x%04X (no decoder), "
				     "B3=%04X B4=%04X\n",
				     group_type, version ? 'B' : 'A', aid, b3, b4);
			break;
		}
	}
}

/* I0, the modified Bessel function of order 0 (the Kaiser window) */
static double rds_bessel_i0(double x)
{
	double sum = 1.0, term = 1.0;

	for (int k = 1; k < 50; k++) {
		term *= (x / (2.0 * k)) * (x / (2.0 * k));
		sum += term;
		if (term < sum * 1e-12)
			break;
	}
	return sum;
}

/* A Kaiser-window low-pass FIR (Kaiser's formulas): cutoff fc, transition
 * width tw (both Hz), stop-band attenuation atten_db, at rate fs; odd
 * length, unity gain at 0 Hz. Returns the number of taps (at most max). */
static int rds_kaiser_lowpass(double *h, int max, double fc, double tw, double atten_db, double fs)
{
	double beta = (atten_db > 50.0) ? 0.1102 * (atten_db - 8.7) : 0.5842 * pow(atten_db - 21.0, 0.4) + 0.07886 * (atten_db - 21.0);
	int n = (int)ceil((atten_db - 7.95) / (14.36 * tw / fs)) + 1;
	double sum = 0.0;

	if (n > max)
		n = max;
	n |= 1;
	if (n > max)
		n -= 2;
	for (int k = 0; k < n; k++) {
		double t = k - (n - 1) / 2.0, x = 2.0 * t / (n - 1);
		double s = (t == 0.0) ? 2.0 * fc / fs : sin(2.0 * M_PI * fc / fs * t) / (M_PI * t);

		h[k] = s * rds_bessel_i0(beta * sqrt(1.0 - x * x)) / rds_bessel_i0(beta);
		sum += h[k];
	}
	for (int k = 0; k < n; k++)
		h[k] /= sum;
	return n;
}

/* Simple 1-pole IIR Low Pass Filter step (RC equivalent) */
/* General-purpose IIR filter step (Direct Form II Transposed)
 * Supports 1st through 5th order.
 * For order=0 (legacy 1-pole): y += a[0] * (x - y) */
static inline double iir_lpf_step(rds_iir_filter_t *f, double input)
{
	if (f->order == 0) {
		/* Legacy 1-pole: y += alpha * (x - y) */
		f->y[0] += f->a[0] * (input - f->y[0]);
		return f->y[0];
	}
	
	/* Standard IIR: y[n] = sum(b[k]*x[n-k]) - sum(a[k]*y[n-k]) for k=1..order
	 * a[0] is assumed to be 1.0 (normalized) */
	int n = f->order;
	
	/* Shift history */
	for (int k = n; k > 0; k--) {
		f->x[k] = f->x[k-1];
		f->y[k] = f->y[k-1];
	}
	f->x[0] = input;
	
	/* Compute output */
	double out = f->b[0] * f->x[0];
	for (int k = 1; k <= n; k++) {
		out += f->b[k] * f->x[k];
		out -= f->a[k] * f->y[k];
	}
	f->y[0] = out;
	return out;
}

/* Differential Biphase Decoding (EN 50067 1.6 and 1.7)
 *
 * DBPSK demodulation with automatic phase alignment.
 *
 * The RDS signal uses Differential BPSK where information is encoded in
 * phase CHANGES rather than absolute phase. This provides robustness
 * against 180deg phase ambiguity - receivers can lock to either phase.
 *
 * At the symbol rate (1187.5 Hz), we process pairs of integrated samples:
 * - Each biphase symbol spans 2 clock half-periods
 * - We maintain two candidate reading frames (even/odd alignment)
 * - Error counting determines which frame alignment is correct
 *
 * Differential decoding: output_bit = (current_symbol XOR previous_symbol)
 * This recovers the original data regardless of absolute carrier phase.
 */
#define FRAME_FIRST_DECISION	100	/* dumps (50 bits): the wrong frame counts a transition at about every data change */

static int rds_biphase_decode(rds_decoder_t *rds, double acc)
{
	int bit_decoded = 0;
	
	/* Determine symbol polarity (+1 or -1) */
	int s_acc = (acc >= 0) ? 1 : -1;
	int s_prev = (rds->prev_integral >= 0) ? 1 : -1;
	
	/* 
	 * Phase alignment error counting:
	 * Track sign changes between consecutive samples for each candidate frame.
	 * The correct frame alignment will have fewer unexpected transitions.
	 */
	if (s_acc != s_prev) {
		rds->total_errors[rds->biphase_counter % 2]++;
	}

	if (rds->frame_settled && (rds->biphase_counter % 2) == rds->reading_frame && rds->frame_skip)
		rds->frame_skip = 0;
	else if (rds->frame_settled && (rds->biphase_counter % 2) == rds->reading_frame) {
		/* Symbol decision: use dominant polarity of the pair */
		double symbol_sum = acc + rds->prev_integral;
		int sum_sign = (symbol_sum >= 0) ? 1 : -1;
		
		/* Track eye diagram quality (symbol confidence) */
		double confidence = fabs(symbol_sum);
		rds->sig_eye_sum += confidence;
		rds->sig_eye_count++;
		if (confidence < rds->sig_eye_min || rds->sig_eye_min == 0)
			rds->sig_eye_min = confidence;
		/* Count low-confidence decisions (near zero crossing) */
		if (confidence < rds->sig_eye_sum / (rds->sig_eye_count > 1 ? rds->sig_eye_count : 1) * 0.3)
			rds->sig_eye_weak++;
		
		/* Differential decode: XOR with previous symbol recovers data bit */
		int raw_bit = (sum_sign != rds->last_diff_bit) ? 1 : 0;
		rds->last_diff_bit = sum_sign;
		
		rds->curr_bit = raw_bit;
		rds->curr_soft = confidence;
		bit_decoded = 1;
	}
	
	/* Auto-phase alignment (every ~0.67 sec), the first one early: no
	 * bits before it. A bit given in the wrong frame is clean on a clean
	 * signal (half a symbol early); a block sync acquired on such bits
	 * slipped by one when the frame changed, because the change from 0
	 * to 1 gave the same pair's bit twice (the next pair starts one dump
	 * after the last bit). That pair is skipped now; the change from 1 to
	 * 0 leaves three dumps to the next bit and loses none. */
	if ((rds->frame_settled && rds->biphase_counter == 0)
	 || (!rds->frame_settled && rds->biphase_counter == FRAME_FIRST_DECISION)) {
		/* Prefer frame with FEWER errors */
		if (rds->total_errors[1 - rds->reading_frame] < rds->total_errors[rds->reading_frame]) {
			rds->reading_frame = 1 - rds->reading_frame;
			rds->sig_frame_flips++;
			if (rds->frame_settled && rds->reading_frame == 1)
				rds->frame_skip = 1;
		}
		rds->frame_settled = 1;
		/* Snapshot error counts before reset */
		rds->sig_biphase_err[0] = rds->total_errors[0];
		rds->sig_biphase_err[1] = rds->total_errors[1];
		rds->total_errors[0] = 0;
		rds->total_errors[1] = 0;
	}
	
	rds->prev_integral = acc;
	rds->biphase_counter = (rds->biphase_counter + 1) % 800;
	
	return bit_decoded;
}

/* The demodulator of a decoder fed samples (rds_decoder_process): the
 * subcarrier PLL, AGC, filters, pre-decimation and the report intervals */
static void rds_decoder_init_dsp(rds_decoder_t *rds, double samplerate)
{
	/* Initialize Subcarrier PLL (57 kHz) */
	rds->freq_subcarrier = 57000.0;

	/* AGC for Costas PLL error normalization:
	 * track signal magnitude with a slow IIR
	 * and normalize bb_i/bb_q before computing the Costas error.
	 * This ensures the error signal bb_i*bb_q has consistent magnitude
	 * regardless of input signal level.
	 *
	 * agc_alpha controls adaptation speed: smaller = slower, more stable.
	 * ~50 Hz bandwidth at 250 kHz -> alpha   2*pi*50/250000   0.00126
	 * This is slow enough to track the envelope without following
	 * instantaneous oscillations of the baseband signal.
	 */
	rds->agc_gain = 1e-4;  /* Initial power estimate (will converge quickly) */

	/* the front end (rds.h): about 30 kHz after it */
	rds->fe_d = (int)(samplerate / 30000.0 + 0.5);
	if (rds->fe_d < 1)
		rds->fe_d = 1;
	rds->fe_rate = samplerate / rds->fe_d;
	{
		/* band-pass: 57 kHz +-3.6 kHz kept, what folds onto it at
		 * fe_rate (from fe_rate - 3.6 kHz off 57 kHz on) 80 dB down */
		double tw = rds->fe_rate - 2.0 * 3600.0;
		int n = rds_kaiser_lowpass(rds->fe_g_re, RDS_FE_MAX1, rds->fe_rate / 2.0, tw, 80.0, samplerate);
		double w = 2.0 * M_PI * RDS_SUBCARRIER / samplerate;

		/* g[k] = h[k] e^(j w k), k the age of the input sample: the
		 * output is e^(j w t) times the band at baseband */
		for (int k = 0; k < n; k++) {
			double h = rds->fe_g_re[k];
			rds->fe_g_re[k] = h * cos(w * k);
			rds->fe_g_im[k] = h * sin(w * k);
		}
		rds->fe_n1 = n;
		/* low-pass at fe_rate: 2.4 kHz kept, 60 dB down from 3.4 kHz */
		rds->fe_n2 = rds_kaiser_lowpass(rds->fe_h2, RDS_FE_MAX2, 2900.0, 1000.0, 60.0, rds->fe_rate);
	}

	/* The loop constants, per baseband sample (fe_rate) now.
	 * AGC: as it ran per sample of the old stride (1 of every
	 * floor(sr / 200 kHz) input samples), the same bandwidth in Hz.
	 * Costas loop: the old one (about 2500 rad/s per unit error, error
	 * low-pass about 1 kHz) oscillates with the low-pass FIR's 1.8 ms
	 * delay; a loop gain of 250 /s with a 100 Hz error low-pass is in the
	 * middle of the range that decodes (200 - 400 /s, measured on real
	 * captures; the subcarrier is locked to the station's pilot, only
	 * the receiver's clock error is tracked). */
	{
		int stride = (int)(samplerate / 200000.0);
		if (stride < 1) stride = 1;
		double r = (samplerate / stride) / rds->fe_rate;	/* old steps per new one */
		double agc = 2.0 * M_PI * 50.0 / samplerate;
		if (agc > 0.01) agc = 0.01;

		rds->agc_alpha = 1.0 - pow(1.0 - agc, r);
		rds->filter_pll.a[0] = 1.0 - exp(-2.0 * M_PI * 100.0 / rds->fe_rate);
		rds->pll_beta = 250.0 / rds->fe_rate;
	}

	rds->status_interval = samplerate * 30.0;  /* Status dump every 30 seconds */
	rds->signal_debug_interval = samplerate * 1.0;  /* Signal debug every 1 second */
}

/* A decoder fed only groups (rds_decoder_feed_group / _feed_bit): no
 * demodulator, no sample rate */
int rds_decoder_init_groups(rds_decoder_t *rds, int debug, int verbose, int force_rbds)
{
	return rds_decoder_init(rds, 0.0, debug, verbose, 0.0, force_rbds);
}

int rds_decoder_init(rds_decoder_t *rds, double samplerate, int debug, int verbose, double time_constant_us, int force_rbds)
{
	memset(rds, 0, sizeof(*rds));

	/* the error correction table (one for all decoders, the same for
	 * all): filled here at the start, not on first use while stations run */
	if (!rds_fec_table_initialized)
		rds_fec_init();

	/* Initialize eRT chartable to default value */
	rds->ert_dec.chartable = RDS_ERT_CHARTABLE_DEFAULT;
	
	/* Initialize paging decoder timeout */
	rds->paging_dec.timeout_sec = RDS_PAGING_DEFAULT_TIMEOUT;
	
	rds->samplerate = samplerate;
	rds->debug = debug;
	rds->verbose = verbose;
	rds->force_rbds = force_rbds;
	rds->time_constant_us = time_constant_us;


	/* Log emphasis/mode mismatch hints once at startup.
	 * Do NOT auto-set ECC -- let the actual ECC from Group 1A determine the mode.
	 * The force_rbds flag only affects decoder interpretation (PTY names, callsign). */
	if (force_rbds && !RDS_IS_RBDS_EMPHASIS(time_constant_us) && time_constant_us > 0) {
		LOGP(DRADIO, LOGL_NOTICE, "RDS: --rbds forced but emphasis=%.0fus (RDS). "
		     "RBDS typically uses 75us.\n", time_constant_us);
		rds->rbds_hint_logged = 1;
	} else if (!force_rbds && RDS_IS_RBDS_EMPHASIS(time_constant_us)) {
		LOGP(DRADIO, LOGL_NOTICE, "RDS: emphasis=75us detected (RBDS/Americas). "
		     "Use --rbds to force RBDS decoding (US PTY names, callsign).\n");
		rds->rbds_hint_logged = 1;
	}
	
	/* the demodulator, not for a decoder fed only groups (samplerate 0) */
	if (samplerate > 0)
		rds_decoder_init_dsp(rds, samplerate);
	
	/* BER Init */
	for (int i=0; i<BER_WINDOW_SIZE; i++) rds->ber_history[i] = 1.0f;
	rds->ber_accumulator = (double)BER_WINDOW_SIZE;
	rds->ber_percent = 100.0;
	
	/* Initialize status to NONE */
	rds->pi_status = RDS_STATUS_NONE;
	rds->pty_status = RDS_STATUS_NONE;
	rds->tp_status = RDS_STATUS_NONE;
	rds->ta_status = RDS_STATUS_NONE;
	memset(rds->ps_status, RDS_STATUS_NONE, sizeof(rds->ps_status));
	memset(rds->rt_status, RDS_STATUS_NONE, sizeof(rds->rt_status));
	rds->ecc_status = RDS_STATUS_NONE;
	rds->language_status = RDS_STATUS_NONE;
	rds->tmc_id_status = RDS_STATUS_NONE;
	rds->paging_id_status = RDS_STATUS_NONE;
	rds->ews_channel_status = RDS_STATUS_NONE;
	rds->slc_broadcaster_status = RDS_STATUS_NONE;
	rds->pin_status = RDS_STATUS_NONE;
	rds->ct_status = RDS_STATUS_NONE;
	memset(rds->ptyn_status, RDS_STATUS_NONE, sizeof(rds->ptyn_status));
	rds->rt_display_version = 0xFF;  /* No version in display yet */
	memset(rds->ptyn, ' ', 8);
	rds->ptyn[8] = '\0';
	
	/* Initialize EON fields */
	memset(rds->on_ps, ' ', 8);
	rds->on_ps[8] = '\0';
	
	/* TODO: Enhanced Other Networks (EON) Implementation
	 * Current implementation tracks only the "current" Other Network (single-slot).
	 * A full implementation requires a database/list of networks because:
	 * 1. EON data is interleaved: The receiver may get a chunk of ON-PS for Station A,
	 *    then a Traffic Flag for Station B, then the next chunk for Station A.
	 * 2. ON-PS is 8 characters sent in 4 chunks (pairs). Reassembly requires
	 *    persistence per ON-PI.
	 * 3. Mapped Frequencies (AF) for multiple networks need storage to be useful.
	 */
	
	if (verbose && samplerate > 0)
		LOGP(DRADIO, LOGL_INFO, "RDS decoder initialized (IEC 62106 DBPSK, fs=%.0f, debug=%d, verbose=%d)\n", samplerate, debug, verbose);
	else if (verbose)
		LOGP(DRADIO, LOGL_INFO, "RDS decoder initialized (groups only, debug=%d, verbose=%d)\n", debug, verbose);
	return 0;
}

/* The receiver's paging decode: RDS_RX_PAGING_OFF / _AUTO / _ON (decoder init: off) */
void rds_decoder_set_paging(rds_decoder_t *rds, int mode)
{
	rds->paging_mode = mode;
	rds->paging_enabled = (mode == RDS_RX_PAGING_ON);
	rds->paging_seen = 0;
}

void rds_decoder_reset(rds_decoder_t *rds)
{
	/* the reassembly timeout, a setting inside the paging decode state */
	int paging_timeout_sec = rds->paging_dec.timeout_sec;
	size_t kept = offsetof(rds_decoder_t, RDS_DECODER_RECEIVED);

	/* Clear what was received; the configuration, the application side
	 * (files, callbacks) and the DSP continuity stay (rds.h) */
	memset((char *)rds + kept, 0, sizeof(*rds) - kept);

	/* a new station: the sink's display shows it from the start */
	if (rds->sink.new_station)
		rds->sink.new_station(rds->sink.arg, rds);

	/* the receiver's paging setting stays; auto detects the new station again */
	rds->paging_enabled = (rds->paging_mode == RDS_RX_PAGING_ON);

	/* Re-initialize decoder-specific defaults */
	rds->ert_dec.chartable = RDS_ERT_CHARTABLE_DEFAULT;
	rds->paging_dec.timeout_sec = paging_timeout_sec ? paging_timeout_sec : RDS_PAGING_DEFAULT_TIMEOUT;

	/* BER Init */
	for (int i = 0; i < BER_WINDOW_SIZE; i++)
		rds->ber_history[i] = 1.0f;
	rds->ber_accumulator = (double)BER_WINDOW_SIZE;
	rds->ber_percent = 100.0;
	
	/* Initialize status to NONE */
	rds->pi_status = RDS_STATUS_NONE;
	rds->pty_status = RDS_STATUS_NONE;
	rds->tp_status = RDS_STATUS_NONE;
	rds->ta_status = RDS_STATUS_NONE;
	memset(rds->ps_status, RDS_STATUS_NONE, sizeof(rds->ps_status));
	memset(rds->rt_status, RDS_STATUS_NONE, sizeof(rds->rt_status));
	rds->ecc_status = RDS_STATUS_NONE;
	rds->language_status = RDS_STATUS_NONE;
	rds->tmc_id_status = RDS_STATUS_NONE;
	rds->paging_id_status = RDS_STATUS_NONE;
	rds->ews_channel_status = RDS_STATUS_NONE;
	rds->slc_broadcaster_status = RDS_STATUS_NONE;
	rds->pin_status = RDS_STATUS_NONE;
	rds->ct_status = RDS_STATUS_NONE;
	memset(rds->ptyn_status, RDS_STATUS_NONE, sizeof(rds->ptyn_status));
	rds->rt_display_version = 0xFF;
	memset(rds->ptyn, ' ', 8);
	rds->ptyn[8] = '\0';
	memset(rds->on_ps, ' ', 8);
	rds->on_ps[8] = '\0';
	
	if (rds->verbose)
		LOGP(DRADIO, LOGL_INFO, "RDS decoder reset (new station)\n");
}

/* RDS codec, bits to groups: one received bit into the block synchroniser
 * (search: more than SYNC_THRESHOLD syndrome hits at the same position,
 * from at least two different blocks; flywheel: a block every 26 bits,
 * lost after SYNC_LOSS_GROUPS groups without a good block or with 43 of
 * the last 45 blocks not exact), the error correction and the group assembly; a
 * complete group to rds_decode_group(). The one path of the demodulated
 * bits (rds_decoder_process) and of bitstream files (rds_decoder_feed_bit). */
static void rds_block_valid(rds_decoder_t *rds, uint32_t reg);
static void rds_block_lost(rds_decoder_t *rds, int valid_syndrome, uint16_t offset);
static void rds_block_next(rds_decoder_t *rds);
static int rds_slip_block_a(const rds_decoder_t *rds, uint32_t reg);

/* Not in sync: every bit is looked at as the end of a block; in sync after enough blocks at the same place */
static void rds_decoder_search(rds_decoder_t *rds)
{
	/* Search Mode: Check every bit for valid syndrome */
	uint16_t block_index;
	if (rds_check_syndrome(rds->shift_reg, &block_index)) {
		/* Valid syndrome found. Track it for multi-hit confirmation. */
		int offset = rds->bit_time % 26;
		int pseudo_block = ((rds->bit_time / 26) + 4 - block_index) % 4;

		if (rds->debug)
			LOGP(DRADIO, LOGL_DEBUG, "RDS SYNC: Hit at offset=%d pseudo=%d block=%c\n",
				offset, pseudo_block, 'A'+block_index);

		/* Age out old hits */
		if (rds->sync_hit_time[offset][pseudo_block] < rds->bit_time - SYNC_CONFIRM_BITS) {
			rds->sync_hits[offset][pseudo_block] = 0;
			rds->sync_types[offset][pseudo_block] = 0;
		}

		/* Record this hit */
		rds->sync_hits[offset][pseudo_block]++;
		rds->sync_hit_time[offset][pseudo_block] = rds->bit_time;
		rds->sync_types[offset][pseudo_block] |= 1 << block_index;

		/* Enough hits, and from at least two different blocks of
		 * the group (Annex C.1.1) */
		if (rds->sync_hits[offset][pseudo_block] > SYNC_THRESHOLD
		 && (rds->sync_types[offset][pseudo_block] & (rds->sync_types[offset][pseudo_block] - 1))) {
			rds->synced = 1;
			rds->block_idx = (block_index + 1) & 0x03;
			rds->errors = 0;
			rds->blocks_in_group = 0;
			rds->group_error_count = 0;
			rds->blocks_received++;
			rds->group_mask = (1 << block_index);
			rds->nb_ok = 1;
			rds->nb_unsync = 0;
			rds->bit_count_in_block = 0;

			uint16_t data = (rds->shift_reg >> 10) & 0xFFFF;
			rds->blocks[block_index] = data;
			rds->blocks_ok++;
			rds->prev_wrong_offset = 0;
			rds->pending_flip = 0;
			rds->block_hist = 0;
			rds->block_hist_n = 0;
			/* this group's status: the blocks before it not
			 * received, it valid (no other group's left over) */
			memset(rds->block_status, RDS_STATUS_NONE, sizeof(rds->block_status));
			rds->block_status[block_index] = RDS_STATUS_VALID;

			LOGP(DRADIO, LOGL_NOTICE, "RDS SYNC: Acquired at offset %c (hits=%d)\n",
				'A'+block_index, rds->sync_hits[offset][pseudo_block]);

			/* Clear sync hit array */
			memset(rds->sync_hits, 0, sizeof(rds->sync_hits));
			memset(rds->sync_hit_time, 0, sizeof(rds->sync_hit_time));
			memset(rds->sync_types, 0, sizeof(rds->sync_types));
		}
	}
}

/* A block that does not check: error correction towards the expected offset. Returns 1 when it is lost */
static int rds_block_correct(rds_decoder_t *rds)
{
	int lost = 0;

	/* Mismatch or Invalid - Try FEC */
	uint32_t corrected_block;
	/* block 3: offset word C in a version A group, C' in a version B group
	 * (bit B0 of block B, received before it); the table of C' is index 4 */
	int fec_offset = rds->block_idx;
	if (rds->block_idx == 2 &&
	    (rds->group_mask & (1 << 1)) &&
	    (rds->blocks[1] & RDS_B2_VERSION_MASK))
		fec_offset = 4; /* C' table */
	static const uint16_t want_syndrome[5] = { RDS_SYNDROME_A, RDS_SYNDROME_B, RDS_SYNDROME_C, RDS_SYNDROME_D, RDS_SYNDROME_Cp };
	int flip_last = 0;
	int ok;

	/* demodulated bits: by their soft values; bitstream input: the
	 * burst table */
	if (rds->have_soft) {
		ok = rds_soft_correct(rds, rds->shift_reg, want_syndrome[fec_offset], &corrected_block, &flip_last);
		if (ok)
			rds->pending_flip = flip_last;
	} else
		ok = rds_correct_errors(rds->shift_reg, fec_offset, &corrected_block);
	if (ok) {
		/* FEC succeeded */
		rds->blocks[rds->block_idx] = (corrected_block >> 10) & 0xFFFF;
		rds->group_mask |= (1 << rds->block_idx);
		rds->block_status[rds->block_idx] = RDS_STATUS_CORRECTED;
		rds->blocks_ok++;
		rds->nb_ok++;
		rds->errors = 0;
		rds->sig_blocks_fec_period++;
	} else
		lost = 1;

	return lost;
}

static void rds_decoder_bit(rds_decoder_t *rds, int bit)
{
	rds_bit_received(rds, bit);

	rds->reg_prev = rds->shift_reg;
	rds->shift_reg = ((rds->shift_reg << 1) | (bit & 1)) & 0x3FFFFFF;	rds->bit_count++;
	rds->bit_count_in_block++;
	rds->bit_time++;

	if (!rds->synced) {
		rds_decoder_search(rds);
		return;
	}

	/* block A lost a bit ago: does it end here, a bit late? (M.2.1.5.1) */
	if (rds->slip_wait) {
		rds->slip_wait = 0;
		if (rds_slip_block_a(rds, rds->shift_reg)) {
			rds->slips++;
			LOGP(DRADIO, LOGL_NOTICE, "RDS SYNC: Clock slip, one bit (block A a bit late), corrected\n");
			rds_block_valid(rds, rds->shift_reg);
			rds->bit_count_in_block = 0;	/* block B from the next bit */
			rds->prev_wrong_offset = 0;
		} else {
			/* no: lost where it was, this bit is block B's first */
			rds_block_lost(rds, rds->slip_wait_valid, rds->slip_wait_offset);
			rds->prev_wrong_offset = rds->slip_wait_wrong;
		}
		rds_block_next(rds);
		return;
	}

	/* Synced Mode: Flywheel - only check at expected boundaries */
	if (rds->bit_count_in_block < 26)
		return;
	rds->bit_count_in_block = 0; /* Reset for next block */
	rds->blocks_received++;

	/* the block before was corrected in its last symbol: that symbol is
	 * this block's first bit's older one */
	if (rds->pending_flip) {
		rds->shift_reg ^= 1U << 25;
		rds->pending_flip = 0;
	}

	uint16_t offset = 0;
	int valid_syndrome = rds_check_syndrome(rds->shift_reg, &offset);

	/* block 3: C in a version A group, C' in a version B group (EN 50067
	 * 2.4), when block B of this group says which */
	if (valid_syndrome && rds->block_idx == 2 && (rds->group_mask & (1 << 1))) {
		uint16_t want = (rds->blocks[1] & RDS_B2_VERSION_MASK) ? RDS_SYNDROME_Cp : RDS_SYNDROME_C;

		if (rds_syndrome_calc(rds->shift_reg) != want)
			offset = 5;	/* the other one: not this group's */
	}

	int wrong_offset = valid_syndrome && (int)offset != rds->block_idx;
	int lost = 0;

	if (!wrong_offset && valid_syndrome) {
		/* Valid Match */
		rds_block_valid(rds, rds->shift_reg);
	} else if (wrong_offset && rds->prev_wrong_offset) {
		/* a valid block, but another one, and the block before it was
		 * another one as well (or C / C' of the other group version):
		 * no error correction towards the expected one. The code has
		 * bursts of 1 - 2 bits between offsets (C and D, A and B, A and
		 * D, B and C'): with the flywheel a block off every block is
		 * another one, and it "corrected" them each group and kept the
		 * sync. A single such block is an error burst in the right
		 * place, corrected as before (random errors: as often right). */
		lost = 1;
	} else {
		lost = rds_block_correct(rds);
	}
	if (lost && rds->block_idx == 0 && rds->slip_pi_known) {
		/* block A lost: a clock slip of one bit? (EN 50067 M.2.1.5.1)
		 * It ended a bit ago: received exactly there, the PI known */
		if (rds_slip_block_a(rds, rds->reg_prev)) {
			rds->slips++;
			LOGP(DRADIO, LOGL_NOTICE, "RDS SYNC: Clock slip, one bit (block A a bit early), corrected\n");
			rds_block_valid(rds, rds->reg_prev);
			rds->bit_count_in_block = 1;	/* the last bit: block B's first */
			rds->prev_wrong_offset = 0;
			rds_block_next(rds);
			return;
		}
		/* it ends with the next bit: decided there */
		rds->slip_wait = 1;
		rds->slip_wait_valid = valid_syndrome;
		rds->slip_wait_offset = offset;
		rds->slip_wait_wrong = wrong_offset;
		return;
	}
	if (lost)
		rds_block_lost(rds, valid_syndrome, offset);
	rds->prev_wrong_offset = wrong_offset;

	rds_block_next(rds);
}

/* the PI block received exactly at this place: syndrome A and the PI known */
static int rds_slip_block_a(const rds_decoder_t *rds, uint32_t reg)
{
	return rds_syndrome_calc(reg) == RDS_SYNDROME_A && ((reg >> 10) & 0xFFFF) == rds->slip_pi;
}

/* the expected block received without error (reg: its 26 bits) */
static void rds_block_valid(rds_decoder_t *rds, uint32_t reg)
{
	rds->blocks[rds->block_idx] = (reg >> 10) & 0xFFFF;
	rds->group_mask |= (1 << rds->block_idx);
	rds->block_status[rds->block_idx] = RDS_STATUS_VALID;
	/* the PI for the clock slip check: received exactly */
	if (rds->block_idx == 0) {
		rds->slip_pi = rds->blocks[0];
		rds->slip_pi_known = 1;
	}
	rds->blocks_ok++;
	rds->nb_ok++;
	rds->errors = 0;
	rds->sig_blocks_ok_period++;
}

/* the expected block lost (no valid syndrome, FEC failed) */
static void rds_block_lost(rds_decoder_t *rds, int valid_syndrome, uint16_t offset)
{
	if (rds->debug) {
		if (valid_syndrome)
			LOGP(DRADIO, LOGL_DEBUG, "RDS SYNC: Block %c wrong offset (expected %c got %s) reg=%07X freq=%.2f clk_phi=%.4f\n",
			     'A'+rds->block_idx, 'A'+rds->block_idx,
			     (offset == 5) ? "C/C' of the other group version" : (const char *[]){ "A", "B", "C", "D" }[offset & 3],
			     rds->shift_reg, rds->freq_subcarrier, rds->clock_phi);
		else
			LOGP(DRADIO, LOGL_DEBUG, "RDS SYNC: Block %c no valid syndrome, FEC failed, reg=%07X freq=%.2f clk_phi=%.4f bit_in_blk=%d\n",
			     'A'+rds->block_idx, rds->shift_reg,
			     rds->freq_subcarrier, rds->clock_phi, rds->bit_count_in_block);
	}
	/* lost: its status says so (it kept the previous
	 * group's, a server got the block as good) */
	rds->block_status[rds->block_idx] = RDS_STATUS_ERROR;
	rds->errors++;
	rds->blocks_bad++;
	rds->blocks_missing[rds->block_idx]++;
	rds->group_error_count++;
	rds->sig_blocks_bad_period++;
	rds->sig_block_miss[rds->block_idx]++;
	if (valid_syndrome)
		rds->sig_block_wrongoff++;
}

/* after a block: the next one, the group at its end, sync loss, BER */
static void rds_block_next(rds_decoder_t *rds)
{
	/* Annex M.2.1.5.2: 43 of the last 45 blocks not received exactly
	 * (corrected ones count as not) - the sync is lost */
	rds->block_hist = (rds->block_hist << 1) | (rds->block_status[rds->block_idx] != RDS_STATUS_VALID);
	if (rds->block_hist_n < 45)
		rds->block_hist_n++;
	if (rds->block_hist_n == 45 && __builtin_popcountll(rds->block_hist & ((1ULL << 45) - 1)) >= 43) {
		LOGP(DRADIO, LOGL_NOTICE, "RDS SYNC: Lost Sync (43 of the last 45 blocks not received exactly)\n");
		rds->synced = 0;
	}

	/* Always advance expected block index */
	rds->block_idx = (rds->block_idx + 1) & 0x03;

	/* Group Processing at end of cycle */
	if (rds->block_idx == 0) {
		rds_group_received(rds);
		rds->group_mask = 0;
		rds->sig_groups_period++;

		/* Sync loss detection */
		if (rds->nb_ok > 0)
			rds->nb_unsync = 0;
		else
			rds->nb_unsync++;

		if (rds->nb_unsync >= SYNC_LOSS_GROUPS) {
			LOGP(DRADIO, LOGL_NOTICE, "RDS SYNC: Lost Sync (%d groups with no valid blocks)\n", rds->nb_unsync);
			rds->synced = 0;
		}
		rds->nb_ok = 0;
	}

	/* BER Update (only on block boundaries) */
	rds->blocks_in_group++;
	if (rds->blocks_in_group >= 4) {
		float g_ber = (float)rds->group_error_count / 4.0;
		rds->ber_accumulator -= rds->ber_history[rds->ber_history_idx];
		rds->ber_history[rds->ber_history_idx] = g_ber;
		rds->ber_accumulator += g_ber;
		rds->ber_history_idx = (rds->ber_history_idx + 1) % BER_WINDOW_SIZE;
		rds->ber_percent = (rds->ber_accumulator / BER_WINDOW_SIZE) * 100.0;
		rds->blocks_in_group = 0;
		rds->group_error_count = 0;
	}
}

/* Feed a single decoded bit into the RDS decoder sync state machine.
 * This bypasses the DSP/PLL/biphase stages and feeds directly into
 * the block synchronizer + group decoder.
 * Used for binary .rds bitstream files (raw RDS bits, MSB first). */
void rds_decoder_feed_bit(rds_decoder_t *rds, int bit)
{
	rds->have_soft = 0;
	rds_decoder_bit(rds, bit);
}

static void rds_decoder_reports(rds_decoder_t *rds);

/* A symbol of the bit clock is complete: levels, lock detection, the bit to the block decoder */
static void rds_decoder_symbol(rds_decoder_t *rds, double bb_i, double bb_q)
{
	/* Track integrator dump values */
	{
		double abs_int = fabs(rds->integrator);
		if (abs_int > rds->sig_integrator_peak) rds->sig_integrator_peak = abs_int;
		rds->sig_integrator_sum += abs_int;
		rds->sig_dump_count++;
	}
	
	/* Lock detection:
	 * Track |I| vs |Q| at symbol dumps.
	 * When locked, I >> Q (signal is on I axis).
	 * locked = (sumI - sumQ) / sumI >= 0.5 */
	{
		rds->lock_sum_i += fabs(bb_i);
		rds->lock_sum_q += fabs(bb_q);
		rds->lock_count++;
		if (rds->lock_count >= 100) {
			double lock_ratio = (rds->lock_sum_i > 0) ?
			    (rds->lock_sum_i - rds->lock_sum_q) / rds->lock_sum_i : 0.0;
			rds->pll_locked = (rds->lock_sum_i > 0 && lock_ratio >= 0.5);
			if (rds->debug)
				LOGP(DRADIO, LOGL_DEBUG, "RDS LOCK: sumI=%.6f sumQ=%.6f ratio=%.4f (need>=0.5) locked=%d\n",
					     rds->lock_sum_i, rds->lock_sum_q, lock_ratio, rds->pll_locked);
			/* Sliding window: decay by half */
			rds->lock_sum_i *= 0.5;
			rds->lock_sum_q *= 0.5;
			rds->lock_count = 50;
		}
	}

	if (rds_biphase_decode(rds, rds->integrator)) {
		/* Got Bit */
		rds->sig_bits_period++;

		/* its soft value, then the codec: blocks,
		 * error correction, groups */
		if (rds->sym_mean <= 0.0)
			rds->sym_mean = rds->curr_soft;
		rds->sym_mean += (rds->curr_soft - rds->sym_mean) / 64.0;
		rds->sym_rel[(rds->bit_time + 1) & 63] = (rds->sym_mean > 0.0) ? rds->curr_soft / rds->sym_mean : 1.0;
		rds->have_soft = 1;
		rds_decoder_bit(rds, rds->curr_bit);
	}
	rds->integrator = 0;
}

void rds_decoder_process(rds_decoder_t *rds, sample_t *samples, int num,
                         double pilot_phase, double pilot_phasestep)
{
	(void)pilot_phase;
	(void)pilot_phasestep;
	int i;
	/* the subcarrier's range: 57 kHz +-6 Hz is the standard's, but real
	 * stations send their RDS 14 Hz low (their encoder not locked to the
	 * pilot); receive tolerant */
	const double FC_TOLERANCE = 50.0;
	const int n1 = rds->fe_n1, n2 = rds->fe_n2;
	const double nco_step = 2.0 * M_PI * rds->fe_d / rds->samplerate;

	for (i = 0; i < num; i++) {
		/* 1. Front end (rds.h): the band-pass at 57 kHz, every fe_d
		 * input samples */
		rds->fe_x[rds->fe_pos1] = rds->fe_x[rds->fe_pos1 + n1] = samples[i];
		if (++rds->fe_pos1 == n1)
			rds->fe_pos1 = 0;
		if (++rds->fe_ph < rds->fe_d)
			continue;
		rds->fe_ph = 0;
		rds->status_timer += rds->fe_d;
		rds->signal_debug_timer += rds->fe_d;

		/* Track input signal level */
		double abs_input = fabs(samples[i]);
		if (abs_input > rds->sig_input_peak) rds->sig_input_peak = abs_input;
		rds->sig_input_sum += abs_input;
		rds->sig_sample_count++;

		double z_re = 0.0, z_im = 0.0;
		{
			const double *x = &rds->fe_x[rds->fe_pos1 - 1 + n1];	/* the newest, older below */

			for (int k = 0; k < n1; k++) {
				z_re += rds->fe_g_re[k] * x[-k];
				z_im += rds->fe_g_im[k] * x[-k];
			}
		}

		/* the subcarrier NCO: baseband = e^(-j phase) z; I = LPF(x cos),
		 * Q = LPF(x sin) */
		rds->phase_subcarrier += nco_step * rds->freq_subcarrier;
		rds->phase_subcarrier = fmod(rds->phase_subcarrier, 2.0 * M_PI);
		if (rds->phase_subcarrier < 0.0)
			rds->phase_subcarrier += 2.0 * M_PI;
		double sc_sin, sc_cos;
		sincos(rds->phase_subcarrier, &sc_sin, &sc_cos);
		double bb_i = z_re * sc_cos + z_im * sc_sin;
		double bb_q = z_re * sc_sin - z_im * sc_cos;

		/* 2. the 2.4 kHz low-pass */
		rds->fe_bi[rds->fe_pos2] = rds->fe_bi[rds->fe_pos2 + n2] = bb_i;
		rds->fe_bq[rds->fe_pos2] = rds->fe_bq[rds->fe_pos2 + n2] = bb_q;
		if (++rds->fe_pos2 == n2)
			rds->fe_pos2 = 0;
		{
			const double *xi = &rds->fe_bi[rds->fe_pos2 - 1 + n2], *xq = &rds->fe_bq[rds->fe_pos2 - 1 + n2];

			bb_i = bb_q = 0.0;
			for (int k = 0; k < n2; k++) {
				bb_i += rds->fe_h2[k] * xi[-k];
				bb_q += rds->fe_h2[k] * xq[-k];
			}
		}

		/* 2b. Signal level tracking for debug/diagnostics */
		{
			double power = bb_i * bb_i + bb_q * bb_q;
			rds->agc_gain += rds->agc_alpha * (power - rds->agc_gain);
			if (rds->agc_gain < 1e-20) rds->agc_gain = 1e-20;
		}
		
		/* 3. Costas Error (normalized by signal power for consistent loop dynamics) */
		double err;
		{
			double power = rds->agc_gain;  /* Smoothed power estimate from step 2b */
			if (power > 1e-12)
				err = (bb_i * bb_q) / power;
			else
				err = 0.0;
		}
		double d_phi_sc = iir_lpf_step(&rds->filter_pll, err);
		
		/* Track baseband and PLL signal levels */
		{
			double abs_i = fabs(bb_i);
			double abs_q = fabs(bb_q);
			double abs_err = fabs(err);
			if (abs_i > rds->sig_bb_i_peak) rds->sig_bb_i_peak = abs_i;
			if (abs_q > rds->sig_bb_q_peak) rds->sig_bb_q_peak = abs_q;
			if (abs_err > rds->sig_pll_err_peak) rds->sig_pll_err_peak = abs_err;
			rds->sig_bb_i_sum += abs_i;
			rds->sig_bb_q_sum += abs_q;
			rds->sig_pll_err_sum += abs_err;
		}
		
		/* Update PLL (for subcarrier tracking only, not bit clock) */
		rds->phase_subcarrier -= rds->pll_beta * d_phi_sc;
		rds->freq_subcarrier  -= 0.5 * rds->pll_beta * d_phi_sc;
		
		/* Clamp subcarrier freq */
		if (rds->freq_subcarrier > 57000.0 + FC_TOLERANCE) rds->freq_subcarrier = 57000.0 + FC_TOLERANCE;
		if (rds->freq_subcarrier < 57000.0 - FC_TOLERANCE) rds->freq_subcarrier = 57000.0 - FC_TOLERANCE;

		/* 4. Bit clock recovery: the clock is the subcarrier / 48 (IEC
		 * 62106-1 4.7), from the tracked subcarrier frequency (a station
		 * off 57 kHz sends its bits off 1187.5 Hz by as much / 48); the
		 * phase from the baseband's zero crossings */
		rds->clock_phi += 2.0 * M_PI * (rds->freq_subcarrier / 48.0) / rds->fe_rate;
		
		/* Clock phase recovery: align to baseband zero crossings */
		int curr_sign = (bb_i >= 0) ? 1 : -1;
		int prev_sign = (rds->prev_bb_sample >= 0) ? 1 : -1;
		
		if (curr_sign != prev_sign) {
			/* Crossed zero. Nudge clock to align edge to zero crossing */
			double d_cphi = fmod(rds->clock_phi, M_PI);
			if (d_cphi >= M_PI / 2.0) d_cphi -= M_PI;
			rds->clock_phi -= 0.005 * d_cphi;
			rds->sig_zc_count++;
		}
		
		rds->clock_phi = fmod(rds->clock_phi, 2.0 * M_PI);
		if (rds->clock_phi < 0) rds->clock_phi += 2.0 * M_PI;
		
		int lo_clock = (rds->clock_phi < M_PI) ? 1 : -1;
		rds->prev_bb_sample = bb_i;

		/* 5. Symbol processing (at fe_rate, about 30 kHz) */
		{
			/* Integrate & dump */
			rds->integrator += bb_i * lo_clock;
			
			/* Dump on clock edge */
			if (lo_clock != rds->prev_clock_bit) {
				rds_decoder_symbol(rds, bb_i, bb_q);
			}
			rds->prev_clock_bit = lo_clock;
		}
	}

	rds_decoder_reports(rds);
}

/* Application side: the periodic reports, on the decoder's sample clock
 * (rds_decoder_process advances status_timer and signal_debug_timer) */
static void rds_decoder_reports(rds_decoder_t *rds)
{
	/* Signal-level debug report (every 1 second) */
	if (rds->signal_debug_timer >= rds->signal_debug_interval) {
		/*
		double avg_input = rds->sig_sample_count > 0 ? rds->sig_input_sum / rds->sig_sample_count : 0;
		double avg_bb_i = rds->sig_sample_count > 0 ? rds->sig_bb_i_sum / rds->sig_sample_count : 0;
		double avg_bb_q = rds->sig_sample_count > 0 ? rds->sig_bb_q_sum / rds->sig_sample_count : 0;
		double avg_pll_err = rds->sig_sample_count > 0 ? rds->sig_pll_err_sum / rds->sig_sample_count : 0;
		double avg_integrator = rds->sig_dump_count > 0 ? rds->sig_integrator_sum / rds->sig_dump_count : 0;
		double zc_rate = rds->sig_sample_count > 0 ? (double)rds->sig_zc_count / (rds->signal_debug_timer / rds->samplerate) : 0;
		int total_blocks = rds->sig_blocks_ok_period + rds->sig_blocks_fec_period + rds->sig_blocks_bad_period;
		double block_ok_pct = total_blocks > 0 ? 100.0 * rds->sig_blocks_ok_period / total_blocks : 0;
		double block_fec_pct = total_blocks > 0 ? 100.0 * rds->sig_blocks_fec_period / total_blocks : 0;
		double block_bad_pct = total_blocks > 0 ? 100.0 * rds->sig_blocks_bad_period / total_blocks : 0;
		double bit_rate = rds->sig_bits_period / (rds->signal_debug_timer / rds->samplerate);
		double avg_eye = rds->sig_eye_count > 0 ? rds->sig_eye_sum / rds->sig_eye_count : 0;
		LOGP(DRADIO, LOGL_DEBUG, "RDS SIGNAL: input peak=%.4f avg=%.6f | "
		     "bb_i peak=%.4f avg=%.6f | bb_q peak=%.4f avg=%.6f | I/Q=%.2f\n",
		     rds->sig_input_peak, avg_input,
		     rds->sig_bb_i_peak, avg_bb_i,
		     rds->sig_bb_q_peak, avg_bb_q,
		     (avg_bb_q > 0) ? avg_bb_i / avg_bb_q : 0.0);
		LOGP(DRADIO, LOGL_DEBUG, "RDS PLL: freq=%.2f Hz | err peak=%.6f avg=%.8f | "
		     "clock_phi=%.4f | frame=%d flips=%d | locked=%d pwr=%.2e\n",
		     rds->freq_subcarrier, rds->sig_pll_err_peak, avg_pll_err,
		     rds->clock_phi, rds->reading_frame, rds->sig_frame_flips,
		     rds->pll_locked, rds->agc_gain);
		LOGP(DRADIO, LOGL_DEBUG, "RDS DEMOD: integrator peak=%.4f avg=%.4f | "
		     "dumps=%ld | bits=%d (%.1f bps) | zc_rate=%.1f Hz | synced=%d BER=%.1f%%\n",
		     rds->sig_integrator_peak, avg_integrator,
		     rds->sig_dump_count, rds->sig_bits_period, bit_rate,
		     zc_rate, rds->synced, rds->ber_percent);
		LOGP(DRADIO, LOGL_DEBUG, "RDS EYE: avg=%.5f min=%.5f weak=%d/%ld | "
		     "biphase_err=[%d,%d] frame=%d flips=%d\n",
		     avg_eye, rds->sig_eye_min, rds->sig_eye_weak, rds->sig_eye_count,
		     rds->sig_biphase_err[0], rds->sig_biphase_err[1],
		     rds->reading_frame, rds->sig_frame_flips);
		LOGP(DRADIO, LOGL_DEBUG, "RDS BLOCKS: groups=%d | ok=%d(%.0f%%) fec=%d(%.0f%%) bad=%d(%.0f%%) | "
		     "period_miss=[A:%d B:%d C:%d D:%d] wrongoff=%d\n",
		     rds->sig_groups_period,
		     rds->sig_blocks_ok_period, block_ok_pct,
		     rds->sig_blocks_fec_period, block_fec_pct,
		     rds->sig_blocks_bad_period, block_bad_pct,
		     rds->sig_block_miss[0], rds->sig_block_miss[1],
		     rds->sig_block_miss[2], rds->sig_block_miss[3],
		     rds->sig_block_wrongoff);
		*/
		
		/* Timing drift debug - gated by --rds-debug */
		if (rds->debug) {
			int total_blocks = rds->sig_blocks_ok_period + rds->sig_blocks_fec_period + rds->sig_blocks_bad_period;
			double bit_rate = rds->sig_bits_period / (rds->signal_debug_interval / rds->samplerate);
			double dump_rate = rds->sig_dump_count / (rds->signal_debug_interval / rds->samplerate);
			(void)total_blocks;
			LOGP(DRADIO, LOGL_DEBUG, "RDS TIMING: freq=%.3f Hz (drift=%.3f) clk_phi=%.6f | "
			     "dumps=%ld (%.1f/s, expect 2375) bits=%d (%.2f bps, expect 1187.5) | ok=%d fec=%d bad=%d | BER=%.1f%%\n",
			     rds->freq_subcarrier, rds->freq_subcarrier - 57000.0,
			     rds->clock_phi,
			     rds->sig_dump_count, dump_rate,
			     rds->sig_bits_period, bit_rate,
			     rds->sig_blocks_ok_period, rds->sig_blocks_fec_period, rds->sig_blocks_bad_period,
			     rds->ber_percent);
		}
		
		/* Reset period counters */
		rds->signal_debug_timer = 0;
		rds->sig_bb_i_peak = 0;
		rds->sig_bb_q_peak = 0;
		rds->sig_bb_i_sum = 0;
		rds->sig_bb_q_sum = 0;
		rds->sig_pll_err_peak = 0;
		rds->sig_pll_err_sum = 0;
		rds->sig_input_peak = 0;
		rds->sig_input_sum = 0;
		rds->sig_integrator_peak = 0;
		rds->sig_integrator_sum = 0;
		rds->sig_sample_count = 0;
		rds->sig_dump_count = 0;
		rds->sig_zc_count = 0;
		rds->sig_frame_flips = 0;
		rds->sig_blocks_ok_period = 0;
		rds->sig_blocks_fec_period = 0;
		rds->sig_blocks_bad_period = 0;
		rds->sig_groups_period = 0;
		memset(rds->sig_block_miss, 0, sizeof(rds->sig_block_miss));
		rds->sig_block_wrongoff = 0;
		rds->sig_bits_period = 0;
		rds->sig_eye_sum = 0;
		rds->sig_eye_min = 0;
		rds->sig_eye_count = 0;
		rds->sig_eye_weak = 0;
	}
	
	/* the status report time (every 30 s of signal): the sink's */
	if (rds->status_timer >= rds->status_interval) {
		rds->status_timer = 0;
		if (rds->sink.report)
			rds->sink.report(rds->sink.arg, rds);
	}
}
int rds_dec_get_pi(rds_decoder_t *rds, uint16_t *pi)
{
	if (rds->groups_received > 0) {
		*pi = rds->pi;
		return 1;
	}
	return 0;
}

int rds_dec_get_ps(rds_decoder_t *rds, char *ps)
{
	if (rds->ps_segments == 0x0F) {
		memcpy(ps, rds->ps, 9);
		return 1;
	}
	return 0;
}

int rds_dec_get_rt(rds_decoder_t *rds, char *rt)
{
	if (rds->rt_segments) {
		memcpy(rt, rds->rt, 65);
		return 1;
	}
	return 0;
}

uint8_t rds_dec_get_rt_ab(const rds_decoder_t *rds)
{
	return rds ? rds->rt_ab : 0;
}

uint8_t rds_dec_get_rt_version(const rds_decoder_t *rds)
{
	return rds ? rds->rt_display_version : 0xFF;
}

uint8_t rds_dec_get_ecc(const rds_decoder_t *rds)
{
	return rds->ecc;
}

uint8_t rds_dec_get_language(const rds_decoder_t *rds)
{
	return rds->language_code;
}

uint8_t rds_dec_get_linkage_actuator(const rds_decoder_t *rds)
{
	return rds->linkage_actuator;
}

uint16_t rds_dec_get_tmc_id(const rds_decoder_t *rds)
{
	return rds->tmc_id;
}

uint16_t rds_dec_get_paging_id(const rds_decoder_t *rds)
{
	return rds->paging_id;
}

uint16_t rds_dec_get_ews_channel(const rds_decoder_t *rds)
{
	return rds->ews_channel;
}

uint16_t rds_dec_get_slc_broadcaster(const rds_decoder_t *rds)
{
	return rds->slc_broadcaster;
}

/* Colours of the display; empty without ANSI */
#define ANSI_BOLD    (ansi ? "\033[1m"    : "")
#define ANSI_DIM     (ansi ? "\033[2m"    : "")
#define ANSI_GREEN   (ansi ? "\033[32m"   : "")
#define ANSI_YELLOW  (ansi ? "\033[33m"   : "")
#define ANSI_CYAN    (ansi ? "\033[36m"   : "")
#define ANSI_RED     (ansi ? "\033[31m"   : "")
#define ANSI_RESET   (ansi ? "\033[0m"    : "")

/* Display: programme identification, service name, flags and radio text */
static void rds_display_identity(const rds_decoder_t *rds, int ansi, FILE *fp)
{
	/* --- Line 1: PI / PS / PTY / TP / TA / MS --- */
	{
		char ps_disp[32] = "--------";
		if (rds->ps_segments == 0x0F)
			rds_text_to_display((uint8_t *)rds->ps, 8, ps_disp, sizeof(ps_disp));
		else if (rds->ps_changes > 0)
			/* Use last successfully completed PS when current cycle is partial */
			rds_text_to_display((uint8_t *)rds->ps_prev_successful, 8,
			                    ps_disp, sizeof(ps_disp));

		const char *pty_name = rds_get_pty_name(rds->pty,
		                           rds->force_rbds || RDS_IS_RBDS(rds->ecc));
		const char *mode = RDS_IS_RBDS(rds->ecc) ? "RBDS" : "RDS";

		fprintf(fp, "| %sPI:%s %s%04X%s  %sPS:%s \"%s%-8s%s\"  "
		            "%sPTY:%s %d (%s) [%s]\n",
		        ANSI_DIM,  ANSI_RESET,
		        ANSI_BOLD, rds->pi,      ANSI_RESET,
		        ANSI_DIM,  ANSI_RESET,
		        ANSI_BOLD, ps_disp,      ANSI_RESET,
		        ANSI_DIM,  ANSI_RESET,
		        rds->pty,  pty_name ? pty_name : "?", mode);

		fprintf(fp, "|   %sTP:%s %s%-3s%s  %sTA:%s %s%-3s%s  "
		            "%sM/S:%s %s%-6s%s"
		            "                                     |\n",
		        ANSI_DIM,   ANSI_RESET,
		        rds->tp ? ANSI_GREEN : ANSI_DIM, rds->tp ? "Y" : "N", ANSI_RESET,
		        ANSI_DIM,   ANSI_RESET,
		        rds->ta ? ANSI_YELLOW : ANSI_DIM, rds->ta ? "YES" : "N", ANSI_RESET,
		        ANSI_DIM,   ANSI_RESET,
		        ANSI_BOLD,  rds->ms ? "Music" : "Speech", ANSI_RESET);
	}

	/* --- Line 2: RadioText --- */
	{
		char rt_disp[80] = "";
		if (rds->rt_segments) {
			rds_text_to_display((uint8_t *)rds->rt,
			                    rds->rt_version == 0 ? 64 : 32,
			                    rt_disp, sizeof(rt_disp));
		}
		if (rt_disp[0])
			fprintf(fp, "| %sRT:%s %s\"%-64s\"%s |\n",
			        ANSI_DIM,  ANSI_RESET,
			        ANSI_BOLD, rt_disp, ANSI_RESET);
		else
			fprintf(fp, "| %sRT:%s %s(not yet received)%s"
			            "                                              |\n",
			        ANSI_DIM, ANSI_RESET, ANSI_DIM, ANSI_RESET);
	}
}

/* Display: alternative frequencies */
static void rds_display_af(const rds_decoder_t *rds, int ansi, FILE *fp)
{
	/* --- Line 3: AF --- */
	{
		const rds_af_method_a_dec_t *afd = &rds->af_method_a_dec;
		int count = 0;
		/* Count valid entries */
		for (int i = 0; i < 25; i++) {
			if (afd->freq[i]) count++;
		}
		if (count > 0) {
			char af_buf[256] = "";
			int pos = 0;
			int shown = 0;
			for (int i = 0; i < 25 && shown < 10; i++) {
				if (!afd->freq[i]) continue;
				if (afd->type[i] == RDS_AF_FREQ_VHF) {
					pos += snprintf(af_buf + pos, sizeof(af_buf) - pos,
					                "%.1f", afd->freq[i] / 10.0);
				} else {
					pos += snprintf(af_buf + pos, sizeof(af_buf) - pos,
					                "%d(%s)", afd->freq[i],
					                afd->type[i] == RDS_AF_FREQ_LF ? "LF" : "MF");
				}
				shown++;
				if (shown < count && shown < 10)
					pos += snprintf(af_buf + pos, sizeof(af_buf) - pos, " | ");
			}
			if (count > 10)
				snprintf(af_buf + pos, sizeof(af_buf) - pos, " | ...");
			fprintf(fp, "| %sAF:%s %s%-56s%s  %s(%d %s)%s  |\n",
			        ANSI_DIM, ANSI_RESET,
			        ANSI_BOLD, af_buf, ANSI_RESET,
			        ANSI_DIM, count,
			        afd->complete ? "complete" : "partial",
			        ANSI_RESET);
		} else {
			fprintf(fp, "| %sAF:%s %s(no AF list)%s"
			            "                                                  |\n",
			        ANSI_DIM, ANSI_RESET, ANSI_DIM, ANSI_RESET);
		}
	}
}

/* Display: decoder identification, clock time, country and language */
static void rds_display_details(const rds_decoder_t *rds, int ansi, FILE *fp)
{
	/* --- Line 4: DI flags --- */
	{
#define DI_CHR(v)  ((v) ? (ansi ? "\033[32mS\033[0m" : "S") : \
                           (ansi ? "\033[2m_\033[0m" : "_"))
		fprintf(fp, "| %sDI:%s [%s] Has stereo  [%s] Artificial head"
		            "  [%s] Compressed  [%s] Dynamic PTY"
		            "                  |\n",
		        ANSI_DIM, ANSI_RESET,
		        DI_CHR(rds->di_stereo),
		        DI_CHR(rds->di_artificial_head),
		        DI_CHR(rds->di_compressed),
		        DI_CHR(rds->di_dynamic_pty));
#undef DI_CHR
	}

	/* --- Line 5: CT --- */
	if (rds->ct_valid) {
		int tz_h  = rds->ct_offset / 2;
		int tz_m  = (abs(rds->ct_offset) % 2) ? 30 : 0;
		int local_h = ((rds->ct_hour * 60 + rds->ct_minute) +
		               (tz_h * 60 + (rds->ct_offset >= 0 ? tz_m : -tz_m))
		              ) / 60 % 24;
		int local_m = ((rds->ct_hour * 60 + rds->ct_minute) +
		               (tz_h * 60 + (rds->ct_offset >= 0 ? tz_m : -tz_m))
		              ) % 60;
		fprintf(fp, "| %sCT:%s %s%02d:%02dZ%s  Offset%+.1fh  Local: %02d:%02d"
		            "                                         |\n",
		        ANSI_DIM, ANSI_RESET,
		        ANSI_BOLD, rds->ct_hour, rds->ct_minute, ANSI_RESET,
		        rds->ct_offset / 2.0,
		        local_h, local_m);
	}

	/* --- Line 6: ECC / Language --- */
	{
		const char *ecc_full = rds_get_ecc_name(rds->ecc);
		const char *lic_full = rds_get_language_name(rds->language_code);
		/* Truncate ECC country list to first entry for brevity */
		char ecc_short[32] = "?";
		if (ecc_full) {
			const char *paren = strchr(ecc_full, '(');
			size_t len = paren ? (size_t)(paren - ecc_full) : strlen(ecc_full);
			if (len > 31) len = 31;
			memcpy(ecc_short, ecc_full, len);
			ecc_short[len] = '\0';
			/* Strip trailing space */
			while (len > 0 && ecc_short[len-1] == ' ') ecc_short[--len] = '\0';
		}
		const char *lic_name = lic_full ? lic_full : "?";
		fprintf(fp, "| %sECC:%s %s%02X%s (%s)  %sLIC:%s %s%02X%s (%s)"
		            "                                 |\n",
		        ANSI_DIM, ANSI_RESET,
		        ANSI_BOLD, rds->ecc, ANSI_RESET, ecc_short,
		        ANSI_DIM, ANSI_RESET,
		        ANSI_BOLD, rds->language_code, ANSI_RESET, lic_name);
	}
}

/* Display: block error rate and counts of groups per type */
static void rds_display_counts(const rds_decoder_t *rds, int ansi, FILE *fp)
{
	/* --- Line 7: Block error rate + counts --- */
	{
		uint32_t total = rds->blocks_received ? rds->blocks_received : 1;
		double bler = 100.0 * rds->blocks_bad / total;
		const char *quality = bler < 0.5 ? "clean" :
		                      bler < 2.0 ? "fair"  : "poor";
		const char *qcol    = bler < 0.5 ? ANSI_GREEN :
		                      bler < 2.0 ? ANSI_YELLOW : ANSI_RED;
		fprintf(fp, "| %sBLER:%s %s%.3f%%%s (%s%s%s)  "
		            "OK:%lu  Err:%lu  Groups:%lu"
		            "                        |\n",
		        ANSI_DIM, ANSI_RESET,
		        ANSI_BOLD, bler, ANSI_RESET,
		        qcol, quality, ANSI_RESET,
		        (unsigned long)rds->blocks_ok,
		        (unsigned long)rds->blocks_bad,
		        (unsigned long)rds->groups_received);
	}

	/* --- Line 8: Group type distribution (top 5, rest folded) --- */
	{
		typedef struct { int idx; int cnt; } grp_entry_t;
		grp_entry_t top[5];
		int ntop = 0;
		uint32_t total = rds->groups_received ? rds->groups_received : 1;

		for (int i = 0; i < 32; i++) {
			if (!rds->group_type_counts[i]) continue;
			if (ntop < 5) {
				top[ntop].idx = i;
				top[ntop].cnt = rds->group_type_counts[i];
				ntop++;
				for (int j = ntop-1; j > 0 &&
				     top[j].cnt > top[j-1].cnt; j--) {
					grp_entry_t tmp = top[j]; top[j] = top[j-1]; top[j-1] = tmp;
				}
			} else if (rds->group_type_counts[i] > top[4].cnt) {
				top[4].idx = i;
				top[4].cnt = rds->group_type_counts[i];
				for (int j = 4; j > 0 && top[j].cnt > top[j-1].cnt; j--) {
					grp_entry_t tmp = top[j]; top[j] = top[j-1]; top[j-1] = tmp;
				}
			}
		}

		char gbuf[160] = "";
		int  gpos = 0;
		for (int i = 0; i < ntop; i++) {
			int    gi  = top[i].idx;
			double pct = 100.0 * (double)top[i].cnt / (double)total;
			gpos += snprintf(gbuf + gpos, sizeof(gbuf) - gpos,
			                 " %d%c:%.1f%%",
			                 gi >> 1, (gi & 1) ? 'B' : 'A', pct);
		}
		fprintf(fp, "| %sGroups:%s%s%-74s%s|\n",
		        ANSI_DIM, ANSI_RESET, ANSI_DIM, gbuf, ANSI_RESET);
	}
}

/* ============================================================
 * rds_decoder_display() -- formatted one-page RDS panel
 *
 * Writes a compact RDS display to fp.
 * No LOGP() prefix -- suitable for stdout, a log file, or
 * periodic screen-refresh (caller emits \033[H before calling).
 *
 * ASCII layout (78 chars wide, pure ASCII box-drawing):
 *
 *  +-- FM RDS -----------------------------------------------+
 *  | PI: XXXX  PS: "Station"  PTY: N (Name)  TP: Y  TA: N   |
 *  | RT: "Now playing: Song - Artist                        " |
 *  | AF: 98.8 | 97.3 | 99.5 MHz  (N freq, complete/partial) |
 *  | DI: [S]Has stereo  [_]Artificial head  [_]Dynamic PTY  |
 *  | CT: 2019-05-28T12:49Z  +1.0h  Local: 13:49             |
 *  | ECC: E1 (United Kingdom)  LIC: 9 (English)  Mode: RDS  |
 *  | BLER: 0.023%  OK:55595  Errors:13  Groups:55608         |
 *  | Groups: 0A:47.2%  2A:36.8%  1A:3.4%  10A:0.7%  ...    |
 *  +---------------------------------------------------------+
 *
 * ANSI colour: when ansi is 1 (the caller's choice, e.g. isatty).
 * ============================================================ */
void rds_decoder_display(const rds_decoder_t *rds, int ansi, FILE *fp)
{
	if (!rds || !fp) return;

	const char *sep = "+--------------------------------------------------------"
	                  "---------------------+";

	fprintf(fp, "%s%s%s\n", ANSI_CYAN, sep, ANSI_RESET);

	rds_display_identity(rds, ansi, fp);
	rds_display_af(rds, ansi, fp);
	rds_display_details(rds, ansi, fp);
	rds_display_counts(rds, ansi, fp);

	fprintf(fp, "%s%s%s\n", ANSI_CYAN, sep, ANSI_RESET);

#undef ANSI_BOLD
#undef ANSI_DIM
#undef ANSI_GREEN
#undef ANSI_YELLOW
#undef ANSI_CYAN
#undef ANSI_RED
#undef ANSI_RESET
}

/* The character that shows the reception status of a field in the status dump */
#define STATUS_CHAR(s) ((s) == RDS_STATUS_VALID ? '+' : \
	(s) == RDS_STATUS_CORRECTED ? '?' : \
	(s) == RDS_STATUS_ERROR ? 'X' : '_')

/* Status dump: programme identification, service name and the flags of the basic groups */
static void rds_status_identity(const rds_decoder_t *rds, const rds_pi_info_t *pi_info)
{
	char ps_display[64];
	int i;

	/* PS as UTF-8, control characters as <XX> */
	rds_text_to_display((uint8_t *)rds->ps, 8, ps_display, sizeof(ps_display));

	/* PI and PS with status beneath */
	{
		char ps_status_str[9];
		char pi_str[80];

		if (pi_info->pi_note)
			snprintf(pi_str, sizeof(pi_str), "%04X (%s)", rds->pi, pi_info->pi_note);
		else if (pi_info->callsign)
			snprintf(pi_str, sizeof(pi_str), "%04X (%s)", rds->pi, pi_info->callsign);
		else if (!pi_info->cc_valid)
			snprintf(pi_str, sizeof(pi_str), "%04X (CC=0)", rds->pi);
		else if (rds->ecc != 0) {
			/* ECC known -- show resolved country */
			const char *country = rds_get_country_code(pi_info->cc, rds->ecc);
			if (country[0] != '-')
				snprintf(pi_str, sizeof(pi_str), "%04X (%s)", rds->pi, country);
			else
				snprintf(pi_str, sizeof(pi_str), "%04X", rds->pi);
		} else
			snprintf(pi_str, sizeof(pi_str), "%04X", rds->pi);

		for (i=0; i<8; i++) {
			ps_status_str[i] = STATUS_CHAR(rds->ps_status[i]);
		}
		ps_status_str[8] = '\0';
		LOGP(DRADIO, LOGL_NOTICE, "PI=%-11s %c  PS=\"%s\"  Sync=%s  BER=%.1f%%\n",
		     pi_str, STATUS_CHAR(rds->pi_status), ps_display,
		     rds->synced ? "Y" : "N",
		     rds->ber_percent);
		{
			const char *ecc_note = "";
			const char *mode_hint = "";
			if (rds->ecc == 0 && pi_info->cc_valid) {
				ecc_note = " (ECC unknown)";
				/* Hint: PI looks like a valid RBDS callsign */
				if (!pi_info->is_rbds && rds_get_callsign(rds->pi) != NULL)
					mode_hint = " -- may be RBDS, use --rbds to force";
			} else if (rds->force_rbds && rds->ecc != 0 && !RDS_IS_RBDS(rds->ecc)) {
				/* RBDS forced but ECC says otherwise */
				mode_hint = " -- RBDS forced but ECC suggests RDS";
			}
			LOGP(DRADIO, LOGL_NOTICE, "  CC=%X (%s%s)  Coverage=%s  Ref=%d%s  Mode=%s%s\n",
			     pi_info->cc, pi_info->cc_name, ecc_note,
			     pi_info->coverage_name,
			     pi_info->ref,
			     pi_info->ref_valid ? "" : " (not assigned)",
			     pi_info->is_rbds ? "RBDS" : "RDS",
			     mode_hint);
		}
		LOGP(DRADIO, LOGL_NOTICE, "               %s\n", ps_status_str);
	}
	
	/* Flags with status */
	{
		char pty_name_buf[32];
		snprintf(pty_name_buf, sizeof(pty_name_buf), "%s", rds_get_pty_name(rds->pty, pi_info->is_rbds));
		LOGP(DRADIO, LOGL_NOTICE, "PTY=%d %c (%s)  TP=%s %c  TA=%s %c\n",
		     rds->pty, STATUS_CHAR(rds->pty_status), pty_name_buf,
		     rds->tp ? "Y" : "N", STATUS_CHAR(rds->tp_status),
		     rds->ta ? "Y" : "N", STATUS_CHAR(rds->ta_status));
	}
	
	/* Music/Speech and Decoder Identification flags */
	{
		LOGP(DRADIO, LOGL_NOTICE,
		     "M/S: %s %c  "
		     "DI: Has stereo=%s  Artificial head=%s  Compressed=%s  Dynamic PTY=%s %c\n",
		     rds->ms ? "Music" : "Speech", STATUS_CHAR(rds->ms_status),
		     rds->di_stereo         ? "Y" : "N",
		     rds->di_artificial_head ? "Y" : "N",
		     rds->di_compressed     ? "Y" : "N",
		     rds->di_dynamic_pty    ? "Y" : "N",
		     STATUS_CHAR(rds->di_status));
	}
}

/* Status dump: the lists of alternative frequencies */
static void rds_status_af(const rds_decoder_t *rds)
{
	/* Alternative Frequencies (Method A) */
	if (rds->af_method_a_dec.received_count > 0) {
		const rds_af_method_a_dec_t *afd = &rds->af_method_a_dec;
		char af_buf[256] = "";
		int pos = 0;
		
		for (int j = 0; j < afd->received_count && pos < 240; j++) {
			if (afd->type[j] == RDS_AF_FREQ_VHF) {
				pos += snprintf(af_buf + pos, sizeof(af_buf) - pos, "%.1f ",
				                afd->freq[j] / 10.0);
			} else {
				pos += snprintf(af_buf + pos, sizeof(af_buf) - pos, "%d(%s) ",
				                afd->freq[j],
				                afd->type[j] == RDS_AF_FREQ_LF ? "LF" : "MF");
			}
		}
		LOGP(DRADIO, LOGL_NOTICE, "Alt. Frequencies    : %s%s\n", af_buf,
		     afd->complete ? "[complete]" : "[partial]");
	}
	
	/* AF Method A Last Good (if different from current or current has errors) */
	if (rds->af_method_a_dec.last_good_count > 0) {
		const rds_af_method_a_dec_t *afd = &rds->af_method_a_dec;
		char buf[256] = "";
		int pos = 0;
		
		pos += snprintf(buf + pos, sizeof(buf) - pos, "  [1] PI=%04X: ",
		                afd->last_good_pi);
		
		for (int j = 0; j < afd->last_good_count && pos < 240; j++) {
			if (afd->last_good_type[j] == RDS_AF_FREQ_VHF) {
				pos += snprintf(buf + pos, sizeof(buf) - pos, "%.1f ",
				                afd->last_good_freq[j] / 10.0);
			} else {
				pos += snprintf(buf + pos, sizeof(buf) - pos, "%d(%s) ",
				                afd->last_good_freq[j],
				                afd->last_good_type[j] == RDS_AF_FREQ_LF ? "LF" : "MF");
			}
		}
		LOGP(DRADIO, LOGL_NOTICE, "AF Method A Last OK :\n");
		LOGP(DRADIO, LOGL_NOTICE, "%s\n", buf);
	}

	/* Alternative Frequencies (Method B History) */
	if (rds_dec_get_af_b_list_count(rds) > 0) {
		LOGP(DRADIO, LOGL_NOTICE, "AF Method B History :\n");
		for (int i = 0; i < rds_dec_get_af_b_list_count(rds); i++) {
			uint16_t pi, tuning_freq;
			int af_count, complete;
			rds_dec_get_af_b_list(rds, i, &pi, &tuning_freq, &af_count, &complete);
			char buf[256] = "";
			int pos = 0;
			
			pos += snprintf(buf + pos, sizeof(buf) - pos, "  [%d] PI=%04X Tune=%.1f: ",
			                i + 1, pi, tuning_freq / 10.0);
			
			for (int j = 0; j < af_count && pos < 240; j++) {
				uint16_t freq = 0;
				uint8_t is_regional = 0;
				rds_dec_get_af_b_freq(rds, i, j, &freq, &is_regional);
				pos += snprintf(buf + pos, sizeof(buf) - pos, "%s%.1f ",
				                is_regional ? "R" : "",
				                freq / 10.0);
			}
			LOGP(DRADIO, LOGL_NOTICE, "%s\n", buf);
		}
	}
}

/* Status dump: counts of blocks and of groups per type */
static void rds_status_counts(const rds_decoder_t *rds)
{
	/* Block statistics */
	LOGP(DRADIO, LOGL_NOTICE, "Groups=%d  Blocks: OK=%ld  Bad=%ld  Total=%ld\n",
	     rds->groups_received, rds->blocks_ok, rds->blocks_bad, rds->blocks_received);
	if (rds->blocks_bad > 0)
		LOGP(DRADIO, LOGL_NOTICE, "  Bad/missing per block: A=%d  B=%d  C=%d  D=%d\n",
		     rds->blocks_missing[0], rds->blocks_missing[1],
		     rds->blocks_missing[2], rds->blocks_missing[3]);
	if (rds->groups_skipped_no_block_b > 0)
		LOGP(DRADIO, LOGL_NOTICE, "  Skipped: %d group(s) with missing Block B (cannot determine group type)\n",
		     rds->groups_skipped_no_block_b);

	/* Group type distribution */
	{
		char dist_buf[512];
		int pos = 0;
		int any = 0;
		for (int g = 0; g < 32; g++) {
			if (rds->group_type_counts[g] > 0) {
				pos += snprintf(dist_buf + pos, sizeof(dist_buf) - pos,
				                "%s%d%c=%d",
				                any ? " " : "",
				                g >> 1, (g & 1) ? 'B' : 'A',
				                rds->group_type_counts[g]);
				any = 1;
			}
		}
		if (any)
			LOGP(DRADIO, LOGL_NOTICE, "Group Distribution: %s\n", dist_buf);
	}
}

/* Status dump: programme type name, radio text, country and language, clock time, programme item number */
static void rds_status_details(const rds_decoder_t *rds)
{
	char rt_display[512];
	int i;

	/* radio text as UTF-8, control characters as <XX> */
	rds_text_to_display((uint8_t *)rds->rt, 64, rt_display, sizeof(rt_display));

	/* PTYN (if any bits received) */
	if (rds->ptyn_segments) {
		char ptyn_display[64];
		char ptyn_status_str[9];
		
		rds_text_to_display((uint8_t *)rds->ptyn, 8, ptyn_display, sizeof(ptyn_display));
		for (i=0; i<8; i++) {
			ptyn_status_str[i] = STATUS_CHAR(rds->ptyn_status[i]);
		}
		ptyn_status_str[8] = '\0';
		
		LOGP(DRADIO, LOGL_NOTICE, "PTYN=\"%s\"\n", ptyn_display);
		/* Note: Status shows per-byte quality, may not align if control chars expanded */
		LOGP(DRADIO, LOGL_NOTICE, "      %s\n", ptyn_status_str);
	}
	
	/* RadioText (if any) with group version and A/B flag.
	 * Suppress display when no 2A/2B groups were ever received
	 * (rt_display_version == 0xFF means RT buffer is uninitialized NULs). */
	if (rds->rt_display_version != 0xFF && rt_display[0] != '\0') {
		/* Note: rt_display contains UTF-8 with <XX> for control chars.
		 * Status string is per source byte, not per display character.
		 * For terminals, this won't align perfectly if control chars present. */
		LOGP(DRADIO, LOGL_NOTICE, "RT[%s AB=%c]=\"%s\"\n",
		     rds->rt_display_version == 0 ? "2A" : "2B",
		     rds->rt_ab ? 'B' : 'A',
		     rt_display);
	}
	
	/* Extended info (if available) with status */
	if (rds->ecc_status != RDS_STATUS_NONE || rds->language_code != 0) {
		uint8_t cc = (rds->pi >> 12) & 0x0F;
		const char *ecc_note = "";
		if (rds->ecc_status != RDS_STATUS_NONE && !rds_is_valid_ecc(rds->ecc))
			ecc_note = " (not defined in EN 50067)";
		LOGP(DRADIO, LOGL_NOTICE, "Country=%s %c (ECC=0x%02X%s CC=%d)  Language=%s %c (%d)\n",
		     rds_get_country_code(cc, rds->ecc), STATUS_CHAR(rds->ecc_status),
		     rds->ecc, ecc_note, cc,
		     rds_get_language_name(rds->language_code), STATUS_CHAR(rds->language_status),
		     rds->language_code);
	}
	
	/* SLC variant fields (if any received) */
	if (rds->tmc_id_status != RDS_STATUS_NONE ||
	    rds->paging_id_status != RDS_STATUS_NONE ||
	    rds->ews_channel_status != RDS_STATUS_NONE ||
	    rds->slc_broadcaster_status != RDS_STATUS_NONE) {
		LOGP(DRADIO, LOGL_NOTICE, "LA=%d  TMC=0x%03X %c  Paging=0x%03X %c  Bcast=0x%03X %c  EWS=%d %c\n",
		     rds->linkage_actuator,
		     rds->tmc_id, STATUS_CHAR(rds->tmc_id_status),
		     rds->paging_id, STATUS_CHAR(rds->paging_id_status),
		     rds->slc_broadcaster, STATUS_CHAR(rds->slc_broadcaster_status),
		     rds->ews_channel, STATUS_CHAR(rds->ews_channel_status));
	}
	
	/* Clock-Time (if received) with status */
	if (rds->ct_valid) {
		int yp = (int)((rds->ct_mjd - 15078.2) / 365.25);
		int mp = (int)((rds->ct_mjd - 14956.1 - (int)(yp * 365.25)) / 30.6001);
		int day = rds->ct_mjd - 14956 - (int)(yp * 365.25) - (int)(mp * 30.6001);
		int k = (mp == 14 || mp == 15) ? 1 : 0;
		int year = 1900 + yp + k;
		int month = mp - 1 - k * 12;
		
		LOGP(DRADIO, LOGL_NOTICE, "CT=%04d-%02d-%02d %02d:%02d UTC %c (offset=%+.1fh)\n",
		     year, month, day, rds->ct_hour, rds->ct_minute, 
		     STATUS_CHAR(rds->ct_status), rds->ct_offset / 2.0);
	}
	
	/* PIN (if set) with status */
	if (rds->pin_day > 0) {
		LOGP(DRADIO, LOGL_NOTICE, "PIN: Scheduled Day %d, %02d:%02d %c\n",
		     rds->pin_day, rds->pin_hour, rds->pin_minute, STATUS_CHAR(rds->pin_status));
	}
}

/* Status dump: open data applications, their texts and tags, other networks */
static void rds_status_open_data(const rds_decoder_t *rds)
{
	/* ODA Application Registry */
	if (rds->oda_app_count > 0) {
		LOGP(DRADIO, LOGL_NOTICE, "ODA Applications (%d registered):\n", rds->oda_app_count);
		for (int g = 0; g < 32; g++) {
			if (rds->oda_apps[g].registered) {
				LOGP(DRADIO, LOGL_NOTICE, "  Group %d%c -> AID=0x%04X msg=0x%04X\n",
				     g >> 1, (g & 1) ? 'B' : 'A',
				     rds->oda_apps[g].aid, rds->oda_apps[g].message);
			}
		}
	}
	
	/* RT+ tags (if received) */
	if (rds->rtplus.tag_count > 0) {
		LOGP(DRADIO, LOGL_NOTICE, "RT+: toggle=%d running=%d tags=%d\n",
		     rds->rtplus.toggle, rds->rtplus.item_running, rds->rtplus.tag_count);
		for (int t = 0; t < rds->rtplus.tag_count; t++) {
			const char *ct_name = rds_get_rtplus_content_type(rds->rtplus.tags[t].content_type);
			LOGP(DRADIO, LOGL_NOTICE, "  Tag%d: type=%d (%s) start=%d len=%d\n",
			     t + 1, rds->rtplus.tags[t].content_type,
			     ct_name ? ct_name : "Unknown",
			     rds->rtplus.tags[t].start, rds->rtplus.tags[t].length);
		}
	}
	
	/* eRT (if received) */
	if (rds->ert_has_complete) {
		const rds_ert_decoder_t *ert = &rds->ert_dec_complete;
		char ert_display[513];
		size_t display_len;
		
		/* Find text length (up to CR or full 128) */
		size_t text_len = RDS_ERT_LENGTH;
		for (size_t j = 0; j < RDS_ERT_LENGTH; j++) {
			if (ert->ert[j] == 0x0D) { text_len = j; break; }
		}
		
		if (ert->encoding == RDS_ERT_ENCODING_UTF8)
			display_len = rds_sanitize_utf8((const char *)ert->ert, text_len,
			                                 ert_display, sizeof(ert_display));
		else
			display_len = rds_ucs2_to_utf8(ert->ert, text_len,
			                                ert_display, sizeof(ert_display));
		
		LOGP(DRADIO, LOGL_NOTICE, "eRT[%s]=\"%.*s\"\n",
		     ert->encoding == RDS_ERT_ENCODING_UTF8 ? "UTF-8" : "UCS-2",
		     (int)display_len, ert_display);
	}
	
	/* EON entries (if any) */
	if (rds->eon_count > 0) {
		LOGP(DRADIO, LOGL_NOTICE, "EON: %d other network(s)\n", rds->eon_count);
		for (int e = 0; e < rds->eon_count; e++) {
			const rds_eon_entry_t *eon = &rds->eon[e];
			char on_ps_disp[9];
			memcpy(on_ps_disp, eon->ps, 8);
			for (int j = 0; j < 8; j++)
				if (on_ps_disp[j] < 0x20 || on_ps_disp[j] > 0x7E)
					on_ps_disp[j] = ' ';
			on_ps_disp[8] = '\0';
			LOGP(DRADIO, LOGL_NOTICE, "  ON PI=%04X PS=\"%s\" TP=%d TA=%d PTY=%d AFs=%d\n",
			     eon->pi, on_ps_disp, eon->tp, eon->ta, eon->pty, eon->af_count);
		}
	}
}

/* Status dump: radio paging */
static void rds_status_paging(const rds_decoder_t *rds)
{
	/* Radio Paging (Group 7A / 1A RPC / 13A Enhanced) */
	{
		const rds_paging_dec_t *pd = &rds->paging_dec;
		int has_paging = (rds->group_type_counts[7 * 2] > 0) ||
				 pd->rpc_valid || pd->enhanced_valid;
		if (has_paging) {
			LOGP(DRADIO, LOGL_NOTICE, "Paging:\n");
			if (pd->rpc_valid)
				LOGP(DRADIO, LOGL_NOTICE, "  RPC=%d (1A: group_desig=%d batt_sync=%d)\n",
				     pd->rpc, pd->rpc_group_desig, pd->rpc_batt_sync);
			if (pd->msg_valid) {
				const char *type_str = "?";
				switch (pd->last_type) {
				case RDS_PAGING_TONE:  type_str = "TONE";  break;
				case RDS_PAGING_NUM10: type_str = "NUM10"; break;
				case RDS_PAGING_NUM18: type_str = "NUM18"; break;
				case RDS_PAGING_ALPHA: type_str = "ALPHA"; break;
				case RDS_PAGING_VNUM:  type_str = "VNUM";  break;
				case RDS_PAGING_FUNCTIONS: type_str = "FUNC"; break;
				case RDS_PAGING_INTL15: type_str = "INTL15"; break;
				case RDS_PAGING_INTLFUNC: type_str = "INTLFUNC"; break;
				}
				if (pd->last_msg_len > 0) {
					char paging_disp[RDS_PAGING_DISP_SIZE];
					if (pd->last_type == RDS_PAGING_ALPHA)
						rds_text_to_display((uint8_t *)pd->last_msg, pd->last_msg_len, paging_disp, sizeof(paging_disp));
					else
						snprintf(paging_disp, sizeof(paging_disp), "%s", pd->last_msg);
					LOGP(DRADIO, LOGL_NOTICE, "  Last msg: type=%s addr=%02u-%04u data=\"%s\"\n",
					     type_str, pd->last_address / 10000,
					     pd->last_address % 10000, paging_disp);
				}
				else
					LOGP(DRADIO, LOGL_NOTICE, "  Last msg: type=%s addr=%02u-%04u\n",
					     type_str, pd->last_address / 10000,
					     pd->last_address % 10000);
			}
			if (pd->enhanced_valid)
				LOGP(DRADIO, LOGL_NOTICE, "  13A Enhanced: CS=%d IT=%d notify=0x%013llX\n",
				     pd->cycle_selection, pd->interval_num, (unsigned long long)pd->notify_bits);
		}
	}
}

void rds_decoder_status(const rds_decoder_t *rds)
{
	rds_pi_info_t pi_info;
	
	if (rds->blocks_received < 10) return;
	
	/* Decode PI once for use throughout status dump */
	rds_decode_pi(rds->pi, rds->ecc, rds->force_rbds, &pi_info);
	
	/* Header */
	LOGP(DRADIO, LOGL_NOTICE, "=== RDS Status Dump ===\n");
	
	rds_status_identity(rds, &pi_info);
	rds_status_af(rds);
	rds_status_counts(rds);
	rds_status_details(rds);

	LOGP(DRADIO, LOGL_NOTICE, "=======================\n");

	rds_status_open_data(rds);
	rds_status_paging(rds);

	/* Long PS (RBDS Group 15A) */
	if (rds->long_ps_segments) {
		char long_ps_disp[RDS_LONG_PS_LEN + 1];
		memcpy(long_ps_disp, rds->long_ps, RDS_LONG_PS_LEN);
		long_ps_disp[RDS_LONG_PS_LEN] = '\0';
		LOGP(DRADIO, LOGL_NOTICE, "Long PS (15A)%s: \"%s\"\n",
		     rds->long_ps_segments == 0xFF ? " [complete]" : " [partial]",
		     long_ps_disp);
	}

	/* TMC service info (if announced via 3A system-info) */
	if (rds->tmc_system[0].known || rds->group_type_counts[8 * 2] > 0) {
		if (rds_tmc_encrypted(rds) == 0)
			LOGP(DRADIO, LOGL_NOTICE, "TMC: LTN=%u (location table)  groups received=%d\n",
			     rds_tmc_table(rds), rds->group_type_counts[8 * 2]);
		else if (rds_tmc_encrypted(rds) == 1)
			LOGP(DRADIO, LOGL_NOTICE, "TMC: LTN=0 (encrypted, table before encryption: %d)  groups received=%d\n",
			     rds_tmc_table(rds), rds->group_type_counts[8 * 2]);
		else
			LOGP(DRADIO, LOGL_NOTICE, "TMC: groups received=%d (LTN not yet announced via 3A)\n",
			     rds->group_type_counts[8 * 2]);
	}
}

/* Feed a pre-decoded group (4 x 16-bit blocks) directly into the decoder.
 * This bypasses the baseband DSP/PLL/sync pipeline and goes straight to
 * rds_decode_group(). Useful for validating the decoder against captured
 * hex/binary RDS data (e.g. .hexrds or .rds files).
 *
 * blocks[4]:  The 4 data words (without checkwords)
 * status[4]:  Decode status per block (RDS_STATUS_VALID, RDS_STATUS_NONE for missing)
 */
void rds_decoder_feed_group(rds_decoder_t *rds, const uint16_t blocks[4], const uint8_t status[4])
{
	memcpy(rds->blocks, blocks, 4 * sizeof(uint16_t));
	memcpy(rds->block_status, status, 4 * sizeof(uint8_t));

	/* Build group_mask from status: bit set = block present */
	rds->group_mask = 0;
	for (int i = 0; i < 4; i++) {
		if (status[i] != RDS_STATUS_NONE)
			rds->group_mask |= (1 << i);
	}

	/* Note: groups_received is incremented inside rds_group_received() */
	rds->blocks_received += 4;
	for (int i = 0; i < 4; i++) {
		if (status[i] != RDS_STATUS_NONE)
			rds->blocks_ok++;
		else {
			rds->blocks_bad++;
			rds->blocks_missing[i]++;
		}
	}

	/* the clock of the received signal goes on by one group */
	rds->bit_time += RDS_GROUP_BITS;
	rds_group_received(rds);
}

void rds_decoder_exit(rds_decoder_t *rds)
{
	/* nothing of its own to close: the files are the application side's
	 * (rds_rx_app_exit) */
	(void)rds;
}

/*
 * The station's application side of a decoder (rds_rx_app_t), its sink:
 * the hexrds / bitstream files, the display (log lines of received fields
 * and paging messages) and the servers' / consumers' callbacks.
 */

/* a received bit: to the bitstream file (MSB first) */
static void rds_rx_app_bit(void *arg, int bit)
{
	rds_rx_app_t *app = arg;

	if (!app->bitstream_file)
		return;
	app->bitstream_byte = (app->bitstream_byte << 1) | (bit & 1);
	app->bitstream_bit_count++;
	if (app->bitstream_bit_count >= 8) {
		fputc(app->bitstream_byte, app->bitstream_file);
		app->bitstream_byte = 0;
		app->bitstream_bit_count = 0;
	}
}

/* a received group: to the hexrds file as received, then to the servers */
static void rds_rx_app_group(void *arg, const uint16_t blocks[4], const uint8_t status[4], uint8_t present)
{
	rds_rx_app_t *app = arg;

	/* Write to hexrds output file if enabled.
	 * Format: "XXXX XXXX XXXX XXXX @YYYY/MM/DD HH:MM:SS.mmm" (RDS Spy format)
	 * Uses ---- for missing blocks */
	if (app->hexrds_file) {
		struct timeval tv;
		struct tm *tm;
		int i;

		get_timeval(&tv);
		tm = localtime(&tv.tv_sec);

		for (i = 0; i < 4; i++) {
			if (i)
				fputc(' ', app->hexrds_file);
			if (present & (1 << i))
				write_hex16(app->hexrds_file, blocks[i]);
			else
				fprintf(app->hexrds_file, "----");
		}
		fprintf(app->hexrds_file, " @%04d/%02d/%02d %02d:%02d:%02d.%03d\n",
			tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday,
			tm->tm_hour, tm->tm_min, tm->tm_sec,
			(int)(tv.tv_usec / 1000));
		fflush(app->hexrds_file);
	}

	/* Invoke protocol server callback if registered */
	if (app->group_callback)
		app->group_callback(blocks, status, app->group_callback_arg);
}

/* a received field: to the display, then to the consumer */
static void rds_rx_app_changed(void *arg, const rds_decoder_t *rds, enum rds_change what)
{
	rds_rx_app_t *app = arg;

	rds_display_changed(rds, &app->shown, what);
	if (app->change_callback)
		app->change_callback(rds, what, app->change_callback_arg);
}

/* a received paging message: to the display, then to the consumer */
static void rds_rx_app_paging(void *arg, const rds_paging_rx_msg_t *msg)
{
	rds_rx_app_t *app = arg;

	rds_paging_rx_log(msg);
	if (app->paging_callback)
		app->paging_callback(msg, app->paging_callback_arg);
}

static void rds_rx_app_tdc(void *arg, uint8_t channel, const uint8_t *data, int len)
{
	rds_rx_app_t *app = arg;

	if (app->tdc_callback)
		app->tdc_callback(channel, data, len, app->tdc_callback_arg);
}

static void rds_rx_app_ih(void *arg, uint8_t b_payload, int is_6b, uint16_t c_data, uint16_t d_data)
{
	rds_rx_app_t *app = arg;

	if (app->ih_callback)
		app->ih_callback(b_payload, is_6b, c_data, d_data, app->ih_callback_arg);
}

static void rds_rx_app_tmc(void *arg, const rds_tmc_msg_t *msg)
{
	rds_rx_app_t *app = arg;

	if (app->tmc_callback)
		app->tmc_callback(msg, app->tmc_callback_arg);
}

/* a new station (retune): the display shows it from the start */
static void rds_rx_app_new_station(void *arg, const rds_decoder_t *rds)
{
	rds_rx_app_t *app = arg;

	(void)rds;
	rds_display_new_station(&app->shown);
}

/* the periodic status report: the status dump */
static void rds_rx_app_report(void *arg, const rds_decoder_t *rds)
{
	(void)arg;
	rds_decoder_status(rds);
}

void rds_rx_app_init(rds_rx_app_t *app)
{
	memset(app, 0, sizeof(*app));
	rds_display_new_station(&app->shown);
}

/* the application side as the decoder's sink */
void rds_rx_app_attach(rds_rx_app_t *app, rds_decoder_t *rds)
{
	rds_decoder_sink_t sink = {
		.bit = rds_rx_app_bit,
		.group = rds_rx_app_group,
		.changed = rds_rx_app_changed,
		.paging = rds_rx_app_paging,
		.tdc = rds_rx_app_tdc,
		.ih = rds_rx_app_ih,
		.tmc = rds_rx_app_tmc,
		.new_station = rds_rx_app_new_station,
		.report = rds_rx_app_report,
		.arg = app,
	};

	rds_decoder_set_sink(rds, &sink);
}

void rds_rx_app_exit(rds_rx_app_t *app)
{
	/* Close output files if open */
	if (app->hexrds_file) {
		fclose(app->hexrds_file);
		app->hexrds_file = NULL;
	}
	if (app->bitstream_file) {
		/* Flush any remaining bits (pad with zeros) */
		if (app->bitstream_bit_count > 0) {
			app->bitstream_byte <<= (8 - app->bitstream_bit_count);
			fputc(app->bitstream_byte, app->bitstream_file);
		}
		fclose(app->bitstream_file);
		app->bitstream_file = NULL;
	}
}

/* Set output file for .hexrds format (text hex groups) */
int rds_rx_app_set_hexrds_file(rds_rx_app_t *app, const char *filename)
{
	if (app->hexrds_file) {
		fclose(app->hexrds_file);
		app->hexrds_file = NULL;
	}
	if (!filename)
		return 0;

	app->hexrds_file = fopen(filename, "w");
	if (!app->hexrds_file) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Cannot open hexrds output file '%s': %s\n",
		     filename, strerror(errno));
		return -1;
	}
	LOGP(DRADIO, LOGL_NOTICE, "RDS: Writing hexrds output to '%s'\n", filename);
	return 0;
}

/* Set output file for .rds bitstream format (raw binary bits) */
int rds_rx_app_set_bitstream_file(rds_rx_app_t *app, const char *filename)
{
	if (app->bitstream_file) {
		fclose(app->bitstream_file);
		app->bitstream_file = NULL;
	}
	if (!filename)
		return 0;

	app->bitstream_file = fopen(filename, "wb");
	if (!app->bitstream_file) {
		LOGP(DRADIO, LOGL_ERROR, "RDS: Cannot open bitstream output file '%s': %s\n",
		     filename, strerror(errno));
		return -1;
	}
	app->bitstream_byte = 0;
	app->bitstream_bit_count = 0;
	LOGP(DRADIO, LOGL_NOTICE, "RDS: Writing bitstream output to '%s'\n", filename);
	return 0;
}

/* Set callback for decoded RDS groups (for protocol servers) */
void rds_rx_app_set_group_callback(rds_rx_app_t *app,
                                   void (*callback)(const uint16_t blocks[4], const uint8_t status[4], void *arg),
                                   void *arg)
{
	app->group_callback = callback;
	app->group_callback_arg = arg;
}

void rds_rx_app_set_tdc_callback(rds_rx_app_t *app,
				 void (*fn)(uint8_t ch, const uint8_t *data, int len, void *arg),
				 void *arg)
{
	app->tdc_callback = fn;
	app->tdc_callback_arg = arg;
}

void rds_rx_app_set_ih_callback(rds_rx_app_t *app,
				void (*fn)(uint8_t b_payload, int is_6b,
					   uint16_t c_data, uint16_t d_data, void *arg),
				void *arg)
{
	app->ih_callback = fn;
	app->ih_callback_arg = arg;
}

void rds_rx_app_set_tmc_callback(rds_rx_app_t *app,
				 void (*fn)(const rds_tmc_msg_t *msg, void *arg),
				 void *arg)
{
	app->tmc_callback = fn;
	app->tmc_callback_arg = arg;
}

void rds_rx_app_set_change_callback(rds_rx_app_t *app,
				    void (*fn)(const rds_decoder_t *rds, enum rds_change what, void *arg),
				    void *arg)
{
	app->change_callback = fn;
	app->change_callback_arg = arg;
}

void rds_rx_app_set_paging_callback(rds_rx_app_t *app,
				    void (*fn)(const rds_paging_rx_msg_t *msg, void *arg),
				    void *arg)
{
	app->paging_callback = fn;
	app->paging_callback_arg = arg;
}

/*
 * The station's TX application side (rds_tx_app_t), the encoder's sink: the
 * display of sent paging calls and their consumer, and the TX monitor.
 */

/* a group sent: to the TX monitor, if any */
static void rds_tx_app_group(void *arg, const uint16_t blocks[4])
{
	rds_tx_app_t *app = arg;
	uint8_t status[4] = {RDS_STATUS_VALID, RDS_STATUS_VALID,
	                     RDS_STATUS_VALID, RDS_STATUS_VALID};

	if (!app->monitor)
		return;
	rds_decoder_feed_group(app->monitor, blocks, status);

	/* Log in RDS Spy format */
	if (app->monitor_debug || app->monitor_verbose) {
		int group_type = (blocks[1] >> 11) & 0x1F;
		int type = group_type >> 1;
		int version = group_type & 1;
		LOGP(DRADIO, LOGL_INFO, "RDS TX FILE %d%c: %04X %04X %04X %04X\n",
		     type, version ? 'B' : 'A',
		     blocks[0], blocks[1], blocks[2], blocks[3]);
	}
}

/* a sent paging call: to the display, then to the consumer */
static void rds_tx_app_paging(void *arg, const rds_paging_tx_call_t *call)
{
	rds_tx_app_t *app = arg;

	rds_paging_tx_log(call);
	if (app->paging_callback)
		app->paging_callback(call, app->paging_callback_arg);
}

void rds_tx_app_init(rds_tx_app_t *app)
{
	memset(app, 0, sizeof(*app));
}

void rds_tx_app_attach(rds_tx_app_t *app, rds_encoder_t *enc)
{
	rds_encoder_sink_t sink = {
		.group = rds_tx_app_group,
		.paging = rds_tx_app_paging,
		.arg = app,
	};

	rds_encoder_set_sink(enc, &sink);
	/* the encoder's paging takes its calls from this application's queue */
	app->enc = enc;
	rds_paging_attach_queue(&enc->paging, &app->paging_queue);
}

int rds_tx_app_monitor(rds_tx_app_t *app, int debug, int verbose)
{
	if (app->monitor)
		return 0;
	app->monitor = calloc(1, sizeof(rds_decoder_t));
	app->monitor_app = calloc(1, sizeof(rds_rx_app_t));
	if (!app->monitor || !app->monitor_app) {
		free(app->monitor);
		free(app->monitor_app);
		app->monitor = NULL;
		app->monitor_app = NULL;
		return -1;
	}
	rds_decoder_init_groups(app->monitor, debug, verbose, 0);
	rds_rx_app_init(app->monitor_app);
	rds_rx_app_attach(app->monitor_app, app->monitor);
	app->monitor_debug = debug;
	app->monitor_verbose = verbose;
	return 0;
}

void rds_tx_app_set_paging_callback(rds_tx_app_t *app,
				    void (*fn)(const rds_paging_tx_call_t *call, void *arg),
				    void *arg)
{
	app->paging_callback = fn;
	app->paging_callback_arg = arg;
}

void rds_tx_app_exit(rds_tx_app_t *app)
{
	/* the paging queue: its calls freed, the encoder no longer takes from it */
	rds_paging_queue_clear(&app->paging_queue);
	pages_queue_close(&app->pages);
	if (app->enc && app->enc->paging.q == &app->paging_queue)
		app->enc->paging.q = NULL;
	app->enc = NULL;
	if (app->monitor) {
		rds_decoder_exit(app->monitor);
		free(app->monitor);
		app->monitor = NULL;
	}
	if (app->monitor_app) {
		rds_rx_app_exit(app->monitor_app);
		free(app->monitor_app);
		app->monitor_app = NULL;
	}
}
