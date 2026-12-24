/* Golay/GSC transcoding (encoding only - maybe)
 *
 * (C) 2022 by Andreas Eversberg <jolly@eversberg.eu>
 * All Rights Reserved
 *
 * Inspired by GSC code written by Brandon Creighton <cstone@pobox.com>.
 *
 * Inspired by GOLAY code written by Robert Morelos-Zaragoza
 * <robert@spectra.eng.hawaii.edu>.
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

/* Golay code was is use since 1973, the GSC extension was used after 1982.
 */

#include <stdio.h>
#include <stdarg.h>
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>
#include <ctype.h>
#include <sys/types.h>
#include <sys/param.h>
#include <osmocom/core/timer.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/main_mobile.h"
#include "../libmobile/cause.h"
#include "golay.h"
#include "dsp.h"

const struct pager_charset *golay_charset = &pager_charset_golay_generic_generic_ascii;

/* Terminal Input Flow (Appendix IV)
 *
 * Selector-level systems:
 *   Input format: NNX-PPPP
 *     NNX  = telephone exchange code
 *     PPPP = pager user code (assigned by operator)
 *   Terminal maps NNX-PPPP to internal GSC code (I G1 G0 A2 A1 A0).
 *
 * DTMF (touch code) systems:
 *   Input format: NNX-XXXX-PPPP-f-DDDD
 *     NNX  = telephone exchange code
 *     XXXX = system access code
 *     PPPP = pager user code
 *     f    = Function Plan "A" post-entry digit:
 *              1-4 = voice, 5-8 = alphanumeric, 9/0 = tone-only
 *     DDDD = optional numeric data digits
 *   Terminal cross-references pager user code to internal GSC code.
 *
 * The internal GSC code (I G1 G0 A2 A1 A0) maps to the over-air
 * encoding via encode_address(): I selects preamble, G1G0 selects
 * Word 1, and A2A1A0 are encoded into Word 2.
 */

/* Create transceiver instance and link to a list. */
int golay_create(const char *kanal, double frequency, const char *device, int use_sdr, int samplerate, double rx_gain, double tx_gain, double deviation, double polarity, int tx, int rx, int auto_polarity, const char *message, const char *write_rx_wave, const char *write_tx_wave, const char *read_rx_wave, const char *read_tx_wave, int loopback, const char *voice_dir, int voice_monitor)
{
	gsc_t *gsc;
	int rc;

	gsc = calloc(1, sizeof(*gsc));
	if (!gsc) {
		LOGP(DGOLAY, LOGL_ERROR, "No memory!\n");
		return -ENOMEM;
	}

	LOGP(DGOLAY, LOGL_DEBUG, "Creating 'GOLAY' instance for frequency = %s (sample rate %d).\n", kanal, samplerate);

	/* init general part of transceiver */
	rc = sender_create(&gsc->sender, kanal, frequency, frequency, device, use_sdr, samplerate, rx_gain, tx_gain, 0, 0, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback, PAGING_SIGNAL_NONE);
	if (rc < 0) {
		LOGP(DGOLAY, LOGL_ERROR, "Failed to init transceiver process!\n");
		goto error;
	}

	/* init audio processing */
	rc = dsp_init_sender(gsc, samplerate, deviation, polarity);
	if (rc < 0) {
		LOGP(DGOLAY, LOGL_ERROR, "Failed to init audio processing!\n");
		goto error;
	}

	gsc->tx = tx;
	gsc->rx = rx;
	gsc->default_message = message;

	/* Initialize RX decoder state */
	if (rx) {
		gsc->rx_bit_num = 0;
		gsc->rx_bit_index = 0;
		gsc->rx_state = RX_IDLE;
		gsc->rx_preamble_index = 0;
		gsc->rx_confirm_index = -1;
		gsc->rx_confirm_count = 0;
		gsc->rx_confirm_bit_count = 0;
		gsc->rx_auto_polarity = auto_polarity;
		gsc->rx_polarity_inverted = 0;
		if (auto_polarity)
			LOGP(DGOLAY, LOGL_INFO, "RX polarity: auto-detect.\n");
		else
			LOGP(DGOLAY, LOGL_INFO, "RX polarity: locked to %s.\n", (polarity < 0) ? "inverted" : "normal");
		LOGP(DGOLAY, LOGL_INFO, "Receive mode enabled.\n");
	}

	/* Voice recording options */
	gsc->voice_dir = voice_dir;
	gsc->voice_monitor = voice_monitor;
	gsc->voice_recording = 0;
	if (voice_dir && rx)
		LOGP(DGOLAY, LOGL_INFO, "Voice recording enabled, output dir: %s\n", voice_dir);
	if (voice_monitor && rx)
		LOGP(DGOLAY, LOGL_INFO, "Voice monitor mode enabled.\n");

	/* Initialize scheduler state */
	gsc->priority_list = NULL;
	gsc->priority_count = 0;
	gsc->normal_count = 0;
	gsc->sched_current_group = 0;
	gsc->tx_msg_count = 0;
	gsc->tx_preamble_index = 0;
	gsc->batching_mode = BATCHING_OFF;
	gsc->holdoff_ms = 100;
	gsc->holdoff_active = 0;
	memset(&gsc->holdoff_start, 0, sizeof(gsc->holdoff_start));
	gsc->expiry_seconds = 300;
	gsc->interleave_after = 5.0;
	gsc->rx_batch_candidate = 0;
	gsc->rx_batch_mode = 0;

	LOGP(DGOLAY, LOGL_NOTICE, "Created %s%s%s for frequency %s\n",
		tx ? "transmitter" : "",
		(tx && rx) ? " and " : "",
		rx ? "receiver" : "",
		kanal);

	return 0;

error:
	golay_destroy(&gsc->sender);

	return rc;
}

static void golay_msg_destroy(gsc_t *gsc, gsc_msg_t *msg);

/* Destroy transceiver instance and unlink from list. */
void golay_destroy(sender_t *sender)
{
	gsc_t *gsc = (gsc_t *) sender;

	LOGP(DGOLAY, LOGL_DEBUG, "Destroying 'GOLAY' instance for frequency = %s.\n", sender->kanal);

	/* Stop any in-progress voice recording */
	if (gsc->voice_recording) {
		wave_destroy_record(&gsc->voice_rec);
		gsc->voice_recording = 0;
	}

	while (gsc->msg_list)
		golay_msg_destroy(gsc, gsc->msg_list);
	dsp_cleanup_sender(gsc);
	sender_destroy(&gsc->sender);
	free(gsc);
}

/* Normalize an input message: copy src -> dst, converting each "<0xNN>" escape
 * (two lowercase or uppercase hex digits) into the single raw byte it names.
 * This is the inverse of append_decoded_char()'s rendering, so a non-printable
 * byte that was emitted as "<0xNN>" on decode can be typed back in and encoded.
 * A '<' that does not begin a well-formed "<0xNN>" token is copied verbatim.
 * dst is NUL-terminated and never written past dstsize-1 bytes of content. */
static void normalize_input_escapes(char *dst, const char *src, int dstsize)
{
	int o = 0;

	while (*src && o < dstsize - 1) {
		if (src[0] == '<' && src[1] == '0' && (src[2] == 'x' || src[2] == 'X')
		    && isxdigit((unsigned char)src[3]) && isxdigit((unsigned char)src[4])
		    && src[5] == '>') {
			char hx[3] = { src[3], src[4], 0 };
			dst[o++] = (char)(unsigned char)strtol(hx, NULL, 16);
			src += 6;
			continue;
		}
		dst[o++] = *src++;
	}
	dst[o] = '\0';
}

static int address_function(const char *address);

/* Create message, or NULL with the reason in why */
static gsc_msg_t *golay_msg_create(gsc_t *gsc, const char *address, const char *text, enum gsc_msg_type type, char *why, size_t len)
{
	gsc_msg_t *msg;

	if (address_function(address) < 0) {
		snprintf(why, len, "Address '%s' is not 6 digits, / and the address number 1-4, cannot page!", address);
		return NULL;
	}
	/* Motorola GSC guide, Appendix I: "For 'N' Codes - Non-Battery Saver
	 * Systems G1 G0 should never equal 40 or 90 regardless of value
	 * assigned to A2 A1 A0." (address: I G1 G0 A2 A1 A0) */
	if (gsc->nbs) {
		int g1g0 = (address[1] - '0') * 10 + (address[2] - '0');

		if (g1g0 == 40 || g1g0 == 90) {
			snprintf(why, len, "Address '%s': G1G0 %d is not a code of a non-battery saver (N) system, cannot page!", address, g1g0);
			return NULL;
		}
	}
	if (strlen(text) > sizeof(msg->data) - 1) {
		snprintf(why, len, "Given text is too long (at most %d characters), cannot page!", (int)sizeof(msg->data) - 1);
		return NULL;
	}

	/* The type is set by the sender. Without one: tone only without a
	 * message, alphanumeric with one */
	if (type == TYPE_AUTO)
		type = text[0] ? TYPE_ALPHA : TYPE_TONE;

	LOGP(DGOLAY, LOGL_INFO, "Creating msg instance to page address '%s'.\n", address);

	/* create */
	msg = calloc(1, sizeof(*msg));
	if (!msg) {
		LOGP(DGOLAY, LOGL_ERROR, "No mem!\n");
		abort();
	}

	/* init */
	memcpy(msg->address, address, MIN(sizeof(msg->address) - 1, strlen(address) + 1));
	msg->type = type;
	/* Convert any "<0xNN>" escapes in the input to raw bytes before storing;
	 * the escape form is longer than its byte, so this never overflows. */
	normalize_input_escapes(msg->data, text, (int)sizeof(msg->data));

	/* Alphanumeric: every character needs a code in the codepage */
	if (type == TYPE_ALPHA) {
		uint8_t codes[sizeof(msg->data)];
		const char *bad = NULL;

		if (pager_charset_encode_text(golay_charset, msg->data, (int)strlen(msg->data),
					      codes, (int)sizeof(codes), &bad) < 0) {
			snprintf(why, len, "Message refused: character at '%.8s' has no code in codepage %s-%s-%s.",
			     bad ? bad : "", golay_charset->vendor, golay_charset->model, golay_charset->charset);
			free(msg);
			return NULL;
		}
	}

	/* Message is returned without linking into any queue.
	 * The caller is responsible for calling scheduler_enqueue()
	 * after setting priority/polarity fields. */

	return msg;
}

static void free_msg(gsc_msg_t *msg)
{
	pages_remove(&msg->page);
	free(msg);
}

/* Remove and destroy msg from queue */
static void golay_msg_destroy(gsc_t *gsc, gsc_msg_t *msg)
{
	gsc_msg_t **msgp;

	/* unlink */
	msgp = &gsc->msg_list;
	while ((*msgp) != msg)
		msgp = &(*msgp)->next;
	(*msgp) = msg->next;

	/* destroy */
	free_msg(msg);
}

/* uncomment this for showing encoder tables ("<parity> <information>", LSB is the right most bit) */
//#define DEBUG_TABLE

static uint32_t golay_table[4096];

/* Golay syndrome lookup table: indexed by 11-bit syndrome (0-2047),
 * value is the 23-bit error pattern for correctable errors (weight <= 3).
 * Entries with value 0xFFFFFFFF indicate uncorrectable error patterns.
 * Built during init_golay(). */
static uint32_t golay_syndrome[2048];

#define X22	0x00400000
#define X11	0x00000800
#define MASK12	0xfffff800
#define GEN_GOL	0x00000c75

/* Compute the 11-bit syndrome of a 23-bit Golay codeword.
 * The syndrome is the remainder after dividing by the generator polynomial.
 * A syndrome of 0 means the codeword is valid (no errors). */
static uint32_t golay_syndrome_calc(uint32_t codeword)
{
	uint32_t syndrome, aux;

	syndrome = codeword;
	aux = X22;
	if (syndrome >= X11) {
		while (syndrome & MASK12) {
			while (!(aux & syndrome))
				aux = aux >> 1;
			syndrome ^= (aux / X11) * GEN_GOL;
		}
	}

	return syndrome;
}

/* generate golay encoding table. the redundancy is shifted 12 bits */
void init_golay(void)
{
	uint32_t syndrome, aux;
	int data;
	uint32_t error, s;
	int i, j, k;

	for (data = 0; data < 4096; data++) {
		syndrome = data << 11;
		/* calculate syndrome */
		aux = X22;
		if (syndrome >= X11) {
			while (syndrome & MASK12) {
				while (!(aux & syndrome))
					aux = aux >> 1;
				syndrome ^= (aux / X11) * GEN_GOL;
			}
		}
		golay_table[data] = data | (syndrome << 12);
#ifdef DEBUG_TABLE
		printf("Golay %4d: ", data);
		for (int i = 22; i >= 0; i--) {
			if (i == 11)
				printf(" ");
			printf("%d", (golay_table[data] >> i) & 1);
		}
		printf("\n");
#endif
	}

	/* Build syndrome lookup table for Golay(23,12) error correction.
	 * For each correctable error pattern (weight 1, 2, or 3 over 23 bits),
	 * compute its syndrome and store: golay_syndrome[syndrome] = error_pattern.
	 * The syndrome is 11 bits (2048 entries). */

	/* Initialize all entries as uncorrectable */
	for (i = 0; i < 2048; i++)
		golay_syndrome[i] = 0xFFFFFFFF;

	/* Syndrome 0 = no errors */
	golay_syndrome[0] = 0x00000000;

	/* Weight-1 error patterns: single bit flipped in 23-bit codeword */
	for (i = 0; i < 23; i++) {
		error = (1U << i);
		s = golay_syndrome_calc(error);
		golay_syndrome[s] = error;
	}

	/* Weight-2 error patterns: two bits flipped */
	for (i = 0; i < 23; i++) {
		for (j = i + 1; j < 23; j++) {
			error = (1U << i) | (1U << j);
			s = golay_syndrome_calc(error);
			golay_syndrome[s] = error;
		}
	}

	/* Weight-3 error patterns: three bits flipped */
	for (i = 0; i < 23; i++) {
		for (j = i + 1; j < 23; j++) {
			for (k = j + 1; k < 23; k++) {
				error = (1U << i) | (1U << j) | (1U << k);
				s = golay_syndrome_calc(error);
				golay_syndrome[s] = error;
			}
		}
	}
}

static uint16_t bch_table[128];

/* BCH syndrome lookup table: indexed by 8-bit syndrome (0-255),
 * value is the 15-bit error pattern for correctable errors (weight <= 2).
 * Entries with value 0xFFFF indicate uncorrectable error patterns.
 * Built during init_bch(). */
static uint16_t bch_syndrome[256];

#define X14	0x4000
#define X8	0x0100
#define MASK7	0xff00
#define GEN_BCH	0x00000117

/* Compute the 8-bit syndrome of a 15-bit BCH codeword.
 * The syndrome is the remainder after dividing by the generator polynomial.
 * A syndrome of 0 means the codeword is valid (no errors). */
static uint16_t bch_syndrome_calc(uint16_t codeword)
{
	uint16_t syndrome, aux;

	syndrome = codeword;
	aux = X14;
	if (syndrome >= X8) {
		while (syndrome & MASK7) {
			while (!(aux & syndrome))
				aux = aux >> 1;
			syndrome ^= (aux / X8) * GEN_BCH;
		}
	}

	return syndrome;
}

/* generate bch encoding table. the redundancy is shifted 7 bits */
void init_bch(void)
{
	uint16_t syndrome, aux;
	int data;
	uint16_t error, s;
	int i, j;

	for (data = 0; data < 128; data++) {
		syndrome = data << 8;
		/* calculate syndrome */
		aux = X14;
		if (syndrome >= X8) {
			while (syndrome & MASK7) {
				while (!(aux & syndrome))
					aux = aux >> 1;
				syndrome ^= (aux / X8) * GEN_BCH;
			}
		}
		bch_table[data] = data | (syndrome << 7);
#ifdef DEBUG_TABLE
		printf("BCH %3d: ", data);
		for (int i = 14; i >= 0; i--) {
			if (i == 6)
				printf(" ");
			printf("%d", (bch_table[data] >> i) & 1);
		}
		printf("\n");
#endif
	}

	/* Build syndrome lookup table for BCH(15,7) error correction.
	 * For each correctable error pattern (weight 1 or 2 over 15 bits),
	 * compute its syndrome and store: bch_syndrome[syndrome] = error_pattern.
	 * The syndrome is 8 bits (256 entries). */

	/* Initialize all entries as uncorrectable */
	for (i = 0; i < 256; i++)
		bch_syndrome[i] = 0xFFFF;

	/* Syndrome 0 = no errors */
	bch_syndrome[0] = 0x0000;

	/* Weight-1 error patterns: single bit flipped in 15-bit codeword */
	for (i = 0; i < 15; i++) {
		error = (1U << i);
		s = bch_syndrome_calc(error);
		bch_syndrome[s] = error;
	}

	/* Weight-2 error patterns: two bits flipped */
	for (i = 0; i < 15; i++) {
		for (j = i + 1; j < 15; j++) {
			error = (1U << i) | (1U << j);
			s = bch_syndrome_calc(error);
			bch_syndrome[s] = error;
		}
	}
}

static inline uint32_t calc_golay(uint16_t data)
{
	return golay_table[data & 0xfff];
}

/* the 23 bit Golay codeword of 12 data bits (for the receiver's AFC: the
 * symbols of a matched preamble codeword) */
uint32_t golay_encode(uint16_t data)
{
	return calc_golay(data);
}

static inline uint16_t calc_bch(uint16_t data)
{
	return bch_table[data & 0x7f];
}

/* Decode a 23-bit Golay(23,12) codeword, correcting up to 3 bit errors.
 * The codeword format is: bits 0-11 = information, bits 12-22 = parity.
 * On success, writes the decoded 12-bit value to *data and returns 0.
 * Returns -1 if the codeword has more than 3 bit errors (uncorrectable). */
int decode_golay(uint32_t codeword, uint16_t *data)
{
	uint32_t syndrome, error_pattern, corrected;

	/* Compute the 11-bit syndrome of the received codeword */
	syndrome = golay_syndrome_calc(codeword);

	/* Syndrome 0 means no errors - codeword is valid */
	if (syndrome == 0) {
		*data = codeword & 0xFFF;
		return 0;
	}

	/* Look up the error pattern for this syndrome */
	error_pattern = golay_syndrome[syndrome];
	if (error_pattern == 0xFFFFFFFF) {
		LOGP(DGOLAY, LOGL_DEBUG, "Golay decode failed: uncorrectable error (syndrome 0x%03x).\n", syndrome);
		return -1;
	}

	/* Apply correction by XORing the error pattern with the received codeword */
	corrected = codeword ^ error_pattern;

	/* Extract the 12 information bits */
	*data = corrected & 0xFFF;

	LOGP(DGOLAY, LOGL_DEBUG, "Golay decode corrected errors (syndrome 0x%03x, pattern 0x%06x).\n", syndrome, error_pattern);

	return 0;
}

/* Decode a 15-bit BCH(15,7) codeword, correcting up to 2 bit errors.
 * The codeword format is: bits 0-6 = information, bits 7-14 = parity.
 * On success, writes the decoded 7-bit value to *data and returns 0.
 * Returns -1 if the codeword has more than 2 bit errors (uncorrectable). */
int decode_bch(uint16_t codeword, uint8_t *data)
{
	uint16_t syndrome, error_pattern, corrected;

	/* Compute the 8-bit syndrome of the received codeword */
	syndrome = bch_syndrome_calc(codeword);

	/* Syndrome 0 means no errors - codeword is valid */
	if (syndrome == 0) {
		*data = codeword & 0x7F;
		return 0;
	}

	/* Look up the error pattern for this syndrome */
	error_pattern = bch_syndrome[syndrome];
	if (error_pattern == 0xFFFF) {
		LOGP(DGOLAY, LOGL_DEBUG, "BCH decode failed: uncorrectable error (syndrome 0x%02x).\n", syndrome);
		return -1;
	}

	/* Apply correction by XORing the error pattern with the received codeword */
	corrected = codeword ^ error_pattern;

	/* Extract the 7 information bits */
	*data = corrected & 0x7F;

	LOGP(DGOLAY, LOGL_DEBUG, "BCH decode corrected errors (syndrome 0x%02x, pattern 0x%04x).\n", syndrome, error_pattern);

	return 0;
}



static const uint16_t preamble_values[] = {
	2030, 1628, 3198,  647,  191, 3315, 1949, 2540, 1560, 2335,
};

static const uint32_t start_code = 713;
const uint32_t activation_code = 2563;

/* Rep. 900-2 Table VI */
static const uint16_t word1s[50] = {
	 721, 2731, 2952, 1387, 1578, 1708, 2650, 1747, 2580, 1376,
	2692,  696, 1667, 3800, 3552, 3424, 1384, 3595,  876, 3124,
	2285, 2608,  899, 3684, 3129, 2124, 1287, 2616, 1647, 3216,
	 375, 1232, 2824, 1840,  408, 3127, 3387,  882, 3468, 3267,
	1575, 3463, 3152, 2572, 1252, 2592, 1552,  835, 1440,  160,
};

/* Rep. 900-2 Table VII (alphanumeric set): the code of the next character
 * of the text in the codepage, its glyph or an alias (lower case, LF; UTF-8
 * as the spare's sign), the text advanced past it; a character without one
 * (refused by golay_msg_create) as a space */
static char encode_alpha(const char **text)
{
	const char *start = *text;
	int code = pager_charset_encode(golay_charset, text);

	if (code < 0) {
		*text = start + 1;
		return 0x00;
	}
	return (char)code;
}

/* Rep. 900-2 Table VII (right columns) */
static char encode_numeric(char c)
{
	switch (c) {
	case 'u':
	case 'U':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'U' character.\n");
		c = 0xb;
		break;
	case ' ':
		LOGP(DGOLAY, LOGL_DEBUG, " -> '%c' character.\n", c);
		c = 0xc;
		break;
	case '-':
		LOGP(DGOLAY, LOGL_DEBUG, " -> '%c' character.\n", c);
		c = 0xd;
		break;
	case '=':
	case '*':
		LOGP(DGOLAY, LOGL_DEBUG, " -> '*' character.\n");
		c = 0xe;
		break;
	case 'a':
	case 'A':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'A' character.\n");
		c = 0xf0;
		break;
	case 'b':
	case 'B':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'B' character.\n");
		c = 0xf1;
		break;
	case 'c':
	case 'C':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'C' character.\n");
		c = 0xf2;
		break;
	case 'd':
	case 'D':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'D' character.\n");
		c = 0xf3;
		break;
	case 'e':
	case 'E':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'E' character.\n");
		c = 0xf4;
		break;
	case 'f':
	case 'F':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'F' character.\n");
		c = 0xf6;
		break;
	case 'g':
	case 'G':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'G' character.\n");
		c = 0xf7;
		break;
	case 'h':
	case 'H':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'H' character.\n");
		c = 0xf8;
		break;
	case 'j':
	case 'J':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'J' character.\n");
		c = 0xf9;
		break;
	case 'l':
	case 'L':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'L' character.\n");
		c = 0xfb;
		break;
	case 'n':
	case 'N':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'N' character.\n");
		c = 0xfc;
		break;
	case 'p':
	case 'P':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'P' character.\n");
		c = 0xfd;
		break;
	case 'r':
	case 'R':
		LOGP(DGOLAY, LOGL_DEBUG, " -> 'r' character.\n");
		c = 0xfe;
		break;
	default:
		if (c >= '0' && c <= '9') {
			LOGP(DGOLAY, LOGL_DEBUG, " -> '%c' character.\n", c);
			c = c - '0';
		} else {
			LOGP(DGOLAY, LOGL_DEBUG, " -> ' ' character.\n");
			c = 0xc;
		}
	}
	return c;
}

/* Pager Code Assignment Plans (Motorola GSC Standard, Figure 7.1)
 *
 * A GSC address is 6 digits: I G1 G0 A2 A1 A0, and one of its 4 address
 * numbers 1-4 (function A-D, the inversion of words 1 and 2):
 *   I    = Index digit (0-9), selects preamble: preamble = (I + G0) % 10
 *   G1G0 = Group digits (00-99), selects Word 1 via word1s[G1G0 % 50]
 *   A2A1A0 = Address digits, encoded into Word 2
 * The address of a message is written 123456/1. The type of a message
 * (tone, voice, numeric, alphanumeric) is set by the sender: what a pager
 * does with each address number depends on the pager.
 *
 * System size depends on the Code Assignment Plan:
 *   Plan A: 50 codes    (1 preamble,  50 Word 1s, 1 address per W1)
 *   Plan B: 500 codes   (1 preamble,  50 Word 1s, 10 addresses per W1)
 *   Plan C: 5,000 codes (10 preambles, 50 Word 1s, 10 addresses per W1)
 *   Plan D: 100,000 codes (10 preambles, 50 Word 1s, 200 addresses per W1)
 *
 * Maximum group call size per plan:
 *   Plan A: 50 pagers   Plan B: 50 pagers
 *   Plan C: 500 pagers  Plan D: 500 pagers
 *
 * Invalid GSC codes (Appendix I):
 *   illegal_low[16]:  W2 values invalid when G1G0 = 00-49
 *   illegal_high[7]:  W2 values invalid when G1G0 = 50-99
 *   These arise from the address arithmetic producing values that
 *   collide with protocol-reserved codewords or cause ambiguity
 *   in the W2-to-address reverse mapping.
 */
/* Function 0-3 of an address 123456/1 (address number 1-4), -1 if it is not one */
static int address_function(const char *address)
{
	int i;

	if (!address || strlen(address) != 8 || address[6] != '/' || address[7] < '1' || address[7] > '4')
		return -1;
	for (i = 0; i < 6; i++) {
		if (address[i] < '0' || address[i] > '9')
			return -1;
	}
	return address[7] - '1';
}

/* An address as given by the sender, written 123456/1:
 *   6 digits, / and the address number 1-4: as it is
 *   7 digits: the 6 digits and a suffix digit for the address number:
 *     1-4 and 5-8 are 1-4, 9 and 0 are 1 and 2
 *   6 digits: address number 1
 *   5 digits: index digit 0 in front, address number 1
 * Returns 0, or -EINVAL if it is none of these. */
int golay_parse_address(const char *in, char *out)
{
	char digits[7];
	int number = 1, n, i;

	if (!in)
		return -EINVAL;
	n = strlen(in);
	if (n == 8 && in[6] == '/') {
		if (in[7] < '1' || in[7] > '4')
			return -EINVAL;
		number = in[7] - '0';
		n = 6;
	} else if (n == 7) {
		if (in[6] < '0' || in[6] > '9')
			return -EINVAL;
		number = (in[6] == '0') ? 2 : (in[6] == '9') ? 1 : ((in[6] - '1') % 4) + 1;
		n = 6;
	} else if (n != 5 && n != 6)
		return -EINVAL;

	for (i = 0; i < n; i++) {
		if (in[i] < '0' || in[i] > '9')
			return -EINVAL;
	}
	if (n == 5) {
		digits[0] = '0';
		memcpy(digits + 1, in, 5);
	} else
		memcpy(digits, in, 6);
	digits[6] = '\0';

	sprintf(out, "%s/%d", digits, number);
	return 0;
}

static int encode_address(const char *code, int *preamble, uint16_t *word1, uint16_t *word2)
{
	static const uint16_t illegal_low[16] = {   0,  25,  51, 103, 206, 340, 363, 412, 445, 530, 642, 726, 782, 810, 825, 877 };
	static const uint16_t illegal_high[7] = {   0, 292, 425, 584, 631, 841, 851 };
	int idx, g0, g1, a0, a1, a2, ap0, ap, ap1, ap2, ap3, b1b0, b3b2, g1g0, a2a1a0;
	int i;

	/* The 6 digits of the address, then its end or / and the address number */
	for (i = 0; i < 6; i++) {
		if (code[i] < '0' || code[i] > '9')
			break;
	}
	if (i < 6 || (code[6] && code[6] != '/')) {
		LOGP(DGOLAY, LOGL_NOTICE, "Invalid functional address character. Only 0..9 are allowed.\n");
		return -EINVAL;
	}

	idx = code[0] - '0';
	g1 = code[1] - '0';
	g0 = code[2] - '0';
	a2 = code[3] - '0';
	a1 = code[4] - '0';
	a0 = code[5] - '0';

	*preamble = (idx + g0) % 10;

	ap = a2 * 200 + a1 * 20 + a0 * 2;
	ap3 = ap / 1000;
	ap2 = (ap / 100) % 10;
	ap1 = (ap / 10) % 10;
	ap0 = ap % 10;

	b1b0 = (ap1 * 10 + ap0) / 2;
	b3b2 = (ap3 * 10 + ap2);

	g1g0 = (g1 * 10 + g0);
	if (g1g0 >= 50) {
		*word1 = word1s[g1g0 - 50];
		*word2 = b3b2 * 100 + b1b0 + 50;
	} else {
		*word1 = word1s[g1g0];
		*word2 = b3b2 * 100 + b1b0;
	}

	a2a1a0 = a2 * 100 + a1 * 10 + a0;
	if (g1g0 < 50) {
		for (i = 0; i < 16; i++) {
			if (a2a1a0 == illegal_low[i])
				break;
		}
		if (i < 16) {
			LOGP(DGOLAY, LOGL_NOTICE, "Functional address has invlid value '%03d' for last three characters.\n", a2a1a0);
			return -EINVAL;
		}
	} else {
		for (i = 0; i < 7; i++) {
			if (a2a1a0 == illegal_high[i])
				break;
		}
		if (i < 7) {
			LOGP(DGOLAY, LOGL_NOTICE, "Functional address has invlid value '%03d' for last three characters.\n", a2a1a0);
			return -EINVAL;
		}
	}

	return 0;
}

/* Reverse-map a decoded W1 value back to group digits (G1, G0).
 *
 * Searches the word1s[50] table (Rep. 900-2 Table VI) for the given W1 value.
 * The table index directly gives g1g0 in the low range (0-49). For the high
 * range (g1g0 50-99), the same table entry is used (index + 50), but the
 * caller must determine high vs low by examining the W2 value.
 *
 * Returns 0 on success (g1 and g0 written), -1 if w1 not found in table. */
int reverse_word1(uint16_t w1, int *g1, int *g0)
{
	int i;

	/* Linear search through the 50-entry word1s table */
	for (i = 0; i < 50; i++) {
		if (word1s[i] == w1) {
			*g1 = i / 10;
			*g0 = i % 10;
			LOGP(DGOLAY, LOGL_DEBUG, "Reverse W1: value %u found at index %d -> G1=%d G0=%d.\n", w1, i, *g1, *g0);
			return 0;
		}
	}

	LOGP(DGOLAY, LOGL_DEBUG, "Reverse W1: value %u not found in word1s table.\n", w1);
	return -1;
}

/* Reverse-map a decoded W2 value back to address digits (A2, A1, A0).
 *
 * This is the exact inverse of the W2 arithmetic in encode_address():
 *   ap = a2*200 + a1*20 + a0*2
 *   ap3 = ap/1000, ap2 = (ap/100)%10, ap1 = (ap/10)%10, ap0 = ap%10
 *   b1b0 = (ap1*10 + ap0) / 2
 *   b3b2 = ap3*10 + ap2
 *   w2 = b3b2*100 + b1b0 [+ 50 if g1g0 >= 50]
 *
 * The reverse steps:
 *   1. If g1g0 >= 50, subtract 50 offset from w2
 *   2. b3b2 = raw / 100, b1b0 = raw % 100
 *   3. Recover ap digits: ap3 = b3b2/10, ap2 = b3b2%10,
 *      ap1 = (b1b0*2)/10, ap0 = (b1b0*2)%10
 *   4. ap = ap3*1000 + ap2*100 + ap1*10 + ap0
 *   5. a2 = ap/200, a1 = (ap/20)%10, a0 = (ap/2)%10
 *   6. Validate a2a1a0 against illegal_low[]/illegal_high[] tables
 *
 * g1g0: the full group digit pair (0-99), used to select high/low range.
 * Returns 0 on success (a2, a1, a0 written), -1 if mapping is invalid.
 *
 * Invalid GSC codes (Appendix I):
 *   Certain A2A1A0 values are invalid for given G1G0 ranges and must
 *   be skipped when assigning codes. These arise from the W2 address
 *   arithmetic producing values that collide with protocol-reserved
 *   codewords or cause ambiguity in the W2-to-address reverse mapping.
 *
 *   G1G0 00-49: A2A1A0 must not equal
 *     000, 025, 051, 103, 206, 340, 363, 412,
 *     445, 530, 642, 726, 782, 810, 825, 877
 *
 *   G1G0 50-99: A2A1A0 must not equal
 *     000, 292, 425, 584, 631, 841, 851
 *
 *   For non-battery-saver ("N" code) systems, G1G0 must never
 *   equal 40 or 90 regardless of A2A1A0.
 *
 * W1 table ambiguity: word1s[] has 50 entries. G1G0 0-49 maps directly,
 * G1G0 50-99 uses word1s[G1G0-50] (same entry, W2 offset by +50).
 * The decoder tries both ranges and uses reverse_word2() success as
 * the discriminator. When both ranges produce valid addresses (the
 * invalid code tables do not cover all cases), the result is ambiguous.
 * A real pager knows its own address; a monitoring decoder cannot
 * always disambiguate.
 *
 * Code Assignment Plans (Figure 7.1):
 *   Plan 1: 50-100 codes, 1 preamble, fixed G1G0A2
 *   Plan 2: 500-1000 codes, 10 preambles, fixed G1A2
 *   Plan 3: 500-1000 codes, 1 preamble, fixed G1A2
 *   Plan 4: 5000-10000 codes, 10 preambles, fixed G1
 *   Plan 5: 5000-10000 codes, 1 preamble (I fixed), fixed G0
 *   Plan 6: 50000-100000 codes, 50 preambles, all digits variable */
int reverse_word2(uint16_t w2, int g1g0, int *a2, int *a1, int *a0)
{
	/* Invalid GSC code tables (Appendix I).
	 * These match the ones in encode_address() -- duplicated here
	 * because the encoder's copies are local to that function. */
	static const uint16_t illegal_low[16] = {   0,  25,  51, 103, 206, 340, 363, 412, 445, 530, 642, 726, 782, 810, 825, 877 };
	static const uint16_t illegal_high[7] = {   0, 292, 425, 584, 631, 841, 851 };
	int raw, b3b2, b1b0;
	int ap3, ap2, ap1, ap0, ap;
	int a2a1a0;
	int i;

	/* Step 1: Remove the +50 offset for high-range group digits */
	if (g1g0 >= 50)
		raw = w2 - 50;
	else
		raw = w2;

	/* raw must be non-negative for valid arithmetic */
	if (raw < 0)
		return -1;

	/* Step 2: Extract b3b2 and b1b0 from the raw W2 value */
	b3b2 = raw / 100;
	b1b0 = raw % 100;

	/* Step 3: Recover the four ap digits */
	ap3 = b3b2 / 10;
	ap2 = b3b2 % 10;
	ap1 = (b1b0 * 2) / 10;
	ap0 = (b1b0 * 2) % 10;

	/* Step 4: Reconstruct the full ap value */
	ap = ap3 * 1000 + ap2 * 100 + ap1 * 10 + ap0;

	/* Step 5: Recover address digits from ap = a2*200 + a1*20 + a0*2 */
	*a2 = ap / 200;
	*a1 = (ap / 20) % 10;
	*a0 = (ap / 2) % 10;

	/* Validate digit range: each must be 0-9.
	 * Negative values can occur when the W2 arithmetic overflows
	 * for invalid range combinations. */
	if (*a2 < 0 || *a2 > 9 || *a1 < 0 || *a1 > 9 || *a0 < 0 || *a0 > 9) {
		LOGP(DGOLAY, LOGL_DEBUG, "Reverse W2: digits out of range (A2=%d A1=%d A0=%d).\n", *a2, *a1, *a0);
		return -1;
	}

	/* Step 6: Validate against illegal address tables */
	a2a1a0 = (*a2) * 100 + (*a1) * 10 + (*a0);
	if (g1g0 < 50) {
		for (i = 0; i < 16; i++) {
			if (a2a1a0 == (int)illegal_low[i]) {
				LOGP(DGOLAY, LOGL_DEBUG, "Reverse W2: address %03d is in illegal_low table.\n", a2a1a0);
				return -1;
			}
		}
	} else {
		for (i = 0; i < 7; i++) {
			if (a2a1a0 == (int)illegal_high[i]) {
				LOGP(DGOLAY, LOGL_DEBUG, "Reverse W2: address %03d is in illegal_high table.\n", a2a1a0);
				return -1;
			}
		}
	}

	LOGP(DGOLAY, LOGL_DEBUG, "Reverse W2: w2=%u g1g0=%d -> raw=%d b3b2=%d b1b0=%d ap=%d -> A2=%d A1=%d A0=%d.\n",
		w2, g1g0, raw, b3b2, b1b0, ap, *a2, *a1, *a0);

	return 0;
}

/* Rep. 900-2 Table VII (alphanumeric set, inverse mapping): the glyph of a
 * 6-bit code in the codepage, an ASCII character; '\0' for 0x3E (the
 * Null/EOM fill) and for a glyph of several bytes (UTF-8: the spare 0x3F
 * shown as U+00A4, decode_alpha_utf8()) */
char decode_alpha(uint8_t code)
{
	const char *glyph = pager_charset_decode(golay_charset, code & 0x3F);

	return (glyph && glyph[0] && !glyph[1]) ? glyph[0] : '\0';
}

/* the glyph of a code when it is several bytes (UTF-8), or NULL */
static const char *decode_alpha_utf8(uint8_t code)
{
	const char *glyph = pager_charset_decode(golay_charset, code & 0x3F);

	return (glyph && glyph[0] && glyph[1]) ? glyph : NULL;
}

/* Rep. 900-2 Table VII (right columns, inverse mapping)
 *
 * Reverse the encode_numeric() mapping: 4-bit code (0x0-0xF) back to character.
 *
 * The encoder uses a two-byte scheme for shifted (letter) characters:
 * the first nibble is 0xF (shift prefix), the second nibble is the letter code.
 * The decoder tracks shift state via the caller-provided *shifted flag.
 *
 * numeric_decode_table[16] - unshifted codes:
 *   0x0-0x9: '0'-'9'
 *   0xA:     '\0' (NULL fill, used for padding empty digit slots)
 *   0xB:     'U'
 *   0xC:     ' ' (space)
 *   0xD:     '-' (hyphen)
 *   0xE:     '\0' (Null/EOM end-of-message marker per Table VII, not a character)
 *   0xF:     '\0' (shift prefix - sets shifted mode, no character emitted)
 *
 * numeric_shift_table[16] - codes after 0xF prefix:
 *   0x0: 'A', 0x1: 'B', 0x2: 'C', 0x3: 'D', 0x4: 'E',
 *   0x5: ' ' (Space), 0x6: 'F', 0x7: 'G', 0x8: 'H', 0x9: 'J',
 *   0xA: '\0' (Null), 0xB: 'L', 0xC: 'N', 0xD: 'P', 0xE: 'R',
 *   0xF: '?' (Spare)
 *
 * Per Table VII, shifted codes 0x5 and 0xA map to Space and Null
 * respectively. Code 0xF is spare (undefined).
 *
 * UNCONFIRMED: Motorola GSC Table A-17 defines international characters
 * (ae, oe, ue, n, c, e, e, e, A, ss, etc.) via a SHIFT prefix in the
 * alphanumeric stream. The SHIFT prefix code and full mechanism are not
 * yet confirmed from the source document. Not implemented.
 */
static const char numeric_decode_table[16] = {
	/* 0x0 */ '0', '1', '2', '3', '4', '5', '6', '7',
	/* 0x8 */ '8', '9', '\0', 'U', ' ', '-', '\0', '\0',
};

static const char numeric_shift_table[16] = {
	/* 0x0 */ 'A', 'B', 'C', 'D', 'E', ' ', 'F', 'G',
	/* 0x8 */ 'H', 'J', '\0', 'L', 'N', 'P', 'R', '?',
};

/* Decode a single 4-bit numeric code, handling the shift prefix mechanism.
 *
 * The *shifted flag tracks whether the previous code was the 0xF shift prefix:
 *   - If *shifted == 0 and code == 0xF: set *shifted = 1, return '\0'
 *     (shift prefix consumed, no character produced yet)
 *   - If *shifted == 0 and code != 0xF: return numeric_decode_table[code]
 *   - If *shifted == 1: return numeric_shift_table[code], reset *shifted = 0
 *
 * Returns the decoded character, or '\0' if the code is a shift prefix
 * or NULL fill (0xA). */
char decode_numeric(uint8_t code, int *shifted)
{
	char c;

	/* Mask to 4 bits per Rep. 900-2 Table VII numeric encoding */
	code &= 0x0F;

	if (*shifted) {
		/* Previous nibble was 0xF shift prefix - decode shifted letter */
		c = numeric_shift_table[code];
		*shifted = 0;
		LOGP(DGOLAY, LOGL_DEBUG, "Decode numeric (shifted): 0x%x -> '%c'.\n", code, c);
		return c;
	}

	if (code == 0x0F) {
		/* Shift prefix: consume this nibble, next nibble is the letter code */
		*shifted = 1;
		LOGP(DGOLAY, LOGL_DEBUG, "Decode numeric: 0xF shift prefix.\n");
		return '\0';
	}

	c = numeric_decode_table[code];
	LOGP(DGOLAY, LOGL_DEBUG, "Decode numeric: 0x%x -> '%c'.\n", code, c);
	return c;
}

/* Append a decoded message character to a bounded output buffer.
 *
 * A printable ASCII character (0x20-0x7E) is written as-is. Any other
 * (non-printable) character is rendered as a 6-byte "<0xNN>" escape so the
 * byte survives in the text output instead of being dropped or corrupting
 * the display. The write is bounds-checked against *size*; a character that
 * does not fully fit (including the whole escape) is not written, and *pos is
 * left unchanged. The caller keeps the buffer NUL-terminated separately. */
static void append_decoded_char(char *buf, int *pos, int size, char c)
{
	unsigned char u = (unsigned char)c;

	if (u >= 0x20 && u <= 0x7e) {
		if (*pos < size - 1)
			buf[(*pos)++] = c;
		return;
	}
	/* non-printable: "<0xNN>" needs 6 bytes plus room for the terminator */
	if (*pos < size - 6) {
		int n = snprintf(buf + *pos, 7, "<0x%02x>", u);
		if (n == 6)
			*pos += 6;
	}
}

/* Append a glyph of several bytes (UTF-8) whole, or not */
static void append_decoded_utf8(char *buf, int *pos, int size, uint8_t code)
{
	const char *m = decode_alpha_utf8(code);
	int n;

	if (!m)
		return;
	n = (int)strlen(m);
	if (*pos + n < size) {
		memcpy(buf + *pos, m, n);
		*pos += n;
	}
}

/* Score the plausibility of an alpha interpretation.
 * Evaluates each character in the decoded alpha string against
 * the GSC alpha character set (Rep. 900-2 Table VII).
 *
 * Scoring per character:
 *   +5  printable alphanumeric (A-Z, 0-9, space)
 *   -2  special/punctuation (other printable GSC alpha chars)
 *   -5  non-printable, control, or outside valid GSC alpha table
 *   +2*fill^2  quadratic fill bonus (strong for many fill chars)
 *
 * Fill characters (decoded from 6-bit code 0x3E, which maps to '\0')
 * are excluded from per-character scoring but contribute via the
 * fill bonus.
 *
 * Returns the total score (sum of per-character contributions). */
int gsc_score_alpha(const uint8_t *codes, int count, int fill)
{
	int score = 0;
	int i;

	for (i = 0; i < count; i++) {
		uint8_t code = codes[i] & 0x3f;
		char c;

		/* Fill (0x3E -> '\0') is scored via the fill bonus, not here. */
		if (code == 0x3e)
			continue;

		c = decode_alpha(code);

		/* A code that maps to '\0' but is not fill (e.g. a reserved cell)
		 * is a non-character: treat as a strong wrong-type signal. */
		if (c == '\0') {
			score -= 5;
		} else if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ') {
			/* Alphanumeric or space: +3 */
			score += 3;
		} else if ((unsigned char)c >= 0x20 && (unsigned char)c <= 0x7E) {
			/* Other printable ASCII (special/punctuation): -2 */
			score -= 2;
		} else {
			/* Non-printable / control (e.g. CR): -5 */
			score -= 5;
		}
	}

	/* Fill characters are strong evidence this is the correct type:
	 * the encoder pads unused 6-bit slots with 0x3E. Coincidental
	 * fill in the wrong interpretation is very rare (1/64 per slot).
	 * Bonus scales quadratically: a few fill chars are moderate
	 * evidence, many fill chars are overwhelming evidence. */
	score += fill * fill * 2;

	return score;
}

/* Score the plausibility of a numeric interpretation.
 * Evaluates each nibble in the decoded numeric string against
 * the GSC numeric character set.
 *
 * Scoring per nibble (operates on the raw 4-bit nibble values,
 * not the decoded ASCII, to distinguish shift prefixes):
 *   +3  digit (nibble 0x0-0x9)
 *   -1  'U' (nibble 0xB) when it's the only U and at position 0
 *       (urgent-prefix convention: "U" + phone number)
 *  -15  'U' (nibble 0xB) otherwise - very rare in real numeric messages;
 *       common artifact when alpha data is misinterpreted as numeric
 *   -2  space (0xC), hyphen (0xD), asterisk (0xE)
 *   -2  shift prefix (0xF) - uncommon in numeric messages
 *   +fill^2  quadratic fill bonus (weaker than alpha fill since
 *            coincidental 0x0A nibbles are more likely: 1/16 vs 1/64)
 *
 * Fill nibbles (0x0A) are excluded from per-nibble scoring but
 * contribute via the fill bonus.
 *
 * Returns the total score (sum of per-nibble contributions). */
int gsc_score_numeric(const uint8_t *nibbles, int count, int fill)
{
	int score = 0;
	int i;
	int u_count = 0;
	int first_u = -1;

	/* Pre-scan for 'U' (0xB) nibbles to detect urgent-prefix pattern */
	for (i = 0; i < count; i++) {
		uint8_t n = nibbles[i];
		/* Skip fill nibbles */
		if (n == 0x0A)
			continue;
		if (n == 0x0B) {
			u_count++;
			if (first_u < 0)
				first_u = i;
		}
	}

	/*
	 * Urgent-prefix heuristic: a single 'U' as the first non-fill nibble
	 * followed by phone-number digits is a legitimate paging convention
	 * (urgent message). Only reduce the penalty when:
	 *   - exactly one 'U' in the entire message
	 *   - it's the first nibble (position 0)
	 */
	int urgent_prefix = (u_count == 1 && first_u == 0);

	for (i = 0; i < count; i++) {
		uint8_t n = nibbles[i];

		/* Exclude fill nibbles */
		if (n == 0x0A)
			continue;

		if (n <= 0x09) {
			/* Digit (0-9): +3 */
			score += 3;
		} else if (n == 0x0B) {
			if (urgent_prefix)
				score -= 1; /* leading U = urgent prefix - mild penalty */
			else
				score -= 15; /* stray U - strong artifact signal */
		} else if (n >= 0x0C && n <= 0x0E) {
			/* Space (0xC), hyphen (0xD), Null/EOM (0xE): -2 */
			score -= 2;
		} else if (n == 0x0F) {
			/* Shift prefix: -2 (uncommon in numeric messages) */
			score -= 2;
		}
	}

	/* Fill nibbles are evidence this is the correct type, but weaker
	 * than alpha fill since coincidental 0x0A nibbles are more likely
	 * (1/16 per nibble vs 1/64 for alpha fill). Bonus scales
	 * quadratically: a few fill nibbles are weak evidence (could be
	 * coincidental), many fill nibbles are strong evidence. */
	score += fill * fill;

	return score;
}

/* Determine the winning interpretation using fill-count priority
 * with content-score tiebreaker.
 *
 * Decision logic:
 *   1) If one interpretation has trailing fill and the other doesn't,
 *      the one with fill wins (fill is inserted by the encoder to pad
 *      short messages - its presence is a strong structural signal).
 *   2) If both have fill, the one with more fill wins (shorter message
 *      = more fill = stronger signal).
 *   3) If neither has fill (full block), compare content scores -
 *      higher score wins.
 *
 * Sets msg->type to the winner, populates score/method fields.
 * Sets msg->guess_uncertain if |alpha_score - numeric_score| < threshold. */
void gsc_discriminate(gsc_rx_msg_t *msg)
{
	int score_diff;

	/* Determine uncertainty based on score difference */
	score_diff = msg->alpha_score - msg->numeric_score;
	if (score_diff < 0)
		score_diff = -score_diff;
	msg->guess_uncertain = (score_diff < GSC_GUESS_UNCERTAIN_THRESHOLD) ? 1 : 0;

	/* Compare unified scores (content + fill are already folded in) */
	msg->guess_method = 1; /* content-score (unified) */

	if (msg->alpha_score > msg->numeric_score) {
		msg->guess_winner = TYPE_ALPHA;
	} else if (msg->numeric_score > msg->alpha_score) {
		msg->guess_winner = TYPE_NUMERIC;
	} else {
		/* Scores equal - default to alpha, flag uncertain */
		msg->guess_winner = TYPE_ALPHA;
		msg->guess_uncertain = 1;
	}

	/* Over 2 blocks (24 digits, Rep. 900-2's suggested numeric limit) a
	 * message is most likely alphanumeric: numeric only when clearly
	 * better and without shifted letters (an alphanumeric message read as
	 * numeric has them: all 200 of a real recording; long numeric pages
	 * are digits, space, hyphen, U) */
	if (msg->guess_winner == TYPE_NUMERIC && msg->data_blocks > 2) {
		int i, shifted = 0;

		for (i = 0; i < msg->numeric_nibble_count; i++) {
			if (msg->numeric_nibbles[i] == 0xf)
				shifted = 1;
		}
		if (shifted || msg->numeric_score - msg->alpha_score < GSC_GUESS_UNCERTAIN_THRESHOLD) {
			msg->guess_winner = TYPE_ALPHA;
			msg->guess_uncertain = 1;
		}
	}

	/* Set backward-compatible fields */
	msg->type = msg->guess_winner;
	if (msg->guess_winner == TYPE_ALPHA)
		strcpy(msg->data, msg->alpha_data);
	else
		strcpy(msg->data, msg->numeric_data);
}

/* Read a duplicate-transmitted Golay codeword from the bitstream.
 * The encoder's queue_dup() transmits each of the 23 codeword bits twice
 * (LSB first), producing 46 bits total. This function reads those 46 bits,
 * resolves each pair to a single bit:
 *   - If both bits agree, use that value.
 *   - If they disagree, prefer the first bit (the Golay error corrector
 *     handles any residual errors).
 * Advances *pos by 46 and returns the resolved 23-bit codeword. */
static uint32_t read_dup_golay(const uint8_t *bits, int *pos)
{
	uint32_t codeword = 0;
	int p = *pos;
	int i;

	for (i = 0; i < 23; i++) {
		uint8_t bit1 = bits[p];
		uint8_t bit2 = bits[p + 1];
		uint8_t resolved;

		if (bit1 == bit2) {
			resolved = bit1;
		} else {
			/* Bits disagree - prefer first bit, log for diagnostics */
			resolved = bit1;
			LOGP(DGOLAY, LOGL_DEBUG, "Duplicate bit disagreement at bit %d (pos %d): %d vs %d, using %d.\n",
				i, p, bit1, bit2, resolved);
		}

		codeword |= ((uint32_t)resolved << i);
		p += 2;
	}

	*pos = p;

	LOGP(DGOLAY, LOGL_DEBUG, "Read duplicate Golay codeword: 0x%06x (from pos %d, 46 bits).\n",
		codeword, *pos - 46);

	return codeword;
}

/* De-interleave 8 BCH(15,7) codewords from the bitstream.
 *
 * This is the exact inverse of the encoder's interleaving loop in queue_batch():
 *
 *   for (j = 0; j < 15; j++)
 *       for (k = 0; k < 8; k++)
 *           queue_bit(gsc, (bch[k] >> j) & 1);
 *
 * The encoder writes 120 bits total (15 bit-positions x 8 codewords).
 * For each bit position j (0..14), it writes bit j of codewords k=0..7
 * in order.  We reverse this by reading in the same j,k order and
 * reconstructing each codeword bit-by-bit.
 *
 * Parameters:
 *   bits  - raw bitstream array
 *   pos   - pointer to current read position; advanced by 120 on return
 *   bch   - output array of 8 reconstructed 15-bit BCH codewords
 */
/* the reliabilities of the buffer being decoded (gsc_soft_bits()) */
static const uint8_t *soft_base;
static const float *soft_mag;
static int soft_len;

void gsc_soft_bits(const uint8_t *base, const float *mag, int len)
{
	soft_base = base;
	soft_mag = mag;
	soft_len = len;
}

/* Chase decoding of a BCH(15,7) word that hard decoding cannot correct:
 * flip each combination of its 3 least reliable bits; of the variants the
 * decoder then corrects, take the one changing the least reliability in
 * all (flipped + corrected bits). Returns the word to hand on (unchanged
 * if none). */
#define BCH_CHASE_BITS	3
static uint16_t bch_chase(uint16_t cw, const float rel[15])
{
	int lrb[BCH_CHASE_BITS], i, j, t;
	uint16_t best = cw;
	double best_cost = 1e30;

	if (bch_syndrome[bch_syndrome_calc(cw)] != 0xFFFF)
		return cw;	/* hard decoding corrects it */
	/* the least reliable bits */
	for (i = 0; i < BCH_CHASE_BITS; i++) {
		int m = -1;

		for (j = 0; j < 15; j++) {
			int used = 0;

			for (t = 0; t < i; t++)
				if (lrb[t] == j)
					used = 1;
			if (!used && (m < 0 || rel[j] < rel[m]))
				m = j;
		}
		lrb[i] = m;
	}
	for (t = 1; t < (1 << BCH_CHASE_BITS); t++) {
		uint16_t flip = 0, err, word;
		double cost = 0.0;

		for (i = 0; i < BCH_CHASE_BITS; i++)
			if (t & (1 << i))
				flip |= 1 << lrb[i];
		word = cw ^ flip;
		err = bch_syndrome[bch_syndrome_calc(word)];
		if (err == 0xFFFF)
			continue;
		/* the bits changed against the received word */
		for (j = 0; j < 15; j++)
			if (((flip ^ err) >> j) & 1)
				cost += rel[j];
		if (cost < best_cost) {
			best_cost = cost;
			best = word ^ err;
		}
	}
	return best;
}

static void deinterleave_bch(const uint8_t *bits, int *pos, uint16_t bch[8])
{
	float rel[8][15];
	int soft = (soft_mag && bits + *pos >= soft_base && bits + *pos + 120 <= soft_base + soft_len);
	long off = soft ? (bits + *pos) - soft_base : 0;
	int p = *pos;
	int j, k;

	/* 15 = BCH codeword length, 8 = number of interleaved codewords per block */
	const int bch_codeword_bits = 15;
	const int bch_codewords_per_block = 8;

	/* zero output codewords before OR-ing in bits */
	for (k = 0; k < bch_codewords_per_block; k++)
		bch[k] = 0;

	/* reverse the encoder's interleaving: for each bit position j,
	 * read bit j of each codeword k in sequence */
	for (j = 0; j < bch_codeword_bits; j++) {
		for (k = 0; k < bch_codewords_per_block; k++) {
			bch[k] |= (uint16_t)(bits[p] & 1) << j;
			if (soft)
				rel[k][j] = soft_mag[off + (p - *pos)];
			p++;
		}
	}

	LOGP(DGOLAY, LOGL_DEBUG, "De-interleaved %d BCH codewords from pos %d (%d bits).\n",
		bch_codewords_per_block, *pos, bch_codeword_bits * bch_codewords_per_block);

	/* soft: a word hard decoding cannot correct, by its bits' reliabilities */
	if (soft) {
		for (k = 0; k < bch_codewords_per_block; k++) {
			uint16_t w = bch_chase(bch[k], rel[k]);

			if (w != bch[k]) {
				LOGP(DGOLAY, LOGL_DEBUG, "BCH[%d] soft decoded: 0x%04x -> 0x%04x.\n", k, bch[k], w);
				bch[k] = w;
			}
		}
	}

	*pos = p;
}


/* Decode a complete GSC batch from the TX bit buffer.
 *
 * This is the exact inverse of queue_batch(). It walks the bitstream in
 * gsc->bit[] and reconstructs the functional address, message type, and
 * message content into the provided gsc_rx_msg_t structure.
 *
 * Bitstream layout (produced by queue_batch()):
 *   [28-bit comma] [18 x dup(golay(preamble), 23)]
 *   [28-bit comma] [dup(golay(713), 23)] [1-bit inv] [dup(~golay(713), 23)]
 *   [28-bit comma] [dup(golay(W1)^inv, 23)] [1-bit inv] [dup(golay(W2)^inv, 23)]
 *   {message payload -- varies by type}
 *
 * Returns 0 on success, -1 on decode failure.
 *
 * When 'force' is non-zero, the decoder reports whatever it managed to
 * decode (partial results) instead of returning -1 when the message
 * type cannot be determined from insufficient post-address bits. This
 * is used when the caller knows no more bits will arrive (timeout or
 * end-of-transmission detected). */

/* Escape newlines/CRs in a string for single-line log output.
 * Returns a static buffer — not reentrant, use immediately. */
static const char *log_escape(const char *s)
{
	static char buf[MAX_ADB * 8 * 2 + 1];
	int i = 0;
	while (*s && i < (int)sizeof(buf) - 3) {
		if (*s == '\n') { buf[i++] = '\\'; buf[i++] = 'n'; }
		else if (*s == '\r') { buf[i++] = '\\'; buf[i++] = 'r'; }
		else buf[i++] = *s;
		s++;
	}
	buf[i] = '\0';
	return buf;
}

/* A block of 121 bits is a comma: alternating bits, at most 12 transitions
 * missing (unused batch slots are filled with comma, S2.1). */
static int gsc_is_comma_block(const uint8_t *bits)
{
	int i, transitions = 0;

	for (i = 1; i < 121; i++) {
		if (bits[i] != bits[i - 1])
			transitions++;
	}

	return transitions >= 108;
}

/* Bits to skip after a tone-only address. A tone-only page is the address
 * alone: the next address, start code or preamble may follow at once (S2.5;
 * Motorola GSC manual, Figure 6-2), then nothing is skipped. A comma after a
 * tone-only address, as some encoders send it, is skipped block by block as
 * long as it lasts, up to 968 bits. Returns -1 if more bits are needed. */
static int gsc_tone_skip(const uint8_t *bits, int pos, int total_bits, int force)
{
	int skip = 0;

	while (skip < 121 * 8) {
		if (pos + skip + 121 > total_bits)
			return force ? skip : -1;
		if (!gsc_is_comma_block(bits + pos + skip))
			break;
		skip += 121;
	}

	return skip;
}

/* What follows an address: a tone-only page is the address alone, after it
 * the transmission ends or the next address, start code or preamble follows
 * (a duplicated word after the comma); a data page goes on with its data
 * block. *level = the level of the 121 bits after the address against the
 * address's (word 1, its 1 bit, word 2), *split = the split bit pairs of the
 * word after the 28 bit comma. pos = the bit after the address word 2.
 * 0 = not known (no levels, too few bits). */
static int gsc_after_address(const uint8_t *bits, int pos, int total_bits, double *level, int *split)
{
	double level_addr = 0.0, level_after = 0.0;
	int off, i;

	/* the 121 bits after the address received (they hold the word after the comma) */
	if (!soft_mag || pos + 121 > total_bits)
		return 0;
	if (bits + pos - 93 < soft_base || bits + pos + 121 > soft_base + soft_len)
		return 0;
	off = bits + pos - soft_base;
	for (i = 0; i < 93; i++)
		level_addr += soft_mag[off - 93 + i];
	/* as long as a data block */
	for (i = 0; i < 121; i++)
		level_after += soft_mag[off + i];
	if (level_addr <= 0.0)
		return 0;
	*level = (level_after / 121) / (level_addr / 93);
	*split = gsc_split_pairs(bits + pos + 28);
	return 1;
}

/* A tone-only page whose data block was lost? The first block after the
 * address did not decode, so the page was taken as tone-only. Lost: the bits
 * after the address keep the address's level (the signal went on) and no
 * duplicated word follows. 0 = no (or not known). */
static int gsc_tone_data_lost(const uint8_t *bits, int pos, int total_bits)
{
	double level;
	int split;

	if (!gsc_after_address(bits, pos, total_bits, &level, &split))
		return 0;
	return level >= GSC_LOST_LEVEL && split > GSC_LOST_SPLIT_PAIRS;
}

/* Every bit of a Golay word is sent twice. Number of the 23 bit pairs of
 * 46 bits whose two bits differ: 0 for a word without errors, about 23 for
 * a comma and about 11 for random bits (voice audio). */
int gsc_split_pairs(const uint8_t *bits)
{
	int i, split = 0;

	for (i = 0; i < 23; i++) {
		if (bits[2 * i] != bits[2 * i + 1])
			split++;
	}

	return split;
}

/* Index digit of a received address: the encoder sends preamble
 * (index + G0) % 10, so index = (preamble - G0) % 10. Non-battery-saver
 * codes have no index digit, they are written with 'N' (Motorola GSC
 * manual, code assignment). */
static char gsc_index_digit(int preamble_idx, int g0)
{
	if (preamble_idx < 0)
		return 'N';

	return '0' + (preamble_idx - g0 + 10) % 10;
}

/* Decode a tone-only address from a block of 121 bits (28 bit comma, W1,
 * 1 bit, W2) without logging, e.g. tone-only addresses interleaved in the
 * alert time of a voice page (Motorola GSC manual, Figure 6-1; they share
 * the preamble of the voice page). The comma may have up to 2 bit errors.
 * Returns 0 and fills the message, -1 if the block is no address. */
int gsc_decode_tone_address(const uint8_t *bits, int preamble_idx, gsc_rx_msg_t *msg)
{
	uint16_t w1 = 0, w2_try[2];
	int golay_ok[2] = { 0, 0 };
	int w1_inverted = -1, w2_inverted = -1;
	int g1, g0, g1g0, a2 = 0, a1 = 0, a0 = 0;
	int inv, i, errors = 0, pos;
	uint8_t function;
	uint32_t codeword;

	for (i = 1; i < 28; i++) {
		if (bits[i] == bits[i - 1])
			errors++;
	}
	if (errors > 2)
		return -1;
	if (gsc_split_pairs(bits + 28) > GSC_MAX_SPLIT_PAIRS || gsc_split_pairs(bits + 28 + 46 + 1) > GSC_MAX_SPLIT_PAIRS)
		return -1;

	pos = 28;
	codeword = read_dup_golay(bits, &pos);
	for (inv = 0; inv < 2 && w1_inverted < 0; inv++) {
		uint16_t value;
		if (decode_golay(inv ? codeword ^ 0x7fffff : codeword, &value) == 0 && reverse_word1(value, &g1, &g0) == 0) {
			w1 = value;
			w1_inverted = inv;
		}
	}
	if (w1_inverted < 0)
		return -1;
	(void)w1;
	g1g0 = g1 * 10 + g0;

	pos += 1;
	codeword = read_dup_golay(bits, &pos);
	if (decode_golay(codeword, &w2_try[0]) == 0)
		golay_ok[0] = 1;
	if (decode_golay(codeword ^ 0x7fffff, &w2_try[1]) == 0)
		golay_ok[1] = 1;
	for (inv = 0; inv < 2 && w2_inverted < 0; inv++) {
		int high;
		if (!golay_ok[inv])
			continue;
		/* W2 % 100 >= 50 means groups 50-99 */
		high = (w2_try[inv] % 100 >= 50) ? 1 : 0;
		if (reverse_word2(w2_try[inv], g1g0 + high * 50, &a2, &a1, &a0) == 0) {
			w2_inverted = inv;
			if (high) {
				g1g0 += 50;
				g1 = g1g0 / 10;
				g0 = g1g0 % 10;
			}
		}
	}
	if (w2_inverted < 0)
		return -1;

	function = (w1_inverted ? 0x2 : 0) | (w2_inverted ? 0x1 : 0);

	memset(msg, 0, sizeof(*msg));
	msg->address[0] = gsc_index_digit(preamble_idx, g0);
	msg->address[1] = '0' + g1;
	msg->address[2] = '0' + g0;
	msg->address[3] = '0' + a2;
	msg->address[4] = '0' + a1;
	msg->address[5] = '0' + a0;
	msg->address[6] = '/';
	msg->address[7] = '1' + function;
	msg->address[8] = '\0';
	msg->address_number = function + 1;
	msg->preamble_index = preamble_idx;
	msg->type = TYPE_TONE;
	msg->decode_ok = 1;

	return 0;
}

/* Whether the 121 bits that follow an address are a message block: a data
 * block (1 bit, 8 BCH codewords that decode, block check character, S2.6.1)
 * or the activation code of a voice page (28 bit comma, the activation code).
 * Received in the wrong polarity, neither of them decodes. */
int gsc_is_message_block(const uint8_t *bits)
{
	uint16_t bch[8], value;
	uint8_t d[8], checksum = 0;
	int pos = 1, k;

	deinterleave_bch(bits, &pos, bch);
	for (k = 0; k < 8; k++) {
		if (decode_bch(bch[k], &d[k]) < 0)
			break;
	}
	if (k == 8) {
		for (k = 0; k < 7; k++)
			checksum += calc_bch(d[k]);
		if ((checksum & 0x7f) == d[7])
			return 1;
	}

	pos = 28;
	return decode_golay(read_dup_golay(bits, &pos), &value) == 0 && value == activation_code;
}

/* The receiver parses the buffer again every 46 bits until the batch has
 * ended (dsp.c): a pass that returns -1 unforced is done again later, so
 * its INFO and NOTICE lines are held and dropped, those of the final pass
 * (decoded, or forced) are written once. DEBUG lines go out at once. */
#define DECODE_LOG_LINES	128
static struct {
	int level;
	char *text;	/* the whole line (a page's text can be long) */
} decode_log_line[DECODE_LOG_LINES];
static int decode_log_count, decode_log_hold;

static void __attribute__((format(printf, 2, 3))) decode_log(int level, const char *fmt, ...)
{
	char *text;
	va_list ap;
	int len;

	va_start(ap, fmt);
	len = vsnprintf(NULL, 0, fmt, ap);
	va_end(ap);
	if (len < 0 || !(text = malloc(len + 1)))
		return;
	va_start(ap, fmt);
	vsnprintf(text, len + 1, fmt, ap);
	va_end(ap);
	if (!decode_log_hold || level == LOGL_DEBUG || decode_log_count >= DECODE_LOG_LINES) {
		if (!decode_log_hold || level == LOGL_DEBUG)
			LOGP(DGOLAY, level, "%s", text);
		free(text);
		return;
	}
	decode_log_line[decode_log_count].level = level;
	decode_log_line[decode_log_count].text = text;
	decode_log_count++;
}

static int decode_batch_pass(gsc_t *gsc, gsc_rx_msg_t *msg, int force);

int decode_batch(gsc_t *gsc, gsc_rx_msg_t *msg, int force)
{
	int rc, i;

	decode_log_count = 0;
	decode_log_hold = 1;
	rc = decode_batch_pass(gsc, msg, force);
	decode_log_hold = 0;
	for (i = 0; i < decode_log_count; i++) {
		if (rc == 0 || force)
			LOGP(DGOLAY, decode_log_line[i].level, "%s", decode_log_line[i].text);
		free(decode_log_line[i].text);
	}
	decode_log_count = 0;
	return rc;
}

/* the parser's log lines through decode_log() */
#pragma push_macro("LOGP")
#undef LOGP
#define LOGP(ss, level, fmt, args...) decode_log(level, fmt, ## args)

/* Read the data blocks at *pos as alphanumeric, up to the last one by the
 * continue bits; *pos = the bit after them. A character with bits of a
 * codeword that cannot be corrected is shown as '?'. Returns 1 if the
 * received bits end before the message does. */
static int gsc_read_alpha(const uint8_t *bits, int *pos, int total_bits, gsc_rx_msg_t *msg)
{
	const int bch_block_bits = 120;
	uint16_t bch_cw[8];
	uint8_t d[8], checksum, contbit = 1;
	int i, rc;
	char c;
	int alpha_pos = 0;
	int alpha_broke_early = 0; /* 1 = loop broke due to not enough bits */
	int prev_contbit = 1; /* first block is trusted (address/type confirmed data) */

	for (i = 0; contbit && i < MAX_ADB; i++) {
		int k, j;
		int bch_bad[8] = {0}; /* per-codeword failure flags */

		if (*pos + 1 + bch_block_bits > total_bits) {
			alpha_broke_early = 1;
			break;
		}

		/* If previous block did NOT confirm continuation and this
		 * block has failures, we can't trust it belongs to the message.
		 * But we must still attempt decode to know. */

		/* Skip 1-bit inverted comma */
		*pos += 1;

		/* De-interleave 120 bits into 8 BCH codewords */
		deinterleave_bch(bits, pos, bch_cw);

		/* Decode each BCH codeword to 7-bit data */
		int block_ok = 1;
		for (k = 0; k < 8; k++) {
			rc = decode_bch(bch_cw[k], &d[k]);
			if (rc < 0) {
				LOGP(DGOLAY, LOGL_DEBUG, "Alpha block %d: BCH[%d] decode failed.\n", i, k);
				d[k] = 0;
				msg->uncorrectable_count++;
				block_ok = 0;
				bch_bad[k] = 1;
			}
		}

		/* If block has failures and previous block didn't confirm
		 * continuation, stop - can't trust this data. */
		if (!block_ok && !prev_contbit) {
			LOGP(DGOLAY, LOGL_DEBUG, "Alpha block %d: BCH failures and no prior continuation, stopping.\n", i);
			break;
		}

		/* Verify checksum: encoder sums the 15-bit encoded codewords,
		 * so we re-encode the decoded data to reconstruct them. */
		if (block_ok) {
			checksum = 0;
			for (k = 0; k < 7; k++)
				checksum += calc_bch(d[k]);
			checksum &= 0x7f;

			if (checksum != d[7]) {
				LOGP(DGOLAY, LOGL_DEBUG, "Alpha block %d: checksum mismatch (0x%02x != 0x%02x).\n",
					i, checksum, d[7]);
				msg->error_count++;
			}
		}

		/* Unpack 7 data words into 8 six-bit characters.
		 * Exact inverse of encoder packing:
		 *   bch[0] = (msg[0] | (msg[1] << 6)) & 0x7f
		 *   bch[1] = ((msg[1] >> 1) | (msg[2] << 5)) & 0x7f
		 *   ...
		 *   bch[6] = (contbit << 6) | msg[7] */
		{
			uint8_t ch[8];
			/* Which characters are tainted by failed BCH codewords:
			 * ch[0] <- d[0]       ch[4] <- d[3],d[4]
			 * ch[1] <- d[0],d[1]  ch[5] <- d[4],d[5]
			 * ch[2] <- d[1],d[2]  ch[6] <- d[5]
			 * ch[3] <- d[2],d[3]  ch[7] <- d[6]       */
			int ch_bad[8];
			ch_bad[0] = bch_bad[0];
			ch_bad[1] = bch_bad[0] || bch_bad[1];
			ch_bad[2] = bch_bad[1] || bch_bad[2];
			ch_bad[3] = bch_bad[2] || bch_bad[3];
			ch_bad[4] = bch_bad[3] || bch_bad[4];
			ch_bad[5] = bch_bad[4] || bch_bad[5];
			ch_bad[6] = bch_bad[5];
			ch_bad[7] = bch_bad[6];

			ch[0] = d[0] & 0x3f;
			ch[1] = ((d[0] >> 6) | (d[1] << 1)) & 0x3f;
			ch[2] = ((d[1] >> 5) | (d[2] << 2)) & 0x3f;
			ch[3] = ((d[2] >> 4) | (d[3] << 3)) & 0x3f;
			ch[4] = ((d[3] >> 3) | (d[4] << 4)) & 0x3f;
			ch[5] = ((d[4] >> 2) | (d[5] << 5)) & 0x3f;
			ch[6] = (d[5] >> 1) & 0x3f;
			ch[7] = d[6] & 0x3f;
			contbit = (d[6] >> 6) & 1;

			for (j = 0; j < 8; j++) {
				if (alpha_pos < (int)sizeof(msg->alpha_data) - 1) {
					if (ch_bad[j]) {
						msg->alpha_data[alpha_pos++] = '?';
					} else {
						if (msg->alpha_code_count < (int)sizeof(msg->alpha_codes))
							msg->alpha_codes[msg->alpha_code_count++] = ch[j];
						c = decode_alpha(ch[j]);
						if (c != '\0')
							append_decoded_char(msg->alpha_data, &alpha_pos, (int)sizeof(msg->alpha_data), c);
						else if (ch[j] == 0x3e)
							msg->alpha_fill++;
						else
							append_decoded_utf8(msg->alpha_data, &alpha_pos, (int)sizeof(msg->alpha_data), ch[j]);
					}
				}
			}
		}

		/* Update prev_contbit: only trust contbit from a clean block.
		 * If block had BCH failures, d[6] is 0 so contbit is garbage
		 * (will be 0, causing natural loop exit). */
		prev_contbit = block_ok ? contbit : 0;
	}

	msg->alpha_data[alpha_pos] = '\0';
	msg->data_blocks = i;

	/* Track why the loop exited with contbit still set */
	if (contbit && !alpha_broke_early) {
		/* Hit MAX_ADB with contbit still set — message truncated */
		LOGP(DGOLAY, LOGL_NOTICE, "Alpha message truncated at %d blocks (%d chars), transmitter sent more data.\n",
			i, alpha_pos);
	}

	return contbit && alpha_broke_early;
}

/* Read the same blocks as numeric. Their errors are counted by
 * gsc_read_alpha(), which reads all of them. */
static void gsc_read_numeric(const uint8_t *bits, int *pos, int total_bits, gsc_rx_msg_t *msg)
{
	const int bch_block_bits = 120;
	uint16_t bch_cw[8];
	uint8_t d[8], contbit = 1;
	int i, rc, shifted = 0;
	char c;
	int numeric_pos = 0;
	int prev_contbit = 1; /* first block is trusted (address/type confirmed data) */

	for (i = 0; contbit && i < MAX_NDB; i++) {
		int k, j;
		int bch_bad[8] = {0}; /* per-codeword failure flags */

		if (*pos + 1 + bch_block_bits > total_bits) {
			break;
		}

		/* Skip 1-bit inverted comma */
		*pos += 1;

		/* De-interleave 120 bits into 8 BCH codewords */
		deinterleave_bch(bits, pos, bch_cw);

		/* Decode each BCH codeword */
		int block_ok = 1;
		for (k = 0; k < 8; k++) {
			rc = decode_bch(bch_cw[k], &d[k]);
			if (rc < 0) {
				LOGP(DGOLAY, LOGL_DEBUG, "Numeric block %d: BCH[%d] decode failed.\n", i, k);
				d[k] = 0;
				block_ok = 0;
				bch_bad[k] = 1;
			}
		}

		/* If block has failures and previous block didn't confirm
		 * continuation, stop - can't trust this data. */
		if (!block_ok && !prev_contbit) {
			LOGP(DGOLAY, LOGL_DEBUG, "Numeric block %d: BCH failures and no prior continuation, stopping.\n", i);
			break;
		}

		/* Unpack 7 data words into 12 four-bit nibbles */
		{
			uint8_t nib[12];
			/* Which nibbles are tainted by failed BCH codewords:
			 * nib[0]  <- d[0]        nib[6]  <- d[3]
			 * nib[1]  <- d[0],d[1]   nib[7]  <- d[4]
			 * nib[2]  <- d[1]         nib[8]  <- d[4],d[5]
			 * nib[3]  <- d[1],d[2]   nib[9]  <- d[5]
			 * nib[4]  <- d[2]         nib[10] <- d[5],d[6]
			 * nib[5]  <- d[2],d[3]   nib[11] <- d[6]       */
			int nib_bad[12];
			nib_bad[0]  = bch_bad[0];
			nib_bad[1]  = bch_bad[0] || bch_bad[1];
			nib_bad[2]  = bch_bad[1];
			nib_bad[3]  = bch_bad[1] || bch_bad[2];
			nib_bad[4]  = bch_bad[2];
			nib_bad[5]  = bch_bad[2] || bch_bad[3];
			nib_bad[6]  = bch_bad[3];
			nib_bad[7]  = bch_bad[4];
			nib_bad[8]  = bch_bad[4] || bch_bad[5];
			nib_bad[9]  = bch_bad[5];
			nib_bad[10] = bch_bad[5] || bch_bad[6];
			nib_bad[11] = bch_bad[6];

			nib[0]  = d[0] & 0xf;
			nib[1]  = ((d[0] >> 4) | (d[1] << 3)) & 0xf;
			nib[2]  = (d[1] >> 1) & 0xf;
			nib[3]  = ((d[1] >> 5) | (d[2] << 2)) & 0xf;
			nib[4]  = (d[2] >> 2) & 0xf;
			nib[5]  = ((d[2] >> 6) | (d[3] << 1)) & 0xf;
			nib[6]  = (d[3] >> 3) & 0xf;
			nib[7]  = d[4] & 0xf;
			nib[8]  = ((d[4] >> 4) | (d[5] << 3)) & 0xf;
			nib[9]  = (d[5] >> 1) & 0xf;
			nib[10] = ((d[5] >> 5) | (d[6] << 2)) & 0xf;
			nib[11] = (d[6] >> 2) & 0xf;
			contbit = (d[6] >> 6) & 1;

			for (j = 0; j < 12; j++) {
				/* Store raw nibble for scoring */
				if (msg->numeric_nibble_count < (int)sizeof(msg->numeric_nibbles))
					msg->numeric_nibbles[msg->numeric_nibble_count++] = nib[j];

				if (nib_bad[j]) {
					if (numeric_pos < (int)sizeof(msg->numeric_data) - 1)
						msg->numeric_data[numeric_pos++] = '?';
				} else {
					c = decode_numeric(nib[j], &shifted);
					if (c != '\0')
						append_decoded_char(msg->numeric_data, &numeric_pos, (int)sizeof(msg->numeric_data), c);
					else if (c == '\0' && nib[j] == 0x0a)
						msg->numeric_fill++;
				}
			}
		}

		/* Update prev_contbit: only trust contbit from a clean block. */
		prev_contbit = block_ok ? contbit : 0;
	}

	msg->numeric_data[numeric_pos] = '\0';
}

static int decode_batch_pass(gsc_t *gsc, gsc_rx_msg_t *msg, int force)
{
	const uint8_t *bits = gsc->rx_bit;
	int pos = 0;
	int total_bits = gsc->rx_bit_num;

	/* Protocol constants (matching encoder's hardcoded values) */
	const int comma_len = 28;		/* comma sequence length */
	const int dup_bits = 46;		/* duplicate-transmitted Golay codeword (23 x 2) */
	const int bch_block_bits = 120;		/* interleaved BCH block (15 x 8) */

	uint32_t codeword;
	uint16_t decoded_value;
	int rc, i;

	/* Preamble index (from DSP layer) */
	int preamble_idx = -1;

	/* Address decoding variables */
	uint16_t w1_value, w2_value;
	int w1_inverted, w2_inverted;
	uint8_t function;
	int g1, g0, a2, a1, a0;
	int g1g0;
	char idx;
	int remaining;
	enum gsc_msg_type detected_type;

	memset(msg, 0, sizeof(*msg));

	LOGP(DGOLAY, LOGL_DEBUG, "Decoding batch: %d bits in buffer.\n", total_bits);

	/* ================================================================
	 * Stage 1: PREAMBLE
	 *
	 * The preamble index is already known from the DSP layer's
	 * confirmation phase. The rx_bit[] buffer starts from the first
	 * post-confirmation bit (remaining preamble + start code + data).
	 * Skip directly to the start code scan.
	 * ================================================================ */

	msg->preamble_index = gsc->rx_preamble_index;
	preamble_idx = gsc->rx_preamble_index;
	/* Also of the further messages of a batch */
	msg->polarity_inverted = gsc->rx_polarity_inverted;
	gsc->rx_batch_out_count = 0;

	/* Non-battery-saver (S2.5): no coded preamble and no start code, the
	 * first address follows the 1,1,0,0 pattern, and any number of
	 * consecutive calls after it. The DSP layer starts the buffer with the
	 * last bits of the pattern: the comma and address are searched for in
	 * the first GSC_NBS_ADDRESS_SCAN bit offsets. */
	if (gsc->rx_nbs_locked) {
		int scan;

		for (scan = 0; scan < GSC_NBS_ADDRESS_SCAN; scan++) {
			gsc_rx_msg_t probe;

			if (scan + comma_len + dup_bits + 1 + dup_bits > total_bits)
				return -1;
			if (gsc_decode_tone_address(bits + scan, -1, &probe) == 0)
				break;
		}
		if (scan == GSC_NBS_ADDRESS_SCAN) {
			LOGP(DGOLAY, LOGL_NOTICE, "NBS: no address after the 1,1,0,0 pattern.\n");
			return -1;
		}

		LOGP(DGOLAY, LOGL_DEBUG, "NBS: first address at bit %d.\n", scan);
		pos = scan;
		goto address;
	}

	/* ================================================================
	 * Stage 2: START CODE
	 *
	 * Scan for start code (713) in the buffer. The buffer contains
	 * remaining preamble codewords followed by the start code.
	 * Scan from position 0 to find it.
	 *
	 * Layout: 28 + 46 + 1 + 46 = 121 bits
	 * ================================================================ */

	if (total_bits < 28 + 46) {
		return -1;
	}

	/* Scan for start code with a ±46 bit window around the expected
	 * position. The IDLE scanner's sliding window may match at any
	 * offset within the dup codeword, shifting the entire rx_bit[]
	 * buffer. Scanning handles this alignment variation. */
	{
		int sc_found = 0;
		int scan_end = total_bits - 28 - 46;
		int scan_pos;

		/* Limit scan to first 800 bits — start code should be there */
		if (scan_end > 800)
			scan_end = 800;

		for (scan_pos = 0; scan_pos <= scan_end; scan_pos++) {
			int try_pos = scan_pos + comma_len;
			if (try_pos + dup_bits > total_bits)
				break;

			codeword = read_dup_golay(bits, &try_pos);
			rc = decode_golay(codeword, &decoded_value);
			if (rc >= 0 && decoded_value == start_code) {
				LOGP(DGOLAY, LOGL_DEBUG, "Start code found at scan_pos=%d try_pos=%d total=%d\n",
					scan_pos, try_pos, total_bits);
				pos = try_pos; /* past the dup Golay */
				sc_found = 1;
				if (rc > 0)
					msg->error_count += rc;
				break;
			}
		}

		if (!sc_found)
			return -1;
	}

	/* Skip 1-bit inverted comma */
	pos += 1;

	/* Read and verify complement codeword (~start_code) */
	codeword = read_dup_golay(bits, &pos);
	rc = decode_golay(codeword ^ 0x7fffff, &decoded_value);
	if (rc < 0) {
		LOGP(DGOLAY, LOGL_NOTICE, "Start code: complement Golay decode failed.\n");
		msg->error_count++;
	} else if (decoded_value != start_code) {
		LOGP(DGOLAY, LOGL_NOTICE, "Start code: complement decoded to %u, expected %u.\n",
			decoded_value, (unsigned)start_code);
		msg->error_count++;
	}

	LOGP(DGOLAY, LOGL_DEBUG, "Start code verified (value %u).\n", (unsigned)start_code);

	/* ================================================================
	 * Stage 3: ADDRESS
	 *
	 * Encoder: golay = calc_golay(word1)
	 *          if (function & 0x2) golay ^= 0x7fffff
	 *          queue_comma(gsc, 28, golay & 1)
	 *          queue_dup(gsc, golay, 23)
	 *          golay = calc_golay(word2)
	 *          if (function & 0x1) golay ^= 0x7fffff
	 *          queue_bit(gsc, (golay & 1) ^ 1)
	 *          queue_dup(gsc, golay, 23)
	 *
	 * Layout: 28 + 46 + 1 + 46 = 121 bits
	 *
	 * Inversion detection: try decode_golay on raw codeword; if the
	 * decoded value is in word1s[], W1 is NOT inverted. Otherwise
	 * try decode_golay on (codeword ^ 0x7FFFFF).
	 * ================================================================ */

address:
	if (pos + comma_len + dup_bits + 1 + dup_bits > total_bits) {
		return -1;
	}

	/* Skip 28-bit comma */
	pos += comma_len;

	/* --- Decode W1 with inversion detection --- */
	codeword = read_dup_golay(bits, &pos);
	w1_inverted = 0;

	rc = decode_golay(codeword, &decoded_value);
	if (rc == 0) {
		/* Check if decoded value is a valid W1 (in word1s[] table) */
		int found = 0;
		for (i = 0; i < 50; i++) {
			if (decoded_value == word1s[i]) {
				found = 1;
				break;
			}
		}
		if (found) {
			w1_value = decoded_value;
		} else {
			/* Decoded OK but not in table -- must be inverted */
			rc = decode_golay(codeword ^ 0x7fffff, &decoded_value);
			if (rc == 0) {
				w1_value = decoded_value;
				w1_inverted = 1;
			} else {
				LOGP(DGOLAY, LOGL_NOTICE, "W1: normal not in table, complement decode failed.\n");
				return -1;
			}
		}
	} else {
		/* Normal decode failed -- try complement */
		rc = decode_golay(codeword ^ 0x7fffff, &decoded_value);
		if (rc == 0) {
			w1_value = decoded_value;
			w1_inverted = 1;
		} else {
			LOGP(DGOLAY, LOGL_NOTICE, "W1: both normal and complement decode failed.\n");
			return -1;
		}
	}

	LOGP(DGOLAY, LOGL_DEBUG, "W1 decoded: %u (inverted=%d).\n", w1_value, w1_inverted);

	/* Reverse-map W1 -> G1, G0 (needed before W2 decode for range validation) */
	rc = reverse_word1(w1_value, &g1, &g0);
	if (rc < 0) {
		LOGP(DGOLAY, LOGL_NOTICE, "Address: W1 value %u not in word1s table.\n", w1_value);
		return -1;
	}
	g1g0 = g1 * 10 + g0;

	/* Skip 1-bit inverted comma */
	pos += 1;

	/* --- Decode W2 with inversion and range detection ---
	 *
	 * Two things must be resolved:
	 *
	 * 1) Inversion: the encoder XORs the Golay codeword with 0x7FFFFF
	 *    when function bit 0 is set. Both the normal and complement
	 *    Golay decodes succeed (complement of a valid codeword is valid),
	 *    so we can't tell from Golay alone.
	 *
	 * 2) High/low range: reverse_word1() always returns g1g0 in the
	 *    low range (0-49). If the actual g1g0 is 50-99, the same W1
	 *    value is used (word1s[g1g0-50]). The W2 encoding differs by
	 *    a +50 offset for high range.
	 *
	 * Range detection: the encoder computes b1b0 = (ap1*10 + ap0) / 2,
	 * which is always 0-49 (max input 99 / 2 = 49). For low range,
	 * W2 % 100 = b1b0 (0-49). For high range, W2 % 100 = b1b0 + 50
	 * (50-99). So W2 % 100 deterministically identifies the range.
	 *
	 * We try both Golay polarities (normal/complement) and use the
	 * W2 value's low two digits to select the correct range. */
	codeword = read_dup_golay(bits, &pos);
	w2_inverted = 0;

	{
		uint16_t w2_try[2] = { 0, 0 };	/* [0]=normal, [1]=complement */
		int golay_ok[2] = { 0, 0 };
		int best_inv = -1;
		int ta2, ta1, ta0;
		int inv, det_range;

		rc = decode_golay(codeword, &decoded_value);
		if (rc == 0) { w2_try[0] = decoded_value; golay_ok[0] = 1; }

		rc = decode_golay(codeword ^ 0x7fffff, &decoded_value);
		if (rc == 0) { w2_try[1] = decoded_value; golay_ok[1] = 1; }

		/* Try both Golay polarities, determine range from W2 value */
		for (inv = 0; inv < 2; inv++) {
			if (!golay_ok[inv])
				continue;
			/* W2 % 100 >= 50 means high range (g1g0 + 50) */
			det_range = (w2_try[inv] % 100 >= 50) ? 1 : 0;
			if (reverse_word2(w2_try[inv], g1g0 + det_range * 50, &ta2, &ta1, &ta0) == 0) {
				if (best_inv < 0) {
					best_inv = inv;
					a2 = ta2; a1 = ta1; a0 = ta0;
					if (det_range) {
						g1g0 += 50;
						g1 = g1g0 / 10;
						g0 = g1g0 % 10;
					}
				}
				LOGP(DGOLAY, LOGL_DEBUG, "W2 candidate: value=%u inv=%d g1g0=%d -> A2=%d A1=%d A0=%d.\n",
					w2_try[inv], inv, g1g0 + (best_inv < 0 ? det_range * 50 : 0), ta2, ta1, ta0);
			}
		}

		if (best_inv < 0) {
			LOGP(DGOLAY, LOGL_NOTICE, "W2: no valid address from any combination.\n");
			return -1;
		}

		w2_value = w2_try[best_inv];
		w2_inverted = best_inv;
	}

	LOGP(DGOLAY, LOGL_DEBUG, "W2 decoded: %u (inverted=%d, g1g0=%d).\n", w2_value, w2_inverted, g1g0);

	/* Function variable from inversion pattern:
	 *   bit 1 = W1 inverted, bit 0 = W2 inverted */
	function = (w1_inverted ? 0x2 : 0) | (w2_inverted ? 0x1 : 0);

	idx = gsc_index_digit(preamble_idx, g0);

	/* Detect message type by examining what follows the address.
	 *
	 * The three message types produce distinct bitstream signatures:
	 *   Voice:  28-bit comma + Golay pair (activation_code = 2563) = 121 bits
	 *   Data:   1-bit inverted comma + 120 interleaved BCH bits   = 121 bits
	 *   Tone:   nothing, the next address, start code or preamble
	 *           follows (some encoders send a comma of up to 968 bits)
	 *
	 * Strategy: peek ahead for activation code to detect voice,
	 * then probe the first BCH block to detect data. Anything else
	 * after the address is tone-only.
	 *
	 * If there aren't enough remaining bits to distinguish the type
	 * (minimum 121 for any post-address content), we cannot determine
	 * the message type yet - return -1 so the caller can buffer more
	 * bits and retry. */
	remaining = total_bits - pos;

	/* Type detection strategy:
	 *
	 * The periodic decode fires every 46 bits, so we wait until the
	 * 121 bits after the address are in (return -1 unless force=1).
	 * Then probe the first BCH block: if all 8 codewords decode and
	 * the checksum matches, it's data (~1/128 false positive rate).
	 * Otherwise it is tone-only. */
	if (remaining < 1 + bch_block_bits) {
		if (!force) {
			LOGP(DGOLAY, LOGL_DEBUG, "Not enough post-address bits to determine type (%d remaining), need more data.\n", remaining);
			return -1;
		}
		LOGP(DGOLAY, LOGL_NOTICE, "Forced decode: only %d post-address bits, cannot determine message type.\n", remaining);
		detected_type = TYPE_TONE;
	} else {
		detected_type = TYPE_TONE;

		/* Check for voice: peek for activation code after 28-bit comma */
		if (remaining >= comma_len + dup_bits + 1 + dup_bits) {
			int peek_pos = pos + comma_len;
			uint32_t peek_cw = read_dup_golay(bits, &peek_pos);
			uint16_t peek_val;
			if (decode_golay(peek_cw, &peek_val) == 0 && peek_val == activation_code)
				detected_type = TYPE_VOICE;
		}

		/* If not voice, distinguish data blocks from tone-only.
		 *
		 * Probe the first BCH block: skip 1-bit inverted comma,
		 * de-interleave 120 bits, decode all 8 BCH codewords, and
		 * verify the checksum. A valid checksum is strong evidence
		 * of a data block. */
		if (detected_type != TYPE_VOICE) {
			int data_detected = 0;

			if (remaining >= 1 + bch_block_bits) {
				/* Probe the first BCH block without advancing pos */
				int probe_pos = pos + 1; /* skip 1-bit inverted comma */
				uint16_t probe_bch[8];
				uint8_t probe_d[8];
				uint8_t probe_cksum;
				int probe_ok = 1;
				int pk;

				deinterleave_bch(bits, &probe_pos, probe_bch);
				for (pk = 0; pk < 8; pk++) {
					if (decode_bch(probe_bch[pk], &probe_d[pk]) < 0) {
						probe_ok = 0;
						break;
					}
				}

				if (probe_ok) {
					probe_cksum = 0;
					for (pk = 0; pk < 7; pk++)
						probe_cksum += calc_bch(probe_d[pk]);
					probe_cksum &= 0x7f;

					if (probe_cksum == probe_d[7]) {
						data_detected = 1;

						/* Distinguish alpha from numeric.
						 *
						 * Both use identical BCH encoding, so the
						 * checksum can't tell them apart. The only
						 * difference is data packing:
						 *   Alpha:   8 six-bit chars from 7 data words
						 *   Numeric: 12 four-bit nibbles from 7 data words
						 *
						 * Strategy: unpack the probe block both ways
						 * and count fill characters. The encoder pads
						 * unused slots with fill values:
						 *   Alpha fill:   0x3E (6-bit code)
						 *   Numeric fill:  0x0A (4-bit nibble)
						 *
						 * A block with trailing fill chars in one
						 * scheme but not the other is a strong signal.
						 * For full blocks (no fill), we default to
						 * alpha here - the final type decision is
						 * made by gsc_discriminate() after both
						 * decode stages run with content scoring. */
						{
							uint8_t a_ch[8], n_nib[12];
							int a_fill = 0, n_fill = 0;
							int nk;

							/* Alpha unpack (6-bit) */
							a_ch[0] = probe_d[0] & 0x3f;
							a_ch[1] = ((probe_d[0] >> 6) | (probe_d[1] << 1)) & 0x3f;
							a_ch[2] = ((probe_d[1] >> 5) | (probe_d[2] << 2)) & 0x3f;
							a_ch[3] = ((probe_d[2] >> 4) | (probe_d[3] << 3)) & 0x3f;
							a_ch[4] = ((probe_d[3] >> 3) | (probe_d[4] << 4)) & 0x3f;
							a_ch[5] = ((probe_d[4] >> 2) | (probe_d[5] << 5)) & 0x3f;
							a_ch[6] = (probe_d[5] >> 1) & 0x3f;
							a_ch[7] = probe_d[6] & 0x3f;

							/* Numeric unpack (4-bit) */
							n_nib[0]  = probe_d[0] & 0xf;
							n_nib[1]  = ((probe_d[0] >> 4) | (probe_d[1] << 3)) & 0xf;
							n_nib[2]  = (probe_d[1] >> 1) & 0xf;
							n_nib[3]  = ((probe_d[1] >> 5) | (probe_d[2] << 2)) & 0xf;
							n_nib[4]  = (probe_d[2] >> 2) & 0xf;
							n_nib[5]  = ((probe_d[2] >> 6) | (probe_d[3] << 1)) & 0xf;
							n_nib[6]  = (probe_d[3] >> 3) & 0xf;
							n_nib[7]  = probe_d[4] & 0xf;
							n_nib[8]  = ((probe_d[4] >> 4) | (probe_d[5] << 3)) & 0xf;
							n_nib[9]  = (probe_d[5] >> 1) & 0xf;
							n_nib[10] = ((probe_d[5] >> 5) | (probe_d[6] << 2)) & 0xf;
							n_nib[11] = (probe_d[6] >> 2) & 0xf;

							/* Count alpha fill chars (0x3E) */
							for (nk = 7; nk >= 0; nk--) {
								if (a_ch[nk] == 0x3e)
									a_fill++;
								else
									break;
							}

							/* Count numeric fill nibbles (0x0A) */
							for (nk = 11; nk >= 0; nk--) {
								if (n_nib[nk] == 0x0a)
									n_fill++;
								else
									break;
							}

							LOGP(DGOLAY, LOGL_DEBUG, "BCH probe type: alpha_fill=%d, numeric_fill=%d.\n",
								a_fill, n_fill);

							/* Decision logic:
							 * 1) If one has fill and the other doesn't,
							 *    the one with fill is the correct type.
							 * 2) If both have fill, prefer the one with
							 *    more fill (shorter message).
							 * 3) If neither has fill (full block), default
							 *    to alpha - gsc_discriminate() will make
							 *    the final type decision using content
							 *    scoring after both decode stages run. */
							if (n_fill > 0 && a_fill == 0) {
								detected_type = TYPE_NUMERIC;
							} else if (a_fill > 0 && n_fill == 0) {
								detected_type = TYPE_ALPHA;
							} else if (n_fill > a_fill) {
								detected_type = TYPE_NUMERIC;
							} else if (a_fill > n_fill) {
								detected_type = TYPE_ALPHA;
							} else {
								detected_type = TYPE_ALPHA;
							}
						}

						LOGP(DGOLAY, LOGL_DEBUG, "BCH probe: valid checksum, detected %s message.\n",
							detected_type == TYPE_NUMERIC ? "numeric" : "alpha");
					} else {
						LOGP(DGOLAY, LOGL_DEBUG, "BCH probe: checksum mismatch (0x%02x != 0x%02x).\n",
							probe_cksum, probe_d[7]);
					}
				} else {
					LOGP(DGOLAY, LOGL_DEBUG, "BCH probe: decode failed, not a data block.\n");
				}
			}

			/* A first block that passed its checksum after a tone-only
			 * page: the next address, start code or preamble with a few
			 * bit errors (a duplicated word after the comma), or noise
			 * after the end of the transmission (the level fell). */
			if (data_detected) {
				double level;
				int split;

				if (gsc_after_address(bits, pos, total_bits, &level, &split)
				 && (split <= GSC_MAX_SPLIT_PAIRS || level < GSC_LOST_LEVEL)) {
					LOGP(DGOLAY, LOGL_INFO, "BCH probe: the block passed its checksum, but %s: not a data block.\n",
						(split <= GSC_MAX_SPLIT_PAIRS) ? "a word follows the comma" : "the signal ended");
					data_detected = 0;
				}
			}

			/* Neither the activation code nor a data block after the
			 * address: tone-only. A tone-only page is the address alone,
			 * the next address, start code or preamble may follow at once
			 * (S2.5; Motorola GSC manual, Figure 6-2). */
			if (!data_detected)
				detected_type = TYPE_TONE;
		}
	}

	/* The address: I G1 G0 A2 A1 A0, / and the address number 1-4 (function A-D).
	 * The message type is what was received, not a property of the address. */
	LOGP(DGOLAY, LOGL_DEBUG, "Address: idx=%c g1=%d g0=%d a2=%d a1=%d a0=%d func=%d w1=%u w2=%u w1_inv=%d w2_inv=%d\n",
		idx, g1, g0, a2, a1, a0, function, w1_value, w2_value, w1_inverted, w2_inverted);
	msg->address[0] = idx;
	msg->address[1] = '0' + g1;
	msg->address[2] = '0' + g0;
	msg->address[3] = '0' + a2;
	msg->address[4] = '0' + a1;
	msg->address[5] = '0' + a0;
	msg->address[6] = '/';
	msg->address[7] = '1' + function;
	msg->address[8] = '\0';

	msg->address_number = function + 1;
	msg->type = detected_type;

	/* ================================================================
	 * Stages 4 & 5: DUAL-DECODE DATA BLOCKS
	 *
	 * Both alpha and numeric decode stages run unconditionally when
	 * data is detected (TYPE_ALPHA or TYPE_NUMERIC from the BCH probe).
	 * Stage 4 populates msg->alpha_data[] and counts msg->alpha_fill.
	 * Stage 5 populates msg->numeric_data[], msg->numeric_nibbles[],
	 * msg->numeric_nibble_count, and counts msg->numeric_fill.
	 * The bitstream position is saved before Stage 4 and restored
	 * before Stage 5 so both decode the same data blocks.
	 * ================================================================ */

	if (detected_type == TYPE_ALPHA || detected_type == TYPE_NUMERIC) {
		int data_start_pos = pos; /* save position for numeric re-decode */
		int alpha_end_pos;        /* end of the data blocks, from the alpha pass */
		int alpha_need_bits = 0;   /* 1 = alpha loop broke due to insufficient bits */

		/* ============================================================
		 * Stage 4: ALPHA DATA BLOCKS
		 *
		 * Encoder per block:
		 *   queue_bit(gsc, (bch[0] & 1) ^ 1)   [1-bit inverted comma]
		 *   for (j=0; j<15; j++)
		 *     for (k=0; k<8; k++)
		 *       queue_bit(gsc, (bch[k] >> j) & 1)  [120 interleaved bits]
		 *
		 * Decoder: skip 1 bit, deinterleave 120 bits -> 8 BCH codewords,
		 * decode each, verify checksum, unpack 6-bit characters.
		 *
		 * Checksum: encoder computes checksum on the 15-bit encoded BCH
		 * codewords (bch[0]+...+bch[6]) & 0x7f, then BCH-encodes it.
		 * Decoder re-encodes decoded data with calc_bch() to reconstruct
		 * the 15-bit codewords for checksum verification.
		 * ============================================================ */
		alpha_need_bits = gsc_read_alpha(bits, &pos, total_bits, msg);

		/* The alpha pass follows the continue bits through all blocks
		 * (up to MAX_ADB); the numeric pass stops at MAX_NDB. The message
		 * ends where the alpha pass ended. */
		alpha_end_pos = pos;

		/* More blocks than a numeric message can have (MAX_NDB): this is
		 * definitively alpha. Skip the numeric stage entirely. */
		if (msg->data_blocks > MAX_NDB) {
			/* Wait for more data if alpha isn't done yet */
			if (alpha_need_bits && !force) {
				return -1;
			}

			msg->alpha_score = gsc_score_alpha(msg->alpha_codes, msg->alpha_code_count, msg->alpha_fill);
			msg->numeric_score = 0;
			msg->guess_winner = TYPE_ALPHA;
			msg->guess_uncertain = 0;
			msg->type = TYPE_ALPHA;
			strcpy(msg->data, msg->alpha_data);

			LOGP(DGOLAY, LOGL_INFO, "Discrimination: winner=alpha (message exceeds MAX_NDB blocks, must be alpha), score=%d.\n",
				msg->alpha_score);

			goto decode_done;
		}

		/* ============================================================
		 * Stage 5: NUMERIC DATA BLOCKS
		 *
		 * Same de-interleave and BCH decode as alpha, but 4-bit nibble
		 * packing instead of 6-bit character packing.
		 *
		 * Encoder packing (7 data words -> 12 nibbles):
		 *   bch[0] = (msg[0] | (msg[1] << 4)) & 0x7f
		 *   bch[1] = ((msg[1] >> 3) | (msg[2] << 1) | (msg[3] << 5)) & 0x7f
		 *   ...
		 *   bch[6] = (contbit << 6) | (msg[10] >> 2) | (msg[11] << 2)
		 *
		 * Re-reads from the same bitstream position as Stage 4.
		 * ============================================================ */
		pos = data_start_pos;
		gsc_read_numeric(bits, &pos, total_bits, msg);

		/* ---- Decide whether to wait for more data or proceed ----
		 *
		 * If alpha needs more bits, we should keep waiting — alpha
		 * supports up to MAX_ADB blocks (80 chars) and the message
		 * may genuinely be that long. The numeric stage hitting its
		 * MAX_NDB limit does NOT mean the message is complete — it
		 * just means numeric can't represent more.
		 *
		 * Wait if alpha needs more bits, unless forced.
		 * Only proceed immediately if alpha is complete (contbit=0
		 * or hit MAX_ADB).
		 */
		if (alpha_need_bits && !force) {
			return -1;
		}

		/* Continue after the last data block, not after the last
		 * block the numeric pass read */
		if (pos < alpha_end_pos)
			pos = alpha_end_pos;

		/* ============================================================
		 * Scoring and discrimination: score both interpretations and
		 * pick the winner using unified scoring (content + fill); over
		 * 2 blocks numeric must win clearly (gsc_discriminate()).
		 * ============================================================ */
		msg->alpha_score = gsc_score_alpha(msg->alpha_codes, msg->alpha_code_count, msg->alpha_fill);
		msg->numeric_score = gsc_score_numeric(msg->numeric_nibbles, msg->numeric_nibble_count, msg->numeric_fill);

		gsc_discriminate(msg);

		LOGP(DGOLAY, LOGL_INFO, "Discrimination: winner=%s, method=%s, alpha_score=%d, numeric_score=%d, uncertain=%d.\n",
			msg->guess_winner == TYPE_ALPHA ? "alpha" : "numeric",
			"unified-score",
			msg->alpha_score, msg->numeric_score, msg->guess_uncertain);
	}

	/* ================================================================
	 * Stage 6: ACTIVATION CODE (VOICE)
	 *
	 * Encoder: golay = calc_golay(activation_code)
	 *          queue_comma(gsc, 28, golay & 1)
	 *          queue_dup(gsc, golay, 23)
	 *          golay ^= 0x7fffff
	 *          queue_bit(gsc, (golay & 1) ^ 1)
	 *          queue_dup(gsc, golay, 23)
	 *
	 * Layout: 28 + 46 + 1 + 46 = 121 bits
	 * ================================================================ */

	if (detected_type == TYPE_VOICE) {
		if (pos + comma_len + dup_bits + 1 + dup_bits > total_bits) {
			LOGP(DGOLAY, LOGL_NOTICE, "Not enough bits for activation code.\n");
			msg->error_count++;
		} else {
			/* Skip 28-bit comma */
			pos += comma_len;

			/* Read and verify activation code (2563) */
			codeword = read_dup_golay(bits, &pos);
			rc = decode_golay(codeword, &decoded_value);
			if (rc < 0) {
				LOGP(DGOLAY, LOGL_NOTICE, "Activation code: Golay decode failed.\n");
				msg->error_count++;
			} else if (decoded_value != activation_code) {
				LOGP(DGOLAY, LOGL_NOTICE, "Activation code: expected %u, got %u.\n",
					(unsigned)activation_code, decoded_value);
				msg->error_count++;
			} else {
				LOGP(DGOLAY, LOGL_INFO, "Activation code verified (value %u).\n",
					(unsigned)activation_code);
			}

			/* Skip 1-bit inverted comma */
			pos += 1;

			/* Read and verify complement */
			codeword = read_dup_golay(bits, &pos);
			rc = decode_golay(codeword ^ 0x7fffff, &decoded_value);
			if (rc < 0) {
				LOGP(DGOLAY, LOGL_NOTICE, "Activation code: complement decode failed.\n");
				msg->error_count++;
			} else if (decoded_value != activation_code) {
				LOGP(DGOLAY, LOGL_NOTICE, "Activation code: complement = %u, expected %u.\n",
					decoded_value, (unsigned)activation_code);
				msg->error_count++;
			}
			/* the 2 s alert time counts from here */
			msg->voice_ac_end = pos;
		}

		msg->type = TYPE_VOICE;
		LOGP(DGOLAY, LOGL_INFO, "Voice message detected for address '%s'.\n", msg->address);
	}

	/* ================================================================
	 * Stage 7: TONE-ONLY
	 *
	 * The address alone. A comma after it (as some encoders send it)
	 * is skipped as long as it lasts, up to 968 bits.
	 * ================================================================ */

	if (detected_type == TYPE_TONE) {
		int skip = gsc_tone_skip(bits, pos, total_bits, force);

		if (skip < 0)
			return -1;
		/* a comma after the address: a tone-only page as some encoders send it */
		if (skip == 0)
			msg->data_lost = gsc_tone_data_lost(bits, pos, total_bits);
		pos += skip;

		msg->type = TYPE_TONE;
		LOGP(DGOLAY, LOGL_INFO, "Tone-only message for address '%s'.\n", msg->address);
	}

	/* ================================================================
	 * Stage 8: BATCH MODE
	 *
	 * After decoding one address+message, check for additional
	 * address codewords in the bitstream. Batch mode transmissions
	 * (inverted preamble) pack multiple address/data pairs after a
	 * single preamble + start code. Extended batch inserts a second
	 * start code after the 16th address.
	 *
	 * The decoder handles all three formats (individual, batch,
	 * extended batch) regardless of the --batching CLI value.
	 *
	 * For each additional address decoded, output it as a separate
	 * gsc_rx_msg_t via golay_msg_receive().
	 * ================================================================ */

decode_done:
	msg->decode_ok = 1;

	LOGP(DGOLAY, LOGL_INFO, "Batch decode complete: address='%s' type=%s data='%s' errors=%d.\n",
		msg->address,
		msg->type == TYPE_VOICE ? "voice" :
		msg->type == TYPE_ALPHA ? "alpha" :
		msg->type == TYPE_NUMERIC ? "numeric" : "tone",
		log_escape(msg->data), msg->error_count);

	/* --- Batch continuation: peek ahead for more addresses ---
	 *
	 * The further messages are collected in gsc->rx_batch_out[] and only
	 * returned once the batch has ended (something that is no address or
	 * start code follows), or when forced; the caller reports them after
	 * the first message, in the order received. Unless forced, running out
	 * of bits returns -1, so the caller buffers more and decodes again: a
	 * batch is not cut at the end of what has been received so far, and
	 * nothing is reported twice. */
	{
		gsc_rx_msg_t *batch_out = gsc->rx_batch_out;
		int batch_out_count = 0;
		int batch_count = 1; /* first message already decoded above */
		int batch_pos = pos;

		while (batch_count < 32) {
			int saved_pos = batch_pos;
			uint32_t peek_cw;
			uint16_t peek_val;
			int peek_rc;
			int is_w1 = 0;
			int is_start_code = 0;
			int is_preamble = 0;

			/* Need at least comma(28) + dup Golay(46) = 74 bits
			 * to peek at the next codeword */
			if (batch_pos + comma_len + dup_bits > total_bits) {
				if (!force)
					return -1;
				LOGP(DGOLAY, LOGL_DEBUG, "Batch: not enough bits for continuation check (%d remaining).\n",
					total_bits - batch_pos);
				break;
			}

			/* Skip 28-bit comma, read dup Golay codeword */
			batch_pos += comma_len;
			peek_cw = read_dup_golay(bits, &batch_pos);

			/* Try to decode the codeword (normal polarity) */
			peek_rc = decode_golay(peek_cw, &peek_val);
			if (peek_rc == 0) {
				/* Check if it's a valid W1 (another address) */
				for (i = 0; i < 50; i++) {
					if (peek_val == word1s[i]) {
						is_w1 = 1;
						break;
					}
				}

				/* Check if it's the start code (extended batch continuation) */
				if (!is_w1 && peek_val == start_code)
					is_start_code = 1;

				/* Check if it's a preamble value (new transmission) */
				if (!is_w1 && !is_start_code) {
					for (i = 0; i < 10; i++) {
						if (peek_val == preamble_values[i]) {
							is_preamble = 1;
							break;
						}
					}
				}
			}

			/* Also try inverted decode for W1 (function bit 1 set) */
			if (!is_w1 && !is_start_code && !is_preamble) {
				peek_rc = decode_golay(peek_cw ^ 0x7fffff, &peek_val);
				if (peek_rc == 0) {
					for (i = 0; i < 50; i++) {
						if (peek_val == word1s[i]) {
							is_w1 = 1;
							break;
						}
					}
				}
			}

			if (is_preamble) {
				/* New transmission starting - stop batch decode */
				LOGP(DGOLAY, LOGL_DEBUG, "Batch: preamble detected after message %d, new transmission.\n",
					batch_count);
				break;
			}

			if (is_start_code) {
				/* Extended batch continuation: second start code.
				 * Skip the 1-bit inverted comma + complement codeword
				 * (same layout as the first start code's complement). */
				LOGP(DGOLAY, LOGL_INFO, "Batch: extended batch start code after message %d.\n",
					batch_count);

				if (batch_pos + 1 + dup_bits > total_bits) {
					if (!force)
						return -1;
					LOGP(DGOLAY, LOGL_NOTICE, "Batch: not enough bits for extended start code complement.\n");
					break;
				}

				/* Skip 1-bit inverted comma */
				batch_pos += 1;

				/* Skip complement codeword (46 bits) */
				batch_pos += dup_bits;

				/* Loop back to check for the next address */
				continue;
			}

			if (!is_w1) {
				/* Not a valid W1, start code, or preamble - end of batch */
				LOGP(DGOLAY, LOGL_DEBUG, "Batch: no valid continuation after message %d, end of batch.\n",
					batch_count);
				break;
			}

			/* --- Valid W1 found: decode the next address+message ---
			 *
			 * We've already consumed the comma and W1 dup Golay.
			 * Now we need to decode the full address (W1 already read,
			 * need W2) and then the message data, same as Stages 3-7.
			 *
			 * Re-decode W1 properly with inversion detection since
			 * the peek above was simplified. */

			LOGP(DGOLAY, LOGL_INFO, "Batch: additional address %d found, decoding.\n",
				batch_count + 1);

			{
				gsc_rx_msg_t batch_msg;
				int bm_w1_inverted, bm_w2_inverted;
				uint16_t bm_w1_value;
				uint8_t bm_function;
				int bm_g1, bm_g0, bm_a2, bm_a1, bm_a0;
				int bm_g1g0;
				char bm_idx;
				int bm_remaining;
				enum gsc_msg_type bm_detected_type;

				memset(&batch_msg, 0, sizeof(batch_msg));
				batch_msg.preamble_index = preamble_idx;

				/* --- Re-decode W1 with full inversion detection ---
				 * Re-read from saved_pos + comma to get the raw codeword again */
				{
					int w1_pos = saved_pos + comma_len;
					uint32_t w1_cw = read_dup_golay(bits, &w1_pos);

					bm_w1_inverted = 0;
					peek_rc = decode_golay(w1_cw, &peek_val);
					if (peek_rc == 0) {
						int found = 0;
						for (i = 0; i < 50; i++) {
							if (peek_val == word1s[i]) {
								found = 1;
								break;
							}
						}
						if (found) {
							bm_w1_value = peek_val;
						} else {
							peek_rc = decode_golay(w1_cw ^ 0x7fffff, &peek_val);
							if (peek_rc == 0) {
								bm_w1_value = peek_val;
								bm_w1_inverted = 1;
							} else {
								LOGP(DGOLAY, LOGL_NOTICE, "Batch W1: re-decode failed.\n");
								break;
							}
						}
					} else {
						peek_rc = decode_golay(w1_cw ^ 0x7fffff, &peek_val);
						if (peek_rc == 0) {
							bm_w1_value = peek_val;
							bm_w1_inverted = 1;
						} else {
							LOGP(DGOLAY, LOGL_NOTICE, "Batch W1: both decodes failed.\n");
							break;
						}
					}
				}

				/* Reverse-map W1 -> G1, G0 */
				if (reverse_word1(bm_w1_value, &bm_g1, &bm_g0) < 0) {
					LOGP(DGOLAY, LOGL_NOTICE, "Batch: W1 value %u not in word1s table.\n", bm_w1_value);
					break;
				}
				bm_g1g0 = bm_g1 * 10 + bm_g0;

				/* Skip 1-bit inverted comma between W1 and W2 */
				if (batch_pos + 1 + dup_bits > total_bits) {
					if (!force)
						return -1;
					break;
				}
				batch_pos += 1;

				/* --- Decode W2 with inversion and range detection --- */
				{
					uint32_t w2_cw = read_dup_golay(bits, &batch_pos);
					uint16_t w2_try[2] = { 0, 0 };
					int golay_ok[2] = { 0, 0 };
					int best_inv = -1;
					int ta2, ta1, ta0;
					int inv, det_range;

					peek_rc = decode_golay(w2_cw, &peek_val);
					if (peek_rc == 0) { w2_try[0] = peek_val; golay_ok[0] = 1; }

					peek_rc = decode_golay(w2_cw ^ 0x7fffff, &peek_val);
					if (peek_rc == 0) { w2_try[1] = peek_val; golay_ok[1] = 1; }

					for (inv = 0; inv < 2; inv++) {
						if (!golay_ok[inv])
							continue;
						/* W2 % 100 >= 50 means high range */
						det_range = (w2_try[inv] % 100 >= 50) ? 1 : 0;
						if (reverse_word2(w2_try[inv], bm_g1g0 + det_range * 50, &ta2, &ta1, &ta0) == 0) {
							if (best_inv < 0) {
								best_inv = inv;
								bm_a2 = ta2; bm_a1 = ta1; bm_a0 = ta0;
								if (det_range) {
									bm_g1g0 += 50;
									bm_g1 = bm_g1g0 / 10;
									bm_g0 = bm_g1g0 % 10;
								}
							}
						}
					}

					if (best_inv < 0) {
						LOGP(DGOLAY, LOGL_NOTICE, "Batch W2: no valid address from any combination.\n");
						break;
					}

					bm_w2_inverted = best_inv;
				}

				/* Function from inversion pattern */
				bm_function = (bm_w1_inverted ? 0x2 : 0) | (bm_w2_inverted ? 0x1 : 0);

				/* Index digit */
				bm_idx = gsc_index_digit(preamble_idx, bm_g0);

				/* --- Type detection (same logic as Stage 3-7) --- */
				bm_remaining = total_bits - batch_pos;

				if (bm_remaining < 1 + bch_block_bits) {
					if (!force)
						return -1;
					bm_detected_type = TYPE_TONE;
				} else {
					bm_detected_type = TYPE_TONE;

					/* Check for voice: peek for activation code */
					if (bm_remaining >= comma_len + dup_bits + 1 + dup_bits) {
						int vpeek_pos = batch_pos + comma_len;
						uint32_t vpeek_cw = read_dup_golay(bits, &vpeek_pos);
						uint16_t vpeek_val;
						if (decode_golay(vpeek_cw, &vpeek_val) == 0 && vpeek_val == activation_code)
							bm_detected_type = TYPE_VOICE;
					}

					/* If not voice, probe BCH for data vs tone */
					if (bm_detected_type != TYPE_VOICE && bm_remaining >= 1 + bch_block_bits) {
						int probe_pos = batch_pos + 1;
						uint16_t probe_bch[8];
						uint8_t probe_d[8];
						uint8_t probe_cksum;
						int probe_ok = 1;
						int pk;

						deinterleave_bch(bits, &probe_pos, probe_bch);
						for (pk = 0; pk < 8; pk++) {
							if (decode_bch(probe_bch[pk], &probe_d[pk]) < 0) {
								probe_ok = 0;
								break;
							}
						}

						if (probe_ok) {
							probe_cksum = 0;
							for (pk = 0; pk < 7; pk++)
								probe_cksum += calc_bch(probe_d[pk]);
							probe_cksum &= 0x7f;

							if (probe_cksum == probe_d[7]) {
								/* Valid data block - distinguish alpha vs numeric */
								uint8_t a_ch[8];
								uint8_t n_nib[12];
								int a_fill = 0, n_fill = 0;
								int nk;

								a_ch[0] = probe_d[0] & 0x3f;
								a_ch[1] = ((probe_d[0] >> 6) | (probe_d[1] << 1)) & 0x3f;
								a_ch[2] = ((probe_d[1] >> 5) | (probe_d[2] << 2)) & 0x3f;
								a_ch[3] = ((probe_d[2] >> 4) | (probe_d[3] << 3)) & 0x3f;
								a_ch[4] = ((probe_d[3] >> 3) | (probe_d[4] << 4)) & 0x3f;
								a_ch[5] = ((probe_d[4] >> 2) | (probe_d[5] << 5)) & 0x3f;
								a_ch[6] = (probe_d[5] >> 1) & 0x3f;
								a_ch[7] = probe_d[6] & 0x3f;

								n_nib[0]  = probe_d[0] & 0xf;
								n_nib[1]  = ((probe_d[0] >> 4) | (probe_d[1] << 3)) & 0xf;
								n_nib[2]  = (probe_d[1] >> 1) & 0xf;
								n_nib[3]  = ((probe_d[1] >> 5) | (probe_d[2] << 2)) & 0xf;
								n_nib[4]  = (probe_d[2] >> 2) & 0xf;
								n_nib[5]  = ((probe_d[2] >> 6) | (probe_d[3] << 1)) & 0xf;
								n_nib[6]  = (probe_d[3] >> 3) & 0xf;
								n_nib[7]  = probe_d[4] & 0xf;
								n_nib[8]  = ((probe_d[4] >> 4) | (probe_d[5] << 3)) & 0xf;
								n_nib[9]  = (probe_d[5] >> 1) & 0xf;
								n_nib[10] = ((probe_d[5] >> 5) | (probe_d[6] << 2)) & 0xf;
								n_nib[11] = (probe_d[6] >> 2) & 0xf;

								for (nk = 7; nk >= 0; nk--) {
									if (a_ch[nk] == 0x3e) a_fill++;
									else break;
								}
								for (nk = 11; nk >= 0; nk--) {
									if (n_nib[nk] == 0x0a) n_fill++;
									else break;
								}

								if (n_fill > 0 && a_fill == 0)
									bm_detected_type = TYPE_NUMERIC;
								else if (a_fill > 0 && n_fill == 0)
									bm_detected_type = TYPE_ALPHA;
								else if (n_fill > a_fill)
									bm_detected_type = TYPE_NUMERIC;
								else if (a_fill > n_fill)
									bm_detected_type = TYPE_ALPHA;
								else
									bm_detected_type = TYPE_ALPHA;
							}
						}
					}
				}

				/* as decode_batch_pass(): a first block that passed its
				 * checksum after a tone-only address (a word follows the
				 * comma, or the signal ended) is no data block */
				if (bm_detected_type == TYPE_ALPHA || bm_detected_type == TYPE_NUMERIC) {
					double level;
					int split;

					if (gsc_after_address(bits, batch_pos, total_bits, &level, &split)
					 && (split <= GSC_MAX_SPLIT_PAIRS || level < GSC_LOST_LEVEL)) {
						LOGP(DGOLAY, LOGL_INFO, "Batch: the block passed its checksum, but %s: not a data block.\n",
							(split <= GSC_MAX_SPLIT_PAIRS) ? "a word follows the comma" : "the signal ended");
						bm_detected_type = TYPE_TONE;
					}
				}

				/* The address: 6 digits, / and the address number 1-4 */
				batch_msg.address[0] = bm_idx;
				batch_msg.address[1] = '0' + bm_g1;
				batch_msg.address[2] = '0' + bm_g0;
				batch_msg.address[3] = '0' + bm_a2;
				batch_msg.address[4] = '0' + bm_a1;
				batch_msg.address[5] = '0' + bm_a0;
				batch_msg.address[6] = '/';
				batch_msg.address[7] = '1' + bm_function;
				batch_msg.address[8] = '\0';
				batch_msg.address_number = bm_function + 1;
				batch_msg.type = bm_detected_type;

				LOGP(DGOLAY, LOGL_INFO, "Batch address %d: '%s' (function %d, type %s).\n",
					batch_count + 1, batch_msg.address, bm_function,
					bm_detected_type == TYPE_VOICE ? "voice" :
					bm_detected_type == TYPE_ALPHA ? "alpha" :
					bm_detected_type == TYPE_NUMERIC ? "numeric" : "tone");

				/* --- Decode data for this address (Stages 4-7 equivalent) --- */

				if (bm_detected_type == TYPE_ALPHA || bm_detected_type == TYPE_NUMERIC) {
					int numeric_pos = batch_pos;

					if (gsc_read_alpha(bits, &batch_pos, total_bits, &batch_msg) && !force)
						return -1;
					gsc_read_numeric(bits, &numeric_pos, total_bits, &batch_msg);

					/* Score and discriminate */
					batch_msg.alpha_score = gsc_score_alpha(batch_msg.alpha_codes, batch_msg.alpha_code_count, batch_msg.alpha_fill);
					batch_msg.numeric_score = gsc_score_numeric(batch_msg.numeric_nibbles, batch_msg.numeric_nibble_count, batch_msg.numeric_fill);
					gsc_discriminate(&batch_msg);
				}

				/* Voice: decode activation code */
				if (bm_detected_type == TYPE_VOICE) {
					if (batch_pos + comma_len + dup_bits + 1 + dup_bits > total_bits && !force)
						return -1;
					if (batch_pos + comma_len + dup_bits + 1 + dup_bits <= total_bits) {
						batch_pos += comma_len;
						codeword = read_dup_golay(bits, &batch_pos);
						rc = decode_golay(codeword, &decoded_value);
						if (rc < 0 || decoded_value != activation_code)
							batch_msg.error_count++;
						batch_pos += 1; /* skip inverted comma */
						codeword = read_dup_golay(bits, &batch_pos);
						/* skip complement verification for brevity */
					}
					batch_msg.type = TYPE_VOICE;
				}

				/* Tone-only: the address alone, a comma after it is skipped
				 * as long as it lasts (up to 968 bits) */
				if (bm_detected_type == TYPE_TONE) {
					int skip = gsc_tone_skip(bits, batch_pos, total_bits, force);

					if (skip < 0)
						return -1;
					/* a comma after the address: a tone-only page as some encoders send it */
					if (skip == 0)
						batch_msg.data_lost = gsc_tone_data_lost(bits, batch_pos, total_bits);
					batch_pos += skip;
					batch_msg.type = TYPE_TONE;
				}

				batch_msg.decode_ok = 1;
				batch_msg.polarity_inverted = msg->polarity_inverted;

				LOGP(DGOLAY, LOGL_INFO, "Batch message %d: address='%s' type=%s errors=%d.\n",
					batch_count + 1, batch_msg.address,
					batch_msg.type == TYPE_VOICE ? "voice" :
					batch_msg.type == TYPE_ALPHA ? "alpha" :
					batch_msg.type == TYPE_NUMERIC ? "numeric" : "tone",
					batch_msg.error_count);

				batch_out[batch_out_count++] = batch_msg;
				batch_count++;
			}
		}

		/* The batch has ended: its further messages are returned */
		gsc->rx_batch_out_count = batch_out_count;

		if (batch_count > 1) {
			LOGP(DGOLAY, LOGL_INFO, "Batch decode: %d total messages decoded.\n", batch_count);
		}
	}

	return 0;
}

#pragma pop_macro("LOGP")

/* Dump the TX bit buffer to the log, formatted for readability.
 * Groups bits into rows of 46 (one duplicated Golay codeword = 23 bits * 2)
 * so the protocol structure is visible. */
static void dump_bitstream(gsc_t *gsc, const char *label)
{
	int i, row;
	char line[128];
	int pos;

	LOGP(DGOLAY, LOGL_DEBUG, "=== TX bitstream dump: %s (%d bits) ===\n", label, gsc->bit_num);

	row = 0;
	pos = 0;
	for (i = 0; i < gsc->bit_num; i++) {
		line[pos++] = '0' + gsc->bit[i];
		if (pos == 46 || i == gsc->bit_num - 1) {
			line[pos] = '\0';
			LOGP(DGOLAY, LOGL_INFO, "  [%4d] %s\n", row * 46, line);
			pos = 0;
			row++;
		}
	}

	LOGP(DGOLAY, LOGL_DEBUG, "=== end bitstream dump ===\n");
}

static inline void queue_reset(gsc_t *gsc)
{
	gsc->bit_index = 0;
	gsc->bit_num = 0;
	gsc->bit_ac = 0;
	gsc->bit_overflow = 0;
}

static inline void queue_bit(gsc_t *gsc, int bit)
{
	if (gsc->bit_num == sizeof(gsc->bit))
		gsc->bit_overflow = 1;
	if (gsc->bit_overflow) {
		gsc->bit_num++;
		return;
	}
	gsc->bit[gsc->bit_num++] = bit;
}

static inline void queue_dup(gsc_t *gsc, uint32_t data, int len)
{
	int i;

	for (i = 0; i < len; i++) {
		queue_bit(gsc, (data >> i) & 1);
		queue_bit(gsc, (data >> i) & 1);
	}
}

static inline void queue_comma(gsc_t *gsc, int bits, uint8_t polarity)
{
	int i;

	for (i = 0; i < bits; i++) {
		queue_bit(gsc, polarity);
		polarity = !polarity;
	}
}

/* Forward declaration: queue_interleaved_tones is defined after queue_batch */
static int queue_interleaved_tones(gsc_t *gsc, int preamble_index, double polarity, int max_tones);

/* Non-battery-saver mode encoder (S2.5).
 *
 * Uses a simple 75 Hz square wave preamble (1,1,0,0 pattern) for >=1.25s
 * instead of coded preamble. No start code. Address pairs follow directly.
 * This is the original Golay format (pre-GSC, in service since 1973).
 * Higher throughput but no battery saving groups.
 *
 * Layout: [75 Hz preamble >= 752 bits] [address pair 121 bits] [data blocks...]
 */
static int queue_batch_nbs(gsc_t *gsc, const char *address, enum gsc_msg_type type, const char *message, double polarity)
{
	uint16_t word1, word2;
	int function;
	uint32_t golay;
	uint16_t bch[8];
	uint8_t msg[12], digit, shifted, contbit, checksum;
	int preamble;
	int i, j, k;
	int rc;

	queue_reset(gsc);

	if (!address || strlen(address) != 8) {
		LOGP(DGOLAY, LOGL_NOTICE, "Invalid functional address '%s' size. Only 6 digits, / and the address number are allowed.\n", address);
		return -EINVAL;
	}

	rc = encode_address(address, &preamble, &word1, &word2);
	if (rc < 0)
		return rc;

	function = address_function(address);
	if (function < 0) {
		LOGP(DGOLAY, LOGL_NOTICE, "Illegal address number in address '%s'.\n", address);
		return -EINVAL;
	}

	LOGP(DGOLAY, LOGL_INFO, "NBS mode: coding %s for functional address '%s'.\n",
		type == TYPE_ALPHA ? "alpha" :
		type == TYPE_NUMERIC ? "numeric" :
		type == TYPE_VOICE ? "voice" : "tone-only", address);

	/* S2.5: 75 Hz preamble = 1,1,0,0 pattern at the 300 bit/s word rate
	 * (Rep. 900-2 p13), i.e. 1,1,1,1,0,0,0,0 at 600 baud, for at least
	 * 1.25 s = 750 bits. Use 752 bits (94 x 8). Only after transmitter
	 * turn-on: "Following the simple 75 Hz preamble, any number of
	 * consecutive paging calls may be transmitted." */
	if (gsc->tx_keyed)
		LOGP(DGOLAY, LOGL_DEBUG, "Transmitter on: no NBS preamble.\n");
	else
		LOGP(DGOLAY, LOGL_DEBUG, "Encoding 75 Hz NBS preamble (752 bits).\n");
	for (i = 0; !gsc->tx_keyed && i < 94; i++) {
		queue_bit(gsc, 1);
		queue_bit(gsc, 1);
		queue_bit(gsc, 1);
		queue_bit(gsc, 1);
		queue_bit(gsc, 0);
		queue_bit(gsc, 0);
		queue_bit(gsc, 0);
		queue_bit(gsc, 0);
	}

	/* No start code in NBS mode - address follows directly */

	/* Encode address */
	LOGP(DGOLAY, LOGL_DEBUG, "Encoding address words '%d' and '%d'.\n", word1, word2);
	golay = calc_golay(word1);
	if (function & 0x2)
		golay ^= 0x7fffff;
	queue_comma(gsc, 28, golay & 1);
	queue_dup(gsc, golay, 23);
	golay = calc_golay(word2);
	if (function & 0x1)
		golay ^= 0x7fffff;
	queue_bit(gsc, (golay & 1) ^ 1);
	queue_dup(gsc, golay, 23);

	/* Encode message (same as queue_batch) */
	switch (type) {
	case TYPE_ALPHA:
		LOGP(DGOLAY, LOGL_DEBUG, "Encoding %d alphanumeric digits.\n", (int)strlen(message));
		for (i = 0; i == 0 || *message; i++) {
			if (i == MAX_ADB) {
				LOGP(DGOLAY, LOGL_NOTICE, "Message overflows %d characters, cropping.\n", MAX_ADB * 8);
				break;
			}
			for (j = 0; *message && j < 8; j++)
				msg[j] = encode_alpha(&message);
			while (j < 8)
				msg[j++] = 0x3e;
			bch[0] = calc_bch((msg[0] | (msg[1] << 6)) & 0x7f);
			bch[1] = calc_bch(((msg[1] >> 1) | (msg[2] << 5)) & 0x7f);
			bch[2] = calc_bch(((msg[2] >> 2) | (msg[3] << 4)) & 0x7f);
			bch[3] = calc_bch(((msg[3] >> 3) | (msg[4] << 3)) & 0x7f);
			bch[4] = calc_bch(((msg[4] >> 4) | (msg[5] << 2)) & 0x7f);
			bch[5] = calc_bch(((msg[5] >> 5) | (msg[6] << 1)) & 0x7f);
			contbit = (*message && i + 1 < MAX_ADB) ? 1 : 0;
			bch[6] = calc_bch((contbit << 6) | msg[7]);
			checksum = bch[0] + bch[1] + bch[2] + bch[3] + bch[4] + bch[5] + bch[6];
			bch[7] = calc_bch(checksum & 0x7f);
			queue_bit(gsc, (bch[0] & 1) ^ 1);
			for (j = 0; j < 15; j++)
				for (k = 0; k < 8; k++)
					queue_bit(gsc, (bch[k] >> j) & 1);
		}
		break;
	case TYPE_NUMERIC:
		LOGP(DGOLAY, LOGL_DEBUG, "Encoding %d numeric digits.\n", (int)strlen(message));
		shifted = 0;
		for (i = 0; i == 0 || *message; i++) {
			if (i == MAX_NDB) {
				LOGP(DGOLAY, LOGL_NOTICE, "Message overflows %d characters, cropping.\n", MAX_NDB * 12);
				break;
			}
			for (j = 0; *message && j < 12; j++) {
				if (shifted) {
					digit = shifted & 0xf;
					shifted = 0;
				} else
					digit = encode_numeric(*message);
				if (digit > 0xf) {
					shifted = digit;
					msg[j] = digit >> 4;
				} else {
					msg[j] = digit;
					message++;
				}
			}
			while (j < 12)
				msg[j++] = 0xa;
			bch[0] = calc_bch((msg[0] | (msg[1] << 4)) & 0x7f);
			bch[1] = calc_bch(((msg[1] >> 3) | (msg[2] << 1) | (msg[3] << 5)) & 0x7f);
			bch[2] = calc_bch(((msg[3] >> 2) | (msg[4] << 2) | (msg[5] << 6)) & 0x7f);
			bch[3] = calc_bch(((msg[5] >> 1) | (msg[6] << 3)) & 0x7f);
			bch[4] = calc_bch((msg[7] | (msg[8] << 4)) & 0x7f);
			bch[5] = calc_bch(((msg[8] >> 3) | (msg[9] << 1) | (msg[10] << 5)) & 0x7f);
			contbit = (*message && i + 1 < MAX_NDB) ? 1 : 0;
			bch[6] = calc_bch((contbit << 6) | (msg[10] >> 2) | (msg[11] << 2));
			checksum = bch[0] + bch[1] + bch[2] + bch[3] + bch[4] + bch[5] + bch[6];
			bch[7] = calc_bch(checksum & 0x7f);
			queue_bit(gsc, (bch[0] & 1) ^ 1);
			for (j = 0; j < 15; j++)
				for (k = 0; k < 8; k++)
					queue_bit(gsc, (bch[k] >> j) & 1);
		}
		break;
	case TYPE_VOICE:
		memcpy(gsc->wave_tx_filename, message, MIN(sizeof(gsc->wave_tx_filename) - 1, strlen(message) + 1));
		gsc->bit_ac = gsc->bit_num;
		LOGP(DGOLAY, LOGL_DEBUG, "Encoding activation code.\n");
		golay = calc_golay(activation_code);
		queue_comma(gsc, 28, golay & 1);
		queue_dup(gsc, golay, 23);
		golay ^= 0x7fffff;
		queue_bit(gsc, (golay & 1) ^ 1);
		queue_dup(gsc, golay, 23);
		{
			double msg_polarity = (polarity != 0.0) ? polarity : gsc->fsk_polarity;
			queue_interleaved_tones(gsc, preamble, msg_polarity, 8);
		}
		break;
	default:
		/* Tone-only: the address alone (S2.5: "only the pager addresses
		 * need to be transmitted for tone only paging") */
		LOGP(DGOLAY, LOGL_DEBUG, "Tone-only: address only.\n");
		break;
	}

	if (gsc->bit_overflow) {
		LOGP(DGOLAY, LOGL_ERROR, "NBS bit stream (%d bits) overflows buffer (%d bits).\n", gsc->bit_num, (int)sizeof(gsc->bit));
		return -EOVERFLOW;
	}

	if (gsc->protocol_dump)
		dump_bitstream(gsc, address);

	return 0;
}

static int queue_batch(gsc_t *gsc, const char *address, enum gsc_msg_type type, const char *message, double polarity)
{
	int preamble;
	uint16_t word1, word2;
	int function;
	uint32_t golay;
	uint16_t bch[8];
	uint8_t msg[12], digit, shifted, contbit, checksum;
	int i, j, k;
	int rc;

	queue_reset(gsc);

	/* check address length */
	if (!address || strlen(address) != 8) {
		LOGP(DGOLAY, LOGL_NOTICE, "Invalid functional address '%s' size. Only 6 digits, / and the address number are allowed.\n", address);
		return -EINVAL;
	}

	/* calculate address */
	rc = encode_address(address, &preamble, &word1, &word2);
	if (rc < 0)
		return rc;

	/* function of the address number */
	function = address_function(address);
	if (function < 0) {
		LOGP(DGOLAY, LOGL_NOTICE, "Illegal address number in address '%s'.\n", address);
		return -EINVAL;
	}

	switch (type) {
	case TYPE_ALPHA:
	case TYPE_NUMERIC:
		LOGP(DGOLAY, LOGL_INFO, "Coding text message for functional address '%s' and message '%s'.\n", address, message);
		break;
	case TYPE_VOICE:
		LOGP(DGOLAY, LOGL_INFO, "Coding voice message for functional address %s with wave file '%s'.\n", address, message);
		break;
	default:
		LOGP(DGOLAY, LOGL_INFO, "Coding tone only message for functional address %s.\n", address);
	}

	/* encode preamble and store */
	LOGP(DGOLAY, LOGL_DEBUG, "Encoding preamble '%d'.\n", preamble);
	golay = calc_golay(preamble_values[preamble]);
	queue_comma(gsc, 28, golay & 1);
	for (i = 0; i < 18; i++) {
		queue_dup(gsc, golay, 23);
	}

	/* encode start code and store */
	LOGP(DGOLAY, LOGL_DEBUG, "Encoding start code.\n");
	golay = calc_golay(start_code);
	queue_comma(gsc, 28, golay & 1);
	queue_dup(gsc, golay, 23);
	golay ^= 0x7fffff;
	queue_bit(gsc, (golay & 1) ^ 1);
	queue_dup(gsc, golay, 23);

	/* encode address and store */
	LOGP(DGOLAY, LOGL_DEBUG, "Encoding address words '%d' and '%d'.\n", word1, word2);
	golay = calc_golay(word1);
	if (function & 0x2)
		golay ^= 0x7fffff;
	queue_comma(gsc, 28, golay & 1);
	queue_dup(gsc, golay, 23);
	golay = calc_golay(word2);
	if (function & 0x1)
		golay ^= 0x7fffff;
	queue_bit(gsc, (golay & 1) ^ 1);
	queue_dup(gsc, golay, 23);

	/* encode message */
	switch (type) {
	case TYPE_ALPHA:
		LOGP(DGOLAY, LOGL_DEBUG, "Encoding %d alphanumeric digits.\n", (int)strlen(message));
		for (i = 0; i == 0 || *message; i++) {
			if (i == MAX_ADB) {
				LOGP(DGOLAY, LOGL_NOTICE, "Message overflows %d characters, cropping message.\n", MAX_ADB * 8);
				break;
			}
			for (j = 0; *message && j < 8; j++) {
				msg[j] = encode_alpha(&message);
			}
			/* fill empty characters with NULL */
			while (j < 8)
				msg[j++] = 0x3e;
			/* 8 characters + continue-bit */
			bch[0] = calc_bch((msg[0] | (msg[1] << 6)) & 0x7f);
			bch[1] = calc_bch(((msg[1] >> 1) | (msg[2] << 5)) & 0x7f);
			bch[2] = calc_bch(((msg[2] >> 2) | (msg[3] << 4)) & 0x7f);
			bch[3] = calc_bch(((msg[3] >> 3) | (msg[4] << 3)) & 0x7f);
			bch[4] = calc_bch(((msg[4] >> 4) | (msg[5] << 2)) & 0x7f);
			bch[5] = calc_bch(((msg[5] >> 5) | (msg[6] << 1)) & 0x7f);
			if (*message && i + 1 < MAX_ADB)
				contbit = 1;
			else
				contbit = 0;
			bch[6] = calc_bch((contbit << 6) | msg[7]);
			/* checksum */
			checksum = bch[0] + bch[1] + bch[2] + bch[3] + bch[4] + bch[5] + bch[6];
			bch[7] = calc_bch(checksum & 0x7f);
			/* store comma bit */
			queue_bit(gsc, (bch[0] & 1) ^ 1); // inverted first bit
			/* store interleaved bits */
			for (j = 0; j < 15; j++) {
				for (k = 0; k < 8; k++)
					queue_bit(gsc, (bch[k] >> j) & 1);
			}
		}
		break;
	case TYPE_NUMERIC:
		LOGP(DGOLAY, LOGL_DEBUG, "Encoding %d numeric digits.\n", (int)strlen(message));
		shifted = 0;
		for (i = 0; i == 0 || *message; i++) {
			if (i == MAX_NDB) {
				LOGP(DGOLAY, LOGL_NOTICE, "Message overflows %d characters, cropping message.\n", MAX_NDB * 12);
				break;
			}
			for (j = 0; *message && j < 12; j++) {
				/* get next digit or shifted digit */
				if (shifted) {
					digit = shifted & 0xf;
					shifted = 0;
				} else
					digit = encode_numeric(*message);
				/* if digit is extended, use the shifted code and later the digit itself */
				if (digit > 0xf) {
					shifted = digit;
					msg[j] = digit >> 4;
				} else {
					msg[j] = digit;
					message++;
				}
			}
			/* fill empty digits with NULL */
			while (j < 12)
				msg[j++] = 0xa;
			/* 8 digits + continue-bit */
			bch[0] = calc_bch((msg[0] | (msg[1] << 4)) & 0x7f);
			bch[1] = calc_bch(((msg[1] >> 3) | (msg[2] << 1) | (msg[3] << 5)) & 0x7f);
			bch[2] = calc_bch(((msg[3] >> 2) | (msg[4] << 2) | (msg[5] << 6)) & 0x7f);
			bch[3] = calc_bch(((msg[5] >> 1) | (msg[6] << 3)) & 0x7f);
			bch[4] = calc_bch((msg[7] | (msg[8] << 4)) & 0x7f);
			bch[5] = calc_bch(((msg[8] >> 3) | (msg[9] << 1) | (msg[10] << 5)) & 0x7f);
			if (*message && i + 1 < MAX_NDB)
				contbit = 1;
			else
				contbit = 0;
			bch[6] = calc_bch((contbit << 6) | (msg[10] >> 2) | (msg[11] << 2));
			/* checksum */
			checksum = bch[0] + bch[1] + bch[2] + bch[3] + bch[4] + bch[5] + bch[6];
			bch[7] = calc_bch(checksum & 0x7f);
			/* store comma bit */
			queue_bit(gsc, (bch[0] & 1) ^ 1); // inverted first bit
			/* store interleaved bits */
			for (j = 0; j < 15; j++) {
				for (k = 0; k < 8; k++)
					queue_bit(gsc, (bch[k] >> j) & 1);
			}
		}
		break;
	case TYPE_VOICE:
		/* store wave file name */
		memcpy(gsc->wave_tx_filename, message, MIN(sizeof(gsc->wave_tx_filename) - 1, strlen(message) + 1));
		/* store bit number for activation code. this is used to play the AC again after voice message. */
		gsc->bit_ac = gsc->bit_num;
		/* encode activation code and store */
		LOGP(DGOLAY, LOGL_DEBUG, "Encoding activation code.\n");
		golay = calc_golay(activation_code);
		queue_comma(gsc, 28, golay & 1);
		queue_dup(gsc, golay, 23);
		golay ^= 0x7fffff;
		queue_bit(gsc, (golay & 1) ^ 1);
		queue_dup(gsc, golay, 23);
		/* Interleave tone-only addresses during the alert period */
		{
			double msg_polarity = (polarity != 0.0) ? polarity : gsc->fsk_polarity;
			queue_interleaved_tones(gsc, preamble, msg_polarity, 8);
		}
		break;
	default:
		/* Tone-only: the address alone, the next transmission may follow
		 * at once (Motorola GSC manual, Figure 6-2, individual mode) */
		LOGP(DGOLAY, LOGL_DEBUG, "Tone-only: address only.\n");
		break;
	}

	/* check overflow */
	if (gsc->bit_overflow) {
		LOGP(DGOLAY, LOGL_ERROR, "Bit stream (%d bits) overflows bit buffer size (%d bits), please fix!\n", gsc->bit_num, (int)sizeof(gsc->bit));
		return -EOVERFLOW;
	}

	if (gsc->protocol_dump)
		dump_bitstream(gsc, address);

	return 0;
}

/* Called during voice page encoding, after activation code.
 * Interleaves up to max_tones tone-only addresses into the 1.92s alert period.
 * Only tone-only messages matching the voice message's preamble index AND polarity are eligible.
 * Each address pair (W1, W2) takes ~0.202s at 600 baud.
 * Returns the number of tone-only addresses interleaved. */
/* a message's polarity with 0.0 (the instance default) resolved, so a
 * default and an explicit page of the same polarity match */
static double msg_pol(gsc_t *gsc, double polarity)
{
	return (polarity != 0.0) ? polarity : gsc->fsk_polarity;
}

/* a tone-only page goes in a voice alert only once it waited
 * gsc->interleave_after seconds (a network under load), else it is sent
 * in its own transmission */
static int msg_overdue(gsc_t *gsc, const gsc_msg_t *msg)
{
	struct timespec now;
	double age;

	if (gsc->interleave_after <= 0.0)
		return 1;
	osmo_clock_gettime(CLOCK_MONOTONIC, &now);
	age = (double)(now.tv_sec - msg->enqueue_time.tv_sec)
	    + (double)(now.tv_nsec - msg->enqueue_time.tv_nsec) / 1e9;
	return age >= gsc->interleave_after;
}

static int queue_interleaved_tones(gsc_t *gsc, int preamble_index, double polarity, int max_tones)
{
	gsc_msg_t **msgp, *msg;
	int preamble;
	uint16_t word1, word2;
	int function;
	uint32_t golay;
	int rc;
	int count = 0;

	/* Walk priority queue first - priority tone-only messages interleaved before normal ones */
	msgp = &gsc->priority_list;
	while (*msgp && count < max_tones) {
		msg = *msgp;
		if (msg->type == TYPE_TONE
		    && msg->preamble_index == preamble_index
		    && msg_pol(gsc, msg->polarity) == msg_pol(gsc, polarity)
		    && msg_overdue(gsc, msg)) {
			/* Dequeue from priority list */
			*msgp = msg->next;
			gsc->priority_count--;

			/* Encode address */
			rc = encode_address(msg->address, &preamble, &word1, &word2);
			if (rc < 0) {
				LOGP(DGOLAY, LOGL_ERROR, "Failed to encode interleaved tone address '%s', skipping.\n", msg->address);
				free_msg(msg);
				continue;
			}

			/* Function of the address number */
			function = address_function(msg->address);
			if (function < 0) {
				LOGP(DGOLAY, LOGL_NOTICE, "Illegal address number in interleaved tone address '%s'.\n", msg->address);
				free_msg(msg);
				continue;
			}

			LOGP(DGOLAY, LOGL_DEBUG, "Interleaving tone-only address %d: '%s'.\n", count + 1, msg->address);

			/* Encode W1: comma + dup Golay codeword */
			golay = calc_golay(word1);
			if (function & 0x2)
				golay ^= 0x7fffff;
			queue_comma(gsc, 28, golay & 1);
			queue_dup(gsc, golay, 23);

			/* Encode W2: inverted first bit + dup Golay codeword */
			golay = calc_golay(word2);
			if (function & 0x1)
				golay ^= 0x7fffff;
			queue_bit(gsc, (golay & 1) ^ 1);
			queue_dup(gsc, golay, 23);

			pages_sent(&msg->page);
			free_msg(msg);
			count++;
		} else {
			msgp = &(*msgp)->next;
		}
	}

	/* Walk normal queue */
	msgp = &gsc->msg_list;
	while (*msgp && count < max_tones) {
		msg = *msgp;
		if (msg->type == TYPE_TONE
		    && msg->preamble_index == preamble_index
		    && msg_pol(gsc, msg->polarity) == msg_pol(gsc, polarity)
		    && msg_overdue(gsc, msg)) {
			/* Dequeue from normal list */
			*msgp = msg->next;
			gsc->normal_count--;

			/* Encode address */
			rc = encode_address(msg->address, &preamble, &word1, &word2);
			if (rc < 0) {
				LOGP(DGOLAY, LOGL_ERROR, "Failed to encode interleaved tone address '%s', skipping.\n", msg->address);
				free_msg(msg);
				continue;
			}

			/* Function of the address number */
			function = address_function(msg->address);
			if (function < 0) {
				LOGP(DGOLAY, LOGL_NOTICE, "Illegal address number in interleaved tone address '%s'.\n", msg->address);
				free_msg(msg);
				continue;
			}

			LOGP(DGOLAY, LOGL_DEBUG, "Interleaving tone-only address %d: '%s'.\n", count + 1, msg->address);

			/* Encode W1: comma + dup Golay codeword */
			golay = calc_golay(word1);
			if (function & 0x2)
				golay ^= 0x7fffff;
			queue_comma(gsc, 28, golay & 1);
			queue_dup(gsc, golay, 23);

			/* Encode W2: inverted first bit + dup Golay codeword */
			golay = calc_golay(word2);
			if (function & 0x1)
				golay ^= 0x7fffff;
			queue_bit(gsc, (golay & 1) ^ 1);
			queue_dup(gsc, golay, 23);

			pages_sent(&msg->page);
			free_msg(msg);
			count++;
		} else {
			msgp = &(*msgp)->next;
		}
	}

	if (count > 0)
		LOGP(DGOLAY, LOGL_INFO, "Interleaved %d tone-only address(es) during voice page (preamble_index=%d).\n", count, preamble_index);

	return count;
}


/* Encode a group of messages sharing the same preamble index as a single batch.
 * Uses inverted preamble (XOR 0x7FFFFF) to distinguish from individual mode.
 * msgs is a linked list of messages to encode; count is the number of messages.
 * Messages that do not fit the bit buffer are not encoded: *rest is set to
 * the first of them (the list from there on), for the caller to queue again.
 * Returns the number of messages encoded, -EOVERFLOW if not even the first
 * one fits. */
static int queue_batch_group(gsc_t *gsc, gsc_msg_t *msgs, int count, gsc_msg_t **rest)
{
	int preamble;
	uint16_t word1, word2;
	int function;
	uint32_t golay;
	uint16_t bch[8];
	uint8_t msg[12], digit, shifted, contbit, checksum;
	int i, j, k;
	int rc;
	int msg_index;
	int slots_used;
	int message_start;
	gsc_msg_t *cur;

	queue_reset(gsc);
	*rest = NULL;

	if (!msgs || count <= 0)
		return -EINVAL;

	/* Get preamble index from first message */
	preamble = msgs->preamble_index;

	/* Encode INVERTED preamble: XOR each 23-bit codeword with 0x7FFFFF */
	LOGP(DGOLAY, LOGL_DEBUG, "Encoding inverted preamble '%d' for batch of %d messages.\n", preamble, count);
	golay = calc_golay(preamble_values[preamble]) ^ 0x7fffff;
	queue_comma(gsc, 28, golay & 1);
	for (i = 0; i < 18; i++) {
		queue_dup(gsc, golay, 23);
	}

	/* Encode start code (same pattern as queue_batch) */
	LOGP(DGOLAY, LOGL_DEBUG, "Encoding start code.\n");
	golay = calc_golay(start_code);
	queue_comma(gsc, 28, golay & 1);
	queue_dup(gsc, golay, 23);
	golay ^= 0x7fffff;
	queue_bit(gsc, (golay & 1) ^ 1);
	queue_dup(gsc, golay, 23);

	/* Encode each message in the batch.
	 *
	 * Batch slots are blocks of 121 bits: an address, a data block, a repeated
	 * start code or a fill comma (S2.1, S2.6: a data block has the length of an
	 * address block and takes its place in the batch). A batch holds 16 slots
	 * after its start code. A message started in it runs on to its end (S2.1).
	 * Normal: the next address starts a new batch with a preamble (S2.2).
	 * Extended: it extends the batch with the start code, without a new
	 * preamble (Motorola GSC manual, Figure 6-2, extended batch mode). */
	msg_index = 0;
	slots_used = 0;
	for (cur = msgs; cur != NULL; cur = cur->next) {
		int mark, mark_slots;

		/* Defensive: skip voice messages (should never be in a batch group) */
		if (cur->type == TYPE_VOICE) {
			LOGP(DGOLAY, LOGL_NOTICE, "Skipping voice message '%s' in batch group (voice is always individual).\n", cur->address);
			continue;
		}

		/* where this message starts, to take it back if it does not fit */
		mark = gsc->bit_num;
		mark_slots = slots_used;

		/* Normal batch: after its 16 slots the rest starts a new batch with
		 * a preamble (Rep. 900-2 S2.2, p10) */
		if (slots_used >= 16 && gsc->batching_mode != BATCHING_EXTENDED) {
			*rest = cur;
			LOGP(DGOLAY, LOGL_INFO, "Batch of 16 slots full at message %d/%d, the rest goes in a new batch.\n",
			     msg_index + 1, count);
			break;
		}

		/* Extended batch: the start code follows the 16 slots of the batch
		 * (Motorola GSC manual, Figure 6-2) */
		if (slots_used >= 16) {
			slots_used = 0;
			LOGP(DGOLAY, LOGL_DEBUG, "Encoding repeated start code for extended batch.\n");
			golay = calc_golay(start_code);
			queue_comma(gsc, 28, golay & 1);
			queue_dup(gsc, golay, 23);
			golay ^= 0x7fffff;
			queue_bit(gsc, (golay & 1) ^ 1);
			queue_dup(gsc, golay, 23);
		}

		/* Encode address */
		rc = encode_address(cur->address, &preamble, &word1, &word2);
		if (rc < 0) {
			LOGP(DGOLAY, LOGL_ERROR, "Failed to encode address '%s' in batch, skipping.\n", cur->address);
			continue;
		}

		/* Function of the address number */
		function = address_function(cur->address);
		if (function < 0) {
			LOGP(DGOLAY, LOGL_NOTICE, "Illegal address number in batch address '%s'.\n", cur->address);
			continue;
		}

		LOGP(DGOLAY, LOGL_DEBUG, "Encoding batch address %d/%d: '%s' type=%d.\n", msg_index + 1, count, cur->address, cur->type);
		message_start = gsc->bit_num;

		/* Encode address W1/W2 with function bits (same as queue_batch) */
		golay = calc_golay(word1);
		if (function & 0x2)
			golay ^= 0x7fffff;
		queue_comma(gsc, 28, golay & 1);
		queue_dup(gsc, golay, 23);
		golay = calc_golay(word2);
		if (function & 0x1)
			golay ^= 0x7fffff;
		queue_bit(gsc, (golay & 1) ^ 1);
		queue_dup(gsc, golay, 23);

		/* Encode data based on message type (same as queue_batch) */
		switch (cur->type) {
		case TYPE_ALPHA:
		{
			const char *message = cur->data;
			LOGP(DGOLAY, LOGL_DEBUG, "Encoding %d alphanumeric digits.\n", (int)strlen(message));
			for (i = 0; i == 0 || *message; i++) {
				if (i == MAX_ADB) {
					LOGP(DGOLAY, LOGL_NOTICE, "Message overflows %d characters, cropping message.\n", MAX_ADB * 8);
					break;
				}
				for (j = 0; *message && j < 8; j++) {
					msg[j] = encode_alpha(&message);
				}
				while (j < 8)
					msg[j++] = 0x3e;
				bch[0] = calc_bch((msg[0] | (msg[1] << 6)) & 0x7f);
				bch[1] = calc_bch(((msg[1] >> 1) | (msg[2] << 5)) & 0x7f);
				bch[2] = calc_bch(((msg[2] >> 2) | (msg[3] << 4)) & 0x7f);
				bch[3] = calc_bch(((msg[3] >> 3) | (msg[4] << 3)) & 0x7f);
				bch[4] = calc_bch(((msg[4] >> 4) | (msg[5] << 2)) & 0x7f);
				bch[5] = calc_bch(((msg[5] >> 5) | (msg[6] << 1)) & 0x7f);
				if (*message && i + 1 < MAX_ADB)
					contbit = 1;
				else
					contbit = 0;
				bch[6] = calc_bch((contbit << 6) | msg[7]);
				checksum = bch[0] + bch[1] + bch[2] + bch[3] + bch[4] + bch[5] + bch[6];
				bch[7] = calc_bch(checksum & 0x7f);
				queue_bit(gsc, (bch[0] & 1) ^ 1);
				for (j = 0; j < 15; j++) {
					for (k = 0; k < 8; k++)
						queue_bit(gsc, (bch[k] >> j) & 1);
				}
			}
			break;
		}
		case TYPE_NUMERIC:
		{
			const char *message = cur->data;
			LOGP(DGOLAY, LOGL_DEBUG, "Encoding %d numeric digits.\n", (int)strlen(message));
			shifted = 0;
			for (i = 0; i == 0 || *message; i++) {
				if (i == MAX_NDB) {
					LOGP(DGOLAY, LOGL_NOTICE, "Message overflows %d characters, cropping message.\n", MAX_NDB * 12);
					break;
				}
				for (j = 0; *message && j < 12; j++) {
					if (shifted) {
						digit = shifted & 0xf;
						shifted = 0;
					} else
						digit = encode_numeric(*message);
					if (digit > 0xf) {
						shifted = digit;
						msg[j] = digit >> 4;
					} else {
						msg[j] = digit;
						message++;
					}
				}
				while (j < 12)
					msg[j++] = 0xa;
				bch[0] = calc_bch((msg[0] | (msg[1] << 4)) & 0x7f);
				bch[1] = calc_bch(((msg[1] >> 3) | (msg[2] << 1) | (msg[3] << 5)) & 0x7f);
				bch[2] = calc_bch(((msg[3] >> 2) | (msg[4] << 2) | (msg[5] << 6)) & 0x7f);
				bch[3] = calc_bch(((msg[5] >> 1) | (msg[6] << 3)) & 0x7f);
				bch[4] = calc_bch((msg[7] | (msg[8] << 4)) & 0x7f);
				bch[5] = calc_bch(((msg[8] >> 3) | (msg[9] << 1) | (msg[10] << 5)) & 0x7f);
				if (*message && i + 1 < MAX_NDB)
					contbit = 1;
				else
					contbit = 0;
				bch[6] = calc_bch((contbit << 6) | (msg[10] >> 2) | (msg[11] << 2));
				checksum = bch[0] + bch[1] + bch[2] + bch[3] + bch[4] + bch[5] + bch[6];
				bch[7] = calc_bch(checksum & 0x7f);
				queue_bit(gsc, (bch[0] & 1) ^ 1);
				for (j = 0; j < 15; j++) {
					for (k = 0; k < 8; k++)
						queue_bit(gsc, (bch[k] >> j) & 1);
				}
			}
			break;
		}
		default:
			/* Tone-only: the address alone, the next address follows at once
			 * (S2.5; Motorola GSC manual, Figure 6-2) */
			break;
		}

		slots_used += (gsc->bit_num - message_start) / 121;

		/* The message and the comma fill of the batch after it must fit
		 * the buffer, else it is taken back and stays queued with the
		 * messages after it, for the next batch */
		if (gsc->bit_overflow
		 || gsc->bit_num + ((slots_used < 16) ? (16 - slots_used) * 121 : 0) > (int)sizeof(gsc->bit)) {
			if (msg_index == 0) {
				LOGP(DGOLAY, LOGL_ERROR, "Batch bitstream (%d bits) overflows buffer (%d bits) with its first message.\n",
				     gsc->bit_num, (int)sizeof(gsc->bit));
				return -EOVERFLOW;
			}
			gsc->bit_num = mark;
			gsc->bit_overflow = 0;
			slots_used = mark_slots;
			*rest = cur;
			LOGP(DGOLAY, LOGL_INFO, "Batch full at message %d/%d, the rest stays queued for the next batch.\n",
			     msg_index + 1, count);
			break;
		}
		msg_index++;
	}

	/* Per S2.1: "Unfilled batches should be filled out with comma."
	 * Each slot is 121 bits. Pad the remaining slots of the last batch
	 * up to 16 with comma. */
	{
		int pad_slots = 16 - slots_used;
		if (pad_slots > 0) {
			LOGP(DGOLAY, LOGL_DEBUG, "Padding %d unfilled batch slots with comma (%d bits each).\n",
				pad_slots, 121);
			for (i = 0; i < pad_slots; i++)
				/* the comma goes on alternating from the bit
				 * before (no doubled bit at a slot edge) */
				queue_comma(gsc, 121, (gsc->bit_num > 0 && gsc->bit_num <= (int)sizeof(gsc->bit)) ? !gsc->bit[gsc->bit_num - 1] : 1);
		}
	}

	LOGP(DGOLAY, LOGL_INFO, "Batch encoded: %d messages, preamble_index=%d, %d bits.\n", msg_index, preamble, gsc->bit_num);
	if (gsc->protocol_dump)
		dump_bitstream(gsc, "batch");
	return msg_index;
}

/* get next bit
 *
 * if there is no message, return -1, so that the transmitter is turned off.
 *
 * if there is a message, return next bit to be transmitted.
 *
 * if there is a message in the queue, encode message and return its first bit.
 *
 * if there is a voice message, return 2 at the end, to tell the DSP to send voice.
 */
/* Put messages taken for a batch but not sent back at the front of their
 * queues, in their order, keeping their enqueue time */
static void scheduler_requeue_front(gsc_t *gsc, gsc_msg_t *list)
{
	gsc_msg_t *prio = NULL, **prio_tail = &prio;
	gsc_msg_t *norm = NULL, **norm_tail = &norm;
	gsc_msg_t *next;

	for (; list; list = next) {
		next = list->next;
		list->next = NULL;
		if (list->priority == 1) {
			*prio_tail = list;
			prio_tail = &list->next;
			gsc->priority_count++;
		} else {
			*norm_tail = list;
			norm_tail = &list->next;
			gsc->normal_count++;
		}
	}
	if (prio) {
		*prio_tail = gsc->priority_list;
		gsc->priority_list = prio;
	}
	if (norm) {
		*norm_tail = gsc->msg_list;
		gsc->msg_list = norm;
	}
}

int8_t get_bit(gsc_t *gsc)
{
	gsc_msg_t *msg;
	int rc;

	/* if currently transmiting message, send next bit */
	if (gsc->bit_num) {
		/* Transmission complete. */
		if (gsc->bit_index == gsc->bit_num) {
			/* on voice message... */
			if (gsc->bit_ac) {
				/* rewind to play the AC again after voice transmission:
				 * only the AC (comma, AC, bit, complement = 121 bits) as the
				 * turn-off word, not the tone-only addresses interleaved
				 * after it (Motorola GSC manual, Figure 6-1) */
				/* those addresses are inside the 2 s alert time */
				gsc->voice_alert_bits = gsc->bit_num - (gsc->bit_ac + 121);
				if (gsc->voice_alert_bits < 0)
					gsc->voice_alert_bits = 0;
				gsc->bit_index = gsc->bit_ac;
				gsc->bit_num = gsc->bit_ac + 121;
				gsc->bit_ac = 0;
				/* indicate voice message to DSP */
				return 2;
			}
			queue_reset(gsc);
			LOGP(DGOLAY, LOGL_INFO, "Batch TX complete: msgs=%d preamble_index=%d remaining=%d\n",
			     gsc->tx_msg_count, gsc->tx_preamble_index,
			     gsc->priority_count + gsc->normal_count);

			/* Refill scan queue if scanning */
			if (gsc->scan_from < gsc->scan_to)
				golay_scan_enqueue(gsc, &gsc->scan_from, gsc->scan_to, gsc->scan_type, 16);

			goto next_msg;
		}
		return gsc->bit[gsc->bit_index++];
	}

next_msg:
	/* Expire stale messages before selecting next batch */
	scheduler_expire(gsc);

	/* Use scheduler to get next message (or batch) */
	msg = scheduler_next_batch(gsc);

	/* no message pending, turn transmitter off */
	if (!msg) {
		gsc->tx_keyed = 0;
		return -1;
	}

	/* Count messages in the returned linked list */
	{
		gsc_msg_t *p;
		int count = 0;
		for (p = msg; p != NULL; p = p->next)
			count++;

		/* Set per-message TX polarity before encoding */
		dsp_set_tx_polarity(gsc, (msg->polarity != 0.0) ? msg->polarity : gsc->fsk_polarity);

		/* Record batch info for completion logging */
		gsc->tx_preamble_index = msg->preamble_index;

		if (count > 1 && gsc->batching_mode != BATCHING_OFF) {
			/* Multi-message batch: use batch group encoder */
			gsc_msg_t *rest;

			rc = queue_batch_group(gsc, msg, count, &rest);
			gsc->tx_msg_count = (rc >= 0) ? rc : count;
			if (rc >= 0)
				LOGP(DGOLAY, LOGL_INFO, "Transmitting batch of %d messages, preamble_index=%d.\n", rc, msg->preamble_index);
			/* Free the encoded messages, queue the rest again */
			while (msg && msg != rest) {
				gsc_msg_t *next = msg->next;
				if (rc >= 0)
					pages_sent(&msg->page);
				free_msg(msg);
				msg = next;
			}
			if (rest)
				scheduler_requeue_front(gsc, rest);
			if (rc < 0)
				goto next_msg;
		} else {
			/* Single message or batching off: use individual encoder */
			gsc->tx_msg_count = 1;
			if (gsc->nbs)
				rc = queue_batch_nbs(gsc, msg->address, msg->type, msg->data, msg->polarity);
			else
				rc = queue_batch(gsc, msg->address, msg->type, msg->data, msg->polarity);
			if (rc >= 0)
				LOGP(DGOLAY, LOGL_INFO, "Transmitting message to address '%s'%s.\n", msg->address, gsc->nbs ? " (NBS)" : "");
			/* Free all messages (defensive: free extras if any) */
			{
				gsc_msg_t *next;
				while (msg) {
					next = msg->next;
					if (rc >= 0)
						pages_sent(&msg->page);
					free_msg(msg);
					msg = next;
				}
			}
			if (rc < 0)
				goto next_msg;
		}
	}

	/* return first bit: the transmitter is on until no message is left */
	gsc->tx_keyed = 1;
	return gsc->bit[gsc->bit_index++];
}

/* Insert message into appropriate queue based on priority flag.
 * Computes and caches preamble_index, records enqueue_time,
 * logs message details, and starts hold-off timer if needed. */
void scheduler_enqueue(gsc_t *gsc, gsc_msg_t *msg)
{
	gsc_msg_t **msgp;

	/* Compute and cache preamble index: (I + G0) % 10
	 * where I = address[0], G0 = address[2] */
	msg->preamble_index = (msg->address[0] - '0' + msg->address[2] - '0') % 10;

	/* Record submission timestamp for expiry */
	osmo_clock_gettime(CLOCK_MONOTONIC,&msg->enqueue_time);

	/* Insert into appropriate queue (FIFO order - append to tail) */
	if (msg->priority == 1) {
		msgp = &gsc->priority_list;
		while (*msgp)
			msgp = &(*msgp)->next;
		*msgp = msg;
		msg->next = NULL;
		gsc->priority_count++;
	} else {
		msgp = &gsc->msg_list;
		while (*msgp)
			msgp = &(*msgp)->next;
		*msgp = msg;
		msg->next = NULL;
		gsc->normal_count++;
	}

	pages_add(&msg->page, msg);
	LOGP(DGOLAY, LOGL_INFO, "Scheduler: enqueued '%s' type=%d priority=%d preamble_index=%d queue_depth=%d\n",
	     msg->address, msg->type, msg->priority, msg->preamble_index,
	     gsc->priority_count + gsc->normal_count);

	/* Start hold-off timer if batching is enabled, hold-off is not
	 * already running, and the transmitter is idle (no bits being
	 * transmitted, i.e., bit_index >= bit_num). */
	if (gsc->batching_mode != BATCHING_OFF
	    && !gsc->holdoff_active
	    && gsc->bit_index >= gsc->bit_num) {
		osmo_clock_gettime(CLOCK_MONOTONIC,&gsc->holdoff_start);
		gsc->holdoff_active = 1;
		LOGP(DGOLAY, LOGL_DEBUG, "Scheduler: hold-off timer started (%d ms).\n", gsc->holdoff_ms);
	}
}

/* Remove expired messages from both queues.
 * Messages older than gsc->expiry_seconds are removed and freed.
 * Priority message expiry is logged at ERROR level; normal at NOTICE. */
void scheduler_expire(gsc_t *gsc)
{
	gsc_msg_t **msgp, *msg;
	struct timespec now;
	long age;

	osmo_clock_gettime(CLOCK_MONOTONIC,&now);

	/* Walk priority queue */
	msgp = &gsc->priority_list;
	while (*msgp) {
		msg = *msgp;
		age = now.tv_sec - msg->enqueue_time.tv_sec;
		if (age >= gsc->expiry_seconds) {
			*msgp = msg->next;
			gsc->priority_count--;
			LOGP(DGOLAY, LOGL_ERROR, "Scheduler: priority message '%s' expired (age %ld seconds).\n",
			     msg->address, age);
			free_msg(msg);
		} else {
			msgp = &(*msgp)->next;
		}
	}

	/* Walk normal queue */
	msgp = &gsc->msg_list;
	while (*msgp) {
		msg = *msgp;
		age = now.tv_sec - msg->enqueue_time.tv_sec;
		if (age >= gsc->expiry_seconds) {
			*msgp = msg->next;
			gsc->normal_count--;
			LOGP(DGOLAY, LOGL_NOTICE, "Scheduler: message '%s' expired (age %ld seconds).\n",
			     msg->address, age);
			free_msg(msg);
		} else {
			msgp = &(*msgp)->next;
		}
	}
}

/* Log queue status (called from dump_info). */
void scheduler_dump(gsc_t *gsc)
{
	const char *mode_str;
	int total_depth;
	int ngroups = 0;
	struct {
		int preamble_index;
		double polarity;
	} groups[30];
	gsc_msg_t *msg;
	int i;

	total_depth = gsc->priority_count + gsc->normal_count;

	switch (gsc->batching_mode) {
	case BATCHING_NORMAL:
		mode_str = "normal";
		break;
	case BATCHING_EXTENDED:
		mode_str = "extended";
		break;
	default:
		mode_str = "off";
		break;
	}

	/* Count unique (preamble_index, polarity) groups across both queues,
	 * skipping voice messages (they are never batched). */
	for (msg = gsc->priority_list; msg; msg = msg->next) {
		if (msg->type == TYPE_VOICE)
			continue;
		for (i = 0; i < ngroups; i++) {
			if (groups[i].preamble_index == msg->preamble_index
			    && groups[i].polarity == msg->polarity)
				break;
		}
		if (i == ngroups && ngroups < 30) {
			groups[ngroups].preamble_index = msg->preamble_index;
			groups[ngroups].polarity = msg->polarity;
			ngroups++;
		}
	}
	for (msg = gsc->msg_list; msg; msg = msg->next) {
		if (msg->type == TYPE_VOICE)
			continue;
		for (i = 0; i < ngroups; i++) {
			if (groups[i].preamble_index == msg->preamble_index
			    && groups[i].polarity == msg->polarity)
				break;
		}
		if (i == ngroups && ngroups < 30) {
			groups[ngroups].preamble_index = msg->preamble_index;
			groups[ngroups].polarity = msg->polarity;
			ngroups++;
		}
	}

	LOGP(DGOLAY, LOGL_INFO, "Scheduler: queue_depth=%d priority=%d normal=%d batch_groups=%d batching=%s\n",
	     total_depth, gsc->priority_count, gsc->normal_count, ngroups, mode_str);
}


/* Helper: dequeue a batch of up to max_batch messages from a queue,
 * selecting only messages matching the given (preamble_index, polarity) tuple.
 * Uses pointer-to-pointer pattern to dequeue from the middle while
 * maintaining FIFO order. Returns a linked list of dequeued messages.
 * Decrements *count for each dequeued message. */
static gsc_msg_t *dequeue_batch_group(gsc_msg_t **queue_head, int *count,
				      int preamble_index, double polarity,
				      int max_batch)
{
	gsc_msg_t *result = NULL, **result_tail = &result;
	gsc_msg_t **msgp;
	int dequeued = 0;

	msgp = queue_head;
	while (*msgp && dequeued < max_batch) {
		gsc_msg_t *msg = *msgp;
		if (msg->preamble_index == preamble_index && msg->polarity == polarity) {
			/* Unlink from queue */
			*msgp = msg->next;
			/* Append to result list */
			msg->next = NULL;
			*result_tail = msg;
			result_tail = &msg->next;
			(*count)--;
			dequeued++;
		} else {
			msgp = &(*msgp)->next;
		}
	}

	return result;
}

/* Helper: find the (preamble_index, polarity) group with the most messages
 * in a queue, considering only non-voice messages.
 * Returns the count of the best group (0 if none found).
 * Stores the winning preamble_index and polarity in *best_pi and *best_pol. */
static int find_best_group(gsc_msg_t *head, int *best_pi, double *best_pol)
{
	struct {
		int preamble_index;
		double polarity;
		int count;
	} groups[30];
	int ngroups = 0;
	gsc_msg_t *msg;
	int i, best_count = 0;

	for (msg = head; msg; msg = msg->next) {
		if (msg->type == TYPE_VOICE)
			continue;
		for (i = 0; i < ngroups; i++) {
			if (groups[i].preamble_index == msg->preamble_index
			    && groups[i].polarity == msg->polarity)
				break;
		}
		if (i == ngroups && ngroups < 30) {
			groups[ngroups].preamble_index = msg->preamble_index;
			groups[ngroups].polarity = msg->polarity;
			groups[ngroups].count = 0;
			ngroups++;
		}
		if (i < 30)
			groups[i].count++;
	}

	for (i = 0; i < ngroups; i++) {
		if (groups[i].count > best_count) {
			best_count = groups[i].count;
			*best_pi = groups[i].preamble_index;
			*best_pol = groups[i].polarity;
		}
	}

	return best_count;
}

/* Select next message or batch for transmission.
 *
 * BATCHING_OFF: simple FIFO dequeue, one message at a time.
 *
 * BATCHING_NORMAL: greedy - pick the preamble group with the most
 * queued messages and transmit them as a batch.
 *
 * BATCHING_EXTENDED: round-robin through preamble groups 0-9 for
 * battery saving. Each call advances to the next group that has
 * queued messages, dequeues all matching messages (up to 32), and
 * returns them as a linked list.
 *
 * Priority voice messages bypass batching and are sent immediately.
 *
 * Returns a linked list of messages, or NULL if nothing to send
 * (or hold-off is active). */
gsc_msg_t *scheduler_next_batch(gsc_t *gsc)
{
	gsc_msg_t *msg, *batch;
	int max_batch;
	int tried;
	int best_pi = 0;
	double best_pol = 0.0;

	/* === BATCHING_OFF: simple single-message dequeue === */
	if (gsc->batching_mode == BATCHING_OFF) {
		/* Priority queue first */
		if (gsc->priority_list) {
			msg = gsc->priority_list;
			gsc->priority_list = msg->next;
			msg->next = NULL;
			gsc->priority_count--;
			return msg;
		}
		/* Normal queue */
		if (gsc->msg_list) {
			msg = gsc->msg_list;
			gsc->msg_list = msg->next;
			msg->next = NULL;
			gsc->normal_count--;
			return msg;
		}
		return NULL;
	}

	/* === Batching enabled === */
	max_batch = (gsc->batching_mode == BATCHING_EXTENDED) ? 32 : 16;

	/* Check hold-off timer */
	if (gsc->holdoff_active) {
		struct timespec now;
		long elapsed_ms;

		osmo_clock_gettime(CLOCK_MONOTONIC,&now);
		elapsed_ms = (now.tv_sec - gsc->holdoff_start.tv_sec) * 1000
			   + (now.tv_nsec - gsc->holdoff_start.tv_nsec) / 1000000;

		if (elapsed_ms < gsc->holdoff_ms
		    && gsc->priority_count + gsc->normal_count < 16) {
			/* Hold-off still active and neither queue has reached 16 */
			return NULL;
		}
		/* Timer expired or batch full - proceed */
		gsc->holdoff_active = 0;
		LOGP(DGOLAY, LOGL_DEBUG, "Scheduler: hold-off expired (elapsed %ld ms).\n", elapsed_ms);
	}

	/* --- Priority voice messages bypass round-robin --- */
	if (gsc->priority_list && gsc->priority_list->type == TYPE_VOICE) {
		msg = gsc->priority_list;
		gsc->priority_list = msg->next;
		msg->next = NULL;
		gsc->priority_count--;
		return msg;
	}

	/* --- Normal voice messages at head bypass batching --- */
	if (gsc->msg_list && gsc->msg_list->type == TYPE_VOICE
	    && !gsc->priority_list) {
		msg = gsc->msg_list;
		gsc->msg_list = msg->next;
		msg->next = NULL;
		gsc->normal_count--;
		return msg;
	}

	/* === BATCHING_NORMAL: greedy - pick group with most messages === */
	if (gsc->batching_mode == BATCHING_NORMAL) {
		if (gsc->priority_list) {
			if (find_best_group(gsc->priority_list, &best_pi, &best_pol) > 0)
				return dequeue_batch_group(&gsc->priority_list,
							   &gsc->priority_count,
							   best_pi, best_pol, max_batch);
		}
		if (gsc->msg_list) {
			if (find_best_group(gsc->msg_list, &best_pi, &best_pol) > 0)
				return dequeue_batch_group(&gsc->msg_list,
							   &gsc->normal_count,
							   best_pi, best_pol, max_batch);
		}
		return NULL;
	}

	/* === BATCHING_EXTENDED: round-robin through preamble groups 0-9 ===
	 *
	 * Starting from sched_current_group, scan up to 10 groups looking
	 * for one that has queued messages. Dequeue all matching messages
	 * (across both priority and normal queues) for that group.
	 * Advance sched_current_group to the next group after the one
	 * we just served. */
	for (tried = 0; tried < 10; tried++) {
		int group = gsc->sched_current_group;
		int has_priority = 0, has_normal = 0;
		gsc_msg_t *p;

		/* Check if this group has any non-voice messages in either queue */
		for (p = gsc->priority_list; p; p = p->next) {
			if (p->type != TYPE_VOICE && p->preamble_index == group) {
				has_priority = 1;
				break;
			}
		}
		for (p = gsc->msg_list; p; p = p->next) {
			if (p->type != TYPE_VOICE && p->preamble_index == group) {
				has_normal = 1;
				break;
			}
		}

		if (!has_priority && !has_normal) {
			/* Nothing for this group - advance and try next */
			gsc->sched_current_group = (group + 1) % 10;
			continue;
		}

		/* Dequeue from priority first, then fill from normal.
		 * All messages share the same preamble_index but may have
		 * different polarities. Use the polarity of the first message
		 * found (priority queue takes precedence). */
		batch = NULL;
		if (has_priority) {
			double pol = 0.0;
			/* Find polarity of first matching priority message */
			for (p = gsc->priority_list; p; p = p->next) {
				if (p->type != TYPE_VOICE && p->preamble_index == group) {
					pol = p->polarity;
					break;
				}
			}
			batch = dequeue_batch_group(&gsc->priority_list,
						    &gsc->priority_count,
						    group, pol, max_batch);
		}

		/* Count how many we got from priority */
		{
			int count = 0;
			for (p = batch; p; p = p->next)
				count++;

			/* Fill remaining slots from normal queue */
			if (count < max_batch && has_normal) {
				double pol = 0.0;
				if (batch) {
					pol = batch->polarity;
				} else {
					for (p = gsc->msg_list; p; p = p->next) {
						if (p->type != TYPE_VOICE && p->preamble_index == group) {
							pol = p->polarity;
							break;
						}
					}
				}

				gsc_msg_t *normal_batch = dequeue_batch_group(
					&gsc->msg_list, &gsc->normal_count,
					group, pol, max_batch - count);

				if (normal_batch) {
					if (!batch) {
						batch = normal_batch;
					} else {
						/* Append normal batch to end of priority batch */
						gsc_msg_t **tail = &batch;
						while ((*tail)->next)
							tail = &(*tail)->next;
						(*tail)->next = normal_batch;
					}
				}
			}
		}

		/* Advance to next group for next call */
		gsc->sched_current_group = (group + 1) % 10;

		LOGP(DGOLAY, LOGL_DEBUG, "Scheduler: round-robin group %d, dequeued batch.\n", group);

		return batch;
	}

	/* All 10 groups empty */
	return NULL;
}

/* Returns 0 on success, -EINVAL on hard rejection with the reason in why.
 * Logs warnings for soft issues (content).
 *
 * Validation stages (in order):
 *  1. Address - 6 digits, / and the address number 1-4 (hard reject)
 *  2. Illegal GSC codes - G1G0 vs illegal_low[]/illegal_high[] (hard reject)
 *  3. Type - as given; not given: tone only without a message, alphanumeric with one
 *  4. Content warnings (log warning, accept)
 *  5. Voice file existence - access(path, R_OK) (hard reject)
 */
int golay_validate_msg(const char *address, enum gsc_msg_type type,
                       const char *data, char *why, size_t len)
{
	static const uint16_t illegal_low[16] = {   0,  25,  51, 103, 206, 340, 363, 412, 445, 530, 642, 726, 782, 810, 825, 877 };
	static const uint16_t illegal_high[7] = {   0, 292, 425, 584, 631, 841, 851 };
	int i, g1, g0, g1g0, a2, a1, a0, a2a1a0;
	enum gsc_msg_type effective_type;

	/* Stage 1: Address - 6 digits, / and the address number */
	if (address_function(address) < 0) {
		snprintf(why, len, "Validation failed: address '%s' is not 6 digits, / and the address number 1-4.",
		     address ? address : "");
		return -EINVAL;
	}

	/* Stage 2: Illegal GSC codes - G1G0 mapped against tables */
	g1 = address[1] - '0';
	g0 = address[2] - '0';
	a2 = address[3] - '0';
	a1 = address[4] - '0';
	a0 = address[5] - '0';
	g1g0 = g1 * 10 + g0;
	a2a1a0 = a2 * 100 + a1 * 10 + a0;

	if (g1g0 < 50) {
		for (i = 0; i < 16; i++) {
			if (a2a1a0 == (int)illegal_low[i]) {
				snprintf(why, len, "Validation failed: illegal GSC code, address digits '%03d' with G1G0=%02d matches illegal_low table.",
				     a2a1a0, g1g0);
				return -EINVAL;
			}
		}
	} else {
		for (i = 0; i < 7; i++) {
			if (a2a1a0 == (int)illegal_high[i]) {
				snprintf(why, len, "Validation failed: illegal GSC code, address digits '%03d' with G1G0=%02d matches illegal_high table.",
				     a2a1a0, g1g0);
				return -EINVAL;
			}
		}
	}

	/* Stage 3: Type, as given by the sender (what a pager does with an
	 * address number depends on the pager) */
	if (type == TYPE_AUTO)
		effective_type = (data && data[0]) ? TYPE_ALPHA : TYPE_TONE;
	else
		effective_type = type;

	/* Stage 4: Content warnings (log warning, accept) */
	if (data && data[0] != '\0') {
		/* Scan the normalized form so a "<0xNN>" escape counts as the single
		 * byte it names rather than six literal characters. Sized to the TX
		 * message buffer (gsc_msg_t.data); normalization only shrinks. */
		char ndata[256];
		normalize_input_escapes(ndata, data, (int)sizeof(ndata));
		if (effective_type == TYPE_NUMERIC) {
			/* Check each char is in GSC numeric charset */
			int digit_count = 0;
			for (i = 0; ndata[i] != '\0'; i++) {
				char c = ndata[i];
				int valid = 0;
				int shifted = 0;

				if (c >= '0' && c <= '9') { valid = 1; }
				else if (c == 'U' || c == 'u') { valid = 1; }
				else if (c == ' ') { valid = 1; }
				else if (c == '-') { valid = 1; }
				else if (c == '*' || c == '=') { valid = 1; }
				else if (c == 'A' || c == 'a') { valid = 1; shifted = 1; }
				else if (c == 'B' || c == 'b') { valid = 1; shifted = 1; }
				else if (c == 'C' || c == 'c') { valid = 1; shifted = 1; }
				else if (c == 'D' || c == 'd') { valid = 1; shifted = 1; }
				else if (c == 'E' || c == 'e') { valid = 1; shifted = 1; }
				else if (c == 'F' || c == 'f') { valid = 1; shifted = 1; }
				else if (c == 'G' || c == 'g') { valid = 1; shifted = 1; }
				else if (c == 'H' || c == 'h') { valid = 1; shifted = 1; }
				else if (c == 'J' || c == 'j') { valid = 1; shifted = 1; }
				else if (c == 'L' || c == 'l') { valid = 1; shifted = 1; }
				else if (c == 'N' || c == 'n') { valid = 1; shifted = 1; }
				else if (c == 'P' || c == 'p') { valid = 1; shifted = 1; }
				else if (c == 'R' || c == 'r') { valid = 1; shifted = 1; }

				if (!valid)
					LOGP(DGOLAY, LOGL_NOTICE, "Validation warning: numeric message contains character '%c' at position %d not in GSC numeric charset.\n", c, i);

				/* Count digits: shifted letters count as 2 */
				digit_count += shifted ? 2 : 1;
			}
			if (digit_count > 24)
				LOGP(DGOLAY, LOGL_NOTICE, "Numeric message of %d digits is longer than the suggested 24 (Rep. 900-2): a pager may not take it, a receiver may take it for alphanumeric.\n", digit_count);
		} else if (effective_type == TYPE_ALPHA) {
			int len = (int)strlen(ndata);
			if (len > 80)
				LOGP(DGOLAY, LOGL_NOTICE, "Validation warning: alphanumeric message length %d exceeds default maximum of 80 characters.\n", len);
		}
	}

	/* Stage 5: Voice file existence check (hard reject) */
	if (effective_type == TYPE_VOICE) {
		if (!data || data[0] == '\0') {
			snprintf(why, len, "Validation failed: voice message requires a file path.");
			return -EINVAL;
		}
		if (access(data, R_OK) != 0) {
			snprintf(why, len, "Validation failed: voice file '%s' does not exist or is not readable.", data);
			return -EINVAL;
		}
	}

	return 0;
}

/*
 * Scan mode: enqueue a batch of messages for sequential address scanning.
 *
 * The scan range counts 7 digit numbers: the 6 digits of the address and the
 * suffix digit of the address number (1-4 and 5-8 are 1-4, 9 and 0 are 1 and 2).
 * The message type is set by the caller via -y.
 */
void golay_scan_enqueue(gsc_t *gsc, uint32_t *scan_from, uint32_t scan_to, enum gsc_msg_type type, int batch_size)
{
	char digits[16];
	char address[9];
	char message[16];
	char why[256];
	gsc_msg_t *msg;
	int queued = 0;

	while (*scan_from < scan_to && queued < batch_size) {
		snprintf(digits, sizeof(digits), "%07u", (unsigned) *scan_from);
		if (golay_parse_address(digits, address) < 0) {
			(*scan_from)++;
			continue;
		}

		/* Generate message payload */
		switch (type) {
		case TYPE_NUMERIC:
			sprintf(message, "%07d", *scan_from);
			break;
		case TYPE_ALPHA:
			sprintf(message, "%07d", *scan_from);
			break;
		case TYPE_TONE:
		default:
			message[0] = '\0';
			break;
		}

		msg = golay_msg_create(gsc, address, message, type, why, sizeof(why));
		if (!msg)
			LOGP(DGOLAY, LOGL_NOTICE, "%s\n", why);
		if (msg) {
			scheduler_enqueue(gsc, msg);
			LOGP(DGOLAY, LOGL_NOTICE, "Scan: enqueue address '%s' type=%d msg='%s'\n",
			     address, type, message);
			queued++;
		}

		(*scan_from)++;
	}
}

int golay_page(const char *address, enum gsc_msg_type type, const char *text, int priority, double polarity, char *why, size_t len)
{
	gsc_t *gsc = (gsc_t *) sender_head;
	gsc_msg_t *msg;

	if (golay_validate_msg(address, type, text, why, len) < 0)
		return -EINVAL;
	msg = golay_msg_create(gsc, address, text, type, why, len);
	if (!msg)
		return -EINVAL;
	msg->priority = priority;
	msg->polarity = polarity;
	scheduler_enqueue(gsc, msg);
	LOGP(DGOLAY, LOGL_INFO, "Message %d queued for '%s' (priority=%d, polarity=%.1f, type=%d).\n",
	     msg->page.id, address, priority, polarity, type);
	return msg->page.id;
}


void golay_msg_send(const char *text)
{
	char buffer[strlen(text) + 1], *p, *address_string, *message;
	char address[9], why[256];
	enum gsc_msg_type type = TYPE_AUTO;
	int priority = 0;
	double polarity = 0.0;
	char *start, *end;

	strcpy(buffer, text);

	/* Trim leading whitespace */
	start = buffer;
	while (*start && isspace((unsigned char)*start))
		start++;

	/* Trim trailing whitespace */
	end = start + strlen(start);
	while (end > start && isspace((unsigned char)*(end - 1)))
		end--;
	*end = '\0';

	/* Discard empty lines */
	if (*start == '\0') {
		LOGP(DGOLAY, LOGL_ERROR, "FIFO: discarding empty input line.\n");
		return;
	}

	/* Parse optional priority prefix '!' */
	if (*start == '!') {
		priority = 1;
		start++;
	}

	/* Parse: address[,type,message[,polarity]] */
	p = start;
	address_string = strsep(&p, ",");

	/* The address: 6 digits, / and the address number 1-4; 7 digits (the
	 * suffix gives the address number); 6 or 5 digits (address number 1) */
	if (golay_parse_address(address_string, address) < 0) {
		LOGP(DGOLAY, LOGL_ERROR, "FIFO: malformed input, address '%s' is not 123456/1, 7, 6 or 5 digits. Discarding: '%s'\n",
		     address_string, text);
		return;
	}
	address_string = address;

	message = p;

	/* If no comma was found, p is NULL - this is a tone-only/auto
	 * message with just an address and no payload. */
	if (!message) {
		message = "";
	}

	/* Parse type prefix (a, n, v) followed by comma */
	switch ((message[0] << 8) | message[1]) {
	case ('a' << 8) | ',':
		type = TYPE_ALPHA;
		message += 2;
		break;
	case ('n' << 8) | ',':
		type = TYPE_NUMERIC;
		message += 2;
		break;
	case ('v' << 8) | ',':
		type = TYPE_VOICE;
		message += 2;
		break;
	case ('t' << 8) | ',':
		type = TYPE_TONE;
		message += 2;
		break;
	default:
		message = "";
	}

	/* Parse optional trailing polarity field.
	 * The polarity is the 4th comma-separated field: address,type,message,polarity
	 * Only check when we have a type and message (i.e., type != TYPE_AUTO). */
	if (type != TYPE_AUTO && message[0] != '\0') {
		/* Find the last comma in the message portion */
		char *last_comma = strrchr(message, ',');
		if (last_comma) {
			char *polarity_str = last_comma + 1;
			/* Polarity field is a single character: '+' or '-' */
			if (polarity_str[0] == '+' && polarity_str[1] == '\0') {
				polarity = 1.0;
				*last_comma = '\0'; /* trim polarity from message */
			} else if (polarity_str[0] == '-' && polarity_str[1] == '\0') {
				polarity = -1.0;
				*last_comma = '\0'; /* trim polarity from message */
			}
			/* Otherwise it's part of the message content, not a polarity field */
		}
	}

	if (golay_page(address_string, type, message, priority, polarity, why, sizeof(why)) < 0)
		LOGP(DGOLAY, LOGL_ERROR, "%s\n", why);
}

/*
 * control socket
 */

typedef struct page_args {
	char	to[16];
	int	type;
	char	text[256];
	int	priority, polarity;
} page_args_t;

/* in the order of enum gsc_msg_type */
static const char *const type_choices[] = { "auto", "tone", "voice", "alpha", "numeric", NULL };
static const char *const priority_choices[] = { "normal", "high", NULL };
static const char *const polarity_choices[] = { "default", "normal", "inverted", NULL };

#define ARG(member)	.name = #member, .offset = offsetof(page_args_t, member)

static const setting_t page_args[] = {
	{ ARG(to), .type = SETTING_STRING, .max = 16, .help = "6 digits, / and the address number 1-4 (123456/1), or 7, 6 or 5 digits" },
	{ ARG(type), .type = SETTING_ENUM, .choices = type_choices, .help = "auto: tone without a text, alpha with one" },
	{ ARG(text), .type = SETTING_STRING, .max = 256, .help = "UTF-8, a code also as <0xNN>; the path of the audio file of a voice message" },
	{ ARG(priority), .type = SETTING_ENUM, .choices = priority_choices, .help = "high: before the others" },
	{ ARG(polarity), .type = SETTING_ENUM, .choices = polarity_choices, .help = "default: that of the channel" },
	{ .name = NULL }
};

static int run_page(void __attribute__((unused)) *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	const page_args_t *a = args;
	const gsc_t *gsc = (gsc_t *) sender_head;
	char address[9];
	int rc;

	if (!gsc || !gsc->tx) {
		snprintf(why, len, "the transmitter is not enabled");
		return -ENODEV;
	}
	if (golay_parse_address(a->to, address) < 0) {
		snprintf(why, len, "address '%s' is not 123456/1, 7, 6 or 5 digits", a->to);
		return -EINVAL;
	}
	rc = golay_page(address, a->type, a->text, a->priority, (a->polarity == 1) ? 1.0 : (a->polarity == 2) ? -1.0 : 0.0, why, len);
	if (rc < 0)
		return rc;
	json_integer(result, "msg", rc);
	return 0;
}

static void get_page(const void *obj, page_info_t *info)
{
	const gsc_msg_t *msg = obj;

	snprintf(info->address, sizeof(info->address), "%s", msg->address);
	snprintf(info->type, sizeof(info->type), "%s", type_choices[msg->type]);
	info->state = PAGE_WAITING;
}

static int cancel_page(void *obj, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	gsc_msg_t *msg = obj, **msgp;
	gsc_t *gsc = (gsc_t *) sender_head;

	for (msgp = msg->priority ? &gsc->priority_list : &gsc->msg_list; *msgp && *msgp != msg; msgp = &(*msgp)->next)
		;
	if (!*msgp)
		return -ENOENT;
	*msgp = msg->next;
	if (msg->priority)
		gsc->priority_count--;
	else
		gsc->normal_count--;
	free_msg(msg);
	return 0;
}

static const control_action_t page_actions[] = {
	{ .name = "page", .help = "send a message; the result is its number in the queue", .args = page_args, .args_size = sizeof(page_args_t), .run = run_page },
	{ .name = NULL }
};

const pages_ops_t golay_pages = { .actions = page_actions, .get = get_page, .cancel = cancel_page };

/* Output a decoded RX message to the log and to the receive FIFO.
 *
 * For data messages (TYPE_ALPHA or TYPE_NUMERIC), outputs both alpha and
 * numeric interpretations with scores, fill counts, and winner marker.
 * The winning interpretation is marked [WINNER] (or [WINNER?] if uncertain).
 *
 * Format written to MSG_RECEIVED for data messages:
 *   "<address>,<winner_type>,<polarity>,<winner_data>,<alpha_data>,<numeric_data>,<alpha_score>,<numeric_score>,<method>,<uncertain>\n"
 *
 * For tone-only and voice messages, the existing format is retained:
 *   "<address>,<type>,<polarity>,<data>\n"
 */

static void give_message(gsc_t *gsc, const gsc_rx_msg_t *msg)
{
	const char *type = (msg->type == TYPE_ALPHA) ? "alpha" : (msg->type == TYPE_NUMERIC) ? "numeric" : (msg->type == TYPE_VOICE) ? "voice" : "tone";
	const char *polarity = msg->polarity_inverted ? "inverted" : "normal";
	char details[sizeof(msg->alpha_data) + sizeof(msg->numeric_data) + 160];

	if (msg->type == TYPE_ALPHA || msg->type == TYPE_NUMERIC)
		snprintf(details, sizeof(details), "%s polarity, alpha '%s' score %d, numeric '%s' score %d%s", polarity,
			 msg->alpha_data, msg->alpha_score, msg->numeric_data, msg->numeric_score, msg->guess_uncertain ? ", uncertain" : "");
	else
		snprintf(details, sizeof(details), "%s polarity%s", polarity, (msg->type == TYPE_TONE && msg->data_lost) ? ", data lost?" : "");
	pages_received(&(page_received_t){ .channel = gsc->sender.kanal, .address = msg->address, .type = type, .text = msg->data,
		.whole = !(msg->type == TYPE_TONE && msg->data_lost), .corrected = msg->error_count, .lost = msg->uncorrectable_count,
		.details = details });
}

void golay_msg_receive(gsc_t *gsc, const gsc_rx_msg_t *msg)
{
	const char *pol_str = msg->polarity_inverted ? "-" : "+";
	const char *status_str;
	char status_buf[48];
	FILE *fp;
	int is_data;

	give_message(gsc, msg);

	if (msg->uncorrectable_count > 0) {
		snprintf(status_buf, sizeof(status_buf), "partial, %d uncorrectable",
			msg->uncorrectable_count);
		status_str = status_buf;
	} else if (msg->error_count == 0) {
		status_str = "ok";
	} else {
		snprintf(status_buf, sizeof(status_buf), "corrected, %d error%s",
			msg->error_count, msg->error_count == 1 ? "" : "s");
		status_str = status_buf;
	}

	is_data = (msg->type == TYPE_ALPHA || msg->type == TYPE_NUMERIC);

	if (is_data) {
		/* Dual-decode output: show both interpretations with scores */
		const char *winner_str = msg->guess_winner == TYPE_ALPHA ? "alpha" : "numeric";
		const char *alpha_marker, *numeric_marker;
		const char *method_str = "unified-score";
		int delta;

		if (msg->guess_winner == TYPE_ALPHA) {
			alpha_marker = msg->guess_uncertain ? "[WINNER?]" : "[WINNER]";
			numeric_marker = "";
		} else {
			alpha_marker = "";
			numeric_marker = msg->guess_uncertain ? "[WINNER?]" : "[WINNER]";
		}

		LOGP(DGOLAY, LOGL_NOTICE, "Received message for address '%s' (%s, polarity=%s):\n",
			msg->address, status_str, pol_str);
		LOGP(DGOLAY, LOGL_NOTICE, "  Alpha %s: '%s' (score=%d, fill=%d)\n",
			alpha_marker, log_escape(msg->alpha_data), msg->alpha_score, msg->alpha_fill);
		if (msg->numeric_data[0] || msg->numeric_score)
			LOGP(DGOLAY, LOGL_NOTICE, "  Numeric %s: '%s' (score=%d, fill=%d)\n",
				numeric_marker, log_escape(msg->numeric_data), msg->numeric_score, msg->numeric_fill);

		if (msg->guess_uncertain) {
			delta = msg->alpha_score - msg->numeric_score;
			if (delta < 0)
				delta = -delta;
			LOGP(DGOLAY, LOGL_NOTICE, "  Method: %s, UNCERTAIN (delta=%d)\n",
				method_str, delta);
		} else {
			LOGP(DGOLAY, LOGL_NOTICE, "  Method: %s\n", method_str);
		}

		fp = fopen("/tmp/golay_msg_received", "a");
		if (fp) {
			fprintf(fp, "%s,%s,%s,%s,%s,%s,%d,%d,%s,%d\n",
				msg->address, winner_str, pol_str, msg->data,
				msg->alpha_data, msg->numeric_data,
				msg->alpha_score, msg->numeric_score,
				method_str, msg->guess_uncertain);
			fclose(fp);
		} else {
			LOGP(DGOLAY, LOGL_ERROR, "Failed to open /tmp/golay_msg_received for writing.\n");
		}
	} else {
		/* Tone-only and voice: retain existing single-line format */
		const char *type_str;

		switch (msg->type) {
		case TYPE_VOICE:
			type_str = "voice";
			break;
		default:
			type_str = "tone";
			break;
		}

		LOGP(DGOLAY, LOGL_NOTICE, "Received %s message for address '%s': '%s' (%s%s, polarity=%s).\n",
			type_str, msg->address, msg->data, status_str,
			(msg->type == TYPE_TONE && msg->data_lost) ? ", data lost?" : "", pol_str);

		fp = fopen("/tmp/golay_msg_received", "a");
		if (fp) {
			/* a tone page whose data block was lost: one more field */
			fprintf(fp, "%s,%s,%s,%s%s\n", msg->address, type_str, pol_str, msg->data,
				(msg->type == TYPE_TONE && msg->data_lost) ? ",data lost?" : "");
			fclose(fp);
		} else {
			LOGP(DGOLAY, LOGL_ERROR, "Failed to open /tmp/golay_msg_received for writing.\n");
		}
	}
}

void call_down_clock(void)
{
}

/* Call control starts call towards paging network. */
int call_down_setup(int __attribute__((unused)) callref, const char *caller_id, enum number_type __attribute__((unused)) caller_type, const char *dialing)
{
	char channel = '\0';
	char why[256];
	sender_t *sender;
	gsc_t *gsc;
	char address[9];
	const char *message;
	gsc_msg_t *msg;

	/* find transmitter */
	for (sender = sender_head; sender; sender = sender->next) {
		/* skip channels that are different than requested */
		if (channel && sender->kanal[0] != channel)
			continue;
		gsc = (gsc_t *) sender;
		/* check if base station cannot transmit */
		if (!gsc->tx)
			continue;
		break;
	}
	if (!sender) {
		if (channel)
			LOGP(DGOLAY, LOGL_NOTICE, "Cannot page, because given station not available, rejecting!\n");
		else
			LOGP(DGOLAY, LOGL_NOTICE, "Cannot page, no trasmitting station available, rejecting!\n");
		return -CAUSE_NOCHANNEL;
	}

	/* get address */
	if (golay_parse_address(dialing, address) < 0) {
		LOGP(DGOLAY, LOGL_NOTICE, "Cannot page '%s': not 123456/1, 7, 6 or 5 digits.\n", dialing);
		return -CAUSE_INVALNUMBER;
	}

	/* get message */
	if (caller_id[0])
		message = caller_id;
	else
		message = gsc->default_message;

	/* create call process to page station */
	msg = golay_msg_create(gsc, address, message, gsc->default_msg_type, why, sizeof(why));
	if (!msg) {
		LOGP(DGOLAY, LOGL_NOTICE, "%s\n", why);
		return -CAUSE_INVALNUMBER;
	}
	scheduler_enqueue(gsc, msg);
	return -CAUSE_NORMAL;
}

void call_down_answer(int __attribute__((unused)) callref, struct timeval __attribute__((unused)) *tv_meter)
{
}

void call_down_proceeding(int __attribute__((unused)) callref)
{
}


static void _release(int __attribute__((unused)) callref, int __attribute__((unused)) cause)
{
	LOGP(DGOLAY, LOGL_INFO, "Call has been disconnected by network.\n");
}

void call_down_disconnect(int callref, int cause)
{
	_release(callref, cause);

	call_up_release(callref, cause);
}

/* Call control releases call toward mobile station. */
void call_down_release(int callref, int cause)
{
	_release(callref, cause);
}

/* Receive audio from call instance. */
void call_down_audio(void __attribute__((unused)) *decoder, void __attribute__((unused)) *decoder_priv, int __attribute__((unused)) callref, uint16_t __attribute__((unused)) sequence, uint8_t __attribute__((unused)) marker, uint32_t __attribute__((unused)) timestamp, uint32_t __attribute__((unused)) ssrc, uint8_t __attribute__((unused)) *payload, int __attribute__((unused)) payload_len)
{
}

void dump_info(void)
{
	gsc_t *gsc = (gsc_t *) sender_head;

	if (gsc)
		scheduler_dump(gsc);
}

void dump_scheduler_hotkey(void) {}
