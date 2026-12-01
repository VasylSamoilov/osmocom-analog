/* Subaudible signalling for land mobile FM: CTCSS (tones) and DCS (CDCSS, digital code words),
 * by ANSI/TIA-603-E-2016:
 *
 *   CTCSS  the 39 code frequencies of Table 2 (1.3.5.2; the 11 others in common use, 159.8 ..
 *          254.1 Hz, are not in it: taken with a notice); encoder within +-0.3 % (3.4.12),
 *          distortion < 5 % (3.4.13); reverse burst (1.3.5.4): the phase advanced 180 degrees
 *          for 150 ms, or 120 degrees for 180 ms, before the carrier goes.
 *   DCS    134.4 +- 0.4 bit/s NRZ (1.3.5.5); a 23-bit word repeated: 11 Golay (23,12) check
 *          bits, "100", the 9-bit code (its 3 octal digits), LSB first (1.3.5.7, Table 4: the
 *          83 codes); sense A (a 1 = plus shift) or B (inverted, "i") (1.3.5.9); waveform droop
 *          < 30 % after six equal bits (3.4.15); turn-off code: 134.4 +- 0.5 Hz for 150 - 200
 *          ms (1.3.5.6).
 *   Level  350 / 400 / 500 Hz for a rated system deviation of 2.5 / 4 / 5 kHz (Tables 3, 5),
 *          allowed 350 - 600 / 400 - 800 / 500 - 1000 Hz (Table 75).
 *
 * The control API pattern (libsettings/settings.h, docs/TODO.md LIB-19): a config struct and its
 * settings table; cfg_defaults / cfg_check / apply / get_cfg / get_status / reset /
 * reset_counters; actions by name (the encoder's tail). Changes while running: a new tone keeps
 * the phase (no step), a new code or sense starts at the next word boundary, another mode at
 * once. Amplitudes: the caller's samples are in units of its rated deviation (1.0 = rated_hz).
 */

#ifndef _SUBAUDIBLE_H
#define _SUBAUDIBLE_H

#include <stdint.h>
#include "../libsettings/settings.h"

#define SUBAUD_CTCSS_NUM	39
extern const double subaud_ctcss[SUBAUD_CTCSS_NUM];
#define SUBAUD_DCS_NUM		83
extern const int subaud_dcs[SUBAUD_DCS_NUM];		/* the codes as numbers (octal 023 = 19) */

#define SUBAUD_DCS_RATE		134.4	/* bit/s */
#define SUBAUD_DCS_BITS		23
#define SUBAUD_TURNOFF_HZ	134.4
#define SUBAUD_TURNOFF_S	0.180	/* within 150 - 200 ms */
#define SUBAUD_DCS_LP_HZ	160.0	/* the NRZ through a 6th order Butterworth low-pass: -33 dB at
					 * 300 Hz, its third lobe (269 - 403 Hz) out of the voice band
					 * (raised-cosine edges over half a bit left the code ~21 dB
					 * above the floor in the received audio's pauses, a 4th
					 * order Bessel at 200 Hz ~20 dB: 93 % of it at 200 - 400 Hz) */
#define SUBAUD_TONE_MIN		60.0	/* any tone the encoder / decoder takes (Table 2: 67 - 250.3) */
#define SUBAUD_TONE_MAX		260.0

/* the standard tone nearest hz, its index; -1 none within 0.05 Hz */
int subaud_ctcss_index(double hz);
/* the code's index in Table 4, -1 not a standard code */
int subaud_dcs_index(int code);
/* the 23-bit word (bit 0 sent first), for any 9-bit code */
uint32_t subaud_dcs_word(int code);
/* the standard level (Hz) of a rated system deviation (Hz) and its allowed range */
double subaud_std_level(double rated_hz, double *min_hz, double *max_hz);

enum subaud_mode {
	SUBAUD_OFF = 0,
	SUBAUD_CTCSS,
	SUBAUD_DCS,
	SUBAUD_ANY,		/* decoder only: report what is heard, the audio not held */
};

enum subaud_burst {
	SUBAUD_BURST_OFF = 0,
	SUBAUD_BURST_120,	/* +120 degrees for 180 ms */
	SUBAUD_BURST_180,	/* +180 degrees for 150 ms */
};

enum subaud_sense {
	SUBAUD_SENSE_A = 0,	/* normal: a 1 = plus shift */
	SUBAUD_SENSE_B,		/* inverted ("i") */
	SUBAUD_SENSE_EITHER,	/* decoder only */
};

typedef struct subaud_biquad {
	double		b0, b1, b2, a1, a2, z1, z2;
} subaud_biquad_t;

/*
 * Encoder
 */
typedef struct subaud_enc_cfg {
	int		mode;		/* off, ctcss, dcs */
	double		ctcss_hz;
	int		burst;		/* the reverse burst at the end (CTCSS) */
	int		dcs_code;
	int		dcs_sense;	/* a, b */
	double		level_hz;	/* deviation of the tone / code */
} subaud_enc_cfg_t;
extern const setting_t subaud_enc_settings[];

typedef struct subaud_enc_status {
	unsigned long	seq;		/* counts the changes of this status */
	int		mode;		/* what is sent now */
	int		dcs_code, dcs_sense;	/* the word being sent */
	int		pending;	/* a new code / sense waits for the word's end */
	int		tail;		/* 0 none, 1 running, 2 done (silent until a reset or apply) */
	unsigned long	tails;		/* counter: tails sent */
	int		level_standard;	/* the level within the standard's range for the deviation */
} subaud_enc_status_t;

typedef struct subaud_enc {
	double		rate, rated_hz;
	subaud_enc_cfg_t cfg;
	subaud_enc_status_t st;
	double		phase;		/* cycles */
	int		code, sense, next_code, next_sense;
	uint32_t	word;
	double		bitpos;
	subaud_biquad_t	lp[3];		/* the NRZ's low-pass */
	double		tail_left;
} subaud_enc_t;

/* rate: samples/s; rated_hz: the deviation of a sample of 1.0 (the levels' scale) */
void subaud_enc_init(subaud_enc_t *e, double rate, double rated_hz);
void subaud_enc_cfg_defaults(subaud_enc_cfg_t *c, double rated_hz);
int subaud_enc_cfg_check(const subaud_enc_cfg_t *c, const char **bad);
int subaud_enc_apply(subaud_enc_t *e, const subaud_enc_cfg_t *c);
void subaud_enc_get_cfg(const subaud_enc_t *e, subaud_enc_cfg_t *c);
void subaud_enc_get_status(const subaud_enc_t *e, subaud_enc_status_t *s);
void subaud_enc_reset(subaud_enc_t *e);
void subaud_enc_reset_counters(subaud_enc_t *e);
/* action: the end of a transmission, the reverse burst / the turn-off code; its length (s), 0:
 * none (then silent at once) */
double subaud_enc_tail(subaud_enc_t *e);
/* add the signal to buf (n samples) */
void subaud_enc_add(subaud_enc_t *e, double *buf, int n);

/*
 * Decoder: the demodulated audio (any rate; levels in Hz with rated_hz as the encoder), low-
 * passed at 300 Hz and decimated to ~1 kHz; decisions are ratios against the power below
 * 300 Hz, so they do not depend on the level.
 *   CTCSS  opens when the tone is coherent over a window and within +-1.5 % of the wanted one
 *          (decodes +-0.5 %; the nearest neighbour, 3.4 % away, stays out within its own +-0.5 %:
 *          Table 64), the window and a confirmation inside the attack time (250 ms, 25000/f ms
 *          below 100 Hz: 3.4.2); a phase jump > 90 degrees (the reverse burst) closes at once
 *          (within 50 ms: 3.4.9); its loss within 250 ms (3.4.3).
 *   DCS    its own 200 Hz low-pass (speech at 400 Hz passes the 300 Hz one at -10 dB), an
 *          envelope slicer (both sides decay alike, 120 ms: a carrier offset does not matter),
 *          a bit clock on the edges (closed: every crossing pulls hard; open: only crossings
 *          near the edge expected, gently), the last 23 bits against the word in the sense(s)
 *          wanted: opens on an exact word (350 ms allowed: 173 ms measured), stays open on
 *          words with up to 2 bits wrong, closes on the turn-off code (134.4 Hz over 20 ms: the
 *          data's spectrum has its null there) or when no word came for 26 bits.
 *   any    reports what is heard (the strongest of the 39 tones; a Table 4 word twice in a row -
 *          its aliases, the word shifted, can show as well); the audio is not held.
 *   off    nothing decoded; the audio is not held.
 */
typedef struct subaud_dec_cfg {
	int		mode;		/* off, ctcss, dcs, any */
	double		ctcss_hz;
	int		dcs_code;
	int		dcs_sense;	/* a, b, either */
} subaud_dec_cfg_t;
extern const setting_t subaud_dec_settings[];

typedef struct subaud_dec_status {
	unsigned long	seq;		/* counts the changes of this status */
	int		open;		/* the audio may pass (off / any: always 1) */
	double		heard_hz;	/* a CTCSS tone heard, 0 none */
	int		heard_code, heard_sense;	/* a DCS word heard, code -1 none */
	double		level_hz;	/* its deviation, 0 none */
	double		freq_err;	/* CTCSS: the tone's offset, relative */
	unsigned long	opens, bursts, turnoffs;	/* counters */
} subaud_dec_status_t;

#define SUBAUD_DEC_BLOCK_S	0.010	/* the decisions' step */
#define SUBAUD_DEC_HIST		64	/* blocks kept */

typedef struct subaud_dec {
	double		rate, rated_hz;
	subaud_dec_cfg_t cfg;
	subaud_dec_status_t st;
	/* the front end; the DCS path's own 200 Hz low-pass (its energy is below; speech at 400 Hz
	 * passes the 300 Hz one at -10 dB) */
	subaud_biquad_t	lp[2], dlp[2];
	int		dec, dec_n;
	double		fs;
	int		blk_len, blk_n;
	double		blk_pow, pow_avg;
	/* the tones watched: a mixer each, 10 ms blocks */
	int		ntones;
	double		tone_hz[SUBAUD_CTCSS_NUM + 2];
	double		tone_ph[SUBAUD_CTCSS_NUM + 2], tone_re[SUBAUD_CTCSS_NUM + 2], tone_im[SUBAUD_CTCSS_NUM + 2];	double		hre[SUBAUD_CTCSS_NUM + 2][SUBAUD_DEC_HIST], him[SUBAUD_CTCSS_NUM + 2][SUBAUD_DEC_HIST];
	double		hpow[SUBAUD_DEC_HIST];
	int		hist_pos, hist_n;
	int		win, confirm, good;	/* blocks of the window, needed in a row, in a row now */
	int		lost;		/* blocks without the tone (open) */
	double		hold;		/* s: after a reverse burst, not again until the tone goes */
	double		last_ph;	/* the wanted tone's phase over the last blocks */
	int		have_ph;
	/* DCS */
	double		env_hi, env_lo, env_k, last_y;
	int		env_set;	/* the envelope started */
	double		bit_ph;
	uint32_t	reg;
	int		since_word, nbits;
	int		any_code, any_sense, any_at;
	int		any_last[SUBAUD_DCS_NUM][2];	/* any: the bit each word was last seen at */
	int		primed;		/* the filters set to the first sample (a carrier offset) */
	int		turnoff_idx;	/* the 134.4 Hz mixer's index */
} subaud_dec_t;

/* The voice's 300 Hz high-pass (8th order Butterworth: -28 dB at 200 Hz, -48 dB at 150 Hz; a
 * male voice's fundamental through a 4th order one corrupted DCS): on the transmitted voice
 * while a tone or code is sent (it stays clear of them), on the received audio while one is
 * decoded (the tone out of the speaker; TIA-603-E 3.4.8 allows extra attenuation below
 * 500 Hz) */
typedef struct subaud_hp {
	subaud_biquad_t	f[4];
} subaud_hp_t;
void subaud_hp_init(subaud_hp_t *h, double rate);
void subaud_hp_process(subaud_hp_t *h, double *x, int n);

void subaud_dec_init(subaud_dec_t *d, double rate, double rated_hz);
void subaud_dec_cfg_defaults(subaud_dec_cfg_t *c);
int subaud_dec_cfg_check(const subaud_dec_cfg_t *c, const char **bad);
int subaud_dec_apply(subaud_dec_t *d, const subaud_dec_cfg_t *c);
void subaud_dec_get_cfg(const subaud_dec_t *d, subaud_dec_cfg_t *c);
void subaud_dec_get_status(const subaud_dec_t *d, subaud_dec_status_t *s);
void subaud_dec_reset(subaud_dec_t *d);
void subaud_dec_reset_counters(subaud_dec_t *d);
void subaud_dec_process(subaud_dec_t *d, const double *x, int n);

#endif
