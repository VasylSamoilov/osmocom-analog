/* Subaudible signalling for land mobile FM: CTCSS (tones) and DCS (CDCSS, digital code words),
 * by ANSI/TIA-603-E-2016:
 *
 *   CTCSS  the 39 code frequencies of Table 2 (1.3.5.2; the 11 others in common use, 159.8 ..
 *          254.1 Hz, are not in it); encoder within +-0.3 % (3.4.12),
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
 * Changes while running: a new tone keeps the phase (no step); a new code starts at the next
 * word boundary; another mode starts at once. Amplitudes are in units of the deviation the
 * caller scales by (1.0 = its full deviation). */

#ifndef _SUBAUDIBLE_H
#define _SUBAUDIBLE_H

#include <stdint.h>

#define SUBAUD_CTCSS_NUM	39
extern const double subaud_ctcss[SUBAUD_CTCSS_NUM];
#define SUBAUD_DCS_NUM		83
extern const int subaud_dcs[SUBAUD_DCS_NUM];		/* the codes as numbers (octal 023 = 19) */

#define SUBAUD_DCS_RATE		134.4	/* bit/s */
#define SUBAUD_DCS_BITS		23
#define SUBAUD_TURNOFF_HZ	134.4
#define SUBAUD_TURNOFF_S	0.180	/* within 150 - 200 ms */
#define SUBAUD_DCS_EDGE		0.5	/* a bit change: raised cosine over this much of a bit (the
					 * spectrum below 300 Hz) */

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
};

enum subaud_burst {
	SUBAUD_BURST_OFF = 0,
	SUBAUD_BURST_120,	/* +120 degrees for 180 ms */
	SUBAUD_BURST_180,	/* +180 degrees for 150 ms */
};

typedef struct subaud_enc {
	double		rate;		/* samples/s */
	double		level;		/* amplitude (1.0 = the caller's full deviation) */
	int		mode;
	/* CTCSS */
	double		freq, phase;	/* phase in cycles */
	int		burst;
	/* DCS */
	int		code, inverted;
	int		next_code, next_inverted, code_pending;
	uint32_t	word;
	double		bitpos;		/* bits into the word (0 .. 23) */
	double		last_level;	/* the level of the bit before (for the edge) */
	/* the tail: reverse burst or turn-off code, then silence */
	int		tail;		/* 0 none, 1 running, 2 done */
	double		tail_left;	/* s */
} subaud_enc_t;

void subaud_enc_init(subaud_enc_t *e, double rate);
void subaud_enc_set_level(subaud_enc_t *e, double level);
/* 0, or -EINVAL (not a standard tone / code) */
int subaud_enc_set_ctcss(subaud_enc_t *e, double hz, int burst);
int subaud_enc_set_dcs(subaud_enc_t *e, int code, int inverted);
void subaud_enc_off(subaud_enc_t *e);
/* the reverse burst alone (CTCSS), 0 or -EINVAL */
int subaud_enc_set_burst(subaud_enc_t *e, int burst);
/* back to the start: off, phase and word from their beginning, no tail; rate and level stay */
void subaud_enc_reset(subaud_enc_t *e);

/* what the encoder does now (the getter of every setting) */
typedef struct subaud_enc_info {
	int		mode;		/* SUBAUD_OFF, _CTCSS, _DCS */
	double		level;
	double		ctcss_hz;	/* the tone (also when off: the last one set, 0 none) */
	int		burst;
	int		dcs_code, dcs_inverted;	/* the code being sent */
	int		pending;	/* a new code waits for the word's end */
	int		pending_code, pending_inverted;
	int		tail;		/* 0 none, 1 running, 2 done (silent) */
} subaud_enc_info_t;
void subaud_enc_get(const subaud_enc_t *e, subaud_enc_info_t *info);
/* the end of a transmission: the reverse burst / the turn-off code; its length (s), 0: none */
double subaud_enc_tail(subaud_enc_t *e);
/* add the signal to buf (n samples) */
void subaud_enc_add(subaud_enc_t *e, double *buf, int n);

#endif
