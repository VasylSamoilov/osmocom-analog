/* Selective calling: tone sets and the sequential tone detector */

#ifndef SELCALL_TONE_H
#define SELCALL_TONE_H

#define TONE_RATE		8000	/* the detector's sample rate */
#define TONE_HOP		40	/* detector step: at most 5 ms (shorter for short tones) */
#define TONE_SYMBOLS		16	/* 0-9, A-F (E is the repeat tone) */
#define TONE_REPEAT		14	/* index of the repeat tone (E) */
#define TONE_MAX_WINDOW		400	/* detector window, samples (50 ms) */
#define TONE_MAX_DIGITS		16	/* a sequence */
#define TONE_LAG_MAX		16	/* steps of the frequency's mean at most */

/* a sequential tone set */
struct tone_system {
	const char	*name;		/* option name */
	const char	*aliases;	/* other names of the same table (comma separated), NULL = none */
	const char	*title;
	const char	*source;	/* where the table and the timing come from */
	double		freq[TONE_SYMBOLS];	/* Hz of 0-9, A-F; 0 = not defined */
	double		tone_ms;	/* tone period */
	double		tone_tol_ms;	/* the encoder's tolerance of the tone period */
	double		pause_ms;	/* between two sequences */
	int		digits;		/* digits of a call (the RX reports shorter sequences not) */
	double		accept;		/* RX: frequency error accepted, part of the tone (e.g. 0.015) */
	double		accept_hz;	/* RX: or this many Hz (if > 0; a source gives Hz) */
	double		first_ms;	/* TX: the first tone this long (0 = as the others) */
	double		first_min_ms, first_max_ms;	/* RX: a first tone of this length is taken too */
	int		y_only;		/* RX: with -Y only (a vendor's other special tones: its calls are read by the base set) */
};

/* the RX frequency window of a tone of the set (Hz either side) */
#define TONE_ACCEPT_HZ(sys, f)	((sys)->accept_hz > 0.0 ? (sys)->accept_hz : (sys)->accept * (f))

extern const struct tone_system tone_systems[];
extern const int tone_num_systems;

/* 5/6-tone paging: a set's 5-digit address framed with an optional
 * preamble digit (battery save) and an optional "2nd address" X tone */
struct tone_paging {
	const char	*name;
	const char	*title;
	const char	*source;
	const char	*set;		/* the tone set of the address */
	double		preamble_ms;	/* the preamble digit */
	double		gap_ms;		/* after the preamble */
	double		x_freq;		/* the 2nd address tone */
	double		x_ms;
};

extern const struct tone_paging tone_pagings[];
extern const int tone_num_pagings;
const struct tone_paging *tone_paging_find(const char *name);
/* Zetron's dual addressing: the dialed number [p]xxxxx to the page sent,
 * [p]xxxxx[2] (2 = the X tone); a reading back to the number (an odd
 * address without X, no dual number: [p]xxxxx1, returns -1) */
int tone_paging_dual_encode(const char *number, int pre, char *code);
int tone_paging_dual_decode(const char *reading, int pre, char *number);

const struct tone_system *tone_system_find(const char *name);
void tone_system_list(void);
int tone_system_check(const struct tone_system *sys);

/* the code of a call: 0-9, A-F; to the symbols sent (the second of two equal
 * digits becomes the repeat tone). Returns the number of symbols, -1 if a
 * character has no tone in the set. */
int tone_encode(const struct tone_system *sys, const char *code, int *symbols, int max);

/* detector of one tone set */
typedef struct tone_detector {
	const struct tone_system *sys;
	int		window;			/* samples */
	int		hop;			/* samples per step */
	double		cosw[TONE_SYMBOLS], sinw[TONE_SYMBOLS];	/* per sample rotation */
	float		*win;			/* the window shape */
	/* the rotation of each tone at each sample of the window, computed once
	 * (the same recursion as per step before): [sample][tone] */
	int		ns;			/* tones of the set (frequency > 0) */
	int		sym_of[TONE_SYMBOLS];	/* their symbols */
	double		*rot_c, *rot_s;
	float		buf[TONE_MAX_WINDOW];	/* last samples */
	int		pos, fill, hop_count;
	double		last_phase[TONE_SYMBOLS];	/* of the previous step, for the frequency */
	int		last_valid;
	double		f_hist[TONE_LAG_MAX];	/* the last steps' frequencies of one tone, for their mean */
	int		f_n, f_pos;		/* how many of them (one tone in a row), next slot */
	int		lag;			/* steps of a window: the mean's length */
	int		short_win;		/* the window cannot tell the closest tones apart: by the frequency */
	/* the symbol in progress */
	int		run_sym;		/* -1 = none */
	int		run_steps;		/* its length in steps */
	double		run_freq_sum;		/* sum of its measured frequencies */
	int		run_freq_n;
	double		run_kf_sum;		/* sum of step index (from 0) times frequency: the slope */
	int		gap_steps;		/* steps without a symbol since the last one */
	/* the sequence in progress */
	int		seq[TONE_MAX_DIGITS];
	int		seq_len;
	int		seq_bad;		/* a symbol out of time: the sequence is not taken */
	double		seq_freq_err;		/* largest frequency error (part of the tone) */
	int		seq_glide_up, seq_glide_down;	/* tones whose frequency moved (TONE_GLIDE) */
	/* 5/6-tone paging framing (NULL = none) */
	const struct tone_paging *pg;
	int		x_sym;			/* the X tone's symbol in the set */
	int		pre_sym;		/* the preamble digit read, -1 = none */
	int		pre_gap_steps;
	int		x_seen;			/* the X tone after the 5 tones */
	/* reporting */
	void		(*report)(void *priv, const struct tone_system *sys, const char *code, double freq_err);
	void		*priv;
} tone_detector_t;

int tone_detector_init(tone_detector_t *det, const struct tone_system *sys, void (*report)(void *priv, const struct tone_system *sys, const char *code, double freq_err), void *priv);
void tone_detector_exit(tone_detector_t *det);
/* read the set's calls framed as 5/6-tone paging: reported as [p]xxxxx[2]
 * (p the preamble digit if sent, 2 if the X tone followed) */
int tone_detector_set_paging(tone_detector_t *det, const struct tone_paging *pg);
void tone_detector_process(tone_detector_t *det, const float *samples, int length);

#endif
