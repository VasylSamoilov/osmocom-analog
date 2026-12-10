/* Selective calling: two-tone sequential paging (Quick Call II, GE Type 99,
 * NEC, Reach, Plectron), Quick Call I (2+2) and single tones */

#ifndef SELCALL_TWOTONE_H
#define SELCALL_TWOTONE_H

/* a timing of a two-tone page (s) */
struct twotone_format {
	const char	*name;
	const char	*title;
	double		first, gap, second;	/* individual call */
	double		group;			/* group call: one long tone (0 = none) */
	int		pairs;			/* 1: each step two tones at once (Quick Call I) */
	const char	*source;
};

/* the format of subaudible tones (67-203 Hz) under the voice */
int twotone_format_subaudible(const struct twotone_format *fmt);

/* the subaudible format's TX deviation of a tone (TLE-79 Fig. 2: "+-1 kHz
 * deviation", the voice +-4 kHz) and the band its receiver measures */
#define TWOTONE_SUB_DEVIATION	1000.0
#define TWOTONE_SUB_LOW		55.0
#define TWOTONE_SUB_HIGH	230.0
/* free tones of a call (radios' user tones; twotone.c free_tones()) */
#define TWOTONE_FREE_MIN	280.0
#define TWOTONE_FREE_MAX	3500.0
#define TWOTONE_FREE_SPACING	0.0155

/* a tone group: tones 0-9 (Quick Call I series: 0-9, A, B), its diagonal */
struct twotone_group {
	const char	*name;
	double		tone[12];
	double		diagonal;		/* 0 = none */
};

/* a block of a plan given by a prefix (Motorola General's 'A', Metro-Page's
 * two digits): the first and the second group */
struct twotone_block {
	const char	*prefix;
	const char	*a, *b;
};

/* a code plan: per hundreds digit the first and second group; a call is
 * the block's prefix, the tone number of A, that of B */
struct twotone_plan {
	const char	*name;
	const char	*block[10][2];		/* group names, NULL = block not used */
	const char	*source;
	const struct twotone_block *ext;	/* more blocks (other prefixes), NULL-terminated */
	int		digits;			/* call length (0 = 3) */
	int		group_call;		/* the same tone twice is the group call, not the diagonal (TLE-79 p.9) */
};

/* the same tone twice (a block of one group, tens = units): the plan's own
 * rule, the group's diagonal tone as the first tone, or the group call (one
 * long tone; Zetron 15P pp.5-8, 5-9 "diAG", TLE-79 p.9) */
#define TWOTONE_DIAGONAL_PLAN	-1
#define TWOTONE_DIAGONAL_OFF	0
#define TWOTONE_DIAGONAL_ON	1

extern const struct twotone_format twotone_formats[];
extern const int twotone_num_formats;
extern const struct twotone_group twotone_groups[];
extern const int twotone_num_groups;
extern const struct twotone_plan twotone_plans[];
extern const int twotone_num_plans;

const struct twotone_format *twotone_format_find(const char *name);
const struct twotone_plan *twotone_plan_find(const char *name);
int twotone_plan_digits(const struct twotone_plan *plan);
void twotone_list(void);

/* the tones of a call in a plan; returns 2 (tones A and B), 1 (the group
 * call: one tone, in a), or -1 (no such call). Equal tones: the group's
 * diagonal as the first tone, or the group call (diagonal: TWOTONE_DIAGONAL_*) */
int twotone_call_tones(const struct twotone_plan *plan, const char *call, int diagonal, double *a, double *b);

/* RX: tones (and pairs of tones) long enough for a page; reported per
 * page with the plans and calls they fit */
#define TWOTONE_RX_M		10
#define TWOTONE_RX_WINDOW	1024	/* 128 ms at 8 kHz, one FFT */
#define TWOTONE_RX_HOP		160	/* 20 ms */
typedef struct twotone_rx {
	double		last_phase[TWOTONE_RX_WINDOW / 2];
	int		last_valid;
	float		win[TWOTONE_RX_WINDOW];
	float		buf[TWOTONE_RX_WINDOW];
	int		pos, fill, hop_count;
	/* the run in progress: one tone (f2 = 0) or two at once */
	double		run_f1, run_f2, run_sum1, run_sum2;
	int		run_n, run_steps, gap_steps;
	/* the page in progress: up to two runs */
	double		pg_f1[2], pg_f2[2], pg_len[2];
	int		pg_n;
	int		strict;		/* beside the other sets: only calls of the tables */
	int		low_bin, high_bin;	/* the band measured */
	int		sub;		/* the subaudible band: single tones, energy of the band only */
	void		(*report)(void *priv, const char *text, int pairs, const double *tone, int num, const double *len);
	void		*priv;
} twotone_rx_t;

/* report: the text, and the page's tones in order (num 2: tone A, tone B;
 * pairs and num 4: Quick Call I; num 1: a long tone or a burst), and the
 * length of each step (s; one per tone, Quick Call I one per pair) */
int twotone_rx_init(twotone_rx_t *rx, int strict, void (*report)(void *priv, const char *text, int pairs, const double *tone, int num, const double *len), void *priv);
/* measure the subaudible band only (TWOTONE_SUB_LOW..HIGH), single tones,
 * a tone's part of that band's energy (the voice above it) */
void twotone_rx_set_subaudible(twotone_rx_t *rx);

/* the tones a call is sent as (format, plan or Quick Call I series); returns
 * the number of tones (2 or 4; 1 or 2 for a group call: one long tone or
 * pair), or -1 */
int twotone_tones(const struct twotone_format *fmt, const char *plan, const char *call, int diagonal, double *tone);
/* a long tone of this length is the format's group call */
int twotone_group_fits(const struct twotone_format *fmt, double len);
/* a measured tone is this table tone */
int twotone_match(double measured, double table);
void twotone_rx_process(twotone_rx_t *rx, const float *samples, int length);

#endif
