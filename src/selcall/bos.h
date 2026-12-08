/* German BOS 5-Ton-Folge: siren tones (Doppelton) and the channel-busy tone */

#ifndef SELCALL_BOS_H
#define SELCALL_BOS_H

/* a siren tone: two tones at once */
struct bos_pair {
	double		f1, f2;		/* Hz */
	const char	*de;		/* name in the German plan, NULL = none */
	const char	*at;		/* name in the Austrian plan, NULL = none */
	const char	*source;
};

extern const struct bos_pair bos_pairs[];
extern const int bos_num_pairs;

/* the tones a siren tone is made of (RX listens to these) */
#define BOS_NUM_TONES		7

enum bos_plan {
	BOS_PLAN_DE = 0,
	BOS_PLAN_AT,
};

/* a function by name ("feuer", "warnung", ...) in a plan, or "<f1>+<f2>";
 * returns 0 and the frequencies, or -1 */
int bos_pair_parse(enum bos_plan plan, const char *name, double *f1, double *f2);
/* the function of the 6th dialed digit (1..5) in a plan; -1 = none there */
int bos_pair_digit(enum bos_plan plan, int digit, double *f1, double *f2);
/* the names of a pair ("Feueralarm", "Alarm (AT)", ...) for a log line */
const char *bos_pair_name(double f1, double f2);
void bos_pair_list(void);

/* receiver of what follows a BOS call: a siren tone (both tones at once
 * for 2 s) or the channel-busy tone (2600 Hz) */
#define BOS_RX_WINDOW		1600	/* 200 ms at 8 kHz */
#define BOS_RX_HOP		200	/* 25 ms */
typedef struct bos_rx {
	double		cosw[BOS_NUM_TONES + 1], sinw[BOS_NUM_TONES + 1];
	float		win[BOS_RX_WINDOW];
	float		buf[BOS_RX_WINDOW];
	int		pos, fill, hop_count;
	double		last_phase[BOS_NUM_TONES + 1];
	int		last_valid[BOS_NUM_TONES + 1];
	char		call[8];	/* the call armed for, "" = not armed */
	long		armed_left;	/* samples */
	int		pair_a, pair_b;	/* tones of the pair in progress, -1 = none */
	long		pair_samples;
	long		busy_samples;	/* channel-busy tone so far */
	int		reported;
	void		(*report)(void *priv, const char *call, const char *what, double f1, double f2);
	void		*priv;
} bos_rx_t;

void bos_rx_init(bos_rx_t *rx, void (*report)(void *priv, const char *call, const char *what, double f1, double f2), void *priv);
/* a ZVEI-1 call was read: listen for what follows */
void bos_rx_call(bos_rx_t *rx, const char *call);
void bos_rx_process(bos_rx_t *rx, const float *samples, int length);

#endif
