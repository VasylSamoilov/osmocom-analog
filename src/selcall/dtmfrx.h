/* Selective calling: a DTMF detector for short digits (fast encoders) */

#ifndef SELCALL_DTMFRX_H
#define SELCALL_DTMFRX_H

#define DTMFRX_RATE	8000
#define DTMFRX_WINDOW	110	/* 13.75 ms: 72.7 Hz bins, the closest tones 73 Hz apart */
#define DTMFRX_HOP	8	/* 1 ms */
#define DTMFRX_HIST	128	/* steps of a digit's amplitude kept (its length) */

typedef struct dtmfrx {
	void		(*digit)(void *priv, char digit);
	void		*priv;
	double		min_steps;		/* a digit this long at half its amplitude */
	int		pause_steps;		/* this long another or no digit: the digit ended */
	double		twist;			/* either way, as an amplitude ratio */
	double		min_amp, max_amp;	/* each tone's amplitude window */
	double		freq_margin;		/* part of the tone */
	float		cosw[8][DTMFRX_WINDOW], sinw[8][DTMFRX_WINDOW];
	float		buf[DTMFRX_WINDOW];
	int		pos, fill, hop_count;
	/* the run of one key in progress */
	char		run_key;
	int		run_steps;
	double		run_amp[DTMFRX_HIST];	/* the low tone's amplitude per step */
	double		run_peak;
	double		run_dom;		/* its best step's part of the energy in the two tones */
	double		run_lvl[2];		/* the sum of each tone's amplitude (the twist) */
	double		run_ph[2], run_dph[2];	/* the two tones' phase, the sum of its advances */
	/* the digit read */
	char		detected;
	double		det_peak;
	int		miss;
} dtmfrx_t;

void dtmfrx_init(dtmfrx_t *d, double min_ms, double twist_db, double min_db, double max_db, double margin_percent, void (*digit)(void *priv, char digit), void *priv);
void dtmfrx_process(dtmfrx_t *d, const float *samples, int length);

#endif
