/* Transmitter keying: batches, live keying, files played once, schedules (the control API
 * pattern, docs/TODO.md LIB-19).
 *
 * The transmitter is off until something is to be sent. Then it sends a batch: the carrier
 * on, what is queued, the tail (the caller's: a reverse burst, a turn-off code) and the
 * carrier off; a pause (gap) before the next batch, if one waits.
 *
 *   key        live audio (the program's source) for batch seconds from the moment of the
 *              command; a key before the batch closes moves its end to that moment plus
 *              batch seconds again (not added up)
 *   unkey      the batch ends now (a file playing is cut), the tail, the carrier off
 *   play       a file, once; queued (FIFO). A batch takes files while they fit in its
 *              time; the first file of a batch longer than it is trimmed to the batch, or
 *              the batch is longer (setting long); one that does not fit waits for the next
 *   schedule   live audio or a file at a time (in the time base: samples sent), for a
 *              duration (0: a file's length)
 *   clear      the queue emptied (what plays now goes on)
 *   always=on  (a setting) the carrier all the time, live audio; files still play in turn
 *
 * Time is counted in samples sent (txctl_step), never the wall clock: a file sent faster
 * than real time keeps the same batches. The caller converts a wall clock time once.
 *
 * Granularity: one call of txctl_step (the caller's block); within it nothing changes.
 * Single thread: everything runs on the caller's DSP thread.
 */

#ifndef _TXCTL_H
#define _TXCTL_H

#include <stdint.h>
#include "../libsettings/settings.h"

#define TXCTL_QUEUE_MAX		64
#define TXCTL_NAME_MAX		256

enum txctl_long {
	TXCTL_LONG_TRIM,	/* a file longer than a batch: cut at the batch's end */
	TXCTL_LONG_EXTEND,	/* the batch as long as the file */
};

typedef struct txctl_cfg {
	int		always;		/* the carrier on all the time (live audio) */
	double		batch_s;	/* a batch's length (s) */
	double		gap_s;		/* the pause between batches (s) */
	int		longer;		/* enum txctl_long */
} txctl_cfg_t;

extern const setting_t txctl_settings[];

enum txctl_state {
	TXCTL_IDLE,		/* carrier off */
	TXCTL_ON,		/* a batch: carrier on */
	TXCTL_TAIL,		/* the tail: carrier on, no audio */
	TXCTL_GAP,		/* the pause after a batch: carrier off */
	TXCTL_CONT,		/* always=on: carrier on all the time */
};

enum txctl_src {
	TXCTL_SRC_NONE,		/* silence */
	TXCTL_SRC_LIVE,		/* the program's audio source */
	TXCTL_SRC_FILE,		/* the file being played */
};

typedef struct txctl_item {
	int		file;		/* 0: live audio, 1: a file */
	char		name[TXCTL_NAME_MAX];
	int64_t		at;		/* earliest start (samples), -1: as soon as possible */
	int64_t		len;		/* samples (a file: its length, or less if the schedule says) */
	double		gain;		/* a file: the caller's gain for it (its scaler; 1: as is) */
	unsigned long	id;
} txctl_item_t;

typedef struct txctl_status {
	unsigned long	seq;		/* change counter */
	int		state;		/* enum txctl_state */
	int		keyed;		/* carrier on */
	int		src;		/* enum txctl_src now */
	int64_t		now;		/* samples sent */
	int64_t		since;		/* carrier on (or off) since (samples) */
	int64_t		left;		/* samples left in the batch (ON), -1 not known */
	char		file[TXCTL_NAME_MAX]; /* the file playing ("" none) */
	int		queued;		/* items waiting */
	int64_t		next_at;	/* the next item's start (samples), -1 none or as soon as possible */
	unsigned long	batches, files, trimmed, dropped; /* counters */
} txctl_status_t;

/* what txctl_step() asks of the caller for this block */
typedef struct txctl_out {
	int		carrier;	/* 1: on */
	int		src;		/* enum txctl_src */
	int		keyup;		/* the carrier comes on with this block (reset the encoder's state) */
	int		tail;		/* start the tail with this block: call txctl_tail() with its length */
	int		open;		/* a file starts: open name (from this block) */
	int		close;		/* the file before ends: close it (before open) */
	const char	*name;		/* open: the file */
	int64_t		file_len;	/* open: samples to play (the rest is cut) */
	double		file_gain;	/* open: the gain given with it */
} txctl_out_t;

typedef struct txctl {
	double		rate;		/* samples per second (the time base) */
	txctl_cfg_t	cfg;
	txctl_status_t	st;
	txctl_item_t	q[TXCTL_QUEUE_MAX];
	int		nq;
	unsigned long	next_id;
	int64_t		batch_start, batch_limit; /* the batch's files end by batch_limit (trim) */
	int64_t		live_until;	/* live audio until (samples), 0 none */
	int64_t		file_until;	/* the file playing until (samples) */
	int		file_first;	/* the file playing is the batch's first item */
	int64_t		tail_until;	/* the tail ends */
	int64_t		gap_until;	/* the gap ends */
	int		tail_asked;	/* the tail was asked, its length not given yet */
	int		was_file;	/* a file was open (close it) */
	int64_t		blk;		/* the block's start (the last step) */
} txctl_t;

void txctl_cfg_defaults(txctl_cfg_t *c);
int txctl_cfg_check(const txctl_cfg_t *c, const char **bad);
void txctl_init(txctl_t *t, double rate);
int txctl_apply(txctl_t *t, const txctl_cfg_t *c);
void txctl_get_cfg(const txctl_t *t, txctl_cfg_t *c);
void txctl_get_status(const txctl_t *t, txctl_status_t *s);
/* the working state cleared (the queue emptied, the batch ended without a tail, carrier off);
 * settings, counters and the time kept */
void txctl_reset(txctl_t *t);
void txctl_reset_counters(txctl_t *t);

/* actions: 0 or -errno */
int txctl_key(txctl_t *t);
int txctl_unkey(txctl_t *t);
/* len: the file's length in samples (the caller read it, and checked the file fits) */
int txctl_play(txctl_t *t, const char *name, int64_t len, double gain);
/* at: samples (time base), name NULL: live audio for len; a file: len 0 its length (file_len) */
int txctl_schedule(txctl_t *t, int64_t at, int64_t len, const char *name, int64_t file_len, double gain);
int txctl_clear(txctl_t *t);

/* one block of n samples: what to do for it (decided at its start), then the time moves on */
void txctl_step(txctl_t *t, int n, txctl_out_t *o);
/* the tail asked by the step: its length (samples, 0: none); returns the carrier for this
 * block (0: off with it, no tail) */
int txctl_tail(txctl_t *t, int64_t len);
/* a file could not be played (open or read failed): it ends now */
void txctl_file_failed(txctl_t *t);

/* "+<seconds>", "HH:MM[:SS]" (local time, the next one), "YYYY-MM-DDTHH:MM[:SS]" (local) or
 * "@<unix seconds>": seconds from now_unix (>= 0); -EINVAL not a time, -ERANGE in the past */
int txctl_parse_when(const char *text, double now_unix, double *in_s);

#endif
